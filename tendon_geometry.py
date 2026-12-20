#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""tendon_geometry.py —— 钢束几何对象、批量生成与 PSC 设计辅助表（opt-in）。

边界（必须先读）
----------------
本模块**不是** Midas Tendon Profile Converter，也不是 PSC 箱梁桥向导。
它只在 Python 侧描述钢束中心线、束体参数和施工阶段序号，并把 FEM-Eigen
已经回传的有效预加力 Pe 整理成设计辅助表。

三层能力严格分开：

1. FEM 真跑结果：``*STAGE ... PRESTRESS=`` 的等效荷载（轴压 + 端弯矩 +
   曲线筋跨内均布与锚固竖向力）与 ``stage prestress force`` 的 Pe。
2. 本模块辅助表：钢束清单、线形采样、等效荷载候选、σpe=Pe/Ap 与平均力
   弹性伸长量粗估。只整理模型与本批结果，不重算力学量、不反向修改结果。
3. Midas 专属能力：钢束属性库、管道/锚具对象、Tendon Profile Converter、
   PSC 向导与规范应力/伸长量验算。本模块**不具备**，也不得借本表升格。

默认零污染：``ModelSpec3D.tendons`` 默认空，空时不给表、不写 ``.dat``、
不改既有算例逐位结果。``Ap`` / ``fpk`` / ``Ep`` 只在本模块和结果表出现，
不写进内核输入，也不参与求解。
"""
from __future__ import annotations

import json
import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import Any, Literal

from pydantic import BaseModel, ConfigDict, Field, ValidationError, model_validator

TOL = 1e-9
DEFAULT_FPK = 1.86e9       # Pa，与 result_3d 的默认口径一致
DEFAULT_CONTROL_RATIO = 0.75
SCOPE_NOTE = (
    "钢束几何与 PSC 表为 Python 侧设计辅助：不从几何反推等效荷载、不建力筋"
    "单元、不算次内力与筋-混凝土协同；σpe=Pe/Ap 与平均力弹性伸长量均为"
    "信息性整理，不是 Midas PSC 验算，也不构成规范合格判定。")


def _r(v: float | None, n: int = 3) -> str:
    if v is None or not math.isfinite(float(v)):
        return "—"
    return f"{float(v):.{n}f}"


def _int_ranges(vals: list[int]) -> str:
    """把单元号压成 `a-b,c`，只为表的可读性，不改变候选内容。"""
    xs = sorted(set(int(v) for v in vals))
    if not xs:
        return "—"
    parts: list[str] = []
    a = b = xs[0]
    for v in xs[1:]:
        if v == b + 1:
            b = v
        else:
            parts.append(str(a) if a == b else f"{a}-{b}")
            a = b = v
    parts.append(str(a) if a == b else f"{a}-{b}")
    return ",".join(parts)


class TendonPoint3D(BaseModel):
    """折线束的控制点。x 必须严格递增，y/z 为同一全局坐标系下的位置。"""
    x: float
    y: float = 0.0
    z: float = 0.0


@dataclass(frozen=True)
class TendonGeometry3D:
    """3D 钢束线形在某 x 的几何量（长度 m，角度 rad）。"""

    x: float
    y: float
    z: float
    slope: float                 # dz/dx（与 sample() 的 slope 同口径）
    arc_length_m: float          # 张拉端至该 x 的真实弧长
    turning_angle_rad: float     # 张拉端至该 x 的累计绝对转角
    total_arc_length_m: float
    total_turning_angle_rad: float
    tension_from: str = "start"


class TendonDef(BaseModel):
    """一条钢束的几何与束体参数（3D，opt-in，不写 ``.dat``）。

    ``PARABOLIC``：在首尾弦上定义二次抛物线
    ``z(x) = z0 + (z1-z0)·t + 4·sag·t(1-t)``，``t=(x-x0)/(x1-x0)``。
    ``sag`` 与 ``Prestress3D.s`` 同号：向上为正；``sag<0`` 为常见下挠束线。

    ``POLYLINE``：由 ``points`` 给出空间折线，做采样/长度/清单；
    ``prestress_profile_kwargs(model, ...)`` 可把它（以及变高 ``PARABOLIC``）
    在模型梁节点 x 上采样成 3D ``Prestress3D.profile`` 逐节点竖向偏心。

    ``e`` 是端部偏心（m，形心上方为正），与 ``Prestress3D.e`` 同口径；
    ``z0/z1`` 是几何坐标。旧的 ``prestress_kwargs()`` 映射要求 ``z0 == z1``，
    因为旧 ``E/S`` 口径只有一个端部偏心参数；变高/不等端高请用
    ``prestress_profile_kwargs(model)`` 转为逐节点 ``PROFILE``。
    """
    id: str = Field(min_length=1)
    label: str = ""
    profile: Literal["PARABOLIC", "POLYLINE"] = "PARABOLIC"
    x0: float
    x1: float
    y: float = 0.0
    z0: float = 0.0
    z1: float = 0.0
    sag: float = 0.0
    points: list[TendonPoint3D] = Field(default_factory=list)
    elems: list[int] = Field(default_factory=list)
    stage: int = Field(default=0, ge=0)
    ordinal: int = Field(default=0, ge=0)
    P: float = Field(gt=0)
    e: float = 0.0
    loss: float = Field(default=1.0, gt=0.0, le=1.0)
    loss_ref: int = Field(default=0, ge=0)
    Ap: float = Field(default=0.0, ge=0.0)
    fpk: float = Field(default=0.0, ge=0.0)
    Ep: float = Field(default=1.95e11, gt=0.0)

    @model_validator(mode="after")
    def _check_geometry(self) -> "TendonDef":
        if not math.isfinite(self.x0) or not math.isfinite(self.x1):
            raise ValueError(f"钢束 {self.id} 的 x0/x1 必须是有限数")
        for name in ("y", "z0", "z1", "sag"):
            if not math.isfinite(float(getattr(self, name))):
                raise ValueError(f"钢束 {self.id} 的 {name} 必须是有限数")
        if self.x1 <= self.x0:
            raise ValueError(f"钢束 {self.id} 必须满足 x1 > x0")

        if self.loss_ref > 0 and self.loss != 1.0:
            raise ValueError(
                f"钢束 {self.id} 同时给了 loss={self.loss} 与 "
                f"loss_ref={self.loss_ref}；两者只能指定一个")

        if self.elems:
            if any(int(v) <= 0 for v in self.elems):
                raise ValueError(f"钢束 {self.id} 的 elems 必须为正整数")
            if len(set(self.elems)) != len(self.elems):
                raise ValueError(f"钢束 {self.id} 的 elems 有重复编号")

        if self.profile == "PARABOLIC":
            if self.points:
                raise ValueError(
                    f"钢束 {self.id} 的 PARABOLIC 线形不接受 points；"
                    "请只用 x0/x1/y/z0/z1/sag 定义")
            return self

        if len(self.points) < 2:
            raise ValueError(f"折线钢束 {self.id} 至少需要 2 个控制点")
        for i, p in enumerate(self.points):
            if not all(math.isfinite(float(v)) for v in (p.x, p.y, p.z)):
                raise ValueError(
                    f"折线钢束 {self.id} 的控制点 {i} 坐标必须为有限数")
        xs = [float(p.x) for p in self.points]
        if any(b <= a for a, b in zip(xs, xs[1:])):
            raise ValueError(f"折线钢束 {self.id} 的控制点 x 必须严格递增")
        if (abs(xs[0] - self.x0) > TOL or abs(xs[-1] - self.x1) > TOL):
            raise ValueError(f"折线钢束 {self.id} 的首末 x 与 x0/x1 不一致")
        if (abs(self.points[0].z - self.z0) > TOL
                or abs(self.points[-1].z - self.z1) > TOL):
            raise ValueError(f"折线钢束 {self.id} 的首末 z 与 z0/z1 不一致")
        if (abs(self.points[0].y - self.y) > TOL
                or abs(self.points[-1].y - self.y) > TOL):
            raise ValueError(
                f"折线钢束 {self.id} 的首末 y 与恒定 y 不一致；横桥向变位"
                "需逐点记录，但当前等效荷载候选仍不支持")
        return self

    # ------------------------------------------------------------ 线形
    def _par_z(self, x: float) -> float:
        t = (float(x) - self.x0) / (self.x1 - self.x0)
        return self.z0 + (self.z1 - self.z0) * t + 4.0 * self.sag * t * (1.0 - t)

    def _par_slope(self, x: float) -> float:
        L = self.x1 - self.x0
        t = (float(x) - self.x0) / L
        return (self.z1 - self.z0) / L + 4.0 * self.sag * (1.0 - 2.0 * t) / L

    def sample(self, n: int = 21) -> list[dict[str, float]]:
        """按 x 等距采样；返回 x/y/z/斜率，供清单与图形核对。"""
        if n < 2:
            raise ValueError("采样点数 n 必须 >= 2")
        xs = [self.x0 + (self.x1 - self.x0) * i / (n - 1) for i in range(n)]
        out: list[dict[str, float]] = []
        if self.profile == "PARABOLIC":
            for x in xs:
                out.append({"x": x, "y": self.y,
                            "z": self._par_z(x), "slope": self._par_slope(x)})
            return out

        seg = 0
        for x in xs:
            while (seg < len(self.points) - 2
                   and x > self.points[seg + 1].x + TOL):
                seg += 1
            a, b = self.points[seg], self.points[seg + 1]
            dx = b.x - a.x
            t = min(1.0, max(0.0, (x - a.x) / dx))
            out.append({
                "x": x,
                "y": a.y + (b.y - a.y) * t,
                "z": a.z + (b.z - a.z) * t,
                "slope": (b.z - a.z) / dx,
            })
        return out

    def length(self, n: int = 200) -> float:
        """束长 m。抛物线用 Simpson 积分，折线按控制点逐段求和。"""
        if self.profile == "POLYLINE":
            return sum(math.dist(
                (a.x, a.y, a.z), (b.x, b.y, b.z))
                for a, b in zip(self.points, self.points[1:]))
        steps = max(2, int(n) // 2 * 2)
        h = (self.x1 - self.x0) / steps
        total = 0.0
        for i in range(steps + 1):
            x = self.x0 + i * h
            f = math.sqrt(1.0 + self._par_slope(x) ** 2)
            w = 1.0 if i in (0, steps) else (4.0 if i % 2 else 2.0)
            total += w * f
        return total * h / 3.0

    def chord_length(self) -> float:
        return math.dist((self.x0, self.y, self.z0),
                         (self.x1, self.y, self.z1))

    # ------------------------------------------------------ 三维几何/转角/弧长
    def _poly_dirs(self) -> list[tuple[float, float, float]]:
        dirs: list[tuple[float, float, float]] = []
        for a, b in zip(self.points, self.points[1:]):
            d = (b.x - a.x, b.y - a.y, b.z - a.z)
            n = math.sqrt(d[0] ** 2 + d[1] ** 2 + d[2] ** 2)
            if n <= 0.0:
                raise ValueError(f"折线钢束 {self.id} 存在零长度段")
            dirs.append((d[0] / n, d[1] / n, d[2] / n))
        return dirs

    @staticmethod
    def _vec_angle(a: tuple[float, float, float],
                   b: tuple[float, float, float]) -> float:
        cx = a[1] * b[2] - a[2] * b[1]
        cy = a[2] * b[0] - a[0] * b[2]
        cz = a[0] * b[1] - a[1] * b[0]
        cross_n = math.sqrt(cx * cx + cy * cy + cz * cz)
        dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
        return math.atan2(cross_n, dot)

    def _locate_x(self, x: float) -> tuple[float, int, float]:
        tol = 1e-9 * max(1.0, self.x1 - self.x0)
        if x < self.x0 - tol or x > self.x1 + tol:
            raise ValueError(f"钢束 {self.id} 的 x={x:g} 超出范围 "
                             f"[{self.x0:g}, {self.x1:g}]")
        x = min(self.x1, max(self.x0, float(x)))
        if self.profile == "PARABOLIC":
            return x, 0, (x - self.x0) / (self.x1 - self.x0)
        pts = self.points
        for i in range(len(pts) - 1):
            if x <= pts[i + 1].x + tol:
                dx = pts[i + 1].x - pts[i].x
                t = min(1.0, max(0.0, (x - pts[i].x) / dx))
                return x, i, t
        return x, len(pts) - 2, 1.0

    def kinks(self, tol: float = 1e-9) -> list[tuple[float, float]]:
        """折线束控制点处的三维折角：[(x_vertex, 角度 rad), ...]；抛物线返回 []。"""
        if self.profile != "POLYLINE":
            return []
        dirs = self._poly_dirs()
        out: list[tuple[float, float]] = []
        for i in range(1, len(dirs)):
            ang = self._vec_angle(dirs[i - 1], dirs[i])
            if ang > tol:
                out.append((float(self.points[i].x), float(ang)))
        return out

    def arc_length(self, x: float) -> float:
        """从 x0 到 x 的真实三维弧长（m）：抛物线解析闭式，折线逐段求和。"""
        x, i, t = self._locate_x(x)
        if self.profile == "PARABOLIC":
            L = self.x1 - self.x0
            if t <= 0.0:
                return 0.0
            m0 = (self.z1 - self.z0 + 4.0 * self.sag) / L
            B = -8.0 * self.sag / L
            if abs(B) < 1e-15:
                return L * t * math.hypot(1.0, m0)

            def _F(u: float) -> float:
                return 0.5 * (u * math.hypot(1.0, u) + math.asinh(u))

            return L * (_F(m0 + B * t) - _F(m0)) / B
        total = 0.0
        for j, (a, b) in enumerate(zip(self.points, self.points[1:])):
            seg = math.dist((a.x, a.y, a.z), (b.x, b.y, b.z))
            if j < i:
                total += seg
            elif j == i:
                total += seg * t
                break
        return total

    def turning_angle(self, x: float) -> float:
        """从 x0 到 x 的累计绝对转角（rad）；抛物线按竖平面切线角，折线按三维折角之和。"""
        x, i, t = self._locate_x(x)
        if self.profile == "PARABOLIC":
            m0 = self._par_slope(self.x0)
            return abs(math.atan(self._par_slope(x)) - math.atan(m0))
        dirs = self._poly_dirs()
        total = 0.0
        for j in range(1, i + 1):
            total += self._vec_angle(dirs[j - 1], dirs[j])
        return total

    def geometry(self, x: float, *, tension_from: str = "start") -> TendonGeometry3D:
        """返回 x 处三维几何；arc_length_m/turning_angle_rad 从张拉端计到 x。"""
        tf = str(tension_from).strip().lower()
        if tf not in ("start", "end"):
            raise ValueError("tension_from 只能是 'start' 或 'end'")
        xv, i, t = self._locate_x(x)
        if self.profile == "PARABOLIC":
            y = self.y
            z = self._par_z(xv)
            slope = self._par_slope(xv)
        else:
            a, b = self.points[i], self.points[i + 1]
            y = a.y + (b.y - a.y) * t
            z = a.z + (b.z - a.z) * t
            slope = (b.z - a.z) / (b.x - a.x)
        arc_from = self.arc_length(xv)
        total_arc = self.arc_length(self.x1)
        turn_from = self.turning_angle(xv)
        total_turn = self.turning_angle(self.x1)
        if tf == "start":
            arc, turn = arc_from, turn_from
        else:
            arc = max(0.0, total_arc - arc_from)
            turn = max(0.0, total_turn - turn_from)
        return TendonGeometry3D(
            x=float(xv), y=float(y), z=float(z), slope=float(slope),
            arc_length_m=float(arc), turning_angle_rad=float(turn),
            total_arc_length_m=float(total_arc),
            total_turning_angle_rad=float(total_turn), tension_from=tf)

    def loss_geometry(self, x: float | None = None, *,
                      tension_from: str = "start") -> dict[str, float]:
        """3D 损失表的几何输入 theta(rad)、x(m)、l(m)；默认张拉端→远端全长（保守）。"""
        tf = str(tension_from).strip().lower()
        if tf not in ("start", "end"):
            raise ValueError("tension_from 只能是 'start' 或 'end'")
        if x is None:
            x = self.x1 if tf == "start" else self.x0
        g = self.geometry(x, tension_from=tf)
        return {
            "x_coord": g.x, "y": g.y, "z": g.z, "slope": g.slope,
            "theta": g.turning_angle_rad,
            "theta_deg": math.degrees(g.turning_angle_rad),
            "x": g.arc_length_m, "l": g.total_arc_length_m,
            "total_turning_angle_rad": g.total_turning_angle_rad,
            "kink_count": len(self.kinks()),
        }

    # -------------------------------------------------------- 等价候选
    def prestress_kwargs(self) -> dict[str, Any]:
        """生成 ``Prestress3D`` 的构造参数；不写任何文件，不修改模型。

        只接受可由内核共线抛物线口径逐字表达的几何。变高抛物线/折线请用
        ``prestress_profile_kwargs(model)`` 转为逐节点 ``PROFILE``，不把折线
        “拍平”成直线后假装等价。
        """
        if self.profile != "PARABOLIC":
            raise ValueError(
                f"钢束 {self.id} 是 POLYLINE；旧 prestress_kwargs() 只生成"
                "共线抛物线/直线候选；请用 prestress_profile_kwargs(model) "
                "在梁节点采样为逐节点 PROFILE")
        if abs(self.z1 - self.z0) > TOL:
            raise ValueError(
                f"钢束 {self.id} 的端点高差 {self.z1 - self.z0:.6g} m 不为零；"
                "旧 E/S 候选只有一个端部偏心 e；请用 "
                "prestress_profile_kwargs(model) 表达两端不同偏心")
        if not self.elems:
            raise ValueError(f"钢束 {self.id} 没有 elems，无法定位张拉单元链")
        if self.loss_ref > 0 and self.loss != 1.0:
            raise ValueError(f"钢束 {self.id} 的 loss 与 loss_ref 互斥")
        return {
            "elems": sorted(int(v) for v in self.elems),
            "P": self.P,
            "e": self.e,
            "s": 0.0 if abs(self.sag) <= TOL else self.sag,
            "loss": self.loss,
            "loss_ref": self.loss_ref,
            "Ap": self.Ap,
            "fpk": self.fpk,
        }

    def prestress_profile_kwargs(self, model: Any, *,
                                 elems: list[int] | None = None) -> dict[str, Any]:
        """``TendonDef.prestress_profile_kwargs(model)``：把本束转换为 3D
        ``Prestress3D`` 的逐节点 ``PROFILE`` 参数。

        与 ``prestress_kwargs()`` 不同，本方法按 ``model`` 的梁节点实际坐标
        采样主线形（支持变高 ``PARABOLIC`` 与 ``POLYLINE``）：沿单元链从较小
        x 端向较大 x 端，逐梁节点计算
        ``profile_k = tendon_z(x_k) - beam_node_z_k``（m，向上为正）。

        ``elems`` 缺省用 ``self.elems``；它必须构成一条无分支开链，链上梁节点
        x 严格递增且首末 x 与 ``x0/x1`` 一致。返回值不修改模型，不写文件；
        调用方显式 ``Prestress3D(**kw)`` 后才进入求解。

        返回值与内核 ``PROFILE`` 方向一致：多单元链从首列出单元的自由端沿
        链走到另一端；单单元链严格按该单元的 ``n1 -> n2`` 方向给出（若 0 号
        单元 n1 在较大 x 端，返回的 profile 已反转为 n1 端在前的顺序）。
        """
        if self.loss_ref > 0 and self.loss != 1.0:
            raise ValueError(f"钢束 {self.id} 的 loss 与 loss_ref 互斥")
        node_by_id = {int(n.id): n for n in (getattr(model, "nodes", []) or [])}
        elem_by_id = {int(e.id): e for e in (getattr(model, "elements", []) or [])}
        ids = [int(v) for v in (self.elems if elems is None else elems)]
        if not ids:
            raise ValueError(f"钢束 {self.id} 没有 elems，无法定位张拉单元链")
        if len(ids) != len(set(ids)):
            raise ValueError(f"钢束 {self.id} 的 elems 有重复编号")
        missing_e = sorted(e for e in ids if e not in elem_by_id)
        if missing_e:
            raise ValueError(f"钢束 {self.id} 的 ELEM 引用了不存在的单元 {missing_e}")
        etypes = getattr(model, "etypes", None) or []
        if etypes:
            kind_of = {int(t.id): str(getattr(t, "kind", "") or "")
                       for t in etypes}
            bad_kind = [eid for eid in ids
                        if kind_of.get(int(elem_by_id[eid].etype))
                        not in ("BEAM", "BEAM7")]
            if bad_kind:
                raise ValueError(
                    f"钢束 {self.id} 的单元链只能由 BEAM/BEAM7 组成；"
                    f"非梁单元 {bad_kind} 不能施加 PROFILE")
        adj: dict[int, list[tuple[int, int]]] = {}
        for eid in ids:
            e = elem_by_id[eid]
            a, b = int(e.n1), int(e.n2)
            if a == b:
                raise ValueError(f"钢束 {self.id} 的单元 {eid} 两端节点相同")
            adj.setdefault(a, []).append((b, eid))
            adj.setdefault(b, []).append((a, eid))
        if len(adj) != len(ids) + 1 or any(len(v) > 2 for v in adj.values()):
            raise ValueError(f"钢束 {self.id} 的 elems 不构成一条无分支开链")
        ends = [n for n, nbs in adj.items() if len(nbs) == 1]
        if len(ends) != 2:
            raise ValueError(f"钢束 {self.id} 的 elems 必须是一条开链（恰好两个端点）")
        missing_n = sorted(n for n in adj if n not in node_by_id)
        if missing_n:
            raise ValueError(f"钢束 {self.id} 的单元链引用了不存在的节点 {missing_n}")
        for n in adj:
            nd = node_by_id[n]
            if not all(math.isfinite(float(v)) for v in (nd.x, nd.y, nd.z)):
                raise ValueError(
                    f"钢束 {self.id} 的单元链节点 {n} 坐标必须为有限数")
        start = min(ends, key=lambda n: (float(node_by_id[n].x), n))
        chain_nodes = [start]
        chain_elems: list[int] = []
        prev_edge: int | None = None
        cur = start
        while len(chain_elems) < len(ids):
            nxt = [(nb, eid) for nb, eid in adj[cur] if eid != prev_edge]
            if not nxt:
                break
            nb, eid = nxt[0]
            chain_elems.append(eid)
            chain_nodes.append(nb)
            prev_edge = eid
            cur = nb
        if len(chain_elems) != len(ids) or len(set(chain_nodes)) != len(ids) + 1:
            raise ValueError(f"钢束 {self.id} 的 elems 无法沿链走通")
        xs = [float(node_by_id[n].x) for n in chain_nodes]
        if any(b <= a + 1e-12 for a, b in zip(xs, xs[1:])):
            raise ValueError(
                f"钢束 {self.id} 的单元链节点 x 必须严格递增（当前 {xs}）")
        tol = max(1e-6, 1e-6 * max(abs(self.x0), abs(self.x1)))
        if abs(xs[0] - self.x0) > tol or abs(xs[-1] - self.x1) > tol:
            raise ValueError(
                f"钢束 {self.id} 的 x0/x1=({self.x0:g},{self.x1:g}) 与单元链"
                f"端点 x=({xs[0]:g},{xs[-1]:g}) 不一致")

        def tendon_z(x: float) -> float:
            if self.profile == "PARABOLIC":
                return self._par_z(x)
            _, seg, t = self._locate_x(x)
            a, b = self.points[seg], self.points[seg + 1]
            return a.z + (b.z - a.z) * t

        def tendon_y(x: float) -> float:
            if self.profile == "PARABOLIC":
                return self.y
            _, seg, t = self._locate_x(x)
            a, b = self.points[seg], self.points[seg + 1]
            return a.y + (b.y - a.y) * t

        for n, x in zip(chain_nodes, xs):
            by = float(node_by_id[n].y)
            ty = float(tendon_y(x))
            if not math.isfinite(ty):
                raise ValueError(
                    f"钢束 {self.id} 在 x={x:g} 处横向 y 必须为有限数")
            if abs(ty - by) > max(1e-6, 1e-6 * max(abs(ty), abs(by))):
                raise ValueError(
                    f"钢束 {self.id} 在 x={x:g} 处横向 y={ty:g} 与梁节点 y={by:g} "
                    "不一致；3D PROFILE 仅表达竖向偏心，不能冒充横向偏位")

        profile = [float(tendon_z(x) - float(node_by_id[n].z))
                   for n, x in zip(chain_nodes, xs)]
        if any(not math.isfinite(v) for v in profile):
            raise ValueError(f"钢束 {self.id} 的 PROFILE 计算得到非有限偏心距")
        # 单单元没有第二条边帮助内核辨别方向：内核按该单元 n1 -> n2 读取
        # PROFILE。上面的链路按较小 x 端出发，若与 n1 方向相反则把采样值反转。
        if len(chain_elems) == 1:
            only = elem_by_id[chain_elems[0]]
            if int(only.n1) != chain_nodes[0]:
                profile.reverse()
        return {
            "elems": chain_elems,
            "P": self.P,
            "e": 0.0,
            "s": 0.0,
            "profile": profile,
            "loss": self.loss,
            "loss_ref": self.loss_ref,
            "Ap": self.Ap,
            "fpk": self.fpk,
        }

    def candidate_row(self) -> list[str]:
        """表格化候选；失败时写明原因，不生成空候选。"""
        try:
            kw = self.prestress_kwargs()
        except ValueError as exc:
            return [self.id, "拒绝", "—", _r(self.P / 1e3, 1), "—", "—",
                    "—", str(exc)]
        loss = (f"LOSSREF={kw['loss_ref']}" if kw["loss_ref"] > 0
                else _r(float(kw["loss"]), 3))
        return [
            self.id, "可表达", _int_ranges(kw["elems"]),
            _r(float(kw["P"]) / 1e3, 1), _r(float(kw["e"]), 3),
            _r(float(kw["s"]), 3), loss,
            "候选仅作人工核对；需调用方显式构造 Prestress3D 才进入求解",
        ]


class LocalTendonPoint3D(BaseModel):
    """跨内归一化控制点：s∈[0,1]，e 为相对梁形心的竖向偏心 m（向上为正）。"""

    model_config = ConfigDict(extra="forbid")
    s: float = Field(ge=0.0, le=1.0, allow_inf_nan=False)
    e: float = Field(allow_inf_nan=False)


class LocalTendonProfile3D(BaseModel):
    """3D 梁格逐跨曲线束的归一化线形（Python-only，不写 ``.dat``）。

    ``PARABOLIC``：``e(s)=e0+(e1-e0)·s+4·sag·s(1-s)``，``sag`` 与
    ``Prestress3D.s`` 同号（向上为正）；``POLYLINE``：由 ``points`` 的
    ``(s,e)`` 控制点线性连接，``s`` 必须从 0 严格递增到 1。

    该对象只描述一跨内重复使用的归一化线形；建造器按每跨端点和梁节点
    实际里程采样成各跨逐节点 ``Prestress3D.profile``。它不修改模型、不写
    文件，也不自行进入求解。
    """

    model_config = ConfigDict(extra="forbid")
    profile: Literal["PARABOLIC", "POLYLINE"] = "PARABOLIC"
    e0: float = Field(default=0.0, allow_inf_nan=False)
    e1: float = Field(default=0.0, allow_inf_nan=False)
    sag: float = Field(default=0.0, allow_inf_nan=False)
    points: list[LocalTendonPoint3D] = Field(default_factory=list)

    @model_validator(mode="before")
    @classmethod
    def _normalize_profile_name(cls, data: Any) -> Any:
        if isinstance(data, Mapping):
            obj = dict(data)
            raw = obj.get("profile")
            if isinstance(raw, str):
                name = raw.strip().upper()
                if name == "PARABOLA":
                    name = "PARABOLIC"
                obj["profile"] = name
            return obj
        return data

    @model_validator(mode="after")
    def _check_shape(self) -> "LocalTendonProfile3D":
        if self.profile == "PARABOLIC":
            if self.points:
                raise ValueError(
                    "PARABOLIC 线形不接受 points；折线请写 profile=POLYLINE")
            return self
        if len(self.points) < 2:
            raise ValueError("POLYLINE 线形至少需要 2 个控制点")
        if any(abs(float(v)) > TOL for v in (self.e0, self.e1, self.sag)):
            raise ValueError(
                "POLYLINE 线形由 points 定义，不接受非零 e0/e1/sag")
        ss = [float(p.s) for p in self.points]
        if any(b <= a for a, b in zip(ss, ss[1:])):
            raise ValueError("POLYLINE 控制点 s 必须严格递增")
        if abs(ss[0]) > TOL or abs(ss[-1] - 1.0) > TOL:
            raise ValueError(
                "POLYLINE 控制点 s 必须从 0 开始、到 1 结束（归一化跨内里程）")
        return self

    def sample(self, s_values: Sequence[float]) -> list[float]:
        """按归一化跨内里程 ``s∈[0,1]`` 采样局部竖向偏心列表（m）。"""
        vals: list[float] = []
        for raw in s_values:
            try:
                s = float(raw)
            except (TypeError, ValueError) as exc:
                raise ValueError(f"钢束线形采样里程不是数值：{raw!r}") from exc
            if not math.isfinite(s) or s < -TOL or s > 1.0 + TOL:
                raise ValueError(
                    f"钢束线形采样里程 s={s:g} 超出归一化范围 [0,1]")
            s = min(1.0, max(0.0, s))
            if self.profile == "PARABOLIC":
                vals.append(
                    self.e0 + (self.e1 - self.e0) * s
                    + 4.0 * self.sag * s * (1.0 - s))
                continue
            seg = 0
            while (seg < len(self.points) - 2
                   and s > self.points[seg + 1].s + TOL):
                seg += 1
            a, b = self.points[seg], self.points[seg + 1]
            t = (s - a.s) / (b.s - a.s)
            vals.append(a.e + (b.e - a.e) * min(1.0, max(0.0, t)))
        return vals

    def max_abs_eccentricity(self) -> float:
        """跨内最大绝对局部偏心（m），供截面半高越界检查。"""
        if self.profile == "POLYLINE":
            return max(abs(float(p.e)) for p in self.points)
        candidates = [abs(self.e0), abs(self.e1)]
        if abs(self.sag) > 1e-15:
            s_vertex = 0.5 + (self.e1 - self.e0) / (8.0 * self.sag)
            if 0.0 < s_vertex < 1.0:
                candidates.append(abs(self.sample([s_vertex])[0]))
        return max(candidates)

    def to_tendon_def(self, *, id: str, label: str = "",
                      x0: float, x1: float, y: float = 0.0,
                      elems: list[int], P: float, loss: float = 1.0,
                      loss_ref: int = 0, Ap: float = 0.0,
                      Ep: float = 1.95e11, fpk: float = 0.0,
                      stage: int = 0, ordinal: int = 0) -> "TendonDef":
        """生成用于清单/几何审计的全局 ``TendonDef``（不进入求解）。"""
        common = dict(
            id=id, label=label, x0=float(x0), x1=float(x1), y=float(y),
            elems=list(elems), stage=int(stage), ordinal=int(ordinal),
            P=float(P), e=float(self.e0), loss=float(loss),
            loss_ref=int(loss_ref), Ap=float(Ap), Ep=float(Ep),
            fpk=float(fpk),
        )
        if self.profile == "PARABOLIC":
            return TendonDef(
                profile="PARABOLIC", z0=float(self.e0), z1=float(self.e1),
                sag=float(self.sag), **common)
        pts = [TendonPoint3D(
            x=float(x0) + float(p.s) * (float(x1) - float(x0)),
            y=float(y), z=float(p.e)) for p in self.points]
        poly_common = dict(common)
        poly_common["e"] = float(pts[0].z)
        return TendonDef(
            profile="POLYLINE", z0=float(pts[0].z), z1=float(pts[-1].z),
            sag=0.0, points=pts, **poly_common)


def parse_local_tendon_profile(value: Any) -> LocalTendonProfile3D | None:
    """解析 ``stage_tension_profile``（JSON 字符串、dict 或已建对象）。"""
    if value is None:
        return None
    if isinstance(value, LocalTendonProfile3D):
        return value
    if isinstance(value, str):
        text = value.strip()
        if not text:
            return None
        try:
            data = json.loads(text)
        except json.JSONDecodeError as exc:
            raise ValueError(
                f"钢束线形 JSON 解析失败：{exc.msg}"
                f"（第 {exc.lineno} 行第 {exc.colno} 列）") from exc
    elif isinstance(value, Mapping):
        data = dict(value)
    else:
        raise ValueError("钢束线形必须为 JSON 字符串或对象")
    if not isinstance(data, Mapping) or not data:
        raise ValueError("钢束线形 JSON 必须是非空对象")
    try:
        return LocalTendonProfile3D.model_validate(data)
    except ValidationError as exc:
        err = exc.errors()[0]
        loc = ".".join(str(v) for v in err.get("loc", ()))
        msg = str(err.get("msg", "无效")).removeprefix("Value error, ")
        etype = str(err.get("type", ""))
        if etype == "extra_forbidden":
            msg = "存在未知键"
        elif etype == "missing":
            msg = "缺少必填字段"
        elif etype == "literal_error":
            msg = "profile 只支持 PARABOLIC 或 POLYLINE"
        elif etype in ("finite_number", "float_parsing", "float_type"):
            msg = "必须为有限数值"
        elif etype in ("greater_than_equal", "less_than_equal"):
            msg = "超出允许范围 [0,1]"
        where = f"（{loc}）" if loc else ""
        raise ValueError(f"钢束线形配置无效{where}：{msg}") from exc


def apply_geometry_to_loss(tendon: TendonDef, loss: Any, *,
                           x: float | None = None,
                           tension_from: str = "start") -> dict[str, float]:
    """用 3D 钢束几何覆盖损失表的 theta/x/l（不触碰其余损失参数）。"""
    geo = tendon.loss_geometry(x=x, tension_from=tension_from)
    updates = {"theta": geo["theta"], "x": geo["x"], "l": geo["l"]}
    if isinstance(loss, dict):
        loss.update(updates)
    else:
        for k in updates:
            if not hasattr(loss, k):
                raise ValueError(f"损失参数对象缺少字段 {k}")
        for k, v in updates.items():
            setattr(loss, k, v)
    return geo


def generate_tendons(
    spans: list[tuple[float, float]],
    y_offsets: list[float],
    *,
    P: float,
    e: float,
    z0: float | None = None,
    sag: float = 0.0,
    elems_per_span: list[list[int]] | None = None,
    stage: int = 1,
    loss: float = 1.0,
    loss_ref: int = 0,
    Ap: float = 0.0,
    fpk: float = 0.0,
    Ep: float = 1.95e11,
    id_prefix: str = "T",
    label: str = "",
    start_index: int = 1,
    start_ordinal: int = 1,
) -> list[TendonDef]:
    """按跨与横向偏移批量生成抛物线束；编号、序号、阶段序号完全确定。

    ``z0`` 缺省取 ``e``，即把形心作为 z=0 参考；有纵横坡时应显式给全局
    几何高程，并保证同一束首尾等高，否则等效荷载候选会拒绝映射。
    """
    if not spans:
        raise ValueError("至少给一跨 (x0, x1)")
    if not y_offsets:
        raise ValueError("至少给一个横向偏移")
    if elems_per_span is not None and len(elems_per_span) != len(spans):
        raise ValueError("elems_per_span 必须与 spans 等长")
    if len({float(y) for y in y_offsets}) != len(y_offsets):
        raise ValueError("y_offsets 有重复，批量生成会产生重合钢束")
    z_start = e if z0 is None else z0
    out: list[TendonDef] = []
    idx = int(start_index)
    ordinal = int(start_ordinal)
    for si, (x0, x1) in enumerate(spans):
        elems = list(elems_per_span[si]) if elems_per_span is not None else []
        for yi, y in enumerate(y_offsets, 1):
            out.append(TendonDef(
                id=f"{id_prefix}{idx}",
                label=label or f"第{si + 1}跨第{yi}束",
                profile="PARABOLIC",
                x0=float(x0), x1=float(x1), y=float(y),
                z0=z_start, z1=z_start, sag=sag,
                elems=elems, stage=int(stage), ordinal=ordinal,
                P=P, e=e, loss=loss, loss_ref=loss_ref,
                Ap=Ap, fpk=fpk, Ep=Ep,
            ))
            idx += 1
            ordinal += 1
    return out


# ---------------------------------------------------------------- 辅助表


def schedule_table(tendons: list[TendonDef]) -> dict[str, Any]:
    rows = []
    for t in sorted(tendons, key=lambda x: (x.stage, x.ordinal, x.id)):
        rows.append([
            t.id,
            t.label or "—",
            f"{t.stage} / {t.ordinal}" if t.ordinal else str(t.stage),
            _r(t.x0, 2), _r(t.x1, 2), _r(t.y, 3),
            t.profile,
            _r(t.Ap * 1e6, 0),
            _r((t.fpk or DEFAULT_FPK) / 1e6, 0),
            _r(t.Ep / 1e9, 1),
            _r(t.P / 1e3, 1),
            f"LOSSREF={t.loss_ref}" if t.loss_ref > 0 else _r(t.loss, 3),
            _r(t.length(), 3),
        ])
    return {
        "title": "钢束几何清单（opt-in）",
        "headers": ["束号", "名称", "阶段/序号", "x0 (m)", "x1 (m)", "y (m)",
                    "线形", "Ap (mm²)", "fpk (MPa)", "Ep (GPa)",
                    "P (kN)", "loss", "束长 (m)"],
        "rows": rows,
        "note": ("束长按抛物线积分/折线逐段求和；Ap、fpk、Ep 只在本表与 "
                 "PSC 辅助表出现，不写 .dat、不参与求解。z0/z1/sag 见线形采样表。"),
    }


def profile_table(tendons: list[TendonDef], *, n_samples: int = 21) -> dict[str, Any]:
    rows: list[list[Any]] = []
    for t in tendons:
        for s in t.sample(n_samples):
            rows.append([t.id, _r(s["x"], 3), _r(s["y"], 3),
                         _r(s["z"], 4), _r(s["slope"], 6)])
    return {
        "title": "钢束中心线采样（设计辅助）",
        "headers": ["束号", "x (m)", "y (m)", "z (m)", "dz/dx"],
        "rows": rows,
        "note": ("按 x 等距采样；抛物线 z=z0+(z1-z0)t+4·sag·t(1-t)，"
                 "t=(x-x0)/(x1-x0)。采样只供布置核对，不反推等效荷载。"),
    }


def equivalence_table(tendons: list[TendonDef]) -> dict[str, Any]:
    return {
        "title": "钢束→FEM 等效荷载候选（需显式采用）",
        "headers": ["束号", "状态", "张拉单元链", "P (kN)", "e (m)", "s (m)",
                    "loss", "说明"],
        "rows": [t.candidate_row() for t in tendons],
        "note": ("只有 PARABOLIC、首尾等高、给了 elems 的束才给候选；"
                 "折线/空间姿态与两端不同偏心均显式拒绝，不做静默简化。"
                 "本表不自动写 .dat，须由调用方显式构造 Prestress3D。"),
    }


def _loss_value(loss: Any, key: str) -> float | None:
    raw = loss.get(key) if isinstance(loss, dict) else getattr(loss, key, None)
    if raw is None:
        return None
    try:
        v = float(raw)
    except (TypeError, ValueError):
        return None
    return v if math.isfinite(v) else None


def geometry_table(
    tendons: list[TendonDef],
    loss_tables: Mapping[int, Any] | None = None,
) -> dict[str, Any]:
    """钢束几何与 ``*PRESTRESS_LOSS`` 几何输入对照表（只读，不重算损失）。"""
    rows: list[list[Any]] = []
    for t in sorted(tendons, key=lambda x: (x.stage, x.ordinal, x.id)):
        g = t.loss_geometry()
        status = "未关联 LOSSREF"
        vals: tuple[float | None, float | None, float | None] = (None, None, None)
        if t.loss_ref > 0:
            if loss_tables is None:
                status = "未提供损失表"
            else:
                lt = loss_tables.get(t.loss_ref)
                if lt is None:
                    status = "LOSSREF 表缺失"
                else:
                    vals = (_loss_value(lt, "theta"), _loss_value(lt, "x"),
                            _loss_value(lt, "l"))
                    if any(v is None for v in vals):
                        status = "表内非有限/缺字段"
                    else:
                        vt, vx, vl = (float(vals[0]), float(vals[1]),
                                      float(vals[2]))
                        def _eq(a: float, b: float) -> bool:
                            return abs(a - b) <= max(1e-5, 1e-5 * max(abs(a), abs(b)))
                        if _eq(vt, g["theta"]) and _eq(vx, g["x"]) and _eq(vl, g["l"]):
                            status = "一致（全长）"
                        elif _eq(vl, g["l"]):
                            status = "x/θ 非全长或手填"
                        else:
                            status = "l 不一致（需核对）"
        rows.append([
            t.id, f"{t.stage} / {t.ordinal}", t.profile,
            _r(g["l"], 4), _r(g["theta"], 6), _r(g["theta_deg"], 3),
            str(g["kink_count"]), _r(t.chord_length(), 3),
            str(t.loss_ref) if t.loss_ref > 0 else "—",
            _r(vals[0], 6) if vals[0] is not None else "—",
            _r(vals[1], 4) if vals[1] is not None else "—",
            _r(vals[2], 4) if vals[2] is not None else "—",
            status,
        ])
    return {
        "title": "钢束几何与损失表几何输入核对（只读）",
        "headers": ["束号", "阶段/序号", "线形", "三维弧长 l (m)",
                    "累计转角 θ (rad)", "θ (°)", "折角数", "投影弦长 (m)",
                    "关联损失表", "表内 THETA (rad)", "表内 X (m)",
                    "表内 L (m)", "与几何核对"],
        "rows": rows,
        "note": (
            "三维弧长 l、累计转角 θ（含三维折角）与折角数按 TendonDef 解析"
            "几何计算（张拉端起点→远端全长）；表内 THETA/X/L 来自模型 "
            "*PRESTRESS_LOSS 输入。本表只比对几何量、不重算 σl1~σl6，也不改写"
            "损失表；中间截面或手填值会显示“非全长或手填”，l 不同会提示核对。"),
    }


def psc_check_table(
    tendons: list[TendonDef],
    stage_prestress: dict[tuple[int, int], dict[str, Any]] | None = None,
    *,
    control_ratio: float = DEFAULT_CONTROL_RATIO,
    final_active: Mapping[tuple[int, int], bool] | None = None,
    lifecycle_used: bool = False,
) -> dict[str, Any]:
    """把 FEM 同批 Pe 整理成应力/伸长量信息表；缺结果或面积就写“未做”。"""
    src = stage_prestress or {}
    rows: list[list[Any]] = []
    for t in sorted(tendons, key=lambda x: (x.stage, x.ordinal, x.id)):
        key = (t.stage, t.ordinal)
        rec = src.get(key) or {}
        pe = rec.get("Pe")
        pe_f = float(pe) if pe is not None else None
        released = bool(lifecycle_used and final_active is not None
                        and not final_active.get(key, True))
        if released:
            rows.append([
                t.id, f"{t.stage} / {t.ordinal}",
                _r(t.Ap * 1e6, 0) if t.Ap > 0.0 else "—",
                _r(pe_f / 1e3, 1) if pe_f is not None else "—",
                "—", "—", "—", "最终已放张（不评估）",
            ])
            continue
        if t.Ap <= 0.0:
            rows.append([t.id, f"{t.stage} / {t.ordinal}", "—",
                         _r(pe_f / 1e3, 1) if pe_f is not None else "—",
                         "—", "—", "—", "未做：未给 Ap"])
            continue
        if pe_f is None:
            rows.append([t.id, f"{t.stage} / {t.ordinal}",
                         _r(t.Ap * 1e6, 0), "—", "—", "—", "—",
                         "未做：无同阶段有效预加力结果"])
            continue
        fpk = t.fpk if t.fpk > 0 else DEFAULT_FPK
        limit = control_ratio * fpk
        sigma = pe_f / t.Ap
        elong = 0.5 * (t.P + pe_f) * t.length() / (t.Ap * t.Ep)
        rows.append([
            t.id, f"{t.stage} / {t.ordinal}", _r(t.Ap * 1e6, 0),
            _r(pe_f / 1e3, 1), _r(sigma / 1e6, 2), _r(limit / 1e6, 1),
            _r(elong * 1000.0, 2),
            "信息性通过" if sigma <= limit else "信息性超限",
        ])
    note = ("Pe 取自 FEM-Eigen stage prestress force 同批结果；"
            "σpe=Pe/Ap；弹性伸长量按平均力粗估 "
            "(P+Pe)·L/(2·Ap·Ep)，未计摩阻、锚具回缩、孔道偏差与温差。"
            + SCOPE_NOTE)
    if lifecycle_used:
        note += (" 模型含阶段束放张/重新激活：最终已放张束在状态列标为"
                 "不评估，不参与 σpe ≤ 0.75fpk 比较；动作审计见阶段预应力"
                 "生命周期表。")
    return {
        "title": "PSC 钢束应力与伸长量辅助表（信息性）",
        "headers": ["束号", "阶段/序号", "Ap (mm²)", "Pe (kN)",
                    "σpe (MPa)", "0.75fpk (MPa)", "弹性伸长量 (mm)", "状态"],
        "rows": rows,
        "note": note,
    }


def evolved_psc_check_table(
    tendons: list[TendonDef],
    stage_state: dict[str, Any] | None,
    *,
    control_ratio: float = DEFAULT_CONTROL_RATIO,
    final_active: Mapping[tuple[int, int], bool] | None = None,
    lifecycle_used: bool = False,
) -> dict[str, Any] | None:
    """STAGEEVOL=1 最后阶段当前状态 PSC 信息表；无有效状态时返回 None。"""
    state = stage_state or {}
    if state.get("status") != "state_ok" or not tendons:
        return None
    final: dict[tuple[int, int], dict[str, Any]] = {}
    for r in state.get("rows") or []:
        key = (int(r["tension_stage"]), int(r["id"]))
        old = final.get(key)
        if old is None or int(r["stage"]) > int(old["stage"]):
            final[key] = r
    subset = [t for t in tendons if (t.stage, t.ordinal) in final]
    if not subset:
        return None
    state_pe = {key: {"Pe": float(r["PE"])} for key, r in final.items()}
    # 模型生命周期与结果 ACTIVE=0 任一指最终放张，就不再把该束代入
    # σpe≤0.75fpk 的信息性比较；理论龄期 Pe 仍保留在表内。
    effective_active: dict[tuple[int, int], bool] = {}
    for key, r in final.items():
        model_ok = True if final_active is None else bool(final_active.get(key, True))
        state_ok = bool(r.get("active", True))
        effective_active[key] = model_ok and state_ok
    used_lifecycle = bool(
        lifecycle_used or any(not v for v in effective_active.values()))
    out = psc_check_table(
        subset, state_pe, control_ratio=control_ratio,
        final_active=effective_active, lifecycle_used=used_lifecycle)
    out["title"] = "PSC 钢束应力与伸长量辅助表（STAGEEVOL 最终状态，信息性）"
    note = (
        "Pe 取自 FEM-Eigen stage prestress state 的最后一阶段当前值（不是张拉"
        "阶段即时值）；σpe=Pe/Ap；弹性伸长量按平均力粗估 (P+Pe)·L/(2·Ap·Ep)，"
        "未计真实筋—混凝土协同、迭代耦合与规范合格判定。" + SCOPE_NOTE)
    if used_lifecycle:
        note += (" 模型含阶段束放张/重新激活（或结果行标 ACTIVE=0）：最终"
                 "已放张束在状态列标为不评估，不参与 σpe ≤ 0.75fpk 比较；"
                 "其理论龄期 Pe 仍保留。")
    out["note"] = note
    return out


def tables(
    tendons: list[TendonDef],
    stage_prestress: dict[tuple[int, int], dict[str, Any]] | None = None,
    *,
    n_samples: int = 21,
    loss_tables: Mapping[int, Any] | None = None,
    final_active: Mapping[tuple[int, int], bool] | None = None,
    lifecycle_used: bool = False,
) -> dict[str, dict[str, Any]]:
    """统一结果表入口；空束列表返回空字典，保证默认零污染。"""
    if not tendons:
        return {}
    return {
        "tendon_schedule_table": schedule_table(tendons),
        "tendon_geometry_table": geometry_table(tendons, loss_tables),
        "tendon_profile_table": profile_table(tendons, n_samples=n_samples),
        "tendon_equivalence_table": equivalence_table(tendons),
        "tendon_psc_table": psc_check_table(
            tendons, stage_prestress,
            final_active=final_active, lifecycle_used=lifecycle_used),
    }


if __name__ == "__main__":
    demo = generate_tendons(
        [(0.0, 20.0), (20.0, 40.0)], [0.0, 0.6],
        P=1.2e6, e=-0.2, sag=-0.4, elems_per_span=[[1, 2], [3, 4]],
        Ap=1400e-6, fpk=1.86e9)
    for key, tab in tables(demo).items():
        print(key, len(tab["rows"]), "行")
