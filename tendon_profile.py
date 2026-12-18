"""2D 预应力束分段控制点线形（第一版：LINE / PARABOLA）。

设计口径：s 为沿束所在梁链的累计里程，e 相对梁形心向上为正。内核旧
E1/E2/F 采用“向下为正”，本模块只在生成 ``Prestress2D.profile`` 时集中换号，
不让界面、数据表与内核各自记一套符号。
"""

from __future__ import annotations

import csv
import io
import math
from dataclasses import dataclass
from typing import Any, Iterable, Literal, Mapping

from pydantic import BaseModel, Field, field_validator, model_validator

TENDON_PROFILE_SCHEMA = "bridgestudio.tendon_profile"
TENDON_PROFILE_VERSION = 1


class TendonPoint(BaseModel):
    s: float
    e: float                       # 相对梁形心，向上为正

    @field_validator("s", "e")
    @classmethod
    def _finite(cls, v: float) -> float:
        if not math.isfinite(v):
            raise ValueError("控制点坐标必须有限")
        return float(v)


class TendonSegment(BaseModel):
    start: int
    end: int
    shape: Literal["LINE", "PARABOLA"] = "PARABOLA"
    sag: float = 0.0              # 相对两端弦线中点的附加偏心，向上为正

    @field_validator("sag")
    @classmethod
    def _finite_sag(cls, v: float) -> float:
        if not math.isfinite(v):
            raise ValueError("sag 必须有限")
        return float(v)

    @model_validator(mode="after")
    def _line_sag(self) -> "TendonSegment":
        if self.shape == "LINE" and self.sag != 0.0:
            raise ValueError("LINE 段的 sag 必须为 0")
        return self


class TendonProfile(BaseModel):
    schema_version: int = TENDON_PROFILE_VERSION
    id: int = 1
    name: str = ""
    reference: str = "beam_centroid"
    points: list[TendonPoint] = Field(min_length=2)
    segments: list[TendonSegment] = Field(default_factory=list)

    @model_validator(mode="after")
    def _validate_chain(self) -> "TendonProfile":
        if self.schema_version != TENDON_PROFILE_VERSION:
            raise ValueError(f"不支持的束线模式版本：{self.schema_version}")
        for a, b in zip(self.points, self.points[1:]):
            if b.s - a.s <= 1e-9:
                raise ValueError("控制点里程 s 必须严格递增")
        nseg = len(self.points) - 1
        if not self.segments:
            self.segments = [TendonSegment(start=i, end=i + 1, shape="PARABOLA", sag=0.0)
                             for i in range(nseg)]
        if len(self.segments) != nseg:
            raise ValueError("段数必须等于控制点数减 1")
        for i, seg in enumerate(self.segments):
            if seg.start != i or seg.end != i + 1:
                raise ValueError("segments 必须按控制点顺序逐段连续：0→1→…")
        return self

    @property
    def length(self) -> float:
        return self.points[-1].s - self.points[0].s

    def evaluate(self, s: float) -> tuple[float, int, float]:
        """返回 (e, segment_index, ξ)；范围外拒绝，不延长线。"""
        s = float(s)
        tol = 1e-9 * max(1.0, self.length)
        if s < self.points[0].s - tol or s > self.points[-1].s + tol:
            raise ValueError(f"里程 s={s:g} 超出束线范围 "
                             f"[{self.points[0].s:g}, {self.points[-1].s:g}]")
        for i, seg in enumerate(self.segments):
            a, b = self.points[seg.start], self.points[seg.end]
            if s <= b.s + tol:
                xi = min(1.0, max(0.0, (s - a.s) / (b.s - a.s)))
                e = a.e + (b.e - a.e) * xi
                if seg.shape == "PARABOLA":
                    e += 4.0 * seg.sag * xi * (1.0 - xi)
                return e, i, xi
        return self.points[-1].e, len(self.segments) - 1, 1.0

    # ---------------------------------------------------------- 几何微分/积分
    def _locate(self, s: float) -> tuple[float, int, float, TendonPoint, TendonPoint]:
        """定位到段与局部参数 xi，范围外拒绝（与 evaluate 同一段优先规则）。"""
        s = float(s)
        tol = 1e-9 * max(1.0, self.length)
        if s < self.points[0].s - tol or s > self.points[-1].s + tol:
            raise ValueError(f"里程 s={s:g} 超出束线范围 "
                             f"[{self.points[0].s:g}, {self.points[-1].s:g}]")
        s = min(self.points[-1].s, max(self.points[0].s, s))
        for i, seg in enumerate(self.segments):
            a, b = self.points[seg.start], self.points[seg.end]
            if s <= b.s + tol:
                xi = min(1.0, max(0.0, (s - a.s) / (b.s - a.s)))
                return s, i, xi, a, b
        return s, len(self.segments) - 1, 1.0, self.points[-2], self.points[-1]

    @staticmethod
    def _seg_slope(seg: TendonSegment, a: TendonPoint, b: TendonPoint,
                   xi: float) -> float:
        """段内 de/ds（e 向上为正、s 沿梁链）：LINE 常数，PARABOLA 线性。"""
        L = b.s - a.s
        slope0 = (b.e - a.e + 4.0 * float(seg.sag)) / L
        slope1 = (b.e - a.e - 4.0 * float(seg.sag)) / L
        return slope0 + (slope1 - slope0) * xi

    @staticmethod
    def _seg_arc(seg: TendonSegment, a: TendonPoint, b: TendonPoint,
                 xi: float) -> float:
        """段内从 0 到 xi 的**真实弧长** ∫sqrt(1+(de/ds)²)ds（解析闭式）。"""
        L = b.s - a.s
        if xi <= 0.0:
            return 0.0
        if seg.shape == "LINE":
            m = (b.e - a.e) / L
            return L * xi * math.hypot(1.0, m)
        sag = float(seg.sag)
        A = (b.e - a.e + 4.0 * sag) / L
        B = -8.0 * sag / L
        if abs(B) < 1e-15:
            return L * xi * math.hypot(1.0, A)

        def _F(u: float) -> float:
            return 0.5 * (u * math.hypot(1.0, u) + math.asinh(u))

        return L * (_F(A + B * xi) - _F(A)) / B

    def slope(self, s: float) -> float:
        """该里程处钢束线形斜率 de/ds（e 向上为正）。"""
        _, i, xi, a, b = self._locate(s)
        return self._seg_slope(self.segments[i], a, b, xi)

    def tangent_angle(self, s: float) -> float:
        """该里程处切线角 atan(de/ds)，弧度。"""
        return math.atan(self.slope(s))

    def arc_length(self, s: float) -> float:
        """从束线起点到里程 s 的真实弧长（m，解析闭式，不做细分近似）。"""
        s, i, xi, _, _ = self._locate(s)
        total = 0.0
        for j, seg in enumerate(self.segments):
            a, b = self.points[seg.start], self.points[seg.end]
            if j < i:
                total += self._seg_arc(seg, a, b, 1.0)
            elif j == i:
                total += self._seg_arc(seg, a, b, xi)
                break
        return total

    def _turn_from_start(self, s: float) -> float:
        """从起点到 s 的累计绝对切线转角（rad，计入控制点处的非相切折角）。"""
        s, i, xi, _, _ = self._locate(s)
        total = 0.0
        prev_end_slope: float | None = None
        for j, seg in enumerate(self.segments):
            a, b = self.points[seg.start], self.points[seg.end]
            m0 = self._seg_slope(seg, a, b, 0.0)
            m1 = self._seg_slope(seg, a, b, 1.0)
            if j > 0 and prev_end_slope is not None:
                total += abs(math.atan(m0) - math.atan(prev_end_slope))
            if j < i:
                total += abs(math.atan(m1) - math.atan(m0))
            elif j == i:
                m = self._seg_slope(seg, a, b, xi)
                total += abs(math.atan(m) - math.atan(m0))
                break
            prev_end_slope = m1
        return total

    def turning_angle(self, s: float) -> float:
        """从起点到 s 的累计绝对切线转角（rad）；段内为 |Δatan(e')|，控制点处计入折角。"""
        return self._turn_from_start(s)

    def kinks(self, tol: float = 1e-9) -> list[tuple[float, float]]:
        """返回控制点处切线不连续（折角）列表：[(里程 s, 折角 rad), ...]。"""
        out: list[tuple[float, float]] = []
        for j in range(1, len(self.segments)):
            prev, cur = self.segments[j - 1], self.segments[j]
            a, b = self.points[prev.start], self.points[prev.end]
            c, d = self.points[cur.start], self.points[cur.end]
            m_prev = self._seg_slope(prev, a, b, 1.0)
            m_next = self._seg_slope(cur, c, d, 0.0)
            ang = abs(math.atan(m_next) - math.atan(m_prev))
            if ang > tol:
                out.append((float(self.points[j].s), ang))
        return out

    def geometry(self, s: float, *, tension_from: str = "start") -> "TendonGeometry":
        """返回里程 s 的完整线形几何（e、斜率、切线角、累计转角与弧长）。

        ``tension_from='start'`` 表示从 s=0 张拉，``'end'`` 表示从 s=末端张拉；
        ``arc_length_m`` 与 ``turning_angle_rad`` 均从张拉端计到截面 s。
        默认 ``loss_geometry()`` 取远端全截面（σl1 最大，保守）。
        """
        tf = str(tension_from).strip().lower()
        if tf not in ("start", "end"):
            raise ValueError("tension_from 只能是 'start' 或 'end'")
        s_val, i, xi, a, b = self._locate(s)
        seg = self.segments[i]
        e = a.e + (b.e - a.e) * xi
        if seg.shape == "PARABOLA":
            e += 4.0 * float(seg.sag) * xi * (1.0 - xi)
        m = self._seg_slope(seg, a, b, xi)
        arc_from = self.arc_length(s_val)
        total_arc = self.arc_length(self.points[-1].s)
        turn_from = self._turn_from_start(s_val)
        total_turn = self._turn_from_start(self.points[-1].s)
        if tf == "start":
            x, theta = arc_from, turn_from
        else:
            x = max(0.0, total_arc - arc_from)
            theta = max(0.0, total_turn - turn_from)
        return TendonGeometry(
            s=float(s_val), e=float(e), segment=i, slope=float(m),
            tangent_angle_rad=float(math.atan(m)),
            arc_length_m=float(x), turning_angle_rad=float(theta),
            total_arc_length_m=float(total_arc),
            total_turning_angle_rad=float(total_turn),
            tension_from=tf)

    def loss_geometry(self, s: float | None = None, *,
                      tension_from: str = "start") -> dict[str, float]:
        """给 ``*PRESTRESS_LOSS`` 的几何输入：theta(rad)、x(m)、l(m)。

        默认 ``s=None`` 取张拉端到远端全截面（σl1 最大、对压应力偏保守）；
        指定 ``s`` 可取任意计算截面。``x`` 用真实曲线弧长，不是梁链投影里程；
        ``l`` 为束线总弧长；theta 含控制点处非相切折角。
        """
        tf = str(tension_from).strip().lower()
        if tf not in ("start", "end"):
            raise ValueError("tension_from 只能是 'start' 或 'end'")
        if s is None:
            s = self.points[-1].s if tf == "start" else self.points[0].s
        g = self.geometry(s, tension_from=tf)
        return {
            "s": g.s, "e": g.e, "slope": g.slope,
            "tangent_angle_rad": g.tangent_angle_rad,
            "theta": g.turning_angle_rad,
            "theta_deg": math.degrees(g.turning_angle_rad),
            "x": g.arc_length_m,
            "l": g.total_arc_length_m,
            "total_turning_angle_rad": g.total_turning_angle_rad,
            "kink_count": len(self.kinks()),
        }

    def sample(self, stations: list[float], *, max_error: float = 0.002,
               max_step: float | None = None, max_depth: int = 12) -> list["TendonSample"]:
        """按指定梁节点里程采样；对曲率段按弦线误差自适应补点。"""
        if max_error <= 0:
            raise ValueError("max_error 必须 > 0")
        s0, s1 = self.points[0].s, self.points[-1].s
        req = sorted({min(s1, max(s0, float(s))) for s in stations})
        req = sorted(set(req + [s0, s1]))
        chosen = set(req)
        # 对每对已知采样点，若段内曲线偏离端点弦线过大或步长过大则递归补中点。
        def refine(a: float, b: float, depth: int) -> None:
            if b - a <= 1e-12:
                return
            mid = 0.5 * (a + b)
            ea = self.evaluate(a)[0]; eb = self.evaluate(b)[0]
            em = self.evaluate(mid)[0]
            error = abs(em - 0.5 * (ea + eb))
            too_long = max_step is not None and (b - a) > max_step + 1e-12
            if depth < max_depth and (error > max_error or too_long):
                chosen.add(mid)
                refine(a, mid, depth + 1); refine(mid, b, depth + 1)
        for a, b in zip(req, req[1:]):
            refine(a, b, 0)
        out: list[TendonSample] = []
        for s in sorted(chosen):
            e, seg, _ = self.evaluate(s)
            out.append(TendonSample(s=s, e=e, segment=seg))
        return out

    def to_dict(self) -> dict[str, Any]:
        return {"schema": TENDON_PROFILE_SCHEMA,
                "schema_version": self.schema_version, **self.model_dump()}

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> "TendonProfile":
        if not isinstance(d, dict) or d.get("schema") != TENDON_PROFILE_SCHEMA:
            raise ValueError("不是 bridgestudio.tendon_profile 文件")
        return cls.model_validate({k: v for k, v in d.items() if k != "schema"})

    @classmethod
    def from_kernel_legacy(cls, *, length: float, e1_down: float,
                           e2_down: float, sag_down: float = 0.0,
                           id: int = 1, name: str = "") -> "TendonProfile":
        """把旧 E1/E2/F（向下为正）转换为统一向上为正的快捷线形。"""
        return cls(
            id=id, name=name,
            points=[TendonPoint(s=0.0, e=-float(e1_down)),
                    TendonPoint(s=float(length), e=-float(e2_down))],
            segments=[TendonSegment(start=0, end=1, shape="PARABOLA",
                                    sag=-float(sag_down))])

    @classmethod
    def from_rows(cls, rows: list[dict[str, Any]], *, id: int = 1,
                  name: str = "") -> "TendonProfile":
        """由界面/CSV 行构造：首行的 shape/sag 忽略，后续每行描述前一段。"""
        if not isinstance(rows, list) or len(rows) < 2:
            raise ValueError("至少需要两个控制点")
        pts: list[TendonPoint] = []
        segs: list[TendonSegment] = []
        for i, row in enumerate(rows):
            if not isinstance(row, dict):
                raise ValueError(f"第 {i + 1} 个控制点不是对象")
            try:
                pt = TendonPoint(s=row["s"], e=row["e"])
            except (KeyError, TypeError, ValueError) as exc:
                raise ValueError(f"第 {i + 1} 个控制点缺少有效 s/e") from exc
            pts.append(pt)
            if i > 0:
                shape = str(row.get("shape") or "PARABOLA").upper()
                try:
                    segs.append(TendonSegment(
                        start=i - 1, end=i, shape=shape,
                        sag=float(row.get("sag", 0.0) or 0.0)))
                except (TypeError, ValueError) as exc:
                    raise ValueError(f"第 {i + 1} 行曲线段非法：{exc}") from exc
        return cls(id=id, name=name, points=pts, segments=segs)

    def to_rows(self) -> list[dict[str, Any]]:
        rows: list[dict[str, Any]] = []
        for i, p in enumerate(self.points):
            seg = self.segments[i - 1] if i > 0 else None
            rows.append({"s": p.s, "e": p.e,
                         "shape": seg.shape if seg else "PARABOLA",
                         "sag": seg.sag if seg else 0.0})
        return rows


@dataclass(frozen=True)
class TendonSample:
    s: float
    e: float
    segment: int


@dataclass(frozen=True)
class TendonGeometry:
    """钢束线形在某里程的几何量（s/e 向上为正；长度 m，角度 rad）。"""

    s: float
    e: float
    segment: int
    slope: float
    tangent_angle_rad: float
    arc_length_m: float
    turning_angle_rad: float
    total_arc_length_m: float
    total_turning_angle_rad: float
    tension_from: str = "start"


def _element_chain_stations(spec: Any, elems: list[int]) -> tuple[list[float], float]:
    nodes = {int(n.id): n for n in spec.nodes}
    elements = {int(e.id): e for e in spec.elements}
    if not elems:
        raise ValueError("ELEM 列表为空")
    chain: list[int] = []
    for i, eid in enumerate(elems):
        e = elements.get(int(eid))
        if e is None:
            raise ValueError(f"预应力束引用了不存在的单元 {eid}")
        n1, n2 = int(e.n1), int(e.n2)
        if i == 0:
            chain = [n1, n2]
        else:
            if n1 != chain[-1]:
                raise ValueError("预应力束 ELEM 必须按节点顺序连续")
            chain.append(n2)
    stations = [0.0]
    for a, b in zip(chain, chain[1:]):
        na, nb = nodes[a], nodes[b]
        stations.append(stations[-1] + math.hypot(float(nb.x - na.x),
                                                  float(nb.y - na.y)))
    return stations, stations[-1]


def apply_to_tendon(profile: TendonProfile, tendon: Any, spec: Any) -> list[float]:
    """把控制点线形离散到 tendon.elems 的每个梁节点并写回 kernel profile。"""
    stations, length = _element_chain_stations(spec, list(tendon.elems))
    tol = max(1e-6, 1e-4 * length)
    if abs(profile.points[0].s) > tol or abs(profile.points[-1].s - length) > tol:
        raise ValueError(
            f"束线里程范围 [{profile.points[0].s:g}, {profile.points[-1].s:g}] "
            f"与梁链长度 {length:g} m 不一致")
    # 内核 PROFILE 契约要求单元数+1 个节点值，节点值直接由解析曲线求取。
    # 结构网格之间的曲线由相邻筋段弦线近似；当前第一版不在梁单元内部
    # 追加无对应梁节点的独立筋节点，避免把高阶嵌入关系伪装成已有能力。
    kernel_profile = [-profile.evaluate(s)[0] for s in stations]
    tendon.method = "TENDON"
    tendon.F = 0.0
    tendon.E1 = kernel_profile[0]
    tendon.E2 = kernel_profile[-1]
    tendon.profile = kernel_profile
    if hasattr(tendon, "tendon_profile"):
        tendon.tendon_profile = profile.to_dict()
    return kernel_profile


def apply_geometry_to_loss(profile: TendonProfile, loss: Any, *,
                           s: float | None = None,
                           tension_from: str = "start") -> dict[str, float]:
    """用束线几何覆盖损失表的 ``theta / x / l``（不触碰其余损失参数）。

    只更新与束线几何直接相关的三个量：累计转角 theta（rad）、张拉端至截面
    真实弧长 x（m）与束线总弧长 l（m）；``mu``、``k``、``delta_l``、``sigma_con``
    等仍由工程师显式填写，内核 ``computePrestressLosses`` 仍是唯一损失公式。
    ``loss`` 可为 dict 或带 theta/x/l 属性的对象（如 ``PrestressLoss2D``）。
    """
    geo = profile.loss_geometry(s=s, tension_from=tension_from)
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


def _loss_value(loss: Any, key: str) -> float | None:
    raw = loss.get(key) if isinstance(loss, dict) else getattr(loss, key, None)
    if raw is None:
        return None
    try:
        v = float(raw)
    except (TypeError, ValueError):
        return None
    return v if math.isfinite(v) else None


def geometry_table_2d(prestresses: Iterable[Any],
                      loss_tables: Mapping[int, Any] | None = None
                      ) -> dict[str, Any]:
    """2D 控制点束线几何与 *PRESTRESS_LOSS 几何输入核对表（只读）。

    只列显式带 tendon_profile 的 Prestress2D；E1/E2/F 快捷束不由本表近似反推。
    不重算 σl1~σl6，也不改写损失表。
    """
    rows: list[list[Any]] = []
    for ps in prestresses:
        raw = getattr(ps, "tendon_profile", None)
        if not raw:
            continue
        pid = getattr(ps, "id", "?")
        try:
            prof = (raw if isinstance(raw, TendonProfile)
                    else TendonProfile.from_dict(raw))
            g = prof.loss_geometry()
        except Exception:  # noqa: BLE001
            rows.append([str(pid), "—", "—", "—", "—", "—", "—",
                         "—", "—", "—", "—", "轮廓定义非法"])
            continue
        counts: dict[str, int] = {}
        for seg in prof.segments:
            counts[seg.shape] = counts.get(seg.shape, 0) + 1
        shape_txt = "+".join(f"{k}×{v}" for k, v in sorted(counts.items()))
        lref = int(getattr(ps, "loss_ref", 0) or 0)
        status = "未关联 LOSSREF"
        vals: tuple[float | None, float | None, float | None] = (None, None, None)
        if lref > 0:
            if loss_tables is None:
                status = "未提供损失表"
            else:
                lt = loss_tables.get(lref)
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

                        if (_eq(vt, g["theta"]) and _eq(vx, g["x"])
                                and _eq(vl, g["l"])):
                            status = "一致（全长）"
                        elif _eq(vl, g["l"]):
                            status = "x/θ 非全长或手填"
                        else:
                            status = "l 不一致（需核对）"
        rows.append([
            str(pid), shape_txt,
            f"{g['l']:.4f}", f"{g['theta']:.6f}", f"{g['theta_deg']:.3f}",
            str(g["kink_count"]), f"{prof.length:.3f}",
            str(lref) if lref > 0 else "—",
            f"{vals[0]:.6f}" if vals[0] is not None else "—",
            f"{vals[1]:.4f}" if vals[1] is not None else "—",
            f"{vals[2]:.4f}" if vals[2] is not None else "—",
            status,
        ])
    if not rows:
        return {}
    return {
        "title": "2D 控制点束线几何与损失表几何输入核对（只读）",
        "headers": ["束号", "线形段", "弧长 l (m)", "累计转角 θ (rad)",
                    "θ (°)", "折角数", "投影弦长 (m)", "关联损失表",
                    "表内 THETA (rad)", "表内 X (m)", "表内 L (m)",
                    "与几何核对"],
        "rows": rows,
        "note": (
            "2D 控制点束线（LINE/PARABOLA）按解析几何计算真实弧长 l、累计转角 θ"
            "（含控制点折角）与折角数（张拉端起点→远端全长）；表内 THETA/X/L 来自"
            "*PRESTRESS_LOSS 输入。本表只比对几何量、不重算 σl1~σl6，也不改写损失表；"
            "中间截面或手填值显示“x/θ 非全长或手填”，l 不同提示核对。E1/E2/F 快捷"
            "束不由本表近似反推。"),
    }


def preview_figure(profile: TendonProfile, title: str | None = None):
    """轻量预览：梁形心水平线、束线、控制点。"""
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(8, 2.4))
    ax.axhline(0.0, color="#666666", lw=1.0, label="梁形心参考线")
    n = 201
    xs = [profile.points[0].s + profile.length * i / (n - 1) for i in range(n)]
    ys = [profile.evaluate(s)[0] for s in xs]
    ax.plot(xs, ys, color="#B33A3A", lw=1.8, label="钢束线形")
    ax.scatter([p.s for p in profile.points], [p.e for p in profile.points],
               color="#B33A3A", s=22, zorder=3)
    ax.set_xlabel("沿梁链累计里程 s (m)")
    ax.set_ylabel("相对形心偏心 e (m，向上为正)")
    ax.set_title(title or profile.name or f"预应力束 #{profile.id}")
    ax.grid(alpha=0.25); ax.legend(loc="best", fontsize=8)
    fig.tight_layout()
    return fig


def points_csv(profile: TendonProfile) -> str:
    buf = io.StringIO()
    w = csv.writer(buf, lineterminator="\n")
    w.writerow(["s", "e", "shape", "sag"])
    for row in profile.to_rows():
        w.writerow([row["s"], row["e"], row["shape"], row["sag"]])
    return buf.getvalue()
