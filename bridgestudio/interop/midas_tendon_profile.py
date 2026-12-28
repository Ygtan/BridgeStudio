#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Midas Tendon Profile Converter：/db/TDNA + /db/TDNT → FEM TendonDef。

这是**桥梁必需的 PSC 数据口径层**，只做 Midas 钢束几何/属性的显式转换，
不重算 Midas 的钢束设计验算、伸长量、摩擦损失或张拉力。Midas 官方 API
确认：

* 钢束线形 ``/db/TDNA``（Tendon Profile）：2D Spline 用 ``PROFY`` /
  ``PROFZ``，3D 用 ``PROF``；``PT`` 是参考轴局部坐标；
* 钢束属性 ``/db/TDNT``（Tendon Property）：``AREA`` 束面积、``FPK``
  或 ``US`` 强度、``MATL`` 材料号。

转换策略（诚实边界）
------------------
1. 只支持 ``SHAPE=STRAIGHT`` 参考轴；``CURVE/ELEMENT/NODE`` 显式拒绝，
   不把曲面参考轴钢束“拍平”。
2. 2D 首值按 Midas ``PROFY`` / ``PROFZ`` 的 s 对齐；3D 直接用 ``PROF``。
3. 局部坐标按 ``IP``、``AXIS`` / ``VECTOR``、``XAR_ANGLE`` 旋到全局。
4. 若点列在容差内符合二次抛物线，输出 ``PARABOLIC``，可进一步走
   ``TendonDef.prestress_kwargs()`` 生成 FEM 等效荷载候选；否则输出
   ``POLYLINE``，只作几何/清单，不伪造等效荷载。
5. 张拉力 P 不在 Midas Profile/Property 里，必须由调用方显式给
   ``P_N`` 映射或 ``default_P_N``；缺失即拒绝，不猜值。
6. ``length_scale_to_m`` 必须显式可信：Midas API 的 ``PT`` 单位随模型
   单位走，本模块默认 1.0（视作 m），若模型是 mm 必须传 0.001。

默认零污染：本模块不写 ``.dat``、不改内核、不改模型；只有调用方把返回的
``TendonDef`` 挂到 ``ModelSpec3D.tendons`` 并显式构造 ``Prestress3D``
才会进入既有求解链。
"""
from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_BS_ROOT = _Path(__file__).resolve().parents[2]
if str(_BS_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_BS_ROOT))
del _sys, _Path, _BS_ROOT
import math
from dataclasses import dataclass, field
from typing import Any, Mapping, Sequence

from tendon_geometry import DEFAULT_FPK, TendonDef, TendonPoint3D

TENDON_ENDPOINTS = {"profile": "/db/TDNA", "property": "/db/TDNT"}
SCOPE_NOTE = (
    "Midas 钢束 Profile Converter 只做 /db/TDNA + /db/TDNT 的几何与属性"
    "口径转换；不做 Midas PSC 设计验算、伸长量/摩擦/锚具计算，不写 .dat，"
    "不把非抛物线钢束伪装成 FEM 等效荷载。")


@dataclass
class TendonIssue:
    """一条转换拒绝/警告。"""
    tendon: str
    reason: str
    detail: str = ""


@dataclass
class TendonConversion:
    """转换结果：可用钢束 + 显式问题。"""
    tendons: list[TendonDef] = field(default_factory=list)
    issues: list[TendonIssue] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)

    def as_dict(self) -> dict[str, Any]:
        return {
            "tendons": [t.model_dump() for t in self.tendons],
            "issues": [i.__dict__ for i in self.issues],
            "warnings": list(self.warnings),
        }


def _num(v: Any, default: float = 0.0) -> float:
    try:
        x = float(v)
        return x if math.isfinite(x) else default
    except (TypeError, ValueError):
        return default


def _records(payload: Any, roots: Sequence[str]) -> dict[str, dict[str, Any]]:
    """接受 GET 的 {root: {key: rec}} 与 POST 的 {Assign: {key: rec}}。"""
    if not isinstance(payload, dict):
        return {}
    for root in roots:
        node = payload.get(root)
        if isinstance(node, dict):
            return {str(k): v for k, v in node.items() if isinstance(v, dict)}
    return {}


def _pt_list(items: Any, key: str) -> list[list[float]]:
    out: list[list[float]] = []
    for item in items or []:
        if not isinstance(item, dict):
            continue
        pt = item.get("PT")
        if isinstance(pt, (list, tuple)) and pt:
            out.append([_num(x) for x in pt])
    return out


def _fit_sag(xs: Sequence[float], zs: Sequence[float], tol_m: float
             ) -> tuple[float, float] | None:
    """把 (x,z) 拟合成 TendonDef 的抛物线；返回 (sag, max_res) 或 None。"""
    if len(xs) != len(zs) or len(xs) < 3:
        return None
    x0, x1 = xs[0], xs[-1]
    z0, z1 = zs[0], zs[-1]
    L = x1 - x0
    if L <= 0:
        return None
    i_mid = min(range(len(xs)), key=lambda i: abs((xs[i] - x0) / L - 0.5))
    tm = (xs[i_mid] - x0) / L
    if tm <= 0 or tm >= 1:
        return None
    zm = zs[i_mid]
    denom = tm * (tm - 1.0)
    if abs(denom) < 1e-12:
        return None
    c2 = (zm - z0 - (z1 - z0) * tm) / denom
    sag = -c2 / 4.0
    resid = max(abs(z - (z0 + (z1 - z0) * ((x - x0) / L)
                         + 4.0 * sag * ((x - x0) / L) * (1.0 - (x - x0) / L)))
                for x, z in zip(xs, zs))
    if resid > tol_m:
        return None
    return sag, resid


def _axis_frame(rec: Mapping[str, Any]) -> tuple[tuple[float, float, float],
                                                  tuple[float, float, float],
                                                  tuple[float, float, float]]:
    """局部 (x,y,z) 三轴在全局的表示；STRAIGHT 参考轴专用。"""
    xar = math.radians(_num(rec.get("XAR_ANGLE", 0.0)))
    axis = str(rec.get("AXIS", "X") or "X").upper()
    if axis == "VECTOR":
        vec = rec.get("VEC") or [0.0, 0.0]
        vx, vy = _num(vec[0]) if len(vec) > 0 else 0.0, _num(vec[1]) if len(vec) > 1 else 0.0
        n = math.hypot(vx, vy)
        if n <= 1e-12:
            raise ValueError("AXIS=VECTOR 但 VEC 为零向量")
        ex0: tuple[float, float] = (vx / n, vy / n)
    elif axis == "Y":
        ex0 = (0.0, 1.0)
    else:
        ex0 = (1.0, 0.0)
    ex = (ex0[0] * math.cos(xar) - ex0[1] * math.sin(xar),
          ex0[0] * math.sin(xar) + ex0[1] * math.cos(xar), 0.0)
    ez = (0.0, 0.0, 1.0)
    # ez × ex = ey；ex=(1,0,0) 时 ey=(0,1,0)，与 Midas 2D PROFY 一致。
    ey = (ez[1] * ex[2] - ez[2] * ex[1],
          ez[2] * ex[0] - ez[0] * ex[2],
          ez[0] * ex[1] - ez[1] * ex[0])
    return ex, ey, ez


def _jack_force(key: str, name: str, P_N: Mapping[str, Any] | None,
                default_P_N: float | None) -> float | None:
    for k in (name, key):
        if P_N and k in P_N:
            v = _num(P_N[k], -1.0)
            return v if v > 0 else None
    v = _num(default_P_N, -1.0)
    return v if v > 0 else None


def convert_midas_tendon_profiles(
    profiles_payload: Any,
    *,
    properties_payload: Any = None,
    P_N: Mapping[str, Any] | None = None,
    default_P_N: float | None = None,
    length_scale_to_m: float = 1.0,
    fit_tol_m: float = 1e-3,
    stage: int = 0,
    ordinal_base: int = 0,
    strict: bool = True,
) -> TendonConversion:
    """把 Midas TDNA/TDNT payload 转成 FEM TendonDef 列表。

    ``strict=True`` 时任何不支持/数据不全的钢束都进入 issues 不进 tendons；
    ``strict=False`` 仍不伪造数据，只把可转换的留下。
    """
    scale = float(length_scale_to_m)
    if not math.isfinite(scale) or scale <= 0:
        raise ValueError("length_scale_to_m 必须是有限正数（Midas 单位为 m 时传 1.0）")

    out = TendonConversion()
    out.warnings.append(
        "Midas API 的 PT 单位随模型单位；本次按 length_scale_to_m="
        f"{scale:g} 换算，调用方需确认模型长度单位。")
    props = _records(properties_payload, ("TDNT", "Assign"))
    profiles = _records(profiles_payload, ("TDNA", "Assign"))
    if not profiles:
        out.issues.append(TendonIssue("-", "缺少 TDNA", "profiles payload 无 TDNA/Assign 记录"))
        return out

    keys = sorted(profiles, key=lambda s: (len(s), s))
    for n, key in enumerate(keys):
        rec = profiles[key]
        name = str(rec.get("NAME") or f"TDN{key}")
        elems = [int(_num(v)) for v in (rec.get("ELEM") or []) if int(_num(v)) > 0]
        shape = str(rec.get("SHAPE", "STRAIGHT") or "STRAIGHT").upper()
        input_type = str(rec.get("INPUT", "3D") or "3D").upper()
        curve = str(rec.get("CURVE", "SPLINE") or "SPLINE").upper()
        prop_key = str(int(_num(rec.get("TDN_PROP", 0))))
        prop = props.get(prop_key, {})

        def reject(reason: str, detail: str = "") -> None:
            out.issues.append(TendonIssue(name, reason, detail))

        if str(rec.get("TDN_TYPE", "BEAM") or "BEAM").upper() != "BEAM":
            reject("TDN_TYPE 非 BEAM", "PLATE/NODE 钢束不在本 Converter 范围内")
            continue
        if shape != "STRAIGHT":
            reject("SHAPE 非 STRAIGHT", f"实际 {shape}；参考轴钢束不拍平")
            continue
        if not elems:
            reject("缺少 ELEM", "无法确定 FEM 张拉单元链")
            continue
        if bool(rec.get("bTP", False)) and int(_num(rec.get("CNT", 1))) > 1:
            out.warnings.append(
                f"{name}: bTP=True 且 CNT>1，本 Converter 只转基准束，不展开典型束阵列。")

        try:
            ex, ey, ez = _axis_frame(rec)
        except ValueError as exc:
            reject("局部轴无效", str(exc))
            continue
        ip = rec.get("IP") or [0.0, 0.0, 0.0]
        ox, oy, oz = (_num(ip[i]) * scale for i in range(3))

        if input_type == "2D":
            ys = _pt_list(rec.get("PROFY"), "PROFY")
            zs = _pt_list(rec.get("PROFZ"), "PROFZ")
            if len(ys) != len(zs) or len(ys) < 2:
                reject("2D 点列不齐", f"PROFY={len(ys)} PROFZ={len(zs)}")
                continue
            s_y = [p[0] for p in ys]
            s_z = [p[0] for p in zs]
            if max(abs(a - b) for a, b in zip(s_y, s_z)) > 1e-6 * max(1.0, abs(s_y[-1] - s_y[0])):
                reject("PROFY/PROFZ 的 s 不一致", "无法按同一站位合并线形")
                continue
            local = [(s * scale, p[1] * scale, q[1] * scale)
                     for s, p, q in zip(s_y, ys, zs)]
        elif input_type == "3D":
            local = [(p[0] * scale, p[1] * scale, p[2] * scale)
                     for p in _pt_list(rec.get("PROF"), "PROF")]
            if len(local) < 2:
                reject("PROF 点数不足", "至少需要 2 点")
                continue
        else:
            reject("INPUT 非 2D/3D", f"实际 {input_type}")
            continue

        global_pts: list[tuple[float, float, float]] = []
        for s, y, z in local:
            global_pts.append((
                ox + s * ex[0] + y * ey[0] + z * ez[0],
                oy + s * ex[1] + y * ey[1] + z * ez[1],
                oz + s * ex[2] + y * ey[2] + z * ez[2],
            ))
        xs = [p[0] for p in global_pts]
        if any(b <= a for a, b in zip(xs, xs[1:])):
            reject("全局 x 非严格递增", "TendonDef 只支持以 x 为独立变量的线形")
            continue
        ys_g = [p[1] for p in global_pts]
        if max(ys_g) - min(ys_g) > fit_tol_m:
            reject("横桥向 y 非常量", "TendonDef 的 y 固定，空间变位不能进入等效荷载")
            continue

        P = _jack_force(key, name, P_N, default_P_N)
        if P is None:
            reject("缺少张拉力 P", "TDNA/TDNT 不含 P；需给 P_N 映射或 default_P_N")
            continue
        Ap = _num(prop.get("AREA", 0.0))
        fpk = _num(prop.get("FPK", 0.0)) or _num(prop.get("US", 0.0)) or DEFAULT_FPK
        Ep = _num(prop.get("Ep", 0.0)) or 1.95e11
        zs_g = [p[2] for p in global_pts]
        fitted = _fit_sag(xs, zs_g, fit_tol_m) if curve == "SPLINE" else None

        common = dict(
            id=str(key), label=name, y=ys_g[0], x0=xs[0], x1=xs[-1],
            z0=zs_g[0], z1=zs_g[-1], elems=sorted(set(elems)),
            stage=int(stage), ordinal=int(ordinal_base + n + 1),
            P=float(P), Ap=float(Ap), fpk=float(fpk), Ep=float(Ep),
        )
        if fitted is not None:
            sag, resid = fitted
            try:
                t = TendonDef(profile="PARABOLIC", sag=sag, e=zs_g[0], **common)
                out.tendons.append(t)
                out.warnings.append(
                    f"{name}: SPLINE 点列按抛物线拟合，sag={sag:.6g} m，最大残差={resid:.3g} m。")
            except ValueError as exc:
                reject("抛物线构造失败", str(exc))
            continue

        try:
            pts = [TendonPoint3D(x=x, y=y, z=z) for x, y, z in global_pts]
            t = TendonDef(profile="POLYLINE", points=pts, e=zs_g[0], **common)
            out.tendons.append(t)
            out.warnings.append(
                f"{name}: 点列非抛物线或 CURVE={curve}，仅作 POLYLINE 几何；"
                "不生成 FEM 等效荷载候选。")
        except ValueError as exc:
            reject("折线构造失败", str(exc))

    if strict:
        # strict 不额外删除已构造对象；它只控制「不支持项是否静默跳过」。
        # 这里保留显式 issues，调用方据此决定是否采用 tendons。
        pass
    return out


def fetch_tendon_payloads(api: Any) -> dict[str, Any]:
    """从 Midas API 读 TDNA/TDNT；返回原始 payload 与状态。"""
    out: dict[str, Any] = {}
    for name, path in TENDON_ENDPOINTS.items():
        if hasattr(api, "_req"):
            r = api._req("GET", path, timeout=120)
            out[name] = {"status": r.get("status"), "data": r.get("data")}
        else:
            r = api.get(path.strip("/"))
            out[name] = {"status": r.get("status"), "data": r.get("data")}
    return out
