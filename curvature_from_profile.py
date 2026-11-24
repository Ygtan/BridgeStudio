#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""阶段 B2a：由制造/设计线形采样反算单元级无应力曲率 κ0（opt-in 设计辅助层）。

**不修改内核、不进求解、不反推实测制造参数。** 本层只做一件事：把用户
给定的离散线形 ``y(x)``（竖向，向上为正）用局部二次拟合求二阶导，得到
每个梁单元中点的几何曲率 ``κ≈y''``，按约定符号映射成 FEM-Eigen 的
``K0Y=/K0Z=`` 设计输入（``ModelSpec3D.Element3D`` 同名字段）。

口径（必须读）
--------------
* ``κ0 [1/m] = sign · y''(x_mid)``：这是**几何曲率**，不是内力；``EI``
  只用于给出 ``M0 = EI·κ0`` 的对照量，绝不参与 κ0 的反算（量纲不允许）。
  小挠度一阶近似，非板壳精细解；大线形/突变段需用户自行细分采样。
* ``sign`` 默认 ``-1``（与 FEM ``M=EI(κ−κ0)`` 的“制造上拱抵消恒载下挠”
  常用约定一致：预拱度上凸 ``y''>0`` → ``κ0<0``）。可用 ``sign=+1``
  显式翻转；符号是设计选择，本层不替用户猜工程含义。
* 输出是**候选设计输入**，不是实测值，也不是规范验算结论。写回模型
  必须显式调用 :func:`apply_curve_to_model` 且传入深拷贝，默认零污染。

依赖：仅标准库 + pydantic（``ModelSpec3D``）。
"""
from __future__ import annotations

import math
from typing import Any, Iterable

#: 反算符号默认（制造上拱 y''>0 -> κ0<0，见模块口径）
DEFAULT_SIGN = -1.0


def _local_second_derivative(xs: list[float], ys: list[float], xq: float,
                             radius: int) -> float:
    """以离 ``xq`` 最近的 ``2*radius+1`` 个点做二次最小二乘，返回 y''(xq)。

    三点即可精确复现抛物线；更多点用于抑制采样噪声。点数不足时退化为
    可用点数（>=3），否则抛错。不等距采样同样适用（中心化后正规方程）。
    """
    n = len(xs)
    if n < 3:
        raise ValueError("线形采样至少需要 3 个点（求二阶导）")
    order = sorted(range(n), key=lambda i: abs(xs[i] - xq))
    idx = sorted(order[:max(3, 2 * radius + 1)])
    # 以 xq 为中心化，避免大坐标下的抵消误差（与 DXF 格林积分同教训）
    dx = [xs[i] - xq for i in idx]
    # 二次拟合 y = a + b·dx + c·dx²，取 2c = y''
    s0 = float(len(idx))
    s1 = sum(dx)
    s2 = sum(d * d for d in dx)
    s3 = sum(d ** 3 for d in dx)
    s4 = sum(d ** 4 for d in dx)
    ty = sum(ys[i] for i in idx)
    t1y = sum(dx[j] * ys[idx[j]] for j in range(len(idx)))
    t2y = sum(dx[j] ** 2 * ys[idx[j]] for j in range(len(idx)))
    # 正规方程[[s0,s1,s2],[s1,s2,s3],[s2,s3,s4]]·[a,b,c]=[ty,t1y,t2y]
    # 用高斯消元（3x3），不引入 numpy。
    aug = [
        [s0, s1, s2, ty],
        [s1, s2, s3, t1y],
        [s2, s3, s4, t2y],
    ]
    for col in range(3):
        piv = max(range(col, 3), key=lambda r: abs(aug[r][col]))
        if abs(aug[piv][col]) < 1e-30:
            raise ValueError("线形采样局部共线或退化，无法拟合二阶导")
        aug[col], aug[piv] = aug[piv], aug[col]
        d = aug[col][col]
        for j in range(col, 4):
            aug[col][j] /= d
        for r in range(3):
            if r == col:
                continue
            f = aug[r][col]
            for j in range(col, 4):
                aug[r][j] -= f * aug[col][j]
    return 2.0 * aug[2][3]


def curvature_from_profile(xs: Iterable[float], ys: Iterable[float], *,
                           elem_nodes: list[tuple[float, float]],
                           EI: float | Iterable[float] | None = None,
                           sign: float = DEFAULT_SIGN,
                           radius: int = 1) -> dict[str, Any]:
    """把线形采样反算为逐单元 κ0（1/m）设计辅助表。

    参数
    ----
    xs, ys : 等长采样序列，``x`` 沿梁轴（m，递增）、``y`` 竖向（m，向上为正）。
    elem_nodes : 每个梁单元两端的 ``(x1, x2)``（m），用于取单元中点。
    EI : 标量或逐单元序列；只用于 ``M0=EI·κ0`` 对照列，缺省 None 时不算该列。
    sign : κ0 = sign · y''，默认 -1（见模块口径）。
    radius : 局部二次拟合的单侧点数，默认 1（三点）。

    返回
    ----
    dict: ``basis`` / ``sign`` / ``rows``（每单元 ``{x_mid, kappa_ydd,
    k0, EI, M0}``）/ ``source`` / ``note``。``k0`` 写入 ``k0z``（竖向弯曲
    对应全局 z 轴转角）；横向线形需调用方显式换轴，本层不猜。
    """
    xs = [float(v) for v in xs]
    ys = [float(v) for v in ys]
    if len(xs) != len(ys):
        raise ValueError("xs 与 ys 长度不一致")
    if len(xs) < 3:
        raise ValueError("线形采样至少需要 3 个点")
    if any(b <= a for a, b in zip(xs, xs[1:])):
        raise ValueError("xs 必须严格递增")
    if not math.isfinite(sign) or sign == 0.0:
        raise ValueError("sign 必须为非零有限数")
    if radius < 1:
        raise ValueError("radius 至少为 1")
    if not elem_nodes:
        raise ValueError("elem_nodes 为空")

    ei_list: list[float] | None
    if EI is None:
        ei_list = None
    elif isinstance(EI, (int, float)):
        if not math.isfinite(float(EI)) or float(EI) <= 0:
            raise ValueError("EI 必须为正有限数")
        ei_list = [float(EI)] * len(elem_nodes)
    else:
        ei_list = [float(v) for v in EI]
        if len(ei_list) != len(elem_nodes):
            raise ValueError("EI 逐单元序列长度与 elem_nodes 不一致")
        if any(v <= 0 or not math.isfinite(v) for v in ei_list):
            raise ValueError("EI 逐单元值必须为正有限数")

    rows: list[dict[str, Any]] = []
    for i, (x1, x2) in enumerate(elem_nodes):
        x1, x2 = float(x1), float(x2)
        if x2 <= x1:
            raise ValueError("单元 {} 的 x2<=x1".format(i + 1))
        xmid = 0.5 * (x1 + x2)
        ydd = _local_second_derivative(xs, ys, xmid, radius)
        k0 = sign * ydd
        row: dict[str, Any] = {
            "elem": i + 1,
            "x_mid": xmid,
            "kappa_ydd": ydd,
            "k0": k0,
        }
        if ei_list is not None:
            row["EI"] = ei_list[i]
            row["M0"] = ei_list[i] * k0
        rows.append(row)

    return {
        "basis": "profile_second_derivative_design_aid",
        "sign": float(sign),
        "rows": rows,
        "source": "用户给定的制造/设计线形采样 y(x)，本层只差分不实测",
        "note": (
            "几何一阶近似 κ0=sign·y''；EI 只算 M0=EI·κ0 对照，不反算 κ0。"
            "候选设计输入，不进求解、不是实测制造参数、不是规范验算结论。"
        ),
    }


def apply_curve_to_model(model: Any, curve: dict[str, Any], *,
                         field: str = "k0z") -> Any:
    """把反算 κ0 写进 ``model`` 的深拷贝（不就地改入参）；显式 opt-in。

    单元按 ``id`` 顺序与 ``curve['rows']`` 一一对应；单元数不一致时拒绝，
    非 BEAM 单元（若可判）拒绝。只写目标字段，其余字段不动。
    """
    import copy

    rows = curve.get("rows")
    if not rows:
        raise ValueError("曲率表为空")
    out = copy.deepcopy(model)
    elems = list(getattr(out, "elements", []) or [])
    if len(elems) != len(rows):
        raise ValueError("模型单元数 {} 与曲率表 {} 不一致".format(
            len(elems), len(rows)))
    for e, row in zip(elems, rows):
        if not hasattr(e, field):
            raise ValueError("单元模型无字段 {}".format(field))
        setattr(e, field, float(row["k0"]))
    return out


def profile_report_text(curve: dict[str, Any], *, title: str = "制造线形反算无应力曲率") -> str:
    """给报告/计算书用的纯文本表（只列派生记录，不是第二套数据源）。"""
    lines = [
        "=" * 84,
        title + "（设计辅助层，非实测制造参数）",
        "=" * 84,
        "口径: " + curve["note"],
        "符号: κ0 = {:g} · y''(x_mid)".format(curve["sign"]),
        "",
    ]
    has_ei = "EI" in curve["rows"][0]
    if has_ei:
        lines.append("单元  x_mid(m)     y''(1/m)      κ0(1/m)      EI(N·m²)      M0(N·m)")
        for r in curve["rows"]:
            lines.append("{:4d}  {:9.4f}  {:12.6e}  {:12.6e}  {:12.6e}  {:12.6e}".format(
                r["elem"], r["x_mid"], r["kappa_ydd"], r["k0"],
                r["EI"], r["M0"]))
    else:
        lines.append("单元  x_mid(m)     y''(1/m)      κ0(1/m)")
        for r in curve["rows"]:
            lines.append("{:4d}  {:9.4f}  {:12.6e}  {:12.6e}".format(
                r["elem"], r["x_mid"], r["kappa_ydd"], r["k0"]))
    lines.append("")
    lines.append("来源: " + curve["source"])
    return "\n".join(lines) + "\n"
