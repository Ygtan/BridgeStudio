"""G08 非线性分析产品化 —— Python 侧口径层（opt-in，不改内核）。

对标 ``cases/midas_feature_gap.md`` G08 的三项可补能力，全部是**解析/口径
层**，不组装刚度、不重算特征值、不写 ``.dat``：

1. **P-Delta 放大**：简支梁柱闭式 ``amp = 3(tan(a)-a)/a³``，
   ``a = (π/2)·sqrt(P/Pcr)``。只依赖荷载比，与 Q/EI/L 无关；与 ANSYS
   BEAM188+NLGEOM 归档（CB3D16 pd000~pd075）逐值对拍。
2. **屈曲控制 / P-Delta 联动**：把内核线性屈曲因子 λ₁ 转成
   ``P/Pcr = load_ratio/λ₁``，再代回放大系数。λ₁ 是荷载整体放大倍数、
   不是规范安全系数；达到临界时显式拒绝，不编造"验算通过"。
3. **阶段荷载顺序**：增量 / 累计表 + 同一荷载集换顺序的解析对照。
   线弹性静力可交换（终值相同），几何非线性路径不可交换；负荷载是
   普通反向荷载，**不是** Midas 式回退/卸载语义，显式标注边界。

硬约束：不改 FEM-Eigen 内核；默认 ``.dat`` 逐位不变；不升能力矩阵 Y/P/N；
不涂改冻结基线；Midas 非线性 API 通道不可用，不宣称 FEM≡Midas。
"""

from __future__ import annotations

import math
from typing import Any, Iterable

from buckling_3d import first_factor, status_note


# ---------------------------------------------------------------- P-Delta
def pdelta_amplification(load_ratio: float) -> dict[str, Any]:
    """简支梁柱 P-Delta 放大系数（纯闭式，只依赖 P/Pcr）。

    ``amp = y_pd / y_linear = 3·(tan(a) - a) / a³``，
    ``a = (π/2)·sqrt(P/Pcr)``。P→0 时 tan 展开取极限 amp→1；
    P→Pcr 时 a→π/2、tan(a) 发散，显式拒绝。

    返回 ``{"load_ratio", "a", "amp", "limit"}``；``limit`` 是接近
    临界时的说明，绝不写成"稳定合格"。
    """
    r = float(load_ratio)
    if not math.isfinite(r):
        raise ValueError("P/Pcr 必须是有限数")
    if r < 0.0:
        raise ValueError("P/Pcr < 0（拉力）不在 G08 压杆 P-Delta 范围")
    if r >= 1.0:
        raise ValueError("P/Pcr ≥ 1：已达/超过 Euler 临界荷载，tan 发散，"
                         "放大系数不存在；需改用非线性稳定全过程")
    a = 0.5 * math.pi * math.sqrt(r)
    if a < 1e-3:
        # tan(a)-a = a³/3 + 2a⁵/15 + 17a⁷/315 …；小 a 直接算会灾难性相消。
        amp = 1.0 + (2.0 / 5.0) * a * a + (17.0 / 105.0) * a ** 4
    else:
        amp = 3.0 * (math.tan(a) - a) / (a ** 3)
    return {
        "load_ratio": r,
        "a": a,
        "amp": amp,
        "limit": ("λ 是荷载整体放大倍数，P-Delta 放大是纯几何效应；"
                  "不含初始缺陷/材料非线性，不能替代 JTG 3362 §5.3 "
                  "构件稳定验算或非线性稳定全过程分析。"),
    }


def pdelta_values(E: float, I: float, L: float, P: float,
                  Q: float) -> dict[str, Any]:
    """把物理量换成荷载比后调用闭式放大，并给出位移标尺。

    ``Pcr = π²EI/L²``、``y_linear = QL³/(48EI)``、
    ``y_pd = amp·y_linear``；与 ``ansys_bridge_beamnl.exact_values``
    的简支梁柱口径一致（Q 为跨中集中力，正压 P 取正）。
    """
    for name, v in (("E", E), ("I", I), ("L", L), ("P", P), ("Q", Q)):
        if not math.isfinite(float(v)):
            raise ValueError(f"{name} 必须是有限数")
    if E <= 0 or I <= 0 or L <= 0:
        raise ValueError("E/I/L 必须为正")
    pcr = math.pi ** 2 * E * I / (L * L)
    ratio = P / pcr
    core = pdelta_amplification(ratio)
    ylin = Q * L ** 3 / (48.0 * E * I)
    core.update(Pcr=pcr, y_linear=ylin, y_pdelta=core["amp"] * ylin)
    return core


# ------------------------------------------------------- 屈曲控制 / P-Delta
def buckling_pdelta_control(bk: dict[str, Any],
                            load_ratio: float) -> dict[str, Any]:
    """把内核线性屈曲因子 λ₁ 接到 P-Delta 放大控制上。

    若轴力与参考荷载同模式放大 ``load_ratio = P/P_ref``，则
    ``P/Pcr = (P/P_ref)/(Pcr/P_ref) = load_ratio/λ₁``。λ₁ 来自内核
    ``buckling_3d`` 解析结果，这里不重算特征值。

    拒绝：λ₁ 缺失、内核报错/状态异常、load_ratio ≤ 0 或 ≥ λ₁。
    不输出任何规范合格判定。
    """
    if bk.get("error"):
        raise ValueError("内核屈曲段报错：" + status_note(bk))
    lam1 = first_factor(bk)
    if lam1 is None or not math.isfinite(lam1) or lam1 <= 0.0:
        raise ValueError("没有可用的正 λ₁，无法做 P-Delta 控制")
    alpha = float(load_ratio)
    if not math.isfinite(alpha) or alpha <= 0.0:
        raise ValueError("load_ratio 必须是正的有限数")
    if alpha >= lam1:
        raise ValueError(f"load_ratio={alpha:g} ≥ λ₁={lam1:g}：参考荷载放大"
                         "已达到线性临界，P-Delta 放大发散")
    ratio = alpha / lam1
    core = pdelta_amplification(ratio)
    pref = float(bk["ref"]["pref_kN"])
    core.update(lambda1=lam1, load_ratio=alpha,
                P_kN=alpha * pref, P_ref_kN=pref,
                Pcr_kN=float(bk["modes"][0]["pcr_kN"]),
                basis=bk.get("basis", "linear_elastic"),
                status=bk.get("status", ""),
                jtg_verdict=None)
    return core


def buckling_control_table(rows: Iterable[dict[str, Any]]) -> dict[str, Any]:
    """计算书表：λ₁ 控制下的 P-Delta 放大系数（每行一个荷载放大比）。"""
    rows_out: list[list[Any]] = []
    for r in rows:
        c = buckling_pdelta_control(r["bk"], r["load_ratio"])
        rows_out.append([
            f"{c['load_ratio']:.4g}", f"{c['load_ratio'] / c['lambda1']:.6f}",
            f"{c['amp']:.6f}", f"{c['P_kN']:,.1f}",
        ])
    return {
        "title": "线性屈曲因子 λ₁ 控制下的 P-Delta 放大系数",
        "headers": ["荷载放大 P/P_ref", "P/Pcr = (P/P_ref)/λ₁",
                    "放大系数 amp", "对应轴力 (kN)"],
        "rows": rows_out,
        "note": ("λ₁ 由 FEM-Eigen 内核 (K+λKg)φ=0 给出，是参考荷载整体放大"
                 "倍数，不是规范稳定安全系数；P/Pcr=(P/P_ref)/λ₁ 只在轴力"
                 "与参考荷载同模式放大时成立。amp 为简支梁柱闭式几何放大，"
                 "不含初始缺陷与材料非线性，不能替代 JTG 3362 §5.3 验算。"),
    }


# ------------------------------------------------------------ 阶段荷载顺序
def stage_load_schedule(stages: Iterable[Any]) -> dict[str, Any]:
    """阶段荷载增量 / 累计表。

    ``stages`` 元素可为 ``Stage3D`` 或 ``{"id", "loads":[{"node","dof",
    "value"}]}``。按 (node,dof) 累加，与内核 ``finalStageBucklingModel3D``
    的成桥态口径一致；不写 ``.dat``、不改模型。
    """
    rows: list[dict[str, Any]] = []
    acc: dict[tuple[int, int], float] = {}
    seen_ids: set[int] = set()
    for st in stages:
        sid = int(st["id"] if isinstance(st, dict) else st.id)
        if sid in seen_ids:
            raise ValueError(f"阶段编号重复：{sid}")
        seen_ids.add(sid)
        raw = st["loads"] if isinstance(st, dict) else st.loads
        loads = []
        for ld in raw:
            node = int(ld["node"] if isinstance(ld, dict) else ld.node)
            dof = int(ld["dof"] if isinstance(ld, dict) else ld.dof)
            val = float(ld["value"] if isinstance(ld, dict) else ld.value)
            if dof < 1 or dof > 7:
                raise ValueError(f"阶段 {sid} 荷载自由度非法：dof={dof}")
            if not math.isfinite(val):
                raise ValueError(f"阶段 {sid} 荷载值非有限")
            loads.append(((node, dof), val))
        for key, val in loads:
            acc[key] = acc.get(key, 0.0) + val
        rows.append({
            "stage_id": sid,
            "increments": [{"node": k[0], "dof": k[1], "value": v}
                           for k, v in loads],
            "cumulative": {f"{k[0]}:{k[1]}": v for k, v in sorted(acc.items())},
        })
    return {
        "stages": rows,
        "total": {f"{k[0]}:{k[1]}": v for k, v in sorted(acc.items())},
        "note": ("增量按阶段顺序累加为成桥态总荷载，与内核屈曲参考荷载口径"
                 "一致。负值表示普通反向荷载；G08 不实现 Midas 式回退/卸载"
                 "控制，不能据此宣称已具备该能力。"),
    }


def order_effect_comparison(increments: Iterable[float], k: float,
                            pcr: float | None = None) -> dict[str, Any]:
    """同一荷载集换顺序的解析对照：线性可交换，几何非线性不可交换。

    线性：``u = ΣΔP/k``，与顺序无关（严格）。
    几何非线性（割线刚度随累计轴力退化 ``k_sec = k·(1-P/Pcr)``）：
    逐步 ``Δu = ΔP/k_sec`` 依赖已加荷载，顺序不同终值不同。

    ``pcr=None`` 时只做线性对照；给 pcr 时同时出非线性反例。
    """
    inc = [float(v) for v in increments]
    if not inc or any(not math.isfinite(v) for v in inc):
        raise ValueError("荷载增量必须是非空有限序列")
    if not math.isfinite(k) or k <= 0:
        raise ValueError("刚度 k 必须为正有限数")
    linear = sum(inc) / k
    result: dict[str, Any] = {
        "increments": inc,
        "linear_u": linear,
        "linear_order_invariant": True,
        "note_linear": "线弹性静力终值只依赖荷载总和，换顺序逐位相同。",
    }
    if pcr is None:
        return result
    if not math.isfinite(pcr) or pcr <= 0:
        raise ValueError("Pcr 必须为正有限数")

    def run(order: list[float]) -> float:
        u, p = 0.0, 0.0
        for dp in order:
            # 用「加载后」累计判临界：单步就超过 Pcr 也必须拒绝，
            # 不能只看加载前的 p 而让第一步越过临界。
            if p + dp >= pcr:
                raise ValueError("累计轴力达到/超过 Pcr，非线性路径发散")
            ratio = p / pcr
            u += dp / (k * (1.0 - ratio))
            p += dp
        return u

    forward = run(inc)
    reverse = run(list(reversed(inc)))
    result.update(nonlinear_forward_u=forward,
                  nonlinear_reverse_u=reverse,
                  nonlinear_order_invariant=abs(forward - reverse) < 1e-12,
                  note_nonlinear=(
                      "几何非线性（割线刚度退化）下终值依赖加载顺序；"
                      "这是解析示意，不是 FEM 真跑，也不代表 Midas "
                      "回退荷载语义已实现。"))
    return result


def g08_conclusion_table(schedule: dict[str, Any],
                         order: dict[str, Any]) -> dict[str, Any]:
    """把三项结论收成一张表（只陈述数学事实，不做规范判定）。"""
    return {
        "title": "G08 非线性口径结论",
        "headers": ["项目", "结论", "边界"],
        "rows": [
            ["阶段荷载累计", f"{len(schedule['stages'])} 阶段，"
             f"{len(schedule['total'])} 个荷载分量",
             "负值为普通反向荷载，非 Midas 回退控制"],
            ["线弹性换顺序", "终值可交换" if order["linear_order_invariant"]
             else "不可交换", "只依赖荷载总和"],
            ["几何非线性换顺序",
             ("不可交换" if not order.get("nonlinear_order_invariant", True)
              else "本组增量下可交换") if "nonlinear_forward_u" in order
             else "未给 Pcr，未评估", "解析示意，非 FEM 真跑"],
            ["P-Delta / λ₁", "amp = 3(tan a − a)/a³，a=(π/2)√(P/Pcr)",
             "不含初始缺陷/材料非线性，不替代 JTG 验算"],
        ],
        "note": ("Midas 云端 API 几何非线性通道不可用；本表是 FEM 侧解析"
                 "口径层，不宣称 FEM≡Midas，不升能力矩阵。"),
    }
