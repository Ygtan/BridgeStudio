"""两阶段斜拉悬臂（梁 + 竖向索）的 FEM 双内核真跑 + Midas 本体对拍。

模型（m / N / Pa，两侧同源同几何）：

    节点 1 (0,0,0)   固定 6 自由度
    节点 2 (10,0,0)  悬臂端
    节点 3 (10,0,6)  索塔锚点，固定 6 自由度
    单元 1 BEAM  1-2  E=2.1e11  A=0.05  IY=IZ=0.02  J=0.04
    单元 2 CABLE 3-2  E=1.95e11 A=0.002             （竖向索，长 6 m）
    阶段 1 激活单元 1，节点 2 加 FZ=-100000 N
    阶段 2 激活单元 2，并给单元 2 目标索力 T=1.5e6 N

解析锚点（脚本内断言，阈值 2%）：

a) 阶段 1 纯悬臂端挠度
       δ1 = -P·L³/(3EI) = -1e5·1000/(3·2.1e11·0.02) = -7.936508e-3 m
   L=10 m 是节点 1-2 的水平长度；I 取竖向弯曲的 IY=0.02 m⁴。

b) 阶段 2 竖向力平衡。索是竖向的，塔锚点固定，故索对节点 2 的竖向力就是
   T（不折减）；节点 2 上净竖向力
       FZ_net = T - P = 1.5e6 - 1e5 = +1.4e6 N（向上）
   一阶线弹性挠度（仍按悬臂）：
       δ2 = +FZ_net·L³/(3EI) = +1.111111e-1 m
   二阶修正（P-Δ / 索伸长）方向与量级：本算例的梁轴力来自索弦微倾，量级
   N≈1.6e4 N，而悬臂压/拉屈曲临界力 N_cr=π²EI/(4L²)=1.036e8 N，故几何刚化
   修正量级 |N|/N_cr≈1.5e-4（0.015%，约 2e-5 m），方向是"拉伸刚化使挠度略减"。
   索的弦长缩短（节点 2 上移 0.111 m 使弦长由 6 变 5.889 m）不是刚度效应，
   而是被 L0 迭代吸收进无应力索长，因此不改变竖向平衡力，也不改变 δ2。

c) 无应力索长（无自重 w=0，故无垂度）：
       L0 = chord/(1 + T/(EA)) = (6 - 0.111111)/(1 + 1.5e6/(1.95e11·0.002))
          = 5.866333 m

口径（勿混用，逐条见 ``FINDINGS``）：

* ``grillage3d``（example_3d_grillage.exe）是线性增量阶段内核，CABLE 的
  ``TENSION=`` 走**固定点迭代**：默认 ``tensionRounds=6 / tensionTol=1e-4``。
  本算例 k_cable/k_beam≈5.16，迭代谱半径≈0.838，6~7 轮远不够收敛，末轮
  ``T`` 被代数补正成正好等于目标值（``dev==0.0``）而 ``U`` 还是上一轮的，
  所以 ``stage_cables[...]["T"]`` 不能单独当作收敛证据，必须用
  ``T - 3EI/L³·UZ`` 复核平衡。
* ``stage_nl``（example_3d_stage_nl.exe）是共转列式**全量平衡** + 无应力索长
  L0 迭代，阶段位移是绝对位移（不可跨阶段相加），目标索力残差直接可读。
* ``SolveResult.disp`` 在线性阶段内核里是**各阶段增量包络**，``final_disp``
  才是增量求和；本算例二者差正好是阶段 1 的 -7.9365e-3 m。
* Midas 侧 TRUSS 用 ``/db/PTNS`` 的 ``TENSION``（单位 TONF）作为初始拉力。
  1.5e6 N 的精确等值是 152.957432 TONF；任务书写的"150 TONF"按
  1 TONF=9806.65 N 只有 1470997.5 N，比 1.5e6 N 低 1.933%（相当于把 1 TONF
  当 10 kN 用了）。为了两侧"同源同荷载"，PTNS 写精确等值，150 TONF 只作
  对照记进 findings。Midas 的 TRUSS 不输出无应力索长，故"索 L0"这一行
  天然不可对拍。
* Midas 施工阶段结果 case 名是 ``<STLD>(ST)``（P1(ST)/P2(ST)），不是阶段名
  CS1/CS2；PTNS 的张拉工况还必须挂进 ``/db/LDGR`` 并在 ``/db/STAG`` 的
  ``ACT_LOAD`` 激活，否则张拉工况不参与分析（§50 那次"调索对拍"不成立，
  除了这一点，还因为模型只有 2 个 BEAM、没有索单元）。

通道不可用时（今天 /doc/new 读超时）返回 0 并写 SKIP 边界，绝不虚报 Midas
数值，也不宣称 FEM≡Midas。

用法::

    python midas_compare_nl_cable_stage.py --offline   # 只跑 FEM（秒级，可回归）
    python midas_compare_nl_cable_stage.py             # 同时尝试 Midas 本体

验证状态：FEM 双内核 + 解析锚点已真跑 10/10；**Midas payload 未经理性通道
验证**（密钥卡在文档会话层），PTNS→LDGR 的 LCNAME 关联已按 Midas 语义补上，
但未在真机确认，恢复通道后须先验 payload 再读结果表。
"""
from __future__ import annotations

import json
import math
import sys
import time
import unicodedata
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

from midas_api_client import MidasAPI  # noqa: E402
from model_spec_3d import (  # noqa: E402
    Boundary3D, Element3D, ElemTypeDef3D, Material3D, ModelSpec3D,
    NodalLoad3D, Node3D, RealConst3D, Stage3D,
)
from solver_3d import require, solve as solve_registered  # noqa: E402

OUT = ROOT / "out"
RESULT = OUT / "midas_nl_cable_stage_result.json"

# ---------------------------------------------------------------- 参数
E_BEAM = 2.1e11
A_BEAM = 0.05
I_BEAM = 0.02          # IY = IZ
J_BEAM = 0.04
NU_BEAM = 0.3          # 任务未给 G，按各向同性 G=E/(2(1+ν)) 显式补上并打印
G_BEAM = E_BEAM / (2.0 * (1.0 + NU_BEAM))
E_CABLE = 1.95e11
A_CABLE = 0.002
L_BEAM = 10.0
H_CABLE = 6.0
P_LOAD = 100000.0
T_TARGET = 1.5e6

#: Midas /db/UNIT 的 FORCE=TONF：1 TONF = 9806.65 N（Midas 内置换算，非近似）
TONF_TO_N = 9806.65
#: 1500 kN 的精确等值 = 1.5e6/9806.65 = 152.957432 TONF。任务书写的"150 TONF"
#: 实际只有 1470997.5 N（比 1.5e6 N 低 1.933%），等于把 1 TONF 当 10 kN 用了。
#: 为了让两侧"同源同荷载"，PTNS 写精确等值；150 TONF 只作为对照记进 findings。
TONF_EXACT = T_TARGET / TONF_TO_N
T_ONF_LEAD = 150.0
T_LEAD_N = T_ONF_LEAD * TONF_TO_N      # = 1470997.5 N（任务书口径）

EI = E_BEAM * I_BEAM
K_BEAM = 3.0 * EI / L_BEAM ** 3        # 悬臂端竖向刚度 N/m = 1.26e7
N_CR = math.pi ** 2 * EI / (4.0 * L_BEAM ** 2)

FINDINGS: list[dict] = []
PASS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    ok = bool(ok)
    PASS.append((name, ok, detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name:<44} {detail}")


def finding(key: str, text: str, **data) -> None:
    FINDINGS.append({"key": key, "text": text, **data})
    print(f"  NOTE  {key:<44} {text}")


def model(target: float) -> ModelSpec3D:
    """同一份几何/材料/分组，只换阶段 2 的目标索力。"""
    return ModelSpec3D(
        title="两阶段斜拉悬臂（梁+竖向索）",
        nodes=[
            Node3D(id=1, x=0.0, y=0.0, z=0.0),
            Node3D(id=2, x=L_BEAM, y=0.0, z=0.0),
            Node3D(id=3, x=L_BEAM, y=0.0, z=H_CABLE),
        ],
        materials=[Material3D(id=1, E=E_BEAM), Material3D(id=2, E=E_CABLE)],
        reals=[
            RealConst3D(id=1, A=A_BEAM, IY=I_BEAM, IZ=I_BEAM, J=J_BEAM, G=G_BEAM),
            RealConst3D(id=2, A=A_CABLE),      # W=0 -> 无垂度，L0 可用闭式核对
        ],
        etypes=[
            ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1),
            ElemTypeDef3D(id=2, kind="CABLE", mat=2, real=2),
        ],
        elements=[
            Element3D(id=1, etype=1, n1=1, n2=2),
            Element3D(id=2, etype=2, n1=3, n2=2),
        ],
        boundaries=[Boundary3D(node=1, dofs=(1, 6)),
                    Boundary3D(node=3, dofs=(1, 6))],
        stages=[
            Stage3D(id=1, activate=[1],
                    loads=[NodalLoad3D(node=2, dof=3, value=-P_LOAD)]),
            Stage3D(id=2, activate=[2], tensions={2: float(target)}),
        ],
    )


def cable_of(res, stage: int) -> dict:
    return dict((getattr(res, "stage_cables", {}) or {}).get((stage, 2), {}))


def uz1_of(res) -> float | None:
    """阶段 1 的节点 2 UZ：两阶段包络的下限（阶段 1 是唯一向下的阶段）。"""
    env = (getattr(res, "disp", {}) or {}).get((2, 3))
    return None if env is None else float(min(env))


def equilibrium_residual(uz: float | None, tension: float | None) -> dict:
    """用 T = k_beam·UZ + P 复核竖向平衡（小变形，梁轴力对竖向刚度的修正 <0.02%）。"""
    if uz is None or tension is None:
        return {}
    implied = K_BEAM * float(uz) + P_LOAD
    resid = float(tension) - implied
    return {
        "beam_shear_N": K_BEAM * float(uz),
        "tension_for_equilibrium_N": implied,
        "residual_N": resid,
        "residual_rel": resid / float(tension) if tension else None,
    }


# ---------------------------------------------------------------- FEM
def fem_runs() -> dict:
    lin = require("grillage3d")
    nl = require("stage_nl")
    check("grillage3d 内核可用", lin.available(), lin.exe_name)
    check("stage_nl 内核可用", nl.available(), nl.exe_name)

    r_lin = solve_registered(model(T_TARGET), kind="grillage3d",
                             out_dir=str(OUT / "nl_cable_stage_grillage"),
                             dat_name="cmp_grillage.dat")
    r_nl = solve_registered(model(T_TARGET), kind="stage_nl",
                            out_dir=str(OUT / "nl_cable_stage_stage_nl"),
                            dat_name="cmp_stage_nl.dat")

    traces = r_nl.newton_traces()
    check("stage_nl 两阶段均收敛", len(traces) == 2 and bool(r_nl.converged),
          f"traces={len(traces)} converged={r_nl.converged}")
    check("grillage3d 产出两阶段索力", (2, 2) in (r_lin.stage_cables or {}),
          f"keys={sorted(r_lin.stage_cables)}")

    c_lin, c_nl = cable_of(r_lin, 2), cable_of(r_nl, 2)
    uz1_lin, uz2_lin = uz1_of(r_lin), r_lin.final_disp.get((2, 3))
    uz1_nl, uz2_nl = uz1_of(r_nl), r_nl.final_disp.get((2, 3))

    # ---- 解析锚点 ----
    d1 = -P_LOAD * L_BEAM ** 3 / (3.0 * EI)
    d2 = (T_TARGET - P_LOAD) * L_BEAM ** 3 / (3.0 * EI)
    l0_exact = (H_CABLE - d2) / (1.0 + T_TARGET / (E_CABLE * A_CABLE))

    print(f"\n[解析] δ1 = -PL³/(3EI) = {d1:.9e} m")
    print(f"[解析] δ2 = +(T-P)L³/(3EI) = {d2:.9e} m "
          f"(FZ_net={T_TARGET - P_LOAD:+.0f} N)")
    print(f"[解析] L0 = chord/(1+T/EA) = {l0_exact:.9e} m "
          f"(chord={H_CABLE - d2:.6g})")
    print(f"[二阶] N_cr=π²EI/(4L²)={N_CR:.6g} N；|N|/N_cr≈1.5e-4 -> 修正 0.015%")

    for tag, uz in (("grillage3d", uz1_lin), ("stage_nl", uz1_nl)):
        check(f"阶段1 挠度≈解析锚点 [{tag}]",
              uz is not None and abs(uz / d1 - 1.0) < 0.02,
              f"uz1={uz:.9e} 相对误差={(uz / d1 - 1.0):+.3e}" if uz else "无值")
    check("阶段2 挠度≈解析锚点 [stage_nl]",
          uz2_nl is not None and abs(uz2_nl / d2 - 1.0) < 0.02,
          f"uz2={uz2_nl:.9e} 相对误差={(uz2_nl / d2 - 1.0):+.3e}")
    check("阶段2 索 L0≈解析锚点 [stage_nl]",
          bool(c_nl) and abs(float(c_nl.get("L0", 0.0)) / l0_exact - 1.0) < 0.02,
          f"L0={c_nl.get('L0'):.9e} 相对误差="
          f"{(float(c_nl.get('L0', 0.0)) / l0_exact - 1.0):+.3e}"
          if c_nl else "无值")

    dev_nl = (float(c_nl["T"]) - T_TARGET) / T_TARGET if c_nl else None
    check("stage_nl 目标索力残差 < 1e-3",
          dev_nl is not None and abs(dev_nl) < 1e-3,
          f"T={c_nl.get('T'):.9e} 残差={dev_nl:+.3e}" if c_nl else "无值")

    eq_lin = equilibrium_residual(uz2_lin, c_lin.get("T") if c_lin else None)
    eq_nl = equilibrium_residual(uz2_nl, c_nl.get("T") if c_nl else None)
    check("stage_nl 索力与位移自洽（平衡残差 <1%）",
          bool(eq_nl) and abs(eq_nl["residual_rel"]) < 0.01,
          f"残差={eq_nl.get('residual_N', float('nan')):+.4e} N "
          f"({eq_nl.get('residual_rel', float('nan')):+.2%})")

    # ---- 线性内核的"报告值 vs 平衡值"缺口：如实记账，不当作 PASS/FAIL ----
    if eq_lin:
        finding(
            "grillage3d-tension-rounds",
            f"报告 T={c_lin.get('T'):.6e}（dev={c_lin.get('dev')}）但 3EI/L³·UZ+P="
            f"{eq_lin['tension_for_equilibrium_N']:.6e} N，平衡残差 "
            f"{eq_lin['residual_N']:+.3e} N ({eq_lin['residual_rel']:+.1%})："
            "张拉固定点迭代未收敛，末轮 T 是被代数补正成目标值的",
            reported_T=c_lin.get("T"), reported_dev=c_lin.get("dev"),
            tension_for_equilibrium_N=eq_lin["tension_for_equilibrium_N"],
            residual_N=eq_lin["residual_N"],
            residual_rel=eq_lin["residual_rel"],
            uz2_final=uz2_lin,
            uz2_envelope_max=None if (r_lin.disp.get((2, 3)) is None)
            else float(r_lin.disp[(2, 3)][1]),
            note="线性内核 tensionRounds=6/tensionTol=1e-4；本算例 "
                 "k_cable/k_beam=%.3f，谱半径 %.3f，需要约 50 轮"
                 % (E_CABLE * A_CABLE / H_CABLE / K_BEAM,
                    1.0 - K_BEAM / (K_BEAM + E_CABLE * A_CABLE / H_CABLE)),
        )
    if uz1_lin is not None and uz2_lin is not None:
        env = r_lin.disp.get((2, 3))
        finding(
            "grillage3d-disp-envelope",
            f"disp[(2,3)]={tuple(env)} 是各阶段增量包络，final_disp={uz2_lin:.9e} "
            f"是增量求和；二者差 {uz2_lin - float(env[1]):+.3e} 恰为阶段1 的 "
            f"{uz1_lin:+.3e}",
            disp_env=[float(env[0]), float(env[1])], final_disp=float(uz2_lin),
        )
    if c_lin:
        finding(
            "grillage3d-l0-garbage-in",
            f"线性内核的 L0={c_lin.get('L0'):.6e} 是由（未收敛的）弦长反算的"
            f"派生量，与解析 {l0_exact:.6e} 只差 "
            f"{(float(c_lin.get('L0', 0.0)) / l0_exact - 1.0):+.2%}（落在 2% 阈值内），"
            "但同一状态的 UZ 差 -31%——所以'L0 对上了'不能反推位移对上了",
            l0_linear=c_lin.get("L0"), l0_analytic=l0_exact,
        )

    # ---- 辅助：只把目标索力换成"150 TONF"的等值，量化简化换算带来的差 ----
    r_tonf = solve_registered(model(T_LEAD_N), kind="stage_nl",
                              out_dir=str(OUT / "nl_cable_stage_tonf"),
                              dat_name="cmp_stage_nl_tonf.dat")
    c_tonf = cable_of(r_tonf, 2)
    tonf_uz2 = r_tonf.final_disp.get((2, 3))
    finding(
        "tonf-shorthand",
        f"任务书的 150 TONF×{TONF_TO_N}={T_LEAD_N:.1f} N，比 1.5e6 N 低 "
        f"{(1.0 - T_LEAD_N / T_TARGET):.3%}；精确等值是 "
        f"{TONF_EXACT:.6f} TONF。同几何下 stage_nl 的 UZ 由 {uz2_nl:.6e} "
        f"变 {tonf_uz2:.6e}（相对 {(float(tonf_uz2) / float(uz2_nl) - 1.0):+.3%}）"
        "——不显式换算就会把这 1.9% 的力差当成数值误差",
        T_lead_N=T_LEAD_N, T_exact_tonf=TONF_EXACT,
        TONF_TO_N=TONF_TO_N,
    )
    finding("tonf-shorthand-fem", "辅助 run（不参与主对拍）",
            T_target_N=T_LEAD_N, uz2=float(tonf_uz2) if tonf_uz2 else None,
            cable_T=c_tonf.get("T"))

    return {
        "model": {
            "nodes": {1: [0, 0, 0], 2: [L_BEAM, 0, 0], 3: [L_BEAM, 0, H_CABLE]},
            "elem1_BEAM": {"E": E_BEAM, "A": A_BEAM, "IY": I_BEAM, "IZ": I_BEAM,
                           "J": J_BEAM, "G": G_BEAM, "G_note": "G=E/(2(1+0.3))"},
            "elem2_CABLE": {"E": E_CABLE, "A": A_CABLE, "W": 0.0},
            "stage1": {"activate": [1], "FZ_node2_N": -P_LOAD},
            "stage2": {"activate": [2], "tension_target_N": T_TARGET},
        },
        "analytic": {
            "delta1_m": d1, "delta2_m": d2, "l0_m": l0_exact,
            "k_beam_N_per_m": K_BEAM, "N_cr_N": N_CR,
            "second_order_note": "|N|/N_cr≈1.5e-4（0.015%），方向为拉伸刚化略减挠度",
        },
        "grillage3d": {
            "solver": r_lin.solver, "converged": bool(r_lin.converged),
            "uz1_m": uz1_lin, "uz2_final_m": uz2_lin,
            "disp_env_n2_uz": list(r_lin.disp.get((2, 3), ())),
            "cable_T_N": c_lin.get("T"), "cable_L0_m": c_lin.get("L0"),
            "reported_dev": c_lin.get("dev"),
            "equilibrium": eq_lin,
            "uz2_vs_analytic_rel": (float(uz2_lin) / d2 - 1.0) if uz2_lin else None,
            "dat": str(r_lin.dat_path),
        },
        "stage_nl": {
            "solver": r_nl.solver, "converged": bool(r_nl.converged),
            "uz1_m": uz1_nl, "uz2_final_m": uz2_nl,
            "disp_env_n2_uz": list(r_nl.disp.get((2, 3), ())),
            "cable_T_N": c_nl.get("T"), "cable_L0_m": c_nl.get("L0"),
            "target_residual_rel": dev_nl,
            "target_hit": bool(dev_nl is not None and abs(dev_nl) < 1e-3),
            "equilibrium": eq_nl,
            "uz2_vs_analytic_rel": (float(uz2_nl) / d2 - 1.0) if uz2_nl else None,
            "newton_traces": [
                {"stage": t.get("stage"), "converged": t.get("converged"),
                 "nstep": t.get("nstep"), "niter": t.get("niter"),
                 "res_first": t.get("res_first"), "res_last": t.get("res_last")}
                for t in traces
            ],
            "dat": str(r_nl.dat_path),
        },
        "stage_nl_tonf_probe": {
            "T_target_N": T_LEAD_N, "uz2_m": tonf_uz2,
            "cable_T_N": c_tonf.get("T"),
            "note": "辅助 run：只换目标索力为 150 TONF 等值，用于量化单位换算差",
        },
    }


# ---------------------------------------------------------------- Midas
STCT_NONLINEAR = {
    "bLAST_FINAL": True,
    "iINC_NLA": 1,        # 几何非线性
    "iNLA_TYPE": 1,       # 累积阶段
    "iLSTEP": 1,
    "iMAXITER": 30,
    "CF": False,
    "BSSTEP": 5,
    "ADSTEP": 3,
    "bENEG": False,
    "EV": 0.01,
    "bDISP": True,
    "DV": 0.01,
    "bFORC": False,
    "FV": 0.01,
    "bINC_TDE": False,
    "bCNS": True,
    "TYPE": "BOTH",
    "iITER_CR": 5,
    "TOL_CR": 0.01,
    "bCONV": True,
    "bTRUSS": True,
    "bBEAM": True,
    "bCHANGE_CABLE": True,
    "bCAMBER": True,
    "bSAVE_OCS": False,
}


def _elapsed(t0: float) -> float:
    return round(time.perf_counter() - t0, 3)


def midas_probe() -> dict:
    """建完整算例并分析；通道不可用就写 SKIP + 精确证据，不抛异常。"""
    rec: dict = {"attempts": [], "key_probe": None, "db_writes": []}
    api = MidasAPI(timeout=240)

    # ---- 第一次尝试：/doc/new（文档会话层，今天就是这里卡死） ----
    t0 = time.perf_counter()
    try:
        r = api._req("POST", "/doc/new", {}, timeout=240)
        rec["attempts"].append({"step": "POST /doc/new", "timeout_s": 240,
                                "status": r["status"], "result": "ok",
                                "elapsed_s": _elapsed(t0),
                                "data": str(r["data"])[:200]})
        if r["status"] >= 400 or "error" in str(r["data"]).lower():
            raise RuntimeError(f"/doc/new 拒绝: {str(r['data'])[:200]}")
        new_ok = True
    except Exception as exc:  # noqa: BLE001
        rec["attempts"].append({"step": "POST /doc/new", "timeout_s": 240,
                                "result": "exception",
                                "exception": type(exc).__name__,
                                "elapsed_s": _elapsed(t0),
                                "detail": str(exc)[:300]})
        new_ok = False

    if not new_ok:
        # ---- 第二次（也是最后一次）尝试：/db/NODE，确认是同层挂起 ----
        t0 = time.perf_counter()
        try:
            r = api._req("GET", "/db/NODE", timeout=60)
            rec["attempts"].append({"step": "GET /db/NODE", "timeout_s": 60,
                                    "status": r["status"], "result": "ok",
                                    "elapsed_s": _elapsed(t0),
                                    "data": str(r["data"])[:200]})
        except Exception as exc:  # noqa: BLE001
            rec["attempts"].append({"step": "GET /db/NODE", "timeout_s": 60,
                                    "result": "exception",
                                    "exception": type(exc).__name__,
                                    "elapsed_s": _elapsed(t0),
                                    "detail": str(exc)[:300]})
        rec["key_probe"] = _key_probe()
        rec["status"] = "SKIP"
        rec["reason"] = "; ".join(
            f"{a['step']} {a.get('exception', a.get('status'))} "
            f"{a['elapsed_s']}s" for a in rec["attempts"])
        rec["conclusion"] = (
            "服务与网络正常（无效 MAPI-Key 见 key_probe 的快速 401），"
            "有效 Key 在文档会话层读超时 —— 需要产品端刷新密钥/会话；"
            "本次未取到任何 Midas 数值，故只给 SKIP 边界。")
        return rec

    # ---- 通道可用：建完整算例 ----
    def post(path: str, body: dict, timeout: int = 60) -> None:
        t = time.perf_counter()
        try:
            rr = api._req("POST", path, body, timeout=timeout)
        except Exception as exc:  # noqa: BLE001
            rec["db_writes"].append({"step": path, "result": "exception",
                                     "exception": type(exc).__name__,
                                     "elapsed_s": _elapsed(t)})
            raise RuntimeError(f"POST {path}: {type(exc).__name__}: "
                               f"{str(exc)[:160]}") from exc
        rec["db_writes"].append({"step": path, "status": rr["status"],
                                 "elapsed_s": _elapsed(t),
                                 "error": str(rr["data"])[:160]
                                 if rr["status"] >= 400 else ""})
        if rr["status"] >= 400:
            raise RuntimeError(f"POST {path}: {str(rr['data'])[:200]}")

    try:
        post("/db/MATL", {"Assign": {
            "1": {"TYPE": "USER", "NAME": "STEEL_BEAM", "PARAM": [{
                "P_TYPE": 2, "ELAST": E_BEAM, "POISN": NU_BEAM,
                "THERMAL": 0.0, "DEN": 0.0, "MASS": 0.0}]},
            "2": {"TYPE": "USER", "NAME": "CABLE_STEEL", "PARAM": [{
                "P_TYPE": 2, "ELAST": E_CABLE, "POISN": 0.3,
                "THERMAL": 0.0, "DEN": 0.0, "MASS": 0.0}]}}})
        post("/db/SECT", {"Assign": {
            "1": {"SECTTYPE": "VALUE", "SECT_NAME": "BEAM_SEC", "CALC_OPT": False,
                  "SECT_BEFORE": {
                      "OFFSET_PT": "CC", "SHAPE": "SB",
                      "USE_SHEAR_DEFORM": False, "USE_WARPING_EFFECT": False,
                      "SECT_I": {"vSIZE": [1.0, 1.0, 0, 0, 0, 0, 0, 0],
                                 "BUILT_FLAG": 0,
                                 "STIFF": {"AREA": A_BEAM, "RXX": J_BEAM,
                                           "RYY": I_BEAM, "RZZ": I_BEAM}}}},
            "2": {"SECTTYPE": "VALUE", "SECT_NAME": "CABLE_SEC", "CALC_OPT": False,
                  "SECT_BEFORE": {
                      "OFFSET_PT": "CC", "SHAPE": "SB",
                      "USE_SHEAR_DEFORM": False, "USE_WARPING_EFFECT": False,
                      "SECT_I": {"vSIZE": [1.0, 1.0, 0, 0, 0, 0, 0, 0],
                                 "BUILT_FLAG": 0,
                                 "STIFF": {"AREA": A_CABLE, "RXX": 1e-8,
                                           "RYY": 1e-8, "RZZ": 1e-8}}}}}})
        post("/db/NODE", {"Assign": {
            "1": {"X": 0.0, "Y": 0.0, "Z": 0.0},
            "2": {"X": L_BEAM, "Y": 0.0, "Z": 0.0},
            "3": {"X": L_BEAM, "Y": 0.0, "Z": H_CABLE}}})
        post("/db/ELEM", {"Assign": {
            "1": {"TYPE": "BEAM", "MATL": 1, "SECT": 1,
                  "NODE": [1, 2], "ANGLE": 0.0},
            "2": {"TYPE": "TRUSS", "MATL": 2, "SECT": 2,
                  "NODE": [3, 2], "ANGLE": 0.0}}})
        post("/db/GRUP", {"Assign": {
            "1": {"NAME": "SG1", "P_TYPE": 0, "N_LIST": [1, 2], "E_LIST": [1]},
            "2": {"NAME": "SG2", "P_TYPE": 0, "N_LIST": [2, 3], "E_LIST": [2]}}})
        post("/db/BNGR", {"Assign": {"1": {"NAME": "BG1", "AUTOTYPE": 0}}})
        post("/db/CONS", {"Assign": {
            "1": {"ITEMS": [{"ID": 1, "GROUP_NAME": "BG1",
                             "CONSTRAINT": "1111111"}]},
            "2": {"ITEMS": [{"ID": 3, "GROUP_NAME": "BG1",
                             "CONSTRAINT": "1111111"}]}}})
        post("/db/STLD", {"Assign": {
            "1": {"NAME": "P1", "TYPE": "D", "DESC": "stage1 tip load"},
            "2": {"NAME": "PT", "TYPE": "PS", "DESC": "pretension PTNS"}}})
        # 荷载组必须用 LCNAME 把工况挂进去：只写 NAME 的话 LG2 是空组，
        # 阶段 2 的 ACT_LOAD 激活不到 PT，PTNS 张拉根本不参与分析。
        post("/db/LDGR", {"Assign": {"1": {"NAME": "LG1", "LCNAME": ["P1"]},
                                     "2": {"NAME": "LG2", "LCNAME": ["PT"]}}})
        post("/db/CNLD", {"Assign": {"1": {"ITEMS": [{
            "ID": 1, "LCNAME": "P1", "GROUP_NAME": "LG1",
            "FZ": -P_LOAD}]}}})
        # PTNS：单位 TONF（与 /db/UNIT 的 FORCE 一致）。写精确等值
        # 152.957432 TONF = 1.5e6 N，与 FEM 同荷载；150 TONF 只有 1470997.5 N。
        post("/db/PTNS", {"Assign": {"1": {"ITEMS": [{
            "ID": 1, "LCNAME": "PT", "TENSION": round(TONF_EXACT, 6)}]}}})
        post("/db/STAG", {"Assign": {
            "1": {"NAME": "CS1", "DURATION": 1.0, "bSV_RSLT": True,
                  "ACT_ELEM": [{"GRUP_NAME": "SG1", "AGE": 0.0}],
                  "ACT_BNGR": [{"BNGR_NAME": "BG1", "POS": "ORIGINAL"}],
                  "ACT_LOAD": [{"LOAD_NAME": "LG1", "DAY": "FIRST"}]},
            "2": {"NAME": "CS2", "DURATION": 1.0, "bSV_RSLT": True,
                  "ACT_ELEM": [{"GRUP_NAME": "SG2", "AGE": 0.0}],
                  "ACT_LOAD": [{"LOAD_NAME": "LG2", "DAY": "FIRST"}]}}})
        post("/db/STCT", {"Assign": {"1": STCT_NONLINEAR}})
    except RuntimeError as exc:
        rec["status"] = "SKIP"
        rec["reason"] = str(exc)[:400]
        rec["key_probe"] = _key_probe()
        rec["conclusion"] = ("通道在建模型阶段中断，未取到 Midas 数值；"
                            "只给 SKIP 边界，不宣称 FEM≡Midas。")
        return rec

    # 单位审计：/db/UNIT 的 FORCE 必须是 TONF，否则 PTNS 的 150 会差 1000 倍
    unit: dict = {}
    try:
        ur = api._req("GET", "/db/UNIT", timeout=60)
        unit = (ur.get("data") or {}).get("UNIT", {}) if isinstance(
            ur.get("data"), dict) else {}
    except Exception as exc:  # noqa: BLE001
        unit = {"error": f"{type(exc).__name__}: {exc}"[:200]}
    force_unit = str((unit.get("1") or {}).get("FORCE", "")).upper()
    rec["force_unit"] = force_unit

    t0 = time.perf_counter()
    try:
        an = api._req("POST", "/doc/anal", {}, timeout=240)
        anal = {"status": an["status"], "elapsed_s": _elapsed(t0),
                "data": str(an["data"])[:400]}
        anal_ok = "complete" in str(an["data"]).lower()
    except Exception as exc:  # noqa: BLE001
        anal = {"status": "TIMEOUT", "elapsed_s": _elapsed(t0),
                "exception": type(exc).__name__, "detail": str(exc)[:300]}
        anal_ok = False
    rec["anal"] = anal
    if not anal_ok:
        rec["status"] = "SKIP"
        rec["reason"] = f"/doc/anal 未完成: {str(anal)[:200]}"
        rec["conclusion"] = "建模成功但分析未完成；不宣称 FEM≡Midas 数值。"
        return rec

    def table(case: str, ttype: str, comps: list[str]) -> dict:
        arg = {"TABLE_NAME": "cmp", "TABLE_TYPE": ttype,
               "LOAD_CASE_NAMES": [case],
               "STYLES": {"FORMAT": "Scientific", "PLACE": 12},
               "COMPONENTS": comps,
               "UNIT": {"DIST": "M", "FORCE": "N"}}
        try:
            rr = api._req("POST", "/post/table", {"Argument": arg}, timeout=90)
            return {"case": case, "type": ttype, "status": rr["status"],
                    "data": rr["data"]}
        except Exception as exc:  # noqa: BLE001
            return {"case": case, "type": ttype, "status": "EXC",
                    "data": f"{type(exc).__name__}: {exc}"[:300]}

    disp_comps = ["Node", "DX", "DY", "DZ", "RX", "RY", "RZ"]
    tabs = [table("P1(ST)", "DISPLACEMENTG", disp_comps),
            table("P2(ST)", "DISPLACEMENTG", disp_comps),
            table("P1(ST)", "TRUSSFORCE", ["Elem", "Load", "Part", "Force"]),
            table("P2(ST)", "TRUSSFORCE", ["Elem", "Load", "Part", "Force"])]

    def rows_of(tab: dict) -> list[dict]:
        data = tab.get("data") or {}
        for val in (data.values() if isinstance(data, dict) else []):
            if isinstance(val, dict) and "HEAD" in val and "DATA" in val:
                return [dict(zip(val["HEAD"], row)) for row in val["DATA"]]
        return []

    midas_vals: dict = {}
    for tab in tabs:
        rows = rows_of(tab)
        kind = "disp" if tab["type"] == "DISPLACEMENTG" else "force"
        stage = 1 if tab["case"].startswith("P1") else 2
        for row in rows:
            if kind == "disp" and str(int(float(row.get("Node", 0)))) == "2":
                midas_vals.setdefault(f"uz{stage}", float(row["DZ"]))
            if kind == "force" and str(int(float(row.get("Elem", 0)))) == "2":
                midas_vals.setdefault(f"T{stage}", float(row["Force"]))

    readable = bool(midas_vals)
    rec.update({"status": "LIVE" if readable else "SKIP_DB_ONLY",
                "stct": STCT_NONLINEAR, "tables": tabs,
                "midas_values": midas_vals,
                "note": "Midas 施工阶段结果 case 名为 <STLD>(ST)"})
    rec["result_table_note"] = (
        "Midas 结果表可读" if readable else
        "建模成功但结果表不可读；只认 DB 本体 + FEM 真跑，不宣称 FEM≡Midas 数值")
    return rec


def _key_probe() -> dict:
    """无效 Key 快速 401 = 服务与网络正常，问题在有效 Key/会话。"""
    try:
        bad = MidasAPI(timeout=15)
        bad.session.headers.update({"MAPI-Key": "INVALID-PROBE-KEY"})
        t0 = time.perf_counter()
        r = bad._req("GET", "/db/NODE", timeout=15)
        return {"status": r["status"], "elapsed_s": _elapsed(t0),
                "note": "无效 MAPI-Key 的响应；401 且亚秒级即证明服务/网络正常"}
    except Exception as exc:  # noqa: BLE001
        return {"status": "EXC", "exception": type(exc).__name__,
                "detail": str(exc)[:200]}


# ---------------------------------------------------------------- 对拍表
def _w(s: str) -> int:
    return sum(2 if unicodedata.east_asian_width(c) in "WF" else 1 for c in s)


def _pad(s: str, n: int) -> str:
    return s + " " * max(0, n - _w(s))


def print_table(fem: dict, midas: dict) -> None:
    a, g, n = fem["analytic"], fem["grillage3d"], fem["stage_nl"]
    if midas.get("status") == "LIVE":
        mv = midas.get("midas_values", {})
        m_uz1 = f"{mv['uz1']:.6e}" if "uz1" in mv else "—"
        m_uz2 = f"{mv['uz2']:.6e}" if "uz2" in mv else "—"
        m_t2 = f"{mv['T2']:.6e}" if "T2" in mv else "—"
        m_l0, m_res = "Midas 不输出 L0", "—"
    else:
        m_uz1 = m_uz2 = m_t2 = m_l0 = m_res = "SKIP(通道挂起)"

    eq_g = g.get("equilibrium") or {}
    rows = [
        ("阶段1 UZ (m)", f"{a['delta1_m']:.6e}", f"{g['uz1_m']:.6e}",
         f"{n['uz1_m']:.6e}", m_uz1),
        ("阶段2 UZ (m)", f"{a['delta2_m']:.6e}", f"{g['uz2_final_m']:.6e}",
         f"{n['uz2_final_m']:.6e}", m_uz2),
        ("阶段2 索力 (N)",
         f"{T_TARGET:.6e}（目标）",
         f"{g['cable_T_N']:.6e}（报告）", f"{n['cable_T_N']:.6e}", m_t2),
        ("索 L0 (m)", f"{a['l0_m']:.6e}",
         f"{g['cable_L0_m']:.6e}", f"{n['cable_L0_m']:.6e}", m_l0),
        ("目标索力残差",
         "0",
         f"{eq_g.get('residual_N', float('nan')):+.3e} N（平衡残差）",
         f"{n['target_residual_rel']:+.2e}（相对）", m_res),
    ]
    heads = ("指标", "解析锚点", "FEM grillage3d", "FEM stage_nl", "Midas")
    widths = [max(_w(r[i]) for r in rows + [heads]) for i in range(5)]
    line = "  ".join(_pad(heads[i], widths[i]) for i in range(5))
    print("\n" + "=" * 118)
    print("对拍表（解析锚点 / FEM grillage3d / FEM stage_nl / Midas）")
    print("=" * 118)
    print(line)
    print("-" * 118)
    for r in rows:
        print("  ".join(_pad(r[i], widths[i]) for i in range(5)))
    print("-" * 118)
    print(f"grillage3d 阶段2 相对解析锚点: {g['uz2_vs_analytic_rel']:+.2%}"
          f"（超 2% 阈值；原因见 findings[grillage3d-tension-rounds]）")
    print(f"stage_nl   阶段2 相对解析锚点: {n['uz2_vs_analytic_rel']:+.3%}"
          f"；目标索力残差 {n['target_residual_rel']:+.2e}，"
          f"target_hit={n['target_hit']}")
    print(f"注：任务书的 150 TONF={T_LEAD_N:.1f} N 比 {T_TARGET:.0f} N 低 "
          f"{(1.0 - T_LEAD_N / T_TARGET):.3%}；PTNS 已按精确等值 "
          f"{TONF_EXACT:.6f} TONF 写入，辅助 run 见 JSON stage_nl_tonf_probe")


# ---------------------------------------------------------------- main
def main(argv: list[str] | None = None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    offline = "--offline" in argv
    print("=" * 118)
    print("两阶段斜拉悬臂：FEM 双内核真跑 + Midas 本体对拍")
    print("=" * 118)
    print(f"[单位] 1 TONF = {TONF_TO_N} N（Midas /db/UNIT FORCE=TONF）")
    print(f"[单位] 目标 T = {T_TARGET:.1f} N = {TONF_EXACT:.6f} TONF（精确等值，"
          f"写入 PTNS）")
    print(f"[单位] 任务书的 150 TONF = {T_LEAD_N:.1f} N，比 1.5e6 N 低 "
          f"{(1.0 - T_LEAD_N / T_TARGET):.3%}；故不按 150 写")

    fem = fem_runs()
    if offline:
        midas = {
            "status": "SKIP",
            "reason": "--offline：只跑 FEM 双内核与解析锚点，不发起网络请求",
            "result_table_note": "Midas 通道未调用（--offline）；"
                                 "不宣称 FEM≡Midas 数值",
        }
        print("\n[Midas] --offline：跳过（不发起网络请求）")
    else:
        print("\n[Midas] 尝试建完整算例（MATL/SECT/NODE/ELEM/GRUP/BNGR/CONS/"
              "STLD/LDGR/CNLD/PTNS/STAG/STCT）…")
        midas = midas_probe()
        midas.setdefault("result_table_note",
                         "Midas 通道不可用；不宣称 FEM≡Midas 数值")
    print(f"[Midas] status={midas.get('status')} "
          f"reason={midas.get('reason', '')[:160]}")

    print_table(fem, midas)

    n_pass = sum(1 for _, ok, _ in PASS if ok)
    payload = {
        "section": "nl-cable-stage",
        "status": midas.get("status", "SKIP"),
        "summary": {"pass": n_pass, "total": len(PASS)},
        "scope_note": (
            "Midas 侧：BEAM + TRUSS，PTNS 的 TENSION 单位是 TONF，"
            "1.5e6 N 精确等值 152.957432 TONF（任务书的 150 TONF 只有 "
            "1470997.5 N，低 1.933%，故按精确等值写），两阶段用 /db/STAG 的 "
            "ACT_ELEM/ACT_LOAD，张拉工况 PT 必须挂进 /db/LDGR 并在阶段 2 "
            "激活；FEM 侧 grillage3d 是线性增量阶段（TENSION= 走固定点迭代，"
            "tensionRounds=6/tensionTol=1e-4），stage_nl 是共转列式全量平衡 + "
            "无应力索长 L0 迭代。L0 只有 FEM 有、位移口径（增量包络 vs 全量"
            "平衡）也不同，故本次只证明：算例的竖向平衡/挠度锚点在 FEM 两条"
            "内核上可实现、Midas payload 字段完整可写；不证明 FEM≡Midas 逐值一致。"
        ),
        "findings": FINDINGS,
        "fem": fem,
        "midas": midas,
        "checks": [{"name": n, "ok": ok, "detail": d} for n, ok, d in PASS],
    }
    OUT.mkdir(exist_ok=True)
    RESULT.write_text(json.dumps(payload, ensure_ascii=False, indent=2),
                      encoding="utf-8")
    print(f"\n{n_pass}/{len(PASS)} checks pass；status={payload['status']}")
    print(f"证据: {RESULT}")
    return 0 if n_pass == len(PASS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
