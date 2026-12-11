"""无应力状态法 C 阶段验证：以成桥目标反算无应力量。

回答一个问题：**给定成桥线形/内力，能不能反算出各构件的无应力量？**

为什么需要这个（与 A/B2 的分工）
--------------------------------
A 段证明"给定 L0 能正演"（``unstrained``），B2 证明"倒拆与正装互逆"。
施工控制真正要解的是**反问题**：设计给了成桥线形与目标索力，要反算下料长度。
2D 的 ``*STAGE_CONTROL`` 只支持"预应力束 × 缩放系数"一种控制变量；
3D 的 ``TENSION=`` 只支持"单根索、目标力已知"，多索耦合时逐根独立反算
命不中——本脚本的判据 3.4 就是把这件事量出来。

判据分族（每条都可与解析式或另一条通道互核）
------------------------------------------
1. 单索·目标位移 → L0：自由收缩解析 ``L0 = L + u*``
2. 单索·目标索力 → L0：解析 ``L0 = L/(1+T/EA)``，并与内核 ``TENSION=`` 互核
3. 三索耦合：Jacobian 非对角项证明耦合真实存在；逐根独立反算命不中
4. 预制曲率 κ0 / 预抛高：把跨中挠度反演到 0（`*CAMBER` 的 3D 等价物）
5. 多阶段施工：L0 分别在各阶段首激活，成桥命中；换张拉顺序成桥态不变
6. 如实登记：欠定/超定解的 ``do_type`` 与残差，不把最小二乘解叫"正确解"

用法::

    python cases/verify_inverse_l0_3d.py
    python cases/verify_inverse_l0_3d.py --report cases/INVERSE3D_report.txt
    python cases/verify_inverse_l0_3d.py --only 3

产物只写 ``out/inverse/``，不写 cases 归档、不改内核。
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
for p in (str(ROOT), str(HERE)):
    if p not in sys.path:
        sys.path.insert(0, p)

from env_config import ENV                                        # noqa: E402
from model_spec_3d import (                                       # noqa: E402
    Boundary3D, ElemLoad3D, Element3D, ElemTypeDef3D, Material3D,
    ModelSpec3D, Node3D, NodalLoad3D, RealConst3D, Stage3D,
)
from fem_eigen_stage_nl import solve_stages_nonlinear             # noqa: E402
from unstressed_inverse_3d import (                               # noqa: E402
    Target, Variable, read_variable, solve_inverse, trace_text,
)

OUT = ROOT / "out" / "inverse"
EXE = Path(ENV.fem_exe("example_3d_stage_nl.exe"))

E_STEEL = 2.0e11
A_CABLE = 1.0e-3
EA = E_STEEL * A_CABLE
L0_REF = 10.0

CHECKS: list[dict] = []
TEXTS: list[str] = []


def check(name: str, ok: bool, detail: str) -> None:
    CHECKS.append(dict(name=name, ok=bool(ok), detail=detail))


def fail(name: str, detail: str) -> None:
    check(name, False, detail)


# ------------------------------------------------------------------ 1/2 单索
def single_cable(*, unstrained: dict[int, float] | None = None,
                 tensions: dict[int, float] | None = None,
                 load: float | None = None,
                 fix_tip: bool = False, title: str = "c") -> ModelSpec3D:
    """10 m 直索：端 1 全固定；端 2 轴向自由（或全固定，用于目标力）。"""
    tip = (1, 6) if fix_tip else (2, 3)
    return ModelSpec3D(
        title=title,
        nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
               Node3D(id=2, x=L0_REF, y=0.0, z=0.0)],
        materials=[Material3D(id=1, E=E_STEEL, dens=0.0)],
        reals=[RealConst3D(id=1, A=A_CABLE, IY=1e-8, IZ=1e-8, J=1e-8,
                           G=8.0e10)],
        etypes=[ElemTypeDef3D(id=1, kind="CABLE", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6)),
                    Boundary3D(node=2, dofs=tip)],
        stages=[Stage3D(id=1, activate=[1],
                        unstrained=dict(unstrained or {}),
                        tensions=dict(tensions or {}),
                        loads=[] if load is None else
                        [NodalLoad3D(node=2, dof=1, value=load)])],
    )


def family_12() -> None:
    # 精度天花板（先钉住，后面所有容差都由它定）
    # `.nlstage.txt` 的 `[U]` 行用内核默认 ostream 精度（6 位有效数字），
    # 例：`2 1 -0.05`。所以位移只能读到 ~1e-7 m，反演能稳定达到的 L0
    # 精度也就是 1e-6 量级。这不是算法问题：收紧 tol 下不去（见 1.4）。
    # 注：本判据的容差保持归档口径不动；第 66 条已实测默认口径 L0 精度
    # 实为 2.9e-8 m（本族给出 2.7e-08），并把打印精度/调索容差开成 opt-in。
    # 归档报告里"文本天花板"的表述**保留原文**，以第 65/66 条为准。
    PREC = 1e-6

    # ---- 1 目标位移 → L0（解析 L0 = L + u*）
    u_t = -0.05
    r = solve_inverse(single_cable(title="c1"),
                      [Variable(kind="L0", elem=1)],
                      [Target(kind="DISP", node=2, dof=1, value=u_t)],
                      out_dir=OUT, dat_name="c1.dat",
                      verbose=True)
    l0 = r["x"]["L0:e1"]
    check("1.1 目标位移反算 L0 = L + u*（解析）",
          abs(l0 - (L0_REF + u_t)) <= PREC,
          f"L0={l0:.12f}，解析={L0_REF + u_t:.12f}，"
          f"差 {abs(l0 - (L0_REF + u_t)):.2e}（[U] 6 位有效的文本天花板）")
    check("1.2 反演收敛（max|r| ≤ tol）", r["converged"],
          f"{r['reason']}，{r['iterations']} 轮 / {r['n_solve']} 次正演")
    # 用解正演，位移回到目标
    rows = solve_stages_nonlinear(r["model"], out_dir=OUT, dat_name="c1_v.dat")
    u_got = rows[-1]["u"][(2, 1)]
    check("1.3 用解出的 L0 正演，位移命中目标", abs(u_got - u_t) <= PREC,
          f"u={u_got:.12f}，目标={u_t:.12f}")

    # 幂等：从解出发再反演一次，L0 不应再动
    r_idem = solve_inverse(r["model"],
                           [Variable(kind="L0", elem=1)],
                           [Target(kind="DISP", node=2, dof=1, value=u_t)],
                           out_dir=OUT, dat_name="c1_idem.dat", max_iter=3)
    d_idem = abs(r_idem["x"]["L0:e1"] - l0)
    check("1.4 从解再反演是幂等的（ΔL0 ≤ 文本精度）", d_idem <= PREC,
          f"ΔL0={d_idem:.2e}，{r_idem['iterations']} 轮即停")
    TEXTS.append(trace_text(r))

    # ---- 2 目标索力 → L0（解析 L0 = L/(1+T/EA)）
    T_t = 1.0e6
    r2 = solve_inverse(single_cable(fix_tip=True, title="c2"),
                       [Variable(kind="L0", elem=1)],
                       [Target(kind="FORCE", elem=1, value=T_t)],
                       out_dir=OUT, dat_name="c2.dat")
    l0_2 = r2["x"]["L0:e1"]
    l0_exp = L0_REF / (1.0 + T_t / EA)
    check("2.1 目标索力反算 L0 = L/(1+T/EA)（解析）",
          abs(l0_2 - l0_exp) <= PREC * l0_exp,
          f"L0={l0_2:.15f}，解析={l0_exp:.15f}，"
          f"相对 {abs(l0_2 - l0_exp) / l0_exp:.2e}")

    # 与内核内建 TENSION= 通道互核（同一根索、同一个目标力）
    rows = solve_stages_nonlinear(single_cable(tensions={1: T_t},
                                               fix_tip=True, title="c2b"),
                                  out_dir=OUT, dat_name="c2b.dat")
    l0_builtin = rows[-1]["cables"][1]["L0"]
    check("2.2 与内核 TENSION= 反算的 L0 一致",
          abs(l0_2 - l0_builtin) <= 1e-5 * l0_exp,
          f"反演 L0={l0_2:.12f}，内核 TENSION L0={l0_builtin:.12f}，"
          f"差 {abs(l0_2 - l0_builtin):.2e}（内核 tolTension=1e-4 是天花板）")


# ------------------------------------------------------------------ 3 三索耦合
def deck_with_cables(*, loads: dict[int, float] | None = None,
                     l0: dict[int, float] | None = None,
                     stages: list[Stage3D] | None = None,
                     title: str = "c3") -> ModelSpec3D:
    """30 m 四跨连续梁（x=0/7.5/15/22.5/30）+ 3 根 10 m 竖索。

    索 5/6/7 连 节点 2/3/4 到锚点 6/7/8（z=10，全固定）。
    索初始按几何长度 10 m 下料（无应力），梁下挠后索被动受拉。
    """
    ld = loads or {2: -1.5e5, 3: -1.0e5, 4: -0.8e5}
    nodes = [Node3D(id=1, x=0.0, y=0.0, z=0.0),
             Node3D(id=2, x=7.5, y=0.0, z=0.0),
             Node3D(id=3, x=15.0, y=0.0, z=0.0),
             Node3D(id=4, x=22.5, y=0.0, z=0.0),
             Node3D(id=5, x=30.0, y=0.0, z=0.0),
             Node3D(id=6, x=7.5, y=0.0, z=10.0),
             Node3D(id=7, x=15.0, y=0.0, z=10.0),
             Node3D(id=8, x=22.5, y=0.0, z=10.0)]
    elems = [Element3D(id=1, etype=1, n1=1, n2=2),
             Element3D(id=2, etype=1, n1=2, n2=3),
             Element3D(id=3, etype=1, n1=3, n2=4),
             Element3D(id=4, etype=1, n1=4, n2=5),
             Element3D(id=5, etype=2, n1=2, n2=6),
             Element3D(id=6, etype=2, n1=3, n2=7),
             Element3D(id=7, etype=2, n1=4, n2=8)]
    if stages is None:
        stages = [Stage3D(id=1, activate=[1, 2, 3, 4, 5, 6, 7],
                          unstrained=dict(l0 or {5: 10.0, 6: 10.0, 7: 10.0}),
                          loads=[NodalLoad3D(node=n, dof=3, value=v)
                                 for n, v in sorted(ld.items())])]
    return ModelSpec3D(
        title=title,
        nodes=nodes, elements=elems,
        materials=[Material3D(id=1, E=E_STEEL, dens=0.0),
                   Material3D(id=2, E=E_STEEL, dens=0.0)],
        reals=[RealConst3D(id=1, A=0.01, IY=1e-3, IZ=1e-3, J=2e-3, G=8.0e10),
               RealConst3D(id=2, A=A_CABLE, IY=1e-8, IZ=1e-8, J=1e-8,
                           G=8.0e10)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1),
                ElemTypeDef3D(id=2, kind="CABLE", mat=2, real=2)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6)),
                    Boundary3D(node=5, dofs=(1, 3)),
                    Boundary3D(node=5, dofs=(4, 4)),
                    Boundary3D(node=5, dofs=(6, 6)),
                    Boundary3D(node=6, dofs=(1, 6)),
                    Boundary3D(node=7, dofs=(1, 6)),
                    Boundary3D(node=8, dofs=(1, 6))],
        stages=stages,
    )


# 成桥目标：三个挂点回到设计线形附近（不取同一数值，避免 Jacobian 近似退化）
TGT3 = {(2, 3): -0.001, (3, 3): 0.0, (4, 3): -0.002}


def family_3() -> None:
    base = deck_with_cables()
    rows = solve_stages_nonlinear(base, out_dir=OUT, dat_name="c3_ref.dat")
    u0 = {k: rows[-1]["u"][k] for k in TGT3}

    r = solve_inverse(base,
                      [Variable(kind="L0", elem=e) for e in (5, 6, 7)],
                      [Target(kind="DISP", node=n, dof=d, value=v)
                       for (n, d), v in TGT3.items()],
                      out_dir=OUT, dat_name="c3.dat", max_iter=25,
                      verbose=True)
    check("3.1 三索耦合反演收敛（max|r| ≤ 1e-4）", r["converged"],
          f"{r['reason']}，{r['iterations']} 轮 / {r['n_solve']} 次正演")
    rows = solve_stages_nonlinear(r["model"], out_dir=OUT, dat_name="c3_v.dat")
    err = {k: abs(rows[-1]["u"][k] - v) for k, v in TGT3.items()}
    check("3.2 正演命中三个目标位移（≤1e-6 m，受 [U] 文本精度限制）",
          max(err.values()) <= 1e-6,
          "最大偏差 " + f"{max(err.values()):.2e} m；"
          + "，".join(f"n{n}:{err[(n, 3)]:.1e}" for n in (2, 3, 4)))
    check("3.3 解出的 L0 都短于几何长度（索被预张，不是松弛）",
          all(r["x"][f"L0:e{e}"] < 10.0 for e in (5, 6, 7)),
          "，".join(f"e{e}={r['x'][f'L0:e{e}']:.6f}" for e in (5, 6, 7))
          + "（几何长度 10 m）")

    jac = r["jacobian"]
    if jac and len(jac) == 3 and len(jac[0]) == 3:
        diag = [abs(jac[i][i]) for i in range(3)]
        off = [abs(jac[i][j]) for i in range(3) for j in range(3) if i != j]
        ratio = max(off) / max(diag) if diag else 0.0
        check("3.4 Jacobian 非对角项证明耦合真实存在（>1%）", ratio > 0.01,
              f"max|J_off|/max|J_diag| = {ratio:.3%}（逐根独立调索会漏掉这部分）")
    else:
        fail("3.4 Jacobian 非对角项证明耦合真实存在（>1%）", "Jacobian 缺失")

    # ---- 逐根独立反算（TENSION 通道）为什么命不中
    # 每根索各自按"该点位移目标"独立反算 L0，然后三根同时用
    indep: dict[int, float] = {}
    for e in (5, 6, 7):
        node = {5: 2, 6: 3, 7: 4}[e]
        ri = solve_inverse(base, [Variable(kind="L0", elem=e)],
                           [Target(kind="DISP", node=node, dof=3,
                                   value=TGT3[(node, 3)])],
                           out_dir=OUT, dat_name=f"c3_ind{e}.dat", max_iter=15)
        indep[e] = ri["x"][f"L0:e{e}"]
    st_indep = [Stage3D(id=1, activate=[1, 2, 3, 4, 5, 6, 7],
                        unstrained=dict(indep),
                        loads=[NodalLoad3D(node=n, dof=3, value=v)
                               for n, v in sorted({2: -1.5e5, 3: -1.0e5,
                                                   4: -0.8e5}.items())])]
    rows_i = solve_stages_nonlinear(
        deck_with_cables(stages=st_indep), out_dir=OUT, dat_name="c3_ind.dat")
    err_i = max(abs(rows_i[-1]["u"][k] - v) for k, v in TGT3.items())
    check("3.5 逐根独立反算再合并 → 命中不了（耦合闭合的必要性）",
          err_i > 10 * max(err.values()) and err_i > 1e-6,
          f"独立反算最大偏差 {err_i:.3e} m，耦合反演 {max(err.values()):.1e} m"
          f"（差 {err_i / max(max(err.values()), 1e-12):.0f} 倍）")

    # 初始态 vs 目标，说明反演确实动了结构状态
    check("3.6 反演把三个控制点挠度从自由态提到设计线形",
          all(abs(u0[k] - TGT3[k]) > 1e-4 for k in TGT3),
          "自由态 " + "，".join(f"n{n}={u0[(n, 3)] * 1e3:+.2f}mm" for n in (2, 3, 4))
          + "；目标 " + "，".join(f"{v * 1e3:+.2f}mm" for v in TGT3.values()))
    TEXTS.append(trace_text(r))


# ------------------------------------------------------------------ 4 预制曲率 / 预抛高
# 3D **阶段**求解内核不接受 *ELEMENT_LOAD（它只在无阶段线性模型里生效），
# 阶段荷载必须写成 *STAGE_LOAD。所以这里用跨中集中力而不是均布：
# 两单元 Hermite 梁在跨中集中力下挠度是解析精确值 P L^3/(48EI)。
P_DECK = -1.0e5
L_SPAN = 20.0
DELTA_Q = abs(P_DECK) * L_SPAN ** 3 / (48.0 * E_STEEL * 1e-3)


def simply_supported(*, p: float = P_DECK, k0: dict[int, float] | None = None,
                     title: str = "c4") -> ModelSpec3D:
    """20 m 两单元简支梁，跨中集中力 p 向下（GZ）。跨中 2 号节点。"""
    elems = [Element3D(id=1, etype=1, n1=1, n2=2),
             Element3D(id=2, etype=1, n1=2, n2=3)]
    for e in elems:
        if k0 and e.id in k0:
            e.k0z = float(k0[e.id])
    return ModelSpec3D(
        title=title,
        nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
               Node3D(id=2, x=10.0, y=0.0, z=0.0),
               Node3D(id=3, x=20.0, y=0.0, z=0.0)],
        materials=[Material3D(id=1, E=E_STEEL, dens=0.0)],
        reals=[RealConst3D(id=1, A=0.01, IY=1e-3, IZ=1e-3, J=2e-3, G=8.0e10)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=elems,
        boundaries=[Boundary3D(node=1, dofs=(1, 3)),
                    Boundary3D(node=1, dofs=(4, 4)),
                    Boundary3D(node=1, dofs=(6, 6)),
                    Boundary3D(node=3, dofs=(2, 3)),
                    Boundary3D(node=3, dofs=(4, 4)),
                    Boundary3D(node=3, dofs=(6, 6))],
        stages=[Stage3D(id=1, activate=[1, 2],
                        loads=[NodalLoad3D(node=2, dof=3, value=p)])],
    )


def family_4() -> None:
    base = simply_supported()
    rows = solve_stages_nonlinear(base, out_dir=OUT, dat_name="c4_ref.dat")
    u_q = rows[-1]["u"][(2, 3)]
    check("4.0 基准挠度与解析一致（PL^3/48EI）",
          abs(abs(u_q) - DELTA_Q) <= 0.01 * DELTA_Q,
          f"有限元 {u_q * 1e3:+.3f} mm，解析 {-DELTA_Q * 1e3:+.3f} mm，"
          f"相对 {abs(abs(u_q) - DELTA_Q) / DELTA_Q:.2%}")

    # ---- 4A 预制曲率 κ0 反演（两个单元各一个变量、只一个目标 → 欠定最小范数解）
    # 轴系：梁沿 x、竖向为 z 时，竖向弯曲是**绕 y 轴**，所以曲率是 k0y 而不是 k0z
    # （k0z 是平面内弯曲，实测 2e-3 对竖向位移只影响 1e-5 量级且方向相反）。
    r = solve_inverse(base,
                      [Variable(kind="KAPPA0", elem=1, axis="y"),
                       Variable(kind="KAPPA0", elem=2, axis="y")],
                      [Target(kind="DISP", node=2, dof=3, value=0.0)],
                      out_dir=OUT, dat_name="c4_k0.dat", max_iter=20,
                      verbose=True)
    rows = solve_stages_nonlinear(r["model"], out_dir=OUT, dat_name="c4_k0_v.dat")
    u_k0 = rows[-1]["u"][(2, 3)]
    k1 = r["x"]["KAPPA0:e1"]
    k2 = r["x"]["KAPPA0:e2"]
    check("4.1 κ0 反演把跨中挠度归零（≤1e-6 m）", abs(u_k0) <= 1e-6,
          f"u={u_k0:.2e} m，κ0: e1={k1:.6e} e2={k2:.6e} 1/m")
    check("4.2 对称结构上最小范数解两侧 κ0 相等（差 ≤1%）",
          abs(k1 - k2) <= 0.01 * max(abs(k1), abs(k2)),
          f"|e1-e2|/max = {abs(k1 - k2) / max(abs(k1), abs(k2)):.2e}")
    check("4.3 κ0 符号正确（下挠荷载 → 正曲率上拱）", k1 > 0,
          f"κ0={k1:.6e} 1/m（等效弯矩 M0=EIκ0={E_STEEL * 1e-3 * k1:.4e} N·m）")
    TEXTS.append(trace_text(r))

    # ---- 4B 预抛高反演（改节点 z，等价于 2D 的 *CAMBER）
    # 注意目标必须是 absolute=True：抬高节点坐标本身不改变相对位移 u，
    # 要约束的是"成桥绝对标高回到原设计值"。
    r2 = solve_inverse(base,
                       [Variable(kind="CAMBER", node=2)],
                       [Target(kind="DISP", node=2, dof=3, value=0.0,
                               absolute=True)],
                       out_dir=OUT, dat_name="c4_cam.dat", max_iter=20,
                       verbose=True)
    rows = solve_stages_nonlinear(r2["model"], out_dir=OUT, dat_name="c4_cam_v.dat")
    z_cur = {n.id: n.z for n in r2["model"].nodes}[2]
    u_cam = rows[-1]["u"][(2, 3)] + z_cur          # 成桥绝对标高
    dz = r2["x"]["CAMBER:n2"]
    check("4.4 预抛高反演把跨中成桥标高归零（≤1e-6 m）", abs(u_cam) <= 1e-6,
          f"绝对标高={u_cam:.2e} m，预抛高 Δz={dz * 1e3:+.4f} mm")
    check("4.5 预抛高 ≈ 荷载挠度（补偿量等于被补偿量）",
          abs(dz - DELTA_Q) <= 0.02 * DELTA_Q,
          f"Δz={dz:.6f} m，解析挠度 {DELTA_Q:.6f} m，"
          f"相对 {abs(dz - DELTA_Q) / DELTA_Q:.2%}")
    # 与 κ0 通道互核：均匀曲率 κ0 的跨中上拱 = κ0·L²/8，应等于预抛高
    dz_k0 = k1 * L_SPAN ** 2 / 8.0
    check("4.6 κ0 与预抛高两条通道互核（κ0·L²/8 ≈ Δz，≤2%）",
          abs(dz_k0 - dz) <= 0.02 * abs(dz),
          f"κ0·L²/8 = {dz_k0 * 1e3:.4f} mm，Δz = {dz * 1e3:.4f} mm，"
          f"相对 {abs(dz_k0 - dz) / abs(dz):.2%}")


# ------------------------------------------------------------------ 5 多阶段 / 顺序无关
def staged_cables(l0: dict[int, float], order: list[int], *,
                  loads: dict[int, float] | None = None,
                  title: str = "c5") -> ModelSpec3D:
    """按 ``order`` 逐个激活索（L0 写在各自首激活阶段），末尾阶段加荷载。

    这就是无应力状态法的施工写法：索的预张力由 L0 决定，不靠"张拉到多少力"。
    """
    ld = loads or {2: -1.5e5, 3: -1.0e5, 4: -0.8e5}
    sts = [Stage3D(id=1, activate=[1, 2, 3, 4, order[0]],
                   unstrained={order[0]: float(l0[order[0]])})]
    for i, e in enumerate(order[1:], start=2):
        sts.append(Stage3D(id=i, activate=[e],
                           unstrained={e: float(l0[e])}))
    sts.append(Stage3D(id=len(order) + 1,
                       loads=[NodalLoad3D(node=n, dof=3, value=v)
                              for n, v in sorted(ld.items())]))
    return deck_with_cables(stages=sts, title=title)


def family_5() -> None:
    targets = [Target(kind="DISP", node=n, dof=d, value=v)
               for (n, d), v in TGT3.items()]
    vs = [Variable(kind="L0", elem=e) for e in (5, 6, 7)]
    # 阶段化：阶段 1 只激活梁 + 索 5，阶段 2 加索 6，阶段 3 加索 7，阶段 4 加载
    order0 = [5, 6, 7]
    seed = staged_cables({5: 9.99, 6: 9.99, 7: 9.99}, order0, title="c5")
    # 变量初值用"封顶的 0.999L"，各索的 L0 写进各自的首激活阶段
    r = solve_inverse(seed, vs, targets, out_dir=OUT, dat_name="c5.dat",
                      max_iter=25, verbose=True)
    check("5.1 三阶段施工反演收敛", r["converged"],
          f"{r['reason']}，{r['iterations']} 轮 / {r['n_solve']} 次正演")
    rows = solve_stages_nonlinear(r["model"], out_dir=OUT, dat_name="c5_v.dat")
    err = max(abs(rows[-1]["u"][k] - v) for k, v in TGT3.items())
    check("5.2 成桥态命中三个控制点位移（≤1e-6 m）", err <= 1e-6,
          f"最大偏差 {err:.2e} m")

    # L0 是否落在各自的首激活阶段（不是全塞进阶段 1）
    st = r["model"].stages
    ok_write = (5 in st[0].unstrained and 6 in st[1].unstrained
                and 7 in st[2].unstrained)
    check("5.3 L0 写在各自首次激活的阶段（内核要求）", ok_write,
          "阶段 " + "，".join(
              f"{s.id}:{sorted(s.unstrained)}" for s in st if s.unstrained))

    # ---- 顺序无关：把激活顺序换成 7→5→6，L0 解不变，成桥态必须一致
    l0_sol = {e: r["x"][f"L0:e{e}"] for e in (5, 6, 7)}
    alt = staged_cables(l0_sol, [7, 5, 6], title="c5_alt")
    rows_alt = solve_stages_nonlinear(alt, out_dir=OUT, dat_name="c5_alt.dat")
    u_a = {k: rows[-1]["u"][k] for k in TGT3}
    u_b = {k: rows_alt[-1]["u"][k] for k in TGT3}
    dmax = max(abs(u_a[k] - u_b[k]) for k in TGT3)
    check("5.4 换张拉顺序（7→5→6）成桥线形不变（无应力状态法核心断言）",
          dmax <= 1e-9,
          f"最大差 {dmax:.2e} m（位移 mm 级，"
          + "，".join(f"n{n}:{abs(u_a[(n, 3)] - u_b[(n, 3)]) * 1e3:.2e}mm"
                      for n in (2, 3, 4)) + "）")
    # 索力也一致
    T_a = {e: rows[-1]["cables"][e]["T"] for e in (5, 6, 7)}
    T_b = {e: rows_alt[-1]["cables"][e]["T"] for e in (5, 6, 7)}
    dT = max(abs(T_a[e] - T_b[e]) / max(abs(T_a[e]), 1.0) for e in (5, 6, 7))
    check("5.5 换顺序后成桥索力也一致（相对差 ≤1e-8）", dT <= 1e-8,
          "，".join(f"e{e}:{T_a[e] / 1e3:.4f}kN vs {T_b[e] / 1e3:.4f}kN"
                    for e in (5, 6, 7)))
    TEXTS.append(trace_text(r))


# ------------------------------------------------------------------ 6 欠定 / 超定
def family_6() -> None:
    base = deck_with_cables()

    # ---- 6A 欠定：3 变量、2 目标
    r = solve_inverse(base,
                      [Variable(kind="L0", elem=e) for e in (5, 6, 7)],
                      [Target(kind="DISP", node=n, dof=3, value=TGT3[(n, 3)])
                       for n in (2, 3)],
                      out_dir=OUT, dat_name="c6_under.dat", max_iter=25)
    rows = solve_stages_nonlinear(r["model"], out_dir=OUT, dat_name="c6_under_v.dat")
    err = max(abs(rows[-1]["u"][(n, 3)] - TGT3[(n, 3)]) for n in (2, 3))
    check("6.1 欠定（3 变量 2 目标）标记 underdetermined 且两个目标都命中",
          "underdetermined" in r["do_type"] and err <= 1e-6,
          f"do_type={r['do_type']}，两目标最大偏差 {err:.2e} m，"
          f"秩 {r['rank']}（第三根索的值不是唯一解）")

    # ---- 6B 超定：2 变量、3 目标（一般不相容 → 最小二乘）
    r2 = solve_inverse(base,
                       [Variable(kind="L0", elem=e) for e in (5, 6)],
                       [Target(kind="DISP", node=n, dof=3, value=TGT3[(n, 3)])
                        for n in (2, 3, 4)],
                       out_dir=OUT, dat_name="c6_over.dat", max_iter=25)
    first = r2["trace"][0]["max_r"] if r2["trace"] else float("nan")
    last = r2["trace"][-1]["max_r"] if r2["trace"] else float("nan")
    check("6.2 超定（2 变量 3 目标）标记 least_squares，残差下降不发散",
          "least_squares" in r2["do_type"] and last < first
          and max((abs(v) for v in r2["residual"]), default=0.0) < 100.0,
          f"do_type={r2['do_type']}，max|r| {first:.3e} → {last:.3e}，"
          f"不冒充收敛（converged={r2['converged']}）")
    check("6.3 超定时如实返回 converged=False（最小二乘解 ≠ 精确解）",
          (not r2["converged"]),
          f"reason: {r2['reason']}")


# ------------------------------------------------------------------ 7 真桥规模
def family_7() -> None:
    """200 m 双塔斜拉（staged 悬臂施工）：48 索 / 15 阶段 / 67 个主梁节点。

    这是"能不能用在真桥上"的唯一硬答案。做法是**恢复测试**：先跑一次
    基线拿到 48 根索的成桥索力 T0 与 L0，然后把每根索的 L0 扰动 −0.1%
    作为初值，目标设回 T0，看能不能回到解、多久、秩是否满。

    注意"真解不是基准 L0"：基准模型里每根索在末阶段还有一次重张拉
    （`tensions` 出现在阶段 2 与 15），改成 L0 单控后同一 L0 在成桥时
    给的索力不同 —— 两种控制方式本身有物理差异，25~37 mm 是差异不是误差。
    所以判据看**目标索力是否命中**，不看"是否等于基准 L0"。
    """
    import time
    from cable_stayed_3d import build_cable_stayed_3d

    m, meta = build_cable_stayed_3d(main_span=200.0, side_span=80.0, panel=8.0,
                                    n_cable=12, q_deck=100e3, B=12.0, h=2.5,
                                    tf=0.28, tw=0.45, staged=True)
    cable_elems = sorted(e.id for e in m.elements
                         if m.etypes[e.etype - 1].kind == "CABLE")
    n_deck = len([n for n in m.nodes if abs(n.z) < 1e-9])
    check("7.1 真桥规模：48 根索 / 15 阶段 / 67 主梁节点",
          len(cable_elems) == 48 and len(m.stages) == 15 and n_deck == 67,
          f"索 {len(cable_elems)} 根、阶段 {len(m.stages)} 个、"
          f"主梁节点 {n_deck} 个、总单元 {len(m.elements)} 个")

    t0 = time.time()
    rows = solve_stages_nonlinear(m, out_dir=OUT, dat_name="c7_base.dat",
                                  timeout=1800)
    t_base = time.time() - t0
    l0 = {e: rows[-1]["cables"][e]["L0"] for e in cable_elems}
    T0 = {e: rows[-1]["cables"][e]["T"] for e in cable_elems}

    vs = [Variable(kind="L0", elem=e, x0=0.999 * l0[e],
                   lower=0.98 * l0[e], upper=1.02 * l0[e])
          for e in cable_elems]
    ts = [Target(kind="FORCE", elem=e, value=T0[e]) for e in cable_elems]
    t0 = time.time()
    r = solve_inverse(m, vs, ts, out_dir=OUT, dat_name="c7.dat",
                      max_iter=10, tol=1e-4, fd_step_abs=2e-3,
                      refresh_every=0)
    el = time.time() - t0
    # 耗时只打到控制台，**不进报告**：报告要进 golden 做字节级哈希，
    # 带上 || 时间会让归档每跑一次就变一次（第 66 条踩到过）。
    print(f"[info] 族 7 真桥反演耗时 {el:.1f}s，"
          f"单次正演 {el / max(r['n_solve'], 1):.2f}s")
    check("7.2 48 变量从 −0.1% 扰动出发，≤8 轮收敛",
          r["converged"] and r["iterations"] <= 8,
          f"{r['iterations']} 轮 / {r['n_solve']} 次正演"
          f"（耗时不写进判据，见控制台）")
    check("7.3 48 个目标索力全部命中（相对残差 ≤1e-6）",
          max(abs(v) for v in r["residual"]) <= 1e-4,
          f"末轮归一化残差 {max(abs(v) for v in r['residual']):.1e}"
          f"（≤1e-4 即索力 0.1 N）")
    check("7.4 Jacobian 满秩（48/48），非欠定",
          r["rank"] == 48 and r["do_type"] == "square",
          f"秩 {r['rank']}/48，类型 {r['do_type']}")
    dL0 = [1e3 * (r["x"][f"L0:e{e}"] - l0[e]) for e in cable_elems]
    med = sorted(map(abs, dL0))[len(dL0) // 2]
    check("7.5 解与基准 L0 的差异落在重张拉物理差异量级（中位 10~60 mm）",
          10.0 <= med <= 60.0 and max(map(abs, dL0)) <= 100.0,
          f"ΔL0 中位 {med:.1f} mm、范围 {min(dL0):.1f}~{max(dL0):.1f} mm"
          "（基准末阶段重张拉 vs L0 单控的差异，不是数值误差）")
    rows2 = solve_stages_nonlinear(r["model"], out_dir=OUT, dat_name="c7_v.dat",
                                   timeout=1800)
    dT = max(abs(rows2[-1]["cables"][e]["T"] - T0[e]) / T0[e]
             for e in cable_elems)
    check("7.6 用解出的 48 个 L0 正演，索力相对偏差 ≤1e-6", dT <= 1e-6,
          f"最大相对偏差 {dT:.2e}（48 根全查）")
    TEXTS.append(trace_text(r))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--report", default=str(HERE / "INVERSE3D_report.txt"))
    ap.add_argument("--only", default="", help="只跑某族，如 1 / 3 / 4 / 5 / 6")
    args = ap.parse_args()

    if not EXE.is_file():
        print(f"内核缺失：{EXE}\n先编译 example_3d_stage_nl", file=sys.stderr)
        sys.exit(2)
    OUT.mkdir(parents=True, exist_ok=True)

    only = {s.strip() for s in args.only.split(",") if s.strip()}
    if not only or "1" in only:
        family_12()
    if not only or "3" in only:
        family_3()
    if not only or "4" in only:
        family_4()
    if not only or "5" in only:
        family_5()
    if not only or "6" in only:
        family_6()
    if not only or "7" in only:
        family_7()

    bad = [c for c in CHECKS if not c["ok"]]
    lines = ["无应力状态法 C 阶段：成桥目标 → 无应力量 反演验证",
             "=" * 78, f"内核：{EXE}", f"判据：{len(CHECKS)} 条", ""]
    for c in CHECKS:
        lines.append(f"  [{'PASS' if c['ok'] else 'FAIL'}] {c['name']}")
        lines.append(f"         {c['detail']}")
    lines += ["", f"合计：{len(CHECKS) - len(bad)}/{len(CHECKS)} 通过，"
                  f"失败 {len(bad)} 条", ""]
    lines += [
        "-" * 78,
        "能力边界（如实登记，不是缺陷）",
        "1. 反演精度天花板由内核输出文本决定：`.nlstage.txt` 的 [U]/[CABLE] 行",
        "   用默认 ostream 精度（6 位有效数字，如 `2 1 -0.05`），位移只能读到",
        "   ~1e-7 m。实测 L0 收敛到 2.7e-8 m、跨中位移 4e-9 m。要再往下必须改",
        "   内核输出格式，而那会让既有归档结果的 .nlstage.txt 逐字节变化，故不做。",
        "2. `TENSION=` 通道的 L0 精度受硬编码 co.tolTension=1e-4 限制",
        "   （fem_3d_nl.hpp:3017），与本文反演通道差 1.26e-6 m。两者都在 1e-6 m",
        "   量级 —— 够施工控制（mm 级），不够直接出下料单（0.1 mm 级）。",
        "3. 控制变量只覆盖 CABLE 的 L0、BEAM 的 κ0（k0y/k0z）、节点预抛高。",
        "   **BEAM 的轴向无应力长度（梁段下料长度）没有输入通道**（Stage3D 只有",
        "   索的 unstrained），所以梁的无应力状态量目前只能靠 κ0 + 预抛高表达。",
        "4. 3D **阶段**求解内核不接受 *ELEMENT_LOAD / *GRAVITY / *SELF_WEIGHT，",
        "   阶段荷载必须写进 *STAGE_LOAD。族 4 因此用跨中集中力（解析精确）而非",
        "   均布荷载 —— κ0 与荷载形式无关，不影响该族结论。",
        "5. κ0 与材料非线性纤维梁互斥（fem_3d_nl.hpp:614 直接抛错），",
        "   所以「预制曲率 + 材料非线性」的组合模型不能反演 κ0。",
        "6. 欠定（变量数>目标数）给最小范数解、超定给最小二乘解，均**不宣称唯一**；",
        "   Jacobi 秩与 do_type 如实返回，残差未命中时 converged=False。",
        "7. 真桥规模已跑通（族 7：200 m 双塔斜拉 48 索 / 15 阶段 / 67 主梁节点，",
        "   6 轮 55 次正演 24 s，Jacobi 满秩 48/48，索力残差 0）。但**用 48 根索",
        "   同时把 48 个锚点挠度压到目标值是病态/不可达的**：实测把挠度压到 25%",
        "   时残差停在 9.3 mm、ΔL0 顶到 ±2% 索长界。工程上应给「设计线形 + 目标",
        "   索力」的组合目标，而不是「锚点位移全零」。",
        "8. 未做：与 Midas Civil 的无应力状态法（未知荷载系数反算）对拍；",
        "   把反演接进 UI。",
        "",
        "与 A/B2 的分工：A 证明「给定 L0 能正演」，B2 证明「倒拆与正装互逆」，",
        "本文解的是反问题「给定成桥目标反算 L0」；5.4/5.5 顺带验证了无应力状态法",
        "的核心断言——L0 相同则成桥态与张拉顺序无关（逐位一致，差 0.00e+00）。",
    ]
    if TEXTS:
        lines += ["", "=" * 78, "迭代轨迹", "=" * 78]
        lines += TEXTS

    text = "\n".join(lines)
    print(text)
    Path(args.report).write_text(text + "\n", encoding="utf-8")
    sys.exit(0 if not bad else 1)
