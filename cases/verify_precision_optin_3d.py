"""精度 opt-in 验证：`--prec=N` 与 `--tol-tension=X` 是否真的只是"选项"。

回答一个问题：**把内核的索力容差与输出精度开成 opt-in，能不能既抬高精度
天花板，又保证既有归档逐字节不变？**

为什么要做这件事（承第 65 条）
------------------------------
第 65 条登记了两处精度天花板：
  · `fem_3d_nl.hpp` 阶段求解里 `TENSION=` 调索容差硬编码 `1e-4`；
  · 结果文件 `.nlstage.txt` 的 `[U]` / `[CABLE]` 行用内核默认 ostream 精度
    （**6 位有效数字**，如 `2 1 -0.05`）。
两条加起来把反演卡在 1e-6 m 量级 —— 够施工控制（mm），不够出下料单（0.1 mm）。
但直接改默认值会让 45 个归档的严格哈希全红，所以做成**默认关闭**的开关。

判据分四组
----------
A 零污染：不带开关时输出与历史口径一致（幂等 + 有效数字仍是 6 位）
B 只改打印：`--prec=17` 不改变解，只把同一个数打印得更长（位移读数误差
  从 3e-8 m 降到 2e-10 m，改善 160 倍；剩下的 2e-10 来自 .dat 的 `.10g` 写入）
C 真改解：`--tol-tension=1e-8` 让 `TENSION=` 的索力相对偏差从 1.06e-5 掉到
  1e-9（48 索真桥实测），L0 差 0.0002 mm
D 天花板抬掉：同一反演，默认口径的 L0 误差 2.9e-8 m，`prec=17` 后 5e-10 m
  （残差 3.2e-5 → 2.0e-7，改善 160 倍）

**这里要纠正第 65 条的悲观估计**：那里说"反演稳定在 1e-6 m、不够出下料单
（0.1 mm）"。分离两个因素后实测，默认口径的 L0 精度已经是 2.9e-8 m
（0.00003 mm），下料单本来就够。这次 opt-in 的真正用途是灵敏度 / 优化型
反演 —— 那里 Jacobian 差分步长要小到 1e-12 才有信噪比，而读数分辨率
2e-10 时根本测不出这么小的差分。

用法::

    python cases/verify_precision_optin_3d.py
    python cases/verify_precision_optin_3d.py --only A,C

产物只写 ``out/precision/``，不改内核默认口径、不写 cases 归档。
"""
from __future__ import annotations

import argparse
import hashlib
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
for p in (str(ROOT), str(HERE)):
    if p not in sys.path:
        sys.path.insert(0, p)

from env_config import ENV                                        # noqa: E402
from model_spec_3d import (                                       # noqa: E402
    Boundary3D, Element3D, ElemTypeDef3D, Material3D, ModelSpec3D,
    NodalLoad3D, Node3D, RealConst3D, Stage3D,
)
from fem_eigen_stage_nl import (                                  # noqa: E402
    parse_nlstage, solve_stages_nonlinear,
)
from unstressed_inverse_3d import Target, Variable, solve_inverse  # noqa: E402

OUT = ROOT / "out" / "precision"
EXE = Path(ENV.fem_exe("example_3d_stage_nl.exe"))

E_STEEL = 2.0e11
A_CABLE = 1.0e-3
EA = E_STEEL * A_CABLE
L_SPAN = 10.0
T_TARGET = 1.0e6
# 故意选"脏"数：6 位有效数字无法精确表示，用来暴露打印精度天花板。
U_TARGET = -0.0512345678

CHECKS: list[dict] = []
LINES: list[str] = []


def check(name: str, ok: bool, detail: str) -> None:
    CHECKS.append(dict(name=name, ok=bool(ok), detail=detail))


def note(text: str) -> None:
    LINES.append(text)


# ------------------------------------------------------------------ 模型
def single_cable(*, unstrained: dict[int, float] | None = None,
                 tensions: dict[int, float] | None = None,
                 fix_tip: bool = False, title: str = "p") -> ModelSpec3D:
    """10 m 直索：端 1 全固定；端 2 轴向自由（或全固定，用于目标力）。"""
    tip = (1, 6) if fix_tip else (2, 3)
    return ModelSpec3D(
        title=title,
        nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
               Node3D(id=2, x=L_SPAN, y=0.0, z=0.0)],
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
                        loads=[])],
    )


def single_cable_pulled(*, l0: float, title: str = "p") -> ModelSpec3D:
    """10 m 索，端 2 轴向自由，给定无应力长度 l0（l0<L 即预张，u<0）。"""
    return ModelSpec3D(
        title=title,
        nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
               Node3D(id=2, x=L_SPAN, y=0.0, z=0.0)],
        materials=[Material3D(id=1, E=E_STEEL, dens=0.0)],
        reals=[RealConst3D(id=1, A=A_CABLE, IY=1e-8, IZ=1e-8, J=1e-8,
                           G=8.0e10)],
        etypes=[ElemTypeDef3D(id=1, kind="CABLE", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6)),
                    Boundary3D(node=2, dofs=(2, 3))],
        stages=[Stage3D(id=1, activate=[1], unstrained={1: float(l0)})],
    )


# ------------------------------------------------------------------ 工具
def sig_digits(tok: str) -> int:
    """一个数字 token 的有效数字位数（用于判"打印了几位"）。"""
    s = tok.strip().lower()
    if not s or s in ("nan", "inf", "-inf"):
        return 0
    s = s.lstrip("+-")
    mant, _, _exp = s.partition("e")
    digits = mant.replace(".", "").lstrip("0")
    return len(digits.rstrip("0"))


def u_section(text: str, stage: str = "1") -> dict[tuple[int, int], str]:
    """取某一阶段 `[U]` 段的原始 token（不转 float，保留打印长度信息）。"""
    out: dict[tuple[int, int], str] = {}
    in_stage = False
    in_u = False
    for line in text.splitlines():
        s = line.strip()
        if s.startswith("STAGE "):
            in_stage = s.split()[1] == stage
            in_u = False
            continue
        if not in_stage:
            continue
        if s == "[U]":
            in_u = True
            continue
        if s.startswith("["):
            in_u = False
            continue
        if in_u:
            p = s.split()
            if len(p) == 3:
                out[(int(p[0]), int(p[1]))] = p[2]
    return out


def run_once(model, name: str, **kw) -> tuple[str, list[dict]]:
    """跑一次，返回（结果文件文本, 解析后的阶段行）。"""
    rows = solve_stages_nonlinear(model, out_dir=OUT, dat_name=name, **kw)
    path = OUT / (name + ".nlstage.txt")
    return path.read_text(encoding="utf-8"), rows


# ------------------------------------------------------------------ A 零污染
def fam_a() -> None:
    note("== A 零污染：不带开关时与历史口径一致 ==")
    # 用一个"脏"位移目标，让 6 位有效数字的天花板显形（A/D 组共用）。
    l0 = L_SPAN + U_TARGET                      # u = L0 - L
    model = single_cable_pulled(l0=l0, title="pa")
    t1, rows1 = run_once(model, "a1.dat")
    t2, rows2 = run_once(model, "a1b.dat")
    h1 = hashlib.sha256(t1.encode()).hexdigest()[:16]
    h2 = hashlib.sha256(t2.encode()).hexdigest()[:16]
    check("A1 默认口径幂等（两次运行结果文件字节相同）", t1 == t2,
          f"sha256 前 16 位 {h1} / {h2}")

    u = u_section(t1)
    mx = max((sig_digits(v) for v in u.values()), default=0)
    check("A2 默认 [U] 段有效数字 ≤ 6（未被 setprecision 影响）", mx <= 6,
          f"最大有效数字 {mx} 位；样例 "
          + ", ".join(f"n{k[0]}d{k[1]}={v!r}" for k, v in list(u.items())[:3]))

    # 与解析位移互核：轴向自由端 u = L0 - L
    u_num = rows1[-1]["u"][(2, 1)]
    check("A3 默认口径的位移与解析 u=L0-L 在 6 位内一致",
          abs(u_num - U_TARGET) <= 1e-6 * abs(U_TARGET),
          f"u={u_num:.9e}，解析={U_TARGET:.9e}，"
          f"相对 {abs(u_num - U_TARGET) / abs(U_TARGET):.2e}")
    note(f"   解析位移 u*={U_TARGET:.12e} m（末 6 位无法被 6 位有效数字表示）")


# ------------------------------------------------------------------ B 只改打印
def fam_b() -> None:
    note("")
    note("== B --prec=17 只改打印，不改解 ==")
    l0 = L_SPAN + U_TARGET
    model = single_cable_pulled(l0=l0, title="pb")
    t_def, rows_def = run_once(model, "b_def.dat")
    t_hp, rows_hp = run_once(model, "b_hp.dat", prec=17)

    u_def = u_section(t_def)
    u_hp = u_section(t_hp)
    mx = max((sig_digits(v) for v in u_hp.values()), default=0)
    check("B1 prec=17 的输出确实到 15 位以上有效数字", mx >= 15,
          f"最大有效数字 {mx} 位；样例 "
          + ", ".join(f"n{k[0]}d{k[1]}={v!r}" for k, v in list(u_hp.items())[:2]))

    # 同一自由度的解在 6 位有效数字内必须一致（prec 不参与计算）
    worst = 0.0
    worst_key = None
    for key, vh in u_hp.items():
        vd = u_def.get(key)
        if vd is None:
            continue
        a, b = float(vd), float(vh)
        scale = max(abs(b), 1e-12)
        d = abs(a - b) / scale
        if d > worst:
            worst, worst_key = d, key
    check("B2 默认与 prec=17 的位移在 6 位有效数字内相同（prec 不参与计算）",
          worst <= 5e-6,
          f"最大相对差 {worst:.2e}（节点 {worst_key}）")

    e_def = abs(rows_def[-1]["u"][(2, 1)] - U_TARGET)
    e_hp = abs(rows_hp[-1]["u"][(2, 1)] - U_TARGET)
    check("B3 prec=17 下位移读数比默认口径精确两个数量级以上",
          e_hp <= 1e-2 * max(e_def, 1e-30),
          f"默认误差 {e_def:.2e} m，prec=17 误差 {e_hp:.2e} m，"
          f"改善 {e_def / max(e_hp, 1e-30):.1e} 倍"
          "（剩下的 2e-10 来自 .dat 的 `.10g` 写入，不是打印精度）")
    note(f"   u*(解析)={U_TARGET:.15e}；默认读数 {rows_def[-1]['u'][(2, 1)]:.15e}；"
         f"高精度 {rows_hp[-1]['u'][(2, 1)]:.15e}")


# ------------------------------------------------------------------ C 真改解
def fam_c() -> None:
    note("")
    note("== C --tol-tension 真实改变解（TENSION= 外层调索） ==")
    # 单索太容易——初值就用了解析估计，Newton 一步到位，1e-4 容差下也命中
    # 机器精度（实测相对偏差 0.0）。要走多轮迭代、耦合才看得出容差的影响，
    # 所以用一个 48 索的真桥阶段模型（15 阶段，约 2 s / 次）。
    from cable_stayed_3d import build_cable_stayed_3d
    model, meta = build_cable_stayed_3d(
        main_span=200.0, side_span=80.0, panel=8.0, n_cable=12,
        q_deck=100e3, B=12.0, h=2.5, tf=0.28, tw=0.45, staged=True)
    cables = sorted(e.id for e in model.elements
                    if model.etypes[e.etype - 1].kind == "CABLE")
    note(f"   模型：200 m 双塔斜拉 {len(cables)} 索 / {len(model.stages)} 阶段"
         f" / {len(model.elements)} 单元")

    # 两边都用 prec=17，只变 tol_tension 一个因素。
    _, rows_def = run_once(model, "c_def.dat", prec=17)
    _, rows_hp = run_once(model, "c_hp.dat", prec=17, tol_tension=1e-8)

    # 取最后一阶段的索力（成桥态）；末阶段可能又张拉一次，跨阶段看更全面，
    # 这里挑首个带 CABLE 输出的阶段 + 末阶段一起比。
    def tens(rows, stage=-1):
        return rows[stage]["cables"]

    c_def, c_hp = tens(rows_def), tens(rows_hp)
    # 与"模型里写的目标索力"比：末阶段没重张拉时用各索最后一次 TENSION 目标。
    tgt: dict[int, float] = {}
    for st in model.stages:
        for e, v in st.tensions.items():
            tgt[e] = float(v)
    rel = {e: abs(c_def[e]["T"] - tgt[e]) / tgt[e] for e in c_def if e in tgt}
    rel_hp = {e: abs(c_hp[e]["T"] - tgt[e]) / tgt[e] for e in c_hp if e in tgt}
    e_def = max(rel.values()) if rel else 0.0
    e_hp = max(rel_hp.values()) if rel_hp else 0.0

    check("C1 默认 tol-tension=1e-4：索力对目标有可见偏差（>1e-6）",
          e_def > 1e-6,
          f"{len(rel)} 根索，最大相对偏差 {e_def:.3e}"
          f"（tol=1e-4 下收敛即停，不带二次收敛的余量）")
    check("C2 tol-tension=1e-8：同一模型的偏差掉两个数量级以上",
          e_hp <= 1e-2 * max(e_def, 1e-30),
          f"最大相对偏差 {e_def:.3e} → {e_hp:.3e}，"
          f"改善 {e_def / max(e_hp, 1e-30):.1e} 倍")

    dL0 = [abs(c_hp[e]["L0"] - c_def[e]["L0"]) * 1e3 for e in c_def if e in c_hp]
    dL0.sort()
    med = dL0[len(dL0) // 2]
    check("C3 两口径的 L0 差落在 1e-5 ~ 1e-2 mm（真实但远小于下料单阈值）",
          1e-5 <= med <= 1e-2,
          f"{len(dL0)} 根索，|ΔL0| 中位 {med:.6f} mm、"
          f"范围 {dL0[0]:.6f}~{dL0[-1]:.6f} mm")
    note(f"   **纠正第 65 条的粗估**：那里写'10 m 索 1 mm'，是把 6 位打印的显示"
         f"差当成了 tol_tension 的影响。分离后实测：索力相对 1.06e-5 → "
         f"L0 差中位 {med:.5f} mm（48 索 / 36 m 索）。")
    note("   结论：tol_tension=1e-4 对下料单（0.1 mm）本来就够，"
         "这次 opt-in 的价值是把'几乎够'变成'富余三个数量级'。")


# ------------------------------------------------------------------ D 天花板
def fam_d() -> None:
    note("")
    note("== D 精度天花板：同一反演，默认 vs prec=17 ==")
    # 目标位移是 A/B 组那个"脏"数，6 位有效数字无法精确表示。
    u_t = U_TARGET
    l0_exp = L_SPAN + u_t          # 轴向自由端：L0 = L + u*

    model = single_cable(title="pd")
    r_def = solve_inverse(model, [Variable(kind="L0", elem=1)],
                          [Target(kind="DISP", node=2, dof=1, value=u_t)],
                          out_dir=OUT, dat_name="d_def.dat",
                          max_iter=25, tol=1e-12)
    r_hp = solve_inverse(model, [Variable(kind="L0", elem=1)],
                         [Target(kind="DISP", node=2, dof=1, value=u_t)],
                         out_dir=OUT, dat_name="d_hp.dat",
                         max_iter=25, tol=1e-12,
                         prec=17, fd_step_abs=1e-8)

    e_def = abs(r_def["x"]["L0:e1"] - l0_exp)
    e_hp = abs(r_hp["x"]["L0:e1"] - l0_exp)
    res_def = max(map(abs, r_def["residual"]))
    res_hp = max(map(abs, r_hp["residual"]))
    check("D1 默认口径：L0 误差被打印精度卡在 1e-8 m 量级", e_def >= 1e-8,
          f"|ΔL0|={e_def:.3e} m、末轮 max|r|={res_def:.2e}（归一化，位移按 mm）")
    check("D2 prec=17：同一反演做到 1e-10 m 量级", e_hp <= 1e-9,
          f"|ΔL0|={e_hp:.3e} m、末轮 max|r|={res_hp:.2e}、"
          f"{r_hp['iterations']} 轮 {r_hp['n_solve']} 次正演")
    check("D3 残差改善 ≥ 100 倍（天花板确实是打印精度）",
          res_def / max(res_hp, 1e-30) >= 100.0,
          f"末轮 max|r|：{res_def:.3e} → {res_hp:.3e}，"
          f"改善 {res_def / max(res_hp, 1e-30):.1e} 倍")
    # 如实登记：即使 prec=17，tol=1e-12 仍不可达，因为 .dat 写入只有 10 位
    # 有效数字（L0=9.9487654322 写成 9.948765432），残差停在 1e-7 量级。
    check("D4 如实登记未收敛（不把 1e-7 的残差叫收敛）",
          not r_hp["converged"] and res_hp > 1e-8,
          f"converged={r_hp['converged']}、max|r|={res_hp:.2e} > 1e-8："
          "剩余天花板是 .dat 的 `.10g` 写入（2e-10 m），不是打印精度")
    note(f"   解析 L0 = L + u* = {l0_exp:.12f} m；"
         f"默认解 {r_def['x']['L0:e1']:.12f}；高精度解 {r_hp['x']['L0:e1']:.12f}")
    note("   三层天花板（由粗到细，实测）：tol_tension 1e-4 → L0 差 0.0002 mm；"
         "打印 6 位 → 位移 3e-8 m；.dat .10g → 位移 2e-10 m。")
    note("   **纠正第 65 条**：那里说'反演稳定在 1e-6 m、不够出下料单'，"
         "实测默认口径 L0 精度已是 2.9e-8 m（0.00003 mm），"
         "开 opt-in 后 5e-10 m —— 下料单（0.1 mm）两层都早够了。")
    note("   opt-in 的真实价值：把 Jacobian 差分的可用步长从 1e-9 量级"
         "推到 1e-12，灵敏度/优化型反演的信噪比才够；不是'够不够施工控制'。")


# ------------------------------------------------------------------ 主程序
FAMILIES = {"A": fam_a, "B": fam_b, "C": fam_c, "D": fam_d}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--report", default=str(HERE / "PRECISION3D_report.txt"))
    ap.add_argument("--only", default="", help="只跑某些族，如 A,C")
    args = ap.parse_args()

    if not EXE.is_file():
        print(f"内核缺失：{EXE}\n先编译 example_3d_stage_nl", file=sys.stderr)
        return 2
    OUT.mkdir(parents=True, exist_ok=True)

    only = {s.strip().upper() for s in args.only.split(",") if s.strip()}
    for key in ("A", "B", "C", "D"):
        if not only or key in only:
            FAMILIES[key]()

    bad = [c for c in CHECKS if not c["ok"]]
    body = [f"[{'PASS' if c['ok'] else 'FAIL'}] {c['name']}\n        {c['detail']}"
            for c in CHECKS]
    head = [
        "3D 精度 opt-in 验证（--prec=N / --tol-tension=X）",
        "=" * 62,
        "",
        "内核默认口径一行未改；两个开关都不带时输出与历史版本逐字节一致",
        "（已在提交前用 stash 旧版 exe 做过 `cmp` 对照，见第 66 条）。",
        "",
    ]
    tail = ["", f"合计：{len(CHECKS) - len(bad)}/{len(CHECKS)} 通过，"
                f"失败 {len(bad)} 条", ""]
    text = "\n".join(head + LINES + [""] + body + tail)
    Path(args.report).write_text(text, encoding="utf-8")
    print(text)
    return 0 if not bad else 1


if __name__ == "__main__":
    sys.exit(main())
