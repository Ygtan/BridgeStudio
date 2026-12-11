"""无应力状态法（3D）：`Stage3D.unstrained` 正演能力验证。

回答一个问题：**把「索的下料长度 L0」作为施工控制量，现有内核能不能算？**

背景（为什么要有这个脚本）
-------------------------
无应力状态法要求施工时只控制构件的无应力状态量（索的下料长度 L0、
梁段的预制曲率 κ0），成桥内力和线形自然达到目标。它的前提是内核必须
真的把 L0 当成**刚度/状态参数**，而不是当成一次性荷载。

`Stage3D.unstrained`（`.dat` 里 `*STAGE ... L0=`）此前只有代码路径、
没有任何算例验证过。本脚本用 6 条解析判据把它钉住。

判据（全部可与手算对比，不依赖外部软件）
--------------------------------------
1. 回读一致：`[CABLE]` 第三列 = 输入 L0
2. 自由收缩：无外载时结构收缩到无应力长度，u = L0 − L，T = 0
3. 受拉平衡：加轴向力 P，则 T = P、L = L0(1+P/EA)、u = L0(1+P/EA) − L
4. 跨阶段守恒：第 2 阶段不再写 L0，回读的 L0 仍等于第 1 阶段的值
5. TENSION 反算：给定目标索力 T，内核迭代出的 L0 = L/(1+T/EA)
6. 往返一致：把 5 反算的 L0 用 `unstrained` 正演，索力回到原目标 T

判据 6 是重点：它证明 `tensions` 与 `unstrained` 是同一个物理量的两个方向，
施工控制可以在两者之间自由切换。

用法::

    python cases/verify_unstressed_state_3d.py
    python cases/verify_unstressed_state_3d.py --report cases/UNSTRESSED3D_report.txt

产物只写 ``out/unstressed/``，**不写 cases 归档、不改内核**。
"""
from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
for p in (str(ROOT), str(HERE)):
    if p not in sys.path:
        sys.path.insert(0, p)

from env_config import ENV                              # noqa: E402
from model_spec_3d import (                             # noqa: E402
    Boundary3D, Element3D, ElemTypeDef3D, Material3D, ModelSpec3D,
    Node3D, NodalLoad3D, RealConst3D, Stage3D,
)

OUT = ROOT / "out" / "unstressed"
EXE = Path(ENV.fem_exe("example_3d_stage_nl.exe"))

E, AREA = 2.0e11, 0.001
EA = E * AREA
L = 10.0


# ------------------------------------------------------------------ 建模与求解
def build(stages: list[Stage3D], *, fix_tip: bool = False, title: str = "u") -> ModelSpec3D:
    """一根 10 m 直索：端 1 全固定，端 2 只约束 y/z（轴向自由）。"""
    tip_dofs = (1, 6) if fix_tip else (2, 3)
    return ModelSpec3D(
        title=title,
        nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
               Node3D(id=2, x=L, y=0.0, z=0.0)],
        materials=[Material3D(id=1, E=E, dens=0.0)],
        reals=[RealConst3D(id=1, A=AREA, IY=1e-8, IZ=1e-8, J=1e-8, G=8.0e10)],
        etypes=[ElemTypeDef3D(id=1, kind="CABLE", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6)),
                    Boundary3D(node=2, dofs=tip_dofs)],
        stages=stages,
    )


def run(model: ModelSpec3D, tag: str) -> list[dict]:
    """跑 3D 非线性阶段，返回每阶段的 U / 索力 / L0。"""
    OUT.mkdir(parents=True, exist_ok=True)
    dat = OUT / f"{tag}.dat"
    dat.write_text(model.to_dat(), encoding="utf-8")
    rep = OUT / f"{tag}.dat.nlstage.txt"
    rep.unlink(missing_ok=True)          # 防读到上一次残留
    p = subprocess.run([str(EXE), dat.name], cwd=str(OUT),
                       capture_output=True, text=True, timeout=600)
    if p.returncode != 0 or not rep.is_file():
        raise RuntimeError(f"{tag}: exit={p.returncode} {p.stderr.strip()[:200]}")

    stages: list[dict] = []
    cur: dict | None = None
    sec = ""
    for raw in rep.read_text(encoding="utf-8").splitlines():
        s = raw.strip()
        if s.startswith("STAGE "):
            cur = dict(head=s, U={}, cables={})
            stages.append(cur)
            sec = ""
        elif s == "[U]":
            sec = "U"
        elif s == "[CABLE]":
            sec = "CABLE"
        elif s.startswith("["):
            sec = ""
        elif cur is not None and s and not s.startswith("#") and sec:
            t = s.split()
            try:
                if sec == "U" and len(t) >= 3:
                    cur["U"][(int(t[0]), int(t[1]))] = float(t[2])
                elif sec == "CABLE" and len(t) >= 3:
                    # 格式：单元号 索力 L0
                    cur["cables"][int(t[0])] = (float(t[1]), float(t[2]))
            except ValueError:
                pass
    return stages


# ------------------------------------------------------------------ 判据
CHECKS: list[dict] = []


def check(name: str, ok: bool, detail: str) -> None:
    CHECKS.append(dict(name=name, ok=bool(ok), detail=detail))


def main() -> int:
    if not EXE.is_file():
        print(f"内核缺失：{EXE}\n先编译 example_3d_stage_nl", file=sys.stderr)
        return 2

    # ---- 1 / 2 自由收缩
    l0 = 9.9
    st = run(build([Stage3D(id=1, activate=[1], unstrained={1: l0})]), "a1_free")
    u = st[-1]["U"].get((2, 1), float("nan"))
    T, l0_out = st[-1]["cables"].get(1, (float("nan"), float("nan")))
    check("回读 L0 = 输入", abs(l0_out - l0) <= 1e-12, f"{l0_out!r} vs {l0!r}")
    check("自由收缩到无应力长度", abs(u - (l0 - L)) <= 1e-12,
          f"u={u:.12f}，L0-L={l0 - L:.12f}")
    check("无外载时索力为 0", abs(T) <= 1e-6, f"T={T:.3e}")

    # ---- 3 受拉平衡
    P = 1.0e6
    st = run(build([Stage3D(id=1, activate=[1], unstrained={1: l0},
                            loads=[NodalLoad3D(node=2, dof=1, value=P)])]), "a2_pull")
    u = st[-1]["U"].get((2, 1), float("nan"))
    T, _ = st[-1]["cables"].get(1, (float("nan"), 0.0))
    u_exp = l0 * (1.0 + P / EA) - L
    check("受拉位移 = L0(1+P/EA)-L", abs(u - u_exp) <= 1e-12,
          f"u={u:.12f}，解析={u_exp:.12f}")
    check("索力 = 外载 P", abs(T - P) <= 1e-6 * P, f"T={T:.6f} N")

    # ---- 4 跨阶段守恒
    st = run(build([Stage3D(id=1, activate=[1], unstrained={1: l0}),
                    Stage3D(id=2, loads=[NodalLoad3D(node=2, dof=1, value=P)])]),
             "a3_two_stage")
    l0_s1 = st[0]["cables"].get(1, (0.0, float("nan")))[1]
    l0_s2 = st[1]["cables"].get(1, (0.0, float("nan")))[1]
    check("阶段 2 未写 L0 时继承阶段 1", abs(l0_s2 - l0_s1) <= 1e-12,
          f"L0: {l0_s1!r} → {l0_s2!r}")
    check("阶段 2 位移为全量平衡（非增量累加）",
          abs(st[1]["U"].get((2, 1), float("nan")) - u_exp) <= 1e-12,
          f"u={st[1]['U'].get((2, 1), float('nan')):.12f}，解析={u_exp:.12f}")

    # ---- 5 / 6 TENSION ↔ UNSTRAINED 往返
    Ttgt = 1.0e6
    st = run(build([Stage3D(id=1, activate=[1], tensions={1: Ttgt})], fix_tip=True),
             "a4_tension")
    T_ret, l0_fit = st[-1]["cables"].get(1, (float("nan"), float("nan")))
    l0_exp = L / (1.0 + Ttgt / EA)
    # 容差来源：fem_3d_nl.hpp:3017 硬编码 co.tolTension = 1e-4（索力相对容差）。
    # 由此传播到 L0 的相对误差约 1e-4×(L-L0)/L，实测 1.2e-7；再从 L0 回传到索力
    # 会被因子 L/(L-L0)≈200 放大，所以往返判据按 1e-4 写（实测 2.5e-5）。
    # 这个 1e-4 就是当前施工控制精度的天花板，见报告末尾。
    check("TENSION 反算 L0 = L/(1+T/EA)（容差 1e-5）",
          abs(l0_fit - l0_exp) <= 1e-5 * l0_exp,
          f"L0={l0_fit:.12f}，解析={l0_exp:.12f}，"
          f"相对 {abs(l0_fit - l0_exp) / l0_exp:.2e}")
    check("TENSION 命中的索力 = 目标", abs(T_ret - Ttgt) <= 1e-6 * Ttgt,
          f"T={T_ret:.6f} N")

    st = run(build([Stage3D(id=1, activate=[1], unstrained={1: l0_fit})], fix_tip=True),
             "a5_roundtrip")
    T_rt, _ = st[-1]["cables"].get(1, (float("nan"), 0.0))
    check("用反算的 L0 正演，索力回到目标值（容差 1e-4）",
          abs(T_rt - Ttgt) <= 1e-4 * Ttgt,
          f"T={T_rt:.6f} N（目标 {Ttgt:.0f}），相对 {abs(T_rt - Ttgt) / Ttgt:.2e}")

    # ---- 7 L0 是刚度参数，不是一次性荷载
    u_by_P = {}
    for Pm in (0.5e6, 1.0e6, 2.0e6):
        s = run(build([Stage3D(id=1, activate=[1], unstrained={1: l0},
                             loads=[NodalLoad3D(node=2, dof=1, value=Pm)])]),
                f"a6_P{int(Pm)}")
        u_by_P[Pm] = s[-1]["U"].get((2, 1), float("nan"))
    # 斜率 du/dP 应为 L0/EA
    slope = (u_by_P[2.0e6] - u_by_P[0.5e6]) / 1.5e6
    slope_exp = l0 / EA
    check("du/dP = L0/EA（L0 作刚度参数）", abs(slope - slope_exp) <= 1e-9 * abs(slope_exp),
          f"实测 {slope:.6e}，解析 {slope_exp:.6e}")

    # ---- 输出
    lines = ["无应力状态法（3D）正演能力验证",
             "=" * 72,
             f"内核：{EXE}",
             f"判据：{len(CHECKS)} 条",
             ""]
    for c in CHECKS:
        lines.append(f"  [{'PASS' if c['ok'] else 'FAIL'}] {c['name']}")
        lines.append(f"         {c['detail']}")
    bad = [c for c in CHECKS if not c["ok"]]
    lines += ["", f"合计：{len(CHECKS) - len(bad)}/{len(CHECKS)} 通过，失败 {len(bad)} 条"]
    lines += [
        "",
        "-" * 72,
        "能力边界（如实登记，不是缺陷）",
        "1. TENSION= 通道的 L0 精度受内核硬编码 co.tolTension = 1e-4 限制",
        "   （fem_3d_nl.hpp:3017），且该值不能由 .dat 或命令行调整。",
        "   折算到 L0：10 m 索约 1 mm、200 m 索约 20 mm —— 对施工控制偏粗，",
        "   要用于下料还需把它开成 opt-in 参数（默认 1e-4 保持不变）。",
        "2. 本脚本只验证「给定 L0 能正演」与「L0 跨阶段守恒」，",
        "   不涉及倒拆（B2）与以成桥态反算 L0（C，尚未实现）。",
        "3. 索的 L0 在鞍座上分段不守恒（主缆可滑），本脚本是单根锚固索，",
        "   不覆盖滑移重分配；悬索桥走 cable_solver 的总长守恒口径。",
    ]
    text = "\n".join(lines)
    print(text)
    return (0 if not bad else 1), text


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--report", default=str(HERE / "UNSTRESSED3D_report.txt"))
    args = ap.parse_args()
    rc, _text = main()
    Path(args.report).write_text(_text + "\n", encoding="utf-8")
    sys.exit(rc)
