"""对比惯容两种模拟方式的位移时程：FEM(PORT/MASS) × ANSYS(CE/EQMASS)。

固定端口 b=α²m2=800kg，α=2/4/8。四方式端口动力学应完全一致：
    (m1+b)·ü + k1·u = F0·sin(2πf t)
理论上位移时程逐点相同；差异仅来自数值（Newmark vs ANSYS FULL、时间步、
质量阵装配）以及 CE 约束求解。本脚本量化误差并给出结论。

用法：
    python cases/inerter_ce/compare_td.py
"""
from __future__ import annotations

import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
TD = HERE / "timehistory"

M1, K1, B = 1000.0, 100000.0, 800.0
F0, FREQ = 1000.0, 2.0
TEND, DT = 1.5, 0.0025


def read_fem(path: Path) -> list[tuple[float, float]]:
    rows = []
    for ln in path.read_text().splitlines():
        p = ln.split(",")
        if len(p) >= 5 and p[0] == "T":
            rows.append((float(p[2]), float(p[4])))
    return rows


def read_ansys(path: Path) -> list[tuple[float, float]]:
    rows = []
    for ln in path.read_text().splitlines():
        p = ln.split()
        if len(p) >= 2:
            try:
                rows.append((float(p[0]), float(p[1])))
            except ValueError:
                continue
    return rows


def stats(a: list[tuple[float, float]], b: list[tuple[float, float]]):
    """按时刻对齐（FEM 含 t=0，ANSYS 从 t=dt 起），返回误差指标。"""
    da = {round(t, 9): u for t, u in a}
    db = {round(t, 9): u for t, u in b}
    common = sorted(set(da) & set(db))
    n = len(common)
    if n == 0:
        return None
    du = [da[t] - db[t] for t in common]
    umax = max(abs(da[t]) for t in common)
    max_abs = max(abs(x) for x in du)
    rms = math.sqrt(sum(x * x for x in du) / n)
    max_rel = max_abs / umax if umax > 0 else 0.0
    tmax = common[max(range(n), key=lambda i: abs(du[i]))]
    return dict(n=n, max_abs=max_abs, max_rel=max_rel, rms=rms,
                umax=umax, t_at_max=tmax)


def main() -> None:
    import sys
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")

    wn = math.sqrt(K1 / (M1 + B))
    f_closed = wn / (2 * math.pi)
    print(f"闭式端口自振频率 f_n = {f_closed:.9f} Hz")
    print(f"激励 f={FREQ:g} Hz（r={FREQ/f_closed:.4f}）, F0={F0:g} N, "
          f"{TEND:g}s/{DT:g}s\n")

    fem = {}
    for alpha in (2, 4, 8):
        tag = f"a{alpha}"
        fem[("PORT", alpha)] = read_fem(TD / f"td_fem_port_{tag}.csv")
        fem[("MASS", alpha)] = read_fem(TD / f"td_fem_mass_{tag}.csv")

    ansys = {}
    for alpha in (2, 4, 8):
        ansys[("CE", alpha)] = read_ansys(TD / f"td_ce_a{alpha}.csv")
    ansys[("EQMASS", 0)] = read_ansys(TD / "td_eqmass.csv")

    lines = [
        "惯容两种模拟方式位移时程误差对比（固定端口 b=800 kg, alpha=2/4/8）",
        "=" * 96,
        f"闭式端口 f_n = {f_closed:.9f} Hz; 激励 f={FREQ:g} Hz; "
        f"F0={F0:g} N; TEND={TEND:g}s; DT={DT:g}s",
        "",
        f"{'对比对':<42}{'n':>5}{'max|du|[m]':>14}{'max rel':>12}{'RMS[m]':>14}",
        "-" * 96,
    ]

    def add(label: str, a, b):
        st = stats(a, b)
        if st is None:
            lines.append(f"{label:<42}{'--':>5}  MISSING DATA")
            return
        lines.append(f"{label:<42}{st['n']:>5}{st['max_abs']:>14.6e}"
                     f"{st['max_rel']:>12.3e}{st['rms']:>14.6e}")

    # FEM 两种方式：理论上逐点一致（同一质量阵/刚度阵，只是 INERTER vs MASS 装配）
    for alpha in (2, 4, 8):
        add(f"FEM PORT vs FEM MASS  a={alpha}",
            fem[("PORT", alpha)], fem[("MASS", alpha)])

    # 同一 FEM 方式跨 alpha：端口一致 → 时程一致
    for kind in ("PORT", "MASS"):
        for a1, a2 in ((2, 4), (4, 8), (2, 8)):
            add(f"FEM {kind:<5} a={a1} vs a={a2}",
                fem[(kind, a1)], fem[(kind, a2)])

    # ANSYS CE 跨 alpha
    for a1, a2 in ((2, 4), (4, 8), (2, 8)):
        add(f"ANSYS CE a={a1} vs a={a2}",
            ansys[("CE", a1)], ansys[("CE", a2)])

    # ANSYS CE vs 等效质量
    for alpha in (2, 4, 8):
        add(f"ANSYS CE a={alpha} vs ANSYS EQMASS",
            ansys[("CE", alpha)], ansys[("EQMASS", 0)])

    # FEM vs ANSYS 主对拍
    for alpha in (2, 4, 8):
        add(f"FEM PORT a={alpha} vs ANSYS CE a={alpha}",
            fem[("PORT", alpha)], ansys[("CE", alpha)])
        add(f"FEM PORT a={alpha} vs ANSYS EQMASS",
            fem[("PORT", alpha)], ansys[("EQMASS", 0)])

    lines += [
        "-" * 96,
        "判据口径：max rel = max|du| / max|u|；端口等效四方式理论上逐点一致，",
        "          残余误差来自时间积分器/时间步/CE 约束求解的数值差异。",
        "内部差异：CE 方式辅助质量真实行程 u2=alpha*u1、受力 F2=(b/alpha)*a1，",
        "          随 alpha 变；原生 INERTER / 等效质量无内部状态。",
    ]
    report = "\n".join(lines) + "\n"
    (HERE / "compare_td_report.txt").write_text(report, encoding="utf-8")
    print(report)
    print(f"报告 -> {HERE / 'compare_td_report.txt'}")


if __name__ == "__main__":
    main()
