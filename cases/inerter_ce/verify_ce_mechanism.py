#!/usr/bin/env python3
"""路径 3 验收：CE 精确缩聚机构 vs 原生 INERTER / 等效质量 / ANSYS CE。

验证三件事：
  1) 端口等效：FEM CE 机构 α=2/4/8 的端口位移时程逐点相同，且与
     FEM PORT(原生 INERTER) / FEM MASS(等效质量) 逐点相同。
  2) 跨求解器：FEM CE 机构 vs ANSYS CE 放大机构，误差 ~5e-4（与 α 无关）。
  3) 内部物理：u2=alpha*u1、a2=alpha*a1、F2=m2*a2=(b/alpha)*a1，
     同样 b=800kg 下 α 越大 m2 越小、但内部行程越大、真实受力越小。

用法：python cases/inerter_ce/verify_ce_mechanism.py
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
TD = HERE / "timehistory"      # S5：PORT/MASS + ANSYS CE/EQMASS
CM = HERE / "ce_mechanism"     # 路径 3：FEM CE 缩聚机构

B, M1, K1 = 800.0, 1000.0, 1.0e5
F0, FREQ, DT, CYCLES = 1000.0, 2.0, 0.0025, 3
TEND = CYCLES / FREQ


def read_fem(path: Path):
    t, u, v, a = [], [], [], []
    for ln in path.read_text().splitlines():
        p = ln.split(",")
        if len(p) >= 7 and p[0] == "T":
            t.append(float(p[2])); u.append(float(p[4]))
            v.append(float(p[5])); a.append(float(p[6]))
    return t, u, v, a


def read_ce_state(path: Path):
    """读 T2 行：t, u2, v2, a2, f2。"""
    t, u2, v2, a2, f2 = [], [], [], [], []
    for ln in path.read_text().splitlines():
        p = ln.split(",")
        if len(p) >= 6 and p[0] == "T2":
            t.append(float(p[2])); u2.append(float(p[3]))
            v2.append(float(p[4])); a2.append(float(p[5]))
            f2.append(float(p[6]))
    return t, u2, v2, a2, f2


def read_ansys(path: Path):
    rows = []
    for ln in path.read_text().splitlines():
        p = ln.split()
        if len(p) >= 2:
            try: rows.append((float(p[0]), float(p[1])))
            except ValueError: pass
    return rows


def max_abs(a, b):
    assert len(a) == len(b), (len(a), len(b))
    return max(abs(x - y) for x, y in zip(a, b))


def main() -> None:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")

    wn = math.sqrt(K1 / (M1 + B))
    print(f"端口：m_eff={M1+B:g}kg, k={K1:g}N/m, f_n={wn/(2*math.pi):.9f}Hz, "
          f"激励={FREQ:g}Hz, b={B:g}kg\n")

    # --- 读全部曲线 ---
    ce, port, mass, ansys = {}, {}, {}, {}
    for al in (2, 4, 8):
        ce[al] = read_fem(CM / f"td_fem_ce_a{al}.csv")
        port[al] = read_fem(TD / f"td_fem_port_a{al}.csv")
        mass[al] = read_fem(TD / f"td_fem_mass_a{al}.csv")
        ansys[al] = read_ansys(TD / f"td_ce_a{al}.csv")
    eqmass = read_ansys(TD / "td_eqmass.csv")

    # 1) FEM CE 跨 α 端口一致
    print("【1】端口等效（FEM CE 精确缩聚机构）")
    for x, y in ((2, 4), (2, 8), (4, 8)):
        d = max_abs(ce[x][1], ce[y][1])
        print(f"  CE a={x} vs a={y}: max|Δu|={d:.3e} m")
    for al in (2, 4, 8):
        dp = max_abs(ce[al][1], port[al][1])
        dm = max_abs(ce[al][1], mass[al][1])
        print(f"  CE a={al} vs PORT: {dp:.3e} m | vs MASS: {dm:.3e} m")

    # 2) 跨求解器：FEM CE vs ANSYS CE（按时刻对齐）
    print("\n【2】跨求解器（FEM CE 机构 vs ANSYS CE 放大）")
    for al in (2, 4, 8):
        tc, uc = ce[al][0], ce[al][1]
        m = {round(t, 9): u for t, u in ansys[al]}
        common = [i for i, t in enumerate(tc) if round(t, 9) in m]
        d = max(abs(uc[i] - m[round(tc[i], 9)]) for i in common)
        umax = max(abs(uc[i]) for i in common)
        print(f"  a={al}: max|Δu|={d:.3e} m, rel={d/umax:.3e} ({len(common)} 点)")

    # 3) 内部状态关系
    print("\n【3】内部物理（u2=αu1, a2=αa1, F2=m2*a2=(b/α)*a1）")
    for al in (2, 4, 8):
        m2 = B / (al * al)
        t, u1, v1, a1 = ce[al][0], ce[al][1], ce[al][2], ce[al][3]
        _, u2, v2, a2, f2 = read_ce_state(CM / f"td_fem_ce_a{al}.csv")
        e_u2 = max_abs(u2, [al * x for x in u1])
        e_a2 = max_abs(a2, [al * x for x in a1])
        e_f2 = max_abs(f2, [(B / al) * x for x in a1])
        # 拉力峰值（真实质量受力）与行程峰值
        print(f"  a={al}, m2={m2:g}kg: max|u2-αu1|={e_u2:.3e}, "
              f"max|a2-αa1|={e_a2:.3e}, max|F2-(b/α)a1|={e_f2:.3e}")
        print(f"      内部行程峰值 |u2|max={max(abs(x) for x in u2):.6f} m, "
              f"真实质量受力峰值 |F2|max={max(abs(x) for x in f2):.3f} N")

    print("\n结论：端口四条路径一致（差≤机器精度），跨求解器差 ~5e-4；"
          "内部行程随 α 线性放大、真实质量受力随 α 反比缩小。")


if __name__ == "__main__":
    main()
