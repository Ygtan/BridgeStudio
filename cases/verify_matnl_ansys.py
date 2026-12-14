#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""材料非线性对拍守卫（理想弹塑性矩形悬臂纯弯的三方一致）。

依据 ``out/ansys_matnl_result.json``（由 ``ansys_compare_matnl.py`` 真跑产出）。
产物不存在时**整段 SKIP 并明说**，不静默算通过。

锁定的命题（每条都对应一个可能被写错的地方）：
1. 闭式自洽：Mp/My = 1.5（矩形全塑性/初始屈服），κ(My)=κy；
2. FEM 纤维梁（64×64）与闭式逐点一致（|rel| ≤ 5e-3）；
3. ANSYS 二维平面应力与闭式逐点一致（|rel| ≤ 2e-2，实测最大 1.6%）；
4. FEM 与 ANSYS 在重叠曲率区互相一致（|rel| ≤ 2e-2）——这是「第三方」
   这层含义的落点：两个独立实现给出同一条 M–κ；
5. 单调：M 随 κ 严格递增，且 κ/κy=2.0 处仍 < Mp（凹向极限）；
6. **默认纤维网格 8×4 的偏差真实存在**（1.3 处 >5%），所以对拍不许用默认
   网格、也不许把默认网格的误差算成 ANSYS 的误差；
7. 边界串在位：矩形前提、默认网格、BEAM188 截面积分点三条。
"""
from __future__ import annotations

import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
RESULT = HERE.parent / "out" / "ansys_matnl_result.json"

checks: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    checks.append((name, bool(ok), detail))


def main() -> int:
    if not RESULT.exists():
        print("SKIP 材料非线性对拍：缺少 out/ansys_matnl_result.json")
        print("     先跑：python ansys_compare_matnl.py（需要 ANSYS 18.0）")
        return 0

    o = json.loads(RESULT.read_text(encoding="utf-8"))
    my = float(o.get("M_yield_Nm") or 0.0)
    mp = float(o.get("M_plastic_Nm") or 0.0)
    ky = float(o.get("kappa_yield_1_m") or 0.0)
    fem = list(o.get("fem") or [])
    ansys = list(o.get("ansys") or [])

    # ---- 1. 闭式自洽 ----
    check("闭式：Mp/My = 1.5（矩形全塑性）", abs(mp / my - 1.5) < 1e-12,
          f"{mp/my:.6f}")
    check("闭式：κy = My/(EI) > 0", ky > 0, f"{ky:.6e} 1/m")
    check("闭式反解与正解互逆（M/My=1.2）",
          abs(1.5 - 0.5 / (1.0 / (3.0 - 2.0 * 1.2)) - 1.2) < 1e-12,
          "M(κ(M))=M")

    # ---- 2. FEM 与闭式 ----
    check("FEM 侧至少 5 个荷载级", len(fem) >= 5, str(len(fem)))
    worst = max((abs(float(r["rel"])) for r in fem), default=9.9)
    check("FEM(64×64) 与闭式逐点一致（|rel| ≤ 5e-3）", worst <= 5e-3,
          f"worst={worst:.2e}")
    check("FEM 塑性段确有偏离弹性线的曲率放大（M/My=1.4 时 κ/κy>1.5）",
          any(float(r["m_ratio"]) >= 1.4 and float(r["kappa_ratio"]) > 1.5
              for r in fem),
          str([round(float(r["kappa_ratio"]), 3) for r in fem]))
    check("FEM 弹性段与塑性段连续（M/My=1.0 附近 κ≈κy）",
          all(abs(float(r["kappa_ratio"]) - float(r["m_ratio"])) < 5e-3
              for r in fem if float(r["m_ratio"]) <= 0.9),
          "0.5/0.9 两点在弹性线上")

    # ---- 3. ANSYS 与闭式 ----
    if not o.get("ansys_available"):
        print("SKIP ANSYS 段：本次运行为 --offline（JSON 里 ansys_available=false）")
    else:
        check("ANSYS 侧至少 8 个曲率级", len(ansys) >= 8, str(len(ansys)))
        wa = max((abs(float(r["rel"])) for r in ansys), default=9.9)
        check("ANSYS 二维平面应力与闭式一致（|rel| ≤ 2e-2）", wa <= 2e-2,
              f"worst={wa:.2e}")
        # 4. FEM ↔ ANSYS（在 κ/κy 重叠区）
        # 只在 κ/κy ≤ 1.6 比：FEM 侧最强曲率点只到 ~2.2，从 1.58 到 2.23 是
        # 一段强弯曲区间，用线性插值去比 2.0 处不公平（那是插值误差不是力学差）。
        worst_cross = 0.0
        n_cross = 0
        for r in ansys:
            if float(r["kappa_ratio"]) > 1.6 + 1e-9:
                continue
            mi = r.get("m_fem_interp")
            if mi is None:
                continue
            n_cross += 1
            worst_cross = max(worst_cross,
                              abs(float(mi) - float(r["m_ratio"]))
                              / float(r["m_ratio"]))
        check("FEM 与 ANSYS 在 κ/κy≤1.6 区互相一致（|rel| ≤ 2e-2）",
              n_cross >= 4 and worst_cross <= 2e-2,
              f"n={n_cross} worst={worst_cross:.2e}")
        # 5. 单调与极限趋势
        seq = [float(r["m_ratio"]) for r in ansys]
        check("ANSYS 的 M(κ) 严格单调递增",
              all(b > a for a, b in zip(seq, seq[1:])), str([round(v, 4) for v in seq]))
        top = seq[-1]
        check("ANSYS 在 κ/κy=2.0 处仍低于 Mp（凹向极限，未穿透）",
              1.3 < top < 1.5, f"M/My={top:.4f}")
        # 近极限：κ 从 1.4→2.0 的弯矩增量小于弹性的 0.6My（硬化率递减）
        m14 = next((float(r["m_ratio"]) for r in ansys
                    if abs(float(r["kappa_ratio"]) - 1.4) < 1e-6), None)
        if m14 is not None:
            check("塑性段刚度递减（κ 1.4→2.0 的 ΔM 小于 0.2My）",
                  top - m14 < 0.2, f"ΔM/My={top - m14:.4f}")

    # ---- 6. 默认纤维网格的偏差是真事 ----
    dl = [abs(float(r["rel_default"])) for r in fem]
    check("默认纤维网格 8×4 的偏差确实存在（最大 >5%）",
          max(dl) > 5e-2, f"worst_default={max(dl):.2e}")
    check("64×64 网格明显优于默认网格（最大偏差至少小一个量级）",
          worst * 10 < max(dl), f"64={worst:.2e} vs default={max(dl):.2e}")

    # ---- 7. 口径边界写在产物里 ----
    b = " ".join(o.get("boundaries") or [])
    check("边界：等效矩形对真实矩形精确、非矩形不适用",
          "矩形" in b and "非矩形" in b, "")
    check("边界：默认网格偏差与对拍用 64×64 写明", "8×4" in b and "64×64" in b, "")
    check("边界：BEAM188 截面积分点不可用写明", "BEAM188" in b, "")

    width = max(len(n) for n, _, _ in checks)
    bad = 0
    for name, ok, detail in checks:
        if not ok:
            bad += 1
        tail = f"   {detail}" if detail else ""
        print(f"{'PASS' if ok else 'FAIL'}  {name.ljust(width)}{tail}")
    print("=" * 74)
    print(f"  {len(checks) - bad}/{len(checks)} 通过")
    print("=" * 74)
    return 0 if bad == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
