#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""非线性稳定全过程（BridgeStudio opt-in `stability`）第三方对拍守卫。

依据 ``out/ansys_stability_result.json``（由 ``ansys_compare_stability.py`` 真跑产出）。
产物不存在时**整段 SKIP 并明说**，不静默算通过。

锁定的命题（每条都对应一个可能被写错的地方）：
1. 模型与入口口径：BridgeStudio 默认双塔三跨斜拉桥（91 节点 / 136 单元 /
   48 索 / 113 条竖向 *CLOAD，ΣFz=−7.57305e7 N）；走的是面板 opt-in 入口
   `optin_spec.stability(basis=REFERENCE)` → `solver_3d.solve`；
2. 研究构型如实登记：索自重 `W` 原值 462.051 N/m 被置 0（两侧同构：直索/
   只受拉/零初应变/零自重），边界串写明原因（FEM 浅垂度悬链线 vs LINK180）；
3. FEM 路径：`status=ok`、全程 `converged`、λ 严格递增、u 单调递增、
   从 (0,0) 走到 u≈1.0 m / λ≈2.64（≥2.5），残差相对参考荷载 <1e-7；
4. ANSYS 路径：`NUMBER OF ERROR MESSAGES = 0`、90 个子步、TIME 从 0 单调到
   3.0、UZ 从 0 单调到 −1.14 m；
5. **独立复算**：守卫不直接信 JSON 里的汇总，自己从原始点列重新插值算
   λ 偏差，并要求与 JSON 汇总一致；逐点 |Δλ| ≤ 1e-2（实测 5.6e-3）、
   平均 ≤ 2.5e-3（实测 1.1e-3）、相对 ≤ 5e-3（实测 2.1e-3）、重叠点 ≥40；
6. 反例守卫：不是「近线性小变形」冒充——终点 λ≥2.5、u≥0.99，且 λ=1 时
   u≈0.38 m（从两侧原始曲线各自插值互相对上，偏差 ≤5e-3 m）；
7. 四条边界串在位（W=0 同构、λ=TIME、控制量 UZ、仅 REFERENCE 路径）。
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
RESULT = HERE.parent / "out" / "ansys_stability_result.json"

checks: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    checks.append((name, bool(ok), str(detail)))


def interp(x: float, pts: list[tuple[float, float]]) -> float | None:
    if not pts or x < pts[0][0] or x > pts[-1][0]:
        return None
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        if x0 <= x <= x1:
            if x1 == x0:
                return y0
            return y0 + (y1 - y0) * (x - x0) / (x1 - x0)
    return pts[-1][1]


def main() -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    if not RESULT.exists():
        print("SKIP 稳定全过程对拍：缺少 out/ansys_stability_result.json")
        print("     先跑：python ansys_compare_stability.py（需要 ANSYS 18.0）")
        return 0
    o = json.loads(RESULT.read_text(encoding="utf-8"))
    if not o.get("ansys_available"):
        print("SKIP 稳定全过程对拍：产物是 --offline 结果（无 ANSYS 数据）")
        print("     先跑：python ansys_compare_stability.py（需要 ANSYS 18.0）")
        return 0

    fem = o.get("fem") or {}
    info = fem.get("info") or {}
    fpts = list(fem.get("points") or [])
    ans = list(o.get("ansys") or [])

    # ---- 1. 模型与入口口径 ----
    check("模型：91 节点 / 136 单元 / 48 索 / 113 条 *CLOAD",
          (info.get("n_nodes"), info.get("n_elements"), info.get("n_cables"),
           info.get("n_loads")) == (91, 136, 48, 113),
          f"{info.get('n_nodes')}/{info.get('n_elements')}/"
          f"{info.get('n_cables')}/{info.get('n_loads')}")
    check("参考荷载 ΣFz = −7.57305e7 N（模型自身 *CLOAD）",
          abs(float(info.get("sum_fz_N") or 0.0) + 7.57305e7) < 1.0,
          f"{info.get('sum_fz_N')}")
    check("入口：optin_spec.stability(REFERENCE) → solver_3d.solve",
          "optin_spec.stability(basis=REFERENCE)" in str(o.get("route"))
          and "cable_solver" in str(o.get("route")), str(o.get("route"))[:60])
    check("ANSYS 侧：BEAM4 + LINK180 + NLGEOM + ARCLEN",
          all(k in str(o.get("ansys_route"))
              for k in ("BEAM4", "LINK180", "NLGEOM", "ARCLEN")),
          str(o.get("ansys_route"))[:60])

    # ---- 2. 研究构型如实登记 ----
    w = info.get("orig_cable_W_N_per_m") or {}
    check("研究构型：索自重原值 > 0 且已置 0（两侧同构直索）",
          any(float(v) > 1.0 for v in w.values())
          and "W 置 0" in " ".join(o.get("boundaries") or []),
          str(w))

    # ---- 3. FEM 路径 ----
    check("FEM：status=ok 且 converged",
          fem.get("status") == "ok" and bool(fem.get("converged")),
          f"status={fem.get('status')} err={fem.get('error')!r}")
    check("FEM：平衡点足够多（≥30）", len(fpts) >= 30, str(len(fpts)))
    if not fpts:
        print("FAIL 没有 FEM 平衡点")
        return 1
    lam = [float(p["lambda"]) for p in fpts]
    uu = [float(p["u"]) for p in fpts]
    check("FEM：起点 (λ, u) = (0, 0)",
          abs(lam[0]) < 1e-12 and abs(uu[0]) < 1e-12,
          f"({lam[0]:.3g}, {uu[0]:.3g})")
    check("FEM：λ 严格递增（0 → ≥2.5）",
          all(b > a for a, b in zip(lam, lam[1:])) and lam[-1] >= 2.5,
          f"0 → {lam[-1]:.4f}")
    check("FEM：u 严格递增且终点 ≥0.99 m",
          all(b > a for a, b in zip(uu, uu[1:])) and uu[-1] >= 0.99,
          f"0 → {uu[-1]:.4f} m")
    check("FEM：全程 converged",
          all(bool(p.get("converged")) for p in fpts), "")
    fref = abs(float(info.get("sum_fz_N") or 0.0)) or 1.0
    max_res = max((float(p.get("res") or 0.0) for p in fpts), default=9.9)
    check("FEM：残差相对参考荷载 < 1e-7（实测 ~2.6e-9）",
          max_res / fref < 1e-7, f"max_res={max_res:.3g} / {fref:.3g}")

    # ---- 4. ANSYS 路径 ----
    check("ANSYS：NUMBER OF ERROR MESSAGES = 0",
          bool(o.get("ansys_zero_errors")), "")
    check("ANSYS：子步 ≥60", len(ans) >= 60, str(len(ans)))
    if not ans:
        print("FAIL 没有 ANSYS 曲线")
        return 1
    at = [float(r["time"]) for r in ans]
    au = [float(r["u"]) for r in ans]
    check("ANSYS：TIME 单调递增 0 → 3.0",
          all(b > a for a, b in zip(at, at[1:]))
          and 0.0 < at[0] < 0.01 and abs(at[-1] - 3.0) < 1e-6,
          f"{at[0]:.4g} → {at[-1]:.4g}")
    check("ANSYS：u=−UZ 单调递增且终点 ≥1.0 m",
          all(b > a for a, b in zip(au, au[1:])) and au[-1] >= 1.0,
          f"0 → {au[-1]:.4f} m")

    # ---- 5. 独立复算比较（不直接信 JSON 汇总）----
    f_pts = sorted((float(p["u"]), float(p["lambda"])) for p in fpts)
    a_pts = sorted((float(r["u"]), float(r["time"])) for r in ans)
    lo = max(f_pts[0][0], a_pts[0][0])
    hi = min(f_pts[-1][0], a_pts[-1][0])
    rows = []
    for u, l in f_pts:
        if u < lo or u > hi or u <= 1.0e-4:
            continue
        ai = interp(u, a_pts)
        if ai is None:
            continue
        rows.append((u, l, ai, abs(l - ai)))
    check("重叠段点数 ≥40 且覆盖到 u ≥0.99 m",
          len(rows) >= 40 and hi >= 0.99, f"n={len(rows)} hi={hi:.4f}")
    if rows:
        worst = max(r[3] for r in rows)
        mean = sum(r[3] for r in rows) / len(rows)
        wrel = max(r[3] / max(abs(r[2]), 1e-12) for r in rows)
        check("FEM vs ANSYS 逐点 |Δλ| ≤ 1e-2（实测 5.6e-3）",
              worst <= 1.0e-2, f"worst={worst:.3e}")
        check("平均 |Δλ| ≤ 2.5e-3（实测 1.1e-3）", mean <= 2.5e-3,
              f"mean={mean:.3e}")
        check("相对偏差 ≤ 5e-3（实测 2.1e-3）", wrel <= 5.0e-3,
              f"worst_rel={wrel:.3e}")
        # 与 JSON 汇总一致（防汇总造假）
        c = o.get("comparison") or {}
        same_n = int(c.get("n") or -1) == len(rows)
        same_w = abs(float(c.get("worst_abs_dlambda") or -1) - worst) < 1e-9
        same_m = abs(float(c.get("mean_abs_dlambda") or -1)
                     - mean) < 1e-9
        check("JSON 汇总与原始点列复算一致",
              same_n and same_w and same_m,
              f"n={c.get('n')} vs {len(rows)}")
        # 容差字段与实际阈值一致
        tol = o.get("tolerances") or {}
        check("容差字段与守卫阈值一致",
              float(tol.get("tol_step") or 0) == 1.0e-2
              and float(tol.get("tol_mean") or 0) == 2.5e-3
              and float(tol.get("tol_rel") or 0) == 5.0e-3,
              str(tol))

    # ---- 6. 反例守卫：不是小变形线性冒充 ----
    check("反例：不是小变形——终点 λ≥2.5 且 u≥0.99 m",
          lam[-1] >= 2.5 and uu[-1] >= 0.99, f"λ={lam[-1]:.3f} u={uu[-1]:.3f}")
    # 两侧在 λ=1 时各自插值出的 u 必须对得上（互换量纲也能说明同一条曲线）
    def u_of_lam(pts: list[tuple[float, float]], l: float) -> float | None:
        return interp(l, [(y, x) for x, y in pts])

    uf = u_of_lam(f_pts, 1.0)
    ua = u_of_lam(a_pts, 1.0)
    check("λ=1 处两侧控制位移 u 一致（|Δu| ≤ 5e-3 m）",
          uf is not None and ua is not None and abs(uf - ua) <= 5e-3,
          f"FEM={uf:.5f} ANSYS={ua:.5f}" if uf and ua else "无插值")
    check("λ=1 发生在 u∈[0.30, 0.45] m（覆盖明显几何变形段）",
          uf is not None and 0.30 <= uf <= 0.45,
          f"u(λ=1)={uf:.4f}" if uf is not None else "")

    # ---- 7. 边界串 ----
    b = " ".join(o.get("boundaries") or [])
    check("边界：索 W=0 同构与浅垂度不可比写明",
          "W 置 0" in b and "浅垂度" in b and "LINK180" in b, "")
    check("边界：λ=TIME 口径写明", "λ=TIME" in b and "LAMMAX" in b, "")
    check("边界：控制量 UZ 与 REFERENCE 范围写明",
          "UZ" in b and "REFERENCE" in b and "COMPLETION" in b, "")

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
