#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Q1 梯形腹板 + Q2 剪力滞有效宽度 独立守卫（纯离线）。

Q1 锁住：
- inset=0 与 P1 ``box_section_properties`` 多组截面逐位一致（A/IY/IZ/J/…）；
- 仿射梯形的 A/IY/IZ 与**独立水平条带积分**（与多边形格林定理完全不同的
  算法路径）逐值对拍——单室对称 + 多室；
- 上宽下窄 Δ>0 使 A/IY/IZ/J 下降、下宽上窄 Δ<0 上升（单调性）；
- 单室对称梯形 Bredt J 与独立闭式（4A_m²/∮ds/t）对拍；
- 负例：2Δ≥B / 内腔净高非正 / 净宽非正 / 腹板厚非正，全部拒绝；
- 契约：不写 .dat、不 import model_spec_3d、不引 numpy、App 副本同步。

Q2 锁住：
- ρ_f / ρ_s 多项式与硬编码手算值逐位一致（0 / 0.1 / 0.2 / 0.25）；
- ρ 在适用范围 [0,0.25] 单调递减；ρ_f(0)=1.08、ρ_s(0)=1.27；
- 表 4.3.4 五种体系理论跨径 li（简支 l / 悬臂 1.5l / 边跨 0.8l /
  中跨跨中 0.6l / 中间支点 0.2(l1+l2)）；
- effective_width 三 govern（formula / height / cap）+ bi/li>0.25 拒绝；
- box_flange_bi 各带之和 == 外宽 B、对称双室锚点 (3.15, 6.0, 3.15)；
- flange_effective_widths 汇总 + 沿跨过渡段单调 + 降级标注；
- 契约：纯标准库、设计辅助量不接回求解、App 副本同步。

用法::

    C:/Users/user/anaconda3/python.exe verify_box_section_advanced.py
"""
from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
if str(_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_ROOT))
del _sys, _Path, _ROOT
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

sys.path.insert(0, str(ROOT))
from box_section_3d import box_section_properties as p1_props  # noqa: E402
from box_section_skew import (  # noqa: E402
    TrapezoidBoxSection3D, affine_scale, trapezoid_box_section_properties as skew_props,
)
from shear_lag_jtg import (  # noqa: E402
    SYSTEMS, ZONE_MID, ZONE_SUPPORT, box_flange_bi, effective_width,
    effective_width_along_span, flange_effective_widths, rho_mid, rho_support,
    theoretical_span,
)

RESULTS: list[tuple[bool, str, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    RESULTS.append((bool(ok), name, detail))
    print("  {} {:<56s} {}".format("PASS" if ok else "FAIL", name, detail))


def close(a: float, b: float, *, rtol: float = 1e-9, atol: float = 1e-12) -> bool:
    return abs(a - b) <= atol + rtol * abs(b)


def simpson(f, a0: float, a1: float, n: int = 4096) -> float:
    if n % 2:
        n += 1
    step = (a1 - a0) / n
    s = f(a0) + f(a1)
    for i in range(1, n):
        s += (4.0 if i % 2 else 2.0) * f(a0 + i * step)
    return s * step / 3.0


def band_integral(*, h: float, tf: float, w: float, B: float, inset: float):
    """独立水平条带积分（单室对称）：返回 (A, IY, IZ)。

    在高度 z 处外宽 = B·s(z)，内腔宽（tf≤z≤h−tf）= w·s(z)。
    A=∫L dz；IY=∫(z−cz)²L dz；IZ=∫(2/3)[(B s/2)³−(w s/2)³] dz。
    与被测的多边形格林定理是不同算法路径。
    """
    def s(z):
        return affine_scale(z, h=h, B=B, inset=inset)

    # 分段积分：L(z) 在 z=tf / h−tf 有跃变，跨跃变点用 Simpson 会有 O(1e-3)
    # 误差；按 [0,tf]/[tf,h−tf]/[h−tf,h] 三段分别积分即可精确。
    def L_out(z):
        return B * s(z)

    def L_mid(z):
        return (B - w) * s(z)

    A = (simpson(L_out, 0.0, tf) + simpson(L_mid, tf, h - tf)
         + simpson(L_out, h - tf, h))
    M1 = (simpson(lambda z: z * L_out(z), 0.0, tf)
          + simpson(lambda z: z * L_mid(z), tf, h - tf)
          + simpson(lambda z: z * L_out(z), h - tf, h))
    cz = M1 / A
    IY = (simpson(lambda z: (z - cz) ** 2 * L_out(z), 0.0, tf)
          + simpson(lambda z: (z - cz) ** 2 * L_mid(z), tf, h - tf)
          + simpson(lambda z: (z - cz) ** 2 * L_out(z), h - tf, h))

    def iz_out(z):
        return 2.0 / 3.0 * (B * s(z) / 2.0) ** 3

    def iz_mid(z):
        return 2.0 / 3.0 * ((B * s(z) / 2.0) ** 3 - (w * s(z) / 2.0) ** 3)

    IZ = (simpson(iz_out, 0.0, tf) + simpson(iz_mid, tf, h - tf)
          + simpson(iz_out, h - tf, h))
    return A, IY, IZ


def run() -> int:
    # ============================================================ Q1
    print("\n[1] Q1 inset=0 与 P1 逐位一致（多组截面）")
    cases = [
        dict(h=3.25, tf=.25, tw=.30, cell_widths=(5.725, 5.725), tw_mid=.25),
        dict(h=3.25, tf=.25, tw=.30, cell_widths=(5.725, 3.725), tw_mid=.25),
        dict(h=3.25, tf=.25, tw=.30, cell_widths=(5.725, 5.75, 5.725), tw_mid=.25),
        dict(h=2.80, tf=.22, tw=.28, cell_widths=(11.44,)),
    ]
    for i, kw in enumerate(cases):
        a = p1_props(**kw)
        b = skew_props(**kw)
        for k in ("A", "IY", "IZ", "J", "G", "WT", "WY", "AW"):
            check("case%d inset=0 %s == P1" % (i, k), close(a[k], b[k]),
                  "rel=%.2e" % (abs(a[k] - b[k]) / abs(a[k])))

    print("\n[2] Q1 仿射梯形 A/IY/IZ vs 独立条带积分（单室对称）")
    B = 12.0
    h, tf, tw = 3.0, 0.25, 0.30
    w = B - 2.0 * tw
    for inset in (0.0, 0.5, 1.0, -0.5, -1.0, 2.0):
        p = skew_props(h=h, tf=tf, tw=tw, cell_widths=(w,), inset=inset)
        A, IY, IZ = band_integral(h=h, tf=tf, w=w, B=B, inset=inset)
        for k, ref in (("A", A), ("IY", IY), ("IZ", IZ)):
            check("inset=%+.1f %s vs 条带积分" % (inset, k),
                  close(p[k], ref, rtol=2e-7),
                  "skew=%.8g band=%.8g rel=%.2e" % (p[k], ref, abs(p[k] - ref) / abs(ref)))

    print("\n[3] Q1 单调性：上宽下窄 Δ>0 降、下宽上窄 Δ<0 升")
    base = skew_props(h=3.25, tf=.25, tw=.30,
                      cell_widths=(5.725, 5.725), tw_mid=.25)
    up = skew_props(h=3.25, tf=.25, tw=.30,
                    cell_widths=(5.725, 5.725), tw_mid=.25, inset=1.0)
    down = skew_props(h=3.25, tf=.25, tw=.30,
                      cell_widths=(5.725, 5.725), tw_mid=.25, inset=-1.0)
    for k in ("A", "IY", "IZ", "J"):
        check("%s: Δ>0 < 竖直 < Δ<0" % k,
              up[k] < base[k] < down[k],
              "%.4f < %.4f < %.4f" % (up[k], base[k], down[k]))
    check("底宽 B_BOT: Δ>0 < B < Δ<0",
          up["B_BOT"] < base["B"] < down["B_BOT"],
          "%.2f < %.2f < %.2f" % (up["B_BOT"], base["B"], down["B_BOT"]))
    check("S(z) 顶=1 底=1−2Δ/B",
          close(affine_scale(3.25, h=3.25, B=12.3, inset=1.0), 1.0)
          and close(affine_scale(0.0, h=3.25, B=12.3, inset=1.0), 1.0 - 2.0 / 12.3))

    print("\n[4] Q1 单室 Bredt J 独立闭式对拍")
    # 单室：It = 4·A_m² / (∮ds/t)。独立按定义重算，不读被测模块的
    # B_FLEX / A_MID：A_m = w_mid·(s_bm+s_tm)/2·h_mid；
    # ∮ds/t = 顶壁 s_tm·w_mid/tf + 底壁 s_bm·w_mid/tf + 两斜腹板 ∫ds'/t'。
    h1, tf1, tw1, B1 = 3.25, 0.25, 0.30, 12.0
    w1 = B1 - 2.0 * tw1
    for inset in (0.0, 0.8, -0.8):
        p = skew_props(h=h1, tf=tf1, tw=tw1, cell_widths=(w1,), inset=inset)
        z_top, z_bot = h1 - tf1 / 2.0, tf1 / 2.0
        h_mid = z_top - z_bot
        s_tm = affine_scale(z_top, h=h1, B=B1, inset=inset)
        s_bm = affine_scale(z_bot, h=h1, B=B1, inset=inset)
        w_mid = B1 - tw1  # 两外腹板中心距
        am = w_mid * (s_bm + s_tm) / 2.0 * h_mid
        k = 2.0 * inset / B1 / h1
        # 两腹板中心 x = ±(B−tw)/2，斜壁 ∫√(1+(x s')²)/(tw s(z)) dz
        wall = 0.0
        for xw in (w_mid / 2.0, -w_mid / 2.0):
            wall += simpson(
                lambda z: (1.0 + (xw * k) ** 2) ** 0.5
                / (tw1 * affine_scale(z, h=h1, B=B1, inset=inset)),
                z_bot, z_top, n=2048)
        closure = s_tm * w_mid / tf1 + s_bm * w_mid / tf1 + wall
        j_ind = 4.0 * am * am / closure
        check("inset=%+.1f It == 4A_m²/∮ds/t" % inset,
              close(p["J"], j_ind, rtol=2e-9),
              "It=%.8g indep=%.8g" % (p["J"], j_ind))

    print("\n[5] Q1 负例与契约")
    negatives = [
        ("2Δ≥B 底宽非正", dict(h=3.0, tf=.25, tw=.30, cell_widths=(11.4,), inset=6.0)),
        ("内腔净高非正", dict(h=0.4, tf=.25, tw=.02, cell_widths=(5.0,))),
        ("净宽非正", dict(h=2.0, tf=.02, tw=.02, cell_widths=(0.0,))),
        ("腹板厚非正", dict(h=2.0, tf=.02, tw=0.0, cell_widths=(5.0,))),
        ("中腹板厚非正", dict(h=2.0, tf=.02, tw=.02, cell_widths=(5.0, 5.0), tw_mid=0.0)),
    ]
    for name, kw in negatives:
        try:
            skew_props(**kw)
            check(name + " 拒绝", False, "未抛异常")
        except ValueError:
            check(name + " 拒绝", True)
    try:
        TrapezoidBoxSection3D(h=3.0, tf=.25, tw=.30, B=12.0, inset=6.1)
        check("pydantic 2Δ≥B 拒绝", False, "未抛异常")
    except ValueError:
        check("pydantic 2Δ≥B 拒绝", True)
    q1src = (ROOT / "box_section_skew.py").read_text(encoding="utf-8")
    check("Q1 不写 .dat", '"*R"' not in q1src and "to_dat" not in q1src)
    check("Q1 不 import model_spec_3d",
          "import model_spec_3d" not in q1src and "from model_spec_3d" not in q1src)
    check("Q1 不引 numpy", "import numpy" not in q1src and "from numpy" not in q1src)
    check("Q1 复用 P1 solve_linear", "from box_section_3d import" in q1src)

    # ============================================================ Q2
    print("\n[6] Q2 ρ_f / ρ_s 手算锚点（硬编码，不调用被测函数）")
    hand_f = {0.0: 1.08, 0.1: 0.909856, 0.2: 0.720096, 0.25: 0.63015625}
    hand_s = {0.0: 1.27, 0.1: 0.712876, 0.2: 0.449696, 0.25: 0.379609375}
    for r, v in hand_f.items():
        check("ρ_f(%.2f) == %.9f" % (r, v), close(rho_mid(r), v),
              "got=%.9f" % rho_mid(r))
    for r, v in hand_s.items():
        check("ρ_s(%.2f) == %.9f" % (r, v), close(rho_support(r), v),
              "got=%.9f" % rho_support(r))
    check("ρ_f(0)=1.08>1", close(rho_mid(0.0), 1.08) and rho_mid(0.0) > 1.0)
    check("ρ_s(0)=1.27>1", close(rho_support(0.0), 1.27) and rho_support(0.0) > 1.0)
    rs = [i / 40.0 for i in range(0, 11)]  # 0..0.25
    check("ρ_f 在 [0,0.25] 单调递减",
          all(rho_mid(rs[i]) > rho_mid(rs[i + 1]) for i in range(len(rs) - 1)))
    check("ρ_s 在 [0,0.25] 单调递减",
          all(rho_support(rs[i]) > rho_support(rs[i + 1]) for i in range(len(rs) - 1)))

    print("\n[7] Q2 表 4.3.4 理论跨径 li")
    checks = [
        ("simple", 40.0, None, None, 40.0),
        ("cantilever", 40.0, None, None, 60.0),
        ("continuous_end", 40.0, None, None, 32.0),
        ("continuous_mid", 40.0, None, None, 24.0),
        ("continuous_support", 40.0, 30.0, 50.0, 16.0),
    ]
    for system, l, ll, lr, exp in checks:
        got = theoretical_span(l, system=system, l_left=ll, l_right=lr)
        check("li %s == %.1f" % (system, exp), close(got, exp), "got=%.1f" % got)
    check("五种体系齐全", len(SYSTEMS) == 5)
    for bad in ("simple_bad", "", "continuous"):
        try:
            theoretical_span(40.0, system=bad)
            check("未知体系 %r 拒绝" % bad, False, "未抛异常")
        except ValueError:
            check("未知体系 %r 拒绝" % bad, True)
    try:
        theoretical_span(40.0, system="continuous_support")
        check("中间支点缺相邻跨拒绝", False, "未抛异常")
    except ValueError:
        check("中间支点缺相邻跨拒绝", True)

    print("\n[8] Q2 effective_width 三 govern + 范围拒绝")
    m = effective_width(6.0, 32.0, zone=ZONE_MID)
    check("formula govern", m["govern"] == "formula" and close(m["rho"], 0.7434613037109375))
    s = effective_width(6.0, 32.0, zone=ZONE_SUPPORT)
    check("support ρ < mid ρ", s["rho"] < m["rho"], "%.4f < %.4f" % (s["rho"], m["rho"]))
    hh = effective_width(6.0, 32.0, h=25.0)
    check("height govern (h≥bi/0.3)", hh["govern"] == "height" and close(hh["b_mi"], 6.0))
    cp = effective_width(1.0, 32.0, zone=ZONE_MID)
    check("cap govern (ρ>1 截到 bi)", cp["govern"] == "cap" and close(cp["b_mi"], 1.0))
    try:
        effective_width(9.0, 32.0)  # r=0.281>0.25
        check("bi/li>0.25 拒绝", False, "未抛异常")
    except ValueError:
        check("bi/li>0.25 拒绝", True)
    for badkw in (dict(bi=0.0, li=32.0), dict(bi=6.0, li=0.0)):
        try:
            effective_width(**badkw)
            check("非正 bi/li 拒绝", False, "未抛异常")
        except ValueError:
            check("非正 bi/li 拒绝", True)
    for bad_zone in ("bad", "跨中"):
        try:
            effective_width(6.0, 32.0, zone=bad_zone)
            check("非法 zone 拒绝", False, "未抛异常")
        except ValueError:
            check("非法 zone 拒绝", True)

    print("\n[9] Q2 翼缘带划分与汇总")
    bi = box_flange_bi((5.725, 5.725), 0.30, 0.25)
    B_derived = 5.725 * 2 + 0.30 + 0.25 + 0.30
    check("各带 bi 之和 == 外宽 B",
          close(sum(bi), B_derived), "sum=%.4f B=%.4f" % (sum(bi), B_derived))
    check("对称双室锚点 (3.15, 6.0, 3.15)",
          all(close(a, b) for a, b in zip(bi, (3.15, 6.0, 3.15))),
          str(tuple(round(x, 3) for x in bi)))
    fw = flange_effective_widths(bi, 32.0, zone=ZONE_MID, h=3.25, B=B_derived)
    check("汇总 b_eff_total < B", fw["b_eff_total"] < B_derived,
          "b_eff=%.4f B=%.4f" % (fw["b_eff_total"], B_derived))
    check("汇总 ratio<1", 0 < fw["ratio"] < 1, "ratio=%.4f" % fw["ratio"])
    check("汇总行数 == 腹板数", len(fw["rows"]) == 3)
    for badw in ((0.0, 5.0), ()):
        try:
            box_flange_bi(badw, 0.30)
            check("非法净宽拒绝", False, "未抛异常")
        except ValueError:
            check("非法净宽拒绝", True)

    print("\n[10] Q2 沿跨过渡段（注 3/4 直线插入）")
    t0 = effective_width_along_span(3.0, l=40.0, system="simple", x=0.0)
    tc = effective_width_along_span(3.0, l=40.0, system="simple", x=4.0)
    t1 = effective_width_along_span(3.0, l=40.0, system="simple", x=8.0)
    check("c = 0.1 l", close(t0["c"], 4.0))
    check("x=0 取支点值", close(t0["b_mi"], t0["b_mi_support"]))
    check("x=c 取跨中值", close(t1["b_mi"], t1["b_mi_mid"]))
    check("支点值 < 跨中值", t0["b_mi"] < t1["b_mi"])
    check("过渡段单调不减", t0["b_mi"] <= tc["b_mi"] <= t1["b_mi"])
    deg = effective_width_along_span(3.0, l=40.0, system="continuous_mid", x=0.0)
    check("中跨缺相邻跨 → degraded 标注", deg["support_span_degraded"] is True)
    full = effective_width_along_span(
        3.0, l=40.0, system="continuous_mid", x=0.0, l_left=30.0, l_right=50.0)
    check("给相邻跨 → 非 degraded 且 li_sup=16",
          full["support_span_degraded"] is False and close(full["li_support"], 16.0))
    check("两端 b_mi 都是设计辅助量（不 > bi）",
          t1["b_mi"] <= 3.0 and full["b_mi_support"] <= 3.0)

    print("\n[11] Q2 契约 / App 副本")
    q2src = (ROOT / "shear_lag_jtg.py").read_text(encoding="utf-8")
    check("Q2 纯标准库", "import numpy" not in q2src and "from numpy" not in q2src)
    check("Q2 不写 .dat", '"*R"' not in q2src and "to_dat" not in q2src)
    check("Q2 不 import model_spec_3d",
          "import model_spec_3d" not in q2src and "from model_spec_3d" not in q2src)
    check("Q2 声明 JTG 3362-2018 §4.3.4", "4.3.4" in q2src and "3362" in q2src)
    for mod in ("box_section_skew.py", "shear_lag_jtg.py"):
        app = ROOT.parent / "BridgeStudio-App" / "app" / mod
        if app.parent.is_dir():
            check("App 副本同步 %s" % mod,
                  app.is_file() and app.read_bytes() == (ROOT / mod).read_bytes())
        else:
            print("  SKIP  App 副本同步 %s（独立包目录不存在）" % mod)

    n = len(RESULTS)
    bad = sum(1 for ok, _, _ in RESULTS if not ok)
    print("\n" + "=" * 74)
    print("verify_box_section_advanced: {}/{} {}".format(n - bad, n, "PASS" if bad == 0 else "FAIL"))
    if bad:
        for ok, name, detail in RESULTS:
            if not ok:
                print("  - {}: {}".format(name, detail))
    return 0 if bad == 0 else 1


if __name__ == "__main__":
    sys.exit(run())
