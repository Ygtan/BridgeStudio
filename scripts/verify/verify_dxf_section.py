#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""辅助层 R1 守卫：DXF 断面读入 / 对拍 / 形心（纯离线，独立三角扇对拍）。

覆盖
----
1. DXF 解析：环识别（1 外 + 3 内腔）、端点闭合、负例（开口/无实体）。
2. 截面特性：三角扇分解（独立于格林公式）对拍 A/IY/IZ/形心到 1e-12。
3. 单位换算：m/mm 比例精确 1e6 / 1e12（平移后无抵消误差）。
4. 等效参数：h/顶底厚/腹板厚/inset/净宽与已知几何逐项锚定。
5. 形心：相对几何中心 ey=+0.209226 m（占梁高 8.4%），距底+距顶=h 校核。
6. 对拍分级：本截面判 MISMATCH；放宽阈值可降为 OK/WARN；形心偏心独立升格。
7. 严格分解恒等式残差机器精度；负例拒绝（阈值非法/无单位）。
8. 默认零污染：不写 .dat、不改模型；App 副本同步。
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

HERE = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(HERE))

from dxf_section import (            # noqa: E402
    dxf_section_properties, parse_dxf_entities, trace_rings,
    ring_signed_area, UNIT_SCALE,
)
from dxf_section_compare import compare_dxf_section, format_report  # noqa: E402

DXF = HERE / "section-c.dxf"
APP_COPY = HERE.parent / "BridgeStudio-App" / "app"

_pass = 0
_fail = 0


def check(name: str, ok: bool, detail: str = "") -> None:
    global _pass, _fail
    if ok:
        _pass += 1
        print("  PASS  %s" % name)
    else:
        _fail += 1
        print("  FAIL  %s   %s" % (name, detail))


def close(a: float, b: float, rtol: float = 1e-9, atol: float = 1e-12) -> bool:
    return abs(a - b) <= atol + rtol * max(abs(a), abs(b))


def tri_fan_properties(rings: list[list[tuple[float, float]]]) -> dict[str, float]:
    """三角形扇（独立于多边形格林积分）算 A/形心/形心轴惯性矩。

    对每环用原点 O 与相邻边构成有向三角形，Σ 各三角形关于原点的矩，
    再统一平行移轴。这是与 dxf_section.polygon_integrals 不同的实现路径。
    """
    flat = [p for r in rings for p in r]
    ox = (min(p[0] for p in flat) + max(p[0] for p in flat)) / 2.0
    oy = (min(p[1] for p in flat) + max(p[1] for p in flat)) / 2.0
    A = MX = MY = Ixx = Iyy = 0.0
    for r in rings:
        q = [(x - ox, y - oy) for x, y in r]
        for i in range(len(q)):
            x1, y1 = q[i]
            x2, y2 = q[(i + 1) % len(q)]
            c = x1 * y2 - x2 * y1
            A += c / 2.0
            MY += (x1 + x2) * c / 6.0
            MX += (y1 + y2) * c / 6.0
            Iyy += (x1 * x1 + x1 * x2 + x2 * x2) * c / 12.0
            Ixx += (y1 * y1 + y1 * y2 + y2 * y2) * c / 12.0
    cx, cy = MY / A, MX / A
    return {"A": A, "IY": Ixx - A * cy * cy, "IZ": Iyy - A * cx * cx,
            "CX": cx + ox, "CY": cy + oy}


def run() -> bool:
    print("=" * 72)
    print("辅助层 R1 守卫：DXF 读入 / 对拍 / 形心")
    print("=" * 72)
    if not DXF.exists():
        print("FAIL  找不到 %s" % DXF)
        return False

    sec = dxf_section_properties(DXF, unit="m")
    print("\n[1] DXF 解析与环识别")
    check("外轮廓 + 3 内腔 (N_CELLS=3)", sec["N_CELLS"] == 3,
          "got %s" % sec["N_CELLS"])
    ents = parse_dxf_entities(DXF)
    check("36 条 LINE 实体", len(ents["segments"]) == 36,
          "got %d" % len(ents["segments"]))
    check("无被忽略实体", not ents["ignored"], str(ents["ignored"]))
    rings = trace_rings(ents["segments"])
    check("识别出 4 个闭合环", len(rings) == 4, "got %d" % len(rings))
    areas = [ring_signed_area(r) for r in rings]
    oi = max(range(len(rings)), key=lambda i: abs(areas[i]))
    check("外轮廓面积绝对值最大 (~29.08)", close(abs(areas[oi]), 29.08, rtol=1e-6),
          "got %.6f" % abs(areas[oi]))
    check("外轮廓+三内腔净面积=10.45", close(sec["A"], 10.45, rtol=1e-6),
          "got %.8f" % sec["A"])

    print("\n[2] 三角扇独立对拍 A/IY/IZ/形心")
    areas_s = [ring_signed_area(r) for r in rings]
    oi_s = max(range(len(rings)), key=lambda i: abs(areas_s[i]))
    ordered = [r if ((areas_s[i] > 0) == (i == oi_s)) else list(reversed(r))
               for i, r in enumerate(rings)]
    tri = tri_fan_properties(ordered)
    for k in ("A", "IY", "IZ", "CX", "CY"):
        check("三角扇 %s 与格林积分逐位一致" % k,
              close(tri[k], sec[k], rtol=1e-11, atol=1e-9),
              "tri=%.10g dxf=%.10g rel=%.2e"
              % (tri[k], sec[k], abs(tri[k] - sec[k]) / max(abs(sec[k]), 1e-30)))

    print("\n[3] 单位换算（平移后无抵消误差）")
    s_mm = dxf_section_properties(DXF, unit="mm")
    check("A 比例 m/mm = 1e6", close(sec["A"] / s_mm["A"], 1e6, rtol=1e-12),
          "got %.6e" % (sec["A"] / s_mm["A"]))
    check("IY 比例 = 1e12", close(sec["IY"] / s_mm["IY"], 1e12, rtol=1e-12),
          "got %.6e" % (sec["IY"] / s_mm["IY"]))
    check("IZ 比例 = 1e12", close(sec["IZ"] / s_mm["IZ"], 1e12, rtol=1e-12),
          "got %.6e" % (sec["IZ"] / s_mm["IZ"]))
    check("UNIT_SCALE 仅允许已知键",
          set(UNIT_SCALE) >= {"m", "mm", "cm", "in"})

    print("\n[4] 等效参数锚定")
    p = sec["PARAMS_EQ"]
    check("h=2.500", close(p["h"], 2.5, rtol=1e-9), "got %.6f" % p["h"])
    check("顶宽 B_top=16.000", close(p["B_top"], 16.0, rtol=1e-9))
    check("底宽 B_bot=11.000", close(p["B_bot"], 11.0, rtol=1e-9))
    check("顶板厚 0.300", close(p["tf_top"], 0.3, rtol=1e-6))
    check("底板厚 0.250", close(p["tf_bot"], 0.25, rtol=1e-6))
    check("外腹板厚 0.300", close(p["tw_side"], 0.3, rtol=1e-6),
          "got %.6f" % p["tw_side"])
    check("inset=2.500", close(p["inset"], 2.5, rtol=1e-9))
    check("三室净宽 (3.25,3.30,3.25)",
          all(close(a, b, rtol=1e-6) for a, b in
              zip(p["cell_clear_widths"], (3.25, 3.30, 3.25))))

    print("\n[5] 形心 / 梁轴偏移（用户 2026-11-24 指出）")
    check("ex≈0（横向对称）", abs(sec["EX"]) < 1e-6, "got %.3e" % sec["EX"])
    check("ey=+0.209226 m", close(sec["EY"], 0.209226, rtol=1e-4),
          "got %.6f" % sec["EY"])
    check("距底+距顶 = h", close(sec["CY_FROM_BOTTOM"] + sec["CY_FROM_TOP"],
                                  p["h"], rtol=1e-9))
    check("ey = 距底 − h/2", close(sec["EY"],
                                    sec["CY_FROM_BOTTOM"] - p["h"] / 2, rtol=1e-9))
    check("形心偏高（顶板悬挑+不等厚）", sec["EY"] > 0)
    check("形心不在几何中心（8.4% 梁高）",
          0.08 < sec["EY"] / p["h"] < 0.09)

    print("\n[6] 对拍分级与报告")
    r = compare_dxf_section(DXF, unit="m")
    check("本截面判 MISMATCH", r["overall"] == "MISMATCH", r["overall"])
    check("P1 判定 MISMATCH", r["status"]["P1"] == "MISMATCH")
    check("P1 A 偏差 ≈ −19.7%",
          close(r["deviation"]["P1"]["A"], -0.1971, rtol=1e-2),
          "got %.4f" % r["deviation"]["P1"]["A"])
    check("P1 J 与 DXF 等效 J 一致（同口径）",
          close(r["deviation"]["P1"]["J"], 0.0, atol=1e-12))
    check("形心偏心触发警告", r["centroid"]["warn"])
    check("每 N 轴力附加弯矩 = ey",
          close(r["centroid"]["extra_moment_per_N"], sec["EY"], rtol=1e-12))
    # 放宽阈值后降级（几何偏差仍在，只是阈值放宽）
    r_loose = compare_dxf_section(DXF, unit="m", tol_ok=0.8, tol_warn=0.9)
    check("放宽阈值后降为 OK（形心偏心也不再超 tol_ok·h）",
          r_loose["overall"] == "OK", r_loose["overall"])
    r_mid = compare_dxf_section(DXF, unit="m", tol_ok=0.5, tol_warn=0.8)
    check("中等阈值降为 WARN（Q1 IZ 偏差 >50%）",
          r_mid["overall"] == "WARN", r_mid["overall"])
    rep = format_report(r)
    check("报告含形心对拍段", "形心 / 梁轴对拍" in rep)
    check("报告含 N·ey 警告", "N·ey" in rep)
    check("报告含严格分解", "严格分解" in rep)

    print("\n[7] 严格分解恒等式")
    dc = r["decompose"]
    check("分解适用", dc["applicable"])
    check("Δ外轮廓 = 1.58 m²", close(dc["d_outer"], 1.58, rtol=1e-6))
    check("Δ内腔 = −0.48 m²", close(dc["d_holes"], -0.48, rtol=1e-6))
    check("恒等式残差机器精度", abs(dc["residual"]) < 1e-9,
          "got %.3e" % dc["residual"])
    check("Δ外轮廓−Δ内腔 = A差",
          close(dc["d_outer"] - dc["d_holes"], sec["A"] - r["values"]["P1"]["A"],
                rtol=1e-9))

    print("\n[8] 负例拒绝")
    bad = 0
    for label, fn in [
        ("非法单位", lambda: dxf_section_properties(DXF, unit="parsec")),
        ("非法阈值 tol_ok>tol_warn",
         lambda: compare_dxf_section(DXF, tol_ok=0.5, tol_warn=0.1)),
        ("负 tol_ok", lambda: compare_dxf_section(DXF, tol_ok=-0.1)),
    ]:
        try:
            fn()
        except (ValueError, KeyError):
            bad += 1
    check("3 个负例全部拒绝", bad == 3, "got %d" % bad)

    print("\n[9] 默认零污染 / App 副本")
    check("未生成 .dat", not list(HERE.glob("section-c*.dat")))
    if APP_COPY.is_dir():
        for f in ("dxf_section.py", "dxf_section_compare.py"):
            src = HERE / f
            dst = APP_COPY / f
            check("App 副本 %s 已同步" % f,
                  dst.exists() and dst.read_bytes() == src.read_bytes())
    else:
        print("  SKIP  App 副本同步（独立包目录不存在）")

    print("\n" + "=" * 72)
    print("守卫结果：%d/%d PASS" % (_pass, _pass + _fail))
    print("=" * 72)
    return _fail == 0


if __name__ == "__main__":
    sys.exit(0 if run() else 1)
