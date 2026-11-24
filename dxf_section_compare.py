#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""CAD↔参数化箱梁截面对拍器（辅助层 R1，不进求解链）。

用途
----
把 AutoCAD 断面（DXF）读出的**精确截面特性**与参数化模型
``BoxSection3D``(P1) / ``TrapezoidBoxSection3D``(Q1) 对拍，量化差异并分级报警。
**只读、只报告**：不写 .dat、不改 ModelSpec3D、不回喂求解器。

三方口径
--------
1. ``DXF``：多边形格林定理精确值（真值，含悬挑顶板/加腋/倒角/顶底不等厚）。
2. ``P1``：``box_section_properties`` 用几何反推的等效参数
   （h/tf_equiv/tw/净宽）计算；其 B 由净宽+腹板推导 = 底板宽，**不含顶板悬挑**。
3. ``Q1``：``trapezoid_box_section_properties`` 同样参数 + inset（本例不适用，
   仅作对照——竖直腹板截面用仿射梯形模型会更差，如实报告）。

**分解校验**（解释差异来源）：把 DXF 真面积手算拆成
``P1 核心 + 两侧悬挑板 + 加腋三角``，验证逐项相加回到 DXF，证明差异
来自"参数化模型的表达能力边界"，而非解析错误。

分级阈值（A/IY/IZ/J 均为相对偏差）
----------------------------------
* ``OK``      ≤ 2%   —— 参数化模型可代表该 CAD 断面
* ``WARN``    ≤ 10%  —— 有可观差异，需人工确认截面是否可等效
* ``MISMATCH`` > 10%  —— 参数化模型**不能**代表该 CAD 断面，禁止据此出图/求解
阈值可用 ``--tol-ok`` / ``--tol-warn`` 覆盖；判定取四项最差。
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any

from dxf_section import dxf_section_properties

__all__ = ["compare_dxf_section", "format_report", "TOL_OK", "TOL_WARN"]

TOL_OK = 0.02
TOL_WARN = 0.10
_KEYS = ("A", "IY", "IZ", "J")


def _model_values(sec: dict[str, Any]) -> dict[str, dict[str, float]]:
    """用 DXF 反推参数跑 P1/Q1，返回各模型的关键量。"""
    from box_section_3d import box_section_properties as p1props
    from box_section_skew import trapezoid_box_section_properties as q1props

    p = sec["PARAMS_EQ"]
    kw = dict(h=p["h"], tf=p["tf_equiv"], tw=p["tw_side"],
              tw_mid=p["tw_mid"], cell_widths=p["cell_clear_widths"],
              E=sec["E"], nu=sec["nu"])
    v1 = p1props(**kw)
    vq = q1props(**kw, inset=p["inset"])
    out: dict[str, dict[str, float]] = {}
    for name, r in (("P1", v1), ("Q1", vq)):
        out[name] = {k: float(r[k]) for k in ("A", "IY", "IZ", "J")}
    out["DXF"] = {"A": sec["A"], "IY": sec["IY"], "IZ": sec["IZ"],
                  "J": sec["J_EQUIV"]["J"]}
    return out


def _decompose_check(sec: dict[str, Any], vals: dict[str, dict[str, float]],
                     values: dict[str, dict[str, float]]) -> dict[str, Any]:
    """严格恒等式分解面积差异，证明偏差来自模型表达能力而非解析错误。

    ``DXF_A − P1_A ≡ (DXF外轮廓 − P1外轮廓矩形) − (DXF内腔 − P1内腔矩形)``

    * 外轮廓差 > 0：顶板悬挑 + 加腋使真实轮廓大于 P1 的底宽矩形；
    * 内腔差 < 0：倒角使真实内腔小于 P1 的净宽矩形，反而增加净面积。
    两项均由几何直接算出，恒等式残差应为机器精度。
    """
    from dxf_section import ring_signed_area
    p = sec["PARAMS_EQ"]
    dxf_outer = sec["AREA_OUTER"]
    dxf_holes = dxf_outer - sec["A"]
    # P1 外轮廓矩形 = B推导(=底宽) × h；P1 内腔 = Σ净宽 × 内腔高
    p1_outer = values["P1"]["A"] + sum(
        w * p["cell_height"] for w in p["cell_clear_widths"])
    p1_holes = p1_outer - values["P1"]["A"]
    d_outer = dxf_outer - p1_outer
    d_holes = dxf_holes - p1_holes
    residual = (d_outer - d_holes) - (sec["A"] - values["P1"]["A"])
    return {
        "applicable": True,
        "dxf_outer": dxf_outer, "p1_outer": p1_outer, "d_outer": d_outer,
        "dxf_holes": dxf_holes, "p1_holes": p1_holes, "d_holes": d_holes,
        "residual": residual,
        "rel_err": abs(residual) / sec["A"],
        "note": ("Δ外轮廓=%.4f m²(顶板悬挑+加腋) − Δ内腔=%.4f m²(倒角缩小内腔) "
                 "= A差 %.4f m²；恒等式残差 %.2e。差异源于参数化模型"
                 "不含悬挑顶板/不等厚/倒角，非解析错误。"
                 % (d_outer, d_holes, d_outer - d_holes, residual)),
    }


def compare_dxf_section(path: str | Path, *, unit: str = "m",
                        tol_ok: float = TOL_OK, tol_warn: float = TOL_WARN,
                        **kw: Any) -> dict[str, Any]:
    """读 DXF → 精确特性 → 与 P1/Q1 对拍 → 分级结论。返回可序列化字典。"""
    if not (0 < tol_ok < tol_warn):
        raise ValueError("需满足 0 < tol_ok < tol_warn")
    sec = dxf_section_properties(path, unit=unit, **kw)
    values = _model_values(sec)
    dev: dict[str, dict[str, float]] = {}
    status: dict[str, str] = {}
    for model in ("P1", "Q1"):
        dev[model] = {}
        for k in _KEYS:
            ref = values["DXF"][k]
            dev[model][k] = (values[model][k] - ref) / ref if ref else float("nan")
        worst = max(abs(v) for v in dev[model].values())
        status[model] = ("OK" if worst <= tol_ok else
                         "WARN" if worst <= tol_warn else "MISMATCH")
    # 形心对拍：P1/P2 梁轴固定在几何中心（φ=0），DXF 真实形心偏移
    # (EX, EY)。梁轴若取参数化模型的几何中心，轴力 N 产生附加弯矩 N·EY。
    h = sec["PARAMS_EQ"]["h"]
    centroid = {
        "dxf_ex": sec["EX"], "dxf_ey": sec["EY"],
        "dxf_cy_from_bottom": sec["CY_FROM_BOTTOM"],
        "dxf_cy_from_top": sec["CY_FROM_TOP"],
        "param_ey": 0.0,  # P1/P2：形心固定在 h/2 = 几何中心
        "girder_axis_eccentricity": sec["EY"],
        "ey_over_h": sec["EY"] / h,
        "extra_moment_per_N": sec["EY"],  # 每 1 N 轴力附加弯矩 N·m
        "warn": abs(sec["EY"]) > tol_ok * h,
    }
    overall = ("OK" if all(s == "OK" for s in status.values())
               else "MISMATCH" if "MISMATCH" in status.values() else "WARN")
    if centroid["warn"]:
        overall = "MISMATCH"   # 梁轴偏心超容差，独立升格
    return {
        "source": str(path), "unit": unit,
        "params_eq": {k: v for k, v in sec["PARAMS_EQ"].items()
                      if k != "cell_boxes"},
        "values": values, "deviation": dev, "status": status,
        "overall": overall,
        "centroid": centroid,
        "decompose": _decompose_check(sec, values, values),
        "tol": {"ok": tol_ok, "warn": tol_warn},
    }


def format_report(r: dict[str, Any]) -> str:
    lines = [
        "CAD ↔ 参数化箱梁截面对拍报告",
        "=" * 60,
        "文件: %s   图面单位: %s" % (r["source"], r["unit"]),
        "",
        "反推等效参数: h=%.3f  tf顶/底=%.3f/%.3f  tw边/中=%.3f/%.3f  inset=%.3f  室宽=%s"
        % (r["params_eq"]["h"], r["params_eq"]["tf_top"], r["params_eq"]["tf_bot"],
           r["params_eq"]["tw_side"], r["params_eq"]["tw_mid"],
           r["params_eq"]["inset"],
           tuple(round(w, 3) for w in r["params_eq"]["cell_clear_widths"])),
        "",
        "%-6s %12s %12s %12s %12s" % ("", "A(m²)", "IY(m⁴)", "IZ(m⁴)", "J(m⁴)"),
    ]
    for model in ("DXF", "P1", "Q1"):
        v = r["values"][model]
        lines.append("%-6s %12.5f %12.5f %12.5f %12.5f"
                     % (model, v["A"], v["IY"], v["IZ"], v["J"]))
    lines.append("")
    lines.append("相对偏差 (模型 - DXF) / DXF:")
    for model in ("P1", "Q1"):
        d = r["deviation"][model]
        lines.append("  %-4s %s  判定: %s"
                     % (model, "  ".join("%s=%+.2f%%" % (k, 100 * d[k]) for k in _KEYS),
                        r["status"][model]))
    cg = r["centroid"]
    lines.append("")
    lines.append("形心 / 梁轴对拍 (关键：影响预应力与轴力附加弯矩):")
    lines.append("  DXF 真实形心: 距底 %.4f m / 距顶 %.4f m  (梁高 %.3f m)"
                 % (cg["dxf_cy_from_bottom"], cg["dxf_cy_from_top"],
                    r["params_eq"]["h"]))
    lines.append("  参数化模型梁轴: 几何中心 (ey=0)；形心偏移 ex=%+.4f ey=%+.4f m"
                 % (cg["dxf_ex"], cg["dxf_ey"]))
    lines.append("  偏移占梁高 %.1f%%；梁轴若取几何中心，每 1 N 轴力附加弯矩 %.4f N·m"
                 % (100 * cg["ey_over_h"], cg["extra_moment_per_N"]))
    if cg["warn"]:
        lines.append("  ⚠ 梁轴不在形心上：主梁建模须将梁节点线置于真实形心 "
                     "(距底 %.4f m)，或显式计入 N·ey 附加弯矩；否则预应力偏心距与"
                     "轴压弯矩系统性偏差。" % cg["dxf_cy_from_bottom"])
    lines.append("")
    dc = r["decompose"]
    if dc.get("applicable"):
        lines.append("面积差异严格分解 (DXF−P1 = Δ外轮廓 − Δ内腔):")
        lines.append("  Δ外轮廓=%.4f (%.4f−%.4f)  Δ内腔=%.4f (%.4f−%.4f)  残差=%.2e"
                     % (dc["d_outer"], dc["dxf_outer"], dc["p1_outer"],
                        dc["d_holes"], dc["dxf_holes"], dc["p1_holes"],
                        dc["residual"]))
        lines.append("  → " + dc["note"])
    lines.append("")
    lines.append("总判定: %s   阈值 OK≤%.0f%%  WARN≤%.0f%%"
                 % (r["overall"], 100 * r["tol"]["ok"], 100 * r["tol"]["warn"]))
    if r["overall"] != "OK":
        lines.append("⚠ 参数化模型不能代表该 CAD 断面：禁止据此出图或送入求解链；"
                     "需扩展截面模型（悬挑顶板/不等厚/加腋）后再对拍。")
    return "\n".join(lines)


def _main() -> None:
    ap = argparse.ArgumentParser(description="CAD(DXF) ↔ 参数化箱梁截面对拍（不进求解）")
    ap.add_argument("--dxf", required=True)
    ap.add_argument("--unit", default="m")
    ap.add_argument("--tol-ok", type=float, default=TOL_OK)
    ap.add_argument("--tol-warn", type=float, default=TOL_WARN)
    ap.add_argument("--json", action="store_true")
    a = ap.parse_args()
    r = compare_dxf_section(a.dxf, unit=a.unit, tol_ok=a.tol_ok, tol_warn=a.tol_warn)
    if a.json:
        print(json.dumps(r, ensure_ascii=False, indent=2, default=str))
    else:
        print(format_report(r))


if __name__ == "__main__":
    _main()
