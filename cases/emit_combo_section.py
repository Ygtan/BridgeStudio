#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""JTG D60 组合章节生成器（opt-in，独立文件，默认零污染）。

设计铁律（与 combination.py 的「缺项就说缺」一致）
--------------------------------------------------
* **不写 compare_report.txt**：CB/NL 归档的对比报告已逐位冻结在 golden.csv，
  追加文字会破坏字节指纹。本脚本只产出独立 ``<stem>_combo.txt``；
* **不伪称组合验算**：CB/NL 是纯恒载单工况（``lanes=[]`` / ``stages=[]``），
  无车道活载包络 S_Q。规范要的是 γ_G·S_G + γ_Q·S_Q，缺 S_Q 就**不能**叫组合值。
  本章只给系数表（读者可自行复核）+ 恒载效应 S_G + γ_G 放大值，并显式写死
  「无活载项，这不是组合验算」；
* **默认不产出**：不调用本脚本时，算例目录与冻结基线一字不变。

用法::

    python cases/emit_combo_section.py --case NL01
    python cases/emit_combo_section.py --case CB01,CB02
    python cases/emit_combo_section.py --case NL01 --stdout
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(HERE))

from combination import coefficient_table  # noqa: E402

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

# 算例 -> (目录, stem)
CASES = {
    "CB01": ("CB01_two_span_continuous_beam", "cb01_2span"),
    "CB02": ("CB02_three_span_continuous_beam", "cb02_3span"),
    "NL01": ("NL01_nl_driven_two_span", "nl01_2span"),
    # NL02 带车道，走真实 S_Q 组合分支（读 run_lane_cases 落的结构化摘要）
    "NL02": ("NL02_jtg_d60_lane", "nl02_lane"),
}


def _read_csv3(path: Path) -> dict[int, list[float]]:
    out: dict[int, list[float]] = {}
    if not path.exists():
        return out
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        p = line.split()
        if len(p) < 2:
            continue
        try:
            v = [float(x) for x in p]
        except ValueError:
            continue
        out.setdefault(int(round(v[0])), v[1:])
    return out


def build_section(name: str, folder: str, stem: str) -> tuple[str, bool]:
    """返回 (章节文本, 是否含活载)。"""
    d = HERE / folder
    mj = d / (stem + ".model.json")
    live = False
    if mj.exists():
        model = json.loads(mj.read_text(encoding="utf-8"))
        live = bool(model.get("lanes")) or bool(model.get("stages"))
    coef = coefficient_table()

    # ---- 带车道算例：读 run_lane_cases 落的结构化摘要，出真实 S_Q 组合章 ----
    summary_path = d / (stem + "_combo_summary.json")
    if live and summary_path.exists():
        s = json.loads(summary_path.read_text(encoding="utf-8"))
        lines = [
            "=" * 84,
            "附件：JTG D60-2015 荷载组合（opt-in，真实车道活载 S_Q 参与）",
            "=" * 84,
            "算例: {}   自然语言: {}".format(name, s.get("text", "")),
            "本附件独立于 compare_report.txt；组合由 solve_2d 的影响线包络 S_Q",
            "经 combination.beam_combinations 计算，本附件只做结构化呈现，不重算力学。",
            "",
            "【1】组合系数（原文照录 combination.coefficient_table）",
            "  " + " | ".join(coef["headers"]),
        ]
        for row in coef["rows"]:
            lines.append("  " + " | ".join(str(c) for c in row))
        lines += [
            "",
            "  注：" + coef["note"],
            "",
            "【2】活载状态：真实 S_Q 已参与",
            "  example_influence.exe 逐位置布载包络条目: {}".format(
                s.get("n_live_entries", 0)),
            "  qk = {:.1f} kN/m, Pk = {:.0f} kN（内核车道长口径）, "
            "1+μ = {:.4f} (f1={:.2f} Hz)".format(
                s.get("qk_kn_m", 0), s.get("pk_kn", 0),
                s.get("impact_factor", 1.0), s.get("f1") or 0.0),
            "  has_live = {}（组合已消费活载包络）".format(s.get("has_live")),
            "",
            "【3】三种组合控制值（|My| 最大截面，逐截面 γ_G·S_G + γ_Q·S_Q）",
        ]
        for c in s.get("combos", []):
            if c.get("control_my") is not None:
                lines.append("  {:<20s} {}  |My|={:>12,.0f} N·m "
                             "（单元 {}·{} 端）".format(
                                 c["name"], c["expr"], c["control_my"],
                                 c["elem"], c["end"]))
        dmin = s.get("live_disp_min_mm")
        lines += [
            "",
            "  活载竖向位移最不利 = {:.2f} mm（不计冲击）".format(dmin * 1000.0)
            if dmin is not None else "  活载竖向位移：无数据",
            "",
            "【4】口径声明",
            "  本算例为 B 档：规范解析锚点 + 内核影响线实证，无 ANSYS 车道通道，",
            "  不得读成「已通过商业软件校核」。组合轴力按既定口径只含恒载项",
            "  （活载 N 包络由 opt-in capacity_axial_2d 消费）。",
            "=" * 84,
        ]
        return "\n".join(lines) + "\n", True

    lines = [
        "=" * 84,
        "附件：JTG D60-2015 荷载组合系数表（opt-in 生成，非对比报告正文）",
        "=" * 84,
        "算例: {}   模型快照: {}".format(name, mj.name if mj.exists() else "缺失"),
        "本附件独立于 compare_report.txt，不参与 FEM/ANSYS 数值校核判定。",
        "",
        "【1】组合系数（原文照录 combination.coefficient_table，供人工复核）",
        "  " + " | ".join(coef["headers"]),
    ]
    for row in coef["rows"]:
        lines.append("  " + " | ".join(str(c) for c in row))
    lines += [
        "",
        "  注：" + coef["note"],
        "",
        "【2】本算例的活载状态",
    ]
    if live:
        lines.append("  ⚠ 模型含车道/阶段定义；本附件**不**展开活载包络数值，"
                     "完整组合见界面报告或 result_3d.combinations()。")
    else:
        lines += [
            "  模型 lanes=[] / stages=[]：纯恒载单工况，无车道活载包络 S_Q。",
            "  规范组合 S_ud = γ_G·S_G + γ_Q·S_Q 中的 S_Q 缺项，",
            "  **因此本章不是组合验算，不得据此判断承载力或正常使用是否满足**。",
            "  下方只给恒载效应 S_G 与 γ_G=1.2 放大值，供读者自行与 S_Q 叠加。",
        ]
    lines += [
        "",
        "【3】恒载效应 S_G 与基本组合恒载项 γ_G·S_G（γ_G=1.2，不利永久作用）",
    ]
    elem = _read_csv3(d / (stem + "_elem.csv"))
    reac = _read_csv3(d / (stem + "_reac.csv"))
    if elem:
        # CSV 列: elem NI VI MI NJ VJ MJ；MJ 在索引 5
        neg_m = max(((abs(v[5]), e) for e, v in elem.items()), default=(0.0, 0))
        max_m = max(((v[5], e) for e, v in elem.items()), default=(0.0, 0))
        min_m = min(((v[5], e) for e, v in elem.items()), default=(0.0, 0))
        g = 1.2
        lines += [
            "  梁端弯矩极值（ANSYS BEAM3 CSV，S_G）:",
            "    最大正弯矩 MJ = {:,.0f} N·m（单元 {}）→ γ_G·S_G = {:,.0f} N·m".format(
                max_m[0], max_m[1], g * max_m[0]),
            "    最大负弯矩 MJ = {:,.0f} N·m（单元 {}）→ γ_G·S_G = {:,.0f} N·m".format(
                min_m[0], min_m[1], g * min_m[0]),
            "    绝对值最大   = {:,.0f} N·m（单元 {}）".format(neg_m[0], neg_m[1]),
        ]
    else:
        lines.append("  未找到 ANSYS 单元端力 CSV，跳过恒载效应摘录。")
    if reac:
        # reac.csv 由 ANSYS *VWRITE 导出，每个节点都写了所在跨段的反力值，
        # 直接 sum 会把 150k 重复 10 次。只累加 model.json 支座节点。
        sup_nodes: set[int] = set()
        if mj.exists():
            model = json.loads(mj.read_text(encoding="utf-8"))
            for b in model.get("boundaries", []):
                dofs = str(b.get("dofs", ""))
                if "2" in dofs.replace("-", ",").split(","):
                    sup_nodes.add(int(b["node"]))
        if sup_nodes:
            total = sum(reac[n][1] for n in sup_nodes if n in reac)
            q_udl = 0.0
            # 单元 e 连接 node e 与 node e+1，其长度为 x[e] - x[e-1]；
            # 用节点坐标算荷载覆盖长度，避免假设等单元长。
            xs = {int(n["id"]): float(n["x"]) for n in model.get("nodes", [])}
            for el in model.get("elem_loads", []):
                a, z = int(el.get("e_from", 0)), int(el.get("e_to", 0))
                if a in xs and z + 1 in xs:
                    q_udl += abs(float(el.get("q", 0.0))) * (xs[z + 1] - xs[a])
            lines.append("  支座竖向反力合计 ΣFY = {:,.0f} N（{} 个支座节点）".format(
                total, len(sup_nodes)))
            if q_udl > 0:
                rel = abs(total - q_udl) / q_udl
                lines.append("  均布荷载合力 = {:,.0f} N；相对偏差 {:.2e} {}".format(
                    q_udl, rel, "PASS" if rel < 1e-6 else "FAIL"))
        else:
            lines.append("  未识别支座节点，跳过力平衡自检。")
    lines += [
        "",
        "【4】口径声明",
        "  本附件只登记规范系数与恒载效应，是**组合的输入准备**，不是组合结果。",
        "  缺活载工况时，任何 γ_G·S_G 数值都不得标注为「基本组合设计值」。",
        "  真实组合需先有 S_Q（车道荷载影响线包络），见 combination.py / result_3d。",
        "=" * 84,
    ]
    return "\n".join(lines) + "\n", live


def main() -> int:
    ap = argparse.ArgumentParser(description="JTG D60 组合系数附件（opt-in，独立文件）")
    ap.add_argument("--case", required=True, help="逗号分隔的算例编号，如 NL01 或 CB01,CB02")
    ap.add_argument("--stdout", action="store_true", help="只打印不写文件")
    args = ap.parse_args()
    names = [s.strip() for s in args.case.split(",") if s.strip()]
    unknown = [n for n in names if n not in CASES]
    if unknown:
        print("未知算例: " + ", ".join(unknown), file=sys.stderr)
        return 1
    for n in names:
        folder, stem = CASES[n]
        text, live = build_section(n, folder, stem)
        if args.stdout:
            print(text)
        else:
            out = HERE / folder / (stem + "_combo.txt")
            out.write_text(text, encoding="utf-8")
            print("{}: 已生成 {}  (has_live={})".format(n, out.name, live))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
