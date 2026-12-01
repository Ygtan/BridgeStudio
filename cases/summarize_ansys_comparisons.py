# -*- coding: utf-8 -*-
"""多算例「程序 vs 商业软件」对拍汇总（只读，不改冻结归档）。

背景
----
MIDAS 数值对拍另见 `cases/midas_validation_report.md`（2D 10 + 3D 10 算例）；
本报告只汇总已打通的 ANSYS 18.0 通道。每个算例目录里都有 compare_report.txt，记录
「FEM-Eigen 自研内核 vs ANSYS 18.0」逐项对比与闭式解锚点，全部真跑产出。

本脚本把所有 compare_report.txt 集中汇总为一份报告：
  * 每个算例的类型/规模/荷载（从报告头部抽）
  * 逐项判定的最坏相对误差（从所有 PASS/FAIL 行里的相对量级抽）
  * 总判定 + 口径档位（A/B/C/B*）
  * 覆盖统计与缺口声明（MIDAS 另有独立对拍报告）

只读：不重算力学、不改任何 compare_report.txt / golden.csv。
用法::
    python cases/summarize_ansys_comparisons.py [--out out/ansys_compare_summary]
"""
from __future__ import annotations

import argparse
import hashlib
import json
import re
import sys
from datetime import datetime, timezone
from pathlib import Path

HERE = Path(__file__).resolve().parent
STUDIO = HERE.parent
if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

# 冻结报告的档位映射（与 merge_calcbook.py / golden.csv 口径一致）
# A: 完整 FEM vs ANSYS vs 闭式解; B: FEM vs ANSYS; B*: 规范解析锚点; C: 非线性/特殊
GRADE = {
    "CB01_two_span_continuous_beam": "A",
    "CB02_three_span_continuous_beam": "A",
    "CB03_selfweight": "B",
    "CB04_point_loads": "B",
    "CB05_elastic_support": "B",
    "CB3D01_three_span_box_beam_3d": "B",
    "CB3D02_space_effects": "B",
    "CB3D03_cable_stayed_3d": "B",
    "CB3D04_arch_bridge_3d": "B",
    "CB3D06_distributed_udl": "B",
    "CB3D07_distributed_selfweight": "B",
    "CB3D08_trapezoidal_loads": "B",
    "CB3D09_real_tower_3d": "B",
    "CB3D10_completion_vs_ansys_nl": "C",
    "NL01_nl_driven_two_span": "A",
    "NL02_jtg_d60_lane": "B*",
    "NL03_nl_multi_point_loads": "B",
    "NL04_nl_mixed_supports": "B",
    "NL05_nl_unequal_supports": "B",
    "NL06_nl_partial_udl": "B",
}

# 从报告头抽规模的正则
RE_CASE = re.compile(r"算例编号\s*:\s*(\S+)")
RE_MODEL = re.compile(r"模型:\s*(.+)")
RE_ELEM = re.compile(r"(\d+)\s*个\s*2D\s*BEAM\s*/\s*(\d+)\s*节点")
RE_LOAD = re.compile(r"荷载\s*:\s*(.+)")
RE_WORK = re.compile(r"工况\s*:\s*(.+)")
RE_TOTAL = re.compile(r"总判定\s*:\s*(.+)")
# 判定行里的相对误差（形如 "相对 1.234e-08" / "相对误差 4.679e-09"）
RE_REL = re.compile(r"相对(?:误差)?\s*(?:量级[^=]*=\s*)?(\d+(?:\.\d+)?[eE][+-]?\d+)")
RE_PC = re.compile(r"\b(PASS|FAIL)\b")


def _max_rel(text: str) -> tuple[float, int]:
    """从全文抽所有相对误差数值，返回 (最大值, 个数)。"""
    vals = [float(m) for m in RE_REL.findall(text)]
    return (max(vals) if vals else 0.0), len(vals)


def parse_report(path: Path) -> dict:
    text = path.read_text(encoding="utf-8", errors="replace")
    folder = path.parent.name
    head = "\n".join(text.splitlines()[:16])
    mcase = RE_CASE.search(head)
    # 算例名：优先「算例编号: xxx」；否则用报告文件名 stem（变体命名报告），
    # 最后兜底文件夹名。不用「模型:...」避免把规模描述当名字。
    if mcase:
        case = mcase.group(1).strip()
    else:
        case = path.stem.replace("_compare_report", "").replace("compare_report", "")
        case = case.strip("_") or folder

    elem = RE_ELEM.search(text)
    load = RE_LOAD.search(text) or RE_WORK.search(text)
    total = RE_TOTAL.search(text)

    passes = len(RE_PC.findall(text.replace("FAIL", "PASS")))  # 判定行计数近似
    fails = len(re.findall(r"\bFAIL\b", text))
    worst, nrel = _max_rel(text)

    # 判定句式多样：A/B 档"总判定: PASS —— ..."；C 档非线性报告用
    # "<CASE> PASSED" / "RESULT: ALL CHECKS PASSED" / "N checks, 0 failed"。
    tail = "\n".join(text.splitlines()[-12:])
    passed_alt = bool(re.search(
        r"(CASE\s+PASSED|ALL\s+CHECKS\s+PASSED|\d+\s*checks?\s*,\s*0\s+failed|"
        r"总判定\s*:\s*PASS)", tail, re.I))
    verdict = "PASS" if ((total and "PASS" in total.group(1)) or passed_alt) else (
        "FAIL" if fails else "UNKNOWN")
    detail = (total.group(1).strip() if total else
              ("全部检查通过（详见报告）" if passed_alt else ""))

    # 商业软件通道：按报告内容+文件夹判定。
    nonlinear = ("NLGEOM" in text or "ARCLEN" in text or "cable_solver" in text
                 or "snap_probe" in text or "lp_arc" in text)
    if folder == "NL02_jtg_d60_lane":
        channel = "规范解析锚点（无 ANSYS 车道通道）"
    elif nonlinear:
        channel = "ANSYS 18.0 非线性（NLGEOM/LINK180/ARCLEN）"
    elif folder in ("CB3D03_cable_stayed_3d", "CB3D04_arch_bridge_3d",
                    "CB3D09_real_tower_3d"):
        channel = "ANSYS 18.0 BEAM4+LINK180"
    elif folder.startswith("CB3D"):
        channel = "ANSYS 18.0 BEAM4"
    else:
        channel = "ANSYS 18.0 BEAM3"

    elem_str = (f"{elem.group(1)} 个 2D BEAM / {elem.group(2)} 节点"
                if elem else ("3D 模型（见报告）" if folder.startswith("CB3D") else "见报告"))

    return {
        "folder": folder,
        "case": case,
        "bridge_type": infer_bridge_type(folder),
        "grade": GRADE.get(folder, "?"),
        "verdict": verdict,
        "detail": detail,
        "worst_rel": worst,
        "n_rel": nrel,
        "n_pass": passes,
        "n_fail": fails,
        "channel": channel,
        "elements": elem_str,
        "load": load.group(1).strip() if load else (
            "3D 空间效应（分布荷载/自重/索/拱，见报告）"
            if folder.startswith("CB3D") else "见报告"),
        "file": str(path.relative_to(STUDIO)).replace("\\", "/"),
        "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
    }


def infer_grade(folder: str) -> str:
    """按算例目录推断档位（非线性和车道单列）。"""
    if folder == "NL02_jtg_d60_lane":
        return "B*"
    if folder in GRADE:
        return GRADE[folder]
    # 其余 CB3D 高阶算例多为非线性/稳定/成桥，归 C 档
    if folder.startswith("CB3D"):
        return "C"
    return "B"


def infer_bridge_type(folder: str) -> str:
    """把算例映射到能力矩阵的 6 桥型（beam/arch/truss/beam_bridge/cable_stayed/suspension）。"""
    f = folder.lower()
    if "susp" in f:
        return "suspension（悬索）"
    if "cable_stayed" in f:
        return "cable_stayed（斜拉）"
    if "arch" in f:
        return "arch（拱）"
    if "truss" in f:
        return "truss（桁架）"
    # 梁类：3D 网格/施工/稳定归 beam_bridge，其余 2D 单梁归 beam
    if folder.startswith("CB3D"):
        return "beam_bridge（连续梁桥/梁格）"
    if folder.startswith("CB0") or folder.startswith("NL0"):
        if folder.startswith("CB01") or folder.startswith("CB02"):
            return "beam_bridge（连续梁桥）"
        return "beam（梁）"
    return "beam（梁）"


# 能力矩阵定义的 6 桥型（6 kind × 2 维度）。用于报告覆盖检查。
BRIDGE_TYPES = [
    "beam（梁）", "arch（拱）", "truss（桁架）",
    "beam_bridge（连续梁桥）", "cable_stayed（斜拉）", "suspension（悬索）",
]


def build(out_dir: Path) -> dict:
    # 覆盖所有形态的对拍报告：标准 compare_report.txt + <stem>_compare_report.txt。
    # 排除 *_calcbook.html（那是文档合流产物，不是对拍原始数据）。
    reports = sorted(p for p in HERE.glob("*/*compare_report*.txt")
                     if not p.name.endswith("_calcbook.txt"))
    rows = [parse_report(p) for p in reports]
    for r in rows:
        r["grade"] = infer_grade(r["folder"])
    rows.sort(key=lambda r: (r["grade"], r["folder"]))

    total = len(rows)
    n_pass = sum(r["verdict"] == "PASS" for r in rows)
    n_fail = sum(r["verdict"] == "FAIL" for r in rows)
    global_worst = max((r["worst_rel"] for r in rows), default=0.0)
    grades: dict[str, int] = {}
    for r in rows:
        grades[r["grade"]] = grades.get(r["grade"], 0) + 1
    # 桥型覆盖：按能力矩阵 6 桥型统计对拍算例数
    bridge_cov = {b: sum(r["bridge_type"].startswith(b.split("（")[0])
                         for r in rows) for b in BRIDGE_TYPES}
    covered = sum(1 for v in bridge_cov.values() if v > 0)

    data = {
        "generated_at": datetime.now(timezone.utc).astimezone().isoformat(timespec="seconds"),
        "note": "程序(FEM-Eigen 自研内核) vs 商业软件(ANSYS 18.0) 多算例对拍汇总；只读不改归档",
        "summary": {
            "cases": total, "pass": n_pass, "fail": n_fail,
            "global_worst_rel": global_worst, "grades": grades,
            "bridge_coverage": bridge_cov,
            "bridge_types_covered": covered,
            "bridge_types_total": len(BRIDGE_TYPES),
            "judge_tolerance": "相对误差 <= 1e-3（个别非线性/车道档按报告内标注）",
        },
        "cases": rows,
        "boundary": {
            "commercial_software": "ANSYS 18.0（BEAM3/BEAM4/LINK180/BEAM188/NLGEOM）",
            "midas_status": "已改用 Midas Civil NX 9.8.0.1 云端 API 通道完成独立对拍：2D 10 算例 3121 项 + 3D 线弹性静力 10 算例 3198 项、均 0 失败，详见 cases/midas_validation_report.md；本报告只汇总 ANSYS 链，不重复计入 MIDAS。",
            "not_third_party": "除 ANSYS 通道外，另用独立闭式解（Euler-Bernoulli / 三弯矩 / JTG D60 规范公式）正交锚定，不依赖同一导出层。",
            "read_only": "本汇总只读 compare_report.txt，不重算力学、不改冻结归档与 golden.csv。",
            "bridge_gap": (
                "能力矩阵定义 6 桥型（beam/arch/truss/beam_bridge/cable_stayed/suspension）。"
                "对拍算例覆盖 5/6：梁、连续梁桥、拱、斜拉、悬索均有 FEM vs ANSYS 算例；"
                "唯一缺口是 truss（桁架）——功能侧 truss_3d.py + verify_truss_3d.py 已标 Y "
                "（闭式解验证），但未建立独立的 FEM vs ANSYS 对拍算例目录。"
            ),
        },
    }

    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "summary.json").write_text(
        json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8", newline="\n")
    md = render_markdown(data)
    (out_dir / "ANSYS对拍汇总.md").write_text(md, encoding="utf-8", newline="\n")
    return data


def render_markdown(d: dict) -> str:
    s = d["summary"]
    L = [
        "# 多算例程序 vs 商业软件（ANSYS 18.0）对拍汇总",
        "",
        f"> 生成时间：{d['generated_at']}　|　{d['note']}",
        "",
        "## 总览",
        "",
        f"- 对拍算例：**{s['cases']}** 个，其中 PASS **{s['pass']}** / FAIL **{s['fail']}**",
        f"- 全部算例最坏相对误差：**{s['global_worst_rel']:.3e}**（判定容差 {s['judge_tolerance']}）",
        f"- 档位分布：" + "、".join(f"{k} 档 {v} 个" for k, v in sorted(s["grades"].items())),
        f"- 商业软件通道：{d['boundary']['commercial_software']}",
        f"- 桥型覆盖：**{s['bridge_types_covered']}/{s['bridge_types_total']}**"
        "（能力矩阵 6 桥型；桁架缺独立对拍算例，见下）",
        "",
        "档位口径：**A** = FEM vs ANSYS vs 闭式解三方；**B** = FEM vs ANSYS 两方；"
        "**B\\*** = 规范解析锚点（无 ANSYS 车道通道）；**C** = 非线性/成桥态对标。",
        "",
        "## 桥型覆盖（对照能力矩阵 6 桥型）",
        "",
        "| 桥型 | 对拍算例数 | 覆盖 |",
        "|------|-----------:|:----:|",
    ]
    for b, cnt in s["bridge_coverage"].items():
        L.append(f"| {b} | {cnt} | {'✅' if cnt else '❌ 缺'} |")
    L += [
        "",
        f"> **桥型缺口**：{d['boundary']['bridge_gap']}",
        "",
        "## 逐算例结果",
        "",
        "| 档 | 算例 | 桥型 | 通道 | 规模 | 最坏相对误差 | 判定 |",
        "|:--:|------|------|------|------|-------------:|:----:|",
    ]
    for r in d["cases"]:
        L.append("| {} | {} | {} | {} | {} | {:.3e} | {} |".format(
            r["grade"], r["case"], r["bridge_type"], r["channel"], r["elements"],
            r["worst_rel"], r["verdict"]))
    L += [
        "",
        "## 工况覆盖",
        "",
    ]
    for r in d["cases"]:
        L.append(f"- **{r['case']}**（{r['grade']} 档）：{r['load']}")
    L += [
        "",
        "## 口径边界（如实声明）",
        "",
        f"- **MIDAS 另见独立报告**：{d['boundary']['midas_status']}",
        f"- **非同源锚定**：{d['boundary']['not_third_party']}",
        f"- **只读汇总**：{d['boundary']['read_only']}",
        "- 本汇总的 PASS 沿用各算例冻结报告的判定，不擅自升格；档位 P/N 项保持原口径。",
        "",
        "## 判定明细（各算例总判定）",
        "",
    ]
    for r in d["cases"]:
        L.append(f"- **{r['case']}** [{r['verdict']}]：{r['detail']}")
    return "\n".join(L) + "\n"


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="多算例 ANSYS 对拍汇总（只读）")
    ap.add_argument("--out", default=str(STUDIO / "out" / "ansys_compare_summary"))
    args = ap.parse_args(argv)
    d = build(Path(args.out))
    s = d["summary"]
    print(f"汇总 {s['cases']} 个算例：PASS {s['pass']} / FAIL {s['fail']}，"
          f"最坏相对误差 {s['global_worst_rel']:.3e}")
    print("档位分布:", s["grades"])
    print("输出:", args.out)
    return 1 if s["fail"] else 0


if __name__ == "__main__":
    raise SystemExit(main())
