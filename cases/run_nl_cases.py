# -*- coding: utf-8 -*-
"""自然语言驱动的端到端算例：一句话 -> ModelSpec -> BridgeSpec -> FEM + ANSYS 校核。

建模入口（阶段 K 统一后）：
    run_cases.py   : CB01~CB04 由等价中文描述 --parse_full--> ModelSpec
                     --model_spec_to_bridge--> BridgeSpec；CB05 弹簧仍手写 kwargs
    run_nl_cases.py: NL01/NL03~NL06 由中文描述走同一条映射链
                     （NL05 非等跨支座 / NL06 局部 UDL 为阶段 N 新增）
其后 .dat/.inp 生成、FEM-Eigen 与 ANSYS 求解、三方对比全部复用同一套函数，
因此 CB 与 NL 算例的校核口径完全一致；`verify_unified_entry.py` 逐位证明
前者生成的 .dat/.inp 与冻结归档一致。

本脚本不覆盖任何 CB 归档；NL01 与 CB01 几何/荷载相同，用于实证
「自然语言建模入口」这条链可独立走通并与归档对齐。

用法（需 anaconda python，含 pydantic）::

    C:\\Users\\user\\anaconda3\\python.exe cases/run_nl_cases.py --case all
    ... --case NL01 --generate-only     # 只产出前处理与 APDL
"""
from __future__ import annotations

import argparse
import os
import sys
import time
from datetime import datetime
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(HERE))

from env_config import ENV  # noqa: E402
from run_cases import _run, FEM_EXE, ANSYS_EXE, MSYS_BIN, MSYS_USR  # noqa: E402
from nl_parser import parse_full  # noqa: E402
from nl_to_bridge import model_spec_to_bridge  # noqa: E402
from ansys_bridge import (spec_to_apdl, parse_fem_result,  # noqa: E402
                          parse_ansys_csv, compare, compare_generic)

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

CASES = {
    "NL01": dict(
        folder="NL01_nl_driven_two_span",
        stem="nl01_2span",
        n_spans=2,
        text="40m 两跨连续梁 矩形截面 h=1.2m b=0.6m 均布荷载 20kN/m",
        title="NL01 NL-driven two-span beam 2x20m UDL 20kN/m",
        desc="自然语言驱动：与 CB01 同几何/荷载，验证解析->映射->求解->对比全链",
    ),
    "NL03": dict(
        folder="NL03_nl_multi_point_loads",
        stem="nl03_multi_point",
        n_spans=2,
        text="40m 两跨连续梁 矩形截面 h=1.2m b=0.6m 10m处集中力100kN 30m处集中力100kN",
        title="NL03 two-span beam two midspan point loads 100kN each",
        desc="多集中力：两跨跨中各100kN，验证 extract_loads 逐条定位 + 映射层落点",
        mode="generic",
        grade="档 A：FEM + ANSYS 双求解器对拍 + 独立闭式解（见 verify_analytic_anchors.py NL03 段）",
        note="两跨跨中集中力各100kN（每跨10m处）；闭式解 R_end=5P/16, R_mid=11P/8, M_mid=-3PL/16",
    ),
    "NL04": dict(
        folder="NL04_nl_mixed_supports",
        stem="nl04_mixed_support",
        n_spans=1,
        text="40m 一端固支一端铰支 矩形截面 h=1.2m b=0.6m 均布荷载20kN/m",
        title="NL04 propped-fixed beam (2D vertical: fixed degenerates to pinned)",
        desc="混合支座：验证 fixed 在 2D 竖向弯曲下退化为 pinned，反力/挠度=简支解",
        mode="generic",
        grade="档 A：FEM + ANSYS 双求解器对拍 + 简支闭式解（见 verify_analytic_anchors.py NL04 段）",
        note="一端固支一端铰支，40m 单跨，UDL 20kN/m；内核不约束转角，竖向解=简支梁",
    ),
    # ---- 阶段 N：非等跨支座 / 局部 UDL 真正落地（此前仅登记降级 note） ----
    "NL05": dict(
        folder="NL05_nl_unequal_supports",
        stem="nl05_unequal",
        n_spans=2,
        text="40m 两跨连续梁 支座 0m 15m 40m 矩形截面 h=1.2m b=0.6m 均布荷载 20kN/m",
        title="NL05 two-span unequal supports 15m+25m UDL 20kN/m",
        desc="非等跨支座：支座 0/15/40m，24 单元按分数精确落节点（15m->node10）",
        mode="generic",
        grade="档 A：FEM + ANSYS 双求解器对拍 + 非等跨三弯矩闭式解（verify_analytic_anchors.py NL05 段）",
        note="两跨非等跨 15m+25m 满布 20kN/m；闭式解 M_B=-q(a³+b³)/[8(a+b)]",
    ),
    "NL06": dict(
        folder="NL06_nl_partial_udl",
        stem="nl06_partial_udl",
        n_spans=2,
        text="40m 两跨连续梁 矩形截面 h=1.2m b=0.6m 0~20m 均布 20kN/m",
        title="NL06 two-span beam with UDL on first span only (0~20m)",
        desc="局部 UDL：仅第一跨满布 20kN/m，落地为单元区间 1-10（非全跨）",
        mode="generic",
        grade="档 A：FEM + ANSYS 双求解器对拍 + 分段 UDL 三弯矩闭式解（verify_analytic_anchors.py NL06 段）",
        note="两跨等跨 2x20m，仅首跨 UDL 20kN/m；闭式解 R_C=-qL/16（支座上拔）、次跨上拱",
    ),
}


def run_case(name: str, generate_only: bool = False) -> bool:
    cfg = CASES[name]
    case_dir = HERE / cfg["folder"]
    case_dir.mkdir(parents=True, exist_ok=True)
    stem = cfg["stem"]
    log: list[str] = ["运行时间: " + datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
                      "算例: {} -- {}".format(name, cfg["desc"]),
                      "自然语言: " + cfg["text"]]
    log.append("Python: {} ({})".format(sys.executable, sys.version.split()[0]))
    print("\n" + "=" * 78)
    print("{}  {}".format(name, cfg["desc"]))
    print("  NL: " + cfg["text"])
    print("=" * 78)

    # ---- 1. 自然语言 -> ModelSpec -> BridgeSpec（唯一数据源） ----
    notes: list[str] = []
    spec, notes = model_spec_to_bridge(parse_full(cfg["text"], notes), notes=notes)
    errs = list(spec.validate_model() or [])
    if errs:
        raise RuntimeError("{} 模型校验失败: {}".format(name, errs))
    log.append("解析备注: " + ("；".join(notes) or "无"))

    dat = case_dir / (stem + ".dat")
    model_json = case_dir / (stem + ".model.json")
    inp = case_dir / (stem + ".inp")
    (case_dir / (stem + ".nl.txt")).write_text(cfg["text"] + "\n", encoding="utf-8")
    dat.write_text(spec.to_dat(), encoding="utf-8")
    model_json.write_text(spec.model_dump_json(indent=2), encoding="utf-8")
    inp.write_text(spec_to_apdl(spec, jobname=stem, title=cfg["title"]), encoding="utf-8")
    print("  自然语言 : {}".format(cfg["text"]))
    print("  解析备注 : {}".format("；".join(notes) or "无"))
    print("  前处理   : {}  ({} 行)".format(dat.name, len(dat.read_text(encoding='utf-8').splitlines())))
    print("  ANSYS APDL: {}  ({} 行)".format(inp.name, len(inp.read_text(encoding='utf-8').splitlines())))

    # 与 CB01 归档逐位比对：仅 NL01（同几何/荷载）应完全一致；
    # 其余工况（如 NL03 多集中力）荷载不同，不做此比对。
    cb_dat = HERE / "CB01_two_span_continuous_beam" / "cb01_2span.dat"
    same_with_cb01 = None
    if cfg.get("same_as_cb01") or name == "NL01":
        if cb_dat.exists():
            same_with_cb01 = dat.read_text(encoding="utf-8") == cb_dat.read_text(encoding="utf-8")
            log.append("与 CB01 .dat 逐位一致: {}".format(same_with_cb01))
            print("  与 CB01 .dat 逐位一致: {}".format(same_with_cb01))

    csvs = [case_dir / (stem + s) for s in ("_disp.csv", "_reac.csv", "_elem.csv")]
    for p in csvs:
        if p.exists():
            p.unlink()
    if generate_only:
        (case_dir / "run_log.txt").write_text("\n".join(log) + "\n", encoding="utf-8")
        print("  (--generate-only：跳过求解)")
        return True

    # ---- 2. FEM-Eigen 求解 ----
    env = os.environ.copy()
    env["PATH"] = MSYS_BIN + os.pathsep + MSYS_USR + os.pathsep + env.get("PATH", "")
    rc_fem = _run([FEM_EXE, dat.name], case_dir, env, 180, log, "FEM-Eigen")
    result = case_dir / (stem + ".result")
    if rc_fem != 0 or not result.exists():
        (case_dir / "run_log.txt").write_text("\n".join(log) + "\n", encoding="utf-8")
        print("  [FAIL] FEM-Eigen 未产出 .result (rc={})".format(rc_fem))
        return False
    print("  FEM 结果 : {}  ({} 行)".format(result.name,
                                        len(result.read_text(encoding='utf-8').splitlines())))

    # ---- 3. ANSYS 批处理 ----
    out_name = stem + "_ansys.out"
    rc_ansys = _run([ANSYS_EXE, "-b", "-j", stem, "-i", inp.name, "-o", out_name],
                    case_dir, env, 600, log, "ANSYS")
    missing = [p.name for p in csvs if not p.exists()]
    if rc_ansys != 0 or missing:
        ans_out = case_dir / out_name
        if ans_out.exists():
            log.append("[ANSYS] 输出尾部:\n" + "\n".join(
                ans_out.read_text(encoding="utf-8", errors="replace").splitlines()[-40:]))
        (case_dir / "run_log.txt").write_text("\n".join(log) + "\n", encoding="utf-8")
        print("  [FAIL] ANSYS 未产出 CSV (rc={}, 缺失: {})".format(rc_ansys, missing))
        return False

    # ---- 4. 三方对比（闭式解锚点 + 双求解器） ----
    fem = parse_fem_result(result)
    adisp = parse_ansys_csv(csvs[0])
    areac = parse_ansys_csv(csvs[1])
    aelem = parse_ansys_csv(csvs[2])
    if cfg.get("mode") == "generic":
        report, ok = compare_generic(spec, fem, adisp, areac, aelem,
                                     stem=stem, note=cfg.get("note", ""))
        grade = cfg.get("grade", "档 B：FEM + ANSYS 双求解器对拍 + 力平衡")
    else:
        report, ok = compare(spec, fem, adisp, areac, aelem,
                             stem=stem, n_spans=cfg["n_spans"])
        grade = "档 A：闭式解 + FEM + ANSYS 三方对拍"
    header = ("=" * 78 + "\n"
              "自然语言驱动算例 {} ({})\n"
              "  NL 输入  : {}\n"
              "  解析备注 : {}\n"
              "  映射路径 : ModelSpec -> nl_to_bridge.model_spec_to_bridge -> BridgeSpec\n"
              "  .dat 与 CB01 逐位一致: {}\n"
              + "=" * 78 + "\n").format(
                  name, grade, cfg["text"], "；".join(notes) or "无",
                  same_with_cb01 if same_with_cb01 is not None else "不适用（工况不同）")
    report = header + report
    (case_dir / "compare_report.txt").write_text(report, encoding="utf-8")
    print("\n".join(report.splitlines()[-6:]))

    # ---- 5. 归档清单 ----
    manifest = [
        "算例 {} : {}".format(name, cfg["desc"]),
        "自然语言: " + cfg["text"],
        "生成时间: " + datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        "",
        "唯一数据源: ModelSpec（nl_parser.parse_full）-> BridgeSpec（nl_to_bridge）",
        "  解析备注 = " + ("；".join(notes) or "无"),
        "  映射层   = nl_to_bridge.py::model_spec_to_bridge",
        "",
        "文件清单:",
        "  {:<28s} 自然语言原文".format(stem + ".nl.txt"),
        "  {:<28s} BridgeStudio 前处理输出".format(stem + ".dat"),
        "  {:<28s} BridgeSpec 模型快照（JSON）".format(stem + ".model.json"),
        "  {:<28s} ANSYS MAPDL 命令流（同源）".format(stem + ".inp"),
        "  {:<28s} FEM-Eigen 求解结果".format(stem + ".result"),
        "  {:<28s} ANSYS 批处理输出".format(out_name),
        "  {:<28s} ANSYS 节点位移/反力/单元端力 CSV".format(stem + "_disp/_reac/_elem.csv"),
        "  {:<28s} 三方对比报告（含 NL 来源标注）".format("compare_report.txt"),
        "  {:<28s} 运行命令与退出码".format("run_log.txt"),
        "",
        "复现步骤:",
        "  1) " + sys.executable + " " + str(Path(__file__).resolve()) + " --case " + name,
        "  2) FEM-Eigen: " + str(FEM_EXE) + " " + stem + ".dat",
        "  3) ANSYS: " + str(ANSYS_EXE) + " -b -j " + stem + " -i " + inp.name + " -o " + out_name,
    ]
    (case_dir / "manifest.txt").write_text("\n".join(manifest) + "\n", encoding="utf-8")
    (case_dir / "run_log.txt").write_text("\n".join(log) + "\n", encoding="utf-8")
    return ok


def main() -> int:
    ap = argparse.ArgumentParser(description="自然语言驱动算例：NL -> FEM -> ANSYS")
    ap.add_argument("--case", default="all", choices=["all", *CASES.keys()])
    ap.add_argument("--generate-only", action="store_true")
    args = ap.parse_args()
    names = list(CASES) if args.case == "all" else [args.case]
    results = {n: run_case(n, args.generate_only) for n in names}
    print("\n" + "=" * 78)
    for n, ok in results.items():
        print("  {} : {}".format(n, "PASS" if ok else "FAIL"))
    print("=" * 78)
    return 0 if all(results.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
