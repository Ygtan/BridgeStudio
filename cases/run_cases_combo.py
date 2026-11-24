#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""CB3D25 — 斜拉-悬索协作体系（SYSTEM=COOP）真实分担比例 + ANSYS 18.0 对拍。

为什么是「真实分担比例」
------------------------
FEM-Eigen 冻结算例 `combo_system_3d` 只挂 4 根塔附近斜拉索，恒载分担
`coop_stay_share_pct≈0.13%`，只验证内核机制（SYSTEM=COOP 解析、目标力
保留、四类残差、[COOPERATIVE] 段），不是真实协作桥。本算例用
`combo_3d.build_combo_3d(stay_per_side=5, ...)` 生成 **20 根**斜拉索
（每塔每侧 5 根），目标力按 120 m 量级算例标定，斜拉分担约 35%，
是量级上真实的协作分担（悬索约 65%）。

诚实的 coop_ok 口径
-------------------
`coop_ok` 是四类残差同时命中的标志。其中 `r_stay` = 斜拉索目标力命中；
`MODE=COMPLETION` 下内核用 MINENERGY 自动定索力，成桥平衡后索力会重分布，
目标力只是输入初值——加大斜拉索力把分担拉起来的同时，`r_stay` 会偏离，
故本算例 coop_ok=0。**这不是求解失败**：res["converged"]=1、索长迭代与
共转列式平衡闭合、[COOPERATIVE] 段完整写出。算例如实登记四个残差与
coop_ok=0 的语义，不把「目标力未对齐」粉饰为「协作收敛」。

ANSYS 对拍链路（与 CB3D11/12 悬索同源）
---------------------------------------
FEM cable_solver 找形 → [ERECTED]+[U] 设计几何 D、[CABLE] 绝对 L0
→ `spec_nl_to_apdl` 写 BEAM4 + LINK180(tension-only) + NLGEOM + INISTATE
→ ANSYS 位移/索力/反力逐值对拍（`compare_susp`）；协作段的分担比例另附。

3A 双索面算例 CB3D27
---------------------
`plane_count=2` 先镜像完整悬索主体，再给两片索面各铺一套斜拉索；
目标力按两索面合计口径填写，每根索自动取一半。`[COOPERATIVE]` 段必须
报 `susp_planes=2`，`stay_cables` 翻倍；单索面 CB3D25 归档逐字不变。

3B 成桥态自洽目标力算例 CB3D28
-------------------------------
`completion_iter=True` 时调用 `coop_completion_3d.iterate_completion_targets()`：
把内核当黑箱，逐轮把成桥实际索力写回目标力，直到 `[COOPERATIVE] coop_ok=1`
（四类残差同时命中）。双索面实测 16 轮收敛、目标总量差 0.016%，分担比例
不变；迭代在临时目录做，CB3D25/CB3D27 归档逐字不变。

用法：
    C:\\Users\\user/anaconda3/python.exe cases\\run_cases_combo.py [--generate-only] [--case CB3D25|CB3D27|CB3D28|all]
"""
from __future__ import annotations

import argparse
import os
import re
import subprocess
import sys
from pathlib import Path

from env_config import ENV  # noqa: E402

HERE = Path(__file__).resolve().parent
BRIDGESTUDIO = HERE.parent
sys.path.insert(0, str(BRIDGESTUDIO))
os.environ["PATH"] = ENV.env()["PATH"]

from combo_3d import build_combo_3d  # noqa: E402
from fem_eigen_cable import solve_cable_bridge  # noqa: E402
from coop_completion_3d import (  # noqa: E402
    iterate_completion_targets, trace_text,
)
from ansys_bridge_nl import spec_nl_to_apdl  # noqa: E402
from ansys_bridge_3d import parse_ansys_csv_3d  # noqa: E402
from ansys_bridge_susp import (  # noqa: E402
    design_geometry, unstrained_lengths, strain_range, compare_susp,
)

ANSYS_EXE = ENV.ansys_exe
CASE_NAME = "CB3D25_combo_cooperative"
STEM = "cb3d25_combo"
TITLE = "CB3D25 cable-stayed-suspension cooperative vs ANSYS NLGEOM"

#: 协作体系参数：20 根斜拉索（每塔每侧 5 根），目标力按 §3.7 边跨更陡调大。
#: 悬索主体参数沿用悬索 benchmark 的 120 m 量级以便 ANSYS 对拍规模可控。
CFG = dict(
    main_span=120.0, side_span=40.0, sag_ratio=0.10, panel=10.0,
    clearance=5.0, tower_below=6.0, n_tower_seg=4,
    B=12.0, h=3.0, tf=0.028, tw=0.020,
    q_deck=20e3, cable_dens=0.0, tower_dens=2500.0,
    side_hangers=True, anchor_offset=8.0,
    main_area_mm2=30000.0, hanger_area_mm2=5000.0,
    tower_b=2.0, tower_h=2.0,
    stay_per_side=5, stay_tension_main=0.5e6, stay_tension_side=0.75e6,
    susp_fraction=0.5, side_stay_ratio=0.5, plane_count=1,
)

#: 3A 双索面简化算例：同样的 120 m 量级主体，每塔每侧 1 根斜拉索，
#: 两索面合计 8 根。目标力仍按合计口径填写，内核每根索自动取一半。
CASE_SPECS: dict[str, dict] = {
    "CB3D25": {
        "case_name": CASE_NAME, "stem": STEM, "title": TITLE, "cfg": CFG,
    },
    "CB3D27": {
        "case_name": "CB3D27_combo_dual_plane",
        "stem": "cb3d27_combo_dual",
        "title": "CB3D27 dual-plane cooperative vs ANSYS NLGEOM",
        "cfg": dict(CFG, plane_count=2, stay_per_side=1),
    },
    "CB3D28": {
        "case_name": "CB3D28_combo_completion_state",
        "stem": "cb3d28_combo_state",
        "title": "CB3D28 dual-plane cooperative completion state vs ANSYS NLGEOM",
        "cfg": dict(CFG, plane_count=2, stay_per_side=1),
        "completion_iter": True,           # 3B：成桥态自洽目标力迭代
    },
}

_KV = re.compile(r"([A-Za-z_][A-Za-z_0-9]*)=([^\s]+)")


def _run(cmd: list[str], cwd: Path, log: list[str], tag: str) -> int:
    log.append("$ " + " ".join(str(c) for c in cmd))
    try:
        p = subprocess.run([str(c) for c in cmd], cwd=str(cwd),
                           capture_output=True, text=True, encoding="utf-8",
                           errors="replace", timeout=900)
        out = (p.stdout or "") + (p.stderr or "")
        log.append("[{}] exit={}".format(tag, p.returncode))
        if out.strip():
            log.extend("    " + s for s in out.strip().splitlines()[-12:])
        return p.returncode
    except Exception as exc:                                # noqa: BLE001
        log.append("[{}] EXCEPTION {}".format(tag, exc))
        return -1


def _log_summary(path: Path, log: list[str]) -> tuple[int, int]:
    txt = path.read_text(encoding="utf-8", errors="replace")
    nerr = nwarn = 0
    m = re.search(r"NUMBER OF ERROR\s+MESSAGES ENCOUNTERED=\s*(\d+)", txt)
    if m:
        nerr = int(m.group(1))
    m = re.search(r"NUMBER OF WARNING\s+MESSAGES ENCOUNTERED=\s*(\d+)", txt)
    if m:
        nwarn = int(m.group(1))
    log.append("[ANSYS-LOG] errors={} warnings={}".format(nerr, nwarn))
    return nerr, nwarn


def read_cooperative(cable_txt: str) -> dict[str, float | int]:
    """只读 `[COOPERATIVE]` 段，提取四类残差、分担比例与 coop_ok。"""
    if "[COOPERATIVE]" not in cable_txt:
        raise ValueError("cable.txt 无 [COOPERATIVE] 段，SYSTEM=COOP 未生效")
    sec = cable_txt.split("[COOPERATIVE]")[1].split("[END]")[0]
    out: dict[str, float | int] = {}
    for line in sec.splitlines():
        for k, v in _KV.findall(line):
            try:
                out[k] = int(v) if k == "coop_ok" else float(v)
            except ValueError:
                pass
    need = ("coop_susp_share_pct", "coop_stay_share_pct", "coop_ok",
            "r_main", "r_stay", "r_girder", "r_tower")
    miss = [k for k in need if k not in out]
    if miss:
        raise ValueError("[COOPERATIVE] 段缺字段: " + ", ".join(miss))
    return out


def combo_report_text(text: str, model, coop: dict, meta: dict) -> str:
    """把通用悬索模板的索数量口径改成协作体系实际口径。

    `compare_susp()` 原本按单索面纯悬索写「主缆 N 段 + 吊索 M 根 =
    K 根 CABLE」；协作体系还含斜拉索，双索面还要按索面翻倍。这里从
    `ModelSpec3D.cable_bridge` 的主索面 + 附加索面计数，并用
    `[COOPERATIVE]` 的 stay_cables 重写这一行，不改任何数值。
    """
    cb = model.cable_bridge
    n_main = len(getattr(cb, "main_cable", []) or [])
    n_hanger = len(getattr(cb, "hangers", []) or [])
    for plane in getattr(cb, "planes", []) or []:
        n_main += len(getattr(plane, "main_cable", []) or [])
        n_hanger += len(getattr(plane, "hangers", []) or [])
    n_stay = int(coop["stay_cables"])
    planes = int(meta.get("plane_count", 1))
    if planes == 2:
        if n_main % planes or n_hanger % planes:
            raise ValueError("双索面主缆/吊索计数不能整除索面数，拒绝写含糊报告")
        model_line = (
            "模型: {} 节点 / {} 单元；主缆 {} 段×{} + 吊索 {} 根×{} "
            "+ 斜拉索 {} 根 = {} 根 CABLE".format(
                len(model.nodes), len(model.elements),
                n_main // planes, planes, n_hanger // planes, planes,
                n_stay, n_main + n_hanger + n_stay))
    else:
        model_line = (
            "模型: {} 节点 / {} 单元；主缆 {} 段 + 吊索 {} 根 "
            "+ 斜拉索 {} 根 = {} 根 CABLE".format(
                len(model.nodes), len(model.elements), n_main, n_hanger,
                n_stay, n_main + n_hanger + n_stay))
    text = re.sub(r"^模型: .*$", model_line, text, count=1, flags=re.M)
    text = text.replace(
        "[2] 成桥索力（主缆分段 + 吊索，LINK180 SMISC 1）",
        "[2] 成桥索力（主缆分段 + 吊索 + 斜拉索，LINK180 SMISC 1）")
    text = text.replace(
        "FEM: cable_solver.exe FormFinding 分支（*SUSP_BRIDGE SYSTEM=EARTH）",
        "FEM: cable_solver.exe FormFinding 分支（*SUSP_BRIDGE SYSTEM=COOP）")
    return text


def cooperative_note(coop: dict, meta: dict) -> str:
    ok = int(coop["coop_ok"])
    # CB3D25 的归档文字逐字保留；3A 双索面另写自己的索面口径。
    if int(meta.get("plane_count", 1)) == 1:
        plane_note = "单索面"
    else:
        plane_note = ("双索面（susp_planes=2；每根斜拉/悬索目标力按两索面分摊）")
    return "\n".join([
        "=" * 96,
        "协作体系专属段 [COOPERATIVE]（SYSTEM=COOP）",
        "=" * 96,
        "斜拉索 {} 根（每塔每侧 {} 根）；悬索段占比 {:.0%}；{}".format(
            meta["stay_count"], meta["stay_per_side"],
            meta["susp_fraction"], plane_note),
        "恒载竖向分担: 悬索 {:.4f}% / 斜拉 {:.4f}%（分母=索竖向分量合计）".format(
            float(coop["coop_susp_share_pct"]), float(coop["coop_stay_share_pct"])),
        "四类残差: r_main={:.3e} r_stay={:.3e} r_girder={:.3e} r_tower={:.3e}".format(
            float(coop["r_main"]), float(coop["r_stay"]),
            float(coop["r_girder"]), float(coop["r_tower"])),
        "coop_ok={}  {}".format(ok, "四类全命中" if ok else
                               "目标力未与 MINENERGY 成桥平衡索力对齐（非求解失败）"),
        *(([
            "口径: 成桥态自洽目标力由逐轮写回得到（见 *_completion_trace.txt）；",
            "      四类残差同时命中，r_stay 是目标力与成桥实际索力的相对差；",
            "      不把「目标力命中」扩大解释为规范意义上的成桥优化。",
        ] if ok else [
            "口径: coop_ok=0 仅表示 r_stay（或 r_girder/r_tower）未命中各自容差；",
            "      索长迭代与共转列式成桥平衡已收敛（见 [LENGTH]/[NEWTON]），",
            "      本算例不把「目标力未对齐」粉饰为「协作收敛」。",
        ])),
        "分担比例是内核同批索力 / 几何方向余弦的派生量，本算例只读取、不重算；",
        "独立闭式锚定见 verify_combo_cooperative.py。",
        "",
    ])


def run_case(generate_only: bool = False, case: str = "CB3D25") -> bool:
    spec = CASE_SPECS[case]
    case_name, stem, title, cfg = (
        spec["case_name"], spec["stem"], spec["title"], spec["cfg"])
    OUT = HERE / case_name
    OUT.mkdir(parents=True, exist_ok=True)
    job = stem + "_nl_ansys"
    inp_name = stem + "_nl.inp"

    model, meta = build_combo_3d(**cfg)
    model.lanes = []                     # 静力成桥态对标，不引车道
    completion: dict | None = None
    if spec.get("completion_iter"):
        # 3B：把成桥实际索力写回目标力，直到四类残差同时命中。
        completion = iterate_completion_targets(model, max_iter=40)
        if not completion["converged"]:
            print("[FAIL] {} completion target iteration: {}".format(
                stem, completion["reason"]))
            return False
        model = completion["model"]
        (OUT / (stem + "_completion_trace.txt")).write_text(
            trace_text(completion["trace"],
                       sum0=completion["sum_target_initial_N"],
                       sum1=completion["sum_target_final_N"],
                       converged=True), encoding="utf-8")
        print("[ITER] {} {} rounds -> coop_ok=1, r_stay={:.5f} r_tower={:.5f}".format(
            stem, completion["iterations"], completion["coop"]["r_stay"],
            completion["coop"]["r_tower"]))
    (OUT / (stem + ".model.json")).write_text(
        model.model_dump_json(indent=2), encoding="utf-8")

    res = solve_cable_bridge(model, out_dir=OUT,
                             dat_name=stem + ".dat", timeout=900)
    if not res["converged"]:
        print("[FAIL] {} cable_solver not converged".format(stem))
        return False
    cable_txt = (OUT / (stem + "_cable.txt")).read_text(
        encoding="utf-8", errors="replace")
    coop = read_cooperative(cable_txt)

    coords = design_geometry(res)
    l0 = unstrained_lengths(res)
    eps_range = strain_range(model, coords, l0)
    apdl, apdl_info = spec_nl_to_apdl(
        model, jobname=job, coords=coords, l0=l0, title=title)
    (OUT / inp_name).write_text(apdl, encoding="ascii")
    print("[FEM ] {}  {} nodes / {} elems / {} stay cables; "
          "stay share {:.4f}% coop_ok={}".format(
              stem, len(model.nodes), len(model.elements), meta["stay_count"],
              float(coop["coop_stay_share_pct"]), int(coop["coop_ok"])))
    print("[GEN ] APDL {} bytes, eps {:.6g}..{:.6g}, {} orient nodes".format(
        len(apdl), eps_range[0], eps_range[1], apdl_info["orient_nodes"]))

    log: list[str] = []
    if generate_only:
        (OUT / (stem + "_nl_run_log.txt")).write_text("[generate-only]\n",
                                                      encoding="utf-8")
        return True

    for p in OUT.glob(job + "_*.csv"):
        p.unlink()
    rc = _run([ANSYS_EXE, "-b", "-j", job, "-i", inp_name,
               "-o", job + ".out"], OUT, log, "ANSYS-NLGEOM-COOP")
    out_path = OUT / (job + ".out")
    nerr = nwarn = -1
    if out_path.exists():
        nerr, nwarn = _log_summary(out_path, log)
    (OUT / (stem + "_nl_run_log.txt")).write_text("\n".join(log) + "\n",
                                                  encoding="utf-8")
    if rc != 0 or nerr != 0:
        print("[FAIL] {} ANSYS exit={} errors={}".format(stem, rc, nerr))
        return False

    files = {k: OUT / (job + s) for k, s in (
        ("disp", "_disp.csv"), ("reac", "_reac.csv"), ("link", "_link.csv"))}
    miss = [str(p) for p in files.values() if not p.exists()]
    if miss:
        print("[FAIL] missing ANSYS outputs: " + str(miss))
        return False
    adisp = parse_ansys_csv_3d(files["disp"])
    areac = parse_ansys_csv_3d(files["reac"])
    alink = parse_ansys_csv_3d(files["link"])
    text, ok = compare_susp(res, adisp, areac, alink, stem=stem,
                            system="EARTH", model=model, coords=coords,
                            eps_range=eps_range)
    # 覆盖通用悬索模板里的体系字样，避免把协作体系写成纯悬索桥。
    text = text.replace("悬索桥成桥态对标", "斜拉-悬索协作体系成桥态对标")
    text = text.replace("(地锚式悬索桥（主缆锚于锚碇，H 传地基）)",
                        "(斜拉-悬索协作 SYSTEM=COOP，地锚式悬索主体)")
    text = text.replace(
        "总判定: PASS —— 地锚式悬索桥成桥态与 ANSYS NLGEOM+LINK180 对标通过",
        "总判定: PASS —— 斜拉-悬索协作体系成桥态与 ANSYS NLGEOM+LINK180 对标通过")
    text = combo_report_text(text, model, coop, meta)
    text += "\n" + cooperative_note(coop, meta)
    (OUT / (stem + "_nl_compare_report.txt")).write_text(text, encoding="utf-8")
    (OUT / (stem + "_nl_manifest.txt")).write_text(
        "\n".join([
            "=" * 80, case_name + "  算例归档", "=" * 80, "",
            "唯一数据源: combo_3d.build_combo_3d(" + repr(cfg) + ")",
            "  SYSTEM=COOP（斜拉-悬索协作），MODE=COMPLETION / METHOD=MINENERGY",
            *((["3B 成桥态自洽目标力: 逐轮写回 {} 轮（见 *_completion_trace.txt）；".format(
                 completion["iterations"]),
                "  初始 Σtarget={:.4f} N -> 终值 {:.4f} N；只改 *CABLE 目标力数字".format(
                    completion["sum_target_initial_N"],
                    completion["sum_target_final_N"])] if completion else [])),
            "FEM: cable_solver.exe 找形 -> [ERECTED]+[U] / [CABLE] L0 / [COOPERATIVE]",
            "ANSYS: BEAM4 + LINK180(tension-only) + NLGEOM + INISTATE",
            "  eps {:.6g}..{:.6g}, {} orient nodes, {} error / {} warning".format(
                eps_range[0], eps_range[1], apdl_info["orient_nodes"], nerr, nwarn),
            ("coop_ok={}（四类残差全命中，成桥态自洽目标力；见 compare_report）"
             if int(coop["coop_ok"]) else
             "coop_ok={}（目标力未对齐，非求解失败；详见 compare_report）").format(
                int(coop["coop_ok"])),
            "",
        ]), encoding="utf-8")
    print("[{}] {} disp {} / link {} / ANSYS warnings {}".format(
        "PASS" if ok else "FAIL", stem, len(adisp), len(alink), nwarn))
    return ok


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--generate-only", action="store_true")
    ap.add_argument("--case", default="CB3D25",
                    help="CB3D25 / CB3D27 / CB3D28 / all（默认 CB3D25）")
    a = ap.parse_args()
    sel = a.case.strip().upper()
    if sel in ("ALL", ""):
        cases = list(CASE_SPECS)
    elif sel in CASE_SPECS:
        cases = [sel]
    else:
        print("未知 case: " + a.case)
        return 2
    ok_all = True
    for case in cases:
        ok = run_case(a.generate_only, case)
        ok_all = ok_all and ok
        print(case + " COMBO CASE " + ("PASSED" if ok else "FAILED"))
    return 0 if ok_all else 1


if __name__ == "__main__":
    sys.exit(main())
