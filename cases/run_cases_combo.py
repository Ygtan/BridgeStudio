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

用法：
    C:\\Users\\user/anaconda3/python.exe cases\\run_cases_combo.py [--generate-only] [--case CB3D25]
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


def cooperative_note(coop: dict, meta: dict) -> str:
    ok = int(coop["coop_ok"])
    return "\n".join([
        "=" * 96,
        "协作体系专属段 [COOPERATIVE]（SYSTEM=COOP）",
        "=" * 96,
        "斜拉索 {} 根（每塔每侧 {} 根）；悬索段占比 {:.0%}；单索面（双索面需内核放行）".format(
            meta["stay_count"], meta["stay_per_side"], meta["susp_fraction"]),
        "恒载竖向分担: 悬索 {:.4f}% / 斜拉 {:.4f}%（分母=索竖向分量合计）".format(
            float(coop["coop_susp_share_pct"]), float(coop["coop_stay_share_pct"])),
        "四类残差: r_main={:.3e} r_stay={:.3e} r_girder={:.3e} r_tower={:.3e}".format(
            float(coop["r_main"]), float(coop["r_stay"]),
            float(coop["r_girder"]), float(coop["r_tower"])),
        "coop_ok={}  {}".format(ok, "四类全命中" if ok else
                               "目标力未与 MINENERGY 成桥平衡索力对齐（非求解失败）"),
        "口径: coop_ok=0 仅表示 r_stay（或 r_girder/r_tower）未命中各自容差；",
        "      索长迭代与共转列式成桥平衡已收敛（见 [LENGTH]/[NEWTON]），",
        "      本算例不把「目标力未对齐」粉饰为「协作收敛」。",
        "分担比例是内核同批索力 / 几何方向余弦的派生量，本算例只读取、不重算；",
        "独立闭式锚定见 verify_combo_cooperative.py。",
        "",
    ])


def run_case(generate_only: bool = False) -> bool:
    OUT = HERE / CASE_NAME
    OUT.mkdir(parents=True, exist_ok=True)
    job = STEM + "_nl_ansys"
    inp_name = STEM + "_nl.inp"

    model, meta = build_combo_3d(**CFG)
    model.lanes = []                     # 静力成桥态对标，不引车道
    (OUT / (STEM + ".model.json")).write_text(
        model.model_dump_json(indent=2), encoding="utf-8")

    res = solve_cable_bridge(model, out_dir=OUT,
                             dat_name=STEM + ".dat", timeout=900)
    if not res["converged"]:
        print("[FAIL] {} cable_solver not converged".format(STEM))
        return False
    cable_txt = (OUT / (STEM + "_cable.txt")).read_text(
        encoding="utf-8", errors="replace")
    coop = read_cooperative(cable_txt)

    coords = design_geometry(res)
    l0 = unstrained_lengths(res)
    eps_range = strain_range(model, coords, l0)
    apdl, apdl_info = spec_nl_to_apdl(
        model, jobname=job, coords=coords, l0=l0, title=TITLE)
    (OUT / inp_name).write_text(apdl, encoding="ascii")
    print("[FEM ] {}  {} nodes / {} elems / {} stay cables; "
          "stay share {:.4f}% coop_ok={}".format(
              STEM, len(model.nodes), len(model.elements), meta["stay_count"],
              float(coop["coop_stay_share_pct"]), int(coop["coop_ok"])))
    print("[GEN ] APDL {} bytes, eps {:.6g}..{:.6g}, {} orient nodes".format(
        len(apdl), eps_range[0], eps_range[1], apdl_info["orient_nodes"]))

    log: list[str] = []
    if generate_only:
        (OUT / (STEM + "_nl_run_log.txt")).write_text("[generate-only]\n",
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
    (OUT / (STEM + "_nl_run_log.txt")).write_text("\n".join(log) + "\n",
                                                  encoding="utf-8")
    if rc != 0 or nerr != 0:
        print("[FAIL] {} ANSYS exit={} errors={}".format(STEM, rc, nerr))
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
    text, ok = compare_susp(res, adisp, areac, alink, stem=STEM,
                            system="EARTH", model=model, coords=coords,
                            eps_range=eps_range)
    # 覆盖通用悬索模板里的体系字样，避免把协作体系写成纯悬索桥。
    text = text.replace("悬索桥成桥态对标", "斜拉-悬索协作体系成桥态对标")
    text = text.replace("(地锚式悬索桥（主缆锚于锚碇，H 传地基）)",
                        "(斜拉-悬索协作 SYSTEM=COOP，地锚式悬索主体)")
    text = text.replace(
        "总判定: PASS —— 地锚式悬索桥成桥态与 ANSYS NLGEOM+LINK180 对标通过",
        "总判定: PASS —— 斜拉-悬索协作体系成桥态与 ANSYS NLGEOM+LINK180 对标通过")
    text += "\n" + cooperative_note(coop, meta)
    (OUT / (STEM + "_nl_compare_report.txt")).write_text(text, encoding="utf-8")
    (OUT / (STEM + "_nl_manifest.txt")).write_text(
        "\n".join([
            "=" * 80, CASE_NAME + "  算例归档", "=" * 80, "",
            "唯一数据源: combo_3d.build_combo_3d(" + repr(CFG) + ")",
            "  SYSTEM=COOP（斜拉-悬索协作），MODE=COMPLETION / METHOD=MINENERGY",
            "FEM: cable_solver.exe 找形 -> [ERECTED]+[U] / [CABLE] L0 / [COOPERATIVE]",
            "ANSYS: BEAM4 + LINK180(tension-only) + NLGEOM + INISTATE",
            "  eps {:.6g}..{:.6g}, {} orient nodes, {} error / {} warning".format(
                eps_range[0], eps_range[1], apdl_info["orient_nodes"], nerr, nwarn),
            "coop_ok={}（目标力未对齐，非求解失败；详见 compare_report）".format(
                int(coop["coop_ok"])),
            "",
        ]), encoding="utf-8")
    print("[{}] {} disp {} / link {} / ANSYS warnings {}".format(
        "PASS" if ok else "FAIL", STEM, len(adisp), len(alink), nwarn))
    return ok


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--generate-only", action="store_true")
    ap.add_argument("--case", default="", help="仅 CB3D25，默认全部")
    a = ap.parse_args()
    if a.case.strip() and a.case.strip().upper() != "CB3D25":
        print("未知 case: " + a.case)
        return 2
    ok = run_case(a.generate_only)
    print("CB3D25 COMBO CASE " + ("PASSED" if ok else "FAILED"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
