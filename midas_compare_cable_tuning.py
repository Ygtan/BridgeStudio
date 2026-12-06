#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""索力调整 / 未知荷载系数的 Midas 本体数据回读与 FEM 目标索力对拍。

用 Midas API 写最小 TRUSS + PTNS + ULFC 模型，GET 回读真实 payload，
再用 :mod:`midas_cable_tuning` 转成 FEM ``Stage3D.tensions``，调用内核
真跑，验证成桥阶段索力精确命中 ULFC 给出的目标值。

边界：这是 **DB 本体数据对拍 + FEM 目标索力真跑**。Midas 未知荷载系数
优化结果/索力调谐结果表在本机 API 不可读，不宣称 FEM≡Midas 优化结果。

通道不可用时 SKIP，不虚报。
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import uuid
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent
for p in (ROOT, ROOT / "cases"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from midas_api_client import MidasAPI  # noqa: E402
from midas_cable_tuning import (  # noqa: E402
    CABLE_TUNING_ENDPOINTS, FORCE_UNITS_TO_N, SCOPE_NOTE,
    build_target_tension_stage_model, convert_midas_cable_tuning)
from fem_eigen_3d import solve_3d  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []

BASELINE_TONF = 120.0
TARGET_TONF = 100.0


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def close(a: float, b: float, *, atol: float = 1e-9, rtol: float = 1e-9) -> bool:
    return math.isclose(float(a), float(b), abs_tol=atol, rel_tol=rtol)


def payloads() -> list[tuple[str, dict[str, Any]]]:
    return [
        ("/db/MATL", {"Assign": {"1": {
            "TYPE": "USER", "NAME": "STEEL",
            "PARAM": [{"P_TYPE": 2, "ELAST": 2.0e11,
                       "POISN": 0.3, "DEN": 7850.0}]}}}),
        ("/db/SECT", {"Assign": {"1": {
            "SECTTYPE": "VALUE", "SECT_NAME": "CBL", "CALC_OPT": False,
            "SECT_BEFORE": {
                "OFFSET_PT": "CC", "SHAPE": "SB",
                "USE_SHEAR_DEFORM": False, "USE_WARPING_EFFECT": False,
                "SECT_I": {"vSIZE": [1.0, 1.0, 0, 0, 0, 0, 0, 0],
                           "BUILT_FLAG": 0,
                           "STIFF": {"AREA": 0.01, "RXX": 1e-6,
                                     "RYY": 1e-6, "RZZ": 1e-6}}}}}}),
        ("/db/NODE", {"Assign": {
            "1": {"X": 0.0, "Y": 0.0, "Z": 0.0},
            "2": {"X": 10.0, "Y": 0.0, "Z": 0.0}}}),
        ("/db/ELEM", {"Assign": {"1": {
            "TYPE": "TRUSS", "MATL": 1, "SECT": 1,
            "NODE": [1, 2], "ANGLE": 0.0}}}),
        ("/db/BNGR", {"Assign": {"1": {"NAME": "BG1", "AUTOTYPE": 0}}}),
        ("/db/CONS", {"Assign": {
            "1": {"ITEMS": [{"ID": 1, "GROUP_NAME": "BG1",
                             "CONSTRAINT": "1111111"}]},
            "2": {"ITEMS": [{"ID": 2, "GROUP_NAME": "BG1",
                             "CONSTRAINT": "1111111"}]}}}),
        ("/db/STLD", {"Assign": {"1": {
            "NAME": "PRET", "TYPE": "PS", "DESC": "pretension"}}}),
        (CABLE_TUNING_ENDPOINTS["pretension"], {"Assign": {"1": {
            "ITEMS": [{"ID": 1, "LCNAME": "PRET", "TENSION": BASELINE_TONF}]}}}),
        (CABLE_TUNING_ENDPOINTS["constraints"], {"Assign": {"1": {
            "NAME": "C1-TARGET", "TYPE": "TRUSS", "OBJ_ID": 1,
            "POINT": 0, "COMP": 0, "EQ": True, "bVALUE": True,
            "VALUE": TARGET_TONF, "OtherObject": 0}}}),
    ]


def _post(api: MidasAPI, path: str, body: dict[str, Any]) -> tuple[int, Any]:
    r = api._req("POST", path, body, timeout=120)
    return int(r["status"]), r["data"]


def _probe_result_table(api: MidasAPI) -> dict[str, Any]:
    """只登记 Midas 本机结果表可读边界，不作为 PASS 条件。"""
    out: dict[str, Any] = {"anal": "", "trussforce": ""}
    try:
        r = api._req("POST", "/doc/anal", {}, timeout=300)
        out["anal"] = str(r["data"])[:200]
        arg = {"TABLE_NAME": "cmp", "TABLE_TYPE": "TRUSSFORCE",
               "LOAD_CASE_NAMES": ["PRET"],
               "STYLES": {"FORMAT": "Scientific", "PLACE": 12},
               "COMPONENTS": ["Elem", "Load", "Part", "Force"],
               "UNIT": {"DIST": "M", "FORCE": "N"}}
        rr = api._req("POST", "/post/table", {"Argument": arg}, timeout=180)
        out["trussforce"] = json.dumps(rr["data"], ensure_ascii=False)[:300]
    except Exception as exc:  # noqa: BLE001
        out["trussforce"] = f"{type(exc).__name__}: {exc}"[:200]
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "out" / "midas_cable_tuning_result.json"))
    args = ap.parse_args()
    api = MidasAPI(timeout=120)
    result: dict[str, Any] = {
        "scope": "索力调整 / 未知荷载系数 Midas 本体 payload 回读 + FEM 目标索力真跑",
        "boundary": SCOPE_NOTE,
        "endpoints": CABLE_TUNING_ENDPOINTS,
        "baseline_Midas_force": BASELINE_TONF,
        "target_Midas_force": TARGET_TONF,
    }
    try:
        api._req("POST", "/doc/saveas",
                 {"Argument": str(ROOT / "out" / f"cable_tune_before_{uuid.uuid4().hex[:8]}.mcb")},
                 timeout=60)
        r_new = api._req("POST", "/doc/new", {}, timeout=60)
        if "error" in r_new["data"]:
            raise RuntimeError("Midas /doc/new 不可用")
        for path, body in payloads():
            st, data = _post(api, path, body)
            if st >= 400 or "error" in data:
                raise RuntimeError(f"POST {path}: {str(data)[:200]}")
        raw: dict[str, Any] = {}
        for name, path in CABLE_TUNING_ENDPOINTS.items():
            rr = api._req("GET", path, timeout=120)
            if rr["status"] >= 400 or "error" in rr["data"]:
                raise RuntimeError(f"GET {path}: {str(rr['data'])[:200]}")
            raw[name] = rr["data"]
        unit_r = api._req("GET", "/db/UNIT", timeout=60)
        unit_data = unit_r["data"].get("UNIT", {}) if isinstance(unit_r["data"], dict) else {}
        force_unit = str(unit_data.get("1", {}).get("FORCE", "")).upper()
        if force_unit not in FORCE_UNITS_TO_N:
            raise RuntimeError(f"Midas 力单位 {force_unit!r} 没有显式换算，拒绝猜测")
        scale = FORCE_UNITS_TO_N[force_unit]
        raw["unit"] = unit_r["data"]
        mcb = ROOT / "out" / "midas_cable_tuning_live.mcb"
        api._req("POST", "/doc/saveas", {"Argument": str(mcb)}, timeout=60)
    except Exception as exc:  # noqa: BLE001
        result.update({
            "status": "SKIP",
            "reason": f"{type(exc).__name__}: {exc}"[:300],
            "summary": {"pass": 0, "total": 0},
        })
        Path(args.out).parent.mkdir(parents=True, exist_ok=True)
        Path(args.out).write_text(json.dumps(result, ensure_ascii=False, indent=2),
                                  encoding="utf-8")
        print(f"SKIP §49: {result['reason']}")
        return 0

    conv = convert_midas_cable_tuning(
        raw["pretension"], raw["constraints"],
        force_scale_to_N=scale, force_unit=force_unit,
        element_map={1: 1}, only_load_cases={"PRET"})

    raw_ptns = (raw["pretension"].get("PTNS") or {}).get("1", {}).get("ITEMS", [])
    raw_ulfc = (raw["constraints"].get("ULFC") or {}).get("1", {})
    check("PTNS/ULFC 本体回读非空",
          bool(raw_ptns) and bool(raw_ulfc), str(raw_ulfc)[:160])
    check("PTNS 基线来自 Midas",
          len(raw_ptns) == 1
          and str(raw_ptns[0].get("LCNAME", "")) == "PRET"
          and close(float(raw_ptns[0].get("TENSION", -1)), BASELINE_TONF),
          str(raw_ptns)[:180])
    check("ULFC 是 TRUSS 等式值约束",
          str(raw_ulfc.get("TYPE", "")).upper() == "TRUSS"
          and bool(raw_ulfc.get("EQ")) and bool(raw_ulfc.get("bVALUE"))
          and int(raw_ulfc.get("COMP", -1)) == 0
          and close(float(raw_ulfc.get("VALUE", -1)), TARGET_TONF),
          str(raw_ulfc)[:240])
    check("力单位显式换算", close(scale, FORCE_UNITS_TO_N[force_unit]),
          f"{force_unit}=>{scale:g}")
    check("转换无拒绝项", conv.issues == [], str(conv.issues)[:200])
    check("无未登记约束", conv.unsupported == [], str(conv.unsupported)[:200])
    check("基线索力来自 PTNS",
          close(conv.baseline_tensions_N.get(1, 0.0), BASELINE_TONF * scale),
          f"{conv.baseline_tensions_N.get(1, 0.0):g} N")
    target = conv.target_tensions_N.get(1, 0.0)
    check("目标索力来自 ULFC", close(target, TARGET_TONF * scale),
          f"{target:g} N")
    check("目标不等于张拉基线", target > 0.0 and not close(target, BASELINE_TONF * scale),
          f"target={target:g}, baseline={BASELINE_TONF * scale:g}")
    tabs = conv.tables()
    check("结果表与转换同源",
          len(tabs["cable_tuning_baseline_table"]["rows"]) == 1
          and close(float(tabs["cable_tuning_baseline_table"]["rows"][0][4]), target)
          and len(tabs["cable_tuning_constraint_table"]["rows"]) == 1,
          str(tabs["cable_tuning_baseline_table"]["rows"])[:180])

    model = build_target_tension_stage_model(target)
    stage = model.stages[0]
    written = conv.apply_to_stage(stage)
    check("目标索力写入 FEM 阶段", written == 1
          and close(stage.tensions.get(1, 0.0), target),
          f"written={written}")
    out_dir = ROOT / "out" / "midas_cable_tuning_live_fem"
    out_dir.mkdir(parents=True, exist_ok=True)
    dat = out_dir / "cable_tuning.dat"
    fem = solve_3d(model, out_dir=str(out_dir), dat_name=dat.name)
    check(".dat 写 TENSION=", f"TENSION=1:{target:.10g}" in dat.read_text(encoding="utf-8"),
          f"{dat.name}")
    solved = fem.get("stage_cables", {}).get((1, 1), {})
    check("FEM 成桥索力命中目标",
          close(float(solved.get("T", 0.0)), target, atol=1e-6, rtol=1e-12),
          f"T={solved.get('T', 0.0):g} target={target:g}")
    check("FEM 索力偏差为零", close(float(solved.get("dev", -1.0)), 0.0, atol=1e-12),
          f"dev={solved.get('dev')}")

    result_table = _probe_result_table(api)
    result.update({
        "status": "LIVE",
        "raw": raw,
        "force_unit": force_unit,
        "force_scale_to_N": scale,
        "converted": conv.as_dict(),
        "tables": tabs,
        "fem_solved": solved,
        "result_table_boundary": result_table,
        "checks": [{"name": n, "ok": ok, "detail": det} for n, ok, det in CHECKS],
        "summary": {"pass": sum(1 for _, ok, _ in CHECKS if ok),
                    "total": len(CHECKS),
                    "failed": [n for n, ok, _ in CHECKS if not ok]},
    })
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    Path(args.out).write_text(json.dumps(result, ensure_ascii=False, indent=2),
                              encoding="utf-8")
    for name, ok, det in CHECKS:
        print(f"{'PASS' if ok else 'FAIL'} {name}" + (f"  {det}" if det else ""))
    print(f"§49: {result['summary']['pass']}/{len(CHECKS)}")
    return 0 if result["summary"]["pass"] == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
