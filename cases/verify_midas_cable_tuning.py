#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""守卫：Midas PTNS/ULFC → FEM 目标索力的口径转换、零污染与真跑。"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
for p in (ROOT, HERE):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import midas_cable_tuning as mc  # noqa: E402
from fem_eigen_3d import fem_eigen_3d_available, solve_3d  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def close(a: float, b: float, *, atol: float = 1e-9, rtol: float = 1e-9) -> bool:
    return math.isclose(float(a), float(b), abs_tol=atol, rel_tol=rtol)


def ptns_payload(**over: Any) -> dict[str, Any]:
    rec: dict[str, Any] = {"ID": 1, "LCNAME": "PRET", "TENSION": 120.0}
    rec.update(over)
    return {"PTNS": {"1": {"ITEMS": [rec]}}}


def ulfc_payload(**over: Any) -> dict[str, Any]:
    rec: dict[str, Any] = {
        "NAME": "C1-TARGET", "TYPE": "TRUSS", "OBJ_ID": 1,
        "POINT": 0, "COMP": 0, "EQ": True, "bVALUE": True,
        "VALUE": 100.0, "OtherObject": 0,
    }
    rec.update(over)
    return {"ULFC": {"1": rec}}


def convert(ptns: dict[str, Any] | None = None,
            ulfc: dict[str, Any] | None = None, **kwargs: Any):
    kw = {"force_scale_to_N": 1000.0}
    kw.update(kwargs)
    return mc.convert_midas_cable_tuning(
        ptns if ptns is not None else ptns_payload(),
        ulfc if ulfc is not None else ulfc_payload(), **kw)


def main() -> int:
    # 1. 端点与单位表（Midas 官方 schema）
    check("PTNS/ULFC 端点", mc.CABLE_TUNING_ENDPOINTS == {
        "pretension": "/db/PTNS", "constraints": "/db/ULFC"})
    check("显式单位表", close(mc.FORCE_UNITS_TO_N["KN"], 1000.0)
          and close(mc.FORCE_UNITS_TO_N["TONF"], 9806.65)
          and close(mc.FORCE_UNITS_TO_N["N"], 1.0))

    # 2. 正例：TRUSS 等式力约束 → FEM 目标索力
    conv = convert(force_unit="KN", element_map={1: 1})
    check("正例转换无拒绝", conv.issues == [] and conv.unsupported == [],
          f"issues={conv.issues}")
    check("PTNS 基线 (N)", close(conv.baseline_tensions_N.get(1, 0.0), 120000.0),
          str(conv.baseline_tensions_N))
    check("ULFC 目标 (N)", close(conv.target_tensions_N.get(1, 0.0), 100000.0),
          str(conv.target_tensions_N))
    check("显式映射模式", conv.element_map_mode == "explicit")
    check("恒等映射写明", convert(force_unit="KN").element_map_mode == "identity")
    mapped = convert(force_unit="KN", element_map={1: 7})
    check("单元映射生效", list(mapped.target_tensions_N) == [7],
          str(mapped.target_tensions_N))

    # 3. 单位换算：TONF 不按 kN 混算
    tonf = convert(force_unit="TONF",
                   force_scale_to_N=mc.FORCE_UNITS_TO_N["TONF"])
    check("TONF 显式换算", close(tonf.target_tensions_N.get(1, 0.0), 980665.0),
          f"{tonf.target_tensions_N.get(1, 0.0):g} N")

    # 4. 荷载工况过滤：不隐式选一条
    filtered = convert(force_unit="KN", only_load_cases={"OTHER"})
    check("工况过滤后无基线", filtered.baseline_tensions_N == {},
          str(filtered.baseline_tensions_N))

    # 5. 负例：重复、非 TRUSS、不等式、引用其他构件、非法 COMP/VALUE
    dup_ptns = {"PTNS": {"1": {"ITEMS": [
        {"ID": 1, "LCNAME": "PRET", "TENSION": 120.0},
        {"ID": 2, "LCNAME": "OTHER", "TENSION": 130.0},
    ]}}}
    p = convert(ptns=dup_ptns, force_unit="KN")
    check("负例 多条 PTNS 拒绝", bool(p.issues) and p.baseline_tensions_N == {},
          str(p.issues)[:140])

    dup_ulfc = {"ULFC": {
        "1": dict(ulfc_payload()["ULFC"]["1"]),
        "2": dict(ulfc_payload(NAME="C2")["ULFC"]["1"]),
    }}
    u = convert(ulfc=dup_ulfc, force_unit="KN")
    check("负例 多条目标拒绝", bool(u.issues) and u.target_tensions_N == {},
          str(u.issues)[:140])

    for kind in ("BEAM", "DISP", "REAC"):
        r = convert(ulfc=ulfc_payload(TYPE=kind), force_unit="KN")
        check(f"负例 {kind} 只登记不求解",
              r.target_tensions_N == {} and len(r.unsupported) == 1
              and bool(r.warnings), str(r.unsupported)[:120])
    ineq = convert(ulfc=ulfc_payload(EQ=False, bVALUE=False,
                                     bUB=True, UB_VALUE=110.0), force_unit="KN")
    check("负例 不等式只登记", ineq.target_tensions_N == {}
          and len(ineq.unsupported) == 1, str(ineq.unsupported)[:120])
    other = convert(ulfc=ulfc_payload(OtherObject=2), force_unit="KN")
    check("负例 引用其他构件只登记", other.target_tensions_N == {}
          and len(other.unsupported) == 1, str(other.unsupported)[:120])
    comp_bad = convert(ulfc=ulfc_payload(COMP=2), force_unit="KN")
    check("负例 COMP 非法", bool(comp_bad.issues) and comp_bad.target_tensions_N == {},
          str(comp_bad.issues)[:120])
    no_value = convert(ulfc=ulfc_payload(bVALUE=False), force_unit="KN")
    check("负例 缺 VALUE", no_value.target_tensions_N == {}
          and len(no_value.unsupported) == 1, str(no_value.unsupported)[:120])
    nonpos = convert(ulfc=ulfc_payload(VALUE=-1.0), force_unit="KN")
    check("负例 目标索力非正", bool(nonpos.issues) and nonpos.target_tensions_N == {},
          str(nonpos.issues)[:120])
    no_lc = convert(ptns=ptns_payload(LCNAME=""), force_unit="KN")
    check("负例 缺 LCNAME", bool(no_lc.issues) and no_lc.baseline_tensions_N == {},
          str(no_lc.issues)[:120])
    empty_ptns = convert(ptns={"PTNS": {}}, force_unit="KN")
    check("负例 空 PTNS", bool(empty_ptns.issues))
    empty_ulfc = convert(ulfc={"ULFC": {}}, force_unit="KN")
    check("负例 空 ULFC", bool(empty_ulfc.issues) and empty_ulfc.target_tensions_N == {})

    bad_scale = False
    try:
        convert(force_scale_to_N=0.0)
    except ValueError:
        bad_scale = True
    check("负例 力单位非正硬报错", bad_scale)

    # 6. 结果表同源、阶段落位、冲突拒绝
    tabs = conv.tables()
    row = tabs["cable_tuning_baseline_table"]["rows"][0]
    check("表与转换同源", close(float(row[3]), 120000.0)
          and close(float(row[4]), 100000.0)
          and len(tabs["cable_tuning_constraint_table"]["rows"]) == 1,
          str(row))
    model = mc.build_target_tension_stage_model(100000.0)
    before_dat = model.to_dat()
    after_conversion = convert(force_unit="KN", element_map={1: 1})
    check("零污染：转换本身不改 .dat", model.to_dat() == before_dat
          and after_conversion.target_tensions_N == {1: 100000.0})
    stage = model.stages[0]
    written = after_conversion.apply_to_stage(stage)
    check("目标写入阶段", written == 1 and close(stage.tensions[1], 100000.0))
    stage.tensions[1] = 123456.0
    conflict = False
    try:
        conv.apply_to_stage(stage)
    except ValueError:
        conflict = True
    check("负例 阶段索力冲突硬报错", conflict)

    # 7. FEM 真跑（内核缺失 SKIP，不虚报）
    if fem_eigen_3d_available():
        live_model = mc.build_target_tension_stage_model(100000.0)
        live_conv = convert(force_unit="KN", element_map={1: 1})
        live_conv.apply_to_stage(live_model.stages[0])
        out_dir = ROOT / "out" / "verify_cable_tuning_fem"
        out_dir.mkdir(parents=True, exist_ok=True)
        dat = out_dir / "cable_tuning.dat"
        res = solve_3d(live_model, out_dir=str(out_dir), dat_name=dat.name)
        solved = res.get("stage_cables", {}).get((1, 1), {})
        check("FEM .dat 写 TENSION=", "TENSION=1:100000" in dat.read_text(encoding="utf-8"))
        check("FEM 真跑命中目标", close(float(solved.get("T", 0.0)), 100000.0,
                                    atol=1e-6, rtol=1e-12),
              f"T={solved.get('T', 0.0):g}")
    else:
        check("FEM 真跑缺席（跳过）", True, "SKIP")

    # 8. §49 Midas LIVE 证据（缺失 SKIP 不虚报）
    ev = ROOT / "out" / "midas_cable_tuning_result.json"
    if ev.is_file():
        d = json.loads(ev.read_text(encoding="utf-8"))
        if d.get("status") == "LIVE":
            check("§49 Midas 本体 LIVE", d["summary"]["failed"] == [],
                  f"{d['summary']['pass']}/{d['summary']['total']}")
            check("§49 LIVE 与离线同源",
                  close(float(d["converted"]["target_tensions_N"]["1"]), 980665.0),
                  str(d.get("force_unit")))
            check("§49 结果表边界登记",
                  "trussforce" in (d.get("result_table_boundary") or {}),
                  str(d.get("result_table_boundary", {}))[:120])
        else:
            check("§49 证据非 LIVE（跳过）", True, str(d.get("status")))
    else:
        check("§49 证据缺席（跳过）", True)

    ok = sum(1 for _, good, _ in CHECKS if good)
    for name, good, detail in CHECKS:
        print(f"{'PASS' if good else 'FAIL'} {name}" + (f"  {detail}" if detail else ""))
    print(f"verify_midas_cable_tuning: {ok}/{len(CHECKS)}")
    return 0 if ok == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
