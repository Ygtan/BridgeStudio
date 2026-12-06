#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""组合截面分阶段激活：Midas CSCS DB 本体回读 + FEM 等效模型真跑。

口径（不虚报）：

* Midas `/db/CSCS` 以 TYPE=USER + STIFF_USER 写入用户自定义部件刚度，
  GET 回读后逐字段核对 PART/MTYPE/MAT/CSTAGE/AGE/STIFF_USER。
* 回读数据经 `midas_composite_stage` 转成 FEM separate-element 阶段模型；
  同一套数据真跑 FEM 3D 施工阶段，最终位移与 transformed-section 悬臂解析解对拍。
* 本机 Midas `DISPLACEMENTG` / `COMPSECTBEAMFORCE` / `COMPSECTBEAMSTRESS`
  在施工阶段组合截面工况下仍返回空表，故只登记 SKIP 边界；
  **本脚本不宣称 FEM≡Midas 组合截面数值结果**。

证据：``out/midas_composite_stage_result.json``（out/ 被 gitignore，换机重跑）。
"""
from __future__ import annotations

import json
import math
import sys
import uuid
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent
for _p in (ROOT, ROOT / "cases"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from fem_eigen_3d import solve_3d  # noqa: E402
from midas_api_client import MidasAPI  # noqa: E402
from midas_composite_stage import (  # noqa: E402
    SCOPE_NOTE, build_composite_stage_model, convert_midas_composite_stage,
)
from model_spec_3d import (  # noqa: E402
    Boundary3D, ElemTypeDef3D, Element3D, Material3D, ModelSpec3D,
    NodalLoad3D, Node3D, RealConst3D,
)

E_STEEL, E_CONC = 2.0e11, 3.0e10
L1, L2, P = 5.0, 5.0, -1000.0
CHECKS: list[tuple[str, bool, str]] = []
NOTES: list[str] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def close(a: float, b: float, rel: float = 1e-8, abs_: float = 1e-12) -> bool:
    return math.isclose(float(a), float(b), rel_tol=rel, abs_tol=abs_)


def post(api: MidasAPI, path: str, body: dict[str, Any]) -> dict[str, Any]:
    r = api._req("POST", path, body, timeout=180)
    data = r["data"]
    if "error" in data:
        raise RuntimeError(f"{path}: {str(data['error'])[:200]}")
    return data


def cscs_payload() -> dict[str, Any]:
    stiff1 = {
        "AREA": 0.02, "ASY": 0.01, "ASZ": 0.01, "IXX": 0.003,
        "IYY": 0.001, "IZZ": 0.002, "CYP": 0.0, "CYM": 0.0,
        "CZP": 0.7, "CZM": 0.0, "QYB": 0.0, "QZB": 0.0,
        "X1": 0.0, "X2": 0.0, "X3": 0.0, "X4": 0.0,
        "Y1": 0.0, "Y2": 0.0, "Y3": 0.0, "Y4": 0.0, "IW": 0.0,
    }
    stiff2 = dict(stiff1, AREA=0.33, IYY=0.002,
                  CZP=-0.1, CZM=0.0, IZZ=0.002)
    return {"Assign": {"1": {
        "SEC": 1, "ASTAGE": "CS1", "TYPE": "USER", "bTAP": False,
        "vPARTINFO": [
            {"PART": 1, "MTYPE": "ELEM", "MAT": "", "CSTAGE": "", "AGE": 0,
             "PARTINFO_H": 1.4, "PARTINFO_VS": 0, "PARTINFO_M": 0,
             "AREA": 1, "ASY": 1, "ASZ": 1, "IXX": 1, "IYY": 1, "IZZ": 1,
             "WAREA": 1, "IW": 1, "STIFF_USER": stiff1},
            {"PART": 2, "MTYPE": "MATL", "MAT": "2", "CSTAGE": "CS2", "AGE": 3,
             "PARTINFO_H": 0.15, "PARTINFO_VS": 0, "PARTINFO_M": 0,
             "AREA": 1, "ASY": 1, "ASZ": 1, "IXX": 1, "IYY": 1, "IZZ": 1,
             "WAREA": 1, "IW": 1, "STIFF_USER": stiff2},
        ], "OPT_UPDATE_ALL_H": False,
    }}}


def midas_run() -> dict[str, Any]:
    api = MidasAPI(timeout=180)
    tag = uuid.uuid4().hex[:8]
    api._req("POST", "/doc/saveas",
             {"Argument": str(ROOT / "out" / f"composite_prev_{tag}.mcb")},
             timeout=120)
    api._req("POST", "/doc/new", {}, timeout=120)

    post(api, "/db/MATL", {"Assign": {
        "1": {"TYPE": "USER", "NAME": "STEEL",
              "PARAM": [{"P_TYPE": 2, "ELAST": E_STEEL, "POISN": 0.3,
                         "DEN": 7850.0}]},
        "2": {"TYPE": "USER", "NAME": "CONC",
              "PARAM": [{"P_TYPE": 2, "ELAST": E_CONC, "POISN": 0.2,
                         "DEN": 2500.0}]},
    }})
    post(api, "/db/SECT", {"Assign": {"1": {
        "SECTTYPE": "COMPOSITE", "SECT_NAME": "COMP_STEEL_I",
        "SECT_BEFORE": {
            "OFFSET_PT": "CC", "OFFSET_CENTER": 0, "USER_OFFSET_REF": 0,
            "HORZ_OFFSET_OPT": 0, "USERDEF_OFFSET_YI": 0,
            "VERT_OFFSET_OPT": 0, "USERDEF_OFFSET_ZI": 0,
            "USE_SHEAR_DEFORM": True, "USE_WARPING_EFFECT": False,
            "SHAPE": "I", "SECT_I": {"vSIZE": [0.9, 0.018, 1.4, 0.025, 0.8, 0.02]},
            "MATL_ELAST": E_STEEL, "MATL_DENS": 7850.0,
            "MATL_POIS_S": 0.3, "MATL_POIS_C": 0.2, "MATL_THERMAL": 1.2,
            "USE_MULTI_ELAST": True, "LONGTERM_ESEC": 1.0,
            "SHRINK_ESEC": 1.0,
        },
        "SECT_AFTER": {"SLAB": [2.2, 0.15, 0.1]},
    }}})
    post(api, "/db/NODE", {"Assign": {
        "1": {"X": 0.0, "Y": 0.0, "Z": 0.0},
        "2": {"X": L1, "Y": 0.0, "Z": 0.0},
        "3": {"X": L1 + L2, "Y": 0.0, "Z": 0.0},
    }})
    post(api, "/db/ELEM", {"Assign": {
        "1": {"TYPE": "BEAM", "MATL": 1, "SECT": 1,
              "NODE": [1, 2], "ANGLE": 0.0},
        "2": {"TYPE": "BEAM", "MATL": 1, "SECT": 1,
              "NODE": [2, 3], "ANGLE": 0.0},
    }})
    post(api, "/db/GRUP", {"Assign": {
        "1": {"NAME": "SG1", "P_TYPE": 0, "N_LIST": [1, 2], "E_LIST": [1]},
        "2": {"NAME": "SG2", "P_TYPE": 0, "N_LIST": [3], "E_LIST": [2]},
    }})
    post(api, "/db/BNGR", {"Assign": {"1": {"NAME": "BG1", "AUTOTYPE": 0}}})
    post(api, "/db/CONS", {"Assign": {"1": {"ITEMS": [
        {"ID": 1, "GROUP_NAME": "BG1", "CONSTRAINT": "1111111"}]}}})
    post(api, "/db/STLD", {"Assign": {
        "1": {"NAME": "P1", "TYPE": "D", "DESC": "composite stage P"}}})
    post(api, "/db/LDGR", {"Assign": {"1": {"NAME": "LG1"}}})
    post(api, "/db/CNLD", {"Assign": {"3": {"ITEMS": [
        {"ID": 1, "LCNAME": "P1", "GROUP_NAME": "LG1", "FZ": P}]}}})
    post(api, "/db/STCT", {"Assign": {"1": {
        "bLAST_FINAL": True, "iINC_NLA": 0, "iNLA_TYPE": 1, "bINC_TDE": False}}})
    post(api, "/db/STAG", {"Assign": {
        "1": {"NAME": "CS1", "DURATION": 1.0, "bSV_RSLT": True,
              "ACT_ELEM": [{"GRUP_NAME": "SG1", "AGE": 0.0}],
              "ACT_BNGR": [{"BNGR_NAME": "BG1", "POS": "ORIGINAL"}]},
        "2": {"NAME": "CS2", "DURATION": 1.0, "bSV_RSLT": True,
              "ACT_ELEM": [{"GRUP_NAME": "SG2", "AGE": 0.0}],
              "ACT_LOAD": [{"LOAD_NAME": "LG1", "DAY": "FIRST"}]},
    }})
    post(api, "/db/CSCS", cscs_payload())

    mcb = ROOT / "out" / "midas_composite_stage_live.mcb"
    post(api, "/doc/saveas", {"Argument": str(mcb)})
    anal = api._req("POST", "/doc/anal", {}, timeout=300)["data"]

    cscs = api._req("GET", "/db/CSCS", timeout=180)["data"]
    stag = api._req("GET", "/db/STAG", timeout=180)["data"]
    result_tables: dict[str, Any] = {}
    for ttype in ("DISPLACEMENTG", "COMPSECTBEAMFORCE", "COMPSECTBEAMSTRESS"):
        arg = {"TABLE_NAME": "cmp", "TABLE_TYPE": ttype,
               "LOAD_CASE_NAMES": ["P1(ST)"],
               "STYLES": {"FORMAT": "Scientific", "PLACE": 12},
               "COMPONENTS": ["Node", "DX", "DY", "DZ", "RX", "RY", "RZ"],
               "UNIT": {"DIST": "M", "FORCE": "N"}}
        rr = api._req("POST", "/post/table", {"Argument": arg}, timeout=180)
        result_tables[ttype] = rr["data"]
    return {"mcb": str(mcb), "anal": anal, "cscs": cscs, "stag": stag,
            "result_tables": result_tables, "sent": cscs_payload()}


def fem_run(conv: Any) -> dict[str, Any]:
    base = ModelSpec3D(
        title="组合截面阶段等效悬臂",
        nodes=[Node3D(id=1, x=0, y=0, z=0),
               Node3D(id=2, x=L1, y=0, z=0),
               Node3D(id=3, x=L1 + L2, y=0, z=0)],
        materials=[Material3D(id=1, E=E_STEEL)],
        reals=[RealConst3D(id=1, A=0.02, IY=0.001, IZ=0.002, J=0.003,
                           G=E_STEEL / 2.6)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2),
                  Element3D(id=2, etype=1, n1=2, n2=3)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
    )
    base_dat = base.to_dat()
    model = build_composite_stage_model(
        base, conv, element_map={1: [1, 2]},
        loads_by_stage=[[], [NodalLoad3D(node=3, dof=3, value=P)]],
        title="Midas CSCS 组合截面阶段等效")
    dat = model.to_dat()
    out = ROOT / "out" / "composite_stage_fem_live"
    out.mkdir(exist_ok=True)
    r = solve_3d(model, out_dir=str(out), dat_name="composite_stage.dat")
    st2 = next(s for s in conv.states if s.stage_index == 2)
    expected = P * (L1 + L2) ** 3 / (3.0 * st2.E_ref * st2.IY)
    return {"base_dat": base_dat, "dat": dat, "model": model,
            "final_dz3": float(r["final_disp"][(3, 3)]),
            "expected_dz3": float(expected)}


def table_has_data(data: Any) -> bool:
    if not isinstance(data, dict):
        return False
    if "error" in data:
        return False
    for v in data.values():
        if isinstance(v, dict) and "DATA" in v and v["DATA"]:
            return True
    return False


def main() -> int:
    midas = midas_run()
    sent = midas["sent"]["Assign"]["1"]
    got = (midas["cscs"].get("CSCS") or {}).get("1") or {}
    check("Midas 分析命令返回 complete",
          "complete" in str(midas["anal"]).lower(), str(midas["anal"])[:120])
    check("CSCS 本体可回读", bool(got), f"keys={list(got)[:8]}")
    check("CSCS SEC/ASTAGE/TYPE 原样回读",
          int(got.get("SEC", -1)) == int(sent["SEC"])
          and got.get("ASTAGE") == sent["ASTAGE"]
          and got.get("TYPE") == sent["TYPE"])
    gp = got.get("vPARTINFO", [])
    sp = sent["vPARTINFO"]
    check("CSCS 部件数一致", len(gp) == len(sp), f"{len(gp)} vs {len(sp)}")
    meta_ok = True
    stiff_ok = True
    for g, s in zip(gp, sp):
        for key in ("PART", "MTYPE", "MAT", "CSTAGE", "AGE"):
            meta_ok = meta_ok and (g.get(key) == s.get(key))
        gs = g.get("STIFF_USER") or {}
        ss = s["STIFF_USER"]
        for key, val in ss.items():
            stiff_ok = stiff_ok and close(gs.get(key, float("nan")), val,
                                          rel=1e-12, abs_=1e-15)
    check("CSCS 部件元数据原样回读", meta_ok)
    check("CSCS STIFF_USER 原样回读", stiff_ok)

    stag_recs = (midas["stag"].get("STAG") or {})
    names = [v.get("NAME") for k, v in sorted(
        stag_recs.items(), key=lambda kv: int(kv[0])) if isinstance(v, dict)]
    check("STAG 阶段名原样回读", names == ["CS1", "CS2"], str(names))

    conv = convert_midas_composite_stage(
        midas["cscs"], midas["stag"],
        element_E=E_STEEL, material_E={2: E_CONC})
    check("阶段数=2", len(conv.stage_names) == 2, str(conv.stage_names))
    s1 = next((s for s in conv.states if s.stage_index == 1), None)
    s2 = next((s for s in conv.states if s.stage_index == 2), None)
    check("CS1 只激活钢梁部件", bool(s1 and s1.active_parts == [1]),
          str(s1.active_parts if s1 else None))
    check("CS2 钢梁+混凝土板均激活", bool(s2 and s2.active_parts == [1, 2]),
          str(s2.active_parts if s2 else None))
    check("CS1 换算 A/Iy 等于钢梁部件",
          bool(s1 and close(s1.A, 0.02) and close(s1.IY, 0.001)),
          f"A={s1.A if s1 else '-'} IY={s1.IY if s1 else '-'}")
    expected_A2 = 0.02 + (E_CONC / E_STEEL) * 0.33
    check("CS2 换算 A 等于 E 加权面积",
          bool(s2 and close(s2.A, expected_A2)),
          f"{s2.A if s2 else '-'} vs {expected_A2}")

    fem = fem_run(conv)
    check("base 模型未被转换污染",
          fem["base_dat"] == ModelSpec3D(
              title="组合截面阶段等效悬臂",
              nodes=[Node3D(id=1, x=0, y=0, z=0),
                     Node3D(id=2, x=L1, y=0, z=0),
                     Node3D(id=3, x=L1 + L2, y=0, z=0)],
              materials=[Material3D(id=1, E=E_STEEL)],
              reals=[RealConst3D(id=1, A=0.02, IY=0.001, IZ=0.002, J=0.003,
                                 G=E_STEEL / 2.6)],
              etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
              elements=[Element3D(id=1, etype=1, n1=1, n2=2),
                        Element3D(id=2, etype=1, n1=2, n2=3)],
              boundaries=[Boundary3D(node=1, dofs=(1, 6))]).to_dat())
    check("FEM 模型有阶段切换",
          "*STAGE" in fem["dat"] and "ACTIVE=3,4" in fem["dat"]
          and "ACTIVE=5,6" in fem["dat"])
    check("FEM 阶段末位移=换算截面悬臂解析",
          close(fem["final_dz3"], fem["expected_dz3"], rel=1e-6),
          f"{fem['final_dz3']:.9g} vs {fem['expected_dz3']:.9g}")

    readable = {k: table_has_data(v)
                for k, v in midas["result_tables"].items()}
    if any(readable.values()):
        check("Midas 组合截面结果表可读", True, str(readable))
    else:
        NOTES.append("Midas 组合截面结果表为空，SKIP 数值结果对拍；"
                     "本脚本只认 CSCS DB 本体回读 + FEM 换算截面真跑。")

    evidence = {
        "scope": "Midas CSCS DB roundtrip + FEM transformed-section stage run",
        "not_claiming": "FEM equals Midas composite-section numerical results",
        "sent": sent,
        "got_cscs": got,
        "got_stag": stag_recs,
        "states": [s.model_dump() for s in conv.states],
        "result_tables_readable": readable,
        "result_tables": midas["result_tables"],
        "fem_final_dz3": fem["final_dz3"],
        "fem_expected_dz3": fem["expected_dz3"],
        "notes": NOTES,
        "scope_note": SCOPE_NOTE,
    }
    out = ROOT / "out" / "midas_composite_stage_result.json"
    out.parent.mkdir(exist_ok=True)
    out.write_text(json.dumps(evidence, ensure_ascii=False, indent=2),
                   encoding="utf-8")

    passed = sum(1 for _, ok, _ in CHECKS if ok)
    for name, ok, detail in CHECKS:
        print(("PASS " if ok else "FAIL ") + name + (f" — {detail}" if detail else ""))
    for note in NOTES:
        print("SKIP " + note)
    print(f"§48: {passed}/{len(CHECKS)} DB LIVE + FEM 真跑，结果表边界 SKIP 不虚报")
    return 0 if passed == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
