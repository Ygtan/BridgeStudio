#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Midas 原生荷载组合表 ``/db/LCOM-GEN`` 在线逐值对拍（不注册 CI）。

与 ``verify_midas_design_combination.py``（Midas 侧用等效组合节点荷载工况）
不同，本脚本在 Midas 侧只建 ``DL`` / ``LL`` 两个静力工况，再用官方
``/db/LCOM-GEN`` 建**原生组合表** ULU=1.2DL+1.4LL、ULF=DL+1.4LL、FREQ=DL+0.7LL，
一次 ``/doc/anal`` 后用 ``/post/table`` 读组合工况的位移/反力/梁端内力，
与 BridgeStudio 按 ``midas_native_combination`` 同系数真跑的 FEM 解逐值比对。

NX 2026 实测口径（坑清单）：
- 旧端点 ``/db/LCOM`` 返回 404；General 组合表为 ``/db/LCOM-GEN``，
  POST 请求体顶层为 ``Assign``，GET 按编号 ``/db/LCOM-GEN/<NO>`` 回读，
  返回体顶层为 ``LCOM-GEN``；
- General 组合结果表查询键为 ``ULU(CB)`` / ``ULF(CB)`` / ``FREQ(CB)``。

边界（如实）：
- 汽车活载 Q 仍是一个固定布置状态的等效节点力，非 Midas 原生移动荷载包络；
- 未连接 Midas 时返回退出码 2（BLOCKED），绝不写成 PASS。
"""
from __future__ import annotations

import json
import pathlib
import sys
from typing import Any

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts" / "verify"))  # verify_* 已迁入 scripts/verify（2026-12-28）
sys.path.insert(0, str(ROOT / "cases"))

import midas_native_combination as mnc  # noqa: E402
import verify_midas_design_combination as vdc  # noqa: E402

CASES = vdc.CASES
COMB_NAMES = ("ULU", "ULF", "FREQ")


def _write_midas_base_loads(api, case: str, g, q):
    """只建 DL/LL 两个静力工况与按节点合并的 CNLD（坑清单 §2）。"""
    api._req("DELETE", "/db/STLD", {}, timeout=60)
    api._req("DELETE", "/db/CNLD", {}, timeout=60)
    api._req("DELETE", mnc.LCOM_ENDPOINT, {}, timeout=60)
    r = api.post("/db/STLD", {"Assign": {
        "1": {"NAME": "DL", "TYPE": "D", "DESC": f"{case}:G"},
        "2": {"NAME": "LL", "TYPE": "D", "DESC": f"{case}:Q"},
    }})
    if "error" in r:
        raise RuntimeError(f"STLD: {r['error']}")
    cnld = {"Assign": {}}
    for nm, mapping in (("DL", g), ("LL", q)):
        for (nid, dof), val in mapping.items():
            if val == 0.0:
                continue
            fld = {1: "FX", 2: "FY", 3: "MZ"}.get(dof)
            if fld is None:
                continue
            item = cnld["Assign"].setdefault(str(nid), {"ITEMS": []})
            target = next((x for x in item["ITEMS"] if x.get("LCNAME") == nm), None)
            if target is None:
                target = {"ID": len(item["ITEMS"]) + 1, "LCNAME": nm,
                          "GROUP_NAME": "", "FX": 0.0, "FY": 0.0, "FZ": 0.0,
                          "MX": 0.0, "MY": 0.0, "MZ": 0.0}
                item["ITEMS"].append(target)
            target[fld] = float(val)
    r = api.post("/db/CNLD", cnld)
    if "error" in r:
        raise RuntimeError(f"CNLD: {r['error']}")


def _table_for(api, ttype: str, nm: str, comps=None, unit=None):
    """探测组合工况的结果表查询键，返回 (rows, 命中键)。"""
    for key in mnc.result_case_names([nm]):
        arg = {"TABLE_NAME": "cmp", "TABLE_TYPE": ttype,
               "STYLES": {"FORMAT": "Scientific", "PLACE": 12},
               "LOAD_CASE_NAMES": [key]}
        if comps is not None:
            arg["COMPONENTS"] = comps
        if unit is not None:
            arg["UNIT"] = unit
        r = api._req("POST", "/post/table", {"Argument": arg}, timeout=90)
        d = r["data"]
        if not r["ok"] or "error" in d:
            raise RuntimeError(f"{ttype}/{nm}: {str(d)[:200]}")
        tab = next((v for v in d.values()
                    if isinstance(v, dict) and "DATA" in v and "HEAD" in v), None)
        if tab and tab["DATA"]:
            return [dict(zip(tab["HEAD"], row)) for row in tab["DATA"]], key
    return [], ""


def main() -> int:
    import midas_batch_compare as mbc
    from bridge_spec import BridgeSpec
    from solve_2d import solve_2d
    from ansys_bridge import parse_fem_result

    api = mbc.MidasAPI(timeout=120)
    try:
        st, data = api.get_raw("/db/NODE", timeout=30)
        err = str(data.get("error", {}).get("message", "")) if isinstance(data, dict) else ""
        if st >= 400 or "client does not exist" in err:
            raise RuntimeError(f"HTTP {st} {err}")
    except Exception as exc:  # noqa: BLE001
        print(f"BLOCKED: Midas 云端 API 客户端未连接或不可用：{type(exc).__name__}: {exc}")
        print("请先启动 Midas Civil NX GUI，并在「工具 → API 设置」确认状态=已连接。")
        return 2

    work = ROOT / "out" / "midas_native_combo"
    work.mkdir(parents=True, exist_ok=True)
    table = mnc.from_case_factors(vdc.COMB_FACTORS)
    report = []
    failed = []
    for case in CASES:
        cdir, stem = vdc.SOURCES[case]
        spec = BridgeSpec.model_validate(json.loads(
            (ROOT / "cases" / cdir / f"{stem}.model.json").read_text(encoding="utf-8")))
        nod, _q, g, q = vdc._loads(spec)
        loads = {"DL": g, "LL": q}
        ref = {}
        for nm in COMB_NAMES:
            mapping = mnc.combine_nodal_loads(loads, table[nm])
            r = solve_2d(vdc._spec_with(nod, mapping), out_dir=work / case / nm,
                         dat_name=f"{case.lower()}_lcom_{nm.lower()}.dat")
            ref[nm] = parse_fem_result(pathlib.Path(r.dat_path).with_suffix(".result"))

        mbc.build_model(api, spec, case)
        _write_midas_base_loads(api, case, g, q)
        payload = mnc.build_lcom_payload({nm: table[nm] for nm in COMB_NAMES})
        st, d = api.post(mnc.LCOM_ENDPOINT, payload)
        if "error" in d:
            raise RuntimeError(f"LCOM-GEN POST: {d['error']}")
        # /db/LCOM-GEN 只支持按编号 GET；逐编号回读后核对组合名与分项系数
        got: dict[str, Any] = {}
        for cid in payload["Assign"]:
            st, d = api.get_raw(f"{mnc.LCOM_ENDPOINT}/{cid}")
            if st >= 400 or "error" in d:
                raise RuntimeError(f"LCOM-GEN GET/{cid}: HTTP {st} {str(d)[:200]}")
            block = d.get("LCOM-GEN")
            if isinstance(block, dict):
                got.update(block)
        readback = mnc.parse_lcom_payload({"LCOM-GEN": got})
        for nm in COMB_NAMES:
            if readback.get(nm) != table[nm]:
                raise RuntimeError(f"LCOM-GEN 回读不一致：{nm} {readback.get(nm)} vs {table[nm]}")

        mcb_path = ROOT / "out" / f"midas_{case.lower()}_lcom.mcb"
        api.post("/doc/saveas", {"Argument": str(mcb_path)})
        st, d = api.post("/doc/anal", {}, timeout=180)
        if "error" in d:
            raise RuntimeError(f"anal: {d['error']}")

        states = {nm: {k: vdc._checker(k) for k in ("disp", "reac", "beam")}
                  for nm in COMB_NAMES}
        keys = {}
        for nm in COMB_NAMES:
            disp_rows, k1 = _table_for(api, "DISPLACEMENTG", nm,
                                       ["Node", "Load", "DX", "DY", "DZ", "RX", "RY", "RZ"],
                                       unit={"DIST": "M"})
            reac_rows, k2 = _table_for(api, "REACTIONG", nm, ["Node", "Load", "FX", "FY", "MZ"])
            beam_rows, k3 = _table_for(api, "BEAMFORCE", nm)
            keys[nm] = [k1, k2, k3]
            if not (disp_rows and reac_rows and beam_rows):
                raise RuntimeError(f"{nm} 组合结果表为空；探测键={keys[nm]}")
            for drow in disp_rows:
                if str(drow.get("Load", "")).split("(")[0] != nm:
                    continue
                n = int(float(drow["Node"]))
                f = ref[nm]["disp"].get(n)
                if f is None:
                    continue
                states[nm]["disp"][1](f"N{n}-UX", float(drow["DX"]), f["u"])
                states[nm]["disp"][1](f"N{n}-UY", float(drow["DY"]), f["v"])
                states[nm]["disp"][1](f"N{n}-ROTZ", float(drow["RZ"]), f["rot"])
            for drow in reac_rows:
                if str(drow.get("Load", "")).split("(")[0] != nm:
                    continue
                n = int(float(drow["Node"]))
                fld = {1: "FX", 2: "FY", 3: "MZ"}
                for (rn, dof), rv in ref[nm]["reaction"].items():
                    if rn == n and dof in fld:
                        states[nm]["reac"][1](f"N{n}-{fld[dof]}", float(drow[fld[dof]]), rv)
            part_t = {"I[1]": 0.0, "1/4": 0.25, "2/4": 0.5, "3/4": 0.75}
            for drow in beam_rows:
                if str(drow.get("Load", "")).split("(")[0] != nm:
                    continue
                part = str(drow["Part"])
                if part not in part_t:
                    continue
                eid = int(float(drow["Elem"]))
                f = ref[nm]["force"].get(eid)
                if f is None:
                    continue
                t = part_t[part]
                states[nm]["beam"][1](f"E{eid}:{part}-N", float(drow["Axial"]), f["N1"])
                states[nm]["beam"][1](f"E{eid}:{part}-V", -float(drow["Shear-y"]), f["V1"])
                states[nm]["beam"][1](f"E{eid}:{part}-M", float(drow["Moment-z"]),
                                      f["M1"] + t * (f["M2"] - f["M1"]))
        bad = sum(s[0]["bad"] for d in states.values() for s in d.values())
        n_all = sum(s[0]["n"] for d in states.values() for s in d.values())
        worst = max((s[0]["worst"] for d in states.values() for s in d.values()), default=0.0)
        ok = bad == 0 and n_all > 200
        item = {"case": case, "ok": ok, "checks": n_all, "bad": bad,
                "worst_rel": worst, "result_case_keys": keys,
                "by_case": {nm: {k: {"checks": d[k][0]["n"], "bad": d[k][0]["bad"],
                                     "worst_rel": d[k][0]["worst"]}
                                 for k in ("disp", "reac", "beam")}
                            for nm, d in states.items()}}
        report.append(item)
        print(f"{'PASS' if ok else 'FAIL'}  {case}  {json.dumps(item, ensure_ascii=False)}")
        if not ok:
            failed.append(case)
    (work / "native_combo_report.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"\n{len(CASES) - len(failed)}/{len(CASES)} 原生组合表对拍通过；失败：{failed or '无'}")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
