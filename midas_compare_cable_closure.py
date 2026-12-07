"""§51 Midas 多目标 ULFC → FEM 一次调索闭环（DB LIVE + FEM 真跑）。

复用 §49 已验证的 PTNS+ULFC 本体端点，把**三条**索的基线与目标一次写入
Midas 并 GET 回读；经 `midas_cable_tuning` 转成多目标，再用
`midas_cable_tuning_closure` 一次写入 FEM 阶段、真跑、逐索核对残差。

边界：只证明 DB 本体数据回读 + FEM 目标命中闭环；Midas 未知荷载系数
优化结果表在本机不可读，不反算优化因子，不宣称 FEM≡Midas 优化结果。
"""
from __future__ import annotations

import json
import sys
import uuid
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

from midas_api_client import MidasAPI  # noqa: E402
from midas_cable_tuning import (  # noqa: E402
    CABLE_TUNING_ENDPOINTS, convert_midas_cable_tuning,
)
from midas_cable_tuning_closure import (  # noqa: E402
    SCOPE_NOTE, build_multi_cable_stage_model, run_cable_tuning_closure,
)

OUT = ROOT / "out"
RESULT = OUT / "midas_cable_closure_result.json"

# 三条索：Midas 单元 1/2/3；基线 TENSION 与 ULFC 目标均为 TONF。
SPECS = [
    {"elem": 1, "baseline": 120.0, "target": 100.0},
    {"elem": 2, "baseline": 130.0, "target": 110.0},
    {"elem": 3, "baseline": 140.0, "target": 90.0},
]

PASS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    ok = bool(ok)
    PASS.append((name, ok, detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name:<38} {detail}")


def midas_run() -> dict:
    api = MidasAPI(timeout=120)
    api._req("POST", "/doc/saveas",
             {"Argument": str(OUT / f"cable_closure_prev_{uuid.uuid4().hex[:8]}.mcb")},
             timeout=60)
    api._req("POST", "/doc/new", {}, timeout=60)

    def post(path: str, body: dict) -> None:
        r = api._req("POST", path, body, timeout=90)
        if r["status"] >= 400 or "error" in str(r["data"]):
            raise RuntimeError(f"{path}: {str(r['data'])[:200]}")

    post("/db/MATL", {"Assign": {"1": {
        "TYPE": "USER", "NAME": "STEEL",
        "PARAM": [{"P_TYPE": 2, "ELAST": 2.0e11, "POISN": 0.3,
                   "THERMAL": 0.0, "DEN": 0.0, "MASS": 0.0}]}}})
    post("/db/SECT", {"Assign": {"1": {
        "SECTTYPE": "VALUE", "SECT_NAME": "CBL", "CALC_OPT": False,
        "SECT_BEFORE": {"OFFSET_PT": "CC", "SHAPE": "SB",
                        "USE_SHEAR_DEFORM": False, "USE_WARPING_EFFECT": False,
                        "SECT_I": {"vSIZE": [1.0, 1.0, 0, 0, 0, 0, 0, 0],
                                   "BUILT_FLAG": 0,
                                   "STIFF": {"AREA": 0.01, "RXX": 1e-6,
                                             "RYY": 1e-6, "RZZ": 1e-6}}}}}})
    nodes = {"1": {"X": 0, "Y": 0, "Z": 0}, "2": {"X": 10, "Y": 0, "Z": 0},
             "3": {"X": 0, "Y": 2, "Z": 0}, "4": {"X": 10, "Y": 2, "Z": 0},
             "5": {"X": 0, "Y": 4, "Z": 0}, "6": {"X": 10, "Y": 4, "Z": 0}}
    post("/db/NODE", {"Assign": nodes})
    elems = {}
    for row, s in enumerate(SPECS):
        n1, n2 = 2 * row + 1, 2 * row + 2
        elems[str(s["elem"])] = {
            "TYPE": "TRUSS", "MATL": 1, "SECT": 1,
            "NODE": [n1, n2], "ANGLE": 0.0,
        }
    post("/db/ELEM", {"Assign": elems})

    # 三个张拉工况各给一条索的 PTNS 基线（避免同一单元多工况被拒）。
    stld = {str(i + 1): {"NAME": f"PRET{i + 1}", "TYPE": "PS",
                         "DESC": f"pretension cable {i + 1}"}
            for i in range(len(SPECS))}
    post("/db/STLD", {"Assign": stld})
    ptns_items = {
        str(i + 1): {"ITEMS": [{"ID": i + 1, "LCNAME": f"PRET{i + 1}",
                                "TENSION": s["baseline"]}]}
        for i, s in enumerate(SPECS)
    }
    post("/db/PTNS", {"Assign": ptns_items})

    ulfc = {}
    for i, s in enumerate(SPECS):
        ulfc[str(i + 1)] = {
            "NAME": f"C{i + 1}-TARGET", "TYPE": "TRUSS", "OBJ_ID": s["elem"],
            "POINT": 0, "COMP": 0, "EQ": True, "bVALUE": True,
            "VALUE": s["target"], "OtherObject": 0,
        }
    post("/db/ULFC", {"Assign": ulfc})

    ptns_read = api._req("GET", CABLE_TUNING_ENDPOINTS["pretension"],
                         timeout=90)["data"]
    ulfc_read = api._req("GET", CABLE_TUNING_ENDPOINTS["constraints"],
                         timeout=90)["data"]
    check("Midas PTNS 三基线回读",
          len((ptns_read.get("PTNS") or {})) == 3,
          str(list((ptns_read.get("PTNS") or {}).keys())))
    check("Midas ULFC 三目标回读",
          len((ulfc_read.get("ULFC") or {})) == 3,
          str(list((ulfc_read.get("ULFC") or {}).keys())))

    mcb = OUT / "midas_cable_closure.mcb"
    api._req("POST", "/doc/saveas", {"Argument": str(mcb)}, timeout=60)
    return {"mcb": str(mcb), "ptns": ptns_read, "ulfc": ulfc_read}


def main() -> int:
    check("端点与 §49 一致", CABLE_TUNING_ENDPOINTS == {
        "pretension": "/db/PTNS", "constraints": "/db/ULFC"})

    try:
        midas = midas_run()
    except Exception as exc:  # noqa: BLE001
        check("Midas 本体回读可达", False, f"{type(exc).__name__}: {exc}"[:200])
        midas = {"status": "SKIP", "reason": f"{type(exc).__name__}: {exc}"[:300]}

    if "ptns" in midas and "ulfc" in midas:
        conv = convert_midas_cable_tuning(
            midas["ptns"], midas["ulfc"],
            force_scale_to_N=9806.65, force_unit="TONF",
            element_map={s["elem"]: s["elem"] for s in SPECS})
        check("三目标转换无拒绝", conv.issues == [] and len(conv.target_tensions_N) == 3,
              f"issues={conv.issues} targets={conv.target_tensions_N}")
        for s in SPECS:
            check(f"单元 {s['elem']} 目标换算",
                  abs(conv.target_tensions_N.get(s["elem"], 0.0)
                      - s["target"] * 9806.65) < 1e-6,
                  f"{conv.target_tensions_N.get(s['elem']):g} N")

        model = build_multi_cable_stage_model(conv.target_tensions_N)
        out = OUT / "cable_closure_fem"
        closure = run_cable_tuning_closure(
            model, conv.target_tensions_N, out_dir=str(out),
            dat_name="closure.dat", rtol=1e-5)
        check("FEM 三索一次闭环全命中",
              closure.all_converged and len(closure.rows) == 3
              and not closure.issues,
              f"{[r.residual_rel for r in closure.rows]} issues={closure.issues}")
        closure_payload = closure.as_dict()
    else:
        conv_payload = {"status": "SKIP"}
        closure_payload = {"status": "SKIP"}

    n_pass = sum(1 for _, ok, _ in PASS if ok)
    payload = {
        "section": "§51",
        "status": "LIVE" if n_pass > 2 else "SKIP",
        "summary": {"pass": n_pass, "total": len(PASS)},
        "scope_note": SCOPE_NOTE,
        "midas": midas,
        "conversion": conv.as_dict() if "ptns" in midas else conv_payload,
        "closure": closure_payload,
        "checks": [{"name": n, "ok": ok, "detail": d} for n, ok, d in PASS],
        "boundary": (
            "Midas 未知荷载系数优化结果表在本机不可读；本节只证明 DB 本体 "
            "PTNS/ULFC 回读 + FEM 多目标索力命中，不反算优化因子，"
            "不宣称 FEM≡Midas 优化结果。"),
    }
    OUT.mkdir(exist_ok=True)
    RESULT.write_text(json.dumps(payload, ensure_ascii=False, indent=2),
                      encoding="utf-8")
    print(f"\n§51: {n_pass}/{len(PASS)} status={payload['status']}")
    print(f"证据: {RESULT}")
    return 0 if n_pass == len(PASS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
