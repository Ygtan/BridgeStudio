"""§50 Midas 非线性施工阶段本体回读 + FEM 真跑对拍。

口径（勿混用）：

* Midas 侧只证明 ``/db/STCT`` 非线性施工控制可写入并 GET 回读；官方完整
  payload 用 ``iINC_NLA=1 / iNLA_TYPE=1 / iLSTEP=1``，最小 payload 会被
  Midas 以「荷载步数」错误拒绝。
* Midas 结果表（``DISPLACEMENTG`` 的 ``P1(ST)/P2(ST)``）在本机云 API 经常
  读不到；读不到就写 SKIP 边界，**不宣称 FEM≡Midas 数值结果**。
* FEM 侧用已注册的 ``stage_nl`` 内核真跑两阶段悬臂索，验证收敛与解析锚点。
  它不是 Midas 非线性施工的逐值复现，只是转换目标内核的可用性证据。

证据写到 ``out/midas_nonlinear_stage_result.json``（``out/`` gitignore，
换机需重跑）。通道不可用时脚本仍返回 0，并以 SKIP 记录边界。
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts" / "verify"))  # verify_* 已迁入 scripts/verify（2026-12-28）

from midas_api_client import MidasAPI  # noqa: E402
from midas_nonlinear_stage import (  # noqa: E402
    NONLINEAR_STAGE_ENDPOINT, SCOPE_NOTE, convert_midas_nonlinear_stage,
)
from solver_3d import require, solve as solve_registered  # noqa: E402

OUT = ROOT / "out"
RESULT = OUT / "midas_nonlinear_stage_result.json"

PASS: list[tuple[str, bool, str]] = []

# Midas 官方完整非线性累积阶段控制（最小 payload 会因缺荷载步数被拒）。
STCT_NONLINEAR = {
    "bLAST_FINAL": True,
    "iINC_NLA": 1,
    "iNLA_TYPE": 1,
    "iLSTEP": 1,
    "iMAXITER": 30,
    "CF": False,
    "BSSTEP": 5,
    "ADSTEP": 3,
    "bENEG": False,
    "EV": 0.01,
    "bDISP": True,
    "DV": 0.01,
    "bFORC": False,
    "FV": 0.01,
    "bINC_TDE": False,
    "bCNS": True,
    "TYPE": "BOTH",
    "iITER_CR": 5,
    "TOL_CR": 0.01,
    "bCONV": True,
    "bTRUSS": True,
    "bBEAM": True,
    "bCHANGE_CABLE": True,
    "bCAMBER": True,
    "bSAVE_OCS": False,
}


def check(name: str, ok: bool, detail: str = "") -> None:
    ok = bool(ok)
    PASS.append((name, ok, detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name:<38} {detail}")


def fem_run() -> dict:
    from verify_stage_nl import cantilever

    spec = require("stage_nl")
    check("stage_nl 内核可用", spec.available(), spec.exe_name)
    model = cantilever()
    out = OUT / "nonlinear_stage_fem"
    res = solve_registered(model, kind="stage_nl", out_dir=str(out),
                           dat_name="midas_nlstag.dat")
    stages = res.newton_traces()
    check("FEM 两阶段收敛", len(stages) == 2 and bool(res.converged),
          f"traces={len(stages)} converged={res.converged}")
    euler = -5000.0 * 10.0 ** 3 / (3.0 * 3.0e10 * 1.0e-3)
    stage1 = list((res.disp or {}).items())
    uz1 = None
    # res.disp 是两阶段包络；阶段 1 受向下端载，取包络下限。
    for (node, dof), (lo, hi) in stage1:
        if node == 2 and dof == 3:
            uz1 = min(lo, hi)
            break
    check("FEM 阶段 1 挠度接近欧拉解",
          uz1 is not None and abs(uz1 / euler - 1.0) < 0.02,
          f"uz1={uz1} euler={euler:.6g}")
    check("FEM 新内核未写材料非线性",
          "MATERIAL" not in (res.dat_text or "").upper())
    return {
        "solver": res.solver,
        "kind": res.kind,
        "converged": bool(res.converged),
        "uz1": uz1,
        "euler": euler,
        "newton_traces": len(stages),
        "dat_head": (res.dat_text or "")[:800],
    }


def midas_probe() -> dict:
    """短超时探测 + 本体回读；通道不通返回 status=SKIP，不抛异常。"""
    api = MidasAPI(timeout=60)
    try:
        r = api._req("GET", "/db/NODE", timeout=25)
        if r["status"] != 200:
            return {"status": "SKIP", "reason": f"API status={r['status']}",
                    "detail": str(r["data"])[:300]}
    except Exception as exc:  # noqa: BLE001
        return {"status": "SKIP", "reason": type(exc).__name__,
                "detail": str(exc)[:300]}

    # 已有一个打开模型时先另存，避免 /doc/new 弹窗阻塞。
    try:
        api._req("POST", "/doc/new", {}, timeout=60)
    except Exception:  # noqa: BLE001
        pass

    def post(path: str, body: dict) -> dict:
        return api._req("POST", path, body, timeout=90)

    post("/db/MATL", {"Assign": {"1": {
        "TYPE": "USER", "NAME": "NL_MAT",
        "PARAM": [{"P_TYPE": 2, "ELAST": 3.0e10, "POISN": 0.0,
                   "THERMAL": 0.0, "DEN": 0.0, "MASS": 0.0}]}}})
    post("/db/SECT", {"Assign": {"1": {
        "SECTTYPE": "VALUE", "SECT_NAME": "NL_SEC", "CALC_OPT": False,
        "SECT_BEFORE": {"OFFSET_PT": "CC", "SHAPE": "SB",
                        "USE_SHEAR_DEFORM": False, "USE_WARPING_EFFECT": False,
                        "SECT_I": {"vSIZE": [1.0, 1.0, 0, 0, 0, 0, 0, 0],
                                   "BUILT_FLAG": 0,
                                   "STIFF": {"AREA": 0.1, "RXX": 2e-4,
                                             "RYY": 1e-4, "RZZ": 1e-4}}}}}})
    post("/db/NODE", {"Assign": {
        "1": {"X": 0, "Y": 0, "Z": 0},
        "2": {"X": 5, "Y": 0, "Z": 0},
        "3": {"X": 10, "Y": 0, "Z": 0}}})
    post("/db/ELEM", {"Assign": {
        "1": {"TYPE": "BEAM", "MATL": 1, "SECT": 1, "NODE": [1, 2], "ANGLE": 0},
        "2": {"TYPE": "BEAM", "MATL": 1, "SECT": 1, "NODE": [2, 3], "ANGLE": 0}}})
    post("/db/GRUP", {"Assign": {
        "1": {"NAME": "SG1", "P_TYPE": 0, "N_LIST": [1, 2], "E_LIST": [1]},
        "2": {"NAME": "SG2", "P_TYPE": 0, "N_LIST": [3], "E_LIST": [2]}}})
    post("/db/BNGR", {"Assign": {"1": {"NAME": "BG1", "AUTOTYPE": 0}}})
    post("/db/CONS", {"Assign": {"1": {"ITEMS": [
        {"ID": 1, "GROUP_NAME": "BG1", "CONSTRAINT": "1111111"}]}}})
    post("/db/STLD", {"Assign": {
        "1": {"NAME": "P1", "TYPE": "D", "DESC": "nl stage P1"},
        "2": {"NAME": "P2", "TYPE": "D", "DESC": "nl stage P2"}}})
    post("/db/LDGR", {"Assign": {"1": {"NAME": "LG1"}, "2": {"NAME": "LG2"}}})
    post("/db/CNLD", {"Assign": {
        "2": {"ITEMS": [{"ID": 1, "LCNAME": "P1", "GROUP_NAME": "LG1",
                         "FZ": -5000.0}]},
        "3": {"ITEMS": [{"ID": 2, "LCNAME": "P2", "GROUP_NAME": "LG2",
                         "FZ": -5000.0}]}}})
    post("/db/STAG", {"Assign": {
        "1": {"NAME": "CS1", "DURATION": 1.0, "bSV_RSLT": True,
              "ACT_ELEM": [{"GRUP_NAME": "SG1", "AGE": 0.0}],
              "ACT_BNGR": [{"BNGR_NAME": "BG1", "POS": "ORIGINAL"}],
              "ACT_LOAD": [{"LOAD_NAME": "LG1", "DAY": "FIRST"}]},
        "2": {"NAME": "CS2", "DURATION": 1.0, "bSV_RSLT": True,
              "ACT_ELEM": [{"GRUP_NAME": "SG2", "AGE": 0.0}],
              "ACT_LOAD": [{"LOAD_NAME": "LG2", "DAY": "FIRST"}]}}})

    wr = post(NONLINEAR_STAGE_ENDPOINT, {"Assign": {"1": STCT_NONLINEAR}})
    read = api._req("GET", NONLINEAR_STAGE_ENDPOINT, timeout=60)
    stct = (read.get("data") or {}).get("STCT", {})
    rec = stct.get("1", {})
    write_ok = (all(rec.get(k) == v for k, v in STCT_NONLINEAR.items()
                    if k in ("iINC_NLA", "iNLA_TYPE", "iLSTEP",
                             "iMAXITER", "bINC_TDE"))
                and "error" not in str(wr.get("data", "")))
    check("Midas STCT 非线性控制本体回读", write_ok,
          f"iINC_NLA={rec.get('iINC_NLA')} iNLA_TYPE={rec.get('iNLA_TYPE')} "
          f"iLSTEP={rec.get('iLSTEP')}")

    conv = convert_midas_nonlinear_stage(read.get("data") or {})
    check("回读控制转 FEM stage_nl", conv.solver_kind == "stage_nl",
          f"{conv.solver_kind} / {conv.mode}")
    if not write_ok:
        return {"status": "SKIP", "reason": "STCT 回读不一致",
                "write": str(wr.get("data"))[:400], "read": str(stct)[:1200]}

    try:
        an = api._req("POST", "/doc/anal", {}, timeout=180)
        anal_ok = "complete" in str(an.get("data", "")).lower()
    except Exception as exc:  # noqa: BLE001
        an = {"status": "TIMEOUT", "data": str(exc)[:300]}
        anal_ok = False
    check("Midas 非线性施工分析", anal_ok, str(an.get("data"))[:160])

    tables: dict[str, str] = {}
    if anal_ok:
        for case in ("P1(ST)", "P2(ST)"):
            arg = {"TABLE_NAME": "cmp", "TABLE_TYPE": "DISPLACEMENTG",
                   "LOAD_CASE_NAMES": [case],
                   "STYLES": {"FORMAT": "Scientific", "PLACE": 12},
                   "COMPONENTS": ["Node", "DX", "DY", "DZ", "RX", "RY", "RZ"],
                   "UNIT": {"DIST": "M", "FORCE": "N"}}
            try:
                rr = api._req("POST", "/post/table", {"Argument": arg},
                              timeout=90)
                tables[case] = json.dumps(rr.get("data"), ensure_ascii=False)[:2000]
            except Exception as exc:  # noqa: BLE001
                tables[case] = f"{type(exc).__name__}: {exc}"[:300]

    readable = any("HEAD" in v and "DATA" in v for v in tables.values())
    check("Midas 非线性施工结果表可读", readable,
          "; ".join(f"{k}:{v[:60]}" for k, v in tables.items()))
    return {
        "status": "LIVE" if readable else "SKIP_DB_ONLY",
        "write": str(wr.get("data"))[:600],
        "stct": str(stct)[:2000],
        "conversion": conv.as_dict(),
        "anal": str(an.get("data"))[:600],
        "tables": tables,
        "result_table_note": (
            "Midas 结果表可读，后续可逐值对拍" if readable else
            "Midas 结果表不可读；只认 STCT DB 本体回读 + FEM stage_nl 真跑，"
            "不宣称 FEM≡Midas 数值结果"),
    }


def main() -> int:
    fem = fem_run()
    midas = midas_probe()
    # 任何 SKIP 路径都必须显式写明边界，不能让守卫靠猜。
    midas.setdefault(
        "result_table_note",
        "Midas 通道不可用或结果表不可读；只认 DB 本体数据对拍 + "
        "FEM stage_nl 真跑，不宣称 FEM≡Midas 逐值一致")
    n_pass = sum(1 for _, ok, _ in PASS if ok)
    payload = {
        "section": "§50",
        "status": midas.get("status", "SKIP"),
        "summary": {"pass": n_pass, "total": len(PASS)},
        "scope_note": SCOPE_NOTE,
        "fem": fem,
        "midas": midas,
        "checks": [{"name": n, "ok": ok, "detail": d} for n, ok, d in PASS],
    }
    OUT.mkdir(exist_ok=True)
    RESULT.write_text(json.dumps(payload, ensure_ascii=False, indent=2),
                      encoding="utf-8")
    print(f"\n§50: {n_pass}/{len(PASS)} status={payload['status']}")
    print(f"证据: {RESULT}")
    return 0 if n_pass == len(PASS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
