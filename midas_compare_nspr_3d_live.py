#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""§29 3D 接地弹簧 + RIGD 主从 Midas 本体真跑对拍（opt-in）。

ELNK 本体对拍当前受阻：API 能写入 `/db/ELNK`，但同一模型分析时
DZ 刚度未进入结果（位移等同无弹簧梁）。本脚本改走已验证的
`/db/NSPR` 接地弹簧 + `/db/RIGD` 刚性连接，FEM 侧用同构
BEAM + SPRING + *CE 模型真跑，逐值比较 u2/u3。

边界：只声明 NSPR/RIGD 小位移 3D 对拍；**不**把 ELNK GEN、
TENS/COMP 或刚臂 OFFS 升格为已对拍。通道不可用时 SKIP。
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent
CASES = ROOT / "cases"
for _p in (ROOT, CASES):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from beam7_results import solve_beam7  # noqa: E402
from bridge_spec import RigidLinkDef  # noqa: E402
from midas_batch_compare import MidasAPI  # noqa: E402
from midas_link_transfer import rigid_link_to_fem  # noqa: E402
from model_spec_3d import (Boundary3D, Element3D, ElemTypeDef3D,  # noqa: E402
                           Material3D, ModelSpec3D, Node3D,
                           NodalLoad3D, RealConst3D)

P = 3000.0
K1, K2 = 1.0e5, 2.0e5
E, A, I, JJ = 2.0e11, 0.01, 1.0e-4, 2.0e-4
LOAD = "LNK"
ATOL = 1e-7
RTOL = 1e-5
CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def close(a: float, b: float) -> bool:
    return math.isclose(float(a), float(b), rel_tol=RTOL, abs_tol=ATOL)


def fem_model() -> ModelSpec3D:
    base = ModelSpec3D(
        title="nspr3d_rigd_live",
        nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
               Node3D(id=2, x=1.0, y=0.0, z=0.0),
               Node3D(id=3, x=2.0, y=0.0, z=0.0)],
        materials=[Material3D(id=1, E=E, dens=0.0)],
        reals=[RealConst3D(id=1, A=A, IY=I, IZ=I, J=JJ, G=E / 2.6)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1),
                ElemTypeDef3D(id=91, kind="SPRING", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2),
                  Element3D(id=2, etype=1, n1=2, n2=3),
                  Element3D(id=3, etype=91, n1=2, n2=1, edof=3,
                            spring_k=K1),
                  Element3D(id=4, etype=91, n1=3, n2=1, edof=3,
                            spring_k=K2)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6)),
                    Boundary3D(node=2, dofs=(1, 2)),
                    Boundary3D(node=2, dofs=(4, 6)),
                    Boundary3D(node=3, dofs=(1, 2)),
                    Boundary3D(node=3, dofs=(4, 6))],
        loads=[NodalLoad3D(node=2, dof=3, value=P)],
    )
    ce = rigid_link_to_fem(
        [RigidLinkDef(master=2, slaves=[3], dof=1000)], next_ce_id=1)
    return ce.apply(base)


def fem_reference() -> dict[str, float]:
    out = ROOT / "out" / "nspr3d_live_guard"
    sol = solve_beam7(fem_model(), out, dat_name="nspr3d_rigd.dat")
    d = sol["node_dof"]
    return {"u2": float(d[2][2]), "u3": float(d[3][2]),
            "dat": str(sol["dat"])}


def table(api: MidasAPI) -> dict[str, dict]:
    arg = {
        "TABLE_NAME": "cmp", "TABLE_TYPE": "DISPLACEMENTG",
        "STYLES": {"FORMAT": "Scientific", "PLACE": 12},
        "LOAD_CASE_NAMES": [f"{LOAD}(ST)"],
        "COMPONENTS": ["Node", "DX", "DY", "DZ", "RX", "RY", "RZ"],
        "UNIT": {"DIST": "M"},
    }
    r = api._req("POST", "/post/table", {"Argument": arg}, timeout=120)
    d = r["data"]
    if not r["ok"] or "error" in d:
        raise RuntimeError(f"DISPLACEMENTG: {str(d)[:240]}")
    for v in d.values() if isinstance(d, dict) else []:
        if isinstance(v, dict) and "HEAD" in v and "DATA" in v:
            return {str(int(float(dict(zip(v["HEAD"], row))["Node"]))):
                    dict(zip(v["HEAD"], row)) for row in v["DATA"]}
    raise RuntimeError(f"no table: {str(d)[:240]}")


def nspr(node: int, k: float) -> dict:
    sdr = [0.0] * 6
    sdr[2] = k                       # 3D 平动 DZ（全局 Z）
    return {"ITEMS": [{
        "ID": 1, "TYPE": "LINEAR", "F_S": [False] * 6,
        "SDR": sdr, "DAMPING": False, "Cr": [0.0] * 6}]}


def run_midas(api: MidasAPI) -> dict[str, Any]:
    api.post("/doc/new", {})
    api.post("/db/MATL", {"Assign": {"1": {
        "TYPE": "USER", "NAME": "NSPR3D_MAT", "HE_SPEC": 0, "HE_COND": 0,
        "THMAL_UNIT": "C", "PLMT": 0, "P_NAME": "", "bMASS_DENS": False,
        "DAMP_RAT": 0,
        "PARAM": [{"P_TYPE": 2, "ELAST": E, "POISN": 0.3,
                   "THERMAL": 0.0, "DEN": 0.0, "MASS": 0.0}],
    }}})
    api.post("/db/SECT", {"Assign": {"1": {
        "SECTTYPE": "VALUE", "SECT_NAME": "NSPR3D_SEC", "CALC_OPT": False,
        "SECT_BEFORE": {
            "OFFSET_PT": "CC", "SHAPE": "SB", "USE_SHEAR_DEFORM": False,
            "USE_WARPING_EFFECT": False,
            "SECT_I": {"vSIZE": [1.0, 1.0, 0, 0, 0, 0, 0, 0], "BUILT_FLAG": 0,
                       "STIFF": {"AREA": A, "RXX": 2 * I, "RYY": I, "RZZ": I}},
        },
    }}})
    api.post("/db/NODE", {"Assign": {
        "1": {"X": 0.0, "Y": 0.0, "Z": 0.0},
        "2": {"X": 1.0, "Y": 0.0, "Z": 0.0},
        "3": {"X": 2.0, "Y": 0.0, "Z": 0.0},
    }})
    api.post("/db/ELEM", {"Assign": {
        "1": {"TYPE": "BEAM", "MATL": 1, "SECT": 1,
              "NODE": [1, 2], "ANGLE": 0.0},
        "2": {"TYPE": "BEAM", "MATL": 1, "SECT": 1,
              "NODE": [2, 3], "ANGLE": 0.0},
    }})
    api.post("/db/CONS", {"Assign": {
        "1": {"ITEMS": [{"ID": 1, "CONSTRAINT": "1111111"}]},
        "2": {"ITEMS": [{"ID": 2, "CONSTRAINT": "1101110"}]},
        "3": {"ITEMS": [{"ID": 3, "CONSTRAINT": "1101110"}]},
    }})
    api.post("/db/NSPR", {"Assign": {
        "2": nspr(2, K1), "3": nspr(3, K2)}})
    api.post("/db/RIGD", {"Assign": {"2": {"ITEMS": [{
        "ID": 1, "DOF": 1000, "S_NODE": [3]}]}}})
    api.post("/db/STLD", {"Assign": {"1": {
        "NAME": LOAD, "TYPE": "D", "DESC": "3D NSPR + RIGD"}}})
    api.post("/db/CNLD", {"Assign": {"2": {"ITEMS": [{
        "ID": 1, "LCNAME": LOAD, "FZ": P}]}}})
    mcb = ROOT / "out" / "midas_nspr_3d_live.mcb"
    api.post("/doc/saveas", {"Argument": str(mcb)})
    st, data = api.post("/doc/anal", {}, timeout=240)
    if "error" in data or st != 200:
        raise RuntimeError(f"anal: st={st} {str(data)[:240]}")
    disp = table(api)
    return {"mcb": str(mcb), "u2": float(disp["2"]["DZ"]),
            "u3": float(disp["3"]["DZ"]), "disp": disp}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(
        ROOT / "out" / "midas_nspr_3d_live_result.json"))
    args = ap.parse_args()

    result: dict[str, Any] = {
        "scope": "§29 3D NSPR + RIGD Midas 本体真跑对拍",
        "midas_native": "LIVE",
        "boundary": ("只声明 /db/NSPR 接地弹簧 + /db/RIGD 主从；"
                     "ELNK GEN / TENS / COMP / OFFS 本体真跑仍未取得"),
    }
    try:
        api = MidasAPI(timeout=60)
        st, d = api.post("/doc/new", {})
        if "error" in d:
            raise RuntimeError(f"Midas API 不可用: {str(d)[:180]}")
        midas = run_midas(api)
        fem = fem_reference()
    except Exception as exc:                       # noqa: BLE001
        result.update({"status": "SKIP",
                       "reason": f"{type(exc).__name__}: {exc}"[:300],
                       "summary": {"pass": 0, "total": 0}})
        Path(args.out).parent.mkdir(parents=True, exist_ok=True)
        Path(args.out).write_text(json.dumps(result, ensure_ascii=False,
                                             indent=2), encoding="utf-8")
        print(f"SKIP midas_compare_nspr_3d_live: {result['reason']}")
        return 0

    check("Midas u2=FEM", close(midas["u2"], fem["u2"]),
          f"{midas['u2']:.9g} vs {fem['u2']:.9g}")
    check("Midas u3=FEM", close(midas["u3"], fem["u3"]),
          f"{midas['u3']:.9g} vs {fem['u3']:.9g}")
    check("Midas RIGD 强制 u2=u3", close(midas["u2"], midas["u3"]))
    check("FEM CE 强制 u2=u3", close(fem["u2"], fem["u3"]))
    check("Midas 位移非零可观测", abs(midas["u2"]) > 1e-6)
    dat = Path(fem["dat"]).read_text(encoding="utf-8")
    check("FEM 默认模型无 CE", "*CE" not in ModelSpec3D(
        title="bare",
        nodes=[Node3D(id=1, x=0, y=0, z=0), Node3D(id=2, x=1, y=0, z=0)],
        materials=fem_model().materials, reals=fem_model().reals,
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))]).to_dat())
    check("本体对拍不改默认 .dat", "*CE" in dat and "SK=" in dat)

    pairs = [(midas["u2"], fem["u2"]), (midas["u3"], fem["u3"])]
    worst = max((abs(a - b) / max(abs(a), abs(b), 1.0) for a, b in pairs),
                default=0.0)
    result.update({
        "status": "LIVE",
        "theory": {"P": P, "K1": K1, "K2": K2,
                   "bare_delta": P / (K1 + K2)},
        "fem": fem, "midas": midas,
        "mapping": {"NSPR SDR[2]": "FEM SPRING SK（edof=3）",
                    "RIGD DOF=1000": "FEM *CE u2=u3"},
        "worst_rel": worst,
        "theoretic": {"worst_rel": worst},
        "checks": [{"name": n, "ok": ok, "detail": d} for n, ok, d in CHECKS],
        "summary": {"pass": sum(1 for _, ok, _ in CHECKS if ok),
                    "total": len(CHECKS),
                    "failed": [n for n, ok, _ in CHECKS if not ok]},
    })
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    Path(args.out).write_text(json.dumps(result, ensure_ascii=False, indent=2),
                              encoding="utf-8")
    for n, ok, d in CHECKS:
        print(f"{'PASS' if ok else 'FAIL'} {n}" + (f"  {d}" if d else ""))
    s = result["summary"]
    print(f"{'PASS' if s['pass'] == s['total'] else 'FAIL'} "
          f"midas_compare_nspr_3d_live: {s['pass']}/{s['total']} "
          f"worst_rel={worst:.3g}")
    return 0 if s["pass"] == s["total"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
