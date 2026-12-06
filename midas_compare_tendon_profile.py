#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""PSC 钢束 Profile Converter 的 Midas 本体数据回读证据。

用 Midas API 建最小梁 + TDNT 钢束属性 + TDNA 2D Spline 钢束，GET 回读
真实 payload，再交给 :mod:`midas_tendon_profile` 转成 FEM ``TendonDef``。
这是**数据口径本体对拍**，不是 Midas PSC 应力/伸长量/规范验算对拍。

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
from midas_tendon_profile import (  # noqa: E402
    TENDON_ENDPOINTS, convert_midas_tendon_profiles)

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def close(a: float, b: float, *, atol: float = 1e-9, rtol: float = 1e-9) -> bool:
    return math.isclose(float(a), float(b), abs_tol=atol, rel_tol=rtol)


def payloads() -> list[tuple[str, dict[str, Any]]]:
    return [
        ("/db/MATL", {"Assign": {"1": {
            "TYPE": "USER", "NAME": "C40",
            "PARAM": [{"P_TYPE": 2, "ELAST": 3.45e10, "POISN": 0.2,
                       "DEN": 2500.0}]}}}),
        ("/db/SECT", {"Assign": {"1": {
            "SECTTYPE": "VALUE", "SECT_NAME": "SEC1", "CALC_OPT": False,
            "SECT_BEFORE": {
                "OFFSET_PT": "CC", "SHAPE": "SB",
                "USE_SHEAR_DEFORM": False, "USE_WARPING_EFFECT": False,
                "SECT_I": {"vSIZE": [1.0, 1.0, 0, 0, 0, 0, 0, 0],
                           "BUILT_FLAG": 0,
                           "STIFF": {"AREA": 1.0, "RXX": 0.1,
                                     "RYY": 0.1, "RZZ": 0.1}}}}}}),
        ("/db/NODE", {"Assign": {
            "1": {"X": 0.0, "Y": 0.0, "Z": 0.0},
            "2": {"X": 5.0, "Y": 0.0, "Z": 0.0},
            "3": {"X": 10.0, "Y": 0.0, "Z": 0.0}}}),
        ("/db/ELEM", {"Assign": {
            "1": {"TYPE": "BEAM", "MATL": 1, "SECT": 1, "NODE": [1, 2],
                  "ANGLE": 0.0},
            "2": {"TYPE": "BEAM", "MATL": 1, "SECT": 1, "NODE": [2, 3],
                  "ANGLE": 0.0}}}),
        (TENDON_ENDPOINTS["property"], {"Assign": {"1": {
            "NAME": "Minimal_Magura", "TYPE": "INTERNAL", "MATL": 1,
            "AREA": 0.00504, "D_AREA": 0.0152, "RM": 0, "RV": 45,
            "US": 1860000.0, "YS": 1570000.0, "LT": "POST",
            "ASB": 0.006, "ASE": 0.006, "bBONDED": True,
            "FF": 0.3, "WF": 0.0066, "FPK": 1860000.0}}}),
        (TENDON_ENDPOINTS["profile"], {"Assign": {"1": {
            "NAME": "T1", "TDN_PROP": 1, "ELEM": [1, 2],
            "CURVE": "SPLINE", "INPUT": "2D", "LENG_OPT": "USER",
            "SHAPE": "STRAIGHT", "IP": [0.0, 0.0, 0.0], "AXIS": "X",
            "PROFY": [{"PT": [0.0, 0.0]}, {"PT": [5.0, 0.0]},
                      {"PT": [10.0, 0.0]}],
            "PROFZ": [{"PT": [0.0, -0.2]}, {"PT": [5.0, -0.5]},
                      {"PT": [10.0, -0.2]}]}}}),
    ]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "out" / "midas_tendon_profile_live.json"))
    args = ap.parse_args()
    api = MidasAPI(timeout=120)
    result: dict[str, Any] = {
        "scope": "PSC 钢束 Profile Converter Midas 本体 payload 回读",
        "boundary": ("数据口径本体对拍：TDNA/TDNT 回读 → FEM TendonDef；"
                     "不是 Midas PSC 应力/伸长量/规范验算对拍"),
        "endpoints": TENDON_ENDPOINTS,
        "p_n_N": 1200000.0,
        "length_scale_to_m": 1.0,
    }
    try:
        api._req("POST", "/doc/saveas",
                 {"Argument": str(ROOT / "out" / f"tendon_live_before_{uuid.uuid4().hex[:8]}.mcb")},
                 timeout=60)
        r_new = api._req("POST", "/doc/new", {}, timeout=60)
        if "error" in r_new["data"]:
            raise RuntimeError("Midas /doc/new 不可用")
        for path, body in payloads():
            st, data = _post(api, path, body)
            if st >= 400 or "error" in data:
                raise RuntimeError(f"POST {path}: {str(data)[:200]}")
        raw = {}
        for name, path in TENDON_ENDPOINTS.items():
            rr = api._req("GET", path, timeout=120)
            if rr["status"] >= 400 or "error" in rr["data"]:
                raise RuntimeError(f"GET {path}: {str(rr['data'])[:200]}")
            raw[name] = rr["data"]
        mcb = ROOT / "out" / "midas_tendon_profile_live.mcb"
        api._req("POST", "/doc/saveas", {"Argument": str(mcb)}, timeout=60)
    except Exception as exc:  # noqa: BLE001
        result.update({"status": "SKIP",
                       "reason": f"{type(exc).__name__}: {exc}"[:300],
                       "summary": {"pass": 0, "total": 0}})
        Path(args.out).parent.mkdir(parents=True, exist_ok=True)
        Path(args.out).write_text(json.dumps(result, ensure_ascii=False, indent=2),
                                  encoding="utf-8")
        print(f"SKIP §46: {result['reason']}")
        return 0

    conv = convert_midas_tendon_profiles(
        raw["profile"], properties_payload=raw["property"],
        default_P_N=1200000.0, length_scale_to_m=1.0)
    t = conv.tendons[0] if len(conv.tendons) == 1 else None
    check("TDNA/TDNT 本体回读非空",
          bool(raw["profile"].get("TDNA")) and bool(raw["property"].get("TDNT")))
    check("转换得到 1 条钢束", t is not None, f"issues={len(conv.issues)}")
    check("无转换拒绝", conv.issues == [], str(conv.issues)[:200])
    if t is not None:
        check("线形识别为 PARABOLIC", t.profile == "PARABOLIC", t.profile)
        check("单元链一致", t.elems == [1, 2], str(t.elems))
        check("跨度一致", close(t.x0, 0.0) and close(t.x1, 10.0),
              f"{t.x0:g}~{t.x1:g}")
        check("端部偏心一致", close(t.z0, -0.2) and close(t.z1, -0.2),
              f"{t.z0:g}/{t.z1:g}")
        check("抛物线矢高一致", close(t.sag, -0.3), f"sag={t.sag:g}")
        mid = t.sample(3)[1]
        check("跨中线与 Midas 一致", close(mid["z"], -0.5), f"z={mid['z']:g}")
        check("束面积来自 TDNT", close(t.Ap, 0.00504), f"Ap={t.Ap:g}")
        check("强度来自 TDNT", close(t.fpk, 1860000.0), f"fpk={t.fpk:g}")
        kw = t.prestress_kwargs()
        check("FEM 等效荷载候选可表达",
              kw["elems"] == [1, 2] and close(kw["s"], -0.3)
              and close(kw["e"], -0.2), str(kw)[:180])
    else:
        for name in ("线形识别为 PARABOLIC", "单元链一致", "跨度一致",
                     "端部偏心一致", "抛物线矢高一致", "跨中线与 Midas 一致",
                     "束面积来自 TDNT", "强度来自 TDNT",
                     "FEM 等效荷载候选可表达"):
            check(name, False)

    result.update({
        "status": "LIVE",
        "raw": raw,
        "converted": conv.as_dict(),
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
    print(f"§46: {result['summary']['pass']}/{len(CHECKS)}")
    return 0 if result["summary"]["pass"] == len(CHECKS) else 1


def _post(api: MidasAPI, path: str, body: dict[str, Any]) -> tuple[int, Any]:
    r = api._req("POST", path, body, timeout=120)
    return int(r["status"]), r["data"]


if __name__ == "__main__":
    raise SystemExit(main())
