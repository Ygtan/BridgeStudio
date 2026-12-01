# -*- coding: utf-8 -*-
"""CB01 两跨连续梁：Midas API 求解 vs FEM 冻结 CSV 对拍。

已在 Midas 中建好模型并分析（out/midas_cb01.mcb）。本脚本只负责：
1. 用 API 读高精度位移/反力/梁内力结果表
2. 读 FEM 冻结 CSV
3. 逐值比对，输出 worst_rel

单位：N, m（与 FEM 冻结 CSV 一致）；TABLE_TYPE 用 DISPLACEMENTG/REACTIONG/BEAMFORCE，
LOAD_CASE_NAMES 必须用 "DL(ST)" 后缀。
"""
import requests, urllib3, json, sys
from pathlib import Path
urllib3.disable_warnings()

BASE = "https://moa-engineers.midasit.cn:443/civil"
KEY = "eyJ1ciI6IiIsInBnIjoiY2l2aWwiLCJjbiI6InZNYmNlby1HUkEifQ.41334e062deacced78a459fc24eb2ef45eda8627459ba335c11d40d2f1c50825"
S = requests.Session(); S.headers.update({"MAPI-Key": KEY}); S.verify = False
ROOT = Path(__file__).resolve().parent


def table(ttype, comps, keys=None):
    arg = {
        "TABLE_NAME": "cmp", "TABLE_TYPE": ttype,
        "UNIT": {"FORCE": "N", "DIST": "M"},
        "STYLES": {"FORMAT": "Scientific", "PLACE": 12},
        "LOAD_CASE_NAMES": ["DL(ST)"],
        "COMPONENTS": comps,
    }
    if keys is not None:
        arg["NODE_ELEMS"] = {"KEYS": keys}
    r = S.post(BASE + "/post/table", json={"Argument": arg}, timeout=40)
    d = r.json()
    if "error" in d:
        raise RuntimeError(f"{ttype}: {d['error']}")
    # response key is TABLE_NAME
    tbl = d.get("cmp") or d.get("Disp") or d.get("Example")
    if tbl is None:
        for v in d.values():
            if isinstance(v, dict) and "DATA" in v:
                tbl = v; break
    if tbl is None:
        raise RuntimeError(f"{ttype}: no table in response: {str(d)[:200]}")
    head = tbl["HEAD"]
    rows = tbl["DATA"]
    return head, rows


def read_fem_disp():
    p = ROOT / "cases/CB01_two_span_continuous_beam/cb01_2span_disp.csv"
    out = {}
    for line in p.read_text(encoding="utf-8").splitlines():
        v = line.split()
        if len(v) < 4:
            continue
        out[int(float(v[0]))] = [float(x) for x in v[1:4]]  # UX, UY, ROTZ
    return out


def cmp_scalar(name, a, b, atol=1e-9, rtol=1e-3):
    d = abs(a - b)
    scale = atol + rtol * max(abs(a), abs(b))
    return {"name": name, "midas": a, "fem": b, "abs": d, "rel": d / max(abs(b), 1e-30), "ok": d <= scale}


def main():
    head, rows = table("DISPLACEMENTG", ["Node", "Load", "DX", "DY", "DZ", "RX", "RY", "RZ"])
    print("DISP HEAD:", head)
    fem = read_fem_disp()
    # Midas: DX,DY,DZ,RX,RY,RZ -> FEM: UX,UY,ROTZ
    checks = []
    for row in rows:
        d = dict(zip(head, row))
        n = int(d["Node"])
        if n not in fem:
            continue
        ux, uy, rotz = float(d["DX"]), float(d["DY"]), float(d["RZ"])
        fux, fuy, frots = fem[n]
        checks.append(cmp_scalar(f"N{n}-UX", ux, fux))
        checks.append(cmp_scalar(f"N{n}-UY", uy, fuy))
        checks.append(cmp_scalar(f"N{n}-ROTZ", rotz, frots))
    bad = [c for c in checks if not c["ok"]]
    # worst_rel 只看量值显著的项（|ref| >= 1e-9），避开数值零的假 100%
    significant = [c for c in checks if abs(c["fem"]) >= 1e-9]
    worst = max(significant, key=lambda c: c["rel"]) if significant else checks[0]
    print(f"\n位移对拍: {len(checks)} 项, {len(bad)} 失败")
    print(f"  worst_rel = {worst['rel']:.6e} @ {worst['name']}  (midas={worst['midas']:.10e}, fem={worst['fem']:.10e})")
    for c in bad[:10]:
        print("  FAIL", c)
    # show a few sample rows
    print("\n  样例 (node, Midas UY, FEM UY):")
    for row in rows[:6]:
        d = dict(zip(head, row)); n = int(d["Node"])
        if n in fem:
            print(f"    {n:3d}  {float(d['DY']):.10e}  {fem[n][1]:.10e}")
    return 0 if not bad else 1


if __name__ == "__main__":
    sys.exit(main())
