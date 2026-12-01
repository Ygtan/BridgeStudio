# -*- coding: utf-8 -*-
"""CB01 两跨连续梁：Midas API 求解 vs FEM 冻结 CSV 对拍。

本脚本只负责读取高精度位移结果表并与 FEM 冻结 CSV 逐值比对；
建模、保存与分析入口见 midas_batch_compare.py / midas_api_client.py。
API 密钥从被忽略的 midas_api_config.json 读取，禁止硬编码入库。

单位：N, m（与 FEM 冻结 CSV 一致）；TABLE_TYPE 用 DISPLACEMENTG，
LOAD_CASE_NAMES 必须用 "DL(ST)" 后缀。
"""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

from midas_api_client import MidasAPI  # noqa: E402


def table(api: MidasAPI, ttype: str, comps=None):
    arg = {
        "TABLE_NAME": "cmp",
        "TABLE_TYPE": ttype,
        "STYLES": {"FORMAT": "Scientific", "PLACE": 12},
        "LOAD_CASE_NAMES": ["DL(ST)"],
    }
    if comps:
        arg["COMPONENTS"] = comps
    r = api._req("POST", "/post/table", {"Argument": arg})
    d = r["data"]
    if not r["ok"] or "error" in d:
        raise RuntimeError(f"{ttype}: {str(d)[:200]}")
    for v in d.values() if isinstance(d, dict) else []:
        if isinstance(v, dict) and "HEAD" in v and "DATA" in v:
            return v["HEAD"], v["DATA"]
    raise RuntimeError(f"{ttype}: no table in response: {str(d)[:200]}")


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
    return {"name": name, "midas": a, "fem": b, "abs": d,
            "rel": d / max(abs(b), 1e-30), "ok": d <= scale}


def main():
    api = MidasAPI()
    head, rows = table(api, "DISPLACEMENTG",
                       ["Node", "Load", "DX", "DY", "DZ", "RX", "RY", "RZ"])
    print("DISP HEAD:", head)
    fem = read_fem_disp()
    checks = []
    for row in rows:
        d = dict(zip(head, row))
        n = int(d["Node"])
        if n not in fem:
            continue
        checks.append(cmp_scalar(f"N{n}-UX", float(d["DX"]), fem[n][0]))
        checks.append(cmp_scalar(f"N{n}-UY", float(d["DY"]), fem[n][1]))
        checks.append(cmp_scalar(f"N{n}-ROTZ", float(d["RZ"]), fem[n][2]))
    bad = [c for c in checks if not c["ok"]]
    # worst_rel 只看量值显著的项（|ref| >= 1e-9），避开数值零的假 100%
    significant = [c for c in checks if abs(c["fem"]) >= 1e-9]
    worst = max(significant, key=lambda c: c["rel"]) if significant else checks[0]
    print(f"\n位移对拍: {len(checks)} 项, {len(bad)} 失败")
    print(f"  worst_rel = {worst['rel']:.6e} @ {worst['name']}  "
          f"(midas={worst['midas']:.10e}, fem={worst['fem']:.10e})")
    for c in bad[:10]:
        print("  FAIL", c)
    print("\n  样例 (node, Midas UY, FEM UY):")
    for row in rows[:6]:
        d = dict(zip(head, row))
        n = int(d["Node"])
        if n in fem:
            print(f"    {n:3d}  {float(d['DY']):.10e}  {fem[n][1]:.10e}")
    return 0 if not bad else 1


if __name__ == "__main__":
    raise SystemExit(main())
