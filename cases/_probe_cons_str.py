# -*- coding: utf-8 -*-
"""探针：确认 /db/CONS 的 CONSTRAINT 串到底是几位、首位是什么语义。

背景：`frame_a` 对拍里 Midas 侧位移发散到 -5e12，FEM 侧同一节点是 0。
数量级像"某个平动方向完全没有约束"（刚体位移）。怀疑 7 位串 `"0111111"`
被 Midas 截成 6 位 `"011111"`，于是 **DX 被放开、其余全固** —— 正好与"轴力
无处可去"对得上（frame_a 的单元几乎全在 X 方向）。

做法：最小悬臂（2 节点 1 单元、沿 X、根部全固、端部加轴力 P），轴力闭式解
δ = PL/EA。若约束串写对，根部 DX 必须是 0 且端部 δ 与闭式解同值；写错时
根部会跑、或者根部跑不了但端部位移量级离谱。逐串试，一次定论。
"""

from __future__ import annotations

import json
import sys
import warnings
from pathlib import Path

warnings.filterwarnings("ignore")
ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

TONF = 9806.65
E_PA = 3.0e10            # 3e10 Pa
E_TONF = E_PA / TONF     # TONF/m²
A_SEC = 0.4 * 0.6        # m²
L = 2.0                  # m
P_TONF = 1.0             # TONF
DELTA = P_TONF * TONF * L / (E_PA * A_SEC)   # m，纯轴力闭式解


def rows_of(data):
    if isinstance(data, dict):
        for v in data.values():
            if isinstance(v, dict) and "HEAD" in v and "DATA" in v:
                return [dict(zip(v["HEAD"], r)) for r in v["DATA"]]
    return []


def build(api, cs: str, doc: Path) -> None:
    api._req("POST", "/doc/new", {}, timeout=60)
    api._req("POST", "/db/MATL", {"Assign": {"1": {
        "TYPE": "USER", "NAME": "M1",
        "PARAM": [{"P_TYPE": 2, "ELAST": round(E_TONF, 6), "POISN": 0.2,
                   "THERMAL": 1.0e-5, "DEN": 0.0, "MASS": 0.0}]}}}, timeout=60)
    api._req("POST", "/db/SECT", {"Assign": {"1": {
        "SECTTYPE": "DBUSER", "SECT_NAME": "S1",
        "SECT_BEFORE": {"OFFSET_PT": "CC", "SHAPE": "SB",
                        "USE_SHEAR_DEFORM": False, "USE_WARPING_EFFECT": False,
                        "SECT_I": {"vSIZE": [0.6, 0.4, 0, 0, 0, 0, 0, 0],
                                   "BUILT_FLAG": 0}}}}}, timeout=60)
    api._req("POST", "/db/NODE", {"Assign": {
        "1": {"X": 0.0, "Y": 0.0, "Z": 0.0},
        "2": {"X": L, "Y": 0.0, "Z": 0.0}}}, timeout=60)
    api._req("POST", "/db/ELEM", {"Assign": {"1": {
        "TYPE": "BEAM", "MATL": 1, "SECT": 1, "NODE": [1, 2], "ANGLE": 0.0}}},
        timeout=60)
    api._req("POST", "/db/GRUP", {"Assign": {"1": {
        "NAME": "SG1", "P_TYPE": 0, "N_LIST": [1, 2], "E_LIST": [1]}}}, timeout=60)
    api._req("POST", "/db/BNGR", {"Assign": {"1": {"NAME": "BG1", "AUTOTYPE": 0}}},
             timeout=60)
    api._req("POST", "/db/STLD", {"Assign": {"1": {"NAME": "P1", "TYPE": "D",
                                                   "DESC": "probe"}}}, timeout=60)
    api._req("POST", "/db/LDGR", {"Assign": {"1": {"NAME": "LG1",
                                                   "LCNAME": ["P1"]}}}, timeout=60)
    api._req("POST", "/db/CONS", {"Assign": {"1": {"ITEMS": [
        {"ID": 1, "GROUP_NAME": "BG1", "CONSTRAINT": cs}]}}}, timeout=60)
    api._req("POST", "/db/CNLD", {"Assign": {"2": {"ITEMS": [
        {"ID": 1, "LCNAME": "P1", "GROUP_NAME": "LG1", "FX": P_TONF, "FY": 0.0,
         "FZ": 0.0, "MX": 0.0, "MY": 0.0, "MZ": 0.0}]}}}, timeout=60)
    api._req("POST", "/db/STAG", {"Assign": {"1": {
        "NAME": "CS1", "DURATION": 0.0, "bSV_RSLT": True,
        "ACT_ELEM": [{"GRUP_NAME": "SG1", "AGE": 0.0}],
        "ACT_BNGR": [{"BNGR_NAME": "BG1", "POS": "ORIGINAL"}],
        "ACT_LOAD": [{"LOAD_NAME": "LG1", "DAY": "FIRST"}]}}}, timeout=60)
    api._req("POST", "/doc/saveas", {"Argument": str(doc)}, timeout=60)


def read_disp(api) -> dict[int, dict[str, float]]:
    arg = {"TABLE_NAME": "cmp", "TABLE_TYPE": "DISPLACEMENTG",
           "LOAD_CASE_NAMES": ["P1(ST)"],
           "STYLES": {"FORMAT": "Scientific", "PLACE": 12},
           "COMPONENTS": ["Node", "DX", "DY", "DZ", "RX", "RY", "RZ"],
           "UNIT": {"DIST": "M", "FORCE": "N"}}
    out = {}
    for r in rows_of(api._req("POST", "/post/table", {"Argument": arg},
                              timeout=180)["data"]):
        try:
            nid = int(float(r["Node"]))
        except (KeyError, TypeError, ValueError):
            continue
        out[nid] = {k: float(r.get(k, 0) or 0) for k in
                    ("DX", "DY", "DZ", "RX", "RY", "RZ")}
    return out


def main() -> int:
    from midas_api_client import MidasAPI
    api = MidasAPI(timeout=300)
    print(f"闭式解 δ = PL/EA = {DELTA:.6e} m（P=1 TONF, L=2m, EA=3e10*0.24）\n")
    print(f"{'约束串':<14} {'长度':<6} {'根DX':>13} {'端DX':>15} "
          f"{'端DX/闭式':>11}  判定")
    for cs in ("111111", "0111111", "1111111", "00111111", "1111110"):
        doc = ROOT / "out" / "midas_ext" / f"_probe_cons_{cs}.mcb"
        try:
            build(api, cs, doc)
            r = api._req("POST", "/doc/anal", {}, timeout=300)
            if "complete" not in str(r["data"]).lower():
                print(f"{cs:<14} {len(cs):<6} 分析未接受：{str(r['data'])[:70]}")
                continue
            d = read_disp(api)
        except Exception as exc:                       # noqa: BLE001
            print(f"{cs:<14} {len(cs):<6} 异常：{type(exc).__name__}: {exc}")
            continue
        base_dx = d.get(1, {}).get("DX", float("nan"))
        tip_dx = d.get(2, {}).get("DX", float("nan"))
        ratio = tip_dx / DELTA if DELTA else float("nan")
        ok = (abs(base_dx) < 1e-12 and abs(ratio - 1.0) < 1e-4)
        print(f"{cs:<14} {len(cs):<6} {base_dx:>13.3e} {tip_dx:>15.6e} "
              f"{ratio:>11.4f}  {'✅ 根部固结且位移同闭式解' if ok else '❌'}")
    print("\n注：本探针只判「根部是否真被约束 + 轴力位移是否等于 PL/EA」，"
          "不涉及截面/荷载折算。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
