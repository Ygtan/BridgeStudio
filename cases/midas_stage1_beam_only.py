# -*- coding: utf-8 -*-
"""Midas 阶段 1 参考解（纯悬臂，不含索）——可复现的最小对拍锚点。

为什么单独做这个模型：
``/db/CONS`` 的 key 就是节点号、且记录必须连号，而施工阶段中 ``ACT_BNGR``
在 CS1 以 ``POS=ORIGINAL`` 生效只作用于当时已存在的节点。塔锚节点要等到
CS2 才激活，它在 CS1 拿不到约束；把节点提前挪进 SG1 又会让 Midas 把两端
都在该组的索单元一并提前激活。结果就是"带索的模型"无法在 CS1 复现纯悬臂。

所以阶段 1 用**只含 BEAM 的模型**取真值：几何、材料、截面、荷载与 FEM
算例逐项相同，只是不含索。这样得到的位移与 FEM 的 ``grillage3d`` /
``stage_nl`` 的阶段 1 是同一物理量，可逐位比较。

解析锚点：``UZ = -P L^3 / (3 E I) = -7.936507937e-03 m``

用法::

    C:/Users/user/anaconda3/python.exe cases/midas_stage1_beam_only.py
"""
from __future__ import annotations

import json
import sys
import warnings
from pathlib import Path

warnings.filterwarnings("ignore")

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from midas_api_client import MidasAPI  # noqa: E402

E_BEAM = 2.1e11
NU_BEAM = 0.3
A_BEAM = 0.05
I_BEAM = 0.02
J_BEAM = 0.04
L_BEAM = 10.0
P_LOAD = 100000.0
TONF = 9806.65

UZ_ANALYTIC = -7.936507937e-3
MCB = ROOT / "out" / "midas_live" / "beam_only.mcb"


def rows_of(data) -> list[dict]:
    if isinstance(data, dict):
        for v in data.values():
            if isinstance(v, dict) and "HEAD" in v and "DATA" in v:
                return [dict(zip(v["HEAD"], r)) for r in v["DATA"]]
    return []


def main() -> int:
    api = MidasAPI(timeout=180)
    if "client does not exist" in str(api.get("UNIT")["data"]):
        print("[ABORT] 云端未挂 client：请在 Midas「工具 → API 设置」点「连接」。")
        return 2

    log: list[dict] = []

    def post(path: str, body: dict) -> dict:
        r = api._req("POST", path, body, timeout=120)
        bad = r["status"] >= 400 or "error" in str(r["data"]).lower()
        log.append({"step": path, "status": r["status"], "bad": bad,
                    "data": str(r["data"])[:160]})
        print(f"  {path:12s} {r['status']} {'FAIL' if bad else 'ok'}")
        return r

    post("/doc/new", {})
    # E 必须用 TONF/m²：FORCE=TONF 时力与弹性模量要同时换算，只换力会放大刚度 9806.65 倍
    post("/db/MATL", {"Assign": {"1": {"TYPE": "USER", "NAME": "STEEL_BEAM", "PARAM": [{
        "P_TYPE": 2, "ELAST": round(E_BEAM / TONF, 3), "POISN": NU_BEAM,
        "THERMAL": 0.0, "DEN": 0.0, "MASS": 0.0}]}}})
    post("/db/SECT", {"Assign": {"1": {
        "SECTTYPE": "VALUE", "SECT_NAME": "BEAM_SEC", "CALC_OPT": False,
        "SECT_BEFORE": {"OFFSET_PT": "CC", "SHAPE": "SB",
                        "USE_SHEAR_DEFORM": False, "USE_WARPING_EFFECT": False,
                        "SECT_I": {"vSIZE": [1.0, 1.0, 0, 0, 0, 0, 0, 0],
                                   "BUILT_FLAG": 0,
                                   "STIFF": {"AREA": A_BEAM, "RXX": J_BEAM,
                                             "RYY": I_BEAM, "RZZ": I_BEAM}}}}}})
    post("/db/NODE", {"Assign": {"1": {"X": 0.0, "Y": 0.0, "Z": 0.0},
                                 "2": {"X": L_BEAM, "Y": 0.0, "Z": 0.0}}})
    post("/db/ELEM", {"Assign": {"1": {"TYPE": "BEAM", "MATL": 1, "SECT": 1,
                                       "NODE": [1, 2], "ANGLE": 0.0}}})
    post("/db/GRUP", {"Assign": {"1": {"NAME": "SG1", "P_TYPE": 0,
                                       "N_LIST": [1, 2], "E_LIST": [1]}}})
    post("/db/BNGR", {"Assign": {"1": {"NAME": "BG1", "AUTOTYPE": 0}}})
    # 约束串是 7 位：第 1 位占位，后 6 位 = 6 个自由度
    post("/db/CONS", {"Assign": {"1": {"ITEMS": [
        {"ID": 1, "GROUP_NAME": "BG1", "CONSTRAINT": "0111111"}]}}})
    post("/db/STLD", {"Assign": {"1": {"NAME": "P1", "TYPE": "D",
                                       "DESC": "tip load"}}})
    post("/db/LDGR", {"Assign": {"1": {"NAME": "LG1", "LCNAME": ["P1"]}}})
    # 荷载 key = 节点号：悬臂端是节点 2；FZ 换算成 TONF
    post("/db/CNLD", {"Assign": {"2": {"ITEMS": [{
        "ID": 1, "LCNAME": "P1", "GROUP_NAME": "LG1",
        "FX": 0.0, "FY": 0.0, "FZ": round(-P_LOAD / TONF, 6),
        "MX": 0.0, "MY": 0.0, "MZ": 0.0}]}}})
    post("/db/STAG", {"Assign": {"1": {
        "NAME": "CS1", "DURATION": 0.0, "bSV_RSLT": True,
        "ACT_ELEM": [{"GRUP_NAME": "SG1", "AGE": 0.0}],
        "ACT_BNGR": [{"BNGR_NAME": "BG1", "POS": "ORIGINAL"}],
        "ACT_LOAD": [{"LOAD_NAME": "LG1", "DAY": "FIRST"}]}}})
    # /doc/saveas 给文档磁盘路径：无路径时 /doc/anal 会先弹「另存为」模态框，
    # 那个框会把云端 client 整个冻死（历史三次挂死都是这个机理）
    post("/doc/saveas", {"Argument": str(MCB)})

    r = api._req("POST", "/doc/anal", {}, timeout=300)
    ok = "complete" in str(r["data"]).lower()
    print(f"  /doc/anal   {r['status']} ok={ok}")
    if not ok:
        print("[STOP] 分析未被接受")
        return 3

    def table(ttype: str, comps: list[str]) -> list[dict]:
        arg = {"TABLE_NAME": "cmp", "TABLE_TYPE": ttype,
               "LOAD_CASE_NAMES": ["P1(ST)"],
               "STYLES": {"FORMAT": "Scientific", "PLACE": 12},
               "COMPONENTS": comps, "UNIT": {"DIST": "M", "FORCE": "N"}}
        return rows_of(api._req("POST", "/post/table", {"Argument": arg},
                                timeout=120)["data"])

    disp = table("DISPLACEMENTG", ["Node", "DZ"])
    reac = table("REACTIONG", ["Node", "FZ"])
    uz = next((float(r["DZ"]) for r in disp
               if str(int(float(r.get("Node", 0)))) == "2"), None)
    fz = next((float(r["FZ"]) for r in reac
               if str(int(float(r.get("Node", 0)))) == "1"), None)

    print(f"\n  Midas UZ(tip)  = {uz:.12e}")
    print(f"  解析 UZ(tip)   = {UZ_ANALYTIC:.12e}")
    if uz:
        print(f"  相对解析偏差   = {(uz - UZ_ANALYTIC) / UZ_ANALYTIC:+.3e}")
    print(f"  Midas 反力 FZ  = {fz:.9e}  （施加 {P_LOAD:.0f} N）")

    payload = {
        "model": "BEAM only (1-2), 节点1固定, 节点2 受 -1e5 N",
        "units": {"FORCE": "TONF", "DIST": "M",
                  "note": "E 已同步换算为 TONF/m²，否则刚度放大 9806.65 倍"},
        "midas": {"uz_tip_m": uz, "reaction_fz_N": fz},
        "analytic": {"uz_tip_m": UZ_ANALYTIC, "reaction_fz_N": -P_LOAD},
        "rel": (uz - UZ_ANALYTIC) / UZ_ANALYTIC if uz else None,
        "writes": log,
    }
    (ROOT / "out" / "midas_stage1_beam_only.json").write_text(
        json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    print("\n[saved] out/midas_stage1_beam_only.json")
    return 0


if __name__ == "__main__":
    sys.exit(main())
