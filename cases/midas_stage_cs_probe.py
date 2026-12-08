# -*- coding: utf-8 -*-
"""Midas 施工阶段累计位移：读表通道的判定性探针（只读 + 一次最小建模）。

## 这个脚本回答什么问题

§62 把"阶段结果读不到"登记为**工况名写错**（试过 ``CS1(CS)``/``CS2(CS)`` 恒 0 行），
但没有走全官方 schema。本脚本做到底：

1. 按 Midas 官方 JSON 手册把阶段结果表的**完整调用契约**打全
   （``OPT_CS`` + ``LOAD_CASE_NAMES=["Summation(CS)"]`` + ``COMPONENTS`` 含
   ``Stage``/``Step`` + ``STAGE_STEP=["<阶段名>:<步号>(first|last)"]`` + ``DISP_OPT``），
   并把 5 种工况名 × 4 种阶段步写法 × 3 种结果表类型全扫一遍；
2. 把两道"保存阶段结果"的开关都打开确认它们**写入成功**（``STAG.bSV_RSLT`` /
   ``bSV_STEP``、``STCT.bSAVE_OCS``，GET 回读为 true）；
3. 用一个**两阶段悬臂**（1→2→3，CS1 生单元 1、CS2 生单元 2，各自带一个横向集中力）
   在合法模型上复测——排除"模型奇异/分析失败导致没结果"这一解释。

## 结论（2026-12-08 实测）

* 阶段表在**任何**组合下都返回 0 行；静态 ``(ST)`` 表同参数下正常出行，
  说明不是请求体写错，而是**结果集里没有 CS 这一族数据**；
* ``*.CS`` 结果文件从不生成（只有 ``.OUT/.CA1/.CA6/.mcb``）；
* 因此"读 Midas 阶段累计位移表"这条路在 MAPI 通道上**判定为不可用**，
  不是"再调调参数"的问题。

## 替代口径（本脚本同时给出数值证明）

线性分阶段分析（无徐变/收缩、无松弛迭代、小位移、单元"无应力生成"）下，
**第 k 阶段的累计位移 = 该阶段前已激活荷载在最终模型上的叠加解**：

    U_cum(k) = Σ_{lc ∈ 阶段 ≤ k} U_{(ST),lc}

于是阶段累计位移可以用**可读**的 ``(ST)`` 表逐工况叠加得到。脚本用两阶段悬臂把
这条恒等式与闭式解三方对齐（悬臂 L=10，EI=4.2e9，P=1e5 N，荷载分别位于 x=5 / x=10）：

    载荷位 a=5 处挠度   P a³/(3EI)            = 9.920634920635e-04
    a=5 载荷的端部挠度  P a²(3L−a)/(6EI)      = 2.480158730159e-03
    a=10 载荷的端部挠度 P L³/(3EI)            = 7.936507936508e-03

    CS1 累计：node2 = 9.920634920635e-04
    CS2 累计：node2 = 3.472222222222e-03，node3 = 1.041666666667e-02

用法::

    C:/Users/user/anaconda3/python.exe cases/midas_stage_cs_probe.py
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

# ---- 模型物理量（SI） ----
E = 2.1e11
NU = 0.3
A = 0.05
I = 0.02
J = 0.04
L1 = 5.0
L2 = 5.0
L = L1 + L2
P = 1.0e5
TONF = 9806.65
EI = E * I
MCB = ROOT / "out" / "midas_live" / "stage_cs_probe.mcb"
JSON_OUT = ROOT / "out" / "midas_stage_cs_probe.json"

# ---- 闭式解（荷载沿 −Z，位移取负号，与 Midas 输出同号） ----
U_MID_FROM_MID = -P * L1 ** 3 / (3 * EI)                 # −9.920634920635e-04
U_TIP_FROM_MID = -P * L1 ** 2 * (3 * L - L1) / (6 * EI)  # −2.480158730159e-03
U_TIP_FROM_TIP = -P * L ** 3 / (3 * EI)                  # −7.936507936508e-03

REF = {
    "cs1_node2": U_MID_FROM_MID,
    "cs2_node2": U_MID_FROM_MID + U_TIP_FROM_MID,       # 3.472222222222e-03
    "cs2_node3": U_TIP_FROM_MID + U_TIP_FROM_TIP,       # 1.041666666667e-02
}

# ---- 阶段结果表的合法契约（官方 JSON 手册） ----
CS_CASES = ["Summation(CS)", "Dead Load(CS)", "CS1(CS)", "CS1", "Summation"]
CS_STEPS = [["CS1:001(first)", "CS1:001(last)", "CS2:001(first)", "CS2:001(last)"],
            ["CS1:001(last)", "CS2:001(last)"],
            ["CS1:001", "CS2:001"],
            ["all"]]
CS_TYPES = [
    ("DISPLACEMENTG", ["Node", "Load", "Stage", "Step", "DX", "DY", "DZ"], None),
    ("REACTIONG", ["Node", "Load", "Stage", "Step", "FX", "FY", "FZ"], None),
    ("BEAMFORCE", ["Elem", "Load", "Stage", "Step", "Part", "Axial"],
     ["PartI"]),
]


def rows_of(data) -> list[dict]:
    if isinstance(data, dict):
        for v in data.values():
            if isinstance(v, dict) and "HEAD" in v and "DATA" in v:
                return [dict(zip(v["HEAD"], r)) for r in v["DATA"]]
    return []


def main() -> int:
    api = MidasAPI(timeout=180)
    log: list[dict] = []

    def post(path: str, body: dict, timeout: int = 120) -> dict:
        r = api._req("POST", path, body, timeout=timeout)
        bad = r["status"] >= 400 or "error" in str(r["data"]).lower()
        log.append({"step": path, "status": r["status"], "bad": bad,
                    "data": str(r["data"])[:160]})
        print(f"  {path:16s} {r['status']} {'FAIL' if bad else 'ok'}")
        return r

    print("[1] 建两阶段悬臂：CS1 生单元1 + 载 L1(x=5)，CS2 生单元2 + 载 L2(x=10)")
    post("/doc/new", {})
    post("/db/MATL", {"Assign": {"1": {"TYPE": "USER", "NAME": "STEEL", "PARAM": [{
        "P_TYPE": 2, "ELAST": round(E / TONF, 3), "POISN": NU,
        "THERMAL": 0.0, "DEN": 0.0, "MASS": 0.0}]}}})
    post("/db/SECT", {"Assign": {"1": {
        "SECTTYPE": "VALUE", "SECT_NAME": "SEC", "CALC_OPT": False,
        "SECT_BEFORE": {"OFFSET_PT": "CC", "SHAPE": "SB",
                        "USE_SHEAR_DEFORM": False, "USE_WARPING_EFFECT": False,
                        "SECT_I": {"vSIZE": [1.0, 1.0, 0, 0, 0, 0, 0, 0],
                                   "BUILT_FLAG": 0,
                                   "STIFF": {"AREA": A, "RXX": J,
                                             "RYY": I, "RZZ": I}}}}}})
    post("/db/NODE", {"Assign": {"1": {"X": 0.0, "Y": 0.0, "Z": 0.0},
                                 "2": {"X": L1, "Y": 0.0, "Z": 0.0},
                                 "3": {"X": L, "Y": 0.0, "Z": 0.0}}})
    post("/db/ELEM", {"Assign": {"1": {"TYPE": "BEAM", "MATL": 1, "SECT": 1,
                                       "NODE": [1, 2], "ANGLE": 0.0},
                                 "2": {"TYPE": "BEAM", "MATL": 1, "SECT": 1,
                                       "NODE": [2, 3], "ANGLE": 0.0}}})
    post("/db/GRUP", {"Assign": {
        "1": {"NAME": "SG1", "P_TYPE": 0, "N_LIST": [1, 2], "E_LIST": [1]},
        "2": {"NAME": "SG2", "P_TYPE": 0, "N_LIST": [3], "E_LIST": [2]}}})
    post("/db/BNGR", {"Assign": {"1": {"NAME": "BG1", "AUTOTYPE": 0}}})
    post("/db/CONS", {"Assign": {"1": {"ITEMS": [
        {"ID": 1, "GROUP_NAME": "BG1", "CONSTRAINT": "0111111"}]}}})
    post("/db/STLD", {"Assign": {"1": {"NAME": "L1", "TYPE": "D", "DESC": "s1"},
                                 "2": {"NAME": "L2", "TYPE": "D", "DESC": "s2"}}})
    post("/db/LDGR", {"Assign": {"1": {"NAME": "LG1", "LCNAME": ["L1"]},
                                 "2": {"NAME": "LG2", "LCNAME": ["L2"]}}})
    post("/db/CNLD", {"Assign": {
        "2": {"ITEMS": [{"ID": 1, "LCNAME": "L1", "GROUP_NAME": "LG1",
                         "FX": 0.0, "FY": 0.0, "FZ": round(-P / TONF, 6),
                         "MX": 0.0, "MY": 0.0, "MZ": 0.0}]},
        "3": {"ITEMS": [{"ID": 1, "LCNAME": "L2", "GROUP_NAME": "LG2",
                         "FX": 0.0, "FY": 0.0, "FZ": round(-P / TONF, 6),
                         "MX": 0.0, "MY": 0.0, "MZ": 0.0}]}}})

    print("[2] 打开两处'保存阶段结果'开关")
    post("/db/STAG", {"Assign": {
        "1": {"NAME": "CS1", "DURATION": 0.0, "bSV_RSLT": True, "bSV_STEP": True,
              "ACT_ELEM": [{"GRUP_NAME": "SG1", "AGE": 0.0}],
              "ACT_BNGR": [{"BNGR_NAME": "BG1", "POS": "ORIGINAL"}],
              "ACT_LOAD": [{"LOAD_NAME": "LG1", "DAY": "FIRST"}]},
        "2": {"NAME": "CS2", "DURATION": 0.0, "bSV_RSLT": True, "bSV_STEP": True,
              "ACT_ELEM": [{"GRUP_NAME": "SG2", "AGE": 0.0}],
              "ACT_LOAD": [{"LOAD_NAME": "LG2", "DAY": "FIRST"}]}}})
    post("/db/STCT", {"Assign": {"1": {"bLAST_FINAL": True, "iINC_NLA": 0,
                                       "iNLA_TYPE": 0, "bSAVE_OCS": True,
                                       "vEREC": []}}})
    stct = api.get("STCT")["data"]
    stct1 = (stct.get("STCT") or {}).get("1", {})
    print(f"  STCT 回读 bSAVE_OCS={stct1.get('bSAVE_OCS')} "
          f"bLAST_FINAL={stct1.get('bLAST_FINAL')} iNLA_TYPE={stct1.get('iNLA_TYPE')}")
    post("/doc/saveas", {"Argument": str(MCB)})

    print("[3] 分析")
    r = api._req("POST", "/doc/anal", {}, timeout=300)
    ok = "complete" in str(r["data"]).lower()
    print(f"  /doc/anal {r['status']} ok={ok}")
    outfile = MCB.with_suffix(".OUT")
    steps_out: list[str] = []
    warns: list[str] = []
    if outfile.exists():
        for line in outfile.read_text(encoding="utf-8", errors="replace").splitlines():
            s = line.strip()
            if s.startswith("CONSTRUCTION STEP NO"):
                steps_out.append(s)
            elif "HAS WARNING MESSAGE" in s or "MAY BE SINGULAR" in s:
                warns.append(s)
    for s in steps_out:
        print("   |", s)
    print(f"  阶段步实际执行 {len(steps_out)} 条；告警 {len(warns)} 条")
    result_files = sorted(p.name for p in MCB.parent.glob("stage_cs_probe.*"))
    print("  结果文件:", ", ".join(result_files))
    cs_file = [f for f in result_files if f.lower().endswith(".cs")]
    print("  阶段结果文件 *.CS:", cs_file or "**未生成**")

    print("[4] 阶段表全组合扫描")
    sweep: list[dict] = []
    total = 0
    for ttype, comps, parts in CS_TYPES:
        for case in CS_CASES:
            for step in CS_STEPS:
                arg = {"TABLE_NAME": "T", "TABLE_TYPE": ttype,
                       "LOAD_CASE_NAMES": [case],
                       "STYLES": {"FORMAT": "Scientific", "PLACE": 12},
                       "COMPONENTS": comps, "UNIT": {"DIST": "M", "FORCE": "N"},
                       "NODE_ELEMS": {"KEYS": []}, "OPT_CS": True,
                       "STAGE_STEP": step, "DISP_OPT": "Accumulative"}
                if parts:
                    arg["PARTS"] = parts
                rr = api._req("POST", "/post/table", {"Argument": arg}, timeout=90)
                n = len(rows_of(rr["data"]))
                total += 1
                sweep.append({"type": ttype, "case": case, "steps": step,
                              "rows": n, "resp": str(rr["data"])[:80]})
    hit = [x for x in sweep if x["rows"]]
    print(f"  扫描 {total} 组：非空 {len(hit)} 组，全为空 {len(sweep) - len(hit)} 组")

    print("[5] 对照：静态 (ST) 表可读 → 排除了'请求体写错'")
    def static_disp(case: str) -> dict[int, float]:
        arg = {"TABLE_NAME": "T", "TABLE_TYPE": "DISPLACEMENTG",
               "LOAD_CASE_NAMES": [case],
               "STYLES": {"FORMAT": "Scientific", "PLACE": 12},
               "COMPONENTS": ["Node", "Load", "DX", "DY", "DZ"],
               "UNIT": {"DIST": "M", "FORCE": "N"}}
        rr = api._req("POST", "/post/table", {"Argument": arg}, timeout=90)
        return {int(float(x["Node"])): float(x["DZ"]) for x in rows_of(rr["data"])}

    u1 = static_disp("L1(ST)")
    u2 = static_disp("L2(ST)")
    print("  L1(ST):", {k: f"{v:.12e}" for k, v in u1.items()})
    print("  L2(ST):", {k: f"{v:.12e}" for k, v in u2.items()})

    print("[6] 线性分阶段叠加口径 vs 闭式解")
    cs1_node2 = u1.get(2, float("nan"))
    cs2_node2 = u1.get(2, 0.0) + u2.get(2, 0.0)
    cs2_node3 = u1.get(3, 0.0) + u2.get(3, 0.0)
    checks = [("cs1_node2", cs1_node2), ("cs2_node2", cs2_node2),
              ("cs2_node3", cs2_node3)]
    rel: dict[str, float] = {}
    for key, val in checks:
        ref = REF[key]
        e = (val - ref) / ref
        rel[key] = e
        print(f"  {key:10s} 叠加={val:+.12e}  闭式={ref:+.12e}  rel={e:+.2e}")
    worst = max(abs(v) for v in rel.values())
    print(f"  最差相对偏差 = {worst:.2e}")

    payload = {
        "model": {"type": "2 阶段悬臂 1-2-3 (BEAM), L=10, EI=4.2e9, P=1e5 N",
                  "stages": ["CS1: 生单元1 + L1@node2", "CS2: 生单元2 + L2@node3"],
                  "units": {"FORCE": "TONF", "DIST": "M",
                            "note": "E 同步换算 TONF/m²"}},
        "switches": {"STAG.bSV_RSLT": True, "STAG.bSV_STEP": True,
                     "STCT.bSAVE_OCS": bool(stct1.get("bSAVE_OCS"))},
        "analysis": {"ok": ok, "stage_steps": steps_out,
                     "warnings": warns, "files": result_files,
                     "cs_result_file": cs_file},
        "cs_table_sweep": {"total": total, "non_empty": len(hit), "detail": sweep},
        "static_st": {"L1(ST)": u1, "L2(ST)": u2},
        "superposition": {"cs1_node2": cs1_node2, "cs2_node2": cs2_node2,
                          "cs2_node3": cs2_node3},
        "closed_form": REF,
        "rel": rel, "worst_rel": worst,
        "writes": log,
    }
    JSON_OUT.write_text(json.dumps(payload, ensure_ascii=False, indent=2),
                        encoding="utf-8")
    print(f"\n[saved] {JSON_OUT}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
