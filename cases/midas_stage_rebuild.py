# -*- coding: utf-8 -*-
"""Midas 施工阶段对拍：整套重跑（不修补）。

为什么不用 ``midas_compare_nl_cable_stage.midas_probe``：
该函数的节点编号是 1(固定)-2(悬臂)-3(塔锚)，而 MAPI 的 ``/db/CONS``
**key 就是节点号、且跳号记录被丢弃**（见 findings midas-cons-key），
所以「约束节点 1 和 3」这种编号在 MAPI 里无法表达。这里只改编号、
几何/材料/索长/荷载一律不动：

    原编号                新编号
      1 (0,0,0)  固定  ->  1 (0,0,0)   固定
      2 (10,0,0) 悬臂  ->  3 (10,0,0)  悬臂（自由）
      3 (10,0,6) 塔锚  ->  2 (10,0,6)  塔锚（固定）

同时落定五个静默陷阱（写进去 201 / 语义完全不同）：
  1. ``/doc/saveas`` 给文档磁盘路径，绕开「另存为」模态冻死云端 client
  2. ``/db/CNLD`` key = 节点号（挂悬臂端 3）
  3. ``/db/PTNS`` key = 单元号（索是 2）
  4. ``/db/UNIT FORCE=TONF`` 时 ELAST 也必须用 TONF/m²（力与 E 同时换算）
  5. ``/db/CONS`` key = 节点号，记录必须连号 1..N，约束串是 7 位 ``0111111``

结果读取：施工阶段结果工况名是 ``<工况名>(ST)``，阶段 1 为 ``P1(ST)``、
阶段 2 为 ``PT(ST)``（``P2(ST)``/``CSn(ST)`` 均返回 0 行）。

**当前状态（2026-12-08，见报告 §62）**：本脚本用于探索"带索全模型"的口径，
**阶段 2 未闭环**——
  * ``<LC>(ST)`` 是"最终模型在该工况下的解"，不是施工阶段快照（带索模型里
    ``P1(ST)`` 给 −1.2887e-03 m，正好等于 ``k_beam + EA/H`` 串联刚度的解析解）；
  * 施工阶段快照 ``CS1(CS)/CS2(CS)`` 恒返回 0 行，``.CS`` 结果文件不生成，
    ``STCT.bSAVE_OCS=True`` 也无效；
  * ``PTNS`` 预张力在施工阶段里只到 2.4356e5 N（目标 1.5e6），与 FEM 的
    "目标索力迭代"不同源。
阶段 1 的可回归真值请用 ``cases/midas_stage1_beam_only.py``（纯悬臂模型，
偏差 −1.28e-08），不要用本脚本的 ``P1(ST)``。
"""
from __future__ import annotations

import json
import re
import sys
import time
import warnings
from pathlib import Path

warnings.filterwarnings("ignore")

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from midas_api_client import MidasAPI  # noqa: E402

# ---- 与 FEM 算例完全一致的物理量（SI） ----
E_BEAM = 2.1e11
NU_BEAM = 0.3
A_BEAM = 0.05
I_BEAM = 0.02
J_BEAM = 0.04
E_CABLE = 1.95e11
A_CABLE = 0.002
L_BEAM = 10.0
H_CABLE = 6.0
P_LOAD = 100000.0          # N，阶段 1 悬臂端竖向
T_TARGET = 1.5e6           # N，阶段 2 索力目标

TONF = 9806.65             # 1 TONF = 9806.65 N（Midas 内置换算）

MCB = ROOT / "out" / "midas_live" / "stage_rebuild.mcb"

# 解析锚点（SI）
UZ1_REF = -7.936507937e-3
UZ2_REF = 1.111111111e-1

# 阶段 2 末位移解析值：索力 T 使悬臂端上抬
# 竖向刚度串联：k_beam=3EI/L^3，k_cable=EA/H
EI = E_BEAM * I_BEAM
K_BEAM = 3.0 * EI / L_BEAM ** 3
K_CABLE = E_CABLE * A_CABLE / H_CABLE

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
    "bSAVE_OCS": True,   # 保存施工阶段结果（False 时 .CS 结果文件不生成）
}


def rows_of(data) -> list[dict]:
    if isinstance(data, dict):
        for v in data.values():
            if isinstance(v, dict) and "HEAD" in v and "DATA" in v:
                return [dict(zip(v["HEAD"], r)) for r in v["DATA"]]
    return []


def main() -> int:
    api = MidasAPI(timeout=240)
    probe = api.get("UNIT")
    if "client does not exist" in str(probe["data"]):
        print("[ABORT] 云端未挂上 client：请在 Midas「工具 → API 设置」点「连接」。")
        return 2

    log: list[dict] = []

    def post(path: str, body: dict, timeout: int = 90) -> dict:
        t = time.perf_counter()
        r = api._req("POST", path, body, timeout=timeout)
        el = round(time.perf_counter() - t, 2)
        bad = r["status"] >= 400 or "error" in str(r["data"]).lower()
        log.append({"step": path, "status": r["status"], "elapsed_s": el,
                    "bad": bad, "data": str(r["data"])[:140]})
        print(f"  {path:12s} {r['status']} {'FAIL' if bad else 'ok  '} {el:5.2f}s "
              f"{str(r['data'])[:70]}")
        return r

    print("[1] 新建文档（清空上一次的脏状态）")
    r = post("/doc/new", {}, timeout=240)
    if r["status"] >= 400:
        print("[ABORT] /doc/new 失败")
        return 2

    print("[2] 建模型（重编号版，E 用 TONF/m²）")
    post("/db/UNIT", {"Assign": {"1": {"FORCE": "TONF", "DIST": "M",
                                       "HEAT": "KJ", "TEMPER": "C"}}})
    post("/db/MATL", {"Assign": {
        "1": {"TYPE": "USER", "NAME": "STEEL_BEAM", "PARAM": [{
            "P_TYPE": 2, "ELAST": round(E_BEAM / TONF, 3), "POISN": NU_BEAM,
            "THERMAL": 0.0, "DEN": 0.0, "MASS": 0.0}]},
        "2": {"TYPE": "USER", "NAME": "CABLE_STEEL", "PARAM": [{
            "P_TYPE": 2, "ELAST": round(E_CABLE / TONF, 3), "POISN": 0.3,
            "THERMAL": 0.0, "DEN": 0.0, "MASS": 0.0}]}}})
    post("/db/SECT", {"Assign": {
        "1": {"SECTTYPE": "VALUE", "SECT_NAME": "BEAM_SEC", "CALC_OPT": False,
              "SECT_BEFORE": {"OFFSET_PT": "CC", "SHAPE": "SB",
                              "USE_SHEAR_DEFORM": False, "USE_WARPING_EFFECT": False,
                              "SECT_I": {"vSIZE": [1.0, 1.0, 0, 0, 0, 0, 0, 0],
                                         "BUILT_FLAG": 0,
                                         "STIFF": {"AREA": A_BEAM, "RXX": J_BEAM,
                                                   "RYY": I_BEAM, "RZZ": I_BEAM}}}},
        "2": {"SECTTYPE": "VALUE", "SECT_NAME": "CABLE_SEC", "CALC_OPT": False,
              "SECT_BEFORE": {"OFFSET_PT": "CC", "SHAPE": "SB",
                              "USE_SHEAR_DEFORM": False, "USE_WARPING_EFFECT": False,
                              "SECT_I": {"vSIZE": [1.0, 1.0, 0, 0, 0, 0, 0, 0],
                                         "BUILT_FLAG": 0,
                                         "STIFF": {"AREA": A_CABLE, "RXX": 1e-8,
                                                   "RYY": 1e-8, "RZZ": 1e-8}}}}}})
    # 重编号：1=固定 2=塔锚(10,0,6) 3=悬臂端(10,0,0)
    post("/db/NODE", {"Assign": {
        "1": {"X": 0.0, "Y": 0.0, "Z": 0.0},
        "2": {"X": L_BEAM, "Y": 0.0, "Z": H_CABLE},
        "3": {"X": L_BEAM, "Y": 0.0, "Z": 0.0}}})
    post("/db/ELEM", {"Assign": {
        "1": {"TYPE": "BEAM", "MATL": 1, "SECT": 1, "NODE": [1, 3], "ANGLE": 0.0},
        "2": {"TYPE": "TRUSS", "MATL": 2, "SECT": 2, "NODE": [2, 3], "ANGLE": 0.0}}})
    # 结构组按阶段划分，节点 2（塔锚）留在 SG2，与索同阶段激活。
    post("/db/GRUP", {"Assign": {
        "1": {"NAME": "SG1", "P_TYPE": 0, "N_LIST": [1, 3], "E_LIST": [1]},
        "2": {"NAME": "SG2", "P_TYPE": 0, "N_LIST": [2, 3], "E_LIST": [2]}}})
    # 两个边界组：BG1 在 CS1 激活（节点 1），BG2 在 CS2 激活（节点 2）。
    # 单组方案行不通：BG1 若在 CS1 以 POS=ORIGINAL 生效，只作用于当时已存在的
    # 节点，节点 2 到 CS2 才出现，其约束永远不生效（实测塔锚被索自由下拉
    # 23.08 mm、索力归零）；而把节点 2 挪进 SG1 又会让索被连带提前激活。
    post("/db/BNGR", {"Assign": {"1": {"NAME": "BG1", "AUTOTYPE": 0},
                                 "2": {"NAME": "BG2", "AUTOTYPE": 0}}})
    # 约束：key = 节点号，记录连号 1/2；7 位串第 1 位为占位，后 6 位 = 6 DOF
    post("/db/CONS", {"Assign": {
        "1": {"ITEMS": [{"ID": 1, "GROUP_NAME": "BG1", "CONSTRAINT": "0111111"}]},
        "2": {"ITEMS": [{"ID": 2, "GROUP_NAME": "BG2", "CONSTRAINT": "0111111"}]}}})
    post("/db/STLD", {"Assign": {
        "1": {"NAME": "P1", "TYPE": "D", "DESC": "stage1 tip load"},
        "2": {"NAME": "PT", "TYPE": "PS", "DESC": "pretension PTNS"}}})
    post("/db/LDGR", {"Assign": {
        "1": {"NAME": "LG1", "LCNAME": ["P1"]},
        "2": {"NAME": "LG2", "LCNAME": ["PT"]}}})
    # 节点荷载：key = 节点号 = 3（悬臂端），FZ 换算成 TONF
    post("/db/CNLD", {"Assign": {
        "3": {"ITEMS": [{"ID": 1, "LCNAME": "P1", "GROUP_NAME": "LG1",
                         "FX": 0.0, "FY": 0.0,
                         "FZ": round(-P_LOAD / TONF, 6),
                         "MX": 0.0, "MY": 0.0, "MZ": 0.0}]}}})
    # 张拉：key = 单元号 = 2（TRUSS 索）
    post("/db/PTNS", {"Assign": {
        "2": {"ITEMS": [{"ID": 1, "LCNAME": "PT", "GROUP_NAME": "",
                         "TENSION": round(T_TARGET / TONF, 6)}]}}})
    # DURATION=0：不做时间依存，避免"是否修改持续时间为零"弹框
    post("/db/STAG", {"Assign": {
        "1": {"NAME": "CS1", "DURATION": 0.0, "bSV_RSLT": True,
              "ACT_ELEM": [{"GRUP_NAME": "SG1", "AGE": 0.0}],
              "ACT_BNGR": [{"BNGR_NAME": "BG1", "POS": "ORIGINAL"}],
              "ACT_LOAD": [{"LOAD_NAME": "LG1", "DAY": "FIRST"}]},
        "2": {"NAME": "CS2", "DURATION": 0.0, "bSV_RSLT": True,
              "ACT_ELEM": [{"GRUP_NAME": "SG2", "AGE": 0.0}],
              "ACT_BNGR": [{"BNGR_NAME": "BG2", "POS": "ORIGINAL"}],
              "ACT_LOAD": [{"LOAD_NAME": "LG2", "DAY": "FIRST"}]}}})
    post("/db/STCT", {"Assign": {"1": STCT_NONLINEAR}})

    print("[3] 回读关键表")
    for n in ("NODE", "ELEM", "CONS", "CNLD", "PTNS", "STAG"):
        d = api.get(n)["data"]
        print(f"  {n:5s} {json.dumps(d, ensure_ascii=False)[:200]}")

    print("[4] saveas（给文档磁盘路径，绕开另存为模态）")
    out_mcb = str(MCB)
    r = post("/doc/saveas", {"Argument": out_mcb}, timeout=120)
    print(f"  file? {MCB.exists()} size={MCB.stat().st_size if MCB.exists() else 0}")

    print("[5] 分析")
    t = time.perf_counter()
    try:
        r = api._req("POST", "/doc/anal", {}, timeout=300)
        el = round(time.perf_counter() - t, 2)
        ok = "complete" in str(r["data"]).lower()
        print(f"  /doc/anal {r['status']} {el}s ok={ok} {str(r['data'])[:120]}")
    except Exception as exc:  # noqa: BLE001
        print(f"  /doc/anal EXC {type(exc).__name__} {str(exc)[:120]}")
        return 4
    if not ok:
        print("[STOP] 分析未被接受")
        return 3

    outfile = MCB.with_suffix(".OUT")
    if outfile.exists():
        txt = outfile.read_text(encoding="utf-8", errors="replace")
        for m in re.finditer(r"NUMBER OF VALID DOFS[^\n]*", txt):
            print("  " + m.group(0).strip())
        for m in list(re.finditer(r"WARNING : NODE[^\n]*", txt))[:4]:
            print("  " + m.group(0).strip())
        for m in re.finditer(r"CONSTRUCTION STEP NO[^\n]*", txt):
            print("  " + m.group(0).strip())

    print("[6] 读结果")
    got: dict[str, float] = {}

    def table(case: str, ttype: str, comps: list[str], step: str | None = None) -> list[dict]:
        arg = {"TABLE_NAME": "cmp", "TABLE_TYPE": ttype,
               "LOAD_CASE_NAMES": [case],
               "STYLES": {"FORMAT": "Scientific", "PLACE": 12},
               "COMPONENTS": comps,
               "UNIT": {"DIST": "M", "FORCE": "N"}}
        if ttype == "DISPLACEMENTG":
            arg["DISP_OPT"] = "Accumulative"
        if step:
            # 施工阶段结果：工况名后缀是 (CS) 而不是 (ST)，且需 OPT_CS + STAGE_STEP
            arg["OPT_CS"] = True
            arg["STAGE_STEP"] = [step]
        return rows_of(api._req("POST", "/post/table", {"Argument": arg},
                                timeout=120)["data"])

    # 施工阶段快照优先；(CS) 取不到时退回 (ST)（后者是"最终模型"的解，不是阶段快照）
    stage_cases = [("stage1", [("CS1(CS)", "CS1"), ("P1(ST)", None)]),
                   ("stage2", [("CS2(CS)", "CS2"), ("PT(ST)", None)])]
    for label, cases in stage_cases:
        for case, step in cases:
            rows = table(case, "DISPLACEMENTG", ["Node", "DX", "DY", "DZ"], step)
            if not rows:
                print(f"  {case:10s} DISP 0 rows")
                continue
            hit = [r for r in rows if str(int(float(r.get("Node", 0)))) == "3"]
            if hit:
                got[f"uz_{label}"] = float(hit[0]["DZ"])
                print(f"  {case:10s} node3 DZ = {hit[0]['DZ']}  (via {'STAGE' if step else 'ST'})")
            break
        for case, step in cases:
            # TRUSSFORCE 列名是 Force-I / Force-J（不是 Force），实测踩过 KeyError
            rows = table(case, "TRUSSFORCE", ["Elem", "Load", "Force-I"], step)
            if not rows:
                print(f"  {case:10s} TRUSS 0 rows")
                continue
            hit = [r for r in rows if str(int(float(r.get("Elem", 0)))) == "2"]
            if hit:
                got[f"T_{label}"] = float(hit[0]["Force-I"])
                print(f"  {case:10s} elem2 Force-I = {hit[0]['Force-I']}")
            break

    print("\n=== 对拍（Midas 本体 vs 解析锚点） ===")
    refs = (("uz_stage1", UZ1_REF), ("uz_stage2", UZ2_REF), ("T_stage2", T_TARGET))
    for key, ref in refs:
        if key in got:
            rel = (got[key] - ref) / ref if ref else float("nan")
            print(f"  {key:10s} midas={got[key]:.9e}  ref={ref:.9e}  rel={rel:+.3e}")
        else:
            print(f"  {key:10s} 未取到")

    payload = {"model": {"nodes": {1: [0, 0, 0], 2: [L_BEAM, 0, H_CABLE],
                                   3: [L_BEAM, 0, 0]},
                         "elem": {1: "BEAM 1-3", 2: "TRUSS 2-3"},
                         "rebar_reason": "CONS key=节点号且跳号丢弃 -> 约束节点须连号"},
                "values": got, "refs": {"uz1": UZ1_REF, "uz2": UZ2_REF, "T": T_TARGET},
                "stct": STCT_NONLINEAR, "writes": log}
    (ROOT / "out" / "midas_stage_rebuild_result.json").write_text(
        json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"\n[saved] out/midas_stage_rebuild_result.json")
    return 0


if __name__ == "__main__":
    sys.exit(main())
