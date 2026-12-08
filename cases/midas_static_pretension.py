# -*- coding: utf-8 -*-
"""Midas 阶段 2 对拍：用 TRUSS + 温度初应变等价于“无应力索长 L0”。

为什么走这条路
--------------
阶段 2 在 Midas 上有三条路都堵了：
  * ``PTNS`` 预张力 + 施工阶段 —— 阶段 1 索内已有张力，净张力只到 2.44e5 N；
  * 读 ``CS1(CS)`` 阶段快照 —— ``.CS`` 结果文件根本不生成（``bSAVE_OCS`` 无效）；
  * ``TYPE=TENSTR`` + ``NON_LEN`` —— 分析被拒：
    ``CABLE ELEMENT NO : 2 HAVE NO WEIGHT DENSITY``（材料级 DEN/MASS 全填仍报）。

第三条只差一个“单元级重量密度”字段名。但那个字段对**物理结果没有影响**：
自重工况不激活时，它只是个占位输入。所以换成等效表达：

    TRUSS 单元 + 温度荷载 ΔT，使  ε₀ = α·ΔT = L0/L − 1

初应变与“无应力索长短于现长得出的张力”是同一个物理量（``N = EA(ε − ε₀)``），
而且 TRUSS 没有重量密度这个强制字段。

另外只建**一个**施工阶段（CS1 激活全部），于是 ``P2(ST)`` 就是全模型静力解
本身，不需要阶段快照——阶段 2 的三条阻塞同时消失。

解析锚点（线性精确解）
----------------------
    k_beam = 3EI/L³ = 1.26e7 N/m
    T      = EA(u + P/k) / (L0 + EA/k)     ,  u = H − L0
    d      = (T − P)/k
与 FEM ``stage_nl`` 的成桥态是同一组方程。

两个变体（应变参考系之差，实测 0.36%）
--------------------------------------
    FEM stage_nl   : T = EA (Lf − L0)/L0            —— 参考无应力索长
    Midas 线性温度  : T = EA [(Lf − L)/L − αΔT]     —— 参考原始长度 L

索内应变已达 2.2%，两式不可互换，故：

* **A**：``ΔT = (L0/L − 1)/α``，把 FEM 的物理输入原样喂给 Midas
  → 得到 −0.36% 的系统差，且该差可由 Midas 自身闭式**先验预测**（实测/预测 1.2e-5）；
* **B**：按 Midas 自身参考系标定到同一平衡态 → 应精确复现解析解（实测 1.7e-9）。

A 证明差异来源，B 证明模型接线与单位无遗留错误。两者都必须报，不能只报 B。

用法::

    C:/Users/user/anaconda3/python.exe cases/midas_static_pretension.py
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

# ---- 与 FEM 算例逐项相同的常量 -------------------------------------------
E_BEAM, NU_BEAM = 2.1e11, 0.3
A_BEAM, I_BEAM, J_BEAM = 0.05, 0.02, 0.04
E_CABLE, A_CABLE, NU_CABLE = 1.95e11, 0.002, 0.3
L_BEAM, H_CABLE = 10.0, 6.0
P_LOAD = 100000.0
T_TARGET = 1.5e6                      # FEM 目标索力
TONF = 9806.65
ALPHA_CABLE = 1.2e-5                  # 只在温度等效里用，与 FEM 无关

# FEM 侧锚点（来自 midas_compare_nl_cable_stage.py 的 --offline 输出）
FEM_STAGE_NL_UZ2 = 1.111000e-01
FEM_STAGE_NL_T2 = 1.499980e6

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

    # ---- 解析锚点 --------------------------------------------------------
    k_beam = 3.0 * E_BEAM * I_BEAM / L_BEAM ** 3
    EA = E_CABLE * A_CABLE
    # FEM 用的 L0：目标 T=1.5e6 对应端部上抬 d2（成桥态）
    d2_target = (T_TARGET - P_LOAD) / k_beam
    L0 = (H_CABLE - d2_target) / (1.0 + T_TARGET / EA)
    u = H_CABLE - L0
    T_ana = EA * (u + P_LOAD / k_beam) / (L0 + EA / k_beam)
    d_ana = (T_ana - P_LOAD) / k_beam

    # 应变参考系差异（本轮实测出的关键点）：
    #   FEM stage_nl : T = EA (Lf − L0)/L0      —— 参考无应力索长
    #   Midas 线性温度: T = EA [(Lf − L)/L − αΔT] —— 参考原始长度 L
    # 索内应变已达 2.2%，两式不可互换。所以给出两组 ΔT：
    #   A) 由 FEM 的 L0 直接换算  ΔT = (L0/L − 1)/α
    #      → 物理输入完全相同，差异应恰好等于“参考系差”
    #   B) 按 Midas 自身参考系标定到同一平衡态 T = 1.5e6
    #      → 若差异确系参考系所致，B 应精确复现解析解
    dT_A = (L0 / H_CABLE - 1.0) / ALPHA_CABLE
    # Midas 线性温度平衡式推导（Lf = L − d，d = (T − P)/k）：
    #   T = EA[(Lf − L)/L − αΔT] = EA[−d/L + s],  s = −αΔT
    #   => T(1 + EA/(kL)) = EA·s + (EA/L)(P/k)
    #   => s = [T(1 + EA/(kL)) − (EA/L)(P/k)] / EA
    # 注意：这里的 L 是**索长** H_CABLE，不是梁长 L_BEAM（踩过一次）
    s_B = (T_TARGET * (1.0 + EA / (k_beam * H_CABLE))
           - (EA / H_CABLE) * (P_LOAD / k_beam)) / EA
    dT_B = -s_B / ALPHA_CABLE
    print(f"L0 = {L0:.9f} m   (L0/L = {L0 / H_CABLE:.9f})")
    print(f"解析锚点: UZ = {d_ana:+.9e} m , T = {T_ana:.9e} N")
    print(f"ΔT(A) 由 FEM 的 L0 换算  = {dT_A:.4f} °C")
    print(f"ΔT(B) 按 Midas 参考系标定 = {dT_B:.4f} °C  (差 {abs(dT_B - dT_A):.3f} °C)\n")

    results: dict[str, dict] = {}

    def run_variant(tag: str, dT: float, mcb: Path) -> dict:
        log: list[dict] = []

        def post(path: str, body: dict) -> dict:
            r = api._req("POST", path, body, timeout=120)
            bad = r["status"] >= 400 or "error" in str(r["data"]).lower()
            log.append({"step": path, "status": r["status"], "bad": bad,
                        "data": str(r["data"])[:200]})
            print(f"  [{tag}] {path:12s} {r['status']} {'FAIL' if bad else 'ok'}"
                  f"{'' if not bad else '  ' + str(r['data'])[:110]}")
            return r

        post("/doc/new", {})
        # E 必须用 TONF/m²：FORCE=TONF 时力与弹性模量要同时换算
        post("/db/MATL", {"Assign": {
            "1": {"TYPE": "USER", "NAME": "STEEL_BEAM", "PARAM": [{
                "P_TYPE": 2, "ELAST": round(E_BEAM / TONF, 3), "POISN": NU_BEAM,
                "THERMAL": ALPHA_CABLE, "DEN": 0.0, "MASS": 0.0}]},
            "2": {"TYPE": "USER", "NAME": "CABLE_STEEL", "PARAM": [{
                "P_TYPE": 2, "ELAST": round(E_CABLE / TONF, 3), "POISN": NU_CABLE,
                "THERMAL": ALPHA_CABLE, "DEN": 0.0, "MASS": 0.0}]}}})
        post("/db/SECT", {"Assign": {
            "1": {"SECTTYPE": "VALUE", "SECT_NAME": "BEAM_SEC", "CALC_OPT": False,
                  "SECT_BEFORE": {"OFFSET_PT": "CC", "SHAPE": "SB",
                                  "USE_SHEAR_DEFORM": False,
                                  "USE_WARPING_EFFECT": False,
                                  "SECT_I": {"vSIZE": [1.0, 1.0, 0, 0, 0, 0, 0, 0],
                                             "BUILT_FLAG": 0,
                                             "STIFF": {"AREA": A_BEAM, "RXX": J_BEAM,
                                                       "RYY": I_BEAM, "RZZ": I_BEAM}}}},
            "2": {"SECTTYPE": "VALUE", "SECT_NAME": "CABLE_SEC", "CALC_OPT": False,
                  "SECT_BEFORE": {"OFFSET_PT": "CC", "SHAPE": "SB",
                                  "USE_SHEAR_DEFORM": False,
                                  "USE_WARPING_EFFECT": False,
                                  "SECT_I": {"vSIZE": [1.0, 1.0, 0, 0, 0, 0, 0, 0],
                                             "BUILT_FLAG": 0,
                                             "STIFF": {"AREA": A_CABLE, "RXX": 1e-8,
                                                       "RYY": 1e-8, "RZZ": 1e-8}}}}}})
        post("/db/NODE", {"Assign": {
            "1": {"X": 0.0, "Y": 0.0, "Z": 0.0},
            "2": {"X": L_BEAM, "Y": 0.0, "Z": H_CABLE},
            "3": {"X": L_BEAM, "Y": 0.0, "Z": 0.0}}})
        # 索用 TRUSS（不是 TENSTR）：TRUSS 不要“单元重量密度”，且支持温度荷载
        post("/db/ELEM", {"Assign": {
            "1": {"TYPE": "BEAM", "MATL": 1, "SECT": 1, "NODE": [1, 3], "ANGLE": 0.0},
            "2": {"TYPE": "TRUSS", "MATL": 2, "SECT": 2, "NODE": [2, 3],
                  "ANGLE": 0.0}}})
        post("/db/GRUP", {"Assign": {"1": {"NAME": "SG1", "P_TYPE": 0,
                                           "N_LIST": [1, 2, 3], "E_LIST": [1, 2]}}})
        post("/db/BNGR", {"Assign": {"1": {"NAME": "BG1", "AUTOTYPE": 0}}})
        # CONS 的 key 是节点号，且记录必须连号 1/2 -> 节点 1、2 可同时约束
        post("/db/CONS", {"Assign": {
            "1": {"ITEMS": [{"ID": 1, "GROUP_NAME": "BG1", "CONSTRAINT": "0111111"}]},
            "2": {"ITEMS": [{"ID": 2, "GROUP_NAME": "BG1", "CONSTRAINT": "0111111"}]}}})
        post("/db/STLD", {"Assign": {"1": {"NAME": "P2", "TYPE": "D",
                                           "DESC": "P + pretension"}}})
        post("/db/LDGR", {"Assign": {"1": {"NAME": "LG1", "LCNAME": ["P2"]}}})
        post("/db/CNLD", {"Assign": {"3": {"ITEMS": [{
            "ID": 1, "LCNAME": "P2", "GROUP_NAME": "LG1",
            "FX": 0.0, "FY": 0.0, "FZ": round(-P_LOAD / TONF, 6),
            "MX": 0.0, "MY": 0.0, "MZ": 0.0}]}}})
        # 温度荷载 key = 单元号（字段校验在前：错字段报 Wrong Field，错键报 Wrong Key）
        etmp = post("/db/ETMP", {"Assign": {"2": {"ITEMS": [{
            "ID": 1, "LCNAME": "P2", "GROUP_NAME": "LG1",
            "TEMP": round(dT, 4)}]}}})
        if "error" in str(etmp["data"]).lower():
            print(f"  [{tag}] ETMP 写入被拒：{str(etmp['data'])[:140]}")
            return {"error": "ETMP rejected", "writes": log}

        post("/db/STAG", {"Assign": {"1": {
            "NAME": "CS1", "DURATION": 0.0, "bSV_RSLT": True,
            "ACT_ELEM": [{"GRUP_NAME": "SG1", "AGE": 0.0}],
            "ACT_BNGR": [{"BNGR_NAME": "BG1", "POS": "ORIGINAL"}],
            "ACT_LOAD": [{"LOAD_NAME": "LG1", "DAY": "FIRST"}]}}})
        post("/doc/saveas", {"Argument": str(mcb)})

        r = api._req("POST", "/doc/anal", {}, timeout=300)
        ok = "complete" in str(r["data"]).lower()
        print(f"  [{tag}] /doc/anal   {r['status']} ok={ok}  {str(r['data'])[:80]}")
        if not ok:
            return {"error": f"anal rejected: {str(r['data'])[:120]}", "writes": log}

        def table(ttype: str, comps: list[str]) -> list[dict]:
            arg = {"TABLE_NAME": "cmp", "TABLE_TYPE": ttype,
                   "LOAD_CASE_NAMES": ["P2(ST)"],
                   "STYLES": {"FORMAT": "Scientific", "PLACE": 12},
                   "COMPONENTS": comps, "UNIT": {"DIST": "M", "FORCE": "N"}}
            return rows_of(api._req("POST", "/post/table", {"Argument": arg},
                                    timeout=120)["data"])

        disp = table("DISPLACEMENTG", ["Node", "DZ"])
        truss = table("TRUSSFORCE", ["Elem", "Force-I"])
        reac = table("REACTIONG", ["Node", "FZ"])
        uz = next((float(x["DZ"]) for x in disp
                   if str(int(float(x.get("Node", 0)))) == "3"), None)
        T = next((float(x["Force-I"]) for x in truss
                  if str(int(float(x.get("Elem", 0)))) == "2"), None)
        fz1 = next((float(x["FZ"]) for x in reac
                    if str(int(float(x.get("Node", 0)))) == "1"), None)
        return {"dT": dT, "uz": uz, "T": T, "reac1": fz1, "writes": log}

    for tag, dT, mcb in (("A", dT_A, ROOT / "out" / "midas_live" / "pretensionA.mcb"),
                         ("B", dT_B, ROOT / "out" / "midas_live" / "pretensionB.mcb")):
        print(f"\n===== 变体 {tag}  ΔT = {dT:.4f} °C =====")
        results[tag] = run_variant(tag, dT, mcb)

    print("\n  ---- 阶段 2（成桥态）三方对拍 ----")
    print(f"  解析（L0 参考）      UZ = {d_ana:+.12e}   T = {T_ana:.9e}")
    print(f"  FEM stage_nl        UZ = {FEM_STAGE_NL_UZ2:+.12e}   T = {FEM_STAGE_NL_T2:.9e}")
    for tag in ("A", "B"):
        x = results[tag]
        if "error" in x:
            print(f"  Midas({tag}) FAIL: {x['error']}")
            continue
        print(f"  Midas({tag})           UZ = {x['uz']:+.12e}   T = {x['T']:.9e}"
              f"   反力1 = {x['reac1']:.9e}")
        if x["uz"]:
            print(f"        vs 解析: UZ {(x['uz'] - d_ana) / d_ana:+.3e}"
                  f"   T {(x['T'] - T_ana) / T_ana:+.3e}"
                  f" || vs FEM: UZ {(x['uz'] - FEM_STAGE_NL_UZ2) / FEM_STAGE_NL_UZ2:+.3e}"
                  f"   T {(x['T'] - FEM_STAGE_NL_T2) / FEM_STAGE_NL_T2:+.3e}")

    payload = {
        "model": "BEAM 1-3 + TRUSS 2-3；节点1/2 固定；温度初应变等价 L0",
        "strain_reference": {
            "fem_stage_nl": "T = EA (Lf - L0)/L0  （参考无应力索长）",
            "midas_linear_temp": "T = EA [(Lf - L)/L - alpha*dT]  （参考原始长度）",
            "note": "索内应变约 2.2%，两种参考系不可互换，这是 A/B 差异的唯一来源",
        },
        "constants": {"L0_m": L0, "L0_over_L": L0 / H_CABLE,
                      "alpha_cable": ALPHA_CABLE, "k_beam": k_beam, "EA_cable": EA},
        "dT_A_from_L0": dT_A, "dT_B_calibrated": dT_B,
        "analytic": {"uz_tip_m": d_ana, "cable_force_N": T_ana},
        "fem_stage_nl": {"uz_tip_m": FEM_STAGE_NL_UZ2, "cable_force_N": FEM_STAGE_NL_T2},
        "midas": {t: {k: v for k, v in results[t].items() if k != "writes"}
                  for t in results},
        "writes": {t: results[t].get("writes", []) for t in results},
    }
    out = ROOT / "out" / "midas_static_pretension.json"
    out.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"\n[saved] {out.relative_to(ROOT)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
