#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""沉降荷载组 / 组合链 FEM↔Midas 专项对拍（G03 扩展）。

对标 Midas ``/db/STLD`` 沉降工况组 + 荷载组合系数：多个支座沉降工况各自
求解，再按组合系数线性叠加。FEM 侧用 ``solve_2d`` 真跑每个单工况，
``settlement_combo.combine()`` 叠加；解析锚点给出闭式解。

三个沉降工况（两端固结梁，3 节点 / 2 单元）：
- A：右端 node3 竖向 +Δ；
- B：左端 node1 竖向 +Δ；
- C：右端 node3 竖向 −Δ/2。

两条组合链：
- COMB_AB = 1·A + 1·B → 整梁刚体平移 Δ，位移全 Δ、转角 0、内力全 0；
- COMB_AC = 1·A + 0.5·C → 等效右端 +Δ−Δ/4 = 0.75Δ 的单沉降，
  跨中位移 0.375Δ、端反力 12EI·0.75Δ/L³、端矩 6EI·0.75Δ/L²。

验证四层：
1. 解析锚点（刚体平移 + 等效单沉降闭式解）；
2. FEM 单工况真跑 vs 解析；
3. FEM 组合（线性叠加）vs 解析；
4. 叠加原理自洽：combine(A,B) 与直接求解「两端同时沉降」结果逐值一致。

Midas 真跑（``/db/STLD`` 多工况 + 组合）为可选证据：本机 API 在线时由
``--with-midas`` 触发；CI / 离线守卫用解析锚点 + FEM 真跑，不依赖 Midas。
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
CASES = ROOT / "cases"
for p in (CASES, ROOT):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from ansys_bridge import parse_fem_result  # noqa: E402
from bridge_spec import (BridgeSpec, BoundaryDef, ElemDef, ElemTypeDef,  # noqa: E402
                         MaterialDef, NodeDef)
from settlement_combo import (CombinationError, CombinationFactor,  # noqa: E402
                              SettlementCase, assert_linear_regime, combine)
from solve_2d import solve_2d  # noqa: E402

E = 2.0e11
A = 0.01
I = 1.0e-4
H = 1.0
L = 10.0
D = 0.01
OUT = ROOT / "out" / "sdsp_combo"
ATOL = 1e-8
RTOL = 1e-6
CASE = "SDSP_COMBO_2D"

# 工况定义：右端 +Δ、左端 +Δ、右端 −Δ/2
CASE_DEFS = (
    SettlementCase("A", {3: D}),
    SettlementCase("B", {1: D}),
    SettlementCase("C", {3: -D / 2.0}),
)
COMB_AB = CombinationFactor("COMB_AB", {"A": 1.0, "B": 1.0})
COMB_AC = CombinationFactor("COMB_AC", {"A": 1.0, "C": 0.5})


def close(a: float, b: float) -> bool:
    return abs(a - b) <= ATOL + RTOL * max(abs(a), abs(b))


def make_spec(displacements: dict[int, float]) -> BridgeSpec:
    """两端固结梁，指定支座节点竖向位移；其余 dof 仍约束。"""
    boundaries: list[BoundaryDef] = []
    for node in (1, 3):
        boundaries += [
            BoundaryDef(node=node, dofs="1"),
            BoundaryDef(node=node, dofs="2",
                        value=float(displacements.get(node, 0.0))),
            BoundaryDef(node=node, dofs="3"),
        ]
    return BridgeSpec(
        title="sdsp_combo",
        nodes=[NodeDef(id=1, x=0.0, y=0.0),
               NodeDef(id=2, x=L / 2.0, y=0.0),
               NodeDef(id=3, x=L, y=0.0)],
        elements=[ElemDef(id=1, type_id=1, n1=1, n2=2),
                  ElemDef(id=2, type_id=1, n1=2, n2=3)],
        elem_types=[ElemTypeDef(id=1, A=A, I=I, WT=I / (H / 2),
                                WB=I / (H / 2), H=H, mat=1)],
        materials=[MaterialDef(id=1, E=E, alpx=1.2e-5, dens=0.0)],
        boundaries=boundaries,
        gravity=0.0,
    )


def solve_case(sc: SettlementCase) -> tuple[dict, str]:
    dat_name = f"sdsp_{sc.id}.dat"
    res = solve_2d(make_spec(sc.displacements), out_dir=OUT,
                   dat_name=dat_name, timeout=60)
    rp = Path(res.dat_path).with_suffix(".result")
    return parse_fem_result(rp), str(res.dat_path)


def theory_case(delta: float) -> dict:
    """右端单沉降 delta 的闭式解（两端固结梁）。"""
    return {
        "v_mid": delta / 2.0,
        "theta_mid": 1.5 * delta / L,
        "force": 12.0 * E * I * delta / L ** 3,
        "moment": 6.0 * E * I * delta / L ** 2,
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "out" / "midas_sdsp_combo_result.json"))
    ap.add_argument("--with-midas", action="store_true",
                    help="本机 Midas API 在线时追加真跑证据（CI 不传）")
    args = ap.parse_args()

    OUT.mkdir(parents=True, exist_ok=True)
    cases: dict[str, dict] = {}
    dats: dict[str, str] = {}
    for sc in CASE_DEFS:
        cases[sc.id], dats[sc.id] = solve_case(sc)

    assert_linear_regime(cases)
    ab = combine(cases, COMB_AB)
    ac = combine(cases, COMB_AC)

    th_a = theory_case(D)
    th_b = theory_case(D)
    th_c = theory_case(-D / 2.0)
    th_ac_equiv = theory_case(0.75 * D)  # A + 0.5·C 等效右端沉降

    checks: list[tuple[str, bool]] = []

    # 1. FEM 单工况 vs 解析
    for cid, th in (("A", th_a), ("B", th_b), ("C", th_c)):
        disp = cases[cid]["disp"]
        reac = cases[cid]["reaction"]
        checks.append((f"FEM {cid} 跨中位移=解析",
                       close(disp[2]["v"], th["v_mid"])))
        # 左端沉降与右端沉降的跨中转角反号；按解析幅值判定。
        checks.append((f"FEM {cid} 跨中转角=解析幅值",
                       close(abs(disp[2]["rot"]), abs(th["theta_mid"]))))
        checks.append((f"FEM {cid} 端反力=解析",
                       all(close(abs(reac[(n, 2)]), abs(th["force"]))
                           for n in (1, 3))))
        checks.append((f"FEM {cid} 端反力矩=解析",
                       all(close(abs(reac[(n, 3)]), abs(th["moment"]))
                           for n in (1, 3))))

    # 2. COMB_AB：刚体平移，位移全 Δ、转角 0、内力全 0
    ab_disp = ab["disp"]
    ab_reac = ab["reaction"]
    checks.append(("COMB_AB 刚体平移位移=Δ",
                   all(close(ab_disp[n]["v"], D) for n in (1, 2, 3))))
    checks.append(("COMB_AB 刚体平移转角=0",
                   all(abs(ab_disp[n]["rot"]) <= ATOL for n in (1, 2, 3))))
    checks.append(("COMB_AB 刚体平移端反力=0",
                   all(abs(v) <= ATOL for v in ab_reac.values())))

    # 3. COMB_AC：等效 0.75Δ 单沉降
    ac_disp = ac["disp"]
    ac_reac = ac["reaction"]
    checks.append(("COMB_AC 跨中位移=0.375Δ",
                   close(ac_disp[2]["v"], th_ac_equiv["v_mid"])))
    checks.append(("COMB_AC 跨中转角=解析",
                   close(ac_disp[2]["rot"], th_ac_equiv["theta_mid"])))
    checks.append(("COMB_AC 端反力=解析",
                   all(close(abs(ac_reac[(n, 2)]), th_ac_equiv["force"])
                       for n in (1, 3))))
    checks.append(("COMB_AC 端反力矩=解析",
                   all(close(abs(ac_reac[(n, 3)]), th_ac_equiv["moment"])
                       for n in (1, 3))))

    # 4. 叠加原理自洽：combine(A,B) 与直接求解「两端同时 +Δ」逐值一致
    both = parse_fem_result(
        Path(solve_2d(make_spec({1: D, 3: D}), out_dir=OUT,
                      dat_name="sdsp_both.dat", timeout=60).dat_path)
        .with_suffix(".result"))
    checks.append(("叠加自洽 位移=直接解",
                   all(close(ab_disp[n]["v"], both["disp"][n]["v"])
                       and close(ab_disp[n]["rot"], both["disp"][n]["rot"])
                       for n in (1, 2, 3))))
    checks.append(("叠加自洽 反力=直接解",
                   all(close(ab_reac[k], both["reaction"].get(k, 0.0))
                       for k in ab_reac)))

    # 5. 负例：引用未求解工况必须拒绝；线性边界守卫
    try:
        combine(cases, CombinationFactor("BAD", {"A": 1.0, "Z": 1.0}))
        neg1 = False
    except CombinationError:
        neg1 = True
    checks.append(("负例 缺工况引用拒绝", neg1))
    try:
        assert_linear_regime(cases, nonlinear_flags=["GEOM_NL"])
        neg2 = False
    except CombinationError:
        neg2 = True
    checks.append(("负例 非线性边界拒绝", neg2))

    # 可选 Midas 真跑证据
    midas_ev = None
    if args.with_midas:
        try:
            midas_ev = _midas_evidence(COMB_AB, COMB_AC)
        except Exception as ex:  # noqa: BLE001 - 真跑失败降级为可选证据
            midas_ev = {"skipped": True, "reason": str(ex)[:200]}

    worst = 0.0
    for cid, th in (("A", th_a), ("B", th_b), ("C", th_c)):
        worst = max(worst, abs(cases[cid]["disp"][2]["v"] - th["v_mid"])
                    / max(abs(th["v_mid"]), 1.0))
    worst = max(worst, abs(ac_disp[2]["v"] - th_ac_equiv["v_mid"])
                / max(abs(th_ac_equiv["v_mid"]), 1.0))

    def dump(r: dict) -> dict:
        return {
            "disp": {str(k): v for k, v in r["disp"].items()},
            "force": {str(k): v for k, v in r["force"].items()},
            "reaction": {f"{k[0]}-{k[1]}": v for k, v in r["reaction"].items()},
        }

    result = {
        "case": CASE,
        "ok": all(ok for _, ok in checks),
        "checks": len(checks),
        "bad": sum(1 for _, ok in checks if not ok),
        "detail": {name: ok for name, ok in checks},
        "worst_rel": worst,
        "theory": {
            "A": th_a, "B": th_b, "C": th_c,
            "COMB_AC_equiv_0.75D": th_ac_equiv,
            "D": D, "L": L, "EI": E * I,
        },
        "combinations": {
            "COMB_AB": COMB_AB.factors, "COMB_AC": COMB_AC.factors,
        },
        "fem_cases": {cid: dump(cases[cid]) for cid in cases},
        "fem_comb_AB": dump(ab),
        "fem_comb_AC": dump(ac),
        "fem_direct_both": dump(both),
        "dats": dats,
        "midas": midas_ev,
        "mapping": {
            "principle": "U_comb = sum(c_i * U_i)",
            "scope": "linear elastic static only",
            "midas_counterpart": "/db/STLD + load combination factors",
        },
    }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n",
                   encoding="utf-8")
    print(json.dumps(result, ensure_ascii=False))
    return 0 if result["ok"] else 1


def _midas_evidence(combo_ab: CombinationFactor,
                    combo_ac: CombinationFactor) -> dict:
    """可选：本机 Midas 在线时建多工况 + 组合并读结果表。

    API 不通时由调用方捕获异常降级；本函数不吞错，保证证据可追溯。
    """
    from midas_api_client import MidasAPI  # 延迟 import：离线守卫不触发

    api = MidasAPI()
    api.post("/doc/saveas", {"Argument": str(ROOT / "out" / "sdsp_combo_prev.mcb")})
    api.post("/doc/new", {})
    # 与 midas_compare_sdsp.py 同构的材质/截面/节点/单元/约束
    api.post("/db/MATL", {"Assign": {"1": {
        "TYPE": "USER", "NAME": "C_MAT", "PARAM": [
            {"P_TYPE": 2, "ELAST": E, "POISN": 0.3,
             "THERMAL": 1.2e-5, "DEN": 0.0, "MASS": 0.0}]}}})
    api.post("/db/SECT", {"Assign": {"1": {
        "SECTTYPE": "VALUE", "SECT_NAME": "C_SEC", "SECT_BEFORE": {
            "OFFSET_PT": "CC", "SHAPE": "SB", "SECT_I": {
                "vSIZE": [1.0, 1.0, 0, 0, 0, 0, 0, 0],
                "STIFF": {"AREA": A, "RXX": 2e-4, "RYY": I, "RZZ": I}}}}}})
    api.post("/db/NODE", {"Assign": {
        "1": {"X": 0, "Y": 0, "Z": 0},
        "2": {"X": L / 2, "Y": 0, "Z": 0},
        "3": {"X": L, "Y": 0, "Z": 0}}})
    api.post("/db/ELEM", {"Assign": {
        "1": {"TYPE": "BEAM", "MATL": 1, "SECT": 1, "NODE": [1, 2]},
        "2": {"TYPE": "BEAM", "MATL": 1, "SECT": 1, "NODE": [2, 3]}}})
    api.post("/db/CONS", {"Assign": {
        str(n): {"ITEMS": [{"ID": 1, "CONSTRAINT": "1111110"}]}
        for n in (1, 3)}})

    # 三个 STLD 沉降工况；Midas DZ = -FEM v（与 §26 同源映射）
    assign_stld, assign_sdsp = {}, {}
    for idx, sc in enumerate(CASE_DEFS, start=1):
        name = f"SET_{sc.id}"
        assign_stld[str(idx)] = {"NAME": name, "TYPE": "D",
                                 "DESC": f"combo case {sc.id}"}
        for node, value in sc.displacements.items():
            vals = [{"OPT_FLAG": k == 2,
                     "DISPLACEMENT": -value if k == 2 else 0.0}
                    for k in range(6)]
            assign_sdsp[str(node)] = {"ITEMS": [{
                "ID": idx, "LCNAME": name, "GROUP_NAME": "", "VALUES": vals}]}
    api.post("/db/STLD", {"Assign": assign_stld})
    api.post("/db/SDSP", {"Assign": assign_sdsp})

    st, data = api.post("/doc/anal", {}, timeout=240)
    if "error" in data:
        raise RuntimeError(f"anal: {str(data['error'])[:200]}")

    def table(lc: str, ttype: str, comps: list[str]) -> list[dict]:
        arg = {"TABLE_NAME": "cmp", "TABLE_TYPE": ttype,
               "STYLES": {"FORMAT": "Scientific", "PLACE": 12},
               "LOAD_CASE_NAMES": [lc], "COMPONENTS": comps}
        r = api._req("POST", "/post/table", {"Argument": arg}, timeout=90)
        for v in r["data"].values() if isinstance(r["data"], dict) else []:
            if isinstance(v, dict) and "HEAD" in v and "DATA" in v:
                return [dict(zip(v["HEAD"], row)) for row in v["DATA"]]
        raise RuntimeError(f"no table {ttype} for {lc}")

    def by_node(rows: list[dict]) -> dict[str, dict]:
        return {str(int(float(r["Node"]))): r for r in rows}

    per_case = {}
    for sc in CASE_DEFS:
        disp = by_node(table(f"SET_{sc.id}(ST)", "DISPLACEMENTG",
                             ["Node", "Load", "DX", "DY", "DZ", "RX", "RY", "RZ"]))
        per_case[sc.id] = {n: float(r["DZ"]) for n, r in disp.items()}

    # Midas 侧叠加（DZ 符号与 FEM 相反）
    ab_dz = {n: per_case["A"][n] + per_case["B"][n] for n in per_case["A"]}
    ac_dz = {n: per_case["A"][n] + 0.5 * per_case["C"][n] for n in per_case["A"]}
    return {
        "cases_DZ": per_case,
        "COMB_AB_DZ": ab_dz,
        "COMB_AC_DZ": ac_dz,
        "stld_db": api.get("STLD")["data"],
        "sdsp_db": api.get("SDSP")["data"],
        "note": "Midas DZ=-FEM v；组合系数在结果侧线性叠加",
    }


if __name__ == "__main__":
    raise SystemExit(main())
