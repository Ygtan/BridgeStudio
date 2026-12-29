#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Midas 原生荷载组合表 ``/db/LCOM`` 契约层离线守卫（§213，可注册 CI）。

校验：
1. ``build_lcom_payload`` 按官方 ``/db/LCOM`` schema 输出 Assign/vCOMB，
   ``parse_lcom_payload`` 往返一致；
2. 与连续梁设计组合对拍（``verify_midas_design_combination.COMB_FACTORS``）
   系数逐项对齐，不引入第二套组合口径；
3. 真跑 CB01：原生组合表系数叠加的等效节点力与线性叠加 FEM 解逐值一致
   （位移/反力/梁端内力），验证与 Midas 原生组合表的代数等价基础；
4. 负例拒绝（空表、非法 iTYPE/KIND/ACTIVE、空名/重复名、带 (ST) 后缀、
   NaN/Inf 系数、非 Add 组合回读、引用未定义工况）；
5. 默认零污染：不写任何默认 `.dat` 与报告。

**不宣称本离线守卫本身已完成在线对拍**；在线入口为
``cases/verify_midas_native_combination_live.py``（Midas 未连接时 BLOCKED 2；
2026-12-26 在线 3/3 PASS、2604 项、bad=0、worst_rel=1.404e-4）。
"""
from __future__ import annotations

import json
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts" / "verify"))  # verify_* 已迁入 scripts/verify（2026-12-28）
sys.path.insert(0, str(ROOT / "cases"))

import midas_native_combination as mnc  # noqa: E402
import verify_midas_design_combination as vdc  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def _expect_error(name: str, fn, fragment: str = "") -> None:
    try:
        fn()
    except mnc.NativeCombinationError as exc:
        ok = (not fragment) or (fragment in str(exc))
        check(name, ok, str(exc))
    except Exception as exc:  # noqa: BLE001
        check(name, False, f"抛错类型不对：{type(exc).__name__}: {exc}")
    else:
        check(name, False, "未拒绝非法输入")


def _fem_maps(fem):
    return fem["disp"], fem["reaction"], fem["force"]


def main() -> int:
    # 1) payload schema 与往返
    cases = mnc.from_case_factors(vdc.COMB_FACTORS)
    check("与既有设计组合系数逐项对齐",
          set(cases) == {"ULU", "ULF", "FREQ"}
          and cases["ULU"] == {"DL": 1.2, "LL": 1.4}
          and cases["ULF"] == {"DL": 1.0, "LL": 1.4}
          and cases["FREQ"] == {"DL": 1.0, "LL": 0.7})
    payload = mnc.build_lcom_payload(cases, desc={"ULU": "基本组合"})
    check("端点与 Assign 结构", mnc.LCOM_ENDPOINT == "/db/LCOM-GEN"
          and set(payload) == {"Assign"} and len(payload["Assign"]) == 3)
    first = payload["Assign"]["1"]
    check("官方字段齐备", {"NAME", "ACTIVE", "iTYPE", "DESC", "vCOMB"} <= set(first)
          and "KIND" not in first and first["ACTIVE"] == "ACTIVE"
          and first["iTYPE"] == 0 and first["DESC"] == "基本组合")
    check("vCOMB 逐项带 ANAL/LCNAME/FACTOR",
          first["vCOMB"] == [{"ANAL": "ST", "LCNAME": "DL", "FACTOR": 1.2},
                             {"ANAL": "ST", "LCNAME": "LL", "FACTOR": 1.4}])
    check("parse_lcom_payload 往返一致", mnc.parse_lcom_payload(payload) == cases)
    check("GET 单编号回读形态可解析",
          mnc.parse_lcom_payload({"LCOM-GEN": {"1": dict(first, NO=1)}}) == {"ULU": cases["ULU"]})
    check("求和方式与 ACTIVE 参数",
          mnc.build_lcom_payload({"E": {"X": 1.0, "Y": 0.3}}, summation="SRSS")["Assign"]["1"]["iTYPE"] == 3
          and mnc.build_lcom_payload({"E": {"X": 1.0}}, active="INACTIVE")
          ["Assign"]["1"]["ACTIVE"] == "INACTIVE")
    check("起始编号可配置",
          "7" in mnc.build_lcom_payload({"ULU": cases["ULU"]}, start_id=7)["Assign"])

    # 2) 负例
    _expect_error("空组合表拒绝", lambda: mnc.build_lcom_payload({}), "不能为空")
    _expect_error("非法 iTYPE 拒绝",
                  lambda: mnc.build_lcom_payload({"C": {"DL": 1.0}}, summation=9), "iTYPE")
    _expect_error("非 GEN 类别拒绝",
                  lambda: mnc.build_lcom_payload({"C": {"DL": 1.0}}, kind="STRENGTH"), "KIND")
    _expect_error("非法 ACTIVE 拒绝",
                  lambda: mnc.build_lcom_payload({"C": {"DL": 1.0}}, active="BAD"), "ACTIVE")
    _expect_error("空组合名拒绝", lambda: mnc.build_lcom_payload({"  ": {"DL": 1.0}}), "组合名")
    _expect_error("重复组合名拒绝",
                  lambda: mnc.build_lcom_payload({"C": {"DL": 1.0}, "C ": {"LL": 1.0}}), "重复")
    _expect_error("LCNAME 带 (ST) 拒绝",
                  lambda: mnc.build_lcom_payload({"C": {"DL(ST)": 1.0}}), "(ST)")
    _expect_error("NaN 系数拒绝",
                  lambda: mnc.build_lcom_payload({"C": {"DL": float("nan")}}), "有限数值")
    _expect_error("Inf 系数拒绝",
                  lambda: mnc.build_lcom_payload({"C": {"DL": float("inf")}}), "有限数值")
    _expect_error("空分项拒绝", lambda: mnc.build_lcom_payload({"C": {}}), "无分项")
    _expect_error("非 Add 组合回读拒绝",
                  lambda: mnc.parse_lcom_payload({"Assign": {"1": {
                      "NAME": "E", "iTYPE": 3, "vCOMB": [{"LCNAME": "DL", "FACTOR": 1.0}]}}}),
                  "iTYPE")
    _expect_error("未定义工况引用拒绝",
                  lambda: mnc.combine_nodal_loads({"DL": {(1, 2): -1.0}}, {"DL": 1.2, "LL": 1.4}),
                  "未定义")
    _expect_error("空组合系数表拒绝", lambda: mnc.from_case_factors({}), "不能为空")

    # 3) 真跑 CB01：原生组合表系数叠加 ≡ 线性叠加 FEM 解
    from bridgestudio.solve import solve_2d as s2mod
    n_items = 0
    max_rel = 0.0
    if not s2mod.static_solver_available():
        print("  SKIP  真跑 CB01 线性叠加（无 example_mixed.exe）")
    else:
        from bridge_spec import BridgeSpec
        from ansys_bridge import parse_fem_result
        solve_2d = s2mod.solve_2d

        cdir, stem = vdc.SOURCES["CB01"]
        spec = BridgeSpec.model_validate(json.loads(
            (ROOT / "cases" / cdir / f"{stem}.model.json").read_text(encoding="utf-8")))
        nod, _q_loads, g, q = vdc._loads(spec)
        loads = {"DL": g, "LL": q}
        work = ROOT / "out" / "midas_native_combo_offline"
        work.mkdir(parents=True, exist_ok=True)

        base_sols = {}
        for nm in ("DL", "LL"):
            s = vdc._spec_with(nod, loads[nm])
            r = solve_2d(s, out_dir=work / nm, dat_name=f"native_{nm.lower()}.dat")
            base_sols[nm] = parse_fem_result(pathlib.Path(r.dat_path).with_suffix(".result"))

        max_rel = 0.0
        n_items = 0
        for nm, terms in cases.items():
            mapping = mnc.combine_nodal_loads(loads, terms)
            gg, gq = vdc.COMB_FACTORS[nm]
            check(f"{nm} 组合节点力与既有口径逐项一致",
                  mapping == vdc._combined(g, q, gg, gq))
            r = solve_2d(vdc._spec_with(nod, mapping), out_dir=work / nm,
                         dat_name=f"native_{nm.lower()}.dat")
            fem = parse_fem_result(pathlib.Path(r.dat_path).with_suffix(".result"))
            for nid, du in fem["disp"].items():
                for fld, key in (("u", "u"), ("v", "v"), ("rot", "rot")):
                    pred = gg * base_sols["DL"]["disp"][nid][key] + gq * base_sols["LL"]["disp"][nid][key]
                    act = du[fld]
                    denom = max(1e-9, abs(pred), abs(act))
                    max_rel = max(max_rel, abs(pred - act) / denom)
                    n_items += 1
            for key, rv in fem["reaction"].items():
                pred = gg * base_sols["DL"]["reaction"].get(key, 0.0) \
                    + gq * base_sols["LL"]["reaction"].get(key, 0.0)
                denom = max(1e-6, abs(pred), abs(rv))
                max_rel = max(max_rel, abs(pred - rv) / denom)
                n_items += 1
            for eid, ff in fem["force"].items():
                bf = base_sols["DL"]["force"][eid]
                lf = base_sols["LL"]["force"][eid]
                for k in ("N1", "N2", "V1", "V2", "M1", "M2"):
                    pred = gg * bf[k] + gq * lf[k]
                    act = ff[k]
                    denom = max(1e-6, abs(pred), abs(act))
                    max_rel = max(max_rel, abs(pred - act) / denom)
                    n_items += 1
        # .dat 节点力按 6 位有效数字写出（如 -6666.67 N），故真跑叠加残差上限
        # 取 2e-6（仍远严于在线对拍 2e-4）；组合节点力的精确等价由上一项断言锁定。
        check("原生组合表线性叠加与真跑 FEM 逐值一致",
              n_items > 100 and max_rel < 2e-6,
              f"items={n_items} worst_rel={max_rel:.3e}")

    # 4) 结果表查询键候选与范围声明
    check("结果表查询键候选覆盖 (CB)/无后缀/(ST)",
          mnc.result_case_names(["ULU"]) == ["ULU(CB)", "ULU", "ULU(ST)"])
    check("范围声明不虚报在线对拍",
          "BLOCKED" in mnc.SCOPE_NOTE and "/db/LCOM-GEN" in mnc.SCOPE_NOTE)

    bad = [name for name, ok, _ in CHECKS if not ok]
    for name, ok, detail in CHECKS:
        if not ok:
            print(f"FAIL  {name}  {detail}")
    print(f"[NATIVE-LCOM] {len(CHECKS) - len(bad)}/{len(CHECKS)} PASS；"
          f"items={n_items} worst_rel={max_rel:.3e}；失败：{bad or '无'}")
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
