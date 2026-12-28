#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""守卫：Midas STCT 非线性施工控制 → FEM 内核选择的转换、负例与真跑。"""
from __future__ import annotations

import json
import sys
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
for p in (ROOT, HERE, ROOT / "scripts" / "verify"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import midas_nonlinear_stage as mn  # noqa: E402
from solver_3d import solvers  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def payload(**over: Any) -> dict[str, Any]:
    rec: dict[str, Any] = {
        "bLAST_FINAL": True, "iINC_NLA": 1, "iNLA_TYPE": 1,
        "iLSTEP": 1, "iMAXITER": 30, "bINC_TDE": False,
    }
    rec.update(over)
    return {"STCT": {"1": rec}}


def convert(data: dict[str, Any] | None = None, **kwargs: Any):
    return mn.convert_midas_nonlinear_stage(
        data if data is not None else payload(), **kwargs)


def main() -> int:
    # 1. 端点与官方取值
    check("STCT 端点", mn.NONLINEAR_STAGE_ENDPOINT == "/db/STCT")
    check("iINC_NLA 官方取值", mn.NLA_MODES == {
        0: "LINEAR", 1: "GEOMETRIC_NONLINEAR", 2: "MATERIAL_NONLINEAR"})
    check("iNLA_TYPE 官方取值", mn.STAGE_OPTIONS == {
        0: "INDEPENDENT", 1: "ACCUMULATIVE"})

    # 2. 正例：几何非线性累积阶段 → stage_nl
    conv = convert()
    check("几何非线性累积无拒绝",
          conv.issues == [] and conv.solver_kind == "stage_nl",
          f"{conv.solver_kind} {conv.issues}")
    check("模式/阶段口径",
          conv.mode == "GEOMETRIC_NONLINEAR"
          and conv.stage_option == "ACCUMULATIVE",
          f"{conv.mode}/{conv.stage_option}")
    check("非逐值等价警告", any("不宣称逐值一致" in w for w in conv.warnings),
          str(conv.warnings)[:140])

    # 3. 线性 P-Delta 只作候选；线性无 P-Delta 回 grillage3d
    pd = convert(payload(iINC_NLA=0, bINC_PDL=True))
    check("线性 P-Delta 候选", pd.solver_kind == "stage_nl"
          and any("不是 Midas 增量 P-Delta" in w for w in pd.warnings),
          str(pd.warnings)[:140])
    lin = convert(payload(iINC_NLA=0))
    check("线性累积回 grillage3d", lin.solver_kind == "grillage3d"
          and lin.mode == "LINEAR", lin.solver_kind)

    # 4. 负例：材料非线性、独立阶段、时变
    for tag, kw, key in (
            ("材料非线性", {"iINC_NLA": 2}, "iINC_NLA"),
            ("独立阶段", {"iNLA_TYPE": 0}, "iNLA_TYPE"),
            ("时变效应", {"bINC_TDE": True}, "bINC_TDE")):
        r = convert(payload(**kw))
        check(f"负例 {tag} 拒绝", r.solver_kind == "" and bool(r.issues)
              and any(x["key"] == key for x in r.unsupported),
              str(r.issues)[:140])

    # 5. 负例：非法/缺失字段不猜
    bad_nla = convert(payload(iINC_NLA=3))
    check("负例 iINC_NLA 非法", bad_nla.solver_kind == ""
          and any("官方取值" in s for s in bad_nla.issues))
    bad_opt = convert(payload(iNLA_TYPE=9))
    check("负例 iNLA_TYPE 非法", bad_opt.solver_kind == ""
          and any("官方取值" in s for s in bad_opt.issues))
    no_nla = convert({"STCT": {"1": {"bLAST_FINAL": True}}})
    check("负例缺 iINC_NLA 不猜", no_nla.solver_kind == "" and bool(no_nla.issues))
    bad_bool = convert(payload(bINC_TDE="maybe"))
    check("负例布尔字段非法", bad_bool.solver_kind == "" and bool(bad_bool.issues))
    no_final = convert(payload(bLAST_FINAL=False))
    check("负例缺 FINAL_STAGE", no_final.solver_kind == ""
          and any("FINAL_STAGE" in s for s in no_final.issues))

    multi = {"STCT": {"1": payload()["STCT"]["1"],
                      "2": payload()["STCT"]["1"]}}
    threw = False
    try:
        convert(multi)
    except ValueError:
        threw = True
    check("负例多控制不隐式选", threw)
    picked = convert(multi, control_id=2)
    check("显式 control_id 可选", picked.control.control_id == 2
          and picked.solver_kind == "stage_nl")
    bad_key = {"STCT": {"X": payload()["STCT"]["1"]}}
    threw = False
    try:
        convert(bad_key)
    except ValueError:
        threw = True
    check("负例控制键非法", threw)

    # 6. 收敛/高级字段只登记，不转成 FEM 输入
    richer = convert(payload(iLSTEP=3, iMAXITER=50, bDISP=True, DV=0.005,
                             bFORC=True, FV=0.002, iBSC=1))
    keys = {x["key"] for x in richer.unsupported}
    check("高级控制字段只登记",
          {"iLSTEP", "iMAXITER", "bDISP", "DV", "bFORC", "FV", "iBSC"} <= keys,
          str(sorted(keys))[:160])
    check("高级字段不改内核选择", richer.solver_kind == "stage_nl")

    # 7. 表与 conversion 同源
    tabs = conv.tables()
    tab = tabs["nonlinear_stage_control_table"]
    check("控制表存在", tab["headers"][0] == "Midas 字段" and len(tab["rows"]) >= 4)
    check("控制表 iINC_NLA 同源",
          any(r[0] == "iINC_NLA" and r[1] == 1 and r[3] == "stage_nl"
              for r in tab["rows"]), str(tab["rows"])[:160])
    check("范围边界写明", "不宣称 FEM≡Midas 逐值一致" in conv.scope_note)

    # 8. 零污染：转换不碰模型 .dat
    from model_spec_3d import (Boundary3D, Element3D, ElemTypeDef3D,
                               Material3D, ModelSpec3D, NodalLoad3D,
                               Node3D, RealConst3D, Stage3D)
    model = ModelSpec3D(
        title="nl stage zero pollution",
        nodes=[Node3D(id=1, x=0, y=0, z=0), Node3D(id=2, x=5, y=0, z=0)],
        materials=[Material3D(id=1, E=3e10)],
        reals=[RealConst3D(id=1, A=0.1, IY=1e-4, IZ=1e-4, J=1e-4, G=1e10)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
        stages=[Stage3D(id=1, activate=[1],
                        loads=[NodalLoad3D(node=2, dof=3, value=-5000.0)])],
    )
    before = model.to_dat()
    convert()
    check("零污染：转换不改 .dat", model.to_dat() == before)

    # 9. FEM 真跑（stage_nl 缺失 SKIP，不虚报）
    spec = solvers().get("stage_nl")
    if spec is not None and spec.available():
        from solver_3d import solve as solve_registered
        from verify_stage_nl import cantilever
        out = ROOT / "out" / "verify_midas_nonlinear_stage_fem"
        out.mkdir(parents=True, exist_ok=True)
        res = solve_registered(cantilever(), kind="stage_nl",
                               out_dir=str(out), dat_name="nlstage.dat")
        check("FEM stage_nl 真跑收敛",
              bool(res.converged) and len(res.newton_traces()) == 2,
              f"{res.solver} converged={res.converged}")
        check("FEM 转换目标 kind 一致",
              conv.solver_kind == "stage_nl" and res.kind == "grillage3d",
              f"{res.kind}")
    else:
        check("FEM stage_nl 缺席（跳过）", True, "SKIP")

    # 10. §50 Midas 证据（通道不可用 SKIP 不虚报）
    ev = ROOT / "out" / "midas_nonlinear_stage_result.json"
    if ev.is_file():
        d = json.loads(ev.read_text(encoding="utf-8"))
        if d.get("status") == "LIVE":
            check("§50 Midas 本体 LIVE",
                  d.get("summary", {}).get("pass")
                  == d.get("summary", {}).get("total"),
                  str(d.get("summary")))
            check("§50 LIVE 转换同源",
                  d["midas"]["conversion"]["solver_kind"] == "stage_nl")
        else:
            check("§50 证据非 LIVE（跳过）", True, str(d.get("status")))
            check("§50 边界写明不逐值等价",
                  "不宣称" in str(d.get("midas", {}).get(
                      "result_table_note", "")),
                  str(d.get("midas", {}).get("result_table_note", ""))[:120])
    else:
        check("§50 证据缺席（跳过）", True)

    ok = sum(1 for _, good, _ in CHECKS if good)
    for name, good, detail in CHECKS:
        print(f"{'PASS' if good else 'FAIL'} {name}" + (f"  {detail}" if detail else ""))
    print(f"verify_midas_nonlinear_stage: {ok}/{len(CHECKS)}")
    return 0 if ok == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
