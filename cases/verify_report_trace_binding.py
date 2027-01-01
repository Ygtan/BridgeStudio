#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""B-8 全报告逐条血缘改造守卫（阶段 1/2：Check × 血缘族绑定进计算书）。

钉死：
  1. 绑定主通道 = Check **源头声明**（`Check.trace_family`，阶段 2 并发
     路径应力验算写入）；回退 = 显式注册表（`CHECK_TRACE_FAMILIES` /
     `CHECK_TRACE_FAMILY_PREFIXES`）。没有把握语义对应的条目一律不注册
     不声明，渲染如实显示「未注册血缘族」，不伪造绑定；「活载梁内力包络」
     已从注册表移除（分量包络证据 + 全说明条目，注册到并发族属错绑）；
  2. `bind_check_traces` 五态：info（说明条目不适用）/ bound_complete /
     bound_incomplete（缺口汇总去重）/ unbound（注册族未产出）/ no_family；
  3. 报告渲染：无审计包时 checks 块与旧版完全一致（零污染，无「血缘」列）；
     有审计包时 HTML/DOCX checks 表逐条追加「血缘」列 + 绑定汇总 note；
  4. 负向：坏 schema 回退零污染；traces 无 check_name 时全部 unbound；
     conclusion 被篡改会如实计入未完成数；
  5. 有内核时端到端：STAGEEVOL 结果派生血缘 → 绑定 → 计算书呈现缺口；
     并发梁格（concurrent_3d=True）应力验算源头声明族并绑定呈现；
  6. B-8 阶段 9：疲劳通道逐端血缘（显式限值 / Miner）、2D 校核章判定条目
     与疲劳章同现、HTML/DOCX 呈现及 not_requested 零污染。
"""

from __future__ import annotations

import subprocess
import sys
import tempfile
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import report_3d  # noqa: E402
from bridgestudio.result.result_trace import (  # noqa: E402
    CHECK_TRACE_FAMILIES, CHECK_TRACE_FAMILY_PREFIXES, CONCLUSION_COMPLETE,
    ControlTrace,
    bind_check_traces, bundle, trace_audit_summary, trace_cell,
    write_trace_bundle)
from result_3d import Check, SolveResult  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


DAT = "*NODE\n1,0,0,0\n2,1,0,0\n*ELEMENT\n1,1,1,2\n"
BASE_META = {"solver_exe_sha256": "a" * 64, "solver_backend": "SimplicialLDLT"}


def make_res(**meta) -> SolveResult:
    return SolveResult(kind="grillage3d", solver="example_3d_grillage.exe",
                       dat_text=DAT, meta={**BASE_META, **meta})


def minimal_model():
    from model_spec_3d import (Boundary3D, ElemTypeDef3D, Element3D,
                               Material3D, ModelSpec3D, Node3D, RealConst3D)
    return ModelSpec3D(
        title="trace_binding_probe",
        nodes=[Node3D(id=1, x=0, y=0, z=0), Node3D(id=2, x=5, y=0, z=0)],
        materials=[Material3D(id=1, E=2.06e11, dens=2500.0)],
        reals=[RealConst3D(id=1, A=0.18, IY=0.4, IZ=0.6, J=0.3, G=7.9e10)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
    )


def sample_traces() -> list[ControlTrace]:
    ok1 = ControlTrace(
        check_name="PSC阶段预应力状态 STAGE3 T1 P1", status="pass",
        location={"stage": 3, "load_case": "施工阶段", "element": 4,
                  "end": "i", "fiber": "bottom"},
        code_version="JTG 3362-2018", code_clause="§6.1.5",
        parameter_sources=[{"name": "sigma_pe", "value": -1.2e6,
                            "source": "stage_prestress_loss"}],
        value=-1.2e6, unit="Pa")
    gap = ControlTrace(
        check_name="PSC阶段预应力状态 STAGE3 T2 P1", status="pass",
        location={"stage": 3, "load_case": "施工阶段", "element": 4,
                  "end": "j", "fiber": "top"},
        code_version="JTG 3362-2018", code_clause="§6.1.5",
        parameter_sources=[{"name": "sigma_pe", "value": -0.9e6,
                            "source": "stage_prestress_loss"}],
        value=-0.9e6, unit="Pa",
        unverified=["缺少规范版本"])
    live = ControlTrace(
        check_name="并发汽车设计内力 ULS E2/i", status="pass",
        location={"load_case": "汽车并发", "combination": "ULS",
                  "component": "My", "element": 2, "end": "i",
                  "vehicle_position": {"x": 12.5, "lane": 1},
                  "fiber": "bottom"},
        required_location=("load_case", "combination", "component",
                           "vehicle_position", "element", "end", "fiber"),
        code_version="JTG D60-2015", code_clause="§4.3.1",
        parameter_sources=[{"name": "My", "value": 8e5,
                            "source": "concurrent_3d#ULS#1"}],
        value=8e5, unit="N*m")
    return [ok1, gap, live]


def find_block(rep, btype):
    return [b for b in rep.blocks if b["type"] == btype]


def docx_text(path: Path) -> str:
    with zipfile.ZipFile(path) as z:
        xml = z.read("word/document.xml").decode("utf-8", errors="replace")
    return xml.replace("</w:t>", "").replace("<w:t>", "")


def main() -> int:
    print("=" * 78)
    print("B-8 全报告逐条血缘绑定守卫（阶段 1）")
    print("=" * 78)

    # ------------------------------------------------------------- [1] 绑定层
    print("\n[1] 绑定层离线锚点（源头声明 / 注册表 / 五态 / 渲染单元格）")
    check("注册表含 PSC 族；「活载梁内力包络」不注册（分量包络证据 + 全说明条目）",
          "张拉控制应力" in CHECK_TRACE_FAMILIES
          and "活载梁内力包络" not in CHECK_TRACE_FAMILIES
          and any(k.startswith("有效预加力为正（")
                  for k in CHECK_TRACE_FAMILY_PREFIXES),
          f"精确 {len(CHECK_TRACE_FAMILIES)} / 前缀 "
          f"{len(CHECK_TRACE_FAMILY_PREFIXES)}")

    CONC3 = ("并发汽车设计内力", "并发面道汽车设计效应",
             "索承并发汽车设计效应")
    checks = [
        Check("张拉控制应力", True, "σpe ≤ 0.75 fpk", level="error"),
        Check("有效预加力为正（3 束·阶段）", True, "全部为正", level="info"),
        Check("活载梁内力包络", True, "ULS/SLS 包络", level="error",
              trace_family=CONC3),
        Check("非线性收敛", True, "收敛", level="error"),
        Check("预抬高量级", True, "L/1137", level="info"),
        Check("梁格 正应力 ≤ fd", True, "利用率 0.42", level="error",
              trace_family=("并发汽车设计内力",)),
    ]
    trs = sample_traces()
    audit = bind_check_traces(checks, [t.to_dict() for t in trs])
    by_name = {a["check_name"]: a for a in audit}
    a1 = by_name["张拉控制应力"]
    check("注册名绑定族并如实计入未完成数",
          a1["state"] == "bound_incomplete" and a1["n_traces"] == 2
          and a1["n_complete"] == 1 and a1["n_incomplete"] == 1
          and a1["gaps"] == ["缺少规范版本"],
          f"{a1['state']} {a1['n_complete']}/{a1['n_traces']}")
    a2 = by_name["活载梁内力包络"]
    check("源头声明优先于注册表（多族按绑定到的 trace 统计）",
          a2["state"] == "bound_complete" and a2["n_traces"] == 1
          and a2["families"] == CONC3,
          f"{a2['state']} n={a2['n_traces']}")
    a5 = by_name["梁格 正应力 ≤ fd"]
    check("单族源头声明绑定并发族",
          a5["state"] == "bound_complete" and a5["n_traces"] == 1,
          f"{a5['state']} n={a5['n_traces']}")
    check("源头声明压过同名注册（张拉控制应力改声明并发族）",
          bind_check_traces(
              [Check("张拉控制应力", True, "x", level="error",
                     trace_family=("并发汽车设计内力",))],
              [trs[2].to_dict()])[0]["state"] == "bound_complete")
    a3 = by_name["非线性收敛"]
    check("未注册且未声明的 Check 如实标 no_family",
          a3["state"] == "no_family" and a3["families"] == ())
    a4 = by_name["预抬高量级"]
    check("说明条目标 info（血缘不适用）", a4["state"] == "info")
    check("info 条目单元格为 —", trace_cell(a4) == "—")
    check("绑定单元格逐状态如实",
          "1/2 完成" in trace_cell(a1) and "未完成" in trace_cell(a1)
          and trace_cell(by_name["非线性收敛"]) == "未注册血缘族")
    live_only = bind_check_traces([checks[0]], [])
    check("注册族未产出时标 unbound",
          live_only[0]["state"] == "unbound"
          and "未绑定" in trace_cell(live_only[0]))
    summ = trace_audit_summary(audit)
    check("绑定汇总统计各状态计数",
          "未注册血缘族 1 条" in summ and "说明条目不适用 2 条" in summ
          and "存在未校核完成" in summ, summ[:60])

    # ------------------------------------------------- [2] 报告渲染
    print("\n[2] 报告渲染（opt-in / 零污染）")
    model = minimal_model()
    res0 = make_res()
    rep0 = report_3d.build_document(res0, model)
    blk0 = find_block(rep0, "checks")
    check("无审计包时 checks 块不带 trace_audit（零污染）",
          blk0 and all("trace_audit" not in b for b in blk0))
    with tempfile.TemporaryDirectory(prefix="bs_trb_") as td:
        h0 = report_3d.write_html(rep0, Path(td) / "zero.html")
        h0_txt = h0.read_text(encoding="utf-8")
        check("无审计包时 HTML 校核表无「血缘」列",
              "<th class=\"l\">血缘</th>" not in h0_txt
              and ">校核项</th>" in h0_txt)
        d0 = report_3d.write_docx(rep0, Path(td) / "zero.docx")
        check("无审计包时 DOCX 无血缘列",
              ">血缘<" not in docx_text(d0).replace("<", "><"))

    bdl = bundle(sample_traces())
    rep1 = report_3d.build_document(make_res(), model, control_traces=bdl)
    blk1 = find_block(rep1, "checks")
    check("有审计包时 checks 块携带绑定审计",
          len(blk1) == 1 and "trace_audit" in blk1[0]
          and len(blk1[0]["trace_audit"]) == len(blk1[0]["items"]))
    notes1 = [b["text"] for b in find_block(rep1, "note")]
    check("绑定汇总 note 紧随血缘审计",
          any("血缘绑定" in t for t in notes1))
    with tempfile.TemporaryDirectory(prefix="bs_trb_") as td:
        h1 = report_3d.write_html(rep1, Path(td) / "bind.html")
        h1_txt = h1.read_text(encoding="utf-8")
        check("HTML 出现「血缘」列", '<th class="l">血缘</th>' in h1_txt)
        check("HTML 逐条呈现绑定状态与绑定汇总",
              "未注册血缘族" in h1_txt and "血缘绑定" in h1_txt
              and ("校核完成" in h1_txt or "未完成" in h1_txt))
        check("HTML 保留控制结果血缘审计表",
              "控制结果血缘审计（B-8）" in h1_txt)
        d1 = report_3d.write_docx(rep1, Path(td) / "bind.docx")
        dx = docx_text(d1)
        check("DOCX 同步出现血缘列与汇总",
              "血缘" in dx and "血缘绑定" in dx and "未注册血缘族" in dx)
        ct_path = Path(td) / "ct.json"
        write_trace_bundle(bdl, ct_path)
        rep2 = report_3d.build_document(
            make_res(control_trace_bundle_path=str(ct_path)), model)
        check("meta 路径自动消费审计包并出血缘列",
              "trace_audit" in find_block(rep2, "checks")[0])

    # ------------------------------------------------- [3] 负向突变
    print("\n[3] 负向突变")
    bad = dict(bdl, schema="bridgestudio.other", schema_version=99)
    repb = report_3d.build_document(make_res(), model, control_traces=bad)
    blkb = find_block(repb, "checks")
    check("坏 schema 回退零污染（无血缘列）",
          all("trace_audit" not in b for b in blkb)
          and not any("血缘绑定" in b["text"] for b in find_block(repb, "note")))
    anon = [{"check_name": "", "conclusion": CONCLUSION_COMPLETE}]
    au = bind_check_traces(checks, anon)
    check("无 check_name 的 trace 不参与绑定（全 unbound/no_family）",
          all(a["state"] in ("unbound", "no_family", "info") for a in au))
    tampered = [dict(t.to_dict()) for t in sample_traces()]
    for t in tampered:
        t["conclusion"] = CONCLUSION_COMPLETE
        t["gaps"] = []
    au2 = bind_check_traces([checks[0]], tampered[:2])
    check("conclusion 被篡改为完成时按传入值审计（不重算力学）",
          au2[0]["state"] == "bound_complete" and au2[0]["n_complete"] == 2,
          f"{au2[0]['state']} {au2[0]['n_complete']}/{au2[0]['n_traces']}")
    # 阶段 4：同源互核被破坏 → 汇总判定条目 fail（数据自相矛盾是硬错误）
    r_bad = SolveResult(kind="grillage3d",
                        stage_bond_slip={"rows": [
                            {"stage": 1, "elem": 1, "RHOCR": 0.3,
                             "SLIP": 0.0008, "ETA": 1.0, "SIGMAP": 4.5e8,
                             "EAP": 3.9e8, "EAP_EFF": 1.0e7,
                             "EIYP_EFF": 6.24e7, "EA": 5.79e9,
                             "EIY": 1.824e8, "ITER": 3, "CONV": 1}]})
    chk_bad = [c for c in r_bad.checks(minimal_model())
               if c.name == "PSC 粘结滑移—开裂耦合（BOND=1）"]
    check("互核被破坏时 PSC 汇总判定条目 fail（EAP_EFF ≠ ETA·EAP）",
          len(chk_bad) == 1 and not chk_bad[0].ok
          and chk_bad[0].status == "fail"
          and "1 行违规" in chk_bad[0].detail)

    # ------------------------------------- [4] 真内核端到端（可 SKIP）
    print("\n[4] 真内核端到端（STAGEEVOL 派生血缘 → 绑定 → 计算书）")
    exe = ROOT.parent / "FEM-Eigen" / "build" / "example_3d_grillage.exe"
    if not exe.is_file():
        print("  SKIP 真内核端到端（缺 example_3d_grillage.exe）")
    else:
        import fem_eigen_3d  # noqa: E402
        from bridgestudio.result.result_trace import (  # noqa: E402
            derive_traces_from_result)
        from grillage_3d import build_box_grillage_3d  # noqa: E402
        from model_spec_3d import PrestressLoss3D, validate_model_3d  # noqa: E402

        age_loss = PrestressLoss3D(
            sigma_con=1395e6, Ep=1.95e11, Ec=3.45e10, fpk=1860e6,
            mu=0.0, k=0.0, theta=0.0, x=0.0, delta_l=0.0, l=30.0,
            t1=0.0, t2=0.0, sigma_pc4=0.0, sigma_pc6=8e6, psi=0.0,
            zeta=0.3, eps_cs=0.0, phi=0.0, rho=0.005, rho_ps=1.0,
            post=True, rebar=False, c2d=1, eps0=0.529e-3, phi0=2.0,
            c_rh=55.0, c_h=100.0, c_t0=7.0, c_ts=3.0, c_t=100.0,
            final_effective=True, stage_evolve=True)
        m = build_box_grillage_3d(
            spans=(10.0, 10.0, 10.0), B=12.0, n_lines=3, panel=5.0,
            q_deck=0.0, staged=True, stage_times_days=(7.0, 30.0, 100.0),
            stage_tension_kN=900.0, stage_tension_e=-0.4,
            stage_tension_s=0.15, stage_tension_loss=1.0,
            stage_tension_loss_table=age_loss,
            stage_tension_Ap_mm2=1400.0, stage_tension_Ep_GPa=195.0,
            stage_tension_fpk_MPa=1860.0, lane_code="")
        errs, _w = validate_model_3d(m)
        check("真内核 STAGEEVOL 模型校验通过", not errs, str(errs)[:80])
        with tempfile.TemporaryDirectory(prefix="bs_trb_real_") as td:
            raw = fem_eigen_3d.solve_3d(m, Path(td) / "age", "age.dat")
            r = SolveResult(kind="grillage3d",
                            stage_prestress_loss=raw.get("stage_prestress_loss") or {},
                            stage_prestress=raw.get("stage_prestress") or {},
                            stage_prestress_state=raw.get("stage_prestress_state") or {})
            traces_real = derive_traces_from_result(r)
            check("真内核派生 PSC 阶段族血缘",
                  any(str(t.check_name).startswith("PSC阶段预应力状态")
                      for t in traces_real),
                  f"{len(traces_real)} 条")
            bdl_real = bundle(traces_real)
            rep_real = report_3d.build_document(r, m, control_traces=bdl_real)
            with tempfile.TemporaryDirectory(prefix="bs_trb_real2_") as td2:
                h = report_3d.write_html(rep_real, Path(td2) / "real.html")
                htxt = h.read_text(encoding="utf-8")
                check("端到端 HTML 血缘列呈现 PSC 族与缺口（不冒充完成）",
                      "PSC阶段预应力状态" in htxt
                      and ("未完成" in htxt or "校核完成" in htxt)
                      and '<th class="l">血缘</th>' in htxt)
                check("端到端血缘审计表与绑定汇总共存",
                      "控制结果血缘审计（B-8）" in htxt and "血缘绑定" in htxt)

    # ------------------------- [5] 真内核并发端到端（可 SKIP）
    print("\n[5] 真内核并发端到端（concurrent_3d=True 应力验算源头声明族）")
    exe_grill = ROOT.parent / "FEM-Eigen" / "build" / "example_3d_grillage.exe"
    if not exe_grill.is_file():
        print("  SKIP 真内核并发端到端（缺 example_3d_grillage.exe）")
    else:
        from bridgestudio.result.result_trace import (  # noqa: E402
            derive_traces_from_result)
        from grillage_3d import build_box_grillage_3d  # noqa: E402
        import solver_3d  # noqa: E402

        model_c = build_box_grillage_3d(spans=(30.0, 30.0), B=10.0,
                                        n_lines=3, panel=10.0, q_deck=60e3,
                                        lane_code="JTG_D60",
                                        lane_ys=(-5.0, 5.0))
        with tempfile.TemporaryDirectory(prefix="bs_trb_conc_") as tdc:
            r_on = solver_3d.solve(model_c, out_dir=Path(tdc) / "on",
                                   dat_name="t.dat", concurrent_3d=True)
            c3d = r_on.concurrent_3d or {}
            check("真内核并发求解成功", c3d.get("status") == "ok",
                  str(c3d.get("note") or "")[:80])
            stress_fam = [c for c in r_on.checks(model_c)
                          if c.name.endswith(("≤ fd", "≤ 0.5fck", "≤ fvd"))
                          and c.level != "info"]
            check("并发路径应力验算 Check 源头声明并发族",
                  stress_fam
                  and all(c.trace_family == ("并发汽车设计内力",)
                          for c in stress_fam),
                  f"{len(stress_fam)} 条声明")
            traces_c = derive_traces_from_result(r_on)
            fam_traces = [t for t in traces_c
                          if str(t.check_name).startswith("并发汽车设计内力")]
            check("真内核派生并发汽车族血缘",
                  bool(fam_traces), f"{len(traces_c)} 条派生 / "
                  f"{len(fam_traces)} 条并发族")
            audit_c = bind_check_traces(
                stress_fam, [t.to_dict() for t in traces_c])
            states = {a["state"] for a in audit_c}
            check("并发应力验算绑定后呈现（完成或缺项如实，不冒充）",
                  states <= {"bound_complete", "bound_incomplete"} and audit_c,
                  f"{sorted(states)} / {len(audit_c)} 条")
            cap_fam = [c for c in r_on.checks(model_c)
                       if c.name.endswith(("抗弯 Mu", "抗剪 Vu",
                                           "轴心受压正截面",
                                           "（压弯）正截面"))
                       and c.level != "info"]
            check("并发路径承载力验算源头声明并发族（有配筋截面时）",
                  all(c.trace_family == ("并发汽车设计内力",)
                      for c in cap_fam),
                  f"{len(cap_fam)} 条声明")
            bdl_c = bundle(traces_c)
            rep_c = report_3d.build_document(r_on, model_c,
                                             control_traces=bdl_c)
            with tempfile.TemporaryDirectory(prefix="bs_trb_conc2_") as td2c:
                h = report_3d.write_html(rep_c, Path(td2c) / "conc.html")
                htxt = h.read_text(encoding="utf-8")
                check("并发端到端 HTML 血缘列呈现并发族",
                      "并发汽车设计内力" in htxt
                      and '<th class="l">血缘</th>' in htxt)

    # ------------------------- [6] PSC 高级验算进工程校核（B-8 阶段 4）
    print("\n[6] 真内核 PSC 主线三项进工程校核章并绑定证据族")
    exe_adv = ROOT.parent / "FEM-Eigen" / "build" / "example_3d_grillage.exe"
    if not exe_adv.is_file():
        print("  SKIP PSC 高级验算端到端（缺 example_3d_grillage.exe）")
    else:
        import fem_eigen_3d  # noqa: E402
        from bridgestudio.result.result_trace import (  # noqa: E402
            derive_traces_from_result)

        adv_lines = [
            "# b8_advanced_probe",
            "*NODE", "1 0 0 0", "3 8 0 0", "*FILL 1 3",
            "*ET", "1 BEAM", "*MP", "1 E=3.0e10", "*R",
            "1 A=0.18 IY=0.004 IZ=0.6 J=0.3 G=1.25e10 "
            "MATKIND=CONCRETE MATFT=2.0e6",
            "*TYPE,1", "*MAT,1", "*REAL,1", "*EN,1,1,2", "*EN,2,2,3",
            "*BOUNDARY", "1 1-6", "*STAGE",
            "1 ACTIVE=1,2 COUPLE=1 BOND=1 BONDL=0.8 BONDS0=0.0005 "
            "BONDSU=0.004 PRESTRESS=1-2:P=900000:E=-0.4:AP=0.002:EP=1.95e11",
            "2 COUPLE=1 BOND=1 BONDL=0.8 BONDS0=0.0005 BONDSU=0.004",
            "*STAGE_LOAD", "2 NODE=3 DOF=3 VALUE=200000", "*END", "",
        ]
        with tempfile.TemporaryDirectory(prefix="bs_trb_adv_") as tda:
            dpath = Path(tda) / "adv.dat"
            dpath.write_text("\n".join(adv_lines), encoding="utf-8")
            r = subprocess.run([str(exe_adv), str(dpath)], capture_output=True,
                               text=True, timeout=120)
            check("BOND=1 模型真跑成功", r.returncode == 0,
                  (r.stderr or "")[-80:])
            raw = fem_eigen_3d.parse_summary(dpath.with_name("adv_summary.txt"))
            res_adv = SolveResult(
                kind="grillage3d",
                stage_bond_slip=raw.get("stage_bond_slip") or {},
                stage_section_stiffness=raw.get("stage_section_stiffness") or {})
            model_adv = minimal_model()
            chk_adv = [c for c in res_adv.checks(model_adv)
                       if c.name.startswith("PSC ")]
            names = {c.name for c in chk_adv}
            check("组合截面与粘结滑移判定条目进入工程校核章",
                  "PSC 组合截面协同刚度（COUPLE=1）" in names
                  and "PSC 粘结滑移—开裂耦合（BOND=1）" in names
                  and "PSC 主次弯矩分离（SECONDARY=1）" not in names,
                  str(sorted(names))[:120])
            fams = {c.name: c.trace_family for c in chk_adv}
            check("判定条目源头声明各自证据族",
                  fams.get("PSC 组合截面协同刚度（COUPLE=1）")
                  == ("PSC组合截面协同刚度",)
                  and fams.get("PSC 粘结滑移—开裂耦合（BOND=1）")
                  == ("PSC粘结滑移—开裂耦合",))
            check("同源互核 0 违规时判定通过",
                  all(c.ok and c.status == "pass" for c in chk_adv))
            traces_adv = derive_traces_from_result(res_adv)
            audit_adv = bind_check_traces(chk_adv,
                                          [t.to_dict() for t in traces_adv])
            states_adv = {a["state"] for a in audit_adv}
            check("判定条目绑定证据族后如实呈现（完成或缺项）",
                  states_adv <= {"bound_complete", "bound_incomplete"}
                  and audit_adv, f"{sorted(states_adv)}")
            bdl_adv = bundle(traces_adv)
            rep_adv = report_3d.build_document(res_adv, model_adv,
                                               control_traces=bdl_adv)
            with tempfile.TemporaryDirectory(prefix="bs_trb_adv2_") as tdb:
                h = report_3d.write_html(rep_adv, Path(tdb) / "adv.html")
                htxt = h.read_text(encoding="utf-8")
                check("计算书工程校核与血缘列同时呈现 PSC 主线条目",
                      "PSC 粘结滑移—开裂耦合（BOND=1）" in htxt
                      and "PSC组合截面协同刚度" in htxt
                      and '<th class="l">血缘</th>' in htxt)

    # ------------------------- [7] 2D PSC 闭环血缘派生与计算书绑定
    print("\n[7] 2D PSC 闭环血缘派生 + 2D 计算书血缘列（与 3D 同构）")
    from solve_2d import Solve2DResult  # noqa: E402
    from bridge_spec import BridgeSpec  # noqa: E402
    import report_2d  # noqa: E402
    from bridgestudio.result.result_trace import (  # noqa: E402
        CONCLUSION_NOT_APPLICABLE, CONCLUSION_INCOMPLETE,
        derive_traces_from_result as derive_any)

    cl2d = {
        "source": "Solve2DResult.psc_closed_loop", "status": "ok",
        "tendons": [
            {"id": 1, "stage": 2, "method": "equiv", "sigma_con": 1.395e9,
             "short_loss": 1.2e8, "long_loss": 1.6e8, "Ap": 0.002,
             "P_tension": 2.55e6, "P_completion": 2.23e6,
             "loss_detail": True, "effective_from_sigma": True}],
        "checks": [
            {"name": "钢束有效预应力三阶段追溯", "status": "ok",
             "basis": "JTG 3362-2018 §6.2（分项损失同批明细）",
             "detail": "短期损失 120.0 MPa、长期损失 160.0 MPa"},
            {"name": "成桥态混凝土应力（量级判据 0.5fck）", "status": "ok",
             "basis": "JTG 3362-2018 §7.1.5（section_strength.check 同源）",
             "detail": "1/1 个梁端具备显式截面/牌号参数"},
            {"name": "运营基本组合并发应力", "status": "ok",
             "basis": "JTG D60-2015 §4.1.5 + JTG 3362-2018 §7.1.5",
             "detail": "最大利用率 0.620（1/1 截面）"}],
        "stages": {
            "completion": {"rows": [
                {"elem": 2, "end": "i", "status": "ok",
                 "sigma_top": -1.2e6, "sigma_bot": 0.8e6, "tau": 0.1e6,
                 "util": None}]},
            "service": {"rows": [
                {"elem": 2, "end": "i", "status": "ok",
                 "sigma_top": -2.0e6, "sigma_bot": 1.1e6, "tau": 0.2e6,
                 "util": 0.62, "control": "sigma_bot"},
                {"elem": 3, "end": "j", "status": "missing_section_params",
                 "sigma_top": None, "sigma_bot": None, "tau": None,
                 "util": None}]},
            "tension": {"rows": []},
        },
        "unverified": [
            {"key": "psc_fatigue", "name": "PSC 疲劳验算",
             "status": "not_supported",
             "reason": "无疲劳应力幅/循环次数通道。"}],
    }
    r2d = Solve2DResult()
    r2d.psc_closed_loop = cl2d
    r2d.live_disp = {5: (0.0, -0.012)}
    # B-8 阶段 7：裂缝宽度 opt-in 结果（ok / fail 两态）
    r2d.crack_width = {
        "source": "Solve2DResult.crack_width", "status": "ok",
        "rows": [
            {"elem": 2, "end": "i", "Ms_kNm": 120.0, "Ml_kNm": 90.0,
             "sigma_ss_MPa": 168.0, "C1": 1.0, "C2": 1.21, "C3": 1.0,
             "rho_te": 0.021, "w_cr_mm": 0.18, "w_lim_mm": 0.20,
             "exposure": "II", "ok": True},
            {"elem": 3, "end": "j", "Ms_kNm": 150.0, "Ml_kNm": 110.0,
             "sigma_ss_MPa": 210.0, "C1": 1.0, "C2": 1.32, "C3": 1.0,
             "rho_te": 0.018, "w_cr_mm": 0.26, "w_lim_mm": 0.20,
             "exposure": "II", "ok": False}],
        "checks": [{"name": "RC 受弯构件最大裂缝宽度（JTG 3362 §6.4）",
                    "status": "fail",
                    "basis": "JTG 3362-2018 §6.4.3",
                    "detail": "最不利 E3.j Wcr=0.26 mm > 限值 0.20 mm"
                              "（II 类环境）"}],
        "unverified": [], "tables": {}}
    ts2d = derive_any(r2d)
    concls = {t.check_name: t.conclusion for t in ts2d}
    check("2D 闭环逐梁端血缘自动派生（完成/未校核/不适用如实）",
          concls.get("2D-PSC 成桥态混凝土应力 E2/i") == CONCLUSION_COMPLETE
          and concls.get("2D-PSC 运营组合应力 E2/i") == CONCLUSION_COMPLETE
          and concls.get("2D-PSC 运营组合应力 E3/j") == CONCLUSION_INCOMPLETE
          and concls.get("PSC 疲劳验算") == CONCLUSION_NOT_APPLICABLE,
          f"{len(ts2d)} 条")
    check("2D 闭环逐束有效预应力血缘（损失明细齐备判完成）",
          any(t.check_name == "2D-PSC 钢束有效预应力 T1 STAGE2"
              and t.conclusion == CONCLUSION_COMPLETE
              for t in ts2d))
    cw_tr = [t for t in ts2d if t.check_name.startswith("2D-RC 裂缝宽度")]
    check("2D 裂缝宽度逐梁端血缘（满足 pass / 超限 fail）",
          len(cw_tr) == 2
          and any(t.check_name == "2D-RC 裂缝宽度 E2/i" and t.status == "pass"
                  for t in cw_tr)
          and any(t.check_name == "2D-RC 裂缝宽度 E3/j" and t.status == "fail"
                  and t.value == 0.26 and t.limit == 0.2 for t in cw_tr))
    bdl2d = bundle(ts2d)
    from bridgestudio.spec.bridge_spec import BoundaryDef, NodeDef  # noqa: E402
    spec2d = BridgeSpec(
        nodes=[NodeDef(id=1, x=0.0), NodeDef(id=2, x=30.0)],
        boundaries=[BoundaryDef(node=1, dofs="1-2"),
                    BoundaryDef(node=2, dofs="2")])
    rep2d = report_2d.build_2d_document(r2d, spec2d, control_traces=bdl2d)
    blk2d = [b for b in rep2d.blocks if b["type"] == "checks"]
    check("2D 校核条目携带绑定审计（活载挠度无族 → 如实未注册）",
          len(blk2d) == 1 and "trace_audit" in blk2d[0]
          and blk2d[0]["trace_audit"][0]["state"] == "no_family")
    chk2d_names = {c.name for c in blk2d[0]["items"]}
    check("2D PSC 闭环判定条目进工程校核章",
          {"钢束有效预应力三阶段追溯",
           "成桥态混凝土应力（量级判据 0.5fck）",
           "运营基本组合并发应力"} <= chk2d_names,
          str(sorted(chk2d_names))[:120])
    audit2d_by_name = {a["check_name"]: a
                       for a in blk2d[0]["trace_audit"]}
    check("闭环判定条目绑定 2D 族并如实呈现（E3/j 缺参数计入未完成）",
          audit2d_by_name.get("钢束有效预应力三阶段追溯", {}).get("state")
          == "bound_complete"
          and audit2d_by_name.get("成桥态混凝土应力（量级判据 0.5fck）", {})
          .get("state") == "bound_complete"
          and audit2d_by_name.get("运营基本组合并发应力", {}).get("state")
          == "bound_incomplete",
          str({k: v.get("state") for k, v in audit2d_by_name.items()
               if k.startswith(("钢束", "成桥", "运营"))}))
    cw_item = next(c for c in blk2d[0]["items"]
                   if c.name.startswith("RC 受弯构件最大裂缝宽度"))
    check("裂缝宽度汇总条目进校核章：超限时判定 fail、血缘仍证校验完整",
          not cw_item.ok and cw_item.status == "fail"
          and audit2d_by_name.get(
              "RC 受弯构件最大裂缝宽度（JTG 3362 §6.4）", {}).get("state")
          == "bound_complete")
    notes2d = [b["text"] for b in rep2d.blocks if b["type"] == "note"]
    check("2D 绑定汇总 note 出现",
          any("血缘绑定" in t for t in notes2d))
    with tempfile.TemporaryDirectory(prefix="bs_trb_2d_") as td3:
        h2d = report_3d.write_html(rep2d, Path(td3) / "d2.html")
        h2d_txt = h2d.read_text(encoding="utf-8")
        check("2D 计算书血缘列与血缘审计章同现",
              '<th class="l">血缘</th>' in h2d_txt
              and "控制结果血缘审计（B-8）" in h2d_txt
              and "2D-PSC 运营组合应力" in h2d_txt)
        r_none = Solve2DResult()
        r_none.live_disp = {5: (0.0, -0.012)}
        rep_none = report_2d.build_2d_document(r_none, spec2d)
        blk_none = [b for b in rep_none.blocks if b["type"] == "checks"]
        check("2D 无审计包时零污染（无血缘列）",
              blk_none and all("trace_audit" not in b for b in blk_none))

    # ------------------- [8] 索承/悬索/拱体系自洽判定条目的血缘绑定
    print("\n[8] 索承成桥态 / 施工阶段索力血缘派生 + 三模型端到端绑定")
    from bridgestudio.result.result_trace import (  # noqa: E402
        CONCLUSION_COMPLETE as _CC8,
        cable_completion_traces, stage_cable_traces)

    # 离线锚点：T>0 pass / T<=0 fail（fail 仍是校核完成）
    cl_off = cable_completion_traces(
        [{"elem": 101, "anchor": 7, "T": 6.8e5, "L0": 36.38,
          "chord": 36.40, "Ltarget": 36.40, "dL": 1.1e-10},
         {"elem": 102, "anchor": 8, "T": -2.0, "L0": 30.0,
          "chord": 30.0, "Ltarget": 30.0, "dL": 0.0}],
        {"status": "ok", "converged": True, "niter": 6,
         "err_kind": "erection_geometry", "error": ""})
    check("索承成桥态逐索血缘：受拉 pass / 受压 fail 且均校核完成",
          cl_off[0].status == "pass" and cl_off[0].conclusion == _CC8
          and cl_off[1].status == "fail" and cl_off[1].conclusion == _CC8
          and cl_off[1].value == -2.0,
          f"{cl_off[0].status}/{cl_off[1].status}")
    check("几何闭合血缘：收敛 pass + 过程量披露",
          cl_off[2].status == "pass" and cl_off[2].conclusion == _CC8
          and "converged=True" in cl_off[2].detail)
    st_off = stage_cable_traces({(8, 62): {"T": -2.0, "L0": 167.8,
                                           "target": 3.465e6, "dev": 0.0,
                                           "Tdes": 3.465e6, "devDes": 0.0}})
    check("施工阶段索血缘：键 (stage, elem) 与受压 fail",
          st_off[0].check_name == "施工阶段索力 STAGE8 E62"
          and st_off[0].status == "fail" and st_off[0].conclusion == _CC8)

    # 真内核端到端：三种体系全部判定条目绑定呈现（可 SKIP，与 [4]/[5] 同门）
    exe_cab = ROOT.parent / "FEM-Eigen" / "build" / "cable_solver.exe"
    if not exe_cab.is_file():
        print("  SKIP 索承真内核端到端（缺 cable_solver.exe）")
    from solver_3d import solve as _solve8  # noqa: E402
    from model_doc import ModelDoc as _MD8  # noqa: E402
    from collections import Counter as _C8
    for kind, want_bound in ((("cable_stayed", 4), ("suspension", 7),
                              ("arch_3d", 3)) if exe_cab.is_file() else ()):
        doc = _MD8(kind, {}, dimension="3d")
        with tempfile.TemporaryDirectory(prefix="bs_trb_cable_") as td8:
            r8 = _solve8(doc.model, out_dir=Path(td8) / kind)
            ts8 = derive_traces_from_result(r8)
            au8 = bind_check_traces(r8.checks(), [t.to_dict() for t in ts8])
            states = _C8(a["state"] for a in au8)
            n_bound = sum(1 for a in au8
                          if a["state"].startswith("bound")
                          and a["n_complete"] == a["n_traces"])
            check(f"{kind} 体系判定条目全部绑定（{want_bound} 条判定级）",
                  n_bound >= want_bound
                  and all(t.conclusion in (_CC8, CONCLUSION_INCOMPLETE)
                          for t in ts8),
                  f"血缘 {len(ts8)} 条 / 绑定完成 {n_bound} / "
                  f"{dict(states)}")

    # ------------------- [9] 疲劳通道（opt-in）逐端血缘 + 2D 校核章/疲劳章
    print("\n[9] 疲劳通道逐端血缘派生 + 2D 计算书校核章与疲劳章")
    import fatigue_sn as fsn9  # noqa: E402
    from bridgestudio.result.result_trace import (  # noqa: E402
        CONCLUSION_COMPLETE as _CC9, fatigue_traces_2d,
        families_for_check)

    curve9 = {"delta_sigma_C_MPa": 100.0, "m": 3.0,
              "source": "守卫显式曲线"}
    base_fat = {
        "source": "bridgestudio.fatigue_d60", "status": "fail", "model": "III",
        "rows": [
            {"elem": 2, "end": "i", "model": "III", "dN_kN": 1.0,
             "dMy_kNm": 20.0, "dVz_kN": 2.0, "sigma_delta_MPa": 100.0,
             "allowable_MPa": 120.0, "ok": True},
            {"elem": 3, "end": "j", "model": "III", "dN_kN": 2.0,
             "dMy_kNm": 30.0, "dVz_kN": 3.0, "sigma_delta_MPa": 150.0,
             "allowable_MPa": 120.0, "ok": False}],
        "checks": [{
            "name": "JTG D60 §4.3.7 疲劳模型 III 受拉钢筋应力幅（显式限值）",
            "status": "fail",
            "basis": "JTG D60-2015 §4.3.7（疲劳荷载计算模型 I/II/III）",
            "detail": "最不利 E3.j Δσs=150.00 MPa > 显式限值 120 MPa"}],
        "tables": {"fatigue_stress_range_table": {
            "title": "应力幅表", "headers": ["单元"], "rows": [["2"]],
            "note": "仅受弯 RC 构件；不含 PSC、钢筋连接细节与 S-N 累积损伤。"}},
        "unverified": [{"key": "concrete_fatigue_code_limit",
                        "name": "混凝土构件疲劳规范限值与累积损伤",
                        "status": "not_supported",
                        "reason": "尚未开展 S-N/Miner 累积损伤验算。"}],
        "note": "应力幅对照",
        "spectrum": {
            "source": "bridgestudio.fatigue_d60", "status": "ok",
            "rows": [
                {"elem": 2, "end": "i", "range_MPa": 100.0,
                 "cycles_per_pass": 1.0,
                 "bins": fsn9.rainflow_bins([0.0, 100.0, 0.0])},
                {"elem": 3, "end": "j", "range_MPa": 150.0,
                 "cycles_per_pass": 1.0,
                 "bins": fsn9.rainflow_bins([0.0, 150.0, 0.0])}],
            "note": "单次通过谱"},
    }
    fat_state = fsn9.attach_traffic_damage(
        base_fat, sn_curve=curve9, traffic={"cycles": 1.0e6})
    r_f = Solve2DResult()
    r_f.fatigue = fat_state
    r_f.live_disp = {5: (0.0, -0.012)}
    ftr = [t for t in derive_any(r_f)
           if t.check_name.startswith("2D-疲劳")]
    st_tr = {t.check_name: t for t in ftr}
    check("疲劳逐端血缘：显式限值 pass/fail 与 Miner pass/fail 均校核完成",
          len(ftr) == 4
          and st_tr["2D-疲劳应力幅 E2/i"].status == "pass"
          and st_tr["2D-疲劳应力幅 E3/j"].status == "fail"
          and st_tr["2D-疲劳应力幅 E3/j"].value == 150.0
          and st_tr["2D-疲劳应力幅 E3/j"].limit == 120.0
          and all(t.conclusion == _CC9 for t in ftr),
          f"{len(ftr)} 条")
    check("疲劳 Miner 血缘带 S-N 来源 / 通过次数 / 变幅谱口径与 D 值",
          st_tr["2D-疲劳累积损伤 E2/i"].status == "pass"
          and st_tr["2D-疲劳累积损伤 E3/j"].status == "fail"
          and abs(st_tr["2D-疲劳累积损伤 E2/i"].value - 0.5) < 1e-9
          and abs(st_tr["2D-疲劳累积损伤 E3/j"].value - 1.6875) < 1e-9
          and "变幅雨流谱" in st_tr[
              "2D-疲劳累积损伤 E2/i"].location["load_case"]
          and any(p["name"] == "SNCurve.source" for p in st_tr[
              "2D-疲劳累积损伤 E2/i"].parameter_sources)
          and "Palmgren-Miner" in st_tr[
              "2D-疲劳累积损伤 E2/i"].code_clause)
    only_range = {
        "source": "bridgestudio.fatigue_d60", "status": "stress_range_only",
        "model": "I",
        "rows": [{"elem": 2, "end": "i", "sigma_delta_MPa": 100.0,
                  "allowable_MPa": None, "ok": None}],
        "checks": [], "tables": {}, "unverified": [], "note": "",
    }
    check("stress_range_only / refused 不产出疲劳血缘（无判据无校核完成）",
          fatigue_traces_2d(only_range) == []
          and fatigue_traces_2d({"status": "refused", "rows": [],
                                 "note": "x"}) == [])
    dyn = Check("JTG D60 §4.3.7 疲劳模型 III 受拉钢筋应力幅（显式限值）",
                False, "d", level="error")
    miner_c = Check("疲劳累积损伤 Palmgren-Miner（显式 S-N 曲线与通过次数）",
                    False, "d", level="error")
    check("血缘族注册：动态模型名走前缀、Miner 走精确名",
          families_for_check(dyn) == ("2D-疲劳应力幅",)
          and families_for_check(miner_c) == ("2D-疲劳累积损伤",)
          and CHECK_TRACE_FAMILIES.get(miner_c.name) == ("2D-疲劳累积损伤",))
    rep_f = report_2d.build_2d_document(r_f, spec2d,
                                        control_traces=bundle(ftr))
    blk_f = [b for b in rep_f.blocks if b["type"] == "checks"]
    au_f = {a["check_name"]: a for a in blk_f[0]["trace_audit"]}
    names_f = {c.name for c in blk_f[0]["items"]}
    check("2D 校核章进两条疲劳判定条目并绑定 2D 疲劳族（均完成）",
          dyn.name in names_f and miner_c.name in names_f
          and au_f[dyn.name]["state"] == "bound_complete"
          and au_f[dyn.name]["families"] == ("2D-疲劳应力幅",)
          and au_f[miner_c.name]["state"] == "bound_complete"
          and au_f[miner_c.name]["families"] == ("2D-疲劳累积损伤",),
          str({k: v["state"] for k, v in au_f.items()
               if k.startswith(("JTG D60", "疲劳累积"))}))
    h1_f = [b["text"] for b in rep_f.blocks if b["type"] == "h1"]
    check("2D 计算书出疲劳章与应力幅 / Miner / 变幅谱表",
          any("疲劳荷载应力幅与累积损伤" in x for x in h1_f)
          and {"fatigue_stress_range_table", "fatigue_miner_table",
               "fatigue_spectrum_miner_table"} <= set(rep_f.tables)
          and any("未验项：混凝土构件疲劳规范限值与累积损伤"
                  in str(b.get("text"))
                  for b in rep_f.blocks if b["type"] == "note"))
    with tempfile.TemporaryDirectory(prefix="bs_trb_fat_") as td9:
        h_f = report_3d.write_html(rep_f, Path(td9) / "fat.html")
        htxt_f = h_f.read_text(encoding="utf-8")
        check("2D 疲劳计算书 HTML 呈现校核血缘列与疲劳章表",
              '<th class="l">血缘</th>' in htxt_f
              and "疲劳荷载应力幅与累积损伤" in htxt_f
              and "2D-疲劳累积损伤" in htxt_f)
        dx9 = report_3d.write_docx(rep_f, Path(td9) / "fat.docx")
        dxtxt9 = docx_text(dx9)
        check("2D 疲劳计算书 DOCX 含疲劳章与血缘文字",
              "疲劳荷载应力幅与累积损伤" in dxtxt9
              and "2D-疲劳累积损伤" in dxtxt9)
    r_nf = Solve2DResult()
    r_nf.live_disp = {5: (0.0, -0.012)}
    rep_nf = report_2d.build_2d_document(r_nf, spec2d)
    check("2D 无疲劳请求（not_requested）整章不出现、校核章无疲劳条目",
          not any("疲劳" in str(b.get("text", ""))
                  for b in rep_nf.blocks if b["type"] in ("h1", "note"))
          and not set(rep_nf.tables) & {
              "fatigue_stress_range_table", "fatigue_miner_table",
              "fatigue_spectrum_miner_table", "fatigue_pass_spectrum_table"}
          and all("疲劳" not in c.name for b in rep_nf.blocks
                  if b["type"] == "checks" for c in b["items"]))
    r_or = Solve2DResult()
    r_or.fatigue = only_range
    r_or.live_disp = {5: (0.0, -0.012)}
    rep_or = report_2d.build_2d_document(r_or, spec2d)
    blk_or = [b for b in rep_or.blocks if b["type"] == "checks"]
    check("stress_range_only 出疲劳章但不进校核章（无判据不冒充判定）",
          any("疲劳荷载应力幅与累积损伤" in str(b.get("text", ""))
              for b in rep_or.blocks if b["type"] == "h1")
          and not any(c.name.startswith(("JTG D60 §4.3.7 疲劳",
                                         "疲劳累积损伤"))
                      for b in blk_or for c in b["items"]))

    n_pass = sum(ok for _, ok, _ in CHECKS)
    print("\n" + "=" * 78)
    print(f"汇总: {n_pass}/{len(CHECKS)} PASS")
    print("=" * 78)
    return 0 if n_pass == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
