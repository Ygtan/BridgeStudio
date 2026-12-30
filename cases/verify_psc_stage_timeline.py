#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""B-6a 守卫：PSC 逐阶段损失/张拉历史/截面形成时间轴与 B-8 血缘闭环。

钉死：
  1. 分项损失同源互核（σcon−Σσli=σpe、σpe/σcon=RATIO、P·RATIO=Pe）与龄期
     演化单调性/张拉时刻交叉核对；任一坏行进 unverified，绝不补零；
  2. 截面形成（激活/钝化累计）与放张/重新激活事件逐阶段重建；
  3. 未启用 STAGEEVOL、缺混凝土阶段应力、未分离协同次内力一律如实留缺口，
     不把「未校核」写成「校核完成」；
  4. 经 ``derive_traces_from_result`` 后，张拉阶段分项损失缺口按真实内核
     证据闭合，后续阶段仍保持诚实缺口；
  5. 有 FEM-Eigen 真内核时追加真实 3D STAGEEVOL+生命周期结果对拍，无内核
     时离线全过并明确 SKIP；默认 .dat 零污染。
"""
from __future__ import annotations

import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "cases"))

import prestress_stage_state as PSS  # noqa: E402
import psc_stage_timeline as TL  # noqa: E402
from bridgestudio.result.result_trace import (CONCLUSION_INCOMPLETE,
                                              derive_traces_from_result)
from result_3d import SolveResult  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


def _loss(sc: float, sl: tuple[float, ...], p: float) -> tuple[dict, dict, dict]:
    spe = sc - sum(sl)
    ratio = spe / sc
    d = {"SIGMA_CON": sc, "SPE": spe, "RATIO": ratio}
    d.update({f"SL{i + 1}": v for i, v in enumerate(sl)})
    return d, {"P": p, "Pe": p * ratio}, {"P": p, "LOSS": ratio,
                                          "PE": p * ratio, "SPE": spe,
                                          "SL6": sl[5]}


def _state_line(stage: int, t_stage: int, pid: int, sc: float, p: float,
                t: float, loss_val: float, sl6: float, active: bool = True) -> str:
    spe = sc * loss_val
    pe = p * loss_val
    tail = "" if active else " ACTIVE=0"
    return (f"STAGE{stage} T{t_stage} P{pid} SIGMA_CON={sc:.12g} T0=3 "
            f"T={t:.12g} P={p:.12g} LOSS={loss_val:.12g} "
            f"PE={pe:.12g} SPE={spe:.12g} SL6={sl6:.12g}{tail}")


class _Stage:
    def __init__(self, sid: int, activate=(), deactivate=(), time=0.0,
                 release=(), reactivate=()):
        self.id = sid
        self.activate = list(activate)
        self.deactivate = list(deactivate)
        self.time = time
        self.prestress_release = list(release)
        self.prestress_reactivate = list(reactivate)


class _Model:
    def __init__(self, stages):
        self.stages = stages


def fixtures(*, with_model: bool = True, with_state: bool = True,
             with_concrete: bool = True, with_secondary: bool = True):
    sc = 1.4e9
    p = 1.0e6
    sl1 = (30e6, 40e6, 10e6, 20e6, 60e6, 0.0)
    l11, f11, s11 = _loss(sc, sl1, p)
    sl2 = (45e6, 35e6, 12e6, 18e6, 40e6, 0.0)
    l12, f12, s12 = _loss(sc, sl2, p)
    sl3 = (30e6, 40e6, 10e6, 20e6, 70e6, 25e6)
    l31, f31, s31 = _loss(sc, sl3, p * 0.5)
    loss_map = {(1, 1): l11, (1, 2): l12, (3, 1): l31}
    force_map = {(1, 1): f11, (1, 2): f12, (3, 1): f31}
    lines = [
        _state_line(1, 1, 1, sc, p, 3.0, s11["LOSS"], s11["SL6"]),
        _state_line(1, 1, 2, sc, p, 3.0, s12["LOSS"], s12["SL6"]),
        _state_line(2, 1, 1, sc, p, 28.0, s11["LOSS"] - 0.01, 15e6),
        _state_line(2, 1, 2, sc, p, 28.0, s12["LOSS"] - 0.01, 12e6),
        _state_line(3, 3, 1, sc, p * 0.5, 56.0, s31["LOSS"], s31["SL6"]),
    ]
    state = PSS.parse_rows(lines, source="probe_summary.txt", basis="3d_stage")
    assert state["status"] == "state_ok", state
    model = _Model([
        _Stage(1, activate=[1, 2, 3], time=3.0),
        _Stage(2, activate=[4, 5], time=28.0, release=[(1, 2)]),
        _Stage(3, activate=[6], deactivate=[1], time=56.0,
               reactivate=[(1, 2)]),
    ]) if with_model else None
    res = SolveResult(kind="grillage3d",
                      stage_prestress_loss=loss_map,
                      stage_prestress=force_map,
                      stage_prestress_state=state)
    opts = {}
    if with_concrete:
        opts["concrete_stress"] = {(1, 1): -5e6, (1, 2): -4e6, (3, 1): -6e6}
    if with_secondary:
        opts["secondary_moment"] = {(1, 1): 1e4, (1, 2): 2e4, (3, 1): 3e4}
    return res, model, opts


def main() -> int:
    print("\n[1] 完整同源证据 → 时间轴闭环")
    res, model, opts = fixtures()
    tl = TL.evaluate(res, model, **opts)
    check("分项损失与龄期演化全部通过同源互核",
          tl["status"] == "complete" and tl["counts"]["tendons_ok"] == 3
          and tl["counts"]["tendons_rejected"] == 0
          and not tl["unverified"], str(tl["unverified"]))
    check("龄期单调性与张拉时刻 SPE/LOSS/SL6 交叉核对通过",
          tl["age_evolution"]["status"] == "ok"
          and tl["age_evolution"]["groups"] == 3
          and tl["age_evolution"]["cross_checked"] == 3
          and not tl["age_evolution"]["violations"])
    check("分项损失映射保留 σl1..σl6 且无伪造",
          set(TL.loss_components_map(tl)) == {(1, 1), (1, 2), (3, 1)}
          and all(set(TL.loss_components_map(tl)[k]) == set(TL.LOSS_KEYS)
                  for k in TL.loss_components_map(tl)))
    check("截面形成累计激活/钝化与放张/重新激活事件重建",
          [r["active_elements"] for r in tl["stage_formation"]] == [3, 5, 5]
          and tl["stage_formation"][2]["deactivate"] == [1]
          and len(tl["lifecycle"]) == 2
          and tl["lifecycle"][0]["release"] == [(1, 2)]
          and tl["lifecycle"][1]["reactivate"] == [(1, 2)])
    t = TL.table(tl)
    ft = TL.formation_table(tl)
    check("审计表物料列全 σl1..σl6、Pe 与截面形成事件",
          t is not None and len(t["rows"]) == 3
          and len(t["headers"]) == 12 and ft is not None
          and len(ft["rows"]) == 3 and "重新激活" in ft["rows"][2][-1])

    print("\n[2] 接入 B-8 控制血缘：张拉阶段分项损失缺口按真实证据闭合")
    traces = derive_traces_from_result(res)
    psc = [x for x in traces if "PSC阶段预应力状态" in x.check_name]
    check("张拉阶段不再误报分项损失缺口，改用内核同源互核结果",
          len(psc) == 5 and all(
              "逐阶段 σl1..σl6 分项损失未完整追溯" not in x.unverified
              for x in psc if x.location.get("stage") == 1))
    check("后续阶段仍诚实保留分项损失/混凝土应力/次内力缺口",
          all(x.conclusion == CONCLUSION_INCOMPLETE for x in psc)
          and any("逐阶段 σl1..σl6 分项损失未完整追溯" in x.unverified
                  for x in psc if x.location.get("stage") == 2))

    print("\n[3] 负向突变：坏行一律拒绝，不补零、不冒充完整")
    bad_cases = [
        ("缺 SL6", lambda d: d.stage_prestress_loss[(1, 1)].pop("SL6")),
        ("σcon−Σσli ≠ SPE", lambda d: d.stage_prestress_loss[(1, 1)].__setitem__("SL2", 41e6)),
        ("RATIO ≠ SPE/σcon", lambda d: d.stage_prestress_loss[(1, 2)].__setitem__("RATIO", 0.9)),
        ("Pe ≠ P·RATIO", lambda d: d.stage_prestress[(1, 1)].__setitem__("Pe", 900000.0)),
        ("负分项损失", lambda d: d.stage_prestress_loss[(1, 1)].__setitem__("SL3", -10e6)),
    ]
    for label, mutate in bad_cases:
        r2, m2, o2 = fixtures()
        mutate(r2)
        out = TL.evaluate(r2, m2, **o2)
        check(f"拒绝{label}",
              out["counts"]["tendons_rejected"] == 1
              and out["status"] == "incomplete"
              and any("分项损失拒绝" in u for u in out["unverified"]),
              str(out["unverified"])[:110])

    r3, m3, o3 = fixtures()
    bad_state = PSS.parse_rows([
        _state_line(1, 1, 1, 1.4e9, 1e6, 3.0, 0.9, 0.0),
        _state_line(2, 1, 1, 1.4e9, 1e6, 28.0, 0.95, 10e6),
    ], source="probe", basis="3d_stage")
    r3.stage_prestress_state = bad_state
    out3 = TL.evaluate(r3, m3, **o3)
    check("拒绝龄期有效系数反增",
          out3["age_evolution"]["violations"]
          and any("龄期演化互核失败" in u for u in out3["unverified"]))

    r4, m4, o4 = fixtures()
    bad_cross = PSS.parse_rows([
        _state_line(1, 1, 1, 1.4e9, 1e6, 3.0, 0.85, 0.0),
    ], source="probe", basis="3d_stage")
    r4.stage_prestress_state = bad_cross
    out4 = TL.evaluate(r4, m4, **o4)
    check("拒绝张拉时刻 SPE/LOSS 与分项明细不符",
          any("张拉阶段 SPE 与分项明细不符" in v
              for v in out4["age_evolution"]["violations"]))

    print("\n[4] 缺项与边界：不伪造协同/混凝土应力/截面形成")
    r5, m5, o5 = fixtures(with_concrete=False, with_secondary=False)
    out5 = TL.evaluate(r5, m5, **o5)
    check("缺混凝土阶段应力与次内力分离时结论诚实未闭环",
          out5["status"] == "incomplete"
          and any("混凝土阶段应力未追溯" in u for u in out5["unverified"])
          and any("钢束—混凝土协同次内力未分离追溯" in u
                  for u in out5["unverified"])
          and out5["secondary_status"] == "not_separated"
          and out5["secondary_basis"].startswith("JTG 3362-2018 §6.1.6"))
    r6, m6, o6 = fixtures(with_model=False)
    out6 = TL.evaluate(r6, m6, **o6)
    check("缺模型阶段时截面形成如实标未追溯",
          any("截面形成未追溯" in u for u in out6["unverified"])
          and out6["stage_formation"] == [])
    r7, _, _ = fixtures()
    r7.stage_prestress_loss = {}
    r7.stage_prestress = {}
    out7 = TL.evaluate(r7)
    check("无阶段预应力结果返回 not_applicable",
          out7["status"] == "not_applicable" and TL.table(out7) is None)
    inactive = PSS.parse_rows([
        _state_line(1, 1, 1, 1.4e9, 1e6, 3.0, 0.9, 0.0),
        _state_line(2, 1, 1, 1.4e9, 1e6, 28.0, 0.88, 10e6, active=False),
    ], source="probe", basis="3d_stage")
    r8, m8, o8 = fixtures()
    r8.stage_prestress_state = inactive
    out8 = TL.evaluate(r8, m8, **o8)
    check("ACTIVE=0 放张态理论龄期保留但如实列入未验",
          any("处于放张状态" in u for u in out8["unverified"]))
    check("表物料返回 JSON 可序列化结构",
          __import__("json").dumps({"t": TL.table(tl), "f": ft},
                                   ensure_ascii=False, allow_nan=False))

    print("\n[5] 真内核 3D STAGEEVOL + 生命周期结果对拍（opt-in）")
    exe = ROOT.parent / "FEM-Eigen" / "build" / "example_3d_grillage.exe"
    if not exe.is_file():
        print("  SKIP 真实 3D STAGEEVOL 时间轴（缺 example_3d_grillage.exe）")
    else:
        import fem_eigen_3d  # noqa: E402
        from grillage_3d import build_box_grillage_3d  # noqa: E402
        from model_spec_3d import PrestressLoss3D, Stage3D, validate_model_3d  # noqa: E402
        from stage_lifecycle import apply_stage_lifecycle  # noqa: E402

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
        refs = [[k, j] for k in (1, 2, 3) for j in (1, 2, 3)]
        apply_stage_lifecycle(
            m.stages,
            [{"stage": 4, "release": refs, "time": 150.0},
             {"stage": 5, "reactivate": refs, "time": 200.0}],
            lambda sid: Stage3D(id=sid))
        check("真内核 STAGEEVOL+生命周期模型校验通过",
              not validate_model_3d(m)[0] and "STAGEEVOL=1" in m.to_dat(),
              str(validate_model_3d(m)[0])[:100])
        with tempfile.TemporaryDirectory(prefix="bs_psc_tl_") as td:
            raw = fem_eigen_3d.solve_3d(m, Path(td) / "age", "age.dat")
            r = SolveResult(kind="grillage3d",
                            stage_prestress_loss=raw.get("stage_prestress_loss") or {},
                            stage_prestress=raw.get("stage_prestress") or {},
                            stage_prestress_state=raw.get("stage_prestress_state") or {})
            real = TL.evaluate(r, m)
            check("真内核分项损失全部通过同源互核且状态表交叉核对",
                  real["counts"]["tendons_ok"] == 9
                  and real["counts"]["tendons_rejected"] == 0
                  and real["age_evolution"]["cross_checked"] == 9
                  and not real["age_evolution"]["violations"],
                  f"ok={real['counts']['tendons_ok']} "
                  f"rej={real['counts']['tendons_rejected']} "
                  f"cross={real['age_evolution']['cross_checked']} "
                  f"unv={real['unverified'][:2]}")
            check("真内核截面形成与放张/重新激活事件逐阶段重建",
                  len(real["stage_formation"]) == 5
                  and len(real["lifecycle"]) == 2
                  and any("处于放张状态" in u for u in real["unverified"]))
            traces_real = derive_traces_from_result(r)
            check("真内核结果自动派生 B-8 血缘且分项损失证据进入参数来源",
                  len(traces_real) > 0
                  and any("stage_prestress_loss" in str(x.parameter_sources)
                          for x in traces_real)
                  and all(x.conclusion == CONCLUSION_INCOMPLETE for x in traces_real))

    n_pass = sum(ok for _, ok, _ in CHECKS)
    print(f"\n汇总: {n_pass}/{len(CHECKS)} PASS")
    return 0 if n_pass == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
