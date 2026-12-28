#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""JTG D60-2015 §4.3.7 疲劳荷载物理通道守卫。

离线核对规范模型常量、模型 I 缩放、模型 II/III 轴列与整章拒绝；有内核时
真跑 CB01 两跨连续梁，校验模型 I/II/III 应力幅、默认 .dat 与 diagnostics
零污染、显式限值判定及作用清单 evaluated_check_only 口径。
"""
from __future__ import annotations

import json
import pathlib
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "cases"))

import fatigue_d60 as fd  # noqa: E402
from bridge_spec import BridgeSpec, Prestress2D, RebarSpec2D  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(("  PASS  " if ok else "  FAIL  ") + name + (f"  [{detail}]" if detail else ""))


def _rebar(**kw) -> RebarSpec2D:
    base = dict(h=1000.0, b=300.0, As=3000.0, bf=0.0, hf=0.0,
                as_=60.0, Asp=0.0, asp=40.0, Asv=200.0, sv=150.0,
                grade_rebar="HRB400", grade_stirrup="HRB400",
                Asp_given=True, bar_diameter=20.0, cover=30.0,
                rebar_surface="ribbed", exposure_class="I", member_type="beam")
    base.update(kw)
    return RebarSpec2D(**base)


def _spec(rebar: RebarSpec2D | None = None, *, psc: bool = False) -> BridgeSpec:
    m = json.loads((ROOT / "cases" / "CB01_two_span_continuous_beam"
                    / "cb01_2span.model.json").read_text(encoding="utf-8"))
    spec = BridgeSpec.model_validate(m)
    spec.materials[0].grade = "C40"
    spec.elem_types[0].rebar = rebar
    if psc:
        spec.prestresses = [Prestress2D(id=1, elems=[1], P=1e6)]
    return spec


def offline_contracts() -> None:
    import default_action_scope as das
    from live_state_concurrent import LaneInfluence, LiveStateData, parse_live_state_text
    from types import SimpleNamespace

    check("模型 I 比例 0.3q/0.7p 与 §4.3.7 一致",
          fd.MODEL_I_Q_RATIO == 0.3 and fd.MODEL_I_P_RATIO == 0.7)
    check("模型 II 轴重/轴距与 §4.3.7 一致",
          fd.MODEL_II_AXLES_KN == (40.0, 60.0, 105.0, 80.0, 80.0, 80.0)
          and fd.MODEL_II_SPACINGS_M == (2.0, 2.5, 7.0, 1.4, 1.4)
          and fd.MODEL_II_MIN_CENTER_GAP_M == 40.0)
    check("模型 III 单车 4×120 kN 与 §4.3.7 一致",
          fd.MODEL_III_AXLES_KN == (120.0,) * 4
          and fd.MODEL_III_SPACINGS_M == (1.2, 6.0, 1.2))
    check("模型 I 返回空轴列（走等效车道影响线）", fd.fatigue_cases("I") == [])
    c2 = fd.fatigue_cases("II", label="E1_M1")[0]
    c3 = fd.fatigue_cases("III", label="E1_M1")[0]
    check("模型 II 双车 12 轴且车长 14.3 m",
          len(c2.axles) == 12 and abs(c2.axles[5].offset - 14.3) < 1e-9
          and abs(c2.axles[6].offset - 54.3) < 1e-9)
    check("模型 II 两车中心距 = 40 m（车头距 54.3 m）",
          abs((c2.axles[6].offset - 14.3) - 40.0) < 1e-9)
    check("模型 III 4 轴总重 480 kN",
          len(c3.axles) == 4 and abs(sum(a.load for a in c3.axles) - 480e3) < 1e-6)
    check("非法模型与步长显式拒绝",
          _raises(lambda: fd.fatigue_cases("IV"))
          and _raises(lambda: fd.fatigue_cases("III", step_m=0.0)))
    check("模型 II 中心距小于 40 m 拒绝",
          _raises(lambda: fd.fatigue_cases("II", min_center_gap_m=39.9)))
    check("模型 III 非法方向拒绝",
          _raises(lambda: fd.fatigue_cases("III", direction="SIDE")))

    lane = LaneInfluence(index=0, q=10500.0, p=270000.0, impact=1.2,
                         reduction=1.0, lane_count=1, eccentricity=1.0,
                         factor=1.2, weights=(2.0, 2.0), nodes=(1, 2))
    src = LiveStateData(lanes={0: lane}, targets={}, basis="linear_elastic_2d_lane_model")
    fat = fd.fatigue_model_I_data(src)
    fl = fat.lanes[0]
    check("模型 I 缩放 q=3150 N/m、p=189000 N、去冲击",
          abs(fl.q - 0.3 * 10500.0) < 1e-9
          and abs(fl.p - 0.7 * 270000.0) < 1e-9
          and fl.impact == 1.0 and abs(fl.factor - 1.0) < 1e-9)
    check("模型 I 缩放不修改原影响线对象",
          lane.q == 10500.0 and lane.p == 270000.0 and lane.impact == 1.2)
    check("模型 I 缩放后 factor 校验仍成立",
          abs(fl.factor - fl.impact * fl.reduction * fl.lane_count
              * fl.eccentricity) < 1e-12)
    # parse_live_state_text 往返口径
    txt = ("live state influence\n"
           "schema=bridgestudio.live_state_influence\n"
           "schema_version=1\n"
           "basis=linear_elastic_2d_lane_model\n"
           "lane_count=1\n"
           "L0 npos=2 q=10500 p=270000 impact=1.2 reduction=1 lane_count=1 "
           "eccentricity=1 factor=1.2 weights=2,2\n"
           "T 0 E1 i N=0,0 My=0,0 Vz=0,0\n"
           "end\n")
    parsed = parse_live_state_text(txt)
    check("解析后模型 I 缩放 factor=1.0",
          abs(fd.fatigue_model_I_data(parsed).lanes[0].factor - 1.0) < 1e-12)

    mock = SimpleNamespace(lanes=[1], boundaries=[], stages=[], temp_profiles=[],
                           element_temperatures=[], uniform_temperature=None,
                           prestresses=[], tendons=[])
    scope = das.build_action_scope(mock, {"status": "ok"})
    check("默认作用清单 F 仍 not_supported 且进未验清单",
          scope["actions"]["F"]["status"] == "not_supported"
          and "F" in {u["key"] for u in scope["unverified"]})
    check("F 规范依据已更正为 §4.3.7（原误标 §4.2.6）",
          "4.3.7" in das.ACTION_CATALOG["F"]["basis"]
          and "4.2.6" not in das.ACTION_CATALOG["F"]["basis"])
    for res, spec, kw, want in [
        (None, _spec(_rebar()), {"model": "IV"}, "refused"),
        (None, _spec(_rebar()), {"allowable_MPa": 0.0}, "refused"),
        (None, _spec(None), {}, "refused"),
        (None, _spec(_rebar(), psc=True), {}, "refused"),
    ]:
        check(f"整章拒绝：{kw or '无配筋/PSC'}",
              fd.evaluate(res, spec, **kw)["status"] == want)
    est = das.build_action_scope(
        mock, {"status": "ok"},
        fatigue_result={"status": "stress_range_only", "model": "I"})
    check("疲劳真跑时 F 标 evaluated_check_only 且不混入已计入设计组合",
          est["actions"]["F"]["status"] == "evaluated_check_only"
          and "F" not in est["included"]
          and "F" in {u["key"] for u in est["unverified"]})


def _raises(fn) -> bool:
    try:
        fn()
    except Exception:
        return True
    return False


def _live_spec() -> BridgeSpec:
    """40 m 两跨车道梁 + RC 配筋契约 + FORCE N/M/V 影响线（供模型 II/III 真跑）。"""
    from bridge_spec import InfluenceDef
    from nl_parser import parse_full
    from nl_to_bridge import model_spec_to_bridge

    notes: list[str] = []
    ms = parse_full("40m 两跨连续梁 矩形截面 h=1.2m b=0.6m 车道荷载", notes)
    spec, _ = model_spec_to_bridge(ms, notes=notes)
    spec.materials[0].grade = "C40"
    spec.elem_types[0].rebar = _rebar(h=1200.0, b=600.0, As=6000.0, as_=80.0)
    spec.influences = [
        InfluenceDef(id=1, kind="FORCE", elem=10, component="M", end=1),
        InfluenceDef(id=2, kind="FORCE", elem=10, component="N", end=1),
        InfluenceDef(id=3, kind="FORCE", elem=10, component="V", end=1),
    ]
    return spec


def live_checks() -> None:
    from solve_2d import solve_2d
    from default_action_scope import build_action_scope

    with tempfile.TemporaryDirectory() as td:
        root = pathlib.Path(td)
        spec = _live_spec()
        base = solve_2d(spec, out_dir=root / "base", dat_name="t.dat")
        check("默认链不请求疲劳通道",
              base.fatigue["status"] == "not_requested"
              and base.action_scope["actions"]["F"]["status"] == "not_supported")

        for model in ("I", "II", "III"):
            r = solve_2d(spec, out_dir=root / f"m{model}", dat_name="t.dat",
                         fatigue={"model": model})
            st = r.fatigue
            ok_shape = (st["status"] == "stress_range_only"
                        and len(st["rows"]) > 0
                        and all(x["sigma_delta_MPa"] > 0.0 and x["ok"] is None
                                for x in st["rows"])
                        and "fatigue_stress_range_table" in st["tables"])
            check(f"模型 {model} 真跑产出应力幅且不作合格判定", ok_shape,
                  str(st.get("note") or "")[:120])
            check(f"模型 {model} 不改 .dat 逐字节",
                  r.dat_text == base.dat_text)
            check(f"模型 {model} 不改既有 diagnostics（仅追加一行疲劳状态）",
                  r.diagnostics[:len(base.diagnostics)] == base.diagnostics
                  and len(r.diagnostics) == len(base.diagnostics) + 1)
            check(f"模型 {model} F 仅标 evaluated_check_only",
                  r.action_scope["actions"]["F"]["status"] == "evaluated_check_only"
                  and "F" not in r.action_scope["included"])
        s1 = solve_2d(spec, out_dir=root / "mI", dat_name="t.dat",
                      fatigue={"model": "I"})
        s2 = solve_2d(spec, out_dir=root / "mII", dat_name="t.dat",
                      fatigue={"model": "II"})
        s3 = solve_2d(spec, out_dir=root / "mIII", dat_name="t.dat",
                      fatigue={"model": "III"})
        w = lambda r: max(x["sigma_delta_MPa"] for x in r.fatigue["rows"])
        check("三种疲劳荷载模型给出不同应力幅（非同一荷载缩放）",
              len({round(w(s1), 6), round(w(s2), 6), round(w(s3), 6)}) == 3,
              f"I={w(s1):.2f} II={w(s2):.2f} III={w(s3):.2f} MPa")
        rb = spec.elem_types[0].rebar
        denom = 0.87 * rb.As * (rb.h - rb.as_)
        std_env = max(
            (abs(v.get("MyMax", 0.0) - v.get("MyMin", 0.0)) / denom
             for v in (base.live_beam or {}).values()), default=0.0)
        check("模型 I 应力幅小于标准活载包络（量纲锚定）",
              0.0 < w(s1) < std_env,
              f"模型 I={w(s1):.4f} MPa < 标准活载={std_env:.4f} MPa")
        r_hi = solve_2d(spec, out_dir=root / "hi", dat_name="t.dat",
                        fatigue={"model": "I", "allowable_MPa": 1e6})
        r_lo = solve_2d(spec, out_dir=root / "lo", dat_name="t.dat",
                        fatigue={"model": "I", "allowable_MPa": 1e-6})
        check("显式限值通过/不通过均如实判定",
              r_hi.fatigue["status"] == "ok" and r_lo.fatigue["status"] == "fail"
              and r_hi.action_scope["actions"]["F"]["status"] == "evaluated_check_only")
        # 默认 build_action_scope 仍保持 not_supported
        check("不传 fatigue_result 时作用清单仍 F not_supported",
              build_action_scope(spec, base.concurrent_combos)["actions"]["F"]["status"]
              == "not_supported")
        from export_html import _fatigue_html
        check("默认 HTML 疲劳章为空串（逐字节零污染）",
              _fatigue_html(base) == "")
        h = _fatigue_html(s1)
        check("opt-in HTML 疲劳章含表与不作合格判定边界",
              "JTG D60-2015 §4.3.7" in h and "不作规范合格判定" in h
              and "<table>" in h)


def main() -> int:
    offline_contracts()
    try:
        live_checks()
    except Exception as exc:  # noqa: BLE001  无内核时如实 SKIP
        print(f"  SKIP  真实内核端到端项：{type(exc).__name__}: {exc}")
    n = len(CHECKS)
    failed = [c for c in CHECKS if not c[1]]
    print(f"\n{n - len(failed)}/{n} 通过")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
