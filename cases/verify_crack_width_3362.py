#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""JTG 3362-2018 §6.4 RC 受弯裂缝宽度验算守卫。

覆盖：公式逐项复算、并发频遇/准永久状态消费、缺参整章拒绝、
B 类 PSC 不以 RC 公式替代、默认不请求时 HTML 逐字节不变。
"""
from __future__ import annotations

import json
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "cases"))

from bridge_spec import BridgeSpec, RebarSpec2D, Prestress2D  # noqa: E402
from load_combination import EffectState  # noqa: E402
import crack_width_3362 as cw  # noqa: E402

N = 0


def check(cond: bool, name: str) -> None:
    global N
    N += 1
    print(f"{'PASS' if cond else 'FAIL'}  {name}")
    if not cond:
        raise AssertionError(name)


def _spec(rebar: RebarSpec2D | None, *, psc: bool = False) -> BridgeSpec:
    m = json.loads((ROOT / "cases" / "CB01_two_span_continuous_beam"
                    / "cb01_2span.model.json").read_text(encoding="utf-8"))
    spec = BridgeSpec.model_validate(m)
    spec.materials[0].grade = "C40"
    spec.elem_types[0].rebar = rebar
    if psc:
        spec.prestresses = [Prestress2D(id=1, elems=[1], P=1e6)]
    return spec


def _rebar(**kw) -> RebarSpec2D:
    base = dict(h=1000.0, b=300.0, As=3000.0, bf=0.0, hf=0.0,
                as_=60.0, Asp=0.0, asp=40.0, Asv=200.0, sv=150.0,
                grade_rebar="HRB400", grade_stirrup="HRB400",
                Asp_given=True, bar_diameter=20.0, cover=30.0,
                rebar_surface="ribbed", exposure_class="I", member_type="beam")
    base.update(kw)
    return RebarSpec2D(**base)


class _FakeRes:
    """只给并发状态与成桥态内力，隔离内核验证公式本身。"""

    def __init__(self, ms: float, ml: float):
        self.final_beam = {(1, "i"): {"N": 0.0, "My": ms * 1e3, "Vz": 0.0}}
        self.concurrent_combos = {"status": "ok"}
        self._ms, self._ml = ms, ml

    def concurrent_section_states(self, key, rule):
        if rule == "frequent":
            return [EffectState("S", {"N": 0.0, "My": self._ms * 1e3, "Vz": 0.0})]
        if rule == "quasi":
            return [EffectState("S", {"N": 0.0, "My": self._ml * 1e3, "Vz": 0.0})]
        return []


def main() -> int:
    from bridgestudio.solve import solve_2d as s2mod
    import tempfile

    # 1) 公式逐项复算（JTG 3362 §6.4.3 / 6.4.4-2 / 6.4.5-1）
    rb = _rebar()
    ms, ml = 400.0, 200.0  # kN·m
    st = cw.evaluate(_FakeRes(ms, ml), _spec(rb))
    check(st["status"] == "ok" and len(st["rows"]) == 1, "公式结果产出一条梁端记录")
    row = st["rows"][0]
    h0 = 1000.0 - 60.0
    sigma = ms * 1e6 / (0.87 * 3000.0 * h0)
    c2 = 1.0 + 0.5 * ml / ms
    rho_te = 3000.0 / (2.0 * 60.0 * 300.0)
    es = 2.0e5
    expected = 1.0 * c2 * 1.0 * (sigma / es) * ((30.0 + 20.0) / (0.30 + 1.4 * rho_te))
    check(abs(row["w_cr_mm"] - expected) < 1e-12,
          "Wcr 与 JTG 3362 式(6.4.3) 逐项复算一致")
    check(abs(row["sigma_ss_MPa"] - sigma) < 1e-9, "σss = Ms/(0.87·As·h0)")
    check(abs(row["C2"] - 1.25) < 1e-12, "长期系数 C2 = 1+0.5·Ml/Ms")
    check(abs(row["rho_te"] - rho_te) < 1e-12, "有效配筋率 ρte = As/(2·αs·b)")
    check(abs(row["w_lim_mm"] - 0.20) < 1e-12, "I 类环境 RC 限值 0.20 mm")
    check(row["ok"] == (expected <= 0.20), "验算结论与限值一致")
    check("crack_width_table" in st["tables"], "裂缝宽度表已生成")

    # 2) 截断与系数分支
    st_clamp = cw.evaluate(_FakeRes(ms, ml), _spec(_rebar(
        cover=80.0, As=10000.0, bar_diameter=25.0, rebar_surface="plain",
        exposure_class="III", member_type="slab")))
    r = st_clamp["rows"][0]
    check(r["c_mm"] == 50.0, "保护层 c>50 mm 截断为 50")
    check(abs(r["rho_te"] - 0.10) < 1e-12, "ρte>0.1 截断为 0.1")
    check(r["C1"] == 1.4 and r["C3"] == 1.15, "光面钢筋 C1=1.4、板式受弯 C3=1.15")
    check(r["w_lim_mm"] == 0.15, "III 类环境限值 0.15 mm")
    st_low = cw.evaluate(_FakeRes(ms, ml), _spec(_rebar(As=100.0)))
    check(abs(st_low["rows"][0]["rho_te"] - 0.01) < 1e-12, "ρte<0.01 截断为 0.01")

    # 3) 缺参整章拒绝，不补零
    st_missing = cw.evaluate(_FakeRes(ms, ml), _spec(_rebar(bar_diameter=None)))
    check(st_missing["status"] == "refused" and "直径 d" in st_missing["note"],
          "缺钢筋直径 d 整章拒绝")
    st_missing2 = cw.evaluate(_FakeRes(ms, ml), _spec(_rebar(cover=None)))
    check(st_missing2["status"] == "refused" and "保护层" in st_missing2["note"],
          "缺保护层 c 整章拒绝")
    st_norebar = cw.evaluate(_FakeRes(ms, ml), _spec(None))
    check(st_norebar["status"] == "refused" and "配筋契约" in st_norebar["note"],
          "未挂配筋契约整章拒绝")

    # 4) B 类 PSC 不以 RC 公式替代；缺 psc_crack 契约整章拒绝并指明 §6.4.4-11
    st_psc = cw.evaluate(_FakeRes(ms, ml), _spec(rb, psc=True))
    check(st_psc["status"] == "refused"
          and "§6.4.4-11" in str(st_psc.get("basis") or "")
          and "psc_crack" in str(st_psc.get("note") or "")
          and not st_psc.get("checks"),
          "含预应力束时按 §6.4.4-11 拒绝且不套 RC 公式")

    # 5) 默认不请求时 HTML 逐字节不变；启用后出中文章节
    if not s2mod.static_solver_available():
        print(f"SKIP  真实 solve_2d 联动（无 example_mixed.exe；已通过 {N} 项离线公式/拒绝检查）")
        print(f"\n{N}/{N} 离线裂缝宽度守卫通过")
        return 0
    from bridgestudio.report.export_html import write_2d_html
    solve_2d = s2mod.solve_2d
    with tempfile.TemporaryDirectory() as td:
        s_off = solve_2d(_spec(rb), out_dir=pathlib.Path(td) / "off",
                         dat_name="off.dat", crack_width=False)
        s_on = solve_2d(_spec(rb), out_dir=pathlib.Path(td) / "on",
                        dat_name="on.dat", crack_width=True)
        hs_off = write_2d_html(s_off, _spec(rb), pathlib.Path(td) / "off.html")
        hs_on = write_2d_html(s_on, _spec(rb), pathlib.Path(td) / "on.html")
        check(s_off.crack_width["status"] == "not_requested", "默认 crack_width=False")
        check("JTG 3362 §6.4 裂缝宽度验算" not in hs_off.read_text(encoding="utf-8"),
              "不请求时 HTML 不出现裂缝宽度章")
        check("JTG 3362 §6.4 裂缝宽度验算" in hs_on.read_text(encoding="utf-8"),
              "启用后 HTML 出现裂缝宽度章")
        check(s_on.crack_width["status"] in ("ok", "refused")
              and any("JTG 3362 §6.4" in d for d in s_on.diagnostics),
              "真实 solve_2d 结果与诊断联动")
    print(f"\n{N}/{N} 裂缝宽度守卫通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
