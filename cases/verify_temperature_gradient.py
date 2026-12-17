#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""规范日照温度梯度（JTG D60-2015 §4.3.12）2D/3D 全链守卫。

覆盖：预设/反温差/A_std 映射、真实截面宽度剖面、2D BridgeSpec、3D
ModelSpec3D 与阶段入口、工作台 JSON 持久化/应用、默认零污染、非法输入，
以及本机有内核时的 2D/3D 解析锚点真跑。
"""
from __future__ import annotations

import copy
import json
import math
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import temperature_gradient as TG  # noqa: E402
import workbench_config as WC  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def close(a: float, b: float, rel: float = 1e-6) -> bool:
    return abs(a - b) <= max(1.0, abs(b)) * rel


def box_oracle(b: float, h: float, tw: float, tf: float,
               T1: float, T2: float, A0: float, B0: float,
               E: float, alpha: float, n: int = 50000) -> tuple[float, float]:
    """独立细网格参考：箱形 b(z) 与规范折线的热轴力/热弯矩（不调用内核）。"""
    dz = B0 / n
    ni = mi = 0.0
    for i in range(n):
        z = (i + 0.5) * dz
        T = (T1 + (T2 - T1) * z / A0 if z <= A0
             else T2 * (B0 - z) / (B0 - A0))
        w = b if (z <= tf or z >= h - tf) else 2.0 * tw
        ni += w * T * dz
        mi += w * T * (h / 2.0 - z) * dz
    return E * alpha * ni, E * alpha * mi


def group_presets() -> None:
    print("\n[1] JTG D60-2015 §4.3.12 预设 / 反温差 / 几何映射")
    expected = {
        "cement_concrete": (25.0, 6.7),
        "asphalt_50": (20.0, 6.7),
        "asphalt_100": (14.0, 5.5),
    }
    for key, (t1, t2) in expected.items():
        v = TG.jtg_d60_profile_values(2.0, paving=key)
        check(f"{key} T1/T2", close(v["T1"], t1) and close(v["T2"], t2), str(v))
        check(f"{key} T2 深度 A=0.10", close(v["A"], 0.10))
        check(f"{key} 归零深度 B=0.30", close(v["B"], 0.30))
    shallow = TG.jtg_d60_profile_values(0.30, paving="asphalt_100")
    check("H<0.40m 时 B=H-0.10=0.20", close(shallow["B"], 0.20), str(shallow))
    deep = TG.jtg_d60_profile_values(0.40, paving="asphalt_100")
    check("H=0.40m 时 B=0.30", close(deep["B"], 0.30), str(deep))
    steel = TG.jtg_d60_profile_values(0.50, paving="asphalt_100",
                                      structure_type="steel_concrete")
    check("钢-混凝土结构 B=0.30", close(steel["B"], 0.30), str(steel))
    rev = TG.jtg_d60_profile_values(2.0, paving="asphalt_100", reverse=True)
    check("反温差 T1/T2 同乘 -0.5",
          close(rev["T1"], -7.0) and close(rev["T2"], -2.75), str(rev))
    custom = TG.jtg_d60_profile_values(2.0, paving="custom", T1=18, T2=4,
                                       A=0.12, B=0.35)
    check("自定义 T1/T2/A/B", close(custom["T1"], 18)
          and close(custom["T2"], 4) and close(custom["A"], 0.12)
          and close(custom["B"], 0.35), str(custom))
    for bad in (lambda: TG.jtg_d60_profile_values(0.0),
                lambda: TG.jtg_d60_profile_values(2.0, paving="bogus"),
                lambda: TG.jtg_d60_profile_values(0.15),
                lambda: TG.jtg_d60_profile_values(2.0, B=0.05)):
        try:
            bad()
            ok = False
        except ValueError:
            ok = True
        check("非法预设参数中文拒绝", ok)


def group_width_profile() -> None:
    print("\n[2] 截面宽度剖面 *TEMP_SECTION")
    pts = TG.width_profile_for_shape("box", 8.0, 2.0, 0.4, 0.25)
    want = [(0.0, 8.0), (0.25, 8.0), (0.25, 0.8),
            (1.75, 0.8), (1.75, 8.0), (2.0, 8.0)]
    check("箱形 6 控制点（含顶板/腹板突变）", pts == want, str(pts))
    ib = TG.width_profile_for_shape("i_beam", 0.6, 1.2, 0.02, 0.12)
    check("工形 6 控制点（单腹板）", len(ib) == 6 and ib[2][1] == 0.02,
          str(ib))
    circle = TG.width_profile_for_shape("circular", 1.0, 1.0)
    check("圆截面宽度剖面离散可用", len(circle) >= 32
          and circle[0][1] == 0.0 and max(w for _, w in circle) <= 1.0 + 1e-9)
    from grillage_3d import build_box_grillage_3d
    m = build_box_grillage_3d(staged=False)
    check("3D 梁格纵梁带宽度剖面、横梁/横隔不带",
          len(m.reals[0].temp_section) == 6
          and not m.reals[1].temp_section and not m.reals[2].temp_section)
    girder_sel = TG.ids_to_selector(e.id for e in m.elements if e.etype == 1)
    check("3D 默认纵梁选择器只选纵梁",
          TG.default_3d_element_selector(m) == girder_sel, girder_sel)


def group_2d() -> None:
    print("\n[3] 2D BridgeSpec 导出 / 阶段 / 零污染")
    from bridge_spec import (BoundaryDef, Stage2D, TempProfileDef,
                             build_beam_bridge)
    default_tp = TempProfileDef(elements="AUTO", T1=14, T2=5.5)
    check("2D TempProfileDef 默认 A=0.10 且 AUTO 规范为 ALL",
          close(default_tp.A, 0.10) and default_tp.elements == "ALL",
          f"A={default_tp.A}, elements={default_tp.elements}")
    try:
        TempProfileDef(elements="1-3-5", T1=14, T2=5.5)
        ok = False
    except ValueError:
        ok = True
    check("2D 温度梯度非法单元区间拒绝", ok)
    spec = build_beam_bridge(span=40, n_spans=2, n_elem=10, shape="box",
                             h=2.0, b=8.0, tw=0.4, tf=0.25,
                             material="混凝土 C50", udl_kN=0.0, gravity=0.0)
    base = spec.to_dat()
    check("2D 默认无温度段（零污染）",
          "*TEMP_PROFILE" not in base and "*TEMP_SECTION" not in base)
    vals = TG.jtg_d60_profile_values(2.0, paving="asphalt_100")
    where = TG.apply_profile_to_bridge_spec(spec, vals, elements="ALL", target="final")
    dat = spec.to_dat()
    check("2D 写 *TEMP_SECTION", "*TEMP_SECTION" in dat
          and "1 0 8" in dat and "1 0.25 0.8" in dat)
    check("2D 写 *TEMP_PROFILE", where == "*TEMP_PROFILE" and "*TEMP_PROFILE" in dat
          and "T1=14" in dat and "T2=5.5" in dat)
    rev = copy.deepcopy(spec)
    TG.apply_profile_to_bridge_spec(
        rev, TG.jtg_d60_profile_values(2.0, paving="asphalt_100", reverse=True))
    check("2D 反温差写负 T1/T2", "T1=-7" in rev.to_dat()
          and "T2=-2.75" in rev.to_dat())

    st = build_beam_bridge(span=40, n_spans=2, n_elem=10, shape="box",
                           h=2.0, b=8.0, tw=0.4, tf=0.25,
                           material="混凝土 C50", udl_kN=0.0, gravity=0.0,
                           staged=True)
    TG.apply_profile_to_bridge_spec(st, vals, elements="ALL", target="final")
    sdat = st.to_dat()
    check("2D 阶段模型写 *STAGE_TEMP_PROFILE",
          "*STAGE_TEMP_PROFILE" in sdat and "\n*TEMP_PROFILE" not in sdat)
    last_id = st.stages[-1].id
    check("2D 阶段模型只挂最终阶段",
          all(not s.temp_profiles for s in st.stages[:-1])
          and len(st.stages[-1].temp_profiles) == 1
          and f"\n{last_id} ALL T1=14" in sdat)
    TG.apply_profile_to_bridge_spec(st, vals, elements="1-10", target="all")
    st_all_dat = st.to_dat()
    check("2D target=all 挂全阶段",
          all(len(s.temp_profiles) == 1 for s in st.stages)
          and st_all_dat.count("*STAGE_TEMP_PROFILE") == 1
          and all(f"\n{s.id} 1-10 T1=14" in st_all_dat for s in st.stages))
    bad = build_beam_bridge(span=10, n_spans=1, shape="box", h=2, b=8)
    bad.temp_profiles = [TempProfileDef(elements="ALL", T1=10, T2=5,
                                        A=0.3, B=0.1, H=2)]
    check("2D B<A 由 validate_model 拦下",
          any("不能小于 A" in e for e in bad.validate_model()))


def group_3d() -> None:
    print("\n[4] 3D ModelSpec3D / 阶段 / 宽度剖面")
    from model_spec_3d import (Boundary3D, ElemTypeDef3D, Element3D,
                               Material3D, ModelSpec3D, Node3D, RealConst3D,
                               Stage3D, TempProfile3D, TempSectionPoint3D)
    from grillage_3d import build_box_grillage_3d
    m = build_box_grillage_3d(staged=False)
    base = m.to_dat()
    check("3D 默认无温度段（零污染）",
          all(x not in base for x in ("*TEMP_PROFILE", "*STAGE_TEMP_PROFILE",
                                      "*TEMP_SECTION")))
    vals = TG.jtg_d60_profile_values(2.5, paving="asphalt_100")
    where = TG.apply_profile_to_model3d(m, vals, elements="AUTO", target="final")
    d = m.to_dat()
    check("3D 梁格写 *TEMP_SECTION 和 *STAGE_TEMP_PROFILE",
          where.startswith("*STAGE_TEMP_PROFILE") and "*TEMP_SECTION" in d
          and "*STAGE_TEMP_PROFILE" in d and "\n*TEMP_PROFILE" not in d)
    check("3D 梁格 ALPHA/H 只补到纵梁实常数 1",
          m.reals[0].ALPHA == 1.0e-5 and m.reals[0].H == 2.5
          and m.reals[1].ALPHA == 0.0 and m.reals[2].ALPHA == 0.0)
    check("3D 梁格默认只选纵梁单元",
          m.stages[-1].temp_profiles[0].elements
          == TG.default_3d_element_selector(m))
    from report_3d import _temperature_profile_table_3d
    t3 = _temperature_profile_table_3d(m)
    check("3D 计算书温度梯度表登记 T1/T2/A/B/H",
          bool(t3) and len(t3["rows"]) == 1 and t3["rows"][0][2] == "14",
          str(t3))
    mst = build_box_grillage_3d(staged=True)
    TG.apply_profile_to_model3d(mst, vals, elements="AUTO", target="final")
    check("3D staged 只挂最终阶段",
          all(not s.temp_profiles for s in mst.stages[:-1])
          and len(mst.stages[-1].temp_profiles) == 1
          and "*STAGE_TEMP_PROFILE" in mst.to_dat())
    TG.apply_profile_to_model3d(mst, vals, elements="AUTO", target="all")
    check("3D target=all 全阶段", all(len(s.temp_profiles) == 1 for s in mst.stages)
          and mst.to_dat().count("*STAGE_TEMP_PROFILE") == len(mst.stages))

    # 无阶段 3D 模型：顶层 *TEMP_PROFILE。
    plain = ModelSpec3D(
        title="plain_temp",
        nodes=[Node3D(id=1, x=0, y=0, z=0), Node3D(id=2, x=10, y=0, z=0)],
        materials=[Material3D(id=1, E=3.45e10)],
        reals=[RealConst3D(id=1, A=5.2, IY=3.308333333, IZ=3.308333333,
                           J=20.0, G=3.45e10 / 2.6, ALPHA=1e-5, H=2.0,
                           temp_section=[
                               TempSectionPoint3D(z=z, width=w)
                               for z, w in TG.width_profile_for_shape(
                                   "box", 8.0, 2.0, 0.4, 0.25)])],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6)),
                    Boundary3D(node=2, dofs=(1, 6))],
    )
    TG.apply_profile_to_model3d(plain, vals, elements="1", target="final")
    pd = plain.to_dat()
    check("3D 无阶段写顶层 *TEMP_PROFILE", "\n*TEMP_PROFILE" in pd
          and "*STAGE_TEMP_PROFILE" not in pd)

    # 非法组合/选择器必须拒绝。
    try:
        ModelSpec3D(
            title="bad_top", nodes=plain.nodes, materials=plain.materials,
            reals=plain.reals, etypes=plain.etypes, elements=plain.elements,
            boundaries=plain.boundaries,
            stages=[Stage3D(id=1, activate=[1])],
            temp_profiles=[TempProfile3D(elements="1", T1=14, T2=5.5,
                                         A=0.1, B=0.3, H=2)],
        )
        ok = False
    except ValueError as e:
        ok = "顶层 *TEMP_PROFILE" in str(e)
    check("3D 阶段模型顶层 TEMP_PROFILE 拒绝", ok)
    try:
        ModelSpec3D(
            title="bad_sel", nodes=plain.nodes, materials=plain.materials,
            reals=plain.reals, etypes=plain.etypes, elements=plain.elements,
            boundaries=plain.boundaries,
            stages=[Stage3D(id=1, activate=[1], temp_profiles=[
                TempProfile3D(elements="999", T1=14, T2=5.5,
                              A=0.1, B=0.3, H=2)])],
        )
        ok = False
    except ValueError as e:
        ok = "不存在" in str(e)
    check("3D 温度选择器缺单元拒绝", ok)


def group_workbench() -> None:
    print("\n[5] 工作台 JSON 配置 / 2D+3D 应用 / 默认零污染")
    from bridge_spec import build_beam_bridge
    from grillage_3d import build_box_grillage_3d

    class Holder:
        def __init__(self, model):
            self.model = model

    cfg = WC.default_config()
    check("默认 profile 关闭", cfg["temperature"]["profile"]["enabled"] is False)
    check("JSON 往返保留 profile",
          WC.normalize_config(WC.dump_config(cfg)) == cfg)
    b = build_beam_bridge(span=40, n_spans=2, shape="box", h=2, b=8)
    base = b.to_dat()
    rep = WC.apply_config(Holder(b), cfg)
    check("默认配置不改 2D .dat", b.to_dat() == base and not rep["applied"])
    g = build_box_grillage_3d(staged=False)
    base3 = g.to_dat()
    rep3 = WC.apply_config(Holder(g), cfg)
    check("默认配置不改 3D .dat", g.to_dat() == base3 and not rep3["applied"])

    cfg["temperature"]["profile"].update(
        enabled=True, paving="asphalt_100", H=0.0,
        elements="AUTO", target_stage="final")
    cfg = WC.normalize_config(json.loads(WC.dump_config(cfg)))
    b2 = build_beam_bridge(span=40, n_spans=2, shape="box", h=2, b=8)
    rp = WC.apply_config(Holder(b2), cfg)
    d2 = b2.to_dat()
    check("工作台应用 2D 规范温度梯度", not rp["errors"]
          and any("规范日照温度梯度" in s for s in rp["applied"])
          and "*TEMP_PROFILE" in d2 and "AUTO T1" not in d2
          and "ALL T1=14" in d2)
    g2 = build_box_grillage_3d(staged=False)
    rp3 = WC.apply_config(Holder(g2), cfg)
    check("工作台应用 3D 规范温度梯度", not rp3["errors"]
          and any("规范日照温度梯度" in s for s in rp3["applied"])
          and "*STAGE_TEMP_PROFILE" in g2.to_dat())
    bad = copy.deepcopy(cfg)
    bad["temperature"]["profile"]["H"] = 0.1  # < 0.2，规范 B=0 不可用
    b3 = build_beam_bridge(span=40, n_spans=2, shape="box", h=2, b=8)
    try:
        WC.apply_config(Holder(b3), bad)
        ok = False
    except Exception as e:
        ok = "温度梯度" in str(e)
    check("工作台非法 H 显式拒绝", ok)


def group_live_kernel() -> None:
    print("\n[6] 真跑内核解析锚点（无内核则 SKIP）")
    from bridge_spec import BoundaryDef, build_beam_bridge
    from solve_2d import solve_2d, static_solver_available
    if not static_solver_available():
        print("  SKIP 2D example_mixed.exe 不可用")
    else:
        spec = build_beam_bridge(span=10, n_spans=1, n_elem=4, shape="box",
                                 h=2.0, b=8.0, tw=0.4, tf=0.25,
                                 material="混凝土 C50", udl_kN=0, gravity=0)
        spec.boundaries = [BoundaryDef(node=1, dofs="1-3", value=0),
                           BoundaryDef(node=len(spec.nodes), dofs="1-3", value=0)]
        class Holder:
            def __init__(self, model):
                self.model = model
        cfg = WC.default_config()
        cfg["temperature"]["profile"].update(
            enabled=True, paving="asphalt_100", H=0.0,
            elements="AUTO", target_stage="final")
        WC.apply_config(Holder(spec), cfg)
        with tempfile.TemporaryDirectory() as td:
            res = solve_2d(spec, out_dir=td, dat_name="tg2d.dat")
            f = res.final_beam[(1, "i")]
            nth, mth = box_oracle(8, 2, 0.4, 0.25, 14, 5.5, 0.1, 0.3,
                                  3.45e10, 1e-5)
            check("2D 真跑箱形热轴力解析锚点", close(-f["N"], nth, 2e-5),
                  f"{f['N']} vs {-nth}")
            check("2D 真跑箱形热弯矩解析锚点", close(-f["My"], mth, 2e-5),
                  f"{f['My']} vs {-mth}")

    from fem_eigen_3d import fem_eigen_3d_available
    if not fem_eigen_3d_available():
        print("  SKIP 3D example_3d_grillage.exe 不可用")
        return
    from fem_eigen_3d import solve_3d
    from model_spec_3d import (Boundary3D, ElemTypeDef3D, Element3D,
                               Material3D, ModelSpec3D, Node3D, RealConst3D,
                               Stage3D, TempProfile3D, TempSectionPoint3D)
    H, B, tw, tf = 2.0, 8.0, 0.4, 0.25
    A = B * H - (B - 2 * tw) * (H - 2 * tf)
    I = B * H ** 3 / 12 - (B - 2 * tw) * (H - 2 * tf) ** 3 / 12
    E = 3.45e10
    pts = [TempSectionPoint3D(z=z, width=w)
           for z, w in TG.width_profile_for_shape("box", B, H, tw, tf)]
    m3 = ModelSpec3D(
        title="tg3d",
        nodes=[Node3D(id=1, x=0, y=0, z=0), Node3D(id=2, x=10, y=0, z=0)],
        materials=[Material3D(id=1, E=E)],
        reals=[RealConst3D(id=1, A=A, IY=I, IZ=I, J=20, G=E / 2.6,
                           ALPHA=1e-5, H=H, temp_section=pts)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6)),
                    Boundary3D(node=2, dofs=(1, 6))],
        stages=[Stage3D(id=1, activate=[1], temp_profiles=[
            TempProfile3D(elements="1", T1=14, T2=5.5, A=0.1, B=0.3, H=H)])],
    )
    with tempfile.TemporaryDirectory() as td:
        raw = solve_3d(m3, out_dir=td, dat_name="tg3d.dat")
        f = raw["final_beam"][(1, "i")]
        nth, mth = box_oracle(8, 2, 0.4, 0.25, 14, 5.5, 0.1, 0.3, E, 1e-5)
        check("3D 真跑箱形热轴力解析锚点", close(-f["N"], nth, 2e-5),
              f"{f['N']} vs {-nth}")
        check("3D 真跑箱形热弯矩解析锚点", close(-f["My"], mth, 2e-5),
              f"{f['My']} vs {-mth}")


def main() -> int:
    group_presets()
    group_width_profile()
    group_2d()
    group_3d()
    group_workbench()
    group_live_kernel()
    bad = [n for n, ok, _ in CHECKS if not ok]
    for n, ok, d in CHECKS:
        print(("PASS " if ok else "FAIL ") + n + (f"  — {d}" if (not ok and d) else ""))
    print(f"\n汇总: {len(CHECKS) - len(bad)}/{len(CHECKS)} 通过"
          + (f"；失败: {bad}" if bad else ""))
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
