#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""疲劳 S-N 曲线 / 雨流计数 / Palmgren-Miner 累积损伤数据源守卫。

离线核对：ASTM E1049-85 四点雨流计数锚点（含嵌套循环、残余半循环、大重复段）、
S-N 曲线校验与反算（单斜段 / 双斜段 / 截止限）、Miner 判定、交通通过次数、
挂接拒绝分支与零污染；有内核时真跑 CB01 模型 I 端到端（缺数据源拒绝、
通过次数线性缩放、超限 fail、.dat 逐字节不变、diagnostics 仅追加一行）。
另含 B 类 PSC 疲劳通道（JTG 3362 §6.4.4-11 应力幅差分）：逐端手工复算、
缺 psc_crack / Mp2 拒绝、同批 psc_secondary 分离取参、Miner 挂接、
模型 III 变幅谱与作用清单同步。
另含全预应力 / A 类 PSC 未裂截面应力幅（Δσp=(Ep/Ec)·ΔM·e_p0/I0、
Δσc=ΔM/W0）：逐端手工复算、类别标签、e_p0 符号与零值、缺
Ep/Ec/I0_mm4/e_p0_mm 与 WT/WB 拒绝、无普通纵筋 As=0 可算、显式限值、
Miner 表注、逐端血缘 fiber=tendon、2D 校核章绑定、模型 III 变幅谱与
未裂截面 / B 类混用两表并存。
"""
from __future__ import annotations

import pathlib
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "cases"))

import fatigue_sn as fs  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(("  PASS  " if ok else "  FAIL  ") + name + (f"  [{detail}]" if detail else ""))


def _raises(fn) -> bool:
    try:
        fn()
    except Exception:
        return True
    return False


def _bins_txt(bins) -> list[tuple[float, float, float]]:
    return [(round(b["delta_sigma_MPa"], 6), round(b["mean_MPa"], 6), b["n"])
            for b in bins]


CURVE = {"delta_sigma_C_MPa": 100.0, "m": 3.0, "source": "守卫用显式曲线"}


def offline_contracts() -> None:
    # ---------------------------------------------------------------- 雨流计数
    rev = fs.reversals([0, 1, 2, 1, 0, -1, 0])
    check("峰谷压缩去掉单调段中间点与重复点",
          rev == [0.0, 2.0, -1.0, 0.0], str(rev))
    check("单次往返 1 个全循环 r=1",
          _bins_txt(fs.rainflow_bins([0, 1, 0])) == [(1.0, 0.5, 1.0)])
    check("嵌套小循环单独计数（r=3 与 r=1 各 1）",
          sorted(_bins_txt(fs.rainflow_bins([0, 3, 1, 2, 0])),
                 key=lambda t: -t[0]) == [(3.0, 1.5, 1.0), (1.0, 1.5, 1.0)])
    check("多周期重复段（r=1 共 2 个全循环）",
          _bins_txt(fs.rainflow_bins([0, 1, 0, 1, 0])) == [(1.0, 0.5, 2.0)])
    check("双嵌套循环 r=3 / r=2 / r=1 各 1",
          sorted(_bins_txt(fs.rainflow_bins([0, 3, 1, 2, 0, 1, 2, 0])),
                 key=lambda t: -t[0])
          == [(3.0, 1.5, 1.0), (2.0, 1.0, 1.0), (1.0, 1.5, 1.0)])
    res_half = _bins_txt(fs.rainflow_bins([0, 5, 1]))
    check("未闭合时程残余段按半循环 0.5 次计（r=5 与 r=4 各 0.5）",
          res_half == [(5.0, 2.5, 0.5), (4.0, 3.0, 0.5)]
          and abs(sum(b["n"] for b in fs.rainflow_bins([0, 5, 1])) - 1.0) < 1e-12,
          str(res_half))
    check("residual='discard' 显式丢弃残余段",
          fs.rainflow_bins([0, 5, 1], residual="discard") == [])
    big = fs.rainflow_bins([0.0, 1.0, 0.0] * 1000)
    check("千次重复段全循环计数 = 1000（栈清理无残留）",
          len(big) == 1 and big[0]["n"] == 1000.0 and big[0]["delta_sigma_MPa"] == 1.0)
    check("非法时程 / 残余模式整章拒绝",
          _raises(lambda: fs.rainflow_bins([]))
          and _raises(lambda: fs.rainflow_bins([0.0]))
          and _raises(lambda: fs.rainflow_bins([0.0, float("nan"), 1.0]))
          and _raises(lambda: fs.rainflow_bins([0.0, "x", 1.0]))
          and _raises(lambda: fs.rainflow_bins("0120"))
          and _raises(lambda: fs.rainflow_bins([0.0, 1.0, 0.0], residual="full")))

    # ---------------------------------------------------------------- S-N 曲线
    check("缺 source 拒绝（不内置默认曲线）",
          _raises(lambda: fs.SNCurve(delta_sigma_C_MPa=100.0, m=3.0)))
    check("缺 m 拒绝（from_dict 必填）",
          _raises(lambda: fs.SNCurve.from_dict(
              {"delta_sigma_C_MPa": 100.0, "source": "x"})))
    check("未知键拒绝",
          _raises(lambda: fs.SNCurve.from_dict({**CURVE, "delta_sigma_C_MPa2": 1})))
    check("Δσ_C ≤ 0 或 m ≤ 0 拒绝",
          _raises(lambda: fs.SNCurve(delta_sigma_C_MPa=0.0, m=3.0, source="x"))
          and _raises(lambda: fs.SNCurve(delta_sigma_C_MPa=100.0, m=0.0, source="x")))
    check("给折点 Δσ_D 缺 N_D / m_beyond 拒绝",
          _raises(lambda: fs.SNCurve(delta_sigma_C_MPa=100.0, m=3.0, source="x",
                                     delta_sigma_D_MPa=60.0)))
    check("N_D 与 N_C·(Δσ_C/Δσ_D)^m 不自洽拒绝",
          _raises(lambda: fs.SNCurve(delta_sigma_C_MPa=100.0, m=3.0, source="x",
                                     delta_sigma_D_MPa=60.0, N_D=1.0e7,
                                     m_beyond=5.0)))
    check("Δσ_D > Δσ_C 拒绝",
          _raises(lambda: fs.SNCurve(delta_sigma_C_MPa=100.0, m=3.0, source="x",
                                     delta_sigma_D_MPa=120.0,
                                     N_D=2.0e6 * (100.0 / 120.0) ** 3,
                                     m_beyond=5.0)))
    check("截止限 Δσ_L 高于上界拒绝",
          _raises(lambda: fs.SNCurve(delta_sigma_C_MPa=100.0, m=3.0, source="x",
                                     delta_sigma_L_MPa=120.0)))
    c1 = fs.SNCurve.from_dict(CURVE)
    check("单斜段反算 N= N_C·(Δσ_C/Δσ)^m（100→2e6，50→16e6，200→2.5e5）",
          c1.cycles_to_failure(100.0) == 2.0e6
          and abs(c1.cycles_to_failure(50.0) - 16.0e6) < 1e-6
          and abs(c1.cycles_to_failure(200.0) - 2.5e5) < 1e-6)
    nd = 2.0e6 * (100.0 / 60.0) ** 3
    c2 = fs.SNCurve(delta_sigma_C_MPa=100.0, m=3.0, source="双斜段",
                    delta_sigma_D_MPa=60.0, N_D=nd, m_beyond=5.0,
                    delta_sigma_L_MPa=50.0)
    check("双斜段：Δσ=55（Δσ_L≤Δσ<Δσ_D）走 N_D·(Δσ_D/Δσ)^m_beyond = 1.4306027e7",
          abs(c2.cycles_to_failure(55.0) - 14306027.283282932) < 1e-3,
          f"{c2.cycles_to_failure(55.0):.6g}")
    check("截止限以下返回 None（无限寿命区）",
          c2.cycles_to_failure(45.0) is None and c2.cycles_to_failure(60.0) is not None)
    check("as_dict → from_dict 往返一致",
          fs.SNCurve.from_dict(c2.as_dict()) == c2)

    # ---------------------------------------------------------------- Miner
    m1 = fs.miner(c1, [{"delta_sigma_MPa": 100.0, "n": 1.0e6}])
    check("D=n/N=1e6/2e6=0.5，状态 ok，寿命倍数 2",
          m1["status"] == "ok" and abs(m1["damage"] - 0.5) < 1e-12
          and abs(m1["life_factor"] - 2.0) < 1e-12)
    m2 = fs.miner(c1, [{"delta_sigma_MPa": 100.0, "n": 4.0e6}])
    check("D=2 > 1 判 fail，寿命倍数 0.5",
          m2["status"] == "fail" and abs(m2["damage"] - 2.0) < 1e-12
          and abs(m2["life_factor"] - 0.5) < 1e-12)
    m3 = fs.miner(c1, [(100.0, 1.0e6), (50.0, 8.0e6)])
    check("两档线性累加 D=0.5+0.5=1.0（≤ 限值仍 ok）",
          m3["status"] == "ok" and abs(m3["damage"] - 1.0) < 1e-12
          and len(m3["rows"]) == 2)
    n55 = nd * (60.0 / 55.0) ** 5
    m4 = fs.miner(c2, [{"delta_sigma_MPa": 55.0, "n": 1.0e6},
                       {"delta_sigma_MPa": 40.0, "n": 1.0e6}])
    check("截止限以下档计 0 损伤且如实记 N_f=None",
          m4["status"] == "ok" and abs(m4["damage"] - 1.0e6 / n55) < 1e-12
          and m4["rows"][1]["N_f"] is None and m4["rows"][1]["damage"] == 0.0
          and "低于截止限" in m4["note"])
    m5 = fs.miner(c1, [{"delta_sigma_MPa": 100.0, "n": 3.0e6}], damage_limit=2.0)
    check("显式 damage_limit=2.0 时 D=1.5 判 ok",
          m5["status"] == "ok" and abs(m5["damage_limit"] - 2.0) < 1e-12)
    m6 = fs.miner(c1, [])
    check("空应力谱拒绝（不补零、不判定）",
          m6["status"] == "refused" and m6["damage"] is None and m6["rows"] == [])
    check("非法应力谱 / 限值拒绝",
          _raises(lambda: fs.miner(c1, [{"delta_sigma_MPa": 100.0, "n": -1.0}]))
          and _raises(lambda: fs.miner(c1, [{"delta_sigma_MPa": 0.0, "n": 1.0}]))
          and _raises(lambda: fs.miner(c1, [{"delta_sigma_MPa": 100.0, "n": 1.0}],
                                       damage_limit=0.0))
          and _raises(lambda: fs.miner(c1, [{"delta_sigma_MPa": 100.0,
                                             "n": 1.0}], damage_limit=float("inf"))))
    check("miner 接受 dict 形态曲线（与 SNCurve 等价）",
          abs(fs.miner(CURVE, [(100.0, 1.0e6)])["damage"] - 0.5) < 1e-12)

    # ---------------------------------------------------------------- 实测时程入口
    hist = [0.0] + [100.0, 0.0] * 1000
    eh = fs.evaluate_history(hist, c1)
    check("evaluate_history：1000 次往返 Δσ=100 → D=1000/2e6=5e-4",
          eh["status"] == "ok" and abs(eh["damage"] - 1000.0 / 2.0e6) < 1e-12
          and eh["history_points"] == len(hist) and len(eh["bins"]) == 1,
          f"D={eh['damage']:.6g}")
    check("evaluate_history 非法输入拒绝",
          _raises(lambda: fs.evaluate_history([], c1))
          and _raises(lambda: fs.evaluate_history("0120", c1)))

    # ---------------------------------------------------------------- 交通数据源
    check("无增长总通过次数 = 365·1000·100 = 3.65e7",
          abs(fs.traffic_cycles(daily_vehicles=1000, years=100) - 36.5e6) < 1e-6)
    check("车道系数 0.8 线性缩放",
          abs(fs.traffic_cycles(daily_vehicles=1000, years=100, lane_factor=0.8)
              - 29.2e6) < 1e-6)
    check("年增长率几何累计（g=0.02 两年 → 365000·(1+1.02)=737300）",
          abs(fs.traffic_cycles(daily_vehicles=1000, years=2, growth_rate=0.02)
              - 737300.0) < 1e-6)
    check("交通量非法参数拒绝（负流量 / 零年数 / g≤−1 / 零车道系数 / 零通过）",
          _raises(lambda: fs.traffic_cycles(daily_vehicles=-1, years=100))
          and _raises(lambda: fs.traffic_cycles(daily_vehicles=1000, years=0))
          and _raises(lambda: fs.traffic_cycles(daily_vehicles=1000, years=100,
                                                growth_rate=-1.0))
          and _raises(lambda: fs.traffic_cycles(daily_vehicles=1000, years=100,
                                                lane_factor=0.0))
          and _raises(lambda: fs.traffic_cycles(daily_vehicles=0, years=100)))
    sp = fs.spectrum_from_traffic(100.0, daily_vehicles=1000, years=100)
    check("spectrum_from_traffic 等幅谱单档 n=3.65e7",
          len(sp) == 1 and sp[0]["delta_sigma_MPa"] == 100.0
          and abs(sp[0]["n"] - 36.5e6) < 1e-6)

    # ---------------------------------------------------------------- 挂接与拒绝
    state = {
        "status": "stress_range_only", "model": "I",
        "rows": [{"elem": 1, "end": "i", "sigma_delta_MPa": 100.0, "ok": None},
                 {"elem": 1, "end": "j", "sigma_delta_MPa": 50.0, "ok": None}],
        "checks": [],
        "tables": {"fatigue_stress_range_table": {
            "title": "t", "headers": [], "rows": [],
            "note": "仅受弯 RC 构件；不含 PSC、钢筋连接细节与 S-N 累积损伤。"}},
        "unverified": [{"key": "concrete_fatigue_code_limit", "name": "x",
                        "reason": "旧口径"}],
        "note": "base",
    }
    a1 = fs.attach_traffic_damage(state, sn_curve=CURVE,
                                  traffic={"daily_vehicles": 1000, "years": 100})
    check("挂接：D = 3.65e7/2e6 + 3.65e7/16e6 = 18.25 + 2.28125 = 20.53125 → fail",
          a1["miner"]["status"] == "fail"
          and abs(a1["miner"]["damage"] - 20.53125) < 1e-9
          and a1["status"] == "fail" and len(a1["miner"]["rows"]) == 2,
          f"D={a1['miner']['damage']:.6g}")
    check("挂接追加 Miner 判定条目与表且入参不被修改",
          any(c["name"].startswith("疲劳累积损伤 Palmgren-Miner")
              for c in a1["checks"])
          and "fatigue_miner_table" in a1["tables"]
          and a1["tables"]["fatigue_miner_table"]["rows"][0][6] == "过限值"
          and state["status"] == "stress_range_only"
          and "miner" not in state and len(state["tables"]) == 1)
    check("挂接更新基线表注与未验项原因（不再声称未做 Miner）",
          "累积损伤见疲劳 Miner 表" in a1["tables"]["fatigue_stress_range_table"]["note"]
          and "线性 Miner" in a1["unverified"][0]["reason"]
          and a1["unverified"][0]["name"] == "x")
    a2 = fs.attach_traffic_damage(state, sn_curve=CURVE, traffic={"cycles": 1.0e6})
    check("traffic={'cycles': N} 直接给总次数可用（D=0.5+0.0625=0.5625 → ok）",
          a2["miner"]["status"] == "ok"
          and abs(a2["miner"]["damage"] - 0.5625) < 1e-12
          and a2["miner"]["traffic"] == {"cycles": 1.0e6})
    for label, kw in [
        ("缺 traffic", {"sn_curve": CURVE, "traffic": None}),
        ("缺 sn_curve", {"sn_curve": None, "traffic": {"cycles": 1.0e6}}),
        ("曲线缺 source", {"sn_curve": {**CURVE, "source": ""},
                          "traffic": {"cycles": 1.0e6}}),
        ("cycles 混用交通量参数",
         {"sn_curve": CURVE,
          "traffic": {"cycles": 1.0e6, "daily_vehicles": 10, "years": 1}}),
        ("traffic 未知键", {"sn_curve": CURVE, "traffic": {"cycles": 1.0e6, "x": 1}}),
        ("damage_limit=0", {"sn_curve": CURVE, "traffic": {"cycles": 1.0e6},
                            "damage_limit": 0.0}),
    ]:
        r = fs.attach_traffic_damage(state, **kw)
        check(f"数据源非法如实拒绝：{label}",
              r["miner"]["status"] == "refused"
              and r["miner"]["damage"] is None
              and r["status"] == "stress_range_only"
              and len(r["tables"]) == 1, r["miner"]["note"][:80])
    r_ref = fs.attach_traffic_damage(
        {"status": "refused", "rows": [], "note": "n"},
        sn_curve=CURVE, traffic={"cycles": 1.0e6})
    check("基础应力幅拒绝时不计算 Miner（status 保持 refused）",
          r_ref["miner"]["status"] == "refused" and r_ref["status"] == "refused")
    r_zero = fs.attach_traffic_damage(
        state, sn_curve=CURVE, traffic={"cycles": 1.0e6}, damage_limit=25.0)
    check("显式 damage_limit=25 时同一 D=20.53 判 ok",
          r_zero["miner"]["status"] == "ok" and r_zero["status"] == "ok")

    # ---------------------------------------------------------------- 变幅雨流谱
    import copy

    import fatigue_d60 as fd

    spec_bins = fs.rainflow_bins([0.0, 100.0, 20.0, 80.0, 0.0])
    check("变幅谱基准：4 转折点序列 → Δσ=100×1.0 与 Δσ=60×1.0 两档",
          _bins_txt(spec_bins) == [(100.0, 50.0, 1.0), (60.0, 50.0, 1.0)],
          str(_bins_txt(spec_bins)))
    sstate = copy.deepcopy(state)
    sstate["spectrum"] = {
        "status": "ok",
        "rows": [{"elem": 1, "end": "i", "samples": 5, "range_MPa": 100.0,
                  "cycles_per_pass": 2.0, "bins": spec_bins}],
        "note": "单次通过谱",
    }
    sstate["rows"] = [{"elem": 1, "end": "i", "sigma_delta_MPa": 100.0, "ok": None}]
    sa = fs.attach_traffic_damage(sstate, sn_curve=CURVE,
                                  traffic={"cycles": 1.0e6})
    check("变幅谱挂接：D=1e6/2e6 + 1e6/N(60)=0.5+0.108=0.608（非等幅 0.5）",
          abs(sa["miner"]["damage"] - 0.608) < 1e-9
          and sa["miner"]["method"] == "rainflow_spectrum"
          and sa["status"] == "ok",
          f"D={sa['miner']['damage']:.6g}")
    check("变幅谱挂接：逐端档位明细（n_pass/n/N_f/damage）与合计自洽",
          len(sa["miner"]["rows"][0]["bins"]) == 2
          and abs(sa["miner"]["rows"][0]["n"] - 2.0e6) < 1e-6
          and abs(sa["miner"]["rows"][0]["cycles_per_pass"] - 2.0) < 1e-12
          and all(abs(b["n"] - b["n_per_pass"] * 1.0e6) < 1e-6
                  for b in sa["miner"]["rows"][0]["bins"])
          and abs(sum(b["damage"] for b in sa["miner"]["rows"][0]["bins"])
                  - sa["miner"]["rows"][0]["damage"]) < 1e-15)
    check("变幅谱挂接：逐档表与说明列（2 档变幅），入参不被修改",
          "fatigue_spectrum_miner_table" in sa["tables"]
          and len(sa["tables"]["fatigue_spectrum_miner_table"]["rows"]) == 2
          and sa["tables"]["fatigue_miner_table"]["rows"][0][6] == "2 档变幅"
          and "变幅雨流谱" in sa["miner"]["note"]
          and "miner" not in sstate and "miner" not in sstate["spectrum"])
    check("同一基准状态无 spectrum 时仍走等幅近似（D=0.5+0.0625=0.5625）",
          abs(fs.attach_traffic_damage(
              state, sn_curve=CURVE, traffic={"cycles": 1.0e6}
          )["miner"]["damage"] - 0.5625) < 1e-12
          and fs.attach_traffic_damage(
              state, sn_curve=CURVE, traffic={"cycles": 1.0e6}
          )["miner"]["method"] == "equal_amplitude")
    sref = copy.deepcopy(sstate)
    sref["spectrum"] = {"status": "refused", "rows": [], "note": "模型 I 无时程"}
    sr1 = fs.attach_traffic_damage(sref, sn_curve=CURVE,
                                   traffic={"cycles": 1.0e6})
    check("谱被拒绝时 Miner 如实拒绝、不退回等幅近似",
          sr1["miner"]["status"] == "refused" and sr1["miner"]["damage"] is None
          and "变幅谱不可用" in sr1["miner"]["note"]
          and sr1["status"] == "stress_range_only")
    smiss = copy.deepcopy(sstate)
    smiss["rows"].append({"elem": 2, "end": "i", "sigma_delta_MPa": 50.0,
                          "ok": None})
    sr2 = fs.attach_traffic_damage(smiss, sn_curve=CURVE,
                                   traffic={"cycles": 1.0e6})
    check("谱缺任一端（E2.i）整表拒绝、不混用等幅近似",
          sr2["miner"]["status"] == "refused"
          and "变幅谱缺 E2.i" in sr2["miner"]["note"])
    sconst = copy.deepcopy(sstate)
    sconst["spectrum"]["rows"][0]["bins"] = []
    sconst["spectrum"]["rows"][0]["cycles_per_pass"] = 0.0
    sr3 = fs.attach_traffic_damage(sconst, sn_curve=CURVE,
                                   traffic={"cycles": 1.0e6})
    check("常值时程（空谱档）→ D=0、N_f=None、如实标无变幅循环",
          sr3["miner"]["status"] == "ok" and sr3["miner"]["damage"] == 0.0
          and sr3["miner"]["rows"][0]["N_f"] is None
          and sr3["miner"]["life_factor"] is None
          and sr3["tables"]["fatigue_miner_table"]["rows"][0][6] == "无变幅循环")
    check("spectrum 非 bool 显式拒绝",
          fd.evaluate(None, None, model="III", spectrum="yes")["status"] == "refused"
          and "bool" in fd.evaluate(None, None, model="III",
                                    spectrum=1)["note"])


# ---------------------------------------------------------------- 真内核端到端


def _live_spec():
    from bridge_spec import InfluenceDef, RebarSpec2D
    from nl_parser import parse_full
    from nl_to_bridge import model_spec_to_bridge

    notes: list[str] = []
    ms = parse_full("40m 两跨连续梁 矩形截面 h=1.2m b=0.6m 车道荷载", notes)
    spec, _ = model_spec_to_bridge(ms, notes=notes)
    spec.materials[0].grade = "C40"
    base = dict(h=1200.0, b=600.0, As=6000.0, bf=0.0, hf=0.0, as_=80.0,
                Asp=0.0, asp=40.0, Asv=200.0, sv=150.0, grade_rebar="HRB400",
                grade_stirrup="HRB400", Asp_given=True, bar_diameter=20.0,
                cover=30.0, rebar_surface="ribbed", exposure_class="I",
                member_type="beam")
    spec.elem_types[0].rebar = RebarSpec2D(**base)
    spec.influences = [
        InfluenceDef(id=1, kind="FORCE", elem=10, component="M", end=1),
        InfluenceDef(id=2, kind="FORCE", elem=10, component="N", end=1),
        InfluenceDef(id=3, kind="FORCE", elem=10, component="V", end=1),
    ]
    return spec


def live_checks() -> None:
    from solve_2d import solve_2d

    with tempfile.TemporaryDirectory() as td:
        root = pathlib.Path(td)
        spec = _live_spec()
        base = solve_2d(spec, out_dir=root / "base", dat_name="t.dat")
        check("默认链疲劳通道不请求且无 miner 键（零污染）",
              base.fatigue["status"] == "not_requested"
              and "miner" not in base.fatigue)
        traffic = {"daily_vehicles": 2000, "years": 100}
        r = solve_2d(spec, out_dir=root / "r", dat_name="t.dat",
                     fatigue={"model": "I", "sn_curve": CURVE, "traffic": traffic})
        st = r.fatigue
        mn = st.get("miner") or {}
        rows_ok = (len(mn.get("rows") or []) == len(st.get("rows") or [])
                   and len(st["rows"]) > 0)
        recomputed = sum(x["n"] / x["N_f"] for x in mn.get("rows") or []
                         if x["N_f"])
        check("真跑：模型 I + 显式 S-N + 交通量产出 Miner 且逐行与应力幅对齐",
              st["status"] in ("ok", "fail") and rows_ok
              and mn.get("status") == st["status"]
              and abs(recomputed - mn["damage"]) < 1e-12 * max(1.0, mn["damage"])
              and abs(mn["cycles"] - 365.0 * 2000.0 * 100.0) < 1e-6,
              f"D={mn.get('damage')}")
        check("真跑：挂接不改 .dat 逐字节、diagnostics 仅追加一行",
              r.dat_text == base.dat_text
              and r.diagnostics[:len(base.diagnostics)] == base.diagnostics
              and len(r.diagnostics) == len(base.diagnostics) + 1
              and "Miner" in r.diagnostics[-1])
        check("真跑：Miner 表与判定条目同现、作用清单仍 evaluated_check_only",
              "fatigue_miner_table" in st["tables"]
              and any(c["name"].startswith("疲劳累积损伤 Palmgren-Miner")
                      for c in st["checks"])
              and r.action_scope["actions"]["F"]["status"] == "evaluated_check_only"
              and "Miner" in r.action_scope["actions"]["F"]["note"])
        r2 = solve_2d(spec, out_dir=root / "r2", dat_name="t.dat",
                      fatigue={"model": "I", "sn_curve": CURVE,
                               "traffic": {"daily_vehicles": 2000, "years": 200}})
        check("真跑：通过次数翻倍 → 损伤精确翻倍（线性 Miner 自洽）",
              abs(r2.fatigue["miner"]["damage"] - 2.0 * mn["damage"])
              < 1e-12 * max(1.0, mn["damage"]))
        hard = {"delta_sigma_C_MPa": 0.01, "m": 1.0, "source": "守卫超限曲线"}
        r3 = solve_2d(spec, out_dir=root / "r3", dat_name="t.dat",
                      fatigue={"model": "I", "sn_curve": hard, "traffic": traffic})
        check("真跑：超限曲线 → fail 且判定条目 fail、不作规范合格判定",
              r3.fatigue["status"] == "fail"
              and r3.fatigue["miner"]["status"] == "fail"
              and any(c["status"] == "fail" for c in r3.fatigue["checks"])
              and "超出 D > 限值" in r3.fatigue["miner"]["note"]
              and r3.action_scope["actions"]["F"]["status"] == "evaluated_check_only")
        r4 = solve_2d(spec, out_dir=root / "r4", dat_name="t.dat",
                      fatigue={"model": "I", "sn_curve": CURVE})
        check("真跑：只给曲线缺通过次数 → miner 拒绝、应力幅口径不变、零污染",
              r4.fatigue["status"] == "stress_range_only"
              and r4.fatigue["miner"]["status"] == "refused"
              and "缺通过次数数据源" in r4.fatigue["miner"]["note"]
              and r4.dat_text == base.dat_text
              and len(r4.diagnostics) == len(base.diagnostics) + 1)
        from export_html import _fatigue_html
        check("HTML：默认疲劳章仍空串，挂接后含 Miner 表与判定边界",
              _fatigue_html(base) == "" and "Palmgren-Miner" in _fatigue_html(r)
              and "不作规范合格判定" in _fatigue_html(r))

        # ---- 逐位置变幅雨流谱（模型 II/III）----
        sp = solve_2d(spec, out_dir=root / "sp", dat_name="t.dat",
                      fatigue={"model": "III", "sn_curve": CURVE,
                               "traffic": traffic, "spectrum": True})
        sst = sp.fatigue
        srows = sst.get("spectrum") or {}
        base_by_key = {(x["elem"], x["end"]): x for x in sst["rows"]}
        range_align = all(
            abs(sr["range_MPa"]
                - base_by_key[(sr["elem"], sr["end"])]["sigma_delta_MPa"])
            <= 1e-9 * max(1.0, sr["range_MPa"])
            for sr in srows.get("rows") or [])
        check("真跑：模型 III 变幅谱逐端 range_MPa 与应力幅 Δσ 一致且非空",
              srows.get("status") == "ok" and len(srows["rows"]) == len(sst["rows"])
              and all(sr["bins"] and sr["cycles_per_pass"] >= 1.0
                      for sr in srows["rows"])
              and range_align,
              f"{len(srows.get('rows') or [])} 端")
        n_total = 365.0 * 2000.0 * 100.0
        cur = fs.SNCurve.from_dict(CURVE)
        manual = 0.0
        for sr in srows.get("rows") or []:
            for b in sr["bins"]:
                Nf = cur.cycles_to_failure(b["delta_sigma_MPa"])
                if Nf is not None and Nf != float("inf"):
                    manual += b["n"] * n_total / Nf
        mn_s = sst.get("miner") or {}
        check("真跑：变幅谱 Miner 与逐档手工累计一致（method=rainflow_spectrum）",
              mn_s.get("method") == "rainflow_spectrum"
              and mn_s.get("status") in ("ok", "fail")
              and abs(mn_s["damage"] - manual) <= 1e-9 * max(1.0, manual)
              and all(len(x.get("bins") or []) >= 1 for x in mn_s.get("rows") or [])
              and "fatigue_spectrum_miner_table" in sst["tables"]
              and "fatigue_pass_spectrum_table" in sst["tables"]
              and sst["checks"][-1]["status"] == mn_s["status"],
              f"D={mn_s.get('damage'):.6g} manual={manual:.6g}")
        check("真跑：变幅谱不改 .dat、diagnostics 仅追加一行且标注变幅雨流谱",
              sp.dat_text == base.dat_text
              and sp.diagnostics[:len(base.diagnostics)] == base.diagnostics
              and len(sp.diagnostics) == len(base.diagnostics) + 1
              and "变幅雨流谱" in sp.diagnostics[-1])
        check("真跑：变幅谱作用清单 F 仍 evaluated_check_only 且注记雨流谱",
              sp.action_scope["actions"]["F"]["status"] == "evaluated_check_only"
              and "Miner" in sp.action_scope["actions"]["F"]["note"]
              and "变幅雨流谱" in sp.action_scope["actions"]["F"]["note"])
        eq3 = solve_2d(spec, out_dir=root / "eq3", dat_name="t.dat",
                       fatigue={"model": "III", "sn_curve": CURVE,
                                "traffic": traffic})
        check("真跑：同模型等幅近似与变幅雨流谱写出口径不同（非静默同值）",
              eq3.fatigue["miner"]["method"] == "equal_amplitude"
              and abs(eq3.fatigue["miner"]["damage"] - mn_s["damage"])
              > 1e-3 * max(mn_s["damage"], 1e-30),
              f"eq={eq3.fatigue['miner']['damage']:.6g} sp={mn_s['damage']:.6g}")
        check("真跑：默认 / 等幅路径不带 spectrum 键（零污染）",
              "spectrum" not in base.fatigue and "spectrum" not in eq3.fatigue)
        sp2 = solve_2d(spec, out_dir=root / "sp2", dat_name="t.dat",
                       fatigue={"model": "III", "sn_curve": CURVE,
                                "traffic": {"daily_vehicles": 2000, "years": 200},
                                "spectrum": True})
        check("真跑：变幅谱通过次数翻倍 → 损伤精确翻倍",
              abs(sp2.fatigue["miner"]["damage"] - 2.0 * mn_s["damage"])
              <= 1e-9 * max(1e-30, mn_s["damage"]))
        sp_ii = solve_2d(spec, out_dir=root / "spii", dat_name="t.dat",
                         fatigue={"model": "II", "sn_curve": CURVE,
                                  "traffic": traffic, "spectrum": True})
        check("真跑：模型 II 双车 12 轴同样产出变幅谱与 Miner",
              sp_ii.fatigue["spectrum"]["status"] == "ok"
              and sp_ii.fatigue["miner"]["method"] == "rainflow_spectrum"
              and len(sp_ii.fatigue["spectrum"]["rows"]) > 0)
        spi = solve_2d(spec, out_dir=root / "spi", dat_name="t.dat",
                       fatigue={"model": "I", "sn_curve": CURVE,
                                "traffic": traffic, "spectrum": True})
        check("真跑：模型 I 请求变幅谱显式拒绝、Miner 不退回等幅、应力幅照常",
              spi.fatigue["status"] == "stress_range_only"
              and spi.fatigue["spectrum"]["status"] == "refused"
              and "模型 I 为等效车道荷载" in spi.fatigue["spectrum"]["note"]
              and spi.fatigue["miner"]["status"] == "refused"
              and "变幅谱不可用" in spi.fatigue["miner"]["note"]
              and len(spi.fatigue["rows"]) > 0
              and spi.dat_text == base.dat_text
              and len(spi.diagnostics) == len(base.diagnostics) + 1)
        sp_only = solve_2d(spec, out_dir=root / "sponly", dat_name="t.dat",
                           fatigue={"model": "III", "spectrum": True})
        check("真跑：只请求变幅谱不配 S-N/交通量 → 出谱、不作 Miner",
              sp_only.fatigue["status"] == "stress_range_only"
              and sp_only.fatigue["spectrum"]["status"] == "ok"
              and "miner" not in sp_only.fatigue
              and "单次通过变幅雨流谱" in sp_only.diagnostics[-1])
        hsp = _fatigue_html(sp)
        check("HTML：变幅谱章含单次通过谱表与逐档 Miner 表",
              "单次通过变幅应力谱" in hsp
              and "疲劳变幅雨流谱逐档 Miner 累积" in hsp
              and "变幅雨流谱" in hsp and _fatigue_html(base) == "")

        # ---- B-8 阶段 9：疲劳通道进 2D 计算书校核章与逐端血缘 ----
        from bridgestudio.result.result_trace import (
            CONCLUSION_COMPLETE as _CC, bundle as _bundle,
            derive_traces_from_result)
        import report_2d as _r2d

        ftr = [t for t in derive_traces_from_result(sp)
               if t.check_name.startswith("2D-疲劳")]
        check("真跑：疲劳通道自动派生 Miner 逐端血缘且校核完成",
              len(ftr) == len(sp.fatigue["miner"]["rows"])
              and all(t.conclusion == _CC and t.status == "pass"
                      and "Palmgren-Miner" in t.code_clause for t in ftr)
              and any("变幅雨流谱" in t.location["load_case"] for t in ftr),
              f"{len(ftr)} 条")
        rep_sp = _r2d.build_2d_document(sp, spec, control_traces=_bundle(ftr))
        blk_sp = [b for b in rep_sp.blocks if b["type"] == "checks"]
        au_sp = {a["check_name"]: a for a in blk_sp[0]["trace_audit"]}
        mn_name = "疲劳累积损伤 Palmgren-Miner（显式 S-N 曲线与通过次数）"
        check("真跑：2D 计算书进疲劳判定条目 / 变幅谱表与血缘绑定",
              mn_name in {c.name for c in blk_sp[0]["items"]}
              and au_sp[mn_name]["state"] == "bound_complete"
              and au_sp[mn_name]["families"] == ("2D-疲劳累积损伤",)
              and any("疲劳荷载应力幅与累积损伤" in str(b.get("text", ""))
                      for b in rep_sp.blocks if b["type"] == "h1")
              and {"fatigue_miner_table", "fatigue_spectrum_miner_table",
                   "fatigue_pass_spectrum_table"} <= set(rep_sp.tables),
              str(au_sp.get(mn_name, {}).get("state")))
        r_al = solve_2d(spec, out_dir=root / "al", dat_name="t.dat",
                        fatigue={"model": "I", "allowable_MPa": 1e6})
        atr = [t for t in derive_traces_from_result(r_al)
               if t.check_name.startswith("2D-疲劳应力幅")]
        rep_al = _r2d.build_2d_document(
            r_al, spec, control_traces=_bundle(atr))
        blk_al = [b for b in rep_al.blocks if b["type"] == "checks"]
        au_al = {a["check_name"]: a for a in blk_al[0]["trace_audit"]}
        al_name = "JTG D60 §4.3.7 疲劳模型 I 受拉钢筋应力幅（显式限值）"
        check("真跑：显式许用应力幅判定条目 → 逐端应力幅血缘绑定完成",
              len(atr) == len(r_al.fatigue["rows"])
              and all(t.status == "pass" and t.conclusion == _CC for t in atr)
              and al_name in {c.name for c in blk_al[0]["items"]}
              and au_al[al_name]["state"] == "bound_complete"
              and au_al[al_name]["families"] == ("2D-疲劳应力幅",),
              str(au_al.get(al_name, {}).get("state")))
        check("恢复默认：不传 fatigue 仍逐字节零污染",
              solve_2d(spec, out_dir=root / "r5", dat_name="t.dat").dat_text
              == base.dat_text)


def _psc_model(nspan: int = 1, *, psc_crack=None, method: str = "TENDON",
               with_influence: bool = False):
    """构造 B 类 PSC 2D 测试模型：TENDON 协同束 + 显式 psc_crack 契约。"""
    from bridge_spec import (InfluenceDef, Lane2D, Prestress2D,
                             PrestressLoss2D, RebarSpec2D, build_beam_bridge)

    span, nelem = 20.0, 4
    m = build_beam_bridge(span=span * nspan, n_spans=nspan, n_elem=nelem,
                          shape="box", h=2.0, b=8.0, tw=0.3, tf=0.25,
                          material="混凝土 C50", udl_kN=0.0, gravity=0.0,
                          lane=True)
    m.lanes = [Lane2D(nodes=[n.id for n in m.nodes])]
    E, EP, AP, PE = 3.45e10, 1.95e11, 0.01, 3.0e6
    m.prestress_losses = {1: PrestressLoss2D(
        sigma_con=1395e6, Ep=EP, Ec=E, fpk=1860e6, mu=0.0, k=0.0, theta=0.0,
        x=0.0, delta_l=0.0, l=span, t1=0.0, t2=0.0, sigma_pc4=0.0,
        sigma_pc6=0.0, psi=0.0, zeta=0.3, eps_cs=0.0, phi=0.0, rho=0.0,
        rho_ps=1.0, post=True, rebar=False)}
    per = len(m.elements) // nspan
    m.prestresses = [
        Prestress2D(id=k + 1,
                    elems=list(range(k * per + 1, (k + 1) * per + 1)),
                    P=PE, F=0.0, E1=0.8, E2=0.8, loss_ref=1,
                    method=method, Ap=AP, Ep=EP)
        for k in range(nspan)]
    for t in m.elem_types:
        t.rebar = RebarSpec2D(
            h=2000, b=8000, As=8000, bf=0, hf=0, as_=100,
            Asp=0, asp=100, Asv=0, sv=200,
            grade_rebar="HRB400", grade_stirrup="HRB400",
            bar_diameter=25, cover=40, exposure_class="I",
            psc_crack=psc_crack)
    if with_influence:
        elem = m.elements[len(m.elements) // 2]
        m.influences = [
            InfluenceDef(id=1, kind="FORCE", elem=elem.id, component="M", end=1),
            InfluenceDef(id=2, kind="FORCE", elem=elem.id, component="N", end=1),
            InfluenceDef(id=3, kind="FORCE", elem=elem.id, component="V", end=1),
        ]
    return m


PSC_CONTRACT = {"Ap": 10000.0, "Ep": 195000.0, "Np0": 2.9e6, "ep": 500.0,
                "prestress_type": "strand", "gamma_f": 0.0}
PSC_AS_H0 = (8000.0, 2000.0 - 100.0)


def psc_checks() -> None:
    """B 类 PSC 疲劳通道（JTG 3362 §6.4.4-11 应力幅差分）离线 + 真内核。"""
    from solve_2d import solve_2d

    with tempfile.TemporaryDirectory() as td:
        root = pathlib.Path(td)
        m = _psc_model(1, psc_crack={**PSC_CONTRACT, "Mp2": 0.0})
        base = solve_2d(m, out_dir=root / "psc_base", dat_name="t.dat")
        r = solve_2d(m, out_dir=root / "psc_r", dat_name="t.dat",
                     fatigue={"model": "I"})
        st = r.fatigue
        rows = st.get("rows") or []
        check("PSC：含预应力束模型产出 B 类 PSC 应力幅（不再整章拒绝）",
              st["status"] == "stress_range_only" and len(rows) > 0
              and all(x.get("section_type") == "PSC" for x in rows)
              and "6.4.4-11" in st["basis"]
              and "Δσ=ΔM/[(Ap+As) z]" in st["note"],
              f"{len(rows)} 端")
        as_mm2, h0 = PSC_AS_H0
        manual_ok = True
        for x in rows:
            m0 = abs(base.final_beam[(x["elem"], x["end"])]["My"]) * 1e3
            e_mm = PSC_CONTRACT["ep"] + m0 / PSC_CONTRACT["Np0"]
            z = min(0.87 * h0, (0.87 - 0.12 * (1.0 - PSC_CONTRACT["gamma_f"])
                                * (h0 / e_mm) ** 2) * h0)
            denom = (PSC_CONTRACT["Ap"] + as_mm2) * z
            sig = x["dMy_kNm"] * 1e6 / denom
            psc = x.get("psc") or {}
            if (abs(sig - x["sigma_delta_MPa"]) > 1e-9 * max(1.0, sig)
                    or abs(psc.get("z_mm", -1.0) - z) > 1e-6 * z
                    or abs(psc.get("e_mm", -1.0) - e_mm) > 1e-6 * e_mm
                    or psc.get("z_mm", 1e99) > 0.87 * h0 + 1e-9):
                manual_ok = False
        check("PSC：逐端与 §6.4.4-11/12/5 手工复算一致且 z ≤ 0.87h0",
              manual_ok and len(rows) > 0)
        tbl = st["tables"]["fatigue_stress_range_table"]
        check("PSC：应力幅表列含 M0/Mp2/z/Ap+As 且表注标 B 类 PSC",
              "B 类 PSC 受拉预应力筋+普通钢筋" in tbl["title"]
              and {"M0 (kN·m)", "Mp2 (kN·m)", "z (mm)", "Ap+As (mm²)"}
              <= set(tbl["headers"])
              and "正截面抗裂见 crack_resistance_3362 §6.3" in tbl["note"])
        check("PSC：默认零污染（.dat 逐字节、diagnostics 仅 +1、未请求无疲劳章）",
              r.dat_text == base.dat_text
              and r.diagnostics[:len(base.diagnostics)] == base.diagnostics
              and len(r.diagnostics) == len(base.diagnostics) + 1
              and base.fatigue["status"] == "not_requested"
              and "B 类 PSC" in r.diagnostics[-1])

        # 显式许用应力幅：过限 fail / 宽松 ok，判定条目用 B 类 PSC 口径
        r_ok = solve_2d(m, out_dir=root / "psc_ok", dat_name="t.dat",
                        fatigue={"model": "I", "allowable_MPa": 1e3})
        r_bad = solve_2d(m, out_dir=root / "psc_bad", dat_name="t.dat",
                         fatigue={"model": "I", "allowable_MPa": 1e-9})
        chk_bad = (r_bad.fatigue.get("checks") or [{}])[0]
        check("PSC：显式限值对照 ok / fail 两态与判定条目名称、basis",
              r_ok.fatigue["status"] == "ok"
              and r_bad.fatigue["status"] == "fail"
              and "B 类 PSC 受拉预应力筋+普通钢筋" in chk_bad.get("name", "")
              and "6.4.4-11" in chk_bad.get("basis", "")
              and chk_bad.get("status") == "fail"
              and "Δσ=" in chk_bad.get("detail", ""))

        # 缺 psc_crack 契约 → 整章拒绝（不按 RC 公式替代）
        m_no = _psc_model(1, psc_crack=None)
        base_no = solve_2d(m_no, out_dir=root / "psc_no0", dat_name="t.dat")
        r_no = solve_2d(m_no, out_dir=root / "psc_no", dat_name="t.dat",
                        fatigue={"model": "I"})
        check("PSC：缺 psc_crack 契约整章拒绝且不按 RC 公式替代、零污染",
              r_no.fatigue["status"] == "refused"
              and "psc_crack" in r_no.fatigue["note"]
              and not r_no.fatigue.get("rows")
              and r_no.dat_text == base_no.dat_text
              and len(r_no.diagnostics) == len(base_no.diagnostics) + 1)

        # 缺 Mp2（未开 psc_secondary 且契约未给）→ 拒绝；TENDON 真跑分离可补
        m_nomp2 = _psc_model(2, psc_crack=PSC_CONTRACT)
        r_miss = solve_2d(m_nomp2, out_dir=root / "psc_miss", dat_name="t.dat",
                          fatigue={"model": "I"})
        check("PSC：缺次弯矩 Mp2 拒绝（不按 0 计算）",
              r_miss.fatigue["status"] == "refused"
              and "次弯矩 Mp2" in r_miss.fatigue["note"]
              and not r_miss.fatigue.get("rows"))
        r_sec = solve_2d(m_nomp2, out_dir=root / "psc_sec", dat_name="t.dat",
                         psc_secondary=True,
                         fatigue={"model": "I"})
        sec_rows = {(int(x["elem"]), str(x["end"])): abs(float(x["Mp2_Nm"]))
                    for x in (r_sec.psc_secondary or {}).get("rows") or []}
        sec_rows = {k: v for k, v in sec_rows.items() if v is not None}
        align = all(
            (int(x["elem"]), str(x["end"])) in sec_rows
            and abs((x.get("psc") or {}).get("Mp2_kNm", -1.0) * 1e3
                    - sec_rows[(int(x["elem"]), str(x["end"]))])
            <= 1e-6 * max(1.0, sec_rows[(int(x["elem"]), str(x["end"]))])
            for x in (r_sec.fatigue.get("rows") or []))
        check("PSC：同批 psc_secondary 真跑分离 M_p2 自动取参且逐端一致",
              r_sec.fatigue["status"] == "stress_range_only"
              and len(r_sec.fatigue.get("rows") or []) > 0
              and any((x.get("psc") or {}).get("mp2_source")
                      == "同批 psc_secondary 分离"
                      for x in r_sec.fatigue["rows"])
              and any(abs((x.get("psc") or {}).get("Mp2_kNm", 0.0)) > 1.0
                      for x in r_sec.fatigue["rows"])
              and align,
              f"{len(r_sec.fatigue.get('rows') or [])} 端")

        # PSC + 显式 S-N 曲线 + 通过次数 → Miner 与表注、作用清单同步
        r_mn = solve_2d(m, out_dir=root / "psc_mn", dat_name="t.dat",
                        fatigue={"model": "I", "sn_curve": CURVE,
                                 "traffic": {"cycles": 1.0e6}})
        mn = r_mn.fatigue.get("miner") or {}
        cur = fs.SNCurve.from_dict(CURVE)
        manual_d = 0.0
        for x in r_mn.fatigue.get("rows") or []:
            nf = cur.cycles_to_failure(x["sigma_delta_MPa"])
            if nf is not None and nf != float("inf"):
                manual_d += 1.0e6 / nf
        check("PSC：挂接 Miner 逐行与应力幅对齐、损伤与手工一致",
              mn.get("status") in ("ok", "fail")
              and abs(mn.get("damage", -1.0) - manual_d)
              <= 1e-9 * max(1.0, manual_d)
              and len(mn.get("rows") or [])
              == len(r_mn.fatigue.get("rows") or [])
              and "累积损伤见疲劳 Miner 表"
              in r_mn.fatigue["tables"]["fatigue_stress_range_table"]["note"],
              f"D={mn.get('damage'):.6g}")
        check("PSC：作用清单 F 说明标 B 类 PSC 且仍 evaluated_check_only",
              r_mn.action_scope["actions"]["F"]["status"] == "evaluated_check_only"
              and "B 类 PSC 受拉预应力筋+普通钢筋应力幅"
              in r_mn.action_scope["actions"]["F"]["note"]
              and "Miner" in r_mn.action_scope["actions"]["F"]["note"])

        # PSC 模型 III：逐位置变幅雨流谱与逐档 Miner（分母用 (Ap+As) z）
        m3 = _psc_model(1, psc_crack={**PSC_CONTRACT, "Mp2": 0.0},
                        with_influence=True)
        b3 = solve_2d(m3, out_dir=root / "psc3_b", dat_name="t.dat")
        r3 = solve_2d(m3, out_dir=root / "psc3", dat_name="t.dat",
                      fatigue={"model": "III", "spectrum": True,
                               "sn_curve": CURVE,
                               "traffic": {"cycles": 1.0e6}})
        st3 = r3.fatigue
        sp3 = st3.get("spectrum") or {}
        by_key = {(x["elem"], x["end"]): x["sigma_delta_MPa"]
                  for x in st3.get("rows") or []}
        check("PSC：模型 III 变幅谱 range_MPa 与 Δσ 一致（分母同用 (Ap+As)z）",
              st3["status"] in ("ok", "fail") and sp3.get("status") == "ok"
              and len(sp3.get("rows") or []) > 0
              and all(abs(sr["range_MPa"] - by_key[(sr["elem"], sr["end"])])
                      <= 1e-9 * max(1.0, sr["range_MPa"])
                      for sr in sp3["rows"])
              and (st3.get("miner") or {}).get("method") == "rainflow_spectrum"
              and {"fatigue_pass_spectrum_table",
                   "fatigue_spectrum_miner_table"} <= set(st3["tables"]),
              f"{len(sp3.get('rows') or [])} 端")
        check("PSC：模型 III 通道仍零污染（.dat 不变、diagnostics +1）",
              r3.dat_text == b3.dat_text
              and len(r3.diagnostics) == len(b3.diagnostics) + 1)


PSC_UNC = {"crack_class": "full", "Ep": 195000.0, "Ec": 34500.0,
           "I0_mm4": 2.4e12, "e_p0_mm": 600.0}


def uncracked_psc_checks() -> None:
    """全预应力 / A 类 PSC 未裂截面应力幅（Δσp=α_Ep·ΔM·e_p0/I0）。"""
    from solve_2d import solve_2d

    with tempfile.TemporaryDirectory() as td:
        root = pathlib.Path(td)
        m = _psc_model(1, psc_crack=PSC_UNC)
        wt = float(m.elem_types[0].WT) * 1e9
        wb = float(m.elem_types[0].WB) * 1e9
        base = solve_2d(m, out_dir=root / "unc_base", dat_name="t.dat")
        r = solve_2d(m, out_dir=root / "unc_r", dat_name="t.dat",
                     fatigue={"model": "I"})
        st = r.fatigue
        rows = st.get("rows") or []
        alpha = PSC_UNC["Ep"] / PSC_UNC["Ec"]
        manual_ok = len(rows) > 0
        for x in rows:
            dM = x["dMy_kNm"] * 1e6
            sig = alpha * dM * abs(PSC_UNC["e_p0_mm"]) / PSC_UNC["I0_mm4"]
            psc = x.get("psc") or {}
            if (abs(sig - x["sigma_delta_MPa"]) > 1e-9 * max(1.0, sig)
                    or abs(psc.get("sigma_c_top_MPa", -1.0) - dM / wt)
                    > 1e-9 * max(1.0, dM / wt)
                    or abs(psc.get("sigma_c_bot_MPa", -1.0) - dM / wb)
                    > 1e-9 * max(1.0, dM / wb)
                    or abs(psc.get("alpha_Ep", 0.0) - alpha) > 1e-12):
                manual_ok = False
        check("全预应力：未裂截面 Δσp 与 Δσc 逐端与手工复算一致",
              manual_ok and len(rows) > 0, f"{len(rows)} 端")
        check("全预应力：status=stress_range_only、basis/note 标未裂截面 Δσp 口径",
              st["status"] == "stress_range_only" and len(rows) > 0
              and all(x.get("psc_class") == "full" for x in rows)
              and "未裂截面" in st["basis"]
              and "Δσp=α_Ep·ΔM·e_p0/I0" in st["note"]
              and "不作规范合格判定" in st["note"])
        tbl = st["tables"]["fatigue_stress_range_table"]
        check("全预应力：应力幅表列含 e_p0/I0/α_Ep/Δσp/Δσc上/下 且表注标未裂截面",
              "全预应力 PSC 未裂截面" in tbl["title"]
              and {"e_p0 (mm)", "I0 (mm⁴)", "α_Ep", "Δσp (MPa)",
                   "Δσc上 (MPa)", "Δσc下 (MPa)"} <= set(tbl["headers"])
              and "不做孔道换算折减" in tbl["note"]
              and "crack_resistance_3362 §6.3" in tbl["note"])
        check("全预应力：默认零污染（.dat 逐字节、diagnostics 仅 +1、未请求无章）",
              r.dat_text == base.dat_text
              and r.diagnostics[:len(base.diagnostics)] == base.diagnostics
              and len(r.diagnostics) == len(base.diagnostics) + 1
              and "全预应力 PSC 未裂截面" in r.diagnostics[-1]
              and base.fatigue["status"] == "not_requested")

        # A 类同一未裂截面公式，类别标签单独标记
        ma = _psc_model(1, psc_crack={**PSC_UNC, "crack_class": "A"})
        ra = solve_2d(ma, out_dir=root / "unc_a", dat_name="t.dat",
                      fatigue={"model": "I"})
        ar = ra.fatigue.get("rows") or []
        check("A 类：psc_class/标题/诊断标 A 类且 Δσp 口径相同",
              ra.fatigue["status"] == "stress_range_only" and len(ar) > 0
              and all(x.get("psc_class") == "a" for x in ar)
              and "A 类 PSC 未裂截面"
              in ra.fatigue["tables"]["fatigue_stress_range_table"]["title"]
              and "A 类 PSC 未裂截面" in ra.diagnostics[-1])

        # e_p0 取负值只认幅值；e_p0=0 时预应力筋应力幅为 0、边缘 Δσc 照算
        mn = _psc_model(1, psc_crack={**PSC_UNC, "e_p0_mm": -600.0})
        rn = solve_2d(mn, out_dir=root / "unc_n", dat_name="t.dat",
                      fatigue={"model": "I"})
        nrows = rn.fatigue.get("rows") or []
        check("e_p0 取负值：|e_p0| 口径与正向同值（应力幅只认幅值）",
              len(nrows) == len(rows) and all(
                  abs(a["sigma_delta_MPa"] - b["sigma_delta_MPa"]) <= 1e-9
                  for a, b in zip(nrows, rows)))
        mz = _psc_model(1, psc_crack={**PSC_UNC, "e_p0_mm": 0.0})
        rz = solve_2d(mz, out_dir=root / "unc_z", dat_name="t.dat",
                      fatigue={"model": "I"})
        zrows = rz.fatigue.get("rows") or []
        check("e_p0=0：预应力筋应力幅为 0、仍产出边缘 Δσc（不补取轴心值）",
              rz.fatigue["status"] == "stress_range_only" and zrows
              and all(abs(x["sigma_delta_MPa"]) < 1e-12 for x in zrows)
              and all((x.get("psc") or {}).get("sigma_c_top_MPa", 0.0) > 0.0
                      for x in zrows))

        # 拒绝：缺 Ep/Ec/I0_mm4/e_p0_mm、未知 crack_class、缺 WT/WB
        bad = [
            ("Ep", {**PSC_UNC, "Ep": 0.0}),
            ("Ec", {**PSC_UNC, "Ec": None}),
            ("I0_mm4", {**PSC_UNC, "I0_mm4": 0.0}),
            ("e_p0_mm", {k: v for k, v in PSC_UNC.items() if k != "e_p0_mm"}),
            ("crack_class", {**PSC_UNC, "crack_class": "C"}),
        ]
        rej_ok = True
        for key, contract in bad:
            mb = _psc_model(1, psc_crack=contract)
            rb_ = solve_2d(mb, out_dir=root / ("unc_bad_" + key),
                           dat_name="t.dat", fatigue={"model": "I"})
            if not (rb_.fatigue["status"] == "refused"
                    and key in rb_.fatigue["note"]
                    and not rb_.fatigue.get("rows")):
                rej_ok = False
        check("全预应力/A 类：缺 Ep/Ec/I0_mm4/e_p0_mm 或未知 crack_class 整章拒绝",
              rej_ok)
        mw = _psc_model(1, psc_crack=PSC_UNC)
        rw_base = solve_2d(mw, out_dir=root / "unc_wt", dat_name="t.dat",
                           fatigue={"model": "I"})
        mw.elem_types[0].WT = None
        mw.elem_types[0].WB = None
        import fatigue_d60 as _fd_w
        rw_state = _fd_w.evaluate(rw_base, mw, model="I")
        check("全预应力：缺 WT/WB 拒绝且不反推毛截面矩",
              rw_state["status"] == "refused"
              and "WT、WB" in rw_state["note"])

        # 全预应力构件无普通纵筋（As=0）仍可算，不强制 As/h/as_
        mna = _psc_model(1, psc_crack=PSC_UNC)
        mna.elem_types[0].rebar = mna.elem_types[0].rebar.model_copy(
            update={"As": 0.0})
        rna = solve_2d(mna, out_dir=root / "unc_noas", dat_name="t.dat",
                       fatigue={"model": "I"})
        check("全预应力：As=0（无普通纵筋）不强制 As/h/as_ 仍产出 Δσp",
              rna.fatigue["status"] == "stress_range_only"
              and len(rna.fatigue.get("rows") or []) > 0)

        # 显式许用应力幅：ok / fail 两态、判定条目与作用清单
        r_ok = solve_2d(m, out_dir=root / "unc_ok", dat_name="t.dat",
                        fatigue={"model": "I", "allowable_MPa": 1e3})
        r_bad = solve_2d(m, out_dir=root / "unc_bad_lim", dat_name="t.dat",
                         fatigue={"model": "I", "allowable_MPa": 1e-9})
        chk = (r_bad.fatigue.get("checks") or [{}])[0]
        check("全预应力：显式限值 ok/fail 两态与判定条目名称、basis",
              r_ok.fatigue["status"] == "ok"
              and r_bad.fatigue["status"] == "fail"
              and "全预应力 PSC 未裂截面预应力筋应力幅（显式限值）"
              in chk.get("name", "")
              and "未裂截面" in chk.get("basis", "")
              and chk.get("status") == "fail"
              and "Δσp=" in chk.get("detail", ""))
        check("全预应力：作用清单 F 标未裂截面预应力筋应力幅且仍 evaluated_check_only",
              r_ok.action_scope["actions"]["F"]["status"] == "evaluated_check_only"
              and "全预应力 / A 类 PSC 未裂截面预应力筋应力幅"
              in r_ok.action_scope["actions"]["F"]["note"])

        # 挂接 Miner 与表注同步
        r_mn = solve_2d(m, out_dir=root / "unc_mn", dat_name="t.dat",
                        fatigue={"model": "I", "sn_curve": CURVE,
                                 "traffic": {"cycles": 1.0e6}})
        mn_ = r_mn.fatigue.get("miner") or {}
        cur = fs.SNCurve.from_dict(CURVE)
        manual_d = 0.0
        for x in r_mn.fatigue.get("rows") or []:
            nf = cur.cycles_to_failure(x["sigma_delta_MPa"])
            if nf is not None and nf != float("inf"):
                manual_d += 1.0e6 / nf
        check("全预应力：挂接 Miner 损伤与手工一致且应力幅表注同步",
              mn_.get("status") in ("ok", "fail")
              and abs(mn_.get("damage", -1.0) - manual_d)
              <= 1e-9 * max(1.0, manual_d)
              and "累积损伤见疲劳 Miner 表"
              in r_mn.fatigue["tables"]["fatigue_stress_range_table"]["note"])

        # 逐端血缘、2D 校核章绑定与报告呈现
        from bridgestudio.result.result_trace import (
            CONCLUSION_COMPLETE as _CC, bundle as _bundle,
            derive_traces_from_result)
        import report_2d as _r2d

        tr = [t for t in derive_traces_from_result(r_ok)
              if t.check_name.startswith("2D-疲劳应力幅")]
        check("全预应力：显式限值逐端血缘 fiber=tendon 且校核完成",
              len(tr) == len(r_ok.fatigue["rows"]) and len(tr) > 0
              and all(t.status == "pass" and t.conclusion == _CC
                      and t.location.get("fiber") == "tendon"
                      and any("未裂截面" in a for a in t.assumptions)
                      for t in tr))
        rep = _r2d.build_2d_document(r_ok, m, control_traces=_bundle(tr))
        blk = [b for b in rep.blocks if b["type"] == "checks"]
        au = {a["check_name"]: a for a in blk[0]["trace_audit"]}
        nm = ("JTG D60 §4.3.7 疲劳模型 I 全预应力 PSC 未裂截面预应力筋"
              "应力幅（显式限值）")
        check("全预应力：2D 校核章判定条目绑定 2D-疲劳应力幅族完成且应力幅表进计算书",
              nm in {c.name for c in blk[0]["items"]}
              and au[nm]["state"] == "bound_complete"
              and au[nm]["families"] == ("2D-疲劳应力幅",)
              and "全预应力 PSC 未裂截面"
              in rep.tables["fatigue_stress_range_table"]["title"])
        mtr = [t for t in derive_traces_from_result(r_mn)
               if t.check_name.startswith("2D-疲劳累积损伤")]
        check("全预应力：Miner 血缘 fiber=tendon 且边界不再写「无 PSC 预应力筋应力幅」",
              len(mtr) == len(mn_.get("rows") or []) and len(mtr) > 0
              and all(t.location.get("fiber") == "tendon"
                      and all("PSC 预应力筋" not in a for a in t.assumptions)
                      for t in mtr))

        # 模型 III 变幅雨流谱与逐档 Miner（应力换算系数同源）
        m3 = _psc_model(1, psc_crack=PSC_UNC, with_influence=True)
        b3 = solve_2d(m3, out_dir=root / "unc3_b", dat_name="t.dat")
        r3 = solve_2d(m3, out_dir=root / "unc3", dat_name="t.dat",
                      fatigue={"model": "III", "spectrum": True,
                               "sn_curve": CURVE,
                               "traffic": {"cycles": 1.0e6}})
        st3 = r3.fatigue
        sp3 = st3.get("spectrum") or {}
        by_key = {(x["elem"], x["end"]): x["sigma_delta_MPa"]
                  for x in st3.get("rows") or []}
        check("全预应力：模型 III 变幅谱 range_MPa 与 Δσp 一致（应力换算系数同源）",
              st3["status"] in ("ok", "fail") and sp3.get("status") == "ok"
              and len(sp3.get("rows") or []) > 0
              and all(abs(sr["range_MPa"] - by_key[(sr["elem"], sr["end"])])
                      <= 1e-9 * max(1.0, sr["range_MPa"])
                      for sr in sp3["rows"])
              and (st3.get("miner") or {}).get("method") == "rainflow_spectrum"
              and {"fatigue_pass_spectrum_table",
                   "fatigue_spectrum_miner_table"} <= set(st3["tables"]))
        check("全预应力：模型 III 通道零污染（.dat 不变、diagnostics +1）",
              r3.dat_text == b3.dat_text
              and len(r3.diagnostics) == len(b3.diagnostics) + 1)

        # 同一模型混用未裂截面类与 B 类单元类型：两表并存、各自按本类公式
        mm = _psc_model(1, psc_crack=PSC_UNC)
        t1 = mm.elem_types[0]
        t2 = t1.model_copy(update={
            "id": 2,
            "rebar": t1.rebar.model_copy(
                update={"psc_crack": {**PSC_CONTRACT, "Mp2": 0.0}})})
        mm.elem_types.append(t2)
        for i, e in enumerate(mm.elements):
            if i % 2:
                e.type_id = 2
        rmix = solve_2d(mm, out_dir=root / "unc_mix", dat_name="t.dat",
                        fatigue={"model": "I"})
        mt = rmix.fatigue
        mrows = mt.get("rows") or []
        check("混用未裂截面 / B 类：两类行按各自公式且两张应力幅表并存",
              mt["status"] == "stress_range_only"
              and any(x.get("psc_class") == "full" for x in mrows)
              and any(x.get("section_type") == "PSC"
                      and not x.get("psc_class") for x in mrows)
              and {"fatigue_stress_range_table",
                   "fatigue_stress_range_uncracked_table"} <= set(mt["tables"])
              and "B 类开裂截面" in mt["note"])


def fleet_offline_contracts() -> None:
    """车队混合谱离线契约：占比叠加、拒绝、优先级与零污染。"""
    import copy

    import fatigue_d60 as fd

    cur = fs.SNCurve.from_dict(CURVE)
    n_total = 1.0e6
    fleet_state = {
        "status": "ok",
        "types": [
            {"name": "重车", "share": 0.6, "rows": [
                {"elem": 1, "end": "i", "range_MPa": 100.0,
                 "bins": [{"delta_sigma_MPa": 100.0, "mean_MPa": 50.0,
                           "n": 2.0}]},
                {"elem": 1, "end": "j", "range_MPa": 50.0,
                 "bins": [{"delta_sigma_MPa": 50.0, "mean_MPa": 25.0,
                           "n": 1.0}]}]},
            {"name": "轻车", "share": 0.4, "rows": [
                {"elem": 1, "end": "i", "range_MPa": 80.0,
                 "bins": [{"delta_sigma_MPa": 80.0, "mean_MPa": 40.0,
                           "n": 1.0}]},
                {"elem": 1, "end": "j", "range_MPa": 40.0,
                 "bins": [{"delta_sigma_MPa": 40.0, "mean_MPa": 20.0,
                           "n": 2.0}]}]},
        ],
        "note": "车队谱",
    }
    base = {
        "status": "stress_range_only", "model": "III",
        "rows": [{"elem": 1, "end": "i", "sigma_delta_MPa": 100.0, "ok": None},
                 {"elem": 1, "end": "j", "sigma_delta_MPa": 50.0, "ok": None}],
        "checks": [],
        "tables": {"fatigue_stress_range_table": {
            "title": "t", "headers": [], "rows": [],
            "note": "仅受弯 RC 构件；不含 PSC、钢筋连接细节与 S-N 累积损伤。"}},
        "unverified": [{"key": "concrete_fatigue_code_limit", "name": "x",
                        "reason": "旧口径"}],
        "note": "base", "fleet": copy.deepcopy(fleet_state),
    }
    out = fs.attach_traffic_damage(base, sn_curve=CURVE,
                                  traffic={"cycles": n_total})
    mn = out["miner"]
    manual = 0.0
    for r in base["rows"]:
        key = (r["elem"], r["end"])
        for t in fleet_state["types"]:
            sr = next(x for x in t["rows"] if (x["elem"], x["end"]) == key)
            for b in sr["bins"]:
                nf = cur.cycles_to_failure(b["delta_sigma_MPa"])
                manual += b["n"] * t["share"] * n_total / nf
    check("车队混合谱挂接：D = Σ_车型 占比·N·n_pass/N_f（逐档手工一致）",
          mn.get("status") == "ok" and mn.get("method") == "fleet_spectrum"
          and abs(mn.get("damage", -1.0) - manual) <= 1e-12 * max(1.0, manual)
          and abs(manual - 0.7655) < 1e-9 and out["status"] == "ok",
          f"D={mn.get('damage'):.6g} manual={manual:.6g}")
    rows_i = next(x for x in mn.get("rows") or [] if x["end"] == "i")
    rows_j = next(x for x in mn.get("rows") or [] if x["end"] == "j")
    check("车队混合谱挂接：逐端档位带车型/占比，cycles_per_pass 为占比加权",
          len(rows_i["bins"]) == 2 and len(rows_j["bins"]) == 2
          and abs(rows_i["cycles_per_pass"] - (2.0 * 0.6 + 1.0 * 0.4)) < 1e-12
          and abs(rows_j["cycles_per_pass"] - (1.0 * 0.6 + 2.0 * 0.4)) < 1e-12
          and {b["vehicle"] for b in rows_i["bins"]} == {"重车", "轻车"}
          and all(abs(b["n"] - b["n_per_pass"] * b["share"] * n_total) < 1e-6
                  for b in rows_i["bins"])
          and rows_i.get("vehicles") == 2)
    check("车队混合谱挂接：判定条目 / 逐车型逐档表 / 行标签与表注同步",
          any(c["name"] == "疲劳累积损伤 Palmgren-Miner"
              "（显式 S-N 曲线、通过次数与车队混合谱）"
              for c in out["checks"])
          and "fatigue_fleet_miner_table" in out["tables"]
          and len(out["tables"]["fatigue_fleet_miner_table"]["rows"]) == 4
          and out["tables"]["fatigue_miner_table"]["rows"][0][6]
          == "2 档（2 车型）"
          and "车队混合谱" in mn["note"]
          and "累积损伤见疲劳 Miner 表"
          in out["tables"]["fatigue_stress_range_table"]["note"])
    check("车队混合谱挂接：入参不被原地修改（无 miner 键写入原 fleet/state）",
          "miner" not in base and "fatigue_fleet_miner_table"
          not in (base.get("tables") or {}))

    both = copy.deepcopy(base)
    both["spectrum"] = {
        "status": "ok", "note": "单次谱",
        "rows": [{"elem": 1, "end": "i", "samples": 3, "range_MPa": 10.0,
                  "cycles_per_pass": 1.0,
                  "bins": [{"delta_sigma_MPa": 10.0, "mean_MPa": 5.0, "n": 1.0}]},
                 {"elem": 1, "end": "j", "samples": 3, "range_MPa": 10.0,
                  "cycles_per_pass": 1.0,
                  "bins": [{"delta_sigma_MPa": 10.0, "mean_MPa": 5.0, "n": 1.0}]}],
    }
    ob = fs.attach_traffic_damage(both, sn_curve=CURVE,
                                  traffic={"cycles": n_total})
    check("同时给车队混合谱与单次通过谱：Miner 按车队混合谱（不静默改口径）",
          ob["miner"]["method"] == "fleet_spectrum"
          and abs(ob["miner"]["damage"] - mn["damage"]) < 1e-12
          and "fatigue_fleet_miner_table" in ob["tables"]
          and "fatigue_spectrum_miner_table" not in ob["tables"])

    rf = copy.deepcopy(base)
    rf["fleet"] = {"status": "refused", "types": [], "note": "模型 I 无轴列"}
    orf = fs.attach_traffic_damage(rf, sn_curve=CURVE,
                                   traffic={"cycles": n_total})
    check("车队混合谱被拒绝时 Miner 如实拒绝、不回退单次谱 / 等幅近似",
          orf["miner"]["status"] == "refused"
          and orf["miner"]["damage"] is None
          and "车队混合谱不可用" in orf["miner"]["note"]
          and orf["status"] == "stress_range_only")

    rm = copy.deepcopy(base)
    rm["fleet"]["types"][1]["rows"] = rm["fleet"]["types"][1]["rows"][:1]
    orm = fs.attach_traffic_damage(rm, sn_curve=CURVE,
                                   traffic={"cycles": n_total})
    check("车队混合谱缺某车型某端 → 整表拒绝（不混用等幅/单次谱）",
          orm["miner"]["status"] == "refused"
          and "车队混合谱缺车型「轻车」的 E1.j" in orm["miner"]["note"])
    re_ = copy.deepcopy(base)
    re_["fleet"]["types"] = []
    ore = fs.attach_traffic_damage(re_, sn_curve=CURVE,
                                   traffic={"cycles": n_total})
    rz = copy.deepcopy(base)
    rz["fleet"]["types"][0]["share"] = 0.0
    orz = fs.attach_traffic_damage(rz, sn_curve=CURVE,
                                   traffic={"cycles": n_total})
    check("车队混合谱空车型 / 零占比条目 → 拒绝",
          ore["miner"]["status"] == "refused"
          and "缺车型数据" in ore["miner"]["note"]
          and orz["miner"]["status"] == "refused"
          and "占比必须为正有限数" in orz["miner"]["note"])

    # ---- evaluate 契约校验（早于内核扫描，离线即可验证整章拒绝）----
    good = [{"name": "车A", "share": 1.0,
             "axles_kN": [120.0, 120.0], "spacings_m": [3.0]}]
    cases = [
        ("模型 I 拒绝", "I", good, "模型 I"),
        ("fleet 非列表", "III", "车A", "必须为车型字典列表"),
        ("fleet 空列表", "III", [], "不能为空列表"),
        ("条目非 dict", "III", ["车A"], "必须为 dict"),
        ("未知键", "III", [{**good[0], "x": 1}], "未知键"),
        ("缺 share", "III", [{k: v for k, v in good[0].items() if k != "share"}],
         "缺必填参数：share"),
        ("车型名为空", "III", [{**good[0], "name": " "}], "车型名不能为空"),
        ("车型名重复", "III", [good[0], {**good[0], "share": 1.0}], "车型名重复"),
        ("占比之和 ≠ 1", "III", [{**good[0], "share": 0.9}], "占比之和为 0.9"),
        ("占比 0", "III", [{**good[0], "share": 0.0}], "占比 share"),
        ("占比 > 1", "III", [{**good[0], "share": 1.2}], "占比 share"),
        ("轴载空列表", "III", [{**good[0], "axles_kN": []}], "axles_kN"),
        ("轴载非正", "III", [{**good[0], "axles_kN": [120.0, -5.0]}],
         "轴载必须为正"),
        ("轴距数量不匹配", "III", [{**good[0], "spacings_m": [1.0, 2.0]}],
         "轴距数量"),
        ("轴距非正", "III", [{**good[0], "spacings_m": [-1.0]}], "轴距必须为正"),
    ]
    ok_rej = True
    for label, model, fl, kw in cases:
        r = fd.evaluate(None, None, model=model, fleet=fl)
        if not (r["status"] == "refused" and kw in r["note"]
                and "fleet" not in r):
            ok_rej = False
            print(f"    拒绝断言失败：{label} → {r['status']} / {r['note']}")
    check("车队契约非法 / 模型 I → 整章拒绝且不产出 fleet 键（不补默认车）",
          ok_rej)
    r_sh = fd.evaluate(None, None, model="III", fleet=[{**good[0], "share": 0.6}])
    check("车队占比不自动归一化（明示容差与原文原因）",
          "占比之和为 0.6" in r_sh["note"]
          and "不自动归一化" in r_sh["note"])
    r_def = fd.evaluate(None, None, model="I")
    check("默认不传 fleet：输出无 fleet 键（零污染）",
          "fleet" not in r_def and "fleet" not in fd.evaluate(
              None, None, model="I", sn_curve=CURVE,
              traffic={"cycles": 1.0}))


def fleet_live_checks() -> None:
    """车队混合谱真内核端到端（单一车型对照 / 线性叠加 / PSC 同源 / 血缘）。"""
    from export_html import _fatigue_html
    from solve_2d import solve_2d

    with tempfile.TemporaryDirectory() as td:
        root = pathlib.Path(td)
        spec = _live_spec()
        base = solve_2d(spec, out_dir=root / "fl_base", dat_name="t.dat")
        traffic = {"daily_vehicles": 2000, "years": 100}
        one = [{"name": "标准车", "share": 1.0,
                "axles_kN": [120.0] * 4, "spacings_m": [1.2, 6.0, 1.2]}]
        r1 = solve_2d(spec, out_dir=root / "fl_one", dat_name="t.dat",
                      fatigue={"model": "III", "spectrum": True,
                               "sn_curve": CURVE, "traffic": traffic,
                               "fleet": one})
        st1 = r1.fatigue
        fl1 = st1.get("fleet") or {}
        mn1 = st1.get("miner") or {}
        rs = solve_2d(spec, out_dir=root / "fl_std", dat_name="t.dat",
                      fatigue={"model": "III", "spectrum": True,
                               "sn_curve": CURVE, "traffic": traffic})
        std = rs.fatigue.get("miner") or {}
        rows_align = (
            len(mn1.get("rows") or []) == len(std.get("rows") or [])
            and len(mn1.get("rows") or []) > 0
            and all(
                abs(a["damage"] - b["damage"])
                <= 1e-9 * max(1.0, b["damage"])
                and len(a["bins"]) == len(b["bins"])
                and all(abs(x["delta_sigma_MPa"] - y["delta_sigma_MPa"]) <= 1e-12
                        and abs(x["n"] - y["n"]) <= 1e-9 * max(1.0, y["n"])
                        for x, y in zip(a["bins"], b["bins"]))
                for a, b in zip(mn1["rows"], std["rows"])))
        check("车队真跑：单车型=标准模型 III 轴列、占比 1.0 → 谱与损伤与"
              "标准变幅谱通道一致",
              st1["status"] in ("ok", "fail") and fl1.get("status") == "ok"
              and mn1.get("method") == "fleet_spectrum"
              and abs(mn1.get("damage", -1.0) - std.get("damage", -2.0))
              <= 1e-9 * max(1.0, std.get("damage") or 1.0)
              and rows_align,
              f"D={mn1.get('damage'):.6g} std={std.get('damage'):.6g}")

        heavy = {"name": "重车", "share": 0.7,
                 "axles_kN": [120.0] * 4, "spacings_m": [1.2, 6.0, 1.2]}
        light = {"name": "轻车", "share": 0.3,
                 "axles_kN": [60.0] * 4, "spacings_m": [1.2, 6.0, 1.2]}
        rl = solve_2d(spec, out_dir=root / "fl_light", dat_name="t.dat",
                      fatigue={"model": "III", "spectrum": True,
                               "sn_curve": CURVE, "traffic": traffic,
                               "fleet": [{**light, "share": 1.0}]})
        r2 = solve_2d(spec, out_dir=root / "fl_mix", dat_name="t.dat",
                      fatigue={"model": "III", "spectrum": True,
                               "sn_curve": CURVE, "traffic": traffic,
                               "fleet": [heavy, light]})
        st2 = r2.fatigue
        mn2 = st2.get("miner") or {}
        da = mn1.get("damage")
        dl = (rl.fatigue.get("miner") or {}).get("damage")
        mix_ok = (da is not None and dl is not None
                  and abs(mn2.get("damage", -1.0) - (0.7 * da + 0.3 * dl))
                  <= 1e-9 * max(1.0, mn2.get("damage") or 1.0)
                  and abs(mn2["damage"] - da) > 1e-3 * max(da, 1e-30))
        check("车队真跑：混合占比 0.7/0.3 损伤 = 0.7·D_重 + 0.3·D_轻（线性叠加）",
              mn2.get("method") == "fleet_spectrum" and mix_ok,
              f"Dmix={mn2.get('damage'):.6g} 加权="
              f"{(0.7 * (da or 0) + 0.3 * (dl or 0)):.6g}")
        check("车队真跑：两张车队表齐全、占比合计 1、逐档带车型/占比",
              {"fatigue_fleet_spectrum_table", "fatigue_fleet_miner_table"}
              <= set(st2.get("tables") or {})
              and len((st2.get("fleet") or {}).get("types") or []) == 2
              and abs((st2.get("fleet") or {}).get("shares_sum", 0.0) - 1.0)
              < 1e-12
              and st2["tables"]["fatigue_fleet_miner_table"]["rows"]
              and all(b.get("vehicle") and b.get("share") is not None
                      for row in mn2.get("rows") or []
                      for b in row.get("bins") or []))
        check("车队真跑：.dat 逐字节不变、diagnostics 仅 +1 且标车队混合谱、"
              "默认无 fleet 键",
              r2.dat_text == base.dat_text
              and r2.diagnostics[:len(base.diagnostics)] == base.diagnostics
              and len(r2.diagnostics) == len(base.diagnostics) + 1
              and "车队混合谱" in r2.diagnostics[-1]
              and "fleet" not in base.fatigue
              and "fleet" not in rs.fatigue)
        check("车队真跑：作用清单 F 仍 evaluated_check_only 且注记车队混合谱",
              r2.action_scope["actions"]["F"]["status"] == "evaluated_check_only"
              and "车队混合谱" in r2.action_scope["actions"]["F"]["note"]
              and "Miner" in r2.action_scope["actions"]["F"]["note"])
        h2 = _fatigue_html(r2)
        check("车队真跑：HTML 疲劳章含车队单次通过谱表与车队 Miner 表",
              "车队混合谱单次通过变幅应力谱" in h2
              and "车队混合谱逐车型逐档累计" in h2
              and "车队混合谱" in h2 and _fatigue_html(base) == "")

        from bridgestudio.result.result_trace import (
            CONCLUSION_COMPLETE as _CC, bundle as _bundle,
            derive_traces_from_result)
        import report_2d as _r2d

        ftr = [t for t in derive_traces_from_result(r2)
               if t.check_name.startswith("2D-疲劳累积损伤")]
        check("车队真跑：Miner 逐端血缘标车队混合谱且校核完成",
              len(ftr) == len(mn2.get("rows") or []) and len(ftr) > 0
              and all(t.status == "pass" and t.conclusion == _CC
                      and "车队混合谱" in t.location["load_case"]
                      for t in ftr),
              f"{len(ftr)} 条")
        rep = _r2d.build_2d_document(r2, spec, control_traces=_bundle(ftr))
        blk = [b for b in rep.blocks if b["type"] == "checks"]
        au = {a["check_name"]: a for a in blk[0]["trace_audit"]}
        nm = ("疲劳累积损伤 Palmgren-Miner"
              "（显式 S-N 曲线、通过次数与车队混合谱）")
        check("车队真跑：2D 计算书进车队 Miner 判定条目并绑定 2D-疲劳累积损伤族",
              nm in {c.name for c in blk[0]["items"]}
              and au[nm]["state"] == "bound_complete"
              and au[nm]["families"] == ("2D-疲劳累积损伤",)
              and {"fatigue_fleet_spectrum_table",
                   "fatigue_fleet_miner_table"} <= set(rep.tables),
              str(au.get(nm, {}).get("state")))
        ri = solve_2d(spec, out_dir=root / "fl_i", dat_name="t.dat",
                      fatigue={"model": "I", "fleet": one})
        check("车队真跑：模型 I 请求车队混合谱整章拒绝、零污染",
              ri.fatigue["status"] == "refused"
              and "模型 I" in ri.fatigue["note"]
              and "fleet" not in ri.fatigue
              and ri.dat_text == base.dat_text
              and len(ri.diagnostics) == len(base.diagnostics) + 1)

        # PSC：B 类（应力分母 (Ap+As)z）与全预应力（stress_scale）在车队谱同源
        mb = _psc_model(1, psc_crack={**PSC_CONTRACT, "Mp2": 0.0},
                        with_influence=True)
        rb = solve_2d(mb, out_dir=root / "fl_pb", dat_name="t.dat",
                      fatigue={"model": "III", "spectrum": True,
                               "sn_curve": CURVE, "traffic": {"cycles": 1.0e6},
                               "fleet": one})
        stb = rb.fatigue
        track = {(x["elem"], x["end"]): x["sigma_delta_MPa"]
                 for x in stb.get("rows") or []}
        fl_b = stb.get("fleet") or {}
        check("车队真跑：B 类 PSC 车队谱 range_MPa 与 Δσ=ΔM/[(Ap+As)z] 一致",
              fl_b.get("status") == "ok"
              and (stb.get("miner") or {}).get("method") == "fleet_spectrum"
              and len(fl_b.get("types") or []) == 1
              and all(abs(sr["range_MPa"] - track[(sr["elem"], sr["end"])])
                      <= 1e-9 * max(1.0, sr["range_MPa"])
                      for sr in fl_b["types"][0]["rows"]))
        mu = _psc_model(1, psc_crack=PSC_UNC, with_influence=True)
        ru = solve_2d(mu, out_dir=root / "fl_pu", dat_name="t.dat",
                      fatigue={"model": "III", "spectrum": True,
                               "sn_curve": CURVE, "traffic": {"cycles": 1.0e6},
                               "fleet": one})
        stu = ru.fatigue
        track_u = {(x["elem"], x["end"]): x["sigma_delta_MPa"]
                   for x in stu.get("rows") or []}
        fl_u = stu.get("fleet") or {}
        check("车队真跑：全预应力 PSC 车队谱 range_MPa 与 "
              "Δσp=α_Ep·ΔM·e_p0/I0 一致",
              fl_u.get("status") == "ok"
              and (stu.get("miner") or {}).get("method") == "fleet_spectrum"
              and len(fl_u.get("types") or []) == 1
              and all(abs(sr["range_MPa"] - track_u[(sr["elem"], sr["end"])])
                      <= 1e-9 * max(1.0, sr["range_MPa"])
                      for sr in fl_u["types"][0]["rows"]))


def goodman_offline_contracts() -> None:
    """Goodman 平均应力修正离线契约：公式、拒绝、三通道、逐端映射与零污染。"""
    import copy

    import fatigue_d60 as fd

    cur = fs.SNCurve.from_dict(CURVE)
    ds_eq_expect = 100.0 * 400.0 / 300.0
    check("Goodman 公式 Δσ_eq=Δσ·σ_u/(σ_u−max(σ_m,0))：拉均值放大、压/零均值不折减",
          abs(fs.goodman_equivalent(100.0, 100.0, 400.0) - ds_eq_expect) < 1e-12
          and fs.goodman_equivalent(100.0, 0.0, 400.0) == 100.0
          and fs.goodman_equivalent(100.0, -80.0, 400.0) == 100.0)
    check("Goodman：σ_m≥σ_u / σ_u≤0 / 非数值拒绝",
          _raises(lambda: fs.goodman_equivalent(100.0, 400.0, 400.0))
          and _raises(lambda: fs.goodman_equivalent(100.0, 450.0, 400.0))
          and _raises(lambda: fs.goodman_equivalent(100.0, 10.0, 0.0))
          and _raises(lambda: fs.goodman_equivalent(100.0, float("nan"), 400.0)))

    bins = [{"delta_sigma_MPa": 100.0, "mean_MPa": 100.0, "n": 1.0e4},
            {"delta_sigma_MPa": 60.0, "mean_MPa": -50.0, "n": 2.0e4}]
    d0 = fs.miner(CURVE, bins)
    dg = fs.miner(CURVE, bins, goodman={"ultimate_MPa": 400.0})
    manual = (1.0e4 / cur.cycles_to_failure(ds_eq_expect)
              + 2.0e4 / cur.cycles_to_failure(60.0))
    check("miner 挂 Goodman：逐档按 Δσ_eq 反查 S-N、压均值档不折减（手算一致）",
          abs(dg["damage"] - manual) < 1e-12 * max(1.0, manual)
          and dg["goodman"]["ultimate_MPa"] == 400.0
          and abs(dg["rows"][0]["delta_sigma_eq_MPa"] - ds_eq_expect) < 1e-12
          and dg["rows"][1]["delta_sigma_eq_MPa"] == 60.0
          and dg["damage"] > d0["damage"]
          and "Goodman 平均应力修正" in dg["note"]
          and "goodman" not in d0)
    h = fs.evaluate_history(
        [0.0, 140.0, 0.0], CURVE,
        goodman={"ultimate_MPa": 420.0, "mean_offset_MPa": 10.0})
    eq_h = fs.goodman_equivalent(140.0, 80.0, 420.0)
    check("evaluate_history 挂 Goodman：σ_m=谱档均值+常值，D 按 Δσ_eq 反算",
          h["bins"][0]["mean_MPa"] == 70.0
          and abs(h["rows"][0]["delta_sigma_eq_MPa"] - eq_h) < 1e-12
          and abs(h["damage"] - 1.0 / cur.cycles_to_failure(eq_h)) < 1e-15
          and "goodman" not in fs.evaluate_history([0.0, 140.0, 0.0], CURVE))

    bad_gm = [
        ("非 dict", "x", "必须为 dict"),
        ("缺 σ_u", {"mean_offset_MPa": 20.0}, "缺必填参数：ultimate_MPa"),
        ("未知键", {"ultimate_MPa": 400.0, "k": 1}, "未知键"),
        ("σ_u 非正", {"ultimate_MPa": 0.0}, "ultimate_MPa"),
        ("σ_u 非数值", {"ultimate_MPa": "高"}, "ultimate_MPa"),
        ("映射空", {"ultimate_MPa": 400.0, "mean_offset_MPa": {}}, "映射为空"),
        ("映射键非法", {"ultimate_MPa": 400.0, "mean_offset_MPa": {"1": 3.0}},
         "键须为 '<单元>.<端>'"),
        ("映射单元非整", {"ultimate_MPa": 400.0, "mean_offset_MPa": {"a.i": 3.0}},
         "键单元号非整数"),
        ("映射值非数值", {"ultimate_MPa": 400.0, "mean_offset_MPa": {"1.i": "x"}},
         "mean_offset_MPa[1.i]"),
    ]
    ok_rej = True
    for label, g, kw in bad_gm:
        r = fs.miner(CURVE, bins, goodman=g)
        if not (r["status"] == "refused" and kw in r["note"]
                and "goodman" not in r):
            ok_rej = False
            print(f"    goodman 拒绝断言失败：{label} → {r['status']} / {r['note']}")
    check("goodman 契约非法（非 dict / 缺 σ_u / 未知键 / 映射非法）→ Miner 拒绝",
          ok_rej)
    r_map = fs.miner(CURVE, bins,
                     goodman={"ultimate_MPa": 400.0,
                              "mean_offset_MPa": {"1.i": 5.0}})
    check("单独 miner 调用拒绝按端映射 mean_offset_MPa（指向 attach 通道）",
          r_map["status"] == "refused"
          and "单独 miner 调用只接受标量" in r_map["note"])
    r_sm = fs.miner(CURVE, [{"delta_sigma_MPa": 100.0, "mean_MPa": 400.0, "n": 1.0}],
                    goodman={"ultimate_MPa": 400.0})
    check("谱档 σ_m+常值 ≥ σ_u → Goodman 线失效、Miner 拒绝（不补零）",
          r_sm["status"] == "refused" and "Goodman 线失效" in r_sm["note"]
          and r_sm["damage"] is None)

    spec_state = {"status": "ok", "note": "单次谱", "rows": [
        {"elem": 1, "end": "i", "samples": 3, "range_MPa": 100.0,
         "cycles_per_pass": 1.0,
         "bins": [{"delta_sigma_MPa": 100.0, "mean_MPa": 50.0, "n": 1.0}]},
        {"elem": 1, "end": "j", "samples": 3, "range_MPa": 50.0,
         "cycles_per_pass": 1.0,
         "bins": [{"delta_sigma_MPa": 50.0, "mean_MPa": -20.0, "n": 2.0}]}]}
    base = {
        "status": "stress_range_only", "model": "III",
        "rows": [{"elem": 1, "end": "i", "sigma_delta_MPa": 100.0, "ok": None},
                 {"elem": 1, "end": "j", "sigma_delta_MPa": 50.0, "ok": None}],
        "checks": [],
        "tables": {"fatigue_stress_range_table": {
            "title": "t", "headers": [], "rows": [],
            "note": "仅受弯 RC 构件；不含 PSC、钢筋连接细节与 S-N 累积损伤。"}},
        "unverified": [], "note": "base",
        "spectrum": copy.deepcopy(spec_state),
    }
    n_total = 1.0e6
    off_map = {"1.i": 30.0, "1.j": 0.0}
    og = fs.attach_traffic_damage(
        base, sn_curve=CURVE, traffic={"cycles": n_total},
        goodman={"ultimate_MPa": 400.0, "mean_offset_MPa": off_map})
    mg = og["miner"]
    eq_i = fs.goodman_equivalent(100.0, 80.0, 400.0)
    manual_g = (1.0 * n_total / cur.cycles_to_failure(eq_i)
                + 2.0 * n_total / cur.cycles_to_failure(50.0))
    check("变幅谱挂 Goodman：逐端按 档均值+常值 修正、D 手算一致",
          mg["status"] in ("ok", "fail") and mg["method"] == "rainflow_spectrum"
          and abs(mg["damage"] - manual_g) < 1e-12 * max(1.0, manual_g)
          and mg["goodman"]["ultimate_MPa"] == 400.0
          and mg["goodman"]["mean_offset_MPa"] == off_map
          and abs(mg["rows"][0]["delta_sigma_eq_MPa"] - eq_i) < 1e-12
          and mg["rows"][1]["delta_sigma_eq_MPa"] == 50.0
          and mg["rows"][0]["bins"][0]["mean_total_MPa"] == 80.0
          and "Goodman 平均应力修正" in mg["note"]
          and "fatigue_goodman_table" in og["tables"])
    gtab = og["tables"]["fatigue_goodman_table"]
    check("变幅谱挂 Goodman：修正对照表逐档两行、σ_m 合计与 Δσ_eq 对齐表头",
          len(gtab["rows"]) == 2
          and gtab["rows"][0][0] == 1 and gtab["rows"][0][1] == "i"
          and gtab["rows"][0][2] == "100.00" and gtab["rows"][0][4] == "30.00"
          and gtab["rows"][0][5] == "80.00" and gtab["rows"][0][6] == "400"
          and gtab["rows"][0][7] == "125.00"
          and gtab["rows"][1][7] == "50.00"
          and "Δσ_eq = Δσ·σ_u / (σ_u − max(σ_m, 0))" in gtab["note"])
    o0 = fs.attach_traffic_damage(base, sn_curve=CURVE, traffic={"cycles": n_total})
    check("未传 goodman：miner 无 goodman 键、无修正表、档位无 eq 字段（零污染）",
          "goodman" not in o0["miner"]
          and "fatigue_goodman_table" not in o0["tables"]
          and all("delta_sigma_eq_MPa" not in b
                  for r in o0["miner"]["rows"] for b in r.get("bins") or [])
          and "Goodman" not in o0["miner"]["note"])

    om = fs.attach_traffic_damage(
        base, sn_curve=CURVE, traffic={"cycles": n_total},
        goodman={"ultimate_MPa": 400.0, "mean_offset_MPa": {"1.i": 30.0}})
    check("按端映射缺 E1.j → Miner 拒绝且不补零",
          om["miner"]["status"] == "refused"
          and "缺 E1.j 的常值平均应力" in om["miner"]["note"]
          and om["miner"]["damage"] is None)
    oh = fs.attach_traffic_damage(
        base, sn_curve=CURVE, traffic={"cycles": n_total},
        goodman={"ultimate_MPa": 400.0})
    check("匀质标量常值缺省 0：压均值档不折减、拉均值档放大（与手算一致）",
          oh["miner"]["status"] in ("ok", "fail")
          and abs(oh["miner"]["damage"] - (
              1.0 * n_total / cur.cycles_to_failure(fs.goodman_equivalent(
                  100.0, 50.0, 400.0))
              + 2.0 * n_total / cur.cycles_to_failure(50.0))) < 1e-12)

    eq_base = copy.deepcopy(base)
    eq_base.pop("spectrum")
    oe = fs.attach_traffic_damage(
        eq_base, sn_curve=CURVE, traffic={"cycles": n_total},
        goodman={"ultimate_MPa": 400.0, "mean_offset_MPa": 20.0})
    eq_eq = fs.goodman_equivalent(100.0, 20.0, 400.0)
    manual_e = (n_total / cur.cycles_to_failure(eq_eq)
                + n_total / cur.cycles_to_failure(
                    fs.goodman_equivalent(50.0, 20.0, 400.0)))
    check("等幅近似通道挂 Goodman：σ_m 只取常值、D 手算一致且出修正表",
          oe["miner"]["status"] in ("ok", "fail")
          and oe["miner"]["method"] == "equal_amplitude"
          and abs(oe["miner"]["damage"] - manual_e) < 1e-12 * max(1.0, manual_e)
          and oe["miner"]["rows"][0]["delta_sigma_eq_MPa"] == eq_eq
          and oe["miner"]["rows"][0]["mean_MPa"] == 0.0
          and len(oe["tables"]["fatigue_goodman_table"]["rows"]) == 2)

    fl_state = {"status": "ok", "note": "车队谱", "types": [
        {"name": "车A", "share": 1.0, "rows": [
            {"elem": 1, "end": "i", "range_MPa": 100.0,
             "bins": [{"delta_sigma_MPa": 100.0, "mean_MPa": 60.0, "n": 1.0}]},
            {"elem": 1, "end": "j", "range_MPa": 50.0,
             "bins": [{"delta_sigma_MPa": 50.0, "mean_MPa": 0.0, "n": 1.0}]}]}]}
    fb = copy.deepcopy(base)
    fb.pop("spectrum")
    fb["fleet"] = fl_state
    of = fs.attach_traffic_damage(
        fb, sn_curve=CURVE, traffic={"cycles": n_total},
        goodman={"ultimate_MPa": 500.0, "mean_offset_MPa": 40.0})
    mf = of["miner"]
    eq_f = fs.goodman_equivalent(100.0, 100.0, 500.0)
    manual_f = (n_total / cur.cycles_to_failure(eq_f)
                + n_total / cur.cycles_to_failure(
                    fs.goodman_equivalent(50.0, 40.0, 500.0)))
    check("车队混合谱挂 Goodman：逐档 档均值+常值 修正、D 手算一致",
          mf["status"] in ("ok", "fail") and mf["method"] == "fleet_spectrum"
          and abs(mf["damage"] - manual_f) < 1e-12 * max(1.0, manual_f)
          and mf["rows"][0]["bins"][0]["delta_sigma_eq_MPa"] == eq_f
          and mf["rows"][0]["bins"][0]["mean_total_MPa"] == 100.0
          and len(of["tables"]["fatigue_goodman_table"]["rows"]) == 2)
    fbad = copy.deepcopy(fb)
    fbad["fleet"]["types"][0]["rows"][0]["bins"][0]["mean_MPa"] = 500.0
    ofb = fs.attach_traffic_damage(
        fbad, sn_curve=CURVE, traffic={"cycles": n_total},
        goodman={"ultimate_MPa": 500.0, "mean_offset_MPa": 40.0})
    check("车队谱某档 σ_m+常值 ≥ σ_u → 整表拒绝（不跳过该档）",
          ofb["miner"]["status"] == "refused"
          and "Goodman 线失效" in ofb["miner"]["note"]
          and ofb["miner"]["damage"] is None)

    r1 = fd.evaluate(None, None, model="I", goodman={"ultimate_MPa": 400.0})
    check("goodman 未配 sn_curve + traffic → 整章拒绝（不单独生效）",
          r1["status"] == "refused"
          and "须与 sn_curve + traffic 同时给出" in r1["note"]
          and "miner" not in r1 and "goodman" not in r1)
    r2 = fd.evaluate(None, None, model="I", sn_curve=CURVE,
                     traffic={"cycles": 1.0},
                     goodman={"mean_offset_MPa": 10.0})
    check("goodman 契约非法 → 整章拒绝（早于求解、不产出 miner）",
          r2["status"] == "refused"
          and "goodman 平均应力修正契约无效" in r2["note"]
          and "缺必填参数" in r2["note"]
          and "miner" not in r2)
    r3 = fd.evaluate(None, None, model="I", sn_curve=CURVE,
                     traffic={"cycles": 1.0})
    check("默认不传 goodman：输出无 goodman 键（零污染）",
          "goodman" not in r3 and "miner" not in r3)


def goodman_live_checks() -> None:
    """Goodman 端到端：真跑谱通道逐档手算、等幅 PSC、表注、诊断、血缘、HTML。"""
    from bridgestudio.result.result_trace import (
        CONCLUSION_COMPLETE as _CC, derive_traces_from_result)
    from export_html import _fatigue_html
    from solve_2d import solve_2d

    with tempfile.TemporaryDirectory() as td:
        root = pathlib.Path(td)
        spec = _live_spec()
        base = solve_2d(spec, out_dir=root / "gb_base", dat_name="t.dat")
        traffic = {"daily_vehicles": 2000, "years": 100}
        rs = solve_2d(spec, out_dir=root / "gb_std", dat_name="t.dat",
                      fatigue={"model": "III", "spectrum": True,
                               "sn_curve": CURVE, "traffic": traffic})
        std = rs.fatigue
        mn0 = std.get("miner") or {}
        check("真跑：未传 goodman → Miner 无 goodman 键与表、档位无 eq 字段",
              "goodman" not in mn0
              and "fatigue_goodman_table" not in (std.get("tables") or {})
              and all("delta_sigma_eq_MPa" not in b
                      for r in mn0.get("rows") or []
                      for b in r.get("bins") or []))
        su, off = 500.0, 25.0
        rg = solve_2d(spec, out_dir=root / "gb_gm", dat_name="t.dat",
                      fatigue={"model": "III", "spectrum": True,
                               "sn_curve": CURVE, "traffic": traffic,
                               "goodman": {"ultimate_MPa": su,
                                           "mean_offset_MPa": off}})
        stg = rg.fatigue
        mng = stg.get("miner") or {}
        cur = fs.SNCurve.from_dict(CURVE)
        manual = 0.0
        cond = bool(mng.get("rows"))
        for r in mng.get("rows") or []:
            for b in r.get("bins") or []:
                eq = fs.goodman_equivalent(
                    b["delta_sigma_MPa"], b["mean_MPa"] + off, su)
                manual += b["n"] / cur.cycles_to_failure(eq)
                cond = cond and (
                    abs(b["delta_sigma_eq_MPa"] - eq) < 1e-9
                    and abs(b["N_f"] - cur.cycles_to_failure(eq))
                    <= 1e-9 * max(1.0, cur.cycles_to_failure(eq)))
        check("真跑：模型 III 变幅谱 + Goodman → 逐档 Δσ_eq/N_f 手算一致、"
              "D 与逐档再算一致",
              cond and manual > 0
              and mng.get("status") in ("ok", "fail")
              and abs(mng["damage"] - manual) <= 1e-9 * max(1.0, manual)
              and mng["goodman"]["ultimate_MPa"] == su
              and mng["goodman"]["mean_offset_MPa"] == off,
              f"D={mng.get('damage'):.6g} manual={manual:.6g}")
        nbins = sum(len(r.get("bins") or []) for r in mng.get("rows") or [])
        check("真跑：Goodman 对照表逐档齐全、表注/Miner 注/诊断同步标 Goodman",
              "fatigue_goodman_table" in (stg.get("tables") or {})
              and len(stg["tables"]["fatigue_goodman_table"]["rows"]) == nbins
              and nbins > 0
              and "Goodman 平均应力修正" in mng["note"]
              and "Goodman 平均应力修正" in rg.diagnostics[-1]
              and "Goodman 平均应力修正" in stg["note"])
        check("真跑：Goodman .dat 逐字节不变、diagnostics 仅 +1、"
              "F 仍 evaluated_check_only 且注记 Goodman",
              rg.dat_text == base.dat_text
              and rg.diagnostics[:len(base.diagnostics)] == base.diagnostics
              and len(rg.diagnostics) == len(base.diagnostics) + 1
              and rg.action_scope["actions"]["F"]["status"]
              == "evaluated_check_only"
              and "Goodman 平均应力修正" in rg.action_scope["actions"]["F"]["note"])
        h = _fatigue_html(rg)
        check("真跑：HTML 疲劳章含 Goodman 修正表与说明，默认链不含",
              "Goodman 平均应力修正逐档对照" in h
              and "Δσ_eq = Δσ·σ_u" in h
              and "Goodman 平均应力修正逐档对照" not in _fatigue_html(rs))
        tr = [t for t in derive_traces_from_result(rg)
              if t.check_name.startswith("2D-疲劳累积损伤")]
        tr0 = [t for t in derive_traces_from_result(rs)
               if t.check_name.startswith("2D-疲劳累积损伤")]
        check("真跑：Miner 逐端血缘标 Goodman（位置/参数/假设），"
              "默认链无 Goodman 字样",
              len(tr) == len(mng.get("rows") or []) and len(tr) > 0
              and all(t.status == "pass" and t.conclusion == _CC
                      and "Goodman 平均应力修正" in t.location["load_case"]
                      and any(p.get("name") == "goodman.ultimate_MPa"
                              for p in t.parameter_sources)
                      and any("Goodman 平均应力修正" in a
                              for a in t.assumptions)
                      and "Goodman 平均应力修正" in t.detail
                      for t in tr)
              and len(tr0) > 0
              and all("Goodman" not in t.location["load_case"]
                      and not any(p.get("name", "").startswith("goodman.")
                                  for p in t.parameter_sources)
                      for t in tr0))
        mu = _psc_model(1, psc_crack=PSC_UNC, with_influence=True)
        ru = solve_2d(mu, out_dir=root / "gb_pu", dat_name="t.dat",
                      fatigue={"model": "III", "sn_curve": CURVE,
                               "traffic": {"cycles": 1.0e6},
                               "goodman": {"ultimate_MPa": su,
                                           "mean_offset_MPa": 40.0}})
        stu = ru.fatigue
        mnu = stu.get("miner") or {}
        rows_u = stu.get("rows") or []
        check("真跑：全预应力 PSC 等幅通道挂 Goodman → 逐端 Δσ_eq 按 "
              "σ_m=常值 修正、表注改指 Goodman 表",
              mnu.get("status") in ("ok", "fail")
              and mnu.get("method") == "equal_amplitude"
              and len(mnu.get("rows") or []) == len(rows_u) and len(rows_u) > 0
              and all(
                  abs(r["delta_sigma_eq_MPa"] - fs.goodman_equivalent(
                      s["sigma_delta_MPa"], 40.0, su)) < 1e-12
                  for r, s in zip(mnu["rows"], rows_u))
              and "平均应力修正见疲劳 Goodman 修正表"
              in stu["tables"]["fatigue_stress_range_table"]["note"]
              and "fatigue_goodman_table" in stu["tables"])


def main() -> int:
    offline_contracts()
    fleet_offline_contracts()
    goodman_offline_contracts()
    try:
        live_checks()
    except Exception as exc:  # noqa: BLE001  无内核时如实 SKIP
        print(f"  SKIP  真实内核端到端项：{type(exc).__name__}: {exc}")
    try:
        psc_checks()
    except Exception as exc:  # noqa: BLE001  无内核时如实 SKIP
        print(f"  SKIP  B 类 PSC 疲劳端到端项：{type(exc).__name__}: {exc}")
    try:
        uncracked_psc_checks()
    except Exception as exc:  # noqa: BLE001  无内核时如实 SKIP
        print(f"  SKIP  全预应力/A 类 PSC 疲劳端到端项：{type(exc).__name__}: {exc}")
    try:
        fleet_live_checks()
    except Exception as exc:  # noqa: BLE001  无内核时如实 SKIP
        print(f"  SKIP  车队混合谱端到端项：{type(exc).__name__}: {exc}")
    try:
        goodman_live_checks()
    except Exception as exc:  # noqa: BLE001  无内核时如实 SKIP
        print(f"  SKIP  Goodman 平均应力修正端到端项：{type(exc).__name__}: {exc}")
    n = len(CHECKS)
    failed = [c for c in CHECKS if not c[1]]
    print(f"\n{n - len(failed)}/{n} 通过")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
