#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""JTG 3362-2018 §6.3.1 / §6.3.2 正截面抗裂验算守卫。

覆盖：全预应力（预制 0.85 / 分段浇筑 0.80）、A 类（频遇 0.7 f_tk / 准永久 0）
与 B 类（§6.3.1 第 1 款 3) 结构自重作用下受拉边缘不消压 σ_G1 − σ_pc ≤ 0）
公式逐项复算、并发状态逐状态包络、边界等号容差、拒绝分支（缺 psc_crack /
e_p0_mm / crack_class / fabrication / 截面模量 / 材料类别 / 等级、B 类缺结构
自重单独状态、A 类缺准永久状态、Np0≤0）、无预应力不适用；仅结构自重单独
状态模块（阶段拒绝、gravity=0 拒绝、克隆清空口径）；有内核时真跑 PSC 连续梁
端到端（全预应力、A 类与 B 类自重不消压判定、`.dat` 逐字节不变、diagnostics
仅 +1、HTML / 四出口计算书章与校核章、B-8 逐端血缘与审计绑定）。
"""
from __future__ import annotations

import json
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from bridge_spec import (BridgeSpec, NodalLoadDef, PrestressLoss2D,  # noqa: E402
                        Prestress2D, RebarSpec2D, SelfWeightDef, Stage2D)
from load_combination import EffectState  # noqa: E402
import crack_resistance_3362 as cr  # noqa: E402

N = 0


def check(name: str, cond: bool) -> None:
    global N
    N += 1
    print(f"  {'PASS' if cond else 'FAIL'}  {name}")
    if not cond:
        raise AssertionError(name)


# CB01 模型：A = 0.72 m²、WT = WB = 0.144 m³
A_MM2 = 0.72e6
W_MM3 = 0.144e9


def _rebar(psc) -> RebarSpec2D:
    return RebarSpec2D(
        h=1000.0, b=300.0, As=3000.0, bf=0.0, hf=0.0, as_=60.0,
        Asp=0.0, asp=40.0, Asv=200.0, sv=150.0,
        grade_rebar="HRB400", grade_stirrup="HRB400",
        Asp_given=True, bar_diameter=20.0, cover=30.0,
        rebar_surface="ribbed", exposure_class="I", member_type="beam",
        psc_crack=psc)


def _spec(psc, *, grade: str = "C40", concrete: bool = True,
          prestress: bool = True, wt: float | None = 0.144):
    m = json.loads((ROOT / "cases" / "CB01_two_span_continuous_beam"
                    / "cb01_2span.model.json").read_text(encoding="utf-8"))
    spec = BridgeSpec.model_validate(m)
    spec.materials[0].grade = grade
    if concrete:
        spec.materials[0].kind = "concrete"
    if prestress:
        spec.prestresses = [Prestress2D(id=1, elems=[1], P=1e6)]
    if wt is not None:
        spec.elem_types[0].WT = wt
        spec.elem_types[0].WB = wt
    spec.elem_types[0].rebar = _rebar(psc)
    return spec


class _FakeRes:
    """只给并发状态，隔离内核验证公式本身。mf / mq 单位 kN·m（标量或列表）。"""

    def __init__(self, mf, mq=None):
        self.ms = list(mf) if isinstance(mf, (list, tuple)) else [mf]
        self.mq = (None if mq is None else
                   (list(mq) if isinstance(mq, (list, tuple)) else [mq]))
        self.final_beam = {(1, "i"): {"N": 0.0, "My": self.ms[0] * 1e3, "Vz": 0.0}}
        self.concurrent_combos = {"status": "ok"}

    def concurrent_section_states(self, key, rule):
        vals = (self.ms if rule == "frequent"
                else self.mq if rule == "quasi" else None)
        if not vals:
            return []
        return [EffectState(f"S{i}", {"N": 0.0, "My": v * 1e3, "Vz": 0.0})
                for i, v in enumerate(vals)]


NP0 = 4.0e6
E0 = 100.0
FULL = {"Np0": NP0, "e_p0_mm": E0, "crack_class": "full",
        "fabrication": "precast"}
FULL_SEG = {**FULL, "fabrication": "segmental"}
ACLASS = {"Np0": NP0, "e_p0_mm": E0, "crack_class": "A"}
B_CLASS = {"Np0": NP0, "e_p0_mm": E0, "crack_class": "B"}


def offline_contracts() -> None:
    print("[1] 全预应力（预制 0.85）公式逐项复算")
    spc_bot = NP0 / A_MM2 + NP0 * E0 / W_MM3
    spc_top = NP0 / A_MM2 - NP0 * E0 / W_MM3
    st = cr.evaluate(_FakeRes(800.0), _spec(FULL))
    check("产出 1 条梁端行 + 1 条判定，状态 ok",
          st["status"] == "ok" and len(st["rows"]) == 1
          and len(st["checks"]) == 1 and st["checks"][0]["status"] == "ok")
    r = st["rows"][0]
    check("σ_pc 下缘 = Np0/A + Np0·e_p0/W、上缘 = Np0/A − Np0·e_p0/W",
          abs(r["sigma_pc_bot_MPa"] - spc_bot) < 1e-9
          and abs(r["sigma_pc_top_MPa"] - spc_top) < 1e-9)
    check("σ_st = M_s/W（下缘受拉；上缘受压取 0）",
          abs(r["sigma_st_bot_MPa"] - 800e6 / W_MM3) < 1e-9
          and r["sigma_st_top_MPa"] == 0.0)
    ctrl = max(800e6 / W_MM3 - 0.85 * spc_bot, 0.0 - 0.85 * spc_top)
    check("控制值 = max(σ_st − 0.85σ_pc) 与手算一致、限值 0",
          abs(r["ctrl_freq_MPa"] - ctrl) < 1e-9
          and r["limit_freq_MPa"] == 0.0 and r["k_pc"] == 0.85
          and r["ok"] is True)
    check("basis 指到式(6.3.1-1)", "6.3.1-1" in r["basis"])
    check("说明含预制 0.85 与控制边", "预制 0.85" in st["checks"][0]["detail"]
          and "σst−0.85σpc" in st["checks"][0]["detail"])
    check("σ_lt / 准永久列为 None（全预应力只验频遇）",
          r["sigma_lt_top_MPa"] is None and r["ctrl_quasi_MPa"] is None)

    print("[2] 全预应力分段浇筑 0.80 与预制 0.85 的分界")
    st_s = cr.evaluate(_FakeRes(800.0), _spec(FULL_SEG))
    rs = st_s["rows"][0]
    ctrl_s = max(800e6 / W_MM3 - 0.80 * spc_bot, 0.0 - 0.80 * spc_top)
    check("k_pc = 0.80 且控制值按 0.80 重算一致",
          rs["k_pc"] == 0.80 and abs(rs["ctrl_freq_MPa"] - ctrl_s) < 1e-9
          and "6.3.1-2" in rs["basis"])
    # Ms = 993.6 kN·m：σ_bot = 6.9 MPa 落在 0.80·σpc 与 0.85·σpc 之间
    st_mid_p = cr.evaluate(_FakeRes(993.6), _spec(FULL))
    st_mid_s = cr.evaluate(_FakeRes(993.6), _spec(FULL_SEG))
    check("同一内力下预制 0.85 满足、分段浇筑 0.80 不满足（工艺差异真实生效）",
          st_mid_p["rows"][0]["ok"] is True
          and st_mid_s["rows"][0]["ok"] is False
          and st_mid_p["checks"][0]["status"] == "ok"
          and st_mid_s["checks"][0]["status"] == "fail")

    print("[3] A 类：频遇 0.7 f_tk 与准永久 ≤ 0")
    st_a = cr.evaluate(_FakeRes(1000.0, 1500.0), _spec(ACLASS))
    ra = st_a["rows"][0]
    check("A 类限值：频遇 0.7·f_tk(C40)=1.68 MPa、准永久 0",
          abs(ra["limit_freq_MPa"] - 1.68) < 1e-12
          and ra["limit_quasi_MPa"] == 0.0 and ra["k_pc"] == 1.0)
    cf = max(1000e6 / W_MM3 - spc_bot, 0.0 - spc_top)
    cq = max(1500e6 / W_MM3 - spc_bot, 0.0 - spc_top)
    check("频遇/准永久控制值逐项复算一致且两条判据分开记录",
          abs(ra["ctrl_freq_MPa"] - cf) < 1e-9
          and abs(ra["ctrl_quasi_MPa"] - cq) < 1e-9
          and abs(ra["sigma_lt_bot_MPa"] - 1500e6 / W_MM3) < 1e-9)
    check("准永久超限 → 行与判定均不满足，并在说明里写出 > 0",
          ra["ok"] is False and st_a["checks"][0]["status"] == "fail"
          and "准永久" in st_a["checks"][0]["detail"]
          and "A 类" in st_a["checks"][0]["name"])
    # 内控：频遇 6.94−8.33 < 1.68 通过；把准永久降下来即通过
    st_a_ok = cr.evaluate(_FakeRes(1000.0, 1000.0), _spec(ACLASS))
    check("准永久降到 σ_pc 以内即满足（两条判据同时成立）",
          st_a_ok["rows"][0]["ok"] is True
          and st_a_ok["checks"][0]["status"] == "ok"
          and "6.3.1-3" in st_a_ok["rows"][0]["basis"])
    # 频遇超限：Ms = 1700 → σ_bot ≈ 11.806，减 σ_pc 6.25 → 5.556 > 1.68
    st_a_f = cr.evaluate(_FakeRes(1700.0, 1000.0), _spec(ACLASS))
    check("频遇超 0.7 f_tk → 不满足（准永久仍满足也不放行）",
          st_a_f["rows"][0]["ok"] is False
          and st_a_f["rows"][0]["ctrl_freq_MPa"] > 1.68
          and st_a_f["rows"][0]["ctrl_quasi_MPa"] <= 0.0)

    print("[4] 并发状态逐状态包络（保留弯矩符号分上下缘）")
    st_env = cr.evaluate(_FakeRes([300.0, -500.0, 100.0]), _spec(FULL))
    re_ = st_env["rows"][0]
    check("下缘拉应力取正弯矩包络、上缘取负弯矩包络",
          abs(re_["sigma_st_bot_MPa"] - 300e6 / W_MM3) < 1e-9
          and abs(re_["sigma_st_top_MPa"] - 500e6 / W_MM3) < 1e-9)
    r_a_env = cr.evaluate(_FakeRes([300.0, -500.0], [-200.0, 400.0]),
                          _spec(ACLASS))["rows"][0]
    check("A 类准永久同样逐状态下上缘包络",
          abs(r_a_env["sigma_lt_top_MPa"] - 200e6 / W_MM3) < 1e-9
          and abs(r_a_env["sigma_lt_bot_MPa"] - 400e6 / W_MM3) < 1e-9)

    print("[5] 边界等号（σ_st − 0.85σ_pc = 0 判满足）")
    np0_eq = (800e6 / W_MM3) * A_MM2 / 0.85          # e_p0 = 0 时恰为等号
    st_eq = cr.evaluate(_FakeRes(800.0), _spec(
        {**FULL, "Np0": np0_eq, "e_p0_mm": 0.0}))
    check("控制值在 1e-9 容差内 = 0 → 判满足",
          abs(st_eq["rows"][0]["ctrl_freq_MPa"]) < 1e-9
          and st_eq["rows"][0]["ok"] is True
          and st_eq["checks"][0]["status"] == "ok")

    print("[6] 缺参与不使用情形：整章拒绝，不补零")
    cases = [
        ("缺 psc_crack 契约", _spec(None), "psc_crack"),
        ("缺 e_p0_mm", _spec({k: v for k, v in ACLASS.items()
                              if k != "e_p0_mm"}), "e_p0_mm"),
        ("缺 crack_class", _spec({"Np0": NP0, "e_p0_mm": E0}), "crack_class"),
        ("未知 crack_class", _spec({**ACLASS, "crack_class": "C"}), "crack_class"),
        ("全预应力缺 fabrication", _spec(
            {"Np0": NP0, "e_p0_mm": E0, "crack_class": "full"}), "fabrication"),
        ("B 类缺结构自重单独状态（不按 A 类算）", _spec(
            {**ACLASS, "crack_class": "B"}), "结构自重单独状态"),
        ("Np0 ≤ 0", _spec({**ACLASS, "Np0": 0.0}), "Np0"),
        ("缺截面模量 WT/WB", _spec(ACLASS, wt=0.0), "WT、WB"),
        ("材料未声明 concrete", _spec(ACLASS, concrete=False), "kind='concrete'"),
        ("混凝土等级未登记", _spec(ACLASS, grade="C999"), "未登记"),
    ]
    for label, spec_i, needle in cases:
        st_i = cr.evaluate(_FakeRes(800.0, 400.0), spec_i)
        check(f"{label} → refused 且中文原因含「{needle}」",
              st_i["status"] == "refused" and needle in st_i["note"]
              and not st_i["checks"])
    st_noq = cr.evaluate(_FakeRes(800.0, None), _spec(ACLASS))
    check("A 类缺准永久并发状态 → refused（不按频遇代替准永久）",
          st_noq["status"] == "refused" and "准永久" in st_noq["note"])
    st_nopre = cr.evaluate(_FakeRes(800.0), _spec(ACLASS, prestress=False))
    check("模型无预应力束 → not_applicable（§6.3 只适用预应力构件）",
          st_nopre["status"] == "not_applicable"
          and "预应力" in st_nopre["note"])

    print("[6b] B 类结构自重下受拉边缘不消压（§6.3.1 第 1 款 3)）")

    def _sw(m_kNm, eid=1, end="i"):
        return {"status": "ok", "source": "test", "reason": "",
                "rows": [{"elem": eid, "end": end, "M_Nm": m_kNm * 1e3}]}

    st_w = cr.evaluate(_FakeRes(800.0, 400.0), _spec(B_CLASS),
                       self_weight=_sw(1000.0))
    check("B 类产出 1 行 + 1 条判定（不按 A 类两条判据）",
          st_w["status"] == "ok" and len(st_w["rows"]) == 1
          and len(st_w["checks"]) == 1
          and "B 类" in st_w["checks"][0]["name"]
          and "不得消压" in st_w["checks"][0]["name"])
    rb_w = st_w["rows"][0]
    sg1 = 1000e6 / W_MM3
    ctrl_w = max(sg1 - spc_bot, 0.0 - spc_top)
    check("σ_G1=M_G1/W、控制值 σ_G1−σ_pc 与手算一致、限值 0",
          abs(rb_w["M_G1_kNm"] - 1000.0) < 1e-9
          and abs(rb_w["sigma_g1_bot_MPa"] - sg1) < 1e-9
          and rb_w["sigma_g1_top_MPa"] == 0.0
          and abs(rb_w["ctrl_g1_MPa"] - ctrl_w) < 1e-9
          and rb_w["limit_g1_MPa"] == 0.0
          and rb_w["ctrl_g1_edge"] == "下缘" and rb_w["ok"] is True)
    check("B 类 basis 指到 §6.3.1 第 1 款 3)，detail 含结构自重与控制值",
          "6.3.1 第 1 款 3" in rb_w["basis"]
          and "结构自重" in st_w["checks"][0]["detail"]
          and "B 类" in st_w["checks"][0]["detail"])
    check("B 类表只有 b_decompression_table（11 列），无 A/全预应力表",
          set(st_w["tables"]) == {"b_decompression_table"}
          and len(st_w["tables"]["b_decompression_table"]["headers"]) == 11
          and st_w["tables"]["b_decompression_table"]["rows"][0][-1] == "满足")
    check("B 类不消费频遇/准永久并发状态（_FakeRes 无准永久也能算）",
          cr.evaluate(_FakeRes(800.0, None), _spec(B_CLASS),
                      self_weight=_sw(1000.0))["status"] == "ok")

    st_bf = cr.evaluate(_FakeRes(800.0, 400.0), _spec(B_CLASS),
                        self_weight=_sw(1300.0))
    check("M_G1 使 σ_G1 超 σ_pc → 行与判定不满足且 detail 写「> 0」",
          st_bf["rows"][0]["ok"] is False
          and st_bf["checks"][0]["status"] == "fail"
          and "> 0" in st_bf["checks"][0]["detail"])
    st_bup = cr.evaluate(_FakeRes(800.0, 400.0), _spec(B_CLASS),
                         self_weight=_sw(-300.0))
    check("负 M_G1 → 控制边转为上缘，σ_G1 = |M|/W_T，按上缘 σ_pc 比较",
          st_bup["rows"][0]["ctrl_g1_edge"] == "上缘"
          and abs(st_bup["rows"][0]["sigma_g1_top_MPa"] - 300e6 / W_MM3) < 1e-9
          and st_bup["rows"][0]["sigma_g1_bot_MPa"] == 0.0
          and st_bup["rows"][0]["ok"] is True)
    m_eq = spc_bot * W_MM3 / 1e6      # kN·m，恰好等号 σ_G1 = σ_pc
    st_beq = cr.evaluate(_FakeRes(800.0, 400.0), _spec(B_CLASS),
                         self_weight=_sw(m_eq))
    st_beq2 = cr.evaluate(_FakeRes(800.0, 400.0), _spec(B_CLASS),
                          self_weight=_sw(m_eq + 0.01))
    check("等号 1e-9 容差：σ_G1 = σ_pc 判满足，略增即不满足",
          st_beq["rows"][0]["ok"] is True
          and abs(st_beq["rows"][0]["ctrl_g1_MPa"]) < 1e-9
          and st_beq2["rows"][0]["ok"] is False)
    st_bnog = cr.evaluate(_FakeRes(800.0, 400.0), _spec(B_CLASS, grade=""),
                          self_weight=_sw(1000.0))
    check("B 类判据限值为 0，不强制混凝土强度等级（grade 空仍可算）",
          st_bnog["status"] == "ok")
    st_bns = cr.evaluate(_FakeRes(800.0, 400.0), _spec(B_CLASS),
                         self_weight={"status": "not_supported",
                                      "reason": "阶段模型…", "rows": []})
    check("B 类 self_weight 非 ok → refused，原因含阶段模型说明",
          st_bns["status"] == "refused"
          and "结构自重单独状态" in st_bns["note"]
          and "阶段模型" in st_bns["note"])
    st_bmiss = cr.evaluate(_FakeRes(800.0, 400.0), _spec(B_CLASS),
                           self_weight=_sw(1000.0, eid=2))
    check("结构自重状态缺该梁端 → refused（不补零弯矩）",
          st_bmiss["status"] == "refused" and "E1.i" in st_bmiss["note"])
    check("has_b_class：B 类模型 True，全预应力/A 类 False",
          cr.has_b_class(_spec(B_CLASS)) is True
          and cr.has_b_class(_spec(FULL)) is False
          and cr.has_b_class(_spec(ACLASS)) is False)

    print("[6c] 仅结构自重单独状态模块（self_weight_state_2d）")
    import self_weight_state_2d as sws
    s_stage = _spec(B_CLASS)
    s_stage.gravity = -9.81
    s_stage.stages = [Stage2D(id=1, activate=[1])]
    st_stage = sws.evaluate(s_stage)
    check("阶段模型 → not_supported（一次落架自重不冒充阶段累计）",
          st_stage["status"] == "not_supported"
          and "阶段" in st_stage["reason"])
    s_nog = _spec(B_CLASS)
    s_nog.gravity = 0.0
    st_nog = sws.evaluate(s_nog)
    check("gravity=0 → not_applicable（无自动自重，*SELF_WEIGHT 不并入）",
          st_nog["status"] == "not_applicable"
          and "gravity=0" in st_nog["reason"])
    s_cls = _spec(B_CLASS)
    s_cls.gravity = -9.81
    s_cls.self_weights = [SelfWeightDef(rule="MASS", value=1000.0)]
    s_cls.nodal_loads = [NodalLoadDef(node=1, value=-1e4)]
    s_cls.prestresses = [Prestress2D(id=1, elems=[1], P=1e6)]
    s_cls.uniform_temperature = 10.0
    keep_dens = s_cls.materials[0].dens
    clone = sws._self_weight_only_spec(s_cls)
    dat = clone.to_dat()
    check("克隆体保留 gravity/材料 DENS，清空 *SELF_WEIGHT/预应力/节点荷载/温度",
          clone.gravity == -9.81
          and clone.materials[0].dens == keep_dens
          and clone.self_weights == [] and clone.nodal_loads == []
          and clone.prestresses == [] and clone.prestress_losses == {}
          and clone.uniform_temperature is None
          and "*GRAVITY" in dat and "*SELF_WEIGHT" not in dat
          and "*PRESTRESS" not in dat)
    check("克隆不修改原模型（deepcopy）",
          len(s_cls.prestresses) == 1 and len(s_cls.self_weights) == 1
          and s_cls.gravity == -9.81)
    st_text = sws.status_text({"status": "not_supported", "reason": "阶段模型…"})
    check("状态文本区分未产出原因",
          "未产出" in st_text and "阶段模型" in st_text)

    print("[7] 表、未验清单与状态文本")
    check("两张表外只有 crack_resistance_table，含 14 列与结论列",
          set(st["tables"]) == {"crack_resistance_table"}
          and len(st["tables"]["crack_resistance_table"]["headers"]) == 14
          and st["tables"]["crack_resistance_table"]["rows"][0][-1] == "满足"
          and "全预应力·precast" in st["tables"]["crack_resistance_table"]["rows"][0][2])
    check("未验清单只列斜截面主拉应力（B 类自重不消压已开展）",
          {u["key"] for u in st["unverified"]} == {"shear_anticrack"}
          and all(u["status"] == "not_supported" for u in st["unverified"]))
    check("状态文本点出 JTG 3362 §6.3 与控制值",
          "JTG 3362 §6.3 正截面抗裂" in cr.status_text(st)
          and "σst" in cr.status_text(st)
          and "整章拒绝" in cr.status_text(st_noq))

    print("[7b] 工作台与 ModelDoc.solve 可达性（第 227 条）")
    import inspect
    md_txt = (ROOT / "model_doc.py").read_text(encoding="utf-8")
    app_txt = (ROOT / "app.py").read_text(encoding="utf-8")
    from model_doc import ModelDoc
    check("ModelDoc.solve 签名含 crack_resistance_2d",
          "crack_resistance_2d" in inspect.signature(ModelDoc.solve).parameters)
    check("ModelDoc.solve 透传 crack_resistance 到 solve_2d",
          "crack_resistance=bool(crack_resistance_2d)," in md_txt)
    check("工作台 checkbox 存在且默认关闭（opt-in 零污染）",
          'value=False, key="anticrack2d_opt"' in app_txt)
    check("工作台把勾选值传给 doc.solve 并存档/失效检测",
          "crack_resistance_2d=_anticrack2d_on," in app_txt
          and '"anticrack2d": _anticrack2d_on,' in app_txt
          and 'bool(_s2d.get("anticrack2d", False)) != _anticrack2d_on' in app_txt)
    check("工作台自动请求清单包含正截面抗裂",
          '(_anticrack2d_on, "正截面抗裂")' in app_txt)
    check("工作台正截面抗裂文案含 B 类自重不消压（不再写未开展）",
          "B 类按 §6.3.1 第 1 款 3)" in app_txt
          and "自重不消压仍未开展" not in app_txt)


def live_checks() -> None:
    from bridgestudio.report import report_2d
    from bridgestudio.report.export_html import _crack_resistance_html
    from bridgestudio.result.result_trace import (
        CONCLUSION_COMPLETE, bundle, derive_traces_from_result)
    from solve_2d import solve_2d

    import tempfile

    spec = _make_live_spec(FULL)
    with tempfile.TemporaryDirectory() as td:
        root = pathlib.Path(td)
        base = solve_2d(spec, out_dir=root / "base", dat_name="t.dat")
        check("默认链 crack_resistance 不请求、HTML 整章空串",
              base.crack_resistance["status"] == "not_requested"
              and _crack_resistance_html(base) == "")
        rep0 = report_2d.build_2d_document(base, spec)
        check("默认链四出口计算书无「正截面抗裂」章（零污染）",
              not any(b.get("type") == "h1" and "抗裂" in str(b.get("text"))
                      for b in rep0.blocks)
              and "crack_resistance_table" not in rep0.tables)

        print("[8] 全预应力真内核端到端（预制 0.85）")
        r0 = solve_2d(spec, out_dir=root / "probe", dat_name="t.dat",
                      crack_resistance=True)
        st0 = r0.crack_resistance
        check("真跑产出 40 个梁端行与 1 条全预应力判定",
              st0["status"] == "ok" and len(st0["rows"]) == 40
              and len(st0["checks"]) == 1
              and "全预应力" in st0["checks"][0]["name"])
        max_st = max(max(x["sigma_st_top_MPa"], x["sigma_st_bot_MPa"])
                     for x in st0["rows"])
        A_mm2 = st0["rows"][0]["A_mm2"]
        check("探针（Np0=4e6，e_p0=100）超限：见证件本身的真跑",
              all(x["ok"] for x in st0["rows"]) is False
              and st0["checks"][0]["status"] == "fail")
        np0_pass = (max_st / 0.85 + 0.05) * A_mm2
        spec.elem_types[0].rebar.psc_crack = {
            **FULL, "Np0": np0_pass, "e_p0_mm": 0.0}
        rp = solve_2d(spec, out_dir=root / "pass", dat_name="t.dat",
                      crack_resistance=True)
        stp = rp.crack_resistance
        ok_rows = stp["rows"]
        manual_ok = all(
            abs(x["ctrl_freq_MPa"] - max(
                x["sigma_st_bot_MPa"] - 0.85 * x["sigma_pc_bot_MPa"],
                x["sigma_st_top_MPa"] - 0.85 * x["sigma_pc_top_MPa"])) < 1e-6
            for x in ok_rows)
        check("提高 Np0 后全预应力全部梁端满足、控制值仍与逐端手算一致",
              stp["status"] == "ok" and stp["checks"][0]["status"] == "ok"
              and all(x["ok"] for x in ok_rows) and manual_ok
              and max(x["ctrl_freq_MPa"] for x in ok_rows) <= 1e-9)
        check("真跑：.dat 逐字节不变、diagnostics 仅追加一行",
              rp.dat_text == base.dat_text
              and rp.diagnostics[:len(base.diagnostics)] == base.diagnostics
              and len(rp.diagnostics) == len(base.diagnostics) + 1
              and "JTG 3362 §6.3 正截面抗裂" in rp.diagnostics[-1])
        html_p = _crack_resistance_html(rp)
        check("HTML：启用后出现正截面抗裂章与表头",
              "正截面抗裂验算（JTG 3362 §6.3.1）" in html_p
              and "σpc上 (MPa)" in html_p and "频遇控制 (MPa)" in html_p)
        rep = report_2d.build_2d_document(rp, spec)
        chk_blocks = [b for b in rep.blocks if b.get("type") == "checks"]
        check("四出口计算书：抗裂表进表集合、判定条目进校核章",
              "crack_resistance_table" in rep.tables
              and any("全预应力混凝土受弯构件正截面抗裂" in c.name
                      for c in chk_blocks[0]["items"])
              and any(b.get("type") == "h1" and "正截面抗裂验算" in
                      str(b.get("text")) for b in rep.blocks))
        # 血缘：逐端 1 条 → 40 条，与校核章绑定完整
        tr = derive_traces_from_result(rp)
        crt = [t for t in tr if t.check_name.startswith("2D-正截面抗裂")]
        check("B-8 血缘：逐端 40 条、全部校核完成、带 σpc/σst 参数来源",
              len(crt) == 40
              and all(t.conclusion == CONCLUSION_COMPLETE for t in crt)
              and all(any(p["name"] == "sigma_pc_bot_MPa"
                          for p in t.parameter_sources) for t in crt)
              and all(t.code_version == "JTG 3362-2018" for t in crt))
        rep_b = report_2d.build_2d_document(rp, spec,
                                            control_traces=bundle(crt))
        blk_b = [b for b in rep_b.blocks if b.get("type") == "checks"][0]
        au = {a["check_name"]: a for a in blk_b["trace_audit"]}
        cname = "全预应力混凝土受弯构件正截面抗裂（JTG 3362 §6.3.1）"
        check("校核章抗裂条目与血缘族绑定为 bound_complete（40/40）",
              cname in au and au[cname]["state"] == "bound_complete"
              and au[cname]["n_traces"] == 40 and au[cname]["n_complete"] == 40)
        # 降低 Np0 看 fail 路径
        spec.elem_types[0].rebar.psc_crack = {
            **FULL, "Np0": np0_pass * 0.5, "e_p0_mm": 0.0}
        rf = solve_2d(spec, out_dir=root / "fail", dat_name="t.dat",
                      crack_resistance=True)
        check("降低 Np0 后超限 → 判定 fail 且 detail 写「> 0」",
              rf.crack_resistance["status"] == "ok"
              and rf.crack_resistance["checks"][0]["status"] == "fail"
              and "> 0" in rf.crack_resistance["checks"][0]["detail"])

        print("[9] A 类真内核端到端（频遇 + 准永久双判据）")
        spec.elem_types[0].rebar.psc_crack = ACLASS
        ra0 = solve_2d(spec, out_dir=root / "aprobe", dat_name="t.dat",
                       crack_resistance=True)
        sa0 = ra0.crack_resistance
        check("A 类真跑：40 行且每行带 σ_lt 与准永久控制值",
              sa0["status"] == "ok" and len(sa0["rows"]) == 40
              and all(x["sigma_lt_bot_MPa"] is not None
                      and x["ctrl_quasi_MPa"] is not None
                      and x["limit_freq_MPa"] > 0.0
                      for x in sa0["rows"])
              and "A 类" in sa0["checks"][0]["name"])
        max_f = max(max(x["sigma_st_top_MPa"], x["sigma_st_bot_MPa"])
                    for x in sa0["rows"])
        max_q = max(max(x["sigma_lt_top_MPa"], x["sigma_lt_bot_MPa"])
                    for x in sa0["rows"])
        np0_a = (max(max_f - 1.68, max_q) + 0.05) * sa0["rows"][0]["A_mm2"]
        spec.elem_types[0].rebar.psc_crack = {
            **ACLASS, "Np0": np0_a, "e_p0_mm": 0.0}
        rap = solve_2d(spec, out_dir=root / "apass", dat_name="t.dat",
                       crack_resistance=True)
        sap = rap.crack_resistance
        check("A 类两条判据都满足 → 判定 ok、逐端 ok",
              sap["status"] == "ok" and sap["checks"][0]["status"] == "ok"
              and all(x["ok"] for x in sap["rows"]))
        tra = [t for t in derive_traces_from_result(rap)
               if t.check_name.startswith("2D-正截面抗裂")]
        check("A 类逐端两条血缘（频遇 + 准永久）共 80 条、均校核完成",
              len(tra) == 80
              and all(t.conclusion == CONCLUSION_COMPLETE for t in tra)
              and any(t.check_name.startswith("2D-正截面抗裂准永久")
                      for t in tra))

        print("[10] B 类真内核端到端（结构自重下受拉边缘不消压）")
        spec_b = _make_live_spec(B_CLASS, gravity=-9.81)
        base_b = solve_2d(spec_b, out_dir=root / "bbase", dat_name="t.dat")
        rb_fail = solve_2d(spec_b, out_dir=root / "bfail", dat_name="t.dat",
                           crack_resistance=True)
        sf = rb_fail.crack_resistance
        check("B 类真跑自动带出自重单独状态，产出 40 行与 1 条 B 类判定",
              sf["status"] == "ok" and len(sf["rows"]) == 40
              and len(sf["checks"]) == 1
              and "B 类" in sf["checks"][0]["name"]
              and "不得消压" in sf["checks"][0]["name"]
              and (sf.get("self_weight") or {}).get("status") == "ok"
              and sf["self_weight"]["rows"] == 40)
        dens = spec_b.materials[0].dens
        area = spec_b.elem_types[0].A
        w = dens * area * abs(spec_b.gravity)
        span_l = 20.0
        # 两跨连续梁（边支座 M=0、中支座 −wL²/8）：
        # M(x) = w(3Lx/8 − x²/2)，跨中最大正弯矩 9wL²/128 在 x=3L/8=7.5m；
        # 单元 5 i 端（节点 5，x=8m）与单元 10 j 端（节点 11，x=L）取闭式值。
        pier_m = -w * span_l * span_l / 8.0 / 1e3          # kN·m
        x8 = 8.0
        at8_m = w * (3.0 * span_l * x8 / 8.0 - x8 * x8 / 2.0) / 1e3
        by_key = {(x["elem"], x["end"]): x for x in sf["rows"]}
        m_pier = by_key[(10, "j")]["M_G1_kNm"]
        m_at8 = by_key[(5, "i")]["M_G1_kNm"]
        check("仅结构自重 M_G1 与两跨连续梁闭式解一致（−wL²/8 与 M(8m)）",
              abs(m_pier - pier_m) <= 1e-3 * abs(pier_m)
              and abs(m_at8 - at8_m) <= 1e-3 * abs(at8_m))
        check("逐端 σ_G1=M_G1/W 手算一致；探针 Np0 下 B 类存在超限、判定 fail",
              all(abs(x["sigma_g1_bot_MPa"]
                      - max(0.0, x["M_G1_kNm"] * 1e6 / x["WB_mm3"])) < 1e-6
                  and abs(x["sigma_g1_top_MPa"]
                          - max(0.0, -x["M_G1_kNm"] * 1e6 / x["WT_mm3"])) < 1e-6
                  for x in sf["rows"])
              and any(not x["ok"] for x in sf["rows"])
              and sf["checks"][0]["status"] == "fail")
        max_g1 = max(max(x["sigma_g1_top_MPa"], x["sigma_g1_bot_MPa"])
                     for x in sf["rows"])
        a_mm2_b = sf["rows"][0]["A_mm2"]
        np0_b = (max_g1 + 0.05) * a_mm2_b
        spec_b.elem_types[0].rebar.psc_crack = {
            **B_CLASS, "Np0": np0_b, "e_p0_mm": 0.0}
        rb = solve_2d(spec_b, out_dir=root / "bpass", dat_name="t.dat",
                      crack_resistance=True)
        sb = rb.crack_resistance
        check("提高 Np0 后 B 类全满足（判定 ok）、控制值仍等于 σ_G1−σ_pc",
              sb["status"] == "ok" and sb["checks"][0]["status"] == "ok"
              and all(x["ok"] for x in sb["rows"])
              and all(abs(x["ctrl_g1_MPa"] - max(
                  x["sigma_g1_bot_MPa"] - x["sigma_pc_bot_MPa"],
                  x["sigma_g1_top_MPa"] - x["sigma_pc_top_MPa"])) < 1e-9
                  for x in sb["rows"]))
        check("B 类真跑：主 .dat 逐字节不变、diagnostics 仅追加一行",
              rb.dat_text == base_b.dat_text
              and rb.diagnostics[:len(base_b.diagnostics)] == base_b.diagnostics
              and len(rb.diagnostics) == len(base_b.diagnostics) + 1
              and "JTG 3362 §6.3 正截面抗裂" in rb.diagnostics[-1])
        check("全预应力/A 类模型不触发自重单独工况（无 self_weight 键）",
              "self_weight" not in stp and "self_weight" not in sap)
        html_b = _crack_resistance_html(rb)
        check("HTML：B 类出现 b_decompression_table 与 σG1/M_G1 表头",
              "B 类预应力混凝土受弯构件结构自重下受拉边缘不消压" in html_b
              and "M_G1 (kN·m)" in html_b and "σG1上 (MPa)" in html_b)
        rep_b2 = report_2d.build_2d_document(rb, spec_b)
        chk_b = [b for b in rep_b2.blocks if b.get("type") == "checks"][0]
        check("四出口：b_decompression_table 进表集合、B 类判定条目进校核章",
              "b_decompression_table" in rep_b2.tables
              and "crack_resistance_table" not in rep_b2.tables
              and any("B 类预应力混凝土受弯构件结构自重下受拉边缘不得消压"
                      in c.name for c in chk_b["items"])
              and any(b.get("type") == "h1" and "正截面抗裂验算" in
                      str(b.get("text")) for b in rep_b2.blocks))
        trb = [t for t in derive_traces_from_result(rb)
               if t.check_name.startswith("2D-正截面抗裂")]
        check("B-8 血缘：逐端 40 条、校核完成、参数含 M_G1/σG1、限值 0",
              len(trb) == 40
              and all(t.conclusion == CONCLUSION_COMPLETE for t in trb)
              and all(any(p["name"] == "M_G1_kNm" for p in t.parameter_sources)
                      and any(p["name"] == "sigma_g1_bot_MPa"
                              for p in t.parameter_sources) for t in trb)
              and all("3)" in t.code_clause for t in trb)
              and all(t.value is not None and t.limit == 0.0
                      for t in trb))
        rep_b3 = report_2d.build_2d_document(rb, spec_b,
                                             control_traces=bundle(trb))
        blk_b3 = [b for b in rep_b3.blocks if b.get("type") == "checks"][0]
        au_b = {a["check_name"]: a for a in blk_b3["trace_audit"]}
        cname_b = ("B 类预应力混凝土受弯构件结构自重下受拉边缘不得消压"
                   "（JTG 3362 §6.3.1）")
        check("校核章 B 类条目与血缘族绑定为 bound_complete（40/40）",
              cname_b in au_b
              and au_b[cname_b]["state"] == "bound_complete"
              and au_b[cname_b]["n_traces"] == 40
              and au_b[cname_b]["n_complete"] == 40)


def _make_live_spec(psc, gravity: float = 0.0):
    """同批 40m 两跨连续梁 + 预应力束 + 损失表 + 影响线（并发状态可算）。

    ``gravity`` 默认 0（与 ``_live_spec`` 一致）；B 类自重不消压用 -9.81。
    """
    from verify_fatigue_sn import _live_spec

    zero = dict(sigma_con=1395e6, Ep=1.95e11, Ec=3.45e10, fpk=1860e6,
                mu=0.0, k=0.0, theta=0.0, x=0.0, delta_l=0.0, l=40.0,
                t1=0.0, t2=0.0, sigma_pc4=0.0, sigma_pc6=0.0,
                psi=0.0, zeta=0.3, eps_cs=0.0, phi=0.0, rho=0.0,
                rho_ps=1.0, post=True, rebar=False)
    spec = _live_spec()
    spec.gravity = gravity
    spec.materials[0].kind = "concrete"
    spec.prestress_losses = {1: PrestressLoss2D(**zero)}
    spec.prestresses = [Prestress2D(id=1, elems=list(range(1, 21)),
                                    P=2.0e6, loss_ref=1)]
    spec.elem_types[0].rebar.psc_crack = dict(psc)
    return spec


def main() -> int:
    offline_contracts()
    from bridgestudio.solve import solve_2d as s2mod

    if not s2mod.static_solver_available():
        print("  SKIP  真实内核端到端项：无 2D 内核")
    else:
        live_checks()
    n = N
    print(f"\n{n}/{n} 正截面抗裂守卫通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
