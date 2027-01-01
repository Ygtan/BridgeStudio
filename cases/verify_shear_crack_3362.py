#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""JTG 3362-2018 §6.3.1 第 2 款 / §6.3.3 斜截面抗裂验算守卫。

覆盖：全预应力（预制 0.6 f_tk / 现场浇筑 0.4 f_tk）与 A/B 类（预制 0.7 /
现场浇筑 0.5）限值分界、σ_tp/σ_cp 闭式复算（含 σ_cx=σ_pc+M_s y0/I0、
τ=V_s S0/(b I0)−τ_bend）、逐频遇并发状态包络（非线性耦合不拆包络）、
等号容差、缺参逐条拒绝、无预应力不适用；有内核时真跑 PSC 连续梁端到端
（逐端手算一致、`.dat` 逐字节不变、diagnostics 仅 +1、HTML / 四出口计算书
章与校核章、B-8 逐端血缘与审计绑定、fail 路径与 A 类限值）。
"""
from __future__ import annotations

import json
import math
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from bridge_spec import BridgeSpec, PrestressLoss2D, Prestress2D, RebarSpec2D  # noqa: E402
from load_combination import EffectState  # noqa: E402
import shear_crack_3362 as sc  # noqa: E402

N = 0


def check(name: str, cond: bool) -> None:
    global N
    N += 1
    print(f"  {'PASS' if cond else 'FAIL'}  {name}")
    if not cond:
        raise AssertionError(name)


A_MM2 = 0.72e6
NP0 = 4.0e6
E0 = 100.0
B_MM = 200.0
S0_MM3 = 1.0e8
I0_MM4 = 2.0e11
Y0 = 400.0
SIG_CY = 2.0
TAU_BEND = 0.0

OBL = {"b_mm": B_MM, "S0_mm3": S0_MM3, "I0_mm4": I0_MM4, "y0_mm": Y0,
       "sigma_cy_MPa": SIG_CY, "tau_bend_MPa": TAU_BEND,
       "site_type": "precast"}
FULL = {"Np0": NP0, "e_p0_mm": E0, "crack_class": "full",
        "oblique": dict(OBL)}
ACLASS = {"Np0": NP0, "e_p0_mm": E0, "crack_class": "A",
          "oblique": dict(OBL)}
BCLASS = {"Np0": NP0, "e_p0_mm": E0, "crack_class": "B",
          "oblique": dict(OBL)}


def _rebar(psc) -> RebarSpec2D:
    return RebarSpec2D(
        h=1000.0, b=300.0, As=3000.0, bf=0.0, hf=0.0, as_=60.0,
        Asp=0.0, asp=40.0, Asv=200.0, sv=150.0,
        grade_rebar="HRB400", grade_stirrup="HRB400",
        Asp_given=True, bar_diameter=20.0, cover=30.0,
        rebar_surface="ribbed", exposure_class="I", member_type="beam",
        psc_crack=psc)


def _spec(psc, *, grade: str = "C40", concrete: bool = True,
          prestress: bool = True, area: float | None = 0.72):
    m = json.loads((ROOT / "cases" / "CB01_two_span_continuous_beam"
                    / "cb01_2span.model.json").read_text(encoding="utf-8"))
    spec = BridgeSpec.model_validate(m)
    spec.materials[0].grade = grade
    if concrete:
        spec.materials[0].kind = "concrete"
    if prestress:
        spec.prestresses = [Prestress2D(id=1, elems=[1], P=1e6)]
    if area is not None:
        spec.elem_types[0].A = area
    spec.elem_types[0].rebar = _rebar(psc)
    return spec


class _FakeRes:
    """只给频遇/准永久并发状态，隔离内核验证式(6.3.3-1)~(6.3.3-5)。

    mf / mq 单位 kN·m，vf / vq 单位 kN（标量或等长列表）。
    """

    def __init__(self, mf, vf, mq=None, vq=None, *,
                 combos_status: str = "ok", drop_vz: bool = False):
        self.ms = list(mf) if isinstance(mf, (list, tuple)) else [mf]
        self.vs = list(vf) if isinstance(vf, (list, tuple)) else [vf]
        self.mq = (None if mq is None else
                   (list(mq) if isinstance(mq, (list, tuple)) else [mq]))
        self.vq = (None if vq is None else
                   (list(vq) if isinstance(vq, (list, tuple)) else [vq]))
        self.drop_vz = drop_vz
        self.final_beam = {(1, "i"): {"N": 0.0, "My": self.ms[0] * 1e3,
                                      "Vz": self.vs[0] * 1e3}}
        self.concurrent_combos = {"status": combos_status}

    def concurrent_section_states(self, key, rule):
        if rule == "frequent":
            ms, vs = self.ms, self.vs
        elif rule == "quasi" and self.mq is not None and self.vq is not None:
            ms, vs = self.mq, self.vq
        else:
            return []
        out = []
        for i, (m, v) in enumerate(zip(ms, vs)):
            comp = {"N": 0.0, "My": m * 1e3}
            if not self.drop_vz:
                comp["Vz"] = v * 1e3
            out.append(EffectState(f"F{i}", comp))
        return out


def _closed_form(my_kNm, v_kN, *, Np0=NP0, e0=E0, A=A_MM2, b=B_MM,
                 S0=S0_MM3, I0=I0_MM4, y0=Y0, scy=SIG_CY, tb=TAU_BEND):
    """独立闭式复算（不调被测模块）：返回 (σtp, σtp_signed, σcp, τ, σcx, σpc)。"""
    spc = Np0 / A + Np0 * e0 * y0 / I0
    scx = spc - my_kNm * 1e6 * y0 / I0
    tau = v_kN * 1e3 * S0 / (b * I0) - tb
    half = (scx + scy) / 2.0
    diff = (scx - scy) / 2.0
    r = math.hypot(diff, tau)
    return (max(0.0, r - half), r - half, half + r, tau, scx, spc)


def offline_contracts() -> None:
    print("[1] 全预应力预制（0.6 f_tk）：σ_tp 闭式复算")
    st = sc.evaluate(_FakeRes(3000.0, 500.0), _spec(FULL))
    check("产出 1 条梁端行 + 1 条判定，状态 ok",
          st["status"] == "ok" and len(st["rows"]) == 1
          and len(st["checks"]) == 1 and st["checks"][0]["status"] == "ok")
    r = st["rows"][0]
    tp, tp_s, cp, tau, scx, spc = _closed_form(3000.0, 500.0)
    check("σ_pc = Np0/A + Np0·e_p0·y0/I0（压为正）",
          abs(r["sigma_pc_MPa"] - spc) < 1e-12)
    check("σ_cx = σ_pc − M_s·y0/I0、τ = V_s·S0/(b·I0)：逐项复算一致",
          abs(r["sigma_cx_MPa"] - scx) < 1e-12
          and abs(r["tau_MPa"] - tau) < 1e-12)
    check("σ_tp = max(0, √(((σcx−σcy)/2)²+τ²) − (σcx+σcy)/2) 一致",
          abs(r["sigma_tp_MPa"] - tp) < 1e-12
          and abs(r["sigma_cp_MPa"] - cp) < 1e-12)
    check("限值 0.6·f_tk(C40=2.4)=1.44 MPa、k=0.6、结论满足",
          abs(r["limit_MPa"] - 1.44) < 1e-12 and r["k_oblique"] == 0.6
          and r["ok"] is True and r["basis"].find("6.3.1-5") >= 0)
    check("说明写出类别/工艺/控制状态与 kf_tk",
          "全预应力" in st["checks"][0]["detail"]
          and "预制" in st["checks"][0]["detail"]
          and "0.6f_tk" in st["checks"][0]["detail"]
          and r["ctrl_state"] == "F0")

    print("[2] 四档限值分界：0.6 / 0.4 / 0.7 / 0.5 f_tk")
    for psc_i, cls_i, site_i, k_i in (
        (FULL, "full", "precast", 0.6),
        ({**FULL, "oblique": {**OBL, "site_type": "cast_in_situ"}},
         "full", "cast_in_situ", 0.4),
        (ACLASS, "a", "precast", 0.7),
        ({**ACLASS, "oblique": {**OBL, "site_type": "cast_in_situ"}},
         "a", "cast_in_situ", 0.5),
        (BCLASS, "b", "precast", 0.7),
        ({**BCLASS, "oblique": {**OBL, "site_type": "cast_in_situ"}},
         "b", "cast_in_situ", 0.5),
    ):
        st_i = sc.evaluate(_FakeRes(3000.0, 500.0), _spec(psc_i))
        ri = st_i["rows"][0]
        check(f"{cls_i}/{site_i} → k={k_i}、限值 {k_i}×2.4={k_i * 2.4:.3f}",
              st_i["status"] == "ok" and ri["crack_class"] == cls_i
              and ri["site_type"] == site_i
              and ri["k_oblique"] == k_i
              and abs(ri["limit_MPa"] - k_i * 2.4) < 1e-12)
    # My=3600 → σ_tp≈1.315 落在 0.96(现浇 0.4f_tk) 与 1.44(预制 0.6f_tk) 之间
    tp_mid, *_ = _closed_form(3600.0, 500.0)
    check("见证值 σ_tp≈1.315 位于 0.96 与 1.44 之间",
          0.96 < tp_mid < 1.44)
    st_p = sc.evaluate(_FakeRes(3600.0, 500.0), _spec(FULL))
    st_c = sc.evaluate(_FakeRes(3600.0, 500.0), _spec(
        {**FULL, "oblique": {**OBL, "site_type": "cast_in_situ"}}))
    check("同一内力下全预应力预制 0.6 满足、现场浇筑 0.4 不满足",
          st_p["rows"][0]["ok"] is True
          and st_c["rows"][0]["ok"] is False
          and st_p["checks"][0]["status"] == "ok"
          and st_c["checks"][0]["status"] == "fail")

    print("[3] 逐频遇并发状态包络（σ_tp 对 M_s、V_s 非线性耦合）")
    ms = [1000.0, 3800.0, -500.0]
    vs = [100.0, 500.0, -800.0]
    st_env = sc.evaluate(_FakeRes(ms, vs), _spec(FULL))
    re_ = st_env["rows"][0]
    tps = [_closed_form(m, v)[0] for m, v in zip(ms, vs)]
    best_i = max(range(3), key=lambda i: tps[i])
    check("σ_tp 取逐状态最大值（控制状态编号与手算一致）",
          abs(re_["sigma_tp_MPa"] - max(tps)) < 1e-12
          and re_["ctrl_state"] == f"F{best_i}"
          and abs(re_["M_s_kNm"] - ms[best_i]) < 1e-12
          and abs(re_["V_s_kN"] - vs[best_i]) < 1e-12)
    tpm, vpm = _closed_form(max(ms), max(vs, key=abs))[0], None
    check("不等于「先分别取 M、V 包络再代入」（非线性耦合不可拆包络）",
          abs(re_["sigma_tp_MPa"] - tpm) > 1e-6)

    print("[4] 等号容差与超限")
    spc0 = NP0 / A_MM2
    scy = SIG_CY
    lim = 0.6 * 2.4
    # y0=0 时 σ_cx=σ_pc 与 M 无关，反解 τ 使 σ_tp 恰为限值
    tau_lim = math.sqrt((lim + (spc0 + scy) / 2.0) ** 2
                        - ((spc0 - scy) / 2.0) ** 2)
    v_lim = tau_lim * B_MM * I0_MM4 / S0_MM3 / 1e3
    obl0 = {**OBL, "y0_mm": 0.0}
    st_eq = sc.evaluate(_FakeRes(0.0, v_lim),
                        _spec({**FULL, "oblique": obl0}))
    req = st_eq["rows"][0]
    check("控制值在 1e-9 容差内 = 限值 → 判满足",
          abs(req["sigma_tp_MPa"] - lim) < 1e-9 and req["ok"] is True
          and st_eq["checks"][0]["status"] == "ok")
    st_over = sc.evaluate(_FakeRes(0.0, v_lim * 1.00001),
                          _spec({**FULL, "oblique": obl0}))
    check("同一分母略增剪力 → 超限不满足、判定 fail、detail 写「>」",
          st_over["rows"][0]["ok"] is False
          and st_over["checks"][0]["status"] == "fail"
          and ">" in st_over["checks"][0]["detail"])

    print("[5] 弯起束扣减项 τ_bend 与负剪力/压应力符号")
    st_tb = sc.evaluate(_FakeRes(3000.0, 500.0),
                        _spec({**FULL, "oblique": {**OBL, "tau_bend_MPa": 0.5}}))
    rt = st_tb["rows"][0]
    tp_tb, _, _, tau_tb, *_ = _closed_form(3000.0, 500.0, tb=0.5)
    check("τ = V·S0/(b·I0) − τ_bend：扣减后 τ、σ_tp 与手算一致",
          abs(rt["tau_MPa"] - tau_tb) < 1e-12
          and abs(rt["sigma_tp_MPa"] - tp_tb) < 1e-12
          and rt["tau_bend_MPa"] == 0.5)
    st_neg = sc.evaluate(_FakeRes(3000.0, -500.0), _spec(FULL))
    rn = st_neg["rows"][0]
    check("负剪力只改 τ 符号、σ_tp 与正剪力一致（τ² 不敏感）",
          abs(rn["sigma_tp_MPa"] - tp) < 1e-12
          and rn["tau_MPa"] < 0 < r["tau_MPa"])
    # σ_cy 提高 → 主拉应力下降
    tp_3800 = _closed_form(3800.0, 500.0)[0]
    st_cy = sc.evaluate(_FakeRes(3800.0, 500.0),
                        _spec({**FULL, "oblique": {**OBL, "sigma_cy_MPa": 4.0}}))
    check("竖向压应力 σ_cy 提高 → σ_tp 下降（压应力抑制主拉）",
          st_cy["rows"][0]["sigma_tp_MPa"] < tp_3800)

    print("[6] B 类斜截面允许（与正截面 B 类整章拒绝口径区分）")
    st_b = sc.evaluate(_FakeRes(3800.0, 500.0), _spec(BCLASS))
    rb = st_b["rows"][0]
    check("B 类斜截面按 A/B 类 0.7 f_tk 计算（limit=1.68）、不整章拒绝",
          st_b["status"] == "ok" and rb["crack_class"] == "b"
          and abs(rb["limit_MPa"] - 1.68) < 1e-12
          and "B 类" in st_b["checks"][0]["name"]
          and "6.3.1-7" in rb["basis"])

    print("[7] 缺参与不适用情形：整章拒绝，不补零")
    def _obl(**kw):
        return {**OBL, **kw}

    cases = [
        ("缺 psc_crack 契约", _spec(None), "psc_crack"),
        ("缺 oblique 子契约", _spec(
            {"Np0": NP0, "e_p0_mm": E0, "crack_class": "full"}), "oblique"),
        ("缺 b_mm（0）", _spec({**FULL, "oblique": _obl(b_mm=0.0)}), "b_mm"),
        ("缺 S0_mm3", _spec(
            {**FULL, "oblique": {k: v for k, v in OBL.items()
                                 if k != "S0_mm3"}}), "S0_mm3"),
        ("缺 I0_mm4（0）", _spec(
            {**FULL, "oblique": _obl(I0_mm4=0.0)}), "I0_mm4"),
        ("缺 y0_mm", _spec(
            {**FULL, "oblique": {k: v for k, v in OBL.items()
                                 if k != "y0_mm"}}), "y0_mm"),
        ("缺 sigma_cy_MPa", _spec(
            {**FULL, "oblique": {k: v for k, v in OBL.items()
                                 if k != "sigma_cy_MPa"}}), "sigma_cy_MPa"),
        ("缺 tau_bend_MPa", _spec(
            {**FULL, "oblique": {k: v for k, v in OBL.items()
                                 if k != "tau_bend_MPa"}}), "tau_bend_MPa"),
        ("tau_bend 为负", _spec(
            {**FULL, "oblique": _obl(tau_bend_MPa=-0.1)}), "不能为负"),
        ("缺 site_type", _spec(
            {**FULL, "oblique": {k: v for k, v in OBL.items()
                                 if k != "site_type"}}), "site_type"),
        ("site_type 非法", _spec(
            {**FULL, "oblique": _obl(site_type="precast_assembled")}),
         "site_type"),
        ("缺 crack_class", _spec(
            {"Np0": NP0, "e_p0_mm": E0, "oblique": dict(OBL)}),
         "crack_class"),
        ("crack_class 非法", _spec({**FULL, "crack_class": "C"}),
         "crack_class"),
        ("Np0 ≤ 0", _spec({**FULL, "Np0": 0.0}), "Np0"),
        ("缺 e_p0_mm", _spec(
            {"Np0": NP0, "crack_class": "full", "oblique": dict(OBL)}),
         "e_p0_mm"),
        ("材料未声明 concrete", _spec(FULL, concrete=False),
         "kind='concrete'"),
        ("混凝土等级未登记", _spec(FULL, grade="C999"), "未登记"),
    ]
    for label, spec_i, needle in cases:
        st_i = sc.evaluate(_FakeRes(3000.0, 500.0), spec_i)
        check(f"{label} → refused 且中文原因含「{needle}」",
              st_i["status"] == "refused" and needle in st_i["note"]
              and not st_i["checks"])
    st_nostate = sc.evaluate(
        _FakeRes(3000.0, 500.0, combos_status="missing"), _spec(FULL))
    check("缺频遇并发状态 → refused（不按单一内力代替）",
          st_nostate["status"] == "refused"
          and "频遇并发设计状态" in st_nostate["note"])
    st_novz = sc.evaluate(
        _FakeRes(3000.0, 500.0, drop_vz=True), _spec(FULL))
    check("并发状态缺 Vz 分量 → refused（不按零剪力补）",
          st_novz["status"] == "refused"
          and "频遇并发设计状态" in st_novz["note"])
    st_noa = sc.evaluate(_FakeRes(3000.0, 500.0), _spec(FULL, area=None))
    # area=None 保留 CB01 自带 A；构造 A=0 需先看模型校验是否允许
    try:
        spec_zero_a = _spec(FULL, area=0.0)
        st_zero = sc.evaluate(_FakeRes(3000.0, 500.0), spec_zero_a)
        zero_ok = (st_zero["status"] == "refused"
                   and "截面积 A" in st_zero["note"])
    except Exception as exc:  # noqa: BLE001  ElemTypeDef 校验会先拒绝
        zero_ok = "A" in str(exc)
    check("截面面积 A 缺失/为零 → 拒绝（不按轴应力退化）", zero_ok)
    st_nopre = sc.evaluate(_FakeRes(3000.0, 500.0),
                           _spec(FULL, prestress=False))
    check("模型无预应力束 → not_applicable（§6.3 只适用预应力构件）",
          st_nopre["status"] == "not_applicable"
          and "预应力" in st_nopre["note"])

    print("[8] 表、未验清单与状态文本")
    check("shear_crack_table 13 列、结论列与类别/工艺标签",
          set(st["tables"]) == {"shear_crack_table"}
          and len(st["tables"]["shear_crack_table"]["headers"]) == 13
          and st["tables"]["shear_crack_table"]["rows"][0][-1] == "满足"
          and st["tables"]["shear_crack_table"]["rows"][0][2] == "全预应力"
          and st["tables"]["shear_crack_table"]["rows"][0][3] == "预制")
    check("未验清单如实列扭矩剪应力、σ_cy 分项与箱梁面内主应力",
          {u["key"] for u in st["unverified"]}
          == {"torsion_shear", "sigma_cy_components", "box_plate_plane_stress"}
          and all(u["status"] == "not_supported" for u in st["unverified"]))
    check("表注写明压正/拉正符号约定与显式契约边界",
          "以压为正" in st["note"] and "以拉为正" in st["note"]
          and "显式" in st["note"] and "Midas" in st["note"])
    check("状态文本点出 JTG 3362 §6.3 斜截面抗裂与 σtp",
          "JTG 3362 §6.3 斜截面抗裂" in sc.status_text(st)
          and "σtp" in sc.status_text(st)
          and "整章拒绝" in sc.status_text(st_nostate)
          and "不适用" in sc.status_text(st_nopre))

    print("[8b] 工作台与 ModelDoc.solve 可达性（第 227 条）")
    import inspect
    md_txt = (ROOT / "model_doc.py").read_text(encoding="utf-8")
    app_txt = (ROOT / "app.py").read_text(encoding="utf-8")
    from model_doc import ModelDoc
    check("ModelDoc.solve 签名含 shear_crack_2d",
          "shear_crack_2d" in inspect.signature(ModelDoc.solve).parameters)
    check("ModelDoc.solve 透传 shear_crack 到 solve_2d",
          "shear_crack=bool(shear_crack_2d)," in md_txt)
    check("工作台 checkbox 存在且默认关闭（opt-in 零污染）",
          'value=False, key="shearcrack2d_opt"' in app_txt)
    check("工作台把勾选值传给 doc.solve 并存档/失效检测",
          "shear_crack_2d=_shearcrack2d_on," in app_txt
          and '"shearcrack2d": _shearcrack2d_on,' in app_txt
          and 'bool(_s2d.get("shearcrack2d", False)) != _shearcrack2d_on' in app_txt)
    check("工作台自动请求清单包含斜截面抗裂",
          '(_shearcrack2d_on, "斜截面抗裂")' in app_txt)


def live_checks() -> None:
    import tempfile

    from bridgestudio.report import report_2d
    from bridgestudio.report.export_html import _shear_crack_html
    from bridgestudio.result.result_trace import (
        CONCLUSION_COMPLETE, bundle, derive_traces_from_result)
    from solve_2d import solve_2d

    # 40 m 两跨连续梁矩形截面 h=1.2 m b=0.6 m：A=0.72 m²、I=0.0864 m⁴
    LIVE_OBL = {"b_mm": 600.0, "S0_mm3": 1.08e8, "I0_mm4": 8.64e10,
                "y0_mm": 400.0, "sigma_cy_MPa": 1.5, "tau_bend_MPa": 0.0,
                "site_type": "precast"}
    psc = {"Np0": 4.0e6, "e_p0_mm": 100.0, "crack_class": "full",
           "oblique": dict(LIVE_OBL)}
    spec = _make_live_spec(psc)
    with tempfile.TemporaryDirectory() as td:
        root = pathlib.Path(td)
        base = solve_2d(spec, out_dir=root / "base", dat_name="t.dat")
        check("默认链 shear_crack 不请求、HTML 整章空串",
              base.shear_crack["status"] == "not_requested"
              and _shear_crack_html(base) == "")
        rep0 = report_2d.build_2d_document(base, spec)
        check("默认链四出口计算书无「斜截面抗裂」章（零污染）",
              not any(b.get("type") == "h1" and "斜截面抗裂" in
                      str(b.get("text")) for b in rep0.blocks)
              and "shear_crack_table" not in rep0.tables)

        print("[9] 全预应力真内核端到端")
        rp = solve_2d(spec, out_dir=root / "run", dat_name="t.dat",
                      shear_crack=True)
        st = rp.shear_crack
        check("真跑：40 个梁端行 + 1 条全预应力判定、状态 ok",
              st["status"] == "ok" and len(st["rows"]) == 40
              and len(st["checks"]) == 1
              and "全预应力" in st["checks"][0]["name"]
              and st["checks"][0]["name"].endswith("§6.3.1 第 2 款）"))
        # 逐端独立复算：取同批并发频遇状态实际值与显式契约代入闭式
        sp_params = {"Np0": 4.0e6, "e0": 100.0, "A": 0.72e6,
                     "b": 600.0, "S0": 1.08e8, "I0": 8.64e10,
                     "y0": 400.0, "scy": 1.5, "tb": 0.0}
        worst_err = 0.0
        for row in st["rows"][:12]:
            sts = rp.concurrent_section_states((row["elem"], row["end"]),
                                               "frequent")
            tps = [_closed_form(
                float(x.components["My"]) / 1e3,
                float(x.components["Vz"]) / 1e3, **sp_params)[0]
                for x in sts]
            worst_err = max(worst_err,
                            abs(row["sigma_tp_MPa"] - max(tps)))
        check("逐端 σ_tp 与「同批并发状态 + 闭式(6.3.3-1~5)」独立复算一致",
              worst_err < 1e-6)
        check("逐端行带 τ/σcx/σcp 明细且限值 = 0.6 f_tk(C40)=1.44",
              all(row["limit_MPa"] == 1.44 and row["tau_MPa"] is not None
                  and row["sigma_cp_MPa"] >= row["sigma_tp_MPa"]
                  for row in st["rows"])
              and all(row["k_oblique"] == 0.6 for row in st["rows"]))
        check("真跑：.dat 逐字节不变、diagnostics 仅追加一行",
              rp.dat_text == base.dat_text
              and rp.diagnostics[:len(base.diagnostics)] == base.diagnostics
              and len(rp.diagnostics) == len(base.diagnostics) + 1
              and "JTG 3362 §6.3 斜截面抗裂" in rp.diagnostics[-1])
        html_p = _shear_crack_html(rp)
        check("HTML：启用后出现斜截面抗裂章、表头与未验项",
              "斜截面抗裂验算（JTG 3362 §6.3.1 第 2 款 / §6.3.3）" in html_p
              and "σtp (MPa)" in html_p and "限值 (MPa)" in html_p
              and "未验项：扭矩引起的剪应力" in html_p)
        rep = report_2d.build_2d_document(rp, spec)
        chk_blocks = [b for b in rep.blocks if b.get("type") == "checks"]
        check("四出口计算书：斜截面抗裂表进表集合、判定条目进校核章",
              "shear_crack_table" in rep.tables
              and any("斜截面抗裂" in c.name
                      for c in chk_blocks[0]["items"])
              and any(b.get("type") == "h1"
                      and "斜截面抗裂验算" in str(b.get("text"))
                      for b in rep.blocks))
        tr = derive_traces_from_result(rp)
        sct = [t for t in tr if t.check_name.startswith("2D-斜截面抗裂")]
        check("B-8 血缘：逐端 40 条、校核完成、带 τ/S0/Np0 参数来源与 §6.3.3 条款",
              len(sct) == 40
              and all(t.conclusion == CONCLUSION_COMPLETE for t in sct)
              and all(any(p["name"] == "tau_MPa" for p in t.parameter_sources)
                      for t in sct)
              and all(any(p["name"] == "S0_mm3" for p in t.parameter_sources)
                      for t in sct)
              and all("§6.3.3" in (t.code_clause or "") for t in sct))
        rep_b = report_2d.build_2d_document(rp, spec,
                                            control_traces=bundle(sct))
        blk_b = [b for b in rep_b.blocks if b.get("type") == "checks"][0]
        au = {a["check_name"]: a for a in blk_b["trace_audit"]}
        cname = "全预应力混凝土受弯构件斜截面抗裂（JTG 3362 §6.3.1 第 2 款）"
        check("校核章条目的血缘族绑定为 bound_complete（40/40）",
              cname in au and au[cname]["state"] == "bound_complete"
              and au[cname]["n_traces"] == 40
              and au[cname]["n_complete"] == 40)

        # fail 路径：把 I0 压小 → τ 激增 → σ_tp 超限
        spec.elem_types[0].rebar.psc_crack = {
            **psc, "oblique": {**LIVE_OBL, "I0_mm4": 1.0e8}}
        rf = solve_2d(spec, out_dir=root / "fail", dat_name="t.dat",
                      shear_crack=True)
        sf = rf.shear_crack
        check("缩小 I0 后 σ_tp 超限 → 判定 fail、行不满足、仍产出 40 条血缘",
              sf["status"] == "ok" and sf["checks"][0]["status"] == "fail"
              and ">" in sf["checks"][0]["detail"]
              and any(not x["ok"] for x in sf["rows"])
              and len([t for t in derive_traces_from_result(rf)
                       if t.check_name.startswith("2D-斜截面抗裂")]) == 40)

        print("[10] A 类真内核端到端（0.5 f_tk 现浇与 0.7 f_tk 预制）")
        spec.elem_types[0].rebar.psc_crack = {
            "Np0": 4.0e6, "e_p0_mm": 100.0, "crack_class": "A",
            "oblique": {**LIVE_OBL, "site_type": "cast_in_situ"}}
        ra = solve_2d(spec, out_dir=root / "a", dat_name="t.dat",
                      shear_crack=True)
        sa = ra.shear_crack
        check("A 类真跑：40 行、k=0.5、限值 1.2 MPa、判定条目为 A 类",
              sa["status"] == "ok" and len(sa["rows"]) == 40
              and all(x["k_oblique"] == 0.5 and x["limit_MPa"] == 1.2
                      for x in sa["rows"])
              and "A 类" in sa["checks"][0]["name"]
              and "现场浇筑" in sa["checks"][0]["detail"])
        tra = [t for t in derive_traces_from_result(ra)
               if t.check_name.startswith("2D-斜截面抗裂")]
        check("A 类血缘同样 40 条、全部校核完成",
              len(tra) == 40
              and all(t.conclusion == CONCLUSION_COMPLETE for t in tra))


def _make_live_spec(psc):
    """同批 40m 两跨连续梁 + 预应力束 + 损失表 + 影响线（并发状态可算）。"""
    from verify_fatigue_sn import _live_spec

    zero = dict(sigma_con=1395e6, Ep=1.95e11, Ec=3.45e10, fpk=1860e6,
                mu=0.0, k=0.0, theta=0.0, x=0.0, delta_l=0.0, l=40.0,
                t1=0.0, t2=0.0, sigma_pc4=0.0, sigma_pc6=0.0,
                psi=0.0, zeta=0.3, eps_cs=0.0, phi=0.0, rho=0.0,
                rho_ps=1.0, post=True, rebar=False)
    spec = _live_spec()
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
    print(f"\n{n}/{n} 斜截面抗裂守卫通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
