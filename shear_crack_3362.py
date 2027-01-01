"""JTG 3362-2018 §6.3.1 第 2 款 / §6.3.3 预应力混凝土受弯构件斜截面抗裂验算（2D，opt-in）。

规范条文（逐条对照）
--------------------
§6.3.1 第 2 款 斜截面混凝土主拉应力 σ_tp 限值::

    全预应力混凝土构件   预制构件                        σ_tp ≤ 0.6 f_tk   (6.3.1-5)
                         现场浇筑（含预制拼装）构件      σ_tp ≤ 0.4 f_tk   (6.3.1-6)
    A 类、B 类构件       预制构件                        σ_tp ≤ 0.7 f_tk   (6.3.1-7)
                         现场浇筑（含预制拼装）构件      σ_tp ≤ 0.5 f_tk   (6.3.1-8)

§6.3.3 主拉应力 / 主压应力::

    σ_tp / σ_cp = (σ_cx + σ_cy)/2 ∓ sqrt(((σ_cx − σ_cy)/2)^2 + τ^2)   (6.3.3-1)
    σ_cx = σ_pc + M_s · y_0 / I_0                                      (6.3.3-2)
    σ_cy = σ_cy,pv + σ_cy,ph + σ_cy,t + σ_cy,l                         (6.3.3-3)
    σ_cy,pv = 0.6 · n · σ'_pe · A_pv / (b · s_p)                       (6.3.3-4)
    τ = V_s · S_0/(b · I_0) − Σ σ''_pe · A_pb · sinθ_p · S_n/(b · I_n) (6.3.3-5)

符号：σ_pc / σ_cy / σ_cx / M_s·y_0/I_0 以**压为正**代入；σ_tp 输出为
**拉为正**（max(0, 主拉应力)），σ_cp 输出为压为正。f_tk 按表 3.1.3
（`code_material.concrete(grade).ftk`），与 `crack_resistance_3362` 同源。

契约（``RebarSpec2D.psc_crack`` 的 ``oblique`` 子字典 + 顶层键）
---------------------------------------------------------------
顶层（与正截面抗裂共用）::

    Np0          扣除全部预应力损失后的预加力（N，压为正，>0）
    e_p0_mm      N_p0 作用点至换算截面重心的距离（mm，向下缘为正）
    crack_class  "full"（全预应力）/ "A" / "B"（B 类也可做斜截面抗裂）

``psc_crack["oblique"]``（逐项显式，缺任一项整章中文拒绝，不补零）::

    b_mm          计算主应力点处腹板宽度（mm，>0）
    S0_mm3        计算主应力点换算截面面积矩（mm³，>0）
    I0_mm4        换算截面惯性矩（mm⁴，>0）
    y0_mm         换算截面重心轴至计算主应力点的距离（mm，向下为正）
    sigma_cy_MPa  计算点混凝土竖向压应力合计（MPa，压为正；含 §6.3.3-3 四项）
    tau_bend_MPa  弯起预应力钢筋剪应力扣减项 Σσ''_pe A_pb sinθ_p S_n/(b I_n)
                  （MPa，显式给出；无弯起束时写 0）
    site_type     "precast"（预制）/ "cast_in_situ"（现场浇筑，包括预制拼装）

边界（如实登记，不升格）
------------------------
* 几何量 b / S_0 / I_0 / y_0 全由使用方显式给出，**不由模型 A / WT / WB
  反推**（模型只给 A/WT/WB/AW，推不出面积矩与腹板逐点宽度）；A_0 以
  `ElemTypeDef.A` 代替、不做孔道换算截面折减。
* σ_cy 只接受显式合计值：不按 §6.3.3-4 自动计算 σ_cy,pv，也不含横向
  预应力、横向温度梯度、汽车偏载框架效应 σ_cy,ph/t/l。
* 弯起束剪应力扣减项 τ_bend 由使用方显式给出，程序不解析束线倾角 θ_p、
  不构造净截面 S_n / I_n；无弯起束时须显式写 0，缺该项整章拒绝。
* 扭矩引起的剪应力（§6.3.3 注）未计入：2D 梁只有 N/My/Vz 三分量，无扭矩
  输出，不按零扭矩假定后宣称已验。
* 箱梁顶板/底板面内主应力（§6.1.3 表 6.1.3）未开展：本层只做梁单元腹板
  斜截面主拉应力。
* 只消费同批并发频遇组合（汽车不计冲击），逐完整状态计算 σ_tp 后取包络
  （σ_tp 对 M_s、V_s 非线性，不能分别取 M/V 包络再代入）；缺并发状态整章
  拒绝，不按单一内力代替。
* 未与 Midas 斜截面抗裂验算逐值对拍。
"""
from __future__ import annotations

import math
from typing import Any, Mapping

import code_material as cm

SOURCE = "bridgestudio.shear_crack_3362"
BASIS = ("JTG 3362-2018 §6.3.1 第 2 款（式 6.3.1-5 ~ 6.3.1-8）、"
         "§6.3.3（式 6.3.3-1 ~ 6.3.3-5）、表 3.1.3（f_tk）")

#: 主拉应力限值系数（与 §6.3.1 第 2 款式号一一对应）。
LIMIT_FACTOR = {
    ("full", "precast"): 0.6,       # 式(6.3.1-5)
    ("full", "cast_in_situ"): 0.4,  # 式(6.3.1-6)
    ("a", "precast"): 0.7,          # 式(6.3.1-7)
    ("a", "cast_in_situ"): 0.5,     # 式(6.3.1-8)
    ("b", "precast"): 0.7,          # 式(6.3.1-7)
    ("b", "cast_in_situ"): 0.5,     # 式(6.3.1-8)
}
_CLAUSE = {
    ("full", "precast"): "式(6.3.1-5)（全预应力·预制，σ_tp ≤ 0.6 f_tk）",
    ("full", "cast_in_situ"): ("式(6.3.1-6)（全预应力·现场浇筑（含预制拼装），"
                               "σ_tp ≤ 0.4 f_tk）"),
    ("a", "precast"): "式(6.3.1-7)（A 类·预制，σ_tp ≤ 0.7 f_tk）",
    ("a", "cast_in_situ"): ("式(6.3.1-8)（A 类·现场浇筑（含预制拼装），"
                            "σ_tp ≤ 0.5 f_tk）"),
    ("b", "precast"): "式(6.3.1-7)（B 类·预制，σ_tp ≤ 0.7 f_tk）",
    ("b", "cast_in_situ"): ("式(6.3.1-8)（B 类·现场浇筑（含预制拼装），"
                            "σ_tp ≤ 0.5 f_tk）"),
}
CLASSES = ("full", "a", "b")
CLASS_LABEL = {"full": "全预应力", "a": "A 类", "b": "B 类"}
SITE_TYPES = ("precast", "cast_in_situ")
SITE_LABEL = {"precast": "预制", "cast_in_situ": "现场浇筑（含预制拼装）"}
CLASS_CHECK_NAME = {
    "full": "全预应力混凝土受弯构件斜截面抗裂（JTG 3362 §6.3.1 第 2 款）",
    "a": "A 类预应力混凝土受弯构件斜截面抗裂（JTG 3362 §6.3.1 第 2 款）",
    "b": "B 类预应力混凝土受弯构件斜截面抗裂（JTG 3362 §6.3.1 第 2 款）",
}
_TOL = 1e-9

#: ``psc_crack["oblique"]`` 必填键与中文名（缺项逐条列出，不补零）。
_OBLIQUE_KEYS = (
    ("b_mm", "b_mm（计算主应力点腹板宽度）", True),
    ("S0_mm3", "S0_mm3（换算截面面积矩）", True),
    ("I0_mm4", "I0_mm4（换算截面惯性矩）", True),
    ("y0_mm", "y0_mm（重心轴至主应力点距离，向下为正）", False),
    ("sigma_cy_MPa", "sigma_cy_MPa（竖向压应力合计，压为正）", False),
    ("tau_bend_MPa", "tau_bend_MPa（弯起束剪应力扣减项）", False),
)


def _f(v: Any) -> float | None:
    try:
        x = float(v)
    except (TypeError, ValueError):
        return None
    return x if x == x and abs(x) != float("inf") else None


def _fmt(v: float | None, nd: int = 2) -> str:
    return "—" if v is None else f"{v:.{nd}f}"


def _has_prestress(spec: Any) -> bool:
    if getattr(spec, "prestresses", None) or getattr(spec, "tendons", None):
        return True
    for st in getattr(spec, "stages", None) or []:
        if getattr(st, "prestresses", None):
            return True
    return False


def _params(rb: Any, mat: Any) -> tuple[dict[str, Any], str | None]:
    """从 ``RebarSpec2D.psc_crack``（含 ``oblique``）与材料取 §6.3.3 参数。"""
    psc = getattr(rb, "psc_crack", None)
    if not isinstance(psc, Mapping):
        return {}, ("缺 PSC 斜截面抗裂契约 psc_crack（需 Np0 / e_p0_mm / "
                    "crack_class 与 oblique 子字典）")
    ob = psc.get("oblique")
    if not isinstance(ob, Mapping):
        return {}, ("缺 PSC 斜截面抗裂契约 psc_crack[\"oblique\"]（需 "
                    "b_mm / S0_mm3 / I0_mm4 / y0_mm / sigma_cy_MPa / "
                    "tau_bend_MPa / site_type）")
    missing: list[str] = []
    np0 = _f(psc.get("Np0"))
    if np0 is None or np0 <= 0.0:
        missing.append("扣除全部预应力损失后的预加力 Np0（N，压为正）")
    e_p0 = _f(psc.get("e_p0_mm"))
    if e_p0 is None:
        missing.append("预加力偏心距 e_p0_mm（mm，向下缘为正）")
    cls_raw = str(psc.get("crack_class") or "").strip()
    cls = {"full": "full", "a": "a", "b": "b"}.get(cls_raw.lower())
    if cls is None:
        missing.append("预应力度类别 crack_class（\"full\" / \"A\" / \"B\"）")
    site = str(ob.get("site_type") or "").strip().lower()
    if site not in SITE_TYPES:
        missing.append("施工工艺 site_type（\"precast\" 预制或 "
                       "\"cast_in_situ\" 现场浇筑（含预制拼装））")
    vals: dict[str, float] = {}
    for key, label, positive in _OBLIQUE_KEYS:
        v = _f(ob.get(key))
        if v is None or (positive and v <= 0.0):
            missing.append(label + ("（>0）" if positive else ""))
        else:
            vals[key] = v
    if missing:
        return {}, "缺 " + "、".join(missing) + "，整章拒绝，不补零"
    if vals["tau_bend_MPa"] < 0.0:
        return {}, ("tau_bend_MPa（弯起束剪应力扣减项）不能为负；"
                    "无弯起预应力束时显式写 0")
    kind = str(getattr(mat, "kind", "") or "").strip().lower()
    grade = str(getattr(mat, "grade", "") or "").strip().upper()
    if kind != "concrete":
        return {}, f"材料未显式给出构件类型 kind='concrete'（当前 {kind!r}）"
    if not grade:
        return {}, "材料未显式给出混凝土强度等级 grade"
    try:
        ftk = float(cm.concrete(grade).ftk)
    except KeyError as exc:
        return {}, str(exc)
    return {
        "Np0": np0, "e_p0_mm": e_p0, "class": cls, "site_type": site,
        "b_mm": vals["b_mm"], "S0_mm3": vals["S0_mm3"],
        "I0_mm4": vals["I0_mm4"], "y0_mm": vals["y0_mm"],
        "sigma_cy_MPa": vals["sigma_cy_MPa"],
        "tau_bend_MPa": vals["tau_bend_MPa"],
        "ftk": ftk, "concrete_grade": grade,
    }, None


def _section_props(t: Any, mat: Any) -> tuple[dict[str, float], str | None]:
    """取换算截面面积 A_0 的代理值（模型 ElemTypeDef.A，m² → mm²）。"""
    A = _f(getattr(t, "A", None))
    if A is None or A <= 0.0:
        return {}, "缺截面积 A（σ_pc=Np0/A_0 的分母），不按轴应力退化"
    return {"A_mm2": A * 1e6}, None


def _mv_states(res: Any, key: tuple[int, str],
               rule: str) -> list[tuple[str, float, float]] | None:
    """取同一截面某并发规则的逐状态 (state_id, My[N·mm], Vz[N])。

    σ_tp 由 σ_cx（含 M_s）与 τ（含 V_s）非线性耦合，必须逐完整状态代入、
    不能分开取 M/V 包络；缺任一状态分量返回 None → 整章拒绝，不补零。
    """
    if not (hasattr(res, "concurrent_section_states")
            and (getattr(res, "concurrent_combos", None) or {}).get("status") == "ok"):
        return None
    try:
        sts = res.concurrent_section_states(key, rule) or []
    except Exception:  # noqa: BLE001  缺状态时整章拒绝，不静默补零
        return None
    vals: list[tuple[str, float, float]] = []
    for i, st in enumerate(sts):
        comp = getattr(st, "components", None)
        if not isinstance(comp, Mapping):
            return None
        my = _f(comp.get("My"))
        vz = _f(comp.get("Vz"))
        if my is None or vz is None:
            return None
        sid = str(getattr(st, "state_id", "") or f"#{i}")
        vals.append((sid, my * 1e3, vz))
    return vals or None


def evaluate(res: Any, spec: Any, *, use_concurrent: bool = True) -> dict[str, Any]:
    """产出 JTG 3362 §6.3.1 第 2 款 / §6.3.3 斜截面抗裂验算字典；缺参整章拒绝。"""
    out: dict[str, Any] = {
        "source": SOURCE, "status": "not_requested", "basis": BASIS,
        "reasons": [], "rows": [], "checks": [], "unverified": [],
        "tables": {}, "note": "",
    }
    if not use_concurrent:
        out["status"] = "not_requested"
        out["note"] = "未请求斜截面抗裂验算（use_concurrent=False）。"
        return out
    if not _has_prestress(spec):
        out["status"] = "not_applicable"
        out["note"] = ("模型未定义预应力束：§6.3 斜截面抗裂验算只适用于"
                       "预应力混凝土受弯构件。")
        return out

    final = getattr(res, "final_beam", None) or {}
    elem_by_id = {int(e.id): e for e in (getattr(spec, "elements", []) or [])}
    type_by_id = {int(t.id): t for t in (getattr(spec, "elem_types", []) or [])}
    mat_by_id = {int(m.id): m for m in (getattr(spec, "materials", []) or [])}

    rows: list[dict[str, Any]] = []
    reasons: list[str] = []
    seen: set[str] = set()

    def _reason(msg: str) -> None:
        if msg not in seen:
            reasons.append(msg)
            seen.add(msg)

    for key in sorted(final):
        eid, end = key
        e = elem_by_id.get(int(eid))
        if e is None:
            continue
        t = type_by_id.get(int(getattr(e, "type_id", -1)))
        kind = getattr(t, "kind", "") if t is not None else ""
        if t is None or str(getattr(kind, "value", kind)).upper() != "BEAM":
            continue
        rb = getattr(t, "rebar", None)
        if rb is None:
            _reason(f"单元类型 {t.id} 未挂配筋契约（含 psc_crack），"
                    "斜截面抗裂整章拒绝")
            continue
        m = mat_by_id.get(int(getattr(t, "mat", 1)))
        p, why = _params(rb, m)
        if why is not None:
            _reason(f"单元类型 {t.id}：{why}")
            continue
        sp, swhy = _section_props(t, m)
        if swhy is not None:
            _reason(f"单元类型 {t.id}：{swhy}")
            continue
        mvs = _mv_states(res, key, "frequent")
        if not mvs:
            _reason("缺频遇并发设计状态（需同时含 My 与 Vz 分量），不能按 "
                    "JTG 3362 §6.3.3-1/2/5 计算 σ_tp 与 τ")
            continue

        A = sp["A_mm2"]
        np0, e0 = p["Np0"], p["e_p0_mm"]
        y0, b, S0, I0 = p["y0_mm"], p["b_mm"], p["S0_mm3"], p["I0_mm4"]
        sig_cy = p["sigma_cy_MPa"]
        tau_bend = p["tau_bend_MPa"]
        cls, site = p["class"], p["site_type"]
        k = LIMIT_FACTOR[(cls, site)]
        limit = k * p["ftk"]
        basis = ("JTG 3362-2018 §6.3.3（σ_tp 计算）· " + _CLAUSE[(cls, site)]
                 + " · §6.3.2 / §6.1.6")
        # σ_pc 在计算主应力点：压为正；e_p0 / y0 向下为正
        spc = np0 / A + np0 * e0 * y0 / I0

        best: dict[str, Any] | None = None
        for sid, my_nmm, vz_n in mvs:
            sigma_m_t = my_nmm * y0 / I0          # 拉为正（下缘 y0>0 正弯拉）
            sigma_cx_c = spc - sigma_m_t          # 压为正
            tau = vz_n * S0 / (b * I0) - tau_bend  # 式(6.3.3-5)
            half = (sigma_cx_c + sig_cy) / 2.0
            diff = (sigma_cx_c - sig_cy) / 2.0
            r = math.hypot(diff, tau)
            tp_t = r - half                        # 主拉应力（拉为正）
            cp_c = half + r                        # 主压应力（压为正）
            if best is None or tp_t > best["tp_t"]:
                best = {
                    "tp_t": tp_t, "cp_c": cp_c, "tau": tau,
                    "sigma_cx": sigma_cx_c, "state": sid,
                    "Ms_kNm": my_nmm / 1e6, "Vs_kN": vz_n / 1e3,
                }
        assert best is not None
        tp = max(0.0, best["tp_t"])
        ok = tp <= limit + _TOL

        rows.append({
            "elem": eid, "end": end, "crack_class": cls, "site_type": site,
            "Np0_kN": np0 / 1e3, "e_p0_mm": e0, "y0_mm": y0,
            "b_mm": b, "S0_mm3": S0, "I0_mm4": I0, "A_mm2": A,
            "ftk_MPa": p["ftk"], "concrete_grade": p["concrete_grade"],
            "k_oblique": k,
            "sigma_pc_MPa": spc, "sigma_cy_MPa": sig_cy,
            "tau_bend_MPa": tau_bend, "tau_MPa": best["tau"],
            "sigma_cx_MPa": best["sigma_cx"],
            "sigma_tp_MPa": tp, "sigma_cp_MPa": best["cp_c"],
            "limit_MPa": limit, "ctrl_state": best["state"],
            "M_s_kNm": best["Ms_kNm"], "V_s_kN": best["Vs_kN"],
            "ok": bool(ok), "basis": basis,
        })

    if reasons:
        out["status"] = "refused"
        out["reasons"] = reasons
        out["note"] = "斜截面抗裂章整章拒绝：" + "；".join(reasons[:3])
        return out
    if not rows:
        out["status"] = "not_applicable"
        out["note"] = "没有可验算斜截面抗裂的预应力混凝土受弯梁端截面。"
        return out

    checks: list[dict[str, Any]] = []
    for cls in CLASSES:
        grp = [r for r in rows if r["crack_class"] == cls]
        if not grp:
            continue
        all_ok = all(r["ok"] for r in grp)
        worst = max(grp, key=lambda r: r["sigma_tp_MPa"] - r["limit_MPa"])
        e, ed = worst["elem"], worst["end"]
        detail = (
            f"{CLASS_LABEL[cls]}（{SITE_LABEL[worst['site_type']]}）："
            f"最不利 E{e}.{ed} σtp={worst['sigma_tp_MPa']:.3f} MPa "
            f"{'≤' if worst['ok'] else '>'}"
            f" {worst['k_oblique']:g}f_tk={worst['limit_MPa']:.3f} MPa"
            f"（{len(grp)} 个梁端）")
        checks.append({
            "name": CLASS_CHECK_NAME[cls],
            "status": "ok" if all_ok else "fail",
            "basis": worst["basis"],
            "detail": detail,
        })

    out["status"] = "ok"
    out["rows"] = rows
    out["checks"] = checks
    out["unverified"] = [
        {"key": "torsion_shear",
         "name": "扭矩引起的剪应力（§6.3.3 注）",
         "status": "not_supported",
         "reason": ("2D 梁只有 N/My/Vz 三分量、无扭矩输出；不按零扭矩假定"
                    "后宣称已计入。")},
        {"key": "sigma_cy_components",
         "name": "竖向压应力 σ_cy 分项自动计算（§6.3.3-3 / -4）",
         "status": "not_supported",
         "reason": ("本层只接受显式合计值 sigma_cy_MPa：不由 n/σ'_pe/A_pv/"
                    "s_p 反算 σ_cy,pv，也不含横向预应力、横向温度梯度与"
                    "汽车偏载框架效应 σ_cy,ph/t/l。")},
        {"key": "box_plate_plane_stress",
         "name": "箱梁顶板/底板面内主应力（§6.1.3 表 6.1.3）",
         "status": "not_supported",
         "reason": ("需空间/板壳面内应力分析；本层只做梁单元腹板斜截面"
                    "主拉应力。")},
    ]
    out["note"] = (
        "σ_cx=σ_pc+M_s·y0/I0（式 6.3.3-2）、σ_cy 与弯起束扣减 τ_bend 由 "
        "psc_crack['oblique'] 显式给出；σ_tp/σ_cp 按式(6.3.3-1) 逐频遇并发"
        "状态计算后取 σ_tp 包络（汽车不计冲击）；A_0 以模型 ElemTypeDef 的 A "
        "代替（不做孔道换算截面折减）；b/S_0/I_0/y_0 取使用方显式契约、不由"
        "模型 A/WT/WB 反推；表中 σ_pc、σ_cy、σ_cx、σ_cp 以压为正，σ_tp 以拉"
        "为正；不含扭矩剪应力、σ_cy 分项自动计算与箱梁面内主应力，未与 "
        "Midas 斜截面抗裂逐值对拍。")
    out["tables"] = {
        "shear_crack_table": {
            "title": ("预应力混凝土受弯构件斜截面抗裂验算"
                      "（JTG 3362 §6.3.1 第 2 款 / §6.3.3）"),
            "headers": ["单元", "端", "类别", "工艺", "σpc (MPa)",
                        "σcy (MPa)", "τ (MPa)", "σcx (MPa)", "σtp (MPa)",
                        "σcp (MPa)", "限值 (MPa)", "控制状态", "结论"],
            "rows": [[
                r["elem"], r["end"],
                CLASS_LABEL[r["crack_class"]],
                SITE_LABEL[r["site_type"]],
                _fmt(r["sigma_pc_MPa"]), _fmt(r["sigma_cy_MPa"]),
                _fmt(r["tau_MPa"], 3), _fmt(r["sigma_cx_MPa"]),
                _fmt(r["sigma_tp_MPa"], 3), _fmt(r["sigma_cp_MPa"]),
                _fmt(r["limit_MPa"], 3), r["ctrl_state"],
                "满足" if r["ok"] else "不满足",
            ] for r in rows],
            "note": out["note"] + " 公式：" + BASIS,
        },
    }
    return out


def status_text(state: Mapping[str, Any]) -> str:
    """给 solve_2d.diagnostics 的一句话中文状态。"""
    st = str(state.get("status") or "not_requested")
    if st == "ok":
        parts = [str(c.get("detail") or "")
                 for c in (state.get("checks") or []) if isinstance(c, Mapping)]
        return "JTG 3362 §6.3 斜截面抗裂：" + "；".join(parts)
    if st == "refused":
        return "JTG 3362 §6.3 斜截面抗裂整章拒绝：" + str(state.get("note") or "")
    if st == "not_applicable":
        return "JTG 3362 §6.3 斜截面抗裂不适用：" + str(state.get("note") or "")
    return "JTG 3362 §6.3 斜截面抗裂：" + str(state.get("note") or "未请求")
