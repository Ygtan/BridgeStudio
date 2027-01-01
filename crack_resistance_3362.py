"""JTG 3362-2018 §6.3.1 / §6.3.2 预应力混凝土受弯构件正截面抗裂验算（2D，opt-in）。

规范条文（逐条对照）
--------------------
§6.3.1 第 1 款 正截面混凝土拉应力：

* 全预应力混凝土构件（式 6.3.1-1 / 6.3.1-2）::

      预制构件                       σ_st − 0.85 σ_pc ≤ 0
      分段浇筑或砂浆接缝的纵向分块构件  σ_st − 0.80 σ_pc ≤ 0

* A 类预应力混凝土构件（式 6.3.1-3 / 6.3.1-4）::

      作用频遇组合    σ_st − σ_pc ≤ 0.7 f_tk
      作用准永久组合  σ_lt − σ_pc ≤ 0

§6.3.2 抗裂验算截面边缘混凝土法向拉应力::

    σ_st = M_s / W_0        （式 6.3.2-1，作用频遇组合弯矩）
    σ_lt = M_l / W_0        （式 6.3.2-2，作用准永久组合弯矩）

§6.1.6 扣除全部预应力损失后的预加力在抗裂验算边缘产生的混凝土预压应力::

    σ_pc(上缘) = N_p0 / A_0 − N_p0 · e_p0 / W_0上
    σ_pc(下缘) = N_p0 / A_0 + N_p0 · e_p0 / W_0下

契约（沿用 ``RebarSpec2D.psc_crack`` 字典，只取本项用到的键）
------------------------------------------------------------
``Np0``
    扣除全部预应力损失后的预加力（N，压为正）—— 与裂缝宽度章同一个量。
``e_p0_mm``
    N_p0 作用点至换算截面重心的距离（mm，向下缘为正）。
``crack_class``
    ``"full"``（全预应力）/ ``"A"``（A 类）。``"B"`` 类按 §6.3.1 第 1 款
    3) 只有「结构自重作用下控制截面受拉边缘不得消压」一条，需结构自重
    单独状态，本模块未开展、整章如实拒绝，不当作 A 类算。
``fabrication``
    ``"precast"``（预制，0.85）/ ``"segmental"``（分段浇筑或砂浆接缝的
    纵向分块，0.80）；仅全预应力类别需要。规范对全预应力只列这两类工艺，
    不替使用方猜测。

边界（如实登记，不升格）
------------------------
* 截面只取同批 ``ElemTypeDef`` 的 A / WT / WB（m / m³），**不做孔道换算
  截面折减**：A_0 / W_0 以模型截面代替；后张法预施应力阶段改用净截面
  W_n 的注（§6.3.2 注）同样未单独建模。
* 斜截面主拉应力 σ_tp（§6.3.3）不在本模块：见 opt-in `shear_crack_3362`
  （psc_crack["oblique"] 显式给 b/S0/I0/y0/σ_cy/τ_bend）；**不按腹板平均
  剪应力 V/AW 冒充主拉应力**。
* B 类「结构自重作用下控制截面受拉边缘不得消压」（§6.3.1 第 1 款 3)）
  未开展；B 类裂缝宽度见 ``crack_width_3362``。
* 只消费同批并发组合（频遇 / 准永久，汽车不计冲击）；无并发状态整章拒绝，
  不按单一包络或标准组合代替。
* 未与 Midas PSC 抗裂验算逐值对拍。
"""
from __future__ import annotations

from typing import Any, Mapping

import code_material as cm

SOURCE = "bridgestudio.crack_resistance_3362"
BASIS = ("JTG 3362-2018 §6.3.1 第 1 款（式 6.3.1-1 ~ 6.3.1-4）、"
         "§6.3.2（式 6.3.2-1 / 6.3.2-2）、§6.1.6（σ_pc）、表 3.1.3（f_tk）")
BASIS_FULL_PRECAST = (
    "JTG 3362-2018 §6.3.1 第 1 款 1) 式(6.3.1-1)（全预应力·预制，"
    "σ_st − 0.85 σ_pc ≤ 0）、§6.3.2、§6.1.6")
BASIS_FULL_SEGMENTAL = (
    "JTG 3362-2018 §6.3.1 第 1 款 1) 式(6.3.1-2)（全预应力·分段浇筑或"
    "砂浆接缝纵向分块，σ_st − 0.80 σ_pc ≤ 0）、§6.3.2、§6.1.6")
BASIS_A = (
    "JTG 3362-2018 §6.3.1 第 1 款 2) 式(6.3.1-3)（频遇 σ_st − σ_pc ≤ "
    "0.7 f_tk）与式(6.3.1-4)（准永久 σ_lt − σ_pc ≤ 0）、§6.3.2、§6.1.6")

#: 全预应力 σ_pc 折减系数：预制 0.85（式 6.3.1-1）、分段浇筑或砂浆接缝
#: 纵向分块 0.80（式 6.3.1-2）。规范对全预应力只列这两类工艺。
FULL_PC_FACTOR = {"precast": 0.85, "segmental": 0.80}
CLASSES = ("full", "a")
CLASS_LABEL = {"full": "全预应力", "a": "A 类"}

_TOL = 1e-9          # MPa 级比较容差（只吸收浮点舍入，不放宽判据）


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
    """从 ``RebarSpec2D.psc_crack`` 与材料取 §6.3 所需参数；缺项中文原因。"""
    psc = getattr(rb, "psc_crack", None)
    if not isinstance(psc, Mapping):
        return {}, ("缺 PSC 抗裂契约 psc_crack（需 Np0 / e_p0_mm / "
                    "crack_class，全预应力另需 fabrication）")
    missing: list[str] = []
    np0 = _f(psc.get("Np0"))
    if np0 is None or np0 <= 0.0:
        missing.append("扣除全部预应力损失后的预加力 Np0（N，压为正）")
    e_p0 = _f(psc.get("e_p0_mm"))
    if e_p0 is None:
        missing.append("预加力偏心距 e_p0_mm（mm，向下缘为正）")
    cls_raw = str(psc.get("crack_class") or "").strip()
    cls = cls_raw.lower()
    if cls == "b":
        return {}, ("B 类预应力构件按 §6.3.1 第 1 款 3) 仅要求结构自重作用下"
                    "控制截面受拉边缘不得消压（需结构自重单独状态），"
                    "本模块未开展；B 类裂缝宽度见 §6.4 裂缝宽度章")
    if cls not in CLASSES:
        missing.append("预应力度类别 crack_class（\"full\" 全预应力或 \"A\" A 类）")
    fab = str(psc.get("fabrication") or "").strip().lower()
    if cls == "full" and fab not in FULL_PC_FACTOR:
        missing.append("全预应力制作工艺 fabrication（\"precast\" 取 0.85 或 "
                       "\"segmental\" 取 0.80）")
    if cls == "a" and fab and fab not in FULL_PC_FACTOR:
        missing.append("fabrication 取值未登记（仅 precast / segmental）")
    if missing:
        return {}, "缺 " + "、".join(missing) + "，整章拒绝，不补零"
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
    return {"Np0": np0, "e_p0_mm": e_p0, "class": cls, "fabrication": fab,
            "ftk": ftk, "concrete_grade": grade}, None


def _section_props(t: Any, mat: Any) -> tuple[dict[str, float], str | None]:
    """取截面 A / WT / WB（ElemTypeDef 的 m / m³ → mm² / mm³）。"""
    A = _f(getattr(t, "A", None))
    WT = _f(getattr(t, "WT", None))
    WB = _f(getattr(t, "WB", None))
    missing = []
    if A is None or A <= 0.0:
        missing.append("截面积 A")
    if WT is None or WT <= 0.0 or WB is None or WB <= 0.0:
        missing.append("上/下缘截面模量 WT、WB")
    if missing:
        return {}, ("缺 " + "、".join(missing) + "（抗裂验算 σ_st=M/W、"
                    "σ_pc=Np0/A±Np0·e_p0/W 的分母），不按轴应力退化")
    return {"A_mm2": A * 1e6, "WT_mm3": WT * 1e9, "WB_mm3": WB * 1e9}, None


def _my_states(res: Any, key: tuple[int, str], rule: str) -> list[float] | None:
    """取同一截面某并发规则的 **带符号** My 列表（N·mm）；无状态返回 None。

    抗裂验算要区分受拉边缘（上缘 / 下缘），故保留弯矩符号——与
    ``crack_width_3362._states`` 取 |My| 的用法不同。
    """
    if not (hasattr(res, "concurrent_section_states")
            and (getattr(res, "concurrent_combos", None) or {}).get("status") == "ok"):
        return None
    try:
        sts = res.concurrent_section_states(key, rule) or []
    except Exception:  # noqa: BLE001  缺状态时整章拒绝，不静默补零
        return None
    vals = [float(st.components.get("My", 0.0)) * 1e3 for st in sts]
    return vals if vals else None


def evaluate(res: Any, spec: Any, *, use_concurrent: bool = True) -> dict[str, Any]:
    """产出 JTG 3362 §6.3 正截面抗裂验算字典；缺参整章中文拒绝。"""
    out: dict[str, Any] = {
        "source": SOURCE, "status": "not_requested", "basis": BASIS,
        "reasons": [], "rows": [], "checks": [], "unverified": [],
        "tables": {}, "note": "",
    }
    if not use_concurrent:
        out["status"] = "not_requested"
        out["note"] = "未请求正截面抗裂验算（use_concurrent=False）。"
        return out
    if not _has_prestress(spec):
        out["status"] = "not_applicable"
        out["note"] = ("模型未定义预应力束：§6.3 抗裂验算只适用于预应力混凝土"
                       "受弯构件，普通钢筋混凝土构件按 §6.4 裂缝宽度控制。")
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
                    "正截面抗裂整章拒绝")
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
        ms = _my_states(res, key, "frequent")
        if not ms:
            _reason("缺频遇并发设计状态，不能按 JTG 3362 §6.3.2-1 计算 σ_st")
            continue
        ml = None
        if p["class"] == "a":
            ml = _my_states(res, key, "quasi")
            if not ml:
                _reason("缺准永久并发设计状态，A 类式(6.3.1-4) σ_lt − σ_pc ≤ 0 "
                        "无法验算")
                continue

        A, WT, WB = sp["A_mm2"], sp["WT_mm3"], sp["WB_mm3"]
        np0, e0 = p["Np0"], p["e_p0_mm"]
        spc_bot = np0 / A + np0 * e0 / WB        # MPa，压为正
        spc_top = np0 / A - np0 * e0 / WT
        # 边缘法向拉应力：各并发状态逐状态取上下缘，再取包络（拉为正，只计拉）
        st_bot = max(0.0, max(m_ / WB for m_ in ms))
        st_top = max(0.0, max(-m_ / WT for m_ in ms))

        if p["class"] == "full":
            k = FULL_PC_FACTOR[p["fabrication"]]
            lim_f = 0.0
            ctrl_bot = st_bot - k * spc_bot
            ctrl_top = st_top - k * spc_top
            ctrl_f = max(ctrl_bot, ctrl_top)
            edge_f = "下缘" if ctrl_bot >= ctrl_top else "上缘"
            ctrl_q = lim_q = edge_q = None
            basis = (BASIS_FULL_PRECAST if p["fabrication"] == "precast"
                     else BASIS_FULL_SEGMENTAL)
            ok = ctrl_f <= lim_f + _TOL
        else:
            k = 1.0
            lim_f = 0.7 * p["ftk"]
            ctrl_bot = st_bot - spc_bot
            ctrl_top = st_top - spc_top
            ctrl_f = max(ctrl_bot, ctrl_top)
            edge_f = "下缘" if ctrl_bot >= ctrl_top else "上缘"
            sl_bot = max(0.0, max(m_ / WB for m_ in (ml or [])))
            sl_top = max(0.0, max(-m_ / WT for m_ in (ml or [])))
            q_bot = sl_bot - spc_bot
            q_top = sl_top - spc_top
            ctrl_q = max(q_bot, q_top)
            edge_q = "下缘" if q_bot >= q_top else "上缘"
            lim_q = 0.0
            basis = BASIS_A
            ok = (ctrl_f <= lim_f + _TOL) and (ctrl_q <= lim_q + _TOL)

        rows.append({
            "elem": eid, "end": end, "crack_class": p["class"],
            "fabrication": p["fabrication"] or "—",
            "Np0_kN": np0 / 1e3, "e_p0_mm": e0,
            "A_mm2": A, "WT_mm3": WT, "WB_mm3": WB,
            "ftk_MPa": p["ftk"], "concrete_grade": p["concrete_grade"],
            "k_pc": k,
            "sigma_pc_top_MPa": spc_top, "sigma_pc_bot_MPa": spc_bot,
            "sigma_st_top_MPa": st_top, "sigma_st_bot_MPa": st_bot,
            "sigma_lt_top_MPa": (max(0.0, max(-m_ / WT for m_ in ml))
                                 if ml is not None else None),
            "sigma_lt_bot_MPa": (max(0.0, max(m_ / WB for m_ in ml))
                                 if ml is not None else None),
            "ctrl_freq_MPa": ctrl_f, "ctrl_freq_edge": edge_f,
            "limit_freq_MPa": lim_f,
            "ctrl_quasi_MPa": ctrl_q, "ctrl_quasi_edge": edge_q,
            "limit_quasi_MPa": lim_q,
            "ok": bool(ok), "basis": basis,
        })

    if reasons:
        out["status"] = "refused"
        out["reasons"] = reasons
        out["note"] = "正截面抗裂章整章拒绝：" + "；".join(reasons[:3])
        return out
    if not rows:
        out["status"] = "not_applicable"
        out["note"] = "没有可验算抗裂的预应力混凝土受弯梁端截面。"
        return out

    # 判定条目按类别（全预应力 / A 类）各一条，名称稳定供 B-8 血缘族注册
    checks: list[dict[str, Any]] = []
    check_names = {
        "full": "全预应力混凝土受弯构件正截面抗裂（JTG 3362 §6.3.1）",
        "a": "A 类预应力混凝土受弯构件正截面抗裂（JTG 3362 §6.3.1）",
    }
    for cls in ("full", "a"):
        grp = [r for r in rows if r["crack_class"] == cls]
        if not grp:
            continue
        all_ok = all(r["ok"] for r in grp)
        worst = max(grp, key=lambda r: max(
            r["ctrl_freq_MPa"] - r["limit_freq_MPa"],
            (r["ctrl_quasi_MPa"] - r["limit_quasi_MPa"])
            if r["ctrl_quasi_MPa"] is not None else -1e300))
        e, ed = worst["elem"], worst["end"]
        if cls == "full":
            proc = ("预制 0.85" if worst["fabrication"] == "precast"
                    else "分段浇筑 0.80")
            st_edge = (worst["sigma_st_top_MPa"]
                       if worst["ctrl_freq_edge"] == "上缘"
                       else worst["sigma_st_bot_MPa"])
            detail = (
                f"全预应力（{proc}）：最不利 E{e}.{ed} "
                f"σst={st_edge:.2f} MPa，"
                f"σst−{worst['k_pc']:g}σpc={worst['ctrl_freq_MPa']:.3f} MPa "
                + ("≤ 0" if worst["ok"] else "> 0")
                + f"（{len(grp)} 个梁端）")
        else:
            detail = (
                f"A 类：最不利 E{e}.{ed} 频遇 σst−σpc="
                f"{worst['ctrl_freq_MPa']:.3f} MPa "
                f"{'≤' if worst['ctrl_freq_MPa'] <= worst['limit_freq_MPa'] + _TOL else '>'} "
                f"0.7f_tk={worst['limit_freq_MPa']:.3f} MPa；准永久 σlt−σpc="
                f"{worst['ctrl_quasi_MPa']:.3f} MPa "
                f"{'≤' if worst['ctrl_quasi_MPa'] <= worst['limit_quasi_MPa'] + _TOL else '>'} 0"
                f"（{len(grp)} 个梁端）")
        checks.append({
            "name": check_names[cls],
            "status": "ok" if all_ok else "fail",
            "basis": worst["basis"],
            "detail": detail,
        })

    out["status"] = "ok"
    out["rows"] = rows
    out["checks"] = checks
    out["unverified"] = [
        {"key": "shear_anticrack",
         "name": "斜截面抗裂验算（主拉应力 σ_tp，§6.3.3）",
         "status": "not_supported",
         "reason": ("本层只做正截面抗裂；斜截面主拉应力见 2D opt-in "
                    "shear_crack_3362（psc_crack[\"oblique\"] 显式给 "
                    "b/S0/I0/y0/σ_cy/τ_bend）；不按腹板平均剪应力 V/AW "
                    "冒充主拉应力。")},
        {"key": "b_class_decompression",
         "name": "B 类结构自重作用下受拉边缘不得消压（§6.3.1 第 1 款 3)）",
         "status": "not_supported",
         "reason": ("需结构自重单独状态与 B 类截面契约；B 类允许开裂，"
                    "其裂缝宽度见 §6.4 裂缝宽度章。")},
    ]
    out["note"] = (
        "σ_st=M_s/W_0、σ_lt=M_l/W_0 取同批频遇/准永久并发状态逐状态包络"
        "（汽车不计冲击）；σ_pc=Np0/A_0 ± Np0·e_p0/W_0 取扣除全部损失后的"
        "预加力；A_0/W_0 以模型 ElemTypeDef 的 A/WT/WB 代替（不做孔道换算"
        "截面折减）；f_tk 按 JTG 3362 表 3.1.3；斜截面主拉应力见 "
        "shear_crack_3362 §6.3.3；不含 B 类自重不消压，未与 Midas PSC "
        "抗裂逐值对拍。")
    out["tables"] = {
        "crack_resistance_table": {
            "title": "预应力混凝土受弯构件正截面抗裂验算（JTG 3362 §6.3.1）",
            "headers": ["单元", "端", "类别", "σpc上 (MPa)", "σpc下 (MPa)",
                        "σst上 (MPa)", "σst下 (MPa)", "σlt上 (MPa)",
                        "σlt下 (MPa)", "频遇控制 (MPa)", "频遇限值 (MPa)",
                        "准永久控制 (MPa)", "准永久限值 (MPa)", "结论"],
            "rows": [[
                r["elem"], r["end"],
                CLASS_LABEL[r["crack_class"]]
                + (f"·{r['fabrication']}" if r["fabrication"] != "—" else ""),
                _fmt(r["sigma_pc_top_MPa"]), _fmt(r["sigma_pc_bot_MPa"]),
                _fmt(r["sigma_st_top_MPa"]), _fmt(r["sigma_st_bot_MPa"]),
                _fmt(r["sigma_lt_top_MPa"]), _fmt(r["sigma_lt_bot_MPa"]),
                _fmt(r["ctrl_freq_MPa"], 3), _fmt(r["limit_freq_MPa"], 3),
                _fmt(r["ctrl_quasi_MPa"], 3), _fmt(r["limit_quasi_MPa"], 3),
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
        return "JTG 3362 §6.3 正截面抗裂：" + "；".join(parts)
    if st == "refused":
        return "JTG 3362 §6.3 正截面抗裂整章拒绝：" + str(state.get("note") or "")
    if st == "not_applicable":
        return "JTG 3362 §6.3 正截面抗裂不适用：" + str(state.get("note") or "")
    return "JTG 3362 §6.3 正截面抗裂：" + str(state.get("note") or "未请求")
