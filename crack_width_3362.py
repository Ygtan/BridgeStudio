"""JTG 3362-2018 §6.4 钢筋混凝土 / B 类预应力混凝土受弯裂缝宽度（2D，opt-in）。

RC 受弯构件（§6.4.3 / 6.4.4-2 / 6.4.5-1 / 表 6.4.2）::

    W_cr = C1 · C2 · C3 · (σ_ss / E_s) · (c + d) / (0.30 + 1.4 ρ_te)
    σ_ss = M_s / (0.87 · A_s · h0)
    C2   = 1 + 0.5 · M_l / M_s
    ρ_te = A_s / (2 · α_s · b)        （截断至 [0.01, 0.10]）

B 类预应力混凝土受弯构件（§6.4.3 / 6.4.4-11 / 6.4.4-12 / 6.4.4-5 / 表 6.4.2）::

    σ_ss = [M_s ± M_p2 − N_p0 (z − e_p)] / [(A_p + A_s) z]
    e    = e_p + (M_s ± M_p2) / N_p0
    z    = [0.87 − 0.12 (1 − γ'_f) (h0 / e)²] h0  （且 z ≤ 0.87 h0）
    W_cr = C1 · C2 · C3 · (σ_ss / E_p) · (c + d) / (0.30 + 1.4 ρ_te)

- ``M_s`` 取作用**频遇组合**并发设计状态（汽车不计冲击），``M_l`` 取**准永久组合**
  并发包络；C2 用两者包络极值配对，偏保守并在 note 中明确不是同一加载位置。
- ``c``>50 mm 取 50；``ρ_te`` 超界截断；RC 用 ``E_s`` 由 ``code_material.rebar``
  查表，B 类 PSC 用显式 ``E_p``（§6.4.3 条文说明：预应力构件 E_s 改为 E_p）。
- ``M_p2`` 取同批 ``res.psc_secondary``（TENDON 协同真跑分离）或
  ``RebarSpec2D.psc_crack.Mp2`` 显式值；两者皆无则整章拒绝，不补零。
- 参数（d、c、表面形状、环境类别、构件类型、N_p0/e_p/A_p/E_p/束种）随
  ``RebarSpec2D`` 持久化到工程 JSON，缺任一项整章中文拒绝、不补零、
  不按混凝土应力比替代；表 6.4.2 按束种选列（预应力螺纹钢筋 / 钢丝钢绞线）。
"""
from __future__ import annotations

from typing import Any, Mapping

SOURCE = "bridgestudio.crack_width_3362"
BASIS = ("JTG 3362-2018 §6.4.1、§6.4.3 式(6.4.3)、§6.4.4-2、"
         "§6.4.5-1、表 6.4.2（钢筋混凝土受弯构件）")
BASIS_PSC = ("JTG 3362-2018 §6.4.1、§6.4.3 式(6.4.3)、§6.4.4-11、"
             "§6.4.4-12、§6.4.4-5、§6.4.5-1、表 6.4.2（B 类预应力混凝土受弯构件）")
PSC_TYPES = {"strand": 1, "wire": 1, "threadbar": 0}

C1_BY_SURFACE = {"ribbed": 1.0, "plain": 1.4, "epoxy": 1.15}
C3_BY_MEMBER = {"beam": 1.0, "slab": 1.15}
# 表 6.4.2：(RC 构件 / 预应力螺纹钢筋 B 类 PSC, 钢丝或钢绞线 B 类 PSC) mm；None=禁止使用
W_LIMITS = {
    "I": (0.20, 0.10), "II": (0.20, 0.10),
    "III": (0.15, 0.10), "IV": (0.15, 0.10),
    "V": (0.10, None), "VI": (0.15, 0.10), "VII": (0.20, 0.10),
}


def _f(v: Any) -> float | None:
    try:
        x = float(v)
    except (TypeError, ValueError):
        return None
    return x if x == x and abs(x) != float("inf") else None


def _fmt(v: float | None, nd: int = 4) -> str:
    return "—" if v is None else f"{v:.{nd}f}"


def _has_prestress(spec: Any) -> bool:
    if getattr(spec, "prestresses", None) or getattr(spec, "tendons", None):
        return True
    for st in getattr(spec, "stages", None) or []:
        if getattr(st, "prestresses", None):
            return True
    return False


def _rc_params(rebar: Any, mat: Any) -> tuple[dict[str, Any], str | None]:
    """从 RebarSpec2D 与 MaterialDef 取齐 §6.4 所需参数；缺项返回中文原因。"""
    missing = []
    d = _f(getattr(rebar, "bar_diameter", None))
    c = _f(getattr(rebar, "cover", None))
    if d is None or d <= 0.0:
        missing.append("纵向受拉钢筋直径 d")
    if c is None or c < 0.0:
        missing.append("保护层厚度 c")
    grade = str(getattr(rebar, "grade_rebar", "") or "").strip().upper()
    if not grade:
        missing.append("纵筋牌号")
    As = _f(getattr(rebar, "As", None))
    h = _f(getattr(rebar, "h", None))
    b = _f(getattr(rebar, "b", None))
    as_ = _f(getattr(rebar, "as_", None))
    if As is None or As <= 0.0:
        missing.append("受拉钢筋面积 As")
    if h is None or b is None or as_ is None or h <= 0 or b <= 0 or as_ <= 0:
        missing.append("截面几何 h/b/as_")
    if missing:
        return {}, "缺 " + "、".join(missing) + "，整章拒绝，不补零"
    surface = str(getattr(rebar, "rebar_surface", "ribbed") or "ribbed").lower()
    member = str(getattr(rebar, "member_type", "beam") or "beam").lower()
    exposure = str(getattr(rebar, "exposure_class", "I") or "I").strip().upper()
    if surface not in C1_BY_SURFACE:
        return {}, f"钢筋表面形状 {surface!r} 未登记（仅 ribbed/plain/epoxy）"
    if member not in C3_BY_MEMBER:
        return {}, f"构件类型 {member!r} 未登记（仅 beam/slab）"
    if exposure not in W_LIMITS:
        return {}, f"环境类别 {exposure!r} 未登记（仅 I~VII）"
    try:
        from code_material import rebar as rebar_table
        Es = float(rebar_table(grade).Es) * 1e5  # ×10^5 MPa → MPa
    except KeyError as exc:
        return {}, str(exc)
    w_lim = W_LIMITS[exposure][0]
    return {
        "d": d, "c": min(c, 50.0), "As": As, "h": h, "b": b,
        "h0": h - as_, "as_": as_, "Es": Es,
        "C1": C1_BY_SURFACE[surface], "C3": C3_BY_MEMBER[member],
        "surface": surface, "member": member, "exposure": exposure,
        "grade": grade, "w_lim": w_lim,
        "concrete_grade": str(getattr(mat, "grade", "") or ""),
    }, None


def _states(res: Any, key: tuple[int, str], rule: str) -> list[float] | None:
    """取同一截面某并发规则的 |My| 列表（N·mm）；无并发状态时返回 None。"""
    if not (hasattr(res, "concurrent_section_states")
            and (getattr(res, "concurrent_combos", None) or {}).get("status") == "ok"):
        return None
    try:
        sts = res.concurrent_section_states(key, rule) or []
    except Exception:  # noqa: BLE001  缺状态时整章拒绝，不静默补零
        return None
    vals = [abs(float(st.components.get("My", 0.0)) * 1e3) for st in sts]
    return vals if vals else None


def evaluate(res: Any, spec: Any, *, use_concurrent: bool = True) -> dict[str, Any]:
    """产出 JTG 3362 §6.4 RC 受弯裂缝宽度验算字典；缺参整章中文拒绝。"""
    out: dict[str, Any] = {
        "source": SOURCE, "status": "not_requested", "basis": BASIS,
        "reasons": [], "rows": [], "checks": [], "unverified": [],
        "tables": {}, "note": "",
    }
    if not use_concurrent:
        out["status"] = "not_requested"
        out["note"] = "未请求裂缝宽度验算（use_concurrent=False）。"
        return out
    unverified: list[dict[str, Any]] = []
    if _has_prestress(spec):
        return _evaluate_psc(res, spec, out)

    final = getattr(res, "final_beam", None) or {}
    elem_by_id = {int(e.id): e for e in (getattr(spec, "elements", []) or [])}
    type_by_id = {int(t.id): t for t in (getattr(spec, "elem_types", []) or [])}
    mat_by_id = {int(m.id): m for m in (getattr(spec, "materials", []) or [])}

    rows: list[dict[str, Any]] = []
    reasons: list[str] = []
    seen_reason: set[str] = set()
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
            msg = f"单元类型 {t.id} 未挂配筋契约（含 d/c/牌号），裂缝宽度整章拒绝"
            if msg not in seen_reason:
                reasons.append(msg); seen_reason.add(msg)
            continue
        m = mat_by_id.get(int(getattr(t, "mat", 1)))
        p, why = _rc_params(rb, m)
        if why is not None:
            if why not in seen_reason:
                reasons.append(f"单元类型 {t.id}：{why}"); seen_reason.add(why)
            continue
        ms = _states(res, key, "frequent")
        ml = _states(res, key, "quasi")
        if not ms or not ml:
            msg = "缺频遇/准永久并发设计状态，不能按 JTG 3362 §6.4.1 计算裂缝宽度"
            if msg not in seen_reason:
                reasons.append(msg); seen_reason.add(msg)
            continue
        rho_te = min(0.10, max(0.01, p["As"] / (2.0 * p["as_"] * p["b"])))
        best: dict[str, Any] | None = None
        ml_max = max(ml)
        for m_s in ms:
            if m_s <= 0.0:
                continue
            sigma_ss = m_s / (0.87 * p["As"] * p["h0"])
            c2 = min(1.5, 1.0 + 0.5 * ml_max / m_s)
            w_cr = (p["C1"] * c2 * p["C3"] * (sigma_ss / p["Es"])
                    * ((p["c"] + p["d"]) / (0.30 + 1.4 * rho_te)))
            if best is None or w_cr > best["w_cr_mm"]:
                best = {
                    "elem": eid, "end": end, "Ms_kNm": m_s / 1e6,
                    "Ml_kNm": ml_max / 1e6, "sigma_ss_MPa": sigma_ss,
                    "C1": p["C1"], "C2": c2, "C3": p["C3"],
                    "rho_te": rho_te, "c_mm": p["c"], "d_mm": p["d"],
                    "Es_MPa": p["Es"], "w_cr_mm": w_cr,
                    "w_lim_mm": p["w_lim"], "ok": w_cr <= p["w_lim"],
                    "exposure": p["exposure"], "grade": p["grade"],
                }
        if best is not None:
            rows.append(best)

    if reasons:
        out["status"] = "refused"
        out["reasons"] = reasons
        out["note"] = "裂缝宽度章整章拒绝：" + "；".join(reasons[:3])
        return out
    if not rows:
        out["status"] = "not_applicable"
        out["note"] = "没有可验算的钢筋混凝土受弯截面（全截面受压或无 BEAM 截面）。"
        return out

    worst = max(rows, key=lambda r: r["w_cr_mm"])
    all_ok = all(r["ok"] for r in rows)
    out["status"] = "ok"
    out["rows"] = rows
    out["checks"] = [{
        "name": "RC 受弯构件最大裂缝宽度（JTG 3362 §6.4）",
        "status": "ok" if all_ok else "fail",
        "basis": BASIS,
        "detail": (f"最不利 E{worst['elem']}.{worst['end']} "
                   f"W_cr={worst['w_cr_mm']:.4f} mm ≤ "
                   f"限值 {worst['w_lim_mm']:.2f} mm（{worst['exposure']} 类环境，"
                   f"{len(rows)} 个梁端）" if all_ok else
                   f"最不利 E{worst['elem']}.{worst['end']} "
                   f"W_cr={worst['w_cr_mm']:.4f} mm > "
                   f"限值 {worst['w_lim_mm']:.2f} mm（{worst['exposure']} 类环境）"),
    }]
    out["unverified"] = unverified
    out["note"] = (
        "频遇组合 M_s 与准永久组合 M_l 包络极值配对计算 C2，偏保守、"
        "不保证来自同一加载位置；汽车不计冲击。B 类 PSC 裂缝宽度与"
        "钢束-混凝土协同仍未开展，见未验清单。")
    out["tables"] = {
        "crack_width_table": {
            "title": "钢筋混凝土受弯构件最大裂缝宽度（JTG 3362 §6.4.3）",
            "headers": ["单元", "端", "Ms (kN·m)", "Ml (kN·m)",
                        "σss (MPa)", "C1", "C2", "C3", "ρte",
                        "Wcr (mm)", "限值 (mm)", "结论"],
            "rows": [[r["elem"], r["end"], _fmt(r["Ms_kNm"], 2),
                      _fmt(r["Ml_kNm"], 2), _fmt(r["sigma_ss_MPa"], 1),
                      _fmt(r["C1"], 2), _fmt(r["C2"], 3), _fmt(r["C3"], 2),
                      _fmt(r["rho_te"], 4), _fmt(r["w_cr_mm"], 4),
                      _fmt(r["w_lim_mm"], 2), "满足" if r["ok"] else "不满足"]
                     for r in rows],
            "note": out["note"] + " 公式：" + BASIS,
        },
    }
    return out


def _psc_params(rb: Any, mat: Any) -> tuple[dict[str, Any], str | None]:
    """取齐 §6.4.4-11 / 表 6.4.2 的 B 类 PSC 参数；缺项返回中文原因。"""
    p, why = _rc_params(rb, mat)
    if why is not None:
        return {}, f"B 类 PSC 前置参数不全：{why}"
    psc = getattr(rb, "psc_crack", None)
    if not isinstance(psc, Mapping):
        return {}, ("缺 B 类 PSC 裂缝宽度契约 psc_crack"
                    "（需 Ap/Ep/Np0/ep/prestress_type）")
    missing = []
    ap = _f(psc.get("Ap"))
    ep = _f(psc.get("Ep"))
    np0 = _f(psc.get("Np0"))
    e_p = _f(psc.get("ep"))
    ptype = str(psc.get("prestress_type") or "").strip().lower()
    if ap is None or ap <= 0.0:
        missing.append("受拉区预应力筋面积 Ap")
    if ep is None or ep <= 0.0:
        missing.append("预应力筋弹性模量 Ep")
    if np0 is None or np0 <= 0.0:
        missing.append("消压合力 Np0（压为正）")
    if e_p is None:
        missing.append("Np0 至受拉筋合力点距离 ep")
    if ptype not in PSC_TYPES:
        missing.append("预应力筋类型 prestress_type（strand/wire/threadbar）")
    mp2 = _f(psc.get("Mp2"))
    if psc.get("Mp2") is not None and mp2 is None:
        missing.append("次弯矩 Mp2（N·m）")
    gamma_f = _f(psc.get("gamma_f", 0.0))
    if gamma_f is None or gamma_f < 0.0 or gamma_f > 1.0:
        missing.append("受压翼缘比 gamma_f（[0,1]，矩形为 0）")
    if missing:
        return {}, "缺 " + "、".join(missing) + "，整章拒绝，不补零"
    col = PSC_TYPES[ptype]
    w_lim = W_LIMITS[p["exposure"]][col]
    if w_lim is None:
        return {}, (f"{p['exposure']} 类环境下 {ptype} 预应力筋按表 6.4.2 "
                    "禁止采用 B 类预应力混凝土构件")
    out = dict(p)
    out.update({"Ap": ap, "Ep": ep, "Np0": np0, "ep": e_p,
                "Mp2_Nm": mp2, "gamma_f": gamma_f,
                "prestress_type": ptype, "w_lim": w_lim})
    return out, None


def _psc_mp2_for(res: Any, key: tuple[int, str],
                 p: Mapping[str, Any]) -> tuple[float | None, str]:
    """取同批 TENDON 协同分离次弯矩，或显式契约 Mp2；两者皆无返回 None。"""
    if p.get("Mp2_Nm") is not None:
        return float(p["Mp2_Nm"]), "显式契约 Mp2"
    sec = getattr(res, "psc_secondary", None) or {}
    if str(sec.get("status") or "") == "ok":
        for row in sec.get("rows") or []:
            if (int(row.get("elem", -1)), str(row.get("end", ""))) == key:
                return _f(row.get("Mp2_Nm")), "同批 psc_secondary 分离"
    return None, ("缺后张超静定次弯矩 M_p2：需开启 psc_secondary=True "
                  "（METHOD=TENDON 真跑分离）或在 psc_crack 显式给出 Mp2")


def _evaluate_psc(res: Any, spec: Any, out: dict[str, Any]) -> dict[str, Any]:
    """B 类 PSC 受弯构件最大裂缝宽度（§6.4.4-11 / 6.4.4-12 / 6.4.4-5）。"""
    out["basis"] = BASIS_PSC
    final = getattr(res, "final_beam", None) or {}
    elem_by_id = {int(e.id): e for e in (getattr(spec, "elements", []) or [])}
    type_by_id = {int(t.id): t for t in (getattr(spec, "elem_types", []) or [])}
    mat_by_id = {int(m.id): m for m in (getattr(spec, "materials", []) or [])}

    rows: list[dict[str, Any]] = []
    reasons: list[str] = []
    seen: set[str] = set()
    mp2_sources: set[str] = set()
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
            msg = (f"单元类型 {t.id} 未挂配筋契约"
                   "（含 d/c/牌号与 psc_crack），裂缝宽度整章拒绝")
            if msg not in seen:
                reasons.append(msg); seen.add(msg)
            continue
        m = mat_by_id.get(int(getattr(t, "mat", 1)))
        p, why = _psc_params(rb, m)
        if why is not None:
            if why not in seen:
                reasons.append(f"单元类型 {t.id}：{why}"); seen.add(why)
            continue
        ms = _states(res, key, "frequent")
        ml = _states(res, key, "quasi")
        if not ms or not ml:
            msg = "缺频遇/准永久并发设计状态，不能按 JTG 3362 §6.4.1 计算裂缝宽度"
            if msg not in seen:
                reasons.append(msg); seen.add(msg)
            continue
        mp2_nm, src = _psc_mp2_for(res, key, p)
        if mp2_nm is None:
            if src not in seen:
                reasons.append(f"E{eid}.{end}：{src}"); seen.add(src)
            continue
        mp2_sources.add(src)
        m_s = max(ms)                       # N·mm（频遇不利幅值）
        m_l = max(ml)                       # N·mm（准永久不利幅值）
        # §6.4.4 注：M_p2 与 M_s 同向取正、反向取负；按最不利同向叠加，
        # 与 RC 章 C2 的保守配对口径一致，并在 note 中声明。
        m_eff = m_s + abs(mp2_nm) * 1e3     # N·mm
        e_mm = p["ep"] + m_eff / p["Np0"]   # §6.4.4-12，mm
        if e_mm <= 0.0:
            msg = (f"E{eid}.{end}：式(6.4.4-12) 计算 e={e_mm:.3f} mm ≤ 0，"
                   "不满足开裂截面内力臂模式，整章拒绝不补零")
            if msg not in seen:
                reasons.append(msg); seen.add(msg)
            continue
        h0 = p["h0"]
        z = (0.87 - 0.12 * (1.0 - p["gamma_f"]) * (h0 / e_mm) ** 2) * h0
        z = min(0.87 * h0, z)               # §6.4.4-5：z 不大于 0.87 h0
        if z <= 0.0:
            msg = (f"E{eid}.{end}：式(6.4.4-5) 计算 z={z:.3f} mm ≤ 0，"
                   "整章拒绝不补零")
            if msg not in seen:
                reasons.append(msg); seen.add(msg)
            continue
        sigma_ss = (m_eff - p["Np0"] * (z - p["ep"])) / ((p["Ap"] + p["As"]) * z)
        c2 = min(1.5, 1.0 + 0.5 * m_l / m_s)
        rho_te = min(0.10, max(0.01, p["As"] / (2.0 * p["as_"] * p["b"])))
        # 未消压时 σss≤0，裂缝宽度取 0（不出现负裂缝宽度）
        w_cr = 0.0 if sigma_ss <= 0.0 else (
            p["C1"] * c2 * p["C3"] * (sigma_ss / p["Ep"])
            * ((p["c"] + p["d"]) / (0.30 + 1.4 * rho_te)))
        rows.append({
            "elem": eid, "end": end, "Ms_kNm": m_s / 1e6,
            "Mp2_kNm": mp2_nm / 1e3, "Meff_kNm": m_eff / 1e6,
            "Ml_kNm": m_l / 1e6, "Np0_kN": p["Np0"] / 1e3,
            "ep_mm": p["ep"], "e_mm": e_mm, "z_mm": z,
            "sigma_ss_MPa": sigma_ss, "C1": p["C1"], "C2": c2, "C3": p["C3"],
            "rho_te": rho_te, "c_mm": p["c"], "d_mm": p["d"],
            "Ep_MPa": p["Ep"], "w_cr_mm": w_cr, "w_lim_mm": p["w_lim"],
            "ok": w_cr <= p["w_lim"], "exposure": p["exposure"],
            "grade": p["grade"], "prestress_type": p["prestress_type"],
            "mp2_source": src,
        })
    if reasons:
        out["status"] = "refused"
        out["reasons"] = reasons
        out["note"] = "B 类 PSC 裂缝宽度章整章拒绝：" + "；".join(reasons[:3])
        return out
    if not rows:
        out["status"] = "not_applicable"
        out["note"] = "没有可验算的 B 类 PSC 受弯截面（全截面受压或无 BEAM 截面）。"
        return out

    worst = max(rows, key=lambda r: r["w_cr_mm"])
    all_ok = all(r["ok"] for r in rows)
    out["status"] = "ok"
    out["rows"] = rows
    out["checks"] = [{
        "name": "B 类预应力混凝土受弯构件最大裂缝宽度（JTG 3362 §6.4.4-11）",
        "status": "ok" if all_ok else "fail",
        "basis": BASIS_PSC,
        "detail": (f"最不利 E{worst['elem']}.{worst['end']} "
                   f"W_cr={worst['w_cr_mm']:.4f} mm ≤ "
                   f"限值 {worst['w_lim_mm']:.2f} mm（{worst['exposure']} 类环境，"
                   f"{len(rows)} 个梁端）" if all_ok else
                   f"最不利 E{worst['elem']}.{worst['end']} "
                   f"W_cr={worst['w_cr_mm']:.4f} mm > "
                   f"限值 {worst['w_lim_mm']:.2f} mm（{worst['exposure']} 类环境）"),
    }]
    out["unverified"] = [{
        "key": "psc_fatigue", "name": "PSC 疲劳验算",
        "status": "not_supported",
        "reason": ("本裂缝宽度章不含疲劳；PSC 应力幅与显式 S-N Miner 见 2D "
                   "opt-in 疲劳通道（fatigue_d60 / fatigue_sn），非规范验算。")},
    ]
    out["note"] = (
        "B 类 PSC 按 §6.4.4-11 计算开裂截面受拉钢筋应力增量 σss，"
        "E_p 代替 E_s，表 6.4.2 按束种选列；M_p2 来源："
        + "、".join(sorted(mp2_sources))
        + "；M_p2 与 M_s 按最不利同向叠加（§6.4.4 注，偏保守），"
        "C2 用频遇/准永久包络极值配对、不保证同一加载位置；"
        "ρ_te 按 §6.4.5-1 仅取普通受拉钢筋 A_s，未把 A_p 并入有效配筋率；"
        "不含 PSC 疲劳；A 类/全预应力正截面抗裂见 crack_resistance_3362 §6.3，未与 Midas 裂缝宽度逐值对拍。")
    out["tables"] = {
        "crack_width_table": {
            "title": "B 类预应力混凝土受弯构件最大裂缝宽度（JTG 3362 §6.4.4-11）",
            "headers": ["单元", "端", "Ms (kN·m)", "Mp2 (kN·m)",
                        "Np0 (kN)", "ep (mm)", "z (mm)", "σss (MPa)",
                        "C2", "ρte", "Wcr (mm)", "限值 (mm)", "结论"],
            "rows": [[r["elem"], r["end"], _fmt(r["Ms_kNm"], 2),
                      _fmt(r["Mp2_kNm"], 2), _fmt(r["Np0_kN"], 1),
                      _fmt(r["ep_mm"], 1), _fmt(r["z_mm"], 1),
                      _fmt(r["sigma_ss_MPa"], 1), _fmt(r["C2"], 3),
                      _fmt(r["rho_te"], 4), _fmt(r["w_cr_mm"], 4),
                      _fmt(r["w_lim_mm"], 2), "满足" if r["ok"] else "不满足"]
                     for r in rows],
            "note": out["note"] + " 公式：" + BASIS_PSC,
        },
    }
    return out


def status_text(state: Mapping[str, Any]) -> str:
    """给 solve_2d.diagnostics 的一句话中文状态。"""
    st = str(state.get("status") or "not_requested")
    if st == "ok":
        tag = ("B 类 PSC" if "6.4.4-11" in str(state.get("basis") or "")
               else "RC")
        return f"JTG 3362 §6.4 {tag}受弯裂缝宽度：" + str(state["checks"][0]["detail"])
    if st == "refused":
        return "JTG 3362 §6.4 裂缝宽度整章拒绝：" + str(state.get("note") or "")
    if st == "not_supported":
        return "JTG 3362 §6.4 B 类 PSC 裂缝宽度未开展：" + str(state.get("note") or "")
    return "JTG 3362 §6.4 裂缝宽度：" + str(state.get("note") or "未请求")
