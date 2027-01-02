"""PSC 三阶段可追溯应力与 JTG 3362 验算闭环整合层（2D，opt-in 输入驱动）。

审核意见要求「同一模型能给出张拉、成桥、运营三套可追溯应力」。本模块**不另算
一套力学**：它把仓库已有的分项损失、阶段累计力、同批并发组合与
``section_strength`` 的 JTG 3362 应力/承载力验算串成一条可审计链，每阶段
逐项记录数据来源，缺失输入一律进未验清单而不是补零或写「通过」。

三阶段口径
----------
* **张拉**：σcon 与短期损失（σl1/σl2/σl3/σl4）→ 张拉端有效预应力 P_t；
  消费 ``Solve2DResult.prestress_loss`` / ``prestress_stage_loss`` 同批明细。
* **成桥**：叠加后期损失（σl5 收缩徐变 / σl6 松弛）→ 成桥有效预应力 P_c；
  混凝土应力取 ``res.final_beam``（已含阶段累计等效预加力与二次效应）。
* **运营**：在成桥有效预应力基线上叠加 ``res.concurrent_combos`` 的
  基本/频遇/准永久并发设计内力，逐截面算上下缘应力、剪应力与承载力。

明确边界：本闭环不另建钢束-混凝土协同力学，也不把次内力分离纳入三阶段
应力追溯；RC 与 B 类 PSC 受弯裂宽见 `crack_width_3362.py`，TENDON 协同
主/次弯矩分离见 `psc_secondary_2d.py`（均须显式 opt-in），未配置时 B 类
PSC 裂缝宽度与疲劳仍进入未验清单；不宣称 Midas PSC 施工图级签章计算书。
"""
from __future__ import annotations

from typing import Any, Mapping

SOURCE = "bridgestudio.psc_closed_loop"
_SOFT_LOSSES = ("l1", "l2", "l3", "l4")
_LONG_LOSSES = ("l5", "l6")
_STAGE_KEYS = ("tension", "completion", "service")


def _f(v: Any) -> float | None:
    try:
        x = float(v)
    except (TypeError, ValueError):
        return None
    return x if x == x and abs(x) != float("inf") else None


def _fmt(v: float | None, nd: int = 2) -> str:
    return "—" if v is None else f"{v:.{nd}f}"


def _loss_values(loss_state: Mapping[str, Any] | None) -> dict[str, float]:
    """从同批分项损失明细取各 σli（Pa）；无明细返回空字典，不猜。"""
    out: dict[str, float] = {}
    if not isinstance(loss_state, Mapping):
        return out
    rows = loss_state.get("rows") or []
    for row in rows:
        if not isinstance(row, Mapping):
            continue
        for tag in (*_SOFT_LOSSES, *_LONG_LOSSES):
            val = _f(row.get(tag) or row.get("sigma_" + tag)
                     or row.get("SL" + tag[1:]))
            if val is not None and (tag not in out or abs(val) > abs(out[tag])):
                out[tag] = val
    for k in (*_SOFT_LOSSES, *_LONG_LOSSES):
        val = _f(loss_state.get("sigma_" + k) or loss_state.get(k))
        if val is not None:
            out[k] = val
    return out


def _tendon_sources(spec: Any) -> list[dict[str, Any]]:
    """列出模型里显式定义的钢束（非阶段 Prestress2D 与阶段 StagePrestressDef）。"""
    out: list[dict[str, Any]] = []
    for ps in getattr(spec, "prestresses", None) or []:
        out.append({
            "id": int(getattr(ps, "id", 0) or 0),
            "stage": "completion", "P": _f(getattr(ps, "P", None)),
            "Ap": _f(getattr(ps, "Ap", None)),
            "Ep": _f(getattr(ps, "Ep", None)),
            "loss_ref": int(getattr(ps, "loss_ref", 0) or 0),
            "method": str(getattr(ps, "method", "EQUIV") or "EQUIV"),
        })
    for st in getattr(spec, "stages", None) or []:
        sid = int(getattr(st, "id", 0) or 0)
        for ps in getattr(st, "prestresses", None) or []:
            out.append({
                "id": int(getattr(ps, "id", 0) or 0), "stage": sid,
                "P": _f(getattr(ps, "P", None)),
                "Ap": _f(getattr(ps, "Ap", None)),
                "Ep": _f(getattr(ps, "Ep", None)),
                "loss_ref": int(getattr(ps, "loss_ref", 0) or 0),
                "method": str(getattr(ps, "method", "EQUIV") or "EQUIV"),
            })
    return out


def _section_for(spec: Any, elem_id: int) -> Any:
    from strength_2d import _section_of

    elem = next((e for e in getattr(spec, "elements", []) or []
                 if int(getattr(e, "id", -1)) == int(elem_id)), None)
    if elem is None:
        return None
    et = int(getattr(elem, "etype", 0) or 0)
    tdef = next((t for t in getattr(spec, "elem_types", []) or []
                 if int(getattr(t, "id", -1)) == et), None)
    if tdef is None:
        return None
    mid = int(getattr(tdef, "mat", 1) or 1)
    mat = next((m for m in getattr(spec, "materials", []) or []
                if int(getattr(m, "id", -1)) == mid), None)
    if mat is None:
        return None
    sec, _why = _section_of(tdef, mat)
    return sec


def _stress_of(spec: Any, elem_id: int, forces: Mapping[str, float]) -> dict[str, Any]:
    try:
        sec = _section_for(spec, elem_id)
    except Exception:  # noqa: BLE001  缺显式 grade/AW/板厚时如实未验
        return {"status": "missing_section_params", "sigma_top": None,
                "sigma_bot": None, "tau": None, "util": None}
    if sec is None:
        return {"status": "missing_section_params", "sigma_top": None,
                "sigma_bot": None, "tau": None, "util": None}
    from section_strength import check

    r = check(sec, float(forces.get("N", 0.0)), float(forces.get("My", 0.0)),
              float(forces.get("Vz", 0.0)))
    return {"status": "ok", "sigma_top": r.sigma_top, "sigma_bot": r.sigma_bot,
            "tau": r.tau, "util": r.util, "control": r.control,
            "limit_desc": r.limit_desc}


def evaluate(spec: Any, res: Any, *, design_attributes: Mapping[str, Any] | None = None
             ) -> dict[str, Any]:
    """把张拉/成桥/运营三阶段应力与规范验算串成可追溯闭环。"""
    tendons = _tendon_sources(spec)
    loss_map = getattr(spec, "prestress_losses", None) or {}
    if not tendons and not loss_map:
        return {"source": SOURCE, "status": "not_applicable", "tendons": [],
                "stages": {}, "checks": [], "unverified": [], "tables": {}}

    loss_state = next(
        (s for s in (getattr(res, "prestress_stage_loss", None),
                     getattr(res, "prestress_loss", None))
         if isinstance(s, Mapping) and s.get("status") == "ok"), {})
    li = _loss_values(loss_state)
    short = sum(abs(li.get(k, 0.0)) for k in _SOFT_LOSSES)
    long_ = sum(abs(li.get(k, 0.0)) for k in _LONG_LOSSES)
    has_detail = bool(li)

    tendon_rows: list[dict[str, Any]] = []
    for t in tendons:
        lt = loss_map.get(t["loss_ref"])
        sig_con = _f(getattr(lt, "sigma_con", None)) if lt is not None else None
        ap = t["Ap"]
        p0 = t["P"]
        if sig_con is None and p0 is not None and ap and ap > 0.0:
            sig_con = p0 / ap
        usable_ap = bool(ap and ap > 0.0 and sig_con is not None)
        p_tension = (sig_con - short) * ap if usable_ap else p0
        p_complete = (sig_con - short - long_) * ap if usable_ap else None
        tendon_rows.append({
            "id": t["id"], "stage": t["stage"], "method": t["method"],
            "sigma_con": sig_con, "short_loss": short if has_detail else None,
            "long_loss": long_ if has_detail else None,
            "P_tension": p_tension, "P_completion": p_complete,
            "loss_detail": has_detail, "effective_from_sigma": usable_ap,
        })

    final_beam = getattr(res, "final_beam", None) or {}
    cc = getattr(res, "concurrent_combos", None) or {}
    sec_rows = sorted(final_beam)
    tension_rows = []
    completion_rows = []
    service_rows = []
    for key in sec_rows:
        eid, end = key
        g = final_beam[key]
        completion_rows.append({"elem": eid, "end": end, **_stress_of(spec, eid, g)})
        cell = ((cc.get("sections") or {}).get(f"{eid}.{end}") or {})
        ult = cell.get("ultimate") or {}
        if ult.get("max"):
            service_rows.append({"elem": eid, "end": end,
                                 **_stress_of(spec, eid, ult["max"])})
        if ult.get("min"):
            service_rows.append({"elem": eid, "end": end,
                                 **_stress_of(spec, eid, ult["min"])})
        # 张拉阶段应力仅在同批阶段累计力可用时给出，不把成桥态倒推成张拉态。
        sf = getattr(res, "prestress_stage_force", None) or {}
        if (sf.get("status") == "ok" and sf.get("rows")):
            src_key = f"{eid}.{end}"
            sf_row = next((r for r in sf["rows"]
                           if str(r.get("elem") or r.get("section")) == src_key), None)
            if sf_row is not None:
                tension_rows.append({
                    "elem": eid, "end": end,
                    **_stress_of(spec, eid, {
                        "N": _f(sf_row.get("N")) or 0.0,
                        "My": _f(sf_row.get("My")) or 0.0,
                        "Vz": _f(sf_row.get("Vz")) or 0.0})})

    checks: list[dict[str, Any]] = []
    if has_detail:
        checks.append({
            "name": "钢束有效预应力三阶段追溯",
            "status": "ok", "basis": "JTG 3362-2018 §6.2（分项损失同批明细）",
            "detail": f"短期损失 {short/1e6:.1f} MPa、长期损失 {long_/1e6:.1f} MPa",
        })
    if completion_rows:
        ok = [r for r in completion_rows if r["status"] == "ok"]
        checks.append({
            "name": "成桥态混凝土应力（量级判据 0.5fck）",
            "status": "ok" if ok else "not_verified",
            "basis": "JTG 3362-2018 §7.1.5（section_strength.check 同源）",
            "detail": f"{len(ok)}/{len(completion_rows)} 个梁端具备显式截面/牌号参数",
        })
    if service_rows:
        ok = [r for r in service_rows if r["status"] == "ok"]
        worst = max((r["util"] for r in ok), default=None)
        checks.append({
            "name": "运营基本组合并发应力",
            "status": "ok" if ok else "not_verified",
            "basis": "JTG D60-2015 §4.1.5 + JTG 3362-2018 §7.1.5",
            "detail": f"最大利用率 {_fmt(worst, 3)}（{len(ok)}/{len(service_rows)} 截面）",
        })

    unverified = [
        {"key": "crack_width", "name": "B 类 PSC 裂缝宽度验算",
         "status": "not_supported",
         "reason": ("本闭环未开展 B 类 PSC 裂缝宽度；需显式开启 "
                    "crack_width_2d + RebarSpec2D.psc_crack（N_p0/e_p/Ap/Ep/束种）"
                    "与 psc_secondary_2d（METHOD=TENDON 协同分离 M_p2），"
                    "不以 RC 公式或应力比替代。")},
        {"key": "tendon_concrete_bond", "name": "钢束-混凝土协同与次内力分离",
         "status": "not_supported",
         "reason": ("本闭环未把协同与次内力分离纳入三阶段应力追溯；"
                    "内核 METHOD=TENDON 已建 CABLE+RIGID_PIN 初应变协同，"
                    "可用 psc_secondary_2d opt-in 真跑仅预应力工况分离 M_p2，"
                    "EQUIV 与阶段束仍不开展。")},
        {"key": "psc_fatigue", "name": "PSC 疲劳验算",
         "status": "not_supported",
         "reason": ("本闭环不含疲劳应力幅/循环次数；PSC 受拉预应力筋+普通钢筋"
                    "应力幅与显式 S-N Miner 见 2D opt-in 疲劳通道（fatigue_d60 / "
                    "fatigue_sn，需 psc_crack 的 Ap/Np0/ep 与 psc_secondary 或显式 "
                    "Mp2）；JTG 3362-2018 未设混凝土疲劳验算专章，不构成规范验算。")},
        {"key": "anticrack", "name": "正截面/斜截面抗裂验算（全预应力 / A / B 类）",
         "status": "not_supported",
         "reason": ("本闭环不含 JTG 3362 §6.3 抗裂；正截面见 2D opt-in "
                    "crack_resistance_3362（psc_crack 给 Np0/e_p0_mm/"
                    "crack_class，全预应力另需 fabrication，全预应力/A 类需"
                    "同批频遇/准永久并发状态；B 类按 §6.3.1 第 1 款 3) 判"
                    "结构自重下不消压，另需非阶段、仅结构自重的独立内核"
                    "工况，见 self_weight_state_2d）；斜截面主拉应力见 2D "
                    "opt-in shear_crack_3362（psc_crack[\"oblique\"] 显式给 "
                    "b/S0/I0/y0/σ_cy/τ_bend）。")},
    ]
    if not has_detail:
        unverified.insert(0, {
            "key": "loss_detail", "name": "分项预应力损失明细",
            "status": "not_verified",
            "reason": "本次未请求 loss_detail / stage_force_detail，"
                      "只按模型参数追溯张拉力，不虚构损失数值。"})
    if not tension_rows:
        unverified.append({
            "key": "tension_stage_stress", "name": "张拉阶段混凝土应力",
            "status": "not_verified",
            "reason": "缺同批阶段累计力明细，不以成桥态倒推张拉态。"})

    return {
        "source": SOURCE,
        "status": "ok" if (tendon_rows and has_detail) else "partial",
        "tendons": tendon_rows,
        "stages": {
            "tension": {"source": "Solve2DResult.prestress_stage_force",
                        "rows": tension_rows},
            "completion": {"source": "Solve2DResult.final_beam",
                           "rows": completion_rows},
            "service": {"source": "Solve2DResult.concurrent_combos",
                        "rows": service_rows},
        },
        "checks": checks, "unverified": unverified,
        "traceability": {
            "tension": "P_t = (σcon − Σσl1..l4)·Ap；明细来自同批分项损失",
            "completion": "P_c = (σcon − Σσl1..l6)·Ap；混凝土应力来自成桥态 final_beam",
            "service": "成桥有效预应力 + JTG 并发设计组合（基本/频遇/准永久）",
        },
        "tables": _tables(tendon_rows, tension_rows, completion_rows,
                          service_rows, checks, unverified),
    }


def _stress_table(rows: list[dict[str, Any]], title: str, source: str) -> dict[str, Any]:
    return {
        "title": title,
        "headers": ["单元", "端", "上缘 σ (MPa)", "下缘 σ (MPa)",
                    "τ (MPa)", "利用率", "状态"],
        "rows": [[r["elem"], r["end"], _fmt(r.get("sigma_top")),
                  _fmt(r.get("sigma_bot")), _fmt(r.get("tau")),
                  _fmt(r.get("util"), 3),
                  "已算" if r["status"] == "ok" else "未算（缺截面/牌号参数）"]
                 for r in rows],
        "note": f"数据来源：{source}；正应力以受拉为正、受压为负；"
                "混凝土压应力 0.5fck 为 JTG 3362 量级判据，非钢筋/混凝土协同设计值。",
    }


def _tables(tendons: list[dict[str, Any]], tension: list[dict[str, Any]],
            completion: list[dict[str, Any]], service: list[dict[str, Any]],
            checks: list[dict[str, Any]], unverified: list[dict[str, Any]]
            ) -> dict[str, dict[str, Any]]:
    return {
        "psc_loss_trace_table": {
            "title": "PSC 三阶段有效预应力追溯",
            "headers": ["束号", "阶段/张拉阶段", "张拉方式", "σcon (MPa)",
                        "短期损失 (MPa)", "长期损失 (MPa)",
                        "张拉端 P (kN)", "成桥 P (kN)", "明细"],
            "rows": [[t["id"], t["stage"], t["method"],
                      _fmt(t["sigma_con"] / 1e6 if t["sigma_con"] is not None else None),
                      _fmt(t["short_loss"] / 1e6 if t["short_loss"] is not None else None),
                      _fmt(t["long_loss"] / 1e6 if t["long_loss"] is not None else None),
                      _fmt(t["P_tension"] / 1e3 if t["P_tension"] is not None else None),
                      _fmt(t["P_completion"] / 1e3 if t["P_completion"] is not None else None),
                      "同批明细" if t["loss_detail"] else "未请求明细"]
                     for t in tendons],
            "note": ("未请求分项损失明细时只追溯张拉控制力，不虚构 σli 数值；"
                     "未给 Ap 时成桥有效力留「—」，不把张拉力当作已扣损失。"),
        },
        "psc_tension_stress_table": _stress_table(
            tension, "张拉阶段混凝土应力", "Solve2DResult.prestress_stage_force"),
        "psc_completion_stress_table": _stress_table(
            completion, "成桥态混凝土应力", "Solve2DResult.final_beam"),
        "psc_service_stress_table": _stress_table(
            service, "运营基本组合并发应力", "Solve2DResult.concurrent_combos"),
        "psc_checks_table": {
            "title": "PSC 闭环验算与未验清单",
            "headers": ["项目", "状态", "依据", "说明"],
            "rows": ([[c["name"], c["status"], c["basis"], c["detail"]]
                      for c in checks]
                     + [[u["name"], u["status"], "未开展", u["reason"]]
                        for u in unverified]),
            "note": "未验项与未开展验算逐项列出，不混入校核通过统计。",
        },
    }
