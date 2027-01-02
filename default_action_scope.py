"""默认链的设计作用清单、未验清单与温度/沉降/风并发组合扩展。

背景：审核意见要求「默认组合纳入温度/沉降/风/疲劳/抗震」，且**未做项必须
进入未验清单，不能靠 info 混进通过统计**。本模块把这件事拆成两层，不修改
``live_state_concurrent.DEFAULT_RULES`` 与 ``solve_2d`` 的恒载+汽车并发组合，
因此全部既有归档报告、``.dat``、``diagnostics`` 与 30/30 并发守卫不变：

1. **作用清单（``build_action_scope``）**：对 G/Q/T/S/W/F/E 七类作用逐项
   给出 ``included`` / ``not_defined`` / ``not_supported`` / ``failed`` 与
   规范依据；\"未计入\"项全部进入 ``unverified`` 列表，封面与计算书直接消费
   ``cover`` 文本，不把\"没做\"写成\"通过\"。
2. **扩展并发组合（``solve_default_action_scope``）**：模型显式定义了温度
   （``uniform_temperature`` / ``element_temperatures`` / ``temp_profiles``）
   或命名沉降（``settlement_actions``）时**默认自动**纳入并发组合；显式传入
   沉降/风命名作用（``extra_variable_actions``）时同样并入。调用
   ``action_combinations_2d.solve_action_combinations_2d`` 在同一组完整
   N/My/Vz 状态上按 JTG D60-2015 基本/频遇/准永久规则求解，结果存入
   ``Solve2DResult.extended_actions``；不定义就不额外求解，也不虚构效应。

边界：2D 线性静力链默认没有疲劳损伤与反应谱/时程通道，F（疲劳）与 E（抗震）
一律标 ``not_supported`` 并进未验清单；疲劳荷载效应与 RC 受拉纵筋应力幅由
opt-in 链（``fatigue_d60.py``，JTG D60 §4.3.7 模型 I/II/III）承担，
但 JTG 3362-2018 无混凝土疲劳验算专章，故即使真跑也只是 ``evaluated_check_only``，
既不混入设计组合已计入集合，也不写成规范合格；抗震谱/时程由 3D opt-in 链
（``dynamic_3d.py``）承担，不能把 2D 静力结果写成抗震验算通过。
"""
from __future__ import annotations

import copy
import re
from pathlib import Path
from typing import Any, Mapping, Sequence

SOURCE = "bridgestudio.default_action_scope"

ACTION_CATALOG: dict[str, dict[str, str]] = {
    "G": {
        "name": "永久作用（结构自重与二期恒载）",
        "category": "permanent",
        "basis": "JTG D60-2015 §4.1.2、表 4.1.5-2（γ_G 不利 1.2 / 有利 1.0）",
    },
    "Q": {
        "name": "汽车荷载（含冲击 / 频遇·准永久不计冲击）",
        "category": "variable",
        "basis": "JTG D60-2015 §4.1.4、表 4.1.5-2（γ_Q=1.4）、§4.1.6（ψf1=0.7，ψq=0.4）",
    },
    "T": {
        "name": "温度作用（均匀温度与竖向温度梯度）",
        "category": "variable",
        "basis": "JTG D60-2015 §4.1.5-2、§4.3.12（温度梯度 ψq=0.8）",
    },
    "S": {
        "name": "支座沉降 / 基础变位",
        "category": "variable",
        "basis": "JTG D60-2015 §4.1.5-2、§4.1.6（支座变位 ψq=1.0）",
    },
    "W": {
        "name": "风荷载",
        "category": "variable",
        "basis": "JTG D60-2015 §4.1.5-2、§4.1.6（风荷载 ψq=0.75）",
    },
    "F": {
        "name": "疲劳作用",
        "category": "check_only",
        "basis": "JTG D60-2015 §4.3.7、§4.1.7；JTG 3362-2018 §6.4.4-2 应力同口径",
    },
    "E": {
        "name": "地震作用",
        "category": "check_only",
        "basis": "JTG/T 2231-01—2020 §3.6/§5.1.3；JTG D60-2015 §4.1.5-3",
    },
}
ACTION_ORDER = tuple(ACTION_CATALOG)
UNSUPPORTED_REASON = {
    "F": "二维线性静力链默认无疲劳应力幅/循环次数通道，疲劳验算未开展（不是通过）；"
         "opt-in 可开启 fatigue_d60（JTG D60 §4.3.7 模型 I/II/III）计算 RC / 全预应力·A 类·B 类 PSC 应力幅，"
         "但 JTG 3362-2018 未设混凝土疲劳专章，不构成规范合格判定。",
    "E": "二维线性静力链无反应谱/时程通道，抗震验算未开展（不是通过）；"
         "3D opt-in 链需开启 seismic_equiv=True 并运行 seismic_combination 才计入地震组合。",
}


def _attr(spec: Any, name: str, default: Any = None) -> Any:
    return getattr(spec, name, default)


def _parse_dofs(raw: Any) -> list[int]:
    """解析 ``*BOUNDARY`` 自由度写法："1-2" / "2" / "1,3"。"""
    out: list[int] = []
    for tok in re.split(r"[,\s]+", str(raw or "").strip()):
        if not tok:
            continue
        if "-" in tok:
            try:
                a, b = tok.split("-", 1)
                out.extend(range(int(a), int(b) + 1))
            except ValueError:
                continue
        else:
            try:
                out.append(int(tok))
            except ValueError:
                continue
    return out


def _bc_map(bcs: Sequence[Any]) -> dict[tuple[int, int], float]:
    out: dict[tuple[int, int], float] = {}
    for b in bcs:
        if not hasattr(b, "node"):
            continue
        node = int(getattr(b, "node"))
        val = float(getattr(b, "value", 0.0) or 0.0)
        for dof in _parse_dofs(getattr(b, "dofs", "")):
            out[(node, dof)] = val
    return out


def detect_spec_actions(spec: Any) -> dict[str, list[dict[str, Any]]]:
    """只读检测模型显式定义了哪些 T/S/W 作用输入；不求解、不猜荷载。"""
    detected: dict[str, list[dict[str, Any]]] = {"T": [], "S": [], "W": []}
    if spec is None:
        return detected
    ut = _attr(spec, "uniform_temperature", None)
    if ut is not None:
        detected["T"].append({"source": "uniform_temperature", "value": ut})
    et = _attr(spec, "element_temperatures", None) or []
    if et:
        detected["T"].append({"source": "element_temperatures", "count": len(et)})
    tp = _attr(spec, "temp_profiles", None) or []
    if tp:
        detected["T"].append({"source": "temp_profiles", "count": len(tp)})
    sa = _attr(spec, "settlement_actions", None) or []
    if sa:
        detected["S"].append({"source": "settlement_actions", "count": len(sa)})
    base_bc = _bc_map(_attr(spec, "boundaries", None) or [])
    if any(abs(v) > 1e-12 for v in base_bc.values()):
        detected["S"].append({"source": "boundary_value", "count": sum(
            1 for v in base_bc.values() if abs(v) > 1e-12)})
    stages = _attr(spec, "stages", None) or []
    for i, st in enumerate(stages):
        cur = _bc_map(_attr(st, "boundaries", None) or [])
        changed = {k: v - base_bc.get(k, 0.0) for k, v in cur.items()
                   if abs(v - base_bc.get(k, 0.0)) > 1e-12}
        if changed:
            detected["S"].append({
                "source": "stage_boundary_delta", "stage": i,
                "delta_count": len(changed)})
    return detected


def build_action_scope(
    spec: Any,
    concurrent_combos: Mapping[str, Any] | None = None,
    *,
    extended_result: Mapping[str, Any] | None = None,
    detected: Mapping[str, Sequence[Mapping[str, Any]]] | None = None,
    seismic_result: Mapping[str, Any] | None = None,
    fatigue_result: Mapping[str, Any] | None = None,
) -> dict[str, Any]:
    """把实际计入的作用与未验清单组织成可 JSON 序列化、可上封面的对象。

    ``extended_result`` 为 ``solve_default_action_scope`` 的返回（含 T/S/W
    的扩展组合求解状态）。任一作用求解失败都不静默跳过，直接进 ``unverified``。
    """
    det = detected if detected is not None else detect_spec_actions(spec)
    ext = extended_result or {}
    ext_status = str(ext.get("status") or "not_requested")
    ext_actions = set(ext.get("actions") or [])
    cc = concurrent_combos or {}
    g_ok = str(cc.get("status")) == "ok"

    actions: dict[str, dict[str, Any]] = {}
    for key in ACTION_ORDER:
        meta = ACTION_CATALOG[key]
        item: dict[str, Any] = {
            "name": meta["name"], "category": meta["category"],
            "basis": meta["basis"], "status": "not_defined",
            "source": "", "note": "",
        }
        if key == "G":
            item["status"] = "included" if g_ok else "degraded"
            item["source"] = SOURCE + ".concurrent_combos"
            if not g_ok:
                item["note"] = "默认恒载+汽车并发组合未生成，见 concurrent_combos.status。"
        elif key == "Q":
            has_vehicle = bool(_attr(spec, "lanes", None) or []) if spec is not None else False
            item["status"] = ("included" if (g_ok and has_vehicle)
                              else ("not_defined" if not has_vehicle else "degraded"))
            item["source"] = SOURCE + ".concurrent_combos"
            if not has_vehicle:
                item["note"] = "模型未定义 *LANE_LOAD，汽车作用无效应。"
            elif not g_ok:
                item["note"] = "汽车并发状态未生成，见 concurrent_combos.status。"
        elif key in ("T", "S", "W"):
            defined = bool(det.get(key))
            item["source"] = (", ".join(str(x.get("source", "")) for x in det.get(key) or [])
                              if defined else "")
            if ext_status == "ok" and key in ext_actions:
                item["status"] = "included"
                item["note"] = "已按 JTG D60-2015 规则并入完整状态扩展并发组合。"
            elif ext_status == "failed" and defined:
                item["status"] = "failed"
                item["note"] = str(ext.get("error") or "扩展并发组合求解失败")[:300]
            elif (key == "S" and defined and not ext_actions
                  and not any(x.get("source") == "settlement_actions"
                              for x in det.get("S") or [])):
                # 施工阶段支座增减已计入最终阶段累计永久状态 G，不重复作为可变作用叠加。
                item["status"] = "included_in_permanent"
                item["note"] = ("阶段边界变化已随最终阶段累计永久状态 G 计入，"
                                "不重复作为可变沉降作用叠加；独立沉降工况请显式传入。")
            elif ext_status == "not_requested" and defined and key != "T":
                item["status"] = "not_supported"
                item["note"] = ("已定义该作用输入但默认链只自动求解温度；"
                                "请用命名作用面板显式提交完整状态组合。")
            elif defined:
                item["status"] = "not_supported"
                item["note"] = "扩展并发组合求解状态：" + ext_status
            else:
                item["status"] = "not_defined"
                item["note"] = "模型未定义该作用输入，未虚构效应。"
        elif key == "F" and fatigue_result:
            f_status = str(fatigue_result.get("status") or "refused")
            item["source"] = "bridgestudio.fatigue_d60"
            if f_status in ("ok", "fail", "stress_range_only"):
                # 疲劳是 check_only 作用：不进设计组合已计入集合，也不写成规范合格。
                item["status"] = "evaluated_check_only"
                mn = fatigue_result.get("miner") or {}
                miner_txt = ""
                if mn.get("damage") is not None:
                    if mn.get("method") == "fleet_spectrum":
                        how = "，车队混合谱"
                    elif mn.get("method") == "rainflow_spectrum":
                        how = "，变幅雨流谱"
                    else:
                        how = ""
                    if mn.get("goodman"):
                        how += "，Goodman 平均应力修正"
                    miner_txt = (
                        f"；另按显式 S-N 曲线（来源：{(mn.get('curve') or {}).get('source', '未声明')}）"
                        f"与通过次数作线性 Miner 累积损伤 D={mn['damage']:.4g}"
                        f"（限值 {mn['damage_limit']:g}{how}，非规范条文判定）")
                psc_f_rows = [
                    r for r in (fatigue_result.get("rows") or [])
                    if isinstance(r, Mapping) and r.get("section_type") == "PSC"]
                is_psc_f = bool(psc_f_rows)
                unc_f = is_psc_f and all(
                    str(r.get("psc_class") or "") in ("full", "a")
                    for r in psc_f_rows)
                if unc_f:
                    psc_phrase = (" 计算全预应力 / A 类 PSC 未裂截面预应力筋应力幅（"
                                  "Δσp=(Ep/Ec)·ΔM·e_p0/I0，")
                else:
                    psc_phrase = (" 计算 B 类 PSC 受拉预应力筋+普通钢筋应力幅（"
                                  if is_psc_f else " 计算 RC 受拉纵筋应力幅（")
                item["note"] = (
                    "已按 JTG D60-2015 §4.3.7 模型 "
                    + str(fatigue_result.get("model") or "I")
                    + psc_phrase
                    + ("与显式限值对照见疲劳表" if f_status in ("ok", "fail")
                       else "未给许用限值，不作合格判定")
                    + "）" + miner_txt + "；JTG 3362-2018 未设混凝土疲劳验算专章，"
                    "不构成规范验算通过，故仍列未验清单。")
            else:
                item["status"] = "not_supported"
                item["note"] = str(fatigue_result.get("note") or UNSUPPORTED_REASON["F"])[:300]
        elif key == "E" and seismic_result:
            seis_status = str(seismic_result.get("status") or "failed")
            item["source"] = "bridgestudio.seismic_combination"
            if seis_status == "ok":
                item["status"] = "included"
                item["note"] = (
                    "3D 地震等效静力组合已按 JTG/T 2231-01—2020 §3.6/§5.1.3 "
                    "计入永久+地震（不计汽车活载），三向效应 SRSS；"
                    + str(seismic_result.get("note") or ""))
            else:
                item["status"] = "failed"
                item["note"] = str(seismic_result.get("error") or "地震等效静力组合求解失败")[:300]
        else:
            item["status"] = "not_supported"
            item["source"] = SOURCE + ".catalog"
            item["note"] = UNSUPPORTED_REASON[key]
        actions[key] = item

    _covered = frozenset({"included", "included_in_permanent"})
    included = [k for k in ACTION_ORDER if actions[k]["status"] in _covered]
    unverified = [
        {"key": k, "name": actions[k]["name"], "status": actions[k]["status"],
         "reason": actions[k]["note"] or "未计入设计组合。"}
        for k in ACTION_ORDER if actions[k]["status"] not in _covered
    ]
    cover = (
        "设计作用清单：已计入 " + "、".join(actions[k]["name"].split("（")[0] for k in included)
        + "；未计入/未验：" + "、".join(actions[k]["name"].split("（")[0]
                                   for k in ACTION_ORDER if k not in included)
        + "（逐项原因见未验清单，不得视为通过）。"
    )
    return {
        "source": SOURCE,
        "status": "ok" if not any(a["status"] == "failed" for a in actions.values())
                  else "failed",
        "actions": actions, "included": included, "unverified": unverified,
        "cover": cover,
        "basis": "JTG D60-2015 §4.1.2~§4.1.6；未计入项按未验清单如实披露",
    }


def _temperature_action(spec: Any) -> Any:
    """把模型顶层温度剖面/均匀温差转为命名作用（不修改原 spec）。"""
    from action_combinations_2d import TemperatureAction2D, TemperatureProfileCase2D

    cases: list[TemperatureProfileCase2D] = []
    for idx, tp in enumerate(_attr(spec, "temp_profiles", None) or [], start=1):
        cases.append(TemperatureProfileCase2D(
            state_id=f"T_prof_{idx}",
            values={"T1": float(getattr(tp, "T1", 0.0)),
                    "T2": float(getattr(tp, "T2", 0.0)),
                    "A": float(getattr(tp, "A", 0.0)),
                    "B": float(getattr(tp, "B", 0.0)),
                    "H": float(getattr(tp, "H", 0.0))},
            elements=str(getattr(tp, "elements", "ALL") or "ALL")))
    ut = _attr(spec, "uniform_temperature", None)
    if ut is not None:
        cases.append(TemperatureProfileCase2D(
            state_id="T_uniform",
            values={"T1": float(ut), "T2": float(ut),
                    "A": 0.0, "B": 0.0, "H": 0.0}))
    if not cases:
        return None
    return TemperatureAction2D(key="T", cases=tuple(cases),
                               description="模型顶层温度输入（默认链自动纳入）",
                               category="temperature")


def _settlement_action(spec: Any) -> Any:
    """把模型显式定义的命名沉降工况转为 ``SettlementAction2D``（不修改原 spec）。"""
    from action_combinations_2d import SettlementAction2D, SettlementCase2D

    raw = _attr(spec, "settlement_actions", None) or []
    cases: list[SettlementCase2D] = []
    category = "settlement_concrete"
    desc = "模型顶层命名沉降作用（默认链自动纳入）"
    for idx, act in enumerate(raw, start=1):
        vals = {}
        for item in _attr(act, "boundary_values", None) or []:
            nd = int(getattr(item, "node", 0) or 0)
            dof = int(getattr(item, "dof", 2) or 2)
            val = float(getattr(item, "value", 0.0) or 0.0)
            if nd <= 0 or dof not in (1, 2, 3) or not (val == val and abs(val) != float("inf")):
                raise ValueError(f"settlement_actions[{idx}] 的 (node, dof, value) 非法")
            if (nd, dof) in vals:
                raise ValueError(f"settlement_actions[{idx}] 重复定义 ({nd}, dof={dof})")
            vals[(nd, dof)] = val
        if not vals:
            raise ValueError(f"settlement_actions[{idx}] 的 boundary_values 不能为空")
        sid = str(_attr(act, "state_id", "") or f"S_{idx}").strip()
        cases.append(SettlementCase2D(state_id=sid, boundary_values=vals))
        if idx == 1:
            category = str(_attr(act, "category", category) or category)
            if _attr(act, "description", ""):
                desc = str(_attr(act, "description"))
    if not cases:
        return None
    return SettlementAction2D(key="S", cases=tuple(cases),
                              description=desc, category=category)


def solve_default_action_scope(
    spec: Any,
    concurrent_combos: Mapping[str, Any] | None = None,
    out_dir: str | Path = ".",
    *,
    settlement_actions: Sequence[Any] = (),
    wind_actions: Sequence[Any] = (),
    timeout: float = 120.0,
) -> dict[str, Any] | None:
    """有 T/S/W 定义时求 JTG 完整状态扩展并发组合；无定义返回 None。

    只做线性叠加的完整状态组合，不写回 ``spec``、不改 ``.dat``。求解失败
    返回 ``{'status': 'failed', ...}`` 供 ``build_action_scope`` 显式披露，
    不静默回退到包络角点。
    """
    from action_combinations_2d import (
        LiveLoadAction2D, jtg_d60_2015_basic_rules,
        jtg_d60_2015_frequent_rules, jtg_d60_2015_quasi_rules,
        solve_action_combinations_2d)

    detected = detect_spec_actions(spec)
    actions: list[Any] = []
    t_act = _temperature_action(spec)
    if t_act is not None:
        actions.append(t_act)
    explicit = list(settlement_actions) + list(wind_actions)
    explicit_keys = {str(getattr(a, "key", "")) for a in explicit}
    # 默认链自动纳入模型顶层命名沉降作用；显式传入 S 时以显式为准，不重复叠加。
    if "S" not in explicit_keys:
        s_act = _settlement_action(spec)
        if s_act is not None:
            actions.append(s_act)
    # 命名作用求解要求基准模型不含顶层温度（否则与 TemperatureAction2D 重复计入）；
    # 复制一份剥离顶层温度，原 spec 与写出的 .dat 完全不变。
    base = spec.model_copy(deep=True) if hasattr(spec, "model_copy") else copy.deepcopy(spec)
    if t_act is not None:
        base.uniform_temperature = None
        base.element_temperatures = []
        base.temp_profiles = []
    for act in explicit:
        actions.append(act)
    if not actions:
        return None
    if _attr(spec, "lanes", None):
        actions.append(LiveLoadAction2D(key="Q", impact_mode="include"))
    categories = {str(getattr(a, "key")): str(getattr(a, "category", "other"))
                  for a in actions}
    if "Q" in categories:
        categories["Q"] = "vehicle"
    basic = jtg_d60_2015_basic_rules(categories)
    sl_rules = [*jtg_d60_2015_frequent_rules(categories).rules,
                *jtg_d60_2015_quasi_rules(categories).rules]
    sl_actions = [LiveLoadAction2D(key="Q", impact_mode="exclude")
                  if str(getattr(a, "key")) == "Q" else a for a in actions]
    out_path = Path(out_dir) / "default_action_scope"
    out_path.mkdir(parents=True, exist_ok=True)
    try:
        # 基本组合含汽车冲击；SLS 规则要求不含冲击，因此分两批求解同一套作用。
        uls = solve_action_combinations_2d(
            base, actions, basic.rules, out_path / "uls", timeout=timeout)
        sls = solve_action_combinations_2d(
            base, sl_actions, sl_rules, out_path / "sls", timeout=timeout)
        return {
            "status": "ok", "source": SOURCE,
            "actions": [str(getattr(a, "key")) for a in actions],
            "rules": [str(getattr(r, "key")) for r in (*basic.rules, *sl_rules)],
            "result": {
                "ultimate": uls.to_dict(),
                "sls": sls.to_dict(),
                "sls_rules": [str(r.key) for r in sl_rules],
            },
        }
    except Exception as exc:  # noqa: BLE001  显式进未验清单，不静默吞掉
        return {
            "status": "failed", "source": SOURCE,
            "actions": [str(getattr(a, "key")) for a in actions],
            "error": f"{type(exc).__name__}: {exc}",
        }


def scope_tables(scope: Mapping[str, Any]) -> dict[str, dict[str, Any]]:
    """把作用清单与未验清单渲染成报告/界面可直接用的两张表。"""
    actions = scope.get("actions") or {}
    rows = [[k, v["name"], v["status"], v.get("basis", ""),
             v.get("source", "") or "—", v.get("note", "") or "—"]
            for k, v in actions.items()]
    unver = [[u["key"], u["name"], u["status"], u["reason"]]
             for u in scope.get("unverified") or []]
    return {
        "action_scope_table": {
            "title": "设计作用清单（默认组合实际计入范围）",
            "headers": ["作用", "名称", "状态", "规范依据", "来源", "说明"],
            "rows": rows,
            "note": str(scope.get("cover", "")),
        },
        "unverified_actions_table": {
            "title": "未计入 / 未验清单（不得视为通过）",
            "headers": ["作用", "名称", "状态", "原因"],
            "rows": unver,
            "note": "未计入项与未开展验算逐项列出，不混入校核通过统计。",
        },
    }


def _cli(argv: Sequence[str] | None = None) -> int:
    import argparse
    import json

    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("project", nargs="?", help="2D 工程 JSON（可选）")
    args = ap.parse_args(argv)
    if args.project:
        from model_doc import ModelDoc

        doc = ModelDoc.load(args.project)
        spec = doc.build()
        scope = build_action_scope(spec)
    else:
        scope = build_action_scope(None)
    print(json.dumps(scope, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(_cli())
