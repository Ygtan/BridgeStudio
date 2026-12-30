#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""C-9 AI 可审查变更方案守卫（消费 bridge_llm.fill_defaults 的真实输出）。

钉死：明确/推断/默认/缺失四类来源、逐字段影响范围、正文 SHA-256 防静默改字段、
采纳/驳回记录必填决策理由，以及五项负向突变均被检出。纯离线，CI 必跑。
"""

from __future__ import annotations

import copy
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "cases"))

import ai_change_plan as CP  # noqa: E402
import bridge_llm as BL  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


def plan_from(kind: str, raw: dict, *, drop: tuple[str, ...] = ()) -> dict:
    notes: list[str] = []
    params = BL.fill_defaults(kind, copy.deepcopy(raw), notes)
    params = dict(params)
    for k in drop:
        params.pop(k, None)
    return CP.build_plan(raw, params, notes, kind=kind,
                         source_text="40m 简支梁桥")


def main() -> int:
    print("\n[1] 梁桥：真实 fill_defaults → 四类来源与影响范围")
    raw = {"kind": "beam_bridge", "span": 60.0, "udl": 20.0}
    plan = plan_from("beam_bridge", raw)
    ok, errs = CP.verify_plan(plan)
    check("方案 schema/版本/正文哈希/采纳初态自洽", ok, "; ".join(errs[:2]))
    by = {f["field"]: f for f in plan["fields"]}
    check("明确字段：span / udl",
          by["span"]["origin"] == "explicit" and by["span"]["value"] == 60.0
          and by["udl"]["origin"] == "explicit")
    check("推断字段：h 按 1/20 跨度推导",
          by["h"]["origin"] == "inferred" and "按 1/20" in by["h"]["basis"])
    check("默认字段：n_spans / b / material / point",
          all(by[k]["origin"] == "default" for k in ("n_spans", "b", "material", "point")))
    check("全部字段均带下游影响范围",
          all(f["impact"] and "FEM-Eigen .dat" in " ".join(f["impact"])
              for f in plan["fields"]))
    check("存在非明确字段 → review_required=True", plan["review_required"] is True)
    md = CP.to_markdown(plan)
    check("Markdown 审查表含来源标签与采纳状态",
          "| 明确 |" in md and "| 推断 |" in md and "| 默认 |" in md
          and "pending_review" in md)

    print("\n[2] 缺失字段与桁架折算推断")
    missing = plan_from("beam_bridge", raw, drop=("point",))
    mok, merrs = CP.verify_plan(missing)
    check("未补字段如实标 missing 且方案仍可校验",
          mok and next(f for f in missing["fields"]
                       if f["field"] == "point")["origin"] == "missing",
          "; ".join(merrs[:2]))
    truss = plan_from("truss", {"kind": "truss", "span": 40.0, "udl": 20.0})
    tby = {f["field"]: f for f in truss["fields"]}
    check("桁架节点荷载由 udl 折算 → inferred",
          tby["node_load"]["origin"] == "inferred"
          and "折算" in tby["node_load"]["basis"])

    print("\n[3] 采纳记录与正文不可篡改")
    adopted = CP.record_adoption(plan, "adopted", "核对跨度与梁高后采纳",
                                 result_fingerprint="a" * 64)
    aok, aerrs = CP.verify_plan(adopted)
    check("采纳记录需决策理由且正文哈希不变",
          aok and adopted["body_sha256"] == plan["body_sha256"]
          and adopted["adoption"]["result_fingerprint"] == "a" * 64,
          "; ".join(aerrs[:2]))
    rejected = CP.record_adoption(plan, "rejected", "梁高需按规范另定")
    check("驳回记录同样可审查", CP.verify_plan(rejected)[0]
          and rejected["adoption"]["status"] == "rejected")
    full = dict(zip(
        ("span", "n_spans", "h", "b", "udl", "point", "material"),
        (60.0, 1, 3.0, 6.0, 20.0, 0.0, "钢材 Q345")))
    explicit = CP.build_plan({"kind": "beam_bridge", **full}, full, [],
                             kind="beam_bridge")
    check("字段全明确 → review_required=False",
          CP.verify_plan(explicit)[0] and explicit["review_required"] is False)

    print("\n[4] 负向突变")
    bad1 = copy.deepcopy(plan)
    bad1["fields"][0]["value"] = 999.0
    check("负向突变：静默改字段值会被正文哈希检出", not CP.verify_plan(bad1)[0])
    bad2 = copy.deepcopy(plan)
    _h = next(f for f in bad2["fields"] if f["field"] == "h")
    _h["origin"] = "explicit"
    _h["origin_label"] = "明确"
    check("负向突变：伪造字段来源会被检出", not CP.verify_plan(bad2)[0])
    bad3 = copy.deepcopy(plan)
    bad3["fields"][0]["impact"] = []
    check("负向突变：清空影响范围会被检出", not CP.verify_plan(bad3)[0])
    bad4 = copy.deepcopy(adopted)
    bad4["adoption"]["decision_note"] = ""
    check("负向突变：采纳无决策理由会被检出", not CP.verify_plan(bad4)[0])
    bad5 = copy.deepcopy(plan)
    bad5["review_required"] = False
    check("负向突变：伪造无需审查会被检出", not CP.verify_plan(bad5)[0])

    print("\n[5] LLM → ModelDoc → 界面采纳记录端到端链路")
    import bridge_llm as _BL
    import model_doc as _MD
    from llm_parser import LLMConfig

    _orig_call = _BL.call_chat
    _text = "跨度60米两跨连续梁桥，承受20kN/m均布荷载"
    _reply = json.dumps({"kind": "beam_bridge", "span": 60.0,
                         "n_spans": 2, "udl": 20.0})
    _BL.call_chat = lambda cfg, messages: _reply
    try:
        cfg = LLMConfig(api_key="test")
        r = _BL.parse_bridge_with_llm(_text, cfg)
        check("LLM 成功路径输出 change_plan 且自洽",
              r.ok and isinstance(r.change_plan, dict)
              and CP.verify_plan(r.change_plan)[0])
        doc, source, diag = _MD.ModelDoc.from_text(_text, llm_config=cfg)
        check("ModelDoc.from_text 透传方案到 Diag",
              source == "llm(桥梁)" and diag.change_plan == r.change_plan)
        adopted = CP.record_adoption(
            diag.change_plan, "adopted", "用户已在解析诊断中逐条核对并勾选确认",
            result_fingerprint=doc.content_sha256)
        check("界面采纳记录绑定模型指纹且正文哈希不变",
              CP.verify_plan(adopted)[0]
              and adopted["body_sha256"] == r.change_plan["body_sha256"]
              and adopted["adoption"]["result_fingerprint"] == doc.content_sha256)
        tampered = copy.deepcopy(adopted)
        tampered["fields"][0]["value"] = 999.0
        check("负向突变：采纳后篡改方案字段被检出",
              not CP.verify_plan(tampered)[0])
    finally:
        _BL.call_chat = _orig_call

    print("\n[6] 界面接线与发货层归属")
    app = (ROOT / "app.py").read_text(encoding="utf-8")
    impl = (ROOT / "bridgestudio/result/ai_change_plan.py").read_text(encoding="utf-8")
    shim = (ROOT / "ai_change_plan.py").read_text(encoding="utf-8")
    check("app.py 接线：审查表 + 采纳记录 + 方案下载",
          "AI 变更方案审查表" in app and "_CP.record_adoption(" in app
          and "ai_plan_download" in app
          and 'st.session_state["change_plan"] = getattr(diag, "change_plan", None)' in app)
    check("契约实现已入发货层且根 shim 跟随",
          "PLAN_SCHEMA = \"bridgestudio.ai_change_plan\"" in impl
          and "实现已迁至 bridgestudio/result/ai_change_plan.py" in shim)

    n_pass = sum(ok_ for _, ok_, _ in CHECKS)
    print(f"\n汇总: {n_pass}/{len(CHECKS)} PASS")
    return 0 if n_pass == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
