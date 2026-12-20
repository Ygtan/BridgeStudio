"""阶段预应力放张/重新激活的前处理配置解析与应用。

JSON 形如::

    [
      {"stage": 4, "release": [[1, 1], [2, 1]], "time": 150.0},
      {"stage": 5, "reactivate": [[1, 1]], "time": 200.0}
    ]

其中 ``stage`` 是执行放张/重新激活的施工阶段；``release`` / ``reactivate``
中的 ``[张拉阶段, 束号]`` 指向更早阶段的阶段束；可选 ``time`` 用于给追加
阶段（或原 ``TIME=0`` 的已有阶段）设置龄期，不会覆盖已有正龄期。该模块
只负责前处理参数
规范化与挂接到 ``Stage2D`` / ``Stage3D``，力学口径与合法性最终仍由
``BridgeSpec.validate_model()`` / ``ModelSpec3D`` 校验器统一把关。
"""
from __future__ import annotations

import json
import math
from typing import Any, Callable


class StageLifecycleError(ValueError):
    """阶段预应力生命周期前端配置非法。"""


_ENTRY_KEYS = {"stage", "release", "reactivate", "time"}


def _positive_int(value: Any, label: str) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise StageLifecycleError(f"{label}必须是整数")
    if value <= 0:
        raise StageLifecycleError(f"{label}必须为正整数")
    return int(value)


def _positive_finite(value: Any, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise StageLifecycleError(f"{label}必须是有限数值")
    out = float(value)
    if not math.isfinite(out) or out <= 0.0:
        raise StageLifecycleError(f"{label}必须是 >0 的有限数值")
    return out


def _parse_refs(raw: Any, label: str) -> list[tuple[int, int]]:
    if raw is None:
        return []
    if not isinstance(raw, (list, tuple)):
        raise StageLifecycleError(f"{label}必须是 [张拉阶段, 束号] 数组")
    out: list[tuple[int, int]] = []
    seen: set[tuple[int, int]] = set()
    for i, pair in enumerate(raw):
        if not isinstance(pair, (list, tuple)) or len(pair) != 2:
            raise StageLifecycleError(
                f"{label}[{i}] 必须是 [张拉阶段, 束号] 两个正整数")
        ts = _positive_int(pair[0], f"{label}[{i}] 的张拉阶段")
        tid = _positive_int(pair[1], f"{label}[{i}] 的束号")
        ref = (ts, tid)
        if ref in seen:
            raise StageLifecycleError(f"{label} 重复引用阶段束 {ts}:{tid}")
        seen.add(ref)
        out.append(ref)
    return sorted(out)


def parse_stage_lifecycle(raw: Any) -> list[dict[str, Any]]:
    """解析并规范化生命周期配置；空值返回空列表，非法输入抛中文错误。"""
    if raw is None:
        return []
    if isinstance(raw, str):
        text = raw.strip()
        if not text:
            return []
        try:
            raw = json.loads(text)
        except Exception as exc:  # noqa: BLE001
            raise StageLifecycleError(
                f"阶段预应力生命周期 JSON 解析失败：{exc}") from exc
    if not isinstance(raw, (list, tuple)):
        raise StageLifecycleError(
            "阶段预应力生命周期必须是 JSON 数组，每项含 stage 与 release/reactivate")
    if not raw:
        return []

    out: list[dict[str, Any]] = []
    seen_stages: set[int] = set()
    for i, item in enumerate(raw):
        label = f"第 {i + 1} 项"
        if not isinstance(item, dict):
            raise StageLifecycleError(f"阶段预应力生命周期{label}必须是 JSON 对象")
        unknown = sorted(set(item) - _ENTRY_KEYS)
        if unknown:
            raise StageLifecycleError(
                f"阶段预应力生命周期{label}含未知键：{'、'.join(unknown)}"
                "（仅支持 stage / release / reactivate / time）")
        if "stage" not in item:
            raise StageLifecycleError(f"阶段预应力生命周期{label}缺少 stage")
        sid = _positive_int(item["stage"], f"阶段预应力生命周期{label}的 stage")
        if sid in seen_stages:
            raise StageLifecycleError(f"阶段预应力生命周期阶段 {sid} 重复定义")
        seen_stages.add(sid)
        release = _parse_refs(item.get("release"), f"阶段 {sid} 的 release")
        reactivate = _parse_refs(
            item.get("reactivate"), f"阶段 {sid} 的 reactivate")
        if not release and not reactivate:
            raise StageLifecycleError(
                f"阶段预应力生命周期阶段 {sid} 至少需要一条 release 或 reactivate")
        item_out: dict[str, Any] = {
            "stage": sid, "release": release, "reactivate": reactivate}
        if "time" in item:
            item_out["time"] = _positive_finite(
                item["time"], f"阶段预应力生命周期{label}的 time")
        out.append(item_out)
    return sorted(out, key=lambda row: row["stage"])


def apply_stage_lifecycle(stages: list[Any], raw: Any,
                          make_stage: Callable[[int], Any],
                          *, label: str = "阶段预应力生命周期") -> list[Any]:
    """把生命周期配置挂到施工阶段；需要时按连续阶段号追加空阶段。

    ``make_stage(sid)`` 返回该施工阶段的新对象（如 ``Stage2D(id=sid)``）。
    只追加到配置引用的最大阶段号，所有已有阶段仍须是从 1 开始的连续编号。
    配置带 ``time`` 时：追加阶段或已有 ``TIME=0`` 阶段设为该值；已有正龄期
    与配置不同则报错，避免静默覆盖。
    """
    entries = parse_stage_lifecycle(raw)
    if not entries:
        return stages
    if not stages:
        raise StageLifecycleError(
            f"{label}需要先有施工阶段束（请开启逐跨施工并设置逐跨张拉力）")
    ids = [int(getattr(st, "id", 0) or 0) for st in stages]
    if ids != list(range(1, len(ids) + 1)):
        raise StageLifecycleError(
            f"{label}要求已有施工阶段编号为连续的 1..{len(ids)}")
    by_id = {int(st.id): st for st in stages}
    max_sid = max(e["stage"] for e in entries)
    for sid in range(len(stages) + 1, max_sid + 1):
        st = make_stage(sid)
        stages.append(st)
        by_id[sid] = st
    for entry in entries:
        if "time" not in entry:
            continue
        sid = int(entry["stage"])
        st = by_id[sid]
        want = float(entry["time"])
        try:
            cur = float(getattr(st, "time", 0.0) or 0.0)
        except (TypeError, ValueError):
            cur = 0.0
        if cur > 0.0:
            if abs(cur - want) > 1e-12 * max(1.0, abs(cur), abs(want)):
                raise StageLifecycleError(
                    f"施工阶段 {sid} 已设置 TIME={cur:g}，"
                    f"与生命周期配置 time={want:g} 冲突")
        else:
            st.time = want
    for entry in entries:
        sid = int(entry["stage"])
        st = by_id[sid]
        if (getattr(st, "prestress_release", None)
                or getattr(st, "prestress_reactivate", None)):
            raise StageLifecycleError(f"施工阶段 {sid} 已存在生命周期引用")
        st.prestress_release = list(entry["release"])
        st.prestress_reactivate = list(entry["reactivate"])
    return stages


def lifecycle_summary(stages: Any,
                      prestress_attr: str = "prestress") -> dict[str, Any]:
    """按阶段号顺序整理生命周期动作和每根阶段束的最终活动状态。

    ``prestress_attr`` 区分 2D ``prestresses`` 与 3D ``prestress``。本函数只读
    模型输入，不重新求解；返回的 ``final_active`` 是下游报告/校核判断
    “最终是否仍需参与 PSC 比较”的轻量输入口径。
    """
    ordered = sorted(list(stages or []),
                     key=lambda s: int(getattr(s, "id", 0) or 0))
    active: dict[tuple[int, int], bool] = {}
    initial: set[tuple[int, int]] = set()
    events: list[dict[str, Any]] = []
    for st in ordered:
        sid = int(getattr(st, "id", 0) or 0)
        ps_list = list(getattr(st, prestress_attr, []) or [])
        for idx in range(1, len(ps_list) + 1):
            key = (sid, idx)
            active[key] = True
            initial.add(key)
        for raw in list(getattr(st, "prestress_release", []) or []):
            ts, tid = int(raw[0]), int(raw[1])
            key = (ts, tid)
            active[key] = False
            events.append({
                "stage": sid, "action": "release", "action_cn": "放张",
                "tension_stage": ts, "beam": tid, "active_after": False,
            })
        for raw in list(getattr(st, "prestress_reactivate", []) or []):
            ts, tid = int(raw[0]), int(raw[1])
            key = (ts, tid)
            active[key] = True
            events.append({
                "stage": sid, "action": "reactivate", "action_cn": "重新激活",
                "tension_stage": ts, "beam": tid, "active_after": True,
            })
    reactivated = sorted({(e["tension_stage"], e["beam"]) for e in events
                          if e["action"] == "reactivate"})
    return {
        "has_lifecycle": bool(events),
        "events": events,
        "final_active": {k: bool(active.get(k, True)) for k in sorted(initial)},
        "reactivated": reactivated,
        "source": "model_stage_input",
    }


def final_status_text(summary: dict[str, Any] | None,
                      key: tuple[int, int]) -> str:
    """有生命周期时给出一根阶段束的最终状态文字；无生命周期返回空串。"""
    if not summary or not summary.get("has_lifecycle"):
        return ""
    if not summary.get("final_active", {}).get(key, True):
        return "最终已放张"
    if tuple(key) in set(summary.get("reactivated") or []):
        return "最终有效（重新激活）"
    return "最终有效"


def lifecycle_report_table(summary: dict[str, Any] | None) -> dict[str, Any] | None:
    """把生命周期动作整理成只读审计表；没有动作时返回 None（零污染）。"""
    if not summary or not summary.get("has_lifecycle") or not summary.get("events"):
        return None
    rows = [[
        str(int(e["stage"])),
        str(e["action_cn"]),
        f"{int(e['tension_stage'])} / {int(e['beam'])}",
        "已放张" if not e.get("active_after") else "最终有效",
    ] for e in summary["events"]]
    return {
        "title": "施工阶段预应力生命周期审计（模型输入）",
        "headers": ["执行阶段", "动作", "张拉阶段 / 束号", "执行后状态"],
        "rows": rows,
        "note": ("本表只整理模型施工阶段输入中的 PRESTRESS_OFF/PRESTRESS_ON "
                 "动作，不是重新求解；最终累计内力已反映放张/重新激活历史。"
                 "最终已放张束不应再作为有效预应力参与 PSC 比较，"
                 "本表不构成承载力、裂缝或正常使用合格判定。"),
    }
