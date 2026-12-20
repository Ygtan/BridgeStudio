"""阶段预应力放张/重新激活的前处理配置解析与应用。

JSON 形如::

    [
      {"stage": 4, "release": [[1, 1], [2, 1]]},
      {"stage": 5, "reactivate": [[1, 1]]}
    ]

其中 ``stage`` 是执行放张/重新激活的施工阶段；``release`` / ``reactivate``
中的 ``[张拉阶段, 束号]`` 指向更早阶段的阶段束。该模块只负责前处理参数
规范化与挂接到 ``Stage2D`` / ``Stage3D``，力学口径与合法性最终仍由
``BridgeSpec.validate_model()`` / ``ModelSpec3D`` 校验器统一把关。
"""
from __future__ import annotations

import json
from typing import Any, Callable


class StageLifecycleError(ValueError):
    """阶段预应力生命周期前端配置非法。"""


_ENTRY_KEYS = {"stage", "release", "reactivate"}


def _positive_int(value: Any, label: str) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise StageLifecycleError(f"{label}必须是整数")
    if value <= 0:
        raise StageLifecycleError(f"{label}必须为正整数")
    return int(value)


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
                "（仅支持 stage / release / reactivate）")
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
        out.append({"stage": sid, "release": release, "reactivate": reactivate})
    return sorted(out, key=lambda row: row["stage"])


def apply_stage_lifecycle(stages: list[Any], raw: Any,
                          make_stage: Callable[[int], Any],
                          *, label: str = "阶段预应力生命周期") -> list[Any]:
    """把生命周期配置挂到施工阶段；需要时按连续阶段号追加空阶段。

    ``make_stage(sid)`` 返回该施工阶段的新对象（如 ``Stage2D(id=sid)``）。
    只追加到配置引用的最大阶段号，所有已有阶段仍须是从 1 开始的连续编号。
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
        sid = int(entry["stage"])
        st = by_id[sid]
        if (getattr(st, "prestress_release", None)
                or getattr(st, "prestress_reactivate", None)):
            raise StageLifecycleError(f"施工阶段 {sid} 已存在生命周期引用")
        st.prestress_release = list(entry["release"])
        st.prestress_reactivate = list(entry["reactivate"])
    return stages
