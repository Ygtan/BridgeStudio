"""construction_wizard.py —— 施工工法向导（opt-in，复用既有阶段序列）。

目标不是再造 Midas ILM/FCM/MSS/FSM 工法内核，而是把 BridgeStudio 已经
打通的阶段序列参数化成可审阅的「工法 → 模型 → 阶段计划表」闭环：

- 2D 逐跨施工：`bridge_spec.build_beam_bridge(staged=True)`；
- 2D / 3D 斜拉悬臂：`build_cable_stayed_2d(staged=True)` /
  `cable_stayed_3d.build_cable_stayed_3d(staged=True)`；
- 3D 拱肋吊装：`arch_3d.build_arch_3d()`；
- 3D 梁格逐跨：`grillage_3d.build_box_grillage_3d(staged=True)`。

本模块不改内核、不写新 `.dat` 语法、不改既有建造器默认输出。
组合截面阶段属性切换与一般顶推工法没有 FEM-Eigen 同构输入，明确拒绝。
"""

from __future__ import annotations

import html
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

SOURCE = "construction_wizard.py"


SCOPE_NOTE = (
    "本向导只把既有建造器已经写出的 `*STAGE` 序列参数化并出阶段计划表；"
    "不新增 FEM-Eigen 内核能力，不等于 Midas ILM/FCM/MSS/FSM 工法向导。"
    "组合截面分阶段激活（阶段切换 MAT/SECT）与一般顶推工法在 FEM-Eigen 2D/3D "
    "没有同构输入，本向导不自动推断、不生成假阶段属性；Midas CSCS 需走 "
    "midas_composite_stage.py 的显式 separate-element 转换（§48）。"
)


UNSUPPORTED: dict[str, str] = {
    "组合截面阶段激活": (
        "通用向导不自动推断 Midas 组合截面；FEM-Eigen `*STAGE` 只支持单元激活/"
        "钝化与阶段荷载，不支持直接切换 MAT/SECT。请显式调用 "
        "`midas_composite_stage.build_composite_stage_model()` 生成 "
        "separate-element 阶段模型，并登记结果表 SKIP 边界。"),
    "顶推施工": (
        "一般顶推工法无既有阶段建造器；仅支持悬索桥索鞍顶推的 "
        "`jack_stages` 专项口径，不能把索鞍顶推冒充全桥顶推施工。"),
}


METHODS: dict[str, dict[str, Any]] = {
    "SPAN_2D": {
        "label": "2D 逐跨施工",
        "builder": "bridge_spec.build_beam_bridge",
    },
    "CANTILEVER_2D": {
        "label": "2D 斜拉悬臂施工",
        "builder": "bridge_spec.build_cable_stayed_2d",
    },
    "CANTILEVER_3D": {
        "label": "3D 斜拉悬臂施工",
        "builder": "cable_stayed_3d.build_cable_stayed_3d",
    },
    "ARCH_ERECTION_3D": {
        "label": "3D 拱肋分段吊装",
        "builder": "arch_3d.build_arch_3d",
    },
    "GRILLAGE_3D": {
        "label": "3D 梁格逐跨浇筑",
        "builder": "grillage_3d.build_box_grillage_3d",
    },
}


ALIASES: dict[str, str] = {
    "逐跨施工": "SPAN_2D",
    "逐跨浇筑": "SPAN_2D",
    "2D逐跨": "SPAN_2D",
    "悬臂浇筑": "CANTILEVER_3D",
    "悬臂施工": "CANTILEVER_3D",
    "斜拉悬臂": "CANTILEVER_3D",
    "2D悬臂": "CANTILEVER_2D",
    "拱肋吊装": "ARCH_ERECTION_3D",
    "拱桥施工": "ARCH_ERECTION_3D",
    "梁格逐跨": "GRILLAGE_3D",
    "3D逐跨": "GRILLAGE_3D",
}


@dataclass
class ErectionPlan:
    """一次工法向导的产物：模型 + 阶段计划表 + 边界说明。"""

    method: str
    label: str
    model: Any
    derived: dict[str, Any] = field(default_factory=dict)
    notes: list[str] = field(default_factory=list)

    def tables(self) -> dict[str, dict[str, Any]]:
        stages = list(getattr(self.model, "stages", []) or [])
        rows: list[list[Any]] = []
        for st in stages:
            act = list(getattr(st, "activate", []) or [])
            dea = list(getattr(st, "deactivate", []) or [])
            loads = list(getattr(st, "loads", []) or [])
            tens = dict(getattr(st, "tensions", {}) or {})
            unstr = dict(getattr(st, "unstrained", {}) or {})
            pre = list(getattr(st, "prestress", []) or {})
            ce = dict(getattr(st, "ce_constants", {}) or {})
            bits: list[str] = []
            if act:
                bits.append(f"激活 {len(act)} 单元")
            if dea:
                bits.append(f"钝化 {len(dea)} 单元")
            if loads:
                bits.append(f"节点荷载 {len(loads)} 项")
            if tens:
                bits.append(f"目标索力 {len(tens)} 根")
            if unstr:
                bits.append(f"无应力索长 {len(unstr)} 根")
            if pre:
                bits.append(f"预应力束 {len(pre)} 束")
            if ce:
                bits.append(f"CE 覆盖 {len(ce)} 处")
            age = float(getattr(st, "time", 0.0) or 0.0)
            if age > 0.0:
                bits.append(f"阶段末龄期 {age:g} 天")
            rows.append([
                int(getattr(st, "id", len(rows) + 1)),
                len(act), len(dea), len(loads), len(tens) + len(unstr),
                len(pre), len(ce), age, "；".join(bits) or "无增量",
            ])
        stage_table = {
            "title": f"{self.label} · 阶段计划",
            "headers": ["阶段", "激活单元", "钝化单元", "荷载项", "索张拉/下料",
                        "预应力束", "CE 覆盖", "龄期 (天)", "阶段内容"],
            "rows": rows,
            "note": SCOPE_NOTE,
        }
        summary = {
            "title": "工法向导摘要",
            "headers": ["工法", "模型类型", "节点", "单元", "阶段数", "说明"],
            "rows": [[
                self.label,
                str(getattr(self.model, "kind", "") or "ModelSpec"),
                len(getattr(self.model, "nodes", []) or []),
                len(getattr(self.model, "elements", []) or []),
                len(stages),
                "；".join(self.notes) or "复用既有建造器阶段序列",
            ]],
        }
        return {
            "erection_summary_table": summary,
            "stage_plan_table": stage_table,
        }

    def write_html(self, path: str | Path) -> Path:
        """把阶段计划表写成单文件 HTML，便于人工审阅/归档。"""
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        parts = [
            "<!DOCTYPE html><html lang='zh-CN'><head><meta charset='utf-8'>",
            f"<title>{html.escape(self.label)} · 施工阶段计划</title>",
            "<style>body{font-family:'Microsoft YaHei',sans-serif;margin:2rem;"
            "color:#222}table{border-collapse:collapse;width:100%;margin:1rem 0}"
            "th,td{border:1px solid #bbb;padding:6px 8px;font-size:13px}"
            "th{background:#f2f4f7}.note{color:#555;font-size:12px}</style></head><body>",
            f"<h1>{html.escape(self.label)} · 施工阶段计划</h1>",
        ]
        for tb in self.tables().values():
            parts.append(f"<h2>{html.escape(tb['title'])}</h2><table><tr>")
            parts.extend(f"<th>{html.escape(str(h))}</th>" for h in tb["headers"])
            parts.append("</tr>")
            for row in tb["rows"]:
                parts.append("<tr>" + "".join(
                    f"<td>{html.escape(str(v))}</td>" for v in row) + "</tr>")
            parts.append("</table>")
            if tb.get("note"):
                parts.append(f"<p class='note'>{html.escape(tb['note'])}</p>")
        parts.append("</body></html>")
        p.write_text("\n".join(parts), encoding="utf-8")
        return p


def normalize_method(method: str) -> str:
    key = str(method or "").strip().upper()
    if key in METHODS:
        return key
    if key in ALIASES:
        return ALIASES[key]
    bad = method if method in UNSUPPORTED else key
    if bad in UNSUPPORTED:
        raise ValueError(f"工法不受支持：{method}；{UNSUPPORTED[bad]}")
    raise ValueError(
        f"未知工法 {method!r}；可选：{', '.join(METHODS)} / "
        f"中文别名：{', '.join(ALIASES)}")


def plan(method: str, **params: Any) -> ErectionPlan:
    """按工法生成模型与阶段计划。params 直接透传既有建造器。"""
    key = normalize_method(method)
    meta = METHODS[key]
    if key == "SPAN_2D":
        from bridge_spec import build_beam_bridge
        params.setdefault("staged", True)
        model = build_beam_bridge(**params)
        derived: dict[str, Any] = {}
    elif key == "CANTILEVER_2D":
        from bridge_spec import build_cable_stayed_2d
        params.setdefault("staged", True)
        model = build_cable_stayed_2d(**params)
        derived = {}
    elif key == "CANTILEVER_3D":
        from cable_stayed_3d import build_cable_stayed_3d
        params.setdefault("staged", True)
        model, derived = build_cable_stayed_3d(**params)
    elif key == "ARCH_ERECTION_3D":
        from arch_3d import build_arch_3d
        params.setdefault("staged", True)
        model, derived = build_arch_3d(**params)
    else:
        from grillage_3d import build_box_grillage_3d
        params.setdefault("staged", True)
        model = build_box_grillage_3d(**params)
        derived = {}

    stages = list(getattr(model, "stages", []) or [])
    if not stages:
        raise ValueError(
            f"工法 {key} 未生成施工阶段；本向导不把一次成桥模型冒充施工工法。")
    notes = [f"建造器：{meta['builder']}", f"阶段数：{len(stages)}"]
    return ErectionPlan(method=key, label=meta["label"], model=model,
                        derived=derived, notes=notes)
