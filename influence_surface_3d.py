"""3D 影响面结果读取（`<stem>_surface.csv`）。

内核 `example_3d_influence_surface.exe` 对每个 `*INFLUENCE_3D` 求一遍影响面，
写出 `<stem>_surface.csv`，列固定为 `x_node,y_node,eta`：

* `x_node` / `y_node` 是**车道网格的节点号**（不是坐标），横向/纵向含义由
  `*LANE_SURFACE_3D` 的 `X_NODES` / `Y_NODES` 决定；
* `eta` 是单位荷载（沿 `DOF=` 方向，3D 竖向为 3）作用在该网格交点时，
  目标响应对**基准态**的增量 —— 与 2D 影响线同一口径。

本模块只搬运数字：不重算影响面、不插值、不补点。缺文件或空表一律抛错，
由调用方写中文状态，不在这里摆空表。
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

SOURCE = "example_3d_influence_surface.exe → <stem>_surface.csv"


def parse_surface_csv(path: str | Path) -> dict[tuple[int, int], float]:
    """解析 `_surface.csv`，返回 ``{(x_node, y_node): eta}``。

    表头必须是 `x_node,y_node,eta`；非有限值直接跳过并计数（内核在发散时
    会写出 `inf`/`nan`，那不是"某个格点的结果"，不能当成 0 或当成数据）。
    """
    p = Path(path)
    text = p.read_text(encoding="utf-8", errors="replace")
    lines = [ln.strip() for ln in text.splitlines() if ln.strip()]
    if not lines:
        raise ValueError(f"影响面文件为空: {p.name}")
    head = [h.strip().lower() for h in lines[0].split(",")]
    if head[:3] != ["x_node", "y_node", "eta"]:
        raise ValueError(f"影响面表头不认识: {lines[0]!r}")
    out: dict[tuple[int, int], float] = {}
    bad = 0
    for ln in lines[1:]:
        parts = ln.split(",")
        if len(parts) < 3:
            continue
        try:
            xn, yn, v = int(parts[0]), int(parts[1]), float(parts[2])
        except ValueError:
            bad += 1
            continue
        if not math.isfinite(v):
            bad += 1
            continue
        out[(xn, yn)] = v
    if not out:
        raise ValueError(f"影响面文件没有有效数值点（跳过 {bad} 行）: {p.name}")
    return out


def surface_envelope(vals: dict[tuple[int, int], float],
                     y_nodes: list[int] | None = None) -> dict[int, tuple[float, float]]:
    """每个纵向位置取横向最不利：``{x_node: (max, min)}``。

    与内核 `envelope3DFromSurface` 同一口径（逐 x 取所有横向位置的最大/最小），
    但这里只做汇总，不参与求解。`y_nodes` 给了就按它过滤，防止把非本题的
    格点混进来。
    """
    per: dict[int, tuple[float, float]] = {}
    allow = set(y_nodes) if y_nodes else None
    for (xn, yn), v in vals.items():
        if allow is not None and yn not in allow:
            continue
        hi, lo = per.get(xn, (v, v))
        per[xn] = (max(hi, v), min(lo, v))
    return per


def table(parsed: dict[tuple[int, int], float],
          y_nodes: list[int] | None = None) -> dict[str, Any]:
    """报告/界面同源的表：纵向控制值 + 极值位置。"""
    per = surface_envelope(parsed, y_nodes)
    if not per:
        return {}
    xs = sorted(per)
    hi = max(xs, key=lambda x: per[x][0])
    lo = min(xs, key=lambda x: per[x][1])
    return {
        "rows": [{"x_node": x, "max": per[x][0], "min": per[x][1]} for x in xs],
        "max": per[hi][0], "max_x": hi,
        "min": per[lo][1], "min_x": lo,
        "count": len(parsed),
        "source": SOURCE,
    }
