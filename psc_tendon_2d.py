"""2D 线性静力 ``METHOD=TENDON`` 筋—混凝土协同结果的口径层。

只整理内核同一次静力解产生的自动筋单元力，不重算预应力、不把总损失比
当作时效损失、也不把一次静力协同结果冒充完整施工阶段验算。
"""

from __future__ import annotations

import math
from typing import Any, Mapping

SOURCE = "Solve2DResult.tendon.forces（内核自动生成 CABLE 单元结果）"
BOUNDARY_NOTE = (
    "本表为 METHOD=TENDON 一次线性静力解的自动筋单元力：筋单元与销接刚臂由内核"
    "生成，真实参与轴向/弯曲变形，因而包含该静力工况下的筋—混凝土协同和弹性缩短。"
    "它不是完整施工阶段时变分析：不自动更新逐阶段摩阻/锚固/弹性压缩/松弛/收缩"
    "徐变损失，不含张拉顺序、混凝土龄期、次内力时效重分布，也不构成预应力"
    "承载力或正常使用极限状态合格判定。方法、P 与 LOSSREF 必须由模型显式给出。"
)


def analyze(
    tendon_forces: Mapping[int, Mapping[str, float]], *,
    generated_non_tendon: int = 0,
) -> dict[str, Any]:
    if not tendon_forces:
        return {"status": "no_tendon_output", "source": SOURCE,
                "forces": {}, "rows": [], "n_tendon_elems": 0,
                "generated_non_tendon": int(generated_non_tendon),
                "note": "模型未产生可识别的自动筋单元结果。"}
    forces: dict[int, dict[str, float]] = {}
    vals: list[float] = []
    for eid, raw in sorted(tendon_forces.items()):
        try:
            N1, N2 = float(raw["N1"]), float(raw["N2"])
        except (KeyError, TypeError, ValueError):
            return {"status": "invalid", "source": SOURCE, "forces": {},
                    "rows": [], "n_tendon_elems": 0,
                    "generated_non_tendon": int(generated_non_tendon),
                    "note": f"筋单元 {eid} 缺少 N1/N2 数值。"}
        if not math.isfinite(N1) or not math.isfinite(N2):
            return {"status": "invalid", "source": SOURCE, "forces": {},
                    "rows": [], "n_tendon_elems": 0,
                    "generated_non_tendon": int(generated_non_tendon),
                    "note": f"筋单元 {eid} 的 N1/N2 非有限。"}
        mean = 0.5 * (N1 + N2)
        row = {"N1": N1, "N2": N2, "mean": mean,
               "variation": abs(N1 - N2) / max(abs(mean), 1.0)}
        forces[int(eid)] = row
        vals.append(mean)
    lo, hi = min(vals), max(vals)
    sorted_vals = sorted(vals)
    median = sorted_vals[len(vals) // 2]
    spread = (hi - lo) / max(abs(median), 1.0)
    interior = sorted_vals[2:-2] if len(sorted_vals) >= 7 else sorted_vals
    interior_spread = (max(interior) - min(interior)) / max(abs(median), 1.0)
    return {
        "status": "ok", "source": SOURCE, "method": "TENDON",
        "static_linear": True, "collaborative": True,
        "time_dependent": False, "staged": False,
        "forces": forces,
        "rows": [{"elem": eid, **row} for eid, row in forces.items()],
        "n_tendon_elems": len(forces),
        "generated_non_tendon": int(generated_non_tendon),
        "force_min_N": lo, "force_max_N": hi, "force_median_N": median,
        "force_spread_rel": spread,
        "force_interior_spread_rel": interior_spread,
        "max_end_variation_rel": max(r["variation"] for r in forces.values()),
        "note": ("自动筋单元已与混凝土梁按同一静力方程组协同；"
                 f"共 {len(forces)} 个筋段，筋力中位 {median / 1e3:,.1f} kN、"
                 f"全长极差/中位 {spread:.3e}，去首末两段后 {interior_spread:.3e}。"),
    }


def table(state: Mapping[str, Any] | None) -> dict[str, Any]:
    s = dict(state or {})
    rows = s.get("rows") or []
    return {
        "title": "2D 预应力筋单元力（METHOD=TENDON 静力协同）",
        "headers": ["筋单元", "i端轴力 (kN)", "j端轴力 (kN)",
                    "平均轴力 (kN)", "端差/平均"],
        "rows": [[r["elem"], f"{r['N1'] / 1e3:,.2f}",
                  f"{r['N2'] / 1e3:,.2f}", f"{r['mean'] / 1e3:,.2f}",
                  f"{r['variation']:.3e}"] for r in rows],
        "note": (f"筋力中位 {float(s.get('force_median_N', 0.0)) / 1e3:,.1f} kN，"
                 f"全长极差/中位 {float(s.get('force_spread_rel', 0.0)):.3e}"
                 f"（去首末两段 {float(s.get('force_interior_spread_rel', 0.0)):.3e}）。"
                 + BOUNDARY_NOTE),
    }
