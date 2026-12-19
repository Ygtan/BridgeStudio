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
PSC_SOURCE = ("BridgeSpec.prestresses(Ap/Ep/fpk/loss_ref/线形) + "
              "Solve2DResult.tendon.forces（内核自动生成 CABLE 单元结果）")
PSC_DEFAULT_FPK = 1.86e9
PSC_CONTROL_RATIO = 0.75
PSC_BOUNDARY_NOTE = (
    "本表为 2D 一次线性静力 METHOD=TENDON 的同批结果信息表：取同束自动筋单元"
    "轴力中位值作为代表，σpe=Fmed/Ap，仅与 0.75fpk 作信息性比较；伸长量按同一批"
    "已算筋段的端力积分 Σ[0.5(N1+N2)·Lseg/(Ap·Ep)]，筋段长度按模型梁链与"
    "控制点/偏心线形重建。它不是逐阶段时变损失、不含松弛/收缩徐变/锚固回缩的"
    "迭代更新，也不是 Midas PSC 规范承载力或裂缝合格判定；Ap=0 时写"
    "「未做：未给 Ap」，不猜面积。"
)
PSC_STATUS_TEXT: dict[str, str] = {
    "not_requested": "本次未产出 2D TENDON PSC 应力/伸长量信息表。",
    "no_tendon_output": "本次没有可用的 2D TENDON 自动筋单元力，无法生成 PSC 信息表。",
    "no_tendon_model": "模型没有按 TENDON 有效方式求解的 *PRESTRESS 束，无法生成 PSC 信息表。",
    "bad_mapping": "自动筋单元数与模型 TENDON 束链长度不一致，拒绝猜测分组，不出 PSC 信息表。",
    "ok": "2D TENDON PSC 信息表：{n} 束，σpe 与 0.75fpk 仅作信息性比较。",
}


def _fmt(v: float | None, digits: int = 2) -> str:
    if v is None:
        return "—"
    if not math.isfinite(float(v)):
        return "—"
    return f"{float(v):.{digits}f}"


def psc_status_text(d: Mapping[str, Any] | None) -> str:
    s = dict(d or {})
    st = str(s.get("status") or "not_requested")
    text = PSC_STATUS_TEXT.get(
        st, "2D TENDON PSC 信息表状态未知，不出表、不补零。")
    if st == "ok":
        return text.format(n=len(s.get("rows") or []))
    reason = s.get("reason")
    return text + (" 信息：" + str(reason)[-160:] if reason else "")


def _effective_method(spec: Any, ps: Any) -> str:
    m = str(getattr(ps, "method", "EQUIV") or "EQUIV").upper()
    if m == "AUTO":
        return ("TENDON" if str(getattr(spec, "analysis", "LINEAR")).upper()
                == "NONLINEAR" else "EQUIV")
    return m


def tendon_polyline_geometry(spec: Any, ps: Any) -> tuple[list[float], float] | None:
    """按内核同一线形规则重建自动筋节点与逐段长度；缺几何不猜。"""
    nodes = {int(getattr(n, "id", 0)): (
        float(getattr(n, "x", 0.0) or 0.0),
        float(getattr(n, "y", 0.0) or 0.0))
        for n in (getattr(spec, "nodes", None) or [])}
    elems = {int(getattr(e, "id", 0)): e
             for e in (getattr(spec, "elements", None) or [])}
    chain: list[int] = []
    for i, eid in enumerate(getattr(ps, "elems", None) or []):
        e = elems.get(int(eid))
        if e is None:
            return None
        a, b = int(getattr(e, "n1", 0) or 0), int(getattr(e, "n2", 0) or 0)
        if i == 0:
            chain = [a, b]
        else:
            if a != chain[-1]:
                return None
            chain.append(b)
    if len(chain) < 2 or any(nid not in nodes for nid in chain):
        return None
    p0, p1 = nodes[chain[0]], nodes[chain[-1]]
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    span = math.hypot(dx, dy)
    if not math.isfinite(span) or span <= 0.0:
        return None
    tx, ty = dx / span, dy / span
    nx, ny = -ty, tx
    profile = list(getattr(ps, "profile", None) or [])
    if profile and len(profile) != len(chain):
        return None
    pts: list[tuple[float, float]] = []
    for k, nid in enumerate(chain):
        px, py = nodes[nid]
        s = max(0.0, min(span, (px - p0[0]) * tx + (py - p0[1]) * ty))
        xi = s / span
        if profile:
            ev = float(profile[k])
        else:
            ev = ((1.0 - xi) * float(getattr(ps, "E1", 0.0) or 0.0)
                  + xi * float(getattr(ps, "E2", 0.0) or 0.0)
                  + 4.0 * float(getattr(ps, "F", 0.0) or 0.0) * xi * (1.0 - xi))
        if not math.isfinite(ev):
            return None
        pts.append((px - ev * nx, py - ev * ny))
    segs = [math.hypot(pts[k + 1][0] - pts[k][0], pts[k + 1][1] - pts[k][1])
            for k in range(len(pts) - 1)]
    total = sum(segs)
    if not segs or not math.isfinite(total) or total <= 0.0:
        return None
    return segs, total


def evaluate_psc(spec: Any, tendon_state: Mapping[str, Any] | None) -> dict[str, Any]:
    """从模型束参数与同批自动筋力生成 2D TENDON PSC 信息表状态。"""
    ts = dict(tendon_state or {})
    st = str(ts.get("status") or "not_requested")
    if st == "not_requested":
        return {"status": "not_requested", "source": PSC_SOURCE, "rows": []}
    if st != "ok":
        return {"status": "no_tendon_output", "source": PSC_SOURCE, "rows": [],
                "reason": ts.get("note") or st}
    forces = ts.get("forces") or {}
    if not forces:
        return {"status": "no_tendon_output", "source": PSC_SOURCE, "rows": [],
                "reason": "tendon.forces 为空"}
    tendons = [ps for ps in (getattr(spec, "prestresses", None) or [])
               if _effective_method(spec, ps) == "TENDON"]
    if not tendons:
        return {"status": "no_tendon_model", "source": PSC_SOURCE, "rows": [],
                "reason": "模型没有 TENDON 束"}
    ids = sorted(int(k) for k in forces)
    expected = sum(len(getattr(ps, "elems", None) or []) for ps in tendons)
    if len(ids) != expected or expected <= 0:
        return {"status": "bad_mapping", "source": PSC_SOURCE, "rows": [],
                "reason": f"TENDON 束链期望 {expected} 个自动筋单元，实际 {len(ids)} 个"}
    # FEM-Eigen processPrestress 按模型 prestresses 顺序逐束追加 CABLE 单元，
    # 新编号严格递增；总数已核对，下面按各束实际单元链长度顺序切分，不猜编号
    # 规律（中间可能夹着 RIGID_PIN 与原始单元，只消费 solve_2d 隔离出的 CABLE）。
    loss_tables = getattr(spec, "prestress_losses", None) or {}
    rows: list[list[str]] = []
    pos = 0
    for ps in tendons:
        nseg = len(getattr(ps, "elems", None) or [])
        chunk_ids = ids[pos:pos + nseg]
        pos += nseg
        chunk = [forces[eid] for eid in chunk_ids]
        means = sorted(float(r["mean"]) for r in chunk)
        median = means[len(means) // 2]
        ap = float(getattr(ps, "Ap", 0.0) or 0.0)
        ep = float(getattr(ps, "Ep", 0.0) or 0.0)
        p_val = float(getattr(ps, "P", 0.0) or 0.0)
        fpk = float(getattr(ps, "fpk", 0.0) or 0.0)
        if fpk <= 0.0:
            lt = loss_tables.get(int(getattr(ps, "loss_ref", 0) or 0))
            fpk = float(getattr(lt, "fpk", 0.0) or 0.0) if lt is not None else 0.0
        if fpk <= 0.0:
            fpk = PSC_DEFAULT_FPK
        geo = tendon_polyline_geometry(spec, ps)
        segs, total_len = geo if geo is not None else (None, None)
        sigma = limit = elong = None
        if ap <= 0.0:
            status = "未做：未给 Ap"
        else:
            sigma = median / ap
            limit = PSC_CONTROL_RATIO * fpk
            if segs is not None and ep > 0.0 and len(segs) == len(chunk):
                elong = sum(
                    0.5 * (float(r["N1"]) + float(r["N2"])) * segs[k]
                    for k, r in enumerate(chunk)
                ) / (ap * ep)
            status = ("信息性通过" if sigma <= limit * (1.0 + 1e-9)
                      else "信息性超限")
        rows.append([
            str(getattr(ps, "id", "")),
            str(nseg),
            _fmt(ap * 1e6, 0) if ap > 0.0 else "—",
            _fmt(p_val / 1e3, 1),
            _fmt(median / 1e3, 1),
            _fmt(sigma / 1e6 if sigma is not None else None, 2),
            _fmt(limit / 1e6 if limit is not None else None, 1),
            _fmt(total_len, 3),
            _fmt(elong * 1000.0 if elong is not None else None, 2),
            status,
        ])
    return {"status": "ok", "source": PSC_SOURCE, "rows": rows,
            "n_tendons": len(tendons)}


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


def psc_table(state: Mapping[str, Any] | None) -> dict[str, Any] | None:
    """2D TENDON 应力/伸长量信息表；状态非 ok 返回 None，不摆空表。"""
    s = dict(state or {})
    if s.get("status") != "ok" or not s.get("rows"):
        return None
    return {
        "title": "2D 预应力筋应力/伸长量信息表（METHOD=TENDON 静力协同，信息性）",
        "headers": ["束号", "筋段数", "Ap (mm²)", "P (kN)",
                    "协同筋力中位 (kN)", "σpe (MPa)", "0.75fpk (MPa)",
                    "束长 L (m)", "伸长量 (mm)", "状态"],
        "rows": s["rows"],
        "note": PSC_BOUNDARY_NOTE + " 来源：" + PSC_SOURCE + "。",
    }
