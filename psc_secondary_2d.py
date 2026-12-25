"""2D ``METHOD=TENDON`` 钢束-混凝土协同的主/次弯矩分离（opt-in，真跑内核）。

JTG 3362-2018 §6.1.6 条文说明给出后张法超静定结构次弯矩的定义::

    M_p2 = M_r - M_1,    M_1 = N_p · e_pn

其中 ``M_r`` 为预加力等效荷载在超静定结构上产生的总弯矩，``M_1`` 为预加力
对净截面重心的偏心所引起的主弯矩。FEM-Eigen 2D 内核已实现
``METHOD=TENDON`` 的独立 ``CABLE`` 筋单元 + ``RIGID_PIN`` 销接刚臂 +
``istrn = Pe/(Ep·Ap)`` 初应变协同，筋力真实参与轴向/弯曲变形；因此本模块
**不另造一套协同力学**，而是：

1. 克隆同一次模型，清空全部外荷载（节点荷载、单元荷载、自重、温度、
   重力），但完整保留 TENDON 束、初应变、截面与约束；
2. 用同一 ``example_mixed.exe`` 真跑「仅预应力」工况，解析原梁端弯矩
   ``M_r`` 与协同后自动 ``CABLE`` 单元轴力 ``N_p``；
3. 按内核同源线形几何重建逐梁端偏心 ``e_pn``，得到 ``M_1 = -N_p · e_pn``
   （符号由内核 2D 梁端弯矩约定标定：束在梁下方 e>0 时产生负弯矩），
   逐梁端分离 ``M_p2 = M_r - M_1``。

**边界（如实保留）**：仅适用于 2D 非阶段 ``METHOD=TENDON`` 线性静力模型；
``METHOD=EQUIV`` 束没有独立协同束力，阶段束的时变次内力重分布未开展，均
显式拒绝/标 not_supported，不以应力比或等效荷载近似替代。不改默认求解路径，
默认不调用本模块。
"""
from __future__ import annotations

import copy
import math
import tempfile
from pathlib import Path
from typing import Any, Mapping

from fem_eigen_export import parse_result
from psc_tendon_2d import _effective_method

SOURCE = "bridgestudio.psc_secondary_2d（example_mixed.exe 仅预应力真跑）"
BASIS = "JTG 3362-2018 §6.1.6 条文说明（M_p2 = M_r − M_1，M_1 = N_p·e_pn）"
_ZERO_TOL = 1e-6


def _f(v: Any) -> float | None:
    try:
        x = float(v)
    except (TypeError, ValueError):
        return None
    return x if x == x and abs(x) != float("inf") else None


def _fmt(v: float | None, nd: int = 2) -> str:
    return "—" if v is None else f"{v:.{nd}f}"


def _tendon_specs(spec: Any) -> list[Any]:
    return [ps for ps in (getattr(spec, "prestresses", None) or [])
            if _effective_method(spec, ps) == "TENDON"]


def _chain_nodes(spec: Any, ps: Any) -> list[int] | None:
    """按 ELEM 链返回梁节点序列；与内核 processPrestress 同序。"""
    elems = {int(e.id): e for e in (getattr(spec, "elements", None) or [])}
    chain: list[int] = []
    for i, eid in enumerate(getattr(ps, "elems", None) or []):
        e = elems.get(int(eid))
        if e is None:
            return None
        a, b = int(getattr(e, "n1", 0) or 0), int(getattr(e, "n2", 0) or 0)
        if i == 0:
            chain = [a, b]
        elif a != chain[-1]:
            return None
        else:
            chain.append(b)
    return chain if len(chain) >= 2 else None


def _chain_eccentricities(spec: Any, ps: Any) -> list[float] | None:
    """重建梁节点链各点处内核偏心距 e（m，向下为正）；与 processPrestress 同式。"""
    nodes = {int(n.id): (float(getattr(n, "x", 0.0) or 0.0),
                         float(getattr(n, "y", 0.0) or 0.0))
             for n in (getattr(spec, "nodes", None) or [])}
    chain = _chain_nodes(spec, ps)
    if chain is None or any(nid not in nodes for nid in chain):
        return None
    p0, p1 = nodes[chain[0]], nodes[chain[-1]]
    span = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
    if not math.isfinite(span) or span <= 0.0:
        return None
    tx, ty = (p1[0] - p0[0]) / span, (p1[1] - p0[1]) / span
    profile = list(getattr(ps, "profile", None) or [])
    if profile and len(profile) != len(chain):
        return None
    out: list[float] = []
    for k, nid in enumerate(chain):
        px, py = nodes[nid]
        s = max(0.0, min(span, (px - p0[0]) * tx + (py - p0[1]) * ty))
        xi = s / span
        if profile:
            ev = _f(profile[k])
        else:
            ev = ((1.0 - xi) * float(getattr(ps, "E1", 0.0) or 0.0)
                  + xi * float(getattr(ps, "E2", 0.0) or 0.0)
                  + 4.0 * float(getattr(ps, "F", 0.0) or 0.0) * xi * (1.0 - xi))
        if ev is None or not math.isfinite(ev):
            return None
        out.append(ev)
    return out


def _prestress_only_spec(spec: Any) -> Any:
    """清空外荷载、保留 TENDON 协同与约束的克隆模型。"""
    clone = copy.deepcopy(spec)
    for attr in ("nodal_loads", "elem_loads", "self_weights",
                 "element_temperatures", "temp_profiles"):
        if hasattr(clone, attr):
            setattr(clone, attr, [])
    if hasattr(clone, "uniform_temperature"):
        clone.uniform_temperature = None
    if hasattr(clone, "gravity"):
        clone.gravity = 0.0
    return clone


def _cable_groups(spec: Any, cable_forces: Mapping[int, Mapping[str, Any]]
                  ) -> list[dict[str, Any]] | None:
    """按内核 processPrestress 的追加顺序，把自动 CABLE 单元切分回各束。"""
    tendons = _tendon_specs(spec)
    ids = sorted(int(k) for k in cable_forces)
    expected = sum(len(getattr(ps, "elems", None) or []) for ps in tendons)
    if expected <= 0 or len(ids) != expected:
        return None
    groups: list[dict[str, Any]] = []
    pos = 0
    for ps in tendons:
        nseg = len(getattr(ps, "elems", None) or [])
        chunk_ids = ids[pos:pos + nseg]
        pos += nseg
        chain = _chain_nodes(spec, ps)
        ecc = _chain_eccentricities(spec, ps)
        if chain is None or ecc is None or len(ecc) != len(chain):
            return None
        values = [0.5 * (float(cable_forces[eid]["N1"])
                         + float(cable_forces[eid]["N2"])) for eid in chunk_ids]
        groups.append({"ps": ps, "ids": chunk_ids, "chain": chain,
                       "ecc": ecc, "values": values})
    return groups


def evaluate(spec: Any, *, out_dir: str | Path | None = None,
             timeout: float = 60.0) -> dict[str, Any]:
    """分离 ``METHOD=TENDON`` 协同的主弯矩 M_1 与次弯矩 M_p2。"""
    out: dict[str, Any] = {
        "source": SOURCE, "status": "not_applicable", "basis": BASIS,
        "reason": "", "tendons": [], "rows": [], "checks": [],
        "tables": {}, "note": "",
    }
    if any(getattr(st, "prestresses", None)
           for st in (getattr(spec, "stages", None) or [])):
        out["status"] = "not_supported"
        out["reason"] = ("阶段束时变次内力重分布未开展，本模块仅支持 2D 非阶段"
                         " METHOD=TENDON 线性静力模型。")
        return out
    tendons = _tendon_specs(spec)
    if not tendons:
        if getattr(spec, "prestresses", None):
            out["status"] = "not_supported"
            out["reason"] = ("模型只有 METHOD=EQUIV 预应力束：等效荷载与外荷载在内核"
                             "装配中混合，且无独立协同束力 N_p，不能按 M_p2=M_r−M_1 "
                             "分离次内力；需显式 METHOD=TENDON 协同模型。")
        else:
            out["reason"] = "模型没有预应力束，不做主/次弯矩分离。"
        return out
    if getattr(spec, "stages", None):
        out["status"] = "not_supported"
        out["reason"] = ("阶段束时变次内力重分布未开展，本模块仅支持 2D 非阶段"
                         " METHOD=TENDON 线性静力模型。")
        return out
    from solve_2d import _find_exe, _run

    exe = _find_exe("example_mixed.exe")
    if exe is None:
        out["status"] = "error"
        out["reason"] = "未找到 example_mixed.exe，无法真跑仅预应力工况。"
        return out
    clone = _prestress_only_spec(spec)
    dat_text = clone.to_dat()
    own_tmp = out_dir is None
    work = Path(tempfile.mkdtemp(prefix="psc_secondary_")) if own_tmp else Path(out_dir)
    work.mkdir(parents=True, exist_ok=True)
    dat_path = work / "psc_prestress_only.dat"
    dat_path.write_text(dat_text, encoding="utf-8", newline="\n")
    stdout = _run(exe, dat_path.name, work, timeout)
    result_path = dat_path.with_suffix(".result")
    if not result_path.is_file():
        out["status"] = "error"
        out["reason"] = f"仅预应力工况内核未写出结果文件：{(stdout or '')[-300:]}"
        return out
    parsed = parse_result(result_path)
    raw = parsed["elements"]
    original_ids = {int(e.id) for e in (getattr(spec, "elements", None) or [])}
    beam_forces = {eid: v for eid, v in raw.items() if eid in original_ids}
    cable_forces = {eid: v for eid, v in raw.items()
                    if str(v.get("type", "")).upper() == "CABLE"}
    groups = _cable_groups(spec, cable_forces)
    if groups is None or not beam_forces:
        out["status"] = "error"
        out["reason"] = ("自动 CABLE 单元数或梁单元内力与模型束链不匹配，"
                         "拒绝猜测分组，不出次弯矩表。")
        return out

    # 逐梁端累积 M_1 = -Σ N_p · e_pn；N_p 取该束段协同轴力的两端均值。
    m1_by_end: dict[tuple[int, str], float] = {}
    np_by_end: dict[tuple[int, str], float] = {}
    tendon_rows: list[dict[str, Any]] = []
    for g in groups:
        ps = g["ps"]
        chain, ecc = g["chain"], g["ecc"]
        values = g["values"]
        n_p = sum(values) / len(values)
        ap = float(getattr(ps, "Ap", 0.0) or 0.0)
        sig_pe = n_p / ap if ap > 0.0 else None
        ap_mm2 = ap * 1e6
        tendon_rows.append({
            "id": int(getattr(ps, "id", 0) or 0),
            "N_p_N": n_p, "Ap_mm2": ap_mm2,
            "sigma_pe_MPa": sig_pe / 1e6 if sig_pe is not None else None,
            "n_segments": len(g["ids"]),
            "e_min_m": min(ecc), "e_max_m": max(ecc),
        })
        elems = {int(e.id): e for e in (getattr(spec, "elements", None) or [])}
        for k, eid in enumerate(getattr(ps, "elems", None) or []):
            e = elems.get(int(eid))
            if e is None:
                continue
            n1, n2 = int(getattr(e, "n1", 0) or 0), int(getattr(e, "n2", 0) or 0)
            if n1 != chain[k] or n2 != chain[k + 1]:
                continue
            # 内核约定 e 向下为正；束在梁下方 e>0 ⇒ 梁端主弯矩为负。
            # 逐段用该 CABLE 段协同轴力，保证与内核局部平衡逐段自洽。
            seg_n = values[k]
            m1_by_end[(int(eid), "i")] = m1_by_end.get((int(eid), "i"), 0.0) - seg_n * ecc[k]
            m1_by_end[(int(eid), "j")] = m1_by_end.get((int(eid), "j"), 0.0) - seg_n * ecc[k + 1]
            np_by_end[(int(eid), "i")] = np_by_end.get((int(eid), "i"), 0.0) + seg_n
            np_by_end[(int(eid), "j")] = np_by_end.get((int(eid), "j"), 0.0) + seg_n

    rows: list[dict[str, Any]] = []
    worst = 0.0
    for eid, f in sorted(beam_forces.items()):
        for end, key in (("i", "M1"), ("j", "M2")):
            mr = float(f[key])
            m1 = m1_by_end.get((eid, end), 0.0)
            mp2 = mr - m1
            worst = max(worst, abs(mp2))
            rows.append({"elem": eid, "end": end, "Mr_Nm": mr,
                         "M1_Nm": m1, "Mp2_Nm": mp2,
                         "N_p_N": np_by_end.get((eid, end), 0.0)})
    if not rows:
        out["status"] = "error"
        out["reason"] = "仅预应力工况没有可分离的梁端内力。"
        return out

    scale = max(max(abs(r["Mr_Nm"]) for r in rows), 1.0)
    out["status"] = "ok"
    out["tendons"] = tendon_rows
    out["rows"] = rows
    out["max_abs_mp2_Nm"] = worst
    out["checks"] = [{
        "name": "钢束-混凝土协同主/次弯矩分离（JTG 3362 §6.1.6）",
        "status": "ok",
        "basis": BASIS,
        "detail": (f"{len(tendon_rows)} 束、{len(rows)} 个梁端；"
                   f"max|M_p2|={worst/1e3:.2f} kN·m（M_r 量级 {scale/1e3:.2f} kN·m）；"
                   "静定构型应恒为 0，超静定构型由支座约束产生。"),
    }]
    out["tables"] = {
        "psc_secondary_moment_table": {
            "title": "2D TENDON 协同主弯矩与次弯矩分离（仅预应力工况）",
            "headers": ["单元", "端", "N_p (kN)", "M_r (kN·m)",
                        "M_1 (kN·m)", "M_p2 (kN·m)"],
            "rows": [[r["elem"], r["end"], _fmt(r["N_p_N"] / 1e3, 1),
                      _fmt(r["Mr_Nm"] / 1e3, 2), _fmt(r["M1_Nm"] / 1e3, 2),
                      _fmt(r["Mp2_Nm"] / 1e3, 2)] for r in rows],
            "note": ("同一模型清空外荷载后真跑 example_mixed.exe 得 M_r 与协同束力 "
                     "N_p；M_1 = −N_p·e_pn，M_p2 = M_r − M_1（JTG 3362 §6.1.6 "
                     "条文说明）。次弯矩按预加力单独作用分离，不含活载/温度次效应；"
                     "荷载组合中 M_p2 的正负号按 §6.4.4 注与 M_s 方向取。"),
        },
        "psc_tendon_force_table": {
            "title": "仅预应力工况协同束力 N_p",
            "headers": ["束号", "N_p (kN)", "Ap (mm²)", "σpe (MPa)",
                        "束段数", "e 范围 (m)"],
            "rows": [[t["id"], _fmt(t["N_p_N"] / 1e3, 1),
                      _fmt(t["Ap_mm2"], 0), _fmt(t["sigma_pe_MPa"], 1),
                      t["n_segments"],
                      f"{t['e_min_m']:.3f} ~ {t['e_max_m']:.3f}"]
                     for t in tendon_rows],
            "note": "N_p 为内核协同后自动 CABLE 单元轴力均值，非张拉端 P 或 P·RATIO。",
        },
    }
    out["note"] = ("仅预应力真跑分离；不改主求解 .dat 与默认结果。"
                   "METHOD=EQUIV 与阶段束仍列未验清单。")
    return out


def status_text(d: Mapping[str, Any] | None) -> str:
    s = dict(d or {})
    st = str(s.get("status") or "not_applicable")
    if st == "ok":
        return ("2D TENDON 协同主/次弯矩分离："
                + str((s.get("checks") or [{}])[0].get("detail") or ""))
    if st == "not_supported":
        return "2D 主/次弯矩分离未开展：" + str(s.get("reason") or "")
    if st == "error":
        return "2D 主/次弯矩分离失败：" + str(s.get("reason") or "")[-160:]
    return "2D 主/次弯矩分离：" + str(s.get("reason") or "未请求")
