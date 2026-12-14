#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""索力优化的 Midas 对拍：**优化带来的弯矩下降是不是物理事实**。

FEM 的 ``OPTIMIZE=1`` 解的是 ``min max|M主梁|``（切比雪夫 / IRLS），
Midas 的未知荷载系数（ULFC）解的是另一类问题（约束满足 + 系数平方和），
两侧**不是同一个优化问题**，不存在「优化解逐值对拍」这回事：``/db/ULF``
``/db/ULFG`` ``/db/ULC`` 本机全 404，``UNKNOWNLOADFACTOR`` 等结果表报
``error creating utbl``（类型不存在，不是空数据）。所以这里不宣称
「FEM ≡ Midas 的优化结果」，而是把 Midas 当成**独立的目标函数求值器**：

    同一几何 / 截面 / 材料 / 约束 / 恒载，只把索力换成 T0 与 T*，
    看主梁 max|My| 在第三方求解器里是否同样大幅下降。

这才是「优化有没有用」的可核验命题，且不需要 Midas 具备 min-max 优化器。

三条口径边界（结论必须照抄）：

1. **比的是同一组索力下的成桥态**：Midas 侧用 ``/db/PTNS`` 施加张拉，
   并迭代校准到 FEM 成桥态索力（FEM 的 COMPLETION 调索使索力精确命中
   目标，Midas 的 PTNS 是初始荷载、平衡后会被变形拉走，必须校准）。
2. **体系守卫按用户口径放宽**才得到可采纳算例（相邻索力比 3.97 > 默认
   1.5）。放宽不代表默认阈值下也会采纳，报告里写明。
3. 不宣称 Midas 也做了 min-max 优化；不宣称两侧优化解相同。
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

import model_doc as md                      # noqa: E402
import optin_spec as O                      # noqa: E402
import solver_3d                            # noqa: E402

# 用 `midas_batch_compare.MidasAPI`（薄封装 + `post`/`table` 便捷方法）。
# `midas_api_client.MidasAPI` 只有 `_req`，本模块大量用 post，故取前者；
# 结果表读取仍走本模块自己的 `_rows`（`table()` 把 LOAD_CASE_NAMES 写死成
# `["DL(ST)"]`，而这里每个位置一个工况，必须显式传工况名列表）。
from midas_batch_compare import MidasAPI   # noqa: E402

# 体系守卫：**用户口径放宽**，用来取得一个可采纳（APPLIED=1）的算例。
# 默认 90/100/1.5 下 min-max 解会把边跨索压到下限、相邻比冲到 4~50，
# 内核因此拒绝采纳。这是「目标函数缺平滑项」的问题，不是数值 bug。
WIDE_GUARD = {"deck_min": 80.0, "deck_max": 100.0, "adj_max": 8.0}

DISP_FIELDS = ["DX", "DY", "DZ", "RX", "RY", "RZ"]


# ---------------------------------------------------------------- FEM 侧
def fem_case(optimize: bool) -> tuple[Any, Any, dict]:
    """跑一次 FEM，返回 (ModelDoc, SolveResult, cable_opt 摘要)。"""
    d = md.ModelDoc("cable_stayed", {}, dimension="3d")
    cfg = O.default_config()
    if optimize:
        cfg["items"]["optimize"].update(
            {"enabled": True, "objective": "MINMAXM", **WIDE_GUARD})
    rep = O.apply_all(d, cfg)
    if rep["errors"]:
        raise RuntimeError(f"opt-in 应用失败：{rep['errors']}")
    out = Path(__file__).resolve().parent / "out" / "_cable_opt_parity"
    out.mkdir(parents=True, exist_ok=True)
    res = solver_3d.solve(d.model, None, out, "optimized.dat" if optimize else "baseline.dat")
    co = dict(res.cable_opt or {})
    return d, res, co


def fem_cable_tensions(res: Any) -> dict[int, float]:
    """成桥态**实际**索力（不是优化器给的 T*）：COMPLETION 调索后索力=目标。"""
    return {int(c["elem"]): float(c["T"]) for c in (res.cables or [])}


def fem_girder_peak(res: Any) -> float:
    vals = [abs(float(v["My"])) for v in (res.girder_ends or {}).values()
            if v and v.get("My") is not None]
    return max(vals) if vals else 0.0


# ---------------------------------------------------------------- Midas 侧
def _nu_of(mat_id: int, model: Any) -> float:
    """Midas 的 ν 由 E 与 G 反推：ν = E/(2G) − 1（G 来自引用该材料的实常数）。"""
    e = 0.0
    for mm in model.materials:
        if mm.id == mat_id:
            e = float(mm.E)
    g = 0.0
    for et in model.etypes:
        if et.mat == mat_id:
            for r in model.reals:
                if r.id == et.real and float(getattr(r, "G", 0.0) or 0.0) > 0:
                    g = float(r.G)
                    break
        if g > 0:
            break
    if e <= 0 or g <= 0:
        return 0.3
    nu = e / (2.0 * g) - 1.0
    return min(max(nu, 0.0), 0.49)


def build_midas(api: MidasAPI, model: Any, tensions: dict[int, float],
                case: str, ptns_scale: float) -> None:
    """把 ModelSpec3D 搬进 Midas，并施加张拉（``PTNS``）+ 恒载（``CNLD``）。

    ``ptns_scale`` 是「FEM 的 N」到「Midas PTNS 输入单位」的换算因子。
    """
    api.post("/doc/new", {})

    mats = {}
    for mm in model.materials:
        mats[str(mm.id)] = {
            "TYPE": "USER", "NAME": f"MAT{mm.id}",
            "PARAM": [{"P_TYPE": 2, "ELAST": float(mm.E),
                       "POISN": _nu_of(mm.id, model),
                       "THERMAL": 0.0, "DEN": float(getattr(mm, "dens", 0.0) or 0.0),
                       "MASS": 0.0}]}
    api.post("/db/MATL", {"Assign": mats})

    # 数值截面：BEAM 用 AREA/RXX/RYY/RZZ；索只需 AREA，但 Midas 要求四个都 >0。
    sects = {}
    for r in model.reals:
        a = float(getattr(r, "A", 0.0) or 0.0)
        if a <= 0:
            continue
        iy = float(getattr(r, "IY", 0.0) or 0.0)
        iz = float(getattr(r, "IZ", 0.0) or 0.0)
        j = float(getattr(r, "J", 0.0) or 0.0)
        sects[str(r.id)] = {
            "SECTTYPE": "VALUE", "SECT_NAME": f"SEC{r.id}", "CALC_OPT": False,
            "SECT_BEFORE": {
                "OFFSET_PT": "CC", "SHAPE": "SB",
                "USE_SHEAR_DEFORM": False, "USE_WARPING_EFFECT": False,
                "SECT_I": {"vSIZE": [1.0, 1.0, 0, 0, 0, 0, 0, 0],
                           "BUILT_FLAG": 0,
                           "STIFF": {"AREA": a,
                                     "RXX": j if j > 0 else 1e-6,
                                     "RYY": iy if iy > 0 else 1e-6,
                                     "RZZ": iz if iz > 0 else 1e-6}}}}
    api.post("/db/SECT", {"Assign": sects})

    api.post("/db/NODE", {"Assign": {
        str(n.id): {"X": float(n.x), "Y": float(n.y), "Z": float(n.z)}
        for n in model.nodes}})

    kind_of_etype = {et.id: str(et.kind).upper() for et in model.etypes}
    elem_of_etype = {et.id: et for et in model.etypes}
    elems = {}
    for e in model.elements:
        et = elem_of_etype[e.etype]
        kind = kind_of_etype[e.etype]
        elems[str(e.id)] = {
            "TYPE": "TRUSS" if kind in {"TRUSS", "CABLE", "STRUT"} else "BEAM",
            "MATL": et.mat, "SECT": et.real,
            "NODE": [e.n1, e.n2], "ANGLE": 0.0}
    api.post("/db/ELEM", {"Assign": elems})

    # 约束：同一节点多条 Boundary3D 需要合并成 7 位串。
    cons_dofs: dict[int, set[int]] = {}
    for b in model.boundaries:
        lo, hi = b.dofs
        cons_dofs.setdefault(b.node, set()).update(range(int(lo), int(hi) + 1))
    cons = {str(nid): {"ITEMS": [{"ID": 1, "CONSTRAINT": "".join(
        "1" if d in cons_dofs.get(nid, set()) else "0" for d in range(1, 8))}]}
        for nid in (n.id for n in model.nodes)}
    api.post("/db/CONS", {"Assign": cons})

    # 工况：DL（恒载）+ 每根索一个 PS（预张拉）。PTNS 必须挂在 PS 工况上，
    # 挂静力工况 Midas 不认；而 PS 与 DL 是不同工况，结果必须按组合叠加。
    # **`/db/STLD` 的 `Assign` 键必须是数字 id**：用 "DL" 当键时写入返回 200、
    # 但整条工况不落库（回读为空、分析报「没有输入分析所需的荷载」）。
    # 工况名放 NAME 里，且**不带 `(ST)` 后缀**（那是内部类型后缀）。
    stld = {"1": {"NAME": "DL", "TYPE": "D", "DESC": "deck dead load"}}
    for i, _eid in enumerate(sorted(tensions), 1):
        stld[str(i + 1)] = {"NAME": f"PT{i}", "TYPE": "PS",
                            "DESC": f"pretension {i}"}
    st, sd = api.post("/db/STLD", {"Assign": stld})
    # 成功时返回的是**回显**（`{'STLD': {...}}`），不是 `{'message': ...}`；
    # 只有带 `error` 才是失败，别把正常回显当错误。
    if isinstance(sd, dict) and "error" in sd:
        raise RuntimeError(f"STLD 写入失败：{str(sd)[:200]}")

    fld = {1: "FX", 2: "FY", 3: "FZ", 4: "MX", 5: "MY", 6: "MZ"}
    cnld: dict[str, dict] = {}
    for ld in model.loads:
        item = cnld.setdefault(str(ld.node), {"ITEMS": []})
        item["ITEMS"].append({"ID": len(item["ITEMS"]) + 1, "LCNAME": "DL",
                              fld[int(ld.dof)]: float(ld.value)})
    api.post("/db/CNLD", {"Assign": cnld})

    ptns = {}
    for i, eid in enumerate(sorted(tensions), 1):
        ptns[str(eid)] = {"ITEMS": [{"ID": 1, "LCNAME": f"PT{i}",
                                     "TENSION": float(tensions[eid]) * ptns_scale}]}
    api.post("/db/PTNS", {"Assign": ptns})
    return {"n_pt": len(tensions)}


def _lc_names(api: MidasAPI) -> list[str]:
    """回读工况名（不带 `(ST)`，那是查询时才要的后缀）。"""
    r = api._req("GET", "/db/STLD")
    d = r.get("data") or {}
    blk = d.get("STLD") if isinstance(d, dict) else None
    names = []
    for v in (blk or {}).values():
        if isinstance(v, dict) and v.get("NAME"):
            names.append(str(v["NAME"]))
    return names


def read_midas(api: MidasAPI) -> dict:
    """一次读全部工况的结果表，按 `Load` 分组（**不带** LOAD_CASE_NAMES 过滤）。

    带 49 个工况名过滤会返回空表（Midas 对多工况名列表的响应不稳定），
    而不过滤一次就能拿到全部行；`Load` 列给的是不带后缀的工况名。
    """
    out: dict[str, Any] = {"disp": {}, "force": {}, "truss": {}}
    for r in _rows(api, "DISPLACEMENTG", ["Node", "Load"] + DISP_FIELDS,
                   unit={"DIST": "M"}):
        lc = str(r["Load"])
        out["disp"].setdefault(lc, {})[int(float(r["Node"]))] = [
            float(r[f]) for f in DISP_FIELDS]
    for r in _rows(api, "BEAMFORCE"):
        if not str(r.get("Part", "")).startswith("I["):
            continue
        lc = str(r["Load"])
        out["force"].setdefault(lc, {})[int(float(r["Elem"]))] = {
            "Axial": float(r.get("Axial", 0.0) or 0.0),
            "Moment-y": float(r.get("Moment-y", 0.0) or 0.0),
            "Moment-z": float(r.get("Moment-z", 0.0) or 0.0)}
    try:
        for r in _rows(api, "TRUSSFORCE"):
            lc = str(r["Load"])
            out["truss"].setdefault(lc, {})[int(float(r["Elem"]))] = \
                float(r.get("Force-I", 0.0) or 0.0)
    except RuntimeError:
        pass
    return out


def _superpose(raw: dict, key: str, lcs: list[str]) -> dict:
    """线性叠加多个工况：Midas 不像阶段分析那样自动累加，结果表按工况分开。

    值可能是标量（桁架轴力）或定长序列（位移 6 分量），两种都要能叠加。
    """
    acc: dict = {}
    for lc in lcs:
        for k, v in (raw[key].get(lc) or {}).items():
            if isinstance(v, dict):
                cur = acc.setdefault(k, {kk: 0.0 for kk in v})
                for kk, vv in v.items():
                    cur[kk] += vv
            elif isinstance(v, (list, tuple)):
                cur = acc.setdefault(k, [0.0] * len(v))
                for i, vv in enumerate(v):
                    cur[i] += vv
            else:
                acc[k] = acc.get(k, 0.0) + v
    return acc


def run_case(api: MidasAPI, model: Any, t_target: dict[int, float],
             workdir: Path, tag: str, max_iter: int = 6,
             tol: float = 1e-6) -> dict:
    """建一次模型，校准 PTNS 到目标索力，再读成桥态。

    FEM 的 COMPLETION 调索使成桥态索力**精确等于**目标值；Midas 的 PTNS
    只是初始荷载，平衡后会被结构变形拉走（实测 682510 → 650306，−4.7%），
    不校准就把索力差当成"力学差异"了。

    校准用**影响矩阵一次求解**而不是不动点硬撞：线性结构里
    ``N = b + Σ_i (t_i / t_i⁰)·N_PT_i``（``b`` = 恒载工况的索力），所以
    跑一次就拿到整张 48×48 影响矩阵的每一列——每根索一个 PT 工况本来就是
    影响矩阵的一列。解 ``A·t = T_target − b`` 即精确解；不动点迭代在有交叉
    影响时收敛慢（实测 15 轮仍在 1.7e3）。
    """
    import numpy as np

    elems = sorted(t_target)
    ptns = {k: float(t_target[k]) for k in elems}
    build_midas(api, model, ptns, tag, 1.0)
    mcb = workdir / f"{tag}.mcb"
    hist: list[dict] = []

    def _solve_and_read() -> tuple[dict, dict]:
        api.post("/doc/saveas", {"Argument": str(mcb)})
        _st, info = api.post("/doc/anal", {}, timeout=300)
        if isinstance(info, dict) and "error" in info:
            raise RuntimeError(f"{tag} 分析失败：{str(info)[:200]}")
        return read_midas(api)

    def _resid(tot: dict) -> float:
        return max(abs(tot.get(k, 0.0) - t_target[k]) / max(abs(t_target[k]), 1.0)
                   for k in elems)

    raw = _solve_and_read()
    lcs = list(raw["truss"].keys())
    tot = _superpose(raw, "truss", lcs)
    hist.append({"iter": 1, "max_rel": _resid(tot)})

    # 影响矩阵：第 i 列 = 「只有第 i 根索张拉 t_i⁰」时的索力向量 / t_i⁰
    b = np.array([float((raw["truss"].get("DL") or {}).get(k, 0.0)) for k in elems])
    A = np.zeros((len(elems), len(elems)))
    for i, k in enumerate(elems):
        col = raw["truss"].get(f"PT{i + 1}") or {}
        A[:, i] = [float(col.get(kk, 0.0)) / ptns[k] for kk in elems]
    rhs = np.array([t_target[k] for k in elems]) - b
    t_new = np.linalg.solve(A, rhs)
    if not np.all(np.isfinite(t_new)):
        raise RuntimeError(f"{tag} 影响矩阵奇异，PTNS 校准失败")

    ptns = {k: float(t_new[i]) for i, k in enumerate(elems)}
    api._req("DELETE", "/db/PTNS")
    api.post("/db/PTNS", {"Assign": {
        str(eid): {"ITEMS": [{"ID": 1, "LCNAME": f"PT{i + 1}",
                              "TENSION": ptns[eid]}]}
        for i, eid in enumerate(elems)}})
    raw = _solve_and_read()
    lcs = list(raw["truss"].keys())
    tot = _superpose(raw, "truss", lcs)
    resid = _resid(tot)
    hist.append({"iter": 2, "max_rel": resid})

    # 兜底：解出的 PTNS 若有负值/病态导致一次校准不够，再用不动点收几步。
    for it in range(3, max_iter + 1):
        if resid <= tol:
            break
        for k in elems:
            ptns[k] += float(t_target[k]) - float(tot.get(k, 0.0))
        api._req("DELETE", "/db/PTNS")
        api.post("/db/PTNS", {"Assign": {
            str(eid): {"ITEMS": [{"ID": 1, "LCNAME": f"PT{i + 1}",
                                  "TENSION": ptns[eid]}]}
            for i, eid in enumerate(elems)}})
        raw = _solve_and_read()
        lcs = list(raw["truss"].keys())
        tot = _superpose(raw, "truss", lcs)
        resid = _resid(tot)
        hist.append({"iter": it, "max_rel": resid})
    if resid > tol:
        raise RuntimeError(f"{tag} PTNS 校准未收敛（resid={resid:.3g}）")

    force = _superpose(raw, "force", lcs)
    disp = _superpose(raw, "disp", lcs)
    truss = _superpose(raw, "truss", lcs)
    # **只取主梁单元**（本模型主梁 1..64，塔柱 71..102，索 111..158）。
    # FEM 的 `girder_ends` 只含主梁（水平梁判据），把塔柱混进来会让"峰值"
    # 变成塔底弯矩（实测 153.8 vs 主梁 35.5 MN·m，差 4 倍），对拍直接失真。
    # 主梁沿 X，Midas 的 Moment-y 与 FEM My 反号（CB3D01/02/09 口径），
    # 峰值取绝对值。
    peak = max((abs(v.get("Moment-y", 0.0))
                for eid, v in force.items() if 1 <= eid <= 64), default=0.0)
    return {"tag": tag, "peak_my": peak, "force": force, "disp": disp,
            "truss": truss, "resid": resid, "ptns": ptns, "hist": hist,
            "disp_peak": max((abs(v[2]) for v in disp.values()), default=0.0)}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--json", default="out/midas_cable_opt_result.json")
    args = ap.parse_args()

    api = MidasAPI()
    print("== FEM 侧 ==")
    d0, r0, co0 = fem_case(False)
    d1, r1, co1 = fem_case(True)
    t0, t1 = fem_cable_tensions(r0), fem_cable_tensions(r1)
    p0, p1 = fem_girder_peak(r0), fem_girder_peak(r1)
    print(f"  基线  max|My| = {p0:.6g} N·m")
    print(f"  优化  max|My| = {p1:.6g} N·m  ({(p1 / p0 - 1) * 100:+.2f}%)")
    print(f"  cable_opt status={co1.get('status')} applied={co1.get('applied')} "
          f"mpeak {co1.get('mpeak0'):.6g}->{co1.get('mpeak'):.6g} "
          f"final={co1.get('mpeak_final'):.6g}")
    print(f"  索力变化：max|T*/T0−1| = "
          f"{max(abs(t1[k] / t0[k] - 1) for k in t0):.4f}")

    wd = Path(__file__).resolve().parent / "out" / "_cable_opt_parity"
    wd.mkdir(parents=True, exist_ok=True)

    # 候选索力组：T0 / T* / T* 上下扰动 / T* 均匀化。
    # 这是本对拍的关键设计——**不要求两侧求解器口径等价**，只要求 Midas
    # 在它自己的口径里判断「哪组索力让主梁弯矩峰值最小」。口径差（FEM
    # 共转列式 vs Midas 线性）因此不污染"T* 是否更优"这个命题。
    mean_t1 = sum(t1.values()) / len(t1)
    cands: list[tuple[str, dict[int, float]]] = [
        ("T0（基线索力）", t0),
        ("T*（FEM 优化解）", t1),
        ("T*×0.95（偏小扰动）", {k: v * 0.95 for k, v in t1.items()}),
        ("T*×1.05（偏大扰动）", {k: v * 1.05 for k, v in t1.items()}),
        ("均匀索力（T* 均值）", {k: mean_t1 for k in t1}),
    ]

    rows = []
    for i, (label, tv) in enumerate(cands):
        print(f"\n== Midas 侧 [{label}] ==")
        for t in ("NODE", "ELEM", "STLD", "CNLD", "PTNS", "CONS", "MATL", "SECT"):
            api._req("DELETE", f"/db/{t}")
        try:
            rc = run_case(api, d1.model if i else d0.model, tv, wd, f"c{i}")
        except RuntimeError as e:                            # noqa: BLE001
            print(f"  失败：{e}")
            rows.append({"label": label, "error": str(e)})
            continue
        print(f"  PTNS 校准 {len(rc['hist'])} 轮 resid={rc['resid']:.2g} | "
              f"max|My| = {rc['peak_my']:.6g} N·m")
        rows.append({"label": label, "peak_my": rc["peak_my"],
                     "resid": rc["resid"], "iters": len(rc["hist"]),
                     "ptns_iters": [h["max_rel"] for h in rc["hist"]]})

    ok_rows = [r for r in rows if "peak_my" in r]
    best = min(ok_rows, key=lambda r: r["peak_my"]) if ok_rows else None
    base = next((r for r in ok_rows if r["label"].startswith("T0")), None)
    opt = next((r for r in ok_rows if r["label"].startswith("T*")), None)
    cmp: dict[str, Any] = {
        "fem_base_peak": p0, "fem_opt_peak": p1,
        "fem_drop_pct": (p1 / p0 - 1) * 100,
        "candidates": rows,
        "best_label": best["label"] if best else None,
        "logic": "Midas 侧独立判定：T* 的主梁 max|My| 必须是所有候选里最小的",
    }
    if base and opt:
        cmp["midas_base_peak"] = base["peak_my"]
        cmp["midas_opt_peak"] = opt["peak_my"]
        cmp["midas_drop_pct"] = (opt["peak_my"] / base["peak_my"] - 1) * 100
        cmp["rel_base"] = abs(base["peak_my"] - p0) / p0
        cmp["rel_opt"] = abs(opt["peak_my"] - p1) / p1

    print("\n== 对拍 ==")
    print(f"  {'候选':24s} {'Midas max|My| (N·m)':>22s}")
    for r in rows:
        v = r.get("peak_my")
        print(f"  {r['label']:24s} " +
              (f"{v:22.6g}" if v is not None else f"{r.get('error', ''):>22s}"))
    if best:
        cmp["ok"] = bool(best["label"].startswith("T*（"))
        print(f"\n  Midas 侧最优：{best['label']}")
    if base and opt:
        print(f"  同索力绝对值差：基线 rel={cmp['rel_base']:.2e}  "
              f"优化 rel={cmp['rel_opt']:.2e}")
        print(f"  下降幅度：FEM {cmp['fem_drop_pct']:+.2f}%  "
              f"Midas {cmp['midas_drop_pct']:+.2f}%")
    Path(__file__).resolve().parent.joinpath(args.json).write_text(
        json.dumps(cmp, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"\n结论：{'通过' if cmp.get('ok') else '未通过'}（写 {args.json}）")
    return 0 if cmp.get("ok") else 1


def _rows(api: MidasAPI, ttype: str, comps=None, names=None,
          unit=None) -> list[dict]:
    arg: dict[str, Any] = {
        "TABLE_NAME": "cmp", "TABLE_TYPE": ttype,
        "STYLES": {"FORMAT": "Scientific", "PLACE": 12}}
    if comps:
        arg["COMPONENTS"] = comps
    if names:
        arg["LOAD_CASE_NAMES"] = names
    if unit is not None:
        arg["UNIT"] = unit
    r = api._req("POST", "/post/table", {"Argument": arg}, timeout=180)
    d = r["data"]
    if not r["ok"] or "error" in d:
        raise RuntimeError(f"{ttype}: {str(d)[:220]}")
    for v in (d.values() if isinstance(d, dict) else []):
        if isinstance(v, dict) and "DATA" in v and "HEAD" in v:
            return [dict(zip(v["HEAD"], row)) for row in v["DATA"]]
    return []


if __name__ == "__main__":
    raise SystemExit(main())


if __name__ == "__main__":
    raise SystemExit(main())
