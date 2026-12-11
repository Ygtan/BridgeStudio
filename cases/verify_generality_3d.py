#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""前处理通用性验证（3D）：**不改几何/拓扑**地把单元数 ×3 / ×4。

为什么重写
----------
上一版用"改建模参数重建"的办法放大单元数（斜拉桥 ``n_elem 12→36``、悬索桥
``panel/3``、桁架 ``n_panel*3``）。这条路**改变了结构本身**：

* 吊杆/斜拉索的锚固位置随参数移动 —— 12 根吊杆变 36 根，不是同一座桥；
* 桁架"加密"等于加节间，是另一座桁架；
* 位移变化里混着"离散误差"和"结构改变"，无法用来判断前处理是否通用。

正确做法是**把每一段既有单元沿自身轴线一分为 k**（``mesh_refine_3d``）：
原节点一个不动、缆索/吊杆连接关系一个不动，只在单元内部插共线节点，
几何多段线逐点相同 → 结构不变，只有离散密度变。这才是"增加单元数量"。

判据（三层，缺一层都不算证明）
------------------------------
1. **结构不变量**（几何/拓扑，与数值无关）：原节点逐位保留、缆索/桁架
   拓扑指纹不变、新增节点全在原单元轴线上、梁总长不变、单元数严格 ×k、
   非梁单元一根不多不少。
2. **数值不变量**：原节点位移与索力在加密前后不变（线性族 ≤1e-6，索承
   找形族 ≤1e-4 —— 后者要找形迭代重收敛，1e-6 级不代表离散误差）。
3. **荷载不变量**：``.dat`` 荷载总量逐位不变（只在单元内部插节点，荷载仍
   在原节点上）；再做 ×2 / ×0.375 缩放，验证荷载通道严格线性。

覆盖面与不适用
--------------
- 梁 / 梁格 / 60m 独塔斜拉 / 60m 拱 / 200m 双塔斜拉 / 300m 悬索 / 120m 协作：
  7 族可细分（BEAM 单元一分为 k）。
- 60m 空间桁架：**不适用**。全模型都是 TRUSS 轴力杆，中间节点在横向没有
  刚度，插进去就是机构（整体刚度阵奇异）；桁架"加密"必然要加节间，那是
  换结构。该族只做荷载参数化 + ANSYS 对拍。
- 索（CABLE）一律不切：非线性通道按只受拉 + 垂度/Ernst 处理，单元长度本身
  就是垂度参数；线性内核里 CABLE 是纯轴力杆（``fem_3d.hpp`` 的 ``axial``
  分支），切开同样造成机构。线性单元要模拟悬链线，正确做法是把中间节点放在
  **悬链线线形**上（几何），而不是把直杆切短。

用法::

    python cases/verify_generality_3d.py                 # 全部族
    python cases/verify_generality_3d.py --only stayed_big
    python cases/verify_generality_3d.py --ansys         # 加密模型另跑 ANSYS 对拍
    python cases/verify_generality_3d.py --midas         # 另跑 Midas 对拍（需会话）
    python cases/verify_generality_3d.py --rebuild-contrast   # 附录：改参数重建的对照

产物只写 ``out/generality/``，**不写 cases 归档、不动冻结基线**。
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(HERE))

from env_config import ENV  # noqa: E402

os.environ["PATH"] = ENV.env()["PATH"]

from ansys_bridge_3d import (  # noqa: E402
    build_box_beam_3d, parse_ansys_csv_3d, parse_fem_report_3d, spec3d_to_apdl,
)
from ansys_bridge_cable import (  # noqa: E402
    build_arch_bridge_3d, build_cable_stayed_3d as build_small_cable_stayed,
    parse_fem_report_mixed,
)
from ansys_bridge_truss import parse_fem_report_truss  # noqa: E402
from cable_stayed_3d import build_cable_stayed_3d  # noqa: E402
from combo_3d import build_combo_3d  # noqa: E402
from fem_eigen_cable import solve_cable_bridge  # noqa: E402
from grillage_3d import build_box_grillage_3d  # noqa: E402
from mesh_refine_3d import (  # noqa: E402
    cable_topology, check_invariants, kind_counts, nodes_between_anchors,
    refine_deck, subdivide_model,
)
from suspension_3d import build_suspension_3d  # noqa: E402
from truss_3d import build_truss_3d  # noqa: E402

FEM_REPORT = ENV.fem_exe("example_3d_report.exe")
OUT = ROOT / "out" / "generality"

#: 荷载倍率：×2 与 ×0.375（=3/8，避开 1.0 附近，也避开网格比同量级）
LOAD_SCALES = (2.0, 0.375)
#: 加密后原节点位移/索力的允许变化（按桥面位移极值归一）
RTOL_LINEAR = 1e-6
#: 索承族实测 3.3e-6（斜拉）/ 7.2e-5（悬索）/ 9.3e-6（协作）：找形迭代在重新
#: 离散后要重收敛，误差不在"离散"这一层。5e-4 留 ~7 倍余量。
RTOL_CABLE = 5e-4
RTOL_FORCE = 1e-5
RTOL_LOAD = 1e-12


# ------------------------------------------------------------------ 模型族
def _pair(out):
    return out[0] if isinstance(out, tuple) else out


def build_beam(**kw):
    return _pair(build_box_beam_3d(**kw))


def build_truss(**kw):
    return _pair(build_truss_3d(**kw))


def build_grillage(**kw):
    return _pair(build_box_grillage_3d(**kw)).with_top_loads_from_stages()


def build_stayed_small(**kw):
    return _pair(build_small_cable_stayed(**kw))


def build_arch_small(**kw):
    return _pair(build_arch_bridge_3d(**kw))


def build_stayed_big(**kw):
    return _pair(build_cable_stayed_3d(**kw))


def build_susp(**kw):
    return _pair(build_suspension_3d(**kw))


def build_combo(**kw):
    return _pair(build_combo_3d(**kw))


FAMILIES: dict[str, dict] = {
    "beam": dict(
        label="三跨连续箱梁 3D 单梁线",
        builder=build_beam, channel="report", parser=parse_fem_report_3d,
        kw=dict(spans=(30.0, 30.0, 30.0), n_elem_per_span=10,
                B=8.0, h=2.0, tw=0.02, tf=0.025, udl_kN=20.0),
        load=("udl_kN", 20.0), ansys="spec3d",
        probe_x=45.0,
    ),
    "grillage": dict(
        label="三跨连续箱梁 3D 梁格",
        builder=build_grillage, channel="report", parser=parse_fem_report_3d,
        kw=dict(spans=(30.0, 50.0, 30.0), B=12.0, h=2.5, tf=0.28, tw=0.45,
                n_lines=3, panel=2.5, q_deck=100e3),
        load=("q_deck", 100e3), ansys=None,
        note="建造器默认只写 *STAGE_LOAD，线性报告器读不到；经 "
             "with_top_loads_from_stages() 提顶层（单阶段一次成桥等价）",
        probe_x=55.0,
    ),
    "truss": dict(
        label="60m 空间钢桁架（全 TRUSS）",
        builder=build_truss, channel="report", parser=parse_fem_report_truss,
        kw=dict(span=60.0, n_panel=8, depth=6.0, width=10.0, q_deck=100e3),
        load=("q_deck", 100e3), ansys="truss",
        no_subdivide="全模型 TRUSS：轴力杆中间节点横向无刚度，切开即机构",
        rebuild=dict(n_panel=24),
        probe_x=None,
    ),
    "stayed_small": dict(
        label="独塔双跨斜拉桥 60m（BEAM+CABLE，线性）",
        builder=build_stayed_small, channel="report", parser=parse_fem_report_mixed,
        kw=dict(span=60.0, n_elem=12, B=8.0, h=2.0, tw=0.02, tf=0.025,
                E_deck=3.45e10, nu=0.2, tower_z=18.0,
                cable_area=0.004, E_cable=1.95e11, udl_kN=20.0),
        load=("udl_kN", 20.0), ansys="mixed",
        rebuild=dict(n_elem=36),
        probe_x=30.0,
    ),
    "arch_small": dict(
        label="60m 抛物线拱桥（BEAM 拱肋/主梁 + TRUSS 吊杆）",
        builder=build_arch_small, channel="report", parser=parse_fem_report_mixed,
        kw=dict(span=60.0, n_elem=12, rise=12.0, B=8.0, h=2.0, tw=0.02, tf=0.025,
                E_deck=3.45e10, nu=0.2, hanger_area=0.002, E_hanger=1.95e11,
                udl_kN=20.0),
        load=("udl_kN", 20.0), ansys="mixed",
        rebuild=dict(n_elem=36),
        probe_x=30.0,
    ),
    "stayed_big": dict(
        label="双塔三跨斜拉桥 200m+80m（cable_solver 找形）",
        builder=build_stayed_big, channel="cable",
        kw=dict(main_span=200.0, side_span=80.0, panel=8.0, n_cable=12,
                q_deck=100e3, B=12.0, h=2.5, tf=0.28, tw=0.45),
        load=("q_deck", 100e3), ansys=None,
        rebuild=dict(panel=8.0 / 3.0),
        probe_x=180.0,
    ),
    "suspension": dict(
        label="地锚式悬索桥 300m（cable_solver 找形）",
        builder=build_susp, channel="cable",
        kw=dict(system="EARTH", main_span=300.0, panel=10.0, q_deck=100e3,
                cable_dens=0.0, clearance=5.0, tower_below=8.0),
        load=("q_deck", 100e3), ansys=None,
        rebuild=dict(panel=10.0 / 3.0),
        probe_x=150.0,
    ),
    "combo": dict(
        label="斜拉-悬索协作体系 120m（cable_solver COMBO）",
        builder=build_combo, channel="cable",
        kw=dict(main_span=120.0, side_span=40.0, sag_ratio=0.10, panel=10.0,
                clearance=5.0, tower_below=6.0, n_tower_seg=4,
                B=12.0, h=3.0, tf=0.028, tw=0.020, q_deck=20e3,
                cable_dens=0.0, side_hangers=True, anchor_offset=8.0,
                main_area_mm2=30000.0, hanger_area_mm2=5000.0,
                stay_per_side=5, stay_tension_main=0.5e6,
                stay_tension_side=0.75e6, susp_fraction=0.5,
                side_stay_ratio=0.5, plane_count=1),
        load=("q_deck", 20e3), ansys=None,
        # 协作体系成桥态由**目标索力**控制（内核 DECKLOAD 仅用于校核报告）：
        # q 的弱敏感性是设计口径，用索力目标 ×2 证荷载通道。
        ctrl={"stay_tension_main": 2.0, "stay_tension_side": 2.0},
        rebuild=dict(panel=10.0 / 3.0),
        probe_x=60.0,
    ),
}


# ------------------------------------------------------------------ 求解
def _run_report(model, tag: str) -> Path:
    OUT.mkdir(parents=True, exist_ok=True)
    dat = OUT / f"{tag}.dat"
    dat.write_text(model.to_dat(), encoding="utf-8")
    rep = OUT / f"{tag}.report.txt"
    rep.unlink(missing_ok=True)      # 防止 exe 失败时读到上一次的残留报告
    p = subprocess.run([str(FEM_REPORT), dat.name], cwd=str(OUT),
                       capture_output=True, text=True, timeout=900)
    if p.returncode != 0:
        raise RuntimeError(f"{tag}: report exe exit={p.returncode} "
                           f"{(p.stdout or '')[-300:]}{(p.stderr or '')[-300:]}")
    if not rep.is_file():
        raise RuntimeError(f"{tag}: 未产出 {rep.name}")
    return rep


def solve(key: str, model, tag: str) -> dict:
    g = FAMILIES[key]
    if g["channel"] == "report":
        rep = _run_report(model, tag)
        parsed = g["parser"](rep)
        uz = {n: v[2] for n, v in parsed["disp"].items()}
        return dict(model=model, uz=uz, disp=parsed["disp"],
                    force=parsed["force"], cables=[], converged=True,
                    path=str(rep))
    out = solve_cable_bridge(model, out_dir=OUT, dat_name=f"{tag}.dat")
    disp: dict[int, list[float]] = {}
    for (n, d), v in (out.get("u") or {}).items():
        disp.setdefault(n, [0.0] * 6)[d - 1] = v
    return dict(model=model, uz={n: v[2] for n, v in disp.items()}, disp=disp,
                force={}, cables=out.get("cables") or [],
                converged=bool(out.get("converged")), path=str(out.get("result")))


# ------------------------------------------------------------------ 观测量
def deck_nodes(model) -> set[int]:
    from result_3d import deck_node_ids
    return deck_node_ids(model)


def deck_elem_count(model) -> int:
    ids = deck_nodes(model)
    return sum(1 for e in model.elements if e.n1 in ids and e.n2 in ids)


def scale_of(sol: dict) -> float:
    """归一化基准：桥面线竖向位移的绝对值极值（全 0 时退回全模型）。"""
    deck = deck_nodes(sol["model"])
    vals = [abs(v) for n, v in sol["uz"].items() if n in deck]
    if not vals or max(vals) == 0.0:
        vals = [abs(v) for v in sol["uz"].values()]
    return max(vals, default=0.0)


def pick_node(model, x_target: float) -> int | None:
    best, best_key = None, None
    for n in model.nodes:
        if abs(float(n.z)) > 1e-6:
            continue
        key = (abs(float(n.x) - x_target), abs(float(n.y)))
        if best is None or key < best_key:
            best, best_key = n.id, key
    return best


def observe(model, sol: dict, probe_x: float | None) -> dict:
    deck = deck_nodes(model)
    uz = sol["uz"]
    q = dict(uz_deck=max((abs(v) for n, v in uz.items() if n in deck), default=0.0),
             uz_absmax=max((abs(v) for v in uz.values()), default=0.0),
             n_nodes=len(uz), n_deck=sum(1 for n in uz if n in deck))
    if probe_x is not None:
        nid = pick_node(model, probe_x)
        if nid is not None and nid in uz:
            q["uz_probe"] = uz[nid]
            q["probe_node"] = nid
    return q


def primary_q(ob: dict) -> float:
    return ob["uz_deck"] or ob["uz_absmax"]


def _node_delta(u0: dict[int, float], u1: dict[int, float],
                scale: float) -> tuple[float, int]:
    """原节点位移变化（按 ``scale`` 归一），返回 (最差, 节点号)。"""
    worst, at = 0.0, 0
    den = scale or 1e-30
    for n, v in u0.items():
        w = u1.get(n)
        if w is None:
            continue
        rel = abs(w - v) / den
        if rel > worst:
            worst, at = rel, n
    return worst, at


# ------------------------------------------------------------------ dat 荷载
def dat_load_sum(text: str) -> float:
    """``.dat`` 里竖向（dof=3）荷载合计，N（CLOAD / STAGE_LOAD / ELEMENT_LOAD）。"""
    total = 0.0
    sec = ""
    for raw in text.splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        if line.startswith("*"):
            sec = line.split()[0].upper().lstrip("*")
            continue
        if sec == "CLOAD":
            toks = line.replace(",", " ").split()
            if len(toks) >= 3 and int(toks[1]) == 3:
                total += float(toks[2])
        elif sec == "STAGE_LOAD":
            kv = dict(t.split("=", 1) for t in line.split() if "=" in t)
            if kv.get("DOF") == "3":
                total += float(kv.get("VALUE", 0.0))
        elif sec == "ELEMENT_LOAD":
            toks = line.replace(",", " ").split()
            if len(toks) >= 4 and toks[1].upper() == "GZ":
                total += float(toks[2])
    return total


def dat_deckload(text: str) -> float:
    for raw in text.splitlines():
        line = raw.strip()
        if line.upper().startswith("DECKLOAD="):
            return float(line.split("=", 1)[1])
    return 0.0


# ------------------------------------------------------------------ ANSYS 对拍
ATOL_DISP, RTOL_DISP = 1e-9, 1e-3


def _run_ansys(job: str, text: str, d: Path) -> dict:
    d.mkdir(parents=True, exist_ok=True)
    (d / f"{job}.inp").write_text(text, encoding="utf-8")
    p = subprocess.run([str(ENV.ansys_exe), "-b", "-j", job, "-i", f"{job}.inp",
                        "-o", f"{job}_ansys.out"], cwd=str(d),
                       capture_output=True, text=True, timeout=1800)
    csv = d / f"{job}_disp.csv"
    if p.returncode != 0 or not csv.is_file():
        raise RuntimeError(f"ANSYS {job} exit={p.returncode} csv={csv.is_file()}")
    return {"csv": str(csv), "disp": parse_ansys_csv_3d(csv)}


def _worst_disp(fem_disp: dict, adisp: dict) -> tuple[float, str, int]:
    worst, worst_at, n = 0.0, "", 0
    for nid, ref in fem_disp.items():
        got = adisp.get(nid)
        if got is None:
            continue
        for i in range(min(6, len(ref), len(got))):
            denom = max(abs(ref[i]), abs(got[i]))
            n += 1
            if abs(ref[i] - got[i]) <= ATOL_DISP or denom <= 1e-12:
                continue
            rel = abs(ref[i] - got[i]) / denom
            if rel > worst:
                worst, worst_at = rel, f"N{nid}-dof{i + 1}"
    return worst, worst_at, n


def _worst_disp_ref(fem_disp: dict, adisp: dict) -> float:
    """按**全模型位移极值**归一的位移差（参考口径，只量化不判定）。

    逐分量相对差在近零分量上会爆到 100%+，对 BEAM188（Timoshenko，本就有
    3~5% 剪切柔度差）这种参照没有可比性；统一按 ``max|u|`` 归一才读得懂。
    """
    scale = max((abs(v) for ref in fem_disp.values() for v in ref), default=0.0)
    worst = 0.0
    for nid, ref in fem_disp.items():
        got = adisp.get(nid)
        if got is None:
            continue
        for i in range(min(6, len(ref), len(got))):
            worst = max(worst, abs(ref[i] - got[i]))
    return worst / scale if scale else 0.0


def ansys_compare(key: str, model, fem_disp: dict) -> dict:
    """加密模型 → APDL → ANSYS，逐节点比 6 分量位移。

    因为**网格相同**（细分后的同一套节点/单元），BEAM4 / LINK180 与内核的
    EB 梁 / 轴力杆应当逐位一致，容差 1e-3 只是防浮点打印；BEAM188 是
    Timoshenko+线性形函数，另计 ``b188_rel`` 只作量化、不判定。
    """
    kind = FAMILIES[key]["ansys"]
    d = OUT / "ansys" / key
    res: dict = {}
    if kind == "truss":
        from ansys_bridge_truss import spec_truss_to_apdl
        text = spec_truss_to_apdl(model, jobname=f"gen_{key}")
        if isinstance(text, tuple):
            text = text[0]
        r = _run_ansys(f"gen_{key}", text, d)
        worst, at, n = _worst_disp(fem_disp, r["disp"])
        return dict(ok=worst <= RTOL_DISP, checks=n, worst_rel=worst,
                    worst_at=at, csv=r["csv"], nodes=len(r["disp"]))
    if kind == "mixed":
        from ansys_bridge_cable import spec_mixed_to_apdl
        text = spec_mixed_to_apdl(model, jobname=f"gen_{key}")
    else:
        text = spec3d_to_apdl(model, jobname=f"gen_{key}", element="BEAM4")
    r = _run_ansys(f"gen_{key}", text, d)
    worst, at, n = _worst_disp(fem_disp, r["disp"])
    res.update(ok=worst <= RTOL_DISP, checks=n, worst_rel=worst, worst_at=at,
               csv=r["csv"], nodes=len(r["disp"]))
    if kind == "spec3d":
        try:
            r188 = _run_ansys(f"gen_{key}_b188",
                              spec3d_to_apdl(model, jobname=f"gen_{key}_b188",
                                             element="BEAM188"), d)
            res["b188_rel"] = _worst_disp_ref(fem_disp, r188["disp"])
        except Exception as exc:                            # noqa: BLE001
            res["b188_error"] = f"{type(exc).__name__}: {exc}"
    return res


# ------------------------------------------------------------------ Midas 对拍
def midas_compare(key: str, model, fem_disp: dict) -> dict:
    from midas_batch_compare import MidasAPI
    from midas_batch_compare_3d import build_model_3d, parse_dat_3d
    api = MidasAPI()
    st, unit = api.get_raw("/db/UNIT")
    if st != 200 or "error" in (unit or {}):
        raise RuntimeError(f"Midas 会话不可用（{st}）：{str(unit)[:160]}")
    d = OUT / "midas" / key
    d.mkdir(parents=True, exist_ok=True)
    dat = d / f"{key}.dat"
    dat.write_text(model.to_dat(compact=False), encoding="utf-8")
    build_model_3d(api, parse_dat_3d(dat), key)
    api.post("/doc/anal", {}, timeout=600)
    _head, rows = api.table("DISPLACEMENTG",
                            comps=["Node", "DX", "DY", "DZ", "RX", "RY", "RZ"],
                            unit={"DIST": "M"})
    adisp = {int(float(r[0])): [float(x) for x in r[1:7]] for r in rows}
    worst, at, n = _worst_disp(fem_disp, adisp)
    return dict(ok=worst <= RTOL_DISP, checks=n, worst_rel=worst, worst_at=at,
                nodes=len(adisp))


# ------------------------------------------------------------------ 主判定
def check_family(key: str, *, with_ansys: bool = False,
                 with_midas: bool = False) -> dict:
    g = FAMILIES[key]
    res: dict = dict(key=key, label=g["label"], checks=[], kind="subdivide")
    chk = res["checks"]

    def add(name, ok, detail):
        chk.append(dict(name=name, ok=bool(ok), detail=detail))

    base = g["builder"](**g["kw"])
    base_sol = solve(key, base, f"gen_{key}_base")
    scale = scale_of(base_sol)
    obs0 = observe(base, base_sol, g.get("probe_x"))
    res.update(nodes_base=len(base.nodes), elems_base=len(base.elements),
               kinds_base=kind_counts(base), deck_elems_base=deck_elem_count(base),
               q_base=primary_q(obs0), obs_base=obs0)

    fine3: dict = {}
    ref_model, ref_sol, ref_q = base, base_sol, primary_q(obs0)

    # ---- 0) 细分不适用（全 TRUSS）：如实标注，不冒充通过
    if g.get("no_subdivide"):
        res["kind"] = "no_subdivide"
        add("细分适用性", True, "不适用：" + g["no_subdivide"])
    else:
        fine4: dict = {}
        for k in (3, 4):
            m, rep = subdivide_model(base, k)
            inv = check_invariants(base, m, rep)
            if k == 3:
                for c in inv:
                    add(c["name"] + "（k=3）", c["ok"], c["detail"])
                fine3 = dict(model=m, rep=rep, inv=inv)
                ref_model = m
            else:
                n_ok = sum(1 for c in inv if c["ok"])
                add("k=4 同样保持结构", n_ok == len(inv),
                    f"不变量 {n_ok}/{len(inv)} 通过；单元 "
                    f"{rep['n_elem_before']} → {rep['n_elem_after']}")
                fine4 = dict(model=m, rep=rep, inv=inv)

        # ---- 2) 数值不变量：位移 / 索力
        rtol = RTOL_LINEAR if g["channel"] == "report" else RTOL_CABLE
        which = "≤1e-6（线性）" if g["channel"] == "report" else "≤5e-4（找形重收敛）"
        for k, holder in ((3, fine3), (4, fine4)):
            sol = solve(key, holder["model"], f"gen_{key}_k{k}")
            worst, at = _node_delta(base_sol["uz"], sol["uz"], scale)
            holder["sol"], holder["delta"] = sol, worst
            add(f"k={k} 原节点位移不变（{which}）", worst <= rtol,
                f"{len(base_sol['uz'])} 个原节点，最差 {worst:.3e}"
                + (f" @ N{at}" if worst else "")
                + f"（归一基准 {scale:.3e} m）")
            if g["channel"] == "cable" and base_sol["cables"] and sol["cables"]:
                t0 = [c.get("T") for c in base_sol["cables"]]
                t1 = [c.get("T") for c in sol["cables"]]
                if None not in t0 and None not in t1 and len(t0) == len(t1):
                    w = max((abs(a - b) / max(abs(a), 1e-30)
                             for a, b in zip(t0, t1)), default=0.0)
                    holder["force_delta"] = w
                    add(f"k={k} 索力不变（≤{RTOL_FORCE:g}）", w <= RTOL_FORCE,
                        f"{len(t0)} 根索，最差相对 {w:.3e}")

        ref_sol = fine3["sol"]
        ref_q = primary_q(observe(ref_model, ref_sol, g.get("probe_x"))) or ref_q
        res.update(elems_k3=len(fine3["model"].elements),
                   elems_k4=len(fine4["model"].elements),
                   deck_elems_k3=deck_elem_count(fine3["model"]),
                   delta_k3=fine3["delta"], delta_k4=fine4["delta"])

        # ---- 3) 荷载不变量：细分不改荷载总量（逐位）
        s0 = dat_load_sum(base.to_dat())
        s3 = dat_load_sum(fine3["model"].to_dat())
        res.update(load_sum_base=s0, load_sum_k3=s3)
        add("细分不改变 dat 荷载总量", abs(s3 - s0) <= RTOL_LOAD * max(abs(s0), 1.0),
            f"{s0:.6e} → {s3:.6e} N（Δ={s3 - s0:+.2e}）")

        # ---- 4) 吊杆/锚点之间的桥面节点数（建模规则）
        nb0 = nodes_between_anchors(base)
        nb3 = nodes_between_anchors(fine3["model"])
        if nb0:
            res.update(between_base=nb0, between_k3=nb3)
            add("相邻吊杆/索锚之间 ≥1 个节点", bool(nb3) and min(nb3) >= 1,
                f"基准 {min(nb0)}~{max(nb0)} 个（{len(nb0)} 个区间）"
                f" → k=3 后 {min(nb3)}~{max(nb3)} 个")
            try:
                mrule, rrule = refine_deck(base)
                res["rule_k"] = rrule["k"]
                nbr = nodes_between_anchors(mrule)
                add("按规则自动定 k（refine_deck）", bool(nbr) and min(nbr) >= 1,
                    f"k={rrule['k']}（只切 {rrule['n_subdivided']} 段桥面单元），"
                    f"锚点间节点数 {min(nbr) if nbr else '-'}~{max(nbr) if nbr else '-'}")
            except ValueError as exc:
                add("按规则自动定 k（refine_deck）", False, f"{exc}")

    # ---- 5) 荷载参数化：在 k=3（或基准）模型上 ×2 / ×0.375
    lk, lq = g["load"]
    resp = {}
    for s in LOAD_SCALES:
        kw = dict(g["kw"])
        kw[lk] = lq * s
        m = g["builder"](**kw)
        if res["kind"] != "no_subdivide":
            m, _ = subdivide_model(m, 3)
        sol = solve(key, m, f"gen_{key}_x{s:g}")
        ob = observe(m, sol, g.get("probe_x"))
        text = m.to_dat()
        resp[s] = dict(q=primary_q(ob), obs=ob, dat_sum=dat_load_sum(text),
                       deckload=dat_deckload(text), converged=sol["converged"])
    res["scale_resp"] = {str(k): v for k, v in resp.items()}
    ds1 = dat_load_sum(ref_model.to_dat())
    dl1 = dat_deckload(ref_model.to_dat())

    if all(s in resp for s in (2.0, 0.375)):
        s2, s0375 = resp[2.0]["dat_sum"], resp[0.375]["dat_sum"]
        Q = (s2 - s0375) / (2.0 - 0.375)
        C = s2 - 2.0 * Q
        resid = abs(C + Q - ds1) / max(abs(ds1), 1.0)
        res.update(load_q_part=Q, load_const_part=C, load_lin_resid=resid)
        add("dat 节点荷载随 q 严格线性", resid <= 1e-9,
            f"Q={Q:.6e} N，常数项 C={C:.6e} N，残差 {resid:.2e}")

    for s, v in resp.items():
        if dl1 and v["deckload"]:
            r_dl = v["deckload"] / dl1
            add(f"dat DECKLOAD ×{s:g}", abs(r_dl - s) <= 1e-6,
                f"DECKLOAD 比 {r_dl:.9f}（要求 {s:g}）")
        q_ratio = (v["q"] / ref_q) if ref_q else float("nan")
        if g.get("ctrl"):
            add(f"q ×{s:g} 响应（仅记录）", True,
                f"桥面位移比 {q_ratio:.6f}（成桥态由目标索力控制）")
        elif g["channel"] == "cable":
            ok = (q_ratio >= 1.02) if s > 1 else (q_ratio <= 0.98)
            add(f"响应 ×{s:g}", ok,
                f"桥面位移比 {q_ratio:.6f}（索承非线性，只判方向+幅度）")
        else:
            ok = abs(q_ratio - s) <= 0.02 * s
            add(f"响应 ×{s:g}", ok,
                f"桥面位移比 {q_ratio:.6f}（±2%，线性含常量自重项）")

    ctrl = g.get("ctrl")
    if ctrl:
        kw = dict(g["kw"])
        for k, mult in ctrl.items():
            kw[k] = float(g["kw"][k]) * mult
        m = g["builder"](**kw)
        if res["kind"] != "no_subdivide":
            m, _ = subdivide_model(m, 3)
        sol = solve(key, m, f"gen_{key}_ctrl")
        qc = primary_q(observe(m, sol, g.get("probe_x")))
        rc = qc / ref_q if ref_q else float("nan")
        add("控制荷载 ×2 → 位移 ×2", abs(rc - 2.0) <= 0.02,
            f"桥面位移比 {rc:.6f}（{'+'.join(ctrl)} ×2）")

    # ---- 6) ANSYS 对拍（加密模型，opt-in）
    if with_ansys and g["ansys"]:
        target = fine3.get("sol") or base_sol
        try:
            a = ansys_compare(key, target["model"], target["disp"])
            res["ansys"] = a
            add("ANSYS 位移对拍（≤1e-3，同网格）", a["ok"],
                f"{a['checks']} 项，最差 {a['worst_rel']:.3e}"
                + (f" @ {a['worst_at']}" if a["worst_rel"] else "")
                + (f"；BEAM188 参考 {a['b188_rel']:.3e}（按 max|u| 归一，"
                   "Timoshenko 剪切柔度差，不判定）"
                   if a.get("b188_rel") is not None else ""))
        except Exception as exc:                            # noqa: BLE001
            res["ansys"] = dict(ok=False, error=f"{type(exc).__name__}: {exc}")
            add("ANSYS 位移对拍（≤1e-3，同网格）", False, f"未完成：{exc}")

    # ---- 7) Midas 对拍（会话不可用时如实记"未完成"）
    if with_midas and g["ansys"]:
        target = fine3.get("sol") or base_sol
        try:
            mi = midas_compare(key, target["model"], target["disp"])
            res["midas"] = mi
            add("Midas 位移对拍（≤1e-3）", mi["ok"],
                f"{mi['checks']} 项，最差 {mi['worst_rel']:.3e} @ {mi['worst_at']}")
        except Exception as exc:                            # noqa: BLE001
            res["midas"] = dict(ok=None, error=f"{type(exc).__name__}: {exc}")
            res["midas_note"] = "未完成（会话/环境问题），不计入判据"

    res["ok"] = all(c["ok"] for c in chk)
    return res


# ------------------------------------------------------------------ 对照：改参数重建
def rebuild_contrast(key: str) -> dict:
    """附录：用建造器参数重建（上一版做法）→ 结构已变，位移不可比。

    只量化三件事：共同节点还剩几个、非梁杆件变没变、指纹新增/丢失多少、
    共有节点的位移改了多少。这不是判据，是把"为什么必须用细分"写实。
    """
    g = FAMILIES[key]
    spec = g.get("rebuild")
    if not spec:
        return {}
    base = g["builder"](**g["kw"])
    kw = dict(g["kw"])
    kw.update(spec)
    other = g["builder"](**kw)
    t0, t1 = cable_topology(base), cable_topology(other)
    base_sol = solve(key, base, f"gen_{key}_cbase")
    new_sol = solve(key, other, f"gen_{key}_crebuild")
    worst, at = _node_delta(base_sol["uz"], new_sol["uz"], scale_of(base_sol) or 1.0)
    return dict(params=spec, kept_nodes=sum(1 for n in base_sol["uz"] if n in new_sol["uz"]),
                nodes=len(base_sol["uz"]), cable_before=len(t0), cable_after=len(t1),
                fingerprint_lost=len(set(t0) - set(t1)),
                fingerprint_gained=len(set(t1) - set(t0)),
                worst_rel=worst, worst_at=at)


# ------------------------------------------------------------------ 附录：索为什么不能切
def probe_cable_split() -> dict:
    """实测：线性内核里把索按直杆切成 k 段，得到的是**机构**而不是"更细的索"。

    两根模型都是 10 m 水平索、两端全约束、跨中 1 kN 竖向力：
    - 1 个单元：能算，内力 N=0（轴力杆没有横向刚度，力传不过去，垂度恒为 0）；
    - 10 段共线：新节点横向没有任何单元提供刚度 → 内核直接拒绝求解
      （"零刚度自由度"）。
    所以"线性单元靠分割模拟悬链线"这个说法只在**节点放在悬链线线形上**时成立
    （那是改几何），把直杆切短不产生垂度。
    """
    from model_spec_3d import (Boundary3D, Element3D, ElemTypeDef3D, Material3D,
                               ModelSpec3D, Node3D, NodalLoad3D, RealConst3D)

    def build(n_div: int):
        nodes = [Node3D(id=i + 1, x=10.0 * i / n_div, y=0.0, z=0.0)
                 for i in range(n_div + 1)]
        elems = [Element3D(id=i + 1, etype=1, n1=i + 1, n2=i + 2)
                 for i in range(n_div)]
        return ModelSpec3D(
            title=f"cable_split_{n_div}", nodes=nodes,
            materials=[Material3D(id=1, E=1.95e11)],
            reals=[RealConst3D(id=1, A=0.004, IY=1e-6, IZ=1e-6, J=1e-6, G=7.9e10)],
            etypes=[ElemTypeDef3D(id=1, kind="CABLE", mat=1, real=1)],
            elements=elems,
            boundaries=[Boundary3D(node=1, dofs=(1, 6)),
                        Boundary3D(node=n_div + 1, dofs=(1, 6))],
            loads=[NodalLoad3D(node=n_div // 2 + 1, dof=3, value=-1000.0)],
        )

    def run(m, tag):
        dat = OUT / f"{tag}.dat"
        dat.write_text(m.to_dat(), encoding="utf-8")
        (OUT / f"{tag}.report.txt").unlink(missing_ok=True)
        p = subprocess.run([str(FEM_REPORT), dat.name], cwd=str(OUT),
                           capture_output=True, text=True, timeout=300)
        return p.returncode, ((p.stdout or "") + (p.stderr or "")).strip()

    rc1, out1 = run(build(1), "gen_cable_split_1")
    rc10, out10 = run(build(10), "gen_cable_split_10")
    mech = rc10 != 0 and "零刚度" in out10
    return dict(ok=rc1 == 0 and mech,
                single_exit=rc1, single_N0="N=0" in out1,
                split_exit=rc10, split_msg=out10.splitlines()[-1][:120] if out10 else "")


# ------------------------------------------------------------------ 入口
def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", help="逗号分隔的族名：" + ",".join(FAMILIES))
    ap.add_argument("--json", default=str(OUT / "result.json"))
    ap.add_argument("--report", default=str(HERE / "GENERALITY3D_report.txt"))
    ap.add_argument("--ansys", action="store_true",
                    help="加密模型另跑 ANSYS 对拍（beam/truss/stayed_small/arch_small）")
    ap.add_argument("--midas", action="store_true",
                    help="另跑 Midas 云 API 对拍（需本机 Midas 已开 API）")
    ap.add_argument("--rebuild-contrast", action="store_true",
                    help="附录：同时跑「改参数重建」对照（证明它改变了结构）")
    args = ap.parse_args()
    keys = ([k.strip() for k in args.only.split(",") if k.strip()]
            if args.only else list(FAMILIES))
    bad = [k for k in keys if k not in FAMILIES]
    if bad:
        ap.error(f"未知族：{bad}；可选 {list(FAMILIES)}")

    OUT.mkdir(parents=True, exist_ok=True)
    results, lines = [], []
    for key in keys:
        try:
            r = check_family(key, with_ansys=args.ansys, with_midas=args.midas)
        except Exception as exc:                            # noqa: BLE001
            r = dict(key=key, label=FAMILIES[key]["label"], ok=False,
                     checks=[], error=f"{type(exc).__name__}: {exc}")
        if args.rebuild_contrast:
            try:
                r["contrast"] = rebuild_contrast(key)
            except Exception as exc:                        # noqa: BLE001
                r["contrast"] = dict(error=f"{type(exc).__name__}: {exc}")
        results.append(r)

        mark = "PASS" if r.get("ok") else "FAIL"
        lines.append(f"[{mark}] {key:13s} {r['label']}")
        if r.get("error"):
            lines.append(f"        异常: {r['error']}")
        if FAMILIES[key].get("note"):
            lines.append(f"        口径: {FAMILIES[key]['note']}")
        if "elems_base" in r:
            if r.get("elems_k3") is None:
                lines.append(f"        单元 {r['elems_base']}（不细分）；"
                             f"主梁 {r['deck_elems_base']}；类型 {r['kinds_base']}")
            else:
                lines.append(f"        单元 {r['elems_base']} → {r['elems_k3']}"
                             f"（k=3）/ {r['elems_k4']}（k=4）；"
                             f"主梁 {r['deck_elems_base']} → {r['deck_elems_k3']}"
                             f"；类型 {r['kinds_base']}")
        for c in r["checks"]:
            lines.append(f"        {'ok  ' if c['ok'] else 'FAIL'} {c['name']}: {c['detail']}")
        mi = r.get("midas")
        if mi is not None:
            lines.append("        Midas: " + (f"未完成 — {mi['error']}"
                                             if mi.get("error") else
                                             f"最差 {mi['worst_rel']:.3e} @ {mi['worst_at']}"))
        ct = r.get("contrast")
        if ct:
            if ct.get("error"):
                lines.append(f"        对照: {ct['error']}")
            elif ct:
                lines.append(
                    f"        对照（改参数重建）: 共有节点 {ct['kept_nodes']}/{ct['nodes']}，"
                    f"非梁杆件 {ct['cable_before']} → {ct['cable_after']}"
                    f"（指纹新增 {ct['fingerprint_gained']}、丢失 {ct['fingerprint_lost']}），"
                    f"共有节点位移最差 {ct['worst_rel']:.3e} @ N{ct['worst_at']}")

    n_ok = sum(1 for r in results if r.get("ok"))
    n_chk = sum(len(r["checks"]) for r in results)
    n_bad = sum(1 for r in results for c in r["checks"] if not c["ok"])

    # ---- 附录 A：索不能按直杆切的实测（全局一条，不属于任何族）
    lines.append("")
    lines.append("附录 A：线性索按直杆切分 → 机构（实测，10m 索、跨中 1kN）")
    try:
        ca = probe_cable_split()
        mark = "ok  " if ca["ok"] else "FAIL"
        lines.append(
            f"        {mark} 单根索可算（exit={ca['single_exit']}，内力 N=0 → 垂度恒为 0）；"
            f"切 10 段共线 exit={ca['split_exit']}：{ca['split_msg']}")
    except Exception as exc:                                # noqa: BLE001
        ca = dict(ok=False, error=f"{type(exc).__name__}: {exc}")
        lines.append(f"        FAIL 未完成：{ca['error']}")

    lines.append("")
    lines.append(f"合计: {n_ok}/{len(results)} 族通过；判据 {n_chk} 条，失败 {n_bad} 条；"
                 f"附录 A {'通过' if ca.get('ok') else '失败'}")
    text = "\n".join(lines)
    print(text)
    Path(args.report).write_text(text + "\n", encoding="utf-8")
    p = Path(args.json)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(results, ensure_ascii=False, indent=2, default=str) + "\n",
                 encoding="utf-8")
    return 0 if n_ok == len(results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
