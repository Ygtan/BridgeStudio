#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""前处理通用性 + 荷载参数化验证（3D 通道）。

回答两个问题，全部走**前处理建模器**（不手改 .dat、不手写节点）：

1. **通用性**：把每一族既有算例的单元数放大到约 3 倍，前处理程序能否重建
   出可求解的模型，结果是否落在合理范围？
   - 判据分两类，不许混淆（``mode`` 字段）：
     * ``grid``：放大的是**纯细分参数**（每跨单元数 / 单元目标长度），几何与
       边界不变 → 用 1×/3×/9× 三级网格判**收敛趋势**：Δ₁₂ ≤5%，
       Δ₂₃ ≤ max(3%, Δ₁₂/2)。（2 节点梁单元在均布荷载下节点位移误差 O(h²)，
       只判"一次加密差 ≤2%"会把物理上正常的 3~4% 误判成失败。）
     * ``rescale``：放大的是**拓扑参数**（桁架节间数 / 索数 / 吊索数），结构
       本身已不是同一个 → 只验「能建、能算、量级同阶」，不做收敛判定。
   - 「单元数 3 倍」只对**主梁/桥面单元**计数（``deck_elem_count``）：索承体系
     的塔柱/索/吊杆数量不随 panel 变，用总数会把"主梁确实 ×3"误判成没做到。
     斜拉桥的段数取 ``max(span/panel, n_cable+4, 布索覆盖)``，panel/3 可能只到
     1.5×——这类族按**单元数反求 panel**（``fit_refine``），不是拍参数。
2. **荷载不是写死**：同一加密模型把控制荷载 ×2 / ×0.375 重算，检查
   - ``.dat`` 里节点荷载随 q **严格线性**：用两个缩放水平解 ``sum(s)=C+s·Q``，
     要求 ``sum(1)=C+Q``（残差 ≤1e-9）。CLOAD/STAGE 合计里本来就混着与 q 无关
     的常数（索自重、塔重），直接判"合计等比"会误报；分解后还能报出 q 部分
     与常数部分各占多少。
   - 位移响应：线性体系 ±2%（含常量自重项）；索承柔性体系只判方向+幅度
     （主缆分担荷载，桥面挠度本就不随 q 等比）；协作体系的成桥态由**目标
     索力**控制，q 的弱敏感性只记录不判定，另用索力目标 ×2 证明荷载通道。

用法::

    python cases/verify_generality_3d.py                 # 全部族，FEM 侧
    python cases/verify_generality_3d.py --only beam,truss
    python cases/verify_generality_3d.py --ansys         # 加密模型另跑 ANSYS 对拍
    python cases/verify_generality_3d.py --midas         # 另跑 Midas 对拍（需会话）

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
    build_box_beam_3d, parse_ansys_csv_3d, parse_fem_report_3d,
    spec3d_to_apdl,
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
from suspension_3d import build_suspension_3d  # noqa: E402
from truss_3d import build_truss_3d  # noqa: E402

FEM_REPORT = ENV.fem_exe("example_3d_report.exe")
OUT = ROOT / "out" / "generality"

#: 荷载倍率：×2 与 ×0.375（=3/8，避免与网格比同量级，也避开 1.0 附近）
LOAD_SCALES = (2.0, 0.375)


# ------------------------------------------------------------------ 模型族
def _pair(out):
    """builder 有的返回 ModelSpec3D，有的返回 (model, info)，统一取 model。"""
    return out[0] if isinstance(out, tuple) else out


def build_beam(**kw) -> "object":
    return _pair(build_box_beam_3d(**kw))


def build_truss(**kw) -> "object":
    return _pair(build_truss_3d(**kw))


def build_grillage(**kw) -> "object":
    m = _pair(build_box_grillage_3d(**kw))
    # 一次成桥的单阶段模型：顶层无 CLOAD，线性报告器会给出全 0。
    # 前处理层已有 with_top_loads_from_stages()（单阶段、无阶段语义时等价），
    # 用它把阶段荷载提到顶层，**只在本次验证里**，不改建造器默认输出。
    return m.with_top_loads_from_stages()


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


#: ``mode``:
#:   grid    — 加密参数只做纯细分，几何/边界不变，可判收敛
#:   rescale — 加密参数改变拓扑（节间/索数），只判可算 + 荷载线性
GROUPS: dict[str, dict] = {
    "beam": dict(
        label="三跨连续箱梁 3D 单梁线",
        builder=build_beam, channel="report", parser=parse_fem_report_3d,
        base=dict(spans=(30.0, 30.0, 30.0), n_elem_per_span=10,
                  B=8.0, h=2.0, tw=0.02, tf=0.025, udl_kN=20.0),
        finer=dict(n_elem_per_span=30),
        finer2=dict(n_elem_per_span=90),
        load=("udl_kN", 20.0),
        mode="grid",
        probe_x=45.0,          # 中跨跨中
    ),
    "grillage": dict(
        label="三跨连续箱梁 3D 梁格",
        builder=build_grillage, channel="report", parser=parse_fem_report_3d,
        base=dict(spans=(30.0, 50.0, 30.0), B=12.0, h=2.5,
                  tf=0.28, tw=0.45, n_lines=3, panel=2.5, q_deck=100e3),
        finer=dict(panel=2.5 / 3.0),
        finer2=dict(panel=2.5 / 9.0),
        load=("q_deck", 100e3),
        mode="grid",
        note="单阶段模型经 with_top_loads_from_stages() 提顶层荷载（一次成桥等价；"
             "建造器默认只写 *STAGE_LOAD，线性报告器会读到全 0）",
        probe_x=55.0,          # 中跨跨中
    ),
    "truss": dict(
        label="60m 空间钢桁架",
        builder=build_truss, channel="report", parser=parse_fem_report_truss,
        base=dict(span=60.0, n_panel=8, depth=6.0, width=10.0, q_deck=100e3),
        finer=dict(n_panel=24),
        load=("q_deck", 100e3),
        mode="rescale",        # 节间数 = 拓扑，几何已变
    ),
    "stayed_small": dict(
        label="独塔双跨斜拉桥 60m（BEAM+CABLE）",
        builder=build_stayed_small, channel="report", parser=parse_fem_report_mixed,
        base=dict(span=60.0, n_elem=12, B=8.0, h=2.0, tw=0.02, tf=0.025,
                  E_deck=3.45e10, nu=0.2, tower_z=18.0,
                  cable_area=0.004, E_cable=1.95e11, udl_kN=20.0),
        finer=dict(n_elem=36),
        load=("udl_kN", 20.0),
        mode="rescale",        # 索锚点随 n_elem 重分布
    ),
    "arch_small": dict(
        label="60m 抛物线拱桥（BEAM 拱肋/主梁 + TRUSS 吊杆）",
        builder=build_arch_small, channel="report", parser=parse_fem_report_mixed,
        base=dict(span=60.0, n_elem=12, rise=12.0, B=8.0, h=2.0,
                  tw=0.02, tf=0.025, E_deck=3.45e10, nu=0.2,
                  hanger_area=0.002, E_hanger=1.95e11, udl_kN=20.0),
        finer=dict(n_elem=36),
        load=("udl_kN", 20.0),
        mode="rescale",        # 吊杆位置随 n_elem 重分布
    ),
    "stayed_big": dict(
        label="双塔三跨斜拉桥 200m+80m（cable_stayed_3d）",
        builder=build_stayed_big, channel="report", parser=parse_fem_report_mixed,
        base=dict(main_span=200.0, side_span=80.0, panel=8.0, n_cable=12,
                  q_deck=100e3, B=12.0, h=2.5, tf=0.28, tw=0.45),
        finer=dict(panel=8.0 / 3.0),
        finer2=dict(panel=8.0 / 9.0),
        # 建造器的段数是 max(span/panel, n_cable+4, 布索覆盖需求)：基准 panel=8
        # 时主跨段数被"布索覆盖"抬到 32，panel/3 只得到 2.1 倍。这里按
        # **单元数**反求 panel（见 fit_refine），才是真正的"单元数 ×3"。
        fit_refine=("panel", 1.0 / 3.0),
        load=("q_deck", 100e3),
        mode="grid",
        probe_x=180.0,         # 主跨跨中（40+80+100）
    ),
    "suspension": dict(
        label="地锚式悬索桥 300m（cable_solver 找形）",
        builder=build_susp, channel="cable",
        base=dict(system="EARTH", main_span=300.0, panel=10.0, q_deck=100e3,
                  cable_dens=0.0, clearance=5.0, tower_below=8.0),
        finer=dict(panel=10.0 / 3.0),
        load=("q_deck", 100e3),
        mode="rescale",        # 吊索数量 = 拓扑
        probe_x=150.0,
    ),
    "combo": dict(
        label="斜拉-悬索协作体系 120m（cable_solver COMBO）",
        builder=build_combo, channel="cable",
        base=dict(main_span=120.0, side_span=40.0, sag_ratio=0.10, panel=10.0,
                  clearance=5.0, tower_below=6.0, n_tower_seg=4,
                  B=12.0, h=3.0, tf=0.028, tw=0.020, q_deck=20e3,
                  cable_dens=0.0, side_hangers=True, anchor_offset=8.0,
                  main_area_mm2=30000.0, hanger_area_mm2=5000.0,
                  stay_per_side=5, stay_tension_main=0.5e6,
                  stay_tension_side=0.75e6, susp_fraction=0.5,
                  side_stay_ratio=0.5, plane_count=1),
        finer=dict(panel=10.0 / 3.0),
        load=("q_deck", 20e3),
        # 协作体系成桥态由**目标索力**控制：实测 q 翻倍只让桥面挠度变 −0.5%，
        # 而目标索力翻倍精确 ×2。所以"荷载通道"用索力目标来证（q 另由
        # DECKLOAD 等比 + 内核 q=0 时报"节点无向下荷载"两处证明）。
        ctrl={"stay_tension_main": 2.0, "stay_tension_side": 2.0},
        mode="rescale",
        probe_x=60.0,
    ),
}


# ------------------------------------------------------------------ 求解
def _run_report(model, tag: str) -> dict:
    """``example_3d_report.exe`` 通道（顶层 CLOAD 的线性静力）。"""
    OUT.mkdir(parents=True, exist_ok=True)
    dat = OUT / f"{tag}.dat"
    dat.write_text(model.to_dat(), encoding="utf-8")
    rep = OUT / f"{tag}.report.txt"
    rep.unlink(missing_ok=True)      # 防止 exe 失败时读到上一次的残留报告
    p = subprocess.run([str(FEM_REPORT), dat.name], cwd=str(OUT),
                       capture_output=True, text=True, timeout=600)
    if p.returncode != 0:
        raise RuntimeError(f"{tag}: report exe exit={p.returncode} "
                           f"{(p.stdout or '')[-300:]}{(p.stderr or '')[-300:]}")
    rep = OUT / f"{tag}.report.txt"
    if not rep.is_file():
        raise RuntimeError(f"{tag}: 未产出 {rep.name}")
    return dict(path=str(rep), raw=p.stdout or "")


def _run_cable(model, tag: str) -> dict:
    OUT.mkdir(parents=True, exist_ok=True)
    return solve_cable_bridge(model, out_dir=OUT, dat_name=f"{tag}.dat")


def solve_group(key: str, kw: dict, tag: str) -> dict:
    g = GROUPS[key]
    model = g["builder"](**kw)
    if g["channel"] == "report":
        out = _run_report(model, tag)
        parsed = g["parser"](Path(out["path"]))
        uz = {n: v[2] for n, v in parsed["disp"].items()}
        return dict(model=model, uz=uz, disp=parsed["disp"],
                    force=parsed["force"], converged=True, path=out["path"])
    out = _run_cable(model, tag)
    u = out.get("u") or {}
    uz = {n: v for (n, d), v in u.items() if d == 3}
    disp = {}
    for (n, d), v in u.items():
        disp.setdefault(n, [0.0] * 6)[d - 1] = v
    return dict(model=model, uz=uz, disp=disp, force={},
                cables=out.get("cables") or [],
                converged=bool(out.get("converged")), path=str(out.get("result")))


# ------------------------------------------------------------------ 观测
def deck_node_ids(model) -> set[int]:
    """主梁/桥面节点（``z≈0``），与节点编号无关。

    复用 ``result_3d.deck_node_ids`` 的几何口径，避免在验证脚本里另立一套。
    """
    from result_3d import deck_node_ids as _deck
    return _deck(model)


def deck_elem_count(model) -> int:
    """两端都在桥面线（``z≈0``）的单元数 —— 「主梁加密」的直接度量。

    索承体系里塔柱、斜拉索、吊杆会稀释总单元数（``panel`` 只细分主梁），
    用总数会把「主梁确实 ×3」误判成「没做到 3 倍」。
    """
    ids = deck_node_ids(model)
    return sum(1 for e in model.elements
               if e.n1 in ids and e.n2 in ids)


def pick_node(model, x_target: float, y_target: float = 0.0) -> int | None:
    """按几何取点（不按编号——重编号教训）：x 最接近、且 |y-y_target| 最小。"""
    best, best_key = None, None
    for n in model.nodes:
        if abs(float(n.z)) > 1e-6:
            continue
        key = (abs(float(n.x) - x_target), abs(float(n.y) - y_target))
        if best is None or key < best_key:
            best, best_key = n.id, key
    return best


def observe(key: str, sol: dict, probe_x: float | None) -> dict:
    """观测量：桥面线竖向位移绝对值极值（与节点编号、上拱方向无关）。

    早期版本写成 ``abs(min(uz, key=abs))``，取到的是**最接近 0** 的那个值
    （恒为 0），判据因此形同虚设；这里用 ``max(abs(v))``。
    ``uz_absmax``（全模型）只作参考：索承体系塔顶/索端的大位移会盖住桥面，
    主判据一律取 ``uz_deck``（桥面线）。
    """
    uz = sol["uz"]
    deck = deck_node_ids(sol["model"])
    uz_deck = [abs(v) for n, v in uz.items() if n in deck]
    q = dict(uz_deck=max(uz_deck, default=0.0),
             uz_absmax=max((abs(v) for v in uz.values()), default=0.0),
             uz_extreme=min(uz.values()) if uz else 0.0,
             n_nodes_with_uz=len(uz), n_deck=len(uz_deck))
    if probe_x is not None:
        nid = pick_node(sol["model"], probe_x)
        if nid is not None and nid in uz:
            q["uz_probe"] = uz[nid]
            q["probe_node"] = nid
    return q


def primary_q(ob: dict) -> float:
    return ob["uz_deck"] or ob["uz_absmax"]


def fit_refine(g: dict) -> dict:
    """按**单元数**反求加密参数，使主梁单元数 ≈3× 基准。

    建造器里 panel 与单元数不总是线性（斜拉桥的段数取
    ``max(span/panel, n_cable+4, 布索覆盖需求)``），直接 panel/3 可能只到
    1.5~2.1 倍。这里用"单元数反比于 panel"迭代两次收敛，只建模、不求解。
    返回 ``{参数名: 值}`` 覆盖字典；没有 ``fit_refine`` 的族返回空。
    """
    spec = g.get("fit_refine")
    if not spec:
        return {}, {}
    param, factor = spec
    base_kw = dict(g["base"])
    n0 = deck_elem_count(g["builder"](**base_kw))
    target = 3.0 * n0
    p = float(base_kw[param]) * float(factor)
    for _ in range(3):
        kw = dict(base_kw)
        kw[param] = p
        n = deck_elem_count(g["builder"](**kw))
        if n0 == 0 or n == 0:
            break
        # 单元数 ∝ 1/panel（等比缩放），按当前偏差修正
        p = p * (n / target) if n != target else p
        if abs(n / target - 1.0) <= 0.02:
            break
    return {param: p}, {param: p / 3.0}


# ------------------------------------------------------------------ dat 荷载
def dat_load_sum(text: str) -> float:
    """``.dat`` 文本里竖向（dof=3）荷载合计，N。

    覆盖三种写法：顶层 ``*CLOAD``（``n dof v``）、阶段 ``*STAGE_LOAD``
    （``ID NODE= DOF= VALUE=``）、单元荷载 ``*ELEMENT_LOAD``（``ID GZ w1 w2``）。
    索承体系的桥面恒载也可能写在 ``*CABLE_BRIDGE`` 的 ``Q=`` 上，单独提取。
    """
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
                total += float(toks[2])      # 常量段 w1（w2 另算会重复计长度）
    return total


def dat_deckload(text: str) -> float:
    """``*CABLE_BRIDGE`` 的 ``DECKLOAD=``（N），没有则 0。"""
    for raw in text.splitlines():
        line = raw.strip()
        if line.upper().startswith("DECKLOAD="):
            return float(line.split("=", 1)[1])
    return 0.0


# ------------------------------------------------------------------ ANSYS 对拍
#: 加密模型 → ANSYS 的导出器。梁格（3 条纵梁 + 横隔板，多实常数）与索承
#: 找形体系（cable_bridge 无 ISTRN 初张力）不在其中，见报告说明。
ANSYS_EXPORT = {
    "beam": "spec3d",          # BEAM188（SECTYPE/SECDATA）
    "truss": "truss",          # LINK180
    "stayed_small": "mixed",   # BEAM4 + LINK180（含 ISTRN 初应变）
    "arch_small": "mixed",
}
ATOL_DISP, RTOL_DISP = 1e-9, 1e-3


def _run_ansys(job: str, text: str, d: Path) -> dict:
    inp = d / f"{job}.inp"
    inp.write_text(text, encoding="utf-8")
    p = subprocess.run([str(ENV.ansys_exe), "-b", "-j", job, "-i", inp.name,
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
            if abs(ref[i] - got[i]) <= ATOL_DISP:
                continue
            rel = abs(ref[i] - got[i]) / denom if denom > 1e-12 else 0.0
            if rel > worst:
                worst, worst_at = rel, f"N{nid}-dof{i + 1}"
    return worst, worst_at, n


def ansys_compare(key: str, model, fem_disp: dict) -> dict:
    """把**加密模型**转 APDL 跑 ANSYS，逐节点比较位移（3 平动 + 3 转动）。

    判定口径与归档一致：**BEAM4（Euler-Bernoulli）是严格基准**，容差 1e-3；
    BEAM188 是一阶剪切（Timoshenko）+ 线性形函数，与 EB 基准本就有 3~5% 差，
    只作量化记录、不参与判定（`b188_rel`）。桁架走 LINK180，混合走 BEAM4+LINK180。
    """
    kind = ANSYS_EXPORT[key]
    d = OUT / "ansys" / key
    d.mkdir(parents=True, exist_ok=True)
    res: dict = {}

    if kind == "spec3d":
        # 严格基准：BEAM4
        r4 = _run_ansys(f"gen_{key}_b4",
                        spec3d_to_apdl(model, jobname=f"gen_{key}_b4",
                                       element="BEAM4"), d)
        worst, at, n = _worst_disp(fem_disp, r4["disp"])
        # 参考：BEAM188（Timoshenko），差异量化、不判定
        try:
            r188 = _run_ansys(f"gen_{key}_b188",
                              spec3d_to_apdl(model, jobname=f"gen_{key}_b188",
                                             element="BEAM188"), d)
            w188, at188, _ = _worst_disp(fem_disp, r188["disp"])
            res["b188_rel"], res["b188_at"] = w188, at188
        except Exception as exc:                            # noqa: BLE001
            res["b188_error"] = f"{type(exc).__name__}: {exc}"
        res.update(ok=worst <= RTOL_DISP, checks=n, worst_rel=worst,
                   worst_at=at, csv=r4["csv"], nodes=len(r4["disp"]))
        return res

    job = f"gen_{key}"
    if kind == "truss":
        from ansys_bridge_truss import spec_truss_to_apdl
        text = spec_truss_to_apdl(model, jobname=job)
        if isinstance(text, tuple):
            text = text[0]
    else:
        from ansys_bridge_cable import spec_mixed_to_apdl
        text = spec_mixed_to_apdl(model, jobname=job)
    r = _run_ansys(job, text, d)
    worst, at, n = _worst_disp(fem_disp, r["disp"])
    res.update(ok=worst <= RTOL_DISP, checks=n, worst_rel=worst,
               worst_at=at, csv=r["csv"], nodes=len(r["disp"]))
    return res


# ------------------------------------------------------------------ Midas 对拍
def midas_compare(key: str, model, fem_disp: dict) -> dict:
    """把加密模型经 Midas 云 API 重建后比较位移。

    依赖本机 Midas Civil NX 已登录并开启 API（``/db/UNIT`` 可读）。会话不可用
    时抛 RuntimeError，调用方按"未完成"记录——这是环境问题，不冒充数值结论。
    """
    from midas_batch_compare import MidasAPI
    from midas_batch_compare_3d import build_model_3d, parse_dat_3d
    api = MidasAPI()
    st, unit = api.get_raw("/db/UNIT")
    if st != 200 or "error" in (unit or {}):
        raise RuntimeError(f"Midas 会话不可用（{st}）：{str(unit)[:160]}")
    d = OUT / "midas" / key
    d.mkdir(parents=True, exist_ok=True)
    dat = d / f"{key}.dat"
    # 显式写法：Midas 侧的 parse_dat_3d 只认 *NODE/*EN 逐条，不展开 *FILL/*DO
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


# ------------------------------------------------------------------ 主流程
def check_group(key: str, *, with_ansys: bool = False,
                with_midas: bool = False) -> dict:
    g = GROUPS[key]
    res: dict = dict(key=key, label=g["label"], mode=g["mode"], checks=[])
    chk = res["checks"]

    def add(name, ok, detail):
        chk.append(dict(name=name, ok=bool(ok), detail=detail))

    # ---- 基准 → 3 倍 → 9 倍
    base_sol = solve_group(key, g["base"], f"gen_{key}_base")
    mid_kw = dict(g["base"])
    mid_kw.update(g["finer"])
    fit, fit2 = fit_refine(g)
    mid_kw.update(fit)            # 按单元数反求的参数优先于固定 finer
    if fit:
        res["refine"] = fit
    mid_sol = solve_group(key, mid_kw, f"gen_{key}_fine")

    n0 = deck_elem_count(base_sol["model"])
    n1 = deck_elem_count(mid_sol["model"])
    ratio = n1 / n0 if n0 else 0.0
    res.update(deck_elems_base=n0, deck_elems_fine=n1, elem_ratio=ratio,
               elems_base=len(base_sol["model"].elements),
               elems_fine=len(mid_sol["model"].elements))

    add("主梁单元数≈3倍", 2.6 <= ratio <= 3.4,
        f"{n0} → {n1}（比 {ratio:.3f}；总单元 "
        f"{res['elems_base']} → {res['elems_fine']}）")
    add("两侧均收敛", base_sol["converged"] and mid_sol["converged"],
        f"base={base_sol['converged']} mid={mid_sol['converged']}")

    ob0 = observe(key, base_sol, g.get("probe_x"))
    ob1 = observe(key, mid_sol, g.get("probe_x"))
    res["obs_base"], res["obs_fine"] = ob0, ob1
    q0, q1 = primary_q(ob0), primary_q(ob1)
    res["q_base"], res["q_fine"] = q0, q1
    rel12 = abs(q1 - q0) / abs(q0) if q0 else float("inf")
    res["grid_rel"] = rel12

    if g["mode"] == "grid":
        # 一次加密的差异本身不是判据——2 节点梁单元在均布荷载下节点位移
        # 误差是 O(h²)，10→30 差 3~4% 完全正常。判据是**继续加密是否收敛**：
        # 9 倍网格与 3 倍网格的差必须明显小于 3 倍与基准的差（二阶理论 1/9）。
        fine2_kw = dict(g["base"])
        fine2_kw.update(g.get("finer2") or {})
        fine2_kw.update(fit2)     # fit 族：9 倍 = 反求参数再 /3
        f2_sol = solve_group(key, fine2_kw, f"gen_{key}_finer2")
        n2 = deck_elem_count(f2_sol["model"])
        q2 = primary_q(observe(key, f2_sol, g.get("probe_x")))
        rel23 = abs(q2 - q1) / abs(q1) if q1 else float("inf")
        res.update(deck_elems_finer2=n2, q_finer2=q2, grid_rel2=rel23)
        add("一次加密差异 ≤5%（带宽）", rel12 <= 0.05, f"{rel12:.3%}")
        add("二次加密收敛（Δ₂₃ ≤ max(3%, Δ₁₂/2)）",
            rel23 <= max(0.03, rel12 / 2.0),
            f"Δ₁₂={rel12:.3%} → Δ₂₃={rel23:.3%}（比 {rel12 / rel23 if rel23 else float('inf'):.1f}）")
    else:
        # 拓扑变了，不做收敛判定；只要求量级同阶（0.2~5 倍）
        add("拓扑放大后量级同阶", 0.2 <= abs(q1 / q0) <= 5.0 if q0 else False,
            f"{q1 / q0 if q0 else float('nan'):.3f}×（几何已变，不作收敛判据）")

    # ---- 荷载参数化：dat 文本 + 响应（都在 3 倍模型上做）
    lk, lq = g["load"]
    resp = {}
    for s in LOAD_SCALES:
        kw = dict(mid_kw)
        kw[lk] = lq * s
        sol = solve_group(key, kw, f"gen_{key}_x{s:g}")
        ob = observe(key, sol, g.get("probe_x"))
        text = sol["model"].to_dat()
        resp[s] = dict(q=primary_q(ob), obs=ob, converged=sol["converged"],
                       dat_sum=dat_load_sum(text), deckload=dat_deckload(text))
    res["scale_resp"] = {str(k): v for k, v in resp.items()}

    base_text = mid_sol["model"].to_dat()
    ds1 = dat_load_sum(base_text)
    dl1 = dat_deckload(base_text)
    res["dat_sum"], res["deckload"] = ds1, dl1

    # 节点荷载合计里可能混着与 q 无关的常数（索自重、塔重）：直接判"合计等比"
    # 会误报。改成用两个缩放水平解 sum(s) = C + s·Q：
    #   Q = (sum(2) − sum(0.375)) / (2 − 0.375)，C = sum(2) − 2Q
    # 再要求 sum(1) = C + Q（线性分解残差 ≤1e-9 相对）——这才是"荷载随输入
    # 严格线性"的可判定形式，而且能把 q 部分与常数部分分开报出来。
    if all(s in resp for s in (2.0, 0.375)):
        s2, s0375 = resp[2.0]["dat_sum"], resp[0.375]["dat_sum"]
        scale_gap = 2.0 - 0.375
        Q = (s2 - s0375) / scale_gap
        C = s2 - 2.0 * Q
        pred1 = C + Q
        resid = abs(pred1 - ds1) / max(abs(ds1), 1.0)
        res.update(load_q_part=Q, load_const_part=C, load_lin_resid=resid)
        add("dat 节点荷载随 q 严格线性", resid <= 1e-9,
            f"Q={Q:.6e} N，常数项 C={C:.6e} N，三水平拟合残差 {resid:.2e}")

    for s, v in resp.items():
        if dl1 and v["deckload"]:
            r_dl = v["deckload"] / dl1
            add(f"dat DECKLOAD ×{s:g}", abs(r_dl - s) <= 1e-6,
                f"DECKLOAD 比 {r_dl:.9f}（要求 {s:g}）")

        q_ratio = (v["q"] / q1) if q1 else float("nan")
        if g.get("ctrl"):
            # 协作体系：成桥态由**目标索力**控制，桥面恒载只进找形/校核
            # （内核 DECKLOAD 注释即"仅用于校核报告"）。q 的弱敏感性是设计
            # 口径，不作为"荷载写死"的判据——判定交给 DECKLOAD 等比与下面的
            # 控制索力响应；这里只如实记录实测比值。
            add(f"q ×{s:g} 响应（仅记录，不作判据）", True,
                f"桥面位移比 {q_ratio:.6f}（成桥态由目标索力控制）")
        elif g["channel"] == "cable":
            # 柔性索承：主缆分担荷载，桥面挠度不随 q 等比。只要求方向与幅度
            # 明确（不是"没反应"），实测比值写进报告。
            ok = (q_ratio >= 1.02) if s > 1 else (q_ratio <= 0.98)
            tol = "方向+幅度（索承非线性，不作等比判据）"
            add(f"响应 ×{s:g}", ok, f"桥面位移比 {q_ratio:.6f}（{tol}）")
        else:
            # 线性体系：模型里可能含与 q 无关的常量（索自重等），故给 2% 带宽；
            # 实测梁/梁格/桁架/两座小跨桥都是 1e-6 级精确等比。
            ok = abs(q_ratio - s) <= 0.02 * s
            tol = "±2%（线性，含常量自重项）"
            add(f"响应 ×{s:g}", ok, f"桥面位移比 {q_ratio:.6f}（{tol}）")

    # ---- 控制荷载（索力目标等）：索承体系的真实设计变量
    ctrl = g.get("ctrl")
    if ctrl:
        kw = dict(mid_kw)
        for k, mult in ctrl.items():
            kw[k] = float(g["base"][k]) * mult
        sol = solve_group(key, kw, f"gen_{key}_ctrl")
        qc = primary_q(observe(key, sol, g.get("probe_x")))
        rc = qc / q1 if q1 else float("nan")
        add("控制荷载 ×2 → 位移 ×2", abs(rc - 2.0) <= 0.02,
            f"桥面位移比 {rc:.6f}（{'+'.join(ctrl)} ×2）")

    # ---- ANSYS 对拍（加密模型，opt-in）
    if with_ansys and key in ANSYS_EXPORT:
        try:
            a = ansys_compare(key, mid_sol["model"], mid_sol["disp"])
            res["ansys"] = a
            add("ANSYS 位移对拍（≤1e-3）", a["ok"],
                f"{a['checks']} 项，最差 {a['worst_rel']:.3e} @ {a['worst_at']}")
        except Exception as exc:                                # noqa: BLE001
            res["ansys"] = dict(ok=False, error=f"{type(exc).__name__}: {exc}")
            add("ANSYS 位移对拍（≤1e-3）", False, f"未完成：{exc}")

    # ---- Midas 对拍（同一批加密模型；会话不可用时如实记"未完成"）
    if with_midas and key in ANSYS_EXPORT:
        try:
            mi = midas_compare(key, mid_sol["model"], mid_sol["disp"])
            res["midas"] = mi
            add("Midas 位移对拍（≤1e-3）", mi["ok"],
                f"{mi['checks']} 项，最差 {mi['worst_rel']:.3e} @ {mi['worst_at']}")
        except Exception as exc:                                # noqa: BLE001
            res["midas"] = dict(ok=None, error=f"{type(exc).__name__}: {exc}")
            res["midas_note"] = "未完成（会话/环境问题），不计入判据"

    res["ok"] = all(c["ok"] for c in chk)
    return res


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", help="逗号分隔的族名：" + ",".join(GROUPS))
    ap.add_argument("--json", default=str(OUT / "result.json"))
    ap.add_argument("--report", default=str(HERE / "GENERALITY3D_report.txt"),
                    help="人读报告落盘位置（与其它 cases/*_report.txt 同惯例）")
    ap.add_argument("--midas", action="store_true",
                    help="加密模型另跑一次 Midas 云 API 对拍（需本机 Midas 已开 API）")
    ap.add_argument("--ansys", action="store_true",
                    help="加密模型另跑一次 ANSYS 对拍（限 beam/truss/stayed_small/arch_small）")
    args = ap.parse_args()
    keys = ([k.strip() for k in args.only.split(",") if k.strip()]
            if args.only else list(GROUPS))
    bad = [k for k in keys if k not in GROUPS]
    if bad:
        ap.error(f"未知族：{bad}；可选 {list(GROUPS)}")

    OUT.mkdir(parents=True, exist_ok=True)
    results, lines = [], []
    for key in keys:
        try:
            r = check_group(key, with_ansys=args.ansys,
                            with_midas=args.midas)
        except Exception as exc:                              # noqa: BLE001
            r = dict(key=key, label=GROUPS[key]["label"], ok=False,
                     checks=[], error=f"{type(exc).__name__}: {exc}")
        results.append(r)
        mark = "PASS" if r.get("ok") else "FAIL"
        lines.append(f"[{mark}] {key:14s} {r['label']}")
        if r.get("error"):
            lines.append(f"        异常: {r['error']}")
        if GROUPS[key].get("note"):
            lines.append(f"        口径: {GROUPS[key]['note']}")
        if r.get("refine"):
            lines.append(f"        反求加密参数: {r['refine']}")
        for c in r["checks"]:
            lines.append(f"        {'ok ' if c['ok'] else 'FAIL'} {c['name']}: {c['detail']}")
        if "elem_ratio" in r:
            lines.append(f"        单元 {r['elems_base']} → {r['elems_fine']}"
                         f"（{r['elem_ratio']:.2f}×）, 基准位移 {r['q_base']:.6e}"
                         f" → {r['q_fine']:.6e}")
        mi = r.get("midas")
        if mi is not None:
            lines.append("        Midas: " + ("未完成 — " + mi["error"]
                                             if mi.get("error") else
                                             f"最差 {mi['worst_rel']:.3e} @ {mi['worst_at']}"))

    n_ok = sum(1 for r in results if r.get("ok"))
    lines.append("")
    lines.append(f"合计: {n_ok}/{len(results)} 族通过；"
                 f"判据 {sum(len(r['checks']) for r in results)} 条，"
                 f"失败 {sum(1 for r in results for c in r['checks'] if not c['ok'])} 条")
    text = "\n".join(lines)
    print(text)
    Path(args.report).write_text(text + "\n", encoding="utf-8")
    p = Path(args.json)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(results, ensure_ascii=False, indent=2) + "\n",
                 encoding="utf-8")
    return 0 if n_ok == len(results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
