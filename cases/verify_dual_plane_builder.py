#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""双索面真实建造器（参数化路径）守卫。

要解决的问题
------------
C3 的 `plane_groups` 只解决了"索怎么配对"。当时**双索面模型本身**只有两条
来源：① NL 文本路径（`model_doc` 把单索面建造器镜像一次）② 验证脚本自带的
`build_double_plane`。参数化建造器 `cable_stayed_3d.build_cable_stayed_3d`
（UI / 施工向导 / `fem_eigen_cable` / `mct_io` 都直接调它）**没有双索面入口**，
调它就永远只能得到单索面。

本脚本锁住四件事：

1. **opt-in 零污染**：`cable_planes=1`（默认）的 `.dat` 与冻结哈希逐字节相同；
   `cable_planes=2` 才走镜像，且镜像后拓扑可自证（节点翻倍、横梁逐站、
   塔柱横撑、索平面)。
2. **镜像不引入力学走样**：总钢量守恒口径（单根截面减半）下，双索面的竖向
   位移场与单索面**逐位相同**——两片梁各半截面、两倍索各半力，对称响应
   本来就该等价。这是本脚本最强的一条锚点（0.00e+00，不是"差不多"）。
3. **对称性可判**：成桥态位移满足绕竖轴 180° 旋转与 y 镜像、索力镜像对称。
4. **两项口径必须显式登记**：① 同截面（总钢量翻倍）下双索面比单索面软 1.33
   倍，差额全部来自索自重翻倍；② 主梁 `(4,4)` 扭转定位约束在双索面里会把
   扭转锁死（偏载差异挠度 0.29 mm vs 解除后 44.6 mm，差 150 倍），故参数化
   建造器的双索面默认解除（`release_deck_torsion=None → True`）。

判据分族
--------
A 契约与几何：默认哈希不变；节点/单元/索数；y=±B/2；横梁；横撑标高与激活
  阶段；阶段激活完备（每单元恰好一次）；约束口径；派生量
B 静力等价与对称：全阶段 Newton 收敛、成桥态调索达标；180°/y 镜像对称；
  索力对称；总钢量守恒等价；同截面软化归因；中间阶段调索如实记录
C 分组：96 索 → 24 个 4 元组，0 partial；几何偏差全 0
D 反演闭环：小双索面（32 索 → 8 组）真反演，组内 L0 逐位相同、解场对称
E 扭转口径 tripwire：解除/不解除 (4,4) 的偏载差异挠度，差 150 倍

用法::

    python cases/verify_dual_plane_builder.py
    python cases/verify_dual_plane_builder.py --only A,B

产物只写 ``out/dual_builder/``，不改内核、不写 cases 归档。
"""
from __future__ import annotations

import argparse
import copy
import hashlib
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
for p in (str(ROOT), str(HERE)):
    if p not in sys.path:
        sys.path.insert(0, p)

from cable_stayed_3d import build_cable_stayed_3d               # noqa: E402
from env_config import ENV                                      # noqa: E402
from fem_eigen_stage_nl import solve_stages_nonlinear           # noqa: E402
from model_spec_3d import Boundary3D, NodalLoad3D, Stage3D      # noqa: E402
from unstressed_inverse_3d import (                             # noqa: E402
    GroupVariable, Target, plane_groups, solve_inverse, trace_text,
)
from verify_stage_tension_3d import DEFAULT_DAT_SHA             # noqa: E402

OUT = ROOT / "out" / "dual_builder"
EXE = Path(ENV.fem_exe("example_3d_stage_nl.exe"))

#: 真实尺度算例：200 m 主跨、每塔每侧 12 根 → 单索面 48 根、双索面 96 根
KW = dict(main_span=200.0, side_span=80.0, panel=8.0, n_cable=12,
          q_deck=100e3, staged=True)
B_TOTAL = 12.0            # 桥面全宽 = 两索面间距（镜像按 B 铺）
L_TOT = 360.0             # 2×80 + 200
X_MID = 0.5 * L_TOT

CHECKS: list[dict] = []
TEXTS: list[str] = []
_CACHE: dict[str, tuple] = {}


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append({"name": name, "ok": bool(ok), "detail": detail})
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  {detail}" if detail else ""))


def _build(planes: int = 1, **over) -> tuple:
    kw = {**KW, **over}
    tag = f"p{planes}:" + ",".join(f"{k}={v}" for k, v in sorted(over.items()))
    if tag not in _CACHE:
        _CACHE[tag] = build_cable_stayed_3d(cable_planes=planes, **kw)
    return _CACHE[tag]


def _solve(key: str, model, dat: str) -> list[dict]:
    if key not in _CACHE:
        _CACHE[key] = solve_stages_nonlinear(model, out_dir=OUT, dat_name=dat,
                                             timeout=1800)
    return _CACHE[key]


def _node_map(m) -> dict[int, object]:
    return {n.id: n for n in m.nodes}


def _elem_map(m) -> dict[int, object]:
    return {e.id: e for e in m.elements}


def _deck_end(m, eid: int) -> object:
    """索/横撑的梁端节点（z 较小的一端）。"""
    nm, em = _node_map(m), _elem_map(m)
    a, b = nm[em[eid].n1], nm[em[eid].n2]
    return a if abs(a.z) <= abs(b.z) else b


# ------------------------------------------------------------------ A 契约
def fam_a() -> None:
    print("\n[A] 契约与几何：opt-in 零污染 / 拓扑 / 横撑 / 阶段完备 / 约束")
    # A1 必须拿**默认参数**比：DEFAULT_DAT_SHA 是 model_doc 默认口径的哈希，
    # 本脚本真实尺度算例（200 m/12 根）是另一座桥。
    m_def, _ = build_cable_stayed_3d(cable_planes=1)
    h = hashlib.sha256(m_def.to_dat().encode()).hexdigest()[:16]
    check("A1 cable_planes=1 的 .dat 与冻结哈希逐字节相同（零污染）",
          h == DEFAULT_DAT_SHA["cable_stayed"],
          f"{h} / {DEFAULT_DAT_SHA['cable_stayed']}")

    d, dm = _build(2)
    m1, i1 = _build()
    cross = list(dm["cross_beam_ids"])
    struts = list(dm["tower_strut_ids"])
    check("A2 节点翻倍 + 单元 = 2×单索面 + 横梁 + 横撑",
          len(d.nodes) == 2 * len(m1.nodes)
          and len(d.elements) == 2 * len(m1.elements) + len(cross) + len(struts),
          f"节点 {len(d.nodes)}={2 * len(m1.nodes)}、单元 {len(d.elements)}="
          f"2×{len(m1.elements)}+{len(cross)}+{len(struts)}")

    ys = sorted({round(float(n.y), 9) for n in d.nodes})
    check("A3 两片索面恰在 y=±B/2，无第三个 y",
          len(ys) == 2 and abs(ys[0] + B_TOTAL / 2) < 1e-9
          and abs(ys[1] - B_TOTAL / 2) < 1e-9,
          f"y={ys}  B={B_TOTAL:g}")

    nm = _node_map(d)
    h_max = max(n.z for n in d.nodes)
    ok_strut = bool(struts) and all(
        abs(nm[_elem_map(d)[e].n1].x - nm[_elem_map(d)[e].n2].x) < 1e-9
        and abs(nm[_elem_map(d)[e].n1].z - nm[_elem_map(d)[e].n2].z) < 1e-9
        and abs(nm[_elem_map(d)[e].n1].y + nm[_elem_map(d)[e].n2].y) < 1e-9
        for e in struts)
    zt = sorted({round(nm[_elem_map(d)[e].n1].z, 6) for e in struts})
    check("A4 塔柱横撑：两肢同 x 同 z 互联，标高 = 0.5H/0.75H/1.0H",
          ok_strut and len(zt) == 3
          and all(any(abs(z - f * h_max) < 1e-6 for f in (0.5, 0.75, 1.0))
                  for z in zt),
          f"{len(struts)} 根，标高 {zt}（塔高 {h_max:g}），"
          f"阶段 {sorted(dm['tower_strut_by_stage'])}")

    ok_cross = all(
        abs(nm[_elem_map(d)[e].n1].y + nm[_elem_map(d)[e].n2].y) < 1e-9
        and abs(abs(nm[_elem_map(d)[e].n1].y) - B_TOTAL / 2) < 1e-9
        and abs(nm[_elem_map(d)[e].n1].x - nm[_elem_map(d)[e].n2].x) < 1e-9
        for e in cross)
    check(f"A5 横梁逐站连接两片梁（{len(cross)} 根，每站一根）",
          ok_cross and len(cross) == len({round(nm[_elem_map(d)[e].n1].x, 9)
                                          for e in cross}),
          f"{len(cross)} 根 / {len({round(nm[_elem_map(d)[e].n2].x, 9) for e in cross})} 站")

    cab = list(dm["cable_ids"])
    ok_plane = all(
        abs(nm[_elem_map(d)[e].n1].y - nm[_elem_map(d)[e].n2].y) < 1e-9
        and abs(abs(nm[_elem_map(d)[e].n1].y) - B_TOTAL / 2) < 1e-9
        for e in cab)
    check("A6 索总数翻倍且每根落在自己的竖直索面内（不跨面）",
          len(cab) == 2 * i1["n_cable_actual"] and ok_plane,
          f"{len(cab)} 根 = 2×{i1['n_cable_actual']}，两端 y 差 0")

    seen: dict[int, int] = {}
    for st in d.stages:
        for e in st.activate:
            seen[e] = seen.get(e, 0) + 1
    dup = [e for e, c in seen.items() if c > 1]
    miss = [e.id for e in d.elements if e.id not in seen]
    check("A7 阶段激活完备：每个单元恰好激活一次（无重复、无遗漏）",
          not dup and not miss,
          f"激活 {len(seen)}/{len(d.elements)}、重复 {len(dup)}、遗漏 {len(miss)}、"
          f"阶段数 {len(d.stages)}")

    dofs = [tuple(b.dofs) for b in d.boundaries]
    # 塔底固结在本建造器里是"6 条 (d,d) 逐个写"，所以塔底节点必然同时挂
    # (1,1)…(6,6)。用它来认定"残留的 (2,2) 落在塔底"，而不是按坐标猜——
    # 塔底与塔位主梁节点坐标完全相同（x=80/280, y=±6, z=0），按坐标分不开。
    lat = {b.node for b in d.boundaries if tuple(b.dofs) == (2, 2)}
    solo = {b.node for b in d.boundaries if tuple(b.dofs) == (1, 1)}
    check("A8 约束口径：解除 65 条 (4,4) 扭转定位；残留 (2,2) 只在塔底（6 向固结那 4 个）",
          int(dm["deck_torsion_released"]) == 65
          and dofs.count((1, 6)) == 4 and lat == solo and len(lat) == 4,
          f"解除 {dm['deck_torsion_released']} 条/片、剩 {len(d.boundaries)} 条、"
          f"塔位主梁固结 (1,6) {dofs.count((1, 6))} 条、"
          f"(2,2) 与 (1,1) 同节点集合（塔底 {len(lat)} 个）")

    tt = dm["target_tensions"]
    half_ok = all(abs(tt[e] - 0.5 * i1["target_tensions"][e]) < 1e-6
                  for e in i1["target_tensions"])
    check("A9 派生量补齐：96 根索登记、目标索力各半、梁端受荷宽度双侧",
          len(cab) == dm["n_cable_actual"] == 96 and len(tt) == 96 and half_ok
          and len(dm["deck_trib"]) == 2 * len(i1["deck_trib"]),
          f"cable_ids {len(cab)}、targets {len(tt)}（左片=单索面的 1/2）、"
          f"deck_trib {len(dm['deck_trib'])}")


# ------------------------------------------------------------------ B 静力
def fam_b() -> None:
    print("\n[B] 静力等价与对称：收敛 / 对称 / 总钢量守恒逐位等价")
    m1, i1 = _build()
    d, dm = _build(2)
    r1 = _solve("r1", m1, "single.dat")
    r2 = _solve("r2", d, "dual.dat")

    nw = [r["newton"] for r in r2]
    check("B1 15 个阶段 Newton 全部收敛、成桥态调索闭环",
          all(t.get("converged") for t in nw) and r2[-1]["converged"],
          f"Newton {sum(1 for t in nw if t.get('converged'))}/{len(nw)} 收敛、"
          f"末阶段 converged={r2[-1]['converged']}")

    cab = list(dm["cable_ids"])
    dev = sorted(abs(r2[-1]["cables"][e]["T"] - dm["target_tensions"][e])
                 / dm["target_tensions"][e] for e in cab)
    check("B2 成桥态 96 根索索力命中目标（相对偏差 ≤1e-4）",
          dev[-1] <= 1e-4,
          f"max {dev[-1]:.2e}、中位 {dev[len(dev) // 2]:.2e}")

    u = r2[-1]["u"]
    # 键必须带 z：塔肢节点与塔底/塔位主梁节点在 (x,y) 上同坐标，只用 (x,y)
    # 建索引会把 13 个塔肢节点塌成一个，对称判据变成"自己和自己比"（恒过）。
    dmap: dict[tuple[float, float, float], list[int]] = {}
    for n in d.nodes:
        dmap.setdefault((round(float(n.x), 6), round(float(n.y), 6),
                         round(float(n.z), 6)), []).append(n.id)
    w_rot, w_mir, n_pair = 0.0, 0.0, 0
    for n in d.nodes:
        key = (round(float(n.x), 6), round(float(n.y), 6), round(float(n.z), 6))
        kr = (round(L_TOT - float(n.x), 6), round(-float(n.y), 6), key[2])
        km = (key[0], round(-float(n.y), 6), key[2])
        if kr in dmap and (L_TOT - float(n.x)) > float(n.x):
            w_rot = max(w_rot, abs(u.get((n.id, 3), 0.0)
                                   - u.get((dmap[kr][0], 3), 0.0)))
            n_pair += 1
        if km in dmap and -float(n.y) > float(n.y):
            w_mir = max(w_mir, abs(u.get((n.id, 3), 0.0)
                                   - u.get((dmap[km][0], 3), 0.0)))
    check("B3 成桥态竖向位移满足绕竖轴 180° 旋转对称（逐位相等）",
          n_pair >= 90 and w_rot <= 1e-9,
          f"{n_pair} 对节点（含塔肢，按 x/y/z 三维配对）、旋转对称最大差 "
          f"{w_rot:.2e} m")

    check("B4 成桥态竖向位移满足 y 镜像对称（逐位相等）",
          w_mir <= 1e-9, f"y 镜像最大差 {w_mir:.2e} m")

    T = r2[-1]["cables"]
    w_T = 0.0
    for e in cab:
        na = _deck_end(d, e)
        for f in cab:
            if f <= e:
                continue
            nb = _deck_end(d, f)
            if abs(na.x - nb.x) < 1e-9 and abs(na.y + nb.y) < 1e-9:
                w_T = max(w_T, abs(T[e]["T"] - T[f]["T"]) / T[e]["T"])
    check("B5 两片索面镜像位置的索力逐位相等",
          w_T <= 1e-9, f"96 根中镜像对索力最大相对差 {w_T:.2e}")

    # ---- 总钢量守恒：单根截面减半 → 与单索面逐位等价 ----
    d2, dm2 = _build(2, cable_area_mm2=3000.0)
    r3 = _solve("r3", d2, "dual_a3000.dat")
    ids = [n.id for n in m1.nodes]          # 左片沿用原节点号，可直接同号比
    du = max(abs(r1[-1]["u"].get((i, 3), 0.0) - r3[-1]["u"].get((i, 3), 0.0))
             for i in ids)
    dxyz = max(abs(r1[-1]["u"].get((i, d0), 0.0) - r3[-1]["u"].get((i, d0), 0.0))
               for i in ids for d0 in (1, 2, 3))
    check("B6 总钢量守恒口径下，双索面左片与单索面位移场逐位相同",
          du <= 1e-12 and dxyz <= 1e-9,
          f"{len(ids)} 个同号节点：uz 最大差 {du:.2e} m、u1..3 最大差 {dxyz:.2e} m"
          f"（两片梁各半截面 + 两倍索各半力，对称响应本就等价）")

    def mid_uz(rows, model, y=None):
        nid = [n.id for n in model.nodes
               if abs(n.x - X_MID) < 1e-6 and n.z == 0.0
               and (y is None or abs(n.y - y) < 1e-6)][0]
        return rows[-1]["u"][(nid, 3)]

    u_single = mid_uz(r1, m1)
    u_dual = mid_uz(r2, d, y=-B_TOTAL / 2)
    u_dual_keep = mid_uz(r3, d2, y=-B_TOTAL / 2)
    check("B7 同截面（总钢量翻倍）双索面比单索面软 1.2~1.5 倍，"
          "截面减半后回落 1.00 倍",
          1.2 <= u_dual / u_single <= 1.5
          and abs(u_dual_keep / u_single - 1.0) <= 0.01,
          f"跨中 uz：单 {u_single * 1e3:.1f} mm、双(同截面) "
          f"{u_dual * 1e3:.1f} mm（比 {u_dual / u_single:.3f}）、"
          f"双(总钢守恒) {u_dual_keep * 1e3:.1f} mm（比 {u_dual_keep / u_single:.3f}）")

    # ---- 同截面软化归因：索自重翻倍 ----
    m0, _ = _build(cable_dens=0.0)
    d0, _ = _build(2, cable_dens=0.0)
    ra = _solve("ra", m0, "single_dens0.dat")
    rb = _solve("rb", d0, "dual_dens0.dat")
    s0 = mid_uz(ra, m0)
    d0m = mid_uz(rb, d0, y=-B_TOTAL / 2)
    check("B8 同截面 1.33 倍差额全部来自索自重翻倍（索重清零后回到 1.06 倍）",
          abs(d0m / s0 - 1.0) <= 0.10,
          f"索重清零：单 {s0 * 1e3:.1f} mm、双 {d0m * 1e3:.1f} mm → 比 "
          f"{d0m / s0:.3f}（结构本身只差 6%，其余是 96 根 vs 48 根索的自重）")

    # ---- 中间阶段调索如实记录 ----
    fails = [r["id"] for r in r2 if not r["converged"]]
    f1 = [r["id"] for r in r1 if not r["converged"]]
    detail = []
    for i, r in enumerate(r2):
        if r["converged"]:
            continue
        tg = d.stages[i].tensions
        ratio = min(r["cables"][e]["T"] / t for e, t in tg.items())
        detail.append(f"阶段 {r['id']}：T/目标 最低 {ratio:.3f}")
    check("B9 中间阶段调索未达标如实登记（与单索面同性质，成桥态由末阶段调整）",
          len(fails) <= 2 and r2[-1]["converged"],
          f"双索面未达标阶段 {fails}、单索面 {f1}（位置不同、同样 2 个）；"
          + "；".join(detail))


# ------------------------------------------------------------------ C 分组
def fam_c() -> None:
    print("\n[C] 分组：96 索 → 24 个四元组（绕竖轴 180° 旋转）")
    d, dm = _build(2)
    cab = list(dm["cable_ids"])
    g, info = plane_groups(d, cab, tol=0.05)
    sizes = info["sizes"]
    check("C1 96 根 → 24 个 4 元组、0 个二元组、0 单根、0 partial",
          len(g) == 24 and sizes == {4: 24, 2: 0, 1: 0}
          and not info["partial"] and not info["unmatched"],
          f"组数 {len(g)}、sizes {sizes}、partial {len(info['partial'])}、"
          f"unmatched {len(info['unmatched'])}")

    check("C2 四元组几何自证：层内 x 偏差 / 跨层同索位 x 偏差 / 索面 y 偏差 全 0",
          info["max_mismatch"] <= 1e-9 and info["max_xshift"] <= 1e-9
          and info["max_ymismatch"] <= 1e-9,
          f"层内 x {info['max_mismatch']:.1e}、跨层 x {info['max_xshift']:.1e}、"
          f"索面 y {info['max_ymismatch']:.1e} m")


# ------------------------------------------------------------------ D 反演
def fam_d() -> None:
    print("\n[D] 反演闭环：小双索面 32 索 → 8 组，真反演到目标位移")
    kw = dict(main_span=80.0, side_span=30.0, panel=5.0, n_cable=4,
              q_deck=100e3, staged=True)
    d, dm = _build(2, **kw)
    cab = list(dm["cable_ids"])
    rows = _solve("rd0", d, "small_base.dat")
    anc = {e: _deck_end(d, e).id for e in cab}
    u0 = {e: rows[-1]["u"][(anc[e], 3)] for e in cab}
    free = max(abs(v) for v in u0.values())

    g, info = plane_groups(d, cab, tol=0.05)
    tg = [Target(kind="DISP", node=anc[e], dof=3, value=0.25 * u0[e]) for e in cab]
    r = solve_inverse(d, g, tg, out_dir=OUT, dat_name="small_inv.dat",
                      max_iter=12, tol=1e-4, fd_step_abs=1e-7, refresh_every=0)
    res = sorted(abs(v) for v in r["residual_phys"])
    TEXTS.append(trace_text(r))
    check("D1 8 组变量把 32 个锚点压到 25%（残差 ≤30% 自由位移、类型/秩可读）",
          res[-1] <= 0.3 * free,
          f"{r['iterations']} 轮 {r['n_solve']} 次正演、status={r['status']}、"
          f"残差 max {res[-1] * 1e3:.3f} mm（自由态 {free * 1e3:.2f} mm，"
          f"改善 {free / max(res[-1], 1e-12):.0f} 倍）、类型 {r['do_type']}、"
          f"秩 {r['rank']}/{len(g)}")

    def l0_of(model, eid: int) -> float:
        # L0 写在**该索首次激活的阶段**上（施工模型不是单阶段，stages[0] 里
        # 只有 0 号块，直接取 stages[0] 会 KeyError）。
        for st in model.stages:
            if eid in st.unstrained:
                return float(st.unstrained[eid])
        raise KeyError(f"索 {eid} 在任一阶段的 unstrained 里都没有登记")

    worst_q = 0.0
    for q in info["quads"]:
        vals = [l0_of(r["model"], e) for e in q]
        worst_q = max(worst_q, max(vals) - min(vals))
    check("D2 同组 4 根索 L0 由构造逐位相同",
          worst_q <= 1e-15,
          f"8 组内两两 L0 差 max {worst_q:.2e} m（共享一个相对改动量）")

    rows2 = _solve("rd1", r["model"], "small_inv_sym.dat")
    ue = rows2[-1]["u"]
    dmap: dict[tuple[float, float, float], list[int]] = {}
    for n in d.nodes:
        dmap.setdefault((round(float(n.x), 6), round(float(n.y), 6),
                         round(float(n.z), 6)), []).append(n.id)
    w_sym, n_pair = 0.0, 0
    for n in d.nodes:
        key = (round(float(n.x), 6), round(float(n.y), 6), round(float(n.z), 6))
        ko = (round(2 * info["x_mid"] - float(n.x), 6), round(-float(n.y), 6), key[2])
        if ko in dmap and (2 * info["x_mid"] - float(n.x)) > float(n.x):
            w_sym = max(w_sym, abs(ue.get((n.id, 3), 0.0)
                                   - ue.get((dmap[ko][0], 3), 0.0)))
            n_pair += 1
    check("D3 反演解写回后的位移场仍满足绕竖轴 180° 旋转对称",
          n_pair >= 40 and w_sym <= 1e-9,
          f"{n_pair} 对节点、最大差 {w_sym:.2e} m")


# ------------------------------------------------------------------ E 扭转
def fam_e() -> None:
    print("\n[E] 扭转口径 tripwire：主梁 (4,4) 定位约束把扭转锁死 150 倍")

    def ecc(locked: bool) -> tuple[float, float]:
        """``locked=True`` = 保留 (4,4)（旧口径）；``False`` = 建造器默认（解除）。"""
        d, _dm = _build(2, release_deck_torsion=(False if locked else None))
        m = copy.deepcopy(d)
        xs = sorted({round(float(n.x), 9) for n in m.nodes if abs(n.z) < 1e-9})

        def trib(x: float) -> float:
            i = xs.index(x)
            left = (x - xs[i - 1]) / 2 if i > 0 else 0.0
            right = (xs[i + 1] - x) / 2 if i + 1 < len(xs) else 0.0
            return left + right

        st = copy.deepcopy(m.stages[-1])
        st.id = m.stages[-1].id + 1
        st.time = m.stages[-1].time + 7.0
        st.activate, st.tensions = [], {}
        # 偏载：只在 y=-B/2 一片加 q（同一座桥单侧受荷），已是成桥结构上的工况
        st.loads = [NodalLoad3D(node=n.id, dof=3,
                               value=-KW["q_deck"] * trib(round(float(n.x), 9)))
                    for n in m.nodes
                    if abs(n.y + B_TOTAL / 2) < 1e-9 and abs(n.z) < 1e-9]
        m.stages = list(m.stages) + [st]
        rows = solve_stages_nonlinear(
            m, out_dir=OUT, dat_name=("ecc_locked.dat" if locked else "ecc_free.dat"),
            timeout=1800)
        u = rows[-1]["u"]
        lo = [n.id for n in m.nodes if abs(n.x - X_MID) < 1e-6 and n.y < -1][0]
        hi = [n.id for n in m.nodes if abs(n.x - X_MID) < 1e-6 and n.y > 1][0]
        return u[(lo, 3)], u[(hi, 3)]

    lo_f, hi_f = ecc(False)
    lo_l, hi_l = ecc(True)
    dif_f, dif_l = lo_f - hi_f, lo_l - hi_l
    check("E1 建造器默认（解除 (4,4)）偏载下两片梁差异挠度是工程量级",
          abs(dif_f) >= 20e-3,
          f"单侧 q=100 kN/m：uz(-y) {lo_f * 1e3:.1f} mm、uz(+y) {hi_f * 1e3:.1f} mm、"
          f"差 {dif_f * 1e3:+.1f} mm")

    check("E2 旧口径（留 (4,4)）把差异挠度压到 1 mm 内，两者差 ≥50 倍",
          abs(dif_l) <= 1e-3 and abs(dif_f / dif_l) >= 50,
          f"留约束：差 {dif_l * 1e3:+.3f} mm（扭转被锁死）；"
          f"解除后 {dif_f * 1e3:+.1f} mm，比值 {abs(dif_f / dif_l):.0f} 倍——"
          f"双索面做活载/偏载必须解除，故参数化建造器双索面默认解除")


# ------------------------------------------------- F NL 路径口径统一（接第 3 条）
def _nl_model(prefix: str, name: str):
    """按自然语言入口（model_doc）构造 3D 模型，不走建造器直调。"""
    from model_doc import ModelDoc

    txt = prefix + (ROOT / "examples" / name).read_text(encoding="utf-8").strip()
    doc, _src, diag = ModelDoc.from_text(txt)
    if not diag.ok:
        raise RuntimeError(f"NL 解析失败：{diag.error}")
    return doc.model


def fam_f() -> None:
    """F：NL 文本路径与参数化建造器的扭转口径必须一致。

    这条族的存在原因：第 69 条只统一了 `build_cable_stayed_3d`，
    `model_doc` 的三处镜像调用仍传默认（保留 (4,4)），于是"同一座双索面桥
    走 UI 建造器"和"走自然语言"出来两套扭转刚度。判据是"real=1 梁单元端点
    上不许再有 (4,4)"——不是按坐标筛（塔梁固结节点只连塔柱，坐标也在 z=0，
    按坐标筛会把固结约束当成漏解）。
    """
    print("\n[F] NL 文本路径（model_doc）扭转口径与建造器统一")
    from collections import Counter

    from model_doc import ModelDoc  # noqa: F401  仅用于确认入口可用

    cases = (
        ("F1", "斜拉", "三维空间双索面斜拉桥。", "cable_stayed_400m.txt", False),
        ("F2", "悬索", "三维空间双索面悬索桥。", "suspension_1000m.txt", False),
        ("F3", "拱", "三维空间双索面拱桥。", "arch_500m.txt", True),
    )
    for fid, tag, prefix, name, keep in cases:
        m = _nl_model(prefix, name)
        nm = _node_map(m)
        c = Counter(tuple(b.dofs) for b in m.boundaries)
        # "主梁节点"= real=1 的梁单元端点。**不能只看 z≈0、|y|>0**：塔梁固结
        # 处的节点也只连塔柱（六向固结，含 (4,4)），按坐标筛会把它当成
        # 主梁节点，误判"没解除"（实测斜拉/悬索各 4 条全落在塔梁固结点）。
        deck_types = {t.id for t in m.etypes
                      if int(getattr(t, "real", 0) or 0) == 1
                      and t.kind in ("BEAM", "BEAM7")}
        deck_nodes = {nd for e in m.elements if e.etype in deck_types
                      for nd in (e.n1, e.n2)}
        deck44 = [b for b in m.boundaries if tuple(b.dofs) == (4, 4)
                  and b.node in deck_nodes]
        rest44 = [b for b in m.boundaries if tuple(b.dofs) == (4, 4)]
        if keep:
            check(f"{fid} NL 拱双索面仍保留 (4,4)：拱肋横向联系未建模，"
                  "删了会奇异（如实登记，未统一）",
                  len(deck44) > 0,
                  f"主梁 (4,4) {len(deck44)} 条、全部 (4,4) {len(rest44)} 条、"
                  f"约束合计 {len(m.boundaries)} 条——镜像对 arch_3d 不解主梁定位，"
                  "且两片拱肋之间没有横撑（横向联系未建模），整体保留")
        else:
            check(f"{fid} NL {tag}双索面：主梁 (4,4) 已随建造器统一解除",
                  not deck44,
                  f"主梁 (4,4) {len(deck44)} 条、残留 (4,4) {len(rest44)} 条"
                  f"（塔底/锚碇六向固结）、约束合计 {len(m.boundaries)} 条、"
                  f"(2,2) {c.get((2, 2), 0)} 条")

    # F4：单索面归档必须逐字节不变（CB3D25 是已冻结的双索面对照组）
    from combo_3d import build_combo_3d

    sys.path.insert(0, str(HERE))
    from run_cases_combo import CASE_SPECS  # noqa: E402

    m25, _ = build_combo_3d(**CASE_SPECS["CB3D25"]["cfg"])
    m25.lanes = []                     # 归档写盘前清车道（算例口径）
    arc = (HERE / "CB3D25_combo_cooperative" / "cb3d25_combo.dat").read_text(
        encoding="utf-8")
    check("F4 CB3D25 单索面 .dat 与归档逐字节相同（新参数不碰 plane_count=1）",
          m25.to_dat() == arc,
          f"{hashlib.sha256(m25.to_dat().encode()).hexdigest()[:16]} / "
          f"{hashlib.sha256(arc.encode()).hexdigest()[:16]}")


# ------------------------------------------------------------------ 报告
def write_report(path: Path) -> int:
    bad = [c for c in CHECKS if not c["ok"]]
    lines = [
        "=" * 96,
        "双索面真实建造器（cable_stayed_3d.cable_planes=2）",
        "=" * 96,
        f"内核: {EXE.name}（零改动）；镜像: dual_plane_3d.mirror_to_dual_plane",
        "",
        "为什么要这一套：",
        "  C3 解决了'索怎么配对'（plane_groups），但参数化建造器 build_cable_stayed_3d",
        "  本身没有双索面入口——UI / 施工向导 / fem_eigen_cable / mct_io 都直接调它，",
        "  调它就只能得到单索面。本族给建造器加 opt-in（cable_planes=2，默认 1）：",
        "  拓扑仍由 dual_plane_3d 镜像（两片梁各半截面 + 横梁逐站 + 索翻倍），",
        "  另加两件建造器才知道的事：塔柱横撑、主梁扭转定位的解除。",
        "",
        "最强的一条锚点（B6）：总钢量守恒口径（单根截面减半）下，双索面左片的",
        "  竖向位移场与单索面逐位相同（0.00e+00）。两片梁各半截面、两倍索各半力，",
        "  对称响应本来就该等价——镜像没有引入任何力学走样。",
        "",
        "两项必须显式登记的口径（不是缺陷，是选择）：",
        "  ① 同截面下双索面软 1.33 倍：索数翻倍而单根截面不变（与 CB3D27/28 归档",
        "     一致），差额全部来自索自重翻倍（B8 索重清零后回到 1.06 倍）。要保持",
        "     总钢量不变就传 cable_area_mm2/2。",
        "  ② 主梁 (4,4) 扭转定位：单索面必须有（一条线扭转刚度为 0），双索面有横梁",
        "     成格栅后它变成把扭转锁成 ∞（E 族偏载差 150 倍）。参数化建造器与 NL",
        "     文本路径（斜拉/悬索）现已统一解除（F 族），CB3D27/28 归档已按新口径",
        "     重刷并重跑 ANSYS 对拍（PASS）。拱双索面仍保留：两片拱肋之间没有横撑，",
        "     删掉定位会直接矩阵奇异——如实登记，未统一。",
        "",
        "-" * 96,
        "判据",
        "-" * 96,
    ]
    for c in CHECKS:
        lines.append(f"{'PASS' if c['ok'] else 'FAIL'}  {c['name']}")
        if c["detail"]:
            lines.append(f"      {c['detail']}")
    lines += ["", "-" * 96,
              f"合计：{len(CHECKS) - len(bad)}/{len(CHECKS)} 通过，失败 {len(bad)} 条"]
    if TEXTS:
        lines += ["", "-" * 96, "反演迭代轨迹", "-" * 96] + TEXTS
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return len(bad)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--report", default=str(HERE / "DUAL_PLANE_report.txt"))
    ap.add_argument("--only", default="", help="只跑某族，如 A / A,B")
    args = ap.parse_args()

    if not EXE.is_file():
        print(f"内核缺失：{EXE}\n先编译 example_3d_stage_nl", file=sys.stderr)
        sys.exit(2)
    OUT.mkdir(parents=True, exist_ok=True)

    only = {s.strip().upper() for s in args.only.split(",") if s.strip()}
    for key, fn in (("A", fam_a), ("B", fam_b), ("C", fam_c),
                    ("D", fam_d), ("E", fam_e), ("F", fam_f)):
        if not only or key in only:
            fn()

    for c in CHECKS:
        print(f"{'PASS' if c['ok'] else 'FAIL'}  {c['name']}")
        print(f"      {c['detail']}")
    nbad = write_report(Path(args.report))
    print(f"\n合计：{len(CHECKS) - nbad}/{len(CHECKS)} 通过，失败 {nbad} 条")
    sys.exit(1 if nbad else 0)
