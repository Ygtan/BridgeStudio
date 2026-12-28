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

第 71 条再加两件事（G/H 族，同样是 opt-in、默认逐字节不变）：

5. **横梁截面必须能按真实梁高/间距标定**：旧口径把横梁写成「主梁半截面」
   （斜拉算例里是 4.23 m² 的混凝土箱），真实横梁是 0.6×2.0 m、A≈0.066 m²
   的独立小箱。`cross_box` 给截面、`cross_spacing` 折算等效根数；实测只改
   扭转（偏载差 2.09 倍）、不改竖向（平均挠度差 0.1%）。
6. **拱桥双索面必须有横向联系**：`rib_braces` 在建好的拱肋节点上每站加一道
   横撑（独立小箱截面、自重写进激活阶段），有它才允许删 `(2,2)` 平面外定位、
   解除主梁 `(4,4)`——F3 那条「拱桥仍保留」的登记项由此关闭。

判据分族
--------
A 契约与几何：默认哈希不变；节点/单元/索数；y=±B/2；横梁；横撑标高与激活
  阶段；阶段激活完备（每单元恰好一次）；约束口径；派生量
B 静力等价与对称：全阶段 Newton 收敛、成桥态调索达标；180°/y 镜像对称；
  索力对称；总钢量守恒等价；同截面软化归因；中间阶段调索如实记录
C 分组：96 索 → 24 个 4 元组，0 partial；几何偏差全 0
D 反演闭环：小双索面（32 索 → 8 组）真反演，组内 L0 逐位相同、解场对称
E 扭转口径 tripwire：解除/不解除 (4,4) 的偏载差异挠度，差 150 倍
F NL 路径（model_doc）三族统一：斜拉/悬索/拱双索面主梁 (4,4) 全部解除
G 横梁截面标定（第 71 条）：cross_box 真实箱形截面 / cross_spacing 折算等效
  根数；只改扭转不改竖向（偏载差 2.09 倍、平均挠度差 0.1%）；非法参数硬拦
H 拱桥横向联系（第 71 条）：15 道拱肋横撑（每站一道、独立小箱）、自重写进
  激活阶段、18 阶段收敛、横向风载下两片肋同步（无横撑时 (2,2) 锁死恒 0）
I 塔柱横撑自重（第 72 条）：A·ρ·g·B 六根 11.92 MN 写进激活阶段；沿用塔肢
  同截面时占桥面恒载 33%（不是"可忽略"），tower_strut_box 给真实截面后
  降到 0.12 MN；实测桥面只动 0.08 mm、塔顶 1.2 mm
J 桥面板有效翼缘（第 72 条）：cross_deck 把板并作横梁上翼缘（A/IY/IZ/J 与
  手算一致、IZ 放大 253×），偏载差 93.4 → 75.5 mm（旧口径 44.6 的 1.69 倍）
K 拱肋横撑形式（第 72 条）：交叉斜撑 X（14 节间 × 2 根、斜长 39.4~44.3 m、
  自重 5.92 MN 写进激活阶段）、18 阶段收敛、镜像 0；K 撑明确拒绝并说明理由
L 界面参数面板（第 73 条）：三族「索面」开关 + 双索面展开塔柱横梁/横梁截面/
  桥面板翼缘；面板默认值写回 params 后 .dat 逐字节不变；分项输入与四元组等价；
  NL 与建造器的默认塔柱横梁口径统一（都是 3 道等分含塔顶，此前 NL 不加）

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
from arch_3d import build_arch_3d                               # noqa: E402
from dual_plane_3d import mirror_to_dual_plane                  # noqa: E402
from env_config import ENV                                      # noqa: E402
from fem_eigen_stage_nl import solve_stages_nonlinear           # noqa: E402
from model_spec_3d import NodalLoad3D      # noqa: E402
from unstressed_inverse_3d import (                             # noqa: E402
    Target, plane_groups, solve_inverse, trace_text,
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


def _box_props(b: float, h: float, tf: float, tw: float) -> tuple[float, float, float]:
    """箱形截面 (A, IY 强轴, IZ 弱轴) 解析值，供 cross_box 核对。"""
    hw = h - 2.0 * tf
    A = 2.0 * b * tf + 2.0 * hw * tw
    IY = (2.0 * (b * tf ** 3 / 12.0 + b * tf * ((h - tf) / 2.0) ** 2)
          + 2.0 * (tw * hw ** 3 / 12.0))
    IZ = (tf * b ** 3 / 6.0 + hw * tw ** 3 / 6.0
          + 0.5 * hw * tw * (b - tw) ** 2)
    return A, IY, IZ


def _with_ecc_stage(m, q: float):
    """复制模型并在成桥态之后追加一个单侧偏载阶段（只加 y 较小的一片）。

    与 E 族同一荷载口径：节点力按所在梁段的受荷宽度（trib）分配，
    成桥结构上一次加载。
    """
    mm = copy.deepcopy(m)
    deck = [n for n in mm.nodes if abs(n.z) < 1e-9]
    ys = sorted({round(float(n.y), 9) for n in deck})
    y_load = ys[0]
    xs = sorted({round(float(n.x), 9) for n in deck
                 if abs(float(n.y) - y_load) < 1e-9})
    st = copy.deepcopy(mm.stages[-1])
    st.id = mm.stages[-1].id + 1
    st.time = mm.stages[-1].time + 7.0
    st.activate, st.tensions = [], {}
    loads = []
    for n in deck:
        if abs(float(n.y) - y_load) > 1e-9:
            continue
        x = round(float(n.x), 9)
        i = xs.index(x)
        left = (x - xs[i - 1]) / 2.0 if i > 0 else 0.0
        right = (xs[i + 1] - x) / 2.0 if i + 1 < len(xs) else 0.0
        loads.append(NodalLoad3D(node=n.id, dof=3, value=-q * (left + right)))
    st.loads = loads
    mm.stages = list(mm.stages) + [st]
    return mm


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
    # 第 73 条：横撑从「高度比 (0.5,0.75,1.0)」改为「按塔节点等分取 n 道」。
    # 原因是 NL 路径的塔分段数由建造器决定（斜拉 12 层），写死高度比会在
    # `tp` 不同的塔上落到**没有节点**的标高；`tower_strut_count=3` 永远命中，
    # 且"塔柱横梁 3 道"本来就是设计语言。此处判据改为"3 道、等分、含塔顶"。
    check("A4 塔柱横撑：两肢同 x 同 z 互联，按塔节点等分取 3 道（含塔顶）",
          ok_strut and len(zt) == 3
          and abs(zt[-1] - h_max) < 1e-6
          and all(abs(z - h_max * (k + 1) / 3) < 1e-6
                  for k, z in enumerate(zt)),
          f"{len(struts)} 根，标高 {zt}（塔高 {h_max:g} = 等分 3 道），"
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
    # 这条锚点验的是「镜像不引入走样」，与塔柱横撑无关：横撑是镜像后**新加**
    # 的结构件（单索面根本没有），自重一进来就不再逐位可比（实测差 1.2e-3 m）。
    # 故这里显式关掉横撑自重，只留"两片梁各半截面 + 两倍索各半力"这一个变量。
    d2, dm2 = _build(2, cable_area_mm2=3000.0, strut_self_weight=False)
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
          # 阈值不绑死在某个具体建模上：横撑标高（第 73 条由高度比改为按节点
          # 等分）会改变施工过程的内力路径，未达标阶段从 2 个变 4 个——
          # 性质不变（都是"该阶段那根索还没张拉到目标"，成桥由末阶段闭环），
          # 所以判据是"不超过总阶段数一半、且末阶段收敛"，并把每一个列出来。
          len(fails) <= max(2, len(r2) // 2) and r2[-1]["converged"],
          f"双索面未达标阶段 {fails}（共 {len(r2)} 阶段）、单索面 {f1}；"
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
        # 偏载：只在 y=-B/2 一片加 q（同一座桥单侧受荷），已是成桥结构上的工况
        m = _with_ecc_stage(d, KW["q_deck"])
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

    第 71 条把拱桥也并进来：`_build_arch_3d` 现在带拱肋横撑（`rib_braces`），
    两片拱肋之间有横向联系，F3 从"仍保留 (4,4) 的登记项"变成与斜拉/悬索
    同一口径：主梁 (4,4) 与拱肋平面外 (2,2) 全部解除。
    """
    print("\n[F] NL 文本路径（model_doc）扭转口径与建造器统一")
    from collections import Counter

    from model_doc import ModelDoc  # noqa: F401  仅用于确认入口可用

    cases = (
        ("F1", "斜拉", "三维空间双索面斜拉桥。", "cable_stayed_400m.txt", False),
        ("F2", "悬索", "三维空间双索面悬索桥。", "suspension_1000m.txt", False),
        ("F3", "拱", "三维空间双索面拱桥。", "arch_500m.txt", True),
    )
    for fid, tag, prefix, name, braced in cases:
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
        if braced:
            # 拱桥双索面自第 71 条起带拱肋横撑：横撑单元两端在 y=±B/2、同 x、
            # z>0（不是主梁节点、也不是吊杆）。有了横撑，平面外 (2,2) 定位与
            # 主梁 (4,4) 扭转定位都应该解除——这正是 F3 从"登记项"变成
            # "已统一"的判据。
            rib_brace = [e for e in m.elements
                         if abs(nm[e.n1].x - nm[e.n2].x) < 1e-9
                         and abs(nm[e.n1].y + nm[e.n2].y) < 1e-9
                         and nm[e.n1].z > 1e-6
                         and abs(nm[e.n1].y - nm[e.n2].y) > 1e-6]
            check(f"{fid} NL {tag}双索面：拱肋横撑已建、平面外 (2,2) 与主梁 "
                  "(4,4) 全部解除（口径三族统一）",
                  bool(rib_brace) and not deck44 and not rest44
                  and c.get((2, 2), 0) == 0,
                  f"拱肋横撑 {len(rib_brace)} 根（两端 y=±B/2、同 x、z>0）、"
                  f"主梁 (4,4) {len(deck44)} 条、残留 (4,4) {len(rest44)} 条、"
                  f"(2,2) {c.get((2, 2), 0)} 条、约束合计 {len(m.boundaries)} 条")
        else:
            check(f"{fid} NL {tag}双索面：主梁 (4,4) 已随建造器统一解除",
                  not deck44,
                  f"主梁 (4,4) {len(deck44)} 条、残留 (4,4) {len(rest44)} 条"
                  f"（塔底/锚碇六向固结）、约束合计 {len(m.boundaries)} 条、"
                  f"(2,2) {c.get((2, 2), 0)} 条")

    # F4：单索面归档必须逐字节不变（CB3D25 是已冻结的双索面对照组）
    from combo_3d import build_combo_3d

    sys.path.insert(0, str(HERE))
    sys.path.insert(0, str(ROOT / "scripts" / "verify"))  # verify_* 已迁入 scripts/verify（2026-12-28）
    from run_cases_combo import CASE_SPECS  # noqa: E402

    m25, _ = build_combo_3d(**CASE_SPECS["CB3D25"]["cfg"])
    m25.lanes = []                     # 归档写盘前清车道（算例口径）
    arc = (HERE / "CB3D25_combo_cooperative" / "cb3d25_combo.dat").read_text(
        encoding="utf-8")
    check("F4 CB3D25 单索面 .dat 与归档逐字节相同（新参数不碰 plane_count=1）",
          m25.to_dat() == arc,
          f"{hashlib.sha256(m25.to_dat().encode()).hexdigest()[:16]} / "
          f"{hashlib.sha256(arc.encode()).hexdigest()[:16]}")


# ------------------------------------------------- G 横梁截面标定（第 71 条）
CROSS_BOX = (0.6, 2.0, 0.016, 0.012)     # 真实横梁：宽 0.6 m、高 2.0 m、板 16/12 mm
ARCH_B = 24.0                            # 拱桥两片拱肋的横向间距（桥面全宽）


def _arch_dual(tag: str, **kw):
    """拱桥镜像（带缓存）：``build_arch_3d`` → ``mirror_to_dual_plane``。"""
    key = "arch:" + tag
    if key not in _CACHE:
        base, binfo = build_arch_3d()
        _CACHE[key] = mirror_to_dual_plane(
            base, binfo, B=ARCH_B, kind="arch_3d", half_real_ids=(1,), **kw)
    return _CACHE[key]


def fam_g() -> None:
    print("\n[G] 横梁截面按真实梁高/间距标定（cross_box / cross_spacing）")
    b, h, tf, tw = CROSS_BOX
    A, IY, IZ = _box_props(b, h, tf, tw)

    d1, i1 = _build(2, cross_box=CROSS_BOX)
    d0, i0 = _build(2)
    check("G1 cross_box 生效：横梁实常数 = 真实箱形截面解析值（A/IY/IZ），"
          "与旧口径「主梁半截面」差一个量级",
          abs(i1["cross_A"] - A) <= 1e-12 and abs(i1["cross_IY"] - IY) <= 1e-12
          and abs(i1["cross_IZ"] - IZ) <= 1e-12
          and i1["cross_real_id"] != 1 and i1["cross_lump"] == 1.0
          and i0["cross_A"] / i1["cross_A"] >= 10.0,
          f"真实横梁 {b}×{h} m、板 {tf * 1e3:.0f}/{tw * 1e3:.0f} mm → "
          f"A {i1['cross_A']:.5f} m²、IY {i1['cross_IY']:.5f}、IZ {i1['cross_IZ']:.5f}；"
          f"旧口径 A {i0['cross_A']:.4f} m²（{i0['cross_A'] / i1['cross_A']:.1f} 倍）")

    d2, i2 = _build(2, cross_box=CROSS_BOX, cross_spacing=3.0)
    xs = sorted({round(float(n.x), 9) for n in d2.nodes
                 if abs(n.z) < 1e-9 and n.y < -1})
    gaps = sorted(x2 - x1 for x1, x2 in zip(xs, xs[1:]))
    panel = gaps[len(gaps) // 2]
    lump = panel / 3.0
    check("G2 cross_spacing 按「模型横梁间距 / 真实间距」折算等效根数，"
          "截面各项线性放大",
          abs(i2["cross_med_panel"] - panel) <= 1e-9
          and abs(i2["cross_lump"] - lump) <= 1e-9
          and abs(i2["cross_A"] - A * lump) <= 1e-12
          and abs(i2["cross_IY"] - IY * lump) <= 1e-12,
          f"模型横梁间距（中位）{panel:.3f} m ÷ 真实 3.0 m = {lump:.3f} 根/道；"
          f"A {i2['cross_A']:.5f} m² = {A:.5f}×{lump:.3f}")

    def pair(model, u):
        lo = [n.id for n in model.nodes if abs(n.x - X_MID) < 1e-6 and n.y < -1][0]
        hi = [n.id for n in model.nodes if abs(n.x - X_MID) < 1e-6 and n.y > 1][0]
        return u[(lo, 3)], u[(hi, 3)]

    u_h = _solve("g_half", _with_ecc_stage(d0, KW["q_deck"]), "g_half.dat")[-1]["u"]
    u_b = _solve("g_box", _with_ecc_stage(d1, KW["q_deck"]), "g_box.dat")[-1]["u"]
    lo0, hi0 = pair(d0, u_h)
    lo1, hi1 = pair(d1, u_b)
    dif0, dif1 = lo0 - hi0, lo1 - hi1
    check("G3 横梁截面只改扭转、不改竖向：偏载差异挠度放大 ≥1.5 倍，"
          "平均挠度差 ≤1%（结构总刚度由主梁决定）",
          abs(dif1 / dif0) >= 1.5
          and abs((lo1 + hi1) / (lo0 + hi0) - 1.0) <= 0.01,
          f"单侧 q=100 kN/m 偏载差：半截面 {dif0 * 1e3:+.1f} mm → 真实截面 "
          f"{dif1 * 1e3:+.1f} mm（{abs(dif1 / dif0):.2f} 倍）；平均挠度 "
          f"{(lo0 + hi0) / 2 * 1e3:.1f} → {(lo1 + hi1) / 2 * 1e3:.1f} mm")

    def err(fn) -> str:
        try:
            fn()
        except ValueError as e:
            return str(e)
        return ""

    e1 = err(lambda: _build(2, cross_spacing=3.0))
    e2 = err(lambda: _build(2, cross_box=(0.6, 0.2, 0.15, 0.012)))
    e3 = err(lambda: _build(2, cross_box=(0.6, 2.0, 0.016)))
    e4 = err(lambda: _build(2, cross_box=CROSS_BOX, cross_spacing=-1.0))
    check("G4 非法截面/间距一律硬拦（中文说明，不静默回落旧口径）",
          "cross_box" in e1 and "高度" in e2 and "四个" in e3 and "正数" in e4,
          f"缺 cross_box→「{e1[:26]}…」；翼缘超厚→「{e2[:26]}…」；"
          f"非四元→「{e3[:26]}…」；负间距→「{e4[:22]}…」")


# ------------------------------------------------- H 拱桥横向联系（第 71 条）
def fam_h() -> None:
    print("\n[H] 拱桥双索面横向联系：拱肋横撑 + 平面外定位解除")
    A_brace = _box_props(*CROSS_BOX)[0]

    mb, ib = _arch_dual("nobr", rib_braces=False)
    m, info = _arch_dual("br", rib_braces=True, rib_brace_box=CROSS_BOX,
                         release_deck_torsion=True)
    nm, em = _node_map(m), _elem_map(m)
    br = list(info["rib_brace_ids"])
    rib_ids = list(info["arch_node_ids"])
    off = int(info["node_offset"])

    ok_geo = all(
        abs(nm[em[e].n1].x - nm[em[e].n2].x) < 1e-9
        and abs(nm[em[e].n1].y + nm[em[e].n2].y) < 1e-9
        and abs(abs(nm[em[e].n1].y) - ARCH_B / 2) < 1e-9
        and nm[em[e].n1].z > 1e-6
        for e in br)
    st_at = {int(info["rib_brace_stations"][i]): br[i] for i in range(len(br))}
    ok_less = set(st_at) == set(rib_ids[1:-1]) and len(br) == len(rib_ids) - 2
    ok_type = all(em[e].etype == info["rib_brace_etype_id"] for e in br)
    check("H1 拓扑：每个拱肋节点一道横撑（跳过两端拱脚），两端 y=±B/2、同 x、"
          "z>0，用独立的小箱截面而不是等强拱肋截面",
          ok_geo and ok_less and ok_type
          and abs(info["rib_brace_A"] - A_brace) <= 1e-12
          and info["rib_brace_A"] < 0.2 * min(r.A for r in m.reals if r.id == 2),
          f"{len(br)} 根（拱肋节点 {len(rib_ids)} 个，跳过 2 个拱脚）、"
          f"标高 {len({round(nm[em[e].n1].z, 6) for e in br})} 种、"
          f"横撑 A {info['rib_brace_A']:.5f} m²（拱肋 {min(r.A for r in m.reals if r.id == 2):.4f} m²）")

    # ---- 阶段归属：两端都装好才成撑；每单元恰好激活一次 ----
    seen: dict[int, int] = {}
    for st in m.stages:
        for e in st.activate:
            seen[e] = seen.get(e, 0) + 1
    dup = [e for e, c in seen.items() if c > 1]
    miss = [e.id for e in m.elements if e.id not in seen]
    first_stage_of_node: dict[int, int] = {}
    stage_of: dict[int, int] = {}
    for st in m.stages:
        for e in st.activate:
            stage_of[e] = st.id
            for nd in (em[e].n1, em[e].n2):
                first_stage_of_node.setdefault(nd, st.id)
    bad_st = [e for e in br
              if stage_of.get(e) != max(first_stage_of_node.get(em[e].n1, 0),
                                        first_stage_of_node.get(em[e].n2, 0))]
    check("H2 阶段：横撑在其两端拱肋都就位的那一阶段激活；全模型每单元恰好"
          "激活一次（无重复、无遗漏）",
          not dup and not miss and not bad_st,
          f"激活 {len(seen)}/{len(m.elements)}、重复 {len(dup)}、遗漏 {len(miss)}、"
          f"阶段错位 {len(bad_st)}、横撑分布 "
          f"{ {k: len(v) for k, v in sorted(info['rib_brace_by_stage'].items())} }")

    # ---- 自重：按 A·ρ·g·B 写进激活阶段（与无横撑模型逐阶段比差）----
    w_one = A_brace * 7850.0 * 9.81 * ARCH_B
    diff_total = 0.0
    bad_key = []
    for s1, s2 in zip(m.stages, mb.stages):
        a: dict[tuple[int, int], float] = {}
        b2: dict[tuple[int, int], float] = {}
        for ld in s1.loads:
            a[(ld.node, ld.dof)] = a.get((ld.node, ld.dof), 0.0) + ld.value
        for ld in s2.loads:
            b2[(ld.node, ld.dof)] = b2.get((ld.node, ld.dof), 0.0) + ld.value
        for k in set(a) | set(b2):
            dv = a.get(k, 0.0) - b2.get(k, 0.0)
            if abs(dv) < 1e-9:
                continue
            if k[1] != 3:
                bad_key.append(k)
            diff_total += dv
    check("H3 横撑自重按 A·ρ·g·B 以竖向节点力写进各自激活阶段（与无横撑模型"
          "逐阶段比差、只差竖向、总量等于 n 根自重）",
          len(m.stages) == len(mb.stages) and not bad_key
          and abs(diff_total + w_one * len(br)) <= 1e-6 * w_one * len(br),
          f"单根 {w_one / 1e3:.1f} kN × {len(br)} 根 = "
          f"{w_one * len(br) / 1e6:.3f} MN；实测差 {diff_total / 1e6:+.3f} MN、"
          f"非竖向差 {len(bad_key)} 条")

    # ---- 静力：全阶段收敛 + 成桥态 y 镜像逐位对称 ----
    rows = _solve("h_sym", m, "arch_br_sym.dat")
    nconv = sum(1 for r in rows if r.get("converged"))
    u = rows[-1]["u"]
    dmap: dict[tuple[float, float, float], int] = {}
    for n in m.nodes:
        dmap.setdefault((round(n.x, 6), round(n.y, 6), round(n.z, 6)), n.id)
    n_pair, w_mir = 0, 0.0
    for n in m.nodes:
        if n.y > -1e-9:
            continue
        k = (round(n.x, 6), round(-n.y, 6), round(n.z, 6))
        if k in dmap:
            n_pair += 1
            w_mir = max(w_mir, abs(u.get((n.id, 3), 0.0) - u.get((dmap[k], 3), 0.0)))
    check("H4 48 m 级双索面拱（72 节点/150 单元/18 阶段）全阶段 Newton 收敛，"
          "成桥态竖向位移 y 镜像逐位相等",
          nconv == len(rows) and n_pair >= 30 and w_mir <= 1e-9,
          f"Newton {nconv}/{len(rows)}、镜像 {n_pair} 对节点、最大差 {w_mir:.2e} m")

    # ---- 横向风载：横撑把一侧的风载摊到两片肋（无横撑时 (2,2) 直接锁死）----
    def lateral(model, tag: str):
        mm = copy.deepcopy(model)
        st = copy.deepcopy(mm.stages[-1])
        st.id = mm.stages[-1].id + 1
        st.activate, st.tensions = [], {}
        st.loads = [NodalLoad3D(node=i, dof=2, value=20e3) for i in rib_ids]
        mm.stages = list(mm.stages) + [st]
        rr = _solve(tag, mm, tag + ".dat")
        return rr[-1]["u"], rr[-1].get("beams", {})

    ub, bb = lateral(m, "h_lat_br")
    u0, _b0 = lateral(mb, "h_lat_nobr")
    mid = rib_ids[len(rib_ids) // 2]
    dl, dr = ub.get((mid, 2), 0.0), ub.get((mid + off, 2), 0.0)
    d0l, d0r = u0.get((mid, 2), 0.0), u0.get((mid + off, 2), 0.0)
    Ns = [abs(bb[e][1]["N"]) for e in br if e in bb]
    check("H5 横向风载（单侧 20 kN/节点）：带横撑时两片肋跨中横向位移同步"
          "（差 ≤5%）且非零、横撑有轴力；无横撑时 (2,2) 把两片肋都锁死（恒 0）",
          dl > 20e-3 and abs(dl - dr) <= 0.05 * abs(dl)
          and bool(Ns) and max(Ns) >= 1e3
          and abs(d0l) <= 1e-12 and abs(d0r) <= 1e-12,
          f"带横撑 uy(-y) {dl * 1e3:.1f} mm / uy(+y) {dr * 1e3:.1f} mm"
          f"（差 {abs(dl - dr) / abs(dl) * 100:.1f}%）、横撑 |N| max "
          f"{max(Ns) / 1e3:.1f} kN；无横撑 uy {d0l * 1e3:.1f} / {d0r * 1e3:.1f} mm")

    # ---- 零污染：不给横撑时与既有口径完全一致 ----
    from collections import Counter
    cb = Counter(tuple(x.dofs) for x in mb.boundaries)
    base_n = len(build_arch_3d()[0].elements)
    check("H6 不给 rib_braces 时与既有口径逐项一致：保留 (2,2)/(4,4) 定位、"
          "无横撑单元、单元数 = 2×单索面 + 横梁",
          not ib["rib_brace_ids"] and cb.get((2, 2), 0) == 30
          and cb.get((4, 4), 0) == 34
          and len(mb.elements) == 2 * base_n + len(ib["cross_beam_ids"]),
          f"(2,2) {cb.get((2, 2), 0)} 条、(4,4) {cb.get((4, 4), 0)} 条、"
          f"单元 {len(mb.elements)} = 2×{base_n}+{len(ib['cross_beam_ids'])}")


# ------------------------------------------------- I 塔柱横撑自重（第 72 条）
STRUT_BOX = (0.8, 1.2, 0.020, 0.016)      # 真实塔柱横撑：远小于塔肢（3×4.5 m）


def _dens_of(model, etype_id: int) -> float:
    et = next(t for t in model.etypes if t.id == etype_id)
    mat = next((m for m in model.materials if m.id == et.mat), None)
    return float(getattr(mat, "dens", 0.0)) if mat is not None else 0.0


def _stage_load_diff(m1, m2) -> tuple[float, list[tuple]]:
    """两模型逐阶段节点荷载之差：返回 (合计 N, 非竖向的键清单)。"""
    total, bad = 0.0, []
    for s1, s2 in zip(m1.stages, m2.stages):
        a: dict[tuple[int, int], float] = {}
        b: dict[tuple[int, int], float] = {}
        for ld in s1.loads:
            a[(ld.node, ld.dof)] = a.get((ld.node, ld.dof), 0.0) + ld.value
        for ld in s2.loads:
            b[(ld.node, ld.dof)] = b.get((ld.node, ld.dof), 0.0) + ld.value
        for k in set(a) | set(b):
            dv = a.get(k, 0.0) - b.get(k, 0.0)
            if abs(dv) < 1e-9:
                continue
            total += dv
            if k[1] != 3:
                bad.append(k)
    return total, bad


def fam_i() -> None:
    print("\n[I] 塔柱横撑自重（A·ρ·g·B）与独立截面")
    m1, i1 = _build(2)
    m0, i0 = _build(2, strut_self_weight=False)
    mn, iN = _build(2, tower_strut_count=0)   # 0 = 不加横撑（第 73 条）
    ids = list(i1["tower_strut_ids"])
    L = float(i1["tower_strut_length"])
    A = float(i1["tower_strut_A"])
    dens = _dens_of(m1, int(i1["tower_strut_etype_id"]) or 2)
    w_one = A * dens * 9.81 * L
    weights = list(i1["tower_strut_weight_N"])
    total, bad = _stage_load_diff(m1, m0)
    check("I1 塔柱横撑自重按 A·ρ·g·B 算、两端各一半写进激活阶段"
          "（只有竖向分量、总量等于 n 根自重）",
          len(ids) == 6 and abs(L - B_TOTAL) <= 1e-9
          and all(abs(w - w_one) <= 1e-6 * w_one for w in weights)
          and abs(total + w_one * len(ids)) <= 1e-6 * w_one * len(ids)
          and not bad,
          f"{len(ids)} 根 × {w_one / 1e6:.3f} MN（A={A:.3f} m²、ρ={dens:.0f}、"
          f"L={L:.1f} m）= {w_one * len(ids) / 1e6:.3f} MN；逐阶段荷载差合计 "
          f"{total / 1e6:+.3f} MN、非竖向差 {len(bad)} 条")

    t2, bad2 = _stage_load_diff(m0, mn)
    check("I2 关掉自重（strut_self_weight=False）只影响荷载、不改变拓扑："
          "单元数 = 无横撑 + 6、逐阶段荷载与无横撑模型逐位相同",
          len(m0.elements) == len(mn.elements) + 6
          and abs(t2) <= 1e-9 and not bad2,
          f"单元 {len(m0.elements)} = {len(mn.elements)} + 6；荷载差 {t2:+.1e} N")

    ms, iS = _build(2, tower_strut_box=STRUT_BOX)
    A_real = _box_props(*STRUT_BOX)[0]
    ws = list(iS["tower_strut_weight_N"])
    dens_s = _dens_of(ms, int(iS["tower_strut_etype_id"]))
    ok_id = (iS["tower_strut_real_id"] > 0 and iS["tower_strut_etype_id"] > 0
             and iS["tower_strut_etype_id"] != i1["tower_strut_etype_id"])
    check("I3 tower_strut_box 给真实横撑截面：A 为箱形解析值、自重按比例下降，"
          "并独立建实常数/单元类型（不再沿用塔肢 6.75 m² 的混凝土柱）",
          abs(iS["tower_strut_A"] - A_real) <= 1e-12 and ok_id
          and abs(ws[0] - A_real * dens_s * 9.81 * L) <= 1e-6
          and iS["tower_strut_total_weight_N"] <= 0.02 * i1["tower_strut_total_weight_N"],
          f"沿用塔肢 A={A:.3f} m² → 合计 {i1['tower_strut_total_weight_N'] / 1e6:.3f} MN"
          f"（= 桥面恒载 {KW['q_deck'] * L_TOT / 1e6:.0f} MN 的 "
          f"{i1['tower_strut_total_weight_N'] / (KW['q_deck'] * L_TOT):.0%}）；"
          f"真实横撑 A={A_real:.4f} m² → 合计 "
          f"{iS['tower_strut_total_weight_N'] / 1e6:.4f} MN")

    u1 = _solve("i_w", m1, "i_w.dat")[-1]["u"]
    u0 = _solve("i_nw", m0, "i_nw.dat")[-1]["u"]
    nm = _node_map(m1)
    deck = set(i1["deck_node_ids"])
    d_deck = max(abs(u1[(i, 3)] - u0[(i, 3)]) for i in deck if (i, 3) in u1)
    top = max((n for n in m1.nodes), key=lambda n: n.z).id
    d_top = abs(u1.get((top, 3), 0.0) - u0.get((top, 3), 0.0))
    d_all = max(abs(u1[k] - u0[k]) for k in u1)
    check("I4 这 11.9 MN 自重的实际影响：桥面几乎不动（≤0.2 mm）、"
          "塔顶被压下 1 mm 级——自重沿塔肢直接进基础，很小一部分经索传到主梁",
          d_deck <= 0.2e-3 and 0.5e-3 <= d_top <= 10e-3 and d_all <= 6e-3,
          f"桥面 uz 最大差 {d_deck * 1e3:.3f} mm、塔顶（z={nm[top].z:.0f} m）"
          f"uz 下压 {d_top * 1e3:.3f} mm、全模型最大分量差 {d_all * 1e3:.3f} mm")


# ------------------------------------------------- J 桥面板有效翼缘（第 72 条）
def fam_j() -> None:
    print("\n[J] 桥面板作横梁上翼缘（cross_deck）")
    tt, bt = 0.25, 3.0
    b, h, tf, tw = CROSS_BOX
    # 独立手算组合截面（不调被测函数）：顶板 bt×tt、底板 b×tf、两道腹板
    hw = h - tf - tt
    a_top, a_bot, a_web = bt * tt, b * tf, 2.0 * hw * tw
    A = a_top + a_bot + a_web
    z_top, z_bot, z_web = h - tt / 2, tf / 2, (tf + h - tt) / 2
    yc = (a_top * z_top + a_bot * z_bot + a_web * z_web) / A
    IY = (a_top * (z_top - yc) ** 2 + bt * tt ** 3 / 12
          + a_bot * (z_bot - yc) ** 2 + b * tf ** 3 / 12
          + a_web * (z_web - yc) ** 2 + 2 * tw * hw ** 3 / 12)
    IZ = (tt * bt ** 3 / 12 + tf * b ** 3 / 12 + hw * tw ** 3 / 6
          + 0.5 * hw * tw * (b - tw) ** 2)
    a0 = (b - tw) * hw
    J = 4 * a0 * a0 / ((bt - tw) / tt + (b - tw) / tf + 2 * hw / tw)

    d0, i0 = _build(2)
    d1, i1 = _build(2, cross_box=CROSS_BOX)
    d2, i2 = _build(2, cross_box=CROSS_BOX, cross_spacing=3.0,
                    cross_deck=(tt, bt))
    lump = float(i2["cross_lump"])
    check("J1 cross_deck 生效：组合截面 A/IY/IZ/J 与手算一致（含板的面内 "
          "tt·bt³/12），形心上移、按折算根数放大",
          abs(i2["cross_A"] - A * lump) <= 1e-10
          and abs(i2["cross_IY"] - IY * lump) <= 1e-10
          and abs(i2["cross_IZ"] - IZ * lump) <= 1e-10
          and abs(i2["cross_J"] - J * lump) <= 1e-10
          and abs(i2["cross_y_c"] - yc) <= 1e-9
          and i2["cross_IY"] / i1["cross_IY"] >= 2.0
          and i2["cross_IZ"] / i1["cross_IZ"] >= 10.0,
          f"裸横梁 IY {i1['cross_IY']:.5f} / IZ {i1['cross_IZ']:.5f} → "
          f"组合 {i2['cross_IY']:.5f} / {i2['cross_IZ']:.5f}（板把它放大 "
          f"{i2['cross_IY'] / i1['cross_IY']:.1f}×/{i2['cross_IZ'] / i1['cross_IZ']:.0f}×）、"
          f"A {i2['cross_A']:.4f} m²（裸 {i1['cross_A']:.4f}）、"
          f"y_c {i2['cross_y_c']:.3f} m")

    def pair(model, u):
        lo = [n.id for n in model.nodes if abs(n.x - X_MID) < 1e-6 and n.y < -1][0]
        hi = [n.id for n in model.nodes if abs(n.x - X_MID) < 1e-6 and n.y > 1][0]
        return u[(lo, 3)], u[(hi, 3)]

    u_o = _solve("g_half", _with_ecc_stage(d0, KW["q_deck"]), "g_half.dat")[-1]["u"]
    u_b = _solve("g_box", _with_ecc_stage(d1, KW["q_deck"]), "g_box.dat")[-1]["u"]
    u_p = _solve("j_plate", _with_ecc_stage(d2, KW["q_deck"]), "j_plate.dat")[-1]["u"]
    lo0, hi0 = pair(d0, u_o)
    lo1, hi1 = pair(d1, u_b)
    lo2, hi2 = pair(d2, u_p)
    dif0, dif1, dif2 = lo0 - hi0, lo1 - hi1, lo2 - hi2
    check("J2 补上桥面板翼缘后偏载差异挠度从「裸横梁」显著回落（≥15%），"
          "但仍比旧口径「主梁半截面」软 1.5~1.9 倍；平均挠度三者差 ≤1%",
          abs(dif2) <= 0.85 * abs(dif1)
          and 1.5 <= abs(dif2 / dif0) <= 1.9
          and abs((lo2 + hi2) / (lo0 + hi0) - 1.0) <= 0.01,
          f"单侧 q=100 kN/m 偏载差：旧口径 {dif0 * 1e3:+.1f} mm、裸横梁 "
          f"{dif1 * 1e3:+.1f}、+板翼缘 {dif2 * 1e3:+.1f} mm"
          f"（{abs(dif2 / dif0):.2f} 倍旧口径、比裸横梁收回 "
          f"{(1 - abs(dif2 / dif1)) * 100:.0f}%）；平均挠度 "
          f"{(lo0 + hi0) / 2 * 1e3:.1f}/{ (lo1 + hi1) / 2 * 1e3:.1f}/"
          f"{(lo2 + hi2) / 2 * 1e3:.1f} mm")

    def err(fn) -> str:
        try:
            fn()
        except ValueError as e:
            return str(e)
        return ""

    e1 = err(lambda: _build(2, cross_deck=(0.25, 3.0)))
    e2 = err(lambda: _build(2, cross_box=CROSS_BOX, cross_deck=(0.25, 0.4)))
    e3 = err(lambda: _build(2, cross_box=CROSS_BOX, cross_spacing=3.0,
                            cross_deck=(0.25, 6.25)))
    e4 = err(lambda: _build(2, cross_box=CROSS_BOX, cross_deck=(0.25,)))
    check("J3 非法 cross_deck 一律硬拦（中文说明，不静默退回裸横梁）",
          "cross_box" in e1 and "小于横梁宽度" in e2
          and "重复计入" in e3 and "两个正数" in e4,
          f"缺 cross_box→「{e1[:22]}…」；bt<b→「{e2[:20]}…」；"
          f"重复计入→「{e3[:20]}…」；非二元→「{e4[:20]}…」")


# ------------------------------------------------- K 拱肋交叉斜撑（第 72 条）
def fam_k() -> None:
    print("\n[K] 拱肋横撑形式：一字撑 / 交叉斜撑（X）")
    mb, ib = _arch_dual("nobr", rib_braces=False)
    m, info = _arch_dual("brX", rib_braces=True, rib_brace_box=CROSS_BOX,
                         rib_brace_form="X", release_deck_torsion=True)
    nm, em = _node_map(m), _elem_map(m)
    off = int(info["node_offset"])
    rib_ids = list(info["arch_node_ids"])
    br = list(info["rib_brace_ids"])
    dg = list(info["rib_brace_diag_ids"])
    A_brace = _box_props(*CROSS_BOX)[0]

    ok_geo = all(
        abs(nm[em[e].n1].y + nm[em[e].n2].y) < 1e-9
        and abs(abs(nm[em[e].n1].y) - ARCH_B / 2) < 1e-9
        and abs(nm[em[e].n1].x - nm[em[e].n2].x) > 1.0
        and abs(nm[em[e].n1].z - nm[em[e].n2].z) > 1e-6
        for e in dg)
    check("K1 交叉斜撑：每相邻两站一对、跨 y=±B/2 且跨两站（x/z 均不同），"
          "数量 = 2×(横撑数-1)，截面与横撑同规格（未给 diag_box 时）",
          len(dg) == 2 * (len(br) - 1) and ok_geo
          and abs(info["rib_brace_diag_A"] - A_brace) <= 1e-12,
          f"{len(br)} 道横撑 + {len(dg)} 根斜撑（{len(br) - 1} 个节间 × 2）；"
          f"斜撑 A {info['rib_brace_diag_A']:.5f} m²、斜长 "
          f"{min(info['rib_brace_diag_lengths']):.2f}~"
          f"{max(info['rib_brace_diag_lengths']):.2f} m")

    seen: dict[int, int] = {}
    first_of_node: dict[int, int] = {}
    stage_of: dict[int, int] = {}
    for st in m.stages:
        for e in st.activate:
            seen[e] = seen.get(e, 0) + 1
            stage_of[e] = st.id
            for nd in (em[e].n1, em[e].n2):
                cur = first_of_node.get(nd)
                if cur is None or st.id < cur:
                    first_of_node[nd] = st.id
    dup = [e for e, c in seen.items() if c > 1]
    miss = [e.id for e in m.elements if e.id not in seen]
    bad_st = [e for e in dg
              if stage_of.get(e) != max(first_of_node.get(em[e].n1, 0),
                                        first_of_node.get(em[e].n2, 0))]
    check("K2 斜撑与横撑分表登记、互不重复激活；斜撑在其两端都就位的阶段激活",
          not dup and not miss and not bad_st,
          f"激活 {len(seen)}/{len(m.elements)}、重复 {len(dup)}、遗漏 {len(miss)}、"
          f"阶段错位 {len(bad_st)}")

    dens = 7850.0
    w_sum = sum(info["rib_brace_diag_lengths"]) * info["rib_brace_diag_A"] * dens * 9.81
    diff_total, bad_key = _stage_load_diff(m, mb)
    w_all = (info["rib_brace_total_weight_N"]
             + info["rib_brace_diag_total_weight_N"])
    check("K3 斜撑自重按斜长 A·ρ·g·L 计入激活阶段（与无横撑模型逐阶段比差、"
          "只差竖向、总量 = 横撑 + 斜撑自重）",
          abs(info["rib_brace_diag_total_weight_N"] - w_sum) <= 1e-6 * w_sum
          and not bad_key
          and abs(diff_total + w_all) <= 1e-6 * w_all,
          f"斜撑合力 {info['rib_brace_diag_total_weight_N'] / 1e6:.3f} MN"
          f"（Σ斜长 × A·ρ·g）、横撑 {info['rib_brace_total_weight_N'] / 1e6:.3f} MN、"
          f"合计 {w_all / 1e6:.3f} MN；实测差 {diff_total / 1e6:+.3f} MN")

    def err(fn) -> str:
        try:
            fn()
        except ValueError as e:
            return str(e)
        return ""

    e1 = err(lambda: _arch_dual("kbad", rib_braces=True, rib_brace_box=CROSS_BOX,
                                rib_brace_form="K"))
    e2 = err(lambda: _arch_dual("kbad2", rib_braces=True, rib_brace_box=CROSS_BOX,
                                rib_brace_form="米字"))
    check("K4 不支持的横撑形式硬拦：K 撑说明「未实现 + 中间节点平面外无刚度」，"
          "其它未知形式列出可选值（不静默按一字撑处理）",
          "K" in e1 and "中间节点" in e1 and "'single'" in e2,
          f"K→「{e1[:26]}…」；未知→「{e2[:26]}…」")

    rows = _solve("k_x", m, "arch_x.dat")
    nconv = sum(1 for r in rows if r.get("converged"))
    u = rows[-1]["u"]
    dmap: dict[tuple[float, float, float], int] = {}
    for n in m.nodes:
        dmap.setdefault((round(n.x, 6), round(n.y, 6), round(n.z, 6)), n.id)
    n_pair, w_mir = 0, 0.0
    for n in m.nodes:
        if n.y > -1e-9:
            continue
        k = (round(n.x, 6), round(-n.y, 6), round(n.z, 6))
        if k in dmap:
            n_pair += 1
            w_mir = max(w_mir, abs(u.get((n.id, 3), 0.0) - u.get((dmap[k], 3), 0.0)))
    check("K5 带交叉斜撑的拱桥双索面（178 单元/18 阶段）全阶段收敛，"
          "成桥态竖向位移 y 镜像逐位相等",
          nconv == len(rows) and n_pair >= 30 and w_mir <= 1e-9,
          f"Newton {nconv}/{len(rows)}、镜像 {n_pair} 对、最大差 {w_mir:.2e} m")


# ------------------------------------------------------------------ L 界面
#: 界面参数面板在「用户什么都没改」时会写回的默认值。这不是随便列的：
#: 每一个都是 `ModelDoc.param_rows()` 现在真的会渲染出来的控件默认值，
#: L2 拿它去建模型、要求 `.dat` 与"没有这些键"逐字节相同。
UI_DEFAULTS = dict(
    cable_planes=1, tower_strut_count=3, strut_self_weight=True,
    tower_strut_b=0.0, tower_strut_h=0.0, tower_strut_tf=0.0, tower_strut_tw=0.0,
    cross_box_b=0.0, cross_box_h=0.0, cross_box_tf=0.0, cross_box_tw=0.0,
    cross_spacing=0.0, cross_deck_tt=0.0, cross_deck_bt=0.0,
    rib_braces=True, rib_brace_form="single", rib_brace_step=1,
    rib_brace_b=0.0, rib_brace_h=0.0, rib_brace_tf=0.0, rib_brace_tw=0.0,
)


def _doc(kind: str, **kw):
    from model_doc import ModelDoc

    d = ModelDoc(kind, dimension="3d")
    d.params.update(kw)
    return d


def fam_l() -> None:
    print("\n[L] 界面参数面板：双索面开关与截面标定可见，默认渲染不改 .dat")

    # ---- L1 面板：单索面只多一个开关，双索面才展开 ----
    n1, n2, extra, keys2 = {}, {}, {}, {}
    for kind in ("cable_stayed", "suspension", "arch"):
        d = _doc(kind)
        n1[kind] = sum(len(r) for r in d.param_rows())
        keys1 = {f["key"] for r in d.param_rows() for f in r}
        d.params["cable_planes"] = 2
        n2[kind] = sum(len(r) for r in d.param_rows())
        keys2[kind] = {f["key"] for r in d.param_rows() for f in r}
        extra[kind] = sorted(keys2[kind] - keys1)
    NEED = {
        "cable_stayed": {"cable_planes", "tower_strut_count", "strut_self_weight",
                         "tower_strut_b", "tower_strut_tw", "cross_box_b",
                         "cross_box_tw", "cross_spacing", "cross_deck_tt",
                         "cross_deck_bt"},
        "suspension": {"cable_planes", "tower_strut_count", "strut_self_weight",
                       "tower_strut_b", "tower_strut_tw", "cross_box_b",
                       "cross_box_tw", "cross_spacing", "cross_deck_tt",
                       "cross_deck_bt"},
        "arch": {"cable_planes", "rib_braces", "rib_brace_form",
                 "rib_brace_step", "rib_brace_b", "rib_brace_tw"},
    }
    check("L1 三族参数面板：单索面只多一个「索面」开关；切到双索面才展开"
          "塔柱横梁/横梁截面/桥面板翼缘（拱桥是横撑形式与截面）",
          all(NEED[k] <= keys2[k] for k in NEED)
          and n2["cable_stayed"] - n1["cable_stayed"] == 13
          and n2["suspension"] - n1["suspension"] == 13
          and n2["arch"] - n1["arch"] == 7,
          f"控件数 单→双：斜拉 {n1['cable_stayed']}→{n2['cable_stayed']}、"
          f"悬索 {n1['suspension']}→{n2['suspension']}、"
          f"拱 {n1['arch']}→{n2['arch']}；新键 "
          f"斜拉 {len(extra['cable_stayed'])} 个、拱 {len(extra['arch'])} 个")

    # ---- L2 默认渲染零污染：把面板默认值全写回 params，.dat 必须逐字节不变 ----
    same, hashes = [], {}
    for kind in ("cable_stayed", "suspension", "arch"):
        a = _doc(kind).model.to_dat()
        b = _doc(kind, **UI_DEFAULTS).model.to_dat()
        hashes[kind] = hashlib.sha256(a.encode()).hexdigest()[:16]
        same.append(a == b)
    check("L2 界面默认值（索面=单、横梁道数=3、截面四项全 0、间距 0）写回 params 后"
          "三族 .dat 与「没有这些键」逐字节相同（零污染）",
          all(same) and hashes["cable_stayed"] == "8a1f870f5e286412",
          "、".join(f"{k} {v}" for k, v in hashes.items())
          + "（斜拉与 A1 的建造器哈希一致）")

    # ---- L3 分项输入与四元组输入等价 ----
    box = (0.6, 2.0, 0.016, 0.012)
    dpart = _doc("cable_stayed", cable_planes=2, cross_box_b=box[0],
                 cross_box_h=box[1], cross_box_tf=box[2], cross_box_tw=box[3],
                 cross_spacing=3.0, cross_deck_tt=0.25, cross_deck_bt=3.0)
    dtup = _doc("cable_stayed", cable_planes=2, cross_box=box, cross_spacing=3.0,
                cross_deck=(0.25, 3.0))
    # `_info` 只在 `model` 建过之后才有值——先取模型，再取派生量。
    dpart.model
    dtup.model
    ipart, itup = dpart._info, dtup._info
    check("L3 界面的分项输入（cross_box_b/_h/_tf/_tw、cross_deck_tt/_bt）与"
          "四元组输入建出的模型逐字节相同",
          dpart.model.to_dat() == dtup.model.to_dat()
          and abs(ipart["cross_A"] - itup["cross_A"]) <= 1e-12
          and abs(ipart["cross_IY"] - itup["cross_IY"]) <= 1e-12,
          f"逐字节相同={dpart.model.to_dat() == dtup.model.to_dat()}；"
          f"A {ipart['cross_A']:.6f}（元组 {itup['cross_A']:.6f}）、"
          f"IY {ipart['cross_IY']:.6f}")

    # ---- L4 半填/负数硬拦，全 0 = 不启用 ----
    def err(**kw) -> str:
        try:
            _doc("cable_stayed", cable_planes=2, **kw).model
        except ValueError as exc:
            return str(exc)
        return ""

    e_half = err(cross_box_b=0.6, cross_box_h=2.0)
    e_neg = err(cross_box_b=0.6, cross_box_h=2.0, cross_box_tf=0.016,
                cross_box_tw=-0.012)
    zero = _doc("cable_stayed", cable_planes=2, cross_box_b=0.0,
                cross_box_h=0.0, cross_box_tf=0.0, cross_box_tw=0.0)
    zero.model
    check("L4 截面四项「只填一半」或「有负数」一律硬拦（中文说明），"
          "全 0 等价于不启用（回落旧口径）",
          "要么全给" in e_half and "正数" in e_neg
          and abs(zero._info["cross_A"] - 4.233) <= 1e-3,
          f"半填→{e_half[:46]}…；负值→{e_neg[:34]}…；"
          f"全 0 时横梁 A={zero._info['cross_A']:.4f} m²（旧口径主梁半截面）")

    # ---- L5 NL 与建造器：默认都是 3 道等分横撑 ----
    nl = _doc("cable_stayed", cable_planes=2)
    bl, ib = build_cable_stayed_3d(cable_planes=2, **KW)
    nmodel = nl.model
    nl_z = sorted(nl._info["tower_strut_z"])
    bl_z = sorted(ib["tower_strut_z"])
    nl_h = max(n.z for n in nmodel.nodes)
    bl_h = max(n.z for n in bl.nodes)

    def eq3(zs, h):
        return (len(zs) == 3 and abs(zs[-1] - h) < 1e-6
                and all(abs(z - h * (k + 1) / 3) < 1e-6
                        for k, z in enumerate(zs)))

    check("L5 NL 路径与参数化建造器的默认塔柱横梁口径一致：都是 3 道、"
          "按塔节点等分、含塔顶（此前 NL 干脆不加横撑，是两套结构）",
          eq3(nl_z, nl_h) and eq3(bl_z, bl_h)
          and abs(nl._info["tower_strut_total_weight_N"] / 1e6
                  - ib["tower_strut_total_weight_N"] / 1e6) <= 2.0,
          f"NL 塔高 {nl_h:g} m → {nl_z}（{len(nl._info['tower_strut_ids'])} 根、"
          f"{nl._info['tower_strut_total_weight_N'] / 1e6:.2f} MN）；"
          f"建造器塔高 {bl_h:g} m → {bl_z}（{len(ib['tower_strut_ids'])} 根、"
          f"{ib['tower_strut_total_weight_N'] / 1e6:.2f} MN）")

    # ---- L6 拱桥把「拱肋横撑」关掉 → 回到旧口径（保留 (2,2)/(4,4)）----
    from collections import Counter

    ach = _doc("arch", cable_planes=2, rib_braces=False)
    mc = ach.model
    cnt = Counter(tuple(b.dofs) for b in mc.boundaries)
    check("L6 界面上取消「拱肋横撑」→ 无横撑单元，且 (2,2) 平面外定位与主梁 "
          "(4,4) 扭转定位全部保留（回到两片互不联系的平行拱肋，只能算恒载/自振）",
          not ach._info["rib_brace_ids"]
          and ach._info["deck_torsion_released"] == 0
          and cnt.get((2, 2), 0) > 0 and cnt.get((4, 4), 0) > 0,
          f"横撑 {len(ach._info['rib_brace_ids'])} 根、(2,2) {cnt.get((2, 2), 0)} 条、"
          f"(4,4) {cnt.get((4, 4), 0)} 条、单元 {len(mc.elements)}")

    # ---- L7 源码契约：bool 控件必须读 field["default"] ----
    src = (ROOT / "app.py").read_text(encoding="utf-8")
    i = src.index('elif ftype == "bool":')
    seg = src[i:i + 420]
    check("L7 源码契约：app.py 的 bool 控件读 `field.get(\"default\", False)`——"
          "否则「塔柱横梁计自重」「拱肋横撑」这类默认开启的开关会被渲染成未勾选，"
          "用户不动就静默关掉了结构构件",
          'field.get("default", False)' in seg and "help=" in seg,
          seg.splitlines()[1].strip()[:60] + " …")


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
        "     重刷并重跑 ANSYS 对拍（PASS）。拱双索面第 71 条起也统一：先加拱肋",
        "     横撑（H 族），有横向联系才允许删 (2,2)/(4,4)。",
        "",
        "第 71 条新增两族（都是 opt-in，默认逐字节不变）：",
        "  G 横梁截面标定：默认口径把横梁写成「主梁半截面」（CB3D27 是 4.23 m² 的",
        "    混凝土箱），真实横梁是 0.6×2.0 m、A≈0.066 m² 的独立小箱。cross_box",
        "    给真实截面、cross_spacing 折算等效根数（模型每站一根 vs 真实间距）。",
        "    实测只改扭转不改竖向：偏载差异挠度 44.6 → 93.4 mm（2.09 倍），平均",
        "    挠度 391.8 → 391.3 mm（0.1%）——与「横梁只做横向传力」一致。",
        "  H 拱桥横向联系：15 道拱肋横撑（每站一道、跳过两端拱脚）、截面独立",
        "    （A=0.066 m²，不是等强的 1.12 m² 拱肋箱——等强会让横撑自重与两片拱肋",
        "    总重同量级）、自重 1.842 MN 按节点力写进各自激活阶段。有横撑后两片肋",
        "    才真正横向相连：单侧风载下两肋跨中 uy 101.1/101.0 mm（同步），而无",
        "    横撑模型被 (2,2) 锁死恒为 0。",
        "",
        "第 72 条再补三件（同样 opt-in，默认逐字节不变）：",
        "  I 塔柱横撑自重：旧口径横撑沿用塔肢实常数（3×4.5 m 混凝土柱、镜像后",
        "    A=6.75 m²），12 m 一根 1.99 MN、6 根 11.92 MN ≈ 桥面恒载 36 MN 的 33%，",
        "    根本不是「<0.1%」。现在按 A·ρ·g·B 写进激活阶段，并给 tower_strut_box",
        "    标定真实截面（0.8×1.2 m 小箱、A=0.069 m² → 合计 0.12 MN）。实测桥面",
        "    uz 只差 0.08 mm、塔顶 uz 1.20 mm、全模型最大分量 3.24 mm。",
        "  J 桥面板作横梁上翼缘：cross_deck=(板厚, 有效翼缘宽)。裸真实横梁只按",
        "    「横梁自己一件」算（IY 0.034 m⁴），补上 0.25 m×3.0 m 板翼缘后 IY 0.176、",
        "    IZ 1.180（253×）。偏载差 93.4 → 75.5 mm：收回 19%，但仍是旧口径 44.6 mm",
        "    的 1.69 倍——旧口径把桥面横向刚度又放大了一档，真实横梁+板也没有那么刚。",
        "    平均挠度三者差 ≤1%（392.1/391.7/391.9 mm），与「横梁只做横向传力」一致。",
        "  K 拱肋横撑形式：「single」一字撑 /「X」交叉斜撑（14 节间 × 2 = 28 根、",
        "    斜长 39.4~44.3 m、自重 5.92 MN 写进激活阶段）。K 撑**未实现**且明确报错：",
        "    中间节点只连平面内杆件、平面外转角无刚度，无图纸不臆造拓扑。",
        "  L 界面参数面板：三族的「索面」开关（单/双）在参数面板里可见，切到双索面",
        "    才展开塔柱横梁道数/自重/截面、横梁真实截面、真实间距、桥面板翼缘",
        "    （拱桥是横撑形式与截面）。四项截面全 0 = 不启用、只填半截直接报错。",
        "    面板默认值写回 params 后三族 .dat 逐字节不变（斜拉仍是 8a1f870f）。",
        "    同时把 NL 路径的塔柱横梁补上并与建造器统一：都是「3 道、按塔节点等分、",
        "    含塔顶」（此前 NL 干脆不加横撑，与建造器是两套结构）。",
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
                    ("D", fam_d), ("E", fam_e), ("F", fam_f),
                    ("G", fam_g), ("H", fam_h), ("I", fam_i),
                    ("J", fam_j), ("K", fam_k), ("L", fam_l)):
        if not only or key in only:
            fn()

    for c in CHECKS:
        print(f"{'PASS' if c['ok'] else 'FAIL'}  {c['name']}")
        print(f"      {c['detail']}")
    nbad = write_report(Path(args.report))
    print(f"\n合计：{len(CHECKS) - nbad}/{len(CHECKS)} 通过，失败 {nbad} 条")
    sys.exit(1 if nbad else 0)
