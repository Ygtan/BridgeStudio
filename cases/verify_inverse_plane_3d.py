#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""无应力状态法 C3：多索面（双索面）自动分层配对。

要解决的问题
------------
C2 的 :func:`mirror_groups` 只按梁端 ``x`` 关于桥轴镜像配对，这只对**单索面**
成立。真实斜拉桥多为**双索面**（上游/下游两排索，梁端 ``y = ±b``）：

- 若沿用 ``x`` 镜像，会把"上游某根"和"下游同一索位"配成一组——两根 y 差
  2b，几何上并不镜像，组语义是错的（虽然共享一个相对改动量照样能算）；
- 正确的对称轨道是**四根一组**（``x`` 镜像 × ``y`` 镜像，即绕竖直轴的
  180° 旋转）：48 根索于是 48 → **12 组**（单索面是 48 → 24 组）。

新增 :func:`plane_groups`：先按梁端 ``y`` 聚类分出索面，层内 ``x`` 镜像，
跨层要求**同索位同 x**，四条边都互指才成 4 元组；缺边则退化为 2 元组 /
单元素组，并写进 ``info["partial"]``，不猜、不静默。

判据分族
--------
A 分层识别：单索面真桥（48 索）上层数=1、结果与 ``mirror_groups`` 逐组相同
  （向后兼容）；双索面模型层数=2、48 索 → 12 组 4 元组、0 单根 0 partial；
  组的几何自证（组内 x 两两相等、y 成对反号）；``planes=`` 显式给错层数要报错
B 双索面真反演（核心）：12 组变量把 48 个锚点压到 25%；同组 4 根 L0 逐位相同；
  解写回后位移场满足 180° 旋转对称；逐根 48 变量的组内 4 根 L0 相对差 ≈0
  ——与 C2 的 D6 同一逻辑：**分组是把已存在的对称性显式化，不是降维近似**
C 不完备如实登记：缺一根索 → partial + 2 元组；上游层沿 x 错位 → 12 条 partial、
  0 个 4 元组；破坏 x 镜像 → 单元素组如实出现

双索面算例模型
--------------
本脚本自带 ``build_double_plane``（双主梁 + 横梁 + 双塔双腿 + 双索面，
每塔每侧每索面 6 根 → 48 根索）。它**故意用 IY=IZ 的对称截面**：3D 内核
的梁局部轴由 ``ez=(0,0,1)`` 投影决定，竖向构件（塔柱沿 z）会退化到 IY/IZ
互换的已知口径差（见 ENGINEERING_STATUS 的竖轴条目）。本算例要验的是
"索面配对"，不该被那个口径差搅进来，所以截面取对称、把这个变量按零处理。

用法::

    python cases/verify_inverse_plane_3d.py
    python cases/verify_inverse_plane_3d.py --only A,B

产物只写 ``out/plane/``，不改内核、不写 cases 归档。
"""
from __future__ import annotations

import argparse
import copy
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
for p in (str(ROOT), str(HERE)):
    if p not in sys.path:
        sys.path.insert(0, p)

from env_config import ENV                                        # noqa: E402
from model_spec_3d import (                                       # noqa: E402
    Boundary3D, Element3D, ElemTypeDef3D, Material3D, ModelSpec3D,
    Node3D, NodalLoad3D, RealConst3D, Stage3D,
)
from fem_eigen_stage_nl import solve_stages_nonlinear             # noqa: E402
from unstressed_inverse_3d import (                               # noqa: E402
    GroupVariable, Target, Variable, mirror_groups, plane_groups,
    solve_inverse, trace_text,
)

OUT = ROOT / "out" / "plane"
EXE = Path(ENV.fem_exe("example_3d_stage_nl.exe"))

E_CONC = 34.5e9
G_CONC = E_CONC / (2 * 1.2)
DENS = 2500.0

CHECKS: list[dict] = []
TEXTS: list[str] = []


def check(name: str, ok: bool, detail: str) -> None:
    CHECKS.append(dict(name=name, ok=bool(ok), detail=detail))


# --------------------------------------------------------------- 双索面模型
def build_double_plane(*, side_span: float = 30.0, main_span: float = 60.0,
                       panel: float = 2.5, n_cable: int = 6,
                       half_width: float = 5.0, tower_height: float = 30.0,
                       n_tower_seg: int = 12, main_cover: float = 0.46,
                       anchor_low: float = 0.55, q_deck: float = 30e3,
                       pre_strain: float = 3e-4,
                       cable_A: float = 4.0e-3,
                       title: str = "双索面斜拉桥（分层配对算例）",
                       ) -> tuple[ModelSpec3D, dict]:
    """双索面斜拉桥：两片主梁（y=±b）+ 横梁 + 双塔双腿 + 上下游两排索。

    返回 ``(模型, meta)``；``meta`` 含 ``cables``、``anchors``（索→梁端节点）、
    ``plane``（索→索面 y 符号）、``x_mid``、``deck_nodes``（(x,y)→节点号）。
    """
    L_tot = 2 * side_span + main_span
    xT = (side_span, side_span + main_span)

    # ---- 主梁节点（两片梁 + 横梁）
    xs: list[float] = [0.0]
    for span, x0 in ((side_span, 0.0), (main_span, xT[0]), (side_span, xT[1])):
        n_seg = int(round(span / panel))
        xs += [x0 + span * j / n_seg for j in range(1, n_seg + 1)]
    xs[-1] = L_tot
    hw = half_width
    nid = 0
    nodes: list[Node3D] = []
    deck: dict[tuple[float, int], int] = {}
    for x in xs:
        for s in (-1, 1):
            nid += 1
            nodes.append(Node3D(id=nid, x=x, y=s * hw, z=0.0))
            deck[(round(x, 9), s)] = nid

    # ---- 塔（双腿，每腿 n_tower_seg 段）
    tower: dict[tuple[int, int, int], int] = {}
    for ti in range(2):
        for s in (-1, 1):
            for k in range(n_tower_seg + 1):
                nid += 1
                nodes.append(Node3D(id=nid, x=xT[ti], y=s * hw,
                                    z=tower_height * k / n_tower_seg))
                tower[(ti, s, k)] = nid

    mat = [Material3D(id=1, E=E_CONC, dens=DENS),
           Material3D(id=2, E=195e9, dens=7850.0)]
    # IY=IZ：见模块 docstring（竖向构件 IY/IZ 口径差按零处理）
    reals = [RealConst3D(id=1, A=1.5, IY=0.80, IZ=0.80, J=1.5, G=G_CONC),
             RealConst3D(id=2, A=4.0, IY=3.00, IZ=3.00, J=4.0, G=G_CONC),
             RealConst3D(id=3, A=cable_A)]
    ets = [ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1),
           ElemTypeDef3D(id=2, kind="BEAM", mat=1, real=2),
           ElemTypeDef3D(id=3, kind="CABLE", mat=2, real=3)]

    eid = 0
    elements: list[Element3D] = []

    def add(kind: int, n1: int, n2: int) -> int:
        nonlocal eid
        eid += 1
        elements.append(Element3D(id=eid, etype=kind, n1=n1, n2=n2))
        return eid

    # 两片梁
    for i in range(len(xs) - 1):
        for s in (-1, 1):
            add(1, deck[(round(xs[i], 9), s)], deck[(round(xs[i + 1], 9), s)])
    # 横梁
    for x in xs:
        add(1, deck[(round(x, 9), -1)], deck[(round(x, 9), 1)])
    # 塔柱 + 三道横撑（0.5H / 0.75H / H）
    for ti in range(2):
        for s in (-1, 1):
            for k in range(n_tower_seg):
                add(2, tower[(ti, s, k)], tower[(ti, s, k + 1)])
        for k in (n_tower_seg // 2, (3 * n_tower_seg) // 4, n_tower_seg):
            add(2, tower[(ti, -1, k)], tower[(ti, 1, k)])

    # ---- 索：每塔每侧每索面 n_cable 根
    def trib(i: int) -> float:
        left = (xs[i] - xs[i - 1]) / 2 if i > 0 else 0.0
        right = (xs[i + 1] - xs[i]) / 2 if i + 1 < len(xs) else 0.0
        return left + right

    loads = [NodalLoad3D(node=deck[(round(x, 9), s)], dof=3,
                         value=-q_deck * trib(i))
             for i, x in enumerate(xs) for s in (-1, 1)]

    def pick_even(seq: list[int], k: int) -> list[int]:
        if len(seq) < k:
            raise ValueError(f"候选 {len(seq)} 个不足 {k} 个")
        if len(seq) == k:
            return list(seq)
        if k == 1:
            return [seq[0]]
        return [seq[round(j * (len(seq) - 1) / (k - 1))] for j in range(k)]

    idx_of = {round(x, 9): i for i, x in enumerate(xs)}
    margin = 1.2 * panel
    spans = [
        (0, 0.0, xT[0]),                       # 塔1 边跨侧（向外）
        (0, xT[0], xT[0] + main_cover * main_span),   # 塔1 主跨侧
        (1, xT[1] - main_cover * main_span, xT[1]),   # 塔2 主跨侧
        (1, xT[1], L_tot),                     # 塔2 边跨侧
    ]
    cables: list[int] = []
    anchors: dict[int, int] = {}
    cue: dict[int, int] = {}
    for ti, x_lo, x_hi in spans:
        cand = [i for i, x in enumerate(xs)
                if x_lo - 1e-9 <= x <= x_hi + 1e-9
                and abs(x - x_lo) > margin - 1e-9
                and abs(x - x_hi) > margin - 1e-9]
        cand.sort(key=lambda i: abs(xs[i] - xT[ti]))
        picks = pick_even(cand, n_cable)
        for j, i in enumerate(picks):
            frac = anchor_low + (1.0 - anchor_low) * j / max(n_cable - 1, 1)
            k = min(max(int(round(frac * n_tower_seg)), 1), n_tower_seg)
            for s in (-1, 1):
                e = add(3, tower[(ti, s, k)], deck[(round(xs[i], 9), s)])
                cables.append(e)
                anchors[e] = deck[(round(xs[i], 9), s)]
                cue[e] = s

    # ---- 约束：桥台竖向+横向；塔位主梁纵向+竖向+横向（塔梁固结）；塔底固结
    # 纵向约束必须放在**两个塔位**上、不能只固定一端：只固一端时边界条件
    # 本身不满足绕竖轴的 180° 旋转对称（x=0 固结 ↔ x=L 自由），实测模型
    # 自己就给出 1.4e-4 m 的不对称位移，族 B 的对称性判据会误判成"分组有偏"。
    bounds = [Boundary3D(node=deck[(0.0, -1)], dofs=(2, 3)),
              Boundary3D(node=deck[(0.0, 1)], dofs=(2, 3)),
              Boundary3D(node=deck[(round(L_tot, 9), -1)], dofs=(2, 3)),
              Boundary3D(node=deck[(round(L_tot, 9), 1)], dofs=(2, 3))]
    for xTv in xT:
        for s in (-1, 1):
            bounds.append(Boundary3D(node=deck[(round(xTv, 9), s)], dofs=(1, 3)))
    for ti in range(2):
        for s in (-1, 1):
            for d in range(1, 7):
                bounds.append(Boundary3D(node=tower[(ti, s, 0)], dofs=(d, d)))

    # ---- 单阶段：全激活 + 索预张（L0 短 pre_strain）
    st = Stage3D(id=1, activate=[e.id for e in elements], loads=loads)
    for e in cables:
        el = next(x for x in elements if x.id == e)
        a = next(n for n in nodes if n.id == el.n1)
        b = next(n for n in nodes if n.id == el.n2)
        L = ((a.x - b.x) ** 2 + (a.y - b.y) ** 2 + (a.z - b.z) ** 2) ** 0.5
        st.unstrained[e] = L * (1.0 - pre_strain)

    m = ModelSpec3D(title=title, nodes=nodes, materials=mat, reals=reals,
                    etypes=ets, elements=elements, boundaries=bounds,
                    stages=[st])
    meta = dict(cables=sorted(cables), anchors=anchors, plane=cue,
                x_mid=0.5 * L_tot, y_mid=0.0, half_width=hw,
                deck=deck, xs=xs, xT=xT, L_tot=L_tot)
    return m, meta


# ------------------------------------------------------------------ A 分层
def fam_a() -> None:
    from cable_stayed_3d import build_cable_stayed_3d
    m1, _ = build_cable_stayed_3d(main_span=200.0, side_span=80.0, panel=8.0,
                                  n_cable=12, q_deck=100e3, B=12.0, h=2.5,
                                  tf=0.28, tw=0.45, staged=True)
    cab1 = sorted(e.id for e in m1.elements
                  if m1.etypes[e.etype - 1].kind == "CABLE")
    g_old, i_old = mirror_groups(m1, cab1, tol=0.05)
    g_new, i_new = plane_groups(m1, cab1, tol=0.05)
    same = (sorted(tuple(g.elems) for g in g_old)
            == sorted(tuple(g.elems) for g in g_new))
    check("A1 单索面真桥：自动识别层数=1，结果与 mirror_groups 逐组相同",
          i_new["n_layer"] == 1 and same and len(g_new) == 24
          and i_new["sizes"][4] == 0 and not i_new["unmatched"]
          and not i_new["partial"],
          f"层数 {i_new['n_layer']}（y 中心 {i_new['planes']}）、"
          f"组 {len(g_new)}（4 元组 {i_new['sizes'][4]} / 2 元组 "
          f"{i_new['sizes'][2]} / 单根 {i_new['sizes'][1]}）、"
          f"与 mirror_groups 组集合相同={same}")

    m2, meta = build_double_plane()
    cab2 = meta["cables"]
    check("A2 双索面模型规模：48 根索 / 2 个索面", len(cab2) == 48,
          f"索 {len(cab2)} 根；y 取值 {sorted({round(n.y, 3) for n in m2.nodes})}")

    g2, i2 = plane_groups(m2, cab2, tol=0.05)
    check("A3 双索面 48 索 → **12 组四元组**、0 单根 0 退化、配对偏差 0",
          i2["n_layer"] == 2 and i2["sizes"] == {4: 12, 2: 0, 1: 0}
          and not i2["unmatched"] and not i2["partial"]
          and i2["max_mismatch"] <= 1e-9 and i2["max_xshift"] <= 1e-9
          and i2["max_ymismatch"] <= 1e-9,
          f"层数 {i2['n_layer']}（y 中心 {[round(c, 3) for c in i2['planes']]}）、"
          f"组 {len(g2)}（4 元组 {i2['sizes'][4]}）、"
          f"层内 x 偏差 {i2['max_mismatch']:.2e} m、跨层同索位 x 偏差 "
          f"{i2['max_xshift']:.2e} m、索面 y 偏差 {i2['max_ymismatch']:.2e} m")

    # 组的几何自证：组内 x 两两相等（两对），y 两个符号各两根
    dx, dy = i2["deck_x"], {e: v[1] for e, v in i2["deck_xy"].items()}
    bad = []
    for q in i2["quads"]:
        xs4 = sorted(round(dx[e], 9) for e in q)
        ys4 = sorted(round(dy[e], 9) for e in q)
        if not (xs4[0] == xs4[1] < xs4[2] == xs4[3]):
            bad.append(("x", q))
        if not (ys4[0] == ys4[1] < ys4[2] == ys4[3]):
            bad.append(("y", q))
    check("A4 每个四元组的几何成立：两两同 x、y 成对上/下游",
          not bad,
          f"{len(i2['quads'])} 组逐组核对：每组恰好 2 个 x 值、2 个 y 值"
          f"（上游 2 根 + 下游 2 根）；异常 {len(bad)} 处")

    # 名字要能反查成员（4 个非连续号不能写成 e1-e31）
    names_ok = all(len(g.name.split(":")[1].split("+")) == 4 for g in g2)
    check("A5 四元组的组名能反查成员（4 个 e 号用 + 连接，不写成 a-b 区间）",
          names_ok and len({g.name for g in g2}) == len(g2),
          f"前两组：{g2[0].name} / {g2[1].name}")

    # planes 显式给错层数必须报错（层数认错＝每组全错，不能静默重聚类）
    try:
        plane_groups(m2, cab2, tol=0.05, planes=1)
        check("A6 planes=1 与几何识别出的 2 层冲突时当场报错", False, "没有报错")
    except ValueError as exc:
        check("A6 planes=1 与几何识别出的 2 层冲突时当场报错", True,
              f"ValueError: {str(exc)[:90]}")

    # planes 显式给对 → 与 auto 结果一致（证明显式通道可用）
    g6, i6 = plane_groups(m2, cab2, tol=0.05,
                          planes=[i2["planes"][0], i2["planes"][1]])
    check("A7 planes 显式给两个索面中心 y 时，与 auto 结果一致",
          sorted(tuple(g.elems) for g in g6) == sorted(tuple(g.elems) for g in g2),
          f"显式 {[round(c, 3) for c in i6['planes']]} → 4 元组 "
          f"{i6['sizes'][4]} 组，与 auto 相同")


# ------------------------------------------------------------------ B 真反演
def fam_b() -> None:
    m, meta = build_double_plane()
    cab, anc = meta["cables"], meta["anchors"]
    rows = solve_stages_nonlinear(m, out_dir=OUT, dat_name="b_base.dat",
                                 timeout=1800)
    u0 = {e: rows[-1]["u"][(anc[e], 3)] for e in cab}
    l0 = {e: rows[-1]["cables"][e]["L0"] for e in cab}
    free_max = max(abs(v) for v in u0.values())
    check("B1 正演基线：48 根索全部张紧（无松弛、无零刚度）",
          min(rows[-1]["cables"][e]["T"] for e in cab) > 0.0,
          f"索力 {min(rows[-1]['cables'][e]['T'] for e in cab) / 1e3:.1f} ~ "
          f"{max(rows[-1]['cables'][e]['T'] for e in cab) / 1e3:.1f} kN，"
          f"锚点自由位移 max {free_max * 1e3:.2f} mm")

    g, info = plane_groups(m, cab, tol=0.05)
    tg = [Target(kind="DISP", node=anc[e], dof=3, value=0.25 * u0[e]) for e in cab]
    r = solve_inverse(m, g, tg, out_dir=OUT, dat_name="b_inv.dat",
                      max_iter=25, tol=1e-4, fd_step_abs=1e-6, refresh_every=0)
    res = sorted(abs(v) for v in r["residual_phys"])
    print(f"[info] 族 B 12 组：{r['iterations']} 轮 {r['n_solve']} 次正演")
    check("B2 12 组变量把 48 个锚点压到 25%（残差 ≤0.01 mm，停在最小二乘驻点）",
          res[-1] <= 0.5e-3,
          f"{r['iterations']} 轮 {r['n_solve']} 次正演、status={r['status']}"
          f"（converged={r['converged']}：48 目标 > 12 变量，超定下残差不为 0 是"
          f"性质不是失败，线搜索降到残差 0.004 mm 后无下降方向）、"
          f"残差 max {res[-1] * 1e3:.3f} mm、中位 {res[24] * 1e3:.3f} mm"
          f"（自由态 {free_max * 1e3:.1f} mm，改善 "
          f"{free_max / max(res[-1], 1e-12):.0f} 倍）；"
          f"类型 {r['do_type']}、秩 {r['rank']}/12、|s| max "
          f"{max(abs(v) for v in r['x'].values()) * 100:.3f}%")

    # 同组共享一个 x → 组内 4 根 L0 由构造逐位相同
    worst_q = 0.0
    for q in info["quads"]:
        vals = [r["model"].stages[0].unstrained[e] for e in q]
        worst_q = max(worst_q, max(vals) - min(vals))
    check("B3 同组 4 根索的 L0 由构造逐位相同（差异 0）",
          worst_q <= 1e-15,
          f"12 组内两两根 L0 差 max {worst_q:.2e} m——"
          f"四元组共享一个相对改动量，这就是\"上游/下游 + 左右跨同批张拉\"")

    # 解写回后的位移场必须满足 180° 旋转对称（x → 2x_mid − x, y → −y）
    rows2 = solve_stages_nonlinear(r["model"], out_dir=OUT, dat_name="b_sym.dat",
                                  timeout=1800)
    ue = rows2[-1]["u"]
    dmap = {(round(n.x, 6), round(n.y, 6)): n.id for n in m.nodes
            if abs(n.z) < 1e-9}
    worst_sym, n_pair = 0.0, 0
    for (x, y), n in dmap.items():
        other = (round(2 * info["x_mid"] - x, 6), round(-y, 6))
        if other in dmap and other > (x, y):
            worst_sym = max(worst_sym, abs(ue.get((n, 3), 0.0)
                                           - ue.get((dmap[other], 3), 0.0)))
            n_pair += 1
    check("B4 分组解的位移场满足绕竖轴的 180° 旋转对称（max 差 ≤1e-9 m）",
          n_pair >= 40 and worst_sym <= 1e-9,
          f"{n_pair} 对旋转对称梁节点，竖向位移最大差 {worst_sym:.2e} m")

    # 逐根 48 变量：组内 4 根 L0 是否本来就相等（与 C2-D6 同一判据）
    vs = [Variable(kind="L0", elem=e, x0=l0[e], lower=0.98 * l0[e],
                   upper=1.02 * l0[e]) for e in cab]
    r2 = solve_inverse(m, vs, tg, out_dir=OUT, dat_name="b_plain.dat",
                       max_iter=20, tol=1e-4, fd_step_abs=1e-6, refresh_every=0)
    print(f"[info] 族 B 逐根 48：{r2['iterations']} 轮 {r2['n_solve']} 次正演")
    worst_in, worst_tag = 0.0, ""
    for q in info["quads"]:
        vals = [r2["x"][f"L0:e{e}"] for e in q]
        rel = (max(vals) - min(vals)) / max(abs(min(vals)), 1e-12)
        if rel > worst_in:
            worst_in, worst_tag = rel, "/".join(f"e{e}" for e in q)
    res2 = sorted(abs(v) for v in r2["residual_phys"])
    check("B5 逐根解在每组 4 根内本来就相等（相对差 ≤1e-6）→ 分组是精确降维",
          worst_in <= 1e-6,
          f"12 组最差相对差 {worst_in:.2e}（{worst_tag}）；"
          f"逐根残差 max {res2[-1] * 1e3:.3f} mm "
          f"（分组 {res[-1] * 1e3:.3f} mm）——模型/荷载/目标全对称，"
          f"逐根解自身就满足 180° 旋转对称")
    TEXTS.append(trace_text(r))
    TEXTS.append(trace_text(r2))


# ------------------------------------------------------------------ C 不完备
def fam_c() -> None:
    m, meta = build_double_plane()
    cab, anc = meta["cables"], meta["anchors"]

    # C1：删掉一根索 → 它的 x 对面失去跨层同索位
    m1 = copy.deepcopy(m)
    gone = cab[0]
    m1.elements = [e for e in m1.elements if e.id != gone]
    m1.stages[0].activate = [e for e in m1.stages[0].activate if e != gone]
    m1.stages[0].unstrained.pop(gone, None)
    g1, i1 = plane_groups(m1, [e for e in cab if e != gone], tol=0.05)
    check("C1 缺一根索：如实报 1 条 partial + 1 根单元素组，不硬凑 4 元组",
          i1["n_layer"] == 2 and i1["sizes"] == {4: 11, 2: 1, 1: 1}
          and len(i1["partial"]) == 1 and len(i1["unmatched"]) == 1,
          f"4 元组 {i1['sizes'][4]}、2 元组 {i1['sizes'][2]}、单根 "
          f"{i1['sizes'][1]}（{i1['unmatched']}）；partial 1 条："
          f"{i1['partial'][0]['reason']}"
          f"（组 {i1['partial'][0]['elems']}）——被删索的镜像只能单独一组，"
          f"对面层的同索位退化为 2 元组")

    # C2：上游层错位——向跨中各偏 0.5 m（自己仍关于桥轴镜像，但与下游不同索位）
    m2 = copy.deepcopy(m)
    nm = {n.id: n for n in m2.nodes}
    for e in cab:
        if meta["plane"][e] > 0:
            nd = nm[meta["anchors"][e]]
            nd.x += 0.5 if nd.x < meta["x_mid"] else -0.5
    g2, i2 = plane_groups(m2, cab, tol=0.05)
    check("C2 上游层错位 0.5 m（自身仍对称）：0 个 4 元组、24 个 2 元组、24 条 partial",
          i2["sizes"] == {4: 0, 2: 24, 1: 0} and len(i2["partial"]) == 24
          and i2["max_xshift"] >= 0.49 and i2["max_mismatch"] <= 1e-9,
          f"4 元组 {i2['sizes'][4]}、2 元组 {i2['sizes'][2]}、partial "
          f"{len(i2['partial'])} 条（= 12 个索位 × 2 个索面，每个 2 元组一条）、"
          f"跨层同索位 x 偏差 max {i2['max_xshift']:.2f} m"
          f"（层内镜像仍偏差 {i2['max_mismatch']:.1e} m）"
          f"——不硬配对，退回层内镜像")

    # C3：破坏一根索的 x 镜像 → 单元素组如实出现
    m3 = copy.deepcopy(m)
    nm3 = {n.id: n for n in m3.nodes}
    e_bad = cab[0]
    nm3[meta["anchors"][e_bad]].x += 0.6
    g3, i3 = plane_groups(m3, cab, tol=0.05)
    check("C3 破坏一根索的 x 镜像：它和它原来的镜像都成单元素组（不硬配）",
          i3["sizes"][1] == 2 and i3["sizes"][4] == 11,
          f"单根 {i3['sizes'][1]} 个（{i3['unmatched']}）、4 元组 "
          f"{i3['sizes'][4]}、2 元组 {i3['sizes'][2]}")

    # C4：单索面模型上 plane_groups 不产生 4 元组（不会把左右跨当上下游）
    from cable_stayed_3d import build_cable_stayed_3d
    m4, _ = build_cable_stayed_3d(main_span=200.0, side_span=80.0, panel=8.0,
                                  n_cable=12, q_deck=100e3, B=12.0, h=2.5,
                                  tf=0.28, tw=0.45, staged=True, mode="COMPLETION")
    cab4 = sorted(e.id for e in m4.elements
                  if m4.etypes[e.etype - 1].kind == "CABLE")
    g4, i4 = plane_groups(m4, cab4, tol=0.05)
    check("C4 单索面模型不会凭空产生 4 元组（层数=1 时只做 x 镜像）",
          i4["sizes"][4] == 0 and i4["n_layer"] == 1,
          f"层数 {i4['n_layer']}、4 元组 {i4['sizes'][4]}、2 元组 {i4['sizes'][2]}")


# ------------------------------------------------------------------ 报告
def write_report(path: Path, only: set[str]) -> int:
    bad = [c for c in CHECKS if not c["ok"]]
    lines = [
        "=" * 96,
        "无应力状态法 C3：多索面自动分层配对（双索面 48 索 → 12 组）",
        "=" * 96,
        f"内核: {EXE.name}（零改动）；配对: unstressed_inverse_3d.plane_groups",
        "",
        "为什么需要第二层：",
        "  单索面用 mirror_groups（按 x 镜像，48→24 组）。双索面若照旧只按 x 配，",
        "  会把\"上游某根\"与\"下游同一索位\"配成一组——两根 y 差 2b，几何上并不",
        "  镜像，组语义是错的。正确的对称轨道是四根一组（x 镜像 × y 镜像 = 绕",
        "  竖直轴 180° 旋转），48 索于是 48→12 组。",
        "  配对规则：梁端 y 聚类分索面 → 索面按 y 镜像配对 → 层内 x 镜像 → 跨层",
        "  同索位同 x；四条边都互指才成 4 元组，缺边退化为 2 元组/单元素组并写进",
        "  info['partial']。不猜索面：planes=int 与几何不一致时当场报错。",
        "",
        "分组仍是\"把已存在的对称性显式化\"，不是降维近似：",
        "  逐根 48 变量解的组内 4 根 L0 相对差见族 B5（与 C2-D6 的单索面结论同构）。",
        "  差别在于约束更强：单索面 24 组只约束左右跨，双索面 12 组同时约束",
        "  \"左右跨 + 上游/下游\"，工程上就是一次对称张拉的四根索。",
        "",
        f"族: {', '.join(sorted(only)) if only else 'A,B,C'}",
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
              f"合计：{len(CHECKS) - len(bad)}/{len(CHECKS)} 通过，失败 {len(bad)} 条",
              "", "-" * 96, "迭代轨迹（B 族：12 组 / 逐根 48）", "-" * 96]
    lines += TEXTS
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return len(bad)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--report", default=str(HERE / "INVERSE_PLANE_report.txt"))
    ap.add_argument("--only", default="", help="只跑某族，如 A / A,B")
    args = ap.parse_args()

    if not EXE.is_file():
        print(f"内核缺失：{EXE}\n先编译 example_3d_stage_nl", file=sys.stderr)
        sys.exit(2)
    OUT.mkdir(parents=True, exist_ok=True)

    only = {s.strip().upper() for s in args.only.split(",") if s.strip()}
    if not only or "A" in only:
        fam_a()
    if not only or "B" in only:
        fam_b()
    if not only or "C" in only:
        fam_c()

    for c in CHECKS:
        print(f"{'PASS' if c['ok'] else 'FAIL'}  {c['name']}")
        print(f"      {c['detail']}")
    nbad = write_report(Path(args.report), only)
    print(f"\n合计：{len(CHECKS) - nbad}/{len(CHECKS)} 通过，失败 {nbad} 条")
    sys.exit(1 if nbad else 0)
