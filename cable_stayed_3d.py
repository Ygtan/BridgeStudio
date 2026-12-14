"""cable_stayed_3d.py
====================
双塔三跨斜拉桥参数化建造器（成桥态求解的输入模型）。

为什么单独一个建造器，而不是往 grillage_3d 里加参数
----------------------------------------------------
梁格法的离散逻辑是"把箱梁切成纵梁线 + 横梁"，斜拉桥的离散逻辑是
"主梁一条线 + 两座塔 + 扇形索面"。两者共用只有截面库，硬塞进一个函数
会让两组互斥参数同时出现（n_lines / n_cable 只能二选一）。

模型构成
--------
- 主梁：一条纵向梁线（y=0，z=0），按 panel 等分，塔位必为节点
- 桥塔：两座竖向悬臂柱，塔底固结（独立节点，与主梁不刚接）
- 拉索：CABLE 单元，梁侧锚点均匀取自该侧梁节点，塔侧锚点沿塔高分散
  （anchor_low~1.0 塔高，形成扇形索面，而非全部挤在塔顶一个点）
- 支承：成桥默认半漂浮（竖向+横向，一端纵向固定）。
  `staged=True` 或 `system="fixed"` 时改为塔梁固结，施工与成桥用同一套约束。
- 荷载：桥面恒载 q 按节点受荷宽度分配 + 塔柱自重

编号规范（B1，统一约定见 X20_接入约定.md §5）
------------------------------------------------
紧凑分块编号（§5.1，2026-11-18 全量切换）：节点 / 单元各自独立按组件组
顺序分配，第一组从 1 起；≥50 的组按百位跳转，<50 的组按十位跳转。
- 节点组顺序：主梁、塔1、塔2
- 单元组顺序：主梁、塔1、塔2、拉索
- 实常数：1=主梁，2=桥塔，3=拉索；材料：1=混凝土，2=索

单位：m / N / Pa。
"""

from __future__ import annotations

import math

from model_spec_3d import (
    Boundary3D,
    CableBridge3D,
    CableSpec3D,
    Element3D,
    ElemTypeDef3D,
    Lane3D,
    Material3D,
    ModelSpec3D,
    Node3D,
    NodalLoad3D,
    RealConst3D,
    RebarSpec3D,
    Stage3D,
)
from grillage_3d import box_section
from block_numbering import BlockNumbering

G = 9.81
# 悬臂每一段的工期。程序拟定，不是规范规定的施工周期。
# 阶段末龄期 = 加载龄期 + 段序 × 周期。第一段龄期等于加载龄期，本段新加的
# 梁和索要到下一段才开始徐变。
CANTILEVER_CYCLE_DAYS = 7.0
CANTILEVER_LOAD_AGE_DAYS = 7.0
CANTILEVER_CREEP_PHI0 = 2.0
CANTILEVER_CREEP_BETA_H = 700.0
CANTILEVER_CREEP_POWER = 0.3


def build_cable_stayed_3d(
    main_span: float = 200.0,
    side_span: float = 80.0,
    tower_height: float = 60.0,
    n_cable: int = 12,                    # 每塔每侧索数
    panel: float = 8.0,                   # 主梁目标单元长度
    B: float = 12.0,
    h: float = 2.5,
    tf: float = 0.28,
    tw: float = 0.45,
    tower_b: float = 3.0,
    tower_h: float = 4.5,
    tower_rebar_ratio: float = 0.01,       # 塔柱全截面纵向配筋率（对称配筋，验算用）
    tower_k: float = 2.0,                  # 塔柱计算长度系数（附录 E；2.0=一端固定一端自由，最保守）
    tower_wall: float = 0.0,               # 塔柱壁厚 m；>0 用空心箱形截面，0=实心矩形
    n_tower_seg: int = 8,
    anchor_low: float = 0.55,             # 最低索的塔上锚固高度（占塔高）
    main_cover: float = 0.46,             # 单侧索在主跨上的覆盖比例（留中部无索区）
    q_deck: float = 100e3,                # 桥面恒载 N/m（含自重），向下为正
    cable_area_mm2: float = 6000.0,       # 单索截面积 mm²
    cable_E: float = 195e9,
    cable_dens: float = 7850.0,
    E_conc: float = 34.5e9,
    dens_conc: float = 2500.0,
    deck_grade: str = "C50",              # 主梁混凝土等级（应力验算用，不参与求解）
    lane_count: int = 3,                  # 横向设计车道数
    lane_reduction: float = 0.78,         # 多车道横向折减系数（JTG D60 表 4.3.1-5）
    eccentricity: float = 1.15,           # 偏载增大系数（横向偏载放大，需按实际确认）
    mode: str = "COMPLETION",
    method: str = "DECK",                 # DECK | MINENERGY | RIGID
    cable_tensions: dict[int, float] | None = None,   # 指定索力（N），缺省按 method 定
    min_tension_fraction: float = 0.02,
    # 成桥态 `*CABLE_BRIDGE` 段的求解控制量。默认值与
    # `model_spec_3d.CableBridge3D` 逐字一致，不传时 .dat 一字不变；
    # 界面暴露这几个（避免 1e-8 这类容差被 number_input 的 %.3f 截成 0）。
    nl_steps: int = 3,
    newton: int = 30,
    max_iter: int = 20,
    staged: bool = False,               # 生成悬臂施工 + 张拉阶段序列
    creep_rh: float = 0.0,              # 相对湿度 %。与 h、fcm 同时给出才改用规范曲线
    creep_h: float = 0.0,               # 理论厚度 mm
    creep_fcm: float = 0.0,             # 圆柱体平均强度 MPa
    shrinkage_ts: float = 0.0,          # 干燥开始龄期；0 表示与加载龄期相同
    cycle_days: float = CANTILEVER_CYCLE_DAYS,  # 每一悬臂段的工期（天）
    load_age_days: float = CANTILEVER_LOAD_AGE_DAYS,  # 第一段末龄期，也是徐变加载龄期
    system: str = "semi",               # semi 半漂浮 | fixed 塔梁固结；staged 时强制 fixed
    q2_deck: float = 0.0,               # 二期恒载 N/m（铺装+护栏）；0 = 二期为 0
    retune: bool = True,                # 合拢后二次调索到成桥目标（施工闭环）
    cable_planes: int = 1,              # 1=单索面（默认，既有口径）；2=双索面
    tower_struts: tuple[float, ...] | None = None,
                                        # 双索面时两肢塔柱横撑的**高度比**（精确
                                        # 控制，必须命中实际节点标高）；None=不按
                                        # 比例取。与 tower_strut_count 二选一。
    tower_strut_count: int | None = 3,   # 双索面塔柱横梁道数：按塔的实际节点标高
                                        # 等分取 n 道（含塔顶），永远命中，不依赖
                                        # 塔分段数。0/None = 不加。
    release_deck_torsion: bool | None = None,
                                        # 双索面是否解除主梁 (4,4) 扭转定位；
                                        # None = 双索面时解除（有横梁成格栅）、
                                        # 单索面不涉及。见 dual_plane_3d 说明。
    cross_box: tuple[float, float, float, float] | None = None,
                                        # 双索面横梁的真实箱形截面 (b,h,tf,tw)；
                                        # None = 旧口径（主梁半截面）。见
                                        # dual_plane_3d.mirror_to_dual_plane。
    cross_spacing: float | None = None,  # 真实横梁间距 m（折算等效根数）；需 cross_box
    cross_deck: tuple[float, float] | None = None,
                                        # 桥面板厚度与有效翼缘宽度 (tt, bt)；
                                        # 并入横梁上翼缘（与 cross_box 同用）。
    strut_self_weight: bool = True,      # 塔柱横撑是否计自重（A·ρ·g·B）
    tower_strut_box: tuple[float, float, float, float] | None = None,
                                        # 塔柱横撑独立截面 (b,h,tf,tw)；
                                        # None = 沿用塔肢实常数（同截面）
    title: str = "双塔三跨斜拉桥",
) -> tuple[ModelSpec3D, dict]:
    """生成双塔三跨斜拉桥 ModelSpec3D（含成桥态工况）。

    返回 (模型, 派生量字典)。派生量只给界面/验证脚本用（支座 x、索单元 id、
    实际索数、总恒载），不进 pydantic 契约。
    """
    if n_cable < 2:
        raise ValueError("每塔每侧索数 n_cable 至少 2")
    if cable_planes not in (1, 2):
        raise ValueError(f"cable_planes 只能是 1（单索面）或 2（双索面），"
                         f"收到 {cable_planes!r}")
    # 塔的分段数不能少于单侧索数：否则多根索会锚到同一个塔节点上
    n_tower_seg = max(n_tower_seg, n_cable)
    L_tot = 2.0 * side_span + main_span
    xT1, xT2 = side_span, side_span + main_span
    G_shear = E_conc / (2 * (1 + 0.2))

    # ---------------------------------------------------------- 主梁节点
    # 离散数由"布索覆盖比例"反推，而不是拍一个 panel：
    #   主跨每侧只覆盖 main_cover 倍主跨（中部留无索区，这是实际斜拉桥的做法），
    #   要在 0.42L 内放下 n_cable 个锚点且首末各留 1.2 段余量，需要
    #       (0.42·L − 2·1.2·seg) / seg + 1 ≥ n_cable
    #   ⇒  n_seg ≥ (n_cable + 2.4) / 0.42　（取 2.6 留一格余量）
    # 曾用固定 n_cable+4：主跨 12 根/侧只有 27 段，覆盖半跨时锚点不够，
    # 于是两侧索都铺满全跨、锚点交错，索力沿桥呈锯齿（实测 520→2580→880 kN）。
    n_seg_by_cover = {
        "side": int(math.ceil((n_cable + 2.6) / 1.0)),
        "main": int(math.ceil((n_cable + 2.6) / main_cover)),
    }
    xs: list[float] = [0.0]
    support_idx: list[int] = [0]
    for span, x_start, kind in ((side_span, 0.0, "side"),
                                (main_span, xT1, "main"),
                                (side_span, xT2, "side")):
        n_seg = max(int(math.ceil(span / panel)), n_cable + 4,
                    n_seg_by_cover[kind])
        for j in range(1, n_seg + 1):
            xs.append(x_start + span * j / n_seg)
        support_idx.append(len(xs) - 1)
    # 紧凑分块编号（契约 §5.1）：节点 / 单元各自独立按组件组顺序分配。
    nn = BlockNumbering()
    deck_nids = nn.allocate(len(xs))                       # 主梁节点
    tower_nids = [nn.allocate(n_tower_seg + 1) for _ in range(2)]  # 塔1 / 塔2 节点
    gid = lambda i: deck_nids[i]

    nodes: list[Node3D] = [Node3D(id=gid(i), x=x, y=0.0, z=0.0)
                           for i, x in enumerate(xs)]
    x_sup = [xs[i] for i in support_idx]        # 0, Ls, Ls+Lm, Ltot

    # ---------------------------------------------------------- 截面
    box = box_section(B, h, tf, tw)
    # 塔柱截面：实心矩形（tower_wall=0）或空心箱形（tower_wall>0，外 b×h 等壁厚）
    if tower_wall > 0.0:
        b_in = tower_b - 2.0 * tower_wall
        h_in = tower_h - 2.0 * tower_wall
        if b_in <= 0.0 or h_in <= 0.0:
            raise ValueError("塔柱壁厚 tower_wall 过大（≥ 短边一半），空心部分为负")
        tower_A = tower_b * tower_h - b_in * h_in
        tower_I = (tower_b * tower_h ** 3 - b_in * h_in ** 3) / 12.0
    else:
        tower_A = tower_b * tower_h
        tower_I = tower_b * tower_h ** 3 / 12.0
    cable_A = cable_area_mm2 * 1e-6
    cable_w = cable_A * cable_dens * G          # 单位长度重量 N/m

    materials = [
        Material3D(id=1, E=E_conc, dens=dens_conc, grade=deck_grade),
        # 斜拉索按安全系数判，不标牌号（见 result_3d.cable_table）
        Material3D(id=2, E=cable_E, dens=cable_dens),
    ]
    deck_hth = tower_hth = 0.0
    if creep_rh > 0.0 and creep_fcm > 0.0 and creep_h <= 0.0:
        from model_doc import closed_contour_perimeter_m, theoretical_thickness_mm
        deck_hth = theoretical_thickness_mm(box["A"], closed_contour_perimeter_m(B, h))
        tower_hth = theoretical_thickness_mm(
            tower_A, closed_contour_perimeter_m(tower_b, tower_h))
    # 塔柱配筋（对称配筋 A's=As，压弯 §5.3.4 / 轴压稳定 §5.3.1）；全截面
    # 配筋率 tower_rebar_ratio、每侧取一半；保护层 50 + 主筋半径 ≈ as=70mm。
    if tower_rebar_ratio > 0.0:
        if tower_wall > 0.0:
            tower_rebar = RebarSpec3D(
                h=tower_h * 1e3, b=2.0 * tower_wall * 1e3,
                As=0.5 * tower_rebar_ratio * tower_A * 1e6,
                Asp=0.5 * tower_rebar_ratio * tower_A * 1e6,
                bf=tower_b * 1e3, hf=tower_wall * 1e3,
                as_=70.0, Asv=2 * math.pi * 16 ** 2 / 4, sv=150.0,
                l0=tower_k * tower_height * 1e3, hollow=True)
        else:
            tower_rebar = RebarSpec3D(
                h=tower_h * 1e3, b=tower_b * 1e3,
                As=0.5 * tower_rebar_ratio * tower_A * 1e6,
                Asp=0.5 * tower_rebar_ratio * tower_A * 1e6,
                as_=70.0, Asv=2 * math.pi * 16 ** 2 / 4, sv=150.0,
                l0=tower_k * tower_height * 1e3)
    else:
        tower_rebar = None
    reals = [
        RealConst3D(id=1, A=box["A"], IY=box["IY"], IZ=box["IY"] * 0.5,
                    J=box["J"], G=G_shear, WT=box["WT"], WB=box["WB"],
                    AW=box["AW"], HTH=deck_hth),
        # 塔为实心矩形或空心箱形：最大剪应力 1.5V/A，等效腹板面积取 A/1.5
        RealConst3D(id=2, A=tower_A, IY=tower_I, IZ=tower_I,
                    J=tower_I * 1.6, G=G_shear, AW=tower_A / 1.5, HTH=tower_hth,
                    rebar=tower_rebar),
        RealConst3D(id=3, A=cable_A, W=cable_w),
    ]
    etypes = [
        ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1),
        ElemTypeDef3D(id=2, kind="BEAM", mat=1, real=2),
        ElemTypeDef3D(id=3, kind="CABLE", mat=2, real=3),
    ]

    # ---------------------------------------------------------- 主梁单元 + 荷载
    en = BlockNumbering()
    deck_eids = en.allocate(len(xs) - 1)
    tower_eids = [en.allocate(n_tower_seg) for _ in range(2)]
    cable_eids = en.allocate(4 * n_cable)
    cable_iter = iter(cable_eids)

    elements: list[Element3D] = []
    for i in range(len(xs) - 1):
        elements.append(Element3D(id=deck_eids[i], etype=1,
                                  n1=gid(i), n2=gid(i + 1)))

    def trib(i: int) -> float:
        left = (xs[i] - xs[i - 1]) / 2 if i > 0 else 0.0
        right = (xs[i + 1] - xs[i]) / 2 if i < len(xs) - 1 else 0.0
        return left + right

    loads: list[NodalLoad3D] = [
        NodalLoad3D(node=gid(i), dof=3, value=-q_deck * trib(i))
        for i in range(len(xs))
    ]

    # ---------------------------------------------------------- 桥塔
    tower_tops: list[int] = []
    for ti, xT in enumerate((xT1, xT2)):
        tn = tower_nids[ti]
        tid = lambda k: tn[k]
        for k in range(n_tower_seg + 1):
            nodes.append(Node3D(id=tid(k), x=xT, y=0.0,
                                z=tower_height * k / n_tower_seg))
        tower_tops.append(tid(n_tower_seg))
        te = tower_eids[ti]
        w_tower = tower_A * dens_conc * G
        for k in range(n_tower_seg):
            elements.append(Element3D(id=te[k], etype=2,
                                      n1=tid(k), n2=tid(k + 1)))
            # 塔柱自重：两端各半
            seg = tower_height / n_tower_seg
            loads.append(NodalLoad3D(node=tid(k), dof=3, value=-w_tower * seg / 2))
            loads.append(NodalLoad3D(node=tid(k + 1), dof=3, value=-w_tower * seg / 2))

    # ---------------------------------------------------------- 拉索
    # 梁侧锚点两条硬规则（都是被病态解逼出来的）：
    # ① 不留"紧邻支座"的锚点。索力是靠"单位力对 → 柔度"反算的，锚点离支座
    #    只有一个梁段时，该点柔度接近 0，索力被解成天文数字（实测最外索
    #    19.9 MN，而 A=6000mm² 的索破断力才 10.6 MN）。
    # ② 首末索各留 1.2 个梁段余量，这也符合斜拉桥的实际布索（第一根索距
    #    塔/桥台都有距离）。
    # 因此每跨的离散数至少是 n_cable + 4，否则留完余量凑不出 n_cable 根。
    X = {n.id: n.x for n in nodes}

    def anchors_for_span(x_lo: float, x_hi: float, x_tower: float, seg: float) -> list[int]:
        margin = 1.2 * seg
        cand = [
            gid(i) for i, x in enumerate(xs)
            if x_lo - 1e-9 <= x <= x_hi + 1e-9
            and abs(x - x_lo) > margin - 1e-9
            and abs(x - x_hi) > margin - 1e-9
        ]
        cand.sort(key=lambda n: abs(X[n] - x_tower))
        return cand

    def pick_even(seq: list[int], k: int) -> list[int]:
        if k <= 0 or not seq:
            return []
        if len(seq) < k:
            # 静默少索是这里最危险的失败模式：模型照样收敛、报告照样出，
            # 只是"每塔每侧 12 根"变成了 11 根。宁可当场报错。
            raise ValueError(
                f"锚点候选不足：需要 {k} 个，候选只有 {len(seq)} 个。"
                f"请增大主梁离散或减小 main_cover。")
        if len(seq) == k:
            return list(seq)
        if k == 1:
            return [seq[0]]
        return [seq[round(j * (len(seq) - 1) / (k - 1))] for j in range(k)]

    def tower_anchor(ti: int, j: int, k_total: int) -> int:
        """第 j 根索（0=最低）在塔上的锚固节点。"""
        tn = tower_nids[ti]
        lo = anchor_low
        hi = 1.0
        frac = lo if k_total <= 1 else lo + (hi - lo) * j / (k_total - 1)
        seg = round(frac * n_tower_seg)
        seg = min(max(seg, 1), n_tower_seg)
        return tn[seg]

    cable_ids: list[int] = []
    # 主跨每侧只覆盖 main_cover×Lm：两侧索在跨中留出无索区（实际斜拉桥
    # 的无索区约占主跨 1/5~1/3）。若两侧都铺满全跨，锚点会交错，
    # 同一 x 附近同时有短索与长索，索力沿桥呈锯齿——那不是索力分布，
    # 是布索错误在结果上的投影。
    span_specs = (
        (0, xT1, 0.0, xT1),                                  # 塔1 边跨侧
        (0, xT1, xT1, xT1 + main_cover * main_span),         # 塔1 主跨侧
        (1, xT2, xT2 - main_cover * main_span, xT2),         # 塔2 主跨侧
        (1, xT2, xT2, L_tot),                                # 塔2 边跨侧
    )
    for ti, xT, x_lo, x_hi in span_specs:
        # 该跨的实际段长（节点等分，取跨起点相邻 xs 的差）
        i_lo = min(range(len(xs)), key=lambda i: abs(xs[i] - x_lo))
        seg = (xs[i_lo + 1] - xs[i_lo]) if i_lo + 1 < len(xs) else (x_hi - x_lo)
        picks = pick_even(anchors_for_span(x_lo, x_hi, xT, seg), n_cable)
        # 索按"离塔近 → 塔上锚点低"配对：短索锚得低，长索锚得高（扇形）
        for j, node in enumerate(picks):
            eid = next(cable_iter)
            elements.append(Element3D(id=eid, etype=3,
                                      n1=tower_anchor(ti, j, len(picks)), n2=node))
            cable_ids.append(eid)

    # ---------------------------------------------------------- 约束
    # 悬臂施工必须塔梁固结才能在每个阶段保持稳定，而三维约束不能中途释放。
    # 因此 staged 一律固结，成桥与施工是同一个结构，不在合拢后改成半漂浮。
    use_fixed = bool(staged) or str(system).lower() == "fixed"
    boundaries: list[Boundary3D] = []
    if use_fixed:
        # 塔位主梁节点固结（6 自由度），桥台处竖向+横向支座（纵向滑动）。
        for i, s in enumerate(support_idx):
            if i in (1, 2):                       # 塔位
                boundaries.append(Boundary3D(node=gid(s), dofs=(1, 6)))
            else:                                  # 桥台 x=0 / x=Ltot
                boundaries.append(Boundary3D(node=gid(s), dofs=(2, 3)))
    else:
        # 半漂浮体系（成桥态默认）：4 支座竖向+横向，一端纵向固定。
        for i in support_idx:
            boundaries.append(Boundary3D(node=gid(i), dofs=(2, 3)))   # 双支座体系
        boundaries.append(Boundary3D(node=gid(0), dofs=(1, 1)))        # 纵向固定一端
    for i in range(len(xs)):
        boundaries.append(Boundary3D(node=gid(i), dofs=(4, 4)))    # 扭转定位（单梁线）
    for ti in range(2):
        tn = tower_nids[ti]
        for d in range(1, 7):
            boundaries.append(Boundary3D(node=tn[0], dofs=(d, d)))  # 塔底固结

    # ---------------------------------------------------------- 成桥态工况
    trib_map = {gid(i): trib(i) for i in range(len(xs))}
    tensions = dict(cable_tensions or {})
    method_out = method
    if not tensions and method == "DECK":
        # 按恒载竖向分配：每根索只承担其锚点所辖桥面宽度内的恒载竖向分量。
        # Σ(T·ez) 恒等于 q·L_tot（自洽），且分布随 ez 平滑变化——这是斜拉桥
        # 手算初定索力的标准做法，也是本界面默认。
        model_tmp = ModelSpec3D(
            title=title, nodes=nodes, materials=materials, reals=reals,
            etypes=etypes, elements=elements, boundaries=boundaries, loads=loads)
        tensions = tensions_by_deck_load(model_tmp, q_deck, trib_map, x_sup)
        method_out = "GIVEN"
    # ---------------------------------------------------------- 施工阶段（悬臂施工 + 张拉）
    # staged=True 时不挂 cable_bridge。主跨短于 400 m 走线性阶段，达到 400 m
    # 或写明非线性施工时走共转全量平衡。阶段都写 TIME，徐变曲线写 PHI0，
    # 线性内核忽略龄期，非线性内核才按 φ(t)−φ(上一阶段) 徐变。
    # 成桥态的几何非线性找形与"逐阶段激活单元 + 张拉索力"是两条不同的力学
    # 路线，混在一个 .dat 里会同时出现 *CABLE_BRIDGE 与 *STAGE 两套工况
    # （见 verify_stage_cable 的说明）。成桥目标索力 tensions 仍按同一口径
    # 算出，作为每根索的"施工张拉目标"。
    stages: list[Stage3D] = []
    if staged:
        q1 = q_deck - q2_deck                      # 一期恒载（主梁自重等）
        iT1 = min(range(len(xs)), key=lambda i: abs(xs[i] - xT1))
        iT2 = min(range(len(xs)), key=lambda i: abs(xs[i] - xT2))
        tower1_elems = tower_eids[0]
        tower2_elems = tower_eids[1]
        seg_t = tower_height / n_tower_seg

        # 主梁单元一期恒载（两端各半，与建造器 trib 分配严格等价）
        def deck_loads(idxs: list[int]) -> list[NodalLoad3D]:
            out = []
            for i in idxs:
                w = q1 * (xs[i + 1] - xs[i])
                out.append(NodalLoad3D(node=gid(i), dof=3, value=-w / 2))
                out.append(NodalLoad3D(node=gid(i + 1), dof=3, value=-w / 2))
            return out

        # 塔柱自重（两端各半）
        def tower_loads(ti: int) -> list[NodalLoad3D]:
            out = []
            w = tower_A * dens_conc * G * seg_t
            tn = tower_nids[ti]
            for k in range(n_tower_seg):
                out.append(NodalLoad3D(node=tn[k], dof=3, value=-w / 2))
                out.append(NodalLoad3D(node=tn[k + 1], dof=3, value=-w / 2))
            return out

        node_of = {n.id: n for n in nodes}
        elem_of = {e.id: e for e in elements}

        def anchor_x(cid: int) -> float:
            e = elem_of[cid]
            a, b = node_of[e.n1], node_of[e.n2]
            return (a if a.z < b.z else b).x

        n = n_cable
        groups = {
            "t1s": cable_ids[0:n], "t1m": cable_ids[n:2 * n],
            "t2m": cable_ids[2 * n:3 * n], "t2s": cable_ids[3 * n:4 * n],
        }
        # 每个方向：塔位 x。索按离塔近→远排（建造器已排好），边跨侧锚点 x
        # 递减、主跨侧递增——物理上就是从塔向外悬臂。
        dirs = [("t1s", xT1), ("t1m", xT1), ("t2m", xT2), ("t2s", xT2)]

        active: set[int] = set()      # 已激活主梁单元索引 i

        # 阶段 1：桥塔 + 0 号块（塔两侧各 1 段主梁，4 段）
        zero = [iT1 - 1, iT1, iT2 - 1, iT2]
        stages.append(Stage3D(
            id=1,
            activate=tower1_elems + tower2_elems + [deck_eids[i] for i in zero],
            loads=tower_loads(0) + tower_loads(1) + deck_loads(zero),
        ))
        active.update(zero)

        # 阶段 2..n+1：悬臂第 j 段 + 张拉第 j 对索。每塔"边跨侧 + 主跨侧"
        # 各 1 根，共 4 根对称张拉——单侧张拉会让塔顶受很大不平衡水平力。
        for j in range(n):
            new_elems: list[int] = []
            t_j: dict[int, float] = {}
            for dname, xT in dirs:
                xa = anchor_x(groups[dname][j])
                lo, hi = sorted((xT, xa))
                for i in range(len(xs) - 1):
                    mid = (xs[i] + xs[i + 1]) / 2
                    if lo < mid < hi and i not in active:
                        new_elems.append(i)
                        active.add(i)
                t_j[groups[dname][j]] = tensions[groups[dname][j]]
            stages.append(Stage3D(
                id=2 + j,
                activate=[deck_eids[i] for i in new_elems] + list(t_j.keys()),
                loads=deck_loads(new_elems),
                tensions=t_j,
            ))

        # 合拢：剩余主梁单元一次就位（跨中无索区 + 边跨端部余量）
        rest = [i for i in range(len(xs) - 1) if i not in active]
        stages.append(Stage3D(
            id=2 + n,
            activate=[deck_eids[i] for i in rest],
            loads=deck_loads(rest),
        ))
        active.update(rest)

        # 二期铺装 + 二次调索（成桥态）：先张的索被后张的索带偏后，合拢后
        # 按成桥目标统一补调一轮，是施工闭环。
        q2_loads: list[NodalLoad3D] = []
        if q2_deck > 0:
            for i in range(len(xs) - 1):
                w = q2_deck * (xs[i + 1] - xs[i])
                q2_loads.append(NodalLoad3D(node=gid(i), dof=3, value=-w / 2))
                q2_loads.append(NodalLoad3D(node=gid(i + 1), dof=3, value=-w / 2))
        stages.append(Stage3D(
            id=3 + n,
            loads=q2_loads,
            tensions={cid: tensions[cid] for cid in cable_ids} if retune else {},
        ))
        # 加载龄期在第一段。之后每段加一个周期，含合拢和二期。
        for i, st in enumerate(stages):
            st.time = load_age_days + i * cycle_days

    cables = [CableSpec3D(elem=eid, anchor=0, tension=float(tensions.get(eid, 0.0)))
              for eid in cable_ids]
    cable_bridge = None if staged else CableBridge3D(
        mode=mode, method=method_out if method_out in ("MINENERGY", "RIGID") else "MINENERGY",
        cables=cables,
        min_tension_fraction=min_tension_fraction,
        deck_load=q_deck * L_tot,
        nl_steps=nl_steps, newton=newton, max_iter=max_iter,
    )

    model = ModelSpec3D(
        title=title,
        nodes=nodes,
        materials=materials,
        reals=reals,
        etypes=etypes,
        elements=elements,
        boundaries=boundaries,
        loads=[] if staged else loads,
        stages=stages,
        creep_phi0=(0.0 if staged and creep_rh > 0.0 and creep_fcm > 0.0
                    and (creep_h > 0.0 or deck_hth > 0.0)
                    else (CANTILEVER_CREEP_PHI0 if staged else 0.0)),
        creep_t0=load_age_days if staged else CANTILEVER_LOAD_AGE_DAYS,
        creep_beta_h=CANTILEVER_CREEP_BETA_H,
        creep_power=CANTILEVER_CREEP_POWER,
        creep_rh=creep_rh if staged else 0.0,
        creep_h=creep_h if staged else 0.0,
        creep_fcm=creep_fcm if staged else 0.0,
        shrinkage_ts=shrinkage_ts if staged else 0.0,
        cable_bridge=cable_bridge,
        # 车道：主梁纵向节点序列，按 JTG D60 自动生成 qk/Pk。
        # 索承体系内核在成桥态切线刚度上算活载梁内力包络（见 cable_solver）。
        # 横向布载用横向分布系数法：m = lane_count·lane_reduction·eccentricity
        # 折进纵向影响线包络（单梁模型算不出严格横向影响面，见 model_spec_3d.Lane3D）。
        lanes=[Lane3D(nodes=[gid(i) for i in range(len(xs))], code="JTG_D60",
                      lane_count=lane_count, reduction=lane_reduction,
                      eccentricity=eccentricity)],
    )
    # 供界面/验证脚本读取的派生量（不算模型字段，避免污染 pydantic 契约）
    model_meta = {
        "x_supports": x_sup,
        "cable_ids": cable_ids,
        "n_cable_actual": len(cable_ids),
        "cable_w": cable_w,
        "cable_area": cable_A,
        "total_deck_load": q_deck * L_tot,
        "deck_trib": trib_map,
        "deck_load": q_deck,
        "tension_method": method,
        "n_nodes": len(nodes),
        "n_tower_seg": n_tower_seg,
        "lane_count": lane_count,
        "transverse_distribution": lane_count * lane_reduction * eccentricity,
        "staged": staged,
        "system": "fixed" if use_fixed else "semi",
        "n_stages": len(stages),
        "q2_deck": q2_deck,
        "target_tensions": tensions if staged else {},   # 施工张拉目标（成桥目标索力）
    }

    # ---------------------------------------------------------- 双索面（opt-in）
    # 拓扑镜像而不是在这里重写一套"两片梁 + 双腿 + 横梁 + 悬臂划分"：
    # 两片梁线各承担一半截面与一半恒载、索数量翻倍、横梁随主梁段逐根激活——
    # 这套逻辑 `dual_plane_3d` 已经在悬索/拱上验证过，重复实现只会两处走样。
    # 默认 cable_planes=1 时本段不执行，模型与既有口径逐字节相同。
    if cable_planes == 2:
        from dual_plane_3d import mirror_to_dual_plane

        model, model_meta = mirror_to_dual_plane(
            model, model_meta, B=B, kind="cable_stayed",
            half_real_ids=(1, 2), tower_struts=tower_struts,
            tower_strut_count=tower_strut_count,
            strut_self_weight=bool(strut_self_weight),
            tower_strut_box=(None if tower_strut_box is None
                             else tuple(tower_strut_box)),
            cross_box=cross_box, cross_spacing=cross_spacing,
            cross_deck=cross_deck,
            release_deck_torsion=(True if release_deck_torsion is None
                                  else bool(release_deck_torsion)))
        off, noff = model_meta["elem_offset"], model_meta["node_offset"]
        # 单索面的 cable_ids 只有一片索面，镜像后必须补齐（否则界面/反演
        # 只认 48 根、找不到另 48 根，表现为"分组数少一半"的静默缺失）。
        model_meta["cable_ids"] = list(cable_ids) + [e + off for e in cable_ids]
        model_meta["n_cable_actual"] = len(model_meta["cable_ids"])
        model_meta["deck_trib"] = ({k: v for k, v in trib_map.items()}
                                   | {k + noff: v for k, v in trib_map.items()})
        if staged:
            # 镜像把索力按"两片各一半"分掉，目标索力表同样要跟着改，
            # 否则二次调索会把两倍的目标力压到一根索上。
            model_meta["target_tensions"] = {
                **{e: t * 0.5 for e, t in tensions.items()},
                **{e + off: t * 0.5 for e, t in tensions.items()},
            }
    return model, model_meta


def tensions_by_deck_load(
    model: ModelSpec3D,
    q_deck: float,
    trib_map: dict[int, float] | None = None,
    x_supports: list[float] | None = None,
) -> dict[int, float]:
    """按恒载竖向分配法初定索力：每跨的恒载按索数均分，再除以各索的竖向余弦。

    为什么必须"按跨"而不是"按锚点受荷宽度"
    ----------------------------------------
    早期实现用 T_i = q·trib(锚点)/ez_i，只在**有锚点**的节点上分配。主跨中部
    留出无索区后，那几段梁的 trib 无处分摊，等于宣称"这部分恒载由支座承担"——
    可主跨中部根本没有支座。于是成桥态里 28% 的桥面荷载必须靠主梁自己跨越
    200 m 传到两端，实测预抬高被放大到 992 mm（正常应为数十毫米）。

    现在的做法：每个跨内的恒载（扣掉两端支座断面直接承担的那一半受荷宽度）
    均分给该跨全部拉索，于是 ΣT·ez 精确等于"该跨由索承担的恒载"，荷载有了
    着落，主梁不再被迫跨越整跨。索力仍随 ez 单调变化，符合扇形索面的规律。
    """
    node = {n.id: n for n in model.nodes}
    kind_of = {t.id: t.kind for t in model.etypes}

    cables: list[tuple[int, int, float]] = []      # (elem, 梁侧锚点, ez)
    for e in model.elements:
        if kind_of.get(e.etype) != "CABLE":
            continue
        a, b = (e.n1, e.n2) if node[e.n1].z <= node[e.n2].z else (e.n2, e.n1)
        dz = node[b].z - node[a].z
        if abs(dz) < 1e-9:
            raise ValueError(f"索 {e.id} 两端等高，竖向分量退化")
        na, nb = node[a], node[b]
        L = ((nb.x - na.x) ** 2 + (nb.y - na.y) ** 2 + (nb.z - na.z) ** 2) ** 0.5
        cables.append((e.id, a, dz / L))

    # 退化路径：没给支座位置时按锚点受荷宽度分配（保留给单元测试/旧调用）
    if not x_supports or len(x_supports) < 2:
        out: dict[int, float] = {}
        for eid, a, ez in cables:
            out[eid] = q_deck * (trib_map or {}).get(a, 0.0) / ez
        return out

    node_at_x = {round(n.x, 9): n.id for n in model.nodes}
    out = {}
    spans = list(zip(x_supports[:-1], x_supports[1:]))
    for lo, hi in spans:
        group = [(eid, ez) for eid, a, ez in cables
                 if lo - 1e-9 <= node[a].x <= hi + 1e-9]
        if not group:
            continue
        # 支座断面处的荷载由支座直接承担：该节点 trib 有一半落在本跨
        w_span = q_deck * (hi - lo)
        if trib_map:
            for x_sup in (lo, hi):
                nid = node_at_x.get(round(x_sup, 9))
                if nid is not None:
                    w_span -= q_deck * trib_map.get(nid, 0.0) / 2.0
        each = max(w_span, 0.0) / len(group)
        for eid, ez in group:
            out[eid] = each / ez
    return out


def cable_break_load(cable_area_mm2: float, fpu: float = 1860e6) -> float:
    """单索破断力 N（fpu 默认 1860 MPa 级钢绞线，GB/T 5224）。

    注意：与 suspension_3d.cable_break_load 同名但**面积单位不同**——
    这里入参是 mm²，悬索主缆那边是 m²，跨模块调用别混。
    """
    return cable_area_mm2 * 1e-6 * fpu
