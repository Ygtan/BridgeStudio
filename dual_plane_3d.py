"""dual_plane_3d.py — 单索面 3D 模型 → 双索面 3D 模型的通用镜像。

为什么是镜像而不是改三个建造器
------------------------------
三个 3D 建造器（斜拉 / 悬索 / 拱）当前都是单索面：所有节点 y=0，主梁一条线。
若直接在建造器里铺开双索面，三处都要重复「双梁线 + 横梁 + 双塔/双拱肋 +
双索面 + 荷载分半 + 阶段映射」，且默认路径会被迫改签名。这里改为**在建造器
返回之后**做一次镜像：建造器保持原样，默认逐字节不变；只有显式 opt-in
（`cable_planes=2`）才调用本模块。

几何假设
--------
- 输入模型所有节点位于 y=0（单索面）；输出把原节点移到 y=-B/2，镜像节点
  放到 y=+B/2。若输入节点本就有 y 偏移，按 y±B/2 处理，同样成立。
- **主梁截面分半**：两条梁线各承担一半截面与一半恒载，总量守恒。
- 索 / 吊杆 / 拱肋**截面不分半**，数量翻倍（双索面本来就是两套索）。
- 单索面为消除平面外机构而加的纯横向约束 ``dofs=(2,2)`` 在双索面时取消：
  两片索面 + 横梁本身提供横向刚度；支座处的 (2,3) 约束保留。
- 横梁在梁线节点 x 处连接左右两侧，截面默认取主梁的一半、两向弯曲刚度均
  给出。**这个默认值只是"半个主梁箱"的简化**，不是真实横梁截面：
  真实横梁是独立的小箱/工字梁（高 1~2 m、宽 0.5~1 m），而主梁半截面往
  往大一个量级。要按真实横梁标定就传 `cross_box=(b,h,tf,tw)`（箱形截面，
  由 `grillage_3d.box_section` 算 A/IY/J，弱轴 IZ 按同一箱形解析式算），
  再按 `cross_spacing`（真实横梁间距 m）折算等效根数
  `n = 模型横梁间距 / cross_spacing`——模型每个梁线节点只放一根横梁，
  真实桥在这个间距里往往有 n 根。**默认 `None` = 不折算**，既有归档逐
  字节不变。
- **桥面板是横梁的上翼缘**（`cross_deck=(tt, bt)`）：真实横向分配靠的就是
  这块板，裸横梁比旧口径的「主梁半截面」软一个量级（偏载差 44.6→93.4 mm）。
  组合截面按 `_t_section` 算，板的面内惯性矩 `tt·bt³/12` 不能省；`bt` 是
  每道横梁分到的板宽，折算后不得超过模型横梁间距（否则一报板被重复计入）。
  默认 `None` = 只用裸箱形截面，既有归档逐字节不变。
- 塔柱（斜拉/悬索）默认镜像成**两根独立柱**，不自动加横撑——凡是"两腿"
  的拓扑都靠镜像得到，横撑位置是设计参数，由 `tower_struts=(0.5,0.75,1.0)`
  显式开启（默认 `None`，既有归档逐字节不变）。横撑自重按 `A·ρ·g·B` 以
  节点力写进它的激活阶段（`strut_self_weight=False` 才回到"横撑没重量"）。
- 拱肋（拱桥）默认镜像成**两片互不联系的平行拱肋**，仅这一点就足以让
  单索面的 `(2,2)`/`(4,4)` 人为约束必须留着（删了早期阶段两片肋互不牵连、
  矩阵奇异）。真实拱桥两片拱肋之间必有横撑（K 撑/一字撑），由
  `rib_braces=True` 在建好的拱肋节点上逐站加横撑；有了横撑才允许删掉
  `(2,2)` 平面外定位、解除主梁 `(4,4)` 扭转定位（见 `rib_braces` 说明）。
  形式由 `rib_brace_form` 选：`"single"`（一字撑）或 `"X"`（一字撑 +
  相邻两站一对交叉斜撑，斜撑可另给 `rib_brace_diag_box`）；`"K"` 未实现
  并明确报错（中间节点的平面外转角无刚度，无图纸不臆造拓扑）。

单位：m / N / Pa。
"""

from __future__ import annotations

import copy
import math
from typing import Any

from model_spec_3d import (
    Boundary3D,
    CableBridge3D,
    CableSpec3D,
    ElemLoad3D,
    Element3D,
    ElemTypeDef3D,
    Influence3D,
    Lane3D,
    ModelSpec3D,
    Node3D,
    NodalLoad3D,
    SelfWeight3D,
    SuspPlane3D,
)
from grillage_3d import box_section

#: 重力加速度（横撑自重用；与 arch_3d.G / 建造器荷载口径一致）
G = 9.81

#: 半截面字段：A / 惯性矩 / 截面模量 / 线质量。ISTRN（应变）、W（索重）、
#: HTH（理论厚度）不是"按条数分半"的量，保持不变。
_HALVE_FIELDS = (
    "A", "IY", "IZ", "J", "WT", "WB", "WY", "WTORS", "IW", "AW", "ADDMASS",
)


def _max_id(items: list[Any], default: int = 0) -> int:
    return max((int(getattr(x, "id")) for x in items), default=default)


def _planeout_nodes(boundaries: list[Boundary3D]) -> set[int]:
    """只挑出「节点上**仅有一个**纯 dof2 约束」的节点。

    锚碇节点通常有 (1,1)~(6,6) 六个独立约束，其中也含 (2,2)——那个不能删，
    否则主缆端节点不再全约束，内核会按「主缆没挂上锚碇」报错。支座 (2,3)
    也不是。只有孤立的 (2,2) 才是单索面为消除平面外机构加的人为约束。
    """
    by_node: dict[int, list[Boundary3D]] = {}
    for b in boundaries:
        by_node.setdefault(b.node, []).append(b)
    out: set[int] = set()
    for nid, bs in by_node.items():
        if len(bs) != 1:
            continue
        b = bs[0]
        if (tuple(b.dofs) == (2, 2)
                and abs(b.value) < 1e-12 and b.k == 0.0):
            out.add(nid)
    return out


def _box_iz(b: float, h: float, tf: float, tw: float) -> float:
    """箱形截面绕**竖轴**（弱轴）的惯性矩 m⁴。

    ``grillage_3d.box_section`` 只给竖向弯曲的 ``IY``（竖向为高度方向）与
    扭转 ``J``；横梁的横向弯曲（水平面内）要用弱轴 IZ，它没有现成函数。
    这里按同一薄壁箱形假设直接积分：上下翼缘各 ``b×tf``、两道腹板各
    ``tw×hw``，绕竖向形心轴取 ``∫y²dA``。
    """
    hw = h - 2.0 * tf
    return (tf * b ** 3 / 6.0                     # 上下翼缘（各 b×tf，两道）
            + hw * tw ** 3 / 6.0                  # 腹板自身（tw 为窄边）
            + 0.5 * hw * tw * (b - tw) ** 2)      # 腹板移轴项（±(b-tw)/2）


def _t_section(
    b: float, h: float, tf: float, tw: float, bt: float, tt: float,
) -> dict[str, float]:
    """横梁 **+ 桥面板有效翼缘** 的组合截面（板作上翼缘、板顶与箱顶齐平）。

    为什么需要它
    ------------
    `cross_box` 给的是**裸横梁**（0.6×2.0 m 的小箱，A≈0.066 m²）。真实桥面
    是「横梁 + 桥面板协同」：板铺在横梁顶部、宽度远大于梁宽，作上翼缘参与
    横向弯曲，正是它把两侧主梁之间的竖向荷载横向摊开。只用裸横梁会把桥面的
    横向刚度算小一个量级（偏载差异挠度 44.6 → 93.4 mm，软 2.09 倍）——那
    恰恰是旧口径「主梁半截面」一直在替桥面板承担的那份刚度。

    几何：总高 ``h`` 不变，桥面板占顶部 ``tt``、横梁底板占底部 ``tf``、两道
    腹板夹在中间（净高 ``hw = h - tf - tt``），上翼缘宽度取 ``bt``。
    桥面板自身绕**竖轴**的惯性矩 ``tt·bt³/12`` 就是面内"横隔"作用，不能省。

    ``bt == b`` 时退化为普通单箱（与 `box_section` 分支同样的力学模型）。

    Returns：A / IY（竖向弯曲）/ IZ（水平弯曲）/ J（Bredt）/ WT / WB / AW，
    另附 ``YC``（形心到下缘）、``HW``（腹板净高）。
    """
    hw = h - tf - tt
    if hw <= 0.0:
        raise ValueError(
            f"桥面板厚度 {tt:g} m + 横梁底板厚 {tf:g} m 已占满梁高 {h:g} m"
            f"（腹板净高 {hw:g} ≤ 0）")
    a_top, a_bot, a_web = bt * tt, b * tf, 2.0 * hw * tw
    a = a_top + a_bot + a_web
    z_top = h - 0.5 * tt               # 桥面板形心
    z_bot = 0.5 * tf                   # 横梁底板形心
    z_web = 0.5 * (tf + h - tt)        # 腹板形心
    yc = (a_top * z_top + a_bot * z_bot + a_web * z_web) / a
    iy = (a_top * (z_top - yc) ** 2 + bt * tt ** 3 / 12.0
          + a_bot * (z_bot - yc) ** 2 + b * tf ** 3 / 12.0
          + a_web * (z_web - yc) ** 2 + 2.0 * tw * hw ** 3 / 12.0)
    iz = (tt * bt ** 3 / 12.0                      # 桥面板（面内横向弯曲）
          + tf * b ** 3 / 12.0                     # 横梁底板
          + hw * tw ** 3 / 6.0                     # 腹板自身（两道）
          + 0.5 * hw * tw * (b - tw) ** 2)         # 腹板移轴（±(b-tw)/2）
    # 扭转：闭合框 Bredt，顶板换成桥面板（厚 tt、宽 bt）
    a0 = (b - tw) * hw
    perim = ((bt - tw) / tt + (b - tw) / tf + 2.0 * hw / tw)
    j = 4.0 * a0 * a0 / perim if perim > 0.0 else 0.0
    return {
        "A": a, "IY": iy, "IZ": iz, "J": j,
        "WT": iy / (h - yc), "WB": iy / yc, "AW": a_web,
        "YC": yc, "HW": hw,
    }


def _cross_section(
    cross_box: tuple[float, float, float, float] | None,
    lump: float,
    cross_deck: tuple[float, float] | None = None,
    panel: float | None = None,
) -> tuple[dict[str, float] | None, dict[str, Any]]:
    """真实横梁截面 → 实常数字段（``None`` = 沿用"主梁半截面"旧口径）。

    返回 ``(字段, 附加说明)``。``cross_deck=(tt, bt)`` 给桥面板厚度与有效翼缘
    宽度时，按 `_t_section` 把板并入上翼缘；否则按裸箱形截面（`box_section`，
    弱轴由 `_box_iz` 补）。
    """
    if cross_box is None:
        if cross_deck is not None:
            raise ValueError(
                "cross_deck 需要同时给 cross_box：桥面板是横梁的上翼缘，"
                "没有横梁截面就无从组合（旧口径的横梁是「主梁半截面」）")
        return None, {}
    try:
        b, h, tf, tw = (float(v) for v in cross_box)
    except (TypeError, ValueError) as exc:
        raise ValueError(
            f"cross_box 必须是 (b, h, tf, tw) 四个正数（m），收到 {cross_box!r}"
        ) from exc
    if not (b > 0.0 and h > 0.0 and tf > 0.0 and tw > 0.0):
        raise ValueError(f"cross_box 的 b/h/tf/tw 必须全为正数，收到 {cross_box!r}")
    if h - 2.0 * tf <= 0.0:
        raise ValueError(
            f"cross_box 高度 {h:g} m 不足以容纳上下翼缘 2×{tf:g} m（腹板净高 ≤0）")
    if b - 2.0 * tw <= 0.0:
        raise ValueError(
            f"cross_box 宽度 {b:g} m 不足以容纳两道腹板 2×{tw:g} m（翼缘净宽 ≤0）")
    if not (lump > 0.0):
        raise ValueError(f"横梁等效根数必须为正，收到 {lump!r}")

    if cross_deck is None:
        sec = box_section(b, h, tf, tw)
        fields = {
            "A": sec["A"], "IY": sec["IY"],
            "IZ": _box_iz(b, h, tf, tw),
            "J": sec["J"], "WT": sec["WT"], "WB": sec["WB"], "AW": sec["AW"],
        }
        return ({k: float(v) * lump for k, v in fields.items()},
                {"deck": None, "y_c": h / 2.0, "hw": h - 2.0 * tf,
                 "A_bare": sec["A"]})

    try:
        tt, bt = (float(v) for v in cross_deck)
    except (TypeError, ValueError) as exc:
        raise ValueError(
            f"cross_deck 必须是 (桥面板厚度, 有效翼缘宽度) 两个正数（m），"
            f"收到 {cross_deck!r}") from exc
    if not (tt > 0.0 and bt > 0.0):
        raise ValueError(
            f"cross_deck 的板厚/有效翼缘宽度必须全为正数，收到 {cross_deck!r}")
    if bt < b:
        raise ValueError(
            f"cross_deck 有效翼缘宽度 {bt:g} m 小于横梁宽度 {b:g} m——"
            f"桥面板作上翼缘时必须比梁宽（板宽小于梁宽说明参数写反了）")
    # 桥面板按「每道横梁一根有效翼缘」计入，折算 n 根后不能超过模型横梁间距，
    # 否则同一块板被相邻两道横梁重复叠加（刚度虚高且看不出来）。
    if panel is not None and bt * lump > panel * (1.0 + 1e-9):
        raise ValueError(
            f"桥面板被重复计入：有效翼缘 {bt:g} m × 折算 {lump:.3f} 根 = "
            f"{bt * lump:.3f} m > 模型横梁间距 {panel:.3f} m。"
            f"请把 bt 取小（每道横梁实际分到的板宽）或增大 cross_spacing")
    sec = _t_section(b, h, tf, tw, bt, tt)
    return ({k: float(sec[k]) * lump
             for k in ("A", "IY", "IZ", "J", "WT", "WB", "AW")},
            {"deck": (tt, bt), "y_c": sec["YC"], "hw": sec["HW"],
             "A_bare": box_section(b, h, tf, tw)["A"]})


def _median_panel(
    elems: list[Element3D],
    deck_etypes: set[int],
    node_by_id: dict[int, Node3D],
) -> float:
    """模型横梁间距（梁线相邻节点 x 间距的中位数）m。

    用中位数而不是均值：多跨桥的边跨/主跨分段长度常常差一位，均值会被
    "最长的那一段"拉偏，而横梁折算只需要典型间距。
    """
    xs = sorted({round(float(node_by_id[nd].x), 9)
                 for e in elems if e.etype in deck_etypes
                 for nd in (e.n1, e.n2) if nd in node_by_id})
    gaps = sorted(x2 - x1 for x1, x2 in zip(xs, xs[1:]) if x2 - x1 > 1e-9)
    if not gaps:
        raise ValueError(
            "cross_spacing 需要模型里至少两站梁线节点才能定出横梁间距；"
            f"实得梁线节点 x={xs[:5]}…（共 {len(xs)} 个）")
    return gaps[len(gaps) // 2]


def _add_tower_struts(
    out: ModelSpec3D,
    node_off: int,
    deck_nodes: set[int],
    fractions: tuple[float, ...],
    first_stage_of_node: dict[int, int],
    *,
    count: int | None = None,
    self_weight: bool = True,
    strut_box: tuple[float, float, float, float] | None = None,
) -> dict[str, Any]:
    """在镜像后的两肢塔柱之间加横撑（就地追加单元，返回登记信息 + 自重）。

    为什么必须"命中实际标高"而不是就近取
    ------------------------------------
    横撑位置是设计参数（0.5H / 0.75H / 1.0H）。若允许就近吸附，某座塔的
    实际节点标高差半段时会把横撑放到 0.47H 的位置，图上看不出来、刚度
    却变了。因此命中不了就当场报错，并列出该塔的实际标高——宁可让调用者
    改参数，也不静默移位置。

    成撑条件（同时满足）：两个节点是镜像对、都不是主梁节点、x 与 z 逐位相等。

    自重（`self_weight`，默认开）
    -----------------------------
    按 ``A·ρ·g·L``（L = 两肢塔柱的横向间距 = 桥面全宽）算一根的总重、两端各
    一半写成节点力，并登记到横撑自己的激活阶段。斜拉/悬索建造器的荷载全部
    是显式节点力（`q_deck`），不补这一项就等于「横撑没有重量」——与拱肋
    横撑同一口径（那里漏了 1.842 MN，这里是同量级的问题，只是塔柱数量少）。
    """
    by_id = {n.id: n for n in out.nodes}
    left_ids = sorted(n.id for n in out.nodes if n.id < node_off)
    pairs = [(i, i + node_off) for i in left_ids if (i + node_off) in by_id]

    beam_etypes = {t.id for t in out.etypes
                   if str(getattr(t, "kind", "")).startswith("BEAM")}
    # 塔肢 = **竖直梁单元的端点**。只按"镜像对 + 非主梁节点"筛是不够的：
    # 悬索的主缆/吊索节点同样是镜像对、也不在主梁上，会被认成塔肢，
    # 于是 h_max 变成索的标高、横撑可能被放到索节点之间（不报错、但是错的结构）。
    vertical: set[int] = set()
    for e in out.elements:
        if e.etype not in beam_etypes:
            continue
        a, b = by_id[e.n1], by_id[e.n2]
        if abs(a.x - b.x) <= 1e-9 and abs(a.y - b.y) <= 1e-9 \
                and abs(a.z - b.z) > 1e-9:
            vertical.update((e.n1, e.n2))

    # 塔肢节点对按 (x, z) 归组：同一座塔的同一标高只有一个镜像对
    legs: dict[tuple[float, float], tuple[int, int]] = {}
    for a, b in pairs:
        na, nb = by_id[a], by_id[b]
        if a not in vertical or b not in vertical:
            continue
        if a in deck_nodes or b in deck_nodes or na.z <= 1e-9:
            continue
        if abs(na.z - nb.z) > 1e-6 or abs(na.x - nb.x) > 1e-6:
            continue
        legs[(round(na.x, 6), round(na.z, 6))] = (a, b)
    if not legs:
        raise ValueError(
            "tower_struts 需要竖直塔肢节点（竖直梁单元的镜像对、非主梁节点、"
            "z>0），模型里一个也没有")

    h_max = max(z for _, z in legs)
    tol = max(1e-6, 1e-6 * h_max)

    # 横撑沿用塔肢的**梁**单元类型（同材料同实常数），由几何反查而不是假定 id。
    # 只认 BEAM/BEAM7：悬索的塔节点上还挂着 CABLE（主缆），若按"第一个碰到的
    # 单元"取类型，横撑会被写成一根索——不报错、但它是只受拉的。
    beam_etypes = {t.id for t in out.etypes
                   if str(getattr(t, "kind", "")).startswith("BEAM")}
    elem_of_node: dict[int, int] = {}
    for e in out.elements:
        if e.etype not in beam_etypes:
            continue
        for nd in (e.n1, e.n2):
            if nd in deck_nodes:
                continue
            elem_of_node.setdefault(nd, e.id)
    etype_of = {e.id: e.etype for e in out.elements}
    etype_by_id = {t.id: t for t in out.etypes}

    def _area_dens(etype_id: int) -> tuple[float, float]:
        et = etype_by_id[etype_id]
        real = next((r for r in out.reals if r.id == et.real), None)
        mat = next((m for m in out.materials if m.id == et.mat), None)
        return (float(getattr(real, "A", 0.0)) if real is not None else 0.0,
                float(getattr(mat, "dens", 0.0)) if mat is not None else 0.0)

    # ---- 横撑独立截面（opt-in）：沿用塔肢的 kind / 材料，只换实常数 ----
    # 为什么不默认这样：真实横撑截面是设计参数，没有图纸时不猜；沿用塔肢
    # 是"两腿同截面"的旧口径。但**沿用的代价很大**——塔肢是 3×4.5 m 的
    # 混凝土柱（折半 6.75 m²），12 m 长的同截面横撑单根自重就有 1.99 MN，
    # 6 根合计 11.9 MN ≈ 桥面恒载（36 MN）的 1/3，绝不是"可忽略"量级。
    strut_etype_id = 0
    strut_ereal_id = 0
    if strut_box is not None:
        sec, _extra = _cross_section(tuple(strut_box), 1.0)
        if sec is None:
            raise ValueError(f"tower_strut_box 无效：{strut_box!r}")
        any_leg = min(elem_of_node.values())
        leg_et = etype_by_id[etype_of[any_leg]]
        leg_real = next((r for r in out.reals if r.id == leg_et.real), None)
        if leg_real is None:
            raise ValueError(
                f"塔肢单元类型 {leg_et.id} 指向不存在的实常数 {leg_et.real}，"
                f"无法为横撑派生截面")
        real = copy.deepcopy(leg_real)
        real.id = _max_id(out.reals) + 1
        for f, v in sec.items():
            setattr(real, f, float(v))
        real.ISTRN = 0.0
        real.W = 0.0
        real.WTORS = 0.0
        out.reals.append(real)
        strut_ereal_id = int(real.id)
        strut_etype_id = _max_id(out.etypes) + 1
        new_et = ElemTypeDef3D(
            id=strut_etype_id, kind=leg_et.kind,
            mat=leg_et.mat, real=real.id)
        out.etypes.append(new_et)
        # etype_by_id 是上面建的快照，新类型必须补进去——否则下面按 id 取
        # 单元类型会 KeyError（`_area_dens` 直接查表）。
        etype_by_id[strut_etype_id] = new_et

    next_id = _max_id(out.elements) + 1
    strut_ids: list[int] = []
    by_stage: dict[int, list[int]] = {}
    loads: dict[int, list[NodalLoad3D]] = {}
    plain: list[NodalLoad3D] = []
    weights: list[float] = []
    lengths: list[float] = []
    z_hit: list[float] = []
    area = dens = 0.0

    # 两种定位方式，产出同一份 ``targets``（(x, z) 列表，顺序即建撑顺序）：
    # ① fractions：按高度比命中（参数化建造器在用，比例是设计参数）；
    # ② count：按该塔**实际节点标高等分**取 n 道（含塔顶）。
    # 为什么需要 ②：NL 路径的塔分段数由建造器决定（斜拉 12 层 / 悬索 `tp`
    # 若干层），写死 (0.5, 0.75, 1.0) 时 0.75 可能落在**没有节点**的位置，
    # 只能报错；而"就近吸附"是明确禁止的（见上）。按道数等分既不用知道
    # 段数、也永远命中真实标高，"塔柱横梁 3 道"本来也是设计语言。
    if fractions and count is not None:
        raise ValueError(
            "tower_struts 与 tower_strut_count 只能给一个：前者按高度比逐道"
            "指定，后者按塔节点等分自动取")
    if count is not None:
        n = int(count)
        if n < 0:
            raise ValueError(f"tower_strut_count 不能为负，收到 {count!r}")
        by_tower: dict[float, list[float]] = {}
        for (x, z) in legs:
            by_tower.setdefault(x, []).append(z)
        targets = []
        for x in (sorted(by_tower) if n else []):
            zs = sorted(z for z in by_tower[x] if z > 1e-9)
            if n > len(zs):
                raise ValueError(
                    f"tower_strut_count={n} 超过该塔的可用节点层数 "
                    f"{len(zs)}（标高 {zs}）")
            # 等分取 n 道、**含塔顶**：k 道的位置 = 第 (k+1)/n 处的节点
            idx = {max(0, round((k + 1) * len(zs) / n) - 1) for k in range(n)}
            if len(idx) != n:
                raise ValueError(
                    f"tower_strut_count={n} 在 {len(zs)} 层上取不出 {n} 道互不"
                    f"相同的标高，请减少道数或先加密塔分段")
            targets.extend((x, zs[i]) for i in sorted(idx))
    else:
        targets = []
        for f in fractions:
            z_t = float(f) * h_max
            hit = sorted((x, z) for (x, z) in legs if abs(z - z_t) <= tol)
            if not hit:
                raise ValueError(
                    f"横撑高度比 {f:g}（= {z_t:.3f} m）在该模型上无对应节点标高；"
                    f"可用标高：{sorted({z for _, z in legs})}")
            targets.extend(hit)

    for key in targets:
        a, b = legs[key]
        if a not in elem_of_node:
            raise ValueError(f"塔肢节点 {a} 上没有梁单元，无法确定横撑单元类型")
        if strut_etype_id:
            etype_id = strut_etype_id
        else:
            etype_id = etype_of[elem_of_node[a]]
        out.elements.append(Element3D(id=next_id, etype=etype_id, n1=a, n2=b))
        strut_ids.append(next_id)
        st = max(first_stage_of_node.get(a, 0),
                 first_stage_of_node.get(b, 0))
        if st:
            by_stage.setdefault(st, []).append(next_id)
        length = abs(float(by_id[a].y) - float(by_id[b].y))
        lengths.append(length)
        area, dens = _area_dens(etype_id)
        w = area * dens * G * length if self_weight else 0.0
        if w > 0.0:
            pair = [
                NodalLoad3D(node=a, dof=3, value=-w / 2.0),
                NodalLoad3D(node=b, dof=3, value=-w / 2.0),
            ]
            if st:
                loads.setdefault(st, []).extend(pair)
            elif out.stages:
                # 有阶段表却查不到激活阶段 = 节点真不在任何阶段的激活清单里，
                # 这是建造器与镜像的不一致，不能静默把自重丢掉。
                raise ValueError(
                    f"塔柱横撑（x={by_id[a].x:g}、z={by_id[a].z:g}）两端不在"
                    f"任何阶段的激活清单里，自重无处安放")
            else:
                # 无阶段的成桥态模型（`staged=False`）：荷载就是顶层 `loads`，
                # 横撑自重直接按成桥恒载加进去。**不能分半**——两端节点都已是
                # 镜像后的节点，两端各半已经是"一根横撑"的全部重量。
                plain.extend(pair)
        weights.append(w)
        next_id += 1
        z_hit.append(key[1])
    return {
        "ids": strut_ids,
        "by_stage": by_stage,
        "plain": plain,
        "z": sorted(set(z_hit)),
        "loads": loads,
        "weights": weights,
        "lengths": lengths,
        "A": area,
        "dens": dens,
        "real_id": (int(strut_ereal_id) if strut_etype_id else 0),
        "etype_id": int(strut_etype_id),
    }


def _normalize_brace_form(form: str) -> str:
    """横撑形式归一：``"single"``（一字撑）/ ``"X"``（一字撑 + 交叉斜撑）。

    ``"K"`` 一律拒绝并说明理由（见 `_add_rib_braces` 的登记说明）。
    """
    key = str(form).strip().lower()
    if key in ("k", "k撑", "k式", "k形", "k-frame", "kframe"):
        raise ValueError(
            "rib_brace_form='K' 未实现（如实登记，不臆造拓扑）：K 撑需要一个"
            "只连平面内三根杆的中间节点，该节点的平面外转角没有任何刚度，"
            "会直接把矩阵带成奇异/病态；真实 K 撑靠节点板把斜杆与相邻横撑"
            "连成空间框架，没有设计图纸不能凭空指定杆件连法。"
            "可用 'single'（一字撑，默认）或 'X'（一字撑 + 交叉斜撑）")
    if key in ("single", "一字", "一字撑", "plain"):
        return "single"
    if key in ("x", "交叉", "交叉撑", "cross", "x撑", "x-brace"):
        return "X"
    raise ValueError(
        f"rib_brace_form 只能是 'single'（一字撑）或 'X'（交叉斜撑），"
        f"收到 {form!r}")


def _add_rib_braces(
    out: ModelSpec3D,
    node_off: int,
    rib_ids: list[int],
    *,
    step: int,
    skip_ends: bool,
    brace_box: tuple[float, float, float, float],
    first_stage_of_node: dict[int, int],
    form: str = "single",
    diag_box: tuple[float, float, float, float] | None = None,
) -> dict[str, Any]:
    """两片拱肋之间按站加横撑（就地追加单元 + 自重节点力）。

    为什么必须按"拱肋节点清单"而不是像塔肢那样按几何反查
    ------------------------------------------------------
    塔肢是竖直的，`_add_tower_struts` 靠"竖直梁单元的端点"就能认出来。
    拱肋沿抛物线，倾斜角处处不同，没有可用的几何指纹；而"镜像对 + z>0 +
    非主梁"又会把悬索的索节点、拱桥的扣索锚点一起收进来。因此拱肋节点
    必须由建造器给出（`arch_3d` 的派生量 `arch_node_ids`），本函数只校验
    镜像侧确实存在同号偏移节点。

    单元类型：**另建一个实常数 + 单元类型**，`kind`/材料沿用拱肋的梁单元，
    截面取 `brace_box=(b,h,tf,tw)`。为什么不直接沿用拱肋实常数：500 m 钢箱
    拱的拱肋箱是 5×7 m、板厚 45 mm、A≈0.79 m²，15 道 24 m 的等强横撑自重就有
    约 31 MN，与两片拱肋自身的总重同量级——等于凭空把拱圈压重一倍。真实
    横撑是独立的小箱（高 1~2.5 m、板厚 16~24 mm，A≈0.1~0.3 m²），所以截面
    必须由调用方显式给，不能"等强"猜。

    形式（`form`）
    --------------
    ``single``
        每站一道水平一字撑（默认）。
    ``X``
        一字撑 + **交叉斜撑**：每相邻两站之间加一对斜杆（左肋站 i → 右肋
        站 i+1、右肋站 i → 左肋站 i+1），把两片肋连成桁架式横向联系。
        真实的斜撑通常比横撑细（受力以轴力为主），可用 `diag_box` 单独给
        截面；不给则与横撑同截面。
    ``K``
        **未实现**，理由见 `_normalize_brace_form`（中间节点的平面外转角
        无刚度，且无图纸不能指定杆件连法）。

    自重按 `A·ρ·g·L`（L = 两片肋的横向间距 = 桥面全宽；斜撑用斜长）以
    **节点力**形式写入各自单元的激活阶段：拱桥模型的荷载全部是显式节点力
    （`build_arch_3d` 不写 `*SELF_WEIGHT`），不补这一项就等于"横撑没有重量"。
    """
    if step < 1:
        raise ValueError(f"rib_brace_step 必须 ≥1，收到 {step!r}")
    form = _normalize_brace_form(form)
    by_id = {n.id: n for n in out.nodes}
    missing = [i for i in rib_ids if i not in by_id or (i + node_off) not in by_id]
    if missing:
        raise ValueError(
            f"rib_braces 需要的拱肋节点 {missing[:5]}…（共 {len(missing)} 个）"
            "在镜像模型里没有同号偏移的镜像节点；"
            "请确认传入的是**未镜像侧**的拱肋节点 id")
    rib_set = set(rib_ids)

    beam_etypes = {t.id for t in out.etypes
                   if str(getattr(t, "kind", "")).startswith("BEAM")}
    rib_etype = next((e.etype for e in out.elements
                      if e.etype in beam_etypes
                      and e.n1 in rib_set and e.n2 in rib_set), None)
    if rib_etype is None:
        raise ValueError(
            "rib_braces 找不到「两端都是拱肋节点」的梁单元，无法确定横撑类型")
    base_etype = next(t for t in out.etypes if t.id == rib_etype)
    base_real = next((r for r in out.reals if r.id == base_etype.real), None)
    if base_real is None:
        raise ValueError(f"拱肋单元类型 {rib_etype} 指向不存在的实常数 {base_etype.real}")
    mat = next((m for m in out.materials if m.id == base_etype.mat), None)
    dens = float(getattr(mat, "dens", 0.0)) if mat is not None else 0.0

    def _make(sec_box: tuple[float, float, float, float], what: str
              ) -> tuple[int, int, dict[str, float]]:
        sec, _extra = _cross_section(tuple(sec_box), 1.0)
        if sec is None:
            raise ValueError(f"{what} 无效：{sec_box!r}")
        real = copy.deepcopy(base_real)
        real.id = _max_id(out.reals) + 1
        for f, v in sec.items():
            setattr(real, f, float(v))
        real.ISTRN = 0.0
        real.W = 0.0
        real.WTORS = 0.0
        out.reals.append(real)
        etype_id = _max_id(out.etypes) + 1
        out.etypes.append(ElemTypeDef3D(
            id=etype_id, kind=base_etype.kind,
            mat=base_etype.mat, real=real.id))
        return real.id, etype_id, sec

    brace_real_id, brace_etype_id, brace_sec = _make(brace_box, "rib_brace_box")
    area = float(brace_sec["A"])

    if not out.stages:
        raise ValueError(
            "rib_braces 需要施工阶段：横撑自重按节点力写进它的激活阶段，"
            "模型没有 *STAGE 时无处安放（不静默丢掉自重）")

    idx = list(range(len(rib_ids)))
    if skip_ends:
        idx = idx[1:-1]
    idx = idx[::step]

    next_id = _max_id(out.elements) + 1
    brace_ids: list[int] = []
    by_stage: dict[int, list[int]] = {}
    stations: list[int] = []
    loads: dict[int, list[NodalLoad3D]] = {}
    weights: list[float] = []

    def _emit(a: int, b: int, etype_id: int, a_area: float, length: float,
              label: str, stage_map: dict[int, list[int]]
              ) -> tuple[int, float, int]:
        """加一根杆 + 它的自重；返回 (单元 id, 自重 N, 归属阶段)。

        `stage_map` 由调用方给（横撑 / 斜撑各一张）：两张表混在一起会让
        同一根斜撑在阶段里被激活两次——内核不报错，但刚度矩阵被重复装配。
        """
        nonlocal next_id
        st = max(int(first_stage_of_node.get(a, 0)),
                 int(first_stage_of_node.get(b, 0)))
        if st <= 0:
            raise ValueError(
                f"{label} 的节点 {a}/{b} 不在任何阶段的激活清单里"
                f"（起重阶段未知），无法确定归属阶段")
        out.elements.append(Element3D(id=next_id, etype=etype_id, n1=a, n2=b))
        stage_map.setdefault(st, []).append(next_id)
        w = a_area * dens * G * length
        if w > 0.0:
            loads.setdefault(st, []).extend([
                NodalLoad3D(node=a, dof=3, value=-w / 2),
                NodalLoad3D(node=b, dof=3, value=-w / 2),
            ])
        eid = next_id
        next_id += 1
        return eid, w, st

    for i in idx:
        a = rib_ids[i]
        b = a + node_off
        length = abs(float(by_id[a].y) - float(by_id[b].y))
        if length <= 1e-9:
            raise ValueError(
                f"拱肋节点 {a} 与其镜像 {b} 的 y 坐标相同（{by_id[a].y:g}），"
                "横撑长度 0——镜像模型的两片肋没有分开")
        eid, w, _st = _emit(a, b, brace_etype_id, area, length,
                            "拱肋横撑", by_stage)
        brace_ids.append(eid)
        stations.append(a)
        weights.append(w)

    # ---- 交叉斜撑（form="X"）：相邻两站之间一对 ----
    diag_ids: list[int] = []
    diag_by_stage: dict[int, list[int]] = {}
    diag_weights: list[float] = []
    diag_lengths: list[float] = []
    diag_real_id = diag_etype_id = 0
    diag_area = diag_IY = diag_IZ = 0.0
    if form == "X":
        diag_real_id, diag_etype_id, diag_sec = _make(
            diag_box if diag_box is not None else brace_box, "rib_brace_diag_box")
        diag_area = float(diag_sec["A"])
        diag_IY = float(diag_sec["IY"])
        diag_IZ = float(diag_sec["IZ"])
        for i, j in zip(idx, idx[1:]):
            a, b = rib_ids[i], rib_ids[j]
            na, nb = by_id[a], by_id[b]
            dx = float(nb.x) - float(na.x)
            dz = float(nb.z) - float(na.z)
            dy = float(by_id[b + node_off].y) - float(na.y)
            length = math.sqrt(dx * dx + dy * dy + dz * dz)
            if length <= 1e-9:
                raise ValueError(f"拱肋节点 {a}→{b} 的斜撑长度 0，无法建模")
            # 左肋站 i → 右肋站 j，及右肋站 i → 左肋站 j（一对交叉）
            for a2, b2 in ((a, b + node_off), (a + node_off, b)):
                eid, w, _st = _emit(a2, b2, diag_etype_id, diag_area, length,
                                    "拱肋斜撑", diag_by_stage)
                diag_ids.append(eid)
                diag_weights.append(w)
                diag_lengths.append(length)

    return {
        "ids": brace_ids,
        "by_stage": by_stage,
        "stations": stations,
        "loads": loads,
        "weights": weights,
        "real_id": brace_real_id,
        "etype_id": brace_etype_id,
        "A": area,
        "IY": float(brace_sec["IY"]),
        "IZ": float(brace_sec["IZ"]),
        "form": form,
        "diag_ids": diag_ids,
        "diag_by_stage": diag_by_stage,
        "diag_weights": diag_weights,
        "diag_lengths": diag_lengths,
        "diag_real_id": diag_real_id,
        "diag_etype_id": diag_etype_id,
        "diag_A": diag_area,
        "diag_IY": diag_IY,
        "diag_IZ": diag_IZ,
    }


def mirror_to_dual_plane(
    model: ModelSpec3D,
    info: dict[str, Any] | None = None,
    B: float = 12.0,
    *,
    kind: str = "cable_stayed",
    half_real_ids: tuple[int, ...] | None = None,
    tower_struts: tuple[float, ...] | None = None,
    tower_strut_count: int | None = None,
    strut_self_weight: bool = True,
    tower_strut_box: tuple[float, float, float, float] | None = None,
    release_deck_torsion: bool = False,
    cross_box: tuple[float, float, float, float] | None = None,
    cross_spacing: float | None = None,
    cross_deck: tuple[float, float] | None = None,
    rib_braces: bool = False,
    rib_brace_step: int = 1,
    rib_brace_skip_ends: bool = True,
    rib_brace_box: tuple[float, float, float, float] | None = None,
    rib_brace_form: str = "single",
    rib_brace_diag_box: tuple[float, float, float, float] | None = None,
) -> tuple[ModelSpec3D, dict[str, Any]]:
    """把单索面模型镜像为双索面模型。

    Parameters
    ----------
    model
        建造器生成的单索面 ``ModelSpec3D``。**本函数不修改入参**。
    info
        建造器派生量字典；会被复制并追加双索面字段。
    B
        桥面全宽 m，两索面位于 ``y = ±B/2``。
    kind
        ``cable_stayed`` / ``suspension`` / ``arch_3d``，只用于 info 标注。
    half_real_ids
        需要分半的实常数编号。默认 ``(1,)``（主梁）；斜拉 / 悬索另传
        ``(1, 2)`` 把塔柱也分半。拱桥保持 ``(1,)``，拱肋不分半。
    tower_struts
        塔柱横撑的高度比（占塔高的比例），如 ``(0.5, 0.75, 1.0)``。
        默认 ``None`` = 不加横撑（既有归档逐字节不变）。加撑时两肢塔柱
        在指定标高上互联，横撑沿用塔肢的单元类型与实常数（不再分半：
        塔肢实常数已是"一条腿"的量，横撑与腿同截面是设计口径）。
        高度比必须命中实际节点标高，否则报错（见 `_add_tower_struts`）。
        横撑自重按 ``A·ρ·g·B`` 以节点力写进它的激活阶段（`strut_self_weight`
        控制，默认开）；模型本身的荷载是显式节点力，不补就等于横撑没重量。
        **目前只在斜拉桥建造器上启用并验证**：塔肢按"竖直梁单元的端点"
        识别（避免把悬索的主缆/吊索节点认成塔肢），悬索若要用需先确认
        该建造器的塔分段标高（比例值会命中不了而报错，不会静默挪位置）。
    tower_strut_count
        按塔肢**实际节点标高等分**加 n 道横撑（含塔顶），如 3 道。
        与 `tower_struts` 二选一（同时给直接报错）。

        为什么需要它：`tower_struts` 的高度比是设计参数，但 NL 路径的塔
        分段数由 `tp` 决定（默认 6 段 → 标高 0, 1/6, …, 1），写死
        ``(0.5, 0.75, 1.0)`` 时 0.75 落在 4.5/6 处**根本没有节点**，
        只能报错；而"就近吸附"是明确禁止的。按节点等距取既不用知道段数，
        也永远命中真实标高——NL 路径与参数化建造器因此能给出同样"有横撑"
        的双索面（此前 NL 干脆不加，是两套结构，见第 73 条）。
    strut_self_weight
        塔柱横撑是否计自重（默认 ``True``，与拱肋横撑同口径）。``False``
        只用于复现"横撑没有重量"的旧结果，不表示推荐口径。
    tower_strut_box
        塔柱横撑的独立箱形截面 ``(b, h, tf, tw)``。默认 ``None`` = 沿用
        塔肢的实常数（"两腿同截面"的旧口径）。

        **沿用的代价必须知道**：斜拉塔肢是 3×4.5 m 的混凝土柱（镜像后每条腿
        A=6.75 m²），12 m 长的同截面横撑单根自重 1.99 MN，6 根合计 **11.92 MN
        ≈ 桥面恒载（36 MN）的 1/3**，绝不是"可忽略"。真实横撑是远小于塔肢
        的构件，有图纸时应给 `tower_strut_box` 显式标定。
    release_deck_torsion
        是否解除主梁节点上的 `DOF4`（绕纵轴转角）定位约束。默认 ``False``
        = 原样镜像，既有归档与 NL 路径逐字节不变。

        单索面的每个主梁节点都挂了一条 ``(4,4)``——一条线的扭转刚度为 0，
        不锁住就是机构，所以它必须留。双索面**有横梁**把两片梁连成格栅，
        扭转路径已经存在，这条约束就变成"把扭转刚度锁成 ∞"：实测同一偏载
        （单侧 q=100 kN/m）下，留着它两片梁差异挠度 0.29 mm，解除后 44.6 mm，
        **差 150 倍**。所以双索面做活载/偏载分析必须解除；但对既有的
        对称恒载算例无影响，故默认不解除、由调用方显式开启。
    cross_box
        真实横梁箱形截面 ``(b, h, tf, tw)``（m）：宽沿桥轴、高沿竖向、上下
        翼缘厚 + 腹板厚。默认 ``None`` = 沿用"主梁半截面"旧口径（横梁实
        常数 = 单条梁线实常数，即原完整箱梁的 1/2），**既有归档逐字节不变**。

        为什么需要这个开关：真实横梁是独立的小箱（高 1~2 m、宽 0.5~1 m），
        与主梁箱（宽 20+ m）完全不是一个量级。旧口径把横梁写成半个主梁箱，
        轴向面积与弯曲刚度都大一到两个量级，最直接的后果是**质量偏大**：
        CB3D27 的 `f1_vertical` 因此从 8.62 Hz 一路被压到（截面再翻倍后的）
        8.62 Hz 量级，而横梁只做横向传力、对竖向刚度几乎没有贡献——多出来
        的质量纯粹是虚的。给定 `cross_box` 后 A / IY / IZ / J / WT / WB / AW
        全部按箱形解析式重算（`grillage_3d.box_section` 给强轴与扭转，弱轴
        `IZ` 由同一箱形假设的 `∫y²dA` 给出）。
    cross_spacing
        真实横梁间距 m。模型每个梁线节点只放一根横梁（间距 = 梁线节点间距
        ≈ 索距/吊杆距，通常 8~16 m），真实桥在这个间距里往往有 n 根。给定
        后按 ``n = 模型横梁间距 / cross_spacing`` 把 A / IY / IZ / J / 模量
        全部放大 n 倍（等效集中：同一段内 n 根并联 = 一根 n 倍截面）。
        默认 ``None`` = 不折算。**必须先给 `cross_box`**，否则没有截面可折算。
        模型横梁间距取梁线节点 x 间距的**中位数**（多跨桥的边跨分段会把均值
        拉偏，见 `_median_panel`）。
    cross_deck
        桥面板厚度与**有效翼缘宽度** ``(tt, bt)``（m）：把桥面板并作横梁的
        上翼缘，按组合截面（`_t_section`）算 A / IY / IZ / J。默认 ``None``
        = 横梁按裸箱形截面（即"横梁自己一件"）。

        为什么必须有这一项才敢用 `cross_box`：真实横向分配靠的就是这块板。
        裸横梁（0.6×2.0 m、A≈0.066 m²）比旧口径的「主梁半截面」软一个量级，
        偏载差异挠度会从 44.6 mm 涨到 93.4 mm——那 2 倍差额正是被旧口径
        借走的桥面板刚度。补上有效翼缘后两者才可比（H/I 族实测）。
        ``bt`` 是**每道横梁实际分到的板宽**，乘折算根数后不能超过模型横梁
        间距（否则同一块板被相邻两道横梁重复叠加，直接报错）。
        必须与 `cross_box` 同时给。
    rib_braces
        拱桥双索面：是否在两片拱肋之间按站加横撑（真实拱桥必有，K 撑/一字
        撑）。默认 ``False`` = 不加，两片肋互不联系，此时 `(2,2)` 平面外定
        位与主梁 `(4,4)` 扭转定位都必须留着（删了早期阶段直接矩阵奇异）——
        这就是既有 F3 登记项的口径，逐字节不变。

        打开后：① 在 `info["arch_node_ids"]` 给出的拱肋节点上逐站加横撑
        （单元类型取拱肋的梁单元，同截面同材料）；② 解除全部拱肋节点的
        `(2,2)` 平面外定位；③ 允许（并要求）同时解除主梁 `(4,4)`——
        有横撑的两片肋 + 逐站横梁已经构成完整格栅，扭转路径不再依赖人为
        定位；④ 横撑自重按 `A·ρ·g·B` 以节点力写进它的激活阶段（拱桥模型的
        荷载全是显式节点力，不补就等于横撑没有重量）。
        拱肋节点**必须由建造器给**（抛物线没有可用的几何指纹，按"镜像对 +
        z>0"筛会把悬索节点/扣索锚点一起收进来，见 `_add_rib_braces`）。
    rib_brace_step
        每隔几个拱肋节点设一道横撑（1 = 每个节点一道，即每道吊杆处）。
    rib_brace_skip_ends
        是否跳过两端的拱脚节点（默认跳过：拱脚是 `(1,6)` 全固结，横撑无事可做）。
    rib_brace_box
        横撑箱形截面 ``(b, h, tf, tw)``。`rib_braces=True` 时**必须给**——横撑
        是独立构件，不能沿用拱肋截面（500 m 拱的拱肋箱 5×7 m/45 mm、A≈0.79 m²，
        15 道 24 m 等强横撑自重约 31 MN，与两片拱肋总重同量级，等于把拱圈压重
        一倍）。真实横撑是 1~2.5 m 高、16~24 mm 板的小箱，A≈0.1~0.3 m²。
    rib_brace_form
        横撑形式：``"single"``（一字撑，默认）/ ``"X"``（一字撑 + 相邻两站
        之间一对交叉斜撑）。``"K"`` 未实现并会明确报错——K 撑需要的中间
        节点只连平面内杆件、平面外转角没有刚度，无图纸时不能臆造拓扑
        （理由见 `_normalize_brace_form`）。
    rib_brace_diag_box
        交叉斜撑的箱形截面 ``(b, h, tf, tw)``；默认 ``None`` = 与横撑同截面。
        真实斜撑以轴力为主、通常比横撑细，可单独给。

    Returns
    -------
    (new_model, new_info)
    """
    if not math.isfinite(B) or B <= 0.0:
        raise ValueError(f"桥面宽度 B 必须为正数，收到 {B!r}")
    if cross_spacing is not None and cross_box is None:
        raise ValueError(
            "cross_spacing 只用于折算 cross_box 的等效根数；"
            "没给 cross_box 时无截面可折算（旧口径的横梁截面是主梁半截面）")
    if kind == "arch_3d" and release_deck_torsion and not rib_braces:
        raise ValueError(
            "拱桥双索面解除主梁 (4,4) 扭转定位需要 rib_braces=True："
            "两片拱肋之间没有横撑时，主梁扭转没有横向传力路径，"
            "解除定位只会把机构留给求解器")
    half_ids = set(half_real_ids if half_real_ids is not None else (1,))

    out = copy.deepcopy(model)
    meta: dict[str, Any] = dict(info or {})

    node_off = _max_id(out.nodes) + 1
    elem_off = _max_id(out.elements) + 1
    orig_nodes = list(out.nodes)
    orig_elems = list(out.elements)
    node_by_id = {n.id: n for n in orig_nodes}

    # ---- 1. 实常数分半 + 横梁截面 ----
    for r in out.reals:
        if r.id in half_ids:
            for f in _HALVE_FIELDS:
                setattr(r, f, float(getattr(r, f, 0.0)) * 0.5)

    base_real = next((r for r in out.reals if r.id == 1), None)
    if base_real is None:
        raise ValueError("双索面镜像要求模型至少有一个编号为 1 的主梁实常数")
    base_etype = next((t for t in out.etypes
                       if t.real == 1 and t.kind in ("BEAM", "BEAM7")), None)
    if base_etype is None:
        raise ValueError("双索面镜像找不到主梁单元类型（real=1 的 BEAM）")
    deck_etypes = {t.id for t in out.etypes if t.real == 1}

    lump = 1.0
    panel = 0.0
    if cross_spacing is not None:
        if not math.isfinite(float(cross_spacing)) or float(cross_spacing) <= 0.0:
            raise ValueError(f"cross_spacing 必须为正数，收到 {cross_spacing!r}")
        panel = _median_panel(orig_elems, deck_etypes, node_by_id)
        lump = panel / float(cross_spacing)
    elif cross_deck is not None:
        # 没折算也要知道模型横梁间距：它是"桥面板不重复计入"的判据上限
        # （panel = 0 会让任何 bt 都判成重复，等于把合法用例全拦掉）。
        panel = _median_panel(orig_elems, deck_etypes, node_by_id)
    cross_sec, cross_extra = _cross_section(cross_box, lump, cross_deck, panel)

    cross_real = copy.deepcopy(base_real)
    cross_real.id = _max_id(out.reals) + 1
    # 默认口径：base_real 已在上面折半（=单条梁线的 1/2 原截面），横梁
    # "为主梁的一半"中的"主梁"=原完整箱梁，故与单条梁线同为 1/2 原截面，
    # 不能再折一次。早期版本二次折半得到 1/4，横梁横向弯曲/轴向刚度只有
    # 设计意图的 50%。给了 cross_box 则整块按真实箱形截面覆盖（见 `_cross_section`）。
    if cross_sec is not None:
        for f, v in cross_sec.items():
            setattr(cross_real, f, float(v))
    out.reals.append(cross_real)

    cross_etype_id = _max_id(out.etypes) + 1
    out.etypes.append(ElemTypeDef3D(
        id=cross_etype_id, kind=base_etype.kind,
        mat=base_etype.mat, real=cross_real.id,
    ))

    # ---- 2. 节点镜像：原侧 y=-B/2，镜像侧 y=+B/2 ----
    half_b = 0.5 * B
    for n in orig_nodes:
        n.y = float(n.y) - half_b
    mirrored_nodes = [
        Node3D(id=n.id + node_off, x=n.x, y=n.y + B, z=n.z)
        for n in orig_nodes
    ]
    out.nodes = orig_nodes + mirrored_nodes

    # ---- 3. 单元镜像 ----
    mirrored_elems = [
        Element3D(id=e.id + elem_off, etype=e.etype,
                  n1=e.n1 + node_off, n2=e.n2 + node_off)
        for e in orig_elems
    ]
    out.elements = orig_elems + mirrored_elems

    # ---- 4. 横梁：沿每个梁线节点 x 连接左右索面 ----
    deck_nids = sorted(
        {nd for e in orig_elems if e.etype in deck_etypes for nd in (e.n1, e.n2)},
        key=lambda i: node_by_id[i].x,
    )
    cross_start = elem_off + _max_id(orig_elems) + 1
    cross_ids = [cross_start + i for i in range(len(deck_nids))]
    for cid, nid in zip(cross_ids, deck_nids):
        out.elements.append(Element3D(
            id=cid, etype=cross_etype_id, n1=nid, n2=nid + node_off,
        ))

    # ---- 4b. 塔柱横撑 / 拱肋横撑（opt-in）----
    # 阶段归属要靠"节点 → 首次出现的阶段"：横撑取两端的较晚者（两端都装好
    # 才成撑）。两份横撑都要这份表，故先统一算一次。
    first_of_elem: dict[int, int] = {}
    for st in model.stages:
        for eid in st.activate:
            first_of_elem.setdefault(eid, st.id)
    first_stage_of_node: dict[int, int] = {}
    for e in orig_elems:
        st = first_of_elem.get(e.id)
        if st is None:
            continue
        for nd in (e.n1, e.n2):
            # **取最小**，不是"先碰到谁算谁"：拱肋节点同时属于相邻两个
            # 吊装段，而这两段的激活阶段在右半跨是**递减**的（合拢从跨中向
            # 两端编号），按单元 id 顺序 setdefault 会拿到较晚的那一段，
            # 横撑于是被推迟一到两个阶段激活（实测 7 根错位）。
            cur = first_stage_of_node.get(nd)
            if cur is None or st < cur:
                first_stage_of_node[nd] = st

    strut: dict[str, Any] = {}
    if tower_struts or tower_strut_count is not None:
        strut = _add_tower_struts(
            out, node_off,
            set(deck_nids) | {nid + node_off for nid in deck_nids},
            tuple(tower_struts or ()), first_stage_of_node,
            count=(None if tower_strut_count is None else int(tower_strut_count)),
            self_weight=bool(strut_self_weight),
            strut_box=(None if tower_strut_box is None
                       else tuple(tower_strut_box)))
    strut_ids = list(strut.get("ids") or [])
    strut_by_stage = dict(strut.get("by_stage") or {})
    strut_loads = dict(strut.get("loads") or {})
    strut_weights = list(strut.get("weights") or [])
    strut_z = list(strut.get("z") or [])

    # ---- 4c. 拱肋横撑（opt-in）：两片拱肋按站互联，并补横撑自重 ----
    brace_ids: list[int] = []
    brace_by_stage: dict[int, list[int]] = {}
    brace_stations: list[int] = []
    brace_loads: dict[int, list[NodalLoad3D]] = {}
    brace_weights: list[float] = []
    diag_ids: list[int] = []
    diag_by_stage: dict[int, list[int]] = {}
    diag_weights: list[float] = []
    diag_lengths: list[float] = []
    brace_form = "single"
    diag_real_id = diag_etype_id = 0
    diag_A = diag_IY = diag_IZ = 0.0
    if rib_braces:
        rib_ids = list(meta.get("arch_node_ids") or [])
        if len(rib_ids) < 2:
            raise ValueError(
                f"rib_braces 需要建造器派生量 arch_node_ids（拱肋节点清单），"
                f"实得 {rib_ids!r}——只有 arch_3d 建造器会给出，"
                f"kind={kind!r} 的模型不能用拱肋横撑")
        if rib_brace_box is None:
            raise ValueError(
                "rib_braces=True 必须给 rib_brace_box=(b,h,tf,tw)：横撑是独立"
                "构件，截面不能沿用拱肋（等强横撑的自重会与两片拱肋总重同量级）")
        rib = _add_rib_braces(
            out, node_off, rib_ids,
            step=int(rib_brace_step),
            skip_ends=bool(rib_brace_skip_ends),
            brace_box=tuple(rib_brace_box),
            first_stage_of_node=first_stage_of_node,
            form=rib_brace_form,
            diag_box=(None if rib_brace_diag_box is None
                      else tuple(rib_brace_diag_box)))
        brace_ids = rib["ids"]
        brace_by_stage = rib["by_stage"]
        brace_stations = rib["stations"]
        brace_loads = rib["loads"]
        brace_weights = rib["weights"]
        brace_real_id = int(rib["real_id"])
        brace_etype_id = int(rib["etype_id"])
        brace_A, brace_IY, brace_IZ = rib["A"], rib["IY"], rib["IZ"]
        brace_form = rib["form"]
        diag_ids = rib["diag_ids"]
        diag_by_stage = rib["diag_by_stage"]
        diag_weights = rib["diag_weights"]
        diag_lengths = rib["diag_lengths"]
        diag_real_id = int(rib["diag_real_id"])
        diag_etype_id = int(rib["diag_etype_id"])
        diag_A, diag_IY, diag_IZ = rib["diag_A"], rib["diag_IY"], rib["diag_IZ"]
    else:
        brace_real_id = brace_etype_id = 0
        brace_A = brace_IY = brace_IZ = 0.0

    # ---- 5. 节点荷载：两侧各一半，总荷载守恒 ----
    out.loads = (
        [NodalLoad3D(node=ld.node, dof=ld.dof, value=ld.value * 0.5)
         for ld in model.loads]
        + [NodalLoad3D(node=ld.node + node_off, dof=ld.dof, value=ld.value * 0.5)
           for ld in model.loads]
        # 无阶段模型的横撑自重（见 `_add_tower_struts` 的 plain 分支）：
        # 两端节点已镜像，各半即一根的全部重量，不再乘/除 2。
        + list(strut.get("plain") or [])
    )

    # ---- 6. 边界：镜像；取消纯横向人为约束 ----
    # 悬索/斜拉的孤立 (2,2) 是单索面平面外机构约束，双索面可删；
    # 拱桥**只有加了拱肋横撑才可删**：否则本镜像只在主梁节点之间加横梁，
    # 两片拱肋之间没有任何横向联系，删掉 (2,2) 会直接矩阵奇异（既有口径）。
    no_rib_link = (kind == "arch_3d" and not rib_braces)
    drop_nodes = set() if no_rib_link else _planeout_nodes(model.boundaries)
    base_bnd = [b for b in model.boundaries if b.node not in drop_nodes]
    released = 0
    if release_deck_torsion and not no_rib_link:
        # 只解主梁节点上的 (4,4)；塔底那组是 (d,d) 逐个的固结约束，动它等于
        # 把塔从地上拔起来——必须按节点集合筛，不能按 dofs 全局匹配。
        deck_set = set(deck_nids)
        kept = []
        for b in base_bnd:
            if b.node in deck_set and tuple(b.dofs) == (4, 4):
                released += 1
                continue
            kept.append(b)
        base_bnd = kept
    out.boundaries = base_bnd + [
        Boundary3D(node=b.node + node_off, dofs=b.dofs,
                   value=b.value, k=b.k)
        for b in base_bnd
    ]

    # ---- 7. 单元分布荷载 / 自重：两侧各一半 ----
    out.elem_loads = []
    for el in model.elem_loads:
        out.elem_loads.append(ElemLoad3D(
            e_from=el.e_from, e_to=el.e_to, dir=el.dir,
            q1=el.q1 * 0.5, q2=el.q2 * 0.5,
        ))
        out.elem_loads.append(ElemLoad3D(
            e_from=el.e_from + elem_off,
            e_to=None if el.e_to is None else el.e_to + elem_off,
            dir=el.dir, q1=el.q1 * 0.5, q2=el.q2 * 0.5,
        ))
    out.self_weights = []
    for sw in model.self_weights:
        out.self_weights.append(copy.deepcopy(sw))
        sw2 = copy.deepcopy(sw)
        if sw2.who.isdigit():
            sw2.who = str(int(sw2.who) + elem_off)
        out.self_weights.append(sw2)

    # ---- 8. 车道：两侧各承担一半横向布载（规范值不变，折减系数折半）----
    out.lanes = []
    for ln in model.lanes:
        left = copy.deepcopy(ln)
        left.reduction = float(ln.reduction) * 0.5
        right = copy.deepcopy(ln)
        right.nodes = [nd + node_off for nd in ln.nodes]
        right.reduction = float(ln.reduction) * 0.5
        out.lanes.extend((left, right))

    # ---- 9. 影响线测点镜像 ----
    out.influences = list(model.influences) + [
        Influence3D(node=inf.node + node_off, dof=inf.dof)
        for inf in model.influences
    ]

    # ---- 10. 施工阶段：激活/钝化、荷载、索力映射 ----
    # 横梁必须随其对应的主梁段逐根激活：若在首个主梁阶段一次性全部激活，
    # 尚未安装的主梁节点只连一根 y 向横梁，x/z 自由度无刚度 → 矩阵奇异。
    deck_elem_by_node: dict[int, list[int]] = {}
    for e in orig_elems:
        if e.etype in deck_etypes:
            deck_elem_by_node.setdefault(e.n1, []).append(e.id)
            deck_elem_by_node.setdefault(e.n2, []).append(e.id)
    first_stage_of_elem: dict[int, int] = {}
    for st in model.stages:
        for eid in st.activate:
            first_stage_of_elem.setdefault(eid, st.id)
    cross_by_stage: dict[int, list[int]] = {}
    for cid, nid in zip(cross_ids, deck_nids):
        cand = [first_stage_of_elem[d] for d in deck_elem_by_node.get(nid, [])
                if d in first_stage_of_elem]
        if cand:
            cross_by_stage.setdefault(min(cand), []).append(cid)

    out.stages = []
    for st in model.stages:
        s2 = copy.deepcopy(st)
        s2.activate = list(st.activate) + [e + elem_off for e in st.activate]
        s2.deactivate = list(st.deactivate) + [e + elem_off for e in st.deactivate]
        s2.activate = list(s2.activate) + cross_by_stage.get(st.id, [])
        s2.activate = list(s2.activate) + strut_by_stage.get(st.id, [])
        s2.activate = list(s2.activate) + brace_by_stage.get(st.id, [])
        s2.activate = list(s2.activate) + diag_by_stage.get(st.id, [])
        s2.loads = (
            [NodalLoad3D(node=ld.node, dof=ld.dof, value=ld.value * 0.5)
             for ld in st.loads]
            + [NodalLoad3D(node=ld.node + node_off, dof=ld.dof,
                           value=ld.value * 0.5)
               for ld in st.loads]
            # 横撑/斜撑自重：只在它们的激活阶段加（累计荷载，不重复、不漏）
            + list(strut_loads.get(st.id, []))
            + list(brace_loads.get(st.id, []))
        )
        s2.tensions = {
            **{e: t * 0.5 for e, t in st.tensions.items()},
            **{e + elem_off: t * 0.5 for e, t in st.tensions.items()},
        }
        s2.unstrained = {
            **dict(st.unstrained),
            **{e + elem_off: L for e, L in st.unstrained.items()},
        }
        for ps in s2.prestress:
            ps.elems = list(ps.elems) + [e + elem_off for e in ps.elems]
        out.stages.append(s2)
    # 无施工阶段时横梁默认全部存在（已在 out.elements 中），无需额外动作。

    # ---- 11. 成桥态工况：索力 + 悬索附加索面 ----
    if model.cable_bridge is not None:
        cb = copy.deepcopy(model.cable_bridge)
        orig_cables = list(model.cable_bridge.cables)
        cb.cables = (
            [CableSpec3D(elem=c.elem, anchor=c.anchor,
                         tension=(c.tension * 0.5 if c.tension > 0 else 0.0))
             for c in orig_cables]
            + [CableSpec3D(elem=c.elem + elem_off,
                           # 0 是「由几何自动判定」哨兵，不能加偏移，否则
                           # 会变成指向非端点的假锚点而被契约校验拦下。
                           anchor=(c.anchor + node_off if c.anchor > 0 else 0),
                           tension=(c.tension * 0.5 if c.tension > 0 else 0.0))
               for c in orig_cables]
        )
        if cb.system:
            cb.planes = [SuspPlane3D(
                tower1=cb.tower1 + node_off,
                tower2=cb.tower2 + node_off,
                main_cable=[e + elem_off for e in cb.main_cable],
                hangers=[e + elem_off for e in cb.hangers],
            )]
            if cb.deck_e1 < 1e11:
                cb.deck_e1 = elem_off + cb.deck_e1
        out.cable_bridge = cb

    # ---- 12. 汇总派生量 ----
    meta.update({
        "cable_planes": 2,
        "bridge_width": float(B),
        "dual_plane_kind": kind,
        "node_offset": node_off,
        "elem_offset": elem_off,
        "cross_beam_ids": cross_ids,
        "tower_strut_ids": strut_ids,
        "tower_strut_z": strut_z,
        "tower_strut_by_stage": dict(strut_by_stage),
        "tower_strut_weight_N": strut_weights,
        "tower_strut_total_weight_N": float(sum(strut_weights)),
        "tower_strut_A": float(strut.get("A") or 0.0),
        "tower_strut_real_id": int(strut.get("real_id") or 0),
        "tower_strut_etype_id": int(strut.get("etype_id") or 0),
        "tower_strut_length": float((strut.get("lengths") or [0.0])[0]),
        "deck_torsion_released": released,
        "cross_real_id": cross_real.id,
        "cross_A": float(cross_real.A),
        "cross_IY": float(cross_real.IY),
        "cross_IZ": float(cross_real.IZ),
        "cross_J": float(cross_real.J),
        "cross_lump": float(lump),
        "cross_med_panel": float(panel),
        "cross_deck": (tuple(cross_extra["deck"])
                       if cross_extra.get("deck") else None),
        "cross_y_c": float(cross_extra.get("y_c") or 0.0),
        "cross_A_bare": float(cross_extra.get("A_bare") or 0.0),
        "rib_brace_ids": brace_ids,
        "rib_brace_by_stage": dict(brace_by_stage),
        "rib_brace_stations": brace_stations,
        "rib_brace_weight_N": brace_weights,
        "rib_brace_total_weight_N": float(sum(brace_weights)),
        "rib_brace_real_id": brace_real_id,
        "rib_brace_etype_id": brace_etype_id,
        "rib_brace_A": float(brace_A),
        "rib_brace_IY": float(brace_IY),
        "rib_brace_IZ": float(brace_IZ),
        "rib_brace_form": brace_form,
        "rib_brace_diag_ids": diag_ids,
        "rib_brace_diag_by_stage": dict(diag_by_stage),
        "rib_brace_diag_weight_N": diag_weights,
        "rib_brace_diag_total_weight_N": float(sum(diag_weights)),
        "rib_brace_diag_lengths": diag_lengths,
        "rib_brace_diag_real_id": diag_real_id,
        "rib_brace_diag_etype_id": diag_etype_id,
        "rib_brace_diag_A": float(diag_A),
        "rib_brace_diag_IY": float(diag_IY),
        "rib_brace_diag_IZ": float(diag_IZ),
        "deck_torsion_dropped_22": len(drop_nodes),
        "deck_node_ids": [nid for nid in deck_nids]
                         + [nid + node_off for nid in deck_nids],
        "n_nodes": len(out.nodes),
        "n_elements": len(out.elements),
        "n_stages": len(out.stages),
    })
    # 让 pydantic 校验引用一致性（节点/单元/阶段/工况不得指向不存在的 id）。
    validated = ModelSpec3D.model_validate(out.model_dump())
    return validated, meta
