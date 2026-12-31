"""model_spec_3d.py
==================
三维有限元模型规范（ModelSpec3D）—— BridgeStudio 与 FEM-Eigen 3D 内核
（fem_3d.hpp）之间的唯一数据契约。

坐标约定（与 BridgeStudio 全线统一）
------------------------------------
- x：桥梁纵向（顺桥向）
- y：横桥向
- z：竖向（向上为正）
- 节点自由度：1=u(x) 2=v(y) 3=w(z) 4=θx 5=θy 6=θz；
  BEAM7 节点另有第 7 自由度 7=φ=dθx/dx（翘曲率），与 FEM-Eigen 保持一致

竖向弯曲说明（重要，源自 fem.hpp BeamElement::transformation）
--------------------------------------------------------------
梁单元局部 y/z 轴由全局 z 轴投影确定：对沿 x（或 y）方向的梁，
局部 z = 全局 z（竖向），因此**竖向弯曲（绕横桥向水平轴）用 IY**，
横桥向弯曲（绕竖轴）用 IZ。J 为圣维南扭转常数。

单元类型
--------
- BEAM ：6 自由度空间梁
- BEAM7：7 自由度薄壁梁（翘曲，需 IW）
- TRUSS：三维桁架（仅轴力）
- CABLE：斜拉索/吊杆。线性内核里刚度按轴向杆装配（不作只受拉判断），
  类型原样导出——施工阶段调索（*STAGE 的 TENSION=）要求内核认得它是索。
  垂度与只受拉的几何非线性走 cable_solver。

依赖：pydantic。
"""

from __future__ import annotations

import json
import math

from typing import Any, Literal

from pydantic import BaseModel, Field, ValidationError, field_validator, model_validator

from dynamic_3d import SpectrumCase, TimeHistoryCase
from tendon_geometry import TendonDef

ElemKind3D = Literal["BEAM", "BEAM7", "TRUSS", "CABLE",
                     "SPRING", "MASS", "DAMP", "INERTER"]


def fmt(v: float) -> str:
    """数值格式化：10 位有效数字，与 fem_eigen_export 风格一致。"""
    return f"{v:.10g}"


def _int_list_ranges(vals: list[int]) -> str:
    """整数列表压缩成 `a-b,c,d-e`：连续段用 a-b，孤立值原样。

    预应力束的 ELEM 列表通常是连续的梁段（1,2,...,10），写成 1-10 比十个
    逗号分隔可读得多，也和 *STAGE 其他键的"编号规律可见"原则一致。
    """
    vals = sorted(set(vals))
    if not vals:
        return ""
    parts: list[str] = []
    a = b = vals[0]
    for v in vals[1:]:
        if v == b + 1:
            b = v
        else:
            parts.append(str(a) if a == b else f"{a}-{b}")
            a = b = v
    parts.append(str(a) if a == b else f"{a}-{b}")
    return ",".join(parts)


def _prestress_lifecycle_errors(stages, get_prestresses, loss_tables) -> list[str]:
    """校验 3D 阶段束生命周期引用与活动状态，返回中文错误列表。

    Pydantic 构造时与 ``validate_model_3d()`` 的界面改字段路径共用这一份判据；
    生命周期支持固定有效系数束与 STAGEEVOL 演化束，引用/状态必须按阶段号
    顺序自洽。
    """
    errors: list[str] = []
    stage_by_id = {int(s.id): s for s in stages}
    active: dict[tuple[int, int], bool] = {}
    active_elems: set[int] = set()
    active_at_stage: dict[int, set[int]] = {}
    for s in sorted(stages, key=lambda x: x.id):
        active_elems.update(int(x) for x in s.activate)
        active_elems.difference_update(int(x) for x in s.deactivate)
        active_at_stage[int(s.id)] = set(active_elems)
    for s in sorted(stages, key=lambda x: x.id):
        valid: dict[str, list[tuple[int, int]]] = {
            "PRESTRESS_OFF": [], "PRESTRESS_ON": []}
        for kw, refs in (("PRESTRESS_OFF", s.prestress_release),
                         ("PRESTRESS_ON", s.prestress_reactivate)):
            seen: set[tuple[int, int]] = set()
            for pair in refs:
                if len(pair) != 2:
                    errors.append(f"阶段 {s.id} 的 {kw} 需要 [张拉阶段, 束号]")
                    continue
                ts, tid = int(pair[0]), int(pair[1])
                ref = (ts, tid)
                if ts <= 0 or tid <= 0:
                    errors.append(
                        f"阶段 {s.id} 的 {kw} 阶段号与束号必须为正整数")
                    continue
                if ref in seen:
                    errors.append(f"阶段 {s.id} 的 {kw} 重复引用阶段束 {ts}:{tid}")
                    continue
                seen.add(ref)
                if ts >= s.id:
                    errors.append(
                        f"阶段 {s.id} 的 {kw} 只能引用更早阶段的束：{ts}:{tid}")
                    continue
                prev = stage_by_id.get(ts)
                if prev is None or not (1 <= tid <= len(get_prestresses(prev))):
                    errors.append(
                        f"阶段 {s.id} 的 {kw} 引用了不存在的阶段束 {ts}:{tid}")
                    continue
                ps = get_prestresses(prev)[tid - 1]
                missing = sorted(
                    int(eid) for eid in ps.elems
                    if int(eid) not in active_at_stage.get(int(s.id), set()))
                if missing:
                    errors.append(
                        f"阶段 {s.id} 的 {kw} 引用的阶段束 {ts}:{tid} "
                        f"含本阶段未激活单元 {missing[:8]}")
                    continue
                valid[kw].append(ref)
        overlap = sorted(set(valid["PRESTRESS_OFF"]) & set(valid["PRESTRESS_ON"]))
        for ts, tid in overlap:
            errors.append(
                f"阶段 {s.id} 不能在同一阶段同时放张和重新激活阶段束 {ts}:{tid}")
        for ref in valid["PRESTRESS_OFF"]:
            if ref in active and not active[ref]:
                errors.append(
                    f"阶段 {s.id} 放张的阶段束 {ref[0]}:{ref[1]} 已处于放张状态")
            if ref in active:
                active[ref] = False
        for ref in valid["PRESTRESS_ON"]:
            if ref in active and active[ref]:
                errors.append(
                    f"阶段 {s.id} 重新激活的阶段束 {ref[0]}:{ref[1]} 尚未放张")
            if ref in active:
                active[ref] = True
        for j in range(1, len(get_prestresses(s)) + 1):
            active[(int(s.id), j)] = True
    return errors


def _prestress_profile_errors(stages, elements, etypes=None) -> list[str]:
    """校验 3D 阶段束逐节点偏心 PROFILE 及其连续 ELEM 链顺序。"""
    by_id = {int(getattr(e, "id", 0)): e for e in (elements or [])}
    kind_of = ({
        int(getattr(t, "id", 0)): str(getattr(t, "kind", "") or "")
        for t in (etypes or [])
    } if etypes is not None else None)
    errors: list[str] = []
    for st in stages or []:
        sid = int(getattr(st, "id", 0) or 0)
        for idx, ps in enumerate(getattr(st, "prestress", []) or [], 1):
            raw_profile = list(getattr(ps, "profile", []) or [])
            if not raw_profile:
                continue
            label = f"阶段 {sid} 束 {idx}"
            try:
                profile = [float(v) for v in raw_profile]
                pe = float(getattr(ps, "e", 0.0) or 0.0)
                psag = float(getattr(ps, "s", 0.0) or 0.0)
            except (TypeError, ValueError):
                errors.append(f"{label} 的 PROFILE/E/S 必须为有限数值")
                continue
            if any(not math.isfinite(v) for v in profile):
                errors.append(f"{label} 的 PROFILE 含非有限偏心距")
                continue
            if not (math.isfinite(pe) and math.isfinite(psag)):
                errors.append(f"{label} 的 E/S 必须为有限数值")
                continue
            if pe != 0.0 or psag != 0.0:
                errors.append(f"{label} 的 PROFILE 与 E/S 互斥")
            try:
                elems = [int(v) for v in (getattr(ps, "elems", []) or [])]
            except (TypeError, ValueError):
                errors.append(f"{label} 的 ELEM 必须为正整数")
                continue
            if not elems:
                errors.append(f"{label} 的 PROFILE 需要非空 ELEM 链")
                continue
            if len(profile) != len(elems) + 1:
                errors.append(
                    f"{label} 的 PROFILE 点数必须等于 ELEM 链节点数"
                    f"（{len(elems) + 1}），当前 {len(profile)}")
                continue
            if len(set(elems)) != len(elems):
                errors.append(f"{label} 的 ELEM 含重复单元，PROFILE 链不唯一")
                continue
            missing = sorted(e for e in elems if e not in by_id)
            if missing:
                errors.append(f"{label} 的 PROFILE 引用了不存在的单元 {missing[:8]}")
                continue
            if kind_of is not None:
                non_beam = []
                for eid in elems:
                    kind = kind_of.get(int(getattr(by_id[eid], "etype", 0)))
                    if kind not in ("BEAM", "BEAM7"):
                        non_beam.append(eid)
                if non_beam:
                    errors.append(
                        f"{label} 的 PROFILE 只能施加到 BEAM/BEAM7 单元，"
                        f"非梁单元 {non_beam[:8]}")
                    continue
            e0 = by_id[elems[0]]
            a, b = int(e0.n1), int(e0.n2)
            if a == b:
                errors.append(f"{label} 的 ELEM {elems[0]} 两端节点相同")
                continue
            if len(elems) >= 2:
                e1 = by_id[elems[1]]
                e1_at_b = int(e1.n1) == b or int(e1.n2) == b
                e1_at_a = int(e1.n1) == a or int(e1.n2) == a
                if not e1_at_b and e1_at_a:
                    a, b = b, a
                elif not e1_at_b and not e1_at_a:
                    errors.append(
                        f"{label} 的 PROFILE 要求 ELEM 按连续链顺序给出")
                    continue
            chain = [a, b]
            used = {a, b}
            chain_ok = True
            for eid in elems[1:]:
                e = by_id[eid]
                prev = chain[-1]
                if int(e.n1) == prev:
                    nxt = int(e.n2)
                elif int(e.n2) == prev:
                    nxt = int(e.n1)
                else:
                    chain_ok = False
                    break
                if nxt in used:
                    chain_ok = False
                    break
                used.add(nxt)
                chain.append(nxt)
            if not chain_ok:
                errors.append(f"{label} 的 PROFILE 要求 ELEM 按连续链顺序给出")
    return errors


# ---------------------------------------------------------------- 紧凑输出
# 内核 readModel3D 支持两条压缩语法（见 fem_3d.hpp 的 crEvalToken）：
#
#     *FILL <首节点> <末节点>        等间距节点只写首末两点，中间点由内核插值
#     *DO I a b ... *ENDDO           规则排列的单元用索引表达式展开
#
# 压缩的目的**不是**把文件弄小，而是让编号规律可见：一座斜拉桥 80 根索、
# 上百个梁段时，逐行 dat 有几千行，人工核对锚点与单元号几乎不可能；压缩后
# "第 k 号梁段连接 k 与 k+1 号节点" 是一眼能看出来的。
#
# 但压缩必须**可逆**：内核读回来的模型要与逐行写法逐字段相同。因此
#   · 只在"严格等距 / 严格等差"时才压缩，判据宁紧勿松——压错了会静默
#     移动节点（坐标差几微米），力学上看不出来，事后无法追查；
#   · 带单元级附加项（W=/L0=）的单元一律单行：*DO 的循环体每轮是同一行
#     文本，表达不了"只有某一根索的 W 不同"。
_FILL_TOL = 1e-9


def _consecutive_runs(ids: list[int]) -> list[tuple[int, int]]:
    """把升序整数序列切成连续段（闭区间）。"""
    out: list[tuple[int, int]] = []
    if not ids:
        return out
    start = prev = ids[0]
    for x in ids[1:]:
        if x == prev + 1:
            prev = x
            continue
        out.append((start, prev))
        start = prev = x
    out.append((start, prev))
    return out


def _compress_node_lines(nodes) -> list[str]:
    """节点段压缩：连续 id 且 x/y/z 等步长（≥3 点）时写首末两点 + *FILL。"""
    ns = sorted(nodes, key=lambda n: n.id)
    lines: list[str] = []

    def one(n) -> str:
        return f"{n.id} {fmt(n.x)} {fmt(n.y)} {fmt(n.z)}"

    def step_close(a, b, c) -> bool:
        """a→b 与 b→c 的两步是否同长（容差随坐标量级放大）。"""
        scale = max(1.0, abs(a.x), abs(b.x), abs(c.x), abs(a.y), abs(b.y),
                    abs(c.y), abs(a.z), abs(b.z), abs(c.z))
        tol = _FILL_TOL * scale
        return (abs((b.x - a.x) - (c.x - b.x)) <= tol
                and abs((b.y - a.y) - (c.y - b.y)) <= tol
                and abs((b.z - a.z) - (c.z - b.z)) <= tol)

    i = 0
    while i < len(ns):
        group = [ns[i]]
        j = i + 1
        while j < len(ns) and ns[j].id == group[-1].id + 1:
            group.append(ns[j])
            j += 1

        # 连续 id 段内再按"步长相同"切分。边跨 16 段、主跨 32 段时，步长会
        # 在跨界处从 5 m 跳到 6.25 m；若整段判等距，主梁一段都压不动
        # （实测压缩率只有 80%，且大模型上几乎没有收益）。
        cuts = [0]
        for k in range(1, len(group) - 1):
            if not step_close(group[k - 1], group[k], group[k + 1]):
                cuts.append(k)
        cuts.append(len(group) - 1)

        # 相邻子段共用转折点，只写一次：*FILL 只要求首末点已定义，
        # 而转折点在上一个子段已经写过。
        prev_id: int | None = None
        for a, b in zip(cuts, cuts[1:]):
            seg = group[a:b + 1]
            if len(seg) >= 3:
                if seg[0].id != prev_id:
                    lines.append(one(seg[0]))
                lines.append(one(seg[-1]))
                lines.append(f"*FILL {seg[0].id} {seg[-1].id}")
                prev_id = seg[-1].id
            else:
                for g in seg:
                    if g.id != prev_id:
                        lines.append(one(g))
                    prev_id = g.id
        i = j
    return lines


def _expr(coeff: int, const: int) -> str:
    """生成 *DO 体内可用的索引表达式（内核支持 + - * / 与括号）。"""
    if coeff == 0:
        return str(const)
    body = "I" if coeff == 1 else f"{coeff}*I"
    if const == 0:
        return body
    return f"{body}+{const}" if const > 0 else f"{body}-{abs(const)}"


def _fit_linear(values: list[int], ids: list[int]) -> tuple[int, int] | None:
    """拟合 values = a*id + b（a ≥ 0）。"""
    if len(values) < 2:
        return None
    a = values[1] - values[0]
    if a < 0:
        return None
    b = values[0] - a * ids[0]
    if all(v == a * i + b for v, i in zip(values, ids)):
        return a, b
    return None


def _compress_element_lines(items: list[tuple[int, int, int, str]]) -> list[str]:
    """单元段压缩：items = [(id, n1, n2, extra)]。

    extra 非空（单元级 W=/L0= 覆盖）的单元不参与循环，单独成行。
    每段取"最长可拟合"的连续 id 段，与 X20 导出器的策略一致：贪心取最长，
    因为一段 *DO 的表达力只取决于首末，越长越省。
    该策略的资产归属与档位见 ``X20_接入约定.md`` §7 A0（只借策略，不改签名）。
    """
    singles = [t for t in items if t[3]]
    loops = sorted((t[:3] for t in items if not t[3]), key=lambda t: t[0])
    body: list[str] = []

    k = 0
    while k < len(loops):
        best: tuple[int, int, tuple[int, int], tuple[int, int]] | None = None
        best_end = k
        for m in range(k + 3, len(loops) + 1):
            seg = loops[k:m]
            ids = [t[0] for t in seg]
            if any(ids[p + 1] != ids[p] + 1 for p in range(len(ids) - 1)):
                break                      # 再往后也不可能连续
            f1 = _fit_linear([t[1] for t in seg], ids)
            if f1 is None:
                continue
            f2 = _fit_linear([t[2] for t in seg], ids)
            if f2 is None:
                continue
            best = (ids[0], ids[-1], f1, f2)
            best_end = m
        if best is not None:
            first, last, f1, f2 = best
            body.append(f"*DO I {first} {last}")
            body.append(f"*EN,I,{_expr(f1[0], f1[1])},{_expr(f2[0], f2[1])}")
            body.append("*ENDDO")
            k = best_end
        else:
            t = loops[k]
            body.append(f"*EN,{t[0]},{t[1]},{t[2]}")
            k += 1

    # 带附加项的单元按 id 插回（数量通常极少，直接追加在末尾会打乱编号顺序，
    # 而编号顺序本身是核对的线索，所以按 id 归并）
    out = list(body)
    for t in sorted(singles, key=lambda t: t[0]):
        out.append(f"*EN,{t[0]},{t[1]},{t[2]} {t[3]}")
    return out


# ---------------------------------------------------------------- 基础构件
class Node3D(BaseModel):
    id: int
    x: float
    y: float
    z: float


class Material3D(BaseModel):
    id: int
    E: float = Field(gt=0)          # 弹性模量 Pa
    dens: float = 0.0               # 密度 kg/m³（模态/自振用；静力显式加载不依赖）
    #: 材料牌号（"Q345qD" / "C50"），只在强度验算时用。
    #: 空串 = 未标注 → 应力验算跳过并说明原因，绝不猜一个等级顶上。
    #: 不写进 *MAT（内核只认 E/DENS），所以留空不影响求解。
    grade: str = ""


class TempSectionPoint3D(BaseModel):
    """`*TEMP_SECTION` 的 (z, width) 控制点：z 自截面顶面向下 (m)。"""
    z: float = Field(ge=0.0, allow_inf_nan=False)
    width: float = Field(ge=0.0, allow_inf_nan=False)


class RealConst3D(BaseModel):
    """实常数（*R）。竖向弯曲用 IY；IZ 为横向弯曲；J 扭转。"""
    id: int
    A: float = Field(gt=0)          # 截面积 m²
    IY: float = 0.0                 # 竖向弯曲惯性矩 m⁴
    IZ: float = 0.0                 # 横向弯曲惯性矩 m⁴
    J: float = 0.0                  # 扭转常数 m⁴
    G: float = 0.0                  # 剪切模量 Pa
    WT: float = 0.0                 # 上缘截面模量 m³（应力输出用）
    WB: float = 0.0                 # 下缘截面模量 m³
    WY: float = 0.0                 # 侧弯截面模量 m³
    WTORS: float = 0.0              # 扭转截面模量 m³
    IW: float = 0.0                 # 翘曲常数（仅 BEAM7）m⁶
    ADDMASS: float = 0.0            # 附加线质量 kg/m
    ISTRN: float = 0.0              # 初应变（可作初拉力：F=E·A·ISTRN）
    W: float = 0.0                  # 索单位长度重量 N/m（CABLE 垂度/Ernst 用）
    L0: float = 0.0                 # 无应力索长 m（0 = 取几何长度）
    HTH: float = 0.0                # 理论厚度 mm。0 表示没有。模型上的统一厚度优先。
    # B3 3D Timoshenko（opt-in）：有效剪切面积 m²；KY/KZ 为修正系数（×A）。
    # K 是双向同值简写。只有在 ModelSpec3D.shear3d=True 时内核才消费。
    ASY: float = 0.0
    ASZ: float = 0.0
    KY: float = 0.0
    KZ: float = 0.0
    K: float = 0.0
    #: 腹板总面积 m²（所有腹板之和）。剪应力 τ=V/AW 用。0 = 未提供，跳过剪应力验算。
    AW: float = 0.0
    #: 控制板厚 mm（腹板/翼缘中较厚者）。查 JTG D64 表 3.2.1 的厚度档用。
    #: 0 = 未提供，按 0 处理（落在 ≤16mm 档，偏不保守，故建造器都应填）。
    T_PLATE: float = 0.0
    #: 3D 温度 opt-in：ALPHA 线膨胀系数 1/℃、H 截面高度 m（梯度温度用）。
    #: 默认 0：既有 .dat 逐字节不变；只有非零才写进 *R。
    ALPHA: float = 0.0
    H: float = 0.0
    # opt-in 温度梯度截面宽度剖面（*TEMP_SECTION）；仅 TempProfile3D 存在时写出。
    temp_section: list[TempSectionPoint3D] = Field(default_factory=list)
    #: 逐单元材料非线性（opt-in，只在 3D 非线性路径生效）。内核
    #: `fem_3d_nl.hpp` 按 MATKIND=STEEL/CONCRETE 构造矩形等效纤维截面
    #: （Gauss-Legendre 网格，弹性段与 Kl12 的 EA/EIy/EIz 逐位一致）。
    #: MATKIND: ""（不写，= ELASTIC）| ELASTIC | STEEL（需 MATFY>0，理想弹塑性）
    #:          | CONCRETE（需 MATFT>0，受拉开裂退出）。
    #: MATNFY/MATNFZ：纤维网格数（沿 y/z），0 = 内核默认 8×4。
    MATKIND: str = ""
    MATFY: float = 0.0
    MATFT: float = 0.0
    MATNFY: int = 0
    MATNFZ: int = 0
    #: 混凝土梁截面的配筋（承载力验算用）。None = 无配筋信息（钢截面/索/
    #: 桁架杆不填），承载力验算跳过并说明。不写进 .dat、不参与力学求解。
    rebar: "RebarSpec3D | None" = None


class RebarSpec3D(BaseModel):
    """混凝土梁截面配筋（JTG 3362-2018 承载力验算用，验算侧信息）。

    尺寸单位 mm、面积 mm²、牌号照 `code_material`。**不写进 .dat、不参与
    求解**——它只给 `section_strength.check_capacity` 提供截面几何与配筋。

    - 矩形截面：``bf == b``（``bf`` 留 0 即退化为矩形）且 ``hf == 0``。
    - 工形 / T 形截面：``bf > b``（受压翼缘宽，箱梁顶板受压取箱宽）且
      ``hf > 0``（翼缘厚）。
    - 斜截面抗剪的 ``b`` 始终取**腹板宽度**（矩形=全宽；箱梁=各腹板宽之和）。
    - ``Asp_given=False``（默认）表示未显式给受压钢筋、按对称配筋 A's=As；
      置 True 后 ``Asp`` 按字面值取（可为 0，即单筋非对称配筋）。
    - ``negative_given=True`` 时启用**负弯矩面**（受压在底板、受拉在顶板）：
      底板宽/厚、顶板纵筋可与正弯矩面不同，``*_neg`` 为 None 表示沿用对应
      的正弯矩面值。不启用时负弯矩按正弯矩面对称近似，验算会给提示。
    """

    h: float = Field(gt=0)          # 截面全高 mm
    b: float = Field(gt=0)          # 腹板宽度 mm
    As: float = Field(gt=0)         # 受拉钢筋面积 mm²
    bf: float = 0.0                 # 受压翼缘宽度 mm（0=取 b，即矩形）
    hf: float = 0.0                 # 受压翼缘厚度 mm（0=矩形）
    as_: float = 50.0               # 受拉钢筋合力点至受拉边缘距离 mm
    asp: float = 40.0               # 受压钢筋合力点至受压边缘距离 mm
    Asp: float = 0.0                # 受压钢筋面积 mm²（Asp_given=True 时按字面值）
    Asp_given: bool = False         # False=未提供受压筋、按对称配筋；True=非对称/单筋
    Asv: float = 0.0                # 同一截面内箍筋各肢总面积 mm²（0=未配箍）
    sv: float = 150.0               # 箍筋间距 mm
    grade_rebar: str = "HRB400"     # 纵向钢筋牌号
    grade_stirrup: str = "HRB400"   # 箍筋牌号
    l0: float = 0.0                 # 构件计算长度 mm（表5.3.1稳定/§5.3.9二阶效应用；0=未提供）
    hollow: bool = False            # True=空心箱形截面（外 bf×h、腹板 2×(b/2)、翼缘 hf）
    negative_given: bool = False    # True=登记了负弯矩面（底板受压）
    bf_neg: float | None = None     # 底板（受压翼缘）宽 mm；None=沿用 bf
    hf_neg: float | None = None     # 底板厚 mm；None=沿用 hf
    As_neg: float | None = None     # 顶板受拉纵筋 mm²；None=沿用 As
    Asp_neg: float | None = None    # 底板受压纵筋 mm²；None=沿用 Asp
    as_neg: float | None = None     # 顶板筋合力点至顶缘 mm；None=沿用 as_
    asp_neg: float | None = None    # 底板筋合力点至底缘 mm；None=沿用 asp


class ElemTypeDef3D(BaseModel):
    """单元类型（*ET + *TYPE/*MAT/*REAL 三元组）。"""
    id: int
    kind: ElemKind3D
    mat: int = 1
    real: int = 1


class Element3D(BaseModel):
    id: int
    etype: int                      # 指向 ElemTypeDef3D.id
    n1: int
    n2: int
    # 成桥态无应力曲率（B5，opt-in，默认 0 = 既有行为逐位不变）
    # 与 FEM-Eigen fem_3d.hpp::Element3D 的 k0y/k0z 同名同单位（1/m）。
    # 只在 BEAM 单元有效；非有限值或写在非 BEAM 上由内核拒绝。
    k0y: float = 0.0
    k0z: float = 0.0
    # B2c opt-in：该单元 κ0 的施加龄期 tκ（天）。0 = 跟随模型 k0_creep_t/creep_t0。
    k0_age: float = 0.0
    # S1 opt-in：离散弹簧/质量/阻尼单元（对标 COMBIN14/MASS21）。
    # 默认全 0：既有 .dat 逐位不变；只有对应 kind 才把这些值写入 *EN。
    edof: int = 0                   # 1~6；0 = 默认（SPRING/DAMP=2 竖向，MASS=1~3 平动）
    spring_k: float = 0.0           # SPRING 刚度 N/m（转动 dof 为 N·m/rad）
    point_mass: float = 0.0         # MASS 点质量 kg
    damp_c: float = 0.0             # DAMP 阻尼 N·s/m（转动 dof 为 N·m·s/rad）
    # S2 opt-in：INERTER 惯容 kg（F = b·(a1−a2)，只进一致质量矩阵）
    inerter_b: float = 0.0          # 转动 dof 为 kg·m²
    # 3D 温度 opt-in：单元级覆盖 *R 的 ALPHA/H。默认 0 = 不参与，逐位不变。
    alpha: float = 0.0              # 线膨胀系数 1/℃（随 *R ALPHA= 继承，可覆盖）
    h: float = 0.0                  # 梁高 m（梯度用；随 *R H= 继承，可覆盖）
    # 内部角色：空=物理单元；"dof_placeholder"=为刚体 CE 转动自由度补齐的
    # MASS 占位（不表示真实质量，导出时跳过）。exclude=True 保证既有
    # model_dump() / 工程 JSON / 指纹完全不变。
    role: str = Field(default="", exclude=True, repr=False)
    # Python-only 来源元数据（如 MCT *OFFSET 刚域），不写 .dat 也不进 JSON；
    # 导出器仅在重新校验坐标、CE 与引用一致后据此还原原始端点并回写 *OFFSET。
    source: dict[str, Any] | None = Field(default=None, exclude=True, repr=False)


ReleaseComponent3D = Literal["N", "VY", "VZ", "T", "MY", "MZ"]
VALID_RELEASE_COMPONENTS_3D = frozenset({"N", "VY", "VZ", "T", "MY", "MZ"})


class Release3D(BaseModel):
    """三维 `*RELEASE` 梁端释放（仅 BEAM，线性静力/阶段；BEAM7 暂不支持）。

    ``end`` 用 ``I``/``J``（或 1/2）；``types`` 为局部自由度释放组合：
    N 轴力、VY/VZ 两个剪力、T 扭矩、MY/MZ 两个弯矩（与内核输出分量同名）。
    静力凝聚后释放端对应内力为 0；非线性/模态/屈曲路径暂不支持。
    """

    elem: int
    end: Literal["I", "J", 1, 2] = "J"
    types: list[ReleaseComponent3D] = Field(min_length=1)

    @property
    def end_code(self) -> str:
        return "I" if str(self.end).upper() in ("I", "1") else "J"

    @model_validator(mode="after")
    def _unique_types(self) -> "Release3D":
        if len(set(self.types)) != len(self.types):
            raise ValueError(f"三维梁端释放 {self.elem} 的释放分量重复")
        return self


def parse_release_3d_spec(value: Any) -> list[Release3D]:
    """解析三维梁端释放输入：``Release3D`` 数组、dict 或 JSON 字符串。

    空值/空串返回空表（不写 ``*RELEASE``）。JSON 对象键严格限制为
    ``elem`` / ``end`` / ``types``；``types`` 仅接受 N/VY/VZ/T/MY/MZ。
    该函数统一供 3D 建造器、ModelDoc 与测试调用，避免各处各写一套校验。
    """
    if value is None:
        return []
    if isinstance(value, str):
        raw = value.strip()
        if not raw:
            return []
        try:
            value = json.loads(raw)
        except Exception as exc:                       # noqa: BLE001
            raise ValueError(f"梁端释放 JSON 解析失败：{exc}") from exc
        if value is None:
            return []
    if isinstance(value, Release3D):
        return [value]
    if isinstance(value, dict):
        items: list[Any] = [value]
    elif isinstance(value, (list, tuple)):
        items = list(value)
    else:
        raise ValueError("梁端释放必须是 Release3D 数组、对象或 JSON 字符串")

    out: list[Release3D] = []
    allowed_keys = set(Release3D.model_fields)
    for idx, item in enumerate(items, start=1):
        if isinstance(item, Release3D):
            out.append(item)
            continue
        if not isinstance(item, dict):
            raise ValueError(f"梁端释放第 {idx} 项必须是对象")
        unknown = sorted(set(item) - allowed_keys)
        if unknown:
            raise ValueError(
                f"梁端释放第 {idx} 项含未知键：{'、'.join(unknown)}；"
                "可用键：elem、end、types")
        obj = dict(item)
        if isinstance(obj.get("end"), str):
            end_raw = obj["end"].strip().upper()
            obj["end"] = {"1": 1, "2": 2}.get(end_raw, end_raw)
        raw_types = obj.get("types")
        if raw_types is not None:
            if not isinstance(raw_types, (list, tuple)):
                raise ValueError(
                    f"梁端释放第 {idx} 项的 types 必须是数组，如 [\"MY\"]")
            norm_types: list[str] = []
            for t in raw_types:
                s = str(t).strip().upper()
                if s not in VALID_RELEASE_COMPONENTS_3D:
                    raise ValueError(
                        f"梁端释放第 {idx} 项含不支持的分量 {t!r}"
                        "（仅支持 N/VY/VZ/T/MY/MZ）")
                norm_types.append(s)
            if not norm_types:
                raise ValueError(f"梁端释放第 {idx} 项的 types 不能为空")
            if len(set(norm_types)) != len(norm_types):
                raise ValueError(f"梁端释放第 {idx} 项的分量重复")
            obj["types"] = norm_types
        try:
            out.append(Release3D(**obj))
        except ValidationError as exc:
            first = exc.errors()[0] if exc.errors() else {}
            loc = ".".join(str(p) for p in first.get("loc", ()))
            msg = first.get("msg", str(exc))
            where = f"（{loc}）" if loc else ""
            raise ValueError(f"梁端释放第 {idx} 项非法{where}：{msg}") from exc
    return out


class ElementTemp3D(BaseModel):
    """三维 `*ELEMENT_TEMPERATURE`。温差 ℃，正值为升温。

    与 2D `bridge_spec.ElementTempDef` 同字段语义；elements 用单元号/区间/
    逗号列表（内核 `parseElemRange3` 展开）。kind 为 UNIFORM/GRADIENT。
    """
    elements: str
    kind: str = "UNIFORM"
    dT: float


class Boundary3D(BaseModel):
    """约束（*BOUNDARY）。dofs 为闭区间 [a, b]；BEAM7 节点可用 1..7。"""
    node: int
    dofs: tuple[int, int]
    value: float = 0.0              # 支座沉降/强制位移
    k: float = 0.0                  # >0 即弹性支承刚度 N/m


class NodalLoad3D(BaseModel):
    node: int
    dof: int                        # 1..6；BEAM7 节点的 dof7 为广义双力矩荷载
    value: float                    # N 或 N·m


class ElemLoad3D(BaseModel):
    """`*ELEMENT_LOAD`：作用在单元上的分布荷载（FEM-Eigen 3D 线性内核）。

    行格式 ``<单元号|区间> <方向> <q1> <q2>``，q 单位 N/m，
    q1/q2 分别是单元 i/j 端强度，方向为全局单位向量。
    ``dir`` 支持 GX/GY/GZ（全局轴）与 LX/LY/LZ（单元局部轴）。
    默认全空，既有 .dat 不输出这一段。
    """

    e_from: int
    e_to: int | None = None
    dir: str = "GZ"
    q1: float
    q2: float


class SelfWeight3D(BaseModel):
    """`*SELF_WEIGHT`：旧格式显式自重（与自动 DENS 自重叠加）。

    行格式 ``<ALL|单元号> <RHO|MASS> <value>``；RHO 为密度 kg/m³
    （乘 g·A），MASS 为线质量 kg/m（乘 g）。需要同时写 `*GRAVITY`
    才会生效（3D 内核 g 默认 0）。
    """

    who: str = "ALL"
    rule: str = "MASS"
    value: float


class Prestress3D(BaseModel):
    """一条预应力筋（施工阶段 *STAGE 的 PRESTRESS=，等效荷载法）。

    - ``elems``：连续梁单元 id（首尾即锚固端，必须首尾相接成一条开链）
    - ``P``：张拉控制力 N（正）；``e``：**端部**偏心 m（形心上方为正）
    - ``s``：矢高 = 跨中偏心 − 端部偏心（m，向上为正）。``s=0`` 是直线筋；
      ``s<0`` 跨中筋更低 → 跨内向上均布力 → **上拱**。
    - ``profile``：逐节点竖向偏心（m，形心上方为正），按 ``elems`` 的连续
      链顺序从首端到末端给出，长度必须是 ``len(elems)+1``；给出时核心按
      相邻节点间的分段直线筋段施加力/力矩（线性与非线性阶段同式），
      并与 ``e``/``s`` 互斥。空列表保持旧 ``E/S`` 路径逐位不变。
    - ``loss``：有效/张拉比（0 < loss ≤ 1），「总损失打包成一个数」的简化写法
    - ``loss_ref``：>0 时引用 ``ModelSpec3D.prestress_losses[loss_ref]``，由内核按
      JTG 3362-2018 §6.2 分项算 σl1~σl6 后取 σpe/σcon。**与 loss 互斥**；
      给了 loss_ref 就不写 ``LOSS=``，且强制走关键字模式（LOSSREF 只在那里支持）。

    直线筋（s=0）的等效荷载只有「两端一对轴压 + 两端一对偏心弯矩」，**不产生
    上拱**；上拱来自曲线筋（s≠0）的跨内反向均布力（q = −8Pe·s/L²）+ 两端锚固
    切线竖向力（4Pe·s/L）。曲线筋要求单元链**共线**（抛物线定义在首尾弦上），
    且上拱精度依赖跨内单元细分——单元越细越接近抛物线的二次弯矩。
    """
    elems: list[int] = Field(min_length=1)
    P: float = Field(gt=0)
    e: float = 0.0
    s: float = 0.0
    profile: list[float] = Field(default_factory=list)
    loss: float = Field(default=1.0, gt=0.0, le=1.0)
    # 分项损失表编号。0 = 用上面的 loss（默认路径，.dat 逐位不变）。
    loss_ref: int = Field(default=0, ge=0)
    # 束面积 m²。0 表示没给：校核不得用缺省面积去判 σpe ≤ 0.75 fpk；
    # 与下面的 Ep 同时 >0 时参与 *STAGE COUPLE=1 组合截面协同刚度。
    Ap: float = 0.0
    # 钢束弹性模量 Pa（默认 0 = 不启用组合截面协同刚度，既有算例逐位不变）。
    Ep: float = 0.0
    # B-6c opt-in（*STAGE COUPLE=1 水平向偏心与扭转协同）：
    # 沿梁局部 y 轴的水平偏心 ey（m），或逐节点水平偏心 ey_profile
    # （点数须为 len(elems)+1，与 ey 互斥）。仅关键字模式 EY=/EYPROFILE=
    # 导出，且要求所在 Stage3D.couple=True 与 Ap>0/Ep>0；默认零污染。
    ey: float = 0.0
    ey_profile: list[float] = Field(default_factory=list)
    # 抗拉强度标准值 Pa。0 表示校核时用 1860 MPa。
    fpk: float = 0.0

    @model_validator(mode="after")
    def _check_profile(self) -> "Prestress3D":
        if self.profile:
            if not (math.isfinite(float(self.e)) and math.isfinite(float(self.s))):
                raise ValueError("3D 阶段束 PROFILE 的 E/S 必须为有限数值")
            if float(self.e) != 0.0 or float(self.s) != 0.0:
                raise ValueError(
                    "3D 阶段束 PROFILE 与 E/S 互斥（逐节点偏心已完整定义线形）")
            if len(self.profile) != len(self.elems) + 1:
                raise ValueError(
                    f"3D 阶段束 PROFILE 点数必须等于 ELEM 链节点数"
                    f"（{len(self.elems) + 1}），当前 {len(self.profile)}")
            if any(not math.isfinite(float(v)) for v in self.profile):
                raise ValueError("3D 阶段束 PROFILE 含非有限偏心距")
        if not math.isfinite(float(self.ey)):
            raise ValueError("3D 阶段束 ey 必须为有限数值")
        if self.ey_profile:
            if self.ey != 0.0:
                raise ValueError("3D 阶段束 ey 与 ey_profile 互斥")
            if len(self.ey_profile) != len(self.elems) + 1:
                raise ValueError(
                    f"3D 阶段束 ey_profile 点数必须等于 ELEM 链节点数"
                    f"（{len(self.elems) + 1}），当前 {len(self.ey_profile)}")
            if any(not math.isfinite(float(v)) for v in self.ey_profile):
                raise ValueError("3D 阶段束 ey_profile 含非有限偏心距")
        if (self.ey != 0.0 or self.ey_profile) and not (self.Ap > 0.0 and self.Ep > 0.0):
            raise ValueError("3D 阶段束 ey/ey_profile 需要同时给出 Ap>0 与 Ep>0")
        return self


class PrestressLoss3D(BaseModel):
    """一张分项预应力损失参数表（JTG 3362-2018 §6.2），对应内核 `*PRESTRESS_LOSS`。

    单位一律 SI：应力 Pa、长度 m、角度 rad、温度 °C。字段名与内核键名的映射
    见 :meth:`to_dat`。σl2 默认按直线筋（ΣΔl/l·Ep）；opt-in ``l2_anti=1``
    时按附录 G 考虑反摩擦，代表值取张拉端 x=0（``l2_repr_x`` 目前只支持 0）。
    σl6 默认由 ``eps_cs`` / ``phi`` 用户直给；opt-in ``c2d=1`` 用附录 C 显式表值龄期
    （``eps0`` / ``phi0`` 由用户按表 C.1.2 / C.2.2 核对录入并自行做 C50 以上
    32.4/fck 折减，程序只按解析发展公式组装 εcs/φ，不查表、不拟合兜底）；
    ``c_skip=1`` 显式声明 σl6 不参与（区别于缺值报错）。
    opt-in ``final_effective=True``（``FINAL=1``）把 σl3/σl5/σl6 计入最终有效比；
    3D 阶段束还可启用 ``stage_evolve=True``（``STAGEEVOL=1``，需
    ``final_effective=True``、``c2d=1``、``c_skip=0`` 且全部阶段 ``TIME>0``、
    不倒退），按首次张拉阶段 ``t0`` 与后续阶段 ``t`` 重算 σl6 并增量更新 Pe；
    可与阶段放张/重新激活同用，放张期间保留理论龄期状态但不施加结构增量。

    默认值不是「规范推荐值」，只是让算例能跑起来的常见量级；工程使用必须
    逐项按实际管道、锚具、材料与龄期填写。
    """
    sigma_con: float = Field(gt=0)          # σcon，Pa
    Ep: float = 1.95e11                     # 预应力筋弹模 Pa
    Ec: float = 3.45e10                     # 混凝土弹模 Pa
    fpk: float = 1.86e9                     # 抗拉强度标准值 Pa
    mu: float = 0.25                        # σl1 摩擦系数 μ
    k: float = 0.0015                       # σl1 局部偏差系数 k，1/m
    theta: float = 0.0                      # σl1 切线夹角和 θ，rad
    x: float = 0.0                          # σl1 张拉端至截面管道长 m
    delta_l: float = 0.0                    # σl2 ΣΔl，m
    l: float = Field(default=10.0, gt=0)     # σl2 张拉端至锚固端长 m
    t1: float = 0.0                         # σl3 张拉时场地温度 °C
    t2: float = 0.0                         # σl3 养护最高温度 °C
    sigma_pc4: float = 0.0                  # σl4 混凝土法向压应力 Pa
    sigma_pc6: float = 0.0                  # σl6 同上 Pa
    psi: float = 1.0                        # σl5 张拉系数 Ψ（1.0 一次 / 0.9 超张拉）
    zeta: float = 0.3                       # σl5 松弛系数 ζ
    eps_cs: float = 0.0                     # σl6 收缩应变
    phi: float = 0.0                        # σl6 徐变系数
    rho: float = 0.0                        # σl6 配筋率 ρ
    rho_ps: float = 1.0                     # σl6 ρps
    post: bool = True                       # True 后张 / False 先张
    rebar: bool = False                     # True 预应力螺纹钢筋的 σl5 口径
    l2_anti: int = 0                        # 0=直线筋（默认）；1=附录 G 反摩擦
    l2_repr_x: int = 0                      # 代表截面，目前只支持 0（张拉端）
    # σl6 附录 C 表值龄期口径（默认全关，不写进 .dat）
    c2d: int = 0                            # 1=用附录 C 显式表值龄期算 εcs/φ
    c_skip: int = 0                         # 1=显式声明 σl6 不参与（与 c2d 互斥）
    eps0: float = 0.0                       # εcs0（表 C.1.2，C50 以上用户已折减）
    phi0: float = 0.0                       # φ0（表 C.2.2，C50 以上用户已折减）
    c_rh: float = 0.0                       # 环境相对湿度 RH（%）
    c_h: float = 0.0                        # 理论厚度 h=2A/u（mm）
    c_t0: float = 0.0                       # 加载龄期 t0（d）
    c_ts: float = 0.0                       # 收缩开始龄期 ts（d）
    c_t: float = 0.0                        # 计算龄期 t（d）
    final_effective: bool = False            # opt-in FINAL=1：后期损失也进入有效预应力比
    stage_evolve: bool = False               # opt-in STAGEEVOL=1：3D 阶段按 TIME 演化 σl6

    @model_validator(mode="after")
    def _check_stage_evolve(self) -> "PrestressLoss3D":
        if self.stage_evolve:
            if not self.final_effective:
                raise ValueError("stage_evolve=True 需要 final_effective=True（最终有效预应力口径）")
            if self.c2d != 1:
                raise ValueError("stage_evolve=True 需要 c2d=1（附录 C 龄期口径）")
            if self.c_skip:
                raise ValueError("stage_evolve=True 不能与 c_skip=1 同时启用")
        return self

    def to_dat(self, table_id: int) -> str:
        """输出内核 `*PRESTRESS_LOSS` 的一行。

        反摩擦键与 σl6 附录 C 键仅在显式启用时追加，
        默认 22 键行与历史版本逐位一致。
        """
        kv = [
            ("SIGMA_CON", self.sigma_con), ("EP", self.Ep), ("EC", self.Ec),
            ("FPK", self.fpk), ("MU", self.mu), ("K", self.k),
            ("THETA", self.theta), ("X", self.x), ("DELTA_L", self.delta_l),
            ("L", self.l), ("T1", self.t1), ("T2", self.t2),
            ("SIGMA_PC4", self.sigma_pc4), ("SIGMA_PC6", self.sigma_pc6),
            ("PSI", self.psi), ("ZETA", self.zeta), ("ECS", self.eps_cs),
            ("PHI", self.phi), ("RHO", self.rho), ("RHOPS", self.rho_ps),
            ("POST", 1 if self.post else 0), ("REBAR", 1 if self.rebar else 0),
        ]
        if self.l2_anti or self.l2_repr_x:
            kv.extend([("L2ANTI", self.l2_anti), ("L2REPX", self.l2_repr_x)])
        if self.c_skip:
            kv.append(("C_SKIP", self.c_skip))
        elif self.c2d:
            kv.extend([
                ("C2D", self.c2d), ("EPS0", self.eps0), ("PHI0", self.phi0),
                ("C_RH", self.c_rh), ("C_H", self.c_h), ("C_T0", self.c_t0),
                ("C_TS", self.c_ts), ("C_T", self.c_t),
            ])
        if self.final_effective:
            kv.append(("FINAL", 1))
        if self.stage_evolve:
            kv.append(("STAGEEVOL", 1))
        return f"{table_id} " + " ".join(f"{k}={fmt(v)}" for k, v in kv)


class TempProfile3D(BaseModel):
    """3D `*TEMP_PROFILE` / `*STAGE_TEMP_PROFILE` 规范竖向温度梯度。

    字段与 2D bridge_spec.TempProfileDef 一致：T1/T2 为 ℃，A/B/H 为 m；
    程序 A 是 T2 深度（规范 0.10 m），程序 B 是归零深度（规范 A_std）。
    """
    elements: str = "ALL"
    T1: float = 0.0
    T2: float = 0.0
    A: float = Field(default=0.10, gt=0.0)
    B: float = 0.0
    H: float = 0.0

    @field_validator("T1", "T2", "A", "B", "H")
    @classmethod
    def _finite_profile(cls, v: float) -> float:
        if not math.isfinite(float(v)):
            raise ValueError("温度梯度参数必须为有限数")
        return float(v)


class StageBoundary3D(BaseModel):
    """3D ``*STAGE_BOUNDARY`` / ``*STAGE_UNBOUNDARY`` 阶段内增/删约束。

    ``dofs`` 为闭区间 ``(a, b)``（1~6；BEAM7 节点允许 7）。与 2D 同口径，
    每阶段从基础 ``boundaries`` 重新开始，只应用本阶段的解除与新增约束；
    ``value`` 只在新增约束（``*STAGE_BOUNDARY``）时有意义，表示施工阶段强制位移。
    """

    node: int
    dofs: tuple[int, int] = (3, 3)
    value: float = 0.0

    @field_validator("dofs")
    @classmethod
    def _valid_dofs(cls, v: tuple[int, int]) -> tuple[int, int]:
        a, b = int(v[0]), int(v[1])
        if not (1 <= a <= b <= 7):
            raise ValueError("阶段约束自由度区间必须满足 1 <= a <= b <= 7")
        return (a, b)

    @field_validator("value")
    @classmethod
    def _finite_value(cls, v: float) -> float:
        if not math.isfinite(float(v)):
            raise ValueError("阶段支座 VALUE 必须为有限数")
        return float(v)


class StageUnload3D(BaseModel):
    """3D ``*STAGE_UNLOAD`` 阶段内卸除累计阶段荷载（节点或单元分布）。

    两种互斥写法：
    - ``node`` + ``dofs``：卸除该节点/自由度上此前累计的全部 ``*STAGE_LOAD``；
    - ``elems``：卸除这些单元上此前累计的全部 ``*STAGE_ELEMENT_LOAD``。

    每阶段先卸后加；``dofs`` 为闭区间 ``(a, b)``（1~6；BEAM7 节点允许 7）。
    """

    node: int | None = None
    dofs: tuple[int, int] | None = None
    elems: list[int] = Field(default_factory=list)

    @field_validator("dofs")
    @classmethod
    def _valid_dofs(cls, v: tuple[int, int] | None) -> tuple[int, int] | None:
        if v is None:
            return None
        a, b = int(v[0]), int(v[1])
        if not (1 <= a <= b <= 7):
            raise ValueError("阶段卸荷自由度区间必须满足 1 <= a <= b <= 7")
        return (a, b)

    @model_validator(mode="after")
    def _one_form(self) -> "StageUnload3D":
        if self.elems:
            if self.node is not None or self.dofs is not None:
                raise ValueError("StageUnload3D 的 elems 与 node/dofs 只能取一")
            clean: list[int] = []
            for raw in self.elems:
                if isinstance(raw, bool):
                    raise ValueError("阶段卸荷 elems 不能是布尔值")
                try:
                    eid = int(raw)
                except (TypeError, ValueError) as exc:
                    raise ValueError(f"阶段卸荷 elems 含非法单元号：{raw!r}") from exc
                if eid <= 0:
                    raise ValueError(f"阶段卸荷 elems 只允许正整数：{raw!r}")
                clean.append(eid)
            if len(set(clean)) != len(clean):
                raise ValueError("阶段卸荷 elems 不能重复")
            self.elems = clean
            return self
        if self.node is None:
            raise ValueError("StageUnload3D 需要 elems 或 node+dofs")
        if self.dofs is None:
            self.dofs = (3, 3)
        return self


class StageElemLoad3D(BaseModel):
    """3D ``*STAGE_ELEMENT_LOAD`` 阶段内单元分布荷载（线性阶段内核）。

    ``elems`` 为单元号列表；``dir`` 取 GX/GY/GZ/LX/LY/LZ；``q1``/``q2`` 为
    单元 i/j 端线荷载强度（N/m）。等价于 ``*STAGE_ELEMENT_LOAD <阶段>
    ELEM=<列表> DIR=<dir> Q1=<q1> Q2=<q2>``。
    """

    elems: list[int]
    q1: float
    q2: float
    dir: str = "GZ"

    @field_validator("elems", mode="before")
    @classmethod
    def _valid_elems(cls, v: list[int]) -> list[int]:
        if not isinstance(v, (list, tuple)):
            raise ValueError("阶段单元温度 elems 必须是单元号数组")
        clean: list[int] = []
        for raw in v:
            if isinstance(raw, bool):
                raise ValueError("阶段单元分布荷载 elems 不能是布尔值")
            try:
                eid = int(raw)
            except (TypeError, ValueError) as exc:
                raise ValueError(f"阶段单元分布荷载 elems 含非法单元号：{raw!r}") from exc
            if eid <= 0:
                raise ValueError(f"阶段单元分布荷载 elems 只允许正整数：{raw!r}")
            clean.append(eid)
        if not clean:
            raise ValueError("阶段单元分布荷载 elems 不能为空")
        if len(set(clean)) != len(clean):
            raise ValueError("阶段单元分布荷载 elems 不能重复")
        return clean

    @field_validator("dir")
    @classmethod
    def _valid_dir(cls, v: str) -> str:
        d = str(v or "").strip().upper()
        if d not in ("GX", "GY", "GZ", "LX", "LY", "LZ"):
            raise ValueError("阶段单元分布荷载方向仅支持 GX/GY/GZ/LX/LY/LZ")
        return d

    @field_validator("q1", "q2")
    @classmethod
    def _finite_q(cls, v: float) -> float:
        x = float(v)
        if not math.isfinite(x):
            raise ValueError("阶段单元分布荷载 Q1/Q2 必须为有限数")
        return x


class StageGravity3D(BaseModel):
    """3D ``*STAGE_GRAVITY`` 阶段重力场（线性阶段内核，opt-in）。

    等价于 ``*STAGE_GRAVITY <阶段> GX=<gx> GY=<gy> GZ=<gz>``，单位 m/s^2。
    自声明阶段起生效并延续到后续阶段；自动密度自重按单元在首次处于有重力
    阶段时只计一次，显式 :class:`StageSelfWeight3D` 才是本阶段增量。
    """

    gx: float = 0.0
    gy: float = 0.0
    gz: float = 0.0

    @field_validator("gx", "gy", "gz")
    @classmethod
    def _finite_g(cls, v: float) -> float:
        if isinstance(v, bool):
            raise ValueError("阶段重力分量不能是布尔值")
        x = float(v)
        if not math.isfinite(x):
            raise ValueError("阶段重力分量必须为有限数")
        return x


class StageSelfWeight3D(BaseModel):
    """3D ``*STAGE_SELF_WEIGHT`` 阶段增量显式自重（线性阶段内核，opt-in）。

    ``elems`` 为 ``None`` 表示 ``ALL``（本阶段全部已激活单元），否则为非空
    单元号列表；``rule`` 取 ``RHO``（密度 kg/m³，乘 g·A）或 ``MASS``
    （线质量 kg/m，乘 g）；``value`` 为对应数值。规则在本阶段增量叠加，
    与自动密度自重可叠加；必须有本阶段或更早阶段的非零 ``*STAGE_GRAVITY``。
    """

    elems: list[int] | None = None
    rule: str = "RHO"
    value: float = 0.0

    @field_validator("elems")
    @classmethod
    def _valid_elems(cls, v: list[int] | None) -> list[int] | None:
        if v is None:
            return None
        if not isinstance(v, (list, tuple)):
            raise ValueError("阶段自重 elems 必须是单元号数组或 None(ALL)")
        clean: list[int] = []
        for raw in v:
            if isinstance(raw, bool):
                raise ValueError("阶段自重 elems 不能是布尔值")
            try:
                eid = int(raw)
            except (TypeError, ValueError) as exc:
                raise ValueError(f"阶段自重 elems 含非法单元号：{raw!r}") from exc
            if eid <= 0:
                raise ValueError(f"阶段自重 elems 只允许正整数：{raw!r}")
            clean.append(eid)
        if not clean:
            raise ValueError("阶段自重 elems 不能为空列表（ALL 请用 null 或 'ALL'）")
        if len(set(clean)) != len(clean):
            raise ValueError("阶段自重 elems 不能重复")
        return clean

    @field_validator("rule")
    @classmethod
    def _valid_rule(cls, v: str) -> str:
        r = str(v or "").strip().upper()
        if r not in ("RHO", "MASS"):
            raise ValueError("阶段自重规则仅支持 RHO/MASS")
        return r

    @field_validator("value")
    @classmethod
    def _finite_value(cls, v: float) -> float:
        if isinstance(v, bool):
            raise ValueError("阶段自重 VALUE 不能是布尔值")
        x = float(v)
        if not math.isfinite(x):
            raise ValueError("阶段自重 VALUE 必须为有限数")
        return x


class StageElemTemp3D(BaseModel):
    """3D ``*STAGE_ELEMENT_TEMPERATURE`` 阶段逐单元温度增量（线性阶段）。

    等价于 ``*STAGE_ELEMENT_TEMPERATURE <阶段> ELEM=<列表/区间> KIND=<UNIFORM|GRADIENT>
    DT=<dT ℃>``；``elems`` 为非空不重复单元号列表，``kind`` 取 UNIFORM/GRADIENT，
    ``dt`` 为 ℃。GRADIENT 仅支持 BEAM 且需梁高 H，温度按本阶段增量施加、不跨阶段继承。
    """

    elems: list[int]
    kind: str = "UNIFORM"
    dt: float = 0.0

    @field_validator("elems")
    @classmethod
    def _valid_elems(cls, v: list[int]) -> list[int]:
        clean: list[int] = []
        for raw in v:
            if isinstance(raw, bool):
                raise ValueError("阶段单元温度 elems 不能是布尔值")
            try:
                eid = int(raw)
            except (TypeError, ValueError) as exc:
                raise ValueError(f"阶段单元温度 elems 含非法单元号：{raw!r}") from exc
            if eid <= 0:
                raise ValueError(f"阶段单元温度 elems 只允许正整数：{raw!r}")
            clean.append(eid)
        if not clean:
            raise ValueError("阶段单元温度 elems 不能为空")
        if len(set(clean)) != len(clean):
            raise ValueError("阶段单元温度 elems 不能重复")
        return clean

    @field_validator("kind")
    @classmethod
    def _valid_kind(cls, v: str) -> str:
        k = str(v or "").strip().upper()
        if k not in ("UNIFORM", "GRADIENT"):
            raise ValueError("阶段单元温度 KIND 仅支持 UNIFORM/GRADIENT")
        return k

    @field_validator("dt", mode="before")
    @classmethod
    def _finite_dt(cls, v: float) -> float:
        if isinstance(v, bool):
            raise ValueError("阶段单元温度 DT 不能是布尔值")
        x = float(v)
        if not math.isfinite(x):
            raise ValueError("阶段单元温度 DT 必须为有限数")
        return x


def _parse_unload_dofs_3d(raw: Any, label: str) -> tuple[int, int]:
    """严格解析 3D 阶段卸荷自由度：整数、``a-b`` 或二元数组，限制 1~7。"""
    if isinstance(raw, bool):
        raise ValueError(f"{label} 的 dofs 不能是布尔值")
    if isinstance(raw, int):
        a = b = raw
    elif isinstance(raw, str):
        text = raw.strip()
        if not text:
            raise ValueError(f"{label} 的 dofs 不能为空")
        if "-" in text:
            parts = text.split("-")
            if len(parts) != 2:
                raise ValueError(f"{label} 的 dofs 区间非法：{raw!r}")
            try:
                a, b = int(parts[0]), int(parts[1])
            except ValueError as exc:
                raise ValueError(f"{label} 的 dofs 区间非法：{raw!r}") from exc
        else:
            try:
                a = b = int(text)
            except ValueError as exc:
                raise ValueError(f"{label} 的 dofs 非法：{raw!r}") from exc
    elif isinstance(raw, (list, tuple)) and len(raw) == 2:
        if any(isinstance(v, bool) for v in raw):
            raise ValueError(f"{label} 的 dofs 不能是布尔值")
        try:
            a, b = int(raw[0]), int(raw[1])
        except (TypeError, ValueError) as exc:
            raise ValueError(f"{label} 的 dofs 非法：{raw!r}") from exc
    else:
        raise ValueError(
            f"{label} 的 dofs 必须是整数、'3'/'2-4' 字符串或 [a,b] 数组")
    if not (1 <= a <= b <= 7):
        raise ValueError(f"{label} 的 dofs 必须满足 1<=a<=b<=7：{raw!r}")
    return (a, b)


def parse_stage_unloads_3d(raw: Any) -> list[tuple[int, StageUnload3D]]:
    """解析 3D 阶段卸荷配置（JSON 字符串或列表），返回 ``[(stage, StageUnload3D)]``。

    两种互斥写法：
    - ``{"stage": 2, "node": 17, "dofs": "3"}``（dofs 可为单值、``a-b`` 或
      ``[a,b]``，1~7；普通 BEAM 节点实际上限由模型/建造器复核）；
    - ``{"stage": 2, "elems": [3, 4]}``（卸除这些单元上累计阶段分布荷载）。
    """
    if raw is None:
        return []
    if isinstance(raw, str):
        text = raw.strip()
        if not text:
            return []
        try:
            raw = json.loads(text)
        except Exception as exc:  # noqa: BLE001
            raise ValueError(f"阶段卸荷 JSON 解析失败：{exc}") from exc
    if not isinstance(raw, (list, tuple)):
        raise ValueError(
            "3D 阶段卸荷配置必须是 JSON 数组，每项形如 "
            "{\"stage\":2,\"node\":17,\"dofs\":\"3\"} 或 "
            "{\"stage\":2,\"elems\":[3,4]}")
    out: list[tuple[int, StageUnload3D]] = []
    seen_pairs: dict[int, set[tuple[int, int]]] = {}
    seen_elems: dict[int, set[int]] = {}
    for i, item in enumerate(raw, start=1):
        label = f"3D 阶段卸荷第 {i} 项"
        if not isinstance(item, dict):
            raise ValueError(f"{label} 必须是 JSON 对象")
        has_elems = "elems" in item
        has_node = ("node" in item) or ("dofs" in item)
        if has_elems and has_node:
            raise ValueError(f"{label} 的 elems 与 node/dofs 只能取一")
        if not has_elems and not has_node:
            raise ValueError(f"{label} 需要 elems 或 node+dofs")
        allowed = {"stage", "elems"} if has_elems else {"stage", "node", "dofs"}
        unknown = sorted(set(item) - allowed)
        if unknown:
            raise ValueError(f"{label} 含未知键：{'、'.join(unknown)}")
        if "stage" not in item:
            raise ValueError(f"{label} 缺少 stage")
        sid = item["stage"]
        if isinstance(sid, bool) or not isinstance(sid, int) or sid <= 0:
            raise ValueError(f"{label} 的 stage 必须为正整数")
        if has_elems:
            elems_raw = item.get("elems")
            if not isinstance(elems_raw, (list, tuple)) or not elems_raw:
                raise ValueError(f"{label} 的 elems 必须是非空整数数组")
            try:
                model = StageUnload3D(elems=list(elems_raw))
            except ValidationError as exc:
                msg = exc.errors()[0].get("msg", str(exc)) if exc.errors() else str(exc)
                raise ValueError(f"{label} 非法：{msg}") from exc
            seen = seen_elems.setdefault(sid, set())
            dup = sorted(set(model.elems) & seen)
            if dup:
                raise ValueError(f"{label} 重复卸荷单元 {dup}")
            seen.update(model.elems)
            out.append((sid, model))
        else:
            for key in ("node", "dofs"):
                if key not in item:
                    raise ValueError(f"{label} 缺少 {key}")
            node = item["node"]
            if isinstance(node, bool) or not isinstance(node, int) or node <= 0:
                raise ValueError(f"{label} 的 node 必须为正整数")
            dofs = _parse_unload_dofs_3d(item["dofs"], label)
            pairs = {(node, d) for d in range(dofs[0], dofs[1] + 1)}
            seen = seen_pairs.setdefault(sid, set())
            dup = sorted(pairs & seen)
            if dup:
                dup_txt = "、".join(f"N{n}/DOF{d}" for n, d in dup)
                raise ValueError(f"{label} 重复卸荷 {dup_txt}")
            seen.update(pairs)
            out.append((sid, StageUnload3D(node=node, dofs=dofs)))
    return out


def parse_stage_elem_loads_3d(raw: Any) -> list[tuple[int, StageElemLoad3D]]:
    """解析 3D 阶段单元分布荷载配置，返回 ``[(stage, StageElemLoad3D)]``。

    每项严格为 ``{"stage": 1, "elems": [1, 2], "dir": "GZ", "q1": -5000,
    "q2": -5000}``（``dir`` 缺省 GZ；未知键/坏阶段/空或重复 elems/非法方向/
    非有限 Q 值给中文错误）。
    """
    if raw is None:
        return []
    if isinstance(raw, str):
        text = raw.strip()
        if not text:
            return []
        try:
            raw = json.loads(text)
        except Exception as exc:  # noqa: BLE001
            raise ValueError(f"阶段单元分布荷载 JSON 解析失败：{exc}") from exc
    if not isinstance(raw, (list, tuple)):
        raise ValueError(
            "3D 阶段单元分布荷载配置必须是 JSON 数组，每项形如 "
            "{\"stage\":1,\"elems\":[1,2],\"dir\":\"GZ\",\"q1\":-5000,\"q2\":-5000}")
    out: list[tuple[int, StageElemLoad3D]] = []
    for i, item in enumerate(raw, start=1):
        label = f"3D 阶段单元分布荷载第 {i} 项"
        if not isinstance(item, dict):
            raise ValueError(f"{label} 必须是 JSON 对象")
        unknown = sorted(set(item) - {"stage", "elems", "dir", "q1", "q2"})
        if unknown:
            raise ValueError(f"{label} 含未知键：{'、'.join(unknown)}")
        for key in ("stage", "elems", "q1", "q2"):
            if key not in item:
                raise ValueError(f"{label} 缺少 {key}")
        sid = item["stage"]
        if isinstance(sid, bool) or not isinstance(sid, int) or sid <= 0:
            raise ValueError(f"{label} 的 stage 必须为正整数")
        try:
            load = StageElemLoad3D(
                elems=item["elems"], dir=item.get("dir", "GZ"),
                q1=item["q1"], q2=item["q2"])
        except ValidationError as exc:
            msg = exc.errors()[0].get("msg", str(exc)) if exc.errors() else str(exc)
            raise ValueError(f"{label} 非法：{msg}") from exc
        out.append((sid, load))
    return out


def parse_stage_gravities_3d(raw: Any) -> list[tuple[int, StageGravity3D]]:
    """解析 3D 阶段重力配置，返回 ``[(stage, StageGravity3D)]``。

    每项严格为 ``{"stage": 1, "gx": 0, "gy": 0, "gz": -9.81}``（m/s²）；
    未知键、坏阶段、同阶段重复重力、缺分量或非有限值给中文错误。
    """
    if raw is None:
        return []
    if isinstance(raw, str):
        text = raw.strip()
        if not text:
            return []
        try:
            raw = json.loads(text)
        except Exception as exc:  # noqa: BLE001
            raise ValueError(f"阶段重力 JSON 解析失败：{exc}") from exc
    if not isinstance(raw, (list, tuple)):
        raise ValueError(
            "3D 阶段重力配置必须是 JSON 数组，每项形如 "
            "{\"stage\":1,\"gx\":0,\"gy\":0,\"gz\":-9.81}")
    out: list[tuple[int, StageGravity3D]] = []
    seen: set[int] = set()
    for i, item in enumerate(raw, start=1):
        label = f"3D 阶段重力第 {i} 项"
        if not isinstance(item, dict):
            raise ValueError(f"{label} 必须是 JSON 对象")
        unknown = sorted(set(item) - {"stage", "gx", "gy", "gz"})
        if unknown:
            raise ValueError(f"{label} 含未知键：{'、'.join(unknown)}")
        for key in ("stage", "gx", "gy", "gz"):
            if key not in item:
                raise ValueError(f"{label} 缺少 {key}")
        sid = item["stage"]
        if isinstance(sid, bool) or not isinstance(sid, int) or sid <= 0:
            raise ValueError(f"{label} 的 stage 必须为正整数")
        if sid in seen:
            raise ValueError(f"{label} 重复定义阶段 {sid} 的重力")
        seen.add(sid)
        try:
            gravity = StageGravity3D(
                gx=item["gx"], gy=item["gy"], gz=item["gz"])
        except ValidationError as exc:
            msg = exc.errors()[0].get("msg", str(exc)) if exc.errors() else str(exc)
            raise ValueError(f"{label} 非法：{msg}") from exc
        out.append((sid, gravity))
    return out


def parse_stage_self_weights_3d(raw: Any) -> list[tuple[int, StageSelfWeight3D]]:
    """解析 3D 阶段显式自重配置，返回 ``[(stage, StageSelfWeight3D)]``。

    每项严格为 ``{"stage": 1, "elems": "ALL" 或 [1,2], "rule": "RHO",
    "value": 2500}``；``elems`` 支持 ``"ALL"``、正整数数组或单个正整数；
    未知键/缺字段/坏阶段/空或重复 elems/非法 RULE/非有限 VALUE 给中文错误。
    """
    if raw is None:
        return []
    if isinstance(raw, str):
        text = raw.strip()
        if not text:
            return []
        try:
            raw = json.loads(text)
        except Exception as exc:  # noqa: BLE001
            raise ValueError(f"阶段自重 JSON 解析失败：{exc}") from exc
    if not isinstance(raw, (list, tuple)):
        raise ValueError(
            "3D 阶段自重配置必须是 JSON 数组，每项形如 "
            "{\"stage\":1,\"elems\":\"ALL\",\"rule\":\"RHO\",\"value\":2500}")
    out: list[tuple[int, StageSelfWeight3D]] = []
    for i, item in enumerate(raw, start=1):
        label = f"3D 阶段自重第 {i} 项"
        if not isinstance(item, dict):
            raise ValueError(f"{label} 必须是 JSON 对象")
        unknown = sorted(set(item) - {"stage", "elems", "rule", "value"})
        if unknown:
            raise ValueError(f"{label} 含未知键：{'、'.join(unknown)}")
        for key in ("stage", "elems", "rule", "value"):
            if key not in item:
                raise ValueError(f"{label} 缺少 {key}")
        sid = item["stage"]
        if isinstance(sid, bool) or not isinstance(sid, int) or sid <= 0:
            raise ValueError(f"{label} 的 stage 必须为正整数")
        elems_raw = item["elems"]
        if isinstance(elems_raw, str):
            if elems_raw.strip().upper() != "ALL":
                raise ValueError(f"{label} 的 elems 只支持 'ALL' 或正整数数组")
            elems_val: list[int] | None = None
        elif isinstance(elems_raw, (list, tuple)):
            elems_val = list(elems_raw)
        elif (isinstance(elems_raw, int) and not isinstance(elems_raw, bool)
              and elems_raw > 0):
            elems_val = [elems_raw]
        else:
            raise ValueError(f"{label} 的 elems 只支持 'ALL' 或正整数数组")
        try:
            weight = StageSelfWeight3D(
                elems=elems_val, rule=item["rule"], value=item["value"])
        except ValidationError as exc:
            msg = exc.errors()[0].get("msg", str(exc)) if exc.errors() else str(exc)
            raise ValueError(f"{label} 非法：{msg}") from exc
        out.append((sid, weight))
    return out


def parse_stage_temperatures_3d(raw: Any) -> list[tuple[int, float]]:
    """解析 3D 阶段均匀温度增量配置，返回 ``[(stage, dt)]``。

    每项严格为 ``{"stage": 1, "dt": 15}``（℃）；未知键、坏阶段、同阶段重复、
    缺字段或非有限值给中文错误。
    """
    if raw is None:
        return []
    if isinstance(raw, str):
        text = raw.strip()
        if not text:
            return []
        try:
            raw = json.loads(text)
        except Exception as exc:  # noqa: BLE001
            raise ValueError(f"阶段均匀温度 JSON 解析失败：{exc}") from exc
    if not isinstance(raw, (list, tuple)):
        raise ValueError(
            "3D 阶段均匀温度配置必须是 JSON 数组，每项形如 "
            "{\"stage\":1,\"dt\":15}")
    out: list[tuple[int, float]] = []
    seen: set[int] = set()
    for i, item in enumerate(raw, start=1):
        label = f"3D 阶段均匀温度第 {i} 项"
        if not isinstance(item, dict):
            raise ValueError(f"{label} 必须是 JSON 对象")
        unknown = sorted(set(item) - {"stage", "dt"})
        if unknown:
            raise ValueError(f"{label} 含未知键：{'、'.join(unknown)}")
        for key in ("stage", "dt"):
            if key not in item:
                raise ValueError(f"{label} 缺少 {key}")
        sid = item["stage"]
        if isinstance(sid, bool) or not isinstance(sid, int) or sid <= 0:
            raise ValueError(f"{label} 的 stage 必须为正整数")
        if sid in seen:
            raise ValueError(f"{label} 重复定义阶段 {sid} 的均匀温度")
        seen.add(sid)
        raw_dt = item["dt"]
        if isinstance(raw_dt, bool):
            raise ValueError(f"{label} 的 dt 不能是布尔值")
        try:
            dt = float(raw_dt)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"{label} 的 dt 必须为有限数") from exc
        if not math.isfinite(dt):
            raise ValueError(f"{label} 的 dt 必须为有限数")
        out.append((sid, dt))
    return out


def parse_stage_element_temperatures_3d(
        raw: Any) -> list[tuple[int, StageElemTemp3D]]:
    """解析 3D 阶段逐单元温度增量配置，返回 ``[(stage, StageElemTemp3D)]``。

    每项严格为 ``{"stage": 1, "elems": [1,2], "kind": "GRADIENT", "dt": 10}``；
    未知键/缺字段/坏阶段/空或重复 elems/坏 KIND/非有限 DT 给中文错误。
    """
    if raw is None:
        return []
    if isinstance(raw, str):
        text = raw.strip()
        if not text:
            return []
        try:
            raw = json.loads(text)
        except Exception as exc:  # noqa: BLE001
            raise ValueError(f"阶段单元温度 JSON 解析失败：{exc}") from exc
    if not isinstance(raw, (list, tuple)):
        raise ValueError(
            "3D 阶段单元温度配置必须是 JSON 数组，每项形如 "
            "{\"stage\":1,\"elems\":[1,2],\"kind\":\"GRADIENT\",\"dt\":10}")
    out: list[tuple[int, StageElemTemp3D]] = []
    for i, item in enumerate(raw, start=1):
        label = f"3D 阶段单元温度第 {i} 项"
        if not isinstance(item, dict):
            raise ValueError(f"{label} 必须是 JSON 对象")
        unknown = sorted(set(item) - {"stage", "elems", "kind", "dt"})
        if unknown:
            raise ValueError(f"{label} 含未知键：{'、'.join(unknown)}")
        for key in ("stage", "elems", "kind", "dt"):
            if key not in item:
                raise ValueError(f"{label} 缺少 {key}")
        sid = item["stage"]
        if isinstance(sid, bool) or not isinstance(sid, int) or sid <= 0:
            raise ValueError(f"{label} 的 stage 必须为正整数")
        elems_raw = item["elems"]
        if isinstance(elems_raw, (list, tuple)):
            elems_val = list(elems_raw)
        elif (isinstance(elems_raw, int) and not isinstance(elems_raw, bool)
              and elems_raw > 0):
            elems_val = [elems_raw]
        else:
            raise ValueError(f"{label} 的 elems 必须是非空正整数数组")
        try:
            temp = StageElemTemp3D(
                elems=elems_val, kind=item["kind"], dt=item["dt"])
        except ValidationError as exc:
            msg = exc.errors()[0].get("msg", str(exc)) if exc.errors() else str(exc)
            raise ValueError(f"{label} 非法：{msg}") from exc
        out.append((sid, temp))
    return out


class Stage3D(BaseModel):
    """施工阶段（*STAGE + *STAGE_LOAD + *STAGE 行内的 TENSION= / L0= / PRESTRESS=）。

    注意：FEM-Eigen 3D 内核的 solveModel3DStages 只使用阶段荷载
    （m.loads 被忽略），因此所有荷载必须挂在某个阶段下。

    张拉两个键的区别（写错会得到完全不同的结果，见 input_format_3d.md）：
    - `tensions`：给**目标索力**，内核迭代无应力索长去命中它。这是"调索"，
      也是唯一能表达"这一阶段把索拉到 3200 kN"的写法。
    - `unstrained`：直接给**下料长度**，不迭代。用于"我知道这根索下多长"。
    同一根索同时出现在两处会被内核判为语义冲突并报错。

    预应力束（`prestress`）独立于索张拉：等效荷载是状态量（张拉一次、
    永久存在），阶段内只施加一次，效应通过累计位移延续。直线筋（s=0）与
    曲线筋（s≠0）都走这个字段，区别只在矢高。
    """

    id: int
    activate: list[int] = Field(default_factory=list)    # 激活单元 id
    deactivate: list[int] = Field(default_factory=list)  # 钝化单元 id
    loads: list[NodalLoad3D] = Field(default_factory=list)
    # 阶段内单元分布荷载（*STAGE_ELEMENT_LOAD，opt-in，3D 线性阶段）。
    elem_loads: list[StageElemLoad3D] = Field(default_factory=list)
    # 阶段重力/自重（*STAGE_GRAVITY / *STAGE_SELF_WEIGHT，opt-in，3D 线性阶段）。
    gravity: StageGravity3D | None = None
    self_weights: list[StageSelfWeight3D] = Field(default_factory=list)
    # 本阶段均匀温度增量（*STAGE_TEMPERATURE）与逐单元温度增量（*STAGE_ELEMENT_TEMPERATURE）。
    uniform_temperature: float | None = None
    element_temperatures: list[StageElemTemp3D] = Field(default_factory=list)
    # 阶段内卸除此前的累计 *STAGE_LOAD（*STAGE_UNLOAD，opt-in）。
    unloads: list[StageUnload3D] = Field(default_factory=list)
    tensions: dict[int, float] = Field(default_factory=dict)    # 单元号 → 目标索力 N
    unstrained: dict[int, float] = Field(default_factory=dict)  # 单元号 → 无应力索长 m
    prestress: list[Prestress3D] = Field(default_factory=list)  # 本阶段张拉的预应力束
    # 相对已积累内力的徐变增量。静定梁最终位移约为瞬时值的 (1+Δφ) 倍。
    creep_dphi: float = 0.0
    # 阶段末龄期（天）。>0 且模型写了徐变曲线时，内核用 φ(t)−φ(上一阶段) 代替 creep_dphi。
    time: float = 0.0
    # 分级顶推 CE constant 覆盖（opt-in）：CE 编号 → 本阶段顶推量。
    # 线性 stage 解增量，写本阶段新增 δ_i；非线性 stage 由内核累加为累计 Δ_i。
    # 空 = 不覆盖，stage 沿用 *CE 原常量，既有阶段算例逐位不变。
    ce_constants: dict[int, float] = Field(default_factory=dict)
    # 本阶段的规范竖向温度梯度（*STAGE_TEMP_PROFILE，opt-in）。
    temp_profiles: list[TempProfile3D] = Field(default_factory=list)
    # 阶段内支座增减（*STAGE_BOUNDARY / *STAGE_UNBOUNDARY，opt-in）。
    added_boundaries: list[StageBoundary3D] = Field(default_factory=list)
    removed_boundaries: list[StageBoundary3D] = Field(default_factory=list)
    # 阶段预应力生命周期：(张拉阶段, 阶段内束号)。固定束按 ±Pe 放张/重新激活；
    # STAGEEVOL=1 束按当前龄期有效力 ±Pe 操作，放张期间不追加龄期增量。
    prestress_release: list[tuple[int, int]] = Field(default_factory=list)
    prestress_reactivate: list[tuple[int, int]] = Field(default_factory=list)
    # B-6 内核主线 opt-in（*STAGE SECONDARY=1）：仅预应力工况真跑并逐梁端
    # 分离 JTG 3362 §6.1.6 主/次弯矩 M_p2 = M_r − M_1。默认 False 零污染。
    secondary: bool = False
    # B-6b 内核主线 opt-in（*STAGE COUPLE=1）：把本阶段活跃的 AP/Ep 束按
    # 平行轴定理并入混凝土组合截面刚度 EA / EIy。默认 False 零污染。
    couple: bool = False
    # B-6d 内核主线 opt-in（*STAGE BOND=1）：在 COUPLE=1 基础上耦合混凝土
    # 纤维受拉开裂本构与双线性粘结滑移退化。bond_l 特征传递长度 m；
    # bond_s0 / bond_su 峰值与完全退粘滑移 m。默认 False/0 零污染。
    bond: bool = False
    bond_l: float = 0.0
    bond_s0: float = 0.0
    bond_su: float = 0.0
    # B-6e 内核主线 opt-in（*STAGE CRACKHIST=1）：在 bond=True 基础上启用
    # 累计裂缝历史——受拉开裂不可逆（施工阶段时间尺度上不愈合），本阶段
    # 有效开裂比取 max(此前各阶段累计包络, 本阶段即时 ρ) 计算滑移与 η。
    # 默认 False 零污染。循环荷载退化（疲劳 S-N）无输入数据源，不在列。
    crack_hist: bool = False

    @model_validator(mode="after")
    def _check_couple_lateral(self) -> "Stage3D":
        # B-6c：水平偏心 EY= / EYPROFILE= 仅定义组合截面协同刚度通道，
        # 等效荷载通道不含水平偏心；无 COUPLE=1 时显式拒绝而不静默忽略。
        for ps in self.prestress:
            if ps.ey != 0.0 or ps.ey_profile:
                if not self.couple or not (ps.Ap > 0.0 and ps.Ep > 0.0):
                    raise ValueError(
                        "3D 阶段束的水平偏心 ey/ey_profile 需要同阶段 "
                        "couple=True 且给出 Ap>0 与 Ep>0")
        # B-6d：BOND=1 必须配合 COUPLE=1，且三项滑移参数显式给出并满足物理序。
        if self.bond:
            if not self.couple:
                raise ValueError("3D 阶段的 bond=True 需要同阶段 couple=True")
            if not (self.bond_l > 0.0 and math.isfinite(self.bond_l)
                    and 0.0 < self.bond_s0 < self.bond_su
                    and math.isfinite(self.bond_s0) and math.isfinite(self.bond_su)):
                raise ValueError(
                    "3D 阶段的 bond=True 需要 bond_l>0 且 0<bond_s0<bond_su（均为有限数）")
        elif self.bond_l != 0.0 or self.bond_s0 != 0.0 or self.bond_su != 0.0:
            raise ValueError("3D 阶段给出 bond_l/bond_s0/bond_su 但未开启 bond=True")
        # B-6e：CRACKHIST=1 只作用于粘结滑移链路，必须配合 bond=True；首阶段
        # 没有历史可累计，显式拒绝（用 bond=True 即可，不要静默等价）。
        if self.crack_hist:
            if not self.bond:
                raise ValueError(
                    "3D 阶段的 crack_hist=True 需要同阶段 bond=True"
                    "（累计开裂比只作用于粘结滑移链路）")
            if self.id <= 1:
                raise ValueError(
                    "3D 阶段的 crack_hist=True 需要至少一个先行阶段提供累计"
                    "开裂历史（首个阶段没有历史可累计，用 bond=True 即可）")
        return self


class Influence3D(BaseModel):
    """影响线自由度（*INFLUENCE_3D <node> <dof>）。"""
    node: int
    dof: int = Field(ge=1, le=6)


class Lane3D(BaseModel):
    """车道荷载（*LANE_3D）。

    CODE="JTG_D60" 时由内核按车道首末节点距离 L 自动取
    qk=10.5 kN/m、Pk(L)（L≤5m:270kN，L≥50m:360kN，线性内插）。

    横向布载（横向分布系数法）：单梁模型横向只有一个节点，算不出严格
    横向影响面，规范上用「横向分布系数」把多车道并排布载折进纵向影响线
    包络：m = lane_count · reduction · eccentricity。三个量缺省（1, 1.0, 1.0）
    时退化为旧的单车道近似。

    汽车冲击（JTG D60）：`impact` 是**放大倍数**（1+μ），不是纯冲击系数 μ。
    索承体系下若 `impact` 缺省（1.0），内核按成桥态切线刚度求竖向一阶弯曲
    基频 f1 自动填 1+μ；显式写非 1.0 则尊重手动值。
    """
    nodes: list[int] = Field(min_length=2)   # 车道纵列节点（顺序即行车方向）
    q: float = 0.0                           # N/m（CODE 模式下可缺省）
    p: float = 0.0                           # N
    dof: int = 3                             # 加载方向自由度（3=竖向）
    impact: float = 1.0                      # 冲击放大倍数（1+μ；缺省 1=不计冲击）
    reduction: float = 1.0                   # 多车道横向折减系数（JTG D60 表 4.3.1-5）
    lane_count: int = 1                      # 横向设计车道数
    eccentricity: float = 1.0                # 偏载增大系数（横向偏载放大）
    code: str = ""                           # "JTG_D60" 或空


class LaneSurface3D(BaseModel):
    """车行道面（`*LANE_SURFACE_3D`）：规则网格上的影响面加载定义。

    内核 `surfaceGridNode` 用「交点坐标」定位节点：给定纵向节点 `xNodes` 与
    横向节点 `yNodes`，每个交点必须是**坐标 ( nodes[xn].x , nodes[yn].y ) 处
    真实存在的节点**，否则内核报「需要规则的节点网格」。因此前处理侧必须先
    校验网格完整性（`validate_model()` 里逐交点查），不能等到内核抛错。

    `reduction` / `lane_count` 与 `*LANE_3D` 语义一致（多车道横向折减）；
    `dof` 是加载方向（3D 竖向为 3）；`impact` 是**放大倍数 1+μ**，1.0 表示
    交给内核按竖向基频自动取。
    """

    x_nodes: list[int] = Field(min_length=2)   # 纵向节点（顺序即行车方向）
    y_nodes: list[int] = Field(min_length=1)   # 横向节点（定义车道宽度方向）
    q: float = 0.0                             # N/m（CODE 模式下可缺省）
    p: float = 0.0                             # N
    dof: int = 3                               # 加载方向自由度（3=竖向）
    reduction: float = 1.0                     # 多车道横向折减系数
    lane_count: int = 1                        # 横向设计车道数
    impact: float = 1.0                        # 冲击放大倍数（1+μ）
    code: str = ""                             # "JTG_D60" 或空

    def to_dat(self) -> str:
        """输出一行 `*LANE_SURFACE_3D`：键序与内核解析一致，与 3D 既有段同风格。"""
        parts = ["X_NODES=" + ",".join(str(i) for i in self.x_nodes),
                 "Y_NODES=" + ",".join(str(i) for i in self.y_nodes)]
        if self.code:
            parts.append(f"CODE={self.code}")
        else:
            parts.append(f"Q={self.q:.10g}")
            parts.append(f"P={self.p:.10g}")
        parts.append(f"DOF={self.dof}")
        if self.reduction != 1.0:
            parts.append(f"REDUCTION={self.reduction:.10g}")
        if self.lane_count != 1:
            parts.append(f"LANE_COUNT={self.lane_count}")
        if self.impact != 1.0:
            parts.append(f"IMPACT={self.impact:.10g}")
        return " ".join(parts)


class CableSpec3D(BaseModel):
    """一根待定索：单元 id + 梁侧锚点 + 目标成桥索力（0 = 自动定）。"""
    elem: int
    anchor: int = 0                 # 0 = 由几何自动判定（z 较低的那端）
    tension: float = 0.0            # N，拉为正；<=0 表示自动


class SuspPlane3D(BaseModel):
    """双索面悬索桥的**附加**索平面（第二索面及以后）。

    plane 0 仍由 :class:`CableBridge3D` 的 `tower1/tower2/main_cable/hangers`
    直接描述——旧 `.dat` 一字不变。本类只承载镜像出来的索面，输出为
    `*SUSP_BRIDGE_PLANE_n` / `*MAINCABLE_n` / `*HANGER_n` 段；内核按 n 循环找形。
    """
    tower1: int
    tower2: int
    main_cable: list[int] = Field(default_factory=list)
    hangers: list[int] = Field(default_factory=list)


class CableBridge3D(BaseModel):
    """成桥态求解工况（对应内核 *CABLE_BRIDGE 段）。

    MODE：
      - COMPLETION：成桥态闭环。由设计线形反算下料索长，并迭代制造线形
        （= 预抬高）。这是"施工控制"真正要的东西。
      - TENSION：已给全目标索力，只做无应力索长迭代找形。
      - STATIC：按 .dat 里给的 L0（无应力索长）直接做几何非线性静力。

    悬索桥额外用 ``system`` / ``sag`` / ``tower1`` / ``tower2`` /
    ``main_cable`` / ``hangers`` 描述主缆体系（内核 *SUSP_BRIDGE 段）。
    ``system`` 非空即走悬索桥找形：主缆线形由恒载决定，不能由几何给定。
    """
    mode: Literal["COMPLETION", "TENSION", "STATIC"] = "COMPLETION"
    method: Literal["MINENERGY", "RIGID"] = "MINENERGY"   # 自动定索力方法
    nl_steps: int = 3
    newton: int = 30
    max_iter: int = 20
    tol: float = 1e-8
    tol_tension: float = 1e-7
    min_tension_fraction: float = 0.02
    deck_load: float = 0.0          # 桥面恒载合计 N（仅用于竖向平衡校核）
    verbose: bool = False
    cables: list[CableSpec3D] = Field(default_factory=list)

    # B-7b opt-in（*CABLE_BRIDGE LIVE_STATE=1）：成桥态一致切线刚度上
    # 输出逐车道 × 逐主梁端的 N/My/Vz 活载影响线数组，供同位置并发状态组合。
    # 默认 false：不写该关键字，既有 .dat 与 *_cable.txt 逐位不变。
    live_state: bool = False

    # ---- 悬索桥（*SUSP_BRIDGE / *MAINCABLE / *HANGER）----
    system: Literal["", "EARTH", "SELF"] = ""   # 地锚式 / 自锚式；空 = 斜拉桥
    # 协作体系（斜拉-悬索组合）opt-in：*CABLE_BRIDGE SYSTEM=COOP。
    # 与 system（锚固类型）独立存储、互不覆盖；默认 false → 走既有单体系路径。
    cooperative: bool = False
    sag: float = 0.0                # 主跨矢高 m（>0 时优先于矢跨比）
    tower1: int = 0                 # 塔顶节点（必须在主缆链上）
    tower2: int = 0
    main_cable: list[int] = Field(default_factory=list)   # 主缆单元，按链序
    hangers: list[int] = Field(default_factory=list)      # 吊索单元
    #: 附加索面（双索面时恰有 1 个）。空 = 单索面，.dat 逐字节不变。
    planes: list[SuspPlane3D] = Field(default_factory=list)
    deck_e0: float = 0.0            # 加劲梁单元号区间（输出梁轴力用）
    deck_e1: float = 1e12

    # ---- 悬索桥施工阶段（内核 *ERECTION 段）----
    # 给定成桥主缆下料长度 L0 的逐阶段找形：空缆 → 从跨中对称吊装一期恒载
    # （钢箱梁自重 Q1）→ 合拢 → 二期铺装 Q2（成桥态）。矢高是结果不是输入。
    erection: bool = False          # 是否生成施工阶段模拟方案
    erection_q1: float = 0.0        # 一期恒载 N/m（钢箱梁自重，吊装阶段施加）
    erection_q2: float = 0.0        # 二期恒载 N/m（铺装+护栏，合拢后施加）
    erection_panels: int = 1        # 每次对称吊装的吊点对数（每次对称吊 2 段）

    # ================= opt-in 键（默认一个都不写，既有 .dat 逐字节不变）=====
    # 下面这批键是内核 `readCfg` 早已解析、但此前 BridgeStudio 侧**无任何
    # 入口**的：只能靠算例脚本手拼文本行注入 .dat（`ansys_bridge_completion`
    # / `ansys_stage_stability` 就是这么干的），主链 ModelSpec3D 表达不出来。
    # 全部用"哨兵默认值 = 不写"的方式补齐，保证零污染。
    #
    # 迭代控制
    max_len_iter: int = 0           # MAXLENITER：索长迭代上限，0 = 不写（内核默认 15）
    #: MINABS：目标索力**绝对**下限 N。与 MINT（占恒载份额）是两条独立约束，
    #: 0 = 不写。写 0 与不写语义不同（内核 minTension 默认就是 0），故用 0 表示不写。
    min_tension_abs: float = 0.0
    #: SENSITIVITY：索长灵敏度矩阵口径 LOWRANK | FULL | FIXEDPOINT。空 = 不写
    #: （内核默认 LOWRANK）。写错内核直接抛「未知 SENSITIVITY」，故这里先拦。
    sensitivity: str = ""

    # 成桥目标索力优化（[OPT] 段；`cable_opt_3d` 已能解析产物，但输入端此前无门）
    optimize: bool = False          # OPTIMIZE=1
    #: OPTOBJ：MINMAXM | MINENERGY。空 = 不写（内核默认 MINMAXM）。
    opt_objective: str = ""
    #: OPTBALANCE：塔顶水平力软约束开关。None = 不写（内核默认 1）。
    opt_balance: bool | None = None
    #: TMAX：索力上界 N。0 = 不写（内核默认 1.5×RIGID 解）。
    opt_t_max: float = 0.0

    # 体系合理性守卫（三条判据；内核默认 sysGuard=true，SYSGUARD=0 仅供诊断）
    #: None = 不写（= 开启）。False 写 SYSGUARD=0，报告会标成诊断态、
    #: 不许拿它当设计合格判定。
    sys_guard: bool | None = None
    sys_deck_min: float | None = None   # SYSDECKMIN：索承担桥面恒载的最小份额
    sys_deck_max: float | None = None   # SYSDECKMAX：同上，最大份额
    sys_adj_max: float | None = None    # SYSADJMAX：同跨相邻索力比上限

    # 协作体系内核级写回迭代（只对 SYSTEM=COOP 有意义）
    coop_find: bool = False         # COOP_FIND=1
    coop_find_max: int = 0          # COOP_FIND_MAX，0 = 不写（内核默认 16）

    # 极值点稳定路径分析（球面弧长法；独立模式，不参与找形）
    #: STABILITY=1 时内核按 `stab_basis` 分流：
    #:   REFERENCE（默认）→ 独立 `<stem>_stability.txt`，参考构形上跟踪全过程；
    #:   COMPLETION      → **不提前 return**，走完成桥态闭环后把 [STABILITY]
    #:                     段挂在主结果文件 [END] 前；
    #:   STAGE           → 指定施工阶段中间态，独立 `<stem>_stage_stability.txt`。
    #: 三种 basis 的输出文件**不同、量也不同**，不许互相当成对方的 λ。
    stability: bool = False
    #: STABASIS：空 = 不写（内核默认 REFERENCE）。
    stab_basis: str = ""
    #: PATHMETHOD：空 = 不写（内核默认 SPHERE，目前唯一实现）。
    path_method: str = ""
    #: 控制点（位移-荷载曲线取哪个自由度）。STABILITY=1 时**必须给**：
    #: ctrl_node=0 会被内核判 invalid_control_dof 直接报错，前处理先拦。
    ctrl_node: int = 0
    ctrl_dof: int = 0               # 0 = 不写（内核默认 2）
    ctrl_target: float | None = None  # CTRLTARGET：控制位移目标（默认 1.0）
    #: 弧长参数三件套。0 = 不写（内核默认 ds0=0.02、DSMIN=1e-7、DSMAX=0.2）。
    ds0: float = 0.0
    ds_min: float = 0.0
    ds_max: float = 0.0
    #: PSI：弧长法载荷因子缩放。0 = 不写（默认 1.0）。**注意本键与
    #: `PrestressLoss3D.psi`（σl5 张拉系数）同名但分属不同段，不要混用。**
    stab_psi: float = 0.0
    max_path_step: int = 0          # MAXPATHSTEP，0 = 不写（默认 400）
    stab_iter: int = 0              # STABITER，0 = 不写（默认 30）
    stab_tol: float = 0.0           # STABTOL，0 = 不写（默认 1e-7）
    #: STRAIN：0 工程应变 / 1 对数应变。-1 = 不写（内核默认 0）。
    strain: int = -1
    #: STAGEID：STABASIS=STAGE 时取第几个施工阶段。0 = 不写。
    #: 内核 stageId<=0 会写 ERROR=stage_id_missing，不静默退化成成桥态。
    stab_stage_id: int = 0
    #: `*STABILITY_LOAD` 增量参考荷载（F_inc）。**不进 `model.loads`**——
    #: 内核 readModel3D 静默忽略该段，成桥态恒载 F0 因此不被污染。
    #: 与 `loads` 混写会让"增量参考荷载"和"恒载"分不开，是口径错误。
    stab_loads: list[NodalLoad3D] = Field(default_factory=list)


class ConstraintEquationTerm3D(BaseModel):
    """约束方程的一项：coef · u(node, dof) = ...。dof 为 1~6。"""
    node: int
    dof: int = Field(ge=1, le=6)
    coef: float


class ConstraintEquation3D(BaseModel):
    """约束方程：Σ coef_i·u(node_i, dof_i) = constant（索鞍顶推等相对位移）。"""
    id: int
    constant: float = 0.0
    terms: list[ConstraintEquationTerm3D] = Field(default_factory=list)
    # Python-only 来源元数据（如 MCT *RIGIDLINK），不写 .dat 也不进 JSON；
    # 导出器仅在重新校验 CE/坐标一致后据此回写，防止把一般 CE/刚域误判成刚接。
    source: dict[str, Any] | None = Field(default=None, exclude=True, repr=False)


#: 3D 顶层温度段在**阶段模型**上仍不可用（内核阶段求解读取阶段增量，顶层段会被
#: 拒绝以避免「所有阶段自动重复施加」的歧义）；阶段模型改用 Stage3D 的温度字段。
#: 消息放在模块级：`to_dat()` 与界面预检引用同一份文本。
TEMP3D_STAGE_REJECT = (
    "3D 阶段模型不支持顶层 *TEMPERATURE / *ELEMENT_TEMPERATURE："
    "请写入 Stage3D.uniform_temperature / Stage3D.element_temperatures，"
    "内核会写成 *STAGE_TEMPERATURE / *STAGE_ELEMENT_TEMPERATURE 按阶段增量施加；"
    "规范折线温度梯度请写入 Stage3D.temp_profiles。")

#: 3D 阶段模型不接受顶层分布荷载、重力与自重（与 FEM-Eigen readModel3D 同口径）。
#: 顶层 *CLOAD 仍保留给单阶段一次成桥模型的报告双写通道；这里只拦内核明确
#: 拒绝的段，并在导出阶段就地报错，避免启动内核后才触发未捕获异常/超时。
LOAD3D_STAGE_REJECT = (
    "3D 阶段模型不支持顶层 *ELEMENT_LOAD / *GRAVITY / *SELF_WEIGHT："
    "请改用 Stage3D.elem_loads / Stage3D.gravity / Stage3D.self_weights，"
    "内核会写成 *STAGE_ELEMENT_LOAD / *STAGE_GRAVITY / *STAGE_SELF_WEIGHT。")

#: 索承非线性内核（cable_solver）**不消费** `*TEMPERATURE`：实测同一悬索模型
#: 开/关 20 ℃，位移逐位相同（比值 1.0），即段写进去了但没有效应。静默当成
#: "已加温度"比报错更危险（结果看着正常、其实少了一个工况），所以显式拒绝。
TEMP3D_CABLE_IGNORED = (
    "3D 索承模型（cable_solver 非线性找形）不消费 *TEMPERATURE："
    "实测同模型开/关 20 ℃ 位移逐位相同，写了也没有温度效应，故显式拒绝而不是静默忽略。")


def _temp_selector_ids_3d(sel: str) -> list[int]:
    out: list[int] = []
    nonempty = 0
    for part in str(sel or "").replace("，", ",").split(","):
        part = part.strip()
        if not part:
            continue
        nonempty += 1
        if "-" in part:
            a, z = part.split("-", 1)
            if int(z) < int(a):
                raise ValueError(f"单元区间倒置：{part}")
            out.extend(range(int(a), int(z) + 1))
        else:
            out.append(int(part))
    if nonempty == 0:
        raise ValueError("单元选择符为空")
    return out


def _temp_profile_errors_3d(model: Any) -> list[str]:
    """3D 温度梯度契约校验（validate_model_3d / check_optins 共用同一份）。"""
    errs: list[str] = []
    e_by_id = {int(e.id): e for e in getattr(model, "elements", []) or []}
    et_by_id = {int(t.id): t for t in getattr(model, "etypes", []) or []}

    def check(label: str, lst: list[Any]) -> None:
        for i, tp in enumerate(lst):
            where = f"{label} 第 {i + 1} 条 *TEMP_PROFILE"
            if tp.A <= 0.0:
                errs.append(f"{where} 的 A 必须大于 0")
            if tp.B > 0.0 and tp.B < tp.A:
                errs.append(f"{where} 的 B={tp.B:g} 不能小于 A={tp.A:g}")
            if tp.H < 0.0:
                errs.append(f"{where} 的 H 不能为负")
            sel = str(tp.elements or "").strip()
            if not sel:
                errs.append(f"{where} 缺少单元选择符")
                continue
            if sel.upper() == "ALL":
                continue
            try:
                ids = _temp_selector_ids_3d(sel)
            except (TypeError, ValueError):
                errs.append(f"{where} 单元选择符非法：{sel!r}")
                continue
            for eid in ids:
                e = e_by_id.get(eid)
                if e is None:
                    errs.append(f"{where} 引用了不存在的单元 {eid}")
                    continue
                et = et_by_id.get(int(e.etype))
                if et is None or et.kind != "BEAM":
                    errs.append(f"{where} 只支持 BEAM 单元；单元 {eid} 不是 BEAM")

    if getattr(model, "stages", None) and getattr(model, "temp_profiles", None):
        errs.append(
            "3D 阶段模型不支持顶层 *TEMP_PROFILE：请写入 Stage3D.temp_profiles，"
            "内核会写成 *STAGE_TEMP_PROFILE 按阶段施加")
    check("顶层", list(getattr(model, "temp_profiles", []) or []))
    for st in getattr(model, "stages", []) or []:
        check(f"阶段 {st.id}", list(getattr(st, "temp_profiles", []) or []))
    return errs


class ModelSpec3D(BaseModel):
    """三维模型完整规范。to_dat() 输出 fem_3d.hpp 可直接读取的 .dat。"""
    title: str = "untitled_3d"
    nodes: list[Node3D] = Field(default_factory=list)
    materials: list[Material3D] = Field(default_factory=list)
    reals: list[RealConst3D] = Field(default_factory=list)
    etypes: list[ElemTypeDef3D] = Field(default_factory=list)
    elements: list[Element3D] = Field(default_factory=list)
    boundaries: list[Boundary3D] = Field(default_factory=list)
    # 三维梁端释放（opt-in，默认空 -> 不写 *RELEASE 段、既有 .dat 逐位不变）
    releases: list[Release3D] = Field(default_factory=list)
    # Midas *ELASTICLINK TENS/COMP 单向连接不写 .dat；经 mct_semantics 顶层
    # 字段随 ImportedProject 工程 JSON 持久化，见 mct_semantics.py。
    # 线性求解由 solver_3d 的活动集迭代按当前激活集合生成临时 SPRING。
    mct_tenscomp_links: list[dict[str, Any]] = Field(
        default_factory=list, exclude=True, repr=False)
    loads: list[NodalLoad3D] = Field(default_factory=list)  # 仅静力求解用
    # opt-in 动力工况：只作为模态后处理的输入，**不写进 .dat**。
    # 两者全空时求解链逐位不变；有工况时才在 SolveResult.dynamic 出结果。
    spectrum_cases: list[SpectrumCase] = Field(default_factory=list)
    time_history_cases: list[TimeHistoryCase] = Field(default_factory=list)
    # 真实单元分布荷载 / 重力加速度（3D 线性内核已支持）。
    # 默认全空 / 全零：不含这两段的既有 .dat 逐字节不变。
    # 3D 内核的 g 默认就是 0（与 2D 的 gy=-9.81 不同），必须显式写
    # *GRAVITY 才启用自重，否则含 DENS 的模态/成桥态算例不受影响。
    elem_loads: list[ElemLoad3D] = Field(default_factory=list)
    self_weights: list[SelfWeight3D] = Field(default_factory=list)
    gravity: tuple[float, float, float] = (0.0, 0.0, 0.0)
    # 3D 温度荷载（opt-in，对标 2D + Midas ETMP/GTMP）。默认 None / 空表 →
    # *TEMPERATURE / *ELEMENT_TEMPERATURE 段一个字节都不写，逐位不变。
    # 均匀温度 ΔT 作用全场；单元温度按 UNIFORM/GRADIENT 逐单元展开。
    uniform_temperature: float | None = None
    element_temperatures: list[ElementTemp3D] = Field(default_factory=list)
    # 3D 规范折线温度梯度（opt-in）：无阶段模型写 *TEMP_PROFILE；阶段模型写
    # Stage3D.temp_profiles 的 *STAGE_TEMP_PROFILE。
    temp_profiles: list[TempProfile3D] = Field(default_factory=list)
    # B3 3D Timoshenko 总开关。默认 False → 不写 *SHEAR3D，旧 .dat 逐位不变。
    shear3d: bool = False
    # 约束方程（索鞍顶推等相对位移工况；opt-in，默认空 → 逐位不变）。
    # 罚系数 <=0 时内核按结构最大对角刚度*1e8 自适应。
    ces: list[ConstraintEquation3D] = Field(default_factory=list)
    ce_penalty: float = 1e12
    # G22 opt-in：线性三维 CABLE 只受拉（受压退出）活动集迭代。默认 False →
    # 不写 *CABLE_TENSION_ONLY，既有 .dat 与结果逐位不变。仅适用于无阶段、
    # 无垂度 W= / 无应力索长 L0= 的静力模型；有这些语义时拒绝并路由到
    # cable_stayed 共转列式内核，防止线性梁格静默算出错误索力。
    cable_tension_only: bool = False
    cable_tension_only_max_iter: int = 30
    cable_tension_only_tol: float = 0.0
    # 地震等效静力荷载 opt-in（与 spectrum_cases / time_history_cases 联用）：
    # 内核在模态段追加 Q 行输出 Mφ 的 6 自由度分量，供 seismic_combination.py
    # 构造与 K/M 完全同源的等效静力恢复力 p = ω²·q·Mφ 并并入 JTG 2231 地震组合。
    # 默认 False → 不写 *SEISMIC_EQUIV，既有 .dat 与模态段逐位不变。
    seismic_equiv: bool = False
    stages: list[Stage3D] = Field(default_factory=list)
    # 分项预应力损失表：编号 → 参数。只有束写了 `loss_ref` 才会被引用；
    # 空表不输出任何内容，既有 .dat 逐位不变。
    prestress_losses: dict[int, PrestressLoss3D] = Field(default_factory=dict)
    # P1-5 opt-in：钢束几何对象只作 Python 侧布置/辅助表真源，
    # **不写进 .dat、不参与求解**。默认空时全部导出与结果表逐位不变。
    # 只有显式用 tendon_geometry 生成的 Prestress3D 才进入阶段预应力。
    tendons: list[TendonDef] = Field(default_factory=list)
    # §45 opt-in：板壳静力工况（plate_shell_3d.PlateShellCase），只作 Python
    # 侧 16 DOF Kirchhoff 薄板求解真源，**不写进 .dat、不进内核求解**。
    # 默认空时 .dat、梁系结果与既有算例逐位不变。用 Any 避免模块循环依赖。
    plate_cases: list[Any] = Field(default_factory=list)
    influences: list[Influence3D] = Field(default_factory=list)
    lanes: list[Lane3D] = Field(default_factory=list)
    # 车行道面（`*LANE_SURFACE_3D`，opt-in）：X_NODES × Y_NODES 定义的规则网格，
    # 配合 `influences` 求**影响面**（每纵向位置取横向最不利）。默认 None →
    # 一个字节都不写，既有 3D .dat 逐位不变。与 `lanes`（单纵列 *LANE_3D）
    # 并存但互不替代：一个有横向维度，一个只有纵向。
    lane_surface: "LaneSurface3D | None" = None
    # 实际轴列/轮位扫描工况（Python-only；**不写进 .dat**）：每项可为
    # `SurfaceVehicleCase`（单车/同步车队）或 `SurfaceLaneGroup`（多车道固定
    # 横向位置、各自纵向最不利后叠加，亦可用含 `lanes` 的 dict）。由 solver_3d
    # 在已有 `*LANE_SURFACE_3D` 影响面结果上逐项扫描，结果挂
    # `SolveResult.surface_vehicle`；空表 = 未请求，默认求解与 .dat 不变。
    surface_vehicle_cases: list[Any] = Field(default_factory=list)
    cable_bridge: "CableBridge3D | None" = None
    # 全模型一个徐变系数。刚度用 E/(1+χφ)。0 表示不折减。
    # 这不是按龄期分阶段的 AEMM。
    creep_phi: float = 0.0
    creep_chi: float = 0.8
    # B2c opt-in：κ0 与龄期徐变耦合。默认 False → 不写 K0COUPLE，旧行为逐位不变。
    # 开启后 Eeff(t)=E/(1+χ·φκ(t)) 同时进装配刚度与 κ0 等效固端矩；旧 DPHI
    # 等效荷载在耦合下关闭，避免同一份应力被 χφ 与 Δφ 各松弛一次。
    k0_creep_couple: bool = False
    k0_creep_t: float = 0.0
    # 徐变曲线 φ=φ0·[(t−t0)/(βH+t−t0)]^power。φ0=0 表示不按龄期。
    # 阶段 TIME 给出后，增量是相邻龄期的 φ 差，后加的荷载不从第一天起徐变。
    creep_phi0: float = 0.0
    creep_t0: float = 7.0
    creep_beta_h: float = 700.0
    creep_power: float = 0.3
    # 三者都大于 0 时，名义徐变系数和 βH 由内核按 JTG 3362 附录 C.2.1 计算。
    # 不写 PHI0。相对湿度为百分数，理论厚度为 mm，fcm 为圆柱体平均强度 MPa。
    creep_rh: float = 0.0
    creep_h: float = 0.0
    creep_fcm: float = 0.0
    # 干燥开始龄期（天）。0 表示与加载龄期相同。只在规范收缩里使用。
    shrinkage_ts: float = 0.0
    # 自由收缩应变，正值为缩短。0 表示不计。全模型一个值，不按龄期。
    shrinkage_ecs: float = 0.0

    # -------------------------------------------------- 校验
    @model_validator(mode="after")
    def _check_refs(self) -> "ModelSpec3D":
        node_ids = {n.id for n in self.nodes}
        if len(node_ids) != len(self.nodes):
            raise ValueError("节点编号重复")
        et_ids = {t.id for t in self.etypes}
        if len(et_ids) != len(self.etypes):
            raise ValueError("单元类型编号重复")
        mat_ids = {m.id for m in self.materials}
        real_ids = {r.id for r in self.reals}
        if len(real_ids) != len(self.reals):
            raise ValueError("实常数编号重复")

        for t in self.etypes:
            if t.mat not in mat_ids:
                raise ValueError(f"单元类型 {t.id} 引用了不存在的材料 {t.mat}")
            if t.real not in real_ids:
                raise ValueError(f"单元类型 {t.id} 引用了不存在的实常数 {t.real}")

        elem_ids = set()
        for e in self.elements:
            if e.id in elem_ids:
                raise ValueError(f"单元编号重复: {e.id}")
            elem_ids.add(e.id)
            if e.etype not in et_ids:
                raise ValueError(f"单元 {e.id} 引用了不存在的单元类型 {e.etype}")
            for nd in (e.n1, e.n2):
                if nd not in node_ids:
                    raise ValueError(f"单元 {e.id} 引用了不存在的节点 {nd}")
            if e.k0_age < 0.0:
                raise ValueError(f"单元 {e.id} 的 k0_age/tκ 必须非负")
        if self.k0_creep_couple and not any(
                e.k0y != 0.0 or e.k0z != 0.0 for e in self.elements):
            raise ValueError("k0_creep_couple=True 至少需要一条 BEAM 单元给出 k0y/k0z")

        kind_of = {t.id: t.kind for t in self.etypes}
        real_of = {r.id: r for r in self.reals}
        elem_by_id = {e.id: e for e in self.elements}
        for r in self.releases:
            e = elem_by_id.get(r.elem)
            if e is None:
                raise ValueError(f"三维梁端释放引用了不存在的单元 {r.elem}")
            if kind_of[e.etype] != "BEAM":
                raise ValueError(
                    f"三维梁端释放仅适用于 BEAM 单元（BEAM7 暂不支持）；"
                    f"单元 {r.elem} 是 {kind_of[e.etype]}")
            bad_types = [t for t in r.types if t not in VALID_RELEASE_COMPONENTS_3D]
            if bad_types:
                raise ValueError(
                    f"三维梁端释放 {r.elem} 含不支持的分量 "
                    f"{', '.join(map(str, bad_types))}（仅支持 N/VY/VZ/T/MY/MZ）")
            if len(set(r.types)) != len(r.types):
                raise ValueError(f"三维梁端释放 {r.elem} 的释放分量重复")
        # BEAM7 节点按内核 buildDofMap3D 的 need=7 处理；其余节点仍是 6DOF。
        # dof7 只允许出现在真正挂了 BEAM7 的节点上，避免普通 6DOF 梁写出
        # 内核无法装配的第 7 个自由度。
        beam7_nodes = {
            nd for e in self.elements
            if kind_of[e.etype] == "BEAM7" for nd in (e.n1, e.n2)
        }
        for e in self.elements:
            kind = kind_of[e.etype]
            r = real_of[self._etype(e.etype).real]
            if kind in ("BEAM", "BEAM7") and (r.IY <= 0 or r.J <= 0):
                raise ValueError(
                    f"BEAM/BEAM7 单元 {e.id} 的实常数缺少 IY 或 J（竖向弯曲/扭转刚度）")
            if kind == "BEAM7" and r.IW <= 0:
                raise ValueError(f"BEAM7 单元 {e.id} 缺少翘曲常数 IW")
            if kind in ("SPRING", "MASS", "DAMP", "INERTER"):
                if not (0 <= e.edof <= 6):
                    raise ValueError(f"离散单元 {e.id} 的 edof 必须 0~6")
                val = (e.spring_k if kind == "SPRING" else
                       e.point_mass if kind == "MASS" else
                       e.damp_c if kind == "DAMP" else e.inerter_b)
                if not math.isfinite(val) or val <= 0:
                    raise ValueError(f"离散单元 {e.id} 缺少正的有限参数")
                if kind != "MASS" and e.n1 == e.n2:
                    raise ValueError(
                        f"离散单元 {e.id} 两端节点不能相同（接地请连至全约束节点）")

        for b in self.boundaries:
            if b.node not in node_ids:
                raise ValueError(f"约束引用了不存在的节点 {b.node}")
            max_dof = 7 if b.node in beam7_nodes else 6
            if not (1 <= b.dofs[0] <= b.dofs[1] <= max_dof):
                raise ValueError(
                    f"约束自由度区间非法: {b.node} {b.dofs}；"
                    f"仅 BEAM7 节点可用 dof7（本节点上限 {max_dof}）")

        for ld in self.loads:
            if ld.node not in node_ids:
                raise ValueError(f"节点荷载引用了不存在的节点 {ld.node}")
            max_dof = 7 if ld.node in beam7_nodes else 6
            if not (1 <= ld.dof <= max_dof):
                raise ValueError(
                    f"节点荷载自由度非法: 节点 {ld.node} dof{ld.dof}；"
                    f"仅 BEAM7 节点可用 dof7（本节点上限 {max_dof}）")

        # LOSSREF 必须指向真实存在的表：做不到就在这里报错，不让内核用
        # 「找不到编号」的兜底值把有效比悄悄改成 1.0。
        for s in self.stages:
            for ps in s.prestress:
                if ps.loss_ref <= 0:
                    continue
                if ps.loss_ref not in self.prestress_losses:
                    raise ValueError(
                        f"阶段 {s.id} 的预应力束 LOSSREF={ps.loss_ref} "
                        "引用了不存在的 *PRESTRESS_LOSS 表编号")
                if ps.loss != 1.0:
                    raise ValueError(
                        f"阶段 {s.id} 的预应力束同时给了 loss={ps.loss} 与 "
                        f"LOSSREF={ps.loss_ref}；两者只能指定一个")

        # STAGEEVOL=1：3D 阶段束按 TIME 演化 σl6，要求全部阶段龄期有限、
        # >0 且按阶段号不倒退。PrestressLoss3D 自身负责表级开关校验；
        # 这里补跨阶段的龄期契约，默认无 STAGEEVOL 时零改动。
        _stage_evolve_used = False
        for s in self.stages:
            for ps in s.prestress:
                if (ps.loss_ref in self.prestress_losses
                        and self.prestress_losses[ps.loss_ref].stage_evolve):
                    _stage_evolve_used = True
        if _stage_evolve_used:
            _prev_time: float | None = None
            for s in sorted(self.stages, key=lambda x: x.id):
                if not math.isfinite(s.time) or s.time <= 0.0:
                    raise ValueError(
                        f"施工阶段 {s.id} 启用 STAGEEVOL=1 时必须设置 TIME>0")
                if _prev_time is not None and s.time < _prev_time - 1e-12:
                    raise ValueError(
                        f"施工阶段 {s.id} 的 TIME 不能小于前一阶段")
                _prev_time = s.time

        # 钢束几何是辅助层，但编号与阶段序号必须可核对，否则 PSC 辅助表
        # 会把不同束的 Pe 串到同一行。空列表不触发任何检查。
        tendon_ids = [t.id for t in self.tendons]
        if len(set(tendon_ids)) != len(tendon_ids):
            raise ValueError("钢束编号重复")
        tendon_keys = [(t.stage, t.ordinal) for t in self.tendons
                       if t.stage > 0 and t.ordinal > 0]
        if len(set(tendon_keys)) != len(tendon_keys):
            raise ValueError("同一阶段的钢束序号重复，无法对应 stage prestress force")

        stage_ids = [s.id for s in self.stages]
        if len(set(stage_ids)) != len(stage_ids):
            raise ValueError("阶段编号重复")
        if self.stages:
            if sorted(stage_ids) != list(range(1, len(self.stages) + 1)):
                raise ValueError("阶段编号必须为从 1 开始的连续整数")
        base_boundary_dofs = {
            (b.node, d)
            for b in self.boundaries
            for d in range(b.dofs[0], b.dofs[1] + 1)
        }
        active_elems: set[int] = set()
        cur_gravity: tuple[float, float, float] | None = None
        for s in self.stages:
            for eid in s.activate + s.deactivate:
                if eid not in elem_ids:
                    raise ValueError(f"阶段 {s.id} 激活/钝化了不存在的单元 {eid}")
            active_elems.update(s.activate)
            active_elems.difference_update(s.deactivate)
            for el in s.elem_loads:
                for eid in el.elems:
                    if eid not in elem_ids:
                        raise ValueError(
                            f"阶段 {s.id} 的单元分布荷载引用了不存在的单元 {eid}")
                    kind = kind_of[elem_by_id[eid].etype]
                    if kind not in ("BEAM", "TRUSS", "CABLE"):
                        raise ValueError(
                            f"阶段 {s.id} 的单元分布荷载仅支持 BEAM/TRUSS/CABLE；"
                            f"单元 {eid} 是 {kind}")
                    if eid not in active_elems:
                        raise ValueError(
                            f"阶段 {s.id} 的单元分布荷载引用了本阶段未激活的单元 {eid}")
            if s.gravity is not None:
                try:
                    gvals = (float(s.gravity.gx), float(s.gravity.gy), float(s.gravity.gz))
                except (TypeError, ValueError) as exc:
                    raise ValueError(
                        f"阶段 {s.id} 的重力分量必须为有限数") from exc
                if not all(math.isfinite(x) for x in gvals):
                    raise ValueError(f"阶段 {s.id} 的重力分量必须为有限数")
                cur_gravity = gvals
            for sw in s.self_weights:
                try:
                    sw_value = float(sw.value)
                except (TypeError, ValueError) as exc:
                    raise ValueError(
                        f"阶段 {s.id} 的自重 VALUE 必须为有限数") from exc
                if not math.isfinite(sw_value):
                    raise ValueError(f"阶段 {s.id} 的自重 VALUE 必须为有限数")
                if str(sw.rule).upper() not in ("RHO", "MASS"):
                    raise ValueError(f"阶段 {s.id} 的自重 RULE 仅支持 RHO/MASS")
                if sw.elems is not None:
                    if not sw.elems:
                        raise ValueError(f"阶段 {s.id} 的自重 elems 不能为空")
                    for eid in sw.elems:
                        if eid not in elem_ids:
                            raise ValueError(
                                f"阶段 {s.id} 的自重引用了不存在的单元 {eid}")
                        kind = kind_of[elem_by_id[eid].etype]
                        if kind not in ("BEAM", "TRUSS", "CABLE"):
                            raise ValueError(
                                f"阶段 {s.id} 的自重仅支持 BEAM/TRUSS/CABLE；"
                                f"单元 {eid} 是 {kind}")
                        if eid not in active_elems:
                            raise ValueError(
                                f"阶段 {s.id} 的自重引用了本阶段未激活的单元 {eid}")
            if s.self_weights and (
                    cur_gravity is None
                    or sum(x * x for x in cur_gravity) <= 0.0):
                raise ValueError(
                    f"阶段 {s.id} 的自重 *STAGE_SELF_WEIGHT 需要本阶段或更早阶段"
                    "给出非零 *STAGE_GRAVITY")
            if s.uniform_temperature is not None:
                try:
                    temp_val = float(s.uniform_temperature)
                except (TypeError, ValueError) as exc:
                    raise ValueError(
                        f"阶段 {s.id} 的均匀温度 DT 必须为有限数") from exc
                if not math.isfinite(temp_val):
                    raise ValueError(f"阶段 {s.id} 的均匀温度 DT 必须为有限数")
                if temp_val != 0.0:
                    for eid in active_elems:
                        if kind_of[elem_by_id[eid].etype] == "BEAM7":
                            raise ValueError(
                                f"阶段 {s.id} 的均匀温度 *STAGE_TEMPERATURE "
                                f"暂不支持 BEAM7 单元 {eid}")
            for et in s.element_temperatures:
                try:
                    dt_val = float(et.dt)
                except (TypeError, ValueError) as exc:
                    raise ValueError(
                        f"阶段 {s.id} 的单元温度 DT 必须为有限数") from exc
                if not math.isfinite(dt_val):
                    raise ValueError(f"阶段 {s.id} 的单元温度 DT 必须为有限数")
                et_kind = str(et.kind).upper()
                if et_kind not in ("UNIFORM", "GRADIENT"):
                    raise ValueError(
                        f"阶段 {s.id} 的单元温度 KIND 仅支持 UNIFORM/GRADIENT")
                if not et.elems:
                    raise ValueError(f"阶段 {s.id} 的单元温度 elems 不能为空")
                for eid in et.elems:
                    if eid not in elem_ids:
                        raise ValueError(
                            f"阶段 {s.id} 的单元温度引用了不存在的单元 {eid}")
                    e = elem_by_id[eid]
                    e_kind = kind_of[e.etype]
                    if e_kind not in ("BEAM", "TRUSS", "CABLE"):
                        raise ValueError(
                            f"阶段 {s.id} 的单元温度仅支持 BEAM/TRUSS/CABLE；"
                            f"单元 {eid} 是 {e_kind}")
                    if et_kind == "GRADIENT" and e_kind != "BEAM":
                        raise ValueError(
                            f"阶段 {s.id} 的梯度温度只支持 BEAM 单元；"
                            f"单元 {eid} 是 {e_kind}")
                    if eid not in active_elems:
                        raise ValueError(
                            f"阶段 {s.id} 的单元温度引用了本阶段未激活的单元 {eid}")
                    if et_kind == "GRADIENT":
                        r = real_of[self._etype(e.etype).real]
                        h_eff = float(e.h) if float(e.h) > 0 else float(r.H)
                        if h_eff <= 0.0:
                            raise ValueError(
                                f"阶段 {s.id} 的梯度温度需要梁高 H（*R H= 或 *EN H=）；"
                                f"单元 {eid}")
            for ld in s.loads:
                if ld.node not in node_ids:
                    raise ValueError(f"阶段 {s.id} 荷载引用了不存在的节点 {ld.node}")
            removed_pairs: set[tuple[int, int]] = set()
            for b in s.removed_boundaries:
                if b.node not in node_ids:
                    raise ValueError(
                        f"阶段 {s.id} 解除约束引用了不存在的节点 {b.node}")
                max_dof = 7 if b.node in beam7_nodes else 6
                for d in range(b.dofs[0], b.dofs[1] + 1):
                    if d > max_dof:
                        raise ValueError(
                            f"阶段 {s.id} 解除约束自由度超出节点 {b.node} 上限 {max_dof}")
                    pair = (b.node, d)
                    if pair in removed_pairs:
                        raise ValueError(
                            f"阶段 {s.id} 重复解除约束 N{b.node}/DOF{d}")
                    if pair not in base_boundary_dofs:
                        raise ValueError(
                            f"阶段 {s.id} 解除约束 N{b.node}/DOF{d} 不存在于基础 *BOUNDARY；"
                            "阶段新增支座只在本阶段有效，落架请把临时支墩写入基础 boundaries")
                    removed_pairs.add(pair)
            added_pairs: set[tuple[int, int]] = set()
            for b in s.added_boundaries:
                if b.node not in node_ids:
                    raise ValueError(
                        f"阶段 {s.id} 新增约束引用了不存在的节点 {b.node}")
                max_dof = 7 if b.node in beam7_nodes else 6
                for d in range(b.dofs[0], b.dofs[1] + 1):
                    if d > max_dof:
                        raise ValueError(
                            f"阶段 {s.id} 新增约束自由度超出节点 {b.node} 上限 {max_dof}")
                    pair = (b.node, d)
                    if pair in added_pairs:
                        raise ValueError(
                            f"阶段 {s.id} 重复新增约束 N{b.node}/DOF{d}")
                    if pair in base_boundary_dofs and pair not in removed_pairs:
                        raise ValueError(
                            f"阶段 {s.id} 新增约束 N{b.node}/DOF{d} 已存在于基础 *BOUNDARY；"
                            "如需替换请在同一阶段先加入 removed_boundaries")
                    added_pairs.add(pair)
            unload_pairs: set[tuple[int, int]] = set()
            unload_elems_seen: set[int] = set()
            for u in s.unloads:
                if u.elems:
                    for eid in u.elems:
                        if eid not in elem_ids:
                            raise ValueError(
                                f"阶段 {s.id} 卸荷引用了不存在的单元 {eid}")
                        if eid in unload_elems_seen:
                            raise ValueError(
                                f"阶段 {s.id} 重复卸荷单元 {eid}")
                        unload_elems_seen.add(eid)
                    continue
                if u.node is None or u.dofs is None:
                    raise ValueError(f"阶段 {s.id} 卸荷需要 elems 或 node/dofs")
                if u.node not in node_ids:
                    raise ValueError(
                        f"阶段 {s.id} 卸荷引用了不存在的节点 {u.node}")
                max_dof = 7 if u.node in beam7_nodes else 6
                for d in range(u.dofs[0], u.dofs[1] + 1):
                    if d > max_dof:
                        raise ValueError(
                            f"阶段 {s.id} 卸荷自由度超出节点 {u.node} 上限 {max_dof}")
                    pair = (u.node, d)
                    if pair in unload_pairs:
                        raise ValueError(
                            f"阶段 {s.id} 重复卸荷 N{u.node}/DOF{d}")
                    unload_pairs.add(pair)
        # 阶段预应力放张/重新激活：引用必须指向更早阶段束；按阶段顺序模拟
        # 活动状态，拒绝同一阶段冲突、重复放张或未放张就重新激活。
        _lifecycle_errs = _prestress_lifecycle_errors(
            self.stages, lambda st: st.prestress, self.prestress_losses)
        if _lifecycle_errs:
            raise ValueError(_lifecycle_errs[0])
        _profile_errs = _prestress_profile_errors(
            self.stages, self.elements, self.etypes)
        if _profile_errs:
            raise ValueError(_profile_errs[0])
        for inf in self.influences:
            if inf.node not in node_ids:
                raise ValueError(f"影响线引用了不存在的节点 {inf.node}")
        for lane in self.lanes:
            for nd in lane.nodes:
                if nd not in node_ids:
                    raise ValueError(f"车道引用了不存在的节点 {nd}")

        if self.cable_bridge is not None:
            kind_of_et = {t.id: t.kind for t in self.etypes}
            elem_by_id = {e.id: e for e in self.elements}
            cb = self.cable_bridge
            if cb.system:
                # 悬索桥的索力由内核找形推出（荷载 + 矢高定 H），不需要在
                # 模型里预先给目标索力；此时 cables 允许为空，改为校验主缆链
                # 与吊索的引用是否成立。
                if not cb.main_cable:
                    raise ValueError("悬索桥工况未指定主缆单元（main_cable 为空）")
                if not cb.hangers:
                    raise ValueError("悬索桥工况未指定吊索单元（hangers 为空）")
                if cb.sag <= 0:
                    raise ValueError("悬索桥工况必须给定主跨矢高 sag")
                for eid in list(cb.main_cable) + list(cb.hangers):
                    if eid not in elem_by_id:
                        raise ValueError(f"悬索桥工况引用了不存在的单元 {eid}")
                    if kind_of_et[elem_by_id[eid].etype] != "CABLE":
                        raise ValueError(f"悬索桥工况的单元 {eid} 不是 CABLE 类型")
                for nid in (cb.tower1, cb.tower2):
                    if nid not in node_ids:
                        raise ValueError(f"悬索桥工况引用了不存在的塔顶节点 {nid}")
            else:
                if not cb.cables:
                    raise ValueError("成桥态工况未指定任何索（cable_bridge.cables 为空）")
            for c in cb.cables:
                if c.elem not in elem_by_id:
                    raise ValueError(f"成桥态工况引用了不存在的单元 {c.elem}")
                e = elem_by_id[c.elem]
                if kind_of_et[e.etype] != "CABLE":
                    raise ValueError(f"成桥态工况的单元 {c.elem} 不是 CABLE 类型")
                if c.anchor and c.anchor not in (e.n1, e.n2):
                    raise ValueError(
                        f"索 {c.elem} 的锚点 {c.anchor} 不是其端点（{e.n1}/{e.n2}）")
            self._validate_cable_optin(cb, node_ids)
        _perr = _temp_profile_errors_3d(self)
        if _perr:
            raise ValueError("；".join(_perr))
        return self

    def _validate_cable_optin(self, cb: "CableBridge3D",
                              node_ids: set[int]) -> None:
        """opt-in 键的预检：把内核「会抛错」和「会静默降级」两类都提前拦。

        分工原则与 2D 契约一致：**能静默改变结果的必须拦，只是不生效的要告警**。
        内核 `readCfg` 对未知键只 fprintf 警告，对已知键的直接抛错才是最危险的
        ——因为它说明"写进去了但内核不认"，用户看不到任何提示。
        """
        # ---- B-7b 索承全并发活载状态（LIVE_STATE=1）----
        if cb.live_state and not getattr(self, "lanes", None):
            raise ValueError(
                "cable_bridge.live_state=True（LIVE_STATE=1）需要模型至少定义"
                "一条 *LANE_3D 车道；否则内核不会输出 [GIRDER_LIVE_STATE]，"
                "该开关会被静默忽略。")

        # ---- 索长迭代 / 灵敏度 ----
        if cb.max_len_iter < 0:
            raise ValueError("max_len_iter（MAXLENITER）不能为负；0 表示不写")
        # MAXLENITER 只喂 MODE=TENSION 的 iterateCableUnstrainedLengths
        # （co.maxIter = cfg.maxLenIter）；COMPLETION 用的是 MAXITER（cfg.maxIter），
        # STATIC 不做索长迭代。写错模式不会报错，只会"参数像生效了但没生效"。
        if cb.max_len_iter and cb.mode != "TENSION":
            raise ValueError(
                f"max_len_iter（MAXLENITER）只对 MODE=TENSION 生效（内核把它传给"
                f"索长迭代的 maxIter）；当前 mode={cb.mode}，这个键会被忽略。"
                "COMPLETION 请用 max_iter（MAXITER）。")
        if cb.min_tension_abs < 0:
            raise ValueError("min_tension_abs（MINABS）不能为负")
        if cb.min_tension_abs and cb.mode == "STATIC" and not cb.optimize:
            # MINABS 进 minEnergy.minTension（COMPLETION 最小能量）或优化 tMin。
            # STATIC 既不求最小能量也不优化，索力由 *CABLE 的 L0 定。
            raise ValueError(
                "min_tension_abs（MINABS）在 MODE=STATIC 且未开 optimize 时不被"
                "消费：STATIC 的索力由 *CABLE 给的 L0 决定，没有 tMin 约束。")
        #: 内核 readCfg 对 SENSITIVITY 用 upper(val) 后精确匹配三个枚举，
        #: 写别的值会在非线性求解**深处**抛异常，不是解析期能看出来的。
        if cb.sensitivity and cb.sensitivity.upper() not in (
                "LOWRANK", "FULL", "FIXEDPOINT"):
            raise ValueError(
                f"sensitivity 只能是 LOWRANK / FULL / FIXEDPOINT，"
                f"收到「{cb.sensitivity}」；空串表示不写（内核默认 LOWRANK）")
        if cb.sensitivity and cb.mode != "COMPLETION":
            raise ValueError(
                f"sensitivity（SENSITIVITY）只在 MODE=COMPLETION 的 "
                f"CompletionStateOptions3D 上设置；当前 mode={cb.mode}，"
                "该键会被忽略。")

        # ---- 目标索力优化 [OPT] ----
        if cb.opt_objective and cb.opt_objective.upper() not in (
                "MINMAXM", "MINENERGY"):
            raise ValueError(
                f"opt_objective 只能是 MINMAXM / MINENERGY，"
                f"收到「{cb.opt_objective}」")
        if (cb.opt_objective or cb.opt_balance is not None or cb.opt_t_max > 0) \
                and not cb.optimize:
            # 静默失效：OPTIMIZE=0 时内核根本不进优化分支，这些键写了也白写。
            raise ValueError(
                "给了 opt_objective / opt_balance / opt_t_max 却没开 optimize"
                "（OPTIMIZE=1）——内核只在 OPTIMIZE=1 时进 [OPT] 分支，"
                "这些键会被静默忽略。请显式 optimize=True，或去掉这些键。")
        if cb.optimize and cb.system:
            # 内核 1547 行：optRequested = optimize && !susp；1551 行对悬索桥
            # 只告警「悬索桥不做目标索力优化，已忽略 OPTIMIZE=1」。是静默降级。
            raise ValueError(
                "悬索桥（system 非空）不支持 OPTIMIZE=1：索力由找形确定，"
                "内核会告警后忽略。请去掉 optimize，或改用斜拉桥工况。")
        if cb.optimize and not cb.cables:
            raise ValueError(
                "optimize=True 需要给出索列表（cables），否则优化变量为空；"
                "内核会拿到零维问题。")
        if cb.optimize and cb.mode == "STATIC":
            # 优化的产物是"目标索力 T*"：写回 cfg.cables 后由 TENSION /
            # COMPLETION 的索长/几何闭合消费。STATIC 直接按 *CABLE 的 L0 求
            # 非线性静力，根本不读目标索力 —— [OPT] 会写、结果不受影响。
            raise ValueError(
                "MODE=STATIC 下 OPTIMIZE=1 无效：优化产出目标索力 T*，"
                "STATIC 按 *CABLE 的 L0 直接算、不消费 T*（[OPT] 段照写，"
                "结果不变）。请改用 COMPLETION / TENSION。")
        if cb.optimize and cb.opt_t_max > 0 and cb.min_tension_abs > cb.opt_t_max:
            raise ValueError(
                f"MINABS={cb.min_tension_abs:.6g} > TMAX={cb.opt_t_max:.6g}，"
                "索力箱约束不可行；内核优化会无解。")

        # ---- 体系守卫三条：单给一条没有意义（缺的用内核默认）----
        _sys = [("sys_deck_min", cb.sys_deck_min), ("sys_deck_max", cb.sys_deck_max),
                ("sys_adj_max", cb.sys_adj_max)]
        given = [n for n, v in _sys if v is not None]
        if given and len(given) < 3:
            raise ValueError(
                "体系守卫三条判据（sys_deck_min / sys_deck_max / sys_adj_max）"
                f"必须同时给或全不给，当前只给了 {given}；"
                "只给一两条时另外两条走内核默认，报告里的判定口径会说不清。")
        if cb.sys_deck_min is not None and cb.sys_deck_max is not None \
                and cb.sys_deck_min > cb.sys_deck_max:
            raise ValueError(
                f"sys_deck_min={cb.sys_deck_min:.6g} > sys_deck_max="
                f"{cb.sys_deck_max:.6g}，区间为空，体系判据必然全部 REJECT。")

        # ---- 协作找形 ----
        if cb.coop_find and not cb.cooperative:
            raise ValueError(
                "coop_find=True 只在协作体系（cooperative=True，"
                "*CABLE_BRIDGE SYSTEM=COOP）下生效；否则内核不进写回迭代。")
        if cb.coop_find_max < 0:
            raise ValueError("coop_find_max 不能为负；0 表示不写（内核默认 16）")

        # ---- 极值点稳定路径 ----
        if not cb.stability:
            _stray = [n for n, v in (
                ("stab_basis", cb.stab_basis), ("path_method", cb.path_method),
                ("ctrl_node", cb.ctrl_node), ("ctrl_dof", cb.ctrl_dof),
                ("ctrl_target", cb.ctrl_target), ("ds0", cb.ds0),
                ("ds_min", cb.ds_min), ("ds_max", cb.ds_max),
                ("stab_psi", cb.stab_psi), ("max_path_step", cb.max_path_step),
                ("stab_iter", cb.stab_iter), ("stab_tol", cb.stab_tol),
                ("stab_stage_id", cb.stab_stage_id), ("stab_loads", cb.stab_loads),
            ) if v not in (None, "", 0, [], -1)]
            if _stray:
                raise ValueError(
                    f"给了稳定路径参数 {_stray} 却没开 stability"
                    "（STABILITY=1）——内核整段不执行，这些键会被静默忽略。")
            return

        # 以下 stability=True
        basis = (cb.stab_basis or "REFERENCE").upper()
        if basis not in ("REFERENCE", "COMPLETION", "STAGE"):
            raise ValueError(
                f"stab_basis 只能是 REFERENCE / COMPLETION / STAGE，"
                f"收到「{cb.stab_basis}」；空串 = 不写（内核默认 REFERENCE）")
        if cb.path_method and cb.path_method.upper() != "SPHERE":
            # 内核目前只实现球面弧长法；写别的值不代表"有另一种算法可用"。
            raise ValueError(
                f"path_method 目前只支持 SPHERE，收到「{cb.path_method}」；"
                "内核 runStabilityMode 没有第二种路径跟踪实现。")
        # 控制点是硬要求：ctrlNode=0 时内核写 ERROR=invalid_control_dof，
        # 文件照样生成、λ 列全空——属于"看着有产物、其实没算"。
        if cb.ctrl_node <= 0:
            raise ValueError(
                "stability=True 必须指定 ctrl_node（控制点）：内核 ctrlNode=0 会"
                "写 ERROR=invalid_control_dof，结果文件里 λ 全空。")
        if cb.ctrl_node not in node_ids:
            raise ValueError(f"稳定路径控制点 ctrl_node={cb.ctrl_node} 不存在")
        if cb.ctrl_dof and not (1 <= cb.ctrl_dof <= 6):
            raise ValueError(f"ctrl_dof 必须在 1~6，收到 {cb.ctrl_dof}")
        # 弧长三件套的单调性：内核自己会 clamp，但 clamp 之后用户看到的
        # 是"参数被悄悄改过"的结果，必须在这里说清楚。
        _ds = [(n, v) for n, v in (("ds0", cb.ds0), ("ds_min", cb.ds_min),
                                   ("ds_max", cb.ds_max)) if v > 0]
        if len(_ds) == 3:
            if not (cb.ds_min < cb.ds0 < cb.ds_max):
                raise ValueError(
                    f"弧长参数必须 ds_min < ds0 < ds_max，收到 "
                    f"({cb.ds_min:.3g}, {cb.ds0:.3g}, {cb.ds_max:.3g})")
        elif _ds and len(_ds) < 3:
            # 只给部分时其余走内核默认（ds0=0.02、DSMIN=1e-7、DSMAX=0.2），
            # 组合起来可能不单调，例如只给 DSMIN=0.5 > 默认 ds0=0.02。
            _eff = {"ds0": 0.02, "ds_min": 1e-7, "ds_max": 0.2}
            for _n, _v in _ds:
                _eff[_n] = _v
            if not (_eff["ds_min"] < _eff["ds0"] < _eff["ds_max"]):
                raise ValueError(
                    "弧长参数与内核默认值组合后不单调：有效值 "
                    f"ds_min={_eff['ds_min']:.3g}、ds0={_eff['ds0']:.3g}、"
                    f"ds_max={_eff['ds_max']:.3g}（未给的项取内核默认 "
                    "ds0=0.02 / DSMIN=1e-7 / DSMAX=0.2）")
        if cb.stab_psi < 0:
            raise ValueError("stab_psi（PSI）不能为负")
        if cb.stab_tol < 0:
            raise ValueError("stab_tol（STABTOL）不能为负")
        if cb.strain not in (-1, 0, 1):
            raise ValueError(
                f"strain 只能是 -1（不写，内核默认 0=工程应变）/ 0 / 1（对数应变），"
                f"收到 {cb.strain}")
        # STAGE 基底：必须真给阶段号，且该阶段存在。
        # 内核 stageId<=0 写 ERROR=stage_id_missing，**不会**退化成成桥态；
        # 但用户拿到一张全空的表比报错更难查，所以前处理先拦。
        if basis == "STAGE":
            if cb.stab_stage_id <= 0:
                raise ValueError(
                    "stab_basis=STAGE 时必须给 stab_stage_id（取第几个施工阶段）；"
                    "内核会写 ERROR=stage_id_missing 且不做任何计算。")
            if not self.stages:
                raise ValueError(
                    "stab_basis=STAGE 但模型没有任何施工阶段（stages 为空）")
            if cb.stab_stage_id > len(self.stages):
                raise ValueError(
                    f"stab_stage_id={cb.stab_stage_id} 超出阶段数 "
                    f"{len(self.stages)}")
        else:
            if cb.stab_stage_id:
                raise ValueError(
                    f"stab_stage_id={cb.stab_stage_id} 只在 stab_basis=STAGE 时"
                    "生效；当前基底是 "
                    f"{basis}，该键会被内核忽略。")
        # 参考荷载的消费面（内核 cable_solver.cpp 实测，三种基底各不相同）：
        #   REFERENCE  → runStabilityMode 调 solveArcLengthPath3D(m, opt)，
        #                参考荷载 = **顶层 *CLOAD（model.loads）**；
        #                `*STABILITY_LOAD` 在这条路径上**根本没被读**。
        #   COMPLETION → formatCompletionStabilitySection 读 sc.incLoads
        #   STAGE      → runStageStabilityMode 读 sc.incLoads
        # 两种读法都会在缺荷载时写 ERROR（zero_reference_load /
        # zero_incremental_load）并给一张 λ 全空的表 —— 都属于"有产物、没结果"。
        if basis == "REFERENCE":
            if cb.stab_loads:
                raise ValueError(
                    "stab_basis=REFERENCE 下 stab_loads（*STABILITY_LOAD）不被"
                    "消费：该路径的参考荷载取自顶层 *CLOAD（model.loads），"
                    "写了静默无效。请改用 loads，或换 COMPLETION/STAGE 基底。")
            if not any(nl.value != 0.0 for nl in self.loads):
                raise ValueError(
                    "stab_basis=REFERENCE 需要顶层荷载（model.loads）作参考荷载："
                    "内核 solveArcLengthPath3D 由 *CLOAD 构造 F_ref，全零时写 "
                    "ERROR=zero_reference_load 且 λ 列全空。")
        else:
            if not cb.stab_loads:
                raise ValueError(
                    f"stab_basis={basis} 必须给 stab_loads（*STABILITY_LOAD 增量"
                    "参考荷载）：该路径靠它构造 F_inc，缺了内核写 "
                    "ERROR=zero_incremental_load 且 λ 列全空。")
        for _nl in cb.stab_loads:
            if _nl.node not in node_ids:
                raise ValueError(
                    f"*STABILITY_LOAD 引用了不存在的节点 {_nl.node}")
            if not (1 <= _nl.dof <= 6):
                raise ValueError(
                    f"*STABILITY_LOAD 节点 {_nl.node} 的 dof={_nl.dof} 越界（1~6）")

    def check_optins(self) -> None:
        """构建后改 opt-in 字段时的**重新预检**（前处理层专用）。

        `_check_refs` 是 pydantic 的构建期校验，只在 `ModelSpec3D(...)` 时跑一次。
        `optin_spec.apply_all()` 走的是"先 build、再在已建模型上设字段"的时序
        （与 `workbench_config.apply_config` 相同），改完必须再走一遍同一套规则
        ——否则会出现"界面放过了、内核报错"的两套判据，或者更糟：界面放过、
        内核静默降级（`OPTIMIZE=1` 写进悬索桥、`MAXLENITER` 写进 COMPLETION）。

        这里只跑 opt-in 相关子集，不重跑引用完整性（引用是 build 的产物，
        `apply_all` 不改拓扑）。
        """
        node_ids = {n.id for n in self.nodes}
        if self.cable_bridge is not None:
            self._validate_cable_optin(self.cable_bridge, node_ids)
        for ce in self.ces:
            if len(ce.terms) < 2:
                raise ValueError(f"约束方程 {ce.id} 少于两项（罚函数约束至少两项）")
            for t in ce.terms:
                if t.node not in node_ids:
                    raise ValueError(f"约束方程 {ce.id} 引用了不存在的节点 {t.node}")
                if not 1 <= t.dof <= 6:
                    raise ValueError(f"约束方程 {ce.id} 的自由度 {t.dof} 越界（1~6）")
        if self.k0_creep_couple and not any(
                e.k0y != 0.0 or e.k0z != 0.0 for e in self.elements):
            raise ValueError("k0_creep_couple=True 至少需要一条单元给出 k0y/k0z")
        for t in self.element_temperatures:
            if str(t.elements).strip().upper() == "ALL":
                raise ValueError("3D 单元温度不支持 ALL，请给出单元号/区间/逗号列表")
        _perr = _temp_profile_errors_3d(self)
        if _perr:
            raise ValueError(_perr[0])
        if self.shear3d and not any(
                r.ASY or r.ASZ or r.KY or r.KZ for r in self.reals):
            raise ValueError(
                "shear3d=True 但所有实常数的 ASY/ASZ/KY/KZ 全为 0：内核会按零"
                "剪切刚度装配，位移会明显偏大。至少给一个有效剪切面积或修正系数")
        if self.lane_surface is not None:
            _ls_err, _ls_warn = self._lane_surface_check()
            if _ls_err:
                raise ValueError(_ls_err[0])
            # 「有车行道面、没有目标」在建模校验里只是 warning（模型能算，
            # 只是不出影响面）；但这里是**用户刚勾了这一项**的时刻，一声不响
            # 地算完却没有影响面，等价于骗人。
            if not self.influences:
                raise ValueError(
                    "车行道面已定义但没有 *INFLUENCE_3D 响应目标：内核不会产出"
                    "任何影响面结果。请在「响应目标」里给 node:dof（dof 3=竖向）")

    def _lane_surface_check(self) -> tuple[list[str], list[str]]:
        """车行道面 `*LANE_SURFACE_3D` 预检 —— **判据只有这一份**。

        `validate_model_3d()`（建模校验，errors+warnings）与 `check_optins()`
        （"先 build 再改字段"的界面时序，只用 errors 阻断）都调它，不各自
        抄一遍。内核 `surfaceGridNode` 用「交点坐标」找节点，找不到就报
        「需要规则的节点网格」；这里用**同一容差**（1e-6·max(1,坐标跨度)）
        逐交点预检，免得用户面对一个指不清哪个交点的内核错误。
        """
        errors: list[str] = []
        warnings: list[str] = []
        surf = self.lane_surface
        if surf is None:
            return errors, warnings
        node_ids = {n.id for n in self.nodes}
        node_xyz = {n.id: n for n in self.nodes}
        _miss = [n for n in list(surf.x_nodes) + list(surf.y_nodes)
                 if n not in node_ids]
        if _miss:
            errors.append(f"车行道面 *LANE_SURFACE_3D 引用了不存在的节点 {_miss}")
        if not (1 <= surf.dof <= 6):
            errors.append(f"车行道面 DOF={surf.dof} 越界（1~6）")
        if surf.reduction <= 0.0:
            errors.append(
                f"车行道面 REDUCTION={surf.reduction:g} 必须大于 0"
                "（为 0 会把整条车道荷载静默清零）")
        if surf.lane_count < 1:
            errors.append(f"车行道面 LANE_COUNT={surf.lane_count} 必须 ≥1")
        if surf.impact <= 0.0:
            errors.append(f"车行道面 IMPACT={surf.impact:g} 必须大于 0")
        if not surf.code and not surf.q and not surf.p:
            warnings.append(
                "车行道面既没有 CODE 也没有 Q/P：荷载恒为 0，影响面全为零")

        if not _miss:
            span = 1.0
            for n in self.nodes:
                span = max(span, abs(n.x), abs(n.y))
            tol = 1e-6 * max(1.0, span)
            bad: list[tuple[int, int, float]] = []
            for xn in surf.x_nodes:
                for yn in surf.y_nodes:
                    tx, ty = node_xyz[xn].x, node_xyz[yn].y
                    d2 = min((n.x - tx) ** 2 + (n.y - ty) ** 2
                             for n in self.nodes)
                    if math.sqrt(d2) > tol:
                        bad.append((xn, yn, math.sqrt(d2)))
            if bad:
                errors.append(
                    "车行道面需要规则节点网格："
                    f"{len(bad)} 个交点处没有节点（纵向 {surf.x_nodes} × 横向 "
                    f"{surf.y_nodes}），首个缺口 x_node={bad[0][0]} "
                    f"y_node={bad[0][1]} 处最近节点相距 {bad[0][2]:.4g} m")

        # 内核 `example_3d_influence_surface` 对每个 *INFLUENCE_3D 都写同一个
        # `<stem>_surface.csv`（多个目标互相覆盖）。求解侧会**逐个目标各跑
        # 一次**（solver_3d.solve_influence_surfaces_3d），这里只提示代价：
        # 目标数线性增加进程数，不隐藏、也不默默只留一个。
        if len(self.influences) > 1:
            warnings.append(
                f"车行道面配了 {len(self.influences)} 个 *INFLUENCE_3D："
                "内核每个目标写同一个 _surface.csv，程序会逐个目标各跑一次"
                f"（共 {len(self.influences)} 次影响面求解），结果各自成表")
        elif not self.influences:
            warnings.append(
                "定义了车行道面但没有 *INFLUENCE_3D：影响面没有响应目标，"
                "内核不会产出任何影响面结果")
        return errors, warnings

    def _etype(self, etype_id: int) -> ElemTypeDef3D:
        for t in self.etypes:
            if t.id == etype_id:
                return t
        raise KeyError(etype_id)

    # -------------------------------------------------- 荷载口径适配
    #
    # FEM-Eigen 3D 有两个独立入口，读的荷载段不同：
    #   * solveModel3D（example_3d_report.exe 等线性报告器）只读顶层 *CLOAD；
    #   * solveModel3DStages（example_3d_grillage / cable_solver）只读 *STAGE_LOAD。
    # 二者互不重叠（assembleModel3D 不读 st.loads；阶段求解 mc.loads=st.loads
    # 不读 m.loads；finalStageBucklingModel3D 有 stages 时也只读 st.loads）。
    # 因此对"单阶段一次成桥"模型，把同一组荷载同时写进两段，两个入口都能
    # 得到正确结果，且不会重复计入——这是消除"线性报告器读不到 stage 荷载"
    # 的正解，无需改内核、也无需在下游手工搬运荷载。
    def stage_load_totals(self) -> dict[tuple[int, int], float]:
        """按 (node, dof) 聚合所有阶段的节点荷载增量。

        多阶段时这是**各阶段增量的累加**（成桥态总荷载），与内核
        ``finalStageBucklingModel3D`` 的口径一致。
        """
        acc: dict[tuple[int, int], float] = {}
        for st in self.stages:
            for ld in st.loads:
                acc[(ld.node, ld.dof)] = acc.get((ld.node, ld.dof), 0.0) + ld.value
        return acc

    def with_top_loads_from_stages(self) -> "ModelSpec3D":
        """返回双写副本：顶层 ``loads`` 补上阶段荷载聚合，``stages`` 原样保留。

        适用条件（不满足直接 ValueError，避免静默写错）：
        - 模型恰好 1 个阶段、无 activate/deactivate/prestress/CE/徐变/收缩等
          阶段专属语义——即"一次成桥"的纯静力模型。多阶段的顶层总荷载虽可
          累加，但阶段的激活/钝化、索张拉等会改变构型，顶层线性解不再等价，
          故显式拒绝。
        - 顶层 ``loads`` 为空（已有的顶层荷载不与阶段荷载混用，避免歧义）。

        返回的副本里 ``*CLOAD``（顶层）与 ``*STAGE_LOAD``（阶段）数值一致：
        线性报告器与阶段求解器各读各的段，互不干扰。
        """
        if len(self.stages) != 1:
            raise ValueError(
                "with_top_loads_from_stages 仅适用于单阶段一次成桥模型，"
                "当前阶段数={}".format(len(self.stages)))
        st = self.stages[0]
        # activate 覆盖全部单元 = 一次成桥（与隐式全激活等价）；部分激活则非等价。
        all_eids = {e.id for e in self.elements}
        if st.deactivate or (st.activate and set(st.activate) != all_eids):
            raise ValueError("阶段 activate 未覆盖全部单元或含 deactivate，"
                             "不是一次成桥，拒绝双写")
        if st.prestress or st.ce_constants or st.tensions or st.unstrained \
                or st.creep_dphi != 0.0 or st.time != 0.0:
            raise ValueError("阶段含预应力/CE/索张拉/徐变/龄期等专属语义，拒绝双写")
        if self.loads:
            raise ValueError("顶层 loads 非空，拒绝与阶段荷载双写（口径歧义）")
        if self.creep_phi != 0.0 or self.creep_phi0 != 0.0 or self.shrinkage_ecs != 0.0:
            raise ValueError("模型含徐变/收缩，顶层线性解与成桥态不等价，拒绝双写")

        prepared = self.model_copy(deep=True)
        prepared.loads = [
            NodalLoad3D(node=node, dof=dof, value=val)
            for (node, dof), val in sorted(self.stage_load_totals().items())
            if val != 0.0
        ]
        return prepared

    # -------------------------------------------------- 统计
    @property
    def n_nodes(self) -> int:
        return len(self.nodes)

    @property
    def n_elements(self) -> int:
        return len(self.elements)

    def stats(self) -> dict:
        kind_count: dict[str, int] = {}
        for e in self.elements:
            k = self._etype(e.etype).kind
            kind_count[k] = kind_count.get(k, 0) + 1
        return {
            "nodes": self.n_nodes,
            "elements": self.n_elements,
            "kinds": kind_count,
            "stages": len(self.stages),
            "materials": len(self.materials),
            "reals": len(self.reals),
        }

    # -------------------------------------------------- 导出
    def to_dat(self, compact: bool = True) -> str:
        """导出 FEM-Eigen 3D new-format .dat（fem_3d.hpp readModel3D）。

        CABLE 的类型导出（重要）：
        - 有 cable_bridge（走 **非线性** cable_solver）：CABLE 原样导出，
          并附带 *CABLE_BRIDGE / *CABLE 工况段：内核按只受拉 + 垂度处理。
        - 无 cable_bridge（走 3D **线性** 内核 example_3d_grillage）：**仍导出
          CABLE**。早期这里映射成 TRUSS，理由是"线性内核不区分二者"——但施工
          阶段调索（*STAGE 的 TENSION=）要求内核认得这根是索，映射成 TRUSS
          会让调索直接报错。线性装配只按 BEAM/non-BEAM 分支，两种写法的刚度
          完全相同，所以改成原样导出不影响任何一个既有算例的数值。

        compact（默认 True）：节点走 *FILL、单元走 *DO 循环，见模块顶部
        "紧凑输出"一节。`compact=False` 逐行输出，用于排查——两种写法必须
        解析出同一个模型，这是 test_3d [18] 的对拍内容。
        """
        if self.mct_tenscomp_links:
            raise ValueError(
                "模型含 Midas *ELASTICLINK TENS/COMP 单向连接，不能直接导出"
                "线性 .dat；请通过 solver_3d.solve() 活动集求解，或回写 MCT。")
        if self.stages and (self.elem_loads or self.self_weights or any(self.gravity)):
            raise ValueError(LOAD3D_STAGE_REJECT)
        L: list[str] = []
        nonlinear = self.cable_bridge is not None
        L.append(f"# {self.title}")
        L.append("# 由 BridgeStudio 导出（FEM-Eigen 3D new format，单位 m/N/Pa）")
        has_member_h = any(r.HTH > 0.0 for r in self.reals)
        code_creep = (self.creep_rh > 0.0 and self.creep_fcm > 0.0
                      and (self.creep_h > 0.0 or has_member_h))
        if self.creep_phi or self.creep_phi0 or code_creep or self.k0_creep_couple:
            bits = ["*CREEP"]
            if self.creep_phi:
                bits.append(f"PHI={fmt(self.creep_phi)}")
            if code_creep:
                bits.append(f"RH={fmt(self.creep_rh)}")
                if self.creep_h > 0.0:
                    bits.append(f"H={fmt(self.creep_h)}")
                bits.append(f"FCM={fmt(self.creep_fcm)}")
                bits.append(f"T0={fmt(self.creep_t0)}")
                if self.shrinkage_ts > 0.0:
                    bits.append(f"TS={fmt(self.shrinkage_ts)}")
            elif self.creep_phi0:
                bits.append(f"PHI0={fmt(self.creep_phi0)}")
                bits.append(f"T0={fmt(self.creep_t0)}")
                bits.append(f"BETAH={fmt(self.creep_beta_h)}")
                bits.append(f"POWER={fmt(self.creep_power)}")
            bits.append(f"CHI={fmt(self.creep_chi)}")
            if self.k0_creep_couple:
                bits.append("K0COUPLE=1")
                if self.k0_creep_t > 0.0:
                    bits.append(f"K0T={fmt(self.k0_creep_t)}")
            L.append(" ".join(bits))
        if self.shrinkage_ecs:
            L.append(f"*SHRINKAGE ECS={fmt(self.shrinkage_ecs)}")
        if compact:
            L.append("# 紧凑写法：*FILL 补等间距节点、*DO 展开规则单元（内核可读回）")

        L.append("*NODE")
        if compact:
            L.extend(_compress_node_lines(self.nodes))
        else:
            for n in sorted(self.nodes, key=lambda n: n.id):
                L.append(f"{n.id} {fmt(n.x)} {fmt(n.y)} {fmt(n.z)}")

        L.append("*ET")
        for t in sorted(self.etypes, key=lambda t: t.id):
            L.append(f"{t.id} {t.kind}")
        if any(t.kind == "CABLE" for t in self.etypes):
            L.append("# 注：线性内核里 CABLE 的刚度按轴向杆装配（不作只受拉判断），"
                     "垂度与只受拉须走非线性 cable_solver")

        L.append("*MP")
        for m in sorted(self.materials, key=lambda m: m.id):
            parts = [f"{m.id}", f"E={fmt(m.E)}"]
            if m.dens:
                parts.append(f"DENS={fmt(m.dens)}")
            L.append(" ".join(parts))

        L.append("*R")
        for r in sorted(self.reals, key=lambda r: r.id):
            kv = [f"{r.id}", f"A={fmt(r.A)}"]
            for key in ("IY", "IZ", "J", "G", "WT", "WB", "WY", "WTORS",
                        "IW", "ADDMASS", "ISTRN", "W", "L0", "HTH",
                        "ASY", "ASZ", "KY", "KZ", "K", "ALPHA", "H"):
                v = getattr(r, key)
                if v:
                    kv.append(f"{key}={fmt(v)}")
            # 材料非线性（opt-in）：字符串键不能进上面那个数值循环。
            if r.MATKIND:
                kv.append(f"MATKIND={r.MATKIND}")
            for key in ("MATFY", "MATFT", "MATNFY", "MATNFZ"):
                v = getattr(r, key)
                if v:
                    kv.append(f"{key}={fmt(v)}")
            L.append(" ".join(kv))

        # 温度梯度截面宽度剖面（opt-in）：只在确有 *TEMP_PROFILE 时写出。
        has_tp = bool(self.temp_profiles) or any(s.temp_profiles for s in self.stages)
        if has_tp:
            rows_tp: list[str] = []
            for r in sorted(self.reals, key=lambda r: r.id):
                for pt in r.temp_section:
                    rows_tp.append(f"{r.id} {pt.z:.8g} {pt.width:.8g}")
            if rows_tp:
                L.append("# 温度梯度截面宽度剖面（z 自顶向下 m / width m）")
                L.append("*TEMP_SECTION")
                L.extend(rows_tp)

        # B3 opt-in：默认 False 时这一段完全不写，既有 .dat 逐位不变。
        if self.shear3d:
            L.append("*SHEAR3D")
            L.append("ENABLE=1")

        # 单元：按 (type, mat, real) 分组，每组只激活一次三元组。
        # 用分组而不是"状态机逐行切换"，是因为交错编号（如梁段 1001 与索
        # 9001 交替）会让状态机反复重写 *TYPE/*MAT/*REAL，既啰嗦又打断
        # 后面 *DO 的连续性——连续性是压缩的唯一前提。
        groups: dict[tuple[int, int, int], list[tuple[int, int, int, str]]] = {}
        for e in sorted(self.elements, key=lambda e: e.id):
            t = self._etype(e.etype)
            key = (t.id, t.mat, t.real)
            # 无应力曲率 opt-in：作为 *EN 行附加项 K0Y=/K0Z= 写出。
            # 默认 0 时 extra 为空串，既有 .dat 逐位不变。
            extra = ""
            if e.k0y != 0.0:
                extra += f" K0Y={e.k0y:.12g}"
            if e.k0z != 0.0:
                extra += f" K0Z={e.k0z:.12g}"
            if e.k0_age != 0.0:
                extra += f" K0T={e.k0_age:.12g}"
            # 3D 温度 opt-in：单元级覆盖 *R 的 ALPHA/H（默认 0 不写，逐位不变）。
            if e.alpha != 0.0:
                extra += f" ALPHA={e.alpha:.12g}"
            if e.h != 0.0:
                extra += f" H={e.h:.12g}"
            # S1/S2 离散单元：用 SK/SM/SC/BI/SD，避免与 B3 剪切修正 K= 冲突。
            if t.kind == "SPRING":
                extra += f" SK={e.spring_k:.12g}"
            elif t.kind == "MASS":
                extra += f" SM={e.point_mass:.12g}"
            elif t.kind == "DAMP":
                extra += f" SC={e.damp_c:.12g}"
            elif t.kind == "INERTER":
                extra += f" BI={e.inerter_b:.12g}"
            if t.kind in ("SPRING", "MASS", "DAMP", "INERTER") and e.edof:
                extra += f" SD={e.edof}"
            groups.setdefault(key, []).append((e.id, e.n1, e.n2, extra))

        for (tid, mat, real), items in groups.items():
            L.append(f"*TYPE,{tid}")
            L.append(f"*MAT,{mat}")
            L.append(f"*REAL,{real}")
            if compact:
                L.extend(_compress_element_lines(items))
            else:
                for eid, n1, n2, extra in items:
                    L.append(f"*EN,{eid},{n1},{n2}" + (f" {extra}" if extra else ""))

        if self.boundaries:
            L.append("*BOUNDARY")
            for b in self.boundaries:
                a, c = b.dofs
                ds = f"{a}-{c}" if a != c else f"{a}"
                parts = [f"{b.node}", ds]
                if b.value or b.k:
                    parts.append(fmt(b.value))
                if b.k:
                    parts.append(f"K={fmt(b.k)}")
                L.append(" ".join(parts))

        if self.releases:
            L.append("*RELEASE")
            for r in self.releases:
                L.append(
                    f"{int(r.elem)} {r.end_code} " + " ".join(r.types))

        if self.loads:
            L.append("*CLOAD")
            for ld in self.loads:
                L.append(f"{ld.node} {ld.dof} {fmt(ld.value)}")

        # 真实分布荷载与重力（3D 线性内核）。空列表/零向量时完全不输出，
        # 保证既有 .dat 逐字节不变。
        if self.elem_loads:
            L.append("*ELEMENT_LOAD")
            for el in self.elem_loads:
                hi = el.e_to if el.e_to is not None else el.e_from
                rng = str(el.e_from) if hi == el.e_from else f"{el.e_from}-{hi}"
                L.append(f"{rng} {el.dir} {fmt(el.q1)} {fmt(el.q2)}")
        if self.self_weights:
            L.append("*SELF_WEIGHT")
            for sw in self.self_weights:
                L.append(f"{sw.who} {sw.rule} {fmt(sw.value)}")
        if any(self.gravity):
            L.append("*GRAVITY")
            L.append(" ".join(fmt(v) for v in self.gravity))

        # 分项损失表写在 *STAGE 之前（内核读完整份文件后才解析 LOSSREF，
        # 写在后面也能引用）；空表时这一段完全不出现。
        if self.prestress_losses:
            L.append("*PRESTRESS_LOSS")
            for tid in sorted(self.prestress_losses):
                L.append(self.prestress_losses[tid].to_dat(tid))

        for s in self.stages:
            L.append("*STAGE")
            parts = [f"{s.id}"]
            if s.activate:
                parts.append("ACTIVE=" + ",".join(str(i) for i in s.activate))
            if s.deactivate:
                parts.append("DEACTIVE=" + ",".join(str(i) for i in s.deactivate))
            if s.creep_dphi:
                parts.append(f"DPHI={fmt(s.creep_dphi)}")
            if s.time:
                parts.append(f"TIME={fmt(s.time)}")
            if s.secondary:
                parts.append("SECONDARY=1")
            if s.couple:
                parts.append("COUPLE=1")
            if s.bond:
                parts.append("BOND=1")
                parts.append(f"BONDL={fmt(s.bond_l)}")
                parts.append(f"BONDS0={fmt(s.bond_s0)}")
                parts.append(f"BONDSU={fmt(s.bond_su)}")
                if s.crack_hist:
                    parts.append("CRACKHIST=1")
            # 分级顶推 CE 覆盖：按 CE 编号排序输出，与 TENSION=/L0= 同理保证
            # 同一模型两次导出文本逐位一致（.dat 对拍的前提）。
            if s.ce_constants:
                parts.append("CE=" + ",".join(
                    f"{k}:{fmt(s.ce_constants[k])}" for k in sorted(s.ce_constants)))
            # 张拉规格按单元号排序输出：dict 的插入顺序取决于调用方怎么建的，
            # 同一份模型两次导出得到不同文本会让 .dat 对拍失去意义。
            if s.tensions:
                parts.append("TENSION=" + ",".join(
                    f"{k}:{fmt(s.tensions[k])}" for k in sorted(s.tensions)))
            if s.unstrained:
                parts.append("L0=" + ",".join(
                    f"{k}:{fmt(s.unstrained[k])}" for k in sorted(s.unstrained)))
            if s.prestress_release:
                parts.append("PRESTRESS_OFF=" + ",".join(
                    f"{int(a)}:{int(b)}" for a, b in sorted(s.prestress_release)))
            if s.prestress_reactivate:
                parts.append("PRESTRESS_ON=" + ",".join(
                    f"{int(a)}:{int(b)}" for a, b in sorted(s.prestress_reactivate)))
            for ps in s.prestress:
                if ps.Ap > 0.0 and ps.Ep > 0.0:
                    # 组合截面协同刚度：AP=/EP= 仅关键字模式支持；
                    # 强制走关键字模式，保持既有默认 .dat 逐位不变。
                    if ps.profile:
                        elems_txt = ",".join(str(int(v)) for v in ps.elems)
                        body = (elems_txt + f":P={fmt(ps.P)}:PROFILE="
                                + ",".join(fmt(v) for v in ps.profile))
                    else:
                        elems_txt = _int_list_ranges(sorted(ps.elems))
                        body = (elems_txt + f":P={fmt(ps.P)}:E={fmt(ps.e)}"
                                + (f":S={fmt(ps.s)}" if ps.s != 0.0 else ""))
                    if ps.loss_ref > 0:
                        body += f":LOSSREF={ps.loss_ref}"
                    elif ps.loss != 1.0:
                        body += f":LOSS={fmt(ps.loss)}"
                    body += f":AP={fmt(ps.Ap)}:EP={fmt(ps.Ep)}"
                    if ps.ey_profile:
                        body += ":EYPROFILE=" + ",".join(
                            fmt(v) for v in ps.ey_profile)
                    elif ps.ey != 0.0:
                        body += f":EY={fmt(ps.ey)}"
                    parts.append("PRESTRESS=" + body)
                    continue
                if ps.profile:
                    # PROFILE 逐节点对应，必须保持 elems 的链顺序（不能排序/压缩
                    # 成范围而改变方向）；默认无 profile 时仍走原压缩与位置模式。
                    elems_txt = ",".join(str(int(v)) for v in ps.elems)
                    body = (elems_txt + f":P={fmt(ps.P)}:PROFILE="
                            + ",".join(fmt(v) for v in ps.profile))
                    if ps.loss_ref > 0:
                        body += f":LOSSREF={ps.loss_ref}"
                    elif ps.loss != 1.0:
                        body += f":LOSS={fmt(ps.loss)}"
                else:
                    elems = _int_list_ranges(sorted(ps.elems))
                    if ps.loss_ref > 0:
                        # LOSSREF 只在关键字模式可用；省略 S= 即直线筋（内核默认 0）。
                        # 这里不写 LOSS=，否则内核会判「两者只能给一个」。
                        body = (elems + f":P={fmt(ps.P)}:E={fmt(ps.e)}"
                                + (f":S={fmt(ps.s)}" if ps.s != 0.0 else "")
                                + f":LOSSREF={ps.loss_ref}")
                    elif ps.s == 0.0:
                        # 直线筋：位置模式（向后兼容，旧 .dat 与测试都认这个）
                        body = (elems + f":{fmt(ps.P)}:{fmt(ps.e)}"
                                + (f":{fmt(ps.loss)}" if ps.loss != 1.0 else ""))
                    else:
                        # 曲线筋：关键字模式（矢高 S 必须命名，否则与 loss 位置冲突）
                        body = (elems + f":P={fmt(ps.P)}:E={fmt(ps.e)}:S={fmt(ps.s)}"
                                + (f":LOSS={fmt(ps.loss)}" if ps.loss != 1.0 else ""))
                parts.append("PRESTRESS=" + body)
            L.append(" ".join(parts))
            for ld in s.loads:
                L.append("*STAGE_LOAD")
                L.append(f"{s.id} NODE={ld.node} DOF={ld.dof} VALUE={fmt(ld.value)}")
            for tp in s.temp_profiles:
                bits = [f"T1={fmt(tp.T1)}", f"T2={fmt(tp.T2)}", f"A={fmt(tp.A)}"]
                if tp.B > 0.0:
                    bits.append(f"B={fmt(tp.B)}")
                if tp.H > 0.0:
                    bits.append(f"H={fmt(tp.H)}")
                L.append("*STAGE_TEMP_PROFILE")
                L.append(f"{s.id} {str(tp.elements).strip() or 'ALL'} " + " ".join(bits))

        # 阶段内单元分布荷载（opt-in，3D 线性阶段）：默认空表不写，既有 .dat 逐位不变。
        if any(s.elem_loads for s in self.stages):
            L.append("*STAGE_ELEMENT_LOAD")
            for s in self.stages:
                for el in s.elem_loads:
                    elems_txt = _int_list_ranges(sorted(el.elems))
                    L.append(
                        f"{s.id} ELEM={elems_txt} DIR={el.dir} "
                        f"Q1={fmt(el.q1)} Q2={fmt(el.q2)}")

        # 阶段重力/自重（opt-in，3D 线性阶段）：默认 None/空表不写，既有 .dat 逐位不变。
        if any(s.gravity is not None for s in self.stages):
            L.append("*STAGE_GRAVITY")
            for s in self.stages:
                g = s.gravity
                if g is None:
                    continue
                L.append(
                    f"{s.id} GX={fmt(g.gx)} GY={fmt(g.gy)} GZ={fmt(g.gz)}")
        if any(s.self_weights for s in self.stages):
            L.append("*STAGE_SELF_WEIGHT")
            for s in self.stages:
                for sw in s.self_weights:
                    elems_txt = ("ALL" if sw.elems is None
                                 else _int_list_ranges(sorted(sw.elems)))
                    L.append(
                        f"{s.id} ELEM={elems_txt} RULE={sw.rule} "
                        f"VALUE={fmt(sw.value)}")

        # 阶段均匀/逐单元温度增量（opt-in，3D 线性阶段）：默认 None/空表不写。
        if any(s.uniform_temperature is not None for s in self.stages):
            L.append("*STAGE_TEMPERATURE")
            for s in self.stages:
                if s.uniform_temperature is None:
                    continue
                L.append(f"{s.id} DT={fmt(s.uniform_temperature)}")
        if any(s.element_temperatures for s in self.stages):
            L.append("*STAGE_ELEMENT_TEMPERATURE")
            for s in self.stages:
                for et in s.element_temperatures:
                    elems_txt = _int_list_ranges(sorted(et.elems))
                    L.append(
                        f"{s.id} ELEM={elems_txt} KIND={et.kind} "
                        f"DT={fmt(et.dt)}")

        # 阶段内支座增减（opt-in）：默认空表不写，既有 .dat 逐位不变。
        if any(s.added_boundaries for s in self.stages):
            L.append("*STAGE_BOUNDARY")
            for s in self.stages:
                for b in s.added_boundaries:
                    ds = (str(b.dofs[0]) if b.dofs[0] == b.dofs[1]
                          else f"{b.dofs[0]}-{b.dofs[1]}")
                    row = f"{s.id} NODE={b.node} DOF={ds}"
                    if float(b.value) != 0.0:
                        row += f" VALUE={fmt(b.value)}"
                    L.append(row)
        if any(s.removed_boundaries for s in self.stages):
            L.append("*STAGE_UNBOUNDARY")
            for s in self.stages:
                for b in s.removed_boundaries:
                    ds = (str(b.dofs[0]) if b.dofs[0] == b.dofs[1]
                          else f"{b.dofs[0]}-{b.dofs[1]}")
                    L.append(f"{s.id} NODE={b.node} DOF={ds}")

        # 阶段卸除此前累计节点/单元分布荷载（opt-in）：默认空表不写，既有 .dat 逐位不变。
        if any(s.unloads for s in self.stages):
            L.append("*STAGE_UNLOAD")
            for s in self.stages:
                for u in s.unloads:
                    if u.elems:
                        elems_txt = _int_list_ranges(sorted(u.elems))
                        L.append(f"{s.id} ELEM={elems_txt}")
                    else:
                        d0, d1 = u.dofs if u.dofs is not None else (3, 3)
                        ds = str(d0) if d0 == d1 else f"{d0}-{d1}"
                        L.append(f"{s.id} NODE={u.node} DOF={ds}")

        for inf in self.influences:
            L.append("*INFLUENCE_3D")
            L.append(f"{inf.node} {inf.dof}")

        for lane in self.lanes:
            L.append("*LANE_3D")
            parts = ["NODES=" + ",".join(str(i) for i in lane.nodes)]
            if lane.code:
                parts.append(f"CODE={lane.code}")
            else:
                parts.append(f"Q={fmt(lane.q)}")
                parts.append(f"P={fmt(lane.p)}")
            parts.append(f"DOF={lane.dof}")
            if lane.impact != 1.0:
                parts.append(f"IMPACT={fmt(lane.impact)}")
            if lane.reduction != 1.0:
                parts.append(f"REDUCTION={fmt(lane.reduction)}")
            if lane.lane_count != 1:
                parts.append(f"LANE_COUNT={lane.lane_count}")
            if lane.eccentricity != 1.0:
                parts.append(f"ECCENTRICITY={fmt(lane.eccentricity)}")
            L.append(" ".join(parts))

        # 车行道面（opt-in）：只在显式给了才写，默认 3D .dat 逐位不变。
        if self.lane_surface is not None:
            L.append("*LANE_SURFACE_3D")
            L.append(self.lane_surface.to_dat())

        if self.cable_bridge is not None:
            cb = self.cable_bridge
            L.append("*CABLE_BRIDGE")
            L.append(f"MODE={cb.mode}")
            L.append(f"METHOD={cb.method}")
            L.append(f"NLSTEPS={cb.nl_steps}")
            L.append(f"NEWTON={cb.newton}")
            L.append(f"MAXITER={cb.max_iter}")
            L.append(f"TOL={fmt(cb.tol)}")
            L.append(f"TOLT={fmt(cb.tol_tension)}")
            L.append(f"MINT={fmt(cb.min_tension_fraction)}")
            if cb.deck_load > 0:
                L.append(f"DECKLOAD={fmt(cb.deck_load)}")
            L.append(f"VERBOSE={1 if cb.verbose else 0}")
            # ---- opt-in 键：全部"有值才写"，默认 .dat 逐字节不变 ----
            if cb.max_len_iter > 0:
                L.append(f"MAXLENITER={cb.max_len_iter}")
            if cb.min_tension_abs > 0:
                L.append(f"MINABS={fmt(cb.min_tension_abs)}")
            if cb.sensitivity:
                L.append(f"SENSITIVITY={cb.sensitivity}")
            if cb.optimize:
                L.append("OPTIMIZE=1")
                if cb.opt_objective:
                    L.append(f"OPTOBJ={cb.opt_objective}")
                if cb.opt_balance is not None:
                    L.append(f"OPTBALANCE={1 if cb.opt_balance else 0}")
                if cb.opt_t_max > 0:
                    L.append(f"TMAX={fmt(cb.opt_t_max)}")
            if cb.sys_guard is not None:
                # 只有在显式关闭时才需要写：内核默认就是开启。
                L.append(f"SYSGUARD={1 if cb.sys_guard else 0}")
            for _key, _v in (("SYSDECKMIN", cb.sys_deck_min),
                             ("SYSDECKMAX", cb.sys_deck_max),
                             ("SYSADJMAX", cb.sys_adj_max)):
                if _v is not None:
                    L.append(f"{_key}={fmt(_v)}")
            if cb.coop_find:
                L.append("COOP_FIND=1")
                if cb.coop_find_max > 0:
                    L.append(f"COOP_FIND_MAX={cb.coop_find_max}")
            if cb.live_state:
                L.append("LIVE_STATE=1")
            if cb.stability:
                L.append("STABILITY=1")
                if cb.stab_basis:
                    L.append(f"STABASIS={cb.stab_basis}")
                if cb.path_method:
                    L.append(f"PATHMETHOD={cb.path_method}")
                if cb.ctrl_node > 0:
                    L.append(f"CTRLNODE={cb.ctrl_node}")
                if cb.ctrl_dof > 0:
                    L.append(f"CTRLDOF={cb.ctrl_dof}")
                if cb.ctrl_target is not None:
                    L.append(f"CTRLTARGET={fmt(cb.ctrl_target)}")
                for _key, _v in (("DS0", cb.ds0), ("DSMIN", cb.ds_min),
                                 ("DSMAX", cb.ds_max), ("PSI", cb.stab_psi),
                                 ("STABTOL", cb.stab_tol)):
                    if _v > 0:
                        L.append(f"{_key}={fmt(_v)}")
                for _key, _i in (("MAXPATHSTEP", cb.max_path_step),
                                 ("STABITER", cb.stab_iter),
                                 ("STAGEID", cb.stab_stage_id)):
                    if _i > 0:
                        L.append(f"{_key}={_i}")
                if cb.strain >= 0:
                    L.append(f"STRAIN={cb.strain}")
            if cb.system:
                # 悬索桥：主缆线形由找形确定，必须告诉内核哪条链是主缆、
                # 哪些是吊索、塔顶在哪里——它无法从几何自行分辨
                # （斜拉索与吊索都是 CABLE 单元，形状也都能斜能竖）。
                L.append("# 悬索桥：主缆找形的定位信息（地锚式/自锚式仅边界不同）")
                # 协作体系 opt-in：SYSTEM=COOP 属于 *CABLE_BRIDGE（与下面的
                # *SUSP_BRIDGE SYSTEM=EARTH/SELF 锚固类型独立），默认 false 不写。
                if cb.cooperative:
                    L.append("SYSTEM=COOP")
                L.append("*SUSP_BRIDGE")
                L.append(f"SYSTEM={cb.system}")
                L.append(f"TOWER1={cb.tower1}")
                L.append(f"TOWER2={cb.tower2}")
                if cb.sag > 0:
                    L.append(f"SAG={fmt(cb.sag)}")
                L.append(f"DECKE0={fmt(cb.deck_e0)}")
                L.append(f"DECKE1={fmt(cb.deck_e1)}")
                L.append("# 主缆单元，按链序排列（锚 → 塔1 → 塔2 → 锚）")
                L.append("*MAINCABLE")
                for eid in cb.main_cable:
                    L.append(str(eid))
                L.append("# 吊索单元")
                L.append("*HANGER")
                for eid in cb.hangers:
                    L.append(str(eid))
                # 双索面附加平面：段名带平面序号，内核按序号分别找形/写回。
                # 单索面时 planes 为空，本段一个字都不输出（冻结基线不受影响）。
                for _pi, _pl in enumerate(cb.planes, start=2):
                    L.append(f"*SUSP_BRIDGE_PLANE_{_pi}")
                    L.append(f"TOWER1={_pl.tower1}")
                    L.append(f"TOWER2={_pl.tower2}")
                    L.append(f"*MAINCABLE_{_pi}")
                    for eid in _pl.main_cable:
                        L.append(str(eid))
                    L.append(f"*HANGER_{_pi}")
                    for eid in _pl.hangers:
                        L.append(str(eid))
                if cb.erection:
                    L.append("# 施工阶段：给定主缆下料长度 L0 的逐阶段找形")
                    L.append("# 空缆 → 从跨中对称吊装一期恒载 Q1 → 合拢 → 二期铺装 Q2（成桥态）")
                    L.append("*ERECTION")
                    L.append(f"Q1={fmt(cb.erection_q1)}")
                    L.append(f"Q2={fmt(cb.erection_q2)}")
                    L.append(f"PANELS={cb.erection_panels}")
            L.append("# <elemId> <anchorNode> <targetTension_N>  （索力 0 = 自动）")
            L.append("*CABLE")
            for c in cb.cables:
                L.append(f"{c.elem} {c.anchor} {fmt(c.tension)}")
            # 稳定路径分析的增量参考荷载（opt-in）：独立段，**不进 model.loads**。
            # readModel3D 静默忽略该段，成桥态恒载 F0 因此不被增量荷载污染。
            if cb.stability and cb.stab_loads:
                L.append("# 稳定路径增量参考荷载 F_inc：<node> <dof> <value>，不进恒载")
                L.append("*STABILITY_LOAD")
                for _nl in cb.stab_loads:
                    L.append(f"{_nl.node} {_nl.dof} {fmt(_nl.value)}")

        # G22 opt-in 只受拉活动集：显式拒绝垂度/Ernst/阶段/非线性成桥语义，
        # 防止线性梁格静默算出与 Midas 只受拉索不等价的索力。
        if self.cable_tension_only:
            if nonlinear:
                raise ValueError(
                    "cable_tension_only=True 与 cable_bridge（非线性成桥/稳定链）互斥："
                    "成桥态只受拉+垂度请直接使用 cable_stayed 内核，不要叠加线性只受拉标记。")
            if self.stages:
                raise ValueError(
                    "cable_tension_only=True 不支持施工阶段模型（*STAGE 调索/张拉）："
                    "请走 cable_stayed 共转列式内核。")
            sag = [r.id for r in self.reals if (r.W or 0.0) > 0.0 or (r.L0 or 0.0) > 0.0]
            if sag:
                raise ValueError(
                    f"cable_tension_only=True 不接受带垂度 W= / 无应力索长 L0= 的实常数 "
                    f"{sag}：线性只受拉路径无垂度/Ernst 等效模量，"
                    "请走 cable_stayed 共转列式内核。")
            cable_etypes = {int(t.id) for t in self.etypes
                            if str(getattr(t, "kind", "")).upper() == "CABLE"}
            if not cable_etypes or not any(int(e.etype) in cable_etypes
                                           for e in self.elements):
                raise ValueError("cable_tension_only=True 要求模型至少含一根 CABLE 单元")
            bits = ["*CABLE_TENSION_ONLY"]
            if self.cable_tension_only_max_iter != 30:
                bits.append(f"MAX_ITER={int(self.cable_tension_only_max_iter)}")
            if self.cable_tension_only_tol != 0.0:
                bits.append(f"TOL={fmt(self.cable_tension_only_tol)}")
            L.append(" ".join(bits))

        # 地震等效静力荷载 opt-in：要求同时声明动力工况，避免空开 Q 行段。
        if self.seismic_equiv:
            if not self.spectrum_cases and not self.time_history_cases:
                raise ValueError(
                    "seismic_equiv=True 要求至少声明一个 spectrum_cases 或 "
                    "time_history_cases 动力工况")
            L.append("*SEISMIC_EQUIV")

        # 约束方程（索鞍顶推等相对位移工况）。空列表时一段都不输出，
        # 既有 .dat 逐字节不变；非空时在 *END 前追加 *CE_PARAMETER + *CE。
        if self.ces:
            L.append("*CE_PARAMETER")
            L.append(f"PENALTY={fmt(self.ce_penalty)}")
            for ce in self.ces:
                L.append("*CE")
                body = f"{ce.id} {fmt(ce.constant)}"
                for t in ce.terms:
                    body += f" {t.node} {t.dof} {fmt(t.coef)}"
                L.append(body)

        # 3D 温度荷载（opt-in）：默认 None / 空表时一个字节都不写，逐位不变。
        # 均匀/逐单元温度仍只支持无阶段线性模型；规范折线温度梯度走独立
        # TempProfile3D（阶段模型写 *STAGE_TEMP_PROFILE，见上）。
        has_temp = (self.uniform_temperature is not None
                    or bool(self.element_temperatures))
        if has_temp and self.stages:
            raise ValueError(TEMP3D_STAGE_REJECT)
        if has_temp and self.cable_bridge is not None:
            raise ValueError(TEMP3D_CABLE_IGNORED)
        if self.uniform_temperature is not None:
            L.append("*TEMPERATURE")
            L.append(f"{self.uniform_temperature:.6g}")
        if self.element_temperatures:
            L.append("*ELEMENT_TEMPERATURE")
            for t in self.element_temperatures:
                kind = str(t.kind).upper()
                if kind not in ("UNIFORM", "GRADIENT"):
                    raise ValueError(f"3D 单元温度 kind 只支持 UNIFORM/GRADIENT，收到 {t.kind}")
                # 内核 parseElemRange3 支持 单号/区间/逗号列表，直接透传即可；
                # 3D 不支持 ALL（与 2D 不同），显式拒绝避免静默漏载。
                sel = str(t.elements).strip()
                if sel.upper() == "ALL":
                    raise ValueError("3D 单元温度不支持 ALL，请给出单元号/区间/逗号列表")
                L.append(f"{sel} {kind} {t.dT:.6g}")

        # 无阶段模型的规范折线温度梯度（非空才写，默认零污染）。
        if self.stages and self.temp_profiles:
            raise ValueError(
                "3D 阶段模型不支持顶层 *TEMP_PROFILE：请写入 Stage3D.temp_profiles，"
                "内核会写成 *STAGE_TEMP_PROFILE 按阶段施加")
        if not self.stages:
            for tp in self.temp_profiles:
                bits = [f"T1={fmt(tp.T1)}", f"T2={fmt(tp.T2)}", f"A={fmt(tp.A)}"]
                if tp.B > 0.0:
                    bits.append(f"B={fmt(tp.B)}")
                if tp.H > 0.0:
                    bits.append(f"H={fmt(tp.H)}")
                L.append("*TEMP_PROFILE")
                L.append(f"{str(tp.elements).strip() or 'ALL'} " + " ".join(bits))

        L.append("*END")
        return "\n".join(L) + "\n"


# ---------------------------------------------------------------- 模型校验
def validate_model_3d(model: ModelSpec3D) -> tuple[list[str], list[str]]:
    """检查模型的引用完整性与可解性，返回 ``(errors, warnings)``。

    为什么 pydantic 不够：``ModelSpec3D`` 只能保证「字段类型对、A>0」，
    它管不了**引用**——单元指向不存在的节点、etype 指向不存在的实常数、
    索两端等高。这些错误在 pydantic 眼里完全合法，却会在内核里变成
    「节点缺失」「局部坐标退化」这类难以回溯的崩溃，或者更糟：静默算错。

    约定与手册 §7 一致：**返回中文列表，不抛异常**。界面上直接把 errors
    显示出来即可，不需要 try/except 包一层——校验本身就是给用户看的。

    检查项分两级：
      errors   不可求解（引用断了、几何退化、无约束）
      warnings 可求解但很可能是笔误（孤立节点、重复单元、索等高差、W=0）

    后面三项 warnings 是本项目里真实踩过的坑，不是教科书清单：
      · 孤立节点会被内核的「悬空自由度」处理逻辑硬约束住，塔顶变刚体；
      · 索两端等高会让竖向分量 ez 退化为 0，目标索力反算直接除零；
      · 索 W=0 时 Ernst 模量退化成无垂度，成桥态索力偏高而没有任何报错。
    """
    errors: list[str] = []
    warnings: list[str] = []
    errors.extend(_temp_profile_errors_3d(model))

    # ---------------------------------------------------------- 编号唯一性
    def duplicates(kind: str, ids: list[int]) -> None:
        seen: set[int] = set()
        dup: set[int] = set()
        for i in ids:
            if i in seen:
                dup.add(i)
            seen.add(i)
        if dup:
            errors.append(f"{kind}编号重复：{sorted(dup)}")

    duplicates("节点", [n.id for n in model.nodes])
    duplicates("材料", [m.id for m in model.materials])
    duplicates("实常数", [r.id for r in model.reals])
    duplicates("单元类型", [t.id for t in model.etypes])
    duplicates("单元", [e.id for e in model.elements])

    if not model.nodes:
        errors.append("模型没有节点")
    if not model.elements:
        errors.append("模型没有单元")

    node_ids = {n.id for n in model.nodes}
    mat_ids = {m.id for m in model.materials}
    real_ids = {r.id for r in model.reals}
    et_ids = {t.id for t in model.etypes}
    et_by_id = {t.id: t for t in model.etypes}
    real_by_id = {r.id: r for r in model.reals}
    node_xyz = {n.id: n for n in model.nodes}

    # ---------------------------------------------------------- 引用完整性
    for t in model.etypes:
        if t.mat not in mat_ids:
            errors.append(f"单元类型 {t.id} 引用了不存在的材料 {t.mat}")
        if t.real not in real_ids:
            errors.append(f"单元类型 {t.id} 引用了不存在的实常数 {t.real}")

    zero_len: list[int] = []
    for e in model.elements:
        kind = et_by_id[e.etype].kind if e.etype in et_by_id else None
        if e.etype not in et_ids:
            errors.append(f"单元 {e.id} 引用了不存在的单元类型 {e.etype}")
        missing = [n for n in (e.n1, e.n2) if n not in node_ids]
        if missing:
            errors.append(f"单元 {e.id} 引用了不存在的节点 {missing}")
            continue
        if e.n1 == e.n2 and kind != "MASS":
            errors.append(f"单元 {e.id} 的起止节点相同（{e.n1}）")
            continue
        if kind == "MASS":
            continue                      # 点质量单元没有几何长度概念
        a, b = node_xyz[e.n1], node_xyz[e.n2]
        L = ((b.x - a.x) ** 2 + (b.y - a.y) ** 2 + (b.z - a.z) ** 2) ** 0.5
        if L <= 1e-9:
            zero_len.append(e.id)

    if zero_len:
        errors.append(
            f"单元长度为 0（两节点坐标重合，局部坐标退化）：{sorted(zero_len)[:8]}"
            + ("…" if len(zero_len) > 8 else ""))

    elem_by_id_3d = {e.id: e for e in model.elements}
    for r in model.releases:
        e = elem_by_id_3d.get(r.elem)
        if e is None:
            errors.append(f"三维梁端释放引用了不存在的单元 {r.elem}")
        else:
            t = et_by_id.get(e.etype)
            if t is None or t.kind != "BEAM":
                errors.append(
                    f"三维梁端释放仅适用于 BEAM 单元（BEAM7 暂不支持）；"
                    f"单元 {r.elem} 不是 BEAM")
        if len(set(r.types)) != len(r.types):
            errors.append(f"三维梁端释放 {r.elem} 的释放分量重复")
        bad_types = [t for t in r.types if t not in VALID_RELEASE_COMPONENTS_3D]
        if bad_types:
            errors.append(
                f"三维梁端释放 {r.elem} 含不支持的分量 "
                f"{', '.join(map(str, bad_types))}（仅支持 N/VY/VZ/T/MY/MZ）")

    # S1 离散单元参数自检（与内核 parseElementLine 同口径）。
    for e in model.elements:
        kind = et_by_id[e.etype].kind if e.etype in et_by_id else None
        if kind not in ("SPRING", "MASS", "DAMP", "INERTER"):
            continue
        if not (0 <= e.edof <= 6):
            errors.append(f"离散单元 {e.id} 的 edof 必须 0~6（当前 {e.edof}）")
        val = (e.spring_k if kind == "SPRING" else
               e.point_mass if kind == "MASS" else
               e.damp_c if kind == "DAMP" else e.inerter_b)
        if not math.isfinite(val) or val <= 0:
            errors.append(f"离散单元 {e.id} 缺少正的有限参数（当前 {val:g}）")
        if kind != "MASS" and e.n1 == e.n2:
            errors.append(
                f"离散单元 {e.id} 两端节点不能相同（接地请连至全约束的接地节点）")

    # Midas TENS/COMP 单向连接仅内存元数据：节点与单自由度刚度必须合法。
    if getattr(model, "mct_tenscomp_links", None):
        from midas_tenscomp import normalize_tenscomp_meta
        for idx, meta in enumerate(model.mct_tenscomp_links, start=1):
            try:
                normalize_tenscomp_meta(meta, node_ids=node_ids)
            except ValueError as exc:
                errors.append(f"Midas 单向连接 #{idx}：{exc}")

    # ---------------------------------------------------------- 边界与荷载
    # BEAM7 节点有第 7 自由度（翘曲率 φ），所以边界/荷载的合法上限是 7 而不是 6。
    # 这里与 `ModelSpec3D.check()` 同一判据：先按单元类型算出 BEAM7 节点集，
    # 再定每个节点自己的上限。此前这里硬写 1~6，于是**任何**挂 BEAM7 的模型
    # 都过不了建模校验（`*BOUNDARY 1 7` 被判越界）——第 43 条放开的是内核，
    # 前处理这一侧直到现在才补上。
    beam7_nodes: set[int] = set()
    for e in model.elements:
        _t = et_by_id.get(e.etype)
        if _t is not None and str(_t.kind).upper() == "BEAM7":
            beam7_nodes.update((e.n1, e.n2))

    for b in model.boundaries:
        if b.node not in node_ids:
            errors.append(f"边界条件引用了不存在的节点 {b.node}")
        lo, hi = b.dofs
        _max = 7 if b.node in beam7_nodes else 6
        if not (1 <= lo <= hi <= _max):
            errors.append(
                f"节点 {b.node} 的自由度区间 {lo}-{hi} 越界（应为 1~{_max}）"
                + ("；第 7 自由度只给 BEAM7 节点" if b.node not in beam7_nodes
                   else ""))
        if b.k < 0:
            errors.append(f"节点 {b.node} 的弹性支承刚度不能为负（k={b.k:g}）")

    for ld in model.loads:
        if ld.node not in node_ids:
            errors.append(f"节点荷载引用了不存在的节点 {ld.node}")
        _max = 7 if ld.node in beam7_nodes else 6
        if not (1 <= ld.dof <= _max):
            errors.append(
                f"节点 {ld.node} 的荷载自由度 {ld.dof} 越界（应为 1~{_max}）")

    if model.stages and (model.elem_loads or model.self_weights or any(model.gravity)):
        errors.append(LOAD3D_STAGE_REJECT)

    # 车道定义：显式多车道依赖每条 *LANE_3D 的节点链与正系数；非正系数
    # 或未知 CODE 会让荷载静默归零/反号，必须在写出 .dat 前拦住。
    for i, lane in enumerate(model.lanes):
        missing = [nid for nid in lane.nodes if nid not in node_ids]
        if missing:
            errors.append(f"车道 L{i} 引用了不存在的节点 {missing[:8]}")
        if not (1 <= lane.dof <= 6):
            errors.append(f"车道 L{i} 的 DOF={lane.dof} 越界（应为 1~6）")
        vals = (lane.q, lane.p, lane.impact, lane.reduction,
                lane.eccentricity)
        if not all(math.isfinite(v) for v in vals):
            errors.append(f"车道 L{i} 含非有限荷载或横向系数")
        if lane.impact <= 0.0:
            errors.append(f"车道 L{i} 的 IMPACT={lane.impact:g} 必须大于 0")
        if lane.reduction <= 0.0:
            errors.append(
                f"车道 L{i} 的 REDUCTION={lane.reduction:g} 必须大于 0")
        if lane.eccentricity <= 0.0:
            errors.append(
                f"车道 L{i} 的 ECCENTRICITY={lane.eccentricity:g} 必须大于 0")
        if lane.lane_count < 1:
            errors.append(f"车道 L{i} 的 LANE_COUNT={lane.lane_count} 必须 ≥1")
        if lane.code not in ("", "JTG_D60"):
            errors.append(
                f"车道 L{i} 的 CODE={lane.code!r} 不受支持（仅空或 JTG_D60）")
        if not lane.code and lane.q == 0.0 and lane.p == 0.0:
            warnings.append(f"车道 L{i} 未给 CODE 且 Q=P=0：车道荷载恒为零")

    # 约束方程（索鞍顶推/刚接等）：引用节点必须存在；自由度须该节点实际拥有
    # （内核 buildDofMap3D：梁与 edof>3 的离散节点 1~6，纯桁架/索节点只有 1~3）；
    # 每条至少一项。
    # 空 ces 时本段零开销，默认零污染。
    if model.ces:
        _six_dof_nodes: set[int] = set()
        for e in model.elements:
            t = et_by_id.get(e.etype)
            if t is not None and (
                t.kind in ("BEAM", "BEAM7")
                or (t.kind in ("SPRING", "MASS", "DAMP", "INERTER")
                    and e.edof > 3)
            ):
                _six_dof_nodes.add(e.n1)
                _six_dof_nodes.add(e.n2)
        _ce_ids: set[int] = set()
        for ce in model.ces:
            if ce.id in _ce_ids:
                errors.append(f"约束方程编号重复：{ce.id}")
            _ce_ids.add(ce.id)
            if not ce.terms:
                errors.append(f"约束方程 {ce.id} 至少需要一个自由度项")
            for t in ce.terms:
                if t.node not in node_ids:
                    errors.append(f"约束方程 {ce.id} 引用了不存在的节点 {t.node}")
                max_dof = 6 if t.node in _six_dof_nodes else 3
                if not (1 <= t.dof <= max_dof):
                    errors.append(
                        f"约束方程 {ce.id} 引用节点 {t.node} 的自由度 {t.dof} 越界"
                        f"（该节点只有 1~{max_dof}）")
        if model.ce_penalty <= 0:
            errors.append("约束方程罚系数 ce_penalty 必须大于 0")

    _declared_ce_ids = {ce.id for ce in model.ces}
    _base_boundary_dofs = {
        (b.node, d)
        for b in model.boundaries
        for d in range(b.dofs[0], b.dofs[1] + 1)
    }
    _active_elems: set[int] = set()
    _cur_gravity: tuple[float, float, float] | None = None
    for s in model.stages:
        for eid in list(s.activate) + list(s.deactivate):
            if eid not in {e.id for e in model.elements}:
                errors.append(f"阶段 {s.id} 激活/去激活了不存在的单元 {eid}")
        _active_elems.update(s.activate)
        _active_elems.difference_update(s.deactivate)
        # B-6e：crack_hist 只作用于粘结滑移链路且首阶段无历史可累计；
        # 构造器已拦一道，这里补界面侧同义拦截（对象上改字段不会重跑 validator）。
        if s.crack_hist:
            if not s.bond:
                errors.append(
                    f"阶段 {s.id} 的 crack_hist=True 需要同阶段 bond=True"
                    "（累计开裂比只作用于粘结滑移链路）")
            if s.id <= 1:
                errors.append(
                    f"阶段 {s.id} 的 crack_hist=True 需要至少一个先行阶段提供"
                    "累计开裂历史（首个阶段没有历史可累计，用 bond=True 即可）")
        for el in s.elem_loads:
            for eid in el.elems:
                _e = elem_by_id_3d.get(eid)
                if _e is None:
                    errors.append(
                        f"阶段 {s.id} 的单元分布荷载引用了不存在的单元 {eid}")
                    continue
                _kind = et_by_id[_e.etype].kind if _e.etype in et_by_id else "?"
                if _kind not in ("BEAM", "TRUSS", "CABLE"):
                    errors.append(
                        f"阶段 {s.id} 的单元分布荷载仅支持 BEAM/TRUSS/CABLE；"
                        f"单元 {eid} 是 {_kind}")
                if eid not in _active_elems:
                    errors.append(
                        f"阶段 {s.id} 的单元分布荷载引用了本阶段未激活的单元 {eid}")
        if s.gravity is not None:
            try:
                _gvals = (float(s.gravity.gx), float(s.gravity.gy),
                          float(s.gravity.gz))
            except (TypeError, ValueError):
                errors.append(f"阶段 {s.id} 的重力分量必须为有限数")
            else:
                if all(math.isfinite(x) for x in _gvals):
                    _cur_gravity = _gvals
                else:
                    errors.append(f"阶段 {s.id} 的重力分量必须为有限数")
        for sw in s.self_weights:
            try:
                _sw_value = float(sw.value)
            except (TypeError, ValueError):
                errors.append(f"阶段 {s.id} 的自重 VALUE 必须为有限数")
            else:
                if not math.isfinite(_sw_value):
                    errors.append(f"阶段 {s.id} 的自重 VALUE 必须为有限数")
            if str(sw.rule).upper() not in ("RHO", "MASS"):
                errors.append(f"阶段 {s.id} 的自重 RULE 仅支持 RHO/MASS")
            if sw.elems is not None:
                if not sw.elems:
                    errors.append(f"阶段 {s.id} 的自重 elems 不能为空")
                for eid in sw.elems:
                    _e = elem_by_id_3d.get(eid)
                    if _e is None:
                        errors.append(
                            f"阶段 {s.id} 的自重引用了不存在的单元 {eid}")
                        continue
                    _kind = et_by_id[_e.etype].kind if _e.etype in et_by_id else "?"
                    if _kind not in ("BEAM", "TRUSS", "CABLE"):
                        errors.append(
                            f"阶段 {s.id} 的自重仅支持 BEAM/TRUSS/CABLE；"
                            f"单元 {eid} 是 {_kind}")
                    if eid not in _active_elems:
                        errors.append(
                            f"阶段 {s.id} 的自重引用了本阶段未激活的单元 {eid}")
        if s.self_weights and (
                _cur_gravity is None
                or sum(x * x for x in _cur_gravity) <= 0.0):
            errors.append(
                f"阶段 {s.id} 的自重 *STAGE_SELF_WEIGHT 需要本阶段或更早阶段"
                "给出非零 *STAGE_GRAVITY")
        if s.uniform_temperature is not None:
            try:
                _tval = float(s.uniform_temperature)
            except (TypeError, ValueError):
                errors.append(f"阶段 {s.id} 的均匀温度 DT 必须为有限数")
            else:
                if not math.isfinite(_tval):
                    errors.append(f"阶段 {s.id} 的均匀温度 DT 必须为有限数")
                elif _tval != 0.0:
                    for eid in _active_elems:
                        _e = elem_by_id_3d.get(eid)
                        _et = et_by_id.get(_e.etype) if _e is not None else None
                        if _et is not None and _et.kind == "BEAM7":
                            errors.append(
                                f"阶段 {s.id} 的均匀温度 *STAGE_TEMPERATURE "
                                f"暂不支持 BEAM7 单元 {eid}")
        for et in s.element_temperatures:
            try:
                _dt = float(et.dt)
            except (TypeError, ValueError):
                errors.append(f"阶段 {s.id} 的单元温度 DT 必须为有限数")
            else:
                if not math.isfinite(_dt):
                    errors.append(f"阶段 {s.id} 的单元温度 DT 必须为有限数")
            _kind = str(et.kind).upper()
            if _kind not in ("UNIFORM", "GRADIENT"):
                errors.append(
                    f"阶段 {s.id} 的单元温度 KIND 仅支持 UNIFORM/GRADIENT")
            if not et.elems:
                errors.append(f"阶段 {s.id} 的单元温度 elems 不能为空")
            for eid in et.elems:
                _e = elem_by_id_3d.get(eid)
                if _e is None:
                    errors.append(
                        f"阶段 {s.id} 的单元温度引用了不存在的单元 {eid}")
                    continue
                _et = et_by_id.get(_e.etype)
                _ekind = _et.kind if _et is not None else "?"
                if _ekind not in ("BEAM", "TRUSS", "CABLE"):
                    errors.append(
                        f"阶段 {s.id} 的单元温度仅支持 BEAM/TRUSS/CABLE；"
                        f"单元 {eid} 是 {_ekind}")
                if _kind == "GRADIENT" and _ekind != "BEAM":
                    errors.append(
                        f"阶段 {s.id} 的梯度温度只支持 BEAM 单元；"
                        f"单元 {eid} 是 {_ekind}")
                if eid not in _active_elems:
                    errors.append(
                        f"阶段 {s.id} 的单元温度引用了本阶段未激活的单元 {eid}")
                if _kind == "GRADIENT" and _et is not None:
                    _r = real_by_id.get(_et.real)
                    _h = float(_e.h) if float(_e.h) > 0 else (
                        float(_r.H) if _r is not None else 0.0)
                    if _h <= 0.0:
                        errors.append(
                            f"阶段 {s.id} 的梯度温度需要梁高 H（*R H= 或 *EN H=）；"
                            f"单元 {eid}")
        # 分级顶推 CE 覆盖：引用的 CE 编号必须在模型中声明，否则内核会
        # 显式拒绝（防静默丢弃）。这里提前在前端给出同样的报错。
        for cid in s.ce_constants:
            if cid not in _declared_ce_ids:
                errors.append(
                    f"阶段 {s.id} 的 CE= 覆盖了未声明的约束方程 {cid}"
                    f"（模型共有 {len(_declared_ce_ids)} 条 CE）")
            if s.ce_constants[cid] == 0.0:
                warnings.append(
                    f"阶段 {s.id} 的 CE {cid} 覆盖值为 0：等价于本阶段不额外顶推，"
                    f"请确认是否有意")
        _rem_pairs: set[tuple[int, int]] = set()
        for b in s.removed_boundaries:
            if b.node not in node_ids:
                errors.append(f"阶段 {s.id} 解除约束引用了不存在的节点 {b.node}")
                continue
            _max = 7 if b.node in beam7_nodes else 6
            for d in range(b.dofs[0], b.dofs[1] + 1):
                if d > _max:
                    errors.append(
                        f"阶段 {s.id} 解除约束自由度超出节点 {b.node} 上限 {_max}")
                pair = (b.node, d)
                if pair in _rem_pairs:
                    errors.append(f"阶段 {s.id} 重复解除约束 N{b.node}/DOF{d}")
                if pair not in _base_boundary_dofs:
                    errors.append(
                        f"阶段 {s.id} 解除约束 N{b.node}/DOF{d} 不存在于基础 *BOUNDARY")
                _rem_pairs.add(pair)
        _add_pairs: set[tuple[int, int]] = set()
        for b in s.added_boundaries:
            if b.node not in node_ids:
                errors.append(f"阶段 {s.id} 新增约束引用了不存在的节点 {b.node}")
                continue
            if not math.isfinite(float(b.value)):
                errors.append(f"阶段 {s.id} 新增约束 VALUE 必须为有限数")
            _max = 7 if b.node in beam7_nodes else 6
            for d in range(b.dofs[0], b.dofs[1] + 1):
                if d > _max:
                    errors.append(
                        f"阶段 {s.id} 新增约束自由度超出节点 {b.node} 上限 {_max}")
                pair = (b.node, d)
                if pair in _add_pairs:
                    errors.append(f"阶段 {s.id} 重复新增约束 N{b.node}/DOF{d}")
                if pair in _base_boundary_dofs and pair not in _rem_pairs:
                    errors.append(
                        f"阶段 {s.id} 新增约束 N{b.node}/DOF{d} 已存在于基础 *BOUNDARY，"
                        "如需替换请在同一阶段先加入 removed_boundaries")
                _add_pairs.add(pair)
        _unload_pairs: set[tuple[int, int]] = set()
        _unload_elems: set[int] = set()
        for u in s.unloads:
            if u.elems:
                for eid in u.elems:
                    if eid not in elem_by_id_3d:
                        errors.append(
                            f"阶段 {s.id} 卸荷引用了不存在的单元 {eid}")
                    if eid in _unload_elems:
                        errors.append(f"阶段 {s.id} 重复卸荷单元 {eid}")
                    _unload_elems.add(eid)
                continue
            if u.node is None or u.dofs is None:
                errors.append(f"阶段 {s.id} 卸荷需要 elems 或 node/dofs")
                continue
            if u.node not in node_ids:
                errors.append(f"阶段 {s.id} 卸荷引用了不存在的节点 {u.node}")
                continue
            _max = 7 if u.node in beam7_nodes else 6
            for d in range(u.dofs[0], u.dofs[1] + 1):
                if d > _max:
                    errors.append(
                        f"阶段 {s.id} 卸荷自由度超出节点 {u.node} 上限 {_max}")
                pair = (u.node, d)
                if pair in _unload_pairs:
                    errors.append(f"阶段 {s.id} 重复卸荷 N{u.node}/DOF{d}")
                _unload_pairs.add(pair)

    # 分项损失表 / STAGEEVOL 在已有对象被界面改字段后不会重跑 Pydantic，
    # 这里补同一套中文边界检查。默认无分项表时零命中。
    for tid, tb in model.prestress_losses.items():
        if tb.stage_evolve:
            if not tb.final_effective:
                errors.append(
                    f"*PRESTRESS_LOSS 表 {tid} 启用 stage_evolve 但未启用 final_effective")
            if tb.c2d != 1:
                errors.append(
                    f"*PRESTRESS_LOSS 表 {tid} 启用 stage_evolve 但 c2d≠1")
            if tb.c_skip:
                errors.append(
                    f"*PRESTRESS_LOSS 表 {tid} 的 stage_evolve 与 c_skip=1 冲突")
    _stage_evolve_used = False
    for s in model.stages:
        for ps in s.prestress:
            if ps.loss_ref <= 0:
                continue
            tb = model.prestress_losses.get(ps.loss_ref)
            if tb is None:
                errors.append(
                    f"阶段 {s.id} 的预应力束 LOSSREF={ps.loss_ref} 引用了不存在的表")
            elif tb.stage_evolve:
                _stage_evolve_used = True
    if _stage_evolve_used:
        _prev_time: float | None = None
        for s in sorted(model.stages, key=lambda x: x.id):
            if not math.isfinite(s.time) or s.time <= 0.0:
                errors.append(
                    f"施工阶段 {s.id} 启用 STAGEEVOL=1 时必须设置 TIME>0")
            elif _prev_time is not None and s.time < _prev_time - 1e-12:
                errors.append(f"施工阶段 {s.id} 的 TIME 不能小于前一阶段")
            if math.isfinite(s.time) and s.time > 0.0:
                _prev_time = s.time
    errors.extend(_prestress_lifecycle_errors(
        model.stages, lambda s: s.prestress, model.prestress_losses))
    errors.extend(_prestress_profile_errors(
        model.stages, model.elements, model.etypes))

    # ---------------------------------------------------------- 车行道面
    # 判据只有一份：明细与理由见 `ModelSpec3D._lane_surface_check`
    # （`check_optins()` 共用同一段——界面在 build 之后才设 `lane_surface`，
    # 那时建模校验已经跑过，不共用就会放过非法网格）。
    _ls_err, _ls_warn = model._lane_surface_check()
    errors.extend(_ls_err)
    warnings.extend(_ls_warn)

    # ---------------------------------------------------------- 材料非线性
    # 内核 fem_3d_nl 只对 BEAM（12 自由度）构造纤维截面，且只在非线性路径
    # 消费。写错了不会报错、只会静默按弹性算——所以必须在这里拦。
    _mat_nl: list[str] = []
    for r in model.reals:
        kind = (r.MATKIND or "").upper()
        if not kind:
            if r.MATFY or r.MATFT:
                errors.append(
                    f"实常数 {r.id} 给了 MATFY/MATFT 但没给 MATKIND："
                    "内核只在 MATKIND=STEEL/CONCRETE 时才构造纤维截面，"
                    "这两个值会被静默忽略")
            continue
        if kind not in ("ELASTIC", "STEEL", "CONCRETE"):
            errors.append(
                f"实常数 {r.id} 的 MATKIND='{r.MATKIND}' 不受支持"
                "（只能是 ELASTIC / STEEL / CONCRETE）")
            continue
        if kind == "STEEL" and r.MATFY <= 0.0:
            errors.append(
                f"实常数 {r.id} MATKIND=STEEL 需要正的 MATFY（屈服强度 Pa）")
        if kind == "CONCRETE" and r.MATFT <= 0.0:
            errors.append(
                f"实常数 {r.id} MATKIND=CONCRETE 需要正的 MATFT（抗拉强度 Pa）")
        if kind == "CONCRETE":
            warnings.append(
                f"实常数 {r.id} 用了 MATKIND=CONCRETE：3D 纤维截面**没有钢筋纤维**，"
                "受拉开裂后切线刚度奇异——硬截面会报「矩阵分解失败」，软截面会"
                "给出溢出位移而 `_nlstage.txt` 仍写 CONVERGED=1。"
                "受弯为主的截面不要用它（只能用于受压为主或不开裂的截面）")
        if kind == "ELASTIC" and (r.MATFY or r.MATFT):
            errors.append(
                f"实常数 {r.id} MATKIND=ELASTIC 却又给了 MATFY/MATFT："
                "内核不会用它们（要么改成 STEEL/CONCRETE，要么去掉这两个值）")
        if r.MATNFY < 0 or r.MATNFZ < 0:
            errors.append(
                f"实常数 {r.id} 的纤维网格数不能为负（MATNFY={r.MATNFY}, "
                f"MATNFZ={r.MATNFZ}；0 表示内核默认 8×4）")
        _mat_nl.append(f"实常数 {r.id}（{kind}）")
    if _mat_nl:
        warnings.append(
            "逐单元材料非线性只在 3D 非线性求解路径生效（共转列式 / "
            f"example_3d_stage_nl）：{', '.join(_mat_nl[:4])}"
            + ("…" if len(_mat_nl) > 4 else "")
            + "；线性静力会按弹性算，忽略 MATKIND")

    # ---------------------------------------------------------- 索专用检查
    # 索的两端若等高，竖向分量 ez = Δz/L = 0，目标索力 T = q·t/ez 会除零。
    # 这个退化在 pydantic 看来完全正常，进内核才变成 inf/NaN。
    cable_elems: dict[int, "Element3D"] = {}
    for e in model.elements:
        t = et_by_id.get(e.etype)
        if t is not None and t.kind == "CABLE":
            cable_elems[e.id] = e

    for eid, e in cable_elems.items():
        if e.n1 not in node_ids or e.n2 not in node_ids:
            continue
        a, b = node_xyz[e.n1], node_xyz[e.n2]
        if abs(b.z - a.z) <= 1e-9:
            errors.append(f"索单元 {eid} 两端等高（z 相同），竖向分量退化")
        rc = real_by_id.get(et_by_id[e.etype].real)
        if rc is not None:
            if rc.W <= 0:
                warnings.append(
                    f"索单元 {eid} 所在实常数 W=0：垂度与 Ernst 模量退化为无垂度，"
                    f"成桥态索力会偏高（且不会有任何报错）")
            if rc.L0 > 0:
                L = ((b.x - a.x) ** 2 + (b.y - a.y) ** 2 + (b.z - a.z) ** 2) ** 0.5
                if abs(rc.L0 - L) / L > 0.05:
                    warnings.append(
                        f"索单元 {eid} 的无应力索长 L0={rc.L0:.4f} m 与几何长度 "
                        f"{L:.4f} m 相差 {abs(rc.L0 - L) / L * 100:.1f}%")

    if model.cable_bridge is not None:
        for c in model.cable_bridge.cables:
            if c.elem not in cable_elems:
                errors.append(f"成桥态工况引用的单元 {c.elem} 不是索（或不存在）")
        # opt-in 键（优化 / 体系守卫 / 稳定路径 / 灵敏度…）的预检。
        # 构造器里 `_check_refs` 会 raise，但**界面层是在已存在的对象上改字段**，
        # 不会重建对象、也就不会重跑 validator —— 所以这里必须再走一遍，
        # 把同一条判据转成 errors 条目，否则界面永远看不到这些错。
        try:
            model._validate_cable_optin(
                model.cable_bridge, {n.id for n in model.nodes})
        except ValueError as exc:
            errors.append(str(exc))

    # ---------------------------------------------------------- 结构可解性
    # 完全没有约束 → 6 个刚体位移，K 奇异。这是最常见也最难看出的一类错。
    #
    # 这里只判"一条 boundary 都没有"。别再往里套 `any(b.k > 0 ...)`——
    # 进了这个分支，boundaries 一定是空的，那个判断恒为 False，纯属误导
    # （曾经真这么写过）。弹簧支承（k>0）与刚性约束在这个判断上等价：
    # 有一条就够，刚度不为零即可解。
    if not model.boundaries:
        errors.append("模型没有任何边界约束：刚度矩阵奇异（6 个刚体位移）")

    # ---------------------------------------------------------- 警告级
    used_nodes: set[int] = set()
    for e in model.elements:
        used_nodes.add(e.n1)
        used_nodes.add(e.n2)
    lonely = sorted(node_ids - used_nodes)
    if lonely:
        warnings.append(
            f"{len(lonely)} 个节点未被任何单元引用：{lonely[:8]}"
            + ("…" if len(lonely) > 8 else "")
            + "。内核会把它们的自由度硬约束住（塔顶因此变刚体）")

    seen_pairs: dict[tuple[int, int, int], int] = {}
    for e in model.elements:
        key = (min(e.n1, e.n2), max(e.n1, e.n2), e.etype)
        if key in seen_pairs:
            warnings.append(
                f"单元 {e.id} 与 {seen_pairs[key]} 连接同一对节点且类型相同（重复单元）")
        else:
            seen_pairs[key] = e.id

    seen_dof: dict[tuple[int, int], int] = {}
    for i, b in enumerate(model.boundaries):
        for d in range(b.dofs[0], b.dofs[1] + 1):
            key = (b.node, d)
            if key in seen_dof:
                warnings.append(
                    f"节点 {b.node} 的自由度 {d} 被重复约束（多条约束取其一，易生歧义）")
            seen_dof[key] = i

    for r in model.reals:
        if r.G > 0 and any(t.real == r.id and t.mat in mat_ids for t in model.etypes):
            mats = [m for m in model.materials
                    if any(t.real == r.id and t.mat == m.id for t in model.etypes)]
            for m in mats:
                nu = m.E / (2.0 * r.G) - 1.0
                if not (0.0 < nu < 0.5):
                    warnings.append(
                        f"实常数 {r.id} 的 G={r.G:g} 与材料 {m.id} 的 E={m.E:g} "
                        f"不自洽（反算泊松比 {nu:.3f}，超出 0~0.5）")

    return errors, warnings
