"""mct_io.py —— MIDAS Civil ``.mct`` 双向互导（导出 + 导入）。

为什么需要这个模块
------------------
``export_formats.py`` 里已经有 ``write_midas_file``，但它只做了半边，而且是
按「文件生成了」验收的。实测三个缺陷，都属于「打开不报错、结果不对」这一类：

1. **荷载一条都没写出去**。梁格的 141 条阶段荷载全丢，导出的 MIDAS 模型是
   「有刚度、有支座、零荷载」——求解得到全零位移，而文件完全合法。
   根因是代码只读 ``model.loads``，而三维内核的荷载**只挂在阶段上**
   （``solveModel3DStages`` 忽略 ``m.loads``，见 ``model_spec_3d`` 文档）。
2. **材料行错位**。MIDAS 的 ``*MATERIAL`` 头是 10 个字段
   ``iMAT, TYPE, MNAME, SPHEAT, HEATCO, PLAST, TUNIT, bMASS, DAMPRATIO, [DATA1]``，
   用户材料的 ``[DATA1]`` 再从 ``2, ELAST, POISN, THERMAL, DEN, MASS`` 接着写。
   旧代码把 ``2`` 放进了 PLAST 位、把 E 放进了 TUNIT 位——于是 E 变成「温度
   单位」、泊松比变成「是否用质量密度」。文件仍能读进去，E 取默认值。
3. **荷载工况段整个缺失**（``*STLDCASE`` / ``*USE-STLD`` / ``*CONLOAD``）。
   MIDAS 没有工况就等于没有荷载，即使 ``*CONLOAD`` 写了也不生效。

导入侧要小心的四件事（都是"合法但算错"）
------------------------------------------
1. **单位**。``*UNIT`` 可以是 ``N, MM`` / ``KN, M`` / ``KGF, CM``。坐标差 1000 倍
   的桥，几何一看就知道不对；但 ``I`` 差 1e12、``E`` 差 1e6，算出来的位移可能
   只差几倍，看着"像那么回事"。全部换算集中在本模块的 ``_UNITS`` 一处。
2. **重度和质量密度**。MIDAS 的 ``DEN`` 是**容重**（N/m³），``ModelSpec3D`` 存的是
   **质量密度**（kg/m³）。差一个 g，模态与自重全错。反算用文件里
   ``*STRUCTYPE`` 给的重力加速度，不是硬编码 9.8。
3. **截面来源**。``*SECTION`` 的 ``DBUSER``（截面库）只给「H 形、2 号、0.7 m」
   这类参数，拿不到 ``A / Iyy / Izz / Ixx``，必须查数据库。本程序不查库，
   所以这类截面**报错并跳过**，而不是猜一个——猜出来的刚度没人能发现。
4. **β 角**。MIDAS 梁单元第 7 个字段 ``ANGLE`` 是截面绕单元轴的转角。本程序的
   局部轴由全局 z 投影唯一确定，表示不了 β：β≠0 的单元，横向弯曲方向可能与
   MIDAS 不同。逐条告警，不静默。

映射表
------
    单元   BEAM→BEAM    TRUSS→TRUSS   TENSTR→CABLE
    惯矩   Iyy→IY       Izz→IZ        Ixx→J        （按「绕哪根轴」，同名）
    材料   ELAST→E      POISN→G=E/2(1+ν)            DEN/g→dens
    约束   "111100" → 自由度 1..4 的闭区间
    刚接   *RIGIDLINK ↔ *CE 主从刚体约束（含 θ×r 力臂；导入保留仅内存
           来源元数据，导出校验 CE/坐标仍一致后回写 *RIGIDLINK）
    释放   *FRAME-RLS → *RELEASE（局部 N/VY/VZ/T/MY/MZ 全释放）
    弹性   *ELASTICLINK GEN/RIGID ↔ SPRING / 等自由度 *CE；TENS/COMP 单向连接
           仅保留内存元数据并由 solver_3d 活动集迭代（导入保留来源，导出校验后
           按原类型/R_SD/组名/iLINK 回写；单位分平动/转动）
    弹簧   *SPRING LINEAR → *BOUNDARY K= 接地弹性支承（分平动/转动单位）
    刚域   *OFFSET ↔ 偏移端节点 + 刚体 *CE（导入保留仅内存来源，导出校验一致后
           还原原始节点/端点并回写 *OFFSET）
    质量   *NODALMASS → MASS 离散单元（平动 kg / 转动 kg·m²，随单位换算）
    阶段   *GROUP/*LOAD-GROUP/*STAGE → Stage3D（线性非时变子集：
           AELEM/DELEM、ABNDR/DBNDR、ALOAD/DLOAD；组合截面与时变控制
           等不可表达语义显式进入 losses）
    阶段写 多阶段线性非时变子集 → *GROUP/*BNDR-GROUP/*LOAD-GROUP/*STLDCASE/*STAGE
           （每阶段增量荷载组、AELEM/DELEM、ABNDR/DBNDR；不支持的特征回退静态汇总）
    回写   MASS → *NODALMASS；来源标记的 ELNK GEN/RIGID/TENS/COMP 按原行回写
           *ELASTICLINK，其余普通 SPRING 汇总为 GEN（离散单元不进 *ELEMENT；
           任意 CE 显式 warning）
    梁载   *BEAMLOAD UNILOAD ↔ ElemLoad3D / Stage3D.elem_loads
           （保留原生上下文以扣固端力；静态导出汇总为 *BEAMLOAD）
    钢束   *TDN-PROPERTY/*TDN-PROFILE（STRAIGHT、3D、共线 SPLINE）→ TendonDef；
           *TDN-PRESTRESS（两端相等 STRESS/FORCE）→ Stage3D.prestress 等效荷载
    钢束写 STRAIGHT POLYLINE TendonDef + 单阶段 Prestress3D ↔ *TDN-PROPERTY/
           *TDN-PROFILE/*TDN-PRESTRESS（无匹配腱材补 MCT 腱材；不支持项 warning）
    支座位移 *SPDISP ↔ Boundary3D.value（GCS；平动按长度单位、转动保持 rad）

与 ``export_formats`` 的分工：那边管「三种格式共用的字段搬运」，这边管
「MCT 特有的格式与语义」——``write_midas_file`` 现在只是一层转发。
"""

from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_BS_ROOT = _Path(__file__).resolve().parents[2]
if str(_BS_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_BS_ROOT))
del _sys, _Path, _BS_ROOT
import math
import os
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Iterable

from model_spec_3d import (Boundary3D, ElemLoad3D, Element3D, ElementTemp3D,
                           ElemTypeDef3D, Material3D, ModelSpec3D,
                           NodalLoad3D, Node3D, Prestress3D, RealConst3D,
                           Release3D, Stage3D, StageBoundary3D,
                           StageElemLoad3D, StageElemTemp3D, StageGravity3D,
                           validate_model_3d)
from tendon_geometry import TendonDef, TendonPoint3D

__all__ = [
    "GRAVITY", "MctImport", "write_mct", "write_mct_from_canonical",
    "read_mct", "read_mct_file", "read_mct_text",
    "align_vertical_axes", "vertical_beam_elements",
]

#: 默认重力加速度。写文件与读文件都用这一个，往返才严格可逆。
GRAVITY = 9.806

#: ``*UNIT`` 第一字段（力的单位）→ 牛。
_FORCE_TO_N = {"N": 1.0, "KN": 1e3, "KGF": 9.80665, "TONF": 9.80665e3,
               "LBF": 4.4482216153, "KIP": 4.4482216153e3}
#: ``*UNIT`` 第二字段（长度单位）→ 米。
_LEN_TO_M = {"MM": 1e-3, "CM": 1e-2, "M": 1.0, "IN": 0.0254, "FT": 0.3048}

#: MIDAS 单元类型 → ModelSpec3D 的 kind。其余（PLATE/SOLID/RIGID…）不支持。
_KIND_FROM_MIDAS = {"BEAM": "BEAM", "TRUSS": "TRUSS", "TENSTR": "CABLE"}
#: canonical 的 kind → MIDAS 单元类型。键是 ``to_canonical`` 的词表
#: （BEAM3D/TRUSS3D/CABLE3D），不是 ModelSpec3D 的 kind——两套词表混用会让
#: 索被写成梁：文件仍是合法 MCT，只是整座斜拉桥的索变成了可压可弯的梁。
_KIND_TO_MIDAS = {"BEAM3D": "BEAM", "TRUSS3D": "TRUSS", "CABLE3D": "TENSTR",
                  # 兼容直接传 ModelSpec3D 词表的情形
                  "BEAM": "BEAM", "BEAM7": "BEAM", "TRUSS": "TRUSS",
                  "CABLE": "TENSTR"}

#: ``*SECTION`` 的已知类型。遇到不认识的类型说明跳行跳错了，要停下。
_SEC_TYPES = {"VALUE", "DBUSER", "DB", "PSC", "SRC", "COMBINED", "TAPERED",
              "COMPOSITE-B", "COMPOSITE-T", "CONSTRUCT", "USER"}

#: 读到不需要搬运、也不值得告警的段。
_BENIGN = {
    "VERSION", "UNIT", "STRUCTYPE", "ENDDATA", "STLDCASE", "USE-STLD",
    "GROUP", "BNDR-GROUP", "LOAD-GROUP", "STAGE",
    "MATL-COLOR", "SECT-COLOR", "VIEW", "POST-SETTING",
    "NODE", "ELEMENT", "MATERIAL", "SECTION", "CONSTRAINT", "CONLOAD",
    "SELFWEIGHT", "SECT-PSCVALUE",
    # RIGIDLINK 由 _parse_rigidlinks 消费（→ *CE，几何力臂由节点坐标计算）。
    "RIGIDLINK",
    # FRAME-RLS 由 _parse_frame_releases 消费（→ *RELEASE，仅 BEAM 全释放）。
    "FRAME-RLS",
    # ELASTICLINK 由 _parse_elasticlinks 消费（→ SPRING / 刚性 CE）。
    "ELASTICLINK",
    # SPRING 点弹簧由 _parse_springs 消费（→ 弹性 *BOUNDARY）。
    "SPRING",
    # OFFSET 梁端刚域由 _parse_offsets 消费（→ 新端点节点 + 刚体 CE）。
    "OFFSET",
    # NODALMASS 节点质量由 _parse_nodal_masses 消费（→ MASS 离散单元）。
    "NODALMASS",
    # SYSTEMPER / ELTEMPER / THERGRAD 由温度荷载解析消费。
    "SYSTEMPER", "ELTEMPER", "THERGRAD",
    # BEAMLOAD 由 _parse_loads 消费（→ ElemLoad3D → 折算成等效节点力）。
    # 之前从 _LOSSY 移出后忘了登记在这里，导致 losses 里出现
    # 「未识别的段 *BEAMLOAD 已跳过」的**误报**：荷载其实已经进模型了，
    # 但告警会让人以为整段丢了。凡是 _parse_* 消费掉的段都必须列入本集合。
    "BEAMLOAD",
    # SPDISP 由 _parse_mct_spdisp 消费（→ Boundary3D.value）。
    "SPDISP",
    # TDN-PROPERTY / TDN-PROFILE / TDN-PRESTRESS 由 _parse_mct_tendons 消费。
    "TDN-PROPERTY", "TDN-PROFILE", "TDN-PRESTRESS",
}

#: 能识别但**搬不动**的段 → 一句话说清丢了什么。
_LOSSY = {
    "BEAMLOAD-COM": "梁单元组合荷载未还原",
    "STAGEANAL": "施工阶段分析设置未还原",
    "STAGE-CTRL": "施工阶段分析控制未还原；当前按线性、非时变阶段导入，"
                  "不还原几何非线性、徐变/收缩、龄期模量或阶段内增量步选项",
    "ANAL-CTRL": "一般分析迭代控制未还原（自动转动约束与非线性迭代参数不导入）",
    "CPOSECT4CS": "施工阶段组合截面形成未还原：各阶段沿用同一截面刚度，"
                  "不还原 Part 随阶段参与或退出组合截面",
    "MOVLOAD": "移动荷载（车道）未还原：本程序的车道需按 LANE_3D 重建",
    "MVLOAD": "移动荷载（车道）未还原：本程序的车道需按 LANE_3D 重建",
    "PRESTRESS": "预应力钢束未还原",
    "NODALELASTIC": "节点弹性支承未还原",
    "NDTEMPER": "节点温度荷载未还原（FEM 3D 只支持均匀/逐单元温度）",
    "BSTEMPER": "梁截面多点温度分布未还原（FEM 3D 仅支持上下缘线性梯度）",
    "TEMP": "温度荷载未还原",
    "TEMPERATURE": "温度荷载未还原",
    "STLDCASE-STAGE": "施工阶段荷载工况未还原",
    "LOCALAXIS": "节点局部坐标系未还原（NCS 边界、强制位移与结果方向可能不一致）",
}


def _num(v: Any) -> str:
    """MCT 数值：10 位有效数字，-0.0 洗成 0。"""
    try:
        x = float(v)
    except (TypeError, ValueError):
        return "0"
    if x == 0.0:
        return "0"
    if not math.isfinite(x):
        raise ValueError(f"数值非法（nan/inf）：{v!r}")
    return f"{x:.10g}"


def _f(tok: str, default: float = 0.0) -> float:
    """宽松解析一个数值字段（MCT 里空格/空字段很常见）。"""
    t = (tok or "").strip()
    if not t:
        return default
    try:
        return float(t)
    except ValueError:
        return default


# ================================================================ 导出
def write_mct(model: ModelSpec3D, path: str | os.PathLike[str], *,
              load_case: str = "DL", include_selfweight: bool = False,
              ) -> list[str]:
    """``ModelSpec3D`` → MIDAS ``.mct``。返回「导出成功但有损」的清单。

    ``include_selfweight`` 默认**关**：本程序的恒载是以节点力形式给的（桥面板
    荷载已换算到节点），若同时打开 ``*SELFWEIGHT`` 会**双计**恒载——这是
    最容易发生、又最难在结果里看出来的一类错。

    荷载汇总（阶段荷载求和）在 ``to_canonical`` 里做，三种格式共用一份；
    这里只管 MCT 特有的几件事：工况段、自重开关、以及"带不走的那些"。
    """
    # 唯一转换点（X20_接入约定.md 铁律 2）：本模块只消费 canonical dict，不自建。
    from export_formats import to_canonical          # 局部导入：避免环引用

    canonical, warns = to_canonical(model)
    warns = list(warns)

    # 车道荷载/影响线/成桥态工况在 MCT 里没有对应物（MIDAS 的移动荷载是
    # *MOVLOAD + 车道定义，格式与结构数据完全不同）。说清楚，不然用户会以为
    # 导出的模型能直接算活载。
    if model.lanes:
        warns.append(
            f"{len(model.lanes)} 条车道荷载（LANE_3D）未导出：MIDAS 的移动荷载"
            f"要另建车道 + *MOVLOAD，与本文件的结构数据不是同一类。"
            f"导出模型只能算恒载工况。")
    if model.influences:
        warns.append(f"{len(model.influences)} 个影响线自由度未导出")
    if model.cable_bridge is not None:
        warns.append(
            "成桥态工况（*CABLE_BRIDGE）未导出：MIDAS 里的索力初张拉要用"
            "*TENSION 或初拉力荷载，且需按施工阶段激活。本文件只给几何与截面。")
    if include_selfweight:
        warns.append("已按材料密度施加自重（*SELFWEIGHT）：若节点力里已含自重，"
                     "MIDAS 侧会双计。")
    return write_mct_from_canonical(
        canonical, path, load_case=load_case,
        include_selfweight=include_selfweight, warnings=warns)


def _mct_elem_ranges(elems: list[int]) -> str:
    """把连续单元号压成 MCT 的 aToB / 空格列表（列表内不带逗号）。"""
    runs: list[list[int]] = []
    for raw in elems:
        eid = int(raw)
        if eid <= 0:
            raise ValueError(f"单元号必须为正整数：{raw!r}")
        if runs and eid == runs[-1][1] + 1:
            runs[-1][1] = eid
        else:
            runs.append([eid, eid])
    return " ".join(str(a) if a == b else f"{a}to{b}" for a, b in runs)


def _mct_unique_name(base: str, reserved: set[str]) -> str:
    """在已占用工况/组名中找一个不冲突的 MCT 名称。"""
    if base not in reserved:
        return base
    i = 2
    while f"{base}{i}" in reserved:
        i += 1
    return f"{base}{i}"


def _mct_dof_no(raw: Any) -> int | None:
    """MCT/canonical 自由度（``UX..ROTZ`` 或 1..6）→ 数值；无法识别返回 None。"""
    dof_names = {"UX": 1, "UY": 2, "UZ": 3, "ROTX": 4, "ROTY": 5, "ROTZ": 6}
    if isinstance(raw, str):
        s = raw.strip().upper()
        if s in dof_names:
            return dof_names[s]
        if s.isdigit():
            return int(s)
        return None
    try:
        return int(raw)
    except (TypeError, ValueError):
        return None


def _mct_rigid_boundaries(
    canonical: dict[str, Any],
) -> tuple[list[tuple[int, str]], list[tuple[int, str, list[float]]], list[str]]:
    """把 canonical 刚性边界分成零位移 *CONSTRAINT 行与含位移的 *SPDISP 行。

    无强制位移时零位移行与旧写出顺序逐行一致，保证既有 MCT 零污染；含任意非零
    位移的节点把其全部刚性自由度写进一条 *SPDISP（0/非零同列），因为 Midas 对
    FLAG 置 1 的自由度自动形成支承，避免 *CONSTRAINT 与 *SPDISP 重复约束。
    """
    bcs = list(canonical.get("boundary_conditions") or [])
    warns: list[str] = []
    by_node: dict[int, dict[int, float]] = {}
    node_order: list[int] = []

    for idx, bc in enumerate(bcs, start=1):
        try:
            node = int(bc["node_id"])
            val = float(bc.get("value") or 0.0)
            raw_dofs = list(bc.get("dofs", []))
        except (KeyError, TypeError, ValueError):
            warns.append(f"边界条件条目 #{idx} 格式非法，未导出：{bc!r}")
            continue
        dofs = [n for n in (_mct_dof_no(d) for d in raw_dofs) if n is not None]
        if len(dofs) != len(raw_dofs):
            warns.append(
                f"边界条件节点 {node} 含无法识别的自由度 {raw_dofs!r}，"
                "仅导出可识别项")
        if not dofs:
            continue
        if not math.isfinite(val):
            warns.append(f"边界条件节点 {node} 的位移非有限，未导出")
            continue
        if node not in by_node:
            by_node[node] = {}
            node_order.append(node)
        for d in dofs:
            if not 1 <= d <= 6:
                warns.append(f"边界条件节点 {node} DOF{d} 越界，未导出")
                continue
            old = by_node[node].get(d)
            if old is not None and abs(old - val) > max(
                    1e-12, 1e-12 * max(abs(old), abs(val))):
                warns.append(
                    f"节点 {node} DOF{d} 重复约束值不同（{old:g} vs {val:g}），"
                    "仅保留首值")
                continue
            by_node[node][d] = val
    settle_nodes = {
        n for n, dm in by_node.items() if any(abs(v) > 0.0 for v in dm.values())
    }
    zero_lines: list[tuple[int, str]] = []
    for bc in bcs:
        try:
            node = int(bc["node_id"])
            raw_dofs = list(bc.get("dofs", []))
            dofs = [n for n in (_mct_dof_no(d) for d in raw_dofs) if n is not None]
            val = float(bc.get("value") or 0.0)
        except (KeyError, TypeError, ValueError):
            continue
        if node in settle_nodes or not math.isfinite(val):
            continue
        code = "".join("1" if d in dofs else "0" for d in range(1, 7))
        if "1" in code:
            zero_lines.append((node, code))
    spdisp_rows: list[tuple[int, str, list[float]]] = []
    for node in node_order:
        if node not in settle_nodes:
            continue
        dm = by_node[node]
        flag = "".join("1" if d in dm else "0" for d in range(1, 7))
        vals = [float(dm.get(d, 0.0)) for d in range(1, 7)]
        spdisp_rows.append((node, flag, vals))
    return zero_lines, spdisp_rows, warns


def _mct_stage_export(
    canonical: dict[str, Any],
    *,
    elem_kind: dict[int, str],
    has_temp: bool,
    has_spdisp: bool,
    has_prestress: bool,
    include_selfweight: bool,
    has_offsets: bool = False,
) -> tuple[dict[str, Any] | None, str | None]:
    """多阶段线性非时变模型 → Midas ``*STAGE`` 可表达子集。

    成功返回 ``(payload, None)``；多阶段模型含本子集不能表达的特征时返回
    ``(None, 原因)``，由调用方回退静态汇总并显式告警。单阶段模型返回
    ``(None, None)``，保持既有静态导出逐行不变（零污染）。
    """
    stages = list(canonical.get("stages") or [])
    if len(stages) < 2:
        return None, None
    if has_offsets:
        return None, "含 *OFFSET 梁端刚域"
    if include_selfweight:
        return None, "显式要求写入 *SELFWEIGHT"
    if has_temp:
        return None, "含温度荷载"
    if has_spdisp:
        return None, "含支座强制位移"
    if has_prestress:
        return None, "含钢束/预应力"

    for idx, st in enumerate(stages, start=1):
        if st.get("has_unloads"):
            return None, f"阶段 {idx} 含 *STAGE_UNLOAD"
        if st.get("has_gravity"):
            return None, f"阶段 {idx} 含阶段重力/自重"
        if st.get("has_temperature"):
            return None, f"阶段 {idx} 含阶段温度"
        if st.get("has_time"):
            return None, f"阶段 {idx} 含龄期/徐变/CE 覆盖"
        if st.get("added_boundaries"):
            return None, f"阶段 {idx} 含阶段新增支座"

    node_ids = {int(n["id"]) for n in canonical.get("nodes") or []}
    node_order: list[int] = []
    node_dofs: dict[int, set[int]] = {}
    for idx, bc in enumerate(canonical.get("boundary_conditions") or [], start=1):
        try:
            node = int(bc["node_id"])
            raw_dofs = list(bc.get("dofs") or [])
            val = float(bc.get("value") or 0.0)
        except (KeyError, TypeError, ValueError):
            return None, f"基础边界条目 #{idx} 格式非法"
        if node not in node_ids:
            return None, f"基础边界节点 {node} 不存在"
        if not math.isfinite(val) or abs(val) > 0.0:
            return None, f"基础边界节点 {node} 含非零位移"
        parsed = [_mct_dof_no(d) for d in raw_dofs]
        clean_dofs = [int(d) for d in parsed if d is not None]
        if not clean_dofs or len(clean_dofs) != len(parsed) or any(
                not 1 <= d <= 6 for d in clean_dofs):
            return None, f"基础边界节点 {node} 自由度无法写入 *CONSTRAINT"
        if node not in node_dofs:
            node_dofs[node] = set()
            node_order.append(node)
        node_dofs[node].update(clean_dofs)
    base_pairs = {(n, d) for n, ds in node_dofs.items() for d in ds}

    elem_nodes: dict[int, tuple[int, int]] = {}
    for e in canonical.get("elements") or []:
        try:
            eid = int(e["id"])
            n1, n2 = int(e["start_node"]), int(e["end_node"])
        except (KeyError, TypeError, ValueError):
            return None, "单元拓扑格式非法"
        if n1 not in node_ids or n2 not in node_ids:
            return None, f"单元 {eid} 端点不存在"
        elem_nodes[eid] = (n1, n2)
    if set(elem_nodes) != set(elem_kind):
        return None, "连续单元表与类型表不一致"

    active: set[int] = set()
    active_sets: list[set[int]] = []
    stage_act_deact: list[tuple[list[int], list[int]]] = []
    deactivated_ever: set[int] = set()
    prev_active_nodes: set[int] = set()
    inactive_nodes: set[int] = set()
    for idx, st in enumerate(stages, start=1):
        act_in = {int(v) for v in st.get("activate") or []}
        deact_in = {int(v) for v in st.get("deactivate") or []}
        bad = sorted((act_in | deact_in) - set(elem_nodes))
        if bad:
            return None, f"阶段 {idx} 激活/钝化引用了非连续或不存在单元 {bad[:6]}"
        new_active = (active | act_in) - deact_in
        act_now = sorted(new_active - active)
        deact_now = sorted(active - new_active)
        reactivated = sorted(set(act_now) & deactivated_ever)
        if reactivated:
            return None, f"阶段 {idx} 重新激活已钝化单元 {reactivated[:6]}"
        deactivated_ever.update(deact_now)
        nodes_now = {n for eid in new_active for n in elem_nodes[eid]}
        inactive_nodes.update(prev_active_nodes - nodes_now)
        back_nodes = sorted(nodes_now & inactive_nodes)
        if back_nodes:
            return None, f"阶段 {idx} 重新接入已退出节点 {back_nodes[:6]}"
        prev_active_nodes = nodes_now
        stage_act_deact.append((act_now, deact_now))
        active_sets.append(set(new_active))
        active = new_active
    if not active:
        return None, "末阶段没有激活单元"

    removed_sets: list[set[tuple[int, int]]] = []
    any_removed = False
    for idx, st in enumerate(stages, start=1):
        rem: set[tuple[int, int]] = set()
        for b in st.get("removed_boundaries") or []:
            try:
                node = int(b["node"])
                dof_range = list(b["dofs"])
                a, c = int(dof_range[0]), int(dof_range[1])
                val = float(b.get("value") or 0.0)
            except (KeyError, TypeError, ValueError, IndexError):
                return None, f"阶段 {idx} 解除约束格式非法"
            if not math.isfinite(val) or abs(val) > 0.0:
                return None, f"阶段 {idx} 解除约束带非零位移"
            if a > c:
                return None, f"阶段 {idx} 解除约束自由度区间非法"
            for d in range(a, c + 1):
                pair = (node, d)
                if pair not in base_pairs:
                    return None, f"阶段 {idx} 解除 N{node}/DOF{d} 不在刚性基础约束"
                if pair in rem:
                    return None, f"阶段 {idx} 重复解除 N{node}/DOF{d}"
                rem.add(pair)
        removed_sets.append(rem)
        any_removed = any_removed or bool(rem)

    stage_load_rows: list[dict[str, Any]] = []
    for idx, st in enumerate(stages):
        active_elems = active_sets[idx]
        active_nodes = {n for eid in active_elems for n in elem_nodes[eid]}
        node_comp: dict[int, list[float]] = {}
        for ld in st.get("loads") or []:
            try:
                node = int(ld["node"])
                dof = int(ld["dof"])
                val = float(ld["value"])
            except (KeyError, TypeError, ValueError):
                return None, f"阶段 {idx + 1} 节点荷载格式非法"
            if not math.isfinite(val):
                return None, f"阶段 {idx + 1} 节点荷载非有限"
            if not 1 <= dof <= 6:
                return None, f"阶段 {idx + 1} 节点荷载 DOF{dof} 无法写入 *CONLOAD"
            if node not in node_ids:
                return None, f"阶段 {idx + 1} 节点荷载引用不存在节点 {node}"
            if node not in active_nodes:
                return None, f"阶段 {idx + 1} 节点荷载引用本阶段未接入结构节点 {node}"
            arr = node_comp.setdefault(node, [0.0] * 6)
            arr[dof - 1] += val
        node_rows = [
            (n, vals) for n, vals in sorted(node_comp.items())
            if any(abs(v) > 0.0 for v in vals)
        ]
        elem_acc: dict[tuple[int, str], tuple[float, float]] = {}
        for el in st.get("elem_loads") or []:
            direction = str(el.get("dir", "")).strip().upper()
            if direction not in ("GX", "GY", "GZ", "LX", "LY", "LZ"):
                return None, f"阶段 {idx + 1} 单元分布荷载方向非法"
            try:
                q1, q2 = float(el["q1"]), float(el["q2"])
                eids = [int(e) for e in el["elems"]]
            except (KeyError, TypeError, ValueError):
                return None, f"阶段 {idx + 1} 单元分布荷载格式非法"
            if not eids or len(set(eids)) != len(eids):
                return None, f"阶段 {idx + 1} 单元分布荷载单元列表为空或重复"
            if not (math.isfinite(q1) and math.isfinite(q2)):
                return None, f"阶段 {idx + 1} 单元分布荷载非有限"
            for eid in eids:
                if eid not in elem_nodes:
                    return None, f"阶段 {idx + 1} 单元分布荷载引用不存在单元 {eid}"
                if elem_kind.get(eid) != "BEAM3D":
                    return None, f"阶段 {idx + 1} 单元分布荷载只能写 BEAM（单元 {eid}）"
                if eid not in active_elems:
                    return None, f"阶段 {idx + 1} 单元分布荷载指向本阶段未激活单元 {eid}"
                old = elem_acc.get((eid, direction), (0.0, 0.0))
                elem_acc[(eid, direction)] = (old[0] + q1, old[1] + q2)
        grouped: dict[tuple[str, float, float], list[int]] = {}
        for (eid, direction), (q1, q2) in sorted(elem_acc.items()):
            if q1 == 0.0 and q2 == 0.0:
                continue
            grouped.setdefault((direction, q1, q2), []).append(eid)
        beam_rows = [
            (eids, direction, q1, q2)
            for (direction, q1, q2), eids in sorted(
                grouped.items(),
                key=lambda kv: (min(kv[1]), kv[0][0], kv[0][1], kv[0][2]))
        ]
        stage_load_rows.append({"cloads": node_rows, "beam_loads": beam_rows})

    groups: list[tuple[str, list[int], list[int]]] = []
    stage_aelem: list[str] = []
    stage_delem: list[str] = []
    for idx, (act_now, deact_now) in enumerate(stage_act_deact, start=1):
        ae = ""
        if act_now:
            ae = f"AE{idx}"
            nodes = sorted({n for eid in act_now for n in elem_nodes[eid]})
            groups.append((ae, nodes, act_now))
        stage_aelem.append(ae)
        de = ""
        if deact_now:
            de = f"DE{idx}"
            nodes = sorted({n for eid in deact_now for n in elem_nodes[eid]})
            groups.append((de, nodes, deact_now))
        stage_delem.append(de)

    all_mask = (1 << len(stages)) - 1
    bndr_groups: list[str] = []
    group_masks: dict[str, int] = {}
    constraint_lines: list[tuple[int, str, str]] = []
    for node in node_order:
        dofs = sorted(node_dofs[node])
        code = "".join("1" if d in node_dofs[node] else "0"
                       for d in range(1, 7))
        if not any_removed:
            constraint_lines.append((node, code, ""))
            continue
        masks = {
            sum(1 << i for i in range(len(stages))
                if (node, d) not in removed_sets[i])
            for d in dofs
        }
        if len(masks) != 1:
            return None, f"节点 {node} 的不同约束自由度阶段启停不同"
        mask = next(iter(masks))
        if mask == all_mask:
            grp = ""
        else:
            grp = f"BG{len(bndr_groups) + 1}"
            bndr_groups.append(grp)
            group_masks[grp] = mask
        constraint_lines.append((node, code, grp))

    load_cases: list[dict[str, Any]] = []
    stage_aload: list[str] = []
    for idx, rows in enumerate(stage_load_rows, start=1):
        if rows["cloads"] or rows["beam_loads"]:
            name = f"S{idx}_L"
            load_cases.append({"name": name, **rows})
            stage_aload.append(name)
        else:
            stage_aload.append("")

    stage_blocks: list[dict[str, Any]] = []
    prev_groups: set[str] = set()
    for idx in range(len(stages)):
        mask = 1 << idx
        active_groups = {g for g, m in group_masks.items() if m & mask}
        abndr = sorted(active_groups - prev_groups)
        dbndr = sorted(prev_groups - active_groups)
        prev_groups = active_groups
        stage_blocks.append({
            "name": f"CS{idx + 1}",
            "aelem": stage_aelem[idx],
            "delem": stage_delem[idx],
            "abndr": abndr,
            "dbndr": dbndr,
            "aload": [stage_aload[idx]] if stage_aload[idx] else [],
        })

    return {
        "groups": groups,
        "bndr_groups": bndr_groups,
        "constraints": constraint_lines,
        "load_cases": load_cases,
        "stages": stage_blocks,
    }, None


def _mct_tendon_straight_export(
    td: dict[str, Any], ps: dict[str, Any],
    node_by_id: dict[int, dict[str, Any]],
    elem_by_id: dict[int, dict[str, Any]],
    ets: dict[int, dict[str, Any]],
) -> tuple[dict[str, Any] | None, str]:
    """校验一条可导出的直线 TendonDef/Prestress3D 配对。

    返回 (规范化条目, "") 或 (None, 拒绝原因)。只接受 x 严格递增、横桥向 y
    恒定、控制点共线且逐节点 PROFILE 与直线一致的束，绝不将曲线拍成直线。
    """
    try:
        name = str(td.get("id", "") or "").strip()
    except Exception:  # noqa: BLE001
        return None, "钢束 id 无法读取"
    if not name:
        return None, "钢束 id 为空"
    if any(ch in name for ch in (",", ";", "\r", "\n")):
        return None, "钢束 id 含 MCT 分隔符或换行"
    if str(td.get("profile", "")).upper() != "POLYLINE":
        return None, f"profile={td.get('profile')!r}，当前只导出 POLYLINE 直线束"
    raw_pts = td.get("points") or []
    if not isinstance(raw_pts, list) or len(raw_pts) < 2:
        return None, "TendonDef 控制点少于 2 个"
    pts: list[tuple[float, float, float]] = []
    for i, p in enumerate(raw_pts, start=1):
        if not isinstance(p, dict):
            return None, f"控制点 {i} 格式非法"
        try:
            x, y, z = float(p["x"]), float(p["y"]), float(p["z"])
        except (KeyError, TypeError, ValueError):
            return None, f"控制点 {i} 坐标非法"
        if not all(math.isfinite(v) for v in (x, y, z)):
            return None, f"控制点 {i} 坐标非有限"
        pts.append((x, y, z))
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    zs = [p[2] for p in pts]
    if any(b <= a + 1e-12 for a, b in zip(xs, xs[1:])):
        return None, "控制点 x 非严格递增"
    x0, x1 = xs[0], xs[-1]
    z0, z1 = zs[0], zs[-1]
    y0 = ys[0]
    ytol = max(1e-6, 1e-6 * max(1.0, abs(y0), max(abs(v) for v in ys)))
    if max(abs(v - y0) for v in ys) > ytol:
        return None, "控制点横桥向 y 不恒定"
    ztol = max(1e-6, 1e-6 * max(1.0, x1 - x0))
    for x, z in zip(xs[1:-1], zs[1:-1]):
        z_line = z0 + (z1 - z0) * (x - x0) / (x1 - x0)
        if abs(z - z_line) > ztol:
            return None, "控制点非共线，当前只导出直线束"
    try:
        tx0 = float(td.get("x0", x0))
        tx1 = float(td.get("x1", x1))
        ty0 = float(td.get("y", y0))
        tz0 = float(td.get("z0", z0))
        tz1 = float(td.get("z1", z1))
    except (TypeError, ValueError):
        return None, "TendonDef 几何字段非法"
    xtol = max(1e-6, 1e-6 * max(1.0, abs(x0), abs(x1)))
    if (abs(tx0 - x0) > xtol or abs(tx1 - x1) > xtol
            or abs(ty0 - y0) > ytol
            or abs(tz0 - z0) > ztol or abs(tz1 - z1) > ztol):
        return None, "TendonDef x0/x1/y/z0/z1 与控制点不一致"

    elems_raw = ps.get("elems") or []
    if not isinstance(elems_raw, list) or not elems_raw:
        return None, "Prestress3D 缺少 elems"
    try:
        elems = [int(v) for v in elems_raw]
    except (TypeError, ValueError):
        return None, "Prestress3D.elems 非整数列表"
    if len(set(elems)) != len(elems):
        return None, "Prestress3D.elems 含重复单元"
    es: list[dict[str, Any]] = []
    for eid in elems:
        e = elem_by_id.get(eid)
        if e is None:
            return None, f"单元 {eid} 不存在"
        et = ets.get(int(e.get("element_type_id", 0) or 0))
        if et is None or str(et.get("kind", "")).upper() != "BEAM3D":
            return None, f"单元 {eid} 不是 BEAM3D"
        es.append(e)
    try:
        n0 = int(es[0].get("start_node", 0))
        n1 = int(es[0].get("end_node", 0))
    except (TypeError, ValueError):
        return None, "首单元节点非法"
    if n0 == n1:
        return None, "首单元两端节点相同"
    if len(es) >= 2:
        n2 = int(es[1].get("start_node", 0))
        n3 = int(es[1].get("end_node", 0))
        if n1 in (n2, n3):
            pass
        elif n0 in (n2, n3):
            n0, n1 = n1, n0
        else:
            return None, "ELEM 链不连续或首单元方向不明"
    chain = [n0, n1]
    used = {n0, n1}
    for e in es[1:]:
        a = int(e.get("start_node", 0))
        b = int(e.get("end_node", 0))
        prev = chain[-1]
        if a == prev:
            nxt = b
        elif b == prev:
            nxt = a
        else:
            return None, "ELEM 链不连续"
        if nxt in used:
            return None, "ELEM 链形成闭环或重复节点"
        chain.append(nxt)
        used.add(nxt)
    if len(chain) != len(elems) + 1:
        return None, "ELEM 链节点数与单元数不匹配"
    chain_nodes: list[dict[str, Any]] = []
    for nid in chain:
        nd = node_by_id.get(nid)
        if nd is None:
            return None, f"梁链节点 {nid} 不存在"
        try:
            float(nd["x"]), float(nd["y"]), float(nd["z"])
        except (KeyError, TypeError, ValueError):
            return None, f"梁链节点 {nid} 坐标非法"
        chain_nodes.append(nd)
    csx = [float(n["x"]) for n in chain_nodes]
    if any(b <= a + 1e-12 for a, b in zip(csx, csx[1:])):
        return None, "梁链节点 x 非严格递增"
    if abs(csx[0] - x0) > xtol or abs(csx[-1] - x1) > xtol:
        return None, "TendonDef x0/x1 与 ELEM 链端点不一致"
    for nd in chain_nodes:
        ny = float(nd["y"])
        if abs(ny - y0) > max(1e-6, 1e-6 * max(1.0, abs(ny), abs(y0))):
            return None, "钢束 y 与梁节点 y 不一致"
    expected: list[float] = []
    for nd in chain_nodes:
        xx = float(nd["x"])
        zt = z0 + (z1 - z0) * (xx - x0) / (x1 - x0)
        expected.append(zt - float(nd["z"]))
    prof_raw = ps.get("profile") or []
    if not isinstance(prof_raw, list) or not prof_raw:
        return None, "缺逐节点 PROFILE（当前导出只支持 PROFILE 直线束）"
    try:
        prof = [float(v) for v in prof_raw]
    except (TypeError, ValueError):
        return None, "PROFILE 含非数值"
    if len(prof) != len(chain):
        return None, f"PROFILE 点数 {len(prof)} 与 ELEM 链节点数 {len(chain)} 不一致"
    if any(not math.isfinite(v) for v in prof):
        return None, "PROFILE 含非有限值"
    for i, (got, want) in enumerate(zip(prof, expected)):
        if abs(got - want) > max(1e-6, 1e-6 * max(1.0, abs(got), abs(want))):
            return None, f"PROFILE[{i}] 与 TendonDef 直线不一致"

    try:
        P = float(ps.get("P", 0) or 0)
        tdP = float(td.get("P", 0) or 0)
        ps_e = float(ps.get("e", 0) or 0)
        ps_s = float(ps.get("s", 0) or 0)
        ps_loss = float(ps.get("loss", 1.0) if ps.get("loss") is not None else 1.0)
        td_loss = float(td.get("loss", 1.0) if td.get("loss") is not None else 1.0)
        ps_lref = int(ps.get("loss_ref", 0) or 0)
        td_lref = int(td.get("loss_ref", 0) or 0)
        Ap = float(td.get("Ap", 0) or 0)
        psAp = float(ps.get("Ap", 0) or 0)
        fpk = float(td.get("fpk", 0) or 0)
        psFpk = float(ps.get("fpk", 0) or 0)
        Ep = float(td.get("Ep", 0) or 0)
    except (TypeError, ValueError):
        return None, "张拉力/面积/材料参数非法"
    if not (math.isfinite(P) and P > 0 and math.isfinite(tdP) and tdP > 0):
        return None, "张拉力 P 非正或非有限"
    if abs(P - tdP) > 1e-8 * max(1.0, abs(P), abs(tdP)):
        return None, f"Prestress3D.P={P:g} 与 TendonDef.P={tdP:g} 不一致"
    if ps_e != 0.0 or ps_s != 0.0:
        return None, "Prestress3D 使用 E/S 而非逐节点 PROFILE"
    if ps_lref > 0 or td_lref > 0:
        return None, "含 LOSSREF 分项损失，不能等价为 MCT 恒定张拉"
    if abs(ps_loss - 1.0) > 1e-12 or abs(td_loss - 1.0) > 1e-12:
        return None, f"含总损失系数 loss={ps_loss:g}/{td_loss:g}，不静默改写控制张拉力"
    if not math.isfinite(Ap) or Ap <= 0:
        return None, "TendonDef 缺少正面积 Ap"
    if psAp > 0 and abs(psAp - Ap) > 1e-9 * max(1.0, abs(psAp), abs(Ap)):
        return None, "Prestress3D.Ap 与 TendonDef.Ap 不一致"
    if not math.isfinite(fpk) or fpk < 0:
        return None, "fpk 非法"
    if psFpk > 0 and abs(psFpk - fpk) > 1e-9 * max(1.0, abs(psFpk), abs(fpk)):
        return None, "Prestress3D.fpk 与 TendonDef.fpk 不一致"
    if not math.isfinite(Ep) or Ep <= 0:
        return None, "TendonDef.Ep 非正"
    return {
        "name": name, "P": P, "Ap": Ap, "Ep": Ep, "fpk": fpk,
        "elems": elems, "points": pts,
    }, ""


def _mct_tendon_export(
    canonical: dict[str, Any], nodes: list[dict[str, Any]],
    elems: list[dict[str, Any]], ets: dict[int, dict[str, Any]],
    materials: list[dict[str, Any]], reserved_cases: set[str],
    reserved_groups: set[str],
) -> dict[str, Any]:
    """从 canonical 的 tendons/prestress 生成 MCT 钢束段与新增腱材列表。"""
    loads = canonical.get("loads") or {}
    tdefs = list(canonical.get("tendons") or [])
    pentries = list(loads.get("prestress") or [])
    warns: list[str] = []
    empty = {
        "materials": list(materials), "properties": [], "profiles": [],
        "prestress": [], "warnings": warns, "case": "", "group": "",
    }
    if not tdefs and not pentries:
        return empty
    if not pentries:
        warns.append(
            f"模型含 {len(tdefs)} 条钢束几何（TendonDef）但没有阶段预应力束，"
            "未导出 *TDN-*（避免把辅助几何误作已张拉钢束）")
        return empty
    if not tdefs:
        warns.append(
            f"模型含 {len(pentries)} 条阶段预应力束但没有 TendonDef 线形/属性，"
            "无法写 *TDN-PROPERTY/*TDN-PROFILE，未导出钢束")
        return empty
    ctx = canonical.get("prestress_context") or {}
    lifecycle = list(ctx.get("lifecycle_stage_ids") or [])
    if lifecycle:
        warns.append(
            "模型含阶段预应力放张/重新激活生命周期，当前 MCT 导出只支持恒定张拉，"
            "未导出钢束")
        return empty
    stage_count = ctx.get("stage_count")
    if stage_count is None:
        stage_count = len({int(p.get("stage", 0) or 0)
                           for p in pentries if isinstance(p, dict)})
    try:
        stage_count = int(stage_count)
    except (TypeError, ValueError):
        stage_count = 0
    if stage_count > 1:
        warns.append(
            f"模型含 {stage_count} 个施工阶段，当前 MCT 钢束导出只支持单阶段恒定静拉，"
            "未导出钢束")
        return empty

    node_by_id = {int(n["id"]): n for n in nodes}
    elem_by_id = {int(e["id"]): e for e in elems}
    tendon_by_key: dict[tuple[int, int], dict[str, Any]] = {}
    tendon_by_id: dict[str, dict[str, Any]] = {}
    for idx, td in enumerate(tdefs, start=1):
        if not isinstance(td, dict):
            warns.append(f"TendonDef 条目 #{idx} 格式非法，未导出")
            continue
        name = str(td.get("id", "") or "").strip()
        try:
            st = int(td.get("stage", 0) or 0)
            od = int(td.get("ordinal", 0) or 0)
        except (TypeError, ValueError):
            st = od = 0
        if not name or st <= 0 or od <= 0:
            continue
        key = (st, od)
        if key in tendon_by_key or name in tendon_by_id:
            warns.append(f"TendonDef {name} 的 id 或 (stage,ordinal) 重复，仅保留首条")
            continue
        tendon_by_key[key] = td
        tendon_by_id[name] = td

    mats_export = [dict(m) for m in materials]
    next_mat_id = max((int(m.get("id", 0)) for m in mats_export), default=0) + 1

    def resolve_material(ep: float) -> int:
        nonlocal next_mat_id
        for m in mats_export:
            try:
                m_e = float(m.get("elastic_modulus", 0))
            except (TypeError, ValueError):
                continue
            if (math.isfinite(m_e)
                    and abs(m_e - ep) <= max(1e-6, 1e-9 * max(abs(m_e), abs(ep)))):
                return int(m["id"])
        mid = next_mat_id
        next_mat_id += 1
        mats_export.append({
            "id": mid, "name": f"TDNMAT{mid}", "elastic_modulus": ep,
            "poisson_ratio": 0.3, "thermal_expansion": 1.2e-5,
            "density": 7850.0,
        })
        warns.append(
            f"MCT 钢束导出：canonical 无 E={ep:g} Pa 腱材，已添加只被"
            f" *TDN-PROPERTY 引用的 MCT 材料 {mid}")
        return mid

    props: list[dict[str, Any]] = []
    prop_by_key: dict[tuple[int, float, float], str] = {}
    profiles: list[dict[str, Any]] = []
    rows: list[dict[str, Any]] = []
    exported_names: set[str] = set()
    referenced_td_ids: set[str] = set()
    zero_fpk: set[str] = set()
    for idx, ps in enumerate(pentries, start=1):
        if not isinstance(ps, dict):
            warns.append(f"阶段预应力条目 #{idx} 格式非法，未导出")
            continue
        try:
            st = int(ps.get("stage", 0) or 0)
            od = int(ps.get("ordinal", 0) or 0)
        except (TypeError, ValueError):
            warns.append(f"阶段预应力条目 #{idx} 的 stage/ordinal 非法，未导出")
            continue
        td = tendon_by_key.get((st, od))
        if td is None:
            warns.append(
                f"阶段 {st} 束 {od} 找不到匹配的 TendonDef（stage/ordinal），未导出")
            continue
        td_id = str(td.get("id", "") or "").strip()
        referenced_td_ids.add(td_id)
        norm, reason = _mct_tendon_straight_export(
            td, ps, node_by_id, elem_by_id, ets)
        if norm is None:
            warns.append(
                f"钢束 {td_id or '?'}（阶段 {st} 束 {od}）：{reason}，未导出")
            continue
        if norm["name"] in exported_names:
            warns.append(f"钢束 {norm['name']} 重名，仅首条导出")
            continue
        mat_id = resolve_material(norm["Ep"])
        pkey = (mat_id, round(norm["Ap"], 15), round(norm["fpk"], 6))
        pname = prop_by_key.get(pkey)
        if pname is None:
            pname = f"TDNPROP{len(props) + 1}"
            prop_by_key[pkey] = pname
            props.append({
                "name": pname, "mat": mat_id, "area": norm["Ap"],
                "fpk": norm["fpk"],
            })
            if norm["fpk"] <= 0.0:
                zero_fpk.add(pname)
        profiles.append({
            "name": norm["name"], "prop": pname, "elems": norm["elems"],
            "points": norm["points"],
        })
        rows.append({
            "name": norm["name"], "mode": "FORCE", "jacking": "BOTH",
            "value": norm["P"], "igrouting": 1, "group": "",
        })
        exported_names.add(norm["name"])

    unused = [
        str(t.get("id", "")) for t in tdefs
        if isinstance(t, dict) and str(t.get("id", "")) not in referenced_td_ids
    ]
    if unused:
        sample = "、".join(unused[:6]) + ("…" if len(unused) > 6 else "")
        warns.append(
            f"模型另有 {len(unused)} 条 TendonDef 未对应任何阶段预应力束"
            f"（{sample}），未导出")
    if zero_fpk:
        warns.append(
            "MCT 钢束属性 " + "、".join(sorted(zero_fpk))
            + " 的 fpk=0（US/FPK 写 0）；回读 PSC 表时按缺省口径提示")
    if not rows:
        empty["warnings"] = warns
        return empty
    ps_case = _mct_unique_name("PS", reserved_cases)
    ps_group = _mct_unique_name("PSG", reserved_groups)
    for row in rows:
        row["group"] = ps_group
    warns.append(
        f"钢束预应力已写入荷载工况 {ps_case} / 荷载组 {ps_group}"
        f"（{len(rows)} 束，*TDN-PRESTRESS FORCE/JACKING=BOTH；"
        "属性 TYPE=INTERNAL/LT=POST、FF/WF/ASB/ASE/RC=0）")
    return {
        "materials": sorted(mats_export, key=lambda m: int(m.get("id", 0))),
        "properties": props, "profiles": profiles, "prestress": rows,
        "warnings": warns, "case": ps_case, "group": ps_group,
    }


def write_mct_from_canonical(canonical: dict[str, Any],
                             path: str | os.PathLike[str], *,
                             load_case: str = "DL",
                             include_selfweight: bool = False,
                             warnings: Iterable[str] = ()) -> list[str]:
    """canonical dict → MCT 文本。``export_formats.write_midas_file`` 走这里。"""
    warns = list(warnings)
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)

    mats = canonical["materials"]
    secs = canonical["real_constants"]
    nodes = canonical["nodes"]
    elems = canonical["elements"]
    ets = {t["id"]: t for t in canonical["element_types"]}
    node_ids = {int(n["id"]) for n in nodes}
    cl = canonical["loads"]["cloads"]
    elem_loads_in = canonical["loads"].get("element_loads") or []
    elem_kind = {
        int(e["id"]): str(ets.get(e.get("element_type_id"), {}).get("kind", ""))
        for e in elems
    }
    beam_loads: list[tuple[int, str, float, float]] = []
    for idx, el in enumerate(elem_loads_in, start=1):
        try:
            eid = int(el["elem"])
            direction = str(el["dir"]).strip().upper()
            q1, q2 = float(el["q1"]), float(el["q2"])
        except (KeyError, TypeError, ValueError) as exc:
            warns.append(f"单元分布荷载条目 #{idx} 格式非法，未导出：{el!r}（{exc}）")
            continue
        if eid not in elem_kind:
            warns.append(f"单元分布荷载条目 #{idx} 引用了不存在的单元 {eid}，未导出")
            continue
        if elem_kind[eid] != "BEAM3D":
            warns.append(
                f"单元分布荷载条目 #{idx} 指向 {elem_kind[eid] or '未知类型'} 单元 {eid}："
                "Midas *BEAMLOAD 仅导出 BEAM 单元，未导出")
            continue
        if direction not in ("GX", "GY", "GZ", "LX", "LY", "LZ"):
            warns.append(f"单元分布荷载条目 #{idx} 方向 {direction!r} 非法，未导出")
            continue
        if not math.isfinite(q1) or not math.isfinite(q2):
            warns.append(f"单元分布荷载条目 #{idx} q1/q2 非有限，未导出：{q1}, {q2}")
            continue
        if q1 == 0.0 and q2 == 0.0:
            continue
        beam_loads.append((eid, direction, q1, q2))

    uniform_global: float | None = None
    raw_uniform = canonical["loads"].get("uniform_temperature")
    if raw_uniform is not None:
        try:
            v = float(raw_uniform)
            if math.isfinite(v):
                uniform_global = v
            else:
                warns.append(f"均匀温度 {raw_uniform!r} 非有限，未导出")
        except (TypeError, ValueError):
            warns.append(f"均匀温度 {raw_uniform!r} 非法，未导出")

    elem_uniform: dict[int, float] = {}
    grad_by_elem: dict[int, tuple[float, float]] = {}
    for idx, t in enumerate(canonical["loads"].get("element_temperatures") or [],
                            start=1):
        try:
            eid = int(t["elem"])
            kind = str(t["kind"]).strip().upper()
            dt = float(t["dT"])
            h = float(t.get("h", 0.0))
        except (KeyError, TypeError, ValueError) as exc:
            warns.append(f"单元温度条目 #{idx} 格式非法，未导出：{t!r}（{exc}）")
            continue
        if eid not in elem_kind:
            warns.append(f"单元温度条目 #{idx} 引用了不存在的单元 {eid}，未导出")
            continue
        if kind not in ("UNIFORM", "GRADIENT"):
            warns.append(f"单元温度条目 #{idx} kind={kind!r} 非法，未导出")
            continue
        if not math.isfinite(dt) or not math.isfinite(h):
            warns.append(f"单元温度条目 #{idx} dT/h 非有限，未导出")
            continue
        if kind == "UNIFORM":
            if elem_kind[eid] not in ("BEAM3D", "TRUSS3D", "CABLE3D"):
                warns.append(f"单元 {eid}（{elem_kind[eid]}）不支持 *ELTEMPER，未导出")
                continue
            elem_uniform[eid] = elem_uniform.get(eid, 0.0) + dt
        else:
            if elem_kind[eid] != "BEAM3D":
                warns.append(
                    f"单元 {eid}（{elem_kind[eid]}）不是 BEAM，梯度温度未导出")
                continue
            if h <= 0.0:
                warns.append(
                    f"单元 {eid} 梯度温度缺少梁高 H（*R H= / *EN H=），未导出 *THERGRAD")
                continue
            if eid in grad_by_elem:
                old_dt, old_h = grad_by_elem[eid]
                if abs(old_h - h) > 1e-9 * max(1.0, abs(old_h), abs(h)):
                    warns.append(
                        f"单元 {eid} 多条梯度温度梁高不一致（{old_h:g} vs {h:g}），"
                        "仅导出首条")
                    continue
                grad_by_elem[eid] = (old_dt + dt, old_h)
            else:
                grad_by_elem[eid] = (dt, h)

    emit_systemper = False
    eltemper_lines: list[tuple[int, float]] = []
    if elem_uniform:
        base = uniform_global if uniform_global is not None else 0.0
        for eid in sorted(elem_kind):
            if elem_kind[eid] not in ("BEAM3D", "TRUSS3D", "CABLE3D"):
                continue
            total = base + elem_uniform.get(eid, 0.0)
            if total != 0.0:
                eltemper_lines.append((eid, total))
    elif uniform_global is not None:
        emit_systemper = True
    thergrad_lines = [
        (eid, dt, h) for eid, (dt, h) in sorted(grad_by_elem.items())
        if dt != 0.0
    ]
    has_temp = emit_systemper or bool(eltemper_lines) or bool(thergrad_lines)
    temp_case = "TEMP" if load_case != "TEMP" else "TEMP_T"
    zero_constraint_lines, spdisp_rows, w_bc_mct = _mct_rigid_boundaries(
        canonical)
    warns.extend(w_bc_mct)
    has_spdisp = bool(spdisp_rows)
    has_static = bool(cl or beam_loads or include_selfweight or has_spdisp)
    reserved_cases: set[str] = set()
    if has_static:
        reserved_cases.add(load_case)
    if has_temp:
        reserved_cases.add(temp_case)
    reserved_groups: set[str] = set()
    if beam_loads:
        reserved_groups.add(load_case)
    if has_temp:
        reserved_groups.add(temp_case)
    tdn_export = _mct_tendon_export(
        canonical, nodes, elems, ets, mats, reserved_cases, reserved_groups)
    mats_for_mct = tdn_export["materials"]
    tdn_props = tdn_export["properties"]
    tdn_profiles = tdn_export["profiles"]
    tdn_rows = tdn_export["prestress"]
    has_tdn = bool(tdn_rows)
    ps_case = tdn_export["case"]
    ps_group = tdn_export["group"]
    warns.extend(tdn_export["warnings"])

    elem_by_id = {int(e["id"]): e for e in elems}
    offset_rows: list[dict[str, Any]] = []
    drop_nodes: set[int] = set()
    elem_revert: dict[int, tuple[int, int]] = {}
    seen_off_eids: set[int] = set()
    for idx, off in enumerate(canonical.get("beam_offsets") or [], start=1):
        try:
            eid = int(off["elem"])
            typ = str(off["type"]).strip().upper()
            orig_n1, orig_n2 = int(off["orig_n1"]), int(off["orig_n2"])
            raw1, raw2 = off.get("offset_n1"), off.get("offset_n2")
            off_n1 = int(raw1) if raw1 is not None else None
            off_n2 = int(raw2) if raw2 is not None else None
            group = str(off.get("group") or "").strip()
            vi = [float(x) for x in off["vi"]]
            vj = [float(x) for x in off["vj"]]
            di, dj = off.get("di"), off.get("dj")
        except (KeyError, TypeError, ValueError):
            warns.append(f"*OFFSET 条目 #{idx} 格式非法，未导出：{off!r}")
            continue
        if (typ not in ("GLOBAL", "ELEMENT", "LOCAL")
                or len(vi) != 3 or len(vj) != 3
                or not all(math.isfinite(v) for v in vi + vj)
                or any(ch in group for ch in ",\r\n")):
            warns.append(f"*OFFSET 条目 #{idx} 类型/向量/组名非法，未导出")
            continue
        if eid not in elem_by_id or eid in seen_off_eids:
            warns.append(f"*OFFSET 条目 #{idx} 单元 {eid} 不存在或重复，未导出")
            continue
        nz_i = math.sqrt(sum(v * v for v in vi)) > 1e-12
        nz_j = math.sqrt(sum(v * v for v in vj)) > 1e-12
        if (nz_i != (off_n1 is not None) or nz_j != (off_n2 is not None)
                or (not nz_i and not nz_j)):
            warns.append(f"*OFFSET 条目 #{idx} 单元 {eid} 偏移端点标记不一致，未导出")
            continue
        if (orig_n1 not in node_ids or orig_n2 not in node_ids
                or orig_n1 == orig_n2
                or any(n is not None and n not in node_ids for n in (off_n1, off_n2))):
            warns.append(f"*OFFSET 条目 #{idx} 单元 {eid} 原始/偏移节点缺失，未导出")
            continue
        if (off_n1 is not None and off_n1 in (orig_n1, orig_n2)) or (
                off_n2 is not None and off_n2 in (orig_n1, orig_n2)) or (
                off_n1 is not None and off_n1 == off_n2):
            warns.append(f"*OFFSET 条目 #{idx} 单元 {eid} 偏移节点与原始节点重合，未导出")
            continue
        if typ in ("ELEMENT", "LOCAL"):
            try:
                di_f, dj_f = float(di), float(dj)
            except (TypeError, ValueError):
                di_f = dj_f = math.nan
            if (not math.isfinite(di_f) or not math.isfinite(dj_f)
                    or di_f < 0.0 or dj_f < 0.0):
                warns.append(f"*OFFSET 条目 #{idx} 单元 {eid} 标量偏移非法，未导出")
                continue
            if (di_f > 1e-12) != nz_i or (dj_f > 1e-12) != nz_j:
                warns.append(
                    f"*OFFSET 条目 #{idx} 单元 {eid} 标量与偏移端点标记不一致，未导出")
                continue
        own = elem_by_id[eid]
        cur_n1 = off_n1 if off_n1 is not None else orig_n1
        cur_n2 = off_n2 if off_n2 is not None else orig_n2
        if int(own["start_node"]) != cur_n1 or int(own["end_node"]) != cur_n2:
            warns.append(f"*OFFSET 条目 #{idx} 单元 {eid} 当前端点与元数据不一致，未导出")
            continue
        slaves = {n for n in (off_n1, off_n2) if n is not None}
        conflict = any(
            int(e2["id"]) != eid
            and (int(e2["start_node"]) in slaves or int(e2["end_node"]) in slaves)
            for e2 in elems)
        if not conflict:
            conflict = any(int(b["node_id"]) in slaves
                           for b in canonical.get("boundary_conditions") or [])
        if not conflict:
            conflict = any(int(b["node_id"]) in slaves
                           for b in canonical.get("spring_boundaries") or [])
        if not conflict:
            conflict = any(int(ld["node_id"]) in slaves for ld in cl)
        if not conflict:
            conflict = any(
                int(lk["node_i"]) in slaves or int(lk["node_j"]) in slaves
                for lk in canonical.get("elastic_links") or [])
        if not conflict:
            conflict = any(int(m["node_id"]) in slaves
                           for m in canonical.get("nodal_masses") or [])
        if not conflict:
            conflict = any(
                int(rl["master"]) in slaves
                or any(int(s) in slaves for s in rl.get("slaves") or [])
                for rl in canonical.get("rigid_links") or [])
        if not conflict:
            for st in canonical.get("stages") or []:
                if any(int(ld["node"]) in slaves for ld in st.get("loads") or []):
                    conflict = True
                    break
                if any(int(b["node"]) in slaves for b in (
                        list(st.get("removed_boundaries") or [])
                        + list(st.get("added_boundaries") or []))):
                    conflict = True
                    break
        if conflict:
            warns.append(
                f"*OFFSET 条目 #{idx} 单元 {eid} 的偏移节点仍被其他数据引用，未导出")
            continue
        seen_off_eids.add(eid)
        elem_revert[eid] = (orig_n1, orig_n2)
        drop_nodes.update(slaves)
        offset_rows.append({
            "elem": eid, "type": typ, "group": group,
            "orig_n1": orig_n1, "orig_n2": orig_n2,
            "offset_n1": off_n1, "offset_n2": off_n2,
            "vi": vi, "vj": vj,
            "di": float(di) if typ in ("ELEMENT", "LOCAL") else None,
            "dj": float(dj) if typ in ("ELEMENT", "LOCAL") else None,
        })
    nodes_mct = ([n for n in nodes if int(n["id"]) not in drop_nodes]
                 if drop_nodes else nodes)
    elems_mct: list[dict[str, Any]] = []
    for e in elems:
        eid = int(e["id"])
        if eid in elem_revert:
            e2 = dict(e)
            e2["start_node"], e2["end_node"] = elem_revert[eid]
            elems_mct.append(e2)
        else:
            elems_mct.append(e)

    has_prestress_input = (
        bool(canonical.get("tendons"))
        or bool(canonical["loads"].get("prestress"))
        or any(bool(s.get("has_prestress"))
               for s in (canonical.get("stages") or []))
    )
    stage_payload, stage_skip_reason = _mct_stage_export(
        canonical, elem_kind=elem_kind, has_temp=has_temp,
        has_spdisp=has_spdisp, has_prestress=has_prestress_input,
        include_selfweight=include_selfweight,
        has_offsets=bool(offset_rows))
    if stage_skip_reason:
        warns.append(
            f"MCT 未写 *STAGE（{stage_skip_reason}）："
            f"{len(canonical.get('stages') or [])} 个施工阶段的荷载继续按"
            "静态单工况汇总导出")

    L: list[str] = []
    A = L.append
    A("*VERSION")
    A("8.8.5")
    A("*UNIT")
    A("N, M")
    A("*STRUCTYPE")
    A(f"0, 0, {_num(GRAVITY)}, 0, NO, NO")

    # ---- 材料：头 10 字段 + DATA1（2, ELAST, POISN, THERMAL, DEN, MASS）
    # DEN 是**容重**（N/m³），不是质量密度；ModelSpec3D 存的是 kg/m³。
    A("*MATERIAL")
    A("; iMAT, TYPE, MNAME, SPHEAT, HEATCO, PLAST, TUNIT, bMASS, DAMPRATIO,"
      " [DATA1]")
    A("; [DATA1] = 2, ELAST, POISN, THERMAL, DEN(容重 N/m^3), MASS")
    for m in mats_for_mct:
        A(f"{m['id']}, USER, MAT{m['id']}, 0, 0, 0, 0, NO, 0, 2, "
          f"{_num(m['elastic_modulus'])}, {_num(m['poisson_ratio'])}, "
          f"{_num(m['thermal_expansion'])}, "
          f"{_num(m['density'] * GRAVITY)}, 0")

    # ---- 截面：VALUE 型四行块。第 2 行是全部刚度数据，跨版本最稳。
    # Asy/Asz 填 A 是**有意的**：本内核是 Euler-Bernoulli（不计剪切变形），
    # 而 MIDAS BEAM 是 Timoshenko。剪切面积给成全面积，MIDAS 侧才不会被剪切
    # 变形软化，两边才可比。
    A("*SECTION")
    A("; iSEC, TYPE, SNAME, OFFSET, bSD, bWE, SHAPE, BLT, D1..D8")
    A("; 2nd line: AREA, ASy, ASz, Ixx(扭转), Iyy(竖向弯曲), Izz(横向弯曲)")
    A("; 3rd line: CyP, CyM, CzP, CzM, QyB, QzB, PERI_OUT, PERI_IN, Cy, Cz")
    A("; 4th line: Y1..Y4, Z1..Z4, Zyy, Zzz")
    for r in secs:
        v = r["fields"]
        sid = r["id"]
        if r["kind"] == "BEAM3D":
            A(f"{sid}, VALUE, SEC{sid}, CC, 0, 0, 0, 0, 0, 0")
            A(f"{_num(v['AREA'])}, {_num(v['AREA'])}, {_num(v['AREA'])}, "
              f"{_num(v['IXX'])}, {_num(v['IYY'])}, {_num(v['IZZ'])}")
            # 上/下缘距离由截面模量反算（WT = Iyy/CzP、WY = Izz/CyP）。截面模量
            # 只用于应力输出，给 0 不影响刚度，但会让 MIDAS 侧的应力没意义。
            cyp = (v["IZZ"] / v["WY"]) if v.get("WY") else 0.0
            czp = (v["IYY"] / v["WT"]) if v.get("WT") else 0.0
            czm = (v["IYY"] / v["WB"]) if v.get("WB") else czp
            A(f"{_num(cyp)}, {_num(cyp)}, {_num(czp)}, {_num(czm)}, "
              "0, 0, 0, 0, 0, 0")
            A("0, 0, 0, 0, 0, 0, 0, 0, 0, 0")
        else:
            A(f"{sid}, VALUE, SEC{sid}, CC, 0, 0, 0, 0, 0, 0")
            A(f"{_num(v['A_TRUSS'])}, 0, 0, 0, 0, 0")
            A("0, 0, 0, 0, 0, 0, 0, 0, 0, 0")
            A("0, 0, 0, 0, 0, 0, 0, 0, 0, 0")

    A("*NODE")
    for n in nodes_mct:
        A(f"{n['id']}, {_num(n['x'])}, {_num(n['y'])}, {_num(n['z'])}")

    # ---- 单元：iEL, TYPE, iMAT, iPRO, iN1, iN2, ANGLE, iSUB, EXVAL
    A("*ELEMENT")
    for e in elems_mct:
        et = ets[e["element_type_id"]]
        kind = _KIND_TO_MIDAS.get(et["kind"], "BEAM")
        A(f"{e['id']}, {kind}, {et['material_id']}, {et['real_id']}, "
          f"{e['start_node']}, {e['end_node']}, 0, 0, 0")

    if stage_payload is not None:
        if stage_payload["groups"]:
            A("*GROUP")
            A("; NAME, NODE_LIST, ELEM_LIST, 0")
            for gname, gnodes, gelems in stage_payload["groups"]:
                A(f"{gname}, {_mct_elem_ranges(gnodes)}, "
                  f"{_mct_elem_ranges(gelems)}, 0")
        if stage_payload["bndr_groups"]:
            A("*BNDR-GROUP")
            for gname in stage_payload["bndr_groups"]:
                A(f"{gname}, 0")
        if stage_payload["constraints"]:
            A("*CONSTRAINT")
            for node, code, group in stage_payload["constraints"]:
                A(f"{node}, {code}, {group}")
    elif zero_constraint_lines:
        A("*CONSTRAINT")
        for node, code in zero_constraint_lines:
            A(f"{node}, {code}, ")

    rigid_rows: list[tuple[int, str, list[int], str]] = []
    from midas_link_transfer import rigid_dof_flags
    for idx, rl in enumerate(canonical.get("rigid_links") or [], start=1):
        try:
            master = int(rl["master"])
            raw_dof = str(rl["dof"]).replace(" ", "")
            flags = rigid_dof_flags(raw_dof)
            dof = "".join("1" if f else "0" for f in flags)
            slaves = [int(s) for s in rl["slaves"]]
            group = str(rl.get("group") or "").strip()
            if master <= 0 or master not in node_ids or not slaves:
                raise ValueError("主/从节点非法")
            if len(set(slaves)) != len(slaves) or master in slaves:
                raise ValueError("从节点重复或与主节点相同")
            if any(s <= 0 or s not in node_ids for s in slaves):
                raise ValueError("从节点不存在")
        except (KeyError, TypeError, ValueError) as exc:
            warns.append(
                f"*RIGIDLINK 条目 #{idx} 格式非法，未导出：{rl!r}（{exc}）")
            continue
        rigid_rows.append((master, dof, slaves, group))
    if rigid_rows:
        A("*RIGIDLINK")
        A("; M-NODE, DOF, S-NODE LIST, GROUP")
        for master, dof, slaves, group in rigid_rows:
            A(f"{master}, {dof}, {_mct_elem_ranges(slaves)}, {group}")

    if offset_rows:
        A("*OFFSET")
        A("; ELEM_LIST, GLOBAL, RGDXi, RGDYi, RGDZi, RGDXj, RGDYj, RGDZj, GROUP")
        A("; ELEM_LIST, ELEMENT, RGDi, RGDj, GROUP")
        for off in offset_rows:
            if off["type"] == "GLOBAL":
                row = (f"{off['elem']}, GLOBAL, "
                       + ", ".join(_num(v) for v in off["vi"] + off["vj"]))
            else:
                row = (f"{off['elem']}, {off['type']}, "
                       f"{_num(off['di'])}, {_num(off['dj'])}")
            if off["group"]:
                row += f", {off['group']}"
            A(row)
        warns.append(
            f"MCT *OFFSET：{len(offset_rows)} 个梁端刚域已还原原始节点/单元并写出")

    spring_by_node: dict[int, list[float]] = {}
    for sp in canonical.get("spring_boundaries", []):
        try:
            node = int(sp["node_id"])
            k = float(sp["stiffness"])
        except (KeyError, TypeError, ValueError):
            warns.append(f"弹性支承条目格式非法，未导出：{sp!r}")
            continue
        if not math.isfinite(k) or k <= 0.0:
            warns.append(f"节点 {node} 的弹性支承刚度 {k:g} 非法，未导出")
            continue
        vals = spring_by_node.setdefault(node, [0.0] * 6)
        for d in sp.get("dofs", []):
            di = int(d)
            if 1 <= di <= 6:
                vals[di - 1] += k
    if spring_by_node:
        A("*SPRING")
        A("; NODE, LINEAR, SDx, SDy, SDz, SRx, SRy, SRz, GROUP, FROMTYPE, EFFAREA, Kx, Ky, Kz")
        for node in sorted(spring_by_node):
            vals = spring_by_node[node]
            A(f"{node}, LINEAR, " + ", ".join(_num(v) for v in vals)
              + ", Default, 0, 0, 0, 0, 0")

    rel_map = {"N": 0, "VY": 1, "VZ": 2, "T": 3, "MY": 4, "MZ": 5}
    rel_by_elem: dict[int, dict[str, list[str]]] = {}
    for r in canonical.get("releases", []):
        try:
            eid = int(r["elem"])
        except (KeyError, TypeError, ValueError):
            warns.append(f"梁端释放条目格式非法，未导出：{r!r}")
            continue
        end_raw = str(r.get("end", "J")).upper()
        end = "I" if end_raw in ("I", "1") else "J"
        flags = rel_by_elem.setdefault(
            eid, {"I": ["0"] * 6, "J": ["0"] * 6})[end]
        for typ in r.get("types", []):
            key = str(typ).upper()
            if key in rel_map:
                flags[rel_map[key]] = "1"
            else:
                warns.append(f"单元 {eid} 的释放分量 {typ!r} 不支持，未导出")
    if rel_by_elem:
        A("*FRAME-RLS")
        A("; ELEM_LIST, FLAG-i, Fxi, Fyi, Fzi, Mxi, Myi, Mzi")
        A("; FLAG-j, Fxj, Fyj, Fzj, Mxj, Myj, Mzj, GROUP")
        for eid in sorted(rel_by_elem):
            fi = "".join(rel_by_elem[eid]["I"])
            fj = "".join(rel_by_elem[eid]["J"])
            if fi == "000000" and fj == "000000":
                continue
            A(f"{eid}, {fi}, 0, 0, 0, 0, 0, 0")
            A(f"   {fj}, 0, 0, 0, 0, 0, 0, BC")

    exact_link_rows: list[dict[str, Any]] = []
    for idx, lk in enumerate(canonical.get("mct_elastic_links") or [], start=1):
        try:
            ni, nj = int(lk["node_i"]), int(lk["node_j"])
            kind = str(lk["link"]).strip().upper()
            rigid = [bool(x) for x in lk["rigid"]]
            stiffness = [float(x) for x in lk["stiffness"]]
            raw_id = lk.get("link_id")
            link_id = None if raw_id is None else int(raw_id)
            dry = float(lk.get("dry") or 0.0)
            drz = float(lk.get("drz") or 0.0)
            group = str(lk.get("group") or "").strip()
        except (KeyError, TypeError, ValueError):
            warns.append(f"*ELASTICLINK 精确条目 #{idx} 格式非法，未导出：{lk!r}")
            continue
        if (ni == nj or ni not in node_ids or nj not in node_ids
                or kind not in ("GEN", "RIGID", "TENS", "COMP")
                or len(rigid) != 6 or len(stiffness) != 6
                or any(not math.isfinite(v) or v < 0.0 for v in stiffness)
                or any(not math.isfinite(v) for v in (dry, drz))
                or any(ch in group for ch in ",\r\n")
                or any(rigid[i] and stiffness[i] > 1e-12 for i in range(6))):
            warns.append(f"*ELASTICLINK 精确条目 #{idx} 节点/类型/刚度非法，未导出")
            continue
        if kind == "RIGID" and (not all(rigid) or any(v > 1e-12 for v in stiffness)):
            warns.append(f"*ELASTICLINK 精确条目 #{idx} RIGID 却非全刚零刚度，未导出")
            continue
        if kind in ("TENS", "COMP"):
            active = [i for i, v in enumerate(stiffness) if v > 1e-12]
            if (any(rigid) or len(active) != 1
                    or abs(dry) > 1e-12 or abs(drz) > 1e-12):
                warns.append(
                    f"*ELASTICLINK 精确条目 #{idx} {kind} 必须单自由度、"
                    "无 R_SD 刚性且 DR=0，未导出")
                continue
        exact_link_rows.append({
            "link_id": link_id, "node_i": ni, "node_j": nj, "link": kind,
            "rigid": rigid, "stiffness": stiffness,
            "dry": dry, "drz": drz, "group": group,
        })

    agg_in = (canonical.get("elastic_links_untagged")
              if "elastic_links_untagged" in canonical
              else canonical.get("elastic_links") or [])
    link_by_pair: dict[tuple[int, int], list[float]] = {}
    for idx, lk in enumerate(agg_in, start=1):
        try:
            n1, n2 = int(lk["node_i"]), int(lk["node_j"])
            raw = list(lk["stiffness"])
            if len(raw) != 6:
                raise ValueError("stiffness 需要 6 项")
            vals = [float(v) for v in raw]
        except (KeyError, TypeError, ValueError) as exc:
            warns.append(f"弹性连接条目 #{idx} 格式非法，未导出：{lk!r}（{exc}）")
            continue
        if n1 == n2 or n1 not in node_ids or n2 not in node_ids:
            warns.append(f"弹性连接条目 #{idx} 节点 {n1}/{n2} 非法，未导出")
            continue
        if any(not math.isfinite(v) or v < 0.0 for v in vals):
            warns.append(f"弹性连接条目 #{idx} 含负刚度或非有限值，未导出：{vals}")
            continue
        if not any(v > 0.0 for v in vals):
            continue
        pair = (n1, n2) if n1 < n2 else (n2, n1)
        acc = link_by_pair.setdefault(pair, [0.0] * 6)
        for k in range(6):
            acc[k] += vals[k]
    if exact_link_rows or link_by_pair:
        A("*ELASTICLINK")
        A("; iLINK, iNODE1, iNODE2, TYPE, ANGLE, R_SDx..R_SRz, SDx..SRz, "
          "bSHEAR, DRy, DRz, GROUP")
        used_link_ids: set[int] = set()
        next_link_id = max(
            [max((int(e["id"]) for e in elems), default=0)]
            + [r["link_id"] for r in exact_link_rows
               if r["link_id"] is not None and r["link_id"] > 0],
            default=0) + 1
        for row in exact_link_rows:
            lid = row["link_id"]
            if lid is None or lid <= 0 or lid in used_link_ids:
                lid = next_link_id
                next_link_id += 1
            used_link_ids.add(lid)
            if row["link"] in ("GEN", "TENS", "COMP"):
                rigid_txt = ", ".join(
                    "YES" if r else "NO" for r in row["rigid"])
                A(f"{lid}, {row['node_i']}, {row['node_j']}, {row['link']}, 0, "
                  f"{rigid_txt}, "
                  + ", ".join(_num(v) for v in row["stiffness"])
                  + f", NO, {_num(row['dry'])}, {_num(row['drz'])}, {row['group']}")
            else:
                A(f"{lid}, {row['node_i']}, {row['node_j']}, RIGID, 0, "
                  f"NO, {_num(row['dry'])}, {_num(row['drz'])}, {row['group']}")
        for n1, n2 in sorted(link_by_pair):
            vals = link_by_pair[(n1, n2)]
            while next_link_id in used_link_ids:
                next_link_id += 1
            A(f"{next_link_id}, {n1}, {n2}, GEN, 0, "
              "NO, NO, NO, NO, NO, NO, "
              + ", ".join(_num(v) for v in vals) + ", NO, 0, 0, ")
            used_link_ids.add(next_link_id)
            next_link_id += 1
        tc_n = sum(1 for r in exact_link_rows if r["link"] in ("TENS", "COMP"))
        if tc_n:
            warns.append(
                f"{tc_n} 条 Midas *ELASTICLINK TENS/COMP 单向连接已写入 MCT；"
                "ANSYS/Abaqus 当前不生成这些非线性连接")

    mass_by_node: dict[int, list[float]] = {}
    mass_keys = ("mX", "mY", "mZ", "rmX", "rmY", "rmZ")
    for idx, nm in enumerate(canonical.get("nodal_masses") or [], start=1):
        try:
            node = int(nm["node_id"])
            vals = [float(nm[k]) for k in mass_keys]
        except (KeyError, TypeError, ValueError) as exc:
            warns.append(f"节点质量条目 #{idx} 格式非法，未导出：{nm!r}（{exc}）")
            continue
        if node not in node_ids:
            warns.append(f"节点质量条目 #{idx} 引用了不存在的节点 {node}，未导出")
            continue
        if any(not math.isfinite(v) or v < 0.0 for v in vals):
            warns.append(f"节点质量条目 #{idx} 含负质量或非有限值，未导出：{vals}")
            continue
        if not any(v > 0.0 for v in vals):
            continue
        acc = mass_by_node.setdefault(node, [0.0] * 6)
        for k in range(6):
            acc[k] += vals[k]
    if mass_by_node:
        A("*NODALMASS")
        A("; NODE_LIST, mX, mY, mZ, rmX, rmY, rmZ")
        for node in sorted(mass_by_node):
            A(f"{node}, " + ", ".join(_num(v) for v in mass_by_node[node]))

    if stage_payload is not None:
        load_cases = stage_payload["load_cases"]
        if load_cases:
            A("*LOAD-GROUP")
            for lc in load_cases:
                A(lc["name"])
            A("*STLDCASE")
            A("; LCNAME, LCTYPE, DESC")
            for idx, lc in enumerate(load_cases, start=1):
                A(f"{lc['name']}, CS, BridgeStudio 施工阶段荷载组 {idx}")
            for lc in load_cases:
                A(f"*USE-STLD, {lc['name']}")
                if lc["cloads"]:
                    A("*CONLOAD")
                    A("; NODE, FX, FY, FZ, MX, MY, MZ, GROUP")
                    for node, vals in lc["cloads"]:
                        A(f"{node}, " + ", ".join(_num(v) for v in vals)
                          + f", {lc['name']}")
                if lc["beam_loads"]:
                    A("*BEAMLOAD")
                    A("; ELEM, BEAM, UNILOAD, DIR, bPROJ, ..., Q1, Q2, GROUP")
                    for eids, direction, q1, q2 in lc["beam_loads"]:
                        A(f"{_mct_elem_ranges(eids)}, BEAM, UNILOAD, {direction}, "
                          "NO, NO, LY, , , , "
                          f"0, {_num(q1)}, 1, {_num(q2)}, 0, 0, 0, 0, "
                          f"{lc['name']}, NO, 0, 0, NO,")
        A("*STAGE")
        A("; NAME=NAME, DURATION, bSAVESTAGE, bSAVESTEP, bLOADSTEP, MAXSTEP")
        for st in stage_payload["stages"]:
            A(f"  NAME={st['name']}, 0, YES, YES, NO, 5")
            if st["aelem"]:
                A(f"  AELEM={st['aelem']}, 0")
            if st["delem"]:
                A(f"  DELEM={st['delem']}, 0")
            if st["abndr"]:
                A("  ABNDR=" + ", ".join(f"{g}, DEFORMED"
                                         for g in st["abndr"]))
            if st["dbndr"]:
                A("  DBNDR=" + ", ".join(st["dbndr"]))
            if st["aload"]:
                A("  ALOAD=" + ", ".join(f"{g}, FIRST"
                                         for g in st["aload"]))
        if not include_selfweight:
            warns.append(
                "未写 *SELFWEIGHT：阶段荷载已按 *STAGE 荷载组写出；"
                "若恒载已包含在阶段荷载中，再叠加自重会双计。")
        warns.append(
            f"MCT *STAGE：{len(stage_payload['stages'])} 个施工阶段已写出"
            f"（{len(stage_payload['groups'])} 个结构组、"
            f"{len(stage_payload['bndr_groups'])} 个边界组、"
            f"{len(stage_payload['load_cases'])} 个阶段荷载组）")
        A("*ENDDATA")
        p.write_text("\n".join(L) + "\n", encoding="utf-8", newline="\n")
        return warns

    # ---- 荷载：没有 *STLDCASE + *USE-STLD，*CONLOAD 会被 MIDAS 静默忽略
    if beam_loads or has_temp or has_tdn:
        groups: list[str] = []
        if beam_loads:
            groups.append(load_case)
        if has_temp and temp_case not in groups:
            groups.append(temp_case)
        if has_tdn and ps_group not in groups:
            groups.append(ps_group)
        if groups:
            A("*LOAD-GROUP")
            for g in groups:
                A(g)
    if has_static or has_temp or has_tdn:
        A("*STLDCASE")
        A("; LCNAME, LCTYPE, DESC")
        if has_static:
            A(f"{load_case}, D, BridgeStudio 导出的荷载工况")
        if has_temp:
            A(f"{temp_case}, T, 温度荷载（最终温度；初始温度 0）")
        if has_tdn:
            A(f"{ps_case}, USER, Midas tendon prestress")
    if has_static:
        A(f"*USE-STLD, {load_case}")
        if cl:
            warns.append(
                f"节点力已写入荷载工况 {load_case}（{len(cl)} 条）。"
                "MIDAS 侧需确认该工况参与分析。")
            A("*CONLOAD")
            A("; NODE, FX, FY, FZ, MX, MY, MZ, GROUP")
            for ld in cl:
                comps = ["0", "0", "0", "0", "0", "0"]
                d = int(ld["dof"])
                if 1 <= d <= 6:
                    comps[d - 1] = _num(ld["value"])
                A(f"{ld['node_id']}, " + ", ".join(comps) + ", ")
        if beam_loads:
            warns.append(
                f"梁分布荷载已写入荷载工况 {load_case}（{len(beam_loads)} 条 *BEAMLOAD）。"
                "MIDAS 侧需确认该工况参与分析。")
            A("*BEAMLOAD")
            A("; ELEM, BEAM, UNILOAD, DIR, bPROJ, ..., Q1, Q2, GROUP")
            for eid, direction, q1, q2 in beam_loads:
                A(f"{eid}, BEAM, UNILOAD, {direction}, NO, NO, LY, , , , "
                  f"0, {_num(q1)}, 1, {_num(q2)}, 0, 0, 0, 0, {load_case}, NO, 0, 0, NO,")
        if include_selfweight:
            A("*SELFWEIGHT")
            A("; X, Y, Z, GROUP")
            A("0, 0, -1, ")
        elif cl or beam_loads:
            what = ("节点力与梁分布荷载" if cl and beam_loads
                    else "节点力" if cl else "梁分布荷载")
            warns.append(
                f"未写 *SELFWEIGHT：模型已含{what}，再加重力会双计。"
                "若要在 MIDAS 里用自重，请删掉相应重力分量或梁载。")
        if spdisp_rows:
            A("*SPDISP")
            A("; NODE_LIST, FLAG, Dx, Dy, Dz, Rx, Ry, Rz, GROUP")
            sp_group = load_case if beam_loads else ""
            for node, flag, vals in spdisp_rows:
                A(f"{node}, {flag}, "
                  + ", ".join(_num(v) for v in vals) + f", {sp_group}")
            warns.append(
                f"{len(spdisp_rows)} 个节点的支座强制位移写入 *SPDISP"
                f"（荷载工况 {load_case}）")
    if has_temp:
        A(f"*USE-STLD, {temp_case}")
        if emit_systemper and uniform_global is not None:
            A(f"*SYSTEMPER, {_num(uniform_global)}, {temp_case}")
        if eltemper_lines:
            A("*ELTEMPER")
            A("; ELEM, TEMPER, GROUP")
            for eid, temp in eltemper_lines:
                A(f"{eid}, {_num(temp)}, {temp_case}")
        if thergrad_lines:
            A("*THERGRAD")
            A("; ELEM, iETYP, TZ, bUSEHZ, HZ, TY, bUSEHY, HY, GROUP")
            for eid, tz, h in thergrad_lines:
                A(f"{eid}, 1, {_num(tz)}, NO, {_num(h)}, 0, NO, 0, {temp_case}")

    if has_tdn:
        A("*TDN-PROPERTY")
        A("; NAME, TYPE, MATL, AREA, DIA, RM, RC, FF, WF, US, YS, LT, ASB, ASE,"
          " bBONDED, ALPHA, bOSRF, FT, LR, FPK, ACHANGE, bRELAX, TDMFNAME,"
          " WobbleType, AngleDisp")
        for prop in tdn_props:
            A(f"{prop['name']}, INTERNAL, {prop['mat']}, {_num(prop['area'])},"
              f" 0, 0, 0, 0, 0, {_num(prop['fpk'])}, 0, POST, 0, 0, YES, 0,"
              f" , , , {_num(prop['fpk'])}, 0, YES, 0, 0, 0")
        A("*TDN-PROFILE")
        A("; NAME=NAME, TDN-PROPERTY, ELEM_LIST, BEGIN, END, CURVE, INPUT")
        for pr in tdn_profiles:
            A(f"NAME={pr['name']}, {pr['prop']}, {_mct_elem_ranges(pr['elems'])},"
              " 0, 0, SPLINE, 3D")
            A("     , USER, 0, 0, NO, , 0, 0")
            A("     STRAIGHT, 0, 0, 0, X, 0, 0")
            A("     0, YES, Y, 0")
            for x, y, z in pr["points"]:
                A(f"     {_num(x)}, {_num(y)}, {_num(z)}, NO, 0, 0, 0")
        A(f"*USE-STLD, {ps_case}")
        A("*TDN-PRESTRESS")
        A("; TDN-NAME, FORCE/STRESS, JACKING, BEGIN, END, iGROUTING, GROUP")
        for row in tdn_rows:
            A(f"{row['name']}, {row['mode']}, {row['jacking']},"
              f" {_num(row['value'])}, {_num(row['value'])}, 1, {row['group']}")

    A("*ENDDATA")
    p.write_text("\n".join(L) + "\n", encoding="utf-8", newline="\n")
    return warns


# ================================================================ 导入
@dataclass
class _Sec:
    """一个 ``*段``：段名 + 段头参数 + 数据行（已去注释、去空行）。"""

    name: str
    arg: str
    lines: list[str]
    line_no: int


@dataclass
class _StageSpec:
    """Midas ``*STAGE`` 一个阶段块的结构化中间表示。"""

    name: str
    duration: float = 0.0
    activate: list[tuple[str, float]] = field(default_factory=list)
    deactivate: list[tuple[str, float]] = field(default_factory=list)
    add_bndr: list[tuple[str, str]] = field(default_factory=list)
    del_bndr: list[str] = field(default_factory=list)
    add_load: list[tuple[str, str]] = field(default_factory=list)
    del_load: list[tuple[str, str]] = field(default_factory=list)
    steps: list[float] = field(default_factory=list)
    load_steps: bool = False


@dataclass
class MctImport:
    """一次导入的全部结果。

    ``errors`` 非空表示**模型不可用**（缺截面特性、单元悬空…）；``warnings``
    是"能算但与原模型不同"；``losses`` 是"文件里有、本程序没有"。
    """

    model: ModelSpec3D
    unit: tuple[str, str] = ("N", "M")
    gravity: float = GRAVITY
    errors: list[str] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)
    losses: list[str] = field(default_factory=list)
    notes: list[str] = field(default_factory=list)
    sections: dict[str, int] = field(default_factory=dict)
    source: str = ""

    @property
    def ok(self) -> bool:
        return not self.errors

    def summary(self) -> dict[str, Any]:
        m = self.model
        return {
            "title": m.title,
            "nodes": len(m.nodes),
            "elements": len(m.elements),
            "materials": len(m.materials),
            "reals": len(m.reals),
            "boundaries": len(m.boundaries),
            "loads": len(m.loads),
            "load_sum_z": sum(ld.value for ld in m.loads if ld.dof == 3),
            "stages": len(m.stages),
            "stage_loads": sum(len(s.loads) for s in m.stages),
            "stage_elem_loads": sum(len(s.elem_loads) for s in m.stages),
            "tendons": len(m.tendons),
            "tenscomp_links": len(getattr(m, "mct_tenscomp_links", []) or []),
            "stage_prestress": sum(len(s.prestress) for s in m.stages),
            "unit": list(self.unit),
            "kinds": m.stats().get("kinds", {}),
            "errors": len(self.errors),
            "warnings": len(self.warnings),
            "losses": len(self.losses),
        }

    def lint(self) -> tuple[list[str], list[str]]:
        """再跑一遍模型校验（引用完整性、几何退化、可解性）。"""
        if not self.ok:
            return [], []
        return validate_model_3d(self.model)


def _decode(data: bytes | str) -> str:
    if isinstance(data, str):
        return data
    for enc in ("utf-8-sig", "utf-8", "gbk", "cp949"):
        try:
            return data.decode(enc)
        except UnicodeDecodeError:
            continue
    return data.decode("latin-1", errors="replace")


def _split(text: str) -> list[_Sec]:
    """按 ``*段名`` 切块。数据行（不以 ``*`` 开头）归上一段。"""
    out: list[_Sec] = []
    cur: _Sec | None = None
    for i, raw in enumerate(text.splitlines(), start=1):
        line = raw.split(";", 1)[0].strip()          # 行内注释一律切掉
        if not line:
            continue
        if line.startswith("*"):
            name, _, arg = line[1:].partition(",")
            cur = _Sec(name.strip().upper(), arg.strip(), [], i)
            out.append(cur)
        elif cur is not None:
            cur.lines.append(line)
    return out


def _parse_unit(secs: list[_Sec]) -> tuple[tuple[str, str], float, float, list[str]]:
    """``*UNIT`` → (原样单位, 力→N, 长度→m)。

    ``*UNIT`` 段可以是两行（力、长度各一行），也可以是一行 ``N, M``。都认。
    """
    warns: list[str] = []
    fu, lu = "N", "M"
    for s in secs:
        if s.name != "UNIT":
            continue
        toks: list[str] = []
        if s.arg:
            toks += [t.strip().upper() for t in s.arg.split(",") if t.strip()]
        for ln in s.lines:
            toks += [t.strip().upper() for t in ln.split(",") if t.strip()]
        if toks:
            fu = toks[0]
        if len(toks) > 1:
            lu = toks[1]
        break
    if fu not in _FORCE_TO_N:
        warns.append(f"未识别的力单位 {fu}，按 N 处理"
                     f"（若原文件是 kN，结果会差 1000 倍）")
        fu = "N"
    if lu not in _LEN_TO_M:
        warns.append(f"未识别的长度单位 {lu}，按 m 处理"
                     f"（若原文件是 mm，几何会差 1000 倍）")
        lu = "M"
    return (fu, lu), _FORCE_TO_N[fu], _LEN_TO_M[lu]


def _parse_gravity(secs: list[_Sec], len_to_m: float
                   ) -> tuple[float, list[str]]:
    """``*STRUCTYPE`` 里认重力加速度（两个版本字段位置不同）。

    **不能硬编码 9.806**：用它去除容重，质量密度会错 1000 倍——模态与自重全错，
    静力结果照样"正常"。

    **也不能只取第 3 个字段**：旧格式 ``0, 0, 9.806, 0, NO, NO`` 里 g 在 f[2]，
    但新格式 ``1, 1, 1, YES, NO, 9.806, 0, …`` 的 f[2] 是 ``iSMAS``（只有 1），
    按位置取会把 g 读成 1.0 —— 于是密度被放大到 25000 kg/m³、自重少 9.8 倍，
    而且**不报错**。所以改成按量级扫：m 制在 8.5~11，mm 制在 8500~10100。
    """
    for s in secs:
        if s.name != "STRUCTYPE":
            continue
        for ln in s.lines:
            f = [t.strip() for t in ln.split(",")]
            if len(f) < 3:
                continue
            for tok in f[1:]:
                g = _f(tok)
                if 8.5 <= g <= 11.0:            # m/s²
                    return g, []
                if 8500.0 <= g <= 10100.0:      # 文件长度单位/s²（mm）
                    return g * len_to_m, []
        break
    return GRAVITY, [f"*STRUCTYPE 未给重力加速度，按 {GRAVITY} m/s² 处理"]


#: 规范库混凝土弹性模量 Ec（Pa），来源 JTG D62-2004 表 3.1.5 —— Midas 材料库里
#: 的 ``JTG04(RC)`` 就是这本规范。取值有独立互证：第三方文件 ``beam_bridge.mct``
#: 把同一个 C50 写作 ``2, 34500000``（kPa）= 3.45e10 Pa，与本表逐位相同。
_CONC_E_JTG04: dict[str, float] = {
    "C15": 2.20e10, "C20": 2.55e10, "C25": 2.80e10, "C30": 3.00e10,
    "C35": 3.15e10, "C40": 3.25e10, "C45": 3.35e10, "C50": 3.45e10,
    "C55": 3.55e10, "C60": 3.60e10, "C65": 3.65e10, "C70": 3.70e10,
    "C75": 3.75e10, "C80": 3.80e10,
}
#: 规范库钢材/预应力筋 E（Pa）。Q235/Q345/Q420/q485 在 Midas 库与 GB 50017 里
#: 都取 2.06e11；钢绞线取 1.95e11。这里只区分「普通钢」与「预应力筋」两类，
#: 不按牌号细分——细分需要材料库，本程序不查库。
_STEEL_E = 2.06e11
_STRAND_E = 1.95e11


def _grade_of(tokens: Iterable[str]) -> str:
    """从材料行里认标号：``C50`` / ``C30`` / ``Q345`` / ``STRAND1860``。

    只取**大写字母+数字**的短字段，长度 ≤ 8，避免把 ``JTG04(RC)`` 这类
    库代号当成标号。
    """
    for t in tokens:
        s = t.strip().upper()
        if 2 <= len(s) <= 8 and s[:1].isalpha() and any(c.isdigit() for c in s):
            if "(" in s or ")" in s or "-" in s:
                continue
            return s
    return ""


def _lib_E(typ: str, grade: str) -> tuple[float, float, float, float] | None:
    """规范库材料 → ``(E, ν, α, 质量密度)``，查不到返回 ``None``。

    返回值已经是 SI（Pa / kg·m⁻³），调用方**不要**再做单位换算。
    """
    g = grade.upper()
    if typ in ("CONC", "SRC", "COMP", "DB"):
        if g in _CONC_E_JTG04:
            return _CONC_E_JTG04[g], 0.2, 1.0e-5, 2500.0
        return None
    if typ == "STEEL":
        if g.startswith("STRAND") or g.startswith("SW") or "1860" in g:
            return _STRAND_E, 0.3, 1.2e-5, 7850.0
        return _STEEL_E, 0.3, 1.2e-5, 7850.0
    return None


def _parse_materials(secs: list[_Sec], force_to_n: float, len_to_m: float,
                     gravity: float
                     ) -> tuple[list[Material3D], dict[int, float],
                                dict[int, float], list[str]]:
    """``*MATERIAL`` → (材料, 泊松比旁路表, 热膨胀系数表, 告警)。

    ``Material3D`` 没有 ν 字段（内核只用 G），所以 ν 单独返回，由 ``_apply_g``
    反算 G。两种写法都认：

      · 标准 USER：10 个头字段后接 ``2, ELAST, POISN, THERMAL, DEN, MASS``；
      · 旧版本项目导出的单行式（``id, USER, NAME, 0, 0, 2, E, ν, α, DEN``，
        PLAST 位被 ``2`` 占、E 落在 TUNIT 位）——认出来并告警，否则会静默
        把 E 读成 0。
    """
    mats: list[Material3D] = []
    poisson: dict[int, float] = {}
    thermal: dict[int, float] = {}
    warns: list[str] = []
    for s in secs:
        if s.name != "MATERIAL":
            continue
        for ln in s.lines:
            f = [t.strip() for t in ln.split(",")]
            if len(f) < 3:
                continue
            try:
                mid = int(f[0])
            except ValueError:
                continue
            typ = f[1].upper()
            name = f[2]

            E = nu = alpha = den_w = 0.0
            dens_si: float | None = None      # 非 None = 已按规范库直接给出 SI 值
            if len(f) >= 15 and f[9] == "2":                  # 标准 USER
                E, nu, alpha, den_w = (_f(f[10]), _f(f[11]),
                                       _f(f[12]), _f(f[13]))
            elif typ in ("STEEL", "CONC", "SRC", "COMP", "DB"):
                # 规范库材料：文件里只写标号（C50/Q345…），E 由材料库给。
                # 先按 JTG D62-2004 / GB 50017 查内置表；查不到才退回「取最后一个
                # 大于 1e3 的字段当 ELAST」的旧启发式（并显式告警）。
                grade = _grade_of(f[3:])
                lib = _lib_E(typ, grade)
                if lib is not None:
                    E, nu, alpha, dens_si = lib
                    warns.append(
                        f"材料 {mid}（{typ}，{name}）用规范库定义，文件未给 ELAST："
                        f"按标号 {grade} 取 E={E:.4g} Pa、ν={nu}（JTG D62-2004 "
                        f"表 3.1.5 / GB 50017）。本程序不查 Midas 材料库")
                else:
                    cand = [(_f(t), i) for i, t in enumerate(f) if i >= 10]
                    big = [(v, i) for v, i in cand if v > 1e3]
                    if big:
                        E = big[-1][0]
                        warns.append(
                            f"材料 {mid}（{typ}，{name}）用规范库定义：标号"
                            f"「{grade or '?'}」不在内置表里，E 取该行最后一个"
                            f"大于 1e3 的字段（{E:.4g}），泊松比按 0.3。"
                            f"本程序不查材料库，请核对这两个值")
                    else:
                        warns.append(
                            f"材料 {mid}（{typ}，{name}）用规范库定义且未给弹性模量，"
                            f"该材料被跳过，引用它的单元不可用")
                        continue
            elif len(f) >= 10 and _f(f[6]) > 1e3:             # 旧版单行式
                E, nu, alpha, den_w = (_f(f[6]), _f(f[7]), _f(f[8]), _f(f[9]))
                warns.append(
                    f"材料 {mid} 用的是旧版单行写法（PLAST/TUNIT 位错位），"
                    f"已按旧版解析：E={E:.4g}")
            else:
                warns.append(f"材料 {mid} 的数据行无法识别，已跳过：{ln[:60]}")
                continue

            if dens_si is not None:                          # 规范库：已是 Pa / kg·m⁻³
                E_si, dens = E, dens_si
            else:
                E_si = E * force_to_n / (len_to_m ** 2)
                # DEN 是容重（力/长度³）→ 质量密度 = 容重 / g
                dens = (den_w * force_to_n / (len_to_m ** 3)) / gravity if gravity else 0.0
            if E_si > 0:
                mats.append(Material3D(id=mid, E=E_si, dens=dens))
            if 0.0 < nu < 0.5:
                poisson[mid] = nu
            if math.isfinite(alpha) and alpha > 0.0:
                thermal[mid] = float(alpha)
        break
    return mats, poisson, thermal, warns


def _real_from_vals(sid: int, vals: list[float], fib: list[float],
                    len_to_m: float) -> RealConst3D:
    """``AREA, ASy, ASz, Ixx, Iyy, Izz`` + 纤维距离 → RealConst3D。

    ``*SECTION`` 的 VALUE 型与 ``*SECT-PSCVALUE`` 的第 2/3 行**语义完全相同**
    （``AREA, ASy, ASz, Ixx, Iyy, Izz`` 与 ``CyP, CyM, CzP, CzM, …``，见这两段
    的文件头注释），所以两处共用这一份换算——同一个口径写两遍迟早走样。
    """
    kA, kI = len_to_m ** 2, len_to_m ** 4
    A, _asy, _asz, ixx, iyy, izz = vals[:6]
    cyp = czp = czm = 0.0
    if len(fib) >= 4:
        cyp, _cym, czp, czm = fib[0], fib[1], fib[2], fib[3]
    return RealConst3D(
        id=sid, A=A * kA, IY=iyy * kI, IZ=izz * kI, J=ixx * kI,
        G=0.0,                              # 由材料反算，见 _apply_g
        WT=(iyy * kI / (czp * len_to_m)) if czp > 0 else 0.0,
        WB=(iyy * kI / (czm * len_to_m)) if czm > 0 else 0.0,
        WY=(izz * kI / (cyp * len_to_m)) if cyp > 0 else 0.0,
    )


#: Midas 截面形状码里「实心矩形」的代号。只认这一个是因为**实测**：9 个第三方
#: MCT 里出现的库截面全是 SB；别的形状没有样本可标定，认了也只能靠猜。
_SHAPE_SB = "SB"


def _rect_torsion_J(b: float, h: float) -> float:
    """矩形截面扭转常数（Roark 精确式，a≥b）。

    ``J = a b³ (1/3 − 0.21 (b/a) (1 − b⁴/(12a⁴)))``。不做 ``J≈I`` 之类的近似：
    扭转刚度直接进抗扭，近似会让扭转角系统性偏小。
    """
    a, c = (h, b) if h >= b else (b, h)
    if a <= 0 or c <= 0:
        return 0.0
    r = c / a
    return a * c ** 3 * (1.0 / 3.0 - 0.21 * r * (1.0 - r ** 4 / 12.0))


def _dbuser_rect(head: list[str], sid: int, len_to_m: float
                 ) -> tuple[RealConst3D | None, str]:
    """``DBUSER`` + ``SHAPE=SB`` → 矩形闭式特性。

    参数顺序是**物理标定**出来的，不是猜的：把 ``SB, 2, 1.5`` 建成 10 m 悬臂，
    端部横向加载后由 ``δ=PL³/3EI`` 反算得 ``Iyy=1.0``、``Izz=0.5625``，恰好等于
    ``H=2.0, B=1.5`` 的 ``BH³/12`` 与 ``HB³/12``；反过来 ``H=1.5, B=2.0`` 对不上。
    第三方文件里 ``名字「柱梁 0.4×0.6」+ 参数 0.6, 0.4`` 也印证同一顺序
    （名写 b×h，参数先 h 后 b）。**顺序弄反会让 Iy/Iz 互换**，竖向刚度差 (H/B)² 倍。

    返回 ``(real, 说明)``；形状码不是 SB 时返回 ``(None, 原因)``。
    """
    shape_idx = next((k for k, t in enumerate(head)
                      if k >= 3 and t.strip().upper() == _SHAPE_SB), None)
    if shape_idx is None:
        name = head[2] if len(head) > 2 else ""
        return None, (f"截面 {sid}（{name}）是库截面，但没找到形状码 SB："
                      f"本程序只标定过 SB（实心矩形）的尺寸顺序，"
                      f"其他库形状码（HOLLOW/H/SR/…）不接受")
    nums: list[float] = []
    for t in head[shape_idx + 1:]:
        v = _f(t)
        if abs(v) > 1e-12:
            nums.append(v)
    # nums[0] 是 DATATYPE（=2 数值参数），之后两两成对：H(局部 z 向高), B(局部 y 向宽)
    if len(nums) < 3:
        return None, f"截面 {sid}（SB）没给出足够的尺寸参数"
    h, b = nums[1] * len_to_m, nums[2] * len_to_m
    if h <= 0 or b <= 0:
        return None, f"截面 {sid}（SB）的尺寸 {h:g}×{b:g} m 非正"
    A = b * h
    Iyy = b * h ** 3 / 12.0        # 绕局部 y（竖向弯曲）→ FEM 的 IY
    Izz = h * b ** 3 / 12.0        # 绕局部 z（横向弯曲）→ FEM 的 IZ
    return (RealConst3D(id=sid, A=A, IY=Iyy, IZ=Izz, J=_rect_torsion_J(b, h),
                        G=0.0, WT=2.0 * Iyy / h, WB=2.0 * Iyy / h,
                        WY=2.0 * Izz / b),
            f"截面 {sid}：库截面 SB 按矩形反算（高 H={h:g} m、宽 B={b:g} m，"
            f"参数顺序经悬臂标定）")


def _parse_pscvalue(secs: list[_Sec], len_to_m: float
                    ) -> tuple[list[RealConst3D], list[str], list[str], list[int]]:
    """``*SECT-PSCVALUE`` → RealConst3D。

    这一段是**显式数值**截面（T 梁、CFST、组合截面常用）：标题行
    ``SECT= i, PSC, NAME, …``，随后第 2 行 ``AREA, ASy, ASz, Ixx, Iyy, Izz``、
    第 3 行 ``CyP, CyM, CzP, CzM, …``。与 ``*SECTION`` 的 VALUE 型同口径，
    所以直接复用 ``_real_from_vals``——**不需要查截面库**。

    旧版本把它整段当未知段丢掉，于是「截面库里没有的截面」一律不可用；
    实测 9 个第三方模型里 T 梁/CFST/组合截面全走这一段。
    """
    reals: list[RealConst3D] = []
    errors: list[str] = []
    warns: list[str] = []
    zero_i: list[int] = []

    for s in secs:
        if s.name != "SECT-PSCVALUE":
            continue
        lines = s.lines
        i = 0
        while i < len(lines):
            head_raw = lines[i]
            if "SECT=" not in head_raw.upper():
                i += 1
                continue
            head = [t.strip() for t in head_raw.split("SECT=", 1)[1].split(",")]
            i += 1
            if not head or not _is_int(head[0]):
                continue
            sid = int(head[0])
            name = head[2] if len(head) > 2 else ""
            if i >= len(lines):
                errors.append(f"PSC 截面 {sid} 只有标题行，缺特性数据")
                continue
            vals = [_f(t) for t in lines[i].split(",")]
            i += 1
            if len(vals) < 6:
                errors.append(
                    f"PSC 截面 {sid}（{name}）的特性行只有 {len(vals)} 个数，"
                    f"至少要 6 个（AREA, ASy, ASz, Ixx, Iyy, Izz）")
                continue
            fib: list[float] = []
            if i < len(lines):
                cand = [_f(t) for t in lines[i].split(",")]
                # 第 3 行是纤维距离；特征：≥10 个数且前四位非全零
                if len(cand) >= 10 and any(abs(x) > 0 for x in cand[:4]):
                    fib = cand
                    i += 1
            if vals[0] <= 0:
                errors.append(f"PSC 截面 {sid} 的面积 {vals[0]:g} ≤ 0，不可用")
                continue
            if vals[4] <= 0 or vals[5] <= 0:
                zero_i.append(sid)
            reals.append(_real_from_vals(sid, vals, fib, len_to_m))
            warns.append(
                f"PSC 截面 {sid}（{name or '?'}）取自 *SECT-PSCVALUE 的显式数值"
                f"（A={vals[0]:.6g} m²、Iyy={vals[4]:.6g}、Izz={vals[5]:.6g}），"
                f"未查截面库")
        break
    return reals, errors, warns, zero_i


def _parse_sections(secs: list[_Sec], len_to_m: float
                    ) -> tuple[list[RealConst3D], list[str], list[str], list[int]]:
    """``*SECTION`` → RealConst3D。

    VALUE 型：第 2 行 ``AREA, ASy, ASz, Ixx, Iyy, Izz``，第 3 行给纤维距离。
    DBUSER + SHAPE=SB：按矩形闭式反算（顺序经标定，见 ``_dbuser_rect``）。
    PSC/SRC/其他库形状：拿不到 A/I 也推不出，**报错并跳过**（只影响引用它的单元）。
    """
    reals: list[RealConst3D] = []
    errors: list[str] = []
    warns: list[str] = []
    zero_i: list[int] = []          # Iyy/Izz 为 0 的截面号（索的截面本来就如此）
    kA, kI = len_to_m ** 2, len_to_m ** 4

    for s in secs:
        if s.name != "SECTION":
            continue
        lines = s.lines
        i = 0
        while i < len(lines):
            if not _is_sec_header(lines[i]):
                # 不是标题行 → 上一截面的残余数据行（纤维距离、Y/Z 曲线）
                i += 1
                continue
            head = [t.strip() for t in lines[i].split(",")]
            i += 1
            sid = int(head[0])
            typ = head[1].upper()
            name = head[2]
            if typ == "DBUSER":
                real, note = _dbuser_rect(head, sid, len_to_m)
                i = _skip_to_header(lines, i)
                if real is None:
                    errors.append(f"{note}，该截面被跳过")
                    continue
                reals.append(real)
                warns.append(note)
                continue
            if typ != "VALUE":
                i = _skip_to_header(lines, i)
                errors.append(
                    f"截面 {sid}（{name}）的类型是 {typ}：截面库引用，"
                    f"A / Iyy / Izz / Ixx 要查库才能得到。本程序不查库，该截面"
                    f"被跳过——请在 MIDAS 里改用 VALUE 型数值截面重新导出")
                continue
            if i >= len(lines):
                errors.append(f"截面 {sid} 只有标题行，缺截面特性数据")
                continue
            vals = [_f(t) for t in lines[i].split(",")]
            i += 1
            if len(vals) < 6:
                errors.append(
                    f"截面 {sid} 的特性行只有 {len(vals)} 个数，至少要 6 个"
                    f"（AREA, ASy, ASz, Ixx, Iyy, Izz）")
                i = _skip_to_header(lines, i)
                continue
            fib: list[float] = []
            if i < len(lines):
                cand = [_f(t) for t in lines[i].split(",")]
                # 第 3 行是纤维距离；若上一行已被吃掉，这里可能是第 4 行
                # （Y1..Zzz，前四位通常为 0），用"前四位不全为零"区分。
                if len(cand) >= 10 and any(abs(x) > 0 for x in cand[:4]):
                    fib = cand
                    i += 1
            i = _skip_to_header(lines, i)
            if vals[0] <= 0:
                errors.append(f"截面 {sid} 的面积 {vals[0]:g} ≤ 0，不可用")
                continue
            if vals[4] <= 0 or vals[5] <= 0:
                # 索截面本来就是 A + 0，不为它报警；只对真正用于梁的截面报，
                # 否则一座斜拉桥导入后会被几十条"零惯矩"淹没（判断在调用方）。
                zero_i.append(sid)
            reals.append(_real_from_vals(sid, vals, fib, len_to_m))
        break
    return reals, errors, warns, zero_i


def _is_sec_header(line: str) -> bool:
    """这一行是不是 ``iSEC, TYPE, ...``？

    判据是「首字段是整数 **且** 第二字段是已知截面类型」。只看首字段会把
    ``0, 0, 0, 0`` 这种全零数据行当成 0 号截面——实测就是这么误报的。
    """
    f = [t.strip() for t in line.split(",")]
    return len(f) >= 3 and _is_int(f[0]) and f[1].upper() in _SEC_TYPES


def _skip_to_header(lines: list[str], i: int) -> int:
    while i < len(lines) and not _is_sec_header(lines[i]):
        i += 1
    return i


def _is_int(tok: str) -> bool:
    try:
        int(tok)
        return True
    except (TypeError, ValueError):
        return False


def _parse_nodes(secs: list[_Sec], len_to_m: float
                 ) -> tuple[list[Node3D], list[str]]:
    nodes: list[Node3D] = []
    errors: list[str] = []
    seen: set[int] = set()
    for s in secs:
        if s.name != "NODE":
            continue
        for ln in s.lines:
            f = [t.strip() for t in ln.split(",")]
            if len(f) < 4:
                continue
            try:
                nid = int(f[0])
            except ValueError:
                continue
            if nid in seen:
                errors.append(f"节点 {nid} 重复定义")
                continue
            seen.add(nid)
            nodes.append(Node3D(id=nid, x=_f(f[1]) * len_to_m,
                                y=_f(f[2]) * len_to_m, z=_f(f[3]) * len_to_m))
        break
    return nodes, errors


def _parse_elements(secs: list[_Sec]
                    ) -> tuple[list[tuple[int, str, int, int, int, int]],
                               list[str], list[str]]:
    """``*ELEMENT`` → (id, kind, mat, sec, n1, n2)。

    行格式：``iEL, TYPE, iMAT, iPRO, iN1, iN2, ANGLE, iSUB, EXVAL``。
    ANGLE（β 角）与 iSUB 本程序表示不了，各给一条告警。
    """
    rows: list[tuple[int, str, int, int, int, int]] = []
    errors: list[str] = []
    warns: list[str] = []
    bad_kind: set[str] = set()
    angled: list[int] = []
    subdiv: list[int] = []

    for s in secs:
        if s.name != "ELEMENT":
            continue
        for ln in s.lines:
            f = [t.strip() for t in ln.split(",")]
            if len(f) < 6:
                continue
            try:
                eid = int(f[0])
                mat, sec = int(f[2]), int(f[3])
                n1, n2 = int(f[4]), int(f[5])
            except ValueError:
                continue
            typ = f[1].upper()
            kind = _KIND_FROM_MIDAS.get(typ)
            if kind is None:
                bad_kind.add(typ)
                continue
            if len(f) > 6 and abs(_f(f[6])) > 1e-9:
                angled.append(eid)
            if len(f) > 7 and _f(f[7]) != 0:
                subdiv.append(eid)
            rows.append((eid, kind, mat, sec, n1, n2))
        break

    if bad_kind:
        errors.append(f"单元类型 {'、'.join(sorted(bad_kind))} 不支持（本程序只有"
                      f"梁/桁架/索），相关单元已跳过")
    if angled:
        warns.append(
            f"{len(angled)} 个单元的 β 角（截面转角）≠ 0：本程序的梁局部轴由全局"
            f" z 轴投影唯一确定，表示不了 β，这些单元的横向弯曲方向可能与 MIDAS "
            f"不同（单元 {angled[:6]}{'…' if len(angled) > 6 else ''}）")
    if subdiv:
        warns.append(f"{len(subdiv)} 个单元带细分标志（iSUB≠0），已按单段梁处理")
    return rows, errors, warns


def _parse_constraints(secs: list[_Sec]) -> tuple[list[Boundary3D], list[str]]:
    """``*CONSTRAINT`` 的六位标志 → 自由度闭区间。

    先把连续的 1 收成区段**再**建对象：``Boundary3D.dofs`` 是不可变元组，
    边建边改会让每段都退化成单自由度（第一版就是这么错的）。
    """
    out: list[Boundary3D] = []
    warns: list[str] = []
    odd: set[str] = set()
    moved: list[str] = []
    for s in secs:
        if s.name != "CONSTRAINT":
            continue
        for ln in s.lines:
            f = [t.strip() for t in ln.split(",")]
            if len(f) < 2:
                continue
            # 首字段是**节点列表**：``1`` / ``1 18 35 52 69`` / ``1to5`` 都合法。
            # 旧版按单个整数解析，遇到多节点行 ``int("1 18 35 52 69")`` 直接
            # ValueError 跳过 → 整行约束静默丢失、模型变成机构（实测 t_beam_30m
            # 与 frame_b 都是这个死法，0 个约束却"导入成功"）。
            nids = _expand_nodes(f[0])
            if not nids:
                continue
            code = f[1].replace(" ", "")
            if not code:
                continue
            code = code.ljust(6, "0")[:6]
            flags = [ch == "1" for ch in code]
            odd |= {ch for ch in code if ch not in "012"}
            for nid in nids:
                run_start: int | None = None
                for d in range(1, 7):
                    if flags[d - 1]:
                        if run_start is None:
                            run_start = d
                        if d == 6:
                            out.append(Boundary3D(node=nid, dofs=(run_start, 6)))
                            run_start = None
                    elif run_start is not None:
                        out.append(Boundary3D(node=nid, dofs=(run_start, d - 1)))
                        run_start = None
            if len(f) >= 3:
                vals = [_f(t) for t in f[2:8]]
                if any(abs(v) > 0 for v in vals):
                    moved.append(f"节点 {nids} {vals}")
        break
    if odd:
        warns.append(f"约束标志里出现了非 0/1/2 的字符 {'、'.join(sorted(odd))}，"
                     f"已按「未约束」处理")
    if moved:
        warns.append(
            f"{len(moved)} 个节点的强制位移无法完整表达（``Boundary3D.value`` "
            f"只能取单个标量）：{'；'.join(moved[:4])}")
    return out, warns


def _parse_mct_spdisp(
    secs: list[_Sec], nodes: list[Node3D], rigid_bounds: list[Boundary3D],
    spring_bounds: list[Boundary3D], len_to_m: float, has_stage: bool,
) -> tuple[list[Boundary3D], list[str], list[str], list[str]]:
    """解析 *SPDISP 支座强制位移 → Boundary3D.value（仅全局坐标、单工况）。

    行格式 NODE_LIST, FLAG, Dx, Dy, Dz, Rx, Ry, Rz, GROUP；FLAG 六位 1/0。
    Midas 规定被指定的自由度会自动成为支承，因此未在 *CONSTRAINT 出现的 DOF
    也补成刚性约束；已在 *CONSTRAINT 的 DOF 在原区间内按值拆分。与弹簧重叠、
    LOCALAXIS、*STAGE、多工况或重复冲突均显式 losses/errors，不静默套用。
    """
    if not any(s.name == "SPDISP" for s in secs):
        return list(rigid_bounds), [], [], []
    if has_stage:
        return list(rigid_bounds), [], [
            "MCT 同时含 *STAGE 与 *SPDISP：施工阶段强制位移/支座组激活尚未还原，"
            "*SPDISP 未导入"], []
    if any(s.name == "LOCALAXIS" for s in secs):
        return list(rigid_bounds), [], [
            "MCT 含 *LOCALAXIS（节点局部坐标系）：*SPDISP 可能按局部方向给出，"
            "当前只支持全局方向，*SPDISP 未导入"], []

    node_ids = {int(n.id) for n in nodes}
    used = ""
    cases: set[str] = set()
    records: list[tuple[list[int], str, list[float]]] = []
    notes: list[str] = []
    losses: list[str] = []
    errors: list[str] = []

    for sec in secs:
        if sec.name == "USE-STLD":
            used = sec.arg.split(",", 1)[0].strip()
            if not used and sec.lines:
                used = sec.lines[0].split(",", 1)[0].strip()
            continue
        if sec.name != "SPDISP":
            continue
        rows = ([sec.arg] if sec.arg.strip() else []) + sec.lines
        for ln in rows:
            f = [t.strip() for t in ln.split(",")]
            if len(f) < 8:
                errors.append(
                    f"*SPDISP 行字段不足（需节点、FLAG、6 个位移）：{ln[:70]}")
                continue
            nids = _expand_nodes(f[0])
            if not nids:
                errors.append(f"*SPDISP 节点列表为空/非法：{f[0]!r}")
                continue
            bad_n = sorted(set(nids) - node_ids)
            if bad_n:
                errors.append(f"*SPDISP 引用了不存在的节点 {bad_n[:8]}")
                continue
            flag = f[1].replace(" ", "").upper()
            if len(flag) != 6 or any(ch not in "01" for ch in flag):
                errors.append(f"*SPDISP FLAG 必须是 6 位 0/1：{f[1]!r}")
                continue
            vals: list[float] = []
            row_bad = False
            for i in range(6):
                tok = f[2 + i]
                if not tok:
                    v = 0.0
                else:
                    v = _strict_number(tok)
                    if v is None:
                        errors.append(f"*SPDISP 位移非有限数值：{tok!r}")
                        row_bad = True
                        break
                vals.append(float(v))
            if row_bad:
                continue
            nonzero_unflagged = [i + 1 for i, ch in enumerate(flag)
                                 if ch == "0" and abs(vals[i]) > 1e-12]
            if nonzero_unflagged:
                losses.append(
                    f"*SPDISP 节点 {nids[:6]} 的 FLAG 未启用自由度 "
                    f"{nonzero_unflagged} 却输入非零位移，该行未导入")
                continue
            if flag == "000000":
                continue
            vals_m = [v * len_to_m if i < 3 else v
                      for i, v in enumerate(vals)]
            if used:
                cases.add(used)
            records.append((nids, flag, vals_m))

    if errors:
        return list(rigid_bounds), [], losses, errors
    if not records:
        return list(rigid_bounds), [], losses, []
    if len(cases) > 1:
        losses.append(
            "MCT 含多个带 *SPDISP 的荷载工况（" + "、".join(sorted(cases))
            + "）：当前边界只能保留一组强制位移，*SPDISP 未导入")
        return list(rigid_bounds), [], losses, []

    sp_map: dict[tuple[int, int], float] = {}
    for nids, flag, vals_m in records:
        for nid in nids:
            for i, ch in enumerate(flag, start=1):
                if ch != "1":
                    continue
                key = (int(nid), i)
                v = float(vals_m[i - 1])
                if key in sp_map:
                    if abs(sp_map[key] - v) > max(
                            1e-12, 1e-12 * max(abs(sp_map[key]), abs(v))):
                        errors.append(
                            f"*SPDISP 节点 {nid} DOF{i} 重复定义不同强制位移"
                            f"（{sp_map[key]:g} vs {v:g}）")
                    continue
                sp_map[key] = v
    if errors:
        return list(rigid_bounds), [], losses, errors
    if not sp_map:
        return list(rigid_bounds), [], losses, []

    spring_pairs = {
        (int(b.node), d) for b in spring_bounds
        for d in range(int(b.dofs[0]), int(b.dofs[1]) + 1)
    }
    for nid, d in sorted(k for k in sp_map if k in spring_pairs):
        losses.append(
            f"*SPDISP 节点 {nid} DOF{d} 与弹性支承重叠：当前边界不支持"
            "弹性支承与强制位移组合，该自由度未导入")
        sp_map.pop((nid, d), None)
    if not sp_map:
        return list(rigid_bounds), [], losses, []

    touched = sorted({nid for nid, _d in sp_map})
    node_map: dict[int, dict[int, float]] = {nid: {} for nid in touched}
    for b in rigid_bounds:
        nid = int(b.node)
        if nid not in node_map:
            continue
        for d in range(int(b.dofs[0]), int(b.dofs[1]) + 1):
            old = node_map[nid].get(d)
            v = float(b.value)
            if old is not None and abs(old - v) > max(
                    1e-12, 1e-12 * max(abs(old), abs(v))):
                errors.append(
                    f"基础约束节点 {nid} DOF{d} 重复且值不同（{old:g} vs {v:g}）")
            node_map[nid][d] = v
    if errors:
        return list(rigid_bounds), [], losses, errors
    for (nid, d), v in sp_map.items():
        node_map[nid][d] = float(v)

    out = [b for b in rigid_bounds if int(b.node) not in node_map]
    for nid in touched:
        dm = node_map[nid]
        runs: list[list[float]] = []
        for d in sorted(dm):
            v = float(dm[d])
            if (runs and d == int(runs[-1][1]) + 1
                    and abs(v - runs[-1][2]) <= max(
                        1e-12, 1e-12 * max(abs(v), abs(runs[-1][2])))):
                runs[-1][1] = float(d)
            else:
                runs.append([float(d), float(d), v])
        for a, b, v in runs:
            out.append(Boundary3D(node=int(nid), dofs=(int(a), int(b)),
                                  value=float(v)))
    notes.append(
        f"*SPDISP：{len(sp_map)} 个节点自由度强制位移已写入 Boundary3D.value"
        f"（平动 ×{len_to_m:g}，转动保持 rad）")
    return out, notes, losses, errors


def _expand_nodes(token: str) -> list[int]:
    """Midas 列表：支持 ``1``、``1 2 5`` 与 ``1to5``（大小写不敏感）。"""
    out: list[int] = []
    for part in token.replace(",", " ").split():
        lo = part.lower()
        if "to" in lo:
            pos = lo.index("to")
            a, b = part[:pos], part[pos + 2:]
            try:
                out.extend(range(int(a), int(b) + 1))
            except ValueError:
                continue
        elif _is_int(part):
            out.append(int(part))
    return out


def _parse_rigidlinks(
    secs: list[_Sec],
    nodes: list[Node3D],
) -> tuple[Any, list[str], list[str]]:
    """``*RIGIDLINK`` 主从刚体约束 → ``*CE``。

    行格式 ``M-NODE, DOF, S-NODE LIST, GROUP``；``DOF`` 为六位编码
    ``DX DY DZ RX RY RZ``（1=约束），从节点列表支持单号、空格列表与
    ``1to5``。节点坐标已按 ``*UNIT`` 换算为米，故 CE 中的 ``θ×r`` 力臂
    直接是米制系数；平动列同时写入 Midas 的刚体转角耦合项，而非把分离
    节点错误地退化成 ``u_s=u_m``。

    每条生成的 CE 附带 Python-only ``source`` 元数据（主节点/DOF/从节点/
    组名），供 MCT 导出校验 CE 与坐标仍一致后回写 ``*RIGIDLINK``；元数据
    不写 ``.dat``、不进 JSON，也不会让任意 CE/刚域被误判为刚接。

    返回 ``(LinkTransfer, notes, errors)``；结构数据非法进 ``errors``，
    由 ``read_mct_text`` 保持「不抛异常、失败给中文清单」的契约。
    """
    from midas_link_transfer import (
        LinkTransfer, rigid_dof_flags, rigid_link_equations,
    )

    coords = {int(n.id): (float(n.x), float(n.y), float(n.z)) for n in nodes}
    ces: list[Any] = []
    notes: list[str] = []
    errors: list[str] = []
    cid = 1
    idx = 0
    for sec in secs:
        if sec.name != "RIGIDLINK":
            continue
        for ln in sec.lines:
            idx += 1
            parts = [p.strip() for p in ln.split(",", 3)]
            if len(parts) < 3:
                errors.append(
                    f"*RIGIDLINK #{idx} 行格式错误（需 M-NODE, DOF, S-NODE LIST）: {ln}")
                continue
            if not _is_int(parts[0]):
                errors.append(
                    f"*RIGIDLINK #{idx} 主节点必须是整数: {parts[0]!r}")
                continue
            master = int(parts[0])
            raw_dof = parts[1].replace(" ", "")
            group = parts[3].strip() if len(parts) > 3 else ""
            slaves = _expand_nodes(parts[2])
            try:
                flags = rigid_dof_flags(raw_dof)
            except ValueError as exc:
                errors.append(f"*RIGIDLINK #{idx} {exc}")
                continue
            dof_norm = "".join("1" if f else "0" for f in flags)
            try:
                rows = rigid_link_equations(
                    master, slaves, dof_norm, node_coords=coords,
                    next_ce_id=cid, label=f"*RIGIDLINK #{idx}",
                    source={"kind": "mct_rigidlink", "row": idx,
                            "master": master, "dof": dof_norm,
                            "slaves": [int(s) for s in slaves],
                            "group": group})
            except ValueError as exc:
                errors.append(str(exc))
                continue
            ces.extend(rows)
            cid += len(rows)
    if ces:
        notes.append(
            f"*RIGIDLINK：{idx} 条主从定义已转换为 {len(ces)} 条 *CE"
            "（含主节点转角对从节点的刚体力臂；小位移罚函数口径）。")
    return LinkTransfer(constraints=tuple(ces)), notes, errors


_RELEASE_COMPONENTS = ("N", "VY", "VZ", "T", "MY", "MZ")
_SPRING_DOFS = ("DX", "DY", "DZ", "RX", "RY", "RZ")


def _parse_frame_releases(
    secs: list[_Sec],
    elements: list[Element3D],
    etypes: list[ElemTypeDef3D],
) -> tuple[list[Release3D], list[str], list[str]]:
    """``*FRAME-RLS`` 两行记录 → ``Release3D``（``*RELEASE``）。

    MCT 每组两行::

        ELEM_LIST, FLAG-i, Fxi, Fyi, Fzi, Mxi, Myi, Mzi
                  FLAG-j, Fxj, Fyj, Fzj, Mxj, Myj, Mzj, GROUP

    六位旗标依次对应局部 ``Fx/Fy/Fz/Mx/My/Mz``，即 FEM 的
    ``N/VY/VZ/T/MY/MZ``；1=全释放，0=保持连接。FEM ``*RELEASE`` 只支持
    全释放，故旗标后任一非零数值（部分刚接/半刚接）都显式进入 errors，
    不静默当成全释放。元素必须存在且为 ``BEAM``（BEAM7 暂不支持）。
    """
    elem_by_id = {int(e.id): e for e in elements}
    kind_by_id = {int(t.id): str(t.kind).upper() for t in etypes}
    merged: dict[tuple[int, str], set[str]] = {}
    order: list[tuple[int, str]] = []
    notes: list[str] = []
    errors: list[str] = []
    n_records = 0

    def parse_flag(raw: str, label: str) -> tuple[bool, ...]:
        text = str(raw or "").strip().replace(" ", "")
        if not text:
            raise ValueError(f"{label} 缺少六位释放旗标")
        if len(text) > 6 or any(ch not in "01" for ch in text):
            raise ValueError(f"{label} 必须是 1/0 组成的六位旗标: {raw!r}")
        text = text.zfill(6)
        return tuple(ch == "1" for ch in text)

    def has_nonzero_fixity(tokens: list[str], label: str) -> bool:
        nonzero = False
        for tok in tokens[:6]:
            t = tok.strip()
            if not t:
                continue
            try:
                val = float(t)
            except ValueError as exc:
                raise ValueError(f"{label} 的释放数值非法: {t!r}") from exc
            if not math.isfinite(val):
                raise ValueError(f"{label} 的释放数值必须有限: {t!r}")
            if abs(val) > 1e-12:
                nonzero = True
        return nonzero

    for sec in secs:
        if sec.name != "FRAME-RLS":
            continue
        lines = sec.lines
        if len(lines) % 2 != 0:
            errors.append(
                f"*FRAME-RLS 数据行必须成对出现（元素行 + 另一端旗标行），"
                f"当前 {len(lines)} 行")
        i = 0
        while i + 1 < len(lines):
            l1, l2 = lines[i], lines[i + 1]
            i += 2
            n_records += 1
            label = f"*FRAME-RLS #{n_records}"
            try:
                p1 = [p.strip() for p in l1.split(",")]
                p2 = [p.strip() for p in l2.split(",")]
                if len(p1) < 2 or not p2 or not p2[0]:
                    raise ValueError(
                        f"{label} 行格式错误（需元素行 ELEM_LIST, FLAG-i... 与 "
                        f"第二行 FLAG-j...）: {l1} / {l2}")
                eids = _expand_nodes(p1[0])
                if not eids:
                    raise ValueError(f"{label} 元素列表为空或无法解析: {p1[0]!r}")
                flags_i = parse_flag(p1[1], f"{label} FLAG-i")
                flags_j = parse_flag(p2[0], f"{label} FLAG-j")
                if has_nonzero_fixity(p1[2:8], f"{label} i 端") or \
                        has_nonzero_fixity(p2[1:7], f"{label} j 端"):
                    raise ValueError(
                        f"{label} 含非零部分刚接/半刚接数值；FEM *RELEASE "
                        "仅支持全释放（旗标后的数值全为 0），拒绝静默按全释放处理")
                for eid in eids:
                    e = elem_by_id.get(eid)
                    if e is None:
                        raise ValueError(f"{label} 引用了不存在的单元 {eid}")
                    kind = kind_by_id.get(int(e.etype), "?")
                    if kind != "BEAM":
                        raise ValueError(
                            f"{label} 仅支持 BEAM 单元（BEAM7 暂不支持），"
                            f"单元 {eid} 是 {kind}")
                types_i = [c for c, b in zip(_RELEASE_COMPONENTS, flags_i) if b]
                types_j = [c for c, b in zip(_RELEASE_COMPONENTS, flags_j) if b]
                for eid in eids:
                    for end, types in (("I", types_i), ("J", types_j)):
                        if not types:
                            continue
                        key = (eid, end)
                        if key not in merged:
                            merged[key] = set()
                            order.append(key)
                        merged[key].update(types)
            except ValueError as exc:
                errors.append(str(exc))

    releases = [
        Release3D(
            elem=eid, end=end,
            types=[c for c in _RELEASE_COMPONENTS if c in merged[(eid, end)]])
        for eid, end in order
    ]
    if releases:
        notes.append(
            f"*FRAME-RLS：{n_records} 组两行定义已转换为 {len(releases)} 条 *RELEASE"
            "（BEAM 全释放；部分刚接数值不支持）。")
    return releases, notes, errors


def _parse_elasticlinks(
    secs: list[_Sec],
    nodes: list[Node3D],
    elements: list[Element3D],
    etypes: list[ElemTypeDef3D],
    force_to_n: float,
    len_to_m: float,
    *,
    next_elem_id: int = 1,
    next_ce_id: int = 1,
    has_stage: bool = False,
) -> tuple[Any, tuple[dict[str, Any], ...], list[str], list[str]]:
    """``*ELASTICLINK`` GEN/RIGID → SPRING/CE；TENS/COMP → 活动集元数据。

    同时兼容 Midas 真实导出带 ``iLINK`` 前缀的格式与旧文档省略 ``iLINK`` 的
    格式。真实 GEN 行::

        iLINK, N1, N2, GEN, ANGLE, R_SDx..R_SRz, SDx..SRz, bSHEAR, DRy, DRz, GROUP

    平动刚度按 ``force/length``、转动刚度按 ``force×length`` 换算到 N/m、
    N·m/rad。GEN 的 ``R_SD*=YES`` 按等自由度 CE，非零刚度按 SPRING；RIGID
    GEN 六自由度按 R_SD 生成等自由度 CE；RIGID 六自由度全部 CE。
    TENS/COMP 仅接受单自由度正刚度、无刚性、全局轴向且无剪切位置，保留为
    Python-only 元数据并交由 ``solver_3d.solve()`` 活动集求解；与 ``*STAGE``
    组合、非零连接角、``bSHEAR=YES`` 或非法数值均显式拒绝，不静默退化。
    """
    from types import SimpleNamespace
    from midas_link_transfer import LinkTransfer, elastic_link_to_fem
    from midas_tenscomp import normalize_tenscomp_meta

    node_ids = {int(n.id) for n in nodes}
    springs: list[Any] = []
    ces: list[Any] = []
    tenscomp: list[dict[str, Any]] = []
    skipped: list[str] = []
    notes: list[str] = []
    errors: list[str] = []
    eid, cid = int(next_elem_id), int(next_ce_id)
    n_records = 0

    def _is_bool_token(tok: str) -> bool:
        return str(tok).strip().upper() in (
            "YES", "NO", "Y", "N", "TRUE", "FALSE", "1", "0")

    def _yesno(tok: str, label: str) -> bool:
        s = str(tok).strip().upper()
        if s in ("YES", "Y", "TRUE", "1"):
            return True
        if s in ("NO", "N", "FALSE", "0"):
            return False
        raise ValueError(f"{label} 需要 YES/NO 或 1/0: {tok!r}")

    def _num(tok: str, label: str) -> float:
        try:
            v = float(tok)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"{label} 数值非法: {tok!r}") from exc
        if not math.isfinite(v):
            raise ValueError(f"{label} 数值必须有限: {tok!r}")
        return v

    for sec in secs:
        if sec.name != "ELASTICLINK":
            continue
        for ln in sec.lines:
            n_records += 1
            label = f"*ELASTICLINK #{n_records}"
            try:
                p = [x.strip() for x in ln.split(",")]
                if len(p) < 5:
                    raise ValueError(f"{label} 行字段不足: {ln}")
                # 真实 Midas 导出 : iLINK, iNODE1, iNODE2, LINK, ANGLE, ...
                # 旧参考写法省略 iLINK : iNODE1, iNODE2, LINK, ANGLE, ...
                if len(p) > 3 and p[3].upper() in ("GEN", "RIGID", "TENS", "COMP"):
                    link_id: int | None = int(p[0])
                    ni, nj = int(p[1]), int(p[2])
                    kind, angle_idx, tail = p[3].upper(), 4, p[5:]
                else:
                    link_id = None
                    ni, nj = int(p[0]), int(p[1])
                    kind, angle_idx, tail = p[2].upper(), 3, p[4:]
                if kind not in ("GEN", "RIGID", "TENS", "COMP"):
                    raise ValueError(f"{label} LINK 类型不支持: {kind}")
                if ni not in node_ids or nj not in node_ids:
                    raise ValueError(
                        f"{label} 引用了不存在的节点 {ni}/{nj}")
                if angle_idx >= len(p):
                    raise ValueError(f"{label} 缺少 ANGLE")
                angle = _num(p[angle_idx], f"{label} ANGLE")
                if abs(angle) > 1e-12:
                    raise ValueError(
                        f"{label} ANGLE={angle:g} 非零，FEM SPRING/CE 只支持"
                        "全局自由度，拒绝静默忽略连接角")

                if kind in ("GEN", "TENS", "COMP"):
                    has_rigid_flags = (
                        len(tail) >= 14
                        and all(_is_bool_token(t) for t in tail[:6]))
                    if has_rigid_flags:
                        rigid = [_yesno(t, f"{label} R_SD") for t in tail[:6]]
                        val_tokens, rest = tail[6:12], tail[12:]
                    else:
                        rigid = [False] * 6
                        val_tokens, rest = tail[:6], tail[6:]
                    if len(val_tokens) < 6:
                        raise ValueError(
                            f"{label} GEN 需要 6 个刚度 SDx..SRz，实际 "
                            f"{len(val_tokens)} 个")
                    stiffness = [
                        _num(t, f"{label} 刚度[{i}]") for i, t in enumerate(val_tokens)
                    ]
                    explicit_bshear = bool(rest and _is_bool_token(rest[0]))
                    bshear = (_yesno(rest[0], f"{label} bSHEAR")
                              if explicit_bshear else False)
                    dr_tokens = rest[1:3] if explicit_bshear else rest[:2]
                    dr_vals = [
                        _num(t, f"{label} DR") for t in dr_tokens if t.strip()
                    ]
                    if bshear:
                        raise ValueError(
                            f"{label} bSHEAR=YES 的剪切弹簧位置耦合未支持，"
                            "拒绝静默忽略 DRy/DRz")
                    if not explicit_bshear and any(abs(v) > 1e-12 for v in dr_vals):
                        raise ValueError(
                            f"{label} 含非零剪切位置 DRy/DRz 但无 bSHEAR 标志，"
                            "拒绝静默忽略")
                    if explicit_bshear:
                        group = rest[3].strip() if len(rest) > 3 else ""
                    else:
                        group = rest[2].strip() if len(rest) > 2 else ""
                    rigid_flags = [bool(x) for x in rigid]
                    raw_stiffness = [float(x) for x in stiffness]
                    obj = SimpleNamespace(
                        node_i=ni, node_j=nj, link="GEN", angle=angle,
                        stiffness=stiffness, rigid=rigid)
                else:  # RIGID
                    explicit_bshear = bool(tail and _is_bool_token(tail[0]))
                    bshear = (_yesno(tail[0], f"{label} bSHEAR")
                              if explicit_bshear else False)
                    dr_tokens = tail[1:3] if explicit_bshear else tail[:2]
                    dr_vals = [
                        _num(t, f"{label} DR") for t in dr_tokens if t.strip()
                    ]
                    if bshear:
                        raise ValueError(
                            f"{label} bSHEAR=YES 的剪切弹簧位置耦合未支持，"
                            "拒绝静默忽略 DRy/DRz")
                    if not explicit_bshear and any(abs(v) > 1e-12 for v in dr_vals):
                        raise ValueError(
                            f"{label} 含非零剪切位置 DRy/DRz 但无 bSHEAR 标志，"
                            "拒绝静默忽略")
                    if explicit_bshear:
                        group = tail[3].strip() if len(tail) > 3 else ""
                    else:
                        group = tail[2].strip() if len(tail) > 2 else ""
                    rigid_flags = [True] * 6
                    raw_stiffness = [0.0] * 6
                    obj = SimpleNamespace(
                        node_i=ni, node_j=nj, link="RIGID", angle=angle,
                        stiffness=[0.0] * 6, rigid=[True] * 6)

                trans_scale = force_to_n / len_to_m
                rot_scale = force_to_n * len_to_m
                stiffness_si = [
                    raw_stiffness[i] * (trans_scale if i < 3 else rot_scale)
                    for i in range(6)
                ]
                dry = float(dr_vals[0]) if dr_vals else 0.0
                drz = float(dr_vals[1]) if len(dr_vals) > 1 else 0.0
                if kind in ("TENS", "COMP"):
                    if has_stage:
                        raise ValueError(
                            f"{label} TENS/COMP 单向连接与 *STAGE 暂不支持组合")
                    tc = normalize_tenscomp_meta({
                        "row": n_records, "link_id": link_id,
                        "node_i": ni, "node_j": nj, "link": kind,
                        "angle": 0.0, "rigid": rigid_flags,
                        "stiffness": stiffness_si, "bSHEAR": False,
                        "dry": dry, "drz": drz, "group": group,
                    })
                    tenscomp.append(tc)
                    continue
                src = {
                    "kind": "mct_elasticlink", "row": n_records,
                    "link_id": link_id, "node_i": ni, "node_j": nj,
                    "link": kind, "angle": 0.0,
                    "rigid": rigid_flags, "stiffness": stiffness_si,
                    "bSHEAR": False, "dry": dry, "drz": drz,
                    "group": group,
                }
                tr = elastic_link_to_fem(
                    [obj], next_elem_id=eid, next_ce_id=cid,
                    unit_scale=trans_scale, rot_unit_scale=rot_scale,
                    source=src)
                springs.extend(tr.springs)
                ces.extend(tr.constraints)
                skipped.extend(tr.skipped)
                eid += len(tr.springs)
                cid += len(tr.constraints)
            except (TypeError, ValueError) as exc:
                msg = str(exc)
                errors.append(msg if msg.startswith("*ELASTICLINK") else f"{label}: {msg}")

    if springs or ces:
        converted = max(0, n_records - len(tenscomp))
        notes.append(
            f"*ELASTICLINK：{converted} 条 GEN/RIGID 定义已转换为 {len(springs)} 个 SPRING"
            f" 与 {len(ces)} 条 *CE（GEN/RIGID；平动/转动单位分开换算）。")
    if tenscomp:
        notes.append(
            f"*ELASTICLINK：{len(tenscomp)} 条 TENS/COMP 单向连接已保留为"
            "内存元数据；线性梁格求解将走活动集迭代，MCT 导出可无损回写。")
    if skipped:
        notes.append(
            f"*ELASTICLINK：{len(skipped)} 个未设刚度/刚性的自由度按自由降级"
            f"（{skipped[0]}{'…' if len(skipped) > 1 else ''}）；该降级会写入"
            "导入工程 JSON 的 notes，按自由处理后导入模型可能比 Midas 更柔，"
            "线性位移/内力不可直接等同于原模型，请核对连接刚度定义。"
            "本程序不猜测未给出的刚度值。")
    return (LinkTransfer(tuple(springs), tuple(ces), tuple(skipped)),
            tuple(tenscomp), notes, errors)


def _parse_springs(
    secs: list[_Sec],
    nodes: list[Node3D],
    force_to_n: float,
    len_to_m: float,
) -> tuple[list[Boundary3D], list[str], list[str]]:
    """``*SPRING`` 点弹簧支座 → ``Boundary3D(..., k=...)``（``*BOUNDARY K=``）。

    支持 Midas 常见导出 ``NODE, LINEAR, SDx..SRz, GROUP, FROMTYPE, EFFAREA,
    Kx, Ky, Kz``（Abaqus 风格的旧写法 ``NODE, SDx..SRz, GROUP`` 也可读）。
    平动刚度 SDx/SDy/SDz 按 ``force/length``、转动 SRx/SRy/SRz 按
    ``force×length`` 换算到 N/m、N·m/rad；零刚度保持自由，负值/非有限值、
    非 LINEAR 类型、非零附加参数与未知节点显式进入 errors。
    """
    node_ids = {int(n.id) for n in nodes}
    out: list[Boundary3D] = []
    notes: list[str] = []
    errors: list[str] = []
    seen: dict[tuple[int, int], float] = {}
    trans_scale = float(force_to_n) / float(len_to_m)
    rot_scale = float(force_to_n) * float(len_to_m)
    n_records = 0

    def _num(tok: str, label: str) -> float:
        try:
            val = float(tok)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"{label} 数值非法: {tok!r}") from exc
        if not math.isfinite(val):
            raise ValueError(f"{label} 数值必须有限: {tok!r}")
        return val

    def _numeric(tok: str) -> bool:
        try:
            float(tok)
            return True
        except (TypeError, ValueError):
            return False

    for sec in secs:
        if sec.name != "SPRING":
            continue
        for ln in sec.lines:
            n_records += 1
            label = f"*SPRING #{n_records}"
            try:
                p = [x.strip() for x in ln.split(",")]
                if len(p) < 7:
                    raise ValueError(f"{label} 字段不足: {ln}")
                nids = _expand_nodes(p[0])
                if not nids:
                    raise ValueError(f"{label} 节点列表为空或无法解析: {p[0]!r}")
                start = 1
                if not _numeric(p[1]):
                    kind = p[1].upper()
                    if kind != "LINEAR":
                        raise ValueError(
                            f"{label} 类型 {kind} 不支持（仅 LINEAR 线性点弹簧；"
                            "TENS/COMP/MULTI 等非线性另立）")
                    if p[2].strip().upper() in (
                            "YES", "NO", "Y", "N", "TRUE", "FALSE"):
                        raise ValueError(
                            f"{label} 新版带 F_SD 旗标/阻尼扩展的 *SPRING 格式"
                            "尚未支持，拒绝按旧六刚度格式误解析")
                    start = 2
                vals_tokens = p[start:start + 6]
                if len(vals_tokens) < 6:
                    raise ValueError(
                        f"{label} 需要 6 个 SDx..SRz 刚度，实际 {len(vals_tokens)} 个")
                vals = [
                    _num(tok, f"{label} 刚度[{i}]") for i, tok in enumerate(vals_tokens)
                ]
                # start+6 起依次为 GROUP, FROMTYPE, EFFAREA, Kx, Ky, Kz；
                # 旧无类型格式只有 GROUP。附加参数非零时不能确定其力学含义，拒绝。
                tail = p[start + 6:]
                extras = tail[1:6]
                for i, tok in enumerate(extras):
                    if not tok.strip():
                        continue
                    extra_val = _num(tok, f"{label} 附加字段[{i}]")
                    if abs(extra_val) > 1e-12:
                        raise ValueError(
                            f"{label} 附加 FROMTYPE/EFFAREA/Kx/Ky/Kz 非零"
                            f"（{extra_val:g}），暂不支持，拒绝静默忽略")
                for nid in nids:
                    if nid not in node_ids:
                        raise ValueError(f"{label} 引用了不存在的节点 {nid}")
                scales = (trans_scale, trans_scale, trans_scale,
                          rot_scale, rot_scale, rot_scale)
                for i, (raw_k, scale) in enumerate(zip(vals, scales)):
                    k = raw_k * scale
                    if k < -1e-12:
                        raise ValueError(
                            f"{label} {_SPRING_DOFS[i]} 刚度 {k:g} 不能为负")
                    if k <= 0.0:
                        continue
                    for nid in nids:
                        key = (nid, i + 1)
                        if key in seen:
                            if abs(seen[key] - k) > max(1e-9, 1e-12 * abs(k)):
                                raise ValueError(
                                    f"{label} 节点 {nid} DOF {i + 1} 重复定义不同"
                                    f"弹簧刚度（{seen[key]:g} vs {k:g}）")
                            continue
                        seen[key] = k
                        out.append(Boundary3D(
                            node=nid, dofs=(i + 1, i + 1), k=k, value=0.0))
            except ValueError as exc:
                msg = str(exc)
                errors.append(msg if msg.startswith("*SPRING") else f"{label}: {msg}")

    if out:
        notes.append(
            f"*SPRING：{n_records} 条点弹簧定义已转换为 {len(out)} 个"
            "弹性支承自由度（平动 force/length、转动 force×length 分开换算）。")
    return out, notes, errors


def _parse_offsets(
    secs: list[_Sec],
    nodes: list[Node3D],
    rows: list[tuple[int, str, int, int, int, int]],
    len_to_m: float,
    *,
    next_node_id: int,
    next_ce_id: int = 1,
) -> tuple[list[Node3D], list[tuple[int, str, int, int, int, int]],
           Any, list[str], list[str], dict[int, dict[str, Any]]]:
    """``*OFFSET`` 梁端刚域 → 偏移端节点 + 刚体 ``*CE``。

    GLOBAL: ``ELEM_LIST, GLOBAL, RGDXi, RGDYi, RGDZi, RGDXj, RGDYj, RGDZj``；
    ELEMENT/LOCAL: ``ELEM_LIST, ELEMENT, RGDi, RGDj``（正值使 i/j 端分别沿
    局部 ``+x`` / ``-x`` 内移，梁长 ``L=L0-RGDi-RGDj``）。偏移点创建为从节点，
    原节点为主节点，按 ``u_s=u_m+θ×r`` 生成 6 条刚体 CE；BEAM 单元端点改接
    偏移点，节点荷载/支座仍留在原节点。仅支持 BEAM，负偏移、零长度、未知
    单元、重复冲突定义均进入 errors。返回的 ``offset_meta`` 为每个原节点/
    向量/偏移节点/组名记录仅内存来源，供 MCT 导出校验后还原原始几何并回写
    ``*OFFSET``。
    """
    from types import SimpleNamespace
    from midas_link_transfer import LinkTransfer, beam_offset_to_fem

    if len_to_m <= 0.0 or not math.isfinite(len_to_m):
        return nodes, rows, LinkTransfer(), [], ["*OFFSET 长度单位换算系数非法"], {}
    node_by_id = {int(n.id): n for n in nodes}
    row_by_id = {int(r[0]): r for r in rows}
    row_pos = {int(r[0]): i for i, r in enumerate(rows)}
    parsed: dict[int, dict[str, Any]] = {}
    notes: list[str] = []
    errors: list[str] = []
    n_records = 0

    def _num(tok: str, label: str) -> float:
        try:
            val = float(tok)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"{label} 数值非法: {tok!r}") from exc
        if not math.isfinite(val):
            raise ValueError(f"{label} 数值必须有限: {tok!r}")
        return val

    def _vec3(vals: list[str], label: str) -> tuple[float, float, float]:
        if len(vals) < 3:
            raise ValueError(f"{label} 需要 3 个分量")
        out = tuple(_num(vals[i], label) * len_to_m for i in range(3))
        return out  # type: ignore[return-value]

    def _same_vec(a: tuple[float, float, float],
                  b: tuple[float, float, float]) -> bool:
        return all(abs(a[i] - b[i]) <= 1e-12 * max(1.0, abs(a[i]), abs(b[i]))
                   for i in range(3))

    for sec in secs:
        if sec.name != "OFFSET":
            continue
        for ln in sec.lines:
            n_records += 1
            label = f"*OFFSET #{n_records}"
            try:
                p = [x.strip() for x in ln.split(",")]
                if len(p) < 4:
                    raise ValueError(f"{label} 字段不足: {ln}")
                eids = _expand_nodes(p[0])
                if not eids:
                    raise ValueError(f"{label} 单元列表为空或无法解析: {p[0]!r}")
                typ = p[1].upper()
                if typ == "GLOBAL":
                    if len(p) < 8:
                        raise ValueError(
                            f"{label} GLOBAL 需要 RGDXi/Yi/Zi/RGDXj/Yj/Zj 六个数")
                    vi = _vec3(p[2:5], f"{label} i 端偏移")
                    vj = _vec3(p[5:8], f"{label} j 端偏移")
                    group = p[8].strip() if len(p) > 8 else ""
                    per_elem = [(eid, vi, vj, None, None, group) for eid in eids]
                elif typ in ("ELEMENT", "LOCAL"):
                    di_raw = _num(p[2], f"{label} RGDi")
                    dj_raw = _num(p[3], f"{label} RGDj")
                    if di_raw < 0.0 or dj_raw < 0.0:
                        raise ValueError(
                            f"{label} ELEMENT 偏移 RGDi/RGDj 必须非负"
                            f"（当前 {di_raw:g}/{dj_raw:g}）")
                    di, dj = di_raw * len_to_m, dj_raw * len_to_m
                    group = p[4].strip() if len(p) > 4 else ""
                    per_elem = []
                    for eid in eids:
                        row = row_by_id.get(eid)
                        if row is None:
                            raise ValueError(f"{label} 引用了不存在的单元 {eid}")
                        if row[1] != "BEAM":
                            raise ValueError(
                                f"{label} 仅支持 BEAM 单元（TRUSS/CABLE 不支持），"
                                f"单元 {eid} 是 {row[1]}")
                        a, b = node_by_id.get(row[4]), node_by_id.get(row[5])
                        if a is None or b is None:
                            raise ValueError(f"{label} 单元 {eid} 端点节点缺失")
                        dv = (b.x - a.x, b.y - a.y, b.z - a.z)
                        L0 = math.sqrt(sum(v * v for v in dv))
                        if L0 <= 1e-12:
                            raise ValueError(f"{label} 单元 {eid} 原长为 0")
                        if di + dj >= L0 - 1e-9:
                            raise ValueError(
                                f"{label} 单元 {eid} 偏移后长度 {L0 - di - dj:g} ≤ 0")
                        ex = tuple(v / L0 for v in dv)
                        vi = (ex[0] * di, ex[1] * di, ex[2] * di)
                        vj = (-ex[0] * dj, -ex[1] * dj, -ex[2] * dj)
                        per_elem.append((eid, vi, vj, di, dj, group))  # type: ignore[arg-type]
                else:
                    raise ValueError(
                        f"{label} 偏移类型 {typ} 不支持（仅 GLOBAL/ELEMENT）")
                for eid, vi, vj, di_m, dj_m, group in per_elem:
                    row = row_by_id.get(eid)
                    if row is None:
                        raise ValueError(f"{label} 引用了不存在的单元 {eid}")
                    if row[1] != "BEAM":
                        raise ValueError(
                            f"{label} 仅支持 BEAM 单元（TRUSS/CABLE 不支持），"
                            f"单元 {eid} 是 {row[1]}")
                    if eid in parsed:
                        old_i, old_j = parsed[eid]["vi"], parsed[eid]["vj"]
                        if not (_same_vec(old_i, vi) and _same_vec(old_j, vj)):
                            raise ValueError(
                                f"{label} 单元 {eid} 重复定义不同 OFFSET，"
                                "拒绝静默覆盖")
                        continue
                    parsed[eid] = {"vi": vi, "vj": vj, "typ": typ,
                                   "di": di_m, "dj": dj_m, "group": group}
            except ValueError as exc:
                msg = str(exc)
                errors.append(msg if msg.startswith("*OFFSET") else f"{label}: {msg}")

    new_nodes = list(nodes)
    new_rows = list(rows)
    ce_offsets: list[Any] = []
    node_map: dict[int, tuple[tuple[int, int | None], tuple[int, int | None]]] = {}
    offset_meta: dict[int, dict[str, Any]] = {}
    allocated = int(next_node_id)
    for eid, rec in parsed.items():
        vi, vj = rec["vi"], rec["vj"]
        row = row_by_id[eid]
        mi, mj = int(row[4]), int(row[5])
        a, b = node_by_id[mi], node_by_id[mj]
        ni = mi
        nj = mj
        nz_i = math.sqrt(sum(v * v for v in vi)) > 1e-12
        nz_j = math.sqrt(sum(v * v for v in vj)) > 1e-12
        if not nz_i and not nz_j:
            continue
        if nz_i:
            ni = allocated
            allocated += 1
        if nz_j:
            nj = allocated
            allocated += 1
        pi = (a.x + vi[0], a.y + vi[1], a.z + vi[2]) if nz_i else (a.x, a.y, a.z)
        pj = (b.x + vj[0], b.y + vj[1], b.z + vj[2]) if nz_j else (b.x, b.y, b.z)
        if math.sqrt(sum((pj[k] - pi[k]) ** 2 for k in range(3))) <= 1e-9:
            errors.append(f"*OFFSET 单元 {eid} 应用偏移后长度为 0")
            continue
        if nz_i:
            new_nodes.append(Node3D(id=ni, x=pi[0], y=pi[1], z=pi[2]))
        if nz_j:
            new_nodes.append(Node3D(id=nj, x=pj[0], y=pj[1], z=pj[2]))
        pos = row_pos[eid]
        new_rows[pos] = (row[0], row[1], row[2], row[3], ni, nj)
        node_map[eid] = ((mi, ni if nz_i else None),
                         (mj, nj if nz_j else None))
        meta = {
            "kind": "mct_offset",
            "elem": int(eid),
            "type": str(rec["typ"]),
            "orig_n1": int(mi),
            "orig_n2": int(mj),
            "offset_n1": int(ni) if nz_i else None,
            "offset_n2": int(nj) if nz_j else None,
            "vi": [float(x) for x in vi],
            "vj": [float(x) for x in vj],
            "di": rec["di"],
            "dj": rec["dj"],
            "group": str(rec["group"]),
        }
        offset_meta[int(eid)] = meta
        ce_offsets.append(SimpleNamespace(
            elem=eid, i=list(vi), j=list(vj), source=dict(meta)))

    transfer = LinkTransfer()
    if ce_offsets:
        try:
            transfer = beam_offset_to_fem(
                ce_offsets, node_map=node_map, next_ce_id=next_ce_id)
        except ValueError as exc:
            errors.append(f"*OFFSET: {exc}")
        notes.append(
            f"*OFFSET：{n_records} 条定义作用于 {len(ce_offsets)} 个 BEAM 单元，"
            f"新增 {len(new_nodes) - len(nodes)} 个偏移节点、"
            f"{len(transfer.constraints)} 条刚体 CE。")
    return new_nodes, new_rows, transfer, notes, errors, offset_meta


def _parse_nodal_masses(
    secs: list[_Sec],
    nodes: list[Node3D],
    force_to_n: float,
    len_to_m: float,
) -> tuple[list[tuple[int, int, float]], list[str], list[str]]:
    """``*NODALMASS`` 节点质量 → FEM ``MASS`` 离散单元规格。

    行格式 ``NODE_LIST, mX, mY, mZ, rmX, rmY, rmZ [GROUP]``。平动质量单位
    为 ``force×time²/length``（N,M 下即 kg），转动质量为
    ``force×length×time²``（kg·m²），因此分别乘 ``force/length`` 与
    ``force×length`` 换算到 FEM 的 kg、kg·m²。返回 ``(node, dof, mass)``
    列表；零质量保持无质量，负值/非有限、未知节点、冲突重复进入 errors。
    """
    node_ids = {int(n.id) for n in nodes}
    out: list[tuple[int, int, float]] = []
    notes: list[str] = []
    errors: list[str] = []
    seen: dict[tuple[int, int], float] = {}
    trans_scale = float(force_to_n) / float(len_to_m)
    rot_scale = float(force_to_n) * float(len_to_m)
    n_records = 0

    def _num(tok: str, label: str) -> float:
        try:
            val = float(tok)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"{label} 数值非法: {tok!r}") from exc
        if not math.isfinite(val):
            raise ValueError(f"{label} 数值必须有限: {tok!r}")
        return val

    for sec in secs:
        if sec.name != "NODALMASS":
            continue
        for ln in sec.lines:
            n_records += 1
            label = f"*NODALMASS #{n_records}"
            try:
                p = [x.strip() for x in ln.split(",")]
                if len(p) < 7:
                    raise ValueError(f"{label} 字段不足（需节点+6 个质量分量）: {ln}")
                nids = _expand_nodes(p[0])
                if not nids:
                    raise ValueError(f"{label} 节点列表为空或无法解析: {p[0]!r}")
                vals = [_num(p[i], f"{label} 质量[{i - 1}]") for i in range(1, 7)]
                for nid in nids:
                    if nid not in node_ids:
                        raise ValueError(f"{label} 引用了不存在的节点 {nid}")
                scales = (trans_scale, trans_scale, trans_scale,
                          rot_scale, rot_scale, rot_scale)
                for i, (raw, scale) in enumerate(zip(vals, scales)):
                    mass = raw * scale
                    if mass < -1e-12:
                        raise ValueError(
                            f"{label} DOF{i + 1} 质量 {mass:g} 不能为负")
                    if mass <= 0.0:
                        continue
                    for nid in nids:
                        key = (nid, i + 1)
                        if key in seen:
                            if abs(seen[key] - mass) > max(1e-12, 1e-12 * abs(mass)):
                                raise ValueError(
                                    f"{label} 节点 {nid} DOF{i + 1} 重复定义不同"
                                    f"节点质量（{seen[key]:g} vs {mass:g}）")
                            continue
                        seen[key] = mass
                        out.append((nid, i + 1, mass))
            except ValueError as exc:
                msg = str(exc)
                errors.append(msg if msg.startswith("*NODALMASS") else f"{label}: {msg}")

    if out:
        notes.append(
            f"*NODALMASS：{n_records} 条定义转换为 {len(out)} 个 MASS 离散单元"
            "自由度（平动 kg、转动 kg·m² 分开换算）。")
    return out, notes, errors


def _beamload_uniform_q(fields: list[str]) -> tuple[float, float] | None:
    """``*BEAMLOAD`` UNILOAD：DIR 后找 ``0, v, 1, v`` → ``(v_i, v_j)``。"""
    nums: list[tuple[int, float]] = []
    for k, t in enumerate(fields):
        v = _f(t) if t.strip() else None
        if v is not None:
            nums.append((k, v))
    for a in range(len(nums) - 3):
        (k0, v0), (k1, v1), (k2, v2), (k3, v3) = nums[a:a + 4]
        if (abs(v0) < 1e-12 and abs(v2 - 1.0) < 1e-9
                and k1 == k0 + 1 and k2 == k1 + 1 and k3 == k2 + 1):
            return v1, v3
    return None


def _parse_loads(secs: list[_Sec], force_to_n: float, len_to_m: float,
                 gravity: float
                 ) -> tuple[list[NodalLoad3D], list[ElemLoad3D],
                            tuple[float, float, float] | None,
                            list[str], list[str]]:
    """``*CONLOAD`` / ``*BEAMLOAD`` / ``*SELFWEIGHT`` → 节点力、单元荷载、重力。

    三件事以前是「只告警、不落地」或直接丢：

    * ``*SELFWEIGHT`` → ``gravity``。内核有 ``*GRAVITY``，配合材料 DENS 就是
      自重积分，与 Midas 按容重×体积施加的自重同口径（**不是**把自重摊成节点
      力——那样会少一组梁端等效节点力）。
    * ``*BEAMLOAD`` → ``ElemLoad3D``。内核有 ``*ELEMENT_LOAD``，支持全局/局部
      方向的 q1→q2 线性分布，正好对应 Midas 的 UNILOAD。
    * ``*CONLOAD`` 照旧。

    ``*BEAMLOAD`` 的字段位置随版本漂过（DIR 之后可能夹 ``bPROJ`` / ``bECC`` /
    ``iREF`` / 空位），所以 UNILOAD 用「在 DIR 之后找 ``0, v, 1, v`` 这一组」
    来定 D1/P1/D2/P2，而不是按固定下标取——固定下标在实测样本里正好错 5 位。
    """
    loads: list[NodalLoad3D] = []
    elem_loads: list[ElemLoad3D] = []
    self_grav: tuple[float, float, float] | None = None
    warns: list[str] = []
    losses: list[str] = []
    has_self = False
    case = used = ""
    has_use = False

    for s in secs:
        if s.name == "STLDCASE":
            nm = (s.lines[0].split(",")[0].strip() if s.lines else
                  s.arg.split(",")[0].strip())
            case = case or nm
        elif s.name == "USE-STLD":
            has_use = True
            used = s.arg.split(",")[0].strip() or (
                s.lines[0].split(",")[0].strip() if s.lines else "")
        elif s.name == "CONLOAD":
            for ln in s.lines:
                f = [t.strip() for t in ln.split(",")]
                if len(f) < 2:
                    continue
                for nid in _expand_nodes(f[0]):
                    for d in range(1, 7):
                        v = _f(f[d]) if d < len(f) else 0.0
                        if v:
                            loads.append(NodalLoad3D(node=nid, dof=d,
                                                     value=v * force_to_n))
        elif s.name == "SELFWEIGHT":
            has_self = True
            toks = (s.arg.split(",") if s.arg else []) or []
            if len([t for t in toks if t.strip()]) < 3 and s.lines:
                toks = s.lines[0].split(",")
            vals = [_f(t) for t in toks[:3] if t.strip()]
            if len(vals) < 3:
                vals = [0.0, 0.0, -1.0]
            self_grav = (vals[0], vals[1], vals[2])
        elif s.name == "BEAMLOAD":
            for ln in s.lines:
                f = [t.strip() for t in ln.split(",")]
                if len(f) < 4:
                    continue
                cmd = f[1].upper()
                typ = f[2].upper()
                if cmd != "BEAM" or typ != "UNILOAD":
                    losses.append(
                        f"*BEAMLOAD 的 {cmd}/{typ} 未还原（只接了 BEAM/UNILOAD）："
                        f"{ln[:60]}")
                    continue
                direction = f[3].upper() or "GZ"
                if direction not in ("GX", "GY", "GZ", "LX", "LY", "LZ"):
                    losses.append(f"*BEAMLOAD 方向 {direction} 未识别：{ln[:60]}")
                    continue
                dp = _beamload_uniform_q(f[4:])
                if dp is None:
                    losses.append(
                        f"*BEAMLOAD 的 UNILOAD 没找到 D1/P1/D2/P2（``0,v,1,v``），"
                        f"该行未还原：{ln[:80]}")
                    continue
                # UNILOAD 是 force/length：N/mm → N/m 还必须乘 1/len_to_m。
                q_scale = force_to_n / len_to_m
                q1, q2 = dp[0] * q_scale, dp[1] * q_scale
                for eid in _expand_nodes(f[0]):
                    elem_loads.append(ElemLoad3D(e_from=eid, dir=direction,
                                                 q1=q1, q2=q2))

    if has_self and self_grav is not None:
        z = self_grav[2]
        if abs(z) < 1e-9 and abs(self_grav[0]) < 1e-9 and abs(self_grav[1]) < 1e-9:
            losses.append("*SELFWEIGHT 的方向向量全为零，自重未施加")
            self_grav = None
        else:
            g = gravity or GRAVITY
            # 方向向量直接进 *GRAVITY：|z|≠1 时等于自重系数，与 Midas 同义
            self_grav = (self_grav[0] * g, self_grav[1] * g, self_grav[2] * g)
    elif has_self:
        losses.append("*SELFWEIGHT 段存在但没读到方向向量，自重未施加")

    if loads and not has_use:
        warns.append(
            "文件有 *CONLOAD 但缺 *USE-STLD（未指定当前荷载工况）：在 MIDAS 里"
            "这些荷载默认不参与分析。已按「全部节点力都要」导入。")
    if case and used and case != used:
        warns.append(f"定义的荷载工况 {case} 与当前工况 {used} 不同，已一并导入")
    return loads, elem_loads, self_grav, warns, losses


def _strict_number(tok: str) -> float | None:
    """严格数值：非法或 nan/inf 返回 None（阶段定义不接受静默归零）。"""
    try:
        v = float((tok or "").strip())
    except (TypeError, ValueError):
        return None
    return v if math.isfinite(v) else None


def _parse_mct_group_defs(
    secs: list[_Sec], nodes: list[Node3D],
    rows: list[tuple[int, str, int, int, int, int]],
) -> tuple[dict[str, list[int]], set[str], set[str], list[str]]:
    """``*GROUP`` / ``*BNDR-GROUP`` / ``*LOAD-GROUP`` 定义与结构组成员。"""
    node_ids = {int(n.id) for n in nodes}
    elem_ids = {int(r[0]) for r in rows}
    groups: dict[str, list[int]] = {}
    declared_bndr: set[str] = set()
    declared_load: set[str] = set()
    errors: list[str] = []

    for sec in secs:
        if sec.name == "GROUP":
            for ln in sec.lines:
                f = [t.strip() for t in ln.split(",")]
                if len(f) < 3:
                    errors.append(f"*GROUP 行字段不足（需要 NAME, NODE_LIST, ELEM_LIST）：{ln[:70]}")
                    continue
                name = f[0]
                if not name:
                    errors.append(f"*GROUP 缺少组名：{ln[:70]}")
                    continue
                nids = _expand_nodes(f[1]) if f[1] else []
                eids = _expand_nodes(f[2]) if f[2] else []
                bad_n = sorted(set(nids) - node_ids)
                bad_e = sorted(set(eids) - elem_ids)
                if bad_n:
                    errors.append(f"*GROUP {name} 引用了不存在的节点：{bad_n[:6]}")
                if bad_e:
                    errors.append(f"*GROUP {name} 引用了不存在的单元：{bad_e[:6]}")
                dest = groups.setdefault(name, [])
                for eid in eids:
                    if eid not in dest:
                        dest.append(eid)
        elif sec.name == "BNDR-GROUP":
            for ln in sec.lines:
                name = ln.split(",", 1)[0].strip()
                if name:
                    declared_bndr.add(name)
        elif sec.name == "LOAD-GROUP":
            for ln in sec.lines:
                name = ln.split(",", 1)[0].strip()
                if name:
                    declared_load.add(name)
    return groups, declared_bndr, declared_load, errors


def _parse_stage_blocks(secs: list[_Sec]
                        ) -> tuple[list[_StageSpec], list[str]]:
    """解析 ``*STAGE`` 内 NAME/AELEM/DELEM/ABNDR/DBNDR/ALOAD/DLOAD/STEP。"""
    specs: list[_StageSpec] = []
    errors: list[str] = []
    seen: set[str] = set()

    for sec in secs:
        if sec.name != "STAGE":
            continue
        cur: _StageSpec | None = None
        for ln in sec.lines:
            s = ln.strip()
            if not s:
                continue
            key, eq, rest = s.partition("=")
            key = key.strip().upper()
            if key == "NAME":
                if not eq:
                    errors.append(f"*STAGE NAME 行缺少 '='：{s[:70]}")
                    cur = None
                    continue
                toks = [t.strip() for t in rest.split(",")]
                name = toks[0] if toks else ""
                if not name:
                    errors.append(f"*STAGE NAME 为空：{s[:70]}")
                    cur = None
                    continue
                if name in seen:
                    errors.append(f"*STAGE 阶段名 {name} 重复")
                seen.add(name)
                duration = 0.0
                if len(toks) > 1 and toks[1]:
                    dv = _strict_number(toks[1])
                    if dv is None or dv < 0.0:
                        errors.append(f"*STAGE {name} 的持续时间非法：{toks[1]!r}")
                    else:
                        duration = dv
                cur = _StageSpec(name=name, duration=duration)
                if len(toks) > 4 and toks[4].upper() in ("YES", "TRUE", "1"):
                    cur.load_steps = True
                specs.append(cur)
                continue
            if cur is None:
                errors.append(f"*STAGE 在 NAME= 之前出现无法归属的行：{s[:70]}")
                continue
            if not eq:
                errors.append(f"*STAGE {cur.name} 存在无法识别的行：{s[:70]}")
                continue
            toks = [t.strip() for t in rest.split(",") if t.strip()]
            if key == "STEP":
                if not toks:
                    errors.append(f"*STAGE {cur.name} 的 STEP 为空")
                for tok in toks:
                    v = _strict_number(tok)
                    if v is None:
                        errors.append(f"*STAGE {cur.name} 的 STEP 非有限数：{tok!r}")
                    else:
                        cur.steps.append(v)
            elif key in ("AELEM", "DELEM"):
                if not toks:
                    errors.append(f"*STAGE {cur.name} 的 {key} 为空")
                    continue
                i = 0
                dest = cur.activate if key == "AELEM" else cur.deactivate
                while i < len(toks):
                    g = toks[i]
                    i += 1
                    val = 0.0
                    if i < len(toks):
                        num = _strict_number(toks[i])
                        if num is not None:
                            val = num
                            i += 1
                    if val < 0.0:
                        errors.append(
                            f"*STAGE {cur.name} 的 {key} {g} 附加数值不能为负：{val:g}")
                    dest.append((g, val))
            elif key == "ABNDR":
                if not toks:
                    errors.append(f"*STAGE {cur.name} 的 ABNDR 为空")
                    continue
                i = 0
                while i < len(toks):
                    g = toks[i]
                    i += 1
                    pos = "DEFORMED"
                    if i < len(toks):
                        pos = toks[i].upper()
                        i += 1
                    cur.add_bndr.append((g, pos))
            elif key == "DBNDR":
                if not toks:
                    errors.append(f"*STAGE {cur.name} 的 DBNDR 为空")
                cur.del_bndr.extend(toks)
            elif key in ("ALOAD", "DLOAD"):
                if not toks:
                    errors.append(f"*STAGE {cur.name} 的 {key} 为空")
                    continue
                i = 0
                dest = cur.add_load if key == "ALOAD" else cur.del_load
                while i < len(toks):
                    g = toks[i]
                    i += 1
                    day = "FIRST"
                    if i < len(toks):
                        cand = toks[i]
                        if (cand.upper() in ("FIRST", "LAST")
                                or _strict_number(cand) is not None):
                            day = cand
                            i += 1
                    dest.append((g, day))
            else:
                errors.append(f"*STAGE {cur.name} 含未知关键字 {key}：{s[:70]}")

    if not specs and not errors:
        errors.append("*STAGE 段没有 NAME= 阶段定义")
    return specs, errors


def _parse_stage_boundary_tags(
    secs: list[_Sec], bounds: list[Boundary3D],
) -> tuple[dict[tuple[int, int], set[str]], set[tuple[int, int]], list[str]]:
    """从 ``*CONSTRAINT`` / ``*SPRING`` 回收每个支承 DOF 所属边界组。"""
    base_pairs = {
        (int(b.node), d)
        for b in bounds
        for d in range(int(b.dofs[0]), int(b.dofs[1]) + 1)
    }
    tags: dict[tuple[int, int], set[str]] = {p: set() for p in base_pairs}
    ungrouped: set[tuple[int, int]] = set()
    warns: list[str] = []

    def _mark(node: int, dof: int, group: str) -> None:
        p = (node, dof)
        if p not in tags:
            return
        if group:
            tags[p].add(group)
        else:
            ungrouped.add(p)

    for sec in secs:
        if sec.name == "CONSTRAINT":
            for ln in sec.lines:
                f = [t.strip() for t in ln.split(",")]
                if len(f) < 2:
                    continue
                nids = _expand_nodes(f[0])
                code = f[1].replace(" ", "").ljust(6, "0")[:6]
                group = f[2].strip() if len(f) > 2 else ""
                for nid in nids:
                    for d in range(1, 7):
                        if code[d - 1] == "1":
                            _mark(nid, d, group)
        elif sec.name == "SPRING":
            for ln in sec.lines:
                p = [t.strip() for t in ln.split(",")]
                if len(p) < 7:
                    continue
                nids = _expand_nodes(p[0])
                if len(p) > 1 and _strict_number(p[1]) is None:
                    if p[1].upper() != "LINEAR":
                        continue
                    start = 2
                else:
                    start = 1
                vals_tokens = p[start:start + 6]
                if len(vals_tokens) < 6:
                    continue
                vals = [_strict_number(tok) for tok in vals_tokens]
                if any(v is None for v in vals):
                    continue
                group = p[start + 6].strip() if len(p) > start + 6 else ""
                for nid in nids:
                    for i, raw_k in enumerate(vals):
                        if raw_k is not None and raw_k > 0.0:
                            _mark(nid, i + 1, group)
    return tags, ungrouped, warns


def _parse_stage_load_defs(
    secs: list[_Sec], force_to_n: float, len_to_m: float, gravity: float,
) -> tuple[dict[str, Any], list[str], list[str], list[str]]:
    """按荷载组解析 ``*CONLOAD`` / ``*BEAMLOAD`` / ``*SELFWEIGHT``。"""
    declared: set[str] = set()
    known_names: set[str] = set()
    for sec in secs:
        if sec.name == "LOAD-GROUP":
            for ln in sec.lines:
                nm = ln.split(",", 1)[0].strip()
                if nm:
                    declared.add(nm)
                    known_names.add(nm)
        elif sec.name == "STLDCASE":
            rows = ([sec.arg] if sec.arg.strip() else []) + sec.lines
            for ln in rows:
                nm = ln.split(",", 1)[0].strip()
                if nm and nm.upper() != "LCNAME":
                    known_names.add(nm)

    nodal: dict[str, dict[tuple[int, int], float]] = {}
    beam: dict[str, list[tuple[int, str, float, float]]] = {}
    selfweight: dict[str, list[tuple[float, float, float]]] = {}
    warns: list[str] = []
    losses: list[str] = []
    errors: list[str] = []
    used = ""
    q_scale = float(force_to_n) / float(len_to_m)

    def _group_name(raw: str, label: str, line: str) -> str:
        nm = (raw or "").strip()
        if nm:
            known_names.add(nm)
            return nm
        if used:
            return used
        warns.append(f"{label} 未指定荷载组且当前没有 *USE-STLD，按 DL 荷载组处理：{line[:55]}")
        known_names.add("DL")
        return "DL"

    def _beam_group(f: list[str], line: str) -> str:
        for tok in f[11:]:
            t = tok.strip()
            if t and t in known_names:
                return t

        def _name_like(tok: str) -> bool:
            t = tok.strip()
            if not t or _strict_number(t) is not None:
                return False
            return t.upper() not in (
                "YES", "NO", "Y", "N", "TRUE", "FALSE",
                "GX", "GY", "GZ", "LX", "LY", "LZ")

        if len(f) > 18 and _name_like(f[18]):
            nm = f[18].strip()
            known_names.add(nm)
            return nm
        if len(f) > 13 and _name_like(f[13]):
            nm = f[13].strip()
            known_names.add(nm)
            return nm
        return _group_name("", "*BEAMLOAD", line)

    for sec in secs:
        if sec.name == "USE-STLD":
            used = sec.arg.split(",", 1)[0].strip()
            if not used and sec.lines:
                used = sec.lines[0].split(",", 1)[0].strip()
            if used:
                known_names.add(used)
        elif sec.name == "CONLOAD":
            for ln in sec.lines:
                f = [t.strip() for t in ln.split(",")]
                if len(f) < 2:
                    continue
                nids = _expand_nodes(f[0])
                if not nids:
                    continue
                raw_g = f[7] if len(f) > 7 else ""
                g = _group_name(raw_g, "*CONLOAD", ln)
                bucket = nodal.setdefault(g, {})
                for nid in nids:
                    for d in range(1, 7):
                        raw = _f(f[d]) if d < len(f) else 0.0
                        val = raw * force_to_n
                        if val != 0.0:
                            key = (nid, d)
                            bucket[key] = bucket.get(key, 0.0) + val
        elif sec.name == "BEAMLOAD":
            for ln in sec.lines:
                f = [t.strip() for t in ln.split(",")]
                if len(f) < 4:
                    continue
                cmd, typ = f[1].upper(), f[2].upper()
                if cmd != "BEAM" or typ != "UNILOAD":
                    losses.append(
                        f"*BEAMLOAD 的 {cmd}/{typ} 未还原（只接了 BEAM/UNILOAD）：{ln[:60]}")
                    continue
                direction = f[3].upper() or "GZ"
                if direction not in ("GX", "GY", "GZ", "LX", "LY", "LZ"):
                    losses.append(f"*BEAMLOAD 方向 {direction} 未识别：{ln[:60]}")
                    continue
                dp = _beamload_uniform_q(f[4:])
                if dp is None:
                    losses.append(
                        "*BEAMLOAD 的 UNILOAD 没找到 D1/P1/D2/P2（``0,v,1,v``），"
                        f"该行未还原：{ln[:80]}")
                    continue
                g = _beam_group(f, ln)
                q1, q2 = dp[0] * q_scale, dp[1] * q_scale
                for eid in _expand_nodes(f[0]):
                    beam.setdefault(g, []).append((eid, direction, q1, q2))
        elif sec.name == "SELFWEIGHT":
            rows = ([sec.arg] if sec.arg.strip() else []) + sec.lines
            for ln in rows:
                f = [t.strip() for t in ln.split(",")]
                if len(f) < 3:
                    continue
                raw = [_f(f[0]), _f(f[1]), _f(f[2])]
                if all(abs(v) < 1e-12 for v in raw):
                    losses.append(f"*SELFWEIGHT 方向向量全为零，未施加：{ln[:60]}")
                    continue
                g = _group_name(f[3] if len(f) > 3 else "", "*SELFWEIGHT", ln)
                selfweight.setdefault(g, []).append(
                    (raw[0] * gravity, raw[1] * gravity, raw[2] * gravity))

    load_defs = {
        "declared": declared,
        "nodal": nodal,
        "beam": beam,
        "selfweight": selfweight,
    }
    return load_defs, warns, losses, errors


def _build_mct_stages(
    model: ModelSpec3D,
    specs: list[_StageSpec],
    struct_groups: dict[str, list[int]],
    declared_bndr: set[str],
    bnd_tags: dict[tuple[int, int], set[str]],
    ungrouped_bnd: set[tuple[int, int]],
    load_defs: dict[str, Any],
    struct_eids: set[int],
) -> tuple[list[Stage3D], list[str], list[str], list[str], list[str]]:
    """把 Midas 阶段事件展开为 FEM 3D 增量阶段、荷载和边界启停序列。"""
    notes: list[str] = []
    warnings: list[str] = []
    losses: list[str] = []
    errors: list[str] = []

    elem_by_id = {int(e.id): e for e in model.elements if int(e.id) in struct_eids}
    etype_by_id = {int(t.id): t for t in model.etypes}
    real_by_id = {int(r.id): r for r in model.reals}
    mat_by_id = {int(m.id): m for m in model.materials}
    node_ids = {int(n.id) for n in model.nodes}

    for g, eids in struct_groups.items():
        bad = [eid for eid in eids if eid not in elem_by_id]
        if bad:
            errors.append(f"结构组 {g} 含非结构/不存在单元：{bad[:6]}")

    bnd_names = set(declared_bndr)
    for tags in bnd_tags.values():
        bnd_names.update(tags)
    load_names = set(load_defs.get("declared", set()))
    for key in ("nodal", "beam", "selfweight"):
        load_names.update(load_defs.get(key, {}).keys())

    for spec in specs:
        for g, age in spec.activate:
            if g not in struct_groups:
                errors.append(f"*STAGE {spec.name} 的 AELEM 引用了未定义结构组 {g}")
        for g, redist in spec.deactivate:
            if g not in struct_groups:
                errors.append(f"*STAGE {spec.name} 的 DELEM 引用了未定义结构组 {g}")
        for g, pos in spec.add_bndr:
            if g not in bnd_names:
                errors.append(f"*STAGE {spec.name} 的 ABNDR 引用了未定义边界组 {g}")
            if pos not in ("DEFORMED", "ORIGINAL"):
                errors.append(f"*STAGE {spec.name} 的 ABNDR {g} 位置类型非法：{pos!r}")
        for g in spec.del_bndr:
            if g not in bnd_names:
                errors.append(f"*STAGE {spec.name} 的 DBNDR 引用了未定义边界组 {g}")
        for g, day in spec.add_load + spec.del_load:
            if g not in load_names:
                errors.append(f"*STAGE {spec.name} 引用了未定义荷载组 {g}")
            if (day.upper() not in ("FIRST", "LAST")
                    and _strict_number(day) is None):
                errors.append(f"*STAGE {spec.name} 的荷载组 {g} 时刻非法：{day!r}")

    nodal_defs = {
        g: dict(targets) for g, targets in load_defs.get("nodal", {}).items()
    }
    for g, targets in nodal_defs.items():
        for (n, _d), _v in targets.items():
            if n not in node_ids:
                errors.append(f"*CONLOAD 荷载组 {g} 引用了不存在的节点 {n}")

    beam_defs: dict[str, dict[tuple[int, str], tuple[float, float]]] = {}
    for g, rows in load_defs.get("beam", {}).items():
        bucket: dict[tuple[int, str], tuple[float, float]] = {}
        for eid, direction, q1, q2 in rows:
            if eid not in elem_by_id:
                errors.append(f"*BEAMLOAD 荷载组 {g} 引用了不存在的结构单元 {eid}")
                continue
            key = (int(eid), str(direction))
            old = bucket.get(key, (0.0, 0.0))
            bucket[key] = (old[0] + q1, old[1] + q2)
        beam_defs[g] = bucket

    self_accel: dict[str, tuple[float, float, float]] = {}
    for g, vecs in load_defs.get("selfweight", {}).items():
        self_accel[g] = (
            sum(v[0] for v in vecs),
            sum(v[1] for v in vecs),
            sum(v[2] for v in vecs),
        )

    weight_per_accel: dict[int, float] = {}
    for eid, e in elem_by_id.items():
        et = etype_by_id.get(int(e.etype))
        if et is None or et.kind not in ("BEAM", "TRUSS", "CABLE"):
            continue
        r = real_by_id.get(int(et.real))
        mat = mat_by_id.get(int(et.mat))
        if r is not None and mat is not None and r.A > 0.0 and mat.dens > 0.0:
            weight_per_accel[eid] = float(r.A) * float(mat.dens)

    if errors:
        return [], notes, warnings, losses, errors

    base_pairs = sorted({
        (int(b.node), d)
        for b in model.boundaries
        for d in range(int(b.dofs[0]), int(b.dofs[1]) + 1)
    })
    tags = {p: set(bnd_tags.get(p, set())) for p in base_pairs}
    always_bnd = set(ungrouped_bnd)
    for p in base_pairs:
        if not tags[p]:
            always_bnd.add(p)
    bnd_events = any(s.add_bndr or s.del_bndr for s in specs)
    if bnd_events:
        active_bnd_groups: set[str] = set()
    else:
        active_bnd_groups = {g for p in base_pairs for g in tags[p]}

    ce_adj: dict[int, set[int]] = {}
    for ce in model.ces:
        ns = {int(t.node) for t in ce.terms if abs(float(t.coef)) > 0.0}
        for n in ns:
            ce_adj.setdefault(n, set()).update(ns)

    extra_spring = [
        int(e.id) for e in model.elements
        if int(e.id) not in struct_eids
        and etype_by_id.get(int(e.etype)) is not None
        and etype_by_id[int(e.etype)].kind == "SPRING"
    ]
    if extra_spring:
        losses.append(
            f"*STAGE：{len(extra_spring)} 个由 *ELASTICLINK 转换的 SPRING 单元不在 "
            "Midas AELEM 结构组内，阶段求解不会激活它们")
    extra_mass = [
        int(e.id) for e in model.elements
        if int(e.id) not in struct_eids
        and etype_by_id.get(int(e.etype)) is not None
        and etype_by_id[int(e.etype)].kind == "MASS"
    ]
    if extra_mass:
        losses.append(
            f"*STAGE：{len(extra_mass)} 个由 *NODALMASS 转换的 MASS 单元不在 AELEM 结构组内；"
            "阶段静力不消费质量，但阶段末模态可能缺少这些质量")

    stages: list[Stage3D] = []
    active_elems: set[int] = set()
    active_load_groups: set[str] = set()
    applied_nodal: dict[tuple[str, int, int], float] = {}
    applied_beam: dict[tuple[str, int, str], tuple[float, float]] = {}
    applied_self: dict[tuple[str, int], tuple[float, float, float]] = {}

    ages_seen: list[str] = []
    redist_seen: list[str] = []
    step_seen: list[str] = []
    day_collapsed: set[str] = set()
    original_seen: set[str] = set()
    empty_stages: list[str] = []
    missing_deact_loads: set[str] = set()
    missing_deact_bndr: set[str] = set()
    skipped_nodal: set[tuple[str, str, int]] = set()
    used_bnd_groups: set[str] = set()
    ever_added_loads: set[str] = set()

    for idx, spec in enumerate(specs, start=1):
        act_ids: set[int] = set()
        for g, age in spec.activate:
            act_ids.update(struct_groups.get(g, []))
            if abs(age) > 0.0:
                ages_seen.append(f"{spec.name}:{g}={age:g}d")
        deact_ids: set[int] = set()
        for g, redist in spec.deactivate:
            deact_ids.update(struct_groups.get(g, []))
            if abs(redist) > 0.0:
                redist_seen.append(f"{spec.name}:{g}={redist:g}%")

        overlap = act_ids & deact_ids
        if overlap:
            warnings.append(
                f"*STAGE {spec.name} 同时激活和钝化单元 {sorted(overlap)[:6]}，按钝化优先处理")
        activate_this = sorted(act_ids - active_elems - deact_ids)
        deactivate_this = sorted(active_elems & deact_ids)
        active_elems = (active_elems | act_ids) - deact_ids
        if not active_elems:
            empty_stages.append(spec.name)

        for g, pos in spec.add_bndr:
            used_bnd_groups.add(g)
            if pos == "ORIGINAL":
                original_seen.add(g)
            active_bnd_groups.add(g)
        for g in spec.del_bndr:
            used_bnd_groups.add(g)
            if g not in active_bnd_groups:
                missing_deact_bndr.add(f"{spec.name}:{g}")
            active_bnd_groups.discard(g)

        effective_bnd = {
            p for p in base_pairs
            if p in always_bnd or bool(tags[p] & active_bnd_groups)
        }
        removed_bnd = [
            StageBoundary3D(node=n, dofs=(d, d))
            for n, d in sorted(set(base_pairs) - effective_bnd)
        ]

        active_nodes: set[int] = {n for n, _d in effective_bnd}
        for eid in active_elems:
            e = elem_by_id[eid]
            active_nodes.add(int(e.n1))
            active_nodes.add(int(e.n2))
        stack = list(active_nodes)
        while stack:
            n = stack.pop()
            for other in ce_adj.get(n, ()):
                if other not in active_nodes:
                    active_nodes.add(other)
                    stack.append(other)

        for g, day in spec.add_load:
            ever_added_loads.add(g)
            active_load_groups.add(g)
            if day.upper() != "FIRST":
                day_collapsed.add(day)
        for g, day in spec.del_load:
            if g not in active_load_groups:
                missing_deact_loads.add(f"{spec.name}:{g}")
            active_load_groups.discard(g)
            if day.upper() != "FIRST":
                day_collapsed.add(day)

        raw_stage_loads: list[NodalLoad3D] = []
        for g, targets in nodal_defs.items():
            g_on = g in active_load_groups
            for (n, d), val in targets.items():
                node_on = n in active_nodes
                desired = val if g_on and node_on else 0.0
                if g_on and not node_on:
                    skipped_nodal.add((spec.name, g, n))
                key = (g, n, d)
                cur = applied_nodal.get(key, 0.0)
                delta = desired - cur
                if delta != 0.0 and (node_on or desired != 0.0):
                    raw_stage_loads.append(NodalLoad3D(node=n, dof=d, value=delta))
                if desired == 0.0:
                    applied_nodal.pop(key, None)
                else:
                    applied_nodal[key] = desired

        load_acc: dict[tuple[int, int], float] = {}
        load_order: list[tuple[int, int]] = []
        for ld in raw_stage_loads:
            k = (ld.node, ld.dof)
            if k not in load_acc:
                load_acc[k] = 0.0
                load_order.append(k)
            load_acc[k] += ld.value
        stage_loads = [
            NodalLoad3D(node=n, dof=d, value=load_acc[(n, d)])
            for n, d in load_order if load_acc[(n, d)] != 0.0
        ]

        for key in list(applied_beam):
            if key[1] not in active_elems:
                applied_beam.pop(key, None)
        for key in list(applied_self):
            if key[1] not in active_elems:
                applied_self.pop(key, None)

        elem_acc: dict[tuple[int, str], tuple[float, float]] = {}

        def _add_elem(eid: int, direction: str, q1: float, q2: float) -> None:
            if q1 == 0.0 and q2 == 0.0:
                return
            key = (eid, direction)
            old = elem_acc.get(key, (0.0, 0.0))
            elem_acc[key] = (old[0] + q1, old[1] + q2)

        for g, defs in beam_defs.items():
            g_on = g in active_load_groups
            for (eid, direction), desired in defs.items():
                key = (g, eid, direction)
                cur = applied_beam.get(key)
                if g_on and eid in active_elems:
                    c0, c1 = cur if cur is not None else (0.0, 0.0)
                    d0, d1 = desired[0] - c0, desired[1] - c1
                    _add_elem(eid, direction, d0, d1)
                    if desired[0] == 0.0 and desired[1] == 0.0:
                        applied_beam.pop(key, None)
                    else:
                        applied_beam[key] = desired
                elif cur is not None:
                    if eid in active_elems:
                        _add_elem(eid, direction, -cur[0], -cur[1])
                    applied_beam.pop(key, None)

        for g, gvec in self_accel.items():
            if g in active_load_groups:
                for eid in sorted(active_elems):
                    wpa = weight_per_accel.get(eid, 0.0)
                    desired = (wpa * gvec[0], wpa * gvec[1], wpa * gvec[2])
                    key = (g, eid)
                    cur = applied_self.get(key, (0.0, 0.0, 0.0))
                    diff = (desired[0] - cur[0], desired[1] - cur[1],
                            desired[2] - cur[2])
                    for axis, dv in zip(("GX", "GY", "GZ"), diff):
                        _add_elem(eid, axis, dv, dv)
                    if all(v == 0.0 for v in desired):
                        applied_self.pop(key, None)
                    else:
                        applied_self[key] = desired
            else:
                for key, cur in list(applied_self.items()):
                    if key[0] != g:
                        continue
                    eid = key[1]
                    if eid in active_elems:
                        for axis, cv in zip(("GX", "GY", "GZ"), cur):
                            _add_elem(eid, axis, -cv, -cv)
                    applied_self.pop(key, None)

        stage_elem_loads = [
            StageElemLoad3D(elems=[eid], dir=direction, q1=q1, q2=q2)
            for (eid, direction), (q1, q2) in elem_acc.items()
            if q1 != 0.0 or q2 != 0.0
        ]

        if spec.steps:
            step_seen.append(spec.name)
        stages.append(Stage3D(
            id=idx,
            activate=activate_this,
            deactivate=deactivate_this,
            loads=stage_loads,
            elem_loads=stage_elem_loads,
            removed_boundaries=removed_bnd,
        ))

    if not active_elems:
        errors.append("*STAGE 末阶段没有任何激活单元，模型无法形成刚度（请检查 AELEM/DELEM）")

    if ages_seen:
        notes.append(
            f"*STAGE AELEM 龄期未进入线性瞬时阶段求解：{'、'.join(ages_seen[:6])}"
            f"{'…' if len(ages_seen) > 6 else ''}")
    if redist_seen:
        losses.append(
            f"*STAGE DELEM 的内力重分配 REDIST≠0 未还原，按直接钝化处理："
            f"{'、'.join(redist_seen[:6])}{'…' if len(redist_seen) > 6 else ''}")
    if step_seen or any(s.load_steps for s in specs):
        losses.append(
            "*STAGE 的阶段内 STEP / 材料非线性增量步未还原：每阶段只保留阶段末一次线性增量")
    if day_collapsed:
        warnings.append(
            "*STAGE ALOAD/DLOAD 的 LAST 或数值时刻在无时间效应线性阶段中并入本阶段一步；"
            "阶段末刚度不变时结果等价，但不还原阶段内时程")
    if original_seen:
        losses.append(
            "*STAGE ABNDR=ORIGINAL 未还原（" + "、".join(sorted(original_seen))
            + "）：当前按增量阶段约束，等效于 DEFORMED 位置施加")
    if empty_stages:
        warnings.append(
            f"*STAGE 阶段 {'、'.join(empty_stages[:6])} 末没有激活单元；"
            "求解该阶段时可能出现零刚度/奇异")
    if missing_deact_loads:
        warnings.append(
            "*STAGE DLOAD 引用了当时未激活的荷载组，按无操作处理："
            + "、".join(sorted(missing_deact_loads)[:8]))
    if missing_deact_bndr:
        warnings.append(
            "*STAGE DBNDR 引用了当时未激活的边界组，按无操作处理："
            + "、".join(sorted(missing_deact_bndr)[:8]))
    if skipped_nodal:
        sample = "、".join(
            f"{g}/N{n}" for _st, g, n in sorted(skipped_nodal)[:6])
        warnings.append(
            f"*STAGE 有 {len({(g, n) for _st, g, n in skipped_nodal})} 个节点在荷载组激活时"
            f"尚未接入激活结构（{sample}），后续节点接入时会自动补加")

    member_groups = {g for tags_g in tags.values() for g in tags_g}
    for g in sorted(used_bnd_groups - member_groups):
        warnings.append(f"*STAGE 边界组 {g} 没有成员约束，启停不改变支承")

    defined_loads = (
        {g for g, d in nodal_defs.items() if d}
        | {g for g, d in beam_defs.items() if d}
        | {g for g, v in self_accel.items() if any(x != 0.0 for x in v)}
    )
    unbounded = sorted(defined_loads - ever_added_loads)
    if unbounded:
        warnings.append(
            "*STAGE 中以下荷载组有定义但从未 ALOAD 激活，未进入阶段求解："
            + "、".join(unbounded[:8])
            + ("…" if len(unbounded) > 8 else ""))

    stage_map = "、".join(
        f"阶段{i}={s.name}({s.duration:g}d)" for i, s in enumerate(specs, start=1))
    notes.append(f"*STAGE：{len(specs)} 个阶段已还原为 Stage3D 增量序列：{stage_map}")
    notes.append(
        "Midas ALOAD/DLOAD 组累计状态已展开为阶段增量节点力/单元分布荷载；"
        "DLOAD 用反号增量卸除，多个荷载组重叠时互不干扰。")
    if self_accel:
        notes.append(
            "*SELFWEIGHT：按荷载组启停与单元激活时点转为 *STAGE_ELEMENT_LOAD 增量"
            "（q=ρ·A·g·方向系数）；未写 *STAGE_GRAVITY，以保证 DLOAD 可精确反号卸荷。")
    return stages, notes, warnings, losses, errors


def _wire_types(nodes: list[Node3D], rows: list[tuple[int, str, int, int, int, int]],
                reals: list[RealConst3D], mats: list[Material3D]
                ) -> tuple[list[ElemTypeDef3D], list[Element3D], list[str]]:
    """(kind, mat, sec) 三元组 → etype；单元 id 原样保留。"""
    errors: list[str] = []
    mat_ids = {m.id for m in mats}
    real_ids = {r.id for r in reals}
    node_ids = {n.id for n in nodes}

    types: dict[tuple[str, int, int], int] = {}
    ets: list[ElemTypeDef3D] = []
    els: list[Element3D] = []
    seen: set[int] = set()
    for eid, kind, mat, sec, n1, n2 in sorted(rows, key=lambda t: t[0]):
        if mat not in mat_ids:
            errors.append(f"单元 {eid} 引用了不可用的材料 {mat}")
            continue
        if sec not in real_ids:
            errors.append(f"单元 {eid} 引用了不可用的截面 {sec}")
            continue
        if n1 not in node_ids or n2 not in node_ids:
            errors.append(f"单元 {eid} 引用了不存在的节点 {n1}/{n2}")
            continue
        if eid in seen:
            errors.append(f"单元 {eid} 重复定义")
            continue
        seen.add(eid)
        key = (kind, mat, sec)
        if key not in types:
            types[key] = len(ets) + 1
            ets.append(ElemTypeDef3D(id=types[key], kind=kind,  # type: ignore[arg-type]
                                     mat=mat, real=sec))
        els.append(Element3D(id=eid, etype=types[key], n1=n1, n2=n2))
    return ets, els, errors


def _apply_g(reals: list[RealConst3D], ets: list[ElemTypeDef3D],
             mats: list[Material3D], poisson: dict[int, float]
             ) -> tuple[list[RealConst3D], list[str]]:
    """G = E / (2(1+ν)) 写回实常数。

    ``RealConst3D`` 把 G 挂在**实常数**上（几何与材料混在一处，这是既有契约
    的简化）。同一截面被两种材料共用且 E/ν 不同时，只能取一个 G——会告警，
    因为另一份材料的剪切刚度就错了。
    """
    mat_by_id = {m.id: m for m in mats}
    warns: list[str] = []
    g_by_sec: dict[int, tuple[float, int]] = {}
    for t in ets:
        m = mat_by_id.get(t.mat)
        if m is None or m.E <= 0:
            continue
        g = m.E / (2.0 * (1.0 + poisson.get(m.id, 0.3)))
        if t.real in g_by_sec:
            g0, m0 = g_by_sec[t.real]
            if abs(g0 - g) > 1e-6 * max(1.0, g0):
                warns.append(
                    f"截面 {t.real} 被材料 {m0} 与 {t.mat} 共用，但两者 E/ν 不同"
                    f"（G 相差 {abs(g0 - g):.3g} Pa）。本程序把 G 放在实常数里，"
                    f"只能取一个：已取材料 {m0} 的 G，材料 {t.mat} 的剪切刚度会有偏差")
        else:
            g_by_sec[t.real] = (g, t.mat)
    out = [r.model_copy(update={"G": g_by_sec[r.id][0]}) if r.id in g_by_sec else r
           for r in reals]
    return out, warns


def _apply_thermal_alpha(
    reals: list[RealConst3D], els: list[Element3D],
    ets: list[ElemTypeDef3D], thermal_alpha: dict[int, float],
) -> tuple[list[RealConst3D], list[Element3D], list[str]]:
    """把 Midas 材料 THERMAL 系数写到 ``RealConst3D.ALPHA``。

    同一实常数只挂一个材料时直接写截面；若多种不同 α 共用同一实常数，
    则保留实常数 ALPHA=0、改写到各单元 ``Element3D.alpha``（逐单元覆盖），
    避免后一种材料的温度作用覆盖前一种。
    """
    warns: list[str] = []
    mats_by_real: dict[int, set[int]] = {}
    et_by_id = {int(t.id): t for t in ets}
    for t in ets:
        mats_by_real.setdefault(int(t.real), set()).add(int(t.mat))

    alpha_by_real: dict[int, float] = {}
    mixed_reals: set[int] = set()
    out_reals: list[RealConst3D] = []
    for r in reals:
        mids = mats_by_real.get(int(r.id), set())
        alphas = {float(thermal_alpha.get(m, 0.0)) for m in mids}
        if len(alphas) == 1:
            a = next(iter(alphas))
            if a > 0.0:
                alpha_by_real[int(r.id)] = a
                out_reals.append(r.model_copy(update={"ALPHA": a}))
            else:
                out_reals.append(r)
        elif len(alphas) > 1:
            mixed_reals.add(int(r.id))
            out_reals.append(r)
            warns.append(
                f"实常数 {r.id} 被热膨胀系数不同的材料共用"
                f"（材料 {sorted(mids)}），ALPHA 改为逐单元覆盖")
        else:
            out_reals.append(r)

    out_els: list[Element3D] = []
    for e in els:
        et = et_by_id.get(int(e.etype))
        if et is not None and int(et.real) in mixed_reals:
            a = float(thermal_alpha.get(int(et.mat), 0.0))
            out_els.append(e.model_copy(update={"alpha": a}) if a > 0.0 else e)
        else:
            out_els.append(e)
    return out_reals, out_els, warns


#: 「沿全局 Z 的梁」判据：|ex·ẑ| > 0.999 即视作与 Z 平行。阈值与内核
#: ``beam3DTransformation`` 判定退化时的取值同值（见 fem_3d.hpp），不是另立一套。
_VERTICAL_COS = 0.999


def vertical_beam_elements(model: ModelSpec3D) -> list[int]:
    """返回轴线与全局 Z 平行的 BEAM 单元号（升序）。"""
    xyz = {n.id: (n.x, n.y, n.z) for n in model.nodes}
    out: list[int] = []
    for e in model.elements:
        p1, p2 = xyz.get(e.n1), xyz.get(e.n2)
        if p1 is None or p2 is None:
            continue
        dx, dy, dz = p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]
        L = math.sqrt(dx * dx + dy * dy + dz * dz)
        if L > 0.0 and abs(dz) / L > _VERTICAL_COS:
            out.append(e.id)
    return sorted(out)


def _axis_convention_warning(model: ModelSpec3D) -> str | None:
    """沿 Z 的梁 + IY≠IZ 时，量化「本内核与 Midas 的局部轴相差 −90°」的后果。

    为什么必须报
    ------------
    内核 ``beam3DTransformation`` 在 ``ex∥Z`` 时退化，取 ``ez=(0,1,0)``、
    ``ey=ez×ex=(1,0,0)``、再 ``ez=ex×ey=(0,1,0)``：**局部 y ∥ 全局 X、
    局部 z ∥ 全局 Y**。Midas 对同一退化情形取的是**绕杆轴 −90°**那一套
    （局部 z ∥ 全局 X、局部 y ∥ −全局 Y）——``cases/_probe_sb_axis.py``
    用同截面的竖向悬臂实测钉死：

    ==========  =======================  =======================
    工况         全局 X 位移用哪根抗弯     全局 Y 位移用哪根抗弯
    ==========  =======================  =======================
    FEM（本程序） ``IZ``                   ``IY``
    Midas       ``Iyy``                  ``Izz``
    ==========  =======================  =======================

    实测 0.8×0.3 竖柱：X 向 Midas 1.001603e-02 m / FEM 7.122510e-02 m，
    Y 向严格互补（1.001600e-02 / 7.122507e-02），比值 0.0128/0.0018 = 7.111。
    两侧各自都与闭式解 ``PL³/3EI`` 对得上——所以这是**约定差，不是算错**。

    但后果是真的：从 Midas 导进来的模型，只要竖向构件的 IY≠IZ，位移就会错
    好几倍，而且**没有任何报错**。所以这里逐条报，不静默、不自动改。
    """
    vert = vertical_beam_elements(model)
    if not vert:
        return None
    et = {t.id: t for t in model.etypes}
    rl = {r.id: r for r in model.reals}
    el = {e.id: e for e in model.elements}
    worst, secs = 1.0, set()
    for eid in vert:
        t = et.get(el[eid].etype)
        if t is None or t.kind != "BEAM":
            continue
        r = rl.get(t.real)
        if r is None or r.IY <= 0.0 or r.IZ <= 0.0:
            continue
        ratio = max(r.IY / r.IZ, r.IZ / r.IY)
        if ratio > 1.0 + 1e-9:
            secs.add(r.id)
            worst = max(worst, ratio)
    if not secs:
        return (f"有 {len(vert)} 个梁单元沿全局 Z：本内核与 Midas 对竖向构件的局部轴"
                f"相差绕杆轴 −90°。这些单元的 IY≡IZ，互换不影响结果；"
                f"若以后换成不等惯矩截面，横向弯曲刚度会差 IY/IZ 倍")
    return (
        f"{len(vert)} 个梁单元沿全局 Z，其中截面 {'、'.join(map(str, sorted(secs)))} "
        f"的 IY≠IZ（最大比值 {worst:.4g}）：本内核在 ex∥Z 退化时取「局部 y∥全局 X、"
        f"局部 z∥全局 Y」，Midas 取「绕杆轴 −90°」（局部 z∥全局 X、局部 y∥−全局 Y），"
        f"于是同一组 A/Iyy/Izz 在两者里**换了方向用**——竖向构件的横向弯曲刚度"
        f"最多可差 {worst:.4g} 倍，且不会有任何报错。本程序**不自动互换**（那会改掉"
        f"截面的几何描述）；要与 Midas 逐值对齐，传 align_vertical_axes=True")


def align_vertical_axes(model: ModelSpec3D) -> tuple[ModelSpec3D, list[str]]:
    """opt-in：把沿全局 Z 梁的 IY/IZ 互换，使本程序的局部轴与 Midas 重合。

    做法是给这些单元**复制一份实常数**（IY↔IZ 互换）并新建对应的单元类型，
    水平单元继续用原实常数——所以既不改原截面，也不会把共用同一截面的水平
    构件一起带偏。

    代价必须说清楚：互换后 FEM 里的截面相当于**绕杆轴转了 90°**（矩形截面的
    H/B 换了方向）。这是"按 Midas 的轴系描述同一个截面"，不是"把截面改对了"。
    位移与杆端力因此可与 Midas 逐值比较；但 ``WT/WB/WY``（截面模量）不跟着换，
    这个模式下的应力方向需自行核对。默认关闭，不在默认路径上改动任何数值。
    """
    vert = set(vertical_beam_elements(model))
    if not vert:
        return model, []
    m = model.model_copy(deep=True)
    et = {t.id: t for t in m.etypes}
    rl = {r.id: r for r in m.reals}
    hit = {et[e.etype].real for e in m.elements if e.id in vert
           and et.get(e.etype) is not None and et[e.etype].kind == "BEAM"}
    if not hit:
        return model, []
    n_real = max((r.id for r in m.reals), default=0)
    n_et = max((t.id for t in m.etypes), default=0)
    remap: dict[int, int] = {}                 # 原实常数 → 新实常数
    real_of_new: list[RealConst3D] = []
    for r_id in sorted(hit):
        if r_id not in rl:
            continue
        n_real += 1
        remap[r_id] = n_real
        real_of_new.append(rl[r_id].model_copy(
            update={"id": n_real, "IY": rl[r_id].IZ, "IZ": rl[r_id].IY}))
    if not remap:
        return model, []
    et_of_new: list[ElemTypeDef3D] = []
    et_remap: dict[int, int] = {}              # 原单元类型 → 竖向用的新单元类型
    for tid in sorted({e.etype for e in m.elements
                       if e.id in vert and et.get(e.etype) is not None
                       and et[e.etype].real in remap}):
        n_et += 1
        et_remap[tid] = n_et
        et_of_new.append(et[tid].model_copy(
            update={"id": n_et, "real": remap[et[tid].real]}))
    els = [e.model_copy(update={"etype": et_remap[e.etype]})
           if e.id in vert and e.etype in et_remap else e for e in m.elements]
    notes = [
        f"轴系对齐（opt-in）：{len(vert)} 个沿全局 Z 的梁单元改用互换 IY/IZ 的实常数 "
        f"{'、'.join(str(v) for v in sorted(remap.values()))}"
        f"（由 {'、'.join(str(k) for k in sorted(remap))} 复制而来）、单元类型 "
        f"{'、'.join(str(v) for v in sorted(et_remap.values()))}；水平单元仍用原实常数。"
        f"截面模量 WT/WB/WY 未跟着换，应力方向需自行核对。"]

    m.reals = m.reals + real_of_new
    m.etypes = m.etypes + et_of_new
    m.elements = els
    return m, notes


#: ``read_mct_text`` 有一个同名的 bool 形参（``align_vertical_axes=False``），
#: 在函数体内会把上面的**函数**遮蔽掉。这里留一个别名，调用点用别名，
#: 既保住两个都自然的公开名字，又不会踩遮蔽。
_ALIGN_VERTICAL_AXES = align_vertical_axes


def _expand_mct_elements(token: str) -> list[int]:
    """MCT 单元集合：单号、空格列表、逗号、``1to5`` 或 ``1-5``。"""
    out: list[int] = []
    for part in token.replace(",", " ").split():
        p = part.strip()
        if not p:
            continue
        low = p.lower()
        try:
            if "to" in low:
                i = low.index("to")
                a, b = int(p[:i]), int(p[i + 2:])
            elif "-" in p:
                a, b = (int(v) for v in p.split("-", 1))
            else:
                a = b = int(p)
        except ValueError:
            continue
        if a > 0 and b >= a:
            out.extend(range(a, b + 1))
    return sorted(set(out))


def _parse_initial_temperature(secs: list[_Sec]) -> float:
    """从 ``*STRUCTYPE`` 读初始温度（旧格式 f[3]，新格式 f[6]）。"""
    for s in secs:
        if s.name != "STRUCTYPE":
            continue
        for ln in s.lines:
            f = [t.strip() for t in ln.split(",")]
            if len(f) < 3:
                continue
            gidx = None
            for i, tok in enumerate(f[1:], start=1):
                g = _f(tok)
                if 8.5 <= g <= 11.0 or 8500.0 <= g <= 10100.0:
                    gidx = i
                    break
            if gidx is not None:
                if gidx == 5 and len(f) > 6:
                    tidx = 6
                elif gidx == 2 and len(f) > 3:
                    tidx = 3
                else:
                    tidx = gidx + 1
                if tidx < len(f) and f[tidx]:
                    v = _strict_number(f[tidx])
                    if v is not None:
                        return float(v)
                return 0.0
        break
    return 0.0


def _mct_section_heights(secs: list[_Sec], len_to_m: float) -> dict[int, float]:
    """从 MCT 截面段尽力恢复截面高度 m（供 ``*THERGRAD bUSEHZ=YES``）。"""
    heights: dict[int, float] = {}
    for sec in secs:
        if sec.name == "SECTION":
            lines = sec.lines
            i = 0
            while i < len(lines):
                if not _is_sec_header(lines[i]):
                    i += 1
                    continue
                head = [t.strip() for t in lines[i].split(",")]
                try:
                    sid = int(head[0])
                except (ValueError, IndexError):
                    i += 1
                    continue
                typ = head[1].upper() if len(head) > 1 else ""
                j = _skip_to_header(lines, i + 1)
                if typ == "DBUSER":
                    shape_idx = next(
                        (k for k, t in enumerate(head)
                         if k >= 3 and t.upper() == _SHAPE_SB), None)
                    if shape_idx is not None:
                        nz = [v for v in (_f(t) for t in head[shape_idx + 1:])
                              if abs(v) > 1e-12]
                        if len(nz) >= 3 and nz[1] > 0:
                            heights[sid] = nz[1] * len_to_m
                elif typ == "VALUE" and i + 2 < len(lines):
                    cand = [_f(t) for t in lines[i + 2].split(",")]
                    if len(cand) >= 4 and any(abs(x) > 1e-12 for x in cand[:4]):
                        h = (abs(cand[2]) + abs(cand[3])) * len_to_m
                        if h > 0:
                            heights[sid] = h
                i = j if j > i else i + 1
        elif sec.name == "SECT-PSCVALUE":
            lines = sec.lines
            i = 0
            while i < len(lines):
                if "SECT=" not in lines[i].upper():
                    i += 1
                    continue
                head = [t.strip() for t in lines[i].split("SECT=", 1)[1].split(",")]
                if not head or not _is_int(head[0]):
                    i += 1
                    continue
                sid = int(head[0])
                i += 1
                if i < len(lines):       # AREA, ASy, ASz, Ixx, Iyy, Izz
                    i += 1
                if i < len(lines):       # CyP, CyM, CzP, CzM, ...
                    cand = [_f(t) for t in lines[i].split(",")]
                    if len(cand) >= 4 and any(abs(x) > 1e-12 for x in cand[:4]):
                        h = (abs(cand[2]) + abs(cand[3])) * len_to_m
                        if h > 0:
                            heights[sid] = h
                    i += 1
                while i < len(lines) and "SECT=" not in lines[i].upper():
                    i += 1
    return heights


def _mct_yesno(tok: str) -> bool | None:
    s = (tok or "").strip().upper()
    if s in ("YES", "Y", "TRUE", "1"):
        return True
    if s in ("NO", "N", "FALSE", "0"):
        return False
    return None


def _parse_mct_temperatures(
    secs: list[_Sec], els: list[Element3D], ets: list[ElemTypeDef3D],
    initial_temp: float, section_heights: dict[int, float],
    len_to_m: float, has_stage: bool,
) -> tuple[float | None, list[tuple[int, str, float]], dict[int, float],
           list[str], list[str], list[str]]:
    """解析 ``*SYSTEMPER`` / ``*ELTEMPER`` / ``*THERGRAD``。

    返回 ``(uniform_dT, [(elem, kind, dT)], elem_h_overrides, notes, losses, errors)``。
    Midas 的最终温度按 ``final - initial`` 转为温差；``*THERGRAD`` TZ 本身就是
    上下缘温差。仅支持单温度工况与非阶段模型，混合/多工况/未确认语义明确不导入。
    """
    notes: list[str] = []
    losses: list[str] = []
    errors: list[str] = []
    elem_by_id = {int(e.id): e for e in els}
    et_by_id = {int(t.id): t for t in ets}
    used = ""
    cases: set[str] = set()
    sys_values: list[float] = []
    el_uniform: dict[int, float] = {}
    el_grad: dict[int, tuple[float, float]] = {}
    found = False

    for sec in secs:
        if sec.name == "USE-STLD":
            used = sec.arg.split(",", 1)[0].strip()
            if not used and sec.lines:
                used = sec.lines[0].split(",", 1)[0].strip()
            continue
        if sec.name == "SYSTEMPER":
            found = True
            rows = ([sec.arg] if sec.arg.strip() else []) + sec.lines
            if not rows:
                errors.append("*SYSTEMPER 缺少温度值")
                continue
            for ln in rows:
                f = [t.strip() for t in ln.split(",")]
                if not f or not f[0]:
                    continue
                val = _strict_number(f[0])
                if val is None:
                    errors.append(f"*SYSTEMPER 温度非法：{ln[:60]}")
                    continue
                group = f[1] if len(f) > 1 else ""
                case = used or group
                if case:
                    cases.add(case)
                sys_values.append(val)
        elif sec.name == "ELTEMPER":
            found = True
            rows = ([sec.arg] if sec.arg.strip() else []) + sec.lines
            if not rows:
                errors.append("*ELTEMPER 缺少单元温度行")
                continue
            for ln in rows:
                f = [t.strip() for t in ln.split(",")]
                if len(f) < 2:
                    errors.append(f"*ELTEMPER 行字段不足：{ln[:60]}")
                    continue
                ids = _expand_mct_elements(f[0])
                if not ids:
                    errors.append(f"*ELTEMPER 单元列表为空/非法：{f[0]!r}")
                    continue
                temp = _strict_number(f[1])
                if temp is None:
                    errors.append(f"*ELTEMPER 温度非法：{f[1]!r}")
                    continue
                group = f[2] if len(f) > 2 else ""
                case = used or group
                if case:
                    cases.add(case)
                dT = float(temp) - float(initial_temp)
                for eid in ids:
                    e = elem_by_id.get(eid)
                    if e is None:
                        errors.append(f"*ELTEMPER 引用了不存在的单元 {eid}")
                        continue
                    et = et_by_id.get(int(e.etype))
                    if et is None or et.kind not in ("BEAM", "TRUSS", "CABLE"):
                        losses.append(
                            f"*ELTEMPER 单元 {eid} 类型 {getattr(et, 'kind', '?')} "
                            "不支持温度荷载，未导入")
                        continue
                    if eid in el_uniform and abs(el_uniform[eid] - dT) > 1e-12:
                        errors.append(
                            f"*ELTEMPER 单元 {eid} 重复定义不同温度"
                            f"（dT={el_uniform[eid]:g} vs {dT:g}）")
                    else:
                        el_uniform[eid] = dT
        elif sec.name == "THERGRAD":
            found = True
            rows = ([sec.arg] if sec.arg.strip() else []) + sec.lines
            if not rows:
                errors.append("*THERGRAD 缺少温度梯度行")
                continue
            for ln in rows:
                f = [t.strip() for t in ln.split(",")]
                if len(f) < 5:
                    errors.append(f"*THERGRAD 行字段不足：{ln[:70]}")
                    continue
                ids = _expand_mct_elements(f[0])
                if not ids:
                    errors.append(f"*THERGRAD 单元列表为空/非法：{f[0]!r}")
                    continue
                ityp = _strict_number(f[1])
                tz = _strict_number(f[2])
                if ityp is None or tz is None:
                    errors.append(f"*THERGRAD iETYP/TZ 非法：{ln[:70]}")
                    continue
                use_hz = True if not f[3] else _mct_yesno(f[3])
                if use_hz is None:
                    errors.append(f"*THERGRAD bUSEHZ 非法：{f[3]!r}")
                    continue
                hz = _strict_number(f[4]) or 0.0
                rest = f[5:]
                ty = 0.0
                group = ""
                if (len(rest) >= 3
                        and _strict_number(rest[0]) is not None
                        and _mct_yesno(rest[1]) is not None
                        and _strict_number(rest[2]) is not None):
                    ty = float(_strict_number(rest[0]) or 0.0)
                    group = rest[3] if len(rest) > 3 else ""
                elif rest:
                    group = rest[0]
                case = used or group
                if case:
                    cases.add(case)
                if int(round(ityp)) != 1:
                    losses.append(
                        f"*THERGRAD iETYP={ityp:g} 非梁单元梯度未还原：{ln[:60]}")
                    continue
                if abs(ty) > 1e-12:
                    losses.append(
                        f"*THERGRAD TY={ty:g} 非零：FEM 3D 仅支持局部 z 向线性梯度，未还原")
                    continue
                for eid in ids:
                    e = elem_by_id.get(eid)
                    if e is None:
                        errors.append(f"*THERGRAD 引用了不存在的单元 {eid}")
                        continue
                    et = et_by_id.get(int(e.etype))
                    if et is None or et.kind != "BEAM":
                        losses.append(
                            f"*THERGRAD 单元 {eid} 类型 {getattr(et, 'kind', '?')} "
                            "不是 BEAM，未还原")
                        continue
                    if use_hz:
                        h = section_heights.get(int(et.real), 0.0)
                        if h <= 0.0:
                            losses.append(
                                f"*THERGRAD 单元 {eid} bUSEHZ=YES，但截面 {et.real} "
                                "高度无法从 MCT 截面恢复，未导入该梯度")
                            continue
                    else:
                        h = float(hz) * len_to_m
                        if h <= 0.0:
                            errors.append(
                                f"*THERGRAD 单元 {eid} bUSEHZ=NO 需要正 HZ，实测 {hz:g}")
                            continue
                    if eid in el_grad:
                        old_tz, old_h = el_grad[eid]
                        if (abs(old_tz - float(tz)) > 1e-12
                                or abs(old_h - float(h)) > 1e-12 * max(1.0, old_h, h)):
                            errors.append(
                                f"*THERGRAD 单元 {eid} 重复定义不同梯度/梁高"
                                f"（{old_tz:g}/{old_h:g} vs {tz:g}/{h:g}）")
                        continue
                    el_grad[eid] = (float(tz), float(h))

    if not found:
        return None, [], {}, notes, losses, errors
    if has_stage:
        losses.append(
            "MCT 同时含 *STAGE 与温度荷载（*SYSTEMPER/*ELTEMPER/*THERGRAD）："
            "阶段温度组激活尚未还原，温度荷载未导入")
        return None, [], {}, notes, losses, errors
    if len(cases) > 1:
        losses.append(
            "MCT 含多个温度荷载工况（" + "、".join(sorted(cases))
            + "）：ModelSpec3D 只承载一组顶层温度，温度荷载未导入")
        return None, [], {}, notes, losses, errors
    if sys_values:
        v0 = sys_values[0]
        if any(abs(v - v0) > 1e-12 * max(1.0, abs(v), abs(v0))
               for v in sys_values[1:]):
            losses.append(
                "*SYSTEMPER 出现多个不同最终温度：无法映射为单一均匀温度，未导入")
            return None, [], {}, notes, losses, errors
    if sys_values and el_uniform:
        losses.append(
            "同工况混用 *SYSTEMPER 与 *ELTEMPER：Midas 的覆盖/叠加语义未做本体确认，"
            "为避免错误温度场，温度荷载未导入")
        return None, [], {}, notes, losses, errors

    uniform_dT = (float(sys_values[0]) - float(initial_temp)
                  if sys_values else None)
    records: list[tuple[int, str, float]] = []
    h_overrides: dict[int, float] = {}
    for eid in sorted(el_uniform):
        records.append((eid, "UNIFORM", float(el_uniform[eid])))
    for eid in sorted(el_grad):
        tz, h = el_grad[eid]
        records.append((eid, "GRADIENT", float(tz)))
        h_overrides[eid] = float(h)
    if abs(initial_temp) > 1e-12:
        notes.append(
            f"MCT 初始温度 {initial_temp:g}℃：*SYSTEMPER/*ELTEMPER 已换算为"
            " final−initial 温差；*THERGRAD TZ 直接作为上下缘温差")
    if uniform_dT is not None or records:
        notes.append(
            f"温度荷载：均匀温差 {uniform_dT if uniform_dT is not None else '无'}、"
            f"逐单元温度 {len(records)} 条（UNIFORM/GRADIENT）")
    return uniform_dT, records, h_overrides, notes, losses, errors


def _mct_elem_token_ids(token: str) -> tuple[list[int], str | None]:
    """严格解析 MCT 单元列表（1to16 / 1-5 / 逗号或空格列表）。"""
    raw = (token or "").strip()
    if not raw:
        return [], "单元列表为空"
    ids: list[int] = []
    for part in raw.replace(",", " ").split():
        low = part.lower()
        try:
            if "to" in low:
                p = low.index("to")
                a, b = int(part[:p]), int(part[p + 2:])
            elif "-" in part:
                a, b = (int(v) for v in part.split("-", 1))
            else:
                a = b = int(part)
        except ValueError:
            return [], f"非法单元编号 {part!r}"
        if a <= 0 or b < a:
            return [], f"非法单元区间 {part!r}"
        ids.extend(range(a, b + 1))
    return sorted(set(ids)), None


def _tdn_opt_float(tok: str, label: str, errors: list[str]) -> float | None:
    """MCT 可选数值：空字段按 0，非法/非有限记错误并返回 None。"""
    if not (tok or "").strip():
        return 0.0
    v = _strict_number(tok)
    if v is None:
        errors.append(f"{label} 非有限数值：{tok!r}")
    return v


def _parse_mct_tdn_properties(
    secs: list[_Sec], mats: list[Material3D], force_to_n: float,
    len_to_m: float,
) -> tuple[dict[str, dict[str, Any]], list[str], list[str]]:
    """解析 *TDN-PROPERTY（旧版 13 列与 Civil NX 25 列）。

    Civil NX 25 列在 DIA 与 RC 之间多了 RM，且行尾增加 FPK；
    旧版 13 列没有 RM/FPK。两者列位不同，必须按列数/列位分派，不能硬套同一组下标。
    """
    props: dict[str, dict[str, Any]] = {}
    notes: list[str] = []
    errors: list[str] = []
    mat_by_id = {int(m.id): m for m in mats}
    area_scale = len_to_m ** 2
    stress_scale = force_to_n / area_scale

    for sec in secs:
        if sec.name != "TDN-PROPERTY":
            continue
        for ln in sec.lines:
            f = [t.strip() for t in ln.split(",")]
            if not f or not f[0]:
                continue
            name = f[0]
            if name in props:
                errors.append(f"*TDN-PROPERTY 名称重复：{name}")
                continue
            if len(f) >= 20:
                # Civil NX：NAME, TYPE, MATL, AREA, DIA, RM, RC, FF, WF,
                #            US, YS, LT, ASB, ASE, ..., FPK, ...
                idx = dict(typ=1, mat=2, area=3, rc=6, ff=7, wf=8,
                           us=9, ys=10, lt=11, asb=12, ase=13, fpk=19)
            elif len(f) == 13 or (len(f) == 14 and not f[13]):
                # 旧版：NAME, TYPE, MATL, AREA, DIA, RC, FF, WF, US, YS,
                #       LT, ASB, ASE
                idx = dict(typ=1, mat=2, area=3, rc=5, ff=6, wf=7,
                           us=8, ys=9, lt=10, asb=11, ase=12, fpk=None)
            elif (len(f) >= 14 and bool(f[11])
                  and _strict_number(f[11]) is None):
                # Civil NX 省略行尾默认：RC/FF/.../ASE 已齐，FPK 缺省为 0。
                idx = dict(typ=1, mat=2, area=3, rc=6, ff=7, wf=8,
                           us=9, ys=10, lt=11, asb=12, ase=13, fpk=None)
            else:
                errors.append(
                    f"*TDN-PROPERTY {name} 列数 {len(f)} 不受支持"
                    "（支持旧版 13 列与 Civil NX 25 列/省略行尾默认）")
                continue
            if not _is_int(f[idx["mat"]]):
                errors.append(f"*TDN-PROPERTY {name} 的 MATL 非整数：{f[idx['mat']]!r}")
                continue
            matl = int(f[idx["mat"]])
            if matl not in mat_by_id:
                errors.append(f"*TDN-PROPERTY {name} 引用了不存在的材料 {matl}")
                continue
            area_raw = _strict_number(f[idx["area"]])
            if area_raw is None or area_raw <= 0.0:
                errors.append(
                    f"*TDN-PROPERTY {name} 的 AREA 必须为正有限数，实测 {f[idx['area']]!r}")
                continue
            vals: dict[str, float] = {}
            bad = False
            for key in ("rc", "ff", "wf", "us", "ys", "asb", "ase"):
                v = _tdn_opt_float(f[idx[key]], f"*TDN-PROPERTY {name} {key.upper()}",
                                   errors)
                if v is None:
                    bad = True
                    break
                vals[key] = float(v)
            if bad:
                continue
            fpk_raw = 0.0
            if idx["fpk"] is not None and idx["fpk"] < len(f):
                v = _tdn_opt_float(
                    f[idx["fpk"]], f"*TDN-PROPERTY {name} FPK", errors)
                if v is None:
                    continue
                fpk_raw = float(v)
            if any(v < 0.0 for v in vals.values()) or fpk_raw < 0.0:
                errors.append(f"*TDN-PROPERTY {name} 的强度/损失系数不得为负")
                continue
            us_pa = vals["us"] * stress_scale
            ys_pa = vals["ys"] * stress_scale
            fpk_pa = fpk_raw * stress_scale
            fpk_eff = fpk_pa if fpk_pa > 0.0 else (
                us_pa if us_pa > 0.0 else (ys_pa if ys_pa > 0.0 else 0.0))
            props[name] = {
                "name": name,
                "type": f[idx["typ"]].upper(),
                "mat": matl,
                "mat_E": float(mat_by_id[matl].E),
                "area": float(area_raw) * area_scale,
                "rc": vals["rc"],
                "ff": vals["ff"],
                "wf": vals["wf"],
                "us": us_pa,
                "ys": ys_pa,
                "fpk_raw": fpk_pa,
                "fpk": fpk_eff,
                "lt": f[idx["lt"]].upper(),
                "asb": vals["asb"] * len_to_m,
                "ase": vals["ase"] * len_to_m,
                "columns": len(f),
            }
    if props:
        notes.append(
            f"*TDN-PROPERTY：{len(props)} 项（AREA×{area_scale:g}→m²，"
            f"US/YS/FPK×{stress_scale:g}→Pa）")
    return props, notes, errors


def _parse_mct_tdn_profiles(
    secs: list[_Sec], props: dict[str, dict[str, Any]], len_to_m: float,
    elem_ids: set[int],
) -> tuple[list[dict[str, Any]], set[str], list[str], list[str], list[str]]:
    """解析 *TDN-PROFILE 中可核验的 STRAIGHT 3D 直线束。

    支持：参考轴 STRAIGHT/AXIS=X、显式或零旋转角、3D 共线 SPLINE 点列、
    IP 平移、无固定切线/半径/传递长度/脱粘/典型束复制。每个定义块可以
    独占多行；不支持语义整束进入 losses，绝不拍平高阶曲线。
    """
    profiles: list[dict[str, Any]] = []
    known: set[str] = set()
    notes: list[str] = []
    losses: list[str] = []
    errors: list[str] = []

    for sec in secs:
        if sec.name != "TDN-PROFILE":
            continue
        blocks: list[list[str]] = []
        cur: list[str] | None = None
        for ln in sec.lines:
            s = ln.strip()
            if "=" in s and s.split("=", 1)[0].strip().upper() == "NAME":
                if cur is not None:
                    blocks.append(cur)
                cur = [s]
            elif cur is not None:
                cur.append(s)
        if cur is not None:
            blocks.append(cur)
        if not blocks and sec.lines:
            errors.append("*TDN-PROFILE 缺少 NAME= 定义块")
            continue

        for block in blocks:
            head = block[0]
            val = head.split("=", 1)[1].strip()
            parts = [t.strip() for t in val.split(",")]
            name = parts[0] if parts else ""
            if not name:
                errors.append("*TDN-PROFILE 的 NAME 为空")
                continue
            if name in known:
                errors.append(f"*TDN-PROFILE 名称重复：{name}")
                continue
            known.add(name)
            if len(parts) < 6:
                errors.append(
                    f"*TDN-PROFILE {name} 首行字段不足（需要 NAME, PROP, ELEM_LIST, "
                    "BEGIN, END, CURVE, INPUT）")
                continue
            prop_name = parts[1]
            elems_tok = parts[2]
            if not prop_name:
                errors.append(f"*TDN-PROFILE {name} 缺少 TDN-PROPERTY")
                continue

            reasons: list[str] = []
            begin = _tdn_opt_float(parts[3], f"*TDN-PROFILE {name} BEGIN", errors)
            end = _tdn_opt_float(parts[4], f"*TDN-PROFILE {name} END", errors)
            if begin is None or end is None:
                continue
            if abs(begin) > 1e-12 or abs(end) > 1e-12:
                reasons.append(f"BEGIN/END 非零（{begin:g}/{end:g}）")
            curve = parts[5].upper()
            if curve != "SPLINE":
                reasons.append(f"CURVE={curve or '空'}")
            input_type = parts[6].upper() if len(parts) > 6 and parts[6] else ""
            if input_type != "3D":
                reasons.append(f"INPUT={input_type or '空'}")
            if len(block) < 6:
                errors.append(
                    f"*TDN-PROFILE {name} 定义块行数不足（需要 4 行头 + 至少 2 点）")
                continue

            # line 2: GROUP, LENGOPT, BLEN, ELEN, bTP, rNUM, [DeBondBLEN, DeBondELEN]
            l2 = [t.strip() for t in block[1].split(",")]
            if len(l2) < 6:
                errors.append(f"*TDN-PROFILE {name} 第 2 行字段不足（{len(l2)} < 6）")
                continue
            lengopt = l2[1].upper()
            blen = _tdn_opt_float(l2[2], f"*TDN-PROFILE {name} BLEN", errors)
            elen = _tdn_opt_float(l2[3], f"*TDN-PROFILE {name} ELEN", errors)
            btp_tok = l2[4]
            btp = False if not btp_tok else _mct_yesno(btp_tok)
            if btp is None:
                errors.append(f"*TDN-PROFILE {name} bTP 非法：{btp_tok!r}")
                continue
            rnum = _tdn_opt_float(l2[5], f"*TDN-PROFILE {name} rNUM", errors)
            debond_b = debond_e = 0.0
            if len(l2) > 6:
                v = _tdn_opt_float(l2[6], f"*TDN-PROFILE {name} DeBondBLEN", errors)
                if v is None:
                    continue
                debond_b = v
            if len(l2) > 7:
                v = _tdn_opt_float(l2[7], f"*TDN-PROFILE {name} DeBondELEN", errors)
                if v is None:
                    continue
                debond_e = v
            if blen is None or elen is None or rnum is None:
                continue
            if lengopt not in ("", "USER"):
                reasons.append(f"LENGOPT={lengopt}")
            if abs(blen) > 1e-12 or abs(elen) > 1e-12:
                reasons.append(f"传递长度 BLEN/ELEN={blen:g}/{elen:g}")
            if btp:
                reasons.append("bTP=YES 典型束复制")
            if abs(rnum) > 1e-12:
                reasons.append(f"rNUM={rnum:g} 典型束复制")
            if abs(debond_b) > 1e-12 or abs(debond_e) > 1e-12:
                reasons.append(f"脱粘长度={debond_b:g}/{debond_e:g}")

            # line 3: SHAPE, IP_X, IP_Y, IP_Z, AXIS, VX, VY
            l3 = [t.strip() for t in block[2].split(",")]
            if len(l3) < 5:
                errors.append(f"*TDN-PROFILE {name} 第 3 行字段不足（{len(l3)} < 5）")
                continue
            shape = l3[0].upper()
            ipx = _tdn_opt_float(l3[1], f"*TDN-PROFILE {name} IP_X", errors)
            ipy = _tdn_opt_float(l3[2], f"*TDN-PROFILE {name} IP_Y", errors)
            ipz = _tdn_opt_float(l3[3], f"*TDN-PROFILE {name} IP_Z", errors)
            axis = l3[4].upper()
            vx = _tdn_opt_float(l3[5] if len(l3) > 5 else "",
                                f"*TDN-PROFILE {name} VX", errors)
            vy = _tdn_opt_float(l3[6] if len(l3) > 6 else "",
                                f"*TDN-PROFILE {name} VY", errors)
            if any(v is None for v in (ipx, ipy, ipz, vx, vy)):
                continue
            if shape != "STRAIGHT":
                reasons.append(f"SHAPE={shape or '空'}")
            if axis != "X":
                reasons.append(f"AXIS={axis or '空'}")
            if abs(vx) > 1e-12 or abs(vy) > 1e-12:
                reasons.append(f"参考轴方向向量 VX/VY={vx:g}/{vy:g}")

            # line 4: XAR_ANGLE, bPROJECTION, GR_AXIS, GR_ANGLE
            l4 = [t.strip() for t in block[3].split(",")]
            if len(l4) < 2:
                errors.append(f"*TDN-PROFILE {name} 第 4 行字段不足（{len(l4)} < 2）")
                continue
            xar = _tdn_opt_float(l4[0], f"*TDN-PROFILE {name} XAR_ANGLE", errors)
            bproj = l4[1].upper()
            if bproj and _mct_yesno(bproj) is None:
                errors.append(f"*TDN-PROFILE {name} bPROJECTION 非法：{l4[1]!r}")
                continue
            gr_angle = _tdn_opt_float(
                l4[3] if len(l4) > 3 else "",
                f"*TDN-PROFILE {name} GR_ANGLE", errors)
            if xar is None or gr_angle is None:
                continue
            if abs(xar) > 1e-12 or abs(gr_angle) > 1e-12:
                reasons.append(
                    f"旋转角 XAR_ANGLE/GR_ANGLE={xar:g}/{gr_angle:g}")

            # line 5+: X, Y, Z, bFIX, RY, RZ, [RADIUS]
            pts_file: list[tuple[float, float, float]] = []
            point_bad = False
            for pln in block[4:]:
                pf = [t.strip() for t in pln.split(",")]
                if len(pf) < 3:
                    errors.append(
                        f"*TDN-PROFILE {name} 坐标行字段不足：{pln[:60]!r}")
                    point_bad = True
                    break
                px = _strict_number(pf[0])
                py = _strict_number(pf[1])
                pz = _strict_number(pf[2])
                if px is None or py is None or pz is None:
                    errors.append(
                        f"*TDN-PROFILE {name} 坐标非有限数值：{pln[:60]!r}")
                    point_bad = True
                    break
                bfix = False
                if len(pf) > 3 and pf[3]:
                    bfix = _mct_yesno(pf[3])
                    if bfix is None:
                        errors.append(
                            f"*TDN-PROFILE {name} bFIX 非法：{pf[3]!r}")
                        point_bad = True
                        break
                ry = _tdn_opt_float(
                    pf[4] if len(pf) > 4 else "",
                    f"*TDN-PROFILE {name} RY", errors)
                rz = _tdn_opt_float(
                    pf[5] if len(pf) > 5 else "",
                    f"*TDN-PROFILE {name} RZ", errors)
                radius = _tdn_opt_float(
                    pf[6] if len(pf) > 6 else "",
                    f"*TDN-PROFILE {name} RADIUS", errors)
                if ry is None or rz is None or radius is None:
                    point_bad = True
                    break
                if bfix or abs(ry) > 1e-12 or abs(rz) > 1e-12 or abs(radius) > 1e-12:
                    reasons.append(
                        f"切线/半径约束 bFIX={bfix} RY/RZ/R={ry:g}/{rz:g}/{radius:g}")
                pts_file.append((float(px), float(py), float(pz)))
            if point_bad:
                continue
            if len(pts_file) < 2:
                errors.append(f"*TDN-PROFILE {name} 控制点少于 2 个")
                continue

            pts_g = [
                ((x + ipx) * len_to_m, (y + ipy) * len_to_m,
                 (z + ipz) * len_to_m)
                for x, y, z in pts_file
            ]
            xs = [p[0] for p in pts_g]
            ys = [p[1] for p in pts_g]
            zs = [p[2] for p in pts_g]
            if any(b <= a + 1e-12 for a, b in zip(xs, xs[1:])):
                reasons.append("全局 x 非严格递增")
            else:
                y_tol = max(1e-6, 1e-6 * max(1.0, abs(ys[0]),
                                           max(abs(v) for v in ys)))
                if max(abs(v - ys[0]) for v in ys) > y_tol:
                    reasons.append("横桥向 y 沿束变化")
                xlen = xs[-1] - xs[0]
                z_tol = max(1e-6, 1e-6 * max(1.0, xlen))
                max_dev = 0.0
                for x, z in zip(xs[1:-1], zs[1:-1]):
                    z_line = zs[0] + (zs[-1] - zs[0]) * (x - xs[0]) / xlen
                    max_dev = max(max_dev, abs(z - z_line))
                if max_dev > z_tol:
                    reasons.append(
                        f"SPLINE 控制点非共线（最大偏离 {max_dev:.6g} m）")

            if reasons:
                losses.append(
                    f"*TDN-PROFILE {name}：" + "；".join(dict.fromkeys(reasons))
                    + "，未导入")
                continue
            if prop_name not in props:
                errors.append(
                    f"*TDN-PROFILE {name} 引用了不存在的 *TDN-PROPERTY {prop_name}")
                continue
            eids, emsg = _mct_elem_token_ids(elems_tok)
            if emsg:
                errors.append(f"*TDN-PROFILE {name} 的 ELEM_LIST {emsg}")
                continue
            missing = sorted(set(eids) - elem_ids)
            if missing:
                errors.append(
                    f"*TDN-PROFILE {name} 引用了不存在的单元 {missing[:8]}")
                continue
            profiles.append({
                "name": name,
                "prop": prop_name,
                "elems": eids,
                "points": [(x, ys[0], z) for x, _y, z in pts_g],
                "y": ys[0],
                "x0": xs[0],
                "x1": xs[-1],
                "z0": zs[0],
                "z1": zs[-1],
            })
    if profiles:
        notes.append(
            f"*TDN-PROFILE：{len(profiles)} 条 STRAIGHT 3D 共线束可映射为 "
            "TendonDef(POLYLINE)")
    return profiles, known, notes, losses, errors


def _parse_mct_tdn_prestress(
    secs: list[_Sec], known_profiles: set[str],
) -> tuple[dict[str, dict[str, Any]], set[str], list[str], list[str], list[str]]:
    """解析 *TDN-PRESTRESS 一行一束的张拉定义。"""
    rows: dict[str, dict[str, Any]] = {}
    cases: set[str] = set()
    notes: list[str] = []
    losses: list[str] = []
    errors: list[str] = []
    used = ""
    for sec in secs:
        if sec.name == "USE-STLD":
            used = sec.arg.split(",", 1)[0].strip()
            if not used and sec.lines:
                used = sec.lines[0].split(",", 1)[0].strip()
            continue
        if sec.name != "TDN-PRESTRESS":
            continue
        for ln in sec.lines:
            f = [t.strip() for t in ln.split(",")]
            if len(f) < 5:
                errors.append(f"*TDN-PRESTRESS 行字段不足：{ln[:70]}")
                continue
            name = f[0]
            if not name:
                errors.append(f"*TDN-PRESTRESS 缺少钢束名：{ln[:70]}")
                continue
            if name not in known_profiles:
                errors.append(f"*TDN-PRESTRESS 引用了不存在的钢束 {name}")
                continue
            if name in rows:
                errors.append(f"*TDN-PRESTRESS 重复定义钢束 {name}")
                continue
            mode = f[1].upper()
            if mode not in ("FORCE", "STRESS"):
                errors.append(
                    f"*TDN-PRESTRESS {name} 的 FORCE/STRESS 非法：{f[1]!r}")
                continue
            jacking = f[2].upper()
            if jacking not in ("BEGIN", "END", "BOTH"):
                errors.append(
                    f"*TDN-PRESTRESS {name} 的 JACKING 非法：{f[2]!r}")
                continue
            begin = _tdn_opt_float(
                f[3], f"*TDN-PRESTRESS {name} BEGIN", errors)
            end = _tdn_opt_float(
                f[4], f"*TDN-PRESTRESS {name} END", errors)
            if begin is None or end is None:
                continue
            if begin < 0.0 or end < 0.0:
                errors.append(
                    f"*TDN-PRESTRESS {name} 的张拉力/应力不得为负：{begin:g}/{end:g}")
                continue
            if begin == 0.0 and end == 0.0:
                errors.append(f"*TDN-PRESTRESS {name} 的 BEGIN/END 同时为 0")
                continue
            group = f[6] if len(f) > 6 else ""
            case = used or group
            if case:
                cases.add(case)
            rows[name] = {
                "name": name,
                "mode": mode,
                "jacking": jacking,
                "begin": float(begin),
                "end": float(end),
                "igrouting": f[5] if len(f) > 5 else "",
                "group": group,
                "case": case,
            }
    if rows:
        notes.append(f"*TDN-PRESTRESS：{len(rows)} 条张拉定义")
        if len(cases) > 1:
            notes.append(
                "多个钢束预应力工况（" + "、".join(sorted(cases))
                + "）按线性叠加并入单阶段")
    return rows, cases, notes, losses, errors


def _parse_mct_tendons(
    secs: list[_Sec], model: ModelSpec3D, force_to_n: float, len_to_m: float,
    has_stage: bool,
) -> tuple[list[TendonDef], list[Prestress3D], list[str], list[str], list[str]]:
    """把 MCT 钢束段转换为 TendonDef 与 Stage3D.prestress。"""
    present = {s.name for s in secs} & {"TDN-PROPERTY", "TDN-PROFILE",
                                        "TDN-PRESTRESS"}
    if not present:
        return [], [], [], [], []
    if has_stage:
        return [], [], [], [
            "MCT 同时含 *STAGE 与 *TDN-* 钢束：施工阶段张拉时序/荷载组激活"
            "尚未还原，钢束未导入"], []

    props, n_prop, e_prop = _parse_mct_tdn_properties(
        secs, list(model.materials), force_to_n, len_to_m)
    elem_ids = {int(e.id) for e in model.elements}
    profiles, known, n_prof, l_prof, e_prof = _parse_mct_tdn_profiles(
        secs, props, len_to_m, elem_ids)
    pre_rows, _cases, n_pre, l_pre, e_pre = _parse_mct_tdn_prestress(
        secs, known)
    notes = n_prop + n_prof + n_pre
    losses = l_prof + l_pre
    errors = e_prop + e_prof + e_pre
    if errors:
        return [], [], notes, losses, errors

    stress_scale = force_to_n / (len_to_m ** 2)
    tendons: list[TendonDef] = []
    prestresses: list[Prestress3D] = []
    used_props: dict[str, dict[str, Any]] = {}
    missing_fpk: set[str] = set()
    for pr in profiles:
        name = pr["name"]
        prop = props[pr["prop"]]
        if prop["type"] != "INTERNAL":
            losses.append(
                f"*TDN-PROFILE {name} 的属性类型为 {prop['type'] or '空'}"
                "（当前仅支持 INTERNAL），未导入")
            continue
        row = pre_rows.get(name)
        if row is None:
            losses.append(
                f"*TDN-PROFILE {name} 缺少 *TDN-PRESTRESS 张拉荷载"
                "（TendonDef 需要正张拉力），未导入")
            continue
        bval, eval_ = float(row["begin"]), float(row["end"])
        if abs(bval - eval_) > max(1e-9, 1e-6 * max(abs(bval), abs(eval_))):
            losses.append(
                f"*TDN-PRESTRESS {name} 的 BEGIN/END 张拉值不相等"
                f"（{bval:g}/{eval_:g}）：等效荷载仅支持恒定 P，未导入该束")
            continue
        if row["mode"] == "STRESS":
            P = bval * stress_scale * float(prop["area"])
        else:
            P = bval * force_to_n
        if not math.isfinite(P) or P <= 0.0:
            errors.append(f"*TDN-PRESTRESS {name} 换算后的张拉力非法：{P!r}")
            continue
        pts = [TendonPoint3D(x=float(x), y=float(y), z=float(z))
               for x, y, z in pr["points"]]
        try:
            td = TendonDef(
                id=name, label=name, profile="POLYLINE",
                x0=float(pr["x0"]), x1=float(pr["x1"]), y=float(pr["y"]),
                z0=float(pr["z0"]), z1=float(pr["z1"]), points=pts,
                elems=list(pr["elems"]), stage=1, ordinal=0,
                P=float(P), Ap=float(prop["area"]), fpk=float(prop["fpk"]),
                Ep=float(prop["mat_E"]), loss=1.0, loss_ref=0)
            kw = td.prestress_profile_kwargs(model)
            ps = Prestress3D(**kw)
        except (TypeError, ValueError) as exc:
            losses.append(
                f"*TDN-PROFILE {name} 无法映射为 3D 梁链 PROFILE：{exc}，未导入")
            continue
        td = td.model_copy(update={"ordinal": len(tendons) + 1})
        tendons.append(td)
        prestresses.append(ps)
        used_props[prop["name"]] = prop
        if float(prop["fpk"]) <= 0.0:
            missing_fpk.add(prop["name"])

    if tendons:
        notes.append(
            f"已导入 {len(tendons)} 条 MCT 直线钢束：TendonDef 与单阶段 "
            "Stage3D.prestress 逐束对应（P=σ·Ap 或直接 FORCE，恒定 P）。")
        details: list[str] = []
        for p in sorted(used_props.values(), key=lambda v: v["name"]):
            bits: list[str] = []
            if p["ff"] or p["wf"]:
                bits.append(f"摩阻 FF/WF={p['ff']:g}/{p['wf']:g}")
            if p["asb"] or p["ase"]:
                bits.append(f"锚具回缩 ASB/ASE={p['asb']:g}/{p['ase']:g} m")
            if p["rc"]:
                bits.append(f"松弛系数 RC={p['rc']:g}")
            if bits:
                details.append(f"{p['name']}（" + "，".join(bits) + "）")
        tail = ("；文件属性含 " + "；".join(details)) if details else ""
        losses.append(
            "*TDN-PRESTRESS：已按恒定张拉力等效荷载导入，未还原孔道摩阻/"
            "锚具回缩/松弛/两端不等应力沿程分布/张拉顺序/注浆阶段" + tail)
    if missing_fpk:
        losses.append(
            "*TDN-PROPERTY 缺少 US/YS/FPK 极限强度："
            + "、".join(sorted(missing_fpk))
            + " 的 fpk=0，PSC 信息表将按默认口径提示，不据此判合格")
    return tendons, prestresses, notes, losses, errors


def read_mct_text(text: str, *, title: str = "", source: str = "",
                  align_vertical_axes: bool = False) -> MctImport:
    """解析 MCT 文本。**不抛异常**：问题都进 errors / warnings / losses。

    ``align_vertical_axes=True`` 见 :func:`align_vertical_axes`：默认关闭，
    只在"要与 Midas 逐值对拍"时打开。
    """
    secs = _split(_decode(text))
    if not secs:
        return MctImport(model=ModelSpec3D(title=title or "empty_mct"),
                         errors=["文件里没有找到任何 *段（不是 MCT 格式？）"])
    has_stage = any(s.name == "STAGE" for s in secs)

    unit, force_to_n, len_to_m = _parse_unit(secs)
    gravity, w_g = _parse_gravity(secs, len_to_m)
    mats, poisson, thermal_alpha, w_mat = _parse_materials(
        secs, force_to_n, len_to_m, gravity)
    reals, e_sec, w_sec, zero_i = _parse_sections(secs, len_to_m)
    psc_reals, e_psc, w_psc, zero_psc = _parse_pscvalue(secs, len_to_m)
    reals = reals + psc_reals
    zero_i = list(zero_i) + [i for i in zero_psc if i not in zero_i]
    nodes, e_node = _parse_nodes(secs, len_to_m)
    rows, e_el, w_el = _parse_elements(secs)
    bounds, w_bc = _parse_constraints(secs)
    spring_bounds, notes_sp, e_sp = _parse_springs(
        secs, nodes, force_to_n, len_to_m)
    bounds, notes_spd, losses_spd, errors_spd = _parse_mct_spdisp(
        secs, nodes, bounds, spring_bounds, len_to_m, has_stage)
    bounds = list(bounds) + list(spring_bounds)
    if has_stage:
        loads, elem_loads, self_grav, w_ld, l_ld = [], [], None, [], []
    else:
        loads, elem_loads, self_grav, w_ld, l_ld = _parse_loads(
            secs, force_to_n, len_to_m, gravity)
    rl_transfer, notes_rl, e_rl = _parse_rigidlinks(secs, nodes)

    nodes, rows, offset_transfer, notes_off, e_off, offset_meta = _parse_offsets(
        secs, nodes, rows, len_to_m,
        next_node_id=max((int(n.id) for n in nodes), default=0) + 1,
        next_ce_id=max((int(c.id) for c in rl_transfer.constraints), default=0) + 1)
    nodal_masses, notes_mass, e_mass = _parse_nodal_masses(
        secs, nodes, force_to_n, len_to_m)

    ets, els, e_wire = _wire_types(nodes, rows, reals, mats)
    if offset_meta:
        for e in els:
            meta = offset_meta.get(int(e.id))
            if meta is not None:
                e.source = dict(meta)
    releases, notes_rls, e_rls = _parse_frame_releases(secs, els, ets)
    prior_ce = max(
        [int(c.id) for c in rl_transfer.constraints]
        + [int(c.id) for c in offset_transfer.constraints], default=0)
    el_transfer, tenscomp_links, notes_el, e_el = _parse_elasticlinks(
        secs, nodes, els, ets, force_to_n, len_to_m,
        next_elem_id=max((int(e.id) for e in els), default=0) + 1,
        next_ce_id=prior_ce + 1, has_stage=has_stage)
    reals, w_apply = _apply_g(reals, ets, mats, poisson)
    reals, els, w_alpha = _apply_thermal_alpha(
        reals, els, ets, thermal_alpha)
    initial_temp = _parse_initial_temperature(secs)
    section_heights = _mct_section_heights(secs, len_to_m)
    (temp_uniform, temp_records, temp_h, notes_temp,
     losses_temp, errors_temp) = _parse_mct_temperatures(
        secs, els, ets, initial_temp, section_heights,
        len_to_m, has_stage)
    if temp_h:
        els = [e.model_copy(update={"h": temp_h[e.id]})
               if e.id in temp_h else e for e in els]
    w_temp: list[str] = []
    if (temp_uniform is not None or temp_records) and not (
            any(r.ALPHA > 0.0 for r in reals)
            or any(e.alpha > 0.0 for e in els)):
        w_temp.append(
            "MCT 含温度荷载，但材料 THERMAL/ALPHA 均为 0：FEM 热应变将为 0")

    bad_sec = sorted({t.real for t in ets
                      if t.kind in ("BEAM", "BEAM7") and t.real in zero_i})
    if bad_sec:
        w_sec = list(w_sec) + [
            f"截面 {i} 的 Iyy 或 Izz 为 0，却被梁单元引用：该方向的弯曲刚度退化，"
            f"模型可能奇异" for i in bad_sec]

    counts: dict[str, int] = {}
    losses: list[str] = []
    for s in secs:
        counts[s.name] = counts.get(s.name, 0) + 1
        if s.name not in _BENIGN and s.name not in _LOSSY:
            losses.append(f"未识别的段 *{s.name}（{len(s.lines)} 行）已跳过")
    for name, msg in _LOSSY.items():
        if counts.get(name):
            losses.append(f"*{name}：{msg}")
    losses.extend(losses_temp)
    losses.extend(losses_spd)

    errors = (list(e_node) + list(e_sec) + list(e_el) + list(e_wire)
              + list(e_psc) + list(e_rl) + list(e_rls) + list(e_el)
              + list(e_sp) + list(e_off) + list(e_mass) + list(errors_temp)
              + list(errors_spd))
    notes: list[str] = (list(notes_rl) + list(notes_rls)
                        + list(notes_el) + list(notes_sp) + list(notes_off)
                        + list(notes_mass) + list(notes_temp)
                        + list(notes_spd))
    if (unit[0], unit[1]) != ("N", "M"):
        notes.append(f"文件单位是 {unit[0]}, {unit[1]}，已换算到 m / N / Pa"
                     f"（长度 ×{len_to_m:g}、力 ×{force_to_n:g}）")
    if not nodes:
        errors.append("没有读到任何节点（*NODE 段缺失或格式不符）")
    if not els:
        errors.append("没有读到任何可用的梁/桁架/索单元")

    if errors:
        model = ModelSpec3D(title=title or "imported_mct")
    else:
        try:
            model = ModelSpec3D(
                title=title or "imported_mct",
                nodes=nodes, materials=mats, reals=reals, etypes=ets,
                elements=els, boundaries=bounds, releases=releases, loads=loads,
                elem_loads=elem_loads,
                mct_tenscomp_links=list(tenscomp_links),
                gravity=self_grav if self_grav is not None else (0.0, 0.0, 0.0))
            from midas_link_transfer import combine
            tr_all = combine(rl_transfer, offset_transfer, el_transfer)
            if tr_all.springs or tr_all.constraints:
                spring_etype = 91
                if tr_all.springs:
                    spring_etype = max((int(t.id) for t in model.etypes), default=0) + 1
                    mat_id = min((int(m.id) for m in model.materials), default=1)
                    real_id = min((int(r.id) for r in model.reals), default=1)
                    model = model.model_copy(update={
                        "etypes": list(model.etypes) + [ElemTypeDef3D(
                            id=spring_etype, kind="SPRING",
                            mat=mat_id, real=real_id)]})
                model = tr_all.apply(model, spring_etype=spring_etype)
            if nodal_masses:
                mass_etype = max((int(t.id) for t in model.etypes), default=0) + 1
                mat_id = min((int(m.id) for m in model.materials), default=1)
                real_id = min((int(r.id) for r in model.reals), default=1)
                model = model.model_copy(update={
                    "etypes": list(model.etypes) + [ElemTypeDef3D(
                        id=mass_etype, kind="MASS", mat=mat_id, real=real_id)]})
                elements = list(model.elements)
                next_eid = max((int(e.id) for e in elements), default=0) + 1
                for nid, dof, mass in nodal_masses:
                    elements.append(Element3D(
                        id=next_eid, etype=mass_etype, n1=nid, n2=nid,
                        edof=dof, point_mass=mass))
                    next_eid += 1
                model = model.model_copy(update={"elements": elements})
        except Exception as exc:                        # noqa: BLE001
            # pydantic 的校验失败（梁缺 J、索缺 IW…）也当错误返回，不往外抛
            return MctImport(
                model=ModelSpec3D(title=title or "imported_mct"), unit=unit,
                gravity=gravity,
                errors=errors + [f"模型校验失败：{exc}"],
                warnings=w_mat + w_sec + w_psc + w_el + w_bc + w_ld + w_apply + w_g,
                losses=losses + l_ld, notes=notes, sections=counts,
                source=source)

    tendons_imported: list[TendonDef] = []
    prestress_imported: list[Prestress3D] = []
    if not errors:
        (tendons_imported, prestress_imported, notes_tdn,
         losses_tdn, errors_tdn) = _parse_mct_tendons(
            secs, model, force_to_n, len_to_m, has_stage)
        notes.extend(notes_tdn)
        losses.extend(losses_tdn)
        if errors_tdn:
            errors.extend(errors_tdn)
            model = ModelSpec3D(title=title or "imported_mct")

    w_stage: list[str] = []
    l_stage: list[str] = []
    if not errors and has_stage:
        specs, e_spec = _parse_stage_blocks(secs)
        struct_groups, declared_bndr, _declared_load, e_grp = \
            _parse_mct_group_defs(secs, nodes, rows)
        bnd_tags, ungrouped_bnd, w_bg = _parse_stage_boundary_tags(secs, bounds)
        load_defs, w_sl, l_sl, e_sl = _parse_stage_load_defs(
            secs, force_to_n, len_to_m, gravity)
        stage_parse_errors = list(e_spec) + list(e_grp) + list(e_sl)
        if stage_parse_errors:
            errors.extend(stage_parse_errors)
            model = ModelSpec3D(title=title or "imported_mct")
        else:
            stages, n_stage, w_stage2, l_stage2, e_stage = _build_mct_stages(
                model, specs, struct_groups, declared_bndr, bnd_tags,
                ungrouped_bnd, load_defs, {int(e.id) for e in els})
            if e_stage:
                errors.extend(e_stage)
                model = ModelSpec3D(title=title or "imported_mct")
            else:
                model = model.model_copy(update={
                    "stages": stages,
                    "loads": [],
                    "elem_loads": [],
                    "gravity": (0.0, 0.0, 0.0),
                })
                notes.extend(n_stage)
                w_stage.extend(w_bg + w_sl + w_stage2)
                l_stage.extend(l_sl + l_stage2)

    # 无 *STAGE 的 MCT 仍补一个全激活单阶段，但梁分布荷载/自重保留原生
    # StageElemLoad3D / StageGravity3D：若先折算成等效节点力，位移虽对，杆端
    # 内力会少扣固端力（K·u 直接当内力，节点等效弯矩污染结果）。
    if (not errors and not model.stages
            and (loads or elem_loads or self_grav is not None
                 or tendons_imported)):
        stage_elem_loads: list[StageElemLoad3D] = []
        for el in elem_loads:
            hi = el.e_to if el.e_to is not None else el.e_from
            elems = list(range(int(el.e_from), int(hi) + 1))
            try:
                stage_elem_loads.append(StageElemLoad3D(
                    elems=elems, dir=el.dir, q1=el.q1, q2=el.q2))
            except ValueError as exc:
                errors.append(f"*BEAMLOAD 无法写入阶段单元荷载：{exc}")
        stage_gravity = None
        if self_grav is not None:
            stage_gravity = StageGravity3D(
                gx=self_grav[0], gy=self_grav[1], gz=self_grav[2])
        if not errors:
            stage_elem_temps = [
                StageElemTemp3D(elems=[int(eid)], kind=kind, dt=float(dt))
                for eid, kind, dt in temp_records
            ]
            model.stages = [Stage3D(
                id=1, activate=[e.id for e in model.elements],
                loads=list(loads), elem_loads=stage_elem_loads,
                gravity=stage_gravity,
                uniform_temperature=temp_uniform,
                element_temperatures=stage_elem_temps,
                prestress=list(prestress_imported))]
            if tendons_imported:
                model.tendons = list(tendons_imported)
            model.loads = list(loads)
            # 阶段求解器拒绝顶层 *ELEMENT_LOAD / *GRAVITY；数据已进入 Stage3D。
            model.elem_loads = []
            model.gravity = (0.0, 0.0, 0.0)
            notes.append(
                f"已补一个「全激活」施工阶段（{len(model.elements)} 个单元、"
                f"{len(loads)} 条节点力、{len(stage_elem_loads)} 组单元分布荷载"
                f"{'、全局自重场' if stage_gravity is not None else ''}"
                f"{'、' + str(len(prestress_imported)) + ' 条预应力束' if prestress_imported else ''}）："
                "MCT 没有施工阶段，导入沿用单阶段契约；分布荷载/自重/预应力保留原生"
                "StageElemLoad3D/StageGravity3D/prestress 上下文，杆端内力可正确扣固端力。")

    # 纯温度 MCT（无节点/分布/自重荷载）不造阶段，保留顶层温度段。
    if (not errors and not model.stages
            and (temp_uniform is not None or temp_records)):
        top_elem_temps = [
            ElementTemp3D(elements=str(int(eid)), kind=kind, dT=float(dt))
            for eid, kind, dt in temp_records
        ]
        model = model.model_copy(update={
            "uniform_temperature": temp_uniform,
            "element_temperatures": top_elem_temps,
        })

    # 竖向构件的局部轴：与 Midas 相差绕杆轴 −90°（见 _axis_convention_warning）。
    # 默认**只报不改**；align_vertical_axes=True 才复制实常数做互换。
    w_ax: list[str] = []
    if not errors:
        if align_vertical_axes:
            model, ax_notes = _ALIGN_VERTICAL_AXES(model)
            notes.extend(ax_notes)
        else:
            msg_ax = _axis_convention_warning(model)
            if msg_ax:
                w_ax = [msg_ax]

    warnings = (w_g + w_mat + w_sec + w_psc + w_el + w_bc + w_ld + w_apply + w_alpha
                + w_temp + w_stage + w_ax)
    if any(t.kind == "CABLE" for t in ets):
        warnings.append("TENSTR（只受拉索）→ CABLE。线性内核仍按 TRUSS 处理"
                        "（可压、不计垂度）；要按只受拉算请走斜拉桥内核")
    return MctImport(model=model, unit=unit, gravity=gravity, errors=errors,
                     warnings=warnings, losses=losses + l_ld + l_stage, notes=notes,
                     sections=counts, source=source)


def read_mct_file(path: str | os.PathLike[str], *, title: str = "",
                  align_vertical_axes: bool = False) -> MctImport:
    p = Path(path)
    return read_mct_text(_decode(p.read_bytes()), title=title or p.stem,
                         source=str(p), align_vertical_axes=align_vertical_axes)


def read_mct(source: str | bytes | os.PathLike[str], *, title: str = "",
             align_vertical_axes: bool = False) -> MctImport:
    """从文本 / 字节 / 路径导入。文本里出现 ``*`` 就按文本处理。"""
    if isinstance(source, bytes):
        return read_mct_text(_decode(source), title=title, source="<bytes>",
                             align_vertical_axes=align_vertical_axes)
    if isinstance(source, (Path, os.PathLike)):
        return read_mct_file(source, title=title,
                             align_vertical_axes=align_vertical_axes)
    s = str(source)
    if "*" in s and "\n" in s:
        return read_mct_text(s, title=title, source="<text>",
                             align_vertical_axes=align_vertical_axes)
    return read_mct_file(s, title=title,
                         align_vertical_axes=align_vertical_axes)


# ================================================================ CLI
def main(argv: list[str] | None = None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    if not argv or argv[0] in ("-h", "--help"):
        print("mct_io —— MIDAS Civil .mct 双向互导")
        print("用法：")
        print("  python mct_io.py import <in.mct> [out.dat]   导入，可选写出 .dat")
        print("  python mct_io.py export grillage|cable [out.mct]")
        return 0

    cmd = argv[0]
    if cmd == "import":
        if len(argv) < 2:
            print("缺少 .mct 路径")
            return 2
        imp = read_mct_file(argv[1])
        sm = imp.summary()
        print(f"节点 {sm['nodes']}  单元 {sm['elements']}  材料 {sm['materials']}  "
              f"截面 {sm['reals']}  约束 {sm['boundaries']}  节点力 {sm['loads']}")
        print(f"单位 {sm['unit']}  竖向合力 {sm['load_sum_z'] / 1e3:,.1f} kN")
        if sm.get("stages", 0) > 1 or sm.get("stage_elem_loads", 0):
            print(f"施工阶段 {sm['stages']}  阶段节点力 {sm.get('stage_loads', 0)}  "
                  f"阶段单元荷载 {sm.get('stage_elem_loads', 0)}")
        for tag, items in (("错误", imp.errors), ("告警", imp.warnings),
                           ("未还原", imp.losses)):
            for one in items:
                print(f"  [{tag}] {one}")
        if not imp.ok:
            return 1
        if len(argv) >= 3:
            try:
                dat_text = imp.model.to_dat()
            except ValueError as exc:
                print(f"不能写出线性 .dat：{exc}")
                return 1
            Path(argv[2]).parent.mkdir(parents=True, exist_ok=True)
            Path(argv[2]).write_text(dat_text, encoding="utf-8")
            print(f"已写出 {argv[2]}")
        return 0

    if cmd == "export":
        kind = argv[1] if len(argv) > 1 else "grillage"
        out = Path(argv[2] if len(argv) > 2 else f"out/{kind}.mct")
        if kind.startswith("cable"):
            from cable_stayed_3d import build_cable_stayed_3d
            model, _info = build_cable_stayed_3d()
        else:
            from grillage_3d import build_box_grillage_3d
            model = build_box_grillage_3d(staged=True, lane_code="JTG_D60")
        warns = write_mct(model, out)
        print(f"已写出 {out}（{out.stat().st_size / 1024:.0f} KB）")
        for w in warns:
            print(f"  · {w}")
        return 0

    print(f"未知子命令 {cmd!r}")
    return 2


if __name__ == "__main__":
    sys.exit(main())
