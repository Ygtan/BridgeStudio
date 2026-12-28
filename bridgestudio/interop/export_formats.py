"""X20 多格式导出器（ANSYS / Abaqus / MIDAS）在 BridgeStudio 侧的落点。

统一约定见 ``X20_接入约定.md``：本模块是铁律 2 的**唯一转换点**
（``to_canonical``），资产档位 A0/A1/A2/A3 见契约 §7；字段、单位、坐标与
已知缺陷修正清单见契约 §4 / §6；术语「canonical dict」的含义见契约 §2。

上游 X20 的 ``bridge_fe_modeler.py`` 以 canonical dict 作为输入；BridgeStudio 的
唯一数据源是 ``ModelSpec3D``。两者字段同构但命名不同，所以这里只做两件事：

    to_canonical(model: ModelSpec3D) -> dict     一层薄映射（唯一转换点）
    write_{ansys,abaqus,midas}_file(model: dict, path: str) -> None
                                                 签名与 X20 完全一致

为什么不改签名直接吃 ``ModelSpec3D``：X20 那两千行是验证过的资产，改签名要逐行
把 ``model["nodes"]`` 改成 ``model.nodes``，改错一个键名不会报错、只会写出错数据；
适配器集中在一处，错了只错一个地方。附带好处：这份适配器同时就是两套数据模型的
对照表——以后要查「B 版的 IY 对应 X20 的 IYY 还是 IZZ」，看 ``_REAL_FIELDS`` 即可。

三处「完全合法但算错」的映射，逐一交代（这也是本文件存在的理由）：

1) **惯矩方向**。X20 的 BEAM3D 用 ANSYS 命名（AREA/IZZ/IYY/IXX），FEM-Eigen 用
   IY/IZ/J。两者都以「绕哪根轴」定义，所以按同名映射：IY→IYY、IZ→IZZ、J→IXX。
   千万不要按「竖向/横向」去对——FEM-Eigen 的桥在 X-Z 平面、竖向是 Z，而 ANSYS
   沿 X 的梁竖向是 Y；一旦按语义错配，整座桥的抗弯刚度张冠李戴，文件却完全合法，
   打开也看不出异常。

2) **泊松比**。``ModelSpec3D`` 不存 ν，只存 G（在实常数里）。必须用 ν = E/(2G) − 1
   反算，才能保证导出的剪切刚度与原模型一致；随手填 0.3 会让 G 变成 E/2.6，
   混凝土的 G 差 20% 以上。

3) **线膨胀系数**。``ModelSpec3D`` 把 α 存在 ``RealConst3D.ALPHA``（逐截面），
   材料行只能带一个 ``THERMAL``。同一材料关联截面 α 一致时照搬；缺失时填 0，
   冲突时取首个并警告。温度场则映射为 ``*SYSTEMPER`` / ``*ELTEMPER`` /
   ``*THERGRAD``（Midas 初始温度写 0，最终温度即温差）。

另外，X20 原版三处明确缺陷在此修正（详见各函数内的「X20 原版」注释）：
    · ANSYS 节点力 dof 3 被映射成 MZ（弯矩），应为 FZ；
    · ANSYS 文件尾部硬编码 ``ACEL,0,10,0`` + ``ANTYPE,4`` + ``SOLVE``（调试残留，
      会覆盖前面写的重力并用瞬态求解器静力模型）；
    · Abaqus 节点力 dof 3 被映射成 6（UR3），应为 3；BEAM3D 截面缺方向向量，
      且 I11/I22 按语义对调（局部 1 轴指向 -Z，I11 应是 IZZ）。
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
from typing import Any

from model_spec_3d import ModelSpec3D

__all__ = [
    "to_canonical",
    "write_ansys_file",
    "write_abaqus_file",
    "write_midas_file",
    "export_all",
    "ANSYS_ELEMENT_TYPES",
    "ABAQUS_ELEMENT_TYPES",
    "MIDAS_ELEMENT_TYPES",
]

ANSYS_ELEMENT_TYPES: dict[str, str] = {
    "BEAM3D": "BEAM4",
    "TRUSS3D": "LINK180",
    "CABLE3D": "LINK180",
}

ABAQUS_ELEMENT_TYPES: dict[str, str] = {
    "BEAM3D": "B31",
    "TRUSS3D": "T3D2",
    "CABLE3D": "T3D2",
}

MIDAS_ELEMENT_TYPES: dict[str, str] = {
    "BEAM3D": "BEAM",
    "TRUSS3D": "TRUSS",
    "CABLE3D": "TENSTR",
}

#: ModelSpec3D 的 ElemKind3D → X20 的 canonical kind。
#: BEAM7 收敛到 BEAM3D：X20/ANSYS BEAM4 都只有 6 个自由度，第 7 自由度（翘曲）
#: 无处安放，IW 会在导出时丢失——这是格式能力限制，不是映射遗漏。
_KIND_MAP = {
    "BEAM": "BEAM3D",
    "BEAM7": "BEAM3D",
    "TRUSS": "TRUSS3D",
    "CABLE": "CABLE3D",
}

#: 连续杆系族（ANSYS/Abaqus/MCT 的 ``*ELEMENT`` 与截面只能搬这些）；
#: MASS/SPRING/DAMP/INERTER 是离散族，绝不能沿用 BEAM3D 默认值。
_CONTINUOUS_KINDS = frozenset(_KIND_MAP)
_DISCRETE_KINDS = frozenset({"SPRING", "MASS", "DAMP", "INERTER"})

_DOF_NAMES = ("UX", "UY", "UZ", "ROTX", "ROTY", "ROTZ")

#: B 版实常数 → X20 fields 的对照表（同名映射，见模块 docstring 第 1 条）。
_REAL_FIELDS_BEAM = {
    "AREA": "A",
    "IZZ": "IZ",
    "IYY": "IY",
    "IXX": "J",
    "ISTRN": "ISTRN",
    "ADDMAS": "ADDMASS",
    "WT": "WT",
    "WB": "WB",
    # 侧向截面模量：ANSYS/Abaqus 用不到，MCT 的截面纤维距离要用它反算
    # （CyP = Izz / WY）。放在这里而不是单独传参，是因为它本来就是实常数的
    # 一份字段，出处只有一个。
    "WY": "WY",
    "WTORS": "WTORS",
}
_REAL_FIELDS_TRUSS = {
    "A_TRUSS": "A",
    "ISTRN": "ISTRN",
    "ADDMAS": "ADDMASS",
}


def _num(value: Any) -> str:
    """数值格式化。10 位有效数字，与 model_spec_3d.fmt 保持一致。"""
    try:
        v = float(value)
    except (TypeError, ValueError):
        return "0"
    if v == 0.0:
        return "0"
    return f"{v:.10g}"


def _poisson(E: float, G: float) -> tuple[float, bool]:
    """由 G 反算泊松比：ν = E/(2G) − 1。

    返回 (ν, 是否由 G 反算)。当 G 缺失或反算结果不在 (0.01, 0.49) 内时退化为
    0.3（钢/混凝土常规值）并告知调用方——退化的代价是剪切刚度不再与原模型一致，
    调用方应当据此告警。
    """
    if E > 0.0 and G > 0.0:
        nu = E / (2.0 * G) - 1.0
        if 0.01 < nu < 0.49:
            return nu, True
    return 0.3, False


def _collect_loads(model: ModelSpec3D) -> tuple[list[tuple[int, int, float]],
                                                list[str]]:
    """把模型里的荷载汇总成一份「单工况节点力」。返回 ([(节点, 自由度, 值)], 告警)。

    **为什么必须求和而不是只读 model.loads**：三维内核的荷载只挂在施工阶段上
    （``solveModel3DStages`` 里 ``mc.loads = st.loads``，``m.loads`` 被忽略），
    梁格模型的 ``model.loads`` 是空的。旧实现只读 ``model.loads``，于是三跨
    梁格的 141 条阶段荷载一条都没写出去——导出的 MIDAS/ANSYS/Abaqus 模型
    「有刚度、有支座、零荷载」，求解得到全零位移，而文件完全合法。

    判据与内核一致：**有阶段就只看阶段荷载**，不把两者相加（否则凭空多一份力）。
    线性分析里各阶段节点力可叠加，合并后的单工况与"分阶段累加"在构型相同时
    严格相等；有钝化或阶段间构型差异时不等价，故单独告警。
    """
    warns: list[str] = []
    if not model.stages:
        return [(ld.node, ld.dof, ld.value) for ld in model.loads], warns

    acc: dict[tuple[int, int], float] = {}
    order: list[tuple[int, int]] = []
    seen_order: set[tuple[int, int]] = set()
    for s in model.stages:
        # 内核每阶段先执行 *STAGE_UNLOAD（节点/自由度），再加本阶段 *STAGE_LOAD。
        for u in s.unloads:
            if u.elems or u.node is None or u.dofs is None:
                continue
            for d in range(int(u.dofs[0]), int(u.dofs[1]) + 1):
                acc.pop((int(u.node), d), None)
        for ld in s.loads:
            key = (ld.node, ld.dof)
            if key not in seen_order:
                seen_order.add(key)
                order.append(key)
            acc[key] = acc.get(key, 0.0) + ld.value

    dead = [(s.id, len(s.deactivate)) for s in model.stages if s.deactivate]
    if dead:
        warns.append(
            f"模型有 {sum(n for _i, n in dead)} 个单元被钝化（阶段 "
            + "、".join(str(i) for i, _n in dead)
            + "）。ANSYS/Abaqus 导出仍是**单工况全激活**模型：钝化单元依然存在、"
              "也参与受力，与被钝化后的构型不同；MCT 仅在支持的多阶段子集写 "
              "*STAGE，否则回退静态汇总。")
    result = [(n, d, acc[(n, d)]) for (n, d) in order
              if (n, d) in acc and acc[(n, d)] != 0.0]
    warns.append(
        f"施工阶段节点力已合并为单一静态工况供 ANSYS/Abaqus 使用：{len(model.stages)} 个阶段、"
        f"{sum(len(s.loads) for s in model.stages)} 条节点力 → "
        f"{len(result)} 个独立自由度。线性叠加；构型相同时与分阶段累加严格相等；"
        "MCT 可表达时另写 *STAGE，否则回退该静态汇总。")
    return result, warns


def _collect_element_loads(model: ModelSpec3D
                           ) -> tuple[list[dict[str, Any]], list[str]]:
    """把顶层/逐阶段单元分布荷载折算成单工况 ``element_loads``。

    每阶段先按 ``StageUnload3D.elems`` 清除累计分布荷载，再加本阶段
    ``StageElemLoad3D``；同一 ``(elem, dir)`` 的 q1/q2 线性相加。这样
    MCT 导入的 ALOAD/DLOAD 增量序列回写为静态 *BEAMLOAD 时仍得到正确终态。
    """
    warns: list[str] = []
    acc: dict[tuple[int, str], list[float]] = {}
    order: list[tuple[int, str]] = []
    etype_by_id = {t.id: t for t in model.etypes}
    elem_by_id = {e.id: e for e in model.elements}
    missing_eids: set[int] = set()
    nonbeam: dict[int, str] = {}

    def add(eid: int, direction: str, q1: float, q2: float) -> None:
        elem = elem_by_id.get(eid)
        if elem is None:
            missing_eids.add(eid)
            return
        et = etype_by_id.get(elem.etype)
        kind = et.kind if et is not None else "?"
        if kind not in ("BEAM", "BEAM7"):
            nonbeam[eid] = kind
            return
        key = (int(eid), direction)
        if key not in acc:
            order.append(key)
            acc[key] = [0.0, 0.0]
        acc[key][0] += q1
        acc[key][1] += q2

    if model.stages:
        n_stage_entries = 0
        for s in model.stages:
            for u in s.unloads:
                for eid in u.elems:
                    for key in [k for k in acc if k[0] == int(eid)]:
                        acc.pop(key, None)
            for el in s.elem_loads:
                n_stage_entries += 1
                direction = str(el.dir).strip().upper()
                if direction not in ("GX", "GY", "GZ", "LX", "LY", "LZ"):
                    warns.append(
                        f"阶段 {s.id} 的单元分布荷载方向 {el.dir!r} 非法，未导出")
                    continue
                if not all(math.isfinite(float(q))
                           for q in (el.q1, el.q2)):
                    warns.append(
                        f"阶段 {s.id} 的单元分布荷载 q1/q2 非有限，未导出")
                    continue
                for eid in el.elems:
                    add(int(eid), direction, float(el.q1), float(el.q2))
        active_pairs = sum(
            1 for key in order
            if key in acc and (acc[key][0] != 0.0 or acc[key][1] != 0.0))
        if n_stage_entries or any(u.elems for s in model.stages for u in s.unloads):
            warns.append(
                f"施工阶段单元分布荷载已合并为单一静态工况供 ANSYS/Abaqus 使用："
                f"{len(model.stages)} 个阶段、"
                f"{n_stage_entries} 条阶段单元荷载 → {active_pairs} 个 (单元,方向) 组合。"
                "线性叠加；构型相同时与分阶段累加严格相等；"
                "MCT 可表达时另写 *STAGE，否则回退该静态汇总。")
        if any(s.gravity is not None or s.self_weights for s in model.stages):
            warns.append(
                "阶段 *STAGE_GRAVITY / *STAGE_SELF_WEIGHT 未折算进静态导出荷载；"
                "导出文件只含阶段节点力与显式单元分布荷载合计")
    else:
        for el in model.elem_loads:
            direction = str(el.dir).strip().upper()
            if direction not in ("GX", "GY", "GZ", "LX", "LY", "LZ"):
                warns.append(f"单元分布荷载方向 {el.dir!r} 非法，未导出")
                continue
            if not all(math.isfinite(float(q)) for q in (el.q1, el.q2)):
                warns.append("单元分布荷载 q1/q2 非有限，未导出")
                continue
            hi = int(el.e_to if el.e_to is not None else el.e_from)
            if int(el.e_from) <= 0 or hi < int(el.e_from):
                warns.append(
                    f"单元分布荷载区间 {el.e_from}-{hi} 非法，未导出")
                continue
            for eid in range(int(el.e_from), hi + 1):
                add(eid, direction, float(el.q1), float(el.q2))

    if missing_eids:
        warns.append(
            f"单元分布荷载引用了不存在的单元 {sorted(missing_eids)[:8]}，未导出")
    if nonbeam:
        detail = "、".join(f"{eid}:{kind}" for eid, kind in sorted(nonbeam.items())[:8])
        warns.append(
            f"单元分布荷载位于非 BEAM 单元（{detail}）："
            "Midas *BEAMLOAD 仅支持 BEAM/BEAM7，未导出")

    out = [
        {"elem": eid, "dir": direction,
         "q1": acc[(eid, direction)][0], "q2": acc[(eid, direction)][1]}
        for eid, direction in order
        if (eid, direction) in acc
        and (acc[(eid, direction)][0] != 0.0
             or acc[(eid, direction)][1] != 0.0)
    ]
    return out, warns


def _expand_temp_selector(selector: str) -> list[int] | None:
    """展开 ModelSpec3D 单元温度选择器（单号/逗号/``a-b``/``atoB``）。"""
    raw = str(selector or "").strip()
    if not raw or raw.upper() == "ALL":
        return None
    out: list[int] = []
    for part in raw.replace(";", ",").split(","):
        p = part.strip().lower()
        if not p:
            continue
        try:
            if "-" in p:
                a, b = p.split("-", 1)
                lo, hi = int(a), int(b)
            elif "to" in p:
                a, b = p.split("to", 1)
                lo, hi = int(a), int(b)
            else:
                lo = hi = int(p)
        except ValueError:
            return None
        if lo <= 0 or hi < lo:
            return None
        out.extend(range(lo, hi + 1))
    return sorted(set(out)) or None


def _collect_temperatures(model: ModelSpec3D
                          ) -> tuple[float | None, list[dict[str, Any]], list[str]]:
    """把顶层/阶段温度增量汇总为静态导出的均温与逐单元线形温度。"""
    warns: list[str] = []
    uniform: float | None = None
    acc: dict[tuple[int, str], float] = {}
    order: list[tuple[int, str]] = []

    def add(eid: int, kind: str, dt: float) -> None:
        key = (int(eid), kind)
        if key not in acc:
            order.append(key)
            acc[key] = 0.0
        acc[key] += dt

    if model.stages:
        uparts: list[float] = []
        n_elem_parts = 0
        for s in model.stages:
            if s.uniform_temperature is not None:
                v = float(s.uniform_temperature)
                if math.isfinite(v):
                    uparts.append(v)
                else:
                    warns.append(f"阶段 {s.id} 均匀温度非有限，未导出")
            for st in s.element_temperatures:
                n_elem_parts += 1
                kind = str(st.kind).upper()
                dt = float(st.dt)
                if kind not in ("UNIFORM", "GRADIENT") or not math.isfinite(dt):
                    warns.append(f"阶段 {s.id} 单元温度条目非法，未导出")
                    continue
                for eid in st.elems:
                    add(int(eid), kind, dt)
        if uparts:
            uniform = sum(uparts)
        if uparts or n_elem_parts:
            warns.append(
                f"施工阶段温度荷载已合并为单一静态工况：{len(model.stages)} 个阶段、"
                f"{len(uparts)} 个均匀温度、{n_elem_parts} 条单元温度 → "
                f"均温 {'有' if uniform is not None else '无'}、{len(acc)} 个 (单元,类型)。")
    else:
        if model.uniform_temperature is not None:
            uniform = float(model.uniform_temperature)
        for t in model.element_temperatures:
            ids = _expand_temp_selector(t.elements)
            if ids is None:
                warns.append(
                    f"单元温度选择器 {t.elements!r} 非法或为 ALL，未导出")
                continue
            kind = str(t.kind).upper()
            dt = float(t.dT)
            if kind not in ("UNIFORM", "GRADIENT") or not math.isfinite(dt):
                warns.append(f"单元温度 kind={t.kind!r}/dT={t.dT!r} 非法，未导出")
                continue
            for eid in ids:
                add(eid, kind, dt)

    if model.temp_profiles or any(s.temp_profiles for s in model.stages):
        warns.append(
            "规范折线温度梯度 *TEMP_PROFILE / *STAGE_TEMP_PROFILE 未导出为 MCT "
            "*THERGRAD（多折线/规范剖面不能降为上下缘线性梯度）")

    etype_by_id = {t.id: t for t in model.etypes}
    elem_by_id = {e.id: e for e in model.elements}
    real_by_id = {r.id: r for r in model.reals}
    out: list[dict[str, Any]] = []
    for eid, kind in order:
        dt = acc[(eid, kind)]
        if dt == 0.0:
            continue
        elem = elem_by_id.get(eid)
        if elem is None:
            warns.append(f"单元温度引用了不存在的单元 {eid}，未导出")
            continue
        et = etype_by_id.get(elem.etype)
        if et is None:
            warns.append(f"单元 {eid} 缺少单元类型，温度未导出")
            continue
        if kind == "UNIFORM" and et.kind not in ("BEAM", "TRUSS", "CABLE"):
            warns.append(
                f"单元 {eid}（{et.kind}）不支持 MCT 均匀温度导出，未导出")
            continue
        if kind == "GRADIENT" and et.kind != "BEAM":
            warns.append(
                f"单元 {eid}（{et.kind}）不是 BEAM，梯度温度 *THERGRAD 未导出")
            continue
        h = 0.0
        if kind == "GRADIENT":
            real = real_by_id.get(et.real)
            h = float(elem.h) if elem.h > 0.0 else (
                float(real.H) if real is not None else 0.0)
        out.append({"elem": eid, "kind": kind, "dT": dt, "h": h})
    return uniform, out, warns


def _collect_stages(model: ModelSpec3D) -> list[dict[str, Any]]:
    """把施工阶段原样整理为 canonical ``stages``，供 MCT ``*STAGE`` 回写使用。

    字段保持内部单位（N、m、rad、N/m）与阶段增量语义，不做合并；同时记录
    本程序或 MCT 线性非时变子集不能表达的阶段特征，由目标格式决定显式
    回退或告警，避免静默降阶。
    """
    out: list[dict[str, Any]] = []
    for s in model.stages:
        out.append({
            "id": int(s.id),
            "activate": [int(e) for e in s.activate],
            "deactivate": [int(e) for e in s.deactivate],
            "loads": [
                {"node": int(ld.node), "dof": int(ld.dof),
                 "value": float(ld.value)}
                for ld in s.loads
            ],
            "elem_loads": [
                {"elems": [int(e) for e in el.elems],
                 "dir": str(el.dir).strip().upper(),
                 "q1": float(el.q1), "q2": float(el.q2)}
                for el in s.elem_loads
            ],
            "removed_boundaries": [
                {"node": int(b.node),
                 "dofs": [int(b.dofs[0]), int(b.dofs[1])],
                 "value": float(b.value)}
                for b in s.removed_boundaries
            ],
            "added_boundaries": [
                {"node": int(b.node),
                 "dofs": [int(b.dofs[0]), int(b.dofs[1])],
                 "value": float(b.value)}
                for b in s.added_boundaries
            ],
            "has_unloads": bool(s.unloads),
            "has_gravity": s.gravity is not None or bool(s.self_weights),
            "has_temperature": (
                s.uniform_temperature is not None
                or bool(s.element_temperatures)
                or bool(s.temp_profiles)
            ),
            "has_prestress": (
                bool(s.prestress) or bool(s.tensions) or bool(s.unstrained)
                or bool(s.prestress_release) or bool(s.prestress_reactivate)
            ),
            "has_time": (
                float(s.creep_dphi or 0.0) != 0.0
                or float(s.time or 0.0) != 0.0
                or bool(s.ce_constants)
            ),
        })
    return out


def _ce_terms_map(ce: Any) -> dict[tuple[int, int], float]:
    """CE 项合并为 ``{(node, dof): coef}``（忽略数值零项）。"""
    out: dict[tuple[int, int], float] = {}
    for t in getattr(ce, "terms", ()) or ():
        if hasattr(t, "node"):
            node, dof, coef = int(t.node), int(t.dof), float(t.coef)
        else:
            node, dof, coef = int(t[0]), int(t[1]), float(t[2])
        out[(node, dof)] = out.get((node, dof), 0.0) + coef
    return {k: v for k, v in out.items() if abs(v) > 1e-15}


def _ce_matches(expected: Any, actual: Any, tol: float = 1e-12) -> bool:
    """按项集合与系数比较两条 CE（忽略编号与项顺序）。"""
    if abs(float(expected.constant) - float(actual.constant)) > tol:
        return False
    a, b = _ce_terms_map(expected), _ce_terms_map(actual)
    if set(a) != set(b):
        return False
    for k, va in a.items():
        vb = b[k]
        if abs(va - vb) > max(tol, tol * max(abs(va), abs(vb))):
            return False
    return True


def _collect_rigid_links(model: ModelSpec3D
                         ) -> tuple[list[dict[str, Any]], int, list[str]]:
    """从带 MCT ``*RIGIDLINK`` 来源元数据的 CE 复原主从刚接定义。

    返回 ``(rigid_links, represented_ce_count, warnings)``。只接受导入时由
    ``_parse_rigidlinks`` 明确标记的 CE；导出前用当前节点坐标重算并逐条比对
    CE，若用户改过坐标或 CE 导致不一致则拒绝回写并告警。刚域/一般 CE 没有
    该来源标记，不会被误判成 *RIGIDLINK。
    """
    from midas_link_transfer import rigid_link_equations

    coords = {int(n.id): (float(n.x), float(n.y), float(n.z))
              for n in model.nodes}
    groups: dict[Any, list[Any]] = {}
    order: list[Any] = []
    for ce in model.ces:
        meta = getattr(ce, "source", None)
        if not isinstance(meta, dict) or meta.get("kind") != "mct_rigidlink":
            continue
        key = meta.get("row")
        if key is None:
            continue
        if key not in groups:
            groups[key] = []
            order.append(key)
        groups[key].append(ce)

    out: list[dict[str, Any]] = []
    represented = 0
    warns: list[str] = []
    for key in order:
        ces = groups[key]
        metas = [getattr(c, "source", None) for c in ces]
        first = metas[0]
        if any(m != first for m in metas[1:]):
            warns.append(
                f"Midas *RIGIDLINK 行 #{key} 的 *CE 来源元数据不一致，未回写")
            continue
        try:
            master = int(first["master"])
            dof = str(first["dof"]).strip()
            slaves = [int(s) for s in first["slaves"]]
            group = str(first.get("group") or "")
            if (len(dof) != 6 or any(ch not in "01" for ch in dof)
                    or "1" not in dof):
                raise ValueError(f"DOF={dof!r} 非法")
            if not slaves or len(set(slaves)) != len(slaves) or master in slaves:
                raise ValueError("主从节点非法")
            expected = rigid_link_equations(
                master, slaves, dof, node_coords=coords, next_ce_id=1,
                label=f"*RIGIDLINK #{key}")
        except (KeyError, TypeError, ValueError) as exc:
            warns.append(
                f"Midas *RIGIDLINK 行 #{key} 元数据/节点坐标无法复原（{exc}），未回写")
            continue
        if len(expected) != len(ces):
            warns.append(
                f"Midas *RIGIDLINK 行 #{key} 应有 {len(expected)} 条 *CE，"
                f"当前 {len(ces)} 条不一致，未回写")
            continue
        used = [False] * len(ces)
        matched = True
        for exp in expected:
            hit = False
            for i, ce in enumerate(ces):
                if not used[i] and _ce_matches(exp, ce):
                    used[i] = True
                    hit = True
                    break
            if not hit:
                matched = False
                break
        if not matched:
            warns.append(
                f"Midas *RIGIDLINK 行 #{key} 与当前 *CE/节点坐标不一致，"
                "未回写 *RIGIDLINK")
            continue
        out.append({"master": master, "dof": dof,
                    "slaves": slaves, "group": group})
        represented += len(ces)
    return out, represented, warns


def _ce_sets_match(expected: list[Any], actual: list[Any],
                   tol: float = 1e-10) -> bool:
    """按项集合/系数/常量做 CE 多重集比对（不看编号/顺序）。"""
    if len(expected) != len(actual):
        return False
    used = [False] * len(actual)
    for exp in expected:
        for i, ce in enumerate(actual):
            if not used[i] and _ce_matches(exp, ce, tol):
                used[i] = True
                break
        else:
            return False
    return True


def _collect_offsets(model: ModelSpec3D
                     ) -> tuple[list[dict[str, Any]], int, list[str]]:
    """从带 MCT ``*OFFSET`` 来源元数据的单元/CE 复原梁端刚域定义。

    返回 ``(beam_offsets, represented_ce_count, warnings)``。仅处理导入时显式
    标记的刚域单元；导出前校验当前单元端点、偏移节点坐标、CE 项及外部引用。
    若用户改过几何/CE、或偏移节点仍被其他单元/荷载/边界/CE 使用，则拒绝回写，
    由 MCT 保留当前模型并告警，不静默改力学模型。
    """
    from types import SimpleNamespace
    from midas_link_transfer import beam_offset_to_fem

    node_by_id = {int(n.id): n for n in model.nodes}
    elem_by_id = {int(e.id): e for e in model.elements}
    kind_by_et = {int(t.id): str(t.kind).upper() for t in model.etypes}

    candidates: dict[int, tuple[Any, dict[str, Any]]] = {}
    for e in model.elements:
        meta = getattr(e, "source", None)
        if isinstance(meta, dict) and meta.get("kind") == "mct_offset":
            candidates[int(e.id)] = (e, meta)
    if not candidates:
        return [], 0, []

    ce_groups: dict[int, list[Any]] = {}
    for ce in model.ces:
        meta = getattr(ce, "source", None)
        if not isinstance(meta, dict) or meta.get("kind") != "mct_offset":
            continue
        try:
            eid = int(meta.get("elem"))
        except (TypeError, ValueError):
            continue
        ce_groups.setdefault(eid, []).append(ce)

    def _vec3_ok(vals: Any) -> list[float] | None:
        try:
            out = [float(v) for v in vals]
        except (TypeError, ValueError):
            return None
        return out if len(out) == 3 and all(math.isfinite(v) for v in out) else None

    def _node_xyz(node: Any) -> tuple[float, float, float]:
        return (float(node.x), float(node.y), float(node.z))

    accepted: dict[int, dict[str, Any]] = {}
    represented = 0
    warns: list[str] = []
    for eid, (elem, meta) in candidates.items():
        try:
            orig_n1 = int(meta["orig_n1"])
            orig_n2 = int(meta["orig_n2"])
            raw_off1 = meta.get("offset_n1")
            raw_off2 = meta.get("offset_n2")
            off_n1 = int(raw_off1) if raw_off1 is not None else None
            off_n2 = int(raw_off2) if raw_off2 is not None else None
            vi = _vec3_ok(meta["vi"])
            vj = _vec3_ok(meta["vj"])
            typ = str(meta["type"]).strip().upper()
            group = str(meta.get("group") or "").strip()
            di, dj = meta.get("di"), meta.get("dj")
        except (KeyError, TypeError, ValueError):
            warns.append(f"Midas *OFFSET 单元 {eid} 来源元数据格式非法，未回写")
            continue
        if vi is None or vj is None or typ not in ("GLOBAL", "ELEMENT", "LOCAL"):
            warns.append(f"Midas *OFFSET 单元 {eid} 偏移向量/类型非法，未回写")
            continue
        if kind_by_et.get(int(elem.etype)) != "BEAM":
            warns.append(f"Midas *OFFSET 单元 {eid} 已不是 BEAM，未回写")
            continue
        nz_i = math.sqrt(sum(v * v for v in vi)) > 1e-12
        nz_j = math.sqrt(sum(v * v for v in vj)) > 1e-12
        if nz_i != (off_n1 is not None) or nz_j != (off_n2 is not None):
            warns.append(f"Midas *OFFSET 单元 {eid} 偏移端点标记与向量不一致，未回写")
            continue
        if not nz_i and not nz_j:
            continue
        cur_n1 = off_n1 if off_n1 is not None else orig_n1
        cur_n2 = off_n2 if off_n2 is not None else orig_n2
        if int(elem.n1) != cur_n1 or int(elem.n2) != cur_n2:
            warns.append(f"Midas *OFFSET 单元 {eid} 当前端点已被改动，未回写")
            continue
        if (orig_n1 not in node_by_id or orig_n2 not in node_by_id
                or cur_n1 not in node_by_id or cur_n2 not in node_by_id
                or orig_n1 == orig_n2):
            warns.append(f"Midas *OFFSET 单元 {eid} 原始/偏移节点缺失或重合，未回写")
            continue
        if (off_n1 is not None and off_n1 in (orig_n1, orig_n2)) or (
                off_n2 is not None and off_n2 in (orig_n1, orig_n2)):
            warns.append(f"Midas *OFFSET 单元 {eid} 偏移节点与原始节点重合，未回写")
            continue
        a, b = node_by_id[orig_n1], node_by_id[orig_n2]
        ax, ay, az = _node_xyz(a)
        bx, by, bz = _node_xyz(b)
        if off_n1 is not None:
            sx, sy, sz = _node_xyz(node_by_id[off_n1])
            if not (abs(sx - (ax + vi[0])) <= 1e-9
                    and abs(sy - (ay + vi[1])) <= 1e-9
                    and abs(sz - (az + vi[2])) <= 1e-9):
                warns.append(f"Midas *OFFSET 单元 {eid} i 端偏移节点坐标不一致，未回写")
                continue
        if off_n2 is not None:
            sx, sy, sz = _node_xyz(node_by_id[off_n2])
            if not (abs(sx - (bx + vj[0])) <= 1e-9
                    and abs(sy - (by + vj[1])) <= 1e-9
                    and abs(sz - (bz + vj[2])) <= 1e-9):
                warns.append(f"Midas *OFFSET 单元 {eid} j 端偏移节点坐标不一致，未回写")
                continue
        if typ in ("ELEMENT", "LOCAL"):
            try:
                di_f, dj_f = float(di), float(dj)
            except (TypeError, ValueError):
                warns.append(f"Midas *OFFSET 单元 {eid} 标量偏移缺失，未回写")
                continue
            if (not math.isfinite(di_f) or not math.isfinite(dj_f)
                    or di_f < 0.0 or dj_f < 0.0):
                warns.append(f"Midas *OFFSET 单元 {eid} 标量偏移非法，未回写")
                continue
            dv = (bx - ax, by - ay, bz - az)
            l0 = math.sqrt(sum(v * v for v in dv))
            if l0 <= 1e-12:
                warns.append(f"Midas *OFFSET 单元 {eid} 原始梁长为 0，未回写")
                continue
            ex_vi = tuple(dv[k] / l0 * di_f for k in range(3))
            ex_vj = tuple(-dv[k] / l0 * dj_f for k in range(3))
            if not (all(abs(vi[k] - ex_vi[k]) <= 1e-9 for k in range(3))
                    and all(abs(vj[k] - ex_vj[k]) <= 1e-9 for k in range(3))):
                warns.append(f"Midas *OFFSET 单元 {eid} 标量/向量偏移不一致，未回写")
                continue
        group_ces = ce_groups.get(eid, [])
        node_map = {eid: ((orig_n1, off_n1), (orig_n2, off_n2))}
        try:
            expected = list(beam_offset_to_fem(
                [SimpleNamespace(elem=eid, i=vi, j=vj)],
                node_map=node_map, next_ce_id=1).constraints)
        except ValueError as exc:
            warns.append(f"Midas *OFFSET 单元 {eid} 刚域 CE 无法复原（{exc}），未回写")
            continue
        if not _ce_sets_match(expected, group_ces):
            warns.append(
                f"Midas *OFFSET 单元 {eid} 的 *CE 与当前偏移/节点坐标不一致，未回写")
            continue

        slave_nodes = {n for n in (off_n1, off_n2) if n is not None}
        conflict = False
        for other in model.elements:
            if int(other.id) == eid:
                continue
            if str(getattr(other, "role", "")) == "dof_placeholder":
                continue
            if int(other.n1) in slave_nodes or int(other.n2) in slave_nodes:
                conflict = True
                break
        if not conflict:
            conflict = any(int(b.node) in slave_nodes for b in model.boundaries)
        if not conflict:
            conflict = any(int(ld.node) in slave_nodes for ld in model.loads)
        if not conflict:
            for st in model.stages:
                if any(int(ld.node) in slave_nodes for ld in st.loads) or any(
                        int(b.node) in slave_nodes
                        for b in list(st.removed_boundaries) + list(st.added_boundaries)):
                    conflict = True
                    break
        if not conflict:
            own_ids = {id(ce) for ce in group_ces}
            for ce in model.ces:
                if id(ce) in own_ids:
                    continue
                if any(node in slave_nodes for node, _d in _ce_terms_map(ce)):
                    conflict = True
                    break
        if conflict:
            warns.append(
                f"Midas *OFFSET 单元 {eid} 的偏移节点仍被其他单元/荷载/边界/CE 引用，未回写")
            continue
        accepted[eid] = {
            "elem": eid, "type": typ, "group": group,
            "orig_n1": orig_n1, "orig_n2": orig_n2,
            "offset_n1": off_n1, "offset_n2": off_n2,
            "vi": vi, "vj": vj, "di": di, "dj": dj,
        }
        represented += len(group_ces)

    out = [accepted[int(e.id)] for e in model.elements
           if int(e.id) in accepted]
    return out, represented, warns


def _spring_sets_match(expected: list[tuple[int, int, int, float]],
                       actual: list[tuple[int, int, int, float]],
                       tol: float = 1e-10) -> bool:
    if len(expected) != len(actual):
        return False
    used = [False] * len(actual)
    for n1, n2, edof, k in expected:
        for i, (a1, a2, adof, ak) in enumerate(actual):
            if (not used[i] and a1 == n1 and a2 == n2 and adof == edof
                    and abs(ak - k) <= max(tol, tol * max(abs(ak), abs(k)))):
                used[i] = True
                break
        else:
            return False
    return True


def _collect_elastic_links(
    model: ModelSpec3D,
) -> tuple[list[dict[str, Any]], list[dict[str, Any]], int, list[str]]:
    """复原 MCT ``*ELASTICLINK`` GEN/RIGID/TENS/COMP 并汇总普通 SPRING。

    返回 ``(mct_links, untagged_links, represented_ce_count, warnings)``。
    只有带 ``mct_elasticlink`` 来源的 SPRING/CE 且与元数据逐自由度重算一致时，
    才保留原行类型、R_SD、刚度、iLINK、DR 与组名；任意改动/删减则退回普通 GEN
    汇总并告警，不误写 RIGID 或丢语义。
    """
    from types import SimpleNamespace

    etype_by_id = {int(t.id): str(t.kind).upper() for t in model.etypes}
    node_ids = {int(n.id) for n in model.nodes}
    spring_rows: dict[int, list[Any]] = {}
    ce_rows: dict[int, list[Any]] = {}
    row_order: list[int] = []
    for e in model.elements:
        meta = getattr(e, "source", None)
        if not isinstance(meta, dict) or meta.get("kind") != "mct_elasticlink":
            continue
        key = meta.get("row")
        if not isinstance(key, int) or isinstance(key, bool):
            continue
        spring_rows.setdefault(key, []).append(e)
        if key not in row_order:
            row_order.append(key)
    for ce in model.ces:
        meta = getattr(ce, "source", None)
        if not isinstance(meta, dict) or meta.get("kind") != "mct_elasticlink":
            continue
        key = meta.get("row")
        if not isinstance(key, int) or isinstance(key, bool):
            continue
        ce_rows.setdefault(key, []).append(ce)
        if key not in row_order:
            row_order.append(key)

    out: list[dict[str, Any]] = []
    covered_springs: set[int] = set()
    represented = 0
    warns: list[str] = []
    for key in row_order:
        s_objs = spring_rows.get(key, [])
        c_objs = ce_rows.get(key, [])
        metas = [getattr(x, "source", None) for x in s_objs + c_objs]
        if not metas:
            continue
        first = metas[0]
        if any(m != first for m in metas[1:]):
            warns.append(
                f"Midas *ELASTICLINK 行 #{key} 的 SPRING/*CE 来源元数据不一致，未按原行回写")
            continue
        try:
            ni, nj = int(first["node_i"]), int(first["node_j"])
            kind = str(first["link"]).strip().upper()
            rigid = [bool(x) for x in first["rigid"]]
            stiffness = [float(x) for x in first["stiffness"]]
            raw_id = first.get("link_id")
            link_id = None if raw_id is None else int(raw_id)
            dry = float(first.get("dry") or 0.0)
            drz = float(first.get("drz") or 0.0)
            group = str(first.get("group") or "").strip()
            angle = float(first.get("angle") or 0.0)
            bshear = bool(first.get("bSHEAR") or False)
        except (KeyError, TypeError, ValueError):
            warns.append(f"Midas *ELASTICLINK 行 #{key} 来源元数据格式非法，未按原行回写")
            continue
        if (ni <= 0 or nj <= 0 or ni == nj or ni not in node_ids or nj not in node_ids
                or kind not in ("GEN", "RIGID")
                or len(rigid) != 6 or len(stiffness) != 6
                or not all(math.isfinite(v) and v >= 0.0 for v in stiffness)
                or any(not math.isfinite(v) for v in (dry, drz, angle))
                or abs(angle) > 1e-12 or bshear
                or any(ch in group for ch in ",\r\n")):
            warns.append(f"Midas *ELASTICLINK 行 #{key} 元数据/节点/刚度非法，未按原行回写")
            continue
        if kind == "RIGID" and (not all(rigid) or any(v > 1e-12 for v in stiffness)):
            warns.append(f"Midas *ELASTICLINK 行 #{key} RIGID 却不满足全刚零刚度，未按原行回写")
            continue
        if any(rigid[i] and stiffness[i] > 1e-12 for i in range(6)):
            warns.append(f"Midas *ELASTICLINK 行 #{key} 同自由度刚性与刚度冲突，未按原行回写")
            continue

        expected_springs: list[tuple[int, int, int, float]] = []
        expected_ces: list[Any] = []
        for i in range(6):
            if stiffness[i] > 1e-12:
                expected_springs.append((ni, nj, i + 1, stiffness[i]))
            elif rigid[i]:
                expected_ces.append(SimpleNamespace(
                    constant=0.0,
                    terms=((ni, i + 1, 1.0), (nj, i + 1, -1.0))))
        actual_springs: list[tuple[int, int, int, float]] = []
        bad_spring = False
        for e in s_objs:
            if etype_by_id.get(int(e.etype)) != "SPRING":
                bad_spring = True
                break
            actual_springs.append((int(e.n1), int(e.n2), int(e.edof), float(e.spring_k)))
        if (bad_spring or not _spring_sets_match(expected_springs, actual_springs)
                or not _ce_sets_match(expected_ces, c_objs)):
            warns.append(
                f"Midas *ELASTICLINK 行 #{key} 的 SPRING/*CE 与元数据不一致，未按原行回写")
            continue
        out.append({
            "row": key, "link_id": link_id, "node_i": ni, "node_j": nj,
            "link": kind, "rigid": rigid, "stiffness": stiffness,
            "dry": dry, "drz": drz, "group": group,
        })
        represented += len(c_objs)
        covered_springs.update(int(e.id) for e in s_objs)

    # TENS/COMP 没有实体 SPRING/CE 落点，来源定义只驻 ModelSpec3D 内存字段。
    # 校验元数据与当前节点仍一致后按原行回写；非法条目跳过并告警。
    from midas_tenscomp import normalize_tenscomp_meta

    used_rows = {int(x["row"]) for x in out
                 if isinstance(x.get("row"), int) and x["row"] > 0}
    next_row = max(used_rows, default=0) + 1
    raw_tc = list(getattr(model, "mct_tenscomp_links", []) or [])
    for idx, meta in enumerate(raw_tc, start=1):
        try:
            tc = normalize_tenscomp_meta(meta, node_ids=node_ids)
        except ValueError as exc:
            warns.append(
                f"Midas *ELASTICLINK TENS/COMP 条目 #{idx} 元数据非法，"
                f"未按原行回写：{exc}")
            continue
        row = int(tc["row"] or 0)
        if row <= 0 or row in used_rows:
            while next_row in used_rows:
                next_row += 1
            row = next_row
            next_row += 1
        used_rows.add(row)
        out.append({
            "row": row, "link_id": tc["link_id"],
            "node_i": tc["node_i"], "node_j": tc["node_j"],
            "link": tc["link"], "rigid": list(tc["rigid"]),
            "stiffness": list(tc["stiffness"]), "dry": 0.0, "drz": 0.0,
            "group": tc["group"],
        })
    out.sort(key=lambda r: int(r.get("row") or 0))

    spring_by_pair: dict[tuple[int, int], list[float]] = {}
    for e in model.elements:
        if etype_by_id.get(int(e.etype)) != "SPRING":
            continue
        if int(e.id) in covered_springs:
            continue
        if str(getattr(e, "role", "")) == "dof_placeholder":
            continue
        n1, n2 = int(e.n1), int(e.n2)
        if n1 == n2 or n1 not in node_ids or n2 not in node_ids:
            continue
        dof = 2 if int(e.edof) == 0 else int(e.edof)
        if not 1 <= dof <= 6:
            continue
        k = float(e.spring_k)
        if not math.isfinite(k) or k <= 0.0:
            continue
        pair = (n1, n2) if n1 < n2 else (n2, n1)
        acc = spring_by_pair.setdefault(pair, [0.0] * 6)
        acc[dof - 1] += k
    untagged = [
        {"node_i": n1, "node_j": n2, "stiffness": [float(v) for v in vals]}
        for (n1, n2), vals in sorted(spring_by_pair.items())
        if any(v != 0.0 for v in vals)
    ]
    return out, untagged, represented, warns


def to_canonical(model: ModelSpec3D) -> tuple[dict[str, Any], list[str]]:
    """``ModelSpec3D`` → X20 canonical dict。

    返回 ``(canonical, warnings)``。warnings 是「导出成功但信息有损」的清单，
    调用方应当把它们显示给用户——静默丢信息比导出失败更难查。
    """
    warnings: list[str] = []

    etype_by_id = {t.id: t for t in model.etypes}
    continuous_etypes = [t for t in model.etypes
                         if t.kind in _CONTINUOUS_KINDS]
    continuous_type_ids = {t.id for t in continuous_etypes}
    missing_types = sorted({e.etype for e in model.elements
                            if e.etype not in etype_by_id})
    if missing_types:
        warnings.append(
            f"节点/单元引用了未定义的单元类型 {missing_types[:6]}，相关单元未导出")

    # ---- 材料：ν 由实常数的 G 反算（见 docstring 第 2 条）
    # G 挂在实常数上，实常数经单元类型挂到材料上：material → etype → real。
    reals_by_id = {r.id: r for r in model.reals}
    real_ids_by_mat: dict[int, list[int]] = {}
    for t in continuous_etypes:
        real_ids_by_mat.setdefault(t.mat, [])
        if t.real not in real_ids_by_mat[t.mat]:
            real_ids_by_mat[t.mat].append(t.real)

    materials_out: list[dict[str, Any]] = []
    for m in sorted(model.materials, key=lambda m: m.id):
        G = 0.0
        for rid in real_ids_by_mat.get(m.id, []):
            r = reals_by_id.get(rid)
            if r is not None and r.G > 0:
                G = r.G
                break
        nu, from_g = _poisson(m.E, G)
        # ν 只对梁的剪切刚度有意义。只用 TRUSS/CABLE 的材料（索、吊杆）即使
        # G 缺失也不影响导出结果的力学等价性——为它们保留同一条告警，只会让
        # 真正的告警被淹没。
        kinds_of_mat = {_KIND_MAP.get(t.kind, "BEAM3D")
                        for t in continuous_etypes if t.mat == m.id}
        if not from_g and "BEAM3D" in kinds_of_mat:
            warnings.append(
                f"材料 {m.id} 的 G 缺失或异常，泊松比按 0.3 导出——"
                f"导出模型的剪切刚度将与原模型不一致")
        alphas: list[float] = []
        for t in continuous_etypes:
            if t.mat != m.id:
                continue
            rc = reals_by_id.get(t.real)
            if rc is not None and rc.ALPHA > 0.0:
                alphas.append(float(rc.ALPHA))
        for e in model.elements:
            et = etype_by_id.get(e.etype)
            if (et is not None and et.mat == m.id
                    and et.kind in _CONTINUOUS_KINDS and e.alpha > 0.0):
                alphas.append(float(e.alpha))
        alpha = alphas[0] if alphas else 0.0
        if any(abs(a - alpha) > 1e-12 * max(1.0, abs(a)) for a in alphas):
            vals = "、".join(f"{v:.6g}" for v in sorted(set(alphas)))
            warnings.append(
                f"材料 {m.id} 关联多个热膨胀系数（{vals}），MCT/ANSYS/Abaqus "
                f"材料行只能写一个，取 {alpha:.6g} /℃")
        materials_out.append({
            "id": m.id,
            "name": f"MAT{m.id}",
            "elastic_modulus": m.E,
            "poisson_ratio": nu,
            "thermal_expansion": alpha,
            "density": m.dens,
        })

    # ---- 实常数：按「被哪种 kind 引用」归类
    # X20 的 fields 是按 kind 定义字段集的（BEAM3D 与 TRUSS3D 字段名根本不同），
    # 一份 rc 表达不了两种 kind。若同一 real 同时被梁与索引用，必须拆成两条并
    # 让各自的 etype 指向不同 id——否则索的 A=0.006 m² 会长到梁的 AREA 上。
    kinds_by_real: dict[int, set[str]] = {}
    for t in continuous_etypes:
        kinds_by_real.setdefault(t.real, set()).add(_KIND_MAP.get(t.kind, "BEAM3D"))

    discrete_real_ids = {t.real for t in model.etypes
                         if t.kind in _DISCRETE_KINDS}
    continuous_real_ids = {t.real for t in continuous_etypes}

    next_rc_id = max((r.id for r in model.reals), default=0) + 1
    rc_out: list[dict[str, Any]] = []
    #: (real_id, canonical_kind) → 实际使用的 rc id
    rc_id_by_key: dict[tuple[int, str], int] = {}

    for r in sorted(model.reals, key=lambda r: r.id):
        # 只被 MASS/SPRING 等离散单元引用的实常数不是截面，不能落成 SEC。
        if r.id in discrete_real_ids and r.id not in continuous_real_ids:
            continue
        kinds = sorted(kinds_by_real.get(r.id) or {"BEAM3D"})
        for idx, kind in enumerate(kinds):
            if kind == "BEAM3D":
                table = _REAL_FIELDS_BEAM
            else:
                table = _REAL_FIELDS_TRUSS
            fields = {k: float(getattr(r, attr)) for k, attr in table.items()}
            if kind == "BEAM3D":
                # TKZ/TKY 是 ANSYS BEAM4 的剪切变形常数（1.0 = 不计剪切变形）。
                # X20 原版拿 TKY 当截面高度 H 用，是错的；这里按 ANSYS 语义给 1.0。
                fields["TKZ"] = 1.0
                fields["TKY"] = 1.0
                fields["THETA"] = 0.0
                fields["SHEARZ"] = 0.0
                fields["SHEARY"] = 0.0
                fields["SPIN"] = 0.0
                if r.IW:
                    warnings.append(
                        f"实常数 {r.id} 的翘曲常数 IW={r.IW:g} 无法导出——"
                        f"BEAM4/B31 均为 6 自由度梁")
            # 单一 kind 时保留原 id（便于与 .dat 对照）；被多种 kind 共用时，
            # 第一种沿用原 id，其余另取新号——同一份 rc 不能同时是梁和索。
            if idx == 0:
                rid = r.id
            else:
                rid = next_rc_id
                next_rc_id += 1
            rc_id_by_key[(r.id, kind)] = rid
            rc_out.append({"id": rid, "kind": kind, "fields": fields})

    # ---- 单元类型
    et_out: list[dict[str, Any]] = []
    for t in sorted(continuous_etypes, key=lambda t: t.id):
        ck = _KIND_MAP[t.kind]
        et_out.append({
            "id": t.id,
            "kind": ck,
            "material_id": t.mat,
            "real_id": rc_id_by_key.get((t.real, ck), t.real),
        })

    # ---- 节点 / 单元
    nodes_out = [
        {"id": n.id, "x": n.x, "y": n.y, "z": n.z}
        for n in sorted(model.nodes, key=lambda n: n.id)
    ]
    elements_out = [
        {"id": e.id, "element_type_id": e.etype, "start_node": e.n1, "end_node": e.n2}
        for e in sorted(model.elements, key=lambda e: e.id)
        if e.etype in continuous_type_ids
    ]

    # ---- 离散单元：MASS→nodal_masses，SPRING→elastic_links（MCT 原生回写）
    # 旧实现把它们默认映射成 BEAM3D，导出后变成零长度 BEAM 并额外拆出假截面。
    node_ids = {int(n.id) for n in model.nodes}
    mass_by_node: dict[int, list[float]] = {}
    for e in sorted(model.elements, key=lambda x: x.id):
        t = etype_by_id.get(e.etype)
        if t is None or t.kind != "MASS":
            continue
        if str(getattr(e, "role", "")).strip().lower() == "dof_placeholder":
            continue
        mass = float(e.point_mass)
        if e.n1 != e.n2:
            warnings.append(
                f"MASS 单元 {e.id} 两端节点不同（{e.n1}/{e.n2}），未导出")
            continue
        if int(e.n1) not in node_ids:
            warnings.append(f"MASS 单元 {e.id} 引用了不存在的节点 {e.n1}，未导出")
            continue
        if not math.isfinite(mass) or mass <= 0.0:
            warnings.append(
                f"MASS 单元 {e.id} 的质量 {e.point_mass:g} 非正/非有限，未导出")
            continue
        if e.edof < 0 or e.edof > 6:
            warnings.append(f"MASS 单元 {e.id} 的 edof={e.edof} 越界，未导出")
            continue
        vals = mass_by_node.setdefault(int(e.n1), [0.0] * 6)
        if e.edof == 0:
            # 与内核一致：MASS 默认质量作用在三个平动自由度。
            for k in range(3):
                vals[k] += mass
        else:
            vals[e.edof - 1] += mass
    nodal_masses = [
        {"node_id": nid, "mX": vals[0], "mY": vals[1], "mZ": vals[2],
         "rmX": vals[3], "rmY": vals[4], "rmZ": vals[5]}
        for nid, vals in sorted(mass_by_node.items())
        if any(v != 0.0 for v in vals)
    ]

    spring_by_pair: dict[tuple[int, int], list[float]] = {}
    unsupported_discrete: dict[str, int] = {}
    for e in sorted(model.elements, key=lambda x: x.id):
        t = etype_by_id.get(e.etype)
        if t is None:
            continue
        if t.kind in ("DAMP", "INERTER"):
            unsupported_discrete[t.kind] = unsupported_discrete.get(t.kind, 0) + 1
            continue
        if t.kind != "SPRING":
            continue
        n1, n2 = int(e.n1), int(e.n2)
        if n1 == n2 or n1 not in node_ids or n2 not in node_ids:
            warnings.append(
                f"SPRING 单元 {e.id} 的节点 {n1}/{n2} 非法，未导出")
            continue
        dof = 2 if e.edof == 0 else int(e.edof)   # 内核默认：SPRING 作用 UY
        if not 1 <= dof <= 6:
            warnings.append(f"SPRING 单元 {e.id} 的 edof={e.edof} 越界，未导出")
            continue
        k = float(e.spring_k)
        if not math.isfinite(k) or k <= 0.0:
            warnings.append(
                f"SPRING 单元 {e.id} 的刚度 {e.spring_k:g} 非正/非有限，未导出")
            continue
        pair = (n1, n2) if n1 < n2 else (n2, n1)
        vals = spring_by_pair.setdefault(pair, [0.0] * 6)
        vals[dof - 1] += k
    elastic_links = [
        {"node_i": n1, "node_j": n2, "stiffness": [float(v) for v in vals]}
        for (n1, n2), vals in sorted(spring_by_pair.items())
        if any(v != 0.0 for v in vals)
    ]
    if unsupported_discrete:
        detail = "、".join(f"{k}×{v}" for k, v in sorted(unsupported_discrete.items()))
        warnings.append(
            f"模型含 {detail} 离散单元（DAMP/INERTER）：MCT/ANSYS/Abaqus 导出器"
            "当前只支持 MASS/SPRING，这些单元未导出")
    rigid_links_out, rigid_ce_count, rigid_warns = _collect_rigid_links(model)
    warnings.extend(rigid_warns)
    beam_offsets_out, offset_ce_count, offset_warns = _collect_offsets(model)
    warnings.extend(offset_warns)
    mct_elnk_out, elnk_untagged, elnk_ce_count, elnk_warns = _collect_elastic_links(model)
    warnings.extend(elnk_warns)
    remaining_ces = (len(model.ces) - rigid_ce_count - offset_ce_count
                     - elnk_ce_count)
    if remaining_ces > 0:
        warnings.append(
            f"模型含 {remaining_ces} 条无法映射为 Midas *RIGIDLINK 的约束方程 *CE"
            "（刚域/一般 CE 等），MCT/ANSYS/Abaqus 导出不还原；导出模型不含这些约束")
    if beam_offsets_out:
        warnings.append(
            f"模型含 {len(beam_offsets_out)} 个 Midas *OFFSET 梁端刚域："
            "MCT 还原原始节点/单元并写 *OFFSET；ANSYS/Abaqus 不生成刚域刚臂")
    rigid_elnk = [r for r in mct_elnk_out
                  if r["link"] == "RIGID" or any(r["rigid"])]
    if rigid_elnk:
        warnings.append(
            f"模型含 {len(rigid_elnk)} 条含刚性自由度的 Midas *ELASTICLINK："
            "MCT 按原类型/R_SD 写 *ELASTICLINK；ANSYS/Abaqus 不生成这些刚接")

    # ---- 边界条件：ModelSpec3D 用闭区间 [a, b]，canonical 用自由度名列表
    bc_out: list[dict[str, Any]] = []
    spring_out: list[dict[str, Any]] = []
    for b in model.boundaries:
        a, c = b.dofs
        dofs = [_DOF_NAMES[d - 1] for d in range(a, c + 1) if 1 <= d <= 6]
        if b.k > 0:
            if abs(b.value) > 1e-12:
                warnings.append(
                    f"节点 {b.node} 的弹性支承 k={b.k:g} 带非零基准位移 "
                    f"{b.value:g}，Midas *SPRING/ANSYS/Abaqus 均不能等价表达，"
                    "未导出该支承")
                continue
            spring_out.append({
                "id": len(spring_out) + 1,
                "node_id": int(b.node),
                "dofs": [d for d in range(a, c + 1) if 1 <= d <= 6],
                "stiffness": float(b.k),
            })
        elif b.k == 0:
            bc_out.append({"id": len(bc_out) + 1, "node_id": b.node,
                           "dofs": dofs, "value": b.value})
        else:
            warnings.append(
                f"节点 {b.node} 的弹性支承 k={b.k:g} 非法（负刚度），"
                "未导出")

    releases_out = [
        {"elem": int(r.elem), "end": r.end_code,
         "types": [str(t).upper() for t in r.types]}
        for r in model.releases
    ]

    # ---- 荷载：单工况节点力（阶段荷载求和，见 _collect_loads）
    node_loads, w_load = _collect_loads(model)
    elem_loads, w_elem_load = _collect_element_loads(model)
    uniform_temp, elem_temps, w_temp = _collect_temperatures(model)
    warnings += w_load + w_elem_load + w_temp
    cloads = [{"id": i, "node_id": n, "dof": d, "value": v}
              for i, (n, d, v) in enumerate(node_loads, start=1)]

    tendons_out: list[dict[str, Any]] = []
    for t in sorted(model.tendons,
                    key=lambda x: (int(x.stage), int(x.ordinal), str(x.id))):
        tendons_out.append({
            "id": str(t.id), "label": str(t.label),
            "profile": str(t.profile),
            "x0": float(t.x0), "x1": float(t.x1), "y": float(t.y),
            "z0": float(t.z0), "z1": float(t.z1), "sag": float(t.sag),
            "points": [{"x": float(p.x), "y": float(p.y), "z": float(p.z)}
                       for p in t.points],
            "elems": [int(v) for v in t.elems],
            "stage": int(t.stage), "ordinal": int(t.ordinal),
            "P": float(t.P), "Ap": float(t.Ap), "fpk": float(t.fpk),
            "Ep": float(t.Ep), "loss": float(t.loss),
            "loss_ref": int(t.loss_ref),
        })
    prestress_out: list[dict[str, Any]] = []
    lifecycle_stage_ids: list[int] = []
    for s in model.stages:
        if s.prestress_release or s.prestress_reactivate:
            lifecycle_stage_ids.append(int(s.id))
        for i, ps in enumerate(s.prestress, start=1):
            prestress_out.append({
                "stage": int(s.id), "ordinal": int(i),
                "elems": [int(v) for v in ps.elems],
                "P": float(ps.P), "e": float(ps.e), "s": float(ps.s),
                "profile": [float(v) for v in ps.profile],
                "loss": float(ps.loss), "loss_ref": int(ps.loss_ref),
                "Ap": float(ps.Ap), "fpk": float(ps.fpk),
            })
    prestress_context = {
        "stage_count": len(model.stages),
        "lifecycle_stage_ids": lifecycle_stage_ids,
    }
    stages_out = _collect_stages(model)

    canonical = {
        "bridge": {"name": model.title, "type": "BEAM3D"},
        "materials": materials_out,
        "element_types": et_out,
        "real_constants": rc_out,
        "nodes": nodes_out,
        "elements": elements_out,
        "boundary_conditions": bc_out,
        "spring_boundaries": spring_out,
        "rigid_links": rigid_links_out,
        "beam_offsets": beam_offsets_out,
        "mct_elastic_links": mct_elnk_out,
        "elastic_links_untagged": elnk_untagged,
        "releases": releases_out,
        "elastic_links": elastic_links,
        "nodal_masses": nodal_masses,
        "tendons": tendons_out,
        "prestress_context": prestress_context,
        "stages": stages_out,
        "loads": {
            "gravity": None,
            "cloads": cloads,
            "element_loads": elem_loads,
            "prestress": prestress_out,
            "uniform_temperature": uniform_temp,
            "element_temperatures": elem_temps,
            "self_weight": False,
        },
    }

    has_temp = uniform_temp is not None or bool(elem_temps)
    has_prestress = bool(prestress_out)
    settlement_dofs = sum(
        1 for bc in bc_out for _d in bc.get("dofs", [])
        if abs(float(bc.get("value") or 0.0)) > 0.0)
    has_settlement = settlement_dofs > 0
    if (not cloads and not elem_loads and not has_temp and not has_prestress
            and not has_settlement):
        warnings.append(
            "模型没有任何节点力可选：导出的是纯结构（无荷载）。若原模型的恒载"
            "由自重施加，三种格式都不会带上它——本程序没有重力对象")
    elif (not cloads and not elem_loads and has_settlement
          and not has_temp and not has_prestress):
        warnings.append(
            f"模型只有 {settlement_dofs} 个自由度的支座强制位移：MCT 写入 "
            "*CONSTRAINT/*SPDISP；ANSYS/Abaqus 按 D/*Boundary 写出边界位移")
    elif not cloads and not elem_loads and has_temp:
        warnings.append(
            "模型只有温度荷载，没有节点力/单元分布荷载：MCT 写入 "
            "*SYSTEMPER/*ELTEMPER/*THERGRAD；ANSYS/Abaqus 温度导出不完整")
    elif not cloads and not elem_loads and has_prestress:
        warnings.append(
            "模型只有预应力钢束荷载，没有节点力/单元分布荷载或温度："
            "MCT 将按直线子集写 *TDN-*；ANSYS/Abaqus 当前不生成预应力钢束")
    elif not cloads:
        warnings.append(
            f"模型没有节点力、但有 {len(elem_loads)} 条单元分布荷载："
            "MCT 将写入 *BEAMLOAD；ANSYS/Abaqus 当前不生成分布单元荷载")
    if (has_settlement and (cloads or elem_loads or has_temp or has_prestress)):
        warnings.append(
            f"模型有 {settlement_dofs} 个自由度的支座强制位移：MCT 写入 "
            "*CONSTRAINT/*SPDISP；ANSYS/Abaqus 按 D/*Boundary 写出边界位移")
    return canonical, warnings


def _ensure_parent(path: str) -> None:
    parent = os.path.dirname(os.path.abspath(path))
    if parent:
        os.makedirs(parent, exist_ok=True)


# ---------------------------------------------------------------- ANSYS APDL
def write_ansys_file(model: dict[str, Any], path: str) -> None:
    """写 ANSYS Mechanical APDL 输入文件（仅建模，不求解）。

    与 X20 原版的差异：
      · 节点力 dof 映射补全为 FX/FY/FZ/MX/MY/MZ（原版 dof 3 → MZ，把竖向力写成了
        绕 Z 的弯矩）；
      · 删除原版尾部硬编码的 ``ACEL,0,10,0`` / ``ANTYPE,4`` / ``TIME`` / ``SOLVE``。
        那是调试残留：它会覆盖前面写好的重力，并用瞬态求解器解静力模型；
      · 等间距节点用 APDL 原生 ``FILL`` 压缩（与 .dat 的 *FILL 同源）。
    """
    from model_spec_3d import _compress_node_lines, Node3D  # 局部导入避免循环引用

    _ensure_parent(path)
    ansys_dof = {1: "FX", 2: "FY", 3: "FZ", 4: "MX", 5: "MY", 6: "MZ"}

    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write("FINISH\n/CLEAR,NOSTART\n/PREP7\n")
        f.write("! Generated by BridgeStudio / export_formats.py\n")
        f.write("! 仅生成模型；求解控制（重力、荷载步、求解器）请在 ANSYS 中自行设置。\n\n")

        f.write("! Materials (EX, PRXY, ALPX, DENS)\n")
        for m in model["materials"]:
            f.write(f"MP,EX,{m['id']},{_num(m['elastic_modulus'])}\n")
            f.write(f"MP,PRXY,{m['id']},{_num(m['poisson_ratio'])}\n")
            f.write(f"MP,ALPX,{m['id']},{_num(m['thermal_expansion'])}\n")
            f.write(f"MP,DENS,{m['id']},{_num(m['density'])}\n\n")

        f.write("! Element types\n")
        for et in model["element_types"]:
            f.write(f"ET,{et['id']},{ANSYS_ELEMENT_TYPES[et['kind']]}\n")
        f.write("\n")

        f.write("! Real constants\n")
        for rc in model["real_constants"]:
            v = rc["fields"]
            if rc["kind"] == "BEAM3D":
                f.write(f"R,{rc['id']}," + ",".join(
                    _num(v[k]) for k in ("AREA", "IZZ", "IYY", "TKZ", "TKY", "THETA")) + "\n")
                f.write("RMORE," + ",".join(
                    _num(v[k]) for k in ("ISTRN", "IXX", "SHEARZ", "SHEARY", "SPIN", "ADDMAS")) + "\n")
            else:
                f.write(f"R,{rc['id']},{_num(v['A_TRUSS'])},{_num(v['ISTRN'])}\n")
        f.write("\n")

        f.write("! Nodes\n")
        nodes = [Node3D(**n) for n in model["nodes"]]
        for line in _compress_node_lines(nodes):
            if line.startswith("*FILL"):
                # APDL 的 FILL：FILL, NODE1, NODE2, NFILL, NSTRT, NINC
                _, a, b = line.split()
                a, b = int(a), int(b)
                f.write(f"FILL,{a},{b},{b - a - 1},{a + 1},1\n")
            else:
                nid, x, y, z = line.split()
                f.write(f"N,{nid},{x},{y},{z}\n")
        f.write("\n")

        f.write("! Elements\n")
        et_by_id = {et["id"]: et for et in model["element_types"]}
        active = (None, None, None)
        for e in model["elements"]:
            et = et_by_id[e["element_type_id"]]
            cur = (et["id"], et["material_id"], et["real_id"])
            if cur != active:
                f.write(f"TYPE,{cur[0]}\nMAT,{cur[1]}\nREAL,{cur[2]}\n")
                active = cur
            f.write(f"EN,{e['id']},{e['start_node']},{e['end_node']}\n")

        if model["boundary_conditions"]:
            f.write("\n! Boundary conditions\n")
            for bc in model["boundary_conditions"]:
                for dof in bc["dofs"]:
                    f.write(f"D,{bc['node_id']},{dof},{_num(bc['value'])}\n")

        if model.get("spring_boundaries"):
            f.write(
                f"\n! WARNING: {len(model['spring_boundaries'])} elastic support "
                "group(s) not exported to APDL; use MCT *SPRING.\n")
        if model.get("rigid_links"):
            f.write(
                f"! WARNING: {len(model['rigid_links'])} Midas *RIGIDLINK rigid "
                "link(s) not exported to APDL; use MCT *RIGIDLINK.\n")
        if model.get("beam_offsets"):
            f.write(
                f"! WARNING: {len(model['beam_offsets'])} Midas *OFFSET beam "
                "offset(s) not exported to APDL; use MCT *OFFSET.\n")
        if model.get("releases"):
            f.write(
                f"! WARNING: {len(model['releases'])} beam release entry(ies) "
                "not exported to APDL; use MCT *FRAME-RLS.\n")
        if model.get("elastic_links"):
            f.write(
                f"! WARNING: {len(model['elastic_links'])} elastic link group(s) "
                "not exported to APDL; use MCT *ELASTICLINK GEN.\n")
        mct_elnk = model.get("mct_elastic_links") or []
        rigid_elnk_n = sum(
            1 for lk in mct_elnk
            if str(lk.get("link", "")).upper() == "RIGID"
            or any(bool(x) for x in lk.get("rigid") or []))
        if rigid_elnk_n:
            f.write(
                f"! WARNING: {rigid_elnk_n} Midas *ELASTICLINK rigid link(s) "
                "not exported to APDL; use MCT *ELASTICLINK.\n")
        nonlin_elnk_n = sum(
            1 for lk in mct_elnk
            if str(lk.get("link", "")).upper() in ("TENS", "COMP"))
        if nonlin_elnk_n:
            f.write(
                f"! WARNING: {nonlin_elnk_n} Midas *ELASTICLINK TENS/COMP "
                "nonlinear link(s) not exported to APDL; use MCT *ELASTICLINK.\n")
        if model.get("nodal_masses"):
            f.write(
                f"! WARNING: {len(model['nodal_masses'])} nodal mass entries "
                "not exported to APDL; use MCT *NODALMASS.\n")
        el_loads = model.get("loads", {}).get("element_loads") or []
        if el_loads:
            f.write(
                f"! WARNING: {len(el_loads)} distributed element load entries "
                "not exported to APDL; use MCT *BEAMLOAD.\n")
        lds = model.get("loads", {})
        if (lds.get("uniform_temperature") is not None
                or lds.get("element_temperatures")):
            f.write(
                "! WARNING: temperature loads not exported to APDL; use MCT "
                "*SYSTEMPER/*ELTEMPER/*THERGRAD.\n")

        cl = model["loads"]["cloads"]
        if cl:
            f.write("\n! Nodal loads\n")
            for ld in cl:
                f.write(f"F,{ld['node_id']},{ansys_dof.get(int(ld['dof']), 'FZ')},"
                        f"{_num(ld['value'])}\n")

        f.write("\nFINISH\n")


# ---------------------------------------------------------------- Abaqus
def write_abaqus_file(model: dict[str, Any], path: str) -> None:
    """写 Abaqus 输入文件（.inp）。

    与 X20 原版的差异：
      · 节点力 dof 3 映射为 3（U3），原版写成 6（UR3，绕 3 轴转角）；
      · BEAM3D 截面显式给方向向量 ``0., 0., -1.``（局部 1 轴指 -Z），并把
        I11/I22 修正为 IZZ/IYY——原版按「竖向/横向」语义给了 IYY/IZZ，
        在局部 1 轴指向 -Z 时正好对调；
      · 重力方向补足三分量。
    """
    _ensure_parent(path)
    et_by_id = {et["id"]: et for et in model["element_types"]}
    rc_by_id = {rc["id"]: rc for rc in model["real_constants"]}

    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write("*Heading\n")
        f.write("** Generated by BridgeStudio / export_formats.py\n")
        f.write("** Units: N, m, kg, Pa\n\n")

        f.write("** Materials\n")
        for m in model["materials"]:
            f.write(f"*Material, name=MAT{m['id']}\n")
            f.write("*Elastic\n")
            f.write(f"{_num(m['elastic_modulus'])}, {_num(m['poisson_ratio'])}\n")
            f.write("*Expansion\n{0}\n".format(_num(m["thermal_expansion"])))
            f.write("*Density\n{0}\n".format(_num(m["density"])))
        f.write("\n")

        f.write("*Part, name=Bridge\n")
        f.write("*Node\n")
        for n in model["nodes"]:
            f.write(f"{n['id']}, {_num(n['x'])}, {_num(n['y'])}, {_num(n['z'])}\n")

        for et in model["element_types"]:
            f.write(f"*Element, type={ABAQUS_ELEMENT_TYPES[et['kind']]}, elset=ET{et['id']}\n")
            for e in model["elements"]:
                if e["element_type_id"] == et["id"]:
                    f.write(f"{e['id']}, {e['start_node']}, {e['end_node']}\n")

        for et in model["element_types"]:
            rc = rc_by_id[et["real_id"]]
            if et["kind"] == "BEAM3D":
                v = rc["fields"]
                f.write(f"*Beam Section, elset=ET{et['id']}, "
                        f"material=MAT{et['material_id']}, section=GENERAL\n")
                f.write(f"{_num(v['AREA'])}, {_num(v['IZZ'])}, 0., "
                        f"{_num(v['IYY'])}, {_num(v['IXX'])}\n")
                f.write("0., 0., -1.\n")
            else:
                f.write(f"*Solid Section, elset=ET{et['id']}, "
                        f"material=MAT{et['material_id']}\n")
                f.write(f"{_num(rc['fields']['A_TRUSS'])}\n")
        f.write("*End Part\n\n")

        f.write("*Assembly, name=Assembly\n")
        f.write("*Instance, name=Bridge-1, part=Bridge\n*End Instance\n*End Assembly\n\n")

        if model["boundary_conditions"]:
            f.write("*Boundary\n")
            for bc in model["boundary_conditions"]:
                for dof in bc["dofs"]:
                    num = _DOF_NAMES.index(dof) + 1
                    f.write(f"{bc['node_id']}, {num}, {num}, {_num(bc['value'])}\n")

        if model.get("spring_boundaries"):
            f.write(
                f"** WARNING: {len(model['spring_boundaries'])} elastic support "
                "group(s) not exported to Abaqus; use MCT *SPRING.\n")
        if model.get("rigid_links"):
            f.write(
                f"** WARNING: {len(model['rigid_links'])} Midas *RIGIDLINK rigid "
                "link(s) not exported to Abaqus; use MCT *RIGIDLINK.\n")
        if model.get("beam_offsets"):
            f.write(
                f"** WARNING: {len(model['beam_offsets'])} Midas *OFFSET beam "
                "offset(s) not exported to Abaqus; use MCT *OFFSET.\n")
        if model.get("releases"):
            f.write(
                f"** WARNING: {len(model['releases'])} beam release entry(ies) "
                "not exported to Abaqus; use MCT *FRAME-RLS.\n")
        if model.get("elastic_links"):
            f.write(
                f"** WARNING: {len(model['elastic_links'])} elastic link group(s) "
                "not exported to Abaqus; use MCT *ELASTICLINK GEN.\n")
        mct_elnk = model.get("mct_elastic_links") or []
        rigid_elnk_n = sum(
            1 for lk in mct_elnk
            if str(lk.get("link", "")).upper() == "RIGID"
            or any(bool(x) for x in lk.get("rigid") or []))
        if rigid_elnk_n:
            f.write(
                f"** WARNING: {rigid_elnk_n} Midas *ELASTICLINK rigid link(s) "
                "not exported to Abaqus; use MCT *ELASTICLINK.\n")
        nonlin_elnk_n = sum(
            1 for lk in mct_elnk
            if str(lk.get("link", "")).upper() in ("TENS", "COMP"))
        if nonlin_elnk_n:
            f.write(
                f"** WARNING: {nonlin_elnk_n} Midas *ELASTICLINK TENS/COMP "
                "nonlinear link(s) not exported to Abaqus; use MCT *ELASTICLINK.\n")
        if model.get("nodal_masses"):
            f.write(
                f"** WARNING: {len(model['nodal_masses'])} nodal mass entries "
                "not exported to Abaqus; use MCT *NODALMASS.\n")
        el_loads = model.get("loads", {}).get("element_loads") or []
        if el_loads:
            f.write(
                f"** WARNING: {len(el_loads)} distributed element load entries "
                "not exported to Abaqus; use MCT *BEAMLOAD.\n")
        elem_temps = model.get("loads", {}).get("element_temperatures") or []
        if elem_temps:
            f.write(
                f"** WARNING: {len(elem_temps)} element temperature entries "
                "not exported to Abaqus; use MCT *ELTEMPER/*THERGRAD.\n")

        g = model["loads"].get("gravity")
        if g:
            mag = math.hypot(g["gx"], g["gy"])
            if mag > 0:
                # 全体单元的重力：canonical 模型没有 elset 汇总名，逐个 elset 写。
                f.write("*Dload\n")
                for et in model["element_types"]:
                    f.write(f"ET{et['id']}, GRAV, {_num(mag)}, "
                            f"{_num(g['gx'] / mag)}, {_num(g['gy'] / mag)}, 0.\n")

        cl = model["loads"]["cloads"]
        if cl:
            f.write("*Cload\n")
            for ld in cl:
                f.write(f"{ld['node_id']}, {int(ld['dof'])}, {_num(ld['value'])}\n")

        t = model["loads"].get("uniform_temperature")
        if t is not None:
            f.write("*Temperature\n")
            for n in model["nodes"]:
                f.write(f"{n['id']}, {_num(t)}\n")


# ---------------------------------------------------------------- MIDAS Civil
def write_midas_file(model: dict[str, Any], path: str) -> None:
    """写 MIDAS Civil MCT 命令文件。

    实现搬到 ``mct_io.write_mct_from_canonical``：MCT 的格式细节（材料行
    15 字段、截面四行块、``*STLDCASE``/``*USE-STLD`` 工况、``*CONLOAD`` 的
    六分量）比 ANSYS/Abaqus 琐碎得多，放在一起会让本文件的主线（"三种格式
    共用一份 canonical 映射"）被淹没。这里只留签名，保证 X20 的调用方式不变。

    MIDAS 的截面命名（Iyy 绕 y 轴）与 FEM-Eigen 同义，故 IY→iyy、IZ→izz 直接
    同名搬用；这一点与 ANSYS 相反，不要混用两套对应关系。
    """
    from mct_io import write_mct_from_canonical       # 局部导入：避免环引用

    write_mct_from_canonical(model, path)


def export_all(model: ModelSpec3D, out_dir: str, stem: str = "model") -> dict[str, Any]:
    """一次导出三种格式，返回 {格式: 路径} 与 warnings。

    MCT 走 ``mct_io.write_mct`` 而不是 ``write_midas_file``：前者会额外告警
    「车道荷载带不走」「成桥态工况带不走」——这些是 MCT 特有的丢失项，其他
    两种格式也有，但只有 MCT 的写入器知道该怎么说。
    """
    from mct_io import write_mct                   # 局部导入：避免环引用

    canonical, warnings = to_canonical(model)
    os.makedirs(out_dir, exist_ok=True)
    paths = {
        "ansys": os.path.join(out_dir, f"{stem}.ans"),
        "abaqus": os.path.join(out_dir, f"{stem}.inp"),
        "midas": os.path.join(out_dir, f"{stem}.mct"),
    }
    write_ansys_file(canonical, paths["ansys"])
    write_abaqus_file(canonical, paths["abaqus"])
    warnings = list(warnings) + write_mct(model, paths["midas"])
    if canonical.get("spring_boundaries"):
        warnings.append(
            f"{len(canonical['spring_boundaries'])} 条弹性支承已写入 MCT *SPRING；"
            "ANSYS/Abaqus 当前不生成弹簧单元")
    if canonical.get("rigid_links"):
        warnings.append(
            f"{len(canonical['rigid_links'])} 条 Midas *RIGIDLINK 主从刚体连接已写入 "
            "MCT；ANSYS/Abaqus 当前不生成刚体主从约束")
    if canonical.get("beam_offsets"):
        warnings.append(
            f"{len(canonical['beam_offsets'])} 个 Midas *OFFSET 梁端刚域已还原原始"
            "节点/单元并写入 MCT；ANSYS/Abaqus 当前不生成刚域刚臂")
    if canonical.get("releases"):
        warnings.append(
            f"{len(canonical['releases'])} 条梁端释放已写入 MCT *FRAME-RLS；"
            "ANSYS/Abaqus 当前不生成梁端释放")
    if canonical.get("elastic_links"):
        warnings.append(
            f"{len(canonical['elastic_links'])} 组离散弹簧已写入 MCT *ELASTICLINK GEN；"
            "ANSYS/Abaqus 当前不生成离散弹簧单元")
    rigid_elnk_c = [
        lk for lk in (canonical.get("mct_elastic_links") or [])
        if str(lk.get("link", "")).upper() == "RIGID"
        or any(bool(x) for x in lk.get("rigid") or [])
    ]
    if rigid_elnk_c:
        warnings.append(
            f"{len(rigid_elnk_c)} 条含刚性自由度的 Midas *ELASTICLINK 已写入 MCT；"
            "ANSYS/Abaqus 当前不生成这些刚接")
    if canonical.get("nodal_masses"):
        warnings.append(
            f"{len(canonical['nodal_masses'])} 个节点质量条目已写入 MCT *NODALMASS；"
            "ANSYS/Abaqus 当前不生成节点质量")
    tendons_c = canonical.get("tendons") or []
    prestress_c = canonical.get("loads", {}).get("prestress") or []
    if tendons_c or prestress_c:
        warnings.append(
            f"钢束/预应力（{len(tendons_c)} 条 TendonDef、{len(prestress_c)} 条阶段束）"
            "仅 MCT 按直线子集尝试写入 *TDN-*；ANSYS/Abaqus 当前不生成预应力钢束")
    el_loads = canonical.get("loads", {}).get("element_loads") or []
    if el_loads:
        warnings.append(
            f"{len(el_loads)} 条单元分布荷载已写入 MCT *BEAMLOAD；"
            "ANSYS/Abaqus 当前不生成分布单元荷载")
    lds = canonical.get("loads", {})
    if lds.get("uniform_temperature") is not None or lds.get("element_temperatures"):
        warnings.append(
            "温度荷载已写入 MCT *SYSTEMPER/*ELTEMPER/*THERGRAD；"
            "ANSYS 当前不写温度，Abaqus 仅写均匀温度")
    return {"paths": paths, "warnings": warnings, "canonical": canonical}
