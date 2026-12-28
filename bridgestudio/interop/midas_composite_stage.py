"""midas_composite_stage.py —— Midas CSCS 组合截面阶段激活 opt-in 转换。

目标：把 Midas `/db/CSCS`（Composite Section for Construction Stage）里的
部件激活阶段与用户自定义部件刚度，转成 FEM-Eigen 可用、可审阅的
**separate-element 阶段切换模型**。

硬边界（必须先读）：

* FEM-Eigen `*STAGE` 只支持单元激活/钝化与阶段荷载，**不支持在阶段间
  直接切换 MAT/SECT**。本模块不修改内核、不发明 `.dat` 语法；
  用「同节点、阶段互斥的重复梁单元」表达截面刚度切换。
* 只接受 Midas `TYPE=USER` 且每个激活部件给出 `STIFF_USER` 的 CSCS 记录；
  `GENERAL/NORMAL` 的截面库自动计算刚度不读取，避免把不同口径混为一谈。
* `CYP/CYM/CZP/CZM` 按 Midas 截面特性口径解释为“组合截面中和轴到该部件
  +y/-y/+z/-z 边缘纤维的距离”，部件形心取 `(p-m)/2`。若调用方有更权威的
  部件形心，应通过显式部件几何输入扩展，不要用本模块猜值。
* 转换只做线弹性 EA/EI/GJ 等效；不含时变、徐变、收缩、温度、剪力滞后、
  板梁耦合、大挠度、材料非线性、阶段累计应力重分布。
* Midas 本机 `COMPSECTBEAMFORCE/STRESS` 结果表不可读时，本模块只宣称
  **DB 本体数据对拍 + FEM 可运行等效**，不宣称 FEM≡Midas 数值结果。

用法::

    conv = convert_midas_composite_stage(cscs, stag,
                                         element_E=2.0e11,
                                         material_E={2: 3.0e10})
    model2 = build_composite_stage_model(model, conv,
                                         element_map={1: [1, 2]})
"""
from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_BS_ROOT = _Path(__file__).resolve().parents[2]
if str(_BS_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_BS_ROOT))
del _sys, _Path, _BS_ROOT
import copy
import math
from typing import Any

from pydantic import BaseModel, Field

SOURCE = "midas_composite_stage.py"

SCOPE_NOTE = (
    "Midas CSCS → FEM separate-element 阶段切换：只在显式调用时生效，"
    "不改 FEM-Eigen 内核、不写新 .dat 语法、不自动改既有模型。"
    "FEM *STAGE 无阶段 MAT/SECT 语义，故用同节点阶段互斥重复梁单元表达刚度切换；"
    "仅线弹性 EA/EI/GJ 等效，不含时变、徐变、收缩、剪力滞后与阶段累计应力重分布。"
    "Midas CSCS 不给泊松比，FEM 扭转 G 由显式 poisson 参数换算，只用于通过"
    "三维梁扭转自由度检查，不参与 CSCS 换算刚度对拍。"
    "Midas 结果表不可读时只认 DB 本体数据对拍，不宣称 FEM≡Midas 数值结果。"
)

STIFF_KEYS = (
    "AREA", "ASY", "ASZ", "IXX", "IYY", "IZZ",
    "CYP", "CYM", "CZP", "CZM", "QYB", "QZB",
    "X1", "X2", "X3", "X4", "Y1", "Y2", "Y3", "Y4", "IW",
)


class CompositePart(BaseModel):
    """CSCS 单个部件（Midas vPARTINFO 条目）。"""

    part_id: int
    material_type: str
    material_id: str = ""
    composite_stage: str = ""
    age: float = 0.0
    stiffness_scale: dict[str, float] = Field(default_factory=dict)
    stiff_user: dict[str, float] = Field(default_factory=dict)

    @property
    def activation_stage(self) -> str:
        return self.composite_stage


class CompositeSectionDef(BaseModel):
    """CSCS 单个组合截面定义。"""

    section_id: int
    active_stage: str
    composite_type: str
    tapered: bool = False
    parts: list[CompositePart] = Field(default_factory=list)


class CompositeSectionState(BaseModel):
    """某阶段下某组合截面的换算截面状态（参考 E_ref）。"""

    section_id: int
    stage: str
    stage_index: int
    active_parts: list[int]
    E_ref: float
    A: float
    IY: float
    IZ: float
    J: float
    ASY: float
    ASZ: float
    y_bar: float
    z_bar: float


class MidasCompositeConversion(BaseModel):
    """一次 CSCS 转换的完整产物。"""

    stage_names: list[str]
    sections: list[CompositeSectionDef]
    states: list[CompositeSectionState] = Field(default_factory=list)
    warnings: list[str] = Field(default_factory=list)
    scope_note: str = SCOPE_NOTE

    def tables(self) -> dict[str, dict[str, Any]]:
        """给出可审阅的换算截面表与部件表；表与 states 同源。"""
        part_rows: list[list[Any]] = []
        for sec in self.sections:
            for p in sec.parts:
                st = p.stiff_user
                part_rows.append([
                    sec.section_id, p.part_id, p.activation_stage or sec.active_stage,
                    p.material_type, p.material_id or "-", p.age,
                    st.get("AREA", 0.0), st.get("IYY", 0.0), st.get("IZZ", 0.0),
                    (st.get("CZP", 0.0) - st.get("CZM", 0.0)) / 2.0,
                ])
        state_rows: list[list[Any]] = []
        for s in self.states:
            state_rows.append([
                s.stage_index, s.stage, s.section_id,
                ",".join(str(i) for i in s.active_parts) or "-",
                s.E_ref, s.A, s.IY, s.IZ, s.J, s.y_bar, s.z_bar,
            ])
        return {
            "composite_part_table": {
                "title": "Midas CSCS 组合截面部件",
                "headers": ["截面", "部件", "参与阶段", "材料类型", "材料号", "龄期(天)",
                            "A(m²)", "Iyy(m⁴)", "Izz(m⁴)", "z形心(m)"],
                "rows": part_rows,
                "note": SCOPE_NOTE,
            },
            "composite_stage_table": {
                "title": "组合截面分阶段换算刚度",
                "headers": ["阶段", "阶段名", "截面", "激活部件", "E_ref(Pa)",
                            "A*(m²)", "Iy*(m⁴)", "Iz*(m⁴)", "J*(m⁴)",
                            "y*(m)", "z*(m)"],
                "rows": state_rows,
                "note": SCOPE_NOTE,
            },
        }


def _records(payload: Any, root: str) -> list[dict[str, Any]]:
    if not isinstance(payload, dict):
        raise TypeError("payload 必须是 dict")
    body = payload.get(root, payload)
    if not isinstance(body, dict):
        return []
    out: list[dict[str, Any]] = []
    for key, val in body.items():
        if isinstance(val, dict):
            rec = dict(val)
            rec["_key"] = str(key)
            out.append(rec)
    return out


def _num(value: Any, default: float = 0.0) -> float:
    if value is None or value == "":
        return default
    try:
        v = float(value)
    except (TypeError, ValueError):
        return default
    return v if math.isfinite(v) else default


def _stage_order(stag_payload: Any) -> list[str]:
    recs = _records(stag_payload, "STAG")
    def sort_key(rec: dict[str, Any]) -> tuple[int, int]:
        no = rec.get("NO")
        if no is None:
            no = rec.get("_key")
        try:
            return (0, int(no))
        except (TypeError, ValueError):
            return (1, 0)
    recs.sort(key=sort_key)
    names: list[str] = []
    for rec in recs:
        name = str(rec.get("NAME", "") or "")
        if not name:
            raise ValueError("/db/STAG 存在无名阶段，不能建立阶段映射")
        names.append(name)
    return names


def parse_cscs_payload(payload: Any) -> list[CompositeSectionDef]:
    """解析 Midas `/db/CSCS` POST/GET 返回体。"""
    out: list[CompositeSectionDef] = []
    for rec in _records(payload, "CSCS"):
        sec_id = int(rec.get("SEC", rec.get("_key", 0)) or 0)
        active = str(rec.get("ASTAGE", "") or "")
        typ = str(rec.get("TYPE", "") or "")
        tapered = bool(rec.get("bTAP", False))
        parts: list[CompositePart] = []
        for p in rec.get("vPARTINFO", []) or []:
            if not isinstance(p, dict):
                continue
            stiff = {k: _num(v) for k, v in (p.get("STIFF_USER") or {}).items()
                     if k in STIFF_KEYS}
            scale = {k: _num(v) for k, v in p.items()
                     if k in ("AREA", "ASY", "ASZ", "IXX", "IYY", "IZZ", "IW", "WAREA")}
            parts.append(CompositePart(
                part_id=int(p.get("PART", 0) or 0),
                material_type=str(p.get("MTYPE", "") or "").upper(),
                material_id=str(p.get("MAT", "") or ""),
                composite_stage=str(p.get("CSTAGE", "") or ""),
                age=_num(p.get("AGE")),
                stiffness_scale=scale,
                stiff_user=stiff,
            ))
        out.append(CompositeSectionDef(
            section_id=sec_id, active_stage=active, composite_type=typ,
            tapered=tapered, parts=parts,
        ))
    out.sort(key=lambda s: s.section_id)
    return out


def _part_E(part: CompositePart, *, element_E: float,
            material_E: dict[int, float]) -> float:
    if part.material_type == "ELEM":
        return float(element_E)
    if part.material_type == "MATL":
        try:
            mat_id = int(float(part.material_id))
        except (TypeError, ValueError):
            raise ValueError(f"CSCS 部件 {part.part_id} MAT 不是有效材料号")
        if mat_id not in material_E:
            raise ValueError(f"CSCS 部件 {part.part_id} 材料 {mat_id} 缺少 E（material_E）")
        return float(material_E[mat_id])
    raise ValueError(f"CSCS 部件 {part.part_id} MTYPE={part.material_type} 不支持")


def compute_section_states(
    sections: list[CompositeSectionDef],
    stage_names: list[str],
    *,
    element_E: float,
    material_E: dict[int, float] | None = None,
) -> list[CompositeSectionState]:
    """按 Midas 阶段激活顺序，计算每个阶段每块组合截面的换算刚度。"""
    material_E = dict(material_E or {})
    if not stage_names:
        raise ValueError("阶段名为空；无法建立 CSCS 激活阶段映射")
    stage_index = {name: i + 1 for i, name in enumerate(stage_names)}
    states: list[CompositeSectionState] = []
    for sec in sections:
        if sec.tapered:
            raise ValueError(f"组合截面 {sec.section_id} 为 tapered，一期显式拒绝")
        if sec.composite_type.upper() != "USER":
            raise ValueError(
                f"组合截面 {sec.section_id} TYPE={sec.composite_type}，"
                "只支持 TYPE=USER + STIFF_USER 的本体数据口径")
        if sec.active_stage not in stage_index:
            raise ValueError(
                f"组合截面 {sec.section_id} ASTAGE={sec.active_stage} 不在施工阶段表中")
        for p in sec.parts:
            act = p.activation_stage or sec.active_stage
            if act not in stage_index:
                raise ValueError(
                    f"组合截面 {sec.section_id} 部件 {p.part_id} 的参与阶段 {act} 不存在")
            if not p.stiff_user.get("AREA"):
                raise ValueError(
                    f"组合截面 {sec.section_id} 部件 {p.part_id} 缺少 STIFF_USER.AREA")
        for idx, stage in enumerate(stage_names, start=1):
            active = []
            for p in sec.parts:
                act = p.activation_stage or sec.active_stage
                if stage_index[act] <= idx:
                    active.append(p)
            if not active:
                raise ValueError(f"阶段 {stage} 截面 {sec.section_id} 无激活部件")
            E_ref = _part_E(active[0], element_E=element_E, material_E=material_E)
            if E_ref <= 0:
                raise ValueError("参考弹性模量必须为正")
            nEA = 0.0
            nEA_y = 0.0
            nEA_z = 0.0
            EIy = 0.0
            EIz = 0.0
            GJ = 0.0
            ASY = 0.0
            ASZ = 0.0
            for p in active:
                E = _part_E(p, element_E=element_E, material_E=material_E)
                n = E / E_ref
                st = p.stiff_user
                area = st["AREA"]
                y = (st.get("CYP", 0.0) - st.get("CYM", 0.0)) / 2.0
                z = (st.get("CZP", 0.0) - st.get("CZM", 0.0)) / 2.0
                w = n * area
                nEA += w
                nEA_y += w * y
                nEA_z += w * z
                EIy += n * (st.get("IYY", 0.0) + area * z * z)
                EIz += n * (st.get("IZZ", 0.0) + area * y * y)
                GJ += n * st.get("IXX", 0.0)
                ASY += n * st.get("ASY", 0.0)
                ASZ += n * st.get("ASZ", 0.0)
            y_bar = nEA_y / nEA
            z_bar = nEA_z / nEA
            # 平行轴回移：nEA/EIy/EIz 已按 E_ref 换算，不能再除一次 E_ref。
            IY = EIy - nEA * z_bar * z_bar
            IZ = EIz - nEA * y_bar * y_bar
            states.append(CompositeSectionState(
                section_id=sec.section_id, stage=stage, stage_index=idx,
                active_parts=[p.part_id for p in active], E_ref=E_ref,
                A=nEA, IY=IY, IZ=IZ, J=GJ,
                ASY=ASY, ASZ=ASZ,
                y_bar=y_bar, z_bar=z_bar,
            ))
    return states


def convert_midas_composite_stage(
    cscs_payload: Any,
    stag_payload: Any,
    *,
    element_E: float,
    material_E: dict[int, float] | None = None,
) -> MidasCompositeConversion:
    """Midas CSCS + STAG → 分阶段换算截面状态。"""
    stages = _stage_order(stag_payload)
    sections = parse_cscs_payload(cscs_payload)
    if not sections:
        raise ValueError("/db/CSCS 回读为空，不能转换")
    states = compute_section_states(
        sections, stages, element_E=element_E, material_E=material_E)
    return MidasCompositeConversion(
        stage_names=stages, sections=sections, states=states,
        warnings=["Midas 结果表不可读时只具备 DB 本体数据对拍证据"],
    )


def build_composite_stage_model(
    base_model: Any,
    conversion: MidasCompositeConversion,
    *,
    element_map: dict[int, list[int]],
    loads_by_stage: list[list[Any]] | None = None,
    title: str | None = None,
    poisson: float = 0.3,
) -> Any:
    """把换算截面状态落成 FEM separate-element 阶段切换模型。

    `element_map` 显式给出 Midas 截面号 → 需切换的 FEM 梁单元号；
    不做自动猜测。原地模型不变，返回新模型。
    """
    if not element_map:
        raise ValueError("element_map 不能为空；组合截面切换必须显式指定单元")
    if not conversion.states:
        raise ValueError("conversion.states 为空")
    if not -1.0 < poisson < 0.5:
        raise ValueError("poisson 必须在 (-1, 0.5) 内")

    try:
        model = base_model.model_copy(deep=True)
    except AttributeError:
        model = copy.deepcopy(base_model)

    from model_spec_3d import (  # 局部导入，保持本模块可独立解析
        ElemTypeDef3D, Material3D, ModelSpec3D, RealConst3D, Stage3D,
    )
    if not isinstance(model, ModelSpec3D):
        raise TypeError("base_model 必须是 ModelSpec3D")

    originals = {int(e.id): e for e in model.elements}
    states_by_sec: dict[int, list[CompositeSectionState]] = {}
    for st in conversion.states:
        states_by_sec.setdefault(st.section_id, []).append(st)
    for sec_id, elem_ids in element_map.items():
        if sec_id not in states_by_sec:
            raise ValueError(f"element_map 引用了不存在的 Midas 截面 {sec_id}")
        if len(states_by_sec[sec_id]) != len(conversion.stage_names):
            raise ValueError(f"截面 {sec_id} 的阶段状态数不匹配")
        for eid in elem_ids:
            if int(eid) not in originals:
                raise ValueError(f"element_map 引用了不存在的 FEM 单元 {eid}")

    next_elem = max((int(e.id) for e in model.elements), default=0) + 1
    next_mat = max((int(m.id) for m in model.materials), default=0) + 1
    next_real = max((int(r.id) for r in model.reals), default=0) + 1
    next_etype = max((int(t.id) for t in model.etypes), default=0) + 1

    switch_ids = {int(e) for ids in element_map.values() for e in ids}
    # 每个 Midas 截面 × 阶段一套材料/实常数/单元类型；不同阶段互斥激活。
    # 原单元不保留在输出模型中：否则内核会在阶段装配时把「从未激活的原单元」
    # 也纳入自由度检查，产生假零刚度（已实测）。
    payload: dict[tuple[int, int], list[int]] = {}
    mat_by_sec: dict[int, int] = {}
    for sec_id, states in sorted(states_by_sec.items()):
        mat_id = next_mat
        next_mat += 1
        mat_by_sec[sec_id] = mat_id
        model.materials.append(Material3D(
            id=mat_id, E=states[0].E_ref, dens=0.0, grade="MidasCSCS"))
        for st in states:
            real_id = next_real
            etype_id = next_etype
            next_real += 1
            next_etype += 1
            state = next((s for s in states if s.stage_index == st.stage_index), None)
            if state is None:
                raise ValueError("内部错误：阶段状态缺失")
            # 扭转自由度需要非零 G 才能通过内核零刚度检查；Midas CSCS
            # 不提供泊松比，这里用显式 poisson 参数换算，不改变 EA/EI 对拍口径。
            G_ref = state.E_ref / (2.0 * (1.0 + poisson))
            model.reals.append(RealConst3D(
                id=real_id, A=state.A, IY=state.IY, IZ=state.IZ, J=state.J,
                G=G_ref, WT=0.0, WB=0.0,
                ASY=state.ASY, ASZ=state.ASZ, K=1.0,
            ))
            model.etypes.append(ElemTypeDef3D(
                id=etype_id, kind="BEAM", mat=mat_id, real=real_id))
            ids: list[int] = []
            for eid in element_map.get(sec_id, []):
                src = originals[int(eid)]
                new_elem = src.model_copy(update={"id": next_elem, "etype": etype_id})
                model.elements.append(new_elem)
                ids.append(next_elem)
                next_elem += 1
            payload[(sec_id, st.stage_index)] = ids

    model.elements = [e for e in model.elements if int(e.id) not in switch_ids]
    base_stages = list(getattr(model, "stages", []) or [])
    if loads_by_stage is not None and len(loads_by_stage) != len(conversion.stage_names):
        raise ValueError("loads_by_stage 长度必须等于施工阶段数")
    new_stages: list[Stage3D] = []
    prev_ids: set[int] = set()
    for idx, _stage in enumerate(conversion.stage_names, start=1):
        activate: list[int] = []
        deactivate: list[int] = []
        # FEM-Eigen 阶段语义：未在任何阶段 ACTIVE 的单元天然不参与；
        # 首阶段显式 DEACTIVE 原单元会把首阶段重复单元一并带入错误的初始状态。
        if idx > 1:
            deactivate.extend(sorted(prev_ids))
        for (sec_id, stage_idx), ids in payload.items():
            if stage_idx == idx:
                activate.extend(ids)
        src_stage = base_stages[idx - 1] if idx <= len(base_stages) else None
        loads = (loads_by_stage[idx - 1] if loads_by_stage is not None
                 else (list(getattr(src_stage, "loads", []) or []) if src_stage else []))
        new_stages.append(Stage3D(
            id=idx, activate=activate, deactivate=sorted(set(deactivate)),
            loads=loads,
            tensions=dict(getattr(src_stage, "tensions", {}) or {}) if src_stage else {},
            unstrained=dict(getattr(src_stage, "unstrained", {}) or {}) if src_stage else {},
            prestress=list(getattr(src_stage, "prestress", []) or []) if src_stage else [],
            creep_dphi=float(getattr(src_stage, "creep_dphi", 0.0) or 0.0) if src_stage else 0.0,
            time=float(getattr(src_stage, "time", 0.0) or 0.0) if src_stage else 0.0,
            ce_constants=dict(getattr(src_stage, "ce_constants", {}) or {}) if src_stage else {},
        ))
        prev_ids = set(activate)
    model.stages = new_stages
    if title:
        model.title = title
    return model


__all__ = [
    "SCOPE_NOTE",
    "CompositePart",
    "CompositeSectionDef",
    "CompositeSectionState",
    "MidasCompositeConversion",
    "parse_cscs_payload",
    "convert_midas_composite_stage",
    "compute_section_states",
    "build_composite_stage_model",
]
