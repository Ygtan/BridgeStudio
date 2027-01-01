#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""optin_spec.py —— 求解器专项能力（opt-in）的唯一注册表 + 前处理落地。

为什么需要这张表
----------------
内核早就能做的事，和界面能设的键，过去是两套东西：`STABILITY=1`、
`SHEAR3D`、`*TEMPERATURE`、`*CE`、`K0COUPLE`、`OPTIMIZE=1`、`COOP_FIND=1`
这些键在 `model_spec_3d.py` 里有完整校验、有内核实现、有结果解析器，却
**没有任何前处理入口**——只能手写脚本改模型对象。于是出现"内核有、程序
里摸不到"的不对称：报告里甚至有「带约束成桥目标索力优化」整章，而没有
一条界面路径能把 `OPTIMIZE=1` 打开。

本模块把这类能力登记成可枚举的条目。每一条自带五样东西：

    kinds   适用桥型（按 `ModelDoc.kind`）与是否需要索承体系
    fields  面板控件（形状与 `model_doc.FIELDS` 一致，同一套渲染器）
    apply   落到已建模型上的动作（只设字段，不重算力学）
    check   自己的中文预检（内核会抛错/会静默降级的，提前拦住）
    switch  该能力在 `.dat` 里应出现的记号 —— 守卫据此证明"真的生效"

四条纪律
--------
1. **默认全关**：不勾任何一项时 `apply_all()` 不改模型任何字段，
   默认 `.dat` 逐字节不变（守卫逐模型对哈希）。
2. **不重算力学**：`apply` 只写字段；等效荷载、索长、刚度全由内核算。
3. **校验只有一份**：应用后调用 `ModelSpec3D.check_optins()`，规则仍是
   `model_spec_3d._validate_cable_optin`，本模块不复制第二套判据。
4. **填了没启用要说出来**：字段非空但没勾选 → 在 notes 里点名，
   不让用户以为"填了就算"。
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass
from typing import Any, Callable

SCHEMA = "bridgestudio.optin.v1"

#: 全部 3D 桥型（`ModelDoc.kind` 是**逻辑桥型**，不是建造器键：3D 梁格的
#: kind 是 `beam_bridge`、3D 拱是 `arch`；建造器键在 `builder_key` 里）。
#: 具体是否 3D 还要由 `for_doc()` 查 `doc.is_3d`——同一个 kind 有 2D/3D 两维。
KINDS_3D = ("beam", "arch", "truss", "beam_bridge",
            "cable_stayed", "suspension")
#: 带 `cable_bridge`（索承体系成桥态）的桥型。
KINDS_CABLE = ("cable_stayed", "suspension")


# ---------------------------------------------------------------- 小工具


def _num(v: Any, default: float = 0.0) -> float:
    try:
        return float(v)
    except (TypeError, ValueError):
        return default


def _flag(v: Any) -> bool:
    return bool(v)


def expand_ids(text: str, label: str) -> list[int]:
    """把 `1-10,20,30-32` 展开成单元/节点号列表（升序去重）。

    只接受正整数与 `a-b` 闭区间；`a>b` 视为手误直接报错，不做"自动交换"——
    交换后用户看到的范围和他写的不是一回事。
    """
    out: set[int] = set()
    for chunk in str(text or "").replace("，", ",").split(","):
        s = chunk.strip()
        if not s:
            continue
        if "-" in s:
            a, _, b = s.partition("-")
            try:
                i, j = int(a), int(b)
            except ValueError:
                raise ValueError(f"{label}里的「{s}」不是整数区间") from None
            if i <= 0 or j <= 0:
                raise ValueError(f"{label}里的「{s}」出现非正整数")
            if i > j:
                raise ValueError(f"{label}里的区间「{s}」起点大于终点")
            out.update(range(i, j + 1))
        else:
            try:
                i = int(s)
            except ValueError:
                raise ValueError(f"{label}里的「{s}」不是整数") from None
            if i <= 0:
                raise ValueError(f"{label}里的「{s}」不是正整数")
            out.add(i)
    return sorted(out)


def _beam_reals(model: Any) -> list[Any]:
    """被 BEAM / BEAM7 单元引用的实常数（索、桁架杆不参与温度/剪切设置）。

    单元只存 `etype`，实常数编号在 `ElemTypeDef3D.real` 上——两层映射必须
    都走一遍，否则会拿 `Element3D.real` 去属性访问（它不存在）。
    """
    et = {t.id: t for t in getattr(model, "etypes", [])}
    used: set[int] = set()
    for e in getattr(model, "elements", []):
        t = et.get(e.etype)
        if t is not None and t.kind in ("BEAM", "BEAM7"):
            used.add(t.real)
    return [r for r in getattr(model, "reals", []) if r.id in used]


def _beam_elements(model: Any) -> list[Any]:
    kinds = {t.id: t.kind for t in getattr(model, "etypes", [])}
    return [e for e in getattr(model, "elements", [])
            if kinds.get(e.etype) in ("BEAM", "BEAM7")]


def _cable(model: Any) -> Any | None:
    return getattr(model, "cable_bridge", None)


def _fmt_rows(text: str, label: str) -> list[list[str]]:
    """把多行文本切成「按空白/逗号分隔」的字段表，跳过空行与 # 注释。"""
    rows: list[list[str]] = []
    for ln in str(text or "").splitlines():
        s = ln.split("#", 1)[0].strip()
        if not s:
            continue
        rows.append([c for c in s.replace(",", " ").split() if c])
    if not rows:
        raise ValueError(f"{label}为空：勾选启用后至少要写一行")
    return rows


# ---------------------------------------------------------------- 条目定义


@dataclass(frozen=True)
class OptIn:
    """一条求解器专项能力。字段含义见模块头。"""

    key: str
    label: str
    group: str
    summary: str
    fields: tuple[dict[str, Any], ...]
    apply: Callable[[Any, dict[str, Any]], str]
    check: Callable[[Any, dict[str, Any]], list[str]]
    switch: tuple[str, ...] = ()      # `.dat` 里**至少出现一个**的记号（生效证据）
    outputs: tuple[str, ...] = ()
    report: str = ""
    kinds: tuple[str, ...] = KINDS_3D
    needs_cable: bool = False
    #: 只在**无阶段线性模型**上有意义。3D 建造器全都产出阶段模型（或索承非线性
    #: 模型），而这类能力在阶段/索承路径上要么被内核直接拒绝、要么被整个忽略，
    #: 摆了勾选框只会让人勾了之后拿到一条报错。这类条目不进面板，只在脚本里
    #: 直接对 `ModelSpec3D` 设字段时可用。
    needs_stage_free: bool = False
    boundary: str = ""

    def defaults(self) -> dict[str, Any]:
        return {f["key"]: f.get("default", "" if f["type"] == "text" else 0.0)
                for f in self.fields}


# ---- 1. 温度荷载（3D） ---------------------------------------------------

_TEMP_FIELDS = (
    {"key": "dT", "label": "全桥均匀温差 ΔT (℃，升温为正)", "type": "float",
     "min": -80.0, "max": 80.0, "step": 1.0, "default": 0.0},
    {"key": "alpha", "label": "线膨胀系数 α (1/℃)", "type": "float",
     "min": 1e-7, "max": 1e-4, "step": 1e-7, "default": 1.0e-5,
     "format": "%.3g"},
    {"key": "h_sec", "label": "截面高度 H (m，梯度温度用；0=不做梯度)",
     "type": "float", "min": 0.0, "max": 20.0, "step": 0.1, "default": 0.0},
    {"key": "grad", "label": "逐单元温度组（每行：单元/UNIFORM|GRADIENT/温差℃）",
     "type": "text", "default": ""},
)


def _apply_temp(model: Any, v: dict[str, Any]) -> str:
    from model_spec_3d import ElementTemp3D

    dT = _num(v.get("dT"))
    alpha = _num(v.get("alpha"), 1.0e-5)
    h = _num(v.get("h_sec"))
    rows = str(v.get("grad") or "").strip()
    if dT:
        model.uniform_temperature = dT
    if rows:
        items = []
        for r in _fmt_rows(rows, "逐单元温度组"):
            if len(r) != 3:
                raise ValueError(
                    f"逐单元温度组每行要三段（单元/UNIFORM|GRADIENT/温差），"
                    f"收到「{' '.join(r)}」")
            sel, kind, dTt = r
            if kind.upper() not in ("UNIFORM", "GRADIENT"):
                raise ValueError(f"温度组类型只能是 UNIFORM/GRADIENT，收到「{kind}」")
            items.append(ElementTemp3D(elements=sel, kind=kind.upper(), dT=float(dTt)))
        model.element_temperatures = items
    # 热膨胀系数与截面高挂在被梁单元引用的实常数上（*R 的 ALPHA=/H=）。
    for r in _beam_reals(model):
        r.ALPHA = alpha
        if h > 0.0:
            r.H = h
    bits = [f"均匀 ΔT={dT:g} ℃"] if dT else []
    if rows:
        bits.append(f"逐单元温度组 {len(model.element_temperatures)} 条")
    return "、".join(bits) + f"；α={alpha:g} 1/℃，H={h:g} m"


def _check_temp(model: Any, v: dict[str, Any]) -> list[str]:
    errs: list[str] = []
    if not _num(v.get("dT")) and not str(v.get("grad") or "").strip():
        errs.append("温度荷载：均匀温差与逐单元温度组都为空，没有可施加的温差")
    # 两个**不可能生效**的组合：判据文本只有一份，与 `to_dat()` 共用同一常量
    # （阶段模型内核直接拒绝；索承非线性内核整个忽略温度段）。
    from model_spec_3d import TEMP3D_CABLE_IGNORED, TEMP3D_STAGE_REJECT
    if getattr(model, "stages", None):
        errs.append(TEMP3D_STAGE_REJECT)
    if getattr(model, "cable_bridge", None) is not None:
        errs.append(TEMP3D_CABLE_IGNORED)
    if _num(v.get("alpha"), 1.0e-5) <= 0.0:
        errs.append("温度荷载：线膨胀系数 α 必须大于 0")
    rows = str(v.get("grad") or "").strip()
    if rows:
        for r in _fmt_rows(rows, "逐单元温度组"):
            if len(r) == 3 and r[1].upper() == "GRADIENT" and _num(v.get("h_sec")) <= 0:
                errs.append("温度荷载：有 GRADIENT 温度组时必须给截面高度 H")
                break
    if not _beam_elements(model):
        errs.append("温度荷载：模型里没有被 BEAM 单元引用的实常数，温度无处施加")
    return errs


# ---- 2. Timoshenko 剪切变形（SHEAR3D） -----------------------------------

_SHEAR_FIELDS = (
    {"key": "ASY", "label": "竖向有效剪切面积 ASY (m²；0=按 A×KY)", "type": "float",
     "min": 0.0, "max": 100.0, "step": 0.001, "default": 0.0, "format": "%.4g"},
    {"key": "ASZ", "label": "横向有效剪切面积 ASZ (m²；0=按 A×KZ)", "type": "float",
     "min": 0.0, "max": 100.0, "step": 0.001, "default": 0.0, "format": "%.4g"},
    {"key": "KY", "label": "竖向剪切修正系数 KY（×A）", "type": "float",
     "min": 0.0, "max": 1.5, "step": 0.01, "default": 0.0},
    {"key": "KZ", "label": "横向剪切修正系数 KZ（×A）", "type": "float",
     "min": 0.0, "max": 1.5, "step": 0.01, "default": 0.0},
)


def _apply_shear(model: Any, v: dict[str, Any]) -> str:
    model.shear3d = True
    reals = _beam_reals(model)
    for r in reals:
        for k in ("ASY", "ASZ", "KY", "KZ"):
            val = _num(v.get(k))
            if val > 0.0:
                setattr(r, k, val)
    got = [f"{k}={_num(v.get(k)):g}" for k in ("ASY", "ASZ", "KY", "KZ")
           if _num(v.get(k)) > 0.0]
    return f"SHEAR3D 开，{len(reals)} 个梁实常数：" + "、".join(got)


def _check_shear(model: Any, v: dict[str, Any]) -> list[str]:
    errs: list[str] = []
    if not any(_num(v.get(k)) > 0.0 for k in ("ASY", "ASZ", "KY", "KZ")):
        errs.append(
            "Timoshenko：ASY/ASZ 与 KY/KZ 全为 0。内核会把剪切刚度算成 0，"
            "位移会明显偏大——至少给一个有效剪切面积或修正系数")
    if not _beam_reals(model):
        errs.append("Timoshenko：模型里没有梁单元实常数")
    return errs


# ---- 3. 非线性稳定全过程（STABILITY） ------------------------------------

_STAB_FIELDS = (
    {"key": "basis", "label": "起点基准", "type": "choice",
     "choices": ("REFERENCE", "COMPLETION", "STAGE"), "default": "REFERENCE",
     "fmt": {"REFERENCE": "参考构形（u=0，λ 放大总参考荷载）",
             "COMPLETION": "成桥态（λ 只放大增量荷载）",
             "STAGE": "施工阶段中间态"}},
    {"key": "ctrl_node", "label": "控制点节点号（必填）", "type": "int",
     "min": 0, "max": 1000000, "step": 1, "default": 0},
    {"key": "ctrl_dof", "label": "控制自由度（1~6，2=竖向）", "type": "int",
     "min": 0, "max": 6, "step": 1, "default": 2},
    {"key": "ctrl_target", "label": "控制位移目标 (m；0=不写)", "type": "float",
     "min": 0.0, "max": 100.0, "step": 0.01, "default": 0.0},
    {"key": "ds0", "label": "初始弧长 ds0 (0=内核默认)", "type": "float",
     "min": 0.0, "max": 10.0, "step": 0.001, "default": 0.0, "format": "%.4g"},
    {"key": "ds_min", "label": "最小弧长 DSMIN", "type": "float",
     "min": 0.0, "max": 10.0, "step": 0.0001, "default": 0.0, "format": "%.4g"},
    {"key": "ds_max", "label": "最大弧长 DSMAX", "type": "float",
     "min": 0.0, "max": 10.0, "step": 0.01, "default": 0.0, "format": "%.4g"},
    {"key": "psi", "label": "初始缺陷幅值 ψ (m；0=不计)", "type": "float",
     "min": 0.0, "max": 5.0, "step": 0.001, "default": 0.0, "format": "%.4g"},
    {"key": "stage_id", "label": "STAGE 基准的阶段号（basis=STAGE 时用）",
     "type": "int", "min": 0, "max": 100000, "step": 1, "default": 0},
    {"key": "max_step", "label": "路径步数上限（0=内核默认 400）", "type": "int",
     "min": 0, "max": 100000, "step": 10, "default": 0},
    {"key": "loads", "label": "增量参考荷载（每行：节点 自由度 值N；"
                              "COMPLETION/STAGE 基准必填，REFERENCE 基准不读）",
     "type": "text", "default": ""},
)


def _apply_stab(model: Any, v: dict[str, Any]) -> str:
    from model_spec_3d import NodalLoad3D

    cb = _cable(model)
    cb.stability = True
    cb.stab_basis = str(v.get("basis") or "REFERENCE")
    cb.path_method = "SPHERE"          # 内核目前只有球面弧长法
    cb.ctrl_node = int(_num(v.get("ctrl_node")))
    cb.ctrl_dof = int(_num(v.get("ctrl_dof")))
    if _num(v.get("ctrl_target")) > 0:
        cb.ctrl_target = _num(v.get("ctrl_target"))
    for k in ("ds0", "ds_min", "ds_max", "stab_psi"):
        src = k.replace("stab_", "")
        val = _num(v.get(src if src in ("psi",) else k))
        if val > 0:
            setattr(cb, k, val)
    if int(_num(v.get("stage_id"))) > 0:
        cb.stab_stage_id = int(_num(v.get("stage_id")))
    if int(_num(v.get("max_step"))) > 0:
        cb.max_path_step = int(_num(v.get("max_step")))
    rows = str(v.get("loads") or "").strip()
    if rows:
        loads = []
        for r in _fmt_rows(rows, "增量参考荷载"):
            if len(r) != 3:
                raise ValueError(
                    f"增量参考荷载每行三段（节点 自由度 值），收到「{' '.join(r)}」")
            loads.append(NodalLoad3D(node=int(r[0]), dof=int(r[1]),
                                     value=float(r[2])))
        cb.stab_loads = loads
    extra = f"，增量荷载 {len(cb.stab_loads)} 条" if cb.stab_loads else ""
    return (f"STABILITY=1（基准 {cb.stab_basis}，控制点 {cb.ctrl_node} 的 "
            f"DOF{cb.ctrl_dof}，球面弧长{extra}）")


def _check_stab(model: Any, v: dict[str, Any]) -> list[str]:
    errs: list[str] = []
    cb = _cable(model)
    if cb is None:
        errs.append(
            "非线性稳定全过程：当前模型没有 `*CABLE_BRIDGE`（线性梁格/桁架/拱桥"
            "不走这条路径）。整体稳定请改用构件稳定验算，或建带索承体系的模型")
        return errs
    nid = int(_num(v.get("ctrl_node")))
    if nid <= 0:
        errs.append("非线性稳定全过程：必须指定控制点节点号（内核 ctrlNode=0 会写 "
                    "ERROR=invalid_control_dof，λ 列全空，看着有产物其实没算）")
    elif nid not in {n.id for n in model.nodes}:
        errs.append(f"非线性稳定全过程：控制点节点 {nid} 不存在")
    d = int(_num(v.get("ctrl_dof")))
    if d and not 1 <= d <= 6:
        errs.append(f"非线性稳定全过程：控制自由度必须在 1~6，收到 {d}")
    ds = [(k, _num(v.get(k))) for k in ("ds0", "ds_min", "ds_max")]
    got = [(k, x) for k, x in ds if x > 0]
    if len(got) == 3 and not (_num(v["ds_min"]) < _num(v["ds0"]) < _num(v["ds_max"])):
        errs.append("非线性稳定全过程：弧长参数必须 ds_min < ds0 < ds_max")
    basis = str(v.get("basis") or "REFERENCE")
    if basis == "STAGE":
        if int(_num(v.get("stage_id"))) <= 0:
            errs.append("非线性稳定全过程：基准取 STAGE 时必须给阶段号")
        if not getattr(model, "stages", None):
            errs.append("非线性稳定全过程：基准取 STAGE，但模型没有施工阶段")
    # 参考荷载的消费面（三种基底各不相同，写错就是"有产物、没结果"）：
    #   REFERENCE  → 取顶层 *CLOAD（model.loads），*STABILITY_LOAD 不被读
    #   COMPLETION → 取 *STABILITY_LOAD（cb.stab_loads）
    #   STAGE      → 同上，另需阶段号
    rows = str(v.get("loads") or "").strip()
    if basis == "REFERENCE":
        if rows:
            errs.append(
                "非线性稳定全过程：基准 REFERENCE 的参考荷载取自顶层 CLOAD，"
                "内核根本不读增量荷载（*STABILITY_LOAD）。这里填的会被忽略——"
                "请清空它，或改用 COMPLETION / STAGE 基准")
        if not any(abs(nl.value) > 0 for nl in getattr(model, "loads", [])):
            errs.append(
                "非线性稳定全过程：基准 REFERENCE 需要顶层荷载作参考荷载，"
                "当前模型顶层 CLOAD 为空或全零；内核会写 ERROR=zero_reference_load "
                "且 λ 全空。请改用 COMPLETION 基准并给增量荷载")
    else:
        if not rows:
            errs.append(
                f"非线性稳定全过程：基准 {basis} 必须给增量参考荷载"
                "（*STABILITY_LOAD）；缺了内核写 ERROR=zero_incremental_load、λ 全空")
        else:
            for r in _fmt_rows(rows, "增量参考荷载"):
                if len(r) != 3:
                    errs.append(f"增量参考荷载「{' '.join(r)}」不是三段")
                    continue
                try:
                    nd, dof = int(r[0]), int(r[1])
                except ValueError:
                    errs.append(f"增量参考荷载「{' '.join(r)}」节点/自由度不是整数")
                    continue
                if nd not in {n.id for n in model.nodes}:
                    errs.append(f"增量参考荷载引用了不存在的节点 {nd}")
                if not 1 <= dof <= 6:
                    errs.append(f"增量参考荷载节点 {nd} 的自由度 {dof} 越界（1~6）")
    return errs


# ---- 4. 约束方程（*CE） --------------------------------------------------

_CE_FIELDS = (
    {"key": "penalty", "label": "罚系数（0=内核自适应 8·maxK）", "type": "float",
     "min": 0.0, "max": 1e18, "step": 1e10, "default": 0.0, "format": "%.4g"},
    {"key": "rows", "label": "约束方程（每行：号 常数 节点 自由度 系数 …）",
     "type": "text", "default": ""},
)


def _apply_ce(model: Any, v: dict[str, Any]) -> str:
    from model_spec_3d import ConstraintEquation3D, ConstraintEquationTerm3D

    ces = []
    for r in _fmt_rows(v.get("rows"), "约束方程"):
        try:
            cid = int(r[0])
            const = float(r[1])
        except (IndexError, ValueError):
            raise ValueError(
                f"约束方程每行至少「号 常数 节点 自由度 系数」，收到「{' '.join(r)}」"
            ) from None
        rest = r[2:]
        if len(rest) % 3 or len(rest) < 6:
            raise ValueError(
                f"约束方程 {cid} 的项必须是 3 的倍数且至少两项"
                f"（节点 自由度 系数），收到 {len(rest)} 个数")
        terms = []
        for i in range(0, len(rest), 3):
            terms.append(ConstraintEquationTerm3D(
                node=int(rest[i]), dof=int(rest[i + 1]), coef=float(rest[i + 2])))
        ces.append(ConstraintEquation3D(id=cid, constant=const, terms=terms))
    model.ces = ces
    pen = _num(v.get("penalty"))
    model.ce_penalty = pen if pen > 0 else 1e12
    return f"{len(ces)} 条 *CE，罚系数 {model.ce_penalty:.4g}（罚函数固有误差 ~1e-4）"


def _check_ce(model: Any, v: dict[str, Any]) -> list[str]:
    errs: list[str] = []
    try:
        rows = _fmt_rows(v.get("rows"), "约束方程")
    except ValueError as e:
        return [f"约束方程：{e}"]
    nids = {n.id for n in model.nodes}
    for r in rows:
        if len(r) < 8:
            errs.append(f"约束方程「{' '.join(r)}」项数不足（至少两项）")
            continue
        rest = r[2:]
        if len(rest) % 3:
            errs.append(f"约束方程「{' '.join(r)}」的节点/自由度/系数不是三的倍数")
            continue
        for i in range(0, len(rest), 3):
            try:
                nd, dof = int(rest[i]), int(rest[i + 1])
            except ValueError:
                errs.append(f"约束方程「{' '.join(r)}」出现非整数节点或自由度")
                break
            if nd not in nids:
                errs.append(f"约束方程引用了不存在的节点 {nd}")
            if not 1 <= dof <= 6:
                errs.append(f"约束方程里节点 {nd} 的自由度 {dof} 不在 1~6")
    return errs


# ---- 5. 无应力曲率 κ0（+龄期耦合） ---------------------------------------

_K0_FIELDS = (
    {"key": "k0y", "label": "竖向无应力曲率 κ0y (1/m)", "type": "float",
     "min": -1.0, "max": 1.0, "step": 1e-5, "default": 0.0, "format": "%.6g"},
    {"key": "k0z", "label": "横向无应力曲率 κ0z (1/m)", "type": "float",
     "min": -1.0, "max": 1.0, "step": 1e-5, "default": 0.0, "format": "%.6g"},
    {"key": "groups", "label": "施加范围（单元号/区间，空=全部梁单元）",
     "type": "text", "default": ""},
    {"key": "k0_age", "label": "κ0 施加龄期 (d；0=不写 K0T)", "type": "float",
     "min": 0.0, "max": 100000.0, "step": 1.0, "default": 0.0},
    {"key": "couple", "label": "κ0 与龄期徐变耦合（K0COUPLE=1）", "type": "bool",
     "default": False},
    {"key": "k0_t", "label": "耦合计算龄期 K0T (d)", "type": "float",
     "min": 0.0, "max": 100000.0, "step": 1.0, "default": 0.0},
)


def _apply_k0(model: Any, v: dict[str, Any]) -> str:
    groups = str(v.get("groups") or "").strip()
    targets = (expand_ids(groups, "κ0 施加范围") if groups
               else [e.id for e in _beam_elements(model)])
    by_id = {e.id: e for e in model.elements}
    k0y, k0z = _num(v.get("k0y")), _num(v.get("k0z"))
    age = _num(v.get("k0_age"))
    n = 0
    for eid in targets:
        e = by_id.get(eid)
        if e is None:
            continue
        e.k0y, e.k0z = k0y, k0z
        if age > 0:
            e.k0_age = age
        n += 1
    if _flag(v.get("couple")):
        model.k0_creep_couple = True
        if _num(v.get("k0_t")) > 0:
            model.k0_creep_t = _num(v.get("k0_t"))
    return (f"κ0y={k0y:.6g}、κ0z={k0z:.6g} 施加到 {n} 个梁单元"
            + ("；K0COUPLE=1" if _flag(v.get("couple")) else ""))


def _check_k0(model: Any, v: dict[str, Any]) -> list[str]:
    errs: list[str] = []
    if not _num(v.get("k0y")) and not _num(v.get("k0z")):
        errs.append("无应力曲率：κ0y 与 κ0z 全为 0，没有可施加的曲率")
    groups = str(v.get("groups") or "").strip()
    if groups:
        try:
            ids = expand_ids(groups, "κ0 施加范围")
        except ValueError as e:
            return [f"无应力曲率：{e}"]
        nid = {e.id for e in model.elements}
        lack = [i for i in ids if i not in nid]
        if lack:
            errs.append(f"无应力曲率：单元 {lack[:6]} 不存在")
    if _flag(v.get("couple")) and not (_num(v.get("creep_phi0")) or _num(v.get("k0_t"))):
        # 耦合需要一条徐变曲线或至少一个龄期；全缺时内核不知道按哪个 t 算
        cb_on = bool(getattr(model, "creep_phi0", 0.0)) or bool(
            getattr(model, "creep_phi", 0.0))
        if not cb_on:
            errs.append(
                "无应力曲率：开了 K0COUPLE 但没有徐变曲线（φ0/φ 全为 0），"
                "Eeff(t) 会退化成 E、耦合不产生任何效果；请先在「徐变收缩」里给曲线")
    return errs


# ---- 6. 徐变收缩 --------------------------------------------------------

_CREEP_FIELDS = (
    {"key": "mode", "label": "口径", "type": "choice",
     "choices": ("CURVE", "JTG", "PHI"), "default": "CURVE",
     "fmt": {"CURVE": "龄期曲线 φ0·[(t−t0)/(βH+t−t0)]^p",
             "JTG": "JTG 3362 附录 C.2.1（RH/H/FCM）",
             "PHI": "单一徐变系数 φ（不分龄期）"}},
    {"key": "phi", "label": "单一徐变系数 φ", "type": "float",
     "min": 0.0, "max": 10.0, "step": 0.05, "default": 0.0},
    {"key": "phi0", "label": "名义徐变系数 φ0（曲线）", "type": "float",
     "min": 0.0, "max": 10.0, "step": 0.05, "default": 0.0},
    {"key": "t0", "label": "加载龄期 t0 (d)", "type": "float",
     "min": 0.0, "max": 10000.0, "step": 1.0, "default": 7.0},
    {"key": "beta_h", "label": "βH（曲线）", "type": "float",
     "min": 0.0, "max": 10000.0, "step": 10.0, "default": 700.0},
    {"key": "power", "label": "幂指数 p（曲线）", "type": "float",
     "min": 0.0, "max": 1.0, "step": 0.01, "default": 0.3},
    {"key": "chi", "label": "老化系数 χ（默认 0.8）", "type": "float",
     "min": 0.0, "max": 1.0, "step": 0.01, "default": 0.8},
    {"key": "rh", "label": "环境相对湿度 RH (%)（JTG）", "type": "float",
     "min": 0.0, "max": 100.0, "step": 1.0, "default": 0.0},
    {"key": "h_th", "label": "理论厚度 h=2A/u (mm)（JTG；0=用实常数 HTH）",
     "type": "float", "min": 0.0, "max": 5000.0, "step": 10.0, "default": 0.0},
    {"key": "fcm", "label": "圆柱体平均抗压强度 fcm (MPa)（JTG）", "type": "float",
     "min": 0.0, "max": 120.0, "step": 1.0, "default": 0.0},
    {"key": "ts", "label": "干燥开始龄期 ts (d)", "type": "float",
     "min": 0.0, "max": 10000.0, "step": 1.0, "default": 0.0},
    {"key": "ecs", "label": "自由收缩应变 εcs（正=缩短；0=不计）", "type": "float",
     "min": 0.0, "max": 1e-2, "step": 1e-5, "default": 0.0, "format": "%.4g"},
)


def _apply_creep(model: Any, v: dict[str, Any]) -> str:
    mode = str(v.get("mode") or "CURVE")
    model.creep_chi = _num(v.get("chi"), 0.8)
    if mode == "PHI":
        model.creep_phi = _num(v.get("phi"))
        bits = f"PHI={model.creep_phi:g}"
    elif mode == "JTG":
        model.creep_rh = _num(v.get("rh"))
        model.creep_h = _num(v.get("h_th"))
        model.creep_fcm = _num(v.get("fcm"))
        model.creep_t0 = _num(v.get("t0"), 7.0)
        bits = (f"RH={model.creep_rh:g}% H={model.creep_h:g}mm "
                f"FCM={model.creep_fcm:g}MPa T0={model.creep_t0:g}d")
    else:
        model.creep_phi0 = _num(v.get("phi0"))
        model.creep_t0 = _num(v.get("t0"), 7.0)
        model.creep_beta_h = _num(v.get("beta_h"), 700.0)
        model.creep_power = _num(v.get("power"), 0.3)
        bits = (f"PHI0={model.creep_phi0:g} T0={model.creep_t0:g}d "
                f"BETAH={model.creep_beta_h:g} POWER={model.creep_power:g}")
    if _num(v.get("ts")) > 0:
        model.shrinkage_ts = _num(v.get("ts"))
    if _num(v.get("ecs")) > 0:
        model.shrinkage_ecs = _num(v.get("ecs"))
    return bits + f"；CHI={model.creep_chi:g}"


def _check_creep(model: Any, v: dict[str, Any]) -> list[str]:
    errs: list[str] = []
    mode = str(v.get("mode") or "CURVE")
    if mode == "PHI" and _num(v.get("phi")) <= 0:
        errs.append("徐变收缩：单一系数口径下 φ 必须大于 0")
    if mode == "CURVE" and _num(v.get("phi0")) <= 0:
        errs.append("徐变收缩：曲线口径下名义徐变系数 φ0 必须大于 0")
    if mode == "JTG":
        if _num(v.get("rh")) <= 0 or _num(v.get("fcm")) <= 0:
            errs.append("徐变收缩：JTG 口径需要环境湿度 RH 与 fcm")
        if _num(v.get("h_th")) <= 0 and not any(
                r.HTH > 0 for r in getattr(model, "reals", [])):
            errs.append("徐变收缩：JTG 口径需要理论厚度（填 h 或给实常数 HTH）")
    if not getattr(model, "stages", None) and mode != "PHI":
        # 没有阶段就没有龄期维度：曲线口径只会退化成单一系数。
        errs.append(
            "徐变收缩：模型没有施工阶段，按龄期的曲线口径没有时间维度可积；"
            "请改用「单一徐变系数」口径，或改用带阶段的施工模型")
    return errs


# ---- 7. 带约束成桥目标索力优化（OPTIMIZE=1） -----------------------------

_OPT_FIELDS = (
    {"key": "objective", "label": "优化目标", "type": "choice",
     "choices": ("MINMAXM", "MINENERGY"), "default": "MINMAXM",
     "fmt": {"MINMAXM": "最小化最大弯矩", "MINENERGY": "最小弯曲能"}},
    {"key": "t_max", "label": "索力上限 TMAX (N；0=不写)", "type": "float",
     "min": 0.0, "max": 1e10, "step": 1e5, "default": 0.0, "format": "%.4g"},
    {"key": "deck_min", "label": "体系守卫：索承担桥面恒载最小份额", "type": "float",
     "min": 0.0, "max": 1.0, "step": 0.05, "default": 0.0},
    {"key": "deck_max", "label": "体系守卫：索承担桥面恒载最大份额", "type": "float",
     "min": 0.0, "max": 2.0, "step": 0.05, "default": 0.0},
    {"key": "adj_max", "label": "体系守卫：同跨相邻索力比上限", "type": "float",
     "min": 0.0, "max": 5.0, "step": 0.05, "default": 0.0},
)


def _apply_opt(model: Any, v: dict[str, Any]) -> str:
    cb = _cable(model)
    cb.optimize = True
    cb.opt_objective = str(v.get("objective") or "MINMAXM")
    if _num(v.get("t_max")) > 0:
        cb.opt_t_max = _num(v.get("t_max"))
    tri = [_num(v.get(k)) for k in ("deck_min", "deck_max", "adj_max")]
    if all(x > 0 for x in tri):
        cb.sys_deck_min, cb.sys_deck_max, cb.sys_adj_max = tri
        cb.sys_guard = True
    return (f"OPTIMIZE=1（目标 {cb.opt_objective}"
            + (f"，TMAX={cb.opt_t_max:.4g} N" if cb.opt_t_max else "")
            + ("，体系守卫三条已开" if cb.sys_guard else "") + "）")


def _check_opt(model: Any, v: dict[str, Any]) -> list[str]:
    errs: list[str] = []
    cb = _cable(model)
    if cb is None:
        return ["目标索力优化：当前模型没有索承体系成桥态工况（`*CABLE_BRIDGE`）"]
    if cb.system:
        errs.append("目标索力优化：悬索桥（system 非空）索力由找形确定，"
                    "内核会告警后忽略 OPTIMIZE=1；请改用斜拉桥")
    if not cb.cables:
        errs.append("目标索力优化：成桥态工况没有索列表，优化变量为空")
    if cb.mode == "STATIC":
        errs.append("目标索力优化：MODE=STATIC 不消费目标索力 T*，"
                    "优化照写段但结果不变；请改用 COMPLETION / TENSION")
    tri = [_num(v.get(k)) for k in ("deck_min", "deck_max", "adj_max")]
    if any(x > 0 for x in tri) and not all(x > 0 for x in tri):
        errs.append("目标索力优化：体系守卫三条判据必须同时给或全不给"
                    "（只给一两条时另两条走内核默认，报告里的判定口径说不清）")
    if all(x > 0 for x in tri) and tri[0] > tri[1]:
        errs.append("目标索力优化：索承担桥面恒载的最小份额大于最大份额，"
                    "区间为空，体系判据必然全部拒绝")
    if _num(v.get("t_max")) > 0 and cb.min_tension_abs > _num(v.get("t_max")):
        errs.append("目标索力优化：MINABS 大于 TMAX，索力箱约束不可行")
    return errs


# ---- 8. 索承体系求解模式与迭代（MODE / MAXLENITER / SENSITIVITY / COOP） --

_CABLE_FIELDS = (
    {"key": "mode", "label": "成桥态求解模式", "type": "choice",
     "choices": ("COMPLETION", "TENSION"), "default": "COMPLETION",
     "fmt": {"COMPLETION": "几何闭合找形（默认；目标索力由最小能量定）",
             "TENSION": "给定目标索力 + 索长迭代（T* 写回 *CABLE）"}},
    {"key": "max_len_iter", "label": "索长迭代上限 MAXLENITER（0=内核默认 15）",
     "type": "int", "min": 0, "max": 500, "step": 1, "default": 0},
    {"key": "sensitivity", "label": "灵敏度口径 SENSITIVITY（仅 COMPLETION）",
     "type": "choice", "choices": ("", "LOWRANK", "FULL", "FIXEDPOINT"),
     "default": "", "fmt": {"": "内核默认（LOWRANK）"}},
    {"key": "coop_find", "label": "协作体系定点迭代 COOP_FIND=1", "type": "bool",
     "default": False},
    {"key": "coop_max", "label": "COOP_FIND_MAX（0=内核默认 16）", "type": "int",
     "min": 0, "max": 200, "step": 1, "default": 0},
)


def _apply_cable(model: Any, v: dict[str, Any]) -> str:
    cb = _cable(model)
    cb.mode = str(v.get("mode") or "COMPLETION")
    if int(_num(v.get("max_len_iter"))) > 0:
        cb.max_len_iter = int(_num(v.get("max_len_iter")))
    if str(v.get("sensitivity") or ""):
        cb.sensitivity = str(v.get("sensitivity"))
    if _flag(v.get("coop_find")):
        cb.coop_find = True
        if int(_num(v.get("coop_max"))) > 0:
            cb.coop_find_max = int(_num(v.get("coop_max")))
    bits = [f"MODE={cb.mode}"]
    if cb.max_len_iter:
        bits.append(f"MAXLENITER={cb.max_len_iter}")
    if cb.sensitivity:
        bits.append(f"SENSITIVITY={cb.sensitivity}")
    if cb.coop_find:
        bits.append(f"COOP_FIND=1（上限 {cb.coop_find_max or 16}）")
    return "、".join(bits)


def _check_cable(model: Any, v: dict[str, Any]) -> list[str]:
    errs: list[str] = []
    cb = _cable(model)
    if cb is None:
        return ["索承体系求解模式：当前模型没有 `*CABLE_BRIDGE` 工况"]
    mode = str(v.get("mode") or "COMPLETION")
    if int(_num(v.get("max_len_iter"))) > 0 and mode != "TENSION":
        errs.append("索承体系求解模式：MAXLENITER 只对 MODE=TENSION 生效"
                    "（内核把它传给索长迭代上限）；当前模式是 "
                    f"{mode}，这个键会被忽略。COMPLETION 请用 MAXITER")
    if str(v.get("sensitivity") or "") and mode != "COMPLETION":
        errs.append("索承体系求解模式：SENSITIVITY 只在 MODE=COMPLETION 上设置；"
                    f"当前模式是 {mode}，该键会被忽略")
    if _flag(v.get("coop_find")) and not getattr(cb, "cooperative", False):
        errs.append("索承体系求解模式：COOP_FIND 只在协作体系"
                    "（SYSTEM=COOP，cooperative=True）下生效")
    if mode == "TENSION" and cb.system:
        errs.append("索承体系求解模式：悬索桥的索力由找形确定，不走"
                    "「给定目标索力 + 索长迭代」；MODE=TENSION 请用于斜拉桥")
    return errs


# ---- 9. 材料非线性本构（MATKIND，逐实常数） ------------------------------

_MATNL_FIELDS = (
    {"key": "mode", "label": "本构", "type": "choice",
     "choices": ("STEEL", "CONCRETE"), "default": "STEEL",
     "fmt": {"STEEL": "理想弹塑性（需 fy）",
             "CONCRETE": "受拉开裂退出（需 ft）"}},
    {"key": "fy", "label": "屈服强度 fy (Pa)", "type": "float",
     "min": 0.0, "max": 2e9, "step": 1e7, "default": 0.0, "format": "%.4g"},
    {"key": "ft", "label": "抗拉强度 ft (Pa)", "type": "float",
     "min": 0.0, "max": 2e8, "step": 1e6, "default": 0.0, "format": "%.4g"},
    {"key": "nfy", "label": "纤维网格数（沿 y；0=内核默认 8）", "type": "int",
     "min": 0, "max": 64, "step": 1, "default": 0},
    {"key": "nfz", "label": "纤维网格数（沿 z；0=内核默认 4）", "type": "int",
     "min": 0, "max": 64, "step": 1, "default": 0},
)


def _apply_matnl(model: Any, v: dict[str, Any]) -> str:
    mode = str(v.get("mode") or "STEEL").upper()
    reals = _beam_reals(model)
    for r in reals:
        r.MATKIND = mode
        if _num(v.get("fy")) > 0:
            r.MATFY = _num(v.get("fy"))
        if _num(v.get("ft")) > 0:
            r.MATFT = _num(v.get("ft"))
        if int(_num(v.get("nfy"))) > 0:
            r.MATNFY = int(_num(v.get("nfy")))
        if int(_num(v.get("nfz"))) > 0:
            r.MATNFZ = int(_num(v.get("nfz")))
    return (f"MATKIND={mode} 施加到 {len(reals)} 个梁实常数"
            + (f"，fy={_num(v.get('fy')):.4g} Pa" if _num(v.get("fy")) else "")
            + (f"，ft={_num(v.get('ft')):.4g} Pa" if _num(v.get("ft")) else ""))


def _check_matnl(model: Any, v: dict[str, Any]) -> list[str]:
    errs: list[str] = []
    mode = str(v.get("mode") or "STEEL").upper()
    if mode == "STEEL" and _num(v.get("fy")) <= 0:
        errs.append("材料非线性：STEEL 本构必须给屈服强度 fy（内核 MATFY=0 会"
                    "按弹性算，等于没开）")
    if mode == "CONCRETE" and _num(v.get("ft")) <= 0:
        errs.append("材料非线性：CONCRETE 本构必须给抗拉强度 ft（受拉开裂阈值）")
    if not _beam_reals(model):
        errs.append("材料非线性：模型里没有被梁单元引用的实常数")
    # MATKIND 只在**共转列式非线性**链路（`fem_3d_nl` 的纤维截面）被消费：
    # 索承体系成桥态（`*CABLE_BRIDGE`）与悬臂施工斜拉桥的非线性阶段
    # （`stage_nl`）。**普通梁桥/单梁即使有 `*STAGE` 也走线性阶段内核**
    # （grillage3d），那里读到 MATKIND 也不装配——"有阶段 = 会生效"是错的
    # 判据，会放过整整一类静默不生效。
    if _cable(model) is None:
        errs.append(
            "材料非线性：只有索承体系成桥态（`*CABLE_BRIDGE`，共转列式）会消费 "
            "MATKIND；普通梁桥/单梁即使有 `*STAGE` 也走线性阶段内核，纤维截面"
            "根本不会构造（MATKIND 写了静默不生效）。悬臂施工斜拉桥请同时打开"
            "几何参数里的「非线性阶段」（走 stage_nl）")
    return errs


# ---- 10. 车行道面影响面（*LANE_SURFACE_3D + *INFLUENCE_3D） ---------------

_SURF_FIELDS = (
    {"key": "x_nodes", "label": "纵向节点（行车方向，可连号 1-45）", "type": "text",
     "default": "", "help": "按行车方向排列；与横向节点组成的每个交点处必须"
                           "真实存在节点（内核按坐标定位）"},
    {"key": "y_nodes", "label": "横向节点（定义车道宽向）", "type": "text",
     "default": "", "help": "至少 1 个。横向取最不利 = 影响面横向包络"},
    {"key": "target", "label": "响应目标 node:dof（dof 3=竖向）", "type": "text",
     "default": "", "help": "如 23:3；多个目标内核写同一个 CSV，只保留最后一个"},
    {"key": "code", "label": "荷载规范（选规范则忽略 q/p）", "type": "choice",
     "choices": ("", "JTG_D60"), "default": "",
     "fmt": {"JTG_D60": "JTG D60 车道荷载（按跨径自动取 qk/Pk）"}},
    {"key": "q", "label": "均布荷载 q (N/m)", "type": "float",
     "min": 0.0, "max": 1.0e7, "step": 500.0, "default": 0.0, "format": "%.6g"},
    {"key": "p", "label": "集中荷载 P (N)", "type": "float",
     "min": 0.0, "max": 1.0e9, "step": 1.0e4, "default": 0.0, "format": "%.6g"},
    {"key": "dof", "label": "加载自由度", "type": "int",
     "min": 1, "max": 6, "step": 1, "default": 3},
    {"key": "reduction", "label": "多车道横向折减系数", "type": "float",
     "min": 0.05, "max": 1.0, "step": 0.01, "default": 1.0},
    {"key": "lane_count", "label": "横向设计车道数", "type": "int",
     "min": 1, "max": 12, "step": 1, "default": 1},
    {"key": "impact", "label": "冲击放大倍数 1+μ（1=内核按基频自动取）", "type": "float",
     "min": 0.5, "max": 3.0, "step": 0.01, "default": 1.0},
    {"key": "vehicles", "label": "实际轮位扫描工况 JSON（可选）", "type": "text",
     "default": "", "height": 150,
     "help": "留空 = 不扫描。JSON 数组，每项为一个 SurfaceVehicleCase 单工况，"
             "或 {\"name\":\"ML\",\"lanes\":[...]} 多车道独立纵向分组。"
             "单工况字段：name、axles[{load_N,dx_m,dy_m}]、step_x_m、step_y_m、"
             "scan_y、y_fixed_m/y_lo_m/y_hi_m、speed_mps、direction；"
             "可选接触面 contact_length_m/contact_width_m（同时 >0，m）与 "
             "contact_order（1~5 Gauss-Legendre 阶数，默认点轮位双线性插值）；"
             "只登记 Python 侧工况，不写 .dat。"},
)


def _parse_targets(text: Any) -> list[Any]:
    """`23:3,45:3` → `[Influence3D(23,3), ...]`（顺序保留，目标数不合并）。"""
    from model_spec_3d import Influence3D

    out: list[Any] = []
    for chunk in str(text or "").replace("，", ",").split(","):
        s = chunk.strip()
        if not s:
            continue
        a, sep, b = s.partition(":")
        if not sep:
            raise ValueError(f"响应目标「{s}」要写成 node:dof（如 23:3）")
        try:
            node, dof = int(a), int(b)
        except ValueError:
            raise ValueError(
                f"响应目标「{s}」不是 node:dof 形式的整数") from None
        if node <= 0:
            raise ValueError(f"响应目标「{s}」的节点号必须为正整数")
        if not 1 <= dof <= 6:
            raise ValueError(f"响应目标「{s}」的 dof={dof} 越界（1~6）")
        out.append(Influence3D(node=node, dof=dof))
    return out


def _surface_vehicle_cases_from_text(v: dict[str, Any]) -> list[Any]:
    """把 `vehicles` JSON 文本解析为 SurfaceVehicleCase / SurfaceLaneGroup 列表。

    只接受 JSON 数组，逐项校验；空串 / 空白 = 未请求（返回 []）。"""
    from influence_surface_2d import SurfaceVehicleCase
    import surface_load_3d as SL

    raw = v.get("vehicles")
    if raw is None:
        return []
    if isinstance(raw, str):
        text = raw.strip()
        if not text:
            return []
        try:
            obj = json.loads(text)
        except Exception as exc:  # noqa: BLE001
            raise ValueError(f"实际轮位工况 JSON 解析失败：{exc}") from exc
    else:
        obj = raw
    if not isinstance(obj, list):
        raise ValueError(
            "实际轮位工况必须是 JSON 数组（项为单工况对象或含 lanes 的多车道分组）")
    out: list[Any] = []
    for i, rec in enumerate(obj):
        if not isinstance(rec, dict):
            raise ValueError(f"实际轮位工况第 {i + 1} 项必须是 JSON 对象")
        try:
            if "lanes" in rec:
                out.append(SL.SurfaceLaneGroup.model_validate(rec))
            else:
                out.append(SurfaceVehicleCase.model_validate(rec))
        except Exception as exc:  # noqa: BLE001
            kind = "车道分组" if "lanes" in rec else "车辆工况"
            raise ValueError(f"实际轮位{kind}第 {i + 1} 项非法：{exc}") from exc
    return out


def _surface_vehicle_counts(cases: list[Any]) -> tuple[int, int, int, list[str]]:
    """(单工况数, 多车道分组数, 总车道数, 名称列表)，兼容对象和原始 dict。"""
    n_single = n_group = n_lanes = 0
    names: list[str] = []
    for c in cases:
        if isinstance(c, dict):
            name = str(c.get("name") or "?")
            lanes = c.get("lanes") if "lanes" in c else None
        else:
            name = str(getattr(c, "name", "?") or "?")
            lanes = getattr(c, "lanes", None)
        if lanes is not None:
            n_group += 1
            try:
                n_lanes += len(lanes)
            except TypeError:
                pass
        else:
            n_single += 1
            n_lanes += 1
        if name not in names:
            names.append(name)
    return n_single, n_group, n_lanes, names


def _build_surface(v: dict[str, Any]) -> Any:
    """按字段拼一个 `LaneSurface3D`（不挂模型；`apply` 与 `check` 共用）。"""
    from model_spec_3d import LaneSurface3D

    return LaneSurface3D(
        x_nodes=expand_ids(v.get("x_nodes"), "车行道面纵向节点"),
        y_nodes=expand_ids(v.get("y_nodes"), "车行道面横向节点"),
        q=_num(v.get("q")),
        p=_num(v.get("p")),
        dof=int(_num(v.get("dof"), 3)),
        reduction=_num(v.get("reduction"), 1.0),
        lane_count=int(_num(v.get("lane_count"), 1)),
        impact=_num(v.get("impact"), 1.0),
        code=str(v.get("code") or "").strip().upper(),
    )


def _apply_surface(model: Any, v: dict[str, Any]) -> str:
    surf = _build_surface(v)
    tgts = _parse_targets(v.get("target"))
    vehicles = _surface_vehicle_cases_from_text(v)
    model.lane_surface = surf
    # `*INFLUENCE_3D` 是**影响线与影响面共用的响应目标表**：梁格建造器默认
    # 就带一条（给活载包络用）。直接 `model.influences = tgts` 会把它顶掉，
    # 勾了影响面就把活载包络算坏——所以**保留原有目标、把新目标追加在后**
    # （内核每个目标写同一个 `_surface.csv`，只保留最后一个，追加在后才轮到
    # 我们这次要看的目标）。
    old = list(getattr(model, "influences", []) or [])
    seen = {(t.node, t.dof) for t in old}
    added = [t for t in tgts if (t.node, t.dof) not in seen]
    model.influences = old + added
    # 实际轮位扫描工况（Python-only，不写 .dat）；留空会清掉旧工况。
    model.surface_vehicle_cases = vehicles
    load = ("JTG D60 车道荷载" if surf.code
            else f"q={surf.q:g} N/m、P={surf.p:g} N")
    txt = (f"网格 {len(surf.x_nodes)} 纵向 × {len(surf.y_nodes)} 横向 = "
           f"{len(surf.x_nodes) * len(surf.y_nodes)} 个格点；{load}；"
           f"加载 DOF{surf.dof}；响应目标 原 {len(old)} 个"
           + (f" + 追加 {len(added)} 个" if added else "（未填新目标，沿用原有）")
           + (f"；共 {len(old) + len(added)} 个目标逐个各跑一次、全部取得"
              if len(old) + len(added) > 1 else ""))
    if vehicles:
        n_s, n_g, n_l, names = _surface_vehicle_counts(vehicles)
        txt += (f"；实际轮位扫描 {len(vehicles)} 项（单工况 {n_s}、独立车道分组 "
                f"{n_g}，共 {n_l} 条车道；" + "、".join(names[:4])
                + (" 等" if len(names) > 4 else "") + "；不写 .dat）")
    return txt


def _check_surface(model: Any, v: dict[str, Any]) -> list[str]:
    errs: list[str] = []
    try:
        surf = _build_surface(v)
        tgts = _parse_targets(v.get("target"))
    except ValueError as e:
        return [f"车行道面：{e}"]
    try:
        _surface_vehicle_cases_from_text(v)
    except ValueError as e:
        errs.append(f"实际轮位扫描：{e}")
    if len(surf.x_nodes) < 2:
        errs.append("车行道面：纵向节点至少 2 个（只有一个纵向位置的"
                    "「影响面」没有纵向维度）")
    if not tgts and not list(getattr(model, "influences", []) or []):
        errs.append("车行道面：必须给至少一个响应目标（node:dof，dof 3=竖向）；"
                    "模型里也没有可沿用的 *INFLUENCE_3D")
    if not surf.code and not surf.q and not surf.p:
        errs.append("车行道面：既没选规范也没给 q/p，荷载恒为 0、影响面全为零")
    # 网格完整性交给模型层的同一段判据（临时挂上、查完就还原——面板每帧都
    # 调 check()，不能留下模型状态）。
    _old = getattr(model, "lane_surface", None)
    try:
        model.lane_surface = surf
        _e, _w = model._lane_surface_check()
        errs.extend(_e)
    except Exception:                                  # noqa: BLE001
        pass
    finally:
        model.lane_surface = _old
    return errs


# ---- 11. B-6 主线：3D 阶段预应力高级验算（全部 opt-in，默认关） ----------


def _stage_prestress_rows(model: Any) -> list[tuple[Any, Any]]:
    """全部（阶段, 束）对；无阶段或无阶段束时为空。"""
    return [(st, ps) for st in (getattr(model, "stages", None) or [])
            for ps in (getattr(st, "prestress", None) or [])]


def _apply_stage_flag(model: Any, attr: str, value: Any) -> str:
    n = 0
    for st in (getattr(model, "stages", None) or []):
        setattr(st, attr, value)
        n += 1
    return f"{n} 阶段 {attr}={value}"


def _apply_stage_evolve(model: Any, v: dict[str, Any]) -> str:
    n = 0
    for loss in (getattr(model, "prestress_losses", None) or {}).values():
        loss.stage_evolve = True
        n += 1
    return f"{n} 项分项损失表 stage_evolve=True（STAGEEVOL=1 龄期演化 σl6）"


def _check_stage_evolve(model: Any, v: dict[str, Any]) -> list[str]:
    errs: list[str] = []
    if not (getattr(model, "stages", None) or []):
        errs.append("STAGEEVOL=1 只对 3D 阶段模型有意义：当前模型没有 *STAGE")
    losses = getattr(model, "prestress_losses", None) or {}
    if not losses:
        errs.append("STAGEEVOL=1 需要 *PRESTRESS_LOSS 分项损失表（LOSSREF=）："
                    "当前模型没有损失表，总损失比 LOSS= 路径不支持龄期演化")
        return errs
    not_final = [f"表{i}" for i, loss in losses.items()
                 if not getattr(loss, "final_effective", False)]
    if not_final:
        errs.append("STAGEEVOL=1 要求损失表启用最终有效预应力口径"
                    "（FINAL=1）：未启用 " + "、".join(not_final[:4]))
    return errs


def _apply_secondary(model: Any, v: dict[str, Any]) -> str:
    return _apply_stage_flag(model, "secondary", True) + "（SECONDARY=1 主次弯矩分离）"


def _check_secondary(model: Any, v: dict[str, Any]) -> list[str]:
    errs: list[str] = []
    if not _stage_prestress_rows(model):
        errs.append("SECONDARY=1 需要阶段预应力束（PRESTRESS=）：当前模型没有")
    return errs


def _apply_couple(model: Any, v: dict[str, Any]) -> str:
    ey = _num(v.get("ey"))
    n = 0
    for st in (getattr(model, "stages", None) or []):
        st.couple = True
        if ey != 0.0:
            for ps in (st.prestress or []):
                ps.ey = ey
        n += 1
    return (f"{n} 阶段 couple=True（COUPLE=1 平行轴并入）"
            + (f"，束竖向偏心 EY={ey:g} m" if ey != 0.0 else ""))


def _check_couple(model: Any, v: dict[str, Any]) -> list[str]:
    errs: list[str] = []
    rows = _stage_prestress_rows(model)
    if not rows:
        errs.append("COUPLE=1 需要阶段预应力束（PRESTRESS=）：当前模型没有")
        return errs
    no_ap = [f"S{st.id} P{i + 1}" for i, (st, ps) in enumerate(rows)
             if not (getattr(ps, "Ap", 0.0) > 0 and getattr(ps, "Ep", 0.0) > 0)]
    if no_ap:
        errs.append("COUPLE=1 要求每束给 AP=（m²）与 EP=（Pa）束面积与弹模："
                    "缺 " + "、".join(no_ap[:4]))
    return errs


def _apply_bond(model: Any, v: dict[str, Any]) -> str:
    lb, s0, su = (_num(v.get("bond_l")), _num(v.get("bond_s0")),
                  _num(v.get("bond_su")))
    n = auto = 0
    for st in (getattr(model, "stages", None) or []):
        if not getattr(st, "couple", False):
            st.couple = True          # 内核要求 BOND=1 与 COUPLE=1 同用
            auto += 1
        st.bond = True
        st.bond_l, st.bond_s0, st.bond_su = lb, s0, su
        n += 1
    return (f"{n} 阶段 bond=True（BOND=1 粘结滑移—开裂耦合）"
            f" Lb={lb:g} s0={s0:g} su={su:g}"
            + (f"；{auto} 阶段未启用 COUPLE=1，已按内核要求自动启用"
               if auto else ""))


def _check_bond(model: Any, v: dict[str, Any]) -> list[str]:
    errs: list[str] = []
    if not _stage_prestress_rows(model):
        errs.append("BOND=1 需要阶段预应力束（PRESTRESS=）：当前模型没有")
    lb, s0, su = (_num(v.get("bond_l")), _num(v.get("bond_s0")),
                  _num(v.get("bond_su")))
    if lb <= 0:
        errs.append("BONDL（锚固长度 m）必须 > 0")
    if not (0 < s0 < su):
        errs.append("双线性拐点必须 0 < BONDS0 < BONDSU")
    # 内核要求至少一根梁单元的实常数声明 MATKIND=CONCRETE + MATFT>0
    # （受拉开裂本构判据）。材料语义属于模型定义，预检如实拒绝并给指引，
    # 不替用户改材料。
    reals = getattr(model, "reals", None) or []
    conc = [r.id for r in reals
            if str(getattr(r, "MATKIND", "") or "") == "CONCRETE"
            and getattr(r, "MATFT", 0.0) > 0]
    if not conc:
        errs.append("BOND=1 需要受拉开裂本构判据：请在梁格实常数（RealConst3D）"
                    "里声明 MATKIND=CONCRETE 并给 MATFT>0（混凝土抗拉强度 Pa），"
                    "当前模型没有任何实常数声明")
    return errs


def _apply_crack_hist(model: Any, v: dict[str, Any]) -> str:
    stages = list(getattr(model, "stages", None) or [])
    lb = _num(v.get("bond_l"), 1.5)
    s0 = _num(v.get("bond_s0"), 5e-4)
    su = _num(v.get("bond_su"), 4e-3)
    n = auto = 0
    for st in stages:
        if not getattr(st, "bond", False):
            # CRACKHIST=1 消费 BOND=1 的滑移/η 链路；未勾「粘结滑移—开裂
            # 耦合」时按本条目参数自动启用（消息如实注明）。
            st.couple = True
            st.bond = True
            st.bond_l, st.bond_s0, st.bond_su = lb, s0, su
            auto += 1
        if st is not stages[0]:
            st.crack_hist = True
            n += 1
    return (f"首阶段之后的 {n} 阶段 crack_hist=True（CRACKHIST=1 累计裂缝包络）"
            + (f"；{auto} 阶段未启用 BOND=1，已按本条目参数自动启用"
               "（Lb/s0/su 同步写入）" if auto else ""))


def _check_crack_hist(model: Any, v: dict[str, Any]) -> list[str]:
    errs: list[str] = []
    stages = list(getattr(model, "stages", None) or [])
    if len(stages) < 2:
        errs.append("CRACKHIST=1 需要至少两个阶段（首阶段之后的阶段才启用累计包络）")
    reals = getattr(model, "reals", None) or []
    conc = [r.id for r in reals
            if str(getattr(r, "MATKIND", "") or "") == "CONCRETE"
            and getattr(r, "MATFT", 0.0) > 0]
    if not conc:
        errs.append("CRACKHIST=1 依赖 BOND=1 的开裂本构：请在梁格实常数"
                    "（RealConst3D）里声明 MATKIND=CONCRETE 并给 MATFT>0")
    return errs


def _apply_cable_live(model: Any, v: dict[str, Any]) -> str:
    cb = _cable(model)
    cb.live_state = True
    return "cable_bridge.live_state=True（*CABLE_BRIDGE LIVE_STATE=1 逐车道并发影响线）"


def _check_cable_live(model: Any, v: dict[str, Any]) -> list[str]:
    errs: list[str] = []
    if _cable(model) is None:
        errs.append("LIVE_STATE=1 只对 *CABLE_BRIDGE 索承模型有意义")
    if not (getattr(model, "lanes", None) or []):
        errs.append("LIVE_STATE=1 至少要定义一条 *LANE_3D 车道（当前模型没有 lanes）")
    return errs


_STAGE_EVOLVE_FIELDS: tuple[dict[str, Any], ...] = ()
_SECONDARY_FIELDS: tuple[dict[str, Any], ...] = ()
_COUPLE_FIELDS = (
    {"key": "ey", "label": "竖向偏心 EY（m，形心上方为正，0=只用竖向平行轴）",
     "type": "float", "default": 0.0, "min": -2.0, "max": 2.0},
)
_BOND_FIELDS = (
    {"key": "bond_l", "label": "锚固长度 BONDL（m）", "type": "float",
     "default": 1.5, "min": 0.05, "max": 50.0},
    {"key": "bond_s0", "label": "双线性拐点 BONDS0（m）", "type": "float",
     "default": 5e-4, "min": 1e-6, "max": 0.1},
    {"key": "bond_su", "label": "滑移上限 BONDSU（m）", "type": "float",
     "default": 4e-3, "min": 1e-6, "max": 0.5},
)
_CRACK_FIELDS = (
    {"key": "bond_l", "label": "锚固长度 BONDL（m，自动启用 BOND 时使用）",
     "type": "float", "default": 1.5, "min": 0.05, "max": 50.0},
    {"key": "bond_s0", "label": "双线性拐点 BONDS0（m）", "type": "float",
     "default": 5e-4, "min": 1e-6, "max": 0.1},
    {"key": "bond_su", "label": "滑移上限 BONDSU（m）", "type": "float",
     "default": 4e-3, "min": 1e-6, "max": 0.5},
)
_CABLE_LIVE_FIELDS: tuple[dict[str, Any], ...] = ()


SPECS: tuple[OptIn, ...] = (
    OptIn(key="temperature", label="温度荷载", group="荷载",
          summary="均匀温差 + 逐单元温度组（UNIFORM/GRADIENT），走 `*TEMPERATURE` / "
                  "`*ELEMENT_TEMPERATURE`，热膨胀系数与截面高写进 `*R` 的 ALPHA/H",
          fields=_TEMP_FIELDS, apply=_apply_temp, check=_check_temp,
          switch=("*TEMPERATURE", "*ELEMENT_TEMPERATURE"), outputs=("beam",),
          report="温度作用", needs_stage_free=True,
          boundary="只给等效热荷载（杆系），不做板壳温度应力；梯度温度按 H 线性，"
                   "不是规范温度梯度曲线（规范折线在高级输入工作台「日照温度梯度」中设置）。"
                   "**只在无阶段线性模型上有效**：3D 阶段模型"
                   "内核直接拒绝温度段，索承非线性内核整个忽略它——所以本项对 3D "
                   "建造器产出的模型不出现（脚本里直接对 ModelSpec3D 设字段可用）"),
    OptIn(key="shear3d", label="Timoshenko 剪切变形", group="单元",
          summary="`SHEAR3D` 总开关 + 有效剪切面积 ASY/ASZ 或修正系数 KY/KZ，"
                  "`*SHEAR3D` 段",
          fields=_SHEAR_FIELDS, apply=_apply_shear, check=_check_shear,
          switch=("*SHEAR3D",), outputs=("shear3d",),
          report="剪切变形（Timoshenko）",
          boundary="只改梁的剪切刚度；剪切面积取自输入，不是规范 κ 自动值；"
                   "明细需另跑 example_3d_report --shear3d-detail"),
    OptIn(key="stability", label="非线性稳定全过程", group="非线性",
          summary="`STABILITY=1`：球面弧长法追踪荷载–位移全过程，出 λ(s) 曲线与"
                  "极值点；可选出参考构形/成桥态/施工阶段基准",
          fields=_STAB_FIELDS, apply=_apply_stab, check=_check_stab,
          switch=("STABILITY=1",), outputs=("stability",),
          report="非线性稳定全过程", needs_cable=True,
          kinds=KINDS_CABLE,
          boundary="λ 是参考荷载放大倍数，不是规范稳定安全系数；不含材料非线性"
                   "（除非另开 MATKIND）与初始缺陷（除非给 ψ）"),
    OptIn(key="ce", label="约束方程", group="单元",
          summary="`*CE + *CE_PARAMETER`：罚函数约束 Σci·ui=b，用于索鞍顶推、"
                  "相对位移与主从约束",
          fields=_CE_FIELDS, apply=_apply_ce, check=_check_ce,
          switch=("*CE",), report="约束方程",
          boundary="罚函数法固有误差约 1e-4（放大罚系数后误差同步变小）；"
                   "不是 Lagrange 精确约束"),
    OptIn(key="k0", label="无应力曲率 κ0", group="单元",
          summary="单元级 `K0Y=/K0Z=` 制造曲率 + 龄期 `K0T=`，可与徐变耦合"
                  "（`K0COUPLE=1`）",
          fields=_K0_FIELDS, apply=_apply_k0, check=_check_k0,
          switch=("K0Y=", "K0Z=", "K0COUPLE=1"), report="无应力曲率",
          boundary="一阶几何近似；κ0 由输入给定，不从实测线形反算（反算走 "
                   "curvature_from_profile）"),
    OptIn(key="creep", label="徐变收缩", group="材料",
          summary="`*CREEP`：单一系数 / 龄期曲线 / JTG 3362 附录 C.2.1 三种口径，"
                  "含收缩应变与干燥龄期",
          fields=_CREEP_FIELDS, apply=_apply_creep, check=_check_creep,
          switch=("*CREEP",), report="徐变收缩",
          boundary="按龄期的曲线口径需要施工阶段提供时间轴；不是 AEMM 逐步积分"),
    OptIn(key="optimize", label="带约束目标索力优化", group="索承体系",
          summary="`OPTIMIZE=1` + 目标函数 + 索力上限 + 体系守卫三条，内核产出 T* "
                  "并写回索力",
          fields=_OPT_FIELDS, apply=_apply_opt, check=_check_opt,
          switch=("OPTIMIZE=1",), outputs=("cable_opt",),
          report="带约束成桥目标索力优化", needs_cable=True, kinds=KINDS_CABLE,
          boundary="优化目标是线性化弯矩/弯曲能，不是规范成桥优化；"
                   "守卫拒绝时内核保留原索力，逐索表只是过程量"),
    OptIn(key="matnl", label="材料非线性本构", group="材料",
          summary="逐实常数 `MATKIND=STEEL|CONCRETE` + 屈服/抗拉强度与纤维网格，"
                  "内核按**等效矩形**纤维截面装配（h=√(12Iz/A)、b=√(12Iy/A)）",
          fields=_MATNL_FIELDS, apply=_apply_matnl, check=_check_matnl,
          switch=("MATKIND=",), report="材料非线性", needs_cable=True,
          kinds=KINDS_CABLE,
          boundary="只覆盖 BEAM 的**矩形等效**纤维截面（STEEL 理想弹塑性 / "
                   "CONCRETE 受拉开裂退出）：非矩形截面也能算，但内核把 A/Iy/Iz "
                   "反推成等面积矩形、截面真实轮廓被丢弃（翼缘集中面积摊到全高），"
                   "塑性铰弯矩与屈服顺序有偏差；报告里给出等效矩形尺寸供核对。"
                   "不是通用弹塑性壳/实体本构，也不做压碎软化"),
    OptIn(key="cable_mode", label="成桥态模式与迭代", group="索承体系",
          summary="`MODE=COMPLETION|TENSION`、索长迭代上限 `MAXLENITER`、"
                  "灵敏度口径 `SENSITIVITY`、协作定点迭代 `COOP_FIND`",
          fields=_CABLE_FIELDS, apply=_apply_cable, check=_check_cable,
          switch=("MAXLENITER=", "SENSITIVITY=", "MODE=TENSION", "COOP_FIND=1"), outputs=("cable_length",),
          report="索长迭代与成桥态几何闭合", needs_cable=True, kinds=KINDS_CABLE,
          boundary="COMPLETION 的目标索力由最小能量定、TENSION 用给定 T*；"
                   "两种模式的迭代控制量与判据不同，不能混读"),
    OptIn(key="lane_surface", label="车行道面影响面", group="荷载",
          summary="`*LANE_SURFACE_3D` 纵向×横向规则网格 + `*INFLUENCE_3D` 响应"
                  "目标：每个纵向位置取横向最不利，出影响面控制值表；可选填"
                  "实际轮位车辆 JSON（单工况或多车道独立纵向分组）",
          fields=_SURF_FIELDS, apply=_apply_surface, check=_check_surface,
          switch=("*LANE_SURFACE_3D", "*INFLUENCE_3D"),
          outputs=("influence_surface",), report="车行道面影响面",
          boundary="影响面是**单位荷载**在网格交点处引起的响应增量（柔度量纲，"
                   "要乘实际车道荷载才是内力/位移），不是设计包络；多目标时"
                   "逐个目标各跑一次（内核每目标写同一个 surface CSV），结果"
                   "各自成表、模板与单目标相同；网格交点必须真实存在"
                   "节点（内核按坐标定位，不会插值）；实际轮位车辆工况只存"
                   "Python 模型、不写 .dat，按已算 η 逐目标扫描（点轮位双线性"
                   "插值），不含轮迹面积分/车桥耦合，不自动判定承载力或裂缝"),
    OptIn(key="stage_evolve", label="阶段束龄期演化（B-6a）", group="材料",
          summary="`STAGEEVOL=1`：全部阶段预应力束按阶段 TIME 龄期演化收缩徐变"
                  "损失 σl6（附录 C 显式龄期），后续阶段以 ΔPe 增量荷载更新已张拉束",
          fields=_STAGE_EVOLVE_FIELDS, apply=_apply_stage_evolve,
          check=_check_stage_evolve, switch=("STAGEEVOL=1",),
          outputs=("stage_prestress",), report="阶段束龄期演化",
          boundary="要求 FINAL=1/C2D=1/全部阶段 TIME>0 且不倒退（内核校验）；"
                   "不建立真实钢束单元"),
    OptIn(key="secondary", label="主次弯矩分离（B-6）", group="材料",
          summary="`SECONDARY=1`：每阶段真跑「仅本阶段预应力等效荷载」工况回算 "
                  "M_r，逐梁端输出 M_1=Σ(−Pe·e_pn)、M_p2=M_r−M_1（JTG 3362 §6.1.6）",
          fields=_SECONDARY_FIELDS, apply=_apply_secondary,
          check=_check_secondary, switch=("SECONDARY=1",),
          outputs=("stage_prestress_secondary",), report="主次弯矩分离",
          boundary="Mr 只含本阶段预应力等效荷载，不含外荷载与累计效应；"
                   "与 COUPLE=1 的水平偏心（EY/EYPROFILE）互斥"),
    OptIn(key="couple", label="组合截面协同刚度（B-6b/c）", group="材料",
          summary="`COUPLE=1`：阶段束按平行轴并入 EA/EIy（EA=Eeff·A+ΣEp·Ap）；"
                  "可另给常量竖向偏心 EY 再并入 EIz/GJ（水平/扭转协同）",
          fields=_COUPLE_FIELDS, apply=_apply_couple, check=_check_couple,
          switch=("COUPLE=1",), outputs=("stage_section_stiffness",),
          report="组合截面协同刚度",
          boundary="要求每束给 AP=（m²）与 EP=（Pa）；只并入活跃钢束组合刚度，"
                   "不虚构普通钢筋项；混凝土 E/G 按 Eeff(t) 同步折减"),
    OptIn(key="bond", label="粘结滑移—开裂耦合（B-6d）", group="材料",
          summary="`BOND=1`：8×4 Gauss 纤维开裂比 ρcr + 双线性 bond-slip"
                  "（s=Lb·ρcr·σp/Ep，η 三段式），固定点迭代折减钢束组合刚度",
          fields=_BOND_FIELDS, apply=_apply_bond, check=_check_bond,
          switch=("BOND=1", "COUPLE=1"), outputs=("stage_bond_slip",),
          report="粘结滑移—开裂耦合",
          boundary="在 COUPLE=1 基础上生效；要求 0<BONDS0<BONDSU；"
                   "唯象平均滑移折减，不含疲劳 S-N 与钢筋屈服"),
    OptIn(key="crack_hist", label="累计裂缝历史（B-6e）", group="材料",
          summary="`CRACKHIST=1`：受拉开裂不可逆——跨阶段按单元取即时 ρcr 的"
                  "累计包络（RHOHIST），后续阶段消费包络计算滑移与 η",
          fields=_CRACK_FIELDS, apply=_apply_crack_hist,
          check=_check_crack_hist, switch=("CRACKHIST=1", "BOND=1", "COUPLE=1"),
          outputs=("stage_bond_slip",), report="累计裂缝历史",
          boundary="未勾「粘结滑移—开裂耦合」时按本条目 BONDL/BONDS0/BONDSU "
                   "自动启用 BOND=1+COUPLE=1；只在首阶段之后的阶段生效；"
                   "循环荷载退化（疲劳 S-N）无输入数据源仍不在列"),
    OptIn(key="cable_live_state", label="索承全并发活载状态（B-7b）", group="索承体系",
          summary="`*CABLE_BRIDGE LIVE_STATE=1`：成桥态一致切线刚度下输出逐车道×"
                  "逐梁端 N/My/Vz 影响线（[GIRDER_LIVE_STATE]），同车头位置多车道"
                  "并发完整状态与恒载组合",
          fields=_CABLE_LIVE_FIELDS, apply=_apply_cable_live,
          check=_check_cable_live, switch=("LIVE_STATE=1",),
          outputs=("cable_live_state",), report="索承全并发活载状态",
          needs_cable=True, kinds=KINDS_CABLE,
          boundary="至少要定义一条 *LANE_3D；不含几何非线性活载重解与车桥耦合"
                   "（血缘 assumptions 如实披露）"),
)

BY_KEY: dict[str, OptIn] = {s.key: s for s in SPECS}

GROUPS: tuple[str, ...] = tuple(dict.fromkeys(s.group for s in SPECS))


# ---------------------------------------------------------------- 配置读写


def default_config() -> dict[str, Any]:
    return {"schema": SCHEMA,
            "items": {s.key: {"enabled": False, **s.defaults()} for s in SPECS}}


def normalize(raw: dict[str, Any] | None) -> dict[str, Any]:
    """把任意输入收敛成完整配置：未知键丢弃、缺键补默认、类型校正。"""
    out = default_config()
    if not isinstance(raw, dict):
        return out
    items = raw.get("items") if isinstance(raw.get("items"), dict) else raw
    for key, spec in BY_KEY.items():
        got = items.get(key) if isinstance(items, dict) else None
        if not isinstance(got, dict):
            continue
        cur = out["items"][key]
        cur["enabled"] = bool(got.get("enabled"))
        for f in spec.fields:
            k, ty = f["key"], f["type"]
            if k not in got:
                continue
            if ty == "bool":
                cur[k] = bool(got.get(k))
            elif ty == "int":
                try:
                    cur[k] = int(got.get(k))
                except (TypeError, ValueError):
                    cur[k] = int(f.get("default", 0) or 0)
            elif ty == "choice":
                cur[k] = got.get(k) if got.get(k) in f["choices"] else f["default"]
            elif ty == "text":
                cur[k] = str(got.get(k) or "")
            else:
                try:
                    cur[k] = float(got.get(k))
                except (TypeError, ValueError):
                    cur[k] = float(f.get("default", 0.0) or 0.0)
    return out


def enabled_keys(cfg: dict[str, Any] | None) -> list[str]:
    c = normalize(cfg)
    return [s.key for s in SPECS if c["items"][s.key]["enabled"]]


def for_doc(doc: Any) -> list[OptIn]:
    """当前模型可用的条目（按桥型 + 维度过滤；索承体系还要真有 cable_bridge）。"""
    kind = getattr(doc, "kind", "")
    model = getattr(doc, "model", None)
    if not getattr(doc, "is_3d", False):
        return []
    out: list[OptIn] = []
    for s in SPECS:
        if kind not in s.kinds:
            continue
        if s.needs_cable and _cable(model) is None:
            continue
        if s.needs_stage_free and (getattr(model, "stages", None)
                                   or getattr(model, "cable_bridge", None) is not None):
            continue
        out.append(s)
    return out


def validate(cfg: dict[str, Any] | None, doc: Any) -> dict[str, list[str]]:
    """只校验、不改模型。返回 {key: [中文错误]}（空 dict = 全部通过）。"""
    c = normalize(cfg)
    model = getattr(doc, "model", None)
    usable = {s.key for s in for_doc(doc)}
    out: dict[str, list[str]] = {}
    for key in enabled_keys(c):
        spec = BY_KEY[key]
        if key not in usable:
            out[key] = [f"{spec.label}：当前模型（{getattr(doc, 'kind', '?')}）"
                        "不适用这项专项分析"]
            continue
        errs = list(spec.check(model, c["items"][key]))
        if errs:
            out[key] = errs
    return out


def describe(model: Any) -> list[str]:
    """从**已建模型**反推本次生效的专项口径（报告/界面共用）。

    刻意读模型字段而不是读会话里的配置：报告要能脱离界面单独复现——别人拿到
    这份报告 + `.dat`，应当能逐条核对"这些专项到底开没开"，而不是去猜当时
    勾了什么。返回空列表表示一项专项都没开（默认模型）。
    """
    out: list[str] = []
    cb = _cable(model)

    if getattr(model, "uniform_temperature", None) is not None:
        out.append(f"温度作用：全桥均匀温差 {model.uniform_temperature:g} ℃"
                   "（*TEMPERATURE，热膨胀系数取自 *R 的 ALPHA）")
    ets = list(getattr(model, "element_temperatures", []) or [])
    if ets:
        kinds = {}
        for t in ets:
            kinds[str(t.kind).upper()] = kinds.get(str(t.kind).upper(), 0) + 1
        out.append("温度作用：逐单元温度组 "
                   + "、".join(f"{k} {v} 组" for k, v in sorted(kinds.items()))
                   + "（*ELEMENT_TEMPERATURE；GRADIENT 按截面高 H 线性）")
    tps = list(getattr(model, "temp_profiles", []) or [])
    for st in getattr(model, "stages", []) or []:
        tps.extend(getattr(st, "temp_profiles", []) or [])
    if tps:
        out.append("温度作用：规范日照折线温度梯度 "
                   + "、".join(
                       f"T1={tp.T1:g}℃→T2={tp.T2:g}℃@z={tp.A:g}m→0@z={tp.B or tp.H:g}m"
                       for tp in tps[:4])
                   + (" 等" if len(tps) > 4 else "")
                   + "（*TEMP_PROFILE / *STAGE_TEMP_PROFILE）")

    b7_ids = {t.id for t in getattr(model, "etypes", []) or []
              if str(getattr(t, "kind", "")).upper() == "BEAM7"}
    if b7_ids:
        n_b7 = sum(1 for e in getattr(model, "elements", []) or []
                   if getattr(e, "etype", None) in b7_ids)
        iws = sorted({round(float(r.IW), 12)
                      for r in getattr(model, "reals", []) or []})
        warp = sorted({b.node for b in getattr(model, "boundaries", []) or []
                       if b.dofs[0] <= 7 <= b.dofs[1]})
        out.append(f"七自由度梁：BEAM7 {n_b7} 个单元，IW="
                   + "、".join(f"{v:g}" for v in iws[:4]) + " m⁶；"
                   + (f"支座 φ=0 约束 {len(warp)} 个（固端不翘曲）" if warp
                      else "支座不加 φ 约束（自由翘曲）")
                   + "；φ 与双力矩 B 由 example_3d_report 输出")

    mats = [r for r in getattr(model, "reals", []) or []
            if str(getattr(r, "MATKIND", "") or "").upper() in ("STEEL", "CONCRETE")]
    if mats:
        parts = []
        for r in mats[:4]:
            if r.A > 0 and r.IY > 0 and r.IZ > 0:
                h_eq = math.sqrt(12.0 * r.IZ / r.A)
                b_eq = math.sqrt(12.0 * r.IY / r.A)
                parts.append(f"R{r.id} 按 {b_eq:.3f}×{h_eq:.3f} m")
        kinds = sorted({str(r.MATKIND).upper() for r in mats})
        out.append(f"材料非线性：{len(mats)} 个实常数（{'/'.join(kinds)}）"
                   "按**等效矩形纤维**离散（内核 h=√(12Iz/A)、b=√(12Iy/A)）"
                   + ("：" + "、".join(parts) if parts else "")
                   + "；真实工字/箱形的翼缘集中面积被摊到全高，塑性铰弯矩与"
                     "屈服顺序与真实轮廓有偏差，截面形状信息在这一层被丢弃")

    if getattr(model, "shear3d", False):
        reals = _beam_reals(model)
        got = [f"ASY={r.ASY:g}" for r in reals if r.ASY]
        got += [f"ASZ={r.ASZ:g}" for r in reals if r.ASZ]
        got += [f"KY={r.KY:g}" for r in reals if r.KY]
        got += [f"KZ={r.KZ:g}" for r in reals if r.KZ]
        out.append(f"剪切变形：SHEAR3D 开，{len(reals)} 个梁实常数（"
                   + ("、".join(got[:6]) if got else "未给剪切面积")
                   + "）；φ 由内核按 Timoshenko 计算，不是规范 κ")

    if getattr(model, "ces", None):
        out.append(f"约束方程：{len(model.ces)} 条 *CE，罚系数 "
                   f"{getattr(model, 'ce_penalty', 0.0):.4g}"
                   "（罚函数固有误差约 1e-4）")

    k0 = [e for e in getattr(model, "elements", [])
          if getattr(e, "k0y", 0.0) or getattr(e, "k0z", 0.0)]
    if k0:
        ky = sorted({round(e.k0y, 12) for e in k0 if e.k0y})
        kz = sorted({round(e.k0z, 12) for e in k0 if e.k0z})
        bits = []
        if ky:
            bits.append("κ0y=" + "、".join(f"{v:g}" for v in ky[:3]))
        if kz:
            bits.append("κ0z=" + "、".join(f"{v:g}" for v in kz[:3]))
        out.append(f"无应力曲率：{len(k0)} 个单元施加制造曲率（"
                   + "；".join(bits) + "，单位 1/m）")
    if getattr(model, "k0_creep_couple", False):
        out.append("无应力曲率：与龄期徐变耦合（K0COUPLE=1，"
                   f"K0T={getattr(model, 'k0_creep_t', 0.0):g} d）")

    phi = getattr(model, "creep_phi", 0.0)
    phi0 = getattr(model, "creep_phi0", 0.0)
    code = (getattr(model, "creep_rh", 0.0) > 0 and getattr(model, "creep_fcm", 0.0) > 0)
    if phi:
        out.append(f"徐变：单一徐变系数 φ={phi:g}，χ={model.creep_chi:g}"
                   "（刚度按 E/(1+χφ) 折减，不按龄期）")
    elif phi0:
        out.append(f"徐变：龄期曲线 φ0={phi0:g}、t0={model.creep_t0:g} d、"
                   f"βH={model.creep_beta_h:g}、p={model.creep_power:g}")
    elif code:
        out.append(f"徐变：JTG 3362 附录 C.2.1，RH={model.creep_rh:g}%、"
                   f"h={'成员值' if model.creep_h <= 0 else f'{model.creep_h:g} mm'}、"
                   f"fcm={model.creep_fcm:g} MPa、t0={model.creep_t0:g} d")
    if getattr(model, "shrinkage_ecs", 0.0):
        out.append(f"收缩：自由收缩应变 εcs={model.shrinkage_ecs:g}"
                   + (f"，干燥龄期 ts={model.shrinkage_ts:g} d"
                      if getattr(model, "shrinkage_ts", 0.0) else ""))

    surf = getattr(model, "lane_surface", None)
    if surf is not None:
        n_inf = len(getattr(model, "influences", []) or [])
        load = ("JTG D60 车道荷载" if surf.code
                else f"q={surf.q:g} N/m、P={surf.p:g} N")
        out.append(
            f"车行道面影响面：网格 {len(surf.x_nodes)} 纵向 × {len(surf.y_nodes)} "
            f"横向 = {len(surf.x_nodes) * len(surf.y_nodes)} 个格点，{load}，"
            f"加载 DOF{surf.dof}，响应目标 {n_inf} 个"
            + ("；多目标逐个各跑一次（内核每目标写同一个 surface CSV），"
               "每个目标各自成表" if n_inf > 1 else "")
            + "；η 是单位荷载引起的响应增量（柔度量纲）")

    vcases = list(getattr(model, "surface_vehicle_cases", []) or [])
    if vcases:
        n_s, n_g, n_l, names = _surface_vehicle_counts(vcases)
        out.append(
            f"实际轮位扫描：{len(vcases)} 项工况/分组（单工况 {n_s}、多车道独立分组 "
            f"{n_g}，共 {n_l} 条车道；" + "、".join(names[:4])
            + (" 等" if len(names) > 4 else "")
            + "）；按已算 3D 车行道面 η 逐目标扫描，不写 .dat")

    if cb is not None:
        if getattr(cb, "stability", False):
            extra = []
            if getattr(cb, "ctrl_node", 0):
                extra.append(f"控制点 {cb.ctrl_node} 的 DOF{cb.ctrl_dof}")
            if getattr(cb, "stab_loads", None):
                extra.append(f"增量参考荷载 {len(cb.stab_loads)} 条")
            out.append(f"非线性稳定全过程：STABILITY=1，基准 {cb.stab_basis or 'REFERENCE'}"
                       + ("，球面弧长" if (cb.path_method or "SPHERE") == "SPHERE" else "")
                       + ("，" + "，".join(extra) if extra else "")
                       + "；λ 是参考荷载放大倍数，不是规范稳定安全系数")
        if getattr(cb, "optimize", False):
            out.append(f"目标索力优化：OPTIMIZE=1，目标 {cb.opt_objective or 'MINMAXM'}"
                       + (f"，TMAX={cb.opt_t_max:.4g} N" if cb.opt_t_max else "")
                       + ("，体系守卫三条已开" if cb.sys_guard else ""))
        base_mode = getattr(cb, "mode", "")
        if base_mode and base_mode != "COMPLETION":
            out.append(f"成桥态模式：MODE={base_mode}"
                       + (f"，索长迭代上限 {cb.max_len_iter}" if cb.max_len_iter else ""))
        if getattr(cb, "sensitivity", ""):
            out.append(f"灵敏度口径：SENSITIVITY={cb.sensitivity}")
        if getattr(cb, "coop_find", False):
            out.append(f"协作找形：COOP_FIND=1（上限 "
                       f"{cb.coop_find_max or 16} 轮，定点迭代把成桥索力写回目标力）")
    return out


def apply_all(doc: Any, cfg: dict[str, Any] | None) -> dict[str, Any]:
    """把勾选的专项逐条落到 `doc.model` 上。

    返回 ``{"applied": [...], "notes": [...], "errors": [...], "keys": [...]}``。
    有 ``errors`` 时调用方必须禁止求解——不能"带病跑一遍"再让人去看结果。
    """
    c = normalize(cfg)
    model = getattr(doc, "model", None)
    rep: dict[str, Any] = {"applied": [], "notes": [], "errors": [], "keys": []}
    if model is None:
        rep["errors"].append("专项分析：模型尚未构建，无法应用")
        return rep
    usable = {s.key: s for s in for_doc(doc)}
    for spec in SPECS:
        item = c["items"][spec.key]
        if not item.get("enabled"):
            # 填了参数却没勾选：静默忽略是最容易让人误判的一类。
            nonzero = []
            for f in spec.fields:
                v = item.get(f["key"])
                d = f.get("default")
                if f["type"] == "text":
                    if str(v or "").strip():
                        nonzero.append(f["label"])
                elif f["type"] == "bool":
                    if v:
                        nonzero.append(f["label"])
                elif d in (None, ""):
                    if _num(v):
                        nonzero.append(f["label"])
                else:
                    # 与**字段默认值**比，不是与 0 比：`alpha`(1e-5)、`chi`(0.8)、
                    # `ctrl_dof`(2) 这些默认值本身不为 0，拿 0 当基线会让"什么都
                    # 没填"也报"已填写…但没有勾选"，把真提示淹掉。
                    try:
                        changed = abs(float(v) - float(d)) > 0.0
                    except (TypeError, ValueError):
                        changed = str(v) != str(d)
                    if changed:
                        nonzero.append(f["label"])
            if nonzero:
                rep["notes"].append(
                    f"{spec.label}：已填写 {('、'.join(nonzero[:4]))}"
                    + ("等" if len(nonzero) > 4 else "")
                    + "，但没有勾选启用，本次不生效")
            continue
        if spec.key not in usable:
            rep["errors"].append(
                f"{spec.label}：当前模型（{getattr(doc, 'kind', '?')}）不适用")
            continue
        errs = list(spec.check(model, item))
        if errs:
            rep["errors"].extend(errs)
            continue
        try:
            detail = spec.apply(model, item)
        except Exception as e:                            # noqa: BLE001
            rep["errors"].append(f"{spec.label}：{e}")
            continue
        rep["applied"].append(f"{spec.label}：{detail}")
        rep["keys"].append(spec.key)
    # 规则只有一份：应用完再用模型自己的 opt-in 预检过一遍。
    if rep["applied"]:
        try:
            model.check_optins()
        except Exception as e:                            # noqa: BLE001
            rep["errors"].append(f"模型 opt-in 预检未通过：{e}")
    return rep
