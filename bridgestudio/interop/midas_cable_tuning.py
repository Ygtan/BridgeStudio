"""midas_cable_tuning.py —— Midas Cable Control → FEM 目标索力 opt-in 转换。

目标：把 Midas ``/db/PTNS``（Pretension Loads）与 ``/db/ULFC``
（Unknown Load Factor Constraints）里的**索力基线**与**桁架力等式约束**，
转成 FEM-Eigen ``Stage3D.tensions`` 可直接消费的目标索力（N）。

硬边界（必须先读）：

* 只支持 ``TYPE=TRUSS`` + ``EQ=true`` + ``bVALUE=true`` + ``VALUE`` 的
  桁架力等式约束。`BEAM` / `DISP` / `REAC` 约束、不等式上下界、以另一构件
  为目标的约束都不解；它们被登记到 ``unsupported``，不伪造为 FEM 目标。
* Midas 未知荷载系数组（目标函数、符号、加权、工况集合）在本机 API 中没有
  可回读端点；本模块**不反算因子**，只使用 ULFC 已经写明的索力目标值。
* 力单位必须由调用方显式给出 ``force_scale_to_N``，不从模型默认猜。
  Midas ``TONF`` / ``KN`` / ``N`` 的换算表在 ``FORCE_UNITS_TO_N``，
  调用方读 ``/db/UNIT`` 后自行选择。
* 只把目标索力写进显式给定的 FEM 阶段；不改内核、不写新 ``.dat`` 语法、
  不改任何默认模型。Midas 未知荷载系数/索力调谐结果表不可读时，本模块
  只宣称 **DB 本体数据对拍 + FEM 目标索力真跑**，不宣称 FEM≡Midas
  优化结果。

用法::

    conv = convert_midas_cable_tuning(
        ptns_payload, ulfc_payload,
        force_scale_to_N=FORCE_UNITS_TO_N["TONF"],
        element_map={1: 1})
    conv.apply_to_stage(stage)
"""
from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_BS_ROOT = _Path(__file__).resolve().parents[2]
if str(_BS_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_BS_ROOT))
del _sys, _Path, _BS_ROOT
import math
from typing import Any

from pydantic import BaseModel, Field

SOURCE = "midas_cable_tuning.py"

CABLE_TUNING_ENDPOINTS = {
    "pretension": "/db/PTNS",
    "constraints": "/db/ULFC",
}

#: 只列 Midas 明确支持的力单位；未知单位必须报错，不猜。
FORCE_UNITS_TO_N = {
    "N": 1.0,
    "KN": 1000.0,
    "TONF": 9806.65,
}

SCOPE_NOTE = (
    "Midas Cable Control → FEM 阶段目标索力：只读取 /db/PTNS 基线与 /db/ULFC "
    "的 TRUSS 等式力约束，显式力单位换算后进 Stage3D.tensions。不解 Midas "
    "未知荷载系数优化，不把 BEAM/DISP/REAC 约束或不等式上下界伪装成索力目标；"
    "不改 FEM-Eigen 内核、不写新 .dat 语法、默认不改既有模型。Midas 优化/调谐"
    "结果表不可读时只认 DB 本体数据对拍，不宣称 FEM≡Midas 数值结果。"
)


class MidasPretensionItem(BaseModel):
    """Midas ``/db/PTNS`` 中一条索/桁架的张拉基线。"""

    elem: int
    item_id: int
    load_case: str
    load_group: str = ""
    tension: float          # 原始 Midas 力单位


class MidasULFCConstraint(BaseModel):
    """Midas ``/db/ULFC`` 中一条未知荷载系数约束。"""

    index: int
    name: str
    kind: str
    obj_id: int
    point: int
    comp: int
    equality: bool
    has_value: bool
    value: float | None = None
    other_object: int = 0
    has_ub: bool = False
    ub: float | None = None
    has_lb: bool = False
    lb: float | None = None


class CableTuningConversion(BaseModel):
    """一次 Cable Control 转换的完整产物。"""

    force_unit: str
    force_scale_to_N: float
    element_map_mode: str
    baseline_tensions_N: dict[int, float] = Field(default_factory=dict)
    target_tensions_N: dict[int, float] = Field(default_factory=dict)
    pretensions: list[MidasPretensionItem] = Field(default_factory=list)
    constraints: list[MidasULFCConstraint] = Field(default_factory=list)
    unsupported: list[dict[str, Any]] = Field(default_factory=list)
    issues: list[str] = Field(default_factory=list)
    warnings: list[str] = Field(default_factory=list)
    scope_note: str = SCOPE_NOTE

    def apply_to_stage(self, stage: Any) -> int:
        """把目标索力写进一个显式给定的 FEM 阶段，返回写入条数。

        同单元若已有不同目标，宁可报错也不静默覆盖；相同值则允许重复应用。
        """
        written = 0
        for elem, tension in sorted(self.target_tensions_N.items()):
            current = (getattr(stage, "tensions", None) or {}).get(elem)
            if current is not None and not math.isclose(
                    float(current), float(tension), rel_tol=1e-12, abs_tol=1e-9):
                raise ValueError(
                    f"阶段索力冲突：单元 {elem} 已有 {current:g} N，"
                    f"Midas 目标为 {tension:g} N")
            stage.tensions[elem] = float(tension)
            written += 1
        return written

    def tables(self) -> dict[str, dict[str, Any]]:
        """给出可审阅的基线与约束表；表与 conversion 同源。"""
        base_rows: list[list[Any]] = []
        for p in self.pretensions:
            target = self.target_tensions_N.get(p.elem)
            factor = (target / (p.tension * self.force_scale_to_N)
                      if p.tension and target is not None else None)
            base_rows.append([
                p.elem, p.load_case, p.load_group or "-",
                p.tension * self.force_scale_to_N,
                target if target is not None else "-",
                f"{factor:.6g}" if factor is not None else "-",
            ])
        constraint_rows: list[list[Any]] = []
        for c in self.constraints:
            if c.kind == "TRUSS" and c.equality and c.has_value and c.value is not None:
                status = "已转 FEM 目标索力"
                value: Any = c.value * self.force_scale_to_N
            else:
                status = "不支持，仅登记"
                value = ("-" if c.value is None
                         else c.value * self.force_scale_to_N)
            constraint_rows.append([
                c.index, c.name, c.kind, c.obj_id, c.point, c.comp,
                "EQ" if c.equality else "INEQ", value, status,
            ])
        return {
            "cable_tuning_baseline_table": {
                "title": "Midas 张拉基线与 FEM 目标索力",
                "headers": ["Midas/FEM 单元", "荷载工况", "荷载组",
                            "PTNS 基线 (N)", "FEM 目标 (N)", "目标/基线"],
                "rows": base_rows,
                "note": SCOPE_NOTE,
            },
            "cable_tuning_constraint_table": {
                "title": "Midas ULFC 约束登记",
                "headers": ["序号", "名称", "类型", "对象", "POINT", "COMP",
                            "条件", "值 (N)", "处理"],
                "rows": constraint_rows,
                "note": SCOPE_NOTE,
            },
        }

    def as_dict(self) -> dict[str, Any]:
        return self.model_dump()


def _finite_float(value: Any, label: str, issues: list[str]) -> float | None:
    try:
        out = float(value)
    except (TypeError, ValueError):
        issues.append(f"{label} 不是有限数：{value!r}")
        return None
    if not math.isfinite(out):
        issues.append(f"{label} 不是有限数：{value!r}")
        return None
    return out


def convert_midas_cable_tuning(
    pretension_payload: dict[str, Any],
    constraint_payload: dict[str, Any],
    *,
    force_scale_to_N: float,
    force_unit: str = "CUSTOM",
    element_map: dict[int, int] | None = None,
    only_load_cases: set[str] | list[str] | tuple[str, ...] | None = None,
) -> CableTuningConversion:
    """把 Midas PTNS/ULFC payload 转成 FEM 目标索力。

    ``element_map`` 为 ``{Midas 单元号: FEM 单元号}``；None 表示恒等映射，
    并在 ``element_map_mode`` 里显式写明。``only_load_cases`` 用于只取指定
    张拉工况；给了就过滤 PTNS，不给则取全部。
    """
    issues: list[str] = []
    warnings: list[str] = []
    scale = _finite_float(force_scale_to_N, "force_scale_to_N", issues)
    if scale is None or scale <= 0.0:
        raise ValueError("force_scale_to_N 必须给出有限正数，不能由程序猜单位")

    map_mode = "explicit" if element_map is not None else "identity"
    emap = element_map or {}
    wanted = set(only_load_cases) if only_load_cases is not None else None

    pretensions: list[MidasPretensionItem] = []
    baseline: dict[int, float] = {}
    ptns = pretension_payload.get("PTNS") if isinstance(pretension_payload, dict) else None
    if not isinstance(ptns, dict) or not ptns:
        issues.append("/db/PTNS 回读为空，没有张拉基线")
        ptns = {}
    for raw_key, rec in ptns.items():
        try:
            elem = int(raw_key)
        except (TypeError, ValueError):
            issues.append(f"PTNS 单元键不是整数：{raw_key!r}")
            continue
        if not isinstance(rec, dict):
            issues.append(f"PTNS 单元 {elem} 记录不是对象")
            continue
        items = rec.get("ITEMS") or []
        if not isinstance(items, list) or not items:
            issues.append(f"PTNS 单元 {elem} 缺 ITEMS")
            continue
        for item in items:
            if not isinstance(item, dict):
                issues.append(f"PTNS 单元 {elem} 的 ITEMS 元素不是对象")
                continue
            load_case = str(item.get("LCNAME", "")).strip()
            if not load_case:
                issues.append(f"PTNS 单元 {elem} 缺 LCNAME")
                continue
            tension = _finite_float(item.get("TENSION"),
                                    f"PTNS 单元 {elem} TENSION", issues)
            if tension is None:
                continue
            item_id = int(item.get("ID", 0) or 0)
            load_group = str(item.get("GROUP_NAME", "") or "")
            pretensions.append(MidasPretensionItem(
                elem=elem, item_id=item_id, load_case=load_case,
                load_group=load_group, tension=tension))
            if wanted is not None and load_case not in wanted:
                continue
            if elem in baseline:
                issues.append(
                    f"PTNS 单元 {elem} 有多个匹配荷载工况，拒绝隐式选一条当基线")
                baseline.pop(elem, None)
                continue
            baseline[elem] = tension * scale

    constraints: list[MidasULFCConstraint] = []
    unsupported: list[dict[str, Any]] = []
    target: dict[int, float] = {}
    ulfc = (constraint_payload.get("ULFC")
            if isinstance(constraint_payload, dict) else None)
    if not isinstance(ulfc, dict) or not ulfc:
        issues.append("/db/ULFC 回读为空，没有可调索力约束")
        ulfc = {}
    for raw_key, rec in ulfc.items():
        try:
            index = int(raw_key)
        except (TypeError, ValueError):
            issues.append(f"ULFC 约束键不是整数：{raw_key!r}")
            continue
        if not isinstance(rec, dict):
            issues.append(f"ULFC 约束 {index} 记录不是对象")
            continue
        c = MidasULFCConstraint(
            index=index,
            name=str(rec.get("NAME", "") or f"ULFC-{index}"),
            kind=str(rec.get("TYPE", "") or "").upper(),
            obj_id=int(rec.get("OBJ_ID", 0) or 0),
            point=int(rec.get("POINT", 0) or 0),
            comp=int(rec.get("COMP", 0) or 0),
            equality=bool(rec.get("EQ", False)),
            has_value=bool(rec.get("bVALUE", False)),
            value=_finite_float(rec.get("VALUE"), f"ULFC {index} VALUE", issues)
            if rec.get("VALUE") is not None else None,
            other_object=int(rec.get("OtherObject", 0) or 0),
            has_ub=bool(rec.get("bUB", False)),
            ub=_finite_float(rec.get("UB_VALUE"), f"ULFC {index} UB_VALUE", issues)
            if rec.get("UB_VALUE") is not None else None,
            has_lb=bool(rec.get("bLB", False)),
            lb=_finite_float(rec.get("LB_VALUE"), f"ULFC {index} LB_VALUE", issues)
            if rec.get("LB_VALUE") is not None else None,
        )
        constraints.append(c)

        if c.kind != "TRUSS":
            unsupported.append({
                "index": index, "kind": c.kind, "reason": "只支持 TRUSS 力约束",
            })
            continue
        if c.other_object:
            unsupported.append({
                "index": index, "kind": c.kind,
                "reason": "以另一构件为目标的约束未实现",
            })
            continue
        if not (c.equality and c.has_value and c.value is not None):
            unsupported.append({
                "index": index, "kind": c.kind,
                "reason": "只支持 EQ=true 且 bVALUE=true 的等式值约束",
            })
            continue
        if c.comp not in (0, 1):
            issues.append(f"ULFC {index} COMP={c.comp} 不是 TRUSS 的 I/J 端")
            continue
        if c.obj_id not in baseline and not ptns:
            issues.append(f"ULFC {index} 对象单元 {c.obj_id} 没有 PTNS 基线")
        fem_elem = emap.get(c.obj_id, c.obj_id) if element_map is not None else c.obj_id
        if fem_elem in target:
            issues.append(
                f"ULFC 对 FEM 单元 {fem_elem} 给出多个目标索力，拒绝隐式选一条")
            target.pop(fem_elem, None)
            continue
        tension = c.value * scale
        if tension <= 0.0:
            issues.append(f"ULFC {index} 目标索力 {tension:g} N 非正，拒绝")
            continue
        target[fem_elem] = tension

    if unsupported:
        warnings.append(
            f"有 {len(unsupported)} 条 ULFC 约束只登记不求解；"
            "Midas 目标函数/符号/加权在本机 API 不可回读，不反算未知荷载系数。")
    if not target:
        issues.append("没有可用的 TRUSS 等式目标索力，不生成 FEM 调索目标")

    return CableTuningConversion(
        force_unit=str(force_unit),
        force_scale_to_N=float(scale),
        element_map_mode=map_mode,
        baseline_tensions_N=baseline,
        target_tensions_N=target,
        pretensions=pretensions,
        constraints=constraints,
        unsupported=unsupported,
        issues=issues,
        warnings=warnings,
    )


def build_target_tension_stage_model(
    target_N: float,
    *,
    elem: int = 1,
    L_m: float = 10.0,
    A_m2: float = 0.01,
    E_Pa: float = 2.0e11,
) -> Any:
    """构造最小 FEM 阶段调索模型（单根 CABLE，一端全固结、另一端仅轴向自由）。

    只用于验证 Midas 目标索力能否落进 ``Stage3D.tensions`` 并被内核命中；
    不是桥梁设计模型。横向自由度显式约束，避免线性内核报零刚度自由度。
    """
    from model_spec_3d import (
        Boundary3D, Element3D, ElemTypeDef3D, Material3D, ModelSpec3D,
        Node3D, RealConst3D, Stage3D,
    )

    if not (target_N > 0.0 and math.isfinite(float(target_N))):
        raise ValueError("target_N 必须是有限正数")
    if not (L_m > 0.0 and A_m2 > 0.0 and E_Pa > 0.0):
        raise ValueError("L_m / A_m2 / E_Pa 必须为正")
    return ModelSpec3D(
        title=f"Midas cable tuning target {target_N:g} N",
        nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
               Node3D(id=2, x=float(L_m), y=0.0, z=0.0)],
        materials=[Material3D(id=1, E=float(E_Pa))],
        reals=[RealConst3D(id=1, A=float(A_m2), IY=1e-6, IZ=1e-6, J=1e-6,
                           G=float(E_Pa) / 2.6)],
        etypes=[ElemTypeDef3D(id=1, kind="CABLE", mat=1, real=1)],
        elements=[Element3D(id=int(elem), etype=1, n1=1, n2=2)],
        boundaries=[Boundary3D(node=1, dofs=(1, 3)),
                    Boundary3D(node=2, dofs=(2, 2)),
                    Boundary3D(node=2, dofs=(3, 3))],
        stages=[Stage3D(id=1, activate=[int(elem)])],
    )
