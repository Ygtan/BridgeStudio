"""桥梁结构规范模型（BridgeSpec）——把前处理从「单根梁」扩展到 CABLE / TRUSS / 拱桥。

为什么需要这一层
----------------
FEM-Eigen 求解内核已经支持 BEAM / TRUSS / CABLE / STRUT 四类单元，以及预应力、
收缩徐变、施工阶段、影响线、非线性索等能力。但 NL-FE 的 ModelSpec 只能表达
「一根 2D 梁 + 支座 + UDL/集中力」，这些能力完全没有入口。

本模块定义与 `.dat`(new format) **一一对应**的规范模型（canonical model），
并提供三个参数化建造器（梁桥 / 拱桥 / 桁架桥），把内核已有的能力暴露到前处理层。
注意：这里的 canonical model 是**内部真源**，与 `X20_接入约定.md` §2 里
X20 导出用的 canonical dict 同名不同物，不得混用。

设计原则
--------
1. BridgeSpec 是纯数据（节点 + 单元 + 类型 + 材料 + 边界 + 荷载），
   与「怎么画」「怎么算」解耦，可同时喂给导出器、可视化、未来的 3D 预览。
2. 建造器负责把工程参数（跨度、矢高、节间数…）翻译成节点-单元拓扑，
   翻译过程中保证：支座、吊杆、集中力位置**精确落在节点上**（不就近取整）。
3. `to_dat()` 之前必须过 `validate_model()`——引用缺失、重复 id、
   缺实常数这类问题在本地报错，而不是让 C++ 求解器给出奇异矩阵。
"""

from __future__ import annotations

import json
import math
import re
from enum import Enum
from typing import Any, Literal

from pydantic import BaseModel, Field, model_validator

import compact_dat_2d  # 第十七次：2D .dat opt-in 紧凑导出（默认关闭）
from stage_lifecycle import apply_stage_lifecycle, parse_stage_lifecycle
from vehicle_load_2d import MovingLoadCase2D, MovingLoadLaneGroup2D

# ---------------------------------------------------------------- 基础定义


class ElemKind(str, Enum):
    """FEM-Eigen 支持的单元类型，见 input_format.md 3.1。"""

    BEAM = "BEAM"    # 梁，3 自由度/节点
    TRUSS = "TRUSS"  # 桁架，2 自由度/节点，可拉可压
    CABLE = "CABLE"  # 只受拉索，2 自由度/节点，受压退出工作
    STRUT = "STRUT"  # 只受压杆，2 自由度/节点，受拉退出工作


class MaterialDef(BaseModel):
    id: int = 1
    name: str = "钢材 Q345"
    E: float = 2.06e11          # Pa
    alpx: float = 1.2e-5        # 1/℃
    dens: float = 7850.0        # kg/m³（给 DENS 就会自动算自重）
    # 泊松比：只在 **与 ElemTypeDef.K 同时给出** 时才有力学含义 ——
    # 内核 beamShearParameter() = 24(1+ν)I/(κGA L²)，即 Timoshenko 剪切变形。
    # 默认 0 = 不写 NU，梁保持 Euler-Bernoulli，既有 .dat 逐字节不变。
    nu: float = 0.0
    # 以下两个是 2D 截面应力验算的 **opt-in Python-only 契约**，不是 .dat 字段：
    # to_dat() 只写 E/ALPX/DENS，绝不把 grade/kind 写进 *MP。留空 = 未声明，
    # strength_2d.evaluate() 会整章显式拒绝，不从 name 这个自由文本里猜牌号。
    grade: str = ""             # "C50" / "Q345" 等，查 code_material 表
    kind: str = ""              # "steel" | "concrete"


class RebarSpec2D(BaseModel):
    """2D opt-in 配筋契约（`ElemTypeDef.rebar`），只给承载力验算用。

    这是 **Python-only** 契约：`to_dat()` 的 `*R` 段一个字节都不写它，
    不进 `model_doc.DEFAULTS` / `FIELDS`，不影响 12 格默认 `.dat` 黄金哈希。
    尺寸一律 mm、面积 mm²、钢筋牌号照 `code_material`；字段与 3D 的
    `model_spec_3d.RebarSpec3D` 同源，最终都转成同一份
    `section_strength.CapacitySection`，不另写一套承载力公式。

    **几何与配筋全部必填**：不设默认值、不从 `ElemTypeDef.A/I/WT/WB`
    反推（那是 m 制的应力口径）、不从 `MaterialDef.name` 猜牌号。
    `bf=0 / hf=0` 表示矩形截面，`Asp=0` 表示单筋，`Asv=0` 表示未配箍 ——
    这些 0 是显式给出的**事实值**，不是「未提供」。
    `negative_given=False` 表示未登记负弯矩面，验算层按正弯矩面对称近似
    并写明，不静默。混凝土等级不在这里，取自 `MaterialDef.grade`（与 3D
    的 `Material3D.grade → CapacitySection.concrete_grade` 同源）。
    """

    h: float = Field(gt=0)              # 截面全高 mm
    b: float = Field(gt=0)              # 腹板宽 mm
    As: float = Field(ge=0)             # 受拉纵筋 mm²
    bf: float = Field(ge=0)             # 受压翼缘宽 mm（0=矩形）
    hf: float = Field(ge=0)             # 受压翼缘厚 mm（0=矩形）
    as_: float = Field(gt=0)            # 受拉筋合力点至受拉边缘 mm
    Asp: float = Field(ge=0)            # 受压纵筋 mm²（0=单筋）
    asp: float = Field(gt=0)            # 受压筋合力点至受压边缘 mm
    Asv: float = Field(ge=0)            # 箍筋各肢总面积 mm²（0=未配箍）
    sv: float = Field(gt=0)             # 箍筋间距 mm
    grade_rebar: str                    # 纵筋牌号，如 HRB400
    grade_stirrup: str                  # 箍筋牌号，如 HRB400
    Asp_given: bool = False             # False=对称配筋 A's=As；True=按 Asp 字面值
    negative_given: bool = False        # 是否登记负弯矩面
    bf_neg: float | None = None         # None=沿用正弯矩面；0/显式值=覆盖
    hf_neg: float | None = None
    As_neg: float | None = None
    Asp_neg: float | None = None
    as_neg: float | None = None
    asp_neg: float | None = None
    l0: float = 0.0                    # 计算长度 mm（0=未提供；capacity_axial_2d 必填）
    hollow: bool = False                # 空心箱形（毛面积/回转半径用）
    outer_bf: float = 0.0              # 外轮廓宽 mm（0=按 bf 取）
    # JTG 3362-2018 §6.4 裂缝宽度验算 opt-in 参数（Python-only，不进 .dat）。
    # 默认 None：缺任一项则裂缝宽度章整章中文拒绝，不补零、不按应力比替代。
    bar_diameter: float | None = None   # 纵向受拉钢筋直径 d（mm；束筋/钢绞线按等代直径）
    cover: float | None = None          # 最外排纵筋保护层厚度 c（mm；>50 按 50 取）
    rebar_surface: str = "ribbed"       # ribbed / plain / epoxy（C1=1.00 / 1.40 / 1.15）
    exposure_class: str = "I"           # 环境类别 I~VII（表 6.4.2 限值）
    member_type: str = "beam"           # beam / slab（板式受弯 C3=1.15）
    # JTG 3362-2018 §6.4.4-11 B 类 PSC 裂缝宽度契约（Python-only，不进 .dat）。
    # 全为显式必填，缺任一项整章拒绝；不补零、不按 RC 公式或应力比替代。
    psc_crack: dict[str, Any] | None = None


class TempSectionPoint(BaseModel):
    """`*TEMP_SECTION` 的 (z, width) 控制点：z 自截面顶面向下 (m)。"""
    z: float = Field(ge=0.0, allow_inf_nan=False)
    width: float = Field(ge=0.0, allow_inf_nan=False)


class ElemTypeDef(BaseModel):
    """实常数（`*R`）。BEAM 必须有 I；TRUSS/CABLE/STRUT 必须有 A。

    `mat` 是本类型引用的材料 id（`*MAT,<mat>`），默认 1。斜拉/悬索桥等
    混合材料模型（混凝土主梁/塔 + 钢索）需要为不同类型指定不同材料。
    """

    id: int
    kind: ElemKind = ElemKind.BEAM
    A: float                    # 截面积 m²
    I: float | None = None      # 惯性矩 m⁴（BEAM 必填）
    WT: float | None = None     # 上翼缘抗弯模量 m³（应力图用，缺则跳过应力图）
    WB: float | None = None     # 下翼缘抗弯模量 m³
    H: float | None = None      # 截面高度 m（温度梯度用）
    addmass: float | None = None  # 附加线质量 kg/m
    istrn: float | None = None  # 初应变，正值预拉（索/杆用）
    mat: int = 1                # 材料 id（*MP 表里的编号）
    h_th_mm: float = 0.0        # 理论厚度 mm。0 表示没有。统一厚度优先。
    # 剪切修正系数 κ（`*R` 的 K=）。只在与 MaterialDef.nu>0 **同时给出** 时
    # 生效：内核用 κ 与 ν 组装 Timoshenko 剪切柔度 24(1+ν)I/(κGA L²)。
    # 矩形截面 κ=5/6、工形 ≈(A_web/A)、圆 0.9。默认 0 = 不写 K，仍是
    # Euler-Bernoulli 梁，既有 .dat 与 12 格黄金哈希逐字节不变。
    K: float = 0.0
    # opt-in 温度梯度截面宽度剖面（*TEMP_SECTION）：仅当 TempProfileDef 存在时
    # 才写入 .dat；矩形不需要（内核 A_sec/H 等效矩形即精确），箱形/工形/圆截面
    # 用真实 b(z) 精确积分。默认空，既有 .dat 逐字节不变。
    temp_section: list[TempSectionPoint] = Field(default_factory=list)
    # 以下两个是 2D 截面应力验算的 **opt-in Python-only 契约**，不是 .dat 字段：
    # to_dat() 的 *R 只写 A/I/WT/WB/H/ADDMASS/ISTRN/HTH，绝不写这两项，
    # 因此默认 .dat 逐位不变。0 = 未声明，strength_2d.evaluate() 显式拒绝：
    # 缺 AW 会让 τ 静默取 0，缺板厚会让 steel(grade, 0) 落到最薄板档。
    AW: float = 0.0             # 腹板总面积 m²（剪应力 τ 用）
    t_plate: float = 0.0        # 控制板厚 mm（仅钢，查 D64 表 3.2.1 强度档）
    # 2D 承载力 Mu/Vu 的 opt-in Python-only 配筋契约，同样不是 .dat 字段：
    # to_dat() 的 *R 绝不写 rebar，默认 .dat 逐位不变。None = 未声明，
    # capacity_2d.evaluate() 整章显式拒绝，不编一个配筋出来。
    rebar: RebarSpec2D | None = None


class NodeDef(BaseModel):
    id: int
    x: float
    y: float = 0.0


class ElemDef(BaseModel):
    id: int
    type_id: int
    n1: int
    n2: int


class ReleaseDef(BaseModel):
    """`*RELEASE` 梁端释放。仅对 BEAM 有效。

    ``end`` 用 ``I``/``J``（或 1/2）指定端；``types`` 为 N/V/M 组合，
    对应轴力 / 剪力 / 弯矩释放。默认空表时 `.dat` 一个字节不多写。
    """

    elem: int
    end: Literal["I", "J", 1, 2] = "J"
    types: list[Literal["N", "V", "M"]] = Field(
        default_factory=list, min_length=1)

    @property
    def end_code(self) -> str:
        return "I" if str(self.end).upper() in ("I", "1") else "J"


class ElasticLinkDef(BaseModel):
    """Midas-only 弹性连接 `/db/ELNK`（FEM-Eigen 2D 无同构单元）。

    ``stiffness`` 顺序为 [SDx, SDy, SDz, SRx, SRy, SRz]；``link`` 取
    GEN/TENS/COMP。该字段只进 Midas payload，不写 FEM `.dat`。
    """

    node_i: int
    node_j: int
    stiffness: list[float] = Field(default_factory=lambda: [0.0] * 6)
    link: Literal["GEN", "TENS", "COMP"] = "GEN"
    rigid: list[bool] = Field(default_factory=lambda: [False] * 6)
    angle: float = 0.0


class RigidLinkDef(BaseModel):
    """Midas-only 刚性连接 `/db/RIGD`（FEM-Eigen 2D 无输入对等单元）。

    ``dof`` 是 Midas 六位编码：Rigid=1 / Free=0，位序 DX DY DZ RX RY RZ。
    """

    master: int
    slaves: list[int] = Field(default_factory=list, min_length=1)
    dof: int = 111111


class BeamOffsetDef(BaseModel):
    """Midas-only 梁端刚域 `/db/OFFS`（FEM-Eigen 2D 无对等输入）。"""

    elem: int
    type: Literal["GLOBAL", "ELEMENT"] = "ELEMENT"
    i: list[float] = Field(default_factory=lambda: [0.0, 0.0, 0.0])
    j: list[float] = Field(default_factory=lambda: [0.0, 0.0, 0.0])


class BoundaryDef(BaseModel):
    """`*BOUNDARY`。dofs 写法："1-2" 铰、"2" 竖向辊、"1-3" 固结。

    `k > 0` 时该自由度改为接地弹簧（FEM-Eigen `*BOUNDARY` 第四列 `K=`），
    `value` 为弹簧基准位移（支座沉降）。单位：平动 dof 为 N/m，转动 dof
    为 N*m/rad。默认 0 时 to_dat() 的输出逐字节不变。
    """

    node: int
    dofs: str = "1-2"
    value: float = 0.0
    k: float = 0.0


class NodalLoadDef(BaseModel):
    """`*CLOAD`。value 单位 N，向下为负。"""

    node: int
    dof: int = 2
    value: float = 0.0


class ElemLoadDef(BaseModel):
    """`*ELEMENT_LOAD` 分布荷载。q 单位 N/m，向下为负。

    单元编号区间 [e_from, e_to]（含端点）；e_to 为空表示单个单元。

    **梯形荷载**：给 `q2` 时写 `q1 q2` 两端不同值（内核
    `distributedLoadEquivalent` 对 BEAM 用精确梯形等效节点力
    `L/20·(7q1+3q2)` 那套，不是取平均）；`q2=None` 时与历史一样两端同值，
    默认 .dat 逐字节不变。

    `dir` 默认 GY（重力方向）；内核 `resolveDir` 还认 GX 与 `L`（局部横向）。
    只写非 GY 时多一个 token，默认不动。
    """

    e_from: int
    e_to: int | None = None
    q: float = 0.0
    q2: float | None = None      # 右端（j 端）集度；None = 与 q 相同（均布）
    dir: str = "GY"              # GX | GY | L（局部横向）


class SelfWeightDef(BaseModel):
    """`*SELF_WEIGHT` 显式自重/二期恒载规则（按 **重力方向** 施加）。

    与 `*GRAVITY` + `*MP DENS` 的**自动**自重是相加关系：自动自重来自
    `DENS×A + ADDMASS`，本段用于「密度里不含的二期恒载」。
    `rule="MASS"` 时 value 是线质量 kg/m（w = value·g）；`rule="RHO"` 时
    value 是体积密度 kg/m³（w = value·g·A）。`elem=None` 表示 ALL。
    """

    elem: int | None = None
    rule: Literal["MASS", "RHO"] = "MASS"
    value: float = 0.0


class TempProfileDef(BaseModel):
    """`*TEMP_PROFILE` 规范竖向温度梯度（JTG D60-2015 §4.3.12 双折线）。

    与 `ElementTempDef(kind="GRADIENT")` **不是一回事**：
    GRADIENT 是「上下缘温差 dT 的线性梯度」，只用到 H；本段是「顶面 T1、
    A 深度处 T2、再到 B 深度归零」的分段折线，内核
    `tempProfileResultants` 积分出轴力 N=Eα∫T·b·dz 与弯矩
    M=Eα∫T·b·y·dz，再按 BEAM 等效节点力施加。

    单位：T1/T2 为 ℃，A/B/H 为 m。`B=0` 时内核取 B=H（全高线性收零），
    `H=0` 时退回该单元类型的截面高度 H。段选择符支持 `ALL`/单元号/区间。

    字段名与规范符号的对应：本类的 **A 是 T2 所在深度**（规范固定 0.10 m），
    **B 才是温度归零深度**（规范里的 A：H>=0.40 m 时 0.30 m，H<0.40 m 时
    H-0.10 m）。反温差由 T1/T2 同乘 -0.5 表达。
    """

    elements: str = "ALL"
    T1: float = Field(default=0.0, allow_inf_nan=False)
    T2: float = Field(default=0.0, allow_inf_nan=False)
    A: float = Field(default=0.10, gt=0, allow_inf_nan=False)
    B: float = Field(default=0.0, allow_inf_nan=False)
    H: float = Field(default=0.0, allow_inf_nan=False)

    @model_validator(mode="after")
    def _normalize_selector(self) -> "TempProfileDef":
        from temperature_gradient import normalize_2d_selector
        self.elements = normalize_2d_selector(self.elements)
        return self


class ElementTempDef(BaseModel):
    """`*ELEMENT_TEMPERATURE`。温差 ℃；正值为升温。"""

    elements: str = Field(..., description="单元号/区间/ALL")
    kind: Literal["UNIFORM", "GRADIENT"] = "UNIFORM"
    dT: float = Field(..., description="温差 ℃")


class SettlementBoundaryDef(BaseModel):
    """命名支座沉降工况中的单个约束位移增量（相对成桥永久基准）。"""

    node: int
    dof: int = Field(default=2, ge=1, le=3)
    value: float = Field(default=0.0, allow_inf_nan=False)


class SettlementActionDef(BaseModel):
    """命名支座沉降 / 基础变位作用（JTG D60-2015 §4.1.5-2、§4.1.6）。

    Python-only 设计输入，**不写进 .dat**：由 ``default_action_scope`` 自动
    转为 ``SettlementAction2D`` 并入默认并发组合。每个工况给出一组
    ``(node, dof, value)`` 相对位移增量（单位 m / rad），不猜测支座位置
    或沉降量，留空则默认链不额外求解 S。
    """

    state_id: str = "S_1"
    boundary_values: list[SettlementBoundaryDef] = Field(default_factory=list)
    category: Literal["settlement_concrete", "settlement_steel"] = "settlement_concrete"
    description: str = ""


class StageLoadDef(BaseModel):
    """施工阶段节点荷载（`*STAGE_LOAD`）。"""

    node: int
    dof: int = 2
    value: float = 0.0


class StageElemLoadDef(BaseModel):
    """施工阶段单元均布荷载（`*STAGE_ELEMENT_LOAD`）。"""

    elems: list[int] = Field(default_factory=list)
    dir: str = "GY"
    q1: float = 0.0
    q2: float = 0.0


class StageBoundaryDef(BaseModel):
    """施工阶段内**增/删**约束（`*STAGE_BOUNDARY` / `*STAGE_UNBOUNDARY`）。

    这是支架、临时支墩、合龙前后支座体系转换的唯一入口：
    内核在每个阶段先移除 `removed_constraints` 再加 `added_constraints`，
    然后才组装求解。`dofs` 走与 `*BOUNDARY` 同一个解析器（1=u,2=v,3=θ，
    支持 "1-2" 区间）。`value` 只在 added 时有意义（支座沉降/预抬）。

    默认空表时 `to_dat()` 一个字节不多写。
    """

    node: int
    dofs: str = "2"
    value: float = 0.0


class StageUnloadDef(BaseModel):
    """施工阶段内**卸除**已累计的荷载（`*STAGE_UNLOAD`）。

    两种互斥写法，与内核一致：
    * 按自由度卸：`node` + `dofs`（该节点该 dof 上累计的 *CLOAD 全部撤掉）；
    * 按单元卸：`elems`（这些单元上累计的 `*ELEMENT_LOAD` 全部撤掉）。
    典型用途：拆除施工临时堆载、卸除张拉设备反力。
    """

    node: int | None = None
    dofs: str = ""
    elems: list[int] = Field(default_factory=list)


class StageCreepDef(BaseModel):
    """施工阶段内直接给徐变折减（`*STAGE_CREEP PHI= CHI=`）。

    **只在阶段不写 TIME 时生效**（写了 TIME 就按 `*CREEP_MODEL` 的龄期曲线
    算 AEMM，内核走另一条路）。`chi` 是老化系数，默认 0.8。折减后
    E = E0/(1+χ·φ)。`elems` 空表示 ALL。
    """

    elems: list[int] = Field(default_factory=list)
    phi: float = 0.0
    chi: float = 0.8


class StageShrinkageDef(BaseModel):
    """施工阶段内直接给收缩应变（`*STAGE_SHRINKAGE ECS=`）。正值为缩短。

    同样只在阶段不写 TIME 时生效。`elems` 空表示 ALL。
    """

    elems: list[int] = Field(default_factory=list)
    ecs: float = 0.0


class StagePrestressDef(BaseModel):
    """施工阶段预应力（`*STAGE_PRESTRESS`）。

    内核阶段预应力**只走等效荷载法 EQUIV**：把有效预加力 Pe=P·loss 换算成
    梁组轴向缩短、端部偏心弯矩与曲线束横向均布荷载。它不是 TENDON 的
    筋-混凝土协同，也不含摩阻/锚固/松弛/收缩徐变分项损失——`loss` 是
    一个总损失系数。单位：P 为 N，F/E1/E2 为 m（向下为正）。

    ``profile`` 为 opt-in 逐节点偏心（m，与内核 E1/E2/F 同号、向下为正）；
    非空时完全覆盖 E1/E2/F，长度必须等于 ``len(elems)+1``。
    """

    elems: list[int] = Field(default_factory=list)
    P: float = 0.0                 # 张拉控制力 N（未扣损失）
    F: float = 0.0                 # 抛物线束跨中下垂量 m
    E1: float = 0.0                # 起点偏心 m
    E2: float = 0.0                # 终点偏心 m
    loss: float = 1.0              # 总损失系数，有效预加力 Pe=P*loss
    # 第二十五次 opt-in：阶段束引用 *PRESTRESS_LOSS 表号，走分项损失路径。
    # 内核要求 LOSS / LOSSREF 二选一；>0 时写 LOSSREF、忽略上面的 loss，
    # =0（默认）时写 LOSS，历史 .dat 逐位不变。
    loss_ref: int = 0
    # 逐节点偏心（m，向下为正；与 E1/E2/F 互斥，非空时覆盖它们）：
    profile: list[float] = Field(default_factory=list)
    # 信息性 PSC 参数（Python-only，不写 .dat；阶段 EQUIV 力学不用）：
    # Ap 为单束面积 m²、Ep 为筋弹模 Pa、fpk 为抗拉强度标准值 Pa。
    Ap: float = Field(default=0.0, ge=0.0)
    Ep: float = Field(default=1.95e11, gt=0.0)
    fpk: float = Field(default=0.0, ge=0.0)

    @model_validator(mode="after")
    def _check_profile(self) -> "StagePrestressDef":
        if self.profile:
            if any(not math.isfinite(float(v)) for v in self.profile):
                raise ValueError("阶段预应力 profile 含非有限偏心距")
            if self.E1 != 0.0 or self.E2 != 0.0 or self.F != 0.0:
                raise ValueError(
                    "阶段预应力 profile 与 E1/E2/F 互斥（逐节点线形已完整定义偏心）")
            if len(self.profile) != len(self.elems) + 1:
                raise ValueError(
                    f"阶段预应力 profile 点数必须等于 ELEM 链节点数"
                    f"（{len(self.elems) + 1}），当前 {len(self.profile)}")
        return self

    def to_dat(self, stage_id: int) -> str:
        """输出一行 `*STAGE_PRESTRESS`；默认 loss_ref=0 时与历史逐位一致。"""
        loss_part = (f"LOSSREF={self.loss_ref}" if self.loss_ref > 0
                     else f"LOSS={self.loss:.6g}")
        line = (
            f"{stage_id} ELEM={_int_ranges(self.elems)} "
            f"P={self.P:.6g} F={self.F:.6g} "
            f"E1={self.E1:.6g} E2={self.E2:.6g} {loss_part}")
        if self.profile:
            line += " PROFILE=" + ",".join(
                f"{float(v):.10g}" for v in self.profile)
        return line


class PrestressLoss2D(BaseModel):
    """2D opt-in 分项预应力损失参数表（`*PRESTRESS_LOSS`），JTG 3362-2018 §6.2。

    字段与 FEM-Eigen `prestress_loss.hpp::parsePrestressLossLine` 的键名一一对应，
    也与 3D `model_spec_3d.PrestressLoss3D` 的 22 键同源；两边共用内核唯一公式
    `computePrestressLosses()`，这里不另立一套计算。单位一律 SI：应力 Pa、长度 m、
    角度 rad、温度 °C。

    这是 2D opt-in 契约，默认不写进 `.dat`。第二十五次起同一张表既供非阶段
    `*PRESTRESS ... LOSSREF=`，也供阶段 `*STAGE_PRESTRESS ... LOSSREF=`，
    两条入口共用下方 computePrestressLosses 唯一公式，不另立 2D 阶段公式。
    σl2 默认按直线筋 ΣΔl/l·Ep；opt-in `l2_anti=1` 时按 JTG 3362-2018 附录 G
    考虑曲线筋反摩擦，代表值取张拉端 x=0（保守），`l2_repr_x` 非 0 由内核显式拒绝。
    σl6 默认由 eps_cs / phi 用户直给；opt-in `c2d=1` 时用附录 C 显式表值龄期口径
    （eps0/phi0 由用户按表 C.1.2 / C.2.2 核对录入并自行做 C50 以上 32.4/fck 折减，
    程序只按解析发展公式组装 εcs/φ，不查表、不调用规范拟合函数兜底）；
    `c_skip=1` 显式声明 σl6 不参与（区别于缺值报错）。默认 σl3 / σl5 / σl6 是
    后期损失，不进 σpe 与 Pe；opt-in `final_effective=True`（`FINAL=1`）时
    把它们计入最终有效应力，2D 阶段束还可启用 `stage_evolve=True`
    （`STAGEEVOL=1`，需 `final_effective=True`、`c2d=1` 且阶段 TIME>0）
    按阶段龄期重算 σl6 并以增量等效荷载更新已张拉束。
    """

    sigma_con: float = Field(gt=0)
    Ep: float = 1.95e11
    Ec: float = 3.45e10
    fpk: float = 1.86e9
    mu: float = 0.25
    k: float = 0.0015
    theta: float = 0.0
    x: float = 0.0
    delta_l: float = 0.0
    l: float = Field(default=10.0, gt=0)
    t1: float = 0.0
    t2: float = 0.0
    sigma_pc4: float = 0.0
    sigma_pc6: float = 0.0
    psi: float = 1.0
    zeta: float = 0.3
    eps_cs: float = 0.0
    phi: float = 0.0
    rho: float = 0.0
    rho_ps: float = 1.0
    post: bool = True
    rebar: bool = False
    l2_anti: int = 0        # 0=直线筋（默认）；1=附录 G 反摩擦
    l2_repr_x: int = 0      # 代表截面，目前只支持 0（张拉端）
    # σl6 附录 C 表值龄期口径（默认全关，不写进 .dat）
    c2d: int = 0            # 1=用附录 C 显式表值龄期算 εcs/φ
    c_skip: int = 0         # 1=显式声明 σl6 不参与（与 c2d 互斥）
    eps0: float = 0.0       # εcs0 名义收缩系数（表 C.1.2，C50 以上用户已折减）
    phi0: float = 0.0       # φ0 名义徐变系数（表 C.2.2，C50 以上用户已折减）
    c_rh: float = 0.0       # 环境相对湿度 RH（%）
    c_h: float = 0.0        # 理论厚度 h=2A/u（mm）
    c_t0: float = 0.0       # 加载/传力锚固龄期 t0（d）
    c_ts: float = 0.0       # 收缩开始龄期 ts（d）
    c_t: float = 0.0        # 计算考虑龄期 t（d）
    final_effective: bool = False  # opt-in FINAL=1：后期损失也进入有效预应力比
    stage_evolve: bool = False     # opt-in STAGEEVOL=1：2D 阶段按 TIME 演化 σl6

    @model_validator(mode="after")
    def _check_stage_evolve(self) -> "PrestressLoss2D":
        if self.stage_evolve:
            if not self.final_effective:
                raise ValueError("stage_evolve=True 需要 final_effective=True（最终有效预应力口径）")
            if self.c2d != 1:
                raise ValueError("stage_evolve=True 需要 c2d=1（附录 C 龄期口径）")
            if self.c_skip:
                raise ValueError("stage_evolve=True 不能与 c_skip=1 同时启用")
        return self

    def to_dat(self, table_id: int) -> str:
        """输出 `*PRESTRESS_LOSS` 的一行；键名与 2D / 3D 共用解析器一致。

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
        return f"{table_id} " + " ".join(
            f"{key}={value:.6g}" if isinstance(value, float) else f"{key}={value}"
            for key, value in kv)


class Prestress2D(BaseModel):
    """2D opt-in 非阶段预应力束（`*PRESTRESS ... LOSSREF=`）。

    与阶段专用的 `StagePrestressDef` 不同：这束不属于任何施工阶段，只用于引用
    `PrestressLoss2D` 表让内核写出 `[PRESTRESSLOSS2D]` 明细段。FE 要求 `LOSS`
    与 `LOSSREF` 必须且只能给一个，故本契约只给 `LOSSREF`，不造总损失系数。
    """

    id: int = 1
    elems: list[int] = Field(default_factory=list)
    P: float = 0.0
    F: float = 0.0
    E1: float = 0.0
    E2: float = 0.0
    loss_ref: int = 1
    method: str = "EQUIV"
    # 第二十八次 opt-in：TENDON 方式的预应力筋参数。内核按
    # istrn = Pe/(Ep*Ap) 建 CABLE 筋单元 + 销接刚臂，需要面积与弹模；
    # EQUIV 不用这两个数。默认 0 = 不写 APS/EPS，既有 .dat 逐字节不变。
    Ap: float = 0.0             # 预应力筋面积 m²
    Ep: float = 0.0             # 预应力筋弹性模量 Pa
    # 通用分段束线的逐梁节点偏心（m，内核约定向下为正）。默认空，不改变
    # 历史 *PRESTRESS 输出；非空时长度须为 len(elems)+1，且只支持 TENDON。
    profile: list[float] = Field(default_factory=list)
    # Python-only：原始分段控制点束线（TendonProfile.to_dict()），只供报告/
    # 审计核对几何；exclude=True 不进入 model_dump()，也绝不写入 .dat。
    tendon_profile: dict[str, Any] | None = Field(default=None, exclude=True)

    def to_dat(self) -> str:
        tail = ""
        if self.Ap > 0.0 or self.Ep > 0.0:
            tail = f" APS={self.Ap:.6g} EPS={self.Ep:.6g}"
        else:
            tail = ""
        if self.profile:
            tail += " PROFILE=" + ",".join(f"{v:.10g}" for v in self.profile)
        return (
            f"{self.id} ELEM={_int_ranges(self.elems)} "
            f"P={self.P:.6g} F={self.F:.6g} E1={self.E1:.6g} E2={self.E2:.6g} "
            f"LOSSREF={self.loss_ref} METHOD={self.method}" + tail)


class FatigueBin2D(BaseModel):
    """`*FATIGUE2D` 一条应力谱档行：`ELEM=<id> DSIG=<Δσ Pa> N=<循环次数>`。

    同一单元可给多档，内核按 Miner 线性累积 `D = Σ n_i / N_i` 求和。
    """

    elem: int
    dsig: float          # 应力幅 Δσ（Pa），必须 > 0
    n: float             # 循环次数（次），必须 > 0


class Fatigue2DSpec(BaseModel):
    """2D 循环退化数据段（`*FATIGUE2D`，opt-in，需配合 `*STAGE FATIGUE=1`）。

    与 `fatigue_sn.SNCurve` 同源的 S-N 口径：两段折线 + 截止限
    `Δσ≥Δσ_D: N=N_C·(Δσ_C/Δσ)^m`；`Δσ_L≤Δσ<Δσ_D: N=N_D·(Δσ_D/Δσ)^m2`；
    `Δσ<Δσ_L` 无限寿命不计损伤。本契约只把输入显式写给内核，不重算曲线；
    内核侧是唯象刚度折减，不构成规范疲劳验算合格判定（未含平均应力修正）。
    """

    sigma_c: float = 0.0                  # SNC：Δσ_C（Pa）
    m: float = 0.0                        # M：Δσ≥Δσ_D 段斜率
    n_c: float = 2.0e6                    # NC：Δσ_C 对应寿命（次，缺省 2e6）
    sigma_d: float | None = None          # DSD：折点 Δσ_D（Pa），三段键同时给
    n_d: float | None = None              # ND：折点寿命，需与 NC·(SNC/DSD)^M 自洽
    m2: float | None = None               # M2：Δσ_L≤Δσ<Δσ_D 段斜率
    sigma_l: float | None = None          # DSL：截止限 Δσ_L（Pa）
    bins: list[FatigueBin2D] = Field(default_factory=list)

    def has_knee(self) -> bool:
        return self.sigma_d is not None or self.n_d is not None or self.m2 is not None

    def to_dat(self) -> list[str]:
        """输出 `*FATIGUE2D` 段数据行：一条 S-N 参数行 + 逐档谱行。"""
        parts = [f"SNC={self.sigma_c:.6g}", f"M={self.m:.6g}",
                 f"NC={self.n_c:.6g}"]
        if self.has_knee():
            parts.extend([f"DSD={float(self.sigma_d):.6g}",
                          f"ND={float(self.n_d):.6g}",
                          f"M2={float(self.m2):.6g}"])
        if self.sigma_l is not None:
            parts.append(f"DSL={self.sigma_l:.6g}")
        lines = [" ".join(parts)]
        for b in self.bins:
            lines.append(f"ELEM={b.elem} DSIG={b.dsig:.6g} N={b.n:.6g}")
        return lines


class Stage2D(BaseModel):
    """施工阶段（`*STAGE`）。2D 内核用 ACTIVE=/DEACTIVE= 激活/钝化单元。

    `time` 为阶段龄期（天），0 表示不参与时变（徐变/收缩）插值。
    """

    id: int
    activate: list[int] = Field(default_factory=list)
    deactivate: list[int] = Field(default_factory=list)
    loads: list[StageLoadDef] = Field(default_factory=list)
    elem_loads: list[StageElemLoadDef] = Field(default_factory=list)
    prestresses: list[StagePrestressDef] = Field(default_factory=list)
    time: float = 0.0
    # ---- 以下五项都是 opt-in：默认空表时 to_dat() 一个字节都不多写 ----
    # 阶段内支座体系转换（支架/临时支墩的增与拆）
    added_boundaries: list[StageBoundaryDef] = Field(default_factory=list)
    removed_boundaries: list[StageBoundaryDef] = Field(default_factory=list)
    # 阶段内卸除已累计荷载
    unloads: list[StageUnloadDef] = Field(default_factory=list)
    # 阶段内直接给徐变/收缩（与 TIME 互斥：写了 TIME 走 *CREEP_MODEL 曲线）
    creep_specs: list[StageCreepDef] = Field(default_factory=list)
    shrinkage_specs: list[StageShrinkageDef] = Field(default_factory=list)
    # 阶段内竖向温度梯度（顶层 *TEMP_PROFILE 在阶段里会被清掉，只认这一段）
    temp_profiles: list[TempProfileDef] = Field(default_factory=list)
    # 阶段预应力生命周期：(张拉阶段, 阶段内束号)。固定束按 ±Pe 放张/重新激活；
    # STAGEEVOL=1 束按当前龄期有效力 ±Pe 操作，放张期间不追加龄期增量。
    prestress_release: list[tuple[int, int]] = Field(default_factory=list)
    prestress_reactivate: list[tuple[int, int]] = Field(default_factory=list)
    # 循环退化 opt-in（*STAGE ... FATIGUE=1）：阶段求解时按 *FATIGUE2D 的
    # S-N 曲线与应力谱档做 Miner 损伤折减 E_eff=E·(1−D)。默认 False →
    # *STAGE 行逐字节不变；只能有一个阶段开启。
    fatigue: bool = False


JTG_D60_QK_KN_M = 10.5


def jtg_d60_pk_kn(span_m: float) -> float:
    """JTG D60 汽车荷载集中力 Pk (kN)，与内核 code_loads.hpp 同式。

    L<=5 m -> 270 kN；L>=50 m -> 360 kN；中间线性内插。
    仅在用户显式选主跨口径时由映射层调用；默认路径仍由内核按车道长填，
    Python 不重复实现规范参数。
    """
    L = max(0.0, float(span_m))
    if L <= 5.0:
        return 270.0
    if L >= 50.0:
        return 360.0
    return 270.0 + (360.0 - 270.0) / (50.0 - 5.0) * (L - 5.0)


class Lane2D(BaseModel):
    """车道荷载（`*LANE_LOAD`）。按 JTG D60 影响线最不利布载取包络。

    `code="JTG_D60"` 时不写 Q/P，交给内核按规范自动填充（qk=10.5 kN/m、
    Pk 按 L 内插 270~360 kN）；`code=""` 时用显式 q/p（自定义荷载）。
    2D 内核的 `applyJtgD60LaneLoads2D` 会覆盖 Q/P，故两者互斥、不重复写。
    """

    nodes: list[int] = Field(default_factory=list)   # 车道纵列节点（按行车方向）
    q: float = -10.5e3           # 均布车道荷载 N/m（向下为负，code 为空时用）
    p: float = -360.0e3          # 集中荷载 N（向下为负，code 为空时用）
    dir: str = "GY"
    method: str = "LINEAR"
    code: str = "JTG_D60"        # "JTG_D60" = 内核自动车道荷载；"" = 用 q/p
    # 冲击系数显式覆盖：内核 `laneImpactFactor()` 里 impact==1.0 表示
    # 「按竖弯基频自动取 1+μ」，给别的值就直接用该值（已是 1+μ，不是 μ）。
    # 默认 1.0 = 不写 IMPACT=，与历史一致。
    impact: float = 1.0


class TopCreepDef(BaseModel):
    """顶层徐变系数（`*CREEP <who> PHI= CHI=`）：**不需要施工阶段**的徐变折减。

    内核 `readModel2D` 读完后立刻调 `processTimeEffects(m, nullptr, 0)`，
    `now=0` → `useAge=false` → 直接用 `phi`：单元按
    `E ← E0/(1+χφ)` 一次性折减，再正常装配求解。语义是「这一步就折减到位」，
    不是按龄期发展的 AEMM（要按龄期走 `*STAGE_CREEP` + `time`）。

    `elems=None` 表示 `ALL`；否则写单元号列表（内核用 `parseIntList`）。
    与 `*CREEP_MODEL`（龄期曲线）可以并存但互不影响：两者都在时内核
    `useAge` 仍为 false，走的还是本段的 `phi`。
    """

    elems: list[int] | None = None       # None = ALL
    phi: float = 0.0                     # 徐变系数 φ（≥0）
    chi: float = 0.8                     # 老化系数 χ，缺省与内核一致

    def to_dat(self) -> str:
        who = "ALL" if self.elems is None else _int_ranges(self.elems)
        return f"{who} PHI={self.phi:.6g} CHI={self.chi:.6g}"


class TopShrinkageDef(BaseModel):
    """顶层收缩应变（`*SHRINKAGE <who> ECS=`）：不需要施工阶段的收缩。

    内核把收缩按**负温度应变**等效成节点荷载
    （`uniformTempEquivalent(E, A, alpha=1, dT=-ecs)`），即正 `ecs` = 缩短。
    与 `*SHRINKAGE_MODEL` 并存时本段优先走一次性的常量 εcs。
    """

    elems: list[int] | None = None       # None = ALL
    ecs: float = 0.0                     # 收缩应变（正 = 缩短）

    def to_dat(self) -> str:
        who = "ALL" if self.elems is None else _int_ranges(self.elems)
        return f"{who} ECS={self.ecs:.6g}"


class InfluenceDef(BaseModel):
    """自定义影响线目标（`*INFLUENCE`）：内核按车道纵列逐位置加载单位力取响应。

    内核 `computeInfluenceCurve` 沿车道 `DIR` 方向逐节点施加 **单位荷载**，
    输出 `s`（车道里程）与 `eta`（该响应相对基准态的增量）。单位荷载方向为
    `DIR=GY` → dof 2、`DIR=GX` → dof 1（不是「向下为负」的业务荷载，别混）。

    四类 `kind`：
      * `DISP` / `REACTION` —— 需 `node` + `dof`（1 纵向 / 2 竖向 / 3 转角）；
      * `FORCE`  —— 需 `elem` + `component ∈ {N,V,M}` + `end ∈ {1,2}`；
      * `STRESS` —— 需 `elem` + `component ∈ {AXIAL,TOP,BOT}` + `end ∈ {1,2}`。

    **必须有 `*LANE_LOAD`**：内核的 `s` 坐标与逐位置加载点都来自车道节点，
    没有车道就没有影响线（`example_influence` 直接报错）。
    空表时不写段，默认 `.dat` 逐字节不变。
    """

    id: int
    kind: Literal["DISP", "REACTION", "FORCE", "STRESS"] = "DISP"
    node: int | None = None       # DISP / REACTION
    dof: int = 2                  # DISP / REACTION：1 纵向、2 竖向、3 转角
    elem: int | None = None       # FORCE / STRESS
    component: str = ""           # FORCE: N/V/M；STRESS: AXIAL/TOP/BOT
    end: int = 1                  # 1 = i 端，2 = j 端

    def to_dat(self) -> str:
        """输出一行 `*INFLUENCE`；字段个数按 kind 区分，与内核解析严格对齐。"""
        kind = self.kind.upper()
        if kind in ("DISP", "REACTION"):
            return f"{self.id} {kind} {self.node} {self.dof}"
        return (f"{self.id} {kind} {self.elem} "
                f"{self.component.upper()} {self.end}")


def _dof_ranges(dofs: str) -> str:
    """把自由度写法规范成内核 `parseRange` 能正确解析的形式。

    **这是修一个静默 bug**：内核 `parseRange("1-2-3")` 只取第一个 '-'，
    把后半段交给 `std::stoi`，于是 "1-2-3" 被解析成 `1..2` —— 第 3 个
    自由度（转角）被**静默丢掉**，用户以为固结、实际是铰接。

    `_dof_set` 早就把 "1-2-3" 理解成 {1,2,3}（Python 侧校验也是这么判的），
    两边口径不一致。这里统一按 `_dof_set` 的语义展开，再用 `_int_ranges`
    压回 "1-3" / "2" / "1,3"：对内核可解析，对既有写法逐字节不变
    （"1-2"→"1-2"、"2"→"2"、"1-3"→"1-3"）。
    """
    got = _dof_set(dofs)
    if not got:
        return dofs
    return _int_ranges(sorted(got))


def _int_ranges(vals: list[int]) -> str:
    """整数列表压缩成 `a-b,c-d`：连续段用 a-b，孤立值原样（内核 parseIntList 兼容）。"""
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


def _expand_elem_selector(s: str) -> list[str]:
    """把 `*ELEMENT_TEMPERATURE` 的单元选择符拆成内核可逐行解析的 token。

    FEM-Eigen `fem_2d.cpp` 该段用 `parseRange`（只认单值/区间），不是
    `parseIntList`。`1,2` 会被 `std::stoi` 静默截成 1，导致第二单元漏载。
    这里只对 opt-in 温度表做展开，默认无温度时一个字节不多写。
    """
    s = (s or "").strip()
    if not s or s.upper() == "ALL" or "," not in s:
        return [s]
    out: list[str] = []
    for tok in s.split(","):
        tok = tok.strip()
        if not tok:
            continue
        if "-" in tok[1:]:
            a, b = tok.split("-", 1)
            if a.strip().isdigit() and b.strip().isdigit():
                lo, hi = int(a), int(b)
                if hi >= lo:
                    out.extend(str(i) for i in range(lo, hi + 1))
                    continue
        out.append(tok)
    return out or [s]


def _dof_set(dofs: str) -> set[int]:
    """解析自由度写法："1-2"→{1,2}，"1-3"→{1,2,3}，"2"→{2}，"1,3"→{1,3}。

    用连字符表示**连续区间**，因此 "1-3" 与 "1-2-3" 等价（都取 1..3）。
    """
    out: set[int] = set()
    for part in re.split(r"[,\s]+", dofs.strip()):
        if not part:
            continue
        if "-" in part:
            nums = part.split("-")
            try:
                a, b = int(nums[0]), int(nums[-1])
                out.update(range(a, b + 1))
            except ValueError:
                pass
        else:
            try:
                out.add(int(part))
            except ValueError:
                pass
    return out


def _parse_unload_dofs_2d(raw: Any, label: str) -> str:
    """严格解析阶段卸荷的 2D 自由度写法，返回规范化的 ``2`` / ``1-2`` / ``1,3``。"""
    if isinstance(raw, bool):
        raise ValueError(f"{label} 的 dofs 不能是布尔值")
    if isinstance(raw, int):
        vals = [raw]
    elif isinstance(raw, str):
        text = raw.strip().replace("，", ",")
        if not text:
            raise ValueError(f"{label} 的 dofs 不能为空")
        vals: list[int] = []
        for part in text.split(","):
            part = part.strip()
            if not part:
                raise ValueError(f"{label} 的 dofs 含空项：{raw!r}")
            if "-" in part:
                pieces = part.split("-")
                if len(pieces) != 2:
                    raise ValueError(f"{label} 的 dofs 区间非法：{part!r}")
                try:
                    a, b = int(pieces[0]), int(pieces[1])
                except ValueError as exc:
                    raise ValueError(f"{label} 的 dofs 区间非法：{part!r}") from exc
                if a > b:
                    raise ValueError(f"{label} 的 dofs 区间倒置：{part!r}")
                vals.extend(range(a, b + 1))
            else:
                try:
                    vals.append(int(part))
                except ValueError as exc:
                    raise ValueError(f"{label} 的 dofs 非法：{part!r}") from exc
    else:
        raise ValueError(
            f"{label} 的 dofs 必须是整数或形如 '2'/'1-2'/'1,3' 的字符串")
    if not vals or any(d not in (1, 2, 3) for d in vals):
        raise ValueError(f"{label} 的 dofs 只允许 1~3：{raw!r}")
    uniq = sorted(set(vals))
    parts: list[str] = []
    start = prev = uniq[0]
    for d in uniq[1:]:
        if d == prev + 1:
            prev = d
            continue
        parts.append(str(start) if start == prev else f"{start}-{prev}")
        start = prev = d
    parts.append(str(start) if start == prev else f"{start}-{prev}")
    return ",".join(parts)


def parse_stage_unloads_2d(raw: Any) -> list[tuple[int, StageUnloadDef]]:
    """解析 2D 阶段卸荷配置（JSON 字符串或列表），返回 ``[(stage, StageUnloadDef)]``。

    两种互斥写法：
    - ``{"stage": 2, "elems": [1, 2, ...]}``：卸除这些单元上累计均布荷载；
    - ``{"stage": 2, "node": 5, "dofs": "2"}``：卸除该节点/自由度累计节点荷载。

    空值返回空列表；非法 JSON/未知键/非法阶段号/重复卸荷抛中文 ``ValueError``。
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
            "阶段卸荷配置必须是 JSON 数组，每项形如 "
            "{\"stage\":2,\"elems\":[1,2]} 或 {\"stage\":2,\"node\":5,\"dofs\":\"2\"}")
    out: list[tuple[int, StageUnloadDef]] = []
    seen_node_dof: dict[int, set[tuple[int, int]]] = {}
    seen_elems: dict[int, set[int]] = {}
    for i, item in enumerate(raw, start=1):
        label = f"阶段卸荷第 {i} 项"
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
            elems: list[int] = []
            for e in elems_raw:
                if isinstance(e, bool) or not isinstance(e, int) or e <= 0:
                    raise ValueError(f"{label} 的 elems 只允许正整数")
                elems.append(int(e))
            dup_in = sorted({e for e in elems if elems.count(e) > 1})
            if dup_in:
                raise ValueError(f"{label} 的 elems 含重复单元 {dup_in}")
            seen = seen_elems.setdefault(sid, set())
            dup = sorted(set(elems) & seen)
            if dup:
                raise ValueError(f"{label} 重复卸荷单元 {dup}")
            seen.update(elems)
            out.append((sid, StageUnloadDef(elems=elems)))
        else:
            node = item.get("node")
            if isinstance(node, bool) or not isinstance(node, int) or node <= 0:
                raise ValueError(f"{label} 的 node 必须为正整数")
            if "dofs" not in item:
                raise ValueError(f"{label} 缺少 dofs")
            dofs_text = _parse_unload_dofs_2d(item["dofs"], label)
            pairs = {(node, d) for d in _dof_set(dofs_text)}
            seen_pairs = seen_node_dof.setdefault(sid, set())
            dup_pairs = sorted(pairs & seen_pairs)
            if dup_pairs:
                dup_txt = "、".join(f"N{n}/DOF{d}" for n, d in dup_pairs)
                raise ValueError(f"{label} 重复卸荷 {dup_txt}")
            seen_pairs.update(pairs)
            out.append((sid, StageUnloadDef(node=node, dofs=dofs_text)))
    return out


class LengthSpec2D(BaseModel):
    """2D 平面索长闭合 [LENGTH2D] 的 opt-in 输入契约（第十三次）。

    这是**首次真正新造 2D 力学**的输入面：2D 的 CABLE 原本只是「只受拉
    桁架 + 初应变」，没有可独立于几何弦长被指定的无应力下料长度自由度。
    本契约只显式给出「哪根索、目标成桥索力 T* 是多少」，不给也不猜任何
    力学参数；下料长度 Lu 由 FEM-Eigen 内核迭代求出，Python 不算。

    Python-only 语义与 `RebarSpec2D` 不同：本契约**必须**写进 `.dat`，
    否则内核没有输入。但只有显式挂到 `BridgeSpec.length_2d` 时才写，
    默认 None 时 `to_dat()` 一个字节不多写，12 格 `DEFAULT_DAT_SHA` 不变。
    """

    targets: dict[int, float] = Field(default_factory=dict)  # 单元号 -> T* (N)
    tol_t: float = Field(default=1e-6, gt=0.0)
    max_iter: int = Field(default=20, ge=1)

    def to_dat(self) -> str:
        lines = [
            "*CABLE_LENGTH2D",
            f"LENGTH2D=1 TOLT={self.tol_t:.6g} MAXLENITER={self.max_iter}",
        ]
        for eid in sorted(self.targets):
            lines.append(f"{eid} {self.targets[eid]:.10g}")
        return "\n".join(lines)


class OptSpec2D(BaseModel):
    """2D 平面索力优化 [OPT2D] 的 opt-in 输入契约（第十四次）。

    与 `LengthSpec2D` 同构、但力学不同：`[LENGTH2D]` 是「无垂度线性杆 Lu
    命中 T*」的闭合求解，本契约是「显式索力箱 + 登记梁端弯矩 → min max|M|」
    的目标优化。BS 只写 FE 输入契约 `*CABLE_OPT2D`，最优索力 / 归一化目标 /
    中心有限差分 Jacobian / IRLS / 投影梯度全部由 FEM-Eigen 内核算，Python
    不算、不猜、不补零。

    字段口径（与 FE 输入段一字对应）：
    * `targets`：CABLE 单元号 -> 初始名义索力 T0（N），数字开头行；
    * `moments`：[(BEAM 单元号, 端号 1|2)]，`M` 开头登记行；
    * `t_min` / `t_max`：显式索力箱 TMIN/TMAX（N），**必须显式给且 0<TMIN<TMAX**，
      缺任一或顺序颠倒内核写 `ERROR=missing_tension_bounds` / `bad_bounds`；
    * `tol` / `max_iter` / `irls` / `round_tol`：TOL / MAXITER / IRLS / ROUNDTOL。

    只有显式挂到 `BridgeSpec.opt_2d` 时才写，默认 None 时 `to_dat()` 一个
    字节不多写，12 格 `DEFAULT_DAT_SHA` 不变。真源在本 BridgeSpec，不进
    `model_doc.DEFAULTS` / `FIELDS`，X20 不参与。
    """

    targets: dict[int, float] = Field(default_factory=dict)
    moments: list[tuple[int, int]] = Field(default_factory=list)
    t_min: float
    t_max: float
    tol: float = 1e-7
    max_iter: int = 120
    irls: int = 4
    round_tol: float = 1e-5

    @model_validator(mode="after")
    def _validate_opt(self) -> "OptSpec2D":
        # 契约非法必须在 Python 侧以中文拦下，而不是让内核写 ERROR 段再回读。
        if not (0.0 < self.t_min < self.t_max):
            raise ValueError(
                "2D 索力优化契约 TMIN/TMAX 必须显式给出且 0 < TMIN < TMAX；"
                "缺任一或顺序颠倒内核会写 ERROR=missing_tension_bounds / bad_bounds")
        if self.tol <= 0.0 or self.round_tol <= 0.0:
            raise ValueError("2D 索力优化契约 TOL / ROUNDTOL 必须大于 0")
        if self.max_iter < 1 or self.irls < 1:
            raise ValueError("2D 索力优化契约 MAXITER / IRLS 必须为正整数")
        for eid, t0 in self.targets.items():
            if t0 <= 0.0:
                raise ValueError(
                    f"2D 索力优化 CABLE 单元 {eid} 的初始名义索力 T0 必须大于 0")
        for elem, end in self.moments:
            if end not in (1, 2):
                raise ValueError(
                    f"2D 索力优化登记梁端 ({elem}, {end}) 的端号必须是 1 或 2")
        return self

    def to_dat(self) -> str:
        """写 FE 输入段 `*CABLE_OPT2D`（参数行 + 逐索行 + 弯矩登记行）。"""
        lines = [
            "*CABLE_OPT2D",
            "OPT2D=1 "
            f"TMIN={self.t_min:.10g} TMAX={self.t_max:.10g} "
            f"TOL={self.tol:.10g} MAXITER={self.max_iter} "
            f"IRLS={self.irls} ROUNDTOL={self.round_tol:.10g}",
        ]
        for eid in sorted(self.targets):
            lines.append(f"{eid} {self.targets[eid]:.10g}")
        for elem, end in self.moments:
            lines.append(f"M {elem} {end}")
        return "\n".join(lines)


class ConstraintEquationDef(BaseModel):
    """多自由度约束方程（`*CE`，罚函数实现）。

    方程形式：``Σ coef·u(node,dof) = constant``。内核
    `constraintPenaltyResidualForce` 用 g = Σcoef·u − constant 的罚函数项
    加进总势能，线性与非线性两条路都走同一份残差。

    典型用法：
    * 刚性连杆/刚臂：`u_x(B) − u_x(A) = 0`（coef 1 与 −1）；
    * 指定相对位移：`u_y(B) − u_y(A) = Δ`（constant=Δ）；
    * 从属节点的转角跟随：`θ(B) − θ(A) = 0`。

    `dof` 取 1/2/3（u/v/θ）；`coef` 非零。默认空表时一个字节不多写。
    """

    id: int = 1
    constant: float = 0.0
    terms: list[tuple[int, int, float]] = Field(min_length=1)

    @model_validator(mode="after")
    def _validate_ce(self) -> "ConstraintEquationDef":
        for node, dof, coef in self.terms:
            if dof not in (1, 2, 3):
                raise ValueError(
                    f"*CE 方程 {self.id} 的自由度必须是 1/2/3，收到 dof={dof}")
            if coef == 0.0:
                raise ValueError(
                    f"*CE 方程 {self.id} 在节点 {node} dof {dof} 的系数为 0")
        return self


class CamberDef(BaseModel):
    """预拱度反算目标（`*CAMBER`）：让该节点该 dof 的**成桥后总位移**等于 target。

    内核 `iterateCamber` 用中心差分 Jacobian + LM 阻尼最小二乘迭代节点坐标
    （等价于施加反向预抛高），收敛后把 camber 写回模型再重算阶段。
    只在 `example_stage.exe --camber-iterate` 下生效；`solve_2d(camber_iterate=True)`
    才会追加该参数。默认空表不写段。
    """

    node: int
    dof: int = 2              # 2 = 竖向
    target: float = 0.0       # 目标总位移 m（0 = 成桥回到设计线形）


class FeedbackDef(BaseModel):
    """实测反馈修正（`*FEEDBACK`）：用实测位移反推预应力缩放系数。

    内核 `computeFeedbackCorrection` 对 `*STAGE_CONTROL` 指定的那束预应力
    做 ±1% 中心差分求灵敏度，再按 (实测 − 当前)/灵敏度 给修正量。
    只在 `example_stage.exe --feedback` 下生效。
    """

    node: int
    dof: int = 2
    measured: float = 0.0


class StageTargetDef(BaseModel):
    """正装-倒拆迭代的目标响应（`*STAGE_TARGET`）。

    `kind` 四类：DISP / REACTION（需 node+dof）、FORCE / STRESS
    （需 elem+component[+end]）。`weight` 进加权最小二乘。
    """

    kind: Literal["DISP", "REACTION", "FORCE", "STRESS"] = "DISP"
    value: float = 0.0
    node: int | None = None
    dof: int | None = None
    elem: int | None = None
    component: str = ""
    end: int = 1
    weight: float = 1.0


class StageControlDef(BaseModel):
    """正装-倒拆迭代的控制变量（`*STAGE_CONTROL`）：某个阶段的第几束预应力。

    内核 `iterateStagePrestress` 把该束的 P 乘缩放系数 x，用最小二乘让
    `*STAGE_TARGET` 的响应命中目标；`lower/upper` 可选给 x 的箱约束。
    """

    stage: int
    prestress_index: int = 1
    lower: float = 0.0
    upper: float = 0.0


class StageConstraintDef(BaseModel):
    """带上下界的阶段目标（`*STAGE_CONSTRAINT`）：不等式/区间约束版本。"""

    target: StageTargetDef = Field(default_factory=StageTargetDef)
    lower: float = 0.0
    upper: float = 0.0


class BridgeSpec(BaseModel):
    title: str = "bridge"
    nodes: list[NodeDef] = Field(default_factory=list)
    elements: list[ElemDef] = Field(default_factory=list)
    elem_types: list[ElemTypeDef] = Field(default_factory=list)
    materials: list[MaterialDef] = Field(default_factory=list)
    boundaries: list[BoundaryDef] = Field(default_factory=list)
    nodal_loads: list[NodalLoadDef] = Field(default_factory=list)
    elem_loads: list[ElemLoadDef] = Field(default_factory=list)
    stages: list[Stage2D] = Field(default_factory=list)
    lanes: list[Lane2D] = Field(default_factory=list)
    # 车辆列阵 opt-in：只作为车队后处理输入，**不写进 .dat**，
    # 既有 q/P 影响线包络与 JTG 组合链逐位不变。
    moving_load_cases: list[MovingLoadCase2D] = Field(default_factory=list)
    # 多车道 2D 车辆分组（Python-only，不写 .dat）：independent / synchronous
    moving_load_groups: list[MovingLoadLaneGroup2D] = Field(default_factory=list)
    # 三者都大于 0 且阶段写了 TIME 时，二维施工阶段按 JTG 3362 附录 C.2.1 徐变。
    creep_rh: float = 0.0
    creep_h: float = 0.0
    creep_fcm: float = 0.0
    creep_t0: float = 7.0
    shrinkage_ts: float = 0.0    # 干燥开始龄期；0 表示与加载龄期相同
    gravity: float = -9.81       # 0.0 表示不计自重
    analysis: str = "LINEAR"     # LINEAR | NONLINEAR（轴向单元几何非线性 + 索开关）
    note: str = ""
    # 2D 分项预应力损失（第十次 opt-in）：默认全空，to_dat() 一个字节不多写。
    # 真源仍在本 BridgeSpec，X20 / ModelSpec3D 不参与，不造第二套 canonical。
    prestress_losses: dict[int, PrestressLoss2D] = Field(default_factory=dict)
    prestresses: list[Prestress2D] = Field(default_factory=list)
    # 2D 平面索长闭合（第十三次 opt-in）：默认 None，to_dat() 一个字节不多写。
    # 真源在本 BridgeSpec，不进 model_doc.DEFAULTS / FIELDS，X20 不参与。
    length_2d: LengthSpec2D | None = None
    # 2D 平面索力优化（第十四次 opt-in）：默认 None，to_dat() 一个字节不多写。
    # 真源在本 BridgeSpec，同样不进 model_doc.DEFAULTS / FIELDS，X20 不参与。
    opt_2d: OptSpec2D | None = None
    # 2D 温度荷载（opt-in）：None / 空表时 to_dat() 一个字节都不多写。
    uniform_temperature: float | None = None
    element_temperatures: list[ElementTempDef] = Field(default_factory=list)
    # 2D 梁端释放（`*RELEASE`，opt-in）：默认空表时 to_dat() 一个字节不多写。
    releases: list[ReleaseDef] = Field(default_factory=list)
    # Midas-only 连接边界：只导出 /db/ELNK /db/RIGD /db/OFFS，不写 FEM .dat。
    elastic_links: list[ElasticLinkDef] = Field(default_factory=list)
    rigid_links: list[RigidLinkDef] = Field(default_factory=list)
    beam_offsets: list[BeamOffsetDef] = Field(default_factory=list)

    # ---- 以下全部是「内核早已支持、前处理原先没给参数」的 opt-in 契约 ----
    # 默认值一律「不写段」，因此默认 .dat 逐字节与历史一致（H0 守卫）。

    # 显式自重/二期恒载（`*SELF_WEIGHT`），与自动自重相加
    self_weights: list[SelfWeightDef] = Field(default_factory=list)
    # 规范竖向温度梯度（`*TEMP_PROFILE`，双折线 T1/T2/A/B）
    temp_profiles: list[TempProfileDef] = Field(default_factory=list)
    # 命名支座沉降作用（Python-only，不写 .dat，默认链自动并入并发组合）
    settlement_actions: list[SettlementActionDef] = Field(default_factory=list)
    # 多自由度约束方程（`*CE`）与罚系数（`*CE_PARAMETER`）
    ces: list[ConstraintEquationDef] = Field(default_factory=list)
    ce_penalty: float = 0.0
    # 徐变模型完整参数：以上 creep_rh/fcm 走 JTG 规范曲线；下面这几个
    # 走内核的解析式 φ(t)=φ0·(Δt/(βH+Δt))^power（MODEL 非 CURVE），
    # 或直接给 *CREEP_CURVE 时间点（MODEL=CURVE 插值）。
    creep_model: str = ""        # "" | "USER" | "CEB90"；非空且非 CURVE 才写
    creep_phi0: float = 0.0
    creep_beta_h: float = 0.0
    creep_power: float = 0.0
    creep_curve: list[tuple[float, float]] = Field(default_factory=list)
    # 收缩模型完整参数（*SHRINKAGE_MODEL / *SHRINKAGE_CURVE）
    shrinkage_model: str = ""    # "" | "USER" | "CEB90"
    shrinkage_ecs_inf: float = 0.0
    shrinkage_alpha_ds: float = 0.0
    shrinkage_power: float = 0.0
    shrinkage_curve: list[tuple[float, float]] = Field(default_factory=list)
    # 非线性求解控制（`*ANALYSIS TOL=/MAXITER=/STEPS=/LINESEARCH=/THROW=`）
    nonlinear_tol: float = 0.0
    nonlinear_max_iter: int = 0
    nonlinear_load_steps: int = 0
    nonlinear_line_search: bool = True
    nonlinear_throw: bool = True
    # 预拱度反算 / 实测反馈 / 正装-倒拆迭代（example_stage.exe 的三个 opt-in 模式）
    cambers: list[CamberDef] = Field(default_factory=list)
    feedbacks: list[FeedbackDef] = Field(default_factory=list)
    stage_targets: list[StageTargetDef] = Field(default_factory=list)
    stage_controls: list[StageControlDef] = Field(default_factory=list)
    stage_constraints: list[StageConstraintDef] = Field(default_factory=list)
    # 自定义影响线目标（`*INFLUENCE`，example_influence.exe）：默认空表不写段。
    # 有它内核才写 `<stem>_influence_lane<id>.txt` 明细；没有则只写默认包络。
    influences: list[InfluenceDef] = Field(default_factory=list)
    # 顶层徐变/收缩（`*CREEP` / `*SHRINKAGE`）：**不需要施工阶段**的一次性
    # 折减/初应变。默认空表 → 一个字节不多写（与 *CREEP_MODEL/*STAGE_CREEP 互不替代）。
    creep_specs: list[TopCreepDef] = Field(default_factory=list)
    shrinkage_specs: list[TopShrinkageDef] = Field(default_factory=list)
    # 2D 施工阶段循环退化数据（opt-in，*STAGE FATIGUE=1 + *FATIGUE2D）：
    # 默认 None → to_dat() 一个字节不多写；真源在本 BridgeSpec，
    # 不进 model_doc.DEFAULTS / FIELDS（与 length_2d / opt_2d 同约定）。
    fatigue_2d: Fatigue2DSpec | None = None

    # ------------------------------------------------------------ 校验

    def validate_model(self) -> list[str]:
        """返回问题列表；空列表表示可以安全导出。

        刻意放在 Python 侧：让「引用了不存在的节点」「BEAM 忘了给 I」这类错误
        在这里以中文报出来，而不是变成 C++ 端的一句奇异矩阵。
        """
        errs: list[str] = []
        node_ids = {n.id for n in self.nodes}
        type_ids = {t.id for t in self.elem_types}
        mat_ids = {m.id for m in self.materials}

        if len(node_ids) != len(self.nodes):
            errs.append("存在重复节点 id")
        if len({e.id for e in self.elements}) != len(self.elements):
            errs.append("存在重复单元 id")
        if len(type_ids) != len(self.elem_types):
            errs.append("存在重复单元类型 id")
        if not self.nodes:
            errs.append("没有节点")
        if not self.elements:
            errs.append("没有单元")
        if not self.boundaries:
            errs.append("没有边界约束（结构会是机构，刚度矩阵奇异）")

        for t in self.elem_types:
            if t.kind == ElemKind.BEAM and not t.I:
                errs.append(f"单元类型 {t.id}（BEAM）缺少惯性矩 I —— 梁单元必填")
            if t.kind in (ElemKind.TRUSS, ElemKind.CABLE, ElemKind.STRUT) and not t.A:
                errs.append(f"单元类型 {t.id}（{t.kind.value}）缺少截面积 A")
        if any(t.kind == "GRADIENT" for t in self.element_temperatures):
            if not any(t.kind == ElemKind.BEAM and (t.H or 0.0) > 0.0
                       for t in self.elem_types):
                errs.append("梁温度梯度需要至少一个 BEAM 单元类型给出截面高度 H")

        for e in self.elements:
            if e.type_id not in type_ids:
                errs.append(f"单元 {e.id} 引用了不存在的类型 {e.type_id}")
            if e.n1 not in node_ids or e.n2 not in node_ids:
                errs.append(f"单元 {e.id} 引用了不存在的节点 ({e.n1},{e.n2})")
            if e.n1 == e.n2:
                errs.append(f"单元 {e.id} 两端节点相同")

        elem_by_id = {e.id: e for e in self.elements}
        for r in self.releases:
            e = elem_by_id.get(r.elem)
            if e is None:
                errs.append(f"梁端释放引用了不存在的单元 {r.elem}")
                continue
            et = next((t for t in self.elem_types if t.id == e.type_id), None)
            if et is None or et.kind != ElemKind.BEAM:
                errs.append(f"梁端释放仅适用于 BEAM 单元，单元 {r.elem} 不是梁")

        for b in self.boundaries:
            if b.node not in node_ids:
                errs.append(f"边界约束引用了不存在的节点 {b.node}")
            if b.k < 0:
                errs.append(f"边界约束节点 {b.node} 的弹性刚度 k 不能为负 ({b.k})")
            if b.k > 0 and "-" in str(b.dofs):
                errs.append(
                    f"弹性支承节点 {b.node} 的 dofs 必须是单个自由度，"
                    f"不能是区间 '{b.dofs}'（每个弹簧需单独一行）")

        # 转角自由度：TRUSS/CABLE/STRUT 只连 u、v，若某节点没有任何 BEAM 相连
        # 且 dof 3 未被约束，求解器会报"零刚度自由度"。在这里提前拦下来。
        beam_nodes: set[int] = set()
        for e in self.elements:
            t = next((t for t in self.elem_types if t.id == e.type_id), None)
            if t and t.kind == ElemKind.BEAM:
                beam_nodes.update((e.n1, e.n2))
        rot_fixed = {b.node for b in self.boundaries if 3 in _dof_set(b.dofs)}
        loose = [n.id for n in self.nodes
                 if n.id not in beam_nodes and n.id not in rot_fixed]
        if loose:
            preview = "、".join(str(i) for i in loose[:8])
            errs.append(
                f"有 {len(loose)} 个节点只连着桁架/索单元，转角自由度(dof 3)无刚度"
                f"（节点 {preview}{'…' if len(loose) > 8 else ''}）——"
                "纯桁架/索模型需给所有节点加 dofs='3' 约束"
            )
        for ld in self.nodal_loads:
            if ld.node not in node_ids:
                errs.append(f"节点荷载引用了不存在的节点 {ld.node}")
        for ld in self.elem_loads:
            hi = ld.e_to if ld.e_to is not None else ld.e_from
            if not any(ld.e_from <= e.id <= hi for e in self.elements):
                errs.append(f"单元荷载区间 {ld.e_from}-{hi} 内没有任何单元")
        if not mat_ids:
            errs.append("没有材料定义")

        # ------------------------------------------------------------
        # 2026-11-11 补齐：2D 引用完整性，与 3D validate_model_3d 逐项对拍。
        # 只补「2D 维度确实存在」的引用：3D 专属的 6 dof / 翘曲常数 /
        # 索两端等高 / 成桥态工况不在这里造一个 2D 版本。
        # 第十次起 2D 有了 opt-in 的 *PRESTRESS_LOSS 表与 LOSSREF 束，
        # 但它们是「非阶段」契约，不把 3D 的阶段分项损失口径搬过来；
        # 其引用校验在下面单独补，默认全空时零命中、不误伤既有模型。
        # 2D 仍是单一中文 error 列表，不引入 3D 的 (errors, warnings)
        # 二元组——改返回结构会动到三个调用方，属另一件事。
        # 这里只读模型、不写任何字段，默认 .dat 逐位不变。
        # ------------------------------------------------------------
        elem_ids = {e.id for e in self.elements}
        for tid, tb in self.prestress_losses.items():
            if tid <= 0:
                errs.append(f"*PRESTRESS_LOSS 表编号 {tid} 必须为正整数")
            if tb.sigma_con <= 0.0 or tb.l <= 0.0:
                errs.append(f"*PRESTRESS_LOSS 表 {tid} 的 sigma_con / l 必须 > 0")
        seen_tendon: set[int] = set()
        for ps in self.prestresses:
            if ps.id in seen_tendon:
                errs.append(f"*PRESTRESS 束号 {ps.id} 重复")
            seen_tendon.add(ps.id)
            if ps.loss_ref not in self.prestress_losses:
                errs.append(
                    f"*PRESTRESS 束 {ps.id} 引用了不存在的 *PRESTRESS_LOSS 表 {ps.loss_ref}")
            elif self.prestress_losses[ps.loss_ref].stage_evolve:
                errs.append(
                    f"*PRESTRESS 束 {ps.id} 引用了 STAGEEVOL=1 损失表；"
                    "阶段龄期演化仅支持施工阶段束")
            if not ps.elems:
                errs.append(f"*PRESTRESS 束 {ps.id} 的 ELEM 列表为空")
            for eid in ps.elems:
                if eid not in elem_ids:
                    errs.append(f"*PRESTRESS 束 {ps.id} 引用了不存在的单元 {eid}")
            if ps.P <= 0.0:
                errs.append(f"*PRESTRESS 束 {ps.id} 的张拉控制力 P 必须 > 0")
            if ps.method.upper() not in ("EQUIV", "AUTO", "TENDON"):
                errs.append(f"*PRESTRESS 束 {ps.id} 的 METHOD={ps.method} 不受支持")
            # 第二十八次 opt-in：TENDON（以及 NONLINEAR 下的 AUTO）在内核里按
            # istrn = Pe/(Ep*Ap) 建筋单元，缺 Ap/Ep 内核会直接报错。这里提前用
            # 中文拦下，且只拦真正会走 TENDON 的组合，默认 LINEAR+EQUIV 零命中。
            _m = ps.method.upper()
            _auto_tendon = (_m == "AUTO"
                            and str(getattr(self, "analysis", "LINEAR")).upper()
                            == "NONLINEAR")
            if _m == "TENDON" or _auto_tendon:
                if ps.Ap <= 0.0 or ps.Ep <= 0.0:
                    errs.append(
                        f"*PRESTRESS 束 {ps.id} 的 METHOD={ps.method} 会走 TENDON"
                        "（自动生成预应力筋单元），必须同时给 Ap（筋面积 m²）"
                        "与 Ep（筋弹模 Pa）且均 > 0")
                if ps.profile:
                    if len(ps.profile) != len(ps.elems) + 1:
                        errs.append(
                            f"*PRESTRESS 束 {ps.id} 的 profile 长度必须等于 "
                            f"单元数+1（{len(ps.elems) + 1}），当前 {len(ps.profile)}")
                    if not all(math.isfinite(float(v)) for v in ps.profile):
                        errs.append(f"*PRESTRESS 束 {ps.id} 的 profile 含非有限值")
            elif ps.Ap < 0.0 or ps.Ep < 0.0:
                errs.append(
                    f"*PRESTRESS 束 {ps.id} 的 Ap / Ep 不能为负"
                    f"（当前 Ap={ps.Ap:g} Ep={ps.Ep:g}）")
            elif (ps.Ap > 0.0) != (ps.Ep > 0.0):
                errs.append(
                    f"*PRESTRESS 束 {ps.id} 的 Ap 与 Ep 必须成对给出"
                    f"（当前 Ap={ps.Ap:g} Ep={ps.Ep:g}）")
            if ps.profile and not (_m == "TENDON" or _auto_tendon):
                errs.append(f"*PRESTRESS 束 {ps.id} 的 profile 只支持 METHOD=TENDON")
        if len(mat_ids) != len(self.materials):
            errs.append("存在重复材料 id")
        for t in self.elem_types:
            if t.mat not in mat_ids:
                errs.append(f"单元类型 {t.id} 引用了不存在的材料 {t.mat}")
            # 第十二次 opt-in 的 RebarSpec2D 只给 BEAM 截面；轴向杆没有配筋
            # 概念。默认 rebar=None 时零命中，不误伤既有 12 格模型。
            if t.rebar is not None and \
                    str(getattr(t.kind, "value", t.kind)).upper() != "BEAM":
                errs.append(
                    f"单元类型 {t.id} 是 {str(getattr(t.kind, 'value', t.kind)).upper()} "
                    "轴向杆，不能挂 RebarSpec2D 配筋（只有 BEAM 做截面承载力验算）")

        stage_ids = [st.id for st in self.stages]
        if len(set(stage_ids)) != len(stage_ids):
            errs.append("存在重复施工阶段 id")

        # 2D 循环退化（opt-in *STAGE FATIGUE=1 + *FATIGUE2D）输入契约：
        # 与内核 readModel2D 的一致性校验和 solveModel2DStages 的求解期
        # 拒绝同口径，提前以中文拦下，不补零、不静默忽略。
        _fatigue_stages = [st for st in self.stages if st.fatigue]
        if _fatigue_stages and self.fatigue_2d is None:
            errs.append(
                "施工阶段 " + "、".join(str(st.id) for st in _fatigue_stages)
                + " 写了 FATIGUE=1，但模型缺 fatigue_2d（*FATIGUE2D 数据段："
                  "S-N 参数 + 应力谱档）")
        if self.fatigue_2d is not None:
            f2 = self.fatigue_2d
            if not _fatigue_stages:
                errs.append(
                    "模型给了 fatigue_2d（*FATIGUE2D）但没有任何阶段设 "
                    "FATIGUE=1，数据没有生效路径（不静默忽略）")
            elif len(_fatigue_stages) > 1:
                errs.append(
                    "只能有一个阶段设 FATIGUE=1（当前阶段 "
                    + "、".join(str(st.id) for st in _fatigue_stages)
                    + "）；否则同一份应力谱会被重复计入，内核同样拒绝")
            if not (math.isfinite(f2.sigma_c) and f2.sigma_c > 0.0
                    and math.isfinite(f2.m) and f2.m > 0.0
                    and math.isfinite(f2.n_c) and f2.n_c > 0.0):
                errs.append("fatigue_2d 的 S-N 参数需满足 sigma_c>0、m>0、n_c>0")
            if f2.has_knee():
                if f2.sigma_d is None or f2.n_d is None or f2.m2 is None:
                    errs.append(
                        "fatigue_2d 的折点 sigma_d / n_d / m2 必须同时给出"
                        "（两段折线）")
                else:
                    if not (math.isfinite(f2.sigma_d)
                            and 0.0 < f2.sigma_d <= f2.sigma_c):
                        errs.append(
                            "fatigue_2d 的 sigma_d 需满足 0 < sigma_d ≤ sigma_c")
                    if not (math.isfinite(f2.n_d) and f2.n_d > 0.0
                            and math.isfinite(f2.m2) and f2.m2 > 0.0):
                        errs.append("fatigue_2d 的 n_d / m2 必须 > 0")
                    elif (math.isfinite(f2.n_c) and f2.n_c > 0.0
                          and math.isfinite(f2.sigma_c) and f2.sigma_c > 0.0
                          and math.isfinite(f2.sigma_d) and f2.sigma_d > 0.0
                          and math.isfinite(f2.m) and f2.m > 0.0):
                        expect = f2.n_c * (f2.sigma_c / f2.sigma_d) ** f2.m
                        if abs(f2.n_d - expect) > 1e-3 * expect:
                            errs.append(
                                "fatigue_2d 的 n_d 与 n_c·(sigma_c/sigma_d)^m "
                                f"不自洽（期望 {expect:.6g}，收到 {f2.n_d:.6g}）")
            if f2.sigma_l is not None:
                upper = f2.sigma_d if f2.sigma_d is not None else f2.sigma_c
                if not (math.isfinite(f2.sigma_l)
                        and 0.0 < f2.sigma_l <= upper):
                    errs.append(
                        "fatigue_2d 的 sigma_l 需满足 0 < sigma_l ≤ 折点/σ_c")
            if not f2.bins:
                errs.append(
                    "fatigue_2d 给了 S-N 参数行但没有任何应力谱档（bins："
                    "每条 ELEM/DSIG/N）")
            for b in f2.bins:
                if b.elem not in elem_ids:
                    errs.append(
                        f"fatigue_2d 应力谱档引用了不存在的单元 {b.elem}")
                if not (math.isfinite(b.dsig) and b.dsig > 0.0):
                    errs.append(
                        f"fatigue_2d 单元 {b.elem} 的 dsig（Δσ）必须 > 0")
                if not (math.isfinite(b.n) and b.n > 0.0):
                    errs.append(
                        f"fatigue_2d 单元 {b.elem} 的 n（循环次数）必须 > 0")
            if len(_fatigue_stages) == 1 and all(b.elem in elem_ids
                                                 for b in f2.bins):
                _tgt = _fatigue_stages[0]
                _active: set[int] = set()
                for _st in sorted(self.stages, key=lambda x: x.id):
                    for _eid in _st.activate:
                        _active.add(_eid)
                    for _eid in _st.deactivate:
                        _active.discard(_eid)
                    if _st is _tgt:
                        break
                _missing = sorted({b.elem for b in f2.bins
                                   if b.elem not in _active})
                if _missing:
                    errs.append(
                        f"fatigue_2d 应力谱档的单元 {_missing} 在 FATIGUE=1 阶段 "
                        f"{_tgt.id} 未激活（内核求解期同样会拒绝）")
        _stage_evolve_used = False
        for _st in self.stages:
            for _ps in _st.prestresses:
                if (_ps.loss_ref in self.prestress_losses
                        and self.prestress_losses[_ps.loss_ref].stage_evolve):
                    _stage_evolve_used = True
        if _stage_evolve_used:
            _prev_time: float | None = None
            for _st in sorted(self.stages, key=lambda s: s.id):
                if not math.isfinite(_st.time) or _st.time <= 0.0:
                    errs.append(
                        f"施工阶段 {_st.id} 启用 STAGEEVOL=1 时必须设置 TIME>0")
                elif _prev_time is not None and _st.time < _prev_time - 1e-12:
                    errs.append(
                        f"施工阶段 {_st.id} 的 TIME 不能小于前一阶段")
                if math.isfinite(_st.time) and _st.time > 0.0:
                    _prev_time = _st.time
        for st in self.stages:
            for eid in st.activate:
                if eid not in elem_ids:
                    errs.append(
                        f"施工阶段 {st.id} ACTIVE 引用了不存在的单元 {eid}")
            for eid in st.deactivate:
                if eid not in elem_ids:
                    errs.append(
                        f"施工阶段 {st.id} DEACTIVE 引用了不存在的单元 {eid}")
            for ld in st.loads:
                if ld.node not in node_ids:
                    errs.append(
                        f"施工阶段 {st.id} 荷载引用了不存在的节点 {ld.node}")
                if ld.dof not in (1, 2, 3):
                    errs.append(
                        f"施工阶段 {st.id} 荷载 dof={ld.dof} 越界（2D 只允许 1~3）")
            for el in st.elem_loads:
                for eid in el.elems:
                    if eid not in elem_ids:
                        errs.append(
                            f"施工阶段 {st.id} 单元荷载引用了不存在的单元 {eid}")
            for ps in st.prestresses:
                for eid in ps.elems:
                    if eid not in elem_ids:
                        errs.append(
                            f"施工阶段 {st.id} 预应力引用了不存在的单元 {eid}")
                if ps.profile:
                    if any(not math.isfinite(float(v)) for v in ps.profile):
                        errs.append(
                            f"施工阶段 {st.id} 预应力 profile 含非有限偏心距")
                    if len(ps.profile) != len(ps.elems) + 1:
                        errs.append(
                            f"施工阶段 {st.id} 预应力 profile 点数必须等于 "
                            f"ELEM 链节点数（{len(ps.elems) + 1}）")
                    if ps.E1 != 0.0 or ps.E2 != 0.0 or ps.F != 0.0:
                        errs.append(
                            f"施工阶段 {st.id} 预应力 profile 与 E1/E2/F 互斥")
                # 第二十五次：阶段束 LOSSREF 必须指向已定义的损失表；
                # 默认 0 走总损失系数 LOSS，零命中、既有模型逐位不变。
                if ps.loss_ref and ps.loss_ref not in self.prestress_losses:
                    errs.append(
                        f"施工阶段 {st.id} 预应力束引用了不存在的 "
                        f"*PRESTRESS_LOSS 表 {ps.loss_ref}")
            # 阶段内支座体系转换 / 卸荷 / 时变 / 温度梯度（本轮新增的 opt-in 契约）。
            for b in st.added_boundaries + st.removed_boundaries:
                if b.node not in node_ids:
                    errs.append(
                        f"施工阶段 {st.id} 的支座变换引用了不存在的节点 {b.node}")
                ds = _dof_set(b.dofs)
                if not ds or any(d not in (1, 2, 3) for d in ds):
                    errs.append(
                        f"施工阶段 {st.id} 的支座变换 dofs='{b.dofs}' 非法"
                        "（2D 只允许 1~3）")
            for u in st.unloads:
                if u.elems:
                    for eid in u.elems:
                        if eid not in elem_ids:
                            errs.append(
                                f"施工阶段 {st.id} 卸荷引用了不存在的单元 {eid}")
                else:
                    if u.node is None or u.node not in node_ids:
                        errs.append(
                            f"施工阶段 {st.id} 卸荷引用了不存在的节点 {u.node}")
                    if not _dof_set(u.dofs):
                        errs.append(
                            f"施工阶段 {st.id} 卸荷必须给 dofs（或改用 elems）")
            for cs in st.creep_specs:
                if cs.phi < 0.0 or cs.chi <= 0.0:
                    errs.append(
                        f"施工阶段 {st.id} 徐变 φ={cs.phi:g} χ={cs.chi:g} 非法"
                        "（φ≥0、χ>0）")
                if st.time > 0.0:
                    errs.append(
                        f"施工阶段 {st.id} 同时给了 TIME 和 *STAGE_CREEP —— "
                        "写了 TIME 内核走龄期曲线，PHI 不会生效；二者只能取一")
            for sh in st.shrinkage_specs:
                if st.time > 0.0:
                    errs.append(
                        f"施工阶段 {st.id} 同时给了 TIME 和 *STAGE_SHRINKAGE —— "
                        "写了 TIME 内核走龄期曲线，ECS 不会生效；二者只能取一")
            for tp in st.temp_profiles:
                if tp.A <= 0.0:
                    errs.append(f"施工阶段 {st.id} 温度梯度 A 必须大于 0")
                if tp.H < 0.0:
                    errs.append(f"施工阶段 {st.id} 温度梯度 H 不能为负")
                elif tp.B > 0.0 and tp.B < tp.A:
                    errs.append(
                        f"施工阶段 {st.id} 温度梯度 B={tp.B:g} 不能小于 A={tp.A:g}")

        for lane in self.lanes:
            for nid in lane.nodes:
                if nid not in node_ids:
                    errs.append(f"车道荷载引用了不存在的节点 {nid}")
            if lane.impact <= 0.0:
                errs.append(
                    f"车道荷载 IMPACT={lane.impact:g} 必须大于 0"
                    "（写的是 1+μ 本身，1.0 表示交给内核按基频自动取）")

        # 顶层徐变/收缩（`*CREEP` / `*SHRINKAGE`）：内核在 readModel2D 末尾
        # 一次性折减，不依赖施工阶段；这里只查引用与取值范围。
        elem_ids_all = {e.id for e in self.elements}
        for cs in self.creep_specs:
            if cs.elems is not None:
                miss = [e for e in cs.elems if e not in elem_ids_all]
                if miss:
                    errs.append(f"顶层 *CREEP 引用了不存在的单元 {miss}")
            if cs.phi < 0.0:
                errs.append(f"顶层 *CREEP 的 PHI={cs.phi:g} 不能为负")
            if cs.chi <= 0.0:
                errs.append(f"顶层 *CREEP 的 CHI={cs.chi:g} 必须大于 0")
        for sh in self.shrinkage_specs:
            if sh.elems is not None:
                miss = [e for e in sh.elems if e not in elem_ids_all]
                if miss:
                    errs.append(f"顶层 *SHRINKAGE 引用了不存在的单元 {miss}")
            if not (sh.ecs == sh.ecs) or abs(sh.ecs) > 1.0:
                # 收缩应变量级在 1e-4；>1 几乎必然是单位写错（写成 mm/mm 的千倍）
                errs.append(f"顶层 *SHRINKAGE 的 ECS={sh.ecs:g} 不合理"
                            "（应为应变量级，典型 2e-4）")

        # 自定义影响线目标（`*INFLUENCE`）：字段按 kind 分别必填，
        # 且必须有车道（内核的 s 坐标与逐位置加载点都来自车道节点）。
        if self.influences and not self.lanes:
            errs.append(
                "*INFLUENCE 需要至少一个 *LANE_LOAD：内核沿车道节点逐位置施加"
                "单位荷载取响应，没有车道就没有 s 坐标与加载点")
        _inf_seen: set[int] = set()
        for inf in self.influences:
            tag = f"*INFLUENCE {inf.id}"
            if inf.id <= 0:
                errs.append(f"{tag} 的编号必须为正")
            elif inf.id in _inf_seen:
                errs.append(f"{tag} 编号重复（内核按 id 作文件名后缀 "
                            "_influence_lane，重复会互相覆盖）")
            _inf_seen.add(inf.id)
            kind = inf.kind.upper()
            if kind in ("DISP", "REACTION"):
                if inf.node is None or inf.node not in node_ids:
                    errs.append(f"{tag}（{kind}）需要存在的 node")
                if inf.dof not in (1, 2, 3):
                    errs.append(f"{tag}（{kind}）dof={inf.dof} 越界（只允许 1~3）")
            else:
                if inf.elem is None or inf.elem not in elem_ids_all:
                    errs.append(f"{tag}（{kind}）需要存在的 elem")
                if inf.end not in (1, 2):
                    errs.append(f"{tag}（{kind}）end={inf.end} 只能是 1（i 端）或 2（j 端）")
                allowed = ("N", "V", "M") if kind == "FORCE" else ("AXIAL", "TOP", "BOT")
                comp = (inf.component or "").upper()
                if comp not in allowed:
                    errs.append(
                        f"{tag}（{kind}）component='{inf.component}' 不受支持，"
                        f"只能是 {'/'.join(allowed)}")

        for ld in self.nodal_loads:
            if ld.dof not in (1, 2, 3):
                errs.append(f"节点荷载 dof={ld.dof} 越界（2D 只允许 1~3）")
        for b in self.boundaries:
            ds = _dof_set(b.dofs)
            if not ds or any(d not in (1, 2, 3) for d in ds):
                errs.append(
                    f"边界约束 dofs='{b.dofs}' 非法或越界（2D 只允许 1~3）")

        nmap = {n.id: n for n in self.nodes}
        for e in self.elements:
            a, b = nmap.get(e.n1), nmap.get(e.n2)
            if (a is not None and b is not None
                    and abs(a.x - b.x) < 1e-12 and abs(a.y - b.y) < 1e-12):
                errs.append(f"单元 {e.id} 两端节点坐标重合（零长度单元）")

        # ------------------------------------------------------------
        # 本轮新增 opt-in 契约的引用校验。全部只在用户显式给了参数时命中，
        # 默认全空 → 零 error，既有 12 格模型完全不受影响。
        # ------------------------------------------------------------
        # 剪切变形：κ 与 ν 必须成对，否则内核 beamShearParameter 返回 0，
        # 用户以为开了剪切、其实没开 —— 这类静默降级必须拦在 Python 侧。
        _nu_any = any(m.nu > 0.0 for m in self.materials)
        _k_any = any(t.K > 0.0 for t in self.elem_types)
        if _nu_any != _k_any:
            errs.append(
                "剪切变形需要同时给 *MP 的 NU（泊松比）与 *R 的 K（剪切修正系数）："
                f"当前 材料 NU {'有' if _nu_any else '无'} / 类型 K {'有' if _k_any else '无'}，"
                "只给一侧时内核剪切柔度恒为 0（静默退回 Euler-Bernoulli）")
        for m in self.materials:
            if m.nu < 0.0 or m.nu >= 0.5:
                errs.append(f"材料 {m.id} 的 NU={m.nu:g} 越界（0 ≤ ν < 0.5）")
        for t in self.elem_types:
            if t.K < 0.0 or t.K > 1.0:
                errs.append(f"单元类型 {t.id} 的 K={t.K:g} 越界（0 < κ ≤ 1）")

        for sw in self.self_weights:
            if sw.elem is not None and sw.elem not in elem_ids:
                errs.append(f"*SELF_WEIGHT 引用了不存在的单元 {sw.elem}")
            if sw.rule not in ("RHO", "MASS"):
                errs.append(f"*SELF_WEIGHT 规则 {sw.rule} 只能是 RHO 或 MASS")
        _kind_by_type = {t.id: getattr(t.kind, "value", t.kind)
                         for t in self.elem_types}
        _kind_by_elem = {e.id: _kind_by_type.get(e.type_id, "")
                         for e in self.elements}

        def _check_temp_profiles(lst: list[TempProfileDef], tag: str) -> None:
            from temperature_gradient import parse_2d_selector
            for tp in lst:
                if tp.B > 0.0 and tp.B < tp.A:
                    errs.append(f"{tag} 的 B={tp.B:g} 不能小于 A={tp.A:g}")
                if tp.H < 0.0:
                    errs.append(f"{tag} 的 H 不能为负")
                if str(tp.elements).strip().upper() == "ALL":
                    continue
                try:
                    ids = parse_2d_selector(tp.elements)
                except ValueError as exc:
                    errs.append(f"{tag} 单元选择符非法：{exc}")
                    continue
                for eid in ids:
                    if eid not in elem_ids:
                        errs.append(f"{tag} 引用了不存在的单元 {eid}")
                    elif _kind_by_elem.get(eid) != "BEAM":
                        errs.append(f"{tag} 只支持 BEAM 单元；单元 {eid} 不是 BEAM")

        _check_temp_profiles(self.temp_profiles, "*TEMP_PROFILE")
        for _st in self.stages:
            _check_temp_profiles(_st.temp_profiles,
                                 f"阶段 {_st.id} *STAGE_TEMP_PROFILE")

        # 阶段预应力放张/重新激活：引用必须指向更早阶段已张拉的阶段束，
        # 状态按阶段号顺序模拟（已放张不能再次放张，未放张不能重新激活）。
        _stage_by_id = {int(st.id): st for st in self.stages}
        _tendon_active: dict[tuple[int, int], bool] = {}
        _active_at_stage: dict[int, set[int]] = {}
        _cur_active: set[int] = set()
        for _st_order in sorted(self.stages, key=lambda s: s.id):
            _cur_active.update(int(x) for x in _st_order.activate)
            _cur_active.difference_update(int(x) for x in _st_order.deactivate)
            _active_at_stage[int(_st_order.id)] = set(_cur_active)
        for _st in sorted(self.stages, key=lambda s: s.id):
            _labels = (
                ("prestress_release", "放张", "PRESTRESS_OFF", _st.prestress_release),
                ("prestress_reactivate", "重新激活", "PRESTRESS_ON", _st.prestress_reactivate),
            )
            _valid_lists: dict[str, list[tuple[int, int]]] = {}
            for _field, _cn, _kw, _refs in _labels:
                _seen_refs: set[tuple[int, int]] = set()
                _valid: list[tuple[int, int]] = []
                for _pair in _refs:
                    if len(_pair) != 2:
                        errs.append(f"施工阶段 {_st.id} 的 {_kw} 需要 [张拉阶段, 束号]")
                        continue
                    _ts, _tid = int(_pair[0]), int(_pair[1])
                    _ref = (_ts, _tid)
                    if _ts <= 0 or _tid <= 0:
                        errs.append(
                            f"施工阶段 {_st.id} 的 {_kw} 阶段号与束号必须为正整数")
                        continue
                    if _ref in _seen_refs:
                        errs.append(
                            f"施工阶段 {_st.id} 的 {_kw} 重复引用阶段束 {_ts}:{_tid}")
                        continue
                    _seen_refs.add(_ref)
                    if _ts >= _st.id:
                        errs.append(
                            f"施工阶段 {_st.id} 的 {_kw} 只能引用更早阶段的束：{_ts}:{_tid}")
                        continue
                    _prev = _stage_by_id.get(_ts)
                    if _prev is None or _tid < 1 or _tid > len(_prev.prestresses):
                        errs.append(
                            f"施工阶段 {_st.id} 的 {_kw} 引用了不存在的阶段束 {_ts}:{_tid}")
                        continue
                    _ps = _prev.prestresses[_tid - 1]
                    _missing_elems = sorted(
                        int(eid) for eid in _ps.elems
                        if int(eid) not in _active_at_stage.get(int(_st.id), set()))
                    if _missing_elems:
                        errs.append(
                            f"施工阶段 {_st.id} 的 {_kw} 引用的阶段束 {_ts}:{_tid} "
                            f"含本阶段未激活单元 {_missing_elems[:8]}")
                        continue
                    _valid.append(_ref)
                _valid_lists[_field] = _valid
            _overlap = sorted(set(_valid_lists["prestress_release"])
                              & set(_valid_lists["prestress_reactivate"]))
            for _ts, _tid in _overlap:
                errs.append(
                    f"施工阶段 {_st.id} 不能在同一阶段同时放张和重新激活 "
                    f"阶段束 {_ts}:{_tid}")
            for _ref in _valid_lists["prestress_release"]:
                if _ref in _tendon_active and not _tendon_active[_ref]:
                    errs.append(
                        f"施工阶段 {_st.id} 放张的阶段束 {_ref[0]}:{_ref[1]} 已处于放张状态")
                if _ref in _tendon_active:
                    _tendon_active[_ref] = False
            for _ref in _valid_lists["prestress_reactivate"]:
                if _ref in _tendon_active and _tendon_active[_ref]:
                    errs.append(
                        f"施工阶段 {_st.id} 重新激活的阶段束 {_ref[0]}:{_ref[1]} 尚未放张")
                if _ref in _tendon_active:
                    _tendon_active[_ref] = True
            for _j in range(1, len(_st.prestresses) + 1):
                _tendon_active[(_st.id, _j)] = True

        seen_ce: set[int] = set()
        for ce in self.ces:
            if ce.id in seen_ce:
                errs.append(f"*CE 方程编号 {ce.id} 重复")
            seen_ce.add(ce.id)
            for node, dof, _c in ce.terms:
                if node not in node_ids:
                    errs.append(f"*CE 方程 {ce.id} 引用了不存在的节点 {node}")
                if dof not in (1, 2, 3):
                    errs.append(f"*CE 方程 {ce.id} 的 dof={dof} 越界")
        if self.ce_penalty < 0.0:
            errs.append("*CE_PARAMETER 的罚系数不能为负")

        # 时变模型：规范曲线与解析式互斥；曲线模型与解析参数也互斥。
        if jtg_hint := (self.creep_rh > 0.0 and self.creep_fcm > 0.0):
            if self.creep_phi0 > 0.0 or self.creep_beta_h > 0.0 or self.creep_power > 0.0:
                errs.append(
                    "徐变参数冲突：给了 RH/FCM（JTG 规范曲线）又给 PHI0/BETA_H/POWER"
                    "（解析式），内核只认 JTG 那条，解析参数会被忽略")
        if self.creep_model.upper() == "CURVE" and (
                self.creep_phi0 > 0.0 or self.creep_beta_h > 0.0):
            errs.append("徐变 MODEL=CURVE 与 PHI0/BETA_H 互斥")
        if self.creep_curve and self.creep_model.upper() not in ("", "CURVE"):
            errs.append(
                f"给了 *CREEP_CURVE 时间点却又把 MODEL 设成 {self.creep_model} —— "
                "曲线只在 MODEL=CURVE 时被内核采用")
        for t, phi in self.creep_curve:
            if t < 0.0 or phi < 0.0:
                errs.append(f"*CREEP_CURVE 点 ({t:g}, {phi:g}) 不能为负")
        if self.shrinkage_model.upper() == "CURVE" and self.shrinkage_ecs_inf > 0.0:
            errs.append("收缩 MODEL=CURVE 与 ECS_INF 互斥")
        if self.shrinkage_curve and self.shrinkage_model.upper() not in ("", "CURVE"):
            errs.append(
                f"给了 *SHRINKAGE_CURVE 时间点却又把 MODEL 设成 {self.shrinkage_model}")

        # 非线性控制参数：给了就必须合法，不合法内核会抛异常或静默不收敛。
        if self.nonlinear_tol < 0.0:
            errs.append("*ANALYSIS TOL 不能为负")
        if self.nonlinear_max_iter < 0 or self.nonlinear_load_steps < 0:
            errs.append("*ANALYSIS MAXITER / STEPS 必须为正整数")
        if (self.nonlinear_tol > 0.0 or self.nonlinear_max_iter > 0
                or self.nonlinear_load_steps > 0
                or not self.nonlinear_line_search or not self.nonlinear_throw):
            if str(self.analysis).upper() == "LINEAR":
                errs.append(
                    "非线性控制参数（TOL/MAXITER/STEPS/LINESEARCH/THROW）只在 "
                    "analysis=NONLINEAR 时才写得进 .dat；当前是 LINEAR")

        # 预拱度 / 反馈 / 正装-倒拆迭代
        for c in self.cambers:
            if c.node not in node_ids:
                errs.append(f"*CAMBER 引用了不存在的节点 {c.node}")
            if c.dof not in (1, 2):
                errs.append(f"*CAMBER 的 dof={c.dof} 只支持 1/2（内核不支持转角）")
        for fb in self.feedbacks:
            if fb.node not in node_ids:
                errs.append(f"*FEEDBACK 引用了不存在的节点 {fb.node}")
            if fb.dof not in (1, 2):
                errs.append(f"*FEEDBACK 的 dof={fb.dof} 只支持 1/2")
        if self.feedbacks and not self.stage_controls:
            errs.append("*FEEDBACK 需要配 *STAGE_CONTROL（内核要按控制变量求灵敏度）")
        for tg in self.stage_targets:
            if tg.kind in ("DISP", "REACTION"):
                if tg.node is None or tg.node not in node_ids:
                    errs.append(f"*STAGE_TARGET {tg.kind} 需要存在的 node")
                elif tg.dof is None or tg.dof not in (1, 2, 3):
                    errs.append(f"*STAGE_TARGET 的 dof={tg.dof} 越界")
            else:
                if tg.elem is None or tg.elem not in elem_ids:
                    errs.append(f"*STAGE_TARGET {tg.kind} 需要存在的 elem")
                if not tg.component:
                    errs.append(f"*STAGE_TARGET {tg.kind} 需要 component")
        stage_by_id = {st.id: st for st in self.stages}
        for c in self.stage_controls:
            st = stage_by_id.get(c.stage)
            if st is None:
                errs.append(f"*STAGE_CONTROL 引用了不存在的施工阶段 {c.stage}")
            elif not (1 <= c.prestress_index <= len(st.prestresses)):
                errs.append(
                    f"*STAGE_CONTROL 的 PRESTRESS 序号 {c.prestress_index} 超出"
                    f"阶段 {c.stage} 的束数 {len(st.prestresses)}")
        for sc in self.stage_constraints:
            if sc.upper > 0.0 and sc.lower > sc.upper:
                errs.append("*STAGE_CONSTRAINT 的 LOWER 不能大于 UPPER")
        if self.stage_targets and not self.stage_controls:
            errs.append("*STAGE_TARGET 需要配 *STAGE_CONTROL（否则没有可调变量）")

        # 内核按 m.stages[stageId-1] 定位阶段，所以 id 必须是 1..N 且与顺序一致。
        # 有重复 id 时上面已经报过「重复」，这里不再叠一条，避免同一错误报两次。
        if (stage_ids and len(set(stage_ids)) == len(stage_ids)
                and stage_ids != list(range(1, len(stage_ids) + 1))):
            errs.append(
                f"施工阶段 id 必须按 1,2,…,N 顺序给出（当前 {stage_ids}）——"
                "内核用 stageId-1 作为下标定位阶段块，跳号会写错阶段或越界")

        # 2D 平面索长闭合契约（第十三次 opt-in）：默认 None 时零校验成本。
        # 目标单元必须存在、是 CABLE、T*>0；做不到就显式中文报错，不静默
        # 跳过、不拿 TRUSS/BEAM 冒充索、不替设计猜目标索力。
        if self.length_2d is not None:
            lsp = self.length_2d
            if not lsp.targets:
                errs.append("2D 索长闭合契约 *CABLE_LENGTH2D 没有给任何目标索力 T*")
            kinds = {t.id: str(getattr(t.kind, "value", t.kind)).upper()
                     for t in self.elem_types}
            emap = {e.id: e for e in self.elements}
            for eid, target in sorted(lsp.targets.items()):
                e = emap.get(eid)
                if e is None:
                    errs.append(f"2D 索长闭合目标单元 {eid} 不存在")
                    continue
                kind = kinds.get(e.type_id, "")
                if kind != "CABLE":
                    errs.append(f"2D 索长闭合目标单元 {eid} 必须是 CABLE"
                                f"（当前 {kind or '未知'}）")
                if target <= 0.0:
                    errs.append(f"2D 索长闭合目标单元 {eid} 的目标索力 T* 必须大于 0")

        # 2D 平面索力优化契约（第十四次 opt-in）：默认 None 时零校验成本。
        # 目标 CABLE / 登记 BEAM 端必须存在且类型对、索力箱显式合法；做不到
        # 就显式中文报错，不静默跳过、不拿别的单元类型冒充、不替设计猜参数。
        if self.opt_2d is not None:
            osp = self.opt_2d
            if not osp.targets:
                errs.append("2D 索力优化契约 *CABLE_OPT2D 没有给任何 CABLE 初始名义索力 T0")
            if not osp.moments:
                errs.append(
                    "2D 索力优化契约 *CABLE_OPT2D 没有登记任何 BEAM 端弯矩"
                    "（min max|M| 没有对象）")
            if not (0.0 < osp.t_min < osp.t_max):
                errs.append(
                    "2D 索力优化契约 *CABLE_OPT2D 的索力箱必须显式给且 0 < TMIN < TMAX")
            o_kinds = {t.id: str(getattr(t.kind, "value", t.kind)).upper()
                       for t in self.elem_types}
            o_emap = {e.id: e for e in self.elements}
            for eid in sorted(osp.targets):
                e = o_emap.get(eid)
                if e is None:
                    errs.append(f"2D 索力优化目标 CABLE 单元 {eid} 不存在")
                    continue
                kind = o_kinds.get(e.type_id, "")
                if kind != "CABLE":
                    errs.append(f"2D 索力优化目标单元 {eid} 必须是 CABLE"
                                f"（当前 {kind or '未知'}）")
            for elem, end in osp.moments:
                e = o_emap.get(elem)
                if e is None:
                    errs.append(f"2D 索力优化登记梁端单元 {elem} 不存在")
                    continue
                kind = o_kinds.get(e.type_id, "")
                if kind != "BEAM":
                    errs.append(f"2D 索力优化登记梁端单元 {elem} 必须是 BEAM"
                                f"（当前 {kind or '未知'}）")
        return errs

    # ------------------------------------------------------------ 摘要

    def summary(self) -> str:
        counts: dict[str, int] = {}
        for e in self.elements:
            t = next((t for t in self.elem_types if t.id == e.type_id), None)
            k = t.kind.value if t else f"?{e.type_id}"
            counts[k] = counts.get(k, 0) + 1
        kinds = "、".join(f"{k}×{v}" for k, v in counts.items()) or "无"
        xmin = min((n.x for n in self.nodes), default=0.0)
        xmax = max((n.x for n in self.nodes), default=0.0)
        ymax = max((n.y for n in self.nodes), default=0.0)
        return (
            f"{self.title} ｜ 节点 {len(self.nodes)}，单元 {len(self.elements)}（{kinds}）\n"
            f"跨度 {xmax - xmin:.2f} m，最大高度 {ymax:.2f} m ｜ "
            f"约束 {len(self.boundaries)}，节点荷载 {len(self.nodal_loads)}，"
            f"单元荷载 {len(self.elem_loads)}，自重 {'计' if self.gravity else '不计'}"
        )

    # ------------------------------------------------------------ 导出

    def to_dat(self, compact: bool = False) -> str:
        """生成 FEM-Eigen `.dat`（new format）文本。

        与 fem_eigen_export.spec_to_dat 共用同一套关键字约定，注意两点：
        - `*EN,id,n1,n2` 里 id 是单元自身的编号；
        - `*GRAVITY` 必须显式写出，因为求解器 gy 默认就是 -9.81。

        `compact`（第十七次，**默认 False**）：节点走 `*FILL`、单元走
        `*DO … *ENDDO`，由 `compact_dat_2d.py` 独立实现（2D 与 3D 两链正交，
        不 import 3D 压缩器）。每个宏都先做可逆性自检，内核 preprocess
        展开后必须与逐行版是同一个模型；压不动就逐行，绝不静默近似。
        默认 False 时本函数**逐位不变**，12 格 `DEFAULT_DAT_SHA` 与 FE
        37 个黄金基线都不刷新。单梁 `fem_eigen_export.spec_to_dat` 不在本轮
        覆盖范围内，仍逐行写出。
        """
        if self.elastic_links or self.rigid_links or self.beam_offsets:
            raise ValueError(
                "弹性连接/刚性连接/梁端刚域是 Midas-only 边界，FEM-Eigen 2D "
                "没有同构输入；请用 midas_links.py 导出 Midas payload，不要静默丢进 .dat")
        out: list[str] = []
        out.append("# 由 fe_nl_preprocessor 自动生成（桥梁规范模型 BridgeSpec）")
        out.append("# 目标格式：FEM-Eigen new format，见 FEM-Eigen/input_format.md")
        if self.note:
            out.append(f"# 模型描述：{self.note}")
        out.append("*TITLE")
        out.append(self.title)
        out.append("")

        if self.analysis != "LINEAR":
            out.append("! 分析类型（NONLINEAR = 轴向单元几何非线性 + 索/杆开关）")
            bits = [f"TYPE={self.analysis}"]
            if self.nonlinear_tol > 0.0:
                bits.append(f"TOL={self.nonlinear_tol:.6g}")
            if self.nonlinear_max_iter > 0:
                bits.append(f"MAXITER={self.nonlinear_max_iter}")
            if self.nonlinear_load_steps > 0:
                bits.append(f"STEPS={self.nonlinear_load_steps}")
            if not self.nonlinear_line_search:
                bits.append("LINESEARCH=OFF")
            if not self.nonlinear_throw:
                bits.append("THROW=OFF")
            out.append("*ANALYSIS " + " ".join(bits))
            out.append("")

        out.append("! 单元类型")
        out.append("*ET")
        for t in self.elem_types:
            out.append(f"{t.id} {t.kind.value}")
        out.append("")

        out.append("! 材料（E:Pa  DENS:kg/m3  给 DENS 即自动计自重）")
        out.append("*MP")
        for m in self.materials:
            line = f"{m.id} E={m.E:.6g} ALPX={m.alpx:.6g} DENS={m.dens:.6g}"
            # NU 只在显式给定时追加：默认 0 的 .dat 与历史逐字节相同。
            if m.nu > 0.0:
                line += f" NU={m.nu:.6g}"
            out.append(line)
        out.append("")

        out.append("! 实常数")
        out.append("*R")
        for t in self.elem_types:
            f = [f"A={t.A:.6g}"]
            if t.I is not None:
                f.append(f"I={t.I:.6g}")
            if t.WT is not None:
                f.append(f"WT={t.WT:.6g}")
            if t.WB is not None:
                f.append(f"WB={t.WB:.6g}")
            if t.H is not None:
                f.append(f"H={t.H:.6g}")
            if t.addmass is not None:
                f.append(f"ADDMASS={t.addmass:.6g}")
            if t.istrn is not None:
                f.append(f"ISTRN={t.istrn:.6g}")
            if t.h_th_mm > 0.0:
                f.append(f"HTH={t.h_th_mm:.6g}")
            # 剪切修正系数：只有 >0 才写，默认 K=0 时 .dat 逐字节不变。
            if t.K > 0.0:
                f.append(f"K={t.K:.6g}")
            out.append(f"{t.id} " + " ".join(f))
        out.append("")

        # 温度梯度宽度剖面（opt-in）：只在确有 *TEMP_PROFILE/*STAGE_TEMP_PROFILE
        # 时写出，且只写有真实剖面的元素类型；默认无温度时零字节变化。
        has_prof = bool(self.temp_profiles) or any(st.temp_profiles for st in self.stages)
        if has_prof:
            rows: list[str] = []
            for t in self.elem_types:
                for pt in t.temp_section:
                    rows.append(f"{t.id} {pt.z:.8g} {pt.width:.8g}")
            if rows:
                out.append("! 温度梯度截面宽度剖面（z 自顶向下 m / width m）")
                out.append("*TEMP_SECTION")
                out.extend(rows)
                out.append("")

        if compact:
            out.append("! 紧凑写法：*FILL 补等间距节点、*DO 展开规则单元"
                       "（内核可读回；每个宏都经过可逆性自检）")
        out.append("! 节点：id x y")
        out.append("*NODE")
        if compact:
            out.extend(compact_dat_2d.compress_nodes(
                [(n.id, n.x, n.y) for n in self.nodes]))
        else:
            for n in self.nodes:
                out.append(f"{n.id} {n.x:.6f} {n.y:.6f}")
        out.append("")

        out.append("! 单元：按类型分组，组内 *EN,id,n1,n2")
        for t in self.elem_types:
            group = [e for e in self.elements if e.type_id == t.id]
            if not group:
                continue
            out.append(f"*TYPE,{t.id}")
            out.append(f"*MAT,{t.mat}")
            out.append(f"*REAL,{t.id}")
            if compact:
                out.extend(compact_dat_2d.compress_elements(
                    [(e.id, e.n1, e.n2) for e in group]))
            else:
                for e in group:
                    out.append(f"*EN,{e.id},{e.n1},{e.n2}")
        out.append("")

        out.append("! 边界约束（1=u, 2=v, 3=θ）")
        out.append("*BOUNDARY")
        for b in self.boundaries:
            # 自由度写法先规范化：内核 parseRange("1-2-3") 会静默截成 1..2。
            line = f"{b.node} {_dof_ranges(b.dofs)} {b.value:.6g}"
            if b.k > 0:
                line += f" K={b.k:.6g}"
            out.append(line)
        out.append("")

        # 2D 梁端释放（opt-in）：默认空表时一个字节都不多写。
        if self.releases:
            out.append("! 梁端释放（I/J；N/V/M）")
            out.append("*RELEASE")
            for r in self.releases:
                out.append(f"{r.elem} {r.end_code} " + " ".join(r.types))
            out.append("")

        if self.nodal_loads:
            out.append("! 节点集中荷载（N，向下为负）")
            out.append("*CLOAD")
            for ld in self.nodal_loads:
                out.append(f"{ld.node} {ld.dof} {ld.value:.6g}")
            out.append("")

        if self.elem_loads:
            out.append("! 单元均布荷载（N/m，向下为负）")
            out.append("*ELEMENT_LOAD")
            for ld in self.elem_loads:
                hi = ld.e_to if ld.e_to is not None else ld.e_from
                rng = str(ld.e_from) if hi == ld.e_from else f"{ld.e_from}-{hi}"
                q2 = ld.q if ld.q2 is None else ld.q2
                out.append(f"{rng} {ld.dir} {ld.q:.6g} {q2:.6g}")
            out.append("")

        # 显式自重/二期恒载（opt-in）：默认空表时一个字节都不多写。
        if self.self_weights:
            out.append("! 显式自重/二期恒载（跟随重力方向，与自动自重相加）")
            out.append("*SELF_WEIGHT")
            for sw in self.self_weights:
                who = "ALL" if sw.elem is None else str(sw.elem)
                out.append(f"{who} {sw.rule} {sw.value:.6g}")
            out.append("")

        member_h = any(t.h_th_mm > 0.0 for t in self.elem_types)
        jtg_creep = (self.creep_rh > 0.0 and self.creep_fcm > 0.0
                     and (self.creep_h > 0.0 or member_h))
        if jtg_creep:
            out.append("! 徐变：JTG 3362 附录 C.2.1。没写湿度时二维阶段不徐变。")
            h_bit = f" H={self.creep_h:.6g}" if self.creep_h > 0.0 else ""
            out.append(
                "*CREEP_MODEL MODEL=JTG3362 "
                f"RH={self.creep_rh:.6g}{h_bit} "
                f"FCM={self.creep_fcm:.6g} T0={self.creep_t0:.6g}"
                + (f" TS={self.shrinkage_ts:.6g}" if self.shrinkage_ts > 0.0 else ""))
            out.append("")

        # 徐变的解析式模型（非 JTG 规范曲线）：MODEL 非 CURVE 时内核走
        # φ(t)=φ0·(Δt/(βH+Δt))^power。与上面的 JTG 分支互斥（校验层拦）。
        if (not jtg_creep) and (self.creep_model
                                or self.creep_phi0 > 0.0
                                or self.creep_beta_h > 0.0
                                or self.creep_power > 0.0):
            out.append("! 徐变：解析式 φ(t)=φ0·(Δt/(βH+Δt))^power（opt-in）")
            kv = [f"MODEL={self.creep_model or 'USER'}"]
            if self.creep_phi0 > 0.0:
                kv.append(f"PHI0={self.creep_phi0:.6g}")
            if self.creep_t0 > 0.0:
                kv.append(f"T0={self.creep_t0:.6g}")
            if self.creep_beta_h > 0.0:
                kv.append(f"BETA_H={self.creep_beta_h:.6g}")
            if self.creep_power > 0.0:
                kv.append(f"POWER={self.creep_power:.6g}")
            out.append("*CREEP_MODEL " + " ".join(kv))
            out.append("")

        # 用户徐变时间曲线（MODEL=CURVE 插值）：点给定时内核按时间线性内插。
        if self.creep_curve:
            out.append("! 徐变时间曲线（t d, φ；MODEL=CURVE 内插，opt-in）")
            out.append("*CREEP_CURVE")
            for t, phi in self.creep_curve:
                out.append(f"{t:.6g} {phi:.6g}")
            out.append("")

        # 收缩的解析式模型与时间曲线（与徐变同构，键名不同）。
        if (self.shrinkage_model or self.shrinkage_ecs_inf > 0.0
                or self.shrinkage_alpha_ds > 0.0 or self.shrinkage_power > 0.0):
            out.append("! 收缩：解析式 εcs(t)=εcs∞·(Δt/(αds+Δt))^power（opt-in）")
            kv = [f"MODEL={self.shrinkage_model or 'USER'}"]
            if self.shrinkage_ecs_inf > 0.0:
                kv.append(f"ECS_INF={self.shrinkage_ecs_inf:.6g}")
            if self.shrinkage_ts > 0.0:
                kv.append(f"TS={self.shrinkage_ts:.6g}")
            if self.shrinkage_alpha_ds > 0.0:
                kv.append(f"ALPHA_DS={self.shrinkage_alpha_ds:.6g}")
            if self.shrinkage_power > 0.0:
                kv.append(f"POWER={self.shrinkage_power:.6g}")
            out.append("*SHRINKAGE_MODEL " + " ".join(kv))
            out.append("")
        if self.shrinkage_curve:
            out.append("! 收缩时间曲线（t d, εcs；MODEL=CURVE 内插，opt-in）")
            out.append("*SHRINKAGE_CURVE")
            for t, ecs in self.shrinkage_curve:
                out.append(f"{t:.6g} {ecs:.6g}")
            out.append("")

        # 2D 温度荷载（opt-in）：默认 None / 空表时一个字节都不多写。
        if self.uniform_temperature is not None:
            out.append("! 全桥均匀温度荷载（℃）")
            out.append("*TEMPERATURE")
            out.append(f"{self.uniform_temperature:.6g}")
            out.append("")
        if self.element_temperatures:
            out.append("! 单元温度荷载（UNIFORM/GRADIENT，℃）")
            out.append("*ELEMENT_TEMPERATURE")
            for t in self.element_temperatures:
                for es in _expand_elem_selector(t.elements):
                    out.append(f"{es} {t.kind} {t.dT:.6g}")
            out.append("")

        # 规范竖向温度梯度（opt-in）：与 GRADIENT 不是一回事，见 TempProfileDef。
        if self.temp_profiles:
            out.append("! 规范竖向温度梯度（顶面 T1、深度 A 处 T2、到 B 归零）")
            out.append("*TEMP_PROFILE")
            for tp in self.temp_profiles:
                for es in _expand_elem_selector(tp.elements):
                    kv = [f"T1={tp.T1:.6g}", f"T2={tp.T2:.6g}",
                          f"A={tp.A:.6g}"]
                    if tp.B > 0.0:
                        kv.append(f"B={tp.B:.6g}")
                    if tp.H > 0.0:
                        kv.append(f"H={tp.H:.6g}")
                    out.append(f"{es} " + " ".join(kv))
            out.append("")

        out.append("! 自重开关（必须显式给出：求解器 gy 默认 -9.81）")
        out.append("*GRAVITY")
        out.append(f"0 {self.gravity:.6g}")
        out.append("")

        # 多自由度约束方程（opt-in）：罚函数实现，先给罚系数再给方程。
        if self.ces:
            if self.ce_penalty > 0.0:
                out.append("! 约束方程罚系数（缺省由内核按最大对角元自动取 1e8·max")
                out.append(f"*CE_PARAMETER PENALTY={self.ce_penalty:.6g}")
            out.append("! 约束方程 Σcoef·u = constant（多重约束/刚臂/主从）")
            out.append("*CE")
            for ce in self.ces:
                terms = " ".join(f"{n} {d} {c:.6g}" for n, d, c in ce.terms)
                out.append(f"{ce.id} {ce.constant:.6g} {terms}")
            out.append("")

        # 2D 分项预应力损失（第十次 opt-in）：默认空表时一个字节都不多写。
        # 内核在整份 .dat 读完后才解析 LOSSREF，故表与束出现在施工阶段之前
        # 不影响解析；这一段只在用户显式填了参数时才出现。
        if self.prestress_losses:
            out.append("! 2D 非阶段预应力分项损失（JTG 3362 §6.2，opt-in）")
            out.append("*PRESTRESS_LOSS")
            for tid in sorted(self.prestress_losses):
                out.append(self.prestress_losses[tid].to_dat(tid))
            out.append("")
        if self.prestresses:
            out.append("! 2D 非阶段预应力束（LOSSREF 引用上表，opt-in）")
            out.append("*PRESTRESS")
            for ps in self.prestresses:
                out.append(ps.to_dat())
            out.append("")

        # 2D 平面索长闭合（第十三次 opt-in）：默认 length_2d=None 时一个字节
        # 都不多写；只有用户显式给出「哪根 CABLE、目标索力 T*」才写契约段。
        # 内核在整份 .dat 读完后才解析，出现在施工阶段之前不影响解析。
        if self.length_2d is not None and self.length_2d.targets:
            out.append("! 2D 平面索长闭合目标索力契约（opt-in，默认不写）")
            out.append(self.length_2d.to_dat())
            out.append("")

        # 2D 平面索力优化（第十四次 opt-in）：默认 opt_2d=None 时一个字节
        # 都不多写；只有用户显式给出「索力箱 + 逐索 T0 + 登记梁端」才写契约段。
        # 内核在整份 .dat 读完后才解析，出现在施工阶段之前不影响解析。
        if self.opt_2d is not None and self.opt_2d.targets:
            out.append("! 2D 平面索力优化目标与显式索力箱契约（opt-in，默认不写）")
            out.append(self.opt_2d.to_dat())
            out.append("")

        if self.stages:
            out.append("! 施工阶段：ACTIVE=/DEACTIVE= 激活/钝化单元")
            out.append("*STAGE")
            for s in self.stages:
                parts = [str(s.id)]
                if s.activate:
                    parts.append("ACTIVE=" + _int_ranges(s.activate))
                if s.deactivate:
                    parts.append("DEACTIVE=" + _int_ranges(s.deactivate))
                if s.time:
                    parts.append(f"TIME={s.time:.6g}")
                if s.prestress_release:
                    parts.append("PRESTRESS_OFF=" + ",".join(
                        f"{int(a)}:{int(b)}" for a, b in sorted(s.prestress_release)))
                if s.prestress_reactivate:
                    parts.append("PRESTRESS_ON=" + ",".join(
                        f"{int(a)}:{int(b)}" for a, b in sorted(s.prestress_reactivate)))
                if s.fatigue:
                    parts.append("FATIGUE=1")
                out.append(" ".join(parts))
            out.append("")
            if any(s.loads for s in self.stages):
                out.append("*STAGE_LOAD")
                for s in self.stages:
                    for ld in s.loads:
                        out.append(f"{s.id} NODE={ld.node} DOF={ld.dof} "
                                   f"VALUE={ld.value:.6g}")
                out.append("")
            if any(s.elem_loads for s in self.stages):
                out.append("*STAGE_ELEMENT_LOAD")
                for s in self.stages:
                    for ld in s.elem_loads:
                        out.append(f"{s.id} ELEM={_int_ranges(ld.elems)} "
                                   f"DIR={ld.dir} Q1={ld.q1:.6g} Q2={ld.q2:.6g}")
                out.append("")
            if any(s.prestresses for s in self.stages):
                out.append("! 逐跨张拉：阶段内等效荷载法（内核强制 EQUIV），"
                           "Pe=P*LOSS 为有效预加力")
                out.append("*STAGE_PRESTRESS")
                for s in self.stages:
                    for ps in s.prestresses:
                        out.append(ps.to_dat(s.id))
                out.append("")

            # 阶段内支座体系转换（支架/临时支墩的增与拆）：内核先移除后添加。
            if any(s.added_boundaries for s in self.stages):
                out.append("! 阶段内新增约束（支架/临时支墩）")
                out.append("*STAGE_BOUNDARY")
                for s in self.stages:
                    for b in s.added_boundaries:
                        bits = [str(s.id), f"NODE={b.node}",
                                f"DOF={_dof_ranges(b.dofs)}"]
                        if b.value:
                            bits.append(f"VALUE={b.value:.6g}")
                        out.append(" ".join(bits))
                out.append("")
            if any(s.removed_boundaries for s in self.stages):
                out.append("! 阶段内解除约束（落架/体系转换）")
                out.append("*STAGE_UNBOUNDARY")
                for s in self.stages:
                    for b in s.removed_boundaries:
                        out.append(f"{s.id} NODE={b.node} DOF={_dof_ranges(b.dofs)}")
                out.append("")

            # 阶段内卸除已累计荷载（施工临时堆载、张拉设备反力）。
            if any(s.unloads for s in self.stages):
                out.append("! 阶段内卸除已累计荷载")
                out.append("*STAGE_UNLOAD")
                for s in self.stages:
                    for u in s.unloads:
                        if u.elems:
                            out.append(f"{s.id} ELEM={_int_ranges(u.elems)}")
                        else:
                            out.append(f"{s.id} NODE={u.node} "
                                       f"DOF={_dof_ranges(u.dofs)}")
                out.append("")

            # 阶段内直接给徐变/收缩（与 TIME 互斥：内核写 TIME 时走龄期曲线）。
            if any(s.creep_specs for s in self.stages):
                out.append("! 阶段内徐变折减 E=E0/(1+χ·φ)（不写 TIME 时生效）")
                out.append("*STAGE_CREEP")
                for s in self.stages:
                    for cs in s.creep_specs:
                        who = "ALL" if not cs.elems else _int_ranges(cs.elems)
                        out.append(f"{s.id} {who} PHI={cs.phi:.6g} "
                                   f"CHI={cs.chi:.6g}")
                out.append("")
            if any(s.shrinkage_specs for s in self.stages):
                out.append("! 阶段内收缩应变（正值缩短）")
                out.append("*STAGE_SHRINKAGE")
                for s in self.stages:
                    for sh in s.shrinkage_specs:
                        who = "ALL" if not sh.elems else _int_ranges(sh.elems)
                        out.append(f"{s.id} {who} ECS={sh.ecs:.6g}")
                out.append("")

            # 阶段内竖向温度梯度：顶层 *TEMP_PROFILE 在阶段里会被内核清空，
            # 所以阶段算温度必须写这一段。
            if any(s.temp_profiles for s in self.stages):
                out.append("! 阶段内竖向温度梯度（顶层 *TEMP_PROFILE 不参与阶段）")
                out.append("*STAGE_TEMP_PROFILE")
                for s in self.stages:
                    for tp in s.temp_profiles:
                        # 阶段段的 who 由 parseIntList 解析，支持 "1-5"/"1,3"/ALL，
                        # 与顶层 *TEMP_PROFILE 的 parseRange 不同，故原样透传。
                        es = "ALL" if not tp.elements or tp.elements.upper() == "ALL" \
                            else tp.elements.strip()
                        kv = [f"T1={tp.T1:.6g}", f"T2={tp.T2:.6g}",
                              f"A={tp.A:.6g}"]
                        if tp.B > 0.0:
                            kv.append(f"B={tp.B:.6g}")
                        if tp.H > 0.0:
                            kv.append(f"H={tp.H:.6g}")
                        out.append(f"{s.id} {es} " + " ".join(kv))
                out.append("")

        # 预拱度反算 / 实测反馈 / 正装-倒拆迭代（opt-in，全部需 example_stage.exe
        # 的对应开关才真正运行；这里只保证输入契约能写出来）。
        if self.cambers:
            out.append("! 预拱度反算目标（example_stage.exe --camber-iterate 才执行）")
            out.append("*CAMBER")
            for c in self.cambers:
                out.append(f"{c.node} {c.dof} {c.target:.6g}")
            out.append("")
        if self.feedbacks:
            out.append("! 实测反馈（example_stage.exe --feedback 才执行）")
            out.append("*FEEDBACK")
            for f in self.feedbacks:
                out.append(f"{f.node} {f.dof} {f.measured:.6g}")
            out.append("")
        if self.stage_targets:
            out.append("! 正装-倒拆迭代的目标响应（配合 *STAGE_CONTROL）")
            out.append("*STAGE_TARGET")
            for tg in self.stage_targets:
                bits = [f"TYPE={tg.kind}", f"VALUE={tg.value:.6g}"]
                if tg.kind in ("DISP", "REACTION"):
                    bits += [f"NODE={tg.node}", f"DOF={tg.dof}"]
                else:
                    bits += [f"ELEM={tg.elem}", f"COMPONENT={tg.component}",
                             f"END={tg.end}"]
                if tg.weight != 1.0:
                    bits.append(f"WEIGHT={tg.weight:.6g}")
                out.append(" ".join(bits))
            out.append("")
        if self.stage_controls:
            out.append("! 正装-倒拆迭代的控制变量（阶段 + 第几束预应力）")
            out.append("*STAGE_CONTROL")
            for c in self.stage_controls:
                bits = [f"STAGE={c.stage}", f"PRESTRESS={c.prestress_index}"]
                if c.upper > 0.0:
                    bits += [f"LOWER={c.lower:.6g}", f"UPPER={c.upper:.6g}"]
                out.append(" ".join(bits))
            out.append("")
        if self.stage_constraints:
            out.append("! 带上下界的阶段目标约束")
            out.append("*STAGE_CONSTRAINT")
            for sc in self.stage_constraints:
                tg = sc.target
                bits = [f"TYPE={tg.kind}", f"VALUE={tg.value:.6g}"]
                if tg.kind in ("DISP", "REACTION"):
                    bits += [f"NODE={tg.node}", f"DOF={tg.dof}"]
                else:
                    bits += [f"ELEM={tg.elem}", f"COMPONENT={tg.component}",
                             f"END={tg.end}"]
                if sc.upper > 0.0:
                    bits += [f"LOWER={sc.lower:.6g}", f"UPPER={sc.upper:.6g}"]
                out.append(" ".join(bits))
            out.append("")

        if self.lanes:
            out.append("! 车道荷载（JTG D60 影响线最不利布载包络）")
            out.append("*LANE_LOAD")
            for i, ln in enumerate(self.lanes, 1):
                parts = [f"{i}", f"NODES={_int_ranges(ln.nodes)}"]
                if ln.code == "JTG_D60":
                    # 交给内核按规范自动填充 qk/Pk（含 Pk 随跨径内插），
                    # 不再手写 Q/P 以免两处打架。
                    parts.append("CODE=JTG_D60")
                else:
                    if ln.q:
                        parts.append(f"Q={ln.q:.6g}")
                    if ln.p:
                        parts.append(f"P={ln.p:.6g}")
                parts.append(f"DIR={ln.dir}")
                if ln.method != "LINEAR":
                    parts.append(f"METHOD={ln.method}")
                # 冲击系数：1.0 表示交给内核按竖弯基频自动取 1+μ；
                # 显式给别的值就直接写 IMPACT（已是 1+μ，不是 μ）。
                if ln.impact != 1.0:
                    parts.append(f"IMPACT={ln.impact:.6g}")
                out.append(" ".join(parts))
            out.append("")

        if self.influences:
            # 自定义影响线目标：只有定义了才写，空表时旧 .dat 逐字节不变。
            # 内核要求同时有 *LANE_LOAD（s 坐标与加载点都来自车道节点）。
            out.append("! 自定义影响线目标（单位荷载沿车道逐位置）")
            out.append("*INFLUENCE")
            for inf in self.influences:
                out.append(inf.to_dat())
            out.append("")

        if self.creep_specs:
            # 顶层徐变：readModel2D 末尾 processTimeEffects(now=0) 直接折减 E。
            out.append("! 顶层徐变折减（无需施工阶段；E ← E0/(1+χφ)）")
            out.append("*CREEP")
            for cs in self.creep_specs:
                out.append(cs.to_dat())
            out.append("")

        if self.shrinkage_specs:
            out.append("! 顶层收缩（无需施工阶段；按负温度应变等效）")
            out.append("*SHRINKAGE")
            for sh in self.shrinkage_specs:
                out.append(sh.to_dat())
            out.append("")

        if self.fatigue_2d is not None and self.fatigue_2d.bins:
            out.append("! 2D 施工阶段循环退化数据（opt-in：*STAGE FATIGUE=1 + "
                       "*FATIGUE2D；唯象刚度折减，不构成规范疲劳验算判定）")
            out.append("*FATIGUE2D")
            out.extend(self.fatigue_2d.to_dat())
            out.append("")

        out.append("*END")
        return "\n".join(out) + "\n"


# ---------------------------------------------------------------- 材料库

MATERIAL_LIB: dict[str, MaterialDef] = {
    "钢材 Q345": MaterialDef(id=1, name="钢材 Q345", E=2.06e11, alpx=1.2e-5, dens=7850.0),
    "混凝土 C50": MaterialDef(id=1, name="混凝土 C50", E=3.45e10, alpx=1.0e-5, dens=2500.0),
}


def _mat(name: str) -> MaterialDef:
    return MATERIAL_LIB.get(name, MATERIAL_LIB["钢材 Q345"]).model_copy(deep=True)


def _section_props(shape: str, h: float, b: float,
                   tw: float | None = None, tf: float | None = None) -> dict:
    """复用梁单元那套参数化截面库，保证两条路径的截面属性算法一致。"""
    from model_spec import Section
    from section_lib import section_properties

    return section_properties(Section(shape=shape, h=h, b=b, tw=tw, tf=tf))


def _elem_type_from_section(tid: int, kind: ElemKind, shape: str, h: float, b: float,
                            tw: float | None = None, tf: float | None = None,
                            addmass: float | None = None) -> ElemTypeDef:
    p = _section_props(shape, h, b, tw, tf)
    if kind == ElemKind.BEAM:
        temp_section: list[TempSectionPoint] = []
        if shape in ("box", "i_beam", "circular"):
            from temperature_gradient import width_profile_for_shape
            pts = width_profile_for_shape(shape, b, h, tw, tf)
            temp_section = [TempSectionPoint(z=z, width=w) for z, w in pts]
        return ElemTypeDef(id=tid, kind=kind, A=p["A"], I=p["I"],
                           WT=p.get("W"), WB=p.get("W"), H=h, addmass=addmass,
                           temp_section=temp_section)
    return ElemTypeDef(id=tid, kind=kind, A=p["A"], addmass=addmass)


def _nearest_node(nodes: list[NodeDef], x: float, y: float = 0.0) -> int:
    return min(nodes, key=lambda n: (n.x - x) ** 2 + (n.y - y) ** 2).id


# ---------------------------------------------------------------- 建造器 1：梁桥


def build_beam_bridge(
    span: float = 30.0,
    n_spans: int = 1,
    n_elem: int | None = None,
    shape: str = "box",
    h: float = 2.0,
    b: float = 8.0,
    tw: float | None = 0.02,
    tf: float | None = 0.025,
    material: str = "钢材 Q345",
    udl_kN: float = 0.0,
    point_kN: float = 0.0,
    gravity: float = -9.81,
    staged: bool = False,
    q2_kN: float = 0.0,
    stage_tension_kN: float = 0.0,
    stage_tension_e: float = 0.0,
    stage_tension_loss: float = 1.0,
    stage_tension_Ap_mm2: float = 0.0,
    stage_tension_Ep_GPa: float = 195.0,
    stage_tension_fpk_MPa: float = 1860.0,
    lane: bool = False,
    creep_rh: float = 0.0,
    creep_h: float = 0.0,
    creep_fcm: float = 0.0,
    creep_t0: float = 7.0,
    creep_t_end: float = 0.0,
    shrinkage_ts: float = 0.0,
    age_creep: Any = None,
    stage_tension_F: float = 0.0,
    # opt-in 逐跨归一化曲线线形（与 3D 同名参数同格式；e/sag 相对形心向上为正）
    stage_tension_profile: Any = None,
    stage_lifecycle: Any = None,
    stage_unloads: Any = None,
) -> BridgeSpec:
    """简支 / 连续梁桥。用于与拱桥、桁架桥在同一内核上做对比。

    `staged=True`：逐跨施工（每跨一个阶段，激活该跨单元 + 施加该跨一期
    恒载 udl_kN，自重按激活单元自动计入）；`q2_kN` 为二期铺装，合拢后
    最后一个阶段全桥施加。`lane=True`：生成 JTG D60 车道荷载影响线包络。

    `stage_tension_kN > 0`：每个逐跨阶段给该跨挂一条 `*STAGE_PRESTRESS`
    （等效荷载法）。`stage_tension_e` 是钢束端部偏心（m，向下为正），
    `stage_tension_loss` 是**总**损失系数（Pe = P·loss，默认 1.0 不扣损失）。
    `stage_tension_F` 是曲线束跨中下垂量（m，向下为正，写入内核
    `*STAGE_PRESTRESS F=`；0=直线筋）。
    ``stage_tension_profile`` 为 opt-in 归一化线形 JSON/对象（格式同 3D：
    PARABOLIC 的 e0/e1/sag 或 POLYLINE 的 points[{s,e}]，e/sag **向上为正**，
    s 为 0..1 跨内归一化里程）。建造器按每跨梁节点采样后换算成内核
    `*STAGE_PRESTRESS PROFILE=` 的向下为正口径；与标量 e/F 互斥，默认空不写
    PROFILE、既有 `.dat` 逐位不变。
    默认 0 时完全不写该段，既有 `.dat` 逐位不变。
    `stage_tension_Ap_mm2` / `stage_tension_Ep_GPa` / `stage_tension_fpk_MPa`
    只写入 Python 侧 `StagePrestressDef` 供阶段 PSC 辅助表使用，不写 `.dat`。
    `stage_lifecycle` 是 opt-in 的阶段束放张/重新激活配置（JSON 字符串或
    解析后的列表，形如 `[{"stage":4,"release":[[1,1]],"time":150},`
    `{"stage":5,"reactivate":[[1,1]],"time":200}]`）；缺省空不改变
    `.dat`，非空要求已开启逐跨施工且 `stage_tension_kN > 0`，必要时按连续
    阶段号追加空阶段承载动作。可与 `stage_evolve=True` 同时使用：追加阶段
    （或原 `TIME=0` 阶段）可用 `time` 给出龄期；放张期间保留首次张拉 `t0`
    与理论龄期状态，但不施加结构预应力，重新激活按当前龄期有效力恢复。
    同样支持与 ``stage_tension_profile`` 同用：放张/重新激活沿用同一组逐节点
    PROFILE 等效荷载（精确反向 / 恢复），不再限于旧 E1/E2/F 线形。
    ``age_creep`` 为 opt-in 阶段龄期徐变/收缩配置（JSON 或对象，格式与 3D 的
    ``parse_age_creep_params_3d`` 相同：``PHI0`` 解析曲线或 ``JTG`` 规范曲线）；
    启用时必须给 ``creep_t_end > creep_t0``，非逐跨施工会自动生成加载/读数
    两阶段，逐跨施工会自动补齐阶段 ``TIME`` 并追加最终读数阶段；生命周期追加
    阶段须在 entry 中给正龄期。默认 None 时不改变既有 JTG/弹性输出。
    ``stage_unloads`` 为 opt-in 阶段卸荷配置（JSON 字符串/列表），每项
    ``{"stage": 2, "elems": [1, 2]}`` 按单元卸除此前累计均布荷载，或
    ``{"stage": 2, "node": 5, "dofs": "2"}`` 按节点自由度卸除累计节点荷载。
    要求已生成至少两个施工阶段（逐跨施工且跨数≥2，或配置 ``age_creep``
    生成加载/读数阶段）；stage 必须是现有阶段号。默认 None 不写
    ``*STAGE_UNLOAD``，既有 ``.dat`` 逐位不变。
    """
    from grillage_3d import parse_age_creep_params_3d

    age_params = parse_age_creep_params_3d(age_creep)
    age_mode = str(age_params.get("mode") or "")
    try:
        creep_t_end = float(creep_t_end)
    except (TypeError, ValueError) as exc:
        raise ValueError("creep_t_end 必须为有限数值") from exc
    if not math.isfinite(creep_t_end) or creep_t_end < 0.0:
        raise ValueError("creep_t_end 必须为非负有限数")
    eff_rh, eff_h, eff_fcm = creep_rh, creep_h, creep_fcm
    eff_t0, eff_ts = creep_t0, shrinkage_ts
    eff_phi0, eff_beta_h, eff_power = 0.0, 0.0, 0.0
    if age_mode:
        if any(abs(float(v or 0.0)) > 0.0
               for v in (creep_rh, creep_h, creep_fcm, shrinkage_ts)):
            raise ValueError(
                "age_creep 与 creep_rh/creep_h/creep_fcm/shrinkage_ts "
                "旧参数只能取一")
        age_t0 = float(age_params["creep_t0"])
        if abs(float(creep_t0) - 7.0) > 1e-12 and abs(
                float(creep_t0) - age_t0) > 1e-12:
            raise ValueError(
                f"creep_t0={creep_t0:g} 与 age_creep.creep_t0={age_t0:g} 不一致")
        if creep_t_end <= age_t0:
            raise ValueError(
                "启用 2D 阶段龄期徐变曲线必须给 creep_t_end > t0"
                f"（当前 t0={age_t0:g} d）")
        eff_t0 = age_t0
        if age_mode == "PHI0":
            eff_phi0 = float(age_params["creep_phi0"])
            eff_beta_h = float(age_params["creep_beta_h"])
            eff_power = float(age_params["creep_power"])
            eff_rh = eff_h = eff_fcm = 0.0
            eff_ts = 0.0
        else:
            eff_rh = float(age_params["creep_rh"])
            eff_h = float(age_params["creep_h"])
            eff_fcm = float(age_params["creep_fcm"])
            eff_ts = float(age_params["shrinkage_ts"])
    if not math.isfinite(stage_tension_Ap_mm2) or stage_tension_Ap_mm2 < 0.0:
        raise ValueError("stage_tension_Ap_mm2 必须为非负有限数")
    if not math.isfinite(stage_tension_Ep_GPa) or stage_tension_Ep_GPa <= 0.0:
        raise ValueError("stage_tension_Ep_GPa 必须为正有限数")
    if not math.isfinite(stage_tension_fpk_MPa) or stage_tension_fpk_MPa <= 0.0:
        raise ValueError("stage_tension_fpk_MPa 必须为正有限数")
    if not math.isfinite(stage_tension_F):
        raise ValueError("stage_tension_F 必须为有限数")
    from tendon_geometry import parse_local_tendon_profile

    profile_spec = parse_local_tendon_profile(stage_tension_profile)
    if profile_spec is not None:
        if not staged or n_spans < 2:
            raise ValueError("2D 阶段曲线钢束线形要求 staged=True 且 n_spans>=2")
        if stage_tension_kN <= 0.0:
            raise ValueError(
                "2D 阶段曲线钢束线形需要 stage_tension_kN > 0"
                "（没有阶段束时不会应用）")
        if abs(stage_tension_e) > 1e-15 or abs(stage_tension_F) > 1e-15:
            raise ValueError(
                "stage_tension_profile 与标量 stage_tension_e / "
                "stage_tension_F 互斥；给出逐节点线形时标量应留 0")
        max_abs = profile_spec.max_abs_eccentricity()
        if max_abs > h / 2 + 1e-12 * max(1.0, h):
            raise ValueError(
                f"钢束线形最大偏心 |e|={max_abs:g} m 超出截面半高 {h/2:g} m")
    if stage_tension_kN > 0.0:
        if not staged or n_spans < 2:
            raise ValueError("逐跨张拉要求 staged=True 且 n_spans>=2")
        if not 0.0 < stage_tension_loss <= 1.0:
            raise ValueError("stage_tension_loss 必须在 (0, 1]")
        if abs(stage_tension_e) > h / 2:
            raise ValueError(
                f"钢束偏心 |e|={abs(stage_tension_e):g} m 超出截面半高 {h/2:g} m")
        if abs(stage_tension_F) > h / 2:
            raise ValueError(
                f"曲线束下垂 |F|={abs(stage_tension_F):g} m 超出截面半高 {h/2:g} m")
        if abs(stage_tension_e + stage_tension_F) > h / 2:
            raise ValueError(
                f"钢束跨中偏心 |e+F|={abs(stage_tension_e + stage_tension_F):g} m "
                f"超出截面半高 {h/2:g} m")
    n_elem = n_elem or max(20, int(round(span / 1.0)))
    n_elem = max(4, n_elem)
    # 连续梁要保证中间支座落在节点上：单元数取跨数的整数倍
    if n_spans > 1 and n_elem % n_spans:
        n_elem += n_spans - n_elem % n_spans

    nodes = [NodeDef(id=i + 1, x=span * i / n_elem, y=0.0) for i in range(n_elem + 1)]
    elements = [ElemDef(id=i + 1, type_id=1, n1=i + 1, n2=i + 2) for i in range(n_elem)]

    bnd = [BoundaryDef(node=1, dofs="1-2")]
    for k in range(1, n_spans):
        bnd.append(BoundaryDef(node=n_elem * k // n_spans + 1, dofs="2"))
    bnd.append(BoundaryDef(node=n_elem + 1, dofs="2"))
    # 去重（n_spans=1 时末端支座会与上面重复）
    seen: set[int] = set()
    boundaries = []
    for x in bnd:
        if x.node not in seen:
            seen.add(x.node)
            boundaries.append(x)

    loads: list[ElemLoadDef] = []
    if udl_kN:
        loads.append(ElemLoadDef(e_from=1, e_to=n_elem, q=-abs(udl_kN) * 1000.0))
    nloads: list[NodalLoadDef] = []
    if point_kN:
        nid = _nearest_node(nodes, span / 2, 0.0)
        nloads.append(NodalLoadDef(node=nid, dof=2, value=-abs(point_kN) * 1000.0))

    title = f"{span:.0f}m 简支梁桥" if n_spans == 1 else f"{span:.0f}m {n_spans}跨连续梁桥"

    # 逐跨施工：每跨激活单元 + 施加该跨一期恒载；自重按激活单元自动计入。
    stages: list[Stage2D] = []
    if staged and n_spans > 1:
        per = n_elem // n_spans
        profile_kernel: list[float] = []
        if profile_spec is not None:
            s_nodes = [float(j) / per for j in range(per + 1)]
            # 用户 JSON/对象按全程序统一的相对形心向上为正；内核 *STAGE_PRESTRESS
            # PROFILE 与 E1/E2/F 同号，向下为正，故此处集中换号一次。
            profile_kernel = [-float(v) for v in profile_spec.sample(s_nodes)]
        for k in range(n_spans):
            seg = list(range(k * per + 1, (k + 1) * per + 1))
            s = Stage2D(id=k + 1, activate=seg)
            if udl_kN:
                s.elem_loads.append(StageElemLoadDef(
                    elems=seg, q1=-abs(udl_kN) * 1000.0, q2=-abs(udl_kN) * 1000.0))
            if stage_tension_kN > 0.0:
                # 中间跨两端都不锁 dof1，内核 EQUIV 走自平衡轴力对分支：
                # 只有本跨受压，外围阶段不承担附加轴力。
                if profile_spec is None:
                    s.prestresses.append(StagePrestressDef(
                        elems=seg, P=abs(stage_tension_kN) * 1000.0,
                        F=stage_tension_F,
                        E1=stage_tension_e, E2=stage_tension_e,
                        loss=stage_tension_loss,
                        Ap=stage_tension_Ap_mm2 * 1e-6,
                        Ep=stage_tension_Ep_GPa * 1e9,
                        fpk=stage_tension_fpk_MPa * 1e6))
                else:
                    s.prestresses.append(StagePrestressDef(
                        elems=seg, P=abs(stage_tension_kN) * 1000.0,
                        profile=list(profile_kernel),
                        loss=stage_tension_loss,
                        Ap=stage_tension_Ap_mm2 * 1e-6,
                        Ep=stage_tension_Ep_GPa * 1e9,
                        fpk=stage_tension_fpk_MPa * 1e6))
            stages.append(s)
        if q2_kN:
            stages.append(Stage2D(
                id=n_spans + 1,
                elem_loads=[StageElemLoadDef(
                    elems=list(range(1, n_elem + 1)),
                    q1=-abs(q2_kN) * 1000.0, q2=-abs(q2_kN) * 1000.0)]))
        # 一期恒载已折进阶段荷载，不再全局施加
        loads = []

    # 写了湿度和计算龄期才把加载与读数拆成两个阶段。理论厚度可以手写，
    # 没写就用截面外轮廓的 h=2A/u。静定梁位移约放大到 1+χφ（χ=0.8）。
    if age_mode or (eff_rh > 0.0 and eff_fcm > 0.0
                    and creep_t_end > eff_t0):
        if not stages:
            seg = list(range(1, n_elem + 1))
            first = Stage2D(id=1, activate=seg, time=eff_t0)
            if udl_kN:
                first.elem_loads.append(StageElemLoadDef(
                    elems=seg, q1=-abs(udl_kN) * 1000.0, q2=-abs(udl_kN) * 1000.0))
            for ld in nloads:
                first.loads.append(StageLoadDef(
                    node=ld.node, dof=ld.dof, value=ld.value))
            stages = [first, Stage2D(id=2, time=creep_t_end)]
            loads = []
            nloads = []
        else:
            for i, s in enumerate(stages):
                if not s.time:
                    s.time = eff_t0 + i * 7.0
            if stages[-1].time + 1e-9 < creep_t_end:
                stages.append(Stage2D(id=stages[-1].id + 1, time=creep_t_end))

    # 阶段束放张/重新激活（opt-in）：空配置不改既有 .dat；非空时要求
    # 已开启逐跨施工并生成阶段束，必要时按连续阶段号追加空阶段承载动作。
    _lifecycle_entries = parse_stage_lifecycle(stage_lifecycle)
    if _lifecycle_entries:
        if not (staged and n_spans >= 2):
            raise ValueError("阶段预应力生命周期需要开启逐跨施工且跨数 ≥ 2")
        if stage_tension_kN <= 0.0:
            raise ValueError(
                "阶段预应力生命周期需要先设置 stage_tension_kN > 0 生成阶段束")
        apply_stage_lifecycle(stages, _lifecycle_entries,
                              lambda sid: Stage2D(id=sid))
    if age_mode:
        stage_ts = [float(getattr(s, "time", 0.0) or 0.0) for s in stages]
        if any(t <= 0.0 for t in stage_ts):
            raise ValueError(
                "启用 2D 龄期徐变曲线时每个施工阶段 TIME 必须 >0"
                "（生命周期追加阶段请在 JSON entry 中用 time 给出）")
        if any(stage_ts[k] < stage_ts[k - 1] - 1e-12
               for k in range(1, len(stage_ts))):
            raise ValueError("启用 2D 龄期徐变曲线时施工阶段 TIME 不能倒退")

    # 阶段卸荷（opt-in）：在阶段序列（含生命周期/龄期自动追加阶段）确定后挂接。
    unload_entries = parse_stage_unloads_2d(stage_unloads)
    if unload_entries:
        if len(stages) < 2:
            raise ValueError(
                "2D 阶段卸荷需要施工阶段序列（至少两个阶段：请开启逐跨施工且跨数≥2，"
                "或配置阶段龄期曲线）")
        stage_by_id = {int(s.id): s for s in stages}
        node_ids = {n.id for n in nodes}
        elem_ids = {e.id for e in elements}
        for sid, item in unload_entries:
            target = stage_by_id.get(sid)
            if target is None:
                raise ValueError(
                    f"阶段卸荷引用了不存在的施工阶段 {sid}"
                    f"（当前阶段号：{sorted(stage_by_id)}）")
            if item.elems:
                missing = sorted(e for e in item.elems if e not in elem_ids)
                if missing:
                    raise ValueError(
                        f"阶段 {sid} 卸荷引用了不存在的单元 {missing}")
            else:
                if item.node not in node_ids:
                    raise ValueError(
                        f"阶段 {sid} 卸荷引用了不存在的节点 {item.node}")
            target.unloads.append(item)

    lanes: list[Lane2D] = []
    if lane:
        lanes.append(Lane2D(nodes=[n.id for n in nodes]))

    beam_type = _elem_type_from_section(1, ElemKind.BEAM, shape, h, b, tw, tf)
    if eff_rh > 0.0 and eff_fcm > 0.0 and eff_h <= 0.0:
        from model_doc import closed_contour_perimeter_m, theoretical_thickness_mm
        beam_type.h_th_mm = theoretical_thickness_mm(
            beam_type.A, closed_contour_perimeter_m(b, h))
    return BridgeSpec(
        title=title,
        nodes=nodes, elements=elements,
        elem_types=[beam_type],
        materials=[_mat(material)],
        boundaries=boundaries,
        nodal_loads=nloads, elem_loads=loads,
        stages=stages, lanes=lanes,
        creep_rh=eff_rh, creep_h=eff_h, creep_fcm=eff_fcm, creep_t0=eff_t0,
        shrinkage_ts=eff_ts,
        creep_phi0=eff_phi0, creep_beta_h=eff_beta_h, creep_power=eff_power,
        gravity=gravity,
        note=f"跨度{span}m 跨数{n_spans} {shape} 截面 h={h}m b={b}m UDL={udl_kN}kN/m",
    )


# ---------------------------------------------------------------- 建造器 2：拱桥


def build_arch_bridge(
    span: float = 100.0,
    rise: float = 20.0,
    n_hanger: int = 9,
    n_deck_elem: int = 20,
    shape_deck: str = "box",
    h_deck: float = 2.0,
    b_deck: float = 8.0,
    tw_deck: float | None = 0.02,
    tf_deck: float | None = 0.025,
    shape_arch: str = "box",
    h_arch: float = 1.6,
    b_arch: float = 6.0,
    tw_arch: float | None = 0.025,
    tf_arch: float | None = 0.03,
    hanger_A: float = 0.001,
    hanger_kind: ElemKind = ElemKind.TRUSS,
    material: str = "钢材 Q345",
    udl_kN: float = 20.0,
    point_kN: float = 0.0,
    gravity: float = -9.81,
) -> BridgeSpec:
    """下承式拱桥：主梁(BEAM) + 拱肋(BEAM) + 吊杆(TRUSS 或 CABLE)。

    拓扑与 FEM-Eigen 自带的 arch_bridge_100m.dat 一致：
    拱脚直接接在主梁两端节点上，吊杆竖直连接主梁与拱肋。
    吊杆用 CABLE 时即为「只受拉索」，受压自动退出工作（可做索松弛验算）。
    """
    # --- 主梁节点：均匀网格 ∪ 吊杆位置，保证吊杆下端点精确落在节点上 ---
    grid = [span * i / n_deck_elem for i in range(n_deck_elem + 1)]
    hx = [span * (i + 1) / (n_hanger + 1) for i in range(n_hanger)]
    xs = sorted({round(x, 6) for x in grid} | {round(x, 6) for x in hx})
    nodes = [NodeDef(id=i + 1, x=x, y=0.0) for i, x in enumerate(xs)]
    x_to_deck = {round(n.x, 6): n.id for n in nodes}

    deck_elems = [ElemDef(id=i + 1, type_id=1, n1=i + 1, n2=i + 2)
                  for i in range(len(xs) - 1)]
    n_deck = len(deck_elems)

    # --- 拱肋节点：二次抛物线 ---
    arch_ids: list[int] = []
    for i, x in enumerate(hx):
        y = 4.0 * rise * x * (span - x) / (span * span)
        nid = 101 + i
        arch_ids.append(nid)
        nodes.append(NodeDef(id=nid, x=x, y=y))

    # 拱肋链：主梁左端 → 拱脚 → … → 拱顶 → … → 拱脚 → 主梁右端
    arch_elems: list[ElemDef] = []
    eid = 101
    arch_elems.append(ElemDef(id=eid, type_id=2, n1=1, n2=arch_ids[0]))
    eid += 1
    for a, bnode in zip(arch_ids, arch_ids[1:]):
        arch_elems.append(ElemDef(id=eid, type_id=2, n1=a, n2=bnode))
        eid += 1
    arch_elems.append(ElemDef(id=eid, type_id=2, n1=arch_ids[-1], n2=len(xs)))

    # --- 吊杆：竖直，主梁节点 → 拱肋节点 ---
    hang_elems: list[ElemDef] = []
    for i, x in enumerate(hx):
        hang_elems.append(ElemDef(id=201 + i, type_id=3,
                                  n1=x_to_deck[round(x, 6)], n2=arch_ids[i]))

    # --- 支座：主梁两端，左铰右辊 ---
    boundaries = [BoundaryDef(node=1, dofs="1-2"),
                  BoundaryDef(node=len(xs), dofs="2")]

    loads = [ElemLoadDef(e_from=1, e_to=n_deck, q=-abs(udl_kN) * 1000.0)] if udl_kN else []
    nloads: list[NodalLoadDef] = []
    if point_kN:
        nloads.append(NodalLoadDef(node=_nearest_node(nodes, span / 2), dof=2,
                                   value=-abs(point_kN) * 1000.0))

    return BridgeSpec(
        title=f"{span:.0f}m 拱桥（矢高{rise:.0f}m，{n_hanger}对吊杆·{hanger_kind.value}）",
        nodes=nodes,
        elements=deck_elems + arch_elems + hang_elems,
        elem_types=[
            _elem_type_from_section(1, ElemKind.BEAM, shape_deck, h_deck, b_deck,
                                    tw_deck, tf_deck),
            _elem_type_from_section(2, ElemKind.BEAM, shape_arch, h_arch, b_arch,
                                    tw_arch, tf_arch),
            ElemTypeDef(id=3, kind=hanger_kind, A=hanger_A),
        ],
        materials=[_mat(material)],
        boundaries=boundaries,
        nodal_loads=nloads, elem_loads=loads,
        gravity=gravity,
        note=(f"跨度{span}m 矢高{rise}m（矢跨比 1/{span/rise:.1f}）"
              f" 主梁{shape_deck} h={h_deck}m 拱肋{shape_arch} h={h_arch}m "
              f"吊杆{hanger_kind.value} A={hanger_A} UDL={udl_kN}kN/m"),
    )


# ---------------------------------------------------------------- 建造器 3：桁架桥


def build_truss_bridge(
    span: float = 60.0,
    n_panel: int = 8,
    depth: float = 6.0,
    A_chord: float = 0.02,
    A_diag: float = 0.012,
    material: str = "钢材 Q345",
    node_load_kN: float = 100.0,
    gravity: float = -9.81,
) -> BridgeSpec:
    """简支 Warren 桁架：下弦、上弦、斜杆均为 TRUSS（只受轴力）。

    下弦节点 i=0..N，上弦节点位于半节间处 ((i+0.5)·L/N, depth)。
    """
    n_panel = max(2, int(n_panel))
    panel = span / n_panel

    lower = list(range(1, n_panel + 2))
    nodes: list[NodeDef] = [NodeDef(id=i + 1, x=i * panel, y=0.0)
                            for i in range(n_panel + 1)]
    upper: list[int] = []
    for i in range(n_panel):
        nid = 101 + i
        upper.append(nid)
        nodes.append(NodeDef(id=nid, x=(i + 0.5) * panel, y=depth))

    elems: list[ElemDef] = []
    eid = 1
    # 下弦（A_chord）
    for a, b in zip(lower, lower[1:]):
        elems.append(ElemDef(id=eid, type_id=1, n1=a, n2=b)); eid += 1
    # 上弦（A_chord）
    for a, b in zip(upper, upper[1:]):
        elems.append(ElemDef(id=eid, type_id=1, n1=a, n2=b)); eid += 1
    # 斜杆 + 端斜杆（A_diag）
    for i in range(n_panel):
        elems.append(ElemDef(id=eid, type_id=2, n1=lower[i], n2=upper[i])); eid += 1
        elems.append(ElemDef(id=eid, type_id=2, n1=upper[i], n2=lower[i + 1])); eid += 1

    # 支座：左端铰（u、v），右端竖向辊
    boundaries = [BoundaryDef(node=lower[0], dofs="1-2"),
                  BoundaryDef(node=lower[-1], dofs="2")]
    # 纯桁架模型必须约束**所有节点**的转角自由度（dof 3）：
    # TRUSS 单元只连接 u、v，转角没有任何单元提供刚度，求解器会直接报
    # "存在零刚度自由度：节点 x dof 3"。约束它不影响桁架内力（转角不是桁架自由度）。
    boundaries += [BoundaryDef(node=n.id, dofs="3") for n in nodes]

    # 荷载施加在下弦中间各节点（桥面荷载通过横梁传到下弦）
    nloads = [NodalLoadDef(node=nid, dof=2, value=-abs(node_load_kN) * 1000.0)
              for nid in lower[1:-1]] if node_load_kN else []

    return BridgeSpec(
        title=f"{span:.0f}m 简支桁架（{n_panel}节间，桁高{depth:.0f}m）",
        nodes=nodes,
        elements=elems,
        elem_types=[
            ElemTypeDef(id=1, kind=ElemKind.TRUSS, A=A_chord),
            ElemTypeDef(id=2, kind=ElemKind.TRUSS, A=A_diag),
        ],
        materials=[_mat(material)],
        boundaries=boundaries,
        nodal_loads=nloads,
        gravity=gravity,
        note=f"跨度{span}m {n_panel}节间 桁高{depth}m 弦杆A={A_chord} 腹杆A={A_diag} "
             f"节点荷载={node_load_kN}kN",
    )


# ---------------------------------------------------------------- 建造器 4：2D 斜拉桥


def build_cable_stayed_2d(
    main_span: float = 200.0,
    side_span: float = 80.0,
    tower_height: float = 60.0,
    n_cable: int = 12,
    h: float = 2.5,
    B: float = 12.0,
    tf: float = 0.28,
    tw: float = 0.45,
    tower_b: float = 3.0,
    tower_h: float = 4.5,
    tower_below: float = 8.0,
    q_kN: float = 100.0,
    q2_kN: float = 0.0,
    cable_area_mm2: float = 6000.0,
    anchor_low: float = 0.55,
    cable_E: float = 195e9,
    deck_E: float = 34.5e9,
    deck_dens: float = 2500.0,
    tower_E: float = 34.5e9,
    tower_dens: float = 2500.0,
    lane: bool = False,
    staged: bool = False,
    creep_rh: float = 0.0,
    creep_h: float = 0.0,
    creep_fcm: float = 0.0,
    creep_t0: float = 7.0,
    creep_t_end: float = 0.0,
    shrinkage_ts: float = 0.0,
    load_age_days: float = 7.0,
    cycle_days: float = 7.0,
) -> BridgeSpec:
    """双塔三跨平面斜拉桥（2D 简化，成桥态一次静力 / 可选悬臂施工）。

    与三维 `build_cable_stayed_3d` 共用同一套工程参数（Lm/Ls/Ht/n/q/A…），
    只是把主梁降成一条平面梁线、桥塔降成竖直悬臂、扇形索面压进 x-y 平面。
    索力用「按锚点受荷宽度竖向分配」初定（与 3D 的 tensions_by_deck_load 同源），
    以 ISTRN 预应变写进 CABLE 单元：N = EA·ΔL/L + EA·ISTRN。

    与 3D 的差别（刻意）：
    - 不做几何非线性找形：2D 内核走 LINEAR（线弹性 + 索单向开关迭代）。
    - 体系用**塔梁固结**（塔基在桥面以下 tower_below，桥面处塔梁共节点）——
      这是悬臂施工稳定性的前提，也是钢斜拉桥常用成桥体系；3D 成桥态默认的
      半漂浮体系在 2D 简化里不单列，避免两套拓扑。
    - 主跨每侧索覆盖半跨（跨中为合拢点），不留无索区。
    """
    if n_cable < 2:
        raise ValueError("每塔每侧索数 n_cable 至少 2")
    q = abs(q_kN) * 1000.0
    q2 = abs(q2_kN) * 1000.0
    if q2 > q:
        raise ValueError(f"二期恒载 {q2_kN:g} kN/m 超过桥面恒载 {q_kN:g} kN/m")
    q1 = q - q2
    Ltot = 2.0 * side_span + main_span
    xT1, xT2 = side_span, side_span + main_span
    x_mid = xT1 + main_span / 2.0
    Ht = float(tower_height)

    # ---- 主梁锚点 x（每塔两侧各 n_cable 根，共 4 组；j=0 最靠塔） ----
    side1 = [round(xT1 - side_span * (j + 1) / (n_cable + 1), 9) for j in range(n_cable)]
    main1 = [round(xT1 + (x_mid - xT1) * (j + 1) / (n_cable + 1), 9) for j in range(n_cable)]
    main2 = [round(xT2 - (x_mid - xT1) * (j + 1) / (n_cable + 1), 9) for j in range(n_cable)]
    side2 = [round(xT2 + side_span * (j + 1) / (n_cable + 1), 9) for j in range(n_cable)]
    zones = [side1, main1, main2, side2]          # t1s, t1m, t2m, t2s
    zone_tower = [xT1, xT1, xT2, xT2]

    # ---- 主梁节点 x：支座/塔位/合拢点/锚点并集 ----
    xs = sorted({0.0, xT1, xT2, Ltot, x_mid} | {x for g in zones for x in g})
    xs = [round(x, 9) for x in xs]
    m = len(xs)
    iT1 = xs.index(round(xT1, 9))
    iT2 = xs.index(round(xT2, 9))

    # ---- 塔（竖直悬臂，塔基在桥面以下；桥面处塔梁共节点） ----
    f_j = [anchor_low + (1.0 - anchor_low) * j / (n_cable - 1) for j in range(n_cable)]
    th = [-tower_below, 0.0] + [f_j[k] * Ht for k in range(n_cable)]  # n+2 个塔节点高度
    cable_A = cable_area_mm2 * 1e-6

    nodes: list[NodeDef] = []
    for ti, (xT, base) in enumerate(((xT1, 2000), (xT2, 3000))):
        for k, yv in enumerate(th):
            nodes.append(NodeDef(id=base + k, x=xT, y=yv))

    # 主梁节点：塔位复用塔节点（y=0），其余新建
    node_at: dict[float, int] = {}
    di = 0
    for x in xs:
        if abs(x - xT1) < 1e-9:
            node_at[x] = 2001
        elif abs(x - xT2) < 1e-9:
            node_at[x] = 3001
        else:
            nid = 1000 + di
            nodes.append(NodeDef(id=nid, x=x, y=0.0))
            node_at[x] = nid
            di += 1

    # ---- 材料 / 截面 ----
    mat_conc = MaterialDef(id=1, name="混凝土 C50", E=deck_E, alpx=1.0e-5, dens=deck_dens)
    mat_cable = MaterialDef(id=2, name="高强钢丝", E=cable_E, alpx=1.2e-5, dens=7850.0)
    deck_type = _elem_type_from_section(1, ElemKind.BEAM, "box", h, B, tw, tf)
    deck_type.mat = 1
    tower_A = tower_b * tower_h
    tower_I = tower_b * tower_h ** 3 / 12.0
    tower_type = ElemTypeDef(id=2, kind=ElemKind.BEAM, A=tower_A, I=tower_I,
                             WT=tower_b * tower_h ** 2 / 6.0,
                             WB=tower_b * tower_h ** 2 / 6.0,
                             H=tower_h, mat=1)
    if creep_rh > 0.0 and creep_fcm > 0.0 and creep_h <= 0.0:
        from model_doc import closed_contour_perimeter_m, theoretical_thickness_mm
        deck_type.h_th_mm = theoretical_thickness_mm(
            deck_type.A, closed_contour_perimeter_m(B, h))
        tower_type.h_th_mm = theoretical_thickness_mm(
            tower_A, closed_contour_perimeter_m(tower_b, tower_h))

    # ---- 单元：主梁 + 塔 ----
    elements = [ElemDef(id=101 + i, type_id=1, n1=node_at[xs[i]], n2=node_at[xs[i + 1]])
                for i in range(m - 1)]
    tower_elem_ids: dict[int, list[int]] = {}
    for ti, base in ((0, 2000), (1, 3000)):
        eids = [200 + ti * 100 + k + 1 for k in range(n_cable + 1)]
        tower_elem_ids[ti] = eids
        for k, eid in enumerate(eids):
            elements.append(ElemDef(id=eid, type_id=2, n1=base + k, n2=base + k + 1))

    # ---- 拉索（CABLE，ISTRN = 锚点受荷宽度竖向力 / 竖向余弦 / EA） ----
    cable_types: list[ElemTypeDef] = []
    cables_by_zone: list[list[int]] = []
    cidx = 0
    for zi, (xT, anchors) in enumerate(zip(zone_tower, zones)):
        base = 2000 if zi < 2 else 3000
        zcables: list[int] = []
        for j, xa in enumerate(anchors):
            i = xs.index(xa)
            left = (xs[i] - xs[i - 1]) / 2 if i > 0 else 0.0
            right = (xs[i + 1] - xs[i]) / 2 if i < m - 1 else 0.0
            trib = left + right
            yt = f_j[j] * Ht
            dx = xa - xT
            L = math.hypot(dx, yt)
            sin_theta = yt / L
            T = q * trib / sin_theta
            istrn = T / (cable_E * cable_A)
            eid = 9000 + cidx + 1
            elements.append(ElemDef(id=eid, type_id=3 + cidx,
                                    n1=base + 2 + j, n2=node_at[xa]))
            cable_types.append(ElemTypeDef(id=3 + cidx, kind=ElemKind.CABLE,
                                           A=cable_A, istrn=istrn, mat=2))
            zcables.append(eid)
            cidx += 1
        cables_by_zone.append(zcables)

    # ---- 支座 ----
    boundaries = [
        BoundaryDef(node=node_at[0.0], dofs="1-2"),
        BoundaryDef(node=node_at[round(Ltot, 9)], dofs="2"),
        BoundaryDef(node=2000, dofs="1-3"),
        BoundaryDef(node=3000, dofs="1-3"),
    ]

    # ---- 荷载：桥面恒载 + 塔自重（自重已含在 q 里，塔自重量手动施加） ----
    elem_loads: list[ElemLoadDef] = [] if staged else \
        [ElemLoadDef(e_from=101, e_to=100 + m - 1, q=-q)]
    nodal_loads: list[NodalLoadDef] = []
    if tower_dens:
        w_tower = tower_A * tower_dens * 9.81
        for ti, base in ((0, 2000), (1, 3000)):
            for k in range(n_cable + 1):
                seg = th[k + 1] - th[k]
                nodal_loads.append(NodalLoadDef(node=base + k, dof=2, value=-w_tower * seg / 2))
                nodal_loads.append(NodalLoadDef(node=base + k + 1, dof=2, value=-w_tower * seg / 2))

    # ---- 施工阶段（悬臂施工 + 张拉） ----
    stages: list[Stage2D] = []
    if staged:
        tower_elems = [e for ti in (0, 1) for e in tower_elem_ids[ti]]
        active: set[int] = set()
        zero = {iT1 - 1, iT1, iT2 - 1, iT2}
        stages.append(Stage2D(
            id=1, activate=tower_elems + [101 + i for i in sorted(zero)],
            elem_loads=[StageElemLoadDef(elems=[101 + i for i in sorted(zero)],
                                         q1=-q1, q2=-q1)]))
        active |= zero
        for j in range(n_cable):
            new_elems: set[int] = set()
            new_cables: list[int] = []
            for zi, xT in enumerate(zone_tower):
                xa = zones[zi][j]
                lo, hi = sorted((xT, xa))
                for i in range(m - 1):
                    mid = (xs[i] + xs[i + 1]) / 2
                    if lo < mid < hi and i not in active:
                        new_elems.add(i)
                new_cables.append(cables_by_zone[zi][j])
            active |= new_elems
            stages.append(Stage2D(
                id=2 + j,
                activate=[101 + i for i in sorted(new_elems)] + new_cables,
                elem_loads=[StageElemLoadDef(elems=[101 + i for i in sorted(new_elems)],
                                             q1=-q1, q2=-q1)]))
        rest = [i for i in range(m - 1) if i not in active]
        if rest:
            stages.append(Stage2D(
                id=2 + n_cable, activate=[101 + i for i in rest],
                elem_loads=[StageElemLoadDef(elems=[101 + i for i in rest],
                                             q1=-q1, q2=-q1)]))
        if q2 > 0:
            stages.append(Stage2D(
                id=3 + n_cable,
                elem_loads=[StageElemLoadDef(elems=list(range(101, 100 + m)),
                                             q1=-q2, q2=-q2)]))
        if creep_rh > 0.0 and creep_fcm > 0.0 and (creep_h > 0.0 or deck_type.h_th_mm > 0.0):
            for i, s in enumerate(stages):
                s.time = load_age_days + i * cycle_days
            if creep_t_end > stages[-1].time + 1e-9:
                stages.append(Stage2D(id=stages[-1].id + 1, time=creep_t_end))

    lanes: list[Lane2D] = [Lane2D(nodes=[node_at[x] for x in xs])] if lane else []

    return BridgeSpec(
        title=f"{main_span:.0f}m 双塔三跨斜拉桥（2D，{n_cable} 对索/塔）",
        nodes=nodes,
        elements=elements,
        elem_types=[deck_type, tower_type] + cable_types,
        materials=[mat_conc, mat_cable],
        boundaries=boundaries,
        nodal_loads=nodal_loads,
        elem_loads=elem_loads,
        stages=stages,
        lanes=lanes,
        creep_rh=creep_rh, creep_h=creep_h, creep_fcm=creep_fcm,
        creep_t0=creep_t0, shrinkage_ts=shrinkage_ts,
        gravity=0.0,
        analysis="NONLINEAR",
        note=(f"主跨{main_span}m 边跨{side_span}m 塔高{Ht}m 每塔每侧{n_cable}索 "
              f"桥面恒载{q_kN}kN/m 单索{cable_area_mm2}mm² "
              f"{'悬臂施工' if staged else '成桥态'}"),
    )


# ---------------------------------------------------------------- 建造器 5：2D 悬索桥


def build_suspension_2d(
    system: str = "EARTH",
    main_span: float = 300.0,
    side_span: float = 0.0,
    sag_ratio: float = 0.10,
    clearance: float = 5.0,
    tower_below: float = 8.0,
    panel: float = 10.0,
    side_hangers: bool = True,
    h: float = 3.0,
    B: float = 12.0,
    tf: float = 0.028,
    tw: float = 0.020,
    tower_b: float = 3.0,
    tower_h: float = 4.0,
    n_tower_seg: int = 6,
    q_kN: float = 100.0,
    main_area_mm2: float = 60000.0,
    hanger_area_mm2: float = 3000.0,
    cable_E: float = 195e9,
    deck_E: float = 206e9,
    deck_dens: float = 7850.0,
    tower_E: float = 34.5e9,
    tower_dens: float = 2500.0,
    lane: bool = False,
) -> BridgeSpec:
    """单跨双塔平面悬索桥（2D 简化，成桥态一次静力）。

    与三维 `build_suspension_3d` 共用同一套工程参数（system/Lm/Ls/sag/clear/
    q/A/Ah…），主缆按抛物线初值、恒载水平力 H=qL²/8f 以 ISTRN 预张写进 CABLE
    单元。2D 内核 LINEAR：线弹性 + 索单向开关迭代，不做几何非线性找形。

    与 3D 的差别（刻意）：主缆用常数水平力 H 的 ISTRN 预张（各段张力 T=H/cosθ
    差异 <5% 略去），不做逐段找形；锚碇/锚点、塔顶共节点、塔处加劲梁竖向支座
    等拓扑与 3D 保持一致，避免"坐标重合而节点不共用"那类隐蔽错。
    """
    system = (system or "EARTH").upper()
    if system not in ("EARTH", "SELF"):
        raise ValueError("system 只能是 EARTH / SELF")
    Lm = float(main_span)
    f_sag = sag_ratio * Lm
    q = abs(q_kN) * 1000.0
    cable_A = main_area_mm2 * 1e-6
    hanger_A = hanger_area_mm2 * 1e-6
    z_top = f_sag + clearance
    H0 = q * Lm ** 2 / (8.0 * f_sag)

    # ---- 边跨：自锚式取平衡边跨 √(2HΔz/q)，地锚式取 1/3 主跨 ----
    if side_span and side_span > 0:
        Ls = float(side_span)
    else:
        Ls = math.sqrt(2.0 * H0 * z_top / q) if (system == "SELF" and q > 0) else Lm / 3.0
    Ltot = 2.0 * Ls + Lm
    xT1, xT2 = Ls, Ls + Lm

    # ---- 加劲梁节点：panel 均匀，塔位/跨中为节点 ----
    n_main = max(4, int(round(Lm / panel)))
    n_side = max(2, int(round(Ls / panel)))
    xs: list[float] = []
    if n_side:
        xs += [Ls * i / n_side for i in range(n_side + 1)]
    else:
        xs.append(0.0)
    xs += [Ls + Lm * j / n_main for j in range(1, n_main + 1)]
    if n_side:
        xs += [Ls + Lm + Ls * k / n_side for k in range(1, n_side + 1)]
    xs = [round(x, 9) for x in xs]
    m = len(xs)
    iT1, iT2 = n_side, n_side + n_main
    deck_ids = [1000 + i for i in range(m)]

    nodes: list[NodeDef] = [NodeDef(id=deck_ids[i], x=xs[i], y=0.0) for i in range(m)]

    # ---- 材料 / 截面 ----
    mat_deck = MaterialDef(id=1, name="钢材 Q345qD", E=deck_E, alpx=1.2e-5, dens=deck_dens)
    mat_tower = MaterialDef(id=2, name="混凝土 C50", E=tower_E, alpx=1.0e-5, dens=tower_dens)
    mat_cable = MaterialDef(id=3, name="高强钢丝", E=cable_E, alpx=1.2e-5, dens=7850.0)
    deck_type = _elem_type_from_section(1, ElemKind.BEAM, "box", h, B, tw, tf)
    deck_type.mat = 1
    tower_A = tower_b * tower_h
    tower_I = tower_b * tower_h ** 3 / 12.0
    tower_type = ElemTypeDef(id=2, kind=ElemKind.BEAM, A=tower_A, I=tower_I,
                             WT=tower_b * tower_h ** 2 / 6.0,
                             WB=tower_b * tower_h ** 2 / 6.0,
                             H=tower_h, mat=2)
    main_type = ElemTypeDef(id=3, kind=ElemKind.CABLE, A=cable_A,
                            istrn=H0 / (cable_E * cable_A), mat=3)
    hanger_type = ElemTypeDef(id=4, kind=ElemKind.CABLE, A=hanger_A, mat=3)

    # ---- 加劲梁单元 + 荷载 ----
    elements = [ElemDef(id=101 + i, type_id=1, n1=deck_ids[i], n2=deck_ids[i + 1])
                for i in range(m - 1)]
    elem_loads = [ElemLoadDef(e_from=101, e_to=100 + m - 1, q=-q)]

    # ---- 桥塔（竖直悬臂，塔基在桥面以下；塔顶与主缆共节点） ----
    tower_tops: dict[int, int] = {}
    for ti, (xT, base) in enumerate(((xT1, 3000), (xT2, 4000))):
        yb = -tower_below
        for k in range(n_tower_seg + 1):
            nodes.append(NodeDef(id=base + k, x=xT,
                                 y=yb + (z_top - yb) * k / n_tower_seg))
        for k in range(n_tower_seg):
            elements.append(ElemDef(id=800 + ti * 100 + k + 1, type_id=2,
                                    n1=base + k, n2=base + k + 1))
        tower_tops[ti] = base + n_tower_seg

    # ---- 主缆链（锚 → 塔顶 → 跨中 → 塔顶 → 锚，抛物线/直线） ----
    anchor_offset = 12.0      # 地锚式锚碇在桥台外侧的距离

    def cable_z(x: float) -> float:
        if Ls - 1e-9 <= x <= Ls + Lm + 1e-9:
            t = (x - Ls) / Lm
            return z_top - f_sag * 4.0 * t * (1.0 - t)
        if x < Ls:
            x0 = 0.0 if system == "SELF" else -anchor_offset
            return 0.0 + (z_top - 0.0) * (x - x0) / max(Ls - x0, 1e-9)
        x1 = Ltot if system == "SELF" else Ltot + anchor_offset
        return z_top + (0.0 - z_top) * (x - (Ls + Lm)) / max(x1 - (Ls + Lm), 1e-9)

    anchor_offset = 12.0      # 地锚式锚碇在桥台外侧的距离

    chain_x: list[float] = []
    if system == "EARTH":
        chain_x.append(-anchor_offset)
    else:
        chain_x.append(0.0)
    # 中间节点**含塔位**（塔位在下面的循环里映射到塔顶节点，主缆必须过塔顶）
    chain_x += [x for x in xs if 1e-9 < x < Ltot - 1e-9]
    if system == "EARTH":
        chain_x.append(Ltot + anchor_offset)
    else:
        chain_x.append(Ltot)
    # 塔位插入塔顶节点，其余节点新建
    chain_node_ids: list[int] = []
    cable_own: list[int] = []
    cidx = 0
    for x in chain_x:
        if abs(x - xT1) < 1e-9:
            chain_node_ids.append(tower_tops[0]); continue
        if abs(x - xT2) < 1e-9:
            chain_node_ids.append(tower_tops[1]); continue
        if system == "SELF" and abs(x - 0.0) < 1e-9:
            chain_node_ids.append(deck_ids[0]); continue
        if system == "SELF" and abs(x - Ltot) < 1e-9:
            chain_node_ids.append(deck_ids[m - 1]); continue
        nid = 5000 + cidx
        cidx += 1
        nodes.append(NodeDef(id=nid, x=x, y=cable_z(x)))
        chain_node_ids.append(nid)
        # 地锚式锚碇节点会单独全约束（1-2-3），不再进 cable_own 补转角约束
        is_anchor = system == "EARTH" and (
            abs(x - chain_x[0]) < 1e-9 or abs(x - chain_x[-1]) < 1e-9)
        if not is_anchor:
            cable_own.append(nid)

    main_cable_elems: list[int] = []
    for k in range(len(chain_node_ids) - 1):
        eid = 6000 + k + 1
        elements.append(ElemDef(id=eid, type_id=3,
                                n1=chain_node_ids[k], n2=chain_node_ids[k + 1]))
        main_cable_elems.append(eid)

    # ---- 吊索（竖直，主缆节点 → 加劲梁节点；塔顶/锚点不挂） ----
    hangers: list[int] = []
    x_to_deck = {xs[i]: deck_ids[i] for i in range(m)}
    eid_h = 7000
    for x, nid in zip(chain_x, chain_node_ids):
        if abs(x - xT1) < 1e-9 or abs(x - xT2) < 1e-9:
            continue
        if x <= 1e-9 or x >= Ltot - 1e-9:
            continue
        key = round(x, 9)
        if key not in x_to_deck:
            continue
        eid_h += 1
        elements.append(ElemDef(id=eid_h, type_id=4, n1=nid, n2=x_to_deck[key]))
        hangers.append(eid_h)

    # ---- 支座 ----
    boundaries: list[BoundaryDef] = []
    if system == "EARTH":
        boundaries.append(BoundaryDef(node=deck_ids[0], dofs="1-2"))
        boundaries.append(BoundaryDef(node=deck_ids[m - 1], dofs="2"))
        for nid in (chain_node_ids[0], chain_node_ids[-1]):
            boundaries.append(BoundaryDef(node=nid, dofs="1-3"))   # 锚碇全约束
    else:
        boundaries.append(BoundaryDef(node=deck_ids[0], dofs="2"))
        boundaries.append(BoundaryDef(node=deck_ids[m - 1], dofs="2"))
        i_mid = min(range(m), key=lambda i: abs(xs[i] - Ltot / 2))
        boundaries.append(BoundaryDef(node=deck_ids[i_mid], dofs="1"))
    boundaries.append(BoundaryDef(node=deck_ids[iT1], dofs="2"))
    boundaries.append(BoundaryDef(node=deck_ids[iT2], dofs="2"))
    for ti, base in ((0, 3000), (1, 4000)):
        boundaries.append(BoundaryDef(node=base, dofs="1-3"))     # 塔底固结
    # 主缆内部节点只连索/吊杆（2 自由度），转角自由度无刚度，须约束
    for nid in cable_own:
        boundaries.append(BoundaryDef(node=nid, dofs="3"))

    # ---- 塔自重 ----
    nodal_loads: list[NodalLoadDef] = []
    if tower_dens:
        w_tower = tower_A * tower_dens * 9.81
        for ti, base in ((0, 3000), (1, 4000)):
            seg = (z_top + tower_below) / n_tower_seg
            for k in range(n_tower_seg):
                nodal_loads.append(NodalLoadDef(node=base + k, dof=2, value=-w_tower * seg / 2))
                nodal_loads.append(NodalLoadDef(node=base + k + 1, dof=2, value=-w_tower * seg / 2))

    lanes: list[Lane2D] = [Lane2D(nodes=deck_ids)] if lane else []

    title = f"{main_span:.0f}m {'地锚式' if system == 'EARTH' else '自锚式'}悬索桥（2D）"
    return BridgeSpec(
        title=title,
        nodes=nodes,
        elements=elements,
        elem_types=[deck_type, tower_type, main_type, hanger_type],
        materials=[mat_deck, mat_tower, mat_cable],
        boundaries=boundaries,
        nodal_loads=nodal_loads,
        elem_loads=elem_loads,
        stages=[],
        lanes=lanes,
        gravity=0.0,
        analysis="NONLINEAR",
        note=(f"主跨{Lm}m 边跨{Ls:.1f}m 矢跨比1/{1.0 / sag_ratio:.1f} "
              f"主缆{main_area_mm2}mm² 吊索{hanger_area_mm2}mm² "
              f"桥面恒载{q_kN}kN/m H≈{H0 / 1e6:.1f}MN"),
    )


# ---------------------------------------------------------------- 自然语言入口

_NUM = r"([0-9]+(?:\.[0-9]+)?)"
_UNIT = r"(毫米|mm|厘米|cm|米|m|M)?"


def _to_m(val: float, unit: str | None) -> float:
    u = (unit or "").lower()
    if "毫米" in u or u == "mm":
        return val / 1000.0
    if "厘米" in u or u == "cm":
        return val / 100.0
    return val


def _grab(text: str, *keys: str) -> float | None:
    for k in keys:
        m = re.search(k + r"[\s:：为约]*?" + _NUM + r"\s*" + _UNIT, text)
        if m:
            return _to_m(float(m.group(1)), m.group(2))
    return None


def _finish(kind: str, params: dict, notes: list[str]) -> tuple[str, dict, list[str]]:
    """统一出口：过一遍单位哨兵再返回。

    裸数字（"跨度120000"、"桁高6000"）在正则层面无法判断单位，
    规则路径原先直接放行 → 建出 120 公里的桥并照算不误。
    阈值与换算见 `units_guard.py`。
    """
    from units_guard import guard_units

    guard_units(params, kind, notes)
    return kind, params, notes


def extract_bridge_params(text: str) -> tuple[str, dict, list[str]]:
    """把一句中文描述抽成「桥型 + 建造参数 + 默认值说明」。

    返回 `(kind, params, notes)`，其中 kind ∈ {"arch", "truss", "beam_bridge"}，
    params 可直接作为对应 `build_*()` 的关键字参数。

    刻意**只抽参数、不建造**：C 方案要求「参数是唯一真源，模型由 build() 展开」，
    否则解析一次就把拓扑冻住，改跨度时节点表不会跟着更新。
    抓不到的用工程默认值并显式列出，绝不假装听懂了。
    """
    t = text.strip()
    notes: list[str] = []
    from units_guard import guard_bridge_span

    span = _grab(t, "跨度", "跨径", "总长", "全长", "桥长")
    if span is None:
        span = 60.0
        notes.append("未说明跨度，默认 60 m")
    # 先纠正跨度：后面的 rise/depth/h 默认值都由它推导
    span = guard_bridge_span(max(5.0, span), notes)

    udl = None
    m = re.search(_NUM + r"\s*(?:kN/m|kn/m|kN·m-1|千牛/米|kN每米)", t, re.I)
    if m:
        udl = abs(float(m.group(1)))
    if udl is None and re.search(r"均布|分布荷载|满布", t):
        udl = 20.0
        notes.append("说了均布荷载但没给值，默认 20 kN/m")

    point = None
    m = re.search(_NUM + r"\s*kN(?!/?\s*m)", t, re.I)
    if m and not re.search(r"均布", t):
        point = abs(float(m.group(1)))

    is_concrete = "混凝土" in t
    mat = "混凝土 C50" if is_concrete else "钢材 Q345"

    # ---- 拱桥 ----
    if re.search(r"拱|拱桥|拱肋", t):
        rise = _grab(t, "矢高", "拱高", "净矢高")
        if rise is None:
            m = re.search(r"矢跨比[\s:：为]*?1\s*/\s*([0-9]+(?:\.[0-9]+)?)", t)
            if m:
                rise = span / float(m.group(1))
            else:
                rise = span / 5.0
                notes.append(f"未说明矢高，按常用矢跨比 1/5 取 {rise:.1f} m")
        nh = 9
        m = re.search(r"([0-9]+)\s*(?:对|根)?\s*吊杆", t)
        if m:
            nh = int(m.group(1))
        else:
            notes.append(f"未说明吊杆数，默认 {nh} 对")
        kind = ElemKind.CABLE if re.search(r"索|拉索|缆", t) else ElemKind.TRUSS
        return _finish("arch", dict(
            span=span, rise=rise, n_hanger=nh, material=mat,
            udl=udl or 0.0, point=point or 0.0, hanger_kind=kind.value,
        ), notes)

    # ---- 桁架 ----
    if re.search(r"桁架|桁架桥|truss", t, re.I):
        depth = _grab(t, "桁高", "梁高", "高度")
        if depth is None:
            depth = span / 8.0
            notes.append(f"未说明桁高，按 1/8 跨度取 {depth:.1f} m")
        np_ = None
        m = re.search(r"([0-9]+)\s*(?:个)?\s*节间", t)
        if m:
            np_ = int(m.group(1))
        else:
            np_ = 8
            notes.append(f"未说明节间数，默认 {np_} 个")
        # 把「节点荷载」从 UDL 折算：每延米荷载 × 节间长度
        q = udl or 20.0
        node_load = q * (span / np_)
        return _finish("truss", dict(
            span=span, n_panel=np_, depth=depth, material=mat,
            node_load=node_load,
        ), notes)

    # ---- 梁桥 ----
    ns = 1
    m = re.search(r"([0-9]+)\s*跨", t)
    if m:
        ns = int(m.group(1))
    elif re.search(r"连续梁|连续", t):
        ns = 3
        notes.append("说是连续梁但没给跨数，默认 3 跨")
    h = _grab(t, "梁高", "截面高", "高度") or span / 20.0
    if not _grab(t, "梁高", "截面高", "高度"):
        notes.append(f"未说明梁高，按 1/20 跨度取 {h:.2f} m")
    b = _grab(t, "宽", "桥宽") or 6.0
    # 档二：2D 施工阶段 + 车道活载。施工词 → 逐跨施工；车道/活载词 → JTG D60
    # 影响线最不利布载包络；二期铺装 → 合拢后全桥施加（自动开启逐跨施工）。
    staged = bool(re.search(r"逐跨施工|分段施工|施工阶段|正装|悬臂|挂篮|从一侧|向另一侧", t))
    lane = bool(re.search(r"车道|活载|影响线|汽车荷载", t))
    q2 = 0.0
    m2 = re.search(r"二期(?:恒载|铺装|荷载|桥面)?[\s:：为约]*"
                   r"([0-9]+(?:\.[0-9]+)?)\s*(?:kN/m|kn/m|千牛/米)", t)
    if m2:
        q2 = float(m2.group(1))
        if not staged:
            staged = True
            notes.append("识别到二期铺装，自动开启逐跨施工（二期在合拢后全桥施加）")
    creep: dict = {}
    m_rh = re.search(r"相对湿度\s*([0-9.]+)\s*%?", t)
    m_th = re.search(r"理论厚度\s*([0-9.]+)\s*(毫米|mm|米|m)?", t, re.I)
    m_age = re.search(r"(?:计算龄期|目标龄期)\s*([0-9.]+)\s*(?:天|日)?", t)
    if m_rh:
        if not is_concrete:
            notes.append("写了湿度，但这根梁不是混凝土，不按 JTG 3362 徐变。")
        elif not m_age:
            notes.append("写了湿度，但没有计算龄期，二维梁桥不按龄期徐变。")
        elif not m_th:
            m_grade = re.search(r"混凝土\s*C\s*([0-9.]+)", t, re.I)
            fcm = 0.8 * float(m_grade.group(1)) + 8.0 if m_grade else 48.0
            creep = {
                "creep_rh": float(m_rh.group(1)), "creep_h": 0.0, "creep_fcm": fcm,
                "creep_t0": 7.0, "creep_t_end": float(m_age.group(1)),
            }
            notes.append("未写理论厚度，按截面外轮廓取 h=2A/u。")
        else:
            rh = float(m_rh.group(1))
            h_mm = float(m_th.group(1))
            unit = (m_th.group(2) or "").lower()
            if unit in ("米", "m") or (not unit and h_mm < 5.0):
                h_mm *= 1000.0
                notes.append(f"理论厚度按米换算为 {h_mm:g} mm。")
            m_grade = re.search(r"混凝土\s*C\s*([0-9.]+)", t, re.I)
            fcm = 0.8 * float(m_grade.group(1)) + 8.0 if m_grade else 48.0
            m_ts = re.search(r"(?:收缩开始龄期|干燥开始龄期|养护结束)\s*([0-9.]+)", t)
            creep = {
                "creep_rh": rh, "creep_h": h_mm, "creep_fcm": fcm,
                "creep_t0": 7.0, "creep_t_end": float(m_age.group(1)),
                "shrinkage_ts": float(m_ts.group(1)) if m_ts else 0.0,
            }
            notes.append(
                f"二维梁桥按 JTG 3362 徐变到 {float(m_age.group(1)):g} 天："
                f"相对湿度 {rh:g}%、理论厚度 {h_mm:g} mm、fcm={fcm:g} MPa。"
                "静定梁位移约放大到 1+χφ，χ=0.8，弯矩不随徐变放大。")
    return _finish("beam_bridge", dict(
        span=span, n_spans=ns, h=h, b=b, material=mat,
        udl=udl or 0.0, point=point or 0.0,
        staged=staged, q2_kN=q2, lane=lane,
        **creep,
    ), notes)


def parse_bridge_nl(text: str) -> tuple[BridgeSpec, list[str]]:
    """一句话 → BridgeSpec（保留的便捷入口，内部走 extract_bridge_params）。

    新代码请优先用 `ModelDoc.from_text()`：它把参数与展开模型分开，
    改参数时不会冻住拓扑。本函数只做「抽参数 + 立刻建造」的合并动作。
    """
    kind, p, notes = extract_bridge_params(text)
    if kind == "arch":
        spec = build_arch_bridge(
            span=p["span"], rise=p["rise"], n_hanger=p["n_hanger"],
            material=p["material"], udl_kN=p["udl"], point_kN=p["point"],
            hanger_kind=ElemKind(p["hanger_kind"]),
        )
    elif kind == "truss":
        spec = build_truss_bridge(
            span=p["span"], n_panel=p["n_panel"], depth=p["depth"],
            material=p["material"], node_load_kN=p["node_load"],
        )
    else:
        spec = build_beam_bridge(
            span=p["span"], n_spans=p["n_spans"], h=p["h"], b=p["b"],
            material=p["material"], udl_kN=p["udl"], point_kN=p["point"],
        )
    return spec, notes


# ---------------------------------------------------------------- 自检

if __name__ == "__main__":
    import sys

    specs = {
        "beam": build_beam_bridge(),
        "arch": build_arch_bridge(),
        "arch_cable": build_arch_bridge(hanger_kind=ElemKind.CABLE),
        "truss": build_truss_bridge(),
    }
    for k, s in specs.items():
        errs = s.validate_model()
        print(f"[{k}] {s.summary()}")
        print(f"       校验：{'OK' if not errs else errs}")
        if "--dat" in sys.argv:
            print(s.to_dat())
