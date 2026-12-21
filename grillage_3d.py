"""grillage_3d.py
================
三跨连续箱梁空间梁格建造器（P1 基准算例）。

梁格法建模思路
--------------
- 纵桥向：把单箱截面切分为 n_lines 条纵梁（含实常数 A/IY/J 各 1/n），
  沿 x 布置于箱宽 B 上（边线位于腹板处 y=±B/2）。
- 横桥向：每个横梁断面用横梁单元连接相邻纵梁线，实常数取顶板
  条带（宽 = 横梁间距 panel），保证荷载横向分布能力。
- 支座：双支座体系——每个支承断面在两侧边纵梁线约束 dof 2,3
  （横桥向 + 竖向），一个桥台 additionally 约束 dof 1（纵桥向固定支座）。
- 荷载：桥面均布 q（全宽 N/m）→ 纵梁线均摊 → 节点集中力（dof=3 向下），
  梁端节点取半段。全部挂入施工阶段 1（一次性成桥）。

组件分块编号（B1，统一约定见 X20_接入约定.md §5.1）
----------------------------------------------------
本建造器用 `block_numbering.BlockNumbering.allocate()` 分配编号（唯一入口，
组顺序见契约 §5.2）：
- 节点：按纵梁线逐线分配，每条线 len(xs) 个节点；
- 单元：先逐线分配纵梁单元（每线 len(xs)-1 个），再一次性分配全部横梁
  单元（(n_lines-1)*len(xs) 个）。
第一个组从 1 起；后续组按数量 ≥50 / <50 分别按百位 / 十位跳转，组内连续。
阶段激活与逐跨张拉链按元素元数据（线号+段号 / 断面 x）查表，不从单元号反解。
编号只是标签，不进刚度矩阵与荷载向量；本次切换刷新了默认 .dat 黄金哈希
（见契约 §5.3），力学结果不变。

单位：m / N / Pa。
"""

from __future__ import annotations

import json
import math
from collections.abc import Mapping, Sequence
from typing import Any

from block_numbering import BlockNumbering
from stage_lifecycle import apply_stage_lifecycle, parse_stage_lifecycle
from model_spec_3d import (
    Boundary3D,
    Element3D,
    ElemTypeDef3D,
    Influence3D,
    Lane3D,
    Material3D,
    ModelSpec3D,
    Node3D,
    NodalLoad3D,
    Prestress3D,
    PrestressLoss3D,
    RealConst3D,
    RebarSpec3D,
    Stage3D,
    StageElemLoad3D,
    StageElemTemp3D,
    StageGravity3D,
    StageSelfWeight3D,
    StageUnload3D,
    TempSectionPoint3D,
    parse_release_3d_spec,
    parse_stage_elem_loads_3d,
    parse_stage_element_temperatures_3d,
    parse_stage_gravities_3d,
    parse_stage_self_weights_3d,
    parse_stage_temperatures_3d,
    parse_stage_unloads_3d,
)


def box_section(B: float, h: float, tf: float, tw: float) -> dict:
    """单箱单室截面几何特性（薄壁近似，圆角忽略）。

    返回 A / IY（竖向弯曲）/ J（Bredt 扭转）/ WT / WB。
    """
    hw = h - 2 * tf                      # 腹板净高
    A = 2 * B * tf + 2 * hw * tw
    d = h - tf                           # 上下翼缘形心距
    Iy = 2 * (B * tf ** 3 / 12 + B * tf * (d / 2) ** 2) + 2 * (tw * hw ** 3 / 12)
    # Bredt：J = 4·A0² / ∮(ds/t)
    A0 = (B - tw) * hw
    perimeter = 2 * (B - tw) / tf + 2 * hw / tw
    J = 4 * A0 * A0 / perimeter if perimeter > 0 else 0.0
    return {
        "A": A,
        "IY": Iy,
        "J": J,
        "WT": Iy / (h / 2),              # 上缘（顶板）模量
        "WB": Iy / (h / 2),              # 下缘（底板）模量
        # 下面三个是强度验算要用的，力学求解不读它们：
        "AW": 2 * hw * tw,               # 腹板总面积（两道腹板），剪应力 τ=V/AW
        "HW": hw,                        # 腹板净高
        "T_MAX": max(tf, tw),            # 控制板厚 m（查 JTG D64 表 3.2.1 的档位）
    }


def _rebar_spec(box: dict, B: float, h: float, tf: float, tw: float,
                n_lines: int, rebar_ratio: float, as_: float,
                stirrup_dia: float, stirrup_sv: float,
                rebar_ratio_neg: float | None = None) -> RebarSpec3D | None:
    """按全截面配筋率估一条纵梁的配筋，供承载力验算用。

    梁格把单箱切成 n_lines 条纵梁，截面属性（A/IY/AW）各 1/n_lines，配筋
    也各 1/n_lines——这样单条纵梁的「内力 Md ↔ 截面 ↔ 配筋」三者自洽。
    箱梁顶板受压时近似为工形：bf=箱宽/n_lines、hf=顶板厚、b=两道腹板宽之和
    /n_lines。``rebar_ratio <= 0`` 表示不配筋（返回 None，验算跳过）。

    负弯矩区（支点，底板受压 / 顶板受拉）单独登记一套配筋：
    ``rebar_ratio_neg`` 为顶板纵筋配筋率（None = 与跨中底板筋相同）。本
    建造器的单箱单室截面顶底板等宽等厚（`box_section` 里 A=2·B·tf+…），
    所以 bf_neg/hf_neg 沿用 bf/hf；若换成底板较窄的真实箱梁，把 bf_neg
    改小即可，验算会自动按倒 T 形重算 Mu，不再拿顶板翼缘冒充。
    """
    if rebar_ratio <= 0.0:
        return None
    As = rebar_ratio * box["A"] * 1e6 / n_lines        # 底板受拉纵筋 mm²
    ratio_top = rebar_ratio if rebar_ratio_neg is None else rebar_ratio_neg
    As_top = ratio_top * box["A"] * 1e6 / n_lines       # 顶板纵筋 mm²
    b = 2.0 * tw * 1e3 / n_lines                       # 腹板宽 mm（两道均分）
    bf = B * 1e3 / n_lines                             # 受压翼缘宽 mm
    hf = tf * 1e3
    hh = h * 1e3
    as_mm = as_ * 1e3
    Asv = 0.0
    if stirrup_dia > 0.0:
        # 两道腹板 × 双肢箍，均分到单条纵梁
        Asv = 4.0 * (math.pi * stirrup_dia ** 2 / 4.0) / n_lines
    return RebarSpec3D(
        h=hh, b=b, bf=bf, hf=hf, As=As, as_=as_mm,
        Asv=Asv, sv=stirrup_sv,
        negative_given=True,
        bf_neg=bf, hf_neg=hf,
        As_neg=As_top, Asp_neg=As, as_neg=as_mm,
    )


_AGE_CREEP_EMPTY: dict[str, Any] = {
    "mode": "",
    "creep_phi0": 0.0,
    "creep_t0": 7.0,
    "creep_beta_h": 700.0,
    "creep_power": 0.3,
    "creep_rh": 0.0,
    "creep_h": 0.0,
    "creep_fcm": 0.0,
    "shrinkage_ts": 0.0,
}


def parse_age_creep_params_3d(raw: Any) -> dict[str, Any]:
    """严格解析 3D 阶段龄期徐变/收缩 JSON/字典（空值 = 不启用曲线）。

    两种互斥模式：
    - ``PHI0``：解析曲线 ``creep_phi0/creep_t0/creep_beta_h/creep_power``；
    - ``JTG``：JTG 3362 曲线 ``creep_rh/creep_h/creep_fcm/creep_t0/shrinkage_ts``。

    返回的字典键与 ``ModelSpec3D`` 字段同名；未启用的另一族字段全部清零。
    这里只做字段/量级校验；理论厚度是否可用由具体建造器/ModelDoc 按模型拓扑复核。
    """
    if raw is None:
        return dict(_AGE_CREEP_EMPTY)
    if isinstance(raw, str):
        text = raw.strip()
        if not text:
            return dict(_AGE_CREEP_EMPTY)
        try:
            obj = json.loads(text)
        except Exception as exc:  # noqa: BLE001
            raise ValueError(f"3D 阶段龄期徐变 JSON 解析失败：{exc}") from exc
    elif isinstance(raw, Mapping):
        obj = dict(raw)
    else:
        raise ValueError("age_creep 必须是 JSON 字符串、对象或 None")
    if not isinstance(obj, dict) or not obj:
        raise ValueError(
            "age_creep 必须是非空对象；不启用曲线时请留空或传 None")
    mode = str(obj.get("mode", "") or "").strip().upper()
    if mode not in ("PHI0", "JTG"):
        raise ValueError(
            "age_creep.mode 只能是 'PHI0'（解析龄期曲线）或 'JTG'（JTG 3362 曲线）")
    allowed = (
        {"mode", "creep_phi0", "creep_t0", "creep_beta_h", "creep_power"}
        if mode == "PHI0" else
        {"mode", "creep_rh", "creep_h", "creep_fcm", "creep_t0",
         "shrinkage_ts"}
    )
    unknown = sorted(set(obj) - allowed)
    if unknown:
        raise ValueError(
            f"age_creep（{mode}）含不允许的键：{unknown}；可用键：{sorted(allowed)}")

    def num(key: str, default: float | None, *, positive: bool = False,
            label: str | None = None) -> float:
        actual = label or key
        if key not in obj:
            if default is None:
                raise ValueError(f"age_creep（{mode}）缺少必填键 {key}")
            return float(default)
        raw_v = obj[key]
        if isinstance(raw_v, bool):
            raise ValueError(f"age_creep.{actual} 必须是有限数值")
        try:
            v = float(raw_v)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"age_creep.{actual} 必须是有限数值") from exc
        if not math.isfinite(v):
            raise ValueError(f"age_creep.{actual} 必须是有限数值")
        if positive and v <= 0.0:
            raise ValueError(f"age_creep.{actual} 必须大于 0")
        if not positive and v < 0.0:
            raise ValueError(f"age_creep.{actual} 不能为负")
        return v

    out = dict(_AGE_CREEP_EMPTY)
    out["mode"] = mode
    if mode == "PHI0":
        out["creep_phi0"] = num("creep_phi0", None, positive=True)
        out["creep_t0"] = num("creep_t0", 7.0)
        out["creep_beta_h"] = num("creep_beta_h", 700.0, positive=True)
        out["creep_power"] = num("creep_power", 0.3)
    else:
        out["creep_rh"] = num("creep_rh", None, positive=True)
        out["creep_h"] = num("creep_h", 0.0)
        out["creep_fcm"] = num("creep_fcm", None, positive=True)
        out["creep_t0"] = num("creep_t0", 7.0)
        out["shrinkage_ts"] = num("shrinkage_ts", 0.0)
    return out


def build_box_grillage_3d(
    spans: tuple[float, float, float] = (30.0, 50.0, 30.0),
    B: float = 12.0,
    h: float = 2.5,
    tf: float = 0.28,
    tw: float = 0.45,
    n_lines: int = 3,
    panel: float = 2.5,
    E: float = 34.5e9,
    nu: float = 0.2,
    dens: float = 2500.0,
    grade: str = "C50",                  # 混凝土等级（应力验算用，不参与求解）
    q_deck: float = 100e3,               # 全宽桥面均布荷载 N/m（含自重），向下
    td: float = 0.6,                     # 支承断面横隔板厚度 m
    staged: bool = False,                # True=逐跨浇筑三阶段；False=一次成桥
    # opt-in：原始三跨阶段的龄期 TIME（d）；None=不写 TIME。STAGEEVOL=1 必须
    # 显式给出且三项均 >0、不倒退；生命周期追加阶段的 time 在 JSON entry 中给。
    stage_times_days: Sequence[float] | None = None,
    stage_tension_kN: float = 0.0,      # 逐跨张拉力 kN/跨（全宽），0=不张拉
    stage_tension_e: float = 0.0,       # 钢束端部偏心 m（形心上方为正）
    stage_tension_loss: float = 1.0,    # 总损失系数 Pe=P·loss
    # opt-in 分项损失表：给出时写 *PRESTRESS_LOSS 并用 LOSSREF=1 取代总损失
    # 系数，与 stage_tension_loss 互斥（后者必须保持 1.0）。默认 None 零污染。
    stage_tension_loss_table: PrestressLoss3D | dict | None = None,
    stage_tension_s: float = 0.0,       # 曲线筋矢高 m（0=直线筋）
    # opt-in 逐跨归一化曲线线形（JSON/dict）：PARABOLIC 或 POLYLINE；
    # 非空时每跨按梁节点采样为 Prestress3D.profile，并与标量 e/s 互斥。
    stage_tension_profile: Any = None,
    stage_tension_Ap_mm2: float = 0.0,  # 单束面积 mm²（信息性，不写 .dat）
    stage_tension_Ep_GPa: float = 195.0,  # 单束 Ep GPa（信息性，不写 .dat）
    stage_tension_fpk_MPa: float = 1860.0,  # 单束 fpk MPa（信息性，不写 .dat）
    lane_code: str = "",                 # "JTG_D60"=中线车道自动荷载 + 跨中影响线
    lane_ys: Sequence[float] | None = None,
    # 显式车道中心线横向 y（m）。None=沿用既有中梁单车道；非空时每条车道
    # 必须恰好落在一条已有纵梁节点线上，不做梁间插值或横向分布近似。
    lane_impacts: Sequence[float] | None = None,
    # 与 lane_ys 一一对应的冲击放大倍数（1+μ）；None=各车道交内核自动求值
    # （释放模型亦支持；模态/屈曲已用释放凝聚装配）。
    rebar_ratio: float = 0.012,          # 跨中底板受拉纵筋配筋率（按全截面 A，验算用）
    rebar_ratio_neg: float | None = None,  # 支点顶板受拉纵筋配筋率（None=同跨中）
    as_: float = 0.10,                   # 受拉钢筋合力点至受拉边缘距离 m
    stirrup_dia: float = 12.0,           # 箍筋直径 mm（双肢，0=不配箍筋）
    stirrup_sv: float = 150.0,           # 箍筋间距 mm
    title: str = "三跨连续箱梁 3D 梁格",
    stage_lifecycle: Any = None,         # 阶段束放张/重新激活 JSON/列表（opt-in）
    releases: Any = None,                # 三维梁端释放（opt-in）：Release3D 列表/对象/JSON
    creep_phi: float = 0.0,              # 静态全模型徐变系数 E/(1+χφ)
    creep_chi: float = 0.8,              # 老化系数 χ
    shrinkage_ecs: float = 0.0,          # 一次性自由收缩应变（正=缩短）
    age_creep: Any = None,               # 阶段龄期徐变/收缩 JSON/对象（PHI0/JTG）
    stage_unloads: Any = None,           # 阶段卸荷 JSON/列表（opt-in）：NODE/DOF
    stage_elem_loads: Any = None,        # 阶段单元分布荷载 JSON/列表（opt-in，线性阶段）
    stage_gravity: Any = None,           # 阶段重力 JSON/列表（opt-in，线性阶段）
    stage_self_weights: Any = None,      # 阶段增量显式自重 JSON/列表（opt-in，线性阶段）
    stage_temperature: Any = None,       # 阶段均匀温度增量 JSON/列表（opt-in，线性阶段）
    stage_element_temperatures: Any = None,  # 阶段逐单元温度增量 JSON/列表（opt-in，线性阶段）
) -> ModelSpec3D:
    """生成三跨连续箱梁空间梁格模型。

    ``stage_tension_kN > 0``：逐跨施工的每个阶段给该跨张拉一束/纵梁线，
    走 3D 内核 ``*STAGE ... PRESTRESS=`` 的等效荷载法。口径：

    * 张拉力是**全宽总量**，按纵梁线均分到 ``n_lines`` 条链上
      （每束 ``P = stage_tension_kN·1000/n_lines``），这样全截面轴压合计
      仍等于 P·loss，与 2D 单梁线的 ``*STAGE_PRESTRESS`` 同量级；
    * ``e`` 为端部偏心（m，形心上方为正）、``s`` 为曲线筋矢高（m，
      0 = 直线筋）、``loss`` 是**总**损失系数，不是 JTG 3362 分项损失
       （分项走独立的 ``stage_tension_loss_table`` / ``*PRESTRESS_LOSS`` +
       ``LOSSREF=1``；两者互斥）；
    * ``stage_tension_profile`` 为 opt-in 归一化线形 JSON/对象：
      ``{"profile":"PARABOLIC","e0":...,"e1":...,"sag":...}`` 或
      ``{"profile":"POLYLINE","points":[{"s":0,"e":...},...,
      {"s":1,"e":...}]}``（``s`` 为 0..1 归一化跨内里程，``e`` 为
      相对梁形心的竖向偏心 m、向上为正）。给出时每跨按该跨梁节点采样为
      ``Prestress3D.profile``，与标量 ``e/s`` 互斥，截面半高检查覆盖线形
      极值；默认 None 不写 ``PROFILE=``，既有 ``.dat`` 逐位不变；
    * ``stage_tension_Ap_mm2`` / ``stage_tension_Ep_GPa`` /
       ``stage_tension_fpk_MPa`` 只进 Python 侧的钢束几何与 PSC 辅助表及
       σpe≤0.75fpk / 伸长量信息，不写 ``.dat``；
       ``Ap=0`` 时 PSC 表写「未做：未给 Ap」，不猜面积；
    * ``stage_times_days`` 给出原始三跨阶段 ``TIME=``（d）；默认 None 不写，
       既有 ``.dat`` 与哈希逐位不变；损失表启用 ``stage_evolve`` 时必须给，
       且每阶段龄期 >0、不倒退，由 3D 内核按 t0/t 演化 σl6 并增量更新 Pe；
       生命周期追加阶段的龄期由 ``stage_lifecycle`` entry 的 ``time`` 给出；
    * ``creep_phi`` / ``creep_chi`` / ``shrinkage_ecs`` 为静力徐变、老化系数与
      一次性自由收缩应变；``age_creep`` 为阶段龄期徐变/收缩 JSON 或对象
      （``PHI0`` 解析曲线或 ``JTG`` 规范曲线，见 ``parse_age_creep_params_3d``），
      启用后要求 ``staged=True`` 且所有阶段 ``TIME>0`` 不倒退，JTG 模式还需
      ``creep_h>0`` mm；全零默认不写 ``*CREEP``/``*SHRINKAGE``，既有 ``.dat``
      逐位不变；
    * 必须 ``staged=True``；参数非法一律硬报错，不静默忽略，也不拿
      「一次成桥」兜底。默认全 0 时完全不写 ``PRESTRESS=``，既有 ``.dat``
      逐位不变。
    * ``stage_lifecycle`` 为 opt-in 阶段束放张/重新激活配置（JSON 字符串或
      解析后列表）；空默认不写 ``PRESTRESS_OFF/ON``，非空要求 ``staged=True``
      且 ``stage_tension_kN > 0``，必要时按连续阶段号追加空阶段，每阶段束号
      按纵梁线生成顺序 1..n_lines；可与 ``stage_evolve`` 同用。
    * ``stage_unloads`` 为 opt-in 阶段卸荷配置（JSON 字符串/列表），每项
      ``{"stage": 2, "node": 17, "dofs": "3"}``；要求 ``staged=True``
      且至少两个施工阶段，按 ``(node,dof)`` 卸除此前累计的 ``*STAGE_LOAD``，
      或 ``{"stage": 2, "elems": [1, 2]}`` 按单元卸除此前累计阶段分布荷载，
      本阶段随后施加的荷载仍生效；两种写法互斥。
      默认 None 不写 ``*STAGE_UNLOAD``，既有 ``.dat`` 逐位不变。
    * ``stage_elem_loads`` 为 opt-in 阶段单元分布荷载配置（JSON 字符串/列表），
      每项 ``{"stage": 1, "elems": [1, 2], "dir": "GZ", "q1": -5000, "q2": -5000}``；
      要求 ``staged=True`` 且至少两个施工阶段，仅支持梁格普通 BEAM 单元且必须
      在该阶段已激活；默认 None 不写 ``*STAGE_ELEMENT_LOAD``，既有 ``.dat`` 逐位不变。
    * ``stage_gravity`` 为 opt-in 阶段重力配置（JSON 字符串/列表），每项
      ``{"stage": 1, "gx": 0, "gy": 0, "gz": -9.81}``；要求 ``staged=True``
      且至少两个施工阶段。自声明阶段起生效并延续到后续阶段，密度/附加质量
      自动自重按单元在首次处于有重力阶段时只计一次。注意既有 ``q_deck``
      桥面恒载默认包含自重，启用阶段重力时请在 ``q_deck`` 中扣除该部分重量，
      避免自动自重与桥面恒载重复计入；本文不猜 q 的自重占比。
    * ``stage_self_weights`` 为 opt-in 阶段增量显式自重配置，每项
      ``{"stage": 1, "elems": "ALL" 或 [1,2], "rule": "RHO"|"MASS", "value": ...}``；
      要求已有本阶段或更早阶段的非零阶段重力，单元必须在本阶段已激活；显式
      规则每次声明增量叠加（可用于二期铺装等），默认 None 不写
      ``*STAGE_GRAVITY``/``*STAGE_SELF_WEIGHT``，既有 ``.dat`` 逐位不变。
    * ``stage_temperature`` 为 opt-in 阶段均匀温度增量配置，每项
      ``{"stage": 1, "dt": 15}``（℃），按本阶段已激活单元增量施加、不跨阶段
      继承；``stage_element_temperatures`` 为逐单元温度增量配置，每项
      ``{"stage": 2, "elems": [1,2], "kind": "GRADIENT", "dt": 10}``，
      ``GRADIENT`` 仅 BEAM 且需梁高 H；两者均要求至少两个阶段、引用单元在本阶段
      已激活。启用时若 BEAM 实常数 ALPHA/H 为 0，自动补写 ALPHA=1e-5、H=h
      （不覆盖已有非零值），避免温度等效荷载静默为零；默认 None 不写
      ``*STAGE_TEMPERATURE``/``*STAGE_ELEMENT_TEMPERATURE``，既有 ``.dat`` 逐位不变。
    * ``releases`` 为 opt-in 三维梁端释放（``Release3D`` 数组/dict/JSON）；
      默认 None 不写 ``*RELEASE``，既有 ``.dat`` 逐位不变。仅 BEAM 线性静力/
      线性阶段；模态/屈曲通过 ``CᵀFC`` 释放凝聚支持。释放模型可使用
      ``lane_code='JTG_D60'`` 活载，未给 ``lane_impacts`` 时按成桥释放模型
      模态基频自动求冲击，也可显式给每车道 1+μ（1.0 仍表示自动冲击）。
    """
    if n_lines < 3 or n_lines % 2 == 0:
        raise ValueError("n_lines 必须为 ≥3 的奇数（含中梁线，对称）")
    loss_table = stage_tension_loss_table
    if loss_table is not None and not isinstance(loss_table, PrestressLoss3D):
        if isinstance(loss_table, dict):
            loss_table = PrestressLoss3D(**loss_table)
        else:
            raise ValueError(
                "stage_tension_loss_table 必须是 PrestressLoss3D 或 dict")
    if loss_table is not None:
        if not staged:
            raise ValueError("3D 梁格分项损失表要求 staged=True")
        if stage_tension_kN <= 0.0:
            raise ValueError(
                "3D 梁格分项损失表要求 stage_tension_kN > 0（没有阶段束时不会应用）")
        if abs(stage_tension_loss - 1.0) > 1e-12:
            raise ValueError(
                "启用分项损失表时，stage_tension_loss 必须留 1.0"
                "（LOSS 与 LOSSREF 互斥）")
    stage_times: list[float] | None = None
    if stage_times_days is not None:
        if not staged:
            raise ValueError("stage_times_days 要求 staged=True（逐跨施工阶段）")
        try:
            stage_times = [float(v) for v in stage_times_days]
        except (TypeError, ValueError) as exc:
            raise ValueError("stage_times_days 必须是 3 个有限数值") from exc
        if len(stage_times) != len(spans):
            raise ValueError(
                f"stage_times_days 长度必须等于阶段数 {len(spans)}")
        if any((not math.isfinite(v)) or v < 0.0 for v in stage_times):
            raise ValueError("stage_times_days 必须为非负有限数")
    age_params = parse_age_creep_params_3d(age_creep)
    age_mode = str(age_params.get("mode") or "")
    try:
        creep_phi = float(creep_phi)
        creep_chi = float(creep_chi)
        shrinkage_ecs = float(shrinkage_ecs)
    except (TypeError, ValueError) as exc:
        raise ValueError("creep_phi / creep_chi / shrinkage_ecs 必须是有限数值") from exc
    if (not math.isfinite(creep_phi) or creep_phi < 0.0
            or not math.isfinite(creep_chi) or creep_chi < 0.0
            or not math.isfinite(shrinkage_ecs) or shrinkage_ecs < 0.0):
        raise ValueError(
            "creep_phi、creep_chi、shrinkage_ecs 必须为非负有限数")
    if age_mode:
        if not staged:
            raise ValueError("3D 梁格龄期徐变/收缩曲线要求 staged=True（逐跨施工）")
        if age_mode == "JTG" and float(age_params.get("creep_h") or 0.0) <= 0.0:
            raise ValueError(
                "JTG 龄期徐变/收缩曲线需要 creep_h>0（mm；梁格实常数未填 HTH）")
        if stage_times is None:
            raise ValueError(
                "启用 3D 龄期徐变/收缩曲线时必须给 stage_times_days（3 个施工阶段 TIME）")
        if any(v <= 0.0 for v in stage_times):
            raise ValueError("启用 3D 龄期徐变/收缩曲线时每个施工阶段 TIME 必须 >0")
        if any(stage_times[k] < stage_times[k - 1] - 1e-12
               for k in range(1, len(stage_times))):
            raise ValueError("启用 3D 龄期徐变/收缩曲线时阶段 TIME 不能倒退")
    if loss_table is not None and loss_table.stage_evolve:
        if stage_times is None:
            raise ValueError(
                "损失表启用 stage_evolve 时必须给 stage_times_days"
                "（原始三阶段 TIME；生命周期追加阶段用 JSON 的 time）")
        if any(v <= 0.0 for v in stage_times):
            raise ValueError("stage_evolve 要求每个施工阶段 stage_times_days > 0")
        if any(stage_times[k] < stage_times[k - 1] - 1e-12
               for k in range(1, len(stage_times))):
            raise ValueError("stage_evolve 要求 stage_times_days 不倒退")
    if not math.isfinite(stage_tension_Ap_mm2) or stage_tension_Ap_mm2 < 0.0:
        raise ValueError("stage_tension_Ap_mm2 必须为非负有限数")
    if not math.isfinite(stage_tension_Ep_GPa) or stage_tension_Ep_GPa <= 0.0:
        raise ValueError("stage_tension_Ep_GPa 必须为正有限数")
    if not math.isfinite(stage_tension_fpk_MPa) or stage_tension_fpk_MPa <= 0.0:
        raise ValueError("stage_tension_fpk_MPa 必须为正有限数")
    from tendon_geometry import parse_local_tendon_profile

    profile_spec = parse_local_tendon_profile(stage_tension_profile)
    if profile_spec is not None:
        if not staged:
            raise ValueError("3D 梁格曲线钢束线形要求 staged=True")
        if stage_tension_kN <= 0.0:
            raise ValueError(
                "3D 梁格曲线钢束线形需要 stage_tension_kN > 0"
                "（没有阶段束时不会应用）")
        if abs(stage_tension_e) > 1e-15 or abs(stage_tension_s) > 1e-15:
            raise ValueError(
                "stage_tension_profile 与标量 stage_tension_e / "
                "stage_tension_s 互斥；给出逐节点线形时标量应留 0")
        max_abs = profile_spec.max_abs_eccentricity()
        if max_abs > h / 2 + 1e-12 * max(1.0, h):
            raise ValueError(
                f"钢束线形最大偏心 |e|={max_abs:g} m 超出截面半高 {h/2:g} m")
    if stage_tension_kN > 0.0:
        if not staged:
            raise ValueError("3D 梁格逐跨张拉要求 staged=True")
        # 编号统一走 BlockNumbering（契约 §5.1），按组件组顺序分配，
        # 不再按 n_lines / 总梁段数切 legacy/wide；阶段激活与张拉链都按
        # 元素元数据查表。改编号会刷新默认 .dat 哈希，力学结果不变（§5.3）。
        if not 0.0 < stage_tension_loss <= 1.0:
            raise ValueError("stage_tension_loss 必须在 (0, 1]")
        if abs(stage_tension_e) > h / 2:
            raise ValueError(
                f"钢束偏心 |e|={abs(stage_tension_e):g} m 超出截面半高 {h/2:g} m")
        if abs(stage_tension_s) > h / 2:
            raise ValueError(
                f"曲线筋矢高 |s|={abs(stage_tension_s):g} m 超出截面半高 {h/2:g} m")
    elif stage_tension_kN < 0.0:
        raise ValueError("stage_tension_kN 不能为负（0 = 不张拉）")

    L_tot = sum(spans)
    G = E / (2 * (1 + nu))

    # ---- 节点离散：每跨独立等分（n=ceil(span/panel)），支承断面必为节点 ----
    xs: list[float] = [0.0]
    support_idx: list[int] = [0]
    for s in spans:
        n_seg = max(int(-(-s // panel)), 1)     # ceil(s/panel)
        for j in range(1, n_seg + 1):
            xs.append(xs[-1] + s / n_seg)
        support_idx.append(len(xs) - 1)
    dx_mean = L_tot / (len(xs) - 1)
    # 编号统一走 BlockNumbering（契约 §5.1）：节点、单元各持一个分配器，
    # 按组件组顺序 allocate，不散写 `*100` / `500` 之类大段常量。
    nn = BlockNumbering()
    en = BlockNumbering()

    # ---- 断面几何 ----
    box = box_section(B, h, tf, tw)
    # 普通断面横梁：闭合箱横向条带的框架刚度（Hambly 梁格法——
    # 顶/底板条带视为横向梁的上下翼缘，梁高取箱高）
    strip_w = dx_mean
    d_box = h - tf                          # 上下翼缘形心距
    cross = {
        "A": 2 * tf * strip_w,
        "IY": 2 * tf * strip_w * (d_box / 2) ** 2
              + 2 * tf ** 3 * strip_w / 12,
        "J": 2 * (tf * strip_w) ** 3 / 3,
    }
    # 支承断面横梁：实体横隔板（深梁，承担双支座间传载）
    diaph = {
        "A": h * td,
        "IY": td * h ** 3 / 12,
        "J": (2 * B + 2 * h) * td ** 3 / 3,   # 细长闭合环扭转近似（薄板条之和）
    }

    # ---- 纵梁线位置（对称，边线在腹板处）----
    ys = [-B / 2 + i * B / (n_lines - 1) for i in range(n_lines)]

    # ---- 节点：按纵梁线逐线分配（组件组顺序见契约 §5.2）----
    node_rows = [nn.allocate(len(xs)) for _ in range(n_lines)]
    node_id = lambda li, i: node_rows[li][i]
    nodes = []
    for li in range(n_lines):
        for i, x in enumerate(xs):
            nodes.append(Node3D(id=node_id(li, i), x=x, y=ys[li], z=0.0))

    # ---- 单元类型/材料/实常数 ----
    materials = [Material3D(id=1, E=E, dens=dens, grade=grade)]
    from temperature_gradient import box_grillage_width_profile
    girder_temp_section = [
        TempSectionPoint3D(z=z, width=w)
        for z, w in box_grillage_width_profile(B, h, tf, tw, n_lines)
    ]
    reals = [
        RealConst3D(id=1, A=box["A"] / n_lines, IY=box["IY"] / n_lines,
                    IZ=box["A"] / n_lines * (B / n_lines) ** 2 / 8,  # 横向弯曲粗估
                    J=box["J"] / n_lines, G=G,
                    WT=box["WT"] / n_lines, WB=box["WB"] / n_lines,
                    AW=box["AW"] / n_lines,          # 腹板也按纵梁线均分
                    temp_section=girder_temp_section,
                    rebar=_rebar_spec(box, B, h, tf, tw, n_lines,
                                      rebar_ratio, as_, stirrup_dia, stirrup_sv,
                                      rebar_ratio_neg)),
        RealConst3D(id=2, A=cross["A"], IY=cross["IY"], IZ=cross["A"] * panel ** 2 / 12,
                    J=cross["J"], G=G, AW=cross["A"] / 1.5),
        RealConst3D(id=3, A=diaph["A"], IY=diaph["IY"], IZ=diaph["A"] * B ** 2 / 12,
                    J=diaph["J"], G=G, AW=diaph["A"] / 1.5),
    ]
    etypes = [
        ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1),   # 纵梁
        ElemTypeDef3D(id=2, kind="BEAM", mat=1, real=2),   # 普通断面横梁
        ElemTypeDef3D(id=3, kind="BEAM", mat=1, real=3),   # 支承断面横隔板
    ]

    # ---- 单元：先逐线分配纵梁单元，再一次性分配横梁单元（契约 §5.2）----
    # 阶段激活要按「线号 + 段号 / 断面 x」定位，不从单元号反解。
    girder_rows = [en.allocate(len(xs) - 1) for _ in range(n_lines)]
    girder_id = lambda li, i: girder_rows[li][i]
    cross_ids = en.allocate((n_lines - 1) * len(xs))
    elements = []
    girder_meta: list[tuple[int, int, int]] = []   # (eid, 线号, 段号)
    cross_meta: list[tuple[int, float]] = []       # (eid, 断面 x)
    for li in range(n_lines):
        for i in range(len(xs) - 1):
            eid = girder_id(li, i)
            elements.append(Element3D(id=eid, etype=1,
                                      n1=node_id(li, i), n2=node_id(li, i + 1)))
            girder_meta.append((eid, li, i))
    cross_seq = 0
    support_set = set(support_idx)
    for i in range(len(xs)):
        et = 3 if i in support_set else 2    # 支承断面用横隔板刚度
        for li in range(n_lines - 1):
            eid = cross_ids[cross_seq]
            elements.append(Element3D(id=eid, etype=et,
                                      n1=node_id(li, i), n2=node_id(li + 1, i)))
            cross_meta.append((eid, xs[i]))
            cross_seq += 1
    if len({e.id for e in elements}) != len(elements):
        raise ValueError("梁格单元编号重复：请核对契约 §5.1 分配器")

    # ---- 边界：双支座 + 一个纵向固定点 ----
    boundaries = []
    for i in sorted(support_idx):
        for li in (0, n_lines - 1):          # 边纵梁线 = 腹板/支座位置
            boundaries.append(Boundary3D(node=node_id(li, i), dofs=(2, 3)))
    # 纵桥向固定：起始桥台中梁线（防刚体平动，尽量少约束）
    boundaries.append(Boundary3D(node=node_id(n_lines // 2, min(support_idx)),
                                 dofs=(1, 1)))

    # ---- 荷载：q 全宽均摊到各线，节点受荷宽度取相邻段均值 ----
    q_line = q_deck / n_lines
    trib = []                              # 每个节点的受荷宽度
    for i in range(len(xs)):
        left = (xs[i] - xs[i - 1]) / 2 if i > 0 else 0.0
        right = (xs[i + 1] - xs[i]) / 2 if i < len(xs) - 1 else 0.0
        trib.append(left + right)

    # ---- 施工阶段 ----
    tendon_defs = []
    if staged:
        # 逐跨浇筑：阶段 k 激活第 k 跨内全部构件，荷载只挂本跨
        # （单元按跨度分段：纵梁按段中点、横梁按节点归属）
        sup_x = [xs[i] for i in support_idx]
        def span_of_x(x: float) -> int:
            for k in range(len(spans)):
                if x <= sup_x[k + 1] + 1e-6:
                    return k
            return len(spans) - 1

        stages = []
        for k in range(len(spans)):
            act = []
            # 按元数据定位（不再从单元号反解）；顺序仍是先纵梁后横梁，
            # ACTIVE= 顺序与旧实现一致，仅编号数值按 §5.1 变化。
            for eid, _li, i in girder_meta:
                xm = (xs[i] + xs[i + 1]) / 2
                if span_of_x(xm) == k:
                    act.append(eid)
            for eid, x in cross_meta:
                if span_of_x(x) == k:
                    act.append(eid)
            # 本跨受荷宽度（跨界节点只取跨内半段）
            loads_k = []
            x_lo, x_hi = sup_x[k], sup_x[k + 1]
            for li in range(n_lines):
                for i in range(len(xs)):
                    if not (x_lo - 1e-6 <= xs[i] <= x_hi + 1e-6):
                        continue
                    left = (xs[i] - xs[i - 1]) / 2 if i > 0 else 0.0
                    right = (xs[i + 1] - xs[i]) / 2 if i < len(xs) - 1 else 0.0
                    w = 0.0
                    if i > 0 and xs[i] - left / 2 >= x_lo - 1e-6:
                        w += left
                    if i < len(xs) - 1 and xs[i] + right / 2 <= x_hi + 1e-6:
                        w += right
                    if w > 0:
                        loads_k.append(NodalLoad3D(node=node_id(li, i), dof=3,
                                                   value=-q_line * w))
            # 逐跨张拉：本跨每条纵梁线各挂一束直线/曲线筋。链用
            # `girder_id(li, i)` 取号（i 从本跨左支承断面到前一格），
            # 这些单元在同一阶段激活、首尾相接成开链，
            # 内核的 PRESTRESS= 链校验才过。
            ps_list = []
            if stage_tension_kN > 0.0:
                from tendon_geometry import TendonDef

                act_set = set(act)
                i0, i1 = support_idx[k], support_idx[k + 1]
                ap_m2 = stage_tension_Ap_mm2 * 1e-6
                ep_pa = stage_tension_Ep_GPa * 1e9
                fpk_pa = stage_tension_fpk_MPa * 1e6
                prof_vals: list[float] = []
                if profile_spec is not None:
                    span_x = xs[i0:i1 + 1]
                    span_len = span_x[-1] - span_x[0]
                    if not span_len > 1e-12:
                        raise ValueError(
                            f"第 {k + 1} 跨长度必须大于 0 才能采样曲线钢束线形")
                    s_nodes = [(x - span_x[0]) / span_len for x in span_x]
                    prof_vals = profile_spec.sample(s_nodes)
                for li in range(n_lines):
                    chain = [girder_id(li, i) for i in range(i0, i1)]
                    missing = [eid for eid in chain if eid not in act_set]
                    if missing or len(chain) < 1:
                        raise ValueError(
                            f"第 {k + 1} 跨纵梁线 {li} 的张拉链未全部激活：{missing}")
                    p_line = stage_tension_kN * 1e3 / n_lines
                    loss_value = (1.0 if loss_table is not None
                                  else stage_tension_loss)
                    loss_ref = 1 if loss_table is not None else 0
                    if profile_spec is None:
                        ps_list.append(Prestress3D(
                            elems=chain,
                            P=p_line,
                            e=stage_tension_e,
                            s=stage_tension_s,
                            loss=loss_value,
                            loss_ref=loss_ref,
                            Ap=ap_m2,
                            fpk=fpk_pa,
                        ))
                        tendon_defs.append(TendonDef(
                            id=f"G{k + 1}-{li + 1}", stage=k + 1,
                            ordinal=li + 1,
                            x0=x_lo, x1=x_hi, y=float(ys[li]),
                            z0=stage_tension_e, z1=stage_tension_e,
                            sag=stage_tension_s, elems=chain, P=p_line,
                            e=stage_tension_e, loss=loss_value,
                            loss_ref=loss_ref, Ap=ap_m2, Ep=ep_pa, fpk=fpk_pa,
                        ))
                    else:
                        ps_list.append(Prestress3D(
                            elems=chain, P=p_line, profile=list(prof_vals),
                            loss=loss_value, loss_ref=loss_ref,
                            Ap=ap_m2, fpk=fpk_pa))
                        tendon_defs.append(profile_spec.to_tendon_def(
                            id=f"G{k + 1}-{li + 1}", stage=k + 1,
                            ordinal=li + 1, x0=x_lo, x1=x_hi,
                            y=float(ys[li]), elems=chain, P=p_line,
                            loss=loss_value, loss_ref=loss_ref,
                            Ap=ap_m2, Ep=ep_pa, fpk=fpk_pa))
            stages.append(Stage3D(
                id=k + 1, activate=act, loads=loads_k, prestress=ps_list,
                time=(stage_times[k] if stage_times is not None else 0.0)))
    else:
        loads = []
        for li in range(n_lines):
            for i in range(len(xs)):
                loads.append(NodalLoad3D(node=node_id(li, i), dof=3,
                                         value=-q_line * trib[i]))
        stages = [Stage3D(id=1, activate=[e.id for e in elements], loads=loads)]

    # 阶段束放张/重新激活（opt-in）：空配置不改既有 .dat；非空时要求
    # 已开启逐跨施工并生成阶段束，必要时按连续阶段号追加空阶段承载动作。
    _lifecycle_entries = parse_stage_lifecycle(stage_lifecycle)
    if _lifecycle_entries:
        if not staged or stage_tension_kN <= 0.0:
            raise ValueError(
                "3D 梁格阶段预应力生命周期需要开启逐跨施工并设置逐跨张拉力 > 0")
        apply_stage_lifecycle(stages, _lifecycle_entries,
                              lambda sid: Stage3D(id=sid))
    if age_mode or (loss_table is not None and loss_table.stage_evolve):
        stage_ts = [float(getattr(s, "time", 0.0) or 0.0) for s in stages]
        if any(t <= 0.0 for t in stage_ts):
            raise ValueError(
                "启用阶段龄期时变时每个施工阶段 TIME 必须 >0"
                "（生命周期追加阶段请在 JSON entry 中用 time 给出）")
        if any(stage_ts[k] < stage_ts[k - 1] - 1e-12
               for k in range(1, len(stage_ts))):
            raise ValueError("启用阶段龄期时变时施工阶段 TIME 不能倒退")

    # 阶段序列（含生命周期追加阶段）确定后，计算每阶段末激活单元集合。
    stage_by_id = {int(s.id): s for s in stages}
    stage_index = {int(s.id): idx for idx, s in enumerate(stages)}
    active_after: list[set[int]] = []
    _active_set: set[int] = set()
    for _st in stages:
        _active_set = set(_active_set)
        _active_set.update(int(x) for x in _st.activate)
        _active_set.difference_update(int(x) for x in _st.deactivate)
        active_after.append(_active_set)
    element_ids_all = {int(e.id) for e in elements}
    node_ids_all = {int(n.id) for n in nodes}

    # 阶段卸荷（opt-in）：支持 NODE/DOF（累计节点荷载）与 ELEM（累计单元分布荷载）。
    unload_entries = parse_stage_unloads_3d(stage_unloads)
    if unload_entries:
        if not staged or len(stages) < 2:
            raise ValueError(
                "3D 梁格阶段卸荷需要至少两个施工阶段（请开启逐跨施工三阶段序列）")
        for sid, item in unload_entries:
            target = stage_by_id.get(sid)
            if target is None:
                raise ValueError(
                    f"阶段卸荷引用了不存在的施工阶段 {sid}"
                    f"（当前阶段号：{sorted(stage_by_id)}）")
            tidx = stage_index[sid]
            if item.elems:
                for eid in item.elems:
                    if eid not in element_ids_all:
                        raise ValueError(
                            f"阶段 {sid} 卸荷引用了不存在的单元 {eid}")
                    if eid not in active_after[tidx]:
                        raise ValueError(
                            f"阶段 {sid} 卸荷引用了本阶段未激活的单元 {eid}")
                existing_elems = {
                    eid for u in target.unloads for eid in u.elems}
                overlap_elems = sorted(existing_elems & set(item.elems))
                if overlap_elems:
                    raise ValueError(
                        f"阶段 {sid} 重复卸荷单元 {overlap_elems}")
                target.unloads.append(item)
                continue
            if item.node not in node_ids_all:
                raise ValueError(
                    f"阶段 {sid} 卸荷引用了不存在的节点 {item.node}")
            if item.dofs is None or item.dofs[1] > 6:
                raise ValueError(
                    f"阶段 {sid} 卸荷自由度超出普通 BEAM 节点上限 6：{item.dofs}")
            existing = {
                (u.node, d) for u in target.unloads
                if not u.elems and u.node is not None and u.dofs is not None
                for d in range(u.dofs[0], u.dofs[1] + 1)}
            new_pairs = {(item.node, d)
                         for d in range(item.dofs[0], item.dofs[1] + 1)}
            overlap = sorted(existing & new_pairs)
            if overlap:
                ov = "、".join(f"N{n}/DOF{d}" for n, d in overlap)
                raise ValueError(f"阶段 {sid} 重复卸荷 {ov}")
            target.unloads.append(item)

    # 阶段单元分布荷载（opt-in，3D 线性阶段）：每项按 elems 展开到对应阶段。
    elem_load_entries = parse_stage_elem_loads_3d(stage_elem_loads)
    if elem_load_entries:
        if not staged or len(stages) < 2:
            raise ValueError(
                "3D 梁格阶段单元分布荷载需要至少两个施工阶段（请开启逐跨施工三阶段序列）")
        for sid, load in elem_load_entries:
            target = stage_by_id.get(sid)
            if target is None:
                raise ValueError(
                    f"阶段单元分布荷载引用了不存在的施工阶段 {sid}"
                    f"（当前阶段号：{sorted(stage_by_id)}）")
            tidx = stage_index[sid]
            for eid in load.elems:
                if eid not in element_ids_all:
                    raise ValueError(
                        f"阶段 {sid} 单元分布荷载引用了不存在的单元 {eid}")
                if eid not in active_after[tidx]:
                    raise ValueError(
                        f"阶段 {sid} 单元分布荷载引用了本阶段未激活的单元 {eid}")
            target.elem_loads.append(load)

    # 阶段重力/自重（opt-in，3D 线性阶段）：重力自声明阶段起延续；显式自重
    # 为本阶段增量规则。默认空输入不写 *STAGE_GRAVITY/*STAGE_SELF_WEIGHT。
    gravity_entries = parse_stage_gravities_3d(stage_gravity)
    self_weight_entries = parse_stage_self_weights_3d(stage_self_weights)
    if gravity_entries or self_weight_entries:
        if not staged or len(stages) < 2:
            raise ValueError(
                "3D 梁格阶段重力/自重需要至少两个施工阶段（请开启逐跨施工三阶段序列）")
        gravity_by_stage: dict[int, StageGravity3D] = {}
        for sid, gval in gravity_entries:
            target = stage_by_id.get(sid)
            if target is None:
                raise ValueError(
                    f"阶段重力引用了不存在的施工阶段 {sid}"
                    f"（当前阶段号：{sorted(stage_by_id)}）")
            if target.gravity is not None:
                raise ValueError(f"阶段 {sid} 重复定义重力")
            target.gravity = gval
            gravity_by_stage[sid] = gval
        sw_by_stage: dict[int, list[StageSelfWeight3D]] = {}
        for sid, sw in self_weight_entries:
            if sid not in stage_by_id:
                raise ValueError(
                    f"阶段自重引用了不存在的施工阶段 {sid}"
                    f"（当前阶段号：{sorted(stage_by_id)}）")
            sw_by_stage.setdefault(sid, []).append(sw)
        cur_g = (0.0, 0.0, 0.0)
        for st in stages:
            sid = int(st.id)
            if sid in gravity_by_stage:
                gval = gravity_by_stage[sid]
                cur_g = (float(gval.gx), float(gval.gy), float(gval.gz))
            for sw in sw_by_stage.get(sid, ()):
                if sw.elems is not None:
                    if not sw.elems:
                        raise ValueError(f"阶段 {sid} 的自重 elems 不能为空")
                    tidx = stage_index[sid]
                    for eid in sw.elems:
                        if eid not in element_ids_all:
                            raise ValueError(
                                f"阶段 {sid} 的自重引用了不存在的单元 {eid}")
                        if eid not in active_after[tidx]:
                            raise ValueError(
                                f"阶段 {sid} 的自重引用了本阶段未激活的单元 {eid}")
                if sum(x * x for x in cur_g) <= 0.0:
                    raise ValueError(
                        f"阶段 {sid} 的自重需要在本阶段或更早阶段给出非零阶段重力")
                st.self_weights.append(sw)

    # 阶段均匀/逐单元温度增量（opt-in，3D 线性阶段）：与 *STAGE_TEMP_PROFILE
    # 同口径，本阶段增量施加到当前已激活单元，不跨阶段继承。默认空不写新段。
    stage_temp_entries = parse_stage_temperatures_3d(stage_temperature)
    stage_elem_temp_entries = parse_stage_element_temperatures_3d(
        stage_element_temperatures)
    if stage_temp_entries or stage_elem_temp_entries:
        if not staged or len(stages) < 2:
            raise ValueError(
                "3D 梁格阶段温度需要至少两个施工阶段（请开启逐跨施工三阶段序列）")
        for sid, dt_val in stage_temp_entries:
            target = stage_by_id.get(sid)
            if target is None:
                raise ValueError(
                    f"阶段均匀温度引用了不存在的施工阶段 {sid}"
                    f"（当前阶段号：{sorted(stage_by_id)}）")
            if target.uniform_temperature is not None:
                raise ValueError(f"阶段 {sid} 重复定义均匀温度")
            target.uniform_temperature = dt_val
        for sid, et in stage_elem_temp_entries:
            target = stage_by_id.get(sid)
            if target is None:
                raise ValueError(
                    f"阶段单元温度引用了不存在的施工阶段 {sid}"
                    f"（当前阶段号：{sorted(stage_by_id)}）")
            tidx = stage_index[sid]
            for eid in et.elems:
                if eid not in element_ids_all:
                    raise ValueError(
                        f"阶段 {sid} 的单元温度引用了不存在的单元 {eid}")
                if eid not in active_after[tidx]:
                    raise ValueError(
                        f"阶段 {sid} 的单元温度引用了本阶段未激活的单元 {eid}")
            target.element_temperatures.append(et)
        # 温度等效荷载需要梁实常数带 ALPHA/H；仅在启用阶段温度时补写。
        for r in reals:
            if float(getattr(r, "H", 0.0) or 0.0) <= 0.0:
                r.H = float(h)
            if float(getattr(r, "ALPHA", 0.0) or 0.0) <= 0.0:
                r.ALPHA = 1.0e-5

    # 三维梁端释放（opt-in）：空输入不写 *RELEASE，既有 .dat 逐位不变。
    # 释放模型支持线性静力/阶段、模态/屈曲与车道活载；未给 IMPACT 时由
    # 释放模态凝聚求竖向基频自动冲击。
    release_defs = parse_release_3d_spec(releases)
    if release_defs:
        girder_element_ids = {e.id for e in elements}
        for rel_item in release_defs:
            if rel_item.elem not in girder_element_ids:
                raise ValueError(
                    f"三维梁端释放引用了不存在的梁格单元 {rel_item.elem}")

    # ---- 车道荷载与影响线（可选）----
    influences = []
    lanes = []
    if lane_code not in ("", "JTG_D60"):
        raise ValueError("lane_code 仅支持 '' 或 'JTG_D60'")
    if lane_ys is not None and not lane_code:
        raise ValueError("lane_ys 需要同时给出 lane_code='JTG_D60'")
    if lane_impacts is not None and not lane_code:
        raise ValueError("lane_impacts 需要同时给出 lane_code='JTG_D60'")
    if lane_code:
        if lane_ys is None:
            lane_indices = [n_lines // 2]       # 既有默认：中梁单车道
        else:
            raw_ys = tuple(lane_ys)
            if not raw_ys:
                raise ValueError(
                    "lane_ys 不能为空序列；需要既有中梁单车道时请省略或写 None")
            tol = 1e-9 * max(1.0, abs(B))
            lane_indices: list[int] = []
            chosen: list[float] = []
            for k, raw in enumerate(raw_ys):
                try:
                    ly = float(raw)
                except (TypeError, ValueError) as exc:
                    raise ValueError(f"lane_ys[{k}] 不是数值：{raw!r}") from exc
                if not math.isfinite(ly):
                    raise ValueError(f"lane_ys[{k}] 必须为有限数")
                if abs(ly) > B / 2.0 + tol:
                    raise ValueError(
                        f"lane_ys[{k}]={ly:g} m 超出桥面范围 [-{B / 2:g}, {B / 2:g}]")
                if any(abs(ly - prev) <= tol for prev in chosen):
                    raise ValueError(f"lane_ys 中 y={ly:g} m 重复")
                li = next((i for i, yy in enumerate(ys)
                           if abs(yy - ly) <= tol), None)
                if li is None:
                    available = ", ".join(f"{yy:.6g}" for yy in ys)
                    raise ValueError(
                        f"lane_ys[{k}]={ly:g} m 未落在纵梁节点线上（当前可用："
                        f"{available}）；请增大 n_lines 使网格包含车道中心线，"
                        "程序不会把梁间位置偷偷近似到最近纵梁")
                lane_indices.append(li)
                chosen.append(ys[li])

        if lane_impacts is None:
            impacts = [1.0] * len(lane_indices)
        else:
            raw_impacts = tuple(lane_impacts)
            if len(raw_impacts) != len(lane_indices):
                raise ValueError(
                    f"lane_impacts 数量 {len(raw_impacts)} 与车道数 "
                    f"{len(lane_indices)} 不一致")
            impacts = []
            for k, raw in enumerate(raw_impacts):
                try:
                    value = float(raw)
                except (TypeError, ValueError) as exc:
                    raise ValueError(f"lane_impacts[{k}] 不是数值") from exc
                if not math.isfinite(value) or value <= 0.0:
                    raise ValueError(
                        f"lane_impacts[{k}] 必须为正有限数（1+μ），当前 {value:g}")
                impacts.append(value)

        c_line = n_lines // 2
        mid_i = (support_idx[1] + support_idx[2]) // 2      # 中跨跨中
        influences.append(Influence3D(node=node_id(c_line, mid_i), dof=3))
        for li, impact in zip(lane_indices, impacts):
            # 一条显式 *LANE_3D 就是一条真实纵梁节点链；不再把多车道
            # 塞进 lane_count/reduction/eccentricity 的横向分布系数。
            lanes.append(Lane3D(
                nodes=[node_id(li, i) for i in range(len(xs))],
                dof=3, code=lane_code, impact=impact,
                reduction=1.0, lane_count=1, eccentricity=1.0))

    return ModelSpec3D(
        title=title,
        nodes=nodes,
        materials=materials,
        reals=reals,
        etypes=etypes,
        elements=elements,
        boundaries=boundaries,
        stages=stages,
        tendons=tendon_defs,
        prestress_losses={1: loss_table} if loss_table is not None else {},
        influences=influences,
        lanes=lanes,
        releases=release_defs,
        creep_phi=creep_phi,
        creep_chi=creep_chi,
        shrinkage_ecs=shrinkage_ecs,
        creep_phi0=float(age_params.get("creep_phi0") or 0.0),
        creep_t0=float(age_params.get("creep_t0") or 0.0),
        creep_beta_h=float(age_params.get("creep_beta_h") or 0.0),
        creep_power=float(age_params.get("creep_power") or 0.0),
        creep_rh=float(age_params.get("creep_rh") or 0.0),
        creep_h=float(age_params.get("creep_h") or 0.0),
        creep_fcm=float(age_params.get("creep_fcm") or 0.0),
        shrinkage_ts=float(age_params.get("shrinkage_ts") or 0.0),
    )
