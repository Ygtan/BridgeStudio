"""统一模型外壳 ModelDoc —— 界面与求解器之间的唯一类型（C 方案）。

为什么需要这一层
---------------
改造前存在两条互不相通的管线：

- `ModelSpec` 是**声明式**的（跨度/支座/单一截面/荷载），节点由求解器离散；
- `BridgeSpec` 是**展开式**的（直接持有 nodes/elements 表）。

两者抽象层级不同，于是 `app.py` 里到处是 `if 是桥 else 是梁`，桥梁参数
（`bp_span` 等）也散落在界面层的 `session_state` 里。本模块把"声明"与
"展开"显式分成两段，让两种结构走同一节奏：

    params（唯一可编辑、可序列化）
        │  build()
        ▼
    model（展开产物，可随时丢弃重建）
        │  to_dat()
        ▼
    .dat（唯一求解契约）

设计约束（与项目既有铁律一致）
------------------------------
1. `params` 是唯一真源；界面只写它，绝不直接改展开后的模型。
2. `build()` 必须幂等、够快（毫秒级），允许每次 rerun 重建。
3. `validate()` 用中文报错，且**不抛异常**——界面直接展示即可。
4. `to_dat()` 是唯一对外契约，不把 nodes/elements 暴露给界面。
5. 能力（能否草算 / 能否互校）由 `capability()` 自述，不在界面里写死。
"""

from __future__ import annotations

import json
import math
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Literal

from artifact_lineage import (PROJECT_INPUT_UNITS, PROJECT_SCHEMA,
                              PROJECT_SCHEMA_VERSION, atomic_write_text,
                              canonical_json_bytes, sha256_bytes, sha256_text)
from model_spec import Load, ModelSpec, Section, Support
from stage_lifecycle import StageLifecycleError, parse_stage_lifecycle

Kind = Literal["beam", "arch", "truss", "beam_bridge",
               "cable_stayed", "suspension", "discrete", "beam7"]
Dimension = Literal["2d", "3d"]

#: (kind, dimension) -> 建造器键（DEFAULTS / FIELDS 的键）。
#: 桥型 kind 只有 6 种；维度是正交的第二维。建造器键比 kind 多几个维度变体：
#: grillage3d（梁桥三维梁格）、arch_3d（拱桥三维施工）、cable_stayed_2d /
#: suspension_2d（斜拉/悬索平面索面简化，档三落地）。
BUILDERS: dict[tuple[str, str], str] = {
    ("beam", "2d"): "beam",
    ("beam", "3d"): "ps_beam",
    ("arch", "2d"): "arch",
    ("arch", "3d"): "arch_3d",
    ("truss", "2d"): "truss",
    ("truss", "3d"): "truss_3d",
    ("beam_bridge", "2d"): "beam_bridge",
    ("beam_bridge", "3d"): "grillage3d",
    ("cable_stayed", "2d"): "cable_stayed_2d",
    ("cable_stayed", "3d"): "cable_stayed",
    ("suspension", "2d"): "suspension_2d",
    ("suspension", "3d"): "suspension",
    ("discrete", "3d"): "discrete",
    # 七自由度薄壁梁（BEAM7，翘曲 φ / 双力矩 B）：只有三维——第 7 自由度是
    # 绕杆轴的翘曲率，2D 平面模型里没有这个量。
    ("beam7", "3d"): "beam7",
}

#: (kind, dimension) -> 标称内核键。只给报告/能力自述用；真正求解走
#: `detect_kind(model)`（悬臂施工斜拉桥摘掉 cable_bridge 会落到 grillage3d）。
SOLVER_OF: dict[tuple[str, str], str] = {
    ("beam", "2d"): "2d",
    ("beam", "3d"): "grillage3d",
    ("arch", "2d"): "2d",
    ("arch", "3d"): "grillage3d",
    ("truss", "2d"): "2d",
    ("truss", "3d"): "grillage3d",
    ("beam_bridge", "2d"): "2d",
    ("beam_bridge", "3d"): "grillage3d",
    ("cable_stayed", "2d"): "2d",
    ("cable_stayed", "3d"): "cable_stayed",
    ("suspension", "2d"): "2d",
    ("suspension", "3d"): "suspension",
    ("discrete", "3d"): "discrete",
    ("beam7", "3d"): "grillage3d",
}

#: 旧 8 值 kind -> (新 kind, dimension)。向后兼容 `ModelDoc("grillage3d")` 这类调用。
_LEGACY_KIND: dict[str, tuple[str, str]] = {
    "grillage3d": ("beam_bridge", "3d"),
    "arch_3d": ("arch", "3d"),
}

KIND_LABELS: dict[str, str] = {
    "beam": "单梁",
    "arch": "拱桥",
    "truss": "桁架桥",
    "beam_bridge": "梁桥",
    "cable_stayed": "斜拉桥",
    "suspension": "悬索桥",
    "discrete": "离散机构",
    "beam7": "七自由度梁",
}

DIM_LABELS: dict[str, str] = {"2d": "二维", "3d": "三维"}

KIND_HINTS: dict[str, str] = {
    "单梁": "beam",
    "拱桥": "arch",
    "桁架桥": "truss",
    "梁桥": "beam_bridge",
    "三维梁格": "beam_bridge",
    "斜拉桥": "cable_stayed",
    "悬索桥": "suspension",
    "自锚式悬索桥": "suspension",
    "地锚式悬索桥": "suspension",
    "大跨拱桥": "arch",
    "拱桥施工": "arch",
    "拱肋吊装": "arch",
    "离散机构": "discrete",
    "弹簧阻尼机构": "discrete",
    "惯容减振": "discrete",
    "七自由度梁": "beam7",
    "薄壁梁": "beam7",
    "约束扭转": "beam7",
}

# 材料名 → (E, ρ)
MATERIALS: dict[str, tuple[float, float]] = {
    "钢材 Q345": (2.06e11, 7850.0),
    "混凝土 C50": (3.45e10, 2500.0),
}
MATERIAL_NAMES = list(MATERIALS)

# 多车道横向布载折减系数（JTG D60-2015 表 4.3.1-5）
_LANE_REDUCTION: dict[int, float] = {
    1: 1.00, 2: 1.00, 3: 0.78, 4: 0.67,
    5: 0.60, 6: 0.55, 7: 0.52, 8: 0.50,
}


def _parse_lane_ys_text(text: str) -> list[float]:
    """解析界面输入的车道中心 y 坐标（支持中英文逗号）。空串 = 未指定。"""
    cleaned = str(text or "").replace("，", ",").strip()
    if not cleaned:
        return []
    out: list[float] = []
    for k, tok in enumerate(cleaned.split(","), start=1):
        item = tok.strip()
        if not item:
            raise ValueError(f"车道中心 y 列表第 {k} 项为空")
        try:
            val = float(item)
        except ValueError as exc:
            raise ValueError(f"车道中心 y 第 {k} 项不是数值：{item!r}") from exc
        if not math.isfinite(val):
            raise ValueError(f"车道中心 y 第 {k} 项必须为有限数")
        out.append(val)
    return out


def _parse_lane_impacts_text(text: str) -> list[float]:
    """解析显式车道冲击放大倍数（1+μ，支持中英文逗号）；空串 = 未指定。"""
    cleaned = str(text or "").replace("，", ",").strip()
    if not cleaned:
        return []
    out: list[float] = []
    for k, tok in enumerate(cleaned.split(","), start=1):
        item = tok.strip()
        if not item:
            raise ValueError(f"车道冲击系数列表第 {k} 项为空")
        try:
            val = float(item)
        except ValueError as exc:
            raise ValueError(
                f"车道冲击系数第 {k} 项不是数值：{item!r}") from exc
        if not math.isfinite(val):
            raise ValueError(f"车道冲击系数第 {k} 项必须为有限数")
        out.append(val)
    return out


def _parse_stage_times_text(text: str) -> list[float]:
    """解析施工阶段 TIME 列表（支持中英文逗号）；空串 = 未指定。"""
    cleaned = str(text or "").replace("，", ",").strip()
    if not cleaned:
        return []
    out: list[float] = []
    for k, tok in enumerate(cleaned.split(","), start=1):
        item = tok.strip()
        if not item:
            raise ValueError(f"施工阶段 TIME 第 {k} 项为空")
        try:
            val = float(item)
        except ValueError as exc:
            raise ValueError(f"施工阶段 TIME 第 {k} 项不是数值：{item!r}") from exc
        if not math.isfinite(val):
            raise ValueError(f"施工阶段 TIME 第 {k} 项必须为有限数")
        out.append(val)
    return out

SHAPE_LABELS = {
    "rectangular": "矩形",
    "i_beam": "工字形",
    "box": "箱形",
    "circular": "圆形",
}


# ---------------------------------------------------------------- 参数默认值

# 程序口径，不是规范条文：主跨达到这个值的悬臂斜拉改走非线性施工阶段。
# 短于它的仍走线性；句子里写「线性施工」可以强制保持线性。
CABLE_STAYED_LARGE_SPAN_M = 400.0

DEFAULTS: dict[str, dict[str, Any]] = {
    "ps_beam": {
        "length": 10.0,
        "n_seg": 2,
        "P_kN": 1000.0,
        "e": 0.0,
        "s": -0.3,
        "loss": 1.0,
        "E": 2.0e11,
        "A": 0.01,
        "I": 0.01,
        "creep_phi": 0.0,
        "creep_chi": 0.8,
        "shrinkage_ecs": 0.0,
        "support": "simple",
        "Ap_mm2": 0.0,
        "Ep_GPa": 195.0,
        "fpk_MPa": 1860.0,
        # 空 = 用上面的 loss（总损失比）。非空 = 一组 JTG 3362-2018 §6.2
        # 分项损失参数，写成 JSON 对象，见 PrestressLoss3D。
        "loss_json": "",
        "lane_q_kNpm": 0.0,
        "lane_code": "",
        "lane_impact": 1.0,
    },
    # 七自由度薄壁梁（BEAM7）：约束扭转悬臂 / 竖向纯弯，φ 与双力矩 B 的算例。
    # 只有三维：第 7 自由度是翘曲率，平面模型里没有这个量。
    "beam7": {
        "length": 5.0,
        "n_seg": 50,
        "support": "cantilever",     # cantilever / simple
        "case": "torsion",           # torsion / bending
        # 双轴对称工字形（开口薄壁，约束扭转效应明显）：
        # 翼缘 b×tf、腹板高 (h-2tf)×tw。IW 由建造器按 tf·b³·h₀²/24 算，
        # 填非 0 就覆盖（便于与闭式/试验值对齐）。
        "b": 0.30, "h": 0.50, "tf": 0.02, "tw": 0.012,
        "E": 2.06e11, "G": 7.9e10,
        "IW": 0.0,
        "torque": 100.0,             # kN·m，作用在自由端（绕杆轴）
    },
    "beam": {
        "name": "未命名模型",
        "length": 30.0,
        "n_spans": 1,
        "shape": "rectangular",
        "h": 1.2,
        "b": 0.6,
        "tw": None,
        "tf": None,
        "material": "钢材 Q345",
        "supports": None,          # None = 按跨度/跨数自动生成支座
        "loads": [
            {"type": "udl", "value": 20.0, "start": None, "end": None, "position": None}
        ],
        "target_len": 0.5,
        "self_weight": False,
    },
    "arch": {
        "span": 100.0, "rise": 20.0, "n_hanger": 9,
        "udl": 20.0, "point": 0.0, "hanger_kind": "TRUSS",
        "material": "钢材 Q345", "self_weight": True,
    },
    "truss": {
        "span": 60.0, "n_panel": 8, "depth": 6.0, "node_load": 100.0,
        "material": "钢材 Q345", "self_weight": True,
    },
    # 三维空间桁架桥：两片竖向 Warren 桁架 + 上下弦横向联系（横联 + 对角撑）。
    # 纯 TRUSS 单元，cable_bridge=None，detect_kind 落到 grillage3d 线性阶段内核。
    "truss_3d": {
        "span": 60.0, "n_panel": 8, "depth": 6.0, "width": 10.0,
        "A_chord": 20000.0, "A_diag": 12000.0, "A_lat": 10000.0,   # mm²
        "q_deck": 100.0,                     # 桥面均布恒载 (kN/m，含自重)
        "material": "钢材 Q345",
        # 同 arch_3d：lane 不进 DEFAULTS，默认 .dat 哈希逐位不变。
    },
    "beam_bridge": {
        "span": 40.0, "n_spans": 1, "udl": 20.0, "point": 0.0,
        "h": 2.0, "b": 8.0, "shape": "box",
        "material": "钢材 Q345", "self_weight": True,
        # 档二：2D 施工阶段 + 车道活载（走 solve_2d 链，进 example_stage/example_influence）
        "staged": False,          # 逐跨施工（每跨一个阶段 + 二期铺装阶段）
        "q2_kN": 0.0,             # 二期铺装 (kN/m)，staged 时合拢后全桥施加
        # 逐跨张拉：0 = 不写 *STAGE_PRESTRESS，既有 .dat 逐位不变。
        # loss 是总损失系数（不是 JTG 3362 分项损失），1.0 = 不扣损失。
        "stage_tension_kN": 0.0,
        "stage_tension_e": 0.0,
        "stage_tension_F": 0.0,
        # opt-in 归一化曲线线形 JSON（与 3D 同格式，e/sag 向上为正）；默认空零污染。
        "stage_tension_profile_json": "",
        "stage_tension_loss": 1.0,
        # 信息性 PSC 参数（不写 .dat）：单束面积 mm² / 弹模 GPa / fpk MPa。
        "stage_tension_Ap_mm2": 0.0,
        "stage_tension_Ep_GPa": 195.0,
        "stage_tension_fpk_MPa": 1860.0,
        # 阶段束放张/重新激活 JSON（默认空=不启用，.dat 零污染）：
        # [{"stage":4,"release":[[1,1]]},{"stage":5,"reactivate":[[1,1]]}]
        "stage_lifecycle_json": "",
        # 2D 阶段龄期徐变/收缩：最终读数龄期 d；默认 0 零污染。
        "creep_t_end": 0.0,
        "lane": False,            # JTG D60 车道活载 + 影响线最不利布载包络
    },
    # ---- 三维：参数名沿用建造器（sp1/sp2 而不是 span/n_spans）----
    # 梁格是"三跨连续箱梁"专用建造器：三跨不对称就没有意义，
    # 硬套 span+n_spans 会造出它表达不了的模型。
    "grillage3d": {
        "sp1": 30.0, "sp2": 50.0,          # 边跨 / 中跨 (m)
        "B": 12.0, "h": 2.5, "tf": 0.28, "tw": 0.45,
        "q": 100.0,                         # 全宽桥面均布 (kN/m，含自重)
        "panel": 2.5,                       # 横梁间距 / 纵向离散 (m)
        "n_lines": 3,                       # 纵梁线条数（奇数，含中梁线）
        "staged": True,                     # 逐跨浇筑三阶段
        "lane": True,                       # JTG D60 车道活载 + 影响线
        # 逐跨张拉（3D *STAGE PRESTRESS=）：默认 0 完全不写段、.dat 逐位不变。
        "stage_tension_kN": 0.0,            # 全宽张拉力 kN/跨，按纵梁线均分
        "stage_tension_e": 0.0,             # 端部偏心 m，形心上方为正
        "stage_tension_loss": 1.0,          # 总损失系数（非规范分项损失）
        "stage_tension_s": 0.0,             # 曲线筋矢高 m，0 = 直线筋
        # opt-in 归一化曲线线形 JSON（PARABOLIC / POLYLINE）；默认空零污染。
        "stage_tension_profile_json": "",
        # 信息性 PSC 参数：单束面积 / 弹模 / 抗拉强度标准值，不写 .dat。
        "stage_tension_Ap_mm2": 0.0,
        "stage_tension_Ep_GPa": 195.0,
        "stage_tension_fpk_MPa": 1860.0,
        # 空 = 用 stage_tension_loss。非空 = PrestressLoss3D JSON（*PRESTRESS_LOSS
        # + LOSSREF=1，JTG 3362 §6.2 分项损失）；与总损失系数互斥。
        "stage_loss_json": "",
        # 三阶段 TIME（d，逗号分隔，例 "7,30,100"）；默认空不写，零污染。
        # STAGEEVOL=1 必须显式给出且 >0、不倒退。
        "stage_time_days": "",
        # 3D 静力徐变/收缩与阶段龄期曲线（默认全 0 零污染）。
        "creep_phi": 0.0,
        "creep_chi": 0.8,
        "shrinkage_ecs": 0.0,
        # 阶段束放张/重新激活 JSON（默认空=不启用，.dat 零污染）。
        "stage_lifecycle_json": "",
        # 三维梁端释放 JSON（默认空=不启用，.dat 零污染）；仅 grillage3d 入口。
        "releases_json": "",
    },
    "cable_stayed": {
        "Lm": 200.0, "Ls": 80.0, "Ht": 60.0,
        "n": 12,                            # 每塔每侧索数
        "h": 2.5, "B": 12.0,
        "q": 100.0,                         # 桥面恒载 (kN/m，= 一期 + 二期)
        "q2_deck": 0.0,                     # 二期恒载 (kN/m，铺装+护栏)；0 = 二期为 0
        "A": 6000.0,                        # 单索面积 (mm²)
        "method": "DECK",                   # DECK | RIGID | MINENERGY
        "fpu": 1860.0,                       # 索破断强度 (MPa)
        "tower_b": 3.0, "tower_h": 4.5,
        "panel": 8.0,
        "staged": False,                    # 生成悬臂施工 + 张拉阶段序列
        "retune": True,                     # 合拢后二次调索到成桥目标
        # 悬臂施工默认仍走线性阶段。主跨达到 CABLE_STAYED_LARGE_SPAN_M 时自动改非线性。
        "nonlinear_stages": False,
    },
    # 2D 平面斜拉桥：与三维共用同一套工程参数（Lm/Ls/Ht/n/q/A），主梁降成一条
    # 平面梁线、扇形索面压进 x-y 平面。塔梁固结体系，无 method/fpu/retune（三维
    # 定索力/破断强度/二次调索在 2D 简化里不单列）。
    "cable_stayed_2d": {
        "Lm": 200.0, "Ls": 80.0, "Ht": 60.0,
        "n": 12,                            # 每塔每侧索数
        "h": 2.5, "B": 12.0,                # 主梁钢箱
        "tf": 0.28, "tw": 0.45,             # 翼缘/腹板厚 (m)
        "q": 100.0,                         # 桥面恒载 (kN/m，= 一期 + 二期)
        "q2_deck": 0.0,                     # 二期恒载 (kN/m)；0 = 二期为 0
        "A": 6000.0,                        # 单索面积 (mm²)
        "tower_b": 3.0, "tower_h": 4.5,
        "tower_below": 8.0,                 # 塔基在桥面以下 (m)
        "anchor_low": 0.55,                 # 最低索锚点高度系数（塔高 × 此值）
        "staged": False,                    # 悬臂施工 + 张拉阶段序列
        "lane": False,                      # JTG D60 车道活载（2D 索承活载待验）
    },
    # 悬索桥的默认值刻意让边跨自动：Ls=0 时由建造器按体系定
    # 边跨（自锚式取"锚点主缆水平"的平衡边跨，地锚式取 1/3 主跨）。这不是
    # 偷懒——自锚式的边跨被 V=0 约束死，随手填一个数就会把梁端拔起来。
    "suspension": {
        "system": "EARTH",                  # EARTH 地锚式 | SELF 自锚式
        "Lm": 300.0, "Ls": 0.0,             # 0 = 自动
        "sag": 10.0,                        # 矢跨比分母（1/10）
        "clear": 5.0,                       # 跨中主缆至桥面净空 (m)
        "h": 3.0, "B": 12.0, "tf": 0.028, "tw": 0.020,
        "q": 100.0,                         # 桥面恒载 (kN/m，= 一期 + 二期)
        "q2_deck": 0.0,                     # 二期恒载 (kN/m，铺装+护栏)；0 = 二期为 0
        "A": 60000.0,                       # 单根主缆面积 (mm²)
        "Ah": 3000.0,                       # 单根吊索面积 (mm²)
        "panel": 10.0,                      # 吊索间距 (m)
        "tower_b": 3.0, "tower_h": 4.0,
        "tp": 6,                            # 每塔分段数
        "sh": True,                         # 边跨是否挂吊索
        "fpu": 1770.0,                      # 主缆破断强度 (MPa)
        "erection": False,                  # 是否生成施工阶段模拟（空缆→吊装→合拢→铺装）
        "erection_panels": 2,               # 每次对称吊装的吊点对数
        "lane_count": 3,                    # 横向设计车道数
        "lane_reduction": 0.78,             # 多车道横向折减系数（JTG D60 表 4.3.1-5）
        # ---- 斜拉-悬索协作（opt-in，仅 combo_kind=STAY_SUSP 时生效）----
        # 缺省只多几个参数键，不改变悬索默认 .dat；§3.7 定性词全部参数化。
        "susp_fraction": 0.5,               # 主跨悬索段占比（居中）
        "side_stay_ratio": 0.5,             # 边跨斜拉段 / 主跨单侧斜拉段
        "tower_height_ratio": 0.0,          # 塔高/主跨；0=沿用悬索自动塔高
        "plane_count": 1,                   # 1=单索面（与内核冻结算例一致）
        "coop_boundary_node": 0,            # 0=自动取最远主跨斜拉锚点
        "stay_per_side": 1,                 # 每塔每侧斜拉索根数
        "stay_tension_main": 2000.0,        # 主跨侧目标索力 (kN)
        "stay_tension_side": 3000.0,        # 边跨侧目标索力 (kN)
    },
    # 2D 平面悬索桥：与三维共用工程参数（system/Lm/Ls/sag/clear/q/A/Ah），主缆按
    # 抛物线初值、恒载水平力 H=qL²/8f 以 ISTRN 预张。2D 只做成桥态一次静力，无
    # 施工阶段（erection）/车道数（lane_count）/二期拆分（q2_deck）。
    "suspension_2d": {
        "system": "EARTH",                  # EARTH 地锚式 | SELF 自锚式
        "Lm": 300.0, "Ls": 0.0,             # 0 = 自动（自锚取平衡边跨，地锚取 1/3 主跨）
        "sag": 10.0,                        # 矢跨比分母（1/10）
        "clear": 5.0,                       # 跨中主缆至桥面净空 (m)
        "panel": 10.0,                      # 吊索间距 (m)
        "sh": True,                         # 边跨是否挂吊索
        "h": 3.0, "B": 12.0,                # 加劲梁钢箱
        "tf": 0.028, "tw": 0.020,           # 翼缘/腹板厚 (m)
        "tower_b": 3.0, "tower_h": 4.0,
        "tp": 6,                            # 每塔分段数
        "q": 100.0,                         # 桥面恒载 (kN/m)
        "A": 60000.0,                       # 单根主缆面积 (mm²)
        "Ah": 3000.0,                       # 单根吊索面积 (mm²)
        "lane": False,                      # JTG D60 车道活载（2D 索承活载待验）
    },
    # 大跨钢箱拱桥（拱肋分段吊装 + 斜拉扣索辅助 + 合拢 + 吊杆主梁 + 铺装）。
    # 走 3D 线性阶段内核（cable_bridge=None），与 grillage3d 同一求解链。
    "arch_3d": {
        "span": 500.0, "rise": 100.0,       # 主跨 / 矢高 (m)，矢跨比 1/5
        "n_seg_half": 8,                    # 半跨拱肋吊装段数（全跨 2·n_seg_half 段）
        "arch_h": 7.0, "arch_b": 5.0,       # 拱肋钢箱截面 (m)
        "arch_tf": 0.05, "arch_tw": 0.045,  # 拱肋翼缘/腹板厚 (m)
        "deck_h": 3.2, "deck_b": 24.0,      # 主梁钢箱截面 (m)
        "deck_tf": 0.03, "deck_tw": 0.022,  # 主梁翼缘/腹板厚 (m)
        "hanger_area_mm2": 30000.0,         # 单根吊杆面积 (mm²，刚性吊杆)
        "cable_area_mm2": 8000.0,           # 单根临时扣索面积 (mm²)
        "cable_fpu": 1860.0,                # 扣索破断强度 (MPa)
        "q_deck": 200.0,                    # 一期恒载 (kN/m，主梁+桥面系)
        "q2_deck": 60.0,                    # 二期恒载 (kN/m，铺装+护栏)
        # 车道活载不进 DEFAULTS：ModelDoc 直接构造的默认 .dat 哈希必须逐位不变。
        # from_text 自然语言入口默认开启 lane=True（见 from_text 三维分支），
        # 建造器 lane_code 仍默认空，只有显式传 JTG_D60 才写 *LANE_3D。
    },
    # 离散机构（集中参数减振/惯容/变速机构，走 3D readModel3D + inerter_td_probe）。
    # 与桥型建造器不同：它没有"几何展开"，参数即机构声明，由 discrete_nl.py 构建
    # DiscreteModel；默认值即单自由度接地振子（质量 + 弹簧）。
    "discrete": {
        "m": 1000.0,        # 主质量 (kg)
        "k": 1.0e5,         # 弹簧刚度 (N/m)
        "c": 0.0,           # 阻尼系数 (N·s/m)，0 = 无阻尼器
        "b": 0.0,           # 惯容系数 (kg)，0 = 无惯容器
        "alpha": None,      # CE 变速比（u2 = alpha·u1），None = 无变速器
        "m2": 50.0,         # 辅助质量 (kg)，仅 alpha 非 None 时使用
        "k2": 0.0,          # 辅助质量接地弹簧 (N/m)，0 = 无辅助接地支路
        "c2": 0.0,          # 辅助质量接地阻尼 (N·s/m)，0 = 无辅助接地支路
        "k_var": 0.0,       # 变速弹簧刚度 (N/m)，经独立 CE 变速接主质量，0 = 无
        "c_var": 0.0,       # 变速阻尼系数 (N·s/m)，经独立 CE 变速接主质量，0 = 无
        "var_points": [],   # 位移相关变速比折线 [(|u| m, ratio), ...]（CE1 辅助质量）
        "var_points_k": [],  # 变速弹簧的位移相关变速比折线（CE2）
        "var_points_c": [],  # 变速阻尼的位移相关变速比折线（CE3）
        "dof": 1,           # 主方向自由度 1~6（1=UX, 2=UY, 3=UZ）
        "F": 0.0,           # 简谐激励幅值 (N)，0 = 无激励
        "freq": 0.0,        # 激励频率 (Hz)，0 = 无简谐
        "dt": 0.02,         # 时程步长 (s)
        "tend": 2.4,        # 时程总长 (s)
        "cycles": 1,        # 完整正弦周期数（freq=0 时用）
    },
}

# ---------------------------------------------------------------- 字段元数据
# 界面按这张表自动渲染参数控件，不再为每种模型写一套控件代码。
# type: float / int / choice / bool；when(params) 为 False 时该控件不显示。

Field = dict[str, Any]
FIELDS: dict[str, list[list[Field]]] = {
    "ps_beam": [
        [
            {"key": "length", "label": "跨度 (m)", "type": "float",
             "min": 5.0, "max": 80.0, "step": 1.0},
            {"key": "support", "label": "支承", "type": "choice",
             "choices": ["simple", "cantilever"],
             "fmt": {"simple": "简支", "cantilever": "悬臂"}},
            {"key": "P_kN", "label": "张拉力 (kN)", "type": "float",
             "min": 100.0, "max": 20000.0, "step": 50.0},
            {"key": "s", "label": "矢高 (m，下缘为负)", "type": "float",
             "min": -2.0, "max": 2.0, "step": 0.05},
            {"key": "e", "label": "端部偏心 (m，下缘为负)", "type": "float",
             "min": -1.5, "max": 1.5, "step": 0.05},
            {"key": "Ap_mm2", "label": "钢束面积 (mm²，0 不校核)", "type": "float",
             "min": 0.0, "max": 20000.0, "step": 10.0},
        ],
        [
            {"key": "loss", "label": "有效系数", "type": "float",
             "min": 0.5, "max": 1.0, "step": 0.01},
            {"key": "n_seg", "label": "梁段数", "type": "int",
             "min": 2, "max": 8, "step": 1},
            {"key": "creep_phi", "label": "徐变系数 φ", "type": "float",
             "min": 0.0, "max": 5.0, "step": 0.1},
            {"key": "shrinkage_ecs", "label": "收缩应变", "type": "float",
             "min": 0.0, "max": 0.002, "step": 0.00005},
            {"key": "lane_q_kNpm", "label": "车道均布 (kN/m，向下)", "type": "float",
             "min": 0.0, "max": 50.0, "step": 0.5},
        ],
        # 材料 / 截面 / 规范参数原先只在 DEFAULTS 里，界面完全改不了（只能靠
        # 自然语言解析写 params 或直接改 JSON）。补成控件后默认值不变，
        # 既有 .dat 逐位不变；E 这类大数用小数量级参数专用的显示格式。
        [
            {"key": "E", "label": "弹性模量 E (Pa)", "type": "float",
             "min": 1.0e10, "max": 4.0e11, "step": 1.0e9, "format": "%.6g"},
            {"key": "A", "label": "截面面积 A (m²)", "type": "float",
             "min": 1.0e-4, "max": 2.0, "step": 0.001, "format": "%.6g"},
            {"key": "I", "label": "截面惯矩 I (m⁴)", "type": "float",
             "min": 1.0e-6, "max": 2.0, "step": 0.001, "format": "%.6g"},
        ],
        [
            {"key": "fpk_MPa", "label": "钢束 fpk (MPa)", "type": "float",
             "min": 1000.0, "max": 2200.0, "step": 10.0},
            {"key": "Ep_GPa", "label": "钢束 Ep (GPa，信息性)", "type": "float",
             "min": 50.0, "max": 300.0, "step": 5.0,
             "help": "仅用于 PSC 辅助表伸长量粗估；不写 .dat。"},
            {"key": "creep_chi", "label": "徐变老化系数 χ", "type": "float",
             "min": 0.0, "max": 2.0, "step": 0.05},
            {"key": "lane_impact", "label": "车道冲击系数 1+μ", "type": "float",
             "min": 1.0, "max": 2.0, "step": 0.05},
        ],
        [
            {"key": "loss_json", "label": "分项损失参数 JSON（留空 = 用上面的有效系数）",
             "type": "text", "default": "",
             "help": "JTG 3362-2018 §6.2 的 σl1~σl6 参数，键名见使用说明；"
                     "填了就把「有效系数」留在 1.0，两者互斥。"},
        ],
    ],
    "beam": [
        [
            {"key": "length", "label": "跨度 L (m)", "type": "float",
             "min": 1.0, "max": 300.0, "step": 0.5},
            {"key": "n_spans", "label": "跨数", "type": "int",
             "min": 1, "max": 6, "step": 1},
            {"key": "shape", "label": "截面形式", "type": "choice",
             "choices": list(SHAPE_LABELS), "fmt": SHAPE_LABELS},
            {"key": "material", "label": "材料", "type": "choice",
             "choices": MATERIAL_NAMES},
        ],
        [
            {"key": "h", "label": "高度 h (m)", "type": "float",
             "min": 0.05, "max": 10.0, "step": 0.05},
            {"key": "b", "label": "宽度 b (m)", "type": "float",
             "min": 0.05, "max": 20.0, "step": 0.05,
             "when": lambda p: p.get("shape") != "circular"},
            {"key": "tw", "label": "腹板厚 tw (m)", "type": "float",
             "min": 0.005, "max": 0.5, "step": 0.005, "default": 0.02,
             "when": lambda p: p.get("shape") in ("i_beam", "box")},
            {"key": "tf", "label": "翼缘厚 tf (m)", "type": "float",
             "min": 0.005, "max": 0.5, "step": 0.005, "default": 0.015,
             "when": lambda p: p.get("shape") in ("i_beam", "box")},
        ],
        [
            {"key": "target_len", "label": "单元目标长度 (m)", "type": "float",
             "min": 0.05, "max": 5.0, "step": 0.1},
            {"key": "self_weight", "label": "计入自重", "type": "bool"},
        ],
    ],
    "arch": [
        [
            {"key": "span", "label": "跨度 (m)", "type": "float",
             "min": 5.0, "max": 500.0, "step": 5.0},
            {"key": "rise", "label": "矢高 (m)", "type": "float",
             "min": 2.0, "max": 100.0, "step": 1.0},
            {"key": "n_hanger", "label": "吊杆对数", "type": "int",
             "min": 3, "max": 25, "step": 2},
            {"key": "udl", "label": "桥面均布荷载 (kN/m)", "type": "float",
             "min": 0.0, "max": 200.0, "step": 5.0},
        ],
        [
            {"key": "point", "label": "跨中集中力 (kN)", "type": "float",
             "min": 0.0, "max": 5000.0, "step": 50.0},
            {"key": "hanger_kind", "label": "吊杆单元类型", "type": "choice",
             "choices": ["TRUSS", "CABLE"],
             "fmt": {"TRUSS": "TRUSS 可拉可压", "CABLE": "CABLE 只受拉"}},
            {"key": "material", "label": "材料", "type": "choice",
             "choices": MATERIAL_NAMES},
            {"key": "self_weight", "label": "计入自重", "type": "bool"},
        ],
    ],
    "truss": [
        [
            {"key": "span", "label": "跨度 (m)", "type": "float",
             "min": 5.0, "max": 300.0, "step": 5.0},
            {"key": "n_panel", "label": "节间数", "type": "int",
             "min": 2, "max": 24, "step": 1},
            {"key": "depth", "label": "桁高 (m)", "type": "float",
             "min": 1.0, "max": 30.0, "step": 0.5},
            {"key": "node_load", "label": "每个下弦节点荷载 (kN)", "type": "float",
             "min": 0.0, "max": 2000.0, "step": 10.0},
        ],
        [
            {"key": "material", "label": "材料", "type": "choice",
             "choices": MATERIAL_NAMES},
            {"key": "self_weight", "label": "计入自重", "type": "bool"},
        ],
    ],
    "truss_3d": [
        [
            {"key": "span", "label": "跨度 (m)", "type": "float",
             "min": 10.0, "max": 300.0, "step": 5.0},
            {"key": "n_panel", "label": "节间数", "type": "int",
             "min": 2, "max": 24, "step": 1},
            {"key": "depth", "label": "桁高 (m)", "type": "float",
             "min": 1.0, "max": 30.0, "step": 0.5},
            {"key": "width", "label": "桥宽 / 桁架间距 (m)", "type": "float",
             "min": 4.0, "max": 40.0, "step": 1.0},
        ],
        [
            {"key": "A_chord", "label": "弦杆面积 (mm²)", "type": "float",
             "min": 1000.0, "max": 100000.0, "step": 1000.0},
            {"key": "A_diag", "label": "腹杆面积 (mm²)", "type": "float",
             "min": 500.0, "max": 50000.0, "step": 500.0},
            {"key": "A_lat", "label": "横向联系面积 (mm²)", "type": "float",
             "min": 500.0, "max": 50000.0, "step": 500.0},
            {"key": "q_deck", "label": "桥面均布恒载 (kN/m)", "type": "float",
             "min": 0.0, "max": 500.0, "step": 10.0},
        ],
        [
            {"key": "material", "label": "材料", "type": "choice",
             "choices": MATERIAL_NAMES},
            {"key": "lane", "label": "JTG D60 车道活载", "type": "bool",
             "default": False},
        ],
    ],
    "beam_bridge": [
        [
            {"key": "span", "label": "跨度 (m)", "type": "float",
             "min": 5.0, "max": 500.0, "step": 5.0},
            {"key": "n_spans", "label": "跨数", "type": "int",
             "min": 1, "max": 6, "step": 1},
            {"key": "udl", "label": "桥面均布荷载 (kN/m)", "type": "float",
             "min": 0.0, "max": 200.0, "step": 5.0},
            {"key": "point", "label": "跨中集中力 (kN)", "type": "float",
             "min": 0.0, "max": 5000.0, "step": 50.0},
        ],
        [
            {"key": "h", "label": "梁高 h (m)", "type": "float",
             "min": 0.2, "max": 10.0, "step": 0.1},
            {"key": "b", "label": "桥宽 b (m)", "type": "float",
             "min": 0.5, "max": 40.0, "step": 0.5},
            {"key": "shape", "label": "截面形式", "type": "choice",
             "choices": ["box", "i_beam", "rectangular"], "fmt": SHAPE_LABELS},
            {"key": "material", "label": "材料", "type": "choice",
             "choices": MATERIAL_NAMES},
        ],
        [
            {"key": "self_weight", "label": "计入自重", "type": "bool"},
            {"key": "staged", "label": "逐跨施工", "type": "bool"},
            {"key": "lane", "label": "JTG D60 车道活载", "type": "bool"},
            {"key": "q2_kN", "label": "二期铺装 (kN/m)", "type": "float",
             "min": 0.0, "max": 100.0, "step": 5.0,
             "when": lambda p: p.get("staged")},
        ],
        # 逐跨张拉：每跨阶段写一条 *STAGE_PRESTRESS（等效荷载法）。
        # 只在开了逐跨施工时显示，默认 0 不写段、不改任何既有 .dat。
        [
            {"key": "stage_tension_kN", "label": "逐跨张拉力 (kN/跨)", "type": "float",
             "min": 0.0, "max": 50000.0, "step": 500.0,
             "when": lambda p: p.get("staged")},
            {"key": "stage_tension_e", "label": "钢束偏心 e (m，向下为正)", "type": "float",
             "min": -5.0, "max": 5.0, "step": 0.05,
             "when": lambda p: p.get("staged")},
            {"key": "stage_tension_F",
             "label": "曲线束下垂 F (m，向下为正)", "type": "float",
             "min": -2.0, "max": 2.0, "step": 0.05,
             "when": lambda p: p.get("staged"),
             "help": "0=直线筋；非 0 时写入 *STAGE_PRESTRESS F=，"
                     "按内核等效荷载法产生曲线束竖向作用，不改变默认 .dat。"},
            {"key": "stage_tension_profile_json",
             "label": "曲线钢束线形 JSON（留空 = 用 e/F 标量）",
             "type": "text", "default": "",
             "when": lambda p: p.get("staged"),
             "help": "与 3D 同格式：归一化 s∈[0,1] 的 PARABOLIC(e0/e1/sag) "
                     "或 POLYLINE(points:[{s,e}])；e/sag 相对梁形心向上为正。"
                     "每跨按梁节点采样为 *STAGE_PRESTRESS PROFILE=（内核向下为正，"
                     "程序统一换算符号）；与标量 e/F 互斥，留空不写 PROFILE=。"},
            {"key": "stage_tension_loss", "label": "总损失系数 loss", "type": "float",
             "min": 0.1, "max": 1.0, "step": 0.05,
             "when": lambda p: p.get("staged")},
        ],
        [
            {"key": "stage_tension_Ap_mm2",
             "label": "单束面积 Ap (mm²，信息性)",
             "type": "float", "min": 0.0, "max": 10000.0, "step": 50.0,
             "when": lambda p: p.get("staged"),
             "help": "每跨阶段束面积，只供 2D 阶段 PSC 应力/伸长量辅助表；"
                     "不写 .dat；0=未给面积。"},
            {"key": "stage_tension_Ep_GPa",
             "label": "钢束 Ep (GPa，信息性)",
             "type": "float", "min": 50.0, "max": 300.0, "step": 5.0,
             "when": lambda p: p.get("staged")},
            {"key": "stage_tension_fpk_MPa",
             "label": "钢束 fpk (MPa，信息性)",
             "type": "float", "min": 1000.0, "max": 2200.0, "step": 10.0,
             "when": lambda p: p.get("staged"),
             "help": "仅在给出 Ap 后参与 0.75fpk 上限比较；不写 .dat。"},
        ],
        [
            {"key": "stage_lifecycle_json",
             "label": "阶段束放张/激活 JSON（留空=不启用）",
             "type": "text", "default": "",
             "when": lambda p: (p.get("staged")
                                and float(p.get("stage_tension_kN") or 0.0) > 0.0),
             "help": "JSON 数组，例 [{\"stage\":4,\"release\":[[1,1],[2,1]],"
                     "\"time\":150},{\"stage\":5,\"reactivate\":[[1,1]],"
                     "\"time\":200}]；stage 是执行阶段，refs 是 [张拉阶段,束号]，"
                     "time 可给追加阶段或原 TIME=0 阶段设置龄期。需逐跨施工且张拉力>0；"
                     "留空不写 PRESTRESS_OFF/ON。可与曲线钢束线形、STAGEEVOL=1 同用，"
                     "STAGEEVOL 时全部阶段须 TIME>0 且不倒退。"},
        ],
        [
            {"key": "age_creep_json",
             "label": "阶段龄期徐变/收缩 JSON（留空=不启用）",
             "type": "text", "default": "",
             "help": "严格 JSON。解析曲线：{\"mode\":\"PHI0\",\"creep_phi0\":2.0,"
                     "\"creep_t0\":7,\"creep_beta_h\":700,\"creep_power\":0.3}；"
                     "JTG 曲线：{\"mode\":\"JTG\",\"creep_rh\":55,\"creep_h\":200,"
                     "\"creep_fcm\":40,\"creep_t0\":7,\"shrinkage_ts\":7}。"
                     "启用时必须填最终读数龄期 creep_t_end > t0；非逐跨施工自动生成"
                     "加载/读数两阶段，逐跨施工自动补齐阶段 TIME 并追加最终读数阶段；"
                     "留空不写 *CREEP_MODEL，既有 .dat 逐位不变。"},
            {"key": "creep_t_end",
             "label": "最终读数龄期 t_end (d，仅龄期曲线需要)",
             "type": "float", "min": 0.0, "max": 100000.0, "step": 1.0,
             "help": "填了 age_creep_json 时必须 > JSON 中的 t0；留 0 表示不启用读数阶段。"},
        ],
        [
            {"key": "stage_unloads_json",
             "label": "阶段卸荷 JSON（留空=不启用）",
             "type": "text", "default": "",
             "when": lambda p: (bool(p.get("staged"))
                                or bool(str(p.get("age_creep_json") or "").strip())),
             "help": "严格 JSON 数组，例 [{\"stage\":2,\"elems\":[3,4]}] 或 "
                     "[{\"stage\":2,\"node\":5,\"dofs\":\"2\"}]。stage 是执行卸荷的"
                     "施工阶段号（需已存在且至少两个阶段）；elems 与 node/dofs 二选一，"
                     "dofs 仅 1~3。卸除此前累计的阶段荷载，同阶段随后的新荷载仍生效；"
                     "留空不写 *STAGE_UNLOAD，既有 .dat 逐位不变。"},
        ],
    ],
    "grillage3d": [
        [
            {"key": "sp1", "label": "边跨 (m)", "type": "float",
             "min": 10.0, "max": 60.0, "step": 5.0},
            {"key": "sp2", "label": "中跨 (m)", "type": "float",
             "min": 20.0, "max": 120.0, "step": 5.0},
            {"key": "B", "label": "箱宽 B (m)", "type": "float",
             "min": 6.0, "max": 20.0, "step": 0.5},
            {"key": "h", "label": "梁高 h (m)", "type": "float",
             "min": 1.2, "max": 5.0, "step": 0.1},
        ],
        [
            {"key": "tf", "label": "顶/底板厚 (m)", "type": "float",
             "min": 0.15, "max": 0.6, "step": 0.01},
            {"key": "tw", "label": "腹板厚 (m)", "type": "float",
             "min": 0.2, "max": 0.8, "step": 0.05},
            {"key": "q", "label": "桥面均布 q (kN/m)", "type": "float",
             "min": 20.0, "max": 500.0, "step": 10.0},
            {"key": "panel", "label": "纵向离散 / 横梁间距 (m)", "type": "float",
             "min": 1.0, "max": 5.0, "step": 0.5},
        ],
        [
            {"key": "n_lines", "label": "纵梁线条数（奇数）", "type": "int",
             "min": 3, "max": 9, "step": 2},
            {"key": "staged", "label": "逐跨施工（3 阶段）", "type": "bool"},
            {"key": "lane", "label": "JTG D60 车道活载", "type": "bool"},
            {"key": "lane_ys", "label": "显式车道中心 y (m，逗号分隔)",
             "type": "text", "default": "", "when": lambda p: p.get("lane", True),
             "help": "例：-4.5,-1.5,1.5,4.5。每条车道必须落在已有纵梁节点线上，"
                     "程序不做梁间插值或横向分布近似；留空=原中梁单车道。"},
        ],
        [
            {"key": "lane_impacts",
             "label": "显式车道冲击系数 1+μ (逗号分隔)",
             "type": "text", "default": "",
             "when": lambda p: p.get("lane", True),
             "help": "与车道一一对应的 1+μ（如 1.25 或 1.25,1.25）；留空 = "
                     "各车道按成桥模态基频自动求冲击（三维释放模型亦支持）；"
                     "显式写 1.0 同样表示自动冲击，非 1 值按手动冲击放大倍数使用。"},
            {"key": "releases_json",
             "label": "三维梁端释放 JSON（留空 = 无释放）",
             "type": "text", "default": "",
             "help": "JSON 数组，例 [{\"elem\":56,\"end\":\"J\",\"types\":[\"MY\"]},"
                     "{\"elem\":57,\"end\":\"I\",\"types\":[\"MY\"]}]；"
                     "end 为 I/J（或 1/2），types 取 N/VY/VZ/T/MY/MZ（局部轴）。"
                     "仅 BEAM 线性静力/阶段，模态/屈曲以释放凝聚支持；可与 JTG"
                     "车道活载同用（留空 lane_impacts 时按释放模态基频自动冲击）。"
                     "留空不写 *RELEASE，既有 .dat 逐位不变。"},
        ],
        # 3D 梁格逐跨张拉：只在开了逐跨施工时出现。默认张拉力 0 不写
        # PRESTRESS=，不改任何既有 .dat；loss 是总损失系数，分项损失要另走
        # ps_beam 的 loss_json，这里不假装做了规范分项。
        [
            {"key": "stage_tension_kN", "label": "逐跨张拉力 (kN/跨，全宽)",
             "type": "float", "min": 0.0, "max": 50000.0, "step": 500.0,
             "when": lambda p: p.get("staged"),
             "help": "3D *STAGE PRESTRESS= 等效荷载法；按纵梁线条数均分到每跨每线。"
                     "0 = 不张拉。总损失系数不是 JTG 3362 分项损失。"},
            {"key": "stage_tension_e", "label": "钢束偏心 e (m，形心上方为正)",
             "type": "float", "min": -2.5, "max": 2.5, "step": 0.05,
             "when": lambda p: p.get("staged")},
            {"key": "stage_tension_loss", "label": "总损失系数 loss",
             "type": "float", "min": 0.1, "max": 1.0, "step": 0.05,
             "when": lambda p: p.get("staged")},
            {"key": "stage_tension_s", "label": "曲线筋矢高 s (m，0 = 直线筋)",
             "type": "float", "min": -2.0, "max": 2.0, "step": 0.05,
             "when": lambda p: p.get("staged")},
            {"key": "stage_tension_profile_json",
             "label": "曲线钢束线形 JSON（留空 = 用 e/s 标量）",
             "type": "text", "default": "",
             "when": lambda p: p.get("staged"),
             "help": "归一化跨内里程 s∈[0,1] 的 PARABOLIC（e0/e1/sag）或 "
                     "POLYLINE（points:[{s,e}]）JSON；e 为相对梁形心竖向偏心 m、"
                     "向上为正。每跨按梁节点采样为 PROFILE=，与标量 e/s 互斥；"
                     "留空不写 PROFILE=，既有 .dat 逐位不变。"},
        ],
        [
            {"key": "stage_loss_json",
             "label": "分项损失参数 JSON（留空 = 用总损失系数）",
             "type": "text", "default": "",
             "when": lambda p: p.get("staged"),
             "help": "JTG 3362-2018 §6.2 的 σl1~σl6 参数（键名同 "
                     "PrestressLoss3D）；填了就把「总损失系数」留 1.0，"
                     "两者互斥；只作用于逐跨张拉阶段束。可加 stage_evolve:true "
                     "（需 final_effective:true、c2d:1 与下方阶段 TIME）启用 3D 龄期演化。"},
            {"key": "stage_time_days",
             "label": "施工阶段 TIME (d，逗号分隔，例 7,30,100)",
             "type": "text", "default": "",
             "when": lambda p: p.get("staged"),
             "help": "按原始三个施工阶段顺序写 TIME（d）；留空不写 TIME，"
                     "既有 .dat 不变。启用 stage_evolve 时前三个 TIME 必须 >0 且不倒退；"
                     "生命周期追加阶段的龄期在放张/激活 JSON 的 time 中给出。"},
        ],
        [
            {"key": "creep_phi", "label": "静力徐变系数 φ（0=不计）",
             "type": "float", "min": 0.0, "max": 5.0, "step": 0.1,
             "help": "全模型静力折减 E/(1+χφ)；0=不折减。可与阶段龄期曲线叠加。"},
            {"key": "creep_chi", "label": "徐变老化系数 χ",
             "type": "float", "min": 0.0, "max": 2.0, "step": 0.05},
            {"key": "shrinkage_ecs", "label": "一次性自由收缩应变",
             "type": "float", "min": 0.0, "max": 0.002, "step": 0.00005,
             "help": "正=缩短，只在构件首次激活施加一次；非 0 时优先于 JTG 阶段收缩增量。"},
        ],
        [
            {"key": "age_creep_json",
             "label": "阶段龄期徐变/收缩 JSON（留空=不启用）",
             "type": "text", "default": "",
             "when": lambda p: p.get("staged"),
             "help": "严格 JSON。解析曲线：{\"mode\":\"PHI0\",\"creep_phi0\":2.0,"
                     "\"creep_t0\":7,\"creep_beta_h\":700,\"creep_power\":0.3}；"
                     "JTG 曲线：{\"mode\":\"JTG\",\"creep_rh\":55,\"creep_h\":200,"
                     "\"creep_fcm\":40,\"creep_t0\":7,\"shrinkage_ts\":7}。"
                     "启用时须填阶段 TIME（三阶段均 >0 不倒退）；JTG 需理论厚度 "
                     "creep_h>0 mm；留空不写 *CREEP，既有 .dat 逐位不变。"},
        ],
        [
            {"key": "stage_tension_Ap_mm2",
             "label": "单束面积 Ap (mm²，信息性)",
             "type": "float", "min": 0.0, "max": 10000.0, "step": 50.0,
             "when": lambda p: p.get("staged"),
             "help": "逐跨张拉每根纵梁线束的面积，只供 PSC 辅助表与 "
                     "σpe=Pe/Ap ≤ 0.75fpk 信息性比较；不写 .dat；0=未给面积。"},
            {"key": "stage_tension_Ep_GPa",
             "label": "钢束 Ep (GPa，信息性)",
             "type": "float", "min": 50.0, "max": 300.0, "step": 5.0,
             "when": lambda p: p.get("staged"),
             "help": "只供 PSC 辅助表的弹性伸长量粗估；不写 .dat。"},
            {"key": "stage_tension_fpk_MPa",
             "label": "钢束 fpk (MPa，信息性)",
             "type": "float", "min": 1000.0, "max": 2200.0, "step": 10.0,
             "when": lambda p: p.get("staged"),
             "help": "仅在给出 Ap 后参与 0.75fpk 上限比较；不写 .dat。"},
        ],
        [
            {"key": "stage_lifecycle_json",
             "label": "阶段束放张/激活 JSON（留空=不启用）",
             "type": "text", "default": "",
             "when": lambda p: (p.get("staged")
                                and float(p.get("stage_tension_kN") or 0.0) > 0.0),
             "help": "JSON 数组，例 [{\"stage\":4,\"release\":[[1,1],[2,1]],"
                     "\"time\":150},{\"stage\":5,\"reactivate\":[[1,1]],"
                     "\"time\":200}]；3D 每阶段每根纵梁线按顺序编号 1..n_lines。"
                     "需逐跨施工且张拉力>0；留空不写 PRESTRESS_OFF/ON。可与 "
                     "STAGEEVOL=1 同用，追加阶段用 time 给出 >0 且不倒退的龄期。"},
        ],
        [
            {"key": "stage_unloads_json",
             "label": "阶段卸荷 JSON（留空=不启用）",
             "type": "text", "default": "",
             "when": lambda p: p.get("staged"),
             "help": "严格 JSON 数组，例 [{\"stage\":2,\"node\":17,\"dofs\":\"3\"}] 或 "
                     "[{\"stage\":2,\"elems\":[1,2]}]；stage 为已有施工阶段号"
                     "（逐跨施工三阶段或生命周期追加阶段）；NODE/DOF 卸累计节点荷载，"
                     "ELEM 卸累计阶段单元分布荷载（两者互斥；dofs 普通 BEAM 1~6）。"
                     "本阶段随后的新荷载仍生效；留空不写 *STAGE_UNLOAD，既有 .dat 逐位不变。"},
            {"key": "stage_elem_loads_json",
             "label": "阶段单元分布荷载 JSON（留空=不启用）",
             "type": "text", "default": "",
             "when": lambda p: p.get("staged"),
             "help": "严格 JSON 数组，例 [{\"stage\":1,\"elems\":[1,2],\"dir\":\"GZ\","
                     "\"q1\":-5000,\"q2\":-5000}]；stage 为已有施工阶段号，elems 必须"
                     "为本阶段已激活的梁格普通 BEAM 单元，dir 取 GX/GY/GZ/LX/LY/LZ，"
                     "q1/q2 为单元 i/j 端线荷载 N/m。线性阶段内核转一致节点荷载，"
                     "非线性阶段按参考构形冻结为保守外力（死荷载），与线性阶段同口径；"
                     "留空不写 *STAGE_ELEMENT_LOAD，既有 .dat 逐位不变。"},
            {"key": "stage_gravity_json",
             "label": "阶段重力 JSON（留空=不启用）",
             "type": "text", "default": "",
             "when": lambda p: p.get("staged"),
             "help": "严格 JSON 数组，例 [{\"stage\":1,\"gx\":0,\"gy\":0,\"gz\":-9.81}]；"
                     "单位 m/s^2，自声明阶段起生效并延续到后续阶段，密度/附加质量自动自重"
                     "按单元首次处于有重力阶段时只计一次。线性/非线性阶段内核均原生消费"
                     "（非线性按参考构形冻结为保守外力）；"
                     "既有 q 桥面恒载默认含自重，启用阶段重力时请从 q 中扣除自重避免重复；"
                     "留空不写 *STAGE_GRAVITY，既有 .dat 逐位不变。"},
            {"key": "stage_self_weights_json",
             "label": "阶段增量自重 JSON（留空=不启用）",
             "type": "text", "default": "",
             "when": lambda p: p.get("staged"),
             "help": "严格 JSON 数组，例 [{\"stage\":2,\"elems\":\"ALL\",\"rule\":\"MASS\","
                     "\"value\":12000}]；elems 为 'ALL' 或本阶段已激活单元数组，rule 取 "
                     "RHO(kg/m^3) 或 MASS(kg/m)，本阶段增量叠加（可做二期铺装），需有本阶段"
                     "或更早阶段的非零 *STAGE_GRAVITY；留空不写 *STAGE_SELF_WEIGHT。"},
            {"key": "stage_temperature_json",
             "label": "阶段均匀温度 JSON（留空=不启用）",
             "type": "text", "default": "",
             "when": lambda p: p.get("staged"),
             "help": "严格 JSON 数组，例 [{\"stage\":1,\"dt\":15}]（℃）；按本阶段"
                     "已激活单元增量施加、不跨阶段继承。线性阶段转热固端力，非线性阶段"
                     "按 αΔT 固化为共转初应变（倒拆仍拒绝温度）。启用时若梁实常数 "
                     "ALPHA/H 为 0 自动补 ALPHA=1e-5、H=h；留空不写 "
                     "*STAGE_TEMPERATURE，.dat 逐位不变。"},
            {"key": "stage_element_temperatures_json",
             "label": "阶段逐单元温度 JSON（留空=不启用）",
             "type": "text", "default": "",
             "when": lambda p: p.get("staged"),
             "help": "严格 JSON 数组，例 [{\"stage\":2,\"elems\":[1,2],\"kind\":\"GRADIENT\","
                     "\"dt\":10}]（℃）；kind 取 UNIFORM/GRADIENT，GRADIENT 仅 BEAM 且需 H；"
                     "elems 必须为本阶段已激活梁格 BEAM；非线性阶段 UNIFORM 转初应变、"
                     "GRADIENT 转初曲率 αΔT/h，倒拆仍拒绝温度；留空不写 "
                     "*STAGE_ELEMENT_TEMPERATURE。"},
        ],
    ],
    "cable_stayed": [
        [
            {"key": "Lm", "label": "主跨 (m)", "type": "float",
             "min": 100.0, "max": 600.0, "step": 10.0},
            {"key": "Ls", "label": "边跨 (m)", "type": "float",
             "min": 30.0, "max": 300.0, "step": 5.0},
            {"key": "Ht", "label": "塔高 (m)", "type": "float",
             "min": 20.0, "max": 200.0, "step": 5.0},
            {"key": "n", "label": "每塔每侧索数", "type": "int",
             "min": 3, "max": 30, "step": 1},
        ],
        [
            {"key": "h", "label": "主梁高 (m)", "type": "float",
             "min": 1.2, "max": 6.0, "step": 0.1},
            {"key": "B", "label": "主梁宽 (m)", "type": "float",
             "min": 6.0, "max": 30.0, "step": 0.5},
            {"key": "q", "label": "桥面恒载 (kN/m)", "type": "float",
             "min": 20.0, "max": 500.0, "step": 10.0},
            {"key": "A", "label": "单索面积 (mm²)", "type": "float",
             "min": 1000.0, "max": 20000.0, "step": 500.0},
        ],
        [
            {"key": "method", "label": "定索力方法", "type": "choice",
             "choices": ["DECK", "RIGID", "MINENERGY"],
             "fmt": {"DECK": "按恒载竖向分配", "RIGID": "刚性支承连续梁法",
                     "MINENERGY": "最小弯曲能量法"}},
            {"key": "fpu", "label": "索破断强度 (MPa)", "type": "float",
             "min": 1200.0, "max": 2200.0, "step": 10.0},
            {"key": "tower_b", "label": "塔柱宽 (m)", "type": "float",
             "min": 1.5, "max": 10.0, "step": 0.5},
            {"key": "tower_h", "label": "塔柱深 (m)", "type": "float",
             "min": 2.0, "max": 12.0, "step": 0.5},
        ],
        [
            {"key": "panel", "label": "纵向离散 / 横梁间距 (m)", "type": "float",
             "min": 2.0, "max": 20.0, "step": 0.5,
             "help": "主梁目标单元长度。实际段数取 max(⌈跨长/panel⌉, 每塔索数+4, "
                     "布索覆盖所需段数)；默认参数下由布索覆盖下界主导，"
                     "小幅调大可能不改变网格，需调小到越过下界才生效。"},
        ],
        [
            {"key": "staged", "label": "悬臂施工 + 张拉", "type": "bool"},
            {"key": "q2_deck", "label": "二期恒载 (kN/m)", "type": "float",
             "min": 0.0, "max": 200.0, "step": 5.0,
             "when": lambda p: p.get("staged")},
            {"key": "retune", "label": "合拢后二次调索", "type": "bool",
             "when": lambda p: p.get("staged")},
            {"key": "nonlinear_stages", "label": "非线性施工阶段", "type": "bool",
             "when": lambda p: p.get("staged")},
        ],
        # 成桥态 `*CABLE_BRIDGE` 的求解控制量。以前只能写 .dat / 调 API，
        # 界面完全看不见；现在与 `CableBridge3D` 同默认值，缺省时 .dat 不变。
        # staged 模型不挂 cable_bridge，这些量不写进 .dat，故整行隐藏。
        # 1e-8 / 1e-7 这类收敛容差仍不暴露：number_input 的 %.3f 会把它们
        # 显示成 0.000，用户一碰就变成 0，属于静默改口径，宁可留 API。
        [
            {"key": "nl_steps", "label": "非线性荷载步", "type": "int",
             "min": 1, "max": 20, "step": 1, "default": 3,
             "when": lambda p: not p.get("staged")},
            {"key": "newton", "label": "Newton 迭代上限", "type": "int",
             "min": 5, "max": 100, "step": 5, "default": 30,
             "when": lambda p: not p.get("staged")},
            {"key": "max_iter", "label": "索长迭代上限", "type": "int",
             "min": 1, "max": 60, "step": 1, "default": 20,
             "when": lambda p: not p.get("staged")},
            {"key": "mint", "label": "保力下限比例", "type": "float",
             "min": 0.0, "max": 0.2, "step": 0.005, "default": 0.02,
             "when": lambda p: not p.get("staged")},
        ],
        # ---- 双索面（第 73 条）：索面数、塔柱横梁、横梁/桥面板截面 ----
        # 这些参数以前只在 API / 自然语言里可用，界面完全看不见——用户点
        # 「双索面」只能靠描述文本，横梁截面口径更是只能改代码。全部 opt-in：
        # 单索面（默认）时整行隐藏，既有 .dat 逐字节不变。
        [
            {"key": "cable_planes", "label": "索面", "type": "choice",
             "choices": [1, 2], "default": 1, "fmt": {1: "单索面（一条梁线）",
                                        2: "双索面（双梁线+横梁）"},
             "help": "双索面把单索面模型按 y=±B/2 镜像：两片梁线、两肢塔柱、"
                     "逐站横梁、索数翻倍，并解除主梁 (4,4) 扭转定位"
                     "（留着会把双索面格栅的扭转锁成无穷大）。"},
            {"key": "tower_strut_count", "label": "塔柱横梁道数",
             "type": "int", "min": 0, "max": 12, "step": 1, "default": 3,
             "when": lambda p: int(p.get("cable_planes") or 1) == 2,
             "help": "按塔柱实际节点标高**等分**取 n 道（含塔顶），0=不加。"
                     "镜像把塔柱变成两根独立柱，不互联就不是真实的 A 形/门形塔。"},
            {"key": "strut_self_weight", "label": "塔柱横梁计自重",
             "type": "bool", "default": True,
             "when": lambda p: int(p.get("cable_planes") or 1) == 2},
            {"key": "tower_strut_b", "label": "塔柱横梁宽 (m)",
             "type": "float", "min": 0.0, "max": 6.0, "step": 0.1, "default": 0.0,
             "when": lambda p: int(p.get("cable_planes") or 1) == 2,
             "help": "四项全 0 = 沿用塔肢截面（同截面）。真实横梁远小于塔肢，"
                     "沿用 3×4.5 m 塔肢时 6 根横梁自重 11.9 MN ≈ 桥面恒载 1/3。"},
        ],
        [
            {"key": "tower_strut_h", "label": "塔柱横梁高 (m)",
             "type": "float", "min": 0.0, "max": 6.0, "step": 0.1, "default": 0.0,
             "when": lambda p: int(p.get("cable_planes") or 1) == 2},
            {"key": "tower_strut_tf", "label": "塔柱横梁翼缘 (m)",
             "type": "float", "min": 0.0, "max": 0.2, "step": 0.002, "default": 0.0,
             "when": lambda p: int(p.get("cable_planes") or 1) == 2},
            {"key": "tower_strut_tw", "label": "塔柱横梁腹板 (m)",
             "type": "float", "min": 0.0, "max": 0.2, "step": 0.002, "default": 0.0,
             "when": lambda p: int(p.get("cable_planes") or 1) == 2},
        ],
        [
            {"key": "cross_box_b", "label": "横梁宽 (m)",
             "type": "float", "min": 0.0, "max": 6.0, "step": 0.1, "default": 0.0,
             "when": lambda p: int(p.get("cable_planes") or 1) == 2,
             "help": "横梁真实箱形截面（四项全 0 = 沿用旧口径「主梁半截面」）。"
                     "旧口径把横梁写成半个主梁箱，质量大一到两个量级、直接压低"
                     "基频——横梁只做横向传力。"},
            {"key": "cross_box_h", "label": "横梁高 (m)",
             "type": "float", "min": 0.0, "max": 6.0, "step": 0.1, "default": 0.0,
             "when": lambda p: int(p.get("cable_planes") or 1) == 2},
            {"key": "cross_box_tf", "label": "横梁翼缘 (m)",
             "type": "float", "min": 0.0, "max": 0.2, "step": 0.002, "default": 0.0,
             "when": lambda p: int(p.get("cable_planes") or 1) == 2},
            {"key": "cross_box_tw", "label": "横梁腹板 (m)",
             "type": "float", "min": 0.0, "max": 0.2, "step": 0.002, "default": 0.0,
             "when": lambda p: int(p.get("cable_planes") or 1) == 2},
        ],
        [
            {"key": "cross_spacing", "label": "真实横梁间距 (m)",
             "type": "float", "min": 0.0, "max": 20.0, "step": 0.1, "default": 0.0,
             "when": lambda p: int(p.get("cable_planes") or 1) == 2,
             "help": "0 = 不折算。模型每个梁线节点只放一根横梁，真实桥在这个"
                     "间距里往往有 n 根：按「模型间距中位数 ÷ 本值」把截面放大"
                     "n 倍（等效集中）。需同时给横梁截面。"},
            {"key": "cross_deck_tt", "label": "桥面板厚 (m)",
             "type": "float", "min": 0.0, "max": 0.6, "step": 0.01, "default": 0.0,
             "when": lambda p: int(p.get("cable_planes") or 1) == 2,
             "help": "把桥面板并作横梁上翼缘（两项全 0 = 裸横梁）。没有板单元时，"
                     "横向传力全靠板，裸横梁会把桥面扭转算软约 2 倍。"},
            {"key": "cross_deck_bt", "label": "板有效翼缘宽 (m)",
             "type": "float", "min": 0.0, "max": 12.0, "step": 0.1, "default": 0.0,
             "when": lambda p: int(p.get("cable_planes") or 1) == 2,
             "help": "**每道横梁分到的板宽**（有效宽度需按规范另行确定，这里不"
                     "替你取）；乘折算根数后不得超过模型横梁间距，否则报错。"},
        ],
    ],
    "cable_stayed_2d": [
        [
            {"key": "Lm", "label": "主跨 (m)", "type": "float",
             "min": 100.0, "max": 600.0, "step": 10.0},
            {"key": "Ls", "label": "边跨 (m)", "type": "float",
             "min": 30.0, "max": 300.0, "step": 5.0},
            {"key": "Ht", "label": "塔高 (m)", "type": "float",
             "min": 20.0, "max": 200.0, "step": 5.0},
            {"key": "n", "label": "每塔每侧索数", "type": "int",
             "min": 3, "max": 30, "step": 1},
        ],
        [
            {"key": "h", "label": "主梁高 (m)", "type": "float",
             "min": 1.2, "max": 6.0, "step": 0.1},
            {"key": "B", "label": "主梁宽 (m)", "type": "float",
             "min": 6.0, "max": 30.0, "step": 0.5},
            {"key": "tf", "label": "顶/底板厚 (m)", "type": "float",
             "min": 0.01, "max": 1.0, "step": 0.01},
            {"key": "tw", "label": "腹板厚 (m)", "type": "float",
             "min": 0.01, "max": 1.0, "step": 0.01},
        ],
        [
            {"key": "q", "label": "桥面恒载 (kN/m)", "type": "float",
             "min": 20.0, "max": 500.0, "step": 10.0},
            {"key": "A", "label": "单索面积 (mm²)", "type": "float",
             "min": 1000.0, "max": 20000.0, "step": 500.0},
            {"key": "tower_b", "label": "塔柱宽 (m)", "type": "float",
             "min": 1.5, "max": 10.0, "step": 0.5},
            {"key": "tower_h", "label": "塔柱深 (m)", "type": "float",
             "min": 2.0, "max": 12.0, "step": 0.5},
        ],
        [
            {"key": "staged", "label": "悬臂施工 + 张拉", "type": "bool"},
            {"key": "lane", "label": "JTG D60 车道活载", "type": "bool"},
            {"key": "q2_deck", "label": "二期恒载 (kN/m)", "type": "float",
             "min": 0.0, "max": 200.0, "step": 5.0,
             "when": lambda p: p.get("staged")},
        ],
        [
            {"key": "tower_below", "label": "塔基在桥面以下 (m)", "type": "float",
             "min": 0.0, "max": 40.0, "step": 1.0},
            {"key": "anchor_low", "label": "最低索锚点高度系数", "type": "float",
             "min": 0.1, "max": 0.95, "step": 0.05},
        ],
    ],
    "suspension": [
        [
            {"key": "system", "label": "体系", "type": "choice",
             "choices": ["EARTH", "SELF"],
             "fmt": {"EARTH": "地锚式（主缆锚在锚碇）",
                     "SELF": "自锚式（主缆锚在梁端）"}},
            {"key": "Lm", "label": "主跨 (m)", "type": "float",
             "min": 100.0, "max": 1500.0, "step": 10.0},
            {"key": "Ls", "label": "边跨 (m，0=自动)", "type": "float",
             "min": 0.0, "max": 500.0, "step": 5.0},
            {"key": "sag", "label": "矢跨比 1/n", "type": "float",
             "min": 7.0, "max": 14.0, "step": 0.5},
        ],
        [
            {"key": "h", "label": "加劲梁高 (m)", "type": "float",
             "min": 1.5, "max": 6.0, "step": 0.1},
            {"key": "B", "label": "加劲梁宽 (m)", "type": "float",
             "min": 6.0, "max": 30.0, "step": 0.5},
            {"key": "q", "label": "桥面恒载 (kN/m)", "type": "float",
             "min": 20.0, "max": 500.0, "step": 10.0},
            {"key": "clear", "label": "跨中净空 (m)", "type": "float",
             "min": 2.0, "max": 30.0, "step": 1.0},
        ],
        [
            {"key": "A", "label": "单根主缆面积 (mm²)", "type": "float",
             "min": 10000.0, "max": 300000.0, "step": 5000.0},
            {"key": "Ah", "label": "单根吊索面积 (mm²)", "type": "float",
             "min": 500.0, "max": 10000.0, "step": 250.0},
            {"key": "panel", "label": "吊索间距 (m)", "type": "float",
             "min": 5.0, "max": 20.0, "step": 1.0},
            {"key": "fpu", "label": "主缆破断强度 (MPa)", "type": "float",
             "min": 1400.0, "max": 2000.0, "step": 10.0},
        ],
        [
            {"key": "tower_b", "label": "塔柱宽 (m)", "type": "float",
             "min": 1.5, "max": 10.0, "step": 0.5},
            {"key": "tower_h", "label": "塔柱深 (m)", "type": "float",
             "min": 2.0, "max": 12.0, "step": 0.5},
            {"key": "tp", "label": "每塔分段", "type": "int",
             "min": 3, "max": 12, "step": 1},
            {"key": "sh", "label": "边跨挂吊索", "type": "bool"},
        ],
        [
            {"key": "lane_count", "label": "车道数", "type": "int",
             "min": 1, "max": 8, "step": 1},
            {"key": "q2_deck", "label": "二期恒载 (kN/m)", "type": "float",
             "min": 0.0, "max": 300.0, "step": 5.0},
            {"key": "erection", "label": "施工阶段模拟", "type": "bool"},
            {"key": "erection_panels", "label": "每次对称吊装对数", "type": "int",
             "min": 1, "max": 10, "step": 1,
             "when": lambda p: p.get("erection")},
        ],
        [
            {"key": "tf", "label": "加劲梁顶/底板厚 (m)", "type": "float",
             "min": 0.01, "max": 0.1, "step": 0.002},
            {"key": "tw", "label": "加劲梁腹板厚 (m)", "type": "float",
             "min": 0.01, "max": 0.1, "step": 0.002},
            {"key": "lane_reduction", "label": "多车道横向折减系数", "type": "float",
             "min": 0.3, "max": 1.0, "step": 0.01,
             "help": "JTG D60 表 4.3.1-5；留默认 0.78 且改了车道数时，"
                     "建造器会按车道数自动跟正。"},
        ],
        # ---- 斜拉-悬索协作（§3.7 口径参数，仅识别到协作体系时显示）----
        [
            {"key": "susp_fraction", "label": "主跨悬索段占比", "type": "float",
             "min": 0.05, "max": 0.95, "step": 0.05,
             "when": lambda p: p.get("combo_kind") == "STAY_SUSP",
             "help": "§3.7：主跨中间悬索段占比，默认 0.5，两端各留斜拉段。"},
            {"key": "side_stay_ratio", "label": "边跨/主跨斜拉段比", "type": "float",
             "min": 0.1, "max": 1.0, "step": 0.05,
             "when": lambda p: p.get("combo_kind") == "STAY_SUSP",
             "help": "默认 0.5（边跨约为主跨单侧斜拉段一半略短）。"},
            {"key": "tower_height_ratio", "label": "塔高/主跨（0=自动）", "type": "float",
             "min": 0.0, "max": 0.3, "step": 0.01,
             "when": lambda p: p.get("combo_kind") == "STAY_SUSP",
             "help": "介于悬索 1/10 与斜拉 1/4 之间；0 = 沿用悬索自动塔高。"},
            {"key": "stay_per_side", "label": "每塔每侧斜拉索数", "type": "int",
             "min": 1, "max": 8, "step": 1,
             "when": lambda p: p.get("combo_kind") == "STAY_SUSP"},
        ],
        [
            {"key": "plane_count", "label": "索面数", "type": "choice",
             "choices": [1, 2],
             "fmt": {1: "单索面（当前放行，与内核冻结算例一致）",
                     2: "双索面（需先扩镜像建造与内核 benchmark，显式拒绝）"},
             "when": lambda p: p.get("combo_kind") == "STAY_SUSP"},
            {"key": "coop_boundary_node", "label": "协作分界节点（0=自动）",
             "type": "int", "min": 0, "max": 100000, "step": 1,
             "when": lambda p: p.get("combo_kind") == "STAY_SUSP",
             "help": "必须是实际梁节点且与索锚点离散对齐。"},
            {"key": "stay_tension_main", "label": "主跨侧目标索力 (kN)",
             "type": "float", "min": 100.0, "max": 20000.0, "step": 100.0,
             "when": lambda p: p.get("combo_kind") == "STAY_SUSP"},
            {"key": "stay_tension_side", "label": "边跨侧目标索力 (kN)",
             "type": "float", "min": 100.0, "max": 20000.0, "step": 100.0,
             "when": lambda p: p.get("combo_kind") == "STAY_SUSP"},
        ],
        # 双索面口径与斜拉桥完全一致（第 73 条）：索面数、塔柱横梁、
        # 横梁/桥面板截面。悬索的塔分段由 `tp` 决定，横梁用**道数**取，
        # 不用高度比（tp=7 时 0.75 落在没有节点的标高上）。
        [
            {"key": "cable_planes", "label": "索面", "type": "choice",
             "choices": [1, 2], "default": 1, "fmt": {1: "单索面（一条梁线）",
                                        2: "双索面（双梁线+横梁）"}},
            {"key": "tower_strut_count", "label": "塔柱横梁道数",
             "type": "int", "min": 0, "max": 12, "step": 1, "default": 3,
             "when": lambda p: int(p.get("cable_planes") or 1) == 2},
            {"key": "strut_self_weight", "label": "塔柱横梁计自重",
             "type": "bool", "default": True,
             "when": lambda p: int(p.get("cable_planes") or 1) == 2},
            {"key": "tower_strut_b", "label": "塔柱横梁宽 (m)",
             "type": "float", "min": 0.0, "max": 6.0, "step": 0.1, "default": 0.0,
             "when": lambda p: int(p.get("cable_planes") or 1) == 2},
        ],
        [
            {"key": "tower_strut_h", "label": "塔柱横梁高 (m)",
             "type": "float", "min": 0.0, "max": 6.0, "step": 0.1, "default": 0.0,
             "when": lambda p: int(p.get("cable_planes") or 1) == 2},
            {"key": "tower_strut_tf", "label": "塔柱横梁翼缘 (m)",
             "type": "float", "min": 0.0, "max": 0.2, "step": 0.002, "default": 0.0,
             "when": lambda p: int(p.get("cable_planes") or 1) == 2},
            {"key": "tower_strut_tw", "label": "塔柱横梁腹板 (m)",
             "type": "float", "min": 0.0, "max": 0.2, "step": 0.002, "default": 0.0,
             "when": lambda p: int(p.get("cable_planes") or 1) == 2},
        ],
        [
            {"key": "cross_box_b", "label": "横梁宽 (m)",
             "type": "float", "min": 0.0, "max": 6.0, "step": 0.1, "default": 0.0,
             "when": lambda p: int(p.get("cable_planes") or 1) == 2},
            {"key": "cross_box_h", "label": "横梁高 (m)",
             "type": "float", "min": 0.0, "max": 6.0, "step": 0.1, "default": 0.0,
             "when": lambda p: int(p.get("cable_planes") or 1) == 2},
            {"key": "cross_box_tf", "label": "横梁翼缘 (m)",
             "type": "float", "min": 0.0, "max": 0.2, "step": 0.002, "default": 0.0,
             "when": lambda p: int(p.get("cable_planes") or 1) == 2},
            {"key": "cross_box_tw", "label": "横梁腹板 (m)",
             "type": "float", "min": 0.0, "max": 0.2, "step": 0.002, "default": 0.0,
             "when": lambda p: int(p.get("cable_planes") or 1) == 2},
        ],
        [
            {"key": "cross_spacing", "label": "真实横梁间距 (m)",
             "type": "float", "min": 0.0, "max": 20.0, "step": 0.1, "default": 0.0,
             "when": lambda p: int(p.get("cable_planes") or 1) == 2},
            {"key": "cross_deck_tt", "label": "桥面板厚 (m)",
             "type": "float", "min": 0.0, "max": 0.6, "step": 0.01, "default": 0.0,
             "when": lambda p: int(p.get("cable_planes") or 1) == 2},
            {"key": "cross_deck_bt", "label": "板有效翼缘宽 (m)",
             "type": "float", "min": 0.0, "max": 12.0, "step": 0.1, "default": 0.0,
             "when": lambda p: int(p.get("cable_planes") or 1) == 2},
        ],
    ],
    "suspension_2d": [
        [
            {"key": "system", "label": "体系", "type": "choice",
             "choices": ["EARTH", "SELF"],
             "fmt": {"EARTH": "地锚式（主缆锚在锚碇）",
                     "SELF": "自锚式（主缆锚在梁端）"}},
            {"key": "Lm", "label": "主跨 (m)", "type": "float",
             "min": 100.0, "max": 1500.0, "step": 10.0},
            {"key": "Ls", "label": "边跨 (m，0=自动)", "type": "float",
             "min": 0.0, "max": 500.0, "step": 5.0},
            {"key": "sag", "label": "矢跨比 1/n", "type": "float",
             "min": 7.0, "max": 14.0, "step": 0.5},
        ],
        [
            {"key": "h", "label": "加劲梁高 (m)", "type": "float",
             "min": 1.5, "max": 6.0, "step": 0.1},
            {"key": "B", "label": "加劲梁宽 (m)", "type": "float",
             "min": 6.0, "max": 30.0, "step": 0.5},
            {"key": "tf", "label": "顶/底板厚 (m)", "type": "float",
             "min": 0.01, "max": 0.1, "step": 0.005},
            {"key": "tw", "label": "腹板厚 (m)", "type": "float",
             "min": 0.01, "max": 0.1, "step": 0.005},
        ],
        [
            {"key": "q", "label": "桥面恒载 (kN/m)", "type": "float",
             "min": 20.0, "max": 500.0, "step": 10.0},
            {"key": "A", "label": "单根主缆面积 (mm²)", "type": "float",
             "min": 10000.0, "max": 300000.0, "step": 5000.0},
            {"key": "Ah", "label": "单根吊索面积 (mm²)", "type": "float",
             "min": 500.0, "max": 10000.0, "step": 250.0},
            {"key": "clear", "label": "跨中净空 (m)", "type": "float",
             "min": 2.0, "max": 30.0, "step": 1.0},
        ],
        [
            {"key": "panel", "label": "吊索间距 (m)", "type": "float",
             "min": 5.0, "max": 20.0, "step": 1.0},
            {"key": "tower_b", "label": "塔柱宽 (m)", "type": "float",
             "min": 1.5, "max": 10.0, "step": 0.5},
            {"key": "tower_h", "label": "塔柱深 (m)", "type": "float",
             "min": 2.0, "max": 12.0, "step": 0.5},
            {"key": "tp", "label": "每塔分段", "type": "int",
             "min": 3, "max": 12, "step": 1},
            {"key": "sh", "label": "边跨挂吊索", "type": "bool"},
        ],
        [
            {"key": "lane", "label": "JTG D60 车道活载", "type": "bool"},
        ],
    ],
    "arch_3d": [
        [
            {"key": "span", "label": "主跨 (m)", "type": "float",
             "min": 100.0, "max": 600.0, "step": 10.0},
            {"key": "rise", "label": "矢高 (m)", "type": "float",
             "min": 20.0, "max": 150.0, "step": 5.0},
            {"key": "n_seg_half", "label": "半跨吊装段数", "type": "int",
             "min": 3, "max": 16, "step": 1},
            {"key": "cable_fpu", "label": "扣索破断强度 (MPa)", "type": "float",
             "min": 1200.0, "max": 2200.0, "step": 10.0},
        ],
        [
            {"key": "arch_h", "label": "拱肋高 (m)", "type": "float",
             "min": 3.0, "max": 12.0, "step": 0.5},
            {"key": "arch_b", "label": "拱肋宽 (m)", "type": "float",
             "min": 2.0, "max": 10.0, "step": 0.5},
            {"key": "arch_tf", "label": "拱肋翼缘厚 (m)", "type": "float",
             "min": 0.02, "max": 0.12, "step": 0.005},
            {"key": "arch_tw", "label": "拱肋腹板厚 (m)", "type": "float",
             "min": 0.02, "max": 0.12, "step": 0.005},
        ],
        [
            {"key": "deck_h", "label": "主梁高 (m)", "type": "float",
             "min": 2.0, "max": 6.0, "step": 0.1},
            {"key": "deck_b", "label": "主梁宽 (m)", "type": "float",
             "min": 8.0, "max": 40.0, "step": 0.5},
            {"key": "hanger_area_mm2", "label": "吊杆面积 (mm²)", "type": "float",
             "min": 5000.0, "max": 100000.0, "step": 1000.0},
            {"key": "cable_area_mm2", "label": "扣索面积 (mm²)", "type": "float",
             "min": 1000.0, "max": 20000.0, "step": 500.0},
        ],
        [
            {"key": "deck_tf", "label": "主梁翼缘厚 (m)", "type": "float",
             "min": 0.01, "max": 0.12, "step": 0.002},
            {"key": "deck_tw", "label": "主梁腹板厚 (m)", "type": "float",
             "min": 0.01, "max": 0.12, "step": 0.002},
        ],
        [
            {"key": "q_deck", "label": "一期恒载 (kN/m)", "type": "float",
             "min": 50.0, "max": 500.0, "step": 10.0},
            {"key": "q2_deck", "label": "二期恒载 (kN/m)", "type": "float",
             "min": 0.0, "max": 200.0, "step": 5.0},
        ],
        [
            {"key": "lane", "label": "JTG D60 车道活载", "type": "bool",
             "default": False},
        ],
        # 双索面拱桥的拱肋横向联系（第 72 条）：两片拱肋之间没有横撑时，
        # (2,2) 平面外定位与主梁 (4,4) 扭转定位都只能留着——那是"两片互不
        # 联系的平行拱肋"，不是拱桥。横撑截面是构造假定，有图纸应按实际改。
        [
            {"key": "cable_planes", "label": "索面", "type": "choice",
             "choices": [1, 2], "default": 1, "fmt": {1: "单索面（一片拱肋）",
                                        2: "双索面（两片拱肋）"}},
            {"key": "rib_braces", "label": "拱肋横撑", "type": "bool",
             "default": True,
             "when": lambda p: int(p.get("cable_planes") or 1) == 2,
             "help": "取消勾选 = 两片拱肋互不联系（早期阶段要靠 (2,2)/(4,4) "
                     "人为定位才不奇异，只能算自振/恒载，不能算偏载）。"},
            {"key": "rib_brace_form", "label": "横撑形式", "type": "choice",
             "choices": ["single", "X"], "default": "single",
             "fmt": {"single": "一字撑", "X": "一字撑 + 交叉斜撑"},
             "when": lambda p: (int(p.get("cable_planes") or 1) == 2
                                and bool(p.get("rib_braces", True))),
             "help": "K 撑明确不支持：中间节点只连平面内杆件、平面外转角无"
                     "刚度，会把矩阵带成奇异；真实 K 撑靠节点板，没有图纸不臆造。"},
            {"key": "rib_brace_step", "label": "每几站一道",
             "type": "int", "min": 1, "max": 6, "step": 1, "default": 1,
             "when": lambda p: (int(p.get("cable_planes") or 1) == 2
                                and bool(p.get("rib_braces", True)))},
        ],
        [
            {"key": "rib_brace_b", "label": "拱肋横撑宽 (m)",
             "type": "float", "min": 0.0, "max": 4.0, "step": 0.1, "default": 0.0,
             "when": lambda p: (int(p.get("cable_planes") or 1) == 2
                                and bool(p.get("rib_braces", True))),
             "help": "四项全 0 = 按构造假定 (0.5×拱肋宽, 0.4×拱肋高, 20mm, 16mm)。"
                     "不能沿用拱肋截面：等强横撑自重会与两片拱肋总重同量级。"},
            {"key": "rib_brace_h", "label": "拱肋横撑高 (m)",
             "type": "float", "min": 0.0, "max": 4.0, "step": 0.1, "default": 0.0,
             "when": lambda p: (int(p.get("cable_planes") or 1) == 2
                                and bool(p.get("rib_braces", True)))},
            {"key": "rib_brace_tf", "label": "拱肋横撑翼缘 (m)",
             "type": "float", "min": 0.0, "max": 0.1, "step": 0.002, "default": 0.0,
             "when": lambda p: (int(p.get("cable_planes") or 1) == 2
                                and bool(p.get("rib_braces", True)))},
            {"key": "rib_brace_tw", "label": "拱肋横撑腹板 (m)",
             "type": "float", "min": 0.0, "max": 0.1, "step": 0.002, "default": 0.0,
             "when": lambda p: (int(p.get("cable_planes") or 1) == 2
                                and bool(p.get("rib_braces", True)))},
        ],
    ],
    # 七自由度薄壁梁（BEAM7）：约束扭转 / 竖向纯弯算例。φ 与双力矩 B 由
    # example_3d_report 输出（solver_3d 自动补跑），这里只给几何与荷载。
    "beam7": [
        [
            {"key": "length", "label": "跨度 (m)", "type": "float",
             "min": 1.0, "max": 50.0, "step": 0.5},
            {"key": "n_seg", "label": "梁段数", "type": "int",
             "min": 2, "max": 200, "step": 1},
            {"key": "support", "label": "支承", "type": "choice",
             "choices": ["cantilever", "simple"],
             "fmt": {"cantilever": "悬臂（固端不翘曲）", "simple": "简支"}},
            {"key": "case", "label": "荷载工况", "type": "choice",
             "choices": ["torsion", "bending"],
             "fmt": {"torsion": "约束扭转（绕杆轴扭矩）",
                     "bending": "竖向纯弯（BEAM7 退化为 6DOF）"}},
        ],
        [
            {"key": "b", "label": "翼缘宽 b (m)", "type": "float",
             "min": 0.05, "max": 2.0, "step": 0.01},
            {"key": "h", "label": "截面高 h (m)", "type": "float",
             "min": 0.05, "max": 3.0, "step": 0.01},
            {"key": "tf", "label": "翼缘厚 tf (m)", "type": "float",
             "min": 0.004, "max": 0.10, "step": 0.002},
            {"key": "tw", "label": "腹板厚 tw (m)", "type": "float",
             "min": 0.004, "max": 0.10, "step": 0.002},
        ],
        [
            {"key": "torque", "label": "端部扭矩 T (kN·m)", "type": "float",
             "min": 0.0, "max": 5000.0, "step": 10.0},
            {"key": "IW", "label": "翘曲常数 IW (m⁶，0=按截面自动)", "type": "float",
             "min": 0.0, "max": 100.0, "step": 1e-6, "format": "%.4g"},
            {"key": "E", "label": "弹性模量 E (Pa)", "type": "float",
             "min": 1.0e10, "max": 4.0e11, "step": 1.0e9, "format": "%.6g"},
            {"key": "G", "label": "剪切模量 G (Pa)", "type": "float",
             "min": 3.0e9, "max": 2.0e11, "step": 1.0e9, "format": "%.6g"},
        ],
    ],
    # 离散机构：参数即机构声明（质量/弹簧/阻尼/惯容/变速器），无几何展开。
    # var_points 是折线（位移相关变速比），界面不直接编辑，由自然语言解析填充。
    "discrete": [
        [
            {"key": "m", "label": "主质量 (kg)", "type": "float",
             "min": 0.1, "max": 1.0e6, "step": 10.0},
            {"key": "k", "label": "弹簧刚度 (N/m)", "type": "float",
             "min": 1.0, "max": 1.0e9, "step": 1000.0},
            {"key": "c", "label": "阻尼系数 (N·s/m)", "type": "float",
             "min": 0.0, "max": 1.0e6, "step": 10.0},
            {"key": "b", "label": "惯容系数 (kg)", "type": "float",
             "min": 0.0, "max": 1.0e6, "step": 10.0},
        ],
        [
            {"key": "alpha", "label": "变速比 α（空=无变速器）", "type": "float",
             "min": 0.0, "max": 100.0, "step": 0.5},
            {"key": "m2", "label": "辅助质量 (kg)", "type": "float",
             "min": 0.1, "max": 1.0e6, "step": 1.0},
            {"key": "dof", "label": "主方向自由度 (1~6)", "type": "int",
             "min": 1, "max": 6, "step": 1},
        ],
        [
            {"key": "k2", "label": "辅助质量接地弹簧 (N/m)",
             "type": "float", "min": 0.0, "max": 1.0e9, "step": 100.0},
            {"key": "c2", "label": "辅助质量接地阻尼 (N·s/m)",
             "type": "float", "min": 0.0, "max": 1.0e6, "step": 10.0},
            # CE2 / CE3 经独立 CE + 位移相关变速比接主质量；
            # 变速比折线 var_points_k / var_points_c 仍由自然语言解析写入
            # （见能力矩阵白名单），这里只暴露刚度/阻尼标量。
            {"key": "k_var", "label": "变速弹簧刚度 rk (N/m)",
             "type": "float", "min": 0.0, "max": 1.0e9, "step": 100.0,
             "format": "%.6g",
             "help": "变速弹簧经独立 CE 接主质量；需自然语言给出位移相关变速比 "
                     "var_points_k 才生效，仅改刚度不生成 CE2。"},
            {"key": "c_var", "label": "变速阻尼系数 rc (N·s/m)",
             "type": "float", "min": 0.0, "max": 1.0e6, "step": 10.0,
             "format": "%.6g",
             "help": "变速阻尼经独立 CE 接主质量；需自然语言给出位移相关变速比 "
                     "var_points_c 才生效，仅改阻尼不生成 CE3。"},
        ],
        [
            {"key": "F", "label": "激励幅值 (N)", "type": "float",
             "min": 0.0, "max": 1.0e8, "step": 100.0},
            {"key": "freq", "label": "激励频率 (Hz)", "type": "float",
             "min": 0.0, "max": 100.0, "step": 0.1},
            {"key": "dt", "label": "时程步长 (s)", "type": "float",
             "min": 0.0001, "max": 0.5, "step": 0.01},
            {"key": "tend", "label": "时程总长 (s)", "type": "float",
             "min": 0.1, "max": 100.0, "step": 0.1},
        ],
    ],
}


# ---------------------------------------------------------------- 解析诊断


@dataclass
class Diag:
    """与 llm_parser 的诊断对象同构，界面可无差别渲染。"""

    ok: bool = True
    notes: list[str] = field(default_factory=list)
    error: str | None = None
    raw: str = ""
    change_plan: dict | None = None


# ---------------------------------------------------------------- 意图分类


_DIM_3D_RE = re.compile(
    r"三维|空间|梁格|空间梁格|空间效应|空间刚架|偏载|扭转|横向分布|横梁|3d",
    re.I)
# 离散机构（集中参数减振/惯容/变速）强词：惯容/变速器/阻尼器/质量点等不会
# 出现在桥梁语境，命中即判为离散机构、独立建模，不落入桥型分类。注意"弹簧/
# 刚度/减振"单独出现**不**在此表——它们可能仍是桥梁弹性支座（B4 阶段已处理）。
_DISCRETE_KIND_RE = re.compile(
    r"惯容|inerter|变速器|变速比|传动比|放大比|质量放大|质量点|质量块|"
    r"主质量|辅助质量|阻尼器|TMD|位移相关变速|变传动比",
    re.I)
_DUAL_PLANE_RE = re.compile(r"双索面|两索面|双缆面|双主缆")
_FLOATING_RE = re.compile(r"半漂浮|漂浮体系|纵向漂浮")
_FIXED_RE = re.compile(r"塔梁固结|固结体系")
# 索鞍顶推（opt-in，仅 3D 悬索桥）：抓「顶推 50mm / 顶推量 5cm / 索鞍顶推 0.05m」。
# 单独一个「顶推」不足以触发（转体/顶推施工也用这个词），必须带「索鞍」。
_SADDLE_JACK_RE = re.compile(r"索鞍\s*顶推|顶推\s*索鞍|索鞍.{0,6}顶推(?:量)?")

# 组合体系（X20 第 5 类桥型）。阶段二已放行两类：
# - 斜拉-悬索协作：命中 StaySusp 走 combo_3d.py（复用悬索主体 + 塔顶斜拉索
#   + 目标索力），由第 5 个求解键 combo 求解；
# - 梁拱/拱梁组合：命中 Arch 走 beam_arch_3d.py（线性共同受力，不新增内核
#   键），复用 arch kind + arch_3d 建造键，BUILDERS 仍 12 格。
# 其余无法识别的组合体系仍显式拒绝。实施规格见《组合体系接入规格.md》。
_COMBO_ARCH_RE = re.compile(r"梁拱组合|拱梁组合|梁\s*[-—－]\s*拱|拱\s*[-—－]\s*梁", re.I)
_COMBO_STAY_SUSP_RE = re.compile(
    r"斜拉\s*[-—－+]\s*悬索|悬索\s*[-—－+]\s*斜拉"
    r"|斜拉悬索|悬索斜拉|组合体系|协作体系|协作桥|组合桥", re.I)
COMBO_SYSTEM_MSG = (
    "描述是无法识别的组合体系。本版仅放行两类：斜拉-悬索协作体系"
    "（combo_3d.py：复用悬索主体 + 塔顶斜拉索 + 目标索力，走第 5 个求解键 "
    "combo）与梁拱/拱梁组合体系（beam_arch_3d.py：线性共同受力，走既有 "
    "三维线性内核）。其它组合体系按单一体系建模会给出看似收敛、实则力学"
    "错误的结果。请拆成两个单一体系分别计算"
    "（实施规格与验收断言见《组合体系接入规格.md》）。")
COMBO_STAY_SUSP_NOTE = (
    "识别为斜拉-悬索协作体系：按 combo_3d.py 建造（悬索主体 + 塔顶斜拉索"
    " + 目标索力），由第 5 个求解键 combo 做协作成桥态找形。")
COMBO_BEAM_ARCH_NOTE = (
    "识别为梁拱 / 拱梁组合体系：按 beam_arch_3d.py 建造（拱肋 BEAM + 主梁 "
    "BEAM + 吊杆 TRUSS 线性共同受力），按 arch_type 切换系杆拱自锚 / 拱梁"
    "外部推力，走既有三维线性内核；不做成桥态找形与协作残差。")


def _classify_kind(text: str, hint: str | None = None) -> str:
    """判断结构类型（旧 8 值语义，含 grillage3d/arch_3d）。

    hint 来自界面的"结构类型"提示（"自动识别" 或具体桥型）；给了具体类型
    就完全跳过猜测——用户比自己写的分类器可靠。

    顺序有讲究：先「斜拉」再「拱」再「桁架」，然后「梁格」，最后才落到
    普通桥/单梁。因为「拱桥」「桁架桥」「斜拉桥」都含「桥」，「简支梁桥」
    含「梁」，而「三跨连续箱梁」这类描述里一个「桥」字都没有。
    """
    if hint:
        # 界面上的标签带分组前缀（"三维 · 斜拉桥"），而 KIND_HINTS 的键是
        # 纯名字（"斜拉桥"）。这里先剥前缀，再按最长键包含匹配。
        h = (hint.replace("三维", "").replace("二维", "")
             .replace("·", "").replace("・", "").strip())
        if hint in KIND_HINTS:
            return KIND_HINTS[hint]
        if h in KIND_HINTS:
            return KIND_HINTS[h]
        hits = [k for k in KIND_HINTS if k and k in hint]
        if hits:
            return KIND_HINTS[max(hits, key=len)]
    t = text.strip()
    # 离散机构（集中参数减振/惯容/变速）优先于一切桥型：惯容/变速器/阻尼器/
    # 质量点等词不会出现在桥梁语境，命中即独立建模，不走桥型分类。
    if _DISCRETE_KIND_RE.search(t):
        return "discrete"
    # 七自由度薄壁梁（BEAM7）：翘曲/约束扭转/双力矩是它独有的量，必须先于
    # 「预应力梁」判断——"薄壁梁约束扭转"里既没有「桥」也没有「预应力」，
    # 落到后面会被判成普通单梁（2D/3D 都算不了 φ）。
    if re.search(r"七自由度|薄壁梁|约束扭转|翘曲|双力矩|BEAM7", t, re.I):
        return "beam7"
    # 组合体系（斜拉-悬索协作）按悬索主体建模：kind 仍复用 suspension，
    # 由 combo_kind=STAY_SUSP 触发 combo_3d.py，不新增第 7 格。梁拱组合
    # 不能伪装成悬索——它走 arch 分类（arch_3d 建造键），由 combo_kind=
    # BEAM_ARCH 触发 beam_arch_3d.py，BUILDERS 仍 12 格。
    if (_COMBO_STAY_SUSP_RE.search(t)
            and not _COMBO_ARCH_RE.search(t)):
        return "suspension"
    if re.search(r"悬索|主缆|吊索", t):
        return "suspension"
    # 大跨拱桥施工必须先于「斜拉」判：拱肋吊装用的「斜拉扣索」含「斜拉」二字，
    # 但那是临时扣索、不是斜拉桥。判据 = 有「拱」且带施工过程词（分段吊装 /
    # 扣索 / 扣挂 / 缆索吊 / 合拢）。普通拱桥（只有矢高/吊杆）仍走 2D arch。
    if re.search(r"拱", t) and re.search(
            r"拱肋|分段吊装|吊装|扣索|扣挂|缆索吊|斜拉扣|合拢", t):
        return "arch_3d"
    if re.search(r"斜拉|拉索桥|斜拉索", t):
        return "cable_stayed"
    # 预应力梁也会写「矢高」。这不是拱。斜拉、悬索、拱桥自己的预应力仍留给原桥型。
    if re.search(r"预应力|钢束|预加力", t) and not re.search(r"拱肋|拱桥|斜拉|悬索", t):
        return "beam"
    # 「矢高」「矢跨比」在悬索桥里也用，但悬索已经先一步判掉了，
    # 落到这里的基本都是真拱桥。
    if re.search(r"拱|矢高|矢跨比", t):
        return "arch"
    if re.search(r"桁架|truss", t, re.I):
        return "truss"
    if re.search(r"梁格|连续箱梁|箱梁三维|空间梁格", t):
        return "grillage3d"
    if "桥" in t:
        return "beam_bridge"
    return "beam"


_DIM_2D_RE = re.compile(r"二维|平面|平面索面|平面杆系|平面模型|平面力学|简化", re.I)


def classify_dimension(text: str, kind: str) -> str:
    """由描述判定维度：默认 2d（大多数桥可简化二维），显式三维词转 3d。"""
    # 离散机构走 3D readModel3D（节点 id x y z、dof 1~6），无二维简化。
    if kind == "discrete":
        return "3d"
    # 七自由度梁只有三维：第 7 自由度是绕杆轴的翘曲率，平面模型里不存在。
    if kind == "beam7":
        return "3d"
    if _DIM_3D_RE.search(text):
        return "3d"
    if _DIM_2D_RE.search(text):
        return "2d"
    # 梁格、大跨拱施工本质是空间问题（其建造器只做三维）。
    if kind in ("grillage3d", "arch_3d"):
        return "3d"
    # 斜拉桥/悬索桥：档三已补 2D 平面索面建造器，默认 2d；只有显式三维词
    # （空间/偏载/扭转/横向分布…）才转 3d。「双索面」不在这份词表里——
    # 它只置 cable_planes=2（opt-in 几何开关），按用户口径**不单独触发 3d**。
    # 三维双索面需在描述里同时出现三维词；2d 双索面仍按单索面计算。
    return "2d"


def classify_text(text: str, hint: str | None = None) -> tuple[str, str]:
    """判断一句话属于「桥型 kind × 维度 dimension」两个正交维度。

    返回 ``(kind, dimension)``。kind ∈ 6 桥型；dimension ∈ {2d, 3d}。
    """
    raw = _classify_kind(text, hint)
    dim_src = text if hint is None else f"{text} {hint}"
    dim = classify_dimension(dim_src, raw)
    if raw in _LEGACY_KIND:
        return _LEGACY_KIND[raw]
    return raw, dim


# ---------------------------------------------------------------- 外壳


class ModelDoc:
    """参数 + 展开模型 + 能力自述的统一外壳。

    典型用法::

        doc = ModelDoc.from_text("跨度30米简支梁，均布20kN/m")[0]
        if errs := doc.validate():
            ...
        doc.to_dat()                       # 交给 FEM-Eigen
        doc.capability()["fem_eigen"]       # 内核是否可用
    """

    def __init__(self, kind: str, params: dict[str, Any] | None = None,
                 dimension: str | None = None,
                 provenance: dict[str, Any] | None = None,
                 design_attributes: dict[str, Any] | None = None):
        # 向后兼容旧 8 值 kind（grillage3d/arch_3d）→ 归一化到 (kind, dimension)
        if kind in _LEGACY_KIND:
            kind, dimension = _LEGACY_KIND[kind]
        if kind not in KIND_LABELS:
            raise ValueError(f"未知结构类型：{kind}")
        if dimension is None:
            # 档三后斜拉/悬索桥默认 2d（平面索面简化），其余同样默认 2d。
            dimension = "2d"
        if dimension not in DIM_LABELS:
            raise ValueError(f"未知维度：{dimension}")
        self.kind: str = kind
        self.dimension: str = dimension
        bk = self.builder_key
        if bk not in DEFAULTS:
            raise ValueError(
                f"结构 {KIND_LABELS[kind]}×{DIM_LABELS[dimension]} 暂不支持"
                f"（建造器 {bk} 缺失）")
        merged = json.loads(json.dumps(DEFAULTS[bk]))   # 深拷贝
        if params:
            merged.update(params)
        self.params: dict[str, Any] = merged
        self.provenance: dict[str, Any] = dict(provenance or {})
        # 设计属性（2D 配筋、材料牌号等）：只存工程 JSON，不进 .dat、不进
        # content_sha256（后者是数值模型身份），保证保存再打开后验算条件不丢。
        self.design_attributes: dict[str, Any] = (
            json.loads(json.dumps(design_attributes or {})))
        self._model: Any = None
        self._info: dict[str, Any] | None = None
        self._capability_diag: dict[str, Any] = {
            "ok": True, "stage": "not_checked", "error_type": None,
            "error": None, "detail": None,
        }

    # ------------------------------------------------------------ 构建

    def build(self) -> "ModelDoc":
        """params → 展开模型。幂等，可反复调用。"""
        self._info = None
        bk = self.builder_key
        if bk == "beam":
            self._model = self._build_beam()
        elif bk == "arch":
            self._model = self._build_arch()
        elif bk == "truss":
            self._model = self._build_truss()
        elif bk == "truss_3d":
            self._model = self._build_truss_3d()
        elif bk == "grillage3d":
            self._model = self._build_grillage3d()
        elif bk == "cable_stayed":
            self._model = self._build_cable_stayed()
        elif bk == "suspension":
            # 组合体系（斜拉-悬索协作）复用 suspension kind 与同一套参数，
            # 由 combo_kind=STAY_SUSP 触发 combo_3d.py；不新增第 7 个 kind，
            # 12 格 BUILDERS 与既有 .dat 基线保持逐位不变。
            if (self.params.get("combo_kind") == "STAY_SUSP" and self.is_3d):
                self._model = self._build_combo()
            else:
                self._model = self._build_suspension()
        elif bk == "arch_3d":
            # 梁拱/拱梁组合复用 arch kind + arch_3d 建造键（12 格不变），
            # 由 combo_kind=BEAM_ARCH 触发 beam_arch_3d.py 线性共同受力。
            if self.params.get("combo_kind") == "BEAM_ARCH":
                self._model = self._build_beam_arch()
            else:
                self._model = self._build_arch_3d()
        elif bk == "cable_stayed_2d":
            self._model = self._build_cable_stayed_2d()
        elif bk == "suspension_2d":
            self._model = self._build_suspension_2d()
        elif bk == "ps_beam":
            self._model = self._build_ps_beam()
        elif bk == "beam7":
            self._model = self._build_beam7()
        elif bk == "discrete":
            self._model = self._build_discrete()
        else:
            self._model = self._build_beam_bridge()
        self._apply_design_attributes()
        return self

    def _apply_design_attributes(self) -> None:
        """把工程文件里的 2D 配筋/牌号设计属性挂回展开模型；不写 .dat 的配筋除外。

        ``rebar_2d_json`` 是 ``{实常数类型 id: RebarSpec2D}``；``grade`` 是
        显式材料强度等级覆盖（留空沿用模型内 grade）。无效配置直接抛错，
        不静默清空已有配筋，避免承载力验算条件丢失。
        """
        attrs = self.design_attributes or {}
        m = self._model
        if m is None or not attrs:
            return
        raw_rebar = str(attrs.get("rebar_2d_json") or "").strip()
        if raw_rebar:
            from bridge_spec import RebarSpec2D

            cfg = json.loads(raw_rebar)
            if not isinstance(cfg, dict):
                raise ValueError("工程文件 rebar_2d_json 必须是对象")
            by_id = {int(t.id): t for t in getattr(m, "elem_types", []) or []
                     if hasattr(t, "rebar")}
            for k, v in cfg.items():
                tid = int(k)
                if tid not in by_id:
                    raise ValueError(f"工程文件配筋引用了不存在的实常数类型 {tid}")
                if not isinstance(v, dict):
                    raise ValueError(f"实常数类型 {tid} 的配筋必须是对象")
                by_id[tid].rebar = RebarSpec2D(**v)
        grade = str(attrs.get("grade") or "").strip()
        if grade:
            mkind = str(attrs.get("material_kind") or "").strip()
            if not mkind:
                mkind = "concrete" if grade.upper().startswith("C") else "steel"
            for mt in getattr(m, "materials", []) or []:
                if hasattr(mt, "grade"):
                    mt.grade = grade
                if hasattr(mt, "kind"):
                    mt.kind = mkind

    @property
    def model(self) -> Any:
        if self._model is None:
            self.build()
        return self._model

    @property
    def info(self) -> dict[str, Any]:
        """建造器给的派生量（支座 x、实际索数、索重…）。三维专用。"""
        if self._model is None:
            self.build()
        return self._info or {}

    @property
    def builder_key(self) -> str:
        """建造器键（DEFAULTS/FIELDS 的键），由 kind × dimension 路由得到。"""
        return BUILDERS.get((self.kind, self.dimension), self.kind)

    @property
    def is_3d(self) -> bool:
        return self.dimension == "3d"

    @property
    def solver_kind(self) -> str:
        """实际求解内核键。三维按模型内容判定，与 `solve()` 同一条路由。

        悬臂施工的斜拉桥不挂 `cable_bridge`，走线性阶段内核；成桥斜拉和悬索
        走 `cable_solver`。界面若仍用名义键，会把线性结果藏起来，或把 exe
        名称写成几何非线性求解器。
        """
        if self.kind == "discrete":
            return "discrete"
        if self.is_3d:
            from solver_3d import detect_kind

            return detect_kind(self.model)
        return SOLVER_OF.get((self.kind, self.dimension), "2d")

    def _build_discrete(self):
        """离散机构：声明参数 → DiscreteModel（复用 discrete_nl 构建器）。"""
        from discrete_nl import build_discrete_model

        return build_discrete_model(self.params)

    def _build_beam7(self):
        """七自由度薄壁梁（BEAM7）：约束扭转 / 竖向纯弯的 φ、双力矩算例。

        为什么单独一个建造器而不是把别的桥型改成 BEAM7：
        - 建造器只造**链状**梁：BEAM7 的第 7 自由度是绕杆轴的翘曲率
          φ=dθx/dx，一个节点连 >2 根梁时"翘曲率相不相等"没有物理解释
          （内核在网格上曾因 `uTotal` 越界写而堆损坏 `0xC0000374`，该 bug 已
          修，但**梁格的 BEAM7 语义**仍不是本项目要宣称的能力）；
        - `example_3d_report` 只读顶层 `*CLOAD`，而阶段内核只读 `*STAGE_LOAD`。
          这里造单阶段模型并 `with_top_loads_from_stages()` 双写同一组荷载，
          两个入口读到的是同一份，主解与 φ/B 明细才是同一个基准。

        截面是双轴对称工字形（开口薄壁，约束扭转效应明显）：矩形实心截面
        IW≈0、φ 恒为 0，勾 BEAM7 等于没勾，所以默认不提供那个选择。
        """
        from model_spec_3d import (Boundary3D, Element3D, ElemTypeDef3D,
                                   Material3D, ModelSpec3D, NodalLoad3D,
                                   Node3D, RealConst3D, Stage3D)

        p = self.params
        L = float(p["length"])
        n = max(2, int(p["n_seg"]))
        b = float(p["b"])
        h = float(p["h"])
        tf = float(p["tf"])
        tw = float(p["tw"])
        E = float(p["E"])
        G = float(p["G"])
        if min(b, h, tf, tw) <= 0 or 2 * tf >= h or tw >= b:
            raise ValueError(
                f"BEAM7 工字形尺寸不成立：b={b:g}、h={h:g}、tf={tf:g}、tw={tw:g}"
                "（要求 2·tf < h、tw < b，且都 > 0）")
        h0 = h - tf                      # 翼缘中线距
        A = 2 * b * tf + (h - 2 * tf) * tw
        Iy = (b * h ** 3 - (b - tw) * (h - 2 * tf) ** 3) / 12
        Iz = (2 * tf * b ** 3 + (h - 2 * tf) * tw ** 3) / 12
        J = (2 * b * tf ** 3 + (h - 2 * tf) * tw ** 3) / 3
        # 开口薄壁（双轴对称工字）：Iw = tf·b³·h₀²/24。这是约束扭转的来源。
        iw_auto = tf * b ** 3 * h0 ** 2 / 24.0
        iw = float(p.get("IW") or 0.0) or iw_auto

        nodes = [Node3D(id=i + 1, x=L * i / n, y=0.0, z=0.0)
                 for i in range(n + 1)]
        elements = [Element3D(id=i + 1, etype=1, n1=i + 1, n2=i + 2)
                    for i in range(n)]
        cantilever = p.get("support") != "simple"
        if cantilever:
            # 固端：6 个平动/转动 + 第 7 自由度（φ=0，固端不翘曲）。
            bounds = [Boundary3D(node=1, dofs=(1, 7))]
        else:
            # 简支：两端锁竖向/横向平动与绕杆轴转动，翘曲自由（纯 Saint-Venant
            # 扭转 + 自由翘曲），B 会趋于 0——这是简支梁的物理，不是没算。
            bounds = [
                Boundary3D(node=1, dofs=(1, 4)),
                Boundary3D(node=n + 1, dofs=(2, 4)),
            ]
        torsion = p.get("case") != "bending"
        q = float(p.get("torque") or 0.0) * 1e3
        dof = 4 if torsion else 3                       # 4=绕杆轴扭转，3=竖向
        val = q if torsion else -1.0e4
        # **必须显式写全覆盖 ACTIVE 列表**：内核 `solveModel3DStages` 的 active
        # 标志初值是 0，只按 `st.activate` 置 1——不写 ACTIVE 的阶段**一个单元
        # 都不激活**，主解是全零（没有任何报错），而 `example_3d_report` 读顶层
        # `*CLOAD` 照旧给出 φ/B，于是"报告有数、主解是 0"能同时成立。
        # 早期版本正是踩了这个坑：当时以为"不写 = 全激活"，还因为写 ACTIVE 会
        # 崩溃（内核 `uTotal` 用 array<double,6> 越界写第 7 个分量，堆损坏
        # `0xC0000374`）而选择不写。内核已修（array<double,7>），这里必须写全。
        stages = [Stage3D(id=1,
                          activate=[e.id for e in elements],
                          loads=[NodalLoad3D(node=n + 1, dof=dof, value=val)])]
        kind_txt = "约束扭转" if torsion else "竖向纯弯"
        sup_txt = "悬臂" if cantilever else "简支"
        self._info = {
            "beam7": {
                "A": A, "Iy": Iy, "Iz": Iz, "J": J,
                "IW": iw, "IW_auto": iw_auto,
                "torque": q, "case": kind_txt, "support": sup_txt,
                "n_dof": 7, "chain": True,
            },
        }
        return ModelSpec3D(
            title=f"BEAM7 {kind_txt}{sup_txt}梁 L={L:g} m",
            nodes=nodes,
            # dens=0：不自动计自重，保证「主解」与「φ/B 明细」是同一组荷载。
            materials=[Material3D(id=1, E=E, dens=0.0)],
            reals=[RealConst3D(id=1, A=A, IY=Iy, IZ=Iz, J=J, G=G, IW=iw)],
            etypes=[ElemTypeDef3D(id=1, kind="BEAM7", mat=1, real=1)],
            elements=elements,
            boundaries=bounds,
            stages=stages,
        ).with_top_loads_from_stages()

    def _build_ps_beam(self):
        """一跨梁加一束预应力。简支曲线束的跨中上拱、悬臂直线束的自由端挠度各对得上闭式解。"""
        from model_spec_3d import (
            Boundary3D, Element3D, ElemTypeDef3D, Material3D, ModelSpec3D,
            Lane3D, Node3D, Prestress3D, PrestressLoss3D, RealConst3D, Stage3D,
        )

        p = self.params
        L = float(p["length"])
        n = max(2, int(p.get("n_seg") or 2))
        E = float(p.get("E") or 2.0e11)
        A = float(p.get("A") or 0.01)
        I = float(p.get("I") or 0.01)
        nodes = [Node3D(id=i + 1, x=L * i / n, y=0.0, z=0.0) for i in range(n + 1)]
        elements = [Element3D(id=i + 1, etype=1, n1=i + 1, n2=i + 2) for i in range(n)]
        cantilever = p.get("support") == "cantilever"
        if cantilever:
            # 固端约束全部 6 个自由度。其余节点只锁出平面，竖向和绕 y 转动留着。
            bounds = [Boundary3D(node=1, dofs=(1, 6))]
            for i in range(2, n + 2):
                bounds.append(Boundary3D(node=i, dofs=(2, 2)))
                bounds.append(Boundary3D(node=i, dofs=(4, 4)))
                bounds.append(Boundary3D(node=i, dofs=(6, 6)))
        else:
            bounds = [
                Boundary3D(node=1, dofs=(1, 3)),
                Boundary3D(node=1, dofs=(4, 4)),
                Boundary3D(node=1, dofs=(6, 6)),
                Boundary3D(node=n + 1, dofs=(2, 3)),
                Boundary3D(node=n + 1, dofs=(4, 4)),
                Boundary3D(node=n + 1, dofs=(6, 6)),
            ]
            for i in range(2, n + 1):
                bounds.append(Boundary3D(node=i, dofs=(2, 2)))
                bounds.append(Boundary3D(node=i, dofs=(4, 4)))
                bounds.append(Boundary3D(node=i, dofs=(6, 6)))
        # 分项损失表是 opt-in：留空就走原来的「一个 loss 打包总损失」路径，
        # to_dat() 一个字节都不多写。填了才把束改成 LOSSREF=1，并挂上表。
        loss_json = str(p.get("loss_json") or "").strip()
        loss_table = None
        if loss_json:
            data = json.loads(loss_json)
            if not isinstance(data, dict):
                raise ValueError("分项损失参数 JSON 必须是一个键值对象")
            loss_table = PrestressLoss3D(**data)
        ap_mm2 = float(p.get("Ap_mm2") or 0.0)
        ep_gpa = (195.0 if p.get("Ep_GPa") is None
                  else float(p.get("Ep_GPa")))
        fpk_mpa = (1860.0 if p.get("fpk_MPa") is None
                   else float(p.get("fpk_MPa")))
        if not math.isfinite(ap_mm2) or ap_mm2 < 0.0:
            raise ValueError("Ap_mm2 必须为非负有限数")
        if not math.isfinite(ep_gpa) or ep_gpa <= 0.0:
            raise ValueError("Ep_GPa 必须为正有限数")
        if not math.isfinite(fpk_mpa) or fpk_mpa <= 0.0:
            raise ValueError("fpk_MPa 必须为正有限数")
        tendon = Prestress3D(
            elems=list(range(1, n + 1)),
            P=float(p["P_kN"]) * 1e3,
            e=float(p.get("e") or 0.0),
            s=float(p.get("s") or 0.0),
            loss=1.0 if loss_table else float(p.get("loss") or 1.0),
            loss_ref=1 if loss_table else 0,
            Ap=ap_mm2 * 1e-6,
            fpk=fpk_mpa * 1e6,
        )
        tendon_defs = []
        if ap_mm2 > 0.0:
            from tendon_geometry import TendonDef

            e_val = float(p.get("e") or 0.0)
            tendon_defs.append(TendonDef(
                id="T1", label="全梁束", profile="PARABOLIC",
                x0=0.0, x1=L, y=0.0, z0=e_val, z1=e_val,
                sag=float(p.get("s") or 0.0),
                elems=list(range(1, n + 1)), stage=1, ordinal=1,
                P=float(p["P_kN"]) * 1e3, e=e_val,
                loss=1.0 if loss_table else float(p.get("loss") or 1.0),
                loss_ref=1 if loss_table else 0,
                Ap=ap_mm2 * 1e-6, Ep=ep_gpa * 1e9, fpk=fpk_mpa * 1e6,
            ))
        stages = [Stage3D(id=1, activate=list(range(1, n + 1)), prestress=[tendon])]
        dphis = [float(x) for x in (p.get("creep_dphis") or [])]
        if not dphis and float(p.get("creep_dphi") or 0.0):
            dphis = [float(p["creep_dphi"])]
        for i, dphi in enumerate(dphis, start=2):
            if dphi:
                stages.append(Stage3D(id=i, creep_dphi=dphi))
        if float(p.get("creep_rh") or 0.0) > 0.0:
            t0 = float(p.get("creep_t0") or 7.0)
            stages[0].time = t0
            t_end = p.get("creep_t_end")
            if t_end:
                stages.append(Stage3D(id=len(stages) + 1, time=float(t_end)))
        lane_q = float(p.get("lane_q_kNpm") or 0.0)
        impact = float(p.get("lane_impact") or 1.0)
        lanes = []
        if p.get("lane_code") == "JTG_D60":
            # qk、Pk 由内核按跨径填写。冲击只在句子写了系数时乘上。
            lanes.append(Lane3D(
                nodes=[nd.id for nd in nodes], code="JTG_D60", dof=3,
                impact=impact))
        elif lane_q:
            # 正值向下。内核里沿 +z 为正，所以均布写成负号。
            lanes.append(Lane3D(
                nodes=[nd.id for nd in nodes], q=-lane_q * 1e3, p=0.0, dof=3,
                impact=impact))
        return ModelSpec3D(
            title="预应力悬臂梁" if cantilever else "预应力简支梁",
            nodes=nodes,
            materials=[Material3D(id=1, E=E, dens=float(p.get("dens") or 2500.0))],
            reals=[RealConst3D(id=1, A=A, IY=I, IZ=I, J=max(I * 0.01, 1e-6), G=E / 2.6)],
            etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
            elements=elements,
            boundaries=bounds,
            stages=stages,
            tendons=tendon_defs,
            prestress_losses={1: loss_table} if loss_table else {},
            creep_phi=float(p.get("creep_phi") or 0.0),
            creep_chi=float(p.get("creep_chi") or 0.8),
            creep_t0=float(p.get("creep_t0") or 7.0),
            creep_rh=float(p.get("creep_rh") or 0.0),
            creep_h=float(p.get("creep_h") or 0.0),
            creep_fcm=float(p.get("creep_fcm") or 0.0),
            shrinkage_ts=float(p.get("shrinkage_ts") or 0.0),
            shrinkage_ecs=float(p.get("shrinkage_ecs") or 0.0),
            lanes=lanes,
        )

    def _build_beam(self) -> ModelSpec:
        p = self.params
        shape = p.get("shape", "rectangular")
        h = float(p["h"])
        b = h if shape == "circular" else float(p["b"])
        tw = float(p["tw"]) if p.get("tw") else None
        tf = float(p["tf"]) if p.get("tf") else None
        E, rho = MATERIALS.get(p.get("material", "钢材 Q345"), MATERIALS["钢材 Q345"])
        loads = [Load(**{k: v for k, v in ld.items() if k in
                         ("type", "value", "start", "end", "position")})
                 for ld in p.get("loads", [])]
        supports = ([Support(**s) for s in p["supports"]]
                    if p.get("supports") else [])
        return ModelSpec(
            name=p.get("name", "未命名模型"),
            length=float(p["length"]),
            n_spans=int(p["n_spans"]),
            supports=supports,
            loads=loads,
            section=Section(shape=shape, h=h, b=b, tw=tw, tf=tf),
            material_name=p.get("material", "钢材 Q345"),
            E=E,
            rho=rho,
        )

    def _gravity(self) -> float:
        return -9.81 if self.params.get("self_weight", True) else 0.0

    def _build_arch(self):
        from bridge_spec import ElemKind, build_arch_bridge

        p = self.params
        kind = ElemKind.CABLE if p.get("hanger_kind") == "CABLE" else ElemKind.TRUSS
        return build_arch_bridge(
            span=float(p["span"]), rise=float(p["rise"]),
            n_hanger=int(p["n_hanger"]),
            material=p.get("material", "钢材 Q345"),
            udl_kN=float(p.get("udl", 0.0) or 0.0),
            point_kN=float(p.get("point", 0.0) or 0.0),
            hanger_kind=kind, gravity=self._gravity(),
        )

    def _build_truss(self):
        from bridge_spec import build_truss_bridge

        p = self.params
        return build_truss_bridge(
            span=float(p["span"]), n_panel=int(p["n_panel"]),
            depth=float(p["depth"]),
            material=p.get("material", "钢材 Q345"),
            node_load_kN=float(p.get("node_load", 0.0) or 0.0),
            gravity=self._gravity(),
        )

    def _build_truss_3d(self):
        """三维空间桁架桥：两片竖向 Warren 桁架 + 上下弦横向联系。

        纯 TRUSS 单元（节点只有 3 平动自由度），`cable_bridge=None` 让
        `detect_kind` 落到 grillage3d 线性阶段内核。弦杆轴力内核不直接输出，
        由位移反算（N=EA·ΔL/L），见 verify_truss_3d.py。
        """
        from truss_3d import build_truss_3d

        p = self.params
        E, dens = MATERIALS.get(p.get("material", "钢材 Q345"), (2.06e11, 7850.0))
        model, info = build_truss_3d(
            span=float(p["span"]), n_panel=int(p["n_panel"]),
            depth=float(p["depth"]), width=float(p["width"]),
            A_chord_mm2=float(p["A_chord"]), A_diag_mm2=float(p["A_diag"]),
            A_lat_mm2=float(p["A_lat"]),
            q_deck=float(p["q_deck"]) * 1e3,
            E_steel=E, dens_steel=dens,
            lane_code="JTG_D60" if p.get("lane", False) else "",
        )
        self._info = dict(info)
        return model

    def _build_beam_bridge(self):
        from bridge_spec import build_beam_bridge

        p = self.params
        lifecycle = parse_stage_lifecycle(
            str(p.get("stage_lifecycle_json") or ""))
        raw_profile = str(p.get("stage_tension_profile_json") or "").strip()
        raw_age_creep = str(p.get("age_creep_json") or "").strip()
        raw_unloads = str(p.get("stage_unloads_json") or "").strip()
        return build_beam_bridge(
            span=float(p["span"]), n_spans=int(p["n_spans"]),
            shape=p.get("shape", "box"), h=float(p["h"]), b=float(p["b"]),
            material=p.get("material", "钢材 Q345"),
            udl_kN=float(p.get("udl", 0.0) or 0.0),
            point_kN=float(p.get("point", 0.0) or 0.0),
            gravity=self._gravity(),
            staged=bool(p.get("staged", False)),
            q2_kN=float(p.get("q2_kN", 0.0) or 0.0),
            stage_tension_kN=float(p.get("stage_tension_kN", 0.0) or 0.0),
            stage_tension_e=float(p.get("stage_tension_e", 0.0) or 0.0),
            stage_tension_F=float(p.get("stage_tension_F") or 0.0),
            stage_tension_profile=(raw_profile or None),
            stage_tension_loss=float(p.get("stage_tension_loss", 1.0) or 1.0),
            stage_tension_Ap_mm2=float(p.get("stage_tension_Ap_mm2") or 0.0),
            stage_tension_Ep_GPa=(
                195.0 if p.get("stage_tension_Ep_GPa") is None
                else float(p.get("stage_tension_Ep_GPa"))),
            stage_tension_fpk_MPa=(
                1860.0 if p.get("stage_tension_fpk_MPa") is None
                else float(p.get("stage_tension_fpk_MPa"))),
            lane=bool(p.get("lane", False)),
            creep_rh=float(p.get("creep_rh") or 0.0),
            creep_h=float(p.get("creep_h") or 0.0),
            creep_fcm=float(p.get("creep_fcm") or 0.0),
            creep_t0=float(p.get("creep_t0") or 7.0),
            creep_t_end=float(p.get("creep_t_end") or 0.0),
            shrinkage_ts=float(p.get("shrinkage_ts") or 0.0),
            age_creep=(raw_age_creep or None),
            stage_lifecycle=lifecycle,
            stage_unloads=(raw_unloads or None),
        )

    def _build_grillage3d(self):
        from grillage_3d import build_box_grillage_3d

        p = self.params
        lane_ys = _parse_lane_ys_text(str(p.get("lane_ys") or ""))
        raw_lane_impacts = str(p.get("lane_impacts") or "").strip()
        lane_impacts = (_parse_lane_impacts_text(raw_lane_impacts)
                        if raw_lane_impacts else [])
        stage_times = _parse_stage_times_text(str(p.get("stage_time_days") or ""))
        raw_loss = str(p.get("stage_loss_json") or "").strip()
        loss_table = None
        if raw_loss:
            from model_spec_3d import PrestressLoss3D

            try:
                obj = json.loads(raw_loss)
            except Exception as e:                   # noqa: BLE001
                raise ValueError(f"stage_loss_json JSON 解析失败：{e}") from e
            if not isinstance(obj, dict):
                raise ValueError("stage_loss_json 必须是 JSON 对象")
            loss_table = PrestressLoss3D(**obj)
        lifecycle = parse_stage_lifecycle(
            str(p.get("stage_lifecycle_json") or ""))
        raw_profile = str(p.get("stage_tension_profile_json") or "").strip()
        raw_releases = str(p.get("releases_json") or "").strip()
        raw_age_creep = str(p.get("age_creep_json") or "").strip()
        raw_unloads = str(p.get("stage_unloads_json") or "").strip()
        raw_elem_loads = str(p.get("stage_elem_loads_json") or "").strip()
        raw_gravity = str(p.get("stage_gravity_json") or "").strip()
        raw_self_weights = str(p.get("stage_self_weights_json") or "").strip()
        raw_temperature = str(p.get("stage_temperature_json") or "").strip()
        raw_element_temperatures = str(
            p.get("stage_element_temperatures_json") or "").strip()
        creep_chi_raw = p.get("creep_chi")
        creep_chi = 0.8 if creep_chi_raw is None else float(creep_chi_raw)
        return build_box_grillage_3d(
            spans=(float(p["sp1"]), float(p["sp2"]), float(p["sp1"])),
            B=float(p["B"]), h=float(p["h"]),
            tf=float(p["tf"]), tw=float(p["tw"]),
            n_lines=int(p.get("n_lines", 3)),
            panel=float(p["panel"]),
            q_deck=float(p["q"]) * 1e3,
            staged=bool(p.get("staged", True)),
            stage_times_days=(stage_times or None),
            stage_tension_kN=float(p.get("stage_tension_kN") or 0.0),
            stage_tension_e=float(p.get("stage_tension_e") or 0.0),
            stage_tension_loss=float(p.get("stage_tension_loss") or 1.0),
            stage_tension_loss_table=loss_table,
            stage_tension_s=float(p.get("stage_tension_s") or 0.0),
            stage_tension_profile=(raw_profile or None),
            stage_tension_Ap_mm2=float(p.get("stage_tension_Ap_mm2") or 0.0),
            stage_tension_Ep_GPa=(
                195.0 if p.get("stage_tension_Ep_GPa") is None
                else float(p.get("stage_tension_Ep_GPa"))),
            stage_tension_fpk_MPa=(
                1860.0 if p.get("stage_tension_fpk_MPa") is None
                else float(p.get("stage_tension_fpk_MPa"))),
            lane_code="JTG_D60" if p.get("lane", True) else "",
            lane_ys=lane_ys if lane_ys else None,
            lane_impacts=(lane_impacts
                          if (p.get("lane", True) and lane_impacts) else None),
            stage_lifecycle=lifecycle,
            releases=raw_releases or None,
            creep_phi=float(p.get("creep_phi") or 0.0),
            creep_chi=creep_chi,
            shrinkage_ecs=float(p.get("shrinkage_ecs") or 0.0),
            age_creep=(raw_age_creep or None),
            stage_unloads=(raw_unloads or None),
            stage_elem_loads=(raw_elem_loads or None),
            stage_gravity=(raw_gravity or None),
            stage_self_weights=(raw_self_weights or None),
            stage_temperature=(raw_temperature or None),
            stage_element_temperatures=(raw_element_temperatures or None),
        )

    def _build_cable_stayed(self):
        from cable_stayed_3d import build_cable_stayed_3d

        p = self.params
        model, info = build_cable_stayed_3d(
            main_span=float(p["Lm"]), side_span=float(p["Ls"]),
            tower_height=float(p["Ht"]), n_cable=int(p["n"]),
            panel=float(p.get("panel", 8.0)),
            B=float(p["B"]), h=float(p["h"]),
            tower_b=float(p.get("tower_b", 3.0)),
            tower_h=float(p.get("tower_h", 4.5)),
            q_deck=float(p["q"]) * 1e3,
            q2_deck=float(p.get("q2_deck", 0.0) or 0.0) * 1e3,
            cable_area_mm2=float(p["A"]),
            method=str(p.get("method", "DECK")),
            min_tension_fraction=float(p.get("mint", 0.02) or 0.02),
            nl_steps=int(p.get("nl_steps", 3) or 3),
            newton=int(p.get("newton", 30) or 30),
            max_iter=int(p.get("max_iter", 20) or 20),
            staged=bool(p.get("staged", False)),
            retune=bool(p.get("retune", True)),
            system=str(p.get("system") or "semi"),
            creep_rh=float(p.get("creep_rh") or 0.0),
            creep_h=float(p.get("creep_h") or 0.0),
            creep_fcm=float(p.get("creep_fcm") or 0.0),
            shrinkage_ts=float(p.get("shrinkage_ts") or 0.0),
            cycle_days=float(p.get("cycle_days") or 7.0),
            load_age_days=float(p.get("load_age_days") or 7.0),
        )
        if int(p.get("cable_planes") or 1) == 2 and self.is_3d:
            from dual_plane_3d import mirror_to_dual_plane

            # release_deck_torsion=True：单索面为消机构给每个主梁节点挂的
            # (4,4) 扭转定位，镜像后变成"把双索面格栅的扭转锁成 ∞"
            # （同一偏载差异挠度 0.29 mm vs 44.6 mm）。双索面有横梁提供
            # 扭转路径，必须解除；对称恒载下与旧口径逐位相同，故不留旧口径。
            model, info = mirror_to_dual_plane(
                model, info, B=float(p["B"]), kind="cable_stayed",
                half_real_ids=(1, 2), release_deck_torsion=True,
                # 塔柱横撑：双索面把塔柱镜像成**两根独立柱**，若不互联，
                # 这两根柱在横向只靠索面牵连，与真实 A 形/门形塔差一个构件。
                # `tower_strut_count` 按塔的实际节点标高**等分**取 n 道
                # （含塔顶），不依赖建造器的塔分段数（写死高度比会命中不了）。
                tower_strut_count=_tower_strut_count_of(p),
                strut_self_weight=bool(p.get("strut_self_weight", True)),
                tower_strut_box=_box_parts_of(p, "tower_strut",
                                              ("b", "h", "tf", "tw")),
                cross_box=_cross_box_of(p), cross_spacing=_cross_spacing_of(p),
                cross_deck=_cross_deck_of(p),
            )
        # 派生量挂在外壳上：界面要支座 x 才能画红虚线，而 pydantic 契约里
        # 不该出现这种"只给界面用"的字段。
        self._info = dict(info)
        self._info["fpu"] = float(p.get("fpu", 1860.0)) * 1e6
        return model

    def _build_suspension(self):
        """悬索桥：主缆线形由恒载决定，建造器只给初值，真线形由内核找形。

        界面这一层不预设边跨：`Ls = 0` 交给建造器按体系取——自锚式取使
        锚点 V=0 的平衡边跨（√(2HΔz/q)），地锚式取 1/3 主跨。若在这里写死
        一个默认值，自锚式会被随手填的数把梁端拔起来，而算出来的位移、
        索力全都"正常"，只有梁端支反力是负的。
        """
        from suspension_3d import build_suspension_3d

        p = self.params
        n_sag = float(p.get("sag", 10.0))
        # 车道折减系数：车道数变了但折减系数仍是 3 车道默认值时，按
        # JTG D60 表 4.3.1-5 自动跟正（UI 只改车道数不会联动折减系数）。
        _lc = int(p.get("lane_count", 3))
        _lr = float(p.get("lane_reduction", 0.78))
        if _lc != 3 and abs(_lr - 0.78) < 1e-9:
            _lr = _LANE_REDUCTION.get(_lc, _lr)
        model, info = build_suspension_3d(
            system=str(p.get("system", "EARTH")).upper(),
            main_span=float(p["Lm"]),
            side_span=float(p.get("Ls", 0.0) or 0.0),
            sag_ratio=(1.0 / n_sag) if n_sag > 0 else 0.10,
            clearance=float(p.get("clear", 5.0)),
            panel=float(p.get("panel", 10.0)),
            side_hangers=bool(p.get("sh", True)),
            B=float(p["B"]), h=float(p["h"]),
            tf=float(p.get("tf", 0.028)), tw=float(p.get("tw", 0.020)),
            tower_b=float(p.get("tower_b", 3.0)),
            tower_h=float(p.get("tower_h", 4.0)),
            n_tower_seg=int(p.get("tp", 6)),
            q_deck=float(p["q"]) * 1e3,
            q2_deck=float(p.get("q2_deck", 0.0) or 0.0) * 1e3,
            main_area_mm2=float(p.get("A", 60000.0)),
            hanger_area_mm2=float(p.get("Ah", 3000.0)),
            erection=bool(p.get("erection", False)),
            erection_panels=int(p.get("erection_panels", 2)),
            lane_count=_lc,
            lane_reduction=_lr,
            # 索鞍顶推（opt-in）：自然语言识别的 Δ 与分级顶推序列接入建造器。
            # 缺省时这两个键不在 p 中，传 None/0 → 建造器走原路径零污染。
            saddle_jack_dx=float(p.get("saddle_jack_dx", 0.0) or 0.0),
            jack_stages=(list(p["jack_stages"])
                         if p.get("jack_stages") is not None else None),
        )
        if int(p.get("cable_planes") or 1) == 2 and self.is_3d:
            from dual_plane_3d import mirror_to_dual_plane

            # 与斜拉桥同一口径：双索面解除主梁 (4,4) 扭转定位（见上）。
            model, info = mirror_to_dual_plane(
                model, info, B=float(p["B"]), kind="suspension",
                half_real_ids=(1, 2), release_deck_torsion=True,
                # 与斜拉同一口径（见上）：双索面的两肢塔柱必须互联。
                tower_strut_count=_tower_strut_count_of(p),
                strut_self_weight=bool(p.get("strut_self_weight", True)),
                tower_strut_box=_box_parts_of(p, "tower_strut",
                                              ("b", "h", "tf", "tw")),
                cross_box=_cross_box_of(p), cross_spacing=_cross_spacing_of(p),
                cross_deck=_cross_deck_of(p),
            )
        self._info = dict(info)
        self._info["fpu"] = float(p.get("fpu", 1770.0)) * 1e6
        return model

    def _build_combo(self):
        """斜拉-悬索协作体系：复用悬索主体 + 塔顶斜拉索（``combo_3d.py``）。

        参数映射与 `_build_suspension()` 完全一致（kind 仍是 suspension，
        12 格 BUILDERS 不变），§3.7 协作参数从 params 读取。建造器必置
        ``cooperative=True``，求解器据此路由到第 5 键 combo；缺省参数仍按
        规格转写口径建协作体系，不静默降级成单体系悬索/斜拉。
        """
        from combo_3d import build_combo_3d

        p = self.params
        n_sag = float(p.get("sag", 10.0))
        _lc = int(p.get("lane_count", 3))
        _lr = float(p.get("lane_reduction", 0.78))
        if _lc != 3 and abs(_lr - 0.78) < 1e-9:
            _lr = _LANE_REDUCTION.get(_lc, _lr)
        tr = p.get("tower_height_ratio")
        model, info = build_combo_3d(
            main_span=float(p["Lm"]),
            susp_fraction=float(p.get("susp_fraction", 0.5)),
            side_stay_ratio=float(p.get("side_stay_ratio", 0.5)),
            tower_height_ratio=(float(tr) if tr not in (None, "", 0.0) else None),
            plane_count=int(p.get("plane_count", 1)),
            coop_boundary_node=int(p.get("coop_boundary_node", 0) or 0),
            stay_per_side=int(p.get("stay_per_side", 1)),
            # 界面以 kN 为单位，建造器契约是 N
            stay_tension_main=float(p.get("stay_tension_main", 2000.0)) * 1e3,
            stay_tension_side=float(p.get("stay_tension_side", 3000.0)) * 1e3,
            # 透传悬索主体参数（与 _build_suspension 同一套映射）
            system=str(p.get("system", "EARTH")).upper(),
            side_span=float(p.get("Ls", 0.0) or 0.0),
            sag_ratio=(1.0 / n_sag) if n_sag > 0 else 0.10,
            clearance=float(p.get("clear", 5.0)),
            panel=float(p.get("panel", 10.0)),
            side_hangers=bool(p.get("sh", True)),
            B=float(p["B"]), h=float(p["h"]),
            tf=float(p.get("tf", 0.028)), tw=float(p.get("tw", 0.020)),
            tower_b=float(p.get("tower_b", 3.0)),
            tower_h=float(p.get("tower_h", 4.0)),
            n_tower_seg=int(p.get("tp", 6)),
            q_deck=float(p["q"]) * 1e3,
            q2_deck=float(p.get("q2_deck", 0.0) or 0.0) * 1e3,
            main_area_mm2=float(p.get("A", 60000.0)),
            hanger_area_mm2=float(p.get("Ah", 3000.0)),
            erection=bool(p.get("erection", False)),
            erection_panels=int(p.get("erection_panels", 2)),
            lane_count=_lc,
            lane_reduction=_lr,
            saddle_jack_dx=float(p.get("saddle_jack_dx", 0.0) or 0.0),
            jack_stages=(list(p["jack_stages"])
                         if p.get("jack_stages") is not None else None),
        )
        self._info = dict(info)
        self._info["fpu"] = float(p.get("fpu", 1770.0)) * 1e6
        return model

    def _build_cable_stayed_2d(self):
        """2D 平面斜拉桥：主梁降成一条梁线、扇形索面压进 x-y 平面。

        与三维共用工程参数（Lm/Ls/Ht/n/q/A），但走 2D 内核（NONLINEAR，
        CABLE 以 ISTRN 预张）。塔梁固结体系，悬臂施工 + 逐段张拉可选。
        """
        from bridge_spec import build_cable_stayed_2d

        p = self.params
        return build_cable_stayed_2d(
            main_span=float(p["Lm"]), side_span=float(p["Ls"]),
            tower_height=float(p["Ht"]), n_cable=int(p["n"]),
            h=float(p["h"]), B=float(p["B"]),
            tf=float(p.get("tf", 0.28)), tw=float(p.get("tw", 0.45)),
            tower_b=float(p.get("tower_b", 3.0)),
            tower_h=float(p.get("tower_h", 4.5)),
            tower_below=float(p.get("tower_below", 8.0)),
            anchor_low=float(p.get("anchor_low", 0.55)),
            q_kN=float(p["q"]),
            q2_kN=float(p.get("q2_deck", 0.0) or 0.0),
            cable_area_mm2=float(p["A"]),
            staged=bool(p.get("staged", False)),
            lane=bool(p.get("lane", False)),
            creep_rh=float(p.get("creep_rh") or 0.0),
            creep_h=float(p.get("creep_h") or 0.0),
            creep_fcm=float(p.get("creep_fcm") or 0.0),
            creep_t0=float(p.get("load_age_days") or p.get("creep_t0") or 7.0),
            creep_t_end=float(p.get("creep_t_end") or 0.0),
            shrinkage_ts=float(p.get("shrinkage_ts") or 0.0),
            load_age_days=float(p.get("load_age_days") or 7.0),
            cycle_days=float(p.get("cycle_days") or 7.0),
        )

    def _build_suspension_2d(self):
        """2D 平面悬索桥：单跨双塔，主缆按抛物线初值、恒载水平力 H=qL²/8f 以
        ISTRN 预张。只做成桥态一次静力（无施工阶段/车道数，见 DEFAULTS 说明）。
        """
        from bridge_spec import build_suspension_2d

        p = self.params
        n_sag = float(p.get("sag", 10.0))
        return build_suspension_2d(
            system=str(p.get("system", "EARTH")).upper(),
            main_span=float(p["Lm"]),
            side_span=float(p.get("Ls", 0.0) or 0.0),
            sag_ratio=(1.0 / n_sag) if n_sag > 0 else 0.10,
            clearance=float(p.get("clear", 5.0)),
            panel=float(p.get("panel", 10.0)),
            side_hangers=bool(p.get("sh", True)),
            h=float(p["h"]), B=float(p["B"]),
            tf=float(p.get("tf", 0.028)), tw=float(p.get("tw", 0.020)),
            tower_b=float(p.get("tower_b", 3.0)),
            tower_h=float(p.get("tower_h", 4.0)),
            n_tower_seg=int(p.get("tp", 6)),
            q_kN=float(p["q"]),
            main_area_mm2=float(p.get("A", 60000.0)),
            hanger_area_mm2=float(p.get("Ah", 3000.0)),
            lane=bool(p.get("lane", False)),
        )

    def _build_arch_3d(self):
        """大跨钢箱拱桥（拱肋分段吊装 + 斜拉扣索辅助 + 合拢 + 吊杆主梁 + 铺装）。

        与 cable_stayed 的 staged 模式同一条链：建造器不挂 `cable_bridge`，
        `detect_kind` 落到线性阶段内核（grillage3d），施工序列由 `*STAGE` 承载，
        临时扣索按 `TENSION=` 目标索力张拉、合拢后 `DEACTIVE` 拆除。
        """
        from arch_3d import build_arch_3d

        p = self.params
        model, info = build_arch_3d(
            span=float(p["span"]), rise=float(p["rise"]),
            n_seg_half=int(p["n_seg_half"]),
            arch_h=float(p["arch_h"]), arch_b=float(p["arch_b"]),
            arch_tf=float(p["arch_tf"]), arch_tw=float(p["arch_tw"]),
            deck_h=float(p["deck_h"]), deck_b=float(p["deck_b"]),
            deck_tf=float(p.get("deck_tf", 0.03)),
            deck_tw=float(p.get("deck_tw", 0.022)),
            hanger_area_mm2=float(p["hanger_area_mm2"]),
            cable_area_mm2=float(p["cable_area_mm2"]),
            cable_fpu=float(p.get("cable_fpu", 1860.0)) * 1e6,
            q_deck=float(p["q_deck"]) * 1e3,
            q2_deck=float(p.get("q2_deck", 0.0) or 0.0) * 1e3,
            lane_code="JTG_D60" if p.get("lane", False) else "",
        )
        if int(p.get("cable_planes") or 1) == 2 and self.is_3d:
            from dual_plane_3d import mirror_to_dual_plane

            # 拱桥双索面必须带拱肋横撑（`rib_braces`）：两片拱肋之间没有
            # 横向联系时，(2,2) 平面外定位与主梁 (4,4) 扭转定位都得留着，
            # 那是"两片互不联系的平行拱肋"而不是拱桥——F3 曾把这条登记
            # 在案，本条把它补上。横撑截面是构造假定（A≈0.19 m²），
            # 真实设计须按图纸改 `rib_brace_box`（登记为未完成项）。
            _ab, _ah = float(p["arch_b"]), float(p["arch_h"])
            model, info = mirror_to_dual_plane(
                model, info, B=float(p["deck_b"]), kind="arch_3d",
                half_real_ids=(1,),
                rib_braces=bool(p.get("rib_braces", True)),
                rib_brace_step=int(p.get("rib_brace_step", 1) or 1),
                rib_brace_box=(_rib_brace_box_of(p)
                               or (0.5 * _ab, 0.4 * _ah, 0.020, 0.016)),
                release_deck_torsion=bool(p.get("rib_braces", True)),
                cross_box=_cross_box_of(p), cross_spacing=_cross_spacing_of(p),
                cross_deck=_cross_deck_of(p),
                rib_brace_form=str(p.get("rib_brace_form") or "single"),
                rib_brace_diag_box=(None if p.get("rib_brace_diag_box") is None
                                    else tuple(p["rib_brace_diag_box"])),
            )
        self._info = dict(info)
        self._info["fpu"] = float(p.get("cable_fpu", 1860.0)) * 1e6
        return model

    def _build_beam_arch(self):
        """梁拱 / 拱梁组合（线性共同受力，``beam_arch_3d.py``）。

        复用 arch kind + arch_3d 建造键（BUILDERS 仍 12 格），不新增内核键、
        不写 ``[COOPERATIVE]`` 段。``arch_type`` 由 params 切换系杆拱自锚 /
        拱梁外部推力；界面 q_deck / q2_deck 单位 kN/m，建造器契约 N/m。
        """
        from beam_arch_3d import build_beam_arch_3d, TIED_ARCH

        p = self.params
        model, info = build_beam_arch_3d(
            span=float(p["span"]), rise=float(p["rise"]),
            n_seg_half=int(p.get("n_seg_half", 8)),
            arch_type=str(p.get("arch_type", TIED_ARCH)).upper(),
            arch_h=float(p["arch_h"]), arch_b=float(p["arch_b"]),
            arch_tf=float(p["arch_tf"]), arch_tw=float(p["arch_tw"]),
            deck_h=float(p["deck_h"]), deck_b=float(p["deck_b"]),
            deck_tf=float(p.get("deck_tf", 0.03)),
            deck_tw=float(p.get("deck_tw", 0.022)),
            hanger_area_mm2=float(p["hanger_area_mm2"]),
            q_deck=float(p["q_deck"]) * 1e3,
            q2_deck=float(p.get("q2_deck", 0.0) or 0.0) * 1e3,
            lane_code="JTG_D60" if p.get("lane", False) else "",
            title=str(p.get("title") or ""),
        )
        self._info = dict(info)
        return model

    # ------------------------------------------------------------ 校验

    def validate(self) -> list[str]:
        """返回中文问题列表；空列表表示可以安全求解。**不抛异常**。"""
        errs: list[str] = []
        # 两类组合体系已放行：斜拉-悬索协作（combo_kind=STAY_SUSP →
        # combo_3d.py + 第 5 求解键 combo）、梁拱/拱梁组合（combo_kind=
        # BEAM_ARCH → beam_arch_3d.py + 既有线性 3D 内核）。其余组合体系
        # 仍拦在参数校验层，不静默按单一体系求解。
        if (self.params.get("combo_system")
                and self.params.get("combo_kind") not in ("STAY_SUSP", "BEAM_ARCH")):
            return [COMBO_SYSTEM_MSG]
        # 逐跨张拉的参数问题先给中文提示：建造器也会硬拦，但若等它抛出来，
        # 界面只会看到一句「模型参数不完整或非法」，看不出是哪个控件填错了。
        if self.builder_key == "beam_bridge":
            early = self._bridge_param_checks()
            if early:
                return early
        if self.builder_key == "grillage3d":
            early = self._grillage3d_release_checks()
            if early:
                return early
            early = self._grillage3d_tension_checks()
            if early:
                return early
            early = self._grillage3d_creep_checks()
            if early:
                return early
            early = self._grillage3d_unload_checks()
            if early:
                return early
            early = self._grillage3d_elem_load_checks()
            if early:
                return early
            early = self._grillage3d_gravity_checks()
            if early:
                return early
            early = self._grillage3d_temperature_checks()
            if early:
                return early
        # 分项损失 JSON 先给中文诊断：等建造器抛出来，界面只会看到一句
        # 「模型参数不完整或非法」，看不出是哪个键写错了。
        if self.builder_key == "ps_beam":
            raw = str(self.params.get("loss_json") or "").strip()
            if raw:
                try:
                    obj = json.loads(raw)
                except Exception as e:
                    return [f"分项损失参数 JSON 解析失败：{e}"]
                if not isinstance(obj, dict):
                    return ["分项损失参数 JSON 必须是一个键值对象"]
                from model_spec_3d import PrestressLoss3D
                unknown = sorted(set(obj) - set(PrestressLoss3D.model_fields))
                if unknown:
                    return ["分项损失参数有未知键：" + "、".join(unknown)
                            + f"；可用键：{'、'.join(PrestressLoss3D.model_fields)}"]
                if not obj.get("sigma_con"):
                    return ["分项损失参数缺少 sigma_con（张拉控制应力，Pa）"]
            try:
                ap = float(self.params.get("Ap_mm2") or 0.0)
                ep = (195.0 if self.params.get("Ep_GPa") is None
                      else float(self.params.get("Ep_GPa")))
                fpk = (1860.0 if self.params.get("fpk_MPa") is None
                       else float(self.params.get("fpk_MPa")))
            except (TypeError, ValueError):
                return ["钢束 Ap / Ep / fpk 必须是有限数值"]
            psc_errs: list[str] = []
            if not math.isfinite(ap) or ap < 0.0:
                psc_errs.append("钢束面积 Ap 必须为非负有限数")
            if not math.isfinite(ep) or ep <= 0.0:
                psc_errs.append("钢束 Ep 必须为正有限数")
            if not math.isfinite(fpk) or fpk <= 0.0:
                psc_errs.append("钢束 fpk 必须为正有限数")
            if psc_errs:
                return psc_errs
        try:
            self.build()
        except Exception as e:                       # 参数缺失/类型错
            return [f"模型参数不完整或非法：{e}"]

        if self.kind == "discrete":
            # 离散机构：校验是 DiscreteModel 的维度/引用完整性（无桥梁结构校验）。
            return self._model.validate_model()

        if self.builder_key == "ps_beam":
            p = self.params
            if float(p.get("length") or 0) <= 0:
                errs.append("跨度必须大于 0")
            if float(p.get("P_kN") or 0) <= 0:
                errs.append("张拉力必须大于 0")
            loss = float(p.get("loss") or 0)
            if not 0 < loss <= 1:
                errs.append("预应力有效系数必须在 (0, 1]")
            if str(p.get("loss_json") or "").strip() and loss != 1.0:
                errs.append("启用分项损失表时，「有效系数」必须留 1.0"
                            "（LOSS 与 LOSSREF 互斥）")
            errs.extend(self.warnings_3d())
        elif self.kind == "beam":
            m: ModelSpec = self._model
            if m.length <= 0:
                errs.append("跨度必须大于 0")
            if m.section.h <= 0 or m.section.b <= 0:
                errs.append("截面高度/宽度必须大于 0")
            for i, ld in enumerate(m.loads, 1):
                if not math.isfinite(ld.value):
                    errs.append(f"荷载 {i} 的数值非法")
                if ld.type == "point" and ld.position is None:
                    errs.append(f"集中力 {i} 缺少作用位置")
                if ld.type == "udl" and ld.end is not None and ld.start is not None:
                    if ld.end <= ld.start:
                        errs.append(f"均布荷载 {i} 的区间无效（终点 ≤ 起点）")
            if not m.supports:
                errs.append("没有支座（结构会是机构）")
        elif self.is_3d:
            errs = self._param_checks_3d() + self.warnings_3d()
        elif self.kind in ("cable_stayed", "suspension"):
            # 2D 索承体系：参数量级检查沿用三维的 Lm/sag/A 分支，但模型自洽校验
            # 走 2D 的 validate_model（三维的 warnings_3d 引用完整性不适用）。
            errs = self._param_checks_3d() + self._model.validate_model()
        else:
            errs = self._bridge_param_checks() + self._model.validate_model()
        return errs

    def warnings_3d(self) -> list[str]:
        """三维模型的引用完整性硬错误（`validate_model_3d` 的第一返回值）。

        与 `validate()` 分开：界面要在求解前拦错误、同时把提示折叠起来，
        两件事不该挤在一个列表里靠数个数来区分。

        离散机构虽然挂在 3d 维度下（节点 id/x/y/z、dof 1~6），但模型是
        `DiscreteModel`，没有 materials/sections 等桥梁字段。它的完整性校验
        已在 `validate()` 里走 `validate_model()`，这里短路返回空，避免把
        `DiscreteModel` 喂给 `validate_model_3d` 触发 AttributeError。
        """
        if self.kind == "discrete":
            return []
        from model_spec_3d import validate_model_3d

        errs, _ = validate_model_3d(self.model)
        return list(errs)

    def hints_3d(self) -> list[str]:
        """三维模型的"可以算但建议看一眼"提示。"""
        if self.kind == "discrete":
            # 离散机构是集中参数系统，无桥梁那种"可算但建议看一眼"提示。
            return []
        from model_spec_3d import validate_model_3d

        _, warns = validate_model_3d(self.model)
        return list(warns)

    def _param_checks_3d(self) -> list[str]:
        """三维参数量级检查。

        与二维桥型同样的道理：`validate_model_3d()` 查的是"节点/单元表自洽"，
        拦不住"塔高写成 6000 m"这种几何自洽但物理荒谬的参数。
        """
        p = self.params
        e: list[str] = []
        # 双索面已作为 opt-in 几何开关接入（2 / 3 维建造器均可），不再拒绝。
        # 仅写「双索面」不切 3d：2d 平面模型没有横向维，仍按单索面计算。
        _cpl = int(p.get("cable_planes") or 1)
        if _cpl not in (1, 2):
            e.append("cable_planes 只能是 1（单索面）或 2（双索面）")
        if p.get("system_conflict"):
            e.append("悬臂施工与半漂浮成桥不能写在同一次计算里。"
                     "内核不能在合拢后解除塔梁临时固结。"
                     "请只保留一种体系：悬臂施工按塔梁固结贯穿全程，"
                     "或单独计算半漂浮成桥。")

        def pos(key: str, label: str) -> float:
            v = p.get(key)
            if not isinstance(v, (int, float)) or isinstance(v, bool) or v <= 0:
                e.append(f"{label}必须为正数")
                return 0.0
            return float(v)

        if self.builder_key == "grillage3d":
            sp1 = pos("sp1", "边跨")
            sp2 = pos("sp2", "中跨")
            h = pos("h", "梁高")
            B = pos("B", "箱宽")
            tf = pos("tf", "顶/底板厚")
            tw = pos("tw", "腹板厚")
            pos("q", "桥面均布荷载")
            if sp1 and sp2 and sp2 < 0.5 * sp1:
                e.append(f"中跨 {sp2:g} m 不足边跨 {sp1:g} m 的一半，"
                         "三跨连续梁的受力与配束都不成立")
            if h and sp2 and h < sp2 / 40.0:
                e.append(f"梁高 {h:g} m 对 {sp2:g} m 中跨偏矮（< L/40），"
                         "梁格法假定平面截面保持，高跨比过小会失真")
            if tf and h and 2 * tf >= h:
                e.append(f"顶+底板厚 {2 * tf:g} m 已达梁高 {h:g} m，腹板无高度")
            if tw and B and 2 * tw >= B:
                e.append(f"两片腹板厚 {2 * tw:g} m 已达箱宽 {B:g} m")
            nl = p.get("n_lines")
            if not isinstance(nl, int) or nl < 3 or nl % 2 == 0:
                e.append(f"纵梁线条数 {nl} 必须是 ≥3 的奇数（含中梁线，对称）")
            raw_lane_ys = str(p.get("lane_ys") or "").strip()
            lane_vals: list[float] = []
            if raw_lane_ys:
                if not p.get("lane", True):
                    e.append("填了显式车道中心 lane_ys，但 JTG D60 车道活载已关闭")
                try:
                    lane_vals = _parse_lane_ys_text(raw_lane_ys)
                except ValueError as exc:
                    e.append(str(exc))
                    lane_vals = []
                if lane_vals and B and nl and isinstance(nl, int) and nl >= 3 and nl % 2 == 1:
                    tol = 1e-9 * max(1.0, B)
                    grid = [-B / 2 + i * B / (nl - 1) for i in range(nl)]
                    seen_y: list[float] = []
                    for ly in lane_vals:
                        if abs(ly) > B / 2 + tol:
                            e.append(f"车道中心 y={ly:g} m 超出桥面范围 ±{B / 2:g} m")
                        if any(abs(ly - old) <= tol for old in seen_y):
                            e.append(f"车道中心 y={ly:g} m 重复")
                        elif not any(abs(ly - gy) <= tol for gy in grid):
                            avail = "、".join(f"{gy:g}" for gy in grid)
                            e.append(
                                f"车道中心 y={ly:g} m 未落在纵梁节点线上（可用：{avail}）；"
                                "请增大纵梁线条数")
                        seen_y.append(ly)
            raw_lane_impacts = str(p.get("lane_impacts") or "").strip()
            if raw_lane_impacts:
                if not p.get("lane", True):
                    e.append("填了显式车道冲击系数 lane_impacts，但 JTG D60 车道活载已关闭")
                try:
                    imp_vals = _parse_lane_impacts_text(raw_lane_impacts)
                except ValueError as exc:
                    e.append(str(exc))
                    imp_vals = []
                if imp_vals:
                    if raw_lane_ys and lane_vals:
                        expected_lanes = len(lane_vals)
                    elif not raw_lane_ys:
                        expected_lanes = 1
                    else:
                        expected_lanes = None
                    if expected_lanes is not None and len(imp_vals) != expected_lanes:
                        e.append(
                            f"车道冲击系数 lane_impacts 数量 {len(imp_vals)} 与车道数 "
                            f"{expected_lanes} 不一致")
                    for k, iv in enumerate(imp_vals):
                        if not math.isfinite(iv) or iv <= 0.0:
                            e.append(f"车道冲击系数 lane_impacts[{k}] 必须为正有限数（1+μ）")
        elif self.kind == "suspension":
            Lm = pos("Lm", "主跨")
            pos("h", "加劲梁高")
            pos("B", "加劲梁宽")
            pos("q", "桥面恒载")
            A = pos("A", "单根主缆面积")
            Ah = pos("Ah", "单根吊索面积")
            pos("panel", "吊索间距")
            n = p.get("sag")
            if not isinstance(n, (int, float)) or isinstance(n, bool) or n <= 0:
                e.append("矢跨比分母必须为正数（如 10 表示 1/10）")
            elif not 7.0 <= float(n) <= 14.0:
                e.append(f"矢跨比 1/{n:g} 超出常规（1/12~1/8）。过小则 H 与塔顶"
                         "竖向反力畸高，过大则吊索过长、梁的刚度靠不上主缆")
            Ls = p.get("Ls") or 0.0
            if Ls and float(Ls) > 0 and Lm and float(Ls) > 0.8 * Lm:
                e.append(f"边跨 {float(Ls):g} m 接近主跨 {Lm:g} m；边跨通常取"
                         " 1/3 主跨（地锚式）或平衡边跨 √(2HΔz/q)（自锚式）")
            if A and A < 5000:
                e.append(f"单根主缆面积 {A:g} mm² 过小，请核对是否写成 cm²")
            if Ah and A and Ah > A:
                e.append(f"吊索面积 {Ah:g} mm² 大于主缆面积 {A:g} mm²，请核对")
            q2 = p.get("q2_deck") or 0.0
            if isinstance(q2, (int, float)) and q2 > 0 and p.get("q") and q2 > float(p["q"]):
                e.append(f"二期恒载 {q2:g} kN/m 超过总恒载 {float(p['q']):g} kN/m，"
                         "一期恒载会变负")
            if "lane_count" in p:
                lc = p.get("lane_count")
                if not isinstance(lc, int) or not 1 <= lc <= 8:
                    e.append(f"车道数 {lc} 超出范围（1~8）")
        elif self.builder_key == "arch_3d":
            span = pos("span", "主跨")
            rise = pos("rise", "矢高")
            pos("arch_h", "拱肋高")
            pos("arch_b", "拱肋宽")
            pos("arch_tf", "拱肋翼缘厚")
            pos("arch_tw", "拱肋腹板厚")
            pos("deck_h", "主梁高")
            pos("deck_b", "主梁宽")
            pos("q_deck", "一期恒载")
            nseg = p.get("n_seg_half")
            if not isinstance(nseg, int) or nseg < 3:
                e.append(f"半跨吊装段数 {nseg} 太少（≥3：拱脚段 + 吊装段 + 合拢段）")
            if span and rise and not 2.0 <= span / rise <= 8.0:
                e.append(f"矢跨比 span/rise = {span / rise:.2f} 超出合理范围 2~8，"
                         "过坦则水平推力畸高、过陡则失稳")
            if span and rise and rise > 0.35 * span:
                e.append(f"矢高 {rise:g} m 超过主跨 {span:g} m 的 0.35，矢跨比过陡")
            q2 = p.get("q2_deck") or 0.0
            if isinstance(q2, (int, float)) and q2 > 0 and p.get("q_deck") and q2 > float(p["q_deck"]):
                e.append(f"二期恒载 {q2:g} kN/m 超过一期 {float(p['q_deck']):g} kN/m，"
                         "一期恒载会变负")
        elif self.builder_key == "truss_3d":
            span = pos("span", "跨度")
            depth = pos("depth", "桁高")
            width = pos("width", "桥宽")
            pos("q_deck", "桥面均布恒载")
            pos("A_chord", "弦杆面积")
            pos("A_diag", "腹杆面积")
            pos("A_lat", "横向联系面积")
            npnl = p.get("n_panel")
            if not isinstance(npnl, int) or not 2 <= npnl <= 60:
                e.append(f"节间数 {npnl} 超出范围（2~60）")
            if span and depth and depth >= span:
                e.append(f"桁高 {depth:g} m 已达跨度 {span:g} m，桁架退化成横梁")
            if span and depth and depth < span / 20.0:
                e.append(f"桁高 {depth:g} m 对 {span:g} m 跨度偏矮（< L/20），"
                         "弦杆轴力会畸高")
            if span and width and width > span / 2.0:
                e.append(f"桥宽 {width:g} m 超过跨度 {span:g} m 的一半，"
                         "横向联系杆件过长，请核对是否把桥宽写成了跨度")
        else:
            Lm = pos("Lm", "主跨")
            Ls = pos("Ls", "边跨")
            Ht = pos("Ht", "塔高")
            pos("h", "主梁高")
            pos("B", "主梁宽")
            pos("q", "桥面恒载")
            A = pos("A", "单索面积")
            n = p.get("n")
            if not isinstance(n, int) or n < 3:
                e.append(f"每塔每侧索数 {n} 太少（≥3），无法形成扇形索面")
            if Lm and Ls and Ls > 0.8 * Lm:
                e.append(f"边跨 {Ls:g} m 接近主跨 {Lm:g} m，"
                         "边跨/主跨通常取 0.35~0.5，过大时边跨索力会主导设计")
            if Ht and Lm and Ht < 0.12 * Lm:
                e.append(f"塔高 {Ht:g} m 相对主跨 {Lm:g} m 偏矮（< L/8），"
                         "索倾角过小，竖向分力效率低")
            if A and A < 500:
                e.append(f"单索面积 {A:g} mm² 过小，请核对是否写成 cm²")
        return e

    def _grillage3d_merge_lifecycle_times(
            self, stage_times: list[float],
            life_entries: list[dict[str, Any]]) -> tuple[list[float], list[str]]:
        """合并原始三跨 TIME 与生命周期追加阶段的 time，返回冲突说明。"""
        all_times = list(stage_times)
        max_sid = max([len(all_times)] + [int(e["stage"]) for e in life_entries])
        all_times.extend([0.0] * (max_sid - len(all_times)))
        conflicts: list[str] = []
        for e in life_entries:
            sid = int(e["stage"])
            if "time" not in e:
                continue
            want = float(e["time"])
            cur = all_times[sid - 1]
            if cur > 0.0 and abs(cur - want) > 1e-12 * max(
                    1.0, abs(cur), abs(want)):
                conflicts.append(
                    f"施工阶段 {sid} 已设置 TIME={cur:g}，"
                    f"与生命周期配置 time={want:g} 冲突")
            elif cur <= 0.0:
                all_times[sid - 1] = want
        return all_times, conflicts

    def _grillage3d_release_checks(self) -> list[str]:
        """3D 梁格梁端释放 JSON 的界面先验校验（构造器再统一复核）。"""
        p = self.params
        raw = str(p.get("releases_json") or "").strip()
        if not raw:
            return []
        from model_spec_3d import parse_release_3d_spec

        try:
            parse_release_3d_spec(raw)
        except ValueError as exc:
            return [str(exc)]
        # 释放模型的模态/屈曲已通过释放凝聚支持，车道可留空 lane_impacts
        # 由成桥释放模型基频自动求冲击；显式 lane_impacts 由 _param_checks_3d
        # 与建造器校验。
        return []

    def _grillage3d_tension_checks(self) -> list[str]:
        """3D 梁格逐跨张拉：建造器会硬拦，这里先给界面中文提示。

        与 2D 的 ``_bridge_param_checks()`` 分开，是因为 3D 梁格参数里没有
        ``span`` / ``n_spans``，套 2D 的量级检查会先报「跨度必须是正数」。
        """
        p = self.params
        pt = float(p.get("stage_tension_kN") or 0.0)
        raw_loss = str(p.get("stage_loss_json") or "").strip()
        raw_profile = str(p.get("stage_tension_profile_json") or "").strip()
        raw_life = str(p.get("stage_lifecycle_json") or "").strip()
        if pt <= 0.0:
            early_errs: list[str] = []
            if raw_loss:
                early_errs.append(
                    "填写 3D 梁格分项损失表需要同时设置逐跨张拉力 > 0"
                    "（否则损失表不会应用到任何阶段束）")
            if raw_life:
                early_errs.append(
                    "填写 3D 梁格阶段束放张/激活 JSON 需要同时设置逐跨张拉力 > 0"
                    "（否则没有可引用的阶段束）")
            if raw_profile:
                early_errs.append(
                    "填写 3D 梁格曲线钢束线形需要同时设置逐跨张拉力 > 0"
                    "（否则没有可应用的阶段束）")
            return early_errs
        errs: list[str] = []
        if not p.get("staged"):
            errs.append("3D 梁格逐跨张拉需要先开启「逐跨施工（3 阶段）」")
        life_entries: list[dict[str, Any]] = []
        if raw_life:
            if not p.get("staged"):
                errs.append("填写阶段束放张/激活 JSON 需要先开启「逐跨施工（3 阶段）」")
            try:
                life_entries = parse_stage_lifecycle(raw_life)
            except StageLifecycleError as exc:
                errs.append(str(exc))
        loss = float(p.get("stage_tension_loss") or 0.0)
        if not 0.0 < loss <= 1.0:
            errs.append("预应力总损失系数必须在 (0, 1]")
        ap = float(p.get("stage_tension_Ap_mm2") or 0.0)
        ep = (195.0 if p.get("stage_tension_Ep_GPa") is None
              else float(p.get("stage_tension_Ep_GPa")))
        fpk = (1860.0 if p.get("stage_tension_fpk_MPa") is None
               else float(p.get("stage_tension_fpk_MPa")))
        if not math.isfinite(ap) or ap < 0.0:
            errs.append("钢束面积 Ap 必须为非负有限数")
        if not math.isfinite(ep) or ep <= 0.0:
            errs.append("钢束 Ep 必须为正有限数")
        if not math.isfinite(fpk) or fpk <= 0.0:
            errs.append("钢束 fpk 必须为正有限数")
        loss_obj: dict[str, Any] | None = None
        if raw_loss:
            if abs(loss - 1.0) > 1e-12:
                errs.append("启用分项损失表时，「总损失系数」必须留 1.0"
                            "（LOSS 与 LOSSREF 互斥）")
            try:
                obj = json.loads(raw_loss)
            except Exception as e:                   # noqa: BLE001
                errs.append(f"分项损失参数 JSON 解析失败：{e}")
            else:
                if not isinstance(obj, dict):
                    errs.append("分项损失参数 JSON 必须是一个键值对象")
                else:
                    loss_obj = obj
                    from model_spec_3d import PrestressLoss3D

                    unknown = sorted(set(obj) - set(PrestressLoss3D.model_fields))
                    if unknown:
                        errs.append("分项损失参数有未知键：" + "、".join(unknown)
                                    + f"；可用键：{'、'.join(PrestressLoss3D.model_fields)}")
                    elif not obj.get("sigma_con"):
                        errs.append("分项损失参数缺少 sigma_con（张拉控制应力，Pa）")
                    else:
                        try:
                            PrestressLoss3D(**obj)
                        except Exception as e:           # noqa: BLE001
                            errs.append(f"分项损失参数不合法：{e}")
        profile_obj = None
        if raw_profile:
            from tendon_geometry import parse_local_tendon_profile

            try:
                profile_obj = parse_local_tendon_profile(raw_profile)
            except ValueError as e:
                errs.append(str(e))
            if profile_obj is not None:
                e0 = float(p.get("stage_tension_e") or 0.0)
                s0 = float(p.get("stage_tension_s") or 0.0)
                if abs(e0) > 1e-15 or abs(s0) > 1e-15:
                    errs.append(
                        "曲线钢束线形 JSON 与标量钢束偏心/矢高互斥，"
                        "请将 stage_tension_e 与 stage_tension_s 留 0")
                h0 = float(p.get("h") or 0.0)
                max_e = profile_obj.max_abs_eccentricity()
                if (h0 > 0
                        and max_e > h0 / 2 + 1e-12 * max(1.0, h0)):
                    errs.append(
                        f"曲线钢束线形最大偏心 |e|={max_e:g} m "
                        f"超出截面半高 {h0 / 2:g} m")
        raw_times = str(p.get("stage_time_days") or "").strip()
        stage_times: list[float] = []
        if raw_times:
            try:
                stage_times = _parse_stage_times_text(raw_times)
            except ValueError as e:
                errs.append(str(e))
            else:
                if len(stage_times) != 3:
                    errs.append("施工阶段 TIME 必须给出 3 个龄期（按三跨阶段顺序）")
                elif any(v < 0.0 for v in stage_times):
                    errs.append("施工阶段 TIME 不能为负")
        if loss_obj is not None and loss_obj.get("stage_evolve"):
            if not stage_times:
                errs.append(
                    "启用 stage_evolve 必须填写施工阶段 TIME（前 3 跨 3 个龄期，d）")
            elif len(stage_times) == 3:
                if any(v <= 0.0 for v in stage_times):
                    errs.append(
                        "启用 stage_evolve 时前三个施工阶段 TIME 必须 > 0")
                all_times = list(stage_times)
                if life_entries:
                    all_times, conflicts = self._grillage3d_merge_lifecycle_times(
                        all_times, life_entries)
                    errs.extend(conflicts)
                if any(v <= 0.0 for v in all_times):
                    errs.append(
                        "启用 stage_evolve 时每个施工阶段 TIME 必须 > 0"
                        "（生命周期追加阶段请用 time 给出）")
                if any(all_times[k] < all_times[k - 1] - 1e-12
                       for k in range(1, len(all_times))):
                    errs.append("启用 stage_evolve 时施工阶段 TIME 不能倒退")
        h = float(p.get("h") or 0.0)
        if h > 0 and profile_obj is None:
            e = float(p.get("stage_tension_e") or 0.0)
            if abs(e) > h / 2:
                errs.append(
                    f"钢束偏心 |e|={abs(e):g} m 超出截面半高 {h / 2:g} m")
            s = float(p.get("stage_tension_s") or 0.0)
            if abs(s) > h / 2:
                errs.append(
                    f"曲线筋矢高 |s|={abs(s):g} m 超出截面半高 {h / 2:g} m")
        return errs

    def _grillage3d_creep_checks(self) -> list[str]:
        """3D 梁格静力徐变/收缩与阶段龄期曲线的前处理校验。"""
        p = self.params
        errs: list[str] = []
        for key, label, default in (
                ("creep_phi", "静力徐变系数 creep_phi", 0.0),
                ("creep_chi", "老化系数 creep_chi", 0.8),
                ("shrinkage_ecs", "收缩应变 shrinkage_ecs", 0.0)):
            raw = p.get(key, default)
            try:
                val = float(default if raw is None else raw)
            except (TypeError, ValueError):
                errs.append(f"{label} 必须是有限数值")
                continue
            if not math.isfinite(val) or val < 0.0:
                errs.append(f"{label} 必须为非负有限数")
        raw_age = str(p.get("age_creep_json") or "").strip()
        if not raw_age:
            return errs
        from grillage_3d import parse_age_creep_params_3d

        try:
            age = parse_age_creep_params_3d(raw_age)
        except ValueError as exc:
            errs.append(str(exc))
            return errs
        if not p.get("staged"):
            errs.append(
                "3D 梁格阶段龄期徐变/收缩曲线需要开启「逐跨施工（3 阶段）」")
        if age.get("mode") == "JTG" and float(age.get("creep_h") or 0.0) <= 0.0:
            errs.append(
                "JTG 龄期曲线需要理论厚度 creep_h>0 mm（梁格实常数未填 HTH）")
        raw_times = str(p.get("stage_time_days") or "").strip()
        stage_times: list[float] = []
        if not raw_times:
            errs.append(
                "启用 3D 龄期徐变/收缩曲线必须填写施工阶段 TIME（3 个龄期，d）")
        else:
            try:
                stage_times = _parse_stage_times_text(raw_times)
            except ValueError as exc:
                errs.append(str(exc))
            else:
                if len(stage_times) != 3:
                    errs.append("施工阶段 TIME 必须给出 3 个龄期（按三跨阶段顺序）")
                elif any(v <= 0.0 for v in stage_times):
                    errs.append(
                        "启用 3D 龄期徐变/收缩曲线时前三个施工阶段 TIME 必须 >0")
        if (len(stage_times) == 3
                and all(math.isfinite(v) and v > 0.0 for v in stage_times)):
            all_times = list(stage_times)
            raw_life = str(p.get("stage_lifecycle_json") or "").strip()
            if raw_life:
                try:
                    life_entries = parse_stage_lifecycle(raw_life)
                except StageLifecycleError as exc:
                    errs.append(str(exc))
                else:
                    if life_entries:
                        all_times, conflicts = self._grillage3d_merge_lifecycle_times(
                            stage_times, life_entries)
                        errs.extend(conflicts)
            if any(v <= 0.0 for v in all_times):
                errs.append(
                    "启用 3D 龄期徐变/收缩曲线时每个施工阶段 TIME 必须 >0"
                    "（生命周期追加阶段请用 time 给出）")
            if any(all_times[k] < all_times[k - 1] - 1e-12
                   for k in range(1, len(all_times))):
                errs.append("启用 3D 龄期徐变/收缩曲线时施工阶段 TIME 不能倒退")
        return errs

    def _grillage3d_unload_checks(self) -> list[str]:
        """3D 梁格阶段卸荷 JSON 的界面先验校验（建造器再统一复核）。"""
        p = self.params
        raw = str(p.get("stage_unloads_json") or "").strip()
        if not raw:
            return []
        from model_spec_3d import parse_stage_unloads_3d

        try:
            entries = parse_stage_unloads_3d(raw)
        except ValueError as exc:
            return [str(exc)]
        errs: list[str] = []
        if not p.get("staged"):
            errs.append(
                "填写 3D 梁格阶段卸荷 JSON 需要开启「逐跨施工（3 阶段）」")
            return errs
        max_stage = 3
        raw_life = str(p.get("stage_lifecycle_json") or "").strip()
        if raw_life:
            try:
                life = parse_stage_lifecycle(raw_life)
            except StageLifecycleError:
                life = []
            if life:
                max_stage = max(max_stage, max(int(e["stage"]) for e in life))
        bad_stage = sorted({sid for sid, _ in entries if sid > max_stage})
        if bad_stage:
            errs.append(
                f"3D 阶段卸荷引用了不存在的施工阶段 {bad_stage}"
                f"（当前可用阶段 1~{max_stage}）")
        bad_dof = sorted({
            sid for sid, u in entries
            if not u.elems and u.dofs is not None and u.dofs[1] > 6})
        if bad_dof:
            errs.append(
                "3D 梁格阶段卸荷节点均为普通 BEAM，自由度只允许 1~6"
                f"（涉及阶段 {bad_dof}）")
        return errs

    def _grillage3d_elem_load_checks(self) -> list[str]:
        """3D 梁格阶段单元分布荷载 JSON 的界面先验校验（建造器再复核）。"""
        p = self.params
        raw = str(p.get("stage_elem_loads_json") or "").strip()
        if not raw:
            return []
        from model_spec_3d import parse_stage_elem_loads_3d

        try:
            entries = parse_stage_elem_loads_3d(raw)
        except ValueError as exc:
            return [str(exc)]
        errs: list[str] = []
        if not p.get("staged"):
            errs.append(
                "填写 3D 梁格阶段单元分布荷载 JSON 需要开启「逐跨施工（3 阶段）」")
            return errs
        max_stage = 3
        raw_life = str(p.get("stage_lifecycle_json") or "").strip()
        if raw_life:
            try:
                life = parse_stage_lifecycle(raw_life)
            except StageLifecycleError:
                life = []
            if life:
                max_stage = max(max_stage, max(int(e["stage"]) for e in life))
        bad_stage = sorted({sid for sid, _ in entries if sid > max_stage})
        if bad_stage:
            errs.append(
                f"3D 阶段单元分布荷载引用了不存在的施工阶段 {bad_stage}"
                f"（当前可用阶段 1~{max_stage}）")
        return errs

    def _grillage3d_gravity_checks(self) -> list[str]:
        """3D 梁格阶段重力/自重 JSON 的界面先验校验（建造器再复核）。"""
        p = self.params
        raw_g = str(p.get("stage_gravity_json") or "").strip()
        raw_sw = str(p.get("stage_self_weights_json") or "").strip()
        if not raw_g and not raw_sw:
            return []
        from model_spec_3d import (parse_stage_gravities_3d,
                                   parse_stage_self_weights_3d)

        try:
            g_entries = parse_stage_gravities_3d(raw_g) if raw_g else []
        except ValueError as exc:
            return [str(exc)]
        try:
            sw_entries = parse_stage_self_weights_3d(raw_sw) if raw_sw else []
        except ValueError as exc:
            return [str(exc)]
        if not p.get("staged"):
            return ["填写 3D 梁格阶段重力/自重 JSON 需要开启「逐跨施工（3 阶段）」"]
        max_stage = 3
        raw_life = str(p.get("stage_lifecycle_json") or "").strip()
        if raw_life:
            try:
                life = parse_stage_lifecycle(raw_life)
            except StageLifecycleError:
                life = []
            if life:
                max_stage = max(max_stage, max(int(e["stage"]) for e in life))
        errs: list[str] = []
        bad_stage = sorted({sid for sid, _ in list(g_entries) + list(sw_entries)
                            if sid > max_stage})
        if bad_stage:
            errs.append(
                f"3D 阶段重力/自重引用了不存在的施工阶段 {bad_stage}"
                f"（当前可用阶段 1~{max_stage}）")
        grav_by_stage = {sid: gval for sid, gval in g_entries}
        sw_by_stage: dict[int, list] = {}
        for sid, sw in sw_entries:
            sw_by_stage.setdefault(sid, []).append(sw)
        cur_g: tuple[float, float, float] | None = None
        for sid in range(1, max_stage + 1):
            if sid in grav_by_stage:
                gval = grav_by_stage[sid]
                cur_g = (float(gval.gx), float(gval.gy), float(gval.gz))
            if sid in sw_by_stage and (
                    cur_g is None or sum(x * x for x in cur_g) <= 0.0):
                errs.append(
                    f"阶段 {sid} 的自重需要在本阶段或更早阶段给出非零阶段重力")
        return errs

    def _grillage3d_temperature_checks(self) -> list[str]:
        """3D 梁格阶段均匀/逐单元温度 JSON 的界面先验校验（建造器再复核）。"""
        p = self.params
        raw_t = str(p.get("stage_temperature_json") or "").strip()
        raw_et = str(p.get("stage_element_temperatures_json") or "").strip()
        if not raw_t and not raw_et:
            return []
        from model_spec_3d import (parse_stage_element_temperatures_3d,
                                   parse_stage_temperatures_3d)

        try:
            t_entries = parse_stage_temperatures_3d(raw_t) if raw_t else []
        except ValueError as exc:
            return [str(exc)]
        try:
            et_entries = (parse_stage_element_temperatures_3d(raw_et)
                          if raw_et else [])
        except ValueError as exc:
            return [str(exc)]
        if not p.get("staged"):
            return ["填写 3D 梁格阶段温度 JSON 需要开启「逐跨施工（3 阶段）」"]
        max_stage = 3
        raw_life = str(p.get("stage_lifecycle_json") or "").strip()
        if raw_life:
            try:
                life = parse_stage_lifecycle(raw_life)
            except StageLifecycleError:
                life = []
            if life:
                max_stage = max(max_stage, max(int(e["stage"]) for e in life))
        bad_stage = sorted({sid for sid, _ in list(t_entries) + list(et_entries)
                            if sid > max_stage})
        if bad_stage:
            return [f"3D 阶段温度引用了不存在的施工阶段 {bad_stage}"
                    f"（当前可用阶段 1~{max_stage}）"]
        return []

    def _bridge_param_checks(self) -> list[str]:
        """桥型的参数量级检查。

        `validate_model()` 查的是"节点/单元表是否自洽"——它拦不住
        "跨度写成 120000 m"这种模型，因为那样建出来的几何依然自洽。
        参数层面的荒谬必须在参数层面拦。
        """
        p = self.params
        errs: list[str] = []
        span = p.get("span")
        if not isinstance(span, (int, float)) or isinstance(span, bool) or span <= 0:
            return ["跨度必须是正数"]
        if span > 5000:
            errs.append(f"跨度 {span:g} m 超出合理范围（>5000 m），请检查是否把 mm 当成了 m")

        if self.kind == "arch":
            rise = p.get("rise") or 0
            if rise <= 0:
                errs.append("矢高必须大于 0")
            elif rise > span:
                errs.append(f"矢高 {rise:g} m 大于跨度 {span:g} m")
            nh = p.get("n_hanger") or 0
            if not 1 <= nh <= 40:
                errs.append(f"吊杆对数 {nh} 超出范围（1~40）")
        elif self.kind == "truss":
            depth = p.get("depth") or 0
            if depth <= 0 or depth > span:
                errs.append(f"桁高 {depth:g} m 不合理（应在 0~跨度 {span:g} m 之间）")
            npnl = p.get("n_panel") or 0
            if not 2 <= npnl <= 60:
                errs.append(f"节间数 {npnl} 超出范围（2~60）")
        else:
            h = p.get("h") or 0
            if h <= 0 or h > span:
                errs.append(f"梁高 {h:g} m 不合理（应在 0~跨度 {span:g} m 之间）")
            ns = p.get("n_spans") or 0
            if not 1 <= ns <= 8:
                errs.append(f"跨数 {ns} 超出范围（1~8）")

        # 逐跨张拉：建造器会硬拦"没开 staged / 单跨"，这里给界面中文提示，
        # 顺带把"偏心超出截面半高"这种几何自洽但物理荒谬的输入拦下来。
        if self.builder_key == "beam_bridge":
            pt = float(p.get("stage_tension_kN") or 0.0)
            raw_life = str(p.get("stage_lifecycle_json") or "").strip()
            raw_profile = str(p.get("stage_tension_profile_json") or "").strip()
            if raw_profile and pt <= 0:
                errs.append(
                    "填写 2D 梁桥曲线钢束线形需要同时设置逐跨张拉力 > 0"
                    "（否则没有可应用的阶段束）")
            if raw_life:
                if not p.get("staged") or int(p.get("n_spans") or 1) < 2:
                    errs.append(
                        "填写阶段束放张/激活 JSON 需要开启「逐跨施工」且跨数 ≥ 2")
                if pt <= 0:
                    errs.append(
                        "填写阶段束放张/激活 JSON 需要同时设置逐跨张拉力 > 0")
                try:
                    parse_stage_lifecycle(raw_life)
                except StageLifecycleError as exc:
                    errs.append(str(exc))
            if pt > 0:
                if not p.get("staged") or int(p.get("n_spans") or 1) < 2:
                    errs.append("逐跨张拉需要先开启「逐跨施工」且跨数 ≥ 2")
                loss = float(p.get("stage_tension_loss") or 0.0)
                if not 0.0 < loss <= 1.0:
                    errs.append("预应力总损失系数必须在 (0, 1]")
                ap = float(p.get("stage_tension_Ap_mm2") or 0.0)
                ep = (195.0 if p.get("stage_tension_Ep_GPa") is None
                      else float(p.get("stage_tension_Ep_GPa")))
                fpk = (1860.0 if p.get("stage_tension_fpk_MPa") is None
                       else float(p.get("stage_tension_fpk_MPa")))
                if not math.isfinite(ap) or ap < 0.0:
                    errs.append("钢束面积 Ap 必须为非负有限数")
                if not math.isfinite(ep) or ep <= 0.0:
                    errs.append("钢束 Ep 必须为正有限数")
                if not math.isfinite(fpk) or fpk <= 0.0:
                    errs.append("钢束 fpk 必须为正有限数")
                h = float(p.get("h") or 0.0)
                e = float(p.get("stage_tension_e") or 0.0)
                sf = float(p.get("stage_tension_F") or 0.0)
                if not math.isfinite(sf):
                    errs.append("曲线束下垂 F 必须为有限数")
                if h > 0 and abs(e) > h / 2:
                    errs.append(
                        f"钢束偏心 |e|={abs(e):g} m 超出截面半高 {h / 2:g} m")
                if math.isfinite(sf) and h > 0:
                    if abs(sf) > h / 2:
                        errs.append(
                            f"曲线束下垂 |F|={abs(sf):g} m 超出截面半高 {h / 2:g} m")
                    elif abs(e + sf) > h / 2:
                        errs.append(
                            f"钢束跨中偏心 |e+F|={abs(e + sf):g} m "
                            f"超出截面半高 {h / 2:g} m")
                if raw_profile:
                    from tendon_geometry import parse_local_tendon_profile

                    try:
                        profile_obj = parse_local_tendon_profile(raw_profile)
                    except ValueError as exc:
                        errs.append(str(exc))
                    else:
                        if profile_obj is not None:
                            if abs(e) > 1e-15 or abs(sf) > 1e-15:
                                errs.append(
                                    "曲线钢束线形 JSON 与标量钢束偏心/矢高 F 互斥，"
                                    "请将 stage_tension_e 与 stage_tension_F 留 0")
                            if h > 0:
                                max_e = profile_obj.max_abs_eccentricity()
                                if max_e > h / 2 + 1e-12 * max(1.0, h):
                                    errs.append(
                                        f"曲线钢束线形最大偏心 |e|={max_e:g} m "
                                        f"超出截面半高 {h / 2:g} m")
            raw_age = str(p.get("age_creep_json") or "").strip()
            if raw_age:
                from grillage_3d import parse_age_creep_params_3d

                try:
                    age = parse_age_creep_params_3d(raw_age)
                except ValueError as exc:
                    errs.append(str(exc))
                else:
                    t0 = float(age["creep_t0"])
                    try:
                        t_end = float(p.get("creep_t_end") or 0.0)
                    except (TypeError, ValueError):
                        t_end = float("nan")
                        errs.append("最终读数龄期 creep_t_end 必须为有限数值")
                    if not math.isfinite(t_end) or t_end <= t0:
                        errs.append(
                            "启用 2D 龄期徐变曲线必须填写最终读数龄期 "
                            f"creep_t_end > t0={t0:g} d")
                    if any(abs(float(p.get(k) or 0.0)) > 0.0
                           for k in ("creep_rh", "creep_h", "creep_fcm",
                                     "shrinkage_ts")):
                        errs.append(
                            "age_creep_json 与旧 creep_rh/creep_h/creep_fcm/"
                            "shrinkage_ts 参数只能取一")
                    if raw_life:
                        try:
                            life_entries = parse_stage_lifecycle(raw_life)
                        except StageLifecycleError:
                            life_entries = []
                        ns = int(p.get("n_spans") or 1)
                        if p.get("staged") and ns > 1:
                            n_base = ns + (
                                1 if float(p.get("q2_kN") or 0.0) > 0.0 else 0)
                            base_times = [t0 + i * 7.0 for i in range(n_base)]
                            if base_times[-1] + 1e-9 < t_end:
                                base_times.append(t_end)
                        else:
                            base_times = [t0, t_end]
                        missing_time = any(
                            int(e["stage"]) > len(base_times)
                            and ("time" not in e
                                 or float(e.get("time") or 0.0) <= 0.0)
                            for e in life_entries)
                        if missing_time:
                            errs.append(
                                "启用 2D 龄期徐变曲线时生命周期追加阶段须在 JSON "
                                "entry 中给正 time")
            raw_unloads = str(p.get("stage_unloads_json") or "").strip()
            if raw_unloads:
                from bridge_spec import parse_stage_unloads_2d

                try:
                    unloads = parse_stage_unloads_2d(raw_unloads)
                except ValueError as exc:
                    errs.append(str(exc))
                else:
                    ns = int(p.get("n_spans") or 1)
                    has_age = bool(str(p.get("age_creep_json") or "").strip())
                    max_stage = 0
                    available = ""
                    if p.get("staged") and ns >= 2:
                        n_base = ns + (
                            1 if float(p.get("q2_kN") or 0.0) > 0.0 else 0)
                        max_stage = n_base
                        if raw_life:
                            try:
                                life_entries = parse_stage_lifecycle(raw_life)
                            except StageLifecycleError:
                                life_entries = []
                            if life_entries:
                                max_stage = max(
                                    max_stage,
                                    max(int(e["stage"]) for e in life_entries))
                        available = f"逐跨施工基础阶段 {n_base} 个"
                        if has_age:
                            max_stage += 1
                            available += " + 可能追加的龄期读数阶段"
                    elif has_age:
                        max_stage = 2
                        available = "龄期加载/读数两阶段"
                    if max_stage:
                        bad_sid = sorted({
                            sid for sid, _ in unloads if sid > max_stage})
                        if bad_sid:
                            errs.append(
                                f"2D 阶段卸荷引用了不存在的施工阶段 {bad_sid}"
                                f"（当前可用阶段 1~{max_stage}：{available}）")
                    else:
                        errs.append(
                            "填写 2D 梁桥阶段卸荷 JSON 需要开启「逐跨施工」且跨数 ≥ 2，"
                            "或配置阶段龄期曲线生成加载/读数阶段")
        return errs

    # ------------------------------------------------------------ 契约

    def to_dat(self, compact_2d: bool = False) -> str:
        """导出 FEM-Eigen `.dat` 文本——唯一对外求解契约。

        维度优先于 kind：``ModelDoc("beam", dimension="3d")`` 的 builder_key
        是 ``ps_beam``、模型是 ``ModelSpec3D``，若按 kind 判成单梁会掉进
        ``fem_eigen_export.spec_to_dat`` 并抛 "ModelSpec3D 没有 length"。
        界面 ``ui_3d`` 的 ``is_stale(doc.to_dat())`` 正是这条路径。与
        :meth:`solve` 一样先按 ``is_3d`` 分流，2D 单梁才用 target_len 展开。

        ``compact_2d``（第十七次 **opt-in，默认 False**）只作用于 2D
        ``BridgeSpec``：节点走 ``*FILL``、单元走 ``*DO``，由
        ``compact_dat_2d.py`` 独立实现。**3D 分支保持 ``to_dat()`` 原样调用**
        （``ModelSpec3D.to_dat(compact=True)`` 本来就默认开），单梁
        ``spec_to_dat`` 本轮不覆盖；默认 False 时 12 格 ``DEFAULT_DAT_SHA``
        逐位不变。
        """
        if self.kind == "beam" and not self.is_3d:
            from fem_eigen_export import spec_to_dat

            return spec_to_dat(
                self.model,
                target_len=float(self.params.get("target_len", 0.5)),
                self_weight=bool(self.params.get("self_weight", False)),
            )
        if self.is_3d:
            return self.model.to_dat()
        return self.model.to_dat(compact=bool(compact_2d))

    def capability(self) -> dict[str, bool]:
        """能力自述：界面据此决定显示哪些区块，而不是写 `if 是桥`。"""
        from fem_eigen_export import fem_eigen_available

        # 每次判定重置诊断，避免上一次的异常残留到下一次调用。
        self._capability_diag = {
            "ok": True, "stage": "not_checked", "error_type": None,
            "error": None, "detail": None,
        }

        if self.kind == "discrete":
            # 离散机构走 inerter_td_probe 动力时程 + 端口基频闭式（模态）。
            # 探针可用性即内核可用性；非线性 = 是否挂了位移相关变速比。
            # 定位走 probe_path（FEM_EIGEN_DIR 环境变量优先），不重复硬编码。
            from discrete_solve import probe_available

            ok = probe_available()
            return {
                "fem_eigen": ok,
                "matplotlib": False,
                "solve3d": ok,
                "cable": False,
                "nonlinear": bool(self.model.var_ratios),
            }

        if self.is_3d:
            def _cap_fail(stage: str, exc: Exception) -> None:
                # 不吞异常：返回值仍守 dict[str, bool] 契约，
                # 原始类型/消息/阶段写入 capability_diagnostics()，供界面与守卫核对。
                self._capability_diag = {
                    "ok": False,
                    "stage": stage,
                    "error_type": type(exc).__name__,
                    "error": str(exc),
                    "detail": (f"三维能力判定在 {stage} 阶段失败："
                               f"{type(exc).__name__}: {exc}"),
                }

            # 三维只有一条路：三维内核，不做草算也不做第三方互校。
            try:
                from solver_3d import capabilities, detect_kind

                self._capability_diag["stage"] = "detect_kind"
                sk = detect_kind(self.model)
                self._capability_diag["stage"] = "capabilities"
                ok3d = bool(capabilities().get(sk))
                nonlinear = sk in ("cable_stayed", "suspension", "combo")
            except Exception as exc:                        # noqa: BLE001
                _cap_fail(self._capability_diag["stage"], exc)
                ok3d = False
                nonlinear = False
            has_cable = (self.kind in ("cable_stayed", "suspension")
                         or self.builder_key == "arch_3d")
            if (self.kind == "cable_stayed" and self.params.get("staged")
                    and self.params.get("nonlinear_stages")):
                nonlinear = True
                # `stage_nl` 已正式注册进 solver_3d，能力自述走注册表，
                # 文档层不再自己拼 exe 路径（少一处硬编码补位）。
                try:
                    from solver_3d import capabilities

                    ok3d = bool(capabilities().get("stage_nl"))
                    self._capability_diag["stage"] = "capabilities:stage_nl"
                except Exception as exc:                    # noqa: BLE001
                    _cap_fail("capabilities:stage_nl", exc)
                    ok3d = False
            return {
                "fem_eigen": ok3d,          # 实际内核是否可用
                "matplotlib": False,
                "solve3d": ok3d,
                "cable": has_cable,
                "nonlinear": nonlinear,
            }

        fem = fem_eigen_available()
        is_beam = self.kind == "beam"
        from solve_2d import modal_solver_available, solve_2d_available

        return {
            "fem_eigen": fem,
            "matplotlib": is_beam,         # 截面/变形/弯矩图只对梁画
            "solve3d": False,
            # 二维桥型（梁桥/拱桥/桁架）走 solve_2d 链：施工阶段 + 车道 + 组合
            "solve2d": (not is_beam) and solve_2d_available(),
            # 2D 自振 / 屈曲是 opt-in 求解选项，不是 DEFAULTS 模型参数：
            # 只表明 example_modal.exe 在不在，勾选与否由界面单独传。
            "modal2d": (not is_beam) and modal_solver_available(),
            # 2D 截面应力验算是纯 Python 校核，不依赖额外 exe；但仍需模型
            # 显式给出 grade/kind/AW/板厚，否则 strength_2d 会整章拒绝。
            "strength2d": (not is_beam) and solve_2d_available(),
            # 2D 承载力 Mu/Vu 也是纯 Python 校核，但还需模型显式挂
            # ElemTypeDef.rebar（RebarSpec2D）与混凝土 grade，否则整章拒绝。
            "capacity2d": (not is_beam) and solve_2d_available(),
            # 2D 压弯 / 轴压是纯 Python 校核（第十六次），但还需模型显式挂
            # RebarSpec2D（含必填 l0）且内核产出活载轴力包络，否则整章拒绝。
            "axialcapacity2d": (not is_beam) and solve_2d_available(),
            # 2D 平面索长闭合需要 example_mixed.exe 支持 --length-detail-only，
            # 且模型必须显式挂 BridgeSpec.length_2d 契约；这里只报 exe 可用性。
            "length2d": (not is_beam) and solve_2d_available(),
            # 2D 平面索力优化需要 example_mixed.exe 支持 --opt-detail-only，
            # 且模型必须显式挂 BridgeSpec.opt_2d 契约；这里只报 exe 可用性。
            "opt2d": (not is_beam) and solve_2d_available(),
            "cable": self.kind in ("cable_stayed", "suspension"),
            "nonlinear": str(getattr(self.model, "analysis", "LINEAR")).upper()
                         == "NONLINEAR",
        }

    def capability_diagnostics(self) -> dict[str, Any]:
        """最近一次 ``capability()`` 的判定诊断（只读副本）。

        ``capability()`` 必须保持 ``dict[str, bool]`` 契约，无法在返回字典里
        塞异常文本；三维路由的原始失败类型与消息经此接口暴露，界面据此显示
        真实原因，不再把建模/导入异常统一伪装成「内核不可用」。
        """
        return dict(self._capability_diag)

    def solve(self, out_dir: str | Path | None = None, dat_name: str | None = None,
              modal_2d: bool = False, strength_2d: bool = False,
              modal_2d_detail: bool = False, loss_2d_detail: bool = False,
              stage_loss_2d_detail: bool = False,
              stage_force_2d_detail: bool = False,
              newton_2d_detail: bool = False, capacity_2d: bool = False,
              axial_capacity_2d: bool = False,
              length_2d_detail: bool = False, opt_2d_detail: bool = False,
               compact_2d_dat: bool = False, diagram_tables: bool = False,
               loss_profile_detail: bool = False,
               concurrent_3d: bool = False, crack_width_2d: bool = False,
               crack_resistance_2d: bool = False,
               shear_crack_2d: bool = False,
               psc_secondary_2d: bool = False,
               fatigue_model: str | None = None,
               fatigue_allowable_MPa: float | None = None):
        """求解的唯一入口，按维度路由到对应内核。

        三维 → `solver_3d.solve`（SolveResult）；二维桥型 → `solve_2d.solve_2d`
        （Solve2DResult，施工阶段 + 车道活载 + 规范组合）。单梁（ModelSpec）没有
        施工阶段/车道，仍走 `fem_eigen_export.run_fem_eigen` 的一次性静力。

        `modal_2d` / `strength_2d` / `capacity_2d` / `axial_capacity_2d`
        是 2D 侧的 opt-in
        **求解选项**（默认 False），不是模型参数：不进 DEFAULTS / FIELDS、
        不写进 `.dat`；三维分支忽略它们。`strength_2d` 只做截面应力。
        `capacity_2d` 是第十二次新增的 2D 正截面抗弯 Mu / 斜截面抗剪 Vu
        章（独立口径层 `capacity_2d.py`）：需要模型显式挂
        `ElemTypeDef.rebar` 的 `RebarSpec2D` 与混凝土 `grade`，缺一整章
        `refused`；效应只取基本组合的逐端最不利值，本章只走 flex 链。
        `axial_capacity_2d` 是第十六次新增的独立 opt-in 链
        （`capacity_axial_2d.py`）：压弯 / 轴压，需 `RebarSpec2D.l0` 与
        内核活载轴力包络，缺一整章拒绝；不修改 `beam_combinations` 默认路径。
        该章的边界措辞由 `strength_2d.capacity_note_for()` 按
        `res.capacity` 状态选择，不拿应力利用率冒充承载力利用率。
        `modal_2d_detail` 是 `modal_2d` 之上的第二层 opt-in（默认 False）：
        给 `example_modal.exe` 追加 `--modal-detail`，让内核写出 `[MODAL2D]`
        明细段（周期 T / X·Y 两向参与质量 / 节点振型）；不勾时命令行、
        `.modal.txt` 与默认计算书逐位不变。

        `loss_2d_detail` 是 2D 分项预应力损失明细的 opt-in（默认 False）：
        只有模型显式挂了 `*PRESTRESS_LOSS` 表 + 非阶段 `LOSSREF` 束时，
        才追加一次 `example_mixed.exe --loss-detail-only` 读
        `[PRESTRESSLOSS2D]` 段；Python 只解析、不重算 σl1~σl6 / σpe。
        不勾时命令行、输出文件、diagnostics 与计算书逐位不变。

        `stage_loss_2d_detail` 是 2D **阶段**分项损失明细的 opt-in（默认
        False）：有施工阶段时给 `example_stage.exe` 追加
        `--stage-loss-detail`，只读 `<stem>.stage.loss.txt` 的
        `BASIS=2d_stage` 段；与非阶段 `<stem>.loss.txt` 严格隔离。
        不勾时命令行、输出文件、diagnostics 与计算书逐位不变。

        `stage_force_2d_detail` 是 2D **阶段有效预加力**明细的 opt-in（默认
        False）：有施工阶段时给 `example_stage.exe` 追加
        `--stage-prestress-force`，只读 `<stem>.stage.force.txt` 的
        `[PRESTRESSFORCE2D]` 段（`STAGE<n> P<id> PE=`），对应 3D 的
        `stage prestress force` 段；与阶段损失段不同文件、可同时开。
        不勾时命令行、输出文件、diagnostics 与计算书逐位不变。

        `newton_2d_detail` 是 2D 内层 Newton 逐迭代过程量的 opt-in（默认
        False）：只对显式 `analysis="NONLINEAR"` 的模型追加一次
        `example_mixed.exe --newton-detail-only` 读 `[NEWTON2D]` 段；
        Python 只解析、不重算。线性模型写中文「不做」，不强制改分析类型。
        第十三次起 `[LENGTH2D]` 平面索长闭合由 `length_2d_detail` 单独
        接入，第十四次起 `[OPT2D]` 平面索力优化由 `opt_2d_detail` 单独
        接入；`[OPT]`（3D 三层迭代 + 体系守卫）那一层仍没有对应力学；
        本开关只覆盖内层 Newton。
        不勾时命令行、输出文件、diagnostics 与计算书逐位不变。

        `length_2d_detail` 是 2D 平面索长闭合 `[LENGTH2D]` 的 opt-in（默认
        False）：只有模型显式挂了 `BridgeSpec.length_2d`（逐索目标索力 T*）
        才写 `*CABLE_LENGTH2D` 并追加一次
        `example_mixed.exe --length-detail-only` 读 `[LENGTH2D]` 段；
        没挂契约写中文「不做」，不调内核、不猜 T*、不改分析类型。
        Python 只解析内核段，不重算 Lu、不由位移反推索力、不补零。
        不勾时 `.dat` / `.result` / 默认 HTML 逐位不变。

        `opt_2d_detail` 是 2D 平面索力优化 `[OPT2D]` 的 opt-in（默认
        False）：只有模型显式挂了 `BridgeSpec.opt_2d`（`OptSpec2D`：显式
        索力箱 TMIN/TMAX + 逐 CABLE 初始名义索力 T0 + 登记 BEAM 端弯矩）
        才写 `*CABLE_OPT2D` 并追加一次 `example_mixed.exe
        --opt-detail-only` 读 `[OPT2D]` 段；没挂契约写中文「不做」，不调
        内核、不猜索力箱 / T0 / 登记端、不改分析类型。Python 只解析内核
        段，不重算优化、不另求一组最优索力、不由位移反推弯矩、不补零。
        段名带 2D 后缀，不与 3D `[OPT]` 解析链串段。不勾时 `.dat` /
        `.result` / 默认 HTML 逐位不变。

        `compact_2d_dat`（第十七次 **opt-in，默认 False**）是 2D `.dat`
        文本层的紧凑写法开关：节点连续等距段写 `*FILL`、规则单元写
        `*DO … *ENDDO`，由 `compact_dat_2d.py` 独立实现并逐个宏做可逆性
        自检；FE 内核 preprocess 展开后与逐行版是同一个模型，不做力学近似。
        它是**求解选项**而不是模型参数：不进 DEFAULTS / FIELDS，三维与单梁
        分支忽略。默认 False 时写盘 `.dat` / `.result` / 默认 HTML 逐位不变。

        `concurrent_3d`（阶段 B / P1，默认 False；GUI 默认开启）通过
        `concurrent_3d.solve_concurrent_3d` 调用 `action_combinations_3d`
        产出 N/My/Vz 同加载位置的完整状态并发设计值，供 3D 应力与承载力
        校核消费；不写 .dat、不改兼容 `beam_combinations` 表与冻结归档。

        `diagram_tables`（P1-UI 工作台 opt-in，默认 False）把 SFD/BMD 统一
        明细表开关传给 `solve_2d` / `solver_3d`。它只整理内核已输出的单元
        端值或包络，不做单元内插值、不写 `.dat`、不改默认报告与黄金哈希。

        `loss_profile_detail` 是 σl2(x) 沿程分布设计辅助表 opt-in（默认
        False）：2D 非阶段从 `<stem>.loss.txt` 的同批 LF/DSL2D/DSL2PEAK/
        BRANCH 与模型 L 展开；3D 从 `stage_prestress_loss` 同源解析。
        只读解析、不重算、不接 σpe/Pe，默认不写 diagnostics、报告无痕。

        `crack_resistance_2d`（第 225 条，默认 False）与 `shear_crack_2d`
        （第 226 条，默认 False）把 2D 的 JTG 3362 §6.3 正截面 / 斜截面
        抗裂通道透传给 `solve_2d`（`crack_resistance=` / `shear_crack=`）。
        两者都是纯 Python opt-in 后处理，不写 `.dat`、不改默认诊断与报告；
        不勾时结果字段为 `not_requested`，逐位不变。正截面抗裂对 B 类
        （`psc_crack["crack_class"]="B"`）另需仅结构自重单独工况：启用时
        自动克隆模型真跑 `example_mixed.exe`（`self_weight_state_2d`），
        只保留 `gravity` + 材料 `DENS`/`ADDMASS` 自动自重，清空
        `*SELF_WEIGHT`（含二期恒载）、预应力与其它荷载；阶段模型不开展、
        整章中文拒绝。全预应力 / A 类模型不触发该重跑。
        """
        # 即使调用方绕过界面校验，也不允许把未知组合体系偷偷送进单一体系
        # 内核。两类已放行：斜拉-悬索协作走 detect_kind → combo 第 5 键；
        # 梁拱/拱梁组合（BEAM_ARCH）走既有线性 3D 内核（detect_kind 落
        # grillage3d，cable_bridge=None，不产生协作键）。
        if (self.params.get("combo_system")
                and self.params.get("combo_kind") not in ("STAY_SUSP", "BEAM_ARCH")):
            raise ValueError(COMBO_SYSTEM_MSG)
        if self.kind == "discrete":
            # 离散机构动力时程：跑 inerter_td_probe（写 .dat+.cfg、回读 CSV 位移
            # 时程 / 变速比 rm 序列 / CE 内部状态），端口基频用通用闭式
            # sqrt(k_eff/(m+b_eff))/(2π) 填入结果（集中参数系统闭式即精确，无需
            # FEM 模态；多 CE 支路按 rm² 折算，位移相关变速比取初值 rLo）。
            from discrete_solve import modal_frequency, run_timehistory

            p = self.params
            f0 = modal_frequency(self.model)
            return run_timehistory(
                self.model, dt=float(p["dt"]), tend=float(p["tend"]),
                cycles=int(p["cycles"]), cnode=1, cdof=int(p["dof"]),
                freq=float(p["freq"]), frequency=f0,
                out_dir=out_dir, dat_name=dat_name)
        if self.is_3d:
            from solver_3d import solve as solve_3d_model

            out = out_dir or Path("out") / self.kind
            # 悬臂斜拉默认仍走线性阶段。显式打开非线性施工阶段（或 3D 大跨
            # 自动判定）时，改走注册表里的 `stage_nl` 内核：分派、可用性、
            # 编译提示、run/adapt 契约都与另外三个内核一致，不再有旁路。
            # `stage_nl` 的 result_kind 仍是 grillage3d，界面缓存与报告分支
            # 不会因为新键把结果藏起来。
            if (self.kind == "cable_stayed" and self.params.get("staged")
                    and self.params.get("nonlinear_stages")):
                res = solve_3d_model(
                    self.model, out_dir=out, kind="stage_nl",
                    dat_name=dat_name or "stage_nl.dat",
                    diagram_tables=bool(diagram_tables),
                    loss_profile_detail=bool(loss_profile_detail),
                    concurrent_3d=bool(concurrent_3d))
            else:
                # 不硬传 kind：悬臂施工的斜拉桥（staged）摘掉了 cable_bridge，按
                # detect_kind 该走线性阶段内核（grillage3d），而不是成桥态内核
                # （cable_stayed）。内核键由模型自述决定，不靠 self.kind 猜。
                res = solve_3d_model(self.model, out_dir=out, dat_name=dat_name,
                                     diagram_tables=bool(diagram_tables),
                                     loss_profile_detail=bool(loss_profile_detail),
                                     concurrent_3d=bool(concurrent_3d))
            # opt-in 地震等效静力物理通道：只有模型显式 seismic_equiv=True 才
            # 生成 JTG/T 2231-01 地震组合并挂到 res.seismic；默认完全不变。
            if getattr(self.model, "seismic_equiv", False):
                from seismic_combination import solve_seismic_combination_3d
                try:
                    res.seismic = solve_seismic_combination_3d(
                        self.model, res, Path(out) / "seismic_combo")
                    res.diagnostics.append(
                        "地震等效静力组合已按 JTG/T 2231-01—2020 §3.6/§5.1.3 "
                        "计入永久+地震（不计汽车活载）："
                        + str(res.seismic.get("note") or ""))
                except Exception as _exc:                   # noqa: BLE001
                    res.seismic = {"status": "failed", "error": f"{type(_exc).__name__}: {_exc}"}
                    res.diagnostics.append(
                        "地震等效静力组合未生成：" + str(_exc)
                        + "；不得把静力结果写成抗震验算通过。")
            return res

        if self.kind == "beam":
            raise ValueError(
                f"{KIND_LABELS.get(self.kind, self.kind)}是单梁模型，"
                "无施工阶段/车道，请走 fem_eigen_export.run_fem_eigen")

        from solve_2d import solve_2d

        out = out_dir or Path("out") / "2d"
        return solve_2d(self.model, out_dir=out, dat_name=dat_name,
                        modal=bool(modal_2d), strength=bool(strength_2d),
                        modal_detail=bool(modal_2d_detail),
                        loss_detail=bool(loss_2d_detail),
                        stage_loss_detail=bool(stage_loss_2d_detail),
                        stage_force_detail=bool(stage_force_2d_detail),
                        newton_detail=bool(newton_2d_detail),
                        capacity=bool(capacity_2d),
                        axial_capacity=bool(axial_capacity_2d),
                        length_detail=bool(length_2d_detail),
                        opt_detail=bool(opt_2d_detail),
                        compact_dat=bool(compact_2d_dat),
                        diagram_tables=bool(diagram_tables),
                        loss_profile_detail=bool(loss_profile_detail),
                        fatigue=(None if fatigue_model is None else {
                            "model": str(fatigue_model),
                            "allowable_MPa": fatigue_allowable_MPa}),
                        crack_width=bool(crack_width_2d),
                        crack_resistance=bool(crack_resistance_2d),
                        shear_crack=bool(shear_crack_2d),
                        psc_secondary=bool(psc_secondary_2d))

    # ------------------------------------------------------------ 展示

    def summary(self) -> dict[str, Any]:
        """给界面渲染的摘要：标题 + 若干行文本。"""
        self.build()
        if self.kind == "discrete":
            return self._summary_discrete()
        if self.builder_key == "ps_beam":
            p = self.params
            s = float(p.get("s") or 0)
            cantilever = p.get("support") == "cantilever"
            if cantilever and not s:
                camber = "直线束作用在悬臂自由端，挠度对得上 Pe·e·L²/(2EI)。筋在下缘时自由端下挠。"
            elif cantilever:
                camber = ("两段悬臂时，自由端挠度对得上 Pe·s·L²/(4EI)。"
                          "矢高向下时自由端下挠，不是简支梁那种上拱。")
            else:
                camber = "两段离散时，跨中上拱对得上 −Pe·s·L²/(12EI)；再细分会趋近均布荷载挠度。"
            lines = [
                f"跨度 {float(p['length']):g} m，{int(p.get('n_seg') or 2)} 段，"
                + ("悬臂" if cantilever else "简支"),
                f"张拉力 {float(p['P_kN']):g} kN，有效系数 {float(p['loss']):g}",
                ("曲线束，矢高 "
                 + f"{s:g} m（负值表示跨中筋更低）"
                 if s else
                 f"直线束，端部偏心 {float(p.get('e') or 0):g} m"),
                (f"钢束面积 {float(p.get('Ap_mm2') or 0):g} mm²，"
                 f"fpk {float(p.get('fpk_MPa') or 1860):g} MPa"
                 if float(p.get("Ap_mm2") or 0) > 0 else
                 "未给钢束面积，不做张拉控制应力校核"),
                camber,
            ]
            if p.get("lane_code") == "JTG_D60" and not cantilever:
                factor = float(p.get("lane_impact") or 1.0)
                shock = (f"已乘手写冲击放大 {factor:g}。"
                         if factor != 1.0 else
                         "未写冲击系数，按竖向基频自动计算 μ。")
                lines.append(
                    "车道按 JTG D60：qk=10.5 kN/m，Pk 随跨径内插。"
                    "两段简支梁跨中 MyMin 对得上 −(qk L²/8 + Pk L/4)。" + shock)
            elif float(p.get("lane_q_kNpm") or 0) > 0 and not cantilever:
                lines.append(
                    f"车道均布 {float(p['lane_q_kNpm']):g} kN/m 向下。"
                    "两段简支梁跨中弯矩包络的 MyMin 对得上 −qL²/8。")
            elif float(p.get("lane_q_kNpm") or 0) > 0 and cantilever:
                lines.append(
                    f"车道均布 {float(p['lane_q_kNpm']):g} kN/m 向下。"
                    "两段悬臂固端 MyMax 在计入自动冲击后对得上 (1+μ)qL²/2。")
            return {"title": "预应力悬臂梁" if cantilever else "预应力简支梁",
                    "lines": lines}
        if self.kind == "beam":
            lines = self._model.summary().splitlines()
            return {"title": KIND_LABELS[self.kind], "lines": lines}
        if self.is_3d:
            ck = self.params.get("combo_kind")
            if ck == "STAY_SUSP":
                title = "斜拉-悬索协作体系桥"
            elif ck == "BEAM_ARCH":
                at = str(self.params.get("arch_type", "TIED")).upper()
                title = ("梁拱组合（系杆拱自锚）" if at == "TIED"
                         else "梁拱组合（拱梁外部推力）")
            else:
                title = KIND_LABELS[self.kind]
            return {"title": title,
                    "lines": self._summary_3d().splitlines()}
        spec = self._model
        lines = spec.summary().splitlines()
        return {"title": spec.title, "lines": lines}

    def _summary_discrete(self) -> dict[str, Any]:
        """离散机构摘要：单元构成 + 端口基频 + 激励，直接从模型统计。"""
        m = self._model
        p = self.params
        kinds = [e.kind.value for e in m.elements]
        from collections import Counter

        cnt = Counter(kinds)
        lines = [
            f"节点 {len(m.nodes)} 个，离散单元 {len(m.elements)} 个："
            + "、".join(f"{k}×{cnt[k]}" for k in
                        ("SPRING", "MASS", "DAMP", "INERTER") if cnt[k]),
            f"主质量 {float(p['m']):g} kg，弹簧刚度 {float(p['k']):g} N/m",
        ]
        if float(p["c"]) > 0:
            lines.append(f"阻尼系数 {float(p['c']):g} N·s/m")
        if float(p["b"]) > 0:
            lines.append(f"惯容系数 {float(p['b']):g} kg")
        alpha = p.get("alpha")
        has_transmission = alpha is not None and float(alpha) > 0
        if has_transmission:
            lines.append(f"变速器 CE：行程放大 {float(alpha):g} 倍，"
                         f"辅助质量 {float(p['m2']):g} kg")
            if float(p.get("k2") or 0) > 0 or float(p.get("c2") or 0) > 0:
                seg = []
                if float(p.get("k2") or 0) > 0:
                    seg.append(f"弹簧 {float(p['k2']):g} N/m")
                if float(p.get("c2") or 0) > 0:
                    seg.append(f"阻尼 {float(p['c2']):g} N·s/m")
                lines.append("辅助质量接地：" + "、".join(seg))
        def _vr_desc(pts: list) -> str:
            if len(pts) < 2:
                return ""
            (dlo, rlo), (dhi, rhi) = pts[0], pts[1]
            return f"|u|≤{dlo:g}m→{rlo:g}、≥{dhi:g}m→{rhi:g}"

        # 变速弹簧 / 变速阻尼支路（独立 CE，位移相关变速比）。
        kvd = _vr_desc(list(p.get("var_points_k") or []))
        if float(p.get("k_var") or 0) > 0:
            lines.append(f"变速弹簧 {float(p['k_var']):g} N/m"
                         + (f"，变速比：{kvd}" if kvd else ""))
        cvd = _vr_desc(list(p.get("var_points_c") or []))
        if float(p.get("c_var") or 0) > 0:
            lines.append(f"变速阻尼 {float(p['c_var']):g} N·s/m"
                         + (f"，变速比：{cvd}" if cvd else ""))
        if m.var_ratios:
            vd0 = _vr_desc(m.var_ratios[0].points)
            if vd0:
                lines.append(f"辅助质量位移相关变速比：{vd0}")
        try:
            from discrete_solve import modal_frequency

            f0 = modal_frequency(m)
            lines.append(f"端口基频（无阻尼）≈ {f0:.4g} Hz")
        except ValueError:
            pass
        if float(p["F"]) > 0:
            lines.append(f"简谐激励：幅值 {float(p['F']):g} N"
                         + (f"，频率 {float(p['freq']):g} Hz" if float(p["freq"]) > 0
                            else ""))
        return {"title": "离散机构（集中参数减振/惯容/变速）", "lines": lines}

    def _summary_3d(self) -> str:
        """三维摘要：规模 + 分类型单元数 + 工况，全部从模型本身统计。"""
        m = self._model
        st = m.stats()
        kinds = st.get("kinds", {})
        lines = [
            f"{m.title}",
            f"节点 {st['nodes']} / 单元 {st['elements']} / 实常数 {st['reals']} / "
            f"材料 {st['materials']}",
            "单元构成：" + "，".join(f"{k} {v}" for k, v in sorted(kinds.items())),
        ]
        if self.kind == "cable_stayed":
            info = self.info
            lines.append(
                f"拉索 {info.get('n_cable_actual', 0)} 根，索重 "
                f"{info.get('cable_w', 0):.0f} N/m，桥面恒载 "
                f"{info.get('total_deck_load', 0) / 1e3:.0f} kN")
            lines.append(
                "支承断面 x = " + "、".join(f"{x:.0f}" for x in info.get("x_supports", []))
                + " m")
            lines.append(f"定索力方法：{info.get('tension_method', '—')}"
                         "（DECK = 按恒载竖向分配）")
            sys_name = "塔梁固结" if info.get("system") == "fixed" else "半漂浮"
            lines.append(f"结构体系：{sys_name}。索面：单索面。")
            if info.get("staged"):
                if self.params.get("nonlinear_stages"):
                    lines.append(
                        "施工与成桥使用同一套塔梁固结约束。"
                        "求解走非线性施工阶段：每个阶段是全量平衡，"
                        "索力由无应力索长命中。"
                        "每段末写了龄期，混凝土按 φ(t)−φ(上一阶段) 徐变。")
                else:
                    lines.append(
                        "施工与成桥使用同一套塔梁固结约束。"
                        "本模型走线性阶段内核，不是成桥几何非线性。")
        elif self.builder_key == "arch_3d":
            info = self.info
            lines.append(
                f"主跨 {info.get('span', 0):.0f} m / 矢高 {info.get('rise', 0):.0f} m，"
                f"矢跨比 1/{info.get('sag_ratio', 0):.1f}")
            lines.append(
                f"拱肋 {info.get('n_arch_seg', 0)} 段 + 吊杆 {info.get('n_hanger', 0)} 根"
                f" + 临时扣索 {len(info.get('cable_ids', []))} 根")
            lines.append(
                f"施工阶段 {st.get('stages', 0)} 个：拱脚段 → 对称吊装+扣索张拉 → 合拢"
                " → 拆扣索 → 吊杆主梁 → 二期铺装")
        elif self.builder_key == "truss_3d":
            info = self.info
            lines.append(
                f"主跨 {info.get('span', 0):.0f} m / 桁高 {info.get('depth', 0):.0f} m"
                f" / 桥宽 {info.get('width', 0):.0f} m，{info.get('n_panel', 0)} 节间")
            lines.append(
                f"弦杆 {len(info.get('chord_elems', []))} 根 / 腹杆 "
                f"{len(info.get('diag_elems', []))} 根 / 横向联系 "
                f"{len(info.get('lat_elems', []))} 根")
            lines.append(
                "纯 TRUSS 单元，一次成桥静力，走线性阶段内核。"
                "桥面恒载已含自重；弦杆轴力由位移反算。")
        else:
            lines.append(f"施工阶段 {st.get('stages', 0)} 个，"
                         f"活载工况 {len(getattr(m, 'influences', []) or [])} 个")
        return "\n".join(lines)

    def param_rows(self) -> list[list[Field]]:
        """当前类型下要显示的控件行（已按 when 过滤）。"""
        rows = []
        for row in FIELDS[self.builder_key]:
            keep = [f for f in row if f.get("when") is None or f["when"](self.params)]
            if keep:
                rows.append(keep)
        return rows

    # ------------------------------------------------------------ 序列化

    def _content_payload(self) -> dict[str, Any]:
        return {
            "schema": PROJECT_SCHEMA,
            "schema_version": PROJECT_SCHEMA_VERSION,
            "kind": self.kind,
            "dimension": self.dimension,
            "params": self.params,
            "units": PROJECT_INPUT_UNITS,
        }

    @property
    def content_sha256(self) -> str:
        """模型内容规范哈希；不把保存时间和来源元数据混进数值身份。"""
        return sha256_bytes(canonical_json_bytes(self._content_payload()))

    def to_dict(self) -> dict[str, Any]:
        out = self._content_payload()
        out["content_sha256"] = self.content_sha256
        out["provenance"] = dict(self.provenance)
        out["design_attributes"] = json.loads(json.dumps(self.design_attributes))
        return out

    def save(self, path: str | Path) -> Path:
        text = json.dumps(self.to_dict(), ensure_ascii=False, indent=2,
                          allow_nan=False) + "\n"
        return atomic_write_text(path, text)

    @classmethod
    def from_dict(cls, d: dict[str, Any], *,
                  verify_integrity: bool = True) -> "ModelDoc":
        """读取版本 1/2 工程对象；v1 自动迁移，损坏的 v2 内容哈希默认拒绝。"""
        if not isinstance(d, dict):
            raise ValueError("工程文件根节点必须是 JSON 对象")
        version = d.get("schema_version", 1)
        if version not in (1, PROJECT_SCHEMA_VERSION):
            raise ValueError(f"不支持的工程文件版本：{version!r}；当前支持 1/2")
        kind = d.get("kind")
        params = d.get("params")
        if not isinstance(kind, str) or not isinstance(params, dict):
            raise ValueError("工程文件缺少字符串 kind 或对象 params")
        provenance = dict(d.get("provenance") or {})
        if version == 1:
            provenance["migrated_from_version"] = 1
        else:
            if d.get("schema") != PROJECT_SCHEMA:
                raise ValueError(f"工程文件 schema 应为 {PROJECT_SCHEMA!r}")
            if d.get("units") != PROJECT_INPUT_UNITS:
                raise ValueError("工程文件单位声明与当前版本不一致，拒绝猜测换算")
            payload = {
                "schema": PROJECT_SCHEMA,
                "schema_version": PROJECT_SCHEMA_VERSION,
                "kind": kind,
                "dimension": d.get("dimension"),
                "params": params,
                "units": d.get("units"),
            }
            expected = sha256_bytes(canonical_json_bytes(payload))
            if verify_integrity and d.get("content_sha256") != expected:
                raise ValueError("工程文件内容哈希不匹配：文件被修改或损坏；"
                                 "人工编辑后可显式 verify_integrity=False 读取并重存")
        design_attrs = d.get("design_attributes")
        if design_attrs is None:
            design_attrs = {}
        if not isinstance(design_attrs, dict):
            raise ValueError("工程文件 design_attributes 必须是对象")
        return cls(kind=kind, params=params, dimension=d.get("dimension"),
                   provenance=provenance, design_attributes=design_attrs)

    @classmethod
    def load(cls, path: str | Path, *,
             verify_integrity: bool = True) -> "ModelDoc":
        try:
            d = json.loads(Path(path).read_text(encoding="utf-8"))
        except (OSError, UnicodeError, json.JSONDecodeError) as exc:
            raise ValueError(f"工程文件无法读取：{type(exc).__name__}: {exc}") from exc
        return cls.from_dict(d, verify_integrity=verify_integrity)

    # ------------------------------------------------------------ 构造入口

    @classmethod
    def from_beam_spec(cls, spec: ModelSpec, **solve_opts: Any) -> "ModelDoc":
        """把解析出来的 ModelSpec 转成 doc。

        `supports` 若是「按跨度自动生成」的标准布置，就存 None，让改跨度时
        支座跟着走；只有用户/解析明确给了非标准支座时才存显式列表。
        """
        doc = cls("beam")
        doc.params.update({
            "name": spec.name,
            "length": spec.length,
            "n_spans": spec.n_spans,
            "shape": spec.section.shape,
            "h": spec.section.h,
            "b": spec.section.b,
            "tw": spec.section.tw,
            "tf": spec.section.tf,
            "material": spec.material_name,
            "supports": None if _supports_are_default(spec) else
                        [s.model_dump() for s in spec.supports],
            "loads": [ld.model_dump() for ld in spec.loads],
        })
        doc.params.update(solve_opts)
        return doc

    @classmethod
    def from_text(
        cls,
        text: str,
        prev: "ModelDoc | None" = None,
        llm_config: Any = None,
        hint: str | None = None,
        dim_hint: str | None = None,
    ) -> tuple["ModelDoc", str, Diag]:
        """统一解析入口（薄包装）：分类解析后统一注入「组合体系」哨兵。

        返回值与 `nl_parser.parse_nl` 同构（doc, source, diag），界面不必分叉。
        `dim_hint` 是界面维度下拉（"二维"/"三维"）；给了就覆盖描述判定。

        两类组合体系在这里放行：斜拉-悬索协作（combo_kind=STAY_SUSP，交给
        combo_3d.py + 第 5 求解键）与梁拱/拱梁组合（combo_kind=BEAM_ARCH，
        交给 beam_arch_3d.py + 既有线性 3D 内核）。其余组合体系仍记进 params
        与 notes，由 `validate()` / `solve()` 拒绝，避免静默按单一体系求解。
        """
        doc, source, diag = cls._parse_text(text, prev, llm_config, hint, dim_hint)
        doc.provenance.update({
            "source": str(source),
            "input_sha256": sha256_text(text or ""),
        })
        if prev is not None:
            doc.provenance["parent_content_sha256"] = prev.content_sha256
        if _COMBO_ARCH_RE.search(text or ""):
            doc.params["combo_system"] = True
            doc.params["combo_kind"] = "BEAM_ARCH"
            if doc.dimension == "2d":
                # 梁拱建造器是三维（arch_3d 建造键）；2D arch 只解析出 span /
                # rise 等少量参数，补齐 arch_3d 缺省后改三维，不静默降级。
                doc.dimension = "3d"
                for k, v in DEFAULTS["arch_3d"].items():
                    doc.params.setdefault(k, v)
                diag.notes.append("梁拱组合只有三维建造器，已按三维建模。")
            # 2D arch 解析器认「跨度」不认「主跨」，而梁拱措辞习惯写「主跨
            # N m」；这里补一次显式提取，避免静默按默认 60 m 建模。
            m_span = re.search(r"主跨\s*(?:为|约)?\s*([0-9]+(?:\.[0-9]+)?)\s*(?:米|m|M)",
                               text or "")
            if m_span:
                doc.params["span"] = float(m_span.group(1))
            m_rise = re.search(r"矢高\s*(?:为|约)?\s*([0-9]+(?:\.[0-9]+)?)\s*(?:米|m|M)",
                               text or "")
            if m_rise:
                doc.params["rise"] = float(m_rise.group(1))
            elif m_span:
                # 2D arch 默认 rise=12 是配 60 m 跨度的；主跨一改必须按默认
                # 矢跨比 1/5 同步重算，否则 span/rise 会畸变到 2~8 之外。
                doc.params["rise"] = doc.params["span"] / 5.0
                diag.notes.append(
                    f"梁拱未说明矢高，按默认矢跨比 1/5 取 {doc.params['rise']:g} m")
            # 荷载参数：2D arch 解析抓的是 udl/point，而梁拱建造器读
            # q_deck/q2_deck/deck_b；不在这里映射，用户写的「桥面恒载 150 kN/m、
            # 二期 30」会被静默丢弃、永远按 DEFAULTS 200/60 建模。
            if float(doc.params.get("udl") or 0.0) > 0.0:
                doc.params["q_deck"] = float(doc.params["udl"])
            m_q2 = re.search(
                r"二期(?:恒载|铺装|荷载|自重)?[\s:：为约]*"
                r"([0-9]+(?:\.[0-9]+)?)\s*(?:kN/m|kn/m|千牛/米)", text or "", re.I)
            if m_q2:
                doc.params["q2_deck"] = float(m_q2.group(1))
            m_db = re.search(
                r"(?:桥宽|桥面宽|主梁宽)[\s:：为约]*([0-9]+(?:\.[0-9]+)?)\s*(?:米|m|M)",
                text or "", re.I)
            if m_db:
                doc.params["deck_b"] = float(m_db.group(1))
            # 体系型式：明确的「系杆/自锚/无推力」与「外部推力/有推力/地锚」
            # 决定 arch_type；其余沿用默认 TIED（系杆拱自锚）。
            if re.search(r"系杆|自锚|无推力", text or ""):
                doc.params["arch_type"] = "TIED"
            elif re.search(r"外部推力|有推力|地锚", text or ""):
                doc.params["arch_type"] = "EXTERNAL"
            # 梁拱走专属解析分支（不经过三维通用分支），车道开关要在这里补：
            # 自然语言入口默认开启，让系杆拱 / 拱梁组合的组合表含活载项。
            doc.params["lane"] = not bool(re.search(
                r"(?:不计|不考虑|不含|不参与|无|仅恒载|只考虑恒载)"
                r"[^。；;]{0,8}(?:车道|汽车|活载)"
                r"|(?:车道|汽车|活载)[^。；;]{0,8}(?:不计|不考虑|不参与)",
                text or ""))
            if doc.params["lane"]:
                diag.notes.append("梁拱组合按 JTG D60 布车道活载并取跨中影响线，"
                                  "组合含活载项；可显式关闭")
            diag.notes.append(COMBO_BEAM_ARCH_NOTE)
        elif _COMBO_STAY_SUSP_RE.search(text or ""):
            doc.params["combo_system"] = True
            doc.params["combo_kind"] = "STAY_SUSP"
            diag.notes.append(COMBO_STAY_SUSP_NOTE)
            if doc.dimension == "2d":
                # 协作体系是空间体系（塔两侧水平力平衡、斜拉与悬索分属不同
                # 索面），没有二维建造器；不静默按单体系二维降级。
                doc.dimension = "3d"
                # 2D 悬索解析只合并了 suspension_2d 的 DEFAULTS；切 3d 后必须
                # 回填 suspension 的 3D 键，否则参数面板对缺失键取 min 兜底，
                # lane_reduction 从 0.78 被静默钳到 0.3、fpu 从 1770 到 1400。
                for k, v in DEFAULTS["suspension"].items():
                    doc.params.setdefault(k, v)
                diag.notes.append("组合体系只有三维建造器，已按三维建模。")
        return doc, source, diag

    @classmethod
    def _parse_text(
        cls,
        text: str,
        prev: "ModelDoc | None" = None,
        llm_config: Any = None,
        hint: str | None = None,
        dim_hint: str | None = None,
    ) -> tuple["ModelDoc", str, Diag]:
        """分类解析主体；只由 `from_text` 调用。"""
        if prev is not None and not isinstance(prev, ModelDoc):
            # 最常见的误用：把 LLMConfig 当成第二个位置参数传进来
            raise TypeError(
                "prev 必须是 ModelDoc 或 None；LLM 配置请用 llm_config= 传入")
        kind, dimension = classify_text(text, hint)
        if dim_hint in DIM_LABELS:
            dimension = dim_hint

        if kind == "discrete":
            # 离散机构：参数即机构声明，由 discrete_nl 规则解析（离线可用），
            # build() 再展开为 DiscreteModel（复用 D1 的规范模型与导出器）。
            from discrete_nl import parse_discrete_nl

            _, params, notes = parse_discrete_nl(text)
            return cls("discrete", params, dimension="3d"), \
                "rule(离散机构)", Diag(notes=notes)

        if kind == "beam" and re.search(r"预应力|钢束|预加力", text):
            params, notes = extract_ps_beam_params(text)
            return cls("beam", params, dimension="3d"), "rule(预应力梁)", Diag(notes=notes)

        if kind == "beam":
            from nl_parser import parse_nl

            prev_spec = prev.model if (prev is not None and prev.kind == "beam") else None
            spec, source, diag = parse_nl(text, prev=prev_spec, llm_config=llm_config)
            # 沿用上一份的求解选项，避免解析一次就把"计入自重"重置掉
            opts = {}
            if prev is not None and prev.kind == "beam":
                opts = {k: prev.params[k] for k in ("target_len", "self_weight")
                        if k in prev.params}
            return cls.from_beam_spec(spec, **opts), source, diag

        if dimension == "3d":
            # 三维只走规则解析：参数量少、名字确定（sp1/Lm/Ht），而 LLM 侧
            # 没有对应的 Schema。加 Schema 的成本高于收益——真正需要"理解"
            # 的是二维那座桥，三维这几十个参数正则就够了。
            # 注意传建造器键（bk）：extract_3d_params 按 grillage3d/arch_3d/
            # cable_stayed/suspension 分支，不是按 6 值 kind。
            bk = BUILDERS.get((kind, dimension), kind)
            params, notes = extract_3d_params(text, bk)
            # 车道活载：自然语言入口对 arch_3d / truss_3d（含梁拱复用的
            # arch_3d 建造键）默认开启，让组合真正含活载项——这正是用户
            # 看到"组合只有恒载项"的根因。ModelDoc 直接构造默认仍关闭，
            # 12 个建造器默认 .dat 哈希逐位不变（冻结基线不动）。
            # 只有文本明确"不计/不考虑车道活载"才关掉。
            if bk in ("arch_3d", "truss_3d"):
                params["lane"] = True
                if re.search(
                        r"(?:不计|不考虑|不含|不参与|无|仅恒载|只考虑恒载)"
                        r"[^。；;]{0,8}(?:车道|汽车|活载)"
                        r"|(?:车道|汽车|活载)[^。；;]{0,8}(?:不计|不考虑|不参与)", text):
                    params["lane"] = False
                    notes.append("文本明确不计车道活载：组合只含恒载项（非组合值）")
                else:
                    notes.append("三维桥型默认按 JTG D60 布车道活载并取跨中影响线，"
                                 "组合含活载项；可在参数里关闭")
            params = _keep_solver_opts(prev, kind, params)
            return cls(kind, params, dimension=dimension), "rule(三维)", Diag(notes=notes)

        if kind in ("cable_stayed", "suspension"):
            # 2D 索承体系：参数名与三维同一套（Lm/Ls/Ht/sag/A…），复用三维规则
            # 解析，但用 2D 建造器键取默认值（少了 method/fpu/erection/lane_count
            # 等三维项）。几何仍由 build() 展开，参数是唯一真源。
            bk = BUILDERS.get((kind, dimension), kind)
            params, notes = extract_3d_params(text, bk)
            params = _keep_solver_opts(prev, kind, params)
            return cls(kind, params, dimension=dimension), "rule(索承2d)", Diag(notes=notes)

        from bridge_spec import extract_bridge_params

        # 桥梁侧也走 LLM 了，但**只出参数**（bridge_llm），几何仍由 build() 算。
        # 这是 X20_接入约定.md §3.2 的 C2 档（刻意不借）：那边让模型直接吐
        # 节点表，拓扑会被冻死、不可复现且无法离线。
        cfg = _as_llm_config(llm_config)
        prev_params = prev.params if (prev is not None and prev.kind == kind) else None

        if cfg is not None and getattr(cfg, "api_key", ""):
            from bridge_llm import parse_bridge_with_llm

            r = parse_bridge_with_llm(text, cfg, kind=kind, prev=prev_params)
            if r.ok:
                params = _keep_solver_opts(prev, r.kind, r.params)
                return cls(r.kind, params), "llm(桥梁)", Diag(
                    notes=r.notes, change_plan=r.change_plan)
            _, params, notes = extract_bridge_params(text)
            notes = [f"LLM 未采用，已回退规则解析：{r.error}"] + notes
            return (cls(kind, _keep_solver_opts(prev, kind, params)),
                    "rule(桥梁)(llm失败回退)",
                    Diag(ok=False, notes=notes, error=r.error, raw=r.raw))

        bridge_kind, params, notes = extract_bridge_params(text)
        return (cls(bridge_kind, _keep_solver_opts(prev, bridge_kind, params)),
                "rule(桥梁)", Diag(notes=notes))


# ---------------------------------------------------------------- 内部工具


def _as_llm_config(cfg: Any) -> Any:
    """兼容旧的 dict 形式配置（界面早期版本传的是 dict）。"""
    if isinstance(cfg, dict):
        from llm_parser import LLMConfig

        return LLMConfig(
            api_key=cfg.get("api_key", ""),
            base_url=cfg.get("base_url", "https://api.deepseek.com"),
            model=cfg.get("model", "deepseek-chat"),
        )
    return cfg


def _keep_solver_opts(prev: "ModelDoc | None", kind: str,
                      params: dict[str, Any]) -> dict[str, Any]:
    """沿用上一份模型的求解选项，避免"解析一次就把计入自重重置掉"。

    `self_weight`/`shape` 是界面选项，不在 LLM Schema 里，也不在规则解析结果里，
    但它们在 DEFAULTS 中，每次新建 ModelDoc 都会被重置成默认值。
    """
    if prev is None or prev.kind != kind:
        return params
    out = dict(params)
    for k in ("self_weight", "shape"):
        if k in prev.params and k not in out:
            out[k] = prev.params[k]
    return out


def creep_phi_from_age(t_days: float, t0_days: float = 7.0, phi0: float = 2.0,
                       beta_h: float = 700.0, power: float = 0.3) -> float:
    """与 FEM-Eigen 二维内核 creepCoefficientAt 的简化曲线相同。

    φ = φ0 · [(t−t0)/(βH + t−t0)]^power。阶段求解用相邻龄期的差值，不在这里一次乘完。
    """
    dt = max(0.0, float(t_days) - float(t0_days))
    return float(phi0) * (dt / (beta_h + dt)) ** power


def theoretical_thickness_mm(area_m2: float, exposed_perimeter_m: float) -> float:
    """JTG 3362 的理论厚度 h=2A/u，返回 mm。u 是与大气接触的周长。"""
    if exposed_perimeter_m <= 0.0 or area_m2 <= 0.0:
        return 0.0
    return 2000.0 * float(area_m2) / float(exposed_perimeter_m)


def closed_contour_perimeter_m(width_m: float, depth_m: float) -> float:
    """闭合箱或实心矩形的外轮廓周长。箱内空腔不计入。"""
    return 2.0 * (float(width_m) + float(depth_m))


def jtg3362_nominal_creep(rh_percent: float, h_mm: float, fcm_mpa: float,
                          t0_days: float) -> tuple[float, float]:
    """JTG 3362-2018 附录 C.2.1 的名义徐变系数和 βH。与内核 jtg3362NominalCreep 相同。

    返回 (φ0, βH)。发展项仍用 creep_phi_from_age 的 0.3 次方。
    表 C.2.2 对 C50 及以上的折减是查表用的，这里不重复乘。
    """
    rh = min(99.0, max(40.0, float(rh_percent)))
    h = max(float(h_mm), 1.0)
    fcm = max(float(fcm_mpa), 1.0)
    t0 = max(float(t0_days), 0.1)
    phi_rh = 1.0 + (1.0 - rh / 100.0) / (0.46 * (h / 100.0) ** (1.0 / 3.0))
    beta_f = 5.3 / (fcm / 10.0) ** 0.5
    beta_t0 = 1.0 / (0.1 + t0 ** 0.2)
    beta_h = 150.0 * (1.0 + (1.2 * rh / 100.0) ** 18.0) * (h / 100.0) + 250.0
    if beta_h > 1500.0:
        beta_h = 1500.0
    return phi_rh * beta_f * beta_t0, beta_h


def jtg3362_shrinkage_nominal(rh_percent: float, fcm_mpa: float) -> float:
    """JTG 3362 附录 C.1 的名义收缩系数，正值缩短。与内核 jtg3362ShrinkageNominal 相同。"""
    rh = min(99.0, max(40.0, float(rh_percent)))
    fcm = max(float(fcm_mpa), 1.0)
    eps_s = (160.0 + 50.0 * (9.0 - fcm / 10.0)) * 1e-6
    beta_rh = 1.55 * (1.0 - (rh / 100.0) ** 3.0)
    return eps_s * beta_rh


def jtg3362_shrinkage(t_days: float, t_ref_days: float, ts_days: float,
                      rh_percent: float, h_mm: float, fcm_mpa: float) -> float:
    """从 t_ref 到 t 新发展的收缩应变。干燥从 ts 起算。正值缩短。"""
    def beta(t: float) -> float:
        dt = max(0.0, float(t) - float(ts_days))
        h = max(float(h_mm), 1.0)
        return (dt / (350.0 * (h / 100.0) ** 2.0 + dt)) ** 0.5

    return jtg3362_shrinkage_nominal(rh_percent, fcm_mpa) * (
        beta(t_days) - beta(t_ref_days))


def creep_phi_jtg3362(t_days: float, t0_days: float, rh_percent: float,
                      h_mm: float, fcm_mpa: float) -> float:
    """按附录 C.2.1 计算 φ(t, t0)。阶段求解仍取相邻龄期的差。"""
    phi0, beta_h = jtg3362_nominal_creep(rh_percent, h_mm, fcm_mpa, t0_days)
    return creep_phi_from_age(t_days, t0_days, phi0, beta_h, 0.3)


def extract_ps_beam_params(text: str) -> tuple[dict[str, Any], list[str]]:
    """一跨梁上的一束预应力。只抽参数，网格由 build 展开。

    矢高向下（跨中筋更低）记为负，简支梁上这是产生上拱的方向。
    两段简支梁时跨中挠度对得上 −Pe·s·L²/(12EI)。
    悬臂梁的直线束自由端挠度对得上 Pe·e·L²/(2EI)。
    两段悬臂的曲线束自由端挠度对得上 Pe·s·L²/(4EI)，矢高向下时向下。
    """
    p: dict[str, Any] = {}
    notes: list[str] = []
    if re.search(r"悬臂", text) and not re.search(r"悬臂施工", text):
        p["support"] = "cantilever"
        notes.append("按悬臂梁建模：一端固结，另一端自由。直线束筋在下缘时自由端下挠。")
    else:
        p["support"] = "simple"
    m = re.search(r"(?:跨度|梁长)\s*([0-9.]+)\s*(?:米|m)?", text)
    if not m:
        m = re.search(r"([0-9.]+)\s*(?:米|m)\s*(?:的)?(?:简支|悬臂)?梁", text)
    if m:
        length = float(m.group(1))
        if length > 1000:
            length /= 1000.0
            notes.append(f"跨度疑为毫米，已按 {length:g} m 处理")
        p["length"] = length
    else:
        p["length"] = 10.0
        notes.append("未说明跨度，默认 10 m")
    m = re.search(
        r"(?:张拉力|预加力)\s*([0-9.]+)\s*(MN|兆牛|kN|KN|千牛|N|牛)?", text, re.I)
    if m:
        val = float(m.group(1))
        unit = (m.group(2) or "").lower()
        if unit in ("mn", "兆牛"):
            p["P_kN"] = val * 1000.0
        elif unit in ("n", "牛"):
            p["P_kN"] = val / 1000.0
        else:
            p["P_kN"] = val
    else:
        p["P_kN"] = 1000.0
        notes.append("未说明张拉力，默认 1000 kN")
    m = re.search(r"矢高\s*([0-9.]+)\s*(?:米|m)?", text)
    if m:
        sag = float(m.group(1))
        if re.search(r"向上|上缘", text):
            p["s"] = sag
        else:
            p["s"] = -sag
            if p.get("support") == "cantilever":
                notes.append("矢高向下（跨中筋更低），记为负值。两段悬臂的自由端下挠。")
            else:
                notes.append("矢高向下（跨中筋更低），记为负值，产生上拱")
    elif re.search(r"直线", text):
        p["s"] = 0.0
    else:
        p["s"] = -0.3
        notes.append("未说明矢高，按曲线束默认 0.3 m 向下")
    m = re.search(r"偏心\s*([0-9.]+)\s*(?:米|m)?", text)
    if m:
        ecc = float(m.group(1))
        p["e"] = -ecc if re.search(r"下缘", text) else ecc
    else:
        p["e"] = 0.0
    p["loss"] = 1.0
    m_ap = re.search(
        r"(?:钢束面积|束面积|预应力面积)\s*([0-9.]+)\s*"
        r"(mm²|mm2|平方毫米|cm²|cm2|平方厘米|m²|m2|平方米)?",
        text, re.I)
    if m_ap:
        aval = float(m_ap.group(1))
        unit = (m_ap.group(2) or "").lower().replace("²", "2")
        if unit in ("m2", "平方米"):
            p["Ap_mm2"] = aval * 1e6
        elif unit in ("cm2", "平方厘米"):
            p["Ap_mm2"] = aval * 100.0
        elif unit in ("mm2", "平方毫米"):
            p["Ap_mm2"] = aval
        elif aval >= 1.0:
            p["Ap_mm2"] = aval
            notes.append(f"钢束面积未写单位，{aval:g} 按 mm² 计")
        else:
            p["Ap_mm2"] = aval * 1e6
            notes.append(f"钢束面积 {aval:g} 小于 1，按 m² 换算成 {p['Ap_mm2']:g} mm²")
    else:
        p["Ap_mm2"] = 0.0
    m_fpk = re.search(
        r"(?:fpk|抗拉强度标准值)\s*([0-9.]+)\s*(?:MPa|兆帕)?", text, re.I)
    if m_fpk:
        p["fpk_MPa"] = float(m_fpk.group(1))
    else:
        p["fpk_MPa"] = 1860.0
        if p["Ap_mm2"] > 0:
            notes.append("钢绞线强度未说明，张拉控制应力上限按 1860 MPa 的 0.75 倍")
    if re.search(r"公路桥涵车道|JTG\s*D60|规范车道", text, re.I):
        p["lane_code"] = "JTG_D60"
        notes.append(
            "车道按 JTG D60-2015：qk=10.5 kN/m，Pk 在 5 m 与 50 m 之间线性内插。")
    else:
        p["lane_code"] = ""
    m_lane = re.search(
        r"车道(?:均布|荷载|活载)?\s*([0-9.]+)\s*"
        r"(?:kN/m|kn/m|千牛每米|千牛/米)?",
        text, re.I)
    if m_lane:
        p["lane_q_kNpm"] = float(m_lane.group(1))
        notes.append(
            f"车道均布 {p['lane_q_kNpm']:g} kN/m，向下。"
            "活载弯矩按影响线单独包络，不加进预应力位移。")
    else:
        p["lane_q_kNpm"] = 0.0
    m_mu = re.search(r"(?:汽车)?冲击系数\s*([0-9.]+)", text)
    if m_mu:
        raw_mu = float(m_mu.group(1))
        if raw_mu > 1.0:
            p["lane_impact"] = raw_mu
            notes.append(f"冲击系数 {raw_mu:g} 大于 1，按放大倍数 1+μ 使用。")
        else:
            p["lane_impact"] = 1.0 + raw_mu
            notes.append(
                f"冲击系数 μ={raw_mu:g}，车道荷载乘 {p['lane_impact']:g}。")
    else:
        p["lane_impact"] = 1.0
    if (p["lane_code"] == "JTG_D60" or p["lane_q_kNpm"]) and p["lane_impact"] == 1.0:
        if not re.search(r"密度\s*[0-9.]+", text):
            p["dens"] = 2500.0
            notes.append("未写密度，按 2500 kg/m³ 计算竖向基频。")
        notes.append("未写冲击系数，μ 按 JTG D60 由竖向基频自动计算。")
    p["n_seg"] = 2
    p["E"] = 2.0e11
    p["A"] = 0.01
    p["I"] = 0.01
    dphis = [float(x) for x in re.findall(r"徐变增量\s*([0-9.]+)", text)]
    p["creep_dphis"] = dphis
    p["creep_dphi"] = dphis[0] if dphis else 0.0
    if dphis:
        where = "自由端挠度" if p.get("support") == "cantilever" else "上拱"
        factor = 1.0 + sum(dphis)
        seq = "、".join(f"{v:g}" for v in dphis)
        notes.append(
            f"先按弹性模量张拉，再依次施加徐变增量 Δφ={seq}。"
            f"静定梁最终{where}约为瞬时值的 {factor:g} 倍。"
            "后一次增量仍按张拉完成时的内力计算，不把上一次的徐变位移再当成应力。"
            "轴力和弯矩保持张拉完成时的值，不再把整段加载乘 1+χφ。")
    m_phi = re.search(r"徐变系数\s*([0-9.]+)", text)
    m_rh = re.search(r"相对湿度\s*([0-9.]+)\s*%?", text)
    m_h = re.search(r"理论厚度\s*([0-9.]+)\s*(毫米|mm|米|m)?", text, re.I)
    m_grade = re.search(r"混凝土\s*C\s*([0-9.]+)", text, re.I)
    m_fcm = re.search(r"(?:圆柱体强度|fcm)\s*([0-9.]+)", text, re.I)
    m_t = re.search(r"(?:计算龄期|目标龄期)\s*([0-9.]+)\s*(?:天|日)?", text)
    if not m_t:
        m_t = re.search(r"(?<!加载)(?<!张拉)龄期\s*([0-9.]+)\s*(?:天|日)?", text)
    m_t0 = re.search(r"(?:加载龄期|张拉龄期)\s*([0-9.]+)\s*(?:天|日)?", text)
    if dphis:
        p["creep_phi"] = 0.0
    elif m_phi:
        p["creep_phi"] = float(m_phi.group(1))
        notes.append(
            f"徐变按全模型一个系数 φ={p['creep_phi']:g}，老化系数 χ 默认 0.8。"
            "刚度折成 E/(1+χφ)，位移约放大到 1+χφ 倍。"
            "这不是按应力历史逐阶段累加的徐变。")
        if m_rh and m_h:
            notes.append("写了徐变系数，不再改用湿度、理论厚度的规范曲线。")
    elif m_rh and m_h:
        rh = float(m_rh.group(1))
        h = float(m_h.group(1))
        unit = (m_h.group(2) or "").lower()
        if unit in ("米", "m") or (not unit and h < 5.0):
            h *= 1000.0
            notes.append(f"理论厚度按米换算为 {h:g} mm。")
        if m_fcm:
            fcm = float(m_fcm.group(1))
        elif m_grade:
            fcu = float(m_grade.group(1))
            fcm = 0.8 * fcu + 8.0
            notes.append(f"混凝土 C{fcu:g} 的圆柱体平均强度取 fcm=0.8fcu,k+8={fcm:g} MPa。")
        else:
            fcm = 40.0
            notes.append("未写混凝土强度，圆柱体平均强度按 C40 的 fcm=40 MPa。")
        t0 = float(m_t0.group(1)) if m_t0 else 7.0
        phi0, beta_h = jtg3362_nominal_creep(rh, h, fcm, t0)
        p["creep_phi"] = 0.0
        p["creep_rh"] = rh
        p["creep_h"] = h
        p["creep_fcm"] = fcm
        p["creep_t0"] = t0
        if m_t:
            p["creep_t_end"] = float(m_t.group(1))
        ts = _drying_start_days(text)
        if ts is not None:
            p["shrinkage_ts"] = ts
        notes.append(
            f"徐变按 JTG 3362 附录 C.2.1：相对湿度 {rh:g}%、理论厚度 {h:g} mm、"
            f"fcm={fcm:g} MPa、加载龄期 {t0:g} 天，名义系数 φ0={phi0:.3f}，βH={beta_h:.1f}。"
            "这不是 φ0=2、βH=700 的简化曲线。阶段求解用相邻龄期的差值。"
            + (f"干燥从第 {ts:g} 天起，参与受力之前的收缩不进入平衡。"
               if ts is not None else "没写收缩开始龄期，干燥从加载龄期起算。"))
    elif m_t:
        t0 = float(m_t0.group(1)) if m_t0 else 7.0
        p["creep_phi"] = creep_phi_from_age(float(m_t.group(1)), t0)
        notes.append(
            f"由计算龄期 {float(m_t.group(1)):g} 天、加载龄期 {t0:g} 天，"
            f"按简化曲线得到 φ={p['creep_phi']:.3f}（φ0=2，βH=700，指数 0.3）。"
            "再按 1+χφ 放大位移。这不是逐阶段应力历史徐变。")
    else:
        p["creep_phi"] = 0.0
    m = re.search(r"老化系数\s*([0-9.]+)", text)
    p["creep_chi"] = float(m.group(1)) if m else 0.8
    m = re.search(r"收缩应变\s*([0-9.]+(?:e-?[0-9]+)?)", text, re.I)
    if m:
        p["shrinkage_ecs"] = float(m.group(1))
        notes.append(
            f"自由收缩应变 {p['shrinkage_ecs']:g}，正值表示缩短。"
            "只在单元进入模型时施加一次，轴向缩短约 ε·L，不随徐变系数或徐变增量再乘。")
    else:
        p["shrinkage_ecs"] = 0.0
    notes.append("截面暂用基准梁 E=200 GPa、I=0.01 m⁴，便于和 −Pe·s·L²/(12EI) 对拍")
    return p, notes


def _extract_length_after(text: str, anchor_re: re.Pattern, labels: tuple[str, ...],
                          default_unit: str = "mm") -> float | None:
    """在锚点短语（如「索鞍顶推」）之后就近抽取一个长度，统一换算成 m。

    先找紧跟锚点的「标签 + 数值 + 单位」，再退化为锚点后第一个带单位数值。
    单位缺省时按 default_unit（顶推工程习惯是 mm）。避免把跨径等别的数值
    误读成顶推量——只搜索锚点后 60 字以内。
    """
    m = anchor_re.search(text)
    if not m:
        return None
    from nl_parser import _to_m

    tail = text[m.end():m.end() + 60]
    # 数值 + 可选单位（长单位优先，避免 "m" 被当成毫米前缀）
    unit_re = r"(毫米|厘米|公分|mm|cm|米|m)\b"
    # 带标签的显式写法优先：「顶推量 50mm」「顶推 5cm」
    for lab in labels:
        mm = re.search(re.escape(lab) + r"[\s:：为约]*?([0-9]+(?:\.[0-9]+)?)"
                       r"\s*(" + unit_re + r")?", tail, re.I)
        if mm:
            unit = mm.group(2) or default_unit
            return _to_m(float(mm.group(1)), unit)
    # 退化：锚点后第一个「数值 + 单位」；无单位则按 default_unit
    mm = re.search(r"([0-9]+(?:\.[0-9]+)?)\s*(" + unit_re + r")", tail, re.I)
    if mm:
        return _to_m(float(mm.group(1)), mm.group(2))
    return None


# 分级顶推（opt-in）：命中「分级/逐级/逐阶段 顶推」才解析为一个累计目标序列。
# 多个 Δ 用「、/,/→/;/然后/再」分隔，每个可带单位（缺省 mm，与单次顶推一致）。
_STAGE_JACK_RE = re.compile(
    r"(?:分级|逐级|逐阶段|分阶段|分步)\s*顶推|顶推\s*(?:分[级阶]|逐[级阶])")


def _extract_stage_jack(text: str) -> list[float] | None:
    """抽取分级顶推的累计目标序列（m）；未命中或非递增返回 None。"""
    m = _STAGE_JACK_RE.search(text)
    if not m:
        return None
    from nl_parser import _to_m

    tail = text[m.end():m.end() + 120]
    unit_re = r"(?:毫米|厘米|公分|mm|cm|米|m)"
    # 抓所有「数值 + 可选单位」；分隔符只用来切词，这里按数值序列取。
    found = re.findall(r"([0-9]+(?:\.[0-9]+)?)\s*(" + unit_re + r")?", tail, re.I)
    vals: list[float] = []
    for num, unit in found:
        v = _to_m(float(num), unit or "mm")
        if not vals or v > vals[-1]:       # 严格递增去重（同值重复无意义）
            vals.append(v)
    if len(vals) < 2:
        return None
    return vals


def _box_parts_of(p: dict[str, Any], key: str,
                  parts: tuple[str, ...]) -> tuple[float, ...] | None:
    """界面的分项截面输入 → 元组（`key` 本身没给时才看分项）。

    为什么要有分项：参数面板只支持 float/int/choice/bool/text 五种控件
    （`_render_field`），四元组截面没有对应控件。把 `cross_box` 拆成
    `cross_box_b / _h / _tf / _tw` 四个 number_input 是唯一能做到"可见、
    可校验、不靠手写 JSON"的方式。

    约定：**全空或全 0 = 不启用**（返回 None，既有口径逐位不变）；
    给了但没给全、或给了 ≤0 的数，一律报错——不能让"只填了半截"静默
    变成"没启用"，那是用户看不见的口径变化。
    """
    n = len(parts)
    vals = [p.get(f"{key}_{s}") for s in parts]
    given = [v for v in vals if v is not None and v != ""]
    if not given:
        return None
    if len(given) != n:
        raise ValueError(
            f"{key} 的 {n} 项（{'、'.join(f'{key}_{s}' for s in parts)}）"
            f"要么全给，要么全留空/全 0；实得 {vals!r}")
    nums = [float(v) for v in vals]
    if all(x == 0.0 for x in nums):
        return None
    if any(x <= 0.0 for x in nums):
        raise ValueError(
            f"{key} 的 {n} 项必须全为正数（全 0 = 不启用），收到 {nums!r}")
    return tuple(nums)


def _cross_box_of(p: dict[str, Any]) -> tuple[float, float, float, float] | None:
    """参数里的真实横梁箱形截面 (b,h,tf,tw)；缺省 None = 旧口径（主梁半截面）。

    两种来源：`cross_box` 直接给四元组（自然语言/脚本），或界面的四个
    分项（`cross_box_b` 等）。
    """
    v = p.get("cross_box")
    if v is None:
        return _box_parts_of(p, "cross_box", ("b", "h", "tf", "tw"))
    try:
        b, h, tf, tw = (float(x) for x in v)
    except (TypeError, ValueError):
        raise ValueError(
            f"cross_box 必须是 (b, h, tf, tw) 四个数，收到 {v!r}") from None
    return (b, h, tf, tw)


def _cross_spacing_of(p: dict[str, Any]) -> float | None:
    """参数里的真实横梁间距 m；缺省 None = 不折算等效根数。

    ``0`` 与缺省同义（界面控件的"不启用"值），负数报错——不能把
    "没填"和"填错"混成一个静默分支。
    """
    v = p.get("cross_spacing")
    if v is None or v == "":
        return None
    f = float(v)
    if f == 0.0:
        return None
    if f < 0.0:
        raise ValueError(f"cross_spacing 必须为正数，收到 {v!r}")
    return f


def _cross_deck_of(p: dict[str, Any]) -> tuple[float, float] | None:
    """参数里的桥面板 (板厚, 有效翼缘宽度) m；缺省 None = 横梁按裸箱形截面。"""
    v = p.get("cross_deck")
    if v is None or v == "":
        return _box_parts_of(p, "cross_deck", ("tt", "bt"))
    try:
        tt, bt = (float(x) for x in v)
    except (TypeError, ValueError):
        raise ValueError(
            f"cross_deck 必须是 (桥面板厚度, 有效翼缘宽度) 两个数，收到 {v!r}"
        ) from None
    return (tt, bt)


def _rib_brace_box_of(p: dict[str, Any]) -> tuple[float, float, float, float] | None:
    """拱肋横撑截面：`rib_brace_box` 四元组或界面分项；缺省 None。"""
    v = p.get("rib_brace_box")
    if v is None or v == "":
        return _box_parts_of(p, "rib_brace", ("b", "h", "tf", "tw"))
    try:
        b, h, tf, tw = (float(x) for x in v)
    except (TypeError, ValueError):
        raise ValueError(
            f"rib_brace_box 必须是 (b, h, tf, tw) 四个数，收到 {v!r}") from None
    return (b, h, tf, tw)


def _tower_strut_count_of(p: dict[str, Any]) -> int:
    """塔柱横梁道数（双索面生效）。默认 3 道，0 = 不加。

    默认 3 而不是沿用建造器的高度比 `(0.5, 0.75, 1.0)`：NL 路径的塔分段数
    由建造器决定（斜拉 12 层），写死高度比会落到**没有节点**的标高上而
    报错；`tower_strut_count` 由镜像函数按实际节点等分取，永远命中。
    """
    v = p.get("tower_strut_count")
    if v is None or v == "":
        return 3
    n = int(v)
    if n < 0:
        raise ValueError(f"tower_strut_count 不能为负，收到 {v!r}")
    return n


def _note_cable_planes(text: str, p: dict[str, Any], notes: list[str]) -> None:
    """双索面是 opt-in 几何开关，**不是**维度开关。

    用户明确口径：仅写「双索面」仍按默认 2d 分类；只有同时出现
    「三维/空间/偏载/扭转」等词才切 3d 并真正生成第二索面。
    """
    if _DUAL_PLANE_RE.search(text):
        p["cable_planes"] = 2
        notes.append(
            "描述写了双索面：三维模式将按 y=±B/2 建双梁线+横梁+双索面。"
            "注意「双索面」本身不切换维度；要做三维计算请同时写明"
            "「三维/空间/偏载/扭转/横向分布」之一。")
    else:
        p["cable_planes"] = 1


def _note_cable_system(text: str, p: dict[str, Any], notes: list[str],
                       *, is_2d: bool) -> None:
    """悬臂施工与成桥必须是同一套约束。合拢后不能改成半漂浮。"""
    wants_float = bool(_FLOATING_RE.search(text))
    wants_fixed = bool(_FIXED_RE.search(text))
    if is_2d:
        p["system"] = "fixed"
        if p.get("staged") and wants_float:
            p["system_conflict"] = True
            notes.append("二维平面模型按塔梁固结建立，不能在悬臂施工之后改成半漂浮。")
        elif wants_float:
            notes.append("二维平面斜拉桥按塔梁固结建立，不按半漂浮。"
                         "半漂浮成桥请使用三维模型，并且不要同时写悬臂施工。")
        return
    if p.get("staged") and wants_float:
        p["system"] = "fixed"
        p["system_conflict"] = True
        notes.append("悬臂施工与半漂浮成桥不能写在同一次计算里。"
                     "内核不能在合拢后解除塔梁临时固结。")
    elif p.get("staged") or wants_fixed:
        p["system"] = "fixed"
        notes.append("结构体系按塔梁固结。悬臂施工与成桥使用同一套约束，合拢后不解除。")
    else:
        p["system"] = "semi"
        if wants_float:
            notes.append("结构体系按半漂浮成桥，不进入悬臂施工阶段。")


def _drying_start_days(text: str) -> float | None:
    """收缩开始龄期。没写就返回 None，干燥从加载龄期起算。"""
    m = re.search(r"(?:收缩开始龄期|干燥开始龄期|养护结束)\s*([0-9.]+)\s*(?:天|日)?", text)
    return float(m.group(1)) if m else None


def _note_cantilever_schedule(text: str, p: dict[str, Any], notes: list[str]) -> None:
    """句子里的加载龄期和每段工期。没写就保持 7 天，不在这里再声明一遍默认值。"""
    m_age = re.search(r"(?:加载龄期|张拉龄期)\s*([0-9.]+)\s*(?:天|日)?", text)
    m_cycle = re.search(
        r"(?:每段工期|节段周期|施工周期|悬臂周期|每段)\s*([0-9.]+)\s*(?:天|日)", text)
    if not m_age and not m_cycle:
        return
    age = float(m_age.group(1)) if m_age else 7.0
    cycle = float(m_cycle.group(1)) if m_cycle else 7.0
    if m_age:
        p["load_age_days"] = age
    if m_cycle:
        p["cycle_days"] = cycle
    notes.append(
        f"悬臂第一段末龄期 {age:g} 天，之后每段加 {cycle:g} 天，含合拢和二期。"
        "这是句子里的工期，不是现场进度。合拢后不解除塔梁固结。")


def _note_cantilever_creep(text: str, p: dict[str, Any], notes: list[str]) -> None:
    """悬臂斜拉没写湿度和理论厚度时保持 φ0=2。写齐了、又没写徐变系数，才改规范曲线。"""
    m_rh = re.search(r"相对湿度\s*([0-9.]+)\s*%?", text)
    m_h = re.search(r"理论厚度\s*([0-9.]+)\s*(毫米|mm|米|m)?", text, re.I)
    if re.search(r"徐变系数", text):
        if m_rh and m_h:
            notes.append("写了徐变系数，悬臂施工仍用 φ0=2、βH=700，不改用湿度曲线。")
        return
    if not m_rh:
        if _drying_start_days(text) is not None:
            notes.append("写了收缩开始龄期，但没有湿度，不按规范收缩曲线计算。")
        return
    rh = float(m_rh.group(1))
    h = 0.0
    if m_h:
        h = float(m_h.group(1))
        unit = (m_h.group(2) or "").lower()
        if unit in ("米", "m") or (not unit and h < 5.0):
            h *= 1000.0
            notes.append(f"理论厚度按米换算为 {h:g} mm。")
    m_grade = re.search(r"混凝土\s*C\s*([0-9.]+)", text, re.I)
    m_fcm = re.search(r"(?:圆柱体强度|fcm)\s*([0-9.]+)", text, re.I)
    if m_fcm:
        fcm = float(m_fcm.group(1))
    elif m_grade:
        fcu = float(m_grade.group(1))
        fcm = 0.8 * fcu + 8.0
        notes.append(f"混凝土 C{fcu:g} 的圆柱体平均强度取 fcm=0.8fcu,k+8={fcm:g} MPa。")
    else:
        fcm = 0.8 * 50.0 + 8.0
        notes.append("未写混凝土强度，主梁按 C50，圆柱体平均强度 fcm=48 MPa。")
    t0 = float(p.get("load_age_days") or 7.0)
    p["creep_rh"] = rh
    p["creep_h"] = h
    p["creep_fcm"] = fcm
    ts = _drying_start_days(text)
    if ts is not None:
        p["shrinkage_ts"] = ts
    if h > 0.0:
        phi0, beta_h = jtg3362_nominal_creep(rh, h, fcm, t0)
        thick = (f"理论厚度 {h:g} mm，名义系数 φ0={phi0:.3f}，βH={beta_h:.1f}。")
    else:
        thick = ("未写统一理论厚度。主梁按闭合外轮廓、桥塔按实心周长，分别取 h=2A/u。"
                 "拉索不取。")
    notes.append(
        f"悬臂徐变按 JTG 3362 附录 C.2.1：相对湿度 {rh:g}%，{thick}"
        f"fcm={fcm:g} MPa、加载龄期 {t0:g} 天。"
        "这不是 φ0=2、βH=700。合拢后的塔梁固结不因这条曲线而解除。"
        + (f"干燥从第 {ts:g} 天起，参与受力之前的收缩不进入平衡。"
           if ts is not None else ""))


def extract_3d_params(text: str, kind: str) -> tuple[dict[str, Any], list[str]]:
    """三维（及 2D 索承体系）的规则解析：只抽参数、不建造。

    与 `bridge_spec.extract_bridge_params` 同一套做法：抓不到的用工程默认值，
    并在 `notes` 里逐条列出"替你默认了什么"。三维参数名与二维不同
    （sp1/Lm/Ht 而不是 span/rise），所以不能复用那张正则表。

    档三起也承接 `cable_stayed_2d` / `suspension_2d`：它们与三维共用同一套
    工程参数（Lm/Ls/Ht/sag/A…），只少了 method/fpu/erection/lane_count 等
    三维项。用 `base`（去掉 `_2d` 后缀）做分支分发，默认值读 `d = DEFAULTS[kind]`。

    一个刻意的取舍：**不做"两者择一"的猜测**。斜拉桥说"跨度 200 米"，
    按主跨理解是对的；说"边跨 80、中跨 200" 也能对上。但如果一句话同时
    出现"主跨 200 边跨 80"，正则各取各的，不需要判断谁是谁。
    """
    from bridge_spec import _grab
    from units_guard import guard_bridge_span, guard_units

    base = kind.replace("_2d", "")          # cable_stayed_2d→cable_stayed 等
    is_2d = kind.endswith("_2d")
    d = DEFAULTS[kind]
    p: dict[str, Any] = {}
    notes: list[str] = []

    def grab(key: str, *names: str) -> bool:
        v = _grab(text, *names)
        if v is None:
            return False
        p[key] = v
        return True

    def default(key: str, label: str) -> None:
        notes.append(f"未说明{label}，默认 {d[key]:g}")

    if base == "cable_stayed":
        _note_cable_planes(text, p, notes)
        if not grab("Lm", "主跨", "跨径", "主孔"):
            if grab("Lm", "跨度", "总长", "全长"):
                notes.append(f"只给了一个跨度，按主跨 {p['Lm']:g} m 处理")
            else:
                p["Lm"] = d["Lm"]
                default("Lm", "主跨")
        # 单位哨兵必须跑在**派生默认值之前**：否则先用 200000 推出"塔高 60000 m"，
        # 再回头把主跨改成 200 m，提示里就会出现"边跨按 0.4×主跨 = 80000 m"
        # 紧接着"边跨 80000 疑为 mm，已按 80 m 处理"这种自相矛盾的两行。
        p["Lm"] = guard_bridge_span(float(p["Lm"]), notes)
        if not grab("Ls", "边跨", "边孔"):
            p["Ls"] = round(float(p["Lm"]) * 0.4, 1)
            notes.append(f"未说明边跨，按经验取 0.4×主跨 = {p['Ls']:g} m")
        if not grab("Ht", "塔高", "索塔高", "塔柱高"):
            p["Ht"] = round(float(p["Lm"]) * 0.3, 1)
            notes.append(f"未说明塔高，按 0.3×主跨 = {p['Ht']:g} m")
        m = re.search(r"每塔每侧\s*(\d+)|(\d+)\s*对索|(\d+)\s*根索", text)
        if m:
            p["n"] = int(next(g for g in m.groups() if g))
        else:
            p["n"] = d["n"]
            default("n", "每塔每侧索数")
        if not grab("h", "主梁高", "梁高"):
            p["h"] = round(float(p["Lm"]) / 80.0, 2)
            notes.append(f"未说明主梁高，按 L/80 = {p['h']:g} m")
        if not grab("B", "主梁宽", "桥宽", "箱宽"):
            p["B"] = d["B"]
            default("B", "主梁宽")
        if not grab("q", "恒载", "桥面荷载", "均布荷载"):
            p["q"] = d["q"]
            default("q", "桥面恒载")
        m = re.search(r"(\d+(?:\.\d+)?)\s*(?:mm2|mm²|平方毫米)", text)
        if m:
            p["A"] = float(m.group(1))
        else:
            p["A"] = d["A"]
            default("A", "单索面积")
        # 悬臂施工 + 张拉：识别施工关键词。悬索桥的施工叫"分级找形"，斜拉桥
        # 的施工叫"悬臂施工 + 逐段张拉"，两条路在建造器里是两套 stage 序列。
        if re.search(r"悬臂施工|悬臂|悬拼|挂篮|逐段|逐节|分段施工|施工阶段"
                     r"|平衡悬臂|悬浇|从塔|向两侧", text):
            p["staged"] = True
            notes.append("识别到悬臂施工，生成「桥塔+0号块 → 悬臂逐段张拉 → 合拢 "
                         "→ 二期铺装" + ("" if is_2d else "+二次调索") + "」阶段序列")
        else:
            p["staged"] = d["staged"]
        if (not is_2d) and re.search(r"非线性施工|几何非线性施工", text):
            p["staged"] = True
            p["nonlinear_stages"] = True
            notes.append("识别到非线性施工：悬臂阶段改用共转全量平衡，"
                         "索力由无应力索长命中。")
        elif ((not is_2d) and p.get("staged")
              and float(p.get("Lm") or 0.0) >= CABLE_STAYED_LARGE_SPAN_M):
            if re.search(r"线性施工|线性阶段", text):
                p["nonlinear_stages"] = False
                notes.append(
                    f"主跨达到 {CABLE_STAYED_LARGE_SPAN_M:g} m，但写明了线性施工，"
                    "仍走线性阶段。")
            else:
                p["nonlinear_stages"] = True
                notes.append(
                    f"主跨达到 {CABLE_STAYED_LARGE_SPAN_M:g} m，悬臂施工改用非线性阶段。"
                    f"短于 {CABLE_STAYED_LARGE_SPAN_M:g} m 仍走线性阶段；"
                    "写「线性施工」可以强制保持线性。")
        _note_cable_system(text, p, notes, is_2d=is_2d)
        if p.get("staged"):
            _note_cantilever_schedule(text, p, notes)
            _note_cantilever_creep(text, p, notes)
            m_end = re.search(r"(?:计算龄期|目标龄期)\s*([0-9.]+)\s*(?:天|日)?", text)
            if is_2d and m_end and float(p.get("creep_rh") or 0.0) > 0.0:
                p["creep_t_end"] = float(m_end.group(1))
                notes.append(
                    f"二维斜拉在施工阶段之后加一段到 {p['creep_t_end']:g} 天。"
                    "混凝土梁和桥塔按这条曲线徐变、收缩，拉索保持弹性。")
        # 二期恒载（铺装+护栏）：单独给出才拆分 q1=q−q2，否则二期=0 全算一期。
        m2 = re.search(r"二期(?:恒载|铺装|荷载|桥面)?\s*"
                       r"([0-9]+(?:\.[0-9]+)?)\s*(?:kN/m|kN|kn/m|KN/m)", text)
        if m2:
            p["q2_deck"] = float(m2.group(1))
            notes.append(f"二期恒载 {p['q2_deck']:g} kN/m（一期 = 桥面恒载 − 二期）")
        else:
            p["q2_deck"] = d["q2_deck"]
        p["retune"] = d.get("retune", True)
        if is_2d and re.search(r"车道|活载|影响线|汽车荷载|JTG\s*D60", text, re.I):
            p["lane"] = True
            notes.append(
                "2D 斜拉活载按线性影响线最不利布载。索按线弹性杆，"
                "不是成桥切线刚度，不含 Ernst 与几何刚度。")
        elif is_2d:
            p["lane"] = bool(d.get("lane", False))
    elif base == "suspension":
        _note_cable_planes(text, p, notes)
        # 体系：只有两个选项，关键词足够，不必等 LLM。同时接受"锚在梁上"
        # 这类说法——用户描述体系时往往不说"自锚"三个字。
        if re.search(r"自锚|锚在梁|锚于梁|锚在加劲梁", text):
            p["system"] = "SELF"
        elif re.search(r"地锚|锚碇|隧道锚|重力锚", text):
            p["system"] = "EARTH"
        else:
            p["system"] = d["system"]
            notes.append(f"未说明体系，默认{'地锚式' if d['system'] == 'EARTH' else '自锚式'}"
                         "（自锚式请写明「自锚式」）")
        # 索鞍顶推（opt-in，仅三维悬索桥）：命中「索鞍顶推」才解析位移量。
        # 单位默认 mm（工程习惯），也接受 m / cm；Δ>0 触发三节点 CE 耦合，
        # 未写明量值时给一个占位正量并由提示要求用户确认，而不是静默忽略。
        # 分级顶推（opt-in）：命中「分级/逐级顶推 + 多个 Δ」时生成累计目标序列，
        # 差分为阶段增量 δ_i 写进 *STAGE CE=（见 索鞍顶推CE耦合规格.md §8）。
        # 单次「索鞍顶推 50mm」仍走上面的 saddle_jack_dx 路径，互不影响。
        stages_dx = _extract_stage_jack(text)
        if stages_dx is not None:
            p["jack_stages"] = stages_dx
            notes.append(
                f"识别到分级顶推：{len(stages_dx)} 级累计目标 "
                f"{[round(x * 1000, 3) for x in stages_dx]} mm → 逐阶段 CE 耦合"
                "（建造器内部差分为每阶段增量 δ）")
        elif _SADDLE_JACK_RE.search(text):
            dx = _extract_length_after(text, _SADDLE_JACK_RE,
                                       ("顶推量", "顶推位移", "顶推", "位移"),
                                       default_unit="mm")
            if dx is None or dx <= 0:
                notes.append("识别到「索鞍顶推」但没读到正的顶推量"
                             "（如「索鞍顶推 50 mm」）；本次不生成 CE，请补齐顶推量")
            else:
                p["saddle_jack_dx"] = dx
                notes.append(f"索鞍顶推 Δ={dx * 1000:g} mm → 三维 CE 耦合（口径 C："
                             "主缆端相对塔顶纵向滑移 Δ）")
        if not grab("Lm", "主跨", "跨径", "主孔"):
            if grab("Lm", "跨度", "总长", "全长"):
                notes.append(f"只给了一个跨度，按主跨 {p['Lm']:g} m 处理")
            else:
                p["Lm"] = d["Lm"]
                default("Lm", "主跨")
        p["Lm"] = guard_bridge_span(float(p["Lm"]), notes)
        # 边跨：**不给默认值**，交给建造器按体系算（自锚式取平衡边跨）。
        # 在这里随手写个 0.4L，自锚式的梁端就会被主缆拔起来。
        if not grab("Ls", "边跨", "边孔"):
            p["Ls"] = 0.0
            notes.append("未说明边跨，按体系自动取：自锚式取平衡边跨 √(2HΔz/q)"
                         "（锚点主缆水平），地锚式取 1/3 主跨")
        else:
            L_bal = 0.0
            if p.get("Lm"):
                L_bal = float(p["Lm"]) / 3.0
            if p.get("system") == "SELF" and L_bal and p["Ls"] < 0.8 * L_bal:
                notes.append(f"自锚式边跨 {p['Ls']:g} m 明显短于平衡边跨附近值，"
                             "梁端可能出现向上的支反力（需抗拔支座或压重）")
        # 矢跨比：接受「1/10」「矢跨比 0.1」「矢高 30 米」三种说法
        m = re.search(r"矢跨比\s*1\s*[/:：]\s*(\d+(?:\.\d+)?)", text)
        if m:
            p["sag"] = float(m.group(1))
        else:
            m = re.search(r"矢跨比\s*([0-9.]+)", text)
            if m and float(m.group(1)) < 1.0:
                p["sag"] = round(1.0 / max(float(m.group(1)), 1e-6), 1)
            else:
                m = re.search(r"矢高\s*([0-9.]+)\s*(?:m|米)", text)
                if m and p.get("Lm"):
                    p["sag"] = round(float(p["Lm"]) / max(float(m.group(1)), 1e-6), 1)
                else:
                    p["sag"] = d["sag"]
                    default("sag", "矢跨比 1/n")
        if not grab("h", "主梁高", "加劲梁高", "梁高"):
            p["h"] = max(2.0, round(float(p["Lm"]) / 100.0, 2))
            notes.append(f"未说明加劲梁高，按 L/100 = {p['h']:g} m")
        for key, names, label in (
            ("B", ("主梁宽", "桥宽", "加劲梁宽"), "加劲梁宽"),
            ("q", ("恒载", "桥面荷载", "均布荷载"), "桥面恒载"),
            ("panel", ("吊索间距", "吊索间距离"), "吊索间距"),
        ):
            if not grab(key, *names):
                p[key] = d[key]
                default(key, label)
        # 缆索面积单位是 mm²，不是长度——不能走 _grab 的 _to_m 换算，否则
        # 「主缆面积 280000 mm²」会被除以 1000 变成 280 m²。
        def _area(*names: str) -> float | None:
            for nm in names:
                m = re.search(nm + r"[\s:：为约]*?([0-9]+(?:\.[0-9]+)?)"
                              r"\s*(?:mm2|mm²|平方毫米|mm)", text, re.I)
                if m:
                    return float(m.group(1))
            return None

        for key, names, label in (
            ("A", ("主缆面积",), "单根主缆面积"),
            ("Ah", ("吊索面积",), "单根吊索面积"),
        ):
            v = _area(*names)
            if v is None:
                p[key] = d[key]
                default(key, label)
            else:
                p[key] = v
        # 协作体系（斜拉-悬索）即使先按 2d 解析，from_text 随后也必切 3d——
        # 荷载参数（二期/车道数/施工吊装）必须在切换前就提取，
        # 且不能追加「2D 悬索不做…」这类与最终建模不符的误导 note。
        treat_as_3d = (not is_2d) or bool(_COMBO_STAY_SUSP_RE.search(text))
        if treat_as_3d:
            # 默认值源：协作体系先按 2d 解析时 d=DEFAULTS["suspension_2d"]，
            # 它没有 q2_deck/lane_count/erection* 这些 3D 键——必须改用
            # DEFAULTS["suspension"]，否则 KeyError。
            d3d = DEFAULTS["suspension"] if is_2d else d
            # 二期铺装：与一期拆分（一期 = q - q2），供施工阶段分级施加。
            m = re.search(r"二期(?:恒载|铺装|荷载|自重)?[\s:：为约]*"
                          r"([0-9]+(?:\.[0-9]+)?)\s*(?:kN/m|kn/m|kN·m-1|千牛/米)",
                          text, re.I)
            if m:
                p["q2_deck"] = float(m.group(1))
            else:
                p["q2_deck"] = d3d["q2_deck"]
            # 车道数：多车道横向折减系数按 JTG D60 表 4.3.1-5。
            m = re.search(r"(?:双向|单向)?[\s]*([一二三四五六七八1-8])\s*车道", text)
            if m:
                cn = {"一": 1, "二": 2, "三": 3, "四": 4, "五": 5, "六": 6,
                      "七": 7, "八": 8}.get(m.group(1))
                n_lane = cn if cn is not None else int(m.group(1))
                p["lane_count"] = n_lane
                p["lane_reduction"] = _LANE_REDUCTION.get(n_lane, 0.78)
            else:
                p["lane_count"] = d3d["lane_count"]
                p["lane_reduction"] = d3d["lane_reduction"]
                notes.append(f"未说明车道数，默认 {d3d['lane_count']:g}")
            # 施工阶段：出现吊装/合拢/施工等过程描述才生成
            # （空缆 → 从跨中对称吊装 → 合拢 → 铺装）。
            if re.search(r"施工阶段|施工过程|吊装|合拢|对称吊装|从跨中|从中间", text):
                p["erection"] = True
                m = re.search(r"每次(?:对称)?吊装\s*(\d+)\s*(?:对|段|个)?", text)
                if m:
                    p["erection_panels"] = int(m.group(1))
                else:
                    p["erection_panels"] = d3d["erection_panels"]
            else:
                p["erection"] = d3d["erection"]
                p["erection_panels"] = d3d["erection_panels"]
        else:
            # 2D 平面悬索只做成桥态一次静力：无二期拆分 / 车道数 / 施工阶段。
            # 描述里若提了这些，如实提示"2D 简化暂不承载"，不静默忽略。
            if re.search(r"二期|铺装", text):
                notes.append("2D 悬索桥只做成桥态一次静力，二期铺装已并入桥面恒载 q")
            if re.search(r"车道|活载|影响线|汽车荷载|JTG\s*D60", text, re.I):
                p["lane"] = True
                notes.append(
                    "2D 悬索活载按线性影响线最不利布载。主缆和吊索按线弹性杆，"
                    "不是成桥切线刚度，不含 Ernst 与几何刚度。")
            if re.search(r"施工|吊装|合拢", text):
                notes.append("2D 悬索桥暂不做施工阶段模拟（分级找形走三维 erection）")
        # ---- 斜拉-悬索协作（§3.7 口径参数）----
        # 不放在 `if not is_2d:` 内：from_text 对未写「三维」的协作描述先按
        # 2d 解析、再自动切 3d，参数必须在切换前就落到 params 里。
        # 默认值源固定用 3D 的 DEFAULTS["suspension"]（suspension_2d 无这些键）。
        if _COMBO_STAY_SUSP_RE.search(text) and not _COMBO_ARCH_RE.search(text):
            d3 = DEFAULTS["suspension"]
            p["combo_kind"] = "STAY_SUSP"
            m = re.search(r"悬索段\s*(?:占|为|占比)?\s*"
                          r"([0-9]+(?:\.[0-9]+)?)\s*[%％]?", text)
            if m:
                v = float(m.group(1))
                p["susp_fraction"] = v / 100.0 if v > 1.0 else v
            else:
                p["susp_fraction"] = d3["susp_fraction"]
                notes.append("未说明主跨悬索段占比，默认 "
                             f"{d3['susp_fraction']:g}（§3.7 口径）")
            m = re.search(r"塔高\s*(?:约|为)?\s*1\s*[/:：]\s*(\d+(?:\.\d+)?)", text)
            p["tower_height_ratio"] = (
                round(1.0 / max(float(m.group(1)), 1e-6), 4) if m
                else d3["tower_height_ratio"])
            m = re.search(r"每侧\s*(\d+)\s*根\s*斜拉索", text)
            p["stay_per_side"] = int(m.group(1)) if m else d3["stay_per_side"]
            p["plane_count"] = int(p.get("cable_planes") or d3["plane_count"])
            p["coop_boundary_node"] = d3["coop_boundary_node"]
            p["stay_tension_main"] = d3["stay_tension_main"]
            p["stay_tension_side"] = d3["stay_tension_side"]
            p["side_stay_ratio"] = (
                0.5 if re.search(r"边跨[^，。；;]{0,16}?(?:一半|0\.5|1/2)", text)
                else d3["side_stay_ratio"])
            notes.append(
                "协作体系 §3.7 口径：悬索段占比 "
                f"{p['susp_fraction']:g}、边跨比 {p['side_stay_ratio']:g}、"
                f"塔高比 {p['tower_height_ratio']:g}（0=自动）、"
                f"索面数 {p['plane_count']}；主跨/边跨斜拉目标索力取默认 "
                f"{p['stay_tension_main']:g}/{p['stay_tension_side']:g} kN")
    elif base == "arch_3d":
        _note_cable_planes(text, p, notes)
        # 主跨：与斜拉/悬索同一套「先主跨后跨度」的优先级。
        if not grab("span", "主跨", "跨径", "主孔"):
            if not grab("span", "跨度", "总长", "全长"):
                # 「大跨度拱桥500米」里「跨度」被「拱桥」隔开，_grab 抓不到；
                # 单独抓紧贴「拱桥/拱」的裸数字。
                m = re.search(r"(?:拱桥|拱)\s*([0-9]+(?:\.[0-9]+)?)\s*(?:米|m|M)", text)
                if m:
                    p["span"] = float(m.group(1))
                    notes.append(f"从「拱桥 {p['span']:g} 米」识别主跨")
                else:
                    p["span"] = d["span"]
                    default("span", "主跨")
            else:
                notes.append(f"只给了一个跨度，按主跨 {p['span']:g} m 处理")
        p["span"] = guard_bridge_span(float(p["span"]), notes)
        if not grab("rise", "矢高", "拱矢高"):
            p["rise"] = round(float(p["span"]) / 5.0, 1)
            notes.append(f"未说明矢高，按 L/5 = {p['rise']:g} m")
        # 半跨吊装段数：显式「半跨 8 段」「分 8 段」「8 段吊装」；缺省 8。
        m = re.search(r"半跨\s*(\d+)\s*段|拱肋\s*分\s*(\d+)\s*段|分\s*(\d+)\s*段\s*(?:吊装|拼装)", text)
        if m:
            p["n_seg_half"] = int(next(g for g in m.groups() if g))
        else:
            p["n_seg_half"] = d["n_seg_half"]
            default("n_seg_half", "半跨吊装段数")
        # 截面/荷载：拱肋、主梁截面与吊杆/扣索面积属"拟定合理参数"，
        # 大多走默认；只抽显式给出的桥宽与恒载。
        for key, names, label in (
            ("deck_b", ("桥宽", "主梁宽", "桥面宽"), "主梁宽"),
            ("q_deck", ("一期恒载", "桥面恒载", "恒载", "均布荷载"), "一期恒载"),
        ):
            if not grab(key, *names):
                p[key] = d[key]
                default(key, label)
        # 二期铺装
        m2 = re.search(r"二期(?:恒载|铺装|荷载|自重)?[\s:：为约]*"
                       r"([0-9]+(?:\.[0-9]+)?)\s*(?:kN/m|kn/m|kN·m-1|千牛/米)", text, re.I)
        if m2:
            p["q2_deck"] = float(m2.group(1))
        else:
            p["q2_deck"] = d["q2_deck"]
            default("q2_deck", "二期恒载")
        # 车道数 → 桥宽（6 车道 → 24 m 桥面；给出桥宽时以桥宽为准，不覆盖）
        m3 = re.search(r"([一二三四五六七八1-8])\s*车道", text)
        if m3 and "deck_b" not in p:
            cn = {"一": 1, "二": 2, "三": 3, "四": 4, "五": 5, "六": 6,
                  "七": 7, "八": 8}.get(m3.group(1))
            n_lane = cn if cn is not None else int(m3.group(1))
            p["deck_b"] = round(3.75 * n_lane + 3.0, 1)
            notes.append(f"{n_lane} 车道按 3.75 m/车道 + 3 m 检修道取桥宽 "
                         f"{p['deck_b']:g} m")
        # 施工关键词已由 classify_text 判到 arch_3d，这里把施工顺序写清楚。
        notes.append("识别到拱肋分段吊装 + 斜拉扣索辅助，生成「拱脚段 → 对称吊装"
                     " + 扣索张拉 → 拱顶合拢 → 拆扣索 → 吊杆主梁 → 二期铺装」"
                     "阶段序列")
    elif base == "truss_3d":
        # 主跨：与拱桥同一套「先主跨后跨度」的优先级。
        if not grab("span", "主跨", "跨径", "主孔"):
            if not grab("span", "跨度", "总长", "全长"):
                p["span"] = d["span"]
                default("span", "跨度")
            else:
                notes.append(f"只给了一个跨度，按 {p['span']:g} m 处理")
        p["span"] = guard_bridge_span(float(p["span"]), notes)
        # 桁高：空间桁架的受力与挠度都靠它，缺省取 L/10（Warren 桁常规高跨比）。
        if not grab("depth", "桁高", "桁架高", "架高", "高度"):
            p["depth"] = round(float(p["span"]) / 10.0, 1)
            notes.append(f"未说明桁高，按 L/10 = {p['depth']:g} m")
        # 桥宽（两片主桁的间距）：缺省取跨度的 1/6，不小于 4 m。
        if not grab("width", "桥宽", "桁架间距", "两片桁架间距", "宽度"):
            p["width"] = max(4.0, round(float(p["span"]) / 6.0, 1))
            notes.append(f"未说明桥宽，按 L/6 = {p['width']:g} m")
        # 节间数：显式「8 个节间 / 分 8 节间 / 节间数 8」；缺省 8。
        m = re.search(r"(?:节间数|节间)\s*(?:为|是)?\s*(\d+)|(\d+)\s*个?(?:节间|格)", text)
        if m:
            p["n_panel"] = int(next(g for g in m.groups() if g))
        else:
            p["n_panel"] = d["n_panel"]
            default("n_panel", "节间数")
        if not grab("q_deck", "桥面恒载", "恒载", "均布荷载", "桥面荷载"):
            p["q_deck"] = d["q_deck"]
            default("q_deck", "桥面均布恒载")
        # 弦/腹/横联截面面积属"拟定合理参数"，大多走默认；只抽显式 mm²。
        def _area_mm2(*names: str) -> float | None:
            for nm in names:
                mm = re.search(nm + r"[\s:：为约]*?([0-9]+(?:\.[0-9]+)?)"
                               r"\s*(?:mm2|mm²|平方毫米|mm)", text, re.I)
                if mm:
                    return float(mm.group(1))
            return None

        for key, names, label in (
            ("A_chord", ("弦杆面积", "弦杆截面积"), "弦杆面积"),
            ("A_diag", ("腹杆面积", "腹杆截面积"), "腹杆面积"),
            ("A_lat", ("横向联系面积", "横联面积", "横向连接面积"), "横向联系面积"),
        ):
            v = _area_mm2(*names)
            if v is None:
                p[key] = d[key]
                default(key, label)
            else:
                p[key] = v
        notes.append("识别到空间桁架桥，生成两片竖向 Warren 桁架 + 上下弦横向联系"
                     "（横联 + 对角撑）的纯 TRUSS 三维模型，走线性阶段内核。")
    else:
        if not grab("sp1", "边跨"):
            p["sp1"] = d["sp1"]
            default("sp1", "边跨")
        if not grab("sp2", "中跨"):
            if grab("sp2", "跨度", "主跨"):
                notes.append(f"只给了一个跨度，按中跨 {p['sp2']:g} m 处理")
            else:
                p["sp2"] = d["sp2"]
                default("sp2", "中跨")
        p["sp2"] = guard_bridge_span(float(p["sp2"]), notes)   # 派生 h 之前先纠正
        if not grab("h", "梁高"):
            p["h"] = round(float(p["sp2"]) / 20.0, 2)
            notes.append(f"未说明梁高，按中跨 L/20 = {p['h']:g} m")
        for key, names, label in (
            ("B", ("箱宽", "桥宽"), "箱宽"),
            ("tf", ("顶板厚", "底板厚", "板厚"), "顶/底板厚"),
            ("tw", ("腹板厚",), "腹板厚"),
            ("q", ("均布荷载", "桥面荷载", "恒载"), "桥面均布荷载"),
            ("panel", ("横梁间距", "节段长"), "横梁间距"),
        ):
            if not grab(key, *names):
                p[key] = d[key]
                default(key, label)

    guard_units(p, base, notes)     # 单位哨兵用归一化键（2D 复用 3D 阈值表）
    return p, notes


def _supports_are_default(spec: ModelSpec) -> bool:
    """判断支座是否就是 ModelSpec 的默认布置（单跨/多跨等分铰支）。"""
    if spec.n_spans <= 1:
        want = [(0.0, "pinned"), (spec.length, "pinned")]
    else:
        want = [(spec.length * i / spec.n_spans, "pinned")
                for i in range(spec.n_spans + 1)]
    got = [(round(s.position, 6), s.type) for s in spec.supports]
    return len(got) == len(want) and all(
        abs(g[0] - w[0]) < 1e-6 and g[1] == w[1] for g, w in zip(got, want))


if __name__ == "__main__":            # 快速自检
    for txt in [
        "跨度30米的简支钢梁，矩形截面高1.2米宽0.6米，承受20kN/m均布荷载",
        "跨度100米的拱桥，矢高20米，9对吊杆，20kN/m均布荷载",
        "跨度60米桁架桥，8个节间，桁高6米",
        "三跨连续梁桥总长90米",
    ]:
        doc, src, dg = ModelDoc.from_text(txt)
        doc.validate()
        print(f"[{doc.kind}] {src} | {doc.summary()['lines'][0]}")
        print(f"        能力：{doc.capability()}")
