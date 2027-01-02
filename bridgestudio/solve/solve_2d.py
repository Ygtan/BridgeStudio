"""solve_2d.py —— 二维桥梁求解链：BridgeSpec → 2D 内核 → 规范组合-ready 结果。

档二的核心落点
--------------
维度正交化后，二维桥型（梁桥/拱桥/桁架）不再只有 `example_mixed.exe` 的一次性
静力。本模块把 2D 内核已经具备、但前处理一直没接上的三条能力串成一条链：

    施工阶段（example_stage.exe）   → 成桥态累计内力 + 施工包络
    车道活载（example_influence.exe）→ JTG D60 影响线最不利布载包络
    combination.beam_combinations   → 基本/频遇/准永久三种组合

返回 `Solve2DResult`。它刻意**不**复用三维 `SolveResult`：后者拖着索、找形、
预拱度一整排字段，二维用不上；这里只实现 `combination.beam_combinations` 需要
的鸭子属性（`final_beam` / `live_beam`），其余字段按 2D 语义自持。

三条铁律（与 combination.py、solver_3d.py 同源）
------------------------------------------------
1. **成桥态取最后一个施工阶段的累计内力**。`example_stage.exe` 走增量正装
   （`solveModel2DStages`，累计荷载 = 各阶段增量），每个阶段的 `forces` 都是
   对**当前累计构型**求的力——所以最后阶段的 `forces` 就是 Σ 各阶段增量的
   成桥态，与三维 `final_beam` 语义一致，可直接和活载包络配对组合。
2. **按 (单元, 端) 组合，不按单元**。两端弯矩异号，先外包再相加会把 i 端的
   恒载和 j 端的活载凑到一起。
3. **缺项就说缺**。无车道时 `live_beam` 为空，`beam_combinations` 只出恒载项
   并标 `has_live=False`，界面/报告必须明说。

第四条链（**opt-in，默认关闭**）：`example_modal.exe` → `<stem>.modal.txt`
→ `modal_2d` 解析，把 2D 内核本来就在算的自振频率与线性屈曲因子接进结果/报告。
只暴露内核输出：不重算 K/M、不造周期 T / 振型 / 参与质量，屈曲段缺失如实写明。

第五条链（**opt-in，默认关闭**）：`final_beam` + `beam_combinations` →
`strength_2d.evaluate` → `section_strength.check`，出 2D **截面应力**验算表。
只做应力这一半：本表不出 Mu/Vu / 压弯 / 轴压，承载力由独立 opt-in 章负责。
**不解析内核「单元应力 (Pa)」段**（那是第二套 σ，且阶段结果文件没有该段）；
截面参数缺 AW / WT / WB / grade / kind / 板厚时整章拒绝，不静默兜底。

第六条链（**opt-in，默认关闭**）：`example_mixed.exe --loss-detail-only` →
`<stem>.loss.txt` 的 `[PRESTRESSLOSS2D]` 段 → `prestress_loss_2d` 解析，
出 2D 非阶段 `LOSSREF` 束的 σl1~σl6 / σpe / RATIO 明细表。只解析内核
已算出的结果，不重算、不补零；`--loss-detail-only` 只写明细、不求解、
不覆盖 `.result`，故施工阶段路径也能单独取明细。

第七条链（**opt-in，默认关闭**）：`example_mixed.exe --newton-detail-only` →
`<stem>.newton.txt` 的 `[NEWTON2D]` 段 → `newton_2d` 解析，出 2D 方案C
几何非线性 Newton 的逐迭代过程量（荷载步 / λ / |R| / |Δu| / |Fext| / α /
线搜索折半 / 步收敛）。只对显式 `*ANALYSIS TYPE=NONLINEAR` 的模型生效；
内核留痕字段不参与判据与步长计算，Python 只解析、不重算、不补零。
`--newton-detail-only` 求解后只写明细、不写 `.result`、不覆盖主结果。
**第十三次起 `[LENGTH2D]` 平面索长闭合一层已按 opt-in 新造接入（见第八条
链），第十四次起 `[OPT2D]` 平面索力优化另按独立 opt-in 新造接入（见第十四次
新增链 / ⑧ 分支）。`[OPT]`（3D 三层迭代 + 体系守卫）那一层仍没有对应力学；
本链只覆盖内层 Newton，不等于 3D 三层迭代过程量已移植。**

第八条链（**opt-in，默认关闭**）：`BridgeSpec.length_2d` 显式给出每根
CABLE 的目标索力 T* → `to_dat()` 写 `*CABLE_LENGTH2D` →
`example_mixed.exe --length-detail-only` → `<stem>.length.txt` 的
`[LENGTH2D]` 段 → `length_2d` 解析，出逐轮残差与逐索下料长度表。
这是**首次真正新造的 2D 力学**（无垂度线性杆本构 + 中心有限差分
Jacobian + LM 阻尼最小二乘），不是「内核已算、只补留痕」；Python 只解析
内核段，不重算、不补零、不由位移反推索力、不猜 T*、不改分析类型。
`[OPT]`（3D 三层迭代 + 体系守卫）那一层仍标 `N`、不造占位；第十四次
另立的独立 opt-in `[OPT2D]` 平面索力优化段不是 3D `[OPT]`，见下段。

第十四次新增的 opt-in 链（`[OPT2D]` 平面索力优化，默认关闭）：
`BridgeSpec.opt_2d` 显式给出索力箱 `TMIN/TMAX` + 逐 CABLE 初始名义索力
T0 + 登记 BEAM 端弯矩 → `to_dat()` 写 `*CABLE_OPT2D` →
`example_mixed.exe --opt-detail-only` → `<stem>.opt.txt` 的 `[OPT2D]` 段
→ `opt_2d` 解析，出收敛摘要 / 逐轮迭代 / 逐索过程量 / 登记梁端弯矩四张表。
这是 2D 平面索力优化（MINMAXM，`min max|M|` 只针对用户显式登记的 BEAM
端弯矩，中心有限差分 Jacobian + IRLS + 投影梯度），**不是** 3D 的
`J=M·D` 闭式影响矩阵，也不等于 3D `[OPT]→[LENGTH]→[NEWTON]` 三层迭代；
2D 无 DECKLOAD / 塔顶平衡 / SYSGUARD 三判据，不造占位。Python 只解析
内核段，不重算优化、不补零、不由位移反推弯矩、不猜索力箱。`[OPT2D]`
段带 2D 后缀，不与 3D `[OPT]` 解析链串段。

`live_state_influence` 控制完整状态影响线（默认 None＝尽力而为）：
给 `example_influence.exe` 追加 `--live-state-influence`，只读同批写出的
`<stem>_live_state.txt`：每条车道、每个 BEAM 两端在同一组位置单位集中力下的
完整 N/My/Vz 影响线，供 `live_state_concurrent.default_concurrent_combinations`
产出 G（γ_G 不利 1.2 / 有利 1.0）+ 汽车（含冲击/不含冲击）并发设计组合
`res.concurrent_combos`。默认 None 时缺 exe/文件只降级、不抛错，也不写
`res.diagnostics`（默认 `.dat` / `.result` / 包络文件与既有诊断逐位不变）；
显式 True 为硬要求、缺产物报错；显式 False 完全不请求。
仅覆盖 2D **线性静力 + METHOD=LINEAR** 车道；非线性模型/车道显式拒绝。

坐标约定
--------
2D 内核自由度：1=u(x)、2=v(y)、3=θ。竖向位移是 dof 2（不是三维的 dof 3）。
内力字段映射到 combination.py 的命名：2D 的 M（绕 z 的面外弯矩）→ "My"、
2D 的 V（沿 y 的竖向剪力）→ "Vz"——两者是同一物理量（引起竖向挠度的弯矩/
竖向剪力），只是坐标命名不同。
"""

from __future__ import annotations

import re
import os
import subprocess
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Mapping, Sequence

from artifact_lineage import (RESULT_SCHEMA, RESULT_SCHEMA_VERSION,
                              build_run_manifest, result_lineage_summary,
                              write_run_manifest)
import capacity_2d
import capacity_axial_2d
import combination
import compact_dat_2d  # 第十七次：2D .dat opt-in 紧凑写法（默认关闭）
import length_2d
import live_state_concurrent
import default_action_scope
import modal_2d
import newton_2d
import opt_2d
import psc_stage_2d
import psc_equiv_2d
import psc_tendon_2d
import prestress_loss_2d as loss2d
import prestress_loss_profile_2d as l2prof
import prestress_stage_state
import strength_2d
import psc_closed_loop
import crack_width_3362
import crack_resistance_3362
import shear_crack_3362
import psc_secondary_2d
import self_weight_state_2d
from stage_lifecycle import (final_status_text, lifecycle_report_table,
                             lifecycle_summary)
import vehicle_load_2d
import diagram_tables as dg_tables
import fatigue_kernel_2d


class SolverUnavailable2D(RuntimeError):
    """2D 内核不可用。消息里必须带"怎么装回来"，否则等于没说。"""


# ---------------------------------------------------------------- 内核定位

_BUILD_DIRS = ("build", "build_make", "build_local")


def _fem_eigen_dir() -> Path | None:
    from fem_eigen_export import FEM_EIGEN_DIR

    return FEM_EIGEN_DIR


def _find_exe(name: str) -> Path | None:
    """在 FEM-Eigen 的 build 目录里找 2D 内核可执行文件。"""
    build_override = os.environ.get("BRIDGESTUDIO_FEM_BUILD_DIR")
    if build_override:
        p = Path(build_override) / name
        if p.is_file():
            return p
    root = _fem_eigen_dir()
    if root is None:
        return None
    for sub in _BUILD_DIRS:
        p = root / sub / name
        if p.is_file():
            return p
    return None


def stage_solver_available() -> bool:
    return _find_exe("example_stage.exe") is not None


def influence_solver_available() -> bool:
    return _find_exe("example_influence.exe") is not None


def static_solver_available() -> bool:
    return _find_exe("example_mixed.exe") is not None


def modal_solver_available() -> bool:
    """2D 自振 / 屈曲内核是否已编译（example_modal.exe）。"""
    return _find_exe("example_modal.exe") is not None


def solve_2d_available() -> bool:
    """2D 桥梁求解链是否可用（施工内核 + 静态内核至少其一）。"""
    return static_solver_available() or stage_solver_available()


# ---------------------------------------------------------------- 结果

@dataclass
class Solve2DResult:
    """一次二维桥梁求解的全部产出。

    组合侧只认 `final_beam` / `live_beam` 两个鸭子属性（见 combination.py 的
    `beam_combinations`），键 `(单元, "i"/"j")`、值 `{"N","My","Vz"}` 与
    `{"NMin","NMax","MyMin","MyMax","VzMin","VzMax"}`。其余字段供报告/界面。
    """

    kind: str = "2d"
    title: str = ""
    solver: str = ""
    dat_text: str = ""
    dat_path: str = ""
    stats: dict[str, Any] = field(default_factory=dict)
    diagnostics: list[str] = field(default_factory=list)

    # 成桥态（最后施工阶段累计内力）：{(单元, "i"/"j"): {"N","My","Vz"}}（N / N·m）
    final_beam: dict[tuple[int, str], dict[str, float]] = field(default_factory=dict)
    # 成桥态位移：{(节点, dof): 值 m}，竖向 = dof 2
    final_disp: dict[tuple[int, int], float] = field(default_factory=dict)
    # 施工阶段内力包络：{单元: {Nmin,Nmax,Mmin,Mmax,Vmin,Vmax}}（N / N·m）
    beam: dict[int, dict[str, float]] = field(default_factory=dict)
    # 车道活载内力包络：{(单元, "i"/"j"): {NMin,NMax,MyMin,MyMax,VzMin,VzMax}}
    live_beam: dict[tuple[int, str], dict[str, float]] = field(default_factory=dict)
    # 2D 车道活载完整状态影响线（默认尽力而为）：只记录解析结果元数据与文件路径；
    # 具体 N/My/Vz 向量由 live_state_data() 从内核同批文件读取。
    live_state: dict[str, Any] = field(
        default_factory=lambda: {"status": "not_requested",
                                 "source": live_state_concurrent.SOURCE})
    # 默认链的 G + 汽车并发设计组合（同一车辆位置完整 N/My/Vz，γ_G 1.2/1.0
    # 分支）；与兼容包络表 combination.beam_combinations 分开存放，不污染
    # 既有 diagnostics / HTML 默认字节。
    concurrent_combos: dict[str, Any] = field(
        default_factory=lambda: {"status": "not_requested",
                                 "source": live_state_concurrent.DEFAULT_CONCURRENT_SOURCE})
    # 默认作用清单与未验清单（G/Q/T/S/W/F/E）：未计入项如实披露，不混入通过统计。
    action_scope: dict[str, Any] = field(
        default_factory=lambda: {"status": "not_requested",
                                 "source": default_action_scope.SOURCE})
    # 温度/沉降/风命名作用的 JTG 完整状态扩展并发组合；无定义时为 None。
    extended_actions: dict[str, Any] | None = None
    # PSC 张拉/成桥/运营三阶段应力与 JTG 3362 验算闭环（无预应力模型 not_applicable）。
    psc_closed_loop: dict[str, Any] = field(
        default_factory=lambda: {"status": "not_applicable",
                                 "source": psc_closed_loop.SOURCE})
    # 车道节点活载位移包络：{节点: (max, min)}，竖向，单位 m。不计冲击
    # （表 4.3.2 挠度限值针对汽车荷载本身，冲击只放大内力包络）。
    live_disp: dict[int, tuple[float, float]] = field(default_factory=dict)
    # 自动冲击的放大系数（只作用于内力包络）。未自动计算时为 1。
    impact_factor: float = 1.0
    # 车辆列阵 opt-in 后处理：由内核影响线文件 + BridgeSpec.moving_load_cases
    # 生成包络/Tracer。默认空 dict；无车队工况时整链不读影响线、结果不变。
    moving_load: dict[str, Any] = field(default_factory=dict)
    # SFD/BMD 统一明细表（opt-in）：只整理已有 final_beam/live_beam，
    # 不写 .dat、不做单元内插值；默认 not_requested 时报告整章不出现。
    diagram: dict[str, Any] = field(
        default_factory=lambda: {"status": "not_requested",
                                 "source": dg_tables.SOURCE})
    # 2D 自振 / 线性屈曲（opt-in）：modal_2d.parse_modal_txt 的结果。
    # 默认 "not_requested"；不重算 K/M、缺段不补零。
    modal: dict[str, Any] = field(
        default_factory=lambda: {"status": "not_requested",
                                 "source": modal_2d.SOURCE})
    # 2D 截面应力验算（opt-in）：strength_2d.evaluate 的结果。
    # 默认 "not_requested"；只做应力，承载力在 note 里显式写「做不了」。
    strength: dict[str, Any] = field(
        default_factory=lambda: {"status": "not_requested",
                                 "source": strength_2d.SOURCE, "tables": {}})
    # JTG 3362 §6.4 RC / B 类 PSC 受弯裂缝宽度（opt-in）：只消费并发频遇/
    # 准永久状态，默认 "not_requested"；缺 d/c/牌号/PSC 参数整章拒绝。
    crack_width: dict[str, Any] = field(
        default_factory=lambda: {"status": "not_requested",
                                 "source": crack_width_3362.SOURCE, "tables": {}})
    # JTG 3362 §6.3.1 / §6.3.2 正截面抗裂（opt-in）：全预应力/A 类消费并发
    # 频遇/准永久状态，B 类另需仅结构自重单独工况；psc_crack 给
    # Np0/e_p0_mm/crack_class；默认 "not_requested"。
    crack_resistance: dict[str, Any] = field(
        default_factory=lambda: {"status": "not_requested",
                                 "source": crack_resistance_3362.SOURCE,
                                 "tables": {}})
    # JTG 3362 §6.3.1 第 2 款 / §6.3.3 斜截面抗裂（opt-in）：只消费并发频遇
    # 状态（My 与 Vz）与 psc_crack["oblique"]；默认 "not_requested"。
    shear_crack: dict[str, Any] = field(
        default_factory=lambda: {"status": "not_requested",
                                 "source": shear_crack_3362.SOURCE,
                                 "tables": {}})
    # JTG D60 §4.3.7 疲劳荷载效应与 RC / 全预应力·A 类·B 类 PSC 应力幅（opt-in）：默认
    # "not_requested"；不写 .dat、不改 diagnostics，无限值时不作合格判定。
    fatigue: dict[str, Any] = field(
        default_factory=lambda: {"status": "not_requested",
                                 "source": "bridgestudio.fatigue_d60", "tables": {}})
    # 2D 内核循环退化明细（opt-in，BridgeSpec.fatigue_2d + *STAGE FATIGUE=1）：
    # 只读 <stem>.stage.fatigue.txt 的 [FATIGUE2D] 段（唯象刚度折减，
    # 不构成规范疲劳验算合格判定）；默认 "not_requested"。
    kernel_fatigue: dict[str, Any] = field(
        default_factory=lambda: {"status": "not_requested",
                                 "source": fatigue_kernel_2d.SOURCE_2D,
                                 "rows": [], "tables": {}})
    # 2D TENDON 协同主/次弯矩分离（opt-in）：真跑仅预应力求 M_p2，
    # 默认 "not_applicable"；EQUIV/阶段束显式 not_supported。
    psc_secondary: dict[str, Any] = field(
        default_factory=lambda: {"status": "not_applicable",
                                 "source": psc_secondary_2d.SOURCE, "tables": {}})
    # 2D 分项预应力损失明细（opt-in）：loss2d.parse_loss_txt 的结果。
    # 默认 "not_requested"；不重算 σl、不由 Python 反算 σpe、缺段不补零。
    prestress_loss: dict[str, Any] = field(
        default_factory=lambda: {"status": "not_requested",
                                 "source": loss2d.SOURCE})
    # 2D 非阶段 EQUIV PSC 应力/伸长量信息表（opt-in；只在 loss_detail 产生
    # [PRESTRESSLOSS2D] 后，由 psc_equiv_2d.evaluate 只读整理）。
    prestress_equiv_psc: dict[str, Any] = field(
        default_factory=lambda: {"status": "not_requested",
                                 "source": psc_equiv_2d.SOURCE})
    # 2D σl2(x) 沿程分布（opt-in 设计辅助）：只读 <stem>.loss.txt 同批
    # LF/DSL2D/DSL2PEAK/BRANCH 与模型 L，按附录 G 展开；不接 σpe/Pe。
    prestress_loss_profile: dict[str, Any] = field(
        default_factory=lambda: {"status": "profile_not_requested",
                                 "source": l2prof.SOURCE})
    # 2D 阶段 σl2(x) 沿程分布（opt-in 设计辅助）：读 <stem>.stage.loss.txt 的
    # STAGE<n> P<id> 同批中间量与阶段束 L；与非阶段沿程分布分开保管。
    prestress_stage_loss_profile: dict[str, Any] = field(
        default_factory=lambda: {"status": "profile_not_requested",
                                 "source": l2prof.STAGE_SOURCE})
    # 2D 阶段分项预应力损失明细（第二十五次 opt-in）：
    # loss2d.parse_stage_loss_txt 的结果，读 <stem>.stage.loss.txt。
    # 默认 "not_requested"；与上面的非阶段段不同文件、不同 BASIS，不互相污染。
    prestress_stage_loss: dict[str, Any] = field(
        default_factory=lambda: {"status": "stage_not_requested",
                                 "source": loss2d.STAGE_SOURCE})
    # 2D 阶段有效预加力明细（第二十七次 opt-in）：
    # loss2d.parse_stage_force_txt 的结果，读 <stem>.stage.force.txt。
    # 默认 "force_not_requested"；与阶段损失段不同文件、不同段名，不互相污染。
    prestress_stage_force: dict[str, Any] = field(
        default_factory=lambda: {"status": "force_not_requested",
                                 "source": loss2d.FORCE_SOURCE})
    # 阶段束生命周期输入摘要（仅模型显式配置 PRESTRESS_OFF/ON 时非空）：
    # 只供报告/workbench 标注最终放张状态与审计动作，不参与求解。
    prestress_lifecycle: dict[str, Any] = field(default_factory=dict)
    # STAGEEVOL=1 逐阶段当前状态（opt-in）：自动读 <stem>.stage.state.txt。
    # 只保存内核逐阶段状态历史，不把张拉即时明细冒充后续演化。
    prestress_stage_state: dict[str, Any] = field(
        default_factory=lambda: {"status": "state_not_requested",
                                 "source": prestress_stage_state.SOURCE_2D})
    # STAGEEVOL=1 最后阶段当前状态的 PSC 信息表（信息性，复用 psc_stage_2d）。
    prestress_stage_state_psc: dict[str, Any] = field(
        default_factory=lambda: {"status": "not_requested",
                                 "source": psc_stage_2d.STATE_SOURCE})
    # 2D 阶段 PSC 应力/伸长量信息表（opt-in 设计辅助）：只在 stage_force_detail
    # 产生 force_ok 后由 psc_stage_2d.evaluate 只读整理；默认 not_requested。
    prestress_stage_psc: dict[str, Any] = field(
        default_factory=lambda: {"status": "not_requested",
                                 "source": psc_stage_2d.SOURCE})
    # 2D 线性静力 METHOD=TENDON：内核自动生成的筋单元力（只读）。默认未请求，
    # 不进报告；有结果时与原始 BEAM 梁内力分离保管，不污染 final_beam。
    tendon: dict[str, Any] = field(
        default_factory=lambda: {"status": "not_requested",
                                 "source": psc_tendon_2d.SOURCE})
    # 2D METHOD=TENDON 的 PSC 应力/伸长量信息表（只读同批协同筋力）：
    # 默认 not_requested；有同批筋力时由 psc_tendon_2d.evaluate_psc 派生。
    tendon_psc: dict[str, Any] = field(
        default_factory=lambda: {"status": "not_requested",
                                 "source": psc_tendon_2d.PSC_SOURCE})
    # 2D 内层 Newton 逐迭代过程量（opt-in）：newton_2d.parse_newton_txt 的结果。
    # 默认 "not_requested"；不重算 K·ΔU=R、不由位移反推残差、缺段不补零。
    newton: dict[str, Any] = field(
        default_factory=lambda: {"status": "not_requested",
                                 "source": newton_2d.SOURCE})
    # 2D 正截面抗弯 Mu / 斜截面抗剪 Vu（opt-in）：capacity_2d.evaluate 的结果。
    # 默认 "not_requested"；纯 Python 校核，不调内核、不写 .dat、缺配筋整章
    # 拒绝。本章只走 flex 链；压弯 / 轴压由下一条独立 opt-in 链负责。
    capacity: dict[str, Any] = field(
        default_factory=lambda: {"status": "not_requested",
                                 "source": capacity_2d.SOURCE, "tables": {}})
    # 2D 偏心受压 / 轴心受压（第十六次 opt-in，纯 BS 侧）：
    # capacity_axial_2d.evaluate 的结果。默认 "not_requested"；独立读
    # final_beam + live_beam(NMin/NMax)，不修改 beam_combinations 默认路径。
    # 缺活载轴力包络或 RebarSpec2D.l0 时整章拒绝，不静默取短柱。
    axial_capacity: dict[str, Any] = field(
        default_factory=lambda: {"status": "not_requested",
                                 "source": capacity_axial_2d.SOURCE,
                                 "tables": {}})
    # 2D 平面索长闭合 [LENGTH2D]（opt-in）：length_2d.parse_length_txt 的结果。
    # 默认 "not_requested"；只解析内核段，不另求一组 Lu、不由位移反推索力。
    length: dict[str, Any] = field(
        default_factory=lambda: {"status": "not_requested",
                                 "source": length_2d.SOURCE})
    # 2D 平面索力优化 [OPT2D]（opt-in）：opt_2d.parse_opt_txt 的结果。
    # 默认 "not_requested"；只解析内核段，不重算优化、不由位移反推弯矩。
    opt: dict[str, Any] = field(
        default_factory=lambda: {"status": "not_requested",
                                 "source": opt_2d.SOURCE})
    # 2D 非线性预拱度迭代（opt-in）：读 <stem>_camber_iterated.txt。
    # 默认 "not_requested"；只解析内核迭代结果，不由 Python 反算预抛高。
    camber: dict[str, Any] = field(
        default_factory=lambda: {"status": "not_requested"})
    # 2D 实测反馈修正（opt-in）：读 <stem>_feedback.txt。
    feedback: dict[str, Any] = field(
        default_factory=lambda: {"status": "not_requested"})
    # 2D 正装-倒拆迭代（opt-in）：读 <stem>_iterate.txt。
    stage_iterate: dict[str, Any] = field(
        default_factory=lambda: {"status": "not_requested"})
    # 2D 自定义影响线（opt-in）：`*INFLUENCE` 存在时读
    # `<stem>_influence_lane<id>.txt`，按车道分组。默认 "not_requested"。
    influence: dict[str, Any] = field(
        default_factory=lambda: {"status": "not_requested"})
    # 2D 预拱度一次解（**不是 opt-in**）：模型挂了 `*CAMBER` 时内核无条件写
    # `<stem>_camber.txt`（逐节点 original / final_displacement / camber /
    # installation）。与 camber（`_camber_iterated.txt`，迭代收敛量）不同文件、
    # 不同格式、不同含义。默认 "no_camber"；只解析，不反算预拱度与安装标高。
    camber_auto: dict[str, Any] = field(
        default_factory=lambda: {"status": "no_camber"})
    # 2D 倒拆法（opt-in）：`example_stage.exe --backward` 的
    # `<stem>_stages_backward.txt`。默认 "not_requested"；
    # 注意**成桥态取 stages[0]**（倒拆结果按阶段号递减写），正装才是 [-1]。
    backward_stages: dict[str, Any] = field(
        default_factory=lambda: {"status": "not_requested"})

    def modal_tables(self) -> dict[str, dict[str, Any]]:
        """报告 / 界面同源的表；无可用结果时为空 dict。

        前两张是频率 / 线性屈曲，后两张只在 opt-in `[MODAL2D]` 明细段
        可用时出现（周期·参与质量表 + 节点振型表），表由 `modal_2d` 的
        同一份解析结果生成，不另立第二套口径。
        """
        out: dict[str, dict[str, Any]] = {}
        t = modal_2d.modal_table(self.modal)
        if t:
            out["modal_table"] = t
        b = modal_2d.buckling_table(self.modal)
        if b:
            out["buckling_table"] = b
        d = self.modal.get("detail")
        if d:
            dt = modal_2d.detail_table(d)
            if dt:
                out["modal_detail_table"] = dt
            st = modal_2d.shape_table(d)
            if st:
                out["modal_shape_table"] = st
        return out

    def strength_tables(self) -> dict[str, dict[str, Any]]:
        """2D 截面应力验算表：报告 / 界面唯一取数口，拒绝时为空 dict。"""
        return dict((self.strength or {}).get("tables") or {})

    def prestress_loss_tables(self) -> dict[str, dict[str, Any]]:
        """2D 分项损失明细表：报告 / 界面唯一取数口，状态非 ok 时为空 dict。"""
        t = loss2d.loss_table(self.prestress_loss)
        return {"prestress_loss_table": t} if t else {}

    def prestress_equiv_psc_tables(self) -> dict[str, dict[str, Any]]:
        """2D 非阶段 EQUIV PSC 信息表：状态非 ok 时为空 dict。"""
        t = psc_equiv_2d.table(self.prestress_equiv_psc)
        return {"prestress_equiv_psc_table": t} if t else {}

    def prestress_loss_profile_tables(self) -> dict[str, dict[str, Any]]:
        """2D σl2(x) 沿程分布表：状态非 profile_ok 时为空 dict。"""
        t = l2prof.profile_table(self.prestress_loss_profile)
        return {"l2_profile_table": t} if t else {}

    def prestress_stage_loss_profile_tables(self) -> dict[str, dict[str, Any]]:
        """2D 阶段 σl2(x) 沿程分布表：状态非 profile_ok 时为空 dict。"""
        t = l2prof.stage_profile_table(self.prestress_stage_loss_profile)
        return {"l2_stage_profile_table": t} if t else {}

    def prestress_stage_loss_tables(self) -> dict[str, dict[str, Any]]:
        """2D 阶段分项损失表：报告 / 界面唯一取数口，状态非 ok 时为空 dict。"""
        t = loss2d.stage_loss_table(self.prestress_stage_loss)
        return {"prestress_stage_loss_table": t} if t else {}

    def prestress_stage_force_tables(self) -> dict[str, dict[str, Any]]:
        """2D 阶段有效预加力表：报告 / 界面唯一取数口，状态非 ok 时为空 dict。"""
        t = loss2d.stage_force_table(self.prestress_stage_force)
        life = self.prestress_lifecycle or {}
        if t and life.get("has_lifecycle"):
            headers = list(t.get("headers") or []) + ["最终状态"]
            rows = []
            for row in t.get("rows") or []:
                try:
                    key = (int(row[0]), int(row[1]))
                except (TypeError, ValueError, IndexError):
                    rows.append(list(row) + ["—"])
                    continue
                rows.append(list(row) + [final_status_text(life, key) or "—"])
            t = dict(t)
            t["headers"] = headers
            t["rows"] = rows
            t["note"] = str(t.get("note") or "") + (
                " 模型含阶段束放张/重新激活：最终已放张束在阶段有效预加力表"
                "中只作张拉历史记录，不再作为最终有效预应力。")
        return {"prestress_stage_force_table": t} if t else {}

    def prestress_lifecycle_tables(self) -> dict[str, dict[str, Any]]:
        """阶段预应力生命周期审计表：仅模型显式配置时出表，不重新求解。"""
        t = lifecycle_report_table(self.prestress_lifecycle)
        return {"stage_prestress_lifecycle_table": t} if t else {}

    def prestress_stage_state_tables(self) -> dict[str, dict[str, Any]]:
        """STAGEEVOL=1 阶段状态历史表：非 state_ok 时为空 dict。"""
        t = prestress_stage_state.table(self.prestress_stage_state)
        return {"prestress_stage_state_table": t} if t else {}

    def kernel_fatigue_tables(self) -> dict[str, dict[str, Any]]:
        """2D 内核循环退化明细表：非 ok 时为空 dict（不补零）。"""
        t = fatigue_kernel_2d.table(self.kernel_fatigue)
        return {"fatigue_kernel_2d_table": t} if t else {}

    def prestress_stage_state_psc_tables(self) -> dict[str, dict[str, Any]]:
        """STAGEEVOL=1 最后阶段当前状态 PSC 辅助表：非 ok 时为空 dict。"""
        t = psc_stage_2d.state_table(self.prestress_stage_state_psc)
        return {"prestress_state_psc_table": t} if t else {}

    def prestress_stage_psc_tables(self) -> dict[str, dict[str, Any]]:
        """2D 阶段 PSC 应力/伸长量信息表：状态非 ok 时为空 dict。"""
        t = psc_stage_2d.table(self.prestress_stage_psc)
        return {"prestress_stage_psc_table": t} if t else {}

    def tendon_tables(self) -> dict[str, dict[str, Any]]:
        if (self.tendon or {}).get("status") != "ok":
            return {}
        out: dict[str, dict[str, Any]] = {
            "psc_tendon_table": psc_tendon_2d.table(self.tendon),
        }
        psc = psc_tendon_2d.psc_table(self.tendon_psc)
        if psc:
            out["tendon_psc_table"] = psc
        return out

    def newton_tables(self) -> dict[str, dict[str, Any]]:
        """2D 内层 Newton 过程量表：报告 / 界面唯一取数口，状态非 ok 时为空 dict。"""
        return newton_2d.tables(self.newton)

    def capacity_tables(self) -> dict[str, dict[str, Any]]:
        """2D 承载力 Mu / Vu 表：报告 / 界面唯一取数口，状态非 ok 时为空 dict。"""
        return capacity_2d.tables(self.capacity)

    def axial_capacity_tables(self) -> dict[str, dict[str, Any]]:
        """2D 压弯 / 轴压表：报告 / 界面唯一取数口，状态非 ok 时为空 dict。"""
        return capacity_axial_2d.tables(self.axial_capacity)

    def length_tables(self) -> dict[str, dict[str, Any]]:
        """2D 平面索长闭合表：报告 / 界面唯一取数口，状态非 ok 时为空 dict。"""
        return length_2d.tables(self.length)

    def opt_tables(self) -> dict[str, dict[str, Any]]:
        """2D 平面索力优化表：报告 / 界面唯一取数口，状态非 ok 时为空 dict。"""
        return opt_2d.tables(self.opt)

    @property
    def fingerprint(self) -> str:
        import hashlib

        return hashlib.sha1(self.dat_text.encode("utf-8")).hexdigest()[:12]

    def to_dict(self) -> dict[str, Any]:
        """结果契约摘要（JSON 可序列化）；大表继续由现有专用接口读取。"""
        lineage = self.lineage_status()
        return {
            "schema": RESULT_SCHEMA,
            "schema_version": RESULT_SCHEMA_VERSION,
            "kind": self.kind, "title": self.title, "solver": self.solver,
            "dat_path": self.dat_path, "fingerprint": self.fingerprint,
            "stats": dict(self.stats),
            "n_final_beam": len(self.final_beam),
            "n_final_disp": len(self.final_disp),
            "n_live_beam": len(self.live_beam),
            "n_live_state_targets": int(self.live_state.get("target_count", 0))
            if self.live_state.get("status") == "ok" else 0,
            "n_tendon_elems": len(self.tendon.get("forces") or {})
                              if self.tendon.get("status") == "ok" else 0,
            "n_combinations": len(self.combinations()) if self.final_beam else 0,
            "n_equivalent_static_load_sets": sum(
                1
                for item in ((self.moving_load.get("cases") or [])
                             + (self.moving_load.get("groups") or []))
                for side in ("max", "min")
                if (((item.get("equivalent_static_loads") or {}).get(side) or {})
                    .get("status") == "ok")),
            "diagnostics": list(self.diagnostics), "lineage": lineage,
        }

    def lineage_status(self, *, expected_analysis_options: dict[str, Any] | None = None
                       ) -> dict[str, Any] | None:
        return result_lineage_summary(
            self.dat_path,
            expected_analysis_options=expected_analysis_options)

    def combinations(self) -> list[combination.BeamCombo]:
        """JTG D60 基本/频遇/准永久三种组合。无成桥态内力时返回空表。"""
        return combination.beam_combinations(self)

    def moving_load_tables(self) -> dict[str, dict[str, Any]]:
        """车辆列阵 opt-in 表。无车队工况 / 影响线缺失时为空 dict。"""
        return vehicle_load_2d.moving_load_tables(self.moving_load)

    def live_state_data(self):
        """解析并返回 2D 活载完整状态影响线；未请求/失败返回 None。"""
        if self.live_state.get("status") != "ok":
            return None
        p = self.live_state.get("file")
        return live_state_concurrent.parse_live_state_file(p) if p else None

    def concurrent_combo_tables(self) -> dict[str, dict[str, Any]]:
        """默认并发设计组合表（界面/报告渲染）；无并发结果时为空 dict。"""
        return live_state_concurrent.concurrent_combo_tables(self.concurrent_combos)

    def concurrent_section_states(self, section: tuple[int, str], rule_key: str):
        """某截面某并发组合的逐完整状态列表（供应力/承载力逐状态验算）。"""
        data = self.live_state_data()
        if data is None or self.concurrent_combos.get("status") != "ok":
            return None
        skey = f"{section[0]}.{section[1]}"
        if skey not in self.concurrent_combos.get("sections", {}):
            return None
        g = self.final_beam.get(section)
        rule = next((r for r in live_state_concurrent.DEFAULT_RULES
                     if r.key == rule_key), None)
        if g is None or rule is None:
            return None
        from load_combination import EffectState
        perm = EffectState("G:dead", {k: float(g[k])
                                      for k in live_state_concurrent.FORCE_KEYS_3})
        return live_state_concurrent.concurrent_section_states(
            data, perm, int(section[0]), str(section[1]), rule)

    def max_vertical_deflection(self) -> tuple[int, float] | None:
        """竖向（dof=2）挠度绝对值最大者 → (节点号, 值 m)。负号保留原向。"""
        best: tuple[int, float] | None = None
        for (nid, dof), u in self.final_disp.items():
            if dof != 2:
                continue
            if best is None or abs(u) > abs(best[1]):
                best = (nid, u)
        return best


# ---------------------------------------------------------------- 解析

def _parse_stages(txt: str) -> list[dict[str, Any]]:
    """解析 example_stage.exe 的 `_stages.txt`。

    返回 ``[{stage, disp: {node: {u,v,theta}}, forces: {elem: {type,N1,N2,V1,M1,V2,M2}}}]``。
    每个阶段的 `forces` 是**累计内力**（增量正装，见模块铁律）。
    """
    stages: list[dict[str, Any]] = []
    cur: dict[str, Any] | None = None
    section: str | None = None
    for raw in txt.splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        m = re.match(r"^STAGE\s+(\d+)$", line)
        if m:
            cur = {"stage": int(m.group(1)), "disp": {}, "forces": {}}
            stages.append(cur)
            section = None
            continue
        if cur is None:
            continue
        if "节点位移" in line:
            section = "disp"
            continue
        if "单元内力" in line:
            section = "force"
            continue
        parts = line.split()
        if not parts or not re.match(r"^-?[\d.eE+]+$", parts[0]):
            continue
        try:
            if section == "disp" and len(parts) >= 4:
                cur["disp"][int(float(parts[0]))] = {
                    "u": float(parts[1]), "v": float(parts[2]),
                    "theta": float(parts[3])}
            elif section == "force" and len(parts) >= 8:
                cur["forces"][int(float(parts[0]))] = {
                    "type": parts[1],
                    "N1": float(parts[2]), "N2": float(parts[3]),
                    "V1": float(parts[4]), "M1": float(parts[5]),
                    "V2": float(parts[6]), "M2": float(parts[7])}
        except (ValueError, IndexError):
            continue
    return stages


def _parse_camber_txt(txt: str) -> dict[str, Any]:
    """解析 `_camber_iterated.txt`：ITER + 逐节点预拱度表。

    内核已算完 LM 迭代，这里只搬运数字：不重算 Jacobian、不重跑阶段。
    """
    out: dict[str, Any] = {"status": "ok", "nodes": {}, "iterations": 0}
    for raw in txt.splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        parts = line.split()
        if parts[0].upper() == "ITER" and len(parts) >= 2:
            out["iterations"] = int(float(parts[1]))
            continue
        if parts[0].lower() == "node":
            continue
        if len(parts) >= 5:
            try:
                out["nodes"][int(float(parts[0]))] = {
                    "dof": int(float(parts[1])),
                    "camber": float(parts[2]),
                    "final_displacement": float(parts[3]),
                    "target": float(parts[4])}
            except ValueError:
                continue
    if not out["nodes"]:
        out["status"] = "empty"
    return out


def _parse_plain_camber_txt(txt: str) -> dict[str, Any]:
    """解析 `_camber.txt`（**不是** `_camber_iterated.txt`，两者格式不同）。

    内核在 `*CAMBER` 存在时**无条件**写这个文件（不管开没开 `--camber-iterate`），
    表头固定 ``node dof original final_displacement camber installation``。
    它给的是「按给定目标反算出来的预拱度与安装标高」一次解，不是迭代收敛量。

    本函数只搬数字：不重算预拱度、不由位移反推标高、缺列不补零。
    """
    out: dict[str, Any] = {"status": "ok", "nodes": {}, "source":
                          "FEM-Eigen example_stage.exe → <stem>_camber.txt"}
    for raw in txt.splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        parts = line.split()
        if parts[0].lower() == "node":
            continue
        if len(parts) >= 6:
            try:
                out["nodes"][int(float(parts[0]))] = {
                    "dof": int(float(parts[1])),
                    "original": float(parts[2]),
                    "final_displacement": float(parts[3]),
                    "camber": float(parts[4]),
                    "installation": float(parts[5])}
            except ValueError:
                continue
    if not out["nodes"]:
        out["status"] = "empty"
    return out


def _parse_feedback_txt(txt: str) -> dict[str, Any]:
    """解析 `_feedback.txt`：NODE/DOF/MEASURED/CURRENT/DERIVATIVE/CORRECTION。"""
    out: dict[str, Any] = {"status": "ok"}
    keymap = {"NODE": ("node", int), "DOF": ("dof", int),
              "MEASURED": ("measured", float), "CURRENT": ("current", float),
              "DERIVATIVE": ("derivative", float),
              "CORRECTION": ("correction", float)}
    for raw in txt.splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        parts = line.split()
        if len(parts) < 2:
            continue
        hit = keymap.get(parts[0].upper())
        if hit is None:
            continue
        try:
            out[hit[0]] = hit[1](float(parts[1]))
        except ValueError:
            continue
    if "correction" not in out:
        out["status"] = "empty"
    return out


def _parse_iterate_txt(txt: str) -> dict[str, Any]:
    """解析 `_iterate.txt`：ITER / CONTROL k scale / TARGET j value。"""
    out: dict[str, Any] = {"status": "ok", "scales": {}, "targets": {},
                           "iterations": 0}
    for raw in txt.splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        parts = line.split()
        try:
            if parts[0].upper() == "ITER" and len(parts) >= 2:
                out["iterations"] = int(float(parts[1]))
            elif parts[0].upper() == "CONTROL" and len(parts) >= 3:
                out["scales"][int(float(parts[1]))] = float(parts[2])
            elif parts[0].upper() == "TARGET" and len(parts) >= 3:
                out["targets"][int(float(parts[1]))] = float(parts[2])
        except (ValueError, IndexError):
            continue
    if not out["scales"]:
        out["status"] = "empty"
    return out


def _parse_lane_envelope(txt: str) -> dict[tuple[int, str], dict[str, float]]:
    """解析 example_influence.exe 的 `_envelope_lane1.txt`。

    标签格式 `E<单元>_<N|V|M><端>`（`defaultEnvelopeSpecs` 生成），另有应力标签
    `S`/`TOP`/`BOT` 一律忽略。输出 ``{(单元, "i"/"j"): {NMin,NMax,MyMin,MyMax,VzMin,VzMax}}``。
    """
    out: dict[tuple[int, str], dict[str, float]] = {}
    for raw in txt.splitlines():
        line = raw.strip()
        if not line or line.startswith("#") or line.startswith("label"):
            continue
        parts = line.split()
        if len(parts) < 3:
            continue
        m = re.match(r"^E(\d+)_([NVM])([12])$", parts[0])
        if not m:
            continue
        eid = int(m.group(1))
        comp = m.group(2)
        end = "i" if m.group(3) == "1" else "j"
        hi, lo = float(parts[1]), float(parts[2])
        slot = out.setdefault((eid, end), {})
        if comp == "N":
            slot["NMin"], slot["NMax"] = lo, hi
        elif comp == "V":
            slot["VzMin"], slot["VzMax"] = lo, hi
        elif comp == "M":
            slot["MyMin"], slot["MyMax"] = lo, hi
    return out


def _parse_lane_disp(txt: str) -> dict[int, tuple[float, float]]:
    """车道节点竖向位移包络。标签 D<节点>_2，值为 (max, min)，单位 m。"""
    out: dict[int, tuple[float, float]] = {}
    for raw in txt.splitlines():
        line = raw.strip()
        if not line or line.startswith("#") or line.startswith("label"):
            continue
        parts = line.split()
        if len(parts) < 3:
            continue
        m = re.match(r"^D(\d+)_2$", parts[0])
        if not m:
            continue
        out[int(m.group(1))] = (float(parts[1]), float(parts[2]))
    return out


def _max_vertical_span(spec: Any) -> float:
    """相邻竖向支座的最大间距（m）。JTG D60 表 4.3.2 的分母用这一跨，不用总长。"""
    from bridge_spec import _dof_set

    xy = {n.id: float(n.x) for n in getattr(spec, "nodes", []) or []}
    xs = sorted({
        xy[b.node] for b in getattr(spec, "boundaries", []) or []
        if b.node in xy and 2 in _dof_set(b.dofs)
    })
    if len(xs) < 2:
        return 0.0
    return max(b - a for a, b in zip(xs, xs[1:]))


def _spec_has_cable(spec: Any) -> bool:
    for t in getattr(spec, "elem_types", []) or []:
        kind = getattr(t, "kind", "")
        name = getattr(kind, "value", kind)
        if str(name).upper() == "CABLE":
            return True
    return False


def _forces_to_final(forces: dict[int, dict[str, float]]) -> dict[tuple[int, str], dict[str, float]]:
    """单元内力表 → 成桥态 `final_beam`（(单元, "i"/"j") → {"N","My","Vz"}）。"""
    out: dict[tuple[int, str], dict[str, float]] = {}
    for eid, f in forces.items():
        out[(eid, "i")] = {"N": f["N1"], "My": f["M1"], "Vz": f["V1"]}
        out[(eid, "j")] = {"N": f["N2"], "My": f["M2"], "Vz": f["V2"]}
    return out


def _stage_envelope(stages: list[dict[str, Any]]) -> dict[int, dict[str, float]]:
    """跨阶段内力包络 {单元: {Nmin,Nmax,Mmin,Mmax,Vmin,Vmax}}。"""
    env: dict[int, dict[str, float]] = {}
    for s in stages:
        for eid, f in s["forces"].items():
            slot = env.setdefault(eid, {
                "Nmin": 1e300, "Nmax": -1e300,
                "Mmin": 1e300, "Mmax": -1e300,
                "Vmin": 1e300, "Vmax": -1e300})
            slot["Nmin"] = min(slot["Nmin"], f["N1"], f["N2"])
            slot["Nmax"] = max(slot["Nmax"], f["N1"], f["N2"])
            slot["Vmin"] = min(slot["Vmin"], f["V1"], f["V2"])
            slot["Vmax"] = max(slot["Vmax"], f["V1"], f["V2"])
            slot["Mmin"] = min(slot["Mmin"], f["M1"], f["M2"])
            slot["Mmax"] = max(slot["Mmax"], f["M1"], f["M2"])
    return env


# ---------------------------------------------------------------- 调用内核

def _run(exe: Path, dat_name: str, workdir: Path, timeout: float,
         extra_args: list[str] | None = None) -> str:
    """跑一个内核；超时抛 SolverUnavailable2D，返回 stdout。

    `extra_args` 只由 opt-in 开关使用；默认 None 时命令行与历史逐位相同。
    """
    try:
        p = subprocess.run([str(exe), dat_name] + list(extra_args or []),
                           cwd=str(workdir),
                           capture_output=True, text=True,
                           encoding="utf-8", errors="replace",
                           timeout=timeout)
    except subprocess.TimeoutExpired as e:
        raise SolverUnavailable2D(
            f"内核 {exe.name} 超过 {timeout:g} s 未返回。模型规模过大或内核挂起，"
            f"可调大 timeout 重试。") from e
    if p.returncode != 0:
        raise SolverUnavailable2D(
            f"内核 {exe.name} 返回码 {p.returncode}：\n{p.stdout}\n{p.stderr}")
    return p.stdout or ""


# ---------------------------------------------------------------- 求解入口

def solve_2d(
    spec: Any,
    out_dir: str | Path = "out/solve2d",
    dat_name: str | None = None,
    timeout: float = 120.0,
    modal: bool = False,
    strength: bool = False,
    modal_detail: bool = False,
    loss_detail: bool = False,
    stage_loss_detail: bool = False,
    stage_force_detail: bool = False,
    newton_detail: bool = False,
    capacity: bool = False,
    axial_capacity: bool = False,
    length_detail: bool = False,
    opt_detail: bool = False,
    compact_dat: bool = False,
    diagram_tables: bool = False,
    live_state_influence: bool | None = None,
    camber_iterate: bool = False,
    feedback: bool = False,
    stage_iterate: bool = False,
    backward_stages: bool = False,
    loss_profile_detail: bool = False,
    extra_variable_actions: Sequence[Any] = (),
    crack_width: bool = False,
    crack_resistance: bool = False,
    shear_crack: bool = False,
    psc_secondary: bool = False,
    fatigue: Mapping[str, Any] | None = None,
) -> Solve2DResult:
    """求解一个 BridgeSpec，返回 `Solve2DResult`。

    `modal=True` 时额外跑 `example_modal.exe`（读同一份 .dat）并把
    2D 自振 / 屈曲结果放进 `res.modal`。默认 False：不调该 exe、不写
    任何新 diagnostics、HTML 计算书也一字不多，默认路径完全不变。

    `modal_detail=True` 只在 `modal=True` 时生效：给 `example_modal.exe` 追加
    `--modal-detail`，让它把内核已算出的周期 T / X·Y 两向参与质量 / 节点振型
    写进同一个 `.modal.txt` 的 `[MODAL2D]` 段，再由 `modal_2d.parse_modal_detail`
    解析（不重算 K/M、不由 Python 现算 T）。不带此开关时命令行、输出文件、
    diagnostics 与 HTML 计算书逐位不变；单独传 True 而 `modal=False` 会写一句
    中文说明「本次不做」，不静默跳过。

    `strength=True` 时用同一份成桥态内力与 spec 做 2D **截面应力**验算，
    结果进 `res.strength`（表由 `res.strength_tables()` 取）。这是纯 Python
    校核，不跑新内核、不解析「单元应力」段、不写进 `.dat`；缺验算参数或
    2D 无配筋契约时按 `strength_2d.status_text()` 显式写中文，不静默兜底。

    `loss_detail=True` 时，对模型显式填的 `*PRESTRESS_LOSS` 表 +
    `*PRESTRESS ... LOSSREF=` 束追加一次
    `example_mixed.exe --loss-detail-only`，只读它写出的 `<stem>.loss.txt`。
    该开关只写明细、不求解、不覆盖 `.result`，所以有施工阶段时也能取明细；
    Python 只解析 `[PRESTRESSLOSS2D]` 段，不重算 σl1~σl6 / σpe / RATIO。
    默认 False：不调该 exe、不写新 diagnostics、计算书一字不变；模型没有
    LOSSREF 束时写中文「不做」，不补零。

    `loss_profile_detail=True` 时，复用同一次 `--loss-detail-only` 写出的
    `<stem>.loss.txt`，只读内核同批 `LF/DSL2D/DSL2PEAK/BRANCH` 与模型
    `*PRESTRESS_LOSS` 的束长 L，按 JTG 3362-2018 附录 G 展开 σl2(x)
    沿程分布设计辅助表（`res.prestress_loss_profile_tables()` 取表）。
    不重算 lf/Δσd/峰值、不反推 L、不接入 σpe/Pe；默认 False 时不跑该
    exe、不写 diagnostics、报告/HTML 逐字节不变。同时覆盖 2D 非阶段
    `[PRESTRESSLOSS2D]`（`BASIS=2d_global`）与 2D 阶段
    `<stem>.stage.loss.txt`（`BASIS=2d_stage`，仅当存在阶段束），分别写入
    `res.prestress_loss_profile` / `res.prestress_stage_loss_profile`，
    两个上下文不混行、不互相补零。

    `stage_loss_detail=True` 时，对有施工阶段的模型给 `example_stage.exe`
    追加 `--stage-loss-detail`，只读它写出的 `<stem>.stage.loss.txt`
    （`BASIS=2d_stage` / `STAGE<n> P<id>`），由 `loss2d.parse_stage_loss_txt`
    解析；与非阶段 `<stem>.loss.txt` 严格隔离。默认 False：命令行、输出文件、
    diagnostics 与计算书逐位不变；没有施工阶段或没有阶段 LOSSREF 束时写
    中文「不做」，不补零。

    `stage_force_detail=True` 时给 `example_stage.exe` 追加
    `--stage-prestress-force`，只读它写出的 `<stem>.stage.force.txt`
    （`[PRESTRESSFORCE2D]` / `BASIS=2d_stage` / `STAGE<n> P<id> PE=`），由
    `loss2d.parse_stage_force_txt` 解析；对应 3D 的 `stage prestress force` 段。
    这是**有效预加力**（Pe=P·loss），不是分项损失，两者不同文件、可同时开。
    默认 False：命令行、输出文件、diagnostics 与计算书逐位不变。

    `newton_detail=True` 时，只对显式 `analysis="NONLINEAR"` 的模型追加一次
    `example_mixed.exe --newton-detail-only`，只读它写出的
    `<stem>.newton.txt` 里的 `[NEWTON2D]` 段，出逐迭代过程量表（表由
    `res.newton_tables()` 取）。该开关求解后只写明细、不写 `.result`、不覆盖
    主结果；Python 只解析、不重算 Newton 过程、不补零。默认 False：不调该
    exe、不写新 diagnostics、计算书一字不变；线性模型写中文「不做」，
    不强制把分析类型改成非线性。第十三次起 `[LENGTH2D]` 平面索长闭合由
    第八条链单独接入，第十四次起 `[OPT2D]` 平面索力优化由独立 opt-in 链
    单独接入；`[OPT]`（3D 三层迭代 + 体系守卫）那一层仍没有对应力学；
    本链只覆盖内层 Newton。

    `capacity=True` 时做 2D **正截面抗弯 Mu / 斜截面抗剪 Vu** 验算，结果进
    `res.capacity`（表由 `res.capacity_tables()` 取）。这是纯 Python 校核：
    效应只取基本组合（key=ultimate）按实常数类型分组的逐端最不利
    M_pos / M_neg / Vd；配筋取 opt-in 的 `ElemTypeDef.rebar`
    （`RebarSpec2D`，Python-only，不写进 .dat）；公式唯一来源
    `section_strength.check_capacity`，不重写规范公式。缺配筋 / 缺材料等级
    整章 `refused`，不补零、不编配筋。本章只走 flex 链；压弯 / 轴压由
    `axial_capacity=True` 的独立 opt-in 链（`capacity_axial_2d.py`）负责，
    两者不共用效应源、不互相覆盖。
    该分支先于 `strength` 执行，让应力章的承载力边界措辞能按实际状态选择；
    默认 False 时不新增 diagnostics、不新增表、计算书一字不变。

    `axial_capacity=True` 时做 2D **偏心受压（压弯）/ 轴心受压**验算，结果进
    `res.axial_capacity`（表由 `res.axial_capacity_tables()` 取）。第十六次
    新增的独立 opt-in 链：效应直接取内核已算出的 `final_beam` 恒载单值与
    `live_beam` 的 `NMin/NMax` / `MyMin/MyMax` 包络，按 `combination.ULTIMATE`
    系数在**同一 (单元, 端)** 配对并枚举 2x2 角点；**不修改**
    `beam_combinations()` 的 12 角点应力口径，默认计算书一字不变。轴压
    >5%·fcd·b·h 才分派，再按偏心距 <1% 截面高走轴压 / 压弯；`RebarSpec2D.l0`
    必填、缺活载轴力包络整章 `no_axial_live`，都不静默兜底，不拿恒载单值
    冒充完整判定。公式唯一来源 `section_strength.check_eccentric` /
    `check_axial`。默认 False 时不新增 diagnostics、不新增表。

    `length_detail=True` 时做 2D **平面索长闭合 `[LENGTH2D]`**：要求模型
    显式挂了 `BridgeSpec.length_2d`（`LengthSpec2D`：逐索目标索力 T*），
    `to_dat()` 才会写 `*CABLE_LENGTH2D`；随后追加一次
    `example_mixed.exe --length-detail-only`，只读它写出的
    `<stem>.length.txt` 里的 `[LENGTH2D]` 段（表由 `res.length_tables()` 取）。
    没挂契约就写中文「不做」，不调内核、不猜 T*、不改分析类型、不偷写段；
    内核无契约段（`ERROR=no_length_request`）也如实给 `no_contract` 状态。
    Python 只解析内核段：不重算 `Lu`、不另求一组下料长度、不由位移反推
    索力、不补零。默认 False 时 `.dat` / `.result` / 默认 HTML 逐位不变。

    `opt_detail=True` 时做 2D **平面索力优化 `[OPT2D]`**：要求模型显式挂了
    `BridgeSpec.opt_2d`（`OptSpec2D`：显式索力箱 TMIN/TMAX + 逐 CABLE 初始
    名义索力 T0 + 登记 BEAM 端弯矩），`to_dat()` 才会写 `*CABLE_OPT2D`；
    随后追加一次 `example_mixed.exe --opt-detail-only`，只读它写出的
    `<stem>.opt.txt` 里的 `[OPT2D]` 段（表由 `res.opt_tables()` 取）。
    没挂契约就写中文「不做」，不调内核、不猜索力箱 / T0 / 登记端、不改
    分析类型、不偷写段；内核无契约段（`ERROR=no_opt_request`）、契约非法
    （`ERROR=missing_tension_bounds`）也如实给 `no_contract` / `kernel_error`
    状态。Python 只解析内核段：不重算优化、不另求一组最优索力、不由位移
    反推弯矩、不补零。段名带 2D 后缀，不与 3D `[OPT]` 解析链串段。
    默认 False 时 `.dat` / `.result` / 默认 HTML 逐位不变。

    `compact_dat`（第十七次 **opt-in，默认 False**）：写盘喂内核的 `.dat`
    节点走 `*FILL`、单元走 `*DO … *ENDDO`，由 `compact_dat_2d.py` 独立实现。
    这是**文本层**压缩，不是新力学能力：FE 内核 `preprocess` 展开后与逐行版
    是同一个模型，每个宏都先过可逆性自检，压不动就逐行。默认 False 时
    `.dat` / `.result` / 默认 HTML 逐位不变；打开后 `res.dat_text` 与
    `res.fingerprint` 按紧凑版计算，并在 `diagnostics` 如实登记（四出口同源）。
    单梁 `fem_eigen_export.spec_to_dat` 不在本轮覆盖范围内。

    `backward_stages=True`（第五十八次 **opt-in，默认 False**）时给
    `example_stage.exe` 追加 `--backward`，走内核的**倒拆法**
    （`solveModel2DStagesBackward`）：从成桥态按阶段号**递减**逐个「拆」回去，
    只读它写出的 `<stem>_stages_backward.txt`（与正装 `_stages.txt` 不同文件）。

    三条必读口径：

    1. **成桥态取 `stages[0]`，不是 `stages[-1]`**。倒拆结果按阶段号递减写盘，
       正装才是最后一行。这里用显式分支区分，不靠「取最后一行」蒙对。
    2. **倒拆与正装不是同一个方程组**。倒拆把 `*STAGE` 的 `ACTIVATE`/`DEACT`
       互换、荷载按阶段**倒序移除**，结果含义是「要拆成这个样子，成桥态该
       保留多少内力」。它是预拱度/合龙分析的参考量，不是正装施工过程量，
       两者**不许相加、不许互相冒充**。
       更要紧的一条：内核倒拆分支在 `buildActiveModel` 里显式
       `prestresses.clear()` / `creepSpecs.clear()` / `shrinkageSpecs.clear()` /
       `tempProfiles.clear()` —— **倒拆完全不施加预应力、不计徐变收缩与温度**，
       只看自重与显式节点/单元荷载。正装则逐阶段带 `st.prestresses`。
       所以只有「无预应力、无时变、无温度」的纯恒载模型，倒拆成桥态才与正装
       数值一致（`forwardBackwardStageResidual` 取的就是这个差）；带束的模型
       两者必然不同，且差值是真实的力学差，不是 bug。
    3. `--backward` 在内核是**最后一个 `else` 分支**，与 `--camber-iterate` /
       `--feedback` / `--iterate` 互斥（同时给会被静默忽略）。这里提前拦截，
       不静默丢参数。

    默认 False 时命令行、输出文件、diagnostics 与计算书**逐位不变**；模型没有
    `*STAGE` 时写中文「不做」，不调内核、不补零。`res.beam`（阶段包络）在两种
    模式下都由全部阶段 min/max 得到，但 `res.final_beam` / `res.final_disp`
    的取值位置不同（见口径 1），`res.backward_stages` 显式记录阶段顺序。

    2D 内核循环退化（`BridgeSpec.fatigue_2d` + 单个 `*STAGE FATIGUE=1`，
    opt-in）：模型显式给出 `*FATIGUE2D`（S-N 曲线 + 逐单元应力谱档）时，
    `to_dat()` 才写这两个段并给 `example_stage.exe` 追加 `--fatigue-detail`；
    求解按 Miner 线性损伤 `D=Σn_i/N_i` 折减 `E_eff=E·(1−D)`，本函数只读
    `<stem>.stage.fatigue.txt` 的 `[FATIGUE2D]` 段进 `res.kernel_fatigue`
    （表由 `res.kernel_fatigue_tables()` 取）并追加一条中文诊断。
    这是唯象刚度折减（未含平均应力修正、次序效应、裂纹扩展），**不构成规范
    疲劳验算合格判定**；与 Python 侧 `fatigue=` 的 JTG D60 应力幅通道是两个
    独立开关、互不替代。默认（`fatigue_2d=None`）`.dat`/命令行/输出/diagnostics
    逐位不变；与 `backward_stages` 互斥（倒拆分支不消费该开关），提前中文拒绝。

    用法::

        spec = build_beam_bridge(span=30, n_spans=3, staged=True, lane=True)
        res = solve_2d(spec)
        [c for c in res.combinations()]     # 三种规范组合
    """
    errs = spec.validate_model()
    if errs:
        raise ValueError("模型校验未通过：\n- " + "\n- ".join(errs))

    out = Path(out_dir).resolve()
    out.mkdir(parents=True, exist_ok=True)
    dat_name = dat_name or "model.dat"
    if not dat_name.lower().endswith(".dat"):
        dat_name += ".dat"
    dat_path = out / dat_name
    dat_path.write_text(spec.to_dat(compact=bool(compact_dat)),
                        encoding="utf-8")

    res = Solve2DResult(
        title=getattr(spec, "title", "") or "未命名",
        dat_text=dat_path.read_text(encoding="utf-8", errors="replace"),
        dat_path=str(dat_path),
        stats={"nodes": len(spec.nodes), "elements": len(spec.elements),
               "stages": len(spec.stages), "lanes": len(spec.lanes)},
    )
    _lifecycle = lifecycle_summary(getattr(spec, "stages", None),
                                   prestress_attr="prestresses")
    if _lifecycle.get("has_lifecycle"):
        res.prestress_lifecycle = _lifecycle
    if compact_dat:
        # diagnostics 会进 report_2d.Report 与 HTML，四出口同源带上这条口径说明。
        res.diagnostics.append(compact_dat_2d.DIAGNOSTIC)

    # 2D 循环退化（opt-in）：BridgeSpec.fatigue_2d 与 *STAGE FATIGUE=1 同时
    # 出现时才写 *FATIGUE2D 段并追加 --fatigue-detail；默认零污染。
    _has_kernel_fatigue = bool(
        getattr(spec, "fatigue_2d", None)
        and getattr(spec.fatigue_2d, "bins", None))
    if _has_kernel_fatigue and backward_stages:
        raise ValueError(
            "backward_stages 与 fatigue_2d 互斥：内核 --backward 倒拆分支"
            "不消费 *STAGE FATIGUE=1（倒拆量是参考量，不参与循环退化）。"
            "请分开两次求解。")

    # ① 恒载/施工阶段 → 成桥态
    if spec.stages:
        exe = _find_exe("example_stage.exe")
        if exe is None:
            raise SolverUnavailable2D(
                "未找到 example_stage.exe，无法做施工阶段正装。请先编译：\n"
                "  cd D:/AI-work/FEM-Eigen && cmake --build build --target example_stage")
        res.solver = exe.name
        # 第二十五次 opt-in：阶段分项损失明细。默认不追加任何参数，
        # 也不删除/写出 .stage.loss.txt，命令行与既有求解逐位不变。
        # 第二十七次 opt-in：阶段有效预加力明细，另一个开关、另一个文件，
        # 默认同样不追加、不删除，两个开关互不依赖。
        _stage_loss_path = out / (dat_path.stem + ".stage.loss.txt")
        _stage_force_path = out / (dat_path.stem + ".stage.force.txt")
        _stage_state_path = out / (dat_path.stem + ".stage.state.txt")
        _stage_has_prestresses = any(
            getattr(st, "prestresses", None)
            for st in (getattr(spec, "stages", None) or []))
        _stage_has_evolve = any(
            getattr(tb, "stage_evolve", False)
            for st in (getattr(spec, "stages", None) or [])
            for ps in (getattr(st, "prestresses", None) or [])
            for tb in [getattr(spec, "prestress_losses", {}).get(ps.loss_ref)])
        _want_stage_state = bool(_stage_has_evolve and not backward_stages)
        _want_stage_loss = bool(
            stage_loss_detail
            or (loss_profile_detail and _stage_has_prestresses))
        if _want_stage_loss and _stage_loss_path.exists():
            _stage_loss_path.unlink()   # 不读上一次求解的残留
        if stage_force_detail and _stage_force_path.exists():
            _stage_force_path.unlink()
        if _want_stage_state and _stage_state_path.exists():
            _stage_state_path.unlink()
        _stage_fatigue_path = out / (dat_path.stem + ".stage.fatigue.txt")
        if _has_kernel_fatigue and _stage_fatigue_path.exists():
            _stage_fatigue_path.unlink()   # 不读上一次求解的残留
        _flags: list[str] = []
        if _has_kernel_fatigue:
            _flags.append("--fatigue-detail")
        if _want_stage_loss:
            _flags.append("--stage-loss-detail")
        if stage_force_detail:
            _flags.append("--stage-prestress-force")
        if _want_stage_state:
            _flags.append("--stage-prestress-state")
        # 三个互斥的迭代/反算模式：内核是 if/else 链，同时给只会跑第一个。
        _modes = [n for n, v in (("camber_iterate", camber_iterate),
                                 ("feedback", feedback),
                                 ("stage_iterate", stage_iterate)) if v]
        if len(_modes) > 1:
            raise ValueError(
                "camber_iterate / feedback / stage_iterate 三者互斥"
                f"（收到 {_modes}）；内核 example_stage 只在 if/else 里跑第一个。")
        if backward_stages and (camber_iterate or stage_iterate):
            # feedback 不在此列：它不共用主调用命令行，是求解后再单跑一次
            # --feedback 的「查询」（见本函数下方），与 --backward 不抢分支。
            raise ValueError(
                "backward_stages 与 camber_iterate / stage_iterate 互斥："
                "内核 --backward 挂在 if(feedback)/camber-iterate/iterate 之后的"
                "最后一个 else 分支，同一命令行同时给会被静默忽略、"
                "倒拆结果不会写出。请分开两次求解。")
        if camber_iterate and not getattr(spec, "cambers", None):
            raise ValueError(
                "camber_iterate=True 但模型没有 *CAMBER：预拱度反算需要显式目标"
                "（BridgeSpec.cambers）")
        if stage_iterate and not (getattr(spec, "stage_targets", None)
                                  and getattr(spec, "stage_controls", None)):
            raise ValueError(
                "stage_iterate=True 但模型缺 *STAGE_TARGET 或 *STAGE_CONTROL")
        if feedback and not getattr(spec, "feedbacks", None):
            raise ValueError("feedback=True 但模型没有 *FEEDBACK")
        if camber_iterate:
            _flags.append("--camber-iterate")
        if stage_iterate:
            _flags.append("--iterate")
        if backward_stages:
            _flags.append("--backward")
        _extra = (_flags or None)
        stdout = _run(exe, dat_name, out, timeout, extra_args=_extra)
        if _want_stage_loss:
            _src = loss2d.STAGE_SOURCE
            if not _stage_loss_path.is_file():
                if stage_loss_detail:
                    res.prestress_stage_loss = {
                        "status": "stage_no_output", "source": _src,
                        "stdout": (stdout or "")[-500:]}
                if loss_profile_detail:
                    res.prestress_stage_loss_profile = {
                        "status": "profile_no_section",
                        "source": l2prof.STAGE_SOURCE, "profiles": [],
                        "reason": f"内核未写出 {_stage_loss_path.name}"}
            else:
                _stage_loss_txt = _stage_loss_path.read_text(
                    encoding="utf-8", errors="replace")
                if stage_loss_detail:
                    res.prestress_stage_loss = loss2d.parse_stage_loss_txt(
                        _stage_loss_txt)
                if loss_profile_detail:
                    res.prestress_stage_loss_profile = \
                        l2prof.parse_stage_profile_2d(
                            _stage_loss_txt,
                            l2prof.lengths_from_stage_spec(spec),
                            n_samples=21)
            if stage_loss_detail:
                res.diagnostics.append(
                    loss2d.stage_status_text(res.prestress_stage_loss))
            if loss_profile_detail:
                res.diagnostics.append(l2prof.status_text(
                    res.prestress_stage_loss_profile))
        elif loss_profile_detail and getattr(spec, "stages", None):
            res.prestress_stage_loss_profile = {
                "status": "profile_no_section",
                "source": l2prof.STAGE_SOURCE, "profiles": [],
                "reason": "模型施工阶段没有预应力束"}
            res.diagnostics.append(l2prof.status_text(
                res.prestress_stage_loss_profile))
        if stage_force_detail:
            _fsrc = loss2d.FORCE_SOURCE
            if not _stage_force_path.is_file():
                res.prestress_stage_force = {
                    "status": "force_no_output", "source": _fsrc,
                    "stdout": (stdout or "")[-500:]}
            else:
                res.prestress_stage_force = loss2d.parse_stage_force_txt(
                    _stage_force_path.read_text(encoding="utf-8",
                                                errors="replace"))
            res.diagnostics.append(
                loss2d.force_status_text(res.prestress_stage_force))
            res.prestress_stage_psc = psc_stage_2d.evaluate(
                spec, res.prestress_stage_force)
            res.diagnostics.append(psc_stage_2d.status_text(
                res.prestress_stage_psc))
        if _want_stage_state:
            _ssrc = prestress_stage_state.SOURCE_2D
            if not _stage_state_path.is_file():
                res.prestress_stage_state = {
                    "status": "state_no_output", "source": _ssrc,
                    "stdout": (stdout or "")[-500:]}
            else:
                res.prestress_stage_state = prestress_stage_state.parse_state_txt(
                    _stage_state_path.read_text(encoding="utf-8",
                                                errors="replace"))
            res.diagnostics.append(
                prestress_stage_state.status_text(res.prestress_stage_state))
            res.prestress_stage_state_psc = psc_stage_2d.evaluate_state(
                spec, res.prestress_stage_state)
            res.diagnostics.append(
                psc_stage_2d.state_status_text(res.prestress_stage_state_psc))
        if _has_kernel_fatigue:
            if not _stage_fatigue_path.is_file():
                res.kernel_fatigue = {
                    "status": "no_output",
                    "source": fatigue_kernel_2d.SOURCE_2D,
                    "rows": [], "tables": {},
                    "stdout": (stdout or "")[-500:]}
            else:
                res.kernel_fatigue =                     fatigue_kernel_2d.parse_stage_fatigue_txt(
                        _stage_fatigue_path.read_text(
                            encoding="utf-8", errors="replace"))
            res.diagnostics.append(
                fatigue_kernel_2d.status_text(res.kernel_fatigue))
        # 迭代/反算模式下内核写的是另一个文件名，不能再去读 _stages.txt。
        if camber_iterate:
            stages_path = out / (dat_path.stem + "_stages_camber_iterated.txt")
        elif stage_iterate:
            stages_path = out / (dat_path.stem + "_stages_iterated.txt")
        elif backward_stages:
            stages_path = out / (dat_path.stem + "_stages_backward.txt")
        else:
            stages_path = out / (dat_path.stem + "_stages.txt")
        if not stages_path.is_file():
            raise SolverUnavailable2D(
                f"内核未写出施工阶段结果 {stages_path.name}。\n{stdout}")
        stages = _parse_stages(stages_path.read_text(encoding="utf-8", errors="replace"))
        if not stages:
            raise SolverUnavailable2D("施工阶段结果为空，无法解析。")
        res.beam = _stage_envelope(stages)
        # 成桥态在两种模式下位置不同：正装按阶段号递增写、取最后一行；
        # 倒拆（--backward）按阶段号递减写、成桥态是**第一行**。这不是
        # 「取哪个都行」——取错就拿到拆到底的空结构，且内力接近 0 不会报错。
        last = stages[0] if backward_stages else stages[-1]
        res.final_disp = {}
        for n, d in last["disp"].items():
            res.final_disp[(int(n), 1)] = float(d["u"])
            res.final_disp[(int(n), 2)] = float(d["v"])
        res.final_beam = _forces_to_final(last["forces"])
        res.stats["stages_solved"] = len(stages)
        creep_note = (
            "二维施工阶段按加载龄期之后的徐变折减模量，老化系数 χ=0.8。"
            "静定梁的位移约放大到 1+χφ，弯矩不随徐变放大。"
            "混凝土收缩按同一组湿度从加载龄期起算，正值缩短，只缩短梁轴。"
            "拉索和钢杆不按这条混凝土曲线徐变或收缩。"
            if float(getattr(spec, "creep_rh", 0.0) or 0.0) > 0.0
            else "这条二维正装不按龄期计算徐变和收缩。")
        res.diagnostics.append(
            (f"施工阶段倒拆（{len(stages)} 个阶段，--backward）：按阶段号递减"
             f"逐个拆除，成桥态取**第一行**（STAGE {last['stage']}）的累计内力。"
             "倒拆量是预拱度 / 合龙分析的参考量，不是正装施工过程量，"
             "**不许与正装结果相加或互相冒充**。")
            if backward_stages else
            (f"施工阶段正装（{len(stages)} 个阶段，增量法）：成桥态取最后一个阶段的"
             "累计内力，与三维 final_beam 语义一致，可和活载包络配对组合。"
             + creep_note))

        # 三个 opt-in 模式的机读产物（内核已算完，这里只解析）。
        if backward_stages:
            # 倒拆的机读记录：阶段出现顺序（递减）与成桥态所在行。
            # 只登记「内核写了什么顺序」，不把倒拆数值二次加工成设计值。
            res.backward_stages = {
                "status": "ok",
                "source": "FEM-Eigen example_stage.exe --backward → "
                          "<stem>_stages_backward.txt",
                "order": [s["stage"] for s in stages],
                "final_stage": last["stage"],
                "final_index": 0,
                "count": len(stages),
            }
        if not (camber_iterate or stage_iterate) and getattr(spec, "cambers", None):
            # `*CAMBER` + 普通正装/倒拆：内核**无条件**写了 _camber.txt 一次解。
            # 这条路径不需要任何开关，此前前处理直接把它丢在磁盘上没读。
            p = out / (dat_path.stem + "_camber.txt")
            if p.is_file():
                res.camber_auto = _parse_plain_camber_txt(
                    p.read_text(encoding="utf-8", errors="replace"))
                res.diagnostics.append(
                    f"预拱度一次解：{len(res.camber_auto.get('nodes') or {})} 个节点，"
                    "由 *CAMBER 给定目标反算（含安装标高）。这是设计给定的目标"
                    "反算值，不是实测制造参数，也未经迭代收敛判据。")
            else:
                res.camber_auto = {"status": "no_output",
                                   "stdout": (stdout or "")[-500:]}
                res.diagnostics.append(
                    "模型有 *CAMBER 但内核未写出 _camber.txt，见内核 stdout。")
        if camber_iterate:
            p = out / (dat_path.stem + "_camber_iterated.txt")
            if p.is_file():
                res.camber = _parse_camber_txt(
                    p.read_text(encoding="utf-8", errors="replace"))
                res.diagnostics.append(
                    f"非线性预拱度反算：{len(res.camber.get('nodes') or {})} 个节点，"
                    f"迭代 {res.camber.get('iterations', 0)} 次（目标=成桥总位移）。")
            else:
                res.camber = {"status": "no_output", "stdout": (stdout or "")[-500:]}
                res.diagnostics.append(
                    "预拱度反算未产出 _camber_iterated.txt，见内核 stdout。")
        if stage_iterate:
            p = out / (dat_path.stem + "_iterate.txt")
            if p.is_file():
                res.stage_iterate = _parse_iterate_txt(
                    p.read_text(encoding="utf-8", errors="replace"))
                res.diagnostics.append(
                    "正装-倒拆迭代：控制变量 "
                    f"{len(res.stage_iterate.get('scales') or {})} 个，"
                    f"迭代 {res.stage_iterate.get('iterations', 0)} 次。")
            else:
                res.stage_iterate = {"status": "no_output",
                                     "stdout": (stdout or "")[-500:]}
                res.diagnostics.append(
                    "正装-倒拆迭代未产出 _iterate.txt，见内核 stdout。")
        if feedback:
            # 反馈是「查询」不是「另一种正装」：主求解照旧跑，这里再单跑一次。
            fb_stdout = _run(exe, dat_name, out, timeout, extra_args=["--feedback"])
            p = out / (dat_path.stem + "_feedback.txt")
            if p.is_file():
                res.feedback = _parse_feedback_txt(
                    p.read_text(encoding="utf-8", errors="replace"))
                res.diagnostics.append(
                    "实测反馈修正：当前响应 "
                    f"{res.feedback.get('current')}，灵敏度 "
                    f"{res.feedback.get('derivative')}，修正量 "
                    f"{res.feedback.get('correction')}。")
            else:
                res.feedback = {"status": "no_output",
                                "stdout": (fb_stdout or "")[-500:]}
                res.diagnostics.append("反馈修正未产出 _feedback.txt，见内核 stdout。")
    else:
        if backward_stages:
            # 没有 *STAGE 就没有「拆」的对象。如实写中文，不调内核、不补零，
            # 也不把一次性静力结果冒充倒拆结果（内核会直接抛「没有定义施工阶段」）。
            res.backward_stages = {
                "status": "no_stages",
                "source": "FEM-Eigen example_stage.exe --backward → "
                          "<stem>_stages_backward.txt",
            }
            res.diagnostics.append(
                "backward_stages=True 但模型没有 *STAGE：倒拆法没有可拆的施工阶段，"
                "本次不做倒拆，成桥态按一次性静力给出。")
        exe = _find_exe("example_mixed.exe")
        if exe is None:
            raise SolverUnavailable2D(
                "未找到 example_mixed.exe，无法做一次性静力。请先编译：\n"
                "  cd D:/AI-work/FEM-Eigen && cmake --build build --target example_mixed")
        res.solver = exe.name
        stdout = _run(exe, dat_name, out, timeout)
        result_path = out / (dat_path.stem + ".result")
        if not result_path.is_file():
            raise SolverUnavailable2D(
                f"内核未写出结果 {result_path.name}。\n{stdout}")
        from fem_eigen_export import parse_result

        r = parse_result(result_path)
        original_ids = {int(e.id) for e in spec.elements}
        original_forces: dict[int, dict[str, float]] = {}
        tendon_forces: dict[int, dict[str, float]] = {}
        generated_other = 0
        for raw_id, v in r["elements"].items():
            eid = int(raw_id)
            row = {"N1": v["N1"], "N2": v["N2"], "M1": v["M1"], "M2": v["M2"],
                   "V1": v["V1"], "V2": v["V2"]}
            if eid in original_ids:
                original_forces[eid] = row
            elif str(v.get("type", "")).upper() == "CABLE":
                tendon_forces[eid] = row
            else:
                generated_other += 1
        # 自动生成筋单元必须与原始梁单元隔离，否则会混入 final_beam/组合表。
        res.final_beam = _forces_to_final(original_forces)
        wants_tendon = any(
            str(getattr(ps, "method", "")).upper() == "TENDON" for ps in
            (getattr(spec, "prestresses", None) or []))
        if tendon_forces or wants_tendon:
            res.tendon = psc_tendon_2d.analyze(
                tendon_forces, generated_non_tendon=generated_other)
            res.diagnostics.append(res.tendon.get("note") or psc_tendon_2d.BOUNDARY_NOTE)
            res.tendon_psc = psc_tendon_2d.evaluate_psc(spec, res.tendon)
            if res.tendon_psc.get("status") != "not_requested":
                res.diagnostics.append(
                    psc_tendon_2d.psc_status_text(res.tendon_psc))
        res.final_disp = {(int(n), 2): float(v["v"]) for n, v in r["nodes"].items()}
        res.diagnostics.append("一次性静力（无施工阶段）：成桥态即当前模型的全荷载解。")

    # ② 车道活载 → 活载内力包络
    want_live_state = True if live_state_influence is None else bool(live_state_influence)
    strict_live_state = live_state_influence is True
    if spec.lanes:
        exe = _find_exe("example_influence.exe")
        if exe is None:
            if strict_live_state:
                raise SolverUnavailable2D(
                    "已请求 2D 活载完整状态影响线，但未找到 example_influence.exe；"
                    "请先编译 FEM-Eigen 的 example_influence 目标。")
            if want_live_state:
                res.live_state = {"status": "unavailable",
                                  "source": live_state_concurrent.SOURCE}
                res.concurrent_combos = {
                    "status": "unavailable",
                    "source": live_state_concurrent.DEFAULT_CONCURRENT_SOURCE,
                    "note": "未找到 example_influence.exe，默认并发组合未生成；"
                            "下方兼容表为分量包络上界。"}
            # 车道不可算时诚实降级：留空 live_beam，组合只出恒载项。
            res.diagnostics.append(
                "模型定义了车道荷载，但未找到 example_influence.exe，"
                "无活载内力包络，组合只出恒载项。")
        else:
            extra_args = (["--live-state-influence"]
                          if want_live_state else None)
            stdout = _run(exe, dat_name, out, timeout, extra_args=extra_args)
            env_path = out / (dat_path.stem + "_envelope_lane1.txt")
            if env_path.is_file():
                env_text = env_path.read_text(encoding="utf-8", errors="replace")
                res.live_beam = _parse_lane_envelope(env_text)
                res.live_disp = _parse_lane_disp(env_text)
                res.diagnostics.append(
                    "车道活载按 JTG D60 影响线最不利布载取包络（成桥构型上线性叠加）。")
                hit = re.search(
                    r"f1_vertical=(\S+)\s+impact_mu=(\S+)\s+impact_factor=(\S+)",
                    env_text)
                if hit:
                    res.impact_factor = float(hit.group(3))
                    # 留一份独立的 f1 参照：opt-in 模态结果必须与它同源，
                    # 禁止报告里出现两套频率（modal_2d.consistency）。
                    res.stats["f1_vertical"] = float(hit.group(1))
                    res.stats["impact_mu"] = float(hit.group(2))
                    res.diagnostics.append(
                        "汽车冲击按竖向基频计入："
                        f"f1={float(hit.group(1)):.2f} Hz，"
                        f"μ={float(hit.group(2)):.3f}，"
                        f"活载放大 {res.impact_factor:.3f}。")
                if _spec_has_cable(spec):
                    res.diagnostics.append(
                        "索承活载走线性影响线：索按线弹性杆一次装配，逐点回代。"
                        "这不是成桥切线刚度，不含 Ernst 与几何刚度。")
            else:
                res.diagnostics.append(
                    f"example_influence.exe 未写出活载包络，组合只出恒载项。\n{stdout}")
            # 自定义影响线明细（opt-in）：只有 .dat 里写了 *INFLUENCE 内核才产出
            # `<stem>_influence_lane<id>.txt`；没有该段时这几行一个字都不写。
            if getattr(spec, "influences", None):
                curves: dict[int, dict[str, Any]] = {}
                for lane_id in range(1, len(spec.lanes) + 1):
                    p = out / f"{dat_path.stem}_influence_lane{lane_id}.txt"
                    if not p.is_file():
                        continue
                    try:
                        curves[lane_id] = vehicle_load_2d.parse_influence_file(p)
                    except ValueError as exc:
                        res.diagnostics.append(
                            f"影响线文件 {p.name} 解析失败：{exc}")
                if curves:
                    total = sum(len(c) for c in curves.values())
                    res.influence = {"status": "ok", "lanes": curves,
                                     "count": total}
                    ids = sorted({k for c in curves.values() for k in c})
                    res.diagnostics.append(
                        f"自定义影响线 {total} 条（{len(curves)} 条车道，"
                        f"目标 id {'/'.join(ids)}）：单位荷载沿车道逐位置，"
                        "值为相对基准态的增量。")
                else:
                    res.influence = {"status": "no_output",
                                     "stdout": (stdout or "")[-500:]}
                    res.diagnostics.append(
                        ".dat 里有 *INFLUENCE，但内核未写出影响线明细，"
                        f"见 example_influence.exe 输出。\n{stdout}")
            if want_live_state:
                ls_path = out / (dat_path.stem + "_live_state.txt")
                if not ls_path.is_file():
                    if strict_live_state:
                        raise SolverUnavailable2D(
                            "已请求 2D 活载完整状态影响线，但 example_influence.exe "
                            f"未写出 {ls_path.name}。\n{stdout}")
                    res.live_state = {"status": "unavailable",
                                      "source": live_state_concurrent.SOURCE}
                    res.concurrent_combos = {
                        "status": "unavailable",
                        "source": live_state_concurrent.DEFAULT_CONCURRENT_SOURCE,
                        "note": "example_influence.exe 未写出完整状态影响线，"
                                "默认并发组合未生成；兼容表为分量包络上界。"}
                else:
                    ls_data = live_state_concurrent.parse_live_state_file(ls_path)
                    res.live_state = {
                        "status": "ok",
                        "source": live_state_concurrent.SOURCE,
                        "file": str(ls_path),
                        "basis": ls_data.basis,
                        "lane_count": len(ls_data.lanes),
                        "target_count": len(ls_data.targets),
                    }
                    if res.final_beam:
                        res.concurrent_combos = (
                            live_state_concurrent.default_concurrent_combinations(
                                ls_data, res.final_beam))
                    if strict_live_state:
                        res.diagnostics.append(
                            f"2D 活载完整状态影响线：{len(ls_data.lanes)} 条车道、"
                            f"{len(ls_data.targets)} 个梁端目标；每个目标在同一加载"
                            "位置同时给出 N/My/Vz，用于完整状态组合。")
    elif want_live_state:
        res.live_state = {"status": "no_lanes",
                          "source": live_state_concurrent.SOURCE}
        res.concurrent_combos = {
            "status": "no_lanes",
            "source": live_state_concurrent.DEFAULT_CONCURRENT_SOURCE,
            "note": "模型没有 *LANE_LOAD，默认并发组合无汽车作用。"}
        if strict_live_state:
            res.diagnostics.append(
                "live_state_influence=True 但模型没有 *LANE_LOAD，本次不生成完整状态影响线。")
    # ②b 车辆列阵 opt-in：只读同一次 example_influence.exe 写出的影响线，
    #    不改 .dat、不改①②的包络与组合输入。
    vehicle_load_2d.apply_vehicle_cases(spec, res, out)

    # ②c 默认作用清单与未验清单：模型顶层温度/命名沉降（settlement_actions）
    #     **默认自动**纳入，显式传入的沉降/风输入亦一并并入；用
    #     action_combinations_2d 求完整状态扩展并发组合（JTG 基本/频遇/准永久）；
    #     F（疲劳）/E（抗震）在 2D 线性静力链无通道，一律进未验清单。
    #     **不改 .dat / .result / 兼容包络表 / diagnostics**。
    _ext = default_action_scope.solve_default_action_scope(
        spec, res.concurrent_combos, out,
        settlement_actions=[a for a in extra_variable_actions
                            if str(getattr(a, "key", "")).startswith("S")],
        wind_actions=[a for a in extra_variable_actions
                      if str(getattr(a, "category", "")) == "wind"],
        timeout=timeout)
    res.extended_actions = _ext
    res.action_scope = default_action_scope.build_action_scope(
        spec, res.concurrent_combos, extended_result=_ext)

    if not res.live_beam:
        res.diagnostics.append(
            "模型未定义车道荷载或内核未产出活载包络，无活载内力，"
            "荷载组合只出恒载项（has_live=False）。")
    if res.live_disp:
        node, (_hi, lo) = min(res.live_disp.items(), key=lambda kv: kv[1][1])
        span = _max_vertical_span(spec)
        line = (
            f"车道活载竖向位移（不计冲击）：节点 {node} "
            f"{lo * 1000:.2f} mm。"
        )
        if span > 0.0:
            lim = span / 600.0
            line += (
                f"JTG D60 表 4.3.2 限值 L/600 = {lim * 1000:.1f} mm"
                f"（最大跨径 {span:.0f} m），"
                + ("满足。" if abs(lo) <= lim else "超出。")
            )
        res.diagnostics.append(line)
    else:
        res.diagnostics.append(
            "没有车道位移包络，不能做 JTG D60 表 4.3.2 的活载挠度限值。")

    # ③ 2D 自振 / 线性屈曲（opt-in）：只读 example_modal.exe 写的
    #    <stem>.modal.txt，不重算 K/M、不改 .dat。缺 exe / 缺段 / 运行失败
    #    一律写中文状态，不摆空表、不补零、不影响①②的结果。
    if modal:
        exe = _find_exe("example_modal.exe")
        if exe is None:
            res.modal = {"status": "unavailable", "source": modal_2d.SOURCE}
        else:
            try:
                _extra = ["--modal-detail"] if modal_detail else None
                stdout = _run(exe, dat_name, out, timeout, extra_args=_extra)
                modal_path = out / (dat_path.stem + ".modal.txt")
                if not modal_path.is_file():
                    res.modal = {"status": "no_output",
                                 "source": modal_2d.SOURCE,
                                 "stdout": (stdout or "")[-500:]}
                else:
                    txt = modal_path.read_text(encoding="utf-8",
                                               errors="replace")
                    res.modal = modal_2d.parse_modal_txt(txt)
                    if modal_detail:
                        # 同一份文本、同一批频率：禁止报告里出现两套频率。
                        res.modal["detail"] = modal_2d.parse_modal_detail(
                            txt, frequencies=res.modal["frequencies"])
            except SolverUnavailable2D as e:
                res.modal = {"status": "solver_error",
                             "source": modal_2d.SOURCE, "reason": str(e)}
        res.modal["consistency"] = modal_2d.consistency(
            res.modal, res.stats.get("f1_vertical"))
        res.diagnostics.append(modal_2d.status_text(res.modal))
        res.diagnostics.append(res.modal["consistency"]["note"])
        if modal_detail:
            det = res.modal.get("detail") or {"status": "no_detail_section"}
            res.modal["detail"] = det
            res.diagnostics.append(modal_2d.detail_status_text(det))
    elif modal_detail:
        res.diagnostics.append(
            "已请求 2D 模态明细，但未请求 2D 自振分析（modal=False）；"
            "本次不做模态明细，不补零、不由 Python 现算。")

    # ③′ 2D 承载力 Mu / Vu（opt-in，纯 Python）：先于应力章执行，让
    #    strength_2d.capacity_note_for(res.capacity) 按实际状态挑措辞。
    #    只走 flex 链；压弯 / 轴压由 ③″ 的独立链负责；不调内核、不写 .dat。
    if capacity:
        res.capacity = capacity_2d.evaluate(res, spec, use_concurrent=True)
        res.diagnostics.append(capacity_2d.status_text(res.capacity))

    # ③″ 2D 压弯 / 轴压（第十六次 opt-in，纯 BS 侧独立口径层）：
    #    不调内核、不写 .dat、不修改 beam_combinations / 12 角点应力。
    if axial_capacity:
        res.axial_capacity = capacity_axial_2d.evaluate(res, spec)
        res.diagnostics.append(
            capacity_axial_2d.status_text(res.axial_capacity))

    # ④ 2D 截面应力验算（opt-in）：只用成桥态内力 + 同一份 spec 的显式
    #    截面/材料参数，不跑新内核、不解析「单元应力 (Pa)」段、不写 .dat。
    #    承载力 Mu / Vu 由 ③′ 的独立 opt-in 章负责；本表按
    #    capacity_note_for(res.capacity) 写明边界，不拿应力利用率冒充。
    if strength:
        res.strength = strength_2d.evaluate(res, spec, use_concurrent=True)
        res.diagnostics.append(strength_2d.status_text(res.strength))

    # ⑤ 2D 分项预应力损失明细 + σl2(x) 沿程分布（两个相邻 opt-in）：
    #    共用一次内核写出的 <stem>.loss.txt，不重算 σl、不补零、不改 .dat。
    if loss_detail or loss_profile_detail:
        _loss_src = loss2d.SOURCE
        _has_loss_model = bool(getattr(spec, "prestress_losses", None)
                               and getattr(spec, "prestresses", None))
        if not _has_loss_model:
            if loss_detail:
                res.prestress_loss = {"status": "no_model",
                                      "source": _loss_src}
            if loss_profile_detail:
                res.prestress_loss_profile = {
                    "status": "profile_no_section", "source": l2prof.SOURCE,
                    "profiles": [],
                    "reason": "模型没有 *PRESTRESS_LOSS 表或非阶段 LOSSREF 束"}
        else:
            exe = _find_exe("example_mixed.exe")
            if exe is None:
                if loss_detail:
                    res.prestress_loss = {"status": "unavailable",
                                          "source": _loss_src}
                if loss_profile_detail:
                    res.prestress_loss_profile = {
                        "status": "profile_unavailable",
                        "source": l2prof.SOURCE, "profiles": []}
            else:
                loss_path = out / (dat_path.stem + ".loss.txt")
                if loss_path.exists():
                    loss_path.unlink()   # 不读上一次求解的残留
                try:
                    stdout = _run(exe, dat_name, out, timeout,
                                  extra_args=["--loss-detail-only"])
                    if not loss_path.is_file():
                        if loss_detail:
                            res.prestress_loss = {
                                "status": "no_output", "source": _loss_src,
                                "stdout": (stdout or "")[-500:]}
                        if loss_profile_detail:
                            res.prestress_loss_profile = {
                                "status": "profile_no_section",
                                "source": l2prof.SOURCE, "profiles": [],
                                "reason": f"内核未写出 {loss_path.name}"}
                    else:
                        loss_txt = loss_path.read_text(
                            encoding="utf-8", errors="replace")
                        if loss_detail:
                            res.prestress_loss = loss2d.parse_loss_txt(loss_txt)
                        if loss_profile_detail:
                            res.prestress_loss_profile = l2prof.parse_profile(
                                loss_txt, l2prof.lengths_from_spec(spec),
                                n_samples=21)
                except SolverUnavailable2D as e:
                    if loss_detail:
                        res.prestress_loss = {
                            "status": "solver_error", "source": _loss_src,
                            "reason": str(e)}
                    if loss_profile_detail:
                        res.prestress_loss_profile = {
                            "status": "profile_unavailable",
                            "source": l2prof.SOURCE, "profiles": [],
                            "reason": str(e)}
        if loss_detail:
            res.diagnostics.append(loss2d.status_text(res.prestress_loss))
            res.prestress_equiv_psc = psc_equiv_2d.evaluate(
                spec, res.prestress_loss)
            if res.prestress_equiv_psc.get("status") not in (
                    "not_requested", "no_loss_output", "no_equiv_prestress"):
                res.diagnostics.append(psc_equiv_2d.status_text(
                    res.prestress_equiv_psc))
        if loss_profile_detail:
            res.diagnostics.append(l2prof.status_text(
                res.prestress_loss_profile))

    # ⑥ 2D 内层 Newton 逐迭代过程量（opt-in）：只读内核写出的
    #    <stem>.newton.txt，不解 K·ΔU=R、不由位移反推残差、不改 .dat / .result。
    if newton_detail:
        _nt_src = newton_2d.SOURCE
        _analysis = str(getattr(spec, "analysis", "LINEAR")).upper()
        if _analysis != "NONLINEAR":
            # 不强制把模型改成非线性：那会改变求解数值路径，属于新造工况。
            res.newton = {"status": "no_nonlinear_model", "source": _nt_src}
        else:
            exe = _find_exe("example_mixed.exe")
            if exe is None:
                res.newton = {"status": "unavailable", "source": _nt_src}
            else:
                nt_path = out / (dat_path.stem + ".newton.txt")
                if nt_path.exists():
                    nt_path.unlink()   # 不读上一次求解的残留
                try:
                    stdout = _run(exe, dat_name, out, timeout,
                                  extra_args=["--newton-detail-only"])
                    if not nt_path.is_file():
                        res.newton = {
                            "status": "no_output", "source": _nt_src,
                            "stdout": (stdout or "")[-500:]}
                    else:
                        res.newton = newton_2d.parse_newton_txt(
                            nt_path.read_text(encoding="utf-8",
                                              errors="replace"))
                except SolverUnavailable2D as e:
                    res.newton = {
                        "status": "solver_error", "source": _nt_src,
                        "reason": str(e)}
        res.diagnostics.append(newton_2d.status_text(res.newton))

    # ⑦ 2D 平面索长闭合 [LENGTH2D]（opt-in）：只读内核写出的
    #    <stem>.length.txt，不重算 Lu、不由位移反推索力、不猜目标索力 T*、
    #    不改分析类型。没有显式契约就不调内核、不偷写 *CABLE_LENGTH2D。
    if length_detail:
        _lg_src = length_2d.SOURCE
        _lsp = getattr(spec, "length_2d", None)
        _targets = getattr(_lsp, "targets", None) if _lsp is not None else None
        if not _targets:
            res.length = {"status": "no_contract", "source": _lg_src}
        else:
            exe = _find_exe("example_mixed.exe")
            if exe is None:
                res.length = {"status": "unavailable", "source": _lg_src}
            else:
                lg_path = out / (dat_path.stem + ".length.txt")
                if lg_path.exists():
                    lg_path.unlink()   # 不读上一次求解的残留
                try:
                    stdout = _run(exe, dat_name, out, timeout,
                                  extra_args=["--length-detail-only"])
                    if not lg_path.is_file():
                        res.length = {
                            "status": "no_output", "source": _lg_src,
                            "stdout": (stdout or "")[-500:]}
                    else:
                        res.length = length_2d.parse_length_txt(
                            lg_path.read_text(encoding="utf-8",
                                              errors="replace"))
                except SolverUnavailable2D as e:
                    res.length = {
                        "status": "solver_error", "source": _lg_src,
                        "reason": str(e)}
        res.diagnostics.append(length_2d.status_text(res.length))

    # ⑧ 2D 平面索力优化 [OPT2D]（第十四次 opt-in）：只读内核写出的
    #    <stem>.opt.txt，不重算优化、不由位移反推弯矩、不猜索力箱 / T0 /
    #    登记梁端、不改分析类型。没有显式契约就不调内核、不偷写 *CABLE_OPT2D。
    if opt_detail:
        _op_src = opt_2d.SOURCE
        _osp = getattr(spec, "opt_2d", None)
        _otargets = getattr(_osp, "targets", None) if _osp is not None else None
        if not _otargets:
            res.opt = {"status": "no_contract", "source": _op_src}
        else:
            exe = _find_exe("example_mixed.exe")
            if exe is None:
                res.opt = {"status": "unavailable", "source": _op_src}
            else:
                op_path = out / (dat_path.stem + ".opt.txt")
                if op_path.exists():
                    op_path.unlink()   # 不读上一次求解的残留
                try:
                    stdout = _run(exe, dat_name, out, timeout,
                                  extra_args=["--opt-detail-only"])
                    if not op_path.is_file():
                        res.opt = {
                            "status": "no_output", "source": _op_src,
                            "stdout": (stdout or "")[-500:]}
                    else:
                        res.opt = opt_2d.parse_opt_txt(
                            op_path.read_text(encoding="utf-8",
                                              errors="replace"))
                except SolverUnavailable2D as e:
                    res.opt = {
                        "status": "solver_error", "source": _op_src,
                        "reason": str(e)}
        res.diagnostics.append(opt_2d.status_text(res.opt))

    # ②c SFD/BMD 明细表（opt-in）：纯读已有单元端内力，不改 .dat、不改
    #    任何求解/组合输入；默认关闭，既有算例与报告逐位不变。
    if diagram_tables:
        res.diagram = {"status": "ok", "source": dg_tables.SOURCE}

    # 统一运行血缘：记录实际 `.dat`、主求解器二进制、同 stem 产物和全部
    # 分析开关。清单失败不抹掉已经得到的数值结果，但会在 diagnostic 明说。
    try:
        primary_result = out / (dat_path.stem + ".result")
        artifacts = sorted(
            p for p in out.glob(dat_path.stem + "*")
            if p.is_file() and p.resolve() != dat_path.resolve()
            and p.name != "run_manifest.json")
        solver_path = _find_exe(res.solver) if res.solver else None
        manifest = build_run_manifest(
            status="success",
            input_path=dat_path,
            solver_path=solver_path,
            result_path=primary_result if primary_result.is_file() else None,
            artifacts=artifacts,
            fields={
                "pipeline": "2d_bridge",
                "solver_key": "2d",
                "analysis_options": {
                    "compact_dat": bool(compact_dat),
                    "modal": bool(modal),
                    "modal_detail": bool(modal_detail),
                    "strength": bool(strength),
                    "capacity": bool(capacity),
                    "axial_capacity": bool(axial_capacity),
                    "loss_detail": bool(loss_detail),
                    "loss_profile_detail": bool(loss_profile_detail),
                    "stage_loss_detail": bool(stage_loss_detail),
                    "stage_force_detail": bool(stage_force_detail),
                    "newton_detail": bool(newton_detail),
                    "length_detail": bool(length_detail),
                    "opt_detail": bool(opt_detail),
                    "camber_iterate": bool(camber_iterate),
                    "feedback": bool(feedback),
                    "stage_iterate": bool(stage_iterate),
                    "backward_stages": bool(backward_stages),
                    "diagram_tables": bool(diagram_tables),
                    "live_state_influence": bool(want_live_state),
                    "kernel_fatigue": bool(_has_kernel_fatigue),
                },
            },
        )
        write_run_manifest(out, manifest)
    except OSError as exc:
        res.diagnostics.append(
            f"运行血缘清单未写出（{type(exc).__name__}: {exc}）；"
            "本次数值结果不受影响")
    # ⑤ PSC 三阶段应力与 JTG 3362 验算闭环：只消费同批已算结果，
    #    不改 .dat / .result / diagnostics / 旧组合表。
    res.psc_closed_loop = psc_closed_loop.evaluate(spec, res)
    # ⑥ 2D TENDON 协同主/次弯矩分离（opt-in，真跑仅预应力工况，不触碰主解）：
    if psc_secondary:
        res.psc_secondary = psc_secondary_2d.evaluate(spec, out_dir=out)
        res.diagnostics.append(psc_secondary_2d.status_text(res.psc_secondary))
    # ⑦ JTG 3362 §6.4 RC / B 类 PSC 受弯裂缝宽度（opt-in，纯 Python，不重算 K·ΔU=R）：
    if crack_width:
        res.crack_width = crack_width_3362.evaluate(res, spec, use_concurrent=True)
        res.diagnostics.append(crack_width_3362.status_text(res.crack_width))
    # ⑦′ JTG 3362 §6.3.1 / §6.3.2 正截面抗裂（opt-in）：全预应力/A 类消费
    #    并发频遇/准永久状态；B 类 §6.3.1 第 1 款 3) 另需仅结构自重单独
    #    工况（真跑 example_mixed.exe，清空其它全部作用），只在模型含 B 类
    #    时才跑，避免对全预应力/A 类模型多调一次内核。
    if crack_resistance:
        sw = None
        if crack_resistance_3362.has_b_class(spec):
            sw = self_weight_state_2d.evaluate(spec, out_dir=out, timeout=timeout)
        res.crack_resistance = crack_resistance_3362.evaluate(
            res, spec, use_concurrent=True, self_weight=sw)
        res.diagnostics.append(
            crack_resistance_3362.status_text(res.crack_resistance))
    # ⑦″ JTG 3362 §6.3.1 第 2 款 / §6.3.3 斜截面抗裂（opt-in，纯 Python）：
    if shear_crack:
        res.shear_crack = shear_crack_3362.evaluate(
            res, spec, use_concurrent=True)
        res.diagnostics.append(
            shear_crack_3362.status_text(res.shear_crack))
    # ⑧ JTG D60 §4.3.7 疲劳荷载物理通道（opt-in，纯 Python，只读同批影响线）：
    #    None 时默认 .dat / diagnostics / 作用清单逐位不变。
    if fatigue is not None:
        import fatigue_d60 as _fat

        cfg = dict(fatigue) if isinstance(fatigue, Mapping) else {}
        res.fatigue = _fat.evaluate(res, spec, **cfg)
        res.diagnostics.append(_fat.status_text(res.fatigue))
        res.action_scope = default_action_scope.build_action_scope(
            spec, res.concurrent_combos, extended_result=_ext,
            fatigue_result=res.fatigue)
    return res


# ---------------------------------------------------------------- CLI 自检
if __name__ == "__main__":
    import sys

    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))  # 2026-12-28 B3c-2 迁入 bridgestudio/solve/ 后指回仓库根
    from console_utf8 import setup_console

    setup_console()

    if not solve_2d_available():
        print("2D 内核不可用，跳过自检")
        raise SystemExit(0)

    from bridge_spec import build_beam_bridge

    spec = build_beam_bridge(span=30.0, n_spans=3, udl_kN=20.0,
                             staged=True, q2_kN=10.0, lane=True)
    res = solve_2d(spec)
    print(f"[2D] {res.title}  内核 {res.solver}  指纹 {res.fingerprint}")
    print(f"     节点 {res.stats['nodes']} / 单元 {res.stats['elements']} / "
          f"阶段 {res.stats['stages_solved']}")
    print(f"     成桥态截面 {len(res.final_beam)} 个 / 活载截面 {len(res.live_beam)} 个")
    w = res.max_vertical_deflection()
    print(f"     最大竖向挠度：节点 {w[0]} = {w[1] * 1000:.3f} mm")
    for c in res.combinations():
        m = c.worst("My")
        print(f"     {c.spec.name}: 控制弯矩 {m[1] / 1e3:.1f} kN·m "
              f"（单元 {m[0][0]}·{m[0][1]} 端，has_live={c.has_live}）")
