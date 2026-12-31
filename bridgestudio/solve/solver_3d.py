"""solver_3d.py —— 三维内核注册表：**一个入口，三个内核，一种返回**。

为什么需要注册表
----------------
接入之前，界面里"用哪个内核"是硬编码的：⑤ 写死 `example_mixed.exe`，
⑥ 写死 `example_3d_grillage.exe`，⑦ 写死 `cable_solver.exe`。于是每加一个
内核就要在界面上再抄一遍"导出 dat → 起进程 → 解析分段文本 → 攒字典"这套
脚手架，连错误提示都要各写一份（"未找到 xxx.exe，请编译 …"）。

现在这张表是唯一的映射：

    模型自身的能力 ──► 内核键 ──► SolverSpec ──► SolveResult

**内核键不靠界面猜，靠模型自述。** `detect_kind()` 只看一条判据：
模型带了 `cable_bridge` 工况段，就说明它要的是几何非线性成桥态求解；
否则就是线性阶段 + 活载包络。这与 `to_dat()` 里的 CABLE 导出分叉是同一条
判据——模型已经说了自己是谁，界面没必要再问一遍。

三条铁律
--------
1. **不可用就直说**：内核缺失时抛 `SolverUnavailable`，消息里带编译命令，
   不返回一个字段空空的 SolveResult 让人以为"算完了但没结果"。
2. **dat 从盘上回读**：`dat_text` 是求解器真正读到的字节，不是 Python 又
   算了一遍的结果。这样"结果过期判定"和"求解实际输入"永远是同一份文本。
3. **内核没算的就不装**：成桥态内核不输出梁内力，`beam` 就留空，并在
   `diagnostics` 里写明原因。空字典是诚实的，假数据不是。
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable

from artifact_lineage import build_run_manifest, file_meta, write_run_manifest
from cable_opt_3d import empty_cable_opt
from dynamic_3d import apply_dynamic_cases
import diagram_tables as dg_tables
from newton_3d import empty_bundle as empty_newton_bundle
from result_3d import KIND_LABELS, SolveResult, _impact_note


class SolverUnavailable(RuntimeError):
    """内核不可用。消息里必须带"怎么装回来"，否则等于没说。"""


@dataclass(frozen=True)
class SolverSpec:
    """一个内核的全部元数据 + 两个钩子。

    `run`    : (model, out_dir, dat_name) -> 内核原始解析字典
    `adapt`  : (model, raw, res) -> None，把原始字典填进 SolveResult
    """

    key: str
    exe_name: str
    available: Callable[[], bool]
    find: Callable[[], Path]
    run: Callable[[Any, Path, str], dict]
    adapt: Callable[[Any, dict, SolveResult], None]
    build_hint: str
    # 结果对象里写的 kind。默认与注册表键一致；非线性施工阶段虽然注册为
    # 独立的 stage_nl 内核，结果仍按 grillage3d 消费（报告/校核/界面缓存
    # 都按这一支分流），故该键显式声明 result_kind="grillage3d"。
    result_kind: str | None = None

    @property
    def label(self) -> str:
        return KIND_LABELS.get(self.key, self.key)

    @property
    def result_key(self) -> str:
        return self.result_kind or self.key


# ---------------------------------------------------------------- 适配器


def _dofs(model: Any) -> int:
    """模型自由度：普通节点 6、BEAM7 节点 7；约束扣除沿用既有口径。"""
    try:
        kinds = {t.id: t.kind for t in getattr(model, "etypes", [])}
        beam7_nodes = {
            nd for e in getattr(model, "elements", [])
            if kinds.get(e.etype) == "BEAM7" for nd in (e.n1, e.n2)
        }
        return (sum(7 if n.id in beam7_nodes else 6 for n in model.nodes)
                - sum(len(b.dofs) for b in model.boundaries))
    except AttributeError:
        return 0


def _adapt_grillage(model: Any, raw: dict, res: SolveResult) -> None:
    # 模态：内核在成桥态构型 + 线弹性刚度上求的 Kφ=λMφ，与下面
    # lane_impact 的 f1_vertical 是同一次特征求解，不是 Python 另算的。
    res.modal = dict(raw.get("modal") or {})
    # 线性屈曲：内核在成桥态构型 + 成桥态恒载合力上解 (K+λKg)φ=0。
    # λ 为空不一定是失败（STATUS=no_compression 是物理预期），状态与
    # 诊断一并带过来，由 buckling_3d 统一解释，不在这里另判一遍。
    res.buckling = dict(raw.get("buckling") or {})
    # 索长迭代 / 几何闭合过程量：只有索承体系链路会带 [LENGTH] 段，
    # 线性梁格这里自然是空 dict，报告层按"不适用"处理，不摆空表。
    res.cable_length = dict(raw.get("cable_length") or {})
    # 线性内核没有共转列式 Newton：明确写"不适用"，不摆空表也不冒充收敛。
    res.newton = dict(raw.get("newton") or
                      empty_newton_bundle("no_newton_section"))
    # [OPT] 段：带约束目标索力优化只挂在 cable_solver 的索承体系链路，
    # 线性梁格不产出；写 no_optimization_requested 而不是空 dict。
    res.cable_opt = dict(raw.get("cable_opt") or
                         empty_cable_opt("no_optimization_requested"))
    res.disp = dict(raw.get("disp") or {})
    res.beam = {int(k): dict(v) for k, v in (raw.get("beam") or {}).items()}
    # BEAM7 的 φ/B 由 fem_eigen_3d 追加的 report 入口解析；非 BEAM7 模型
    # 没有这个键，结果层保持空 dict，不摆空表也不冒充已算。
    res.beam7 = dict(raw.get("beam7") or {})
    res.live = {int(k): tuple(v) for k, v in (raw.get("live") or {}).items()}
    res.final_beam = {(int(e), str(d)): dict(v)
                      for (e, d), v in (raw.get("final_beam") or {}).items()}
    res.final_disp = {(int(n), int(d)): float(u)
                      for (n, d), u in (raw.get("final_disp") or {}).items()}
    res.live_beam = {(int(e), str(d)): dict(v)
                     for (e, d), v in (raw.get("live_beam") or {}).items()}
    res.stage_cables = {(int(s), int(e)): dict(v)
                        for (s, e), v in (raw.get("stage_cables") or {}).items()}
    res.stage_prestress = {(int(s), int(p)): dict(v)
                           for (s, p), v in (raw.get("stage_prestress") or {}).items()}
    res.stage_prestress_loss = {(int(s), int(p)): dict(v)
                                for (s, p), v in (raw.get("stage_prestress_loss") or {}).items()}
    res.stage_prestress_state = dict(raw.get("stage_prestress_state") or {})
    res.stage_prestress_secondary = dict(raw.get("stage_prestress_secondary") or {})
    res.stage_section_stiffness = dict(raw.get("stage_section_stiffness") or {})
    res.stage_bond_slip = dict(raw.get("stage_bond_slip") or {})
    impact = raw.get("lane_impact") or {}
    if impact.get("f1_vertical"):
        res.meta = {
            "f1_vertical": float(impact["f1_vertical"]),
            "impact_mu": float(impact.get("impact_mu") or 0.0),
            "impact_factor": float(impact.get("impact_factor") or 1.0),
        }
    # 内核实际后端 / 回退原因 / 相对残差从结果摘要读入，不猜测。
    si = dict(raw.get("solver_info") or {})
    if si:
        res.meta["solver_backend"] = si.get("backend", "")
        res.meta["solver_fallback"] = bool(si.get("fallback", 0))
        res.meta["solver_residual"] = si.get("residual")
        res.meta["solver_solves"] = si.get("solves")
        if si.get("fallback_reason"):
            res.meta["solver_fallback_reason"] = si["fallback_reason"]
        if si.get("tension_only") and si["tension_only"] != "off":
            # parse_summary 会把纯数字 token 统一转 float（deactivated=2 → 2.0）；
            # 诊断里索号与轮数应按整数 ID 回显，不把 "2.0" 当索号。
            def _int_ids(v: Any) -> str:
                if v is None or str(v).strip() in ("", "-", "None"):
                    return ""
                parts: list[str] = []
                for tok in str(v).replace(";", ",").split(","):
                    tok = tok.strip()
                    if not tok:
                        continue
                    try:
                        f = float(tok)
                        parts.append(str(int(f)) if f.is_integer() else tok)
                    except ValueError:
                        parts.append(tok)
                return ",".join(parts)

            res.meta["solver_tension_only"] = si["tension_only"]
            try:
                res.meta["solver_tension_only_rounds"] = int(float(si["rounds"]))
            except (TypeError, ValueError):
                res.meta["solver_tension_only_rounds"] = si.get("rounds")
            res.meta["solver_tension_only_deactivated"] = _int_ids(si.get("deactivated"))
            res.meta["solver_tension_only_min_active_n"] = si.get("min_active_n")
    st = model.stats() if hasattr(model, "stats") else {}
    res.stats = {**st, "dofs": _dofs(model)}
    res.converged = True                       # 线性求解，无迭代
    res.iterations = None
    res.result_path = str(raw.get("summary") or "")
    res.diagnostics.append(
        "线性阶段分析：不考虑几何非线性、索垂度与只受拉。"
        "本内核输出阶段位移/内力包络与活载包络。")
    if si:
        _fb = ("；实际回退原因：" + str(si["fallback_reason"])) if si.get("fallback_reason") else ""
        res.diagnostics.append(
            f"求解器实际后端 {si.get('backend', '未记录')}、回退 "
            f"{'是' if si.get('fallback') else '否'}、最大相对残差 "
            f"{si.get('residual')}、回代次数 {si.get('solves')}{_fb}。")
    _tension_only = str(res.meta.get("solver_tension_only") or "")
    if _tension_only:
        res.iterations = int(res.meta.get("solver_tension_only_rounds") or 0)
        res.converged = (_tension_only == "converged")
    # ModelSpec3D 的 Element3D 用 etype 引用 ElemTypeDef3D.kind，而不是自带 type；
    # 兼容直接给 type 的其它模型契约，两种口径都要能识别 CABLE。
    _kind_by_etype = {int(t.id): str(getattr(t, "kind", "")).upper()
                      for t in getattr(model, "etypes", []) or []}
    _has_cable = any(
        str(getattr(e, "type", "")).upper() == "CABLE"
        or _kind_by_etype.get(int(getattr(e, "etype", -1))) == "CABLE"
        for e in getattr(model, "elements", []) or [])
    if _tension_only and _has_cable:
        res.diagnostics.append(
            f"本模型启用线性只受拉活动集迭代（状态={_tension_only}，"
            f"轮数={res.meta.get('solver_tension_only_rounds')}，"
            f"受压退出索={res.meta.get('solver_tension_only_deactivated') or '无'}，"
            f"末轮激活索最小轴力={res.meta.get('solver_tension_only_min_active_n')} N）："
            "受压 CABLE 退出刚度后重解；仍不含垂度/Ernst 等效模量与几何非线性，"
            "不替代 cable_stayed 成桥态只受拉+垂度链。")
    elif _has_cable:
        res.diagnostics.append(
            "本模型含 CABLE 单元：三维线性求解按可压桁架计算（不读无应力索长 L0，"
            "无垂度、无只受拉退出），与 Midas 只受拉索不等价；"
            "需要索的物理行为请走非线性成桥/稳定链。")
    res.diagnostics.append(
        "模态取成桥态构型（各阶段 activate/deactivate 后的单元）+ 线弹性刚度"
        "的一致质量矩阵，求前 8 阶 Kφ=λMφ；与汽车冲击系数的 f1_vertical "
        "出自同一次特征求解。参与质量未覆盖全部竖向质量时不宜做反应谱分析。")
    res.diagnostics.append(
        "线性屈曲取成桥态构型 + 成桥态恒载合力作参考荷载（阶段增量累加），"
        "按 (K+λ·Kg)φ=0 求前 6 阶 λ，Pcr=λ·P_ref。λ 是荷载整体放大倍数，"
        "不是规范稳定安全系数；不含初始缺陷/材料非线性/几何非线性，是上限。"
        "参考荷载下没有受压杆件时 STATUS=no_compression、无 λ，属物理预期。")
    if any(float(getattr(s, "time", 0.0) or 0.0) > 0.0
           for s in getattr(model, "stages", []) or []):
        from result_3d import stage_time_effect_note
        res.diagnostics.append(stage_time_effect_note(model, res.solver))
    if res.final_beam:
        res.diagnostics.append(
            "荷载组合取「成桥态」单值（各施工阶段内力累加），不取阶段包络："
            "阶段包络里含未浇筑完成的悬臂临时内力，与运营期活载不属同一构型。")
    if not res.live_beam:
        if res.live:
            res.diagnostics.append(
                "模型已定义车道荷载并产出活载位移包络，但无梁单元活载内力包络"
                "（[LIVE_BEAM] 缺失；纯 TRUSS 模型属物理预期）。组合按活载位移"
                "包络参与，不按梁内力组合。")
        else:
            res.diagnostics.append(
                "模型未定义车道荷载（LANE_3D），无活载内力，荷载组合只出恒载项。")
    elif res.meta.get("f1_vertical"):
        res.diagnostics.append(_impact_note(res.meta).lstrip("，") + "。")
    if not _tension_only and any(t.kind == "CABLE" for t in getattr(model, "etypes", [])):
        res.diagnostics.append(
            "模型含 CABLE 单元，但线性内核把它们当 TRUSS 处理（可压）。"
            "要按只受拉 + 垂度算成桥态，请走 cable_stayed 内核。")
    if res.beam7:
        res.diagnostics.append(
            "BEAM7 结果取自 example_3d_report：第 7 自由度 φ 与双力矩 B 已接通。"
            "内核不输出翘曲正应力/剪应力，也不拆分约束扭矩 T_w；"
            "Midas 普通 BEAM 只对 6DOF 共有子集可比，φ/B 不写成 Midas 已对拍。")



def _adapt_cable(model: Any, raw: dict, res: SolveResult) -> None:
    # 索承体系模态必须用成桥态一致切线刚度（张紧索的切线刚度 >> 弹性刚度），
    # 由内核 modalFromTangent 给出，与 f1_vertical / μ 同源。
    res.modal = dict(raw.get("modal") or {})
    # 内核对索承体系只写 ERROR=nonlinear_state_not_supported 段，这里照收，
    # 报告层如实标注「本次未产出」，不拿线弹性 λ 冒充非线性稳定结论。
    res.buckling = dict(raw.get("buckling") or {})
    # [LENGTH] 段：内核把索长迭代 / 制造线形几何闭合的逐轮误差、步长、
    # 影响矩阵 J 写进来；Python 只解析，不重跑 Newton。
    res.cable_length = dict(raw.get("cable_length") or {})
    # [NEWTON] 段：最终成桥态那一次共转列式 Newton 的荷载步 / 残差过程；
    # 旧内核没这段时保留 error，报告层写明"未输出"。
    res.newton = dict(raw.get("newton") or
                      empty_newton_bundle("no_newton_section"))
    # [OPT] 段：OPTIMIZE=0 时内核也写 ERROR 段，照收不静默；旧内核没段时
    # 由 fem_eigen_cable 统一写 no_opt_section。
    res.cable_opt = dict(raw.get("cable_opt") or
                         empty_cable_opt("no_opt_section"))
    # 极值点稳定路径：只有 `STABILITY=1` 才有独立产物。空 dict = 没请求，
    # 报告层不出章；有产物但 STATUS/CONVERGED 不佳时照收，由报告如实写。
    res.stability = dict(raw.get("stability") or {})
    meta = dict(raw.get("meta") or {})
    res.meta = meta
    res.converged = bool(raw.get("converged"))
    res.iterations = int(meta.get("iterations", 0)) if meta.get("iterations") is not None else None
    res.elapsed_ms = float(meta["elapsed_ms"]) if meta.get("elapsed_ms") is not None else None
    res.stats = {
        "nodes": int(meta.get("nodes", 0)),
        "elements": int(meta.get("elements", 0)),
        "dofs": int(meta.get("dofs", 0)),
        "cables": int(meta.get("cables", 0)),
        "stages": 0,
    }
    res.cables = list(raw.get("cables") or [])
    res.camber = dict(raw.get("camber") or {})
    res.erected = dict(raw.get("erected") or {})
    # 梁端内力：索承体系的应力验算靠它。旧内核没有这一段，缺失时留空，
    # 由 result_3d 明说"没做"而不是报一个假的利用率。
    res.girder_ends = {
        (int(g["elem"]), int(g["end"])):
            {"N": float(g["N"]), "My": float(g["My"]), "Vz": float(g["Vz"])}
        for g in (raw.get("girder_ends") or [])}
    # 活载梁内力包络（成桥态切线刚度影响线）：min/max 成对。
    res.girder_live = {
        (int(g["elem"]), int(g["end"])): {
            "NMin": float(g["NMin"]), "NMax": float(g["NMax"]),
            "MyMin": float(g["MyMin"]), "MyMax": float(g["MyMax"]),
            "VzMin": float(g["VzMin"]), "VzMax": float(g["VzMax"]),
        }
        for g in (raw.get("girder_live") or [])}
    # B-7b opt-in：[GIRDER_LIVE_STATE] 成桥态切线刚度活载并发状态影响线。
    res.cable_live_state = dict(raw.get("cable_live_state") or {})
    # 成桥态是"一个确定状态"，但对外仍按包络给：一个状态的包络就是 (v, v)。
    res.disp = {(int(n), int(d)): (float(v), float(v))
                for (n, d), v in (raw.get("u") or {}).items()}
    res.result_path = str(raw.get("result") or "")
    res.stdout = str(raw.get("stdout") or "")
    res.diagnostics.append(
        "几何非线性成桥态：共转列式 + 索垂度 + 索长反算，输出下料索长与制造线形。")
    res.diagnostics.append(
        "模态在成桥态一致切线刚度上求 Kφ=λMφ（含索的 Ernst 效应与几何刚度），"
        "线弹性装配刚度会把索算软、基频算低；与 f1_vertical / 冲击系数 μ 同源。")
    res.diagnostics.append(
        "线性屈曲因子不适用：成桥态是共转列式几何非线性平衡态，一致切线刚度"
        "已含成桥态几何刚度。需做非线性稳定全过程（荷载–位移极值点）分析，"
        "本版本未覆盖，内核写 [BUCKLING] ERROR 段而不是给一个假的 λ。")
    res.diagnostics.append(
        "梁端内力（[GIRDEREND]）是成桥态恒载标准值；活载内力包络（[GIRDER_LIVE]）"
        "在成桥态切线刚度上线性化求得（索的切线刚度远大于弹性刚度，不能用线弹性"
        "影响线），两者配对做荷载组合。")
    if not res.girder_live:
        res.diagnostics.append(
            "模型未定义车道荷载（LANE_3D）或内核未产出活载包络，"
            "活载内力缺失，荷载组合只出恒载项。")


def _adapt_suspension(model: Any, raw: dict, res: SolveResult) -> None:
    """悬索桥成桥态：复用斜拉桥的适配，再补上悬索桥专有的四组数据。

    复用是有意的：`.dat` 是同一个、`cable_solver.exe` 是同一个、成桥态语义
    也一样（下料长度 + 制造线形 + 成桥位移）。真正的差别只在**多出来什么**：
    主缆是一条连续索，所以要分段给出索力链；吊索是恒载的直接承担者；加劲梁
    在恒载下本该几乎不受力——这三张表就是悬索桥计算书的主干。
    """
    _adapt_cable(model, raw, res)
    res.main_cable = list(raw.get("main_cable") or [])
    res.hangers = list(raw.get("hangers") or [])
    res.girder = list(raw.get("girder") or [])
    res.reaction = dict(raw.get("reaction") or {})
    res.cable_shape = {int(k): tuple(v)
                       for k, v in (raw.get("cable_shape") or {}).items()}
    res.erection = list(raw.get("erection") or [])
    res.erection_shape = {int(k): list(v)
                          for k, v in (raw.get("erection_shape") or {}).items()}
    if res.erection:
        res.diagnostics.append(
            "施工阶段按分级找形模拟：主缆下料长度 L0 固定，从空缆起，主跨加劲梁"
            "自跨中向两侧对称吊装一期恒载（钢箱梁自重），合拢后施加二期铺装。"
            "铺装态矢高与成桥态一致是本次模拟的自洽判据。")
    sys_name = str(res.meta.get("susp_system") or "EARTH").upper()
    res.diagnostics.append(
        "体系：" + ("地锚式（主缆锚在锚碇，H 传给地基，梁端纵向固定）"
                    if sys_name == "EARTH" else
                    "自锚式（主缆锚在加劲梁端，H 压进梁，纵向约束放跨中）")
        + "；主缆线形由恒载找形确定，不是人为给定。")
    res.diagnostics.append(
        "加劲梁走单梁线（平面模型），主缆与吊索节点的平面外自由度按平面问题"
        "处理；双索面与横撑不在本版范围。")
    res.diagnostics.append(
        "塔处加劲梁竖向支座按支座反力计（不细分塔梁传力路径）：塔柱轴力若需"
        "计入该反力，请在 [REACTION] 里取塔位梁节点的竖向反力叠加。")


def _adapt_stage_nl(model: Any, raw: dict, res: SolveResult) -> None:
    """非线性施工阶段的适配器：装配真源在 `fem_eigen_stage_nl`。

    这里不碰数值，只把注册表 `run` 交回的原始行交给同一份装配逻辑，
    保证「界面走注册表」和「脚本直接调 solve_staged_result」得到同一个结果。
    """
    from fem_eigen_stage_nl import adapt_stage_nl

    adapt_stage_nl(model, raw, res)


# ---------------------------------------------------------------- 注册表


def _surface_available() -> bool:
    try:
        _find_surface_exe()
        return True
    except Exception:
        return False


def _find_surface_exe() -> Path:
    from fem_eigen_3d import _find_exe_surface
    return _find_exe_surface()


def solve_influence_surface_3d(model: Any, out_dir: Path,
                               dat_name: str) -> dict:
    from fem_eigen_3d import solve_influence_surface
    return solve_influence_surface(model, out_dir, dat_name)


def solve_influence_surfaces_3d(model: Any, out_dir: Path,
                               dat_name: str) -> list[dict]:
    """**逐个响应目标各跑一次**，返回每个目标自己的影响面。

    内核 `example_3d_influence_surface` 对每个 `*INFLUENCE_3D` 都写同一个
    `<stem>_surface.csv`：多目标时前面的被覆盖、只剩最后一个。要全部取得只能
    一个目标一个进程——每次只放一个目标、stem 加 `_t<i>` 后缀，输出互不覆盖。

    单目标（绝大多数模型）就是原来那一次调用，**不多起进程**；多目标才按目标
    数线性增加（每个目标一次，与用户声明的目标数成正比，不做隐藏重算）。
    """
    infs = list(getattr(model, "influences", []) or [])
    if len(infs) <= 1:
        return [solve_influence_surface_3d(model, out_dir, dat_name)]
    import copy

    stem = dat_name[:-4] if dat_name.lower().endswith(".dat") else dat_name
    out: list[dict] = []
    for i, inf in enumerate(infs, 1):
        sub = copy.deepcopy(model)
        sub.influences = [inf]
        out.append(solve_influence_surface_3d(
            sub, Path(out_dir), f"{stem}_t{i}.dat"))
    return out


def _adapt_influence_surface(model: Any, raw: Any, res: SolveResult) -> None:
    """影响面结果并进统一结果容器：不留任何"假装算过"的空表。

    `raw` 可以是单次求解的 dict，也可以是**逐目标各跑一次**后的 list。两种
    形态都归到同一个 `targets` 列表：每项记 `node/dof/label/status/values/
    table/csv`，顶层字段取**第一个成功目标**，让只读顶层的老读者（图、正文
    引言）行为不变。

    `overwritten` 保留但恒为 False：逐目标各跑一次之后不存在覆盖；保留键是
    为了让"读 `overwritten` 判断是否残缺"的旧代码拿到 False 而不是 KeyError。
    """
    raws = raw if isinstance(raw, list) else [raw]
    infs = list(getattr(model, "influences", []) or [])
    y_nodes = list(getattr(getattr(model, "lane_surface", None),
                          "y_nodes", []) or [])
    # 单次求解（`SolverSpec.adapt` 直调）时内核把每个目标写到同一个 CSV、
    # 产物是**最后一个**目标；逐个各跑一次的 list 路径才与 infs 一一对应。
    single = not isinstance(raw, list)
    idx = ([len(infs) - 1] if single and infs else list(range(len(raws))))
    targets: list[dict] = []
    for i, r in enumerate(raws):
        r = dict(r or {})
        tbl = dict(r.get("surface") or {})
        inf = infs[idx[i]] if idx[i] < len(infs) else None
        node, dof = getattr(inf, "node", None), getattr(inf, "dof", None)
        targets.append({
            "node": node, "dof": dof,
            "label": f"{node}:{dof}" if node is not None else f"#{i + 1}",
            "status": "ok" if tbl.get("rows") else "empty",
            "values": dict(r.get("values") or {}),
            "table": tbl,
            "csv": str(r.get("csv") or ""),
        })
    ok = [t for t in targets if t["status"] == "ok"]
    if not ok:
        res.influence_surface = {"status": "empty", "targets": targets,
                                 "n_targets": len(targets), "n_ok": 0}
        return
    first = ok[0]
    tbl = dict(first["table"])
    surf = getattr(model, "lane_surface", None)
    # 把**加载参数**随结果一起带上来：`result_3d.tables()` 之后要把 η 换算成
    # 车道荷载效应（影响线加载），它拿不到 model.lane_surface 时就得靠这份
    # 快照，不能在报告层再猜一次 q/P。
    load = ({
        "code": str(getattr(surf, "code", "") or ""),
        "q": float(getattr(surf, "q", 0.0) or 0.0),
        "p": float(getattr(surf, "p", 0.0) or 0.0),
        "dof": int(getattr(surf, "dof", 3) or 3),
        "impact": float(getattr(surf, "impact", 1.0) or 1.0),
        "reduction": float(getattr(surf, "reduction", 1.0) or 1.0),
        "lanes": int(getattr(surf, "lane_count", 1) or 1),
    } if surf is not None else {})
    # `values` 与 `y_nodes` 必须一起带上来：`result_3d.tables()` 要用**原始格点**
    # 重建逐纵向控制值表。只存 `table()` 的汇总（rows/max/min/count）会让
    # `sf["values"]` 恒为空 —— 表键在、行永远不出（"空架子"）。
    res.influence_surface = {
        "status": "ok",
        "source": "example_3d_influence_surface.exe → _surface.csv",
        **tbl,
        "values": dict(first["values"]),
        "y_nodes": y_nodes,
        "influences": len(infs) or len(targets),
        "n_targets": len(targets),
        "n_ok": len(ok),
        "targets": targets,
        "load": load,
        # 单次求解 + 多目标 = 只拿到最后一个（True）；逐目标各跑一次 = False。
        # 键一直保留，读 `overwritten` 的旧读者不会 KeyError。
        "overwritten": bool(single and len(infs) > 1),
        "path": first["csv"],
    }
    # 影响面本身不是位移/内力，不进 disp/beam；只补一条统计与说明。
    res.stats["surface_cells"] = int(tbl.get("count") or 0)
    note = (f"影响面 {tbl.get('count')} 个格点，纵向最大 {tbl.get('max'):.6g}"
            f"（x_node={tbl.get('max_x')}）")
    if len(targets) > 1:
        note += (f"；{len(targets)} 个响应目标**逐个各跑一次**"
                 f"（单目标不受影响），{len(ok)}/{len(targets)} 个取得")
    elif single and len(infs) > 1:
        note += (f"；单次求解只取得最后一个目标 {targets[0]['label']}，"
                 f"其余 {len(infs) - 1} 个被同一个 surface CSV 覆盖")
    res.meta.setdefault("notes", []).append(note + "。")


def _adapt_surface_vehicle_cases(model: Any, res: SolveResult) -> None:
    """消费已算出的 3D 车行道面 η，按显式车辆工况做实际轴列/轮位扫描。

    本函数不改 `influence_surface`、不重跑影响面，也不把失败工况补成 0。
    无车辆工况时保持 `not_requested`；有工况但无可用影响面时记 `unavailable`；
    单个车辆/目标失败按项记录 `error`，成功项仍保留，整体为 `partial/error`。
    """
    raw_cases = list(getattr(model, "surface_vehicle_cases", []) or [])
    if not raw_cases:
        res.surface_vehicle = {"status": "not_requested"}
        return
    try:
        from influence_surface_2d import SurfaceVehicleCase
        import surface_load_3d
        SurfaceLaneGroup = surface_load_3d.SurfaceLaneGroup
    except Exception as exc:  # noqa: BLE001
        res.surface_vehicle = {
            "status": "error", "reason": f"车辆扫描模块不可用：{exc}",
            "cases": [], "targets": [], "n_cases": 0, "n_targets": 0,
            "n_ok": 0, "n_error": 0,
        }
        res.meta.setdefault("notes", []).append("实际轮位扫描未执行：模块不可用。")
        return

    normalized: list[Any] = []
    case_meta: list[dict[str, Any]] = []
    for i, raw in enumerate(raw_cases):
        is_group = (isinstance(raw, SurfaceLaneGroup)
                    or (isinstance(raw, dict) and "lanes" in raw))
        if is_group:
            raw_name = (raw.name if isinstance(raw, SurfaceLaneGroup)
                        else str(raw.get("name") or f"#{i + 1}"))
            try:
                g = (raw if isinstance(raw, SurfaceLaneGroup)
                     else SurfaceLaneGroup.model_validate(raw))
            except Exception as exc:  # noqa: BLE001
                normalized.append(None)
                case_meta.append({
                    "index": i, "name": raw_name, "status": "error",
                    "kind": "independent_lanes", "error": str(exc),
                })
                continue
            normalized.append(("independent_lanes", g))
            case_meta.append({
                "index": i, "name": g.name, "status": "ok",
                "kind": "independent_lanes", "lane_count": len(g.lanes),
                "axles": sum(len(c.axles) for c in g.lanes),
                "total_load_N": sum(float(a.load_N)
                                    for c in g.lanes for a in c.axles),
                "lanes": [{
                    "name": c.name, "y_fixed_m": float(c.y_fixed_m),
                    "direction": c.direction, "step_x_m": float(c.step_x_m),
                    "speed_mps": float(c.speed_mps), "axles": len(c.axles),
                    "total_load_N": sum(float(a.load_N) for a in c.axles),
                    "definition": c.model_dump(mode="json"),
                } for c in g.lanes],
                "definition": g.model_dump(mode="json"),
            })
            continue
        try:
            c = raw if isinstance(raw, SurfaceVehicleCase) else SurfaceVehicleCase.model_validate(raw)
        except Exception as exc:  # noqa: BLE001
            raw_name = (str(raw.get("name"))
                        if isinstance(raw, dict) and raw.get("name")
                        else f"#{i + 1}")
            normalized.append(None)
            case_meta.append({
                "index": i, "name": raw_name, "status": "error",
                "kind": "single_vehicle", "error": str(exc),
            })
            continue
        normalized.append(("single_vehicle", c))
        case_meta.append({
            "index": i, "name": c.name, "status": "ok",
            "kind": "single_vehicle",
            "axles": len(c.axles),
            "total_load_N": sum(float(a.load_N) for a in c.axles),
            "step_x_m": float(c.step_x_m), "step_y_m": float(c.step_y_m),
            "scan_y": bool(c.scan_y), "y_fixed_m": float(c.y_fixed_m),
            "direction": c.direction, "speed_mps": float(c.speed_mps),
            "definition": c.model_dump(mode="json"),
        })

    sf = res.influence_surface or {}
    targets = [t for t in (sf.get("targets") or [])
               if t.get("status") == "ok" and t.get("values")]
    base = {
        "source": ("surface_load_3d.vehicle_effects / independent_lane_effects "
                   "(3D *LANE_SURFACE_3D eta)"),
        "cases": case_meta, "n_cases": len(case_meta),
    }
    if sf.get("status") != "ok" or not targets:
        reason = "3D 车行道面影响面未生成或为空"
        res.surface_vehicle = {
            **base, "status": "unavailable", "reason": reason,
            "targets": [], "n_targets": 0, "n_ok": 0, "n_error": 0,
        }
        res.meta.setdefault("notes", []).append(f"实际轮位扫描未执行：{reason}。")
        return

    surf = getattr(model, "lane_surface", None)
    x_nodes = list(getattr(surf, "x_nodes", []) or [])
    y_nodes = list(getattr(surf, "y_nodes", []) or [])
    node_xy = {int(n.id): (float(n.x), float(n.y))
               for n in (getattr(model, "nodes", []) or [])}
    surface_dof = int((sf.get("load") or {}).get("dof") or 3)
    target_results: list[dict[str, Any]] = []
    errors: list[str] = []
    n_ok = n_err = 0
    for target in targets:
        label = str(target.get("label") or f"{target.get('node')}:{target.get('dof')}")
        results: list[dict[str, Any]] = []
        for i, c in enumerate(normalized):
            name = case_meta[i]["name"]
            if c is None:
                err = case_meta[i].get("error", "车辆工况非法")
                results.append({"case": name, "case_index": i,
                                "kind": case_meta[i].get("kind", ""),
                                "status": "error", "effects": None, "error": err})
                errors.append(f"{label}/{name}: {err}")
                n_err += 1
                continue
            kind, obj = c
            try:
                if kind == "independent_lanes":
                    eff = surface_load_3d.independent_lane_effects(
                        target["values"], x_nodes, y_nodes, node_xy, obj,
                        label=label)
                else:
                    eff = surface_load_3d.vehicle_effects(
                        target["values"], x_nodes, y_nodes, node_xy, obj,
                        label=label)
            except Exception as exc:  # noqa: BLE001
                results.append({"case": name, "case_index": i,
                                "kind": kind,
                                "status": "error", "effects": None, "error": str(exc)})
                errors.append(f"{label}/{name}: {exc}")
                n_err += 1
            else:
                rec = {"case": name, "case_index": i, "kind": kind,
                       "status": "ok", "effects": eff, "error": ""}
                if kind == "single_vehicle":
                    static: dict[str, Any] = {}
                    for side, hx, hy, ctrl in (
                        ("max", eff["x_max"], eff["y_max"], eff["max_N"]),
                        ("min", eff["x_min"], eff["y_min"], eff["min_N"]),
                    ):
                        try:
                            static[side] = surface_load_3d.vehicle_nodal_loads(
                                x_nodes, y_nodes, node_xy, obj,
                                head_x=hx, head_y=hy, dof=surface_dof)
                        except Exception as exc:         # noqa: BLE001
                            static[side] = {"status": "error",
                                            "error": str(exc)}
                        else:
                            if static[side].get("status") == "ok":
                                static[side]["control_response_N"] = float(ctrl)
                    rec["equivalent_static_loads"] = static
                results.append(rec)
                n_ok += 1
        target_results.append({
            "node": target.get("node"), "dof": target.get("dof"),
            "label": label, "results": results,
        })
    # 固定横向的单车辆/同步并排车队：把全部成功目标在相同车头 x 处组装为
    # 并发状态。独立纵向车道组/横向扫描不在此硬拼，避免混用不同位置或不同 y。
    state_scans: list[dict[str, Any]] = []
    if len(target_results) >= 2 and len(target_results) == len(targets):
        tmeta = [{"label": tr["label"], "node": tr["node"], "dof": tr["dof"]}
                 for tr in target_results]
        for i, c in enumerate(normalized):
            if c is None:
                continue
            kind, obj = c
            if kind != "single_vehicle" or bool(getattr(obj, "scan_y", True)):
                continue
            effs: list[dict[str, Any]] = []
            all_ok = True
            for tr in target_results:
                rec = tr["results"][i]
                if rec.get("status") != "ok" or not rec.get("effects"):
                    all_ok = False
                    break
                effs.append(rec["effects"])
            if not all_ok:
                continue
            name = case_meta[i]["name"]
            try:
                st = surface_load_3d.surface_state_effects_from_effects(
                    effs, obj, target_meta=tmeta)
                state_scans.append({"case": name, "case_index": i, **st})
            except Exception as exc:                 # noqa: BLE001
                state_scans.append({
                    "case": name, "case_index": i, "status": "error",
                    "error": str(exc),
                })
    status = ("ok" if n_ok and not n_err else
              "partial" if n_ok else "error")
    sv_out: dict[str, Any] = {
        **base, "status": status, "targets": target_results,
        "n_targets": len(target_results), "n_ok": n_ok, "n_error": n_err,
        "errors": errors,
    }
    if state_scans:
        sv_out["state_scans"] = state_scans
        sv_out["n_state_scans"] = sum(
            1 for s in state_scans if s.get("status") == "ok")
    res.surface_vehicle = sv_out
    if n_err:
        res.meta.setdefault("notes", []).append(
            f"实际轮位扫描：{n_ok} 项成功，{n_err} 项未完成；"
            + "；".join(errors[:3]) + ("…" if len(errors) > 3 else ""))


def _report_available() -> bool:
    try:
        _find_report_exe()
        return True
    except Exception:
        return False


def _has_beam7(model: Any) -> bool:
    """模型里是否有 BEAM7 单元类型（七自由度、翘曲 φ）。"""
    return any(str(getattr(t, "kind", "")).upper() == "BEAM7"
               for t in getattr(model, "etypes", []) or [])


def _has_k0(model: Any) -> bool:
    """模型里是否有单元带无应力曲率（K0Y/K0Z）。

    曲率明细只在有曲率单元时才有内容：没有就去跑 `--curvature-detail`
    纯属多起一次进程，且产物是 `no_section`。
    """
    return any(getattr(e, "k0y", 0.0) or getattr(e, "k0z", 0.0)
               for e in getattr(model, "elements", []))


def _run_grillage_tenscomp(model: Any, out: Path, dat_name: str) -> dict:
    """线性梁格 + Midas ELNK TENS/COMP：用活动集驱动 3D 内核。

    每个活动集都只把当前激活的单向弹簧写成线性 SPRING，调用一次
    ``example_3d_grillage.exe``；最终结果来自最后一轮稳定活动集，原始
    ``.dat``/summary 均留在作业目录。多阶段、BEAM7、索承体系显式拒绝。
    """
    from fem_eigen_3d import solve_3d as solve_3d_raw
    from midas_tenscomp import (TensCompSpec, normalize_tenscomp_meta,
                                solve_tenscomp)
    from model_spec_3d import validate_model_3d

    errs, _ = validate_model_3d(model)
    if errs:
        raise ValueError("TENS/COMP 模型预检失败：" + "；".join(errs[:3]))
    node_ids = {int(n.id) for n in model.nodes}
    metas = [normalize_tenscomp_meta(m, node_ids=node_ids)
             for m in (getattr(model, "mct_tenscomp_links", None) or [])]
    if not metas:
        raise ValueError("TENS/COMP 活动集入口没有连接元数据")
    if any(str(t.kind).upper() == "BEAM7" for t in model.etypes):
        raise ValueError(
            "Midas ELNK TENS/COMP 活动集暂不支持 BEAM7；请改用普通 BEAM/TRUSS 梁格")
    stages = list(getattr(model, "stages", None) or [])
    base_ids = {int(e.id) for e in model.elements}
    if len(stages) > 1:
        raise ValueError(
            "Midas ELNK TENS/COMP 活动集暂不支持多施工阶段；仅支持无 *STAGE "
            "的线性静力或全激活单阶段梁格")
    if stages:
        st = stages[0]
        if (set(int(x) for x in st.activate) != base_ids
                or bool(getattr(st, "deactivate", None))
                or bool(getattr(st, "added_boundaries", None))
                or bool(getattr(st, "removed_boundaries", None))):
            raise ValueError(
                "Midas ELNK TENS/COMP 活动集只接受全激活单阶段梁格；"
                "阶段增减单元/支座的二阶路径请先简化模型")

    next_id = max(base_ids, default=0) + 1
    specs: list[TensCompSpec] = []
    for i, meta in enumerate(metas):
        dof = int(meta["dof"])
        specs.append(TensCompSpec(
            id=next_id + i, node_i=int(meta["node_i"]),
            node_j=int(meta["node_j"]), dof=dof,
            kind=str(meta["link"]), k=float(meta["stiffness"][dof - 1])))
    spring_types = [int(t.id) for t in model.etypes
                    if str(t.kind).upper() == "SPRING"]
    spring_etype = (spring_types[0] if spring_types else
                    max((int(t.id) for t in model.etypes), default=0) + 1)
    base_model = model.model_copy(update={"mct_tenscomp_links": []})
    stem = Path(dat_name).stem

    def _trial(active_model: Any, tag: str) -> dict:
        raw = solve_3d_raw(active_model, out, f"{stem}__{tag}.dat",
                           timeout=120.0)
        node_dof: dict[int, list[float]] = {}
        for (node, dof), val in (raw.get("final_disp") or {}).items():
            arr = node_dof.setdefault(int(node), [0.0] * 6)
            if 1 <= int(dof) <= 6:
                arr[int(dof) - 1] = float(val)
        raw["node_dof"] = node_dof
        return raw

    sol = solve_tenscomp(base_model, tuple(specs), _trial,
                         max_iter=20, spring_etype=spring_etype)
    raw = dict(sol["result"])
    raw["tenscomp"] = {
        "iterations": int(sol["iterations"]),
        "converged": bool(sol["converged"]),
        "active_elements": [int(x) for x in sorted(sol["active"])],
        "links": [
            {"element_id": int(sp.id), "link_id": meta.get("link_id"),
             "node_i": int(sp.node_i), "node_j": int(sp.node_j),
             "dof": int(sp.dof), "kind": sp.kind, "k": float(sp.k)}
            for sp, meta in zip(specs, metas)
        ],
        "elongation": {str(k): float(v) for k, v in sol["elongation"].items()},
        "history": list(sol["history"]),
    }
    # 统一适配层用最终活动集模型统计单元/自由度，尤其单向弹簧引入
    # 转动 DOF 时与原模型（元数据不生成实体单元）的估算口径一致。
    raw["_effective_model"] = sol["model"]
    return raw


def _find_report_exe() -> Path:
    from fem_eigen_3d import _find_exe_report
    return _find_exe_report()


def solve_shear3d_detail_3d(model: Any, out_dir: Path,
                            dat_name: str) -> dict:
    from fem_eigen_3d import solve_shear3d_detail
    return solve_shear3d_detail(model, out_dir, dat_name)


def _adapt_shear3d_detail(model: Any, raw: dict, res: SolveResult) -> None:
    """剪切参数明细并进统一结果容器。

    三条不许省的口径（明细本身是**过程量**，不是应力/内力）：

    * `shear3d=False` 时内核写 `ERROR=shear3d_disabled`，这是**正常状态**，
      不是失败；如实记 `disabled`，不补零、不猜 κ。
    * φ 只是 Timoshenko 剪切柔度参数，PHIY 配 ASZ、PHIZ 配 ASY（交叉），
      报告图注必须照抄 `shear3d_detail_3d.NOTES`，不能写成"规范 κ"。
    * φ>1 不是错误，是"深梁/短单元，剪切与弯曲同量级"的提示；不擅自放大
      结果，也不静默丢掉这条提示。
    """
    status = raw.get("status") or "no_output"
    if status != "ok":
        res.shear3d = {
            "status": status,
            "source": raw.get("source")
                      or "example_3d_report.exe --shear3d-detail → .shear3d.txt",
            "path": str(raw.get("txt") or ""),
            "raw_error": raw.get("raw_error"),
        }
        if status == "disabled":
            res.meta.setdefault("notes", []).append(
                "剪切参数明细：模型 SHEAR3D=0，内核显式声明未启用剪切变形"
                "（这是正常状态，不是失败）。")
        else:
            res.meta.setdefault("notes", []).append(
                f"剪切参数明细未出表（{status}），不补零。")
        return
    tbl = raw.get("table") or {}
    res.shear3d = {
        "status": "ok",
        "source": raw.get("source"),
        "path": str(raw.get("txt") or ""),
        **tbl,
    }
    res.stats["shear3d_elems"] = int(tbl.get("count") or 0)
    note = (f"剪切参数明细 {tbl.get('count')} 个 BEAM 单元，"
            f"最大 φ={tbl.get('max_phi'):.6g}。")
    if tbl.get("shear_dominated"):
        note += ("φ>1：剪切柔度与弯曲柔度同量级或更大（深梁 / 短单元），"
                 "剪切变形不是可忽略项。")
    res.meta.setdefault("notes", []).append(note)


def _registry() -> dict[str, SolverSpec]:
    """延迟构建：内核模块导入失败不该让整个界面崩掉。"""
    from fem_eigen_3d import fem_eigen_3d_available, solve_3d
    from fem_eigen_cable import cable_solver_available, find_cable_solver, solve_cable_bridge
    from fem_eigen_stage_nl import (
        find_stage_backward_exe, find_stage_nl_exe,
        run_stage_backward, run_stage_nl,
        stage_backward_available, stage_nl_available,
    )

    def _find_grillage() -> Path:
        from fem_eigen_3d import _find_exe
        return _find_exe()

    return {
        "grillage3d": SolverSpec(
            key="grillage3d",
            exe_name="example_3d_grillage.exe",
            available=fem_eigen_3d_available,
            find=_find_grillage,
            run=lambda m, d, n: solve_3d(m, out_dir=d, dat_name=n),
            adapt=_adapt_grillage,
            build_hint="cd D:/AI-work/FEM-Eigen && cmake --build build "
                       "--target example_3d_grillage",
        ),
        "cable_stayed": SolverSpec(
            key="cable_stayed",
            exe_name="cable_solver.exe",
            available=cable_solver_available,
            find=find_cable_solver,
            run=lambda m, d, n: solve_cable_bridge(m, out_dir=d, dat_name=n),
            adapt=_adapt_cable,
            build_hint="cd D:/AI-work/FEM-Eigen && cmake --build build --target cable_solver",
        ),
        # 悬索桥与斜拉桥共用同一个 exe：成桥态的力学内核完全一样（共转列式
        # 非线性 + 索垂度 + 索长反算），差别在**前面多一步找形**。分成两个内核
        # 键不是为了分程序，而是因为后处理、指标、校核、计算书章节结构全不同，
        # 用 kind 分流比在消费方写 if 干净。
        "suspension": SolverSpec(
            key="suspension",
            exe_name="cable_solver.exe",
            available=cable_solver_available,
            find=find_cable_solver,
            run=lambda m, d, n: solve_cable_bridge(m, out_dir=d, dat_name=n),
            adapt=_adapt_suspension,
            build_hint="cd D:/AI-work/FEM-Eigen && cmake --build build --target cable_solver",
        ),
        # 第 5 键：组合体系（斜拉-悬索协作）。与 suspension 共用 cable_solver.exe
        # 与同一套共转列式成桥态内核，差别只在 *CABLE_BRIDGE SYSTEM=COOP 触发的
        # 斜拉索目标力保留 + 四类残差判据 + [COOPERATIVE] 输出段。分成独立键
        # 是为了能力自述、编译提示与 detect_kind 的协作路由有落点。
        "combo": SolverSpec(
            key="combo",
            exe_name="cable_solver.exe",
            available=cable_solver_available,
            find=find_cable_solver,
            run=lambda m, d, n: solve_cable_bridge(m, out_dir=d, dat_name=n),
            adapt=_adapt_suspension,
            build_hint="cd D:/AI-work/FEM-Eigen && cmake --build build --target cable_solver",
        ),
        # 非线性施工阶段：以前靠 ModelDoc.solve() 直接调        # fem_eigen_stage_nl.solve_staged_result() 旁路，注册表里查不到它，
        # capabilities()/require() 也管不到。现在正式登记，链路选择仍由
        # ModelDoc 的 staged + nonlinear_stages 参数决定（模型自述里没有
        # 这个开关，detect_kind 只看 cable_bridge，不能替它判）。
        # result_kind 保持 grillage3d：结果层按这一支做报告/校核/界面缓存，
        # 键拆开只为让能力自述、编译提示、run/adapt 契约统一。
        "stage_nl": SolverSpec(
            key="stage_nl",
            exe_name="example_3d_stage_nl.exe",
            available=stage_nl_available,
            find=find_stage_nl_exe,
            run=lambda m, d, n: run_stage_nl(m, d, n),
            adapt=_adapt_stage_nl,
            build_hint="cd D:/AI-work/FEM-Eigen && cmake --build build "
                       "--target example_3d_stage_nl",
            result_kind="grillage3d",
        ),
        # 施工阶段**倒拆**（无应力状态法，opt-in）：新增独立 exe，正装路径不动。
        # adapt 复用 stage_nl 的适配器，靠返回字典里的 backward 标记决定
        # 「首项是成桥态」。`run` 默认走非线性口径（索承体系必须用非线性：
        # 线性倒拆的索预应力靠 istrn 折算，误差 O(ε0²)）。
        # 与 stage_nl 的区别是结果按阶段号**递减**，报告里必须写明，
        # 否则读者会以为"后期位移变小"是卸载。
        "stage_backward": SolverSpec(
            key="stage_backward",
            exe_name="example_3d_stage_backward.exe",
            available=stage_backward_available,
            find=find_stage_backward_exe,
            run=lambda m, d, n: run_stage_backward(m, d, n),
            adapt=_adapt_stage_nl,
            build_hint="cd D:/AI-work/FEM-Eigen && cmake --build build "
                       "--target example_3d_stage_backward",
            result_kind="grillage3d",
        ),
        # 影响面（`*LANE_SURFACE_3D` + `*INFLUENCE_3D`）：与上面的 live 包络
        # 不是同一件事——那边是单纵列，这里有横向维度。产物是 _surface.csv，
        # 解析在 influence_surface_3d。没有车行道面的模型不会走到这里
        # （detect_kind 不选它），但显式 kind= 时会中文报错，不静默出空表。
        "influence_surface": SolverSpec(
            key="influence_surface",
            exe_name="example_3d_influence_surface.exe",
            available=lambda: _surface_available(),
            find=_find_surface_exe,
            run=lambda m, d, n: solve_influence_surface_3d(m, d, n),
            adapt=_adapt_influence_surface,
            build_hint="cd D:/AI-work/FEM-Eigen && cmake --build build "
                       "--target example_3d_influence_surface",
            result_kind="grillage3d",
        ),
        # 第 7 键：Timoshenko 剪切参数明细（`.shear3d.txt`）。此前只有算例脚本
        # 读它，主求解链看不到——`shear3d=True` 也拿不到「内核用了多少剪切面积、
        # φ 多大」。走 example_3d_report.exe（与 `.curvature.txt` 同一支 exe、
        # 不同开关），产物独立、互不覆盖。`result_kind` 同 grillage3d：它只是
        # 同一套 3D 结果容器的一份过程量明细，不是另一种体系。
        "shear3d_detail": SolverSpec(
            key="shear3d_detail",
            exe_name="example_3d_report.exe",
            available=lambda: _report_available(),
            find=_find_report_exe,
            run=lambda m, d, n: solve_shear3d_detail_3d(m, d, n),
            adapt=_adapt_shear3d_detail,
            build_hint="cd D:/AI-work/FEM-Eigen && cmake --build build "
                       "--target example_3d_report",
            result_kind="grillage3d",
        ),
    }


def solvers() -> dict[str, SolverSpec]:
    try:
        return _registry()
    except Exception:                      # 缺少内核模块/目录不存在
        return {}


def solver_keys() -> list[str]:
    return list(solvers())


def detect_kind(model: Any) -> str:
    """模型 → 内核键。判据与 `ModelSpec3D.to_dat()` 的 CABLE 分叉完全一致。

    悬索桥与斜拉桥都有 `cable_bridge`，唯一的结构性区别是悬索桥声明了体系
    （`system` 非空 = 主缆是一条连续索、线形由找形定）。用体系字段而不是
    "有没有 main_cable"来判，是因为 main_cable 为空时 also 说明不了问题——
    那是一个**该报错**的模型，不该被默默当成斜拉桥去算。
    """
    if getattr(model, "cable_tension_only", False):
        if getattr(model, "stages", None) or getattr(model, "cable_bridge", None):
            raise ValueError(
                "cable_tension_only=True 与施工阶段/非线性成桥（cable_bridge）互斥："
                "请走 cable_stayed 共转列式内核，线性只受拉活动集只用于"
                "无阶段、无垂度 W= / 无应力索长 L0= 的静力模型。")
        return "grillage3d"
    cb = getattr(model, "cable_bridge", None)
    if cb is None:
        return "grillage3d"
    # 组合体系（斜拉-悬索协作）优先：cooperative 是独立标识，与悬索锚固类型
    # system 互不覆盖。只有两者同时给出才算协作，走第 5 键 combo。
    cooperative = bool(getattr(cb, "cooperative", False))
    system = str(getattr(cb, "system", "") or "")
    if cooperative and not system:
        # 阶段 B1-A：协作标记缺悬索体系是矛盾模型——既不能当斜拉桥静默算
        # （丢弃协作意图、结果无意义），也不能当悬索桥（没有主缆体系）。
        # 显式拒绝，让调用方补齐 system 或清掉 cooperative。
        raise ValueError(
            "协作体系模型缺少 cable_bridge.system（悬索锚固/找形体系）："
            "cooperative=True 必须同时给出 system（如 EARTH/SELF），"
            "否则拒绝静默落到单一体系求解。")
    if cooperative:
        return "combo"
    return "suspension" if system else "cable_stayed"


def capabilities() -> dict[str, bool]:
    """内核键 → 是否可用。界面据此决定显示/禁用，不在界面里写死 exe 名。"""
    return {k: bool(s.available()) for k, s in solvers().items()}


def require(kind: str) -> SolverSpec:
    reg = solvers()
    if not reg:
        raise SolverUnavailable(
            "未找到 FEM-Eigen 三维内核模块。请设置环境变量 FEM_EIGEN_DIR 指向内核目录，"
            "并先编译目标：" + "；".join(
                s.build_hint for s in _fallback_hints().values()))
    spec = reg.get(kind)
    if spec is None:
        raise SolverUnavailable(
            f"未知内核键 {kind!r}，已注册的有：{', '.join(reg)}")
    if not spec.available():
        raise SolverUnavailable(
            f"内核 {spec.exe_name} 不可用（{spec.label}）。请先编译：\n"
            f"  {spec.build_hint}")
    return spec


def _fallback_hints() -> dict[str, SolverSpec]:
    """模块都导不进来时，至少把各内核的编译命令说清楚。

    键必须与真注册表一致（`grillage3d` / `cable_stayed` / `suspension` /
    `combo` / `stage_nl` / `stage_backward` / `influence_surface` / `shear3d_detail`）：少一个键，
    用户在那种情况下会看到"未知内核键"而不是"请先编译"，提示就白写了。
    `result_kind` 也要跟着填，否则降级提示里的编译命令对得上、结果口径却对不上。
    """
    def _no() -> bool:
        return False

    def _nofind() -> Path:
        raise FileNotFoundError

    def _norun(m: Any, d: Path, n: str) -> dict:
        raise FileNotFoundError

    def _noad(m: Any, r: dict, s: SolveResult) -> None:
        return None

    return {
        k: SolverSpec(key=k, exe_name=e, available=_no, find=_nofind,
                      run=_norun, adapt=_noad, build_hint=h,
                      result_kind=rk)
        for k, e, h, rk in (
            ("grillage3d", "example_3d_grillage.exe",
             "cd D:/AI-work/FEM-Eigen && cmake --build build --target example_3d_grillage",
             None),
            ("cable_stayed", "cable_solver.exe",
             "cd D:/AI-work/FEM-Eigen && cmake --build build --target cable_solver",
             None),
            # 悬索桥与斜拉桥共用 cable_solver.exe，但同样是独立的一个键：
            # adapt 与出口不同，键合并会让 detect_kind 的分支无处落地。
            ("suspension", "cable_solver.exe",
             "cd D:/AI-work/FEM-Eigen && cmake --build build --target cable_solver",
             None),
            # 协作体系（斜拉-悬索）第 5 键：与悬索共用 cable_solver.exe，
            # 但靠 SYSTEM=COOP 走协作找形，result_kind 仍按悬索图渲染。
            ("combo", "cable_solver.exe",
             "cd D:/AI-work/FEM-Eigen && cmake --build build --target cable_solver",
             None),
            ("stage_nl", "example_3d_stage_nl.exe",
             "cd D:/AI-work/FEM-Eigen && cmake --build build --target example_3d_stage_nl",
             "grillage3d"),
            ("stage_backward", "example_3d_stage_backward.exe",
             "cd D:/AI-work/FEM-Eigen && cmake --build build --target example_3d_stage_backward",
             "grillage3d"),
            # 第 6 键：影响面（*LANE_SURFACE_3D + *INFLUENCE_3D）。独立 exe，
            # 结果仍回 grillage3d 容器（它只是同一套 3D 结果的另一类产物）。
            ("influence_surface", "example_3d_influence_surface.exe",
             "cd D:/AI-work/FEM-Eigen && cmake --build build "
             "--target example_3d_influence_surface",
             "grillage3d"),
            # 第 7 键：Timoshenko 剪切参数明细（.shear3d.txt），走
            # example_3d_report.exe 的 --shear3d-detail。
            ("shear3d_detail", "example_3d_report.exe",
             "cd D:/AI-work/FEM-Eigen && cmake --build build --target example_3d_report",
             "grillage3d"),
        )
    }


# ---------------------------------------------------------------- 唯一入口


def solve(
    model: Any,
    kind: str | None = None,
    out_dir: str | Path = "out/solve3d",
    dat_name: str | None = None,
    diagram_tables: bool = False,
    loss_profile_detail: bool = False,
    concurrent_3d: bool = False,
) -> SolveResult:
    """求解一个 ModelSpec3D，返回统一的 SolveResult。

    用法::

        res = solve(model)                    # 内核由模型自述决定
        res.metrics()                         # 指标卡
        [c for c in res.checks(model) if c.status in ("fail", "warning")]  # 不通过的校核
        res.tables(model)["cable_table"]      # 明细表
    """
    k = kind or detect_kind(model)
    spec = require(k)

    dat_name = dat_name or f"{k}.dat"
    out = Path(out_dir).resolve()
    out.mkdir(parents=True, exist_ok=True)
    tenscomp_model = bool(getattr(model, "mct_tenscomp_links", None))

    try:
        if tenscomp_model:
            if k != "grillage3d":
                raise ValueError(
                    f"Midas ELNK TENS/COMP 活动集目前只支持线性梁格（grillage3d），"
                    f"当前路由为 {k}；索承/非线性体系请另立")
            raw = _run_grillage_tenscomp(model, out, dat_name)
        else:
            raw = spec.run(model, out, dat_name)
    except Exception as exc:
        # 失败也留可追溯清单，避免 UI 只报一句“求解失败”而现场无记录。
        # 写清单本身不得覆盖原始求解异常。
        try:
            try:
                _solver_path = spec.find()
            except Exception:                 # noqa: BLE001
                _solver_path = None
            _error_text = str(exc)
            _failed_options: dict[str, Any] = {
                "diagram_tables": bool(diagram_tables),
            }
            if loss_profile_detail:
                _failed_options["loss_profile_detail"] = True
            _failed = build_run_manifest(
                status="failed", input_path=out / dat_name,
                solver_path=_solver_path,
                fields={
                    "solver_key": k,
                    "failure_stage": "solver_run",
                    "error_type": type(exc).__name__,
                    "error": _error_text[:8000],
                    "error_truncated": len(_error_text) > 8000,
                    "analysis_options": _failed_options,
                },
            )
            write_run_manifest(out, _failed)
        except Exception:                     # noqa: BLE001
            pass
        raise
    dat = Path(raw["dat"]).resolve()
    if not dat.is_file():
        raise RuntimeError(f"内核未写出 .dat：{dat}")

    res = SolveResult(
        # 注册表键与结果 kind 可以不同（stage_nl → grillage3d）：结果层按
        # kind 分流报告/校核/界面缓存，注册表按 key 分流能力与编译提示。
        kind=spec.result_key,
        title=str(getattr(model, "title", "") or ""),
        solver=spec.exe_name,
        dat_text=dat.read_text(encoding="utf-8", errors="replace"),
        dat_path=str(dat),
    )
    _adapt_model = raw.pop("_effective_model", model)
    spec.adapt(_adapt_model, raw, res)
    # 运行键必须锚定真正执行的 exe 二进制，而不是只记 exe 文件名；
    # 放在 spec.adapt 之后（部分适配器会整体重置 res.meta）。
    # 定位失败不伪造哈希，留空由 backend_diagnostics 标"未记录"。
    try:
        _exe_meta = file_meta(spec.find())
    except (OSError, RuntimeError, ImportError, FileNotFoundError):
        _exe_meta = None
    if _exe_meta:
        res.meta["solver_exe_path"] = _exe_meta["path"]
        res.meta["solver_exe_sha256"] = _exe_meta["sha256"]
    _tc = raw.get("tenscomp")
    if isinstance(_tc, dict):
        res.converged = bool(_tc.get("converged", False))
        res.iterations = int(_tc.get("iterations") or 0)
        res.meta["tenscomp_iterations"] = res.iterations
        res.meta["tenscomp_active_elements"] = list(
            _tc.get("active_elements") or [])
        res.meta["tenscomp_links"] = list(_tc.get("links") or [])
        res.meta["tenscomp_history"] = list(_tc.get("history") or [])
        res.stats["tenscomp_links"] = len(_tc.get("links") or [])
        res.stats["tenscomp_active"] = len(
            _tc.get("active_elements") or [])
        res.diagnostics = [
            d for d in res.diagnostics
            if not d.startswith("线性阶段分析：")
        ]
        res.diagnostics.append(
            "Midas ELNK TENS/COMP 单向连接：Python 活动集迭代 "
            f"{res.iterations} 轮收敛（激活 {res.stats['tenscomp_active']}/"
            f"{res.stats['tenscomp_links']}）；每轮由 example_3d_grillage.exe "
            "按当前 SPRING 活动集线性求解，非 Midas 本体逐值对拍。")
    # σl2(x) 沿程分布（opt-in 设计辅助）：只消费已解析的
    # stage_prestress_loss（同批 LF/DSL2D/DSL2PEAK/BRANCH）与模型 L，
    # 不重算损失、不接 σpe/Pe；默认 False 时完全不碰、不写 diagnostics。
    if loss_profile_detail:
        import prestress_loss_profile_3d as _l2prof

        res.prestress_loss_profile = _l2prof.parse_stage_profile(res, model)
        res.diagnostics.append(_l2prof.status_text(res.prestress_loss_profile))
    # 本次求解的不可变血缘：模型文本和求解器二进制一起定位结果版本。
    # 另存清单，不改 SolveResult 数值字段或既有报告哈希。
    try:
        exe_path = spec.find()
        _options: dict[str, Any] = {"diagram_tables": bool(diagram_tables)}
        if loss_profile_detail:
            _options["loss_profile_detail"] = True
        manifest = build_run_manifest(
            status="success", input_path=dat, solver_path=exe_path,
            result_path=res.result_path or None,
            fields={"solver_key": k, "raw_result_path": res.result_path,
                    "analysis_options": _options},
        )
        write_run_manifest(out, manifest)
    except OSError as exc:
        res.meta.setdefault("notes", []).append(
            f"运行血缘清单未写出（{type(exc).__name__}: {exc}）；本次数值结果不受影响")
    # 伴随产物：模型开了 SHEAR3D 时，把「剪切参数明细」顺带跑一次。
    # 为什么要在这里做：`shear3d_detail` 是独立内核键（同一支 exe、不同开关），
    # 光把表渲染好没有意义 —— 没有人产出 `.shear3d.txt`，那张表永远是空的。
    # 只对 `shear3d=True` 的模型多跑一次，默认模型（shear3d=False）命令行与
    # 产物逐字节不变。失败了也不影响主结果，只在 notes 里写明原因。
    if getattr(model, "shear3d", False) and _report_available():
        try:
            _sub = dat.with_name(dat.stem + "_shear3d.dat").name
            _adapt_shear3d_detail(
                model, solve_shear3d_detail_3d(model, out, _sub), res)
        except Exception as e:                     # noqa: BLE001
            res.meta.setdefault("notes", []).append(
                f"剪切参数明细未生成（{type(e).__name__}: {e}）；"
                "主结果不受影响，剪切明细表本次为空")
    # 无应力曲率明细同理：模型里真有单元带 K0Y/K0Z 才跑，产物原文挂到
    # `res.curvature_txt`，报告「成桥态无应力曲率」章与界面共用同一个解析
    # 口径层。没有曲率单元时一次 exe 都不多跑（默认模型逐字节不变）。
    if _has_k0(model) and _report_available():
        try:
            from fem_eigen_3d import solve_curvature_detail

            _sub = dat.with_name(dat.stem + "_curv.dat").name
            _cv = solve_curvature_detail(model, out, _sub)
            if _cv.get("text"):
                res.curvature_txt = _cv["text"]
            else:
                res.meta.setdefault("notes", []).append(
                    f"无应力曲率明细未产出（{_cv.get('status')}）；"
                    "报告不出该章，不补零、不当 κ0=0")
        except Exception as e:                     # noqa: BLE001
            res.meta.setdefault("notes", []).append(
                f"无应力曲率明细未生成（{type(e).__name__}: {e}）；"
                "主结果不受影响")
    # BEAM7 七自由度：主解（grillage3d）只给位移/内力，**φ 与双力矩 B 只有
    # example_3d_report 输出**。模型里真有 BEAM7 单元类型才补跑一次，把
    # 7DOF/B 挂到 `res.beam7`；默认模型（全 BEAM）一次 exe 都不多跑。
    if _has_beam7(model) and _report_available():
        try:
            from beam7_results import solve_beam7 as _solve_b7

            _sub = dat.with_name(dat.stem + "_beam7.dat").name
            _b7 = _solve_b7(model, out, _sub)
            res.beam7 = {
                "status": "ok",
                "n_dof": int(_b7.get("n_dof") or 0),
                "has_bimoment": bool(_b7.get("has_bimoment")),
                "node_dof": dict(_b7.get("node_dof") or {}),
                "element": dict(_b7.get("element") or {}),
                "source": "example_3d_report.exe → .report.txt",
                "path": str(_b7.get("report") or ""),
            }
            res.stats["beam7_elems"] = len(res.beam7["element"])
        except Exception as e:                     # noqa: BLE001
            res.meta.setdefault("notes", []).append(
                f"BEAM7 翘曲结果未取得（{type(e).__name__}: {e}）；"
                "主解不受影响，φ/B 表本次为空，不补零、不当 φ≡0")
    # 车行道面影响面同理：模型声明了 `lane_surface` 才跑（独立 exe，
    # `example_3d_influence_surface.exe`）。不跑它，界面里那张「影响面纵向
    # 控制值」表就永远没有数据来源——表键存在但永不出行，是最难发现的一类
    # "看起来支持"。默认模型（lane_surface=None）不多跑一次 exe。
    if getattr(model, "lane_surface", None) is not None and _surface_available():
        try:
            _sub = dat.with_name(dat.stem + "_surface.dat").name
            _adapt_influence_surface(
                model, solve_influence_surfaces_3d(model, out, _sub), res)
        except Exception as e:                     # noqa: BLE001
            res.meta.setdefault("notes", []).append(
                f"影响面未生成（{type(e).__name__}: {e}）；主结果不受影响，"
                "影响面表本次为空")
    # 实际轴列/轮位扫描：只消费上面已经得到的车行道面结果，不再调用
    # 影响面内核；没有车辆工况时直接 not_requested。
    _adapt_surface_vehicle_cases(model, res)
    # opt-in 动力后处理：只在模型声明了反应谱/时程工况时动，既不改 .dat
    # 也不改静力/模态/屈曲结果。无工况时这一句直接返回，既有算例逐位不变。
    apply_dynamic_cases(model, res)
    if getattr(model, "seismic_equiv", False):
        _dyn_status = str((res.dynamic or {}).get("status") or "not_requested")
        if _dyn_status == "ok":
            res.diagnostics.append(
                "本模型启用 *SEISMIC_EQUIV：模态段已输出 Mφ（Q 行），"
                "并已生成反应谱/时程响应；地震等效静力物理通道与 JTG/T 2231-01 "
                "地震组合需调用 seismic_combination.solve_seismic_combination_3d "
                "得到逐梁端六分量完整状态组合（默认不自动叠加，避免重复计入 G）。")
        else:
            res.diagnostics.append(
                "本模型启用 *SEISMIC_EQUIV，但动力结果状态为 " + _dyn_status
                + "；地震组合未生成，不得将静力结果写成抗震验算通过。")
    # §45 opt-in 板壳静力后处理：只在模型声明 plate_cases 时求解，
    # 不改 .dat、不改梁系/模态/动力结果。无工况时直接返回，逐位不变。
    from plate_shell_3d import apply_plate_cases
    apply_plate_cases(model, res)
    # 阶段 B / P1：默认 GUI 路径产出完整状态并发设计值（N/My/Vz 同加载位置），
    # 供应力与承载力校核消费；默认 False 时严格回归与归档结果逐位不变。
    if concurrent_3d:
        import concurrent_3d as _c3d

        if getattr(model, "cable_bridge", None) is not None \
                and str(res.cable_live_state.get("status") or "") == "ok":
            import cable_concurrent_combo_3d as _cc3d
            from concurrent_3d import _rules_for_q

            basic, sls = _rules_for_q()
            payload = _cc3d.evaluate(
                res.cable_live_state, model,
                girder_ends=res.girder_ends, girder_live=res.girder_live,
                rules=[*basic, *sls])
            res.cable_concurrent_combo = payload
            res.meta["cable_concurrent_combo_status"] = payload["status"]
            detail = payload.get("note") or payload.get("reason") or ""
            res.meta.setdefault("notes", []).append(
                "索承体系并发设计状态：" + payload["status"] + "；" + detail)
        else:
            payload = _c3d.solve_concurrent_3d(model, out)
            res.concurrent_3d = payload
            res.meta["concurrent_3d_status"] = payload["status"]
            res.meta.setdefault("notes", []).append(
                "3D 并发设计状态：" + payload["status"] + "；" + payload["note"])
    if diagram_tables:
        res.diagram = {"status": "ok", "source": dg_tables.SOURCE}
    if not res.stats.get("nodes"):
        res.stats.update({k2: v for k2, v in (model.stats() or {}).items()
                          if k2 not in res.stats})
        res.stats["dofs"] = res.stats.get("dofs") or _dofs(model)
    return res


# ---------------------------------------------------------------- CLI 自检
if __name__ == "__main__":
    import sys

    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))  # 2026-12-28 B3c-2 迁入 bridgestudio/solve/ 后指回仓库根

    print("已注册内核：")
    for k, s in solvers().items():
        print(f"  {k:<14} {s.label:<12} {'可用' if s.available() else '不可用'}"
              f"  ({s.exe_name})")

    if not capabilities().get("grillage3d"):
        print("\n梁格内核不可用，跳过自检")
        raise SystemExit(0)

    from grillage_3d import build_box_grillage_3d

    m = build_box_grillage_3d()
    r = solve(m, out_dir="out/p4_selfcheck", dat_name="grillage.dat")
    print(f"\n[{r.kind_label}] {r.solver}  指纹 {r.fingerprint}")
    for mt in r.metrics(m):
        print(f"  {mt.label}: {mt.value} {mt.unit}  {mt.hint}")
    for c in r.checks(m):
        print(f"  {c.label:>2}  {c.name}: {c.detail}")
    print("  表:", list(r.tables(m)))
