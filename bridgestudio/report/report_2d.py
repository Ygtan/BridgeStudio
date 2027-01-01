"""二维桥梁计算书的 Report 中间结构（旁路，不改 `write_2d_html`）。

2026-11-11 第八次（B2「同源计算书四出口」）：2D 以前只有
`export_html.write_2d_html` 一个自拼 HTML 的出口。本模块把同一份
`Solve2DResult` 装配成 `report_3d.Report`，然后**原样复用** 3D 的四个
写出器（`write_html` / `write_docx` / `write_csv` / `write_pdf`，统一入口
`write_all`）。那些写出器只读 `Report`，零 3D 字段硬编码，因此这里
不另写渲染器、不改 CSS、不改 `BKSEC<i>Z` 书签机制。

口径边界（不许越线）
--------------------
- 只消费 `Solve2DResult` 里已有的字段与 `BridgeSpec`，**不重算力学**、
  不解析内核「单元应力 (Pa)」段、不补 0、不猜参数。
- 数值与 `write_2d_html` 取同一批字段、用同一套换算表达式
  （N / N·m → kN / kN·m 除 1e3，位移 m → mm 乘 1e3，均保留 1 位小数），
  由 `verify_report_2d.py` 逐项对拍；这里不另立第二套口径。
- opt-in 的模态 / 截面应力 / 承载力章按 `status not in (None, "not_requested")`
  出现：手工构造/旧序列化的结果缺该属性（status=None）时不出现空章；
  第十二次新增的承载力章只出 Mu / Vu（需 `RebarSpec2D` 配筋契约），第十六次新增的 ⑨′ 章独立出压弯 / 轴压
  （同一份配筋 + 必填 l0 + 内核活载轴力包络），两章不共用效应源；
  第十三次新增的平面索长闭合章只出 2D 无垂度线性杆的 Lu 命中 T* 过程量
  （需 `BridgeSpec.length_2d` 契约）；第十四次新增的平面索力优化章只出
  2D `[OPT2D]` 的 MINMAXM 过程量（需 `BridgeSpec.opt_2d` 契约：显式索力箱
  + 登记 BEAM 端弯矩），这是独立的 2D 段，不等于 3D `[OPT]→[LENGTH]→
  [NEWTON]` 三层迭代、不是 `J=M·D` 闭式影响矩阵，也不做体系守卫。
  应力章的边界措辞按 `res.capacity` 状态选择，不与承载力章互相矛盾。
- `write_2d_html` 一个字节不改，默认 `.dat` 一个字节不改。
"""

from __future__ import annotations

import datetime as _dt
import json
import math
from pathlib import Path
from typing import Any, Mapping

import capacity_2d
import capacity_axial_2d
import length_2d
import opt_2d
import psc_equiv_2d
import psc_stage_2d
import psc_tendon_2d
import report_3d as R
import vehicle_load_2d
import diagram_tables
from result_3d import Check, Metric

SOURCE = "Solve2DResult + BridgeSpec -> report_3d.Report（四出口同源）"
VEHICLE_TRACER_FIGURE_PREFIX = "vehicle_tracer"
VEHICLE_GROUP_TRACER_FIGURE_PREFIX = "vehicle_group_tracer"

#: 四出口口径与能力边界，写在结论章，不摆成校核结论。
FOUR_EXPORTS_NOTE = (
    "本计算书由同一份 Report 中间结构输出 HTML / DOCX / CSV / PDF "
    "四种格式，数值与二维 HTML 计算书取同一份 Solve2DResult；"
    "PDF 由 HTML 打印并做页码 / 章节书签归档，打印失败显式报错、"
    "绝不生成占位 PDF。"
)
BOUNDARY_NOTE = (
    "2D 报告只列内核已给出的成桥态内力、挠度、施工阶段与车道活载包络、"
    "JTG D60 三种组合，以及 opt-in 的 2D 频率 / 线性屈曲因子与截面应力；"
    "除 opt-in 的 [MODAL2D] 明细段（BASIS=xy，只给 X/Y 两向参与质量与"
    "节点振型）、第十次 opt-in 的 [PRESTRESSLOSS2D] 明细段（2D 非阶段"
    "LOSSREF 束的 σl1~σl6 / σpe）、第十一次 opt-in 的 [NEWTON2D] 明细段"
    "（内层 Newton 逐迭代过程量）外，2D 报告没有振型 / 参与质量 / "
    "结构云图。第十二次新增的 opt-in 承载力章只出 Mu / Vu（正截面抗弯 / "
    "斜截面抗剪，需 RebarSpec2D 配筋契约）；第十六次新增的 opt-in ⑨′ 章"
    "独立出压弯 / 轴压（同端配对活载轴力包络 + 必填 l0），仍标 P；第十三次"
    "新增的 opt-in [LENGTH2D] 章只出 2D 无垂度线性杆的平面索长闭合过程量"
    "（需 BridgeSpec.length_2d 目标索力契约）；第十四次新增的 opt-in "
    "[OPT2D] 章只出 2D 平面索力优化 MINMAXM 过程量（需 BridgeSpec.opt_2d "
    "契约：显式索力箱 TMIN/TMAX + 逐索 T0 + 登记 BEAM 端弯矩），这是独立的 "
    "2D 段，不等于 3D [OPT]→[LENGTH]→[NEWTON] 三层迭代、不是 J=M·D 闭式"
    "影响矩阵，也不做 DECKLOAD / 塔顶平衡 / SYSGUARD 体系守卫；3D [OPT] "
    "三层迭代力学仍未移植、不造占位。缺的字段不补零，"
    "不拿应力利用率冒充承载力利用率。2D 没有出平面自由度，Z 向参与质量"
    "不存在（不是 0）；2D 没有阶段维度，分项损失明细不等于 3D 阶段分项损失；"
    "四出口机制对齐不等于 2D 力学能力与 3D 对齐。"
)
#: 承载力章边界文案的唯一来源是 capacity_2d.py（唯一口径层），不另写一套。
CAPACITY_BOUNDARY_NOTE = capacity_2d.BOUNDARY_NOTE
#: 压弯 / 轴压章边界文案的唯一来源是 capacity_axial_2d.py（第十六次）。
AXIAL_BOUNDARY_NOTE = capacity_axial_2d.BOUNDARY_NOTE
#: 平面索长闭合章边界文案的唯一来源是 length_2d.py（唯一口径层）。
LENGTH_BOUNDARY_NOTE = length_2d.BOUNDARY_NOTE
#: 平面索力优化章边界文案的唯一来源是 opt_2d.py（唯一口径层，第十四次）。
OPT_BOUNDARY_NOTE = opt_2d.BOUNDARY_NOTE
DETAIL_BOUNDARY_NOTE = (
    "本次 opt-in 的 [MODAL2D] 明细段由 2D 内核写出周期 T、X/Y 两向有效"
    "参与质量与节点振型；这是 2D 的 BASIS=xy 口径，没有 3D 的 Z 向参与质量，"
    "也没有结构云图与振型动画。参与质量是模态截断是否足够的判据，"
    "不是规范合格判定。"
)
LOSS_BOUNDARY_NOTE = (
    "本次 opt-in 的 [PRESTRESSLOSS2D] 明细段由 2D 内核写出非阶段 LOSSREF "
    "束的 σl1~σl6、σpe 与 σpe/σcon；字段名与单位同 3D，但 2D 没有阶段"
    "维度，不设 STAGE 占位。σl3 / σl5 / σl6 是后期损失，不进 σpe 与 Pe；"
    "σl2 默认按直线筋；opt-in L2ANTI=1 按附录 G 反摩擦、代表值 x=0（张拉端保守）。"
    "σl6 默认由 εcs / φ 用户直给；opt-in C2D=1 用附录 C 显式表值龄期（表值用户"
    "核对录入、程序不查表不拟合兜底），C_SKIP=1 显式不参与。分项损失是复核明细，"
    "不是规范合格判定，也不是 3D 阶段分项损失。"
)
NEWTON_BOUNDARY_NOTE = (
    "本次 opt-in 的 [NEWTON2D] 明细段由 2D 内核写出方案C 几何非线性 "
    "Newton 的逐迭代过程量；字段名与单位同 3D [NEWTON] 段，但 2D 用直接"
    "求解、没有符号分解重建（不写 REFACT），只有一个容差同时管残差与位移"
    "增量（写 TOL 不拆 TOLF/TOLD），也没有阶段维度（不设阶段占位）。"
    "第十三次起 [LENGTH2D] 平面索长闭合、第十四次起 [OPT2D] 平面索力优化"
    "都已由各自独立的 opt-in 章接入（两段都带 2D 后缀，是 2D 独立力学，"
    "不是 3D [OPT]→[LENGTH]→[NEWTON] 三层迭代的移植）；本明细只覆盖内层 "
    "Newton，不等于 3D 三层迭代过程量已移植；3D 的 [LENGTH] / [OPT] 两层"
    "力学仍不造占位。"
    "过程量只说明数值如何收敛，规范没有 Newton "
    "迭代轮数的合格限值，不是规范意义上的设计合格判定。"
)
NO_LIVE_NOTE = (
    "没有车道活载包络，组合里只有恒载项。这不是完整的正常使用验算。"
)
NO_COMBO_NOTE = (
    "成桥态内力为空，本次不出规范组合表；不补零、不摆空表。"
)
NO_CHECK_NOTE = (
    "本次没有车道活载竖向位移结果，不生成 L/600 校核结论；"
    "CSV 数据包里的校核表只有表头，不补零、不摆空结论。"
)
STAGE_AGE_NOTE = (
    "本表只列施工阶段末龄期。徐变 / 收缩的规范曲线说明见二维 HTML "
    "计算书，本 Report 不重算规范曲线、不另立第二套徐变口径。"
)
LIVE_BEAM_NOTE = (
    "这是车道影响线最不利布载的内力，已含 1+μ。下面的规范组合已经用过"
    "这份包络，不要再加一次。"
)
STAGE_ENV_NOTE = (
    "包络含未成桥的临时构型，例如边跨还是简支时的跨中弯矩。"
    "不能把这份极值与运营期活载相加。"
)
FINAL_BEAM_NOTE = (
    "成桥态 = Σ阶段累计；索力不累加、梁内力累加。N 只有单值且仅含恒载，"
    "与二维 HTML 计算书同源。"
)


# ---------------------------------------------------------------- 表装配


def _final_beam_table(res: Any) -> dict[str, Any] | None:
    """与 write_2d_html 的「成桥态梁端内力」表逐格同式。"""
    rows: list[list[Any]] = []
    for (eid, end), f in sorted((getattr(res, "final_beam", None) or {}).items()):
        rows.append([
            str(eid), str(end),
            f"{f.get('N', 0.0) / 1e3:.1f}",
            f"{f.get('My', 0.0) / 1e3:.1f}",
            f"{f.get('Vz', 0.0) / 1e3:.1f}",
        ])
    if not rows:
        return None
    return {"title": "成桥态梁端内力",
            "headers": ["单元", "端", "N (kN)", "My (kN·m)", "Vz (kN)"],
            "rows": rows, "note": FINAL_BEAM_NOTE}


def _combo_table(res: Any) -> tuple[dict[str, Any] | None, bool]:
    """返回 (控制弯矩表, 是否只有恒载项)。"""
    rows: list[list[Any]] = []
    no_live = False
    for c in res.combinations():
        worst = c.worst("My")
        if worst is None:
            continue
        (eid, end), val = worst
        rows.append([
            str(c.spec.name), str(c.spec.expr),
            f"{eid}·{end}", f"{val / 1e3:.1f}",
        ])
        if not c.has_live:
            no_live = True
    if not rows:
        return None, no_live
    tb: dict[str, Any] = {
        "title": "规范组合（控制弯矩）",
        "headers": ["组合", "表达式", "截面", "My (kN·m)"],
        "rows": rows,
    }
    if no_live:
        tb["note"] = NO_LIVE_NOTE
    return tb, no_live


def _stage_age_table(spec: Any) -> dict[str, Any] | None:
    rows: list[list[Any]] = []
    for s in getattr(spec, "stages", []) or []:
        t = float(getattr(s, "time", 0.0) or 0.0)
        if t > 0.0:
            rows.append([str(s.id), f"{t:g}"])
    if not rows:
        return None
    return {"title": "施工阶段龄期",
            "headers": ["阶段", "末龄期 (天)"],
            "rows": rows, "note": STAGE_AGE_NOTE}


def _stage_envelope_table(res: Any) -> dict[str, Any] | None:
    rows: list[list[Any]] = []
    for eid, f in sorted((getattr(res, "beam", None) or {}).items()):
        rows.append([
            str(eid),
            f"{f.get('Mmin', 0.0) / 1e3:.1f}",
            f"{f.get('Mmax', 0.0) / 1e3:.1f}",
            f"{f.get('Vmin', 0.0) / 1e3:.1f}",
            f"{f.get('Vmax', 0.0) / 1e3:.1f}",
        ])
    if not rows:
        return None
    return {"title": "施工阶段内力包络",
            "headers": ["单元", "My min (kN·m)", "My max (kN·m)",
                        "Vz min (kN)", "Vz max (kN)"],
            "rows": rows, "note": STAGE_ENV_NOTE}


def _live_beam_table(res: Any) -> dict[str, Any] | None:
    rows: list[list[Any]] = []
    live = getattr(res, "live_beam", None) or {}
    for (eid, end), f in sorted(live.items(), key=lambda kv: (kv[0][0], kv[0][1])):
        rows.append([
            str(eid), str(end),
            f"{f.get('NMin', 0.0) / 1e3:.1f}",
            f"{f.get('NMax', 0.0) / 1e3:.1f}",
            f"{f.get('MyMin', 0.0) / 1e3:.1f}",
            f"{f.get('MyMax', 0.0) / 1e3:.1f}",
            f"{f.get('VzMin', 0.0) / 1e3:.1f}",
            f"{f.get('VzMax', 0.0) / 1e3:.1f}",
        ])
    if not rows:
        return None
    return {"title": "车道活载内力包络",
            "headers": ["单元", "端", "N min (kN)", "N max (kN)",
                        "My min (kN·m)", "My max (kN·m)",
                        "Vz min (kN)", "Vz max (kN)"],
            "rows": rows, "note": LIVE_BEAM_NOTE}


def _defl_note(res: Any) -> str:
    defl = res.max_vertical_deflection()
    if defl is None:
        return "本次没有竖向位移结果，不出挠度数值（展示量，不构成规范判定）。"
    return (f"最大竖向位移：节点 {defl[0]}　{defl[1] * 1000:.2f} mm。"
            "这是展示量，不构成规范判定。")


def _live_disp_check(res: Any, spec: Any) -> Check | None:
    """JTG D60 表 4.3.2 的 L/600，口径与二维 HTML 计算书逐字同源。"""
    disp = getattr(res, "live_disp", None) or {}
    if not disp:
        return None
    from solve_2d import _max_vertical_span

    span = _max_vertical_span(spec)
    if span <= 0.0:
        return None
    node, pair = min(disp.items(), key=lambda kv: kv[1][1])
    bare = pair[1]  # 位移包络已不计冲击（冲击只放大内力）
    lim = span / 600.0
    ok = abs(bare) <= lim
    detail = (
        f"节点 {node}，向下最大 {bare * 1000:.2f} mm；"
        f"表 4.3.2 限值 L/600 = {lim * 1000:.1f} mm"
        f"（最大跨径 {span:.0f} m），{'满足' if ok else '超出'}。"
        "与二维 HTML 计算书同一口径，不另立第二套判定。"
    )
    return Check("车道活载竖向位移 L/600", ok, detail,
                 value=abs(bare) * 1000.0, limit=lim * 1000.0,
                 unit="mm", level="warn")


def _metrics(res: Any) -> list[Metric]:
    defl = res.max_vertical_deflection()
    return [
        Metric("成桥态最大竖向位移",
               "—" if defl is None else f"{defl[1] * 1000:.2f}", "mm",
               "—" if defl is None else f"节点 {defl[0]}，dof=2 取绝对值最大（展示量）"),
        Metric("成桥态梁端内力条目",
               f"{len(getattr(res, 'final_beam', None) or {})}", "条",
               "与二维 HTML 计算书同源"),
        Metric("车道冲击系数 1+μ",
               f"{float(getattr(res, 'impact_factor', 1.0)):.3f}", "",
               "只放大内力，不放大位移包络"),
        Metric("结果指纹", str(res.fingerprint), "", "sha1(.dat)[:12]"),
    ]


def _temperature_profile_table(spec: Any) -> dict[str, Any] | None:
    rows_data: list[tuple[str, Any]] = []
    for tp in getattr(spec, "temp_profiles", []) or []:
        rows_data.append(("顶层", tp))
    for st in getattr(spec, "stages", []) or []:
        for tp in getattr(st, "temp_profiles", []) or []:
            rows_data.append((f"阶段 {st.id}", tp))
    if not rows_data:
        return None
    rows = [[loc, str(tp.elements), f"{tp.T1:.6g}", f"{tp.T2:.6g}",
             f"{tp.A:.6g}", f"{tp.B:.6g}", f"{tp.H:.6g}"]
            for loc, tp in rows_data]
    return {
        "title": "规范日照竖向温度梯度（JTG D60-2015 §4.3.12）",
        "headers": ["作用位置", "单元", "T1 (℃)", "T2 (℃)",
                    "程序 A=T2 深度 (m)", "程序 B=归零深度 (m)", "H (m)"],
        "rows": rows,
        "note": ("正温差按规范折线 T1→T2→0；反温差为 T1/T2 同乘 -0.5。"
                 "程序字段 A 是 T2 深度（规范 0.10m），B 才是规范归零深度 A。"
                 "箱形/工形截面由 *TEMP_SECTION 按真实宽度剖面积分；"
                 "该温度效应是独立静力工况，本报告不自动并入规范荷载组合。"),
    }


def _table_num(value: Any) -> float | None:
    if isinstance(value, (int, float)):
        out = float(value)
        return out if math.isfinite(out) else None
    text = str(value).replace(",", "").strip()
    if not text or text in ("—", "-", "None"):
        return None
    try:
        out = float(text)
    except ValueError:
        return None
    return out if math.isfinite(out) else None


def _vehicle_tracer_figure_key(index: int) -> str:
    return (VEHICLE_TRACER_FIGURE_PREFIX if index == 1
            else f"{VEHICLE_TRACER_FIGURE_PREFIX}_{index}")


def figure_vehicle_tracer(env_row: list[Any], rows: list[list[Any]],
                          path: Path) -> Path:
    """2D 移动荷载 Tracer：只读已算表行，车头位置 s 与响应（kN）。"""
    plt = R._plt()
    pts: list[tuple[float, float]] = []
    for row in rows:
        if len(row) < 4:
            continue
        s = _table_num(row[1])
        y = _table_num(row[3])
        if s is not None and y is not None:
            pts.append((s, y))
    fig, ax = plt.subplots(figsize=(7.4, 3.2))
    if len(pts) < 2:
        ax.text(0.5, 0.5, "Tracer 点数不足 2，未绘制曲线", ha="center",
                va="center", transform=ax.transAxes, color="0.35")
        ax.set_axis_off()
        return R._save(fig, Path(path))
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    name = str(env_row[0]) if env_row else ""
    label = str(env_row[1]) if len(env_row) > 1 else ""
    ax.plot(xs, ys, "-", color=R.C_BLUE, lw=1.7,
            label=f"响应（{name} · {label}）")
    p_hi = max(pts, key=lambda p: p[1])
    p_lo = min(pts, key=lambda p: p[1])
    ax.plot([p_hi[0]], [p_hi[1]], "o", color=R.C_RED, ms=6,
            label=f"最大 {p_hi[1]:.3f} kN @ s={p_hi[0]:g} m")
    ax.plot([p_lo[0]], [p_lo[1]], "v", color=R.C_BLUE, ms=6,
            label=f"最小 {p_lo[1]:.3f} kN @ s={p_lo[0]:g} m")
    ax.annotate(f"max={p_hi[1]:.3f} kN", xy=p_hi, xytext=(6, 6),
                textcoords="offset points", fontsize=7.5, color=R.C_RED)
    speed = _table_num(env_row[6]) if len(env_row) > 6 else None
    if speed is not None and speed > 0.0:
        lo, hi = ax.get_xlim()
        ax2 = ax.twiny()
        ax2.set_xlim(lo / speed, hi / speed)
        ax2.set_xlabel(f"时间 t = s / v (s)，v={speed:g} m/s")
        for spine in ("top", "right"):
            ax2.spines[spine].set_visible(False)
    ax.axhline(0.0, color="0.6", lw=0.8)
    ax.set_xlabel("车头纵向位置 s (m)")
    ax.set_ylabel("响应（kN，与 Tracer 表同源）")
    ax.grid(alpha=0.25, lw=0.5)
    ax.legend(frameon=False, fontsize=7.5, loc="best")
    for spine in ("top", "right"):
        ax.spines[spine].set_visible(False)
    fig.tight_layout()
    return R._save(fig, Path(path))


def attach_vehicle_tracer_figures(rep: R.Report, out_dir: str | Path) -> list[str]:
    """从 Report 已生成的车辆两张表派生 Tracer 图，不重算、不改表值。"""
    env = rep.tables.get("vehicle_envelope_table") or {}
    tr = rep.tables.get("vehicle_tracer_table") or {}
    env_rows = list(env.get("rows") or [])
    tr_rows = list(tr.get("rows") or [])
    if not env_rows or not tr_rows:
        return []
    grouped: dict[str, list[list[Any]]] = {}
    for row in tr_rows:
        if row:
            grouped.setdefault(str(row[0]), []).append(row)
    fig_dir = Path(out_dir) / "figures"
    keys: list[str] = []
    for env_row in env_rows:
        if not env_row:
            continue
        name = str(env_row[0])
        rows_i = grouped.get(name) or []
        if len(rows_i) < 2:
            continue
        key = _vehicle_tracer_figure_key(len(keys) + 1)
        label = str(env_row[1]) if len(env_row) > 1 else ""
        direction = str(env_row[2]) if len(env_row) > 2 else ""
        step = env_row[5] if len(env_row) > 5 else ""
        scan_note = str(env_row[11]) if len(env_row) > 11 else ""
        path = figure_vehicle_tracer(env_row, rows_i, fig_dir / f"{key}.png")
        caption = f"移动荷载 Tracer（{label} · {name}）"
        note = (
            f"方向 {direction}，扫描步长 {step} m。"
            + (scan_note + " " if scan_note else "")
            + "折线连接离散扫描位置；2D 仅沿纵向影响线叠加，不含横向接触宽度、"
              "有限元面接触或车桥耦合，不构成承载力/裂缝合格判定。")
        rep.figures[key] = R.Figure(key, caption, path, note=note)
        keys.append(key)
    if keys:
        existing = {b.get("key") for b in rep.blocks if b.get("type") == "figure"}
        add_blocks = [{"type": "figure", "key": k}
                      for k in keys if k not in existing]
        if add_blocks:
            blocks: list[dict[str, Any]] = []
            inserted = False
            i = 0
            while i < len(rep.blocks):
                block = rep.blocks[i]
                blocks.append(block)
                if (not inserted and block.get("type") == "table"
                        and block.get("key") == "vehicle_tracer_table"):
                    pos = i + 1
                    while (pos < len(rep.blocks)
                           and rep.blocks[pos].get("type") == "table"
                           and str(rep.blocks[pos].get("key", "")).startswith("vehicle_")):
                        blocks.append(rep.blocks[pos])
                        pos += 1
                    blocks.extend(add_blocks)
                    inserted = True
                    i = pos
                else:
                    i += 1
            if not inserted:
                blocks.extend(add_blocks)
            rep.blocks[:] = blocks
    return keys


def _vehicle_group_tracer_key(index: int) -> str:
    return (VEHICLE_GROUP_TRACER_FIGURE_PREFIX if index == 1
            else f"{VEHICLE_GROUP_TRACER_FIGURE_PREFIX}_{index}")


def figure_vehicle_group_tracer(
    group_name: str, mode_label: str,
    curves: dict[str, list[tuple[float, float]]],
    max_kN: float | None, min_kN: float | None,
    path: Path, *, speed_mps: float = 0.0,
) -> Path:
    """2D 多车道车辆分组 Tracer：只读表值；独立组不伪造合计曲线。"""
    plt = R._plt()
    fig, ax = plt.subplots(figsize=(7.4, 3.2))
    palette = ("#185FA5", "#A32D2D", "#2E7D32", "#7B4FA0", "#B26A00",
               "#00838F", "#AD1457", "#4E342E")
    usable = {k: v for k, v in curves.items() if len(v) >= 2}
    if not usable:
        ax.text(0.5, 0.5, "分组 Tracer 点数不足 2，未绘制曲线", ha="center",
                va="center", transform=ax.transAxes, color="0.35")
        ax.set_axis_off()
        return R._save(fig, Path(path))
    sync = "同步" in mode_label or "合计" in usable
    if sync:
        total = usable.get("合计")
        if total:
            ax.plot([p[0] for p in total], [p[1] for p in total], "-",
                    color=R.C_BLUE, lw=1.9, label="同 s 合计")
            p_hi = max(total, key=lambda p: p[1])
            p_lo = min(total, key=lambda p: p[1])
            ax.plot([p_hi[0]], [p_hi[1]], "o", color=R.C_RED, ms=6,
                    label=f"合计最大 {p_hi[1]:.3f} kN @ s={p_hi[0]:g} m")
            ax.plot([p_lo[0]], [p_lo[1]], "v", color=R.C_BLUE, ms=6,
                    label=f"合计最小 {p_lo[1]:.3f} kN @ s={p_lo[0]:g} m")
            ax.annotate(f"max={p_hi[1]:.3f} kN", xy=p_hi, xytext=(6, 6),
                        textcoords="offset points", fontsize=7.5,
                        color=R.C_RED)
        ci = 0
        for name, pts in usable.items():
            if name == "合计":
                continue
            color = palette[ci % len(palette)]
            ci += 1
            ax.plot([p[0] for p in pts], [p[1] for p in pts], "--",
                    color=color, lw=1.1, alpha=0.85, label=name)
    else:
        for i, (name, pts) in enumerate(usable.items()):
            color = palette[i % len(palette)]
            ax.plot([p[0] for p in pts], [p[1] for p in pts], "-",
                    color=color, lw=1.5, label=name)
            p_hi = max(pts, key=lambda p: p[1])
            ax.plot([p_hi[0]], [p_hi[1]], "o", color=color, ms=4.5)
        if max_kN is not None:
            ax.axhline(max_kN, color=R.C_RED, ls="--", lw=1.0,
                       label=f"独立叠加 max={max_kN:.3f} kN")
        if min_kN is not None:
            ax.axhline(min_kN, color=R.C_BLUE, ls=":", lw=1.0,
                       label=f"独立叠加 min={min_kN:.3f} kN")
    if speed_mps > 0.0:
        lo, hi = ax.get_xlim()
        ax2 = ax.twiny()
        ax2.set_xlim(lo / speed_mps, hi / speed_mps)
        ax2.set_xlabel(f"时间 t = s / v (s)，v={speed_mps:g} m/s")
        for spine in ("top", "right"):
            ax2.spines[spine].set_visible(False)
    ax.axhline(0.0, color="0.6", lw=0.8)
    ax.set_xlabel("车头纵向位置 s (m)")
    ax.set_ylabel("响应（kN，与分组 Tracer 表同源）")
    ax.grid(alpha=0.25, lw=0.5)
    ax.legend(frameon=False, fontsize=7.2, loc="best")
    for spine in ("top", "right"):
        ax.spines[spine].set_visible(False)
    fig.tight_layout()
    return R._save(fig, Path(path))


def attach_vehicle_group_tracer_figures(
    rep: R.Report, out_dir: str | Path,
) -> list[str]:
    """从分组包络/Tracer 两张表派生 2D 多车道分组曲线，不重算。"""
    tr = rep.tables.get("vehicle_group_tracer_table") or {}
    env = rep.tables.get("vehicle_group_envelope_table") or {}
    tr_rows = list(tr.get("rows") or [])
    if not tr_rows:
        return []
    grouped: dict[str, dict[str, Any]] = {}
    for row in tr_rows:
        if len(row) < 6:
            continue
        gname, curve, mode_label = str(row[0]), str(row[1]), str(row[2])
        s, y = _table_num(row[3]), _table_num(row[5])
        if s is None or y is None:
            continue
        rec = grouped.setdefault(gname, {
            "mode_label": mode_label, "curves": {}, "speed": 0.0,
        })
        rec["curves"].setdefault(curve, []).append((s, y))
        t = _table_num(row[4])
        if curve == "合计" and t is not None and t > 0 and s > 0:
            rec["speed"] = s / t
    env_by_group = {
        str(r[0]): r for r in (env.get("rows") or [])
        if len(r) > 2 and str(r[1]) == "合计"
    }
    fig_dir = Path(out_dir) / "figures"
    keys: list[str] = []
    for gname, rec in grouped.items():
        if not any(len(v) >= 2 for v in rec["curves"].values()):
            continue
        key = _vehicle_group_tracer_key(len(keys) + 1)
        er = env_by_group.get(gname) or []
        max_kN = _table_num(er[5]) if len(er) > 5 else None
        min_kN = _table_num(er[7]) if len(er) > 7 else None
        path = figure_vehicle_group_tracer(
            gname, rec["mode_label"], rec["curves"], max_kN, min_kN,
            fig_dir / f"{key}.png", speed_mps=float(rec["speed"] or 0.0))
        caption = f"多车道车辆分组 Tracer（{gname} · {rec['mode_label']}）"
        sync = "同步" in rec["mode_label"] or "合计" in rec["curves"]
        note = (
            ("各车道共用同一车头 s 的合计曲线与逐车道曲线；" if sync else
             "逐车道 Tracer 与独立纵向叠加 max/min 水平包络，"
             "不伪造同一 s 的合计曲线；")
            + "折线连接离散扫描位置，只反映显式 2D 车道影响线叠加，不乘隐藏"
              "横向分布系数，不含车桥耦合或规范承载力/裂缝合格判定。")
        rep.figures[key] = R.Figure(key, caption, path, note=note)
        keys.append(key)
    if keys:
        existing = {b.get("key") for b in rep.blocks if b.get("type") == "figure"}
        add_blocks = [{"type": "figure", "key": k}
                      for k in keys if k not in existing]
        if add_blocks:
            blocks: list[dict[str, Any]] = []
            inserted = False
            for block in rep.blocks:
                blocks.append(block)
                if (not inserted and block.get("type") == "table"
                        and block.get("key") == "vehicle_group_tracer_table"):
                    blocks.extend(add_blocks)
                    inserted = True
            if not inserted:
                blocks.extend(add_blocks)
            rep.blocks[:] = blocks
    return keys


# ---------------------------------------------------------------- 中间结构


def build_2d_document(res: Any, spec: Any,
                      *, l2_profile: dict[str, Any] | None = None,
                      l2_stage_profile: dict[str, Any] | None = None,
                      parity_report: Any | None = None,
                      control_traces: Any | None = None) -> R.Report:
    """把 2D 求解结果装配成 `report_3d.Report`；四出口只读这一份。

    本函数**不写文件、不改 res / spec、不调内核**。章节完全由 `blocks`
    决定：缺数据的表不给、opt-in 未请求时整章不出现，不摆空表。

    `l2_profile` 是 σl2(x) 沿程分布的 opt-in 字典（由 solve 侧用
    `prestress_loss_profile_2d.parse_profile` 解析后传入）。默认 None →
    整章不出现，既有调用零影响；非 ok 状态只给一句中文状态、不摆空表。
    `l2_stage_profile` 是 2D 阶段沿程分布（`parse_stage_profile_2d`）；两者
    为 None 时各自自动消费 `res.prestress_loss_profile` /
    `res.prestress_stage_loss_profile`，默认 not_requested 时报告无痕。
    `parity_report` 是 2D/3D 平行差异诊断的 opt-in 入参（由
    ``dim_parity.diagnose()`` 或其 ``to_dict()`` 给出）；默认 None 时
    不追加任何块、既有报告逐位不变。
    `control_traces` 是 B-8 控制结果血缘审计包的 opt-in 入参，复用 3D
    报告的同一张表与结论门；默认 None 时若 ``res.meta`` 带
    ``control_trace_bundle_path`` 且指向合法包则自动消费，否则整章不出现。
    """
    title = str(getattr(spec, "title", "")
                or getattr(res, "title", "") or "二维桥梁")
    now = _dt.datetime.now().strftime("%Y-%m-%d %H:%M")
    # B-8 阶段 5：审计包读取提前到 checks 块之前（其后血缘审计章复用）。
    if control_traces is None:
        _ct_path0 = (getattr(res, "meta", None) or {}).get(
            "control_trace_bundle_path")
        if _ct_path0 and Path(_ct_path0).is_file():
            try:
                control_traces = json.loads(
                    Path(_ct_path0).read_text(encoding="utf-8"))
            except (OSError, UnicodeError, json.JSONDecodeError):
                control_traces = None
    _ct_parsed = R._control_trace_table(control_traces)
    _ct_early = control_traces if _ct_parsed is not None else None
    tabs: dict[str, dict[str, Any]] = {}
    blocks: list[dict[str, Any]] = []

    def add(key: str, tb: dict[str, Any] | None) -> None:
        if not tb:
            return
        tabs[key] = tb
        blocks.append({"type": "table", "key": key})

    # ① 结论与说明：指标卡、校核清单、四出口与能力边界
    blocks.append({"type": "h1", "text": "结论与说明"})
    blocks.append({"type": "metrics", "items": _metrics(res)})
    chk = _live_disp_check(res, spec)
    # B-8 阶段 6：2D PSC 闭环判定条目进工程校核章。闭环 not_applicable
    # （模型无预应力）时整段不出现，既有归档逐位不变；not_verified 条目
    # level=info（如实「没做」，不计通过），ok 条目判定级（error）。
    cl2d_state = getattr(res, "psc_closed_loop", None) or {}
    psc_checks: list[Check] = []
    if cl2d_state.get("status") not in (None, "not_applicable"):
        from bridgestudio.result.result_trace import (
            CHECK_TRACE_FAMILIES as _CTF2D)
        for c in cl2d_state.get("checks") or []:
            if not isinstance(c, Mapping):
                continue
            name = str(c.get("name") or "")
            ok = c.get("status") == "ok"
            verified = ok or c.get("status") == "partial"
            psc_checks.append(Check(
                name, ok,
                f"{c.get('detail', '')}（{c.get('basis', '')}）",
                level="error" if verified else "info",
                trace_family=_CTF2D.get(name, ())))
    # B-8 阶段 7：裂缝宽度验算（opt-in）判定条目进校核章。refused /
    # not_requested / not_applicable 不进；ok / fail 为判定级。
    cw_state = getattr(res, "crack_width", None) or {}
    if cw_state.get("rows") and isinstance(cw_state.get("checks"), list):
        from bridgestudio.result.result_trace import (
            CHECK_TRACE_FAMILIES as _CTF2D)
        for c in cw_state["checks"]:
            if not isinstance(c, Mapping):
                continue
            name = str(c.get("name") or "")
            psc_checks.append(Check(
                name, c.get("status") == "ok",
                f"{c.get('detail', '')}（{c.get('basis', '')}）",
                level="error",
                trace_family=_CTF2D.get(name, ())))
    # B-8 阶段 10：正截面抗裂（opt-in）判定条目进校核章。refused /
    # not_requested / not_applicable 不进；ok / fail 为判定级。
    cr_state = getattr(res, "crack_resistance", None) or {}
    if cr_state.get("rows") and isinstance(cr_state.get("checks"), list):
        from bridgestudio.result.result_trace import (
            CHECK_TRACE_FAMILIES as _CTF2D)
        for c in cr_state["checks"]:
            if not isinstance(c, Mapping):
                continue
            name = str(c.get("name") or "")
            psc_checks.append(Check(
                name, c.get("status") == "ok",
                f"{c.get('detail', '')}（{c.get('basis', '')}）",
                level="error",
                trace_family=_CTF2D.get(name, ())))
    # B-8 阶段 11：斜截面抗裂（opt-in）判定条目进校核章。refused /
    # not_requested / not_applicable 不进；ok / fail 为判定级。
    sc_state = getattr(res, "shear_crack", None) or {}
    if sc_state.get("rows") and isinstance(sc_state.get("checks"), list):
        from bridgestudio.result.result_trace import (
            CHECK_TRACE_FAMILIES as _CTF2D)
        for c in sc_state["checks"]:
            if not isinstance(c, Mapping):
                continue
            name = str(c.get("name") or "")
            psc_checks.append(Check(
                name, c.get("status") == "ok",
                f"{c.get('detail', '')}（{c.get('basis', '')}）",
                level="error",
                trace_family=_CTF2D.get(name, ())))
    # B-8 阶段 9：疲劳通道（opt-in）判定条目进校核章。只收已判定条目
    # （显式许用应力幅对照 / Miner 累积损伤）；stress_range_only（无判据）
    # 与 refused / not_requested 不进。条目说明自带「使用方显式限值 /
    # 显式 S-N 曲线」口径，F 仍列未验清单、不构成规范验算通过。
    ftg_state = getattr(res, "fatigue", None) or {}
    if (ftg_state.get("status") in ("ok", "fail")
            and isinstance(ftg_state.get("checks"), list)):
        from bridgestudio.result.result_trace import (
            families_for_check as _fam2d)
        for c in ftg_state["checks"]:
            if not isinstance(c, Mapping):
                continue
            name = str(c.get("name") or "")
            item_f = Check(
                name, c.get("status") == "ok",
                f"{c.get('detail', '')}（{c.get('basis', '')}）",
                level="error")
            item_f.trace_family = _fam2d(item_f)
            psc_checks.append(item_f)
    items2d: list[Check] = ([chk] if chk is not None else []) + psc_checks
    if not items2d:
        blocks.append({"type": "note", "text": NO_CHECK_NOTE})
    elif _ct_early is not None:
        # B-8 阶段 5：2D 校核条目与血缘审计包逐条绑定（与 3D 报告同构）；
        # 无审计包时与旧版完全一致（零污染）。
        from bridgestudio.result.result_trace import (
            bind_check_traces, trace_audit_summary)
        _audit2d = bind_check_traces(
            items2d, _ct_early.get("traces") or [])
        blocks.append({"type": "checks", "items": items2d,
                       "trace_audit": _audit2d})
        blocks.append({"type": "note", "text": trace_audit_summary(_audit2d)})
    else:
        blocks.append({"type": "checks", "items": items2d})
    blocks.append({"type": "bullets",
                   "items": [FOUR_EXPORTS_NOTE, BOUNDARY_NOTE]})

    # ② 成桥态内力与挠度
    blocks.append({"type": "h1", "text": "成桥态内力与挠度"})
    add("final_beam_table", _final_beam_table(res))
    blocks.append({"type": "note", "text": _defl_note(res)})

    # ②b SFD/BMD 统一明细表（opt-in；无请求时整章不出现）
    dg = getattr(res, "diagram", None) or {}
    if dg.get("status") == "ok":
        dgt = diagram_tables.tables_2d(res, spec, include_live=True)
        if dgt:
            blocks.append({"type": "h1", "text": "剪力图 / 弯矩图明细表（SFD/BMD）"})
            for key in ("sfd_table", "bmd_table", "live_sfd_table",
                        "live_bmd_table"):
                add(key, dgt.get(key))
            blocks.append({"type": "note", "text": diagram_tables.SCOPE_NOTE})

    # ③ 施工阶段与车道活载（三张表都没有就不出这一章）
    age = _stage_age_table(spec)
    env = _stage_envelope_table(res)
    live = _live_beam_table(res)
    if age or env or live:
        blocks.append({"type": "h1", "text": "施工阶段与车道活载"})
        add("stage_age_table", age)
        add("stage_envelope_table", env)
        add("live_beam_table", live)

    # ③a 规范日照温度梯度（仅显式设置时出章，默认零污染）
    tprof = _temperature_profile_table(spec)
    if tprof:
        blocks.append({"type": "h1", "text": "日照温度梯度"})
        tabs["temperature_profile_table"] = tprof
        blocks.append({"type": "table", "key": "temperature_profile_table"})
        blocks.append({"type": "note", "text": tprof["note"]})

    # ③b 车辆列阵 / 移动荷载 Tracer（opt-in；无工况时整章不出现）
    vt = res.moving_load_tables() if hasattr(res, "moving_load_tables") else {}
    if vt:
        blocks.append({"type": "h1", "text": "车辆列阵与移动荷载 Tracer"})
        for key, tb in vt.items():
            add(key, tb)
        blocks.append({"type": "note",
                       "text": vehicle_load_2d.SCOPE_NOTE})

    # ④ 规范组合
    combo, no_live = _combo_table(res)
    blocks.append({"type": "h1", "text": "规范组合（控制弯矩）"})
    if combo:
        add("combo_table", combo)
    else:
        blocks.append({"type": "note", "text": NO_COMBO_NOTE})
    if no_live and not combo:
        blocks.append({"type": "note", "text": NO_LIVE_NOTE})

    # ⑤ 2D 自振 / 线性屈曲（opt-in，判据与 write_2d_html 一致）
    m = getattr(res, "modal", None) or {}
    if m.get("status") not in (None, "not_requested"):
        blocks.append({"type": "h1", "text": "2D 自振特性与线性屈曲"})
        mt = res.modal_tables() if hasattr(res, "modal_tables") else {}
        for key in ("modal_table", "buckling_table",
                    "modal_detail_table", "modal_shape_table"):
            add(key, mt.get(key))
        if not mt or "buckling_table" not in mt:
            from modal_2d import status_text

            blocks.append({"type": "note", "text": str(status_text(m))})
        if "modal_detail_table" in mt:
            blocks.append({"type": "note", "text": DETAIL_BOUNDARY_NOTE})
        elif (m.get("detail") or {}).get("status") not in (None, "not_requested"):
            from modal_2d import detail_status_text

            blocks.append({"type": "note",
                           "text": str(detail_status_text(m.get("detail")))})
        cons = m.get("consistency") or {}
        if cons.get("note"):
            blocks.append({"type": "note", "text": str(cons["note"])})

    # ⑥ 2D 截面应力验算（opt-in）：承载力 Mu/Vu 由 ⑨ 的独立 opt-in 章出表；
    #    本应力章按 res.capacity 状态写明边界，不拿应力利用率冒充。
    s = getattr(res, "strength", None) or {}
    if s.get("status") not in (None, "not_requested"):
        blocks.append({"type": "h1", "text": "2D 截面应力验算"})
        st = res.strength_tables() if hasattr(res, "strength_tables") else {}
        for key, tb in st.items():
            add(key, tb)
        if not st:
            from strength_2d import status_text as strength_status_text

            blocks.append({"type": "note",
                           "text": str(strength_status_text(s))})
        from strength_2d import capacity_note_for

        blocks.append({"type": "note",
                       "text": str(capacity_note_for(
                           getattr(res, "capacity", None)))})

    # ⑦ 2D 分项预应力损失明细（第十次 opt-in）：2D 非阶段束，
    #    不冒充 3D 的阶段分项损失口径。
    pl = getattr(res, "prestress_loss", None) or {}
    if pl.get("status") not in (None, "not_requested"):
        blocks.append({"type": "h1", "text": "2D 分项预应力损失明细"})
        pt = (res.prestress_loss_tables()
              if hasattr(res, "prestress_loss_tables") else {})
        for key, tb in pt.items():
            add(key, tb)
        # 2D 控制点束线几何与 *PRESTRESS_LOSS 表内 THETA/X/L 只读核对；
        # 没有显式控制点束线时不出表，不近似反推 E1/E2/F 快捷束。
        try:
            from tendon_profile import geometry_table_2d

            gt2 = geometry_table_2d(
                getattr(spec, "prestresses", None) or [],
                getattr(spec, "prestress_losses", None))
        except Exception:                              # noqa: BLE001
            gt2 = {}
        if gt2:
            add("prestress_loss_geometry_table", gt2)
        peq = getattr(res, "prestress_equiv_psc", None) or {}
        pet = (res.prestress_equiv_psc_tables()
               if hasattr(res, "prestress_equiv_psc_tables") else {})
        for key, tb in pet.items():
            add(key, tb)
        if pet:
            blocks.append({"type": "note",
                           "text": psc_equiv_2d.BOUNDARY_NOTE})
        if not pt:
            from prestress_loss_2d import status_text as loss_status_text

            blocks.append({"type": "note",
                           "text": str(loss_status_text(pl))})
        blocks.append({"type": "note", "text": LOSS_BOUNDARY_NOTE})

    # ⑦-0 2D 线性静力 TENDON 协同筋力：只在内核实际生成自动筋单元且解出
    # 结果时出现；与 EQUIV 等效荷载/分项损失段互不冒充，默认模型无痕。
    td = getattr(res, "tendon", None) or {}
    if td.get("status") not in (None, "not_requested"):
        blocks.append({"type": "h1",
                       "text": "2D 预应力筋—混凝土协同（METHOD=TENDON 静力）"})
        tt = res.tendon_tables() if hasattr(res, "tendon_tables") else {}
        if tt:
            add("psc_tendon_table", tt.get("psc_tendon_table"))
            if tt.get("tendon_psc_table"):
                add("tendon_psc_table", tt.get("tendon_psc_table"))
        else:
            blocks.append({"type": "note", "text": str(td.get("note") or "未产出筋力")})
        tpsc = getattr(res, "tendon_psc", None) or {}
        if tpsc.get("status") not in (None, "not_requested", "ok"):
            blocks.append({"type": "note",
                           "text": str(psc_tendon_2d.psc_status_text(tpsc))})
        if tt.get("tendon_psc_table"):
            blocks.append({"type": "note",
                           "text": psc_tendon_2d.PSC_BOUNDARY_NOTE})
        blocks.append({"type": "note", "text": psc_tendon_2d.BOUNDARY_NOTE})

    # ⑦a σl2(x) 沿程分布（阶段 C opt-in）：设计辅助表，不接 σpe/Pe。
    #     默认不传 l2_profile → 整章不出现；非 ok 只给中文状态。
    if l2_profile is None:
        _res_prof = getattr(res, "prestress_loss_profile", None)
        _stage_prof = getattr(res, "prestress_stage_loss_profile", None) or {}
        if (_res_prof
                and _res_prof.get("status") not in (None, "profile_not_requested")
                and not (_res_prof.get("status") == "profile_no_section"
                         and _stage_prof.get("status") == "profile_ok")):
            l2_profile = _res_prof
    if l2_profile is not None:
        from prestress_loss_profile_2d import (
            profile_table, status_text as profile_status_text)

        blocks.append({"type": "h1", "text": "σl2(x) 沿程分布（附录 G，设计辅助）"})
        pt2 = profile_table(l2_profile)
        if pt2:
            add("l2_profile_table", pt2)
        else:
            blocks.append({"type": "note",
                           "text": str(profile_status_text(l2_profile))})

    # ⑦a′ 2D 阶段 σl2(x) 沿程分布：与全局沿程分章，只读阶段同批中间量。
    if l2_stage_profile is None:
        _res_sprof = getattr(res, "prestress_stage_loss_profile", None)
        _global_prof = getattr(res, "prestress_loss_profile", None) or {}
        if (_res_sprof
                and _res_sprof.get("status") not in (None, "profile_not_requested")
                and not (_res_sprof.get("status") == "profile_no_section"
                         and _global_prof.get("status") == "profile_ok")):
            l2_stage_profile = _res_sprof
    if l2_stage_profile is not None:
        from prestress_loss_profile_2d import (
            stage_profile_table, status_text as stage_profile_status_text)

        blocks.append({"type": "h1",
                       "text": "2D 阶段 σl2(x) 沿程分布（附录 G，设计辅助）"})
        stp2 = stage_profile_table(l2_stage_profile)
        if stp2:
            add("l2_stage_profile_table", stp2)
        else:
            blocks.append({"type": "note",
                           "text": str(stage_profile_status_text(l2_stage_profile))})

    # ⑦b 2D 阶段分项预应力损失明细（第二十五次 opt-in）：独立阶段入口，
    #     与非阶段 ⑦ 不同文件 / 不同 BASIS，两章互不冒充、互不混行。
    psl = getattr(res, "prestress_stage_loss", None) or {}
    if psl.get("status") not in ("stage_not_requested", None):
        blocks.append({"type": "h1", "text": "2D 阶段分项预应力损失明细"})
        pst = (res.prestress_stage_loss_tables()
               if hasattr(res, "prestress_stage_loss_tables") else {})
        for key, tb in pst.items():
            add(key, tb)
        if not pst:
            from prestress_loss_2d import stage_status_text as psl_status

            blocks.append({"type": "note", "text": str(psl_status(psl))})
        blocks.append({"type": "note",
                       "text": "阶段明细由内核 BASIS=2d_stage 段只读解析；"
                               "σl2/σl6 选项经同一张 *PRESTRESS_LOSS 表映射。"
                               "本项已按第二十七次口径（平面内完整）计入 B4 的 "
                               "2D=Y；Y 不冒充三向空间量。"})

    # ⑦c 2D 阶段有效预加力（第二十七次 opt-in）：补的是 3D
    #     `stage prestress force` 段在 2D 侧缺失的输出能力，
    #     与 ⑦b 不同文件（.stage.force.txt）、不同段名，两章可同时出现。
    psf = getattr(res, "prestress_stage_force", None) or {}
    if psf.get("status") not in ("force_not_requested", None):
        blocks.append({"type": "h1", "text": "2D 阶段有效预加力明细"})
        pft = (res.prestress_stage_force_tables()
               if hasattr(res, "prestress_stage_force_tables") else {})
        for key, tb in pft.items():
            add(key, tb)
        if not pft:
            from prestress_loss_2d import force_status_text as psf_status

            blocks.append({"type": "note", "text": str(psf_status(psf))})
        blocks.append({"type": "note",
                       "text": "有效预加力 Pe=P·loss 是内核同一次计算的过程量，"
                               "本段只读解析、不重算、不由位移反推预应力；"
                               "只给 LOSS= 的束未登记控制应力，σcon 记 0 而不反造。"
                               "组织键 (阶段号, 束号) 与 3D stage prestress force "
                               "段一致，2D 的 PE= 即 3D 的 Pe=。"})

    # ⑦c′ 阶段束生命周期审计（模型输入，非求解结果）：仅显式配置
    # PRESTRESS_OFF/ON 时出现，让放张/重新激活历史与最终状态可追溯。
    _plife = (res.prestress_lifecycle_tables()
              if hasattr(res, "prestress_lifecycle_tables") else {})
    if _plife:
        blocks.append({"type": "h1", "text": "2D 阶段预应力生命周期审计"})
        for key, tb in _plife.items():
            add(key, tb)
            blocks.append({"type": "note", "text": str(tb.get("note") or "")})

    # ⑦d 2D 阶段 PSC 应力/伸长量信息表（第三十三次 opt-in）：只消费同批
    #     stage force 的 Pe 与模型阶段束 Ap/Ep/fpk，不反算、不作规范判定。
    psp = getattr(res, "prestress_stage_psc", None) or {}
    if psp.get("status") not in ("not_requested", None):
        blocks.append({"type": "h1",
                       "text": "2D 阶段 PSC 应力/伸长量信息表（信息性）"})
        ptab = (res.prestress_stage_psc_tables()
                if hasattr(res, "prestress_stage_psc_tables") else {})
        for key, tb in ptab.items():
            add(key, tb)
        if not ptab:
            blocks.append({"type": "note",
                           "text": str(psc_stage_2d.status_text(psp))})
        blocks.append({"type": "note", "text": psc_stage_2d.BOUNDARY_NOTE})

    # ⑦e STAGEEVOL=1 逐阶段演化状态（自动随模型演化开关生成）：报每个已张拉
    #     束在当前阶段的 t0/t、有效比、Pe、σpe/σl6；只读内核状态历史。
    psst = getattr(res, "prestress_stage_state", None) or {}
    if psst.get("status") not in ("state_not_requested", None):
        blocks.append({"type": "h1", "text": "2D 阶段预应力龄期演化状态"})
        sst = (res.prestress_stage_state_tables()
               if hasattr(res, "prestress_stage_state_tables") else {})
        for key, tb in sst.items():
            add(key, tb)
        if not sst:
            from prestress_stage_state import status_text as state_status

            blocks.append({"type": "note", "text": str(state_status(psst))})
        blocks.append({"type": "note",
                       "text": "演化状态表只消费内核 STAGEEVOL=1 同一次阶段求解"
                               "写出的当前 Pe/σpe/σl6，不重新求解；行首 T<t0阶段> "
                               "P<束号> 是跨阶段稳定束键，不是重复张拉记录。"})

    pssp = getattr(res, "prestress_stage_state_psc", None) or {}
    if pssp.get("status") not in ("not_requested", None):
        blocks.append({"type": "h1",
                       "text": "2D 阶段 PSC 应力/伸长量信息表（STAGEEVOL 最终状态）"})
        pst = (res.prestress_stage_state_psc_tables()
               if hasattr(res, "prestress_stage_state_psc_tables") else {})
        for key, tb in pst.items():
            add(key, tb)
        if not pst:
            from psc_stage_2d import state_status_text as state_psc_status

            blocks.append({"type": "note", "text": str(state_psc_status(pssp))})
        from psc_stage_2d import STATE_BOUNDARY_NOTE as _STATE_PSC_NOTE

        blocks.append({"type": "note", "text": _STATE_PSC_NOTE})

    # ⑧ 2D 内层 Newton 逐迭代过程量（第十一次 opt-in）：只覆盖内层 Newton，
    #    3D 的 [LENGTH] / [OPT] 两层力学（三层迭代）仍没有移植、不造占位、
    #    不冒充 3D 三层迭代；2D 的 [LENGTH2D] / [OPT2D] 是各自独立的
    #    opt-in 章（第十三次 / 第十四次），不在本明细里。
    nt = getattr(res, "newton", None) or {}
    if nt.get("status") not in (None, "not_requested"):
        blocks.append({"type": "h1", "text": "2D 内层 Newton 逐迭代过程量"})
        nts = res.newton_tables() if hasattr(res, "newton_tables") else {}
        for key, tb in nts.items():
            add(key, tb)
        if not nts:
            from newton_2d import status_text as newton_status_text

            blocks.append({"type": "note",
                           "text": str(newton_status_text(nt))})
        blocks.append({"type": "note", "text": NEWTON_BOUNDARY_NOTE})

    # ⑨ 2D 正截面抗弯 / 斜截面抗剪承载力（第十二次 opt-in，纯 BS 侧）：
    #    只走 flex 链；缺 RebarSpec2D 配筋时整章拒绝，不摆空表、不补零。
    #    三张表由 capacity_2d.tables 唯一给出，CSV 数据包自动收表。
    cap = getattr(res, "capacity", None) or {}
    if cap.get("status") not in (None, "not_requested"):
        blocks.append({"type": "h1",
                       "text": "2D 正截面抗弯 / 斜截面抗剪承载力"})
        ct = res.capacity_tables() if hasattr(res, "capacity_tables") else {}
        for key, tb in ct.items():
            add(key, tb)
        if not ct:
            blocks.append({"type": "note",
                           "text": str(capacity_2d.status_text(cap))})
        blocks.append({"type": "note", "text": CAPACITY_BOUNDARY_NOTE})

    # ⑨′ 2D 压弯 / 轴压（第十六次 opt-in，纯 BS 侧独立口径层）：
    #    只走 eccentric / axial 两条链，效应直接取 final_beam + live_beam
    #    的 NMin/NMax 同端配对；缺 l0 / 缺活载轴力包络整章拒绝，不摆空表。
    #    编号用 ⑨′，不重排后续章号。
    ax = getattr(res, "axial_capacity", None) or {}
    if ax.get("status") not in (None, "not_requested"):
        blocks.append({"type": "h1",
                       "text": "2D 偏心受压（压弯）/ 轴心受压承载力"})
        at = (res.axial_capacity_tables()
              if hasattr(res, "axial_capacity_tables") else {})
        for key, tb in at.items():
            add(key, tb)
        if not at:
            blocks.append({"type": "note",
                           "text": str(capacity_axial_2d.status_text(ax))})
        blocks.append({"type": "note", "text": AXIAL_BOUNDARY_NOTE})

    # ⑩ 2D 平面索长闭合 [LENGTH2D]（第十三次 opt-in，FE 内核新造力学）：
    #    只走「无垂度线性杆 Lu 命中 T*」一层；无契约 / 内核 ERROR / 解析
    #    拒绝时整章只出中文说明，不摆空表、不补零。3D [OPT] 三层迭代力学
    #    仍不造占位；2D 平面索力优化由第十四次独立的 [OPT2D] 章（⑪）负责。
    #    三张表由 length_2d.tables 唯一给出，CSV 数据包自动收表。
    lg = getattr(res, "length", None) or {}
    if lg.get("status") not in (None, "not_requested"):
        blocks.append({"type": "h1",
                       "text": "2D 平面索长闭合（无应力下料长度）"})
        lt = res.length_tables() if hasattr(res, "length_tables") else {}
        for key, tb in lt.items():
            add(key, tb)
        if not lt:
            blocks.append({"type": "note",
                           "text": str(length_2d.status_text(lg))})
        blocks.append({"type": "note", "text": LENGTH_BOUNDARY_NOTE})

    # ⑪ 2D 平面索力优化 [OPT2D]（第十四次 opt-in，FE 内核新造力学）：
    #    只走「显式索力箱 + 登记梁端 min max|M|」一层；无契约 / 内核 ERROR /
    #    解析拒绝时整章只出中文说明，不摆空表、不补零。不等于 3D
    #    [OPT]→[LENGTH]→[NEWTON] 三层迭代、不是 J=M·D 闭式影响矩阵。
    #    四张表由 opt_2d.tables 唯一给出，CSV 数据包自动收表。
    op = getattr(res, "opt", None) or {}
    if op.get("status") not in (None, "not_requested"):
        blocks.append({"type": "h1",
                       "text": "2D 平面索力优化（MINMAXM · 过程量）"})
        ot = res.opt_tables() if hasattr(res, "opt_tables") else {}
        for key, tb in ot.items():
            add(key, tb)
        if not ot:
            blocks.append({"type": "note",
                           "text": str(opt_2d.status_text(op))})
        blocks.append({"type": "note", "text": OPT_BOUNDARY_NOTE})

    # ⑪′ 疲劳荷载应力幅与累积损伤（opt-in）：默认 not_requested 整章不出现，
    #     与 HTML 疲劳章同源同表；refused / stress_range_only 也出章但如实写
    #     状态与未验项，不摆空表、不把「没判据」写成合格。
    fg = getattr(res, "fatigue", None) or {}
    if fg.get("status") not in (None, "not_requested"):
        import fatigue_d60 as _fatigue_d60

        blocks.append({"type": "h1",
                       "text": "疲劳荷载应力幅与累积损伤（JTG D60 §4.3.7）"})
        blocks.append({"type": "note",
                       "text": str(_fatigue_d60.status_text(fg))})
        ft = fg.get("tables") or {}
        for key, tb in ft.items():
            add(key, tb)
        for u in fg.get("unverified") or []:
            if isinstance(u, Mapping):
                blocks.append({
                    "type": "note",
                    "text": f"未验项：{u.get('name', '')}（{u.get('reason', '')}）",
                })

    # ⑪″ 正截面抗裂（opt-in）：默认 not_requested 整章不出现，与 HTML 同源。
    cr = getattr(res, "crack_resistance", None) or {}
    if cr.get("status") not in (None, "not_requested"):
        import crack_resistance_3362 as _crack_res

        blocks.append({"type": "h1",
                       "text": "正截面抗裂验算（JTG 3362 §6.3.1）"})
        blocks.append({"type": "note",
                       "text": str(_crack_res.status_text(cr))})
        for key, tb in (cr.get("tables") or {}).items():
            add(key, tb)
        for u in cr.get("unverified") or []:
            if isinstance(u, Mapping):
                blocks.append({
                    "type": "note",
                    "text": f"未验项：{u.get('name', '')}（{u.get('reason', '')}）",
                })

    # ⑪‴ 斜截面抗裂（opt-in）：默认 not_requested 整章不出现，与 HTML 同源。
    sc = getattr(res, "shear_crack", None) or {}
    if sc.get("status") not in (None, "not_requested"):
        import shear_crack_3362 as _shear_crack

        blocks.append({"type": "h1",
                       "text": ("斜截面抗裂验算（JTG 3362 §6.3.1 第 2 款 / "
                                "§6.3.3）")})
        blocks.append({"type": "note",
                       "text": str(_shear_crack.status_text(sc))})
        for key, tb in (sc.get("tables") or {}).items():
            add(key, tb)
        for u in sc.get("unverified") or []:
            if isinstance(u, Mapping):
                blocks.append({
                    "type": "note",
                    "text": f"未验项：{u.get('name', '')}（{u.get('reason', '')}）",
                })

    # ⑫ 诊断与能力边界
    blocks.append({"type": "h1", "text": "诊断与能力边界"})
    diags = [str(d) for d in (getattr(res, "diagnostics", None) or [])]
    if diags:
        blocks.append({"type": "bullets", "items": diags})
    else:
        blocks.append({"type": "note", "text": "本次求解内核未给出诊断信息。"})
    blocks.append({"type": "note", "text": NO_CHECK_NOTE if chk is None
                   else "L/600 只用于车道活载竖向位移，过程量不构成规范判定。"})

    _ct_table = _ct_parsed
    if _ct_table is not None:
        tabs["control_trace_table"] = _ct_table[0]
        blocks.append({"type": "h1", "text": "控制结果血缘审计"})
        blocks.append({"type": "table", "key": "control_trace_table"})
        blocks.append({"type": "note", "text": _ct_table[1]})

    meta = [
        ("桥型", title),
        ("维度", "二维（2D）"),
        ("求解器", str(getattr(res, "solver", "") or "FEM-Eigen")),
        ("结果指纹", str(res.fingerprint)),
        ("计算书", "Report 中间结构 → HTML / DOCX / CSV / PDF"),
        ("生成时间", now),
    ]
    if parity_report is not None:
        import dim_parity

        _pr = dim_parity.as_report(parity_report)
        if _pr is not None:
            blocks.extend(_pr.to_blocks())
    return R.Report(
        title=title, subtitle="二维桥梁",
        kind=str(getattr(res, "kind", "2d") or "2d"),
        meta=meta, blocks=blocks, figures={}, tables=tabs,
        diagnostics=list(getattr(res, "diagnostics", None) or []),
        fingerprint=str(res.fingerprint), generated_at=now,
    )


# ---------------------------------------------------------------- 四出口


def write_2d_all(rep: R.Report, out_dir: str | Path,
                 stem: str = "report2d", *, pdf: bool = True) -> dict[str, Path]:
    """同一份 Report 交给 `report_3d.write_all`，不另写渲染器。

    `pdf=False` 用于界面分步降级 / 故障注入；PDF 失败由
    `report_3d.PDFExportError` 显式抛出，绝不假装四种格式都好了。
    """
    attach_vehicle_tracer_figures(rep, out_dir)
    attach_vehicle_group_tracer_figures(rep, out_dir)
    return R.write_all(rep, out_dir, stem=stem, pdf=pdf)


def build_and_write(res: Any, spec: Any, out_dir: str | Path,
                    stem: str = "report2d", *, pdf: bool = True,
                    control_traces: Any | None = None
                    ) -> tuple[R.Report, dict[str, Path]]:
    """构造 + 落盘一步到位，返回 (Report, {格式: 路径})。"""
    rep = build_2d_document(res, spec, control_traces=control_traces)
    return rep, write_2d_all(rep, out_dir, stem=stem, pdf=pdf)
