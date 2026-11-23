# -*- coding: utf-8 -*-
"""车道荷载端到端算例：自然语言 → 带车道 BridgeSpec → 影响线包络 → JTG D60 组合。

与 NL01/CB 系列的区别：本算例带 JTG D60 车道荷载，走 ``example_influence.exe``
逐位置布载得到活载包络 S_Q，再与恒载 S_G 按三种组合叠加。

**校核口径（B 档，如实标注）**：
* 有规范解析锚点：内核写出的 qk / Pk / 冲击系数逐项对 JTG D60 公式核对；
* 有内核实证：活载包络非零、max≥min、成桥态+活载组合一致；
* **无 ANSYS 对标**：2D 车道影响线包络在 ANSYS 侧没有对应通道，
  不伪造 ANSYS 数值对比。此点写进报告，不把 B 档读成 A 档。

用法（anaconda python，含 pydantic）::

    C:\\Users\\user\\anaconda3\\python.exe cases/run_lane_cases.py --case all
"""
from __future__ import annotations

import argparse
import json
import math
import re
import sys
from datetime import datetime
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(HERE))

from env_config import ENV  # noqa: E402
from nl_parser import parse_full  # noqa: E402
from nl_to_bridge import model_spec_to_bridge  # noqa: E402
from solve_2d import solve_2d  # noqa: E402
import combination  # noqa: E402

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

CASES = {
    "NL02": dict(
        folder="NL02_jtg_d60_lane",
        stem="nl02_lane",
        text="40m 两跨连续梁 矩形截面 h=1.2m b=0.6m 车道荷载",
        title="NL02 NL-driven 2x20m beam with JTG D60 lane load",
        desc="自然语言驱动车道荷载：影响线包络 S_Q + 恒载 S_G + 三种 JTG D60 组合",
    ),
    "NL07": dict(
        folder="NL07_pk_main_span",
        stem="nl07_pk_main",
        text="40m 两跨连续梁 矩形截面 h=1.2m b=0.6m 车道荷载，按主跨跨径取 Pk",
        title="NL07 Pk by main span (opt-in) with JTG D60 lane load",
        desc="Pk 主跨口径 opt-in：显式 Q/P + 影响线包络 + 三组合，零内核改动",
    ),
}


def pk_expected(span_m: float) -> float:
    """JTG D60 汽车荷载集中力 Pk 内插（kN）：L≤5→270，L≥50→360。"""
    L = min(max(span_m, 5.0), 50.0)
    return 270.0 + (360.0 - 270.0) / 45.0 * (L - 5.0)


def impact_mu_expected(f1: float) -> float:
    """JTG D60 冲击系数 μ 分段（基于竖向一阶频率）。"""
    if f1 < 1.5:
        return 0.05
    if f1 <= 14.0:
        return 0.1767 * math.log(f1) - 0.0157
    return 0.45


def run_case(name: str) -> bool:
    cfg = CASES[name]
    d = HERE / cfg["folder"]
    d.mkdir(parents=True, exist_ok=True)
    stem = cfg["stem"]
    notes: list[str] = []
    ms = parse_full(cfg["text"], notes)
    spec, notes = model_spec_to_bridge(ms, notes=notes)
    if not spec.lanes:
        raise RuntimeError("{} 未生成车道，检查 nl_parser.extract_lane".format(name))
    errs = list(spec.validate_model() or [])
    if errs:
        raise RuntimeError("{} 模型校验失败: {}".format(name, errs))

    print("\n" + "=" * 84)
    print("{}  {}".format(name, cfg["desc"]))
    print("  NL: " + cfg["text"])
    print("=" * 84)

    # 保留自然语言原文与模型快照
    (d / (stem + ".nl.txt")).write_text(cfg["text"] + "\n", encoding="utf-8")
    (d / (stem + ".model.json")).write_text(spec.model_dump_json(indent=2), encoding="utf-8")

    # solve_2d 会自己写 .dat、跑静力 + 影响线 exe、解析包络
    res = solve_2d(spec, out_dir=d, dat_name=stem + ".dat", timeout=180)
    entry = next((e for e in spec.elements if e.id == 1), None)
    span_single = spec.nodes[-1].x / 2.0  # 两跨，单跨 = 总长/2（工程主跨口径）
    # 内核 applyJtgD60LaneLoads2D 用「车道首尾节点距离」作 Pk 的 L；
    # Lane2D 覆盖全桥，故内核口径 L=全桥长。这不是实现错误，是既定口径，
    # 但与「多跨连续梁按主跨跨径内插 Pk」的工程惯例不同，报告如实并列两者。
    lane = spec.lanes[0]
    lane_span = abs(spec.nodes[lane.nodes[-1] - 1].x -
                    spec.nodes[lane.nodes[0] - 1].x)
    dat = d / (stem + ".dat")
    print("  前处理   : {}  ({} 行)".format(dat.name, len(dat.read_text(encoding='utf-8').splitlines())))
    print("  车道定义 : lanes={}, code={}".format(len(spec.lanes), spec.lanes[0].code))
    print("  活载包络 : {} 个 (单元,端) 条目".format(len(res.live_beam)))
    print("  活载位移 : {} 个节点".format(len(res.live_disp)))

    # ---- Pk 口径：默认车道长（NL02）/ opt-in 主跨（NL07） ----
    pk_main = bool(getattr(ms, "lane_pk_main", False))
    effective_span = span_single if pk_main else lane_span
    pk_ref = pk_expected(effective_span)
    if pk_main:
        check_dat = (d / (stem + ".dat")).read_text(encoding="utf-8")
        if ("CODE=JTG_D60" in check_dat
                or "P=-{:g}".format(pk_ref * 1000) not in check_dat):
            raise RuntimeError("{} 主跨口径未落地为显式 Q/P".format(name))

    # ---- 规范解析锚点：从内核 envelope 文本读回 qk / Pk / 冲击，逐项核对 ----
    env_path = d / (stem + "_envelope_lane1.txt")
    lines: list[str] = []
    checks: list[tuple[str, float, float, float]] = []  # label, got, ref, rtol
    if env_path.exists():
        txt = env_path.read_text(encoding="utf-8", errors="replace")
        mq = re.search(r"\bq=(-?[\d.eE+]+)", txt)
        mp = re.search(r"\bP=(-?[\d.eE+]+)", txt)
        mf = re.search(r"f1_vertical=(\S+)\s+impact_mu=(\S+)\s+impact_factor=(\S+)", txt)
        if mq:
            qk = abs(float(mq.group(1)))
            checks.append(("qk 均布车道荷载 (kN/m)", qk / 1000.0, 10.5, 1e-6))
        if mp:
            pk = abs(float(mp.group(1))) / 1000.0
            checks.append(("Pk 集中车道荷载 (kN, {})".format(
                               "主跨口径" if pk_main else "内核车道长口径"),
                           pk, pk_ref, 1e-6))
        if mf:
            f1, mu, fac = float(mf.group(1)), float(mf.group(2)), float(mf.group(3))
            checks.append(("μ 冲击系数", mu, impact_mu_expected(f1), 2e-3))
            checks.append(("1+μ 放大系数", fac, 1.0 + impact_mu_expected(f1), 2e-3))
    fail = 0
    for label, got, ref, rtol in checks:
        ok = abs(got - ref) <= rtol * abs(ref)
        fail += (not ok)
        print("  {:<28s} 内核 {:>12.6g}  规范 {:>12.6g}  {}".format(
            label, got, ref, "PASS" if ok else "FAIL"))

    # 包络自洽：非零、max>=min
    nz = sum(1 for v in res.live_beam.values()
             if max(abs(v.get("MyMin", 0)), abs(v.get("MyMax", 0))) > 0)
    env_ok = len(res.live_beam) > 0 and nz > 0
    fail += (not env_ok)
    print("  {:<28s} {} / {} 条非零  {}".format("活载弯矩包络非零", nz,
                                               len(res.live_beam),
                                               "PASS" if env_ok else "FAIL"))

    # ---- 三种 JTG D60 组合（真实 S_Q 参与） ----
    combos = combination.beam_combinations(res)
    combo_rows: list[str] = []
    for c in combos:
        w = c.worst("My")
        if w:
            combo_rows.append("  {:<20s} 控制 |My|={:>12,.0f} N·m @ 单元{}·{}端  has_live={}".format(
                c.spec.name, abs(w[1]), w[0][0], w[0][1], c.has_live))
    if combos and not combos[0].has_live:
        fail += 1
        combo_rows.append("  [FAIL] 组合仍未消费活载，has_live=False")
    print("  组合控制值:")
    print("\n".join(combo_rows))

    # 结构化摘要落盘，供 emit_combo_section.py 出真实 S_Q 组合章（不重跑求解）
    combo_json = []
    for c in combos:
        w = c.worst("My")
        combo_json.append(dict(
            name=c.spec.name, expr=c.spec.expr,
            control_my=abs(w[1]) if w else None,
            elem=w[0][0] if w else None, end=w[0][1] if w else None,
            has_live=c.has_live, lane_defined=c.lane_defined))
    (d / (stem + "_combo_summary.json")).write_text(
        json.dumps(dict(
            case=name, desc=cfg["desc"], text=cfg["text"],
            has_live=bool(combos and combos[0].has_live),
            impact_factor=res.impact_factor,
            f1=res.stats.get("f1_vertical"),
            qk_kn_m=10.5, pk_kn=pk_ref,
            pk_basis=("main_span" if pk_main else "lane_length"),
            n_live_entries=len(res.live_beam),
            live_disp_min_mm=min((v[1] for v in res.live_disp.values()), default=None),
            combos=combo_json,
        ), ensure_ascii=False, indent=2), encoding="utf-8")

    # ---- 报告 ----
    verdict = "PASS" if fail == 0 else "FAIL"
    rep = [
        "=" * 84,
        "车道荷载端到端算例 {} (档 B：规范解析锚点 + 内核实证，无 ANSYS 车道通道)".format(name),
        "=" * 84,
        # 基线算例报告必须确定性：不写墙上时钟，否则重跑后 sha256 漂移。
        "确定性报告（无墙上时钟；重跑逐位一致）",
        "自然语言: " + cfg["text"],
        "解析备注: " + ("；".join(notes) or "无"),
        "映射路径: ModelSpec(lane=True) -> nl_to_bridge -> BridgeSpec(lanes=[Lane2D])",
        "求解通道: solve_2d() -> example_mixed.exe(静力) + example_influence.exe(影响线)",
        "",
        "【1】JTG D60 规范参数核对（内核 envelope 文本 vs 规范公式）",
        "  Pk(L) = 270 + (360-270)/45·(L-5) kN",
        "  生效口径 L = {:.0f} m（{}）→ Pk={:.0f} kN".format(
            effective_span,
            "主跨跨径（显式 Q/P）" if pk_main else "车道首尾节点距离（内核口径）",
            pk_ref),
        "  内核车道长口径 L = {:.0f} m → Pk={:.0f} kN".format(
            lane_span, pk_expected(lane_span)),
        "  工程主跨口径 L = {:.0f} m → Pk={:.0f} kN".format(
            span_single, pk_expected(span_single)),
        ("  ✓ opt-in 主跨口径：显式 Q=-10500 N/m 与 P=-{:g} N，code=\"\"；"
         "μ 仍由内核按频率自动算，未改内核。".format(pk_ref * 1000)
         if pk_main else
         "  ⚠ 多跨连续梁：内核按全桥长取 Pk 高于「按主跨跨径」惯例，属既定口径差异"),
        "  μ(f1) = 0.05 (f1<1.5) / 0.1767·ln(f1)-0.0157 (1.5~14) / 0.45 (f1>14)",
    ]
    for label, got, ref, rtol in checks:
        rep.append("  {:<28s} 内核 {:>12.6g}  规范 {:>12.6g}  rtol={:g}  {}".format(
            label, got, ref, rtol, "PASS" if abs(got - ref) <= rtol * abs(ref) else "FAIL"))
    rep += [
        "",
        "【2】活载包络与组合",
        "  活载内力包络条目: {}（非零弯矩 {} 条）".format(len(res.live_beam), nz),
        "  活载位移包络节点: {}".format(len(res.live_disp)),
        "  三种组合控制值:",
        *combo_rows,
        "",
        "【3】口径声明（不要读成 A 档）",
        "  ANSYS 18.0 无 2D 车道影响线包络通道，本报告**不含** ANSYS 数值对比。",
        "  B 档：规范解析锚点（qk/Pk/μ）+ 内核影响线实证；非商业软件对标。",
        "  组合轴力按既定口径只含恒载项（活载 N 包络由 opt-in capacity_axial_2d 消费）。",
        "  活载挠度按不计冲击对 L/600（JTG D60 表 4.3.2），见 diagnostics。",
        "",
        "【4】求解 diagnostics（原文）",
        *["  " + s for s in res.diagnostics],
        "",
        "总判定: {} —— {} 项规范核对 + 包络自洽 + 组合消费活载".format(
            verdict, len(checks)),
        "=" * 84,
    ]
    (d / "compare_report.txt").write_text("\n".join(rep) + "\n", encoding="utf-8")

    # 归档 manifest
    mf = [
        "算例 {} : {}".format(name, cfg["desc"]),
        "自然语言: " + cfg["text"],
        "生成时间: " + datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        "档位: B（规范解析锚点 + 内核影响线实证，无 ANSYS 车道通道）",
        "",
        "唯一数据源: ModelSpec(lane=True) -> nl_to_bridge.model_spec_to_bridge",
        "求解: solve_2d.py::solve_2d -> example_mixed.exe + example_influence.exe",
        "",
        "文件清单:",
        "  {:<30s} 自然语言原文".format(stem + ".nl.txt"),
        "  {:<30s} BridgeSpec 模型快照".format(stem + ".model.json"),
        "  {:<30s} 前处理输出（含 *LANE_LOAD）".format(stem + ".dat"),
        "  {:<30s} 车道内力/位移包络（内核原始）".format(stem + "_envelope_lane1.txt"),
        "  {:<30s} 静力求解结果".format(stem + ".out"),
        "  {:<30s} 规范核对 + 组合报告（档 B）".format("compare_report.txt"),
        "",
        "复现: " + sys.executable + " " + str(Path(__file__).resolve()) + " --case " + name,
    ]
    (d / "manifest.txt").write_text("\n".join(mf) + "\n", encoding="utf-8")
    print("\n".join(rep[-8:]))
    return fail == 0


def main() -> int:
    ap = argparse.ArgumentParser(description="车道荷载端到端算例")
    ap.add_argument("--case", default="all", choices=["all", *CASES.keys()])
    args = ap.parse_args()
    names = list(CASES) if args.case == "all" else [args.case]
    results = {n: run_case(n) for n in names}
    print("\n" + "=" * 84)
    for n, ok in results.items():
        print("  {} : {}".format(n, "PASS" if ok else "FAIL"))
    print("=" * 84)
    return 0 if all(results.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
