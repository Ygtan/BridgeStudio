#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""3D 车行道面实际轮位扫描主链守卫：solver_3d → SolveResult → report_3d。"""
from __future__ import annotations

import math
import sys
import tempfile
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from console_utf8 import setup_console  # noqa: E402
setup_console()

import fem_eigen_3d  # noqa: E402
import report_3d as R  # noqa: E402
import solver_3d  # noqa: E402
import surface_load_3d as SL  # noqa: E402
from grillage_3d import build_box_grillage_3d  # noqa: E402
from influence_surface_2d import SurfaceAxle, SurfaceVehicleCase  # noqa: E402
from model_spec_3d import Influence3D, LaneSurface3D  # noqa: E402
from result_3d import SolveResult  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


def close(a: float, b: float, rel: float = 1e-9, abs_tol: float = 1e-6) -> bool:
    return abs(float(a) - float(b)) <= max(abs_tol, rel * max(abs(float(a)), abs(float(b))))


def docx_text(path: Path) -> str:
    from docx import Document

    d = Document(str(path))
    parts = [p.text for p in d.paragraphs]
    for t in d.tables:
        for row in t.rows:
            for c in row.cells:
                parts.append(c.text)
    return "\n".join(parts)


def _grid_model():
    m = build_box_grillage_3d(
        spans=(10.0, 10.0, 10.0), B=12.0, n_lines=5, panel=5.0,
        q_deck=0.0, staged=False)
    xline = sorted((n for n in m.nodes if abs(n.y) < 1e-9), key=lambda n: n.x)
    yline = sorted((n for n in m.nodes if abs(n.x) < 1e-9), key=lambda n: n.y)
    x_ids = [n.id for n in xline]
    y_ids = [n.id for n in yline]
    node_xy = {n.id: (float(n.x), float(n.y)) for n in m.nodes}
    return m, xline, yline, x_ids, y_ids, node_xy


def _case_fixed(name: str = "MID_AXLE", y: float = 1.5) -> SurfaceVehicleCase:
    return SurfaceVehicleCase(
        name=name,
        axles=[SurfaceAxle(load_N=100e3, dx_m=0.0, dy_m=-0.9),
               SurfaceAxle(load_N=100e3, dx_m=0.0, dy_m=0.9)],
        step_x_m=1.0, step_y_m=1.0, scan_y=False, y_fixed_m=y,
        direction="FORWARD")


def _case_scan(name: str = "SCAN_Y") -> SurfaceVehicleCase:
    return SurfaceVehicleCase(
        name=name,
        axles=[SurfaceAxle(load_N=50e3, dx_m=0.0, dy_m=0.0)],
        step_x_m=2.0, step_y_m=1.0, scan_y=True,
        y_lo_m=-3.0, y_hi_m=3.0, direction="FORWARD")


def _eta_values(x_ids, y_ids, node_xy, *, scale: float = 1.0, flip: bool = False):
    """合成的单位荷载影响面：沿纵向三角形、横向抛物线，节点编号乱序也能按坐标算。"""
    vals = {}
    for xn in x_ids:
        x = node_xy[xn][0]
        fx = max(0.0, 1.0 - abs(x - 15.0) / 15.0)
        for yn in y_ids:
            y = node_xy[yn][1]
            fy = 1.0 - 0.25 * (y / 6.0) ** 2
            v = scale * fx * fy
            vals[(xn, yn)] = -v if flip else v
    return vals


def _synthetic_result(model, x_ids, y_ids, node_xy, *, n_targets: int = 1):
    targets = []
    for i in range(n_targets):
        vals = _eta_values(x_ids, y_ids, node_xy, scale=1.0 + 0.25 * i,
                           flip=bool(i % 2))
        targets.append({
            "node": x_ids[3 + i] if 3 + i < len(x_ids) else x_ids[3],
            "dof": 3, "label": f"T{i + 1}:3", "status": "ok",
            "values": vals, "table": {}, "csv": "",
        })
    first = targets[0]
    sf = {
        "status": "ok", "source": "synthetic", "values": dict(first["values"]),
        "y_nodes": list(y_ids), "n_targets": len(targets), "n_ok": len(targets),
        "targets": targets, "count": len(first["values"]),
        "rows": [{"x_node": xn, "max": 1.0, "min": 0.0} for xn in x_ids],
        "max": 1.0, "max_x": x_ids[3], "min": 0.0, "min_x": x_ids[0],
        "load": {"code": "", "q": 0.0, "p": 0.0, "dof": 3,
                 "impact": 1.0, "reduction": 1.0, "lanes": 1},
    }
    res = SolveResult(kind="grillage3d", title="合成实际轮位扫描模型")
    res.influence_surface = sf
    return res


def offline_checks() -> None:
    m, xline, yline, x_ids, y_ids, node_xy = _grid_model()
    m.lane_surface = LaneSurface3D(x_nodes=x_ids, y_nodes=y_ids, q=0.0, p=0.0,
                                   dof=3, impact=1.0)

    print("[1] 零污染与默认状态")
    dat0 = m.to_dat()
    m.surface_vehicle_cases = [_case_fixed()]
    dat1 = m.to_dat()
    check("surface_vehicle_cases 只存在 Python 侧，.dat 逐字节不变",
          dat0 == dat1 and "surface_vehicle" not in dat1
          and "MID_AXLE" not in dat1)

    m_none = build_box_grillage_3d(spans=(10.0, 10.0, 10.0), B=12.0, n_lines=5,
                                   panel=5.0, q_deck=0.0, staged=False)
    r_none = SolveResult(kind="grillage3d")
    solver_3d._adapt_surface_vehicle_cases(m_none, r_none)
    check("未给车辆工况：surface_vehicle = not_requested",
          r_none.surface_vehicle.get("status") == "not_requested"
          and not [k for k in r_none.tables(m_none) if k.startswith("surface_vehicle_table")])
    check("默认模型不触发出章判定（修复 not_requested 误出章）",
          not R._surface_requested(r_none, m_none))

    print("[2] 车辆工况非法 / 无影响面")
    r_bad = SolveResult(kind="grillage3d")
    m_bad = m.model_copy(deep=True)
    m_bad.surface_vehicle_cases = [{"name": "BAD", "axles": [], "step_x_m": 0.0}]
    solver_3d._adapt_surface_vehicle_cases(m_bad, r_bad)
    check("无可用影响面时显式 unavailable，不抛异常、不补表",
          r_bad.surface_vehicle.get("status") == "unavailable"
          and "影响面" in str(r_bad.surface_vehicle.get("reason") or "")
          and not [k for k in r_bad.tables(m_bad) if k.startswith("surface_vehicle_table")])

    print("[3] 结果适配器：单目标 × 单车辆与手算一致")
    res1 = _synthetic_result(m, x_ids, y_ids, node_xy, n_targets=1)
    m.surface_vehicle_cases = [_case_fixed()]
    solver_3d._adapt_surface_vehicle_cases(m, res1)
    sv1 = res1.surface_vehicle
    got1 = sv1["targets"][0]["results"][0]
    eff1 = got1["effects"]
    manual1 = SL.vehicle_effects(res1.influence_surface["targets"][0]["values"],
                                 x_ids, y_ids, node_xy, _case_fixed())
    check("适配器产出 ok：1 工况 × 1 目标，结构与元数据完整",
          sv1.get("status") == "ok" and sv1.get("n_cases") == 1
          and sv1.get("n_targets") == 1 and sv1.get("n_ok") == 1
          and sv1.get("n_error") == 0 and got1.get("status") == "ok"
          and sv1["cases"][0].get("name") == "MID_AXLE"
          and sv1["cases"][0].get("total_load_N") == 200e3)
    check("扫描极值/位置/Tracer 与 surface_load_3d 手算逐值一致（非网格 y=1.5）",
          close(eff1["max_N"], manual1["max_N"])
          and close(eff1["min_N"], manual1["min_N"])
          and close(eff1["x_max"], manual1["x_max"])
          and close(eff1["y_max"], 1.5)
          and eff1["tracer"] == manual1["tracer"])

    tabs1 = res1.tables(m)
    vk1 = [k for k in tabs1 if k.startswith("surface_vehicle_table")]
    vt1 = tabs1.get("surface_vehicle_table") or {}
    ex1 = vt1.get("extrema") or {}
    check("result_3d.tables 产出 surface_vehicle_table（极值/位置与 effects 同源）",
          vk1 == ["surface_vehicle_table"] and len(vt1.get("rows") or []) == 2
          and "MID_AXLE" in str(vt1.get("title")) and "T1:3" in str(vt1.get("title"))
          and close(ex1.get("max_N"), eff1["max_N"])
          and close(ex1.get("min_N"), eff1["min_N"])
          and close(ex1.get("y_max"), 1.5)
          and "不乘隐藏横向分布系数" in str(vt1.get("note"))
          and "双线性插值" in str(vt1.get("note")))
    d1 = res1.to_dict()
    check("to_dict 暴露 surface_vehicle 状态与计数",
          d1.get("surface_vehicle_status") == "ok"
          and d1.get("n_surface_vehicle_cases") == 1
          and d1.get("n_surface_vehicle_results") == 1)

    print("[4] 多目标 × 多车辆与部分失败")
    res2 = _synthetic_result(m, x_ids, y_ids, node_xy, n_targets=2)
    m.surface_vehicle_cases = [_case_fixed("MID_AXLE"), _case_scan("SCAN_Y")]
    solver_3d._adapt_surface_vehicle_cases(m, res2)
    sv2 = res2.surface_vehicle
    check("2 目标 × 2 车型 = 4 项 ok",
          sv2.get("status") == "ok" and sv2.get("n_ok") == 4
          and sv2.get("n_error") == 0 and sv2.get("n_targets") == 2)
    tabs2 = res2.tables(m)
    vk2 = [k for k in tabs2 if k.startswith("surface_vehicle_table")]
    check("多目标多车型生成 4 张同源表（主键 + _2/_3/_4）",
          vk2 == ["surface_vehicle_table", "surface_vehicle_table_2",
                  "surface_vehicle_table_3", "surface_vehicle_table_4"],
          str(vk2))
    pairs = [(t.get("label"), r.get("case"))
             for t in sv2["targets"] for r in t["results"]]
    titles = [str(tabs2[k].get("title")) for k in vk2]
    check("每张表标题保留响应目标与车型，Tracer 长度随跨长/步长",
          all(f"{lab} · {case}" in ti for (lab, case), ti in zip(pairs, titles))
          and len(pairs) == 4
          and all(len(r["effects"]["tracer"]) == 31
                  for t in sv2["targets"] for r in t["results"] if r["case"] == "MID_AXLE")
          and all(len(r["effects"]["tracer"]) == 16
                  for t in sv2["targets"] for r in t["results"] if r["case"] == "SCAN_Y"))

    res3 = _synthetic_result(m, x_ids, y_ids, node_xy, n_targets=1)
    m_part = m.model_copy(deep=True)
    m_part.surface_vehicle_cases = [_case_fixed(),
                                    {"name": "BAD", "axles": [], "step_x_m": 0.0}]
    solver_3d._adapt_surface_vehicle_cases(m_part, res3)
    sv3 = res3.surface_vehicle
    rr = sv3["targets"][0]["results"]
    check("非法工况单独记 error、合法工况保留（partial，不补零）",
          sv3.get("status") == "partial" and sv3.get("n_ok") == 1
          and sv3.get("n_error") == 1 and len(rr) == 2
          and rr[0].get("status") == "ok" and rr[0].get("effects")
          and rr[1].get("status") == "error" and rr[1].get("effects") is None
          and "BAD" in str(rr[1].get("error") or ""))
    tabs3 = res3.tables(m_part)
    check("partial 仍只为成功工况出表（1 张），失败项不伪造行",
          [k for k in tabs3 if k.startswith("surface_vehicle_table")]
          == ["surface_vehicle_table"]
          and len(tabs3["surface_vehicle_table"].get("rows") or []) == 2)

    print("[5] 报告章节与 HTML/DOCX/CSV 四出口")
    with tempfile.TemporaryDirectory(prefix="bs_svpipe_report_") as td:
        out = Path(td)
        # 用多目标多车型结果检查报告；先保证 res2 的 tables 可重复构建。
        rep = R.build_document(res2, m, project="实际轮位扫描端到端", out_dir=out)
        h1 = [b.get("text") for b in rep.blocks if b.get("type") == "h1"]
        h2 = [b.get("text") for b in rep.blocks if b.get("type") == "h2"]
        check("报告出现「车行道面影响面」章与「实际轴列/轮位影响面扫描」小节",
              "车行道面影响面" in h1 and "实际轴列/轮位影响面扫描" in h2)
        sec_tables: list[str] = []
        start = next((i for i, b in enumerate(rep.blocks)
                      if b.get("type") == "h2"
                      and "实际轴列/轮位影响面扫描" in str(b.get("text"))), -1)
        for b in rep.blocks[start + 1:]:
            if b.get("type") in ("h1", "h2"):
                break
            if b.get("type") == "table":
                sec_tables.append(str(b.get("key")))
        check("报告小节按顺序挂上 4 张实际轮位表", sec_tables == vk2, str(sec_tables))
        paths = R.write_all(rep, out / "exports", stem="veh3d", pdf=False)
        check("HTML/DOCX/CSV ZIP 三出口写出",
              set(paths) == {"html", "docx", "zip"}
              and all(Path(p).is_file() and Path(p).stat().st_size > 0
                      for p in paths.values()))
        html = Path(paths["html"]).read_text(encoding="utf-8")
        dx = docx_text(Path(paths["docx"]))
        need = ["实际轴列/轮位影响面扫描", "MID_AXLE", "SCAN_Y", "双线性插值",
                "不乘隐藏横向分布系数", "不自动判定承载力", "Tracer"]
        check("HTML 保留车型、插值边界与“不自动判定”声明",
              all(s in html for s in need)
              and "校核完成" not in html and "验算通过" not in html)
        check("DOCX 保留同一套章节/车型/边界文本",
              all(s in dx for s in need)
              and "校核完成" not in dx and "验算通过" not in dx)
        with zipfile.ZipFile(paths["zip"]) as z:
            names = z.namelist()
            vcsv = [n for n in names if "surface_vehicle_table" in n]
            csv_body = "\n".join(z.read(n).decode("utf-8-sig") for n in vcsv)
        check("CSV ZIP 含 4 张 surface_vehicle_table*.csv 且行内容同源",
              len(vcsv) == 4
              and csv_body.count("最大") == 4 and csv_body.count("最小") == 4
              and "车头 x (m)" in csv_body and "车头 y (m)" in csv_body)

        rep_part = R.build_document(res3, m_part, project="部分失败", out_dir=out)
        ptext = " ".join(str(b.get("text")) for b in rep_part.blocks
                         if b.get("type") in ("p", "note"))
        check("报告写明失败工况且成功表仍保留",
              "BAD" in ptext and "不补零" in ptext
              and any(b.get("type") == "table"
                      and b.get("key") == "surface_vehicle_table"
                      for b in rep_part.blocks))


def kernel_checks() -> None:
    print("[6] FEM-Eigen 真跑：solver_3d 自动补跑影响面 → 实际轮位扫描 → 报告")
    if not (fem_eigen_3d.fem_eigen_3d_available()
            and solver_3d._surface_available()):
        print("  SKIP 未找到 example_3d_grillage.exe / example_3d_influence_surface.exe"
              "（CI 源码检出环境不计为通过）")
        return
    m, xline, yline, x_ids, y_ids, node_xy = _grid_model()
    target_mid = next(n for n in m.nodes
                      if abs(n.x - 15.0) < 1e-9 and abs(n.y) < 1e-9)
    target_q = next(n for n in m.nodes
                    if abs(n.x - 10.0) < 1e-9 and abs(n.y) < 1e-12)
    m.lane_surface = LaneSurface3D(x_nodes=x_ids, y_nodes=y_ids, q=0.0, p=0.0,
                                   dof=3, impact=1.0)
    m.influences = [Influence3D(node=target_mid.id, dof=3),
                    Influence3D(node=target_q.id, dof=3)]
    case_fixed = _case_fixed("MID_FIXED", 1.5)
    case_scan = _case_scan("SINGLE_SCAN")
    dat0 = m.to_dat()
    m.surface_vehicle_cases = [case_fixed, case_scan]
    dat1 = m.to_dat()
    check("真实模型：登记车辆工况后 .dat 仍逐字节不变", dat0 == dat1)

    with tempfile.TemporaryDirectory(prefix="bs_svpipe_real_") as td:
        out = Path(td)
        res = solver_3d.solve(m, out_dir=out, dat_name="veh_pipeline.dat")
        sf = res.influence_surface or {}
        sv = res.surface_vehicle or {}
        check("真实求解同时产出影响面与实际轮位扫描（2 目标 × 2 车型）",
              sf.get("status") == "ok" and sf.get("n_ok") == 2
              and sv.get("status") == "ok" and sv.get("n_ok") == 4
              and sv.get("n_error") == 0 and sv.get("n_cases") == 2,
              f"sf={sf.get('status')} sv={sv.get('status')} ok={sv.get('n_ok')}")
        got = sv["targets"][0]["results"][0]["effects"]
        manual = SL.vehicle_effects(
            sf["targets"][0]["values"], x_ids, y_ids, node_xy, case_fixed)
        check("真实影响面上非网格轮位（y=1.5 m）极值/Tracer 与手算一致",
              close(got["max_N"], manual["max_N"])
              and close(got["min_N"], manual["min_N"])
              and close(got["x_max"], manual["x_max"])
              and close(got["y_max"], 1.5)
              and got["tracer"] == manual["tracer"])
        tabs = res.tables(m)
        vkeys = [k for k in tabs if k.startswith("surface_vehicle_table")]
        check("真实结果生成 4 张实际轮位表",
              vkeys == ["surface_vehicle_table", "surface_vehicle_table_2",
                        "surface_vehicle_table_3", "surface_vehicle_table_4"],
              str(vkeys))
        rep = R.build_document(res, m, project="真实实际轮位扫描", out_dir=out)
        h2 = [b.get("text") for b in rep.blocks if b.get("type") == "h2"]
        sec0 = next((i for i, b in enumerate(rep.blocks)
                     if b.get("type") == "h2"
                     and "实际轴列/轮位影响面扫描" in str(b.get("text"))), -1)
        sec_text: list[str] = []
        for b in rep.blocks[sec0 + 1:]:
            if b.get("type") in ("h1", "h2"):
                break
            if b.get("type") in ("p", "note"):
                sec_text.append(str(b.get("text")))
        sec_all = " ".join(sec_text)
        paths = R.write_all(rep, out / "exp", stem="real_veh3d", pdf=False)
        html = Path(paths["html"]).read_text(encoding="utf-8")
        dx = docx_text(Path(paths["docx"]))
        # 整份真实报告另有既有的「承载力计算书」章，不能把那里的既有文字
        # 当成本小节自动判定；只对本小节正文/表注检查“不自动判定”。
        check("真实报告挂上实际轮位小节且三出口含车型与边界",
              "实际轴列/轮位影响面扫描" in h2
              and all(s in html for s in ("MID_FIXED", "SINGLE_SCAN",
                                          "不自动判定承载力"))
              and all(s in dx for s in ("MID_FIXED", "SINGLE_SCAN",
                                         "不自动判定承载力"))
              and all(s in sec_all for s in ("双线性插值", "不自动判定承载力"))
              and "校核完成" not in sec_all and "验算通过" not in sec_all)


def main() -> int:
    print("3D 实际轮位扫描主链（solver_3d → result_3d → report_3d）守卫")
    offline_checks()
    kernel_checks()
    bad = [n for n, ok, _ in CHECKS if not ok]
    print(f"\n汇总: {len(CHECKS) - len(bad)}/{len(CHECKS)} 通过"
          + (f"；失败: {bad}" if bad else ""))
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
