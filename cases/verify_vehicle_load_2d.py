#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""P1-2 车辆列阵 / Tracer 守卫。

只验证影响线复用、轴重扫描、零污染、负例与报告表闭环；不冒充
Midas 移动荷载对拍，也不把 1D 影响线写成二维影响面。
"""
from __future__ import annotations

import math
import sys
import tempfile
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FEM = ROOT.parent / "FEM-Eigen"
sys.path.insert(0, str(ROOT))

from pydantic import ValidationError

import vehicle_load_2d as vl
from bridge_spec import BridgeSpec
from solve_2d import Solve2DResult

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def raises(fn, exc=Exception) -> bool:
    try:
        fn()
    except exc:
        return True
    return False


def triangular() -> dict:
    return {"kind": "FORCE", "meta": {}, "s": [0.0, 1.0, 2.0, 3.0, 4.0],
            "eta": [0.0, 1.0, 2.0, 1.0, 0.0],
            "max": 2.0, "min": 0.0, "smax": 2.0, "smin": 0.0}


def nl02_spec():
    from nl_parser import parse_full
    from nl_to_bridge import model_spec_to_bridge
    notes: list[str] = []
    ms = parse_full("40m 两跨连续梁 矩形截面 h=1.2m b=0.6m 车道荷载", notes)
    spec, _ = model_spec_to_bridge(ms, notes=notes)
    return spec


def main() -> int:
    curve = triangular()
    one = vl.MovingLoadCase2D(
        name="one", label="E1_M1", step_m=0.5,
        axles=[vl.Axle2D(load=100.0, offset=0.0)])
    r1 = vl.moving_load_response(curve, one)
    check("单轴峰值 = P·ηmax", abs(r1["max_N"] - 200.0) < 1e-12,
          f"{r1['max_N']:.6g}")
    check("单轴控制位置", abs(r1["s_max"] - 2.0) < 1e-12)

    two = vl.MovingLoadCase2D(
        name="two", label="E1_M1", step_m=0.5,
        axles=[vl.Axle2D(load=100.0, offset=0.0),
               vl.Axle2D(load=100.0, offset=1.0)])
    r2 = vl.moving_load_response(curve, two)
    check("双轴线性叠加", abs(r2["max_N"] - 300.0) < 1e-12,
          f"{r2['max_N']:.6g}")
    check("双轴总轴重", abs(r2["total_load_N"] - 200.0) < 1e-12)

    back = vl.MovingLoadCase2D(
        name="back", label="E1_M1", step_m=0.5, direction="BACKWARD",
        axles=[vl.Axle2D(load=100.0, offset=0.0),
               vl.Axle2D(load=100.0, offset=1.0)])
    rb = vl.moving_load_response(curve, back)
    # 三角影响线上有两个轴，1/2/3 m 三处都能并列拿到 300 kN，取先到者。
    check("反向扫描对称", abs(rb["max_N"] - 300.0) < 1e-12
          and 1.0 <= rb["s_max"] <= 3.0, f"s={rb['s_max']}")

    fast = vl.MovingLoadCase2D(
        name="fast", label="E1_M1", step_m=0.5, speed_mps=20.0,
        axles=[vl.Axle2D(load=100.0)])
    rf = vl.moving_load_response(curve, fast)
    check("速度写进 Tracer 时间列",
          abs(rf["tracer"][4][1] - 2.0 / 20.0) < 1e-12,
          f"t={rf['tracer'][4][1]:.6g}")
    check("无速度时时间列为 0", r1["tracer"][4][1] == 0.0)
    check("里程外轮重不产生响应", vl.eta_at(curve, -1.0) == 0.0
          and vl.eta_at(curve, 9.0) == 0.0)
    check("负轴重拒绝", raises(
        lambda: vl.Axle2D(load=-1.0), ValidationError))
    check("非法步长拒绝", raises(
        lambda: vl.MovingLoadCase2D(name="x", label="E1_M1", step_m=0.0,
                                    axles=[vl.Axle2D(load=1.0)]),
        ValidationError))
    check("非法方向拒绝", raises(
        lambda: vl.MovingLoadCase2D(name="x", label="E1_M1", direction="SIDE",
                                    axles=[vl.Axle2D(load=1.0)]),
        ValidationError))
    check("默认 0 接触长度不写 contact_patch，点轴载逐值不变",
          "contact_patch" not in r1 and abs(r1["max_N"] - 200.0) < 1e-12)
    check("非法接触长度/积分阶数拒绝",
          raises(lambda: vl.MovingLoadCase2D(
              name="x", label="E1_M1", contact_length_m=-0.1,
              axles=[vl.Axle2D(load=1.0)]), ValidationError)
          and raises(lambda: vl.MovingLoadCase2D(
              name="x", label="E1_M1", contact_length_m=0.6,
              contact_order=6, axles=[vl.Axle2D(load=1.0)]), ValidationError))
    ref2 = 0.0
    nsub = 2000
    for k in range(nsub):
        ref2 += vl.eta_at(curve, 2.0 + (k + 0.5 - nsub / 2) / nsub) / nsub
    a3 = vl.line_patch_average(curve, 2.0, 1.0, 3)
    a5 = vl.line_patch_average(curve, 2.0, 1.0, 5)
    check("2D 接触长度沿影响线平均：低于点峰值且高阶趋近参考",
          abs(ref2 - 1.75) < 1e-3 and a3 < 2.0 and a5 < a3
          and abs(a5 - ref2) < abs(a3 - ref2) < abs(2.0 - ref2),
          f"ref={ref2:.5f} o3={a3:.5f} o5={a5:.5f}")
    patched = vl.MovingLoadCase2D(
        name="patch2d", label="E1_M1", step_m=0.5,
        contact_length_m=1.0, contact_order=5,
        axles=[vl.Axle2D(load=100.0)])
    rp = vl.moving_load_response(curve, patched)
    check("2D 轴载接触长度扫描峰值/位置/元数据同源",
          abs(rp["max_N"] - 100.0 * a5) < 1e-10
          and abs(rp["s_max"] - 2.0) < 1e-12
          and rp.get("contact_patch", {}).get("active") is True
          and rp["contact_patch"]["samples_per_axle"] == 5
          and rp["interpolation"].startswith("gauss_legendre"),
          f"{rp['max_N']:.6f} vs {100*a5:.6f}")
    ptab = vl.moving_load_tables({"status": "ok", "cases": [rp]})
    check("2D 接触长度写入包络表说明且自检通过",
          "接触长度" in ptab["vehicle_envelope_table"]["rows"][0][-1]
          and vl.validate_moving_load({"status": "ok", "cases": [rp]}) == [])

    # ---- 内核影响线真文件解析 ------------------------------------------
    baseline = (FEM / "tests" / "regression" / "baselines"
                / "verify_influence_influence_lane1.txt")
    if baseline.is_file():
        parsed = vl.parse_influence_file(baseline)
        label = next(iter(parsed))
        c = parsed[label]
        check("内核影响线文件解析",
              bool(c["s"]) and len(c["s"]) == len(c["eta"])
              and c["max"] is not None,
              f"label={label}, n={len(c['s'])}")
        rc = vl.moving_load_response(
            c, vl.MovingLoadCase2D(name="base", label=label, step_m=0.5,
                                   axles=[vl.Axle2D(load=100.0)]))
        check("真影响线上扫描有峰值", rc["max_N"] > 0.0,
              f"{rc['max_N']:.6g}")
    else:
        check("内核影响线基线缺席（跳过）", True, str(baseline))

    # ---- 零污染与 skipped -----------------------------------------------
    spec = nl02_spec()
    spec.moving_load_cases.append(vl.MovingLoadCase2D(
        name="T", label="E1_M1", axles=[vl.Axle2D(load=100.0)]))
    plain = nl02_spec()
    check("车队工况不进 .dat", plain.to_dat() == spec.to_dat())

    res = Solve2DResult(dat_path="out/no_such_influence/model.dat")
    vl.apply_vehicle_cases(spec, res, ROOT / "out" / "no_such_influence")
    check("影响线缺失显式 skipped",
          res.moving_load.get("status") == "skipped"
          and any("车辆列阵工况已声明" in d for d in res.diagnostics))
    check("skipped 有自检提示", bool(vl.validate_moving_load(res.moving_load)))

    # 用合成影响线模拟一次"内核已写出"的结果
    outdir = ROOT / "out" / "vehicle_load_guard"
    outdir.mkdir(parents=True, exist_ok=True)
    (outdir / "synthetic_influence_lane1.txt").write_text(
        "# 影响线（测试）\n# FORCE id=E1_M1 node=1 dof=2\n"
        "# max=2 @s=2 min=0 @s=0\ns\teta\n"
        + "\n".join(f"{s}\t{eta}" for s, eta in zip(curve["s"], curve["eta"]))
        + "\n", encoding="utf-8")
    res2 = Solve2DResult(dat_path=str(outdir / "synthetic.dat"))
    vl.apply_vehicle_cases(spec, res2, outdir)
    cases = res2.moving_load.get("cases") or []
    check("合成影响线扫描闭环",
          res2.moving_load.get("status") == "ok" and len(cases) == 1
          and abs(cases[0]["max_N"] - 200.0) < 1e-12)
    check("自检无问题", vl.validate_moving_load(res2.moving_load) == [])
    tabs = vl.moving_load_tables(res2.moving_load)
    check("包络表与 Tracer 表齐全",
          {"vehicle_envelope_table", "vehicle_tracer_table"} <= set(tabs))
    check("结果层同源表",
          "vehicle_envelope_table" in res2.moving_load_tables())

    import report_2d
    from report_2d import build_2d_document
    rep = build_2d_document(res2, spec)
    h1 = [b.get("text") for b in rep.blocks if b.get("type") == "h1"]
    check("报告动力章 opt-in 出现", "车辆列阵与移动荷载 Tracer" in h1)
    check("默认报告无该章",
          "车辆列阵与移动荷载 Tracer" not in [
              b.get("text") for b in build_2d_document(Solve2DResult(), plain).blocks
              if b.get("type") == "h1"])
    check("口径说明含边界",
          "Midas 移动荷载端点未验证" in vl.SCOPE_NOTE
          and "横向影响面" in vl.SCOPE_NOTE)

    # ---- 多工况 Tracer 曲线同源进入 HTML / DOCX 四出口 ------------------
    spec_multi = nl02_spec()
    spec_multi.moving_load_cases = [
        vl.MovingLoadCase2D(
            name="T1", label="E1_M1", step_m=0.5, speed_mps=10.0,
            direction="FORWARD", axles=[vl.Axle2D(load=100.0)]),
        vl.MovingLoadCase2D(
            name="T2", label="E1_M1", step_m=0.5, speed_mps=0.0,
            direction="BACKWARD", contact_length_m=1.0, contact_order=5,
            axles=[vl.Axle2D(load=100.0, offset=0.5)]),
    ]
    res_multi = Solve2DResult(dat_path=str(outdir / "synthetic.dat"))
    vl.apply_vehicle_cases(spec_multi, res_multi, outdir)
    rep_multi = build_2d_document(res_multi, spec_multi)
    check("build_2d_document 仍不写图/不改报告表",
          rep_multi.figures == {}
          and rep_multi.tables["vehicle_envelope_table"]["rows"][0][0] == "T1"
          and rep_multi.tables["vehicle_envelope_table"]["rows"][1][0] == "T2")
    with tempfile.TemporaryDirectory(prefix="bs_veh2d_") as td:
        paths = report_2d.write_2d_all(
            rep_multi, Path(td), stem="veh", pdf=False)
        fkeys = [k for k in rep_multi.figures
                 if k.startswith(report_2d.VEHICLE_TRACER_FIGURE_PREFIX)]
        fig_blocks = [b["key"] for b in rep_multi.blocks
                      if b.get("type") == "figure"]
        check("两条工况生成两张同号 Tracer PNG",
              fkeys == ["vehicle_tracer", "vehicle_tracer_2"]
              and all(Path(rep_multi.figures[k].path).is_file()
                      and Path(rep_multi.figures[k].path).stat().st_size > 1000
                      for k in fkeys))
        check("图块紧跟 Tracer 表且顺序为表→图",
              fig_blocks == ["vehicle_tracer", "vehicle_tracer_2"]
              and rep_multi.blocks.index(
                  {"type": "table", "key": "vehicle_tracer_table"})
              < rep_multi.blocks.index(
                  {"type": "figure", "key": "vehicle_tracer"}))
        note2 = rep_multi.figures["vehicle_tracer_2"].note
        check("图注保留接触长度/离散步长/不自动判定边界",
              "轴载接触长度 1 m" in note2 and "5 点 Gauss-Legendre" in note2
              and "离散扫描位置" in note2 and "不构成承载力/裂缝合格判定" in note2)
        html = paths["html"].read_text(encoding="utf-8")
        check("HTML 嵌入两张 Tracer 图与图注",
              html.count("<figure>") >= 2
              and "移动荷载 Tracer（E1_M1 · T1）" in html
              and "移动荷载 Tracer（E1_M1 · T2）" in html
              and "速度 10 m/s" in html)
        with zipfile.ZipFile(paths["docx"]) as z:
            media = [n for n in z.namelist() if n.startswith("word/media/")]
        with zipfile.ZipFile(paths["zip"]) as z:
            csv_names = set(z.namelist())
        check("DOCX 含两张图、CSV ZIP 保留两张原表",
              len(media) >= 2
              and any(n.endswith("vehicle_envelope_table.csv")
                      for n in csv_names)
              and any(n.endswith("vehicle_tracer_table.csv")
                      for n in csv_names))
        n_blocks = len(rep_multi.blocks)
        report_2d.write_2d_all(rep_multi, Path(td), stem="veh2", pdf=False)
        check("重复写四出口不重复挂图块/图键",
              len(rep_multi.blocks) == n_blocks
              and len([k for k in rep_multi.figures if k.startswith("vehicle_tracer")]) == 2)

    # ---- 可选真跑：内核影响线 exe 在场时 -------------------------------
    from solve_2d import _find_exe, _run, static_solver_available
    exe = _find_exe("example_influence.exe")
    if exe is not None and static_solver_available():
        # 归档 NL02 只想车道、未声明 *INFLUENCE，内核不会写影响线文件；
        # 真跑时在临时 .dat 末尾追加一条 opt-in 影响线请求，不碰归档。
        realdir = outdir / "real"
        realdir.mkdir(parents=True, exist_ok=True)
        dat_text = plain.to_dat() + "\n*INFLUENCE\n1 FORCE 1 M 2\n"
        (realdir / "vehicle_real.dat").write_text(dat_text, encoding="utf-8")
        _run(exe, "vehicle_real.dat", realdir, 180)
        infl = realdir / "vehicle_real_influence_lane1.txt"
        check("内核真写出影响线文件", infl.is_file(), str(infl))
        if infl.is_file():
            real_spec = nl02_spec()
            real_spec.moving_load_cases.append(vl.MovingLoadCase2D(
                name="REAL", label="1", step_m=1.0,
                axles=[vl.Axle2D(load=100.0e3, offset=0.0),
                       vl.Axle2D(load=100.0e3, offset=2.0)]))
            stub = Solve2DResult(dat_path=str(realdir / "vehicle_real.dat"))
            vl.apply_vehicle_cases(real_spec, stub, realdir)
            st = stub.moving_load.get("status")
            check("真跑车队同链", st == "ok",
                  f"status={st}, detail={stub.moving_load.get('detail', '')}")
            if st == "ok":
                rc = stub.moving_load["cases"][0]
                check("真跑峰值有限且为正",
                      math.isfinite(rc["max_N"]) and rc["max_N"] > 0.0,
                      f"{rc['max_N']:.6g}")
    else:
        check("可选真跑（2D 内核缺席，跳过）", True)

    ok = sum(1 for _, passed, _ in CHECKS if passed)
    for name, passed, detail in CHECKS:
        print(f"{'PASS' if passed else 'FAIL'} {name}" + (f"  {detail}" if detail else ""))
    print(f"PASS verify_vehicle_load_2d: {ok}/{len(CHECKS)}")
    return 0 if ok == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
