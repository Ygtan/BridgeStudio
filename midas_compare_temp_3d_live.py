#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""§30 3D 温度荷载 FEM↔Midas 本体真跑对拍（opt-in，需 GUI+API 通道）。

此前 §30 只有 FEM 内核入口 + 闭式锚点，Midas 3D `/db/ETMP` `/db/GTMP`
真跑未取得，因此未宣称 FEM≡Midas。本脚本真实建 3D 梁模型：

* 均匀升温 → Midas `/db/ETMP`，两端固结轴力、简支自由伸长；
* 梯度升温 → Midas `/db/GTMP` TZ/HZ，两端固结弯矩、简支跨中挠度。

FEM 参考复用 `midas_compare_temp_3d.py` 的真跑函数（ModelSpec3D →
FEM-Eigen 3D），解析锚点由 E/A/I/alpha/dT/h 独立算出。通道不可用时
优雅降级为 SKIP，不虚报 Midas PASS。
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent
CASES = ROOT / "cases"
for _p in (ROOT, CASES):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from beam7_results import report_exe  # noqa: E402
from midas_batch_compare import MidasAPI  # noqa: E402
from midas_compare_temp_3d import (  # noqa: E402
    AL, A, DT, E, H, IY, L, fixed_boundaries, make_model,
    parse_report, simple_boundaries, run_case,
)
from model_spec_3d import ElementTemp3D, ModelSpec3D  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []

# 3D 弯矩符号与 2D/数学梁公式反号，故只对绝对值做 FEM≡Midas 声明。
TH = {
    "free_dx": AL * DT * L,
    "fixed_axial_N": -E * A * AL * DT,
    "fixed_moment_Nm": -E * IY * AL * DT / H,
    "simple_dz_mag": AL * DT * L * L / (8.0 * H),
}
ATOL = 1e-7
RTOL = 1e-5


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def close(a: float, b: float, *, atol: float = ATOL,
          rtol: float = RTOL) -> bool:
    return math.isclose(float(a), float(b), rel_tol=rtol, abs_tol=atol)


def table(api: MidasAPI, ttype: str, load: str,
          comps: list[str], unit: dict | None = None) -> dict[str, dict]:
    arg: dict[str, Any] = {
        "TABLE_NAME": "cmp",
        "TABLE_TYPE": ttype,
        "STYLES": {"FORMAT": "Scientific", "PLACE": 12},
        "LOAD_CASE_NAMES": [f"{load}(ST)"],
        "COMPONENTS": comps,
    }
    if unit is not None:
        arg["UNIT"] = unit
    r = api._req("POST", "/post/table", {"Argument": arg}, timeout=120)
    d = r["data"]
    if not r["ok"] or "error" in d:
        raise RuntimeError(f"{ttype}: {str(d)[:240]}")
    for v in d.values() if isinstance(d, dict) else []:
        if isinstance(v, dict) and "HEAD" in v and "DATA" in v:
            out: dict[str, dict] = {}
            for row in v["DATA"]:
                rec = dict(zip(v["HEAD"], row))
                out[str(int(float(rec["Node"])))] = rec
            return out
    raise RuntimeError(f"{ttype}: no table: {str(d)[:240]}")


def save_new(api: MidasAPI, tag: str) -> None:
    # 避免上一份未命名文档弹「另存为」阻塞分析。
    api.post("/doc/saveas",
             {"Argument": str(ROOT / "out" / f"temp3d_prev_{tag}.mcb")})
    api.post("/doc/new", {})


def build_base(api: MidasAPI, *, fixed: bool) -> None:
    api.post("/db/MATL", {"Assign": {"1": {
        "TYPE": "USER", "NAME": "TEMP3D_MAT", "HE_SPEC": 0, "HE_COND": 0,
        "THMAL_UNIT": "C", "PLMT": 0, "P_NAME": "", "bMASS_DENS": False,
        "DAMP_RAT": 0,
        "PARAM": [{"P_TYPE": 2, "ELAST": E, "POISN": 0.3,
                   "THERMAL": AL, "DEN": 0.0, "MASS": 0.0}],
    }}})
    api.post("/db/SECT", {"Assign": {"1": {
        "SECTTYPE": "VALUE", "SECT_NAME": "TEMP3D_SEC", "CALC_OPT": False,
        "SECT_BEFORE": {
            "OFFSET_PT": "CC", "SHAPE": "SB", "USE_SHEAR_DEFORM": False,
            "USE_WARPING_EFFECT": False,
            "SECT_I": {"vSIZE": [1.0, 1.0, 0, 0, 0, 0, 0, 0], "BUILT_FLAG": 0,
                       "STIFF": {"AREA": A, "RXX": 2 * IY, "RYY": IY, "RZZ": IY}},
        },
    }}})
    api.post("/db/NODE", {"Assign": {
        "1": {"X": 0.0, "Y": 0.0, "Z": 0.0},
        "2": {"X": L / 2, "Y": 0.0, "Z": 0.0},
        "3": {"X": L, "Y": 0.0, "Z": 0.0},
    }})
    api.post("/db/ELEM", {"Assign": {
        str(i): {"TYPE": "BEAM", "MATL": 1, "SECT": 1,
                 "NODE": [i, i + 1], "ANGLE": 0.0}
        for i in (1, 2)
    }})
    if fixed:
        cons = {str(n): {"ITEMS": [{"ID": 1, "CONSTRAINT": "1111111"}]}
                for n in (1, 3)}
    else:
        # 与 FEM simple_boundaries 一致：轴向仅一端约束，弯曲转角放开。
        cons = {
            "1": {"ITEMS": [{"ID": 1, "CONSTRAINT": "1111000"}]},
            "2": {"ITEMS": [{"ID": 2, "CONSTRAINT": "0000000"}]},
            "3": {"ITEMS": [{"ID": 3, "CONSTRAINT": "0111000"}]},
        }
    api.post("/db/CONS", {"Assign": cons})


def run_uniform(api: MidasAPI, *, fixed: bool) -> dict:
    tag = "u_fixed" if fixed else "u_simple"
    load = "UTEMP"
    save_new(api, tag)
    build_base(api, fixed=fixed)
    api.post("/db/STLD", {"Assign": {"1": {
        "NAME": load, "TYPE": "D", "DESC": "3D uniform temperature"}}})
    api.post("/db/ETMP", {"Assign": {str(eid): {"ITEMS": [{
        "ID": eid, "LCNAME": load, "GROUP_NAME": "", "TEMP": DT,
    }]} for eid in (1, 2)}})
    mcb = ROOT / "out" / f"midas_temp3d_{tag}.mcb"
    api.post("/doc/saveas", {"Argument": str(mcb)})
    st, data = api.post("/doc/anal", {}, timeout=240)
    if "error" in data:
        raise RuntimeError(f"anal {tag}: {str(data['error'])[:240]}")
    disp = table(api, "DISPLACEMENTG", load,
                 ["Node", "DX", "DY", "DZ", "RX", "RY", "RZ"],
                 unit={"DIST": "M"})
    reac = table(api, "REACTIONG", load,
                 ["Node", "FX", "FY", "FZ", "MX", "MY", "MZ"])
    return {"mcb": str(mcb), "disp": disp, "reac": reac}


def run_gradient(api: MidasAPI, *, fixed: bool) -> dict:
    tag = "g_fixed" if fixed else "g_simple"
    load = "GTEMP"
    save_new(api, tag)
    build_base(api, fixed=fixed)
    api.post("/db/STLD", {"Assign": {"1": {
        "NAME": load, "TYPE": "D", "DESC": "3D gradient temperature"}}})
    gtmp = {"Assign": {str(eid): {"ITEMS": [{
        "ID": eid, "LCNAME": load, "GROUP_NAME": "", "TYPE": 1,
        "TZ": DT, "USE_HZ": False, "HZ": H,
        "TY": 0.0, "USE_HY": True, "HY": 0.0,
    }]} for eid in (1, 2)}}
    api.post("/db/GTMP", gtmp)
    mcb = ROOT / "out" / f"midas_temp3d_{tag}.mcb"
    api.post("/doc/saveas", {"Argument": str(mcb)})
    st, data = api.post("/doc/anal", {}, timeout=240)
    if "error" in data:
        raise RuntimeError(f"anal {tag}: {str(data['error'])[:240]}")
    disp = table(api, "DISPLACEMENTG", load,
                 ["Node", "DX", "DY", "DZ", "RX", "RY", "RZ"],
                 unit={"DIST": "M"})
    reac = table(api, "REACTIONG", load,
                 ["Node", "FX", "FY", "FZ", "MX", "MY", "MZ"])
    return {"mcb": str(mcb), "disp": disp, "reac": reac}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(
        ROOT / "out" / "midas_temp_3d_live_result.json"))
    args = ap.parse_args()

    result: dict[str, Any] = {
        "scope": "§30 3D 温度 FEM↔Midas 本体真跑对拍（ETMP/GTMP）",
        "midas_native": "LIVE",
        "boundary": ("3D 梁线弹性温度荷载；ETMP 均匀升温 / GTMP TZ 梯度；"
                     "3D 弯矩符号与数学梁公式反号，按绝对值对拍"),
    }
    try:
        api = MidasAPI(timeout=60)
        st, d = api.post("/doc/new", {})
        if "error" in d:
            raise RuntimeError(f"Midas API 不可用: {str(d)[:180]}")
        uf = run_uniform(api, fixed=True)
        us = run_uniform(api, fixed=False)
        gf = run_gradient(api, fixed=True)
        gs = run_gradient(api, fixed=False)
    except Exception as exc:                       # noqa: BLE001
        result.update({"status": "SKIP",
                       "reason": f"{type(exc).__name__}: {exc}"[:300],
                       "summary": {"pass": 0, "total": 0}})
        Path(args.out).parent.mkdir(parents=True, exist_ok=True)
        Path(args.out).write_text(json.dumps(result, ensure_ascii=False,
                                             indent=2), encoding="utf-8")
        print(f"SKIP midas_compare_temp_3d_live: {result['reason']}")
        return 0

    fem_out = ROOT / "out" / "temp3d_live_guard"
    fem_out.mkdir(parents=True, exist_ok=True)
    exe = report_exe()
    fu = run_case(fem_out, "live_fixed_u",
                  make_model(fixed_boundaries(), uniform=DT), exe)
    su = run_case(fem_out, "live_simple_u",
                  make_model(simple_boundaries(), uniform=DT), exe)
    fg = run_case(fem_out, "live_fixed_g",
                  make_model(fixed_boundaries(), elem_temps=[
                      ElementTemp3D(
                          elements="1-2", kind="GRADIENT", dT=DT)]), exe)
    sg = run_case(fem_out, "live_simple_g",
                  make_model(simple_boundaries(), elem_temps=[
                      ElementTemp3D(
                          elements="1-2", kind="GRADIENT", dT=DT)]), exe)
    sg_disp, _ = parse_report(
        Path(sg["dat"]).with_suffix(".report.txt").read_text(
            encoding="utf-8", errors="replace"))
    sg_uz_mid = sg_disp[2][2]

    m_ufx = [abs(float(uf["reac"][n]["FX"])) for n in ("1", "3")]
    m_gmy = [abs(float(gf["reac"][n]["MY"])) for n in ("1", "3")]
    m_u_dx = float(us["disp"]["3"]["DX"])
    m_g_dz = float(gs["disp"]["2"]["DZ"])

    check("Midas 均匀升温固端轴力两项", len(m_ufx) == 2
          and all(close(v, abs(TH["fixed_axial_N"])) for v in m_ufx),
          f"{m_ufx}")
    check("FEM 均匀升温固端轴力=解析",
          close(fu["N_i"], TH["fixed_axial_N"]), f"{fu['N_i']:.6g}")
    check("Midas=FEM 固端轴力（绝对值）",
          all(close(v, abs(fu["N_i"])) for v in m_ufx))
    check("Midas 简支自由伸长=解析", close(m_u_dx, TH["free_dx"]),
          f"{m_u_dx:.6g}")
    check("Midas 简支自由伸长=FEM", close(m_u_dx, su["ux_free"]),
          f"midas={m_u_dx:.6g} fem={su['ux_free']:.6g}")
    check("Midas 简支均匀升温无轴力",
          all(abs(float(us["reac"][n]["FX"])) <= 1e-3 for n in ("1", "3")),
          str({n: us["reac"][n]["FX"] for n in ("1", "3")}))
    check("Midas 梯度升温固端弯矩两项", len(m_gmy) == 2
          and all(close(v, abs(TH["fixed_moment_Nm"])) for v in m_gmy),
          f"{m_gmy}")
    check("FEM 梯度升温固端弯矩=解析",
          close(fg["My_i"], TH["fixed_moment_Nm"]), f"{fg['My_i']:.6g}")
    check("Midas=FEM 固端弯矩（绝对值）",
          all(close(v, abs(fg["My_i"])) for v in m_gmy))
    check("Midas 简支梯度跨中挠度=解析（绝对值）",
          close(abs(m_g_dz), TH["simple_dz_mag"]), f"{m_g_dz:.6g}")
    check("Midas 简支梯度跨中挠度=FEM（绝对值）",
          close(abs(m_g_dz), abs(sg_uz_mid)),
          f"midas={m_g_dz:.6g} fem={sg_uz_mid:.6g}")
    check("Midas 梯度升温不生轴力",
          all(abs(float(gf["reac"][n]["FX"])) <= 1e-3 for n in ("1", "3")),
          str({n: gf["reac"][n]["FX"] for n in ("1", "3")}))

    bare: ModelSpec3D = make_model(fixed_boundaries())
    dat = bare.to_dat()
    check("FEM 默认 3D 模型无温度段", "TEMPERATURE" not in dat.upper()
          and "ELEMENT_TEMPERATURE" not in dat.upper())

    pairs = [
        (m_u_dx, TH["free_dx"]), (m_u_dx, su["ux_free"]),
        (abs(m_g_dz), TH["simple_dz_mag"]), (abs(m_g_dz), abs(sg_uz_mid)),
        *((v, abs(TH["fixed_axial_N"])) for v in m_ufx),
        *((v, abs(TH["fixed_moment_Nm"])) for v in m_gmy),
    ]
    worst = max((abs(a - b) / max(abs(a), abs(b), 1.0) for a, b in pairs),
                default=0.0)
    result.update({
        "status": "LIVE",
        "theory": TH,
        "fem": {"fixed_uniform": fu, "simple_uniform": su,
                "fixed_gradient": fg, "simple_gradient": sg,
                "simple_gradient_uz_mid": sg_uz_mid},
        "midas": {"uniform_fixed": uf, "uniform_simple": us,
                  "gradient_fixed": gf, "gradient_simple": gs,
                  "fx_fixed": m_ufx, "my_fixed": m_gmy,
                  "dx_simple": m_u_dx, "dz_simple_mid": m_g_dz},
        "mapping": {"uniform": "ETMP TEMP", "gradient": "GTMP TZ/HZ",
                    "moment": "3D 弯矩符号反号，按绝对值对拍"},
        "worst_rel": worst,
        "theoretic": {"worst_rel": worst},
        "checks": [{"name": n, "ok": ok, "detail": d} for n, ok, d in CHECKS],
        "summary": {"pass": sum(1 for _, ok, _ in CHECKS if ok),
                    "total": len(CHECKS),
                    "failed": [n for n, ok, _ in CHECKS if not ok]},
    })
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    Path(args.out).write_text(json.dumps(result, ensure_ascii=False, indent=2),
                              encoding="utf-8")
    for n, ok, d in CHECKS:
        print(f"{'PASS' if ok else 'FAIL'} {n}" + (f"  {d}" if d else ""))
    s = result["summary"]
    print(f"{'PASS' if s['pass'] == s['total'] else 'FAIL'} "
          f"midas_compare_temp_3d_live: {s['pass']}/{s['total']} "
          f"worst_rel={worst:.3g}")
    return 0 if s["pass"] == s["total"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
