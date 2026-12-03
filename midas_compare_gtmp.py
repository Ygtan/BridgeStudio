#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""2D 梯度温度 FEM↔Midas 专项对拍（P0-1 未完成项收口）。

FEM 侧：BridgeSpec 写逐单元 `*ELEMENT_TEMPERATURE ... GRADIENT`，
`example_mixed.exe` 真跑；Midas 侧：`/db/GTMP` Beam 型 TZ/HZ 真跑。

解析锚点（E·I·α·ΔT/h）：
- 简支跨中 |v| = α·ΔT·L²/(8h)，端转角 |θ| = α·ΔT·L/(2h)；
- 两端固结端弯矩 |M| = E·I·α·ΔT/h，无轴力。

坐标映射（实测，不是猜）：FEM 2D 的 +y 对应 Midas 全局 -Z，
所以 DZ_midas = -v_fem；RY_midas = θ_fem；MY_midas = M_fem(dof3)。

本脚本会调用本机 Midas Civil NX 云端 API，CI 不跑；离线守卫见
`cases/verify_midas_gtmp.py`。
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
CASES = ROOT / "cases"
for p in (CASES, ROOT):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from ansys_bridge import parse_fem_result  # noqa: E402
from bridge_spec import (BridgeSpec, BoundaryDef, ElemDef, ElemTypeDef,  # noqa: E402
                         ElementTempDef, MaterialDef, NodeDef)
from midas_batch_compare import MidasAPI  # noqa: E402
from solve_2d import solve_2d  # noqa: E402

E = 2.0e11
A = 0.01
I = 1.0e-4
H = 1.0
ALPHA = 1.2e-5
L = 10.0
DT = 20.0
ATOL = 1e-9
RTOL = 1e-6

CASE = "GTMP_GRADIENT_2D"


def theory() -> dict[str, float]:
    return {
        "delta_m": ALPHA * DT * L * L / (8.0 * H),
        "theta_rad": ALPHA * DT * L / (2.0 * H),
        "moment_Nm": E * I * ALPHA * DT / H,
    }


def fem_spec(*, fixed: bool) -> BridgeSpec:
    """3 节点 / 2 单元；温度必须逐单元写，逗号列表会被内核静默截断。"""
    return BridgeSpec(
        title="gtmp_gradient",
        nodes=[NodeDef(id=1, x=0.0, y=0.0),
               NodeDef(id=2, x=L / 2, y=0.0),
               NodeDef(id=3, x=L, y=0.0)],
        elements=[ElemDef(id=1, type_id=1, n1=1, n2=2),
                  ElemDef(id=2, type_id=1, n1=2, n2=3)],
        elem_types=[ElemTypeDef(id=1, A=A, I=I, WT=I / (H / 2),
                                WB=I / (H / 2), H=H, mat=1)],
        materials=[MaterialDef(id=1, E=E, alpx=ALPHA, dens=0.0)],
        boundaries=([BoundaryDef(node=1, dofs="1-3"),
                     BoundaryDef(node=3, dofs="1-3")] if fixed else
                    [BoundaryDef(node=1, dofs="1-2"),
                     BoundaryDef(node=3, dofs="2")]),
        gravity=0.0,
        element_temperatures=[ElementTempDef(elements=str(i),
                                             kind="GRADIENT", dT=DT)
                              for i in (1, 2)],
    )


def fem_reference() -> dict:
    out_dir = ROOT / "out" / "gtmp_guard"
    simple = solve_2d(fem_spec(fixed=False), out_dir=out_dir,
                      dat_name="gtmp_simple.dat", timeout=60)
    fixed = solve_2d(fem_spec(fixed=True), out_dir=out_dir,
                     dat_name="gtmp_fixed.dat", timeout=60)
    s = parse_fem_result(Path(simple.dat_path).with_suffix(".result"))
    f = parse_fem_result(Path(fixed.dat_path).with_suffix(".result"))
    return {
        "simple_v_mid": s["disp"][2]["v"],
        "simple_rot": {str(n): s["disp"][n]["rot"] for n in (1, 2, 3)},
        "fixed_moment": {str(n): f["reaction"].get((n, 3), 0.0)
                         for n in (1, 3)},
        "fixed_axial": {str(n): f["reaction"].get((n, 1), 0.0)
                        for n in (1, 3)},
        "dat": {"simple": str(simple.dat_path), "fixed": str(fixed.dat_path)},
    }


def table(api: MidasAPI, ttype: str, comps: list[str]) -> list[dict]:
    arg = {
        "TABLE_NAME": "cmp", "TABLE_TYPE": ttype,
        "STYLES": {"FORMAT": "Scientific", "PLACE": 12},
        "LOAD_CASE_NAMES": ["GTMP(ST)"], "COMPONENTS": comps,
    }
    r = api._req("POST", "/post/table", {"Argument": arg}, timeout=90)
    d = r["data"]
    if not r["ok"] or "error" in d:
        raise RuntimeError(f"{ttype}: {str(d)[:300]}")
    for v in d.values() if isinstance(d, dict) else []:
        if isinstance(v, dict) and "HEAD" in v and "DATA" in v:
            return [dict(zip(v["HEAD"], row)) for row in v["DATA"]]
    raise RuntimeError(f"{ttype}: no table: {str(d)[:300]}")


def _by_node(rows: list[dict]) -> dict[str, dict]:
    return {str(int(float(r["Node"]))): r for r in rows}


def build_and_run(api: MidasAPI, *, fixed: bool) -> dict:
    tag = "fixed" if fixed else "simple"
    # 前一份文档可能已修改但未命名；先 API 保存，避免 /doc/new 弹「另存为」卡死。
    api.post("/doc/saveas", {"Argument": str(ROOT / "out" / f"gtmp_prev_{tag}.mcb")})
    api.post("/doc/new", {})

    api.post("/db/MATL", {"Assign": {"1": {
        "TYPE": "USER", "NAME": "GTMP_MAT", "HE_SPEC": 0, "HE_COND": 0,
        "THMAL_UNIT": "C", "PLMT": 0, "P_NAME": "", "bMASS_DENS": False,
        "DAMP_RAT": 0,
        "PARAM": [{"P_TYPE": 2, "ELAST": E, "POISN": 0.3,
                   "THERMAL": ALPHA, "DEN": 0.0, "MASS": 0.0}],
    }}})
    api.post("/db/SECT", {"Assign": {"1": {
        "SECTTYPE": "VALUE", "SECT_NAME": "GTMP_SEC", "CALC_OPT": False,
        "SECT_BEFORE": {
            "OFFSET_PT": "CC", "SHAPE": "SB", "USE_SHEAR_DEFORM": False,
            "USE_WARPING_EFFECT": False,
            "SECT_I": {"vSIZE": [1.0, 1.0, 0, 0, 0, 0, 0, 0], "BUILT_FLAG": 0,
                       "STIFF": {"AREA": A, "RXX": 2e-4, "RYY": I, "RZZ": I}},
        },
    }}})
    api.post("/db/NODE", {"Assign": {
        "1": {"X": 0.0, "Y": 0.0, "Z": 0.0},
        "2": {"X": L / 2, "Y": 0.0, "Z": 0.0},
        "3": {"X": L, "Y": 0.0, "Z": 0.0},
    }})
    api.post("/db/ELEM", {"Assign": {
        "1": {"TYPE": "BEAM", "MATL": 1, "SECT": 1, "NODE": [1, 2], "ANGLE": 0.0},
        "2": {"TYPE": "BEAM", "MATL": 1, "SECT": 1, "NODE": [2, 3], "ANGLE": 0.0},
    }})
    # Midas 7 位约束：DX,DY,DZ,RX,RY,RZ,+1。竖向弯曲绕 Y，故简支放 RY、DX。
    cons = ({str(n): {"ITEMS": [{"ID": 1, "CONSTRAINT": "1111110"}]}
             for n in (1, 3)} if fixed else {
        "1": {"ITEMS": [{"ID": 1, "CONSTRAINT": "1111010"}]},
        "3": {"ITEMS": [{"ID": 3, "CONSTRAINT": "0111010"}]},
    })
    api.post("/db/CONS", {"Assign": cons})
    api.post("/db/STLD", {"Assign": {"1": {
        "NAME": "GTMP", "TYPE": "D", "DESC": "gradient temperature",
    }}})
    gtmp = {"Assign": {str(eid): {"ITEMS": [{
        "ID": eid, "LCNAME": "GTMP", "GROUP_NAME": "", "TYPE": 1,
        "TZ": DT, "USE_HZ": False, "HZ": H,
        "TY": 0.0, "USE_HY": True, "HY": 0.0,
    }]} for eid in (1, 2)}}
    api.post("/db/GTMP", gtmp)

    mcb = ROOT / "out" / f"midas_gtmp_{tag}.mcb"
    mcb.parent.mkdir(parents=True, exist_ok=True)
    api.post("/doc/saveas", {"Argument": str(mcb)})
    st, data = api.post("/doc/anal", {}, timeout=240)
    if "error" in data:
        raise RuntimeError(f"anal {tag}: {str(data['error'])[:300]}")

    disp = _by_node(table(api, "DISPLACEMENTG",
                          ["Node", "Load", "DX", "DY", "DZ", "RX", "RY", "RZ"]))
    reac = _by_node(table(api, "REACTIONG",
                          ["Node", "Load", "FX", "FY", "FZ", "MX", "MY", "MZ"]))
    return {"mcb": str(mcb), "disp": disp, "reac": reac,
            "gtmp_db": api.get("GTMP")["data"]}


def close(a: float, b: float) -> bool:
    return abs(a - b) <= ATOL + RTOL * max(abs(a), abs(b))


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "out" / "midas_gtmp_result.json"))
    args = ap.parse_args()

    th = theory()
    fem = fem_reference()
    api = MidasAPI()
    sm = build_and_run(api, fixed=False)
    fx = build_and_run(api, fixed=True)

    m_v = float(sm["disp"]["2"]["DZ"])
    m_rot = {n: float(r["RY"]) for n, r in sm["disp"].items()}
    m_mom = {n: float(r["MY"]) for n, r in fx["reac"].items()}
    m_ax = {n: float(r["FX"]) for n, r in fx["reac"].items()}

    checks = [
        ("FEM 简支跨中位移=解析", close(abs(fem["simple_v_mid"]), th["delta_m"])),
        ("Midas 简支跨中位移=解析", close(abs(m_v), th["delta_m"])),
        ("Midas 简支跨中位移=-FEM", close(m_v, -fem["simple_v_mid"])),
        ("FEM 简支端转角=解析", all(
            close(abs(fem["simple_rot"][str(n)]), th["theta_rad"])
            for n in (1, 3))),
        ("Midas 简支端转角=解析", all(
            close(abs(m_rot[str(n)]), th["theta_rad"]) for n in (1, 3))),
        ("Midas 简支端转角=FEM", all(
            close(m_rot[str(n)], fem["simple_rot"][str(n)]) for n in (1, 3))),
        ("FEM 固端反力矩=解析", all(
            close(abs(v), th["moment_Nm"]) for v in fem["fixed_moment"].values())),
        ("Midas 固端反力矩=解析", all(
            close(abs(v), th["moment_Nm"]) for v in m_mom.values())),
        ("Midas 固端反力矩=FEM", all(
            close(m_mom[str(n)], fem["fixed_moment"][str(n)])
            for n in (1, 3))),
        ("梯度温度不产生轴力", all(abs(v) <= ATOL for v in
                                list(fem["fixed_axial"].values())
                                + list(m_ax.values()))),
        ("Midas GTMP 段写入", bool(sm["gtmp_db"])
         and "TZ" in str(sm["gtmp_db"])),
    ]
    worst = max((abs(a - b) / max(abs(a), abs(b), 1.0)
                 for a, b in ((m_v, -fem["simple_v_mid"]),
                              *((m_rot[str(n)], fem["simple_rot"][str(n)])
                                for n in (1, 3)),
                              *((m_mom[str(n)], fem["fixed_moment"][str(n)])
                                for n in (1, 3)))), default=0.0)
    result = {
        "case": CASE,
        "ok": all(ok for _, ok in checks),
        "checks": len(checks),
        "bad": sum(1 for _, ok in checks if not ok),
        "theory": th,
        "fem": fem,
        "midas": {"simple": {"DZ_mid": m_v, "RY": m_rot},
                  "fixed": {"MY": m_mom, "FX": m_ax},
                  "mcb": {"simple": sm["mcb"], "fixed": fx["mcb"]}},
        "mapping": {"DZ_midas": "-v_fem", "RY_midas": "rot_fem",
                    "MY_midas": "M_fem(dof3)"},
        "worst_rel": worst,
        "detail": {name: ok for name, ok in checks},
    }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n",
                   encoding="utf-8")
    print(json.dumps(result, ensure_ascii=False))
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
