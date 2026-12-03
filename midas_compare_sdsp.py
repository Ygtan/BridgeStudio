#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""支座指定位移（支座沉降）FEM↔Midas 专项对拍（G03 空白补齐）。

FEM 侧：`BridgeSpec.BoundaryDef.value` 走 `*BOUNDARY <node> <dof> <value>`，
`example_mixed.exe` 真跑；Midas 侧：`/db/SDSP` 指定支座位移真跑。

解析锚点（两端固结梁，右端竖向位移 Δ）：
- 跨中 |v| = Δ/2，跨中 |θ| = 1.5·Δ/L；
- 端竖向反力 |F| = 12·E·I·Δ/L³，端反力矩 |M| = 6·E·I·Δ/L²。

坐标映射（与 §25 梯度温度同源，实测）：
- DZ_midas = −v_fem，RY_midas = θ_fem；
- FZ_midas = −Fy_fem，MY_midas = M_fem(dof3)。
结果表请求名同样是 `SETTLE(ST)`，表内 `Load` 字段显示为 `SETTLE`。

本脚本调用本机 Midas Civil NX 云端 API，CI 不跑；离线守卫见
`cases/verify_midas_sdsp.py`。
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
                         MaterialDef, NodeDef)
from midas_batch_compare import MidasAPI  # noqa: E402
from solve_2d import solve_2d  # noqa: E402

E = 2.0e11
A = 0.01
I = 1.0e-4
H = 1.0
L = 10.0
D_FEM = 0.01          # FEM +y 向上；对应 Midas DZ = -0.01
D_MIDAS = -D_FEM
LC = "SETTLE"
ATOL = 1e-8
RTOL = 1e-6

CASE = "SDSP_SETTLEMENT_2D"


def theory() -> dict[str, float]:
    return {
        "delta_m": D_FEM,
        "v_mid_m": D_FEM / 2.0,
        "theta_mid_rad": 1.5 * D_FEM / L,
        "force_N": 12.0 * E * I * D_FEM / (L ** 3),
        "moment_Nm": 6.0 * E * I * D_FEM / (L ** 2),
    }


def fem_spec() -> BridgeSpec:
    """3 节点 / 2 单元；右端 dof2 指定位移，dof1/dof3 仍约束。"""
    return BridgeSpec(
        title="sdsp_settlement",
        nodes=[NodeDef(id=1, x=0.0, y=0.0),
               NodeDef(id=2, x=L / 2, y=0.0),
               NodeDef(id=3, x=L, y=0.0)],
        elements=[ElemDef(id=1, type_id=1, n1=1, n2=2),
                  ElemDef(id=2, type_id=1, n1=2, n2=3)],
        elem_types=[ElemTypeDef(id=1, A=A, I=I, WT=I / (H / 2),
                                WB=I / (H / 2), H=H, mat=1)],
        materials=[MaterialDef(id=1, E=E, alpx=1.2e-5, dens=0.0)],
        boundaries=[BoundaryDef(node=1, dofs="1-3"),
                    BoundaryDef(node=3, dofs="1"),
                    BoundaryDef(node=3, dofs="2", value=D_FEM),
                    BoundaryDef(node=3, dofs="3")],
        gravity=0.0,
    )


def fem_reference() -> dict:
    out_dir = ROOT / "out" / "sdsp_guard"
    res = solve_2d(fem_spec(), out_dir=out_dir,
                   dat_name="sdsp_settlement.dat", timeout=60)
    d = parse_fem_result(Path(res.dat_path).with_suffix(".result"))
    return {
        "v": {str(n): d["disp"][n]["v"] for n in (1, 2, 3)},
        "rot": {str(n): d["disp"][n]["rot"] for n in (1, 2, 3)},
        "fy": {str(n): d["reaction"].get((n, 2), 0.0) for n in (1, 3)},
        "moment": {str(n): d["reaction"].get((n, 3), 0.0) for n in (1, 3)},
        "fx": {str(n): d["reaction"].get((n, 1), 0.0) for n in (1, 3)},
        "dat": str(res.dat_path),
    }


def table(api: MidasAPI, ttype: str, comps: list[str]) -> list[dict]:
    arg = {
        "TABLE_NAME": "cmp", "TABLE_TYPE": ttype,
        "STYLES": {"FORMAT": "Scientific", "PLACE": 12},
        "LOAD_CASE_NAMES": [LC + "(ST)"], "COMPONENTS": comps,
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


def build_and_run(api: MidasAPI) -> dict:
    # 前一份文档可能已修改但未命名；先 API 保存，避免 /doc/new 弹「另存为」卡死。
    api.post("/doc/saveas", {"Argument": str(ROOT / "out" / "sdsp_prev.mcb")})
    api.post("/doc/new", {})

    api.post("/db/MATL", {"Assign": {"1": {
        "TYPE": "USER", "NAME": "SDSP_MAT", "HE_SPEC": 0, "HE_COND": 0,
        "THMAL_UNIT": "C", "PLMT": 0, "P_NAME": "", "bMASS_DENS": False,
        "DAMP_RAT": 0,
        "PARAM": [{"P_TYPE": 2, "ELAST": E, "POISN": 0.3,
                   "THERMAL": 1.2e-5, "DEN": 0.0, "MASS": 0.0}],
    }}})
    api.post("/db/SECT", {"Assign": {"1": {
        "SECTTYPE": "VALUE", "SECT_NAME": "SDSP_SEC", "CALC_OPT": False,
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
    # Midas 7 位约束：DX,DY,DZ,RX,RY,RZ,RW；两支座全约束，DOF7 不用。
    api.post("/db/CONS", {"Assign": {
        str(n): {"ITEMS": [{"ID": 1, "CONSTRAINT": "1111110"}]}
        for n in (1, 3)
    }})
    api.post("/db/STLD", {"Assign": {"1": {
        "NAME": LC, "TYPE": "D", "DESC": "specified support displacement",
    }}})
    # VALUES 顺序 [Dx, Dy, Dz, Rx, Ry, Rz]，只有 Dz 打开 OPT_FLAG。
    vals = [{"OPT_FLAG": k == 2, "DISPLACEMENT": D_MIDAS if k == 2 else 0.0}
            for k in range(6)]
    api.post("/db/SDSP", {"Assign": {"3": {"ITEMS": [{
        "ID": 1, "LCNAME": LC, "GROUP_NAME": "", "VALUES": vals,
    }]}}})

    mcb = ROOT / "out" / f"midas_{LC.lower()}.mcb"
    mcb.parent.mkdir(parents=True, exist_ok=True)
    api.post("/doc/saveas", {"Argument": str(mcb)})
    st, data = api.post("/doc/anal", {}, timeout=240)
    if "error" in data:
        raise RuntimeError(f"anal: {str(data['error'])[:300]}")

    disp = _by_node(table(api, "DISPLACEMENTG",
                          ["Node", "Load", "DX", "DY", "DZ", "RX", "RY", "RZ"]))
    reac = _by_node(table(api, "REACTIONG",
                          ["Node", "Load", "FX", "FY", "FZ", "MX", "MY", "MZ"]))
    return {"mcb": str(mcb), "disp": disp, "reac": reac,
            "sdsp_db": api.get("SDSP")["data"]}


def close(a: float, b: float) -> bool:
    return abs(a - b) <= ATOL + RTOL * max(abs(a), abs(b))


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "out" / "midas_sdsp_result.json"))
    args = ap.parse_args()

    th = theory()
    fem = fem_reference()
    api = MidasAPI()
    md = build_and_run(api)

    m_v = {n: float(r["DZ"]) for n, r in md["disp"].items()}
    m_rot = {n: float(r["RY"]) for n, r in md["disp"].items()}
    m_fz = {n: float(r["FZ"]) for n, r in md["reac"].items()}
    m_my = {n: float(r["MY"]) for n, r in md["reac"].items()}
    m_fx = {n: float(r["FX"]) for n, r in md["reac"].items()}

    pairs = [
        (m_v["2"], -fem["v"]["2"]),
        (m_rot["2"], fem["rot"]["2"]),
        *((m_fz[n], -fem["fy"][n]) for n in ("1", "3")),
        *((m_my[n], fem["moment"][n]) for n in ("1", "3")),
    ]
    checks = [
        ("FEM 跨中位移=解析", close(fem["v"]["2"], th["v_mid_m"])),
        ("Midas 跨中位移=解析", close(abs(m_v["2"]), th["v_mid_m"])),
        ("Midas 跨中位移=-FEM", close(m_v["2"], -fem["v"]["2"])),
        ("FEM 跨中转角=解析", close(fem["rot"]["2"], th["theta_mid_rad"])),
        ("Midas 跨中转角=解析", close(m_rot["2"], th["theta_mid_rad"])),
        ("Midas 跨中转角=FEM", close(m_rot["2"], fem["rot"]["2"])),
        ("FEM 端竖向反力=解析", all(
            close(abs(v), th["force_N"]) for v in fem["fy"].values())),
        ("Midas 端竖向反力=解析", all(
            close(abs(v), th["force_N"]) for v in m_fz.values())),
        ("Midas 端竖向反力=-FEM", all(
            close(m_fz[n], -fem["fy"][n]) for n in ("1", "3"))),
        ("FEM 端反力矩=解析", all(
            close(abs(v), th["moment_Nm"]) for v in fem["moment"].values())),
        ("Midas 端反力矩=解析", all(
            close(abs(v), th["moment_Nm"]) for v in m_my.values())),
        ("Midas 端反力矩=FEM", all(
            close(m_my[n], fem["moment"][n]) for n in ("1", "3"))),
        ("指定位移节点实测=给定", close(m_v["3"], D_MIDAS)
         and close(m_v["1"], 0.0)),
        ("沉降不产生轴力", all(abs(v) <= ATOL for v in
                            list(fem["fx"].values()) + list(m_fx.values()))),
        ("Midas SDSP 段写入", bool(md["sdsp_db"]) and "DZ" not in str(md["sdsp_db"])
         and "DISPLACEMENT" in str(md["sdsp_db"])),
    ]
    worst = max((abs(a - b) / max(abs(a), abs(b), 1.0)
                 for a, b in pairs), default=0.0)
    result = {
        "case": CASE,
        "ok": all(ok for _, ok in checks),
        "checks": len(checks),
        "bad": sum(1 for _, ok in checks if not ok),
        "theory": th,
        "fem": fem,
        "midas": {"DZ": m_v, "RY": m_rot, "FZ": m_fz, "MY": m_my, "FX": m_fx,
                  "mcb": md["mcb"]},
        "mapping": {"DZ_midas": "-v_fem", "RY_midas": "rot_fem",
                    "FZ_midas": "-Fy_fem", "MY_midas": "M_fem(dof3)",
                    "load_case_in_table": LC, "load_case_in_request": LC + "(ST)"},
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
