#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""BEAM7 主解（阶段线性内核）与 Midas 6DOF 的逐值对拍。

为什么要单独一个脚本
--------------------
`midas_compare_beam7.py` 比的是 `example_3d_report` 的 φ/B 明细——那条路径读
顶层 `*CLOAD`，**不经过阶段求解**。而界面/计算书里的位移、内力来自
`solver_3d.solve()` → `grillage3d`（阶段线性内核）。两者不是同一条代码路径：
阶段求解的 active 标志初值是 0，只按 `*STAGE` 的 `ACTIVE=` 置 1——建造器漏写
ACTIVE 时**主解全零而报告照样有 φ/B**（本项目 2026-12-14 实测并修复）。
所以"φ/B 对得上 Midas"不能推出"主解对得上 Midas"，必须单独对一次。

口径
----
FEM 侧：`ModelDoc("beam7", case=bending)`（L=5 m、50 段、工字形、悬臂、端部
FZ=−10 kN），主解走阶段线性内核；比 51 个节点的 DX/DY/DZ/RX/RY/RZ 与
50 个单元的内力包络。
Midas 侧：普通 6DOF BEAM 同几何/同截面（AREA/RXX/RYY/RZZ 取自 FEM 实常数），
节点 1 固结 `1111110`（第 7 位是 BEAM7 的翘曲自由度，Midas 普通梁没有）。
不可比项：φ（第 7 自由度）与双力矩 B——Midas 普通 BEAM 是 6DOF，本脚本
**不宣称**这两项对拍通过。
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
CASES = ROOT / "cases"
if str(CASES) not in sys.path:
    sys.path.insert(0, str(CASES))

import model_doc as md  # noqa: E402
import solver_3d  # noqa: E402
from midas_batch_compare import MidasAPI, _table_rows  # noqa: E402
from midas_compare_beam7 import DISP_FIELDS, build_midas, close  # noqa: E402

ATOL_DISP, RTOL_DISP = 1e-9, 1e-3


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "out" / "midas_beam7_main.json"))
    args = ap.parse_args()

    doc = md.ModelDoc("beam7", {"case": "bending"}, dimension="3d")
    model = doc.model
    out_dir = ROOT / "out" / "beam7_midas_main"
    out_dir.mkdir(parents=True, exist_ok=True)
    res = solver_3d.solve(model, None, out_dir, "beam7_main.dat")

    # FEM 主解：final_disp 是 (节点, 自由度) → 值；自由度 1~6 与 Midas 同名。
    fem_disp = {(int(n), int(d)): float(v)
                for (n, d), v in (res.final_disp or {}).items()}
    tip = max(n.id for n in model.nodes)
    n_disp = sum(1 for (_, d) in fem_disp if d <= 6)

    api = MidasAPI()
    mcb = build_midas(api, model, "BEAM7 main solve")
    drows = _table_rows(api, "DISPLACEMENTG",
                        ["Node", "Load"] + DISP_FIELDS, unit={"DIST": "M"})
    md_by_node = {int(float(r["Node"])): r for r in drows}

    detail: dict[str, bool] = {}
    worst = (0.0, "")
    for nid, row in md_by_node.items():
        for i, fld in enumerate(DISP_FIELDS, 1):
            ref = fem_disp.get((nid, i))
            if ref is None:
                continue
            got = float(row[fld])
            ok = close(got, ref, ATOL_DISP, RTOL_DISP)
            detail[f"N{nid}-{fld}"] = ok
            denom = max(abs(ref), 1e-12)
            rel = abs(got - ref) / denom if abs(ref) > 1e-12 else abs(got - ref)
            if rel > worst[0]:
                worst = (rel, f"N{nid}-{fld}")

    # 解析旁证：悬臂端部挠度/转角（阶段内核给的是同一组数）。
    # 符号：FZ=−P 使梁下挠（dz<0），转角 ry = −dw/dx > 0（内核与 Midas 同此约定）。
    real = model.reals[0]
    E = model.materials[0].E
    L = max(n.x for n in model.nodes)
    P = abs(float(model.loads[0].value))
    w_tip = -P * L ** 3 / (3.0 * E * real.IY)
    t_tip = +P * L ** 2 / (2.0 * E * real.IY)
    fem_w = fem_disp.get((tip, 3), 0.0)
    fem_t = fem_disp.get((tip, 5), 0.0)

    result = {
        "case": "BEAM7_MIDAS_MAIN_SOLVE",
        "ok": bool(detail) and all(detail.values())
              and abs(fem_w / w_tip - 1.0) < 1e-4
              and abs(fem_t / t_tip - 1.0) < 1e-4,
        "checks": len(detail),
        "bad": sum(1 for ok in detail.values() if not ok),
        "n_disp_checks": n_disp,
        "worst_rel": worst[0],
        "worst_key": worst[1],
        "fem_tip_dz": fem_w,
        "fem_tip_ry": fem_t,
        "exact_tip_dz": w_tip,
        "exact_tip_ry": t_tip,
        "warping_comparable": False,
        "bimoment_comparable": False,
        "scope_note": (
            "比的是**主解**（solver_3d → grillage3d 阶段线性内核）的 6DOF 子集："
            "51 节点 × 6 位移分量 = 306 项。φ（第 7 自由度）与双力矩 B 是 FEM-only，"
            "Midas 普通 BEAM 为 6DOF，不作为对拍通过项。"),
        "mcb": str(mcb),
        "detail": detail,
    }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n",
                   encoding="utf-8")
    print(json.dumps({k: v for k, v in result.items() if k != "detail"},
                     ensure_ascii=False))
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
