#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""支座指定位移 FEM↔Midas 专项守卫（离线可读；有证据时锁定真跑值）。

不调用 Midas API：CI 只检查 `*BOUNDARY` 指定位移导出、解析锚点与脚本存在性；
本机 `midas_compare_sdsp.py` 生成的 out/midas_sdsp_result.json 存在时，
额外锁定 15 项逐值检查全绿与两家数值对解析值的偏差。
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
for p in (ROOT, HERE):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from bridge_spec import BoundaryDef  # noqa: E402
from midas_compare_sdsp import (CASE, D_FEM, D_MIDAS, E, I, L,  # noqa: E402
                                fem_spec, theory)

EVIDENCE = ROOT / "out" / "midas_sdsp_result.json"
LIVE = ROOT / "midas_compare_sdsp.py"


def close(a: float, b: float, rtol: float = 1e-12) -> bool:
    return math.isclose(a, b, rel_tol=rtol, abs_tol=1e-12)


def main() -> int:
    th = theory()
    checks: list[tuple[str, bool]] = []

    checks.append(("解析跨中位移 Δ/2", close(th["v_mid_m"], 0.005)))
    checks.append(("解析跨中转角 1.5Δ/L", close(th["theta_mid_rad"], 0.0015)))
    checks.append(("解析端反力 12EIΔ/L³", close(th["force_N"], 2400.0)))
    checks.append(("解析端反力矩 6EIΔ/L²", close(th["moment_Nm"], 12000.0)))
    checks.append(("解析自洽 Δ=E I 口径",
                   close(th["moment_Nm"], 6.0 * E * I * D_FEM / L ** 2)))
    checks.append(("FEM/Midas 位移符号相反", close(D_MIDAS, -D_FEM)))

    dat = fem_spec().to_dat()
    checks.append(("指定位移写进 BOUNDARY", f"3 2 {D_FEM:.6g}" in dat))
    checks.append(("同节点其余 dof 仍约束",
                   "3 1 0" in dat and "3 3 0" in dat))
    checks.append(("指定位移不改温度段", "*TEMPERATURE" not in dat
                   and "*ELEMENT_TEMPERATURE" not in dat))
    # 默认零污染：value=0 时与既有算例逐字同格式，不新增字段。
    clean = fem_spec()
    clean.boundaries = [b if b.node != 3 else BoundaryDef(node=3, dofs=b.dofs)
                        for b in clean.boundaries]
    checks.append(("默认无沉降输出 0", "3 2 0" in clean.to_dat()
                   and "3 2 0.01" not in clean.to_dat()))

    checks.append(("对拍脚本存在", LIVE.is_file()))

    if EVIDENCE.exists():
        ev = json.loads(EVIDENCE.read_text(encoding="utf-8"))
        checks.append(("证据算例名", ev.get("case") == CASE))
        checks.append(("证据 15 项全绿",
                       ev.get("checks") == 15 and ev.get("bad") == 0
                       and bool(ev.get("ok"))
                       and all(ev.get("detail", {}).values())))
        checks.append(("证据误差 ≤1e-6",
                       float(ev.get("worst_rel", 1.0)) <= 1e-6))
        checks.append(("证据解析值一致",
                       all(close(float(ev["theory"][k]), v)
                           for k, v in th.items())))
        mp = ev.get("mapping", {})
        checks.append(("证据坐标映射",
                       mp.get("DZ_midas") == "-v_fem"
                       and mp.get("RY_midas") == "rot_fem"
                       and mp.get("FZ_midas") == "-Fy_fem"
                       and mp.get("MY_midas") == "M_fem(dof3)"
                       and mp.get("load_case_in_request") == "SETTLE(ST)"))
        fem, mid = ev.get("fem", {}), ev.get("midas", {})
        checks.append(("FEM 跨中位移=解析",
                       close(float(fem.get("v", {}).get("2")), th["v_mid_m"])))
        checks.append(("Midas 跨中位移=-FEM", close(
            float(mid.get("DZ", {}).get("2")),
            -float(fem.get("v", {}).get("2")), rtol=1e-6)))
        checks.append(("Midas 端反力/反力矩=解析",
                       all(close(abs(float(v)), th["force_N"], rtol=1e-6)
                           for v in mid.get("FZ", {}).values())
                       and all(close(abs(float(v)), th["moment_Nm"], rtol=1e-6)
                               for v in mid.get("MY", {}).values())))
        checks.append(("FEM 端反力/反力矩=解析",
                       all(close(abs(float(v)), th["force_N"])
                           for v in fem.get("fy", {}).values())
                       and all(close(abs(float(v)), th["moment_Nm"])
                               for v in fem.get("moment", {}).values())))
    else:
        checks.append(("Midas 真跑证据 SKIP（本地文件缺失）", True))

    bad = [name for name, ok in checks if not ok]
    if bad:
        print("FAIL verify_midas_sdsp:", ", ".join(bad))
        return 1
    print(f"PASS verify_midas_sdsp: {len(checks)}/{len(checks)} "
          "指定位移导出、解析锚点与可选 Midas 15 项真跑证据均通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
