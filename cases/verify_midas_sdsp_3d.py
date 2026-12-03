#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""3D 支座指定位移 FEM↔Midas 专项守卫（离线可读；有证据时锁定真跑值）。

不调用 Midas API：CI 检查 `*BOUNDARY` 指定位移导出、解析锚点与脚本存在性；
本机 `midas_compare_sdsp_3d.py` 生成的 out/midas_sdsp3d_result.json 存在时，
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

from midas_compare_sdsp_3d import (CASE, D, E, I, L,  # noqa: E402
                                   fem_model, theory)

EVIDENCE = ROOT / "out" / "midas_sdsp3d_result.json"
LIVE = ROOT / "midas_compare_sdsp_3d.py"


def close(a: float, b: float, rtol: float = 1e-12) -> bool:
    return math.isclose(a, b, rel_tol=rtol, abs_tol=1e-12)


def main() -> int:
    th = theory()
    checks: list[tuple[str, bool]] = []

    checks.append(("解析跨中位移 Δ/2", close(th["uz_mid_m"], 0.005)))
    checks.append(("解析跨中转角幅值 1.5Δ/L",
                   close(th["rot_mid_rad"], 0.0015)))
    checks.append(("解析端剪力 12EIΔ/L³", close(th["shear_N"], 2400.0)))
    checks.append(("解析端弯矩 6EIΔ/L²", close(th["moment_Nm"], 12000.0)))
    checks.append(("解析自洽", close(th["moment_Nm"],
                                  6.0 * E * I * D / L ** 2)))

    dat = fem_model().to_dat()
    checks.append(("指定位移写进 BOUNDARY", f"3 3 {D:.6g}" in dat))
    checks.append(("同节点其余 dof 仍约束",
                   "3 1-2" in dat and "3 4-6" in dat))
    checks.append(("固定端保持零值", "1 1-6" in dat))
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
        checks.append(("3D 坐标映射",
                       mp.get("DZ_midas") == "UZ_fem"
                       and mp.get("RY_midas") == "ROTY_fem"
                       and mp.get("Shear-z_midas") == "-Vz_fem"
                       and mp.get("Moment-y_midas") == "-My_fem"))
        fem, mid = ev.get("fem", {}), ev.get("midas", {})
        checks.append(("FEM 跨中位移/转角=解析", close(
            abs(float(fem.get("uz", {}).get("2"))), th["uz_mid_m"])
            and close(abs(float(fem.get("rot", {}).get("2"))),
                      th["rot_mid_rad"])))
        checks.append(("Midas 跨中=FEM", close(
            float(mid.get("DZ", {}).get("2")),
            float(fem.get("uz", {}).get("2")), rtol=1e-6)
            and close(float(mid.get("RY", {}).get("2")),
                      float(fem.get("rot", {}).get("2")), rtol=1e-6)))
        checks.append(("两家 I 端剪力/弯矩=解析",
                       all(close(abs(float(v)), th["shear_N"], rtol=1e-6)
                           for v in (fem.get("shear_i"),
                                     mid.get("Shear_z_I")))
                       and all(close(abs(float(v)), th["moment_Nm"], rtol=1e-6)
                               for v in (fem.get("moment_i"),
                                         mid.get("Moment_y_I")))))
    else:
        checks.append(("Midas 真跑证据 SKIP（本地文件缺失）", True))

    bad = [name for name, ok in checks if not ok]
    if bad:
        print("FAIL verify_midas_sdsp_3d:", ", ".join(bad))
        return 1
    print(f"PASS verify_midas_sdsp_3d: {len(checks)}/{len(checks)} "
          "3D 指定位移导出、解析锚点与可选 Midas 15 项真跑证据均通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
