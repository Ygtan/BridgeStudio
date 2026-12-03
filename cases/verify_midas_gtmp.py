#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""梯度温度 FEM↔Midas 专项守卫（离线可读；有证据时锁定真跑值）。

不调用 Midas API：CI 只检查导出口径、解析锚点与脚本存在性；
本机 `midas_compare_gtmp.py` 生成的 out/midas_gtmp_result.json 存在时，
额外锁定 11 项逐值检查全绿、两家数值与解析值逐位一致。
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

from midas_compare_gtmp import (A, ALPHA, DT, E, H, I, L, CASE,  # noqa: E402
                                fem_spec, theory)

EVIDENCE = ROOT / "out" / "midas_gtmp_result.json"
LIVE = ROOT / "midas_compare_gtmp.py"


def close(a: float, b: float, rtol: float = 1e-12) -> bool:
    return math.isclose(a, b, rel_tol=rtol, abs_tol=1e-12)


def main() -> int:
    th = theory()
    checks: list[tuple[str, bool]] = []

    checks.append(("解析 δ=αΔTL²/(8h)", close(th["delta_m"], 0.003)))
    checks.append(("解析 θ=αΔTL/(2h)", close(th["theta_rad"], 0.0012)))
    checks.append(("解析 M=EIαΔT/h", close(th["moment_Nm"], 4800.0)))
    checks.append(("解析自洽 EIαΔT/h",
                   close(th["moment_Nm"], E * I * ALPHA * DT / H)))

    # 内核该段用 parseRange：逗号列表会被 std::stoi 静默截成首单元。
    # BridgeSpec 必须在导出侧展开成逐单元行，否则第二单元漏载。
    for fixed in (False, True):
        dat = fem_spec(fixed=fixed).to_dat()
        tag = "固端" if fixed else "简支"
        checks.append((f"{tag} 逐单元温度两行",
                       dat.count(f"GRADIENT {DT:.6g}") == 2))
        checks.append((f"{tag} 无逗号温度列表",
                       "1,2 GRADIENT" not in dat))
        checks.append((f"{tag} 默认不含均匀温度", "*TEMPERATURE" not in dat))

    checks.append(("对拍脚本存在", LIVE.is_file()))

    if EVIDENCE.exists():
        ev = json.loads(EVIDENCE.read_text(encoding="utf-8"))
        checks.append(("证据算例名", ev.get("case") == CASE))
        checks.append(("证据 11 项全绿",
                       ev.get("checks") == 11 and ev.get("bad") == 0
                       and bool(ev.get("ok"))
                       and all(ev.get("detail", {}).values())))
        checks.append(("证据最差误差为 0",
                       float(ev.get("worst_rel", 1.0)) <= 1e-12))
        checks.append(("证据解析值一致",
                       all(close(float(ev["theory"][k]), v)
                           for k, v in th.items())))
        checks.append(("证据坐标映射",
                       ev.get("mapping") == {"DZ_midas": "-v_fem",
                                             "RY_midas": "rot_fem",
                                             "MY_midas": "M_fem(dof3)"}))
        fem, mid = ev.get("fem", {}), ev.get("midas", {})
        checks.append(("FEM 跨中位移", close(abs(float(fem.get("simple_v_mid"))),
                                          th["delta_m"])))
        checks.append(("Midas 跨中位移", close(
            abs(float(mid.get("simple", {}).get("DZ_mid"))), th["delta_m"])))
        checks.append(("Midas=-FEM 跨中", close(
            float(mid.get("simple", {}).get("DZ_mid")),
            -float(fem.get("simple_v_mid")))))
        checks.append(("两端固端反力矩解析",
                       all(close(abs(float(v)), th["moment_Nm"])
                           for v in fem.get("fixed_moment", {}).values())
                       and all(close(abs(float(v)), th["moment_Nm"])
                               for v in mid.get("fixed", {})
                               .get("MY", {}).values())))
    else:
        checks.append(("Midas 真跑证据 SKIP（本地文件缺失）", True))

    bad = [name for name, ok in checks if not ok]
    if bad:
        print("FAIL verify_midas_gtmp:", ", ".join(bad))
        return 1
    print(f"PASS verify_midas_gtmp: {len(checks)}/{len(checks)} "
          "梯度温度导出、解析锚点与可选 Midas 11 项真跑证据均通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
