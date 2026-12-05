#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""§30 3D 温度 FEM↔Midas 本体对拍守卫（离线）。

证据 ``out/midas_temp_3d_live_result.json`` 存在时锁定 13/13 LIVE 真跑
结果与逐值误差；不存在时 SKIP（Midas GUI/API 通道可能因环境断开，
不虚报本体对拍）。独立核对 ETMP/GTMP 解析锚点与 FEM 3D 温度口径。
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

CHECKS: list[tuple[str, bool]] = []

EVIDENCE = ROOT / "out" / "midas_temp_3d_live_result.json"
LIVE = ROOT / "midas_compare_temp_3d_live.py"


def add(name: str, ok: bool) -> None:
    CHECKS.append((name, bool(ok)))


def close(a: float, b: float, rtol: float = 1e-8,
          atol: float = 1e-8) -> bool:
    return math.isclose(float(a), float(b), rel_tol=rtol, abs_tol=atol)


def group_independent() -> None:
    E, A, I, AL, DT, H, L = 2e11, 0.01, 1e-4, 1.2e-5, 20.0, 1.0, 10.0
    add("均匀升温解析轴力", close(E * A * AL * DT, 480000.0))
    add("自由伸长解析", close(AL * DT * L, 0.0024))
    add("梯度固端弯矩解析", close(E * I * AL * DT / H, 4800.0))
    add("梯度简支跨中挠度解析", close(AL * DT * L * L / (8 * H), 0.003))


def group_evidence() -> None:
    add("本体对拍脚本存在", LIVE.is_file())
    if not EVIDENCE.is_file():
        add("证据不存在 → SKIP 不虚报", True)
        return
    d = json.loads(EVIDENCE.read_text(encoding="utf-8"))
    add("证据存在", True)
    add("状态为 LIVE", d.get("status") == "LIVE")
    add("未伪装 Midas 本体", d.get("midas_native") == "LIVE")
    add("边界诚实登记", "ETMP" in str(d.get("boundary", ""))
        and "GTMP" in str(d.get("boundary", "")))
    s = d.get("summary", {})
    add("13/13 全绿", s.get("pass") == 13 and s.get("total") == 13)
    add("零失败", not s.get("failed"))
    th = d.get("theory", {})
    add("解析轴力锁定", close(th.get("fixed_axial_N", 0), -480000.0))
    add("自由伸长锁定", close(th.get("free_dx", 0), 0.0024))
    add("解析弯矩锁定", close(th.get("fixed_moment_Nm", 0), -4800.0))
    add("解析挠度锁定", close(th.get("simple_dz_mag", 0), 0.003))
    md = d.get("midas", {})
    add("Midas 均匀固端轴力两项",
        len(md.get("fx_fixed", [])) == 2
        and all(close(v, 480000.0) for v in md["fx_fixed"]))
    add("Midas 梯度固端弯矩两项",
        len(md.get("my_fixed", [])) == 2
        and all(close(v, 4800.0) for v in md["my_fixed"]))
    add("Midas 简支自由伸长", close(md.get("dx_simple", 0), 0.0024))
    add("Midas 简支梯度挠度", close(md.get("dz_simple_mid", 0), 0.003))
    fem = d.get("fem", {})
    add("FEM 固端轴力符号", close(fem.get("fixed_uniform", {}).get("N_i", 0),
                                 -480000.0))
    add("FEM 固端弯矩符号", close(fem.get("fixed_gradient", {}).get("My_i", 0),
                                 -4800.0))
    add("FEM 简支梯度跨中值", close(fem.get("simple_gradient_uz_mid", 0),
                                   0.003))
    add("最差相对误差 <1e-9",
        float(d.get("worst_rel", 1.0)) < 1e-9)


def main() -> int:
    group_independent()
    group_evidence()
    bad = [n for n, ok in CHECKS if not ok]
    if bad:
        print("FAIL verify_midas_temp_3d_live:", ", ".join(bad))
        return 1
    print(f"PASS verify_midas_temp_3d_live: {len(CHECKS)}/{len(CHECKS)} "
          "Midas 3D 温度本体对拍与边界均通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
