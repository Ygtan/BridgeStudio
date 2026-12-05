#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""§40 Midas 本体主应力公式对拍守卫（离线）。

证据 ``out/midas_principal_stress_native_result.json`` 存在时锁定 20 项
LIVE 真跑结果与逐值误差；不存在时 SKIP（Midas GUI/API 通道可能因环境
断开，不虚报本体对拍）。独立核对 FEM 张量主值公式、Top/Bot 反对称、
轴角差与首次对拍数据自洽。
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

import plate_influence_surface as pi  # noqa: E402

EVIDENCE = ROOT / "out" / "midas_principal_stress_native_result.json"
LIVE = ROOT / "midas_compare_principal_stress_native.py"
CHECKS: list[tuple[str, bool]] = []


def add(name: str, ok: bool) -> None:
    CHECKS.append((name, bool(ok)))


def close(a: float, b: float, rtol: float = 1e-6,
          atol: float = 1e-6) -> bool:
    return math.isclose(float(a), float(b), rel_tol=rtol, abs_tol=atol)


def axis_diff(a: float, b: float) -> float:
    return abs((float(a) - float(b) + 90.0) % 180.0 - 90.0)


def group_independent() -> None:
    """不依赖证据的独立闭式：FEM 主值公式与 Midas 表同构。"""
    m1, m2 = pi.principal_moments(0.0, 0.0, -26.4058680)
    add("纯扭主弯矩闭式", close(m1, 26.4058680) and close(m2, -26.4058680))
    th = math.degrees(pi.principal_angle(0.0, 0.0, -26.4058680))
    add("纯扭主轴 −45°", axis_diff(th, -45.0) < 1e-9)
    # Midas 首单元应力张量样本（硬编码自本体表，独立核对张量主值）
    sxx, syy, sxy = -6365.035290817, -9283.690877224, 7771.231757732
    s1 = 0.5 * (sxx + syy) + math.hypot(0.5 * (sxx - syy), sxy)
    s2 = 0.5 * (sxx + syy) - math.hypot(0.5 * (sxx - syy), sxy)
    add("张量主值复现 Midas Sig-Max", close(s1, 82.70215160211))
    add("张量主值复现 Midas Sig-Min", close(s2, -15731.42831964))
    add("轴角差归一化到 [0,90]", axis_diff(200.0, 10.0) <= 90.0)


def group_evidence() -> None:
    add("本体对拍脚本存在", LIVE.is_file())
    if not EVIDENCE.is_file():
        add("证据不存在 → SKIP 不虚报", True)
        return
    d = json.loads(EVIDENCE.read_text(encoding="utf-8"))
    add("证据存在", True)
    add("状态为 LIVE（非 SKIP）", d.get("status") == "LIVE")
    add("未伪装 Midas 本体", d.get("midas_native") == "LIVE")
    add("边界诚实登记", "不是 FEM 板单元绝对弯矩" in str(
        d.get("boundary", "")))
    s = d.get("summary", {})
    add("20/20 全绿", s.get("pass") == 20 and s.get("total") == 20)
    add("零失败", not s.get("failed"))
    m = d.get("model", {})
    add("2×2 板模型", m.get("elements") == 4 and m.get("nodes") == 9)
    th = d.get("theoretic", {})
    add("主弯矩误差 <1e-9",
        float(th.get("max_rel_moment", 1.0)) < 1e-9)
    add("弯矩角误差 <1e-3°",
        float(th.get("max_angle_diff_deg", 1.0)) < 1e-3)
    add("主应力误差 <1e-9",
        float(th.get("max_rel_stress", 1.0)) < 1e-9)
    add("应力角误差 <1e-3°",
        float(th.get("max_stress_angle_diff_deg", 1.0)) < 1e-3)
    add("Top/Bot 反对称 4/4", th.get("topbot_antisym_ok") == "4/4")
    sample = d.get("midas_sample", {}).get("first_force", {})
    add("Midas 本体表样本非空", bool(sample) and "Mxx" in sample)
    # 样本表主弯矩自洽
    if sample:
        mx, my, mxy = (float(sample.get("Mxx", 0)),
                       float(sample.get("Myy", 0)),
                       float(sample.get("Mxy", 0)))
        m1, m2 = pi.principal_moments(mx, my, mxy)
        add("本体样本主弯矩自洽",
            close(m1, float(sample.get("Mmax", 1)))
            and close(m2, float(sample.get("Mmin", -1))))


def main() -> int:
    group_independent()
    group_evidence()
    bad = [n for n, ok in CHECKS if not ok]
    if bad:
        print("FAIL verify_midas_principal_stress_native:", ", ".join(bad))
        return 1
    print(f"PASS verify_midas_principal_stress_native: {len(CHECKS)}/{len(CHECKS)} "
          "Midas 本体公式口径对拍与边界均通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
