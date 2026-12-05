#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""主应力 σ1/σ2 + θp 方向包络守卫（离线，§39）。

硬编码闭式锚点（不调用真跑脚本）：6M/h²、迹/差不变量、θp 特征方程、
跨 ±90° 边界的 doubling-angle 最小覆盖弧、σ1 控制方向不可代表全场。
``out/midas_principal_stress_result.json`` 存在时锁定 79 项真跑证据。
Midas 主应力本体真跑不可用，本守卫不宣称 FEM≡Midas。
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

import principal_stress_envelope as pe  # noqa: E402

EVIDENCE = ROOT / "out" / "midas_principal_stress_result.json"
LIVE = ROOT / "midas_compare_principal_stress.py"
CHECKS: list[tuple[str, bool]] = []
H = 0.2

# 独立闭式 oracle（硬编码，不从真跑脚本读取）
ORACLE = {
    ("pure_bending",): (150000.0, 30000.0, 0.0, 180000.0, 120000.0),
    ("torsion_pos",): (45000.0, -45000.0, 45.0, 0.0, 90000.0),
    ("torsion_neg",): (45000.0, -45000.0, -45.0, 0.0, 90000.0),
}


def close(a: float, b: float, rtol: float = 1e-9,
          atol: float = 1e-12) -> bool:
    return math.isclose(float(a), float(b), rel_tol=rtol, abs_tol=atol)


def add(name: str, ok: bool) -> None:
    CHECKS.append((name, bool(ok)))


def rejects(fn) -> bool:
    try:
        fn()
    except (ValueError, TypeError):
        return True
    return False


def group_closed_form() -> None:
    cases = {
        "pure_bending": (1000.0, 200.0, 0.0),
        "torsion_pos": (0.0, 0.0, 300.0),
        "torsion_neg": (0.0, 0.0, -300.0),
    }
    for tag, (mx, my, mxy) in cases.items():
        s1, s2, th = pe.stresses_from_components(mx, my, mxy, H)
        tr, diff = pe.stress_invariants(mx, my, mxy, H)
        o1, o2, oth, otr, odiff = ORACLE[(tag,)]
        add(f"{tag} σ1 闭式", close(s1, o1))
        add(f"{tag} σ2 闭式", close(s2, o2))
        add(f"{tag} σ1≥σ2", s1 >= s2)
        add(f"{tag} θp 闭式", close(math.degrees(th), oth, atol=1e-9))
        add(f"{tag} 迹闭式", close(tr, otr, atol=1e-9))
        add(f"{tag} 差闭式", close(diff, odiff))
        add(f"{tag} 特征方程残差",
            abs(pe.direction_residual(mx, my, mxy, th)) < 1e-9)

    # 迹与 Mxy 无关：同 Mx/My 改 Mxy，迹不变
    tr0 = pe.stress_invariants(1000.0, 200.0, 0.0, H)[0]
    tr1 = pe.stress_invariants(1000.0, 200.0, 777.0, H)[0]
    add("迹与 Mxy 无关", close(tr0, tr1))
    add("Mxy≠0 改主方向",
        not close(pe.stresses_from_components(1000.0, 200.0, 777.0, H)[2],
                  0.0, atol=1e-9))
    add("非法厚度拒绝",
        rejects(lambda: pe.stresses_from_components(1.0, 1.0, 1.0, 0.0)))
    add("NaN 弯矩拒绝",
        rejects(lambda: pe.stresses_from_components(math.nan, 0.0, 0.0, H)))
    add("非有限角残差拒绝",
        rejects(lambda: pe.direction_residual(1.0, 1.0, 1.0, math.inf)))


def group_circular() -> None:
    # 89°/91°/−89°：真覆盖弧 2°，朴素 min/max 报 180°
    raw = [math.radians(89.0), math.radians(91.0), math.radians(-89.0)]
    arc = pe.angle_circular_envelope(raw)
    naive_span = max(math.degrees(a) for a in raw) - min(
        math.degrees(a) for a in raw)
    add("跨边界覆盖弧 2°", close(math.degrees(arc["span_rad"]), 2.0,
                              atol=1e-9))
    add("朴素 min/max 报 180°", close(naive_span, 180.0, atol=1e-9))
    add("判为集中", arc["concentrated"])
    add("轴等价圆均值≈90°",
        abs(abs(math.degrees(arc["theta_mean_rad"])) - 90.0) < 0.5)
    add("角度个数=3", arc["n_angles"] == 3)

    arc_t = pe.angle_circular_envelope([math.radians(45.0),
                                        math.radians(-45.0)])
    add("±45° 两轴跨度 90°",
        close(math.degrees(arc_t["span_rad"]), 90.0, atol=1e-9))
    add("±45° 不判集中", not arc_t["concentrated"])
    arc_one = pe.angle_circular_envelope([math.radians(30.0)])
    add("单角判集中", arc_one["concentrated"])
    add("单角跨度为 0", close(arc_one["span_rad"], 0.0, atol=1e-12))

    add("空序列拒绝", rejects(lambda: pe.angle_circular_envelope([])))
    add("非有限角拒绝",
        rejects(lambda: pe.angle_circular_envelope([0.0, math.nan])))
    add("positions 长度不符拒绝",
        rejects(lambda: pe.angle_circular_envelope(
            [0.0, 0.1], positions=[(0.0, 0.0)])))


def group_synthetic() -> None:
    synth = [
        (1000.0, 200.0, 0.0, (0.0, 0.0)),
        (0.0, 0.0, 300.0, (1.0, 1.0)),
        (0.0, 0.0, -300.0, (2.0, 2.0)),
    ]
    r = pe.stress_envelope_from_states(synth, H, min_sigma_fraction=0.0)
    a = r["direction_envelope"]
    add("合成 σ1 max 闭式", close(r["sigma1_max"], 150000.0))
    add("合成 σ2 min 闭式", close(r["sigma2_min"], -45000.0))
    add("σ1 控制位置=(0,0)", r["x_sigma1"] == 0.0 and r["y_sigma1"] == 0.0)
    add("σ2 控制位置≠σ1", r["x_sigma2"] != r["x_sigma1"])
    add("σ1 控制方向 0°",
        close(math.degrees(r["theta_at_sigma1"]), 0.0, atol=1e-9))
    add("合成方向跨度 90°",
        close(math.degrees(a["span_rad"]), 90.0, atol=1e-9))
    add("方向端点含 ±45°",
        any(close(abs(math.degrees(a[k])), 45.0, atol=1e-9)
            for k in ("theta_min_rad", "theta_max_rad")))
    gap = min(abs(math.degrees(r["theta_at_sigma1"])
                  - math.degrees(a[k]))
              for k in ("theta_min_rad", "theta_max_rad"))
    add("σ1 单点方向漏 45°（不可交换）", gap > 40.0)

    r2 = pe.stress_envelope_from_states(synth, H, min_sigma_fraction=0.5)
    add("阈值不改 σ1", close(r2["sigma1_max"], r["sigma1_max"]))
    add("阈值不改 σ2", close(r2["sigma2_min"], r["sigma2_min"]))
    add("阈值记录丢弃",
        r2["direction_envelope"]["n_directions_dropped"] > 0)
    add("阈值越界拒绝",
        rejects(lambda: pe.stress_envelope_from_states(
            synth, H, min_sigma_fraction=1.5)))
    add("负阈值拒绝",
        rejects(lambda: pe.stress_envelope_from_states(
            synth, H, min_sigma_fraction=-0.1)))
    add("空状态拒绝",
        rejects(lambda: pe.stress_envelope_from_states([], H)))
    add("全零应力拒绝",
        rejects(lambda: pe.stress_envelope_from_states(
            [(0.0, 0.0, 0.0)], H)))
    add("状态长度非法拒绝",
        rejects(lambda: pe.stress_envelope_from_states([(1.0, 2.0)], H)))


def group_zero_pollution() -> None:
    from nl_parser import parse_full
    from nl_to_bridge import model_spec_to_bridge
    notes: list[str] = []
    ms = parse_full("40m 两跨连续梁 矩形截面 h=1.2m b=0.6m 车道荷载", notes)
    bspec, _ = model_spec_to_bridge(ms, notes=notes)
    dat = bspec.to_dat()
    pe.stress_envelope_from_states([(1.0, 2.0, 3.0)], H)
    add("合成调用不改 .dat", bspec.to_dat() == dat)
    add("默认 .dat 无主应力段",
        "PRINCIPAL_STRESS" not in dat and "THETA_P" not in dat)
    add("模块无默认导出副作用",
        not any(hasattr(pe, n) for n in ("to_dat", "write_dat", "main")))


def group_evidence() -> None:
    add("真跑脚本存在", LIVE.is_file())
    if not EVIDENCE.is_file():
        add("证据 JSON 存在（无则跳过锁定）", True)
        return
    d = json.loads(EVIDENCE.read_text(encoding="utf-8"))
    s = d.get("summary", {})
    add("证据 JSON 存在", True)
    add("真跑 79/79", s.get("pass") == 79 and s.get("total") == 79)
    add("真跑零失败", not s.get("failed"))
    add("worst_rel < 1e-12", float(s.get("worst_rel", 1.0)) < 1e-12)
    add("Midas 本体未伪装",
        "not claimed" in str(d.get("midas_native", "")))
    th = d.get("theory", {})
    cb = th.get("circular_boundary", {})
    add("证据覆盖弧 2°", close(float(cb.get("cover_span_deg")), 2.0,
                             atol=1e-9))
    add("证据朴素跨度 180°", close(float(cb.get("naive_span_deg")),
                                180.0, atol=1e-9))
    sy = th.get("synthetic", {})
    add("证据 σ1 控制方向 0°",
        close(float(sy.get("theta_at_sigma1_deg")), 0.0, atol=1e-9))
    fem = d.get("fem", {})
    add("证据含真板扫描", fem.get("live", {}).get("n_positions", 0) > 0)
    add("证据含组合扫描", "sigma1_max" in fem.get("combo", {}))


def main() -> int:
    group_closed_form()
    group_circular()
    group_synthetic()
    group_zero_pollution()
    group_evidence()
    bad = [n for n, ok in CHECKS if not ok]
    if bad:
        print("FAIL verify_principal_stress:", ", ".join(bad))
        return 1
    print(f"PASS verify_principal_stress: {len(CHECKS)}/{len(CHECKS)} "
          "σ1/σ2、θp 圆包络、闭式锚点与零污染均通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
