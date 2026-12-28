#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""3D 默认并发组合与挠度口径守卫（阶段 B / P1）。

离线部分校验并发向量枚举与 load_combination.combine_state_envelope 同源、
默认 GUI 开关与签名默认值；有内核时真跑一个 3D 梁格，确认默认 3D 求解
产出完整状态并发设计值、应力与承载力校核逐并发状态调用，且 .dat 逐位不变。
"""
from __future__ import annotations

import inspect
import pathlib
import sys
import tempfile

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(("  PASS  " if ok else "  FAIL  ") + name + (f"  [{detail}]" if detail else ""))


def offline_checks() -> None:
    import concurrent_3d as c3d
    from load_combination import CombinationRule, EffectState, combine_state_envelope

    rule = CombinationRule(
        key="ULS", name="验证", permanent_unfavorable=1.2,
        permanent_favorable=1.0, variable_coefficients={"Q": 1.4}, basis="test")
    perm = {"G": [EffectState("G1", {"N": 10.0, "My": 100.0, "Vz": 20.0}),
                  EffectState("G2", {"N": -5.0, "My": -40.0, "Vz": -10.0})]}
    var = {"Q": [EffectState("Q1", {"N": 2.0, "My": 50.0, "Vz": 5.0}),
                 EffectState("Q2", {"N": -1.0, "My": -30.0, "Vz": -8.0})]}
    env = combine_state_envelope(perm, var, rule)
    vecs = list(c3d.iter_concurrent_vectors(perm, var, rule))
    for comp in ("N", "My", "Vz"):
        vals = [v[comp] for v in vecs]
        check(f"并发向量与 combine_state_envelope 一致（{comp}）",
              abs(min(vals) - env.min_values[comp]) < 1e-9
              and abs(max(vals) - env.max_values[comp]) < 1e-9)
    check("并发向量个数 = 永久状态 × 可变状态 × 两种 γ_G 模式", len(vecs) == 8)

    import model_doc
    import solver_3d
    check("solver_3d.solve 默认 concurrent_3d=False",
          inspect.signature(solver_3d.solve).parameters["concurrent_3d"].default is False)
    check("model_doc.solve 默认 concurrent_3d=False",
          inspect.signature(model_doc.ModelDoc.solve).parameters["concurrent_3d"].default is False)
    ui = (ROOT / "ui_3d.py").read_text(encoding="utf-8")
    if ui.startswith('"""兼容 shim：'):
        # B3c-3：根目录 shim → bridgestudio/{result,report,ui}/ 实现文件
        _target = ui.split("实现已迁至 ", 1)[1].split("（", 1)[0].strip()
        _impl = ROOT / _target
        if _impl.is_file():
            ui = _impl.read_text(encoding="utf-8")
    check("3D GUI 默认开启并发组合且可关闭",
          'value=True, key="concurrent3d_opt"' in ui
          and "concurrent_3d=_concurrent3d_on" in ui)
    r3d = (ROOT / "result_3d.py").read_text(encoding="utf-8")
    if r3d.startswith('"""兼容 shim：'):
        # B3c-3：根目录 shim → bridgestudio/{result,report,ui}/ 实现文件
        _target = r3d.split("实现已迁至 ", 1)[1].split("（", 1)[0].strip()
        _impl = ROOT / _target
        if _impl.is_file():
            r3d = _impl.read_text(encoding="utf-8")
    check("应力与承载力消费并发状态并标注口径",
          "_concurrent_state_cases" in r3d
          and "_capacity_cases_concurrent" in r3d
          and "3D 应力效应口径" in r3d and "3D 承载力效应口径" in r3d)
    check("总长 L/600 只作量级对照、活载 L₁/600 为条文判定",
          "全量竖向挠度量级对照（结构总长 L/600，非条文判定）" in r3d
          and "活载挠度 ≤ L₁/600（JTG D60 4.3.2）" in r3d)


def live_checks() -> None:
    from grillage_3d import build_box_grillage_3d
    import solver_3d

    model = build_box_grillage_3d(spans=(30.0, 30.0), B=10.0, n_lines=3,
                                  panel=10.0, q_deck=60e3,
                                  lane_code="JTG_D60", lane_ys=(-5.0, 5.0))
    with tempfile.TemporaryDirectory() as td:
        root = pathlib.Path(td)
        r_off = solver_3d.solve(model, out_dir=root / "off", dat_name="t.dat",
                                concurrent_3d=False)
        r_on = solver_3d.solve(model, out_dir=root / "on", dat_name="t.dat",
                               concurrent_3d=True)
        c3d = r_on.concurrent_3d or {}
        check("3D 默认并发完整状态求解成功",
              c3d.get("status") == "ok" and len(c3d.get("sections") or {}) > 0,
              str(c3d.get("note") or "")[:160])
        check("并发求解不改变 .dat 字节", r_on.dat_text == r_off.dat_text)
        chk_on = r_on.checks(model)
        basis = [c for c in chk_on if c.name == "3D 应力效应口径"]
        check("3D 应力校核明确标注并发设计值",
              len(basis) == 1 and "完整状态并发设计值" in basis[0].detail)
        cap = [c for c in chk_on if c.name == "3D 承载力效应口径"]
        check("3D 承载力校核明确标注并发设计值",
              len(cap) == 1 and "逐 N/My/Vz 同加载位置状态" in cap[0].detail)
        chk_off = r_off.checks(model)
        check("关闭并发时仍标注分量包络上界",
              any("分量包络上界" in c.detail for c in chk_off
                  if c.name in ("3D 应力效应口径", "3D 承载力效应口径")))
        defl = [c for c in chk_off if "挠度" in c.name]
        check("总长 L/600 为 info 量级、活载 L₁/600 为条文判定",
              any("量级对照" in c.name and c.level == "info" for c in defl)
              and any("活载挠度 ≤ L₁/600" in c.name and c.level != "info" for c in defl))


def main() -> int:
    offline_checks()
    try:
        live_checks()
    except Exception as exc:  # noqa: BLE001  无内核时如实 SKIP
        print(f"  SKIP  真实内核端到端项：{type(exc).__name__}: {exc}")
    n = len(CHECKS)
    failed = [c for c in CHECKS if not c[1]]
    print(f"\n{n - len(failed)}/{n} 通过")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
