#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""默认并发设计组合守卫（离线契约 + 有内核时真跑 NL02 算例）。

钉死第三方审核「默认设计口径」建议的落地：
  1. `solve_2d` 默认尽力请求完整状态影响线（`live_state_influence=None`），
     产出 G（γ_G 不利 1.2 / 有利 1.0）+ 汽车并发设计组合
     `res.concurrent_combos`；不污染 `.dat` / `.result` / 兼容包络表与
     `res.diagnostics`；
  2. 组合规则的 γ_G 有利/不利分支真实生效（反号恒载反例）；
  3. 2D 应力与承载力 opt-in 在并发状态可用时按逐完整状态验算，
     不拼 N×My×Vz 角点，并标明口径；
  4. 显式 `live_state_influence=True` 仍为硬要求，缺内核/文件直接报错。

无 Windows exe 时真跑部分 SKIP，离线契约与反例全跑，适配云端 CI。
"""

from __future__ import annotations

import math
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from console_utf8 import setup_console  # noqa: E402

setup_console()

import combination  # noqa: E402
import live_state_concurrent as lsc  # noqa: E402
import solve_2d  # noqa: E402
from load_combination import EffectState, combine_state_envelope  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


def offline_contracts() -> None:
    print("\n[1] 离线契约与 γ_G 分支反例")
    import inspect
    sig = inspect.signature(solve_2d.solve_2d)
    p = sig.parameters["live_state_influence"]
    check("solve_2d 默认尽力完整状态影响线", p.default is None, repr(p.default))
    check("Solve2DResult 有 concurrent_combos 字段",
          "concurrent_combos" in solve_2d.Solve2DResult.__dataclass_fields__)
    check("Solve2DResult 有并发表与逐状态入口",
          hasattr(solve_2d.Solve2DResult, "concurrent_combo_tables")
          and hasattr(solve_2d.Solve2DResult, "concurrent_section_states"))
    rules = {r.key: r for r in lsc.DEFAULT_RULES}
    check("三条默认并发规则齐全", set(rules) == {"ultimate", "frequent", "quasi"})
    check("基本组合 γ_G 不利 1.2 / 有利 1.0、γ_Q=1.4",
          rules["ultimate"].permanent_unfavorable == 1.2
          and rules["ultimate"].permanent_favorable == 1.0
          and rules["ultimate"].variable_coefficients == {"Q": 1.4})
    check("频遇/准永久 ψ1=0.7 / ψ2=0.4、γ_G=1.0",
          rules["frequent"].variable_coefficients == {"Q": 0.7}
          and rules["quasi"].variable_coefficients == {"Q": 0.4}
          and rules["frequent"].permanent_unfavorable == 1.0)
    check("兼容包络表仍固定 γ_G=1.2（上界口径不变）",
          combination.ULTIMATE.gamma_g == 1.2
          and "1.2·S_G + 1.4·S_Q" == combination.ULTIMATE.expr)
    check("旧包络表注释仍写明不保证同一车辆位置",
          "不保证六个极值来自同一车辆位置" in combination.BeamCombo.__doc__)

    # γ_G 有利/不利分支反例：恒载负弯矩 -100，活载双向 ±10。
    # 活载 +10（与恒载反向，恒载有利）时最大取 γ_G=1.0：
    #   1.0*(-100) + 1.4*10 = -86（大于 1.2*(-100)+14 = -106）；
    # 活载 -10（与恒载同向，恒载不利）时最小取 γ_G=1.2：
    #   1.2*(-100) - 1.4*10 = -134。
    perm = {"G": [EffectState("G:dead", {"N": 0.0, "My": -100.0, "Vz": 0.0})]}
    var = {"Q": [EffectState("Q:pos", {"N": 0.0, "My": 10.0, "Vz": 0.0}),
                 EffectState("Q:neg", {"N": 0.0, "My": -10.0, "Vz": 0.0})]}
    env = combine_state_envelope(perm, var, rules["ultimate"])
    check("γ_G 有利分支在反号活载下取 1.0",
          abs(env.max_values["My"] - (-86.0)) < 1e-9
          and env.permanent_mode_max["My"] == "favorable"
          and abs(env.permanent_factor_max["My"] - 1.0) < 1e-9,
          f"max={env.max_values['My']:.3g} mode={env.permanent_mode_max['My']}")
    check("γ_G 不利分支在同向活载下取 1.2",
          abs(env.min_values["My"] - (-134.0)) < 1e-9
          and env.permanent_mode_min["My"] == "unfavorable"
          and abs(env.permanent_factor_min["My"] - 1.2) < 1e-9,
          f"min={env.min_values['My']:.3g} mode={env.permanent_mode_min['My']}")

    # 源码级锚点：默认链不写 diagnostics，显式 True 才硬失败。
    s2 = (ROOT / "solve_2d.py").read_text(encoding="utf-8")
    if s2.startswith('"""兼容 shim：'):
        # B3c：根目录 shim → bridgestudio/solve/ 实现文件
        _target = s2.split("实现已迁至 ", 1)[1].split("（", 1)[0].strip()
        s2 = (ROOT / _target).read_text(encoding="utf-8")
    check("默认降级不污染 diagnostics",
          "if strict_live_state:\n" in s2
          and "res.concurrent_combos = (\n" in s2)
    check("显式 True 缺 exe 仍抛 SolverUnavailable2D",
          "if strict_live_state:\n                raise SolverUnavailable2D(" in s2)

    s2d = (ROOT / "strength_2d.py").read_text(encoding="utf-8")
    c2d = (ROOT / "capacity_2d.py").read_text(encoding="utf-8")
    check("应力验算支持并发逐完整状态口径",
          "concurrent_section_states" in s2d and "use_concurrent" in s2d)
    check("承载力验算支持并发逐完整状态口径",
          "concurrent_section_states" in c2d and "use_concurrent" in c2d)


def live_checks() -> None:
    print("\n[2] 真实内核端到端（无 exe 时 SKIP）")
    if solve_2d._find_exe("example_influence.exe") is None:
        print("  SKIP  未找到 example_influence.exe")
        return
    from nl_parser import parse_full
    from nl_to_bridge import model_spec_to_bridge

    notes: list[str] = []
    ms = parse_full("40m 两跨连续梁 矩形截面 h=1.2m b=0.6m 车道荷载", notes)
    spec, _ = model_spec_to_bridge(ms, notes=notes)
    with tempfile.TemporaryDirectory() as td:
        base = Path(td)
        r_def = solve_2d.solve_2d(spec, out_dir=base / "default", dat_name="d.dat")
        r_off = solve_2d.solve_2d(spec, out_dir=base / "off", dat_name="d.dat",
                                  live_state_influence=False)
        check("默认 .dat 与显式关闭逐字节一致", r_def.dat_text == r_off.dat_text)
        check("默认 diagnostics 与显式关闭逐条一致",
              r_def.diagnostics == r_off.diagnostics)
        cc = r_def.concurrent_combos
        check("默认产出并发设计组合", cc.get("status") == "ok",
              f"sections={cc.get('section_count')} states={cc.get('state_count')}")
        check("默认并发组合含三条规则与 γ_G 模式",
              len(cc.get("rules", [])) == 3
              and "permanent_mode_max" in next(iter(cc.get("sections", {}).values()))["ultimate"])
        check("兼容包络表未被替换",
              [c.spec.key for c in r_def.combinations()] == ["ultimate", "frequent", "quasi"])
        tables = r_def.concurrent_combo_tables()
        check("并发组合表三张齐全", set(tables) == {"ultimate", "frequent", "quasi"},
              str(list(tables)))
        sec = next(iter(cc.get("sections", {})))
        eid, end = sec.rsplit(".", 1)
        states = r_def.concurrent_section_states((int(eid), end), "ultimate")
        check("逐完整状态验算接口返回有限 N/My/Vz",
              bool(states) and all(
                  set(s.components) == {"N", "My", "Vz"}
                  and all(math.isfinite(v) for v in s.components.values())
                  for s in states), f"count={len(states or [])}")
        # 并发包络与旧包络上界一致（同号恒载工况，γ_G=1.2 不利控制）
        ult = r_def.combinations()[0]
        env_max = max(abs(v["MyMax"]) for v in ult.rows.values())
        cc_max = max(max(abs(v["max"]["My"]), abs(v["min"]["My"]))
                     for rs in cc["sections"].values() for v in [rs["ultimate"]])
        check("并发极值不超过分量包络上界（数值容差 1e-6）",
              cc_max <= env_max * (1.0 + 1e-6),
              f"concurrent={cc_max:.6g} envelope={env_max:.6g}")
        # 显式 True 的硬要求语义：屏蔽 exe 后必须报错
        # 2026-12-28 B3c-2：solve_2d 已是根 shim，monkey-patch 必须打在
        # 实现模块上（shim re-export 的函数其 __globals__ 属实现模块）
        import bridgestudio.solve.solve_2d as _s2_impl
        orig = _s2_impl._find_exe
        _s2_impl._find_exe = lambda _name: None
        try:
            strict_failed = False
            try:
                solve_2d.solve_2d(spec, out_dir=base / "strict", dat_name="d.dat",
                                  live_state_influence=True)
            except solve_2d.SolverUnavailable2D:
                strict_failed = True
            check("显式 live_state_influence=True 缺 exe 硬失败", strict_failed)
        finally:
            _s2_impl._find_exe = orig


def workflow_guards() -> None:
    print("\n[3] 自然语言推断确认门与 MCT 试算路由")
    app = (ROOT / "app.py").read_text(encoding="utf-8")
    ui3 = (ROOT / "ui_3d.py").read_text(encoding="utf-8")
    if ui3.startswith('"""兼容 shim：'):
        # B3c-3：根目录 shim → bridgestudio/{result,report,ui}/ 实现文件
        _target = ui3.split("实现已迁至 ", 1)[1].split("（", 1)[0].strip()
        _impl = ROOT / _target
        if _impl.is_file():
            ui3 = _impl.read_text(encoding="utf-8")
    mct = (ROOT / "bridgestudio" / "interop" / "mct_io_import.py").read_text(encoding="utf-8")  # 2026-12-28 拆分后断言目标在此
    check("自然语言含推断字段时设置求解门",
          "st.session_state[\"nl_solve_gate\"]" in app
          and "nl_infer_ack" in app
          and "st.session_state.pop(\"nl_infer_ack\", None)" in app)
    check("三个求解按钮均受确认门约束",
          app.count("disabled=not bool(st.session_state.get(\"nl_solve_gate\", True))") == 2
          and "disabled=not bool(st.session_state.get(\"nl_solve_gate\", True))" in ui3)
    check("MCT 试算按模型类型路由而非写死 grillage3d",
          "_detect_kind(imp.model)" in ui3
          and "kind=_kind" in ui3
          and "kind=\"grillage3d\"" not in ui3)
    check("未设刚度 ELASTICLINK 显式降级并写入工程 JSON",
          "可能比 Midas 更柔" in mct and "导入工程 JSON" in mct)
    from solver_3d import detect_kind
    from model_spec_3d import CableBridge3D, ModelSpec3D
    for system, expect in (("", "cable_stayed"), ("EARTH", "suspension")):
        m = ModelSpec3D.model_construct(cable_bridge=CableBridge3D(system=system))
        check(f"detect_kind 路由 {expect}", detect_kind(m) == expect,
              detect_kind(m))
    check("detect_kind 无索桥为 grillage3d",
          detect_kind(ModelSpec3D()) == "grillage3d")


def main() -> int:
    offline_contracts()
    live_checks()
    workflow_guards()
    n = len(CHECKS)
    bad = [c for c in CHECKS if not c[1]]
    print(f"\n{n - len(bad)}/{n} 通过")
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
