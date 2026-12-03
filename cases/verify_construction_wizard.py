"""守卫：施工工法向导（opt-in 阶段序列参数化，不改内核）。

用法::

    python cases/verify_construction_wizard.py
"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import construction_wizard as cw  # noqa: E402
from bridge_spec import build_beam_bridge  # noqa: E402

OUT = ROOT / "out" / "construction_wizard_guard"
_CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    _CHECKS.append((name, bool(ok), detail))


def main() -> int:
    cases = [
        ("SPAN_2D", dict(span=20.0, n_spans=3, n_elem=12)),
        ("CANTILEVER_2D", dict(main_span=120.0, side_span=40.0, n_cable=4)),
        ("CANTILEVER_3D", dict(main_span=120.0, side_span=40.0,
                               n_cable=4, panel=20.0, n_tower_seg=4)),
        ("ARCH_ERECTION_3D", dict(span=200.0, rise=40.0, n_seg_half=3)),
        ("GRILLAGE_3D", dict(spans=(20.0, 30.0, 20.0), panel=10.0)),
    ]
    plans = {}
    for method, params in cases:
        p = cw.plan(method, **params)
        plans[method] = p
        stages = list(getattr(p.model, "stages", []) or [])
        tabs = p.tables()
        check(f"{method} 生成阶段序列", bool(stages),
              f"{len(stages)} 阶段")
        check(f"{method} 阶段表行数一致",
              len(tabs["stage_plan_table"]["rows"]) == len(stages),
              f"{len(tabs['stage_plan_table']['rows'])} vs {len(stages)}")
        check(f"{method} 阶段表有实际内容",
              all(int(r[1]) + int(r[2]) + int(r[3]) + int(r[4]) + int(r[5]) > 0
                  for r in tabs["stage_plan_table"]["rows"]))
        dat = str(p.model.to_dat())
        check(f"{method} .dat 含 *STAGE", "*STAGE" in dat)

    # 别名与中文入口
    alias = cw.plan("逐跨施工", span=20.0, n_spans=2, n_elem=8)
    check("中文别名归一", alias.method == "SPAN_2D" and len(alias.model.stages) == 2)

    # 负例：不支持的工法必须显式拒绝，不能静默生成一次成桥模型
    for method in ("组合截面阶段激活", "顶推施工", "未知工法"):
        rejected = False
        try:
            cw.plan(method)
        except ValueError:
            rejected = True
        check(f"拒绝不支持工法 {method}", rejected)

    # 零污染：不调用向导时既有建造器默认仍是一次成桥
    plain = build_beam_bridge(span=20.0, n_spans=3, n_elem=12)
    check("既有建造器默认未改", not plain.stages)
    check("边界说明显式登记",
          "MAT/SECT" in cw.SCOPE_NOTE and "ILM/FCM/MSS/FSM" in cw.SCOPE_NOTE)

    # HTML 出口：单文件可读，表头不丢
    hp = plans["SPAN_2D"].write_html(OUT / "span_plan.html")
    txt = hp.read_text(encoding="utf-8")
    check("阶段计划 HTML 出口", hp.is_file() and "施工阶段计划" in txt
          and "激活单元" in txt and "FEM-Eigen" in txt)

    # 可选真跑：2D 逐跨施工同链
    from solve_2d import solve_2d, static_solver_available
    if static_solver_available():
        res = solve_2d(plans["SPAN_2D"].model, out_dir=str(OUT / "solve"),
                       dat_name="wizard.dat", timeout=180)
        check("逐跨施工真跑有内力", bool(res.final_beam))
        check("真跑未污染向导表", len(plans["SPAN_2D"].tables()["stage_plan_table"]["rows"]) == 3)
    else:
        check("2D 内核缺席，真跑跳过", True)

    passed = sum(1 for _, ok, _ in _CHECKS if ok)
    for name, ok, detail in _CHECKS:
        print(("PASS " if ok else "FAIL ") + name + (f" — {detail}" if detail else ""))
    print(f"汇总: {passed}/{len(_CHECKS)} 通过")
    return 0 if passed == len(_CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
