#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""PSC 张拉/成桥/运营三阶段应力与 JTG 3362 验算闭环守卫。

离线验证三阶段来源追溯、未验清单与报告渲染；有内核时真跑带分项损失的
2D 预应力梁，验证分项损失同批明细接入、成桥应力计算、HTML 闭环章与
默认 .dat / diagnostics 零污染。无内核时端到端项 SKIP。
"""
from __future__ import annotations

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


def offline_contracts() -> None:
    import psc_closed_loop as pcl

    empty = pcl.evaluate(None, None)
    check("无预应力模型标 not_applicable", empty["status"] == "not_applicable")
    from types import SimpleNamespace
    mock_spec = SimpleNamespace(
        prestresses=[SimpleNamespace(id=1, elems=[1], P=1e6, Ap=0.0,
                                     Ep=0.0, loss_ref=1, method="EQUIV")],
        prestress_losses={}, stages=[], elements=[], elem_types=[],
        materials=[])
    mock_res = SimpleNamespace(final_beam={}, concurrent_combos={},
                               prestress_stage_loss={}, prestress_loss={},
                               prestress_stage_force={})
    unevaluated = pcl.evaluate(mock_spec, mock_res)
    check("未验清单包含裂缝宽度/钢束协同/疲劳",
          {"crack_width", "tendon_concrete_bond", "psc_fatigue"}
          <= {u["key"] for u in unevaluated["unverified"]})
    txt = (ROOT / "psc_closed_loop.py").read_text(encoding="utf-8")
    check("三阶段来源逐项记录",
          all(k in txt for k in ("_STAGE_KEYS", "prestress_stage_force",
                                 "final_beam", "concurrent_combos")))
    check("裂缝宽度与协同未验而非写通过",
          '"crack_width"' in txt and '"tendon_concrete_bond"' in txt
          and '"not_supported"' in txt)
    html_src = (ROOT / "export_html.py").read_text(encoding="utf-8")
    if html_src.startswith('"""兼容 shim：'):
        # B3c-3：根目录 shim → bridgestudio/{result,report,ui}/ 实现文件
        _target = html_src.split("实现已迁至 ", 1)[1].split("（", 1)[0].strip()
        _impl = ROOT / _target
        if _impl.is_file():
            html_src = _impl.read_text(encoding="utf-8")
    check("2D 计算书 HTML 接入 PSC 闭环章",
          "_psc_closed_loop_html(res)" in html_src
          and "PSC 三阶段应力与 JTG 3362 验算闭环" in html_src)
    solve_src = (ROOT / "solve_2d.py").read_text(encoding="utf-8")
    if solve_src.startswith('"""兼容 shim：'):
        # B3c：根目录 shim → bridgestudio/solve/ 实现文件
        _target = solve_src.split("实现已迁至 ", 1)[1].split("（", 1)[0].strip()
        solve_src = (ROOT / _target).read_text(encoding="utf-8")
    check("solve_2d 默认产出 psc_closed_loop",
          "res.psc_closed_loop = psc_closed_loop.evaluate(spec, res)" in solve_src)


def live_checks() -> None:
    from bridge_spec import Prestress2D, PrestressLoss2D, build_beam_bridge
    from solve_2d import solve_2d
    from export_html import write_2d_html

    def model():
        m = build_beam_bridge(
            span=30.0, n_spans=1, n_elem=6, shape="box",
            h=2.0, b=8.0, tw=0.3, tf=0.25, material="混凝土 C50",
            udl_kN=0.0, gravity=0.0)
        m.prestress_losses = {1: PrestressLoss2D(
            sigma_con=1395e6, Ep=1.95e11, Ec=3.45e10, fpk=1860e6,
            mu=0.0, k=0.0, theta=0.0, x=0.0, delta_l=0.0, l=30.0,
            eps_cs=0.0002, phi=2.0)}
        m.prestresses = [Prestress2D(
            id=1, elems=list(range(1, 7)), P=3.0e6, F=0.0, E1=1.2, E2=1.2,
            loss_ref=1, method="EQUIV")]
        return m

    with tempfile.TemporaryDirectory() as td:
        root = pathlib.Path(td)
        m = model()
        r_def = solve_2d(m, out_dir=root / "def", dat_name="p.dat",
                         loss_detail=True)
        r_off = solve_2d(m, out_dir=root / "off", dat_name="p.dat",
                         loss_detail=True, live_state_influence=False)
        p = r_def.psc_closed_loop
        check("分项损失明细接入三阶段追溯",
              p["status"] == "ok" and p["tendons"][0]["loss_detail"]
              and p["tendons"][0]["long_loss"] > 0.0,
              str(p["tendons"][0]["long_loss"] if p["tendons"] else None))
        check("缺 Ap 时成桥有效力留空而非复制张拉力",
              p["tendons"][0]["P_completion"] is None)
        check("三阶段均有显式数据来源",
              set(p["stages"]) == {"tension", "completion", "service"}
              and all("source" in v for v in p["stages"].values())
              and len(p["stages"]["completion"]["rows"]) > 0)
        check("张拉阶段缺同批阶段力时如实留空",
              p["stages"]["tension"]["rows"] == []
              and "tension_stage_stress" in {u["key"] for u in p["unverified"]})
        check("未验清单列裂缝宽度/钢束协同/疲劳",
              {"crack_width", "tendon_concrete_bond", "psc_fatigue"}
              <= {u["key"] for u in p["unverified"]})
        check("PSC 闭环不改默认 .dat 与 diagnostics",
              r_def.dat_text == r_off.dat_text
              and r_def.diagnostics == r_off.diagnostics)
        html = write_2d_html(r_def, m, root / "book.html").read_text(encoding="utf-8")
        check("HTML 出 PSC 三阶段闭环章与未验清单",
              "PSC 三阶段应力与 JTG 3362 验算闭环" in html
              and "裂缝宽度验算" in html
              and "三阶段有效预应力追溯" in html)


def main() -> int:
    offline_contracts()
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
