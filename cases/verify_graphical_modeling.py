#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""图形建模基础层守卫：模型树、捕捉、钢束绘制与施工阶段动画。"""
from __future__ import annotations

import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(("  PASS  " if ok else "  FAIL  ") + name + (f"  [{detail}]" if detail else ""))


def main() -> int:
    import graphical_modeling as gm
    from bridge_spec import (
        BridgeSpec, ElemDef, ElemTypeDef, MaterialDef, NodeDef, Prestress2D,
        Stage2D)

    spec = BridgeSpec(
        title="gm",
        nodes=[NodeDef(id=1, x=0.0, y=0.0), NodeDef(id=2, x=10.0, y=0.0),
               NodeDef(id=3, x=20.0, y=0.0)],
        elem_types=[ElemTypeDef(id=1, kind="BEAM", A=0.4, I=0.02)],
        materials=[MaterialDef(id=1, E=3.45e10, grade="C50", kind="concrete")],
        elements=[ElemDef(id=1, type_id=1, n1=1, n2=2),
                  ElemDef(id=2, type_id=1, n1=2, n2=3)],
        prestresses=[Prestress2D(id=1, elems=[1, 2], P=1e6, E1=0.3, E2=0.3)],
        stages=[Stage2D(id=1, activate=[1], deactivate=[], time=1.0),
                Stage2D(id=2, activate=[2], deactivate=[], time=2.0)],
    )
    tree = gm.model_tree(spec)
    groups = {g["name"]: g["count"] for g in tree["groups"]}
    check("模型树分组与计数准确",
          groups == {"节点": 3, "单元": 2, "材料": 1, "实常数类型": 1,
                     "边界": 0, "钢束": 1, "施工阶段": 2})

    sn = gm.snap(10.12, 0.08, spec, tol=0.25)
    check("节点捕捉吸附到真实节点", sn["kind"] == "node" and sn["id"] == 2,
          str(sn))
    sg = gm.snap(5.1, 0.1, spec, tol=0.25, grid=1.0)
    check("网格捕捉在容差内生效", sg["kind"] == "grid" and sg["x"] == 5.0,
          str(sg))
    sf = gm.snap(5.1, 0.1, spec, tol=0.25)
    check("无节点且无网格时返回 free 不伪造吸附", sf["kind"] == "free")

    ov = gm.tendon_overlay(spec)
    check("钢束折线按显式 E1/E2 重建",
          len(ov) == 1 and len(ov[0]["points"]) == 3
          and ov[0]["offset_source"] == "E1/E2"
          and abs(ov[0]["points"][0][1] - (-0.3)) < 1e-9)

    svg = gm.model_svg(spec, stage=0, selected={"nodes": [2], "elements": [1]})
    check("SVG 含节点/单元可拾取属性",
          'data-node-id="2"' in svg and 'data-elem-id="1"' in svg)
    check("SVG 按阶段着色激活/钝化",
          'data-active="1"' in svg and 'data-active="0"' in svg)
    check("SVG 叠加钢束折线", 'data-tendon-id="1"' in svg)

    anim = gm.stage_animation_html(spec)
    check("阶段动画含滑块与全部阶段帧",
          'type="range"' in anim and '阶段 1' in anim and '阶段 2' in anim
          and '成桥（全部单元）' in anim)
    panel = gm.render_workbench_panel(spec)
    check("工作台面板含模型树与动画",
          "图形建模视图" in panel and "bs-stage-anim" in panel
          and "不替代 Midas 交互式 CAD 前后处理" in panel)

    wb = (ROOT / "ui_workbench.py").read_text(encoding="utf-8")
    if wb.startswith('"""兼容 shim：'):
        # B3c-3：根目录 shim → bridgestudio/{result,report,ui}/ 实现文件
        _target = wb.split("实现已迁至 ", 1)[1].split("（", 1)[0].strip()
        _impl = ROOT / _target
        if _impl.is_file():
            wb = _impl.read_text(encoding="utf-8")
    check("工作台 opt-in 接入图形建模与 PSC 闭环",
          "gm.render_workbench_panel(_model)" in wb
          and "psc_closed_loop" in wb)

    n = len(CHECKS)
    failed = [c for c in CHECKS if not c[1]]
    print(f"\n{n - len(failed)}/{n} 通过")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
