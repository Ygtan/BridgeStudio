#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""2D/3D 平行差异显式诊断与 opt-in 对齐守卫（可注册 CI）。

校验：
1. 五类差异主题齐全：输入身份守卫、重力默认、索单元物理、平面约定、阶段荷载语义；
2. 重力默认 2D gy=-9.81 vs 3D g=(0,0,0) 的显式/缺失/不一致判定；
3. 索单元物理（无索 / 可压 / *CABLE_TENSION_ONLY + 2D 非线性）判定；
4. 输入身份违规（重复节点/单元、非有限坐标、*DO 非法）与 *DO 循环体不误报；
5. 平面约定与阶段荷载语义如实标为结构性差异 / 需逐项核对；
6. opt-in 严格守卫 require_aligned(strict=True) 拒绝高危差异；
7. 工作台配置默认零污染、报告接线默认 None 不改既有报告，传入诊断时追加附录。
"""
from __future__ import annotations

import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import dim_parity as dp  # noqa: E402
import workbench_config as wc  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


DAT_2D = """*TITLE
demo2d
*NODE
1 0 0
2 10 0
3 20 0
*ET
1 BEAM
*EN
1 1 2
2 1 3
*MP
1 E=3.45e10 DENS=2500
*GRAVITY
0 -9.81
*BOUNDARY
1 1 1 1
*END
"""

DAT_3D = """*TITLE
demo3d
*NODE
1 0 0 0
2 10 0 0
3 20 0 0
*ET
1 BEAM
*EN
1 1 2
2 1 3
*MP
1 E=3.45e10 DENS=2500
*GRAVITY
0 0 -9.81
*BOUNDARY
1 1 1 1 1 1
*END
"""


def main() -> int:
    rep = dp.diagnose(DAT_2D, DAT_3D)
    check("五类主题齐全",
          tuple(it.topic for it in rep.items) == dp.TOPICS)
    check("显式同重力时 gravity_default 对齐",
          rep.by_topic("gravity_default").status == "aligned",
          rep.by_topic("gravity_default").detail_2d)
    check("无索模型 cable_physics 对齐",
          rep.by_topic("cable_physics").status == "aligned")
    check("输入身份守卫已对齐",
          rep.by_topic("input_identity").status == "aligned")
    check("平面约定如实标为差异",
          rep.by_topic("plane_convention").status == "differs"
          and "2D y" in rep.by_topic("plane_convention").impact)
    check("无阶段时阶段语义对齐",
          rep.by_topic("stage_load_semantics").status == "aligned")

    # ---- 重力默认差异 ----
    g3_missing = DAT_3D.replace("*GRAVITY\n0 0 -9.81\n", "")
    rep_g = dp.diagnose(DAT_2D, g3_missing)
    check("3D 缺 *GRAVITY 时标为差异",
          rep_g.by_topic("gravity_default").status == "differs"
          and "默认 g=(0,0,0)" in rep_g.by_topic("gravity_default").detail_3d)
    check("重力差异属高危",
          any(it.topic == "gravity_default" for it in rep_g.high_risk()))
    rep_g0 = dp.diagnose(DAT_2D.replace("0 -9.81", "0 0"), DAT_3D)
    check("2D 显式零重力与 3D -9.81 不一致",
          rep_g0.by_topic("gravity_default").status == "differs")

    # ---- 索单元物理 ----
    c2 = DAT_2D.replace("*EN\n1 1 2", "*ET\n1 BEAM\n2 CABLE\n*EN\n1 1 2")
    c3 = DAT_3D.replace("*EN\n1 1 2", "*ET\n1 BEAM\n2 CABLE\n*EN\n1 1 2")
    rep_c = dp.diagnose(c2, c3)
    check("两侧均线性 CABLE 标为差异",
          rep_c.by_topic("cable_physics").status == "differs"
          and "可压 TRUSS" in rep_c.by_topic("cable_physics").impact)
    c3_t = c3.replace("*END", "*CABLE_TENSION_ONLY MAX_ITER=30 TOL=1e-8\n*END")
    c2_nl = c2.replace("*END", "*NONLINEAR\n*END")
    rep_ct = dp.diagnose(c2_nl, c3_t)
    check("3D 只受拉 + 2D 非线性标为需 opt-in",
          rep_ct.by_topic("cable_physics").status == "requires_opt_in",
          rep_ct.by_topic("cable_physics").detail_3d)

    # ---- 输入身份违规（含 *DO 循环体不误报） ----
    dup2 = DAT_2D.replace("3 20 0", "2 4 0")
    rep_d = dp.diagnose(dup2, DAT_3D)
    check("重复节点标为 invalid_input",
          rep_d.by_topic("input_identity").status == "invalid_input")
    rep_nf = dp.diagnose(DAT_2D.replace("2 10 0", "2 nan 0"), DAT_3D)
    check("非有限坐标标为 invalid_input",
          rep_nf.by_topic("input_identity").status == "invalid_input")
    do_ok = "*DO I 9001 9003\n*EN I 1 2\n*ENDDO\n"
    rep_do = dp.diagnose(DAT_2D + do_ok, DAT_3D + do_ok)
    check("*DO 循环体 *EN 行不误报",
          rep_do.by_topic("input_identity").status == "aligned",
          rep_do.by_topic("input_identity").detail_2d)
    do_bad = "*DO I 1 200000\n*EN I 1 2\n*ENDDO\n"
    rep_dob = dp.diagnose(DAT_2D, DAT_3D + do_bad)
    check("*DO 超上限标为 invalid_input",
          rep_dob.by_topic("input_identity").status == "invalid_input")

    # ---- 阶段荷载语义 ----
    rep_s1 = dp.diagnose(DAT_2D + "*STAGE 1\n*END\n", DAT_3D)
    check("仅 2D 有阶段标为差异",
          rep_s1.by_topic("stage_load_semantics").status == "differs")
    rep_s2 = dp.diagnose(DAT_2D + "*STAGE 1\n*END\n",
                         DAT_3D + "*STAGE 1\n*STAGE_GRAVITY\n*END\n")
    check("双侧有阶段标为需逐项核对",
          rep_s2.by_topic("stage_load_semantics").status == "requires_opt_in")

    # ---- opt-in 严格守卫 ----
    check("非严格模式只返回说明不拦截",
          len(dp.require_aligned(rep_g, strict=False)) >= 1)
    try:
        dp.require_aligned(rep_g, strict=True)
        check("严格模式拒绝高危差异", False, "未抛异常")
    except dp.ParityViolation as exc:
        check("严格模式拒绝高危差异", "gravity_default" in str(exc))
    try:
        dp.require_aligned(rep, strict=True)
        check("严格模式允许平面结构性差异（仅提示不拦截）", True)
    except dp.ParityViolation as exc:
        check("严格模式允许平面结构性差异（仅提示不拦截）", False, str(exc))

    # ---- 报告结构往返 ----
    md = rep.to_markdown()
    blks = rep.to_blocks()
    check("Markdown 输出含全部主题",
          all(it.topic in md for it in rep.items))
    check("报告块含标题与逐项 bullets",
          blks[0]["type"] == "h1"
          and sum(1 for b in blks if b["type"] == "h2") == len(dp.TOPICS))
    check("as_report 字典往返一致",
          dp.as_report(rep.to_dict()) == rep)

    # ---- 工作台配置与报告默认零污染 ----
    cfg = wc.default_config()
    check("工作台默认关闭维度差异诊断",
          cfg["dimension_parity"] == {"enabled": False, "strict": False})
    check("normalize_config 接受 opt-in 开关",
          wc.normalize_config({"dimension_parity": {"enabled": True,
                                                   "strict": False}})
          ["dimension_parity"]["enabled"] is True)
    try:
        wc.normalize_config({"dimension_parity": {"enabled": "yes"}})
        check("normalize_config 拒绝非布尔开关", False)
    except wc.WorkbenchConfigError:
        check("normalize_config 拒绝非布尔开关", True)
    src3 = (ROOT / "report_3d.py").read_text(encoding="utf-8")
    if src3.startswith('"""兼容 shim：'):
        # B3c-3：根目录 shim → bridgestudio/{result,report,ui}/ 实现文件
        _target = src3.split("实现已迁至 ", 1)[1].split("（", 1)[0].strip()
        _impl = ROOT / _target
        if _impl.is_file():
            src3 = _impl.read_text(encoding="utf-8")
    src2 = (ROOT / "report_2d.py").read_text(encoding="utf-8")
    if src2.startswith('"""兼容 shim：'):
        # B3c-3：根目录 shim → bridgestudio/{result,report,ui}/ 实现文件
        _target = src2.split("实现已迁至 ", 1)[1].split("（", 1)[0].strip()
        _impl = ROOT / _target
        if _impl.is_file():
            src2 = _impl.read_text(encoding="utf-8")
    check("report_3d 默认 None 不改既有报告",
          "parity_report: Any | None = None" in src3
          and "if parity_report is not None:" in src3)
    check("report_2d 默认 None 不改既有报告",
          "parity_report: Any | None = None" in src2
          and "if parity_report is not None:" in src2)
    ui_src = (ROOT / "ui_workbench.py").read_text(encoding="utf-8")
    if ui_src.startswith('"""兼容 shim：'):
        # B3c-3：根目录 shim → bridgestudio/{result,report,ui}/ 实现文件
        _target = ui_src.split("实现已迁至 ", 1)[1].split("（", 1)[0].strip()
        _impl = ROOT / _target
        if _impl.is_file():
            ui_src = _impl.read_text(encoding="utf-8")
    check("工作台 opt-in 接线严格模式与诊断",
          "dim_parity.diagnose" in ui_src
          and "dim_parity.require_aligned" in ui_src
          and '_dp.get("strict")' in ui_src)

    failed = [name for name, ok, _ in CHECKS if not ok]
    for name, ok, detail in CHECKS:
        if not ok:
            print(f"FAIL  {name}  {detail}")
    print(f"\n{len(CHECKS) - len(failed)}/{len(CHECKS)} 2D/3D 平行差异诊断守卫通过")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
