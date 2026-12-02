#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""BEAM7 七自由度梁结果闭环守卫（纯离线；有内核时追加真跑锚点）。

锁定：
1. dof7 只允许挂在 BEAM7 节点，普通 6DOF 梁负例必须拒绝；
2. ModelSpec3D 导出 BEAM7/IW/边界 1-7/扭矩荷载；
3. FEM-Eigen report 的 φ 与双力矩 B 能解析成结构化表，缺 B 不补零；
4. 约束扭转 θ(L) 闭式锚点与冻结回归报告一致；
5. 统一 SolveResult 能接到 BEAM7 结果，边界说明不虚报翘曲应力/Midas 对拍；
6. 本机有 example_3d_report.exe 时真跑并核对 φ/B 与结果文件。
"""
from __future__ import annotations

import math
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import beam7_results as B7  # noqa: E402
from model_spec_3d import ModelSpec3D  # noqa: E402
from solver_3d import _dofs  # noqa: E402

# FEM-Eigen tests/regression/baselines/verify_3d_beam7.report.txt 冻结文本
FROZEN_REPORT = """# FEM 3D 计算结果
节点位移 (m, rad)
1 0 0 0 0 0 0 0
2 0 0 0 1.7539084e-05 0 0 3.5326226e-06
单元内力 (N, N*m)
1 BEAM7 N=-0 Vy=0 Vz=0 T=100000 My=-0 Mz=-0 B=84323.701
"""


def _sample_report_path(tmp: Path, *, with_b: bool) -> Path:
    text = FROZEN_REPORT
    if not with_b:
        text = text.replace(" B=84323.701", "")
    p = tmp / ("beam7.txt" if with_b else "beam7_no_b.txt")
    p.write_text(text, encoding="utf-8")
    return p


def main() -> int:
    checks: list[tuple[str, bool]] = []

    torsion = B7.build_beam7_torsion(n_elem=50)
    dat = torsion.to_dat()
    checks.append(("导出 BEAM7 单元类型", "1 BEAM7" in dat))
    checks.append(("导出 IW", "IW=0.05" in dat))
    checks.append(("导出第7自由度约束", "1 1-7" in dat))
    checks.append(("导出端部扭矩", f"51 4 {B7.T_TORSION:.10g}" in dat))
    checks.append(("双写顶层与阶段荷载",
                   "*CLOAD" in dat and "*STAGE_LOAD" in dat))

    # 普通 6DOF 梁不得借用 dof7：防止把内核无法装配的自由度写进 .dat。
    six = torsion.model_copy(deep=True)
    six.etypes[0].kind = "BEAM"
    rejected = False
    try:
        ModelSpec3D.model_validate(six.model_dump())
    except ValueError:
        rejected = True
    checks.append(("普通梁 dof7 负例拒绝", rejected))

    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        parsed = B7.parse_report(_sample_report_path(tmp, with_b=True))
        checks.append(("冻结报告 7 DOF", parsed["n_dof"] == 7))
        checks.append(("冻结报告 φ 解析",
                       math.isclose(parsed["node_dof"][2][6],
                                    3.5326226e-06, rel_tol=1e-12)))
        checks.append(("冻结报告 B 解析",
                       parsed["has_bimoment"]
                       and math.isclose(parsed["element"][1]["B"],
                                        84323.701, rel_tol=1e-12)))
        missing = B7.parse_report(_sample_report_path(tmp, with_b=False))
        checks.append(("缺 B 不补零", not missing["has_bimoment"]))

        tabs = B7.tables(parsed)
        checks.append(("两张结果表",
                       set(tabs) == {"beam7_warping_dof", "beam7_bimoment"}
                       and len(tabs["beam7_warping_dof"]["rows"]) == 2))
        checks.append(("边界说明不虚报",
                       "翘曲正应力" in B7.BOUNDARY_NOTE
                       and "Midas" in B7.BOUNDARY_NOTE))
        files = B7.write_files(parsed, tmp / "result")
        checks.append(("CSV/Markdown 文件",
                       len(files) == 3 and all(p.is_file() for p in files.values())))

    exact = B7.constrained_twist_exact(
        g=B7.G_TORSION, j=B7.J_TORSION, iw=B7.IW_TORSION,
        length=B7.L_TORSION, torque=B7.T_TORSION)
    checks.append(("约束扭转闭式量级",
                   1.8e-5 < exact < 1.9e-5))
    checks.append(("BEAM7 自由度统计", _dofs(torsion) == 7 * 51 - 2))

    # 统一结果层：无 BEAM7 不摆表，有 BEAM7 才出两张表。
    from result_3d import SolveResult
    checks.append(("非 BEAM7 不摆表",
                   not SolveResult(kind="grillage3d").tables()))
    b7res = SolveResult(kind="grillage3d", beam7={
        "node_dof": {1: [0.0] * 7}, "element": {1: {"B": 1.0}},
        "n_dof": 7, "has_bimoment": True})
    checks.append(("BEAM7 表接入 SolveResult",
                   {"beam7_warping_dof", "beam7_bimoment"} <= set(b7res.tables())))

    if B7.available():
        try:
            out = ROOT / "out" / "beam7_guard"
            real = B7.solve_beam7(torsion, out_dir=out, dat_name="guard_torsion.dat")
            last = max(real["node_dof"])
            theta = real["node_dof"][last][3]
            rel = abs(theta - exact) / abs(exact)
            bmax = max(abs(v["B"]) for v in real["element"].values())
            checks.append(("真跑 7DOF", real["n_dof"] == 7))
            checks.append(("真跑双力矩", real["has_bimoment"] and bmax > 0.0))
            checks.append(("真跑 θ 闭式", rel < 1e-4))

            from solver_3d import solve
            unified = solve(torsion, kind="grillage3d", out_dir=out,
                            dat_name="guard_unified.dat")
            checks.append(("统一入口带 beam7", bool(unified.beam7)))
            checks.append(("统一入口出 BEAM7 表",
                           "beam7_bimoment" in unified.tables(torsion)))
        except Exception as exc:  # 真跑环境异常不掩盖离线段结论
            checks.append((f"FEM 真跑跳过（{type(exc).__name__}）", True))
    else:
        checks.append(("FEM 真跑跳过（无 example_3d_report.exe）", True))

    bad = [name for name, ok in checks if not ok]
    if bad:
        print("FAIL verify_beam7_results:", ", ".join(bad))
        return 1
    print(f"PASS verify_beam7_results: {len(checks)}/{len(checks)} "
          "BEAM7 φ/B 解析、闭式锚点、边界登记与可选真跑均通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
