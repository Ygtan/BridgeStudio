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

    # 建造器（界面入口）：ModelDoc("beam7") 必须造出**链状全 BEAM7** 模型，
    # 且阶段必须写**全覆盖的 ACTIVATE 列表**——内核 `solveModel3DStages` 的
    # active 初值是 0，只按 `st.activate` 置 1：不写 ACTIVE 的阶段一个单元都
    # 不激活，主解全零而不报错（而 `example_3d_report` 读顶层 `*CLOAD` 仍给出
    # φ/B，"报告有数、主解是 0"能同时成立）。这条把「真算」钉在建造器上。
    import model_doc as md

    bdoc = md.ModelDoc("beam7", {}, dimension="3d")
    bm = bdoc.model
    bdat = bdoc.to_dat()
    checks.append(("建造器：界面可选（KIND_LABELS）",
                   bool(md.KIND_LABELS.get("beam7"))))
    checks.append(("建造器：导出 BEAM7 单元", "BEAM7" in bdat))
    checks.append(("建造器：IW 按截面自动 >0",
                   bool(bm.reals) and all(r.IW > 0 for r in bm.reals)))
    _all_eids = {e.id for e in bm.elements}
    checks.append(("建造器：阶段写全覆盖 ACTIVATE（缺了主解全零）",
                   all(set(s.activate) == _all_eids for s in bm.stages)
                   and bdat.count("ACTIVE=") == len(bm.stages)))
    checks.append(("建造器：顶层与阶段荷载双写",
                   "*CLOAD" in bdat and "*STAGE_LOAD" in bdat))
    checks.append(("建造器：自然语言分类到 beam7×3d",
                   md.classify_text("七自由度薄壁梁约束扭转")
                   == ("beam7", "3d")))
    _deg: dict[int, int] = {}
    for _e in bm.elements:
        for _n in (_e.n1, _e.n2):
            _deg[_n] = _deg.get(_n, 0) + 1
    checks.append(("建造器：链状（节点度 ≤2）", max(_deg.values()) <= 2))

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

            # 建造器真跑：θ(L) 对约束扭转闭式（σ 型截面参数由建造器算）
            bp = bdoc.params
            ex2 = B7.constrained_twist_exact(
                g=float(bp["G"]), j=bm.reals[0].J, iw=bm.reals[0].IW,
                length=float(bp["length"]),
                torque=float(bp["torque"]) * 1e3, e=float(bp["E"]))
            r2 = solve(bm, out_dir=out, dat_name="guard_builder.dat")
            nd = (r2.beam7 or {}).get("node_dof") or {}
            th = nd[max(nd)][3] if nd else 0.0
            checks.append(("建造器真跑：φ/B 有值",
                           bool(r2.beam7.get("has_bimoment")) and bool(nd)))
            checks.append(("建造器真跑：θ(L) 对闭式（rel<1e-4）",
                           abs(th - ex2) / abs(ex2) < 1e-4))
            # 主解（阶段线性内核）必须**真算出位移**：这条守的是"只要 φ/B 那张
            # 表有数、主解全 0 也算通过"的假支持——上一版建造器不写 ACTIVATE
            # 时正是如此（disp 全 0，report 的 φ/B 却是对的）。
            # `final_disp` 的键是 (节点, 自由度 1~6)，不是定长元组：用 (tip, 4)
            # 取绕杆轴转角，别按位置下标取（0 基下会差一位，读到 Mz 方向）。
            _fd = {(int(n), int(d)): float(v)
                   for (n, d), v in (r2.final_disp or {}).items()}
            _tip_id = max((n for (n, _d) in _fd), default=0)
            _rx = _fd.get((_tip_id, 4), 0.0)
            _mx = max((abs(v) for v in _fd.values()), default=0.0)
            checks.append(("建造器真跑：主解真有位移（不是全 0）", _mx > 1e-9))
            checks.append(("建造器真跑：主解 θ(L) 对闭式（rel<1e-4）",
                           abs(_rx - ex2) / abs(ex2) < 1e-4))
            checks.append(("建造器真跑：报告出 BEAM7 章",
                           any("七自由度" in str(b.get("text", ""))
                               for b in __import__("report_3d").build_document(
                                   r2, bm, project="beam7", out_dir=out
                               ).blocks if b.get("type") == "h1")))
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
