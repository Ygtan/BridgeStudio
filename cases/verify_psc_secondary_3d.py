"""B-6 内核主线守卫：3D 阶段预应力主/次弯矩分离（SECONDARY=1）。

验证要点
--------
1. 解析内核 ``stage prestress secondary`` 段，逐行核对 M_p2 = Mr − M_1、
   M_1 = Σm1、m1 = −Pe·e_pn、Pe>0；任一负向突变必须判 failed。
2. 真内核标定：静定悬臂 M_p2 ≈ 0、两跨连续梁中支座 M_p2 精确非零；
   与默认 SECONDARY=0 逐位零污染对照。
3. C ABI v1.1 与 exe 的 secondary 段逐字节一致（DLL 存在时实机对拍）。
4. 自动派生 B-8 控制血缘：阶段/荷载工况/单元/端/规范条款/参数来源齐备，
   结论「校核完成」；坏行不得冒充完成。
CI 无内核时：仍跑解析/负向突变/血缘单测，真内核项显式 SKIP，不误报通过。
"""

from __future__ import annotations

import copy
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "cases"))

import psc_secondary_3d as PS  # noqa: E402
from bridgestudio.result.result_trace import (  # noqa: E402
    CONCLUSION_COMPLETE, CONCLUSION_INCOMPLETE, derive_traces_from_result)

CHECKS: list[tuple[str, bool, str]] = []
KERNEL_EXE = ROOT.parent / "FEM-Eigen" / "build" / "example_3d_grillage.exe"
CABI_DLL = ROOT.parent / "FEM-Eigen" / "build" / "fem_eigen_c.dll"


def check(name: str, cond: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(cond), detail))
    print(f"{'PASS' if cond else 'FAIL'}  {name}" + (f"  | {detail}" if detail else ""))


SAMPLE = [
    "stage prestress secondary",
    "STAGE1 E1 i P=1,2 Np=-900000 Mr=51428.5714286 M1=360000 Mp2=-308571.428571 "
    "PS=1:Pe=900000,e=-0.4,M1=360000;2:Pe=600000,e=0,M1=0",
    "STAGE1 E1 j P=1,2 Np=-900000 Mr=-102857.142857 M1=360000 Mp2=-462857.142857 "
    "PS=1:Pe=900000,e=-0.4,M1=360000;2:Pe=600000,e=0,M1=0",
    "STAGE2 E3 i P= Np=0 Mr=12000 M1=0 Mp2=12000 PS=0",
]


def unit_guards() -> None:
    rows = PS.parse_secondary_section(SAMPLE)
    check("解析 P/PS 嵌套键值与无束 PS=0",
          len(rows) == 3 and rows[0]["tendons"] == [1, 2]
          and rows[0]["pe"] == [900000.0, 600000.0]
          and rows[0]["m1"] == [360000.0, 0.0]
          and rows[2]["tendons"] == [] and rows[2]["Mp2"] == 12000.0)
    aud = PS.audit_secondary_rows(rows)
    check("合成行同源互核通过", aud["status"] == "ok"
          and aud["rows"] == 3 and not aud["violations"])
    tmap = PS.secondary_moment_map(rows)
    check("按（阶段, 束号）汇总次弯矩",
          abs(tmap[(1, 1)]["Mp2"] - (-771428.571428)) < 1e-3
          and tmap[(1, 1)]["ends"] == 2 and (1, 2) in tmap)

    mutations = [
        ("Mp2 ≠ Mr−M1", lambda d: d[0].__setitem__("Mp2", 1.0)),
        ("M1 ≠ Σm1", lambda d: d[1].__setitem__("M1", 1.0)),
        ("|M1| ≠ |Pe·e|", lambda d: d[0]["m1"].__setitem__(0, 1.0)),
        ("Pe 非正", lambda d: d[0]["pe"].__setitem__(1, -1.0)),
        ("偏心符号不一致", lambda d: d[0]["m1"].__setitem__(1, -100.0)),
        ("贡献列长度不一致", lambda d: d[0]["pe"].pop()),
        ("字段缺失", lambda d: d[0].__setitem__("M1", None)),
        ("重复束号", lambda d: d[0]["tendons"].__setitem__(1, 1)),
    ]
    for label, mut in mutations:
        bad = copy.deepcopy(rows)
        mut(bad)
        r = PS.audit_secondary_rows(bad)
        check(f"负向突变：{label}", r["status"] == "failed" and r["violations"])

    bundle = {"status": "ok", "rows": rows, "source": PS.SECTION}
    ev = PS.evaluate(bundle)
    check("evaluate 产出审计与逐端血缘",
          ev["status"] == "ok" and len(ev["traces"]) == 3
          and all(t.conclusion == CONCLUSION_COMPLETE for t in ev["traces"])
          and all(t.code_clause == PS.CODE_CLAUSE
                  and t.location["load_case"] == "仅预应力等效荷载"
                  and t.location["element"] and t.location["end"]
                  and t.parameter_sources for t in ev["traces"]))
    bad_bundle = {"status": "ok", "rows": copy.deepcopy(rows)}
    bad_bundle["rows"][0]["Mp2"] = 999.0
    bad_ev = PS.evaluate(bad_bundle)
    check("坏行拒绝「校核完成」",
          bad_ev["status"] == "failed"
          and bad_ev["traces"][0].conclusion == CONCLUSION_INCOMPLETE
          and bad_ev["traces"][1].conclusion == CONCLUSION_COMPLETE)
    check("空结果不产生血缘", PS.evaluate({})["status"] == "ok"
          and not PS.evaluate({})["traces"])


def _model(continuous: bool = False, secondary: bool = True):
    from model_spec_3d import (Boundary3D, ElemTypeDef3D, Element3D, Material3D,
                               ModelSpec3D, Node3D, Prestress3D, RealConst3D,
                               Stage3D)
    bounds = [Boundary3D(node=1, dofs=(1, 6))]
    if continuous:
        bounds += [Boundary3D(node=2, dofs=(3, 3)),
                   Boundary3D(node=3, dofs=(3, 3))]
    return ModelSpec3D(
        title="psc_secondary_probe",
        nodes=[Node3D(id=i + 1, x=4.0 * i, y=0, z=0) for i in range(3)],
        materials=[Material3D(id=1, E=2.06e11, dens=0.0)],
        reals=[RealConst3D(id=1, A=0.18, IY=0.4, IZ=0.6, J=0.3, G=7.9e10)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=i + 1, etype=1, n1=i + 1, n2=i + 2)
                  for i in range(2)],
        boundaries=bounds,
        stages=[Stage3D(id=1, activate=[1, 2], secondary=secondary,
                        prestress=[Prestress3D(elems=[1, 2], P=900000.0,
                                               e=-0.4, s=0.0, loss=1.0)])])


def kernel_guards() -> None:
    if not KERNEL_EXE.is_file():
        print("SKIP  真内核不存在（CI 无内核），跳过实机对拍")
        return
    import fem_eigen_3d

    def run_exe(dat: Path) -> tuple[Path, str]:
        stem = dat.with_suffix("")
        r = subprocess.run([str(KERNEL_EXE), str(dat)],
                           capture_output=True, text=True, timeout=120)
        if r.returncode != 0:
            raise RuntimeError(f"example_3d_grillage 失败：{r.stderr.strip()}")
        return stem.with_name(stem.name + "_summary.txt"), dat.read_text(encoding="utf-8")

    with tempfile.TemporaryDirectory() as td:
        tdp = Path(td)
        # 1) 静定悬臂：M_p2 必须为 0，M1 = −Pe·e = 360000 N·m
        dat = tdp / "canti.dat"
        dat.write_text(_model(continuous=False).to_dat(), encoding="utf-8")
        summ, _ = run_exe(dat)
        raw = fem_eigen_3d.parse_summary(summ)
        sec = raw["stage_prestress_secondary"]
        rows = sec["rows"]
        aud = PS.audit_secondary_rows(rows)
        check("真内核静定悬臂：4 个梁端 Mp2≈0、M1=360000、互核通过",
              len(rows) == 4 and aud["status"] == "ok"
              and all(abs(r["Mp2"]) < 1e-3 and abs(r["M1"] - 360000.0) < 1e-3
                      and abs(r["Mr"] - 360000.0) < 1e-3 for r in rows),
              f"max|Mp2|={max(abs(r['Mp2']) for r in rows):.3e}")
        res = _res(raw, _model(continuous=False))
        traces = derive_traces_from_result(res)
        sec_traces = [t for t in traces if t.source == PS.SECTION]
        check("真实 SolveResult 自动派生主次弯矩血缘且全部「校核完成」",
              len(sec_traces) == 4
              and all(t.conclusion == CONCLUSION_COMPLETE for t in sec_traces)
              and all(t.code_version == PS.CODE_VERSION for t in sec_traces))

        # 2) 两跨连续梁：中支座次弯矩精确非零且 M_p2 = M_r − M_1
        dat2 = tdp / "two_span.dat"
        dat2.write_text(_model(continuous=True).to_dat(), encoding="utf-8")
        summ2, _ = run_exe(dat2)
        raw2 = fem_eigen_3d.parse_summary(summ2)
        rows2 = raw2["stage_prestress_secondary"]["rows"]
        aud2 = PS.audit_secondary_rows(rows2)
        mid = [r for r in rows2 if (r["elem"], r["end"]) == (1, "j")]
        check("真内核两跨连续梁：中支座 Mp2 精确非零且互核通过",
              aud2["status"] == "ok" and len(mid) == 1
              and abs(mid[0]["Mp2"] + 462857.142857) < 1e-3
              and abs(mid[0]["Mr"] + 102857.142857) < 1e-3,
              f"Mp2={mid[0]['Mp2'] if mid else 'NA'}")
        check("连续梁与静定梁 M_r 不同（真跑仅预应力工况，未把 M1 当 M_r）",
              abs(rows2[0]["Mr"] - raw["stage_prestress_secondary"]["rows"][0]["Mr"]) > 1e3)

        # 3) 默认 SECONDARY=0：段不存在，零污染
        dat3 = tdp / "default.dat"
        m0 = _model(continuous=True, secondary=False)
        dat3.write_text(m0.to_dat(), encoding="utf-8")
        summ3, _ = run_exe(dat3)
        raw3 = fem_eigen_3d.parse_summary(summ3)
        check("默认 SECONDARY=0 无 secondary 段、无血缘",
              raw3["stage_prestress_secondary"] == {}
              and not [t for t in derive_traces_from_result(_res(raw3, m0))
                       if t.source == PS.SECTION]
              and "stage prestress secondary" not in summ3.read_text(encoding="utf-8"))

        # 4) C ABI v1.1 与 exe 的 secondary 段逐字节一致
        if CABI_DLL.is_file():
            import fem_eigen_cabi
            c_sum = tdp / "cabi_summary.txt"
            fem_eigen_cabi.solve_3d(dat2, c_sum)
            sec_exe = _section_lines(summ2.read_text(encoding="utf-8"))
            sec_cabi = _section_lines(c_sum.read_text(encoding="utf-8"))
            check("C ABI v1.1 与 exe 的 secondary 段逐字节一致",
                  sec_exe and sec_exe == sec_cabi,
                  f"{len(sec_exe)} 行")
        else:
            print("SKIP  fem_eigen_c.dll 不存在，跳过 C ABI 对拍")


def _res(raw: dict, model=None):
    from result_3d import SolveResult
    from solver_3d import _adapt_grillage
    res = SolveResult(kind="grillage3d")
    if model is not None:
        _adapt_grillage(model, raw, res)
    else:
        res.stage_prestress_secondary = dict(raw.get("stage_prestress_secondary") or {})
    return res


def _section_lines(text: str) -> list[str]:
    lines, active = [], False
    for line in text.splitlines():
        if line.strip() == PS.SECTION:
            active = True
            lines.append(line)
            continue
        if active:
            if line.startswith("STAGE") and " Mp2=" in line:
                lines.append(line)
            else:
                break
    return lines


def main() -> int:
    unit_guards()
    kernel_guards()
    n_pass = sum(ok for _, ok, _ in CHECKS)
    print(f"\nB-6 主次弯矩分离守卫：{n_pass}/{len(CHECKS)} PASS")
    return 0 if n_pass == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
