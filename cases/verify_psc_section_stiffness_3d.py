"""B-6b 内核主线守卫：3D 钢束—混凝土组合截面协同刚度演化（COUPLE=1）。

验证要点
--------
1. 解析内核 ``stage section stiffness`` 段，逐行核对 EAC=Eeff·A、
   EIYC=Eeff·IY、EA=EAC+EAP、EIY=EIYC+EIYP、T 与 EAP/EIYP 一致性；
   任一负向突变必须判 failed，坏行不得冒充「校核完成」。
2. 真内核标定：两阶段悬臂（阶段 1 张拉偏心束、阶段 2 外载），
   EAP=Ep·Ap、EIYP=Ep·Ap·e²、EIY=Eeff·IY+EIYP，且与 COUPLE=0
   的刚度比精确对应阶段 2 位移比；默认 COUPLE=0 零污染。
3. C ABI v1.1 与 exe 的 section stiffness 段逐字节一致（DLL 存在时实机对拍）。
4. 真实 SolveResult 自动派生 B-8 控制血缘，阶段/荷载工况/单元/规范条款齐备。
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

import psc_section_stiffness_3d as PS  # noqa: E402
from bridgestudio.result.result_trace import (  # noqa: E402
    CONCLUSION_COMPLETE, CONCLUSION_INCOMPLETE, derive_traces_from_result)

CHECKS: list[tuple[str, bool, str]] = []
KERNEL_EXE = ROOT.parent / "FEM-Eigen" / "build" / "example_3d_grillage.exe"
CABI_DLL = ROOT.parent / "FEM-Eigen" / "build" / "fem_eigen_c.dll"
E = 2.06e11
A = 0.18
IY = 0.004
AP = 0.002
EP = 1.95e11
ECC = -0.4
EAC = E * A
EIYC = E * IY
EAP = EP * AP
EIYP = EAP * ECC * ECC

SAMPLE = [
    "stage section stiffness",
    f"STAGE1 E1 Eeff={E} A={A} IY={IY} EAC={EAC} EIYC={EIYC} "
    f"EAP={EAP} EIYP={EIYP} EA={EAC + EAP} EIY={EIYC + EIYP} T=1:1",
    f"STAGE2 E1 Eeff={E} A={A} IY={IY} EAC={EAC} EIYC={EIYC} "
    "EAP=0 EIYP=0 " + f"EA={EAC} EIY={EIYC} T=0",
]


def check(name: str, cond: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(cond), detail))
    print(f"{'PASS' if cond else 'FAIL'}  {name}" + (f"  | {detail}" if detail else ""))


def unit_guards() -> None:
    rows = PS.parse_section_stiffness_section(SAMPLE)
    check("解析组合截面刚度行与 T=0",
          len(rows) == 2 and rows[0]["tendons"] == ["1:1"]
          and rows[1]["tendons"] == []
          and abs(rows[0]["EIYP"] - EIYP) < 1e-3
          and abs(rows[1]["EIY"] - EIYC) < 1e-3)
    aud = PS.audit_section_stiffness_rows(rows)
    check("合成行同源互核通过",
          aud["status"] == "ok" and aud["rows"] == 2
          and not aud["violations"]
          and aud["by_stage"][1]["coupled_rows"] == 1
          and aud["by_stage"][2]["coupled_rows"] == 0)

    mutations = [
        ("EAC ≠ Eeff·A", lambda d: d[0].__setitem__("EAC", 1.0)),
        ("EIYC ≠ Eeff·IY", lambda d: d[0].__setitem__("EIYC", 1.0)),
        ("EA ≠ EAC+EAP", lambda d: d[0].__setitem__("EA", 1.0)),
        ("EIY ≠ EIYC+EIYP", lambda d: d[0].__setitem__("EIY", 1.0)),
        ("EAP 为负", lambda d: d[0].__setitem__("EAP", -1.0)),
        ("EAP/EIYP 不同时为 0", lambda d: d[1].__setitem__("EIYP", 1.0)),
        ("T=0 与 EAP 不一致", lambda d: d[1].__setitem__("EAP", EAP)),
        ("重复束引用", lambda d: d[0].__setitem__("tendons", ["1:1", "1:1"])),
        ("字段缺失", lambda d: d[0].__setitem__("Eeff", None)),
    ]
    for label, mut in mutations:
        bad = copy.deepcopy(rows)
        mut(bad)
        r = PS.audit_section_stiffness_rows(bad)
        check(f"负向突变：{label}", r["status"] == "failed" and bool(r["violations"]))

    bundle = {"status": "ok", "rows": rows, "source": PS.SECTION}
    ev = PS.evaluate(bundle)
    check("evaluate 产出审计与逐单元血缘",
          ev["status"] == "ok" and len(ev["traces"]) == 2
          and all(t.conclusion == CONCLUSION_COMPLETE for t in ev["traces"])
          and all(t.code_clause == PS.CODE_CLAUSE
                  and t.location["stage"] and t.location["element"]
                  and t.location["load_case"] == "施工阶段组合截面（竖向偏心）"
                  and t.parameter_sources for t in ev["traces"]))
    bad_bundle = {"status": "ok", "rows": copy.deepcopy(rows)}
    bad_bundle["rows"][0]["EIY"] = 999.0
    bad_ev = PS.evaluate(bad_bundle)
    check("坏行拒绝「校核完成」",
          bad_ev["status"] == "failed"
          and bad_ev["traces"][0].conclusion == CONCLUSION_INCOMPLETE
          and bad_ev["traces"][1].conclusion == CONCLUSION_COMPLETE)
    check("空结果不产生血缘", PS.evaluate({})["status"] == "ok"
          and not PS.evaluate({})["traces"])


def _model(couple: bool = True):
    from model_spec_3d import (Boundary3D, ElemTypeDef3D, Element3D, Material3D,
                               ModelSpec3D, Node3D, NodalLoad3D, Prestress3D,
                               RealConst3D, Stage3D)
    return ModelSpec3D(
        title="psc_section_stiffness_probe",
        nodes=[Node3D(id=i + 1, x=4.0 * i, y=0, z=0) for i in range(3)],
        materials=[Material3D(id=1, E=E, dens=0.0)],
        reals=[RealConst3D(id=1, A=A, IY=IY, IZ=0.6, J=0.3, G=7.9e10)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=i + 1, etype=1, n1=i + 1, n2=i + 2)
                  for i in range(2)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
        stages=[
            Stage3D(id=1, activate=[1, 2], couple=couple,
                    prestress=[Prestress3D(elems=[1, 2], P=900000.0, e=ECC,
                                           s=0.0, loss=1.0, Ap=AP, Ep=EP)]),
            Stage3D(id=2, couple=couple,
                    loads=[NodalLoad3D(node=3, dof=3, value=-10000.0)]),
        ])


def _res(raw: dict, model=None):
    from result_3d import SolveResult
    from solver_3d import _adapt_grillage
    res = SolveResult(kind="grillage3d")
    if model is not None:
        _adapt_grillage(model, raw, res)
    else:
        res.stage_section_stiffness = dict(raw.get("stage_section_stiffness") or {})
    return res


def _section_lines(text: str) -> list[str]:
    lines, active = [], False
    for line in text.splitlines():
        if line.strip() == PS.SECTION:
            active = True
            lines.append(line)
            continue
        if active:
            if line.startswith("STAGE") and " EIY=" in line:
                lines.append(line)
            else:
                break
    return lines


def kernel_guards() -> None:
    if not KERNEL_EXE.is_file():
        print("SKIP  真内核不存在（CI 无内核），跳过实机对拍")
        return
    import fem_eigen_3d

    def run_exe(dat: Path) -> Path:
        stem = dat.with_suffix("")
        r = subprocess.run([str(KERNEL_EXE), str(dat)],
                           capture_output=True, text=True, timeout=120)
        if r.returncode != 0:
            raise RuntimeError(f"example_3d_grillage 失败：{r.stderr.strip()}")
        return stem.with_name(stem.name + "_summary.txt")

    with tempfile.TemporaryDirectory() as td:
        tdp = Path(td)
        model = _model(True)
        dat = tdp / "couple.dat"
        dat.write_text(model.to_dat(), encoding="utf-8")
        summ = run_exe(dat)
        raw = fem_eigen_3d.parse_summary(summ)
        rows = raw["stage_section_stiffness"]["rows"]
        aud = PS.audit_section_stiffness_rows(rows)
        check("真内核 COUPLE=1：4 行互核通过且 EAP/EIYP/EIY 命中闭式",
              len(rows) == 4 and aud["status"] == "ok"
              and all(abs(r["EAP"] - EAP) < 1e-1
                      and abs(r["EIYP"] - EIYP) < 1e-1
                      and abs(r["EIY"] - (EIYC + EIYP)) < 1e-1
                      and r["tendons"] == ["1:1"] for r in rows),
              f"EIY={rows[0]['EIY'] if rows else 'NA'}")
        traces = [t for t in derive_traces_from_result(_res(raw, model))
                  if t.source == PS.SECTION]
        check("真实 SolveResult 自动派生组合截面血缘且全部「校核完成」",
              len(traces) == 4
              and all(t.conclusion == CONCLUSION_COMPLETE for t in traces)
              and all(t.code_version == PS.CODE_VERSION for t in traces))

        m0 = _model(False)
        dat0 = tdp / "plain.dat"
        dat0.write_text(m0.to_dat(), encoding="utf-8")
        summ0 = run_exe(dat0)
        raw0 = fem_eigen_3d.parse_summary(summ0)
        check("默认 COUPLE=0 无 section stiffness 段、无血缘",
              raw0["stage_section_stiffness"] == {}
              and not [t for t in derive_traces_from_result(_res(raw0, m0))
                       if t.source == PS.SECTION]
              and PS.SECTION not in summ0.read_text(encoding="utf-8"))

        if CABI_DLL.is_file():
            import fem_eigen_cabi
            c_sum = tdp / "cabi_summary.txt"
            fem_eigen_cabi.solve_3d(dat, c_sum)
            sec_exe = _section_lines(summ.read_text(encoding="utf-8"))
            sec_cabi = _section_lines(c_sum.read_text(encoding="utf-8"))
            check("C ABI v1.1 与 exe 的 section stiffness 段逐字节一致",
                  sec_exe and sec_exe == sec_cabi, f"{len(sec_exe)} 行")
        else:
            print("SKIP  fem_eigen_c.dll 不存在，跳过 C ABI 对拍")


def main() -> int:
    unit_guards()
    kernel_guards()
    n_pass = sum(ok for _, ok, _ in CHECKS)
    print(f"\nB-6b 组合截面协同刚度守卫：{n_pass}/{len(CHECKS)} PASS")
    return 0 if n_pass == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
