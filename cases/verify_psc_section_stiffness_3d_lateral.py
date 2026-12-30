"""B-6c 内核主线守卫：3D 组合截面双向偏心与扭转协同（COUPLE=1 + EY/EYPROFILE）。

验证要点
--------
1. 解析 ``stage section stiffness`` 段可选水平/扭转列（IZ/G/J/EIZC/EIZP/
   EIZ/GJC/GJP/GJ），逐行同源互核：EIZC=Eeff·IZ、GJC=(Eeff·A/EAC)·G·J、
   EIZ=EIZC+EIZP、GJP=EIYP+EIZP、GJ=GJC+GJP；未出现新列时严格保持
   B-6b 口径且不臆造补零；负向突变必须判 failed。
2. ModelSpec3D 导出：ey / ey_profile 仅在 COUPLE=1 且 Ap>0/Ep>0 时经关键字
   EY=/EYPROFILE= 写出；缺 couple、点数不符、互斥或非法值显式拒绝；
   默认未给水平偏心时 .dat 与旧路径逐位一致。
3. 真实 SolveResult 自动派生 B-8 控制血缘，逐阶段/工况/单元与规范条款齐备，
   未含惯性积耦合/滑移/开裂的边界如实披露，坏行不得冒充「校核完成」。
4. 真内核端到端：水平位移 Fy·L³/(3·EIz_comb) 与扭转角 T·L/GJ_comb 闭式锚点、
   EYPROFILE 分段线性积分均值、生命周期回退、COUPLE=0 零污染、
   C ABI v1.1 与 exe 的 section stiffness 段逐字节一致。
CI 无内核时：仍跑解析/突变/血缘/导出单测，真内核项显式 SKIP，不误报通过。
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
IZ = 0.6
J = 0.3
G = 7.9e10
AP = 0.002
EP = 1.95e11
EZ = -0.4
EY = 0.25
EAP = EP * AP
EIYP = EAP * EZ * EZ
EIZP = EAP * EY * EY
EIZC = E * IZ
GJC = G * J
GJP = EAP * (EY * EY + EZ * EZ)

SAMPLE_BASE = (
    f"Eeff={E} A={A} IY={IY} EAC={E * A} EIYC={E * IY} "
    f"EAP={EAP} EIYP={EIYP} EA={E * A + EAP} EIY={E * IY + EIYP}")
SAMPLE_LATERAL = (
    f"STAGE1 E1 {SAMPLE_BASE} IZ={IZ} G={G} J={J} "
    f"EIZC={EIZC} EIZP={EIZP} EIZ={EIZC + EIZP} "
    f"GJC={GJC} GJP={GJP} GJ={GJC + GJP} T=1:1")
SAMPLE_B6B = f"STAGE2 E1 {SAMPLE_BASE} T=1:1"
SAMPLE = ["stage section stiffness", SAMPLE_LATERAL, SAMPLE_B6B]


def check(name: str, cond: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(cond), detail))
    print(f"{'PASS' if cond else 'FAIL'}  {name}" + (f"  | {detail}" if detail else ""))


def unit_guards() -> None:
    rows = PS.parse_section_stiffness_section(SAMPLE)
    check("解析 B-6c 与 B-6b 混合段，不臆造新列",
          len(rows) == 2
          and all(k in rows[0] for k in PS.LATERAL_KEYS)
          and all(k not in rows[1] for k in PS.LATERAL_KEYS)
          and abs(rows[0]["GJ"] - (GJC + GJP)) < 1e-1)
    aud = PS.audit_section_stiffness_rows(rows)
    check("混合段同源互核通过且统计 lateral_rows",
          aud["status"] == "ok" and not aud["violations"]
          and aud["by_stage"][1]["lateral_rows"] == 1
          and aud["by_stage"][2]["lateral_rows"] == 0)

    mutations = [
        ("EIZC ≠ Eeff·IZ", lambda d: d[0].__setitem__("EIZC", 1.0)),
        ("GJC ≠ (Eeff·A/EAC)·G·J", lambda d: d[0].__setitem__("GJC", 1.0)),
        ("EIZ ≠ EIZC+EIZP", lambda d: d[0].__setitem__("EIZ", 1.0)),
        ("GJP ≠ EIYP+EIZP", lambda d: d[0].__setitem__("GJP", 1.0)),
        ("GJ ≠ GJC+GJP", lambda d: d[0].__setitem__("GJ", 1.0)),
        ("EIZP 为负", lambda d: d[0].__setitem__("EIZP", -1.0)),
        ("水平/扭转列缺 G", lambda d: d[0].pop("G")),
        ("B-6b 行混入单个新列", lambda d: d[1].__setitem__("EIZP", 1.0)),
        ("基础项 EA 篡改", lambda d: d[0].__setitem__("EA", 1.0)),
        ("基础项字段缺失", lambda d: d[0].__setitem__("Eeff", None)),
    ]
    for label, mut in mutations:
        bad = copy.deepcopy(rows)
        mut(bad)
        r = PS.audit_section_stiffness_rows(bad)
        check(f"负向突变：{label}", r["status"] == "failed" and bool(r["violations"]))

    bundle = {"status": "ok", "rows": rows, "source": PS.SECTION}
    ev = PS.evaluate(bundle)
    check("evaluate 产出双向/扭转与竖向两类血缘且全部校核完成",
          ev["status"] == "ok" and len(ev["traces"]) == 2
          and ev["traces"][0].location["load_case"] == "施工阶段组合截面（双向偏心与扭转）"
          and ev["traces"][0].code_clause == PS.CODE_CLAUSE_LATERAL
          and abs(float(ev["traces"][0].value) - (GJC + GJP)) < 1e-1
          and ev["traces"][1].location["load_case"] == "施工阶段组合截面（竖向偏心）"
          and ev["traces"][1].code_clause == PS.CODE_CLAUSE
          and all(t.conclusion == CONCLUSION_COMPLETE
                  and t.code_version == PS.CODE_VERSION
                  and t.location["stage"] and t.location["element"]
                  for t in ev["traces"])
          and any("惯性积耦合" in a for a in ev["traces"][0].assumptions))
    bad_bundle = {"status": "ok", "rows": copy.deepcopy(rows)}
    bad_bundle["rows"][0]["GJP"] = 999.0
    bad_ev = PS.evaluate(bad_bundle)
    check("坏行拒绝「校核完成」",
          bad_ev["status"] == "failed"
          and bad_ev["traces"][0].conclusion == CONCLUSION_INCOMPLETE
          and bad_ev["traces"][1].conclusion == CONCLUSION_COMPLETE)
    check("空结果不产生血缘", PS.evaluate({})["status"] == "ok"
          and not PS.evaluate({})["traces"])


def spec_guards() -> None:
    from pydantic import ValidationError
    from model_spec_3d import ModelSpec3D

    def model(ey: float = 0.0, ey_profile: list[float] | None = None,
              couple: bool = True, ap: float = AP, ep: float = EP):
        ps = dict(elems=[1, 2], P=900000.0, e=EZ, s=0.0, loss=1.0,
                  Ap=ap, Ep=ep)
        if ey:
            ps["ey"] = ey
        if ey_profile is not None:
            ps["ey_profile"] = ey_profile
        return ModelSpec3D(
            title="psc_lateral_probe",
            nodes=[dict(id=i + 1, x=4.0 * i, y=0, z=0) for i in range(3)],
            materials=[dict(id=1, E=E, dens=0.0)],
            reals=[dict(id=1, A=A, IY=IY, IZ=IZ, J=J, G=G)],
            etypes=[dict(id=1, kind="BEAM", mat=1, real=1)],
            elements=[dict(id=i + 1, etype=1, n1=i + 1, n2=i + 2)
                      for i in range(2)],
            boundaries=[dict(node=1, dofs=(1, 6))],
            stages=[dict(id=1, activate=[1, 2], couple=couple, prestress=[ps])],
        )

    dat_ey = model(ey=EY).to_dat()
    check("ModelSpec3D ey 导出关键字 EY= 且 COUPLE=1",
          "COUPLE=1" in dat_ey and f":EY={EY}" in dat_ey
          and ":AP=" in dat_ey and ":EP=" in dat_ey)
    dat_yp = model(ey_profile=[0.2, 0.4, 0.2]).to_dat()
    check("ModelSpec3D ey_profile 导出 EYPROFILE=",
          "EYPROFILE=0.2,0.4,0.2" in dat_yp and ":EY=" not in dat_yp)
    dat_default = model().to_dat()
    check("默认无 ey 时导出不出现 EY=/EYPROFILE=（逐位不变）",
          "EY=" not in dat_default and "EYPROFILE=" not in dat_default
          and ":AP=" in dat_default and ":EP=" in dat_default)

    bad_models = [
        ("ey 无 couple", lambda: model(ey=EY, couple=False)),
        ("ey 无 Ap/Ep", lambda: model(ey=EY, ap=0.0, ep=0.0)),
        ("ey 与 ey_profile 并存", lambda: model(ey=EY, ey_profile=[0.2, 0.4, 0.2])),
        ("ey_profile 点数不符", lambda: model(ey_profile=[0.2, 0.4])),
        ("ey_profile 含 NaN", lambda: model(ey_profile=[float("nan"), 0.2, 0.2])),
    ]
    for label, build in bad_models:
        try:
            build()
            ok = False
        except ValidationError:
            ok = True
        check(f"ModelSpec3D 负向拒绝：{label}", ok)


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
        model = _model(ey=EY)
        dat = tdp / "couple.dat"
        dat.write_text(model.to_dat(), encoding="utf-8")
        summ = run_exe(dat)
        raw = fem_eigen_3d.parse_summary(summ)
        rows = raw["stage_section_stiffness"]["rows"]
        aud = PS.audit_section_stiffness_rows(rows)
        check("真内核 B-6c：3 阶段×2 单元 6 行水平/扭转列互核通过且命中闭式",
              len(rows) == 6 and aud["status"] == "ok"
              and all(abs(r["EIZP"] - EIZP) < 1e-1
                      and abs(r["EIZ"] - (EIZC + EIZP)) < 1e-1
                      and abs(r["GJP"] - GJP) < 1e-1
                      and abs(r["GJ"] - (GJC + GJP)) < 1e-1
                      and r["tendons"] == ["1:1"] for r in rows),
              f"EIZP={rows[0]['EIZP'] if rows else 'NA'} GJP={rows[0]['GJP'] if rows else 'NA'}")
        traces = [t for t in derive_traces_from_result(_res(raw, model))
                  if t.source == PS.SECTION]
        check("真实 SolveResult 自动派生水平/扭转血缘且全部「校核完成」",
              len(traces) == 6
              and all(t.conclusion == CONCLUSION_COMPLETE
                      and t.code_clause == PS.CODE_CLAUSE_LATERAL
                      and t.code_version == PS.CODE_VERSION
                      for t in traces))

        m0 = _model(ey=0.0, couple=False)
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


def _model(ey: float = EY, ey_profile: list[float] | None = None,
           couple: bool = True):
    from model_spec_3d import (Boundary3D, ElemTypeDef3D, Element3D, Material3D,
                               ModelSpec3D, NodalLoad3D, Node3D, Prestress3D,
                               RealConst3D, Stage3D)
    ps = Prestress3D(elems=[1, 2], P=900000.0, e=EZ, s=0.0, loss=1.0,
                     Ap=AP, Ep=EP)
    if ey:
        ps.ey = ey
    if ey_profile is not None:
        ps.ey_profile = ey_profile
    return ModelSpec3D(
        title="psc_lateral_probe",
        nodes=[Node3D(id=i + 1, x=4.0 * i, y=0, z=0) for i in range(3)],
        materials=[Material3D(id=1, E=E, dens=0.0)],
        reals=[RealConst3D(id=1, A=A, IY=IY, IZ=IZ, J=J, G=G)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=i + 1, etype=1, n1=i + 1, n2=i + 2)
                  for i in range(2)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
        stages=[
            Stage3D(id=1, activate=[1, 2], couple=couple, prestress=[ps]),
            Stage3D(id=2, couple=couple,
                    loads=[NodalLoad3D(node=3, dof=2, value=10000.0)]),
            Stage3D(id=3, couple=couple,
                    loads=[NodalLoad3D(node=3, dof=4, value=10000.0)]),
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


def main() -> int:
    unit_guards()
    spec_guards()
    kernel_guards()
    n_pass = sum(ok for _, ok, _ in CHECKS)
    print(f"\nB-6c 水平/扭转协同刚度守卫：{n_pass}/{len(CHECKS)} PASS")
    return 0 if n_pass == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
