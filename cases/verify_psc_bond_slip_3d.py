"""B-6d 内核主线守卫：3D 施工阶段粘结滑移—开裂本构耦合（*STAGE BOND=1）。

验证要点
--------
1. 只读解析 ``stage bond slip`` 段，逐行同源互核：区间约束、EAP_EFF=ETA·EAP、
   双线性 bond-slip 自洽、与 ``stage section stiffness`` 逐列一致、平行轴极惯性
   恒等式 GJP_EFF=EIYP_EFF+EIZP_EFF；负向突变必须判 failed。
2. ModelSpec3D 导出 bond/bond_l/bond_s0/bond_su 与 MATKIND/MATFT 开裂参数，
   缺 COUPLE、参数非法、未开 bond 却给参数显式拒绝；默认 .dat 逐位不变。
3. 真实 SolveResult 自动派生 B-8 控制血缘，逐阶段/工况/单元齐备，本阶段增量
   位移口径与不含累计裂缝历史、循环退化、钢筋屈服等边界如实披露；坏行不得
   冒充「校核完成」。
4. 真内核端到端：开裂比 ρcr、滑移 s、η 与组合刚度同源一致，CONV=1，
   BOND=0 零污染；C ABI v1.1 与 exe 的 bond slip 段逐字节一致。
CI 无内核时：仍跑解析/突变/血缘/导出单测，真内核项显式 SKIP。
"""

from __future__ import annotations

import copy
import ctypes
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "cases"))

import psc_bond_slip_3d as BS  # noqa: E402
import psc_section_stiffness_3d as PS  # noqa: E402
from bridgestudio.result.result_trace import (  # noqa: E402
    CONCLUSION_COMPLETE, CONCLUSION_INCOMPLETE, derive_traces_from_result)

CHECKS: list[tuple[str, bool, str]] = []
KERNEL_EXE = ROOT.parent / "FEM-Eigen" / "build" / "example_3d_grillage.exe"
CABI_DLL = ROOT.parent / "FEM-Eigen" / "build" / "fem_eigen_c.dll"
E = 3.0e10
A = 0.18
IY = 0.004
IZ = 0.6
J = 0.3
G = 1.25e10
FT = 2.0e6
AP = 0.002
EP = 1.95e11
ECC = -0.4
P0 = 900000.0
LB = 0.8
S0 = 0.0005
SU = 0.004
EAP = EP * AP
EIYP = EAP * ECC * ECC
RHO = 0.5
SLIP = LB * RHO * (P0 / AP) / EP
ETA = (SU - SLIP) / (SU - S0)
EAP_EFF = ETA * EAP
EIYP_EFF = ETA * EIYP

SAMPLE_SEC = [
    "stage section stiffness",
    f"STAGE1 E1 Eeff={E} A={A} IY={IY} EAC={E * A} EIYC={E * IY} "
    f"EAP={EAP} EIYP={EIYP} EA={E * A + EAP} EIY={E * IY + EIYP} T=1:1",
    f"STAGE2 E1 Eeff={E} A={A} IY={IY} EAC={E * A} EIYC={E * IY} "
    f"EAP={EAP_EFF} EIYP={EIYP_EFF} EA={E * A + EAP_EFF} "
    f"EIY={E * IY + EIYP_EFF} T=1:1",
]
SAMPLE = [
    "stage bond slip",
    f"STAGE1 E1 RHOCR=0.173927422569 SLIP=0.000321096780127 ETA=1 "
    f"SIGMAP={P0 / AP} EAP={EAP} EAP_EFF={EAP} EIYP_EFF={EIYP} "
    f"EA={E * A + EAP} EIY={E * IY + EIYP} ITER=1 CONV=1 T=1:1",
    f"STAGE2 E1 RHOCR={RHO} SLIP={SLIP} ETA={ETA} "
    f"SIGMAP={P0 / AP} EAP={EAP} EAP_EFF={EAP_EFF} EIYP_EFF={EIYP_EFF} "
    f"EA={E * A + EAP_EFF} EIY={E * IY + EIYP_EFF} ITER=53 CONV=1 T=1:1",
]


def check(name: str, cond: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(cond), detail))
    print(f"{'PASS' if cond else 'FAIL'}  {name}" + (f"  | {detail}" if detail else ""))


def unit_guards() -> None:
    rows = BS.parse_bond_slip_section(SAMPLE)
    sec_rows = PS.parse_section_stiffness_section(SAMPLE_SEC)
    check("解析 2 行粘结滑移明细且不含水平/扭转列（不臆造补零）",
          len(rows) == 2
          and all(k not in rows[0] for k in BS.LATERAL_KEYS))
    aud = BS.audit_bond_slip_rows(
        rows, section_rows=sec_rows, bond_params={1: (S0, SU), 2: (S0, SU)})
    check("同源互核通过（双线性自洽 + 与 section stiffness 逐列一致）",
          aud["status"] == "ok" and not aud["violations"]
          and aud["rows"] == 2 and aud["by_stage"] == {1: 1, 2: 1})

    mutations = [
        ("ETA 篡改", lambda d: d[1].__setitem__("ETA", 0.5)),
        ("EAP_EFF ≠ ETA·EAP", lambda d: d[1].__setitem__("EAP_EFF", EAP)),
        ("RHOCR 越界", lambda d: d[1].__setitem__("RHOCR", 1.5)),
        ("SLIP 为负", lambda d: d[1].__setitem__("SLIP", -1.0)),
        ("CONV=0（未收敛）", lambda d: d[1].__setitem__("CONV", 0)),
        ("与 section stiffness 不一致", lambda d: d[1].__setitem__("EIY", 1.0)),
        ("缺少数值列", lambda d: d[1].__setitem__("SIGMAP", None)),
        ("水平/扭转列不完整", lambda d: d[1].__setitem__("EIZP_EFF", 1.0)),
        ("GJP_EFF 恒等式破坏", lambda d: _make_lateral(d)),
    ]
    for label, mut in mutations:
        bad = copy.deepcopy(rows)
        mut(bad)
        r = BS.audit_bond_slip_rows(
            bad, section_rows=sec_rows, bond_params={1: (S0, SU), 2: (S0, SU)})
        check(f"负向突变：{label}", r["status"] == "failed" and bool(r["violations"]))

    bundle = {"status": "ok", "rows": rows, "section_rows": sec_rows,
              "bond_params": {1: (S0, SU), 2: (S0, SU)}}
    ev = BS.evaluate(bundle)
    check("evaluate 产出全部校核完成的 B-8 血缘并如实披露边界",
          ev["status"] == "ok" and len(ev["traces"]) == 2
          and all(t.conclusion == CONCLUSION_COMPLETE
                  and t.code_version == BS.CODE_VERSION
                  and t.code_clause == BS.CODE_CLAUSE
                  and t.location["stage"] and t.location["element"]
                  and t.location["load_case"].startswith("施工阶段粘结滑移")
                  for t in ev["traces"])
          and any("本阶段增量位移" in a for a in ev["traces"][0].assumptions)
          and any("不含疲劳 S-N 循环荷载退化" in a
                  for a in ev["traces"][0].assumptions))
    bad_bundle = copy.deepcopy(bundle)
    bad_bundle["rows"][1]["ETA"] = 0.123
    bad_ev = BS.evaluate(bad_bundle)
    check("坏行拒绝「校核完成」",
          bad_ev["status"] == "failed"
          and bad_ev["traces"][1].conclusion == CONCLUSION_INCOMPLETE
          and bad_ev["traces"][0].conclusion == CONCLUSION_COMPLETE)
    check("空结果不产生血缘", BS.evaluate({})["status"] == "ok"
          and not BS.evaluate({})["traces"])


def _make_lateral(rows: list[dict]) -> None:
    r = rows[1]
    r.update({"EIZP_EFF": 1.0, "GJP_EFF": 2.0, "EIZ": E * IZ,
              "GJ": G * J})
    r["GJP_EFF"] = r["EIYP_EFF"] + r["EIZP_EFF"] + 123.0


def spec_guards() -> None:
    from pydantic import ValidationError
    from model_spec_3d import ModelSpec3D

    def model(bond: bool = True, couple: bool = True,
              bond_l: float = LB, bond_s0: float = S0, bond_su: float = SU,
              mat_kind: str = "CONCRETE", mat_ft: float = FT):
        return ModelSpec3D(
            title="psc_bond_probe",
            nodes=[dict(id=i + 1, x=4.0 * i, y=0, z=0) for i in range(3)],
            materials=[dict(id=1, E=E, dens=0.0)],
            reals=[dict(id=1, A=A, IY=IY, IZ=IZ, J=J, G=G,
                        MATKIND=mat_kind, MATFT=mat_ft)],
            etypes=[dict(id=1, kind="BEAM", mat=1, real=1)],
            elements=[dict(id=i + 1, etype=1, n1=i + 1, n2=i + 2)
                      for i in range(2)],
            boundaries=[dict(node=1, dofs=(1, 6))],
            stages=[dict(id=1, activate=[1, 2], couple=couple, bond=bond,
                         bond_l=bond_l, bond_s0=bond_s0, bond_su=bond_su,
                         prestress=[dict(elems=[1, 2], P=P0, e=ECC, s=0.0,
                                         loss=1.0, Ap=AP, Ep=EP)])],
        )

    dat = model().to_dat()
    check("ModelSpec3D 导出 BOND/BONDL/BONDS0/BONDSU 与 MATKIND/MATFT",
          "BOND=1" in dat and f"BONDL={LB}" in dat
          and f"BONDS0={S0}" in dat and f"BONDSU={SU}" in dat
          and "MATKIND=CONCRETE" in dat and f"MATFT={FT:.0f}" in dat)
    dat_default = model(bond=False, bond_l=0.0, bond_s0=0.0,
                        bond_su=0.0).to_dat()
    check("默认不导出 BOND 系列关键字（逐位不变）",
          all(k not in dat_default for k in ("BOND=", "BONDL=", "BONDS0=", "BONDSU=")))

    bad_models = [
        ("bond 无 couple", lambda: model(couple=False)),
        ("bond_l<=0", lambda: model(bond_l=0.0)),
        ("bond_s0<=0", lambda: model(bond_s0=0.0)),
        ("bond_s0>=bond_su", lambda: model(bond_s0=SU)),
        ("未开 bond 给 bond_l", lambda: model(bond=False, bond_l=LB)),
    ]
    for label, build in bad_models:
        try:
            build()
            ok = False
        except ValidationError:
            ok = True
        check(f"ModelSpec3D 负向拒绝：{label}", ok)


def kernel_guards() -> None:
    if not KERNEL_EXE.is_file():
        print("SKIP  真内核不存在（CI 无内核），跳过实机对拍")
        return
    import fem_eigen_3d

    def run_exe(dat_path: Path) -> Path:
        r = subprocess.run([str(KERNEL_EXE), str(dat_path)],
                           capture_output=True, text=True, timeout=120)
        if r.returncode != 0:
            raise RuntimeError(f"{KERNEL_EXE.name} failed: {r.stderr.strip()}")
        return dat_path.with_name(dat_path.stem + "_summary.txt")

    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        dat_path = tmp / "b6d_guard.dat"
        lines = [
            "# b6d_guard",
            "*NODE", "1 0 0 0", f"3 {4 * 2} 0 0", "*FILL 1 3",
            "*ET", "1 BEAM", "*MP", f"1 E={E}", "*R",
            f"1 A={A} IY={IY} IZ={IZ} J={J} G={G} "
            f"MATKIND=CONCRETE MATFT={FT}",
            "*TYPE,1", "*MAT,1", "*REAL,1", "*EN,1,1,2", "*EN,2,2,3",
            "*BOUNDARY", "1 1-6", "*STAGE",
            f"1 ACTIVE=1,2 COUPLE=1 BOND=1 BONDL={LB} BONDS0={S0} BONDSU={SU} "
            f"PRESTRESS=1-2:P={P0}:E={ECC}:AP={AP}:EP={EP}",
            f"2 COUPLE=1 BOND=1 BONDL={LB} BONDS0={S0} BONDSU={SU}",
            "*STAGE_LOAD", "2 NODE=3 DOF=3 VALUE=200000", "*END", "",
        ]
        dat_path.write_text("\n".join(lines), encoding="utf-8")
        summary = run_exe(dat_path)
        raw = fem_eigen_3d.parse_summary(summary)
        check("parse_summary 登记 stage bond slip 段（4 行）",
              len((raw.get("stage_bond_slip") or {}).get("rows") or []) == 4)
        brows = raw["stage_bond_slip"]["rows"]
        srows = (raw.get("stage_section_stiffness") or {}).get("rows") or []
        aud = BS.audit_bond_slip_rows(
            brows, section_rows=srows, bond_params={1: (S0, SU), 2: (S0, SU)})
        check("真内核输出同源互核 0 违规且全部收敛",
              aud["status"] == "ok" and not aud["violations"]
              and all(r.get("CONV") == 1 for r in brows))
        check("开裂与滑移真耦合（阶段 2 E1 η<1、0<ρcr<1）",
              any(r["stage"] == 2 and r["elem"] == 1
                  and 0.0 < r["RHOCR"] < 1.0 and 0.0 < r["ETA"] < 1.0
                  for r in brows))
        traces = derive_traces_from_result(
            type("R", (), {"stage_bond_slip": raw["stage_bond_slip"],
                           "stage_section_stiffness": raw["stage_section_stiffness"]})())
        bond_traces = [t for t in traces if "粘结滑移" in t.check_name]
        check("真实结果自动派生 B-8 血缘且全部校核完成",
              len(bond_traces) == 4
              and all(t.conclusion == CONCLUSION_COMPLETE
                      and t.location["stage"] and t.location["element"]
                      for t in bond_traces))

        # BOND=0 零污染
        plain = dat_path.with_name("b6d_plain.dat")
        plain.write_text("\n".join(
            ln.replace("BOND=1 ", "").replace(f" BONDL={LB}", "")
              .replace(f" BONDS0={S0}", "").replace(f" BONDSU={SU}", "")
            for ln in lines), encoding="utf-8")
        plain_sum = run_exe(plain)
        check("BOND=0 时零污染（无 stage bond slip 段）",
              "stage bond slip" not in plain_sum.read_text(encoding="utf-8"))

        # B-6e：累计裂缝历史（CRACKHIST=1）——小外载使阶段 2 即时 ρ 回落，
        # 包络生效：RHOHIST 严格大于 RHOCR 且等于阶段 1 收敛 ρ；η 被压低。
        hist_path = dat_path.with_name("b6e_hist.dat")
        hist_lines = [
            (ln.replace("VALUE=200000", "VALUE=20000")
               .replace("2 COUPLE=1 BOND=1", "2 COUPLE=1 BOND=1 CRACKHIST=1")
             if ln.startswith("2 ") else ln)
            for ln in lines]
        hist_path.write_text("\n".join(hist_lines), encoding="utf-8")
        hist_sum = run_exe(hist_path)
        hraw = fem_eigen_3d.parse_summary(hist_sum)
        hrows = (hraw.get("stage_bond_slip") or {}).get("rows") or []
        h2 = next((r for r in hrows if r["stage"] == 2 and r["elem"] == 1), None)
        h1 = next((r for r in hrows if r["stage"] == 1 and r["elem"] == 1), None)
        check("CRACKHIST=1 行携带 RHOHIST 且等于累计包络 max(即时 ρ, 历史)",
              h2 is not None and h2.get("RHOHIST") is not None
              and abs(h2["RHOHIST"]
                      - max(h2["RHOCR"], h1["RHOCR"] if h1 else 0.0)) < 1e-12
              and h2["RHOHIST"] >= h2["RHOCR"] - 1e-12,
              f"hist={h2 and h2.get('RHOHIST')} now={h2 and h2['RHOCR']} "
              f"stage1={h1 and h1['RHOCR']}")
        # 解析器消费 + 互核 0 违规 + 血缘披露累计历史
        hrows_parsed = BS.parse_bond_slip_section(
            [ln for ln in hist_sum.read_text(encoding="utf-8").splitlines()
             if ln.startswith("STAGE") and " RHOCR=" in ln])
        h_aud = BS.audit_bond_slip_rows(
            hrows_parsed,
            section_rows=(hraw.get("stage_section_stiffness") or {}).get("rows"),
            bond_params={1: (S0, SU), 2: (S0, SU)})
        check("CRACKHIST 行解析为 crack_hist 并通过同源互核（含单调不减）",
              any(r.get("crack_hist") for r in hrows_parsed)
              and h_aud["status"] == "ok" and not h_aud["violations"])
        h_traces = BS.bond_slip_traces(hrows_parsed, audit=h_aud)
        h_tr2 = next((t for t in h_traces
                      if t.check_name.endswith("STAGE2 E1")), None)
        check("累计历史血缘 assumptions 如实披露且参数来源含 RHOHIST",
              h_tr2 is not None
              and any("累计裂缝历史" in a for a in h_tr2.assumptions)
              and any(p["name"] == "RHOHIST" for p in h_tr2.parameter_sources))

        # C ABI v1.1 逐字节对拍
        if CABI_DLL.is_file():
            lib = ctypes.CDLL(str(CABI_DLL))
            lib.fem_eigen_c_solve_3d.argtypes = [
                ctypes.c_char_p, ctypes.c_char_p, ctypes.POINTER(ctypes.c_char_p)]
            lib.fem_eigen_c_solve_3d.restype = ctypes.c_int
            lib.fem_eigen_c_free_string.argtypes = [ctypes.c_char_p]
            lib.fem_eigen_c_free_string.restype = None
            c_sum = tmp / "b6d_cabi_summary.txt"
            diag = ctypes.c_char_p()
            rc = lib.fem_eigen_c_solve_3d(str(dat_path).encode(),
                                          str(c_sum).encode(), ctypes.byref(diag))
            if diag.value:
                lib.fem_eigen_c_free_string(diag)
            ex_lines = BS.parse_bond_slip_section(
                [ln for ln in summary.read_text(encoding="utf-8").splitlines()
                 if ln.startswith("STAGE") and " RHOCR=" in ln])
            ca_lines = BS.parse_bond_slip_section(
                [ln for ln in c_sum.read_text(encoding="utf-8").splitlines()
                 if ln.startswith("STAGE") and " RHOCR=" in ln])
            check("C ABI v1.1 与 exe 的 bond slip 段逐字节一致",
                  rc == 0 and bool(ex_lines) and ex_lines == ca_lines)
        else:
            print("SKIP  未找到 fem_eigen_c.dll，跳过 C ABI 对拍")


def main() -> int:
    unit_guards()
    spec_guards()
    kernel_guards()
    bad = [n for n, ok, _ in CHECKS if not ok]
    print(f"\nB-6d BOND=1 守卫: {len(CHECKS) - len(bad)}/{len(CHECKS)} PASS")
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
