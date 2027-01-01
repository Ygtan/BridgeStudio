#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第 105 批：MCT 离散单元导出/往返与 canonical 过滤守卫。

修复旧 canonical 把 MASS/SPRING/DAMP/INERTER 一律默认成 BEAM3D 的缺陷：
1. `MASS` 不再被写成零长度 BEAM，聚合为 canonical `nodal_masses` → `*NODALMASS`；
2. `SPRING`（两节点全局单自由度）聚合为 `elastic_links` → `*ELASTICLINK GEN`；
3. 离散单元专用的实常数/类型不再污染连续杆系截面或触发伪 G 缺失告警；
4. 刚体 CE 的 MASS 占位（role=dof_placeholder）与 DAMP/INERTER 显式跳过并告警；
5. MASS edof=0 → 三平动一致质量；SPRING edof=0 → 内核默认 UY(DOF2)；
6. N,M 与 KN,MM 两种输入导出/回读后静力、模态与离散参数一致；
7. ANSYS/Abaqus 不生成伪离散单元，并在文件与 export_all warnings 明示边界。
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

from console_utf8 import setup_console  # noqa: E402

setup_console()

import export_formats as EF  # noqa: E402
import mct_io  # noqa: E402
from midas_link_transfer import FEMConstraint, LinkTransfer  # noqa: E402
from model_spec_3d import (  # noqa: E402
    Element3D, ElemTypeDef3D, Material3D, ModelSpec3D, Node3D,
    RealConst3D, validate_model_3d,
)

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}"
          + (f"  [{detail}]" if detail else ""))


def near(a: float, b: float, rel: float = 1e-9, abs_: float = 0.0) -> bool:
    return abs(a - b) <= max(abs_, rel * max(abs(a), abs(b)))


def _discrete_mct(mm: bool = False) -> str:
    if mm:
        unit, grav, x2 = "KN, MM", "9806", "1000"
        E, sec_a, sec_i, sec_j = "200", "10000", "1e8", "2e8"
        sd_x, sr_x, load_x = "2000", "3e9", "1"
        mx, rmx = "0.001", "2000"
    else:
        unit, grav, x2 = "N, M", "9.806", "1"
        E, sec_a, sec_i, sec_j = "2e11", "0.01", "1e-4", "2e-4"
        sd_x, sr_x, load_x = "2e9", "3e9", "1000"
        mx, rmx = "1000", "2000"
    lines = [
        "*VERSION", "8.8.5", "*UNIT", unit, "*STRUCTYPE",
        f"0, 0, {grav}, 0, NO, NO", "*MATERIAL",
        f"1, USER, MAT1, 0, 0, 0, 0, NO, 0, 2, {E}, 0.3, 1e-5, 0, 0",
        "*SECTION", "1, VALUE, SEC1, CC, 0, 0, 0, 0, 0, 0",
        f"{sec_a}, {sec_a}, {sec_a}, {sec_j}, {sec_i}, {sec_i}",
        "0, 0, 0, 0, 0, 0, 0, 0, 0, 0",
        "*NODE", "1, 0, 0, 0", f"2, {x2}, 0, 0", "*ELEMENT",
        "1, BEAM, 1, 1, 1, 2, 0, 0, 0",
        "*CONSTRAINT", "1, 111111,", "2, 011111,",
        "*ELASTICLINK",
        f"101, 1, 2, GEN, 0, NO, NO, NO, NO, NO, NO, "
        f"{sd_x}, 0, 0, {sr_x}, 0, 0, NO, 0, 0, GRP",
        "*NODALMASS", f"2, {mx}, 0, 0, {rmx}, 0, 0",
        "*STLDCASE", "DL, D, 恒载", "*USE-STLD, DL", "*CONLOAD",
        f"2, {load_x}, 0, 0, 0, 0, 0,", "*ENDDATA",
    ]
    return "\n".join(lines) + "\n"


def _discrete_maps(model) -> tuple[dict[tuple[int, int], float],
                                   list[tuple[int, int, int, float]]]:
    kinds = {t.id: t.kind for t in model.etypes}
    masses: dict[tuple[int, int], float] = {}
    springs: list[tuple[int, int, int, float]] = []
    for e in sorted(model.elements, key=lambda x: x.id):
        k = kinds.get(e.etype)
        if k == "MASS":
            key = (int(e.n1), int(e.edof))
            masses[key] = masses.get(key, 0.0) + float(e.point_mass)
        elif k == "SPRING":
            springs.append((int(e.n1), int(e.n2), int(e.edof), float(e.spring_k)))
    return masses, sorted(springs)


def _direct_discrete_model() -> ModelSpec3D:
    """TRUSS 与离散单元共用 real=1，且覆盖 MASS/SPRING 的默认 edof=0。"""
    return ModelSpec3D(
        title="direct_discrete",
        nodes=[Node3D(id=1, x=0, y=0, z=0), Node3D(id=2, x=1, y=0, z=0)],
        materials=[Material3D(id=1, E=2e11, dens=0.0)],
        reals=[RealConst3D(id=1, A=0.01, IY=1e-4, IZ=1e-4, J=2e-4)],
        etypes=[ElemTypeDef3D(id=1, kind="TRUSS", mat=1, real=1),
                ElemTypeDef3D(id=2, kind="MASS", mat=1, real=1),
                ElemTypeDef3D(id=3, kind="SPRING", mat=1, real=1)],
        elements=[
            Element3D(id=1, etype=1, n1=1, n2=2),
            Element3D(id=2, etype=2, n1=2, n2=2, edof=1, point_mass=10.0),
            Element3D(id=3, etype=2, n1=1, n2=1, edof=0, point_mass=5.0),
            Element3D(id=4, etype=3, n1=1, n2=2, edof=1, spring_k=100.0),
            Element3D(id=5, etype=3, n1=2, n2=1, edof=0, spring_k=200.0),
        ],
    )


def group_offline() -> None:
    print("[1] *NODALMASS / *ELASTICLINK GEN 往返与 canonical 分离（离线）")
    with tempfile.TemporaryDirectory(prefix="bs_mct_discrete_") as td:
        tmp = Path(td)
        for mm in (False, True):
            label = "KN,MM" if mm else "N,M"
            imp0 = mct_io.read_mct_text(_discrete_mct(mm), title=label)
            masses0, springs0 = _discrete_maps(imp0.model)
            want_masses = {(2, 1): 1000.0, (2, 4): 2000.0}
            want_springs = [(1, 2, 1, 2e9), (1, 2, 4, 3e9)]
            springs_ok = len(springs0) == len(want_springs) and all(
                (a, b, c) == (wa, wb, wc) and near(k, wk, 1e-12)
                for (a, b, c, k), (wa, wb, wc, wk)
                in zip(springs0, want_springs))
            check(f"{label} 输入解析为 2 个 MASS + 2 个 SPRING",
                  imp0.ok and not validate_model_3d(imp0.model)[0]
                  and masses0 == want_masses and springs_ok,
                  f"masses={masses0} springs={springs0}")

            canonical, warns = EF.to_canonical(imp0.model)
            kinds = [t["kind"] for t in canonical["element_types"]]
            rc_kinds = [r["kind"] for r in canonical["real_constants"]]
            check(f"{label} canonical 只保留连续 BEAM3D，离散单元单独归档",
                  kinds == ["BEAM3D"] and len(canonical["elements"]) == 1
                  and rc_kinds == ["BEAM3D"]
                  and canonical["elastic_links"] == [
                      {"node_i": 1, "node_j": 2,
                       "stiffness": [2e9, 0.0, 0.0, 3e9, 0.0, 0.0]}]
                  and canonical["nodal_masses"] == [
                      {"node_id": 2, "mX": 1000.0, "mY": 0.0, "mZ": 0.0,
                       "rmX": 2000.0, "rmY": 0.0, "rmZ": 0.0}]
                  and not any("G 缺失" in w for w in warns),
                  f"kinds={kinds} rc={rc_kinds}")

            p1 = tmp / f"write_mct_{'mm' if mm else 'm'}.mct"
            mct_io.write_mct(imp0.model, p1)
            t1 = p1.read_text(encoding="utf-8")
            p2 = tmp / f"write_canonical_{'mm' if mm else 'm'}.mct"
            EF.write_midas_file(canonical, str(p2))
            t2 = p2.read_text(encoding="utf-8")
            check(f"{label} write_mct / write_midas_file 均写 *ELASTICLINK + *NODALMASS",
                  all(x in t1 for x in ("*ELASTICLINK", "*NODALMASS", "GEN, 0,"))
                  and all(x in t2 for x in ("*ELASTICLINK", "*NODALMASS", "GEN, 0,"))
                  and sum(1 for ln in t1.splitlines() if ", BEAM," in ln) == 1
                  and sum(1 for ln in t2.splitlines() if ", BEAM," in ln) == 1,
                  f"beam_lines={sum(1 for ln in t1.splitlines() if ', BEAM,' in ln)}")

            for tag, txt in (("write_mct", t1), ("canonical", t2)):
                back = mct_io.read_mct_text(txt)
                masses1, springs1 = _discrete_maps(back.model)
                beams = [e for e in back.model.elements
                         if e.etype == 1]
                check(f"{label} {tag} 回读：MASS/SPRING 参数与连续梁不变",
                      back.ok and not validate_model_3d(back.model)[0]
                      and beams and beams[0].n1 == 1 and beams[0].n2 == 2
                      and masses1 == want_masses
                      and len(springs1) == 2
                      and [(x[0], x[1], x[2]) for x in springs1]
                          == [(x[0], x[1], x[2]) for x in want_springs]
                      and all(near(x[3], y[3], 1e-12)
                              for x, y in zip(springs1, want_springs))
                      and not any("NODALMASS" in x or "ELASTICLINK" in x
                                  for x in back.losses),
                      f"masses={masses1} springs={springs1} errs={back.errors[:1]}")

    print("\n[2] 离散实常数不污染截面、默认 edof 与占位/不支持单元")
    dm = _direct_discrete_model()
    cv, warns = EF.to_canonical(dm)
    check("TRUSS+离散共用 real=1 只生成 1 份 TRUSS3D 截面，不误拆 BEAM3D",
          len(cv["real_constants"]) == 1
          and cv["real_constants"][0]["kind"] == "TRUSS3D"
          and [t["kind"] for t in cv["element_types"]] == ["TRUSS3D"]
          and len(cv["elements"]) == 1
          and not any("G 缺失" in w for w in warns),
          f"rc={cv['real_constants']} warns={warns}")
    nm = {x["node_id"]: x for x in cv["nodal_masses"]}
    check("MASS edof=0→mX=mY=mZ，edof=1→仅 mX；同节点/DOF 累加",
          nm[1]["mX"] == nm[1]["mY"] == nm[1]["mZ"] == 5.0
          and nm[1]["rmX"] == 0.0 and nm[2]["mX"] == 10.0
          and nm[2]["mY"] == nm[2]["mZ"] == 0.0,
          str(cv["nodal_masses"]))
    check("SPRING edof=1→DOF1，edof=0（内核默认）→DOF2，反向节点对合并",
          cv["elastic_links"] == [{"node_i": 1, "node_j": 2,
                                    "stiffness": [100.0, 200.0, 0.0, 0.0, 0.0, 0.0]}],
          str(cv["elastic_links"]))

    with tempfile.TemporaryDirectory(prefix="bs_mct_discrete2_") as td:
        tmp = Path(td)
        p = tmp / "direct.mct"
        mct_io.write_mct(dm, p)
        txt = p.read_text(encoding="utf-8")
        back = mct_io.read_mct_text(txt)
        masses, springs = _discrete_maps(back.model)
        check("默认 edof 经 MCT 往返：节点1 三向 5 kg、DOF2 弹簧 200 N/m",
              back.ok and masses.get((1, 1)) == 5.0
              and masses.get((1, 2)) == 5.0 and masses.get((1, 3)) == 5.0
              and masses.get((2, 1)) == 10.0
              and (1, 2, 2, 200.0) in [(a, b, c, round(d, 9))
                                       for a, b, c, d in springs],
              f"masses={masses} springs={springs}")

        # 刚体 CE 的 MASS 占位不得导出为真实质量。
        base = ModelSpec3D(
            title="ce_placeholder",
            nodes=[Node3D(id=1, x=0, y=0, z=0), Node3D(id=2, x=1, y=0, z=0),
                   Node3D(id=3, x=2, y=0, z=0)],
            materials=[Material3D(id=1, E=2e11, dens=0.0)],
            reals=[RealConst3D(id=1, A=0.01, IY=1e-4, IZ=1e-4, J=2e-4)],
            etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
            elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        )
        tr = LinkTransfer(constraints=(
            FEMConstraint(id=1, constant=0.0,
                          terms=((2, 4, 1.0), (3, 4, -1.0))),),)
        linked = tr.apply(base)
        ph = [e for e in linked.elements if e.role == "dof_placeholder"]
        cv2, w2 = EF.to_canonical(linked)
        p2 = tmp / "placeholder.mct"
        EF.write_midas_file(cv2, str(p2))
        t2 = p2.read_text(encoding="utf-8")
        check("CE 的 MASS 占位 role=dof_placeholder 被跳过，且显式告警 *CE 未导出",
              len(ph) == 1 and cv2["nodal_masses"] == []
              and len(cv2["elements"]) == 1 and "*NODALMASS" not in t2
              and any("*CE" in w and "不还原" in w for w in w2)
              and "role" not in ph[0].model_dump()
              and "dof_placeholder" not in ph[0].model_dump_json(),
              f"placeholder={len(ph)} warns={w2}")

        # DAMP / INERTER 不能被误写成 BEAM。
        extra = ModelSpec3D(
            title="damp_inerter",
            nodes=[Node3D(id=1, x=0, y=0, z=0), Node3D(id=2, x=1, y=0, z=0)],
            materials=[Material3D(id=1, E=2e11, dens=0.0)],
            reals=[RealConst3D(id=1, A=0.01, IY=1e-4, IZ=1e-4, J=2e-4)],
            etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1),
                    ElemTypeDef3D(id=2, kind="DAMP", mat=1, real=1),
                    ElemTypeDef3D(id=3, kind="INERTER", mat=1, real=1)],
            elements=[Element3D(id=1, etype=1, n1=1, n2=2),
                      Element3D(id=2, etype=2, n1=1, n2=2, edof=1, damp_c=2.0),
                      Element3D(id=3, etype=3, n1=1, n2=2, edof=1, inerter_b=3.0)],
        )
        cv3, w3 = EF.to_canonical(extra)
        p3 = tmp / "unsupported.mct"
        EF.write_midas_file(cv3, str(p3))
        t3 = p3.read_text(encoding="utf-8")
        check("DAMP/INERTER 被过滤且告警，不生成额外 BEAM/截面",
              len(cv3["elements"]) == 1 and len(cv3["element_types"]) == 1
              and len(cv3["real_constants"]) == 1
              and sum(1 for ln in t3.splitlines() if ", BEAM," in ln) == 1
              and any("DAMP" in w and "INERTER" in w for w in w3),
              str(w3))

        # ANSYS/Abaqus 不生成离散单元，并在文件与 export_all 中说明。
        imp0 = mct_io.read_mct_text(_discrete_mct(False))
        out = EF.export_all(imp0.model, str(tmp / "all"), stem="disc")
        ans = Path(out["paths"]["ansys"]).read_text(encoding="utf-8")
        abq = Path(out["paths"]["abaqus"]).read_text(encoding="utf-8")
        check("ANSYS/Abaqus 只写连续 BEAM，文件/warnings 明示 MCT 离散边界",
              ans.count("EN,") == 1 and abq.count("*Element,") == 1
              and "*ELASTICLINK GEN" in ans and "*NODALMASS" in ans
              and "*ELASTICLINK GEN" in abq and "*NODALMASS" in abq
              and any("*ELASTICLINK GEN" in w and "ANSYS/Abaqus" in w
                      for w in out["warnings"])
              and any("*NODALMASS" in w and "ANSYS/Abaqus" in w
                      for w in out["warnings"]),
              f"EN={ans.count('EN,')} EL={abq.count('*Element,')}")

        # 无离散单元时零污染。
        plain = ModelSpec3D(
            title="plain",
            nodes=[Node3D(id=1, x=0, y=0, z=0), Node3D(id=2, x=1, y=0, z=0)],
            materials=[Material3D(id=1, E=2e11, dens=0.0)],
            reals=[RealConst3D(id=1, A=0.01, IY=1e-4, IZ=1e-4, J=2e-4, G=7.7e10)],
            etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
            elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        )
        cv0, _ = EF.to_canonical(plain)
        p0 = tmp / "plain.mct"
        EF.write_midas_file(cv0, str(p0))
        t0 = p0.read_text(encoding="utf-8")
        check("无离散单元：canonical 空表且 MCT 不写 *NODALMASS/*ELASTICLINK",
              cv0["nodal_masses"] == [] and cv0["elastic_links"] == []
              and "*NODALMASS" not in t0 and "*ELASTICLINK" not in t0)


def group_real_kernel() -> None:
    print("\n[3] 真实 FEM-Eigen 3D：离散单元往返后的静力/模态一致（无内核时 SKIP）")
    try:
        from fem_eigen_3d import fem_eigen_3d_available
        from solver_3d import solve
    except Exception as exc:  # noqa: BLE001
        print(f"  SKIP 真实离散往返（{exc}）")
        return
    if not fem_eigen_3d_available():
        print("  SKIP 真实离散往返（缺 example_3d_grillage.exe）")
        return

    want_u = 1000.0 / (2e9 + 2e9)
    want_f = math.sqrt(4e9 / 1000.0) / (2.0 * math.pi)
    with tempfile.TemporaryDirectory(prefix="bs_mct_discrete_real_") as td:
        tmp = Path(td)
        for mm in (False, True):
            label = "KN,MM" if mm else "N,M"
            m0_imp = mct_io.read_mct_text(_discrete_mct(mm))
            m0 = m0_imp.model
            p = tmp / f"{label}.mct"
            mct_io.write_mct(m0, p)
            m1_imp = mct_io.read_mct_text(p.read_text(encoding="utf-8"))
            m1 = m1_imp.model
            r0 = solve(m0_imp.solve_model(), out_dir=tmp / f"orig_{label}")
            r1 = solve(m1_imp.solve_model(), out_dir=tmp / f"round_{label}")
            u0, u1 = (r.final_disp.get((2, 1), math.nan) for r in (r0, r1))
            f0 = float((r0.modal or {}).get("modes", [{}])[0].get("f", math.nan))
            f1 = float((r1.modal or {}).get("modes", [{}])[0].get("f", math.nan))
            check(f"{label} 原模型/往返模型静力 u 均命中 2.5e-7 m",
                  near(u0, want_u, 1e-6) and near(u1, want_u, 1e-6),
                  f"u0={u0:.9g} u1={u1:.9g}")
            check(f"{label} 原模型/往返模型模态 f 均命中 sqrt(4e9/1000)/(2π)",
                  near(f0, want_f, 1e-6) and near(f1, want_f, 1e-6),
                  f"f0={f0:.9g} f1={f1:.9g} want={want_f:.9g}")


def main() -> int:
    group_offline()
    group_real_kernel()
    passed = sum(1 for _, ok, _ in CHECKS if ok)
    print("\n" + "=" * 74)
    print(f"  {passed}/{len(CHECKS)} 通过")
    print("=" * 74)
    return 0 if passed == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
