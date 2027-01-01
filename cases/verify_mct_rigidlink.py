#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第 97 批：Midas *RIGIDLINK 主从刚体约束经 *CE 进入 FEM-Eigen 3D 守卫。

覆盖三件事：
1. Midas Rigid Link 六位 DOF 编码与刚体位移关系 ``u_s = u_m + θ×r``
   （同时约束平动/转动时必须有主从坐标，不再退化成等自由度）；
2. MCT 的 ``*RIGIDLINK`` 段解析为 ModelSpec3D.ces，单位换算后用米制力臂，
   不再出现在 losses 的“刚性连接未还原”里；
3. 有 FEM-Eigen 3D 内核时，用悬臂梁末端刚臂的闭式解验证真实 *CE 求解
   （平动 + 转动 + 力臂符号），无内核/无 exe 时该组 SKIP，离线组仍完整通过。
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

import mct_io  # noqa: E402
from midas_link_transfer import (  # noqa: E402
    rigid_dof_flags, rigid_link_equations, rigid_link_to_fem,
)
from model_spec_3d import validate_model_3d  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}"
          + (f"  [{detail}]" if detail else ""))


def _terms(ce) -> dict[tuple[int, int], float]:
    out: dict[tuple[int, int], float] = {}
    for t in ce.terms:
        if hasattr(t, "node"):
            node, dof, coef = int(t.node), int(t.dof), float(t.coef)
        else:
            node, dof, coef = int(t[0]), int(t[1]), float(t[2])
        key = (node, dof)
        out[key] = out.get(key, 0.0) + coef
    return out


def _close(a: float, b: float, rel: float = 1e-5, abs_tol: float = 1e-8) -> bool:
    return abs(float(a) - float(b)) <= max(abs_tol, rel * max(abs(a), abs(b)))


def _rigid_mct(*, mm: bool = False, with_rigid: bool = True) -> str:
    """一根 10 m 悬臂梁 + 末端 1 m 刚臂的 MCT；mm=True 用 KN/MM 口径。"""
    if mm:
        # KN, MM：E 单位 kN/mm²，200 kN/mm² = 2e11 Pa（与 N, M 的 2e11 Pa 同材）
        E, A, I, J = 200.0, 1.0e4, 1.0e8, 2.0e8
        x1, x2, x3 = 0.0, 10000.0, 11000.0
        pz = -1.0                 # kN
    else:
        E, A, I, J = 2.0e11, 0.01, 1.0e-4, 2.0e-4
        x1, x2, x3 = 0.0, 10.0, 11.0
        pz = -1000.0              # N
    lines = [
        "*VERSION", "8.8.5",
        "*UNIT", "KN, MM" if mm else "N, M",
        "*STRUCTYPE", "0, 0, 9.806, 0, NO, NO",
        "*MATERIAL",
        f"1, USER, MAT1, 0, 0, 0, 0, NO, 0, 2, {E!r}, 0.3, 1e-5, 0, 0",
        "*SECTION",
        "1, VALUE, SEC1, CC, 0, 0, 0, 0, 0, 0",
        f"{A!r}, {A!r}, {A!r}, {J!r}, {I!r}, {I!r}",
        "0, 0, 0, 0, 0, 0, 0, 0, 0, 0",
        "0, 0, 0, 0, 0, 0, 0, 0, 0, 0",
        "*NODE",
        f"1, {x1!r}, 0, 0", f"2, {x2!r}, 0, 0", f"3, {x3!r}, 0, 0",
        "*ELEMENT", "1, BEAM, 1, 1, 1, 2, 0, 0, 0",
        "*CONSTRAINT", "1, 111111,",
    ]
    if with_rigid:
        lines += ["*RIGIDLINK", "2, 111111, 3,"]
    lines += [
        "*STLDCASE", "DL, D, 恒载", "*USE-STLD, DL",
        "*CONLOAD", f"3, 0, 0, {pz!r}, 0, 0, 0,", "*ENDDATA",
    ]
    return "\n".join(lines) + "\n"


def group_rigid_geometry() -> None:
    print("[1] Midas 刚性主从约束自由度编码与刚体位移关系（离线）")
    check("六位编码 DX/DY/DZ/RX/RY/RZ 位序",
          rigid_dof_flags(111111) == (True,) * 6
          and rigid_dof_flags(110001) == (True, True, False, False, False, True)
          and rigid_dof_flags(1000) == (False, False, True, False, False, False))

    # Rigid Plane Connection in GCS X-Y: 仅 DX,DY,RZ；r=(5,5,0)
    planar = rigid_link_equations(
        4, [2], 110001, node_coords={4: (25.0, 0.0, 0.0),
                                     2: (30.0, 5.0, 0.0)})
    pt = [_terms(c) for c in planar]
    planar_ok = len(planar) == 3
    if planar_ok:
        planar_ok = (
            _close(pt[0].get((4, 1), 0.0), -1.0)
            and _close(pt[0].get((2, 1), 0.0), 1.0)
            and _close(pt[0].get((4, 6), 0.0), 5.0)
            and _close(pt[1].get((4, 2), 0.0), -1.0)
            and _close(pt[1].get((2, 2), 0.0), 1.0)
            and _close(pt[1].get((4, 6), 0.0), -5.0)
            and _close(pt[2].get((2, 6), 0.0), 1.0)
            and _close(pt[2].get((4, 6), 0.0), -1.0)
            and not any(d in (4, 5) for t in pt for _, d in t)
        )
    check("XY 平面刚接（110001）生成 ux/uy 随 RZ 力臂耦合与 rz 相等",
          planar_ok, f"CE={len(planar)}")

    # Rigid Body Connection: 6 个自由度；r=(1,2,3)
    full = rigid_link_equations(
        1, [2], 111111,
        node_coords={1: (0.0, 0.0, 0.0), 2: (1.0, 2.0, 3.0)})
    ft = [_terms(c) for c in full]
    full_ok = len(full) == 6
    if full_ok:
        full_ok = (
            _close(ft[0].get((1, 5), 0.0), -3.0)
            and _close(ft[0].get((1, 6), 0.0), 2.0)
            and _close(ft[1].get((1, 6), 0.0), -1.0)
            and _close(ft[1].get((1, 4), 0.0), 3.0)
            and _close(ft[2].get((1, 4), 0.0), -2.0)
            and _close(ft[2].get((1, 5), 0.0), 1.0)
            and all(_close(ft[i].get((2, i + 1), 0.0), 1.0)
                    and _close(ft[i].get((1, i + 1), 0.0), -1.0)
                    for i in range(6))
        )
    check("全三维刚接（111111）生成 u_s=u_m+θ×r 与 θ_s=θ_m 六条方程",
          full_ok, f"CE={len(full)}")

    legacy = rigid_link_to_fem([type("L", (), {
        "master": 1, "slaves": [2, 3], "dof": 1000})()])
    check("仅约束平动 DZ 的旧调用无需坐标，仍按两从节点各 1 条 CE",
          len(legacy.constraints) == 2
          and all(len(c.terms) == 2 for c in legacy.constraints))

    rejected = True
    for args, kwargs in (
        ((1, [2], 111111), {}),                       # 缺坐标
        ((1, [1], 1000), {}),                         # 主从相同
        ((1, [2, 2], 1000), {}),                      # 从节点重复
        ((1, [2], 0), {}),                            # 全自由
        ((1, [99], 111111), {"node_coords": {1: (0, 0, 0)}}),  # 缺节点
    ):
        try:
            rigid_link_equations(*args, **kwargs)
            rejected = False
        except ValueError:
            pass
    check("缺坐标/主从相同/从节点重复/DOF=0/未知节点均显式拒绝", rejected)


def group_mct_import() -> None:
    print("\n[2] MCT *RIGIDLINK 解析为 *CE、单位换算与零污染（离线）")
    imp = mct_io.read_mct_text(_rigid_mct())
    errs, _ = validate_model_3d(imp.model)
    check("MCT 导入成功且 *RIGIDLINK 不再进入 losses",
          imp.ok and not imp.errors and not any("RIGIDLINK" in x for x in imp.losses),
          f"errors={imp.errors[:1]} losses={imp.losses[:1]}")
    ce_lines = [x for x in imp.model.to_dat().splitlines() if x.startswith("*CE")]
    check("*RIGIDLINK 生成 6 条 *CE 并写入 .dat，ModelSpec 校验通过",
          len(imp.model.ces) == 6 and len(ce_lines) == 7 and not errs,
          f"ces={len(imp.model.ces)} dat_lines={len(ce_lines)} errs={errs[:1]}")
    # r=(1,0,0) 时：uy_s - uy_m - rz_m = 0；uz_s - uz_m + ry_m = 0
    ce_y = next((c for c in imp.model.ces if (3, 2) in _terms(c)), None)
    ce_z = next((c for c in imp.model.ces if (3, 3) in _terms(c)), None)
    check("MCT 导入的米制力臂进入 DY/DZ 方程（rz/ry 符号正确）",
          ce_y is not None and ce_z is not None
          and _close(_terms(ce_y).get((2, 6), 0.0), -1.0)
          and _close(_terms(ce_z).get((2, 5), 0.0), 1.0),
          "" if ce_y is not None and ce_z is not None else "缺方程")

    imp_mm = mct_io.read_mct_text(_rigid_mct(mm=True))
    ce_y_mm = next((c for c in imp_mm.model.ces if (3, 2) in _terms(c)), None)
    check("KN, MM 文件先换算节点坐标，CE 力臂仍为 1 m（不是 1000）",
          imp_mm.ok and ce_y_mm is not None
          and _close(_terms(ce_y_mm).get((2, 6), 0.0), -1.0),
          f"coef={_terms(ce_y_mm).get((2, 6)) if ce_y_mm else None}")

    imp0 = mct_io.read_mct_text(_rigid_mct(with_rigid=False))
    check("无 *RIGIDLINK 的 MCT 不生成 *CE（默认零污染）",
          imp0.ok and not imp0.model.ces and "*CE" not in imp0.model.to_dat())

    def _bad(tail: str) -> mct_io.MctImport:
        txt = _rigid_mct(with_rigid=False).replace(
            "*STLDCASE", tail + "\n*STLDCASE", 1)
        return mct_io.read_mct_text(txt)

    bads = [
        _bad("*RIGIDLINK\n2, 110001, 99,"),       # 不存在从节点
        _bad("*RIGIDLINK\n2, 123456, 3,"),       # 非法 DOF
        _bad("*RIGIDLINK\n2, 111111, 2,"),       # 主从相同
        _bad("*RIGIDLINK\n2, 111111, 3 3,"),     # 从节点重复
        _bad("*RIGIDLINK\n2,"),                  # 行缺字段
    ]
    check("非法 *RIGIDLINK 逐条进入 errors，不让模型静默少约束",
          all(not x.ok and any("RIGIDLINK" in e for e in x.errors) for x in bads),
          f"ok={[x.ok for x in bads]}")


def group_real_kernel() -> None:
    print("\n[3] 真实 FEM-Eigen 3D：悬臂梁末端刚臂闭式解验证（无内核时 SKIP）")
    try:
        from fem_eigen_3d import fem_eigen_3d_available
        from solver_3d import solve
    except Exception as exc:  # noqa: BLE001
        print(f"  SKIP 真实刚体 CE（{exc}）")
        return
    if not fem_eigen_3d_available():
        print("  SKIP 真实刚体 CE（缺 example_3d_grillage.exe）")
        return
    imp = mct_io.read_mct_text(_rigid_mct())
    with tempfile.TemporaryDirectory(prefix="bs_mct_rigid_") as td:
        res = solve(imp.solve_model(), out_dir=Path(td))
        d = res.final_disp
        # 悬臂 10 m，刚臂 H=1 m，端力 P=-1000 N；M=-H·P
        E, I, L, H, P = 2.0e11, 1.0e-4, 10.0, 1.0, -1000.0
        M = -H * P
        u_exact = P * L ** 3 / (3.0 * E * I) - M * L ** 2 / (2.0 * E * I)
        r_exact = -P * L ** 2 / (2.0 * E * I) + M * L / (E * I)
        u2, ry2 = d.get((2, 3), float("nan")), d.get((2, 5), float("nan"))
        check("真实内核：主节点位移/转角命中刚臂等效弯矩闭式解",
              _close(u2, u_exact, rel=2e-4, abs_tol=1e-8)
              and _close(ry2, r_exact, rel=2e-4, abs_tol=1e-9),
              f"u={u2:.6g}/{u_exact:.6g} ry={ry2:.6g}/{r_exact:.6g}")
        m = [d.get((2, k), float("nan")) for k in range(1, 7)]
        s = [d.get((3, k), float("nan")) for k in range(1, 7)]
        # r=(H,0,0): u_s=(ux_m, uy_m+rz_m·H, uz_m−ry_m·H), theta_s=theta_m
        rigid_ok = (
            all(math.isfinite(v) for v in m + s)
            and _close(s[0], m[0], rel=2e-4, abs_tol=1e-8)
            and _close(s[1], m[1] + m[5] * H, rel=2e-4, abs_tol=1e-8)
            and _close(s[2], m[2] - m[4] * H, rel=2e-4, abs_tol=1e-8)
            and all(_close(s[k], m[k], rel=2e-4, abs_tol=1e-9)
                    for k in range(3, 6))
        )
        check("真实内核：从节点三向平动/转动满足 u_s=u_m+θ×r、θ_s=θ_m",
              rigid_ok, f"master={m} slave={s}")


def main() -> int:
    group_rigid_geometry()
    group_mct_import()
    group_real_kernel()
    passed = sum(1 for _, ok, _ in CHECKS if ok)
    print("\n" + "=" * 74)
    print(f"  {passed}/{len(CHECKS)} 通过")
    print("=" * 74)
    return 0 if passed == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
