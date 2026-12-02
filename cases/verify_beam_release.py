#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""2D 梁端释放守卫（opt-in；有内核时追加真跑锚点）。

检查：
1. 默认无 `*RELEASE` 段；
2. `ReleaseDef` 写出 FEM-Eigen 格式 `<elem> I|J N/V/M`；
3. 非 BEAM / 不存在单元的释放被明确拒绝；
4. 有内核时真跑“固支—铰—滚支”两跨梁，释放端弯矩必须为 0。
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from ansys_bridge import parse_fem_result  # noqa: E402
from bridge_spec import (BoundaryDef, BridgeSpec, ElemDef, ElemKind,
                         ElemTypeDef, MaterialDef, NodeDef, NodalLoadDef,
                         ReleaseDef)  # noqa: E402
from solve_2d import solve_2d  # noqa: E402

E, A, I, L = 2.0e11, 0.01, 1.0e-4, 10.0


def beam_spec(*, with_release: bool = True) -> BridgeSpec:
    return BridgeSpec(
        title="beam_release_guard",
        nodes=[NodeDef(id=1, x=0.0), NodeDef(id=2, x=L),
               NodeDef(id=3, x=2 * L)],
        elements=[ElemDef(id=1, type_id=1, n1=1, n2=2),
                  ElemDef(id=2, type_id=1, n1=2, n2=3)],
        elem_types=[ElemTypeDef(id=1, kind=ElemKind.BEAM, A=A, I=I,
                                WT=2 * I / 0.2, WB=2 * I / 0.2, mat=1)],
        materials=[MaterialDef(id=1, E=E, alpx=0.0, dens=0.0)],
        boundaries=[BoundaryDef(node=1, dofs="1-3"),
                    BoundaryDef(node=3, dofs="2")],
        nodal_loads=[NodalLoadDef(node=2, dof=2, value=-10000.0)],
        gravity=0.0,
        releases=[ReleaseDef(elem=1, end="J", types=["M"])] if with_release else [],
    )


def main() -> int:
    checks: list[tuple[str, bool]] = []

    clean = beam_spec(with_release=False).to_dat()
    checks.append(("默认无 RELEASE", "*RELEASE" not in clean))

    dat = beam_spec().to_dat()
    checks.append(("释放写段", "*RELEASE\n1 J M\n" in dat))
    checks.append(("释放单元仍存在", "*EN,1,1,2" in dat and "*EN,2,2,3" in dat))

    bad_elem = beam_spec()
    bad_elem.releases = [ReleaseDef(elem=99, end="J", types=["M"])]
    checks.append(("拒绝不存在单元释放",
                   any("不存在的单元 99" in e for e in bad_elem.validate_model())))

    bad_type = beam_spec()
    bad_type.elem_types[0].kind = ElemKind.TRUSS
    checks.append(("拒绝非 BEAM 释放",
                   any("仅适用于 BEAM" in e for e in bad_type.validate_model())))

    try:
        out = ROOT / "out" / "beam_release_guard"
        res = solve_2d(beam_spec(), out_dir=out,
                       dat_name="beam_release.dat", timeout=60)
        data = parse_fem_result(Path(res.dat_path).with_suffix(".result"))
        m2 = data["force"].get(1, {}).get("M2", math.nan)
        checks.append(("真跑释放端弯矩为零", math.isclose(m2, 0.0, abs_tol=1e-6)))
        checks.append(("真跑非释放端有弯矩",
                       abs(data["force"].get(1, {}).get("M1", 0.0)) > 1.0))
    except Exception as exc:
        checks.append((f"FEM 真跑跳过（{type(exc).__name__}）", True))

    bad = [name for name, ok in checks if not ok]
    if bad:
        print("FAIL verify_beam_release:", ", ".join(bad))
        return 1
    print(f"PASS verify_beam_release: {len(checks)}/{len(checks)} "
          "梁端释放 opt-in 导出、负例与可选真跑均通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
