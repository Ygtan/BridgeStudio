"""守卫：§56 Midas 调索对拍的双内核口径刻画与统一审计表链路。

验证：两条内核路径都命中目标、审计表同源且内核标识正确、L0 口径差被登记、
边界声明明确不是 Midas 逐值对拍；负例确认不静默混用内核标识。

证据由 `midas_compare_cable_closure.py --offline` 产出（不请求 Midas 云端）。
"""
from __future__ import annotations

import json
import sys
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
for p in (ROOT, HERE):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import midas_compare_cable_closure as mcc  # noqa: E402
from cable_stage_audit import build_stage_audit  # noqa: E402
from model_spec_3d import Stage3D  # noqa: E402
from solver_3d import solvers  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []
EVIDENCE = ROOT / "out" / "midas_cable_closure_dual_result.json"


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def main() -> int:
    # 1. 用子进程离线真跑一次，产出双内核证据（不请求 Midas）。
    import subprocess
    r = subprocess.run(
        [sys.executable, str(ROOT / "midas_compare_cable_closure.py"), "--offline"],
        cwd=str(ROOT), capture_output=True, text=True, timeout=300)
    check("§56 离线脚本退出码为 0", r.returncode == 0, r.stdout[-200:])

    if not EVIDENCE.is_file():
        check("§56 证据文件存在", False, str(EVIDENCE))
        return _finish()
    d = json.loads(EVIDENCE.read_text(encoding="utf-8"))
    dual = d.get("dual_kernel") or {}
    check("§56 证据含双内核", set(dual) >= {"grillage3d", "stage_nl"},
          str(sorted(dual)))

    reg = solvers()
    have_kernels = all(
        (spec := reg.get(kind)) is not None and spec.available()
        for kind in ("grillage3d", "stage_nl")
    )
    if not have_kernels:
        for kind in ("grillage3d", "stage_nl"):
            block = dual.get(kind) or {}
            check(f"§56 {kind} 内核缺席显式 SKIP",
                  block.get("status") == "SKIP", str(block.get("status")))
        print("SKIP §56/§57 真跑对拍：grillage3d 或 stage_nl 内核未编译")
    else:
        for kind in ("grillage3d", "stage_nl"):
            block = dual.get(kind) or {}
            check(f"§56 {kind} 状态 OK", block.get("status") == "OK",
                  str(block.get("status")))
            rows = block.get("rows") or []
            check(f"§56 {kind} 三索命中",
                  len(rows) == 3
                  and all(float(x["residual_rel"]) <= 1e-3 for x in rows),
                  str([x.get("residual_rel") for x in rows]))
            check(f"§56 {kind} 审计表非空",
                  len((block.get("audit") or {}).get("rows") or []) == 3)
            tab = ((block.get("tables") or {}).get("cable_stage_audit_table") or {})
            check(f"§56 {kind} 审计表列完整",
                  len(tab.get("headers") or []) == 12
                  and len(tab.get("rows") or []) == 3,
                  str(len(tab.get("headers") or [])))
            check(f"§56 {kind} 内核标识正确",
                  (block.get("audit") or {}).get("solver_kind") == kind,
                  str((block.get("audit") or {}).get("solver_kind")))

        diffs = d.get("dual_kernel", {}).get("L0_rel_diff_by_kernel") or {}
        check("§56 两内核 L0 差已登记",
              len(diffs) == 3 and all(float(v) > 0.0 for v in diffs.values()),
              str(diffs))
        check("§56 边界声明不是 Midas 等价",
              "不是" in str(d.get("dual_scope_note", ""))
              and "Midas" in str(d.get("dual_scope_note", "")),
              str(d.get("dual_scope_note", ""))[:120])

        # §57：归因结果必须随证据落盘，且把 0.11 的混杂差拆回几何主因。
        attribution = dual.get("l0_attribution") or {}
        effects = {e.get("factor"): e for e in attribution.get("effects") or []}
        a_rows = attribution.get("rows") or []
        check("§57 归因结果已入证据",
              len(a_rows) == 8 and len(effects) == 4
              and "几何" in effects and "内核" in effects,
              f"rows={len(a_rows)} effects={sorted(effects)}")
        check("§57 几何效应占主导",
              float(effects.get("几何", {}).get("delta_L0_m", 0.0)) > 1.0
              and float(attribution.get("geometry_share", 0.0)) > 0.8,
              f"share={attribution.get('geometry_share')}")
        check("§57 内核口径效应远小于几何",
              abs(float(effects.get("内核", {}).get("delta_L0_m", 0.0))) < 0.1,
              str(effects.get("内核", {}).get("delta_L0_m")))
        check("§57 分解残差入证据",
              float(attribution.get("decomposition_residual_rel", 1.0)) < 0.01
              and 0.0 < float(attribution.get("geometry_share", 0.0)) <= 1.0,
              f"残差={attribution.get('decomposition_residual_rel')}"
              f" share={attribution.get('geometry_share')}")
        check("§57 固定端未命中入证据",
              any(not r.get("stage_nl_hit") for r in a_rows)
              and any(r.get("stage_nl_hit") for r in a_rows),
              f"hit={sum(bool(r.get('stage_nl_hit')) for r in a_rows)}/8")
        tables = dual.get("l0_attribution_tables") or {}
        check("§57 归因两表已产出",
              set(tables) == {"cable_l0_factorial_table", "cable_l0_effect_table"},
              str(sorted(tables)))

    # 2. 负例：solver_kind 显式覆盖默认（stage_nl 内核 result.kind 是 grillage3d）。
    class FakeRes:
        kind = "grillage3d"
        stage_cables: dict = {}

    stage = Stage3D(id=1, activate=[1], tensions={1: 100000.0})
    model = _tiny_model(stage)
    a_default = build_stage_audit(model, FakeRes())
    a_override = build_stage_audit(model, FakeRes(), solver_kind="stage_nl")
    check("§56 审计表默认取 result.kind",
          a_default.solver_kind == "grillage3d", a_default.solver_kind)
    check("§56 审计表支持显式内核覆盖",
          a_override.solver_kind == "stage_nl", a_override.solver_kind)

    return _finish()


def _tiny_model(stage: Stage3D) -> Any:
    from model_spec_3d import (
        Boundary3D, Element3D, ElemTypeDef3D, Material3D, ModelSpec3D,
        Node3D, RealConst3D,
    )
    return ModelSpec3D(
        title="dual guard",
        nodes=[Node3D(id=1, x=0, y=0, z=0), Node3D(id=2, x=10, y=0, z=-5)],
        materials=[Material3D(id=1, E=2e11)],
        reals=[RealConst3D(id=1, A=0.01, IY=1e-6, IZ=1e-6, J=1e-6,
                           G=2e11 / 2.6, W=7700.0)],
        etypes=[ElemTypeDef3D(id=1, kind="CABLE", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        boundaries=[Boundary3D(node=1, dofs=(1, 3)),
                    Boundary3D(node=2, dofs=(1, 3), k=1e7)],
        stages=[stage],
    )


def _finish() -> int:
    ok = sum(1 for _, good, _ in CHECKS if good)
    for name, good, detail in CHECKS:
        print(f"{'PASS' if good else 'FAIL'} {name}" + (f"  {detail}" if detail else ""))
    print(f"verify_midas_cable_closure_dual: {ok}/{len(CHECKS)}")
    return 0 if ok == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
