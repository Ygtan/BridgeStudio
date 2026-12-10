# -*- coding: utf-8 -*-
"""verify_3d_contract_gaps.py —— 3D 通道「内核支持、前处理原先没给参数」的契约验证。

与 2D 的 `verify_2d_contract_gaps.py` 同一方法论：每个缺口都补成 opt-in 契约，
每一项判据给**闭式解、退化极限或精确对称性**作锚点，不接受「跑通就算」。

分节：

  K0 零污染：默认 3D `.dat` 不含新段/新键；写入新契约后差异只出现在新段
  K1 *LANE_SURFACE_3D 退化极限：单横线时影响面必须逐点退回一维闭式
     δ(x)=x(3L²−4x²)/(48EI)（简支梁跨中挠度影响线）
  K2 *LANE_SURFACE_3D 横向对称：三线格架关于 y=0 镜像，η(x,+y)=η(x,−y)
     必须**逐位相等**（数值上应为 0，不是 1e-6 量级）
  K3 网格预检：X_NODES×Y_NODES 有一个交点没有节点，前处理必须报错并
     指出**具体哪个交点、相距多远**（内核只会说「需要规则的节点网格」）
  K4 拦截：REDUCTION≤0 / DOF 越界 / 节点不存在 / 多目标覆盖告警

铁律：不改内核力学；除 `*LANE_SURFACE_3D` 外 3D `.dat` 一个字节不多写。
"""
from __future__ import annotations

import math
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from fem_eigen_export import FEM_EIGEN_DIR  # noqa: E402
from model_spec_3d import (Boundary3D, ElemTypeDef3D, Element3D,  # noqa: E402
                           Influence3D, LaneSurface3D, Material3D,
                           ModelSpec3D, Node3D, RealConst3D,
                           validate_model_3d)

EXE = Path(FEM_EIGEN_DIR) / "build" / "example_3d_influence_surface.exe"
OUT = ROOT / "out" / "contract3d"
OUT.mkdir(parents=True, exist_ok=True)
REPORT = ROOT / "cases" / "CONTRACT3D_report.txt"

PASS: list[tuple[str, bool, str]] = []

# 模型常数（简支梁，闭式锚点依赖这三个数）
L, NX = 6.0, 6
E, I = 3.0e10, 2.1333333333e-3


def check(name: str, ok: bool, detail: str = "") -> None:
    PASS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


def rel(a: float, b: float) -> float:
    d = max(abs(a), abs(b))
    return abs(a - b) / d if d > 0 else 0.0


def nid(line: int, i: int) -> int:
    """line 0/1/2（y=−2/0/+2），i=0..NX 沿 x。"""
    return line * 10 + (i + 1)


def grid(lines: int = 3) -> ModelSpec3D:
    """规则格架：纵向 lines 条梁 + 每个站点横向联系梁，每线两端简支。"""
    ys = [0.0] if lines == 1 else [-2.0, 0.0, 2.0]
    nodes = [Node3D(id=nid(li, i), x=L * i / NX, y=y, z=0.0)
             for li, y in enumerate(ys) for i in range(NX + 1)]
    elems: list[Element3D] = []
    eid = 0
    for li in range(len(ys)):
        for i in range(NX):
            eid += 1
            elems.append(Element3D(id=eid, etype=1,
                                   n1=nid(li, i), n2=nid(li, i + 1)))
    for i in range(NX + 1):
        for li in range(len(ys) - 1):
            eid += 1
            elems.append(Element3D(id=eid, etype=1,
                                   n1=nid(li, i), n2=nid(li + 1, i)))
    bnd: list[Boundary3D] = []
    for li in range(len(ys)):
        # 简支：dx/dy/dz + 扭转 rx 约束在一端，另一端只约束 dy/dz。
        bnd.append(Boundary3D(node=nid(li, 0), dofs=(1, 3)))
        bnd.append(Boundary3D(node=nid(li, 0), dofs=(4, 4)))
        bnd.append(Boundary3D(node=nid(li, NX), dofs=(2, 3)))
    center = len(ys) // 2
    return ModelSpec3D(
        title="contract3d",
        nodes=nodes,
        materials=[Material3D(id=1, E=E)],
        reals=[RealConst3D(id=1, A=0.16, IY=I, IZ=I, J=1e-3, G=E / 2.6, W=0.0)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=elems,
        boundaries=bnd,
        influences=[Influence3D(node=nid(center, NX // 2), dof=3)],
    )


def run_surface(m: ModelSpec3D, tag: str) -> dict[tuple[int, int], float]:
    dat = OUT / f"{tag}.dat"
    dat.write_bytes(m.to_dat().replace("\r\n", "\n").encode("utf-8"))
    p = subprocess.run([str(EXE), dat.name], cwd=str(OUT),
                       capture_output=True, text=True, timeout=900)
    if p.returncode != 0:
        raise RuntimeError(f"{tag} 内核返回 {p.returncode}：\n"
                           f"{p.stdout[-600:]}\n{p.stderr[-600:]}")
    csv = OUT / f"{tag}_surface.csv"
    if not csv.is_file():
        raise RuntimeError(f"{tag} 未写出 _surface.csv：{p.stdout[-600:]}")
    out: dict[tuple[int, int], float] = {}
    for row in csv.read_text(encoding="utf-8").splitlines()[1:]:
        a, b, v = row.split(",")
        out[(int(a), int(b))] = float(v)
    return out


def closed_form_deflection(x: float) -> float:
    """简支梁跨中挠度影响线（单位力在 x），对称写成两段。"""
    if x <= 0.0 or x >= L:
        return 0.0                      # 加载点被约束 -> 不经结构
    u = min(x, L - x)
    return u * (3 * L ** 2 - 4 * u ** 2) / (48.0 * E * I)


# ---------------------------------------------------------------- K0
def k0() -> None:
    print("\nK0 零污染：默认 3D .dat 不含 *LANE_SURFACE_3D")
    m = grid()
    base = m.to_dat()
    check("K0 默认模型不写 *LANE_SURFACE_3D",
          "*LANE_SURFACE_3D" not in base)
    m.lane_surface = LaneSurface3D(
        x_nodes=[nid(1, i) for i in range(NX + 1)],
        y_nodes=[nid(0, 3), nid(1, 3), nid(2, 3)], dof=3)
    with_s = m.to_dat()
    extra = [ln for ln in with_s.splitlines() if ln not in base.splitlines()]
    # 只多出两行：段名 + 数据行；其余逐字节相同。
    check("K0 写入车行道面只新增 2 行（段名 + 数据行）",
          len(extra) == 2 and extra[0] == "*LANE_SURFACE_3D",
          f"extra={extra}")
    removed = [ln for ln in base.splitlines() if ln not in with_s.splitlines()]
    check("K0 既有行一行未改（只增不改）", not removed, f"removed={removed[:2]}")


# ---------------------------------------------------------------- K1
def k1() -> None:
    print("\nK1 车行道面退化极限：单横线 -> 一维影响线闭式")
    m = grid(lines=1)
    m.lane_surface = LaneSurface3D(
        x_nodes=[nid(0, i) for i in range(NX + 1)],
        y_nodes=[nid(0, 3)], q=-1.0, p=0.0, dof=3)
    errs, warns = validate_model_3d(m)
    check("K1 单线模型校验无错", not errs, f"{errs}")
    vals = run_surface(m, "k1_single")
    check("K1 影响面点数 = 7（NX+1）", len(vals) == NX + 1, f"n={len(vals)}")
    worst = 0.0
    # 键是 (x_node, y_node)；x 坐标由节点号反推（nid(0,i) = i+1）。
    for (xn, _yn), v in vals.items():
        x = L * ((xn - 1) % 10) / NX
        worst = max(worst, rel(v, closed_form_deflection(x)))
    check("K1 单线影响面逐点 = x(3L²-4x²)/48EI（rel<1e-5）", worst < 1e-5,
          f"worst_rel={worst:.2e}")
    mid = vals.get((nid(0, 3), nid(0, 3)))
    check("K1 跨中值 = L³/48EI（rel<1e-5）",
          mid is not None and rel(mid, L ** 3 / (48 * E * I)) < 1e-5,
          f"η={mid:.6e} 闭式={L ** 3 / (48 * E * I):.6e}")


# ---------------------------------------------------------------- K2
def k2() -> None:
    print("\nK2 车行道面横向对称性：η(x,+y) 必须逐位等于 η(x,−y)")
    m = grid(lines=3)
    m.lane_surface = LaneSurface3D(
        x_nodes=[nid(1, i) for i in range(NX + 1)],
        y_nodes=[nid(0, 3), nid(1, 3), nid(2, 3)], q=-1.0, p=0.0, dof=3)
    errs, warns = validate_model_3d(m)
    check("K2 三线模型校验无错", not errs, f"{errs}")
    vals = run_surface(m, "k2_grid")
    check("K2 影响面点数 = 7×3 = 21", len(vals) == 21, f"n={len(vals)}")
    worst = 0.0
    for i in range(NX + 1):
        a = vals.get((nid(1, i), nid(0, 3)))
        b = vals.get((nid(1, i), nid(2, 3)))
        if a is None or b is None:
            worst = float("inf")
            break
        worst = max(worst, rel(a, b))
    check("K2 左右对称偏差 = 0（逐位相等，不是 1e-6 量级）", worst < 1e-12,
          f"max_rel={worst:.2e}")
    # 横向传力的方向性：中线上加载比外线加载响应大（荷载直接进中线）
    mid_x = vals.get((nid(1, 3), nid(1, 3)), 0.0)
    out_x = vals.get((nid(1, 3), nid(0, 3)), 0.0)
    check("K2 中线加载响应 > 外线加载响应（横向分配方向正确）", mid_x > out_x > 0,
          f"y0={mid_x:.4e} y±2={out_x:.4e}")


# ---------------------------------------------------------------- K3
def k3() -> None:
    print("\nK3 网格预检：缺一个交点必须在前处理侧拦下并指出位置")
    m = grid(lines=3)
    hole = nid(0, 4)                       # 挖掉 (x=4, y=−2)
    m.nodes = [n for n in m.nodes if n.id != hole]
    m.elements = [e for e in m.elements if e.n1 != hole and e.n2 != hole]
    m.lane_surface = LaneSurface3D(
        x_nodes=[nid(1, i) for i in range(NX + 1)],
        y_nodes=[nid(0, 3), nid(1, 3), nid(2, 3)], dof=3)
    errs, _ = validate_model_3d(m)
    hit = [e for e in errs if "规则节点网格" in e]
    check("K3 缺交点被拦下", bool(hit), str(errs)[:100])
    if hit:
        check("K3 报错指明缺口交点与距离",
              f"x_node={nid(1, 4)}" in hit[0] and "相距" in hit[0],
              hit[0][:110])


# ---------------------------------------------------------------- K4
def k4() -> None:
    print("\nK4 拦截与告警：坏参数不漏到内核")
    m = grid(lines=3)
    m.lane_surface = LaneSurface3D(
        x_nodes=[nid(1, i) for i in range(NX + 1)],
        y_nodes=[nid(1, 3)], dof=3, reduction=0.0)
    errs, _ = validate_model_3d(m)
    check("K4 REDUCTION=0 被拦（会静默清零荷载）",
          any("REDUCTION" in e for e in errs), str(errs)[:90])

    m = grid(lines=3)
    m.lane_surface = LaneSurface3D(
        x_nodes=[nid(1, i) for i in range(NX + 1)],
        y_nodes=[nid(1, 3)], dof=7)
    errs, _ = validate_model_3d(m)
    check("K4 DOF=7 越界被拦", any("DOF=7" in e for e in errs), str(errs)[:90])

    m = grid(lines=3)
    m.lane_surface = LaneSurface3D(x_nodes=[99, nid(1, 1)],
                                   y_nodes=[nid(1, 3)], dof=3)
    errs, _ = validate_model_3d(m)
    check("K4 引用不存在节点被拦", any("99" in e for e in errs), str(errs)[:90])

    m = grid(lines=3)
    m.influences = [Influence3D(node=nid(1, 1), dof=3),
                    Influence3D(node=nid(1, 5), dof=3)]
    m.lane_surface = LaneSurface3D(
        x_nodes=[nid(1, i) for i in range(NX + 1)],
        y_nodes=[nid(1, 3)], dof=3)
    _, warns = validate_model_3d(m)
    check("K4 多目标覆盖 _surface.csv 必须有告警",
          any("覆盖" in w for w in warns), str(warns)[:100])

    m = grid(lines=3)
    m.influences = []
    m.lane_surface = LaneSurface3D(
        x_nodes=[nid(1, i) for i in range(NX + 1)],
        y_nodes=[nid(1, 3)], dof=3)
    _, warns = validate_model_3d(m)
    check("K4 有车行道面无 *INFLUENCE_3D 必须有告警",
          any("没有 *INFLUENCE_3D" in w for w in warns), str(warns)[:100])


# ---------------------------------------------------------------- 报告
def write_report() -> None:
    total = len(PASS)
    good = sum(1 for _, ok, _ in PASS if ok)
    head = [
        "3D 契约缺口验证报告（CONTRACT3D）",
        "=" * 78,
        "",
        f"判据 {good}/{total} 通过",
        "",
        "口径与边界",
        "  1. 本脚本只验 3D 通道「前处理能写出、内核按该语义算」的部分；",
        "     3D 的段内键只覆盖 *LANE_SURFACE_3D 相关，不等于 3D 全量对齐。",
        "  2. K1 的闭式 δ(x)=x(3L²−4x²)/(48EI) 前提是简支、等截面、线弹性；",
        "     κ/G 未开（3D 剪切走 *SHEAR3D，本节不涉及）。",
        "  3. K2 的「逐位相等」靠的是结构镜像对称 + 同一装配顺序；若某天",
        "     内核改了网格遍历顺序，这条会先失败——那正是我们想要的信号。",
        "  4. K3 的容差与内核 surfaceGridNode 同口径（1e-6·max(1,坐标跨度)），",
        "     不是另立一套判据。",
        "  5. 不改内核力学：本轮只加前处理契约与预检；.dat 除新段外逐字节不变。",
        "",
        "判据明细",
        "-" * 78,
    ]
    lines = [f"{'PASS' if ok else 'FAIL'}  {name}"
             + (f"    [{detail}]" if detail else "")
             for name, ok, detail in PASS]
    REPORT.write_bytes((("\n".join(head + lines) + "\n")
                        .replace("\r\n", "\n")).encode("utf-8"))
    print(f"\n结果：{good}/{total} 通过；报告 {REPORT}")


def main() -> int:
    for fn in (k0, k1, k2, k3, k4):
        try:
            fn()
        except Exception as exc:
            check(f"{fn.__name__} 整节异常", False, str(exc)[:160])
    write_report()
    return 0 if all(ok for _, ok, _ in PASS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
