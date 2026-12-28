#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""BoxSection3D 核心层独立守卫（纯离线，闭式解 + 独立矩阵求解 + 负例）。

锁住：
- 单室分支与既有冻结函数 ``ansys_bridge_3d.box_section_3d`` 逐值一致；
- 多室扭转 ``It = 4·AᵀB⁻¹A`` 与独立手写 Cramer 求解器同源（不调用被测矩阵的 solve）；
- 对称双室三种算法（矩阵 / 退化 8A²/d_own / 等效大单室）一致，共享壁净剪流为零；
- 不对称多室共享壁净剪流非零，且 ``It`` 与独立解一致；
- 单箱三室（n=3）矩阵分支正确；
- 负例：内腔非正 / 壁厚非正 / 数量不匹配 / B 与 cell_widths 不自洽 / 缺宽度 全部拒绝；
- 契约：核心层不引 numpy、不写 .dat、默认零污染、字段对齐 RealConst3D；
- App 副本同步（ BridgeStudio-App/app/box_section_3d.py 与主文件一致）。

用法::

    python verify_box_section_3d.py
"""
from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
if str(_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_ROOT))
del _sys, _Path, _ROOT
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

sys.path.insert(0, str(ROOT))
from box_section_3d import (  # noqa: E402
    BoxSection3D, box_section_properties, solve_linear,
)
from ansys_bridge_3d import box_section_3d as legacy_box  # noqa: E402

RESULTS: list[tuple[bool, str, str]] = []
RTOL = 1.0e-9
ATOL = 1.0e-12


def check(name: str, ok: bool, detail: str = "") -> None:
    RESULTS.append((bool(ok), name, detail))
    print("  {} {:<52s} {}".format("PASS" if ok else "FAIL", name, detail))


def close(a: float, b: float, *, rtol: float = RTOL, atol: float = ATOL) -> bool:
    return abs(a - b) <= atol + rtol * abs(b)


def det2(m: list[list[float]]) -> float:
    return m[0][0] * m[1][1] - m[0][1] * m[1][0]


def cramer(a: list[list[float]], b: list[float]) -> list[float]:
    """独立手写 Cramer 求解（仅用于守卫，不复用被测 solve_linear）。"""
    n = len(b)
    if n == 2:
        d = det2(a)
        return [
            det2([[b[0], a[0][1]], [b[1], a[1][1]]]) / d,
            det2([[a[0][0], b[0]], [a[1][0], b[1]]]) / d,
        ]
    d = (a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
         - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
         + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]))
    out: list[float] = []
    for col in range(n):
        m = [list(row) for row in a]
        for r in range(n):
            m[r][col] = b[r]
        out.append((
            m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
        ) / d)
    return out


def read(rel: str) -> str:
    return (ROOT / rel).read_text(encoding="utf-8")


def run() -> int:
    # ---------------------------------------------------------------- 单室对拍
    print("\n[1] 单箱单室：与既有冻结函数逐值一致")
    s1 = BoxSection3D(B=12.0, h=3.0, tw=0.30, tf=0.25, n_cells=1)
    p1 = s1.properties()
    ref1 = legacy_box(12.0, 3.0, 0.30, 0.25, E=3.45e10, nu=0.2)
    for key in ("A", "IY", "IZ", "J", "G", "WT", "WB", "WY"):
        check("单室 %s 与既有函数一致" % key,
              close(p1[key], ref1[key]),
              "new=%.8g ref=%.8g" % (p1[key], ref1[key]))
    check("单室净宽由 B 等分", len(s1.cell_widths) == 1
          and close(s1.cell_widths[0], 11.4))
    check("单室共享壁表为空", p1["SHARED_FLOW"] == {})

    # ---------------------------------------------------------------- 对称双室
    print("\n[2] 对称双室：三算法互证 + 共享壁零剪流")
    p2 = box_section_properties(h=3.25, tf=0.25, tw=0.30,
                                cell_widths=(5.725, 5.725), tw_mid=0.25)
    q_ind = cramer([list(r) for r in p2["B_FLEX"]], list(p2["A_MID"]))
    It_ind = 4.0 * sum(a * q for a, q in zip(p2["A_MID"], q_ind))
    check("双室 It 与独立 Cramer 解一致", close(p2["J"], It_ind),
          "module=%.8f independent=%.8f" % (p2["J"], It_ind))
    check("双室数值锚点 44.689655", close(p2["J"], 44.689655, rtol=1e-6),
          "It=%.8f" % p2["J"])
    check("双室环流与独立解逐项一致",
          all(close(a, b) for a, b in zip(p2["FLOWS"], q_ind)))
    d_own = 6.0 / 0.25 + 6.0 / 0.25 + 3.0 / 0.30
    check("对称退化 8A²/d_own 一致",
          close(p2["J"], 8.0 * 18.0 ** 2 / d_own),
          "It=%.8f" % p2["J"])
    big = legacy_box(12.30, 3.25, 0.30, 0.25, E=3.45e10)
    check("等效大单室 Bredt 一致", close(p2["J"], big["J"]),
          "It=%.8f big=%.8f" % (p2["J"], big["J"]))
    check("对称共享壁净剪流为零",
          all(abs(v) < 1e-12 for v in p2["SHARED_FLOW"].values()),
          str(p2["SHARED_FLOW"]))

    # ---------------------------------------------------------------- 不对称双室
    print("\n[3] 不对称双室：共享壁非零 + 独立解")
    p3 = box_section_properties(h=3.25, tf=0.25, tw=0.30,
                                cell_widths=(5.725, 3.725), tw_mid=0.25)
    q3 = cramer([list(r) for r in p3["B_FLEX"]], list(p3["A_MID"]))
    check("不对称 It 与独立 Cramer 解一致",
          close(p3["J"], 4.0 * sum(a * q for a, q in zip(p3["A_MID"], q3))),
          "It=%.8f" % p3["J"])
    check("不对称共享壁净剪流非零", abs(p3["SHARED_FLOW"][0]) > 1e-3,
          "q1-q2=%.6f" % p3["SHARED_FLOW"][0])
    check("不对称 It 低于对称情形", p3["J"] < p2["J"],
          "%.4f < %.4f" % (p3["J"], p2["J"]))

    # ---------------------------------------------------------------- 三室
    print("\n[4] 单箱三室：n=3 矩阵分支")
    p4 = box_section_properties(h=3.25, tf=0.25, tw=0.30,
                                cell_widths=(5.725, 5.75, 5.725), tw_mid=0.25)
    q4 = cramer([list(r) for r in p4["B_FLEX"]], list(p4["A_MID"]))
    check("三室 It 与独立 Cramer 解一致",
          close(p4["J"], 4.0 * sum(a * q for a, q in zip(p4["A_MID"], q4))),
          "It=%.8f" % p4["J"])
    check("三室数值锚点 71.454545", close(p4["J"], 71.454545, rtol=1e-6),
          "It=%.8f" % p4["J"])
    check("三室两条共享壁剪流反号",
          p4["SHARED_FLOW"][0] < 0 < p4["SHARED_FLOW"][1],
          str(p4["SHARED_FLOW"]))
    check("三室面积 = 外减内", close(p4["A"], p4["B"] * p4["H"]
          - sum(w * p4["HW"] for w in p4["CELL_WIDTHS"])))

    # ---------------------------------------------------------------- 通用求解器
    print("\n[5] 通用高斯消元器")
    a = [[4.0, 1.0, 0.0], [1.0, 5.0, 1.0], [0.0, 1.0, 6.0]]
    b = [1.0, 2.0, 3.0]
    x = solve_linear(a, b)
    check("3x3 解 residual 近零",
          all(abs(sum(ai * xi for ai, xi in zip(row, x)) - bi) < 1e-12
              for row, bi in zip(a, b)), str(x))
    check("求解器不改入参", a == [[4.0, 1.0, 0.0], [1.0, 5.0, 1.0], [0.0, 1.0, 6.0]])
    try:
        solve_linear([[1.0, 2.0], [2.0, 4.0]], [1.0, 2.0])
        check("奇异矩阵拒绝", False, "未抛异常")
    except ValueError:
        check("奇异矩阵拒绝", True)

    # ---------------------------------------------------------------- 负例
    print("\n[6] 负例（开口含糊输入一律拒绝）")
    negatives = [
        ("内腔净高非正", dict(h=0.4, tf=0.25, tw=0.02, B=8.0)),
        ("内腔净宽非正", dict(h=2.0, tf=0.02, tw=2.0, B=3.0)),
        ("腹板厚非正", dict(h=2.0, tf=0.02, tw=0.0, B=8.0)),
        ("未提供宽度", dict(h=2.0, tf=0.02, tw=0.02)),
        ("室数与净宽不匹配", dict(h=2.0, tf=0.02, tw=0.02,
                                  n_cells=2, cell_widths=(1.0,))),
        ("B 与净宽不自洽", dict(h=2.0, tf=0.02, tw=0.02,
                                n_cells=2, B=8.0, cell_widths=(1.0, 1.0))),
    ]
    for name, kw in negatives:
        try:
            BoxSection3D(**kw)
            check(name + " 被拒绝", False, "未抛异常")
        except (ValueError, Exception):
            check(name + " 被拒绝", True)

    # ---------------------------------------------------------------- 契约
    print("\n[7] 源码 / 副本 / 默认零污染契约")
    src = read("box_section_3d.py")
    check("核心层不引 numpy", "import numpy" not in src and "from numpy" not in src)
    check("核心层不写 .dat", "*R" not in src and "to_dat" not in src)
    check("核心层不依赖 ModelSpec3D",
          "import model_spec_3d" not in src and "from model_spec_3d" not in src)
    check("声明开口拒绝", "开口" in src and "ValueError" in src)
    app = ROOT.parent / "BridgeStudio-App" / "app" / "box_section_3d.py"
    if app.parent.is_dir():
        check("App 副本同步", app.is_file()
              and app.read_bytes() == (ROOT / "box_section_3d.py").read_bytes())
    else:
        print("  SKIP  App 副本同步（独立包目录不存在）")

    from model_spec_3d import RealConst3D, Material3D  # noqa: E402
    rc = RealConst3D(id=1, **s1.to_real_const_kwargs())
    mt = Material3D(id=1, **s1.to_material_kwargs())
    check("实常数 kwargs 可直接构造 RealConst3D",
          close(rc.A, p1["A"]) and close(rc.J, p1["J"]) and rc.A > 0)
    check("材料 kwargs 可直接构造 Material3D",
          close(mt.E, s1.E) and mt.grade == "C50")
    check("默认零污染：未改 .dat 模板", "to_dat" not in src)

    # 端到端 smoke：kwargs -> 最小 ModelSpec3D -> to_dat（只缺边界，属预期）
    from model_spec_3d import (  # noqa: E402
        ModelSpec3D, ElemTypeDef3D, Element3D, Node3D,
    )
    from model_spec_3d import validate_model_3d  # noqa: E402
    model = ModelSpec3D(
        title="box core smoke",
        nodes=[Node3D(id=1, x=0, y=0, z=0), Node3D(id=2, x=10, y=0, z=0)],
        materials=[Material3D(id=1, **s1.to_material_kwargs())],
        reals=[RealConst3D(id=1, **s1.to_real_const_kwargs())],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
    )
    errors, _ = validate_model_3d(model)
    check("最小模型构造无截面类错误",
          not any("截面" in e or "实常数" in e for e in errors), str(errors))
    check("最小模型仅缺边界（预期）",
          any("边界" in e for e in errors) and len(errors) == 1, str(errors))
    dat = model.to_dat()
    check("端到端 to_dat 成功", len(dat.splitlines()) >= 10,
          "%d 行" % len(dat.splitlines()))

    n = len(RESULTS)
    bad = sum(1 for ok, _, _ in RESULTS if not ok)
    print("\n" + "=" * 68)
    print("verify_box_section_3d: {}/{} {}".format(n - bad, n, "PASS" if bad == 0 else "FAIL"))
    if bad:
        for ok, name, detail in RESULTS:
            if not ok:
                print("  - {}: {}".format(name, detail))
    return 0 if bad == 0 else 1


if __name__ == "__main__":
    sys.exit(run())
