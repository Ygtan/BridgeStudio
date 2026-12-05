"""G08 非线性分析产品化 — 解析锚点 + ANSYS 归档证据 + 内核屈曲 oracle。

本脚本**不调用 Midas**：云端 API/GUI 的几何非线性通道不可用
（cases/midas_validation_report.md §10.3），如实登记为边界，不虚报
FEM≡Midas。证据链是：

  * P-Delta：闭式 amp = 3(tan a − a)/a³，a = (π/2)√(P/Pcr)，
    与 ansys_bridge_beamnl.exact_values + CB3D16 pd000~pd075 的
    ANSYS BEAM188+NLGEOM 归档 CSV 逐值对拍；
  * 屈曲控制：20 段悬臂柱 Euler 闭式 λ₁ 与 FEM-Eigen 内核屈曲段 oracle
    对拍，再把 λ₁ 接到 P-Delta 放大控制；
  * 阶段顺序：ΔP 累加表 + 同荷载集换顺序的线性可交换 / 几何非线性不可
    交换解析对照，并用最小模型验证 ``*STAGE_LOAD`` 导出顺序。

默认不写 .dat、不改内核、不升能力矩阵；结果写独立 JSON 证据。
"""

from __future__ import annotations

import json
import math
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

import buckling_3d  # noqa: E402
import g08_nonlinear as g  # noqa: E402
from ansys_bridge_beamnl import (  # noqa: E402
    BNL_CASES, BNL_GROUPS, exact_values, read_disp_csv,
)
from model_spec_3d import (  # noqa: E402
    Boundary3D, Element3D, ElemTypeDef3D, Material3D, ModelSpec3D,
    NodalLoad3D, Node3D, RealConst3D, Stage3D,
)

OUT = ROOT / "out"
RESULT = OUT / "midas_g08_nonlinear_result.json"
CSV_DIR = ROOT / "cases" / "CB3D16_large_rotation_beam_column"

PASS: list[tuple[str, bool, str]] = []
FEM: dict = {}
THEORY: dict = {}


def check(name: str, ok: bool, detail: str = "") -> None:
    ok = bool(ok)
    PASS.append((name, ok, detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name:<38} {detail}")


def near(a: float, b: float, rtol: float = 1e-9, atol: float = 1e-12) -> bool:
    return abs(a - b) <= atol + rtol * max(abs(a), abs(b))


def group_pdelta() -> None:
    print("\n[1] P-Delta 闭式 × ANSYS 归档（CB3D16）")
    gpd = BNL_GROUPS["pd"]
    cases = [c for c in BNL_CASES if c["group"] == "pd"]
    rows = []
    for c in cases:
        ex = exact_values(gpd, c)
        got = g.pdelta_values(gpd["E"], gpd["IZ"], gpd["L"], ex["P"], gpd["Q"])
        csv = CSV_DIR / f"{c['id']}_disp.csv"
        ansys = read_disp_csv(csv) if csv.is_file() else {}
        mid = gpd["NELEM"] // 2 + 1
        uy = abs(ansys[mid][1]) if mid in ansys else None
        amp_csv = uy / ex["ylin"] if uy is not None else None

        check(f"{c['id']} amp 闭式逐值",
              near(got["amp"], ex["amp_ex"], 1e-12),
              f"{got['amp']:.9f} vs {ex['amp_ex']:.9f}")
        check(f"{c['id']} y_pd 闭式逐值",
              near(got["y_pdelta"], ex["y_pd_ex"], 1e-12),
              f"{got['y_pdelta']:.9f} vs {ex['y_pd_ex']:.9f}")
        check(f"{c['id']} ANSYS 放大比（归档 CSV）",
              amp_csv is not None and abs(amp_csv - got["amp"]) < 2e-3,
              (f"CSV={amp_csv:.6f} vs {got['amp']:.6f}"
               if amp_csv is not None else "CSV 缺失"))
        rows.append({
            "case": c["id"], "ratio": ex["lambda"],
            "amp_closed": got["amp"], "amp_ansys_csv": amp_csv,
            "Pcr": got["Pcr"], "y_linear": got["y_linear"],
            "y_pdelta": got["y_pdelta"],
        })
    FEM["pdelta"] = rows
    THEORY["pdelta_formula"] = "amp = 3*(tan(a)-a)/a^3, a=(pi/2)*sqrt(P/Pcr)"

    check("ratio=0 退化为线性", near(g.pdelta_amplification(0.0)["amp"], 1.0))
    check("放大系数随轴压单调",
          all(rows[i]["amp_closed"] < rows[i + 1]["amp_closed"]
              for i in range(len(rows) - 1)))
    check("接近 Euler 临界时 amp 超过 3.9", rows[-1]["amp_closed"] > 3.9,
          f"{rows[-1]['amp_closed']:.6f}")

    for tag, r in (("≥1 拒绝", 1.0), ("拉力拒绝", -0.25)):
        threw = False
        try:
            g.pdelta_amplification(r)
        except ValueError:
            threw = True
        check(f"P/Pcr {tag}", threw)
    # 小 a 级数分支与 tan 公式在可算区一致（防止相消导致伪值）
    tiny = g.pdelta_amplification(1e-8)["amp"]
    check("极小荷载比级数稳定", near(tiny, 1.0 + 2e-8 / 5.0, 1e-8),
          f"{tiny:.12f}")


BUCK_LINES = [
    "NMODES=1 NDOF=126 BASIS=linear_elastic",
    "REF NLOAD=1 PREF=1000000 SUMFZ=0 NBEAM=20 NAXIAL=0 "
    "KGNZ=488 NFREE=120 COMPRESSION=1 CHOLESKY=1 STATUS=ok",
    "L 1 20.33138614 20331.38614",
]


def group_buckling() -> None:
    print("\n[2] 线性屈曲 oracle × P-Delta 控制联动")
    bk = buckling_3d.parse_buckling_section(BUCK_LINES)
    E, I, L, pref = 206e9, 0.4, 100.0, 1e6
    lam_exact = (math.pi ** 2 * E * I / (4.0 * L * L)) / pref
    lam_kernel = buckling_3d.first_factor(bk)
    check("内核 λ₁ 与 Euler 闭式相对差 < 1e-4",
          near(lam_kernel, lam_exact, 1e-4),
          f"{lam_kernel:.8f} vs {lam_exact:.8f}")
    check("内核 Pcr = λ₁·P_ref",
          near(bk["modes"][0]["pcr_kN"], lam_kernel * bk["ref"]["pref_kN"], 1e-9))
    check("内核屈曲段自检无问题", not buckling_3d.validate(bk))

    rows = []
    for target in (0.25, 0.50, 0.75):
        c = g.buckling_pdelta_control(bk, target * lam_kernel)
        ratio = c["load_ratio"] / c["lambda1"]
        check(f"λ₁ 联动 ratio={target:.2f} 精确", near(ratio, target, 1e-12),
              f"{ratio:.12f}")
        check(f"λ₁ 联动 amp 与闭式一致",
              near(c["amp"], g.pdelta_amplification(target)["amp"], 1e-12))
        rows.append({"load_ratio": c["load_ratio"], "ratio": ratio,
                     "amp": c["amp"], "P_kN": c["P_kN"]})
    table = g.buckling_control_table([{"bk": bk, "load_ratio": r["load_ratio"]}
                                      for r in rows])
    check("控制表行数与输入一致", len(table["rows"]) == len(rows))
    check("不做规范合格判定",
          all("合格" not in str(v) and "通过" not in str(v)
              for r in rows for v in [g.buckling_pdelta_control(
                  bk, r["load_ratio"])["jtg_verdict"]]))

    threw = False
    try:
        g.buckling_pdelta_control(bk, lam_kernel)
    except ValueError:
        threw = True
    check("达到 λ₁ 时拒绝（发散）", threw)
    err_bk = dict(bk)
    err_bk["error"] = "nonlinear_state_not_supported"
    threw = False
    try:
        g.buckling_pdelta_control(err_bk, 1.0)
    except ValueError:
        threw = True
    check("内核错误码时不伪算", threw)

    FEM["buckling"] = {"lambda_kernel": lam_kernel, "lambda_euler": lam_exact,
                       "pref_kN": bk["ref"]["pref_kN"], "control": rows}
    THEORY["buckling_link"] = "P/Pcr = (P/P_ref)/lambda1"


def _minimal_model() -> ModelSpec3D:
    """最小两阶段梁模型，只用于验证 *STAGE_LOAD 导出顺序（不求解）。"""
    return ModelSpec3D(
        title="G08 stage load order probe",
        nodes=[Node3D(id=1, x=0, y=0, z=0), Node3D(id=2, x=10, y=0, z=0)],
        materials=[Material3D(id=1, E=3.0e10)],
        reals=[RealConst3D(id=1, A=0.5, IY=1e-3, IZ=1e-3, J=1e-3, G=1.2e10)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
        stages=[
            Stage3D(id=1, loads=[NodalLoad3D(node=2, dof=3, value=-1000.0)]),
            Stage3D(id=2, loads=[NodalLoad3D(node=2, dof=3, value=-2000.0)]),
        ],
    )


def group_stage_order() -> None:
    print("\n[3] 阶段荷载顺序：累计 + 可交换性对照")
    model = _minimal_model()
    sch = g.stage_load_schedule(model.stages)
    check("两阶段累计总荷载 = -3000",
          near(sch["total"]["2:3"], -3000.0),
          f"{sch['total']['2:3']}")
    check("阶段增量逐条记录",
          [r["increments"][0]["value"] for r in sch["stages"]] == [-1000.0, -2000.0])

    dat = model.to_dat()
    body = dat.splitlines()
    load_lines = [body[i + 1] for i, ln in enumerate(body)
                  if ln.strip() == "*STAGE_LOAD" and i + 1 < len(body)]
    check("*STAGE_LOAD 按阶段顺序导出",
          len(load_lines) == 2 and "1 NODE=2" in load_lines[0]
          and "2 NODE=2" in load_lines[1], " / ".join(load_lines))

    # pcr 取 4000（累计 P=3000 → P/Pcr=0.75），让割线刚度退化足够显著，
    # 两种顺序的终值差才有判别力；这是解析示意参数，非某个 FEM 算例。
    inc = [1000.0, 2000.0]
    order = g.order_effect_comparison(inc, k=1e6, pcr=4000.0)
    check("线弹性换顺序终值可交换",
          order["linear_order_invariant"]
          and near(order["linear_u"], sum(inc) / 1e6),
          f"u={order['linear_u']:.6f}")
    check("几何非线性换顺序不可交换",
          not order["nonlinear_order_invariant"]
          and abs(order["nonlinear_forward_u"]
                  - order["nonlinear_reverse_u"]) > 1e-9,
          (f"fwd={order['nonlinear_forward_u']:.9f} "
           f"rev={order['nonlinear_reverse_u']:.9f}"))
    check("负荷载标注为反向而非 Midas 回退",
          "回退" in sch["note"] and "普通反向荷载" in sch["note"])

    dup = [{"id": 1, "loads": []}, {"id": 1, "loads": []}]
    threw = False
    try:
        g.stage_load_schedule(dup)
    except ValueError:
        threw = True
    check("阶段编号重复被拒绝", threw)

    FEM["stage_order"] = {
        "total": sch["total"],
        "stage_load_lines": load_lines,
        "linear_u": order["linear_u"],
        "nonlinear_forward_u": order["nonlinear_forward_u"],
        "nonlinear_reverse_u": order["nonlinear_reverse_u"],
    }
    THEORY["stage_order"] = "线性终值可交换；割线刚度退化路径不可交换"


def group_zero_pollution() -> None:
    print("\n[4] 零污染 / 边界")
    before = {p.name for p in OUT.glob("*.dat")} if OUT.is_dir() else set()
    # 所有口径层函数只做内存计算；不写 .dat、不调内核、不改模型。
    g.pdelta_amplification(0.5)
    g.pdelta_values(2.1e11, 2e-4, 10.0, 1e6, 2e4)
    g.stage_load_schedule(_minimal_model().stages)
    g.order_effect_comparison([1.0, 2.0], k=100.0, pcr=10.0)
    after = {p.name for p in OUT.glob("*.dat")} if OUT.is_dir() else set()
    check("口径层不写 .dat", before == after,
          f"{len(before)} → {len(after)}")
    src = (ROOT / "g08_nonlinear.py").read_text(encoding="utf-8")
    check("源码不调用内核求解器",
          not any(s in src for s in ("solve_stages_nonlinear", "subprocess",
                                     "example_3d_", "os.system")))
    check("Midas 非线性边界如实登记",
          "Midas" in src and "不宣称 FEM≡Midas" in src)


def main() -> int:
    print("=" * 72)
    print("  G08 非线性分析产品化 — 锚点 / 归档证据 / 零污染")
    print("=" * 72)
    group_pdelta()
    group_buckling()
    group_stage_order()
    group_zero_pollution()

    worst = 0.0
    for row in FEM["pdelta"]:
        if row["amp_ansys_csv"] is not None:
            worst = max(worst, abs(row["amp_ansys_csv"] - row["amp_closed"])
                        / row["amp_closed"])
    n = len(PASS)
    npass = sum(1 for _, ok, _ in PASS if ok)
    summary = {"pass": npass, "total": n,
               "worst_rel_vs_ansys_csv": worst,
               "midas_native": "unavailable (§10.3), not claimed"}
    OUT.mkdir(exist_ok=True)
    RESULT.write_text(json.dumps({"summary": summary, "theory": THEORY,
                                  "fem": FEM}, ensure_ascii=False, indent=2),
                      encoding="utf-8")
    print("=" * 72)
    print(f"  {npass}/{n} PASS  worst_rel(ANSYS CSV)={worst:.3g}")
    print(f"  证据：{RESULT.relative_to(ROOT)}")
    print("=" * 72)
    return 0 if npass == n else 1


if __name__ == "__main__":
    sys.exit(main())
