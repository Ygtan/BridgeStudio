#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""材料非线性的第三方对拍：**理想弹塑性矩形悬臂纯弯**的 M–κ 曲线。

对拍对象与口径
------------
命题只有一个：矩形截面在**理想弹塑性**（STEEL + fy，切线模量 0）下，
弯矩与曲率的关系是否与严格解析解一致。

解析解（闭式，可手算复核）::

    M/My = 1.5 − 0.5·(κy/κ)²      (κ ≥ κy，矩形，弹塑性)
    ⇒ κ = κy / sqrt(3 − 2·M/My)   (1 ≤ M/My < 1.5)

两侧实现：

1. **FEM-Eigen**（`example_3d_stage_nl.exe`，经 `solver_3d` 的 `stage_nl` 键）：
   BEAM 单元 + `*R` 的 `MATKIND=STEEL/MATFY=` 纤维截面。**荷载控制**
   （端部集中弯矩 `MY`），从端部挠度反推曲率 κ = 2δ/L²。
2. **ANSYS 18.0**：二维平面应力 `PLANE182` + `TB,BISO`（理想弹塑性），
   端面按 `Ux = θ·y` 强加刚性转角（**位移控制**，理想弹塑性在极限附近
   力控制必失稳），反力矩 M = Σ RFx·y。

为什么用二维平面应力而不是 BEAM188：BEAM188 的标准矩形截面默认只有
2×2 个截面积分点，塑性段无法表示渐进屈服（实测 1.1My 仍全弹性，
后续偏差到 +45%），那是 ANSYS 侧的离散问题，不能用来判 FEM。二维
平面应力没有「截面积分点」这一层，连续体的塑性解是干净的第三方基准。

三条口径边界（结论必须照抄）
--------------------------
1. **截面对比的前提是矩形**：FEM 侧纤维截面按等效矩形离散
   （h=√(12Iz/A)、b=√(12Iy/A)）；对真实矩形这一步是**精确**的（无近似），
   所以本算例可以用它判误差；非矩形截面不能这样用。
2. **FEM 默认纤维网格（8×4）在接近 Mp 时明显偏刚**（实测 M/My=1.45 处
   曲率偏小 23%）。本脚本默认用 64×64 网格做对拍，并另跑一组 8×4 作为
   「默认网格边界」的证据，不把默认网格的误差算到 ANSYS 头上。
3. 两侧几何非线性都开（FEM 共转列式 / ANSYS NLGEOM,ON），但本算例
   θ ≤ 0.05 rad，几何效应 <0.1%，不构成额外口径差。
"""
from __future__ import annotations

import argparse
import json
import math
import subprocess
import sys
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "cases"))

import solver_3d                                   # noqa: E402
from cases.env_config import ENV                   # noqa: E402
from model_spec_3d import (                        # noqa: E402
    Boundary3D, ElemTypeDef3D, Element3D, Material3D, ModelSpec3D,
    NodalLoad3D, Node3D, RealConst3D, Stage3D,
)

# 截面与材料（方截面：消除「绕哪根轴」的取向歧义）
E_MOD = 2.0e11
NU = 0.3
FY = 235.0e6
SIDE = 0.15
L_BEAM = 1.0
N_ELEM = 4

AREA = SIDE * SIDE
INERTIA = SIDE * SIDE ** 3 / 12.0
J_TORS = 2.25e-4            # 纯弯不涉及扭转，取正值即可
M_YIELD = FY * INERTIA / (SIDE / 2.0)          # 132187.5 N·m
M_PLASTIC = FY * SIDE * SIDE ** 2 / 4.0        # 198281.25 N·m
KAPPA_YIELD = M_YIELD / (E_MOD * INERTIA)

# 荷载控制的考查点（FEM 侧）与曲率比考查点（ANSYS 侧）
FEM_RATIOS = (0.5, 0.9, 1.1, 1.2, 1.3, 1.35, 1.4, 1.45)
ANSYS_KAPPA_RATIOS = (0.5, 0.9, 1.1, 1.2, 1.3, 1.4, 1.6, 2.0)


# ---------------------------------------------------------------- 闭式
def kappa_of_moment(ratio: float) -> float:
    """给定 M/My 反解 κ（理想弹塑性矩形）。"""
    if ratio <= 1.0:
        return KAPPA_YIELD * ratio
    if ratio >= 1.5:
        raise ValueError("M/My ≥ 1.5 时无平衡解（达到全塑性弯矩 Mp=1.5My）")
    return KAPPA_YIELD / math.sqrt(3.0 - 2.0 * ratio)


def moment_of_kappa(kappa_ratio: float) -> float:
    """给定 κ/κy 正解 M/My。"""
    if kappa_ratio <= 1.0:
        return kappa_ratio
    return 1.5 - 0.5 / kappa_ratio ** 2


# ---------------------------------------------------------------- FEM 侧
def build_model(ratio: float, nf: int) -> ModelSpec3D:
    m = ratio * M_YIELD
    nodes = [Node3D(id=i + 1, x=L_BEAM * i / N_ELEM, y=0.0, z=0.0)
             for i in range(N_ELEM + 1)]
    real = RealConst3D(id=1, A=AREA, IY=INERTIA, IZ=INERTIA, J=J_TORS,
                       G=E_MOD / (2.0 * (1.0 + NU)), W=0.0,
                       MATKIND="STEEL", MATFY=FY)
    if nf > 0:
        real.MATNFY = nf
        real.MATNFZ = nf
    return ModelSpec3D(
        title=f"matnl 纯弯 M/My={ratio}",
        nodes=nodes,
        materials=[Material3D(id=1, E=E_MOD)],
        reals=[real],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=i + 1, etype=1, n1=i + 1, n2=i + 2)
                  for i in range(N_ELEM)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
        loads=[NodalLoad3D(node=N_ELEM + 1, dof=5, value=m)],
        stages=[Stage3D(id=1, activate=[i + 1 for i in range(N_ELEM)],
                        loads=[NodalLoad3D(node=N_ELEM + 1, dof=5, value=m)])],
    )


def fem_curve(out_dir: Path, nf: int, tag: str) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    for ratio in FEM_RATIOS:
        res = solver_3d.solve(build_model(ratio, nf), kind="stage_nl",
                              out_dir=out_dir, dat_name=f"{tag}_{ratio}.dat")
        tip = res.final_disp.get((N_ELEM + 1, 3))
        if tip is None:
            raise RuntimeError(f"FEM 结果缺少端点 Z 位移（M/My={ratio}）")
        kappa = 2.0 * abs(float(tip)) / L_BEAM ** 2
        rows.append({"m_ratio": ratio,
                     "kappa_ratio": kappa / KAPPA_YIELD,
                     "tip_uz_m": float(tip)})
    return rows


# ---------------------------------------------------------------- ANSYS 侧
APDL_HEAD = """/PREP7
/TITLE, matnl 2D plane stress EPP pure bending
ET,1,PLANE182
KEYOPT,1,3,3
R,1,{side}
MP,EX,1,{E:.6E}
MP,PRXY,1,{nu}
TB,BISO,1,1
TBDATA,1,{fy:.6E},0.0
RECTNG,0,{L},{y_lo},{y_hi}
LESIZE,ALL,{mesh}
MSHKEY,1
AMESH,ALL
NSEL,S,LOC,X,-1E-9,1E-9
D,ALL,UX,0
D,ALL,UY,0
ALLSEL,ALL
FINISH
/SOLU
ANTYPE,0
NLGEOM,1
NROPT,FULL
PRED,ON
NEQIT,100
OUTRES,ALL,ALL
*GET,nmax,NODE,0,NUM,MAX
"""


def write_apdl(path: Path, kappa_ratios: tuple[float, ...], mesh: float) -> None:
    steps = []
    for i, r in enumerate(kappa_ratios):
        steps.append(f"""RR={r}
RT=RR*{KAPPA_YIELD:.12E}
*DO,ii,1,nmax
  *IF,ABS(NX(ii)-{L_BEAM}),LT,1E-9,THEN
    D,ii,UX,RT*NY(ii)
  *ENDIF
*ENDDO
NSUBST,20,200,10
SOLVE
MS=0
*DO,ii,1,nmax
  *IF,ABS(NX(ii)-{L_BEAM}),LT,1E-9,THEN
    *GET,RXi,NODE,ii,RF,FX
    MS=MS+RXi*NY(ii)
  *ENDIF
*ENDDO
*CFOPEN,matnl_ansys,csv,,APPEND
*VWRITE,RR,MS
%10.4F, %20.10E
*CFCLOS
""")
    path.write_text(APDL_HEAD.format(side=SIDE, E=E_MOD, nu=NU, fy=FY, L=L_BEAM,
                                     y_lo=-SIDE / 2.0, y_hi=SIDE / 2.0, mesh=mesh)
                    + "\n".join(steps) + "FINISH\n", encoding="ascii")


def run_ansys(out_dir: Path) -> list[dict[str, Any]]:
    if ENV.ansys_exe is None or not ENV.ansys_exe.exists():
        raise RuntimeError("未找到 ANSYS（设置 ANSYS_EXE 或 config.local.json）")
    inp = out_dir / "matnl_2d.inp"
    csv = out_dir / "matnl_ansys.csv"
    csv.unlink(missing_ok=True)
    write_apdl(inp, ANSYS_KAPPA_RATIOS, mesh=SIDE / 24.0)
    subprocess.run([str(ENV.ansys_exe), "-b", "-j", "matnl2d", "-i", str(inp),
                    "-o", str(out_dir / "matnl_ansys.out")],
                   cwd=str(out_dir), capture_output=True, text=True,
                   encoding="gbk", errors="replace", timeout=1800, check=False)
    if not csv.exists():
        raise RuntimeError("ANSYS 未产出结果 CSV（见 matnl_ansys.out）")
    rows = []
    for line in csv.read_text(encoding="utf-8", errors="replace").splitlines():
        parts = line.replace(",", " ").split()
        if len(parts) < 2:
            continue
        try:
            rows.append({"kappa_ratio": float(parts[0]),
                         "m_ratio": abs(float(parts[1])) / M_YIELD})
        except ValueError:
            continue
    if not rows:
        raise RuntimeError("ANSYS 结果 CSV 为空")
    return rows


# ---------------------------------------------------------------- 汇总
def _interp(x: float, pts: list[tuple[float, float]]) -> float | None:
    """分段线性插值（pts 按 x 升序）。组外返回 None，不外推。"""
    if not pts or x < pts[0][0] or x > pts[-1][0]:
        return None
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        if x0 <= x <= x1:
            if x1 == x0:
                return y0
            return y0 + (y1 - y0) * (x - x0) / (x1 - x0)
    return pts[-1][1]


def main() -> int:
    ap = argparse.ArgumentParser(description="材料非线性三方对拍")
    ap.add_argument("--offline", action="store_true",
                    help="不跑 ANSYS，只做闭式 + FEM（CI 用）")
    ap.add_argument("--nf", type=int, default=64, help="纤维网格数（默认 64）")
    args = ap.parse_args()

    out = ROOT / "out" / "_matnl_parity"
    out.mkdir(parents=True, exist_ok=True)

    print(f"My={M_YIELD/1e3:.3f} kN·m  Mp={M_PLASTIC/1e3:.3f} kN·m  "
          f"κy={KAPPA_YIELD:.6e} 1/m  Mp/My={M_PLASTIC/M_YIELD:.3f}")

    fem64 = fem_curve(out, args.nf, f"fem{args.nf}")
    fem_def = fem_curve(out, 0, "femdef")

    ansys: list[dict[str, Any]] = []
    if not args.offline:
        ansys = run_ansys(out)

    print("\n[1] FEM 纤维梁 vs 闭式（荷载控制，κ 由端部挠度反推）")
    print(f'{"M/My":>5} {"κ/κy_FEM":>11} {"κ/κy_闭式":>11} {"rel":>10}'
          f' {"（默认 8×4）":>13}')
    fem_rows = []
    for r, d in zip(FEM_RATIOS, fem64):
        closed = kappa_of_moment(r) / KAPPA_YIELD
        rel = (d["kappa_ratio"] - closed) / closed
        dflt = next(x["kappa_ratio"] for x in fem_def if x["m_ratio"] == r)
        rel_d = (dflt - closed) / closed
        fem_rows.append({"m_ratio": r, "kappa_ratio": d["kappa_ratio"],
                         "kappa_closed": closed, "rel": rel,
                         "kappa_ratio_default": dflt, "rel_default": rel_d})
        print(f'{r:5.2f} {d["kappa_ratio"]:11.5f} {closed:11.5f} {rel:10.2e}'
              f' {rel_d:13.2e}')

    ansys_rows = []
    if ansys:
        print("\n[2] ANSYS 二维平面应力（位移控制）vs 闭式")
        print(f'{"κ/κy":>5} {"M/My_ANSYS":>11} {"M/My_闭式":>11} {"rel":>10}'
              f' {"FEM 插值":>10}')
        fem_pts = sorted((d["kappa_ratio"], d["m_ratio"]) for d in fem64)
        for d in ansys:
            k = d["kappa_ratio"]
            closed = moment_of_kappa(k)
            rel = (d["m_ratio"] - closed) / closed
            fem_i = _interp(k, fem_pts)
            ansys_rows.append({"kappa_ratio": k, "m_ratio": d["m_ratio"],
                               "m_closed": closed, "rel": rel,
                               "m_fem_interp": fem_i})
            print(f'{k:5.2f} {d["m_ratio"]:11.5f} {closed:11.5f} {rel:10.2e}'
                  f' {(fem_i if fem_i is not None else float("nan")):10.5f}')

    # 极限：κ→∞ 时 M→1.5My（用 2.0 那个点看趋势即可，不宣称收敛到 Mp）
    limit_note = ""
    if ansys_rows:
        top = ansys_rows[-1]
        limit_note = (f"κ/κy={top['kappa_ratio']:.2f} 时 M/My="
                      f"{top['m_ratio']:.4f}（凹向 Mp=1.5，未达）")

    summary = {
        "model": "理想弹塑性矩形悬臂纯弯（方截面 0.15×0.15，L=1.0，fy=235 MPa）",
        "M_yield_Nm": M_YIELD,
        "M_plastic_Nm": M_PLASTIC,
        "kappa_yield_1_m": KAPPA_YIELD,
        "fem_fiber_grid": args.nf,
        "closed_form": "M/My = 1.5 − 0.5(κy/κ)²（κ≥κy）",
        "fem": fem_rows,
        "ansys": ansys_rows,
        "ansys_available": bool(ansys),
        "limit_note": limit_note,
        "boundaries": [
            "截面对比前提是矩形：等效矩形离散对真实矩形精确，非矩形不适用",
            "FEM 默认纤维网格 8×4 在 M/My=1.45 处曲率偏小约 23%，对拍用 64×64",
            "BEAM188 标准矩形截面默认 2×2 截面积分点，塑性段不可用（故用二维平面应力）",
        ],
    }
    # 离线运行**不能覆盖**带 ANSYS 的完整产物：否则 CI 跑一次 --offline
    # 就把守卫要用的第三方数据清空（守卫会退化成 SKIP）。
    dst = ROOT / "out" / ("ansys_matnl_result_offline.json" if args.offline
                          else "ansys_matnl_result.json")
    dst.write_text(json.dumps(summary, ensure_ascii=False, indent=2),
                   encoding="utf-8")
    print(f"\n已写 {dst}")
    if limit_note:
        print("极限趋势：" + limit_note)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
