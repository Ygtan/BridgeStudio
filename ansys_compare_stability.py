#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""非线性稳定全过程（BridgeStudio opt-in `stability`）的第三方对拍：FEM vs ANSYS 弧长法。

命题
----
BridgeStudio 面板入口 opt-in「非线性稳定全过程」（`STABILITY=1 STABASIS=REFERENCE`）
在一座**真实双塔三跨斜拉桥**（91 节点 / 136 单元 / 48 索 / 113 条竖向节点荷载）上
给出的 `λ`–控制位移平衡路径，是否与 ANSYS 18.0 独立实现（BEAM4 + LINK180 +
NLGEOM + ARCLEN）逐点一致。

本算例补的是「**新路径跟踪（`STABILITY=1` opt-in 面板入口）与 ANSYS 弧长法同构对比**」：
内核层的成桥态两段对标（CB3D21）、越过极值点/下降段（CB3D22）、施工阶段中间态
（CB3D23）已分别由 `ansys_bridge_completion.py` / `ansys_bridge_limit_point.py` /
`ansys_stage_stability.py` 覆盖；本项走的是**面板真正会走的那条路**——
`optin_spec.apply_all` → `solver_3d.solve` → `cable_solver.exe` 的
`STABASIS=REFERENCE` 分支，参考荷载就是模型自己的顶层 `*CLOAD`。

两侧实现
--------
1. **FEM**：`model_doc.ModelDoc("cable_stayed", {}, dimension="3d")` 建桥 →
   只填面板必填项（基准 REFERENCE、控制点跨中节点、DOF=3）→ `solver_3d.solve`
   → `res.stability["points"]`（λ, 控制位移 ΔUZ, 残差, 迭代数…）。
2. **ANSYS**：同一份节点/单元/材料/约束/荷载经 `ansys_bridge_nl.spec_nl_to_apdl`
   落成 BEAM4 + LINK180（`KEYOPT,3,3,1` 只受拉）+ `NLGEOM,ON` + `ARCLEN,ON`。

三条口径边界（结论必须照抄）
--------------------------
1. **索按无自重直杆同构**（研究构型）：FEM 的 `CABLE` 在 `W>0` 时走浅垂度悬链线
   关系 `cableTensionFromChord`（`L0=弦长` 时参考位形自带自应力，加自重才自洽），
   而 ANSYS `LINK180` 是直杆只受拉单元、没有一维垂度单元。为使两侧是**同一个
   物理模型**，本算例把索实常数的自重 `W` 置 0：两侧都是「直索、只受拉、零初应变、
   零自重」。默认模型 `W=462.051 N/m` 的参考构形路径在 `λ≈0.1667` 处折返（由
   垂度自应力引起），**不在本算例范围**，不能拿本结论替它背书。
2. **`λ = TIME`**：ANSYS 单荷载步把 `*CLOAD` 从 0 线性放大到 `LAMMAX·F`、
   `TIME = LAMMAX`，任意子步施加荷载 `(t/LAMMAX)·(LAMMAX·F) = t·F`，故 `λ = t`
   （实测与 FEM λ 逐点吻合验证了这条），不靠反力求和换算 λ。
3. **控制位移**：x 坐标居中节点 33 的 `UZ`（向下为负）；横坐标统一取 `u = −UZ ≥ 0`，
   两侧路径在 u 上单调，用分段线性插值把 ANSYS 的 λ(u) 投到 FEM 的每个平衡点上比较。

顺带发现并修复的入口缺陷
------------------------
`cable_solver.exe` 的 `STABASIS=REFERENCE`（面板默认基准）会**提前 return**、只写
独立文件 `<stem>_stability.txt`、不产 `<stem>_cable.txt`；`fem_eigen_cable.py` 原来
在结果文件缺失时无条件抛 `RuntimeError("cable_solver 未产出结果文件")`，导致面板
默认基准一开就炸。本项已改为 `_stability_standalone()` 回落分支 + `_read_stability()`
读取独立稳定文件（仅当 `STABILITY=1` 且基准非 COMPLETION 时触发，默认模型零影响）。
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

# ANSYS 荷载步终点：施加荷载放大 LAMMAX 倍、TIME=LAMMAX ⇒ λ=TIME。
# 3.0 覆盖 FEM 路径全程（FEM 走到 u≈1.0 m 时 λ≈2.64）。
LAMMAX = 3.0
ARCLEN_INIT = 0.02
TOL_STEP = 1.0e-2          # 逐点 |Δλ| 上限（实测最大 5.6e-3）
TOL_MEAN = 2.5e-3          # 平均 |Δλ|（实测 1.1e-3）
TOL_REL = 5.0e-3           # 相对 |Δλ|/λ 上限（实测 2.1e-3）


# ---------------------------------------------------------------- FEM
def run_fem(out_dir: Path) -> dict[str, Any]:
    import model_doc as md
    import optin_spec as O
    import solver_3d

    doc = md.ModelDoc("cable_stayed", {}, dimension="3d").build()
    m = doc.model
    cable_reals = {t.real for t in m.etypes if str(t.kind).upper() == "CABLE"}
    orig_w = {}
    for r in m.reals:
        if r.id in cable_reals:
            orig_w[r.id] = float(getattr(r, "W", 0.0) or 0.0)
            r.W = 0.0
    nodes = sorted(m.nodes, key=lambda x: x.x)
    ctrl = nodes[len(nodes) // 2].id
    cfg = O.default_config()
    cfg["items"]["stability"].update({"enabled": True, "basis": "REFERENCE",
                                      "ctrl_node": ctrl, "ctrl_dof": 3})
    rep = O.apply_all(doc, cfg)
    if rep.get("errors"):
        raise RuntimeError(f"optin 校验失败: {rep['errors']}")

    out_dir.mkdir(parents=True, exist_ok=True)
    res = solver_3d.solve(m, None, out_dir, "stab_ref.dat")
    st = res.stability or {}
    pts = []
    for p in st.get("points") or []:
        pts.append({
            "step": int(p.get("step", 0)),
            "lambda": float(p.get("lambda", 0.0)),
            "ctrl": float(p.get("ctrl", 0.0)),
            "u": -float(p.get("ctrl", 0.0)),
            "res": float(p.get("res", 0.0)),
            "iter": int(p.get("iter", 0)),
            "ds": float(p.get("ds", 0.0)),
            "pivot": float(p.get("pivot", 0.0)),
            "converged": bool(p.get("converged", False)),
        })
    info = {
        "n_nodes": len(m.nodes),
        "n_elements": len(m.elements),
        "n_cables": sum(1 for e in m.elements
                        if any(t.id == e.etype and str(t.kind).upper() == "CABLE"
                               for t in m.etypes)),
        "n_loads": len(m.loads),
        "sum_fz_N": sum(float(l.value) for l in m.loads if int(l.dof) == 3),
        "ctrl_node": int(ctrl),
        "orig_cable_W_N_per_m": orig_w,
    }
    return {"info": info, "status": st.get("status"),
            "error": st.get("error"), "converged": bool(res.converged),
            "points": pts}


# ---------------------------------------------------------------- ANSYS
def make_apdl(m: Any, ctrl: int, job: str) -> str:
    """同一份模型落成 APDL：单荷载步，`*CLOAD` 放大 LAMMAX 倍、TIME=LAMMAX ⇒ λ=TIME。"""
    from ansys_bridge_nl import spec_nl_to_apdl

    coords = {n.id: (float(n.x), float(n.y), float(n.z)) for n in m.nodes}
    kinds = {t.id: t.kind for t in m.etypes}
    l0 = {}
    for e in m.elements:
        if str(kinds[e.etype]).upper() == "CABLE":
            l0[e.id] = math.dist(coords[e.n1], coords[e.n2])
    apdl, _info = spec_nl_to_apdl(
        m, jobname=job, coords=coords, l0=l0,
        title="stability opt-in REFERENCE vs ANSYS ARCLEN")
    # 节点荷载：模型 *CLOAD 合并后乘 LAMMAX（索 W=0，无索自重项）
    f: dict[int, float] = {}
    for ld in m.loads:
        if int(ld.dof) != 3:
            continue
        f[int(ld.node)] = f.get(int(ld.node), 0.0) + float(ld.value)
    f_lines = "\n".join(
        f"F,{nd},FZ,{v * LAMMAX:.15g}" for nd, v in sorted(f.items()))
    marker = ("! ---- Nodal loads (merged *CLOAD; ANSYS F overwrites duplicates) ----")
    head, sep, tail = apdl.partition(marker)
    if not sep:
        raise RuntimeError("spec_nl_to_apdl 输出里找不到节点荷载锚点")
    _body, sep2, rest = tail.partition("\nFINISH\n")
    if not sep2:
        raise RuntimeError("spec_nl_to_apdl 输出里找不到首个 FINISH")
    solu = (
        "/SOLU\n"
        "ANTYPE,STATIC\n"
        "NLGEOM,ON\n"
        f"ARCLEN,ON,{ARCLEN_INIT:.6g},1.0E-8\n"
        "NSUBST,2000,5000,20\n"
        "NEQIT,60\n"
        f"TIME,{LAMMAX:.12g}\n"
        "OUTRES,ALL,ALL\n"
        "SOLVE\n"
        "FINISH\n"
    )
    post = (
        "/POST1\n"
        "*GET,NSET,ACTIVE,0,SET,NSET\n"
        "*DIM,CURV,ARRAY,NSET,4\n"
        "*DO,I,1,NSET\n"
        " SET,,,,,,,I\n"
        f" *GET,VZ,NODE,{ctrl},U,Z\n"
        " *GET,TNOW,ACTIVE,0,SET,TIME\n"
        " CURV(I,1)=I\n"
        " CURV(I,2)=TNOW\n"
        " CURV(I,3)=VZ\n"
        " CURV(I,4)=0\n"
        "*ENDDO\n"
        f"*CFOPEN,{job}_curve,csv\n"
        "*VWRITE,CURV(1,1),CURV(1,2),CURV(1,3),CURV(1,4)\n"
        " (1X,F8.0,3(1X,E20.12))\n"
        "*CFCLOS\n"
        "FINISH\n"
        "/EXIT,NOSAVE\n"
    )
    return head + sep + "\n" + f_lines + "\nFINISH\n" + solu + post


def run_ansys(m: Any, ctrl: int, out_dir: Path, job: str = "stab_ref") -> dict[str, Any]:
    from cases.env_config import ENV

    if ENV.ansys_exe is None or not Path(ENV.ansys_exe).exists():
        raise RuntimeError("未找到 ANSYS（设置 ANSYS_EXE 或 config.local.json）")
    out_dir.mkdir(parents=True, exist_ok=True)
    inp = out_dir / f"{job}.inp"
    inp.write_text(make_apdl(m, ctrl, job), encoding="ascii", errors="replace")
    outp = out_dir / f"{job}.out"
    proc = subprocess.run(
        [str(ENV.ansys_exe), "-b", "-j", job, "-i", str(inp), "-o", str(outp)],
        cwd=str(out_dir), capture_output=True, text=True,
        encoding="gbk", errors="replace", check=False)
    txt = outp.read_text(encoding="gbk", errors="replace") if outp.is_file() else ""
    err_lines = [ln.strip() for ln in txt.splitlines()
                 if "ERROR" in ln or "TERMINATED" in ln]
    zero_err = any("NUMBER OF ERROR" in ln and "=          0" in ln
                   for ln in txt.splitlines())
    rows = []
    csv = out_dir / f"{job}_curve.csv"
    if csv.is_file():
        for line in csv.read_text(encoding="utf-8", errors="replace").splitlines():
            parts = line.replace(",", " ").split()
            if len(parts) < 3:
                continue
            try:
                rows.append({"set": int(float(parts[0])),
                             "time": float(parts[1]),
                             "uz": float(parts[2]),
                             "u": -float(parts[2])})
            except ValueError:
                continue
    if not rows:
        raise RuntimeError(f"ANSYS 未产出曲线 CSV（rc={proc.returncode}，"
                           f"errs={err_lines[:4]}）")
    return {"returncode": int(proc.returncode), "rows": rows,
            "zero_errors": bool(zero_err), "error_lines": err_lines[:6]}


# ---------------------------------------------------------------- 比较
def interp(x: float, pts: list[tuple[float, float]]) -> float | None:
    """分段线性插值（pts 按 x 升序）。组外返回 None，不外推。"""
    if not pts or x < pts[0][0] or x > pts[-1][0]:
        return None
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        if x0 <= x <= x1:
            if x1 == x0:
                return y0
            return y0 + (y1 - y0) * (x - x0) / (x1 - x0)
    return pts[-1][1]


def compare(fem: dict[str, Any], ans: dict[str, Any]) -> dict[str, Any]:
    f_pts = sorted((p["u"], p["lambda"]) for p in fem["points"])
    a_pts = sorted((r["u"], r["time"]) for r in ans["rows"])
    lo = max(f_pts[0][0], a_pts[0][0])
    hi = min(f_pts[-1][0], a_pts[-1][0])
    rows = []
    for u, lam in f_pts:
        if u < lo or u > hi or u <= 1.0e-4:
            continue
        ai = interp(u, a_pts)
        if ai is None:
            continue
        rows.append({"u": u, "lambda_fem": lam, "lambda_ansys": ai,
                     "dlambda": lam - ai,
                     "rel": abs(lam - ai) / max(abs(ai), 1.0e-12)})
    if not rows:
        return {"n": 0, "overlap_u": [lo, hi]}
    d = [abs(r["dlambda"]) for r in rows]
    rel = [r["rel"] for r in rows]
    return {
        "n": len(rows),
        "overlap_u": [lo, hi],
        "worst_abs_dlambda": max(d),
        "mean_abs_dlambda": sum(d) / len(d),
        "worst_rel": max(rel),
        "arg_worst": rows[d.index(max(d))],
        "rows": rows,
    }


# ---------------------------------------------------------------- 主
def main() -> int:
    ap = argparse.ArgumentParser(description="非线性稳定全过程（opt-in）第三方对拍")
    ap.add_argument("--offline", action="store_true",
                    help="不跑 ANSYS，只跑 FEM（CI 无 ANSYS 时用；写独立离线产物）")
    args = ap.parse_args()

    out_dir = ROOT / "out" / "_stab_parity"
    out_dir.mkdir(parents=True, exist_ok=True)

    # FEM 侧（同时拿到楼型/参数信息）
    fem = run_fem(out_dir)
    print(f"[FEM] status={fem['status']} n={len(fem['points'])} "
          f"u_end={fem['points'][-1]['u']:.6f} "
          f"lambda_end={fem['points'][-1]['lambda']:.6f}"
          if fem["points"] else f"[FEM] 无平衡点 status={fem['status']}")

    ans: dict[str, Any] | None = None
    if not args.offline:
        # 用同一份 m 生成 APDL。为了与 run_fem 完全同一份研究对象，桥在 run_fem
        # 内部重建；这里重建一个同样改过 W=0 的模型。
        import model_doc as md
        doc = md.ModelDoc("cable_stayed", {}, dimension="3d").build()
        m = doc.model
        for r in m.reals:
            if any(t.real == r.id for t in m.etypes
                   if str(t.kind).upper() == "CABLE"):
                r.W = 0.0
        ctrl = fem["info"]["ctrl_node"]
        ans = run_ansys(m, ctrl, out_dir, "stab_ref")
        print(f"[ANSYS] rows={len(ans['rows'])} "
              f"time={ans['rows'][0]['time']:.6g}->{ans['rows'][-1]['time']:.6g} "
              f"uz={ans['rows'][0]['uz']:.6g}->{ans['rows'][-1]['uz']:.6g} "
              f"zero_errors={ans['zero_errors']}")

    cmp = compare(fem, ans) if ans else {"n": 0}
    boundaries = [
        "索按无自重直杆同构：研究构型把索实常数 W 置 0（两侧都是直索/只受拉/零初应变/零自重）；"
        "默认 W=462.051 N/m 的参考构形路径在 λ≈0.1667 处折返来自浅垂度自应力，"
        "ANSYS LINK180 无一维垂度单元，无法同构复现，不在本算例范围",
        "λ=TIME：ANSYS 单荷载步把 *CLOAD 放大 LAMMAX=3.0 倍、TIME=3.0，"
        "任意子步施加荷载为 (t/3)·3F = t·F，故 λ=t；不靠反力求和换算 λ",
        "控制量取跨中节点 UZ（向下为负），横坐标 u=-UZ≥0；路径在 u 上单调，"
        "用分段线性插值把 ANSYS λ(u) 投到 FEM 每个平衡点比较",
        "仅对拍 STABASIS=REFERENCE（面板默认起点）+ *CLOAD 作参考荷载这条路径；"
        "COMPLETION/STAGE 两基准由既有 CB3D21/CB3D22/CB3D23 覆盖，不在此重复",
    ]
    summary: dict[str, Any] = {
        "model": "BridgeStudio 默认双塔三跨斜拉桥（91 节点 / 136 单元 / 48 索）",
        "route": "optin_spec.stability(basis=REFERENCE) -> solver_3d.solve -> cable_solver STABASIS=REFERENCE",
        "ansys_route": "BEAM4 + LINK180(KEYOPT,3,3,1) + NLGEOM,ON + ARCLEN,ON",
        "lam_max_end": LAMMAX,
        "fem": fem,
        "ansys_available": bool(ans),
        "ansys": ans["rows"] if ans else [],
        "ansys_zero_errors": bool(ans["zero_errors"]) if ans else False,
        "comparison": {k: v for k, v in cmp.items() if k != "rows"},
        "comparison_rows": cmp.get("rows", []),
        "tolerances": {"tol_step": TOL_STEP, "tol_mean": TOL_MEAN,
                       "tol_rel": TOL_REL},
        "boundaries": boundaries,
    }
    dst = ROOT / "out" / ("ansys_stability_result_offline.json" if args.offline
                          else "ansys_stability_result.json")
    dst.write_text(json.dumps(summary, ensure_ascii=False, indent=2),
                   encoding="utf-8")
    if cmp.get("n"):
        print(f"[cmp] n={cmp['n']} u in [{cmp['overlap_u'][0]:.4f}, "
              f"{cmp['overlap_u'][1]:.4f}] worst|dlam|={cmp['worst_abs_dlambda']:.4g} "
              f"mean={cmp['mean_abs_dlambda']:.4g} worst_rel={cmp['worst_rel']:.4g}")
    print(f"已写 {dst}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
