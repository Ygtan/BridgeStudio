#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""② 阶段 / CB3D21：真实双塔三跨斜拉桥「成桥态起点全过程稳定」同源导出。

唯一数据源是 `COMPLETION_CFG` + `EPS0` + `PINC`：

    ModelSpec3D (mode=STATIC, 设计线形)
      ├─ *.dat   : *EN ... L0=L/(1+EPS0)  +  STABASIS=COMPLETION 键
      │            + *STABILITY_LOAD (跨中控制节点的 Z 向增量荷载)
      └─ *.inp   : 同一份设计线形坐标 + INISTATE eps=(L-L0)/L0=EPS0
                   + 两段求解（step1 恒载静力 / step2 增量荷载）

力学口径（2026-11-15 探针定标，见
FEM-Eigen/tests/benchmark/completion_stability_3d/probes/README.md）：

* FEM 侧 `R = F0 + λ·Finc − Fint(u)`，起点是 `MODE=STATIC` 的成桥态
  收敛位移 `u0`；`STABASIS=COMPLETION` 不改写 `m`，故 `RES0` 与
  `[NEWTON] RESLAST` 同量级（实测 ~1e-2 N），起点严格闭合。
  **不能用 `MODE=COMPLETION`**：索长迭代改写 `m.elements[*].L0`，
  与 `u0` 不同源，实测 `RES0=3.15 MN`。
* ANSYS 侧 `step1`（`TIME=1`）先求成桥态；`step2` 把**控制节点**（按
  `CTRL_X` 坐标反查的跨中桥面节点，早期写死 1016）的荷载从 `F_orig`
  ramp 到 `F_orig − LAMMAX·PINC`，`TIME=1→2`。
  荷载控制主 job 的 `λ_FEM = (TIME−1)·LAMMAX`，
  `ΔUZ = UZ − UZ_step1` 与 FEM `[STABILITY]` 的 `(λ, CTRL)` 逐点对拍。
  `ARCLEN` 交叉验证 job 只比终点位移（其 `TIME` 不是 λ）。
* **不用反力换算 λ**：完整斜拉桥 50 个 `F` / 34 个约束节点上
  `ΣRF,FZ` 在 step2 随加载反而下降，反力求和不可用。
* 该算例路径单调硬化、无极限点，ANSYS 荷载控制即可覆盖全程；
  越过极限点的能力由 L/N 阶段独立基准题与 FEM 弧长内核证明。

APDL 全 ASCII，阶段标题用英文。不进 CTest 的编排见
`cases/run_cases_completion.py`。
"""
from __future__ import annotations

import math
import re
from pathlib import Path

from cable_stayed_3d import build_cable_stayed_3d
from ansys_bridge_nl import spec_nl_to_apdl, initial_cable_strain

CASE_ID = "cb3d21_completion_stability"
COMPLETION_CASE_NAME = "CB3D21_completion_stability_vs_ansys"

# 与 CB3D10 相同的双塔三跨斜拉桥几何/材料/恒载，仅 mode 改 STATIC
COMPLETION_CFG = dict(
    main_span=80.0, side_span=30.0, tower_height=25.0,
    n_cable=4, panel=10.0,
    B=12.0, h=2.5, tf=0.28, tw=0.45,
    tower_b=3.0, tower_h=3.0,
    q_deck=50e3, cable_area_mm2=3000.0,
    cable_dens=0.0,                 # W=0 -> 关闭垂度/Ernst
    mode="STATIC", method="DECK",
)

EPS0 = 8.0e-4        # 统一初始应变：FEM 工程应变 vs LINK180 Almansi 差 O(eps)
PINC = 1.0e6         # FEM *STABILITY_LOAD 的参考增量荷载 N（向下）
LAMMAX = 4.55        # ANSYS step2 目标荷载 = F_orig - LAMMAX*PINC
                     # 略小于 FEM 定标路径 lambda_final=4.5530675，
                     # 保证全部 ANSYS 子步都落在 FEM 路径内、可对拍
CTRL_DOF = 3
#: 控制点按**坐标**定位，不按节点号。原先写死 `CTRL_NODE = 1016`（分块编号
#: 1001/2001/3001 时代的桥面节点 x=67.3333）；提交 `2584445 全量切换紧凑分块
#: 编号` 之后该号已不存在，内核 `*STABILITY_LOAD` 里 `safeDof(1016)= -1` →
#: Finc 全零 → `[STABILITY] STATUS=not_applicable ERROR=zero_incremental_load`。
#: 那不是"没算"，是控制点指空了；而下游 `compare_report` 又会因为路径为空
#: 直接 IndexError。改成按坐标反查，建造器怎么重编号都指同一个物理点。
CTRL_X = 67.33333333333334
VMAX = 0.07          # ARCTRM 保护阈值；大于预期终点 |UZ|≈0.060，两个 job
                     # 都靠 TIME 终止、覆盖范围一致（不提前截断）

TITLE = "CB3D21 completion-state stability path - FEM vs ANSYS two-step"


def ctrl_node(model) -> int:
    """按设计线形反查控制点节点号：x 最接近 `CTRL_X` 的桥面节点（y=z=0）。"""
    best, best_d = 0, float("inf")
    for n in model.nodes:
        if abs(n.y) > 1e-9 or abs(n.z) > 1e-9:
            continue
        d = abs(n.x - CTRL_X)
        if d < best_d:
            best, best_d = n.id, d
    if not best or best_d > 1e-6:
        raise ValueError(
            "控制点 x=%.6g 处没有桥面节点（最近差 %.3g m）" % (CTRL_X, best_d))
    return best


def stab_keys(ctrl_node: int) -> str:
    """`*CABLE_BRIDGE` 的稳定分析 opt-in 键（多行文本，控制点号由参数给定）。"""
    return (
        "STABILITY=1 STABASIS=COMPLETION PATHMETHOD=SPHERE "
        f"CTRLNODE={ctrl_node} CTRLDOF={CTRL_DOF} CTRLTARGET=0.05\n"
        "DS0=0.002 DSMAX=0.01 DSMIN=1.0e-9 PSI=0.5\n"
        "MAXPATHSTEP=2000 STABITER=40 STABTOL=1.0e-7 STRAIN=0\n"
    )

ANSYS_CASES = [
    {"id": "cs_load", "arclen": False, "time2": 2.0,
     "desc": "load-controlled step 2 (primary path benchmark)"},
    {"id": "cs_arc", "arclen": True, "time2": 6.0,
     "desc": "ARCLEN step 2 (endpoint cross-check only)"},
]


def build_model():
    """返回 (ModelSpec3D, info)；model 的 mode 已是 STATIC。"""
    return build_cable_stayed_3d(**COMPLETION_CFG)


def design_coords(model) -> dict[int, tuple[float, float, float]]:
    """设计线形（参考构形）坐标。② 的 FEM 与 ANSYS 共用这一份。"""
    return {n.id: (float(n.x), float(n.y), float(n.z))
            for n in model.nodes}


def cable_elements(model) -> list:
    kinds = {t.id: t.kind for t in model.etypes}
    return [e for e in model.elements if kinds[e.etype] == "CABLE"]


def cable_l0(model, coords: dict | None = None) -> dict[int, float]:
    """每根索的无应力长 L0 = L_design / (1 + EPS0)。唯一数据源。"""
    if coords is None:
        coords = design_coords(model)
    out: dict[int, float] = {}
    for e in cable_elements(model):
        p1, p2 = coords[e.n1], coords[e.n2]
        L = math.sqrt(sum((b - a) ** 2 for a, b in zip(p1, p2)))
        if L <= 0.0:
            raise ValueError(f"索单元 {e.id} 的参考弦长非法")
        out[e.id] = L / (1.0 + EPS0)
    return out


def node_load(model, node: int, dof: int) -> float:
    """节点荷载（合并重复 (node,dof)，与 spec_nl_to_apdl 的口径一致）。"""
    v = 0.0
    for ld in model.loads:
        if ld.node == node and ld.dof == dof:
            v += float(ld.value)
    return v


def _do_en_expr(expr: str, i: int) -> int | None:
    """求 `*DO` 块里 `*EN` 的 I 表达式：`I` / `I+k` / `I-k` / 常数，认不出返回 None。"""
    e = expr.replace(" ", "")
    if e == "I":
        return i
    m = re.match(r"^I([+-])(\d+)$", e)
    if m:
        k = int(m.group(2))
        return i + k if m.group(1) == "+" else i - k
    return int(e) if e.isdigit() else None


def dat_with_l0_and_stability(txt: str, l0: dict[int, float], *,
                              stab: str, inc_load: str) -> str:
    """改写 `to_dat()` 的输出：索单元逐根写显式 L0；`*CABLE` 前插稳定键；
    `*END` 前插 `*STABILITY_LOAD`（`inc_load` 是那一行文本）。

    抽成公共函数是因为 CB3D21（成桥态起点）与 CB3D22（薄塔极值点）两个算例
    的 .dat 改写逻辑完全同形，先前各写一份 —— 于是同一个「写死块号」的坑
    在两边各埋一次，重编号后两边一起坏。
    """
    raw = txt.splitlines()
    lines: list[str] = []
    i = 0
    while i < len(raw):
        s = raw[i].strip()
        # 紧凑块：*DO I a b / *EN,I,<expr>,<expr> / *ENDDO
        mdo = re.match(r"^\*DO\s+I\s+(\d+)\s+(\d+)$", s)
        if mdo and i + 2 < len(raw):
            a, b = int(mdo.group(1)), int(mdo.group(2))
            men = re.match(r"^\*EN,\s*I\s*,\s*([^,]+),\s*([^,\s]+)\s*$",
                           raw[i + 1].strip())
            if (men and raw[i + 2].strip() == "*ENDDO"
                    and all(eid in l0 for eid in range(a, b + 1))):
                pairs = [(_do_en_expr(men.group(1), eid),
                          _do_en_expr(men.group(2), eid))
                         for eid in range(a, b + 1)]
                if all(p[0] is not None and p[1] is not None for p in pairs):
                    for eid, (n1, n2) in zip(range(a, b + 1), pairs):
                        lines.append(f"*EN,{eid},{n1},{n2} L0={l0[eid]:.17g}")
                    i += 3
                    continue
        m = re.match(r"^\*EN,(\d+),(\d+),(\d+)\s*$", s)
        if m and int(m.group(1)) in l0:
            eid = int(m.group(1))
            lines.append(f"*EN,{eid},{m.group(2)},{m.group(3)} "
                         f"L0={l0[eid]:.17g}")
            i += 1
            continue
        if s == "*CABLE":
            lines.extend(stab.rstrip("\n").split("\n"))
            lines.append(raw[i])
            i += 1
            continue
        if s == "*END":
            lines.append("*STABILITY_LOAD")
            lines.append(inc_load)
            lines.append(raw[i])
            i += 1
            continue
        lines.append(raw[i])
        i += 1
    return "\n".join(lines) + "\n"


def fem_dat(model, l0: dict[int, float]) -> str:
    """FEM .dat：ModelSpec3D.to_dat() + 显式 L0 + 稳定性键 + 增量荷载。

    索单元的显式 L0 必须逐根写（`*CABLE` 的 L0 缺省时内核按几何现算，
    成桥态就不是同一回事）。`to_dat()` 会把规则段写成 `*DO I a b` +
    `*EN,I,...` + `*ENDDO` 紧凑块，这里要把「索单元落在块内」的情况展开。

    **不能写死块号**：原先只认 `*DO I 9006 9008`（分块编号 9001+ 时代的
    三根中跨索）；提交 `2584445 紧凑分块编号` 后那三根变成 66~68，块号不再
    匹配 → 三根索悄悄丢掉显式 L0 → 成桥态 u0 从 -9.93 mm 变成 -14.91 mm，
    `FEM CTRL0 vs ANSYS step1 UZ` 差 4.98 mm 直接判 FAIL。现在按块内 id
    是否都在 `l0` 里决定展不展开，与编号无关。
    """
    txt = model.to_dat()
    if "MODE=STATIC" not in txt:
        raise ValueError("模型不是 MODE=STATIC：② 必须用 STATIC 保证起点闭合")
    cn = ctrl_node(model)
    return dat_with_l0_and_stability(
        txt, l0, stab=stab_keys(cn), inc_load=f"{cn} {CTRL_DOF} {-PINC:.17g}")


def ansys_curve_apdl(model, l0: dict[int, float], *,
                     jobname: str, case: dict) -> tuple[str, dict]:
    """两段 ANSYS APDL：复用 spec_nl_to_apdl 建模 + 插入 step2 + 曲线 CSV。"""
    coords = design_coords(model)
    eps = initial_cable_strain(model, coords=coords, l0=l0)
    for eid, val in eps.items():
        if abs(val - EPS0) > 1e-12:
            raise ValueError(f"索 {eid} 的 INISTATE eps={val} 与 EPS0 不同源")
    base, info = spec_nl_to_apdl(model, jobname=jobname, coords=coords,
                                 l0=l0, title=TITLE)
    cn = ctrl_node(model)
    f_orig = node_load(model, cn, CTRL_DOF)
    f_end = f_orig - LAMMAX * PINC

    step2 = [
        f"! ---- load step 2: incremental load ({case['desc']}) ----",
        f"F,{cn},FZ,{f_end:.15g}",
    ]
    if case["arclen"]:
        step2.append("ARCLEN,ON,0.01,1.0E-8")
    step2 += [
        "NSUBST,600,3000,20",
        "NEQIT,60",
        f"TIME,{case['time2']:.12g}",
        f"ARCTRM,U,{VMAX:.9g},{cn},UZ",
        "OUTRES,ALL,ALL",
        "SOLVE",
    ]
    post = [
        "/POST1",
        "*GET,NSET,ACTIVE,0,SET,NSET",
        "*DIM,CURV,ARRAY,NSET,4",
        "*DO,I,1,NSET",
        " SET,,,,,,,I",
        f" *GET,VZ,NODE,{cn},U,Z",
        " *GET,TNOW,ACTIVE,0,SET,TIME",
        " CURV(I,1)=I", " CURV(I,2)=TNOW", " CURV(I,3)=VZ", " CURV(I,4)=0",
        "*ENDDO",
        f"*CFOPEN,{jobname}_curve,csv",
        "*VWRITE,CURV(1,1),CURV(1,2),CURV(1,3),CURV(1,4)",
        " (1X,F8.0,3(1X,E20.12))",
        "*CFCLOS",
        "FINISH", "/EXIT,NOSAVE",
    ]
    out: list[str] = []
    inserted = False
    for ln in base.splitlines():
        s = ln.strip()
        if s == "/POST1":
            out.extend(post)
            break
        if s == "OUTRES,ALL,LAST":
            out.append("OUTRES,ALL,ALL")
            continue
        out.append(ln)
        if s == "SOLVE" and not inserted:
            inserted = True
            out.extend(step2)
    if not inserted:
        raise ValueError("spec_nl_to_apdl 输出中找不到第一个 SOLVE")
    info = dict(info)
    info["f_orig"] = f_orig
    info["f_end"] = f_end
    info["eps_uniform"] = EPS0
    return "\n".join(out) + "\n", info


def read_curve_csv(path: Path) -> list[tuple[float, float, float]]:
    """ANSYS 逐子步曲线：[(iset, TIME, UZ)]。"""
    out: list[tuple[float, float, float]] = []
    for ln in Path(path).read_text(encoding="utf-8",
                                   errors="replace").splitlines():
        q = ln.split()
        if len(q) < 3:
            continue
        try:
            out.append((float(q[0]), float(q[1]), float(q[2])))
        except ValueError:
            continue
    return out


def read_fem_path(path: Path) -> list[tuple[float, float]]:
    """FEM [STABILITY] 段：[(lambda, ctrl)]，ctrl 是相对 u0 的增量。"""
    out: list[tuple[float, float]] = []
    for ln in Path(path).read_text(encoding="utf-8",
                                   errors="replace").splitlines():
        m = re.match(r"^I STEP=\d+ LAMBDA=(\S+) CTRL=(\S+)", ln.strip())
        if m:
            out.append((float(m.group(1)), float(m.group(2))))
    return out


def interp_ctrl(fem: list[tuple[float, float]], lam: float) -> float:
    """FEM 路径按 λ 线性插值出控制位移增量。"""
    if not fem:
        raise ValueError("FEM 路径为空")
    if lam <= fem[0][0]:
        return fem[0][1]
    if lam >= fem[-1][0]:
        return fem[-1][1]
    lo, hi = 0, len(fem) - 1
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if fem[mid][0] <= lam:
            lo = mid
        else:
            hi = mid
    a, b = fem[lo], fem[hi]
    return a[1] + (b[1] - a[1]) * (lam - a[0]) / (b[0] - a[0])


def model_json(model) -> str:
    return model.model_dump_json(indent=2)


if __name__ == "__main__":
    m, info = build_model()
    coords = design_coords(m)
    l0 = cable_l0(m, coords)
    dat = fem_dat(m, l0)
    print(f"model: {len(m.nodes)} nodes / {len(m.elements)} elems / "
          f"{len(l0)} cables")
    print(f"L0 range: {min(l0.values()):.9g} .. {max(l0.values()):.9g}")
    print(f"F_orig({ctrl_node(m)},FZ) = {node_load(m, ctrl_node(m), CTRL_DOF):.12g}")
    print(f"dat: {len(dat.splitlines())} lines, MODE=STATIC ok, "
          f"STABASIS=COMPLETION ok, *STABILITY_LOAD ok")
    for c in ANSYS_CASES:
        apdl, ai = ansys_curve_apdl(m, l0, jobname="probe_" + c["id"],
                                    case=c)
        print(f"apdl[{c['id']}]: {len(apdl.splitlines())} lines, "
              f"f_end={ai['f_end']:.12g}, eps={ai['eps_uniform']:.3g}")
