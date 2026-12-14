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
  K5 材料非线性 5 键：弹性段与线弹性逐位一致、屈服后位移变大、
     CONCRETE 开裂后内核报错退出（无筋纤维截面的边界，如实登记）
  K6 消费侧闭环：solver_3d 注册键 → _surface.csv 解析 → 报告表（不是只看文件）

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
                           ModelSpec3D, NodalLoad3D, Node3D, RealConst3D,
                           Stage3D, validate_model_3d)

EXE = Path(FEM_EIGEN_DIR) / "build" / "example_3d_influence_surface.exe"
NL_EXE = Path(FEM_EIGEN_DIR) / "build" / "example_3d_stage_nl.exe"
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
    # 判据从"覆盖"改成"逐个各跑一次"：内核仍然每目标写同一个 _surface.csv，
    # 但求解侧现在**逐目标各跑一次**把全部目标取回（不再只留最后一个）。
    # 这条要守的是"多目标不静默"——必须告诉用户会多起 N 次进程。
    check("K4 多目标必须告警（内核同写一个 _surface.csv）",
          any("_surface.csv" in w and "逐个目标各跑一次" in w for w in warns),
          str(warns)[:100])

    m = grid(lines=3)
    m.influences = []
    m.lane_surface = LaneSurface3D(
        x_nodes=[nid(1, i) for i in range(NX + 1)],
        y_nodes=[nid(1, 3)], dof=3)
    _, warns = validate_model_3d(m)
    check("K4 有车行道面无 *INFLUENCE_3D 必须有告警",
          any("没有 *INFLUENCE_3D" in w for w in warns), str(warns)[:100])


# ---------------------------------------------------------------- K5
def k5() -> None:
    """3D `*R` 的材料非线性 5 键（MATKIND/MATFY/MATFT/MATNFY/MATNFZ）。

    锚点分三层，一层比一层硬：
      1. **弹性段逐位一致**：MATKIND=STEEL 但 fy 高到永不屈服时，位移必须与
         「完全不写 MATKIND」的弹性解**完全相同**（kernel 用 Gauss-Legendre
         8×4 纤维网格，离散 A/Iy/Iz 与 Kl12 的 EA/EI 逐位相等）；
      2. **屈服方向**：fy 降到 M_root/My≈1.33 后位移必须**变大**（塑性真的
         介入了，不是静默忽略）；
      3. **CONCRETE 的边界**：未开裂时同样与弹性逐位一致；一旦开裂，无筋
         纤维截面受拉区整体退出 → 切线刚度奇异，内核**报错退出**。
         这条是本轮实测出来的限制，如实登记：3D 的 CONCRETE 路径没有钢筋
         纤维，不能用于受弯为主的素混凝土截面。
    """
    print("\nK5 材料非线性：MATKIND/MATFY/MATFT/MATNFY/MATNFZ")
    m = grid(lines=1)
    m.reals[0].MATKIND = "STEEL"
    m.reals[0].MATFY = 2.35e8
    m.reals[0].MATNFY = 10
    dat = m.to_dat()
    row = [ln for ln in dat.splitlines() if ln.startswith("1 A=")]
    check("K5 MATKIND 写进 *R 且位置在既有键之后",
          row and "MATKIND=STEEL" in row[0] and "MATFY=" in row[0]
          and "MATNFY=10" in row[0], row[0][:90] if row else "no row")
    m2 = grid(lines=1)
    check("K5 默认不写 MATKIND（零污染）",
          "MATKIND" not in m2.to_dat() and "MATFY" not in m2.to_dat())

    # --- 拦截
    m = grid(lines=1)
    m.reals[0].MATKIND = "ALUMINIUM"
    errs, _ = validate_model_3d(m)
    check("K5 未知 MATKIND 被拦", any("不受支持" in e for e in errs),
          str(errs)[:80])
    m = grid(lines=1)
    m.reals[0].MATKIND = "STEEL"
    errs, _ = validate_model_3d(m)
    check("K5 STEEL 缺 MATFY 被拦", any("需要正的 MATFY" in e for e in errs),
          str(errs)[:80])
    m = grid(lines=1)
    m.reals[0].MATFY = 2.35e8
    errs, _ = validate_model_3d(m)
    check("K5 给 MATFY 却不给 MATKIND 被拦（会被静默忽略）",
          any("没给 MATKIND" in e for e in errs), str(errs)[:80])
    m = grid(lines=1)
    m.reals[0].MATKIND = "ELASTIC"
    m.reals[0].MATFY = 2.35e8
    errs, _ = validate_model_3d(m)
    check("K5 ELASTIC 却给 MATFY 被拦", any("却又给了 MATFY" in e for e in errs),
          str(errs)[:80])
    m = grid(lines=1)
    m.reals[0].MATKIND = "STEEL"
    m.reals[0].MATFY = 2.35e8
    _, warns = validate_model_3d(m)
    check("K5 必须告警「只在非线性路径生效」",
          any("非线性求解路径" in w for w in warns), str(warns)[:80])

    # --- 数值：悬臂梁（沿 x，固定端全约束，端部竖向集中力）
    def cant(kind: str = "", fy: float = 0.0, ft: float = 0.0,
             p: float = 1.0e4) -> ModelSpec3D:
        nodes = [Node3D(id=i + 1, x=L * i / NX, y=0.0, z=0.0)
                 for i in range(NX + 1)]
        elems = [Element3D(id=i + 1, etype=1, n1=i + 1, n2=i + 2)
                 for i in range(NX)]
        rc = RealConst3D(id=1, A=0.16, IY=I, IZ=I, J=0.0028, G=E / 2.6)
        if kind:
            rc.MATKIND = kind
            rc.MATFY = fy
            rc.MATFT = ft
        return ModelSpec3D(
            title="k5_cant", nodes=nodes,
            materials=[Material3D(id=1, E=E)], reals=[rc],
            etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
            elements=elems,
            boundaries=[Boundary3D(node=1, dofs=(1, 6))],
            stages=[Stage3D(id=1, activate=list(range(1, NX + 1)),
                            loads=[NodalLoad3D(node=NX + 1, dof=3, value=-p)])])

    def run_nl(m: ModelSpec3D, tag: str) -> tuple[float | None, bool]:
        dat = OUT / f"{tag}.dat"
        dat.write_bytes(m.to_dat().replace("\r\n", "\n").encode("utf-8"))
        p = subprocess.run([str(NL_EXE), dat.name], cwd=str(OUT),
                           capture_output=True, text=True, timeout=900)
        if p.returncode != 0:
            return None, False
        txt = (OUT / (dat.name + ".nlstage.txt")).read_text(
            encoding="utf-8", errors="replace")
        dz, inside, conv = None, False, False
        for line in txt.splitlines():
            t = line.strip()
            if t.startswith("STAGE 1 "):
                conv = "converged=1" in t
            elif t == "[U]":
                inside = True
            elif t.startswith("[") and inside:
                inside = False
            elif inside and t:
                q = t.split()
                if len(q) == 3 and int(q[0]) == NX + 1 and int(q[1]) == 3:
                    dz = float(q[2])
        return dz, conv

    d0, c0 = run_nl(cant(), "k5_elastic")
    check("K5 弹性参照端挠度 = PL³/3EI（rel<1e-6）",
          d0 is not None and rel(abs(d0), 1.0e4 * L ** 3 / (3 * E * I)) < 1e-6,
          f"dz={d0:.6e} 闭式={1.0e4 * L ** 3 / (3 * E * I):.6e}")
    d1, c1 = run_nl(cant("STEEL", 1.0e12), "k5_steel_elastic")
    check("K5 永不屈服时与弹性解逐位相同（rel<1e-12）",
          d1 is not None and rel(abs(d1), abs(d0)) < 1e-12,
          f"{d1:.9e} / {d0:.9e}")
    d2, c2 = run_nl(cant("STEEL", 4.2e6), "k5_steel_yield")
    check("K5 部分屈服（M/My≈1.33）后位移变大且收敛",
          d2 is not None and c2 and abs(d2) > abs(d0) * 1.02,
          f"dz={d2} 比弹性={None if d2 is None else round(abs(d2 / d0), 4)}")
    d3, c3 = run_nl(cant("CONCRETE", 0.0, 1.0e7), "k5_conc_elastic")
    check("K5 CONCRETE 未开裂时与弹性解逐位相同（rel<1e-12）",
          d3 is not None and rel(abs(d3), abs(d0)) < 1e-12,
          f"{d3:.9e} / {d0:.9e}")
    d4, c4 = run_nl(cant("CONCRETE", 0.0, 4.0e6), "k5_conc_crack")
    # 开裂后的实测行为（本轮登记）：要么内核非零退出（E=2e11 时「矩阵分解
    # 失败」），要么给出**溢出值**（E=3e10 时 dz≈2.8e147、du=inf），
    # 且 `_nlstage.txt` 里仍写 CONVERGED=1 —— 残差 RESLAST=1.9e7 对 TOLF=1e-6。
    # 故判据只能是「不得静默返回一个可信的弹性量级结果」。
    bad = (d4 is not None and c4
           and abs(d4) < 100 * abs(d0))
    check("K5 CONCRETE 开裂后不得静默给出弹性量级结果", not bad,
          f"dz={d4} conv={c4}（溢出/非零退出都算合格，"
          "内核 converged 标志在此路径不可信）")


# ---------------------------------------------------------------- K6
def k6() -> None:
    """消费侧闭环：`solver_3d` 注册键 → `_surface.csv` 解析 → 报告表。

    K1/K2 验的是「契约写得对、内核算得对」；本节验的是**前处理真的能吃进去**：
    `solver_3d.solve(..., kind="influence_surface")` 必须给出可用的表，
    且表里的极值必须与原始格点逐个对得上（不是另算一套）。
    """
    print("\nK6 影响面消费侧：注册键 → 解析器 → 报告表")
    import tempfile

    import influence_surface_3d as surf3d
    import solver_3d

    m = grid(lines=3)
    m.lane_surface = LaneSurface3D(
        x_nodes=[nid(1, i) for i in range(NX + 1)],
        y_nodes=[nid(0, 3), nid(1, 3), nid(2, 3)], q=-1.0, dof=3)
    r = solver_3d.solve(m, kind="influence_surface", out_dir=OUT)
    s = r.influence_surface
    check("K6 注册键 influence_surface 可用且返回 ok",
          s.get("status") == "ok", str(s.get("status")))
    check("K6 表内格点数 = 7×3 = 21", s.get("count") == 21, f"{s.get('count')}")
    rows = s.get("rows") or []
    check("K6 每个纵向位置一行（7 行）", len(rows) == NX + 1, f"{len(rows)}")
    # values 不随结果对象走（只在 raw 里），所以用 rows 自校验：
    # per-x 的 max 必须等于该 x 下所有 y 的最大值（与 surface_envelope 同源）。
    all_max = max(row["max"] for row in rows) if rows else 0.0
    check("K6 表内极值 = 逐纵向最大中的最大",
          abs(s.get("max", 0.0) - all_max) < 1e-30, f"{s.get('max'):.6e}")
    check("K6 极值出现在中跨（x_node=14，对称）", s.get("max_x") == nid(1, 3),
          f"max_x={s.get('max_x')} 期望={nid(1, 3)}")

    # 单线退化：表里最大值必须等于闭式跨中值
    m1 = grid(lines=1)
    m1.lane_surface = LaneSurface3D(
        x_nodes=[nid(0, i) for i in range(NX + 1)],
        y_nodes=[nid(0, 3)], q=-1.0, dof=3)
    s1 = solver_3d.solve(m1, kind="influence_surface", out_dir=OUT
                         ).influence_surface
    check("K6 单线时表内极值 = L³/48EI（rel<1e-5）",
          rel(s1.get("max", 0.0), L ** 3 / (48 * E * I)) < 1e-5,
          f"{s1.get('max'):.6e} vs {L ** 3 / (48 * E * I):.6e}")

    # 多目标必须带 overwritten 标记（内核只保留最后一个 _surface.csv）
    m2 = grid(lines=1)
    m2.influences = [Influence3D(node=nid(0, 2), dof=3),
                     Influence3D(node=nid(0, 3), dof=3)]
    m2.lane_surface = LaneSurface3D(
        x_nodes=[nid(0, i) for i in range(NX + 1)],
        y_nodes=[nid(0, 3)], q=-1.0, dof=3)
    s2 = solver_3d.solve(m2, kind="influence_surface", out_dir=OUT
                         ).influence_surface
    # 多目标：内核每个目标写同一个 `_surface.csv`，所以求解侧**逐个目标各跑
    # 一次**把全部取回（`overwritten=False`、`n_ok == n_targets`）。单次求解
    # （`SolverSpec.adapt` 直调）仍只剩最后一个，那时 `overwritten=True`。
    check("K6 多目标逐个各跑一次：2/2 取得（不再被覆盖）",
          s2.get("overwritten") is False and s2.get("influences") == 2
          and s2.get("n_targets") == 2 and s2.get("n_ok") == 2,
          f"overwritten={s2.get('overwritten')} n={s2.get('influences')} "
          f"targets={s2.get('n_targets')} ok={s2.get('n_ok')}")

    # 解析器本身：inf/nan 必须跳过，不能当 0 混进结果
    with tempfile.TemporaryDirectory() as td:
        p = Path(td) / "x_surface.csv"
        p.write_text("x_node,y_node,eta\n1,1,0.5\n1,2,inf\n2,1,nan\n2,2,-0.25\n",
                     encoding="utf-8")
        got = surf3d.parse_surface_csv(p)
        check("K6 解析器跳过 inf/nan（不当 0）",
              got == {(1, 1): 0.5, (2, 2): -0.25}, f"{got}")
        p2 = Path(td) / "y_surface.csv"
        p2.write_text("x_node,y_node,eta\n1,1,inf\n", encoding="utf-8")
        try:
            surf3d.parse_surface_csv(p2)
            ok = False
        except ValueError:
            ok = True
        check("K6 全是 inf 时抛错而不是返回空表", ok)


def k7() -> None:
    """`.shear3d.txt` 消费侧：注册键 → 明细表 → 与闭式 φ 逐位对拍。

    锚点是**闭式**：``φ = 12·E·I/(G·As·L²)``，L 取单元长度、E 取
    ``effectiveModulus3D``（无徐变时就是 E）、As 取 κA。内核定义里
    PHIY 配 ASZ、PHIZ 配 ASY（交叉），所以两条都要单独对，不能只看正比。

    另锁两条易错语义：``shear3d=False`` 时内核写
    ``ERROR=shear3d_disabled``（**正常状态**，不是失败）；φ>1 不是错误。
    """
    print("\nK7 剪切参数明细：注册键 → 解析器 → 闭式 φ 对拍")
    import tempfile

    import shear3d_detail_3d as sh3
    import solver_3d

    # 与 CB3D32 同一套参数：2 m 悬臂 20 单元，矩形 0.3×0.6。
    LL, NN, BB, HH = 2.0, 20, 0.3, 0.6
    AA = BB * HH
    IYY = BB * HH ** 3 / 12.0
    IZZ = HH * BB ** 3 / 12.0
    EE = 3.0e10
    GG = EE / (2 * (1 + 0.2))
    KK = 5.0 / 6.0

    def cant(shear: bool) -> ModelSpec3D:
        nodes = [Node3D(id=i + 1, x=LL * i / NN, y=0.0, z=0.0)
                 for i in range(NN + 1)]
        elems = [Element3D(id=i + 1, etype=1, n1=i + 1, n2=i + 2)
                 for i in range(NN)]
        real = RealConst3D(id=1, A=AA, IY=IYY, IZ=IZZ, J=1e-5, G=GG,
                           WT=IYY / (HH / 2), WB=IYY / (HH / 2),
                           WY=IZZ / (BB / 2), WTORS=1e-4, KY=KK, KZ=KK)
        return ModelSpec3D(
            title="k7_shear", nodes=nodes, materials=[Material3D(id=1, E=EE)],
            reals=[real], etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
            elements=elems, boundaries=[Boundary3D(node=1, dofs=(1, 6))],
            loads=[NodalLoad3D(node=NN + 1, dof=3, value=-1000.0)],
            shear3d=shear)

    r = solver_3d.solve(cant(True), kind="shear3d_detail", out_dir=OUT).shear3d
    check("K7 注册键 shear3d_detail 可用且返回 ok",
          r.get("status") == "ok", str(r.get("status")))
    check("K7 明细覆盖全部 20 个 BEAM 单元", r.get("count") == NN,
          f"{r.get('count')}")
    row = (r.get("rows") or [{}])[0]
    le = LL / NN
    fy = sh3.phi_reference(EE, IYY, GG, KK * AA, le)
    fz = sh3.phi_reference(EE, IZZ, GG, KK * AA, le)
    check("K7 PHIY = 12·E·Iy/(G·AsZ·L²)（rel<1e-9，交叉到 ASZ）",
          rel(row.get("phiy", 0.0), fy) < 1e-9,
          f"{row.get('phiy'):.9f} vs {fy:.9f}")
    check("K7 PHIZ = 12·E·Iz/(G·AsY·L²)（rel<1e-9，交叉到 ASY）",
          rel(row.get("phiz", 0.0), fz) < 1e-9,
          f"{row.get('phiz'):.9f} vs {fz:.9f}")
    check("K7 KY=KZ=5/6 时 ASY=ASZ=κA（rel<1e-9）",
          rel(row.get("asy", 0.0), KK * AA) < 1e-9
          and rel(row.get("asz", 0.0), KK * AA) < 1e-9,
          f"ASY={row.get('asy'):.9f} ASZ={row.get('asz'):.9f}")
    check("K7 φ>1 如实标记 shear_dominated（深梁/短单元，不是错误）",
          r.get("shear_dominated") is True, f"max_phi={r.get('max_phi'):.6g}")

    # EB：内核照写文件，但内容是显式 disabled —— 正常状态，不是失败
    r0 = solver_3d.solve(cant(False), kind="shear3d_detail", out_dir=OUT).shear3d
    check("K7 shear3d=False → status=disabled（正常状态，不补零、不猜 κ）",
          r0.get("status") == "disabled" and r0.get("count") is None,
          f"{r0.get('status')} / raw_error={r0.get('raw_error')}")

    # 解析器边界：段缺失 / BASIS 不符 / NELEM 与行数不符 / 非正
    with tempfile.TemporaryDirectory() as td:
        d = Path(td)
        (d / "a.txt").write_text("NELEM=1\n1 ASY=1 ASZ=1 PHIY=1 PHIZ=1\n",
                                 encoding="utf-8")
        check("K7 缺 [SHEAR3D] 段 → no_section",
              sh3.parse_shear3d_txt((d / "a.txt").read_text("utf-8"))["status"]
              == "no_section")
        (d / "b.txt").write_text("[SHEAR3D]\nBASIS=other\nNELEM=0\n",
                                 encoding="utf-8")
        check("K7 BASIS 不符 → bad_basis（拒绝出表）",
              sh3.parse_shear3d_txt((d / "b.txt").read_text("utf-8"))["status"]
              == "bad_basis")
        (d / "c.txt").write_text(
            "[SHEAR3D]\nBASIS=timoshenko_fem_only\nNELEM=2\n"
            "1 ASY=1 ASZ=1 PHIY=1 PHIZ=1\n", encoding="utf-8")
        check("K7 NELEM 与数据行数不符 → nelem_mismatch",
              sh3.parse_shear3d_txt((d / "c.txt").read_text("utf-8"))["status"]
              == "nelem_mismatch")
        (d / "e.txt").write_text(
            "[SHEAR3D]\nBASIS=timoshenko_fem_only\nNELEM=1\n"
            "1 ASY=0 ASZ=1 PHIY=1 PHIZ=1\n", encoding="utf-8")
        check("K7 剪切面积为 0 → nonpositive（不当成「无剪切」放行）",
              sh3.parse_shear3d_txt((d / "e.txt").read_text("utf-8"))["status"]
              == "nonpositive")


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
        "  6. K5 的「逐位一致」是最硬的一条：纤维截面用 Gauss-Legendre 8×4 离散，",
        "     弹性段与 Kl12 的 EA/EIy/EIz 必须完全相同，否则这里立刻失败。",
        "  7. K5 实测出的一条**限制 + 一条陷阱**：3D 纤维截面没有钢筋纤维，",
        "     CONCRETE 一旦受拉开裂，切线刚度奇异：硬一点的截面报「矩阵分解失败」",
        "     退出，软一点的直接给溢出值（实测 dz≈2.8e147、du=inf）。",
        "     **陷阱**：这两种情况下 `_nlstage.txt` 里仍写 CONVERGED=1，",
        "     而残差 RESLAST=1.9e7 对 TOLF=1e-6 —— 别只看 converged 标志。",
        "     结论：3D 的 CONCRETE 只适用于受压为主或不开裂的截面，",
        "     受弯为主的素混凝土截面本程序不能算（不是配置问题）。",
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
    for fn in (k0, k1, k2, k3, k4, k5, k6, k7):
        try:
            fn()
        except Exception as exc:
            check(f"{fn.__name__} 整节异常", False, str(exc)[:160])
    write_report()
    return 0 if all(ok for _, ok, _ in PASS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
