# -*- coding: utf-8 -*-
"""verify_2d_contract_gaps.py —— 「内核支持、前处理原先没给参数」的契约验证。

背景：`fem_2d.cpp::readModel2D` 能解析 30+ 个段，但 `BridgeSpec.to_dat()` 只写
其中一部分，用户无法从 BridgeStudio 触达。本轮把缺口全部补成 opt-in 契约，
本脚本逐项给**闭式锚点或退化极限**，而不是"跑通了就算"。

分节：

  H0  零污染：三份代表性 `.dat` 的字节哈希与改动前完全一致（写死在本文件里）
  H0b 自由度写法：修「内核把 1-2-3 读成 1..2、静默丢转角」，对 PL³/192EI
  H1  剪切变形：*MP NU + *R K 打开 Timoshenko，对闭式 δ=PL³/48EI + PL/(4κGA)；
      并验证不给 K/NU 时逐位退回 Euler-Bernoulli
  H2  梯形荷载：*ELEMENT_LOAD q1≠q2，对反力 R_A=L(2q₁+q₂)/6、M_mid=L²(q₁+q₂)/16
  H3  冲击系数：*LANE_LOAD IMPACT= 显式覆盖，包络比恰为覆盖值之比
  H4  规范温度梯度：*TEMP_PROFILE 双折线，对 N=Eα∫T·b·dz、M=Eα∫T·b·y·dz
  H5  约束方程：*CE 使 u_B−u_A = constant（含 constant≠0）；*CE_PARAMETER 不改变等式
  H6  支架拆除：*STAGE_BOUNDARY/*STAGE_UNBOUNDARY，末阶段回到悬臂梁闭式 wL⁴/8EI
  H7  阶段卸荷：*STAGE_UNLOAD 撤掉荷载后位移回到 0
  H8  阶段徐变：*STAGE_CREEP（不写 TIME）位移放大恰为 1+χφ
  H9  阶段温度：*STAGE_TEMP_PROFILE 与顶层同梯度静态解一致（顶层梯度不进阶段）
  H10 非线性控制：*ANALYSIS TOL/MAXITER/STEPS/LINESEARCH/THROW 能写进 .dat 且跑通
  H11 徐变曲线：*CREEP_CURVE 插值（MODEL=CURVE）位移比 = 1+χφ(t)
  H12 二期恒载：*SELF_WEIGHT MASS 与等效 *ELEMENT_LOAD 同解
  H13 契约拦截：坏参数在 Python 侧中文拦下（不漏到内核）
  H14 反算/迭代：*CAMBER 命中目标、*STAGE_CONTROL+TARGET 解可先算（x=1.2）、
      *FEEDBACK 修正量公式自洽 + 灵敏度 = d₁
  H15 自定义影响线：*INFLUENCE 四类 kind 对经典影响线（反力 1-x/L、跨中挠度
      闭式、截面弯矩三角形），并锁住「加载点被约束则 η=0」这条内核语义
  H16 顶层徐变/收缩：*CREEP 使位移放大恰为 1+χφ（无施工阶段的一次性折减）、
      *SHRINKAGE 使自由端缩短 εcs·L

铁律：不改既有算例、不动 12 格冻结哈希、不宣称与任何商业软件等同。
"""
from __future__ import annotations

import hashlib
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from bridge_spec import (BridgeSpec, BoundaryDef, CamberDef,  # noqa: E402
                         ConstraintEquationDef, ElemDef, ElemLoadDef,
                         ElemTypeDef, FeedbackDef, Lane2D, MaterialDef,
                         NodeDef, NodalLoadDef, Prestress2D, PrestressLoss2D,
                         SelfWeightDef, Stage2D, StageBoundaryDef,
                         StageCreepDef, StageElemLoadDef, StageLoadDef,
                         StageShrinkageDef, StageUnloadDef, TempProfileDef,
                         build_beam_bridge)
from fem_eigen_export import FEM_EIGEN_DIR, parse_result  # noqa: E402

MIXED = Path(FEM_EIGEN_DIR) / "build" / "example_mixed.exe"
STAGE = Path(FEM_EIGEN_DIR) / "build" / "example_stage.exe"
INFL = Path(FEM_EIGEN_DIR) / "build" / "example_influence.exe"
OUT = ROOT / "out" / "contract2d"
OUT.mkdir(parents=True, exist_ok=True)
REPORT = ROOT / "cases" / "CONTRACT2D_report.txt"

PASS: list[tuple[str, bool, str]] = []

# 改动前的三份默认 .dat 字节哈希（本轮开工前实测，见 _snap_dat_hash.py）
H0_BASE = {
    "plain_beam": ("e84977d6972bf39b", 97),
    "two_span_lane": ("cf065ac011963903", 166),
    "three_span_full": ("79755c911ec90dde", 244),
}


def check(name: str, ok: bool, detail: str = "") -> None:
    PASS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


def rel(a: float, b: float) -> float:
    d = max(abs(a), abs(b))
    return abs(a - b) / d if d > 0 else 0.0


def sha(text: str) -> str:
    return hashlib.sha256(text.encode()).hexdigest()[:16]


# ---------------------------------------------------------------- 建模工具
def beam(n: int = 6, L: float = 6.0, *, E: float = 3.0e10, A: float = 0.16,
         I: float = 2.1333333333e-3, WT: float = 1.0666666667e-2,
         WB: float = 1.0666666667e-2, H: float | None = 0.4,
         dens: float = 0.0, nu: float = 0.0, K: float = 0.0,
         left: str = "1-2", right: str = "2",
         mid: str | None = None) -> BridgeSpec:
    """轴对齐水平梁：节点 1..n+1，单元 1..n，两端约束由参数给。"""
    nodes = [NodeDef(id=i + 1, x=L * i / n) for i in range(n + 1)]
    elems = [ElemDef(id=i + 1, type_id=1, n1=i + 1, n2=i + 2) for i in range(n)]
    et = ElemTypeDef(id=1, kind="BEAM", A=A, I=I, WT=WT, WB=WB, H=H, mat=1,
                     K=K)
    mat = MaterialDef(id=1, name="测试材料", E=E, alpx=1.0e-5, dens=dens, nu=nu)
    bnd = []
    if left:
        bnd.append(BoundaryDef(node=1, dofs=left))
    if right:
        bnd.append(BoundaryDef(node=n + 1, dofs=right))
    if mid:
        bnd.append(BoundaryDef(node=n // 2 + 1, dofs=mid))
    return BridgeSpec(title="contract2d", nodes=nodes, elements=elems,
                      elem_types=[et], materials=[mat], boundaries=bnd,
                      gravity=0.0)


def run_static(spec: BridgeSpec, tag: str, check_valid: bool = True) -> dict:
    if check_valid:
        errs = spec.validate_model()
        if errs:
            raise RuntimeError(f"{tag} 校验失败：{errs}")
    dat = OUT / f"{tag}.dat"
    dat.write_bytes(spec.to_dat().replace("\r\n", "\n").encode("utf-8"))
    p = subprocess.run([str(MIXED), dat.name], cwd=str(OUT),
                       capture_output=True, text=True, timeout=600)
    if p.returncode != 0:
        raise RuntimeError(f"{tag} 内核返回 {p.returncode}：\n"
                           f"{p.stdout[-800:]}\n{p.stderr[-800:]}")
    res = OUT / f"{tag}.result"
    if not res.is_file():
        raise RuntimeError(f"{tag} 未写出 .result：{p.stdout[-800:]}")
    return parse_result(res)


def run_stage(spec: BridgeSpec, tag: str) -> list[dict]:
    errs = spec.validate_model()
    if errs:
        raise RuntimeError(f"{tag} 校验失败：{errs}")
    dat = OUT / f"{tag}.dat"
    dat.write_bytes(spec.to_dat().replace("\r\n", "\n").encode("utf-8"))
    p = subprocess.run([str(STAGE), dat.name], cwd=str(OUT),
                       capture_output=True, text=True, timeout=600)
    if p.returncode != 0:
        raise RuntimeError(f"{tag} 内核返回 {p.returncode}：\n"
                           f"{p.stdout[-800:]}\n{p.stderr[-800:]}")
    txt = OUT / f"{tag}_stages.txt"
    if not txt.is_file():
        raise RuntimeError(f"{tag} 未写出 _stages.txt：{p.stdout[-800:]}")
    from solve_2d import _parse_stages
    return _parse_stages(txt.read_text(encoding="utf-8", errors="replace"))


def v_of(r: dict, node: int) -> float:
    return float(r["nodes"][node]["v"])


def react(r: dict, node: int, dof: int = 2) -> float:
    return float(r["reactions"][(node, dof)]["value"])


# ---------------------------------------------------------------- H0
def h0() -> None:
    print("\nH0 零污染：默认 .dat 逐字节与改动前一致")
    a = build_beam_bridge(span=30.0, n_spans=1, n_elem=30, shape="box",
                          h=1.6, b=6.0, tw=0.25, tf=0.2,
                          material="混凝土 C50", udl_kN=0.0, gravity=-9.81)
    b = build_beam_bridge(span=60.0, n_spans=2, n_elem=60, shape="box",
                          h=2.0, b=8.0, tw=0.30, tf=0.25,
                          material="混凝土 C50", udl_kN=40.0, gravity=-9.81)
    b.lanes = [Lane2D(nodes=[n.id for n in b.nodes if abs(n.y) < 1e-9])]
    c = build_beam_bridge(span=90.0, n_spans=3, n_elem=90, shape="box",
                          h=2.0, b=8.0, tw=0.30, tf=0.25,
                          material="混凝土 C50", udl_kN=0.0, gravity=-9.81)
    c.stages = [
        Stage2D(id=1, activate=[e.id for e in c.elements if e.id <= 30], time=10.0),
        Stage2D(id=2, activate=[e.id for e in c.elements if 31 <= e.id <= 60],
                loads=[StageLoadDef(node=1, dof=2, value=0.0)], time=20.0),
        Stage2D(id=3, activate=[e.id for e in c.elements if e.id >= 61], time=30.0),
    ]
    c.prestress_losses = {1: PrestressLoss2D(sigma_con=1.395e9, l=30.0,
                                             mu=0.25, k=0.0015, x=15.0,
                                             theta=0.2, delta_l=0.006)}
    c.prestresses = [Prestress2D(id=1, elems=[e.id for e in c.elements],
                                 P=3.0e6, F=1.2, E1=-0.8, E2=-0.8, loss_ref=1)]
    c.lanes = [Lane2D(nodes=[n.id for n in c.nodes if abs(n.y) < 1e-9])]
    c.nodal_loads = [NodalLoadDef(node=1, dof=2, value=-1.0e4)]
    for tag, spec in (("plain_beam", a), ("two_span_lane", b),
                      ("three_span_full", c)):
        text = spec.to_dat()
        want_h, want_n = H0_BASE[tag]
        check(f"H0 {tag} 字节哈希不变", sha(text) == want_h,
              f"{sha(text)} / {want_h}")
        check(f"H0 {tag} 行数不变", len(text.splitlines()) == want_n,
              f"{len(text.splitlines())} / {want_n}")
    # 新增的段名在默认模型里一个都不该出现
    banned = ("*SELF_WEIGHT", "*TEMP_PROFILE", "*CE", "*CAMBER", "*FEEDBACK",
              "*STAGE_BOUNDARY", "*STAGE_UNBOUNDARY", "*STAGE_UNLOAD",
              "*STAGE_CREEP", "*STAGE_SHRINKAGE", "*STAGE_TEMP_PROFILE",
              "*CREEP_CURVE", "*SHRINKAGE_CURVE", "*STAGE_TARGET",
              "*STAGE_CONTROL", "*STAGE_CONSTRAINT", "IMPACT=", "*INFLUENCE")
    text = a.to_dat() + b.to_dat() + c.to_dat()
    hit = [k for k in banned if k in text]
    check("H0 默认模型不出现任何新段/新键", not hit, f"命中 {hit}")
    # K=/NU= 只查 *R / *MP 段（*PRESTRESS_LOSS 的 K 是摩阻系数，不是剪切系数）
    for tag, spec in (("plain_beam", a), ("two_span_lane", b),
                      ("three_span_full", c)):
        section = ""
        bad = []
        for ln in spec.to_dat().splitlines():
            s = ln.strip()
            if s.startswith("*"):
                section = s.split()[0].upper()
                continue
            if section == "*R" and " K=" in (" " + s):
                bad.append(s)
            if section == "*MP" and " NU=" in (" " + s):
                bad.append(s)
        check(f"H0 {tag} 的 *R/*MP 不含 K=/NU=", not bad, f"{bad[:2]}")


# ---------------------------------------------------------------- H0b
def h0b() -> None:
    """自由度写法规范化：修「内核把 1-2-3 读成 1..2、静默丢转角」。"""
    print("\nH0b 自由度写法：1-2-3 必须等于 1-3（修静默丢转角）")
    from bridge_spec import _dof_ranges, _dof_set
    bad_map = {k: _dof_ranges(k) for k in
               ("1-2-3", "1-3", "1-2", "2", "1,3", "1-2-3,9")}
    ok_val = {"1-2-3": "1-3", "1-3": "1-3", "1-2": "1-2", "2": "2",
              "1,3": "1,3", "1-2-3,9": "1-3,9"}
    check("H0b _dof_ranges 展开与 _dof_set 口径一致",
          bad_map == ok_val, f"{bad_map}")

    L, n, P = 6.0, 6, 1.0e4
    E, A, I = 3.0e10, 0.16, 2.1333333333e-3
    s = beam(n=n, L=L, E=E, A=A, I=I, left="1-2-3", right="1-2-3")
    s.nodal_loads = [NodalLoadDef(node=n // 2 + 1, dof=2, value=-P)]
    text = s.to_dat().replace("\r\n", "\n")
    bnd: list[str] = []
    section = ""
    for ln in text.splitlines():
        t = ln.strip()
        if t.startswith("*"):
            section = t.split()[0].upper()
            continue
        if section == "*BOUNDARY" and t and not t.startswith("!"):
            bnd.append(t)
    check("H0b .dat 里写的是 1-3 而不是 1-2-3",
          len(bnd) == 2 and all(" 1-3 " in ln for ln in bnd)
          and "1-2-3" not in text, f"{bnd}")
    r = run_static(s, "h0b_fixed")
    # 两端固结 + 跨中集中力：δ=PL³/192EI、端部转角=0、R=P/2、M=PL/8
    d = P * L ** 3 / (192.0 * E * I)
    got = abs(v_of(r, n // 2 + 1))
    check("H0b 跨中挠度 = PL³/192EI（rel<1e-5）", rel(got, d) < 1e-5,
          f"FEM={got:.8e} 闭式={d:.8e}")
    th1 = abs(float(r["nodes"][1]["theta"]))
    check("H0b 固结端转角 ≈ 0（旧写法会得到 1.76e-4 rad）", th1 < 1e-9,
          f"θ1={th1:.3e}")
    r1 = react(r, 1, 2)
    r2 = react(r, n + 1, 2)
    check("H0b 两反力均分 P/2（rel<1e-6）",
          rel(r1, P / 2) < 1e-6 and rel(r2, P / 2) < 1e-6,
          f"R1={r1:.6f} R2={r2:.6f}")
    m1 = abs(react(r, 1, 3))
    check("H0b 固端弯矩 = PL/8（rel<1e-6）", rel(m1, P * L / 8.0) < 1e-6,
          f"M1={m1:.6f} 闭式={P * L / 8.0:.6f}")


# ---------------------------------------------------------------- H1
def h1() -> None:
    print("\nH1 剪切变形：NU + K 打开 Timoshenko（对闭式）")
    L, n = 4.0, 4
    E, A, I = 3.0e10, 0.16, 2.1333333333e-3
    nu, K, P = 0.2, 5.0 / 6.0, 1.0e5
    G = E / (2.0 * (1.0 + nu))

    s0 = beam(n=n, L=L, E=E, A=A, I=I, nu=0.0, K=0.0)
    s0.nodal_loads = [NodalLoadDef(node=n // 2 + 1, dof=2, value=-P)]
    r0 = run_static(s0, "h1_euler")
    d_euler = P * L ** 3 / (48.0 * E * I)
    check("H1 不给 KU/K 时 = Euler-Bernoulli 闭式（rel<1e-5，受 .result 打印位数限制）",
          rel(abs(v_of(r0, n // 2 + 1)), d_euler) < 1e-5,
          f"FEM={abs(v_of(r0, n // 2 + 1)):.6e} 闭式={d_euler:.6e}")

    s1 = beam(n=n, L=L, E=E, A=A, I=I, nu=nu, K=K)
    s1.nodal_loads = [NodalLoadDef(node=n // 2 + 1, dof=2, value=-P)]
    r1 = run_static(s1, "h1_timo")
    d_timo = d_euler + P * L / (4.0 * K * G * A)
    got = abs(v_of(r1, n // 2 + 1))
    check("H1 Timoshenko 跨中挠度 = PL³/48EI + PL/(4κGA)（rel<1e-5）",
          rel(got, d_timo) < 1e-5,
          f"FEM={got:.8e} 闭式={d_timo:.8e} rel={rel(got, d_timo):.2e}")
    # 剪切占比必须与解析一致，证明不是"整体放大"碰巧
    shear = d_timo - d_euler
    check("H1 剪切分量占比与解析一致（rel<1e-3）",
          rel((got - abs(v_of(r0, n // 2 + 1))), shear) < 1e-3,
          f"FEM={got - abs(v_of(r0, n // 2 + 1)):.4e} 解析={shear:.4e}")


# ---------------------------------------------------------------- H2
def h2() -> None:
    print("\nH2 梯形荷载：q1≠q2 的反力与弯矩（对闭式）")
    L, n = 6.0, 6
    q1, q2 = -10.0e3, -20.0e3
    s = beam(n=n, L=L, E=3.0e10, A=0.16, I=2.1333333333e-3)
    # 全跨梯形：逐单元给两端集度（内核 *ELEMENT_LOAD 是逐单元两值）
    s.elem_loads = [
        ElemLoadDef(e_from=i + 1,
                    q=q1 + (q2 - q1) * i / n,
                    q2=q1 + (q2 - q1) * (i + 1) / n)
        for i in range(n)]
    r = run_static(s, "h2_trap")
    w1, w2 = -q1, -q2          # 向下为正
    ra = L * (2 * w1 + w2) / 6.0
    rb = L * (w1 + 2 * w2) / 6.0
    check("H2 左反力 = L(2q₁+q₂)/6（rel<1e-6）",
          rel(react(r, 1), ra) < 1e-6,
          f"FEM={react(r, 1):.6f} 闭式={ra:.6f}")
    check("H2 右反力 = L(q₁+2q₂)/6（rel<1e-6）",
          rel(react(r, n + 1), rb) < 1e-6,
          f"FEM={react(r, n + 1):.6f} 闭式={rb:.6f}")
    m_mid = L ** 2 * (w1 + w2) / 16.0
    mmax = max(abs(float(v["M1"])) for v in r["elements"].values())
    mmax = max(mmax, max(abs(float(v["M2"])) for v in r["elements"].values()))
    check("H2 跨中弯矩 = L²(q₁+q₂)/16（rel<1e-6）",
          rel(mmax, m_mid) < 1e-6, f"FEM={mmax:.6f} 闭式={m_mid:.6f}")

    # 退化：q1=q2 时必须逐位等于旧的均布写法（同一段两种写法同解）
    s2 = beam(n=n, L=L, E=3.0e10, A=0.16, I=2.1333333333e-3)
    s2.elem_loads = [ElemLoadDef(e_from=1, e_to=n, q=-15.0e3)]
    r2 = run_static(s2, "h2_uniform")
    s3 = beam(n=n, L=L, E=3.0e10, A=0.16, I=2.1333333333e-3)
    s3.elem_loads = [ElemLoadDef(e_from=1, e_to=n, q=-15.0e3, q2=-15.0e3)]
    r3 = run_static(s3, "h2_uniform_q2")
    check("H2 q2=q 与不写 q2 同解（rel<1e-12）",
          rel(react(r2, 1), react(r3, 1)) < 1e-12,
          f"{react(r2, 1):.6f} / {react(r3, 1):.6f}")


# ---------------------------------------------------------------- H3
def h3() -> None:
    print("\nH3 冲击系数：IMPACT= 显式覆盖（包络比 = 覆盖值之比）")
    n, L = 20, 30.0
    eb = 3.45e10
    A = 4.9
    I = 3.2520833333
    WT = I / 1.0
    WB = I / 1.0

    def one(imp: float, tag: str) -> tuple[float, float]:
        s = beam(n=n, L=L, E=eb, A=A, I=I, WT=WT, WB=WB, H=2.0, dens=2500.0)
        s.lanes = [Lane2D(nodes=[i + 1 for i in range(n + 1)], impact=imp)]
        errs = s.validate_model()
        if errs:
            raise RuntimeError(errs)
        dat = OUT / f"{tag}.dat"
        dat.write_bytes(s.to_dat().replace("\r\n", "\n").encode("utf-8"))
        p = subprocess.run([str(INFL), dat.name], cwd=str(OUT),
                           capture_output=True, text=True, timeout=600)
        if p.returncode != 0:
            raise RuntimeError(f"{tag} 返回 {p.returncode}: {p.stdout[-500:]}")
        txt = OUT / f"{tag}_envelope_lane1.txt"
        if not txt.is_file():
            raise RuntimeError(f"{tag} 未写出包络：{p.stdout[-500:]}")
        fac, best = 0.0, 0.0
        for line in txt.read_text(encoding="utf-8", errors="replace").splitlines():
            if line.startswith("#") and "impact_factor=" in line:
                fac = float(line.split("impact_factor=")[1].split()[0])
                continue
            parts = line.split()
            # 行格式：label max min smax smin
            if len(parts) != 5 or not parts[0].startswith("E"):
                continue
            if "_M" not in parts[0]:
                continue
            try:
                best = max(best, abs(float(parts[1])), abs(float(parts[2])))
            except ValueError:
                continue
        return fac, best

    f0, m0 = one(1.0, "h3_imp1")
    f125, m125 = one(1.25, "h3_imp125")
    check("H3 自动冲击时表头 impact_factor = 1+μ（>1）", f0 > 1.0,
          f"auto={f0:.9f}")
    check("H3 IMPACT=1.25 时表头 impact_factor 恰为 1.25（rel<1e-12）",
          rel(f125, 1.25) < 1e-12, f"{f125:.9f}")
    check("H3 包络弯矩比 = 1.25/自动系数（rel<1e-9）",
          rel(m125, m0 * 1.25 / f0) < 1e-9,
          f"M(自动)={m0:.6e} M(1.25)={m125:.6e} 比={m125 / m0 if m0 else 0:.6f}")


# ---------------------------------------------------------------- H4
def h4() -> None:
    print("\nH4 规范温度梯度：TEMP_PROFILE 双折线（对 N/M 解析积分）")
    L, n = 6.0, 6
    E, alpha = 3.0e10, 1.0e-5
    A_sec, H = 0.2, 0.5
    I = 0.2 * H ** 3 / 12.0
    WT = WB = I / (H / 2)
    T1, T2, Ao, B = 25.0, 6.7, 0.1, 0.4
    b = A_sec / H
    i0 = (T1 + T2) / 2.0 * Ao
    i1 = T2 * (B - Ao) / 2.0
    n_int = b * (i0 + i1)
    z1 = T1 * Ao ** 2 / 2.0 + (T2 - T1) * Ao ** 2 / 3.0
    z2 = T2 / (B - Ao) * (B * (B ** 2 - Ao ** 2) / 2.0 - (B ** 3 - Ao ** 3) / 3.0)
    m_int = H / 2.0 * n_int - b * (z1 + z2)
    N_cl = E * alpha * n_int
    M_cl = E * alpha * m_int

    # (a) 两端固结：截面完全约束 → 轴力 N、弯矩 M 都出现，且沿程恒定
    sa = beam(n=n, L=L, E=E, A=A_sec, I=I, WT=WT, WB=WB, H=H,
              left="1-3", right="1-3")
    sa.temp_profiles = [TempProfileDef(elements="ALL", T1=T1, T2=T2,
                                       A=Ao, B=B, H=H)]
    ra = run_static(sa, "h4_ff")
    ma = [abs(float(v["M1"])) for v in ra["elements"].values()]
    na = [abs(float(v["N1"])) for v in ra["elements"].values()]
    check("H4 两端固结弯矩 = Eα∫T·b·y·dz（rel<1e-5）",
          rel(ma[0], M_cl) < 1e-5, f"FEM={ma[0]:.6e} 解析={M_cl:.6e}")
    check("H4 两端固结弯矩沿程恒定", max(ma) - min(ma) < 1e-5 * max(ma),
          f"极差={max(ma) - min(ma):.3e}")
    check("H4 两端固结轴力 = Eα∫T·b·dz（rel<1e-5）",
          rel(na[0], N_cl) < 1e-5, f"FEM={na[0]:.6e} 解析={N_cl:.6e}")

    # (b) 固结-铰：经典结果 —— 固端弯矩 = 1.5·M_th，铰端为 0
    sb = beam(n=n, L=L, E=E, A=A_sec, I=I, WT=WT, WB=WB, H=H,
              left="1-3", right="2")
    sb.temp_profiles = [TempProfileDef(elements="ALL", T1=T1, T2=T2,
                                       A=Ao, B=B, H=H)]
    rb = run_static(sb, "h4_fp")
    m_fix = abs(float(rb["elements"][1]["M1"]))
    m_pin = abs(float(rb["elements"][n]["M2"]))
    check("H4 固结-铰的固端弯矩 = 1.5·M_th（rel<1e-5）",
          rel(m_fix, 1.5 * M_cl) < 1e-5,
          f"FEM={m_fix:.6e} 1.5M_th={1.5 * M_cl:.6e}")
    check("H4 固结-铰的铰端弯矩 = 0", m_pin < 1e-4,
          f"|M_pin|={m_pin:.3e}")

    # (c) 简支：静定 → 弯矩合力为 0（温度自平衡），但曲率存在，
    #     跨中挠度 = κL²/8，κ = M_th/(EI) —— 这是独立的几何锚点。
    sc = beam(n=n, L=L, E=E, A=A_sec, I=I, WT=WT, WB=WB, H=H,
              left="1-2", right="2")
    sc.temp_profiles = [TempProfileDef(elements="ALL", T1=T1, T2=T2,
                                       A=Ao, B=B, H=H)]
    rc = run_static(sc, "h4_pp")
    m_pp = max(abs(float(v["M1"])) for v in rc["elements"].values())
    check("H4 简支梁温度弯矩合力为 0（自平衡）", m_pp < 1e-4,
          f"|M|={m_pp:.3e}")
    kappa = M_cl / (E * I)
    d_cl = kappa * L ** 2 / 8.0
    check("H4 简支梁跨中挠度 = κL²/8，κ=M_th/EI（rel<1e-5）",
          rel(abs(v_of(rc, n // 2 + 1)), d_cl) < 1e-5,
          f"FEM={abs(v_of(rc, n // 2 + 1)):.6e} 解析={d_cl:.6e}")

    # (d) 轴力：两端轴向都约束 → N = Eα∫T·b·dz
    sd = beam(n=n, L=L, E=E, A=A_sec, I=I, WT=WT, WB=WB, H=H,
              left="1-2", right="1-2")
    sd.temp_profiles = [TempProfileDef(elements="ALL", T1=T1, T2=T2,
                                       A=Ao, B=B, H=H)]
    rd = run_static(sd, "h4_aa")
    n_fem = max(abs(float(v["N1"])) for v in rd["elements"].values())
    check("H4 两端轴向约束时轴力 = Eα∫T·b·dz（rel<1e-5）",
          rel(n_fem, N_cl) < 1e-5, f"FEM={n_fem:.6e} 解析={N_cl:.6e}")


# ---------------------------------------------------------------- H5
def h5() -> None:
    print("\nH5 约束方程：*CE 使 u_B − u_A = constant")
    n, L = 2, 6.0
    E, A_sec, I = 3.0e10, 0.04, 1.3333333e-4
    WT = WB = I / 0.2

    def one(const: float, tag: str) -> tuple[float, float]:
        s = beam(n=n, L=L, E=E, A=A_sec, I=I, WT=WT, WB=WB, H=0.4,
                 left="1-2", right="2")
        s.ces = [ConstraintEquationDef(id=1, constant=const,
                                       terms=[(2, 1, 1.0), (1, 1, -1.0)])]
        s.nodal_loads = [NodalLoadDef(node=2, dof=1, value=1.0e4)]
        r = run_static(s, tag)
        return (float(r["nodes"][1]["u"]), float(r["nodes"][2]["u"]))

    # 参照：没有 *CE 时节点 2 的轴向位移（罚函数误差按这个尺度衡量）
    s_free = beam(n=n, L=L, E=E, A=A_sec, I=I, WT=WT, WB=WB, H=0.4,
                  left="1-2", right="2")
    s_free.nodal_loads = [NodalLoadDef(node=2, dof=1, value=1.0e4)]
    u_free = float(run_static(s_free, "h5_free")["nodes"][2]["u"])

    ua, ub = one(0.0, "h5_ce0")
    check("H5 u_B − u_A = 0（罚函数误差 <1e-3·自由位移）",
          abs(ub - ua) < 1e-3 * abs(u_free),
          f"uA={ua:.6e} uB={ub:.6e} 差={ub - ua:.3e} 自由={u_free:.3e}")
    ua2, ub2 = one(1.0e-3, "h5_ce1")
    check("H5 u_B − u_A = 1 mm（rel<1e-3，罚函数固有误差）",
          rel(ub2 - ua2, 1.0e-3) < 1e-3,
          f"差={ub2 - ua2:.6e} 误差={rel(ub2 - ua2, 1.0e-3):.2e}")

    # 加大罚系数必须让约束误差单调变小 —— 这是 *CE_PARAMETER 生效的直接证据
    s = beam(n=n, L=L, E=E, A=A_sec, I=I, WT=WT, WB=WB, H=0.4,
             left="1-2", right="2")
    s.ce_penalty = 1.0e15
    s.ces = [ConstraintEquationDef(id=1, constant=1.0e-3,
                                   terms=[(2, 1, 1.0), (1, 1, -1.0)])]
    s.nodal_loads = [NodalLoadDef(node=2, dof=1, value=1.0e4)]
    r = run_static(s, "h5_ce_big")
    err_big = rel(float(r["nodes"][2]["u"]) - float(r["nodes"][1]["u"]), 1e-3)
    check("H5 罚系数 1e15 时误差显著小于默认（至少小 50 倍）",
          err_big < rel(ub2 - ua2, 1.0e-3) / 50.0,
          f"err(默认)={rel(ub2 - ua2, 1.0e-3):.2e} err(1e15)={err_big:.2e}")

    # 罚系数显式给时等式仍成立（罚函数只影响收敛速度不影响约束）
    s = beam(n=n, L=L, E=E, A=A_sec, I=I, WT=WT, WB=WB, H=0.4)
    s.ce_penalty = 1.0e14
    s.ces = [ConstraintEquationDef(id=1, constant=0.0,
                                   terms=[(2, 1, 1.0), (1, 1, -1.0)])]
    s.nodal_loads = [NodalLoadDef(node=2, dof=1, value=1.0e4)]
    r = run_static(s, "h5_ce_pen")
    check("H5 显式 PENALTY 下等式仍成立（rel<1e-6）",
          abs(float(r["nodes"][2]["u"]) - float(r["nodes"][1]["u"])) < 1e-9,
          f"差={float(r['nodes'][2]['u']) - float(r['nodes'][1]['u']):.3e}")


# ---------------------------------------------------------------- H6
def h6() -> None:
    print("\nH6 支架拆除：STAGE_BOUNDARY → STAGE_UNBOUNDARY（对悬臂闭式）")
    L, n = 6.0, 6
    E, A_sec, I = 3.0e10, 0.04, 1.3333333e-4
    WT = WB = I / 0.2
    w = 5.0e3
    # 临时支墩写在**基础边界**里（*BOUNDARY 是每个阶段的起点），
    # 落架阶段用 *STAGE_UNBOUNDARY 把它摘掉。
    # 注意：*STAGE_BOUNDARY 加的是**本阶段局部**约束，不进入后续阶段
    #（内核每阶段从 m.constraints 重新开始），这条语义在报告里写明。
    s = beam(n=n, L=L, E=E, A=A_sec, I=I, WT=WT, WB=WB, H=0.4,
             left="1-3", right="2")
    s.stages = [
        Stage2D(id=1, activate=list(range(1, n + 1)),
                elem_loads=[StageElemLoadDef(elems=list(range(1, n + 1)),
                                             q1=-w, q2=-w)]),
        Stage2D(id=2,
                removed_boundaries=[StageBoundaryDef(node=n + 1, dofs="2")]),
    ]
    st = run_stage(s, "h6_prop")
    v1 = float(st[0]["disp"][n + 1]["v"])
    v2 = float(st[1]["disp"][n + 1]["v"])
    check("H6 阶段1 有临时支墩：端部竖向位移≈0", abs(v1) < 1e-12,
          f"v1={v1:.3e}")
    d = w * L ** 4 / (8.0 * E * I)
    check("H6 阶段2 落架后 = 悬臂 wL⁴/8EI（rel<1e-5）",
          rel(abs(v2), d) < 1e-5, f"FEM={abs(v2):.6e} 闭式={d:.6e}")

    # 对照组：同模型但不解除支墩 → 端部仍为 0
    s2 = beam(n=n, L=L, E=E, A=A_sec, I=I, WT=WT, WB=WB, H=0.4,
              left="1-3", right="2")
    s2.stages = [
        Stage2D(id=1, activate=list(range(1, n + 1)),
                elem_loads=[StageElemLoadDef(elems=list(range(1, n + 1)),
                                             q1=-w, q2=-w)]),
        Stage2D(id=2),
    ]
    st2 = run_stage(s2, "h6_keep")
    check("H6 不解除支墩时端部仍为 0（差异确实来自 UNBOUNDARY）",
          abs(float(st2[1]["disp"][n + 1]["v"])) < 1e-12,
          f"v2={float(st2[1]['disp'][n + 1]['v']):.3e}")

    # *STAGE_BOUNDARY 的阶段局部性：阶段1 加、阶段2 不再给 → 阶段2 无该约束
    s3 = beam(n=n, L=L, E=E, A=A_sec, I=I, WT=WT, WB=WB, H=0.4,
              left="1-3", right="")
    s3.stages = [
        Stage2D(id=1, activate=list(range(1, n + 1)),
                elem_loads=[StageElemLoadDef(elems=list(range(1, n + 1)),
                                             q1=-w, q2=-w)],
                added_boundaries=[StageBoundaryDef(node=n + 1, dofs="2")]),
        Stage2D(id=2),
    ]
    st3 = run_stage(s3, "h6_local")
    check("H6 *STAGE_BOUNDARY 只作用于本阶段（阶段2 自动消失）",
          abs(float(st3[0]["disp"][n + 1]["v"])) < 1e-12
          and abs(float(st3[1]["disp"][n + 1]["v"])) > 1e-3,
          f"v1={float(st3[0]['disp'][n + 1]['v']):.2e} "
          f"v2={float(st3[1]['disp'][n + 1]['v']):.2e}")


# ---------------------------------------------------------------- H7
def h7() -> None:
    print("\nH7 阶段卸荷：STAGE_UNLOAD 撤掉累计荷载后位移回零")
    n, L = 4, 4.0
    s = beam(n=n, L=L, E=3.0e10, A=0.04, I=1.3333333e-4,
             WT=1.3333333e-4 / 0.2, WB=1.3333333e-4 / 0.2, H=0.4)
    s.stages = [
        Stage2D(id=1, activate=list(range(1, n + 1)),
                loads=[StageLoadDef(node=n // 2 + 1, dof=2, value=-1.0e4)]),
        Stage2D(id=2,
                unloads=[StageUnloadDef(node=n // 2 + 1, dofs="2")]),
    ]
    st = run_stage(s, "h7_unload")
    v1 = float(st[0]["disp"][n // 2 + 1]["v"])
    v2 = float(st[1]["disp"][n // 2 + 1]["v"])
    check("H7 阶段1 加载位移非零", abs(v1) > 1e-6, f"v1={v1:.3e}")
    check("H7 阶段2 卸荷后位移回零", abs(v2) < 1e-12, f"v2={v2:.3e}")

    # 按单元卸荷：单元分布荷载也能撤掉
    s2 = beam(n=n, L=L, E=3.0e10, A=0.04, I=1.3333333e-4,
              WT=1.3333333e-4 / 0.2, WB=1.3333333e-4 / 0.2, H=0.4)
    s2.stages = [
        Stage2D(id=1, activate=list(range(1, n + 1)),
                elem_loads=[StageElemLoadDef(elems=[1, 2], q1=-5e3, q2=-5e3)]),
        Stage2D(id=2, unloads=[StageUnloadDef(elems=[1, 2])]),
    ]
    st2 = run_stage(s2, "h7_unload_elem")
    check("H7 按单元卸荷后位移回零",
          abs(float(st2[1]["disp"][n // 2 + 1]["v"])) < 1e-12,
          f"v2={float(st2[1]['disp'][n // 2 + 1]['v']):.3e}")


# ---------------------------------------------------------------- H8
def h8() -> None:
    print("\nH8 阶段徐变：STAGE_CREEP 位移放大 = 1+χφ（不写 TIME）")
    n, L = 4, 4.0
    P = 1.0e4
    phi, chi = 2.0, 0.8

    s0 = beam(n=n, L=L, E=3.0e10, A=0.04, I=1.3333333e-4,
              WT=1.3333333e-4 / 0.2, WB=1.3333333e-4 / 0.2, H=0.4,
              left="1-3", right="")
    s0.nodal_loads = [NodalLoadDef(node=n + 1, dof=2, value=-P)]
    r0 = run_static(s0, "h8_elastic")
    d0 = abs(v_of(r0, n + 1))
    check("H8 弹性参照位移非零", d0 > 1e-9, f"d0={d0:.6e}")

    s1 = beam(n=n, L=L, E=3.0e10, A=0.04, I=1.3333333e-4,
              WT=1.3333333e-4 / 0.2, WB=1.3333333e-4 / 0.2, H=0.4,
              left="1-3", right="")
    s1.stages = [Stage2D(id=1, activate=list(range(1, n + 1)),
                         loads=[StageLoadDef(node=n + 1, dof=2, value=-P)],
                         creep_specs=[StageCreepDef(phi=phi, chi=chi)])]
    st = run_stage(s1, "h8_creep")
    d1 = abs(float(st[0]["disp"][n + 1]["v"]))
    check("H8 位移比 = 1+χφ = 2.6（rel<1e-7）",
          rel(d1 / d0, 1.0 + chi * phi) < 1e-7,
          f"比={d1 / d0:.9f} 闭式={1.0 + chi * phi:.9f}")

    # 收缩：轴力自由梁的轴向缩短 εcs·L（一端固定、一端自由）
    s2 = beam(n=n, L=L, E=3.0e10, A=0.04, I=1.3333333e-4,
              WT=1.3333333e-4 / 0.2, WB=1.3333333e-4 / 0.2, H=0.4)
    s2.stages = [Stage2D(id=1, activate=list(range(1, n + 1)),
                         shrinkage_specs=[StageShrinkageDef(ecs=2.0e-4)])]
    st2 = run_stage(s2, "h8_shrink")
    u2 = float(st2[0]["disp"][n + 1]["u"])
    check("H8 阶段收缩使自由端缩短 εcs·L（rel<1e-9）",
          rel(abs(u2), 2.0e-4 * L) < 1e-9,
          f"FEM={abs(u2):.6e} 解析={2.0e-4 * L:.6e}")


# ---------------------------------------------------------------- H9
def h9() -> None:
    print("\nH9 阶段温度：STAGE_TEMP_PROFILE 生效、顶层梯度不进阶段")
    n, L = 4, 4.0
    E, alpha, A_sec, H = 3.0e10, 1.0e-5, 0.08, 0.4
    I = 0.2 * H ** 3 / 12.0
    WT = WB = I / 0.2
    tp = TempProfileDef(elements="ALL", T1=20.0, T2=5.0, A=0.1, B=0.3, H=H)

    s = beam(n=n, L=L, E=E, A=A_sec, I=I, WT=WT, WB=WB, H=H)
    s.temp_profiles = [tp]
    r = run_static(s, "h9_top")
    v_top = v_of(r, n // 2 + 1)

    s2 = beam(n=n, L=L, E=E, A=A_sec, I=I, WT=WT, WB=WB, H=H)
    s2.temp_profiles = [tp]        # 顶层也写：阶段里必须被忽略
    s2.stages = [Stage2D(id=1, activate=[1, 2, 3, 4], temp_profiles=[tp])]
    st = run_stage(s2, "h9_stage")
    v_st = float(st[0]["disp"][n // 2 + 1]["v"])
    check("H9 阶段温度与顶层同梯度静态解一致（rel<1e-7）",
          rel(v_st, v_top) < 1e-7, f"阶段={v_st:.9e} 顶层={v_top:.9e}")

    s3 = beam(n=n, L=L, E=E, A=A_sec, I=I, WT=WT, WB=WB, H=H)
    s3.temp_profiles = [tp]        # 阶段里不给梯度 → 温度不参与
    s3.stages = [Stage2D(id=1, activate=[1, 2, 3, 4])]
    st3 = run_stage(s3, "h9_nostage")
    check("H9 阶段不给梯度时温度被忽略（位移≈0）",
          abs(float(st3[0]["disp"][n // 2 + 1]["v"])) < 1e-12,
          f"v={float(st3[0]['disp'][n // 2 + 1]['v']):.3e}")


# ---------------------------------------------------------------- H10
def h10() -> None:
    print("\nH10 非线性控制参数：写进 .dat 且能跑通")
    n, L = 6, 6.0
    s = beam(n=n, L=L, E=2.06e11, A=0.01, I=8.0e-5,
             WT=8.0e-5 / 0.1, WB=8.0e-5 / 0.1, H=0.2, dens=7850.0)
    s.analysis = "NONLINEAR"
    s.nonlinear_tol = 1e-8
    s.nonlinear_max_iter = 30
    s.nonlinear_load_steps = 4
    s.nonlinear_line_search = True
    s.nonlinear_throw = True
    s.nodal_loads = [NodalLoadDef(node=n // 2 + 1, dof=2, value=-1.0e3)]
    text = s.to_dat()
    ok = ("*ANALYSIS TYPE=NONLINEAR TOL=1e-08 MAXITER=30 STEPS=4" in text)
    check("H10 .dat 带上 TOL/MAXITER/STEPS", ok,
          [ln for ln in text.splitlines() if ln.startswith("*ANALYSIS")][0])
    r = run_static(s, "h10_nl")
    check("H10 带控制参数的非线性求解跑通", bool(r["nodes"]),
          f"节点 {len(r['nodes'])}")

    # THROW 的真实差别：TOL 设成不可达时，ON 必须报错退出、OFF 必须给部分结果。
    def nl_run(throw: bool, tag: str) -> int:
        s2 = beam(n=n, L=L, E=2.06e11, A=0.01, I=8.0e-5,
                  WT=8.0e-5 / 0.1, WB=8.0e-5 / 0.1, H=0.2, dens=7850.0)
        s2.analysis = "NONLINEAR"
        s2.nonlinear_tol = 1e-30
        s2.nonlinear_max_iter = 2
        s2.nonlinear_throw = throw
        s2.nodal_loads = [NodalLoadDef(node=n // 2 + 1, dof=2, value=-1.0e3)]
        dat = OUT / f"{tag}.dat"
        dat.write_bytes(s2.to_dat().replace("\r\n", "\n").encode("utf-8"))
        return subprocess.run([str(MIXED), dat.name], cwd=str(OUT),
                              capture_output=True, text=True, timeout=600
                              ).returncode

    rc_on = nl_run(True, "h10_throw_on")
    rc_off = nl_run(False, "h10_throw_off")
    check("H10 THROW=ON 不收敛时内核报错退出（rc≠0）", rc_on != 0, f"rc={rc_on}")
    check("H10 THROW=OFF 不收敛时内核正常返回（rc=0）", rc_off == 0,
          f"rc={rc_off}")
    check("H10 THROW=OFF 写出部分结果 .result",
          (OUT / "h10_throw_off.result").is_file())


# ---------------------------------------------------------------- H11
def h11() -> None:
    print("\nH11 徐变曲线：CREEP_CURVE 插值 + TIME 龄期")
    n, L, P = 4, 4.0, 1.0e4
    s0 = beam(n=n, L=L, E=3.0e10, A=0.04, I=1.3333333e-4,
              WT=1.3333333e-4 / 0.2, WB=1.3333333e-4 / 0.2, H=0.4,
              left="1-3", right="")
    s0.nodal_loads = [NodalLoadDef(node=n + 1, dof=2, value=-P)]
    d0 = abs(v_of(run_static(s0, "h11_elastic"), n + 1))
    check("H11 弹性参照位移非零", d0 > 1e-9, f"d0={d0:.6e}")

    s1 = beam(n=n, L=L, E=3.0e10, A=0.04, I=1.3333333e-4,
              WT=1.3333333e-4 / 0.2, WB=1.3333333e-4 / 0.2, H=0.4,
              left="1-3", right="")
    s1.creep_curve = [(0.0, 0.0), (100.0, 2.0)]
    s1.creep_t0 = 0.0
    s1.stages = [Stage2D(id=1, activate=list(range(1, n + 1)), time=50.0,
                         loads=[StageLoadDef(node=n + 1, dof=2, value=-P)])]
    st = run_stage(s1, "h11_curve")
    d1 = abs(float(st[0]["disp"][n + 1]["v"]))
    # φ(50) = 1.0（线性内插）；χ=0.8 → 1+0.8 = 1.8
    check("H11 曲线插值 φ(50)=1.0 → 位移比 1.8（rel<1e-7）",
          rel(d1 / d0, 1.8) < 1e-7, f"比={d1 / d0:.9f}")


# ---------------------------------------------------------------- H12
def h12() -> None:
    print("\nH12 二期恒载：SELF_WEIGHT MASS 与等效 ELEMENT_LOAD 同解")
    n, L, m_lin = 4, 4.0, 2000.0
    s1 = beam(n=n, L=L, E=3.0e10, A=0.04, I=1.3333333e-4,
              WT=1.3333333e-4 / 0.2, WB=1.3333333e-4 / 0.2, H=0.4)
    s1.gravity = -9.81
    s1.self_weights = [SelfWeightDef(elem=None, rule="MASS", value=m_lin)]
    r1 = run_static(s1, "h12_sw")

    s2 = beam(n=n, L=L, E=3.0e10, A=0.04, I=1.3333333e-4,
              WT=1.3333333e-4 / 0.2, WB=1.3333333e-4 / 0.2, H=0.4)
    s2.elem_loads = [ElemLoadDef(e_from=1, e_to=n, q=-m_lin * 9.81)]
    r2 = run_static(s2, "h12_udl")
    check("H12 两种写法跨中挠度一致（rel<1e-12）",
          rel(abs(v_of(r1, n // 2 + 1)), abs(v_of(r2, n // 2 + 1))) < 1e-12,
          f"{abs(v_of(r1, n // 2 + 1)):.6e} / {abs(v_of(r2, n // 2 + 1)):.6e}")

    # RHO 规则：value 是体积密度，w = value·g·A
    s3 = beam(n=n, L=L, E=3.0e10, A=0.04, I=1.3333333e-4,
              WT=1.3333333e-4 / 0.2, WB=1.3333333e-4 / 0.2, H=0.4)
    s3.gravity = -9.81
    s3.self_weights = [SelfWeightDef(elem=2, rule="RHO", value=2500.0)]
    r3 = run_static(s3, "h12_rho")
    s4 = beam(n=n, L=L, E=3.0e10, A=0.04, I=1.3333333e-4,
              WT=1.3333333e-4 / 0.2, WB=1.3333333e-4 / 0.2, H=0.4)
    s4.elem_loads = [ElemLoadDef(e_from=2, e_to=2, q=-2500.0 * 9.81 * 0.04)]
    r4 = run_static(s4, "h12_rho_udl")
    check("H12 RHO 规则 = 单单元 w=ρgA（rel<1e-12）",
          rel(abs(v_of(r3, 3)), abs(v_of(r4, 3))) < 1e-12,
          f"{abs(v_of(r3, 3)):.6e} / {abs(v_of(r4, 3)):.6e}")


# ---------------------------------------------------------------- H13
def h13() -> None:
    print("\nH13 契约拦截：坏参数在 Python 侧中文拦下")
    def has(spec: BridgeSpec, key: str) -> bool:
        try:
            return any(key in e for e in spec.validate_model())
        except Exception as exc:  # pydantic 层校验也要算拦下
            return key in str(exc)

    base = beam(n=2, L=4.0)
    # NU 单给
    s = beam(n=2, L=4.0, nu=0.2, K=0.0)
    check("H13 只给 NU 不给 K 被拦", has(s, "剪切变形需要同时给"),
          str(s.validate_model())[:80])
    # 阶段 id 跳号
    s = beam(n=2, L=4.0)
    s.stages = [Stage2D(id=1), Stage2D(id=3)]
    check("H13 阶段 id 跳号被拦", has(s, "必须按 1,2,…,N 顺序"),
          str(s.validate_model())[:80])
    # TIME 与 STAGE_CREEP 同给
    s = beam(n=2, L=4.0)
    s.stages = [Stage2D(id=1, time=10.0,
                        creep_specs=[StageCreepDef(phi=1.0)])]
    check("H13 TIME 与 STAGE_CREEP 同给被拦",
          has(s, "同时给了 TIME 和 *STAGE_CREEP"), str(s.validate_model())[:80])
    # 温度梯度 B<A
    s = beam(n=2, L=4.0)
    s.temp_profiles = [TempProfileDef(elements="ALL", T1=10, A=0.3, B=0.1)]
    check("H13 TEMP_PROFILE B<A 被拦", has(s, "不能小于 A"),
          str(s.validate_model())[:80])
    # 车道 IMPACT<=0
    s = beam(n=2, L=4.0)
    s.lanes = [Lane2D(nodes=[1, 2, 3], impact=0.0)]
    check("H13 LANE IMPACT<=0 被拦", has(s, "IMPACT=0 必须大于 0"),
          str(s.validate_model())[:80])
    # LINEAR 下写非线性控制
    s = beam(n=2, L=4.0)
    s.nonlinear_load_steps = 4
    check("H13 LINEAR 下给 STEPS 被拦", has(s, "只在 analysis=NONLINEAR"),
          str(s.validate_model())[:80])
    # CE dof 越界（pydantic）
    try:
        ConstraintEquationDef(id=1, terms=[(1, 4, 1.0)])
        ok = False
    except Exception:
        ok = True
    check("H13 CE dof 越界在 pydantic 层拦下", ok)
    # CAMBER 转角
    s = beam(n=2, L=4.0)
    s.cambers = [CamberDef(node=2, dof=3)]
    check("H13 CAMBER dof=3 被拦", has(s, "只支持 1/2"),
          str(s.validate_model())[:80])
    # 反馈缺控制变量
    s = beam(n=2, L=4.0)
    s.feedbacks = [FeedbackDef(node=2, dof=2, measured=-1e-3)]
    check("H13 FEEDBACK 缺 STAGE_CONTROL 被拦", has(s, "需要配 *STAGE_CONTROL"),
          str(s.validate_model())[:80])


# ---------------------------------------------------------------- H14
def h14() -> None:
    """三条「反算/迭代」段能端到端跑通：*CAMBER / *STAGE_CONTROL+TARGET / *FEEDBACK。

    这三条是**闭式解不存在**的段（解由迭代求得），锚点取三种形式：
      - CAMBER：命中目标（成桥总位移 = target，残差 < 1e-9）+ 预拱度非零且符号相反；
      - STAGE_CONTROL/TARGET：先独立跑一次 x=1.0 得 d₁，把目标设成 1.2·d₁，
        EQUIV 通道路径下 d(x)=x·d₁，故解必然是 x=1.2（**跑前可算，不是拟合**）；
      - FEEDBACK：修正量 = (实测 − 当前)/灵敏度，且灵敏度应等于 d₁（线性同源）。
    """
    print("\nH14 反算/迭代三段：CAMBER / STAGE_CONTROL+TARGET / FEEDBACK")
    from bridge_spec import (StageControlDef, StagePrestressDef,
                             StageTargetDef)
    from solve_2d import solve_2d

    n, P0 = 6, 8.0e5

    def base(tag: str, *, load: bool = True) -> BridgeSpec:
        s = beam(n=n, L=6.0, left="1-3", right="")
        s.title = tag
        if load:
            s.nodal_loads = [NodalLoadDef(node=n + 1, dof=2, value=-1.0e4)]
        s.stages = [Stage2D(id=1, activate=list(range(1, n + 1)),
                            prestresses=[StagePrestressDef(
                                elems=list(range(1, n + 1)), P=P0, F=0.0,
                                E1=-0.15, E2=-0.15, loss=0.8)])]
        return s

    def tip(r) -> float:
        return float(r.final_disp[(n + 1, 2)])

    # --- 1) CAMBER
    s = base("h14_camber")
    s.cambers = [CamberDef(node=n + 1, dof=2, target=0.0)]
    r = solve_2d(s, out_dir=OUT, camber_iterate=True)
    cam = r.camber.get("nodes") or {}
    ok_cam = (r.camber.get("status") == "ok" and (n + 1) in cam)
    check("H14 CAMBER 产出机读文件并解析成功", ok_cam, str(r.camber)[:90])
    if ok_cam:
        got = cam[n + 1]
        check("H14 CAMBER 命中目标：成桥总位移 ≈ 0（<1e-9 m）",
              abs(got["final_displacement"]) < 1e-9,
              f"final={got['final_displacement']:.3e}")
        check("H14 CAMBER 预拱度非零且与位移反向（-0.02 量级）",
              -0.1 < got["camber"] < -1e-3, f"camber={got['camber']:.6f} m")
        check("H14 CAMBER 迭代次数 ≥1", r.camber.get("iterations", 0) >= 1,
              f"iter={r.camber.get('iterations')}")

    # --- 2) STAGE_CONTROL + STAGE_TARGET（解可先算：x=1.2）
    r1 = solve_2d(base("h14_ref", load=False), out_dir=OUT)
    d1 = tip(r1)
    check("H14 参考解端部位移非零（用于构造目标）", abs(d1) > 1e-4,
          f"d1={d1:.6e}")
    s = base("h14_iter", load=False)
    s.stage_targets = [StageTargetDef(kind="DISP", node=n + 1, dof=2,
                                      value=1.2 * d1)]
    s.stage_controls = [StageControlDef(stage=1, prestress_index=1,
                                        lower=0.6, upper=1.6)]
    r = solve_2d(s, out_dir=OUT, stage_iterate=True)
    sc = (r.stage_iterate.get("scales") or {})
    check("H14 STAGE_CONTROL 迭代收敛到先算的 x=1.2（rel<1e-5）",
          bool(sc) and rel(list(sc.values())[0], 1.2) < 1e-5, f"scales={sc}")
    tv = (r.stage_iterate.get("targets") or {})
    check("H14 STAGE_TARGET 终值命中 1.2·d₁（rel<1e-5，受 x 收敛精度限制）",
          bool(tv) and rel(list(tv.values())[0], 1.2 * d1) < 1e-5, f"{tv}")

    # --- 3) FEEDBACK（修正量公式自洽 + 灵敏度 = d₁）
    s = base("h14_fb")
    measured = -3.0e-3
    s.feedbacks = [FeedbackDef(node=n + 1, dof=2, measured=measured)]
    s.stage_controls = [StageControlDef(stage=1, prestress_index=1)]
    r = solve_2d(s, out_dir=OUT, feedback=True)
    fb = r.feedback
    ok_fb = fb.get("status") == "ok" and "correction" in fb
    check("H14 FEEDBACK 产出机读文件并解析成功", ok_fb, str(fb)[:90])
    if ok_fb:
        want = (measured - fb["current"]) / fb["derivative"]
        check("H14 FEEDBACK 修正量 = (实测−当前)/灵敏度（rel<1e-9）",
              rel(fb["correction"], want) < 1e-9,
              f"corr={fb['correction']:.9f} 闭式={want:.9f}")
        check("H14 FEEDBACK 灵敏度 = d₁（rel<1e-5，线性同源）",
              rel(fb["derivative"], d1) < 1e-5,
              f"deriv={fb['derivative']:.9e} d1={d1:.9e}")

    # --- 4) 三模式互斥
    try:
        solve_2d(base("h14_both"), out_dir=OUT, camber_iterate=True,
                 feedback=True)
        ok = False
    except ValueError as exc:
        ok = "互斥" in str(exc)
    check("H14 三模式同时请求被拦（内核是 if/else 链）", ok)


# ---------------------------------------------------------------- H15
def h15() -> None:
    """`*INFLUENCE`：自定义影响线目标（四类 kind）对经典闭式影响线。

    单位荷载是 **+1.0 沿车道 DIR 对应的 dof**（GY→dof2），配合本程序
    「向下为负」的业务约定，等价于**向上的单位荷载**。故：
      * 支座反力影响线为 **负**（反力与向上荷载反向）；
      * 竖向位移影响线为 **正**（向上荷载产生向上位移）。
    这两条符号约定在本节里被显式断言，不是靠肉眼看图。

    另有两条内核语义必须记住（都用断言锁住）：
      * **加载点本身被约束时 η=0**：`computeInfluenceCurve` 里
        `if (!a.isConstrained[d])` 才加单位荷载——落在支座上直接由支座承担，
        不经结构，故 s=0 与 s=L 两端恒为 0（不是 bug）。
      * η 是**相对基准态的增量**（`evaluateInfluenceResponse(...) - baseValue`），
        基准态有荷载时影响线依然可加，但不能与绝对内力混用。
    """
    print("\nH15 自定义影响线：*INFLUENCE 四类目标对经典影响线")
    from bridge_spec import InfluenceDef, Lane2D
    from solve_2d import solve_2d

    L, n, E, I = 6.0, 6, 3.0e10, 2.1333333333e-3
    x0 = 2.0                      # 目标截面位置（m）
    e_sec = 3                     # 覆盖 x0 的单元（1..6，每单元 1 m）
    s = beam(n=n, L=L, E=E, I=I, left="1-2", right="2")
    s.lanes = [Lane2D(nodes=list(range(1, n + 2)), code="", q=0.0, p=0.0)]
    s.influences = [
        InfluenceDef(id=1, kind="REACTION", node=1, dof=2),
        InfluenceDef(id=2, kind="REACTION", node=n + 1, dof=2),
        InfluenceDef(id=3, kind="DISP", node=n // 2 + 1, dof=2),
        InfluenceDef(id=4, kind="FORCE", elem=e_sec, component="M", end=1),
    ]

    # --- 契约：缺车道必须被拦（内核没有车道就没有 s 坐标与加载点）
    s_bad = beam(n=n, L=L, E=E, I=I)
    s_bad.influences = [InfluenceDef(id=1, kind="REACTION", node=1, dof=2)]
    check("H15 有 *INFLUENCE 但无车道被拦",
          any("需要至少一个 *LANE_LOAD" in e for e in s_bad.validate_model()),
          str(s_bad.validate_model())[:70])
    # 分量写错也要在 Python 侧拦（不漏到内核抛 INFLUENCE FORCE 未知分量）
    s_bad2 = beam(n=n, L=L, E=E, I=I)
    s_bad2.lanes = [Lane2D(nodes=[1, 2])]
    s_bad2.influences = [InfluenceDef(id=1, kind="FORCE", elem=1,
                                      component="Q", end=1)]
    check("H15 FORCE 分量写错被拦",
          any("不受支持" in e for e in s_bad2.validate_model()),
          str(s_bad2.validate_model())[:70])

    # --- 出具：内核明细 + 解析
    r = solve_2d(s, out_dir=OUT)
    lane = (r.influence.get("lanes") or {}).get(1, {})
    check("H15 内核产出 4 条影响线并被解析",
          r.influence.get("status") == "ok" and len(lane) == 4,
          f"status={r.influence.get('status')} n={len(lane)}")
    if len(lane) != 4:
        return

    def curve(i: int) -> tuple[list[float], list[float]]:
        c = lane[str(i)]
        return c["s"], c["eta"]

    # --- 1) 反力影响线（左端）：η = -(1 - x/L)，两端因加载点被约束而恒 0
    ss, eta = curve(1)
    want = [-(1.0 - x / L) if 0.0 < x < L else 0.0 for x in ss]
    check("H15 左支座反力影响线 = -(1-x/L)（含符号，逐点 rel<1e-6）",
          all(rel(a, b) < 1e-6 for a, b in zip(eta, want)),
          f"max|Δ|={max(abs(a - b) for a, b in zip(eta, want)):.2e} "
          f"η(s=L/2)={eta[3]:.6f}")

    # --- 2) 右端：η = -x/L
    ss2, eta2 = curve(2)
    want2 = [-x / L if 0.0 < x < L else 0.0 for x in ss2]
    check("H15 右支座反力影响线 = -x/L（含符号，逐点 rel<1e-6）",
          all(rel(a, b) < 1e-6 for a, b in zip(eta2, want2)),
          f"η(s=L/2)={eta2[3]:.6f}")

    # --- 3) 跨中挠度影响线：x≤L/2 时 δ = x(3L²-4x²)/(48EI)（正号）
    ss3, eta3 = curve(3)
    ok3 = True
    worst = 0.0
    for x, got in zip(ss3, eta3):
        exp = 0.0 if (x <= 0.0 or x >= L) else \
            x * (3 * L ** 2 - 4 * x ** 2) / (48 * E * I) if x <= L / 2 else \
            (L - x) * (3 * L ** 2 - 4 * (L - x) ** 2) / (48 * E * I)
        d = rel(got, exp)
        worst = max(worst, d)
        ok3 = ok3 and d < 1e-5
    check("H15 跨中位移影响线 = x(3L²-4x²)/48EI（对称，rel<1e-5）", ok3,
          f"worst_rel={worst:.2e} η(L/2)={eta3[3]:.6e}"
          "（位移量级仅 1e-8 m，受线性求解器精度限制）")

    # --- 4) 截面 x0 的弯矩影响线（对经典三角形 + 峰值 x0(L-x0)/L）
    ss4, eta4 = curve(4)
    ok4 = True
    worst4 = 0.0
    peak = 0.0
    for x, got in zip(ss4, eta4):
        if x <= 0.0 or x >= L:
            exp = 0.0
        elif x <= x0:
            exp = -(x / L) * (L - x0)          # 荷载在截面左侧：M = -R_B(L-x0)
        else:
            exp = -((L - x) / L) * x0          # 荷载在截面右侧：M = -R_A·x0
        d = rel(got, exp)
        worst4 = max(worst4, d)
        ok4 = ok4 and (d < 1e-6 or (abs(got) < 1e-15 and abs(exp) < 1e-15))
        if abs(got) > abs(peak):
            peak = got
    check("H15 截面 x0 弯矩影响线 = 三角形（峰值 x0(L-x0)/L，rel<1e-6）", ok4,
          f"worst_rel={worst4:.2e} 峰={peak:.6f} 闭式峰={-x0 * (L - x0) / L:.6f}")

    # --- 5) 显式锁住「加载点被约束则 η=0」这条语义
    check("H15 加载点被约束时 η=0（s=0 与 s=L 两端，不是 bug）",
          abs(eta[0]) < 1e-15 and abs(eta[-1]) < 1e-15,
          f"η(0)={eta[0]:.1e} η(L)={eta[-1]:.1e}")


# ---------------------------------------------------------------- H16
def h16() -> None:
    """顶层 `*CREEP` / `*SHRINKAGE`：**不需要施工阶段**的徐变折减与收缩。

    内核在 `readModel2D` 末尾调 `processTimeEffects(m, nullptr, 0)`：
    `now=0` → `useAge=false` → 直接用 `*CREEP` 给的 φ，按 `E ← E0/(1+χφ)`
    一次性折减。因此对**静定、线性**结构，所有位移严格放大 `1+χφ` 倍 ——
    这是本轮最硬的锚点（跑之前就能算出来）。
    收缩走 `uniformTempEquivalent(E, A, 1, -ecs)`：轴自由时端部缩短 `εcs·L`。
    """
    print("\nH16 顶层徐变/收缩：无施工阶段的一次性折减（对闭式）")
    from bridge_spec import NodalLoadDef, TopCreepDef, TopShrinkageDef

    L, n, E, I, P = 6.0, 6, 3.0e10, 2.1333333333e-3, 1.0e4
    phi, chi, ecs = 1.0, 0.8, 2.0e-4

    def cant() -> BridgeSpec:
        s = beam(n=n, L=L, E=E, I=I, left="1-3", right="")
        s.nodal_loads = [NodalLoadDef(node=n + 1, dof=2, value=-P)]
        return s

    # --- 契约：默认不写这两个段（H0 用的是子串扫描，*CREEP 会撞 *CREEP_MODEL，
    #     故这里用带空格的精确前缀单独断言）
    plain = beam(n=2, L=4.0)
    txt = plain.to_dat()
    check("H16 默认不写 *CREEP / *SHRINKAGE 段",
          "*CREEP " not in txt and "*SHRINKAGE " not in txt)

    # --- 徐变：弹性参照 + 位移比
    r0 = run_static(cant(), "h16_creep_base")
    d0 = abs(v_of(r0, n + 1))
    check("H16 弹性参照端部挠度 = PL³/3EI（rel<1e-5）",
          rel(d0, P * L ** 3 / (3 * E * I)) < 1e-5, f"d0={d0:.6e}")
    s = cant()
    s.creep_specs = [TopCreepDef(phi=phi, chi=chi)]
    r1 = run_static(s, "h16_creep")
    d1 = abs(v_of(r1, n + 1))
    check("H16 顶层徐变使位移放大恰为 1+χφ=1.8（rel<1e-7）",
          rel(d1 / d0, 1.0 + chi * phi) < 1e-7,
          f"比={d1 / d0:.9f} 闭式={1.0 + chi * phi:.9f}")

    # --- 收缩：轴自由时端部缩短 εcs·L
    s = cant()
    s.shrinkage_specs = [TopShrinkageDef(ecs=ecs)]
    r2 = run_static(s, "h16_shrink")
    u = float(r2["nodes"][n + 1]["u"])
    check("H16 顶层收缩使自由端缩短 εcs·L（rel<1e-9）",
          rel(u, -ecs * L) < 1e-9, f"u={u:.9e} 闭式={-ecs * L:.9e}")
    # --- 逐单元写与 ALL 等价
    s = cant()
    s.shrinkage_specs = [TopShrinkageDef(ecs=ecs, elems=list(range(1, n + 1)))]
    u2 = float(run_static(s, "h16_shrink_elems")["nodes"][n + 1]["u"])
    check("H16 显式单元列表与 ALL 逐值相同（rel<1e-12）", rel(u, u2) < 1e-12,
          f"{u:.9e} / {u2:.9e}")

    # --- 拦截
    s = beam(n=2, L=4.0)
    s.creep_specs = [TopCreepDef(phi=-0.1)]
    check("H16 负 PHI 被拦",
          any("PHI=" in e and "不能为负" in e for e in s.validate_model()),
          str(s.validate_model())[:70])
    s = beam(n=2, L=4.0)
    s.creep_specs = [TopCreepDef(phi=1.0, chi=0.0)]
    check("H16 CHI=0 被拦",
          any("CHI=" in e for e in s.validate_model()),
          str(s.validate_model())[:70])
    s = beam(n=2, L=4.0)
    s.shrinkage_specs = [TopShrinkageDef(ecs=2.0)]
    check("H16 ECS 量级写错（2.0）被拦",
          any("不合理" in e for e in s.validate_model()),
          str(s.validate_model())[:70])
    s = beam(n=2, L=4.0)
    s.creep_specs = [TopCreepDef(phi=1.0, elems=[99])]
    check("H16 引用不存在单元被拦",
          any("不存在的单元" in e for e in s.validate_model()),
          str(s.validate_model())[:70])


def h17() -> None:
    """倒拆法 `example_stage.exe --backward`：内核具备、前处理此前**零入口**。

    锚点不是闭式解，而是内核自己的定义式：`forwardBackwardStageResidual` 取
    `forward.back().U - backward.front().U`，说明**倒拆第一行就是成桥态**。
    对纯恒载、线性、无束无时变的模型，倒拆与正装装配出的是同一串方程组
    （只是写盘顺序反过来），因此按 stage 号对齐后**逐阶段内力应完全相同**；
    这也正是「成桥态必须取 stages[0]」的根据——取 [-1] 拿到的是全拆状态，
    后期激活的单元在内力表里直接**缺键**（下游组合报 KeyError，不是静默 0）。
    """
    print("\nH17 倒拆法 --backward：成桥态在 stages[0]（非 [-1]）")
    from solve_2d import _parse_stages, solve_2d as _solve2d
    from bridge_spec import build_beam_bridge

    spec = build_beam_bridge(span=30.0, n_spans=2, n_elem=6, staged=True,
                             udl_kN=10.0, q2_kN=5.0)
    check("H17 双跨逐跨施工造出 3 个阶段（前提取到）",
          len(spec.stages) == 3, f"{[(s.id, s.activate) for s in spec.stages]}")

    base = OUT / "h17"
    rf = _solve2d(spec, out_dir=base / "fwd", dat_name="m.dat")
    check("H17 默认不开倒拆：状态 not_requested、不写 _stages_backward.txt",
          rf.backward_stages.get("status") == "not_requested"
          and not (base / "fwd" / "m_stages_backward.txt").exists(),
          str(rf.backward_stages)[:60])

    rb = _solve2d(spec, out_dir=base / "bwd", dat_name="m.dat",
                  backward_stages=True)
    meta = rb.backward_stages
    check("H17 倒拆开：状态 ok、阶段顺序严格递减、final_stage=最大号",
          meta.get("status") == "ok"
          and meta.get("order") == sorted(meta.get("order") or [], reverse=True)
          and meta.get("final_stage") == max(s.id for s in spec.stages)
          and meta.get("final_index") == 0,
          f"order={meta.get('order')} final={meta.get('final_stage')}")

    # --- 逐阶段对齐比较（不只是成桥态）
    st_f = {s["stage"]: s for s in
            _parse_stages((base / "fwd" / "m_stages.txt")
                          .read_text(encoding="utf-8", errors="replace"))}
    st_b = {s["stage"]: s for s in
            _parse_stages((base / "bwd" / "m_stages_backward.txt")
                          .read_text(encoding="utf-8", errors="replace"))}
    check("H17 两模式阶段号集合相同", sorted(st_f) == sorted(st_b),
          f"{sorted(st_f)} / {sorted(st_b)}")
    worst, worst_at = 0.0, ""
    for sid in st_f:
        ff, fb_ = st_f[sid]["forces"], st_b[sid]["forces"]
        if sorted(ff) != sorted(fb_):
            worst, worst_at = 1e9, f"S{sid} 单元集合不同"
            break
        for eid in ff:
            for c in ("N1", "N2", "V1", "V2", "M1", "M2"):
                a, b = abs(ff[eid][c]), abs(fb_[eid][c])
                d = abs(a - b) / max(a, 1.0)
                if d > worst:
                    worst, worst_at = d, f"S{sid}E{eid}{c}"
    check("H17 纯恒载模型倒拆与正装逐阶段内力相同（不是「哪个都行」）",
          worst < 1e-10, f"max rel={worst:.3e} @ {worst_at}")

    # --- 反例：成桥态取错位置会缺键（不是静默 0）
    last_stage = st_b[min(st_b)]
    fwd_final_elems = set(rf.final_beam)
    from solve_2d import _forces_to_final as _f2f
    wrong_elems = set(_f2f(last_stage["forces"]))
    check("H17 反例：倒拆最后一行（全拆）缺后期激活单元的内力键",
          wrong_elems < fwd_final_elems,
          f"缺 {sorted(fwd_final_elems - wrong_elems)}")

    # --- 互斥拦截（内核 if/else 会把 --backward 静默丢掉）
    try:
        _solve2d(spec, out_dir=base / "x", dat_name="m.dat",
                 backward_stages=True, camber_iterate=True)
        check("H17 backward+camber_iterate 被拦", False, "未抛异常")
    except ValueError as exc:
        check("H17 backward+camber_iterate 被拦且说明会被静默忽略",
              "静默忽略" in str(exc), str(exc)[:80])

    # --- 无 *STAGE 不静默
    from bridge_spec import build_beam_bridge as _bb
    plain = _bb(span=20.0, n_spans=1, n_elem=4, staged=False)
    rp = _solve2d(plain, out_dir=base / "plain", dat_name="p.dat",
                  backward_stages=True)
    check("H17 无 *STAGE：状态 no_stages + 中文「不做」，不冒充一次性静力",
          rp.backward_stages.get("status") == "no_stages"
          and any("没有 *STAGE" in d for d in rp.diagnostics),
          str(rp.backward_stages)[:60])


def h18() -> None:
    """`_camber.txt`（预拱度**一次解** + 安装标高）：内核无条件写、前处理此前不读。

    与 H14 的 `_camber_iterated.txt` 是**两个文件、两种格式、两种含义**：

    * `_camber.txt`：只要有 `*CAMBER` 就写（不看开关），列
      ``node dof original final_displacement camber installation``；
    * `_camber_iterated.txt`：只在 `--camber-iterate` 下写，列
      ``node dof camber final_displacement target`` + ``ITER``。

    锚点是表内恒等式 ``installation = original + camber``（逐行精确到 1e-12），
    以及「两种模式各自只写自己那个文件」的互斥性。
    """
    print("\nH18 预拱度一次解 _camber.txt：安装标高此前完全没人读")
    from solve_2d import solve_2d as _solve2d
    from bridge_spec import build_beam_bridge, CamberDef

    def staged(camber: bool) -> BridgeSpec:
        s = build_beam_bridge(span=30.0, n_spans=2, n_elem=6, staged=True,
                              udl_kN=10.0)
        if camber:
            # node 5 = x=20 m，落在第 2 跨内、不在任何支座上（支座是 1/4/7）。
            s.cambers = [CamberDef(node=5, dof=2, target=0.0)]
        return s

    base = OUT / "h18"
    r0 = _solve2d(staged(False), out_dir=base / "none", dat_name="n.dat")
    check("H18 无 *CAMBER：状态 no_camber、不写 _camber.txt",
          r0.camber_auto.get("status") == "no_camber"
          and not (base / "none" / "n_camber.txt").exists(),
          str(r0.camber_auto)[:60])

    r1 = _solve2d(staged(True), out_dir=base / "on", dat_name="c.dat")
    ca = r1.camber_auto
    check("H18 有 *CAMBER + 正装：读出 ok 且节点集 = {5}",
          ca.get("status") == "ok" and sorted(ca.get("nodes") or {}) == [5],
          f"{ca.get('status')} nodes={sorted(ca.get('nodes') or {})}")
    row = (ca.get("nodes") or {}).get(5) or {}
    check("H18 表内恒等式 installation = original + camber（rel<1e-12）",
          row and rel(row.get("installation", 1.0),
                      row.get("original", 0.0) + row.get("camber", 0.0)) < 1e-12,
          f"inst={row.get('installation')} orig={row.get('original')} "
          f"camber={row.get('camber')}")
    check("H18 预拱度与成桥位移反向（nonzero 且异号）",
          abs(row.get("camber", 0.0)) > 1e-6
          and row.get("camber", 0.0) * row.get("final_displacement", 0.0) < 0,
          f"camber={row.get('camber'):.6e} "
          f"final={row.get('final_displacement'):.6e}")

    # 倒拆也写 _camber.txt：内核把它放在 `if (!backward)` 之外
    r2 = _solve2d(staged(True), out_dir=base / "bwd", dat_name="b.dat",
                  backward_stages=True)
    check("H18 倒拆模式照样读出 _camber.txt（不受 --backward 影响）",
          r2.camber_auto.get("status") == "ok", str(r2.camber_auto.get("status")))

    # camber-iterate 分支直接 return，不写 _camber.txt —— 两个文件互斥
    r3 = _solve2d(staged(True), out_dir=base / "it", dat_name="i.dat",
                  camber_iterate=True)
    check("H18 camber_iterate 模式不写 _camber.txt（camber_auto 保持 no_camber）"
          " 且迭代结果走 res.camber",
          r3.camber_auto.get("status") == "no_camber"
          and r3.camber.get("status") == "ok",
          f"auto={r3.camber_auto.get('status')} iter={r3.camber.get('status')}")


# ---------------------------------------------------------------- 报告
def write_report() -> None:
    total = len(PASS)
    good = sum(1 for _, ok, _ in PASS if ok)
    head = [
        "2D 契约缺口验证报告（CONTRACT2D）",
        "=" * 78,
        "",
        f"判据 {good}/{total} 通过",
        "",
        "口径与边界",
        "  1. 本脚本只验「前处理能把参数写出去、内核按该语义算」；每一项都有",
        "     闭式解、退化极限或与另一条已锁定路径的等价关系作锚点。",
        "  2. H0 的三份字节哈希是本轮改动前实测；默认 .dat 逐字节不变是硬约束，",
        "     任何一行注释改动都会让它失败（本轮就抓到并修回了一次）。",
        "  3. H1 的 Timoshenko 闭式 δ=PL³/48EI+PL/(4κGA) 成立条件是节点集中力、",
        "     截面等宽、κ 与 G 沿程常数；κ 取 5/6（矩形）。",
        "  4. H4 的 N/M 由解析积分给出（∫T·b·dz、∫T·(H/2−z)·b·dz），不复用内核",
        "     的 400 段数值积分，否则等于自己验自己。",
        "  5. H6 的「落架后 = 悬臂 wL⁴/8EI」成立是因为内核每阶段都按当前约束集",
        "     与累计荷载整体重解（线性问题路径无关）；非线性下不成立。",
        "  6. H8/H11 的位移比 = 1+χφ 只对静定、轴力不重分配的梁成立；连续梁里",
        "     徐变会重分配内力，比值不再恰为 1+χφ。",
        "  7. 本轮不改内核力学：TENDON 之外的装配、求解、结果格式逐位未动；",
        "     example_stage.exe 只新增三个 opt-in 模式下的机读文件。",
        "  8. H0b 锚定的是排查中撞到的**前处理侧真 bug**：内核 parseRange(\"1-2-3\")",
        "     只取第一个 '-'，读成 1..2，转角被静默放开。实测旧写法下两端固结",
        "     变铰接：端部转角 -1.758e-4 rad、跨中挠度放大 1.75 倍、反力 3125/6875",
        "     不再均分。H0b 用两端固结 + 跨中集中力的 PL³/192EI、R=P/2、M=PL/8",
        "     三条经典闭式锁定修复后的行为。",
        "  9. H14 的三段（*CAMBER / *STAGE_CONTROL+TARGET / *FEEDBACK）是「解由迭代",
        "     求得」的段，没有闭式解；锚点取三种形式：CAMBER 用「命中目标（残差",
        "     <1e-9）+ 预拱度非零反号」；STAGE_CONTROL 先独立跑 x=1.0 得 d₁、把目标",
        "     设成 1.2·d₁（EQUIV 通道 d(x)=x·d₁，故解必为 1.2，**跑前可算**）；",
        "     FEEDBACK 用「修正量=(实测−当前)/灵敏度」+「灵敏度=d₁」。",
        " 10. H15 的单位荷载是 +1.0 沿车道 DIR 对应的 dof，配合本程序「向下为负」",
        "     的业务约定，等价于**向上的单位荷载**：故反力影响线取负、位移影响线取正，",
        "     两条符号都在断言里写死。另锁住两条内核语义：加载点被约束时 η=0",
        "     （不经结构，不是 bug）；η 是相对基准态的增量。",
        " 11. H17 的倒拆法没有闭式解，锚点取内核自己的定义式：",
        "     `forwardBackwardStageResidual` = forward.back()−backward.front()，",
        "     即**倒拆第一行就是成桥态**。对纯恒载、线性、无束无时变的模型，倒拆与",
        "     正装装配出同一串方程组（只是写盘顺序反过来），故按 stage 号对齐后逐阶段",
        "     内力应完全相同（实测 max rel=0.000e+00）。反过来，取 stages[-1] 拿到的是",
        "     全拆状态，后期激活单元在内力表里**缺键** —— 下游是 KeyError，不是静默 0。",
        "     另必记：内核倒拆分支 `buildActiveModel` 显式 clear 了 prestresses /",
        "     creepSpecs / shrinkageSpecs / tempProfiles，**倒拆不施加预应力、不计时变",
        "     与温度**；正装逐阶段带 st.prestresses。带束模型的两种结果必然不同，那是",
        "     真实力学差，不是 bug，也不许相加。",
        " 12. H18 区分两个**不同文件、不同格式、不同含义**的预拱度产物：",
        "     `_camber.txt` 只要有 *CAMBER 就写（不看开关，倒拆也写），列",
        "     node/dof/original/final_displacement/camber/installation；",
        "     `_camber_iterated.txt` 只在 --camber-iterate 下写，列",
        "     node/dof/camber/final_displacement/target + ITER。锚点是表内恒等式",
        "     installation = original + camber 与 camber = −final_displacement（静定、",
        "     线性、目标为 0 时逐值成立），以及「两种模式只写自己那个文件」。",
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
    for fn in (h0, h0b, h1, h2, h3, h4, h5, h6, h7, h8, h9, h10, h11, h12,
               h13, h14, h15, h16, h17, h18):
        try:
            fn()
        except Exception as exc:
            check(f"{fn.__name__} 整节异常", False, str(exc)[:160])
    write_report()
    return 0 if all(ok for _, ok, _ in PASS) else 1


if __name__ == "__main__":
    sys.exit(main())
