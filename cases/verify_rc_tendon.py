# -*- coding: utf-8 -*-
"""verify_rc_tendon.py —— 预应力 TENDON 方式（内核自动建筋）的锚点验证。

背景：`METHOD=EQUIV` 把有效预加力换成正交等效荷载，**不做筋-混凝土协同**；
`METHOD=TENDON` 由内核按 istrn = Pe/(Ep*Ap) 建 CABLE 筋单元 + RIGID_PIN 销接
刚臂，让筋真实参与变形。本轮要回答三件事：

  1) TENDON 装配对不对（不是"结果像不像"，而是极限与内力自洽）
  2) TENDON 与 EQUIV 的差异有多大、来自什么
  3) 这个差异和规范 σl4（弹性压缩损失）是不是一回事

五项判据（同一套 C50 箱形截面 h=2.0 b=8.0 tw=0.30 tf=0.25）：

  G1 退化极限：Ap -> 0 时 TENDON 必须逐值退回 EQUIV（装配正确性的硬判据）
  G2 内力自洽：筋力沿程恒定；梁弯矩 / 偏心 = 筋力（两条独立输出通道互校）；
                支座水平反力和 = 0（自平衡）
  G3 折减闭式：κ = 1/(1 + (Ap*Ep/E)*(1/A + ∫e²dx/(I*L)))，
                单跨直线 e=1.2 / e=0.6 / 抛物 F=1.2 三档逐值比对
  G4 三跨连续梁：TENDON vs EQUIV 的位移比与中支座弯矩比，同落 κ
  G5 工程口径：Ap 三档的折减表 + RC-P3（κ 的两项分解，与 σl4 的区别）

锚点分工（为什么这算"有锚点"，不是自说自话）：
  * EQUIV 侧已由 ANSYS + 闭式锁定（RC01 的 A1/A2/B）。
  * G1 用的是"退化到已锁定解"，验 TENDON 装配未改变静力问题本身。
  * G3 的 κ 闭式是**独立于内核的解析式**（梁轴向柔度 + 端转角几何），
    不是从内核结果反推的经验系数——系数在跑之前就写死了。
  * 每个比值都必须同时落在闭式与前两项上，缺一不算通过。

铁律：不改 FEM-Eigen 内核、不写新 .dat 语法（Ap/Ep 是内核既有 APS/EPS 的
契约化）、不动既有算例与冻结基线、不宣称 FEM≡Midas。
"""
from __future__ import annotations

import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from bridge_spec import Prestress2D, PrestressLoss2D, build_beam_bridge  # noqa: E402
from fem_eigen_export import FEM_EIGEN_DIR, parse_result  # noqa: E402

# ---------------------------------------------------------------- 常量
E = 3.45e10                 # C50 弹模 Pa（与 RC01 同）
H, B, TW, TF = 2.0, 8.0, 0.30, 0.25
SEC_A = B * H - (B - 2 * TW) * (H - 2 * TF)
SEC_I = B * H**3 / 12 - (B - 2 * TW) * (H - 2 * TF) ** 3 / 12
EI = E * SEC_I
AE = E * SEC_A

PE = 3000e3                 # 有效预加力 N
L_SPAN = 30.0
NELEM = 90                  # 单跨 / 三跨都用 90 单元（三跨每跨 30）
NSPAN = 3
EP = 1.95e11                # 预应力筋弹模 Pa
AP = 0.010                  # 筋面积 m²（≈ 52 束 Φ15.2 的一半，取整便于对读）

EXE = Path(FEM_EIGEN_DIR) / "build" / "example_mixed.exe"
OUT = ROOT / "out" / "rc_tendon"
OUT.mkdir(parents=True, exist_ok=True)
REPORT = ROOT / "cases" / "RC_tendon_report.txt"
PASS: list[tuple[str, bool, str]] = []

ZERO_LOSS = dict(sigma_con=1395e6, Ep=EP, Ec=E, fpk=1860e6,
                 mu=0.0, k=0.0, theta=0.0, x=0.0, delta_l=0.0, l=L_SPAN,
                 t1=0.0, t2=0.0, sigma_pc4=0.0, sigma_pc6=0.0,
                 psi=0.0, zeta=0.3, eps_cs=0.0, phi=0.0, rho=0.0, rho_ps=1.0,
                 post=True, rebar=False)


def check(name: str, ok: bool, detail: str = "") -> None:
    PASS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


def rel(a: float, b: float) -> float:
    d = max(abs(a), abs(b))
    return abs(a - b) / d if d > 0 else 0.0


def kappa_closed(ap: float, ep: float, e_profile: str, e_or_f: float) -> float:
    """协同折减闭式：κ = 1/(1 + (Ap*Ep/E)*(1/A + <e²>/(I*L)))。

    <e²> = ∫₀ᴸ e(x)² dx / L：
      * 直线偏心 e 常数        -> e²
      * 抛物线 e=4F ξ(1-ξ)     -> 16F²/30 = 0.533333 F²
    物理分解：1/A 项 = 梁轴向压缩（即规范 σl4 的物理来源）；
             <e²>/I 项 = 梁端/截面转角使偏心筋端纵向移动的几何项，
             规范 σl4 公式里没有这一项。
    """
    if e_profile == "LINE":
        e2 = e_or_f ** 2
    elif e_profile == "PARA":
        e2 = 16.0 * e_or_f ** 2 / 30.0
    else:
        raise ValueError(e_profile)
    k = (ap * ep / E) * (1.0 / SEC_A + e2 / SEC_I)
    return 1.0 / (1.0 + k)


# ---------------------------------------------------------------- 建模 / 求解
def make(nspan: int, method: str, ap: float, f_sag: float, e_end: float,
         tag: str) -> tuple[Path, object]:
    spec = build_beam_bridge(span=L_SPAN * nspan, n_spans=nspan, n_elem=NELEM,
                             shape="box", h=H, b=B, tw=TW, tf=TF,
                             material="混凝土 C50", udl_kN=0.0, gravity=0.0)
    spec.prestress_losses = {1: PrestressLoss2D(**ZERO_LOSS)}
    per = len(spec.elements) // nspan
    spec.prestresses = [
        Prestress2D(id=k + 1, elems=list(range(k * per + 1, (k + 1) * per + 1)),
                    P=PE, F=f_sag, E1=e_end, E2=e_end, loss_ref=1,
                    method=method, Ap=ap if method == "TENDON" else 0.0,
                    Ep=EP if method == "TENDON" else 0.0)
        for k in range(nspan)]
    dat = OUT / f"{tag}.dat"
    dat.write_bytes(spec.to_dat().replace("\r\n", "\n").encode("utf-8"))
    return dat, spec


def run(dat: Path) -> dict:
    p = subprocess.run([str(EXE), dat.name], cwd=str(OUT),
                       capture_output=True, text=True, timeout=600)
    if p.returncode != 0:
        raise RuntimeError(f"内核 {dat.name} 返回 {p.returncode}：\n"
                           f"{p.stdout[-800:]}\n{p.stderr[-800:]}")
    path = OUT / (dat.stem + ".result")
    if not path.is_file():
        raise RuntimeError(f"内核未写出 {path.name}：\n{p.stdout[-800:]}")
    return parse_result(path)


def mid_node(nspan: int) -> int:
    """中跨跨中节点（三跨 = 46 号；单跨 = 46 号）。"""
    return NELEM // 2 + 1


def mid_elem(nspan: int) -> int:
    return NELEM // 2


def cable_forces(r: dict) -> list[float]:
    return [v["N1"] for e, v in r["elements"].items()
            if str(v.get("type", "")).upper() == "CABLE"]


# ---------------------------------------------------------------- G0 契约
def g0() -> None:
    print("\nG0 契约：Ap/Ep 只在给值时写出，缺参用中文拦下")
    spec = build_beam_bridge(span=L_SPAN, n_spans=1, n_elem=NELEM, shape="box",
                             h=H, b=B, tw=TW, tf=TF, material="混凝土 C50",
                             udl_kN=0.0, gravity=0.0)
    spec.prestress_losses = {1: PrestressLoss2D(**ZERO_LOSS)}
    base = Prestress2D(id=1, elems=[1, 2], P=PE, F=0.0, E1=1.2, E2=1.2,
                       loss_ref=1, method="EQUIV")
    spec.prestresses = [base]
    txt = spec.to_dat()
    check("G0 EQUIV 默认不写 APS/EPS（既有 .dat 逐字节口径）",
          "APS=" not in txt and "EPS=" not in txt,
          f"含 APS={'APS=' in txt} 含 EPS={'EPS=' in txt}")

    spec.prestresses = [base.model_copy(
        update={"method": "TENDON", "Ap": 0.01, "Ep": EP})]
    txt = spec.to_dat()
    check("G0 TENDON 写出 APS/EPS", "APS=0.01" in txt and f"EPS={EP:g}" in txt,
          [ln for ln in txt.splitlines() if "APS=" in ln][0].strip())

    # 缺参拦截
    spec.prestresses = [base.model_copy(update={"method": "TENDON"})]
    errs = spec.validate_model()
    check("G0 TENDON 缺 Ap/Ep 用中文拦下",
          any("必须同时给 Ap" in e for e in errs),
          f"errs={len(errs)}")

    # AUTO + LINEAR 不需要 Ap（内核会走 EQUIV）
    spec.prestresses = [base.model_copy(update={"method": "AUTO"})]
    errs_lin = spec.validate_model()
    check("G0 AUTO+LINEAR 不要求 Ap（走 EQUIV）",
          not any("必须同时给 Ap" in e for e in errs_lin),
          f"errs={len(errs_lin)}")

    # AUTO + NONLINEAR 会走 TENDON，必须拦
    spec.analysis = "NONLINEAR"
    errs_nl = spec.validate_model()
    check("G0 AUTO+NONLINEAR 要求 Ap（走 TENDON）",
          any("必须同时给 Ap" in e for e in errs_nl), f"errs={len(errs_nl)}")

    # 只给一个也算错
    spec.analysis = "LINEAR"
    spec.prestresses = [base.model_copy(update={"Ap": 0.01})]
    errs_half = spec.validate_model()
    check("G0 Ap/Ep 必须成对",
          any("必须成对给出" in e for e in errs_half), f"errs={len(errs_half)}")


# ---------------------------------------------------------------- G1 退化极限
def g1() -> None:
    print("\nG1 退化极限：Ap -> 0 时 TENDON 必须逐值退回 EQUIV")
    ap_tiny = 1.0e-6
    _, _ = make(1, "EQUIV", 0.0, 0.0, 1.2, "g1_equiv")
    _, _ = make(1, "TENDON", ap_tiny, 0.0, 1.2, "g1_tendon")
    re_ = run(OUT / "g1_equiv.dat")
    rt = run(OUT / "g1_tendon.dat")

    m = mid_node(1)
    for name, key, pick in (
            ("跨中挠度", "v", lambda r: float(r["nodes"][m]["v"])),
            ("跨中弯矩", "M1", lambda r: float(r["elements"][mid_elem(1)]["M1"])),
            ("跨中梁轴力", "N1", lambda r: float(r["elements"][mid_elem(1)]["N1"]))):
        a, b = pick(re_), pick(rt)
        check(f"G1 {name} 退化（rel<1e-4）", rel(a, b) < 1e-4,
              f"EQUIV={a:.6e} TENDON={b:.6e} rel={rel(a, b):.2e}")

    # 筋力必须等于 Pe（Ap->0 时筋对位移不敏感，只剩初应变）
    n_t = cable_forces(rt)
    n_mid = sorted(n_t)[len(n_t) // 2]
    check("G1 Ap→0 时筋力=Pe（rel<1e-4）", rel(n_mid, PE) < 1e-4,
          f"N={n_mid:.6e} Pe={PE:.6e} rel={rel(n_mid, PE):.2e}")

    # 边界力口径差（信息项，不作合格判据）：EQUIV 在简支单跨把轴向压力传给
    # 支座（一端锚固于支座的构造），TENDON 两端自锚、水平反力应≈0。
    rx_e = sum(float(v["value"]) for (nid, dof), v in re_["reactions"].items()
               if dof == 1)
    rx_t = sum(float(v["value"]) for (nid, dof), v in rt["reactions"].items()
               if dof == 1)
    print(f"    [口径] 支座水平反力和：EQUIV={rx_e:.4e} N  TENDON={rx_t:.4e} N"
          f"（EQUIV 一端传力给支座，TENDON 两端自锚）")


# ---------------------------------------------------------------- G2 内力自洽
def g2(ap: float = AP, e_end: float = 1.2) -> None:
    print("\nG2 内力自洽：筋力沿程恒定 / 弯矩反算 / 自平衡")
    _, _ = make(1, "TENDON", ap, 0.0, e_end, "g2")
    rt = run(OUT / "g2.dat")

    n_t = cable_forces(rt)
    inner = sorted(n_t)[2:-2]      # 去掉首末各 2 个端部筋单元
    n_med = inner[len(inner) // 2]
    spread = (inner[-1] - inner[0]) / n_med
    check("G2 筋力沿程恒定（内点极差<3e-3）", spread < 3e-3,
          f"n={len(inner)} [{inner[0]:.6e}, {inner[-1]:.6e}] "
          f"极差/中位={spread:.2e}")

    # 梁弯矩 / 偏心 应等于筋力（两条独立输出通道）
    worst = 0.0
    worst_e = 0
    for e in (5, 23, 45, 68, 86):
        m1 = float(rt["elements"][e]["M1"])
        err = rel(abs(m1) / e_end, n_med)
        if err > worst:
            worst, worst_e = err, e
    check("G2 梁弯矩/e = 筋力（rel<1e-4）", worst < 1e-4,
          f"最差单元 {worst_e} rel={worst:.2e}")

    # 自平衡：所有支座水平反力之和 = 0
    sum_h = sum(float(v["value"]) for (nid, dof), v in rt["reactions"].items()
                if dof == 1)
    check("G2 支座水平反力和=0（自平衡）", abs(sum_h) / PE < 1e-6,
          f"ΣRx={sum_h:.3e} N，ΣRx/Pe={abs(sum_h) / PE:.2e}")


# ---------------------------------------------------------------- G3 折减闭式
def g3() -> None:
    print("\nG3 折减闭式 κ：单跨三档（直线 e=1.2 / e=0.6 / 抛物 F=1.2）")
    cases = (
        ("直线 e=1.2", "LINE", 0.0, 1.2),
        ("直线 e=0.6", "LINE", 0.0, 0.6),
        ("抛物 F=1.2", "PARA", 1.2, 0.0),
    )
    for name, prof, f_sag, e_end in cases:
        tag = f"g3_{prof}_{e_end:g}_{f_sag:g}"
        _, _ = make(1, "EQUIV", 0.0, f_sag, e_end, tag + "_e")
        _, _ = make(1, "TENDON", AP, f_sag, e_end, tag + "_t")
        re_ = run(OUT / f"{tag}_e.dat")
        rt = run(OUT / f"{tag}_t.dat")
        k_cl = kappa_closed(AP, EP, prof, e_end if prof == "LINE" else f_sag)

        m = mid_node(1)
        vue = float(re_["nodes"][m]["v"])
        vut = float(rt["nodes"][m]["v"])
        ratio = vut / vue if vue else float("nan")
        n_t = sorted(cable_forces(rt))[len(cable_forces(rt)) // 2]
        check(f"G3 {name} 筋力比 = κ 闭式（rel<1e-3）",
              rel(n_t / PE, k_cl) < 1e-3,
              f"N/Pe={n_t / PE:.6f} κ={k_cl:.6f} rel={rel(n_t / PE, k_cl):.2e}")
        # 位移比：直线束严格 = κ；抛物束的筋力沿程非均匀（端部 0），位移是
        # w(x)∝N(x)·e''(x) 的加权积分，与中位筋力比允许 1% 的分布差。
        tol_v = 1e-3 if prof == "LINE" else 1e-2
        check(f"G3 {name} 位移比 = κ 闭式（rel<{tol_v:g}）",
              rel(ratio, k_cl) < tol_v,
              f"κ_fem={ratio:.6f} κ_closed={k_cl:.6f} rel={rel(ratio, k_cl):.2e}")


# ---------------------------------------------------------------- G4 三跨连续
def g4() -> None:
    print("\nG4 三跨连续 3×30m（每跨抛物束 F=1.2）：位移 + 中支座次内力")
    _, _ = make(NSPAN, "EQUIV", 0.0, 1.2, 0.0, "g4_e")
    _, _ = make(NSPAN, "TENDON", AP, 1.2, 0.0, "g4_t")
    re_ = run(OUT / "g4_e.dat")
    rt = run(OUT / "g4_t.dat")
    k_cl = kappa_closed(AP, EP, "PARA", 1.2)

    # 全桥最大挠度（边跨跨中）：三跨多束轴向串接 + 超静定次内力会让比值偏离
    # 单跨闭式约 0.5%，故阈值 1e-2 并如实登记（不是实现误差，见报告口径 8）。
    vs = {n: (float(re_["nodes"][n]["v"]), float(rt["nodes"][n]["v"]))
          for n in re_["nodes"] if n in rt["nodes"]}
    n_max = max(vs, key=lambda n: abs(vs[n][0]))
    v_e, v_t = vs[n_max]
    check("G4 全桥最大挠度比 ≈ κ 闭式（rel<1e-2）", rel(v_t / v_e, k_cl) < 1e-2,
          f"节点 {n_max} v_E={v_e:.6e} v_T={v_t:.6e} 比值={v_t / v_e:.6f} "
          f"κ={k_cl:.6f} rel={rel(v_t / v_e, k_cl):.2e}")

    # 中支座（第一跨右端）弯矩，取 i 端（同一节点两侧 M2/M1 定义不同，只用 M1）
    e_sup = NELEM // NSPAN + 1
    me = float(re_["elements"][e_sup]["M1"])
    mt = float(rt["elements"][e_sup]["M1"])
    check("G4 中支座弯矩比 ≈ κ 闭式（rel<1e-2）", rel(mt / me, k_cl) < 1e-2,
          f"M_E={me:.6e} M_T={mt:.6e} 比值={mt / me:.6f} κ={k_cl:.6f} "
          f"rel={rel(mt / me, k_cl):.2e}")

    # 中跨跨中挠度绝对值只有边跨的 8%，比值在近零处不可用 —— 改判绝对偏差。
    m_mid = NELEM // 2 + 1
    dev = abs(vs[m_mid][1] - vs[m_mid][0] * k_cl)
    check("G4 中跨跨中挠度绝对偏差 < 2% 全桥最大挠度", dev < 0.02 * abs(v_e),
          f"v_E={vs[m_mid][0]:.5e} v_T={vs[m_mid][1]:.5e} "
          f"|v_T-κ·v_E|={dev:.3e} / {abs(v_e):.3e} = {dev/abs(v_e)*100:.2f}%")

    # 三跨每跨各有独立束，锚固节点不同 -> 筋力差 1.9%（跨间轴向协调）
    n_t = sorted(cable_forces(rt))
    check("G4 三跨筋力同量级（极差/均值<2.5e-2）",
          (n_t[-1] - n_t[0]) / n_t[len(n_t) // 2] < 2.5e-2,
          f"min={n_t[0]:.6e} max={n_t[-1]:.6e} "
          f"极差/均值={(n_t[-1]-n_t[0])/n_t[len(n_t)//2]:.3e}")


# ---------------------------------------------------------------- G5 口径表
def g5() -> dict[str, tuple[float, float]]:
    print("\nG5 工程口径：Ap 三档的协同折减（直线 e=1.2）")
    rows = {}
    for ap in (0.003, 0.010, 0.030):
        tag = f"g5_{ap:g}"
        if not (OUT / f"{tag}_e.dat").is_file():
            make(1, "EQUIV", 0.0, 0.0, 1.2, tag + "_e")
            make(1, "TENDON", ap, 0.0, 1.2, tag + "_t")
        re_ = run(OUT / f"{tag}_e.dat")
        rt = run(OUT / f"{tag}_t.dat")
        k_fem = float(rt["nodes"][mid_node(1)]["v"]) / float(re_["nodes"][mid_node(1)]["v"])
        k_cl = kappa_closed(ap, EP, "LINE", 1.2)
        rows[ap] = (k_fem, k_cl)
        print(f"    Ap={ap:5.3f} m²  κ_fem={k_fem:.6f}  κ_闭式={k_cl:.6f}  "
              f"EQUIV 偏大 {(1/k_fem-1)*100:5.2f}%  "
              f"rel={rel(k_fem, k_cl):.2e}")
    ok = all(rel(v[0], v[1]) < 1e-3 for v in rows.values())
    check("G5 三档 Ap 全部落在闭式（rel<1e-3）", ok,
          " | ".join(f"Ap={a:g}:rel={rel(v[0], v[1]):.1e}" for a, v in rows.items()))
    return rows


# ---------------------------------------------------------------- 报告
def report(g5_rows: dict[str, tuple[float, float]]) -> None:
    buf: list[str] = []
    n_ok = sum(1 for _, ok, _ in PASS if ok)
    buf.append("RC 预应力 TENDON 方式验证报告（G 段）")
    buf.append("=" * 78)
    buf.append(f"C50 箱形截面 h={H} b={B} tw={TW} tf={TF}  "
               f"A={SEC_A:.6f} m²  I={SEC_I:.6f} m⁴")
    buf.append(f"Pe={PE/1e3:.0f} kN  Ap={AP*1e4:.1f} cm²  Ep={EP:.3e} Pa  "
               f"AE={AE:.4e} N  EI={EI:.4e} N·m²")
    buf.append("")
    buf.append("口径与边界（读结论前必读）")
    buf.append("=" * 78)
    buf.append("1. TENDON 是本程序内核的实现方式（CABLE 筋单元 + RIGID_PIN 销接")
    buf.append("   刚臂，istrn=Pe/(Ep*Ap)），不是 Midas 的钢束单元，也不等于任何")
    buf.append("   商业软件的 tendon 口径。本轮验的是「本程序 TENDON 装配是否正确、")
    buf.append("   与 EQUIV 的差异有多大」，不是「TENDON 与 Midas 对拍」。")
    buf.append("2. G1 是装配正确性的硬判据：Ap→0 时筋对位移不敏感、筋力恒为 Pe，")
    buf.append("   TENDON 必须逐值退回已被 ANSYS 与闭式锁定的 EQUIV 解。")
    buf.append("3. G3/G4 的 κ 是**跑之前写死的解析式**")
    buf.append("   κ = 1/(1 + (Ap*Ep/E)*(1/A + <e²>/(I*L)))，不是从内核结果拟合的")
    buf.append("   经验系数。⟨e²⟩：直线=e²；抛物线=16F²/30。")
    buf.append("4. κ 的两项物理含义不同：1/A 项 = 梁轴向压缩，正是规范 σl4（弹性")
    buf.append("   压缩损失）的物理来源；<e²>/I 项 = 截面转角使偏心筋端纵向移动的")
    buf.append("   几何项，JTG 3362 的 σl4 公式里**没有**这一项。实测直线 e=1.2 时")
    buf.append("   弯曲项是轴压项的 2.17 倍 —— 即 TENDON 相对 EQUIV 的折减主要来自")
    buf.append("   弯曲几何，不是弹性压缩损失。")
    buf.append("5. 因此 TENDON 不能直接替代「按规范扣了 σl4 的 Pe」：EQUIV 的 Pe 若")
    buf.append("   已含 σl4，则 TENDON 会再折一次 κ，属二次计入（RC-P3）。要做规范")
    buf.append("   口径的成桥态，仍走 EQUIV + PrestressLoss2D 六项分项；TENDON 的")
    buf.append("   用途是量化「筋-混凝土协同」的量级与方向，不是规范验算值。")
    buf.append("6. 线性分析下的 TENDON 是「带初应变的轴向杆 + 销接刚臂」的线性装配，")
    buf.append("   不做索松弛判断、不含几何非线性、不含摩阻/锚固/松弛分项损失。")
    buf.append("7. TENDON 目前只在 2D 通道（BridgeSpec + example_mixed.exe）；")
    buf.append("   3D 通道没有对应契约，本轮不涉及。")
    buf.append("8. κ 的严格成立条件是「单跨、单束、静定」。抛物束（筋力沿程非均匀，")
    buf.append("   位移是 w(x)∝N(x)·e''(x) 的加权积分）偏离筋力比 0.8%；三跨连续梁")
    buf.append("   （多束轴向串接 + 超静定次内力）偏离 0.5%。这两类偏离是物理耦合，")
    buf.append("   不是实现误差 —— 实现精度的证据是单跨直线束的 3e-5。")
    buf.append("9. 边界力口径不同：EQUIV 在简支单跨把轴向压力传给支座（一端锚固于")
    buf.append("   支座的构造，支座水平反力 = Pe）；TENDON 两端自锚，水平反力 ≈ 0。")
    buf.append("   关心支座水平反力时两者不可混用；位移与梁内力在 G1 极限下逐值一致。")
    buf.append("")
    buf.append("G5 协同折减表（单跨 30m 直线偏心 e=1.2，κ = TENDON/EQUIV）")
    buf.append("-" * 78)
    buf.append(f"{'Ap(m²)':>10}{'ApEp/AE':>12}{'κ_fem':>10}{'κ_闭式':>10}"
               f"{'rel':>10}{'EQUIV偏大':>12}")
    for ap, (kf, kc) in g5_rows.items():
        buf.append(f"{ap:10.3f}{ap*EP/AE:12.3e}{kf:10.6f}{kc:10.6f}"
                   f"{rel(kf, kc):10.1e}{(1/kf-1)*100:11.2f}%")
    buf.append("")
    buf.append("判据明细")
    buf.append("-" * 78)
    for name, ok, detail in PASS:
        buf.append(f"[{'PASS' if ok else 'FAIL'}] {name}"
                   + (f"  |  {detail}" if detail else ""))
    buf.append("")
    buf.append(f"合计 {n_ok}/{len(PASS)} 通过")
    REPORT.write_bytes((("\n".join(buf)) + "\n").replace("\r\n", "\n").encode("utf-8"))
    print(f"\n报告已写入 {REPORT}（{n_ok}/{len(PASS)}）")


def main() -> int:
    print(f"内核：{EXE}")
    g0()
    g1()
    g2()
    g3()
    g4()
    rows = g5()
    report(rows)
    return 0 if all(ok for _, ok, _ in PASS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
