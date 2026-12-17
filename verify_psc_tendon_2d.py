"""阶段 2 预应力混凝土主线：2D METHOD=TENDON 静力协同入产品链守卫。"""

from __future__ import annotations

import math
import tempfile

from console_utf8 import setup_console
setup_console()

from bridge_spec import Prestress2D, PrestressLoss2D, build_beam_bridge
from solve_2d import Solve2DResult, solve_2d, static_solver_available
from report_2d import build_2d_document
import psc_tendon_2d as P

PASS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    PASS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


E = 3.45e10
H, B, TW, TF = 2.0, 8.0, 0.30, 0.25
SEC_A = B * H - (B - 2 * TW) * (H - 2 * TF)
SEC_I = B * H**3 / 12 - (B - 2 * TW) * (H - 2 * TF) ** 3 / 12
EP, AP, PE, SPAN = 1.95e11, 0.01, 3.0e6, 30.0
ZERO_LOSS = dict(sigma_con=1395e6, Ep=EP, Ec=E, fpk=1860e6,
                 mu=0.0, k=0.0, theta=0.0, x=0.0, delta_l=0.0, l=SPAN,
                 t1=0.0, t2=0.0, sigma_pc4=0.0, sigma_pc6=0.0,
                 psi=0.0, zeta=0.3, eps_cs=0.0, phi=0.0, rho=0.0,
                 rho_ps=1.0, post=True, rebar=False)


def model(nspan: int, tendon: bool = True):
    nelem = 30 * nspan
    m = build_beam_bridge(
        span=SPAN * nspan, n_spans=nspan, n_elem=nelem,
        shape="box", h=H, b=B, tw=TW, tf=TF,
        material="混凝土 C50", udl_kN=0.0, gravity=0.0)
    if tendon:
        m.prestress_losses = {1: PrestressLoss2D(**ZERO_LOSS)}
        per = nelem // nspan
        m.prestresses = [
            Prestress2D(id=k + 1,
                        elems=list(range(k * per + 1, (k + 1) * per + 1)),
                        P=PE, F=0.0, E1=1.2, E2=1.2, loss_ref=1,
                        method="TENDON", Ap=AP, Ep=EP)
            for k in range(nspan)]
    return m


def rel(a: float, b: float) -> float:
    return abs(a - b) / max(abs(a), abs(b), 1.0)


def offline_checks() -> None:
    check("空筋力返回 no_tendon_output",
          P.analyze({}).get("status") == "no_tendon_output")
    check("缺 N2 返回 invalid",
          P.analyze({1: {"N1": 1.0}}).get("status") == "invalid")
    bad = Solve2DResult()
    check("新结果默认 not_requested 且无表",
          bad.tendon.get("status") == "not_requested"
          and bad.tendon_tables() == {})


def main() -> int:
    if not static_solver_available():
        print("  [跳过] 2D 静态内核未编译；只跑口径层离线负例")
        offline_checks()
        failed = [n for n, ok, _ in PASS if not ok]
        print(f"\n{len(PASS) - len(failed)}/{len(PASS)} 通过")
        return 1 if failed else 0
    with tempfile.TemporaryDirectory(prefix="bs_psc_tendon_") as td:
        # 单跨闭式：κ = 1/[1+(Ap·Ep/E)(1/A+e²/I)]；内核自动筋参与变形，
        # 所以筋力从初始 PE 折减到 κ·PE。
        m1 = model(1)
        r1 = solve_2d(m1, out_dir=td + "/single", dat_name="single.dat")
        kappa = 1.0 / (1.0 + (AP * EP / E) * (1.0 / SEC_A + 1.2**2 / SEC_I))
        expected = PE * kappa
        check("单跨 TENDON 协同状态 ok", r1.tendon.get("status") == "ok")
        check("自动筋单元不再混入 final_beam", len(r1.final_beam) == 60,
              f"{len(r1.final_beam)} 行")
        check("筋单元数量与离散一致", r1.tendon.get("n_tendon_elems") == 30
              and len(r1.tendon_tables().get("psc_tendon_table", {}).get("rows", [])) == 30)
        check("协同筋力命中独立闭式 κ·Pe",
              rel(r1.tendon["force_median_N"], expected) < 1e-4,
              f"{r1.tendon['force_median_N']:.6g} vs {expected:.6g} "
              f"rel={rel(r1.tendon['force_median_N'], expected):.2e}")
        check("筋力体内沿程均匀（去首末两段极差/中位<3e-3）",
              r1.tendon["force_interior_spread_rel"] < 3e-3,
              f"inside={r1.tendon['force_interior_spread_rel']:.2e} "
              f"all={r1.tendon['force_spread_rel']:.2e}")
        # 取每根梁 i 端，与其相邻同号自动筋中位比较；同心直线束下局部
        # 梁轴压与筋拉力大小相同（两个独立输出通道互校）。
        beam_i = sorted(v["N"] for (eid, end), v in r1.final_beam.items() if end == "i")
        check("梁轴压与筋力自平衡（局部中位相对差<1e-4）",
              rel(abs(beam_i[len(beam_i)//2]), r1.tendon["force_median_N"]) < 1e-4,
              f"beam={beam_i[len(beam_i)//2]:.6g}")
        check("协同状态明确不等于时效/阶段分析",
              r1.tendon["static_linear"] is True
              and r1.tendon["collaborative"] is True
              and r1.tendon["time_dependent"] is False
              and r1.tendon["staged"] is False)

        rep = build_2d_document(r1, m1)
        heads = [b.get("text") for b in rep.blocks if b.get("type") == "h1"]
        check("计算书包自动筋协同章与同源表",
              any("METHOD=TENDON" in str(h) for h in heads)
              and "psc_tendon_table" in rep.tables)
        note = rep.tables["psc_tendon_table"]["note"]
        check("计算书表注写明非完整阶段/规范验算",
              "不是完整施工阶段时变分析" in note
              and "不构成预应力" in note)

        # 三跨连续梁：90 原始梁 → 180 梁端行；不得因每跨自动筋再多出 180 行。
        m3 = model(3)
        r3 = solve_2d(m3, out_dir=td + "/three", dat_name="three.dat")
        original_ids = {e.id for e in m3.elements}
        check("三跨连续梁 final_beam 仅含 90 根原始梁的两端",
              len(r3.final_beam) == 180
              and {k[0] for k in r3.final_beam} == original_ids)
        check("三跨筋单元独立保存 90 个",
              r3.tendon.get("n_tendon_elems") == 90)
        combo_ids = {key[0] for combo in r3.combinations() for key in combo.rows}
        check("组合层不读取自动筋单元 ID",
              not (combo_ids - original_ids) and combo_ids == original_ids)
        check("结果摘要含筋单元计数",
              r3.to_dict()["n_tendon_elems"] == 90)

        # 默认无 TENDON 模型零新增章节。
        plain = solve_2d(model(1, tendon=False), out_dir=td + "/plain",
                         dat_name="plain.dat")
        check("无 TENDON 模型状态 not_requested",
              plain.tendon.get("status") == "not_requested")
        prep = build_2d_document(plain, model(1, tendon=False))
        check("默认报告不出现 TENDON 章",
              "psc_tendon_table" not in prep.tables)

    # 口径层负例不抛、不补零。
    offline_checks()

    failed = [n for n, ok, _ in PASS if not ok]
    print(f"\n{len(PASS) - len(failed)}/{len(PASS)} 通过")
    if failed: print("失败项：" + "、".join(failed))
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
