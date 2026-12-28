"""阶段 2 预应力混凝土主线：2D METHOD=TENDON 静力协同入产品链守卫。"""

from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
if str(_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_ROOT))
del _sys, _Path, _ROOT
import math
import tempfile

from console_utf8 import setup_console
setup_console()

from bridge_spec import Prestress2D, PrestressLoss2D, build_beam_bridge
from solve_2d import Solve2DResult, solve_2d, static_solver_available
from report_2d import build_2d_document
import psc_tendon_2d as P
import workbench_config as wc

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


def _psc_model(nspan: int = 1, nelem: int = 2, *, ap: float = AP,
               ep: float = EP, fpk: float = 1860e6, e: float = 0.0,
               f: float = 0.0, profile: list[float] | None = None):
    """离线小模型：只用于验证 2D TENDON PSC 分组/几何/负例口径。"""
    span = 20.0 * nspan
    m = build_beam_bridge(
        span=span, n_spans=nspan, n_elem=nelem,
        shape="box", h=H, b=B, tw=TW, tf=TF,
        material="混凝土 C50", udl_kN=0.0, gravity=0.0)
    m.prestress_losses = {1: PrestressLoss2D(**{
        **ZERO_LOSS, "sigma_con": 1395e6, "Ep": ep, "fpk": fpk, "l": span})}
    # build_beam_bridge 会把单元数下限钳到 4，按实际网格分跨建束。
    nelem_actual = len(m.elements)
    per = nelem_actual // nspan
    ps_list = []
    for k in range(nspan):
        ps = Prestress2D(
            id=k + 1, elems=list(range(k * per + 1, (k + 1) * per + 1)),
            P=PE, F=f, E1=e, E2=e, loss_ref=1, method="TENDON",
            Ap=ap, Ep=ep)
        if profile is not None and k == 0:
            ps.profile = list(profile)
        ps_list.append(ps)
    m.prestresses = ps_list
    return m


def _force_state(forces: dict[int, float]) -> dict:
    return {
        "status": "ok",
        "forces": {
            int(k): {"N1": float(v), "N2": float(v), "mean": float(v),
                     "variation": 0.0}
            for k, v in forces.items()
        },
        "rows": [],
    }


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
          and bad.tendon_psc.get("status") == "not_requested"
          and bad.tendon_tables() == {})

    # 2D TENDON PSC：同束筋力 -> 中位代表应力、0.75fpk 与伸长量积分。
    m = _psc_model(nelem=4, e=0.0, ap=1400e-6)
    st0 = _force_state({1: 0.80e6, 2: 0.90e6, 3: 1.00e6, 4: 1.10e6})
    psc0 = P.evaluate_psc(m, st0)
    tab0 = P.psc_table(psc0)
    row0 = (psc0.get("rows") or [[""]])[0]
    elong_want = 0.5 * (0.80e6 + 1.10e6) * 20.0 / (1400e-6 * EP) * 1000.0
    check("2D TENDON PSC 离线表状态与行",
          psc0.get("status") == "ok" and tab0 is not None
          and row0[:2] == ["1", "4"] and row0[2] == "1400"
          and row0[3] == "3000.0" and row0[5] == "714.29"
          and row0[4] == "1000.0" and row0[6] == "1395.0"
          and row0[7] == "20.000", str(row0)[:140])
    check("2D TENDON PSC 伸长量按同批端力积分",
          row0[8] == f"{elong_want:.2f}" and row0[9] == "信息性通过",
          f"{row0[8]} vs {elong_want:.2f} mm")
    check("2D TENDON PSC 表头与非规范边界声明",
          tab0 is not None and len(tab0["headers"]) == 10
          and "不是 Midas PSC" in tab0["note"]
          and "Ap=0" in tab0["note"])
    check("2D TENDON PSC 非 ok 状态不出表",
          P.psc_table(P.evaluate_psc(m, {"status": "not_requested"})) is None
          and P.psc_table(P.evaluate_psc(m, {"status": "no_tendon_output"})) is None)

    # 线形几何：折线控制点与抛物线偏心都影响筋段长度；与内核同式重建。
    prof = [0.0, 0.2, 0.1, 0.15, 0.0]
    mp = _psc_model(nelem=4, e=0.0, profile=prof)
    pscp = P.evaluate_psc(mp, st0)
    l_profile = sum(math.hypot(5.0, prof[k + 1] - prof[k])
                    for k in range(len(prof) - 1))
    check("2D TENDON PSC 控制点 PROFILE 筋段长度同式",
          pscp.get("status") == "ok"
          and abs(float(pscp["rows"][0][7]) - l_profile) < 5e-4,
          f"{pscp.get('rows', [['']])[0][7]} vs {l_profile:.4f}")
    mf = _psc_model(nelem=4, e=0.0, f=-0.5)
    # 4 段 5 点抛物线 e(xi)=4F·xi(1-xi)，按与内核相同的偏移点求折线长。
    pts = []
    for k in range(5):
        xi = k / 4.0
        ev = 4.0 * (-0.5) * xi * (1.0 - xi)
        pts.append((5.0 * k, -ev))
    l_curve = sum(math.hypot(pts[k + 1][0] - pts[k][0], pts[k + 1][1] - pts[k][1])
                  for k in range(4))
    fcs = _force_state({k: 1.0e6 for k in range(1, 5)})
    pscf = P.evaluate_psc(mf, fcs)
    check("2D TENDON PSC 抛物线 E1/E2/F 筋段长度同式",
          pscf.get("status") == "ok"
          and abs(float(pscf["rows"][0][7]) - l_curve) < 5e-4,
          f"{pscf.get('rows', [['']])[0][7]} vs {l_curve:.4f}")

    # 多束：只给 TENDON 束建筋；按内核创建顺序分组，不把 EQUIV 混入。
    m3 = _psc_model(nspan=3, nelem=6, ap=1400e-6, e=0.0)
    eq = Prestress2D(id=2, elems=[3, 4], P=PE, F=0.0, E1=0.0, E2=0.0,
                     loss_ref=1, method="EQUIV")
    m3.prestresses[0].elems = [1, 2]
    m3.prestresses[1].id = 3
    m3.prestresses[1].elems = [3, 4]
    m3.prestresses[2].id = 4
    m3.prestresses[2].elems = [5, 6]
    m3.prestresses = [m3.prestresses[0], eq, m3.prestresses[1], m3.prestresses[2]]
    # 真实内核自动筋编号带 RIGID_PIN 间隔，离线用稀疏编号模拟排序分组。
    st3 = _force_state({301: 3.0e6, 101: 1.0e6, 201: 2.0e6,
                        102: 1.0e6, 202: 2.0e6, 302: 3.0e6})
    psc3 = P.evaluate_psc(m3, st3)
    r3 = psc3.get("rows") or []
    check("2D TENDON PSC 多束按内核顺序分组且跳过 EQUIV",
          psc3.get("status") == "ok" and [x[0] for x in r3] == ["1", "3", "4"]
          and [x[4] for x in r3] == ["1000.0", "2000.0", "3000.0"])
    miss = _force_state({101: 1.0e6, 201: 2.0e6, 202: 2.0e6, 301: 3.0e6, 302: 3.0e6})
    psc_bad = P.evaluate_psc(m3, miss)
    check("2D TENDON PSC 筋单元数不符拒绝猜测",
          psc_bad.get("status") == "bad_mapping" and P.psc_table(psc_bad) is None,
          str(psc_bad.get("reason"))[:80])

    ma0 = _psc_model(nelem=4, ap=0.0)
    r_a0 = (P.evaluate_psc(ma0, st0).get("rows") or [[""]])[0]
    check("2D TENDON PSC 缺 Ap 写未给 Ap",
          r_a0[-1] == "未做：未给 Ap" and r_a0[2] == "—" and r_a0[5] == "—"
          and r_a0[8] == "—")
    mflow = _psc_model(nelem=4, ap=1400e-6, fpk=300e6)
    r_low = (P.evaluate_psc(mflow, st0).get("rows") or [[""]])[0]
    check("2D TENDON PSC 超 0.75fpk 标信息性超限",
          r_low[6] == "225.0" and r_low[9] == "信息性超限")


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
        sig_want = PE * kappa / AP / 1e6
        elong_live = (sum(v["mean"] for v in r1.tendon["forces"].values())
                      * (SPAN / 30.0) / (AP * EP) * 1000.0)
        psc1 = r1.tendon_psc
        ptab1 = r1.tendon_tables().get("tendon_psc_table")
        prow = (ptab1 or {}).get("rows", [[""]])[0]
        check("真实 TENDON 派生 PSC 信息表",
              psc1.get("status") == "ok" and ptab1 is not None
              and len(ptab1.get("rows") or []) == 1,
              str(psc1.get("status")))
        check("2D TENDON PSC σpe / 0.75fpk 与实测筋力同源",
              prow[0] == "1" and prow[1] == "30" and prow[2] == "10000"
              and abs(float(prow[5]) - sig_want) < 0.02
              and prow[6] == "1395.0" and prow[7] == "30.000"
              and prow[9] == "信息性通过", str(prow)[:150])
        check("2D TENDON PSC 伸长量与端力积分同源",
              abs(float(prow[8]) - elong_live) < 0.02,
              f"{prow[8]} vs {elong_live:.2f} mm")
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
              and "psc_tendon_table" in rep.tables
              and "tendon_psc_table" in rep.tables)
        note = rep.tables["psc_tendon_table"]["note"]
        check("计算书表注写明非完整阶段/规范验算",
              "不是完整施工阶段时变分析" in note
              and "不构成预应力" in note)
        check("计算书 PSC 信息表表注与边界",
              "不是 Midas PSC" in rep.tables["tendon_psc_table"]["note"]
              and any("不是 Midas PSC" in str(b.get("text", ""))
                      for b in rep.blocks if b.get("type") == "note"))
        tabs1 = wc.collect_advanced_tables(r1, m1, is_3d=False)
        grouped1 = wc.group_tables(tabs1)
        check("工作台高级结果显示 TENDON 筋力与 PSC 信息表",
              {"psc_tendon_table", "tendon_psc_table"} <= set(tabs1)
              and {"psc_tendon_table", "tendon_psc_table"}
              <= set(grouped1.get("钢束 / PSC", [])))

        # 曲线偏心束：筋段折线长度随抛物线增大，与内核按同一线形离散一致。
        mcur = model(1)
        ps_cur = mcur.prestresses[0]
        ps_cur.F, ps_cur.E1, ps_cur.E2 = -0.5, 0.0, 0.0
        rcur = solve_2d(mcur, out_dir=td + "/curved", dat_name="curved.dat")
        nodes_cur = {n.id: (n.x, n.y) for n in mcur.nodes}
        elems_cur = {e.id: e for e in mcur.elements}
        chain_cur = []
        for i, eid in enumerate(ps_cur.elems):
            e = elems_cur[eid]
            chain_cur = [e.n1, e.n2] if i == 0 else chain_cur + [e.n2]
        p0, p1 = nodes_cur[chain_cur[0]], nodes_cur[chain_cur[-1]]
        lspan = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        tx, ty = (p1[0] - p0[0]) / lspan, (p1[1] - p0[1]) / lspan
        nx, ny = -ty, tx
        cpts = []
        for nid in chain_cur:
            bx, by = nodes_cur[nid]
            s = max(0.0, min(lspan, (bx - p0[0]) * tx + (by - p0[1]) * ty))
            xi = s / lspan
            ev = 4.0 * ps_cur.F * xi * (1.0 - xi)
            cpts.append((bx - ev * nx, by - ev * ny))
        clen = sum(math.hypot(cpts[k + 1][0] - cpts[k][0],
                              cpts[k + 1][1] - cpts[k][1])
                   for k in range(len(cpts) - 1))
        crow = ((rcur.tendon_tables().get("tendon_psc_table") or {})
                .get("rows") or [[""]])[0]
        check("真实曲线 TENDON PSC 束长按离散筋段重建",
              rcur.tendon_psc.get("status") == "ok" and clen > SPAN
              and abs(float(crow[7]) - clen) < 5e-4,
              f"{crow[7]} vs {clen:.4f} m")

        # 三跨连续梁：90 原始梁 → 180 梁端行；不得因每跨自动筋再多出 180 行。
        m3 = model(3)
        r3 = solve_2d(m3, out_dir=td + "/three", dat_name="three.dat")
        original_ids = {e.id for e in m3.elements}
        check("三跨连续梁 final_beam 仅含 90 根原始梁的两端",
              len(r3.final_beam) == 180
              and {k[0] for k in r3.final_beam} == original_ids)
        check("三跨筋单元独立保存 90 个",
              r3.tendon.get("n_tendon_elems") == 90)
        psc3 = r3.tendon_psc
        prow3 = (r3.tendon_tables().get("tendon_psc_table") or {}).get("rows") or []
        check("三跨 TENDON PSC 每跨一束且束长 30 m",
              psc3.get("status") == "ok" and len(prow3) == 3
              and [r[0] for r in prow3] == ["1", "2", "3"]
              and all(r[7] == "30.000" for r in prow3)
              and all(r[9] == "信息性通过" for r in prow3),
              str([r[0] for r in prow3]))
        combo_ids = {key[0] for combo in r3.combinations() for key in combo.rows}
        check("组合层不读取自动筋单元 ID",
              not (combo_ids - original_ids) and combo_ids == original_ids)
        check("结果摘要含筋单元计数",
              r3.to_dict()["n_tendon_elems"] == 90)

        # 默认无 TENDON 模型零新增章节。
        plain = solve_2d(model(1, tendon=False), out_dir=td + "/plain",
                         dat_name="plain.dat")
        check("无 TENDON 模型状态 not_requested",
              plain.tendon.get("status") == "not_requested"
              and plain.tendon_psc.get("status") == "not_requested")
        prep = build_2d_document(plain, model(1, tendon=False))
        check("默认报告不出现 TENDON 章",
              "psc_tendon_table" not in prep.tables
              and "tendon_psc_table" not in prep.tables)

    # 口径层负例不抛、不补零。
    offline_checks()

    failed = [n for n, ok, _ in PASS if not ok]
    print(f"\n{len(PASS) - len(failed)}/{len(PASS)} 通过")
    if failed: print("失败项：" + "、".join(failed))
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
