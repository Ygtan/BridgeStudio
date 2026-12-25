"""2D TENDON 协同主/次弯矩分离与 B 类 PSC 裂缝宽度守卫（离线，不注册 CI 外依赖）。

覆盖：
1. 静定梁 M_p2 ≈ 0、两跨连续梁 M_p2 ≠ 0，逐梁端 M_r = M_1 + M_p2；
2. EQUIV/阶段/无束的显式拒绝与 not_supported 口径；
3. JTG 3362 §6.4.4-11 / 6.4.4-12 / 6.4.4-5 / 6.4.3 / 表 6.4.2 公式独立复算、
   按束种选列、缺参整章拒绝、未消压 W_cr=0；
4. solve_2d 端到端（psc_secondary / crack_width opt-in）与 HTML 默认零污染。
"""
from __future__ import annotations

import math
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from console_utf8 import setup_console
setup_console()

import crack_width_3362 as cw
import export_html
import psc_secondary_2d as ps2
from bridge_spec import (BridgeSpec, Lane2D, Prestress2D, PrestressLoss2D,
                         RebarSpec2D, Stage2D, StagePrestressDef,
                         build_beam_bridge)
from solve_2d import solve_2d, static_solver_available

PASS: list[tuple[str, bool]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    PASS.append((name, bool(ok)))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


E, EP, AP, PE = 3.45e10, 1.95e11, 0.01, 3.0e6
ZERO_LOSS = dict(sigma_con=1395e6, Ep=EP, Ec=E, fpk=1860e6,
                 mu=0.0, k=0.0, theta=0.0, x=0.0, delta_l=0.0, l=40.0,
                 t1=0.0, t2=0.0, sigma_pc4=0.0, sigma_pc6=0.0,
                 psi=0.0, zeta=0.3, eps_cs=0.0, phi=0.0, rho=0.0,
                 rho_ps=1.0, post=True, rebar=False)


def _model(nspan: int, *, method: str = "TENDON", e: float = 0.8,
           lane: bool = True, staged: bool = False, add_rebar: bool = False,
           psc_crack: dict | None = None, exposure: str = "I"):
    span, nelem = 20.0, 4
    m = build_beam_bridge(span=span * nspan, n_spans=nspan, n_elem=nelem,
                          shape="box", h=2.0, b=8.0, tw=0.3, tf=0.25,
                          material="混凝土 C50", udl_kN=0.0, gravity=0.0,
                          lane=lane, staged=staged, q2_kN=5.0 if staged else 0.0)
    if lane:
        m.lanes = [Lane2D(nodes=[n.id for n in m.nodes])]
    if method != "NONE":
        m.prestress_losses = {1: PrestressLoss2D(**{**ZERO_LOSS, "l": span})}
        per = len(m.elements) // nspan
        m.prestresses = [
            Prestress2D(id=k + 1,
                        elems=list(range(k * per + 1, (k + 1) * per + 1)),
                        P=PE, F=0.0, E1=e, E2=e, loss_ref=1,
                        method=method, Ap=AP, Ep=EP)
            for k in range(nspan)]
    if add_rebar:
        for t in m.elem_types:
            t.rebar = RebarSpec2D(
                h=2000, b=8000, As=8000, bf=0, hf=0, as_=100,
                Asp=0, asp=100, Asv=0, sv=200,
                grade_rebar="HRB400", grade_stirrup="HRB400",
                bar_diameter=25, cover=40, exposure_class=exposure,
                psc_crack=psc_crack)
    return m


def _psc_default():
    return {"Ap": 10000.0, "Ep": 195000.0, "Np0": 2.9e6, "ep": 500.0,
            "prestress_type": "strand", "gamma_f": 0.0}


def main() -> int:
    if not static_solver_available():
        print("2D 内核不可用，跳过 M_p2 / B 类 PSC 端到端守卫")
        return 0

    # ① 次内力分离：静定 vs 超静定
    with tempfile.TemporaryDirectory() as td:
        d1 = ps2.evaluate(_model(1, lane=False), out_dir=td)
        d2 = ps2.evaluate(_model(2, lane=False), out_dir=td)
    check("静定梁分离状态 ok", d1["status"] == "ok", d1.get("reason", ""))
    check("两跨连续梁分离状态 ok", d2["status"] == "ok", d2.get("reason", ""))
    scale1 = max(abs(r["Mr_Nm"]) for r in d1["rows"])
    rel1 = d1["max_abs_mp2_Nm"] / scale1
    check("静定梁 M_p2 数值为零（相对 <1e-6）", rel1 < 1e-6, f"rel={rel1:.3e}")
    check("两跨连续梁 M_p2 显著非零（>1000 kN·m）",
          d2["max_abs_mp2_Nm"] > 1e6,
          f"max|M_p2|={d2['max_abs_mp2_Nm']/1e3:.1f} kN·m")
    check("逐梁端满足 M_r = M_1 + M_p2",
          all(abs(r["Mr_Nm"] - r["M1_Nm"] - r["Mp2_Nm"]) < 1e-6
              for d in (d1, d2) for r in d["rows"]))
    check("协同束力 N_p 非张拉端 P（真跑协同）",
          all(abs(t["N_p_N"] - PE) > 1e3 for t in d2["tendons"]),
          f"N_p={d2['tendons'][0]['N_p_N']:.1f} N vs P={PE:.0f} N")
    check("两跨连续梁存在两张表（次弯矩 + 协同束力）",
          set(d2["tables"]) == {"psc_secondary_moment_table",
                                "psc_tendon_force_table"})

    # ② 拒绝口径
    staged_model = _model(1, lane=False)
    staged_model.stages = [Stage2D(id=1, prestresses=[
        StagePrestressDef(elems=list(range(1, len(staged_model.elements) + 1)),
                          P=PE, E1=0.8, E2=0.8)])]
    with tempfile.TemporaryDirectory() as td:
        eq = ps2.evaluate(_model(1, method="EQUIV", lane=False), out_dir=td)
        none = ps2.evaluate(_model(1, method="NONE", lane=False), out_dir=td)
        st = ps2.evaluate(staged_model, out_dir=td)
    check("EQUIV 束次弯矩分离 not_supported",
          eq["status"] == "not_supported" and "METHOD=TENDON" in eq["reason"])
    check("无预应力束 not_applicable", none["status"] == "not_applicable")
    check("阶段束次弯矩分离 not_supported",
          st["status"] == "not_supported" and "阶段" in st["reason"],
          f"status={st['status']} reason={st.get('reason','')}")

    # ③ B 类 PSC 公式复算（显式 Mp2，同批独立算例只做纯 Python 验算）
    psc = _psc_default()
    mp2 = 3.5e6                     # N·m（显式）
    m = _model(2, add_rebar=True, psc_crack={**psc, "Mp2": mp2})
    rb = m.elem_types[0].rebar
    p, why = cw._psc_params(rb, m.materials[0])
    check("B 类 PSC 参数齐备", why is None, str(why))
    with tempfile.TemporaryDirectory() as td:
        r = solve_2d(m, out_dir=td, crack_width=True)
    cwr = r.crack_width
    check("显式 Mp2 下 B 类裂宽 ok（不依赖 psc_secondary）",
          cwr["status"] == "ok" and len(cwr["rows"]) > 0,
          str(cwr.get("note") or "")[-120:])
    if cwr["rows"]:
        row = cwr["rows"][0]
        ms, ml = row["Ms_kNm"] * 1e6, row["Ml_kNm"] * 1e6
        m_eff = ms + abs(mp2) * 1e3
        e_mm = p["ep"] + m_eff / p["Np0"]
        z = min(0.87 * p["h0"],
                (0.87 - 0.12 * (1.0 - p["gamma_f"]) * (p["h0"] / e_mm) ** 2) * p["h0"])
        sigma = (m_eff - p["Np0"] * (z - p["ep"])) / ((p["Ap"] + p["As"]) * z)
        c2 = min(1.5, 1.0 + 0.5 * ml / ms)
        rho = min(0.10, max(0.01, p["As"] / (2.0 * p["as_"] * p["b"])))
        w = (p["C1"] * c2 * p["C3"] * (sigma / p["Ep"])
             * ((p["c"] + p["d"]) / (0.30 + 1.4 * rho)))
        check("§6.4.4-11/12/5 与 §6.4.3 公式独立复算一致",
              abs(row["z_mm"] - z) < 1e-6
              and abs(row["sigma_ss_MPa"] - sigma) < 1e-6
              and abs(row["w_cr_mm"] - w) < 1e-9,
              f"Wcr={row['w_cr_mm']:.5f} vs {w:.5f} mm")
        check("表 6.4.2 strand 的 I 类限值为 0.10 mm",
              abs(row["w_lim_mm"] - 0.10) < 1e-12)
        check("ρ_te 按 §6.4.5-1 仅取普通钢筋 A_s",
              abs(row["rho_te"] - rho) < 1e-12)

    # ④ 表 6.4.2 按束种选列 + V 类禁止
    check("threadbar 的 I 类限值 0.20 mm",
          cw._psc_params(_model(2, add_rebar=True,
                                psc_crack={**psc, "prestress_type": "threadbar"}
                                ).elem_types[0].rebar, m.materials[0])[0]["w_lim"] == 0.20)
    _, why_v = cw._psc_params(
        _model(2, add_rebar=True, psc_crack=psc, exposure="V").elem_types[0].rebar,
        m.materials[0])
    check("V 类环境 strand 禁止采用 B 类 PSC", why_v is not None and "禁止" in why_v)

    # ⑤ 缺参整章拒绝（逐项）
    for key in ("Ap", "Ep", "Np0", "ep", "prestress_type"):
        bad = dict(psc)
        del bad[key]
        _, why = cw._psc_params(
            _model(2, add_rebar=True, psc_crack=bad).elem_types[0].rebar,
            m.materials[0])
        check(f"缺 {key} 整章拒绝", why is not None and "整章拒绝" in why)
    _, why_d = cw._psc_params(
        _model(2, add_rebar=True, psc_crack=psc).elem_types[0].rebar,
        m.materials[0])
    check("B 类 PSC 前置 RC 参数齐备", why_d is None, str(why_d))
    bad_cover = _model(2, add_rebar=True, psc_crack=psc)
    bad_cover.elem_types[0].rebar.cover = None
    _, why_c = cw._psc_params(bad_cover.elem_types[0].rebar, m.materials[0])
    check("缺保护层 c 整章拒绝", why_c is not None and "保护层" in why_c)

    # ⑥ 缺 M_p2 拒绝；端到端 psc_secondary 自动供 M_p2
    m_no_mp2 = _model(2, add_rebar=True, psc_crack=psc)
    with tempfile.TemporaryDirectory() as td:
        r_no = solve_2d(m_no_mp2, out_dir=td, crack_width=True)
        r_auto = solve_2d(_model(2, add_rebar=True, psc_crack=psc),
                          out_dir=td, psc_secondary=True, crack_width=True)
        html_off = export_html.write_2d_html(
            r_no, m_no_mp2, Path(td) / "off.html").read_text(encoding="utf-8")
        html_on = export_html.write_2d_html(
            r_auto, m_no_mp2, Path(td) / "on.html").read_text(encoding="utf-8")
    check("未开 psc_secondary 且无显式 Mp2 时拒绝",
          r_no.crack_width["status"] == "refused"
          and any("M_p2" in x for x in r_no.crack_width["reasons"]))
    check("端到端 psc_secondary=True 自动供 M_p2 得 B 类裂宽 ok",
          r_auto.psc_secondary["status"] == "ok"
          and r_auto.crack_width["status"] == "ok"
          and all(x.get("mp2_source") == "同批 psc_secondary 分离"
                  for x in r_auto.crack_width["rows"]))
    check("默认/未分离时 HTML 无次弯矩表与 B 类裂宽表",
          "主弯矩与次弯矩分离" not in html_off
          and "B 类预应力混凝土受弯构件最大裂缝宽度" not in html_off)
    check("启用后 HTML 含次弯矩表与 B 类裂宽表",
          "主弯矩与次弯矩分离" in html_on
          and "B 类预应力混凝土受弯构件最大裂缝宽度" in html_on)

    # ⑦ 未消压 σss≤0 时 W_cr=0；RC 路径不受影响
    tiny = _model(2, add_rebar=True,
                  psc_crack={**psc, "Mp2": 0.0, "Np0": 1e9})
    with tempfile.TemporaryDirectory() as td:
        r_tiny = solve_2d(tiny, out_dir=td, crack_width=True)
        r_rc = solve_2d(_model(2, method="NONE", add_rebar=True),
                        out_dir=td, crack_width=True)
    if r_tiny.crack_width["status"] == "ok":
        check("未消压时 W_cr=0 不出现负值",
              all(row["w_cr_mm"] >= 0.0 for row in r_tiny.crack_width["rows"]))
    else:
        check("未消压算例按公式边界拒绝而非补零",
              r_tiny.crack_width["status"] == "refused")
    check("无预应力束仍走 RC §6.4.4-2 路径",
          r_rc.crack_width["status"] == "ok"
          and "6.4.4-2" in r_rc.crack_width["basis"])

    n_pass = sum(1 for _, ok in PASS if ok)
    print(f"\n[PSC 次内力 + B 类裂宽] {n_pass}/{len(PASS)} PASS")
    return 0 if n_pass == len(PASS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
