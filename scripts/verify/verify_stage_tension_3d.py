"""verify_stage_tension_3d.py
=============================
3D 梁格「逐跨施工」补齐阶段张拉入口的端到端回归。

原先 `grillage_3d.py` 的 `staged=True` 只拆阶段 + 挂本跨荷载，界面「逐跨施工」
不生成任何预应力束；3D 内核早就支持 `*STAGE ... PRESTRESS=`（等效荷载法），
BridgeStudio 却既没有建造器参数、也没有控件，用户只能手写 `.dat` 或调 API。
`使用说明.md` 11.1 把这条明确记成「3D 梁格的逐跨施工仍只拆阶段、不生成张拉」。
本脚本锁住整条链：

1. 离线：默认口径 `.dat` 逐位不变；P>0 时每跨每条纵梁线各挂一束，单元链
   必须是本阶段激活、首尾相接的连续开链；非法参数硬报错，不静默兜底。
2. ModelDoc：DEFAULTS / FIELDS / `param_rows()` / `validate()` / `to_dat()`
   走同一条链，控件只在开了逐跨施工时出现。
3. live：`example_3d_grillage.exe` 能解带多束阶段预应力的 `.dat`；
   无外荷载时每条纵梁的成桥态轴力 **精确 = −P·loss**（等效荷载法的
   自平衡轴压力对，全宽 P 按 n_lines 均分），loss / e / s 各自生效。
4. 结果→报告：`SolveResult.stage_prestress`、`stage_prestress_table` 明细表、
   两条工程校核、报告「施工阶段预应力」专章与 HTML 出口同源。
5. 编号：全部建造器统一走紧凑分块（契约 §5.1），默认 `.dat` 黄金哈希
   已按新字节刷新；各宽参数下节点/单元号唯一、张拉链引用完整，
   live 闭式解仍是 ``−P·loss/n_lines``。
6. 曲线线形（第 73 批）：归一化 `PARABOLIC` / `POLYLINE` JSON 经
   `stage_tension_profile` 在每跨梁节点采样为逐节点 `PROFILE=`；
   `ModelDoc` / 工作台控件 `stage_tension_profile_json`、截面半高极值校验、
   与标量 e/s 互斥及真实内核“PROFILE vs 独立手算节点荷载”对拍同源。

理论口径：等效荷载法把 Pe=P·loss 换成轴向缩短与端部偏心弯矩（曲线筋再加
跨内均布与锚固竖向力），不是 TENDON 的筋-混凝土协同，也不含 JTG 3362
分项损失；后者走 `LOSSREF=` / `loss_json`，本脚本另有一条「不互相污染」断言。
"""

from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
if str(_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_ROOT))
del _sys, _Path, _ROOT
from console_utf8 import setup_console

setup_console()

import hashlib
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from block_numbering import BlockNumbering
from fem_eigen_3d import fem_eigen_3d_available, solve_3d
from grillage_3d import build_box_grillage_3d
from model_doc import BUILDERS, DEFAULTS, ModelDoc
from model_spec_3d import PrestressLoss3D, validate_model_3d
import workbench_config as wc
from _source_locator import read_studio_source  # noqa: E402

OUT = Path(__file__).resolve().parents[2] / "out" / "verify_stage_tension_3d"
RESULTS: list[tuple[bool, str, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    RESULTS.append((ok, name, detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  {detail}" if detail else ""))


# ---------------------------------------------------------------- 基准
SPANS = (30.0, 50.0, 30.0)
N_LINES = 3
P_TOTAL_KN = 3000.0
P_LINE = P_TOTAL_KN * 1e3 / N_LINES      # 1e6 N / 束
LOSS = 0.85
E_M = -0.4
S_M = -0.2
# 无外荷载：成桥态轴力只由预应力产生，oracle 才能写成干净闭式解。
BASE = dict(spans=SPANS, n_lines=N_LINES, q_deck=0.0, dens=0.0,
            lane_code="", staged=True)


def _loss3d() -> PrestressLoss3D:
    """与 verify_stage_prestress 同一组 JTG 3362-2018 §6.2 参数（SI 单位）。"""
    return PrestressLoss3D(
        sigma_con=1395e6, Ep=1.95e11, Ec=3.45e10, fpk=1860e6,
        mu=0.25, k=0.0015, theta=0.2, x=10.0, delta_l=0.006, l=10.0,
        t1=15.0, t2=35.0, sigma_pc4=8e6, sigma_pc6=8e6, psi=1.0,
        zeta=0.3, eps_cs=2e-4, phi=2.0, rho=0.005, rho_ps=1.0,
        post=True, rebar=False)


def _age_loss3d() -> PrestressLoss3D:
    """3D STAGEEVOL 锚点：psi=0、无摩擦/回缩/温差/弹压，仅附录 C σl6。"""
    return PrestressLoss3D(
        sigma_con=1395e6, Ep=1.95e11, Ec=3.45e10, fpk=1860e6,
        mu=0.0, k=0.0, theta=0.0, x=0.0, delta_l=0.0, l=30.0,
        t1=0.0, t2=0.0, sigma_pc4=0.0, sigma_pc6=8e6, psi=0.0, zeta=0.3,
        eps_cs=0.0, phi=0.0, rho=0.005, rho_ps=1.0, post=True, rebar=False,
        c2d=1, eps0=0.529e-3, phi0=2.0, c_rh=55.0, c_h=100.0,
        c_t0=7.0, c_ts=3.0, c_t=100.0,
        final_effective=True, stage_evolve=True)


def _age_ratio(t0: float, t: float = 100.0) -> float:
    """独立附录 C 闭式有效比（fixture 参数）。"""
    if t <= t0 + 1e-12:
        return 1.0
    den = 350.0 * (100.0 / 100.0) ** 2
    beta_s = math.sqrt((t - 3.0) / (den + t - 3.0))
    beta_s0 = math.sqrt((t0 - 3.0) / (den + t0 - 3.0))
    eps = 0.529e-3 * (beta_s - beta_s0)
    beta_h = min(150.0 * (1.0 + (1.2 * 55.0 / 100.0) ** 18)
                 * (100.0 / 100.0) + 250.0, 1500.0)
    phi = 2.0 * ((t - t0) / (beta_h + t - t0)) ** 0.3
    sl6 = 0.9 * (1.95e11 * eps + (1.95e11 / 3.45e10) * 8e6 * phi) / (1.0 + 15.0 * 0.005)
    return 1.0 - sl6 / 1395e6


LOSS_RATIO = 1144991720.11 / 1395e6


def stage_tokens(dat: str, sid: int) -> list[str]:
    """取 `*STAGE` 第 sid 行的空白分隔令牌。"""
    for ln in dat.splitlines():
        t = ln.split()
        if t and t[0] == str(sid) and any(x.startswith("ACTIVE=") for x in t):
            return t
    return []


def prestress_tokens(dat: str, sid: int) -> list[str]:
    return [t for t in stage_tokens(dat, sid) if t.startswith("PRESTRESS=")]


def longitudinal_elements(m) -> list[int]:
    """纵梁单元按 etype 判定，不从单元号反解（编号规则可能变化）。"""
    return [e.id for e in m.elements if e.etype == 1]


PARABOLIC_PROFILE = {
    "profile": "PARABOLIC", "e0": -0.3, "e1": -0.1, "sag": -0.4,
}
POLYLINE_PROFILE = {
    "profile": "POLYLINE",
    "points": [{"s": 0.0, "e": 0.1}, {"s": 0.3, "e": -0.6},
               {"s": 0.7, "e": 0.5}, {"s": 1.0, "e": -0.2}],
}


def _expected_local_profile(spec: dict, s_values: list[float]) -> list[float]:
    """独立于生产类的手算局部偏心 oracle。"""
    out: list[float] = []
    if spec["profile"] == "PARABOLIC":
        e0, e1, sag = float(spec["e0"]), float(spec["e1"]), float(spec["sag"])
        for s in s_values:
            out.append(e0 + (e1 - e0) * s + 4.0 * sag * s * (1.0 - s))
        return out
    pts = spec["points"]
    for s in s_values:
        k = 0
        while k < len(pts) - 2 and s > pts[k + 1]["s"] + 1e-12:
            k += 1
        a, b = pts[k], pts[k + 1]
        t = (s - a["s"]) / (b["s"] - a["s"])
        out.append(a["e"] + (b["e"] - a["e"]) * t)
    return out


def _profile_load_rows(m, ps, pe: float) -> list:
    """独立按逐段直线筋 Pe·u 与 r×F 生成手工等效节点荷载。"""
    from model_spec_3d import NodalLoad3D

    by_id = {e.id: e for e in m.elements}
    nodes = {n.id: n for n in m.nodes}
    edges = [by_id[eid] for eid in ps.elems]
    chain = [edges[0].n1, edges[0].n2]
    for e in edges[1:]:
        if e.n1 == chain[-1]:
            chain.append(e.n2)
        elif e.n2 == chain[-1]:
            chain.append(e.n1)
        else:
            raise ValueError("手工 oracle：ELEM 不是连续链")
    acc: dict[int, list[float]] = {}

    def add(nd: int, fv: tuple[float, float, float],
            mv: tuple[float, float, float]) -> None:
        v = acc.setdefault(nd, [0.0] * 6)
        for i in range(3):
            v[i] += fv[i]
            v[i + 3] += mv[i]

    def cross(a: tuple[float, float, float],
              b: tuple[float, float, float]) -> tuple[float, float, float]:
        return (a[1] * b[2] - a[2] * b[1],
                a[2] * b[0] - a[0] * b[2],
                a[0] * b[1] - a[1] * b[0])

    for k in range(len(chain) - 1):
        p, q = nodes[chain[k]], nodes[chain[k + 1]]
        p0 = (p.x, p.y, p.z + ps.profile[k])
        p1 = (q.x, q.y, q.z + ps.profile[k + 1])
        d = tuple(p1[i] - p0[i] for i in range(3))
        length = math.sqrt(sum(v * v for v in d))
        fv = tuple(pe * d[i] / length for i in range(3))
        r0 = (0.0, 0.0, ps.profile[k])
        r1 = (0.0, 0.0, ps.profile[k + 1])
        add(chain[k], fv, cross(r0, fv))
        add(chain[k + 1], tuple(-v for v in fv),
            cross(r1, tuple(-v for v in fv)))
    rows = []
    for nd in sorted(acc):
        for dof, val in enumerate(acc[nd], 1):
            if abs(val) > 1e-12:
                rows.append(NodalLoad3D(node=nd, dof=dof, value=val))
    return rows


def _manual_profile_model(model):
    """把阶段 PROFILE 束替换为独立手算节点荷载，几何/阶段荷载不变。"""
    from model_spec_3d import NodalLoad3D

    m = model.model_copy(deep=True)
    for st in m.stages:
        acc: dict[tuple[int, int], float] = {}
        for ld in st.loads:
            key = (ld.node, ld.dof)
            acc[key] = acc.get(key, 0.0) + ld.value
        for ps in st.prestress:
            if not ps.profile:
                raise ValueError("手工 oracle 只接受显式 profile 束")
            for ld in _profile_load_rows(m, ps, ps.P * ps.loss):
                key = (ld.node, ld.dof)
                acc[key] = acc.get(key, 0.0) + ld.value
        st.prestress = []
        st.loads = [NodalLoad3D(node=nd, dof=dof, value=val)
                    for (nd, dof), val in sorted(acc.items())
                    if abs(val) > 1e-12]
    return m


def _max_response_diff(a: dict, b: dict) -> tuple[float, float, float, float]:
    da, db = a.get("final_disp", {}), b.get("final_disp", {})
    keys = set(da) | set(db)
    du = max((abs(da.get(k, 0.0) - db.get(k, 0.0)) for k in keys), default=0.0)
    us = max((abs(da.get(k, 0.0)) for k in keys), default=0.0)
    fa, fb = a.get("final_beam", {}), b.get("final_beam", {})
    comps = ("N", "Vy", "Vz", "T", "My", "Mz")
    fk = set(fa) | set(fb)
    df = max((abs(fa.get(k, {}).get(c, 0.0) - fb.get(k, {}).get(c, 0.0))
              for k in fk for c in comps), default=0.0)
    fs = max((abs(fa.get(k, {}).get(c, 0.0)) for k in fk for c in comps),
             default=0.0)
    return du, us, df, fs


# ---------------------------------------------------------------- 离线
def offline() -> None:
    print("\n[1] 离线：默认口径、束链格式与非法参数")
    m0 = build_box_grillage_3d(staged=True)
    m1 = build_box_grillage_3d(staged=True, stage_tension_kN=0.0,
                               stage_tension_e=0.0, stage_tension_loss=1.0,
                               stage_tension_s=0.0)
    check("默认张拉力 0 → .dat 逐位不变", m0.to_dat() == m1.to_dat())
    check("默认不写 PRESTRESS=", "PRESTRESS=" not in m0.to_dat())
    check("默认阶段不挂束", all(not s.prestress for s in m0.stages))

    m = build_box_grillage_3d(**BASE, stage_tension_kN=P_TOTAL_KN,
                              stage_tension_e=E_M, stage_tension_loss=LOSS)
    dat = m.to_dat()
    check("3 阶段 × 3 纵梁线 = 9 束",
          len(m.stages) == 3 and [len(s.prestress) for s in m.stages] == [3, 3, 3],
          str([len(s.prestress) for s in m.stages]))
    check("每阶段行内 3 个 PRESTRESS= 令牌",
          all(len(prestress_tokens(dat, k)) == 3 for k in (1, 2, 3)),
          str([len(prestress_tokens(dat, k)) for k in (1, 2, 3)]))
    check("直线筋走位置模式且写 loss",
          prestress_tokens(dat, 1)[0] == "PRESTRESS=1-12:1000000:-0.4:0.85",
          prestress_tokens(dat, 1)[0])
    check("三跨单元链连续不重叠",
          [t.split(":")[0].replace("PRESTRESS=", "")
           for k in (1, 2, 3) for t in prestress_tokens(dat, k)][::3]
          == ["1-12", "13-32", "33-44"],
          " ".join(t.split(":")[0] for t in prestress_tokens(dat, 1)))

    # 链校验：全部在本阶段激活、首尾相接成开链（内核 solveModel3DStages 的
    # 硬条件，写错了 live 才炸，不如离线先锁住）。
    node_of = {e.id: (e.n1, e.n2) for e in m.elements}
    chain_ok = True
    for s in m.stages:
        act = set(s.activate)
        for ps in s.prestress:
            if not set(ps.elems) <= act:
                chain_ok = False
            deg: dict[int, int] = {}
            for eid in ps.elems:
                for nd in node_of[eid]:
                    deg[nd] = deg.get(nd, 0) + 1
            if (len(deg) != len(ps.elems) + 1
                    or sorted(deg.values()) != [1, 1] + [2] * (len(ps.elems) - 1)):
                chain_ok = False
    check("每束都是本阶段激活的连续开链", chain_ok)

    check("全宽 P 按纵梁线均分",
          all(abs(ps.P - P_LINE) < 1e-9 for s in m.stages for ps in s.prestress),
          f"P={m.stages[0].prestress[0].P:.0f} N")
    check("e / s / loss 进数据类",
          all(ps.e == E_M and ps.s == 0.0 and ps.loss == LOSS
              for s in m.stages for ps in s.prestress))
    check("引用完整性校验通过",
          not validate_model_3d(m)[0], str(validate_model_3d(m)[0])[:80])

    # 信息性 PSC 参数：自动生成 TendonDef，只进 Python 辅助表/校核，不写 .dat。
    m_psc = build_box_grillage_3d(
        **BASE, stage_tension_kN=P_TOTAL_KN, stage_tension_e=E_M,
        stage_tension_loss=LOSS, stage_tension_Ap_mm2=1400.0,
        stage_tension_Ep_GPa=200.0,
        stage_tension_fpk_MPa=1860.0)
    check("阶段张拉自动生成 9 条 TendonDef 且组织键同序",
          len(m_psc.tendons) == 9
          and [(t.stage, t.ordinal) for t in m_psc.tendons]
          == [(1, 1), (1, 2), (1, 3), (2, 1), (2, 2), (2, 3),
              (3, 1), (3, 2), (3, 3)]
          and not validate_model_3d(m_psc)[0],
          str([(t.stage, t.ordinal) for t in m_psc.tendons]))
    check("Ap / Ep / fpk 进入 TendonDef，Ap / fpk 进入 Prestress3D",
          all(abs(t.Ap - 0.0014) < 1e-12
              and abs(t.Ep - 2.0e11) < 1.0
              and abs(t.fpk - 1.86e9) < 1.0 for t in m_psc.tendons)
          and all(abs(ps.Ap - 0.0014) < 1e-12
                  and abs(ps.fpk - 1.86e9) < 1.0
                  for s in m_psc.stages for ps in s.prestress))
    check("Ap / Ep / fpk 不改变 .dat", m_psc.to_dat() == m.to_dat())
    from tendon_geometry import psc_check_table
    m_noap = build_box_grillage_3d(
        **BASE, stage_tension_kN=P_TOTAL_KN, stage_tension_e=E_M,
        stage_tension_loss=LOSS)
    tab_noap = psc_check_table(m_noap.tendons, {})
    check("Ap=0 时 PSC 表写未给 Ap",
          len(tab_noap["rows"]) == 9
          and all("未给 Ap" in row[-1] for row in tab_noap["rows"]))
    for kw, val, needle in [("stage_tension_Ap_mm2", -1.0, "Ap"),
                            ("stage_tension_Ep_GPa", 0.0, "Ep"),
                            ("stage_tension_fpk_MPa", 0.0, "fpk")]:
        try:
            build_box_grillage_3d(**{**BASE, "stage_tension_kN": P_TOTAL_KN,
                                     kw: val})
            check(f"PSC 非法参数硬报错：{kw}", False, "静默通过了")
        except ValueError as e:
            check(f"PSC 非法参数硬报错：{kw}", needle in str(e), str(e)[:46])

    # opt-in 分项损失表：写 *PRESTRESS_LOSS + LOSSREF=1，与总损失系数互斥
    loss_tab = _loss3d()
    ml = build_box_grillage_3d(
        **BASE, stage_tension_kN=P_TOTAL_KN, stage_tension_e=E_M,
        stage_tension_loss_table=loss_tab)
    datl = ml.to_dat()
    check("分项损失表写 *PRESTRESS_LOSS + LOSSREF=1 且不写 LOSS=",
          "*PRESTRESS_LOSS" in datl
          and all("LOSSREF=1" in t
                  for k in (1, 2, 3) for t in prestress_tokens(datl, k))
          and all(":LOSS=" not in t
                  for k in (1, 2, 3) for t in prestress_tokens(datl, k)),
          prestress_tokens(datl, 1)[0] if prestress_tokens(datl, 1) else "")
    check("分项损失表阶段束引用完整性通过",
          ml.prestress_losses.get(1) is not None
          and all(ps.loss_ref == 1 and ps.loss == 1.0
                  for s in ml.stages for ps in s.prestress)
          and not validate_model_3d(ml)[0], str(validate_model_3d(ml)[0])[:80])
    loss_bad = [
        (dict(stage_tension_loss_table=loss_tab, stage_tension_kN=P_TOTAL_KN,
              stage_tension_loss=0.85),
         "互斥"),
        (dict(stage_tension_loss_table=loss_tab, stage_tension_kN=0.0),
         "stage_tension_kN"),
        (dict(stage_tension_loss_table=loss_tab, staged=False),
         "staged=True"),
        (dict(stage_tension_loss_table="bad"), "PrestressLoss3D"),
    ]
    for kw, needle in loss_bad:
        try:
            build_box_grillage_3d(**{**BASE, **kw})
            check(f"分项损失表非法参数硬报错：{needle}", False, "静默通过了")
        except ValueError as e:
            check(f"分项损失表非法参数硬报错：{needle}",
                  needle in str(e), str(e)[:46])

    # 3D STAGEEVOL=1：阶段 TIME 与损失表演化开关同时写入，缺省仍零污染。
    age_tab = _age_loss3d()
    m_age = build_box_grillage_3d(
        **BASE, stage_tension_kN=P_TOTAL_KN, stage_tension_e=E_M,
        stage_tension_loss_table=age_tab, stage_times_days=(7.0, 30.0, 100.0))
    dat_age = m_age.to_dat()
    check("3D STAGEEVOL 三阶段 TIME 写入且表尾带 STAGEEVOL=1",
          [s.time for s in m_age.stages] == [7.0, 30.0, 100.0]
          and all(f"TIME={v:g}" in dat_age for v in (7.0, 30.0, 100.0))
          and "FINAL=1 STAGEEVOL=1" in dat_age,
          str([s.time for s in m_age.stages]))
    check("3D STAGEEVOL 梁格正例模型校验通过",
          not validate_model_3d(m_age)[0], str(validate_model_3d(m_age)[0])[:70])
    age_bad = [
        (dict(stage_times_days=None), "stage_times_days"),
        (dict(stage_times_days=(7.0, 30.0)), "长度"),
        (dict(stage_times_days=(7.0, 0.0, 100.0)), "> 0"),
        (dict(stage_times_days=(7.0, 100.0, 30.0)), "不倒退"),
    ]
    for extra, needle in age_bad:
        try:
            build_box_grillage_3d(
                **BASE, stage_tension_kN=P_TOTAL_KN,
                stage_tension_loss_table=age_tab, **extra)
            check(f"3D STAGEEVOL 非法阶段 TIME 硬报错：{needle}", False, "静默通过了")
        except ValueError as e:
            check(f"3D STAGEEVOL 非法阶段 TIME 硬报错：{needle}",
                  needle in str(e), str(e)[:55])

    # 逐跨归一化曲线线形 → 每跨逐节点 PROFILE（第 73 批）。
    from tendon_geometry import LocalTendonProfile3D, parse_local_tendon_profile

    p_spec = parse_local_tendon_profile(json.dumps(PARABOLIC_PROFILE))
    p_alias = parse_local_tendon_profile(
        {"profile": "parabola", "e0": -0.3, "e1": -0.1, "sag": -0.4})
    check("线形 JSON 解析与 PARABOLA 别名归一",
          isinstance(p_spec, LocalTendonProfile3D)
          and p_alias is not None and p_spec.sample([0, 0.5, 1]) == p_alias.sample([0, 0.5, 1])
          and abs(p_spec.max_abs_eccentricity() - 0.60625) < 1e-12,
          str(p_spec.sample([0, 0.5, 1])))

    m_prof = build_box_grillage_3d(
        **BASE, stage_tension_kN=P_TOTAL_KN, stage_tension_loss=LOSS,
        stage_tension_profile=PARABOLIC_PROFILE,
        stage_tension_Ap_mm2=1400.0, stage_tension_fpk_MPa=1860.0)
    dat_prof = m_prof.to_dat()
    node_by_id = {n.id: n for n in m_prof.nodes}
    elem_by_id = {e.id: e for e in m_prof.elements}
    prof_ok = True
    prof_len_ok = True
    for st in m_prof.stages:
        for ps in st.prestress:
            if len(ps.profile) != len(ps.elems) + 1:
                prof_len_ok = False
            edges = [elem_by_id[eid] for eid in ps.elems]
            chain_nodes = [edges[0].n1] + [e.n2 for e in edges]
            x0 = node_by_id[chain_nodes[0]].x
            x1 = node_by_id[chain_nodes[-1]].x
            sv = [(node_by_id[nd].x - x0) / (x1 - x0) for nd in chain_nodes]
            want = _expected_local_profile(PARABOLIC_PROFILE, sv)
            if any(abs(a - b) > 1e-12 for a, b in zip(ps.profile, want)):
                prof_ok = False
    check("变高/曲线 PARABOLIC 每跨按梁节点采样为 PROFILE",
          prof_len_ok and prof_ok
          and all(ps.e == 0.0 and ps.s == 0.0 and ps.loss == LOSS
                  for st in m_prof.stages for ps in st.prestress),
          f"第一跨点数={len(m_prof.stages[0].prestress[0].profile)}")
    ptokens = [t for k in (1, 2, 3) for t in prestress_tokens(dat_prof, k)]
    check(".dat 曲线 profile 写 PROFILE= 且不混写 E/S",
          len(ptokens) == 9
          and all(":PROFILE=" in t and ":E=" not in t and ":S=" not in t
                  for t in ptokens),
          ptokens[0][:110] if ptokens else "")
    from tendon_geometry import tables as tendon_tables

    prof_refs = {(s.id, i + 1): {"Pe": ps.P * ps.loss}
                 for s in m_prof.stages for i, ps in enumerate(s.prestress)}
    prof_tabs = tendon_tables(m_prof.tendons, prof_refs, n_samples=5)
    check("曲线 profile 模型校验通过、9 条 TendonDef 几何同源",
          not validate_model_3d(m_prof)[0]
          and len(m_prof.tendons) == 9
          and all(t.profile == "PARABOLIC" and abs(t.z0 + 0.3) < 1e-12
                  and abs(t.z1 + 0.1) < 1e-12 and abs(t.sag + 0.4) < 1e-12
                  and t.arc_length(t.x1) > (t.x1 - t.x0)
                  for t in m_prof.tendons),
          str(validate_model_3d(m_prof)[0])[:60])
    check("曲线 profile 的 9 条 TendonDef 可出几何/PSC 辅助表",
          len(prof_tabs.get("tendon_psc_table", {}).get("rows", [])) == 9
          and len(prof_tabs.get("tendon_geometry_table", {}).get("rows", [])) == 9,
          f"PSC={len(prof_tabs.get('tendon_psc_table', {}).get('rows', []))} "
          f"几何={len(prof_tabs.get('tendon_geometry_table', {}).get('rows', []))}")

    m_poly = build_box_grillage_3d(
        **BASE, stage_tension_kN=P_TOTAL_KN, stage_tension_profile=POLYLINE_PROFILE)
    ps_poly = m_poly.stages[0].prestress[0]
    edges_p = [elem_by_id[eid] for eid in ps_poly.elems]
    chain_p = [edges_p[0].n1] + [e.n2 for e in edges_p]
    x0p = node_by_id[chain_p[0]].x
    x1p = node_by_id[chain_p[-1]].x
    sp = [(node_by_id[nd].x - x0p) / (x1p - x0p) for nd in chain_p]
    want_p = _expected_local_profile(POLYLINE_PROFILE, sp)
    check("POLYLINE 归一化控制点逐梁节点插值",
          len(ps_poly.profile) == len(ps_poly.elems) + 1
          and all(abs(a - b) < 1e-12 for a, b in zip(ps_poly.profile, want_p))
          and any(abs(v) > 0.4 for v in ps_poly.profile)
          and not validate_model_3d(m_poly)[0], str(ps_poly.profile[:4]))
    check("POLYLINE .dat 写 PROFILE= 且 TendonDef 保留折线控制点",
          all(":PROFILE=" in t and ":E=" not in t
              for k in (1, 2, 3) for t in prestress_tokens(m_poly.to_dat(), k))
          and m_poly.tendons[0].profile == "POLYLINE"
          and len(m_poly.tendons[0].points) == 4
          and m_poly.tendons[0].arc_length(m_poly.tendons[0].x1)
          > (m_poly.tendons[0].x1 - m_poly.tendons[0].x0))

    m_pref = build_box_grillage_3d(
        **BASE, stage_tension_kN=P_TOTAL_KN,
        stage_tension_loss_table=loss_tab,
        stage_tension_profile=PARABOLIC_PROFILE)
    dref = m_pref.to_dat()
    check("PROFILE + LOSSREF 组合写 PROFILE= 与 LOSSREF=1",
          "*PRESTRESS_LOSS" in dref
          and all(":PROFILE=" in t and t.endswith(":LOSSREF=1")
                  and ":LOSS=" not in t
                  for k in (1, 2, 3) for t in prestress_tokens(dref, k))
          and not validate_model_3d(m_pref)[0])
    m_plife = build_box_grillage_3d(
        **BASE, stage_tension_kN=P_TOTAL_KN,
        stage_tension_profile=PARABOLIC_PROFILE,
        stage_lifecycle=[{"stage": 4, "release": [[1, 1]]}])
    check("PROFILE + 生命周期写 PRESTRESS_OFF 且校验通过",
          "PRESTRESS_OFF=1:1" in m_plife.to_dat()
          and not validate_model_3d(m_plife)[0],
          str(validate_model_3d(m_plife)[0])[:60])
    m_p_age = build_box_grillage_3d(
        **BASE, stage_tension_kN=P_TOTAL_KN,
        stage_tension_loss_table=age_tab,
        stage_times_days=(7.0, 30.0, 100.0),
        stage_tension_profile=POLYLINE_PROFILE)
    check("PROFILE + STAGEEVOL 组合写 PROFILE/TIME/STAGEEVOL",
          "FINAL=1 STAGEEVOL=1" in m_p_age.to_dat()
          and all(f"TIME={v:g}" in m_p_age.to_dat()
                  for v in (7.0, 30.0, 100.0))
          and all(":PROFILE=" in t for k in (1, 2, 3)
                  for t in prestress_tokens(m_p_age.to_dat(), k))
          and not validate_model_3d(m_p_age)[0])

    poly_one = {"profile": "POLYLINE", "points": [{"s": 0.0, "e": 0.0}]}
    poly_bad_s = {"profile": "POLYLINE",
                  "points": [{"s": 0.1, "e": 0.0}, {"s": 1.0, "e": 0.0}]}
    poly_dup_s = {"profile": "POLYLINE",
                  "points": [{"s": 0.0, "e": 0.0}, {"s": 0.5, "e": 0.0},
                             {"s": 0.5, "e": 0.2}, {"s": 1.0, "e": 0.0}]}
    poly_sag = {"profile": "POLYLINE", "sag": 1.0,
                "points": [{"s": 0.0, "e": 0.0}, {"s": 1.0, "e": 0.0}]}
    profile_bad = [
        (dict(stage_tension_profile="{bad"), "JSON 解析失败"),
        (dict(stage_tension_profile="[]"), "非空对象"),
        (dict(stage_tension_profile={"profile": "PARABOLIC", "oops": 1}),
         "存在未知键"),
        (dict(stage_tension_profile={"profile": "ELLIPSE"}), "PARABOLIC"),
        (dict(stage_tension_profile={"profile": "PARABOLIC",
                                     "points": [{"s": 0, "e": 0},
                                                {"s": 1, "e": 0}]}),
         "不接受 points"),
        (dict(stage_tension_profile=poly_one), "至少需要"),
        (dict(stage_tension_profile=poly_bad_s), "从 0 开始"),
        (dict(stage_tension_profile=poly_dup_s), "严格递增"),
        (dict(stage_tension_profile=poly_sag), "不接受非零"),
        (dict(stage_tension_profile=PARABOLIC_PROFILE,
              stage_tension_e=-0.1), "互斥"),
        (dict(stage_tension_profile=PARABOLIC_PROFILE,
              stage_tension_s=-0.1), "互斥"),
        (dict(stage_tension_profile={"profile": "PARABOLIC",
                                     "e0": 1.0, "sag": 1.0}),
         "超出截面半高"),
        (dict(stage_tension_profile=PARABOLIC_PROFILE, staged=False),
         "staged=True"),
        (dict(stage_tension_profile=PARABOLIC_PROFILE,
              stage_tension_kN=0.0), "stage_tension_kN > 0"),
    ]
    for extra, needle in profile_bad:
        try:
            build_box_grillage_3d(**{**BASE, "stage_tension_kN": P_TOTAL_KN,
                                     **extra})
            check(f"曲线钢束线形非法参数硬报错：{needle}", False, "静默通过了")
        except ValueError as e:
            check(f"曲线钢束线形非法参数硬报错：{needle}",
                  needle in str(e), str(e)[:64])

    curved = build_box_grillage_3d(**BASE, stage_tension_kN=P_TOTAL_KN,
                                   stage_tension_s=S_M)
    check("曲线筋走关键字模式且写 S=",
          all("P=" in t and ":E=" in t and ":S=" in t
              for k in (1, 2, 3) for t in prestress_tokens(curved.to_dat(), k)),
          prestress_tokens(curved.to_dat(), 1)[0])

    bad = [
        (dict(staged=False, stage_tension_kN=P_TOTAL_KN), "未开逐跨施工"),
        (dict(stage_tension_kN=P_TOTAL_KN, stage_tension_loss=1.5), "loss>1"),
        (dict(stage_tension_kN=P_TOTAL_KN, stage_tension_loss=0.0), "loss=0"),
        (dict(stage_tension_kN=P_TOTAL_KN, stage_tension_e=3.0), "|e|>h/2"),
        (dict(stage_tension_kN=P_TOTAL_KN, stage_tension_s=3.0), "|s|>h/2"),
        (dict(stage_tension_kN=-1.0), "张拉力为负"),
    ]
    for kw, label in bad:
        try:
            build_box_grillage_3d(**{**BASE, **kw})
            check(f"非法参数硬报错：{label}", False, "静默通过了")
        except ValueError as e:
            check(f"非法参数硬报错：{label}", True, str(e)[:38])
    n = BlockNumbering()
    g1 = n.allocate(120)          # 主要构件：首组从 1 起
    g2 = n.allocate(150)          # 主要构件：按百位跳转
    g3 = n.allocate(10)           # 非主要构件：按十位跳转
    check("紧凑分块首组从 1 起", g1[0] == 1 and g1[-1] == 120,
          f"{g1[0]}~{g1[-1]}")
    check("主要构件按百位跳转", g2[0] == 201 and g2[-1] == 350,
          f"{g2[0]}~{g2[-1]}")
    check("非主要构件按十位跳转", g3[0] == 361 and g3[-1] == 370,
          f"{g3[0]}~{g3[-1]}")
    n2 = BlockNumbering()
    n2.allocate(412)
    check("契约示例：412 后非主要组从 421 起", n2.allocate(10)[0] == 421)


def doc_chain() -> None:
    print("\n[2] ModelDoc：默认参数、控件显隐、中文校验、.dat 同源")
    d = DEFAULTS["grillage3d"]
    check("DEFAULTS 四个张拉键且默认不改口径",
          d.get("stage_tension_kN") == 0.0
          and d.get("stage_tension_e") == 0.0
          and d.get("stage_tension_loss") == 1.0
          and d.get("stage_tension_s") == 0.0
          and d.get("stage_tension_profile_json") == ""
          and d.get("stage_tension_Ap_mm2") == 0.0
          and d.get("stage_tension_Ep_GPa") == 195.0
          and d.get("stage_tension_fpk_MPa") == 1860.0)

    doc = ModelDoc("beam_bridge", dimension="3d")
    keys = lambda x: [f["key"] for row in x.param_rows() for f in row]
    check("builder_key 是 grillage3d", doc.builder_key == "grillage3d")
    doc.params["staged"] = False
    check("未开逐跨施工时控件隐藏",
          "stage_tension_kN" not in keys(doc))
    doc.params["staged"] = True
    check("开了逐跨施工后四个控件齐全",
          all(k in keys(doc) for k in ("stage_tension_kN", "stage_tension_e",
                                       "stage_tension_loss", "stage_tension_s"))
          and "stage_loss_json" in keys(doc)
          and "stage_tension_profile_json" in keys(doc)
          and all(k in keys(doc) for k in ("stage_tension_Ap_mm2",
                                           "stage_tension_Ep_GPa",
                                           "stage_tension_fpk_MPa")))

    doc.params.update(stage_tension_kN=P_TOTAL_KN, stage_tension_loss=LOSS,
                      stage_tension_e=E_M, stage_tension_s=0.0)
    check("validate 通过", not doc.validate(), str(doc.validate())[:60])
    direct = build_box_grillage_3d(
        spans=SPANS, B=doc.params["B"], h=doc.params["h"],
        tf=doc.params["tf"], tw=doc.params["tw"],
        n_lines=doc.params["n_lines"], panel=doc.params["panel"],
        q_deck=doc.params["q"] * 1e3, staged=True,
        lane_code="JTG_D60" if doc.params["lane"] else "",
        stage_tension_kN=P_TOTAL_KN, stage_tension_e=E_M,
        stage_tension_loss=LOSS, stage_tension_s=0.0)
    check("ModelDoc.to_dat 与建造器同源",
          doc.to_dat() == direct.to_dat())

    doc_prof = ModelDoc("beam_bridge", dict(DEFAULTS["grillage3d"]), dimension="3d")
    doc_prof.params.update(
        staged=True, stage_tension_kN=P_TOTAL_KN, stage_tension_loss=LOSS,
        stage_tension_e=0.0, stage_tension_s=0.0,
        stage_tension_profile_json=json.dumps(PARABOLIC_PROFILE),
        stage_tension_Ap_mm2=1400.0, stage_tension_Ep_GPa=200.0,
        stage_tension_fpk_MPa=1860.0)
    direct_prof = build_box_grillage_3d(
        spans=SPANS, B=doc_prof.params["B"], h=doc_prof.params["h"],
        tf=doc_prof.params["tf"], tw=doc_prof.params["tw"],
        n_lines=doc_prof.params["n_lines"], panel=doc_prof.params["panel"],
        q_deck=doc_prof.params["q"] * 1e3, staged=True,
        lane_code="JTG_D60" if doc_prof.params["lane"] else "",
        stage_tension_kN=P_TOTAL_KN, stage_tension_loss=LOSS,
        stage_tension_profile=PARABOLIC_PROFILE,
        stage_tension_Ap_mm2=1400.0, stage_tension_Ep_GPa=200.0,
        stage_tension_fpk_MPa=1860.0)
    check("ModelDoc 曲线线形 JSON validate 通过且与建造器 .dat 同源",
          doc_prof.validate() == []
          and doc_prof.to_dat() == direct_prof.to_dat()
          and all(":PROFILE=" in t for k in (1, 2, 3)
                  for t in prestress_tokens(doc_prof.to_dat(), k)),
          "；".join(doc_prof.validate())[:70])
    for raw, needle, label in [
        ("{bad", "JSON 解析失败", "语法错误"),
        (json.dumps({"profile": "PARABOLIC", "oops": 1}),
         "存在未知键", "未知键"),
        (json.dumps({"profile": "PARABOLIC", "e0": 2.0}),
         "超出截面半高", "超截面"),
    ]:
        d_bad = ModelDoc("beam_bridge", dict(DEFAULTS["grillage3d"]),
                         dimension="3d")
        d_bad.params.update(
            staged=True, stage_tension_kN=P_TOTAL_KN, stage_tension_loss=LOSS,
            stage_tension_e=0.0, stage_tension_s=0.0,
            stage_tension_profile_json=raw)
        errs = d_bad.validate()
        check(f"ModelDoc 曲线线形中文校验：{label}",
              any(needle in e for e in errs), "；".join(errs)[:80])
    d_conf_p = ModelDoc("beam_bridge", dict(DEFAULTS["grillage3d"]),
                        dimension="3d")
    d_conf_p.params.update(
        staged=True, stage_tension_kN=P_TOTAL_KN, stage_tension_loss=LOSS,
        stage_tension_e=E_M, stage_tension_profile_json=json.dumps(PARABOLIC_PROFILE))
    check("ModelDoc 曲线线形与标量 e/s 互斥校验",
          any("互斥" in e for e in d_conf_p.validate()),
          "；".join(d_conf_p.validate())[:80])
    d_zero_p = ModelDoc("beam_bridge", dict(DEFAULTS["grillage3d"]),
                        dimension="3d")
    d_zero_p.params.update(
        staged=True, stage_tension_kN=0.0,
        stage_tension_profile_json=json.dumps(PARABOLIC_PROFILE))
    check("ModelDoc 曲线线形无张拉力被中文拦下",
          any("逐跨张拉力" in e for e in d_zero_p.validate()),
          "；".join(d_zero_p.validate())[:80])

    doc_psc = ModelDoc("beam_bridge", dict(DEFAULTS["grillage3d"]), dimension="3d")
    doc_psc.params.update(stage_tension_kN=P_TOTAL_KN, stage_tension_loss=LOSS,
                          stage_tension_e=E_M, stage_tension_s=0.0,
                          stage_tension_Ap_mm2=1400.0,
                          stage_tension_Ep_GPa=200.0,
                          stage_tension_fpk_MPa=1860.0)
    check("ModelDoc PSC 参数 validate 通过且生成 9 条钢束（含 Ep）",
          doc_psc.validate() == [] and len(doc_psc.model.tendons) == 9
          and all(abs(t.Ep - 2.0e11) < 1.0 for t in doc_psc.model.tendons),
          str(doc_psc.validate())[:70])
    check("ModelDoc PSC 参数不改变 .dat", doc_psc.to_dat() == direct.to_dat())
    # Python-only 参数不写 .dat，但参数内容哈希必须变化，界面据此隐藏旧结果。
    sha0 = doc_psc.content_sha256
    dat0 = doc_psc.to_dat()
    for key, val in [("stage_tension_Ap_mm2", 1500.0),
                     ("stage_tension_Ep_GPa", 210.0),
                     ("stage_tension_fpk_MPa", 1900.0)]:
        doc_psc.params[key] = val
        doc_psc.build()
        check(f"3D {key} 变化改变参数指纹且不改 .dat",
              doc_psc.content_sha256 != sha0 and doc_psc.to_dat() == dat0)
        doc_psc.params[key] = (1400.0 if key == "stage_tension_Ap_mm2"
                               else 200.0 if key == "stage_tension_Ep_GPa"
                               else 1860.0)
        doc_psc.build()
    ui3_src = read_studio_source(Path(__file__).resolve().parents[2] / "ui_3d.py")
    check("3D 界面把参数指纹纳入结果失效判断",
          "SS_PARAMS_SHA" in ui3_src and "doc.content_sha256" in ui3_src
          and 'st.session_state.get(SS_PARAMS_SHA' in ui3_src)
    for key, val, needle in [("stage_tension_Ap_mm2", -1.0, "Ap"),
                             ("stage_tension_Ep_GPa", 0.0, "Ep"),
                             ("stage_tension_fpk_MPa", 0.0, "fpk")]:
        d_bad = ModelDoc("beam_bridge", dict(DEFAULTS["grillage3d"]),
                         dimension="3d")
        d_bad.params.update(stage_tension_kN=P_TOTAL_KN, **{key: val})
        check(f"ModelDoc PSC 参数中文校验：{needle}",
              any(needle in e for e in d_bad.validate()),
              "；".join(d_bad.validate())[:70])

    # 3D 梁格主桥的 PrestressLoss3D 入口：JSON 落模型，写表 + LOSSREF=1。
    loss_tab = _loss3d()
    doc_l = ModelDoc("beam_bridge", dict(DEFAULTS["grillage3d"]), dimension="3d")
    doc_l.params.update(
        staged=True, stage_tension_kN=P_TOTAL_KN, stage_tension_e=E_M,
        stage_tension_loss=1.0, stage_loss_json=json.dumps(loss_tab.model_dump()))
    check("stage_loss_json validate 通过",
          doc_l.validate() == [], str(doc_l.validate())[:80])
    txt_l = doc_l.to_dat()
    check("ModelDoc stage_loss_json 写 *PRESTRESS_LOSS + LOSSREF=1",
          "*PRESTRESS_LOSS" in txt_l and "LOSSREF=1" in txt_l
          and ":LOSS=" not in txt_l, "")
    bad_loss_cases = [
        ("{bad", "解析失败"),
        ("[]", "键值对象"),
        (json.dumps({"sigma_con": 1395e6, "oops": 1}), "未知键"),
        (json.dumps({"mu": 0.25}), "sigma_con"),
        (json.dumps({"sigma_con": -1.0}), "不合法"),
    ]
    for raw, needle in bad_loss_cases:
        d = ModelDoc("beam_bridge", dict(DEFAULTS["grillage3d"]), dimension="3d")
        d.params.update(staged=True, stage_tension_kN=P_TOTAL_KN,
                        stage_tension_loss=1.0, stage_loss_json=raw)
        errs = d.validate()
        check(f"3D 梁格 stage_loss_json 中文校验：{needle}",
              any(needle in e for e in errs), "；".join(errs)[:70])
    d_conf = ModelDoc("beam_bridge", dict(DEFAULTS["grillage3d"]), dimension="3d")
    d_conf.params.update(
        staged=True, stage_tension_kN=P_TOTAL_KN, stage_tension_loss=0.85,
        stage_loss_json=json.dumps(loss_tab.model_dump()))
    check("stage_loss_json 与总损失系数互斥给中文提示",
          any("互斥" in e for e in d_conf.validate()),
          "；".join(d_conf.validate())[:70])
    d_zero = ModelDoc("beam_bridge", dict(DEFAULTS["grillage3d"]), dimension="3d")
    d_zero.params.update(
        staged=True, stage_tension_kN=0.0,
        stage_loss_json=json.dumps(loss_tab.model_dump()))
    check("stage_loss_json 无张拉力被中文拦下",
          any("逐跨张拉力" in e for e in d_zero.validate()),
          "；".join(d_zero.validate())[:70])

    # 3D STAGEEVOL=1：ModelDoc 阶段 TIME 控件 + 中文校验 + .dat 同源。
    d_def = ModelDoc("beam_bridge", dict(DEFAULTS["grillage3d"]), dimension="3d")
    check("ModelDoc 默认包含 stage_time_days 且为空",
          DEFAULTS["grillage3d"].get("stage_time_days") == ""
          and "stage_time_days" in d_def.params
          and "stage_time_days" in [
              f["key"] for row in d_def.param_rows() for f in row])
    age_tab = _age_loss3d()
    doc_age = ModelDoc("beam_bridge", dict(DEFAULTS["grillage3d"]), dimension="3d")
    doc_age.params.update(
        staged=True, stage_tension_kN=P_TOTAL_KN, stage_tension_loss=1.0,
        stage_loss_json=json.dumps(age_tab.model_dump()),
        stage_time_days="7, 30, 100")
    check("ModelDoc 3D STAGEEVOL validate 通过并写 TIME/STAGEEVOL",
          doc_age.validate() == []
          and all(f"TIME={v:g}" in doc_age.to_dat() for v in (7.0, 30.0, 100.0))
          and "FINAL=1 STAGEEVOL=1" in doc_age.to_dat(),
          "；".join(doc_age.validate())[:70])
    for raw_t, needle, label in [
        ("", "施工阶段 TIME", "缺 TIME"),
        ("7, 30", "3 个龄期", "数量不足"),
        ("7, 100, 30", "不能倒退", "倒退"),
        ("7, 0, 100", "> 0", "非正"),
    ]:
        d = ModelDoc("beam_bridge", dict(DEFAULTS["grillage3d"]), dimension="3d")
        d.params.update(
            staged=True, stage_tension_kN=P_TOTAL_KN, stage_tension_loss=1.0,
            stage_loss_json=json.dumps(age_tab.model_dump()), stage_time_days=raw_t)
        errs = d.validate()
        check(f"ModelDoc 3D STAGEEVOL 中文校验：{label}",
              any(needle in e for e in errs), "；".join(errs)[:70])

    for key, val, word in [
        ("stage_tension_e", 2.0, "钢束偏心"),
        ("stage_tension_s", 2.0, "曲线筋矢高"),
        ("stage_tension_loss", 1.5, "总损失系数"),
    ]:
        doc.params[key] = val
        errs = doc.validate()
        check(f"{word}越界给中文提示", any(word in e for e in errs),
              "；".join(errs)[:70])
        doc.params[key] = {"stage_tension_e": E_M,
                           "stage_tension_s": 0.0,
                           "stage_tension_loss": LOSS}[key]
    doc.params["staged"] = False
    check("未开 staged 却设张拉力被拦下",
          any("逐跨张拉" in e for e in doc.validate()),
          "；".join(doc.validate())[:70])
    doc.params["staged"] = True

    # 3D 分项损失走 ps_beam 的 loss_json，不能被梁格张拉键污染。
    ps = ModelDoc("beam", dimension="3d")
    ps.params["loss_json"] = '{"sigma_con": 1395000000.0, "x": 10.0}'
    txt = ps.to_dat()
    check("ps_beam 的 LOSSREF 路径不受影响",
          "LOSSREF=1" in txt and "*PRESTRESS_LOSS" in txt
          and "stage_tension" not in txt)
    check("ps_beam 分项损失参数校验通过", not ps.validate(),
          str(ps.validate())[:60])
    # ModelDoc.to_dat() 必须按维度分流：3D 的 ps_beam 若按 kind="beam"
    # 掉进 2D spec_to_dat 会抛 "ModelSpec3D 没有 length"，界面 is_stale()
    # 正好走这里。
    check("3D ps_beam 的 to_dat() 与模型同源",
          txt == ps.build().model.to_dat())


# ---------------------------------------------------------------- live
def live() -> None:
    print("\n[3] live：example_3d_grillage.exe 求解多束阶段预应力")
    if not fem_eigen_3d_available():
        print("  SKIP  live（未找到 example_3d_grillage.exe；CI 仅检出源码）")
        return
    OUT.mkdir(parents=True, exist_ok=True)
    try:
        r0 = solve_3d(build_box_grillage_3d(**BASE),
                      out_dir=OUT / "none", dat_name="none.dat")
        r1 = solve_3d(build_box_grillage_3d(**BASE,
                                            stage_tension_kN=P_TOTAL_KN),
                      out_dir=OUT / "tension", dat_name="tension.dat")
        r2 = solve_3d(build_box_grillage_3d(
            **BASE, stage_tension_kN=P_TOTAL_KN,
            stage_tension_loss=LOSS, stage_tension_e=E_M),
            out_dir=OUT / "loss_e", dat_name="loss_e.dat")
        r3 = solve_3d(build_box_grillage_3d(
            **BASE, stage_tension_kN=P_TOTAL_KN, stage_tension_s=S_M),
            out_dir=OUT / "curved", dat_name="curved.dat")
        m_pf = build_box_grillage_3d(
            **BASE, stage_tension_kN=P_TOTAL_KN, stage_tension_loss=LOSS,
            stage_tension_profile=PARABOLIC_PROFILE,
            stage_tension_Ap_mm2=1400.0, stage_tension_fpk_MPa=1860.0)
        m_pf_man = _manual_profile_model(m_pf)
        r_pf = solve_3d(m_pf, out_dir=OUT / "profile",
                        dat_name="profile.dat")
        r_pf_man = solve_3d(m_pf_man, out_dir=OUT / "profile_manual",
                            dat_name="profile_manual.dat")
    except Exception as e:                       # noqa: BLE001 - 要打印内核报错
        check("live 求解不抛异常", False, f"{type(e).__name__}: {str(e)[:180]}")
        return
    check("live 求解不抛异常", True)

    sp = r1["stage_prestress"]
    check("内核回传 9 束·阶段有效预加力", len(sp) == 9, str(sorted(sp)))
    check("每束 Pe = P·loss = 1000 kN",
          all(abs(v["Pe"] - P_LINE) < 1e-6 for v in sp.values()),
          str(sp.get((1, 1))))
    check("无外荷载对照：纵梁轴力≈0",
          all(abs(r0["final_beam"][(e, "i")]["N"]) < 1e-6
              for e in longitudinal_elements(build_box_grillage_3d(**BASE))),
          "")

    m = build_box_grillage_3d(**BASE)
    lon = longitudinal_elements(m)
    n1 = [r1["final_beam"][(e, "i")]["N"] for e in lon]
    check("逐跨张拉：每条纵梁成桥态轴力 = −P/n_lines",
          bool(n1) and max(abs(x + P_LINE) for x in n1) < 1e-6 * P_LINE,
          f"N∈[{min(n1):.0f}, {max(n1):.0f}] N")

    n2 = [r2["final_beam"][(e, "i")]["N"] for e in lon]
    check("loss=0.85 → 轴力 = −0.85·P/n_lines",
          bool(n2) and max(abs(x + LOSS * P_LINE) for x in n2) < 1e-6 * P_LINE,
          f"N∈[{min(n2):.0f}, {max(n2):.0f}] N")
    check("loss=0.85 → 每束 Pe = 850 kN",
          all(abs(r2["stage_prestress"][k]["Pe"] - LOSS * P_LINE) < 1e-6
              for k in r2["stage_prestress"]))
    my = [abs(v["My"]) for (e, end), v in r2["final_beam"].items() if e in set(lon)]
    check("偏心束 e=−0.4 m 产生非零弯矩",
          bool(my) and max(my) > 1.0e3, f"max|My|={max(my, default=0):.3g} N·m")

    # 曲线筋：s<0 → 跨内上拱（uz>0），且不改变轴压闭式解。
    uz = [r3["final_disp"].get((51 + i, 3), 0.0) for i in (6, 22, 38)]
    check("s<0 → 跨内上拱（uz>0）", all(u > 0 for u in uz),
          " ".join(f"{u*1e3:.3f}mm" for u in uz))
    check("直线筋 s=0 无外荷载时不产生竖向位移",
          all(abs(r1["final_disp"].get((51 + i, 3), 0.0)) < 1e-12
              for i in (6, 22, 38)))
    check("曲线筋不破坏轴压闭式解",
          all(abs(r3["final_beam"][(e, "i")]["N"] + P_LINE) < 1e-6 * P_LINE
              for e in lon))

    # 逐节点 PROFILE：同一梁格直接求解 vs 独立手算节点荷载对拍。
    du, us, df, fs = _max_response_diff(r_pf, r_pf_man)
    check("PROFILE 曲线束 live 求解回传 9 束·Pe=P·loss",
          len(r_pf.get("stage_prestress", {})) == 9
          and all(abs(v["Pe"] - LOSS * P_LINE) < 1e-6
                  for v in r_pf.get("stage_prestress", {}).values()),
          str(r_pf.get("stage_prestress", {}).get((1, 1))))
    check("真实 3D 梁格 PROFILE 与独立手算节点荷载一致",
          us > 1e-9 and fs > 1e3
          and du <= max(1e-9, 1e-7 * us)
          and df <= max(1e-2, 1e-7 * fs),
          f"Δu={du:.3e} (u0={us:.3e}) ΔF={df:.3e} (F0={fs:.3e})")

    # opt-in 分项损失表：3D 梁格每跨每线束走 LOSSREF=1，Pe 与闭环轴力同源。
    loss_tab = _loss3d()
    model_l = build_box_grillage_3d(
        **BASE, stage_tension_kN=P_TOTAL_KN, stage_tension_e=E_M,
        stage_tension_loss_table=loss_tab)
    try:
        rl = solve_3d(model_l, out_dir=OUT / "lossref", dat_name="lossref.dat")
    except Exception as e:                       # noqa: BLE001
        check("分项损失表 live 求解不抛异常", False,
              f"{type(e).__name__}: {str(e)[:160]}")
        return
    check("分项损失表 live 求解不抛异常", True)
    sll = rl.get("stage_prestress_loss", {})
    spl = rl.get("stage_prestress", {})
    check("分项损失表回传 9 束·阶段明细",
          len(sll) == 9 and set(sll) == set(spl), str(sorted(sll))[:80])
    check("分项损失表 RATIO 与闭式一致且 Pe=P·RATIO",
          bool(sll) and all(abs(v.get("RATIO", 0.0) - LOSS_RATIO) < 1e-8
                            for v in sll.values())
          and all(abs(spl[k]["Pe"] - P_LINE * LOSS_RATIO) < 1e-5 * P_LINE
                  for k in spl), str(spl.get((1, 1))))
    n_l = [rl["final_beam"][(e, "i")]["N"] for e in lon]
    check("分项损失表 → 成桥态纵梁轴力 = −P·RATIO",
          bool(n_l) and max(abs(x + LOSS_RATIO * P_LINE) for x in n_l)
          < 1e-4 * P_LINE, f"N∈[{min(n_l, default=0):.0f}, {max(n_l, default=0):.0f}] N")
    check("横向对称：边线与中线跨中上拱一致",
          abs(r3["final_disp"].get((7, 3), 0.0)
              - r3["final_disp"].get((107, 3), 0.0)) < 1e-8)

    # 3D STAGEEVOL=1：三跨分别在 t0=7/30/100 d 张拉，成桥 t=100 d
    # 的轴力应分别对应 ratio(7,100)、ratio(30,100) 与 1.0。
    model_age = build_box_grillage_3d(
        **BASE, stage_tension_kN=P_TOTAL_KN, stage_tension_e=E_M,
        stage_tension_loss_table=_age_loss3d(),
        stage_times_days=(7.0, 30.0, 100.0))
    try:
        r_age = solve_3d(model_age, out_dir=OUT / "age_evolve",
                         dat_name="age_evolve.dat")
    except Exception as e:                       # noqa: BLE001
        check("3D STAGEEVOL live 求解不抛异常", False,
              f"{type(e).__name__}: {str(e)[:160]}")
        return
    check("3D STAGEEVOL live 求解不抛异常", True)
    want_ratios = [_age_ratio(7.0, 100.0), _age_ratio(30.0, 100.0), 1.0]
    rep_elems = [model_age.tendons[k * 3].elems[0] for k in range(3)]
    got_n = [r_age["final_beam"][(e, "i")]["N"] for e in rep_elems]
    check("3D STAGEEVOL 三跨成桥轴力按各自张拉龄期演化",
          all(abs(got_n[k] + P_LINE * want_ratios[k]) < 1e-4 * P_LINE
              for k in range(3)),
          " ".join(f"N{k}={got_n[k]:.1f}/{(-P_LINE*want_ratios[k]):.1f}"
                   for k in range(3)))
    check("3D STAGEEVOL 各张拉阶段即时 Pe=P 且 σl6=0",
          all(abs(v["Pe"] - P_LINE) < 1e-6 for v in r_age["stage_prestress"].values())
          and all(abs(v.get("SL6", -1.0)) < 1e-9
                  for v in r_age["stage_prestress_loss"].values()),
          str(r_age["stage_prestress"].get((1, 1))))
    st_rows = r_age.get("stage_prestress_state", {}).get("rows") or []
    st_last = {(r["tension_stage"], r["id"]): r
               for r in st_rows if r["stage"] == 3}
    check("3D STAGEEVOL 逐阶段状态历史 18 行（3+6+9）",
          r_age.get("stage_prestress_state", {}).get("status") == "state_ok"
          and len(st_rows) == 18
          and [sum(1 for r in st_rows if r["stage"] == k) for k in (1, 2, 3)]
          == [3, 6, 9],
          str(len(st_rows)))
    check("3D STAGEEVOL 阶段3 状态按各跨 t0 区分 Pe/LOSS",
          len(st_last) == 9
          and all(abs(st_last[(k + 1, 1)]["PE"] - P_LINE * want_ratios[k])
                  < 1e-4 * P_LINE for k in range(3))
          and all(abs(st_last[(k + 1, 1)]["LOSS"] - want_ratios[k]) < 1e-8
                  for k in range(3)),
          " ".join(f"T{k+1} PE={st_last[(k+1,1)]['PE']:.1f}"
                   for k in range(3) if (k + 1, 1) in st_last))

    # 结果层 → 报告层：明细表、校核、专章、HTML 出口。
    import solver_3d
    from report_3d import build_document, render_html
    # 报告模型带一点桥面荷载：全零荷载会让内力图的 ylim 退化成 0 区间，
    # matplotlib 抛 ylim 警告与本章无关，别让它污染回归输出。
    REP = {**BASE, "q_deck": 50e3}
    report_model = lambda **kw: build_box_grillage_3d(**{**REP, **kw})
    model_t = report_model(stage_tension_kN=P_TOTAL_KN,
                           stage_tension_loss=LOSS, stage_tension_e=E_M)
    res = solver_3d.solve(model_t, out_dir=OUT / "report", kind="grillage3d")
    check("SolveResult.stage_prestress 承接 9 束",
          len(res.stage_prestress) == 9, str(len(res.stage_prestress)))
    tab = res.tables(model_t).get("stage_prestress_table")
    check("结果层出施工阶段预应力明细表",
          tab is not None and len(tab["rows"]) == 9
          and "Pe (kN)" in tab["headers"], "" if tab is None else str(tab["headers"]))
    check("明细表 Pe 列与内核同源",
          tab is not None and all(float(row[-1]) == LOSS * P_LINE / 1e3
                                  for row in tab["rows"]))
    model_lr = report_model(stage_tension_kN=P_TOTAL_KN,
                            stage_tension_e=E_M,
                            stage_tension_loss_table=_loss3d())
    res_lr = solver_3d.solve(model_lr, out_dir=OUT / "report_lossref",
                             kind="grillage3d")
    tab_lr = res_lr.tables(model_lr).get("prestress_loss_table")
    check("分项损失表进 SolveResult 与高级结果视图",
          len(res_lr.stage_prestress_loss) == 9
          and tab_lr is not None and len(tab_lr["rows"]) == 9
          and "prestress_loss_table" in wc.collect_advanced_tables(
              res_lr, model_lr, is_3d=True), "" if tab_lr is None else "")
    model_psc = report_model(stage_tension_kN=P_TOTAL_KN,
                             stage_tension_loss=LOSS, stage_tension_e=E_M,
                             stage_tension_Ap_mm2=1400.0,
                             stage_tension_Ep_GPa=200.0,
                             stage_tension_fpk_MPa=1860.0)
    res_psc = solver_3d.solve(model_psc, out_dir=OUT / "report_psc",
                              kind="grillage3d")
    tabs_psc = res_psc.tables(model_psc)
    psc_tab = tabs_psc.get("tendon_psc_table")
    want_sig = LOSS * P_LINE / 0.0014 / 1e6
    check("3D 梁格主桥自动出 PSC / 几何 / 候选表",
          all(k in tabs_psc for k in (
              "tendon_schedule_table", "tendon_geometry_table",
              "tendon_profile_table", "tendon_equivalence_table",
              "tendon_psc_table"))
          and psc_tab is not None and len(psc_tab["rows"]) == 9,
          "" if psc_tab is None else str(len(psc_tab["rows"])))
    check("PSC 表 σpe=Pe/Ap 与上限同源",
          psc_tab is not None
          and abs(float(psc_tab["rows"][0][4]) - want_sig) < 0.02
          and psc_tab["rows"][0][5] == "1395.0"
          and psc_tab["rows"][0][6] == "99.11"
          and psc_tab["rows"][0][-1] == "信息性通过",
          str(psc_tab["rows"][0] if psc_tab else None)[:120])
    psc_checks = [c for c in res_psc.checks(model_psc)
                  if "0.75 fpk" in c.name]
    check("有效预应力未超过 0.75 fpk 校核出现且通过",
          bool(psc_checks) and all(c.passed for c in psc_checks),
          str([(c.name, c.passed) for c in psc_checks])[:100])
    check("Ap/Ep/fpk 不改变 3D 梁格 .dat", model_psc.to_dat() == model_t.to_dat())
    rep_psc = build_document(res_psc, model_psc,
                             out_dir=OUT / "report_psc_doc")
    check("报告出钢束几何与 PSC 辅助表章",
          any(b.get("type") == "h1"
              and b.get("text") == "钢束几何与 PSC 辅助表（设计辅助）"
              for b in rep_psc.blocks)
          and "tendon_psc_table" in rep_psc.tables)
    check("PSC 表进入工作台高级结果视图",
          {"tendon_geometry_table", "tendon_psc_table"}
          <= set(wc.collect_advanced_tables(res_psc, model_psc, is_3d=True)))
    names = [c.name for c in res.checks(model_t)]
    check("校核出「有效预加力为正」",
          any("有效预加力为正" in n for n in names))
    check("校核出「有效预加力合计」",
          any("有效预加力合计" in n for n in names))
    rep = build_document(res, model_t)
    check("报告出「施工阶段预应力」专章与其表",
          any(b.get("type") == "h1" and b.get("text") == "施工阶段预应力"
              for b in rep.blocks)
          and any(b.get("type") == "table"
                  and b.get("key") == "stage_prestress_table"
                  for b in rep.blocks))
    html = render_html(rep)
    check("HTML 出口含专章且无 ** 残留",
          "施工阶段预应力" in html and "**" not in html)
    model_0 = report_model()
    check("未张拉模型不凭空造章",
          not any(b.get("key") == "stage_prestress_table"
                  for b in build_document(
                      solver_3d.solve(model_0, out_dir=OUT / "none_doc",
                                      kind="grillage3d"),
                      model_0).blocks))


#: 12 个建造器默认 `.dat` 的 sha256 前 16 位（2026-11-18 全量切换后刷新）。
#: 这是默认输出的黄金对拍：改默认输出行 / 包络乘子 / 积分权重必须刷新本表，
#: 并在 FEM-Eigen/CHANGELOG.md 写数值依据。
DEFAULT_DAT_SHA = {
    "beam": "63093dbf87e2c54a",
    "ps_beam": "ea8ee5edf8ad36e0",
    "arch": "cdf5d3175778c56a",
    "arch_3d": "96147d9fa5c86443",
    "truss": "de23ea23554569ff",
    # 2026-11-20 荷载双写：顶层 *CLOAD + 阶段 *STAGE_LOAD 同值；线性报告器与
    # 阶段求解器各读一段，哈希随之刷新（旧值 6a5749b5907096d6）。
    "truss_3d": "ffca6358aa60bc7c",
    "beam_bridge": "5771177801ba2730",
    "grillage3d": "fbd10208e5a52f96",
    "cable_stayed_2d": "e3c8d2f735ab89d9",
    "cable_stayed": "8a1f870f5e286412",
    "suspension_2d": "bab979987f61d4ee",
    "suspension": "97c755c84c75d155",
    # 第 8 个桥型 beam7（七自由度薄壁梁）默认 .dat（第 77 条补）
    "beam7": "f0007ecf68616dbf",
}


def wide_numbering() -> None:
    """紧凑分块编号：默认哈希已刷新、宽参数号段自洽、live 闭式解同源。"""
    print("\n[5] 紧凑编号：默认 .dat 黄金哈希 + 宽参数自洽 + live 闭式解")
    for (kind, dim), b in BUILDERS.items():
        if b == "discrete":
            # 离散机构是第 13 格（非桥型），不在 12 格 DEFAULT_DAT_SHA 冻结范围；
            # 其默认 .dat 由 verify_discrete_spec / verify_discrete_nl 锁定。
            continue
        dat = ModelDoc(kind, dict(DEFAULTS[b]), dimension=dim).to_dat()
        h = hashlib.sha256(dat.encode()).hexdigest()[:16]
        check(f"默认 .dat 黄金哈希：{b}", h == DEFAULT_DAT_SHA[b],
              f"{h} / {DEFAULT_DAT_SHA[b]}")

    cases = (
        ("n_lines5", dict(n_lines=5, stage_tension_kN=P_TOTAL_KN), 5),
        ("panel1", dict(panel=1.0, stage_tension_kN=P_TOTAL_KN), N_LINES),
        ("n_lines7_panel1",
         dict(n_lines=7, panel=1.0, stage_tension_kN=P_TOTAL_KN), 7),
    )
    for name, kw, nl in cases:
        m = build_box_grillage_3d(**{**BASE, **kw})
        eids = [e.id for e in m.elements]
        nids = [n.id for n in m.nodes]
        eset = set(eids)
        act = [x for s in m.stages for x in s.activate]
        chains = [ps for s in m.stages for ps in s.prestress]
        errs, _ = validate_model_3d(m)
        check(f"宽参 {name}：节点/单元号唯一",
              len(set(nids)) == len(nids) and len(set(eids)) == len(eids),
              f"{len(nids)} 节点 / {len(eids)} 单元")
        check(f"宽参 {name}：引用完整性无硬错误", not errs, str(errs[:1])[:80])
        check(f"宽参 {name}：阶段激活恰好覆盖全部单元一次",
              sorted(act) == sorted(eids), f"{len(act)} / {len(eids)}")
        check(f"宽参 {name}：每跨每线一束且链引用完整",
              len(chains) == len(m.stages) * nl
              and all(all(e in eset for e in ps.elems) for ps in chains),
              f"{len(chains)} 束")

    if not fem_eigen_3d_available():
        print("  SKIP  宽参 live（未找到 example_3d_grillage.exe；CI 仅检出源码）")
        return
    for name, kw, nl in cases[:2]:
        m = build_box_grillage_3d(**{**BASE, **kw})
        try:
            r = solve_3d(m, out_dir=OUT / "wide" / name, dat_name="wide.dat")
        except Exception as e:                   # noqa: BLE001 - 要打印内核报错
            check(f"宽参 {name} live 求解不抛异常", False,
                  f"{type(e).__name__}: {str(e)[:160]}")
            continue
        check(f"宽参 {name} live 求解不抛异常", True)
        p_line = P_TOTAL_KN * 1e3 / nl
        sp = r["stage_prestress"]
        check(f"宽参 {name} 内核回传 {len(m.stages)*nl} 束有效预加力",
              len(sp) == len(m.stages) * nl
              and all(abs(v["Pe"] - p_line) < 1e-6 for v in sp.values()),
              f"{len(sp)} 束")
        lon = longitudinal_elements(m)
        ns = [r["final_beam"][(e, "i")]["N"] for e in lon
              if (e, "i") in r["final_beam"]]
        check(f"宽参 {name} 成桥态纵梁轴力 = −P/n_lines",
              bool(ns) and max(abs(x + p_line) for x in ns) < 1e-6 * p_line,
              f"N∈[{min(ns, default=0):.0f}, {max(ns, default=0):.0f}] N")


def main() -> int:
    print("=" * 78)
    print("3D 梁格逐跨施工张拉入口（离线 + ModelDoc + live + 报告 + 编号容量）")
    print("=" * 78)
    offline()
    doc_chain()
    live()
    wide_numbering()
    n_pass = sum(1 for ok, _, _ in RESULTS if ok)
    print("\n" + "=" * 78)
    print(f"  {n_pass}/{len(RESULTS)} 通过")
    return 0 if n_pass == len(RESULTS) else 1


if __name__ == "__main__":
    sys.exit(main())
