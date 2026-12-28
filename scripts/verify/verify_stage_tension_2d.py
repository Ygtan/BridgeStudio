"""verify_stage_tension_2d.py
=============================
第五类工程性老坑 ②：界面「逐跨施工」补齐张拉入口的端到端回归。

以前 `beam_bridge` 的 `staged=True` 只拆阶段 + 二期铺装，阶段预应力
（`*STAGE_PRESTRESS`）内核早就支持，BridgeStudio 却既没有字段、也不写
`.dat`、界面更没有控件，用户只能手写 `.dat` 或调 API。本脚本锁住这条链：

1. 离线：默认口径逐位不变；P>0 时每跨阶段写一条 `*STAGE_PRESTRESS`；
   非法参数（未开 staged / 单跨 / loss 越界）硬报错，不静默忽略。
2. ModelDoc：DEFAULTS / FIELDS / `param_rows()` / `validate()` / `to_dat()`
   走的是同一条链，控件只在开了逐跨施工时出现。
3. live：`example_stage.exe` 能解带阶段预应力的 `.dat`；无外荷载时三跨
   成桥态轴力 = −P·loss（每跨一束张拉，等效荷载法的自平衡力对），
   端部偏心束产生非零弯矩。中间跨两端都不锁 dof1，内核若仍抛错会在这里挂掉。
4. 曲线线形（第 74 批）：归一化 PARABOLIC/POLYLINE JSON 经
   `stage_tension_profile` 按梁节点采样为内核向下为正的 `*STAGE_PRESTRESS
   PROFILE=`；常量偏心与 E1/E2 对拍、曲线与独立手算节点荷载对拍，PSC 束长/伸长量
   与 ModelDoc/工作台控件同源。

理论口径：等效荷载法把 Pe=P·loss 换成梁组轴向缩短与端部偏心弯矩，
不是 TENDON 的筋-混凝土协同，也不含 JTG 3362 分项损失。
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

import sys
import math
import json
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

import psc_stage_2d
import report_2d
import workbench_config as wc
from bridge_spec import build_beam_bridge
from model_doc import DEFAULTS, ModelDoc
from solve_2d import solve_2d, solve_2d_available

OUT = Path(__file__).resolve().parents[2] / "out" / "verify_stage_tension_2d"
RESULTS: list[tuple[bool, str, str]] = []

# 无外荷载：让成桥态内力只由预应力产生，oracle 才能写成干净闭式解。
BASE = dict(span=90.0, n_spans=3, udl_kN=0.0, gravity=0.0)
PE = 1000.0e3           # 1000 kN/跨
PARABOLIC_PROFILE = {
    "profile": "PARABOLIC", "e0": -0.3, "e1": -0.1, "sag": -0.4,
}
POLYLINE_PROFILE = {
    "profile": "POLYLINE",
    "points": [{"s": 0.0, "e": 0.1}, {"s": 0.3, "e": -0.6},
               {"s": 0.7, "e": 0.5}, {"s": 1.0, "e": -0.2}],
}


def check(name: str, ok: bool, detail: str = "") -> None:
    RESULTS.append((ok, name, detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  {detail}" if detail else ""))


def _prestress_block(dat: str) -> list[str]:
    """取 `*STAGE_PRESTRESS` 段的数据行（不含段头/注释/空行）。"""
    if "*STAGE_PRESTRESS\n" not in dat:
        return []
    tail = dat.split("*STAGE_PRESTRESS\n", 1)[1]
    block = tail.split("\n\n", 1)[0]
    return [l.strip() for l in block.splitlines()
            if l.strip() and not l.strip().startswith(("!", "*"))]


def _tendon_curve_length(spec, ps) -> float:
    """独立按节点坐标与 E1/E2/F 或 PROFILE 重建 2D 束线折线长度（m）。"""
    nodes = {n.id: (n.x, n.y) for n in spec.nodes}
    elems = {e.id: e for e in spec.elements}
    chain: list[int] = []
    for i, eid in enumerate(ps.elems):
        e = elems[eid]
        chain = [e.n1, e.n2] if i == 0 else chain + [e.n2]
    p0, p1 = nodes[chain[0]], nodes[chain[-1]]
    span = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
    tx, ty = (p1[0] - p0[0]) / span, (p1[1] - p0[1]) / span
    nx, ny = -ty, tx
    pts = []
    for nid in chain:
        bx, by = nodes[nid]
        s = max(0.0, min(span, (bx - p0[0]) * tx + (by - p0[1]) * ty))
        xi = s / span
        profile = list(getattr(ps, "profile", None) or [])
        if profile:
            if len(profile) != len(chain):
                raise ValueError("PROFILE 点数与链节点数不一致")
            ev = float(profile[len(pts)])
        else:
            ev = ((1.0 - xi) * ps.E1 + xi * ps.E2
                  + 4.0 * ps.F * xi * (1.0 - xi))
        pts.append((bx - ev * nx, by - ev * ny))
    return sum(math.hypot(pts[k + 1][0] - pts[k][0],
                          pts[k + 1][1] - pts[k][1])
               for k in range(len(pts) - 1))


def _expected_local_profile(spec: dict, s_values: list[float]) -> list[float]:
    """用户口径（向上为正）归一化线形的独立手算 oracle。"""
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


def _manual_profile_spec(spec):
    """把阶段 PROFILE 束替换为独立手算的全局节点荷载，保留其余阶段数据。"""
    from bridge_spec import StageLoadDef

    m = spec.model_copy(deep=True)
    nodes = {n.id: n for n in m.nodes}
    elems = {e.id: e for e in m.elements}
    for st in m.stages:
        acc: dict[tuple[int, int], float] = {}
        for ld in st.loads:
            acc[(ld.node, ld.dof)] = acc.get((ld.node, ld.dof), 0.0) + ld.value
        for ps in st.prestresses:
            if not ps.profile:
                continue
            edges = [elems[eid] for eid in ps.elems]
            chain = [edges[0].n1] + [e.n2 for e in edges]
            p0, p1 = nodes[chain[0]], nodes[chain[-1]]
            dx, dy = p1.x - p0.x, p1.y - p0.y
            span = math.hypot(dx, dy)
            tx, ty = dx / span, dy / span
            nx, ny = -ty, tx
            acc3: dict[int, list[float]] = {nid: [0.0, 0.0, 0.0]
                                            for nid in chain}
            pe = ps.P * ps.loss
            for k in range(len(chain) - 1):
                b0, b1 = nodes[chain[k]], nodes[chain[k + 1]]
                q0 = (b0.x - ps.profile[k] * nx, b0.y - ps.profile[k] * ny)
                q1 = (b1.x - ps.profile[k + 1] * nx,
                      b1.y - ps.profile[k + 1] * ny)
                ddx, ddy = q1[0] - q0[0], q1[1] - q0[1]
                seg = math.hypot(ddx, ddy)
                fx, fy = pe * ddx / seg, pe * ddy / seg
                r0 = (q0[0] - b0.x, q0[1] - b0.y)
                r1 = (q1[0] - b1.x, q1[1] - b1.y)
                acc3[chain[k]][0] += fx
                acc3[chain[k]][1] += fy
                acc3[chain[k]][2] += r0[0] * fy - r0[1] * fx
                acc3[chain[k + 1]][0] -= fx
                acc3[chain[k + 1]][1] -= fy
                acc3[chain[k + 1]][2] += r1[0] * (-fy) - r1[1] * (-fx)
            for nid, vals in acc3.items():
                for dof, val in enumerate(vals, 1):
                    if abs(val) > 1e-12:
                        key = (nid, dof)
                        acc[key] = acc.get(key, 0.0) + val
        st.prestresses = []
        st.loads = [StageLoadDef(node=nd, dof=dof, value=val)
                    for (nd, dof), val in sorted(acc.items())
                    if abs(val) > 1e-12]
    return m


def _max_response_diff(a, b) -> tuple[float, float, float, float]:
    da, db = a.final_disp, b.final_disp
    keys = set(da) | set(db)
    du = max((abs(da.get(k, 0.0) - db.get(k, 0.0)) for k in keys), default=0.0)
    us = max((abs(da.get(k, 0.0)) for k in keys), default=0.0)
    fa, fb = a.final_beam, b.final_beam
    comps = ("N", "My", "Vz")
    fk = set(fa) | set(fb)
    df = max((abs(fa.get(k, {}).get(c, 0.0) - fb.get(k, {}).get(c, 0.0))
              for k in fk for c in comps), default=0.0)
    fs = max((abs(fa.get(k, {}).get(c, 0.0)) for k in fk for c in comps),
             default=0.0)
    return du, us, df, fs


def offline() -> None:
    print("\n[1] 离线：默认口径、段格式与非法参数")
    plain = build_beam_bridge(**BASE, staged=True)
    default = build_beam_bridge(**BASE, staged=True,
                                stage_tension_kN=0.0,
                                stage_tension_e=0.0,
                                stage_tension_loss=1.0)
    check("默认张拉力 0 → .dat 逐位不变",
          plain.to_dat() == default.to_dat())
    check("默认不写 *STAGE_PRESTRESS",
          "*STAGE_PRESTRESS" not in default.to_dat())

    spec = build_beam_bridge(**BASE, staged=True,
                             stage_tension_kN=1000.0,
                             stage_tension_e=0.4,
                             stage_tension_loss=0.85)
    rows = _prestress_block(spec.to_dat())
    check("3 跨各写一条阶段预应力", len(rows) == 3, f"{len(rows)} 行")
    check("阶段号 1/2/3 逐跨递增",
          [r.split()[0] for r in rows] == ["1", "2", "3"],
          " ".join(r.split()[0] for r in rows))
    check("每跨 ELEM 为连续单元段",
          all(f"ELEM={a}" in r for r, a in zip(rows, ["1-30", "31-60", "61-90"])),
          " / ".join(r.split()[1] for r in rows))
    check("P 换算成 N 且写 LOSS",
          all("P=1e+06" in r and "LOSS=0.85" in r for r in rows),
          rows[0][:60] if rows else "—")
    check("端部偏心 E1=E2=e 写出",
          all("E1=0.4" in r and "E2=0.4" in r and "F=0" in r for r in rows))
    spec_f = build_beam_bridge(
        **BASE, staged=True, stage_tension_kN=1000.0,
        stage_tension_e=0.0, stage_tension_loss=0.85,
        stage_tension_F=0.5, stage_tension_Ap_mm2=1400.0,
        stage_tension_Ep_GPa=195.0, stage_tension_fpk_MPa=1860.0)
    frows = _prestress_block(spec_f.to_dat())
    check("stage_tension_F 进入 StagePrestressDef 并写 F=0.5",
          all(abs(s.prestresses[0].F - 0.5) < 1e-12 for s in spec_f.stages)
          and len(frows) == 3 and all("F=0.5" in r for r in frows),
          frows[0][:80] if frows else "—")
    spec_f0 = build_beam_bridge(
        **BASE, staged=True, stage_tension_kN=1000.0,
        stage_tension_e=0.4, stage_tension_loss=0.85,
        stage_tension_F=0.0)
    check("F 默认 0 不改变既有 .dat", spec_f0.to_dat() == spec.to_dat())
    l_curve = _tendon_curve_length(spec_f, spec_f.stages[0].prestresses[0])
    psc_f = psc_stage_2d.evaluate(spec_f, {"status": "force_ok", "rows": [
        {"stage": k + 1, "id": 1, "P": 1.0e6, "PE": 0.85e6}
        for k in range(3)]})
    frow = (psc_f.get("rows") or [[""]])[0]
    elong_f = 0.5 * (PE + 0.85 * PE) * l_curve / (0.0014 * 1.95e11) * 1000.0
    check("2D 阶段 PSC 曲线束长度按离散束线重建",
          l_curve > 30.0 and psc_f.get("status") == "ok"
          and abs(float(frow[6]) - l_curve) < 1e-3
          and abs(float(frow[7]) - elong_f) < 0.05,
          f"L={frow[6]} vs {l_curve:.4f}, dl={frow[7]} vs {elong_f:.2f}")

    # 第 74 批：归一化曲线 JSON → 每跨 *STAGE_PRESTRESS PROFILE=（向上→向下换号）。
    spec_p = build_beam_bridge(
        **BASE, staged=True, stage_tension_kN=1000.0,
        stage_tension_profile=PARABOLIC_PROFILE,
        stage_tension_loss=0.85, stage_tension_Ap_mm2=1400.0,
        stage_tension_Ep_GPa=195.0, stage_tension_fpk_MPa=1860.0)
    per = 90 // 3
    s_nodes = [j / per for j in range(per + 1)]
    want_kernel = [-v for v in _expected_local_profile(PARABOLIC_PROFILE, s_nodes)]
    check("2D PARABOLIC JSON 逐跨按梁节点采样并换算内核向下为正",
          len(spec_p.stages) == 3
          and all(len(s.prestresses[0].profile) == per + 1
                  and all(abs(a - b) < 1e-12
                          for a, b in zip(s.prestresses[0].profile, want_kernel))
                  and s.prestresses[0].E1 == 0.0
                  and s.prestresses[0].E2 == 0.0
                  and s.prestresses[0].F == 0.0
                  for s in spec_p.stages),
          f"首跨 {len(spec_p.stages[0].prestresses[0].profile)} 点")
    prows = _prestress_block(spec_p.to_dat())
    check("2D 阶段 .dat 每跨写 PROFILE=",
          len(prows) == 3 and all("PROFILE=" in r for r in prows)
          and all("ELEM=" in r and "P=1e+06" in r and "LOSS=0.85" in r
                  for r in prows), prows[0][:100] if prows else "—")
    l_prof = _tendon_curve_length(spec_p, spec_p.stages[0].prestresses[0])
    psc_p = psc_stage_2d.evaluate(spec_p, {"status": "force_ok", "rows": [
        {"stage": k + 1, "id": 1, "P": 1.0e6, "PE": 0.85e6}
        for k in range(3)]})
    prow = (psc_p.get("rows") or [[""]])[0]
    elong_p = 0.5 * (PE + 0.85 * PE) * l_prof / (0.0014 * 1.95e11) * 1000.0
    check("2D 阶段 PROFILE 的 PSC 束长与伸长量按逐节点线形",
          l_prof > 30.0 and psc_p.get("status") == "ok"
          and abs(float(prow[6]) - l_prof) < 1e-3
          and abs(float(prow[7]) - elong_p) < 0.05,
          f"L={prow[6]} vs {l_prof:.4f}, dl={prow[7]} vs {elong_p:.2f}")
    spec_poly = build_beam_bridge(
        **BASE, staged=True, stage_tension_kN=1000.0,
        stage_tension_profile=POLYLINE_PROFILE)
    want_poly = [-v for v in _expected_local_profile(POLYLINE_PROFILE, s_nodes)]
    check("2D POLYLINE JSON 逐节点采样与 .dat 写出",
          all(all(abs(a - b) < 1e-12
                  for a, b in zip(s.prestresses[0].profile, want_poly))
              for s in spec_poly.stages)
          and all("PROFILE=" in r for r in _prestress_block(spec_poly.to_dat())))

    prof_base = {**BASE, "staged": True, "stage_tension_kN": 1000.0}
    prof_bad = [
        (dict(stage_tension_profile="{bad"), "JSON 解析失败"),
        (dict(stage_tension_profile={"profile": "PARABOLIC", "oops": 1}),
         "存在未知键"),
        (dict(stage_tension_profile=PARABOLIC_PROFILE,
              stage_tension_e=0.1), "互斥"),
        (dict(stage_tension_profile=PARABOLIC_PROFILE,
              stage_tension_F=-0.1), "互斥"),
        (dict(stage_tension_profile={"profile": "PARABOLIC",
                                     "e0": 1.0, "sag": 1.0}),
         "超出截面半高"),
        (dict(stage_tension_profile=PARABOLIC_PROFILE,
              stage_tension_kN=0.0), "stage_tension_kN > 0"),
        (dict(stage_tension_profile=PARABOLIC_PROFILE,
              staged=False), "staged=True"),
    ]
    for extra, needle in prof_bad:
        try:
            build_beam_bridge(**{**prof_base, **extra})
            check(f"2D 曲线钢束线形非法参数硬报错：{needle}", False, "静默通过了")
        except ValueError as exc:
            check(f"2D 曲线钢束线形非法参数硬报错：{needle}",
                  needle in str(exc), str(exc)[:60])
    check("每阶段恰好挂一条 prestress",
          len(spec.stages) == 3 and all(len(s.prestresses) == 1 for s in spec.stages))
    check("有效系数进数据类",
          all(abs(s.prestresses[0].loss - 0.85) < 1e-12 for s in spec.stages))

    # 信息性 PSC 参数：只进 StagePrestressDef，不写 .dat。
    spec_psc = build_beam_bridge(
        **BASE, staged=True, stage_tension_kN=1000.0,
        stage_tension_e=0.4, stage_tension_loss=0.85,
        stage_tension_Ap_mm2=1400.0, stage_tension_Ep_GPa=195.0,
        stage_tension_fpk_MPa=1860.0)
    check("Ap/Ep/fpk 进入 StagePrestressDef",
          all(abs(s.prestresses[0].Ap - 0.0014) < 1e-12
              and abs(s.prestresses[0].Ep - 1.95e11) < 1.0
              and abs(s.prestresses[0].fpk - 1.86e9) < 1.0
              for s in spec_psc.stages))
    check("Ap/Ep/fpk 不改变 2D .dat", spec_psc.to_dat() == spec.to_dat())
    noap_psc = psc_stage_2d.evaluate(
        spec, {"status": "force_ok", "rows": [
            {"stage": k + 1, "id": 1, "P": 1.0e6, "PE": 0.85e6}
            for k in range(3)]})
    check("Ap=0 时 2D 阶段 PSC 表写未给 Ap",
          noap_psc.get("status") == "ok"
          and all(r[-1] == "未做：未给 Ap" for r in noap_psc["rows"]))
    check("无 force_ok 时不生成 2D PSC 表",
          psc_stage_2d.table(psc_stage_2d.evaluate(
              spec_psc, {"status": "force_no_output"})) is None)
    for kw, needle in [("stage_tension_Ap_mm2", -1.0),
                       ("stage_tension_Ep_GPa", 0.0),
                       ("stage_tension_fpk_MPa", 0.0)]:
        try:
            build_beam_bridge(**{**BASE, "staged": True, "n_spans": 3,
                                 "stage_tension_kN": 1000.0, kw: needle})
            check(f"PSC 非法参数硬报错：{kw}", False, "静默通过了")
        except ValueError as e:
            check(f"PSC 非法参数硬报错：{kw}", True, str(e)[:40])

    bad = [
        (dict(staged=False, n_spans=3, stage_tension_kN=1000.0), "未开逐跨施工"),
        (dict(staged=True, n_spans=1, stage_tension_kN=1000.0), "单跨"),
        (dict(staged=True, n_spans=3, stage_tension_kN=1000.0,
              stage_tension_loss=1.5), "loss>1"),
        (dict(staged=True, n_spans=3, stage_tension_kN=1000.0,
              stage_tension_loss=0.0), "loss=0"),
        (dict(staged=True, n_spans=3, stage_tension_kN=1000.0,
              stage_tension_F=float("nan")), "F 非有限"),
        (dict(staged=True, n_spans=3, stage_tension_kN=1000.0,
              stage_tension_e=0.4, stage_tension_F=0.8), "e+F 超半高"),
        (dict(staged=True, n_spans=3, stage_tension_kN=1000.0,
              stage_tension_F=1.2), "F 超半高"),
    ]
    for kw, label in bad:
        try:
            build_beam_bridge(**{**BASE, **kw})
            check(f"非法参数硬报错：{label}", False, "静默通过了")
        except ValueError as e:
            check(f"非法参数硬报错：{label}", True, str(e)[:36])


def doc_chain() -> None:
    print("\n[2] ModelDoc：默认参数、控件显隐、参数校验、.dat 同源")
    d = DEFAULTS["beam_bridge"]
    check("DEFAULTS 三个张拉键且默认不改口径",
          d.get("stage_tension_kN") == 0.0
          and d.get("stage_tension_e") == 0.0
          and d.get("stage_tension_F") == 0.0
          and d.get("stage_tension_profile_json") == ""
          and d.get("stage_tension_loss") == 1.0
          and d.get("stage_tension_Ap_mm2") == 0.0
          and d.get("stage_tension_Ep_GPa") == 195.0
          and d.get("stage_tension_fpk_MPa") == 1860.0)

    doc = ModelDoc("beam_bridge", dimension="2d")
    keys = lambda x: [f["key"] for row in x.param_rows() for f in row]
    check("未开逐跨施工时控件隐藏",
          "stage_tension_kN" not in keys(doc))
    doc.params["staged"] = True
    doc.params["n_spans"] = 3
    check("开了逐跨施工后三个控件齐全",
          all(k in keys(doc) for k in ("stage_tension_kN", "stage_tension_e",
                                       "stage_tension_F",
                                       "stage_tension_profile_json",
                                       "stage_tension_loss",
                                       "stage_tension_Ap_mm2",
                                       "stage_tension_Ep_GPa",
                                       "stage_tension_fpk_MPa")))

    doc.params.update(stage_tension_kN=1000.0, stage_tension_loss=0.85,
                      stage_tension_e=0.4)
    check("validate 通过", not doc.validate(), str(doc.validate())[:60])
    check("ModelDoc.to_dat 写出同一段",
          len(_prestress_block(doc.to_dat())) == 3)
    doc_prof = ModelDoc("beam_bridge", dict(DEFAULTS["beam_bridge"]),
                        dimension="2d")
    doc_prof.params.update(
        span=90.0, n_spans=3, udl=0.0, self_weight=False,
        staged=True, stage_tension_kN=1000.0,
        stage_tension_loss=0.85, stage_tension_e=0.0,
        stage_tension_F=0.0,
        stage_tension_profile_json=json.dumps(PARABOLIC_PROFILE),
        stage_tension_Ap_mm2=1400.0)
    check("ModelDoc 曲线线形 JSON validate 通过且写出 PROFILE",
          doc_prof.validate() == []
          and len(_prestress_block(doc_prof.to_dat())) == 3
          and all("PROFILE=" in r for r in _prestress_block(doc_prof.to_dat()))
          and doc_prof.to_dat() == build_beam_bridge(
              **BASE, staged=True, stage_tension_kN=1000.0,
              stage_tension_profile=PARABOLIC_PROFILE,
              stage_tension_loss=0.85, stage_tension_Ap_mm2=1400.0).to_dat(),
          "；".join(doc_prof.validate())[:70])
    for raw, needle, label in [
        ("{bad", "JSON 解析失败", "语法错误"),
        (json.dumps({"profile": "PARABOLIC", "oops": 1}),
         "存在未知键", "未知键"),
        (json.dumps({"profile": "PARABOLIC", "e0": 1.0, "sag": 1.0}),
         "超出截面半高", "超截面"),
    ]:
        d_bad = ModelDoc("beam_bridge", dict(DEFAULTS["beam_bridge"]),
                         dimension="2d")
        d_bad.params.update(
            staged=True, n_spans=3, stage_tension_kN=1000.0,
            stage_tension_e=0.0, stage_tension_F=0.0,
            stage_tension_profile_json=raw)
        errs = d_bad.validate()
        check(f"ModelDoc 2D 曲线线形中文校验：{label}",
              any(needle in e for e in errs), "；".join(errs)[:80])
    d_conf_profile = ModelDoc("beam_bridge", dict(DEFAULTS["beam_bridge"]),
                              dimension="2d")
    d_conf_profile.params.update(
        staged=True, n_spans=3, stage_tension_kN=1000.0,
        stage_tension_e=0.4,
        stage_tension_profile_json=json.dumps(PARABOLIC_PROFILE))
    check("ModelDoc 2D 曲线线形与标量 e/F 互斥校验",
          any("互斥" in e for e in d_conf_profile.validate()),
          "；".join(d_conf_profile.validate())[:80])
    d_zero_prof = ModelDoc("beam_bridge", dict(DEFAULTS["beam_bridge"]),
                           dimension="2d")
    d_zero_prof.params.update(
        staged=True, n_spans=3, stage_tension_kN=0.0,
        stage_tension_profile_json=json.dumps(PARABOLIC_PROFILE))
    check("ModelDoc 2D 曲线线形无张拉力被中文拦下",
          any("逐跨张拉力" in e for e in d_zero_prof.validate()),
          "；".join(d_zero_prof.validate())[:80])
    doc.params["stage_tension_F"] = 0.5
    check("ModelDoc F=0.5 validate 通过且写 F=0.5",
          not doc.validate()
          and all("F=0.5" in r for r in _prestress_block(doc.to_dat())))
    doc.params["stage_tension_F"] = 0.8
    check("ModelDoc e+F 超半高被拦下",
          any("e+F" in e or "跨中偏心" in e for e in doc.validate()),
          "；".join(doc.validate())[:70])
    doc.params["stage_tension_e"] = 0.0
    doc.params["stage_tension_F"] = 1.2
    check("ModelDoc F 超半高被拦下",
          any("曲线束下垂" in e and "半高" in e for e in doc.validate()),
          "；".join(doc.validate())[:70])
    doc.params["stage_tension_e"] = 0.4
    doc.params["stage_tension_F"] = 0.0
    check("ModelDoc 恢复 F=0 后重建", not doc.validate())
    dat_before_psc = doc.to_dat()
    doc.params.update(stage_tension_Ap_mm2=1400.0,
                      stage_tension_Ep_GPa=195.0,
                      stage_tension_fpk_MPa=1860.0)
    check("ModelDoc PSC 参数 validate 通过且不改 .dat",
          doc.validate() == [] and doc.to_dat() == dat_before_psc,
          str(doc.validate())[:60])
    # Python-only 参数不写 .dat，但参数内容哈希必须变化，界面据此隐藏旧结果。
    sha0 = doc.content_sha256
    for key, val, orig in [("stage_tension_Ap_mm2", 1500.0, 1400.0),
                           ("stage_tension_Ep_GPa", 200.0, 195.0),
                           ("stage_tension_fpk_MPa", 1900.0, 1860.0)]:
        doc.params[key] = val
        check(f"{key} 变化改变参数指纹且不改 .dat",
              doc.content_sha256 != sha0 and doc.to_dat() == dat_before_psc)
        doc.params[key] = orig
    app_src = ((Path(__file__).resolve().parents[2] / "app.py")).read_text(encoding="utf-8")
    check("2D 界面把参数指纹纳入结果失效判断",
          'params_sha256' in app_src and 'doc.content_sha256' in app_src
          and '_s2d.get("params_sha256"' in app_src)
    for key, val, needle in [("stage_tension_Ap_mm2", -1.0, "Ap"),
                             ("stage_tension_Ep_GPa", 0.0, "Ep"),
                             ("stage_tension_fpk_MPa", 0.0, "fpk")]:
        d_bad = ModelDoc("beam_bridge", dict(DEFAULTS["beam_bridge"]),
                         dimension="2d")
        d_bad.params.update(staged=True, n_spans=3,
                            stage_tension_kN=1000.0, **{key: val})
        check(f"ModelDoc PSC 参数中文校验：{needle}",
              any(needle in e for e in d_bad.validate()),
              "；".join(d_bad.validate())[:60])

    doc.params["h"] = 2.0
    doc.params["stage_tension_e"] = 2.0
    errs = doc.validate()
    check("偏心超出截面半高被拦下",
          any("钢束偏心" in e for e in errs), "；".join(errs)[:60])
    doc.params["stage_tension_e"] = 0.4
    doc.params["stage_tension_loss"] = 1.5
    check("loss>1 被拦下",
          any("总损失系数" in e for e in doc.validate()),
          "；".join(doc.validate())[:60])
    doc.params["stage_tension_loss"] = 0.85
    doc.params["staged"] = False
    check("未开 staged 却设张拉力被拦下",
          any("逐跨张拉" in e for e in doc.validate()),
          "；".join(doc.validate())[:60])


def live() -> None:
    print("\n[3] live：example_stage.exe 求解阶段预应力")
    if not solve_2d_available():
        print("  SKIP  live（未找到 example_stage.exe；CI 仅检出源码）")
        return
    OUT.mkdir(parents=True, exist_ok=True)
    try:
        r0 = solve_2d(build_beam_bridge(**BASE, staged=True),
                      out_dir=OUT / "no_tension", dat_name="no_tension.dat")
        r1 = solve_2d(build_beam_bridge(**BASE, staged=True,
                                        stage_tension_kN=1000.0),
                      out_dir=OUT / "tension", dat_name="tension.dat")
    except Exception as e:                       # noqa: BLE001 - 要打印内核报错
        check("live 求解不抛异常", False, f"{type(e).__name__}: {str(e)[:160]}")
        return
    check("live 求解不抛异常", True)
    check("3 个施工阶段全部解出",
          r1.stats.get("stages_solved") == 3, str(r1.stats.get("stages_solved")))

    n0 = [v["N"] for (e, end), v in r0.final_beam.items() if end == "i"]
    n1 = [v["N"] for (e, end), v in r1.final_beam.items() if end == "i"]
    check("无张拉对照：成桥态轴力≈0",
          bool(n0) and max(abs(x) for x in n0) < 1.0,
          f"max|N|={max((abs(x) for x in n0), default=0):.3g}")
    check("逐跨张拉：三跨成桥态轴力≈−Pe",
          bool(n1) and max(abs(x + PE) for x in n1) < 1e-3 * PE,
          f"N∈[{min(n1):.3g}, {max(n1):.3g}]" if n1 else "—")

    try:
        r2 = solve_2d(build_beam_bridge(**BASE, staged=True,
                                        stage_tension_kN=1000.0,
                                        stage_tension_loss=0.85,
                                        stage_tension_e=0.4),
                      out_dir=OUT / "tension_loss", dat_name="tension_loss.dat")
    except Exception as e:                       # noqa: BLE001
        check("loss/e 组合 live 求解不抛异常", False, str(e)[:120])
        return
    n2 = [v["N"] for (e, end), v in r2.final_beam.items() if end == "i"]
    m2 = [abs(v["My"]) for v in r2.final_beam.values()]
    check("loss=0.85 → 轴力≈−0.85Pe",
          bool(n2) and max(abs(x + 0.85 * PE) for x in n2) < 1e-3 * PE,
          f"N∈[{min(n2):.3g}, {max(n2):.3g}]" if n2 else "—")
    check("偏心束 e=0.4 m 产生非零端弯矩",
          bool(m2) and max(m2) > 1.0e3,
          f"max|My|={max(m2, default=0):.3g} N·m")

    spec_psc = build_beam_bridge(
        **BASE, staged=True, stage_tension_kN=1000.0,
        stage_tension_loss=0.85, stage_tension_e=0.4,
        stage_tension_Ap_mm2=1400.0, stage_tension_Ep_GPa=195.0,
        stage_tension_fpk_MPa=1860.0)
    r_psc = solve_2d(
        spec_psc, out_dir=OUT / "psc", dat_name="psc.dat",
        stage_force_detail=True)
    tb_psc = r_psc.prestress_stage_psc_tables().get(
        "prestress_stage_psc_table")
    sig_want = 0.85 * PE / 0.0014 / 1e6
    check("真实 2D 阶段 force_ok 派生 PSC 信息表",
          r_psc.prestress_stage_force.get("status") == "force_ok"
          and r_psc.prestress_stage_psc.get("status") == "ok"
          and tb_psc is not None and len(tb_psc["rows"]) == 3,
          str(r_psc.prestress_stage_psc.get("status")))
    check("2D PSC 表 σpe/0.75fpk 与伸长量同源",
          tb_psc is not None
          and abs(float(tb_psc["rows"][0][4]) - sig_want) < 0.02
          and tb_psc["rows"][0][5] == "1395.0"
          and tb_psc["rows"][0][-1] == "信息性通过"
          and abs(float(tb_psc["rows"][0][7]) - 101.65) < 0.05,
          str(tb_psc["rows"][0] if tb_psc else None)[:130])
    # 曲线阶段束：F 让阶段等效荷载产生竖向作用，并进入 PSC 束线长度/伸长量。
    spec_f = build_beam_bridge(
        **BASE, staged=True, stage_tension_kN=1000.0,
        stage_tension_e=0.0, stage_tension_loss=0.85,
        stage_tension_F=0.5, stage_tension_Ap_mm2=1400.0,
        stage_tension_Ep_GPa=195.0, stage_tension_fpk_MPa=1860.0)
    spec_fn = build_beam_bridge(
        **BASE, staged=True, stage_tension_kN=1000.0,
        stage_tension_e=0.0, stage_tension_loss=0.85,
        stage_tension_F=-0.5)
    r_f = solve_2d(spec_f, out_dir=OUT / "curved_pos",
                   dat_name="curved_pos.dat", stage_force_detail=True)
    r_fn = solve_2d(spec_fn, out_dir=OUT / "curved_neg",
                    dat_name="curved_neg.dat")
    mid_ids = [n.id for n in spec_f.nodes
               if any(abs(n.x - target) < 1e-6
                      for target in (15.0, 45.0, 75.0))]
    upos = [r_f.final_disp.get((nid, 2), 0.0) for nid in mid_ids]
    uneg = [r_fn.final_disp.get((nid, 2), 0.0) for nid in mid_ids]
    check("阶段曲线束 F=+0.5/-0.5 产生反向竖向位移",
          len(mid_ids) == 3 and all(x > 1.0e-5 for x in upos)
          and all(x < -1.0e-5 for x in uneg),
          f"upos={upos}, uneg={uneg}")
    nf = [v["N"] for (_, end), v in r_f.final_beam.items() if end == "i"]
    check("阶段曲线束不改变成桥态轴压",
          bool(nf) and max(abs(x + 0.85 * PE) for x in nf) < 1e-3 * PE,
          f"max|N+0.85Pe|={max((abs(x + 0.85 * PE) for x in nf), default=0):.3g}")
    tb_f = r_f.prestress_stage_psc_tables().get("prestress_stage_psc_table")
    frow = (tb_f or {}).get("rows", [[""]])[0]
    l_want = _tendon_curve_length(spec_f, spec_f.stages[0].prestresses[0])
    dl_want = 0.5 * (PE + 0.85 * PE) * l_want / (0.0014 * 1.95e11) * 1000.0
    check("曲线阶段束 PSC 表 L / 伸长量按离散束线",
          tb_f is not None and l_want > 30.0
          and abs(float(frow[6]) - l_want) < 1e-3
          and abs(float(frow[7]) - dl_want) < 0.05,
          f"L={frow[6]} vs {l_want:.4f}, dl={frow[7]} vs {dl_want:.2f}")
    # 阶段 PROFILE：真实内核求解 vs 独立手算节点荷载，并回读 PSC 束长。
    spec_p = build_beam_bridge(
        **BASE, staged=True, stage_tension_kN=1000.0,
        stage_tension_profile=PARABOLIC_PROFILE,
        stage_tension_loss=0.85, stage_tension_Ap_mm2=1400.0,
        stage_tension_Ep_GPa=195.0, stage_tension_fpk_MPa=1860.0)
    spec_p_man = _manual_profile_spec(spec_p)
    r_p = solve_2d(spec_p, out_dir=OUT / "profile", dat_name="profile.dat",
                   stage_force_detail=True)
    r_p_man = solve_2d(spec_p_man, out_dir=OUT / "profile_manual",
                       dat_name="profile_manual.dat")
    du, us, df, fs = _max_response_diff(r_p, r_p_man)
    check("真实 2D 阶段 PROFILE 位移与独立手算节点荷载一致",
          us > 1e-9 and fs > 1e3
          and du <= max(1e-9, 1e-6 * us)
          and df <= max(1e-3, 1e-6 * fs),
          f"Δu={du:.3e} (u0={us:.3e}) ΔF={df:.3e} (F0={fs:.3e})")
    check("真实 2D 阶段 PROFILE 写出 .dat 且内核解出 3 阶段",
          Path(r_p.dat_path).is_file()
          and "PROFILE=" in Path(r_p.dat_path).read_text(encoding="utf-8")
          and r_p.stats.get("stages_solved") == 3
          and r_p.prestress_stage_force.get("status") == "force_ok",
          str(r_p.stats.get("stages_solved")))
    tb_p = r_p.prestress_stage_psc_tables().get("prestress_stage_psc_table")
    prow = (tb_p or {}).get("rows", [[""]])[0]
    l_p = _tendon_curve_length(spec_p, spec_p.stages[0].prestresses[0])
    dl_p = 0.5 * (PE + 0.85 * PE) * l_p / (0.0014 * 1.95e11) * 1000.0
    check("真实 2D 阶段 PROFILE 的 PSC 表 L/伸长量同源",
          tb_p is not None and len(tb_p.get("rows") or []) == 3
          and abs(float(prow[6]) - l_p) < 1e-3
          and abs(float(prow[7]) - dl_p) < 0.05,
          f"L={prow[6]} vs {l_p:.4f}, dl={prow[7]} vs {dl_p:.2f}")
    rep_psc = report_2d.build_2d_document(r_psc, spec_psc)
    check("2D 报告自动消费阶段 PSC 信息表",
          "prestress_stage_psc_table" in rep_psc.tables
          and any(b.get("type") == "h1"
                  and b.get("text") == "2D 阶段 PSC 应力/伸长量信息表（信息性）"
                  for b in rep_psc.blocks))
    check("2D 阶段 PSC 表进入工作台高级结果视图",
          "prestress_stage_psc_table" in wc.collect_advanced_tables(
              r_psc, spec_psc, is_3d=False))
    check("默认不请求 stage_force 时不生成 PSC 表",
          r1.prestress_stage_psc.get("status") == "not_requested"
          and not r1.prestress_stage_psc_tables())


def main() -> int:
    print("=" * 78)
    print("逐跨施工张拉入口（离线 + live）")
    print("=" * 78)
    offline()
    doc_chain()
    live()
    n_pass = sum(1 for ok, _, _ in RESULTS if ok)
    print("\n" + "=" * 78)
    print(f"  {n_pass}/{len(RESULTS)} 通过")
    return 0 if n_pass == len(RESULTS) else 1


if __name__ == "__main__":
    sys.exit(main())
