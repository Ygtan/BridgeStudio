#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""连续梁施工图级设计组合与活载挠度 Midas 在线逐值对拍。

与 `verify_midas_continuous_beam_design.py`（线弹性单工况 DL 的位移/反力/
梁端内力）不同，本脚本把 JTG D60-2015 基本组合（γ_G=1.2 不利 / 1.0 有利，
γ_Q=1.4）、频遇组合（G+0.7Q）与汽车活载挠度（L₁/600）送进 Midas 逐值对拍：

1. BridgeStudio 侧：对 CB01/CB02/CB03 构造显式等效节点力永久荷载 G 与
   一个汽车活载布置 Q（均布等效节点力 + 跨中集中布置），调
   `solve_action_combinations_2d` 得到逐截面完整 N/My/Vz 并发设计状态；
   再用 `solve_2d` 对 G、Q、1.2G+1.4Q、1.0G+1.4Q、G+0.7Q 各工况求位移、
   支座反力与梁端内力。
2. Midas 侧：以 `/db/STLD` + `/db/CNLD` 建立上述 5 个静力荷载工况，一次
   `/doc/anal` 后用 `/post/table` 读取 DISPLACEMENTG / REACTIONG / BEAMFORCE
   逐值比对。

边界声明（如实）：
- Midas 侧重建的是**等效组合节点荷载工况**，不是 Midas 原生荷载组合表，
  也不是 Midas 原生移动荷载包络；在线弹性下与原生线性组合代数等价。
- 汽车活载 Q 用固定布置的等效节点力代表一个完整并发加载状态，不主张
  覆盖 JTG 车道移动荷载全包络；挠度判据为 L₁/600（JTG D60-2015 表 4.3.2，
  不计冲击）。
- 需 Midas Civil NX GUI/API 在线；离线时返回退出码 2（BLOCKED），
  不注册进 CI，绝不写成 PASS。
"""
from __future__ import annotations

import copy
import json
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "cases"))

CASES = ("CB01", "CB02", "CB03")
SOURCES = {
    "CB01": ("CB01_two_span_continuous_beam", "cb01_2span"),
    "CB02": ("CB02_three_span_continuous_beam", "cb02_3span"),
    "CB03": ("CB03_selfweight", "cb03_selfweight"),
}
# 工况名 -> (γ_G, γ_Q)
COMB_FACTORS = {
    "DL": (1.0, 0.0),      # 永久基准 G
    "LL": (0.0, 1.0),      # 汽车布置 Q（活载挠度）
    "ULU": (1.2, 1.4),     # 基本组合，永久不利
    "ULF": (1.0, 1.4),     # 基本组合，永久有利
    "FREQ": (1.0, 0.7),    # 频遇组合
}
ATOL_DISP, RTOL_DISP = 1e-9, 2e-3
ATOL_FORCE, RTOL_FORCE = 1e-2, 2e-4
SIGNIFICANT = {"disp": 1e-9, "reac": 1e-6, "beam": 1e-6}


def _checker(kind: str):
    atol, rtol = (ATOL_DISP, RTOL_DISP) if kind == "disp" else (ATOL_FORCE, RTOL_FORCE)
    state = {"n": 0, "bad": 0, "worst": 0.0, "worst_at": "", "samples": []}

    def check(name: str, a: float, b: float) -> None:
        diff = abs(a - b)
        state["n"] += 1
        if diff > atol + rtol * max(abs(a), abs(b)):
            state["bad"] += 1
        if abs(b) >= SIGNIFICANT[kind]:
            rel = diff / abs(b)
            if rel > state["worst"]:
                state["worst"], state["worst_at"] = rel, name
        if len(state["samples"]) < 2:
            state["samples"].append(f"{name}: {a:.6e} vs {b:.6e}")

    return state, check


def _loads(spec):
    """G 取原模型自重+均布荷载的一致节点力折算；Q 为跨中集中布置。

    与 `midas_batch_compare.nodalized_force_ref` 同源：两侧施加完全相同的
    节点力向量（含等效节点弯矩），保证 Midas 与 FEM 线性方程组一致。
    """
    from bridge_spec import NodalLoadDef
    import midas_case_export as mce

    nod, _ = mce.nodalize(spec)
    g = {(int(ld.node), int(ld.dof)): float(ld.value)
         for ld in nod.nodal_loads}
    coord = {int(n.id): float(n.x) for n in spec.nodes}
    # Q：每个计算跨的跨中 2 个节点施加竖向集中力（单车道一个完整布置状态）
    supports = sorted({int(b.node) for b in spec.boundaries
                       if "2" in str(getattr(b, "dofs", ""))})
    q: dict[tuple[int, int], float] = {}
    for s1, s2 in zip(supports, supports[1:]):
        x1, x2 = coord[s1], coord[s2]
        mid = 0.5 * (x1 + x2)
        candidates = sorted((nid for nid, x in coord.items()
                             if x1 < x < x2), key=lambda nid: abs(coord[nid] - mid))[:2]
        for nid in candidates:
            q[(nid, 2)] = q.get((nid, 2), 0.0) - 180e3
    return nod, (NodalLoadDef(node=n, dof=d, value=v)
                 for (n, d), v in sorted(q.items())), g, q


def _spec_with(nod, mapping: dict[tuple[int, int], float]):
    from bridge_spec import NodalLoadDef
    s = nod.model_copy(deep=True)
    s.nodal_loads = [NodalLoadDef(node=n, dof=d, value=v)
                     for (n, d), v in sorted(mapping.items())]
    s.lanes = []
    return s


def _combined(g, q, gg: float, gq: float) -> dict[tuple[int, int], float]:
    out = {}
    for k in set(g) | set(q):
        out[k] = gg * g.get(k, 0.0) + gq * q.get(k, 0.0)
    return out


def _write_midas_loads(api, cases_loads: dict[str, dict[tuple[int, int], float]], case: str):
    """写入多工况 STLD + CNLD；按节点合并各工况 ITEMS，2D dof 1/2/3 -> FX/FY/MZ。"""
    # 必须先 DELETE 旧 STLD/CNLD：POST 不会替换已有键以外的工况（静默失败）
    api._req("DELETE", "/db/STLD", {}, timeout=60)
    api._req("DELETE", "/db/CNLD", {}, timeout=60)
    api.post("/db/STLD", {"Assign": {
        str(i + 1): {"NAME": nm, "TYPE": "D", "DESC": f"{case}:{nm}"}
        for i, nm in enumerate(COMB_FACTORS)}})
    cnld = {"Assign": {}}
    for nm, mapping in cases_loads.items():
        for (nid, dof), val in mapping.items():
            if val == 0.0:
                continue
            fld = {1: "FX", 2: "FY", 3: "MZ"}.get(dof)
            if fld is None:
                continue
            item = cnld["Assign"].setdefault(str(nid), {"ITEMS": []})
            target = next((x for x in item["ITEMS"] if x.get("LCNAME") == nm), None)
            if target is None:
                target = {"ID": len(item["ITEMS"]) + 1, "LCNAME": nm,
                          "GROUP_NAME": "", "FX": 0.0, "FY": 0.0, "FZ": 0.0,
                          "MX": 0.0, "MY": 0.0, "MZ": 0.0}
                item["ITEMS"].append(target)
            target[fld] = float(val)
    return api.post("/db/CNLD", cnld)


def main() -> int:
    import midas_batch_compare as mbc
    from bridge_spec import BridgeSpec
    from solve_2d import solve_2d
    from action_combinations_2d import (
        LoadDeltaAction2D, LoadDeltaCase2D, solve_action_combinations_2d)
    from live_state_concurrent import DEFAULT_RULES
    from ansys_bridge import parse_fem_result

    api = mbc.MidasAPI(timeout=120)
    try:
        st, data = api.get_raw("/db/NODE", timeout=30)
        err = str(data.get("error", {}).get("message", "")) if isinstance(data, dict) else ""
        if st >= 400 or "client does not exist" in err:
            raise RuntimeError(f"HTTP {st} {err}")
    except Exception as exc:  # noqa: BLE001
        print(f"BLOCKED: Midas 云端 API 客户端未连接或不可用：{type(exc).__name__}: {exc}")
        print("请先启动 Midas Civil NX GUI，并在「工具 → API 设置」确认状态=已连接。")
        return 2

    work = ROOT / "out" / "midas_design_combo"
    work.mkdir(parents=True, exist_ok=True)
    failed = []
    report = []
    for case in CASES:
        cdir, stem = SOURCES[case]
        m = json.loads((ROOT / "cases" / cdir / f"{stem}.model.json").read_text(encoding="utf-8"))
        spec = BridgeSpec.model_validate(m)
        nod, q_loads, g, q = _loads(spec)
        q_loads = list(q_loads)
        # 1) BridgeStudio 并发组合引擎（G + 一个 Q 状态的完整 N/My/Vz 状态）
        base = _spec_with(nod, g)
        ac = solve_action_combinations_2d(
            base, [LoadDeltaAction2D(key="Q", cases=(LoadDeltaCase2D(
                state_id="Q1", nodal_loads=tuple(q_loads)),))],
            DEFAULT_RULES, work / case / "ac")
        # 2) BridgeStudio 各组合工况 FEM 解（位移/反力/梁端内力）
        ref = {}
        for nm, (gg, gq) in COMB_FACTORS.items():
            s = _spec_with(nod, _combined(g, q, gg, gq))
            r = solve_2d(s, out_dir=work / case / nm, dat_name=f"{case.lower()}_{nm}.dat")
            fem = parse_fem_result(pathlib.Path(r.dat_path).with_suffix(".result"))
            ref[nm] = {"res": r, "fem": fem}
        # 3) Midas 同模型多工况求解
        mbc.build_model(api, spec, case)
        cases_loads = {nm: _combined(g, q, gg, gq)
                       for nm, (gg, gq) in COMB_FACTORS.items()}
        st, d = _write_midas_loads(api, cases_loads, case)
        if "error" in d:
            raise RuntimeError(f"CNLD: {d['error']}")
        mcb_path = ROOT / "out" / f"midas_{case.lower()}_design.mcb"
        api.post("/doc/saveas", {"Argument": str(mcb_path)})
        st, d = api.post("/doc/anal", {}, timeout=180)
        if "error" in d:
            raise RuntimeError(f"anal: {d['error']}")

        def table(ttype, comps=None, unit=None):
            # MidasAPI.table() 默认只查 DL(ST)；组合工况必须逐工况指定 LOAD_CASE_NAMES
            rows_out = []
            for nm in COMB_FACTORS:
                arg = {"TABLE_NAME": "cmp", "TABLE_TYPE": ttype,
                       "STYLES": {"FORMAT": "Scientific", "PLACE": 12},
                       "LOAD_CASE_NAMES": [f"{nm}(ST)"]}
                if comps is not None:
                    arg["COMPONENTS"] = comps
                if unit is not None:
                    arg["UNIT"] = unit
                r = api._req("POST", "/post/table", {"Argument": arg}, timeout=90)
                d = r["data"]
                if not r["ok"] or "error" in d:
                    raise RuntimeError(f"{ttype}/{nm}: {str(d)[:200]}")
                tab = next((v for v in d.values()
                            if isinstance(v, dict) and "DATA" in v and "HEAD" in v), None)
                if tab:
                    rows_out.extend(dict(zip(tab["HEAD"], row)) for row in tab["DATA"])
            return rows_out

        disp_rows = table("DISPLACEMENTG",
                          ["Node", "Load", "DX", "DY", "DZ", "RX", "RY", "RZ"],
                          unit={"DIST": "M"})
        reac_rows = table("REACTIONG", ["Node", "Load", "FX", "FY", "MZ"])
        beam_rows = table("BEAMFORCE")

        states = {nm: {k: _checker(k) for k in ("disp", "reac", "beam")}
                  for nm in COMB_FACTORS}
        for drow in disp_rows:
            nm = str(drow.get("Load", "")).split("(")[0]
            if nm not in states:
                continue
            n = int(float(drow["Node"]))
            f = ref[nm]["fem"]["disp"].get(n)
            if f is None:
                continue
            states[nm]["disp"][1](f"N{n}-UX", float(drow["DX"]), f["u"])
            states[nm]["disp"][1](f"N{n}-UY", float(drow["DY"]), f["v"])
            states[nm]["disp"][1](f"N{n}-ROTZ", float(drow["RZ"]), f["rot"])
        for drow in reac_rows:
            nm = str(drow.get("Load", "")).split("(")[0]
            if nm not in states:
                continue
            n = int(float(drow["Node"]))
            fld = {1: "FX", 2: "FY", 3: "MZ"}
            for (rn, dof), rv in ref[nm]["fem"]["reaction"].items():
                if rn == n and dof in fld:
                    states[nm]["reac"][1](f"N{n}-{fld[dof]}", float(drow[fld[dof]]), rv)
        part_t = {"I[1]": 0.0, "1/4": 0.25, "2/4": 0.5, "3/4": 0.75}
        for drow in beam_rows:
            nm = str(drow.get("Load", "")).split("(")[0]
            if nm not in states:
                continue
            part = str(drow["Part"])
            if part not in part_t:
                continue
            eid = int(float(drow["Elem"]))
            f = ref[nm]["fem"]["force"].get(eid)
            if f is None:
                continue
            t = part_t[part]
            m_t = f["M1"] + t * (f["M2"] - f["M1"])
            states[nm]["beam"][1](f"E{eid}:{part}-N", float(drow["Axial"]), f["N1"])
            states[nm]["beam"][1](f"E{eid}:{part}-V", -float(drow["Shear-y"]), f["V1"])
            states[nm]["beam"][1](f"E{eid}:{part}-M", float(drow["Moment-z"]), m_t)

        # 4) 并发组合引擎一致性与活载挠度 L1/600
        cons = {"env_consistent": True}
        for sec, envs in ac.envelopes.items():
            g_st = ac.permanent_states[sec][0]
            q_st = ac.action_states["Q"][sec][0]
            ult = envs["ultimate"]
            u_vec = {c: 1.2 * g_st.components[c] + 1.4 * q_st.components[c]
                     for c in ("N", "My", "Vz")}
            f_vec = {c: 1.0 * g_st.components[c] + 1.4 * q_st.components[c]
                     for c in ("N", "My", "Vz")}
            cons["env_consistent"] &= all(
                abs(ult.min_values[c] - min(u_vec[c], f_vec[c])) <= 1e-6 * max(1.0, abs(u_vec[c]))
                and abs(ult.max_values[c] - max(u_vec[c], f_vec[c])) <= 1e-6 * max(1.0, abs(u_vec[c]))
                for c in ("N", "My", "Vz"))
        coord = {int(n.id): float(n.x) for n in spec.nodes}
        supports = sorted({int(b.node) for b in spec.boundaries
                           if "2" in str(getattr(b, "dofs", ""))})
        sxs = sorted(coord[n] for n in supports)
        span = max(b - a for a, b in zip(sxs, sxs[1:]))
        q_def = max(abs(v["v"]) for v in ref["LL"]["fem"]["disp"].values())
        lim = span / 600.0
        cons["live_deflection_mm"] = q_def * 1000.0
        cons["L1_over_600_mm"] = lim * 1000.0
        cons["deflection_ok"] = q_def <= lim

        bad = sum(s[0]["bad"] for d in states.values() for s in d.values())
        n_all = sum(s[0]["n"] for d in states.values() for s in d.values())
        worst = max((s[0]["worst"] for d in states.values() for s in d.values()), default=0.0)
        ok = bad == 0 and cons["env_consistent"] and cons["deflection_ok"]
        item = {
            "case": case, "ok": ok, "checks": n_all, "bad": bad,
            "worst_rel": worst, "span_m": span,
            "live_deflection_mm": cons["live_deflection_mm"],
            "L1_over_600_mm": cons["L1_over_600_mm"],
            "env_consistent": cons["env_consistent"],
            "deflection_ok": cons["deflection_ok"],
            "by_case": {nm: {k: {"checks": d[k][0]["n"], "bad": d[k][0]["bad"],
                                 "worst_rel": d[k][0]["worst"]}
                             for k in ("disp", "reac", "beam")}
                        for nm, d in states.items()},
        }
        report.append(item)
        print(f"{'PASS' if ok else 'FAIL'}  {case}  {json.dumps(item, ensure_ascii=False)}")
        if not ok:
            failed.append(case)
    (work / "design_combo_report.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"\n{len(CASES) - len(failed)}/{len(CASES)} 设计组合/挠度对拍通过；失败：{failed or '无'}")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
