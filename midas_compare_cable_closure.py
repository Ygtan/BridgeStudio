"""§51 Midas 多目标 ULFC → FEM 一次调索闭环（DB LIVE + FEM 真跑）。

复用 §49 已验证的 PTNS+ULFC 本体端点，把**三条**索的基线与目标一次写入
Midas 并 GET 回读；经 `midas_cable_tuning` 转成多目标，再用
`midas_cable_tuning_closure` 一次写入 FEM 阶段、真跑、逐索核对残差。

§56 新增 **FEM 双内核口径刻画**（不依赖 Midas 云端）：同一组目标索力分别走
`grillage3d`（初应变等效荷载）与 `stage_nl`（无应力索长 L0 迭代），接
`build_stage_audit` 统一审计表，逐索记录 T/L0/解析锚点/自重口径。这是 FEM
自身可审计证据，**不是**与 Midas 施工结果的逐值对拍——本机非线性施工分析
云端超时、结果表不可读；线性施工结果表虽可读，但两端固定索的 PTNS 轴力
被支座吸收为 0，不构成可对照真值。

边界：只证明 DB 本体数据回读 + FEM 目标命中闭环；Midas 未知荷载系数
优化结果表在本机不可读，不反算优化因子，不宣称 FEM≡Midas 优化结果。
"""
from __future__ import annotations

import argparse
import json
import sys
import uuid
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

from midas_api_client import MidasAPI  # noqa: E402
from midas_cable_tuning import (  # noqa: E402
    CABLE_TUNING_ENDPOINTS, convert_midas_cable_tuning,
)
from midas_cable_tuning_closure import (  # noqa: E402
    SCOPE_NOTE, apply_targets_to_stage, build_multi_cable_stage_model,
    run_cable_tuning_closure,
)
from cable_stage_audit import build_stage_audit  # noqa: E402
from solver_3d import solvers, solve as solve_registered  # noqa: E402

OUT = ROOT / "out"
RESULT = OUT / "midas_cable_closure_result.json"
RESULT_DUAL = OUT / "midas_cable_closure_dual_result.json"

DUAL_SCOPE_NOTE = (
    "§56 FEM 双内核口径刻画：grillage3d 走初应变等效荷载、stage_nl 走"
    "无应力索长 L0 迭代；同一组 Midas ULFC 目标索力构造斜索+自重+弹簧端"
    "模型真跑，逐索记录 T/L0 与解析锚点。§57 进一步用 2×2×2 全因子把"
    "两内核 L0 差归因到几何/自重/内核口径：约 96% 来自几何设定不同，"
    "同口径内核差约 0.14%；stage_nl 固定端无法命中目标索力，已登记剔除。"
    "这是 FEM 自身口径的可审计证据，不是与 Midas 施工结果的逐值对拍"
    "（本机非线性施工分析云端超时、结果表不可读；线性施工两端固定索 "
    "PTNS 轴力被支座吸收为 0）。"
)

# 三条索：Midas 单元 1/2/3；基线 TENSION 与 ULFC 目标均为 TONF。
SPECS = [
    {"elem": 1, "baseline": 120.0, "target": 100.0},
    {"elem": 2, "baseline": 130.0, "target": 110.0},
    {"elem": 3, "baseline": 140.0, "target": 90.0},
]
TONF_TO_N = 9806.65

PASS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    ok = bool(ok)
    PASS.append((name, ok, detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name:<38} {detail}")


def midas_run() -> dict:
    api = MidasAPI(timeout=120)
    api._req("POST", "/doc/saveas",
             {"Argument": str(OUT / f"cable_closure_prev_{uuid.uuid4().hex[:8]}.mcb")},
             timeout=60)
    api._req("POST", "/doc/new", {}, timeout=60)

    def post(path: str, body: dict) -> None:
        r = api._req("POST", path, body, timeout=90)
        if r["status"] >= 400 or "error" in str(r["data"]):
            raise RuntimeError(f"{path}: {str(r['data'])[:200]}")

    post("/db/MATL", {"Assign": {"1": {
        "TYPE": "USER", "NAME": "STEEL",
        "PARAM": [{"P_TYPE": 2, "ELAST": 2.0e11, "POISN": 0.3,
                   "THERMAL": 0.0, "DEN": 0.0, "MASS": 0.0}]}}})
    post("/db/SECT", {"Assign": {"1": {
        "SECTTYPE": "VALUE", "SECT_NAME": "CBL", "CALC_OPT": False,
        "SECT_BEFORE": {"OFFSET_PT": "CC", "SHAPE": "SB",
                        "USE_SHEAR_DEFORM": False, "USE_WARPING_EFFECT": False,
                        "SECT_I": {"vSIZE": [1.0, 1.0, 0, 0, 0, 0, 0, 0],
                                   "BUILT_FLAG": 0,
                                   "STIFF": {"AREA": 0.01, "RXX": 1e-6,
                                             "RYY": 1e-6, "RZZ": 1e-6}}}}}})
    nodes = {"1": {"X": 0, "Y": 0, "Z": 0}, "2": {"X": 10, "Y": 0, "Z": 0},
             "3": {"X": 0, "Y": 2, "Z": 0}, "4": {"X": 10, "Y": 2, "Z": 0},
             "5": {"X": 0, "Y": 4, "Z": 0}, "6": {"X": 10, "Y": 4, "Z": 0}}
    post("/db/NODE", {"Assign": nodes})
    elems = {}
    for row, s in enumerate(SPECS):
        n1, n2 = 2 * row + 1, 2 * row + 2
        elems[str(s["elem"])] = {
            "TYPE": "TRUSS", "MATL": 1, "SECT": 1,
            "NODE": [n1, n2], "ANGLE": 0.0,
        }
    post("/db/ELEM", {"Assign": elems})

    # 三个张拉工况各给一条索的 PTNS 基线（避免同一单元多工况被拒）。
    stld = {str(i + 1): {"NAME": f"PRET{i + 1}", "TYPE": "PS",
                         "DESC": f"pretension cable {i + 1}"}
            for i in range(len(SPECS))}
    post("/db/STLD", {"Assign": stld})
    ptns_items = {
        str(i + 1): {"ITEMS": [{"ID": i + 1, "LCNAME": f"PRET{i + 1}",
                                "TENSION": s["baseline"]}]}
        for i, s in enumerate(SPECS)
    }
    post("/db/PTNS", {"Assign": ptns_items})

    ulfc = {}
    for i, s in enumerate(SPECS):
        ulfc[str(i + 1)] = {
            "NAME": f"C{i + 1}-TARGET", "TYPE": "TRUSS", "OBJ_ID": s["elem"],
            "POINT": 0, "COMP": 0, "EQ": True, "bVALUE": True,
            "VALUE": s["target"], "OtherObject": 0,
        }
    post("/db/ULFC", {"Assign": ulfc})

    ptns_read = api._req("GET", CABLE_TUNING_ENDPOINTS["pretension"],
                         timeout=90)["data"]
    ulfc_read = api._req("GET", CABLE_TUNING_ENDPOINTS["constraints"],
                         timeout=90)["data"]
    check("Midas PTNS 三基线回读",
          len((ptns_read.get("PTNS") or {})) == 3,
          str(list((ptns_read.get("PTNS") or {}).keys())))
    check("Midas ULFC 三目标回读",
          len((ulfc_read.get("ULFC") or {})) == 3,
          str(list((ulfc_read.get("ULFC") or {}).keys())))

    mcb = OUT / "midas_cable_closure.mcb"
    api._req("POST", "/doc/saveas", {"Argument": str(mcb)}, timeout=60)
    return {"mcb": str(mcb), "ptns": ptns_read, "ulfc": ulfc_read}


def fem_dual_kernel_probe(targets_N: dict[int, float]) -> dict[str, Any]:
    """同一组目标分别走两条内核路径 + 统一审计表；不请求 Midas 云端。

    ``grillage3d`` 用既有口径（水平索、无自重），``stage_nl`` 用斜索+自重+
    弹簧端（更接近无应力索长施工口径）。两路都写目标、真跑、逐索核对并记录
    T/L0/解析锚点，差异由审计表定位到项。任一内核缺席按 SKIP 登记，不虚报。
    """
    out: dict[str, Any] = {}
    profiles = (
        ("grillage3d", {}),
        ("stage_nl", {"drop_m": 5.0, "real_W": 7700.0, "spring_k": 1.0e7}),
    )
    for kind, opts in profiles:
        spec = solvers().get(kind)
        if spec is None or not spec.available():
            out[kind] = {"status": "SKIP", "reason": f"{kind} 内核缺席"}
            check(f"§56 {kind} 内核缺席（跳过）", True, "SKIP")
            continue
        model = build_multi_cable_stage_model(targets_N, **opts)
        written = apply_targets_to_stage(targets_N, model.stages[0])
        out_dir = OUT / "cable_closure_dual" / kind
        res = solve_registered(model, kind=kind, out_dir=str(out_dir),
                               dat_name=f"dual_{kind}.dat")
        audit = build_stage_audit(model, res, solver_kind=kind)
        rows: list[dict[str, Any]] = []
        for elem, target in sorted(targets_N.items()):
            got = (getattr(res, "stage_cables", {}) or {}).get((1, elem))
            achieved = float(got.get("T", 0.0)) if got else 0.0
            l0 = float(got.get("L0", 0.0)) if got else 0.0
            residual = (abs(achieved - target) / target
                        if target > 0.0 else float("inf"))
            rows.append({"elem": int(elem), "target_N": float(target),
                         "achieved_N": achieved, "L0_m": l0,
                         "residual_rel": residual})
        all_hit = (written == len(targets_N) and bool(rows)
                   and all(r["residual_rel"] <= 1e-3 for r in rows))
        check(f"§56 {kind} 三索命中", all_hit,
              f"{[r['residual_rel'] for r in rows]}")
        check(f"§56 {kind} 审计表同源",
              len(audit.rows) == len(targets_N)
              and audit.solver_kind == kind,
              f"rows={len(audit.rows)} kind={audit.solver_kind}")
        check(f"§56 {kind} 不宣称 Midas 等价",
              "不宣称 FEM≡Midas" in audit.scope_note)
        out[kind] = {
            "status": "OK",
            "solver": str(getattr(res, "solver", "") or ""),
            "kind": str(getattr(res, "kind", kind)),
            "written": written,
            "rows": rows,
            "audit": audit.as_dict(),
            "tables": audit.tables(),
        }
    if "grillage3d" in out and out["grillage3d"].get("status") == "OK" \
            and out.get("stage_nl", {}).get("status") == "OK":
        g = {r["elem"]: r["L0_m"] for r in out["grillage3d"]["rows"]}
        n = {r["elem"]: r["L0_m"] for r in out["stage_nl"]["rows"]}
        diffs = {str(e): abs(g[e] - n[e]) / g[e] if g[e] else 0.0
                 for e in g if e in n}
        out["L0_rel_diff_by_kernel"] = diffs
        check("§56 两内核 L0 口径差被登记", bool(diffs)
              and all(v >= 0.0 for v in diffs.values()),
              str({k: f"{v:.2e}" for k, v in diffs.items()}))

        # §57：把混杂差拆成因子主效应，不再把 0.11 直接写成内核差。
        from cable_l0_attribution import run_l0_attribution
        attribution = run_l0_attribution(
            200000.0, out_dir=OUT / "cable_closure_attribution")
        out["l0_attribution"] = attribution.as_dict()
        out["l0_attribution_tables"] = attribution.tables()
        check("§57 L0 差已归因到几何",
              attribution.geometry_share > 0.80
              and attribution.baseline_L0_m > 0.0
              and attribution.decomposition_residual_rel < 0.01,
              f"归一化几何占比 {attribution.geometry_share:.1%}，"
              f"几何/总gap {attribution.geometry_over_gap:.1%}，"
              f"内核效应 {attribution.effects[2].delta_L0_m:+.5f} m，"
              f"残差 {attribution.decomposition_residual_rel:.2%}")
        check("§57 stage_nl 固定端不参与归因被如实登记",
              any(not r.stage_nl_hit for r in attribution.rows)
              and any(("未命中" in i) or ("求解失败" in i)
                      for i in attribution.issues),
              f"issues={len(attribution.issues)}")
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--offline", action="store_true",
                    help="只跑 FEM 双内核口径刻画，不请求 Midas 云端")
    args = ap.parse_args()

    check("端点与 §49 一致", CABLE_TUNING_ENDPOINTS == {
        "pretension": "/db/PTNS", "constraints": "/db/ULFC"})

    if args.offline:
        midas = {"status": "SKIP_OFFLINE",
                 "reason": "--offline：只跑 §56 FEM 侧口径刻画"}
    else:
        try:
            midas = midas_run()
        except Exception as exc:  # noqa: BLE001
            check("Midas 本体回读可达", False, f"{type(exc).__name__}: {exc}"[:200])
            midas = {"status": "SKIP", "reason": f"{type(exc).__name__}: {exc}"[:300]}

    targets = {s["elem"]: s["target"] * TONF_TO_N for s in SPECS}
    dual = fem_dual_kernel_probe(targets)

    if "ptns" in midas and "ulfc" in midas:
        conv = convert_midas_cable_tuning(
            midas["ptns"], midas["ulfc"],
            force_scale_to_N=TONF_TO_N, force_unit="TONF",
            element_map={s["elem"]: s["elem"] for s in SPECS})
        check("三目标转换无拒绝", conv.issues == [] and len(conv.target_tensions_N) == 3,
              f"issues={conv.issues} targets={conv.target_tensions_N}")
        for s in SPECS:
            check(f"单元 {s['elem']} 目标换算",
                  abs(conv.target_tensions_N.get(s["elem"], 0.0)
                      - s["target"] * TONF_TO_N) < 1e-6,
                  f"{conv.target_tensions_N.get(s['elem']):g} N")

        model = build_multi_cable_stage_model(conv.target_tensions_N)
        out = OUT / "cable_closure_fem"
        closure = run_cable_tuning_closure(
            model, conv.target_tensions_N, out_dir=str(out),
            dat_name="closure.dat", rtol=1e-5)
        check("FEM 三索一次闭环全命中",
              closure.all_converged and len(closure.rows) == 3
              and not closure.issues,
              f"{[r.residual_rel for r in closure.rows]} issues={closure.issues}")
        closure_payload = closure.as_dict()
    else:
        conv_payload = {"status": "SKIP"}
        closure_payload = {"status": "SKIP"}

    n_pass = sum(1 for _, ok, _ in PASS if ok)
    midas_ok = "ptns" in midas and "ulfc" in midas
    status = "LIVE" if midas_ok and n_pass > 2 else "SKIP"
    payload = {
        "section": "§51",
        "status": status,
        "summary": {"pass": n_pass, "total": len(PASS)},
        "scope_note": SCOPE_NOTE,
        "dual_kernel": dual,
        "dual_scope_note": DUAL_SCOPE_NOTE,
        "midas": midas,
        "conversion": conv.as_dict() if midas_ok else conv_payload,
        "closure": closure_payload,
        "checks": [{"name": n, "ok": ok, "detail": d} for n, ok, d in PASS],
        "boundary": (
            "Midas 未知荷载系数优化结果表在本机不可读；本节只证明 DB 本体 "
            "PTNS/ULFC 回读 + FEM 多目标索力命中，不反算优化因子，"
            "不宣称 FEM≡Midas 优化结果。§56 FEM 双内核口径刻画不是 Midas "
            "施工结果逐值对拍（本机非线性分析云端超时、线性固定端 PTNS "
            "轴力为 0）。"),
    }
    OUT.mkdir(exist_ok=True)
    # 离线模式写独立证据，避免覆盖 §51 LIVE 证据（旧守卫依赖它判 LIVE/SKIP）。
    target = RESULT_DUAL if args.offline else RESULT
    target.write_text(json.dumps(payload, ensure_ascii=False, indent=2),
                      encoding="utf-8")
    print(f"\n§51/§56: {n_pass}/{len(PASS)} status={status}")
    print(f"证据: {target}")
    return 0 if n_pass == len(PASS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
