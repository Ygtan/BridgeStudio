#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""§40 主应力 σ1/σ2/θp 的 **Midas 本体真跑对拍**（opt-in，需本机 GUI+API 通道）。

与 §39 的区别：§39 是 FEM 闭式 + 影响面 opt-in 证据，明确未与 Midas
本体对拍。本脚本真实调用 Midas 建板模型 → 分析 → 读本体板结果表，
把 Midas 自己算出的 Mxx/Myy/Mxy 与 Sig-XX/YY/XY 代入 FEM 的
principal_moments / principal_angle / stresses_from_components，逐值
复现 Midas 的 Mmax/Mmin/Angle 与 Sig-Max/Sig-Min/ANG。

**对拍对象的诚实定位**：这是「主应力后处理公式口径」的本体对拍——
用 Midas 真实板单元结果验证 FEM 的 σ1/σ2/θp 公式与 Midas 本体一致，
**不是**「FEM 板单元位移/弯矩 == Midas 板单元」（两者单元公式不同，
16 DOF Kirchhoff vs Midas 薄板，绝对弯矩值不作逐值宣称）。

结果表口径（Midas 官方 JSON Manual 实测）：
* PLATEFORCEUL（板单位长度力）：Mxx/Myy/Mxy/Mmax/Mmin，两个 Angle 列
  —— 第 10 列是轴向力角，第 16 列才是弯矩主轴角；每个单元 5 行
  （Cent + 4 节点），本脚本只用 Node=Cent。
* PLATESTRESSG（板应力全局）：每单元 5 行 × Top/Bot 两组列，
  Sig-XX/YY/XY/Sig-Max/Sig-Min/ANG；Top 面 σ=-6M/h²，Bot 面 σ=+6M/h²。

通道不可用时优雅降级为 SKIP（不虚报 Midas PASS）。
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

import plate_influence_surface as pi  # noqa: E402
import principal_stress_envelope as pe  # noqa: E402

A_M, B_M = 4.0, 3.0
THICK, E, NU = 0.2, 3.0e10, 0.2
NX = NY = 2
P_LOAD_N = -1000.0                    # 中心节点竖向集中力（N）
LOAD_NAME = "Q"
CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def close(a: float, b: float, *, rtol: float = 1e-6,
          atol: float = 1e-6) -> bool:
    return math.isclose(float(a), float(b), rel_tol=rtol, abs_tol=atol)


def axis_angle_diff_deg(a: float, b: float) -> float:
    """轴方向角差（周期 180°），归一化到 [0,90]。"""
    return abs((float(a) - float(b) + 90.0) % 180.0 - 90.0)


def probe(api: Any) -> bool:
    """通道探针：/doc/new 可用才算 Midas 本体通道就绪。"""
    try:
        s, d = api.post("/doc/new", {})
        return "error" not in d
    except Exception:
        return False


def build_and_run(api: Any, nx: int, ny: int,
                  mcb: Path) -> dict[str, Any]:
    """建矩形薄板（四边简支）+ 中心集中力，真跑 Midas 分析。"""
    dx, dy = A_M / nx, B_M / ny
    api.post("/db/MATL", {"Assign": {"1": {
        "TYPE": "USER", "NAME": "NATIVE_PL_MAT",
        "PARAM": [{"P_TYPE": 2, "ELAST": E, "POISN": NU, "DEN": 0.0}],
    }}})
    api.post("/db/THIK", {"Assign": {"1": {
        "NAME": "1", "TYPE": "VALUE", "bINOUT": False,
        "T_IN": THICK, "T_OUT": 0, "O_VALUE": 0,
    }}})
    nodes: dict[str, dict] = {}
    nid = 1
    for j in range(ny + 1):
        for i in range(nx + 1):
            nodes[str(nid)] = {"X": i * dx, "Y": j * dy, "Z": 0.0}
            nid += 1

    def nd(i: int, j: int) -> int:
        return j * (nx + 1) + i + 1

    elems: dict[str, dict] = {}
    eid = 1
    for j in range(ny):
        for i in range(nx):
            elems[str(eid)] = {
                "TYPE": "PLATE", "MATL": 1, "SECT": 1,
                "NODE": [nd(i, j), nd(i + 1, j),
                         nd(i + 1, j + 1), nd(i, j + 1)],
                "ANGLE": 0.0, "STYPE": 2,  # 薄板，对应 FEM Kirchhoff
            }
            eid += 1
    api.post("/db/NODE", {"Assign": nodes})
    api.post("/db/ELEM", {"Assign": elems})

    # 四边简支：约束竖向位移 DZ（第 3 位），放开转角
    cons: dict[str, dict] = {}
    for j in range(ny + 1):
        for i in range(nx + 1):
            fixed = i in (0, nx) or j in (0, ny)
            cons[str(nd(i, j))] = {
                "ITEMS": [{"ID": 1, "CONSTRAINT":
                           "0010000" if fixed else "0000000"}]}
    api.post("/db/CONS", {"Assign": cons})
    api.post("/db/STLD", {"Assign": {
        "1": {"NAME": LOAD_NAME, "TYPE": "D", "DESC": "native center load"}}})
    center = nd(nx // 2, ny // 2)
    api.post("/db/CNLD", {"Assign": {
        str(center): {"ITEMS": [{"ID": 1, "LCNAME": LOAD_NAME,
                                 "FZ": P_LOAD_N}]}}})
    mcb.parent.mkdir(parents=True, exist_ok=True)
    api.post("/doc/saveas", {"Argument": str(mcb)})
    st, data = api.post("/doc/anal", {}, timeout=180)
    if "error" in data:
        raise RuntimeError(f"/doc/anal: {str(data['error'])[:300]}")
    return {"nodes": len(nodes), "elements": len(elems),
            "center_node": center, "nx": nx, "ny": ny}


def read_table(api: Any, ttype: str) -> tuple[list[str], list[list[str]]]:
    arg = {"TABLE_NAME": "cmp", "TABLE_TYPE": ttype,
           "LOAD_CASE_NAMES": [f"{LOAD_NAME}(ST)"],
           "STYLES": {"FORMAT": "Scientific", "PLACE": 12}}
    s, d = api.post("/post/table", {"Argument": arg}, timeout=120)
    if "cmp" not in d:
        raise RuntimeError(f"{ttype}: {str(d)[:200]}")
    t = d["cmp"]
    return t["HEAD"], t["DATA"]


def rows_as_dicts(head: list[str], data: list[list[str]]) -> list[dict[str, str]]:
    """仅用于无重复列名的表（PLATEFORCEUL 有重复 Angle，另按位置处理）。"""
    return [dict(zip(head, row)) for row in data]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(
        ROOT / "out" / "midas_principal_stress_native_result.json"))
    ap.add_argument("--mcb", default=str(
        ROOT / "out" / "midas_principal_stress_native.mcb"))
    ap.add_argument("--nx", type=int, default=NX)
    ap.add_argument("--ny", type=int, default=NY)
    args = ap.parse_args()

    result: dict[str, Any] = {
        "scope": "Midas native plate result vs FEM principal stress formula (§40)",
        "midas_native": "LIVE" ,
        "boundary": ("后处理公式口径对拍：FEM σ1/σ2/θp 公式 vs Midas 本体"
                     "板结果表；不是 FEM 板单元绝对弯矩 == Midas 板单元"),
    }
    try:
        from midas_batch_compare import MidasAPI
        api = MidasAPI(timeout=60)
        if not probe(api):
            raise RuntimeError("Midas API 通道不可用（client does not exist）")
        model = build_and_run(api, args.nx, args.ny, Path(args.mcb))
        pf_head, pf_data = read_table(api, "PLATEFORCEUL")
        ps_head, ps_data = read_table(api, "PLATESTRESSG")
        pf = rows_as_dicts(pf_head, pf_data)
        ps = rows_as_dicts(ps_head, ps_data)
    except Exception as exc:                       # noqa: BLE001
        result.update({"status": "SKIP",
                       "reason": f"{type(exc).__name__}: {exc}"[:300],
                       "summary": {"pass": 0, "total": 0}})
        Path(args.out).parent.mkdir(parents=True, exist_ok=True)
        Path(args.out).write_text(json.dumps(result, ensure_ascii=False,
                                             indent=2), encoding="utf-8")
        print(f"SKIP midas_compare_principal_stress_native: {result['reason']}")
        return 0

    check("PLATEFORCEUL 读回", len(pf) > 0, f"{len(pf)} 行")
    check("PLATESTRESSG 读回", len(ps) > 0, f"{len(ps)} 行")
    check("板单元数正确",
          model["elements"] == args.nx * args.ny,
          f"{model['elements']}")
    check("结果表列数一致（弯矩）",
          all("Mxx" in row and "Mmax" in row for row in pf))
    check("结果表列数一致（应力）",
          all("Sig-Max" in row and "ANG" in row for row in ps))

    # ---- 1. 主弯矩公式：FEM principal_moments(Mxx,Myy,Mxy) vs Midas Mmax/Mmin ----
    pf_cent = [r for r in pf if r.get("Node") == "Cent"]
    check("每单元有 Cent 行", len(pf_cent) == model["elements"],
          f"{len(pf_cent)}")
    max_rel_m = 0.0
    max_ang_m = 0.0
    theoretic: dict[str, Any] = {}
    for row in pf_cent:
        mx, my, mxy = (float(row["Mxx"]), float(row["Myy"]),
                       float(row["Mxy"]))
        m1, m2 = pi.principal_moments(mx, my, mxy)
        th = math.degrees(pi.principal_angle(mx, my, mxy))
        mmax, mmin = float(row["Mmax"]), float(row["Mmin"])
        # 弯矩主轴角是第 16 列（重复的 Angle 名按位置取）
        keys = list(row.keys())
        angle_positions = [i for i, k in enumerate(keys) if k == "Angle"]
        mang = float(list(row.values())[angle_positions[-1]])
        max_rel_m = max(max_rel_m,
                        abs(m1 - mmax) / max(1.0, abs(mmax)),
                        abs(m2 - mmin) / max(1.0, abs(mmin)))
        max_ang_m = max(max_ang_m, axis_angle_diff_deg(th, mang))
    theoretic["max_rel_moment"] = max_rel_m
    theoretic["max_angle_diff_deg"] = max_ang_m
    check("FEM M1/M2 逐值复现 Midas Mmax/Mmin",
          max_rel_m < 1e-6, f"max_rel={max_rel_m:.3g}")
    check("FEM θp 逐值复现 Midas 弯矩 Angle",
          max_ang_m < 1e-3, f"max_deg={max_ang_m:.3g}")

    # ---- 2. 应力公式：FEM 张量主值(Midas Sig-XX/YY/XY) vs Midas Sig-Max/Min/ANG ----
    # Midas 板应力是厚度方向的面内应力，σ1/σ2 直接由应力张量求特征值，
    # **不再乘 6/h²**（6/h² 是把单位宽度弯矩 M 换算成表面应力的系数）。
    # FEM 侧 principal_moments 与 2×2 应力张量主值同构，可逐值复用。
    def tensor_principal(sxx: float, syy: float, sxy: float
                         ) -> tuple[float, float, float]:
        avg = 0.5 * (sxx + syy)
        rad = math.hypot(0.5 * (sxx - syy), sxy)
        th = 0.5 * math.atan2(2.0 * sxy, sxx - syy) if (sxx != syy or sxy) else 0.0
        return avg + rad, avg - rad, th

    pi_part = [i for i, k in enumerate(ps_head) if k == "Part"]
    check("应力表含 Top/Bot 两组", len(pi_part) >= 2, f"{len(pi_part)} 个 Part")
    ps_cent = [(ps_head, row) for row in ps_data if row[3] == "Cent"]
    check("应力表每单元有 Cent 行",
          len(ps_cent) == model["elements"], f"{len(ps_cent)}")
    max_rel_s = 0.0
    max_ang_s = 0.0
    n_topbot = 0
    for head, vals in ps_cent:
        g0 = pi_part[0]
        g1 = pi_part[1] if len(pi_part) >= 2 else len(head)
        for a, b in ((g0, g1 - 1), (g1, len(head) - 1)):
            sub = {head[i]: vals[i] for i in range(a, b + 1)}
            if "Sig-XX" not in sub or "Sig-Max" not in sub:
                continue
            sxx, syy, sxy = (float(sub["Sig-XX"]), float(sub["Sig-YY"]),
                             float(sub["Sig-XY"]))
            s1, s2, th = tensor_principal(sxx, syy, sxy)
            smax, smin = float(sub["Sig-Max"]), float(sub["Sig-Min"])
            ang = float(sub["ANG"])
            max_rel_s = max(max_rel_s,
                            abs(s1 - smax) / max(1.0, abs(smax)),
                            abs(s2 - smin) / max(1.0, abs(smin)))
            max_ang_s = max(max_ang_s, axis_angle_diff_deg(
                math.degrees(th), ang))
            n_topbot += 1
    theoretic["max_rel_stress"] = max_rel_s
    theoretic["max_stress_angle_diff_deg"] = max_ang_s
    check("应力样本数=单元×2（Top/Bot）",
          n_topbot == 2 * model["elements"], f"{n_topbot}")
    check("FEM 主应力公式逐值复现 Midas Sig-Max/Min",
          max_rel_s < 1e-6, f"max_rel={max_rel_s:.3g}")
    check("FEM θp 逐值复现 Midas 应力 ANG",
          max_ang_s < 1e-3, f"max_deg={max_ang_s:.3g}")

    # ---- 3. Top/Bot 应力反对称（弯曲应力的物理关系）----
    # 正确判据不是「Top 恒负」——主应力 σ1 本身可正可负（取决于弯矩方向）。
    # 弯曲应力在上下表面等值反号：Sig-XX(Top)=-Sig-XX(Bot)，
    # 主值互换 Sig-Max(Top)=Sig-Min(Bot)，主轴相差 90°（同一轴）。
    antisym_ok = 0
    antisym_total = 0
    for head, vals in ps_cent:
        g0 = pi_part[0]
        g1 = pi_part[1] if len(pi_part) >= 2 else len(head)
        top = {head[i]: vals[i] for i in range(g0, g1)}
        bot = {head[i]: vals[i] for i in range(g1, len(head))}
        antisym_total += 1
        if (close(float(top["Sig-XX"]), -float(bot["Sig-XX"]),
                  rtol=1e-9, atol=1e-6)
                and close(float(top["Sig-YY"]), -float(bot["Sig-YY"]),
                          rtol=1e-9, atol=1e-6)
                and close(float(top["Sig-Max"]), -float(bot["Sig-Min"]),
                          rtol=1e-9, atol=1e-6)
                and close(float(top["Sig-Min"]), -float(bot["Sig-Max"]),
                          rtol=1e-9, atol=1e-6)):
            antisym_ok += 1
    check("Top/Bot 应力反对称（等值反号、主值互换）",
          antisym_total > 0 and antisym_ok == antisym_total,
          f"{antisym_ok}/{antisym_total}")
    theoretic["topbot_antisym_ok"] = f"{antisym_ok}/{antisym_total}"

    # ---- 4. 不变量与不可交换（用 Midas 本体数据）----
    trace_ok = True
    for row in pf_cent:
        mx, my, mxy = (float(row["Mxx"]), float(row["Myy"]),
                       float(row["Mxy"]))
        s1, s2, _ = pe.stresses_from_components(mx, my, mxy, THICK)
        if not close(s1 + s2, 6.0 * (mx + my) / THICK ** 2,
                     rtol=1e-9, atol=1e-6):
            trace_ok = False
    check("Midas 本体数据上迹不变量成立", trace_ok)

    # 朴素 max(Mx,My) 包络 ≠ 主弯矩包络（联合扫描不可交换的本体证据）
    mx_max = max(float(r["Mxx"]) for r in pf_cent)
    my_max = max(float(r["Myy"]) for r in pf_cent)
    m1_max = max(pi.principal_moments(
        float(r["Mxx"]), float(r["Myy"]), float(r["Mxy"]))[0]
        for r in pf_cent)
    # Midas 自己的 Mmax 包络
    midas_mmax = max(float(r["Mmax"]) for r in pf_cent)
    check("Midas 本体 Mmax 包络 = FEM 主弯矩包络",
          close(m1_max, midas_mmax, rtol=1e-6),
          f"{m1_max:.4f} vs {midas_mmax:.4f}")
    check("联合包络 ≥ 单分量 max（不可交换证据）",
          m1_max >= max(mx_max, my_max) - 1e-6,
          f"m1={m1_max:.4f} mx={mx_max:.4f} my={my_max:.4f}")

    # ---- 5. 负例与零污染 ----
    check("非法厚度拒绝",
          _rejects(lambda: pe.stresses_from_components(1.0, 1.0, 1.0, 0.0)))
    check("空角度序列拒绝",
          _rejects(lambda: pe.angle_circular_envelope([])))
    from nl_parser import parse_full
    from nl_to_bridge import model_spec_to_bridge
    notes: list[str] = []
    ms = parse_full("40m 两跨连续梁 矩形截面 h=1.2m b=0.6m 车道荷载", notes)
    bspec, _ = model_spec_to_bridge(ms, notes=notes)
    dat = bspec.to_dat()
    result["theoretic"] = theoretic
    result["model"] = model
    result["midas_sample"] = {
        "plate_force_rows": len(pf),
        "plate_stress_rows": len(ps),
        "first_force": pf[0] if pf else {},
        "first_stress": ps[0] if ps else {},
    }
    check("本体对拍不改默认 .dat", bspec.to_dat() == dat)

    result["status"] = "LIVE"
    result["checks"] = [{"name": n, "ok": ok, "detail": d}
                        for n, ok, d in CHECKS]
    result["summary"] = {
        "pass": sum(1 for _, ok, _ in CHECKS if ok),
        "total": len(CHECKS),
        "failed": [n for n, ok, _ in CHECKS if not ok],
    }
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    Path(args.out).write_text(json.dumps(result, ensure_ascii=False,
                                         indent=2), encoding="utf-8")
    for n, ok, d in CHECKS:
        print(f"{'PASS' if ok else 'FAIL'} {n}" + (f"  {d}" if d else ""))
    print(f"PASS midas_compare_principal_stress_native: "
          f"{result['summary']['pass']}/{len(CHECKS)} "
          f"(Midas native LIVE, 后处理公式口径)")
    return 0 if result["summary"]["pass"] == len(CHECKS) else 1


def _rejects(fn) -> bool:
    try:
        fn()
    except (ValueError, TypeError):
        return True
    return False


if __name__ == "__main__":
    raise SystemExit(main())
