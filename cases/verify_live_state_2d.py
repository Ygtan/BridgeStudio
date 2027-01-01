#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""2D 活载完整状态影响线（N/My/Vz 同加载位置）守卫。"""
from __future__ import annotations

import json
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import live_state_concurrent as LSC  # noqa: E402
from load_combination import CombinationRule, EffectState  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def close(a: float, b: float, rel: float = 1e-5) -> bool:
    return abs(a - b) <= max(1.0, abs(b)) * rel


def synthetic_parser() -> None:
    text = "\n".join([
        "live state influence",
        "schema=bridgestudio.live_state_influence",
        "schema_version=1",
        "basis=linear_elastic_2d_lane_model",
        "lane_count=1",
        "L0 npos=3 q=-10500 p=-270000 impact=1.25 reduction=1 lane_count=1 eccentricity=1 factor=1.25 weights=2.5,5,2.5",
        "T 0 E1 i N=0,0.1,0 My=0,2,0 Vz=0,0.5,0",
        "end",
    ])
    data = LSC.parse_live_state_text(text)
    check("2D basis 被完整状态解析器接受",
          data.basis == "linear_elastic_2d_lane_model"
          and len(data.lanes) == 1 and len(data.targets) == 1)
    states = LSC.generate_linear_response_states(
        data, 1, "i", {"My": (0.0, 1.0, 0.0)})
    check("2D 完整状态可生成 +My/-My 两种同位置状态",
          len(states) == 2 and {s.state_id.rsplit(':', 1)[1] for s in states}
          == {"max", "min"})
    bad = text.replace("linear_elastic_2d_lane_model", "bogus_basis")
    try:
        LSC.parse_live_state_text(bad)
        ok = False
    except LSC.LiveStateError:
        ok = True
    check("未知影响线基准显式拒绝", ok)
    truncated = text.replace("\nend", "")
    try:
        LSC.parse_live_state_text(truncated)
        ok = False
    except LSC.LiveStateError:
        ok = True
    check("截断影响线文件显式拒绝", ok)


def live_chain() -> None:
    from bridge_spec import build_beam_bridge
    from solve_2d import (influence_solver_available, solve_2d,
                          static_solver_available)
    if not (static_solver_available() and influence_solver_available()):
        print("  SKIP 2D 活载完整状态真跑（缺 example_mixed / example_influence）")
        return

    spec = build_beam_bridge(
        span=20.0, n_spans=1, n_elem=4, shape="box", h=2.0, b=8.0,
        tw=0.4, tf=0.25, material="混凝土 C50", udl_kN=0.0, gravity=0.0,
        lane=True)
    spec.lanes[0].impact = 1.25
    with tempfile.TemporaryDirectory() as td:
        base_dir = Path(td) / "base"
        live_dir = Path(td) / "live"
        base = solve_2d(spec, out_dir=base_dir, dat_name="base.dat")
        # 2026-12-24（50d0aa5）产品决策：live_state_influence=None → 尽力而为
        # 产出完整状态（有 exe 时 status=ok 并写 <stem>_live_state.txt）；
        # 显式 False 才回到 not_requested。本守卫只跑在有内核的环境
        # （无内核整段 SKIP），断言与该决策对齐，不回退旧行为。
        check("默认尽力而为：完整状态 ok 且产出文件",
              base.live_state.get("status") == "ok"
              and (base_dir / "base_live_state.txt").exists(),
              str(base.live_state.get("status")))
        off_dir = Path(td) / "off"
        base_off = solve_2d(spec, out_dir=off_dir, dat_name="off.dat",
                            live_state_influence=False)
        check("显式 live_state_influence=False：not_requested 且不产文件",
              base_off.live_state.get("status") == "not_requested"
              and not (off_dir / "off_live_state.txt").exists(),
              str(base_off.live_state.get("status")))

        res = solve_2d(spec, out_dir=live_dir, dat_name="live.dat",
                       live_state_influence=True)
        data = res.live_state_data()
        n_targets = len(spec.elements) * 2
        check("2D 真跑产出完整状态文件并解析",
              res.live_state.get("status") == "ok"
              and data is not None
              and data.basis == "linear_elastic_2d_lane_model"
              and len(data.lanes) == 1 and len(data.targets) == n_targets,
              str(res.live_state))
        if data is None:
            return

        npos = len(spec.nodes)
        all_len_ok = all(
            len(row.N) == len(row.My) == len(row.Vz) == npos
            for row in data.targets.values())
        check("每条车道全部梁端 N/My/Vz 向量长度匹配",
              all_len_ok and data.lanes[0].npos == npos)

        # 用完整状态影响线重建 My/Vz/N 包络，与既有 lane1 包络同值。
        max_diff = 0.0
        for (lidx, eid, end), _row in sorted(data.targets.items()):
            if lidx != 0:
                continue
            states = LSC.generate_linear_response_states(
                data, eid, end,
                {"N": (1.0, 0.0, 0.0), "My": (0.0, 1.0, 0.0),
                 "Vz": (0.0, 0.0, 1.0)})
            env = res.live_beam.get((eid, end))
            if not env:
                check(f"既有包络存在 E{eid} {end}", False)
                continue
            for comp in ("N", "My", "Vz"):
                vals = [s.components[comp] for s in states]
                ref_lo = env.get(f"{comp}Min")
                ref_hi = env.get(f"{comp}Max")
                if ref_lo is None or ref_hi is None:
                    continue
                diffs = [abs(min(vals) - ref_lo), abs(max(vals) - ref_hi)]
                max_diff = max(max_diff, max(diffs) / max(1.0, abs(ref_hi), abs(ref_lo)))
        check("完整状态重建 N/My/Vz 包络 = 旧活载包络",
              max_diff < 5e-5, f"max_rel={max_diff:.3e}")

        # 同一完整状态送入多作用组合引擎；不得退化为分量边际角点。
        eid, end = 1, "i"
        section = spec.elem_types[0]
        perm = EffectState("G:E1:i", {"N": -1.0e6, "My": 2.0e6, "Vz": 1.0e5})
        rule = CombinationRule(
            key="ultimate", name="基本组合",
            permanent_unfavorable=1.2, permanent_favorable=1.0,
            variable_coefficients={"Q": 1.4},
            basis="JTG D60-2015 表 4.1.5")
        env = LSC.concurrent_stress_envelope(
            data, elem=eid, end=end, section=section,
            permanent_raw=perm, rule=rule, variable_key="Q")
        check("2D 并发线性应力送入完整状态组合引擎",
              env.concurrent_states and not env.marginal_component_corners
              and "sigma_top_pa" in env.max_values
              and "sigma_bot_pa" in env.max_values
              and all(s.get("G") == "G:E1:i"
                      for s in list(env.max_states.values()) + list(env.min_states.values())))

        out_json = Path(td) / "stress_2d.json"
        rc = LSC._cli([
            str(Path(res.live_state["file"])),
            "--elem", str(eid), "--end", end,
            "--A", str(float(section.A)),
            "--WT", str(float(getattr(section, "WT", 0.0) or 0.0)),
            "--WB", str(float(getattr(section, "WB", 0.0) or 0.0)),
            "--AW", str(float(getattr(section, "AW", 0.0) or 0.0)),
            "--G-N=-1e6", "--G-My=2e6", "--G-Vz=1e5",
            "--gamma-g-unfav", "1.2", "--gamma-g-fav", "1.0",
            "--gamma-q", "1.4", "--basis", "JTG D60-2015 表 4.1.5",
            "-o", str(out_json),
        ])
        saved = json.loads(out_json.read_text(encoding="utf-8")) if out_json.is_file() else {}
        check("2D 完整状态可由审计 CLI 输出并发应力 JSON",
              rc == 0 and saved.get("concurrent_states") is True
              and saved.get("marginal_component_corners") is False
              and saved.get("schema") == "bridgestudio.stateful_combination")


def main() -> int:
    print("[1] 2D 完整状态文件解析与负例")
    synthetic_parser()
    print("[2] 2D 内核真跑与完整状态组合")
    live_chain()
    bad = [n for n, ok, _ in CHECKS if not ok]
    for n, ok, d in CHECKS:
        print(("PASS " if ok else "FAIL ") + n + (f"  — {d}" if not ok and d else ""))
    print(f"\n汇总: {len(CHECKS) - len(bad)}/{len(CHECKS)} 通过"
          + (f"；失败: {bad}" if bad else ""))
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
