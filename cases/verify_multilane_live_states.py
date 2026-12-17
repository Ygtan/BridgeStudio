#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""多车道同时布载的完整状态影响线与并发线性应力守卫。"""
from __future__ import annotations

import json
import math
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import live_state_concurrent as LSC  # noqa: E402
from load_combination import CombinationRule, EffectState  # noqa: E402

CHECKS: list[tuple[str, bool]] = []


def check(name: str, ok: bool) -> None:
    CHECKS.append((name, bool(ok)))


def close(a: float, b: float, rel: float = 1e-9) -> bool:
    return abs(a - b) <= max(1.0, abs(b)) * rel


def synthetic_text() -> str:
    return "\n".join([
        "live state influence",
        "schema=bridgestudio.live_state_influence",
        "schema_version=1",
        "basis=linear_elastic_final_stage_lane_model",
        "lane_count=2",
        "L0 npos=2 q=-10 p=-100 impact=1.2 reduction=1 lane_count=1 eccentricity=1 factor=1.2 weights=5,5",
        "L1 npos=2 q=-10 p=-100 impact=1 reduction=1 lane_count=1 eccentricity=1 factor=1 weights=5,5",
        "T 0 E1 i N=0,0 My=-2,0 Vz=0,0",
        "T 1 E1 i N=0,0 My=0,-1 Vz=0,0",
        "end",
    ])


def run_checks() -> None:
    data = LSC.parse_live_state_text(synthetic_text())
    single = LSC.generate_linear_response_states(
        data, 1, "i", {"My": (0.0, 1.0, 0.0)})
    by_id = {s.state_id: s for s in single}
    check("单车道候选仍逐车道生成且 L0 max=360、L1 max=150",
          close(by_id["L0:E1:i:My:max"].components["My"], 360.0)
          and close(by_id["L1:E1:i:My:max"].components["My"], 150.0))

    joint = LSC.generate_multilane_response_states(
        data, 1, "i", {"My": (0.0, 1.0, 0.0)}, lane_ids=[0, 1])
    jmax = next(s for s in joint if s.state_id.endswith(":My:max"))
    jmin = next(s for s in joint if s.state_id.endswith(":My:min"))
    check("多车道联合 max My = 单车道各自最不利之和 510",
          close(jmax.components["My"], 510.0)
          and jmax.state_id == "ML[0,1]:E1:i:My:max")
    check("多车道联合 min My 不拿单车道角点冒充",
          close(jmin.components["My"], 0.0)
          and close(jmax.components["N"], 0.0))

    joint_no_imp = LSC.generate_multilane_response_states(
        data, 1, "i", {"My": (0.0, 1.0, 0.0)}, lane_ids=[0, 1],
        include_impact=False)
    check("多车道联合可去除每条车道冲击（1.2/1.0 各自除）",
          close(next(s for s in joint_no_imp if s.state_id.endswith(":max"))
                .components["My"], 450.0))
    joint_group = LSC.generate_multilane_response_states(
        data, 1, "i", {"My": (0.0, 1.0, 0.0)}, lane_ids=[0, 1],
        lane_group_factor=0.78)
    check("多车道总折减/偏载系数显式乘入联合状态",
          close(next(s for s in joint_group if s.state_id.endswith(":max"))
                .components["My"], 510.0 * 0.78))

    class Sec:
        A = 1.0
        WT = 1.0
        WB = 1.0
        AW = 1.0
    perm = EffectState("G", {"N": 0.0, "My": 0.0, "Vz": 0.0})
    rule = CombinationRule("QONLY", "多车道联合应力", 0.0, 0.0,
                           {"Q": 1.0}, "验证用独立系数")
    env = LSC.multilane_stress_envelope(
        data, elem=1, end="i", section=Sec(), permanent_raw=perm,
        rule=rule, lane_ids=[0, 1])
    check("多车道联合线性应力包络：max sigma_bot=510、min sigma_top=-510",
          env.concurrent_states and not env.marginal_component_corners
          and close(env.max_values["sigma_bot_pa"], 510.0)
          and close(env.min_values["sigma_top_pa"], -510.0)
          and "ML[0,1]" in env.max_states["sigma_bot_pa"]["Q"])

    rejects = []
    for fn in (
        lambda: LSC.generate_multilane_response_states(
            data, 2, "i", {"My": (0.0, 1.0, 0.0)}),
        lambda: LSC.generate_multilane_response_states(
            data, 1, "i", {"My": (0.0, 1.0, 0.0)}, lane_ids=[]),
        lambda: LSC.generate_multilane_response_states(
            data, 1, "i", {"My": (0.0, 1.0, 0.0)}, lane_ids=[0, 9]),
        lambda: LSC.generate_multilane_response_states(
            data, 1, "i", {"My": (0.0, 1.0, 0.0)}, lane_ids=[0, 1],
            lane_group_factor=0.0),
    ):
        try:
            fn()
            rejects.append(False)
        except LSC.LiveStateError:
            rejects.append(True)
    check("缺车道目标/空车道/不存在车道/零组系数显式拒绝", all(rejects))

    with tempfile.TemporaryDirectory(prefix="bs_multilane_") as td:
        src = Path(td) / "live.txt"
        src.write_text(synthetic_text(), encoding="utf-8")
        out = Path(td) / "joint.json"
        rc = LSC._cli([
            str(src), "--elem", "1", "--end", "i",
            "--A", "1", "--WT", "1", "--WB", "1", "--AW", "1",
            "--G-N=0", "--G-My=0", "--G-Vz=0",
            "--gamma-g-unfav=0", "--gamma-g-fav=0", "--gamma-q=1",
            "--joint-lanes", "0,1", "--lane-group-factor", "0.78",
            "--basis", "验证", "-o", str(out),
        ])
        doc = json.loads(out.read_text(encoding="utf-8")) if out.is_file() else {}
        check("CLI 多车道联合输出 scope/组系数/应力值",
              rc == 0 and doc.get("stress_scope")
              == "linear_edge_normal_and_signed_shear_multilane_joint"
              and doc.get("joint_lanes") == [0, 1]
              and close(doc.get("lane_group_factor", 0), 0.78)
              and close(doc.get("max_values", {}).get("sigma_bot_pa", 0), 397.8))

        out2 = Path(td) / "joint_no_impact.json"
        rc2 = LSC._cli([
            str(src), "--elem", "1", "--end", "i",
            "--A", "1", "--WT", "1", "--WB", "1", "--AW", "1",
            "--G-N=0", "--G-My=0", "--G-Vz=0",
            "--gamma-g-unfav=0", "--gamma-g-fav=0", "--gamma-q=1",
            "--joint-lanes", "0,1", "--exclude-impact",
            "--basis", "验证", "-o", str(out2),
        ])
        doc2 = json.loads(out2.read_text(encoding="utf-8")) if out2.is_file() else {}
        check("CLI 可请求多车道不计冲击状态",
              rc2 == 0 and doc2.get("include_impact") is False
              and close(doc2.get("max_values", {}).get("sigma_bot_pa", 0), 450.0))


def main() -> int:
    print("多车道同时布载完整状态守卫")
    run_checks()
    bad = [n for n, ok in CHECKS if not ok]
    for n, ok in CHECKS:
        print(("PASS " if ok else "FAIL ") + n)
    print(f"\n汇总: {len(CHECKS) - len(bad)}/{len(CHECKS)} 通过"
          + (f"；失败: {bad}" if bad else ""))
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
