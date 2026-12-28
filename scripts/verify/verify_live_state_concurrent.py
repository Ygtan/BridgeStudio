"""阶段 2 活载完整状态影响线路由守卫（合成闭式 + 控制状态回算）。"""

from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
if str(_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_ROOT))
del _sys, _Path, _ROOT
import math
import json
import tempfile
from pathlib import Path
from types import SimpleNamespace

from console_utf8 import setup_console
setup_console()

from load_combination import CombinationRule, EffectState, verify_controlling_state
from live_state_concurrent import (LIVE_STATE_SCHEMA, LIVE_STATE_VERSION,
                                   LiveStateError, concurrent_stress_envelope,
                                   generate_linear_response_states,
                                   parse_live_state_text, to_stress_state)

PASS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    PASS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


def raises(fn, needle: str = "") -> bool:
    try:
        fn()
    except LiveStateError as exc:
        return needle in str(exc)
    return False


SAMPLE = """live state influence
schema=bridgestudio.live_state_influence
schema_version=1
basis=linear_elastic_final_stage_lane_model
lane_count=1
L0 npos=3 q=10 p=100 impact=1.2 reduction=1 lane_count=1 eccentricity=1 factor=1.2 weights=1,2,1
T 0 E1 i N=1,1,1 My=-2,0,4 Vz=3,-1,-2
end
"""


def scalar_envelope(lane, eta, q, p, factor):
    pos = sum(q * eta[i] * lane.weights[i] for i in range(len(eta))
              if q * eta[i] > 0)
    neg = sum(q * eta[i] * lane.weights[i] for i in range(len(eta))
              if q * eta[i] < 0)
    pmax = max(p * x for x in eta)
    pmin = min(p * x for x in eta)
    return factor * (neg + pmin), factor * (pos + pmax)


def parser_tests():
    print("\n[1] 完整状态影响线文本：模式、截断、引用与向量长度")
    data = parse_live_state_text(SAMPLE)
    lane = data.lanes[0]; target = data.targets[(0, 1, "i")]
    check("模式 v1 与单车道元数据读入",
          LIVE_STATE_SCHEMA == "bridgestudio.live_state_influence"
          and LIVE_STATE_VERSION == 1 and lane.factor == 1.2
          and lane.weights == (1.0, 2.0, 1.0))
    check("N/My/Vz 三组影响线同时读入",
          target.N == (1, 1, 1) and target.My == (-2, 0, 4)
          and target.Vz == (3, -1, -2))
    check("截断文件无 end 拒绝",
          raises(lambda: parse_live_state_text(SAMPLE.replace("end\n", "")), "截断"))
    bad_schema = SAMPLE.replace("schema=bridgestudio.live_state_influence", "schema=other")
    check("未知模式拒绝", raises(lambda: parse_live_state_text(bad_schema), "模式"))
    bad_len = SAMPLE.replace("N=1,1,1", "N=1,1")
    check("向量长度与车道位置数不同拒绝",
          raises(lambda: parse_live_state_text(bad_len), "长度"))
    bad_ref = SAMPLE.replace("T 0 E1 i", "T 9 E1 i")
    check("target 引用不存在车道拒绝",
          raises(lambda: parse_live_state_text(bad_ref), "不存在车道"))
    bad_value = SAMPLE.replace("N=1,1,1", "N=1,nan,1")
    check("影响线 NaN 拒绝", raises(lambda: parse_live_state_text(bad_value), "非有限"))
    unknown = SAMPLE.replace("lane_count=1\n", "lane_count=1\nfoo=bar\n")
    check("未知字段不静默忽略", raises(lambda: parse_live_state_text(unknown), "无法识别"))
    count_bad = SAMPLE.replace("lane_count=1\n", "lane_count=2\n", 1)
    check("声明车道数与实际块数不一致拒绝",
          raises(lambda: parse_live_state_text(count_bad), "不一致"))


def state_generation_tests():
    print("\n[2] 同一加载布置生成完整状态：每个线性泛函极值与标量包络精确一致")
    data = parse_live_state_text(SAMPLE)
    target = data.targets[(0, 1, "i")]; lane = data.lanes[0]
    coeffs = {"N": (1.0, 0.0, 0.0), "My": (0.0, 1.0, 0.0),
              "Vz": (0.0, 0.0, 1.0),
              "mix": (0.3, -0.2, 0.5)}
    states = generate_linear_response_states(data, 1, "i", coeffs)
    check("4 个泛函各生成 max/min 两种完整状态",
          len(states) == 8 and len({s.state_id for s in states}) == 8)
    all_exact = True
    for name, abc in coeffs.items():
        eta = [abc[0] * target.N[i] + abc[1] * target.My[i] + abc[2] * target.Vz[i]
               for i in range(3)]
        lo, hi = scalar_envelope(lane, eta, lane.q, lane.p, lane.factor)
        vals = [sum(abc[j] * s.components[c] for j, c in enumerate(("N", "My", "Vz")))
                for s in states if f":{name}:" in s.state_id]
        all_exact &= abs(min(vals) - lo) < 1e-10 and abs(max(vals) - hi) < 1e-10
    check("N/My/Vz 及混合线性泛函 min/max 全与闭式一致", all_exact)
    # 同一完整状态内 N/My/Vz 均来自同一 active 区间与同一个集中力位置。
    check("状态 ID 带泛函/极值侧，可观来源",
          all(name in " ".join(s.state_id for s in states)
              for name in ("N", "My", "Vz", "mix"))
          and sum(s.state_id.endswith(":max") for s in states) == 4)
    check("缺 target 拒绝",
          raises(lambda: generate_linear_response_states(data, 99, "i", coeffs), "没有单元"))


def stress_tests():
    print("\n[3] 并发应力：永久+活载完整状态，不用 N/My/Vz 边际角点")
    data = parse_live_state_text(SAMPLE)
    sec = SimpleNamespace(A=1.0, WT=0.2, WB=0.25, AW=0.1)
    g = EffectState("G0", {"N": -50.0, "My": 8.0, "Vz": 2.0})
    rule = CombinationRule("ULS_Q", "恒载+活载", 1.2, 1.0, {"Q": 1.4}, "测试显式系数")
    env = concurrent_stress_envelope(data, elem=1, end="i", section=sec,
                                     permanent_raw=g, rule=rule)
    check("应力分量含上下缘与 signed shear",
          set(env.components) == {"sigma_top_pa", "sigma_bot_pa", "signed_shear_pa"})
    check("并发标记保留且非边际角点",
          env.concurrent_states and not env.marginal_component_corners)
    check("全部控制状态可按 ID 独立回算",
          all(verify_controlling_state(
              env, c, side, {"G": [to_stress_state(g, sec)]},
              {"Q": [to_stress_state(s, sec) for s in generate_linear_response_states(
                  data, 1, "i", {"sigma_top": (1 / sec.A, -1 / sec.WT, 0),
                                  "sigma_bot": (1 / sec.A, 1 / sec.WB, 0),
                                  "signed_shear": (0, 0, 1 / sec.AW)})]})
              for c in env.components for side in ("min", "max")))
    # 从候选完整状态直接做标量复核：控制值必须等于某单个 state 的加权值。
    raw_states = generate_linear_response_states(
        data, 1, "i", {"sigma_top": (1 / sec.A, -1 / sec.WT, 0),
                        "sigma_bot": (1 / sec.A, 1 / sec.WB, 0),
                        "signed_shear": (0, 0, 1 / sec.AW)})
    stress_states = [to_stress_state(s, sec) for s in raw_states]
    max_top = -math.inf
    for pg in (1.2, 1.0):
        gp = to_stress_state(g, sec)
        for qs in stress_states:
            max_top = max(max_top, pg * gp.components["sigma_top_pa"]
                          + 1.4 * qs.components["sigma_top_pa"])
    check("最大上缘应力精确等于完整状态穷举",
          abs(env.max_values["sigma_top_pa"] - max_top) < 1e-9)
    check("最大应力与最大剪力的控制状态 ID 可不同且各自相干",
          env.max_states["sigma_top_pa"] != env.max_states["signed_shear_pa"])
    bad_rule = CombinationRule("BAD", "缺 Q", 1.2, 1.0, {"X": 1.4}, "测试")
    check("规则可变作用名不匹配拒绝",
          raises(lambda: concurrent_stress_envelope(
              data, elem=1, end="i", section=sec, permanent_raw=g, rule=bad_rule), "Q"))
    check("缺截面面积拒绝",
          raises(lambda: to_stress_state(g, SimpleNamespace(A=0, WT=1, WB=1, AW=1)), "面积"))

    import live_state_concurrent as L
    with tempfile.TemporaryDirectory(prefix="bs_live_cli_") as td:
        ip = Path(td) / "influence.txt"; op = Path(td) / "stress.json"
        ip.write_text(SAMPLE, encoding="utf-8")
        rc = L._cli([str(ip), "--elem", "1", "--end", "i", "--A", "1",
                     "--WT", "0.2", "--WB", "0.25", "--AW", "0.1",
                     "--G-N", "-50", "--G-My", "8", "--G-Vz", "2",
                     "--gamma-g-unfav", "1.2", "--gamma-g-fav", "1.0",
                     "--gamma-q", "1.4", "--basis", "测试显式",
                     "-o", str(op)])
        out = json.loads(op.read_text(encoding="utf-8"))
        check("命令行可产出可审计并发应力 JSON",
              rc == 0 and out["concurrent_states"] is True
              and out["stress_scope"] == "linear_edge_normal_and_signed_shear_single_lane"
              and out["rule"]["basis"] == "测试显式")


def main() -> int:
    parser_tests()
    state_generation_tests()
    stress_tests()
    bad = [n for n, ok, _ in PASS if not ok]
    print(f"\n{len(PASS) - len(bad)}/{len(PASS)} 通过")
    if bad: print("失败项：" + "、".join(bad))
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
