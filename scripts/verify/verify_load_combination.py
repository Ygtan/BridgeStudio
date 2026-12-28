"""阶段 2 多作用完整状态组合引擎守卫（闭式穷举对拍）。"""

from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
if str(_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_ROOT))
del _sys, _Path, _ROOT
import itertools
import json
import math
import tempfile
from pathlib import Path

from console_utf8 import setup_console
setup_console()

from load_combination import (COMBINATION_SCHEMA, COMBINATION_SCHEMA_VERSION,
                              EFFECT_SET_SCHEMA, EFFECT_SET_SCHEMA_VERSION,
                              CombinationInputError, CombinationRule, EffectState,
                              combine_effect_document, combine_rules,
                              combine_state_envelope, parse_effect_document,
                              verify_controlling_state)

PASS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    PASS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


def raises(fn, needle: str = "") -> bool:
    try:
        fn()
    except CombinationInputError as exc:
        return needle in str(exc)
    return False


def fixture():
    permanent = {"G": [EffectState("g0", {"N": 100.0, "My": 10.0, "Vz": 5.0})]}
    variable = {
        "A": [EffectState("a1", {"N": 20.0, "My": 4.0, "Vz": 1.0}),
              EffectState("a2", {"N": -10.0, "My": 6.0, "Vz": -2.0})],
        "B": [EffectState("b1", {"N": 8.0, "My": -3.0, "Vz": 4.0}),
              EffectState("b2", {"N": 2.0, "My": 1.0, "Vz": -1.0})],
    }
    rule = CombinationRule(
        key="ULS_A", name="基本组合 A 主导",
        permanent_unfavorable=1.2, permanent_favorable=1.0,
        variable_coefficients={"A": 1.4, "B": 0.84},
        basis="测试用显式系数：1.4×A + 1.4×0.6×B",
        use="闭式组合测试")
    return permanent, variable, rule


def closed_form():
    print("\n[1] 两永久系数 × 完整可变状态笛卡尔积，与独立穷举逐值对拍")
    permanent, variable, rule = fixture()
    env = combine_state_envelope(permanent, variable, rule)
    expected_min = {c: math.inf for c in ("N", "My", "Vz")}
    expected_max = {c: -math.inf for c in ("N", "My", "Vz")}
    for pg in (1.2, 1.0):
        for a, b in itertools.product(variable["A"], variable["B"]):
            for c in expected_min:
                val = pg * permanent["G"][0].components[c] \
                    + 1.4 * a.components[c] + 0.84 * b.components[c]
                expected_min[c] = min(expected_min[c], val)
                expected_max[c] = max(expected_max[c], val)
    check("最小包络 = 独立穷举", env.min_values == expected_min, str(env.min_values))
    check("最大包络 = 独立穷举", env.max_values == expected_max, str(env.max_values))
    check("枚举完整状态数 = 1×(2×2)×2 个永久系数",
          env.evaluated_states == 4 and env.concurrent_states
          and not env.marginal_component_corners)
    ok1 = all(verify_controlling_state(env, c, "min", permanent, variable)
              == expected_min[c] for c in expected_min)
    ok2 = all(verify_controlling_state(env, c, "max", permanent, variable)
              == expected_max[c] for c in expected_max)
    check("每个控制分量都能由记录的状态 ID 完整回算", ok1 and ok2)
    check("最大 My 与最大 N 来自不同相干状态且各自保留完整 ID",
          env.max_states["My"] != env.max_states["N"])
    check("永久作用有利/不利系数由实际极值选择",
          set(env.permanent_factor_min.values()) | set(env.permanent_factor_max.values())
          == {1.2, 1.0})
    payload = env.to_dict()
    check("输出模式与并发标记可 JSON 序列化",
          payload["schema"] == COMBINATION_SCHEMA
          and payload["schema_version"] == COMBINATION_SCHEMA_VERSION
          and set(json.loads(json.dumps(payload))) >= {"min_states", "max_states"})


def leading_rules():
    print("\n[2] 多可变作用轮流主导：两规则分别保留自己的控制状态")
    permanent, variable, rule_a = fixture()
    rule_b = CombinationRule(
        key="ULS_B", name="基本组合 B 主导",
        permanent_unfavorable=1.2, permanent_favorable=1.0,
        variable_coefficients={"A": 0.84, "B": 1.4},
        basis="测试用显式系数：1.4×B + 1.4×0.6×A", use="主导轮换测试")
    envs = combine_rules(permanent, variable, [rule_a, rule_b])
    check("两套主导规则分别产出", len(envs) == 2 and [e.rule.key for e in envs]
          == ["ULS_A", "ULS_B"])
    check("A 主导最大 N 与 B 主导最大 N 不强制相同",
          envs[0].max_states["N"] != envs[1].max_states["N"]
          or envs[0].max_values["N"] != envs[1].max_values["N"])
    check("显式给零系数的可变作用被保留而非视为缺失",
          combine_state_envelope(
              permanent, {"A": variable["A"]},
              CombinationRule("Z", "零系数", 1.2, 1.0, {"A": 0.0}, "测试")
          ).min_values["N"] == 100.0)


def negative_cases():
    print("\n[3] 输入不自洽一律拒绝：缺作用、模式不同、非有限、超限和重复 ID")
    permanent, variable, rule = fixture()
    bad_rule = CombinationRule("BAD", "缺 B 系数", 1.2, 1.0, {"A": 1.4}, "测试")
    check("规则漏掉一个作用不按零处理",
          raises(lambda: combine_state_envelope(permanent, variable, bad_rule), "缺少 ['B']"))
    extra = CombinationRule("EXTRA", "多 C", 1.2, 1.0,
                            {"A": 1.4, "B": 0.84, "C": 1.0}, "测试")
    check("规则多出未提供作用明确拒绝",
          raises(lambda: combine_state_envelope(permanent, variable, extra), "多余 ['C']"))

    mismatch = {"A": [EffectState("x", {"N": 1.0, "My": 1.0})],
                "B": [EffectState("y", {"N": 1.0, "My": 1.0, "Vz": 0.0})]}
    check("可变作用响应分量模式不同拒绝",
          raises(lambda: combine_state_envelope(
              permanent, mismatch, CombinationRule("M", "m", 1, 1, {"A": 1, "B": 1}, "t")),
              "模式不一致"))
    check("NaN/Inf 状态在构造时拒绝",
          raises(lambda: EffectState("nan", {"N": float("nan")}), "非有限")
          and raises(lambda: EffectState("inf", {"N": float("inf")}), "非有限"))
    check("布尔值不能冒充数值",
          raises(lambda: EffectState("bool", {"N": True}), "不是数值"))
    dup = {"A": [EffectState("same", {"N": 1, "My": 1, "Vz": 1}),
                 EffectState("same", {"N": 2, "My": 2, "Vz": 2})],
           "B": variable["B"]}
    check("同作用重复 state_id 拒绝",
          raises(lambda: combine_state_envelope(permanent, dup, rule), "重复"))
    check("完整状态积超过上限不截断",
          raises(lambda: combine_state_envelope(permanent, variable, rule, max_states=3),
                 "超过 max_states"))
    check("永久/可变作用同名拒绝",
          raises(lambda: combine_state_envelope(permanent, {"G": variable["A"]}, rule),
                 "名称不能重复"))
    check("规则缺 basis 拒绝",
          raises(lambda: CombinationRule("N", "n", 1.2, 1, {"A": 0}, " "), "basis"))


def document_contract():
    print("\n[4] 外部作用状态 JSON：模式校验、并发标记与原子输出")
    permanent, variable, rule = fixture()
    doc = {
        "schema": EFFECT_SET_SCHEMA,
        "schema_version": EFFECT_SET_SCHEMA_VERSION,
        "permanent": {k: [{"state_id": s.state_id, "components": s.components}
                           for s in v] for k, v in permanent.items()},
        "variable": {k: [{"state_id": s.state_id, "components": s.components}
                          for s in v] for k, v in variable.items()},
        "rules": [{
            "key": rule.key, "name": rule.name,
            "permanent_unfavorable": rule.permanent_unfavorable,
            "permanent_favorable": rule.permanent_favorable,
            "variable_coefficients": rule.variable_coefficients,
            "basis": rule.basis, "use": rule.use,
        }],
    }
    parsed = parse_effect_document(doc)
    check("作用状态 JSON 可完整还原三类对象",
          parsed[0] == permanent and parsed[1] == variable and parsed[2] == [rule])
    out = combine_effect_document(doc)
    check("文档输出声明完整状态并发且不含边际角点",
          out["schema"] == COMBINATION_SCHEMA and out["concurrency"]
          == "complete_state_vectors"
          and out["results"][0]["concurrent_states"] is True
          and out["results"][0]["marginal_component_corners"] is False)
    bad_schema = json.loads(json.dumps(doc)); bad_schema["schema"] = "other"
    check("作用状态模式错误拒绝",
          raises(lambda: parse_effect_document(bad_schema), "schema"))
    future = json.loads(json.dumps(doc)); future["schema_version"] = 99
    check("作用状态未来版本拒绝",
          raises(lambda: parse_effect_document(future), "版本"))

    import load_combination as L
    with tempfile.TemporaryDirectory(prefix="bs_comb_contract_") as td:
        ip = Path(td) / "effects.json"; op = Path(td) / "out.json"
        ip.write_text(json.dumps(doc, ensure_ascii=False), encoding="utf-8")
        rc = L._cli([str(ip), "-o", str(op), "--max-states", "100"])
        result = json.loads(op.read_text(encoding="utf-8"))
        check("命令行批处理可原子写出组合结果",
              rc == 0 and len(result["results"]) == 1
              and result["results"][0]["evaluated_states"] == 4)


def main() -> int:
    closed_form()
    leading_rules()
    negative_cases()
    document_contract()
    bad = [n for n, ok, _ in PASS if not ok]
    print(f"\n{len(PASS) - len(bad)}/{len(PASS)} 通过")
    if bad:
        print("失败项：" + "、".join(bad))
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
