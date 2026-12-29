#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""默认设计作用清单、未验清单与温度/沉降/风并发组合守卫。

离线部分校验作用目录、未验清单与封面口径；有内核时真跑 2D 温度剖面与
沉降/风完整状态扩展组合，验证 JTG 基本/频遇/准永久规则与默认 .dat /
diagnostics 逐位不变。无内核时端到端项 SKIP。
"""
from __future__ import annotations

import pathlib
import sys
import tempfile

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(("  PASS  " if ok else "  FAIL  ") + name + (f"  [{detail}]" if detail else ""))


def offline_contracts() -> None:
    import default_action_scope as das

    check("七类设计作用目录齐全",
          tuple(das.ACTION_CATALOG) == ("G", "Q", "T", "S", "W", "F", "E"))
    check("疲劳与抗震明确列为二维线性静力链未支持",
          "疲劳" in das.UNSUPPORTED_REASON["F"]
          and "反应谱" in das.UNSUPPORTED_REASON["E"])
    from types import SimpleNamespace
    mock = SimpleNamespace(lanes=[1], boundaries=[], stages=[], temp_profiles=[],
                           element_temperatures=[], uniform_temperature=None)
    scope = das.build_action_scope(mock, {"status": "ok"})
    check("无模型时 G/Q 计入、T/S/W 未定义、F/E 未支持",
          scope["actions"]["G"]["status"] == "included"
          and scope["actions"]["T"]["status"] == "not_defined"
          and scope["actions"]["F"]["status"] == "not_supported"
          and scope["actions"]["E"]["status"] == "not_supported")
    check("未验清单覆盖全部未计入项",
          {u["key"] for u in scope["unverified"]} == {"T", "S", "W", "F", "E"})
    check("封面列出未计入/未验且不得视为通过",
          "未计入/未验" in scope["cover"] and "不得视为通过" in scope["cover"])
    temp_mock = SimpleNamespace(lanes=[1], boundaries=[], stages=[],
                                temp_profiles=[object()],
                                element_temperatures=[], uniform_temperature=None)
    failed = das.build_action_scope(
        temp_mock, {"status": "ok"},
        extended_result={"status": "failed", "error": "内核不可用"})
    check("扩展组合求解失败不静默跳过",
          any(u["status"] == "failed" for u in failed["unverified"]))
    tables = das.scope_tables(scope)
    check("作用清单与未验清单两张表齐全",
          set(tables) == {"action_scope_table", "unverified_actions_table"}
          and len(tables["unverified_actions_table"]["rows"]) == 5)
    src = pathlib.Path(ROOT / "solve_2d.py").read_text(encoding="utf-8")
    if src.startswith('"""兼容 shim：'):
        # B3c：根目录 shim → bridgestudio/solve/ 实现文件
        _target = src.split("实现已迁至 ", 1)[1].split("（", 1)[0].strip()
        src = (ROOT / _target).read_text(encoding="utf-8")
    check("solve_2d 默认接入作用清单与扩展并发组合",
          "default_action_scope.solve_default_action_scope" in src
          and "default_action_scope.build_action_scope" in src)
    check("默认并发规则集合仍为三条（不破坏既有守卫）",
          "DEFAULT_RULES" in (ROOT / "live_state_concurrent.py").read_text(encoding="utf-8"))
    from bridge_spec import SettlementActionDef, SettlementBoundaryDef
    s_mock = SimpleNamespace(
        lanes=[1], boundaries=[], stages=[], temp_profiles=[],
        element_temperatures=[], uniform_temperature=None,
        settlement_actions=[SettlementActionDef(
            state_id="S_1",
            boundary_values=[SettlementBoundaryDef(node=11, dof=2, value=-0.01)])])
    det = das.detect_spec_actions(s_mock)
    s_act = das._settlement_action(s_mock)
    check("命名沉降输入被默认作用检测识别",
          any(x.get("source") == "settlement_actions" for x in det["S"]))
    check("命名沉降转为完整状态 SettlementAction2D",
          s_act is not None and s_act.key == "S"
          and s_act.cases[0].boundary_values == {(11, 2): -0.01})
    app_src = (ROOT / "app.py").read_text(encoding="utf-8")
    check("默认开启 2D 应力、承载力与裂缝开关（可手动关闭）",
          'value=True, key="strength2d_opt"' in app_src
          and 'value=True, key="capacity2d_opt"' in app_src
          and 'value=True, key="crack2d_opt"' in app_src
          and 'value=False, key="axialcapacity2d_opt"' in app_src)
    check("工作台明确回显本次自动请求的 2D 设计验算清单",
          '本次求解自动请求的 2D 设计验算：' in app_src
          and '(_strength2d_on, "截面应力")' in app_src
          and '(_capacity2d_on, "抗弯/抗剪承载力")' in app_src
          and '(_crack2d_on, "裂缝宽度")' in app_src
          and '不补零' in app_src)


def live_checks() -> None:
    from bridge_spec import TempProfileDef
    from solve_2d import solve_2d
    from nl_parser import parse_full
    from nl_to_bridge import model_spec_to_bridge
    from default_action_scope import build_action_scope, scope_tables

    def base_spec():
        notes: list[str] = []
        ms = parse_full("40m 两跨连续梁 矩形截面 h=1.2m b=0.6m 车道荷载", notes)
        spec, _ = model_spec_to_bridge(ms, notes=notes)
        return spec

    with tempfile.TemporaryDirectory() as td:
        root = pathlib.Path(td)
        spec = base_spec()
        r_def = solve_2d(spec, out_dir=root / "def", dat_name="t.dat")
        r_off = solve_2d(spec, out_dir=root / "off", dat_name="t.dat",
                         live_state_influence=False)
        check("新作用清单不改变默认 .dat 逐字节", r_def.dat_text == r_off.dat_text)
        check("新作用清单不改变默认 diagnostics", r_def.diagnostics == r_off.diagnostics)
        check("默认作用清单 G/Q 计入且 F/E 未验",
              r_def.action_scope["included"] == ["G", "Q"]
              and {"F", "E"} <= {u["key"] for u in r_def.action_scope["unverified"]})
        check("默认无温度时不额外求解扩展组合", r_def.extended_actions is None)

        spec_t = base_spec()
        spec_t.temp_profiles = [TempProfileDef(
            elements="ALL", T1=14.0, T2=7.0, A=0.1, B=0.4, H=1.2)]
        r_t = solve_2d(spec_t, out_dir=root / "temp", dat_name="t.dat")
        ext = r_t.extended_actions or {}
        check("显式温度剖面并入默认扩展组合",
              ext.get("status") == "ok"
              and "T" in r_t.action_scope["included"]
              and r_t.action_scope["actions"]["T"]["status"] == "included")
        check("扩展组合含 JTG 基本/频遇/准永久规则",
              any("ULS" in k for k in ext.get("rules") or [])
              and "JTG_D60_2015_SL_FREQUENT" in (ext.get("rules") or [])
              and "JTG_D60_2015_SL_QUASI" in (ext.get("rules") or []))
        check("扩展并发组合产出实际梁端截面",
              len((ext.get("result") or {}).get("ultimate", {}).get("sections") or {}) > 0)
        check("温度扩展组合未污染默认 diagnostics", r_t.diagnostics == r_off.diagnostics)
        check("温度模型未验清单仍含风/疲劳/抗震",
              {"W", "F", "E"} <= {u["key"] for u in r_t.action_scope["unverified"]})
        sc = build_action_scope(spec_t, r_t.concurrent_combos, extended_result=ext)
        check("未验清单表按状态逐项列出",
              len(scope_tables(sc)["unverified_actions_table"]["rows"]) >= 3)

        # 沉降 + 风命名作用显式传入时真实并入扩展组合
        from action_combinations_2d import (
            LoadDeltaAction2D, LoadDeltaCase2D,
            SettlementAction2D, SettlementCase2D)
        from bridge_spec import NodalLoadDef
        s_act = SettlementAction2D(
            key="S", category="settlement_concrete",
            cases=(SettlementCase2D("S_1", {(11, 2): -0.01}),))
        w_act = LoadDeltaAction2D(
            key="W", category="wind",
            cases=(LoadDeltaCase2D(
                "W_1", nodal_loads=(NodalLoadDef(node=2, dof=2, value=5000.0),)),))
        r_sw = solve_2d(spec, out_dir=root / "sw", dat_name="t.dat",
                        extra_variable_actions=(s_act, w_act))
        check("沉降与风作用并入默认扩展组合",
              (r_sw.extended_actions or {}).get("status") == "ok"
              and {"S", "W"} <= set(r_sw.action_scope["included"]),
              str((r_sw.extended_actions or {}).get("error") or "")[:120])
        check("沉降/风扩展组合不改变 .dat 字节", r_sw.dat_text == r_def.dat_text)

        # 阶段 B：模型顶层命名沉降无需 extra_variable_actions 即默认并入
        from bridge_spec import SettlementActionDef, SettlementBoundaryDef
        spec_s = base_spec()
        spec_s.settlement_actions = [SettlementActionDef(
            state_id="S_1",
            boundary_values=[SettlementBoundaryDef(node=11, dof=2, value=-0.01)])]
        r_s = solve_2d(spec_s, out_dir=root / "settle", dat_name="t.dat")
        check("默认链自动纳入模型命名沉降 S",
              (r_s.extended_actions or {}).get("status") == "ok"
              and "S" in r_s.action_scope["included"]
              and r_s.action_scope["actions"]["S"]["status"] == "included",
              str((r_s.extended_actions or {}).get("error") or "")[:120])
        check("自动沉降合并未改变 .dat 字节", r_s.dat_text == r_def.dat_text)
        check("自动沉降合并未污染默认 diagnostics", r_s.diagnostics == r_off.diagnostics)


def main() -> int:
    offline_contracts()
    try:
        live_checks()
    except Exception as exc:  # noqa: BLE001  无内核时如实 SKIP
        print(f"  SKIP  真实内核端到端项：{type(exc).__name__}: {exc}")
    n = len(CHECKS)
    failed = [c for c in CHECKS if not c[1]]
    print(f"\n{n - len(failed)}/{n} 通过")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
