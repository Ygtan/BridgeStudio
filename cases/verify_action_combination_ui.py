"""2D/3D 命名作用完整状态组合 Streamlit 入口守卫（纯离线 + 可选 live）。"""

from __future__ import annotations

import copy
import json
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from console_utf8 import setup_console  # noqa: E402

setup_console()

from action_combination_report import action_combination_tables
from action_combinations_2d import load_action_project_2d
from action_combinations_3d import load_action_project_3d
from bridge_spec import build_beam_bridge
from grillage_3d import build_box_grillage_3d
from solve_2d import static_solver_available
import ui_action_combinations as U

PASS: list[tuple[bool, str, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    PASS.append((bool(ok), name, detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


def _raises(fn) -> Exception | None:
    try:
        fn()
        return None
    except Exception as exc:  # noqa: BLE001
        return exc


def offline() -> None:
    print("\n[1] 2D/3D 当前模型注入与工程契约")
    m2 = build_beam_bridge(span=10.0, n_spans=1, n_elem=4,
                           udl_kN=0.0, gravity=0.0, lane=True)
    p2 = U.default_payload(m2, "2d")
    check("2D 默认模板含 Q 活载与 JTG 基本模板",
          p2["actions"][0]["kind"] == "live"
          and p2["rule_template"]["standard"] == "JTG D60-2015")
    proj2 = U.build_project_payload(m2, p2, "2d")
    check("2D 工程自动注入永久基准与 schema",
          proj2["schema"] == "bridgestudio.action_cases_2d"
          and proj2["schema_version"] == 1
          and proj2["permanent_spec"] == m2.model_dump(mode="json"))
    spec2, acts2, rules2 = load_action_project_2d(proj2)
    check("2D 注入工程可被既有加载器解析",
          isinstance(spec2, type(m2)) and len(acts2) == 1 and len(rules2) >= 1,
          f"actions={len(acts2)} rules={len(rules2)}")

    m3 = build_box_grillage_3d(spans=(10.0, 10.0, 10.0), panel=5.0,
                               q_deck=0.0, dens=0.0, staged=False,
                               lane_code="JTG_D60")
    p3 = U.default_payload(m3, "3d")
    proj3 = U.build_project_payload(m3, p3, "3d")
    check("3D 工程自动注入永久基准与 schema",
          proj3["schema"] == "bridgestudio.action_cases_3d"
          and proj3["schema_version"] == 1
          and proj3["permanent_spec"] == m3.model_dump(mode="json"))
    spec3, acts3, rules3 = load_action_project_3d(proj3)
    check("3D 注入工程可被既有加载器解析",
          len(spec3.nodes) == len(m3.nodes) and len(acts3) == 1
          and len(rules3) >= 1, f"actions={len(acts3)} rules={len(rules3)}")

    from bridge_spec import ReleaseDef
    from model_spec_3d import Release3D
    rel2 = copy.deepcopy(m2)
    rel2.releases = [ReleaseDef(elem=1, end="J", types=["M"])]
    rel3 = copy.deepcopy(m3)
    rel3.releases = [Release3D(elem=1, end="J", types=["MY"])]
    spec2_rel, _, _ = load_action_project_2d(
        U.build_project_payload(rel2, p2, "2d"))
    spec3_rel, _, _ = load_action_project_3d(
        U.build_project_payload(rel3, p3, "3d"))
    check("2D/3D 界面工程自动注入保留 *RELEASE 释放模型",
          "*RELEASE\n1 J M\n" in spec2_rel.to_dat()
          and "*RELEASE\n1 J MY\n" in spec3_rel.to_dat()
          and rel2.releases[0] in spec2_rel.releases
          and rel3.releases[0] in spec3_rel.releases)

    bad_cases = [
        ("{bad", "解析失败"),
        ({"actions": [], "rules": [], "permanent_spec": {}}, "自动取当前模型"),
        ({"actions": [], "rules": [], "rule_template": {}}, "只能给"),
        ({"rule_template": {}}, "actions 数组"),
    ]
    for payload, needle in bad_cases:
        exc = _raises(lambda p=payload: U.build_project_payload(m2, p, "2d"))
        check(f"非法界面输入拒绝：{needle}",
              exc is not None and needle in str(exc), str(exc)[:70] if exc else "静默通过")
    exc = _raises(lambda: U.build_project_payload(m2, p2, "4d"))
    check("非法 dimension 拒绝", exc is not None and "2d 或 3d" in str(exc))

    print("\n[2] 结果表/JSON 复用既有报表，不另算力学")
    sample = {
        "schema": "bridgestudio.action_combination_2d",
        "schema_version": 1,
        "basis": "test",
        "concurrent_states": True,
        "actions": [{"key": "Q", "kind": "live", "category": "vehicle",
                     "state_count": 1, "impact_mode": "include"}],
        "rules": ["ULS"],
        "sections": {"E1_i": {"ULS": {
            "rule": {"key": "ULS", "name": "基本组合",
                     "permanent_unfavorable": 1.2, "permanent_favorable": 1.0,
                     "variable_coefficients": {"Q": 1.4}, "basis": "test",
                     "use": "ULS"},
            "components": ["N", "My"],
            "min_values": {"N": 1.0, "My": -2.0},
            "max_values": {"N": 3.0, "My": 4.0},
            "min_states": {"N": {"G": "base"},
                           "My": {"G": "base", "Q": "P1"}},
            "max_states": {"N": {"G": "base", "Q": "P1"},
                           "My": {"G": "base", "Q": "P1"}},
        }}},
    }
    tabs = action_combination_tables(sample)
    check("界面复用既有四张同源表",
          set(tabs) == {"action_states_table", "combination_factors_table",
                        "combination_basis_table", "combination_control_table"}
          and tabs["action_states_table"]["rows"][0][0] == "Q"
          and len(tabs["combination_control_table"]["rows"]) == 2)
    md = U._markdown_table(tabs["combination_control_table"])
    check("界面表格渲染含表头与并发状态 ID",
          "截面" in md and "G=base" in md and "Q=P1" in md and "|" in md)
    js = json.loads(U.result_json_text(sample))
    check("审计 JSON 导出保留完整状态结果",
          js["sections"]["E1_i"]["ULS"]["max_states"]["N"]["Q"] == "P1")

    print("\n[3] Streamlit 接线与源码契约")
    ui_src = (ROOT / "ui_action_combinations.py").read_text(encoding="utf-8")
    if ui_src.startswith('"""兼容 shim：'):
        # B3c-3：根目录 shim → bridgestudio/{result,report,ui}/ 实现文件
        _target = ui_src.split("实现已迁至 ", 1)[1].split("（", 1)[0].strip()
        _impl = ROOT / _target
        if _impl.is_file():
            ui_src = _impl.read_text(encoding="utf-8")
    app_src = (ROOT / "app.py").read_text(encoding="utf-8")
    ui3_src = (ROOT / "ui_3d.py").read_text(encoding="utf-8")
    if ui3_src.startswith('"""兼容 shim：'):
        # B3c-3：根目录 shim → bridgestudio/{result,report,ui}/ 实现文件
        _target = ui3_src.split("实现已迁至 ", 1)[1].split("（", 1)[0].strip()
        _impl = ROOT / _target
        if _impl.is_file():
            ui3_src = _impl.read_text(encoding="utf-8")
    check("面板提供运行/四表/JSON/计算书下载",
          all(s in ui_src for s in (
              "运行命名作用组合", "下载组合审计 JSON", "生成四出口计算书",
              "write_action_combination_report", "run_from_ui",
              "action_combination_tables")))
    check("面板明确固定线性 BEAM 与不静默替代边界",
          "一次成桥固定线性 BEAM" in ui_src and "不静默" in ui_src)
    check("app.py 2D 结果区接入共享面板",
          '_render_action_combos(doc, "2d"' in app_src
          and "from ui_action_combinations import render_panel" in app_src)
    check("ui_3d.py 3D 结果区接入共享面板",
          '_render_action_combos(doc, "3d"' in ui3_src
          and "from ui_action_combinations import render_panel" in ui3_src)
    check("面板通过当前模型指纹隐藏过期结果",
          'content_sha256' in ui_src and "旧命名作用组合结果已隐藏" in ui_src)

    import importlib.util
    if importlib.util.find_spec("streamlit") is None:
        print("  SKIP  AppTest 烟测（CI 未安装 streamlit）")
    else:
        from streamlit.testing.v1 import AppTest

        with tempfile.TemporaryDirectory(prefix="ac_ui_smoke_") as td:
            smoke = Path(td) / "smoke.py"
            smoke.write_text(
                "import sys\n"
                f"sys.path.insert(0, {str(ROOT)!r})\n"
                "from types import SimpleNamespace\n"
                "from bridge_spec import build_beam_bridge\n"
                "from ui_action_combinations import render_panel\n"
                "m=build_beam_bridge(span=10.0,n_spans=1,n_elem=4,"
                "udl_kN=0.0,gravity=0.0,lane=True)\n"
                "render_panel(SimpleNamespace(model=m,content_sha256='smoke'),"
                "'2d',state_prefix='smoke_ac')\n",
                encoding="utf-8")
            at = AppTest.from_file(str(smoke), default_timeout=60).run()
            check("AppTest 渲染命名作用面板无异常",
                  not at.exception, str(at.exception)[:80] if at.exception else "")
            check("AppTest 含 JSON 输入框与运行按钮",
                  len(at.text_area) == 1
                  and any("运行命名作用组合" in str(b.label) for b in at.button),
                  f"text_area={len(at.text_area)} button={len(at.button)}")

    print("\n[4] 可选 live：界面辅助函数调用真实 2D 组合引擎")
    if not static_solver_available():
        print("  SKIP  live（未找到 example_mixed.exe；CI 仅检出源码）")
    else:
        live_payload = {
            "actions": [{
                "kind": "load_delta", "key": "P", "category": "other",
                "cases": [{"state_id": "P1", "nodal_loads": [
                    {"node": 3, "dof": 2, "value": -10000.0}]}],
            }],
            "rules": [{
                "key": "ULS", "name": "1.2G+1.4P",
                "permanent_unfavorable": 1.2, "permanent_favorable": 1.0,
                "variable_coefficients": {"P": 1.4},
                "basis": "界面守卫 live", "use": "测试",
            }],
        }
        try:
            res = U.run_from_ui(
                m2, live_payload, "2d", tempfile.mkdtemp(prefix="ac_ui_live_"))
            ltabs = U.result_tables(res)
            check("live run_from_ui 产出四表且含 ULS 控制行",
                  len(ltabs) == 4
                  and any(r[1] == "ULS" for r in
                          ltabs["combination_control_table"]["rows"]),
                  str(ltabs["combination_factors_table"]["rows"])[:80])
        except Exception as exc:  # noqa: BLE001
            check("live run_from_ui 产出四表且含 ULS 控制行", False,
                  f"{type(exc).__name__}: {str(exc)[:120]}")


def main() -> int:
    print("=" * 78)
    print("命名作用完整状态组合 UI 入口守卫（2D/3D）")
    print("=" * 78)
    offline()
    n = sum(1 for ok, _, _ in PASS if ok)
    print("\n" + "=" * 78)
    print(f"  {n}/{len(PASS)} 通过")
    return 0 if n == len(PASS) else 1


if __name__ == "__main__":
    sys.exit(main())
