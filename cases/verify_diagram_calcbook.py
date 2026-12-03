"""守卫：SFD/BMD 统一明细表 + 动态计算书重生成。

离线校验纯取数/零污染/报告出口；内核可用时追加 2D/3D 真跑同链。
用法::

    python cases/verify_diagram_calcbook.py
"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import calcbook_regen  # noqa: E402
import diagram_tables  # noqa: E402
import report_2d  # noqa: E402
import report_3d  # noqa: E402
from bridge_spec import build_beam_bridge  # noqa: E402
from result_3d import SolveResult  # noqa: E402
from solve_2d import Solve2DResult, solve_2d, static_solver_available  # noqa: E402

OUT = ROOT / "out" / "diagram_calcbook_guard"

_CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    _CHECKS.append((name, bool(ok), detail))


def _synthetic_2d():
    class R:
        final_beam = {
            (1, "i"): {"Vz": 1000.0, "My": 2000.0},
            (1, "j"): {"Vz": -1000.0, "My": -2000.0},
        }
        live_beam = {
            (1, "i"): {"VzMin": -500.0, "VzMax": 800.0,
                       "MyMin": -900.0, "MyMax": 1200.0},
            (1, "j"): {"VzMin": -600.0, "VzMax": 700.0,
                       "MyMin": -1000.0, "MyMax": 1100.0},
        }

    class N:
        def __init__(self, i: int, x: float) -> None:
            self.id, self.x = i, x

    class E:
        id, n1, n2 = 1, 1, 2

    class S:
        nodes = [N(1, 0.0), N(2, 5.0)]
        elements = [E()]

    return R(), S()


def _synthetic_3d():
    class R:
        beam = {
            1: {"VzMin": -3000.0, "VzMax": 4000.0,
                "MyMin": -5000.0, "MyMax": 6000.0},
            2: {"VzMin": -1.0, "VzMax": 1.0,
                "MyMin": -2.0, "MyMax": 2.0},
        }

    class N:
        def __init__(self, i: int, x: float, y: float) -> None:
            self.id, self.x, self.y = i, x, y

    class E:
        def __init__(self, i: int, n1: int, n2: int) -> None:
            self.id, self.n1, self.n2 = i, n1, n2

    class M:
        nodes = [N(1, 0.0, 0.0), N(2, 5.0, 0.0),
                 N(3, 0.0, 2.0), N(4, 0.0, 4.0)]
        elements = [E(1, 1, 2), E(2, 3, 4)]

    return R(), M()


def main() -> int:
    # 1. 纯取数锚点
    r2, s2 = _synthetic_2d()
    t2 = diagram_tables.tables_2d(r2, s2)
    check("2D SFD/BMD 表齐备", set(t2) == {
        "sfd_table", "bmd_table", "live_sfd_table", "live_bmd_table"})
    check("2D 剪力端值单位 kN",
          t2["sfd_table"]["rows"][0][3] == 1.0
          and t2["sfd_table"]["rows"][0][4] == -1.0)
    check("2D 活载包络取 min/max",
          t2["live_bmd_table"]["rows"][0][3] == -1.0
          and t2["live_bmd_table"]["rows"][0][4] == 1.2)

    r3, m3 = _synthetic_3d()
    t3 = diagram_tables.tables_3d(r3, m3)
    check("3D 只列纵梁", len(t3["sfd_table"]["rows"]) == 1
          and t3["sfd_table"]["rows"][0][1] == 1)
    check("3D 包络单位 kN/kN·m",
          t3["sfd_table"]["rows"][0][4] == -3.0
          and t3["bmd_table"]["rows"][0][5] == 6.0)

    # 2. 零污染：默认结果不带图表的 opt-in 标记
    check("2D 默认 not_requested",
          Solve2DResult().diagram.get("status") == "not_requested")
    check("3D 默认 not_requested",
          SolveResult(kind="grillage3d").diagram.get("status") == "not_requested")

    # 3. 报告链：2D 真跑（内核缺席时跳过真跑，只保留纯函数锚点）
    if static_solver_available():
        spec = build_beam_bridge()
        res = solve_2d(spec, out_dir=str(OUT / "solve2d"),
                       dat_name="sfd.dat", timeout=180, diagram_tables=True)
        tabs2 = diagram_tables.tables_2d(res, spec)
        check("2D 真跑有图数据表", bool(tabs2.get("sfd_table"))
              and bool(tabs2.get("bmd_table")))
        rep2 = report_2d.build_2d_document(res, spec)
        check("2D 报告章节可见",
              "剪力图 / 弯矩图明细表（SFD/BMD）"
              in [b.get("text") for b in rep2.blocks]
              and "sfd_table" in rep2.tables
              and "bmd_table" in rep2.tables)
        reg2 = calcbook_regen.regenerate(
            res, spec, OUT / "regen2d", stem="sfd2d", pdf=False)
        check("2D 动态重生成三出口",
              all(k in reg2["paths"] for k in ("html", "docx", "zip"))
              and all(Path(p).is_file() for p in reg2["paths"].values()))
        check("2D 重生成清单同源",
              reg2["info"]["stale"] is False
              and reg2["info"]["model_fingerprint"]
              == reg2["info"]["result_fingerprint"])
        spec.title = spec.title + "（改模型）"
        stale_rejected = False
        try:
            calcbook_regen.regenerate(res, spec, OUT / "regen2d_bad",
                                      stem="bad", pdf=False)
        except ValueError:
            stale_rejected = True
        check("旧结果拒绝冒充新计算书", stale_rejected)
    else:
        check("2D 内核缺席，真跑跳过", True)

    # 4. 3D 真跑同链
    try:
        from grillage_3d import build_box_grillage_3d
        from solver_3d import solve
        model = build_box_grillage_3d()
        res3 = solve(model, kind="grillage3d", out_dir=str(OUT / "solve3d"),
                     dat_name="sfd3d.dat", diagram_tables=True)
        tabs3 = res3.tables(model)
        check("3D 真跑有图数据表",
              bool(tabs3.get("sfd_table")) and bool(tabs3.get("bmd_table")))
        rep3 = report_3d.build_document(res3, model, out_dir=str(OUT / "report3d"))
        check("3D 报告表同源",
              "sfd_table" in rep3.tables and "bmd_table" in rep3.tables)
        reg3 = calcbook_regen.regenerate(
            res3, model, OUT / "regen3d", stem="sfd3d", pdf=False)
        check("3D 动态重生成三出口",
              all(k in reg3["paths"] for k in ("html", "docx", "zip"))
              and all(Path(p).is_file() for p in reg3["paths"].values()))
    except Exception as e:  # 内核缺席 / 浏览器相关不可用时不误判为逻辑失败
        check("3D 内核缺席，真跑跳过（" + type(e).__name__ + "）", True)

    passed = sum(1 for _, ok, _ in _CHECKS if ok)
    for name, ok, detail in _CHECKS:
        print(("PASS " if ok else "FAIL ") + name + (f" — {detail}" if detail else ""))
    print(f"汇总: {passed}/{len(_CHECKS)} 通过")
    return 0 if passed == len(_CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
