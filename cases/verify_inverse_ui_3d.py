#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""无应力状态法反演接 UI 的离线判据（不启动 Streamlit）。

为什么要单独一套
----------------
反演块（`ui_3d._inverse_block`）把"跑几十次正演"包在一个按钮后面。这类
界面代码最容易出的不是力学错，而是**契约错**：

1. 不点按钮就偷偷迭代（页面一刷新就跑几分钟，用户以为卡死）；
2. 结果不按模型指纹失效（改了参数还拿旧下料表当本次结果）；
3. 下料表的量纲换算写错（分组 `x` 是相对量、逐根 `x` 是绝对 L0，
   两者显示反了，读者拿到的下料长度差 5 个数量级）。

所以判据分三层：纯函数换算（A）、源码契约（B）、分组选择与端到端（C/D）。
真跑只用 4 根索的小模型，秒级完成，不进归档。

用法：
    C:\\Users\\user\\anaconda3\\python.exe cases/verify_inverse_ui_3d.py [--only A,B]
"""
from __future__ import annotations

import argparse
import ast
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
for p in (str(ROOT), str(HERE)):
    if p not in sys.path:
        sys.path.insert(0, p)

from cable_stayed_3d import build_cable_stayed_3d               # noqa: E402
from env_config import ENV                                      # noqa: E402
from unstressed_inverse_3d import (                             # noqa: E402
    GroupVariable, Target, Variable, mirror_groups, plane_groups,
    read_variable, solve_inverse,
)
from ui_3d import _inverse_rows                                 # noqa: E402

OUT = ROOT / "out" / "inverse_ui"
EXE = Path(ENV.fem_exe("example_3d_stage_nl.exe"))
UI = ROOT / "ui_3d.py"

CHECKS: list[dict] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append({"name": name, "ok": bool(ok), "detail": detail})
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  {detail}" if detail else ""))


# ------------------------------------------------------------------ A 换算
def fam_a() -> None:
    print("\n[A] 下料表换算：分组相对 / 分组绝对 / 逐根")
    base = {1: 10.0, 2: 10.0, 3: 20.0}

    g = GroupVariable(kind="L0", elems=[1, 2])
    rows = _inverse_rows([g], {g.name: 0.001}, base)
    check("A1 分组相对量：L0 = L0⁰·(1+x)，pct = 100x",
          len(rows) == 1 and rows[0]["L0_min_m"] == 10.01
          and rows[0]["L0_max_m"] == 10.01
          and abs(rows[0]["相对改动_pct"] - 0.1) < 1e-12
          and rows[0]["索数"] == 2,
          f"{rows[0] if rows else '空'}")

    ga = GroupVariable(kind="L0", elems=[1, 2], relative=False)
    rows = _inverse_rows([ga], {ga.name: 0.05}, base)
    check("A2 分组绝对量（relative=False）：L0 = L0⁰+x，pct 按基准折算",
          len(rows) == 1 and abs(rows[0]["L0_min_m"] - 10.05) < 1e-12
          and abs(rows[0]["相对改动_pct"] - 0.5) < 1e-12,
          f"{rows[0] if rows else '空'}")

    p = Variable(kind="L0", elem=3)
    rows = _inverse_rows([p], {p.name: 19.8}, base)
    check("A3 逐根：x 本身是 L0（米），pct 相对基准",
          len(rows) == 1 and rows[0]["L0_min_m"] == 19.8
          and abs(rows[0]["相对改动_pct"] + 1.0) < 1e-9,
          f"{rows[0] if rows else '空'}")

    rows = _inverse_rows([Variable(kind="L0", elem=3)], {}, base)
    check("A4 解里没有这个变量就跳过，不编造 0 行", rows == [], f"{rows}")

    k = Variable(kind="KAPPA0", elem=3)
    rows = _inverse_rows([k], {k.name: 1e-3}, base)
    check("A5 非 L0 变量不进下料表（本块只出索的 L0）", rows == [], f"{rows}")

    big = GroupVariable(kind="L0", elems=[1, 2])
    rows = _inverse_rows([big], {big.name: 0.5}, {1: 10.0, 2: 10.0})
    check("A6 相对量 +50% 的极端值也照实显示（不做静默截断）",
          rows[0]["L0_min_m"] == 15.0, f"{rows[0]}")


# ------------------------------------------------------------------ B 契约
def _fn(name: str) -> ast.FunctionDef:
    tree = ast.parse(UI.read_text(encoding="utf-8"))
    for node in tree.body:
        if isinstance(node, ast.FunctionDef) and node.name == name:
            return node
    raise KeyError(name)


def _calls(node: ast.AST, fn_name: str) -> list[ast.Call]:
    out = []
    for n in ast.walk(node):
        if isinstance(n, ast.Call):
            f = n.func
            if isinstance(f, ast.Name) and f.id == fn_name:
                out.append(n)
            elif isinstance(f, ast.Attribute) and f.attr == fn_name:
                out.append(n)
    return out


def fam_b() -> None:
    print("\n[B] 源码契约：opt-in / 指纹失效 / 出现条件")
    src = UI.read_text(encoding="utf-8")
    check("B1 `_inverse_block` 已定义并从 render 的 cable_stayed 分支调用",
          "def _inverse_block" in src
          and "if res.kind == \"cable_stayed\":" in src
          and "_inverse_block(doc, res)" in src,
          f"调用点 {src.count('_inverse_block(doc, res)')} 处")

    fn = _fn("_inverse_block")
    btn = [n for n in ast.walk(fn) if isinstance(n, ast.Call)
           and isinstance(n.func, ast.Attribute) and n.func.attr == "button"]
    solve_calls = _calls(fn, "solve_inverse")
    inside = False
    for n in ast.walk(fn):
        if isinstance(n, ast.If) and any(c in btn for c in _calls(n, "button")):
            if solve_calls and all(any(c is sc for sc in _calls(n, "solve_inverse"))
                                   for c in solve_calls):
                inside = True
    check("B2 solve_inverse 只在按钮 if 体内（不点按钮不迭代）",
          len(btn) == 1 and bool(solve_calls) and inside,
          f"button {len(btn)} 个、solve_inverse 调用 {len(solve_calls)} 处")

    check("B3 结果按模型指纹失效（换模型/改参数立即隐藏旧下料表）",
          'state.get("fp") != res.fingerprint' in src,
          "指纹比较写在结果展示入口")

    check("B4 只在有施工阶段且至少 2 根索时出现（线性模型不显示这块）",
          "if not stages or len(cables) < 2:" in src,
          "没有 stages 就没有 L0 可调")

    check("B5 双索面才提供分层分组（单索面给 x 镜像与逐根两项）",
          'mode_labels = ["按索面分层（对称张拉组）"] if is_dual else []' in src,
          "is_dual 由 y 坐标集合判定")


# ------------------------------------------------------------------ C 分组
def _small(planes: int):
    return build_cable_stayed_3d(
        main_span=80.0, side_span=30.0, panel=5.0, n_cable=4,
        q_deck=100e3, staged=True, cable_planes=planes)


def fam_c() -> None:
    print("\n[C] 分组选择：双索面分层 / 单索面镜像")
    m2, meta2 = _small(2)
    cables2 = sorted(int(e.id) for e in m2.elements
                     if next(t for t in m2.etypes if t.id == e.etype).kind == "CABLE")
    ys = {round(float(n.y), 3) for n in m2.nodes if abs(n.z) < 1e-6}
    g2, i2 = plane_groups(m2, cables2, tol=0.05)
    check("C1 双索面（y=±B/2）选分层分组：四元组、无 partial",
          len(ys) > 1 and i2["sizes"][4] > 0 and not i2["partial"]
          and len(g2) == i2["sizes"][4],
          f"y 集合 {sorted(ys)}、{len(cables2)} 索 → {len(g2)} 组"
          f"（4 元组 {i2['sizes'][4]}、2 元组 {i2['sizes'][2]}）")

    m1, _ = _small(1)
    cables1 = sorted(int(e.id) for e in m1.elements
                     if next(t for t in m1.etypes if t.id == e.etype).kind == "CABLE")
    ys1 = {round(float(n.y), 3) for n in m1.nodes if abs(n.z) < 1e-6}
    g1, i1 = mirror_groups(m1, cables1, tol=0.05)
    check("C2 单索面（y 全为 0）不提供分层，镜像分组为二元组",
          len(ys1) == 1 and all(len(g.elems) <= 2 for g in g1),
          f"y 集合 {sorted(ys1)}、{len(cables1)} 索 → {len(g1)} 组"
          f"（最大组 {max(len(g.elems) for g in g1)} 根）")


# ------------------------------------------------------------------ D 端到端
def fam_d() -> None:
    print("\n[D] 端到端：小模型真跑一次，表与解一致")
    m, meta = _small(1)
    cables = sorted(int(e.id) for e in m.elements
                    if next(t for t in m.etypes if t.id == e.etype).kind == "CABLE")
    groups, _info = mirror_groups(m, cables, tol=0.05)
    nm = {int(n.id): n for n in m.nodes}
    em = {int(e.id): e for e in m.elements}

    def deck_end(e):
        a, b = nm[em[e].n1], nm[em[e].n2]
        return int(a.id) if abs(a.z) <= abs(b.z) else int(b.id)

    nodes = sorted({deck_end(e) for e in cables})
    targets = [Target(kind="DISP", node=n, dof=3, value=0.0) for n in nodes[:4]]
    r = solve_inverse(m, groups, targets, max_iter=2, tol=1e-4,
                      out_dir=OUT, dat_name="ui_a.dat")
    base = {e: read_variable(m, Variable(kind="L0", elem=e)) for e in cables}
    rows = _inverse_rows(list(groups), r["x"], base)

    check("D1 反演跑通并出表（行数 = 变量数，每行都有有限 L0）",
          bool(r["x"]) and len(rows) == len(groups)
          and all(0.0 < row["L0_min_m"] < 1e4 for row in rows),
          f"{r['iterations']} 轮 {r['n_solve']} 次正演、{len(rows)} 行、"
          f"L0 范围 {min(x['L0_min_m'] for x in rows):.4f}~"
          f"{max(x['L0_max_m'] for x in rows):.4f} m")

    ok = True
    detail = []
    for g, row in zip(groups, rows):
        xv = r["x"][g.name]
        exp = base[g.elems[0]] * (1.0 + xv)
        # 表里 L0 显示到 6 位小数（round），比对容差就取半个末位量级
        if (abs(row["L0_min_m"] - exp) > 1e-6
                or abs(row["L0_max_m"] - exp) > 1e-6):
            ok = False
        detail.append(f"{g.name}: {row['L0_min_m']:.6f} vs {exp:.6f}")
    check("D2 表里 L0 与 x 的换算逐个吻合（不是另算一套）", ok,
          "; ".join(detail[:3]) + (" …" if len(detail) > 3 else ""))


# ------------------------------------------------------------------ E 渲染
def fam_e() -> None:
    """用 Streamlit AppTest 真渲染一次：这是唯一能抓住"st 参数写错"的判据。

    D 族验证的是力学与换算，抓不到 `st.metric` 里把列表当标量用这类错误
    ——实测就是靠这条族发现 `residual_phys` 是逐目标列表、不是标量。
    """
    print("\n[E] AppTest 真实渲染：不点不跑 / 点了出表")
    from streamlit.testing.v1 import AppTest

    smoke = OUT / "_smoke_inverse_ui.py"
    smoke.write_text(
        "import sys\n"
        f"sys.path.insert(0, {str(ROOT)!r})\n"
        "from types import SimpleNamespace\n"
        "from cable_stayed_3d import build_cable_stayed_3d\n"
        "from ui_3d import _inverse_block\n"
        "m, _ = build_cable_stayed_3d(main_span=80.0, side_span=30.0,"
        " panel=5.0, n_cable=4, q_deck=100e3, staged=True)\n"
        "doc = SimpleNamespace(model=m, params={}, kind='cable_stayed', info={})\n"
        "res = SimpleNamespace(fingerprint='smoke')\n"
        "_inverse_block(doc, res)\n",
        encoding="utf-8")

    at = AppTest.from_file(str(smoke), default_timeout=600)
    at.run()
    check("E1 渲染无异常、控件齐全、未点击时不产生表格（不偷偷迭代）",
          not at.exception and len(at.dataframe) == 0
          and [b.label for b in at.button] == ["反算无应力索长"],
          f"异常 {[str(e.value)[:60] for e in at.exception]}；"
          f"button {[b.label for b in at.button]}、"
          f"selectbox {[s.label for s in at.selectbox]}、"
          f"number_input {[n.label for n in at.number_input]}、"
          f"未点击 dataframe {len(at.dataframe)} 个")

    at.number_input[1].set_value(1)          # 迭代上限压到 1，秒级
    at.button[0].click()
    at.run()
    metrics = {m.label: m.value for m in at.metric}
    dl = [b.label for b in at.get("download_button")]
    check("E2 点击后真跑并出下料表：4 个指标 + 1 张表 + CSV 下载，无异常",
          not at.exception and len(at.dataframe) == 1 and bool(dl)
          and set(metrics) == {"状态", "残差 max", "轮数 / 正演", "秩 / 类型"},
          f"异常 {[str(e.value)[:60] for e in at.exception]}；指标 {metrics}；"
          f"下载 {dl}")

    check("E3 迭代上限=1 时如实报未收敛并给处置建议（不把半步当结果）",
          metrics.get("状态") == "未收敛"
          and any("未收敛" in w.value for w in at.warning),
          f"状态 {metrics.get('状态')}；警告 "
          f"{[w.value[:30] for w in at.warning]}")

    # 再次 rerun（按钮回到 False）：结果分支必须仍可执行。
    # 实测第一版把 `Variable` 只写在按钮 if 体内的 import 里，第二次 rerun
    # 走结果分支时 NameError——AppTest 只跑一次抓不到，必须显式多跑一次。
    at.run()
    check("E4 二次 rerun（按钮回到 False）结果仍可渲染，下料表不丢",
          not at.exception and len(at.dataframe) == 1,
          f"异常 {[str(e.value)[:80] for e in at.exception]}；"
          f"dataframe {len(at.dataframe)} 个")


FAMS = (("A", fam_a), ("B", fam_b), ("C", fam_c), ("D", fam_d),
        ("E", fam_e))


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", default="", help="只跑某族，如 A,B")
    args = ap.parse_args()
    if not EXE.is_file():
        print(f"内核缺失：{EXE}", file=sys.stderr)
        return 2
    OUT.mkdir(parents=True, exist_ok=True)
    only = {s.strip().upper() for s in args.only.split(",") if s.strip()}
    for key, fn in FAMS:
        if not only or key in only:
            fn()

    bad = [c for c in CHECKS if not c["ok"]]
    lines = [
        "=" * 96,
        "无应力状态法反演接 UI：离线判据（不启动 Streamlit 服务）",
        "=" * 96,
        "A 纯函数换算（分组相对/分组绝对/逐根/跳过/非 L0/极端值）",
        "B 源码契约（调用点、solve_inverse 只在按钮体内、指纹失效、出现条件、分组）",
        "C 分组选择（双索面四元组 / 单索面二元组）",
        "D 端到端（小模型真跑，表与 x 逐个吻合）",
        "E AppTest 真实渲染（未点击无表 / 点击出表+CSV / 上限=1 如实报未收敛）",
        "",
        "-" * 96,
    ]
    for c in CHECKS:
        lines.append(f"{'PASS' if c['ok'] else 'FAIL'}  {c['name']}")
        if c["detail"]:
            lines.append(f"      {c['detail']}")
    lines += ["", "-" * 96,
              f"合计：{len(CHECKS) - len(bad)}/{len(CHECKS)} 通过，"
              f"失败 {len(bad)} 条"]
    (HERE / "INVERSE_UI_report.txt").write_text("\n".join(lines) + "\n",
                                                encoding="utf-8")
    print("\n" + "-" * 96)
    for c in CHECKS:
        print(f"{'PASS' if c['ok'] else 'FAIL'}  {c['name']}")
    print(f"合计：{len(CHECKS) - len(bad)}/{len(CHECKS)} 通过，失败 {len(bad)} 条")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
