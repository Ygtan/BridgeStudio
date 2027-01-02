#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""输出侧对账守卫：内核写出的**每一个**机读产物 × 前处理是否有人读它。

为什么要这一层
--------------
P0~P2 打通的是「前处理能把参数写进 `.dat`」；反过来的一面一直没人系统盘过：
内核会写出 27 种机读文件，其中哪些前处理真的解析、哪些只是躺在磁盘上、
哪些连解析模块都没有。这一层把那张表变成**机器可校验**的东西，而不是文档
里的一句「应该都有」。

三条不能糊的口径
----------------
1. **产物清单来自内核源码，不是手抄**。每次运行都递归重扫
   ``FEM-Eigen/**/*.cpp,*.hpp``（排除 tests/build/out）里的文件名面量；
   表格里少一个/多一个都判 FAIL，所以这张表不会随时间偷偷过期。
2. **「有解析器」必须可验证**。声明 ``parser=("mod", "entry")`` 的，要求
   模块文件存在、根 shim 或包内实现源码里**真的出现这个产物名**、入口函数
   可导入可取到；任一不满足就 FAIL —— 不许只在文档里写「已支持」。
3. **不把「没人读」一律当缺口**。状态四分：
   ``pipeline`` 主求解链读它并进结果容器；``module`` 有独立解析模块但当前
   没有主链接线点；``redundant`` 内核另有产物/另一条路径覆盖同一能力
   （表里必须写明**覆盖者**，同样要可验证）；``gap`` 没人读也没有等价覆盖。
4. **``pipeline`` 要拿接线点说话**。条目可选写 ``reader="mod.entry"``，写了就
   必须能验（模块在 + 有 ``def`` + 可调用 + 源码里出现该产物名）；``alt_parser``
   是同产物的第二解析入口，同样要能验。未写的条目不判 FAIL，但已写/总数
   会算出来写进报告 —— 覆盖率是进度，不是「已全部验证」的许可。

本脚本不改任何代码、不跑求解，只做静态对账 + 少量 import 自检。
"""
from __future__ import annotations

import re
import sys
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from fem_eigen_export import FEM_EIGEN_DIR  # noqa: E402

REPORT = ROOT / "cases" / "OUTPUT_PARITY_report.txt"
FEM = Path(FEM_EIGEN_DIR)

#: 产物文件名面量（内核源码里写成字符串字面量的那些）
_PRODUCT_RE = re.compile(r'"([._][A-Za-z0-9_.]*\.(?:txt|csv)|\.result)"')

PASS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    PASS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


# ---------------------------------------------------------------- 产物总表
# 每条：(产物名, 写出它的内核源/开关, 解析模块, 入口函数, 状态, 说明)
#
# 状态口径见模块 docstring 第 3 条。`redundant` 的两条必须写清「谁覆盖」，
# 并由 C3 断言覆盖者自己也真的被读 —— 否则「等价覆盖」就成了空话。
PRODUCTS: list[dict[str, Any]] = [
    # ---- cable_solver.exe -------------------------------------------------
    dict(prod="_cable.txt", writer="cable_solver.cpp（成桥态主产物）",
         parser=("fem_eigen_cable", "parse_cable_result"), status="pipeline",
         note="下料索长 / 成桥索力 / 预抬高 / 制造线形 / 成桥位移，一处读全"),
    dict(prod="_stability.txt", writer="cable_solver.cpp（全过程弧长法）",
         parser=("stability_3d", "parse_stability_file"), status="pipeline",
         reader="fem_eigen_cable._read_stability",
         note="第 59 条接线：solve_cable_bridge 末尾读它 → res['stability'] → "
              "SolveResult.stability → report_3d「极值点稳定路径」章；"
              "无产物时返回空 dict 不出章"),
    dict(prod="_stage_stability.txt", writer="cable_solver.cpp（阶段稳定）",
         parser=("stability_3d", "parse_stability_text"), status="pipeline",
         reader="fem_eigen_cable._read_stability",
         alt_parser=("ansys_stage_stability", "parse_fem_stability"),
         note="STABASIS=STAGE 时主链按 BASIS 优先读它（避免与 REFERENCE 的同目录"
              "旧文件先到先得串数据）；但 [STAGES] 中间态段只有 alt_parser "
              "ansys_stage_stability 能读，那一条仍停在 module 侧"),

    # ---- example_3d_grillage / report / influence ------------------------
    dict(prod="_summary.txt", writer="example_3d_grillage.cpp（3D 主产物）",
         parser=("fem_eigen_3d", "parse_summary"), status="pipeline",
         note="阶段位移包络 + 梁内力包络 + 活载包络，3D 主结果都从这里来"),
    dict(prod=".report.txt", writer="example_3d_report.cpp",
         parser=("ansys_bridge_3d", "parse_fem_report_3d"), status="pipeline",
         note="与 ANSYS BEAM4 对拍用的纯文本报告"),
    dict(prod=".curvature.txt", writer="example_3d_report.cpp --curvature-detail",
         parser=("curvature_3d", "parse_curvature_txt"), status="module",
         note="无应力曲率 κ0 明细；模块在、3D 计算书章节尚未接线"),
    dict(prod=".shear3d.txt", writer="example_3d_report.cpp --shear3d-detail",
         parser=("shear3d_detail_3d", "parse_shear3d_txt"), status="pipeline",
         note="第五十八次回填：此前只有算例脚本私有函数读它，主链看不到"),
    dict(prod="_surface.csv", writer="example_3d_influence_surface.cpp",
         parser=("influence_surface_3d", "parse_surface_csv"), status="pipeline",
         note="列固定 x_node,y_node,eta；多目标只留最后一个文件（已告警）"),

    # ---- example_mixed.exe -----------------------------------------------
    dict(prod=".result", writer="example_mixed.cpp（2D 一次性静力主产物）",
         parser=("fem_eigen_export", "parse_result"), status="pipeline",
         note="2D 无施工阶段时的唯一主结果"),
    dict(prod=".modal.txt", writer="example_modal.cpp / example_3d_modal.cpp",
         parser=("modal_2d", "parse_modal_txt"), status="pipeline",
         note="周期 + 参与质量 + 振型，2D 支;3D 支见 resonance"),
    dict(prod=".length.txt", writer="example_mixed.cpp --length-detail-only",
         parser=("length_2d", "parse_length_txt"), status="pipeline",
         note="平面索长闭合 [LENGTH2D]"),
    dict(prod=".loss.txt", writer="example_mixed.cpp --loss-detail-only",
         parser=("prestress_loss_2d", "parse_loss_txt"), status="pipeline",
         note="非阶段分项预应力损失 [PRESTRESSLOSS2D]"),
    dict(prod=".newton.txt", writer="example_mixed.cpp --newton-detail-only",
         parser=("newton_2d", "parse_newton_txt"), status="pipeline",
         note="2D 内层 Newton 逐迭代过程量 [NEWTON2D]"),
    dict(prod=".opt.txt", writer="example_mixed.cpp --opt-detail-only",
         parser=("opt_2d", "parse_opt_txt"), status="pipeline",
         note="平面索力优化 [OPT2D]"),

    # ---- example_stage.exe -----------------------------------------------
    dict(prod="_stages.txt", writer="example_stage.cpp（正装）",
         parser=("solve_2d", "_parse_stages"), status="pipeline",
         note="成桥态取最后一行（正装按阶段号递增写）"),
    dict(prod="_stages_backward.txt", writer="example_stage.cpp --backward",
         parser=("solve_2d", "_parse_stages"), status="pipeline",
         note="第五十八次回填：成桥态取**第一行**（倒拆按阶段号递减写）"),
    dict(prod="_stages_iterated.txt", writer="example_stage.cpp --iterate",
         parser=("solve_2d", "_parse_stages"), status="pipeline",
         note="正装-倒拆迭代后的阶段结果"),
    dict(prod="_stages_camber_iterated.txt",
         writer="example_stage.cpp --camber-iterate",
         parser=("solve_2d", "_parse_stages"), status="pipeline",
         note="预拱度迭代后的阶段结果"),
    dict(prod="_camber.txt", writer="example_stage.cpp（有 *CAMBER 就无条件写）",
         parser=("solve_2d", "_parse_plain_camber_txt"), status="pipeline",
         note="第五十八次回填：预拱度一次解 + 安装标高，此前完全没人读"),
    dict(prod="_camber_iterated.txt", writer="example_stage.cpp --camber-iterate",
         parser=("solve_2d", "_parse_camber_txt"), status="pipeline",
         note="迭代收敛后的预拱度，字段与 _camber.txt 不同，不能混用"),
    dict(prod="_feedback.txt", writer="example_stage.cpp --feedback",
         parser=("solve_2d", "_parse_feedback_txt"), status="pipeline",
         note="实测反馈修正：实测/当前/灵敏度/修正量"),
    dict(prod="_iterate.txt", writer="example_stage.cpp --iterate",
         parser=("solve_2d", "_parse_iterate_txt"), status="pipeline",
         note="控制变量缩放系数与目标响应终值"),
    dict(prod=".stage.loss.txt", writer="example_stage.cpp --stage-loss-detail",
         parser=("prestress_loss_2d", "parse_stage_loss_txt"), status="pipeline",
         note="阶段分项损失，与非阶段 .loss.txt 严格隔离"),
    dict(prod=".stage.force.txt",
         writer="example_stage.cpp --stage-prestress-force",
         parser=("prestress_loss_2d", "parse_stage_force_txt"), status="pipeline",
         note="阶段有效预加力 Pe=P·loss（不是分项损失，两个文件可同时开）"),
    dict(prod=".stage.state.txt",
         writer="example_stage.cpp（STAGEEVOL=1 逐阶段束状态）",
         parser=("prestress_stage_state", "parse_state_txt"), status="pipeline",
         note="B-6a 逐阶段龄期演化状态；solve_2d 自动读入并供 "
              "psc_stage_timeline 同源互核与截面形成时间轴"),
    dict(prod=".stage.fatigue.txt",
         writer="example_stage.cpp --fatigue-detail / "
                "fem_eigen_c_solve_2d_stage",
         parser=("fatigue_kernel_2d", "parse_stage_fatigue_txt"),
         status="pipeline",
         reader="fatigue_kernel_2d.parse_stage_fatigue_txt",
         note="2D 施工阶段循环退化（opt-in *STAGE FATIGUE=1 + *FATIGUE2D）"
              "逐阶段逐单元 Miner 损伤与 E_eff；solve_2d 在模型显式给 "
              "fatigue_2d 时追加 --fatigue-detail 并读入 res.kernel_fatigue"),

    # ---- example_3d_stage_nl.exe -----------------------------------------
    dict(prod=".nlstage.txt", writer="example_3d_stage_nl.cpp",
         parser=("fem_eigen_stage_nl", "parse_nlstage"), status="pipeline",
         note="3D 非线性施工阶段逐阶段收敛量与位移"),

    # ---- example_3d_stage_backward.exe（opt-in 倒拆，2026-12-11）---------
    # 两条分开登记而不是合并成一条：文件名不同、口径不同（线性/非线性），
    # 而且线性口径有 O(ε0²) 的索预应力误差，报告里必须能区分是哪一种结果。
    dict(prod=".backward.txt", writer="example_3d_stage_backward.cpp",
         parser=("fem_eigen_stage_nl", "parse_backward"), status="pipeline",
         note="3D 施工阶段倒拆（线性口径）：**首项是成桥态**，按阶段号递减"),
    dict(prod=".backward_nl.txt", writer="example_3d_stage_backward.cpp --nl",
         parser=("fem_eigen_stage_nl", "parse_backward"), status="pipeline",
         note="3D 施工阶段倒拆（非线性口径，索承体系用这个）：首项同样是成桥态"),

    # ---- 等价覆盖（不是缺口，但必须写清谁覆盖） ---------------------------
    dict(prod="_stage_envelope.txt", writer="example_stage_envelope.cpp",
         parser=None, status="redundant",
         covered_by="_stages.txt",
         note="该 exe 前处理从未调用；同一「阶段包络」量由 solve_2d 从 "
              "_stages.txt 逐阶段取 min/max 得到（res.beam），口径相同。"
              "独立 exe 的价值是画图，前处理已有自己的绘图链，故不接"),
    dict(prod="_live_envelope.csv", writer="example_3d_beam_live.cpp",
         parser=None, status="redundant",
         covered_by="_summary.txt",
         note="该 exe 前处理从未调用；3D 梁活载包络由 example_3d_grillage 的 "
              "_summary.txt（live beam envelope 段）经 parse_summary 读入 "
              "res.live_beam，envelope_3d 再统一出图出表"),
    dict(prod="_live_state.txt",
         writer="example_influence.cpp / example_3d_grillage.cpp（车道完整状态影响线）",
         parser=("live_state_concurrent", "parse_live_state_file"), status="pipeline",
         note="B-7 车道同位置完整状态影响线；solve_2d / fem_eigen_3d 读入，"
              "供 concurrent_state / surface_concurrent_combo_3d 与 B-8 血缘"),
]

#: 扫描时排除的目录（内核测试/构建产物不算「内核产物」）
_SKIP_DIRS = {"tests", "build", "out", ".git", "cmake-build-debug",
              "cmake-build-release"}


def enumerate_products() -> set[str]:
    """从内核源码树递归枚举全部产物文件名面量（不手抄）。

    内核源码已拆分为 ``examples/``、``src/``、``include/fem/``，仅扫顶层
    会枚举为 0；因此按 ``rglob`` 遍历并沿用 ``_SKIP_DIRS`` 排除测试/构建产物。
    """
    found: set[str] = set()
    for path in FEM.rglob("*"):
        if path.suffix not in (".cpp", ".hpp"):
            continue
        if any(part in _SKIP_DIRS for part in Path(path).parts):
            continue
        try:
            text = path.read_text(encoding="utf-8", errors="replace")
        except OSError:
            continue
        found.update(m.group(1) for m in _PRODUCT_RE.finditer(text))
    found.discard(".txt")            # 基名拼接用的碎片，不是产物
    return found


def module_sources(module: str) -> list[Path]:
    """返回根 shim 与包内同名实现文件（包迁移后 token 可能在实现里）。"""
    out = [ROOT / f"{module}.py"]
    out.extend(sorted((ROOT / "bridgestudio").rglob(f"{module}.py")))
    return [p for p in out if p.is_file()]


def module_mentions(module: str, token: str) -> bool:
    p = ROOT / f"{module}.py"
    if not p.is_file():
        return False
    return token in p.read_text(encoding="utf-8", errors="replace")


def main() -> int:
    print("=" * 78)
    print("输出侧对账：内核产物 × 前处理解析器")
    print("=" * 78)
    print(f"内核目录：{FEM}")

    kernel = enumerate_products()
    table = {p["prod"] for p in PRODUCTS}
    check("C1 内核源码枚举到了产物（扫描本身有效）", len(kernel) >= 20,
          f"{len(kernel)} 个：{', '.join(sorted(kernel))[:120]}…")

    missing = sorted(kernel - table)
    extra = sorted(table - kernel)
    check("C2 表格覆盖内核全部产物，且没有凭空多写",
          not missing and not extra,
          (f"缺 {missing} " if missing else "") + (f"多 {extra}" if extra else "")
          or f"{len(kernel)}/{len(table)} 一一对应")

    # ---- 逐条验证「有解析器」的声明 ----
    bad: list[str] = []
    for p in PRODUCTS:
        par = p.get("parser")
        if not par:
            continue
        mod, entry = par
        srcs = module_sources(mod)
        if not srcs:
            bad.append(f"{p['prod']}：模块 {mod}.py 不存在")
            continue
        if not any(p["prod"] in s.read_text(encoding="utf-8", errors="replace")
                   for s in srcs):
            bad.append(f"{p['prod']}：{mod}.py 里根本没出现这个名字")
            continue
        try:
            m = __import__(mod)
            if not callable(getattr(m, entry, None)):
                bad.append(f"{p['prod']}：{mod}.{entry} 不可调用")
        except Exception as exc:                       # noqa: BLE001
            bad.append(f"{p['prod']}：import {mod} 失败（{exc}）")
    check("C3 每个「有解析器」的声明都可验证（模块存在 + 出现产物名 + 入口可调用）",
          not bad, "; ".join(bad)[:200] or f"{len([p for p in PRODUCTS if p['parser']])} 条全过")

    # ---- alt_parser：同一产物还有第二个解析入口，也要能验 ----
    bad_alt: list[str] = []
    for p in PRODUCTS:
        alt = p.get("alt_parser")
        if not alt:
            continue
        mod, entry = alt
        f = ROOT / f"{mod}.py"
        if not f.is_file():
            bad_alt.append(f"{p['prod']}：alt 模块 {mod}.py 不存在")
        elif p["prod"] not in f.read_text(encoding="utf-8", errors="replace"):
            bad_alt.append(f"{p['prod']}：alt 模块 {mod}.py 里没出现这个名字")
        else:
            try:
                m = __import__(mod)
                if not callable(getattr(m, entry, None)):
                    bad_alt.append(f"{p['prod']}：alt {mod}.{entry} 不可调用")
            except Exception as exc:                   # noqa: BLE001
                bad_alt.append(f"{p['prod']}：alt import {mod} 失败（{exc}）")
    check("C4 alt_parser（同产物第二解析入口）同样可验证",
          not bad_alt, "; ".join(bad_alt)[:160]
          or f"{len([p for p in PRODUCTS if p.get('alt_parser')])} 条")

    # ---- reader：pipeline 的「接线点」必须是真函数，不是文档里的一句话 ----
    # 口径：声明了 reader 的就必须可验证（模块在 + 有 def + 可调用 + 源码里出现
    # 该产物名，证明它真的碰这个文件名）。未声明的不判 FAIL —— 历史条目尚未逐条
    # 补接线点，这个数字如实写进报告，不拿它冒充「已全部验证」。
    bad_rd: list[str] = []
    for p in PRODUCTS:
        rd = p.get("reader")
        if not rd:
            continue
        if "." not in rd:
            bad_rd.append(f"{p['prod']}：reader 要写成 mod.entry，收到「{rd}」")
            continue
        mod, entry = rd.split(".", 1)
        f = ROOT / f"{mod}.py"
        if not f.is_file():
            bad_rd.append(f"{p['prod']}：reader 模块 {mod}.py 不存在")
            continue
        src = f.read_text(encoding="utf-8", errors="replace")
        if f"def {entry}(" not in src:
            bad_rd.append(f"{p['prod']}：{mod}.py 里没有 def {entry}(")
            continue
        if p["prod"] not in src:
            bad_rd.append(f"{p['prod']}：{mod}.py 里没出现这个产物名，"
                          f"说明它读的不是这个文件")
            continue
        try:
            m = __import__(mod)
            if not callable(getattr(m, entry, None)):
                bad_rd.append(f"{p['prod']}：{mod}.{entry} 不可调用")
        except Exception as exc:                       # noqa: BLE001
            bad_rd.append(f"{p['prod']}：import {mod} 失败（{exc}）")
    n_rd = len([p for p in PRODUCTS if p.get("reader")])
    n_pl = len([p for p in PRODUCTS if p["status"] == "pipeline"])
    check("C5 声明了 reader 的接线点都可验证（模块 + def + 可调用 + 出现产物名）",
          not bad_rd, "; ".join(bad_rd)[:220]
          or f"{n_rd}/{n_pl} 条 pipeline 已写成可验接线点，其余为历史条目")

    # ---- 逐条验证 redundant 的「覆盖者」也真的被读 ----
    prod_parser = {p["prod"]: p.get("parser") for p in PRODUCTS}
    bad2: list[str] = []
    for p in PRODUCTS:
        if p["status"] != "redundant":
            continue
        cov = p.get("covered_by")
        if not cov:
            bad2.append(f"{p['prod']}：redundant 却没写 covered_by")
            continue
        if cov not in prod_parser or not prod_parser[cov]:
            bad2.append(f"{p['prod']}：覆盖者 {cov} 自己也没有解析器")
    check("C6 每条 redundant 都写了覆盖者，且覆盖者自己真的被读",
          not bad2, "; ".join(bad2)[:160] or "2 条全过")

    # ---- 状态四分的分布 ----
    cnt: dict[str, int] = {}
    for p in PRODUCTS:
        cnt[p["status"]] = cnt.get(p["status"], 0) + 1
    check("C7 状态四分无未知值且 gap 为 0",
          set(cnt) <= {"pipeline", "module", "redundant", "gap"}
          and cnt.get("gap", 0) == 0,
          "、".join(f"{k}={v}" for k, v in sorted(cnt.items())))

    good = sum(1 for _, ok, _ in PASS if ok)
    lines = [f"{'PASS' if ok else 'FAIL'}  {n}" + (f"    [{d}]" if d else "")
             for n, ok, d in PASS]
    rows = "\n".join(
        f"  {p['prod']:<24} {p['status']:<10} {p.get('writer', '')}" for p in PRODUCTS)
    detail = "\n".join(
        f"  {p['prod']:<24} "
        f"{('.' + p['parser'][0] + '.' + p['parser'][1]) if p['parser'] else '—':<48}"
        f" {p.get('reader') or '':<34} {p['note']}" for p in PRODUCTS)
    head = [
        "输出侧对账报告（OUTPUT_PARITY）",
        "=" * 78,
        "",
        f"判据 {good}/{len(PASS)} 通过；内核产物 {len(kernel)} 个，表格 {len(table)} 条",
        "",
        "口径",
        "  1. 产物清单每次运行都重新扫内核 *.{cpp,hpp} 的字符串面量，表格过期即 FAIL。",
        "  2. 「有解析器」= 模块文件存在 + 模块源码里真的出现该产物名 + 入口可调用。",
        "  3. 状态四分：pipeline（主链读并进结果容器）/ module（有模块、主链未接）/",
        "     redundant（另有覆盖，须写 covered_by 且覆盖者自己也被读）/ gap（真空缺）。",
        "  4. module 与 redundant 都不是「已全部打通」的遁词：前者缺接线点、后者缺独立",
        "     出入口，都如实写在说明里，不升格、不粉饰。",
        "  5. reader 是「接线点」证据：写了就必须是真函数（模块在 + def 在 + 可调用 +",
        "     源码里出现产物名）。未写的不判 FAIL，但覆盖率算出来写在判据明细里，",
        "     不拿「大部分都有」冒充「已验证」。alt_parser 是同产物第二解析入口，同样可验。",
        "",
        "产物 × 状态 × 写出者",
        "-" * 78,
        rows,
        "",
        "产物 × 解析入口 × 接线点 × 说明",
        "-" * 78,
        detail,
        "",
        "判据明细",
        "-" * 78,
    ]
    REPORT.write_bytes((("\n".join(head + lines) + "\n")
                        .replace("\r\n", "\n")).encode("utf-8"))
    print(f"\n结果：{good}/{len(PASS)} 通过；报告 {REPORT}")
    return 0 if good == len(PASS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
