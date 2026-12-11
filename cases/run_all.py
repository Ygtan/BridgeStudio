#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""CB 系列算例统一入口 / 端到端回归基线。

背景：cases/ 下有 22 个驱动脚本、39 个算例目录（33 CB + 6 NL）、
41 份冻结报告（CB3D13 含 3 份），彼此独立、没有总入口，也没有「结果是
否被后续内核/导出改动悄悄弄绿」的守卫。本模块只新增入口，不改任何既有
算例产物、不动黄金基线（冻结值只在显式 freeze 时更新）。

四种用法::

    python cases/run_all.py list                 # 列出脚本 -> 算例 -> 报告映射
    python cases/run_all.py check                # 只读归档，秒级；输出总判定表
    python cases/run_all.py check --strict-hash  # 额外校验报告字节级指纹
    python cases/run_all.py freeze               # 从当前归档重建 golden.csv
    python cases/run_all.py run [--script X]     # 真正重跑求解器（会覆盖报告）
    python cases/source_fingerprint.py --freeze  # 建立源码指纹 baseline（FEM+Studio+驱动）
    python cases/source_fingerprint.py --compare # 报源码是否较 baseline 陈旧

``check`` 的判定链（不依赖 ANSYS 是否安装，可在任意机器跑）::

    报告存在 -> 报告判定 PASS/FAIL -> 关键产物数量不低于冻结值
              -> (可选) 报告 sha256 与 golden 一致
              -> 源码指纹状态 FRESH/STALE（默认仅提示；--require-fresh-source 计入失败）

注意：归档 PASS 只证明归档未被删改，不代表当前内核能复现。源码状态 STALE 时
需跑 ``recompute.py`` 在当前内核上复算，再决定是否重新 freeze。

``check`` 输出末尾的 ``N/N`` 汇总行与 41 个 verify 脚本同格式，可直接作为
第 42 个守卫接入批量复核。退出码：全部通过 0，否则 1。
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import re
import subprocess
import sys
from datetime import datetime
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
from env_config import ENV  # noqa: E402  跨机路径解析（cases/ 同目录）
import source_fingerprint as SRC  # noqa: E402  源码陈旧检测（cases/ 同目录）
GOLDEN = HERE / ".regression" / "golden.csv"
SUMMARY = HERE / "_regression_summary.txt"

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

# ---------------------------------------------------------------------------
# 1. 驱动脚本 -> 算例映射（按现有 16 个脚本的实际产出登记）
# ---------------------------------------------------------------------------

DRIVERS: list[dict] = [
    dict(script="run_cases.py", cases=["CB01", "CB02", "CB03", "CB04", "CB05"],
         arg=True, note="2D 连续梁 + 自重/集中力/弹性支承"),
    dict(script="run_nl_cases.py", cases=["NL01", "NL03", "NL04", "NL05", "NL06"],
         arg=True, note="自然语言驱动（ModelSpec->BridgeSpec）端到端：NL01 同 CB01 / "
                        "NL03 多集中力 / NL04 混合支座 / NL05 非等跨支座 / NL06 局部 UDL"),
    dict(script="run_lane_cases.py", cases=["NL02", "NL07"],
         arg=True, note="JTG D60 车道荷载端到端（NL02 车道长口径 / NL07 Pk 主跨口径 opt-in；"
                        "影响线包络 S_Q + 三组合，档 B 无 ANSYS）"),
    dict(script="run_cases_3d.py", cases=["CB3D01", "CB3D02"],
         arg=True, note="3D 三跨箱梁 / 空间效应 (BEAM4 vs BEAM188)"),
    dict(script="run_cases_cable.py", cases=["CB3D03", "CB3D04"],
         arg=True, note="3D 斜拉桥 / 拱桥 BEAM4+LINK180"),
    dict(script="run_cases_truss.py", cases=["CB3D18"],
         arg=True, note="60m 空间钢桁架全 TRUSS vs ANSYS LINK180（无阶段线性口径）"),
    dict(script="run_cases_curvature.py", cases=["CB3D24"],
         arg=True, note="B5 无应力曲率 κ0 vs ANSYS BEAM4 等效节点力矩（单元级）"),
    dict(script="run_cases_curvature_fullbridge.py", cases=["CB3D30"],
         arg=True, note="B2b 全桥 12 单元阶梯 κ0（My 图离散演示）vs ANSYS BEAM4 等效节点力矩"),
    dict(script="run_cases_combo.py", cases=["CB3D25", "CB3D27", "CB3D28"],
         arg=True, note="斜拉-悬索协作体系：CB3D25 单索面真实分担 35%；"
                        "3A CB3D27 双索面 susp_planes=2；"
                        "3B CB3D28 成桥态自洽目标力 coop_ok=1"),
    dict(script="run_cases_combo_find.py", cases=["CB3D29"],
         arg=False, note="B1-B 内核级协作找形 COOP_FIND=1：内核自身 coop_ok=1 "
                         "+ 16 轮写回，成桥索力与 CB3D28 逐值一致"),
    dict(script="run_cases_creep_kappa.py", cases=["CB3D31"],
         arg=False, note="B2c dφ-κ0 龄期耦合：K0COUPLE=1 两步闭式 + FEM 真跑；"
                         "默认 Δφ 口径 off 基线，档 B 不升能力矩阵"),
    dict(script="run_cases_timoshenko.py", cases=["CB3D32"],
         arg=False, note="B3 3D Timoshenko 悬臂：SHEAR3D=1 闭式 "
                         "+ ANSYS BEAM188 RECT/SHEAR 逐节点对拍"),
    dict(script="run_cases_curvature_cr.py", cases=["CB3D26"],
         arg=False, note="B5 共转列式 κ0 小转角 vs ANSYS BEAM188+NLGEOM 等效端弯矩"),
    dict(script="run_cable_solver_smoke.py", cases=["CB3D05"],
         arg=False, note="非线性成桥态内核自洽（无 ANSYS 基准）"),
    dict(script="run_cases_3d_loads.py", cases=["CB3D06", "CB3D07", "CB3D08"],
         arg=True, note="真实分布荷载 / 自重 / 梯形荷载"),
    dict(script="run_cases_tower.py", cases=["CB3D09"],
         arg=False, note="真实竖直塔柱斜拉桥"),
    dict(script="run_cases_nl.py", cases=["CB3D10"],
         arg=False, note="非线性成桥态 vs ANSYS NLGEOM+LINK180"),
    dict(script="run_cases_susp.py", cases=["CB3D11", "CB3D12"],
         arg=False, note="地锚式 / 自锚式悬索桥成桥态"),
    dict(script="run_cases_erection.py", cases=["CB3D13"],
         arg=False, note="自动平衡边跨 + 施工阶段逐阶段对标"),
    dict(script="run_cases_sag.py", cases=["CB3D14", "CB3D15"],
         arg=False, note="索垂度 Ernst / 带索自重空缆态"),
    dict(script="run_cases_beamnl.py", cases=["CB3D16"],
         arg=False, note="大转动梁柱 CR 梁 vs BEAM188+NLGEOM"),
    dict(script="run_cases_snap.py", cases=["CB3D17"],
         arg=False, note="snap-through 球面弧长法 vs ARCLEN"),
    dict(script="run_cases_frame.py", cases=["CB3D19"],
         arg=False, note="刚架后屈曲 vs BEAM188+ARCLEN"),
    dict(script="run_cases_completion.py", cases=["CB3D21"],
         arg=False, note="成桥态起点全过程稳定两段对标"),
    dict(script="run_cases_limit_point.py", cases=["CB3D22"],
         arg=False, note="真实斜拉桥越过极值点 + 下降段"),
    dict(script="run_cases_stage_state.py", cases=["CB3D23"],
         arg=False, note="施工阶段中间态起点全过程稳定"),
]

# 编号跳空：不是遗漏，是当时按能力矩阵分档立项，此处显式登记避免误解。
KNOWN_GAPS = {
    "CB3D20": "编号预留，未立项（阶段态起点已被 CB3D23 覆盖）",
}
# CB3D18 已于 2026-11-20 立项为「空间钢桁架 vs ANSYS LINK180」对拍算例，
# 补上 6 桥型 × ANSYS 对拍矩阵最后缺的 truss 一格；不再是预留编号。

# FEM 侧 *.report.txt 是内核原始输出，不作为校核报告判定，仅计入产物指纹。
FEM_REPORT_SUFFIX = ".report.txt"

# 关键产物分组：freeze 记录每组的实际文件数，check 要求不低于冻结值。
ARTIFACT_GROUPS = {
    "pre": ("*.dat", "*.sag", "*.beam", "*.snap", "*.frame", "*.model.json"),
    "apdl": ("*.inp",),
    "fem": ("*.result", "*_cable.txt", "*_fem.csv", "*.report.txt",
            "*_stage_stability.txt"),
    # --generate-only 会 unlink *_disp/_reac/_elem.csv 并重写 run_log；
    # 这两组证据必须纳入指纹，否则归档被破坏时守卫仍然假绿。
    "ansys": ("*_disp.csv", "*_reac.csv", "*_elem.csv", "*_link.csv",
              "*_spring.csv", "*.out"),
    "evidence": ("run_log.txt", "*_run_log.txt", "manifest.txt", "*_manifest.txt"),
}

FAIL_MARKERS = ("总判定: FAIL", "FAIL ——", " RESULT: FAILED", "RESULT: FAIL",
                "[FAIL]", "Traceback (most recent call last)", "AssertionError")
PASS_MARKERS = ("总判定: PASS", "PASS ——", "RESULT: ALL CHECKS PASSED",
                "CASE PASSED", "CHECKS PASSED", "[PASS]", "全部通过",
                # CB3D22 等报告的收尾是「判据: N checks, 0 failed」，无 PASS 字样
                "checks, 0 failed")

#: verdict_line 的两级标记：行首（判定行的真正形态）优先，包含匹配兜底。
VERDICT_HEAD_MARKERS = ("总判定", "RESULT:", "CASE PASSED", "ALL CHECKS PASSED",
                        "[PASS]", "结论", "判据:", "判定:")
VERDICT_ANY_MARKERS = ("总判定", "RESULT", "PASSED", "PASS ——", "[PASS]",
                       "结论", "通过")


# ---------------------------------------------------------------------------
# 2. 报告发现与判定
# ---------------------------------------------------------------------------

def case_dirs() -> list[Path]:
    # CB = 手写 kwargs 驱动；NL = 自然语言驱动（run_nl_cases.py）。
    # 两类算例走同一套求解/对比函数，校核口径一致，统一纳入回归守卫。
    return sorted(p for p in HERE.iterdir() if p.is_dir()
                  and (p.name.startswith("CB") or p.name.startswith("NL")))


def discover_reports() -> list[tuple[str, Path]]:
    """返回 (算例目录名, 报告路径)；排除 FEM 内核原始 *.report.txt。"""
    out: list[tuple[str, Path]] = []
    for d in case_dirs():
        for p in sorted(d.glob("*report*.txt")):
            if p.name.endswith(FEM_REPORT_SUFFIX):
                continue
            out.append((d.name, p))
    return out


def judge_report(path: Path) -> str:
    """PASS / FAIL / UNKNOWN —— 只读文本，不执行任何求解器。"""
    text = path.read_text(encoding="utf-8", errors="replace")
    for m in FAIL_MARKERS:
        if m in text:
            return "FAIL"
    for m in PASS_MARKERS:
        if m in text:
            return "PASS"
    return "UNKNOWN"


def verdict_line(text: str) -> str:
    """提取报告的判定行，供 golden 存人工可读摘要。

    分两轮，**先认行首、再退回包含**：报告末尾常有人手口径注记（"不改上方
    冻结判定" 这类），注记里也会出现「判定 / RESULT」字样。只按「包含」
    从后往前找，注记那行会把真正的判定行顶掉 —— 2026-12-11 重刷 CB3D21
    就踩到了：verdict_line 从 `RESULT: ALL CHECKS PASSED` 退化成注记末句。
    行首标记才是判定行的形态，包含匹配只作兜底。
    """
    lines = [ln.strip() for ln in text.splitlines() if ln.strip()]
    for s in reversed(lines):
        if s.startswith(VERDICT_HEAD_MARKERS):
            return s[:200]
    for s in reversed(lines):
        if any(m in s for m in VERDICT_ANY_MARKERS):
            return s[:200]
    return ""


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def artifact_counts(case: Path) -> dict[str, int]:
    out: dict[str, int] = {}
    for group, patterns in ARTIFACT_GROUPS.items():
        seen: set[Path] = set()
        for pat in patterns:
            seen.update(case.glob(pat))
        out[group] = len(seen)
    return out


# ---------------------------------------------------------------------------
# 3. golden.csv
# ---------------------------------------------------------------------------

GOLDEN_FIELDS = ["case", "report", "sha256", "verdict", "verdict_line",
                 "n_pre", "n_apdl", "n_fem", "n_ansys", "n_evidence", "frozen_at"]


def freeze() -> int:
    """全量重建 golden.csv。

    **只更新几个算例时不要用本函数** —— 它给每一行都盖当前时间戳、并按
    csv 默认行尾整表重写（golden.csv 现状是 `\r\r\r\n` 与 `\r\n` 混存的
    历史脏数据，整表重写会造出几十行假 diff）。单算例刷新用
    ``python cases/refresh_golden.py --case <短码>``：只换命中行、保留每行
    自己的行尾、内容没变时不碰 frozen_at。
    """
    GOLDEN.parent.mkdir(parents=True, exist_ok=True)
    rows: list[dict] = []
    now = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    for case_name, report in discover_reports():
        text = report.read_text(encoding="utf-8", errors="replace")
        c = artifact_counts(report.parent)
        rows.append(dict(case=case_name, report=report.name, sha256=sha256(report),
                         verdict=judge_report(report), verdict_line=verdict_line(text),
                         n_pre=c["pre"], n_apdl=c["apdl"], n_fem=c["fem"],
                         n_ansys=c["ansys"], n_evidence=c["evidence"],
                         frozen_at=now))
    with GOLDEN.open("w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=GOLDEN_FIELDS)
        w.writeheader()
        w.writerows(rows)
    print("已冻结 {} 份校核报告 -> {}".format(len(rows), GOLDEN))
    print("  判定分布: " + ", ".join(
        "{} {}".format(k, sum(r["verdict"] == k for r in rows))
        for k in ("PASS", "FAIL", "UNKNOWN")))
    return 0 if all(r["verdict"] == "PASS" for r in rows) else 1


def load_golden() -> dict[tuple[str, str], dict]:
    if not GOLDEN.exists():
        return {}
    with GOLDEN.open("r", encoding="utf-8", newline="") as f:
        return {(r["case"], r["report"]): r for r in csv.DictReader(f)}


# ---------------------------------------------------------------------------
# 4. check —— 默认只读，秒级
# ---------------------------------------------------------------------------

def check(strict_hash: bool = False, as_json: bool = False,
          require_fresh_source: bool = False) -> int:
    golden = load_golden()
    src = SRC.compare()
    results: list[dict] = []
    for case_name, report in discover_reports():
        row = dict(case=case_name, report=report.name, verdict="UNKNOWN",
                   hash_ok="—", artifact_ok="—", issues=[])
        v = judge_report(report)
        g = golden.get((case_name, report.name))
        row["verdict"] = v
        if v != "PASS":
            row["issues"].append(
                "报告判定非 PASS: " + v +
                ("（冻结时为 PASS，回归退化）" if g and g.get("verdict") == "PASS" else ""))
        if g is None:
            row["issues"].append("golden 无此报告（需 freeze）")
        else:
            if strict_hash:
                same = sha256(report) == g["sha256"]
                row["hash_ok"] = "Y" if same else "N"
                if not same:
                    row["issues"].append("报告 sha256 与冻结值不一致")
            c = artifact_counts(report.parent)
            bad = []
            for key, label in (("pre", "前处理"), ("apdl", "APDL"),
                               ("fem", "FEM结果"), ("ansys", "ANSYS证据"),
                               ("evidence", "归档证据")):
                frozen = int(g["n_" + key] or 0)
                if c[key] < frozen:
                    bad.append("{} {}<{}".format(label, c[key], frozen))
            row["artifact_ok"] = "Y" if not bad else "N"
            row["issues"].extend(bad)
        results.append(row)

    # 有算例目录但完全没有校核报告的，单独列出（CB3D15 等由自身报告承担，已覆盖）
    n_pass = sum(r["verdict"] == "PASS" and not r["issues"] for r in results)
    n_total = len(results)
    ok = n_pass == n_total and n_total > 0
    # 源码陈旧：默认只提示不计入 N/N（归档本身仍有效）；--require-fresh-source 时计入。
    stale = src["status"] == "STALE"
    stale_blocks = require_fresh_source and stale
    if stale_blocks:
        ok = False

    if as_json:
        print(json.dumps(dict(ok=ok, passed=n_pass, total=n_total, results=results,
                              source=dict(status=src["status"],
                                          changed=len(src["changed"]),
                                          added=len(src["added"]),
                                          removed=len(src["removed"]),
                                          blocks=stale_blocks)),
                         ensure_ascii=False, indent=2))
    else:
        print("=" * 96)
        print("CB 系列端到端回归检查：报告判定 / 产物完整性{}".format(
            " / 字节级指纹" if strict_hash else ""))
        print("=" * 96)
        print("  {:<44s} {:<44s} {:>6s} {:>7s} {:>7s}".format(
            "算例目录", "报告", "判定", "指纹", "产物"))
        print("-" * 96)
        for r in results:
            flag = "OK" if not r["issues"] else "FAIL"
            print("  {:<44s} {:<44s} {:>6s} {:>7s} {:>7s}  {}".format(
                r["case"][:44], r["report"][:44], r["verdict"],
                r["hash_ok"], r["artifact_ok"], flag))
            for issue in r["issues"]:
                print("      ! " + issue)
        print("-" * 96)
        if KNOWN_GAPS:
            print("  已知编号跳空: " + "; ".join(
                "{} = {}".format(k, v) for k, v in sorted(KNOWN_GAPS.items())))
        # 源码状态：归档绿不等于当前内核能复现，必须显式报出。
        if src["status"] == "FRESH":
            print("  源码状态: FRESH（归档与当前源码指纹一致）")
        elif src["status"] == "STALE":
            print("  源码状态: STALE —— 源码较 baseline 变更 {} / 新增 {} / 删除 {}；"
                  "归档可能不代表当前内核，建议 recompute".format(
                      len(src["changed"]), len(src["added"]), len(src["removed"])))
            print("           " + ("已按 --require-fresh-source 计入失败" if stale_blocks
                                  else "仅提示，未计入 N/N（如需强制用 --require-fresh-source）"))
        else:
            print("  源码状态: NO_BASELINE —— 先跑 python cases/source_fingerprint.py --freeze")
        print("  汇总: {}/{} 通过  ({})".format(n_pass, n_total,
                                            "PASS" if ok else "FAIL"))
        print("=" * 96)

    lines = [
        "CB 系列端到端回归检查",
        "生成时间: " + datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        "命令: run_all.py check" + (" --strict-hash" if strict_hash else ""),
        "golden: " + str(GOLDEN),
        "源码状态: {}（变更 {}/新增 {}/删除 {}{}）".format(
            src["status"], len(src["changed"]), len(src["added"]), len(src["removed"]),
            "，已计入失败" if stale_blocks else "，仅提示"),
        "汇总: {}/{} 通过  {}".format(n_pass, n_total, "PASS" if ok else "FAIL"),
        "",
    ]
    for r in results:
        lines.append("{:<44s} {:<44s} {:<8s} {}".format(
            r["case"], r["report"], r["verdict"], "; ".join(r["issues"]) or "OK"))
    SUMMARY.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return 0 if ok else 1


# ---------------------------------------------------------------------------
# 5. run / list
# ---------------------------------------------------------------------------

def list_drivers() -> int:
    print("=" * 96)
    print("驱动脚本 -> 算例映射（{} 个脚本 / {} 个算例）".format(
        len(DRIVERS), sum(len(d["cases"]) for d in DRIVERS)))
    print("=" * 96)
    for d in DRIVERS:
        print("  {:<32s} {:<32s} {}".format(
            d["script"], ",".join(d["cases"]), d["note"]))
    print("-" * 96)
    for k, v in sorted(KNOWN_GAPS.items()):
        print("  {:<32s} {}".format(k, v))
    return 0


def run(script_filter: str | None, generate_only: bool, python_exe: str) -> int:
    selected = [d for d in DRIVERS if not script_filter or d["script"] == script_filter]
    if not selected:
        print("未找到脚本: " + str(script_filter), file=sys.stderr)
        return 1
    results: dict[str, bool] = {}
    for d in selected:
        cmd = [python_exe, str(HERE / d["script"])]
        if d["arg"]:
            cmd += ["--case", "all"]
        if generate_only:
            cmd += ["--generate-only"]
        print("\n" + "=" * 96)
        print("调用: " + " ".join(cmd))
        try:
            r = subprocess.run(cmd, cwd=str(HERE), text=True, env=ENV.env(),
                               encoding="utf-8", errors="replace")
            results[d["script"]] = (r.returncode == 0)
            print("  exit = {}".format(r.returncode))
        except OSError as exc:
            results[d["script"]] = False
            print("  启动失败: {}".format(exc))
    print("\n" + "=" * 96)
    for name, ok in results.items():
        print("  {:<32s} {}".format(name, "PASS" if ok else "FAIL"))
    print("=" * 96)
    return 0 if all(results.values()) else 1


def main() -> int:
    ap = argparse.ArgumentParser(description="CB 系列算例统一入口 / 端到端回归基线")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("list", help="列出驱动脚本与算例映射")
    p_check = sub.add_parser("check", help="只读检查现有归档（默认，秒级）")
    p_check.add_argument("--strict-hash", action="store_true",
                         help="额外校验报告 sha256 与冻结值逐字节一致")
    p_check.add_argument("--json", action="store_true", help="机器可读输出")
    p_check.add_argument("--require-fresh-source", action="store_true",
                         help="源码较 baseline 陈旧时计入失败（CI 防回归用）")
    sub.add_parser("freeze", help="从当前归档重建 golden.csv")
    p_run = sub.add_parser("run", help="真正重跑求解器（会覆盖现有报告）")
    p_run.add_argument("--script", default=None, help="只跑指定脚本文件名")
    p_run.add_argument("--generate-only", action="store_true", help="只生成前处理/APDL")
    p_run.add_argument("--python", default=str(ENV.python_exe),
                       help="Python 解释器路径（默认取 config.local.json / 环境变量）")
    args = ap.parse_args()
    if args.cmd == "list":
        return list_drivers()
    if args.cmd == "check":
        return check(args.strict_hash, args.json, args.require_fresh_source)
    if args.cmd == "freeze":
        return freeze()
    if args.cmd == "run":
        return run(args.script, args.generate_only, args.python)
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
