#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""在当前内核上复算归档算例，做数值比对（不是字节比对），不污染归档。

解决的问题：``run_all.py check`` 的 PASS 只证明归档未被删改；内核在归档
生成后若改动，check 仍全绿。本模块把选定算例的归档**整体备份**，调用原驱动
脚本在当前 FEM-Eigen / ANSYS 上真跑，抽取结果 CSV/报告的浮点数序列按相对
容差比对，最后**用备份恢复归档**（无论成功失败），并写复算报告。

流程::

    for case in 选定:
        backup = tempdir/<case>              # 归档快照
        run 驱动脚本 --case <case>            # 当前内核真跑（覆盖归档）
        new_nums = 抽取结果数值
        old_nums = 抽取 backup 数值
        compare(old, new, rtol)              # 数值比对（基准取自备份快照）
        overlay backup -> 归档               # 关键：覆盖式恢复，始终不留污染

数值抽取（不依赖报告文字格式）:
  * ``*.result`` / ``*.csv`` / ``*_envelope*.txt`` 中按行提取「数值行」，
    逐行解析为浮点列表；只比较两边都有的行键（文件名 + 行序），
    逐元素 ``abs(a-b) <= atol + rtol*max(|a|,|b|)``。
  * 报告文本（compare_report.txt）不作为数值源（含时间戳/措辞），
    仅用于确认重跑退出后判定仍为 PASS。
  * ANSYS 近零反力/位移分量会有 ±1e-8 量级浮点噪声；两侧都落在
    「该文件最大量级 × 1e-12」零带内的项按数值零处理，非零项不放宽。

用法::

    python cases/recompute.py --case CB01              # 复算单算例
    python cases/recompute.py --case CB01,CB02,NL01    # 多个
    python cases/recompute.py --case all --rtol 1e-6   # 全部（慢，需 ANSYS 许可）
    python cases/recompute.py --case 2d                # 9 个 2D 算例（快，推荐）
    python cases/recompute.py --case CB01 --dry-run    # 只演算不启求解器

实现要点（阶段 L 修复）：
  * 基准数值从备份快照抽取，与驱动脚本对归档的 unlink 完全隔离；
  * 恢复用覆盖式 copytree(dirs_exist_ok=True)，不用 rmtree + copytree——
    后者会触发受保护环境的批量删除拦截，造成 CSV 竞态误判与归档污染。

两种跑法（按驱动脚本的 CLI 自动选，不用手工指定）：
  * **单例模式**：脚本接受 ``--case``，逐个算例备份 → 跑 → 比对 → 恢复。
  * **整脚本模式**：脚本不接受 ``--case``（一次跑完自己那一组），就跑一次，
    但快照/恢复必须覆盖**同组全部目录** —— 否则「复算 A」会顺手把 B 的归档
    刷成当前结果。跑完删掉本次新产出的文件（只删快照里没有的直系文件）。
    这条是补的：此前注册表里 13/26 个驱动没有 ``--case``，``recompute --case
    <它们>`` 一律 ``RUN_FAILED (exit=2)``，看着像回归、其实是调用方式不对。

注意：
  * 需要 ANSYS / MSYS2 / FEM-Eigen 就绪（env_config --diagnose）；
    NL02 等纯内核算例不需要 ANSYS 许可。
  * 复算会临时覆盖归档目录，脚本执行期间勿手工编辑归档。
  * 退出码：全部数值一致 0；有超差/失败 1；环境缺失 2。
"""
from __future__ import annotations

import argparse
import json
import math
import re
import shutil
import subprocess
import sys
import tempfile
from datetime import datetime
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(ROOT))

from env_config import ENV  # noqa: E402

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

# 2D 算例快捷集合：连续梁 5 + 自然语言 6（含车道、非等跨、局部 UDL），
# 本机 ANSYS 许可下可全量复算。3D 弧长/索非线性算例不在此集合
# （慢且属内核自洽，另有报告）。
CASES_2D = ("CB01", "CB02", "CB03", "CB04", "CB05",
            "NL01", "NL02", "NL07", "NL03", "NL04", "NL05", "NL06")

# 算例 -> 驱动脚本（与 run_all.py DRIVERS 一致，此处只登记可安全复算的）
CASE_TO_SCRIPT: dict[str, str] = {}
_DRIVER_MAP = [
    ("run_cases.py", ["CB01", "CB02", "CB03", "CB04", "CB05"]),
    ("run_nl_cases.py", ["NL01", "NL03", "NL04", "NL05", "NL06"]),
    ("run_lane_cases.py", ["NL02", "NL07"]),
    ("run_cases_3d.py", ["CB3D01", "CB3D02"]),
    ("run_cases_cable.py", ["CB3D03", "CB3D04"]),
    ("run_cases_truss.py", ["CB3D18"]),
    ("run_cases_curvature.py", ["CB3D24"]),
    ("run_cases_curvature_fullbridge.py", ["CB3D30"]),
    ("run_cases_combo.py", ["CB3D25", "CB3D27", "CB3D28"]),
    ("run_cases_combo_find.py", ["CB3D29"]),
    ("run_cases_creep_kappa.py", ["CB3D31"]),
    ("run_cases_timoshenko.py", ["CB3D32"]),
    ("run_cases_curvature_cr.py", ["CB3D26"]),
    ("run_cable_solver_smoke.py", ["CB3D05"]),
    ("run_cases_3d_loads.py", ["CB3D06", "CB3D07", "CB3D08"]),
    ("run_cases_tower.py", ["CB3D09"]),
    ("run_cases_nl.py", ["CB3D10"]),
    ("run_cases_susp.py", ["CB3D11", "CB3D12"]),
    ("run_cases_erection.py", ["CB3D13"]),
    ("run_cases_sag.py", ["CB3D14", "CB3D15"]),
    ("run_cases_beamnl.py", ["CB3D16"]),
    ("run_cases_snap.py", ["CB3D17"]),
    ("run_cases_frame.py", ["CB3D19"]),
    ("run_cases_completion.py", ["CB3D21"]),
    ("run_cases_limit_point.py", ["CB3D22"]),
    ("run_cases_stage_state.py", ["CB3D23"]),
]
for _script, _cases in _DRIVER_MAP:
    for _c in _cases:
        CASE_TO_SCRIPT[_c] = _script

# 结果文件 glob：从这些文件抽取浮点数值做比对。
# 排除 .inp/.dat/.out（输入或含非数值日志），排除 *_ansys.out（含时间戳）。
RESULT_GLOBS = ("*.result", "*_disp.csv", "*_reac.csv", "*_elem.csv",
                "*_link.csv", "*_spring.csv", "*_fem.csv", "*_cable.txt",
                "*_envelope*.txt", "*_stage_stability.txt", "*.sag",
                "*.snap", "*.beam", "*.frame", "*_report.txt")

# 从一行文本中提取所有浮点数（含 Fortran E 记法、前导空格、逗号分隔）
_NUM_RE = re.compile(r"[-+]?\d*\.?\d+(?:[EeDd][-+]?\d+)?")


def _norm_token(tok: str) -> str:
    return tok.replace("D", "E").replace("d", "e")


def extract_numbers(folder: Path) -> dict[str, list[float]]:
    """返回 {相对文件名: 扁平浮点列表}。跳过空文件与非数值文件。"""
    out: dict[str, list[float]] = {}
    seen: set[str] = set()
    for pat in RESULT_GLOBS:
        for p in folder.glob(pat):
            if p.name in seen or not p.is_file():
                continue
            seen.add(p.name)
            try:
                text = p.read_text(encoding="utf-8", errors="replace")
            except OSError:
                continue
            nums: list[float] = []
            is_csv = p.suffix.lower() == ".csv"
            for line in text.splitlines():
                # 跳过含 '=' 的元数据行：如 elapsed_ms=33.1 / iterations=10 /
                # closure_err=... —— 这些是运行指纹，不是物理结果，重跑必变。
                # 对非线性求解器(cable_solver/snap_probe 等)尤其关键，否则
                # 耗时/迭代数字会被误当成数值差异（worst_rel 虚高到 1e5）。
                if "=" in line:
                    continue
                toks = _NUM_RE.findall(line)
                if not toks:
                    continue
                # CSV 结果行首列是节点/单元 ID。ANSYS 会因作业顺序重编号
                # （如 1..50 vs 1001..1050），ID 不参与物理比对，只比其后数值。
                start = 1 if (is_csv and len(toks) > 1) else 0
                for tok in toks[start:]:
                    try:
                        nums.append(float(_norm_token(tok)))
                    except ValueError:
                        pass
            if nums:
                out[p.name] = nums
    return out


def compare_numbers(old: dict[str, list[float]], new: dict[str, list[float]],
                    rtol: float, atol: float) -> dict:
    """逐文件比对浮点序列。报告缺失文件、长度差、首个超差点。"""
    details: list[dict] = []
    for name in sorted(old.keys() | new.keys()):
        if name not in old:
            details.append(dict(file=name, status="NEW_FILE", n_old=0,
                                n_new=len(new[name])))
            continue
        if name not in new:
            details.append(dict(file=name, status="MISSING", n_old=len(old[name]),
                                n_new=0))
            continue
        a, b = old[name], new[name]
        if len(a) != len(b):
            details.append(dict(file=name, status="LEN_DIFF",
                                n_old=len(a), n_new=len(b)))
            continue
        # 只在「两侧都处于文件量级的数值零带」时忽略 ANSYS 近零噪声。
        # 非零项仍走原来的 atol + rtol 判据，不放宽任何物理量。
        mag = max((abs(v) for v in a + b), default=0.0)
        zero_band = 1e-12 * mag
        worst_rel = 0.0
        worst_abs = 0.0
        bad = 0
        first_bad = None
        for i, (x, y) in enumerate(zip(a, b)):
            if abs(x) <= zero_band and abs(y) <= zero_band:
                continue
            d = abs(x - y)
            scale = atol + rtol * max(abs(x), abs(y))
            worst_abs = max(worst_abs, d)
            if scale > 0:
                worst_rel = max(worst_rel, d / scale)
            if d > scale:
                bad += 1
                if first_bad is None:
                    first_bad = dict(idx=i, old=x, new=y, abs_diff=d, tol=scale)
        details.append(dict(file=name, status="OK" if bad == 0 else "MISMATCH",
                            n_old=len(a), n_new=len(b), bad=bad,
                            worst_abs=worst_abs, worst_rel=worst_rel,
                            first_bad=first_bad))
    ok = all(d["status"] == "OK" for d in details)
    return dict(ok=ok, details=details)


def case_dir(case: str) -> Path | None:
    """短码（CB01/NL02）-> 实际目录（前缀匹配，与 run_all.py 同口径）。"""
    direct = HERE / case
    if direct.is_dir():
        return direct
    matches = sorted(p for p in HERE.iterdir()
                     if p.is_dir() and p.name.startswith(case))
    if len(matches) == 1:
        return matches[0]
    if len(matches) > 1:
        # 前缀歧义（如 CB3D1 匹配多个）时取完全一致长度最短者无法消歧，返回 None
        return None
    return None


def run_case(case: str, script: str, python_exe: str,
             dry_run: bool) -> tuple[bool, str]:
    """调用原驱动脚本真跑（在归档目录原地）。"""
    if dry_run:
        return True, "(dry-run 未启动求解器)"
    cmd = [python_exe, str(HERE / script), "--case", case]
    try:
        r = subprocess.run(cmd, cwd=str(HERE), text=True, env=ENV.env(),
                           encoding="utf-8", errors="replace")
        return r.returncode == 0, "exit={}".format(r.returncode)
    except OSError as exc:
        return False, "启动失败: {}".format(exc)


# ---------------------------------------------------------------- 驱动 CLI 审计
#: 一部分驱动脚本是「一次跑完自己那一组算例」，根本不接受 `--case`。
#: 注册表里却把它们当可单例复算 —— 于是 `recompute --case CB3D21` 永远拿到
#: `RUN_FAILED (exit=2)`。这不是数值回归，却和真回归长得一模一样，最容易被
#: 人当成"内核变了"去查。这里先静态审一遍，再决定用单例模式还是整脚本模式。
_CASE_CLI_CACHE: dict[str, bool] = {}


def script_supports_case(script: str) -> bool:
    """驱动脚本是否接受 `--case`（扫源码，不启动子进程）。"""
    if script not in _CASE_CLI_CACHE:
        try:
            t = (HERE / script).read_text(encoding="utf-8", errors="replace")
        except OSError:
            _CASE_CLI_CACHE[script] = False
        else:
            _CASE_CLI_CACHE[script] = ('"--case"' in t) or ("'--case'" in t)
    return _CASE_CLI_CACHE[script]


def cases_of_script(script: str) -> list[str]:
    return [c for c, s in CASE_TO_SCRIPT.items() if s == script]


def audit_drivers() -> tuple[list[str], list[str]]:
    """返回 (支持 --case 的脚本, 只支持整脚本跑的脚本)。"""
    per_case, whole = [], []
    for script in sorted(set(CASE_TO_SCRIPT.values())):
        (per_case if script_supports_case(script) else whole).append(script)
    return per_case, whole


def recompute_whole_script(script: str, want: list[str], rtol: float, atol: float,
                           python_exe: str, dry_run: bool) -> dict[str, dict]:
    """整脚本模式：跑一次驱动（它会写自己那一组算例），只比对 want 里的算例。

    这个脚本会重写**同组全部算例目录**，所以快照/恢复也必须覆盖同组全部目录，
    不能只快照被点名的那一个 —— 否则"复算 A"顺手把 B 的归档刷成当前结果了。
    """
    group = cases_of_script(script)
    dirs = {c: case_dir(c) for c in group}
    results: dict[str, dict] = {}
    with tempfile.TemporaryDirectory(prefix="recompute_all_") as tmp:
        snap: dict[str, Path] = {}
        before: dict[str, set[str]] = {}
        for c, d in dirs.items():
            if d is None:
                continue
            dst = Path(tmp) / c
            shutil.copytree(d, dst)
            snap[c] = dst
            before[c] = {p.name for p in d.iterdir() if p.is_file()}
        old = {c: extract_numbers(snap[c]) for c in snap}

        def _one(c: str, ok_run: bool, msg: str, dry: bool) -> dict:
            base = dict(case=c, script=script, run_mode="whole_script",
                        rtol=rtol, atol=atol, dry_run=dry, n_old_files=len(old.get(c, {})))
            if c not in snap:
                return {**base, "ok": False, "run_ok": ok_run, "run_msg": msg,
                        "details": [dict(status="NO_DIR",
                                         note="算例目录未找到或不唯一")]}
            if not ok_run:
                return {**base, "ok": False, "run_ok": False, "run_msg": msg,
                        "details": [dict(status="RUN_FAILED", note=msg)]}
            src = old[c] if dry else extract_numbers(dirs[c])
            return {**base, "ok": True, "run_ok": True, "run_msg": msg,
                    **compare_numbers(old[c], src, rtol, atol)}

        if dry_run:
            for c in want:
                results[c] = _one(c, True, "(dry-run 未启动求解器)", True)
            return results
        try:
            r = subprocess.run([python_exe, str(HERE / script)], cwd=str(HERE),
                               text=True, env=ENV.env(),
                               encoding="utf-8", errors="replace")
            ok_run = r.returncode == 0
            msg = "整脚本 exit={}".format(r.returncode)
            for c in want:
                results[c] = _one(c, ok_run, msg, False)
        except OSError as exc:
            for c in want:
                results[c] = _one(c, False, "启动失败: {}".format(exc), False)
        finally:
            # 覆盖式恢复 + 删掉本次新产出的文件（只删快照里没有的直系文件，
            # 也就是刚才这一跑写出来的那些），不留残留、不碰归档原有内容。
            for c, d in dirs.items():
                if d is None or c not in snap:
                    continue
                shutil.copytree(snap[c], d, dirs_exist_ok=True)
                now = {p.name for p in d.iterdir() if p.is_file()}
                for name in sorted(now - before[c]):
                    try:
                        (d / name).unlink()
                    except OSError:
                        pass
    return results


def recompute_cases(cases: list[str], rtol: float, atol: float,
                    python_exe: str, dry_run: bool) -> list[dict]:
    """按驱动脚本分组复算：支持 --case 的走单例，否则整脚本跑一次。"""
    groups: dict[str, list[str]] = {}
    for c in cases:
        groups.setdefault(CASE_TO_SCRIPT[c], []).append(c)
    got: dict[str, dict] = {}
    for script, cs in groups.items():
        if script_supports_case(script):
            for c in cs:
                print("[{}/{}] 复算 {} ...".format(len(got) + 1, len(cases), c), flush=True)
                got[c] = recompute_one(c, rtol, atol, python_exe, dry_run)
        else:
            print("[{}/{}] 复算 {} ... （{} 不支持 --case，整脚本一次跑完）"
                  .format(len(got) + 1, len(cases), ",".join(cs), script), flush=True)
            got.update(recompute_whole_script(script, cs, rtol, atol, python_exe, dry_run))
    return [got[c] for c in cases if c in got]


def recompute_one(case: str, rtol: float, atol: float,
                  python_exe: str, dry_run: bool) -> dict:
    script = CASE_TO_SCRIPT.get(case)
    d = case_dir(case)
    if script is None:
        return dict(case=case, ok=False, error="未登记的算例（无驱动脚本）")
    if d is None:
        return dict(case=case, ok=False, error="算例目录未找到或不唯一: " + case)

    result: dict = dict(case=case, script=script, run_mode="per_case",
                        rtol=rtol, atol=atol, dry_run=dry_run)

    with tempfile.TemporaryDirectory(prefix="recompute_") as tmp:
        backup = Path(tmp) / case
        shutil.copytree(d, backup)
        # 基准数值必须从**备份快照**抽取，不能在归档目录抽：驱动脚本在求解前
        # 会 unlink 旧 CSV，某些受保护环境下删除被延迟，原目录可能被读到空值。
        # 备份是进入本算例瞬间的完整快照，与驱动脚本运行完全隔离。
        old_nums = extract_numbers(backup)
        result["n_old_files"] = len(old_nums)
        try:
            ok, msg = run_case(case, script, python_exe, dry_run)
            result["run_ok"] = ok
            result["run_msg"] = msg
            if dry_run:
                # 演算模式：用备份自身比对，验证比对器工作，数值必一致
                cmp = compare_numbers(old_nums, extract_numbers(backup), rtol, atol)
            elif not ok:
                cmp = dict(ok=False, details=[dict(status="RUN_FAILED", note=msg)])
            else:
                cmp = compare_numbers(old_nums, extract_numbers(d), rtol, atol)
            result.update(cmp)
        finally:
            # 关键：始终用备份恢复归档，无论成功、失败、异常。
            # 用覆盖式 copytree 而非 rmtree：驱动脚本求解前会 unlink 旧 CSV，
            # 备份已含全部归档文件，直接覆盖回去即可；避免整目录删除触发
            # 环境的批量删除保护（该保护会延迟 unlink，造成竞态误判）。
            shutil.copytree(backup, d, dirs_exist_ok=True)
            result["restored"] = True
    return result


def main() -> int:
    ap = argparse.ArgumentParser(description="当前内核复算 + 数值比对（不污染归档）")
    ap.add_argument("--case", required=True,
                    help="算例名（如 CB01），逗号分隔多个，或 all")
    ap.add_argument("--rtol", type=float, default=1e-6, help="相对容差（默认 1e-6）")
    ap.add_argument("--atol", type=float, default=1e-9, help="绝对容差（默认 1e-9）")
    ap.add_argument("--python", default=str(ENV.python_exe), help="Python 解释器")
    ap.add_argument("--dry-run", action="store_true",
                    help="不启求解器，仅验证比对器与备份恢复机制")
    ap.add_argument("--json", action="store_true", help="机器可读输出")
    args = ap.parse_args()

    selector = args.case.strip().lower()
    if selector == "all":
        cases = sorted(CASE_TO_SCRIPT)
    elif selector == "2d":
        cases = list(CASES_2D)
    else:
        cases = [c.strip() for c in args.case.split(",") if c.strip()]
    unknown = [c for c in cases if c not in CASE_TO_SCRIPT]
    if unknown:
        print("未登记算例: " + ", ".join(unknown), file=sys.stderr)
        return 2

    per_case, whole = audit_drivers()
    if whole:
        print("驱动审计: {} 个脚本支持 --case；{} 个只能整脚本跑（{}）".format(
            len(per_case), len(whole), ", ".join(whole)), flush=True)

    results = recompute_cases(cases, args.rtol, args.atol, args.python, args.dry_run)
    for r in results:
        flag = "OK" if r.get("ok") else "FAIL"
        print("   {} ({})  {}".format(flag, r.get("script", "-"),
                                      r.get("error") or r.get("run_msg", "")))
        for dd in r.get("details", []):
            if dd.get("status") != "OK":
                # 驱动失败时 details 项是 {status: RUN_FAILED, note: ...}，无 file 键；
                # 文件比对失败项才有 file/n_old/n_new。用 .get 兼容两种形态。
                print("      ! {}: {} (old={} new={}){}".format(
                    dd.get("file", "(run)"), dd.get("status"),
                    dd.get("n_old"), dd.get("n_new"),
                    ("  " + str(dd.get("note"))) if dd.get("note") else ""))

    n_ok = sum(1 for r in results if r.get("ok"))
    ok = n_ok == len(results)
    report = dict(generated_at=datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
                  rtol=args.rtol, atol=args.atol, dry_run=args.dry_run,
                  ok=ok, passed=n_ok, total=len(results),
                  fem_head=_git_head(ROOT.parent / "FEM-Eigen"),
                  studio_head=_git_head(ROOT),
                  results=results)
    out = HERE / ".regression" / "recompute_report.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n",
                   encoding="utf-8")

    if args.json:
        print(json.dumps(dict(ok=ok, passed=n_ok, total=len(results)),
                         ensure_ascii=False))
    else:
        print("=" * 96)
        print("复算汇总: {}/{} 一致 ({})  -> {}".format(
            n_ok, len(results), "PASS" if ok else "FAIL", out))
        print("=" * 96)
    return 0 if ok else 1


def _git_head(repo: Path) -> str | None:
    try:
        r = subprocess.run(["git", "-C", str(repo), "rev-parse", "--short", "HEAD"],
                           capture_output=True, text=True, timeout=10)
        return r.stdout.strip() if r.returncode == 0 else None
    except (OSError, subprocess.SubprocessError):
        return None


if __name__ == "__main__":
    raise SystemExit(main())
