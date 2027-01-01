#!/usr/bin/env python3
"""守卫全景扫描工具：把 `.github/workflows/guards.yml` 的全部 ``run`` 命令在本地实跑一遍。

背景（2027-01-01 教训）：CI 的 Ubuntu runner 无 FEM-Eigen 内核 exe，部分守卫
在无内核环境整段 SKIP——真内核语义漂移（如 `verify_live_state_2d` 的默认
行为变更、MCT 导入的 solve-ready 适配缺失）被长期掩盖，直到本地全景实跑才
暴露。本工具在本地（有内核的环境）逐条实跑 guards.yml 全部 ``run: python
cases/...`` 命令，作为周期性全景核查；与 `precommit_check.py`（提交门禁）
互补。**不进 CI**——避免守卫递归执行全部守卫。

用法::

    python cases/guard_sweep.py                 # 全量串行（最稳，推荐）
    python cases/guard_sweep.py --jobs 4        # 并行加速
    python cases/guard_sweep.py --filter psc    # 只跑命令行含 "psc" 的项
    python cases/guard_sweep.py --list          # 只列出命令不执行
    python cases/guard_sweep.py --json out.json # 追加机器可读结果

退出码：全部 PASS → 0；存在 FAIL（含 TIMEOUT）→ 1。

**并行边界（如实标注）**：``--jobs > 1`` 仅对使用独立 tempdir 的守卫安全。
部分守卫共享 ``out/`` 产物目录或走 safe-delete 清理预算（``scope=turn``
按进程组累计，批量阈值默认 50）——并行会令预算合并提前触发
``SAFE_DELETE_BULK_CONFIRM_REQUIRED``，甚至产物互踩导致对拍计数失真
（2027-01-01 实测：157 条 --jobs 4 出现 4 项此类假 FAIL，串行复核全部
rc=0）。**结论以串行全景为准**；``--jobs`` 只用于快速初筛，FAIL 项必须
串行复核后再定性。
"""

from __future__ import annotations

import argparse
import json
import re
import shlex
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DEFAULT_YML = ROOT / ".github" / "workflows" / "guards.yml"


@dataclass(frozen=True)
class GuardCmd:
    """一条从 guards.yml 提取的守卫命令（完整命令行，含参数）。"""

    name: str          # YAML 步骤名（- name: ...），缺失时用脚本名兜底
    cmdline: str       # 完整命令行（逐字取自原文，不做任何改写）
    line_no: int       # run: 所在行号（便于人工核对）


def parse_guard_commands(yml_path: Path) -> list[GuardCmd]:
    """从 workflow YAML 提取全部 ``run: python ...`` 命令。

    完整保留命令行（含参数）——此前 ad-hoc 扫描用 ``\\S+`` 只抓一个 token
    把 `run_all.py check --strict-hash` 的参数丢掉造成 3 项误报，本函数
    以整行为准，``shlex.split`` 解析执行。全景包含 ``cases/`` 与
    ``scripts/verify/`` 两侧的守卫（后者为截面/曲率等几何守卫）。
    """
    if not yml_path.is_file():
        raise FileNotFoundError(f"guards.yml 不存在：{yml_path}")
    out: list[GuardCmd] = []
    cur_name = ""
    for i, raw in enumerate(yml_path.read_text(encoding="utf-8").splitlines(), 1):
        m = re.match(r"\s*(?:-\s*)?name:\s*(.+?)\s*$", raw)
        if m:
            cur_name = m.group(1).strip()
            continue
        m = re.match(r"\s*(?:-\s*)?run:\s*(.+?)\s*$", raw)
        if m:
            cmd = m.group(1)
            cur_name_after = ""    # 任何 run 都终结 name 的作用域
            if cmd.startswith("python"):
                # 步骤名缺失/重复时用脚本名兜底，保证每个条目可定位
                script = next((t for t in shlex.split(cmd)
                               if t.endswith(".py")), cmd)
                out.append(GuardCmd(name=cur_name or script,
                                    cmdline=cmd, line_no=i))
            cur_name = cur_name_after
    return out


def run_one(cmd: GuardCmd, timeout: float) -> tuple[str, int, float, str]:
    """执行一条守卫命令，返回 (name, rc, elapsed, tail)。

    tail 取输出末行（截断到 100 字符），便于汇总时定位失败原因；
    超时按 FAIL 处理（rc=124，与 GNU timeout 惯例一致）。
    """
    t0 = time.monotonic()
    try:
        r = subprocess.run(shlex.split(cmd.cmdline), cwd=ROOT,
                           capture_output=True, text=True, timeout=timeout)
        rc = int(r.returncode)
        tail = ((r.stdout or "") + (r.stderr or "")).strip().splitlines()
        last = tail[-1].strip() if tail else ""
    except subprocess.TimeoutExpired:
        rc, last = 124, f"TIMEOUT after {timeout:g}s"
    return (cmd.name, rc, time.monotonic() - t0, last[:100])


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--yml", type=Path, default=DEFAULT_YML,
                    help="workflow YAML 路径（默认仓库内 guards.yml）")
    ap.add_argument("--jobs", type=int, default=1,
                    help="并行度（默认 1 串行；结论以串行为准，--jobs 仅快速初筛，"
                         "共享 out/ 产物或 safe-delete 预算的守卫并行会假 FAIL）")
    ap.add_argument("--filter", default="",
                    help="只跑命令行包含该子串的项")
    ap.add_argument("--timeout", type=float, default=600.0,
                    help="单条命令超时秒数（默认 600）")
    ap.add_argument("--list", action="store_true", help="只列出命令不执行")
    ap.add_argument("--json", type=Path, default=None,
                    help="把结果追加写入 JSON 文件（机器可读）")
    args = ap.parse_args(argv)

    cmds = parse_guard_commands(args.yml)
    if args.filter:
        cmds = [c for c in cmds if args.filter in c.cmdline]
    print(f"guards.yml 守卫命令：{len(cmds)} 条"
          + (f"（filter={args.filter!r}）" if args.filter else ""))

    if args.list:
        for c in cmds:
            print(f"  L{c.line_no:>4}  {c.cmdline}")
        return 0

    results: list[tuple[str, int, float, str]] = []
    t0 = time.monotonic()
    if args.jobs > 1:
        with ThreadPoolExecutor(max_workers=args.jobs) as ex:
            results = list(ex.map(lambda c: run_one(c, args.timeout), cmds))
    else:
        for i, c in enumerate(cmds, 1):
            name, rc, el, last = run_one(c, args.timeout)
            mark = "PASS" if rc == 0 else "FAIL"
            print(f"[{i:>3}/{len(cmds)}] [{mark}] {name} ({el:.1f}s)"
                  + (f" | {last}" if rc != 0 else ""))
            results.append((name, rc, el, last))
    wall = time.monotonic() - t0

    bad = [(n, rc, last) for n, rc, _el, last in results if rc != 0]
    n_pass = len(results) - len(bad)
    print("=" * 72)
    print(f"守卫全景：{n_pass}/{len(results)} PASS"
          f"（耗时 {wall:.0f}s，jobs={args.jobs}）")
    for n, rc, last in bad:
        print(f"  FAIL rc={rc}  {n}  | {last}")
    if bad:
        print("存在失败项——先看各守卫自身的 FAIL 详情，再对齐最近语义变更。")

    if args.json is not None:
        payload = {
            "yml": str(args.yml),
            "total": len(results),
            "pass": n_pass,
            "fail": len(bad),
            "wall_s": round(wall, 1),
            "results": [{"name": n, "rc": rc, "elapsed_s": round(el, 1),
                         "tail": last}
                        for n, rc, el, last in results],
        }
        out = args.json
        if out.is_file():                      # 追加历史，幂等可重复跑
            try:
                hist = json.loads(out.read_text(encoding="utf-8"))
                if isinstance(hist, list):
                    hist.append(payload)
                else:
                    hist = [hist, payload]
            except (OSError, json.JSONDecodeError):
                hist = [payload]
        else:
            hist = [payload]
        out.write_text(json.dumps(hist, ensure_ascii=False, indent=1),
                       encoding="utf-8")
        print(f"JSON 结果已写入 {out}")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
