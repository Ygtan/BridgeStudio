#!/usr/bin/env python3
"""guard_sweep 守卫：钉死「守卫全景扫描工具」的解析与执行引擎契约。

背景（2027-01-01 教训）：CI 无内核环境下部分守卫整段 SKIP，真内核语义漂移
被长期掩盖；guard_sweep.py 把 guards.yml 全部 ``run`` 命令本地实跑作为周期性
全景核查。本守卫验证其解析/执行/汇总语义，避免工具自身失效后全景失真。
**不递归执行真 guards.yml 全量**（那是 guard_sweep 的职责，且会超时），
只解析真 YAML + 用临时 YAML 测引擎。

钉死：
  1. 解析真 guards.yml：全部命令以 ``python`` 开头、含 ``cases/``、步骤名
     非空；带参数命令（run_all.py check --strict-hash --require-fresh-source、
     source_fingerprint.py --compare）完整保留参数——ad-hoc 扫描丢参数曾
     造成 3 项误报；
  2. name 缺失时用脚本名兜底；line_no 定位准确；
  3. 执行引擎：PASS / FAIL / TIMEOUT（rc=124）/ --filter / --json 追加 /
     退出码语义（全 PASS→0，有 FAIL→1）；
  4. shlex 解析带引号参数不碎裂。
"""

from __future__ import annotations

import json
import shlex
import subprocess
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from guard_sweep import parse_guard_commands, run_one  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(("PASS  " if ok else "FAIL  ") + name + (f"  [{detail}]" if detail else ""))


def main() -> int:
    yml = ROOT / ".github" / "workflows" / "guards.yml"

    # ---- [1] 解析真 guards.yml ----
    print("\n[1] 解析真 guards.yml")
    cmds = parse_guard_commands(yml)
    check("命令数 ≥ 150（cases + scripts/verify 全景不缺项）",
          len(cmds) >= 150, str(len(cmds)))
    check("全部命令以 python 开头且为守卫脚本",
          all(c.cmdline.startswith("python ")
              and ("cases/" in c.cmdline or "scripts/" in c.cmdline
                   or "-m ruff" in c.cmdline) for c in cmds))
    check("步骤名非空（可定位）", all(c.name for c in cmds))
    check("line_no 单调递增", all(a.line_no < b.line_no
                                  for a, b in zip(cmds, cmds[1:])))
    with_args = [c for c in cmds if len(shlex.split(c.cmdline)) > 2]
    check("带参数命令完整保留（--strict-hash / --compare 等）",
          any("run_all.py check --strict-hash --require-fresh-source" in c.cmdline
              for c in cmds)
          and any("source_fingerprint.py --compare" in c.cmdline for c in cmds)
          and len(with_args) >= 3,
          f"带参数 {len(with_args)} 条")

    # ---- [2] 临时 YAML：name 提取 / 兜底 / shlex ----
    print("\n[2] 临时 YAML 解析锚点")
    with tempfile.TemporaryDirectory(prefix="bs_sweep_") as td:
        y = Path(td) / "w.yml"
        y.write_text(
            "jobs:\n"
            "  check:\n"
            "    steps:\n"
            "      - name: 甲 守卫\n"
            "        run: python cases/foo.py --flag \"a b\" --num 3\n"
            "      - run: python cases/bar.py\n"
            "      - name: 非 python 步骤\n"
            "        run: echo hello\n", encoding="utf-8")
        got = parse_guard_commands(y)
        check("name/兜底/shlex 三锚点",
              len(got) == 2
              and got[0].name == "甲 守卫"
              and got[0].cmdline == 'python cases/foo.py --flag "a b" --num 3'
              and shlex.split(got[0].cmdline)[2] == "--flag"
              and got[1].name == "cases/bar.py",
              str([g.cmdline for g in got]))

        # ---- [3] 执行引擎：PASS/FAIL/TIMEOUT ----
        print("\n[3] 执行引擎（PASS / FAIL / TIMEOUT）")
        y2 = Path(td) / "w2.yml"
        y2.write_text(
            "steps:\n"
            "  - name: ok 步\n"
            "    run: python -c \"print('fine')\"\n"
            "  - name: 坏 步\n"
            "    run: python -c \"raise SystemExit(3)\"\n"
            "  - name: 慢 步\n"
            "    run: python -c \"import time; time.sleep(8)\"\n",
            encoding="utf-8")
        c_ok, c_bad, c_slow = parse_guard_commands(y2)
        n1, rc1, _e, _t = run_one(c_ok, 30)
        check("PASS rc=0", rc1 == 0 and n1 == "ok 步")
        n2, rc2, _e, tail2 = run_one(c_bad, 30)
        check("FAIL rc=3 且 tail 可定位", rc2 == 3 and n2 == "坏 步")
        n3, rc3, _e, tail3 = run_one(c_slow, 1.0)
        check("TIMEOUT rc=124", rc3 == 124 and "TIMEOUT" in tail3)

        # ---- [4] main() 汇总 / filter / json / 退出码 ----
        print("\n[4] main 汇总与退出码")
        out_json = Path(td) / "r.json"
        r1 = subprocess.run(
            [sys.executable, str(ROOT / "cases" / "guard_sweep.py"),
             "--yml", str(y2), "--timeout", "5", "--json", str(out_json)],
            capture_output=True, text=True, cwd=ROOT, timeout=120)
        check("存在 FAIL 时退出码 1", r1.returncode == 1)
        check("汇总行 1/3 PASS",
              "守卫全景：1/3 PASS" in r1.stdout, r1.stdout.strip().splitlines()[-2][:40])
        d = json.loads(out_json.read_text(encoding="utf-8"))
        check("JSON 结果结构完整且含 TIMEOUT",
              isinstance(d, list) and len(d) == 1 and d[0]["total"] == 3
              and d[0]["pass"] == 1 and d[0]["fail"] == 2
              and any(x["rc"] == 124 for x in d[0]["results"]))
        r2 = subprocess.run(
            [sys.executable, str(ROOT / "cases" / "guard_sweep.py"),
             "--yml", str(y2), "--timeout", "20", "--filter", "print"],
            capture_output=True, text=True, cwd=ROOT, timeout=120)
        check("--filter 只跑匹配项且全 PASS 退出码 0",
              r2.returncode == 0 and "1/1 PASS" in r2.stdout)
        r3 = subprocess.run(
            [sys.executable, str(ROOT / "cases" / "guard_sweep.py"),
             "--yml", str(y2), "--timeout", "5", "--json", str(out_json)],
            capture_output=True, text=True, cwd=ROOT, timeout=120)
        d2 = json.loads(out_json.read_text(encoding="utf-8"))
        check("--json 追加历史（幂等可重复跑）",
              r3.returncode == 1 and len(d2) == 2)
        r4 = subprocess.run(
            [sys.executable, str(ROOT / "cases" / "guard_sweep.py"),
             "--yml", str(y2), "--list"],
            capture_output=True, text=True, cwd=ROOT, timeout=60)
        check("--list 只列出不执行（退出码 0、无 PASS 字样）",
              r4.returncode == 0 and "PASS" not in r4.stdout
              and r4.stdout.count("python") >= 3)

    n_pass = sum(ok for _n, ok, _d in CHECKS)
    print("=" * 72)
    print(f"结果：{n_pass}/{len(CHECKS)} 通过；{len(CHECKS) - n_pass} 项失败")
    return 0 if n_pass == len(CHECKS) else 1


if __name__ == "__main__":
    sys.exit(main())
