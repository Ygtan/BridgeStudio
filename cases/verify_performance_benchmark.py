#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""P1-6 FEM 内部性能基准守卫（CI 友好，不调用求解器）。

锁定：
1. 小/中/大三档规模单调递增，纯 Python 扫描确定性且不调用 exe；
2. 真跑是显式 ``--run`` opt-in，输出只写独立 out 子目录；
3. 内存缺失写 null/“—”，不拿 0 冒充测量值；
4. 不比较 Midas 性能、不改黄金哈希、不碰 FEM-Eigen 源码。

本机若已生成 ``out/performance_benchmark/benchmark.json``，额外校验其
schema 与三档规模单调性；文件不存在是 CI 正常情形，不判失败。
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))

import performance_benchmark as pb  # noqa: E402


def _counts(rows: list[dict]) -> list[tuple]:
    return [(r["tier"], r["nodes"], r["elements"], r["dofs"], r["dat_bytes"])
            for r in rows]


def main() -> int:
    checks: list[tuple[str, bool]] = []

    # 纯 Python 扫描：临时把 exe 探测换成必然失败函数，证明不碰求解器。
    orig_find = pb.fem_eigen_3d._find_exe

    def _forbid_exe():
        raise AssertionError("scale_scan 不应调用求解器")

    pb.fem_eigen_3d._find_exe = _forbid_exe  # type: ignore[assignment]
    try:
        rows = pb.scale_scan()
        rows2 = pb.scale_scan()
    finally:
        pb.fem_eigen_3d._find_exe = orig_find  # type: ignore[assignment]

    checks.append(("三档齐全", [r["tier"] for r in rows]
                   == ["small", "medium", "large"]))
    for key in ("nodes", "elements", "dofs", "dat_bytes"):
        vals = [r[key] for r in rows]
        checks.append((f"{key} 单调递增", vals[0] < vals[1] < vals[2]))
    checks.append(("规模扫描确定性", _counts(rows) == _counts(rows2)))
    checks.append(("schema 固定", pb.SCHEMA == "bridgestudio.perf.v1"))
    checks.append(("边界声明", "不调用 Midas" in pb.SCOPE_NOTE
                   and "不与 Midas 比性能" in pb.SCOPE_NOTE
                   and "不构成数值正确性" in pb.SCOPE_NOTE))

    src = (ROOT / "performance_benchmark.py").read_text(encoding="utf-8")
    checks.append(("真跑显式 opt-in", "--run" in src and "if not args.run" in src))
    checks.append(("输出独立目录", "out_dir: str | Path = DEFAULT_OUT" in src
                   and "root.mkdir(parents=True, exist_ok=True)" in src))
    checks.append(("不碰黄金哈希", "golden" not in src.lower()
                   and "freeze" not in src.lower()))
    checks.append(("内存不补零", "peak_bytes else None" in src
                   and "不写 0" in src))
    checks.append(("记录可复现口径", "exe SHA256" in src
                   and "OMP_NUM_THREADS" in src
                   and "cpu_count" in src))

    result = ROOT / "out" / "performance_benchmark" / "benchmark.json"
    if result.exists():
        data = json.loads(result.read_text(encoding="utf-8"))
        checks.append(("本地结果 schema", data.get("schema") == pb.SCHEMA))
        checks.append(("本地结果三档", len(data.get("tiers", [])) == 3))
        if len(data.get("tiers", [])) == 3:
            local = _counts(data["tiers"])
            checks.append(("本地结果与扫描同规模",
                           [x[1:] for x in local] == [x[1:] for x in _counts(rows)]))
        checks.append(("本地结果字段受控",
                       set(data) == {"schema", "generated_at", "scope", "env", "tiers"}))
        checks.append(("本地结果内核指纹",
                       bool((data.get("env") or {}).get("fem_exe_sha256"))))

    bad = [name for name, ok in checks if not ok]
    if bad:
        print("FAIL verify_performance_benchmark:", ", ".join(bad))
        return 1
    print(f"PASS verify_performance_benchmark: {len(checks)}/{len(checks)} "
          "三档规模、离线扫描、opt-in 真跑与不比 Midas 边界均通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
