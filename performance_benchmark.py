#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""performance_benchmark.py —— FEM-Eigen 3D 求解性能基准（opt-in，不改内核）。

口径
----
本模块只测 **BridgeStudio → FEM-Eigen 现有 exe** 的绝对规模—耗时—内存关系，
不比较 Midas，也不声称达到某商业软件性能。分两层：

1. ``scale_scan()``：纯 Python build + ``to_dat()`` 规模扫描，CI 必跑，
   只记录节点/单元/自由度/dat 字节与构建耗时，不调用求解器。
2. ``run_benchmark()``：显式 ``--run`` 才调用现有
   ``example_3d_grillage.exe``，记录墙钟、子进程峰值 RSS（psutil 可用时）、
   Python tracemalloc 峰值、线程/硬件/内核 exe SHA256。输出独立 ``out/``
   子目录，不改任何既有算例、黄金哈希或 FEM-Eigen 源码。

内存边界：psutil 未安装时 ``peak_rss_mb`` 记为 ``null``，绝不拿 0 冒充
“没占内存”；tracemalloc 只反映 Python 侧，不覆盖子进程。
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import platform
import subprocess
import sys
import time
import tracemalloc
from pathlib import Path
from typing import Any

import fem_eigen_3d
from grillage_3d import build_box_grillage_3d

SCOPE_NOTE = (
    "本基准只记录 FEM-Eigen 3D 线性梁格入口的绝对规模、墙钟与内存；"
    "不调用 Midas，不与 Midas 比性能，不构成数值正确性或规范合格判定。")

# 三档规模旋钮来自既有建造器，保持 3 跨连续箱梁、只改 n_lines/panel。
TIERS: dict[str, dict[str, Any]] = {
    "small": {"panel": 5.0, "n_lines": 3},
    "medium": {"panel": 2.5, "n_lines": 5},
    "large": {"panel": 1.25, "n_lines": 7},
}
SCHEMA = "bridgestudio.perf.v1"
DEFAULT_OUT = Path("out") / "performance_benchmark"


def _dofs(model: Any) -> int:
    """与 solver_3d._dofs 同口径；BEAM7 为 7 自由度，其余 6。"""
    kinds = {t.id: t.kind for t in getattr(model, "etypes", [])}
    need = {e.n1 for e in getattr(model, "elements", [])
            if kinds.get(e.etype) == "BEAM7"}
    need.update(e.n2 for e in getattr(model, "elements", [])
                if kinds.get(e.etype) == "BEAM7")
    return sum(7 if n.id in need else 6 for n in getattr(model, "nodes", []))


def _sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def env_info() -> dict[str, Any]:
    """可复现口径：Python/系统/CPU/线程环境变量/内核 exe 指纹。"""
    exe = None
    exe_hash = None
    try:
        exe = fem_eigen_3d._find_exe()
        exe_hash = _sha256(exe)
    except (FileNotFoundError, OSError):
        pass
    return {
        "python": sys.version.split()[0],
        "platform": platform.platform(),
        "processor": platform.processor() or "unknown",
        "cpu_count": os.cpu_count(),
        "threads": {
            k: os.environ.get(k) for k in (
                "OMP_NUM_THREADS", "MKL_NUM_THREADS", "OPENBLAS_NUM_THREADS")
        },
        "fem_exe": str(exe) if exe else None,
        "fem_exe_sha256": exe_hash,
        "psutil": _psutil_version(),
    }


def _psutil():
    try:
        import psutil
    except ImportError:
        return None
    return psutil


def _psutil_version() -> str | None:
    p = _psutil()
    return getattr(p, "__version__", None) if p is not None else None


def _build(name: str, kw: dict[str, Any]) -> Any:
    return build_box_grillage_3d(title=f"perf_{name}", **kw)


def scale_scan(tiers: dict[str, dict[str, Any]] | None = None) -> list[dict[str, Any]]:
    """纯 Python 规模扫描：不调用求解器，CI 可直接运行。"""
    tiers = tiers or TIERS
    rows: list[dict[str, Any]] = []
    for name, kw in tiers.items():
        t0 = time.perf_counter()
        model = _build(name, kw)
        t_build = time.perf_counter() - t0
        t0 = time.perf_counter()
        dat = model.to_dat()
        t_dat = time.perf_counter() - t0
        rows.append({
            "tier": name,
            "params": dict(kw),
            "nodes": len(model.nodes),
            "elements": len(model.elements),
            "dofs": _dofs(model),
            "dat_bytes": len(dat.encode("utf-8")),
            "build_s": round(t_build, 6),
            "to_dat_s": round(t_dat, 6),
        })
    return rows


def _run_exe(exe: Path, dat: Path, out: Path, timeout: float) -> dict[str, Any]:
    """调现有 exe 并轮询 RSS；stdout/stderr 落日志，避免管道阻塞。"""
    ps = _psutil()
    log = out / "solver.log"
    peak_bytes = 0
    t0 = time.perf_counter()
    with log.open("w", encoding="utf-8", errors="replace") as lf:
        proc = subprocess.Popen(
            [str(exe), str(dat)], cwd=str(out),
            stdout=lf, stderr=subprocess.STDOUT)
        watcher = ps.Process(proc.pid) if ps is not None else None
        while proc.poll() is None:
            if watcher is not None:
                try:
                    rss = watcher.memory_info().rss
                    peak_bytes = max(peak_bytes, int(rss))
                except Exception:
                    # 进程已退出/权限不足：保留此前峰值，不写 0 冒充。
                    pass
            time.sleep(0.01)
        rc = proc.wait(timeout=timeout)
    wall = time.perf_counter() - t0
    if rc != 0:
        raise RuntimeError(f"FEM-Eigen 3D 基准求解失败 (code={rc})，见 {log}")
    return {
        "solve_wall_s": round(wall, 6),
        "peak_rss_mb": round(peak_bytes / (1024 * 1024), 3) if peak_bytes else None,
        "returncode": rc,
        "log": str(log),
    }


def _one_tier(name: str, kw: dict[str, Any], root: Path, timeout: float) -> dict[str, Any]:
    out = (root / name).resolve()
    out.mkdir(parents=True, exist_ok=True)
    tracemalloc.start()
    try:
        model = _build(name, kw)
        dat_text = model.to_dat()
        dat = out / f"perf_{name}.dat"
        dat.write_text(dat_text, encoding="utf-8")
        exe = fem_eigen_3d._find_exe()
        run = _run_exe(exe, dat, out, timeout)
        summary = dat.with_name(dat.stem + "_summary.txt")
        if not summary.is_file():
            raise RuntimeError(f"求解器未产出 summary: {summary}")
        fem_eigen_3d.parse_summary(summary)
        _, py_peak = tracemalloc.get_traced_memory()
    finally:
        tracemalloc.stop()
    return {
        "tier": name,
        "params": dict(kw),
        "nodes": len(model.nodes),
        "elements": len(model.elements),
        "dofs": _dofs(model),
        "dat_bytes": len(dat_text.encode("utf-8")),
        "solve_wall_s": run["solve_wall_s"],
        "peak_rss_mb": run["peak_rss_mb"],
        "python_tracemalloc_mb": round(py_peak / (1024 * 1024), 3),
        "returncode": run["returncode"],
        "dat": str(dat),
        "summary": str(summary),
    }


def markdown_report(data: dict[str, Any]) -> str:
    lines = [
        "# FEM-Eigen 3D 求解性能基准",
        "",
        SCOPE_NOTE,
        "",
        f"- Schema：`{data['schema']}`",
        f"- 生成时间：{data['generated_at']}",
        f"- Python / 平台：{data['env']['python']} / {data['env']['platform']}",
        f"- CPU：{data['env']['processor']}（{data['env']['cpu_count']} 逻辑核）",
        f"- 内核 exe：{data['env']['fem_exe'] or '未找到'}",
        f"- exe SHA256：`{data['env']['fem_exe_sha256'] or '—'}`",
        f"- 线程环境变量：{json.dumps(data['env']['threads'], ensure_ascii=False)}",
        "",
        "| 档位 | 节点 | 单元 | 自由度 | dat (KB) | 求解墙钟 (s) | 峰值 RSS (MB) | Python 峰值 (MB) |",
        "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for r in data["tiers"]:
        rss = f"{r['peak_rss_mb']:.1f}" if r.get("peak_rss_mb") is not None else "—"
        lines.append(
            f"| {r['tier']} | {r['nodes']} | {r['elements']} | {r['dofs']} | "
            f"{r['dat_bytes'] / 1024:.1f} | {r['solve_wall_s']:.3f} | {rss} | "
            f"{r['python_tracemalloc_mb']:.2f} |")
    lines.extend([
        "",
        "边界：`peak_rss_mb` 仅在 psutil 可用时为子进程采样峰值；缺失写“—”，不写 0。",
        "墙钟含 exe 进程启动、模型读入、求解与 summary 落盘，不含模型构建。",
        "本表不含 Midas 性能数据，不作为数值正确性或规范合格判定。",
        "",
    ])
    return "\n".join(lines)


def run_benchmark(
    tiers: dict[str, dict[str, Any]] | None = None,
    out_dir: str | Path = DEFAULT_OUT,
    *,
    timeout: float = 600.0,
) -> dict[str, Any]:
    """显式 opt-in 真跑；只写独立 out 子目录。"""
    tiers = tiers or TIERS
    root = Path(out_dir).resolve()
    root.mkdir(parents=True, exist_ok=True)
    started = time.strftime("%Y-%m-%dT%H:%M:%S")
    rows = [_one_tier(name, kw, root, timeout) for name, kw in tiers.items()]
    data = {
        "schema": SCHEMA,
        "generated_at": started,
        "scope": SCOPE_NOTE,
        "env": env_info(),
        "tiers": rows,
    }
    (root / "benchmark.json").write_text(
        json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    (root / "benchmark.md").write_text(markdown_report(data), encoding="utf-8")
    return data


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="FEM-Eigen 3D 求解性能基准")
    ap.add_argument("--run", action="store_true",
                    help="显式真跑 exe；缺省只做纯 Python 规模扫描")
    ap.add_argument("--out", default=str(DEFAULT_OUT), help="真跑输出目录")
    ap.add_argument("--timeout", type=float, default=600.0, help="单档 exe 超时秒")
    args = ap.parse_args(argv)
    if not args.run:
        rows = scale_scan()
        print(json.dumps({"schema": SCHEMA, "scope": SCOPE_NOTE,
                          "tiers": rows}, ensure_ascii=False, indent=2))
        return 0
    data = run_benchmark(out_dir=args.out, timeout=args.timeout)
    print(f"PASS performance_benchmark: {len(data['tiers'])} 档真跑完成")
    print(f"  JSON: {Path(args.out).resolve() / 'benchmark.json'}")
    print(f"  MD:   {Path(args.out).resolve() / 'benchmark.md'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
