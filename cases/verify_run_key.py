#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""A-1 结果运行键守卫：指纹必须锚定输入 + 求解器二进制 + 分析选项/后端 + 模式版本。

原 ``SolveResult.fingerprint`` 仅取 ``sha1(.dat)[:12]``，同一份 .dat 在不同
内核构建、不同求解后端（含回退）或不同分析选项下会得到同一指纹，可能把
不同计算结果当作同一结果复用。本守卫钉死：

  1. 12 位十六进制兼容口径不变，但来源是 ``sha256(run_key)[:12]``；
  2. 求解器 exe 哈希、后端/回退、分析选项、dat 文本、模式版本任一变化都会
     改变运行键；非语义字段（标题/耗时/stdout/diagnostics）不影响运行键；
  3. ``is_stale`` 仍只跟踪 .dat 文本，不把后端变化误报成模型过期；
  4. 序列化出口带完整 ``run_key_sha256`` / ``run_key`` / ``dat_fingerprint``；
  5. 有 Windows 内核时，真跑一次求解确认 ``solver_exe_sha256`` 来自实际 exe。
"""

from __future__ import annotations

import hashlib
import json
import re
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import artifact_lineage as AL  # noqa: E402
from result_3d import SolveResult  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


DAT = "*NODE\n1,0,0,0\n2,1,0,0\n*ELEMENT\n1,1,1,2\n"
BASE_META = {"solver_exe_sha256": "a" * 64,
             "solver_backend": "SimplicialLDLT", "solver_fallback": False,
             "solver_residual": 1e-12, "solver_solves": 1}


def make(**kw) -> SolveResult:
    dat_text = kw.pop("dat_text", DAT)
    meta = {**BASE_META, **kw.pop("meta", {})}
    return SolveResult(kind="grillage3d", solver="example_3d_grillage.exe",
                       dat_text=dat_text, meta=meta, **kw)


def offline_guards() -> None:
    print("\n[1] 运行键组成与确定性")
    r = make()
    check("指纹保持 12 位十六进制文件后缀口径",
          len(r.fingerprint) == 12
          and re.fullmatch(r"[0-9a-f]{12}", r.fingerprint) is not None,
          r.fingerprint)
    check("指纹 = 完整运行键 SHA-256 前 12 位",
          len(r.run_key_sha256) == 64
          and r.fingerprint == r.run_key_sha256[:12])
    check("相同输入两次构造运行键逐位一致",
          r.run_key_payload() == make().run_key_payload()
          and r.run_key_sha256 == make().run_key_sha256)
    check("dat 指纹仍是旧 sha1(.dat)[:12]（不混同运行键）",
          r.dat_fingerprint == hashlib.sha1(DAT.encode("utf-8")).hexdigest()[:12]
          and r.dat_fingerprint != r.fingerprint)

    payload = r.run_key_payload()
    check("运行键含模式版本 / dat SHA-256 / 求解器 exe 哈希 / 后端 / 分析选项",
          payload["schema"] == AL.RESULT_SCHEMA
          and payload["schema_version"] == AL.RESULT_SCHEMA_VERSION
          and payload["dat_sha256"] == hashlib.sha256(DAT.encode("utf-8")).hexdigest()
          and payload["solver_exe_sha256"] == "a" * 64
          and payload["backend"] == "SimplicialLDLT"
          and isinstance(payload["analysis_options"], dict))

    print("\n[2] 语义变化必换指纹，非语义变化不换")
    variants = {
        "内核 exe 二进制变化": make(meta={"solver_exe_sha256": "b" * 64}),
        "求解后端变化": make(meta={"solver_backend": "SparseLU"}),
        "后端回退状态变化": make(meta={"solver_fallback": True,
                                   "solver_fallback_reason": "LDLT 分解失败"}),
        "分析选项变化": make(meta={"solver_tension_only": "converged"}),
        "dat 文本变化": make(dat_text=DAT + "\n"),
        "converged 变化": make(converged=False),
        "模式版本变化": make(),
    }
    variants["模式版本变化"].run_key_payload = lambda: {
        **r.run_key_payload(), "schema_version": AL.RESULT_SCHEMA_VERSION + 1}
    for name, other in variants.items():
        check(f"{name} → 运行键改变", other.run_key_sha256 != r.run_key_sha256,
              f"{r.fingerprint} -> {other.fingerprint}")

    same = make(title="不同标题", stdout="不同日志",
                elapsed_ms=12345, diagnostics=["一条诊断"])
    check("标题/耗时/stdout/diagnostics 不影响运行键",
          same.run_key_sha256 == r.run_key_sha256)
    check("is_stale 只看 .dat 文本（exe 哈希变化不算模型过期）",
          not make(meta={"solver_exe_sha256": "b" * 64}).is_stale(DAT)
          and make().is_stale(DAT + "\n"))

    d = r.to_dict()
    check("序列化出口包含完整运行键与审计字段",
          d["run_key_sha256"] == r.run_key_sha256
          and d["fingerprint"] == r.fingerprint
          and d["dat_fingerprint"] == r.dat_fingerprint
          and d["run_key"] == r.run_key_payload()
          and isinstance(d["backend_diagnostics"], dict))
    check("序列化结果可 JSON 化", bool(json.dumps(d, ensure_ascii=False, default=str)))


def live_guards() -> None:
    print("\n[3] 实机：真跑一次 3D 求解锚定 exe 哈希")
    try:
        from model_spec_3d import (Boundary3D, ElemTypeDef3D, Element3D,
                                   Material3D, ModelSpec3D, Node3D, RealConst3D,
                                   Stage3D)
        from solver_3d import solve
    except Exception as exc:  # noqa: BLE001
        print(f"  SKIP  实机求解：依赖不可用 {type(exc).__name__}")
        return
    n = 4
    model = ModelSpec3D(
        title="run_key_probe",
        nodes=[Node3D(id=i + 1, x=1.25 * i, y=0.0, z=0.0) for i in range(n + 1)],
        materials=[Material3D(id=1, E=2.06e11, dens=2500.0)],
        reals=[RealConst3D(id=1, A=0.18, IY=0.4, IZ=0.6, J=0.3, G=7.9e10)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=i + 1, etype=1, n1=i + 1, n2=i + 2)
                  for i in range(n)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
        stages=[Stage3D(id=1, activate=list(range(1, n + 1)),
                        loads=[])],
    )
    try:
        with tempfile.TemporaryDirectory(prefix="bs_run_key_") as td:
            res = solve(model, out_dir=Path(td))
    except Exception as exc:  # noqa: BLE001
        print(f"  SKIP  实机求解：内核不可用 {type(exc).__name__}")
        return
    exe = res.meta.get("solver_exe_path", "")
    want = hashlib.sha256(Path(exe).read_bytes()).hexdigest() if exe and Path(exe).is_file() else ""
    check("真跑结果写入实际 exe 的 SHA-256",
          bool(want) and res.meta.get("solver_exe_sha256") == want,
          f"{res.solver} sha256={want[:12]}")
    check("真跑结果运行键与 payload 一致",
          res.run_key_sha256 == hashlib.sha256(json.dumps(
              res.run_key_payload(), sort_keys=True, ensure_ascii=False,
              allow_nan=False, default=str).encode("utf-8")).hexdigest())


def main() -> int:
    offline_guards()
    live_guards()
    n_pass = sum(ok for _, ok, _ in CHECKS)
    print(f"\n汇总: {n_pass}/{len(CHECKS)} PASS")
    return 0 if n_pass == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
