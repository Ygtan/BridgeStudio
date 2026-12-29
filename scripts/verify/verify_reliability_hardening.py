"""阶段 0 可信发布守卫：失败不留旧结果、并发隔离、轴力组合与凭据安全。

这些断言使用故障注入和最小闭式输入，不需要商业求解器或许可证。
"""

from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
if str(_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_ROOT))
del _sys, _Path, _ROOT
import json
import os
import subprocess
import tempfile
from pathlib import Path
from types import SimpleNamespace

from console_utf8 import setup_console
setup_console()

import fem_eigen_export as F
import combination as C
from bridgestudio.interop import midas_api_client as M
from bridgestudio.report import report_docx as D
from artifact_lineage import verify_run_manifest
from result_3d import Check
from result_3d import _combo_stress
import section_strength as S

PASS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    PASS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


VALID_RESULT = """# FEM 计算结果
节点位移 (m, rad)
1 0 0 0
2 0 -0.001 0
单元内力 (N, N*m)
1 BEAM 0 0 1000 1000 1000 1000
支座反力 (N)
1 2 1000
"""


def runner_tests() -> None:
    print("\n[1] 求解作业：退出码、产物模式与并发隔离")
    with tempfile.TemporaryDirectory(prefix="bs_runner_guard_") as td:
        root = Path(td)
        dat = root / "case.dat"
        dat.write_text("*END\n", encoding="utf-8")
        exe = root / "fake_solver.exe"
        exe.write_bytes(b"fake")
        base = root / "jobs"
        old_run = F.subprocess.run

        def fake_fail(cmd, **kw):
            # 模拟真实缺陷：进程在崩溃前写出一个看似同名的残缺文件。
            (Path(kw["cwd"]) / "case.result").write_text("stale", encoding="utf-8")
            return SimpleNamespace(returncode=7, stdout="failed", stderr="boom")

        try:
            F.subprocess.run = fake_fail
            r1 = F.run_fem_eigen(dat, workdir=base, exe_result=str(exe), make_svg=False)
            check("非零退出不采纳结果", r1["ok"] is False and r1["result"] is None)
            check("非零退出有机器可读状态", r1["solve_status"] == "solver_failed", r1["solve_status"])

            def fake_success(cmd, **kw):
                (Path(kw["cwd"]) / "case.result").write_text(VALID_RESULT, encoding="utf-8")
                return SimpleNamespace(returncode=0, stdout="ok", stderr="")

            F.subprocess.run = fake_success
            r2 = F.run_fem_eigen(dat, workdir=base, exe_result=str(exe), make_svg=False)
            r3 = F.run_fem_eigen(dat, workdir=base, exe_result=str(exe), make_svg=False)
            check("退出码 0 且结果模式有效才成功", r2["ok"] is True and r2["status"] == "success")
            check("连续两次作业目录互不复用", r2["workdir"] != r3["workdir"], str(r2["workdir"].name))
            check("两次结果同时存在", r2["result"].is_file() and r3["result"].is_file())
            manifest = json.loads(r2["manifest"].read_text(encoding="utf-8"))
            check("运行清单记录输入/求解器/结果哈希",
                  manifest["schema_version"] == 1
                  and len(manifest["input"]["sha256"]) == 64
                  and len(manifest["solver"]["sha256"]) == 64
                  and len(manifest["result"]["sha256"]) == 64)
            verified, errors, _ = verify_run_manifest(r2["manifest"])
            check("单梁运行清单可被统一校验器回验", verified and not errors, str(errors[:1]))

            def fake_bad(cmd, **kw):
                (Path(kw["cwd"]) / "case.result").write_text("not a result\n", encoding="utf-8")
                return SimpleNamespace(returncode=0, stdout="claimed ok", stderr="")

            F.subprocess.run = fake_bad
            r4 = F.run_fem_eigen(dat, workdir=base, exe_result=str(exe), make_svg=False)
            check("退出码 0 但产物缺节点/单元仍失败",
                  r4["ok"] is False and r4["solve_status"] == "invalid_output")
        finally:
            F.subprocess.run = old_run


def combination_tests() -> None:
    print("\n[2] 组合：活载轴力不得漏项，分别极值必须标成包络上界")
    res = SimpleNamespace(
        final_beam={(1, "i"): {"N": 100.0, "My": 2.0, "Vz": 3.0}},
        live_beam={(1, "i"): {
            "NMin": -50.0, "NMax": 80.0,
            "MyMin": -1.0, "MyMax": 4.0,
            "VzMin": -1.0, "VzMax": 2.0,
        }},
        live={},
    )
    ult = C.beam_combinations(res)[0]
    row = ult.rows[(1, "i")]
    check("基本组合 NMin = 1.2×100 + 1.4×(-50)", row["NMin"] == 50.0, str(row["NMin"]))
    check("基本组合 NMax = 1.2×100 + 1.4×80", row["NMax"] == 232.0, str(row["NMax"]))
    check("has_axial_live 为真", ult.has_axial_live is True)
    check("worst(N) 取绝对值最大的 232", ult.worst("N")[1] == 232.0)
    table = C.beam_table(ult)
    check("表注声明非同一车辆位置与保守上界",
          "不保证来自同一车辆位置" in table["note"] and "保守" in table["note"])
    info = Check("未提供验算参数", True,
                 "本次没做，这不代表通过", level="info")
    check("info 说明不是通过结论", info.status == "info" and info.label == "说明")
    check("序列化保留明确 status", info.to_dict().get("status") == "info")
    sec = S.SectionForCheck(A=1.0, WT=0.2, WB=0.2, AW=0.1,
                            grade="Q345", kind="steel", t_plate=20.0)
    stress = _combo_stress(sec, row)
    expected = S.check(sec, row["NMax"], row["MyMax"], row["VzMax"])
    check("应力枚举使用轴力组合两侧而不只读旧 N 键",
          stress.util > 0 and stress.util == expected.util)


def security_tests() -> None:
    print("\n[3] TLS 与 Word 路径安全")
    with tempfile.TemporaryDirectory(prefix="bs_security_guard_") as td:
        cfg = Path(td) / "cfg.json"
        cfg.write_text(json.dumps({"base_url": "https://example.invalid",
                                   "mapi_key": "temporary-test-key"}), encoding="utf-8")
        api = M.MidasAPI(cfg_path=cfg)
        check("Midas 会话默认验证 TLS 证书", api.session.verify is True, str(api.session.verify))
        old_env = {k: os.environ.get(k) for k in
                   ("BRIDGESTUDIO_MIDAS_BASE_URL", "BRIDGESTUDIO_MIDAS_API_KEY")}
        try:
            os.environ["BRIDGESTUDIO_MIDAS_BASE_URL"] = "https://example.invalid"
            os.environ["BRIDGESTUDIO_MIDAS_API_KEY"] = "temporary-test-key"
            env_api = M.MidasAPI()
            check("Midas 凭据可由环境变量注入，无需明文配置文件",
                  env_api.key == "temporary-test-key")
        finally:
            for k, v in old_env.items():
                if v is None:
                    os.environ.pop(k, None)
                else:
                    os.environ[k] = v
        src = Path(M.__file__).read_text(encoding="utf-8")
        check("客户端源码不再关闭证书验证",
              "verify = False" not in src and "disable_warnings" not in src)

        dsrc = Path(D.__file__).read_text(encoding="utf-8")
        check("Word 路径不拼入 PowerShell 源码",
              "Documents.Open('{p.as_posix()}'" not in dsrc
              and "BRIDGESTUDIO_WORD_OUTPUT" in dsrc)
        if os.name == "nt":
            old_run = subprocess.run
            seen: dict = {}

            def fake_run(cmd, **kw):
                seen["cmd"] = cmd
                seen["env"] = kw.get("env") or {}
                return SimpleNamespace(returncode=0)

            tricky = Path(td) / "O'Brien' ; $(tampered).docx"
            try:
                subprocess.run = fake_run
                ok = D.update_fields_with_word(tricky)
            finally:
                subprocess.run = old_run
            script = seen.get("cmd", ["", "", "", "", ""])[-1]
            check("含引号的 Word 路径不进入命令文本",
                  ok and "O'Brien" not in script and "$(" not in script)
            check("路径通过独立环境变量传递",
                  seen.get("env", {}).get("BRIDGESTUDIO_WORD_OUTPUT") == str(tricky.resolve()))

    req = (Path(__file__).resolve().parents[2] / "requirements.txt").read_text(encoding="utf-8").lower()
    check("交付依赖包含 requests / python-docx / pypdf",
          all(x in req for x in ("requests", "python-docx", "pypdf")))


def main() -> int:
    runner_tests()
    combination_tests()
    security_tests()
    bad = [name for name, ok, _ in PASS if not ok]
    print(f"\n{len(PASS) - len(bad)}/{len(PASS)} 通过")
    if bad:
        print("失败项：" + "、".join(bad))
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
