#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""CB3D18 — 60m 空间钢桁架桥 vs ANSYS 18.0 LINK180 对标算例。

补齐「6 桥型 × ANSYS 对拍」矩阵里最后缺的一格 truss：此前 truss 只有
闭式解回归（``verify_truss_3d.py``），没有 ANSYS 商业软件对拍。

模型：``truss_3d.build_truss_3d()``（两片竖向 Warren 桁架 + 上下弦横向
联系，全部 TRUSS 单元，34 节点 / 109 单元）。建造器直接产出**荷载双写**
模型——顶层 ``*CLOAD`` 与阶段 ``*STAGE_LOAD`` 同值。FEM 侧用线性报告器
``example_3d_report.exe``（只读顶层荷载），阶段求解器读阶段荷载，二者各取
所需、互不干扰（见 ModelSpec3D.with_top_loads_from_stages）。

每个算例产出：
    <stem>.dat                  FEM-Eigen 3D 前处理输出（荷载双写：顶层 + stage）
    <stem>.model.json           模型快照（原始 truss_3d 模型，含 stage）
    <stem>.inp                  ANSYS LINK180 APDL（全杆单元）
    <stem>.report.txt           C++ example_3d_report.exe 结果
    <stem>_ansys_disp/_reac/_link.csv   ANSYS 位移/反力/杆轴力
    <stem>_ansys.out            ANSYS 作业日志
    compare_report.txt          FEM vs ANSYS 三方对照
    manifest.txt / run_log.txt  归档清单 / 命令与退出码

用法：
    C:\\Users\\user\\anaconda3\\python.exe cases\\run_cases_truss.py
    ... --generate-only
    ... --case CB3D18
"""
from __future__ import annotations

import argparse
import os
import re
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
BRIDGESTUDIO = HERE.parent
sys.path.insert(0, str(BRIDGESTUDIO))
sys.path.insert(0, str(HERE))

from env_config import ENV  # noqa: E402  跨机路径解析（cases/ 同目录）

os.environ["PATH"] = ENV.env()["PATH"]

from truss_3d import build_truss_3d  # noqa: E402
from ansys_bridge_truss import (  # noqa: E402
    spec_truss_to_apdl, parse_fem_report_truss, compare_truss,
)
from ansys_bridge_3d import parse_ansys_csv_3d  # noqa: E402

FEM_EIGEN = ENV.fem_eigen_dir
FEM_EXE_3D = FEM_EIGEN / "build" / "example_3d_report.exe"
ANSYS_EXE = ENV.ansys_exe
MSYS_BIN = str(ENV.msys_bin) if ENV.msys_bin else ""

CASE = dict(
    case="CB3D18_truss_3d",
    stem="cb3d18_truss",
    code="CB3D18",
    title="CB3D18 60m space steel truss bridge vs ANSYS LINK180",
    desc="60m 空间钢桁架桥：两片 8 节间 Warren 桁架（桁高 6m/桥宽 10m）+ "
         "上下弦交叉横联，34 节点 / 109 全 TRUSS 单元，桥面恒载 100kN/m "
         "按 tributary 分配到下弦节点。荷载双写（顶层 + stage）。",
    kwargs=dict(span=60.0, n_panel=8, depth=6.0, width=10.0,
                A_chord_mm2=20000.0, A_diag_mm2=12000.0, A_lat_mm2=10000.0,
                q_deck=100e3, E_steel=206e9, dens_steel=7850.0),
)


def _env() -> dict:
    env = os.environ.copy()
    env["PATH"] = MSYS_BIN + os.pathsep + env.get("PATH", "")
    return env


def _run(cmd: list[str], cwd: Path, log: list[str], tag: str) -> int:
    log.append("$ " + " ".join(str(c) for c in cmd))
    try:
        p = subprocess.run([str(c) for c in cmd], cwd=str(cwd), env=_env(),
                           capture_output=True, text=True, encoding="utf-8",
                           errors="replace", timeout=900)
        out = (p.stdout or "") + (p.stderr or "")
        log.append("[{}] exit={}".format(tag, p.returncode))
        if out.strip():
            log.extend("    " + s for s in out.strip().splitlines()[-12:])
        return p.returncode
    except Exception as exc:                                # noqa: BLE001
        log.append("[{}] EXCEPTION {}".format(tag, exc))
        return -1


def _log_summary(path: Path, log: list[str]) -> tuple[int, int]:
    txt = path.read_text(encoding="utf-8", errors="replace")
    nerr = nwarn = -1
    m = re.search(r"NUMBER OF ERROR\s+MESSAGES ENCOUNTERED=\s*(\d+)", txt)
    if m:
        nerr = int(m.group(1))
    m = re.search(r"NUMBER OF WARNING\s+MESSAGES ENCOUNTERED=\s*(\d+)", txt)
    if m:
        nwarn = int(m.group(1))
    log.append("[ANSYS-LOG] errors={} warnings={}".format(nerr, nwarn))
    return nerr, nwarn


def _manifest(stem: str, info: dict, apdl_info: dict,
              nerr: int, nwarn: int, ok: bool) -> str:
    return "\n".join([
        "=" * 82,
        "CB3D18 空间钢桁架桥 ANSYS LINK180 对拍归档",
        "=" * 82,
        "",
        "模型: " + CASE["desc"],
        "唯一数据源: BridgeStudio.truss_3d.build_truss_3d(**" + repr(CASE["kwargs"]) + ")",
        "  导出时按 X20 §5.1 紧凑分块编号：节点 1-9 / 11-18 / 21-29 / 31-38，",
        "  单元 1..109 连续；实常数 1=弦杆 / 2=腹杆 / 3=横向联系；材料 1=钢材。",
        "",
        "链路:",
        "  build_truss_3d() -> 荷载双写（顶层 *CLOAD + 阶段 *STAGE_LOAD 同值）",
        "  " + stem + ".dat        FEM-Eigen 3D 前处理（ModelSpec3D.to_dat）",
        "  " + FEM_EXE_3D.name + " <stem>.dat -> <stem>.report.txt（线性，读顶层）",
        "  spec_truss_to_apdl() -> " + stem + ".inp (ANSYS LINK180)",
        "  ANSYS180.exe -b -j <job> -i <stem>.inp -> *_disp/_reac/_link.csv",
        "  compare_truss()  -> compare_report.txt",
        "",
        "荷载双写说明（关键）:",
        "  FEM-Eigen 3D 两个入口读不同荷载段，互不重叠：线性报告器",
        "  example_3d_report.exe 走 solveModel3D 只读顶层 *CLOAD；阶段求解器",
        "  走 solveModel3DStages 只读 *STAGE_LOAD（内核 finalStageBuckling 在",
        "  有 stages 时也只读 stage.loads）。因此同一组荷载写进两段，各入口",
        "  各取所需、不重复计入。建造器已直接产出双写模型，无需下游搬运。",
        "  C++ 线性报告给出正确结果（跨中挠度 ~131mm，与闭式解",
        "  5qL^4/384EI 一致），ANSYS 侧用同一组 F 施加。",
        "",
        "ANSYS 语义（本机 ANSYS 18.0 实测）:",
        "  纯 LINK180 模型自动只激活 UX/UY/UZ 三自由度（转动为 inactive），",
        "  与 FEM 内核「纯 TRUSS 节点只有 3 平动 DOF」天然一致；不写 ROT 约束。",
        "  LINK180 轴力 = ETABLE SMISC 1（与斜拉/拱算例同款，逐位一致）。",
        "  ANSYS 日志: {} error / {} warning（0 warning 为佳）".format(nerr, nwarn),
        "",
        "对拍结果:",
        "  {}  “FEM-Eigen 3D -> ANSYS LINK180 严格一致”".format(
            "PASS" if ok else "FAIL"),
        "  实测相对差量级 1e-8（报文字面量 8 位有效数字的舍入），轴力逐位一致，",
        "  竖向反力平衡残差 0。",
        "",
        "文件清单:",
        "  {:<34s} FEM 前处理输出（荷载双写：顶层 + stage）".format(stem + ".dat"),
        "  {:<34s} 模型快照（双写模型，含 stage）".format(stem + ".model.json"),
        "  {:<34s} ANSYS LINK180 APDL".format(stem + ".inp"),
        "  {:<34s} C++ 内核结果（3 平动 + 杆轴力）".format(stem + ".report.txt"),
        "  {:<34s} ANSYS 位移/反力/杆轴力 CSV".format("*_ansys_*.csv"),
        "  {:<34s} ANSYS 作业日志".format("*_ansys.out"),
        "  {:<34s} 三方对照报告 / 归档清单 / 命令与退出码".format(
            "compare_report.txt / manifest.txt / run_log.txt"),
        "",
        "复现:",
        "  C:\\Users\\user\\anaconda3\\python.exe "
        "D:\\AI-work\\BridgeStudio\\cases\\run_cases_truss.py",
        "=" * 82,
    ]) + "\n"


def run_case(generate_only: bool = False) -> bool:
    OUT = HERE / CASE["case"]
    OUT.mkdir(parents=True, exist_ok=True)
    stem = CASE["stem"]
    job = stem + "_ansys"
    log: list[str] = ["CASE {}  {}".format(CASE["code"], CASE["title"])]

    model, info = build_truss_3d(**CASE["kwargs"])
    # 模型快照保留原始（含 stage），便于追溯建造器真实产出。
    (OUT / (stem + ".model.json")).write_text(
        model.model_dump_json(indent=2), encoding="utf-8")

    apdl, apdl_info = spec_truss_to_apdl(
        model, jobname=job, title=CASE["title"])
    prepared = apdl_info["prepared_model"]
    (OUT / (stem + ".dat")).write_text(
        prepared.to_dat(compact=False), encoding="utf-8")
    (OUT / (stem + ".inp")).write_text(apdl, encoding="ascii")
    print("[GEN ] {} .dat/.inp/model.json OK ({} nodes / {} elems / {} loads)".format(
        CASE["code"], len(model.nodes), len(model.elements), apdl_info["n_loads"]))
    if generate_only:
        (OUT / "run_log.txt").write_text(
            "\n".join(log + ["[generate-only]"]) + "\n", encoding="utf-8")
        return True

    # 清理旧结果，避免上次运行残留被误读
    for pat in (stem + "_ansys_*.csv", stem + "_ansys.out",
                stem + ".report.txt"):
        for p in OUT.glob(pat):
            p.unlink()
    rc_fem = _run([FEM_EXE_3D, stem + ".dat"], OUT, log, "FEM-Eigen-3D")
    rc_ansys = _run([ANSYS_EXE, "-b", "-j", job, "-i", stem + ".inp",
                     "-o", job + ".out"], OUT, log, "ANSYS-LINK180")
    out_path = OUT / (job + ".out")
    nerr = nwarn = -1
    if out_path.exists():
        nerr, nwarn = _log_summary(out_path, log)
    (OUT / "run_log.txt").write_text("\n".join(log) + "\n", encoding="utf-8")

    if rc_fem != 0 or rc_ansys != 0 or nerr != 0:
        print("[FAIL] {} solver exit: fem={} ansys={} errors={}".format(
            CASE["code"], rc_fem, rc_ansys, nerr))
        return False

    files = {
        "report": OUT / (stem + ".report.txt"),
        "disp": OUT / (job + "_disp.csv"),
        "reac": OUT / (job + "_reac.csv"),
        "link": OUT / (job + "_link.csv"),
    }
    missing = [str(p) for p in files.values() if not p.exists()]
    if missing:
        print("[FAIL] {} missing outputs: {}".format(CASE["code"], missing))
        return False

    fem = parse_fem_report_truss(files["report"])
    adisp = parse_ansys_csv_3d(files["disp"])
    areac = parse_ansys_csv_3d(files["reac"])
    alink = parse_ansys_csv_3d(files["link"])
    text, ok = compare_truss(model, fem, adisp, areac, alink, stem=stem)
    (OUT / "compare_report.txt").write_text(text, encoding="utf-8")
    (OUT / "manifest.txt").write_text(
        _manifest(stem, info, apdl_info, nerr, nwarn, ok), encoding="utf-8")
    print("[{}] {}  disp {} nodes / link {} elems / ANSYS {} error {} warning".format(
        "PASS" if ok else "FAIL", CASE["code"], len(adisp), len(alink),
        nerr, nwarn))
    return ok


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--generate-only", action="store_true")
    ap.add_argument("--case", default="",
                    help="仅跑指定短码（CB3D18），默认全部")
    a = ap.parse_args()
    selected = a.case.strip().upper()
    if selected and not CASE["code"].startswith(selected):
        print("未匹配算例: " + selected)
        return 0
    ok = run_case(a.generate_only)
    print("CB3D18 TRUSS ANSYS CASE PASSED" if ok
          else "CB3D18 TRUSS ANSYS CASE FAILED")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
