#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""3B 守卫：协作体系成桥态自洽目标力迭代（零内核改动）独立验收。

锁住：
- `coop_completion_3d.py` 只写回 `*CABLE` 目标力、不就地改入参模型；
- 单索面 / 双索面真跑迭代都能到 `coop_ok=1`，四类残差同时命中；
- CB3D28 归档真跑 PASS、`[COOPERATIVE] coop_ok=1`、ANSYS 0 error；
- 默认零污染：CB3D25/CB3D27 归档仍 `coop_ok=0`、目标力逐位不变；
- 负例：max_iter=1 不收敛且显式 `converged=False`，不粉饰成功；
- 总量变化如实登记（双索面约 0.016%、单索面约 1.04%），不冒充严格守恒；
- 报告口径与文档一致：组合体系格不升格、FEM-Eigen 内核零改动。
"""
from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
if str(_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_ROOT))
del _sys, _Path, _ROOT
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "cases"))

from combo_3d import build_combo_3d  # noqa: E402
from run_cases_combo import CASE_SPECS, read_cooperative  # noqa: E402
from coop_completion_3d import (  # noqa: E402
    iterate_completion_targets, trace_text,
)
from fem_eigen_cable import cable_solver_available  # noqa: E402

_total = 0
_failed: list[str] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    global _total
    _total += 1
    if not ok:
        _failed.append(name)
        print("FAIL [{}] {}".format(name, detail))
    else:
        print("ok   [{}]".format(name))


def read(p: Path) -> str:
    if not p.is_file():
        return ""
    _text = p.read_text(encoding="utf-8", errors="replace")
    if _text.startswith('"""兼容 shim：'):
        # B3c：根目录 shim → bridgestudio/{interop,spec,solve}/ 实现文件
        _target = _text.split("实现已迁至 ", 1)[1].split("（", 1)[0].strip()
        _impl = ROOT / _target
        if _impl.is_file():
            return _impl.read_text(encoding="utf-8", errors="replace")
    return _text


def skip(name: str, why: str = "") -> None:
    print("SKIP [{}] {}".format(name, why))


# ---------------------------------------------------------------- 源码契约
print("\n[1] 模块源码契约（opt-in / 只改目标力 / 不就地改入参）")
src = read(ROOT / "coop_completion_3d.py")
check("只从 [CABLE] 段读成桥实际索力", '"[CABLE]"' in src and "float(q[2])" in src)
check("四类残差字段必须齐全",
      '"coop_ok"' in src and '"r_stay"' in src and '"r_tower"' in src
      and '"r_girder"' in src and '"r_main"' in src)
# 阶段 B1-A：收敛轨迹补充设计辅助量，不参与 coop_ok 判据。
check("B1-A 轨迹含目标力漂移 + 四类阈值余量",
      '"sum_drift_rel"' in src and '"margin_main"' in src
      and '"margin_stay"' in src and '"margin_girder"' in src
      and '"margin_tower"' in src)
check("收敛判据仍只用内核 coop_ok（余量是派生量）",
      'if int(coop["coop_ok"]) == 1:' in src)
check("深拷贝模型，不就地改入参", "copy.deepcopy(model)" in src)
check("收敛判据只用 coop_ok=1", 'int(coop["coop_ok"]) == 1' in src)
check("未收敛不静默（返回 converged=False + reason）",
      '"converged": False' in src and '"reason": reason' in src)
check("非协作体系显式拒绝", '"模型不是协作体系' in src)
check("重复索号显式拒绝", '"斜拉索单元编号重复' in src)
check("opt-in：build_combo_3d 未引用迭代模块",
      "iterate_completion_targets" not in read(ROOT / "combo_3d.py"))

# ---------------------------------------------------------------- 归档证据
print("\n[2] CB3D28 归档证据（真跑 + ANSYS 对拍）")
base = ROOT / "cases"
d28 = base / "CB3D28_combo_completion_state"
stem = "cb3d28_combo_state"
need_files = [
    stem + ".dat", stem + ".model.json", stem + "_cable.txt",
    stem + "_nl.inp", stem + "_nl_compare_report.txt",
    stem + "_nl_manifest.txt", stem + "_nl_run_log.txt",
    stem + "_completion_trace.txt",
]
check("八个归档文件齐全", all((d28 / f).is_file() for f in need_files),
      str([f for f in need_files if not (d28 / f).is_file()]))
cable28 = read(d28 / (stem + "_cable.txt"))
coop28 = read_cooperative(cable28)
check("coop_ok=1", int(coop28["coop_ok"]) == 1)
check("四类残差逐项命中",
      float(coop28["r_main"]) <= 1e-3 and float(coop28["r_stay"]) <= 1e-2
      and float(coop28["r_girder"]) <= 1e-3 and float(coop28["r_tower"]) <= 0.05,
      str({k: coop28[k] for k in ("r_main", "r_stay", "r_girder", "r_tower")}))
check("双索面 / 8 根斜拉索", int(coop28["susp_planes"]) == 2
      and int(coop28["stay_cables"]) == 8)
check("协作段 systme=COOP", "coop_system=COOP" in cable28)
cmp28 = read(d28 / (stem + "_nl_compare_report.txt"))
check("对拍总判定 PASS", "总判定: PASS" in cmp28)
check("ANSYS 0 error",
      "NUMBER OF ERROR   MESSAGES ENCOUNTERED=          0"
      in read(d28 / (stem + "_nl_ansys.out")))
check("报告写四类全命中", "四类全命中" in cmp28)
check("报告不再写目标力未对齐", "目标力未与 MINENERGY" not in cmp28)
trace28 = read(d28 / (stem + "_completion_trace.txt"))
check("trace 登记阶段 3B", "阶段 3B" in trace28 and "coop_ok=1" in trace28)
check("trace 末轮收敛", "收敛: 是" in trace28)
man28 = read(d28 / (stem + "_nl_manifest.txt"))
check("manifest 登记迭代轮数", "逐轮写回 16 轮" in man28)
check("manifest 登记 coop_ok=1", "四类残差全命中" in man28)

# ---------------------------------------------------------------- 默认零污染
print("\n[3] 默认零污染（CB3D25 / CB3D27 未变）")
for tag, dirname, st in (
    ("CB3D25", "CB3D25_combo_cooperative", "cb3d25_combo"),
    ("CB3D27", "CB3D27_combo_dual_plane", "cb3d27_combo_dual"),
):
    txt = read(base / dirname / (st + "_cable.txt"))
    coop = read_cooperative(txt)
    check("{} coop_ok 仍 0".format(tag), int(coop["coop_ok"]) == 0)
    j = json.loads(read(base / dirname / (st + ".model.json")))
    m, _ = build_combo_3d(**CASE_SPECS[tag]["cfg"])
    check("{} 目标力逐位不变".format(tag),
          [c["tension"] for c in j["cable_bridge"]["cables"]]
          == [c.tension for c in m.cable_bridge.cables])
    check("{} 无 trace 文件".format(tag),
          not (base / dirname / (st + "_completion_trace.txt")).exists())

# ---------------------------------------------------------------- 真跑重放
print("\n[4] 真跑重放（同参同值，不靠历史档案）")
have_cable_solver = cable_solver_available()
m28, _ = build_combo_3d(**CASE_SPECS["CB3D28"]["cfg"])
m28.lanes = []
if not have_cable_solver:
    skip("双索面/单索面真跑重放与 trace 一致性",
         "未找到 cable_solver.exe（CI 仅检出内核源码）")
else:
    targets28 = [c.tension for c in m28.cable_bridge.cables]
    run = iterate_completion_targets(m28, max_iter=40)
    check("双索面迭代收敛", run["converged"] and int(run["coop"]["coop_ok"]) == 1,
          run["reason"])
    check("迭代轮数 <= 40", 1 <= run["iterations"] <= 40, str(run["iterations"]))
    check("入参模型目标力未就地改",
          [c.tension for c in m28.cable_bridge.cables] == targets28)
    final28 = json.loads(read(d28 / (stem + ".model.json")))
    check("归档目标力 = 重放目标力（1e-6 相对）",
          all(abs(a["tension"] - b) / max(abs(b), 1.0) <= 1e-6
              for a, b in zip(final28["cable_bridge"]["cables"],
                              [c.tension for c in run["model"].cable_bridge.cables])))
    check("重放 r_stay 与归档一致",
          abs(float(run["coop"]["r_stay"]) - float(coop28["r_stay"])) < 1e-5)
    check("重放 r_tower 与归档一致",
          abs(float(run["coop"]["r_tower"]) - float(coop28["r_tower"])) < 1e-5)
    dsum = abs(run["sum_target_final_N"] - run["sum_target_initial_N"]) / max(
        abs(run["sum_target_initial_N"]), 1.0)
    check("双索面目标总量差如实登记（<1%，不冒充 0）", 0.0 < dsum < 0.01,
          "{:.4e}".format(dsum))
    check("trace 行数 = 迭代轮数", len(run["trace"]) == run["iterations"])
    check("trace 文本末轮与结果同源",
          trace_text(run["trace"], sum0=run["sum_target_initial_N"],
                     sum1=run["sum_target_final_N"],
                     converged=True).splitlines()[-3] == trace28.splitlines()[-3])

    m25, _ = build_combo_3d(**CASE_SPECS["CB3D25"]["cfg"])
    m25.lanes = []
    run25 = iterate_completion_targets(m25, max_iter=40)
    check("单索面迭代也收敛", run25["converged"] and int(run25["coop"]["coop_ok"]) == 1,
          run25["reason"])
    check("单索面总量差如实登记（约 1%，不冒充守恒）",
          0.001 < abs(run25["sum_target_final_N"] - run25["sum_target_initial_N"])
          / run25["sum_target_initial_N"] < 0.03)

# ---------------------------------------------------------------- 负例
print("\n[5] 负例（不足轮数不粉饰）")
if not have_cable_solver:
    skip("max_iter=1 不收敛且不粉饰",
         "未找到 cable_solver.exe（CI 仅检出内核源码）")
else:
    bad = iterate_completion_targets(m28, max_iter=1)
    check("max_iter=1 不收敛", not bad["converged"])
    check("不收敛时 model=None", bad["model"] is None)
    check("不收敛时给 reason", "max_iter" in bad["reason"], bad["reason"])
try:
    iterate_completion_targets(m28, max_iter=0)
    check("max_iter=0 拒绝", False, "未抛异常")
except ValueError:
    check("max_iter=0 拒绝", True)
try:
    iterate_completion_targets(build_combo_3d(**dict(
        CASE_SPECS["CB3D28"]["cfg"], plane_count=1))[0].model_copy(
            update={"cable_bridge": None}), max_iter=1)
    check("非协作模型拒绝", False, "未抛异常")
except (ValueError, TypeError):
    check("非协作模型拒绝", True)

# ---------------------------------------------------------------- 文档 / CI
print("\n[6] 文档与 CI 登记")
runall = read(base / "run_all.py")
recomp = read(base / "recompute.py")
idx = read(base / "INDEX.md")
ci = read(ROOT / ".github" / "workflows" / "guards.yml")
mat = read(ROOT / "能力边界矩阵.md")
status = read(base / "ENGINEERING_STATUS.md")
for name, txt in (("run_all.py", runall), ("recompute.py", recomp),
                  ("INDEX.md", idx)):
    check("{} 登记 CB3D28".format(name), "CB3D28" in txt)
check("CI 调用本守卫", "verify_coop_completion_3d.py" in ci)
check("状态文档登记阶段 3B", "3B" in status and "CB3D28" in status)
check("能力矩阵未把组合体系升格为 Y",
      "组合体系" in mat and "不升格" in mat)
check("说明文档登记 3B", "3B" in read(ROOT / "README.md"))

print("\n" + "=" * 72)
print("verify_coop_completion_3d: {}/{} {}".format(
    _total - len(_failed), _total, "PASS" if not _failed else "FAIL"))
for f in _failed:
    print("  - " + f)
sys.exit(1 if _failed else 0)
