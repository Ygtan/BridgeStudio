#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""协作体系成桥态自洽目标力迭代（阶段 3B，零内核改动）。

问题
----
`SYSTEM=COOP` 的 `MODE=COMPLETION / METHOD=MINENERGY` 找形后，悬索索力由
内核决定、斜拉索目标力由 `*CABLE` 给定；两组索一起进索长闭环。给定目标力
只是"初值"：成桥平衡后实际索力会偏离它，`r_stay` 超 1e-2；主跨/边跨斜拉
索水平力也不平衡，`r_tower` 超 5%。于是 `[COOPERATIVE]` 报 `coop_ok=0`。
这不是求解失败，但也没有证明"合理成桥状态"这一口径命中。

做法（不动 FEM-Eigen 求解器）
-----------------------------
把内核当成黑箱做**定点迭代**：每轮用当前目标力跑一次 `solve_cable_bridge()`，
从结果 `[CABLE]` 段读**成桥实际索力**，把它作为下一轮的目标力写回模型副本。
定点满足 `T_target = T_completion` 时，`r_stay` 自然命中；塔两侧水平力随
目标力重分配一起收敛，`r_tower` 也命中。实测单索面 5 轮、双索面 16 轮即
`coop_ok=1`；双索面目标总量差实测 0.016%，单索面 1.04%（真实重分配，
不冒充严格守恒）。

纪律
----
- **opt-in**：只在显式调用本函数时迭代；`build_combo_3d()` 的原始模型和
  CB3D25/CB3D27 归档目标力逐位不变。
- 迭代在临时目录做，中间 `.dat`/`_cable.txt` 不写进归档；返回的模型是
  `model_copy(deep=True)` 的新对象，调用方模型不被就地修改。
- 只改 `*CABLE` 的目标力数字，不碰几何/材料/索长/阶段/其他荷载。
- 不收敛时不静默：返回 `converged=False` + `reason`，并由调用方决定拒绝。
- 能力矩阵组合体系格不升格；本模块是"找形目标力标定"，不是新力学求解器。
"""
from __future__ import annotations

import copy
import re
import tempfile
from pathlib import Path
from typing import Any

from fem_eigen_cable import solve_cable_bridge

_KV = re.compile(r"([A-Za-z_][A-Za-z_0-9]*)=([^\s]+)")
_NEED = ("coop_ok", "r_main", "r_stay", "r_girder", "r_tower",
         "coop_susp_share_pct", "coop_stay_share_pct")


def read_cooperative(cable_txt: str) -> dict[str, float | int]:
    """只读 `[COOPERATIVE]` 段；缺字段显式拒绝。"""
    if "[COOPERATIVE]" not in cable_txt:
        raise ValueError("结果文件无 [COOPERATIVE] 段（SYSTEM=COOP 未生效）")
    sec = cable_txt.split("[COOPERATIVE]")[1].split("[END]")[0]
    out: dict[str, float | int] = {}
    for line in sec.splitlines():
        for k, v in _KV.findall(line):
            try:
                out[k] = int(v) if k == "coop_ok" else float(v)
            except ValueError:
                pass
    miss = [k for k in _NEED if k not in out]
    if miss:
        raise ValueError("[COOPERATIVE] 段缺字段: " + ", ".join(miss))
    return out


def read_cable_tensions(cable_txt: str) -> dict[int, float]:
    """从 `[CABLE]` 段读成桥实际索力（第 3 列，单位 N）。"""
    if "[CABLE]" not in cable_txt:
        raise ValueError("结果文件无 [CABLE] 段")
    sec = cable_txt.split("[CABLE]")[1].split("[END]")[0]
    for stop in ("[",):
        sec = sec.split(stop)[0]
    out: dict[int, float] = {}
    for line in sec.splitlines():
        q = line.split()
        if not q or not q[0].strip().isdigit():
            continue
        out[int(q[0])] = float(q[2])
    return out


def iterate_completion_targets(model: Any, *, max_iter: int = 40,
                               out_dir: str | Path | None = None,
                               dat_name: str = "coop_iter.dat",
                               verbose: bool = False) -> dict[str, Any]:
    """把斜拉索目标力迭代到成桥自洽，直到 `[COOPERATIVE] coop_ok=1`。

    参数
    ----
    model : ModelSpec3D
        已建好的协作体系模型（不改它本身）。
    max_iter : int
        最大轮数（含第 0 轮原目标力）。双索面实测 16 轮，默认 40 留裕度。
    out_dir : str | Path | None
        迭代工作目录；None 时自动临时目录并随函数返回前清理。

    返回
    ----
    dict: ``model``（目标力已更新的深拷贝）、``converged``、``iterations``、
    ``coop``（末轮残差）、``trace``（逐轮记录）、``reason``、``result``。
    """
    if max_iter < 1:
        raise ValueError("max_iter 至少为 1")
    cb = getattr(model, "cable_bridge", None)
    if cb is None or not getattr(cb, "cooperative", False):
        raise ValueError("模型不是协作体系（cable_bridge.cooperative 未置位）")
    cables = list(getattr(cb, "cables", []) or [])
    if not cables:
        raise ValueError("协作体系 *CABLE 段为空")
    elems = [int(c.elem) for c in cables]
    if len(set(elems)) != len(elems):
        raise ValueError("斜拉索单元编号重复，拒绝迭代")

    scratch = out_dir is not None
    work = Path(out_dir) if scratch else Path(tempfile.mkdtemp(prefix="coop3b_"))
    work.mkdir(parents=True, exist_ok=True)

    cur = [float(c.tension) for c in cables]
    sum0 = sum(cur)
    trace: list[dict[str, Any]] = []
    reason = "达到 max_iter 仍未命中 coop_ok=1"
    last: dict[str, Any] = {}
    last_res: dict[str, Any] = {}
    convergent_model: Any = None
    iterations = 0

    try:
        for it in range(max_iter):
            iterations = it + 1
            trial = copy.deepcopy(model)
            tc = trial.cable_bridge.cables
            for c, t in zip(tc, cur):
                c.tension = float(t)
            res = solve_cable_bridge(trial, out_dir=work,
                                     dat_name=f"{Path(dat_name).stem}_{it:03d}.dat",
                                     timeout=900)
            txt = Path(res["result"]).read_text(encoding="utf-8", errors="replace")
            coop = read_cooperative(txt)
            tensions = read_cable_tensions(txt)
            miss = [e for e in elems if e not in tensions]
            if miss:
                raise ValueError("结果缺斜拉索索力: " + str(miss))
            # 阶段 B1-A：收敛轨迹补充「目标力总量漂移」与「距四类阈值余量」，
            # 作为设计辅助量——不参与迭代判据，也不宣称严格守恒/规范优化。
            r_main = float(coop["r_main"])
            r_stay = float(coop["r_stay"])
            r_girder = float(coop["r_girder"])
            r_tower = float(coop["r_tower"])
            sum_target = sum(cur)
            row: dict[str, Any] = {
                "iter": it, "coop_ok": int(coop["coop_ok"]),
                "r_main": r_main, "r_stay": r_stay,
                "r_girder": r_girder, "r_tower": r_tower,
                "stay_share_pct": float(coop["coop_stay_share_pct"]),
                "sum_target_N": sum_target,
                "sum_drift_rel": (abs(sum_target - sum0) / sum0
                                  if sum0 else 0.0),
                # 余量 > 0 表示尚未达标；判据仍只用内核 coop_ok。
                "margin_main": r_main - 1e-3,
                "margin_stay": r_stay - 1e-2,
                "margin_girder": r_girder - 1e-3,
                "margin_tower": r_tower - 0.05,
            }
            trace.append(row)
            if verbose:
                print("  iter {:2d}: r_stay={:.5f} r_tower={:.5f} ok={}".format(
                    it, row["r_stay"], row["r_tower"], row["coop_ok"]))
            last, last_res = coop, res
            if int(coop["coop_ok"]) == 1:
                convergent_model = trial
                reason = "coop_ok=1（四类残差同时命中）"
                break
            cur = [tensions[e] for e in elems]
    finally:
        if not scratch:
            # 临时目录在返回前清理；调用方只需保留 trace 与最终 model。
            import shutil
            shutil.rmtree(work, ignore_errors=True)

    if convergent_model is None:
        return {
            "model": None, "converged": False, "iterations": iterations,
            "coop": last, "trace": trace, "reason": reason, "result": last_res,
            "sum_target_initial_N": sum0, "sum_target_final_N": sum(cur),
        }

    final_sum = sum(float(c.tension) for c in convergent_model.cable_bridge.cables)
    return {
        "model": convergent_model, "converged": True, "iterations": iterations,
        "coop": last, "trace": trace, "reason": reason, "result": last_res,
        "sum_target_initial_N": sum0, "sum_target_final_N": final_sum,
    }


def trace_text(trace: list[dict[str, Any]], *, sum0: float,
               sum1: float, converged: bool) -> str:
    """归档用的逐轮轨迹文本（只写派生记录，不是第二套数据源）。"""
    head = [
        "=" * 88,
        "阶段 3B：协作体系成桥态自洽目标力迭代轨迹（零内核改动）",
        "=" * 88,
        "每轮: 目标力 -> cable_solver -> 成桥实际索力 -> 写回下一轮目标力",
        "收敛判据: [COOPERATIVE] coop_ok=1（r_main<=1e-3 / r_stay<=1e-2 /",
        "          r_girder<=1e-3 / r_tower<=0.05，四类同时命中）",
        "",
        "iter  coop_ok    r_main      r_stay     r_girder    r_tower   stay_share%  Σtarget(N)",
    ]
    rows = [
        "{:4d} {:8d}  {:.4e}  {:.4e}  {:.4e}  {:.4e}  {:9.4f}  {:.4f}".format(
            int(r["iter"]), int(r["coop_ok"]), r["r_main"], r["r_stay"],
            r["r_girder"], r["r_tower"], r["stay_share_pct"],
            r["sum_target_N"])
        for r in trace
    ]
    tail = [
        "",
        "Σtarget 初值 {:.4f} N -> 终值 {:.4f} N（相对差 {:.4e}）".format(
            sum0, sum1, abs(sum1 - sum0) / max(abs(sum0), 1.0)),
        "收敛: " + ("是" if converged else "否（不把未收敛粉饰为成功）"),
        "",
    ]
    return "\n".join(head + rows + tail)
