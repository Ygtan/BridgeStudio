#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Midas 悬索桥形状寻找成桥态 ↔ FEM cable_solver 平衡态交叉验证。

背景（报告 §24）
----------------
Wizard 建模助手生成的初始 NON_LEN 是近似无应力长；Midas「悬索桥分析控制」
按初始内力法迭代后，更新主缆节点坐标并重算 NON_LEN，得到**精确成桥平衡态**。
本脚本固化这条链：

  1. 从 Midas 在线读形状寻找前的快照（wizard_api，存档）
  2. 从 Midas 在线读形状寻找后的快照（shape_api，存档）
  3. 确认形状寻找确实更新了节点坐标与 NON_LEN
  4. 用转换层 + 适配器把两份 NON_LEN 还原为 FEM 绝对 L0，落位到 dat
  5. 各自跑 cable_solver.exe MODE=STATIC，比较平衡态位移
  6. 反向对照：形状几何配 Wizard 初始 L0（证明收敛归功于 L0）

判据（严格，不虚报）
--------------------
* 不宣称 FEM↔Midas 位移逐值对拍 PASS。形状寻找后 Midas 无常规位移结果表，
  这里对的是「物理平衡态」：FEM 用 Midas 收敛的 L0 重建后位移应近 0。
* 这是交叉验证：Midas 用悬链线索单元+初始内力法找形，FEM 用共转列式
  几何非线性，两套独立内核到达同一平衡态。

用法::

    python cases/verify_midas_shape_finding.py
"""
from __future__ import annotations

import json
import math
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from fem_midas_transfer import NonLenConvention  # noqa: E402
from midas_cable_solver_adapter import wizard_db_to_cable_dat  # noqa: E402

HERE = ROOT / "out" / "susp_gui_fem"
SOLVER = Path(r"D:\AI-work\FEM-Eigen\build\cable_solver.exe")
BEFORE = HERE / "wizard_api"      # 形状寻找前快照（Wizard 初始）
AFTER = HERE / "shape_api"        # 形状寻找后快照（Midas 收敛）

LINES: list[str] = []
COUNT = {"pass": 0, "fail": 0}


def check(name: str, ok: bool, detail: str = ""):
    COUNT["pass" if ok else "fail"] += 1
    LINES.append(f"  [{'PASS' if ok else 'FAIL'}] {name}" + (f"  {detail}" if detail else ""))
    return ok


def load_db_table(path: Path, key: str) -> dict:
    """兼容两种快照结构：{ok,status,data:{KEY:..}} 与直接 {KEY:..}。"""
    d = json.loads(path.read_text(encoding="utf-8"))
    if key in d:
        return d[key]
    return d.get("data", {}).get(key, {})


def parse_u(path: Path) -> dict[int, dict[int, float]]:
    u: dict[int, dict[int, float]] = {}
    in_u = False
    for ln in path.read_text(encoding="utf-8", errors="replace").splitlines():
        if ln.strip() == "[U]":
            in_u = True
            continue
        if ln.startswith("[") and in_u:
            break
        if in_u:
            p = ln.split()
            if len(p) >= 3 and p[0].isdigit() and p[1].isdigit():
                u.setdefault(int(p[0]), {})[int(p[1])] = float(p[2])
    return u


def max_disp(u: dict[int, dict[int, float]]) -> float:
    return max((max(abs(v) for v in d.values()) for d in u.values()), default=0.0)


def run_solver(dat: Path, stem: str) -> dict[int, dict[int, float]]:
    if not SOLVER.is_file():
        raise FileNotFoundError(f"cable_solver.exe 不存在: {SOLVER}")
    r = subprocess.run([str(SOLVER), str(dat)], capture_output=True, text=True,
                       cwd=str(SOLVER.parent), timeout=120)
    out = HERE / f"{stem}_cable.txt"
    if not out.is_file() or "converged=1" not in r.stdout:
        raise RuntimeError(f"求解未收敛: {r.stdout[:300]} {r.stderr[:200]}")
    return parse_u(out)


def main() -> int:
    global LINES, COUNT
    LINES, COUNT = [], {"pass": 0, "fail": 0}
    LINES.append("=" * 72)
    LINES.append("Midas 悬索桥形状寻找成桥态 ↔ FEM cable_solver 交叉验证")
    LINES.append("=" * 72)

    # 1. 快照完整性
    nb = load_db_table(BEFORE / "NODE.json", "NODE")
    na = load_db_table(AFTER / "NODE.json", "NODE")
    eb = load_db_table(BEFORE / "ELEM.json", "ELEM")
    ea = load_db_table(AFTER / "ELEM.json", "ELEM")
    LINES.append("\n1. 快照完整性")
    check("前后节点/单元数一致", len(nb) == len(na) == 82 and len(eb) == len(ea) == 81,
          f"节点 {len(nb)}/{len(na)}，单元 {len(eb)}/{len(ea)}")

    # 2. 形状寻找确实更新了几何与 NON_LEN
    LINES.append("\n2. 形状寻找更新证据")
    moved = [k for k in nb if math.dist(
        [nb[k][c] for c in "XYZ"], [na[k][c] for c in "XYZ"]) > 1e-6]
    nl_changed = [k for k in eb if abs(
        float(eb[k]["NON_LEN"]) - float(ea[k]["NON_LEN"])) > 1e-6]
    max_move = max((math.dist([nb[k][c] for c in "XYZ"], [na[k][c] for c in "XYZ"])
                    for k in nb), default=0.0)
    max_nl = max((abs(float(eb[k]["NON_LEN"]) - float(ea[k]["NON_LEN"]))
                  for k in eb), default=0.0)
    check("主缆节点坐标被更新", len(moved) >= 30, f"{len(moved)} 节点，max Δ={max_move:.6f} m")
    check("NON_LEN 被重算", len(nl_changed) >= 80, f"{len(nl_changed)} 索，max Δ={max_nl:.6f} m")

    # 3. 转换层 + 适配器落位
    LINES.append("\n3. 转换层还原 L0 + 适配器落位")
    rb = wizard_db_to_cable_dat(BEFORE, HERE / "shape_before.dat",
                                convention=NonLenConvention.ABS_LENGTH)
    ra = wizard_db_to_cable_dat(AFTER, HERE / "shape_after.dat",
                                convention=NonLenConvention.ABS_LENGTH)
    check("形状寻找前 dat 落位", rb.ok, f"{rb.get('n_cables')} 索")
    check("形状寻找后 dat 落位", ra.ok, f"{ra.get('n_cables')} 索")

    # 4. FEM 非线性重建：两份 L0 各自求平衡
    LINES.append("\n4. FEM cable_solver 平衡态（MODE=STATIC）")
    ub = run_solver(HERE / "shape_before.dat", "shape_before")
    ua = run_solver(HERE / "shape_after.dat", "shape_after")
    mb, ma = max_disp(ub), max_disp(ua)
    check("收敛后位移显著下降", ma < mb / 100,
          f"初始 L0 max|U|={mb:.6f} m → 收敛 L0 max|U|={ma:.6f} m")
    check("形状寻找后接近平衡态", ma < 1e-3, f"max|U|={ma:.6f} m")

    # 5. 反向对照：形状几何配初始 L0
    LINES.append("\n5. 反向对照（形状几何 + Wizard 初始 L0）")
    before_txt = (HERE / "shape_before.dat").read_text(encoding="utf-8").splitlines()
    after_txt = (HERE / "shape_after.dat").read_text(encoding="utf-8").splitlines()
    init_l0: dict[int, str] = {}
    for ln in before_txt:
        m = re.match(r"\*EN,(\d+),.*?L0=([0-9.eE+-]+)", ln)
        if m:
            init_l0[int(m.group(1))] = m.group(2)
    cross: list[str] = []
    n_rep = 0
    for ln in after_txt:
        m = re.match(r"(\*EN,(\d+),.*?)L0=([0-9.eE+-]+)", ln)
        if m and int(m.group(2)) in init_l0:
            ln = m.group(1) + "L0=" + init_l0[int(m.group(2))] + ln[m.end():]
            n_rep += 1
        cross.append(ln)
    (HERE / "shape_geom_initl0.dat").write_text("\n".join(cross) + "\n", encoding="utf-8")
    uc = run_solver(HERE / "shape_geom_initl0.dat", "shape_geom_initl0")
    mc = max_disp(uc)
    check("L0 是关键量（不是几何本身）", mc > ma * 100,
          f"形状几何+初始L0 max|U|={mc:.6f} m（放大 {mc / ma:.0f}×）")
    check("替换覆盖完整", n_rep == 81, f"{n_rep}/81 索")

    LINES += [
        "",
        "边界：不宣称 FEM↔Midas 位移逐值对拍 PASS。形状寻找后 Midas 无常规位移",
        "结果表，这里交叉验证的是物理平衡态：Midas 悬链线索+初始内力法找形，",
        "FEM 共转列式几何非线性用其收敛 L0 重建，两者到达同一近零位移平衡态。",
        f"总判定: {'PASS' if COUNT['fail'] == 0 else 'FAIL'} "
        f"({COUNT['pass']} PASS / {COUNT['fail']} FAIL)",
    ]

    out = ROOT / "out" / "midas_shape_finding_verify.txt"
    out.write_text("\n".join(LINES) + "\n", encoding="utf-8")
    print("\n".join(LINES))
    print(f"\n归档: {out.relative_to(ROOT)}")
    return 0 if COUNT["fail"] == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
