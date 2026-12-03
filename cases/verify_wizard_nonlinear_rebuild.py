#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Wizard 悬索模型：转换层 L0 → cable_solver 非线性重建 → 与 Midas 位移对比。

这条链验证的对象（严格口径）
----------------------------
过去 FEM 反建 Wizard 走的是**线性静力 + 初张力等效节点荷载**
（``out/susp_gui_fem/wizard_fem_compare.py``），因线性 K 不读 L0、无 Kg，
解出 2e7 m 病态。本脚本改走 ``cable_solver.exe MODE=STATIC`` 的
**几何非线性**通道，L0 由 ``fem_midas_transfer`` 从 Midas ``NON_LEN``
还原、经 ``midas_cable_solver_adapter`` 落到单元级 ``*EN ... L0=``。

**这不是独立的 FEM↔Midas 对拍**：FEM 的节点坐标、截面、材料、L0 全部
来自同一份 Wizard /db 快照，Midas 位移也来自同一次 Wizard 分析。
它证明的是「数据转换正确 + 非线性求解通道能复现同一平衡态」，
不证明「两套独立建模给出相同结果」。判据按此如实标注。

判据
----
1. 转换层：81 根索 L0 还原无错、口径 ABS_LENGTH。
2. 非线性：cable_solver 收敛（converged=1）。
3. 位移：82 节点 × 3 平移分量，max|Δ| < 1e-3 m、max 相对差 < 2e-2。
4. 对照：旧线性链 2e7 m 病态必须被明确记录，不抹掉。

结果归档 ``out/wizard_nonlinear_rebuild_verify.txt``。
"""
from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from fem_midas_transfer import (NonLenConvention, midas_db_to_fem,
                                  l0_to_eps0)
from midas_cable_solver_adapter import wizard_db_to_cable_dat

HERE = ROOT / "out" / "susp_gui_fem"
DB = HERE / "wizard_api"
DAT = HERE / "wizard_static.dat"
EXE = Path(r"D:\AI-work\FEM-Eigen\build\cable_solver.exe")
DISP = HERE / "wizard_DISPLACEMENTG_raw.json"
ARCHIVE = ROOT / "out" / "wizard_nonlinear_rebuild_verify.txt"


def parse_u(path: Path) -> dict[int, dict[int, float]]:
    u: dict[int, dict[int, float]] = {}
    inside = False
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        if line.strip() == "[U]":
            inside = True
            continue
        if line.startswith("[") and inside:
            break
        if not inside:
            continue
        p = line.split()
        if len(p) >= 3 and p[0].isdigit() and p[1].isdigit():
            u.setdefault(int(p[0]), {})[int(p[1])] = float(p[2])
    return u


def parse_midas_disp(path: Path) -> dict[int, dict[int, float]]:
    raw = json.loads(path.read_text(encoding="utf-8"))
    for v in raw.values():
        if isinstance(v, dict) and "HEAD" in v:
            head, rows = v["HEAD"], v["DATA"]
            break
    else:
        raise RuntimeError("Midas 位移表缺 HEAD")
    out: dict[int, dict[int, float]] = {}
    for r in rows:
        d = dict(zip(head, r))
        node = int(d["Node"])
        out.setdefault(node, {})[1] = float(d["DX"])
        out[node][2] = float(d["DY"])
        out[node][3] = float(d["DZ"])
    return out


def main() -> int:
    lines: list[str] = ["Wizard 悬索模型 L0 落位 → cable_solver 非线性重建验证",
                        "（同源重建，非独立 FEM↔Midas 对拍）", ""]
    ok = True

    # 1. 转换层
    rep = midas_db_to_fem(DB, convention=NonLenConvention.ABS_LENGTH)
    model = rep.converted["model"]
    cables = rep.converted["cable_lengths"]
    c1 = rep.ok and len(cables) == 81 and len(model.nodes) == 82
    lines += [
        "1. 转换层（fem_midas_transfer.midas_db_to_fem）",
        f"   ok={rep.ok} 节点={len(model.nodes)} 索={len(cables)} "
        f"约束={len(model.boundaries)} 口径={NonLenConvention.ABS_LENGTH.value}",
        f"   L0 范围 {min(c.L0 for c in cables.values()):.3f}~"
        f"{max(c.L0 for c in cables.values()):.3f} m",
        f"   {'PASS' if c1 else 'FAIL'}",
    ]
    ok &= c1

    # 2. 适配器落位
    arep = wizard_db_to_cable_dat(DB, DAT,
                                  convention=NonLenConvention.ABS_LENGTH)
    dat_text = DAT.read_text(encoding="utf-8")
    n_en = dat_text.count("*EN,")
    c2 = arep.ok and n_en == 81 and "L0=" in dat_text and "W=" in dat_text
    lines += [
        "", "2. L0/W 单元级落位（midas_cable_solver_adapter）",
        f"   ok={arep.ok} *EN 行数={n_en} L0={arep.get('L0_min'):.3f}~"
        f"{arep.get('L0_max'):.3f} m  W={arep.get('W_min'):.1f}~"
        f"{arep.get('W_max'):.1f} N/m",
        f"   {'PASS' if c2 else 'FAIL'}",
    ]
    ok &= c2

    # 3. cable_solver
    if not EXE.is_file():
        lines += ["", "3. cable_solver", f"   FAIL: 缺 {EXE}"]
        ARCHIVE.write_text("\n".join(lines) + "\n", encoding="utf-8")
        print("\n".join(lines))
        return 1
    proc = subprocess.run([str(EXE), str(DAT)], capture_output=True,
                          text=True, timeout=300)
    msg = (proc.stdout + proc.stderr).strip().splitlines()
    result = DAT.with_suffix("")
    result = DAT.parent / (DAT.stem + "_cable.txt")
    converged = result.is_file() and "converged=1" in result.read_text(
        encoding="utf-8", errors="replace")
    c3 = proc.returncode in (0, 3) and result.is_file() and converged
    lines += [
        "", "3. cable_solver.exe MODE=STATIC（几何非线性）",
        f"   {' / '.join(msg[:2])}",
        f"   收敛={converged} returncode={proc.returncode}",
        f"   {'PASS' if c3 else 'FAIL'}",
    ]
    ok &= c3

    # 4. 位移对比
    fem = parse_u(result)
    mid = parse_midas_disp(DISP)
    common = sorted(set(fem) & set(mid))
    absd = [abs(fem[n][d] - mid[n][d]) for n in common for d in (1, 2, 3)]
    reld = [abs(fem[n][d] - mid[n][d]) / max(abs(mid[n][d]), 1e-8)
            for n in common for d in (1, 2, 3) if abs(mid[n][d]) > 1e-6]
    max_abs, max_rel = max(absd), max(reld)
    c4 = len(common) == 82 and max_abs < 1e-3 and max_rel < 2e-2
    lines += [
        "", "4. 位移对比（同源重建，不作独立对拍）",
        f"   可比 {len(common)} 节点 × 3 平移 = {len(absd)} 分量",
        f"   FEM max|U|={max(max(abs(v) for v in d.values()) for d in fem.values()):.6f} m"
        f"  Midas max|U|={max(max(abs(v) for v in d.values()) for d in mid.values()):.6f} m",
        f"   max|Δ|={max_abs:.6e} m  mean|Δ|={sum(absd)/len(absd):.6e} m"
        f"  max rel={max_rel:.4e}  median rel={sorted(reld)[len(reld)//2]:.4e}",
        f"   {'PASS' if c4 else 'FAIL'}",
    ]
    ok &= c4

    # 5. 反向对照：去掉 L0（等价于旧 mct_io 丢 NON_LEN），看位移是否退化。
    import re
    nol0_dat = DAT.parent / "wizard_nol0.dat"
    nol0_text = "\n".join(
        re.sub(r" L0=[0-9.eE+-]+", "", ln) if ln.startswith("*EN,") else ln
        for ln in dat_text.splitlines()) + "\n"
    nol0_dat.write_text(nol0_text, encoding="utf-8")
    p2 = subprocess.run([str(EXE), str(nol0_dat)], capture_output=True,
                        text=True, timeout=300)
    nol0_result = nol0_dat.parent / (nol0_dat.stem + "_cable.txt")
    if nol0_result.is_file():
        nol0_u = parse_u(nol0_result)
        d_nol0 = [abs(nol0_u[n][d] - mid[n][d]) for n in common for d in (1, 2, 3)]
        max_nol0 = max(d_nol0)
        c5 = max_nol0 > 10 * max_abs   # 去掉 L0 后差异必须显著放大
        ok &= c5
        lines += [
            "", "5. 反向对照（证明 L0 是复现平衡态的关键，非巧合）",
            f"   去掉全部 *EN ... L0= 后：max|Δ|={max_nol0:.4f} m"
            f"  mean|Δ|={sum(d_nol0)/len(d_nol0):.4f} m",
            f"   相对有 L0 时 max|Δ|={max_abs:.4e} m 放大 {max_nol0/max(max_abs,1e-12):.0f} 倍",
            f"   {'PASS' if c5 else 'FAIL'}",
        ]

    # 6. 旧线性链对照
    eps = l0_to_eps0(19.5029509662, 19.50903775)
    ea_over_l0 = 1.96133e11 * 0.5 / 19.5029509662
    lines += [
        "", "6. 旧线性链对照（不抹掉历史病态）",
        "   wizard_fem_compare.py 线性静力 + 初张力等效荷载 → 2e7 m 病态",
        f"   FEM 无垂度粗算 EA·(L−L0)/L0 = {ea_over_l0*(19.50903775-19.5029509662):.4e} N"
        f"（eps0={eps:.3e}），与 Wizard 反算 2.94~3.09e7 N 同量级",
        "",
        f"总判定: {'PASS' if ok else 'FAIL'}",
        "边界: 同源重建，证明数据口径正确 + 非线性通道可达同一平衡态；",
        "      不宣称独立 FEM↔Midas 对拍 PASS，也不解 CB3D14（Midas 本体拒绝求解）。",
    ]

    ARCHIVE.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
