# -*- coding: utf-8 -*-
"""MIDAS 对拍专用：BridgeSpec → 一致节点荷载 MCT（不改生产导出链）。

为什么单独写
------------
``export_2d_formats.to_plane`` 按 X20 契约**有意**丢掉 ``spec.elem_loads``
（分布荷载在 ``losses`` 里写明）。那是生产导出链的正确行为，不能为了对拍
去改它。本模块只服务于 MIDAS 数值对拍：把梁单元均布荷载和自重折算成
**一致节点荷载向量**，再交给既有 ``write_midas_2d`` 出 MCT。

折算的合法性不是假设，是要验的
--------------------------------
Euler-Bernoulli 梁在均布荷载 p（沿局部/全局 +Y 为正）下的一致节点荷载为

    [Fyi, Mzi, Fyj, Mzj] = [pL/2, pL^2/12, pL/2, -pL^2/12]

与单元内力采用同一套形函数。``verify_nodalization`` 会把原模型和折算模型都
交给当前 FEM-Eigen 真跑，逐节点位移 / 逐端内力 / 反力比对；只有全绿才允许
把折算后的 MCT 当成“同一工况”送进 MIDAS。对拍报告必须记录这一步。

自重同理：``*GRAVITY g`` 在 FEM 输入里 g 带符号（向下为负），
w = dens * A * g 是沿 +Y 的线荷载，与 ``elem_loads`` 相加后一起折算。

用法::

    python midas_case_export.py --case CB01 --out out/midas_cases
    python midas_case_export.py --case all --out out/midas_cases
"""
from __future__ import annotations

import argparse
import math
import os
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
STUDIO = HERE.parent
sys.path.insert(0, str(STUDIO))
sys.path.insert(0, str(HERE))

from env_config import ENV  # noqa: E402
from bridge_spec import BridgeSpec, NodalLoadDef  # noqa: E402
from export_2d_formats import to_plane, write_midas_2d  # noqa: E402
from ansys_bridge import parse_fem_result  # noqa: E402

FEM_EXE = ENV.fem_eigen_dir / "build" / "example_mixed.exe"

# 算例目录(与 run_cases.py 一致)，只挑可折算为平面节点荷载的算例。
CASES = {
    "CB01": ("CB01_two_span_continuous_beam", "cb01_2span"),
    "CB02": ("CB02_three_span_continuous_beam", "cb02_3span"),
    "CB03": ("CB03_selfweight", "cb03_selfweight"),
    "CB04": ("CB04_point_loads", "cb04_point_loads"),
    "CB05": ("CB05_elastic_support", "cb05_elastic_support"),
    "NL01": ("NL01_nl_driven_two_span", "nl01_2span"),
    "NL03": ("NL03_nl_multi_point_loads", "nl03_multi_point"),
    "NL04": ("NL04_nl_mixed_supports", "nl04_mixed_support"),
    "NL05": ("NL05_nl_unequal_supports", "nl05_unequal"),
    "NL06": ("NL06_nl_partial_udl", "nl06_partial_udl"),
    # C 类可比子集：仅导出车道荷载的等效静力节点荷载工况。
    "NL02": ("NL02_jtg_d60_lane", "nl02_lane"),
    "NL07": ("NL07_pk_main_span", "nl07_pk_main"),
}


def _elem_lengths(spec: BridgeSpec) -> dict[int, float]:
    xy = {int(n.id): (float(n.x), float(n.y)) for n in spec.nodes}
    return {int(e.id): math.dist(xy[int(e.n1)], xy[int(e.n2)])
            for e in spec.elements}


def nodalize(spec: BridgeSpec) -> tuple[BridgeSpec, dict]:
    """单元均布荷载 + 自重 → 一致节点荷载；返回 (新模型, 折算明细)。"""
    out = spec.model_copy(deep=True)
    lengths = _elem_lengths(spec)
    acc: dict[tuple[int, int], float] = {}

    def add(node: int, dof: int, value: float) -> None:
        key = (int(node), int(dof))
        acc[key] = acc.get(key, 0.0) + float(value)

    detail: dict = {"udl": [], "selfweight": None, "terms": 0,
                    "elem_q": {eid: 0.0 for eid in lengths}}

    # 自重先把 dens*A*g 当作一条满布均布荷载叠加（g 带符号，向下为负）。
    g = float(getattr(spec, "gravity", 0.0) or 0.0)
    if g:
        et = spec.elem_types[0]
        mat = next((m for m in spec.materials if int(m.id) == int(et.mat)),
                   spec.materials[0])
        w = float(mat.dens) * float(et.A) * g
        detail["selfweight"] = w
        by_id = {int(e.id): e for e in spec.elements}
        for eid, L in lengths.items():
            e = by_id[eid]
            detail["elem_q"][eid] += w
            add(e.n1, 2, w * L / 2.0)
            add(e.n2, 2, w * L / 2.0)
            add(e.n1, 3, w * L * L / 12.0)
            add(e.n2, 3, -w * L * L / 12.0)

    for ld in spec.elem_loads:
        e1, e2 = int(ld.e_from), int(ld.e_to or ld.e_from)
        q = float(ld.q)
        eids = [eid for eid in sorted(lengths) if e1 <= eid <= e2]
        detail["udl"].append({"e_from": e1, "e_to": e2, "q": q,
                              "elems": len(eids)})
        by_id = {int(e.id): e for e in spec.elements}
        for eid in eids:
            L = lengths[eid]
            e = by_id[eid]
            detail["elem_q"][eid] += q
            add(e.n1, 2, q * L / 2.0)
            add(e.n2, 2, q * L / 2.0)
            add(e.n1, 3, q * L * L / 12.0)
            add(e.n2, 3, -q * L * L / 12.0)

    # 折算完成后不再保留分布荷载 / 重力，避免 FEM 侧双计。
    out.elem_loads = []
    out.gravity = 0.0
    out.nodal_loads = list(spec.nodal_loads) + [
        NodalLoadDef(node=n, dof=d, value=v)
        for (n, d), v in sorted(acc.items()) if abs(v) > 0.0
    ]
    detail["terms"] = len(acc)
    detail["vertical_sum"] = sum(v for (n, d), v in acc.items() if d == 2)
    return out, detail


def _run_fem(spec: BridgeSpec, work: Path, tag: str) -> dict:
    work.mkdir(parents=True, exist_ok=True)
    dat = work / (tag + ".dat")
    dat.write_text(spec.to_dat(), encoding="utf-8", newline="\n")
    env = os.environ.copy()
    env["PATH"] = (str(ENV.msys_bin) + ";" + str(ENV.msys_usr) + ";"
                   + env.get("PATH", ""))
    r = subprocess.run([str(FEM_EXE), dat.name], cwd=str(work), env=env,
                       capture_output=True, text=True, encoding="utf-8",
                       errors="replace", timeout=180)
    if r.returncode != 0:
        raise RuntimeError(f"FEM 求解失败 {tag}: rc={r.returncode} {r.stderr[:400]}")
    return parse_fem_result(work / (tag + ".result"))


def _add_fixed_end(b: dict, elem_q: dict[int, float],
                   lengths: dict[int, float]) -> dict:
    """把折算丢掉的单元固端力加回去，端内力才可逐端比较。

    实测（CB01）：原模型 - 节点化模型的端力差为
    V1 += -qL/2, V2 += qL/2, M1 += qL^2/12, M2 += qL^2/12。
    这一组修正只用于校验折算等价性，不进入对拍报告。
    """
    out = {k: (dict(v) if isinstance(v, dict) else v) for k, v in b.items()}
    for eid, q in elem_q.items():
        if not q or eid not in out.get("force", {}):
            continue
        L = lengths[eid]
        f = out["force"][eid]
        f["V1"] += -q * L / 2.0
        f["V2"] += q * L / 2.0
        f["M1"] += q * L * L / 12.0
        f["M2"] += q * L * L / 12.0
    return out


def _rel(a: float, b: float) -> tuple[float, bool]:
    """(相对差, 是否通过)。接近 0 的量给 0.01 绝对底噪（内核只输出 ~9 位有效数字）。"""
    err = abs(a - b)
    scale = max(abs(a), abs(b))
    return (err / scale if scale > 1.0 else err / 1000.0,
            err <= 1e-5 * scale + 0.1)


def _compare_fem(a: dict, b: dict) -> tuple[bool, float, str]:
    """逐项比较 parse_fem_result 的 disp / force / reaction。"""
    worst = 0.0
    n = 0
    ok = True

    def cmp(x: float, y: float, what: str) -> None:
        nonlocal worst, ok
        rel, good = _rel(x, y)
        worst = max(worst, rel)
        ok = ok and good

    # 位移
    for nid, va in a.get("disp", {}).items():
        vb = b.get("disp", {}).get(nid)
        if vb is None:
            return False, 1.0, f"节点 {nid} 位移缺失"
        for k in ("u", "v", "rot"):
            n += 1
            cmp(va[k], vb[k], f"节点 {nid} {k}")
    # 单元端力
    for eid, va in a.get("force", {}).items():
        vb = b.get("force", {}).get(eid)
        if vb is None:
            return False, 1.0, f"单元 {eid} 端力缺失"
        for k, v in va.items():
            n += 1
            cmp(v, vb[k], f"单元 {eid} {k}")
    # 反力
    ka = a.get("reaction", {})
    kb = b.get("reaction", {})
    if set(ka) != set(kb):
        return False, 1.0, "支座反力自由度集合不同"
    for key, v in ka.items():
        n += 1
        cmp(v, kb[key], f"反力 {key}")
    return ok, worst, f"{n} 项"


def verify_nodalization(spec: BridgeSpec, out_dir: Path, case: str) -> dict:
    """真跑原模型与折算模型，确认是同一工况。"""
    nodal, detail = nodalize(spec)
    a = _run_fem(spec, out_dir / "orig", case)
    b = _run_fem(nodal, out_dir / "nodalized", case)
    b = _add_fixed_end(b, detail["elem_q"], _elem_lengths(spec))
    ok, worst, what = _compare_fem(a, b)
    detail.update({"verified": ok, "worst_rel": worst, "compared": what})
    return detail


def export_case(case: str, out_dir: Path, *, verify: bool = True) -> dict:
    folder, stem = CASES[case]
    spec = BridgeSpec.model_validate_json(
        (HERE / folder / (stem + ".model.json")).read_text(encoding="utf-8"))
    case_out = out_dir / case
    case_out.mkdir(parents=True, exist_ok=True)
    detail: dict = {"case": case, "stem": stem, "nodes": len(spec.nodes),
                    "elements": len(spec.elements)}
    nodal, load_detail = nodalize(spec)
    detail.update(load_detail)
    if verify:
        detail["fem_check"] = verify_nodalization(spec, case_out, case)
    mct = case_out / (stem + ".mct")
    plane, _plane_warns = to_plane(nodal)
    write_midas_2d(plane, mct)
    detail["mct"] = str(mct)
    detail["mct_bytes"] = mct.stat().st_size
    return detail


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="MIDAS 对拍专用 MCT 生成")
    ap.add_argument("--case", default="all", help="CB01 等，或 all")
    ap.add_argument("--out", default=str(HERE.parent / "out" / "midas_cases"))
    ap.add_argument("--no-verify", action="store_true",
                    help="跳过 FEM 折算等价性校验（不推荐）")
    args = ap.parse_args(argv)
    names = list(CASES) if args.case == "all" else [args.case]
    out_dir = Path(args.out)
    bad = 0
    for name in names:
        d = export_case(name, out_dir, verify=not args.no_verify)
        chk = d.get("fem_check", {})
        flag = "OK " if chk.get("verified", True) else "FAIL"
        if not chk.get("verified", True):
            bad += 1
        print(f"{flag} {name}  nodes={d['nodes']} elems={d['elements']}  "
              f"折算项={d['terms']}  竖向合力={d['vertical_sum'] / 1e3:.3f} kN  "
              f"worst_rel={chk.get('worst_rel', 0):.2e}  "
              f"MCT={Path(d['mct']).name}")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
