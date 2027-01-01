"""fem_eigen_cable.py
====================
调 FEM-Eigen 的 `cable_solver.exe` 求解斜拉桥成桥态，并读回
`<stem>_cable.txt`（下料索长 / 成桥索力 / 预抬高 / 制造线形 / 成桥位移）。

为什么要一个独立 exe
--------------------
成桥态用到共转列式几何非线性、索垂度（弹性悬链线 + Ernst）、索长影响矩阵、
最小弯曲能量法——这些都在 C++ 内核里。Python 只做两件事：把参数拼成 .dat，
把结果解析成表。任何"在这儿也顺便算一下柔和度"的做法都会变成第二套力学。

结果字典
--------
::

    res["meta"]    = {mode, tension_method, nodes, elements, cables, dofs,
                      converged, iterations, elapsed_ms, closure_err,
                      tension_err, tension_min, tension_max, tension_sum,
                      vertical_sum, total_load, deck_load, deck_share_pct,
                      support_share, support_v_sum_kN, support_v_max_kN,
                      applied_v_kN,
                      # 仅悬索桥：
                      susp_system, H_kN, sag_m, sag_target_m, span_m, sag_ratio,
                      main_cable_segments, hanger_count, hanger_T_min_kN,
                      hanger_T_max_kN, hanger_V_sum_kN, hanger_T_sum_kN,
                      girder_N_max_kN, girder_M_max_kNm}
    res["cables"]  = [{elem, anchor, T, L0, chord, Ltarget, dL}, …]
    res["main_cable"] = [{elem, T, L0, z, chord}, …]    仅悬索桥：主缆分段
    res["hangers"] = [{elem, deck_node, T, L0, chord}, …] 仅悬索桥：吊索
    res["girder"]  = [{elem, N, My, Vz}, …]              仅悬索桥：加劲梁内力摘要
    res["girder_ends"] = [{elem, end, N, My, Vz}, …]      两种桥型：梁端内力（应力验算用）
    res["reaction"] = {(node, dof): R}                    支座反力（向上为正）
    res["camber"]  = {node: (dx, dy, dz)}     制造线形相对设计线形的偏移 m
    res["erected"] = {node: (x, y, z)}        制造线形绝对坐标
    res["u"]       = {(node, dof): 值}        成桥位移（dof 1..6）
    res["modal"]   = modal_3d 的统一结构      成桥态切线刚度上的各阶频率/周期/
                                              参与质量/节点振型（[MODAL] 段）
    res["buckling"] = buckling_3d 的统一结构  线性屈曲不适用 → ERROR 段
                                              （nonlinear_state_not_supported），
                                              不静默、不拿线弹性 λ 冒充
    res["cable_length"] = cable_length_3d 的统一结构  索长迭代 / 几何闭合逐轮过程
                                              （[LENGTH] 段；无外层迭代写 ERROR）
    res["newton"] = newton_3d 的 bundle         最终成桥态那一次共转列式内层
                                              Newton 过程（[NEWTON] 段）
    res["cable_opt"] = cable_opt_3d 的统一结构  带约束成桥目标索力优化过程
                                              （[OPT] 段；OPTIMIZE=0 写 ERROR）
    res["dat"], res["result"], res["stdout"]

用法
----
    from cable_stayed_3d import build_cable_stayed_3d
    from fem_eigen_cable import solve_cable_bridge
    m, meta = build_cable_stayed_3d(main_span=200, n_cable=12)
    res = solve_cable_bridge(m, out_dir="out/cable")
    res["cables"][0]["L0"]        # 下料索长
"""

from __future__ import annotations

import subprocess
from pathlib import Path

from buckling_3d import parse_buckling_section
from cable_length_3d import parse_cable_length_section
from cable_opt_3d import parse_cable_opt_section
from fem_eigen_export import FEM_EIGEN_DIR
from modal_3d import parse_modal_section
from newton_3d import bundle as newton_bundle
from newton_3d import parse_newton_section

EXE_CABLE_CANDIDATES = [
    (FEM_EIGEN_DIR / "build" / "cable_solver.exe") if FEM_EIGEN_DIR else None,
    (FEM_EIGEN_DIR / "build_make" / "cable_solver.exe") if FEM_EIGEN_DIR else None,
]

#: 返回码：0 收敛 / 3 未收敛但有结果 / 其他 失败
RC_CONVERGED = 0
RC_NOT_CONVERGED = 3


def cable_solver_available() -> bool:
    return any(p is not None and p.is_file() for p in EXE_CABLE_CANDIDATES)


def find_cable_solver() -> Path:
    for p in EXE_CABLE_CANDIDATES:
        if p is not None and p.is_file():
            return p
    raise FileNotFoundError(
        "未找到 FEM-Eigen 的 cable_solver.exe。"
        f"期望目录: {FEM_EIGEN_DIR}（可用环境变量 FEM_EIGEN_DIR 指定），"
        "并在该目录执行 cmake --build build --target cable_solver"
    )


def _kv(line: str) -> tuple[str, str] | None:
    if "=" not in line:
        return None
    k, v = line.split("=", 1)
    return k.strip(), v.strip()


def parse_cable_result(path: str | Path) -> dict:
    """解析 cable_solver 输出的 <stem>_cable.txt。"""
    txt = Path(path).read_text(encoding="utf-8", errors="replace").splitlines()
    meta: dict = {}
    cables: list[dict] = []
    camber: dict[int, tuple[float, float, float]] = {}
    erected: dict[int, tuple[float, float, float]] = {}
    u: dict[tuple[int, int], float] = {}
    main_cable: list[dict] = []
    hangers: list[dict] = []
    girder: list[dict] = []
    girder_ends: list[dict] = []
    girder_live: list[dict] = []
    reaction: dict[tuple[int, int], float] = {}
    shape: dict[int, tuple[float, float]] = {}
    erection: list[dict] = []
    erection_shape: dict[int, list[float]] = {}
    # 逐阶段 ANSYS 独立复算的同源输入（内核 cable_solver.cpp 输出）：
    #   [ERECTION_CHAIN] <node id> <x>  主跨主缆节点链
    #   [ERECTION_LOAD]  <stage> <q...> 每阶段吊索搬运到主缆节点的竖向荷载 N
    #   [ERECTION_FORCE] <stage> <T...> 每阶段主跨各段轴力 N
    erection_chain: list[tuple[int, float]] = []
    erection_load: dict[int, list[float]] = {}
    erection_force: dict[int, list[float]] = {}
    modal_lines: list[str] = []
    buckling_lines: list[str] = []
    length_lines: list[str] = []
    newton_lines: list[str] = []
    opt_lines: list[str] = []
    live_state_lines: list[str] = []
    has_modal_section = False
    has_buckling_section = False
    has_length_section = False
    has_newton_section = False
    has_live_state_section = False   # B-7b：默认输出无该段（LIVE_STATE=0）
    has_opt_section = False
    sec = ""
    for raw in txt:
        line = raw.strip()
        if not line:
            continue
        if line.startswith("["):
            sec = line.strip("[]").upper()
            if sec == "MODAL":
                has_modal_section = True
            elif sec == "BUCKLING":
                # 必须登记：否则 ERROR=nonlinear_state_not_supported 会
                # 被当成 [MODAL] 段的未知行，下游"没解析到"就当没这回事。
                has_buckling_section = True
            elif sec == "LENGTH":
                # 必须登记：否则 [LENGTH] 的 ERROR= 会被当成前一个段
                # 的未知行，下游"没解析到"就当没这回事。
                has_length_section = True
            elif sec == "NEWTON":
                # 同样必须登记：否则 S 行会污染 [LENGTH] 段。
                has_newton_section = True
            elif sec == "OPT":
                # [OPT] 的 I/T 行若不单独收，会落到前一个段被静默丢弃
                # （甚至被 [LENGTH] 的解析器误读成逐轮数据）。
                has_opt_section = True
            elif sec == "GIRDER_LIVE_STATE":
                # B-7b：成桥态切线刚度活载并发状态影响线。
                has_live_state_section = True
            continue
        if sec in ("", "CABLE_SOLVER"):
            if line.startswith("cable_solver"):
                continue
            # 头部一行可能有多个 kv：converged=1 iterations=6 elapsed_ms=155.7
            toks = line.split()
            if toks and toks[0] == "model":
                toks = toks[1:]
            for tok in toks:
                kv = _kv(tok)
                if not kv:
                    continue
                k, v = kv
                try:
                    meta[k] = float(v) if ("." in v or "e" in v.lower()) else int(v)
                except ValueError:
                    meta[k] = v
            continue
        parts = line.split()
        if sec == "CABLE" and len(parts) >= 7:
            cables.append({
                "elem": int(parts[0]), "anchor": int(parts[1]),
                "T": float(parts[2]), "L0": float(parts[3]),
                "chord": float(parts[4]), "Ltarget": float(parts[5]),
                "dL": float(parts[6]),
            })
        elif sec == "MAINCABLE" and len(parts) >= 4:
            main_cable.append({
                "elem": int(parts[0]), "T": float(parts[1]),
                "L0": float(parts[2]), "z": float(parts[3]),
                # 平衡态弦长（第 5 列）。旧内核只有 4 列，缺失时记 0，由
                # 调用方决定是"退回设计弦长"还是"跳过该判据"。
                "chord": float(parts[4]) if len(parts) >= 5 else 0.0,
            })
        elif sec == "HANGER" and len(parts) >= 5:
            hangers.append({
                "elem": int(parts[0]), "deck_node": int(parts[1]),
                "T": float(parts[2]), "L0": float(parts[3]), "chord": float(parts[4]),
            })
        elif sec == "GIRDER" and len(parts) >= 4:
            girder.append({
                "elem": int(parts[0]), "N": float(parts[1]),
                "My": float(parts[2]), "Vz": float(parts[3]),
            })
        elif sec == "GIRDEREND" and len(parts) >= 5:
            # 梁端内力：每端一行。应力验算只能用这一段——[GIRDER] 那一行是
            # 跨端各取绝对值最大者拼出来的，N 与 My 可能来自不同端，组合
            # 在梁上并不存在。
            girder_ends.append({
                "elem": int(parts[0]), "end": int(parts[1]),
                "N": float(parts[2]), "My": float(parts[3]), "Vz": float(parts[4]),
            })
        elif sec == "GIRDER_LIVE" and len(parts) >= 8:
            # 活载梁内力包络（成桥态切线刚度影响线）：每端一行，min/max 成对。
            # 与 [GIRDEREND] 恒载标准值配对做荷载组合。
            kv: dict[str, float] = {}
            for tok in parts[2:]:
                p = _kv(tok)
                if p:
                    kv[p[0]] = float(p[1])
            girder_live.append({
                "elem": int(parts[0]), "end": int(parts[1]),
                "NMin": kv.get("NMin", 0.0), "NMax": kv.get("NMax", 0.0),
                "MyMin": kv.get("MyMin", 0.0), "MyMax": kv.get("MyMax", 0.0),
                "VzMin": kv.get("VzMin", 0.0), "VzMax": kv.get("VzMax", 0.0),
            })
        elif sec == "REACTION" and len(parts) >= 3:
            reaction[(int(parts[0]), int(parts[1]))] = float(parts[2])
        elif sec == "CABLESHAPE" and len(parts) >= 3:
            # 找形后的主缆节点 (x, z)。绘图只能用这一份：.dat 里的坐标是
            # 建造器给的初始抛物线（边跨还是按直线插的），不是设计线形。
            shape[int(parts[0])] = (float(parts[1]), float(parts[2]))
        elif sec == "CAMBER" and len(parts) >= 4:
            camber[int(parts[0])] = (float(parts[1]), float(parts[2]), float(parts[3]))
        elif sec == "ERECTED" and len(parts) >= 4:
            erected[int(parts[0])] = (float(parts[1]), float(parts[2]), float(parts[3]))
        elif sec == "U" and len(parts) >= 3:
            u[(int(parts[0]), int(parts[1]))] = float(parts[2])
        elif sec == "ERECTION" and len(parts) >= 3:
            # 每阶段一行：<stage> <名称> H=.. sag=.. midz=.. hmin=.. hmax=..
            row: dict = {"stage": int(parts[0]), "name": parts[1]}
            for tok in parts[2:]:
                p = _kv(tok)
                if p:
                    row[p[0]] = float(p[1])
            erection.append(row)
        elif sec == "ERECTION_SHAPE" and len(parts) >= 2:
            # 每阶段一行：<stage> <主跨主缆节点高程序列>
            erection_shape[int(parts[0])] = [float(v) for v in parts[1:]]
        elif sec == "ERECTION_CHAIN" and len(parts) >= 2:
            erection_chain.append((int(parts[0]), float(parts[1])))
        elif sec == "ERECTION_LOAD" and len(parts) >= 2:
            erection_load[int(parts[0])] = [float(v) for v in parts[1:]]
        elif sec == "ERECTION_FORCE" and len(parts) >= 2:
            erection_force[int(parts[0])] = [float(v) for v in parts[1:]]
        elif sec == "MODAL":
            # 成桥态切线刚度上的模态段，与 fem_eigen_3d 共用同一个解析器。
            modal_lines.append(line)
        elif sec == "BUCKLING":
            buckling_lines.append(line)
        elif sec == "LENGTH":
            length_lines.append(line)
        elif sec == "NEWTON":
            newton_lines.append(line)
        elif sec == "OPT":
            opt_lines.append(line)
        elif sec == "GIRDER_LIVE_STATE":
            live_state_lines.append(line)

    import cable_concurrent_combo_3d
    cable_live_state = (
        cable_concurrent_combo_3d.parse_live_state_section(live_state_lines)
        if has_live_state_section else
        cable_concurrent_combo_3d.parse_live_state_section([]))

    modal = parse_modal_section(modal_lines)
    if not has_modal_section:
        modal["error"] = "no_modal_section"
    buckling = parse_buckling_section(buckling_lines)
    if not has_buckling_section:
        buckling["error"] = "no_buckling_section"
    cable_length = parse_cable_length_section(length_lines)
    if not has_length_section:
        cable_length["error"] = "no_length_section"
    newton = newton_bundle([parse_newton_section(newton_lines)],
                           "" if has_newton_section else "no_newton_section")
    cable_opt = parse_cable_opt_section(opt_lines)
    if not has_opt_section:
        cable_opt["error"] = "no_opt_section"
    return {"meta": meta, "cables": cables, "camber": camber,
            "modal": modal, "buckling": buckling,
            "cable_length": cable_length, "newton": newton,
            "cable_opt": cable_opt,
            "erected": erected, "u": u, "main_cable": main_cable,
            "hangers": hangers, "girder": girder, "girder_ends": girder_ends,
            "girder_live": girder_live, "cable_live_state": cable_live_state,
            "reaction": reaction,
            "cable_shape": shape, "erection": erection,
            "erection_shape": erection_shape,
            "erection_chain": erection_chain,
            "erection_load": erection_load,
            "erection_force": erection_force}


def _stability_standalone(model) -> bool:
    """`STABILITY=1` 且基准非 COMPLETION → 内核提前 return、只写独立稳定文件。

    `cable_solver.cpp`：STABASIS=REFERENCE（默认）→ `runStabilityMode` 直接
    return；STABASIS=STAGE → `runStageStabilityMode` 直接 return；只有
    COMPLETION 落到主链路、把 [STABILITY] 段挂在主结果文件 [END] 前。
    故 REFERENCE / STAGE 没有 `<stem>_cable.txt`，不能按「未产出结果文件」抛。
    """
    cb = getattr(model, "cable_bridge", None)
    if cb is None or not getattr(cb, "stability", False):
        return False
    basis = str(getattr(cb, "stab_basis", "") or "").upper() or "REFERENCE"
    return basis != "COMPLETION"


def _empty_cable_result(model) -> dict:
    """独立稳定模式（REFERENCE / STAGE）的最小 raw 形状（与 parse_cable_result 同键）。"""
    nodes = getattr(model, "nodes", []) or []
    elems = getattr(model, "elements", []) or []
    kinds = {t.id: str(getattr(t, "kind", "")).upper()
             for t in (getattr(model, "etypes", []) or [])}
    return {
        "meta": {"nodes": len(nodes), "elements": len(elems),
                 "cables": sum(1 for e in elems
                               if kinds.get(e.etype) == "CABLE")},
        "cables": [], "camber": {}, "modal": {}, "buckling": {},
        "cable_length": {}, "newton": None, "cable_opt": None,
        "erected": {}, "u": {}, "main_cable": [], "hangers": [],
        "girder": [], "girder_ends": [], "girder_live": [], "reaction": {},
        "cable_shape": {}, "erection": [], "erection_shape": {},
        "erection_chain": [], "erection_load": {}, "erection_force": {},
    }


def solve_cable_bridge(model, out_dir: str | Path,
                       dat_name: str = "cable.dat", timeout: int = 600) -> dict:
    """导出 .dat → 跑 cable_solver → 解析 <stem>_cable.txt。"""
    exe = find_cable_solver()
    out = Path(out_dir).resolve()
    out.mkdir(parents=True, exist_ok=True)
    dat = (out / dat_name).resolve()
    dat.write_text(model.to_dat(), encoding="utf-8")

    proc = subprocess.run([str(exe), str(dat)], capture_output=True, text=True,
                          encoding="utf-8", errors="replace",
                          cwd=str(out), timeout=timeout)
    result = dat.with_name(dat.stem + "_cable.txt")
    if proc.returncode not in (RC_CONVERGED, RC_NOT_CONVERGED):
        raise RuntimeError(
            f"cable_solver 失败 (code={proc.returncode}):\n"
            f"{proc.stdout}\n{proc.stderr}")
    if not result.is_file():
        # REFERENCE / STAGE 基准：内核提前 return，只有独立稳定文件，没有
        # 成桥态主结果文件。原先按「未产出结果文件」抛异常会把界面 stability
        # 条的默认基准（REFERENCE）整条堵死——现象是「求解失败」，实则内核
        # 算完了、`<stem>_stability.txt` 已落盘。
        if not _stability_standalone(model):
            raise RuntimeError(f"cable_solver 未产出结果文件: {result}\n{proc.stdout}")
        res = _empty_cable_result(model)
        res["dat"] = dat
        res["result"] = None
        res["stdout"] = proc.stdout
        res["returncode"] = proc.returncode
        res["stability"] = _read_stability(
            out, dat.stem,
            basis=(str(getattr(getattr(model, "cable_bridge", None),
                               "stab_basis", "") or "") or "REFERENCE"))
        res["converged"] = str((res["stability"] or {}).get("status", "")) == "ok"
        return res

    res = parse_cable_result(result)
    res["dat"] = dat
    res["result"] = result
    res["stdout"] = proc.stdout
    res["returncode"] = proc.returncode
    res["converged"] = bool(res["meta"].get("converged", 0))
    # 极值点稳定路径：三种 BASIS 的**落点不同**：
    #   REFERENCE / STAGE → 独立文件 `<stem>_stability.txt` / `_stage_stability.txt`
    #   COMPLETION        → 不提前 return，段挂在**主结果文件** `<stem>_cable.txt`
    #                       的 [END] 之前（内核 formatCompletionStabilitySection）
    # 早期这里只找独立文件，COMPLETION 基准的结果因此永远是空 dict —— 内核
    # 算了、段也写了，界面/报告却当"没请求"。现在先找独立文件，再回落到主
    # 结果文件，两条来源都带 source_file，不混口径。
    res["stability"] = _read_stability(
        out, dat.stem,
        basis=getattr(getattr(model, "cable_bridge", None), "stab_basis", "") or "",
        result_file=result)
    return res


def _read_stability_in_result(path: Path) -> dict:
    """从主结果文件里截出 ``[STABILITY]`` 段（COMPLETION 基准的唯一落点）。"""
    import stability_3d
    try:
        txt = path.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return {}
    if "[STABILITY]" not in txt:
        return {}
    got = stability_3d.parse_stability_text(txt)
    got["source_file"] = path.name
    return got


def _read_stability(out: Path, stem: str, basis: str = "",
                    result_file: Path | None = None) -> dict:
    """读稳定产物原文并解析。没有产物时返回空 dict（不是 ERROR 段）。

    文件名按 BASIS 定优先级，不按"谁先存在"：STAGE 基底写
    `<stem>_stage_stability.txt`，另两种写 `<stem>_stability.txt`。
    两种文件可能同时留在同一次求解目录里（先跑 REFERENCE 再跑 STAGE），
    先到先得会把上一次的量当成这一次的 —— 那是静默串数据。

    ``result_file`` 是 COMPLETION 基准的回落来源：该基准把段写在主结果文件
    里，不另立文件。只有独立文件都不存在时才读它，避免同一目录里两份产物
    互相覆盖口径。
    """
    import stability_3d
    if (basis or "").upper() == "STAGE":
        names = (f"{stem}_stage_stability.txt", f"{stem}_stability.txt")
    else:
        names = (f"{stem}_stability.txt", f"{stem}_stage_stability.txt")
    for name in names:
        p = out / name
        if p.is_file():
            got = stability_3d.parse_stability_text(
                p.read_text(encoding="utf-8", errors="replace"))
            got["source_file"] = name
            return got
    if result_file is not None:
        return _read_stability_in_result(Path(result_file))
    return {}


# ---------------------------------------------------------------- CLI 自检
if __name__ == "__main__":
    import sys

    sys.path.insert(0, str(Path(__file__).parent))
    from cable_stayed_3d import build_cable_stayed_3d

    if not cable_solver_available():
        print("cable_solver.exe 不可用，请先编译内核：")
        print("  cd D:/AI-work/FEM-Eigen && cmake --build build --target cable_solver")
        raise SystemExit(1)

    m, info = build_cable_stayed_3d()
    print("模型:", m.stats(), "索数:", info["n_cable_actual"])
    r = solve_cable_bridge(m, out_dir="out/p3_selfcheck", dat_name="cable.dat")
    md = r["meta"]
    print(f"收敛={r['converged']} 迭代={md.get('iterations')} 耗时={md.get('elapsed_ms')} ms")
    print(f"闭合误差 {md.get('closure_err'):.2e} m，索力 "
          f"{md.get('tension_min_kN'):.0f}~{md.get('tension_max_kN'):.0f} kN")
    print(f"索承担桥面恒载 {md.get('deck_share_pct'):.1f}%")
    print("下料索长前 3 根:", [round(c["L0"], 3) for c in r["cables"][:3]])
