"""fem_eigen_3d.py
=================
调 FEM-Eigen 3D 内核求解 ModelSpec3D，并读回 `example_3d_grillage.exe`
产出的 `<stem>_summary.txt`（阶段位移包络 + 梁内力包络 + 活载包络）。
模型含 BEAM7 时追加调用 `example_3d_report.exe`，把内核已有但 summary
不输出的第 7 自由度 φ 与双力矩 B 解析到 `raw["beam7"]`。

复用 fem_eigen_export 的内核目录探测（环境变量 FEM_EIGEN_DIR 优先，
候选目录逐一检查 build/example_3d_grillage.exe）。

用法
----
    from grillage_3d import build_box_grillage_3d
    from fem_eigen_3d import solve_3d
    m = build_box_grillage_3d()
    res = solve_3d(m, out_dir="out/grillage")
    res["disp"][(node, dof)] = (min, max)
    res["beam"][elem_id] = dict(Nmin=..., Nmax=..., MzMin=..., MzMax=...)
"""

from __future__ import annotations

import re
import subprocess
from pathlib import Path

from buckling_3d import parse_buckling_section
from fem_eigen_export import FEM_EIGEN_DIR
from modal_3d import parse_modal_section

EXE_3D_CANDIDATES = [
    (FEM_EIGEN_DIR / "build" / "example_3d_grillage.exe") if FEM_EIGEN_DIR else None,
]


def fem_eigen_3d_available() -> bool:
    return any(p is not None and p.is_file() for p in EXE_3D_CANDIDATES)


def _find_exe() -> Path:
    for p in EXE_3D_CANDIDATES:
        if p is not None and p.is_file():
            return p
    raise FileNotFoundError(
        "未找到 FEM-Eigen 3D 求解器 example_3d_grillage.exe，"
        f"期望目录: {FEM_EIGEN_DIR}（可用环境变量 FEM_EIGEN_DIR 指定）"
    )


def _clean_old_output(path: Path, label: str) -> None:
    """求解前删旧产物，避免失败时误读上一次结果。"""
    try:
        path.unlink(missing_ok=True)
    except OSError as exc:
        raise RuntimeError(
            f"无法清理旧的{label}：{path}\n{type(exc).__name__}: {exc}\n"
            "请关闭占用该文件的程序后重试。") from exc


def _as_subprocess_text(value) -> str:
    if value is None:
        return ""
    if isinstance(value, bytes):
        return value.decode("utf-8", errors="replace")
    return str(value)


def _run_solver_process(exe: Path, args: list[str], out: Path,
                        timeout: float, operation: str):
    """启动 3D 内核，并把超时/无法启动转换成可读错误。"""
    try:
        return subprocess.run(
            [str(exe), *args], capture_output=True, text=True,
            encoding="utf-8", errors="replace", cwd=str(out),
            timeout=timeout)
    except subprocess.TimeoutExpired as exc:
        detail = "\n".join(
            x for x in (_as_subprocess_text(exc.output).strip(),
                        _as_subprocess_text(exc.stderr).strip()) if x)
        raise RuntimeError(
            f"{operation}超时（{timeout:g} s），进程已终止。\n"
            f"命令：{exe} {' '.join(args)}\n"
            "请检查模型约束、引用关系和内核是否异常阻塞；若使用旧版 "
            "example_3d_grillage.exe，请重新编译最新内核。"
            + (f"\n{detail}" if detail else "")) from exc
    except OSError as exc:
        raise RuntimeError(
            f"无法启动{operation}：{exe}\n{type(exc).__name__}: {exc}") from exc


def _raise_solver_failure(operation: str, proc) -> None:
    code = proc.returncode
    crash = code < 0 or code >= 0xC0000000
    hint = ""
    if crash:
        hint = ("\n求解器进程异常终止。请确认使用最新构建的 example_3d_grillage.exe"
                "（main 已捕获异常），并检查 libwinpthread-1.dll 是否可加载。")
    raise RuntimeError(
        f"{operation}失败 (code={code}):\n{proc.stdout}\n{proc.stderr}{hint}")


def _has_beam7(model) -> bool:
    kinds = {t.id: t.kind for t in getattr(model, "etypes", [])}
    return any(kinds.get(e.etype) == "BEAM7"
               for e in getattr(model, "elements", []))


def parse_summary(path: Path) -> dict:
    """解析 <stem>_summary.txt。

    返回 {"disp": {(node,dof): (min,max)},
          "beam": {elem: {Nmin,Nmax,VyMin,…,MyMin,MyMax,MzMin,MzMax}},
          "live": {stage: (max,min)},
          "final_beam": {elem: {...}}   # 成桥态恒载内力（单一状态）
          "final_disp": {(node,dof): u} # 成桥态位移
          "live_beam": {elem: {MyMin,MyMax,VzMin,VzMax}}}  # 成桥态活载内力包络
          "modal": {...}                  # 各阶频率/周期/参与质量/节点振型
          "buckling": {...}               # 各阶线性屈曲荷载因子 λ / Pcr / 诊断

    梁内力**逐分量**解析（键名不写死）。旧版 summary 只输出 N/Mz，新版输出
    六个分量——竖向受弯的弯矩落在 My 上（纵向梁沿 X，绕局部 y 水平轴），
    只读 Mz 会得到"222 个单元内力全 0"。按 key=value 通用解析后，新旧格式
    都能读，缺的分量就是缺，不补零成"算过了"。

    `final_*` 与 `live_beam` 是荷载组合的输入：组合的两项必须来自**同一个
    构型**（成桥态），所以不能拿 `beam` 的阶段包络去乘 1.2——那份包络里
    混着"某跨还没浇完"的临时内力。
    """
    disp: dict = {}
    beam: dict = {}
    live: dict = {}
    final_beam: dict = {}
    final_disp: dict = {}
    live_beam: dict = {}
    lane_impact: dict = {}
    solver_info: dict = {}
    stage_cables: dict = {}
    stage_prestress: dict = {}
    stage_prestress_loss: dict = {}   # LOSSREF 路径的分项损失明细
    modal_lines: list[str] | None = None      # None = 内核根本没写 modal 段
    buckling_lines: list[str] | None = None   # None = 内核根本没写 buckling 段

    # 段名按**完整前缀**分派，不做子串匹配："beam force envelope" 与
    # "final stage beam force" 都含 "beam force"，用子串会串段。
    # 新段必须登记在这里：不登记的段头会留在上一个 section 里，buckling
    # 的 REF/L 行会被当成 modal 段的行收进去，污染旧段。
    sections = (
        "solver info",
        "stage displacement envelope",
        "beam force envelope",
        "final stage beam force",
        "final stage displacement",
        "stage live envelope",
        "lane impact",
        "live beam envelope",
        "stage cable tension",
        "stage prestress force",
        # 新段必须登记：不登记的段头会留在上一个 section 里，
        # STAGE/P 行会被 stage prestress force 的正则收走，污染旧段。
        "stage prestress loss",
        "stage prestress state",
        # B-6 内核主线 opt-in（*STAGE SECONDARY=1）：主/次弯矩分离段。
        # 段头必须登记，否则 STAGE# E# 行会污染上一段。
        "stage prestress secondary",
        # B-6b 内核主线 opt-in（*STAGE COUPLE=1）：组合截面协同刚度段。
        "stage section stiffness",
        # B-6d 内核主线 opt-in（*STAGE BOND=1）：粘结滑移—开裂耦合段。
        "stage bond slip",
        "modal",
        "buckling",
        # 协作体系专属段（cable_solver SYSTEM=COOP 才写）。段头必须登记，
        # 否则 [COOPERATIVE] 的 r_* 行会被上一段的正则收走，污染旧段。
        # 非协作结果文件不含本段，既有段行序与取值逐位不变。
        "cooperative",
    )
    section = ""
    re_disp = re.compile(r"^N(\d+) dof(\d+) min=(\S+) max=(\S+)$")
    re_fdisp = re.compile(r"^N(\d+) dof(\d+) u=(\S+)$")
    re_beam_id = re.compile(r"^E(\d+)\s+(.*)$")
    re_end_id = re.compile(r"^E(\d+)\s+([ij])\s+(.*)$")
    # 键名允许字母后跟数字：L0= 这类键（无应力索长）首字母后就是数字，
    # 只写 [A-Za-z]+ 会把它整条丢掉——不报错，只是字段"凭空消失"。
    # 下划线要留着：基频行是 f1_vertical= / impact_mu=。
    re_kv = re.compile(r"([A-Za-z][A-Za-z0-9_]*)=(\S+)")
    re_live = re.compile(r"^STAGE(\d+) max=(\S+) min=(\S+)$")
    re_stage_cable = re.compile(r"^STAGE(\d+)\s+E(\d+)\s+(.*)$")
    re_stage_prestress = re.compile(r"^STAGE(\d+)\s+P(\d+)\s+(.*)$")
    stage_prestress_state_lines: list[str] | None = None
    stage_prestress_secondary_lines: list[str] | None = None
    stage_section_stiffness_lines: list[str] | None = None
    stage_bond_slip_lines: list[str] | None = None

    def _beam_row(rest: str) -> dict[str, float]:
        vals: dict[str, float] = {}
        for key, raw in re_kv.findall(rest):
            try:
                vals[key] = float(raw)
            except ValueError:
                continue
        return vals

    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        line = line.strip()
        if not line:
            continue
        hit = next((s for s in sections if line.startswith(s)), None)
        if hit:
            section = hit
            if hit == "modal":
                modal_lines = []
            elif hit == "buckling":
                buckling_lines = []
            elif hit == "stage prestress state":
                stage_prestress_state_lines = []
            elif hit == "stage prestress secondary":
                stage_prestress_secondary_lines = []
            elif hit == "stage section stiffness":
                stage_section_stiffness_lines = []
            elif hit == "stage bond slip":
                stage_bond_slip_lines = []
            continue
        if section == "solver info":
            if line.startswith("fallback_reason="):
                solver_info["fallback_reason"] = line.split("=", 1)[1].strip()
            else:
                for key, raw in re_kv.findall(line):
                    try:
                        solver_info[key] = float(raw)
                    except ValueError:
                        solver_info[key] = raw
        elif section == "stage displacement envelope":
            m = re_disp.match(line)
            if m:
                disp[(int(m.group(1)), int(m.group(2)))] = (
                    float(m.group(3)), float(m.group(4)))
        elif section == "final stage displacement":
            m = re_fdisp.match(line)
            if m:
                final_disp[(int(m.group(1)), int(m.group(2)))] = float(m.group(3))
        elif section == "beam force envelope":
            m = re_beam_id.match(line)
            if m:
                vals = _beam_row(m.group(2))
                if vals:
                    beam[int(m.group(1))] = vals
        elif section in ("final stage beam force", "live beam envelope"):
            # 逐端：键为 (单元号, "i"/"j")。两端弯矩异号，外包后组合会
            # 把 i 端的恒载与 j 端的活载相加。
            m = re_end_id.match(line)
            if m:
                vals = _beam_row(m.group(3))
                if vals:
                    target = final_beam if section.startswith("final") else live_beam
                    target[(int(m.group(1)), m.group(2))] = vals
        elif section == "lane impact":
            for key, raw in re_kv.findall(line):
                try:
                    lane_impact[key] = float(raw)
                except ValueError:
                    continue
        elif section == "stage live envelope":
            m = re_live.match(line)
            if m:
                live[int(m.group(1))] = (float(m.group(2)), float(m.group(3)))
        elif section == "stage cable tension":
            # 索力是**状态量**：键为 (阶段号, 单元号)，逐阶段各一条，不累加、
            # 不做包络。施工阶段调索的成败就看 target 与 T 是否对得上。
            m = re_stage_cable.match(line)
            if m:
                vals = _beam_row(m.group(3))
                if vals:
                    stage_cables[(int(m.group(1)), int(m.group(2)))] = vals
        elif section == "stage prestress force":
            # 每阶段每束的有效预加力 Pe（束号 → P·loss）。与索力一样是
            # 状态量：键 (阶段号, 束号)，只在张拉那一阶段出现，不累加。
            m = re_stage_prestress.match(line)
            if m:
                vals = _beam_row(m.group(3))
                if vals:
                    stage_prestress[(int(m.group(1)), int(m.group(2)))] = vals
        elif section == "stage prestress loss":
            # JTG 3362-2018 §6.2 的 σl1~σl6 明细。键与 stage_prestress 同构：
            # (阶段号, 束号) → {SIGMA_CON, SL1..SL6, SPE, RATIO}。
            m = re_stage_prestress.match(line)
            if m:
                vals = _beam_row(m.group(3))
                if vals:
                    stage_prestress_loss[(int(m.group(1)), int(m.group(2)))] = vals
        elif section == "stage prestress state" and stage_prestress_state_lines is not None:
            # STAGEEVOL=1 逐阶段当前状态；行首 T<t0阶段> P<束号> 是稳定束键。
            # 具体字段与完整性由 prestress_stage_state 统一解析。
            stage_prestress_state_lines.append(line)
        elif section == "stage prestress secondary" and stage_prestress_secondary_lines is not None:
            # SECONDARY=1 主/次弯矩分离明细；具体字段与互核由
            # psc_secondary_3d.parse_secondary_section 统一处理。
            stage_prestress_secondary_lines.append(line)
        elif section == "stage section stiffness" and stage_section_stiffness_lines is not None:
            # COUPLE=1 组合截面协同刚度明细；具体字段与互核由
            # psc_section_stiffness_3d.parse_section_stiffness_section 统一处理。
            stage_section_stiffness_lines.append(line)
        elif section == "stage bond slip" and stage_bond_slip_lines is not None:
            # BOND=1 粘结滑移—开裂耦合明细；具体字段与互核由
            # psc_bond_slip_3d.parse_bond_slip_section 统一处理。
            stage_bond_slip_lines.append(line)
        elif section == "modal" and modal_lines is not None:
            # 模态段的行格式由 modal_3d.py 统一解析（与 cable_solver 共用），
            # 这里只负责收行——两个求解器不各写一套正则。
            modal_lines.append(line)
        elif section == "buckling" and buckling_lines is not None:
            buckling_lines.append(line)

    modal = parse_modal_section(modal_lines or [])
    if modal_lines is None:
        modal["error"] = "no_modal_section"
    buckling = parse_buckling_section(buckling_lines or [])
    if buckling_lines is None:
        buckling["error"] = "no_buckling_section"
    from prestress_stage_state import parse_summary_lines

    stage_prestress_state = parse_summary_lines(stage_prestress_state_lines)
    if stage_prestress_secondary_lines is None:
        stage_prestress_secondary = {}
    else:
        from psc_secondary_3d import parse_secondary_section
        stage_prestress_secondary = {
            "status": "ok",
            "rows": parse_secondary_section(stage_prestress_secondary_lines),
            "source": "stage_prestress secondary",
        }
    if stage_section_stiffness_lines is None:
        stage_section_stiffness = {}
    else:
        from psc_section_stiffness_3d import parse_section_stiffness_section
        stage_section_stiffness = {
            "status": "ok",
            "rows": parse_section_stiffness_section(stage_section_stiffness_lines),
            "source": "stage section stiffness",
        }
    if stage_bond_slip_lines is None:
        stage_bond_slip = {}
    else:
        from psc_bond_slip_3d import parse_bond_slip_section
        stage_bond_slip = {
            "status": "ok",
            "rows": parse_bond_slip_section(stage_bond_slip_lines),
            "source": "stage bond slip",
        }
    return {"disp": disp, "beam": beam, "live": live,
            "final_beam": final_beam, "final_disp": final_disp,
            "live_beam": live_beam, "lane_impact": lane_impact,
            "solver_info": solver_info,
            "stage_cables": stage_cables,
            "stage_prestress": stage_prestress,
            "stage_prestress_loss": stage_prestress_loss,
            "stage_prestress_state": stage_prestress_state,
            "stage_prestress_secondary": stage_prestress_secondary,
            "stage_section_stiffness": stage_section_stiffness,
            "stage_bond_slip": stage_bond_slip,
            "modal": modal, "buckling": buckling}


def solve_influence_surface(model, out_dir: str | Path,
                            dat_name: str = "surface.dat") -> dict:
    """导出 .dat → 调 `example_3d_influence_surface.exe` → 读回影响面。

    前置条件（缺一不可，都在 `validate_model_3d` 里预检过）：
    `ModelSpec3D.lane_surface` 非空 + 至少一个 `*INFLUENCE_3D`。

    内核每个影响目标都写**同一个** `<stem>_surface.csv`，多目标时只留最后
    一个——这里如实返回 `influences` 数量并给出 `overwritten` 标记，不假装
    拿到了全部。
    """
    import influence_surface_3d as surf3d

    exe = _find_exe_surface()
    out = Path(out_dir).resolve()
    out.mkdir(parents=True, exist_ok=True)
    dat = (out / dat_name).resolve()
    dat.write_text(model.to_dat(), encoding="utf-8")
    proc = _run_solver_process(
        exe, [str(dat)], out, 900, "FEM-Eigen 3D 影响面求解")
    if proc.returncode != 0:
        _raise_solver_failure("FEM-Eigen 3D 影响面求解", proc)
    csv = dat.with_name(dat.stem + "_surface.csv")
    if not csv.is_file():
        raise RuntimeError(f"影响面求解器未产出 surface: {csv}")
    vals = surf3d.parse_surface_csv(csv)
    y_nodes = list(model.lane_surface.y_nodes) if model.lane_surface else []
    n_inf = len(getattr(model, "influences", []) or [])
    return {
        "values": vals,
        "surface": surf3d.table(vals, y_nodes),
        "dat": dat,
        "csv": csv,
        "influences": n_inf,
        "overwritten": n_inf > 1,
        "stdout": proc.stdout,
    }


def _find_exe_surface() -> Path:
    for name in ("example_3d_influence_surface.exe",
                 "example_3d_influence_surface"):
        for p in (Path(FEM_EIGEN_DIR) / "build" / name,
                  Path.cwd() / name):
            if p.is_file():
                return p
    raise FileNotFoundError(
        "未找到 example_3d_influence_surface（影响面求解器），"
        "请先 cmake --build build --target example_3d_influence_surface")


def solve_shear3d_detail(model, out_dir: str | Path,
                         dat_name: str = "shear3d.dat") -> dict:
    """导出 .dat → 调 `example_3d_report.exe --shear3d-detail` → 读剪切明细。

    **只在模型 `shear3d=True` 时才有意义**；`shear3d=False` 时内核照样写文件，
    但内容是 ``ERROR=shear3d_disabled``（这是正常状态，不是错误，解析成
    ``status="disabled"``，不补零、不猜 φ）。

    产物是 ``<stem>.shear3d.txt``，与 ``.curvature.txt`` 同一支 exe、不同开关，
    两者互不覆盖、可同时开。
    """
    import shear3d_detail_3d as sh3

    exe = _find_exe_report()
    out = Path(out_dir).resolve()
    out.mkdir(parents=True, exist_ok=True)
    dat = (out / dat_name).resolve()
    dat.write_text(model.to_dat(), encoding="utf-8")
    txt_path = dat.with_name(dat.stem + ".shear3d.txt")
    _clean_old_output(txt_path, "剪切参数明细")
    proc = _run_solver_process(
        exe, [str(dat), "--shear3d-detail"], out, 900,
        "FEM-Eigen 3D 剪切参数求解")
    if proc.returncode != 0:
        _raise_solver_failure("FEM-Eigen 3D 剪切参数求解", proc)
    if not txt_path.is_file():
        return {"status": "no_output", "source": sh3.SOURCE,
                "stdout": proc.stdout, "dat": dat, "txt": txt_path,
                "table": None}
    parsed = sh3.parse_shear3d_txt(
        txt_path.read_text(encoding="utf-8", errors="replace"))
    return {
        **parsed,
        "table": sh3.shear_table(parsed),
        "dat": dat,
        "txt": txt_path,
        "stdout": proc.stdout,
    }


def solve_curvature_detail(model, out_dir: str | Path,
                           dat_name: str = "curvature.dat") -> dict:
    """导出 .dat → 调 `example_3d_report.exe --curvature-detail` → 读曲率明细。

    与 `solve_shear3d_detail` 同一支 exe、不同开关，产物互不覆盖。
    只在模型里真有单元带 ``K0Y/K0Z`` 时才有意义：`readModel3D` 读到无曲率
    单元就写 ``no_section``，此时返回 ``status="no_section"``，不补零、不猜 κ0。

    返回值里的 ``text`` 是产物**原文**——报告与界面都交给
    ``curvature_3d.parse_curvature_txt`` 解析，避免先算一遍再各读一份。
    """
    import curvature_3d

    exe = _find_exe_report()
    out = Path(out_dir).resolve()
    out.mkdir(parents=True, exist_ok=True)
    dat = (out / dat_name).resolve()
    dat.write_text(model.to_dat(), encoding="utf-8")
    txt_path = dat.with_name(dat.stem + ".curvature.txt")
    _clean_old_output(txt_path, "无应力曲率明细")
    proc = _run_solver_process(
        exe, [str(dat), "--curvature-detail"], out, 900,
        "FEM-Eigen 3D 无应力曲率求解")
    if proc.returncode != 0:
        _raise_solver_failure("FEM-Eigen 3D 无应力曲率求解", proc)
    if not txt_path.is_file():
        return {"status": "no_output", "source": curvature_3d.SOURCE,
                "stdout": proc.stdout, "dat": dat, "txt": txt_path, "text": ""}
    text = txt_path.read_text(encoding="utf-8", errors="replace")
    parsed = curvature_3d.parse_curvature_txt(text)
    return {"status": "ok" if parsed.get("status") == "ok" else parsed.get("status"),
            "text": text, "source": curvature_3d.SOURCE,
            "dat": dat, "txt": txt_path, "stdout": proc.stdout}


def _find_exe_report() -> Path:
    for name in ("example_3d_report.exe", "example_3d_report"):
        for p in (Path(FEM_EIGEN_DIR) / "build" / name,
                  Path.cwd() / name):
            if p.is_file():
                return p
    raise FileNotFoundError(
        "未找到 example_3d_report（3D 报告/明细器），"
        "请先 cmake --build build --target example_3d_report")


def solve_3d(model, out_dir: str | Path, dat_name: str = "model_3d.dat",
             timeout: float = 120.0) -> dict:
    """导出 .dat → 调 example_3d_grillage.exe → 读回 summary。

    模型含 BEAM7 时额外调用 example_3d_report.exe，追加
    ``beam7``（φ/双力矩解析结果）与 ``beam7_report``（报告路径）。
    返回的其余键与既有模型逐字段不变。
    """
    exe = _find_exe()
    out = Path(out_dir).resolve()
    out.mkdir(parents=True, exist_ok=True)
    dat = (out / dat_name).resolve()
    dat.write_text(model.to_dat(), encoding="utf-8")

    # exe 以 dat 路径为基准写 <stem>_summary.txt；传绝对路径保证落位
    summary = dat.with_name(dat.stem + "_summary.txt")
    _clean_old_output(summary, "3D 摘要")
    proc = _run_solver_process(
        exe, [str(dat)], out, timeout, "FEM-Eigen 3D 求解")
    if proc.returncode != 0:
        _raise_solver_failure("FEM-Eigen 3D 求解", proc)

    if not summary.is_file():
        raise RuntimeError(f"求解器未产出 summary: {summary}")
    parsed = parse_summary(summary)
    parsed["dat"] = dat
    parsed["summary"] = summary
    if _has_beam7(model):
        # grillage summary 的梁力没有 B；report 是内核已有的 7DOF/B 入口。
        from beam7_results import parse_report, report_exe

        exe7 = report_exe()
        report = dat.with_suffix(".report.txt")
        _clean_old_output(report, "BEAM7 报告")
        proc7 = _run_solver_process(
            exe7, [str(dat)], out, timeout, "FEM-Eigen BEAM7 报告器")
        if proc7.returncode != 0:
            _raise_solver_failure("FEM-Eigen BEAM7 报告器", proc7)
        if not report.is_file():
            raise RuntimeError(f"BEAM7 报告器未产出 report: {report}")
        parsed["beam7"] = parse_report(report)
        parsed["beam7_report"] = report
    return parsed


def solve_live_state_influences(
    model, out_dir: str | Path, dat_name: str = "model_3d.dat",
    timeout: float = 120.0,
) -> dict:
    """显式请求 FEM-Eigen 写出逐车道位置的六分量完整状态影响线。

    新版内核输出 N/Vy/Vz/T/My/Mz；2D 与旧版 3D 文件仅含 N/My/Vz，解析器
    均可读回，3D 命名作用组合要求六分量以免静默丢掉 Vy/T/Mz。

    该入口不改变默认 ``solve_3d`` 产物；支持线性三维成桥构型梁格中的一条或
    多条显式 ``*LANE_3D``，每条车道独立输出元数据与完整影响线。内核不自动把
    多车道相加；联合加载由调用方通过 ``live_state_concurrent`` 显式选择车道并
    计算并发应力/组合状态。返回后同步核对内核回显的车道节点链与模型一致。
    """
    from live_state_concurrent import parse_live_state_file

    exe = _find_exe()
    out = Path(out_dir).resolve()
    out.mkdir(parents=True, exist_ok=True)
    dat = (out / dat_name).resolve()
    dat.write_text(model.to_dat(), encoding="utf-8")
    txt = dat.with_name(dat.stem + "_live_state.txt")
    _clean_old_output(txt, "活载完整状态影响线")
    proc = _run_solver_process(
        exe, [str(dat), "--live-state-influence"], out, timeout,
        "FEM-Eigen 活载完整状态影响线")
    if proc.returncode != 0:
        _raise_solver_failure("FEM-Eigen 活载完整状态影响线", proc)
    if not txt.is_file():
        raise RuntimeError(f"内核未产出活载完整状态影响线：{txt}")
    data = parse_live_state_file(txt)
    model_lanes = list(getattr(model, "lanes", []) or [])
    if not model_lanes:
        raise RuntimeError("模型没有 *LANE_3D，内核不应产出活载完整状态影响线")
    if len(data.lanes) != len(model_lanes):
        raise RuntimeError(
            f"内核回显车道数 {len(data.lanes)} 与模型 {len(model_lanes)} 不一致")
    if data.basis == "linear_elastic_final_stage_lane_model":
        for idx, source_lane in enumerate(model_lanes):
            got = data.lanes.get(idx)
            if got is None:
                raise RuntimeError(f"内核结果缺少车道 L{idx}")
            want_nodes = tuple(source_lane.nodes)
            if got.nodes != want_nodes:
                if not got.nodes:
                    raise RuntimeError(
                        f"车道 L{idx} 缺少 nodes=... 节点链回显；"
                        "请使用包含显式多车道完整状态输出的 FEM-Eigen")
                raise RuntimeError(
                    f"车道 L{idx} 的节点链与输入模型不一致："
                    f"内核 {list(got.nodes)}，模型 {list(want_nodes)}")
    return {"dat": dat, "path": txt, "data": data, "stdout": proc.stdout}


# ---------------------------------------------------------------- CLI 自检
if __name__ == "__main__":
    import sys

    sys.path.insert(0, str(Path(__file__).parent))
    from grillage_3d import build_box_grillage_3d

    m = build_box_grillage_3d()
    print("模型规模:", m.stats())
    res = solve_3d(m, out_dir="out/p1_selfcheck", dat_name="grillage.dat")
    print("dat     :", res["dat"])
    print("summary :", res["summary"])
    nd = len(res["disp"])
    print(f"位移包络条目: {nd}，梁内力包络单元数: {len(res['beam'])}")
