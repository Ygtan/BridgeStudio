"""调用 3D 几何非线性施工阶段内核，读回全量平衡结果。

与 example_3d_grillage 的线性增量结果不是同一套数，不能相加，也不能互相替换。
该内核已在 `solver_3d._registry()` 注册为 `stage_nl` 内核键：界面在
`staged + nonlinear_stages`（或 3D 大跨自动判定）时由 `ModelDoc.solve()`
显式传 `kind="stage_nl"`，走统一注册表分派，不再有旁路。

B-5 C ABI v1.1 启用后，默认口径（无 --prec / --tol-tension）优先通过
`fem_eigen_c.dll` 进程内求解，与 `example_3d_stage_nl.exe` 逐字节一致；
DLL 不可用或显式设 `FEM_EIGEN_CABI_DISABLE=1` 时回退 exe。

本模块同时提供注册表所需的 `run` / `adapt` 两段式接口：
`run_stage_nl()` 只跑内核 + 解析，返回原始字典；`adapt_stage_nl()` 把
原始字典填进调用方已构造好的 `SolveResult`。`as_solve_result()` /
`solve_staged_result()` 保留为旧调用方的兼容包装。
"""

from __future__ import annotations

import os
import subprocess
from dataclasses import fields
from pathlib import Path

import fem_eigen_cabi as CABI
from fem_eigen_export import FEM_EIGEN_DIR
from newton_3d import bundle as newton_bundle
from newton_3d import parse_newton_section
from result_3d import SolveResult


def find_stage_nl_exe() -> Path:
    if FEM_EIGEN_DIR is None:
        raise FileNotFoundError("未设置 FEM_EIGEN_DIR")
    path = FEM_EIGEN_DIR / "build" / "example_3d_stage_nl.exe"
    if not path.is_file():
        raise FileNotFoundError(
            f"未找到 {path}。请在 FEM-Eigen 里编译 example_3d_stage_nl")
    return path


def find_stage_backward_exe() -> Path:
    """倒拆入口（opt-in）：原有正装 exe 不动，倒拆是独立可执行文件。"""
    if FEM_EIGEN_DIR is None:
        raise FileNotFoundError("未设置 FEM_EIGEN_DIR")
    path = FEM_EIGEN_DIR / "build" / "example_3d_stage_backward.exe"
    if not path.is_file():
        raise FileNotFoundError(
            f"未找到 {path}。请在 FEM-Eigen 里编译 example_3d_stage_backward")
    return path


def stage_backward_available() -> bool:
    """注册表 `available` 钩子：只做存在性判断，不抛异常。"""
    try:
        return find_stage_backward_exe().is_file()
    except Exception:                       # noqa: BLE001
        return False


def parse_backward(text: str) -> list[dict]:
    """解析 `.backward*.txt`：**顺序是倒的，首项为成桥态**。

    与 `parse_nlstage` 分开写而不是复用：倒拆没有 `converged=` 标记，
    也没有 `[NEWTON]` 段；套用正装解析器会把每个阶段判成未收敛、并给
    每条结果挂上 `no_newton_section` 的假错误。
    """
    stages: list[dict] = []
    cur: dict | None = None
    section = ""
    for raw in text.splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        if line.startswith("STAGE ") and "=" not in line.split()[1]:
            parts = line.split()
            ndof = 0
            for tok in parts[2:]:
                if tok.startswith("ndof="):
                    try:
                        ndof = int(tok.split("=", 1)[1])
                    except ValueError:
                        ndof = 0
            cur = {"id": int(parts[1]), "converged": True, "u": {},
                   "cables": {}, "beams": {}, "ndof": ndof, "backward": True,
                   "newton": {}}
            stages.append(cur)
            section = ""
            continue
        if line == "[U]":
            section = "U"
            continue
        if line == "[CABLE]":
            section = "CABLE"
            continue
        if line.startswith("["):
            section = ""
            continue
        if cur is None:
            continue
        t = line.split()
        try:
            if section == "U" and len(t) >= 3:
                cur["u"][(int(t[0]), int(t[1]))] = float(t[2])
            elif section == "CABLE" and len(t) >= 3:
                eid = int(t[0])
                cur["cables"][eid] = {
                    "T": float(t[1]), "L0": float(t[2]),
                    "target": 0.0, "dev": 0.0, "Tdes": 0.0, "devDes": 0.0,
                }
        except ValueError:
            pass
    return stages


def stage_nl_available() -> bool:
    """注册表 `available` 钩子：只做存在性判断，不抛异常。"""
    try:
        return find_stage_nl_exe().is_file()
    except Exception:                       # noqa: BLE001
        return False


def parse_nlstage(text: str) -> list[dict]:
    """每个阶段：converged、位移 {(node, dof): u}、索力、内层 Newton 过程。"""
    stages: list[dict] = []
    cur: dict | None = None
    section = ""

    def finalize(row: dict) -> None:
        lines = row.pop("_newton", [])
        tr = parse_newton_section(lines)
        if not lines:
            tr["error"] = "no_newton_section"
        row["newton"] = tr

    for raw in text.splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        if line.startswith("STAGE "):
            # STAGE=<id> 是 [NEWTON] 段内的字段行，不是阶段头；阶段头形如
            # "STAGE 3 converged=1 ndof=..."，靠空格后的编号区分。
            if "=" in line.split()[0]:
                continue
            if cur is not None and "_newton" in cur:
                finalize(cur)
            parts = line.split()
            cur = {
                "id": int(parts[1]),
                "converged": "converged=1" in line,
                "u": {},
                "cables": {},
                "beams": {},
                "prestress_state": [],
                "_newton": [],
            }
            stages.append(cur)
            section = ""
            continue
        if line == "[U]":
            section = "U"
            continue
        if line == "[CABLE]":
            section = "CABLE"
            continue
        if line == "[BEAM]":
            section = "BEAM"
            continue
        if line == "[NEWTON]":
            # 每阶段一段；必须登记，否则 S 行会被前面的 BEAM 段误读。
            section = "NEWTON"
            continue
        if line == "[PRESTRESSSTATE]":
            # STAGEEVOL=1 逐阶段当前状态；不能留在 BEAM 段里按梁端内力解析。
            section = "PRESTRESSSTATE"
            continue
        if line == "[ENDSTAGE]":
            if cur is not None:
                finalize(cur)
            section = ""
            continue
        if line.startswith("["):
            section = ""
            continue
        if cur is None:
            continue
        if section == "NEWTON":
            cur["_newton"].append(line)
            continue
        if section == "PRESTRESSSTATE":
            cur["prestress_state"].append(line)
            continue
        bits = line.split()
        if section == "U" and len(bits) >= 3:
            cur["u"][(int(bits[0]), int(bits[1]))] = float(bits[2])
        elif section == "CABLE" and len(bits) >= 3:
            cur["cables"][int(bits[0])] = {"T": float(bits[1]), "L0": float(bits[2])}
        elif section == "BEAM" and len(bits) >= 8:
            eid, end = int(bits[0]), int(bits[1])
            cur["beams"].setdefault(eid, {})[end] = {
                "N": float(bits[2]), "Vy": float(bits[3]), "Vz": float(bits[4]),
                "T": float(bits[5]), "My": float(bits[6]), "Mz": float(bits[7]),
            }
    return stages


def parse_nl_live(text: str) -> tuple[dict, dict, dict]:
    """无索模型在阶段结果后面附带的活载包络。格式与线性内核相同。"""
    lane_impact: dict = {}
    live_beam: dict = {}
    live: dict = {}
    section = ""
    for raw in text.splitlines():
        line = raw.strip()
        if line == "lane impact":
            section = "impact"
            continue
        if line == "live beam envelope":
            section = "beam"
            continue
        if line == "stage live envelope":
            section = "disp"
            continue
        if line.startswith("STAGE ") or line.startswith("["):
            section = ""
            continue
        if section == "impact":
            for key, val in _kv(line).items():
                lane_impact[key] = val
        elif section == "beam":
            bits = line.split(None, 2)
            if len(bits) >= 3 and bits[0].startswith("E") and bits[1] in ("i", "j"):
                live_beam[(int(bits[0][1:]), bits[1])] = _kv(bits[2])
        elif section == "disp" and line.startswith("STAGE"):
            # 已在上面被 STAGE 前缀清掉；位移行是 STAGE<id> max= min=
            pass
        elif section == "disp":
            pass
    # 位移行以 STAGE 开头，上面的前缀判断会把它清掉。再扫一遍。
    import re
    for raw in text.splitlines():
        m = re.match(r"STAGE(\d+) max=(\S+) min=(\S+)", raw.strip())
        if m and "converged=" not in raw:
            live[int(m.group(1))] = (float(m.group(2)), float(m.group(3)))
    return lane_impact, live_beam, live


def _kv(text: str) -> dict[str, float]:
    import re
    out: dict[str, float] = {}
    for key, raw in re.findall(r"([A-Za-z][A-Za-z0-9_]*)=(\S+)", text):
        try:
            out[key] = float(raw)
        except ValueError:
            continue
    return out


def _run_exe(model, out_dir: str | Path, dat_name: str,
             timeout: int, *, prec: int | None = None,
             tol_tension: float | None = None) -> tuple[Path, list[dict]]:
    """写 .dat → 起 exe → 解析，返回 (dat 绝对路径, 各阶段原始行)。

    注册表 `run` 钩子与旧的 `solve_stages_nonlinear()` 共用这一条路径，
    避免「界面走一条、脚本走另一条」导致两份 .dat / 两份结果口径分叉。

    `prec` / `tol_tension` 是**opt-in**，默认 None 表示不加开关、走历史口径
    （结果文件 6 位有效数字、`TENSION=` 外层容差 1e-4），此时输出与既有
    归档逐字节一致。要读 1e-9 m 级位移（反演/灵敏度）才显式传 `prec=17`；
    要收紧调索才传 `tol_tension=1e-8`。两者互不依赖：只加 `prec` 只是把
    同样的数打印得更长，只加 `tol_tension` 会改变解但看不出来。
    """
    exe = find_stage_nl_exe()
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    dat = (out / dat_name).resolve()
    dat.write_text(model.to_dat(compact=False), encoding="utf-8")
    args = [str(exe), str(dat)]
    if prec is not None:
        args.append(f"--prec={int(prec)}")
    if tol_tension is not None:
        args.append(f"--tol-tension={float(tol_tension):.12g}")
    # 内核 exe 的提示信息是 GBK 中文；`text=True` 在 UTF-8 模式（PYTHONUTF8=1
    # 或 -X utf8）下会按 utf-8 解码，直接抛 UnicodeDecodeError 到 reader thread，
    # 结果是"程序看着跑完了但 proc.stdout 是空的"。显式给编码 + errors="replace"
    # 没有任何成功路径的副作用（成功时不读 stdout）。
    proc = subprocess.run(args, capture_output=True, text=True,
                          encoding="utf-8", errors="replace",
                          cwd=str(out.resolve()), timeout=timeout)
    if proc.returncode != 0:
        raise RuntimeError(
            f"example_3d_stage_nl 失败 (code={proc.returncode}):\n"
            f"{proc.stdout}\n{proc.stderr}")
    result = Path(str(dat) + ".nlstage.txt")
    if not result.is_file():
        raise RuntimeError(f"未找到结果文件 {result}\n{proc.stdout}")
    return dat, parse_nlstage(result.read_text(encoding="utf-8"))


def _run_cabi(model, out_dir: str | Path, dat_name: str) -> tuple[Path, list[dict], dict]:
    """默认口径下走 fem_eigen_c.dll 进程内求解，与 exe 输出逐字节一致。

    未收敛阶段（C ABI 返回 ERR_SOLVE）时：内核**已写出** `.nlstage.txt`
    与诊断（B-5 契约「未收敛仍写出」），照常回读结果并在诊断里如实登记
    `converged=false`——与 exe 口径「未收敛仍写出、由调用方回读」语义对齐，
    不把未收敛抛成异常让下游无法取到部分平衡结果（不可达目标回读探针
    依赖该语义）。
    """
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    dat = (out / dat_name).resolve()
    dat.write_text(model.to_dat(compact=False), encoding="utf-8")
    diag: dict = {}
    result = Path(str(dat) + ".nlstage.txt")
    try:
        r = CABI.FemEigenCAbi().solve_3d_nonlinear(dat)
        diag = r["diagnostics"]
    except CABI.CAbiError as exc:
        if not result.is_file():
            raise
        diag = dict(getattr(exc, "diagnostics", None) or {})
        diag["converged"] = False
        diag["not_converged_note"] = str(exc.native_error or exc)
    return dat, parse_nlstage(result.read_text(encoding="utf-8")), diag


def _solve(model, out_dir: str | Path, dat_name: str,
           timeout: int, *, prec: int | None = None,
           tol_tension: float | None = None) -> tuple[Path, list[dict], str, dict]:
    """统一求解入口：默认口径优先 C ABI，显式精度/调索容差或禁用时回退 exe。"""
    disable = os.environ.get("FEM_EIGEN_CABI_DISABLE", "").strip().lower()
    if (prec is None and tol_tension is None and disable not in ("1", "true", "yes")
            and CABI.cabi_available()):
        dat, rows, diag = _run_cabi(model, out_dir, dat_name)
        return dat, rows, "fem_eigen_c.dll (C ABI v1)", diag
    dat, rows = _run_exe(model, out_dir, dat_name, timeout,
                         prec=prec, tol_tension=tol_tension)
    return dat, rows, "example_3d_stage_nl.exe", {}


def solve_stages_nonlinear(model, out_dir: str | Path,
                           dat_name: str = "stage_nl.dat",
                           timeout: int = 180, *,
                           prec: int | None = None,
                           tol_tension: float | None = None) -> list[dict]:
    """写出 .dat 并求解。返回各阶段的全量平衡结果。

    `prec` / `tol_tension` 见 `_run_exe`：默认 None，历史口径不变。
    """
    _, rows, _, _ = _solve(model, out_dir, dat_name, timeout,
                           prec=prec, tol_tension=tol_tension)
    return rows


def run_stage_nl(model, out_dir: str | Path, dat_name: str,
                 timeout: int = 600) -> dict:
    """`solver_3d.SolverSpec.run` 钩子：跑非线性内核 + 解析，返回原始字典。

    `dat` 是注册表 `solve()` 回读 `.dat` 文本用的键，必须有。
    """
    dat, rows, solver, diag = _solve(model, out_dir, dat_name, timeout)
    return {"dat": str(dat), "rows": rows, "solver": solver,
            "cabi_diagnostics": diag}


def run_stage_backward(model, out_dir: str | Path, dat_name: str, *,
                       nonlinear: bool = True, timeout: int = 1800,
                       prec: int | None = None) -> dict:
    """`solver_3d.SolverSpec.run` 钩子：跑倒拆 exe + 解析，返回原始字典。

    返回里带 `backward: True`，适配器据此把**首项**当成桥态（正装取末项）。
    这是最容易搞反的地方：倒拆输出按阶段号递减，`rows[-1]` 是初始态，
    看起来"位移全是 0"。

    `prec` 同正装：默认 None 不加开关，历史口径；要读 1e-9 m 级位移才传 17。
    """
    exe = find_stage_backward_exe()
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    dat = out / dat_name
    dat.write_text(model.to_dat(), encoding="utf-8")
    suffix = ".backward_nl.txt" if nonlinear else ".backward.txt"
    result = Path(str(dat) + suffix)
    result.unlink(missing_ok=True)          # 防读到上一次残留
    args = [str(exe), dat.name] + (["--nl"] if nonlinear else [])
    if prec is not None:
        args.append(f"--prec={int(prec)}")
    p = subprocess.run(args, cwd=str(out), capture_output=True, text=True,
                       encoding="utf-8", errors="replace", timeout=timeout)
    if p.returncode != 0:
        raise RuntimeError(
            f"倒拆失败（exit={p.returncode}）：{p.stderr.strip()[:300]}")
    if not result.is_file():
        raise RuntimeError(f"倒拆没有产出 {result.name}")
    rows = parse_backward(result.read_text(encoding="utf-8"))
    return {"dat": str(dat), "rows": rows, "solver": exe.name, "backward": True}


def as_solve_result(model, rows: list[dict], *, dat_path: Path,
                    backward: bool = False) -> SolveResult:
    """把非线性阶段结果收成界面用的 SolveResult。

    梁端内力取最后一个阶段。位移包络是各阶段全量位移的最小和最大，
    不是线性增量的包络。无索时活载包络与线性内核相同；有索时不输出。
    """
    dat_path = Path(dat_path)
    text = dat_path.read_text(encoding="utf-8") if dat_path.is_file() else ""
    env: dict[tuple[int, int], tuple[float, float]] = {}
    for row in rows:
        for key, u in row["u"].items():
            lo, hi = env.get(key, (u, u))
            env[key] = (min(lo, u), max(hi, u))
    # 倒拆顺序是逆的：首项才是成桥态。取末项会拿到初始态（位移接近 0）。
    final = dict(rows[0]["u"]) if (backward and rows) else (
        dict(rows[-1]["u"]) if rows else {})
    girder_ends: dict[tuple[int, int], dict[str, float]] = {}
    final_beam: dict[tuple[int, str], dict[str, float]] = {}
    beam_row = (rows[0] if backward else rows[-1]) if rows else None
    if beam_row:
        for eid, ends in beam_row.get("beams", {}).items():
            for end, name in ((1, "i"), (2, "j")):
                src = ends.get(end)
                if not src:
                    continue
                force = {"N": src["N"], "My": src["My"], "Vz": src["Vz"]}
                girder_ends[(eid, end)] = dict(force)
                final_beam[(eid, name)] = {
                    "N": src["N"], "My": src["My"], "Vz": src["Vz"],
                    "Nmin": src["N"], "Nmax": src["N"],
                    "MyMin": src["My"], "MyMax": src["My"],
                    "VzMin": src["Vz"], "VzMax": src["Vz"],
                }
    tdes: dict[int, float] = {}
    stage_cables: dict[tuple[int, int], dict[str, float]] = {}
    stage_list = list(reversed(model.stages)) if backward else list(model.stages)
    for stage, row in zip(stage_list, rows):
        for eid, target in stage.tensions.items():
            tdes[int(eid)] = float(target)
        for eid, cab in row["cables"].items():
            T = float(cab["T"])
            des = tdes.get(int(eid), 0.0)
            stage_cables[(int(stage.id), int(eid))] = {
                "T": T,
                "L0": float(cab["L0"]),
                "target": float(stage.tensions.get(eid, des)),
                "dev": abs(T - des) / des if des else 0.0,
                "Tdes": des,
                "devDes": abs(T - des) / des if des else 0.0,
            }
    sibling = Path(str(dat_path) + ".nlstage.txt")
    nl_text = sibling.read_text(encoding="utf-8", errors="replace") if sibling.is_file() else ""
    lane_impact, live_beam, live = parse_nl_live(nl_text)
    has_cable = any(getattr(t, "kind", "") == "CABLE"
                    for t in getattr(model, "etypes", []) or [])
    stats = model.stats() if hasattr(model, "stats") else {}
    meta = {}
    if lane_impact.get("f1_vertical"):
        meta = {
            "f1_vertical": float(lane_impact["f1_vertical"]),
            "impact_mu": float(lane_impact.get("impact_mu") or 0.0),
            "impact_factor": float(lane_impact.get("impact_factor") or 1.0),
        }
    res = SolveResult(
        kind="grillage3d",
        title=str(getattr(model, "title", "") or ""),
        solver="example_3d_stage_nl.exe",
        dat_text=text,
        dat_path=str(dat_path),
        ok=all(r["converged"] for r in rows) if rows else False,
        converged=all(r["converged"] for r in rows) if rows else False,
        stats=dict(stats),
        disp=env,
        final_disp=final,
        stage_cables=stage_cables,
        girder_ends=girder_ends,
        final_beam=final_beam,
        live_beam=live_beam,
        live=live,
        meta=meta,
        # 每阶段一段内层 Newton 过程；旧内核的 error trace 也保留，
        # 由结果层写明"未输出"而不是静默跳过。
        newton=newton_bundle([r["newton"] for r in rows if r.get("newton")]),
    )
    state_lines = [line for r in rows for line in (r.get("prestress_state") or [])]
    if state_lines:
        import prestress_stage_state as _pss
        res.stage_prestress_state = _pss.parse_rows(
            state_lines, source=_pss.SOURCE_STAGE_NL,
            basis=_pss.BASIS_3D)
    note = (
        "本结果来自非线性施工阶段：每个阶段在当前已激活结构上做全量平衡，"
        "索力由无应力索长迭代命中。位移不能按线性阶段的增量相加。"
        "梁端内力取最后一个阶段的全量平衡，不是各阶段增量之和。"
        "预应力按等效荷载留在张拉之后的每个阶段里，本结果不单独列出束力。"
    )
    tangent_live = "basis=tangent" in nl_text
    if live_beam and tangent_live:
        note += "末阶段活载弯矩在收敛构形的切线刚度上计算。有索时不用参考几何上的线弹性影响线。"
    elif live_beam:
        note += "无索单元的活载内力包络与线性阶段内核相同，弯矩乘 1+μ、挠度不计冲击。"
    elif live or meta:
        note += "末阶段活载在收敛构形的切线刚度上计算，冲击系数用同一套切线的竖向基频。"
    elif has_cable:
        note += "有索的非线性阶段还不输出活载包络：那需要成桥态切线刚度，不能用参考几何上的线弹性影响线。"
    else:
        note += "本模型没有车道，没有活载包络。"
    res.diagnostics.append(note)
    if any(float(getattr(s, "time", 0.0) or 0.0) > 0.0
           for s in getattr(model, "stages", []) or []):
        from result_3d import stage_time_effect_note
        res.diagnostics.append(stage_time_effect_note(model, res.solver))
    return res


def adapt_stage_nl(model, raw: dict, res: SolveResult) -> None:
    """`solver_3d.SolverSpec.adapt` 钩子：把原始字典填进已构造的 SolveResult。

    `as_solve_result()` 是唯一的结果装配真源，这里按 dataclass 字段逐个搬运，
    不另写一份装配逻辑。注册表 `solve()` 预先写入的 `kind`（由
    `SolverSpec.result_kind` 决定，保持 grillage3d 以免界面把结果藏起来）
    必须保留，不能被搬运覆盖。
    """
    tmp = as_solve_result(model, list(raw.get("rows") or []),
                          dat_path=Path(raw["dat"]),
                          backward=bool(raw.get("backward")))
    keep_kind = res.kind
    for f in fields(SolveResult):
        setattr(res, f.name, getattr(tmp, f.name))
    res.kind = keep_kind
    diag = raw.get("cabi_diagnostics") or {}
    if diag:
        # 保留 "stage_nl" 语义标记（result_3d 的非线性徐变/收缩口径依赖它），
        # 同时如实披露实际执行后端与 Newton 收敛量，不冒充起子进程。
        res.solver = "stage_nl (fem_eigen_c.dll C ABI v1)"
        res.meta["solver_backend"] = "fem_eigen_c.dll (C ABI v1)"
        res.meta["solver_source"] = "c_abi"
        res.meta["solver_residual"] = diag.get("residual_worst")
        res.meta["solver_elapsed_ms"] = diag.get("elapsed_ms")


def solve_staged_result(model, out_dir: str | Path,
                        dat_name: str = "stage_nl.dat",
                        timeout: int = 600) -> SolveResult:
    """兼容包装：和注册表走同一条 `run` / `adapt` 链路。"""
    raw = run_stage_nl(model, out_dir, dat_name, timeout=timeout)
    res = SolveResult(kind="grillage3d", solver=raw["solver"])
    adapt_stage_nl(model, raw, res)
    return res
