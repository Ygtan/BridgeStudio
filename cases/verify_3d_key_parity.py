"""3D 段内键位级对账：内核 `readModel3D` / `cable_solver::readCfg` 能读的**每一个键**，
前处理是否真能触达 —— 以及触达后是否真的生效。

这份守卫补的是 ENGINEERING_STATUS 第 58 条里如实登记的三面之一：
之前的 3D 契约守卫（`verify_3d_contract_gaps.py`）只做到**段级**，
段内键位靠人工看，`*CABLE_BRIDGE` 的 28 个键因此长期缺入口 ——
算例脚本只能手拼文本行注入 .dat（`ansys_bridge_limit_point.STAB_KEYS` 即此）。

口径（三条都不可放松）：
1. **键清单必须从内核源码现扫**，不许维护一份静态清单：内核加键，
   这里就该跟着红。扫描面是 `readModel3D`（fem_3d.hpp）与
   `readCfg`（cable_solver.cpp），两者是 3D 模型的全部读入面。
2. **「能触达」三重可验证**：映射表声明了字段 → 字段真在类上 →
   `model_spec_3d.py` 源码里真出现该键字面量（写出侧）。
3. **语义不靠猜**：每个真跑锚点都先把内核行为读出来（参考荷载取自哪、
   哪条分支消费某键），再写判据。三种 STABASIS 的参考荷载来源**不同**，
   `*STABILITY_LOAD` 在 REFERENCE 分支上根本没被读 —— 这条差点写反。

用法：
    python cases/verify_3d_key_parity.py
"""
from __future__ import annotations

import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import model_spec_3d as ms  # noqa: E402
from model_spec_3d import (  # noqa: E402
    Boundary3D, CableBridge3D, Element3D, ElemTypeDef3D, Material3D,
    ModelSpec3D, NodalLoad3D, Node3D, RealConst3D, Stage3D, fmt,
    validate_model_3d)

FEM = ROOT.parent / "FEM-Eigen"  # 双仓并排检出（2026-12-28 去硬编码绝对路径）
OUT = Path(__file__).resolve().parent
TMP = Path(tempfile.mkdtemp(prefix="keyparity_"))

PASS: list[str] = []
FAIL: list[str] = []
SKIP: list[str] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    (PASS if ok else FAIL).append(name)
    print(("  PASS  " if ok else "  FAIL  ") + name + (f"  [{detail}]" if detail else ""))


def skip(name: str, why: str) -> None:
    SKIP.append(name)
    print(f"  SKIP  {name}  [{why}]")


# ---------------------------------------------------------------- 内核键扫描
def _slice(path: Path, start_pat: str, end_marker: str) -> str:
    """截取一个函数体：从 start_pat 所在行到其后的第一个列首 `}`。"""
    lines = path.read_text(encoding="utf-8", errors="replace").splitlines()
    i = next(k for k, ln in enumerate(lines) if re.search(start_pat, ln))
    depth = 0
    for j in range(i, len(lines)):
        depth += lines[j].count("{") - lines[j].count("}")
        if j > i and depth <= 0 and lines[j].strip() == end_marker:
            return "\n".join(lines[i:j + 1])
    raise RuntimeError(f"没找到 {start_pat} 的函数体结尾")


def _norm_sec(name: str) -> str:
    """段名归一：带索面序号的段合并到族名，`*X` 与 `X*` 后缀保留其语义。"""
    n = name
    star = n.endswith("*")
    base = n[:-1] if star else n
    # 悬索桥三个段族：精确名与 _PLANE_n 变体是同一组键，归到一个族名下。
    if base == "SUSP_BRIDGE" or base.startswith("SUSP_BRIDGE_PLANE_"):
        return "SUSP_BRIDGE*"
    for fam in ("MAINCABLE", "HANGER"):
        if base == fam or base.startswith(fam + "_"):
            return fam + "*"
    return base + ("*" if star else "")


def _blocks(body: str, heads: list[tuple[str, str]]) -> list[tuple[str, str]]:
    """按段头位置把函数体切块，返回 [(段名, 块内文本)]。

    位置回推（"往前找最近的段头"）在 if/else-if 链里会被同一行内的多个
    段头弄错，所以改成先定位全部段头、再按位置切块 —— 每块属于谁没有歧义。
    """
    marks: list[tuple[int, str]] = []
    for pat, suffix in heads:
        for m in re.finditer(pat, body):
            marks.append((m.start(), _norm_sec(m.group(1) + suffix)))
    marks.sort()
    out = []
    for i, (pos, name) in enumerate(marks):
        end = marks[i + 1][0] if i + 1 < len(marks) else len(body)
        out.append((name, body[pos:end]))
    return out


_3D_HEADS = [
    (r'section\s*==\s*"\*([A-Z0-9_]+)"', ""),
    (r'section\.rfind\("\*([A-Z_]+)",\s*0\)', "*"),
]
_CFG_HEADS = [
    (r'sec\s*==\s*"([A-Z0-9_]+)"', ""),
    (r'sec\.rfind\("([A-Z_]+)",\s*0\)', "*"),
]


def scan_3d_reader() -> dict[str, set[str]]:
    """readModel3D：段 -> 段内键集合（空集表示该段只收位置参数）。"""
    body = _slice(FEM / "include" / "fem" / "fem_3d_input.hpp",  # 2026-12-28 拆分后 readModel3D 在此
                  r"inline Model3D readModel3D\(", "}")
    secs: dict[str, set[str]] = {}
    for name, blk in _blocks(body, _3D_HEADS):
        if not name:
            continue
        keys = secs.setdefault(name, set())
        for m in re.finditer(r'kv\.rfind\("([A-Z0-9_]+)=",\s*0\)', blk):
            keys.add(m.group(1))
    # *PRESTRESS_LOSS 走共用解析器，键在 prestress_loss.hpp
    if "PRESTRESS_LOSS" in secs:
        pl = (FEM / "include" / "fem" / "prestress_loss.hpp").read_text(encoding="utf-8", errors="replace")
        for m in re.finditer(r'p\.find\("([A-Z0-9_]+)"\)', pl):
            secs["PRESTRESS_LOSS"].add(m.group(1))
        for m in re.finditer(r'g\("([A-Z0-9_]+)",', pl):
            secs["PRESTRESS_LOSS"].add(m.group(1))
    # *SHEAR3D 的 token 走 lambda（ENABLE=1/0 与裸 1/0/ON/OFF/YES/NO）
    if "SHEAR3D" in secs:
        for m in re.finditer(r'tok\s*==\s*"([A-Z0-9_]+)=', body):
            secs["SHEAR3D"].add(m.group(1))
    return secs


def scan_cable_cfg() -> dict[str, set[str]]:
    """cable_solver::readCfg：扩展段 -> 键集合。"""
    body = _slice(FEM / "apps" / "cable_solver.cpp", r"^Cfg readCfg\(", "}")
    secs: dict[str, set[str]] = {}
    for name, blk in _blocks(body, _CFG_HEADS):
        if not name:
            continue
        keys = secs.setdefault(name, set())
        for m in re.finditer(r'key\s*==\s*"([A-Z0-9_]+)"', blk):
            keys.add(m.group(1))
        for m in re.finditer(r'kv\.rfind\("([A-Z0-9_]+)=",\s*0\)', blk):
            keys.add(m.group(1))
    return secs


# ------------------------------------------------- 映射表：内核键 -> 前处理字段
# 值：("类名", "字段名") 可触达；("!", "理由") 明确不提供（内核别名/位置参数）。
# 位置参数段（*NODE / *CLOAD / *CE / *STABILITY_LOAD 等）键集为空，无需映射。
R = "RealConst3D"
CB = "CableBridge3D"
MAP3D: dict[tuple[str, str], tuple[str, str]] = {
    # ---- *R（27 键，全部有字段）----
    **{("R", k): (R, k) for k in (
        "A", "IY", "IZ", "J", "G", "ADDMASS", "ISTRN", "WT", "WB", "WY",
        "WTORS", "IW", "ASY", "ASZ", "KY", "KZ", "K", "W", "L0", "HTH",
        "ALPHA", "H", "MATKIND", "MATFY", "MATFT", "MATNFY", "MATNFZ")},
    # ---- *MP ----
    ("MP", "E"): ("Material3D", "E"),
    ("MP", "DENS"): ("Material3D", "dens"),
    ("MP", "DENSITY"): ("!", "DENS 的别名，前处理统一写 DENS"),
    # ---- *STAGE ----
    ("STAGE", "ACTIVE"): ("Stage3D", "activate"),
    ("STAGE", "DEACTIVE"): ("Stage3D", "deactivate"),
    ("STAGE", "DPHI"): ("Stage3D", "creep_dphi"),
    ("STAGE", "TIME"): ("Stage3D", "time"),
    ("STAGE", "CE"): ("Stage3D", "ce_constants"),
    ("STAGE", "TENSION"): ("Stage3D", "tensions"),
    ("STAGE", "L0"): ("Stage3D", "unstrained"),
    ("STAGE", "PRESTRESS"): ("Stage3D", "prestress"),
    ("STAGE", "PRESTRESS_OFF"): ("Stage3D", "prestress_release"),
    ("STAGE", "PRESTRESS_ON"): ("Stage3D", "prestress_reactivate"),
    # ---- *STAGE B-6/b/d 组合截面、主次弯矩与粘结滑移键 ----
    ("STAGE", "SECONDARY"): ("Stage3D", "secondary"),
    ("STAGE", "COUPLE"): ("Stage3D", "couple"),
    ("STAGE", "BOND"): ("Stage3D", "bond"),
    ("STAGE", "BONDL"): ("Stage3D", "bond_l"),
    ("STAGE", "BONDS0"): ("Stage3D", "bond_s0"),
    ("STAGE", "BONDSU"): ("Stage3D", "bond_su"),
    ("STAGE", "CRACKHIST"): ("Stage3D", "crack_hist"),
    # ---- *STAGE_LOAD 的键 ----
    ("STAGE_LOAD", "NODE"): ("NodalLoad3D", "node"),
    ("STAGE_LOAD", "DOF"): ("NodalLoad3D", "dof"),
    ("STAGE_LOAD", "VALUE"): ("NodalLoad3D", "value"),
    # ---- *STAGE_BOUNDARY / *STAGE_UNBOUNDARY ----
    ("STAGE_BOUNDARY", "NODE"): ("StageBoundary3D", "node"),
    ("STAGE_BOUNDARY", "DOF"): ("StageBoundary3D", "dofs"),
    ("STAGE_BOUNDARY", "VALUE"): ("StageBoundary3D", "value"),
    ("STAGE_UNBOUNDARY", "NODE"): ("StageBoundary3D", "node"),
    ("STAGE_UNBOUNDARY", "DOF"): ("StageBoundary3D", "dofs"),
    # ---- *STAGE_UNLOAD（3D 仅支持节点自由度卸荷；ELEM= 显式拒绝）----
    ("STAGE_UNLOAD", "NODE"): ("StageUnload3D", "node"),
    ("STAGE_UNLOAD", "DOF"): ("StageUnload3D", "dofs"),
    ("STAGE_UNLOAD", "ELEM"): ("StageUnload3D", "elems"),
    # ---- *STAGE_ELEMENT_LOAD（3D 线性阶段内核与 StageElemLoad3D）----
    ("STAGE_ELEMENT_LOAD", "ELEM"): ("StageElemLoad3D", "elems"),
    ("STAGE_ELEMENT_LOAD", "DIR"): ("StageElemLoad3D", "dir"),
    ("STAGE_ELEMENT_LOAD", "Q1"): ("StageElemLoad3D", "q1"),
    ("STAGE_ELEMENT_LOAD", "Q2"): ("StageElemLoad3D", "q2"),
    # ---- *STAGE_GRAVITY / *STAGE_SELF_WEIGHT（3D 线性阶段内核与前处理）----
    ("STAGE_GRAVITY", "GX"): ("StageGravity3D", "gx"),
    ("STAGE_GRAVITY", "GY"): ("StageGravity3D", "gy"),
    ("STAGE_GRAVITY", "GZ"): ("StageGravity3D", "gz"),
    ("STAGE_SELF_WEIGHT", "ELEM"): ("StageSelfWeight3D", "elems"),
    ("STAGE_SELF_WEIGHT", "RULE"): ("StageSelfWeight3D", "rule"),
    ("STAGE_SELF_WEIGHT", "VALUE"): ("StageSelfWeight3D", "value"),
    # ---- *STAGE_TEMPERATURE / *STAGE_ELEMENT_TEMPERATURE（3D 线性阶段内核与前处理）----
    ("STAGE_TEMPERATURE", "DT"): ("Stage3D", "uniform_temperature"),
    ("STAGE_ELEMENT_TEMPERATURE", "ELEM"): ("StageElemTemp3D", "elems"),
    ("STAGE_ELEMENT_TEMPERATURE", "KIND"): ("StageElemTemp3D", "kind"),
    ("STAGE_ELEMENT_TEMPERATURE", "DT"): ("StageElemTemp3D", "dt"),
    # ---- *LANE_3D ----
    ("LANE_3D", "NODES"): ("Lane3D", "nodes"),
    ("LANE_3D", "Q"): ("Lane3D", "q"),
    ("LANE_3D", "P"): ("Lane3D", "p"),
    ("LANE_3D", "DOF"): ("Lane3D", "dof"),
    ("LANE_3D", "REDUCTION"): ("Lane3D", "reduction"),
    ("LANE_3D", "IMPACT"): ("Lane3D", "impact"),
    ("LANE_3D", "CODE"): ("Lane3D", "code"),
    ("LANE_3D", "LANE_COUNT"): ("Lane3D", "lane_count"),
    ("LANE_3D", "ECCENTRICITY"): ("Lane3D", "eccentricity"),
    # ---- *LANE_SURFACE_3D ----
    ("LANE_SURFACE_3D", "X_NODES"): ("LaneSurface3D", "x_nodes"),
    ("LANE_SURFACE_3D", "Y_NODES"): ("LaneSurface3D", "y_nodes"),
    ("LANE_SURFACE_3D", "Q"): ("LaneSurface3D", "q"),
    ("LANE_SURFACE_3D", "P"): ("LaneSurface3D", "p"),
    ("LANE_SURFACE_3D", "DOF"): ("LaneSurface3D", "dof"),
    ("LANE_SURFACE_3D", "REDUCTION"): ("LaneSurface3D", "reduction"),
    ("LANE_SURFACE_3D", "LANE_COUNT"): ("LaneSurface3D", "lane_count"),
    ("LANE_SURFACE_3D", "IMPACT"): ("LaneSurface3D", "impact"),
    ("LANE_SURFACE_3D", "CODE"): ("LaneSurface3D", "code"),
    # ---- *CABLE_BRIDGE（40 键，含 B-7b LIVE_STATE）----
    ("CABLE_BRIDGE", "MODE"): (CB, "mode"),
    ("CABLE_BRIDGE", "NLSTEPS"): (CB, "nl_steps"),
    ("CABLE_BRIDGE", "NEWTON"): (CB, "newton"),
    ("CABLE_BRIDGE", "MAXITER"): (CB, "max_iter"),
    ("CABLE_BRIDGE", "MAXLENITER"): (CB, "max_len_iter"),
    ("CABLE_BRIDGE", "TOL"): (CB, "tol"),
    ("CABLE_BRIDGE", "TOLT"): (CB, "tol_tension"),
    ("CABLE_BRIDGE", "METHOD"): (CB, "method"),
    ("CABLE_BRIDGE", "MINT"): (CB, "min_tension_fraction"),
    ("CABLE_BRIDGE", "MINABS"): (CB, "min_tension_abs"),
    ("CABLE_BRIDGE", "SENSITIVITY"): (CB, "sensitivity"),
    ("CABLE_BRIDGE", "DECKLOAD"): (CB, "deck_load"),
    ("CABLE_BRIDGE", "OPTIMIZE"): (CB, "optimize"),
    ("CABLE_BRIDGE", "OPTOBJ"): (CB, "opt_objective"),
    ("CABLE_BRIDGE", "OPTBALANCE"): (CB, "opt_balance"),
    ("CABLE_BRIDGE", "TMAX"): (CB, "opt_t_max"),
    ("CABLE_BRIDGE", "SYSGUARD"): (CB, "sys_guard"),
    ("CABLE_BRIDGE", "SYSDECKMIN"): (CB, "sys_deck_min"),
    ("CABLE_BRIDGE", "SYSDECKMAX"): (CB, "sys_deck_max"),
    ("CABLE_BRIDGE", "SYSADJMAX"): (CB, "sys_adj_max"),
    ("CABLE_BRIDGE", "VERBOSE"): (CB, "verbose"),
    ("CABLE_BRIDGE", "SYSTEM"): (CB, "cooperative"),
    ("CABLE_BRIDGE", "COOP_FIND"): (CB, "coop_find"),
    ("CABLE_BRIDGE", "COOP_FIND_MAX"): (CB, "coop_find_max"),
    ("CABLE_BRIDGE", "STABILITY"): (CB, "stability"),
    ("CABLE_BRIDGE", "PATHMETHOD"): (CB, "path_method"),
    ("CABLE_BRIDGE", "CTRLNODE"): (CB, "ctrl_node"),
    ("CABLE_BRIDGE", "CTRLDOF"): (CB, "ctrl_dof"),
    ("CABLE_BRIDGE", "CTRLTARGET"): (CB, "ctrl_target"),
    ("CABLE_BRIDGE", "DS0"): (CB, "ds0"),
    ("CABLE_BRIDGE", "DSMIN"): (CB, "ds_min"),
    ("CABLE_BRIDGE", "DSMAX"): (CB, "ds_max"),
    ("CABLE_BRIDGE", "PSI"): (CB, "stab_psi"),
    ("CABLE_BRIDGE", "MAXPATHSTEP"): (CB, "max_path_step"),
    ("CABLE_BRIDGE", "STABITER"): (CB, "stab_iter"),
    ("CABLE_BRIDGE", "STABTOL"): (CB, "stab_tol"),
    ("CABLE_BRIDGE", "STRAIN"): (CB, "strain"),
    ("CABLE_BRIDGE", "STABASIS"): (CB, "stab_basis"),
    ("CABLE_BRIDGE", "STAGEID"): (CB, "stab_stage_id"),
    ("CABLE_BRIDGE", "LIVE_STATE"): (CB, "live_state"),
    # ---- *SUSP_BRIDGE(_PLANE_n) ----
    ("SUSP_BRIDGE*", "SYSTEM"): (CB, "system"),
    ("SUSP_BRIDGE*", "SAG"): (CB, "sag"),
    ("SUSP_BRIDGE*", "SAGRATIO"): ("!", "只写 SAG（绝对矢高）；矢跨比由 SAG 表达"),
    ("SUSP_BRIDGE*", "TOWER1"): (CB, "tower1"),
    ("SUSP_BRIDGE*", "TOWER2"): (CB, "tower2"),
    ("SUSP_BRIDGE*", "DECKE0"): (CB, "deck_e0"),
    ("SUSP_BRIDGE*", "DECKE1"): (CB, "deck_e1"),
    # ---- *ERECTION ----
    ("ERECTION", "Q1"): (CB, "erection_q1"),
    ("ERECTION", "Q2"): (CB, "erection_q2"),
    ("ERECTION", "PANELS"): (CB, "erection_panels"),
    # ---- *SHEAR3D（模型级总开关，token 走 applyShear3DToken）----
    ("SHEAR3D", "ENABLE"): ("ModelSpec3D", "shear3d"),
    # ---- *PRESTRESS_LOSS（35 键，2D/3D 共用 prestress_loss.hpp 解析）----
    ("PRESTRESS_LOSS", "SIGMA_CON"): ("PrestressLoss3D", "sigma_con"),
    ("PRESTRESS_LOSS", "EP"): ("PrestressLoss3D", "Ep"),
    ("PRESTRESS_LOSS", "EC"): ("PrestressLoss3D", "Ec"),
    ("PRESTRESS_LOSS", "FPK"): ("PrestressLoss3D", "fpk"),
    ("PRESTRESS_LOSS", "MU"): ("PrestressLoss3D", "mu"),
    ("PRESTRESS_LOSS", "K"): ("PrestressLoss3D", "k"),
    ("PRESTRESS_LOSS", "THETA"): ("PrestressLoss3D", "theta"),
    ("PRESTRESS_LOSS", "X"): ("PrestressLoss3D", "x"),
    ("PRESTRESS_LOSS", "DELTA_L"): ("PrestressLoss3D", "delta_l"),
    ("PRESTRESS_LOSS", "L"): ("PrestressLoss3D", "l"),
    ("PRESTRESS_LOSS", "T1"): ("PrestressLoss3D", "t1"),
    ("PRESTRESS_LOSS", "T2"): ("PrestressLoss3D", "t2"),
    ("PRESTRESS_LOSS", "SIGMA_PC4"): ("PrestressLoss3D", "sigma_pc4"),
    ("PRESTRESS_LOSS", "SIGMA_PC6"): ("PrestressLoss3D", "sigma_pc6"),
    ("PRESTRESS_LOSS", "PSI"): ("PrestressLoss3D", "psi"),
    ("PRESTRESS_LOSS", "ZETA"): ("PrestressLoss3D", "zeta"),
    ("PRESTRESS_LOSS", "ECS"): ("PrestressLoss3D", "eps_cs"),
    ("PRESTRESS_LOSS", "PHI"): ("PrestressLoss3D", "phi"),
    ("PRESTRESS_LOSS", "RHO"): ("PrestressLoss3D", "rho"),
    ("PRESTRESS_LOSS", "RHOPS"): ("PrestressLoss3D", "rho_ps"),
    ("PRESTRESS_LOSS", "POST"): ("PrestressLoss3D", "post"),
    ("PRESTRESS_LOSS", "REBAR"): ("PrestressLoss3D", "rebar"),
    ("PRESTRESS_LOSS", "L2ANTI"): ("PrestressLoss3D", "l2_anti"),
    ("PRESTRESS_LOSS", "L2REPX"): ("PrestressLoss3D", "l2_repr_x"),
    ("PRESTRESS_LOSS", "C2D"): ("PrestressLoss3D", "c2d"),
    ("PRESTRESS_LOSS", "C_SKIP"): ("PrestressLoss3D", "c_skip"),
    ("PRESTRESS_LOSS", "EPS0"): ("PrestressLoss3D", "eps0"),
    ("PRESTRESS_LOSS", "PHI0"): ("PrestressLoss3D", "phi0"),
    ("PRESTRESS_LOSS", "C_RH"): ("PrestressLoss3D", "c_rh"),
    ("PRESTRESS_LOSS", "C_H"): ("PrestressLoss3D", "c_h"),
    ("PRESTRESS_LOSS", "C_T0"): ("PrestressLoss3D", "c_t0"),
    ("PRESTRESS_LOSS", "C_TS"): ("PrestressLoss3D", "c_ts"),
    ("PRESTRESS_LOSS", "C_T"): ("PrestressLoss3D", "c_t"),
    ("PRESTRESS_LOSS", "FINAL"): ("PrestressLoss3D", "final_effective"),
    ("PRESTRESS_LOSS", "STAGEEVOL"): ("PrestressLoss3D", "stage_evolve"),
}


def main() -> int:
    print("=" * 78)
    print("3D 段内键位级对账（内核 readModel3D / cable_solver::readCfg x 前处理）")
    print("=" * 78)

    # ---------------------------------------------------------------- C0
    rdr = scan_3d_reader()
    cfg = scan_cable_cfg()
    print("\n[C0] 内核键清单（现扫源码）")
    total = 0
    for name in sorted(rdr):
        print(f"     readModel3D *{name:<20} {len(rdr[name])} 键")
        total += len(rdr[name])
    for name in sorted(cfg):
        if name in ("CABLE_BRIDGE", "SUSP_BRIDGE*", "ERECTION"):
            print(f"     readCfg     *{name:<20} {len(cfg[name])} 键")
    check(f"C0 扫到 3D 读入器 {len(rdr)} 个段", len(rdr) >= 15, f"{sorted(rdr)}")
    check("C0 *CABLE_BRIDGE 40 键", len(cfg.get("CABLE_BRIDGE", ())) == 40,
          str(len(cfg.get("CABLE_BRIDGE", ()))))
    check("C0 *R 27 键", len(rdr.get("R", ())) == 27, str(len(rdr.get("R", ()))))
    check("C0 *PRESTRESS_LOSS 35 键",
          len(rdr.get("PRESTRESS_LOSS", ())) == 35,
          str(len(rdr.get("PRESTRESS_LOSS", ()))))

    # ---------------------------------------------------------------- C1
    print("\n[C1] 映射表恰好覆盖内核键集合（不漏不溢）")
    scanned: set[tuple[str, str]] = set()
    for sec, keys in rdr.items():
        for k in keys:
            scanned.add((sec, k))
    for sec, keys in cfg.items():
        for k in keys:
            if (sec, k) not in scanned:
                scanned.add((sec, k))
    declared = set(MAP3D)
    missing = sorted(s for s in scanned if s not in declared)
    extra = sorted(s for s in declared if s not in scanned)
    check("C1 内核每个键都在映射表里", not missing, f"未声明 {missing[:6]}")
    check("C1 映射表没有内核不认的键", not extra, f"多余 {extra[:6]}")

    # ---------------------------------------------------------------- C2
    print("\n[C2] 声明可触达的键：字段真在类上 + 写出侧真出现该字面量")
    src = (ROOT / "model_spec_3d.py").read_text(encoding="utf-8")
    if src.startswith('"""兼容 shim：'):
        # B3c：根目录 shim → bridgestudio/spec/ 实现文件
        _target = src.split("实现已迁至 ", 1)[1].split("（", 1)[0].strip()
        src = (ROOT / _target).read_text(encoding="utf-8")
    bad_field, bad_write = [], []
    n_ok = 0
    for (sec, key), (cls, fld) in sorted(MAP3D.items()):
        if cls == "!":
            continue
        obj = getattr(ms, cls, None)
        if obj is None or fld not in getattr(obj, "model_fields", {}):
            bad_field.append(f"{sec}.{key} -> {cls}.{fld}")
            continue
        # 写出侧：字面量必须出现在 model_spec_3d.py（含 f"{_key}=" 循环写法）
        if f'{key}=' not in src and f'"{key}"' not in src:
            bad_write.append(f"{sec}.{key}")
            continue
        n_ok += 1
    check("C2 字段都存在", not bad_field, f"{bad_field[:5]}")
    check("C2 写出侧都有字面量", not bad_write, f"{bad_write[:5]}")
    check("C2 可触达键计数", n_ok > 90, f"{n_ok} 个键可触达")

    # ---------------------------------------------------------------- C3
    print("\n[C3] 默认零污染：裸 CableBridge3D 一个 opt-in 键都不写")
    m0 = ModelSpec3D(
        title="c3",
        nodes=[Node3D(id=1, x=0, y=0, z=0), Node3D(id=2, x=6, y=0, z=0),
               Node3D(id=3, x=6, y=0, z=10)],
        materials=[Material3D(id=1, E=3e10)],
        reals=[RealConst3D(id=1, A=0.1, IY=1e-3, IZ=1e-3, J=1e-4, G=1.25e10),
               RealConst3D(id=2, A=3e-3, W=7.7e3, L0=10.0)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1),
                ElemTypeDef3D(id=2, kind="CABLE", mat=1, real=2)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2),
                  Element3D(id=2, etype=2, n1=2, n2=3)],
        boundaries=[Boundary3D(node=1, dofs=(1, 3)),
                    Boundary3D(node=3, dofs=(1, 3))],
        cable_bridge=CableBridge3D(
            mode="STATIC",
            cables=[ms.CableSpec3D(elem=2, anchor=2, tension=0.0)]))
    txt = m0.to_dat()
    opt_keys = ("MAXLENITER", "MINABS", "SENSITIVITY", "OPTIMIZE", "OPTOBJ",
                "OPTBALANCE", "TMAX", "SYSGUARD", "SYSDECKMIN", "SYSDECKMAX",
                "SYSADJMAX", "COOP_FIND", "STABILITY", "STABASIS", "PATHMETHOD",
                "CTRLNODE", "CTRLDOF", "CTRLTARGET", "DS0", "DSMIN", "DSMAX",
                "PSI", "MAXPATHSTEP", "STABITER", "STABTOL", "STRAIN", "STAGEID",
                "LIVE_STATE", "SECONDARY", "COUPLE", "BOND", "BONDL", "BONDS0", "BONDSU")
    leaked = [k for k in opt_keys if k + "=" in txt]
    check("C3 裸模型不写任何 opt-in 键", not leaked, str(leaked))
    check("C3 也不写 *STABILITY_LOAD", "*STABILITY_LOAD" not in txt)

    # ---------------------------------------------------------------- C4
    print("\n[C4] 预检拦截：每条都对应内核一个「会抛错」或「会静默降级」的口子")
    base = m0.model_copy(deep=True)

    def expect_err(label: str, mutate, needle: str) -> None:
        """两道都要拦：构造器 raise（写死在 pydantic 侧）+ errors 列表（界面侧）。

        只验其中一道是不够的：界面在已存在的对象上改字段，不会重跑 validator，
        所以 `validate_model_3d` 的 errors 里也必须有同一条 —— 这条不加，
        用户在界面上把 SENSITIVITY 写成错值只会看到内核深处的异常。
        """
        mm = base.model_copy(deep=True)
        mutate(mm.cable_bridge)
        errs, _warns = validate_model_3d(mm)
        hit = [e for e in errs if needle in e]
        # 构造器侧
        try:
            ms.ModelSpec3D(**mm.model_dump())
        except ValueError:
            raised = True
        else:
            raised = False
        check(label, bool(hit) and raised,
              (hit[0][:60] if hit else f"errors 未含「{needle}」")
              + ("／构造器未 raise" if not raised else ""))

    expect_err("C4a STABILITY=1 无控制点 -> 拦", lambda c: setattr(c, "stability", True),
               "ctrl_node")
    expect_err("C4b SENSITIVITY=XXX -> 拦",
               lambda c: (setattr(c, "sensitivity", "XXX")),
               "LOWRANK")
    expect_err("C4c SENSITIVITY 在 STATIC 下 -> 拦",
               lambda c: setattr(c, "sensitivity", "FULL"), "COMPLETION")
    expect_err("C4d MAXLENITER 在非 TENSION 下 -> 拦",
               lambda c: setattr(c, "max_len_iter", 25), "TENSION")
    expect_err("C4e OPTIMIZE=1 在悬索桥 -> 拦",
               lambda c: (setattr(c, "optimize", True),
                          setattr(c, "system", "EARTH"), setattr(c, "sag", 8.0),
                          setattr(c, "tower1", 2), setattr(c, "tower2", 2),
                          setattr(c, "main_cable", [2]),
                          setattr(c, "hangers", [2])),
               "悬索桥")
    expect_err("C4f OPTIMIZE=1 在 STATIC -> 拦",
               lambda c: setattr(c, "optimize", True), "STATIC")
    expect_err("C4g 给了 opt_objective 却没开 optimize -> 拦",
               lambda c: setattr(c, "opt_objective", "MINENERGY"), "OPTIMIZE")
    expect_err("C4h 体系守卫只给一条 -> 拦",
               lambda c: setattr(c, "sys_deck_min", 90.0), "同时给")
    expect_err("C4i COOP_FIND 但非协作体系 -> 拦",
               lambda c: setattr(c, "coop_find", True), "cooperative")
    expect_err("C4j STABASIS=STAGE 无 stage_id -> 拦",
               lambda c: (setattr(c, "stability", True), setattr(c, "ctrl_node", 2),
                          setattr(c, "stab_basis", "STAGE")), "stab_stage_id")
    expect_err("C4k REFERENCE 却给 stab_loads -> 拦（该分支读顶层 *CLOAD）",
               lambda c: (setattr(c, "stability", True), setattr(c, "ctrl_node", 2),
                          setattr(c, "stab_loads",
                                  [NodalLoad3D(node=2, dof=3, value=-1.0)])),
               "*STABILITY_LOAD")
    expect_err("C4l COMPLETION 却不给 stab_loads -> 拦",
               lambda c: (setattr(c, "stability", True), setattr(c, "ctrl_node", 2),
                          setattr(c, "stab_basis", "COMPLETION")), "zero_incremental")
    expect_err("C4m 弧长参数不单调 -> 拦",
               lambda c: (setattr(c, "stability", True), setattr(c, "ctrl_node", 2),
                          setattr(c, "stab_basis", "COMPLETION"),
                          setattr(c, "stab_loads",
                                  [NodalLoad3D(node=2, dof=3, value=-1.0)]),
                          setattr(c, "ds0", 0.5), setattr(c, "ds_min", 0.6)),
               "单调")
    expect_err("C4n PATHMETHOD 非 SPHERE -> 拦",
               lambda c: (setattr(c, "stability", True), setattr(c, "ctrl_node", 2),
                          setattr(c, "path_method", "RIKS")), "SPHERE")

    # ---------------------------------------------------------------- 真跑公用
    exe = FEM / "build/cable_solver.exe"
    if not exe.is_file():
        for nm in ("C5", "C6", "C7", "C8"):
            skip(f"{nm} 真跑", "找不到 cable_solver.exe")
        return _report()

    def run_cable(tag: str, dat_text: str, want: str) -> str | None:
        d = TMP / tag
        d.mkdir(parents=True, exist_ok=True)
        for f in exe.parent.glob("*.dll"):
            shutil.copy2(f, d / f.name)
        (d / "m.dat").write_text(dat_text, encoding="utf-8", newline="\n")
        p = subprocess.run([str(exe), "m.dat"], cwd=d, capture_output=True, text=True)
        f = d / want
        return f.read_text(encoding="utf-8", errors="replace") if f.is_file() else None

    def lam_rows(txt: str) -> list[tuple[float, float]]:
        out, inside = [], False
        for ln in txt.splitlines():
            s = ln.strip()
            if s.startswith("["):
                inside = s.startswith("[STABILITY]")
                continue
            if not inside or not s.startswith("I "):
                continue
            ml, mc = re.search(r"LAMBDA=(\S+)", s), re.search(r"CTRL=(\S+)", s)
            if ml and mc:
                try:
                    out.append((float(mc.group(1)), float(mc.group(1 + 0))))
                except ValueError:
                    pass
        return out

    def lam_vals(txt: str) -> list[float]:
        out, inside = [], False
        for ln in txt.splitlines():
            s = ln.strip()
            if s.startswith("["):
                inside = s.startswith("[STABILITY]")
                continue
            if not inside or not s.startswith("I "):
                continue
            m = re.search(r"LAMBDA=(\S+)", s)
            if m:
                try:
                    out.append(float(m.group(1)))
                except ValueError:
                    pass
        return out

    def beam(txt_extra: list[str] | None = None) -> ModelSpec3D:
        L, NX = 6.0, 10
        B, H = 0.30, 0.45
        A, IY, IZ = B * H, B * H ** 3 / 12, B * H ** 3 / 12
        E, NU = 3.0e10, 0.2
        G = E / (2 * (1 + NU))
        return ModelSpec3D(
            title="kp",
            nodes=[Node3D(id=i + 1, x=L * i / NX, y=0, z=0) for i in range(NX + 1)],
            materials=[Material3D(id=1, E=E)],
            reals=[RealConst3D(id=1, A=A, IY=IY, IZ=IZ, J=1e-4, G=G,
                               WT=IY / (H / 2), WB=IY / (H / 2),
                               WY=IZ / (B / 2), WTORS=1e-4)],
            etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
            elements=[Element3D(id=i + 1, etype=1, n1=i + 1, n2=i + 2)
                      for i in range(NX)],
            boundaries=[Boundary3D(node=1, dofs=(1, 3)),
                        Boundary3D(node=1, dofs=(4, 4)),
                        Boundary3D(node=NX + 1, dofs=(1, 3)),
                        Boundary3D(node=NX + 1, dofs=(4, 4))])

    # ---------------------------------------------------------------- C5
    print("\n[C5] REFERENCE 基底：字段版 vs 手拼版，λ 路径必须逐点相同")
    m5 = beam()
    m5.loads = [NodalLoad3D(node=6, dof=3, value=-1.0e5)]
    cb5 = m5.cable_bridge = CableBridge3D(mode="STATIC")
    cb5.stability, cb5.stab_basis, cb5.path_method = True, "REFERENCE", "SPHERE"
    cb5.ctrl_node, cb5.ctrl_dof, cb5.ctrl_target = 6, 3, 0.02
    cb5.ds0, cb5.ds_min, cb5.ds_max = 0.02, 1e-6, 0.1
    cb5.max_path_step, cb5.stab_iter, cb5.stab_tol, cb5.strain = 200, 30, 1e-7, 0
    validate_model_3d(m5)
    fld5 = m5.to_dat()
    MAN5 = ("STABILITY=1 STABASIS=REFERENCE PATHMETHOD=SPHERE CTRLNODE=6 "
            "CTRLDOF=3 CTRLTARGET=0.02\n"
            "DS0=0.02 DSMIN=1.0e-6 DSMAX=0.1 PSI=1\n"
            "MAXPATHSTEP=200 STABITER=30 STABTOL=1.0e-7 STRAIN=0\n")
    lines5, inside5 = [], False
    for ln in fld5.splitlines():
        s = ln.strip()
        if s.upper() == "*CABLE_BRIDGE":
            inside5 = True
            lines5.append(ln)
            continue
        if inside5 and s.startswith("*"):
            lines5.extend(MAN5.rstrip("\n").split("\n"))
            inside5 = False
        if inside5 and s.split("=")[0] in (
                "STABILITY", "STABASIS", "PATHMETHOD", "CTRLNODE", "CTRLDOF",
                "CTRLTARGET", "DS0", "DSMIN", "DSMAX", "PSI", "MAXPATHSTEP",
                "STABITER", "STABTOL", "STRAIN"):
            continue
        lines5.append(ln)
    man5 = "\n".join(lines5) + "\n"
    t_f5 = run_cable("c5f", fld5, "m_stability.txt")
    t_m5 = run_cable("c5m", man5, "m_stability.txt")
    if t_f5 is None or t_m5 is None:
        check("C5 两份都产出 _stability.txt", False)
    else:
        check("C5 两份报告逐字节相同", t_f5 == t_m5, f"{len(t_f5)}B")
        lf, lm = lam_vals(t_f5), lam_vals(t_m5)
        check("C5 λ 点数 >= 20", len(lf) >= 20, str(len(lf)))
        check("C5 λ 逐点一致", lf == lm and bool(lf))
        fin = [s for s in t_f5.splitlines() if s.startswith("LAMBDA_FINAL")]
        check("C5 CONVERGED=1 且 BASIS=reference_configuration",
              "CONVERGED=1" in t_f5 and "BASIS=reference_configuration" in t_f5,
              (fin[0] if fin else "")[:50])

    # ---------------------------------------------------------------- C6
    print("\n[C6] STAGE 基底：*STABILITY_LOAD 真的进 F_inc（与手拼版相同）")
    m6 = beam()
    NX = 10
    m6.stages = [
        Stage3D(id=1, activate=list(range(1, NX + 1)),
                loads=[NodalLoad3D(node=6, dof=3, value=-6.0e4)]),
        Stage3D(id=2, loads=[NodalLoad3D(node=6, dof=3, value=-4.0e4)])]
    cb6 = m6.cable_bridge = CableBridge3D(mode="STATIC")
    cb6.stability, cb6.stab_basis, cb6.stab_stage_id = True, "STAGE", 2
    cb6.path_method = "SPHERE"
    cb6.ctrl_node, cb6.ctrl_dof, cb6.ctrl_target = 6, 3, 0.015
    cb6.ds0, cb6.ds_min, cb6.ds_max = 0.02, 1e-6, 0.1
    cb6.max_path_step, cb6.stab_iter, cb6.stab_tol = 200, 30, 1e-7
    cb6.stab_loads = [NodalLoad3D(node=6, dof=3, value=-1.0e5)]
    validate_model_3d(m6)
    fld6 = m6.to_dat()
    MAN6 = ("STABILITY=1 STABASIS=STAGE STAGEID=2 PATHMETHOD=SPHERE CTRLNODE=6 "
            "CTRLDOF=3 CTRLTARGET=0.015\n"
            "DS0=0.02 DSMIN=1.0e-6 DSMAX=0.1 PSI=1\n"
            "MAXPATHSTEP=200 STABITER=30 STABTOL=1.0e-7 STRAIN=0\n")
    lines6, inside6 = [], False
    for ln in fld6.splitlines():
        s = ln.strip()
        if s.upper() == "*CABLE_BRIDGE":
            inside6 = True
            lines6.append(ln)
            continue
        if inside6 and s.startswith("*"):
            lines6.extend(MAN6.rstrip("\n").split("\n"))
            inside6 = False
        if inside6 and s.split("=")[0] in (
                "STABILITY", "STABASIS", "PATHMETHOD", "CTRLNODE", "CTRLDOF",
                "CTRLTARGET", "DS0", "DSMIN", "DSMAX", "PSI", "MAXPATHSTEP",
                "STABITER", "STABTOL", "STRAIN", "STAGEID"):
            continue
        lines6.append(ln)
    man6 = "\n".join(lines6) + "\n"
    t_f6 = run_cable("c6f", fld6, "m_stage_stability.txt")
    t_m6 = run_cable("c6m", man6, "m_stage_stability.txt")
    if t_f6 is None or t_m6 is None:
        check("C6 两份都产出 _stage_stability.txt", False)
    else:
        check("C6 两份报告逐字节相同", t_f6 == t_m6)
        check("C6 BASIS=stage_state 且 CONVERGED=1",
              "BASIS=stage_state" in t_f6 and "CONVERGED=1" in t_f6,
              f"{len(lam_vals(t_f6))} 点")
        check("C6 [STAGES] 段证明取的是第 2 阶段中间态",
              "[STAGES]" in t_f6 and "STAGE" in t_f6)

    # ---------------------------------------------------------------- C7
    print("\n[C7] COMPLETION 基底：把归档 .dat 的键行改写成一键一行，结果必须不变")
    src21 = OUT / "CB3D21_completion_stability_vs_ansys/cb3d21_completion_stability.dat"
    if not src21.is_file():
        skip("C7 行格式等价", "归档 CB3D21 .dat 缺失")
    else:
        txt21 = src21.read_text(encoding="utf-8")
        KEYS21 = ("STABILITY", "STABASIS", "PATHMETHOD", "CTRLNODE", "CTRLDOF",
                  "CTRLTARGET", "DS0", "DSMIN", "DSMAX", "PSI", "MAXPATHSTEP",
                  "STABITER", "STABTOL", "STRAIN")
        keep, kv21, ndrop = [], [], 0
        inside = False
        for ln in txt21.splitlines():
            s = ln.strip()
            if s.startswith("*"):
                inside = s.upper() == "*CABLE_BRIDGE"
            if inside and any(s.startswith(k + "=") for k in KEYS21):
                ndrop += 1
                for t in s.split():
                    if "=" in t:
                        k, v = t.split("=", 1)
                        kv21.append((k, v))
                continue
            keep.append(ln)
        oneline, inserted = [], False
        out7: list[str] = []
        inside = False
        for ln in keep:
            s = ln.strip()
            if s.startswith("*"):
                if inside and not inserted:
                    out7.extend(oneline)
                    inserted = True
                inside = s.upper() == "*CABLE_BRIDGE"
            out7.append(ln)
        for k, v in kv21:
            try:
                fv = float(v)
            except ValueError:
                oneline.append(f"{k}={v}")
                continue
            oneline.append(f"{k}={fmt(fv)}" if k in ("DS0", "DSMIN", "DSMAX",
                                                     "PSI", "STABTOL",
                                                     "CTRLTARGET")
                           else f"{k}={int(fv)}")
        # 重新拼：段内末尾插入一键一行版本
        out7, inside, inserted = [], False, False
        for ln in keep:
            s = ln.strip()
            if s.startswith("*"):
                if inside and not inserted:
                    out7.extend(oneline)
                    inserted = True
                inside = s.upper() == "*CABLE_BRIDGE"
            out7.append(ln)
        if inside and not inserted:
            out7.extend(oneline)
        alt = "\n".join(out7) + "\n"
        base_txt = run_cable("c7b", txt21, "m_cable.txt")
        alt_txt = run_cable("c7a", alt, "m_cable.txt")
        if base_txt is None or alt_txt is None:
            check("C7 两份都产出 m_cable.txt", False)
        else:
            sb = base_txt[base_txt.find("[STABILITY]"):] if "[STABILITY]" in base_txt else ""
            sa = alt_txt[alt_txt.find("[STABILITY]"):] if "[STABILITY]" in alt_txt else ""
            check("C7 归档里有稳定键行", ndrop >= 3 and kv21, f"{len(kv21)} 键/{ndrop} 行")
            check("C7 [STABILITY] 段逐字节相同", sb == sa and bool(sb),
                  f"{len(lam_vals(sa))} 点")
            check("C7 BASIS=completion_state 且 LAMBDA_FINAL 写实",
                  "BASIS=completion_state" in sa and "LAMBDA_FINAL=" in sa,
                  [s for s in sa.splitlines() if s.startswith("LAMBDA_FINAL")][:1])

    # ---------------------------------------------------------------- C8
    print("\n[C8] 优化/体系守卫键真跑生效（OPTIMIZE / TMAX / MINABS / OPTOBJ）")
    src05 = OUT / "CB3D05_cable_solver_completion/cb3d05_completion.dat"
    if not src05.is_file():
        skip("C8 优化键生效", "归档 CB3D05 .dat 缺失")
    else:
        txt05 = src05.read_text(encoding="utf-8")
        add = ["OPTIMIZE=1", "OPTOBJ=MINENERGY", "OPTBALANCE=0",
               "TMAX=1.6e6", "MINABS=5.0e4", "SENSITIVITY=FULL"]
        out8, inside, done = [], False, False
        for ln in txt05.splitlines():
            s = ln.strip()
            if s.startswith("*"):
                if inside and not done:
                    out8.extend(add)
                    done = True
                inside = s.upper() == "*CABLE_BRIDGE"
            out8.append(ln)
        opt_dat = "\n".join(out8) + "\n"
        t_o = run_cable("c8", opt_dat, "m_cable.txt")
        if t_o is None:
            check("C8 优化跑通并产出 m_cable.txt", False)
        else:
            check("C8 [OPT] 不再是 no_optimization_requested",
                  "no_optimization_requested" not in t_o and "[OPT]" in t_o)
            check("C8 TMAX 来自用户（TMAXSRC=USER）", "TMAXSRC=USER" in t_o)
            check("C8 TMIN = MINABS", "TMIN=50000" in t_o, "MINABS=5.0e4")
            check("C8 OBJECTIVE=MINENERGY", "OBJECTIVE=MINENERGY" in t_o)
            check("C8 SYSGUARD 三条限值出现",
                  "SYSCHECK_LIMITS" in t_o and "ADJRATIO_MAX" in t_o)

    # ---------------------------------------------------------------- C9
    print("\n[C9] 稳定产物进报告主链（输入能触达 -> 产物有解析 -> 报告有章）")
    st_src = TMP / "c5f" / "m_stability.txt"
    if not st_src.is_file():
        skip("C9 产物进报告", "C5 未产出 _stability.txt")
    else:
        import fem_eigen_cable
        import report_3d
        from result_3d import SolveResult
        st = fem_eigen_cable._read_stability(TMP / "c5f", "m")
        check("C9 产物原文能被 _read_stability 读到",
              st.get("status") == "ok" and len(st.get("points") or []) >= 20,
              f"{st.get('source_file')} / {len(st.get('points') or [])} 点")
        # BASIS 决定文件名优先级：STAGE 优先读 _stage_stability.txt。
        # 两种文件可能同时留在求解目录里（先 REFERENCE 后 STAGE），
        # "先到先得"会把上一次的量当成这一次的 —— 静默串数据。
        (TMP / "c9").mkdir(exist_ok=True)
        for nm in ("m_stability.txt", "m_stage_stability.txt"):
            (TMP / "c9" / nm).write_text(
                st_src.read_text(encoding="utf-8"), encoding="utf-8", newline="\n")
        a = fem_eigen_cable._read_stability(TMP / "c9", "m", basis="STAGE")
        b = fem_eigen_cable._read_stability(TMP / "c9", "m", basis="REFERENCE")
        check("C9 文件名按 BASIS 定优先级（不先到先得）",
              a.get("source_file") == "m_stage_stability.txt"
              and b.get("source_file") == "m_stability.txt",
              f"{a.get('source_file')} / {b.get('source_file')}")
        mm = beam()
        res = SolveResult(kind="cable_stayed", title="c9")
        res.stability = st
        rep = report_3d.build_document(res, mm, out_dir=TMP / "c9rep")
        heads = [blk.get("text") for blk in rep.blocks if blk["type"] == "h1"]
        check("C9 有产物时报告出「极值点稳定路径」章",
              "极值点稳定路径" in heads, str(heads))
        tab = rep.tables.get("stability_path") or {}
        check("C9 表 49 行、8 列、列名含 λ/CTRL/PIVOT",
              len(tab.get("rows") or []) == 49
              and len(tab.get("headers") or []) == 8
              and {"λ", "CTRL", "PIVOT"} <= set(tab.get("headers") or []),
              f"{len(tab.get('rows') or [])} 行")
        res2 = SolveResult(kind="cable_stayed", title="c9b")
        rep2 = report_3d.build_document(res2, mm, out_dir=TMP / "c9rep2")
        heads2 = [blk.get("text") for blk in rep2.blocks if blk["type"] == "h1"]
        check("C9 无产物时不出章（默认零污染）",
              "极值点稳定路径" not in heads2, str(heads2))

    return _report()


def _report() -> int:
    total = len(PASS) + len(FAIL)
    print("\n" + "=" * 78)
    print(f"结果：{len(PASS)}/{total} 通过"
          + (f"；{len(SKIP)} 项 SKIP" if SKIP else "")
          + ("" if not FAIL else f"；{len(FAIL)} 项失败"))
    print("=" * 78)
    rep = OUT / "KEYPARITY3D_report.txt"
    lines = [
        "3D 段内键位级对账报告",
        "=" * 60,
        f"通过 {len(PASS)}/{total}，SKIP {len(SKIP)}，失败 {len(FAIL)}",
        "",
        "口径：内核键清单现扫 readModel3D / readCfg；可触达 = 字段存在 + "
        "写出侧有字面量；真跑锚点覆盖 REFERENCE / STAGE / COMPLETION 三种基底"
        "与优化/体系守卫键。",
        "",
        "[失败]" if FAIL else "[失败] 无",
        *[f"  - {x}" for x in FAIL],
        "",
        "[SKIP]" if SKIP else "[SKIP] 无",
        *[f"  - {x}" for x in SKIP],
        "",
        "[通过]",
        *[f"  - {x}" for x in PASS],
    ]
    rep.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    print(f"报告：{rep}")
    return 0 if not FAIL else 1


if __name__ == "__main__":
    raise SystemExit(main())
