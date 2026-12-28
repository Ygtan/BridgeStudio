"""verify_combo_cooperative.py —— 协作体系分担比例与双索面独立守卫（阶段 D / 3A）。

锁住：
- CB3D25 单索面真跑归档完整（FEM cable.txt 含 [COOPERATIVE]，ANSYS 对拍 PASS）；
- CB3D27 双索面真跑归档完整（susp_planes=2、stay_cables 翻倍、目标力按索面分摊）；
- **独立闭式锚点**：从同一份 cable.txt 的 [CABLE] 索力 T、[MAINCABLE]/
  [HANGER] 集合、设计几何 D=[ERECTED]+[U] 的索方向余弦，独立重算
  suspV/stayV 与 stay_share，核对内核 [COOPERATIVE] 的 coop_*_share_pct
  逐位一致——证明分担比例是同批索力/几何的派生量，不是另立口径；
- coop_ok=0 的诚实语义：converged=1 但目标力未与 MINENERGY 成桥索力对齐，
  不把 coop_ok=0 粉饰为求解失败，也不把 converged=1 粉饰为 coop_ok=1；
- 分担比例真实性：斜拉 20 根、stay_share 落在可辨识区间（>10%），
  显著高于 FEM 冻结算例的 0.13% 机制验证值；
- `plane_count=1/2` 正向放行，其他值仍显式拒绝，目标力按索面分摊而非翻倍；
- 两仓文档口径对拍，能力矩阵 Y/P/N 不升格。
"""

from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
if str(_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_ROOT))
del _sys, _Path, _ROOT
from console_utf8 import setup_console

setup_console()

import json
import math
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from combo_3d import build_combo_3d
from result_3d import cable_plane_count

sys.path.insert(0, str(ROOT / "cases"))
from run_cases_combo import CASE_SPECS  # noqa: E402

CASE = ROOT / "cases" / "CB3D25_combo_cooperative"
STEM = "cb3d25_combo"
CASE_DUAL = ROOT / "cases" / "CB3D27_combo_dual_plane"
STEM_DUAL = "cb3d27_combo_dual"
PASS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    PASS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}"
          + (f"  [{detail}]" if detail else ""))


def read(p: Path) -> str:
    try:
        return p.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return ""


def parse_sections(txt: str) -> dict[str, str]:
    out: dict[str, str] = {}
    for m in re.finditer(r"^\[([A-Z_0-9]+)\]", txt, re.M):
        name = m.group(1)
        start = m.end()
        nxt = re.search(r"^\[", txt[start:], re.M)
        out[name] = txt[start:start + nxt.start()] if nxt else txt[start:]
    return out


def parse_cable_rows(sec: str) -> dict[int, tuple[int, float]]:
    out: dict[int, tuple[int, float]] = {}
    for line in sec.splitlines():
        q = line.split()
        if len(q) >= 3 and q[0].isdigit():
            try:
                out[int(q[0])] = (int(q[1]), float(q[2]))
            except ValueError:
                continue
    return out


def parse_erected(sec: str) -> dict[int, tuple[float, float, float]]:
    out: dict[int, tuple[float, float, float]] = {}
    for line in sec.splitlines():
        q = line.split()
        if len(q) >= 4 and q[0].isdigit():
            try:
                out[int(q[0])] = (float(q[1]), float(q[2]), float(q[3]))
            except ValueError:
                continue
    return out


def parse_u(sec: str) -> dict[tuple[int, int], float]:
    out: dict[tuple[int, int], float] = {}
    for line in sec.splitlines():
        q = line.split()
        if len(q) >= 3 and q[0].isdigit() and q[1].isdigit():
            try:
                out[(int(q[0]), int(q[1]))] = float(q[2])
            except ValueError:
                continue
    return out


def independent_share(txt: str, model_json: str) -> tuple[float, int, int]:
    """独立重算 stay_share；返回 (stay_pct, n_stay_cables, n_cables)。"""
    s = parse_sections(txt)
    cables = parse_cable_rows(s["CABLE"])
    # [MAINCABLE]/[HANGER] 段只写第一索面；双索面必须从模型的附加索面取
    # 第二组主缆/吊索编号，否则第二索面悬索索会被误算成斜拉索。
    mj = json.loads(model_json)
    cb = mj["cable_bridge"]
    susp_ids = set(cb.get("main_cable", []) or [])
    susp_ids |= set(cb.get("hangers", []) or [])
    for plane in cb.get("planes", []) or []:
        susp_ids |= set(plane.get("main_cable", []) or [])
        susp_ids |= set(plane.get("hangers", []) or [])
    erected = parse_erected(s["ERECTED"])
    u = parse_u(s["U"])
    # D = ERECTED + U：与内核 coop 段同源的成桥设计几何。
    D = {nd: (xyz[0] + u.get((nd, 1), 0.0),
              xyz[1] + u.get((nd, 2), 0.0),
              xyz[2] + u.get((nd, 3), 0.0))
         for nd, xyz in erected.items()}
    elems = {e["id"]: (e["n1"], e["n2"]) for e in mj["elements"]}
    susp_v = stay_v = 0.0
    n_stay = 0
    for eid, (anchor, T) in cables.items():
        n1, n2 = elems[eid]
        other = n2 if n1 == anchor else n1
        if anchor not in D or other not in D:
            raise ValueError(f"索 {eid} 端点缺设计几何")
        dz = D[other][2] - D[anchor][2]
        L = math.dist(D[anchor], D[other])
        if L <= 0.0:
            raise ValueError(f"索 {eid} 设计几何长度非正")
        vert = T * dz / L
        if eid in susp_ids:
            susp_v += vert
        else:
            stay_v += vert
            n_stay += 1
    tot = susp_v + stay_v
    if tot <= 0.0:
        raise ValueError("索竖向分量合计非正")
    return 100.0 * stay_v / tot, n_stay, len(cables)


# ---------------------------------------------------------------- 归档完整

print("\n[1] CB3D25 真跑归档完整")
cable_txt = read(CASE / (STEM + "_cable.txt"))
cmp_txt = read(CASE / (STEM + "_nl_compare_report.txt"))
man_txt = read(CASE / (STEM + "_nl_manifest.txt"))
log_txt = read(CASE / (STEM + "_nl_run_log.txt"))
out_txt = read(CASE / (STEM + "_nl_ansys.out"))
model_json = read(CASE / (STEM + ".model.json"))
for name, txt in (("cable.txt", cable_txt), ("compare_report", cmp_txt),
                  ("manifest", man_txt), ("run_log", log_txt),
                  ("ansys.out", out_txt), ("model.json", model_json)):
    check(name + " 存在且非空", bool(txt.strip()))
check("FEM 收敛", "converged=True" in cmp_txt)
check("有 [COOPERATIVE] 段", "[COOPERATIVE]" in cable_txt)
check("ANSYS 0 error", "NUMBER OF ERROR   MESSAGES ENCOUNTERED=          0" in out_txt)

# ---------------------------------------------------------------- 双索面归档
print("\n[1b] CB3D27 双索面真跑归档完整")
dual_cable_txt = read(CASE_DUAL / (STEM_DUAL + "_cable.txt"))
dual_cmp_txt = read(CASE_DUAL / (STEM_DUAL + "_nl_compare_report.txt"))
dual_man_txt = read(CASE_DUAL / (STEM_DUAL + "_nl_manifest.txt"))
dual_log_txt = read(CASE_DUAL / (STEM_DUAL + "_nl_run_log.txt"))
dual_out_txt = read(CASE_DUAL / (STEM_DUAL + "_nl_ansys.out"))
dual_model_json = read(CASE_DUAL / (STEM_DUAL + ".model.json"))
for name, txt in (("cable.txt", dual_cable_txt), ("compare_report", dual_cmp_txt),
                  ("manifest", dual_man_txt), ("run_log", dual_log_txt),
                  ("ansys.out", dual_out_txt), ("model.json", dual_model_json)):
    check("CB3D27 " + name + " 存在且非空", bool(txt.strip()))
dual_kv = dict(re.findall(
    r"([A-Za-z_][A-Za-z_0-9]*)=([^\s]+)",
    parse_sections(dual_cable_txt).get("COOPERATIVE", "")))
check("CB3D27 有 [COOPERATIVE] 段", bool(dual_kv))
check("CB3D27 内核报 susp_planes=2",
      int(dual_kv.get("susp_planes", 0)) == 2, str(dual_kv.get("susp_planes")))
check("CB3D27 内核报 stay_cables=8",
      int(dual_kv.get("stay_cables", 0)) == 8, str(dual_kv.get("stay_cables")))
check("CB3D27 报告写明双索面口径",
      "双索面（susp_planes=2" in dual_cmp_txt)
check("CB3D27 报告索数口径完整（主缆×2 + 吊索×2 + 斜拉）",
      "主缆 20 段×2 + 吊索 17 根×2 + 斜拉索 8 根 = 82 根 CABLE"
      in dual_cmp_txt)
check("CB3D27 FEM 收敛", "converged=True" in dual_cmp_txt)
check("CB3D27 总判定 PASS 且为协作体系", "总判定: PASS" in dual_cmp_txt
      and "协作体系" in dual_cmp_txt)
check("CB3D27 ANSYS 0 error",
      "NUMBER OF ERROR   MESSAGES ENCOUNTERED=          0" in dual_out_txt)

# ---------------------------------------------------------------- ANSYS 对拍

print("\n[2] ANSYS 成桥态对拍 PASS（逐值）")
for label in ("位移", "索力", "反力"):
    m = re.search(r"^\s+" + re.escape(label) + r"\s+\d+ 项;.*?相对 ([\d.eE+-]+)\s+PASS",
                  cmp_txt, re.M)
    check(label + " 对拍 PASS", bool(m),
          "相对=" + m.group(1) if m else "未找到 PASS 行")
check("总判定 PASS", "总判定: PASS" in cmp_txt
      and "协作体系" in cmp_txt)
check("报告不残留纯悬索桥字样", "地锚式悬索桥成桥态与 ANSYS" not in cmp_txt)

print("\n[2b] CB3D27 双索面 ANSYS 成桥态对拍 PASS（逐值）")
for label in ("位移", "索力", "反力"):
    m = re.search(r"^\s+" + re.escape(label) + r"\s+\d+ 项;.*?相对 ([\d.eE+-]+)\s+PASS",
                  dual_cmp_txt, re.M)
    check("CB3D27 " + label + " 对拍 PASS", bool(m),
          "相对=" + m.group(1) if m else "未找到 PASS 行")

# ---------------------------------------------------------------- 独立分担锚点

print("\n[3] 分担比例独立闭式锚点")
s = parse_sections(cable_txt)
coop_kv = dict(re.findall(r"([A-Za-z_][A-Za-z_0-9]*)=([^\s]+)",
                          s.get("COOPERATIVE", "")))
kern_stay = float(coop_kv["coop_stay_share_pct"])
kern_susp = float(coop_kv["coop_susp_share_pct"])
stay_calc, n_stay, n_cable = independent_share(cable_txt, model_json)
check("内核两段分担和=100%", abs(kern_stay + kern_susp - 100.0) < 1e-3,
      f"{kern_susp}+{kern_stay}")
check("独立重算 stay_share 与内核逐位一致",
      abs(stay_calc - kern_stay) < 1e-3,
      f"独立={stay_calc:.6f}% 内核={kern_stay:.4f}%")
check("斜拉索 20 根", n_stay == 20, str(n_stay))
check("CABLE 总数=主缆+吊索+斜拉", n_cable == 57, str(n_cable))
check("分担比例真实（>10%，远高于冻结算例 0.13%）",
      10.0 < kern_stay < 60.0, f"{kern_stay}%")
check("冻结算例 0.13% 口径仍如实登记", "0.13%" in read(
    ROOT / "cases" / "run_cases_combo.py"))

print("\n[3b] CB3D27 双索面分担比例独立闭式锚点")
dual_stay_calc, dual_n_stay, dual_n_cable = independent_share(
    dual_cable_txt, dual_model_json)
dual_kern_stay = float(dual_kv["coop_stay_share_pct"])
dual_kern_susp = float(dual_kv["coop_susp_share_pct"])
check("CB3D27 内核两段分担和=100%",
      abs(dual_kern_stay + dual_kern_susp - 100.0) < 1e-3,
      f"{dual_kern_susp}+{dual_kern_stay}")
check("CB3D27 独立重算 stay_share 与内核逐位一致",
      abs(dual_stay_calc - dual_kern_stay) < 1e-3,
      f"独立={dual_stay_calc:.6f}% 内核={dual_kern_stay:.4f}%")
check("CB3D27 斜拉索 8 根 / CABLE 总数 82",
      dual_n_stay == 8 and dual_n_cable == 82,
      f"stay={dual_n_stay} cable={dual_n_cable}")
check("CB3D27 双索面计入第二索面主缆/吊索（不误算为斜拉）",
      dual_n_stay == int(dual_kv["stay_cables"]), str(dual_n_stay))

# ---------------------------------------------------------------- coop_ok 语义

print("\n[4] coop_ok=0 诚实语义")
check("coop_ok=0 如实写出", int(coop_kv["coop_ok"]) == 0)
check("四类残差齐全", all(k in coop_kv for k in (
    "r_main", "r_stay", "r_girder", "r_tower")))
check("报告说明目标力未对齐（非求解失败）",
      "目标力未与" in cmp_txt and "非求解失败" in cmp_txt)
check("报告不把 coop_ok=0 当求解失败",
      "总判定: PASS" in cmp_txt and int(coop_kv["coop_ok"]) == 0)
check("CB3D27 coop_ok=0 同样如实写出", int(dual_kv["coop_ok"]) == 0)

# ---------------------------------------------------------------- 建造器边界

print("\n[5] 建造器边界（plane_count=1/2 放行，其他拒绝）")
single_cfg = dict(
    main_span=120.0, side_span=40.0, sag_ratio=0.10, panel=10.0,
    clearance=5.0, tower_below=6.0, n_tower_seg=4,
    B=12.0, h=3.0, tf=0.028, tw=0.020,
    q_deck=20e3, cable_dens=0.0, tower_dens=2500.0,
    side_hangers=True, anchor_offset=8.0,
    main_area_mm2=30000.0, hanger_area_mm2=5000.0,
    tower_b=2.0, tower_h=2.0,
    stay_per_side=5, stay_tension_main=0.5e6, stay_tension_side=0.75e6,
    susp_fraction=0.5, side_stay_ratio=0.5, plane_count=1)
single_model, meta = build_combo_3d(**single_cfg)
check("meta 派生量齐全（20 根斜拉索）",
      meta["stay_count"] == 20 and len(meta["stay_elems"]) == 20)
check("协作标记为 True", meta["combo_system"] is True)
check("单索面不被误判为双索面", cable_plane_count(single_model) == 1)

dual_cfg = dict(CASE_SPECS["CB3D27"]["cfg"])
dual, dmeta = build_combo_3d(**dual_cfg)
_, smeta = build_combo_3d(**dict(dual_cfg, plane_count=1))
check("plane_count=2 可构建并标记双索面",
      dmeta["plane_count"] == 2 and dmeta["cable_planes"] == 2
      and dmeta["susp_planes"] == 2)
check("cable_plane_count 判定双索面", cable_plane_count(dual) == 2)
ddat = dual.to_dat()
check("双索面 .dat 含 SYSTEM=COOP 与 *SUSP_BRIDGE_PLANE_2",
      "SYSTEM=COOP" in ddat and "*SUSP_BRIDGE_PLANE_2" in ddat)
check("双索面斜拉索数为同参单索面 2 倍",
      dmeta["stay_count"] == 2 * smeta["stay_count"],
      f"双={dmeta['stay_count']} 单={smeta['stay_count']}")
check("目标力按索面分摊且总量守恒",
      dmeta["stay_tension_main_per_cable"] * 2 == dmeta["stay_tension_main"]
      and dmeta["stay_tension_side_per_cable"] * 2 == dmeta["stay_tension_side"]
      and dmeta["stay_tension_main_per_cable"] * 2 == smeta["stay_tension_main"])
ten_by_elem = {c.elem: c.tension for c in dual.cable_bridge.cables}
detail_by_elem = {d["elem"]: d for d in dmeta["stay_detail"]}
main_ok = all(
    abs(ten_by_elem[e] - dmeta["stay_tension_main_per_cable"]) < 1e-6
    for e, d in detail_by_elem.items() if d["side"] == "main")
side_ok = all(
    abs(ten_by_elem[e] - dmeta["stay_tension_side_per_cable"]) < 1e-6
    for e, d in detail_by_elem.items() if d["side"] == "side")
check("每根斜拉索目标索力=分摊值",
      len(ten_by_elem) == dmeta["stay_count"] and main_ok and side_ok)
check("双索面协作分界节点按索面成对",
      len(dmeta["coop_boundary_nodes"]) == 2)
for bad in (0, 3):
    try:
        build_combo_3d(plane_count=bad)
        check(f"plane_count={bad} 仍显式拒绝", False, "未抛异常")
    except ValueError as e:
        check(f"plane_count={bad} 仍显式拒绝", "plane_count" in str(e))

# ---------------------------------------------------------------- 文档口径

print("\n[6] 文档口径对拍")
mx = read(ROOT / "能力边界矩阵.md")
check("能力矩阵未升格组合体系格子", "组合体系" in mx and "P" in mx)
es = read(ROOT / "cases" / "ENGINEERING_STATUS.md")
check("状态文档登记阶段 D", "CB3D25" in es or "阶段 D" in es)
check("状态文档登记 3A 双索面", "3A" in es and "plane_count=2" in es)
check("能力矩阵登记 3A 双索面且不升格", "3A" in mx and "plane_count=2" in mx)
spec = read(ROOT / "组合体系接入规格.md")
check("组合体系规格登记 3A 双索面放行", "3A" in spec and "plane_count=2" in spec)
driver = read(ROOT / "cases" / "run_cases_combo.py")
check("驱动登记 CB3D27 与双索面报告口径",
      "CB3D27" in driver and "combo_report_text" in driver)

# ---------------------------------------------------------------- 汇总

bad = [n for n, ok, _ in PASS if not ok]
print(f"\n汇总: {len(PASS) - len(bad)}/{len(PASS)} 通过"
      + (f"；失败: {bad}" if bad else ""))
sys.exit(1 if bad else 0)
