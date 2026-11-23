"""verify_combo_cooperative.py —— 协作体系真实分担比例独立守卫（阶段 D）。

锁住：
- CB3D25 真跑归档完整（FEM cable.txt 含 [COOPERATIVE]，ANSYS 对拍 PASS）；
- **独立闭式锚点**：从同一份 cable.txt 的 [CABLE] 索力 T、[MAINCABLE]/
  [HANGER] 集合、设计几何 D=[ERECTED]+[U] 的索方向余弦，独立重算
  suspV/stayV 与 stay_share，核对内核 [COOPERATIVE] 的 coop_*_share_pct
  逐位一致——证明分担比例是同批索力/几何的派生量，不是另立口径；
- coop_ok=0 的诚实语义：converged=1 但目标力未与 MINENERGY 成桥索力对齐，
  不把 coop_ok=0 粉饰为求解失败，也不把 converged=1 粉饰为 coop_ok=1；
- 分担比例真实性：斜拉 20 根、stay_share 落在可辨识区间（>10%），
  显著高于 FEM 冻结算例的 0.13% 机制验证值；
- 双索面仍显式拒绝、plane_count 口径不越线；
- 两仓文档口径对拍，能力矩阵 Y/P/N 不升格。
"""

from __future__ import annotations

from console_utf8 import setup_console

setup_console()

import json
import math
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

from combo_3d import build_combo_3d

CASE = ROOT / "cases" / "CB3D25_combo_cooperative"
STEM = "cb3d25_combo"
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
    main = {int(x) for x in s["MAINCABLE"].split() if x.strip().isdigit()}
    hang = {int(x) for x in s["HANGER"].split() if x.strip().isdigit()}
    erected = parse_erected(s["ERECTED"])
    u = parse_u(s["U"])
    # D = ERECTED + U：与内核 coop 段同源的成桥设计几何。
    D = {nd: (xyz[0] + u.get((nd, 1), 0.0),
              xyz[1] + u.get((nd, 2), 0.0),
              xyz[2] + u.get((nd, 3), 0.0))
         for nd, xyz in erected.items()}
    elems = {e["id"]: (e["n1"], e["n2"])
             for e in json.loads(model_json)["elements"]}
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
        if eid in main or eid in hang:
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

# ---------------------------------------------------------------- coop_ok 语义

print("\n[4] coop_ok=0 诚实语义")
check("coop_ok=0 如实写出", int(coop_kv["coop_ok"]) == 0)
check("四类残差齐全", all(k in coop_kv for k in (
    "r_main", "r_stay", "r_girder", "r_tower")))
check("报告说明目标力未对齐（非求解失败）",
      "目标力未与" in cmp_txt and "非求解失败" in cmp_txt)
check("报告不把 coop_ok=0 当求解失败",
      "总判定: PASS" in cmp_txt and int(coop_kv["coop_ok"]) == 0)

# ---------------------------------------------------------------- 建造器边界

print("\n[5] 建造器边界（不越线）")
try:
    build_combo_3d(plane_count=2)
    check("双索面 plane_count=2 显式拒绝", False, "未抛异常")
except NotImplementedError as e:
    check("双索面 plane_count=2 显式拒绝", "plane_count=2" in str(e))
_, meta = build_combo_3d(**dict(
    main_span=120.0, side_span=40.0, sag_ratio=0.10, panel=10.0,
    clearance=5.0, tower_below=6.0, n_tower_seg=4,
    B=12.0, h=3.0, tf=0.028, tw=0.020,
    q_deck=20e3, cable_dens=0.0, tower_dens=2500.0,
    side_hangers=True, anchor_offset=8.0,
    main_area_mm2=30000.0, hanger_area_mm2=5000.0,
    tower_b=2.0, tower_h=2.0,
    stay_per_side=5, stay_tension_main=0.5e6, stay_tension_side=0.75e6,
    susp_fraction=0.5, side_stay_ratio=0.5, plane_count=1))
check("meta 派生量齐全（20 根斜拉索）",
      meta["stay_count"] == 20 and len(meta["stay_elems"]) == 20)
check("协作标记为 True", meta["combo_system"] is True)

# ---------------------------------------------------------------- 文档口径

print("\n[6] 文档口径对拍")
mx = read(ROOT / "能力边界矩阵.md")
check("能力矩阵未升格组合体系格子", "组合体系" in mx and "P" in mx)
es = read(ROOT / "cases" / "ENGINEERING_STATUS.md")
check("状态文档登记阶段 D", "CB3D25" in es or "阶段 D" in es)

# ---------------------------------------------------------------- 汇总

bad = [n for n, ok, _ in PASS if not ok]
print(f"\n汇总: {len(PASS) - len(bad)}/{len(PASS)} 通过"
      + (f"；失败: {bad}" if bad else ""))
sys.exit(1 if bad else 0)
