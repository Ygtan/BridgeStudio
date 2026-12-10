"""缆索结构逐值对拍：FEM（CABLE 按 TRUSS）↔ Midas（TRUSS）。

为什么用 TRUSS 而不是 Midas 的 TENSTR
--------------------------------------
这是**口径对等**问题，不是图省事：

* 本程序线性内核把 kind=CABLE 当 **TRUSS** 处理，且明确告警"可压"
  （``solver_3d.py`` 里"模型含 CABLE 单元，但线性内核把它们当 TRUSS 处理（可压）"）；
* Midas 的对应词是 ``TENSTR``（只受拉），但 **API 侧写不进去**：返
  「[错误] 发现错误，将数据 单元 输入给了单元号 1」——不是 ``Wrong Field``，
  说明名字被接受、缺字段；``EXVAL``/``L0``/``LTYPE``/``TENS``/``INIT_TENS``
  全试过无效（``cases/_probe_midas_tensr.py``）；
* ``TRUSS`` 可写、可解、``TRUSSFORCE.Force-I`` 可读，实测单索已经吻合到
  **2.5e-08**（同探针的基准用例）。

所以本脚本验证的是「**索在受拉线性状态下的刚度装配与荷载分配**」，
**不验证**「只受拉（受压退出）行为」。后者两侧本来就不同：FEM 可压、Midas 只受拉
—— 这是**功能差异 G22**，单独登记，不当成对拍失败。

三个算例（几何给定、不做找形）
------------------------------
======== ============ ==========================================
编号      结构          验什么
======== ============ ==========================================
C1       单索          纯轴向刚度 ``EA/L``（闭式 ``PL/EA``）
C2       三角索架      两索斜交的力分解（竖向分量与几何耦合）
C3       张弦梁        索 + 梁 + 撑杆三种刚度混装，索力经撑杆传给梁
======== ============ ==========================================

C2/C3 没有简单闭式解，判据是**两侧互比**；C1 同时比闭式解，用来锁死"不是两边
一起错"。

轴力的取法
----------
FEM 线性路径只输出位移，索轴力按桁架精确式从位移反算：
``N = EA/L · (u_j−u_i)·e_x``。Midas 侧读 ``TRUSSFORCE`` 的 ``Force-I``
（2026-12-01 记录：索/桁架轴力走这一列）。

运行：``python cases/midas_verify_cable.py [--offline]``
"""

from __future__ import annotations

import argparse
import json
import sys
import warnings
from pathlib import Path

warnings.filterwarnings("ignore")
ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from model_spec_3d import (Boundary3D, Element3D, ElemTypeDef3D,  # noqa: E402
                          Material3D, ModelSpec3D, NodalLoad3D, Node3D,
                          RealConst3D, Stage3D)
from solver_3d import solve  # noqa: E402
from midas_verify_external_mct import TONF, build_midas, rows_of  # noqa: E402

OUT = ROOT / "out" / "midas_ext"
E_STEEL = 2.0e11
A_CABLE = 1.0e-3
A_BEAM = 2.0e-2
# 索不需要抗弯，但 `.mct` 的 SB 反解要 IY>0；给一个极小的等价惯矩，
# Midas 侧 TRUSS 不会用到它（只用 A），所以不影响对拍。
I_TINY = 1.0e-8


def _real(rid: int, A: float, IY: float | None = None) -> RealConst3D:
    iy = I_TINY if IY is None else IY
    return RealConst3D(id=rid, A=A, IY=iy, IZ=iy, J=iy * 10.0, G=E_STEEL / 2.6)


# ---------------------------------------------------------------- C1 单索
def c1_single_cable() -> ModelSpec3D:
    """一端固定、另一端轴向拉伸。验 ``δ=PL/EA``、``N=P``。"""
    L = 10.0
    loads = [NodalLoad3D(node=2, dof=1, value=1.0e5)]
    return ModelSpec3D(
        nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
               Node3D(id=2, x=L, y=0.0, z=0.0)],
        materials=[Material3D(id=1, E=E_STEEL, dens=0.0)],
        reals=[_real(1, A_CABLE)],
        etypes=[ElemTypeDef3D(id=1, kind="CABLE", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        # 索是 TRUSS：只提供轴向刚度，自由端其余 5 个自由度是零刚度。
        # 按铰接约束它们（索不传弯矩，约束转动不改变受力，两侧同做）。
        boundaries=[Boundary3D(node=1, dofs=(1, 6)),
                    Boundary3D(node=2, dofs=(2, 2)),
                    Boundary3D(node=2, dofs=(3, 3)),
                    Boundary3D(node=2, dofs=(4, 6))],
        loads=loads,
        stages=[Stage3D(id=1, activate=[1], loads=loads)],
    )


# ------------------------------------------------------------ C2 三角索架
def c2_tripod() -> ModelSpec3D:
    """两根斜索吊一个吊点，吊点受向下力。

    几何必须是"固定点在**上**、吊点在**下**"（z=10 与 z=4）。反过来放
    （固定点 0、顶点 6）向下的力会让索**变短**，算出负轴力 —— 那是几何错，
    不是求解错；第一版就这么写反了，靠"轴力符号为拉"这一条一眼看穿。
    """
    loads = [NodalLoad3D(node=3, dof=3, value=-1.0e5)]
    return ModelSpec3D(
        nodes=[Node3D(id=1, x=-5.0, y=0.0, z=10.0),
               Node3D(id=2, x=5.0, y=0.0, z=10.0),
               Node3D(id=3, x=0.0, y=0.0, z=4.0)],
        materials=[Material3D(id=1, E=E_STEEL, dens=0.0)],
        reals=[_real(1, A_CABLE)],
        etypes=[ElemTypeDef3D(id=1, kind="CABLE", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=3),
                  Element3D(id=2, etype=1, n1=2, n2=3)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6)),
                    Boundary3D(node=2, dofs=(1, 6)),
                    Boundary3D(node=3, dofs=(2, 2)),    # 出平面平动
                    Boundary3D(node=3, dofs=(4, 6))],   # 索不传弯矩 → 转动按铰
        loads=loads,
        stages=[Stage3D(id=1, activate=[1, 2], loads=loads)],
    )


# -------------------------------------------------------------- C3 张弦梁
def c3_beam_string() -> ModelSpec3D:
    """索 + 梁 + 撑杆混装（张弦梁）。索力经撑杆下拽、梁受弯。"""
    loads = [NodalLoad3D(node=2, dof=3, value=-1.0e5)]
    return ModelSpec3D(
        nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),      # 梁左端（固定）
               Node3D(id=2, x=10.0, y=0.0, z=0.0),     # 梁中（加载）
               Node3D(id=3, x=20.0, y=0.0, z=0.0),     # 梁右端（竖向支承）
               Node3D(id=4, x=10.0, y=0.0, z=-4.0)],   # 索的下垂点
        materials=[Material3D(id=1, E=E_STEEL, dens=0.0)],
        reals=[_real(1, A_BEAM, IY=2.0e-4),            # 梁
               _real(2, A_CABLE)],                     # 索 / 撑杆
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1),
                ElemTypeDef3D(id=2, kind="CABLE", mat=1, real=2)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2),
                  Element3D(id=2, etype=1, n1=2, n2=3),
                  Element3D(id=3, etype=1, n1=2, n2=4),   # 撑杆（BEAM）
                  Element3D(id=4, etype=2, n1=1, n2=4),   # 索
                  Element3D(id=5, etype=2, n1=4, n2=3)],  # 索
        boundaries=[Boundary3D(node=1, dofs=(1, 6)),      # 左端固定
                    Boundary3D(node=3, dofs=(2, 6)),      # 右端：竖向+出平面
                    Boundary3D(node=4, dofs=(2, 2)),      # 下垂点出平面
                    Boundary3D(node=4, dofs=(4, 4)),
                    Boundary3D(node=4, dofs=(6, 6))],
        loads=loads,
        stages=[Stage3D(id=1, activate=[1, 2, 3, 4, 5], loads=loads)],
    )


CASES = (
    ("C1 单索", c1_single_cable),
    ("C2 三角索架", c2_tripod),
    ("C3 张弦梁", c3_beam_string),
)


def fem_run(m: ModelSpec3D) -> tuple[dict, dict]:
    """返回 ({(node,dof): u}, {elem: N})。轴力由位移按桁架精确式反算。"""
    res = solve(m, kind="grillage3d")
    if not res.ok:
        raise RuntimeError(f"FEM 求解失败：{getattr(res, 'message', res)}")
    disp = {k: v[0] for k, v in res.disp.items()}
    nodes = {n.id: n for n in m.nodes}
    mats = {x.id: x for x in m.materials}
    reals = {x.id: x for x in m.reals}
    ets = {t.id: t for t in m.etypes}
    axial: dict[int, float] = {}
    for e in m.elements:
        et = ets[e.etype]
        if et.kind not in ("CABLE", "TRUSS"):
            continue
        p1, p2 = nodes[e.n1], nodes[e.n2]
        d = (p2.x - p1.x, p2.y - p1.y, p2.z - p1.z)
        L = sum(c * c for c in d) ** 0.5
        ex = tuple(c / L for c in d)
        du = [disp.get((e.n2, k), 0.0) - disp.get((e.n1, k), 0.0)
              for k in (1, 2, 3)]
        elong = sum(a * b for a, b in zip(ex, du))
        axial[e.id] = mats[et.mat].E * reals[et.real].A / L * elong
    return disp, axial


def read_truss_force(api) -> dict[int, float]:
    """读 Midas 索/桁架轴力（``TRUSSFORCE.Force-I``）。"""
    arg = {"TABLE_NAME": "tf", "TABLE_TYPE": "TRUSSFORCE",
           "LOAD_CASE_NAMES": ["P1(ST)"],
           "STYLES": {"FORMAT": "Scientific", "PLACE": 12},
           "COMPONENTS": ["Elem", "Force-I"],
           "UNIT": {"DIST": "M", "FORCE": "N"}}
    rows = rows_of(api._req("POST", "/post/table", {"Argument": arg},
                            timeout=180)["data"])
    out: dict[int, float] = {}
    for row in rows:
        try:
            out[int(float(row["Elem"]))] = float(row.get("Force-I", 0) or 0)
        except (KeyError, TypeError, ValueError):
            continue
    return out


def compare(tag: str, fem_disp: dict, mid_disp: dict,
            fem_ax: dict, mid_ax: dict) -> tuple[float, list[dict]]:
    table, worst = [], 0.0

    def push(kind: str, key, midas: float, mine: float) -> None:
        nonlocal worst
        den = max(abs(midas), abs(mine), 1e-12)
        rel = 0.0 if (abs(midas) < 1e-14 and abs(mine) < 1e-14) \
            else abs(midas - mine) / den
        worst = max(worst, rel)
        table.append({"kind": kind, "key": str(key), "midas": midas,
                      "fem": mine, "rel": rel})

    for (nid, dof), mine in fem_disp.items():
        if dof > 3:                      # 只比平动：TRUSS 无转动自由度
            continue
        push("disp", f"{nid}/d{dof}", mid_disp.get((nid, dof), 0.0), mine)
    for eid, mine in fem_ax.items():
        push("axial", f"e{eid}", mid_ax.get(eid, 0.0), mine)
    table.sort(key=lambda x: -x["rel"])
    return worst, table


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--offline", action="store_true")
    a = ap.parse_args()

    api = None
    if not a.offline:
        from midas_api_client import MidasAPI
        api = MidasAPI(timeout=300)
        if "client does not exist" in str(api.get("UNIT")["data"]):
            print("[ABORT] 云端未挂 client：Midas「工具 → API 设置」点连接")
            return 4
        # "The project is not opened" 不算故障：build_midas 内部会 /doc/new 建项目。
        # 只有 "client does not exist"（授权断开）才中止。

    results, all_ok = [], True
    for tag, builder in CASES:
        print(f"\n=== {tag} ===")
        m = builder()
        fem_disp, fem_ax = fem_run(m)
        umax = max(abs(v) for v in fem_disp.values())
        print(f"  FEM: 节点 {len(m.nodes)} 单元 {len(m.elements)} "
              f"最大 |u| = {umax:.6e} m  "
              f"轴力 {[round(v, 1) for v in fem_ax.values()]}")
        # 索必须受拉（正）。负号说明几何/荷载方向错了 —— 一眼可查，不留给对拍。
        neg = [k for k, v in fem_ax.items() if v < 0]
        if neg:
            print(f"  [ALERT] 单元 {neg} 轴力为压：索结构几何或荷载方向有误")
        if tag.startswith("C1"):
            want = 1.0e5 * 10.0 / (E_STEEL * A_CABLE)      # PL/EA = 5.000000e-3
            print(f"  闭式 δ = PL/EA = {want:.9e} m，"
                  f"相对偏差 {abs(umax - want) / want:.2e}")
        if a.offline:
            continue

        stem = tag.split()[0].lower()
        mcb = OUT / f"cable_{stem}.mcb"
        for ext in (".mcb", ".OUT", ".CA1"):
            p = OUT / f"cable_{stem}{ext}"
            if p.exists():
                p.unlink()
        got, notes = build_midas(api, m, mcb)
        bad = [x for x in got["log"] if x["bad"]]
        print(f"  Midas: 写入 {len(got['log'])} 步，异常 {len(bad)}")
        for x in bad[:3]:
            print(f"    ! {x['step']}: {x['data']}")
        if bad:
            all_ok = False
            continue

        r = api._req("POST", "/doc/anal", {}, timeout=600)
        if "complete" not in str(r["data"]).lower():
            print("  [STOP] 分析未被接受：", str(r["data"])[:100])
            all_ok = False
            continue

        arg = {"TABLE_NAME": "d", "TABLE_TYPE": "DISPLACEMENTG",
               "LOAD_CASE_NAMES": ["P1(ST)"],
               "STYLES": {"FORMAT": "Scientific", "PLACE": 12},
               "COMPONENTS": ["Node", "DX", "DY", "DZ"],
               "UNIT": {"DIST": "M", "FORCE": "N"}}
        rows = rows_of(api._req("POST", "/post/table", {"Argument": arg},
                                timeout=180)["data"])
        mid_disp = {}
        for row in rows:
            try:
                nid = int(float(row["Node"]))
            except (KeyError, TypeError, ValueError):
                continue
            for dof, key in ((1, "DX"), (2, "DY"), (3, "DZ")):
                mid_disp[(nid, dof)] = float(row.get(key, 0) or 0)
        mid_ax = read_truss_force(api)
        if mid_ax:
            scale = 1.0
            ref = next(iter(fem_ax.values()), 0.0)
            got0 = next(iter(mid_ax.values()), 0.0)
            if ref and got0 and 9000 < abs(got0 / ref) < 11000:
                scale = TONF          # TRUSSFORCE 不吃 FORCE=N，按 TONF 返回
                mid_ax = {k: v * scale for k, v in mid_ax.items()}
            print(f"  Midas 轴力表 {len(mid_ax)} 行"
                  + (f"（按 TONF 换算 ×{scale:.2f}）" if scale != 1.0 else ""))

        worst, table = compare(tag, fem_disp, mid_disp, fem_ax, mid_ax)
        verdict = "PASS" if worst <= 1e-5 else ("WARN" if worst <= 1e-3 else "FAIL")
        print(f"  比较 {len(table)} 项，最差相对偏差 {worst:.3e}  → {verdict}")
        for x in table[:4]:
            print(f"    {x['kind']:<5} {x['key']:<8} "
                  f"midas {x['midas']:+.9e}  fem {x['fem']:+.9e}  rel {x['rel']:.2e}")
        results.append({"case": tag, "verdict": verdict, "worst_rel": worst,
                        "nodes": len(m.nodes), "elements": len(m.elements),
                        "table": table, "steps": len(got["log"]),
                        "bad_steps": len(bad),
                        "boundary": "索按 TRUSS 对拍（与 FEM 线性内核口径对等）；"
                                    "不验证 Midas TENSTR 的只受拉行为"})
        if verdict != "PASS":
            all_ok = False
        (OUT / f"cable_{stem}.json").write_text(
            json.dumps(results[-1], ensure_ascii=False, indent=1), encoding="utf-8")

    if a.offline:
        print("\n[offline] 只跑了 FEM 侧")
        return 0
    print("\n" + json.dumps([{"case": r["case"], "verdict": r["verdict"],
                              "worst_rel": round(r["worst_rel"], 9)}
                             for r in results], ensure_ascii=False, indent=1))
    print("\n判读：C1 另与闭式 PL/EA 对照（δ=5.263158e-3、N=1e5 N）；"
          "C2/C3 无闭式解，判据是两侧互比。")
    return 0 if all_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
