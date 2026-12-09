# -*- coding: utf-8 -*-
"""探针：定 Midas `SB` 截面的 (H,B) 顺序，以及**沿全局 Z 的构件局部轴**是否与 FEM 一致。

为什么还要再定一次
------------------
`frame_a` 对拍已经不发散（约束串修好之后），但残差是"逐方向不一致的比例"
（平动 ≈0.60/0.64、竖向 ≈0.195）。纯荷载口径差只会给出**同一个**比例；逐方向
不同说明是**刚度按方向错配**，只可能来自两处：

1. `SB` 的参数顺序（H,B 还是 B,H）——决定 Iyy/Izz 谁是谁；
2. 沿全局 Z 构件的局部轴约定 —— 决定"绕哪根轴弯"用 Iyy 还是 Izz。
   FEM-Eigen `beam3DTransformation`：ex∥Z 时退化，取 ez=(0,1,0)、
   ey=ez×ex=(1,0,0)、再 ez=ex×ey=(0,1,0)，即 **局部 y ∥ 全局 X、局部 z ∥ 全局 Y**。
   Midas 对退化方向的约定未必相同。

判别设计（逐层排除，每层都能独立证伪）
--------------------------------------
A 方截面 L 形（Iy=Iz，对任何 Iy/Iz 互换免疫）→ 只验几何/约束/单位/E 是否同口径；
B 矩形 L 形，vSIZE 两种顺序各跑一次 → 定 SB 的顺序；
C 沿 X 的水平悬臂（无竖向构件）→ 剥掉"竖向局部轴"因素，只留截面顺序；
D 竖向悬臂 + 全局 X 荷载 → 同一截面两侧，看用 Iyy 还是 Izz 抗弯；
E 竖向悬臂 + 全局 Y 荷载 → D 的镜像，闭合验证"严格互换"而不是"单向偏移"；
F 沿 Y 的水平悬臂（非退化方向）→ 确认只有沿 Z 是特例。

会话复用
--------
Midas 一个会话里连续 `/doc/new` + `/doc/anal` 到第 6~7 个文档后，`/post/table`
会一律报 `no analysis result`（但 `.OUT`/`.CA1` 照写），是**结果管道**的退化，
不是模型问题。因此本探针**只建一个文档**，每个用例前用 `DELETE /db/*` 清表重建。
"""

from __future__ import annotations

import sys
import warnings
from pathlib import Path

warnings.filterwarnings("ignore")
ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from model_spec_3d import (Boundary3D, Element3D, ElemTypeDef3D, Material3D,   # noqa: E402
                           ModelSpec3D, NodalLoad3D, Node3D, RealConst3D, Stage3D)
import solver_3d                                    # noqa: E402

TONF = 9806.65
E_PA = 3.25e10
P = 1.0e5                       # N
OUT = ROOT / "out" / "midas_ext"
TABLES = ("/db/CNLD", "/db/CONS", "/db/ELEM", "/db/NODE", "/db/SECT", "/db/MATL",
          "/db/GRUP", "/db/BNGR", "/db/STLD", "/db/LDGR", "/db/STAG")
KEY6 = {1: "DX", 2: "DY", 3: "DZ", 4: "RX", 5: "RY", 6: "RZ"}


def rect(h: float, b: float) -> tuple[float, float, float]:
    """(A, Iyy, Izz)；Iyy = B·H³/12（绕 y 弯），Izz = H·B³/12。"""
    return b * h, b * h ** 3 / 12.0, h * b ** 3 / 12.0


def spec_of(pts, bars, fixed, loads, h, b) -> ModelSpec3D:
    A, iy, iz = rect(h, b)
    return ModelSpec3D(
        nodes=[Node3D(id=i + 1, x=p[0], y=p[1], z=p[2]) for i, p in enumerate(pts)],
        materials=[Material3D(id=1, E=E_PA, dens=0.0)],
        reals=[RealConst3D(id=1, A=A, IY=iy, IZ=iz, J=1e-3, G=E_PA / 2.6)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=i + 1, etype=1, n1=n1, n2=n2)
                  for i, (n1, n2) in enumerate(bars)],
        boundaries=[Boundary3D(node=n, dofs=d) for n, d in fixed],
        stages=[Stage3D(id=1, activate=[i + 1 for i in range(len(bars))],
                        loads=[NodalLoad3D(node=n, dof=d, value=v)
                               for n, d, v in loads])],
    )


def fem(spec: ModelSpec3D) -> dict[tuple[int, int], float]:
    res = solver_3d.solve(spec, kind="grillage3d")
    return {k: v[0] for k, v in res.disp.items()} if res.ok else {}


def rows_of(data):
    if isinstance(data, dict):
        for v in data.values():
            if isinstance(v, dict) and "HEAD" in v and "DATA" in v:
                return [dict(zip(v["HEAD"], r)) for r in v["DATA"]]
    return []


def reset(api) -> None:
    for t in TABLES:
        api._req("DELETE", t, None, timeout=60)


def build(api, spec: ModelSpec3D, v1: float, v2: float) -> None:
    """v1/v2 是**写给 Midas 的 vSIZE 前两个数**，故意与 h/b 解耦，以便试两种顺序。"""
    R = lambda p, b_, t=60: api._req("POST", p, b_, timeout=t)          # noqa: E731
    R("/db/MATL", {"Assign": {"1": {"TYPE": "USER", "NAME": "M1", "PARAM": [
        {"P_TYPE": 2, "ELAST": round(E_PA / TONF, 6), "POISN": 0.2,
         "THERMAL": 1.0e-5, "DEN": 0.0, "MASS": 0.0}]}}})
    R("/db/SECT", {"Assign": {"1": {
        "SECTTYPE": "DBUSER", "SECT_NAME": "S1",
        "SECT_BEFORE": {"OFFSET_PT": "CC", "SHAPE": "SB",
                        "USE_SHEAR_DEFORM": False, "USE_WARPING_EFFECT": False,
                        "SECT_I": {"vSIZE": [v1, v2, 0, 0, 0, 0, 0, 0],
                                   "BUILT_FLAG": 0}}}}})
    R("/db/NODE", {"Assign": {str(n.id): {"X": n.x, "Y": n.y, "Z": n.z}
                              for n in spec.nodes}})
    R("/db/ELEM", {"Assign": {str(e.id): {"TYPE": "BEAM", "MATL": 1, "SECT": 1,
                                          "NODE": [e.n1, e.n2], "ANGLE": 0.0}
                              for e in spec.elements}})
    R("/db/GRUP", {"Assign": {"1": {
        "NAME": "SG1", "P_TYPE": 0,
        "N_LIST": [n.id for n in spec.nodes],
        "E_LIST": [e.id for e in spec.elements]}}})
    R("/db/BNGR", {"Assign": {"1": {"NAME": "BG1", "AUTOTYPE": 0}}})
    R("/db/STLD", {"Assign": {"1": {"NAME": "P1", "TYPE": "D", "DESC": "probe"}}})
    R("/db/LDGR", {"Assign": {"1": {"NAME": "LG1", "LCNAME": ["P1"]}}})
    cons: dict[str, list[dict]] = {}
    for bd in spec.boundaries:
        bits = ["0"] * 6
        for d in range(bd.dofs[0], bd.dofs[1] + 1):
            bits[d - 1] = "1"
        cons.setdefault(str(bd.node), []).append(
            {"ID": 1, "GROUP_NAME": "BG1", "CONSTRAINT": "".join(bits) + "0"})
    for n, items in cons.items():
        R("/db/CONS", {"Assign": {n: {"ITEMS": items}}})
    ld: dict[str, list[dict]] = {}
    for st in spec.stages:
        for x in st.loads:
            ld.setdefault(str(x.node), []).append(
                {"ID": len(ld.get(str(x.node), [])) + 1, "LCNAME": "P1",
                 "GROUP_NAME": "LG1", "FX": 0.0, "FY": 0.0, "FZ": 0.0,
                 "MX": 0.0, "MY": 0.0, "MZ": 0.0})
            ld[str(x.node)][-1][KEY6[x.dof]] = round(x.value / TONF, 6)
    for n, items in ld.items():
        R("/db/CNLD", {"Assign": {n: {"ITEMS": items}}})
    R("/db/STAG", {"Assign": {"1": {
        "NAME": "CS1", "DURATION": 0.0, "bSV_RSLT": True,
        "ACT_ELEM": [{"GRUP_NAME": "SG1", "AGE": 0.0}],
        "ACT_BNGR": [{"BNGR_NAME": "BG1", "POS": "ORIGINAL"}],
        "ACT_LOAD": [{"LOAD_NAME": "LG1", "DAY": "FIRST"}]}}})


def probe(api, tag: str, spec: ModelSpec3D, v1: float, v2: float,
          watch: tuple[int, int]) -> None:
    reset(api)
    build(api, spec, v1, v2)
    r = api._req("POST", "/doc/anal", {}, timeout=300)
    if "complete" not in str(r["data"]).lower():
        print(f"  {tag:<10} 分析未接受：{str(r['data'])[:90]}")
        return
    raw = api._req("POST", "/post/table", {"Argument": {
        "TABLE_NAME": "cmp", "TABLE_TYPE": "DISPLACEMENTG",
        "LOAD_CASE_NAMES": ["P1(ST)"],
        "STYLES": {"FORMAT": "Scientific", "PLACE": 12},
        "COMPONENTS": ["Node", "DX", "DY", "DZ", "RX", "RY", "RZ"],
        "UNIT": {"DIST": "M", "FORCE": "N"}}}, timeout=180)["data"]
    if not rows_of(raw):
        print(f"  {tag:<10} 结果表为空：{str(raw)[:90]}")
        return
    n, dof = watch
    row = next((x for x in rows_of(raw)
                if int(float(x.get("Node", 0) or 0)) == n), None)
    if row is None:
        print(f"  {tag:<10} 结果表里没有节点 {n}")
        return
    mv = float(row.get(KEY6[dof], 0) or 0)
    fv = fem(spec).get((n, dof), float("nan"))
    rel = abs(mv - fv) / max(abs(mv), abs(fv), 1e-14)
    flag = "✅" if rel < 1e-4 else ("≈" if rel < 1e-2 else "❌")
    print(f"  {tag:<10} {KEY6[dof]}@{n}  Midas {mv:+.7e}  FEM {fv:+.7e}  "
          f"rel {rel:.2e}  {flag}")


def main() -> int:
    from midas_api_client import MidasAPI
    api = MidasAPI(timeout=300)
    api._req("POST", "/doc/new", {}, timeout=60)

    print("A 方截面 L 形（竖柱 5m + 水平 5m，0.5×0.5，端部 FX=1e5 N）")
    print("  —— Iy=Iz，对任何 Iy/Iz 互换免疫；只验几何/约束/单位/E")
    probe(api, "A DX", spec_of([(0, 0, 0), (0, 0, 5), (5, 0, 5)], [(1, 2), (2, 3)],
                               [(1, (1, 6))], [(3, 1, P)], 0.5, 0.5), .5, .5, (3, 1))
    probe(api, "A DZ", spec_of([(0, 0, 0), (0, 0, 5), (5, 0, 5)], [(1, 2), (2, 3)],
                               [(1, (1, 6))], [(3, 1, P)], 0.5, 0.5), .5, .5, (3, 3))

    print("B 矩形 L 形（h=0.8 b=0.3，端部 FX=1e5 N）—— 试两种 vSIZE 顺序")
    L = ([(0, 0, 0), (0, 0, 5), (5, 0, 5)], [(1, 2), (2, 3)],
         [(1, (1, 6))], [(3, 1, P)])
    probe(api, "B [h,b]", spec_of(*L, 0.8, 0.3), 0.8, 0.3, (3, 1))
    probe(api, "B [b,h]", spec_of(*L, 0.8, 0.3), 0.3, 0.8, (3, 1))

    print("C 沿 X 水平悬臂（h=0.8 b=0.3，端部 FZ=-1e5 N）—— 无竖向构件")
    C = ([(0, 0, 0), (5, 0, 0)], [(1, 2)], [(1, (1, 6))], [(2, 3, -P)])
    probe(api, "C [h,b]", spec_of(*C, 0.8, 0.3), 0.8, 0.3, (2, 3))
    probe(api, "C [b,h]", spec_of(*C, 0.8, 0.3), 0.3, 0.8, (2, 3))

    print("D 竖向悬臂（0.8×0.3，L=5m，端部 FX=1e5 N）—— 同截面两侧")
    D = ([(0, 0, 0), (0, 0, 5)], [(1, 2)], [(1, (1, 6))], [(2, 1, P)])
    probe(api, "D FX", spec_of(*D, 0.8, 0.3), 0.8, 0.3, (2, 1))

    print("E 竖向悬臂（0.8×0.3，L=5m，端部 FY=1e5 N）—— D 的镜像")
    E = ([(0, 0, 0), (0, 0, 5)], [(1, 2)], [(1, (1, 6))], [(2, 2, P)])
    probe(api, "E FY", spec_of(*E, 0.8, 0.3), 0.8, 0.3, (2, 2))

    print("F 沿 Y 水平悬臂（0.8×0.3，端部 FZ=-1e5 N）—— 非退化方向对照")
    F = ([(0, 0, 0), (0, 5, 0)], [(1, 2)], [(1, (1, 6))], [(2, 3, -P)])
    probe(api, "F [h,b]", spec_of(*F, 0.8, 0.3), 0.8, 0.3, (2, 3))

    print("\n闭合解：EIyy=3.25e10×0.0128 → δ=PL³/3EIyy=1.0016e-02 m；"
          "EIzz=3.25e10×0.0018 → δ=7.1225e-02 m（比值 0.0128/0.0018=7.111）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
