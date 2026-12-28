#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""FEM-Eigen (BridgeStudio) ↔ Midas Civil 专用数据传递换算层。

为什么单独写这一层
------------------
``mct_io.py`` 做的是「整份模型格式互导」，它把 Midas 的 TENSTR 映射成
FEM 的 CABLE，但**不搬运无应力索长**：MCT 的 ``*ELEMENT`` 行没有
NON_LEN 字段，导出的索一律退化成几何长（L0=L），于是任何依赖初始索长 /
初张力的对拍都失去共同起点。本模块专门补这一环，只做**数据传递**，
不碰内核、不改生产导出链、不假装两种求解器等价。

三个必须显式钉死的口径
----------------------
1. **L0 的唯一权威表示是 FEM 侧绝对米数**（``*EN ... L0=`` 或
   ``RealConst3D.L0``）。所有换算都从它出发，不引入第二套真值。

2. **Midas ``NON_LEN`` 同名字段有两种单位**（用 Wizard 真实数据核实过，
   见 ``cases/midas_validation_report.md`` §21）：

   * ``LU_RATIO``：无量纲 Lu = L0 / chord，官方 API 文档规定范围 0.5~1.5，
     ``/db/ELEM`` 写入时按此解释；
   * ``ABS_LENGTH``：绝对米数，Wizard 建模后 ``/db/ELEM`` 回读值
     （实测 elem 1 chord=19.509038 m、NON_LEN=19.502951 m，比值 0.999688）。

   两者相差一个 chord 因子。**本模块要求调用方显式声明 ``convention``**，
   ``detect_convention()`` 只给候选与歧义告警，不替用户做决定。

3. **初应变以 L0 为分母**：``eps0 = (chord - L0) / L0``（Lagrangian 工程
   应变，与 FEM 共转列式 ``N = EA/L0*(Ln-L0)``、ANSYS ``INISTATE,EPEL``
   同源）。写成 ``(chord-L0)/chord`` 就与 ANSYS 链不同源，差 O(eps²)。

换算闭环
--------
    L0  ── l0_to_eps0 ──>  eps0  ── eps0_to_l0 ──>  L0
    L0  ── l0_to_nonlen(LU_RATIO) ──>  Lu ── nonlen_to_l0 ──>  L0
    L0  ── l0_to_nonlen(ABS_LENGTH) ──>  L0 (恒等)

所有函数都是纯函数，roundtrip 误差应在 1e-14 相对量级；``verify_fem_midas_
transfer.py`` 用 CB3D14 七个 L0 与 Wizard 81 根索做了逐位往返验证。

用法
----
    from fem_midas_transfer import (
        CableLength, NonLenConvention,
        l0_to_nonlen, nonlen_to_l0, l0_to_eps0, eps0_to_l0,
        fem_to_midas_db, midas_db_to_fem, detect_convention,
    )

    cl = CableLength(elem_id=3001, L0=18.6384888, chord=18.64839093)
    lu = l0_to_nonlen(cl, NonLenConvention.LU_RATIO)
    assert abs(nonlen_to_l0(lu, cl.chord, NonLenConvention.LU_RATIO)
               - cl.L0) < 1e-14

命令行::

    python fem_midas_transfer.py selftest
    python fem_midas_transfer.py l0-to-nonlen 18.6384888 18.64839093 LU_RATIO
    python fem_midas_transfer.py nonlen-to-l0 0.9994689 18.64839093 LU_RATIO
    python fem_midas_transfer.py detect out/susp_gui_fem/wizard_api
"""
from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_BS_ROOT = _Path(__file__).resolve().parents[2]
if str(_BS_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_BS_ROOT))
del _sys, _Path, _BS_ROOT
import argparse
import json
import math
import sys
from dataclasses import dataclass, field
from enum import Enum
from pathlib import Path
from typing import Any, Iterable

__all__ = [
    "NonLenConvention", "CableLength", "TransferReport",
    "chord_from_nodes", "l0_to_eps0", "eps0_to_l0",
    "l0_to_nonlen", "nonlen_to_l0", "eps0_to_nonlen", "nonlen_to_eps0",
    "detect_convention", "fem_to_midas_db", "midas_db_to_fem",
    "TONF_TO_N", "N_TO_TONF",
]

#: Midas 材料 ELAST 字段常用单位 tonf/m² → Pa。与 wizard_fem_compare.py 同源。
TONF_TO_N = 9806.65
N_TO_TONF = 1.0 / TONF_TO_N

#: Midas ``CABLE=3`` (Lu) 官方规定的无量纲区间。
LU_RATIO_MIN = 0.5
LU_RATIO_MAX = 1.5

#: 自动判定时允许 Lu 与 chord 的浮点抖动；判定只给候选，不替用户拍板。
_DETECT_TOL = 1e-9


class NonLenConvention(str, Enum):
    """Midas NON_LEN 字段的单位口径。必须显式传入，不要猜。"""

    LU_RATIO = "LU_RATIO"        # L0 / chord，官方 API 文档 0.5~1.5
    ABS_LENGTH = "ABS_LENGTH"    # 绝对米数，Wizard 回读值


@dataclass(frozen=True)
class CableLength:
    """一根索的长度三元组。L0 是唯一权威，chord 只用于换算。

    ``chord`` 取**当前 Midas 节点坐标**算出的几何弦长；跨构型传递时
    （制造线形 ↔ 设计几何）必须用同一份节点坐标，否则 eps0 会系统性偏移。
    """

    elem_id: int
    L0: float
    chord: float

    def __post_init__(self) -> None:
        if not (math.isfinite(self.L0) and math.isfinite(self.chord)):
            raise ValueError(f"索 {self.elem_id} 的 L0/chord 非有限数")
        if self.L0 <= 0.0 or self.chord <= 0.0:
            raise ValueError(f"索 {self.elem_id} 的 L0/chord 必须为正")


@dataclass
class TransferReport:
    """一次转换的审计记录。errors 非空即不可用，warnings 不阻断但需人工核对。"""

    converted: dict[str, Any] = field(default_factory=dict)
    errors: list[str] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)
    notes: list[str] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        return not self.errors


# --------------------------------------------------------------- 纯换算
def chord_from_nodes(p1: Iterable[float], p2: Iterable[float]) -> float:
    """两节点坐标 → 欧氏弦长（m）。坐标顺序须一致（X/Y/Z）。"""
    a, b = list(p1), list(p2)
    if len(a) != len(b) or not a:
        raise ValueError("两节点坐标维数不一致或为空")
    L = math.sqrt(sum((y - x) ** 2 for x, y in zip(a, b)))
    if L <= 0.0:
        raise ValueError("两节点重合，弦长为 0")
    return L


def l0_to_eps0(L0: float, chord: float) -> float:
    """无应力长 → 初应变，分母 L0（Lagrangian 工程应变）。"""
    if L0 <= 0.0 or chord <= 0.0:
        raise ValueError("L0 与 chord 必须为正")
    return (chord - L0) / L0


def eps0_to_l0(eps0: float, chord: float) -> float:
    """初应变 → 无应力长。L0 = chord/(1+eps0)，要求 eps0 > -1。"""
    if not math.isfinite(eps0) or eps0 <= -1.0 or chord <= 0.0:
        raise ValueError(f"初应变 {eps0} 或 chord {chord} 非法")
    return chord / (1.0 + eps0)


def l0_to_nonlen(L0: float, chord: float,
                 convention: NonLenConvention) -> float:
    """FEM 绝对 L0 → Midas NON_LEN（按 convention 选单位）。"""
    c = NonLenConvention(convention)
    if L0 <= 0.0 or chord <= 0.0:
        raise ValueError("L0 与 chord 必须为正")
    if c is NonLenConvention.LU_RATIO:
        return L0 / chord
    return L0


def nonlen_to_l0(non_len: float, chord: float,
                 convention: NonLenConvention) -> float:
    """Midas NON_LEN → FEM 绝对 L0（按 convention 选单位）。"""
    c = NonLenConvention(convention)
    if non_len <= 0.0 or chord <= 0.0:
        raise ValueError("NON_LEN 与 chord 必须为正")
    if c is NonLenConvention.LU_RATIO:
        if not (LU_RATIO_MIN <= non_len <= LU_RATIO_MAX):
            raise ValueError(
                f"Lu={non_len} 超出官方区间 {LU_RATIO_MIN}~{LU_RATIO_MAX}；"
                "若这是绝对米数，请改用 ABS_LENGTH")
        return non_len * chord
    return non_len


def eps0_to_nonlen(eps0: float, chord: float,
                   convention: NonLenConvention) -> float:
    return l0_to_nonlen(eps0_to_l0(eps0, chord), chord, convention)


def nonlen_to_eps0(non_len: float, chord: float,
                   convention: NonLenConvention) -> float:
    return l0_to_eps0(nonlen_to_l0(non_len, chord, convention), chord)


def detect_convention(non_len: float, chord: float
                      ) -> tuple[NonLenConvention | None, list[str]]:
    """启发式判定 NON_LEN 口径。**只给候选，不替用户决定**。

    歧义来源：短索（chord≈1 m）时 L0 与 Lu 数值同量级，两者都可能落在
    0.5~1.5。此时返回 None 并给出警告，要求调用方显式声明。
    """
    warns: list[str] = []
    if non_len <= 0.0 or chord <= 0.0:
        return None, ["NON_LEN 与 chord 必须为正"]
    ratio = non_len / chord
    in_ratio_band = LU_RATIO_MIN <= ratio <= LU_RATIO_MAX
    in_abs_band = LU_RATIO_MIN <= non_len <= LU_RATIO_MAX
    if in_ratio_band and not in_abs_band:
        return NonLenConvention.ABS_LENGTH, [
            f"NON_LEN={non_len:.6g} 与 chord={chord:.6g} 同量级（比值 {ratio:.6f}），"
            "判为 ABS_LENGTH；请显式确认"]
    if in_abs_band and not in_ratio_band:
        return NonLenConvention.LU_RATIO, [
            f"NON_LEN={non_len:.6g} 落在 0.5~1.5 且与 chord={chord:.6g} 不同量级，"
            "判为 LU_RATIO；请显式确认"]
    if in_abs_band and in_ratio_band:
        warns.append(
            f"口径歧义：NON_LEN={non_len:.6g}、chord={chord:.6g}，"
            "LU_RATIO 与 ABS_LENGTH 都可能；必须显式传入 convention")
        return None, warns
    return None, [f"NON_LEN={non_len:.6g} 与 chord={chord:.6g} 都不在预期区间，"
                  "无法判定，请人工核对"]


# --------------------------------------------------------------- 字段映射
#: FEM ElemKind3D → Midas TYPE/STYPE/CABLE。BEAM7 等无对应者不映射，报 errors。
_MIDAS_TYPE = {
    "BEAM": ("BEAM", None, None),
    "TRUSS": ("TRUSS", 1, None),
    "CABLE": ("TENSTR", 3, 3),        # Lu 型索，需 NON_LEN
    "TENSTR": ("TENSTR", 3, 3),
}
_MIDAS_KIND = {"BEAM": "BEAM", "TRUSS": "TRUSS", "TENSTR": "CABLE"}
#: Midas 约束 7 位串第 i 位 → FEM dof i；Midas 无第 7 自由度的对标口径。
_DOF_NAME = {1: "FX", 2: "FY", 3: "FZ", 4: "MX", 5: "MY", 6: "MZ"}


def _num(v: float) -> float:
    x = float(v)
    if not math.isfinite(x):
        raise ValueError(f"非有限数 {v!r}")
    return x


def fem_to_midas_db(model: Any,
                    cable_lengths: dict[int, CableLength],
                    *, convention: NonLenConvention = NonLenConvention.LU_RATIO,
                    material_unit: str = "TONF_M2",
                    load_case: str = "DL") -> TransferReport:
    """FEM ``ModelSpec3D`` + 逐索 L0 → Midas ``/db/*`` payload 字典。

    输出键为 ``NODE`` / ``MATL`` / ``SECT`` / ``ELEM`` / ``CONS`` / ``CNLD`` /
    ``STLD``，值可直接作为 ``MidasAPI.post('/db/<键>', {'Assign': ...})`` 的
    Assign 内容。不调用 API、不写文件，便于离线核对。

    ``material_unit='TONF_M2'`` 时 E 换算成 tonf/m²（Wizard 口径）；
    ``'PA'`` 时原样写 Pa。**必须与目标 Midas 项目的 *UNIT 一致**。
    """
    rep = TransferReport()
    c = NonLenConvention(convention)
    nodes = {int(n.id): n for n in model.nodes}
    mats = {int(m.id): m for m in model.materials}
    reals = {int(r.id): r for r in model.reals}
    etypes = {int(t.id): t for t in model.etypes}

    rep.converted["NODE"] = {
        str(i): {"X": _num(n.x), "Y": _num(n.y), "Z": _num(n.z)}
        for i, n in sorted(nodes.items())}

    e_scale = TONF_TO_N if material_unit == "TONF_M2" else 1.0
    if material_unit not in ("TONF_M2", "PA"):
        rep.errors.append(f"未知材料单位 {material_unit}")
    rep.converted["MATL"] = {
        str(i): {
            "TYPE": "USER", "NAME": f"MAT{i}",
            "PARAM": [{"P_TYPE": 2, "ELAST": _num(m.E / e_scale),
                       "POISN": 0.3, "THERMAL": 0.0,
                       "DEN": 0.0, "MASS": 0.0}],
        }
        for i, m in sorted(mats.items())}
    rep.notes.append(
        f"材料 E 已除以 {e_scale:g}（{material_unit}）；"
        "Midas 容重 DEN 未搬运：FEM 侧荷载为显式节点力，避免自重双计")

    rep.converted["SECT"] = {
        str(i): {
            "SECTTYPE": "VALUE", "SECT_NAME": f"SEC{i}", "CALC_OPT": False,
            "SECT_BEFORE": {
                "OFFSET_PT": "CC", "SHAPE": "SB",
                "USE_SHEAR_DEFORM": False, "USE_WARPING_EFFECT": False,
                "SECT_I": {"vSIZE": [1.0, 1.0, 0, 0, 0, 0, 0, 0],
                           "BUILT_FLAG": 0,
                           "STIFF": {"AREA": _num(r.A), "RXX": _num(r.J),
                                     "RYY": _num(r.IY), "RZZ": _num(r.IZ)}}},
        }
        for i, r in sorted(reals.items())}

    elem_out: dict[str, Any] = {}
    for e in sorted(model.elements, key=lambda x: int(x.id)):
        et = etypes[int(e.etype)]
        kind = str(et.kind)
        mapped = _MIDAS_TYPE.get(kind)
        if mapped is None:
            rep.errors.append(
                f"单元 {e.id} 类型 {kind} 在 Midas 无对等 TYPE，已跳过")
            continue
        typ, stype, cable = mapped
        n1, n2 = int(e.n1), int(e.n2)
        if n1 not in nodes or n2 not in nodes:
            rep.errors.append(f"单元 {e.id} 引用了不存在的节点 {n1}/{n2}")
            continue
        body: dict[str, Any] = {
            "TYPE": typ, "MATL": int(et.mat), "SECT": int(et.real),
            "NODE": [n1, n2] + [0] * 6, "ANGLE": 0.0,
        }
        if stype is not None:
            body["STYPE"] = stype
        if cable is not None:
            body["CABLE"] = cable
            cl = cable_lengths.get(int(e.id))
            if cl is None:
                rep.errors.append(
                    f"索单元 {e.id} 缺 CableLength（无法写 NON_LEN）")
                continue
            if cl.elem_id != int(e.id):
                rep.errors.append(
                    f"索单元 {e.id} 的 CableLength.elem_id={cl.elem_id} 不匹配")
                continue
            body["NON_LEN"] = _num(l0_to_nonlen(cl.L0, cl.chord, c))
            rep.converted.setdefault("_cable_l0_m", {})[str(e.id)] = _num(cl.L0)
        elem_out[str(e.id)] = body
    rep.converted["ELEM"] = elem_out
    rep.notes.append(
        f"NON_LEN 口径 = {c.value}"
        + ("（Lu=L0/chord，官方写入规范）" if c is NonLenConvention.LU_RATIO
           else "（绝对米数，Wizard 回读口径）"))

    cons: dict[str, Any] = {}
    for b in model.boundaries:
        flags = ["0"] * 7
        for d in range(1, 7):
            if d in b.dofs:
                flags[d - 1] = "1"
        cons[str(int(b.node))] = {
            "ITEMS": [{"ID": 1, "CONSTRAINT": "".join(flags)}]}
        if abs(float(b.value)) > 0.0:
            rep.warnings.append(
                f"节点 {b.node} 的支座沉降 {b.value:g} m 未搬运")
        if float(b.k) > 0.0:
            rep.warnings.append(
                f"节点 {b.node} 的弹性支承 k={b.k:g} N/m 未搬运（需 *SPRING）")
    rep.converted["CONS"] = cons

    rep.converted["STLD"] = {
        "1": {"NAME": load_case, "TYPE": "D", "DESC": "BridgeStudio transfer"}}
    merged: dict[tuple[int, int], float] = {}
    for ld in model.loads:
        key = (int(ld.node), int(ld.dof))
        merged[key] = merged.get(key, 0.0) + float(ld.value)
    cnld: dict[str, Any] = {}
    for (nid, dof), val in sorted(merged.items()):
        if dof not in _DOF_NAME:
            rep.warnings.append(f"节点 {nid} 的 dof={dof} 无 Midas 对应")
            continue
        item = {"ID": 1, "LCNAME": load_case, _DOF_NAME[dof]: _num(val)}
        cnld.setdefault(str(nid), {"ITEMS": []})["ITEMS"].append(item)
    rep.converted["CNLD"] = cnld
    rep.notes.append("节点力已合并同 (节点,dof) 的多条记录（FEM 累加 / Midas 覆盖）")
    return rep


def midas_db_to_fem(db_dir: str | Path,
                    *, convention: NonLenConvention,
                    material_unit: str = "TONF_M2") -> TransferReport:
    """Midas ``/db/*`` JSON 目录 → FEM 侧字段字典 + 逐索 CableLength。

    ``db_dir`` 需含 ``NODE.json`` / ``ELEM.json`` / ``MATL.json`` /
    ``SECT.json`` / ``CONS.json``；``CNLD.json`` 可选。文件形如
    ``{"data": {"NODE": {...}}}``（MidasAPI.get 的原始回包）。

    convention 必须显式传入——Wizard 回读是绝对米数，API 写入文档是 Lu 比值，
    同样一段 JSON 在不同来源下含义不同，本函数不做猜测。
    """
    from model_spec_3d import (Boundary3D, Element3D, ElemTypeDef3D,
                               Material3D, ModelSpec3D, NodalLoad3D,
                               Node3D, RealConst3D)

    rep = TransferReport()
    c = NonLenConvention(convention)
    base = Path(db_dir)

    def load(name: str) -> dict[str, Any]:
        p = base / f"{name}.json"
        if not p.is_file():
            rep.errors.append(f"缺少 {p.name}")
            return {}
        raw = json.loads(p.read_text(encoding="utf-8"))
        data = raw.get("data", raw)
        return data.get(name, {}) or {}

    nodes_raw = load("NODE")
    elems_raw = load("ELEM")
    matl_raw = load("MATL")
    sect_raw = load("SECT")
    cons_raw = load("CONS")
    cnld_raw = load("CNLD")

    nodes = [Node3D(id=int(k), x=float(v["X"]), y=float(v["Y"]),
                    z=float(v["Z"])) for k, v in sorted(
                        nodes_raw.items(), key=lambda kv: int(kv[0]))]
    node_xyz = {n.id: (n.x, n.y, n.z) for n in nodes}

    e_scale = TONF_TO_N if material_unit == "TONF_M2" else 1.0
    if material_unit not in ("TONF_M2", "PA"):
        rep.errors.append(f"未知材料单位 {material_unit}")
    mats: list[Material3D] = []
    for k, v in sorted(matl_raw.items(), key=lambda kv: int(kv[0])):
        try:
            E = float(v["PARAM"][0]["ELAST"]) * e_scale
        except (KeyError, IndexError, TypeError, ValueError):
            rep.errors.append(f"材料 {k} 的 PARAM[0].ELAST 缺失")
            continue
        mats.append(Material3D(id=int(k), E=E))

    reals: list[RealConst3D] = []
    for k, v in sorted(sect_raw.items(), key=lambda kv: int(kv[0])):
        try:
            stiff = v["SECT_BEFORE"]["SECT_I"]["STIFF"]
            A, J = float(stiff["AREA"]), float(stiff.get("RXX", 0.0))
            IY, IZ = float(stiff.get("RYY", 0.0)), float(stiff.get("RZZ", 0.0))
        except (KeyError, TypeError, ValueError):
            rep.errors.append(f"截面 {k} 的 STIFF 字段缺失")
            continue
        reals.append(RealConst3D(id=int(k), A=A, IY=IY, IZ=IZ, J=J, G=0.0))

    # Midas (kind, mat, sec) → 一个 FEM etype；每种组合一个 etype
    etype_ids: dict[tuple[str, int, int], int] = {}
    etypes: list[ElemTypeDef3D] = []
    elements: list[Element3D] = []
    cables: dict[int, CableLength] = {}
    for k, v in sorted(elems_raw.items(), key=lambda kv: int(kv[0])):
        eid = int(k)
        typ = str(v.get("TYPE", "")).upper()
        kind = _MIDAS_KIND.get(typ)
        if kind is None:
            rep.warnings.append(f"单元 {eid} 的 TYPE={typ} 无对等，已跳过")
            continue
        n1, n2 = int(v["NODE"][0]), int(v["NODE"][1])
        if n1 not in node_xyz or n2 not in node_xyz:
            rep.errors.append(f"单元 {eid} 引用了不存在的节点 {n1}/{n2}")
            continue
        mat, sec = int(v["MATL"]), int(v["SECT"])
        key = (kind, mat, sec)
        if key not in etype_ids:
            etype_ids[key] = len(etypes) + 1
            etypes.append(ElemTypeDef3D(id=etype_ids[key], kind=kind,  # type: ignore[arg-type]
                                        mat=mat, real=sec))
        elements.append(Element3D(id=eid, etype=etype_ids[key],
                                  n1=n1, n2=n2))
        if kind == "CABLE":
            if int(v.get("STYPE", -1)) != 3 or int(v.get("CABLE", -1)) != 3:
                rep.warnings.append(
                    f"索单元 {eid} 的 STYPE/CABLE 非 3/3（Lu 型），"
                    "NON_LEN 语义可能不同")
            if "NON_LEN" not in v:
                rep.errors.append(f"索单元 {eid} 缺 NON_LEN")
                continue
            chord = chord_from_nodes(node_xyz[n1], node_xyz[n2])
            try:
                L0 = nonlen_to_l0(float(v["NON_LEN"]), chord, c)
            except ValueError as exc:
                rep.errors.append(f"索单元 {eid}: {exc}")
                continue
            cables[eid] = CableLength(elem_id=eid, L0=L0, chord=chord)

    bounds: list[Boundary3D] = []
    for k, v in sorted(cons_raw.items(), key=lambda kv: int(kv[0])):
        try:
            code = str(v["ITEMS"][0]["CONSTRAINT"]).ljust(7, "0")[:7]
        except (KeyError, IndexError, TypeError):
            rep.warnings.append(f"约束 {k} 的 CONSTRAINT 缺失")
            continue
        runs: list[tuple[int, int]] = []
        start: int | None = None
        for d in range(1, 7):
            on = code[d - 1] == "1"
            if on and start is None:
                start = d
            if not on and start is not None:
                runs.append((start, d - 1))
                start = None
        if start is not None:
            runs.append((start, 6))
        for a, b in runs:
            bounds.append(Boundary3D(node=int(k), dofs=(a, b)))

    loads: list[NodalLoad3D] = []
    rev_dof = {name: d for d, name in _DOF_NAME.items()}
    for k, v in sorted(cnld_raw.items(), key=lambda kv: int(kv[0])):
        for item in v.get("ITEMS", []):
            for name, d in rev_dof.items():
                if name in item and float(item[name]) != 0.0:
                    loads.append(NodalLoad3D(node=int(k), dof=d,
                                             value=float(item[name])))

    model = ModelSpec3D(
        title=f"midas_transfer_{Path(db_dir).name}", nodes=nodes,
        materials=mats, reals=reals, etypes=etypes, elements=elements,
        boundaries=bounds, loads=loads)
    rep.converted["model"] = model
    rep.converted["cable_lengths"] = cables
    rep.notes.append(
        f"NON_LEN 按 {c.value} 解释："
        f"{len(cables)} 根索的 L0 已还原为绝对米数")
    return rep


# --------------------------------------------------------------- CLI
def _selftest() -> int:
    rep = TransferReport()
    cases = [
        (99.919490770642, 100.0), (99.92149077064201, 100.0),
        (99.923490770642, 100.0), (99.925490770642, 100.0),
        (99.92749077064201, 100.0), (99.923490770642, 100.0),
        (99.91682487028646, 100.0),
        (18.6384888, 18.64839093), (13.388688566754778, 13.393159),
    ]
    worst = 0.0
    for L0, chord in cases:
        eps = l0_to_eps0(L0, chord)
        back = eps0_to_l0(eps, chord)
        e1 = abs(back - L0) / L0
        for c in NonLenConvention:
            nl = l0_to_nonlen(L0, chord, c)
            back2 = nonlen_to_l0(nl, chord, c)
            e2 = abs(back2 - L0) / L0
            worst = max(worst, e1, e2)
    rep.notes.append(f"往返最大相对误差 {worst:.3e}")
    if worst > 1e-12:
        rep.errors.append(f"往返误差 {worst:.3e} 超标")
    # Wizard 真实数据：绝对米数口径下比值应接近 1
    w_l0, w_chord = 19.50295096620049, 19.509038
    detected, warns = detect_convention(w_l0, w_chord)
    rep.warnings.extend(warns)
    if detected is not NonLenConvention.ABS_LENGTH:
        rep.errors.append(f"Wizard 口径判定失败: {detected}")
    print(f"selftest: {'PASS' if rep.ok else 'FAIL'}  "
          f"worst_roundtrip={worst:.3e}  cases={len(cases)}")
    for e in rep.errors:
        print(f"  [ERROR] {e}")
    for w in rep.warnings:
        print(f"  [WARN] {w}")
    return 0 if rep.ok else 1


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(
        description="FEM-Eigen ↔ Midas Civil 专用数据传递换算（不侵入内核）")
    sub = ap.add_subparsers(dest="cmd")

    sub.add_parser("selftest", help="往返一致性自检")

    p1 = sub.add_parser("l0-to-nonlen", help="FEM 绝对 L0 → Midas NON_LEN")
    p1.add_argument("L0", type=float)
    p1.add_argument("chord", type=float)
    p1.add_argument("convention",
                    choices=[c.value for c in NonLenConvention])

    p2 = sub.add_parser("nonlen-to-l0", help="Midas NON_LEN → FEM 绝对 L0")
    p2.add_argument("non_len", type=float)
    p2.add_argument("chord", type=float)
    p2.add_argument("convention",
                    choices=[c.value for c in NonLenConvention])

    p3 = sub.add_parser("detect", help="检查 Midas /db 目录的 NON_LEN 口径候选")
    p3.add_argument("db_dir")

    args = ap.parse_args(argv)
    if args.cmd == "selftest" or args.cmd is None:
        return _selftest()
    if args.cmd == "l0-to-nonlen":
        print(f"{l0_to_nonlen(args.L0, args.chord, args.convention):.17g}")
        return 0
    if args.cmd == "nonlen-to-l0":
        print(f"{nonlen_to_l0(args.non_len, args.chord, args.convention):.17g}")
        return 0
    if args.cmd == "detect":
        base = Path(args.db_dir)
        elems = json.loads((base / "ELEM.json").read_text(encoding="utf-8"))
        nodes = json.loads((base / "NODE.json").read_text(encoding="utf-8"))
        ed = elems.get("data", elems)["ELEM"]
        nd = nodes.get("data", nodes)["NODE"]
        found: dict[str, int] = {}
        for k, v in ed.items():
            if "NON_LEN" not in v:
                continue
            n1, n2 = int(v["NODE"][0]), int(v["NODE"][1])
            chord = chord_from_nodes(
                [nd[str(n1)][c] for c in "XYZ"],
                [nd[str(n2)][c] for c in "XYZ"])
            guess, warns = detect_convention(float(v["NON_LEN"]), chord)
            key = guess.value if guess else "AMBIGUOUS"
            found[key] = found.get(key, 0) + 1
            for w in warns[:1]:
                print(f"  elem {k}: {w}")
        print("detect:", json.dumps(found, ensure_ascii=False))
        return 0
    return 2


if __name__ == "__main__":
    sys.exit(main())
