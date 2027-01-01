#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第 108 批：MCT 钢束 *TDN-PROPERTY / *TDN-PROFILE / *TDN-PRESTRESS 导入守卫。

覆盖：
1. 旧版 13 列与 Civil NX 25 列 *TDN-PROPERTY 单位换算（AREA/强度/材料弹模）；
2. *TDN-PROFILE 的 STRAIGHT 3D 共线 SPLINE、IP 平移、多点共线直束；
3. *TDN-PRESTRESS 的 STRESS/FORCE、两端相等恒定 P 与单阶段 Stage3D.prestress；
4. 静态荷载/温度与钢束共用单阶段，TendonDef+Prestress3D 同步进入校验与 .dat；
5. 曲线/2D/ROUND/非共线/旋转/复制/脱粘/固定切线/不等张拉/施工阶段显式 losses；
6. 坏引用、未知钢束、非法数值显式 errors，无钢束时零污染；
7. 真实 FEM-Eigen 3D 闭式解：轴力 -P、端矩 P|e|、跨中上拱 P|e|L²/(8EI)。
"""
from __future__ import annotations

import math
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from console_utf8 import setup_console  # noqa: E402

setup_console()

import export_formats as EF  # noqa: E402
import mct_io  # noqa: E402
from model_spec_3d import validate_model_3d  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []

E_CONC = 2.0e11
E_TDN = 1.95e11
A_BEAM = 0.1
IY = 0.01
IZ = 0.01
J = 0.02


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}"
          + (f"  [{detail}]" if detail else ""))


def near(a: float, b: float, rel: float = 1e-8, abs_: float = 1e-10) -> bool:
    return abs(a - b) <= max(abs_, rel * max(abs(a), abs(b)))


def _g(v: float) -> str:
    return f"{float(v):.10g}"


def _prop_new(
    name: str = "TDN1", *, area: float, us: float, ys: float, fpk: float = 0.0,
    mat: int = 2, typ: str = "INTERNAL", rc: float = 45.0,
    ff: float = 0.2, wf: float = 0.0015, asb: float = 0.006,
    ase: float = 0.006,
) -> str:
    fields = [
        name, typ, str(mat), _g(area), "0.0152", "0", _g(rc), _g(ff),
        _g(wf), _g(us), _g(ys), "POST", _g(asb), _g(ase), "YES", "0",
        "", "", "", (_g(fpk) if fpk > 0 else ""), "0", "YES", "0", "0", "0",
    ]
    return ", ".join(fields)


def _prop_old(
    name: str = "TDN1", *, area: float, us: float, ys: float,
    mat: int = 2, typ: str = "INTERNAL", rc: float = 45.0,
    ff: float = 0.2, wf: float = 0.0015, asb: float = 0.006,
    ase: float = 0.006,
) -> str:
    fields = [
        name, typ, str(mat), _g(area), "0.0152", _g(rc), _g(ff), _g(wf),
        _g(us), _g(ys), "POST", _g(asb), _g(ase),
    ]
    return ", ".join(fields)


def _profile_block(
    name: str = "P1", prop: str = "TDN1", elems: str = "1to2",
    *, begin: float = 0.0, end: float = 0.0, curve: str = "SPLINE",
    input_type: str = "3D", lengopt: str = "USER", blen: float = 0.0,
    elen: float = 0.0, btp: str = "NO", rnum: str = "",
    debond_b: float = 0.0, debond_e: float = 0.0,
    shape: str = "STRAIGHT", ip: tuple[float, float, float] = (0, 0, 0),
    axis: str = "X", vx: float = 0.0, vy: float = 0.0,
    xar: float = 0.0, bproj: str = "YES", gr_axis: str = "Y",
    gr_angle: float = 0.0,
    points: list[tuple[float, float, float]] | None = None,
    bfix: str = "NO", ry: float = 0.0, rz: float = 0.0,
    radius: float = 0.0,
) -> str:
    pts = points if points is not None else [(0.0, 0.0, -0.2), (10.0, 0.0, -0.2)]
    lines = [
        f"NAME={name}, {prop}, {elems}, {_g(begin)}, {_g(end)}, {curve}, {input_type}",
        f", {lengopt}, {_g(blen)}, {_g(elen)}, {btp}, {rnum}, "
        f"{_g(debond_b)}, {_g(debond_e)}",
        f"{shape}, {_g(ip[0])}, {_g(ip[1])}, {_g(ip[2])}, "
        f"{axis}, {_g(vx)}, {_g(vy)}",
        f"{_g(xar)}, {bproj}, {gr_axis}, {_g(gr_angle)}",
    ]
    for x, y, z in pts:
        lines.append(
            f"{_g(x)}, {_g(y)}, {_g(z)}, {bfix}, {_g(ry)}, {_g(rz)}, {_g(radius)}")
    return "\n".join(lines)


def _mct_text(
    *,
    unit: str = "N, M",
    x0: float = 0.0,
    x1: float = 10.0,
    y: float = 0.0,
    prop_format: str = "new",
    tdn_name: str = "TDN1",
    tdn_mat: int = 2,
    tdn_type: str = "INTERNAL",
    tdn_area: float = 0.001,
    tdn_us: float = 1.86e9,
    tdn_ys: float = 1.569e9,
    tdn_fpk: float = 0.0,
    tdn_rc: float = 45.0,
    tdn_ff: float = 0.2,
    tdn_wf: float = 0.0015,
    tdn_asb: float = 0.006,
    tdn_ase: float = 0.006,
    profile_name: str = "P1",
    elems: str = "1to2",
    profile_begin: float = 0.0,
    profile_end: float = 0.0,
    curve: str = "SPLINE",
    input_type: str = "3D",
    lengopt: str = "USER",
    blen: float = 0.0,
    elen: float = 0.0,
    btp: str = "NO",
    rnum: str = "",
    debond_b: float = 0.0,
    debond_e: float = 0.0,
    shape: str = "STRAIGHT",
    ip_si: tuple[float, float, float] = (0.0, 0.0, 0.0),
    axis: str = "X",
    vx: float = 0.0,
    vy: float = 0.0,
    xar: float = 0.0,
    gr_angle: float = 0.0,
    points_si: list[tuple[float, float, float]] | None = None,
    bfix: str = "NO",
    ry: float = 0.0,
    rz: float = 0.0,
    radius: float = 0.0,
    mode: str = "STRESS",
    p_begin: float = 1.0e9,
    p_end: float = 1.0e9,
    jacking: str = "BEGIN",
    igrouting: str = "1",
    group: str = "PSG",
    include_tdn: bool = True,
    static_load: bool = False,
    temperature: float | None = None,
    stage: bool = False,
    extra_sections: str = "",
) -> str:
    # (file length per metre, file force per newton)
    unit_factor = {"N, M": (1.0, 1.0), "KN, M": (1.0, 1e-3),
                   "N, MM": (1000.0, 1.0)}[unit]
    len_f, force_f = unit_factor
    area_scale = len_f ** 2
    stress_scale = force_f / len_f ** 2
    den_scale = force_f / len_f ** 3
    pts = (points_si if points_si is not None
           else [(0.0, 0.0, -0.2), (x1 - x0, 0.0, -0.2)])
    pts_file = [(x * len_f, yy * len_f, z * len_f) for x, yy, z in pts]
    ip_file = tuple(v * len_f for v in ip_si)
    if prop_format == "old":
        prop_line = _prop_old(
            tdn_name, area=tdn_area * area_scale,
            us=tdn_us * stress_scale, ys=tdn_ys * stress_scale,
            mat=tdn_mat, typ=tdn_type, rc=tdn_rc, ff=tdn_ff, wf=tdn_wf,
            asb=tdn_asb * len_f, ase=tdn_ase * len_f)
    else:
        prop_line = _prop_new(
            tdn_name, area=tdn_area * area_scale,
            us=tdn_us * stress_scale, ys=tdn_ys * stress_scale,
            fpk=tdn_fpk * stress_scale, mat=tdn_mat, typ=tdn_type,
            rc=tdn_rc, ff=tdn_ff, wf=tdn_wf,
            asb=tdn_asb * len_f, ase=tdn_ase * len_f)
    prof = _profile_block(
        profile_name, tdn_name, elems,
        begin=profile_begin * len_f, end=profile_end * len_f,
        curve=curve, input_type=input_type, lengopt=lengopt,
        blen=blen * len_f, elen=elen * len_f, btp=btp, rnum=rnum,
        debond_b=debond_b * len_f, debond_e=debond_e * len_f,
        shape=shape, ip=ip_file, axis=axis, vx=vx, vy=vy, xar=xar,
        gr_axis="Y", gr_angle=gr_angle, points=pts_file,
        bfix=bfix, ry=ry, rz=rz, radius=radius)
    pv = p_begin * (stress_scale if mode == "STRESS" else force_f)
    ev = p_end * (stress_scale if mode == "STRESS" else force_f)
    pre_line = (f"{profile_name}, {mode}, {jacking}, {_g(pv)}, {_g(ev)}, "
                f"{igrouting}, {group}")

    lines = [
        "*VERSION", "9.6.5", "*UNIT", unit, "*STRUCTYPE",
        "0, 0, 9.806, 0, NO, NO",
        "*MATERIAL",
        f"1, USER, CONC, 0, 0, 0, C, NO, 0.05, 2, "
        f"{_g(E_CONC * stress_scale)}, 0.2, 1e-5, {_g(25000.0 * den_scale)}, 0",
        f"2, USER, STRAND, 0, 0, 0, C, NO, 0, 2, "
        f"{_g(E_TDN * stress_scale)}, 0.3, 1.2e-5, {_g(78500.0 * den_scale)}, 0",
        "*SECTION",
        "1, VALUE, SEC1, CC, 0, 0, 0, 0, 0, 0",
        f"{_g(A_BEAM * area_scale)}, {_g(A_BEAM * area_scale)}, "
        f"{_g(A_BEAM * area_scale)}, {_g(J * len_f ** 4)}, "
        f"{_g(IY * len_f ** 4)}, {_g(IZ * len_f ** 4)}",
        "0, 0, 0, 0, 0, 0, 9, 9, 0, 0",
        "0, 0, 0, 0, 0, 0, 0, 0, 0, 0",
        "*NODE",
        f"1, {_g(x0 * len_f)}, {_g(y * len_f)}, 0",
        f"2, {_g((x0 + x1) * 0.5 * len_f)}, {_g(y * len_f)}, 0",
        f"3, {_g(x1 * len_f)}, {_g(y * len_f)}, 0",
        "*ELEMENT",
        "1, BEAM, 1, 1, 1, 2, 0, 0, 0",
        "2, BEAM, 1, 1, 2, 3, 0, 0, 0",
    ]
    if stage:
        lines += [
            "*GROUP", "ALL, 1to3, 1to2, 0",
            "*BNDR-GROUP", "FIX, 0",
            "*LOAD-GROUP", "P",
            "*STLDCASE", "P, CS, Load",
            "*CONSTRAINT", "1, 111111, FIX",
            "*USE-STLD, P", "*CONLOAD",
            f"2, 0, 0, {_g(-1000.0 * force_f)}, 0, 0, 0, P",
            "*STAGE",
            "  NAME=CS1, 5, YES, YES, NO, 5",
            "  AELEM=ALL, 7",
            "  ABNDR=FIX, DEFORMED",
            "  ALOAD=P, FIRST",
        ]
    else:
        lines += ["*CONSTRAINT", "1, 111100,", "3, 011000,"]
        if static_load:
            lines += [
                "*STLDCASE", "DL, D, Load",
                "*USE-STLD, DL", "*CONLOAD",
                f"2, 0, 0, {_g(-1000.0 * force_f)}, 0, 0, 0, DL",
            ]
    if include_tdn:
        lines += [
            "*TDN-PROPERTY", prop_line,
            "*TDN-PROFILE", prof,
            "*TDN-PRESTRESS", pre_line,
        ]
    if temperature is not None:
        lines += [f"*SYSTEMPER, {_g(temperature)}, TEMP"]
    if extra_sections:
        lines.append(extra_sections.rstrip())
    lines.append("*ENDDATA")
    return "\n".join(lines) + "\n"


def _basic_checks() -> None:
    print("[1] 直线钢束导入、属性换算与阶段挂载（离线）")
    imp = mct_io.read_mct_text(_mct_text(), title="basic_tdn")
    m = imp.model
    check("基本直线束 MCT 导入成功且生成 1 条 TendonDef + 1 条 Prestress3D",
          imp.ok and len(m.tendons) == 1 and len(m.stages) == 1
          and len(m.stages[0].prestress) == 1,
          f"ok={imp.ok} errs={imp.errors} losses={imp.losses}")
    if not m.tendons:
        return
    td = m.tendons[0]
    ps = m.stages[0].prestress[0]
    check("TendonDef 字段：P=σ·Ap=1e6 N、Ap=0.001 m²、fpk=1.86 GPa、Ep=195 GPa",
          td.id == "P1" and near(td.P, 1.0e6) and near(td.Ap, 0.001)
          and near(td.fpk, 1.86e9) and near(td.Ep, 1.95e11)
          and td.profile == "POLYLINE" and td.elems == [1, 2]
          and td.stage == 1 and td.ordinal == 1,
          f"P={td.P} Ap={td.Ap} fpk={td.fpk} Ep={td.Ep}")
    check("Prestress3D 逐节点 PROFILE = [-0.2,-0.2,-0.2] 且带 Ap/fpk",
          ps.elems == [1, 2] and ps.profile == [-0.2, -0.2, -0.2]
          and near(ps.P, 1.0e6) and near(ps.Ap, 0.001)
          and near(ps.fpk, 1.86e9),
          f"profile={ps.profile} P={ps.P}")
    check("不再报 TDN 未识别/钢束形状未还原；摩阻/回缩/松弛边界显式 loss",
          not any(("未识别" in x or "钢束形状未还原" in x) for x in imp.losses)
          and any("孔道摩阻" in x and "锚具回缩" in x for x in imp.losses)
          and any("已导入 1 条 MCT 直线钢束" in x for x in imp.notes),
          str(imp.losses))
    check("模型校验通过，.dat 写出 PROFILE= 关键字",
          validate_model_3d(m) == ([], [])
          and "PRESTRESS=1,2:P=1000000:PROFILE=-0.2,-0.2,-0.2" in m.to_dat(),
          m.to_dat().splitlines()[-1] if m.to_dat() else "")
    cv, warns = EF.to_canonical(m)
    check("to_canonical 携带 tendons/prestress/prestress_context，不再笼统报不导出",
          len(cv.get("tendons") or []) == 1
          and len((cv.get("loads") or {}).get("prestress") or []) == 1
          and (cv.get("prestress_context") or {}).get("stage_count") == 1
          and not any("当前 MCT/ANSYS/Abaqus 导出不写" in w for w in warns),
          str(cv.get("prestress_context")))
    check("MctImport.summary 报 tendons=1、stage_prestress=1",
          imp.summary().get("tendons") == 1
          and imp.summary().get("stage_prestress") == 1,
          str(imp.summary()))

    print("\n[2] 单位换算、旧版属性列与 IP 平移（离线）")
    ik = mct_io.read_mct_text(_mct_text(
        unit="KN, M", tdn_area=0.00126, tdn_us=1.86e6 * 1000.0,
        tdn_ys=1.569e6 * 1000.0, p_begin=1.395e9, p_end=1.395e9))
    check("KN,M：AREA/强度/材料弹模换算后 P=1,757,700 N、Ap=0.00126、Ep=195 GPa",
          ik.ok and len(ik.model.tendons) == 1
          and near(ik.model.tendons[0].P, 1.7577e6)
          and near(ik.model.tendons[0].Ap, 0.00126)
          and near(ik.model.tendons[0].fpk, 1.86e9)
          and near(ik.model.tendons[0].Ep, 1.95e11),
          f"{ik.errors} {ik.model.tendons[0].P if ik.model.tendons else None}")

    im = mct_io.read_mct_text(_mct_text(unit="N, MM"))
    check("N,MM：10000 mm→10 m、1000 mm²→0.001 m²、1000 N/mm²→1 GPa",
          im.ok and len(im.model.tendons) == 1
          and near(im.model.tendons[0].x1, 10.0)
          and near(im.model.tendons[0].Ap, 0.001)
          and near(im.model.tendons[0].P, 1.0e6),
          f"{im.errors} {[(t.x0, t.x1, t.P) for t in im.model.tendons]}")

    old = mct_io.read_mct_text(_mct_text(
        prop_format="old", x0=10.0, x1=20.0, ip_si=(10.0, 0.0, 0.0)))
    check("旧版 13 列 TDN-PROPERTY 正确识别，且 IP=(10,0,0) 平移到全局 x=10..20",
          old.ok and len(old.model.tendons) == 1
          and near(old.model.tendons[0].x0, 10.0)
          and near(old.model.tendons[0].x1, 20.0)
          and near(old.model.tendons[0].P, 1.0e6)
          and near(old.model.tendons[0].fpk, 1.86e9),
          f"{old.errors} {[(t.x0, t.x1) for t in old.model.tendons]}")

    fp_txt = _mct_text(include_tdn=False).replace(
        "*ENDDATA",
        "*TDN-PROPERTY\n"
        + _prop_new(area=0.001, us=1.86e9, ys=1.569e9, fpk=1.8e9) + "\n"
        "*TDN-PROFILE\n" + _profile_block("P1") + "\n"
        "*TDN-PRESTRESS\nP1, STRESS, BEGIN, 1e9, 1e9, 1, PSG\n*ENDDATA")
    fp = mct_io.read_mct_text(fp_txt)
    check("Civil NX 25 列显式 FPK 优先于 US（1.80 GPa 而非 1.86 GPa）",
          fp.ok and len(fp.model.tendons) == 1
          and near(fp.model.tendons[0].fpk, 1.8e9),
          f"{fp.errors} {fp.model.tendons[0].fpk if fp.model.tendons else None}")

    trunc_txt = _mct_text(include_tdn=False).replace(
        "*ENDDATA",
        "*TDN-PROPERTY\n"
        "TDN1, INTERNAL, 2, 0.001, 0.0152, 0, 45, 0.2, 0.0015, "
        "1.86e9, 1.569e9, POST, 0.006, 0.006\n"
        "*TDN-PROFILE\n" + _profile_block("P1") + "\n"
        "*TDN-PRESTRESS\nP1, STRESS, BEGIN, 1e9, 1e9, 1, PSG\n*ENDDATA")
    trunc = mct_io.read_mct_text(trunc_txt)
    check("Civil NX 省略行尾默认的 14 列属性行按新列位识别（不误作旧版 13 列）",
          trunc.ok and len(trunc.model.tendons) == 1
          and near(trunc.model.tendons[0].P, 1.0e6)
          and near(trunc.model.tendons[0].fpk, 1.86e9),
          f"{trunc.errors} {[(t.P, t.fpk) for t in trunc.model.tendons]}")

    multi = mct_io.read_mct_text(_mct_text(
        points_si=[(0.0, 0.0, -0.2), (5.0, 0.0, -0.2), (10.0, 0.0, -0.2)]))
    check("3 个共线 SPLINE 控制点接受为直束（POLYLINE 保留 3 点）",
          multi.ok and len(multi.model.tendons) == 1
          and len(multi.model.tendons[0].points) == 3
          and multi.model.stages[0].prestress[0].profile == [-0.2, -0.2, -0.2],
          f"{multi.errors} {multi.losses}")

    force_imp = mct_io.read_mct_text(_mct_text(
        mode="FORCE", p_begin=1.0e6, p_end=1.0e6, tdn_area=0.002,
        jacking="BOTH"))
    check("FORCE 模式直接取力值 P=1e6 N（不乘 Ap），JACKING=BOTH 等值仍接受",
          force_imp.ok and len(force_imp.model.tendons) == 1
          and near(force_imp.model.tendons[0].P, 1.0e6)
          and near(force_imp.model.tendons[0].Ap, 0.002),
          f"{force_imp.errors} {force_imp.model.tendons[0].P if force_imp.model.tendons else None}")

    print("\n[3] 与静态荷载/温度共存，及无钢束零污染（离线）")
    both = mct_io.read_mct_text(_mct_text(static_load=True))
    check("CONLOAD + 钢束写入同一个全激活 Stage3D（loads=1、prestress=1）",
          both.ok and len(both.model.stages) == 1
          and len(both.model.stages[0].loads) == 1
          and len(both.model.stages[0].prestress) == 1
          and len(both.model.tendons) == 1,
          f"{both.errors} {[(len(s.loads), len(s.prestress)) for s in both.model.stages]}")

    temp = mct_io.read_mct_text(_mct_text(temperature=20.0))
    dt_ok = True
    try:
        dat = temp.model.to_dat()
    except Exception as exc:  # noqa: BLE001
        dt_ok = False
        dat = str(exc)
    check("SYSTEMPER + 钢束：温度进入同一 Stage3D，.dat 不再触发顶层温度互斥",
          temp.ok and len(temp.model.stages) == 1
          and near(temp.model.stages[0].uniform_temperature or 0.0, 20.0)
          and len(temp.model.stages[0].prestress) == 1
          and temp.model.uniform_temperature is None
          and dt_ok and "PRESTRESS=" in dat,
          f"uniform={temp.model.uniform_temperature} stage="
          f"{[(s.uniform_temperature, len(s.prestress)) for s in temp.model.stages]} dat_ok={dt_ok}")

    zero = mct_io.read_mct_text(_mct_text(include_tdn=False))
    check("无 TDN 段零污染：无 tendons/stages/TDN losses",
          zero.ok and not zero.model.tendons and not zero.model.stages
          and not any("TDN" in x for x in zero.losses),
          f"{zero.errors} {zero.losses}")


def _negative_checks() -> None:
    print("\n[4] 不可表达钢束语义显式 losses（离线）")
    bad_cases = [
        ("SHAPE=CURVE", dict(shape="CURVE"), "SHAPE=CURVE"),
        ("INPUT=2D", dict(input_type="2D"), "INPUT=2D"),
        ("CURVE=ROUND", dict(curve="ROUND"), "CURVE=ROUND"),
        ("非共线 SPLINE",
         dict(points_si=[(0, 0, -0.2), (5, 0, -0.4), (10, 0, -0.2)]),
         "非共线"),
        ("x 非严格递增", dict(points_si=[(10, 0, -0.2), (0, 0, -0.2)]),
         "x 非严格递增"),
        ("横桥向 y 变化", dict(points_si=[(0, 0, -0.2), (10, 0.5, -0.2)]),
         "y 沿束变化"),
        ("非零旋转角", dict(xar=5.0, gr_angle=1.0), "旋转角"),
        ("BEGIN/END 非零", dict(profile_begin=1.0, profile_end=1.0),
         "BEGIN/END 非零"),
        ("典型束复制", dict(btp="YES", rnum="2"), "bTP=YES"),
        ("脱粘段", dict(debond_b=0.5, debond_e=0.5), "脱粘长度"),
        ("自动传递长度", dict(lengopt="AUTO", blen=1.0), "LENGOPT=AUTO"),
        ("固定切线/半径", dict(bfix="YES", ry=0.1, radius=0.2), "切线/半径"),
        ("参考轴 AXIS=Y", dict(axis="Y"), "AXIS=Y"),
    ]
    for label, kw, needle in bad_cases:
        x = mct_io.read_mct_text(_mct_text(**kw))
        check(f"TDN-PROFILE {label} → loss 且不生成伪钢束",
              x.ok and not x.model.tendons
              and not any(s.prestress for s in x.model.stages)
              and any(needle in z for z in x.losses),
              f"errs={x.errors} losses={x.losses}")

    asym = mct_io.read_mct_text(_mct_text(p_begin=1.0e9, p_end=0.8e9))
    single = mct_io.read_mct_text(_mct_text(p_begin=1.0e9, p_end=0.0))
    check("两端不相等/单端张拉的 *TDN-PRESTRESS → loss，不取平均或猜 P",
          asym.ok and not asym.model.tendons
          and any("不相等" in z for z in asym.losses)
          and single.ok and not single.model.tendons
          and any("不相等" in z for z in single.losses),
          f"asym={asym.losses} single={single.losses}")

    two_profiles = "\n".join([
        _profile_block("P1", "TDN1", "1to2", curve="SPLINE"),
        _profile_block("P2", "TDN1", "1to2", curve="ROUND"),
    ])
    two_pre = "\n".join([
        "P1, STRESS, BEGIN, 1e9, 1e9, 1, PSG",
        "P2, STRESS, BEGIN, 1e9, 1e9, 1, PSG",
    ])
    mixed = _mct_text(include_tdn=False).replace(
        "*ENDDATA",
        f"*TDN-PROPERTY\n{_prop_new(area=0.001, us=1.86e9, ys=1.569e9)}\n"
        f"*TDN-PROFILE\n{two_profiles}\n*TDN-PRESTRESS\n{two_pre}\n*ENDDATA")
    mx = mct_io.read_mct_text(mixed)
    check("25 条里夹 1 条 ROUND：仅可表达束导入，ordinal 连续为 1",
          mx.ok and len(mx.model.tendons) == 1
          and mx.model.tendons[0].id == "P1"
          and mx.model.tendons[0].ordinal == 1
          and len(mx.model.stages[0].prestress) == 1
          and any("P2" in z and "CURVE=ROUND" in z for z in mx.losses),
          f"{mx.errors} {mx.losses}")

    stage_txt = _mct_text(stage=True)
    st = mct_io.read_mct_text(stage_txt)
    check("MCT 同时含 *STAGE 与 *TDN-*：显式 loss，不把钢束塞进单阶段",
          st.ok and not st.model.tendons
          and not any(s.prestress for s in st.model.stages)
          and any("*STAGE" in z and "*TDN-*" in z for z in st.losses)
          and not any("未识别" in z for z in st.losses),
          f"errs={st.errors} losses={st.losses} stages={len(st.model.stages)}")

    print("\n[5] 坏引用与非法数值显式 errors（离线）")
    cases = [
        ("缺失 TDN-PROPERTY 引用",
         _mct_text().replace("NAME=P1, TDN1,", "NAME=P1, NOPE,"),
         "不存在的 *TDN-PROPERTY NOPE"),
        ("不存在的钢束张拉荷载",
         _mct_text().replace("P1, STRESS,", "PX, STRESS,"),
         "不存在的钢束 PX"),
        ("不存在的材料",
         _mct_text(tdn_mat=99), "不存在的材料 99"),
        ("不存在的单元",
         _mct_text(elems="1to3"), "不存在的单元 [3]"),
        ("AREA 非正",
         _mct_text(tdn_area=0.0), "AREA 必须为正"),
        ("负张拉控制值",
         _mct_text(p_begin=-1.0e8, p_end=1.0e9), "不得为负"),
        ("两行同名 TDN-PROFILE",
         _mct_text(include_tdn=False).replace(
             "*ENDDATA",
             "*TDN-PROPERTY\n"
             + _prop_new(area=0.001, us=1.86e9, ys=1.569e9) + "\n"
             "*TDN-PROFILE\n"
             + _profile_block("P1") + "\n" + _profile_block("P1") + "\n"
             "*TDN-PRESTRESS\nP1, STRESS, BEGIN, 1e9, 1e9, 1, PSG\n*ENDDATA"),
         "名称重复"),
    ]
    for label, txt, needle in cases:
        x = mct_io.read_mct_text(txt)
        check(f"{label} → errors（模型判为不可用）",
              not x.ok and any(needle in e for e in x.errors),
              str(x.errors[:2]))


def _real_kernel_checks() -> None:
    print("\n[6] 真实 FEM-Eigen 3D：直束等效荷载闭式解（无内核时 SKIP）")
    try:
        from fem_eigen_3d import fem_eigen_3d_available
        from solver_3d import solve
    except Exception as exc:  # noqa: BLE001
        print(f"  SKIP 真实 MCT 钢束 ({exc})")
        return
    if not fem_eigen_3d_available():
        print("  SKIP 真实 MCT 钢束（缺 example_3d_grillage.exe）")
        return

    ei = E_CONC * IY
    want_dz = 1.0e6 * 0.2 * 10.0 ** 2 / (8.0 * ei)
    want_my = 1.0e6 * 0.2
    want_dx = -1.0e6 * 5.0 / (E_CONC * A_BEAM)
    with tempfile.TemporaryDirectory(prefix="bs_mct_tdn_") as td:
        tmp = Path(td)
        m_imp = mct_io.read_mct_text(_mct_text())
        m = m_imp.model
        r = solve(m_imp.solve_model(), out_dir=tmp / "basic")
        dz = r.final_disp.get((2, 3), math.nan)
        dx = r.final_disp.get((2, 1), math.nan)
        my = [(r.final_beam.get(k) or {}).get("My", math.nan)
              for k in ((1, "i"), (1, "j"), (2, "i"), (2, "j"))]
        n_ends = [(r.final_beam.get(k) or {}).get("N", math.nan)
                  for k in ((1, "i"), (2, "j"))]
        pe = (r.stage_prestress.get((1, 1)) or {}).get("Pe", math.nan)
        check("真实内核：跨中上拱 P|e|L²/(8EI)=0.00125 m、轴缩 -PL/(2EA)=-0.00025 m",
              near(dz, want_dz, 2e-6) and near(dx, want_dx, 2e-6),
              f"dz={dz:.9g} want={want_dz:.9g} dx={dx:.9g}")
        check("真实内核：四端 N=-P=-1e6 N、My=+P|e|=+200000 N·m、Pe=1e6",
              all(near(v, -1.0e6, 1e-7) for v in n_ends)
              and all(near(v, want_my, 2e-6) for v in my)
              and near(pe, 1.0e6, 1e-8),
              f"N={n_ends} My={my} Pe={pe}")
        tabs = r.tables(m)
        row = (tabs.get("tendon_psc_table") or {}).get("rows", [[]])[0]
        check("真实结果派生 steel PSC 表：Ap=1000 mm²、Pe=1000 kN、σpe=1000 MPa",
              len(row) >= 8 and row[2] == "1000" and row[3] == "1000.0"
              and row[4] == "1000.00" and row[5] == "1395.0",
              str(row))

        mk = mct_io.read_mct_text(_mct_text(
            unit="KN, M", tdn_area=0.00126, p_begin=1.395e9,
            p_end=1.395e9)).model
        rk = solve(mk, out_dir=tmp / "kn")
        want_dzk = 1.7577e6 * 0.2 * 100.0 / (8.0 * ei)
        check("KN,M 单位真实求解：P=1,757,700 N → N=-1.7577e6 N、上拱 0.002197125 m",
              near((rk.final_beam.get((1, "i")) or {}).get("N", math.nan),
                   -1.7577e6, 1e-6)
              and near(rk.final_disp.get((2, 3), math.nan), want_dzk, 1e-5),
              f"N={(rk.final_beam.get((1,'i')) or {}).get('N')} "
              f"dz={rk.final_disp.get((2,3))} want={want_dzk:.9g}")

        ms_imp = mct_io.read_mct_text(_mct_text(static_load=True))
        ms = ms_imp.model
        rs = solve(ms_imp.solve_model(), out_dir=tmp / "static")
        want_s = want_dz - 1000.0 * 10.0 ** 3 / (48.0 * ei)
        check("CONLOAD -1000 N + 钢束同阶段：位移严格叠加 = 0.00123958333 m",
              near(rs.final_disp.get((2, 3), math.nan), want_s, 1e-5),
              f"dz={rs.final_disp.get((2,3))} want={want_s:.9g}")


def main() -> int:
    _basic_checks()
    _negative_checks()
    _real_kernel_checks()
    passed = sum(1 for _, ok, _ in CHECKS if ok)
    print("\n" + "=" * 74)
    print(f"  {passed}/{len(CHECKS)} 通过")
    print("=" * 74)
    if passed != len(CHECKS):
        for name, ok, detail in CHECKS:
            if not ok:
                print(f"  FAIL  {name}  {detail}")
    return 0 if passed == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
