#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""P1-5 钢束几何对象、批量生成与 PSC 辅助表守卫（离线可跑）。

锁定四件事：
1. 抛物线/折线采样与束长有解析锚点，不是“画一条线就算数”；
2. 批量生成可复现，重复编号/重复横向偏移显式拒绝；
3. 旧 ``prestress_kwargs()`` 只给共线等端高抛物线候选；新增
   ``prestress_profile_kwargs(model)`` 把变高抛物线/折线采样成逐节点 PROFILE，
   校验链序/方向/横向 y 并保持默认零污染；
4. 钢束对象默认不写 .dat、不出表，PSC 表缺结果/缺面积写“未做”，
   应力与伸长量只作信息性整理，不冒充 Midas PSC 验算。

本守卫不调用 Midas API，不依赖附加算例归档。
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))

import tendon_geometry as tg  # noqa: E402
from model_spec_3d import (  # noqa: E402
    Boundary3D, Element3D, ElemTypeDef3D, Material3D, ModelSpec3D,
    Node3D, Prestress3D, PrestressLoss3D, RealConst3D, Stage3D,
    validate_model_3d,
)
from result_3d import SolveResult  # noqa: E402


def _model() -> ModelSpec3D:
    return ModelSpec3D(
        title="tendon_guard",
        nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
               Node3D(id=2, x=20.0, y=0.0, z=0.0)],
        materials=[Material3D(id=1, E=3.45e10)],
        reals=[RealConst3D(id=1, A=1.0, IY=0.01, J=0.01)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6)),
                    Boundary3D(node=2, dofs=(1, 6))],
    )


def _straight() -> tg.TendonDef:
    return tg.TendonDef(id="S1", x0=0.0, x1=20.0, y=0.0, z0=-0.2, z1=-0.2,
                        sag=0.0, elems=[1], stage=1, ordinal=1,
                        P=1.0e6, e=-0.2, loss=0.9,
                        Ap=1400e-6, fpk=1.86e9)


def _curved() -> tg.TendonDef:
    return tg.TendonDef(id="C1", x0=0.0, x1=20.0, y=0.3, z0=-0.2, z1=-0.2,
                        sag=-0.4, elems=[1], stage=1, ordinal=2,
                        P=1.0e6, e=-0.2, loss=0.9,
                        Ap=1400e-6, fpk=1.86e9)


def _profile_model(kind: str = "BEAM") -> ModelSpec3D:
    """变高 5 节点梁链；节点/单元号故意错位与反向，检验链路重构。"""
    return ModelSpec3D(
        title="profile_guard",
        nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
               Node3D(id=2, x=5.0, y=0.0, z=0.25),
               Node3D(id=3, x=10.0, y=0.0, z=0.4),
               Node3D(id=4, x=15.0, y=0.0, z=0.25),
               Node3D(id=5, x=20.0, y=0.0, z=0.0)],
        materials=[Material3D(id=1, E=2.0e11)],
        reals=[RealConst3D(id=1, A=0.01, IY=0.01, IZ=0.01,
                           J=1e-4, G=8.0e10)],
        etypes=[ElemTypeDef3D(id=1, kind=kind, mat=1, real=1)],
        elements=[Element3D(id=21, etype=1, n1=2, n2=3),
                  Element3D(id=10, etype=1, n1=1, n2=2),
                  Element3D(id=30, etype=1, n1=4, n2=3),
                  Element3D(id=40, etype=1, n1=5, n2=4)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
    )


def _close_seq(got: list[float], want: list[float], tol: float = 1e-12) -> bool:
    return len(got) == len(want) and all(abs(a - b) <= tol
                                         for a, b in zip(got, want))


def _prestress_on(model: ModelSpec3D, ps: Prestress3D) -> ModelSpec3D:
    m = model.model_copy(deep=True)
    m.stages = [Stage3D(id=1, activate=[e.id for e in m.elements], prestress=[ps])]
    return m


def _dat_profile_values(dat: str) -> list[float]:
    line = next(x for x in dat.splitlines() if "PRESTRESS=" in x)
    spec = line.split("PRESTRESS=", 1)[1].split()[0]
    tok = next(x for x in spec.split(":") if x.startswith("PROFILE="))
    return [float(x) for x in tok.split("=", 1)[1].split(",")]


def _raises(fn, needle: str) -> bool:
    try:
        fn()
    except ValueError as exc:
        return needle in str(exc)
    return False


def main() -> int:
    checks: list[tuple[str, bool]] = []

    # --- 1. 几何采样与束长 ------------------------------------------------
    st = _straight()
    samples = st.sample(5)
    checks.append(("直线端点 z", abs(samples[0]["z"] + 0.2) < 1e-12
                   and abs(samples[-1]["z"] + 0.2) < 1e-12))
    checks.append(("直线束长=弦长", abs(st.length() - st.chord_length()) < 1e-8))
    cv = _curved()
    cs = cv.sample(5)
    checks.append(("抛物线中点矢高",
                   abs(cs[2]["z"] - (-0.2 - 0.4)) < 1e-12))
    checks.append(("曲线束长>弦长", cv.length() > cv.chord_length() + 1e-3))
    checks.append(("曲线斜率端点",
                   abs(cs[0]["slope"] - (-0.4 * 4 / 20)) < 1e-12
                   and abs(cs[-1]["slope"] - (0.4 * 4 / 20)) < 1e-12))

    poly = tg.TendonDef(
        id="P1", profile="POLYLINE", x0=0.0, x1=10.0,
        points=[tg.TendonPoint3D(x=0.0, y=0.0, z=0.0),
                tg.TendonPoint3D(x=5.0, y=0.0, z=0.5),
                tg.TendonPoint3D(x=10.0, y=0.0, z=0.0)],
        P=1e6)
    want_len = 2.0 * math.sqrt(25.0 + 0.25)
    checks.append(("折线束长解析锚点", abs(poly.length() - want_len) < 1e-10))
    checks.append(("折线中点采样", abs(poly.sample(3)[1]["z"] - 0.5) < 1e-12))

    # --- 1b. 三维几何转角/弧长与损失参数联动 ------------------------------
    g_cv = cv.geometry(20.0)
    g_cv_mid = cv.geometry(10.0)
    exp_turn = 2.0 * math.atan(0.08)
    checks.append(("抛物线三维解析弧长/累计转角与束长一致",
                   abs(g_cv.arc_length_m - cv.length(2000)) < 1e-9
                   and abs(g_cv.turning_angle_rad - exp_turn) < 1e-12
                   and abs(g_cv_mid.turning_angle_rad - math.atan(0.08)) < 1e-12
                   and abs(g_cv_mid.arc_length_m - 0.5 * g_cv.arc_length_m) < 1e-12))
    g_end = cv.geometry(0.0, tension_from="end")
    g_end_mid = cv.geometry(10.0, tension_from="end")
    checks.append(("三维抛物线从末端张拉对称",
                   abs(g_end.arc_length_m - g_cv.arc_length_m) < 1e-12
                   and abs(g_end.turning_angle_rad - g_cv.turning_angle_rad) < 1e-12
                   and abs(g_end_mid.arc_length_m - g_cv_mid.arc_length_m) < 1e-12
                   and abs(g_end_mid.turning_angle_rad - g_cv_mid.turning_angle_rad) < 1e-12))
    pk = poly.kinks()
    g_poly = poly.geometry(10.0)
    g_poly_mid = poly.geometry(7.5)
    exp_pang = 2.0 * math.atan(0.1)
    checks.append(("折线束 kinks/累计转角/三维弧长闭式一致",
                   len(pk) == 1 and abs(pk[0][0] - 5.0) < 1e-12
                   and abs(pk[0][1] - exp_pang) < 1e-12
                   and abs(g_poly.turning_angle_rad - exp_pang) < 1e-12
                   and abs(g_poly.arc_length_m - want_len) < 1e-10
                   and abs(g_poly_mid.turning_angle_rad - exp_pang) < 1e-12
                   and abs(g_poly_mid.arc_length_m
                           - (math.sqrt(25.25) + 0.5 * math.sqrt(25.25))) < 1e-10))
    spatial = tg.TendonDef(
        id="SP1", profile="POLYLINE", x0=0.0, x1=20.0, y=0.0,
        points=[tg.TendonPoint3D(x=0.0, y=0.0, z=0.0),
                tg.TendonPoint3D(x=10.0, y=2.0, z=0.0),
                tg.TendonPoint3D(x=20.0, y=0.0, z=0.0)],
        P=1e6)
    g_sp = spatial.geometry(20.0)
    checks.append(("空间折线按三维方向夹角计转角与弧长",
                   len(spatial.kinks()) == 1
                   and abs(spatial.kinks()[0][1] - 2.0 * math.atan(0.2)) < 1e-12
                   and abs(g_sp.turning_angle_rad - 2.0 * math.atan(0.2)) < 1e-12
                   and abs(g_sp.arc_length_m - 2.0 * math.sqrt(104.0)) < 1e-10))
    lg = cv.loss_geometry()
    lg_mid = cv.loss_geometry(10.0)
    checks.append(("3D loss_geometry 默认远端全长、指定 x 取中间截面",
                   abs(lg["theta"] - g_cv.turning_angle_rad) < 1e-12
                   and abs(lg["x"] - g_cv.arc_length_m) < 1e-12
                   and abs(lg["l"] - g_cv.total_arc_length_m) < 1e-12
                   and abs(lg_mid["theta"] - g_cv_mid.turning_angle_rad) < 1e-12
                   and abs(lg_mid["x"] - g_cv_mid.arc_length_m) < 1e-12
                   and lg_mid["kink_count"] == 0))
    loss3 = PrestressLoss3D(sigma_con=1395e6, mu=0.25, k=0.0015,
                            theta=0.1, x=5.0, l=10.0, delta_l=0.006)
    tg.apply_geometry_to_loss(cv, loss3)
    dat_loss = loss3.to_dat(1)
    checks.append(("apply_geometry_to_loss 覆盖 3D 损失 theta/x/l 并保留其余参数",
                   abs(loss3.theta - lg["theta"]) < 1e-12
                   and abs(loss3.x - lg["x"]) < 1e-12
                   and abs(loss3.l - lg["l"]) < 1e-12
                   and loss3.mu == 0.25 and loss3.k == 0.0015
                   and loss3.delta_l == 0.006
                   and "THETA=0.159659" in dat_loss))
    loss_dict = {"theta": 0.0, "x": 0.0, "l": 4.0, "delta_l": 0.006}
    tg.apply_geometry_to_loss(spatial, loss_dict)
    checks.append(("3D dict 损失参数覆盖且拒绝缺字段对象",
                   abs(loss_dict["theta"] - 2.0 * math.atan(0.2)) < 1e-12
                   and abs(loss_dict["x"] - 2.0 * math.sqrt(104.0)) < 1e-10
                   and loss_dict["delta_l"] == 0.006
                   and _raises(lambda: tg.apply_geometry_to_loss(
                       cv, object()), "缺少字段")))
    checks.append(("3D 几何越界/非法 tension_from 拒绝",
                   _raises(lambda: cv.geometry(20.1), "超出")
                   and _raises(lambda: cv.geometry(0.0, tension_from="mid"),
                               "tension_from")))

    # --- 2. 批量生成 ------------------------------------------------------
    kw = dict(P=1.2e6, e=-0.2, sag=-0.4,
              elems_per_span=[[1, 2], [3, 4]], Ap=1400e-6,
              fpk=1.86e9, loss=0.88)
    batch_a = tg.generate_tendons([(0.0, 20.0), (20.0, 40.0)], [0.0, 0.6], **kw)
    batch_b = tg.generate_tendons([(0.0, 20.0), (20.0, 40.0)], [0.0, 0.6], **kw)
    checks.append(("批量编号确定", [t.id for t in batch_a] == ["T1", "T2", "T3", "T4"]))
    checks.append(("批量序号确定", [t.ordinal for t in batch_a] == [1, 2, 3, 4]))
    checks.append(("批量可复现", [t.model_dump() for t in batch_a]
                   == [t.model_dump() for t in batch_b]))
    checks.append(("批量单元链", batch_a[2].elems == [3, 4]))
    checks.append(("横向偏移生效", [t.y for t in batch_a] == [0.0, 0.6, 0.0, 0.6]))
    checks.append(("重复偏移拒绝",
                   _raises(lambda: tg.generate_tendons(
                       [(0.0, 20.0)], [0.3, 0.3], P=1e6, e=0.0), "重复")))

    # --- 3. 等效荷载候选 --------------------------------------------------
    kw_c = st.prestress_kwargs()
    checks.append(("候选可构造 Prestress3D",
                   Prestress3D(**kw_c).loss == 0.9))
    checks.append(("候选单元链", kw_c["elems"] == [1]))
    kw_v = cv.prestress_kwargs()
    checks.append(("候选保留矢高", abs(kw_v["s"] + 0.4) < 1e-12))
    checks.append(("折线候选拒绝",
                   _raises(poly.prestress_kwargs, "POLYLINE")))
    unequal = tg.TendonDef(id="U1", x0=0.0, x1=20.0, z0=0.0, z1=-0.2,
                           elems=[1], P=1e6)
    checks.append(("两端不同偏心拒绝",
                   _raises(unequal.prestress_kwargs, "端点高差")))
    no_elems = tg.TendonDef(id="N1", x0=0.0, x1=20.0, P=1e6)
    checks.append(("缺单元链拒绝", _raises(no_elems.prestress_kwargs, "elems")))
    checks.append(("loss/loss_ref 互斥", _raises(
        lambda: tg.TendonDef(id="B1", x0=0.0, x1=20.0, P=1e6,
                             loss=0.8, loss_ref=3), "只能指定一个")))
    checks.append(("拒绝候选写清原因", poly.candidate_row()[1] == "拒绝"
                   and "POLYLINE" in poly.candidate_row()[-1]))

    # --- 3b. 3D PROFILE：变高抛物线/折线采样、链方向与校验 ---------------
    var_model = _profile_model()
    before = var_model.model_dump()
    vh = tg.TendonDef(
        id="VH1", profile="PARABOLIC", x0=0.0, x1=20.0, y=0.0,
        z0=1.0, z1=1.0, sag=-0.6, elems=[30, 10, 40, 21],
        stage=1, ordinal=1, P=1.0e6, e=0.55, loss=0.9,
        Ap=1400e-6, fpk=1.86e9,
    )
    kw_vh = vh.prestress_profile_kwargs(var_model)
    checks.append(("变高抛物线按 x 递增链采样为局部竖向偏心",
                   kw_vh["elems"] == [10, 21, 30, 40]
                   and _close_seq(kw_vh["profile"], [1.0, 0.3, 0.0, 0.3, 1.0])
                   and kw_vh["e"] == 0.0 and kw_vh["s"] == 0.0
                   and kw_vh["loss"] == 0.9 and kw_vh["Ap"] == 1400e-6))
    checks.append(("prestress_profile_kwargs 不修改模型/不写文件",
                   var_model.model_dump() == before))
    ps_vh = Prestress3D(**kw_vh)
    m_vh = _prestress_on(var_model, ps_vh)
    dat_vh = m_vh.to_dat()
    p_line = next(x for x in dat_vh.splitlines() if "PRESTRESS=" in x)
    checks.append(("PROFILE .dat 保持链序、模型校验通过且不压缩重排",
                   "PRESTRESS=10,21,30,40:P=1000000:PROFILE=" in dat_vh
                   and p_line.endswith(":LOSS=0.9")
                   and _close_seq(_dat_profile_values(dat_vh),
                                  kw_vh["profile"])
                   and validate_model_3d(m_vh)[0] == []))
    checks.append(("Prestress3D(**profile_kwargs) 可往返校验",
                   ps_vh.elems == [10, 21, 30, 40]
                   and _close_seq(ps_vh.profile, kw_vh["profile"]) and
                   Prestress3D.model_validate(ps_vh.model_dump()).profile
                   == ps_vh.profile))
    m_ref = _prestress_on(var_model, Prestress3D(
        elems=kw_vh["elems"], P=1.0e6, profile=kw_vh["profile"],
        loss=1.0, loss_ref=1))
    m_ref.prestress_losses = {1: PrestressLoss3D(
        sigma_con=1395e6, Ep=1.95e11, Ec=3.45e10, fpk=1860e6,
        mu=0.25, k=0.0015, theta=0.2, x=10.0, l=20.0, delta_l=0.006)}
    ref_line = next(x for x in m_ref.to_dat().splitlines()
                    if "PRESTRESS=" in x)
    checks.append(("PROFILE + LOSSREF 走关键字分支且不写 LOSS=",
                   "PRESTRESS=10,21,30,40:P=1000000:PROFILE=" in ref_line
                   and ref_line.endswith(":LOSSREF=1")
                   and ":LOSS=" not in ref_line
                   and validate_model_3d(m_ref)[0] == []))

    vp = tg.TendonDef(
        id="VP1", profile="POLYLINE", x0=0.0, x1=20.0, y=0.0,
        z0=-0.2, z1=-0.2,
        points=[tg.TendonPoint3D(x=0.0, y=0.0, z=-0.2),
                tg.TendonPoint3D(x=7.0, y=0.0, z=0.4),
                tg.TendonPoint3D(x=15.0, y=0.0, z=-0.1),
                tg.TendonPoint3D(x=20.0, y=0.0, z=-0.2)],
        elems=[30, 10, 40, 21], P=1.0e6, loss=0.87,
    )
    kw_vp = vp.prestress_profile_kwargs(var_model)
    want_vp = [-0.2, (-0.2 + 0.6 * 5.0 / 7.0) - 0.25,
               0.2125 - 0.4, -0.1 - 0.25, -0.2]
    checks.append(("折线束逐梁节点采样为局部竖向偏心",
                   kw_vp["elems"] == [10, 21, 30, 40]
                   and _close_seq(kw_vp["profile"], want_vp)))
    checks.append(("折线 PROFILE 构造 Prestress3D 后可校验",
                   not validate_model_3d(_prestress_on(
                       var_model, Prestress3D(**kw_vp)))[0]))

    rev_model = ModelSpec3D(
        title="rev_single",
        nodes=[Node3D(id=1, x=20.0, y=0.0, z=0.0),
               Node3D(id=2, x=0.0, y=0.0, z=0.0)],
        materials=[Material3D(id=1, E=2.0e11)],
        reals=[RealConst3D(id=1, A=0.01, IY=0.01, IZ=0.01,
                           J=1e-4, G=8.0e10)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        boundaries=[Boundary3D(node=2, dofs=(1, 6))],
    )
    rev_t = tg.TendonDef(id="R1", x0=0.0, x1=20.0, y=0.0,
                         z0=-0.3, z1=-0.2, elems=[1], P=1.0e6, e=-0.2)
    kw_rev = rev_t.prestress_profile_kwargs(rev_model)
    checks.append(("单单元 n1 在较大 x 端时 PROFILE 按 n1->n2 反向",
                   kw_rev["elems"] == [1]
                   and _close_seq(kw_rev["profile"], [-0.2, -0.3])))
    checks.append(("反向单单元 PROFILE 模型校验通过",
                   not validate_model_3d(_prestress_on(
                       rev_model, Prestress3D(**kw_rev)))[0]))
    kw_st = st.prestress_profile_kwargs(_model())
    checks.append(("直梁常量 PROFILE 与旧偏心一致",
                   kw_st["elems"] == [1]
                   and _close_seq(kw_st["profile"], [-0.2, -0.2])))

    checks.append(("Prestress3D PROFILE 与 E/S 互斥",
                   _raises(lambda: Prestress3D(
                       elems=[1], P=1e6, e=-0.2, profile=[-0.2, -0.2]), "互斥")
                   and _raises(lambda: Prestress3D(
                       elems=[1], P=1e6, s=-0.1, profile=[-0.2, -0.2]), "互斥")))
    checks.append(("Prestress3D PROFILE 长度/非有限负例",
                   _raises(lambda: Prestress3D(
                       elems=[1], P=1e6, profile=[-0.2]), "点数")
                   and _raises(lambda: Prestress3D(
                       elems=[1], P=1e6, profile=[-0.2, float("nan")]), "非有限")
                   and _raises(lambda: Prestress3D(
                       elems=[1], P=1e6, e=float("nan"),
                       profile=[-0.2, -0.2]), "有限")))

    b_dup = Prestress3D(elems=[10, 10], P=1e6, profile=[0.0, 0.0, 0.0])
    b_missing = Prestress3D(elems=[10, 999], P=1e6, profile=[0.0, 0.0, 0.0])
    b_order = Prestress3D(elems=[10, 30, 21, 40], P=1e6,
                          profile=[1.0, 0.3, 0.0, 0.3, 1.0])
    b_truss = Prestress3D(elems=[10, 21, 30, 40], P=1e6,
                          profile=[1.0, 0.3, 0.0, 0.3, 1.0])
    checks.append(("ModelSpec3D 拒绝重复/不存在/乱序/非梁 PROFILE",
                   _raises(lambda: ModelSpec3D.model_validate(
                       _prestress_on(var_model, b_dup).model_dump()), "重复单元")
                   and _raises(lambda: ModelSpec3D.model_validate(
                       _prestress_on(var_model, b_missing).model_dump()), "不存在")
                   and _raises(lambda: ModelSpec3D.model_validate(
                       _prestress_on(var_model, b_order).model_dump()), "连续链")
                   and _raises(lambda: ModelSpec3D.model_validate(
                       _prestress_on(_profile_model("TRUSS"), b_truss).model_dump()),
                       "梁单元")))
    loop_model = _profile_model()
    loop_model.elements[1].n2 = 1
    b_loop = Prestress3D(elems=[10], P=1e6, profile=[0.0, 0.0])
    checks.append(("ModelSpec3D 拒绝自环单元 PROFILE",
                   _raises(lambda: ModelSpec3D.model_validate(
                       _prestress_on(loop_model, b_loop).model_dump()),
                       "两端节点相同")))

    mut = m_vh.model_copy(deep=True)
    mut.stages[0].prestress[0].profile = [1.0]
    mut_len_errs = validate_model_3d(mut)[0]
    mut2 = m_vh.model_copy(deep=True)
    mut2.stages[0].prestress[0].profile[0] = float("nan")
    mut_nan_errs = validate_model_3d(mut2)[0]
    mut3 = m_vh.model_copy(deep=True)
    mut3.stages[0].prestress[0].e = 0.1
    mut_e_errs = validate_model_3d(mut3)[0]
    checks.append(("修改字段后 validate_model_3d 再拦截长度/NaN/E 冲突",
                   any("点数" in e for e in mut_len_errs)
                   and any("非有限" in e for e in mut_nan_errs)
                   and any("互斥" in e for e in mut_e_errs)))

    no_elems_p = tg.TendonDef(id="N2", x0=0.0, x1=20.0, P=1e6)
    checks.append(("profile 转换拒绝缺/重复/不存在单元",
                   _raises(lambda: no_elems_p.prestress_profile_kwargs(var_model),
                           "elems")
                   and _raises(lambda: vh.prestress_profile_kwargs(
                       var_model, elems=[10, 10]), "重复")
                   and _raises(lambda: vh.prestress_profile_kwargs(
                       var_model, elems=[10, 21, 999]), "不存在")))
    checks.append(("profile 转换拒绝非梁单元与断链/分支",
                   _raises(lambda: vh.prestress_profile_kwargs(
                       _profile_model("TRUSS")), "梁单元")
                   and _raises(lambda: vp.prestress_profile_kwargs(
                       var_model, elems=[10, 30]), "无分支开链")))
    branch_model = ModelSpec3D(
        title="branch",
        nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
               Node3D(id=2, x=5.0, y=0.0, z=0.0),
               Node3D(id=3, x=10.0, y=0.0, z=0.0),
               Node3D(id=4, x=15.0, y=0.0, z=0.0)],
        materials=[Material3D(id=1, E=2.0e11)],
        reals=[RealConst3D(id=1, A=0.01, IY=0.01, IZ=0.01,
                           J=1e-4, G=8.0e10)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2),
                  Element3D(id=2, etype=1, n1=2, n2=3),
                  Element3D(id=3, etype=1, n1=2, n2=4)],
    )
    br_t = tg.TendonDef(id="BR", x0=0.0, x1=15.0, elems=[1, 2, 3], P=1e6)
    bad_x_model = ModelSpec3D(
        title="bad_x",
        nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
               Node3D(id=2, x=5.0, y=0.0, z=0.0),
               Node3D(id=3, x=4.0, y=0.0, z=0.0)],
        materials=[Material3D(id=1, E=2.0e11)],
        reals=[RealConst3D(id=1, A=0.01, IY=0.01, IZ=0.01,
                           J=1e-4, G=8.0e10)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2),
                  Element3D(id=2, etype=1, n1=2, n2=3)],
    )
    bad_x_t = tg.TendonDef(id="BX", x0=0.0, x1=4.0, elems=[1, 2], P=1e6)
    short_t = vh.model_copy(update={"x1": 19.0})
    m_y = var_model.model_copy(deep=True)
    m_y.nodes[1].y = 0.2
    checks.append(("profile 转换拒绝分支/非递增 x/端点不一致/横向 y 不一致",
                   _raises(lambda: br_t.prestress_profile_kwargs(branch_model),
                           "无分支开链")
                   and _raises(lambda: bad_x_t.prestress_profile_kwargs(bad_x_model),
                               "严格递增")
                   and _raises(lambda: short_t.prestress_profile_kwargs(var_model),
                               "不一致")
                   and _raises(lambda: vh.prestress_profile_kwargs(m_y), "横向 y")))
    checks.append(("TendonDef 拒绝非有限几何参数",
                   _raises(lambda: tg.TendonDef(
                       id="NF", x0=0.0, x1=20.0, sag=float("nan"), P=1e6),
                       "有限")))

    # --- 3c. 3D 梁格归一化线形对象（第 73 批）--------------------------
    from tendon_geometry import LocalTendonProfile3D, parse_local_tendon_profile

    lp = parse_local_tendon_profile(
        '{"profile":"parabola","e0":-0.3,"e1":-0.1,"sag":-0.4}')
    checks.append(("归一化 PARABOLIC 采样与顶点极值",
                   isinstance(lp, LocalTendonProfile3D)
                   and _close_seq(lp.sample([0.0, 0.5, 1.0]),
                                  [-0.3, -0.6, -0.1])
                   and abs(lp.max_abs_eccentricity() - 0.60625) < 1e-12))
    lp_poly = parse_local_tendon_profile({
        "profile": "POLYLINE",
        "points": [{"s": 0.0, "e": 0.1}, {"s": 0.3, "e": -0.6},
                   {"s": 0.7, "e": 0.5}, {"s": 1.0, "e": -0.2}],
    })
    checks.append(("归一化 POLYLINE 分段插值与最大偏心",
                   lp_poly is not None
                   and _close_seq(lp_poly.sample([0.0, 0.15, 0.3, 0.5, 0.7, 1.0]),
                                  [0.1, -0.25, -0.6, -0.05, 0.5, -0.2])
                   and abs(lp_poly.max_abs_eccentricity() - 0.6) < 1e-12))
    checks.append(("归一化线形空输入返回 None",
                   parse_local_tendon_profile(None) is None
                   and parse_local_tendon_profile("") is None
                   and parse_local_tendon_profile("  ") is None))
    td_lp = lp.to_tendon_def(
        id="LP1", x0=10.0, x1=40.0, y=1.2, elems=[1, 2], P=1e6,
        loss=0.9, loss_ref=0, Ap=0.0014, Ep=2.0e11, fpk=1.86e9,
        stage=2, ordinal=3)
    checks.append(("LocalTendonProfile3D 生成 PARABOLIC TendonDef",
                   td_lp.profile == "PARABOLIC" and td_lp.x0 == 10.0
                   and td_lp.x1 == 40.0 and td_lp.y == 1.2
                   and abs(td_lp.z0 + 0.3) < 1e-12
                   and abs(td_lp.z1 + 0.1) < 1e-12
                   and abs(td_lp.sag + 0.4) < 1e-12
                   and td_lp.stage == 2 and td_lp.ordinal == 3
                   and td_lp.arc_length(td_lp.x1) > 30.0))
    td_lpoly = lp_poly.to_tendon_def(
        id="LP2", x0=10.0, x1=40.0, y=-2.0, elems=[3], P=8e5)
    checks.append(("LocalTendonProfile3D 生成 POLYLINE TendonDef",
                   td_lpoly.profile == "POLYLINE"
                   and len(td_lpoly.points) == 4
                   and abs(td_lpoly.points[0].x - 10.0) < 1e-12
                   and abs(td_lpoly.points[-1].x - 40.0) < 1e-12
                   and abs(td_lpoly.points[1].x - 19.0) < 1e-12
                   and abs(td_lpoly.points[1].z + 0.6) < 1e-12
                   and td_lpoly.y == -2.0
                   and td_lpoly.arc_length(td_lpoly.x1) > 30.0))
    loc_bad = [
        ("{bad", "JSON 解析失败"), ("[]", "非空对象"), ("{}", "非空对象"),
        ({"profile": "PARABOLIC", "oops": 1}, "存在未知键"),
        ({"profile": "ELLIPSE"}, "PARABOLIC"),
        ({"profile": "PARABOLIC", "e0": float("nan")}, "有限"),
        ({"profile": "PARABOLIC",
          "points": [{"s": 0.0, "e": 0.0}, {"s": 1.0, "e": 0.0}]},
         "不接受 points"),
        ({"profile": "POLYLINE", "points": [{"s": 0.0, "e": 0.0}]},
         "至少需要"),
        ({"profile": "POLYLINE",
          "points": [{"s": 0.1, "e": 0.0}, {"s": 1.0, "e": 0.0}]},
         "从 0 开始"),
        ({"profile": "POLYLINE",
          "points": [{"s": 0.0, "e": 0.0}, {"s": 0.5, "e": 0.0},
                     {"s": 0.5, "e": 0.2}, {"s": 1.0, "e": 0.0}]},
         "严格递增"),
        ({"profile": "POLYLINE", "sag": 1.0,
          "points": [{"s": 0.0, "e": 0.0}, {"s": 1.0, "e": 0.0}]},
         "不接受非零"),
    ]
    checks.append(("归一化线形解析拒绝非法 JSON/段型/控制点",
                   all(_raises(lambda v=v: parse_local_tendon_profile(v), msg)
                       for v, msg in loc_bad)))

    # --- 4. PSC 辅助表 ----------------------------------------------------
    refs = {(1, 1): {"Pe": 9.0e5}, (1, 2): {"Pe": 9.0e5}}
    tabs = tg.tables([st, cv], refs, n_samples=5)
    keys = ("tendon_schedule_table", "tendon_profile_table",
            "tendon_equivalence_table", "tendon_psc_table")
    checks.append(("四张辅助表齐全", all(k in tabs for k in keys)))
    gt = tabs.get("tendon_geometry_table")
    cv_row = next((r for r in (gt or {}).get("rows", []) if r[0] == "C1"), None)
    checks.append(("几何核对表：三维弧长/累计转角/折角数与 TendonDef 同源",
                   gt is not None and len(gt["rows"]) == 2 and cv_row is not None
                   and cv_row[2] == "PARABOLIC"
                   and abs(float(cv_row[3]) - cv.arc_length(20.0)) < 5e-4
                   and abs(float(cv_row[4]) - 2.0 * math.atan(0.08)) < 5e-6
                   and cv_row[6] == "0"
                   and cv_row[-1] == "未关联 LOSSREF"))
    cv_loss = cv.model_copy(update={"loss_ref": 1, "loss": 1.0})
    loss3 = PrestressLoss3D(sigma_con=1395e6, mu=0.25, k=0.0015)
    tg.apply_geometry_to_loss(cv_loss, loss3)
    checks.append(("几何核对表：与几何覆盖后的 THETA/X/L 一致（全长）",
                   tg.geometry_table([cv_loss], {1: loss3})["rows"][0][-1]
                   == "一致（全长）"))
    mid_loss = loss3.model_copy(update={"theta": loss3.theta / 2.0,
                                        "x": loss3.x / 2.0})
    bad_l = loss3.model_copy(update={"l": loss3.l + 1.0})
    checks.append(("几何核对表：中间截面手填/ l 不一致分别提示，缺失表不补零",
                   tg.geometry_table([cv_loss], {1: mid_loss})["rows"][0][-1]
                   == "x/θ 非全长或手填"
                   and tg.geometry_table([cv_loss], {1: bad_l})["rows"][0][-1]
                   == "l 不一致（需核对）"
                   and tg.geometry_table([cv_loss], {})["rows"][0][-1]
                   == "LOSSREF 表缺失"
                   and tg.geometry_table([cv_loss], None)["rows"][0][-1]
                   == "未提供损失表"
                   and loss3.theta == cv_loss.loss_geometry()["theta"]))
    checks.append(("采样表按 n_samples", len(tabs["tendon_profile_table"]["rows"]) == 10))
    psc = tabs["tendon_psc_table"]
    sigma_mpa = 9.0e5 / 1400e-6 / 1e6
    checks.append(("σpe 解析锚点", abs(float(psc["rows"][0][4]) - sigma_mpa) < 0.01))
    checks.append(("信息性限值", abs(float(psc["rows"][0][5]) - 1395.0) < 0.1))
    elong_mm = (0.5 * (1.0e6 + 9.0e5) * st.length()
                / (1400e-6 * 1.95e11) * 1000.0)
    checks.append(("伸长量粗估锚点",
                   abs(float(psc["rows"][0][6]) - elong_mm) < 0.02))
    checks.append(("信息性状态", psc["rows"][0][7] == "信息性通过"))
    missing = tg.psc_check_table([st], {})
    checks.append(("缺结果写未做", "未做" in missing["rows"][0][-1]))
    no_area = tg.psc_check_table(
        [tg.TendonDef(id="A0", x0=0.0, x1=20.0, P=1e6,
                      stage=1, ordinal=1)], refs)
    checks.append(("缺面积写未做", "未给 Ap" in no_area["rows"][0][-1]))
    checks.append(("边界声明", "不是 Midas PSC 验算" in tg.SCOPE_NOTE
                   and "不构成规范合格判定" in tg.SCOPE_NOTE))
    checks.append(("空束不出表", tg.tables([]) == {}))

    # --- 5. 默认零污染与接入 ---------------------------------------------
    model = _model()
    dat0 = model.to_dat()
    model.tendons = batch_a
    dat1 = model.to_dat()
    checks.append(("钢束不写 .dat", dat0 == dat1))
    checks.append(("束参数不写 .dat", "1400" not in dat1 and "1.2e+06" not in dat1))
    checks.append(("模型字段存在", len(model.tendons) == 4))
    res = SolveResult(kind="grillage3d")
    checks.append(("无钢束默认无表",
                   not any(k.startswith("tendon_") for k in res.tables(_model()))))
    res2 = SolveResult(kind="grillage3d", stage_prestress=refs)
    tabs2 = res2.tables(model)
    checks.append(("有钢束出四表", all(k in tabs2 for k in keys)))
    m_doc = _model()
    m_doc.tendons = [cv_loss]
    m_doc.prestress_losses = {1: loss3}
    r_doc = SolveResult(kind="grillage3d", stage_prestress=refs)
    t_doc = r_doc.tables(m_doc)
    checks.append(("result_3d 将模型 prestress_losses 传入几何核对表",
                   "tendon_geometry_table" in t_doc
                   and t_doc["tendon_geometry_table"]["rows"][0][-1]
                   == "一致（全长）"))
    dup = _model()
    dup.tendons = [st, tg.TendonDef(
        **{**st.model_dump(), "id": "S1B", "ordinal": 1})]
    checks.append(("阶段序号重复拒绝",
                   _raises(lambda: ModelSpec3D(**dup.model_dump()), "序号重复")))

    src_model = (ROOT / "model_spec_3d.py").read_text(encoding="utf-8")
    if src_model.startswith('"""兼容 shim：'):
        # B3c：根目录 shim → bridgestudio/spec/ 实现文件
        _target = src_model.split("实现已迁至 ", 1)[1].split("（", 1)[0].strip()
        _impl = ROOT / _target
        if _impl.is_file():
            src_model = _impl.read_text(encoding="utf-8")
    src_res = (ROOT / "result_3d.py").read_text(encoding="utf-8")
    if src_res.startswith('"""兼容 shim：'):
        # B3c-3：根目录 shim → bridgestudio/{result,report,ui}/ 实现文件
        _target = src_res.split("实现已迁至 ", 1)[1].split("（", 1)[0].strip()
        _impl = ROOT / _target
        if _impl.is_file():
            src_res = _impl.read_text(encoding="utf-8")
    src_rep = (ROOT / "report_3d.py").read_text(encoding="utf-8")
    if src_rep.startswith('"""兼容 shim：'):
        # B3c-3：根目录 shim → bridgestudio/{result,report,ui}/ 实现文件
        _target = src_rep.split("实现已迁至 ", 1)[1].split("（", 1)[0].strip()
        _impl = ROOT / _target
        if _impl.is_file():
            src_rep = _impl.read_text(encoding="utf-8")
    checks.append(("模型字段声明", "tendons: list[TendonDef]" in src_model))
    checks.append(("结果层接入", "tendon_geometry.tables" in src_res))
    checks.append(("报告章接入", "钢束几何与 PSC 辅助表" in src_rep))

    bad = [name for name, ok in checks if not ok]
    if bad:
        print("FAIL verify_tendon_geometry:", ", ".join(bad))
        return 1
    print(f"PASS verify_tendon_geometry: {len(checks)}/{len(checks)} "
          "钢束几何、批量生成、候选映射与 PSC 辅助表均通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
