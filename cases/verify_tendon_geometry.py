#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""P1-5 钢束几何对象、批量生成与 PSC 辅助表守卫（离线可跑）。

锁定四件事：
1. 抛物线/折线采样与束长有解析锚点，不是“画一条线就算数”；
2. 批量生成可复现，重复编号/重复横向偏移显式拒绝；
3. 只有内核可表达的抛物线束给等效荷载候选，折线/变高/缺 elems 拒绝；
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
    Node3D, Prestress3D, PrestressLoss3D, RealConst3D,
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
    src_res = (ROOT / "result_3d.py").read_text(encoding="utf-8")
    src_rep = (ROOT / "report_3d.py").read_text(encoding="utf-8")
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
