"""阶段 2 钢束通用线形第一版守卫：控制点表、LINE/PARABOLA、旧参数兼容与内核 PROFILE。"""

from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
if str(_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_ROOT))
del _sys, _Path, _ROOT
import copy
import math
import subprocess
import tempfile
from pathlib import Path

from console_utf8 import setup_console
setup_console()

from bridge_spec import Prestress2D, PrestressLoss2D, build_beam_bridge
from solve_2d import solve_2d
import solve_2d as S2
from tendon_profile import (TendonPoint, TendonProfile,
                            TendonSegment, TendonGeometry,
                            apply_geometry_to_loss, apply_to_tendon,
                            geometry_table_2d, points_csv, preview_figure)

PASS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    PASS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


def raises(fn, needle: str = "") -> bool:
    try:
        fn()
    except Exception as exc:  # pydantic ValidationError 也继承 ValueError
        return needle in str(exc)
    return False


def _kernel_supports_profile(probe: Path) -> bool:
    """行为探针：旧二进制也含 TEMP_PROFILE 字样，不能只查静态子串。"""
    if b"PROFILE" not in probe.read_bytes():
        return False
    dat = """*TITLE
profile-capability
*NODE
1 0 0
2 5 0
*ET
1 BEAM
*MP
1 E=3.45e10 DENS=0
*R
1 A=0.1 I=0.01 WT=0.02 WB=0.02
*TYPE,1
*MAT,1
*REAL,1
*EN,1,1,2
*BOUNDARY
1 1 0
2 2 0
*PRESTRESS
1 ELEM=1 P=1000000 F=0 E1=0 E2=0 LOSS=1 METHOD=TENDON APS=0.001 EPS=195e9 PROFILE=0,0.1,0.2
*END
"""
    with tempfile.TemporaryDirectory(prefix="bs_profile_cap_") as td:
        p = Path(td) / "cap.dat"
        p.write_text(dat, encoding="ascii")
        try:
            r = subprocess.run(
                [str(probe), str(p)], capture_output=True, text=True,
                encoding="utf-8", errors="replace", timeout=30,
            )
        except (OSError, subprocess.TimeoutExpired):
            return False
    msg = (r.stdout or "") + (r.stderr or "")
    # 新内核明确拒绝点数不匹配；旧内核忽略 PROFILE，不会给出该错误。
    return r.returncode != 0 and "PROFILE" in msg and "节点数" in msg


E = 3.45e10
H, B, TW, TF = 2.0, 8.0, 0.30, 0.25
EP, AP, PE = 1.95e11, 0.01, 3.0e6
LOSS = dict(sigma_con=1395e6, Ep=EP, Ec=E, fpk=1860e6,
            mu=0.0, k=0.0, theta=0.0, x=0.0, delta_l=0.0, l=30.0,
            t1=0.0, t2=0.0, sigma_pc4=0.0, sigma_pc6=0.0,
            psi=0.0, zeta=0.3, eps_cs=0.0, phi=0.0, rho=0.0,
            rho_ps=1.0, post=True, rebar=False)


def main() -> int:
    # 修正夹具：build_beam_bridge 的 span 是总长，因此 30m 单跨/90m 三跨。
    def make_model(nspan, nelem, profile=None, legacy=None):
        spec = build_beam_bridge(
            span=30.0 * nspan, n_spans=nspan, n_elem=nelem,
            shape="box", h=H, b=B, tw=TW, tf=TF,
            material="混凝土 C50", udl_kN=0.0, gravity=0.0)
        spec.prestress_losses = {1: PrestressLoss2D(**{**LOSS, "l": 30.0 * nspan})}
        if profile is not None:
            ps = Prestress2D(id=1, elems=list(range(1, nelem + 1)), P=PE,
                             F=0.0, E1=0.0, E2=0.0, loss_ref=1,
                             method="TENDON", Ap=AP, Ep=EP)
            apply_to_tendon(profile, ps, spec)
        else:
            ps = Prestress2D(id=1, elems=list(range(1, nelem + 1)), P=PE,
                             F=legacy[0], E1=legacy[1], E2=legacy[2],
                             loss_ref=1, method="TENDON", Ap=AP, Ep=EP)
        spec.prestresses = [ps]
        return spec, ps

    print("\n[1] 控制点表 / 分段解析曲线")
    p = TendonProfile(
        id=7, name="三跨反弯束",
        points=[TendonPoint(s=s, e=e) for s, e in
                ((0, -1.0), (7.5, -0.25), (15, 0.6), (22.5, -0.25),
                 (30, 0.6), (37.5, -0.25), (45, -1.0))],
        segments=[TendonSegment(start=i, end=i + 1, shape="PARABOLA", sag=-0.2)
                  for i in range(6)])
    e_mid, seg, xi = p.evaluate(7.5 + 3.75)
    expected_mid = (-0.25 + 0.6) / 2 + 4 * (-0.2) * 0.25
    check("分段抛物线中点闭式", seg == 1 and abs(xi - 0.5) < 1e-12
          and abs(e_mid - expected_mid) < 1e-12, f"{e_mid}")
    check("段端点与相邻控制点连续", abs(p.evaluate(15)[0] - 0.6) < 1e-12)
    rows = p.to_rows()
    p2 = TendonProfile.from_rows(rows, id=7, name="三跨反弯束")
    check("界面行表往返几何与段型一致", p2.to_dict() == p.to_dict())
    check("CSV 导出含 s/e/shape/sag", points_csv(p).startswith("s,e,shape,sag"))
    sampled = p.sample([0, 45], max_error=0.002)
    check("稀疏节点时自适应补点", len(sampled) > 20, f"{len(sampled)} 点")
    check("范围外不外推", raises(lambda: p.evaluate(-0.1), "超出"))
    check("非递增里程拒绝", raises(lambda: TendonPoint(s=3, e=0) and
          TendonProfile(points=[TendonPoint(s=0, e=0), TendonPoint(s=3, e=0),
                                TendonPoint(s=3, e=1)]), "严格递增"))
    check("LINE 非零 sag 拒绝", raises(lambda: TendonSegment(start=0, end=1,
                                                            shape="LINE", sag=0.2), "必须为 0"))
    check("未知段型拒绝", raises(lambda: TendonSegment(start=0, end=1, shape="ARC", sag=0), "PARABOLA"))

    print("\n[1b] 解析几何：斜率/切线角/累计转角/真实弧长与损失参数联动")
    line_p = TendonProfile.from_kernel_legacy(
        length=30.0, e1_down=0.0, e2_down=0.0, sag_down=0.0)
    g_line = line_p.geometry(30.0)
    check("零矢高直线束：弧长=投影长、切线角与累计转角为 0",
          isinstance(g_line, TendonGeometry)
          and abs(g_line.arc_length_m - 30.0) < 1e-12
          and abs(g_line.slope) < 1e-12
          and abs(g_line.tangent_angle_rad) < 1e-12
          and abs(g_line.turning_angle_rad) < 1e-12)
    par = TendonProfile.from_kernel_legacy(
        length=30.0, e1_down=0.0, e2_down=0.0, sag_down=1.2)
    g_full = par.geometry(30.0)
    g_mid = par.geometry(15.0)
    expected_turn = 2.0 * math.atan(0.16)
    # 独立数值积分（Simpson）与解析弧长闭式对拍。
    _n = 20000
    _h = 30.0 / _n
    _num_arc = 0.0
    for _k in range(_n):
        _a = _k * _h
        _b = _a + _h
        _m = 0.5 * (_a + _b)
        _num_arc += _h / 6.0 * (
            math.sqrt(1.0 + par.slope(_a) ** 2)
            + 4.0 * math.sqrt(1.0 + par.slope(_m) ** 2)
            + math.sqrt(1.0 + par.slope(_b) ** 2))
    check("对称抛物线：解析弧长与数值积分一致、累计转角=2·atan(0.16)",
          abs(g_full.arc_length_m - _num_arc) < 1e-9
          and abs(g_full.turning_angle_rad - expected_turn) < 1e-12
          and abs(g_mid.turning_angle_rad - math.atan(0.16)) < 1e-12
          and abs(g_mid.arc_length_m - 0.5 * g_full.arc_length_m) < 1e-12,
          f"arc={g_full.arc_length_m:.9f} vs {_num_arc:.9f}")
    g_end = par.geometry(0.0, tension_from="end")
    g_end_mid = par.geometry(15.0, tension_from="end")
    check("从末端张拉：远端/中段弧长与转角对称",
          abs(g_end.arc_length_m - g_full.arc_length_m) < 1e-12
          and abs(g_end.turning_angle_rad - g_full.turning_angle_rad) < 1e-12
          and abs(g_end_mid.arc_length_m - g_mid.arc_length_m) < 1e-12
          and abs(g_end_mid.turning_angle_rad - g_mid.turning_angle_rad) < 1e-12)
    kink_p = TendonProfile(
        points=[TendonPoint(s=0.0, e=0.0), TendonPoint(s=10.0, e=0.0),
                TendonPoint(s=20.0, e=10.0)],
        segments=[TendonSegment(start=0, end=1, shape="LINE", sag=0.0),
                  TendonSegment(start=1, end=2, shape="LINE", sag=0.0)])
    ks = kink_p.kinks()
    g_k = kink_p.geometry(20.0)
    g_km = kink_p.geometry(15.0)
    check("两根直线折角：kinks 识别 45° 折角，累计转角/弧长闭式一致",
          len(ks) == 1 and abs(ks[0][0] - 10.0) < 1e-12
          and abs(ks[0][1] - math.pi / 4.0) < 1e-12
          and abs(g_k.turning_angle_rad - math.pi / 4.0) < 1e-12
          and abs(g_k.arc_length_m - (10.0 + 10.0 * math.sqrt(2.0))) < 1e-10
          and abs(g_km.turning_angle_rad - math.pi / 4.0) < 1e-12
          and abs(g_km.arc_length_m - (10.0 + 5.0 * math.sqrt(2.0))) < 1e-10
          and par.kinks() == [])
    check("几何范围外与非法 tension_from 显式拒绝",
          raises(lambda: par.geometry(30.1), "超出")
          and raises(lambda: par.geometry(0.0, tension_from="mid"), "tension_from"))
    lg = par.loss_geometry()
    lg_mid = par.loss_geometry(15.0)
    check("loss_geometry 默认远端全长（保守），指定 s 取中间截面",
          abs(lg["theta"] - g_full.turning_angle_rad) < 1e-12
          and abs(lg["x"] - g_full.arc_length_m) < 1e-12
          and abs(lg["l"] - g_full.total_arc_length_m) < 1e-12
          and abs(lg_mid["theta"] - g_mid.turning_angle_rad) < 1e-12
          and abs(lg_mid["x"] - g_mid.arc_length_m) < 1e-12
          and lg["kink_count"] == 0)
    loss_obj = PrestressLoss2D(**{**LOSS, "mu": 0.25, "k": 0.0015,
                                  "theta": 0.123, "x": 7.0, "l": 10.0,
                                  "delta_l": 0.006})
    geo_applied = apply_geometry_to_loss(par, loss_obj)
    dat_loss = loss_obj.to_dat(1)
    check("apply_geometry_to_loss 只覆盖 theta/x/l，保留 mu/k/delta_l 并写入 .dat",
          abs(loss_obj.theta - lg["theta"]) < 1e-12
          and abs(loss_obj.x - lg["x"]) < 1e-12
          and abs(loss_obj.l - lg["l"]) < 1e-12
          and loss_obj.mu == 0.25 and loss_obj.k == 0.0015
          and loss_obj.delta_l == 0.006
          and geo_applied["theta"] == lg["theta"]
          and "THETA=0.317311" in dat_loss and "X=30.1275" in dat_loss,
          dat_loss[:160])
    loss_dict = {"theta": 0.0, "x": 0.0, "l": 5.0, "delta_l": 0.006}
    apply_geometry_to_loss(kink_p, loss_dict)
    check("dict 损失参数同样覆盖且保留 delta_l",
          abs(loss_dict["theta"] - math.pi / 4.0) < 1e-12
          and abs(loss_dict["x"] - (10.0 + 10.0 * math.sqrt(2.0))) < 1e-10
          and loss_dict["delta_l"] == 0.006
          and raises(lambda: apply_geometry_to_loss(
              par, object()), "缺少字段"))
    ps_tmp = Prestress2D(id=1, elems=[], loss_ref=1, method="TENDON",
                         tendon_profile=par.to_dict())
    gt2 = geometry_table_2d([ps_tmp], {1: loss_obj})
    mid_loss = loss_obj.model_copy(update={"theta": loss_obj.theta / 2.0,
                                           "x": loss_obj.x / 2.0})
    bad_l = loss_obj.model_copy(update={"l": loss_obj.l + 1.0})
    check("2D 几何核对表：一致（全长）/中间截面/l 不一致/缺表/快捷束不出表",
          bool(gt2) and gt2["rows"][0][-1] == "一致（全长）"
          and abs(float(gt2["rows"][0][2]) - lg["l"]) < 5e-4
          and abs(float(gt2["rows"][0][3]) - lg["theta"]) < 5e-6
          and geometry_table_2d([ps_tmp], {1: mid_loss})["rows"][0][-1]
          == "x/θ 非全长或手填"
          and geometry_table_2d([ps_tmp], {1: bad_l})["rows"][0][-1]
          == "l 不一致（需核对）"
          and geometry_table_2d([ps_tmp], {})["rows"][0][-1] == "LOSSREF 表缺失"
          and geometry_table_2d([Prestress2D(id=2, loss_ref=1)], {1: loss_obj}) == {})
    _app_src = (Path(__file__).resolve().parents[2] / "app.py").read_text(encoding="utf-8")
    check("工作台提供束线几何→损失 THETA/X/L 显式勾选与过期判断",
          "tendon_profile2d_auto_loss" in _app_src
          and "apply_geometry_to_loss" in _app_src
          and "profile2dautoloss" in _app_src
          and "累计转角" in _app_src)

    probe = S2._find_exe("example_mixed.exe")
    if probe is None or not _kernel_supports_profile(probe):
        print("  [跳过] 当前 example_mixed.exe 尚未包含完整 PROFILE 语义或构建已过期；"
              "可用 BRIDGESTUDIO_FEM_BUILD_DIR 指向新构建目录")
        failed = [n for n, ok, _ in PASS if not ok]
        print(f"\n{len(PASS) - len(failed)}/{len(PASS)} 通过")
        return 1 if failed else 0
    check("2D 内核包含 PROFILE 能力", True, str(probe.parent))

    with tempfile.TemporaryDirectory(prefix="bs_tendon_profile_") as td:
        print("\n[2] 旧 E1/E2/F 快捷入口无损落到通用 PROFILE")
        # 旧内核向下为正：E1=E2=0, F=1.2；通用口径向上为正，转换后 sag=-1.2。
        legacy_spec, legacy_ps = make_model(1, 20, legacy=(1.2, 0.0, 0.0))
        legacy_profile = TendonProfile.from_kernel_legacy(
            length=30.0, e1_down=0.0, e2_down=0.0, sag_down=1.2)
        prof_spec, prof_ps = make_model(1, 20, profile=legacy_profile)
        check("旧快捷参数不写 PROFILE，新线形写满 21 个梁节点",
              legacy_ps.profile == [] and len(prof_ps.profile) == 21)
        check("原始控制点束线仅 Python 侧保存，不写 .dat/默认序列化",
              prof_ps.tendon_profile is not None
              and "tendon_profile" not in prof_ps.model_dump()
              and "tendon_profile" not in prof_spec.to_dat())
        # 独立按旧公式求值，与写回 kernel 的 profile（向下为正）逐点相同。
        expected_nodes = []
        for k in range(21):
            xi = k / 20.0
            expected_nodes.append(1.2 * 4.0 * xi * (1.0 - xi))
        check("旧 F=1.2 每节点与内核公式逐点一致",
              all(abs(a - b) < 1e-10 for a, b in zip(prof_ps.profile, expected_nodes)))
        r_legacy = solve_2d(legacy_spec, out_dir=td + "/legacy", dat_name="legacy.dat")
        r_profile = solve_2d(prof_spec, out_dir=td + "/profile", dat_name="profile.dat")
        max_db = max(abs(r_legacy.final_beam[k][c] - r_profile.final_beam[k][c])
                     for k in r_legacy.final_beam for c in ("N", "My", "Vz"))
        max_disp = max(abs(r_legacy.final_disp[k] - r_profile.final_disp[k])
                       for k in r_legacy.final_disp)
        check("同一快捷线形旧字段/PROFILE 求解答复一致",
              max_db < 1e-3 and max_disp < 1e-10,
              f"max beam diff={max_db:.3e}, max disp diff={max_disp:.3e}")
        check(".dat 写出显式 PROFILE 且两解筋力同值",
              " PROFILE=" in prof_spec.to_dat()
              and abs(r_legacy.tendon["force_median_N"]
                      - r_profile.tendon["force_median_N"]) < 1e-2)
        geo_loss = PrestressLoss2D(**{**LOSS, "mu": 0.25, "k": 0.0015,
                                      "delta_l": 0.006, "psi": 0.0})
        g_geo = apply_geometry_to_loss(par, geo_loss)
        geo_spec, _geo_ps = make_model(1, 20, profile=par)
        geo_spec.prestress_losses = {1: geo_loss}
        r_geo = solve_2d(geo_spec, out_dir=td + "/geo_loss", dat_name="geo_loss.dat",
                         loss_detail=True)
        grow = (r_geo.prestress_loss.get("rows") or [{}])[0] if isinstance(
            r_geo.prestress_loss, dict) else {}
        exp_sl1 = geo_loss.sigma_con * (
            1.0 - math.exp(-(geo_loss.mu * g_geo["theta"]
                             + geo_loss.k * g_geo["x"])))
        check("几何 theta/x 真正进入内核 σl1 公式（loss_detail 回读）",
              r_geo.prestress_loss.get("status") == "ok"
              and abs(float(grow.get("SL1") or 0.0) - exp_sl1) / exp_sl1 < 1e-6,
              f"SL1={grow.get('SL1')} vs {exp_sl1:.6g}")
        import report_2d

        rep2d = report_2d.build_2d_document(r_geo, geo_spec)
        gtab2 = rep2d.tables.get("prestress_loss_geometry_table") or {}
        check("2D 报告损失章挂出控制点束线几何核对表（只读，一致全长）",
              bool(gtab2) and gtab2["rows"][0][-1] == "一致（全长）"
              and any(b.get("type") == "table"
                      and b.get("key") == "prestress_loss_geometry_table"
                      for b in rep2d.blocks))

        print("\n[3] 多段反弯束真实 TENDON 求解与非法输入拒绝")
        # 三跨 90m、90 单元，一条贯穿全桥的 7 点反弯束；结构梁仍是 90 根。
        p3 = TendonProfile(
            id=1, name="三跨连续反弯束",
            points=[TendonPoint(s=s, e=e) for s, e in
                    ((0, -1.0), (7.5, -0.25), (15, 0.6), (22.5, -0.25),
                     (30, 0.6), (37.5, -0.25), (45, -1.0))],
            segments=[TendonSegment(start=i, end=i + 1, shape="PARABOLA", sag=-0.15)
                      for i in range(6)])
        # 这条演示束长 45m：用三跨总长 45m 的 90 单元夹具（每跨15m）。
        spec3 = build_beam_bridge(span=45.0, n_spans=3, n_elem=90,
                                  shape="box", h=H, b=B, tw=TW, tf=TF,
                                  material="混凝土 C50", udl_kN=0.0, gravity=0.0)
        spec3.prestress_losses = {1: PrestressLoss2D(**{**LOSS, "l": 45.0})}
        ps3 = Prestress2D(id=1, elems=list(range(1, 91)), P=PE, F=0, E1=0,
                          E2=0, loss_ref=1, method="TENDON", Ap=AP, Ep=EP)
        kp = apply_to_tendon(p3, ps3, spec3)
        spec3.prestresses = [ps3]
        check("多段控制点映射到 91 个梁节点偏心", len(kp) == 91)
        r3 = solve_2d(spec3, out_dir=td + "/p3", dat_name="p3.dat")
        check("三跨多段束求解成功且自动筋不污染梁结果",
              len(r3.final_beam) == 180 and r3.tendon.get("status") == "ok"
              and r3.tendon.get("n_tendon_elems") == 90)
        # 折线反弯束在转折节点由多根杆汇交，筋力沿程可受节点"滑轮/锚固"
        # 理想化影响，不强行要求与直线束同等的均匀性；只要求有限、正拉力且
        # 不发生数量级异常，保留真实极差供工程复核。
        check("多段反弯束筋力有限为正且极差可复核",
              r3.tendon["force_min_N"] > 0
              and r3.tendon["force_interior_spread_rel"] < 0.1,
              f"min={r3.tendon['force_min_N']:.3g}, "
              f"spread={r3.tendon['force_interior_spread_rel']:.3e}")

        # 校验层与 apply 的范围错误。
        bad_len = TendonProfile.from_kernel_legacy(length=45, e1_down=1, e2_down=1)
        check("任意控制点数都会采样到全部 91 个梁节点",
              len(apply_to_tendon(bad_len, ps3, spec3)) == 91)
        wrong_range = TendonProfile.from_kernel_legacy(length=30, e1_down=1, e2_down=1)
        check("profile 里程与梁链不一致拒绝",
              raises(lambda: apply_to_tendon(wrong_range, ps3, spec3), "不一致"))
        bad_spec = copy.deepcopy(spec3)
        bad_spec.prestresses[0].profile = bad_spec.prestresses[0].profile[:-1]
        check("模型校验拦 profile 点数错误",
              any("profile 长度" in e for e in bad_spec.validate_model()))

        # 预览函数可生成图，不参与求解。
        fig = preview_figure(p, title="预览")
        import matplotlib.pyplot as plt
        plt.close(fig)
        check("预览函数可产出图形对象", fig is not None)

    failed = [n for n, ok, _ in PASS if not ok]
    print(f"\n{len(PASS) - len(failed)}/{len(PASS)} 通过")
    if failed: print("失败项：" + "、".join(failed))
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
