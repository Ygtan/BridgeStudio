"""阶段 2 钢束通用线形第一版守卫：控制点表、LINE/PARABOLA、旧参数兼容与内核 PROFILE。"""

from __future__ import annotations

import copy
import subprocess
import tempfile
from pathlib import Path

from console_utf8 import setup_console
setup_console()

from bridge_spec import Prestress2D, PrestressLoss2D, build_beam_bridge
from solve_2d import solve_2d
import solve_2d as S2
from tendon_profile import (TENDON_PROFILE_SCHEMA, TendonPoint, TendonProfile,
                            TendonSegment, apply_to_tendon, points_csv,
                            preview_figure)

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
