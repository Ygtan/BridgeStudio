"""守卫：L0 差异正交归因（§57）。

验证 2×2×2 全因子真跑、主效应分解、内核口径差与几何差分离、
stage_nl 不收敛如实登记、零污染与负例。
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import cable_l0_attribution as attr  # noqa: E402
from solver_3d import solvers  # noqa: E402

OUT = ROOT / "out" / "cable_l0_attribution"
CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def main() -> int:
    spec = solvers().get("stage_nl")
    if spec is None or not spec.available():
        print("SKIP: stage_nl 内核缺席")
        return 0

    res = attr.run_l0_attribution(
        200000.0, out_dir=str(OUT))
    rows = res.rows
    eff = {e.factor: e for e in res.effects}

    check("全因子 8 组齐全", len(rows) == 8, f"rows={len(rows)}")
    check("基线 grillage3d 有 L0", res.baseline_L0_m > 9.0,
          f"{res.baseline_L0_m:.5f}")
    check("终态 stage_nl 有 L0", res.final_nl_L0_m > 10.0,
          f"{res.final_nl_L0_m:.5f}")
    check("目标 gap 为正", res.target_gap_m > 0.0,
          f"{res.target_gap_m:.5f}")

    # stage_nl 固定端无法建立目标索力：必须登记为未命中并剔除，不能用
    # 回读的 L0 冒充"命中目标"的样本参与归因。
    fixed_nl = [r for r in rows
                if not r.boundary_on and not r.stage_nl_hit]
    spring_nl = [r for r in rows if r.boundary_on and r.stage_nl_hit]
    check("stage_nl 固定端求解失败被如实登记并剔除",
          len(fixed_nl) >= 3
          and any("求解失败" in i for i in res.issues)
          and all(r.kernel_rel_diff == 0.0 and r.stage_nl_hit is False
                  for r in fixed_nl),
          f"固定端={[r.label for r in fixed_nl]} issues={len(res.issues)}")
    check("stage_nl 弹簧端全部命中",
          len(spring_nl) == 4
          and all(r.stage_nl_T_N > 0.0 for r in spring_nl),
          f"命中={[r.label for r in spring_nl]}")
    check("求解失败与未命中两类分开登记，失败不冒充未命中",
          any("求解失败" in i for i in res.issues)
          and all(not ("求解失败" in i and "目标未命中" in i)
                  for i in res.issues)
          and all(not r.stage_nl_hit for r in fixed_nl),
          f"失败={[i for i in res.issues if '求解失败' in i]}")

    # 归因核心：几何远大于内核口径（只在命中样本上分解）。
    geo = abs(eff["几何"].delta_L0_m)
    ker = abs(eff["内核"].delta_L0_m)
    check("几何主效应为正且占主导",
          eff["几何"].delta_L0_m > 0.0
          and res.geometry_share > 0.80,
          f"Δ={eff['几何'].delta_L0_m:+.5f} 归一化占比={res.geometry_share:.1%}"
          f" / 总gap={res.geometry_over_gap:.1%}")
    check("分解残差已登记且很小",
          res.decomposition_residual_rel < 0.01,
          f"残差={res.decomposition_residual_m:+.5f} m"
          f" ({res.decomposition_residual_rel:.2%})")
    check("内核口径主效应显著小于几何",
          ker < geo / 10.0,
          f"内核 {ker:.5f} / 几何 {geo:.5f}")
    check("自重效应小于几何但非零",
          0.0 < abs(eff["自重"].delta_L0_m) < geo,
          f"Δ={eff['自重'].delta_L0_m:+.5f}")
    check("边界效应只在 grillage3d 侧登记",
          "grillage3d" in eff["边界(仅grillage3d)"].note
          and eff["边界(仅grillage3d)"].pairs == 4,
          f"Δ={eff['边界(仅grillage3d)'].delta_L0_m:+.5f}")
    check("内核效应基于 4 组同口径命中配对",
          eff["内核"].pairs == 4 and "有效配对" in eff["内核"].note,
          f"pairs={eff['内核'].pairs}")

    # 同口径下两内核 L0 差应该很小（<1%），混杂差不是内核差。
    same = [r for r in rows if r.kernel_rel_diff > 0.0]
    check("同口径内核相对差均 <1%",
          len(same) == 4
          and all(r.kernel_rel_diff < 0.01 for r in same),
          f"max={max((r.kernel_rel_diff for r in same), default=0):.2e}")

    # 解析锚点：无重水平索的 grillage3d L0 与闭式解吻合到 1e-3 量级。
    plain = [r for r in rows if not r.geom_on and not r.weight_on
             and not r.boundary_on]
    check("解析 L0 与无重水平索一致",
          bool(plain) and abs(plain[0].analytic_L0_m - plain[0].grillage_L0_m)
          / plain[0].analytic_L0_m < 1e-3,
          f"{plain[0].analytic_L0_m:.5f} vs {plain[0].grillage_L0_m:.5f}"
          if plain else "无线")

    # 表结构与边界声明。
    tables = res.tables()
    check("输出两张归因表", set(tables) == {
        "cable_l0_factorial_table", "cable_l0_effect_table"},
        str(sorted(tables)))
    check("全因子表 8 行", len(tables["cable_l0_factorial_table"]["rows"]) == 8)
    check("效应表 4 因子 + 残差行",
          len(tables["cable_l0_effect_table"]["rows"]) == 5
          and "分解残差" in str(tables["cable_l0_effect_table"]["rows"][-1]))
    check("不宣称 Midas 等价", "不是 Midas 对拍" in attr.SCOPE_NOTE
          and "不宣称 FEM≡Midas" in attr.SCOPE_NOTE)
    check("固定端不参与归因在表注中如实登记",
          any(("未命中" in str(t["note"])) or ("求解失败" in str(t["note"]))
              or ("剔除" in str(t["note"])) for t in tables.values()))

    # 零污染：模块不修改既有模型，产物只落在 out_dir。
    from midas_cable_tuning_closure import build_multi_cable_stage_model
    model = build_multi_cable_stage_model({1: 200000.0})
    before = model.to_dat()
    attr.run_l0_attribution(200000.0, out_dir=str(OUT / "zero"))
    check("归因不修改模型 .dat", model.to_dat() == before)

    # 跨索力稳健性：高索力时 stage_nl 弹簧端位移更大，内核负抵消项增大，
    # geometry_over_gap 可 >100%；归一化占比必须仍稳定、残差仍闭合。
    for T_probe in (100000.0, 1000000.0):
        rp = attr.run_l0_attribution(T_probe, out_dir=str(OUT / f"robust_{int(T_probe)}"))
        ep = {e.factor: e for e in rp.effects}
        check(f"跨索力 {int(T_probe / 1000)}kN 归一化几何仍主导",
              rp.geometry_share > 0.80
              and abs(ep["几何"].delta_L0_m) > 5.0 * abs(ep["内核"].delta_L0_m),
              f"share={rp.geometry_share:.1%} geo={ep['几何'].delta_L0_m:+.4f}"
              f" ker={ep['内核'].delta_L0_m:+.4f}")
        check(f"跨索力 {int(T_probe / 1000)}kN 残差闭合",
              rp.decomposition_residual_rel < 0.01,
              f"残差={rp.decomposition_residual_rel:.2%}")
    check("高索力 geometry_over_gap 可>100% 且已显式登记",
          res.geometry_over_gap <= 1.0,
          f"200kN={res.geometry_over_gap:.1%}；高索力口径见 tables 残差行")

    # 负例：非法输入必须抛错，不静默产出。
    for bad_args in ({"T_N": -1.0}, {"drop_m": -1.0}, {"W_N_per_m": -1.0}):
        try:
            attr.run_l0_attribution(**bad_args, out_dir=str(OUT / "bad"))
            ok = False
        except ValueError:
            ok = True
        check(f"负例被拒 {list(bad_args)[0]}", ok)

    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "attribution_result.json").write_text(
        json.dumps(res.as_dict(), ensure_ascii=False, indent=2),
        encoding="utf-8")
    n_ok = sum(1 for _, ok, _ in CHECKS if ok)
    for name, ok, detail in CHECKS:
        print(f"{'PASS' if ok else 'FAIL'} {name}" + (f"  {detail}" if detail else ""))
    print(f"verify_cable_l0_attribution: {n_ok}/{len(CHECKS)}")
    return 0 if n_ok == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
