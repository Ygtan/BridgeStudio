#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""3D 箱梁梁格显式多车道线 → 完整状态影响线 → 静力对拍守卫。"""
from __future__ import annotations

import hashlib
import json
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from console_utf8 import setup_console  # noqa: E402
setup_console()

import fem_eigen_3d  # noqa: E402
import live_state_concurrent as LSC  # noqa: E402
from grillage_3d import build_box_grillage_3d  # noqa: E402
from model_doc import DEFAULTS, ModelDoc  # noqa: E402
from model_spec_3d import NodalLoad3D, Stage3D  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


def close(a: float, b: float, rel: float = 1e-5, abs_tol: float = 1e-5) -> bool:
    return abs(a - b) <= max(abs_tol, rel * max(abs(a), abs(b)))


def explicit_model():
    return build_box_grillage_3d(
        spans=(10.0, 10.0, 10.0), B=12.0, n_lines=9, panel=5.0,
        q_deck=0.0, staged=False, lane_code="JTG_D60",
        lane_ys=(-4.5, -1.5, 1.5, 4.5), lane_impacts=(1.25, 1.25, 1.25, 1.25))


def lane_dat_lines(model) -> list[str]:
    lines = model.to_dat().splitlines()
    out: list[str] = []
    for i, line in enumerate(lines):
        if line.strip() == "*LANE_3D" and i + 1 < len(lines):
            out.append(lines[i + 1])
    return out


def offline_checks() -> None:
    print("[1] 默认零污染与显式多车道建模")
    h0 = hashlib.sha256(build_box_grillage_3d().to_dat().encode()).hexdigest()
    h1 = hashlib.sha256(build_box_grillage_3d(
        staged=True, lane_code="JTG_D60").to_dat().encode()).hexdigest()
    check("默认无车道 .dat 保持原黄金哈希",
          h0 == "f46d17f973734b43079bfdbb463316e816e056e4ef3699b8c90548d3a5eda409", h0[:12])
    check("既有中梁单车道 .dat 保持原黄金哈希",
          h1 == "fbd10208e5a52f967d77d586d7a1d2a1a7bd911ef82c10c4439e155148a28b34", h1[:12])

    m = explicit_model()
    node_by_id = {n.id: n for n in m.nodes}
    ys = (-4.5, -1.5, 1.5, 4.5)
    lane_ok = len(m.lanes) == 4
    for lane, want_y in zip(m.lanes, ys):
        lane_ok &= all(abs(node_by_id[nid].y - want_y) < 1e-9 for nid in lane.nodes)
        lane_ok &= (lane.code == "JTG_D60" and abs(lane.impact - 1.25) < 1e-12
                    and lane.reduction == 1.0 and lane.lane_count == 1
                    and lane.eccentricity == 1.0)
    lane_ok &= len({tuple(lane.nodes) for lane in m.lanes}) == 4
    check("4 条显式车道各绑定一条真实纵梁节点链且无隐藏横向系数", lane_ok)

    dl = lane_dat_lines(m)
    check("DAT 写 4 个 LANE_3D、节点链不同、各 1.25 冲击且无 LANE_COUNT/REDUCTION",
          len(dl) == 4
          and len({ln.split()[0] for ln in dl}) == 4
          and all("CODE=JTG_D60" in ln and "IMPACT=1.25" in ln for ln in dl)
          and all("LANE_COUNT=" not in ln and "REDUCTION=" not in ln
                  and "ECCENTRICITY=" not in ln for ln in dl))

    print("[2] 界面参数校验与非法显式车道拒绝")
    p = dict(DEFAULTS["grillage3d"])
    p.update({"n_lines": 9, "lane_ys": "-4.5，-1.5, 1.5, 4.5",
              "staged": False})
    doc = ModelDoc("beam_bridge", p, dimension="3d")
    errs = doc.validate()
    check("模型面板可输入显式车道中心并解析出 4 条车道",
          not errs and len(doc.model.lanes) == 4,
          "" if not errs else str(errs[:2]))

    bad_doc = ModelDoc("beam_bridge", {**p, "lane_ys": "4.7"}, dimension="3d")
    bad_errs = bad_doc.validate()
    check("面板对未落在纵梁线车道给出中文拒绝",
          any("未落在纵梁节点线" in x for x in bad_errs), str(bad_errs[:2]))

    def rejects(fn, needle: str) -> bool:
        try:
            fn()
        except ValueError as exc:
            return needle in str(exc)
        return False

    base = dict(spans=(10.0, 10.0, 10.0), B=12.0, n_lines=9, panel=5.0,
                q_deck=0.0, staged=False)
    negs = [
        rejects(lambda: build_box_grillage_3d(**base, lane_ys=(-4.5,)), "lane_code"),
        rejects(lambda: build_box_grillage_3d(
            **base, lane_code="JTG_D60", lane_ys=(-4.0,)), "未落在纵梁节点线"),
        rejects(lambda: build_box_grillage_3d(
            **base, lane_code="JTG_D60", lane_ys=(-4.5, -4.5)), "重复"),
        rejects(lambda: build_box_grillage_3d(
            **base, lane_code="JTG_D60", lane_ys=(7.0,)), "超出桥面"),
        rejects(lambda: build_box_grillage_3d(
            **base, lane_code="JTG_D60", lane_ys=(-4.5, -1.5),
            lane_impacts=(1.25,)), "不一致"),
        rejects(lambda: build_box_grillage_3d(
            **base, lane_code="JTG_D60", lane_ys=(-4.5,),
            lane_impacts=(0.0,)), "正有限"),
        rejects(lambda: build_box_grillage_3d(**base, lane_code="CHINA"), "仅支持"),
    ]
    check("缺 CODE/梁间位置/重复/越界/数量不符/零冲击/未知 CODE 均拒绝",
          all(negs), f"{sum(negs)}/{len(negs)}")

    print("[3] 结果文本的节点链审计与篡改拒绝")
    sample = "\n".join([
        "live state influence",
        "schema=bridgestudio.live_state_influence",
        "schema_version=1",
        "basis=linear_elastic_final_stage_lane_model",
        "lane_count=1",
        "L0 npos=3 q=-10 p=-100 impact=1.2 reduction=1 lane_count=1 "
        "eccentricity=1 factor=1.2 weights=2.5,5,2.5 nodes=11,12,13",
        "T 0 E1 i N=0,0,0 My=-2,0,4 Vz=1,0,-1",
        "end",
    ])
    data = LSC.parse_live_state_text(sample)
    rows = LSC.lane_layout_rows(data)
    check("nodes 随完整状态车道元数据读回并进入审计表",
          data.lanes[0].nodes == (11, 12, 13)
          and rows[0].get("nodes") == [11, 12, 13])
    tampered = [
        sample.replace("nodes=11,12,13", "nodes=11,12"),
        sample.replace("nodes=11,12,13", "nodes=11,12,12"),
        sample.replace("factor=1.2", "factor=1.3"),
    ]
    bad_reject = 0
    for txt in tampered:
        try:
            LSC.parse_live_state_text(txt)
        except LSC.LiveStateError:
            bad_reject += 1
    check("节点链长度/重复节点/factor 不一致均拒绝", bad_reject == 3, f"{bad_reject}/3")


def _find_target(model) -> int:
    nodes = {n.id: n for n in model.nodes}
    for e in model.elements:
        a, b = nodes[e.n1], nodes[e.n2]
        if (abs(a.y + 4.5) < 1e-9 and abs(b.y + 4.5) < 1e-9
                and abs(a.x - 5.0) < 1e-9):
            return e.id
    raise RuntimeError("找不到 y=-4.5、x=5..10 的纵梁单元")


def kernel_checks() -> None:
    print("[4] FEM-Eigen 真跑：4 条显式车道 + 多车道联合状态 + 直接静力对拍")
    if not fem_eigen_3d.fem_eigen_3d_available():
        print("  SKIP 未找到 example_3d_grillage.exe（CI 源码检出环境不计为通过）")
        return

    model = explicit_model()
    target = _find_target(model)
    with tempfile.TemporaryDirectory(prefix="bs_grillage_ml_") as td:
        tmp = Path(td)
        res = fem_eigen_3d.solve_live_state_influences(model, tmp / "live", timeout=120)
        data = res["data"]
        check("真实内核产出 4 条完整状态车道且每条回显节点链",
              data.basis == "linear_elastic_final_stage_lane_model"
              and len(data.lanes) == 4
              and all(data.lanes[i].nodes == tuple(model.lanes[i].nodes)
                      for i in range(4)))
        expected_targets = 4 * len(model.elements) * 2
        check("每条车道的每根梁单元两端均有 N/Vy/Vz/T/My/Mz 六分量影响线",
              len(data.targets) == expected_targets
              and all(t.has_full_forces for t in data.targets.values()),
              f"{len(data.targets)} = 4×{len(model.elements)}×2")

        max_abs: list[float] = []
        for li in range(4):
            states = LSC.generate_linear_response_states(
                data, target, "i", {"My": (0.0, 1.0, 0.0)})
            vals = [abs(s.components["My"]) for s in states
                    if s.state_id.startswith(f"L{li}:")]
            max_abs.append(max(vals))
        check("同一目标梁上横向效应随实际车道位置单调衰减（非横向系数复制）",
              max_abs[0] > max_abs[1] > max_abs[2] > max_abs[3] > 0.0,
              "/".join(f"{v / 1e3:.1f}" for v in max_abs) + " kN·m")

        group = 0.78
        joint = LSC.generate_multilane_response_states(
            data, target, "i", {"My": (0.0, 1.0, 0.0)},
            lane_ids=[0, 1, 2, 3], lane_group_factor=group)
        jmax = next(s for s in joint if s.state_id.endswith(":My:max"))
        jmin = next(s for s in joint if s.state_id.endswith(":My:min"))
        check("多车道联合状态 ID 含 4 车道且保留同组显式组系数",
              jmax.state_id == f"ML[0,1,2,3]:E{target}:i:My:max"
              and jmin.state_id == f"ML[0,1,2,3]:E{target}:i:My:min")

        et_by_id = {t.id: t for t in model.etypes}
        rc_by_id = {r.id: r for r in model.reals}
        elem = next(e for e in model.elements if e.id == target)
        section = rc_by_id[et_by_id[elem.etype].real]

        def static_compare(state, side: str, tag: str) -> bool:
            loads: dict[tuple[int, int], float] = {}
            for li in range(4):
                lane = data.lanes[li]
                row = data.targets[(li, target, "i")]
                phi = row.My
                if side == "max":
                    active = [i for i, v in enumerate(phi) if lane.q * v > 0.0]
                    pidx = max(range(len(phi)), key=lambda i: lane.p * phi[i])
                else:
                    active = [i for i, v in enumerate(phi) if lane.q * v < 0.0]
                    pidx = min(range(len(phi)), key=lambda i: lane.p * phi[i])
                scale = lane.factor * group
                for i in active:
                    key = (model.lanes[li].nodes[i], 3)
                    loads[key] = loads.get(key, 0.0) + scale * lane.q * lane.weights[i]
                key = (model.lanes[li].nodes[pidx], 3)
                loads[key] = loads.get(key, 0.0) + scale * lane.p
            static = model.model_copy(deep=True)
            static.lanes = []
            static.influences = []
            static.stages = [Stage3D(
                id=1, activate=[e.id for e in static.elements],
                loads=[NodalLoad3D(node=nid, dof=dof, value=val)
                       for (nid, dof), val in sorted(loads.items())])]
            solved = fem_eigen_3d.solve_3d(
                static, tmp / f"static_{tag}", dat_name=f"joint_{tag}.dat")
            got = solved["final_beam"][(target, "i")]
            return all(close(got[c], state.components[c])
                       for c in ("N", "My", "Vz"))

        check("联合 max 完整状态 = 同一组多车道荷载直接静力求解",
              static_compare(jmax, "max", "max"))
        check("联合 min 完整状态 = 同一组多车道荷载直接静力求解",
              static_compare(jmin, "min", "min"))

        out = tmp / "joint_audit.json"
        base_cli = [
            str(res["path"]), "--elem", str(target), "--end", "i",
            "--A", str(section.A), "--WT", str(section.WT),
            "--WB", str(section.WB), "--AW", str(section.AW),
            "--G-N=0", "--G-My=0", "--G-Vz=0",
            "--gamma-g-unfav=0", "--gamma-g-fav=0", "--gamma-q=1",
        ]
        rc = LSC._cli(base_cli + [
            "--joint-lanes", "all", "--lane-group-factor", str(group),
            "--basis", "显式多车道验证", "-o", str(out),
        ])
        saved = json.loads(out.read_text(encoding="utf-8")) if out.is_file() else {}
        layout = saved.get("lane_layout", [])
        check("多车道 CLI JSON 保留 4 条车道的真实节点链与组系数",
              rc == 0 and len(layout) == 4
              and all(layout[i].get("nodes") == list(model.lanes[i].nodes)
                      for i in range(4))
              and close(saved.get("lane_group_factor", 0.0), group)
              and saved.get("stress_scope")
              == "linear_edge_normal_and_signed_shear_multilane_joint")

        bad_out = tmp / "ambiguous_single.json"
        rc_bad = LSC._cli(base_cli + [
            "--basis", "不应执行", "-o", str(bad_out)])
        check("多车道文件未声明 joint lanes 时不冒充单车道成功",
              rc_bad != 0 and not bad_out.exists())


def main() -> int:
    print("3D 梁格显式多车道完整状态守卫")
    offline_checks()
    kernel_checks()
    bad = [name for name, ok, _ in CHECKS if not ok]
    print(f"\n汇总: {len(CHECKS) - len(bad)}/{len(CHECKS)} 通过"
          + (f"；失败: {bad}" if bad else ""))
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
