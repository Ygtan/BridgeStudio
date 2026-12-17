"""从车道完整状态影响线生成并发线性应力状态。

适用范围：3D 线性成桥构型（``linear_elastic_final_stage_lane_model``）与
2D 线性车道模型（``linear_elastic_2d_lane_model``）。内核文件给出每条车道、
每根梁端在同一组位置单位集中力下的 N/My/Vz 影响线；本模块按某个线性响应
泛函选择同一组均布/集中荷载位置，再同时计算 N、My、Vz。对线性上下缘正应力
和 signed Vz/AW，极值精确等于该车道模型的标量影响线包络；不把不同位置的
My/Vz 边际极值拼角点，也不声称覆盖多车道同时布载或非线性 von Mises 最值。
"""

from __future__ import annotations

import math
import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping, Sequence

from load_combination import (CombinationRule, CombinedEnvelope, EffectState,
                              COMBINATION_SCHEMA, COMBINATION_SCHEMA_VERSION,
                              combine_state_envelope)

LIVE_STATE_SCHEMA = "bridgestudio.live_state_influence"
LIVE_STATE_VERSION = 1
LIVE_STATE_BASES = (
    "linear_elastic_final_stage_lane_model",
    "linear_elastic_2d_lane_model",
)
SOURCE = (
    "FEM-Eigen example_3d_grillage.exe --live-state-influence / "
    "example_influence.exe --live-state-influence → <stem>_live_state.txt"
)


class LiveStateError(ValueError):
    pass


def _vec(text: str) -> tuple[float, ...]:
    if text == "":
        return ()
    try:
        out = tuple(float(x) for x in text.split(","))
    except ValueError as exc:
        raise LiveStateError(f"影响线向量含非数值：{text[:60]!r}") from exc
    if not out or not all(math.isfinite(v) for v in out):
        raise LiveStateError("影响线向量为空或含非有限值")
    return out


@dataclass(frozen=True)
class LaneInfluence:
    index: int
    q: float
    p: float
    impact: float
    reduction: float
    lane_count: int
    eccentricity: float
    factor: float
    weights: tuple[float, ...]

    @property
    def npos(self) -> int:
        return len(self.weights)


@dataclass(frozen=True)
class TargetInfluence:
    lane: int
    elem: int
    end: str
    N: tuple[float, ...]
    My: tuple[float, ...]
    Vz: tuple[float, ...]


@dataclass(frozen=True)
class LiveStateData:
    lanes: dict[int, LaneInfluence]
    targets: dict[tuple[int, int, str], TargetInfluence]
    basis: str = ""


def parse_live_state_text(text: str) -> LiveStateData:
    lines = [ln.strip() for ln in text.splitlines() if ln.strip()]
    if not lines or lines[0] != "live state influence":
        raise LiveStateError("不是 live state influence 文件")
    if lines[-1] != "end":
        raise LiveStateError("影响线文件缺少 end，可能被截断")
    schema = version = basis = None
    declared_lanes: int | None = None
    lanes: dict[int, LaneInfluence] = {}
    targets: dict[tuple[int, int, str], TargetInfluence] = {}
    for no, line in enumerate(lines[1:-1], 2):
        if line.startswith("schema="):
            schema = line.split("=", 1)[1]
        elif line.startswith("schema_version="):
            try: version = int(line.split("=", 1)[1])
            except ValueError as exc: raise LiveStateError(f"第 {no} 行版本非整数") from exc
        elif line.startswith("basis="):
            basis = line.split("=", 1)[1]
        elif line.startswith("lane_count="):
            try: declared_lanes = int(line.split("=", 1)[1])
            except ValueError as exc: raise LiveStateError(f"第 {no} 行 lane_count 非整数") from exc
        elif line.startswith("L"):
            tok = line.split()
            try: idx = int(tok[0][1:])
            except ValueError as exc: raise LiveStateError(f"第 {no} 行车道号非法") from exc
            kv = dict(x.split("=", 1) for x in tok[1:] if "=" in x)
            try:
                weights = _vec(kv["weights"])
                lane = LaneInfluence(
                    index=idx, q=float(kv["q"]), p=float(kv["p"]),
                    impact=float(kv["impact"]), reduction=float(kv["reduction"]),
                    lane_count=int(kv["lane_count"]), eccentricity=float(kv["eccentricity"]),
                    factor=float(kv["factor"]), weights=weights)
            except (KeyError, ValueError) as exc:
                raise LiveStateError(f"第 {no} 行车道定义不完整：{exc}") from exc
            vals = (lane.q, lane.p, lane.impact, lane.reduction, lane.eccentricity, lane.factor,
                    *lane.weights)
            if not all(math.isfinite(v) for v in vals) or lane.lane_count <= 0:
                raise LiveStateError(f"第 {no} 行车道参数非有限或车道数非法")
            if idx in lanes:
                raise LiveStateError(f"第 {no} 行车道 {idx} 重复")
            lanes[idx] = lane
        elif line.startswith("T "):
            tok = line.split()
            if len(tok) < 6 or not tok[2].startswith("E") or tok[3] not in ("i", "j"):
                raise LiveStateError(f"第 {no} 行 target 语法非法")
            try:
                lidx, elem = int(tok[1]), int(tok[2][1:])
            except ValueError as exc: raise LiveStateError(f"第 {no} 行 target 编号非法") from exc
            kv: dict[str, str] = {}
            for x in tok[4:]:
                if "=" not in x: raise LiveStateError(f"第 {no} 行字段非法：{x}")
                k, v = x.split("=", 1); kv[k] = v
            try:
                row = TargetInfluence(lidx, elem, tok[3], _vec(kv["N"]),
                                      _vec(kv["My"]), _vec(kv["Vz"]))
            except KeyError as exc: raise LiveStateError(f"第 {no} 行缺 {exc.args[0]}") from exc
            key = (lidx, elem, tok[3])
            if key in targets: raise LiveStateError(f"第 {no} 行 target {key} 重复")
            targets[key] = row
        else:
            raise LiveStateError(f"第 {no} 行无法识别：{line}")
    if schema != LIVE_STATE_SCHEMA or version != LIVE_STATE_VERSION:
        raise LiveStateError(f"不支持的模式/版本：{schema!r} v{version!r}")
    if basis not in LIVE_STATE_BASES:
        raise LiveStateError(f"不支持的影响线基准：{basis!r}")
    if declared_lanes is None or declared_lanes != len(lanes):
        raise LiveStateError(
            f"lane_count={declared_lanes!r} 与实际车道块数 {len(lanes)} 不一致")
    for (lidx, elem, end), row in targets.items():
        if lidx not in lanes:
            raise LiveStateError(f"target {(lidx, elem, end)} 引用了不存在车道")
        n = lanes[lidx].npos
        if not (len(row.N) == len(row.My) == len(row.Vz) == n):
            raise LiveStateError(f"target {(lidx, elem, end)} 向量长度与车道位置数不一致")
    return LiveStateData(lanes=lanes, targets=targets, basis=basis)


def parse_live_state_file(path: str | Path) -> LiveStateData:
    return parse_live_state_text(Path(path).read_text(encoding="utf-8"))


def generate_linear_response_states(
    data: LiveStateData, elem: int, end: str,
    functionals: Mapping[str, tuple[float, float, float]],
    *,
    include_impact: bool = True,
) -> list[EffectState]:
    """为每个线性泛函生成 ± 两种真实加载布置，并同时输出 N/My/Vz。

    functional 系数顺序为 (N, My, Vz)。均布荷载加载在该泛函影响线同号区，
    集中荷载放在泛函最不利位置；同一个 active/p 位置对 N/My/Vz 同时积分。

    ``include_impact=False`` 只用于需要“汽车不计冲击”的频遇/准永久组合：
    从车道总系数中除掉 ``lane.impact``，其余横向/车道系数保持不变。
    """
    out: list[EffectState] = []
    for (lidx, eid, pend), inp in sorted(data.targets.items()):
        if eid != elem or pend != end:
            continue
        lane = data.lanes[lidx]
        factor = lane.factor
        if not include_impact:
            if not math.isfinite(lane.impact) or lane.impact <= 0.0:
                raise LiveStateError(f"车道 {lidx} 的冲击系数必须为正有限数")
            factor = lane.factor / lane.impact
            if not math.isfinite(factor):
                raise LiveStateError(f"车道 {lidx} 去除冲击后的系数非有限")
        for name, coeffs in sorted(functionals.items()):
            if len(coeffs) != 3 or not all(math.isfinite(float(x)) for x in coeffs):
                raise LiveStateError(f"泛函 {name} 系数非法")
            a, b, c = map(float, coeffs)
            phi = [a * inp.N[i] + b * inp.My[i] + c * inp.Vz[i]
                   for i in range(lane.npos)]
            for side in ("max", "min"):
                if side == "max" and lane.q >= 0:
                    active = [i for i, v in enumerate(phi) if v > 0]
                elif side == "max":
                    active = [i for i, v in enumerate(phi) if v < 0]
                elif lane.q >= 0:
                    active = [i for i, v in enumerate(phi) if v < 0]
                else:
                    active = [i for i, v in enumerate(phi) if v > 0]
                if lane.p >= 0:
                    pidx = max(range(lane.npos), key=lambda i: phi[i]) if side == "max" \
                        else min(range(lane.npos), key=lambda i: phi[i])
                else:
                    pidx = min(range(lane.npos), key=lambda i: phi[i]) if side == "max" \
                        else max(range(lane.npos), key=lambda i: phi[i])
                def response(eta: Sequence[float]) -> float:
                    qsum = sum(lane.q * eta[i] * lane.weights[i] for i in active)
                    return factor * (qsum + lane.p * eta[pidx])
                raw = {"N": response(inp.N), "My": response(inp.My), "Vz": response(inp.Vz)}
                out.append(EffectState(
                    f"L{lidx}:E{elem}:{end}:{name}:{side}", raw))
    if not out:
        raise LiveStateError(f"没有单元 {elem}·{end} 的完整状态影响线")
    return out


def _section_values(section: Any) -> tuple[float, float, float, float]:
    A = float(getattr(section, "A"))
    WT = float(getattr(section, "WT", 0.0) or 0.0)
    WB = float(getattr(section, "WB", 0.0) or 0.0)
    AW = float(getattr(section, "AW", 0.0) or 0.0)
    if not (A > 0 and math.isfinite(A)):
        raise LiveStateError("截面面积 A 必须为正的有限数")
    if (WT < 0 or WB < 0 or AW < 0 or not all(math.isfinite(x) for x in (WT, WB, AW))):
        raise LiveStateError("WT/WB/AW 必须是非负有限数")
    return A, WT, WB, AW


def to_stress_state(raw: EffectState, section: Any) -> EffectState:
    """原始 N(N)/My(N·m)/Vz(N) 转成线性应力分量（Pa）。"""
    A, WT, WB, AW = _section_values(section)
    c = raw.components
    N, My, Vz = c["N"], c["My"], c["Vz"]
    out: dict[str, float] = {}
    if WT > 0 or WB > 0:
        wt = WT if WT > 0 else WB
        wb = WB if WB > 0 else WT
        out["sigma_top_pa"] = N / A - My / wt
        out["sigma_bot_pa"] = N / A + My / wb
    else:
        out["sigma_top_pa"] = out["sigma_bot_pa"] = N / A
    if AW > 0:
        out["signed_shear_pa"] = Vz / AW
    return EffectState(raw.state_id, out)


def concurrent_stress_envelope(
    data: LiveStateData, *, elem: int, end: str, section: Any,
    permanent_raw: EffectState, rule: CombinationRule,
    variable_key: str = "Q", max_states: int = 200_000,
) -> CombinedEnvelope:
    """完整状态组合的线性应力包络（单车道模型，永久作用状态须同截面）。"""
    A, WT, WB, AW = _section_values(section)
    if permanent_raw.components.keys() != {"N", "My", "Vz"}:
        raise LiveStateError("permanent_raw 必须恰含 N/My/Vz 完整向量")
    functionals: dict[str, tuple[float, float, float]] = {}
    if WT > 0 or WB > 0:
        wt = WT if WT > 0 else WB
        wb = WB if WB > 0 else WT
        functionals["sigma_top"] = (1.0 / A, -1.0 / wt, 0.0)
        functionals["sigma_bot"] = (1.0 / A, 1.0 / wb, 0.0)
    else:
        functionals["sigma_axial"] = (1.0 / A, 0.0, 0.0)
    if AW > 0:
        functionals["signed_shear"] = (0.0, 0.0, 1.0 / AW)
    raw_states = generate_linear_response_states(data, elem, end, functionals)
    variable_states = [to_stress_state(s, section) for s in raw_states]
    permanent_state = to_stress_state(permanent_raw, section)
    # 规则的可变作用名由调用者显式指定；这里不偷偷改写规则。
    if set(rule.variable_coefficients) != {variable_key}:
        raise LiveStateError(f"该并发应力调用要求规则只含可变作用 {variable_key}")
    return combine_state_envelope(
        {"G": [permanent_state]}, {variable_key: variable_states}, rule,
        max_states=max_states)


def _cli(argv: Sequence[str] | None = None) -> int:
    import argparse
    from artifact_lineage import atomic_write_text

    ap = argparse.ArgumentParser(description="由逐位置完整影响线计算并发线性应力包络")
    ap.add_argument("influence", help="<stem>_live_state.txt")
    ap.add_argument("--elem", type=int, required=True)
    ap.add_argument("--end", choices=["i", "j"], required=True)
    ap.add_argument("--A", type=float, required=True)
    ap.add_argument("--WT", type=float, default=0.0)
    ap.add_argument("--WB", type=float, default=0.0)
    ap.add_argument("--AW", type=float, default=0.0)
    ap.add_argument("--G-N", type=float, required=True)
    ap.add_argument("--G-My", type=float, required=True)
    ap.add_argument("--G-Vz", type=float, required=True)
    ap.add_argument("--gamma-g-unfav", type=float, default=1.2)
    ap.add_argument("--gamma-g-fav", type=float, default=1.0)
    ap.add_argument("--gamma-q", type=float, default=1.4)
    ap.add_argument("--basis", default="调用方显式给定系数（须按规范复核）")
    ap.add_argument("-o", "--output", required=True)
    args = ap.parse_args(argv)
    try:
        data = parse_live_state_file(args.influence)
        section = {"A": args.A, "WT": args.WT, "WB": args.WB, "AW": args.AW}
        class Sec: pass
        sec = Sec()
        for k, v in section.items(): setattr(sec, k, v)
        permanent = EffectState("G", {"N": args.G_N, "My": args.G_My, "Vz": args.G_Vz})
        rule = CombinationRule(
            "ULS_GQ", "永久+活载完整状态组合", args.gamma_g_unfav,
            args.gamma_g_fav, {"Q": args.gamma_q}, args.basis)
        env = concurrent_stress_envelope(
            data, elem=args.elem, end=args.end, section=sec,
            permanent_raw=permanent, rule=rule)
        out = env.to_dict()
        out["schema"] = COMBINATION_SCHEMA
        out["schema_version"] = COMBINATION_SCHEMA_VERSION
        out["stress_scope"] = "linear_edge_normal_and_signed_shear_single_lane"
        atomic_write_text(args.output, json.dumps(
            out, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
    except (OSError, UnicodeError, ValueError) as exc:
        print(f"失败：{type(exc).__name__}: {exc}")
        return 1
    print(f"OK：{len(env.components)} 个并发线性应力分量 -> {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(_cli())
