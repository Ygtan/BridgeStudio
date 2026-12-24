"""从车道完整状态影响线生成并发线性应力状态。

适用范围：3D 线性成桥构型（``linear_elastic_final_stage_lane_model``）与
2D 线性车道模型（``linear_elastic_2d_lane_model``）。内核文件给出每条车道、
每根梁端在同一组位置单位集中力下的内力影响线：2D/旧文件为 N/My/Vz，3D
六分量文件为 N/Vy/Vz/T/My/Mz；3D 显式多车道还回显每条车道真实纵列节点链
``nodes``，供核对横向位置未被横向分布系数替代。本模块按某个线性响应泛函
选择同一组均布/集中荷载位置，再同时计算全部可用分量。3 元泛函 (N, My, Vz)
保持既有三力口径；6 元泛函按 (N, Vy, Vz, T, My, Mz) 同时输出六分量。对线性
上下缘正应力和 signed Vz/AW，极值精确等于该车道模型的标量影响线包络；显式
多车道联合按 lane_ids 在同一状态求和并乘调用方组系数，不把不同位置的
边际极值拼角点，也不声称覆盖实际车轮轮位或非线性 von Mises 最值。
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


FORCE_KEYS_3 = ("N", "My", "Vz")
FORCE_KEYS_6 = ("N", "Vy", "Vz", "T", "My", "Mz")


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
    # 3D 新格式随 L# 记录输出真实纵列节点链；旧文件/2D 文件可缺省为空。
    nodes: tuple[int, ...] = ()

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
    # 3D 六分量新格式可选；2D/旧 3D 文件缺省为空元组，保持三力兼容。
    Vy: tuple[float, ...] = ()
    T: tuple[float, ...] = ()
    Mz: tuple[float, ...] = ()

    @property
    def has_full_forces(self) -> bool:
        return bool(self.Vy) and bool(self.T) and bool(self.Mz)

    def vector(self, name: str) -> tuple[float, ...]:
        if name == "N":
            return self.N
        if name == "Vy":
            return self.Vy
        if name == "Vz":
            return self.Vz
        if name == "T":
            return self.T
        if name == "My":
            return self.My
        if name == "Mz":
            return self.Mz
        raise LiveStateError(f"未知内力分量：{name!r}")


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
                raw_nodes = kv.get("nodes", "")
                nodes = (tuple(int(x) for x in raw_nodes.split(","))
                         if raw_nodes else ())
                lane = LaneInfluence(
                    index=idx, q=float(kv["q"]), p=float(kv["p"]),
                    impact=float(kv["impact"]), reduction=float(kv["reduction"]),
                    lane_count=int(kv["lane_count"]), eccentricity=float(kv["eccentricity"]),
                    factor=float(kv["factor"]), weights=weights, nodes=nodes)
            except (KeyError, ValueError) as exc:
                raise LiveStateError(f"第 {no} 行车道定义不完整：{exc}") from exc
            vals = (lane.q, lane.p, lane.impact, lane.reduction, lane.eccentricity, lane.factor,
                    *lane.weights)
            if not all(math.isfinite(v) for v in vals) or lane.lane_count <= 0:
                raise LiveStateError(f"第 {no} 行车道参数非有限或车道数非法")
            if lane.impact <= 0.0 or lane.reduction <= 0.0 or lane.eccentricity <= 0.0:
                raise LiveStateError(f"第 {no} 行车道 IMPACT/REDUCTION/ECCENTRICITY 必须为正")
            expected_factor = (lane.impact * lane.reduction * lane.lane_count
                               * lane.eccentricity)
            if not math.isclose(lane.factor, expected_factor,
                                rel_tol=1e-8, abs_tol=1e-15):
                raise LiveStateError(
                    f"第 {no} 行 factor={lane.factor:g} 与 impact·reduction·"
                    f"lane_count·eccentricity={expected_factor:g} 不一致")
            if lane.nodes:
                if len(lane.nodes) != len(lane.weights):
                    raise LiveStateError(
                        f"第 {no} 行 nodes 数量 {len(lane.nodes)} 与位置数 "
                        f"{len(lane.weights)} 不一致")
                if len(set(lane.nodes)) != len(lane.nodes):
                    raise LiveStateError(f"第 {no} 行 nodes 含重复节点")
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
            extra_force_keys = ("Vy", "T", "Mz")
            present_extra = [k for k in extra_force_keys if k in kv]
            if present_extra and len(present_extra) != len(extra_force_keys):
                raise LiveStateError(
                    f"第 {no} 行六分量影响线需同时给 Vy/T/Mz，当前仅 {present_extra}")
            try:
                row = TargetInfluence(lidx, elem, tok[3], _vec(kv["N"]),
                                      _vec(kv["My"]), _vec(kv["Vz"]),
                                      *(_vec(kv[k]) for k in extra_force_keys
                                        if k in kv))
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
        if row.has_full_forces and not (
                len(row.Vy) == len(row.T) == len(row.Mz) == n):
            raise LiveStateError(
                f"target {(lidx, elem, end)} 六分量向量长度与车道位置数不一致")
    return LiveStateData(lanes=lanes, targets=targets, basis=basis)


def parse_live_state_file(path: str | Path) -> LiveStateData:
    return parse_live_state_text(Path(path).read_text(encoding="utf-8"))


def lane_layout_rows(data: LiveStateData,
                     lane_ids: Sequence[int] | None = None) -> list[dict[str, Any]]:
    """输出用于审计的车道定义；有节点链时保留真实纵列节点编号。"""
    ids = sorted(data.lanes) if lane_ids is None else [int(x) for x in lane_ids]
    rows: list[dict[str, Any]] = []
    for lidx in ids:
        lane = data.lanes[lidx]
        row: dict[str, Any] = {
            "lane": lidx, "npos": lane.npos,
            "q": lane.q, "p": lane.p,
            "impact": lane.impact, "reduction": lane.reduction,
            "lane_count": lane.lane_count,
            "eccentricity": lane.eccentricity, "factor": lane.factor,
        }
        if lane.nodes:
            row["nodes"] = list(lane.nodes)
        rows.append(row)
    return rows


def _effective_lane_factor(lane: LaneInfluence, lidx: int,
                           include_impact: bool) -> float:
    factor = lane.factor
    if not include_impact:
        if not math.isfinite(lane.impact) or lane.impact <= 0.0:
            raise LiveStateError(f"车道 {lidx} 的冲击系数必须为正有限数")
        factor = lane.factor / lane.impact
        if not math.isfinite(factor):
            raise LiveStateError(f"车道 {lidx} 去除冲击后的系数非有限")
    return factor


def _select_lane_positions(phi: Sequence[float], lane: LaneInfluence,
                           side: str) -> tuple[list[int], int]:
    npos = lane.npos
    if npos <= 0 or len(phi) != npos:
        raise LiveStateError("泛函影响线长度与车道位置数不一致")
    if side == "max":
        active = ([i for i, v in enumerate(phi) if v > 0] if lane.q >= 0
                  else [i for i, v in enumerate(phi) if v < 0])
    else:
        active = ([i for i, v in enumerate(phi) if v < 0] if lane.q >= 0
                  else [i for i, v in enumerate(phi) if v > 0])
    if lane.p >= 0:
        pidx = (max(range(npos), key=lambda i: phi[i]) if side == "max"
                else min(range(npos), key=lambda i: phi[i]))
    else:
        pidx = (min(range(npos), key=lambda i: phi[i]) if side == "max"
                else max(range(npos), key=lambda i: phi[i]))
    return active, pidx


def _functional_spec(coeffs: Any, name: str
                     ) -> tuple[tuple[float, ...], tuple[str, ...]]:
    if isinstance(coeffs, (str, bytes)) or not isinstance(coeffs, Sequence):
        raise LiveStateError(f"泛函 {name} 系数非法")
    try:
        vals = tuple(float(x) for x in coeffs)
    except (TypeError, ValueError) as exc:
        raise LiveStateError(f"泛函 {name} 系数非法") from exc
    if not vals or not all(math.isfinite(v) for v in vals):
        raise LiveStateError(f"泛函 {name} 系数非法")
    if len(vals) == 3:
        # 兼容旧 (N, My, Vz) 顺序，输出仍保持三力口径。
        return vals, FORCE_KEYS_3
    if len(vals) == 6:
        return vals, FORCE_KEYS_6
    raise LiveStateError(
        f"泛函 {name} 系数长度只能为 3 (N,My,Vz) 或 6 (N,Vy,Vz,T,My,Mz)")


def _functional_plan(
    functionals: Mapping[str, Sequence[float]],
) -> tuple[list[tuple[str, tuple[float, ...]]], tuple[str, ...]]:
    if not isinstance(functionals, Mapping) or not functionals:
        raise LiveStateError("functionals 必须是非空对象")
    plan: list[tuple[str, tuple[float, ...]]] = []
    force_keys: tuple[str, ...] | None = None
    for name, coeffs in sorted(functionals.items()):
        vals, keys = _functional_spec(coeffs, name)
        if force_keys is None:
            force_keys = keys
        elif keys != force_keys:
            raise LiveStateError("同一调用中泛函系数长度必须一致（3 元或 6 元）")
        plan.append((name, vals))
    assert force_keys is not None
    return plan, force_keys


def _target_vectors(inp: TargetInfluence, lane: LaneInfluence,
                    force_keys: Sequence[str], label: str
                    ) -> dict[str, tuple[float, ...]]:
    vecs: dict[str, tuple[float, ...]] = {}
    for key in force_keys:
        vec = inp.vector(key)
        if not vec:
            raise LiveStateError(
                f"{label} 缺少 {key} 分量影响线；请用支持六分量的 FEM-Eigen "
                "example_3d_grillage.exe 重新生成")
        if len(vec) != lane.npos:
            raise LiveStateError(
                f"{label} 的 {key} 向量长度 {len(vec)} 与车道位置数 "
                f"{lane.npos} 不一致")
        vecs[key] = vec
    return vecs


def _functional_values(vecs: Mapping[str, Sequence[float]],
                       force_keys: Sequence[str], coeffs: Sequence[float],
                       npos: int) -> list[float]:
    return [sum(coeffs[j] * vecs[force_keys[j]][i]
                for j in range(len(force_keys))) for i in range(npos)]


def _lane_raw_components(inp: TargetInfluence, lane: LaneInfluence,
                         factor: float, active: Sequence[int],
                         pidx: int, force_keys: Sequence[str] = FORCE_KEYS_3
                         ) -> dict[str, float]:
    vecs = _target_vectors(inp, lane, force_keys, f"E{inp.elem}.{inp.end}")

    def response(eta: Sequence[float]) -> float:
        qsum = sum(lane.q * eta[i] * lane.weights[i] for i in active)
        return factor * (qsum + lane.p * eta[pidx])
    return {key: response(vecs[key]) for key in force_keys}


def generate_linear_response_states(
    data: LiveStateData, elem: int, end: str,
    functionals: Mapping[str, Sequence[float]],
    *,
    include_impact: bool = True,
) -> list[EffectState]:
    """为每条车道、每个线性泛函生成 ± 两种真实加载布置，并同时输出完整向量。

    泛函支持两种系数顺序：3 元 ``(N, My, Vz)`` 输出兼容 N/My/Vz 三力；
    6 元 ``(N, Vy, Vz, T, My, Mz)`` 输出六分量内力。均布荷载加载在该泛函
    影响线同号区，集中荷载放在泛函最不利位置；同一个 active/p 位置对全部
    分量同时积分。

    ``include_impact=False`` 只用于需要“汽车不计冲击”的频遇/准永久组合：
    从车道总系数中除掉 ``lane.impact``，其余横向/车道系数保持不变。
    """
    plan, force_keys = _functional_plan(functionals)
    out: list[EffectState] = []
    for (lidx, eid, pend), inp in sorted(data.targets.items()):
        if eid != elem or pend != end:
            continue
        lane = data.lanes[lidx]
        factor = _effective_lane_factor(lane, lidx, include_impact)
        vecs = _target_vectors(inp, lane, force_keys, f"E{elem}.{end}")
        for name, coeffs in plan:
            phi = _functional_values(vecs, force_keys, coeffs, lane.npos)
            for side in ("max", "min"):
                active, pidx = _select_lane_positions(phi, lane, side)
                raw = _lane_raw_components(
                    inp, lane, factor, active, pidx, force_keys)
                out.append(EffectState(
                    f"L{lidx}:E{elem}:{end}:{name}:{side}", raw))
    if not out:
        raise LiveStateError(f"没有单元 {elem}·{end} 的完整状态影响线")
    return out


def generate_multilane_response_states(
    data: LiveStateData, elem: int, end: str,
    functionals: Mapping[str, Sequence[float]],
    *,
    lane_ids: Sequence[int] | None = None,
    lane_group_factor: float = 1.0,
    include_impact: bool = True,
) -> list[EffectState]:
    """多车道同时布载的完整状态（线性影响线叠加）。

    对一个线性响应泛函，每条被选车道的均布荷载放在该车道自身影响线同号区，
    集中荷载放在该车道自身最不利位置；各车道在同一“联合状态”中同时加载，
    再把完整内力向量求和并乘 ``lane_group_factor``。因此泛函极值严格等于
    各车道独立泛函极值之和（各车道 P 位置可不同），不是单车道包络的外包。

    ``lane_group_factor`` 由调用方显式给（例如多车道横向折减/偏载的组合
    系数），本函数不猜规范横向系数；每条 ``LaneInfluence.factor`` 仍按输入
    文件使用，``include_impact=False`` 只去除每条车道的 ``impact``。
    """
    ids = (sorted(data.lanes) if lane_ids is None else [int(x) for x in lane_ids])
    if not ids:
        raise LiveStateError("多车道联合状态至少需要一条车道")
    if len(ids) != len(set(ids)):
        raise LiveStateError("多车道联合状态 lane_ids 重复")
    for lidx in ids:
        if lidx not in data.lanes:
            raise LiveStateError(f"多车道联合状态引用不存在车道 {lidx}")
    try:
        group = float(lane_group_factor)
    except (TypeError, ValueError) as exc:
        raise LiveStateError("lane_group_factor 必须为数值") from exc
    if not math.isfinite(group) or group <= 0.0:
        raise LiveStateError("lane_group_factor 必须为正有限数")

    plan, force_keys = _functional_plan(functionals)
    out: list[EffectState] = []
    tag = "ML[" + ",".join(str(i) for i in ids) + "]"
    for name, coeffs in plan:
        for side in ("max", "min"):
            total = {key: 0.0 for key in force_keys}
            for lidx in ids:
                inp = data.targets.get((lidx, elem, end))
                if inp is None:
                    raise LiveStateError(
                        f"车道 {lidx} 缺少单元 {elem}·{end} 的完整状态影响线")
                lane = data.lanes[lidx]
                vecs = _target_vectors(
                    inp, lane, force_keys, f"车道 {lidx}·E{elem}.{end}")
                phi = _functional_values(vecs, force_keys, coeffs, lane.npos)
                active, pidx = _select_lane_positions(phi, lane, side)
                factor = _effective_lane_factor(lane, lidx, include_impact)
                raw = _lane_raw_components(
                    inp, lane, factor, active, pidx, force_keys)
                for comp in total:
                    total[comp] += raw[comp]
            raw_total = {k: v * group for k, v in total.items()}
            out.append(EffectState(
                f"{tag}:E{elem}:{end}:{name}:{side}", raw_total))
    if not out:
        raise LiveStateError(f"没有单元 {elem}·{end} 的多车道完整状态影响线")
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
    include_impact: bool = True,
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
    raw_states = generate_linear_response_states(
        data, elem, end, functionals, include_impact=include_impact)
    variable_states = [to_stress_state(s, section) for s in raw_states]
    permanent_state = to_stress_state(permanent_raw, section)
    # 规则的可变作用名由调用者显式指定；这里不偷偷改写规则。
    if set(rule.variable_coefficients) != {variable_key}:
        raise LiveStateError(f"该并发应力调用要求规则只含可变作用 {variable_key}")
    return combine_state_envelope(
        {"G": [permanent_state]}, {variable_key: variable_states}, rule,
        max_states=max_states)


def multilane_stress_envelope(
    data: LiveStateData, *, elem: int, end: str, section: Any,
    permanent_raw: EffectState, rule: CombinationRule,
    lane_ids: Sequence[int] | None = None,
    lane_group_factor: float = 1.0,
    variable_key: str = "Q", max_states: int = 200_000,
    include_impact: bool = True,
) -> CombinedEnvelope:
    """多车道同时布载的并发线性应力包络（永久作用状态须同截面）。

    与 ``concurrent_stress_envelope`` 的区别：活载 variable states 来自
    ``generate_multilane_response_states``（每条车道可同时在自己最不利纵向
    位置放置 P；不是单车道包络的外包）。横向折减/偏载由调用方通过
    ``lane_group_factor`` 或各车道 ``factor`` 显式给出。
    """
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
    raw_states = generate_multilane_response_states(
        data, elem, end, functionals, lane_ids=lane_ids,
        lane_group_factor=lane_group_factor, include_impact=include_impact)
    variable_states = [to_stress_state(s, section) for s in raw_states]
    permanent_state = to_stress_state(permanent_raw, section)
    if set(rule.variable_coefficients) != {variable_key}:
        raise LiveStateError(f"该多车道并发应力调用要求规则只含可变作用 {variable_key}")
    return combine_state_envelope(
        {"G": [permanent_state]}, {variable_key: variable_states}, rule,
        max_states=max_states)


# ---------------------------------------------------------------- 默认设计组合（G + 汽车并发状态）


DEFAULT_CONCURRENT_SOURCE = "live_state_concurrent.default_concurrent_combinations"

#: 默认设计组合的响应泛函：N / My / Vz 各取最不利加载位置，生成 6 个
#: 真实加载布置；每个布置同时给出完整的 N、My、Vz 三力向量。
DEFAULT_FUNCTIONALS: dict[str, tuple[float, float, float]] = {
    "N": (1.0, 0.0, 0.0),
    "My": (0.0, 1.0, 0.0),
    "Vz": (0.0, 0.0, 1.0),
}

#: JTG D60-2015 默认组合规则。永久作用同时枚举「不利 1.2 / 有利 1.0」，
#: 由 combine_state_envelope 在各分量并发状态上取包络，不预设某分量恒有利
#: 或恒不利；基本组合汽车含冲击，频遇/准永久组合按 ψ1/ψ2 且不计冲击。
DEFAULT_RULES: tuple[CombinationRule, ...] = (
    CombinationRule(
        key="ultimate", name="基本组合（并发状态）",
        permanent_unfavorable=1.2, permanent_favorable=1.0,
        variable_coefficients={"Q": 1.4},
        basis="JTG D60-2015 表 4.1.5-1（γ_G=1.2/1.0）、表 4.1.5-2（γ_Q1=1.4）",
        use="正截面、斜截面承载力验算（并发设计值）"),
    CombinationRule(
        key="frequent", name="频遇组合（并发状态）",
        permanent_unfavorable=1.0, permanent_favorable=1.0,
        variable_coefficients={"Q": 0.7},
        basis="JTG D60-2015 表 4.1.7（ψ1=0.7，汽车不计冲击）",
        use="裂缝宽度、短期挠度（并发设计值）"),
    CombinationRule(
        key="quasi", name="准永久组合（并发状态）",
        permanent_unfavorable=1.0, permanent_favorable=1.0,
        variable_coefficients={"Q": 0.4},
        basis="JTG D60-2015 表 4.1.7（ψ2=0.4，汽车不计冲击）",
        use="长期变形、持续荷载应力（并发设计值）"),
)


def default_concurrent_combinations(
    data: LiveStateData,
    final_beam: Mapping[tuple[int, str], Mapping[str, float]],
    *,
    rules: Sequence[CombinationRule] = DEFAULT_RULES,
    max_states: int = 200_000,
) -> dict[str, Any]:
    """默认链的 G（成桥态单值）+ 汽车（完整并发状态）设计组合。

    只消费 ``data`` 给出的同一加载位置完整 N/My/Vz 影响线与 ``final_beam``
    成桥态恒载内力，不重算 K·ΔU=R、不改 .dat、不污染 ``Solve2DResult`` 的
    兼容包络表与 diagnostics。每个 (单元, 端) 的三条组合各自枚举永久不利/
    有利模式与 6 个真实车辆加载布置，分量的 min/max 均来自同一完整状态向量。

    返回可 JSON 序列化的 dict；截面键为 ``"<单元>.<端>"``。
    """
    if not rules:
        raise LiveStateError("至少需要一个默认并发组合规则")
    target_sections = {(int(eid), str(end)) for _lid, eid, end in data.targets}
    sections = sorted(set(final_beam) & target_sections)
    if not sections:
        return {
            "status": "no_common_sections", "source": DEFAULT_CONCURRENT_SOURCE,
            "basis": data.basis, "rules": [], "sections": {},
            "section_count": 0, "state_count": 0,
            "note": "成桥态内力与完整状态影响线没有共同的梁端截面。",
        }
    rule_meta = [{
        "key": r.key, "name": r.name,
        "permanent_unfavorable": r.permanent_unfavorable,
        "permanent_favorable": r.permanent_favorable,
        "variable_coefficients": dict(r.variable_coefficients),
        "basis": r.basis, "use": r.use,
    } for r in rules]
    out_sections: dict[str, dict[str, Any]] = {}
    state_count = 0
    for eid, end in sections:
        g = final_beam[(eid, end)]
        perm = EffectState("G:dead", {
            key: float(g[key]) for key in FORCE_KEYS_3})
        sec_out: dict[str, Any] = {}
        for rule in rules:
            if set(rule.variable_coefficients) != {"Q"}:
                raise LiveStateError(
                    f"默认并发组合规则 {rule.key} 的可变作用必须且只能是 Q")
            raw = generate_linear_response_states(
                data, eid, end, DEFAULT_FUNCTIONALS,
                include_impact=(rule.key == "ultimate"))
            env = combine_state_envelope(
                {"G": [perm]}, {"Q": raw}, rule, max_states=max_states)
            state_count += env.evaluated_states
            sec_out[rule.key] = {
                "min": {k: float(v) for k, v in env.min_values.items()},
                "max": {k: float(v) for k, v in env.max_values.items()},
                "permanent_mode_min": dict(env.permanent_mode_min),
                "permanent_mode_max": dict(env.permanent_mode_max),
                "permanent_factor_min": dict(env.permanent_factor_min),
                "permanent_factor_max": dict(env.permanent_factor_max),
                "min_states": dict(env.min_states),
                "max_states": dict(env.max_states),
                "variable_state_count": len(raw),
                "evaluated_states": env.evaluated_states,
            }
        out_sections[f"{eid}.{end}"] = sec_out
    return {
        "status": "ok", "source": DEFAULT_CONCURRENT_SOURCE,
        "basis": data.basis,
        "note": (
            "默认设计组合采用同一加载位置的完整 N/My/Vz 并发状态（永久作用 G "
            "取成桥态单值，汽车 Q 由完整状态影响线逐位置布载）；基本组合 γ_G "
            "同时枚举 1.2（不利）与 1.0（有利），不预设分量符号。频遇/准永久"
            "组合汽车不计冲击。旧分量包络表仅作保守上界对照。"
            "温度、沉降、风、疲劳、抗震未计入默认并发组合。"),
        "rules": rule_meta, "sections": out_sections,
        "section_count": len(sections), "state_count": state_count,
    }


def concurrent_combo_tables(result: Mapping[str, Any]) -> dict[str, dict[str, Any]]:
    """把默认并发组合整理成界面/报告可直接渲染的表（每规则一表 + 汇总表）。"""
    if result.get("status") != "ok" or not result.get("sections"):
        return {}
    sections: Mapping[str, Any] = result["sections"]
    rules: list[dict[str, Any]] = list(result.get("rules") or [])
    tables: dict[str, dict[str, Any]] = {}
    for rule in rules:
        key = str(rule["key"])
        rows: list[list[Any]] = []
        for sec_key in sorted(sections):
            cell = sections[sec_key].get(key)
            if cell is None:
                continue
            eid, end = sec_key.rsplit(".", 1)
            mn, mx = cell["min"], cell["max"]
            rows.append([
                int(eid), end,
                round(mn["N"] / 1e3, 1), round(mx["N"] / 1e3, 1),
                round(mn["My"] / 1e3, 1), round(mx["My"] / 1e3, 1),
                round(mn["Vz"] / 1e3, 1), round(mx["Vz"] / 1e3, 1),
                cell["permanent_mode_max"].get("N", "—"),
            ])
        if not rows:
            continue
        tables[key] = {
            "title": f"{rule['name']}：梁端并发设计内力",
            "note": (
                "N、My、Vz 单位分别为 kN、kN·m、kN；每分量极值取自同一"
                "加载位置的完整状态向量，γ_G 不利 1.2 / 有利 1.0 同时枚举。"
                "最后一列为控制 N 上界的永久作用模式。"
                + str(result.get("note") or "")),
            "headers": ["单元", "端", "NMin (kN)", "NMax (kN)",
                        "MyMin (kN·m)", "MyMax (kN·m)",
                        "VzMin (kN)", "VzMax (kN)", "γ_G 模式"],
            "rows": rows,
        }
    return tables


def concurrent_section_states(
    data: LiveStateData,
    permanent_state: EffectState,
    elem: int,
    end: str,
    rule: CombinationRule,
    *,
    include_impact: bool | None = None,
) -> list[EffectState]:
    """逐完整状态组合（永久不利/有利 × 每个车辆布置），不拼分量角点。

    供截面应力 / 承载力验算直接逐状态调用；每个返回状态的 N/My/Vz 均来自
    同一加载位置并已乘 ``rule`` 的组合系数。``include_impact`` 缺省按
    ``rule.key == "ultimate"`` 推断（基本组合含冲击，其余不含）。
    """
    if set(rule.variable_coefficients) != {"Q"}:
        raise LiveStateError("默认并发验算要求规则只含可变作用 Q")
    if set(permanent_state.components) != set(FORCE_KEYS_3):
        raise LiveStateError("permanent_state 必须恰含 N/My/Vz 完整向量")
    impact = (rule.key == "ultimate") if include_impact is None else bool(include_impact)
    raw = generate_linear_response_states(
        data, elem, end, DEFAULT_FUNCTIONALS, include_impact=impact)
    out: list[EffectState] = []
    q_coef = float(rule.variable_coefficients["Q"])
    for mode_name, scalar in (("unfavorable", rule.permanent_unfavorable),
                              ("favorable", rule.permanent_favorable)):
        p_coef = float(rule.permanent_coefficients.get("G", {}).get(
            mode_name, scalar))
        for st in raw:
            comps = {
                c: p_coef * permanent_state.components[c]
                + q_coef * st.components[c]
                for c in FORCE_KEYS_3
            }
            out.append(EffectState(
                f"G:{mode_name}({p_coef:g})+{st.state_id}", comps))
    return out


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
    ap.add_argument("--joint-lanes", default=None,
                    help="多车道联合：逗号分隔车道号或 all；不填=既有单车道候选")
    ap.add_argument("--lane-group-factor", type=float, default=1.0,
                    help="多车道联合总系数（横向折减/偏载，调用方显式给）")
    ap.add_argument("--exclude-impact", action="store_true",
                    help="去除各车道 impact（频遇/准永久不计冲击）")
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
        if args.joint_lanes is None:
            if len(data.lanes) != 1:
                raise ValueError(
                    f"影响线含 {len(data.lanes)} 条车道；单车道模式请用 "
                    "--joint-lanes 指定单条车道，联合加载请用 --joint-lanes 0,1 "
                    "或 all，程序不把多车道候选包络冒充单车道")
            if abs(args.lane_group_factor - 1.0) > 1e-15:
                raise ValueError("--lane-group-factor 需要与 --joint-lanes 同用")
            env = concurrent_stress_envelope(
                data, elem=args.elem, end=args.end, section=sec,
                permanent_raw=permanent, rule=rule,
                include_impact=not args.exclude_impact)
            scope = "linear_edge_normal_and_signed_shear_single_lane"
            layout_ids = sorted(data.lanes)
        else:
            joint_txt = str(args.joint_lanes).strip()
            if joint_txt.lower() == "all":
                joint_ids = None
            else:
                joint_ids = [int(x.strip()) for x in joint_txt.split(",") if x.strip()]
                if not joint_ids:
                    raise ValueError("--joint-lanes 不能为空")
            env = multilane_stress_envelope(
                data, elem=args.elem, end=args.end, section=sec,
                permanent_raw=permanent, rule=rule, lane_ids=joint_ids,
                lane_group_factor=args.lane_group_factor,
                include_impact=not args.exclude_impact)
            scope = "linear_edge_normal_and_signed_shear_multilane_joint"
            layout_ids = joint_ids if joint_ids is not None else sorted(data.lanes)
        out = env.to_dict()
        out["schema"] = COMBINATION_SCHEMA
        out["schema_version"] = COMBINATION_SCHEMA_VERSION
        out["stress_scope"] = scope
        out["lane_layout"] = lane_layout_rows(data, layout_ids)
        if args.joint_lanes is not None:
            out["joint_lanes"] = (joint_ids if joint_ids is not None else "all")
            out["lane_group_factor"] = float(args.lane_group_factor)
            out["include_impact"] = not args.exclude_impact
        atomic_write_text(args.output, json.dumps(
            out, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
    except (OSError, UnicodeError, ValueError) as exc:
        print(f"失败：{type(exc).__name__}: {exc}")
        return 1
    print(f"OK：{len(env.components)} 个并发线性应力分量 -> {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(_cli())
