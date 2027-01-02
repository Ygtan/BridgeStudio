"""2D 仅结构自重单独状态（opt-in，真跑内核）。

JTG 3362-2018 §6.3.1 第 1 款 3) 对 **B 类** 预应力混凝土构件只有一条抗裂
要求：在 **结构自重作用下**，控制截面受拉边缘不得消压。该判据需要
「结构自重单独状态」的弯矩 ``M_G1``——不能拿成桥态合并内力（含预应力、
二期恒载、次内力、施工阶段包络）冒充。

本模块沿用 ``psc_secondary_2d`` 的独立重跑范式：

1. 克隆同一次模型，**只保留** 几何 / 单元 / 截面 / 材料（``DENS`` /
   ``ADDMASS``）/ 约束与重力开关 ``gravity``（``*GRAVITY``）；
2. 清空全部其它作用：``nodal_loads``、``elem_loads``、``self_weights``
   （``*SELF_WEIGHT`` 显式自重/二期恒载）、``element_temperatures``、
   ``temp_profiles``、``uniform_temperature``、``prestresses``（含 TENDON
   协同束与初应变）、``prestress_losses``、``settlement_actions``、索力
   优化 ``opt_2d`` 与索长闭合 ``length_2d``；
3. 用同一 ``example_mixed.exe`` 真跑「仅结构自重」工况，解析原梁单元
   ``(单元, 端) → M_G1``（N·m，符号与 ``solve_2d.final_beam`` 一致）。

口径（注册在案的边界，不猜不补零）
----------------------------------
* **只计自动重力自重**：``*GRAVITY`` + 材料 ``DENS``/``ADDMASS``。模型
  ``gravity == 0`` 时没有自动自重，返回 ``not_applicable``；``*SELF_WEIGHT``
  与自动自重相加，但其中混着二期恒载、且本模块不区分「结构自重 / 二期」，
  一律不计入结构自重单独状态（整体排除）。
* **预应力不计入结构自重状态**：预加力在 §6.1.6 以 ``σ_pc`` 单独计入判据，
  不重复进 ``M_G1``。
* **阶段模型不开展**：施工阶段里自重按激活单元逐阶段施加，一次落架自重
  不等于阶段累计自重；本模块只支持 2D 非阶段线性静力模型，阶段模型返回
  ``not_supported``，不用阶段包络或成桥态合并值代替。
* **不自造力学**：只解析内核已算出的梁端弯矩，不改主求解 ``.dat`` 与默认
  结果；不做重力方向重投影、不做内力重分配。
* 未与 Midas「自重单独工况」逐值对拍。
"""
from __future__ import annotations

import copy
import tempfile
from pathlib import Path
from typing import Any, Mapping

from fem_eigen_export import parse_result

SOURCE = "bridgestudio.self_weight_state_2d（example_mixed.exe 仅结构自重真跑）"
BASIS = ("JTG 3362-2018 §6.3.1 第 1 款 3)（B 类：结构自重作用下控制截面"
         "受拉边缘不得消压）的结构自重单独状态")

#: 清空的作用字段（名字与 BridgeSpec 对齐；存在才清）
_CLEAR_LIST_ATTRS = (
    "nodal_loads", "elem_loads", "self_weights",
    "element_temperatures", "temp_profiles",
    "prestresses", "settlement_actions",
    "moving_load_cases", "moving_load_groups",
)
_CLEAR_NONE_ATTRS = ("uniform_temperature", "opt_2d", "length_2d")

EXCLUDED_NOTE = (
    "结构自重单独状态口径：只计 *GRAVITY + 材料 DENS/ADDMASS 的自动自重；"
    "不含 *SELF_WEIGHT（显式自重/二期恒载）、预加力（另按 §6.1.6 的 σ_pc "
    "计入判据）、节点/单元荷载、温度作用、支座沉降与车辆活载；仅非阶段 "
    "一次落架模型。")


def _f(v: Any) -> float | None:
    try:
        x = float(v)
    except (TypeError, ValueError):
        return None
    return x if x == x and abs(x) != float("inf") else None


def _self_weight_only_spec(spec: Any) -> Any:
    """克隆模型：保留几何/截面/材料/约束与 ``gravity``，清空其它全部作用。"""
    clone = copy.deepcopy(spec)
    for attr in _CLEAR_LIST_ATTRS:
        if hasattr(clone, attr):
            setattr(clone, attr, [])
    if hasattr(clone, "prestress_losses"):
        clone.prestress_losses = {}
    for attr in _CLEAR_NONE_ATTRS:
        if hasattr(clone, attr):
            setattr(clone, attr, None)
    return clone


def evaluate(spec: Any, *, out_dir: str | Path | None = None,
             timeout: float = 60.0) -> dict[str, Any]:
    """真跑仅结构自重工况，返回逐梁端 ``M_G1``（N·m）。"""
    out: dict[str, Any] = {
        "source": SOURCE, "status": "not_applicable", "basis": BASIS,
        "reason": "", "rows": [], "gravity": None,
        "excluded": EXCLUDED_NOTE, "note": "",
    }
    g = _f(getattr(spec, "gravity", 0.0))
    out["gravity"] = g
    if getattr(spec, "stages", None):
        out["status"] = "not_supported"
        out["reason"] = ("阶段模型的自重按激活单元逐阶段施加，一次落架自重不等于"
                         "阶段累计自重；本模块只支持 2D 非阶段线性静力模型，"
                         "不用阶段包络或成桥态合并值代替结构自重单独状态。")
        return out
    if g is None or g == 0.0:
        out["status"] = "not_applicable"
        out["reason"] = ("模型 gravity=0，没有 *GRAVITY + 材料 DENS/ADDMASS "
                         "的自动自重（*SELF_WEIGHT 含二期恒载，不并入结构"
                         "自重单独状态），无法取得 M_G1。")
        return out
    from solve_2d import _find_exe, _run

    exe = _find_exe("example_mixed.exe")
    if exe is None:
        out["status"] = "error"
        out["reason"] = "未找到 example_mixed.exe，无法真跑仅结构自重工况。"
        return out

    clone = _self_weight_only_spec(spec)
    try:
        dat_text = clone.to_dat()
    except Exception as exc:  # noqa: BLE001  组装失败如实报错，不静默退化
        out["status"] = "error"
        out["reason"] = (f"仅结构自重工况 .dat 组装失败（{type(exc).__name__}: "
                         f"{exc}）")
        return out

    own_tmp = out_dir is None
    work = (Path(tempfile.mkdtemp(prefix="self_weight_"))
            if own_tmp else Path(out_dir))
    work.mkdir(parents=True, exist_ok=True)
    dat_path = work / "self_weight_only.dat"
    dat_path.write_text(dat_text, encoding="utf-8", newline="\n")
    try:
        stdout = _run(exe, dat_path.name, work, timeout)
    except Exception as exc:  # noqa: BLE001  内核超时/启动失败如实报错
        out["status"] = "error"
        out["reason"] = (f"仅结构自重工况内核调用失败（{type(exc).__name__}: "
                         f"{exc}）")
        return out
    result_path = dat_path.with_suffix(".result")
    if not result_path.is_file():
        out["status"] = "error"
        out["reason"] = ("仅结构自重工况内核未写出结果文件："
                         f"{(stdout or '')[-300:]}")
        return out
    try:
        parsed = parse_result(result_path)
    except Exception as exc:  # noqa: BLE001
        out["status"] = "error"
        out["reason"] = f"仅结构自重工况结果解析失败（{type(exc).__name__}: {exc}）"
        return out

    original_ids = {int(e.id) for e in (getattr(spec, "elements", None) or [])}
    rows: list[dict[str, Any]] = []
    for raw_id, v in sorted(parsed.get("elements", {}).items(),
                            key=lambda kv: int(kv[0])):
        eid = int(raw_id)
        if eid not in original_ids:
            continue
        m1, m2 = _f(v.get("M1")), _f(v.get("M2"))
        if m1 is None or m2 is None:
            continue
        rows.append({"elem": eid, "end": "i", "M_Nm": m1})
        rows.append({"elem": eid, "end": "j", "M_Nm": m2})
    if not rows:
        out["status"] = "error"
        out["reason"] = "仅结构自重工况没有可用的梁端弯矩（结果文件缺梁单元内力）。"
        return out
    if all(abs(r["M_Nm"]) == 0.0 for r in rows):
        out["status"] = "not_applicable"
        out["reason"] = ("仅结构自重工况梁端弯矩全为 0（材料未给 DENS/ADDMASS "
                         "质量），不能把 0 弯矩当作结构自重状态。")
        return out
    out["status"] = "ok"
    out["rows"] = rows
    out["note"] = (EXCLUDED_NOTE + " 清除外荷载后真跑 example_mixed.exe 得 M_G1"
                   "（N·m），不改主求解 .dat 与默认结果；未与 Midas 自重单独"
                   "工况逐值对拍。")
    return out


def status_text(state: Mapping[str, Any] | None) -> str:
    """给 diagnostics / 报告的一句话中文状态。"""
    s = dict(state or {})
    st = str(s.get("status") or "not_applicable")
    if st == "ok":
        return (f"仅结构自重单独状态（{len(s.get('rows') or [])} 个梁端，"
                f"gravity={s.get('gravity')}）：{EXCLUDED_NOTE}")
    return f"仅结构自重单独状态未产出（{st}）：{s.get('reason') or ''}"
