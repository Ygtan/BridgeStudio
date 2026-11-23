"""prestress_loss_profile_3d.py —— 3D σl2(x) 沿程分布表（2A，设计辅助）。

与 `prestress_loss_profile_2d.py` 共用同一份附录 G 展开与三项同批互核，
只把内核证据从 2D `[PRESTRESSLOSS2D]` 换成 3D 完整求解器
`example_3d_grillage.cpp` 的 `stage prestress loss` 段。

铁律
----
* 只解析 `LF/DSL2D/DSL2PEAK/BRANCH`，不重算 lf、Δσd、峰值；
* 束长 L 只从 ``ModelSpec3D.prestress_losses[loss_ref].l`` 取，
  按 ``(阶段号, 束号)`` 关联，绝不由 LF / BRANCH 反推；
* 沿程表不接进 σpe 与 Pe，求解口径仍是
  `σpe = σcon - σl1 - σl2 - σl4`、张拉端 x=0 代表值；
* 缺字段 / BRANCH=0 / 缺 L / 三项互核失败一律给显式中文状态，
  不补零、不摆空表。
"""

from __future__ import annotations

from typing import Any

import prestress_loss_profile_2d as _p2

SOURCE = ("FEM-Eigen 3D stage prestress loss 段中间量 + "
          "ModelSpec3D *PRESTRESS_LOSS 的 L → JTG 3362-2018 附录 G 两支展开")
STATUS_TEXT = dict(_p2.STATUS_TEXT)
STATUS_TEXT["profile_no_section"] = (
    "3D 结果没有 stage prestress loss 段，无法展开 σl2(x) 沿程分布，不出表。")
STATUS_TEXT["profile_no_l2anti"] = (
    "本束未启用 L2ANTI 或摩擦退化为 BRANCH=0，3D 内核没有反摩擦中间量；"
    "直线筋全跨均匀，无沿程形状可展开，不出表、不套零。")


def status_text(d: dict[str, Any] | None) -> str:
    d = d or {}
    st = str(d.get("status") or "profile_not_requested")
    text = STATUS_TEXT.get(st, "σl2(x) 沿程分布状态未知，不给表、不补零。")
    if st == "profile_ok":
        return text.format(n=len(d.get("profiles") or []))
    reason = d.get("reason")
    return text + (" 内核/模型信息：" + str(reason)[-200:] if reason else "")


def _model_lengths(model: Any) -> dict[tuple[int, int], float]:
    """按 (阶段号, 束序号) 取模型显式录入的束长 L。

    3D 同一束号可在不同阶段引用不同损失表，因此不能用单键 ``pid``；
    这里只取 ``loss_ref>0`` 的束，丢失的束由调用方给显式中文拒绝状态。
    """
    out: dict[tuple[int, int], float] = {}
    if model is None:
        return out
    tables = getattr(model, "prestress_losses", {}) or {}
    for st in getattr(model, "stages", []) or []:
        sid = int(getattr(st, "id", 0))
        for idx, ps in enumerate(getattr(st, "prestress", []) or [], 1):
            lref = int(getattr(ps, "loss_ref", 0) or 0)
            if lref <= 0 or lref not in tables:
                continue
            L = float(getattr(tables[lref], "l", 0.0) or 0.0)
            if L > 0.0:
                out[(sid, idx)] = L
    return out


def parse_stage_profile(res: Any, model: Any = None, *,
                        lengths: dict[tuple[int, int], float] | None = None,
                        n_samples: int = 21) -> dict[str, Any]:
    """从已解析的 3D 结果展开每阶段每束的 σl2(x)。

    `res.stage_prestress_loss` 的键与 `fem_eigen_3d.py` 一致：
    ``(阶段号, 束号)``。默认从 `model` 取 L；测试可显式传 `lengths`。
    """
    raw = dict(getattr(res, "stage_prestress_loss", {}) or {})
    if not raw:
        return _p2._fail("profile_no_section", source=SOURCE)
    if lengths is None:
        lengths = _model_lengths(model)
    if not lengths:
        return _p2._fail("profile_no_length", "模型没有可用的 LOSSREF 束长 L", SOURCE)

    rows: list[dict[str, Any]] = []
    for (sid, pid), v in sorted(raw.items()):
        kv = dict(v or {})
        if not all(f in kv for f in _p2.L2_FIELDS):
            return _p2._fail(
                "profile_no_l2anti",
                f"STAGE{sid} P{pid} 缺 L2ANTI 中间量", SOURCE)
        try:
            if float(kv["BRANCH"]) == 0.0:
                return _p2._fail("profile_no_l2anti",
                                 f"STAGE{sid} P{pid} BRANCH=0", SOURCE)
            vals = {f: float(kv[f]) for f in _p2.L2_FIELDS}
            vals["SL2"] = float(kv["SL2"])
        except (ValueError, TypeError, KeyError):
            return _p2._fail("profile_bad_row",
                             f"STAGE{sid} P{pid} 中间量非数值", SOURCE)
        vals.update({"id": int(pid), "stage": int(sid),
                     "key": (int(sid), int(pid))})
        rows.append(vals)
    return _p2._expand_rows(rows, lengths, n_samples, SOURCE)


def profile_table_3d(d: dict[str, Any] | None) -> dict[str, Any] | None:
    """3D 沿程表字典；比 2D 多一列「阶段」，其余采样值逐位同源。"""
    if not d or d.get("status") != "profile_ok" or not d.get("profiles"):
        return None
    rows: list[list[str]] = []
    for p in d["profiles"]:
        shape = "三角形(lf≤l)" if p["branch"] == 1 else "等腰梯形(lf>l)"
        for x, sig in p["samples"]:
            rows.append([
                str(p.get("stage", "—")), str(p["id"]), shape,
                f'{p["lf"]:.3f}', f'{p["length"]:.3f}',
                f"{x:.4f}", f"{sig / 1e6:.3f}",
            ])
    return {
        "title": "σl2(x) 沿程分布（JTG 3362-2018 附录 G，设计辅助）",
        "headers": ["阶段", "束号", "分支", "lf (m)", "L (m)",
                    "x (m)", "σl2 (MPa)"],
        "rows": rows,
        "note": _p2.NOTE + " 来源：" + SOURCE + "。",
    }
