"""psc_equiv_2d.py —— 2D 非阶段 EQUIV 预应力束 PSC 应力/伸长量信息表。

只消费同一次 ``example_mixed.exe --loss-detail-only`` 写出的
``[PRESTRESSLOSS2D]`` 行（``SIGMA_CON/SPE/RATIO``）与模型
``Prestress2D`` 的 ``P/Ap/Ep/loss_ref/线形``：

* ``Pe = P · RATIO``（与内核 ``processPrestress`` 的等效荷载定义同式）；
* ``σpe = Pe / Ap``，与 ``0.75 fpk`` 仅作信息性比较；
* 伸长量按平均力 ``(P+Pe)/2`` 与离散束线折线长度粗估。

不重算 σl1~σl6 或 RATIO、不反推位移、不建立真实钢束单元，也不构成规范
承载力/裂缝或正常使用合格判定；``Ap=0`` 时写「未做：未给 Ap」。
"""

from __future__ import annotations

import math
from typing import Any, Mapping

from psc_tendon_2d import tendon_polyline_geometry

SOURCE = ("BridgeSpec.prestresses(EQUIV,P,Ap,Ep,loss_ref,线形) + "
          "Solve2DResult.prestress_loss（内核 [PRESTRESSLOSS2D] 段）")
DEFAULT_FPK = 1.86e9
CONTROL_RATIO = 0.75
BOUNDARY_NOTE = (
    "本表为 2D 非阶段 EQUIV 预应力束的 PSC 信息性辅助表：SIGMA_CON/SPE/RATIO "
    "来自同一次内核 [PRESTRESSLOSS2D] 段；Pe=P·RATIO 与内核等效荷载定义同式，"
    "σpe=Pe/Ap 与 0.75fpk 仅作信息性比较；伸长量按平均力 (P+Pe)/2 与离散束线"
    "折线长度粗估。它只覆盖非阶段 EQUIV 束，不替代逐阶段时变损失、真实钢束单元"
    "协同或规范承载力/裂缝合格判定；Ap=0 时写「未做：未给 Ap」，不猜面积。"
    "若模型 P/Ap 与损失表 SIGMA_CON 不一致，σpe 按 Pe/Ap 显示，须自行核对输入。"
)
STATUS_TEXT: dict[str, str] = {
    "not_requested": "本次未请求 2D 非阶段 EQUIV PSC 信息表，不出表。",
    "no_loss_output": "本次没有可用的 [PRESTRESSLOSS2D] 分项损失明细，无法生成 2D EQUIV PSC 表。",
    "no_equiv_prestress": "模型没有非阶段 EQUIV 预应力束，不生成 EQUIV PSC 表。",
    "ok": "2D 非阶段 EQUIV PSC 信息表：{n} 束，σpe=Pe/Ap 与 0.75fpk 仅作信息性比较。",
}


def _fmt(v: float | None, digits: int = 2) -> str:
    if v is None or not math.isfinite(float(v)):
        return "—"
    return f"{float(v):.{digits}f}"


def status_text(d: Mapping[str, Any] | None) -> str:
    s = dict(d or {})
    st = str(s.get("status") or "not_requested")
    text = STATUS_TEXT.get(st, "2D EQUIV PSC 信息表状态未知，不出表、不补零。")
    if st == "ok":
        return text.format(n=len(s.get("rows") or []))
    reason = s.get("reason")
    return text + (" 信息：" + str(reason)[-160:] if reason else "")


def _effective_method(spec: Any, ps: Any) -> str:
    m = str(getattr(ps, "method", "EQUIV") or "EQUIV").upper()
    if m == "AUTO":
        return ("TENDON" if str(getattr(spec, "analysis", "LINEAR")).upper()
                == "NONLINEAR" else "EQUIV")
    return m


def evaluate(spec: Any, loss_state: Mapping[str, Any] | None) -> dict[str, Any]:
    """从模型非阶段束与内核分项损失行生成 EQUIV PSC 信息表状态。"""
    ls = dict(loss_state or {})
    st = str(ls.get("status") or "not_requested")
    if st in ("not_requested", "not_supported"):
        return {"status": "not_requested", "source": SOURCE, "rows": []}
    if st != "ok":
        return {"status": "no_loss_output", "source": SOURCE, "rows": [],
                "reason": st + (": " + str(ls.get("reason"))
                                 if ls.get("reason") else "")}
    tendons = [ps for ps in (getattr(spec, "prestresses", None) or [])
               if _effective_method(spec, ps) == "EQUIV"]
    if not tendons:
        return {"status": "no_equiv_prestress", "source": SOURCE, "rows": []}
    loss_rows = {int(r["id"]): r for r in (ls.get("rows") or [])}
    if not loss_rows:
        return {"status": "no_loss_output", "source": SOURCE, "rows": [],
                "reason": "[PRESTRESSLOSS2D] 无数据行"}
    loss_tables = getattr(spec, "prestress_losses", None) or {}
    rows: list[list[str]] = []
    for ps in tendons:
        pid = int(getattr(ps, "id", 0) or 0)
        lr = loss_rows.get(pid)
        ap = float(getattr(ps, "Ap", 0.0) or 0.0)
        ep = float(getattr(ps, "Ep", 0.0) or 0.0)
        p_val = float(getattr(ps, "P", 0.0) or 0.0)
        fpk = float(getattr(ps, "fpk", 0.0) or 0.0)
        if fpk <= 0.0:
            lt = loss_tables.get(int(getattr(ps, "loss_ref", 0) or 0))
            fpk = float(getattr(lt, "fpk", 0.0) or 0.0) if lt is not None else 0.0
        if fpk <= 0.0:
            fpk = DEFAULT_FPK
        ratio = float(lr["RATIO"]) if lr is not None else None
        pe_val = p_val * ratio if ratio is not None else None
        geo = tendon_polyline_geometry(spec, ps)
        total_len = geo[1] if geo is not None else None
        sigma = limit = elong = None
        if lr is None:
            status = "未做：无同束分项损失结果"
        elif ap <= 0.0:
            status = "未做：未给 Ap"
        else:
            sigma = pe_val / ap
            limit = CONTROL_RATIO * fpk
            if total_len is not None and ep > 0.0:
                elong = (0.5 * (p_val + pe_val) * total_len / (ap * ep))
            status = ("信息性通过" if sigma <= limit * (1.0 + 1e-9)
                      else "信息性超限")
        rows.append([
            str(pid),
            _fmt(ap * 1e6, 0) if ap > 0.0 else "—",
            _fmt(p_val / 1e3, 1),
            _fmt(pe_val / 1e3 if pe_val is not None else None, 1),
            _fmt(sigma / 1e6 if sigma is not None else None, 2),
            _fmt(limit / 1e6 if limit is not None else None, 1),
            _fmt(total_len, 3),
            _fmt(elong * 1000.0 if elong is not None else None, 2),
            status,
        ])
    return {"status": "ok", "source": SOURCE, "rows": rows,
            "n_tendons": len(tendons)}


def table(state: Mapping[str, Any] | None) -> dict[str, Any] | None:
    """2D EQUIV PSC 信息表；状态非 ok 返回 None，不摆空表。"""
    s = dict(state or {})
    if s.get("status") != "ok" or not s.get("rows"):
        return None
    return {
        "title": "2D 非阶段 EQUIV 预应力 PSC 应力/伸长量辅助表（信息性）",
        "headers": ["束号", "Ap (mm²)", "P (kN)", "Pe=P·RATIO (kN)",
                    "σpe (MPa)", "0.75fpk (MPa)", "束线 L (m)",
                    "伸长量 (mm)", "状态"],
        "rows": s["rows"],
        "note": BOUNDARY_NOTE + " 来源：" + SOURCE + "。",
    }
