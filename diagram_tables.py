"""diagram_tables.py —— SFD/BMD 统一明细表（opt-in 后处理，零污染）。

本模块只把求解器已经产出的单元端内力/包络整理成统一表，供界面、
HTML/DOCX/CSV/PDF 四出口共用：

- 2D：读 ``Solve2DResult.final_beam`` / ``live_beam``；
- 3D：读 ``SolveResult.beam``（与 ``report_3d.figure_moment`` /
  ``figure_shear`` 同一份梁内力包络）。

不做单元内插值、不重建刚度、不写 ``.dat``、不改既有算例结果。
``status != ok`` 时一律返回空表，调用方整章不出现，不摆空表。
"""

from __future__ import annotations

import math
from typing import Any

SOURCE = "diagram_tables.py"


SCOPE_NOTE = (
    "SFD/BMD 明细表只取内核已输出的单元端值或包络：2D 取成桥态/活载包络的 "
    "i、j 两端；3D 取梁内力包络并与现有弯矩图、剪力图同口径。"
    "本模块不做单元内插值，不重算力学量；3D 按既有图形规则只列纵梁，"
    "横梁与桥塔等竖向/横向构件不并入主梁 SFD/BMD。"
    "这不是 Midas 的 SFD/BMD 图形或影响面后处理。"
)


def _num(v: Any, digits: int = 2) -> float:
    try:
        x = float(v)
    except (TypeError, ValueError):
        return 0.0
    if not math.isfinite(x):
        return 0.0
    return round(x, digits)


def _span(spec: Any, eid: int) -> tuple[float, float]:
    """取单元两端顺桥向坐标；缺模型时退化为单元序号，仅用于定位。"""
    nodes = getattr(spec, "nodes", None) or []
    for e in getattr(spec, "elements", None) or []:
        if int(getattr(e, "id", -1)) != int(eid):
            continue
        by_id = {int(getattr(n, "id", -1)): n for n in nodes}
        a = by_id.get(int(getattr(e, "n1", -1)))
        b = by_id.get(int(getattr(e, "n2", -1)))
        if a is None or b is None:
            break
        return (_num(getattr(a, "x", 0.0), 3),
                _num(getattr(b, "x", 0.0), 3))
    return (float(eid - 1), float(eid))


def tables_2d(res: Any, spec: Any = None, *, include_live: bool = True
              ) -> dict[str, dict[str, Any]]:
    """2D 剪力图/弯矩图明细表。空结果不给表。"""
    out: dict[str, dict[str, Any]] = {}

    final = getattr(res, "final_beam", None) or {}
    by_elem: dict[int, dict[str, dict[str, float]]] = {}
    for (eid, end), vals in final.items():
        by_elem.setdefault(int(eid), {})[str(end).lower()] = vals or {}
    if by_elem:
        s_rows: list[list[Any]] = []
        m_rows: list[list[Any]] = []
        for eid in sorted(by_elem):
            ends = by_elem[eid]
            vi, vj = ends.get("i", {}), ends.get("j", {})
            xa, xb = _span(spec, eid)
            v1, v2 = _num(vi.get("Vz", 0.0), 3), _num(vj.get("Vz", 0.0), 3)
            m1, m2 = _num(vi.get("My", 0.0), 3), _num(vj.get("My", 0.0), 3)
            s_rows.append([eid, xa, xb, v1, v2, _num(max(abs(v1), abs(v2)), 3)])
            m_rows.append([eid, xa, xb, m1, m2, _num(max(abs(m1), abs(m2)), 3)])
        out["sfd_table"] = {
            "title": "剪力图 SFD（成桥态单元端值）",
            "headers": ["单元", "x_i (m)", "x_j (m)", "V_i (kN)", "V_j (kN)",
                        "max|V| (kN)"],
            "rows": [[e, xa, xb, v / 1e3, vj / 1e3, mx / 1e3]
                     for e, xa, xb, v, vj, mx in s_rows],
        }
        out["bmd_table"] = {
            "title": "弯矩图 BMD（成桥态单元端值）",
            "headers": ["单元", "x_i (m)", "x_j (m)", "M_i (kN·m)", "M_j (kN·m)",
                        "max|M| (kN·m)"],
            "rows": [[e, xa, xb, m / 1e3, mj / 1e3, mx / 1e3]
                     for e, xa, xb, m, mj, mx in m_rows],
        }

    live = getattr(res, "live_beam", None) or {}
    if include_live and live:
        lb: dict[int, dict[str, dict[str, float]]] = {}
        for (eid, end), vals in live.items():
            lb.setdefault(int(eid), {})[str(end).lower()] = vals or {}
        ls_rows: list[list[Any]] = []
        lm_rows: list[list[Any]] = []
        for eid in sorted(lb):
            ends = lb[eid]
            vi, vj = ends.get("i", {}), ends.get("j", {})
            xa, xb = _span(spec, eid)
            vlo = min(_num(vi.get("VzMin", 0.0), 3), _num(vj.get("VzMin", 0.0), 3))
            vhi = max(_num(vi.get("VzMax", 0.0), 3), _num(vj.get("VzMax", 0.0), 3))
            mlo = min(_num(vi.get("MyMin", 0.0), 3), _num(vj.get("MyMin", 0.0), 3))
            mhi = max(_num(vi.get("MyMax", 0.0), 3), _num(vj.get("MyMax", 0.0), 3))
            ls_rows.append([eid, xa, xb, vlo, vhi, max(abs(vlo), abs(vhi))])
            lm_rows.append([eid, xa, xb, mlo, mhi, max(abs(mlo), abs(mhi))])
        out["live_sfd_table"] = {
            "title": "剪力图 SFD（活载包络）",
            "headers": ["单元", "x_i (m)", "x_j (m)", "Vmin (kN)", "Vmax (kN)",
                        "max|V| (kN)"],
            "rows": [[e, xa, xb, lo / 1e3, hi / 1e3, mx / 1e3]
                     for e, xa, xb, lo, hi, mx in ls_rows],
        }
        out["live_bmd_table"] = {
            "title": "弯矩图 BMD（活载包络）",
            "headers": ["单元", "x_i (m)", "x_j (m)", "Mmin (kN·m)", "Mmax (kN·m)",
                        "max|M| (kN·m)"],
            "rows": [[e, xa, xb, lo / 1e3, hi / 1e3, mx / 1e3]
                     for e, xa, xb, lo, hi, mx in lm_rows],
        }
    return out


def tables_3d(res: Any, model: Any = None) -> dict[str, dict[str, Any]]:
    """3D 梁纵线剪力/弯矩包络表；与 report_3d 的图同口径。"""
    beam = getattr(res, "beam", None) or {}
    if not beam:
        return {}
    nodes = {int(getattr(n, "id", -1)): n for n in (getattr(model, "nodes", None) or [])}
    elems = {int(getattr(e, "id", -1)): e for e in (getattr(model, "elements", None) or [])}

    s_rows: list[list[Any]] = []
    m_rows: list[list[Any]] = []
    skipped = 0
    for eid in sorted(int(k) for k in beam):
        vals = beam[eid] or {}
        e = elems.get(eid)
        a = nodes.get(int(getattr(e, "n1", -1))) if e is not None else None
        b = nodes.get(int(getattr(e, "n2", -1))) if e is not None else None
        if a is None or b is None:
            xa, xb, y = float(eid - 1), float(eid), 0.0
        else:
            xa = _num(getattr(a, "x", 0.0), 3)
            xb = _num(getattr(b, "x", 0.0), 3)
            y = _num(getattr(a, "y", 0.0), 3)
            if abs(xb - xa) <= 0.5 or abs(getattr(b, "y", 0.0) - getattr(a, "y", 0.0)) > 0.5:
                skipped += 1
                continue
        vlo = _num(vals.get("VzMin", 0.0), 3)
        vhi = _num(vals.get("VzMax", 0.0), 3)
        mlo = _num(vals.get("MyMin", 0.0), 3)
        mhi = _num(vals.get("MyMax", 0.0), 3)
        s_rows.append([y, eid, xa, xb, vlo / 1e3, vhi / 1e3,
                       max(abs(vlo), abs(vhi)) / 1e3])
        m_rows.append([y, eid, xa, xb, mlo / 1e3, mhi / 1e3,
                       max(abs(mlo), abs(mhi)) / 1e3])
    if not s_rows:
        return {}
    note = SCOPE_NOTE
    if skipped:
        note += f" 本次跳过 {skipped} 个竖向/横向构件。"
    return {
        "sfd_table": {
            "title": "剪力图 SFD（纵梁 Vz 包络）",
            "headers": ["线位 y (m)", "单元", "x_i (m)", "x_j (m)",
                        "Vmin (kN)", "Vmax (kN)", "max|V| (kN)"],
            "rows": s_rows,
            "note": note,
        },
        "bmd_table": {
            "title": "弯矩图 BMD（纵梁 My 包络）",
            "headers": ["线位 y (m)", "单元", "x_i (m)", "x_j (m)",
                        "Mmin (kN·m)", "Mmax (kN·m)", "max|M| (kN·m)"],
            "rows": m_rows,
            "note": note,
        },
    }
