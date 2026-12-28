"""mct_io_export.py —— MCT 导出（write_mct / write_mct_from_canonical）。

2026-12-28 自 mct_io.py 拆出（内容逐行未改）；共享常量见
mct_io_common.py，总体设计与映射表见 mct_io.py 模块 docstring。
"""

from __future__ import annotations

import sys as _sys
from pathlib import Path as _Path
_BS_ROOT = _Path(__file__).resolve().parents[2]
if str(_BS_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_BS_ROOT))
del _sys, _Path, _BS_ROOT

import math
import os
from pathlib import Path
from typing import Any, Iterable

from model_spec_3d import ModelSpec3D

from mct_io_common import GRAVITY, _KIND_TO_MIDAS, _num

# ================================================================ 导出
def write_mct(model: ModelSpec3D, path: str | os.PathLike[str], *,
              load_case: str = "DL", include_selfweight: bool = False,
              ) -> list[str]:
    """``ModelSpec3D`` → MIDAS ``.mct``。返回「导出成功但有损」的清单。

    ``include_selfweight`` 默认**关**：本程序的恒载是以节点力形式给的（桥面板
    荷载已换算到节点），若同时打开 ``*SELFWEIGHT`` 会**双计**恒载——这是
    最容易发生、又最难在结果里看出来的一类错。

    荷载汇总（阶段荷载求和）在 ``to_canonical`` 里做，三种格式共用一份；
    这里只管 MCT 特有的几件事：工况段、自重开关、以及"带不走的那些"。
    """
    # 唯一转换点（X20_接入约定.md 铁律 2）：本模块只消费 canonical dict，不自建。
    from export_formats import to_canonical          # 局部导入：避免环引用

    canonical, warns = to_canonical(model)
    warns = list(warns)

    # 车道荷载/影响线/成桥态工况在 MCT 里没有对应物（MIDAS 的移动荷载是
    # *MOVLOAD + 车道定义，格式与结构数据完全不同）。说清楚，不然用户会以为
    # 导出的模型能直接算活载。
    if model.lanes:
        warns.append(
            f"{len(model.lanes)} 条车道荷载（LANE_3D）未导出：MIDAS 的移动荷载"
            f"要另建车道 + *MOVLOAD，与本文件的结构数据不是同一类。"
            f"导出模型只能算恒载工况。")
    if model.influences:
        warns.append(f"{len(model.influences)} 个影响线自由度未导出")
    if model.cable_bridge is not None:
        warns.append(
            "成桥态工况（*CABLE_BRIDGE）未导出：MIDAS 里的索力初张拉要用"
            "*TENSION 或初拉力荷载，且需按施工阶段激活。本文件只给几何与截面。")
    if include_selfweight:
        warns.append("已按材料密度施加自重（*SELFWEIGHT）：若节点力里已含自重，"
                     "MIDAS 侧会双计。")
    return write_mct_from_canonical(
        canonical, path, load_case=load_case,
        include_selfweight=include_selfweight, warnings=warns)


def _mct_elem_ranges(elems: list[int]) -> str:
    """把连续单元号压成 MCT 的 aToB / 空格列表（列表内不带逗号）。"""
    runs: list[list[int]] = []
    for raw in elems:
        eid = int(raw)
        if eid <= 0:
            raise ValueError(f"单元号必须为正整数：{raw!r}")
        if runs and eid == runs[-1][1] + 1:
            runs[-1][1] = eid
        else:
            runs.append([eid, eid])
    return " ".join(str(a) if a == b else f"{a}to{b}" for a, b in runs)


def _mct_unique_name(base: str, reserved: set[str]) -> str:
    """在已占用工况/组名中找一个不冲突的 MCT 名称。"""
    if base not in reserved:
        return base
    i = 2
    while f"{base}{i}" in reserved:
        i += 1
    return f"{base}{i}"


def _mct_dof_no(raw: Any) -> int | None:
    """MCT/canonical 自由度（``UX..ROTZ`` 或 1..6）→ 数值；无法识别返回 None。"""
    dof_names = {"UX": 1, "UY": 2, "UZ": 3, "ROTX": 4, "ROTY": 5, "ROTZ": 6}
    if isinstance(raw, str):
        s = raw.strip().upper()
        if s in dof_names:
            return dof_names[s]
        if s.isdigit():
            return int(s)
        return None
    try:
        return int(raw)
    except (TypeError, ValueError):
        return None


def _mct_rigid_boundaries(
    canonical: dict[str, Any],
) -> tuple[list[tuple[int, str]], list[tuple[int, str, list[float]]], list[str]]:
    """把 canonical 刚性边界分成零位移 *CONSTRAINT 行与含位移的 *SPDISP 行。

    无强制位移时零位移行与旧写出顺序逐行一致，保证既有 MCT 零污染；含任意非零
    位移的节点把其全部刚性自由度写进一条 *SPDISP（0/非零同列），因为 Midas 对
    FLAG 置 1 的自由度自动形成支承，避免 *CONSTRAINT 与 *SPDISP 重复约束。
    """
    bcs = list(canonical.get("boundary_conditions") or [])
    warns: list[str] = []
    by_node: dict[int, dict[int, float]] = {}
    node_order: list[int] = []

    for idx, bc in enumerate(bcs, start=1):
        try:
            node = int(bc["node_id"])
            val = float(bc.get("value") or 0.0)
            raw_dofs = list(bc.get("dofs", []))
        except (KeyError, TypeError, ValueError):
            warns.append(f"边界条件条目 #{idx} 格式非法，未导出：{bc!r}")
            continue
        dofs = [n for n in (_mct_dof_no(d) for d in raw_dofs) if n is not None]
        if len(dofs) != len(raw_dofs):
            warns.append(
                f"边界条件节点 {node} 含无法识别的自由度 {raw_dofs!r}，"
                "仅导出可识别项")
        if not dofs:
            continue
        if not math.isfinite(val):
            warns.append(f"边界条件节点 {node} 的位移非有限，未导出")
            continue
        if node not in by_node:
            by_node[node] = {}
            node_order.append(node)
        for d in dofs:
            if not 1 <= d <= 6:
                warns.append(f"边界条件节点 {node} DOF{d} 越界，未导出")
                continue
            old = by_node[node].get(d)
            if old is not None and abs(old - val) > max(
                    1e-12, 1e-12 * max(abs(old), abs(val))):
                warns.append(
                    f"节点 {node} DOF{d} 重复约束值不同（{old:g} vs {val:g}），"
                    "仅保留首值")
                continue
            by_node[node][d] = val
    settle_nodes = {
        n for n, dm in by_node.items() if any(abs(v) > 0.0 for v in dm.values())
    }
    zero_lines: list[tuple[int, str]] = []
    for bc in bcs:
        try:
            node = int(bc["node_id"])
            raw_dofs = list(bc.get("dofs", []))
            dofs = [n for n in (_mct_dof_no(d) for d in raw_dofs) if n is not None]
            val = float(bc.get("value") or 0.0)
        except (KeyError, TypeError, ValueError):
            continue
        if node in settle_nodes or not math.isfinite(val):
            continue
        code = "".join("1" if d in dofs else "0" for d in range(1, 7))
        if "1" in code:
            zero_lines.append((node, code))
    spdisp_rows: list[tuple[int, str, list[float]]] = []
    for node in node_order:
        if node not in settle_nodes:
            continue
        dm = by_node[node]
        flag = "".join("1" if d in dm else "0" for d in range(1, 7))
        vals = [float(dm.get(d, 0.0)) for d in range(1, 7)]
        spdisp_rows.append((node, flag, vals))
    return zero_lines, spdisp_rows, warns


def _mct_stage_export(
    canonical: dict[str, Any],
    *,
    elem_kind: dict[int, str],
    has_temp: bool,
    has_spdisp: bool,
    has_prestress: bool,
    include_selfweight: bool,
    has_offsets: bool = False,
) -> tuple[dict[str, Any] | None, str | None]:
    """多阶段线性非时变模型 → Midas ``*STAGE`` 可表达子集。

    成功返回 ``(payload, None)``；多阶段模型含本子集不能表达的特征时返回
    ``(None, 原因)``，由调用方回退静态汇总并显式告警。单阶段模型返回
    ``(None, None)``，保持既有静态导出逐行不变（零污染）。
    """
    stages = list(canonical.get("stages") or [])
    if len(stages) < 2:
        return None, None
    if has_offsets:
        return None, "含 *OFFSET 梁端刚域"
    if include_selfweight:
        return None, "显式要求写入 *SELFWEIGHT"
    if has_temp:
        return None, "含温度荷载"
    if has_spdisp:
        return None, "含支座强制位移"
    if has_prestress:
        return None, "含钢束/预应力"

    for idx, st in enumerate(stages, start=1):
        if st.get("has_unloads"):
            return None, f"阶段 {idx} 含 *STAGE_UNLOAD"
        if st.get("has_gravity"):
            return None, f"阶段 {idx} 含阶段重力/自重"
        if st.get("has_temperature"):
            return None, f"阶段 {idx} 含阶段温度"
        if st.get("has_time"):
            return None, f"阶段 {idx} 含龄期/徐变/CE 覆盖"
        if st.get("added_boundaries"):
            return None, f"阶段 {idx} 含阶段新增支座"

    node_ids = {int(n["id"]) for n in canonical.get("nodes") or []}
    node_order: list[int] = []
    node_dofs: dict[int, set[int]] = {}
    for idx, bc in enumerate(canonical.get("boundary_conditions") or [], start=1):
        try:
            node = int(bc["node_id"])
            raw_dofs = list(bc.get("dofs") or [])
            val = float(bc.get("value") or 0.0)
        except (KeyError, TypeError, ValueError):
            return None, f"基础边界条目 #{idx} 格式非法"
        if node not in node_ids:
            return None, f"基础边界节点 {node} 不存在"
        if not math.isfinite(val) or abs(val) > 0.0:
            return None, f"基础边界节点 {node} 含非零位移"
        parsed = [_mct_dof_no(d) for d in raw_dofs]
        clean_dofs = [int(d) for d in parsed if d is not None]
        if not clean_dofs or len(clean_dofs) != len(parsed) or any(
                not 1 <= d <= 6 for d in clean_dofs):
            return None, f"基础边界节点 {node} 自由度无法写入 *CONSTRAINT"
        if node not in node_dofs:
            node_dofs[node] = set()
            node_order.append(node)
        node_dofs[node].update(clean_dofs)
    base_pairs = {(n, d) for n, ds in node_dofs.items() for d in ds}

    elem_nodes: dict[int, tuple[int, int]] = {}
    for e in canonical.get("elements") or []:
        try:
            eid = int(e["id"])
            n1, n2 = int(e["start_node"]), int(e["end_node"])
        except (KeyError, TypeError, ValueError):
            return None, "单元拓扑格式非法"
        if n1 not in node_ids or n2 not in node_ids:
            return None, f"单元 {eid} 端点不存在"
        elem_nodes[eid] = (n1, n2)
    if set(elem_nodes) != set(elem_kind):
        return None, "连续单元表与类型表不一致"

    active: set[int] = set()
    active_sets: list[set[int]] = []
    stage_act_deact: list[tuple[list[int], list[int]]] = []
    deactivated_ever: set[int] = set()
    prev_active_nodes: set[int] = set()
    inactive_nodes: set[int] = set()
    for idx, st in enumerate(stages, start=1):
        act_in = {int(v) for v in st.get("activate") or []}
        deact_in = {int(v) for v in st.get("deactivate") or []}
        bad = sorted((act_in | deact_in) - set(elem_nodes))
        if bad:
            return None, f"阶段 {idx} 激活/钝化引用了非连续或不存在单元 {bad[:6]}"
        new_active = (active | act_in) - deact_in
        act_now = sorted(new_active - active)
        deact_now = sorted(active - new_active)
        reactivated = sorted(set(act_now) & deactivated_ever)
        if reactivated:
            return None, f"阶段 {idx} 重新激活已钝化单元 {reactivated[:6]}"
        deactivated_ever.update(deact_now)
        nodes_now = {n for eid in new_active for n in elem_nodes[eid]}
        inactive_nodes.update(prev_active_nodes - nodes_now)
        back_nodes = sorted(nodes_now & inactive_nodes)
        if back_nodes:
            return None, f"阶段 {idx} 重新接入已退出节点 {back_nodes[:6]}"
        prev_active_nodes = nodes_now
        stage_act_deact.append((act_now, deact_now))
        active_sets.append(set(new_active))
        active = new_active
    if not active:
        return None, "末阶段没有激活单元"

    removed_sets: list[set[tuple[int, int]]] = []
    any_removed = False
    for idx, st in enumerate(stages, start=1):
        rem: set[tuple[int, int]] = set()
        for b in st.get("removed_boundaries") or []:
            try:
                node = int(b["node"])
                dof_range = list(b["dofs"])
                a, c = int(dof_range[0]), int(dof_range[1])
                val = float(b.get("value") or 0.0)
            except (KeyError, TypeError, ValueError, IndexError):
                return None, f"阶段 {idx} 解除约束格式非法"
            if not math.isfinite(val) or abs(val) > 0.0:
                return None, f"阶段 {idx} 解除约束带非零位移"
            if a > c:
                return None, f"阶段 {idx} 解除约束自由度区间非法"
            for d in range(a, c + 1):
                pair = (node, d)
                if pair not in base_pairs:
                    return None, f"阶段 {idx} 解除 N{node}/DOF{d} 不在刚性基础约束"
                if pair in rem:
                    return None, f"阶段 {idx} 重复解除 N{node}/DOF{d}"
                rem.add(pair)
        removed_sets.append(rem)
        any_removed = any_removed or bool(rem)

    stage_load_rows: list[dict[str, Any]] = []
    for idx, st in enumerate(stages):
        active_elems = active_sets[idx]
        active_nodes = {n for eid in active_elems for n in elem_nodes[eid]}
        node_comp: dict[int, list[float]] = {}
        for ld in st.get("loads") or []:
            try:
                node = int(ld["node"])
                dof = int(ld["dof"])
                val = float(ld["value"])
            except (KeyError, TypeError, ValueError):
                return None, f"阶段 {idx + 1} 节点荷载格式非法"
            if not math.isfinite(val):
                return None, f"阶段 {idx + 1} 节点荷载非有限"
            if not 1 <= dof <= 6:
                return None, f"阶段 {idx + 1} 节点荷载 DOF{dof} 无法写入 *CONLOAD"
            if node not in node_ids:
                return None, f"阶段 {idx + 1} 节点荷载引用不存在节点 {node}"
            if node not in active_nodes:
                return None, f"阶段 {idx + 1} 节点荷载引用本阶段未接入结构节点 {node}"
            arr = node_comp.setdefault(node, [0.0] * 6)
            arr[dof - 1] += val
        node_rows = [
            (n, vals) for n, vals in sorted(node_comp.items())
            if any(abs(v) > 0.0 for v in vals)
        ]
        elem_acc: dict[tuple[int, str], tuple[float, float]] = {}
        for el in st.get("elem_loads") or []:
            direction = str(el.get("dir", "")).strip().upper()
            if direction not in ("GX", "GY", "GZ", "LX", "LY", "LZ"):
                return None, f"阶段 {idx + 1} 单元分布荷载方向非法"
            try:
                q1, q2 = float(el["q1"]), float(el["q2"])
                eids = [int(e) for e in el["elems"]]
            except (KeyError, TypeError, ValueError):
                return None, f"阶段 {idx + 1} 单元分布荷载格式非法"
            if not eids or len(set(eids)) != len(eids):
                return None, f"阶段 {idx + 1} 单元分布荷载单元列表为空或重复"
            if not (math.isfinite(q1) and math.isfinite(q2)):
                return None, f"阶段 {idx + 1} 单元分布荷载非有限"
            for eid in eids:
                if eid not in elem_nodes:
                    return None, f"阶段 {idx + 1} 单元分布荷载引用不存在单元 {eid}"
                if elem_kind.get(eid) != "BEAM3D":
                    return None, f"阶段 {idx + 1} 单元分布荷载只能写 BEAM（单元 {eid}）"
                if eid not in active_elems:
                    return None, f"阶段 {idx + 1} 单元分布荷载指向本阶段未激活单元 {eid}"
                old = elem_acc.get((eid, direction), (0.0, 0.0))
                elem_acc[(eid, direction)] = (old[0] + q1, old[1] + q2)
        grouped: dict[tuple[str, float, float], list[int]] = {}
        for (eid, direction), (q1, q2) in sorted(elem_acc.items()):
            if q1 == 0.0 and q2 == 0.0:
                continue
            grouped.setdefault((direction, q1, q2), []).append(eid)
        beam_rows = [
            (eids, direction, q1, q2)
            for (direction, q1, q2), eids in sorted(
                grouped.items(),
                key=lambda kv: (min(kv[1]), kv[0][0], kv[0][1], kv[0][2]))
        ]
        stage_load_rows.append({"cloads": node_rows, "beam_loads": beam_rows})

    groups: list[tuple[str, list[int], list[int]]] = []
    stage_aelem: list[str] = []
    stage_delem: list[str] = []
    for idx, (act_now, deact_now) in enumerate(stage_act_deact, start=1):
        ae = ""
        if act_now:
            ae = f"AE{idx}"
            nodes = sorted({n for eid in act_now for n in elem_nodes[eid]})
            groups.append((ae, nodes, act_now))
        stage_aelem.append(ae)
        de = ""
        if deact_now:
            de = f"DE{idx}"
            nodes = sorted({n for eid in deact_now for n in elem_nodes[eid]})
            groups.append((de, nodes, deact_now))
        stage_delem.append(de)

    all_mask = (1 << len(stages)) - 1
    bndr_groups: list[str] = []
    group_masks: dict[str, int] = {}
    constraint_lines: list[tuple[int, str, str]] = []
    for node in node_order:
        dofs = sorted(node_dofs[node])
        code = "".join("1" if d in node_dofs[node] else "0"
                       for d in range(1, 7))
        if not any_removed:
            constraint_lines.append((node, code, ""))
            continue
        masks = {
            sum(1 << i for i in range(len(stages))
                if (node, d) not in removed_sets[i])
            for d in dofs
        }
        if len(masks) != 1:
            return None, f"节点 {node} 的不同约束自由度阶段启停不同"
        mask = next(iter(masks))
        if mask == all_mask:
            grp = ""
        else:
            grp = f"BG{len(bndr_groups) + 1}"
            bndr_groups.append(grp)
            group_masks[grp] = mask
        constraint_lines.append((node, code, grp))

    load_cases: list[dict[str, Any]] = []
    stage_aload: list[str] = []
    for idx, rows in enumerate(stage_load_rows, start=1):
        if rows["cloads"] or rows["beam_loads"]:
            name = f"S{idx}_L"
            load_cases.append({"name": name, **rows})
            stage_aload.append(name)
        else:
            stage_aload.append("")

    stage_blocks: list[dict[str, Any]] = []
    prev_groups: set[str] = set()
    for idx in range(len(stages)):
        mask = 1 << idx
        active_groups = {g for g, m in group_masks.items() if m & mask}
        abndr = sorted(active_groups - prev_groups)
        dbndr = sorted(prev_groups - active_groups)
        prev_groups = active_groups
        stage_blocks.append({
            "name": f"CS{idx + 1}",
            "aelem": stage_aelem[idx],
            "delem": stage_delem[idx],
            "abndr": abndr,
            "dbndr": dbndr,
            "aload": [stage_aload[idx]] if stage_aload[idx] else [],
        })

    return {
        "groups": groups,
        "bndr_groups": bndr_groups,
        "constraints": constraint_lines,
        "load_cases": load_cases,
        "stages": stage_blocks,
    }, None


def _mct_tendon_straight_export(
    td: dict[str, Any], ps: dict[str, Any],
    node_by_id: dict[int, dict[str, Any]],
    elem_by_id: dict[int, dict[str, Any]],
    ets: dict[int, dict[str, Any]],
) -> tuple[dict[str, Any] | None, str]:
    """校验一条可导出的直线 TendonDef/Prestress3D 配对。

    返回 (规范化条目, "") 或 (None, 拒绝原因)。只接受 x 严格递增、横桥向 y
    恒定、控制点共线且逐节点 PROFILE 与直线一致的束，绝不将曲线拍成直线。
    """
    try:
        name = str(td.get("id", "") or "").strip()
    except Exception:  # noqa: BLE001
        return None, "钢束 id 无法读取"
    if not name:
        return None, "钢束 id 为空"
    if any(ch in name for ch in (",", ";", "\r", "\n")):
        return None, "钢束 id 含 MCT 分隔符或换行"
    if str(td.get("profile", "")).upper() != "POLYLINE":
        return None, f"profile={td.get('profile')!r}，当前只导出 POLYLINE 直线束"
    raw_pts = td.get("points") or []
    if not isinstance(raw_pts, list) or len(raw_pts) < 2:
        return None, "TendonDef 控制点少于 2 个"
    pts: list[tuple[float, float, float]] = []
    for i, p in enumerate(raw_pts, start=1):
        if not isinstance(p, dict):
            return None, f"控制点 {i} 格式非法"
        try:
            x, y, z = float(p["x"]), float(p["y"]), float(p["z"])
        except (KeyError, TypeError, ValueError):
            return None, f"控制点 {i} 坐标非法"
        if not all(math.isfinite(v) for v in (x, y, z)):
            return None, f"控制点 {i} 坐标非有限"
        pts.append((x, y, z))
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    zs = [p[2] for p in pts]
    if any(b <= a + 1e-12 for a, b in zip(xs, xs[1:])):
        return None, "控制点 x 非严格递增"
    x0, x1 = xs[0], xs[-1]
    z0, z1 = zs[0], zs[-1]
    y0 = ys[0]
    ytol = max(1e-6, 1e-6 * max(1.0, abs(y0), max(abs(v) for v in ys)))
    if max(abs(v - y0) for v in ys) > ytol:
        return None, "控制点横桥向 y 不恒定"
    ztol = max(1e-6, 1e-6 * max(1.0, x1 - x0))
    for x, z in zip(xs[1:-1], zs[1:-1]):
        z_line = z0 + (z1 - z0) * (x - x0) / (x1 - x0)
        if abs(z - z_line) > ztol:
            return None, "控制点非共线，当前只导出直线束"
    try:
        tx0 = float(td.get("x0", x0))
        tx1 = float(td.get("x1", x1))
        ty0 = float(td.get("y", y0))
        tz0 = float(td.get("z0", z0))
        tz1 = float(td.get("z1", z1))
    except (TypeError, ValueError):
        return None, "TendonDef 几何字段非法"
    xtol = max(1e-6, 1e-6 * max(1.0, abs(x0), abs(x1)))
    if (abs(tx0 - x0) > xtol or abs(tx1 - x1) > xtol
            or abs(ty0 - y0) > ytol
            or abs(tz0 - z0) > ztol or abs(tz1 - z1) > ztol):
        return None, "TendonDef x0/x1/y/z0/z1 与控制点不一致"

    elems_raw = ps.get("elems") or []
    if not isinstance(elems_raw, list) or not elems_raw:
        return None, "Prestress3D 缺少 elems"
    try:
        elems = [int(v) for v in elems_raw]
    except (TypeError, ValueError):
        return None, "Prestress3D.elems 非整数列表"
    if len(set(elems)) != len(elems):
        return None, "Prestress3D.elems 含重复单元"
    es: list[dict[str, Any]] = []
    for eid in elems:
        e = elem_by_id.get(eid)
        if e is None:
            return None, f"单元 {eid} 不存在"
        et = ets.get(int(e.get("element_type_id", 0) or 0))
        if et is None or str(et.get("kind", "")).upper() != "BEAM3D":
            return None, f"单元 {eid} 不是 BEAM3D"
        es.append(e)
    try:
        n0 = int(es[0].get("start_node", 0))
        n1 = int(es[0].get("end_node", 0))
    except (TypeError, ValueError):
        return None, "首单元节点非法"
    if n0 == n1:
        return None, "首单元两端节点相同"
    if len(es) >= 2:
        n2 = int(es[1].get("start_node", 0))
        n3 = int(es[1].get("end_node", 0))
        if n1 in (n2, n3):
            pass
        elif n0 in (n2, n3):
            n0, n1 = n1, n0
        else:
            return None, "ELEM 链不连续或首单元方向不明"
    chain = [n0, n1]
    used = {n0, n1}
    for e in es[1:]:
        a = int(e.get("start_node", 0))
        b = int(e.get("end_node", 0))
        prev = chain[-1]
        if a == prev:
            nxt = b
        elif b == prev:
            nxt = a
        else:
            return None, "ELEM 链不连续"
        if nxt in used:
            return None, "ELEM 链形成闭环或重复节点"
        chain.append(nxt)
        used.add(nxt)
    if len(chain) != len(elems) + 1:
        return None, "ELEM 链节点数与单元数不匹配"
    chain_nodes: list[dict[str, Any]] = []
    for nid in chain:
        nd = node_by_id.get(nid)
        if nd is None:
            return None, f"梁链节点 {nid} 不存在"
        try:
            float(nd["x"]), float(nd["y"]), float(nd["z"])
        except (KeyError, TypeError, ValueError):
            return None, f"梁链节点 {nid} 坐标非法"
        chain_nodes.append(nd)
    csx = [float(n["x"]) for n in chain_nodes]
    if any(b <= a + 1e-12 for a, b in zip(csx, csx[1:])):
        return None, "梁链节点 x 非严格递增"
    if abs(csx[0] - x0) > xtol or abs(csx[-1] - x1) > xtol:
        return None, "TendonDef x0/x1 与 ELEM 链端点不一致"
    for nd in chain_nodes:
        ny = float(nd["y"])
        if abs(ny - y0) > max(1e-6, 1e-6 * max(1.0, abs(ny), abs(y0))):
            return None, "钢束 y 与梁节点 y 不一致"
    expected: list[float] = []
    for nd in chain_nodes:
        xx = float(nd["x"])
        zt = z0 + (z1 - z0) * (xx - x0) / (x1 - x0)
        expected.append(zt - float(nd["z"]))
    prof_raw = ps.get("profile") or []
    if not isinstance(prof_raw, list) or not prof_raw:
        return None, "缺逐节点 PROFILE（当前导出只支持 PROFILE 直线束）"
    try:
        prof = [float(v) for v in prof_raw]
    except (TypeError, ValueError):
        return None, "PROFILE 含非数值"
    if len(prof) != len(chain):
        return None, f"PROFILE 点数 {len(prof)} 与 ELEM 链节点数 {len(chain)} 不一致"
    if any(not math.isfinite(v) for v in prof):
        return None, "PROFILE 含非有限值"
    for i, (got, want) in enumerate(zip(prof, expected)):
        if abs(got - want) > max(1e-6, 1e-6 * max(1.0, abs(got), abs(want))):
            return None, f"PROFILE[{i}] 与 TendonDef 直线不一致"

    try:
        P = float(ps.get("P", 0) or 0)
        tdP = float(td.get("P", 0) or 0)
        ps_e = float(ps.get("e", 0) or 0)
        ps_s = float(ps.get("s", 0) or 0)
        ps_loss = float(ps.get("loss", 1.0) if ps.get("loss") is not None else 1.0)
        td_loss = float(td.get("loss", 1.0) if td.get("loss") is not None else 1.0)
        ps_lref = int(ps.get("loss_ref", 0) or 0)
        td_lref = int(td.get("loss_ref", 0) or 0)
        Ap = float(td.get("Ap", 0) or 0)
        psAp = float(ps.get("Ap", 0) or 0)
        fpk = float(td.get("fpk", 0) or 0)
        psFpk = float(ps.get("fpk", 0) or 0)
        Ep = float(td.get("Ep", 0) or 0)
    except (TypeError, ValueError):
        return None, "张拉力/面积/材料参数非法"
    if not (math.isfinite(P) and P > 0 and math.isfinite(tdP) and tdP > 0):
        return None, "张拉力 P 非正或非有限"
    if abs(P - tdP) > 1e-8 * max(1.0, abs(P), abs(tdP)):
        return None, f"Prestress3D.P={P:g} 与 TendonDef.P={tdP:g} 不一致"
    if ps_e != 0.0 or ps_s != 0.0:
        return None, "Prestress3D 使用 E/S 而非逐节点 PROFILE"
    if ps_lref > 0 or td_lref > 0:
        return None, "含 LOSSREF 分项损失，不能等价为 MCT 恒定张拉"
    if abs(ps_loss - 1.0) > 1e-12 or abs(td_loss - 1.0) > 1e-12:
        return None, f"含总损失系数 loss={ps_loss:g}/{td_loss:g}，不静默改写控制张拉力"
    if not math.isfinite(Ap) or Ap <= 0:
        return None, "TendonDef 缺少正面积 Ap"
    if psAp > 0 and abs(psAp - Ap) > 1e-9 * max(1.0, abs(psAp), abs(Ap)):
        return None, "Prestress3D.Ap 与 TendonDef.Ap 不一致"
    if not math.isfinite(fpk) or fpk < 0:
        return None, "fpk 非法"
    if psFpk > 0 and abs(psFpk - fpk) > 1e-9 * max(1.0, abs(psFpk), abs(fpk)):
        return None, "Prestress3D.fpk 与 TendonDef.fpk 不一致"
    if not math.isfinite(Ep) or Ep <= 0:
        return None, "TendonDef.Ep 非正"
    return {
        "name": name, "P": P, "Ap": Ap, "Ep": Ep, "fpk": fpk,
        "elems": elems, "points": pts,
    }, ""


def _mct_tendon_export(
    canonical: dict[str, Any], nodes: list[dict[str, Any]],
    elems: list[dict[str, Any]], ets: dict[int, dict[str, Any]],
    materials: list[dict[str, Any]], reserved_cases: set[str],
    reserved_groups: set[str],
) -> dict[str, Any]:
    """从 canonical 的 tendons/prestress 生成 MCT 钢束段与新增腱材列表。"""
    loads = canonical.get("loads") or {}
    tdefs = list(canonical.get("tendons") or [])
    pentries = list(loads.get("prestress") or [])
    warns: list[str] = []
    empty = {
        "materials": list(materials), "properties": [], "profiles": [],
        "prestress": [], "warnings": warns, "case": "", "group": "",
    }
    if not tdefs and not pentries:
        return empty
    if not pentries:
        warns.append(
            f"模型含 {len(tdefs)} 条钢束几何（TendonDef）但没有阶段预应力束，"
            "未导出 *TDN-*（避免把辅助几何误作已张拉钢束）")
        return empty
    if not tdefs:
        warns.append(
            f"模型含 {len(pentries)} 条阶段预应力束但没有 TendonDef 线形/属性，"
            "无法写 *TDN-PROPERTY/*TDN-PROFILE，未导出钢束")
        return empty
    ctx = canonical.get("prestress_context") or {}
    lifecycle = list(ctx.get("lifecycle_stage_ids") or [])
    if lifecycle:
        warns.append(
            "模型含阶段预应力放张/重新激活生命周期，当前 MCT 导出只支持恒定张拉，"
            "未导出钢束")
        return empty
    stage_count = ctx.get("stage_count")
    if stage_count is None:
        stage_count = len({int(p.get("stage", 0) or 0)
                           for p in pentries if isinstance(p, dict)})
    try:
        stage_count = int(stage_count)
    except (TypeError, ValueError):
        stage_count = 0
    if stage_count > 1:
        warns.append(
            f"模型含 {stage_count} 个施工阶段，当前 MCT 钢束导出只支持单阶段恒定静拉，"
            "未导出钢束")
        return empty

    node_by_id = {int(n["id"]): n for n in nodes}
    elem_by_id = {int(e["id"]): e for e in elems}
    tendon_by_key: dict[tuple[int, int], dict[str, Any]] = {}
    tendon_by_id: dict[str, dict[str, Any]] = {}
    for idx, td in enumerate(tdefs, start=1):
        if not isinstance(td, dict):
            warns.append(f"TendonDef 条目 #{idx} 格式非法，未导出")
            continue
        name = str(td.get("id", "") or "").strip()
        try:
            st = int(td.get("stage", 0) or 0)
            od = int(td.get("ordinal", 0) or 0)
        except (TypeError, ValueError):
            st = od = 0
        if not name or st <= 0 or od <= 0:
            continue
        key = (st, od)
        if key in tendon_by_key or name in tendon_by_id:
            warns.append(f"TendonDef {name} 的 id 或 (stage,ordinal) 重复，仅保留首条")
            continue
        tendon_by_key[key] = td
        tendon_by_id[name] = td

    mats_export = [dict(m) for m in materials]
    next_mat_id = max((int(m.get("id", 0)) for m in mats_export), default=0) + 1

    def resolve_material(ep: float) -> int:
        nonlocal next_mat_id
        for m in mats_export:
            try:
                m_e = float(m.get("elastic_modulus", 0))
            except (TypeError, ValueError):
                continue
            if (math.isfinite(m_e)
                    and abs(m_e - ep) <= max(1e-6, 1e-9 * max(abs(m_e), abs(ep)))):
                return int(m["id"])
        mid = next_mat_id
        next_mat_id += 1
        mats_export.append({
            "id": mid, "name": f"TDNMAT{mid}", "elastic_modulus": ep,
            "poisson_ratio": 0.3, "thermal_expansion": 1.2e-5,
            "density": 7850.0,
        })
        warns.append(
            f"MCT 钢束导出：canonical 无 E={ep:g} Pa 腱材，已添加只被"
            f" *TDN-PROPERTY 引用的 MCT 材料 {mid}")
        return mid

    props: list[dict[str, Any]] = []
    prop_by_key: dict[tuple[int, float, float], str] = {}
    profiles: list[dict[str, Any]] = []
    rows: list[dict[str, Any]] = []
    exported_names: set[str] = set()
    referenced_td_ids: set[str] = set()
    zero_fpk: set[str] = set()
    for idx, ps in enumerate(pentries, start=1):
        if not isinstance(ps, dict):
            warns.append(f"阶段预应力条目 #{idx} 格式非法，未导出")
            continue
        try:
            st = int(ps.get("stage", 0) or 0)
            od = int(ps.get("ordinal", 0) or 0)
        except (TypeError, ValueError):
            warns.append(f"阶段预应力条目 #{idx} 的 stage/ordinal 非法，未导出")
            continue
        td = tendon_by_key.get((st, od))
        if td is None:
            warns.append(
                f"阶段 {st} 束 {od} 找不到匹配的 TendonDef（stage/ordinal），未导出")
            continue
        td_id = str(td.get("id", "") or "").strip()
        referenced_td_ids.add(td_id)
        norm, reason = _mct_tendon_straight_export(
            td, ps, node_by_id, elem_by_id, ets)
        if norm is None:
            warns.append(
                f"钢束 {td_id or '?'}（阶段 {st} 束 {od}）：{reason}，未导出")
            continue
        if norm["name"] in exported_names:
            warns.append(f"钢束 {norm['name']} 重名，仅首条导出")
            continue
        mat_id = resolve_material(norm["Ep"])
        pkey = (mat_id, round(norm["Ap"], 15), round(norm["fpk"], 6))
        pname = prop_by_key.get(pkey)
        if pname is None:
            pname = f"TDNPROP{len(props) + 1}"
            prop_by_key[pkey] = pname
            props.append({
                "name": pname, "mat": mat_id, "area": norm["Ap"],
                "fpk": norm["fpk"],
            })
            if norm["fpk"] <= 0.0:
                zero_fpk.add(pname)
        profiles.append({
            "name": norm["name"], "prop": pname, "elems": norm["elems"],
            "points": norm["points"],
        })
        rows.append({
            "name": norm["name"], "mode": "FORCE", "jacking": "BOTH",
            "value": norm["P"], "igrouting": 1, "group": "",
        })
        exported_names.add(norm["name"])

    unused = [
        str(t.get("id", "")) for t in tdefs
        if isinstance(t, dict) and str(t.get("id", "")) not in referenced_td_ids
    ]
    if unused:
        sample = "、".join(unused[:6]) + ("…" if len(unused) > 6 else "")
        warns.append(
            f"模型另有 {len(unused)} 条 TendonDef 未对应任何阶段预应力束"
            f"（{sample}），未导出")
    if zero_fpk:
        warns.append(
            "MCT 钢束属性 " + "、".join(sorted(zero_fpk))
            + " 的 fpk=0（US/FPK 写 0）；回读 PSC 表时按缺省口径提示")
    if not rows:
        empty["warnings"] = warns
        return empty
    ps_case = _mct_unique_name("PS", reserved_cases)
    ps_group = _mct_unique_name("PSG", reserved_groups)
    for row in rows:
        row["group"] = ps_group
    warns.append(
        f"钢束预应力已写入荷载工况 {ps_case} / 荷载组 {ps_group}"
        f"（{len(rows)} 束，*TDN-PRESTRESS FORCE/JACKING=BOTH；"
        "属性 TYPE=INTERNAL/LT=POST、FF/WF/ASB/ASE/RC=0）")
    return {
        "materials": sorted(mats_export, key=lambda m: int(m.get("id", 0))),
        "properties": props, "profiles": profiles, "prestress": rows,
        "warnings": warns, "case": ps_case, "group": ps_group,
    }


def write_mct_from_canonical(canonical: dict[str, Any],
                             path: str | os.PathLike[str], *,
                             load_case: str = "DL",
                             include_selfweight: bool = False,
                             warnings: Iterable[str] = ()) -> list[str]:
    """canonical dict → MCT 文本。``export_formats.write_midas_file`` 走这里。"""
    warns = list(warnings)
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)

    mats = canonical["materials"]
    secs = canonical["real_constants"]
    nodes = canonical["nodes"]
    elems = canonical["elements"]
    ets = {t["id"]: t for t in canonical["element_types"]}
    node_ids = {int(n["id"]) for n in nodes}
    cl = canonical["loads"]["cloads"]
    elem_loads_in = canonical["loads"].get("element_loads") or []
    elem_kind = {
        int(e["id"]): str(ets.get(e.get("element_type_id"), {}).get("kind", ""))
        for e in elems
    }
    beam_loads: list[tuple[int, str, float, float]] = []
    for idx, el in enumerate(elem_loads_in, start=1):
        try:
            eid = int(el["elem"])
            direction = str(el["dir"]).strip().upper()
            q1, q2 = float(el["q1"]), float(el["q2"])
        except (KeyError, TypeError, ValueError) as exc:
            warns.append(f"单元分布荷载条目 #{idx} 格式非法，未导出：{el!r}（{exc}）")
            continue
        if eid not in elem_kind:
            warns.append(f"单元分布荷载条目 #{idx} 引用了不存在的单元 {eid}，未导出")
            continue
        if elem_kind[eid] != "BEAM3D":
            warns.append(
                f"单元分布荷载条目 #{idx} 指向 {elem_kind[eid] or '未知类型'} 单元 {eid}："
                "Midas *BEAMLOAD 仅导出 BEAM 单元，未导出")
            continue
        if direction not in ("GX", "GY", "GZ", "LX", "LY", "LZ"):
            warns.append(f"单元分布荷载条目 #{idx} 方向 {direction!r} 非法，未导出")
            continue
        if not math.isfinite(q1) or not math.isfinite(q2):
            warns.append(f"单元分布荷载条目 #{idx} q1/q2 非有限，未导出：{q1}, {q2}")
            continue
        if q1 == 0.0 and q2 == 0.0:
            continue
        beam_loads.append((eid, direction, q1, q2))

    uniform_global: float | None = None
    raw_uniform = canonical["loads"].get("uniform_temperature")
    if raw_uniform is not None:
        try:
            v = float(raw_uniform)
            if math.isfinite(v):
                uniform_global = v
            else:
                warns.append(f"均匀温度 {raw_uniform!r} 非有限，未导出")
        except (TypeError, ValueError):
            warns.append(f"均匀温度 {raw_uniform!r} 非法，未导出")

    elem_uniform: dict[int, float] = {}
    grad_by_elem: dict[int, tuple[float, float]] = {}
    for idx, t in enumerate(canonical["loads"].get("element_temperatures") or [],
                            start=1):
        try:
            eid = int(t["elem"])
            kind = str(t["kind"]).strip().upper()
            dt = float(t["dT"])
            h = float(t.get("h", 0.0))
        except (KeyError, TypeError, ValueError) as exc:
            warns.append(f"单元温度条目 #{idx} 格式非法，未导出：{t!r}（{exc}）")
            continue
        if eid not in elem_kind:
            warns.append(f"单元温度条目 #{idx} 引用了不存在的单元 {eid}，未导出")
            continue
        if kind not in ("UNIFORM", "GRADIENT"):
            warns.append(f"单元温度条目 #{idx} kind={kind!r} 非法，未导出")
            continue
        if not math.isfinite(dt) or not math.isfinite(h):
            warns.append(f"单元温度条目 #{idx} dT/h 非有限，未导出")
            continue
        if kind == "UNIFORM":
            if elem_kind[eid] not in ("BEAM3D", "TRUSS3D", "CABLE3D"):
                warns.append(f"单元 {eid}（{elem_kind[eid]}）不支持 *ELTEMPER，未导出")
                continue
            elem_uniform[eid] = elem_uniform.get(eid, 0.0) + dt
        else:
            if elem_kind[eid] != "BEAM3D":
                warns.append(
                    f"单元 {eid}（{elem_kind[eid]}）不是 BEAM，梯度温度未导出")
                continue
            if h <= 0.0:
                warns.append(
                    f"单元 {eid} 梯度温度缺少梁高 H（*R H= / *EN H=），未导出 *THERGRAD")
                continue
            if eid in grad_by_elem:
                old_dt, old_h = grad_by_elem[eid]
                if abs(old_h - h) > 1e-9 * max(1.0, abs(old_h), abs(h)):
                    warns.append(
                        f"单元 {eid} 多条梯度温度梁高不一致（{old_h:g} vs {h:g}），"
                        "仅导出首条")
                    continue
                grad_by_elem[eid] = (old_dt + dt, old_h)
            else:
                grad_by_elem[eid] = (dt, h)

    emit_systemper = False
    eltemper_lines: list[tuple[int, float]] = []
    if elem_uniform:
        base = uniform_global if uniform_global is not None else 0.0
        for eid in sorted(elem_kind):
            if elem_kind[eid] not in ("BEAM3D", "TRUSS3D", "CABLE3D"):
                continue
            total = base + elem_uniform.get(eid, 0.0)
            if total != 0.0:
                eltemper_lines.append((eid, total))
    elif uniform_global is not None:
        emit_systemper = True
    thergrad_lines = [
        (eid, dt, h) for eid, (dt, h) in sorted(grad_by_elem.items())
        if dt != 0.0
    ]
    has_temp = emit_systemper or bool(eltemper_lines) or bool(thergrad_lines)
    temp_case = "TEMP" if load_case != "TEMP" else "TEMP_T"
    zero_constraint_lines, spdisp_rows, w_bc_mct = _mct_rigid_boundaries(
        canonical)
    warns.extend(w_bc_mct)
    has_spdisp = bool(spdisp_rows)
    has_static = bool(cl or beam_loads or include_selfweight or has_spdisp)
    reserved_cases: set[str] = set()
    if has_static:
        reserved_cases.add(load_case)
    if has_temp:
        reserved_cases.add(temp_case)
    reserved_groups: set[str] = set()
    if beam_loads:
        reserved_groups.add(load_case)
    if has_temp:
        reserved_groups.add(temp_case)
    tdn_export = _mct_tendon_export(
        canonical, nodes, elems, ets, mats, reserved_cases, reserved_groups)
    mats_for_mct = tdn_export["materials"]
    tdn_props = tdn_export["properties"]
    tdn_profiles = tdn_export["profiles"]
    tdn_rows = tdn_export["prestress"]
    has_tdn = bool(tdn_rows)
    ps_case = tdn_export["case"]
    ps_group = tdn_export["group"]
    warns.extend(tdn_export["warnings"])

    elem_by_id = {int(e["id"]): e for e in elems}
    offset_rows: list[dict[str, Any]] = []
    drop_nodes: set[int] = set()
    elem_revert: dict[int, tuple[int, int]] = {}
    seen_off_eids: set[int] = set()
    for idx, off in enumerate(canonical.get("beam_offsets") or [], start=1):
        try:
            eid = int(off["elem"])
            typ = str(off["type"]).strip().upper()
            orig_n1, orig_n2 = int(off["orig_n1"]), int(off["orig_n2"])
            raw1, raw2 = off.get("offset_n1"), off.get("offset_n2")
            off_n1 = int(raw1) if raw1 is not None else None
            off_n2 = int(raw2) if raw2 is not None else None
            group = str(off.get("group") or "").strip()
            vi = [float(x) for x in off["vi"]]
            vj = [float(x) for x in off["vj"]]
            di, dj = off.get("di"), off.get("dj")
        except (KeyError, TypeError, ValueError):
            warns.append(f"*OFFSET 条目 #{idx} 格式非法，未导出：{off!r}")
            continue
        if (typ not in ("GLOBAL", "ELEMENT", "LOCAL")
                or len(vi) != 3 or len(vj) != 3
                or not all(math.isfinite(v) for v in vi + vj)
                or any(ch in group for ch in ",\r\n")):
            warns.append(f"*OFFSET 条目 #{idx} 类型/向量/组名非法，未导出")
            continue
        if eid not in elem_by_id or eid in seen_off_eids:
            warns.append(f"*OFFSET 条目 #{idx} 单元 {eid} 不存在或重复，未导出")
            continue
        nz_i = math.sqrt(sum(v * v for v in vi)) > 1e-12
        nz_j = math.sqrt(sum(v * v for v in vj)) > 1e-12
        if (nz_i != (off_n1 is not None) or nz_j != (off_n2 is not None)
                or (not nz_i and not nz_j)):
            warns.append(f"*OFFSET 条目 #{idx} 单元 {eid} 偏移端点标记不一致，未导出")
            continue
        if (orig_n1 not in node_ids or orig_n2 not in node_ids
                or orig_n1 == orig_n2
                or any(n is not None and n not in node_ids for n in (off_n1, off_n2))):
            warns.append(f"*OFFSET 条目 #{idx} 单元 {eid} 原始/偏移节点缺失，未导出")
            continue
        if (off_n1 is not None and off_n1 in (orig_n1, orig_n2)) or (
                off_n2 is not None and off_n2 in (orig_n1, orig_n2)) or (
                off_n1 is not None and off_n1 == off_n2):
            warns.append(f"*OFFSET 条目 #{idx} 单元 {eid} 偏移节点与原始节点重合，未导出")
            continue
        if typ in ("ELEMENT", "LOCAL"):
            try:
                di_f, dj_f = float(di), float(dj)
            except (TypeError, ValueError):
                di_f = dj_f = math.nan
            if (not math.isfinite(di_f) or not math.isfinite(dj_f)
                    or di_f < 0.0 or dj_f < 0.0):
                warns.append(f"*OFFSET 条目 #{idx} 单元 {eid} 标量偏移非法，未导出")
                continue
            if (di_f > 1e-12) != nz_i or (dj_f > 1e-12) != nz_j:
                warns.append(
                    f"*OFFSET 条目 #{idx} 单元 {eid} 标量与偏移端点标记不一致，未导出")
                continue
        own = elem_by_id[eid]
        cur_n1 = off_n1 if off_n1 is not None else orig_n1
        cur_n2 = off_n2 if off_n2 is not None else orig_n2
        if int(own["start_node"]) != cur_n1 or int(own["end_node"]) != cur_n2:
            warns.append(f"*OFFSET 条目 #{idx} 单元 {eid} 当前端点与元数据不一致，未导出")
            continue
        slaves = {n for n in (off_n1, off_n2) if n is not None}
        conflict = any(
            int(e2["id"]) != eid
            and (int(e2["start_node"]) in slaves or int(e2["end_node"]) in slaves)
            for e2 in elems)
        if not conflict:
            conflict = any(int(b["node_id"]) in slaves
                           for b in canonical.get("boundary_conditions") or [])
        if not conflict:
            conflict = any(int(b["node_id"]) in slaves
                           for b in canonical.get("spring_boundaries") or [])
        if not conflict:
            conflict = any(int(ld["node_id"]) in slaves for ld in cl)
        if not conflict:
            conflict = any(
                int(lk["node_i"]) in slaves or int(lk["node_j"]) in slaves
                for lk in canonical.get("elastic_links") or [])
        if not conflict:
            conflict = any(int(m["node_id"]) in slaves
                           for m in canonical.get("nodal_masses") or [])
        if not conflict:
            conflict = any(
                int(rl["master"]) in slaves
                or any(int(s) in slaves for s in rl.get("slaves") or [])
                for rl in canonical.get("rigid_links") or [])
        if not conflict:
            for st in canonical.get("stages") or []:
                if any(int(ld["node"]) in slaves for ld in st.get("loads") or []):
                    conflict = True
                    break
                if any(int(b["node"]) in slaves for b in (
                        list(st.get("removed_boundaries") or [])
                        + list(st.get("added_boundaries") or []))):
                    conflict = True
                    break
        if conflict:
            warns.append(
                f"*OFFSET 条目 #{idx} 单元 {eid} 的偏移节点仍被其他数据引用，未导出")
            continue
        seen_off_eids.add(eid)
        elem_revert[eid] = (orig_n1, orig_n2)
        drop_nodes.update(slaves)
        offset_rows.append({
            "elem": eid, "type": typ, "group": group,
            "orig_n1": orig_n1, "orig_n2": orig_n2,
            "offset_n1": off_n1, "offset_n2": off_n2,
            "vi": vi, "vj": vj,
            "di": float(di) if typ in ("ELEMENT", "LOCAL") else None,
            "dj": float(dj) if typ in ("ELEMENT", "LOCAL") else None,
        })
    nodes_mct = ([n for n in nodes if int(n["id"]) not in drop_nodes]
                 if drop_nodes else nodes)
    elems_mct: list[dict[str, Any]] = []
    for e in elems:
        eid = int(e["id"])
        if eid in elem_revert:
            e2 = dict(e)
            e2["start_node"], e2["end_node"] = elem_revert[eid]
            elems_mct.append(e2)
        else:
            elems_mct.append(e)

    has_prestress_input = (
        bool(canonical.get("tendons"))
        or bool(canonical["loads"].get("prestress"))
        or any(bool(s.get("has_prestress"))
               for s in (canonical.get("stages") or []))
    )
    stage_payload, stage_skip_reason = _mct_stage_export(
        canonical, elem_kind=elem_kind, has_temp=has_temp,
        has_spdisp=has_spdisp, has_prestress=has_prestress_input,
        include_selfweight=include_selfweight,
        has_offsets=bool(offset_rows))
    if stage_skip_reason:
        warns.append(
            f"MCT 未写 *STAGE（{stage_skip_reason}）："
            f"{len(canonical.get('stages') or [])} 个施工阶段的荷载继续按"
            "静态单工况汇总导出")

    L: list[str] = []
    A = L.append
    A("*VERSION")
    A("8.8.5")
    A("*UNIT")
    A("N, M")
    A("*STRUCTYPE")
    A(f"0, 0, {_num(GRAVITY)}, 0, NO, NO")

    # ---- 材料：头 10 字段 + DATA1（2, ELAST, POISN, THERMAL, DEN, MASS）
    # DEN 是**容重**（N/m³），不是质量密度；ModelSpec3D 存的是 kg/m³。
    A("*MATERIAL")
    A("; iMAT, TYPE, MNAME, SPHEAT, HEATCO, PLAST, TUNIT, bMASS, DAMPRATIO,"
      " [DATA1]")
    A("; [DATA1] = 2, ELAST, POISN, THERMAL, DEN(容重 N/m^3), MASS")
    for m in mats_for_mct:
        A(f"{m['id']}, USER, MAT{m['id']}, 0, 0, 0, 0, NO, 0, 2, "
          f"{_num(m['elastic_modulus'])}, {_num(m['poisson_ratio'])}, "
          f"{_num(m['thermal_expansion'])}, "
          f"{_num(m['density'] * GRAVITY)}, 0")

    # ---- 截面：VALUE 型四行块。第 2 行是全部刚度数据，跨版本最稳。
    # Asy/Asz 填 A 是**有意的**：本内核是 Euler-Bernoulli（不计剪切变形），
    # 而 MIDAS BEAM 是 Timoshenko。剪切面积给成全面积，MIDAS 侧才不会被剪切
    # 变形软化，两边才可比。
    A("*SECTION")
    A("; iSEC, TYPE, SNAME, OFFSET, bSD, bWE, SHAPE, BLT, D1..D8")
    A("; 2nd line: AREA, ASy, ASz, Ixx(扭转), Iyy(竖向弯曲), Izz(横向弯曲)")
    A("; 3rd line: CyP, CyM, CzP, CzM, QyB, QzB, PERI_OUT, PERI_IN, Cy, Cz")
    A("; 4th line: Y1..Y4, Z1..Z4, Zyy, Zzz")
    for r in secs:
        v = r["fields"]
        sid = r["id"]
        if r["kind"] == "BEAM3D":
            A(f"{sid}, VALUE, SEC{sid}, CC, 0, 0, 0, 0, 0, 0")
            A(f"{_num(v['AREA'])}, {_num(v['AREA'])}, {_num(v['AREA'])}, "
              f"{_num(v['IXX'])}, {_num(v['IYY'])}, {_num(v['IZZ'])}")
            # 上/下缘距离由截面模量反算（WT = Iyy/CzP、WY = Izz/CyP）。截面模量
            # 只用于应力输出，给 0 不影响刚度，但会让 MIDAS 侧的应力没意义。
            cyp = (v["IZZ"] / v["WY"]) if v.get("WY") else 0.0
            czp = (v["IYY"] / v["WT"]) if v.get("WT") else 0.0
            czm = (v["IYY"] / v["WB"]) if v.get("WB") else czp
            A(f"{_num(cyp)}, {_num(cyp)}, {_num(czp)}, {_num(czm)}, "
              "0, 0, 0, 0, 0, 0")
            A("0, 0, 0, 0, 0, 0, 0, 0, 0, 0")
        else:
            A(f"{sid}, VALUE, SEC{sid}, CC, 0, 0, 0, 0, 0, 0")
            A(f"{_num(v['A_TRUSS'])}, 0, 0, 0, 0, 0")
            A("0, 0, 0, 0, 0, 0, 0, 0, 0, 0")
            A("0, 0, 0, 0, 0, 0, 0, 0, 0, 0")

    A("*NODE")
    for n in nodes_mct:
        A(f"{n['id']}, {_num(n['x'])}, {_num(n['y'])}, {_num(n['z'])}")

    # ---- 单元：iEL, TYPE, iMAT, iPRO, iN1, iN2, ANGLE, iSUB, EXVAL
    A("*ELEMENT")
    for e in elems_mct:
        et = ets[e["element_type_id"]]
        kind = _KIND_TO_MIDAS.get(et["kind"], "BEAM")
        A(f"{e['id']}, {kind}, {et['material_id']}, {et['real_id']}, "
          f"{e['start_node']}, {e['end_node']}, 0, 0, 0")

    if stage_payload is not None:
        if stage_payload["groups"]:
            A("*GROUP")
            A("; NAME, NODE_LIST, ELEM_LIST, 0")
            for gname, gnodes, gelems in stage_payload["groups"]:
                A(f"{gname}, {_mct_elem_ranges(gnodes)}, "
                  f"{_mct_elem_ranges(gelems)}, 0")
        if stage_payload["bndr_groups"]:
            A("*BNDR-GROUP")
            for gname in stage_payload["bndr_groups"]:
                A(f"{gname}, 0")
        if stage_payload["constraints"]:
            A("*CONSTRAINT")
            for node, code, group in stage_payload["constraints"]:
                A(f"{node}, {code}, {group}")
    elif zero_constraint_lines:
        A("*CONSTRAINT")
        for node, code in zero_constraint_lines:
            A(f"{node}, {code}, ")

    rigid_rows: list[tuple[int, str, list[int], str]] = []
    from midas_link_transfer import rigid_dof_flags
    for idx, rl in enumerate(canonical.get("rigid_links") or [], start=1):
        try:
            master = int(rl["master"])
            raw_dof = str(rl["dof"]).replace(" ", "")
            flags = rigid_dof_flags(raw_dof)
            dof = "".join("1" if f else "0" for f in flags)
            slaves = [int(s) for s in rl["slaves"]]
            group = str(rl.get("group") or "").strip()
            if master <= 0 or master not in node_ids or not slaves:
                raise ValueError("主/从节点非法")
            if len(set(slaves)) != len(slaves) or master in slaves:
                raise ValueError("从节点重复或与主节点相同")
            if any(s <= 0 or s not in node_ids for s in slaves):
                raise ValueError("从节点不存在")
        except (KeyError, TypeError, ValueError) as exc:
            warns.append(
                f"*RIGIDLINK 条目 #{idx} 格式非法，未导出：{rl!r}（{exc}）")
            continue
        rigid_rows.append((master, dof, slaves, group))
    if rigid_rows:
        A("*RIGIDLINK")
        A("; M-NODE, DOF, S-NODE LIST, GROUP")
        for master, dof, slaves, group in rigid_rows:
            A(f"{master}, {dof}, {_mct_elem_ranges(slaves)}, {group}")

    if offset_rows:
        A("*OFFSET")
        A("; ELEM_LIST, GLOBAL, RGDXi, RGDYi, RGDZi, RGDXj, RGDYj, RGDZj, GROUP")
        A("; ELEM_LIST, ELEMENT, RGDi, RGDj, GROUP")
        for off in offset_rows:
            if off["type"] == "GLOBAL":
                row = (f"{off['elem']}, GLOBAL, "
                       + ", ".join(_num(v) for v in off["vi"] + off["vj"]))
            else:
                row = (f"{off['elem']}, {off['type']}, "
                       f"{_num(off['di'])}, {_num(off['dj'])}")
            if off["group"]:
                row += f", {off['group']}"
            A(row)
        warns.append(
            f"MCT *OFFSET：{len(offset_rows)} 个梁端刚域已还原原始节点/单元并写出")

    spring_by_node: dict[int, list[float]] = {}
    for sp in canonical.get("spring_boundaries", []):
        try:
            node = int(sp["node_id"])
            k = float(sp["stiffness"])
        except (KeyError, TypeError, ValueError):
            warns.append(f"弹性支承条目格式非法，未导出：{sp!r}")
            continue
        if not math.isfinite(k) or k <= 0.0:
            warns.append(f"节点 {node} 的弹性支承刚度 {k:g} 非法，未导出")
            continue
        vals = spring_by_node.setdefault(node, [0.0] * 6)
        for d in sp.get("dofs", []):
            di = int(d)
            if 1 <= di <= 6:
                vals[di - 1] += k
    if spring_by_node:
        A("*SPRING")
        A("; NODE, LINEAR, SDx, SDy, SDz, SRx, SRy, SRz, GROUP, FROMTYPE, EFFAREA, Kx, Ky, Kz")
        for node in sorted(spring_by_node):
            vals = spring_by_node[node]
            A(f"{node}, LINEAR, " + ", ".join(_num(v) for v in vals)
              + ", Default, 0, 0, 0, 0, 0")

    rel_map = {"N": 0, "VY": 1, "VZ": 2, "T": 3, "MY": 4, "MZ": 5}
    rel_by_elem: dict[int, dict[str, list[str]]] = {}
    for r in canonical.get("releases", []):
        try:
            eid = int(r["elem"])
        except (KeyError, TypeError, ValueError):
            warns.append(f"梁端释放条目格式非法，未导出：{r!r}")
            continue
        end_raw = str(r.get("end", "J")).upper()
        end = "I" if end_raw in ("I", "1") else "J"
        flags = rel_by_elem.setdefault(
            eid, {"I": ["0"] * 6, "J": ["0"] * 6})[end]
        for typ in r.get("types", []):
            key = str(typ).upper()
            if key in rel_map:
                flags[rel_map[key]] = "1"
            else:
                warns.append(f"单元 {eid} 的释放分量 {typ!r} 不支持，未导出")
    if rel_by_elem:
        A("*FRAME-RLS")
        A("; ELEM_LIST, FLAG-i, Fxi, Fyi, Fzi, Mxi, Myi, Mzi")
        A("; FLAG-j, Fxj, Fyj, Fzj, Mxj, Myj, Mzj, GROUP")
        for eid in sorted(rel_by_elem):
            fi = "".join(rel_by_elem[eid]["I"])
            fj = "".join(rel_by_elem[eid]["J"])
            if fi == "000000" and fj == "000000":
                continue
            A(f"{eid}, {fi}, 0, 0, 0, 0, 0, 0")
            A(f"   {fj}, 0, 0, 0, 0, 0, 0, BC")

    exact_link_rows: list[dict[str, Any]] = []
    for idx, lk in enumerate(canonical.get("mct_elastic_links") or [], start=1):
        try:
            ni, nj = int(lk["node_i"]), int(lk["node_j"])
            kind = str(lk["link"]).strip().upper()
            rigid = [bool(x) for x in lk["rigid"]]
            stiffness = [float(x) for x in lk["stiffness"]]
            raw_id = lk.get("link_id")
            link_id = None if raw_id is None else int(raw_id)
            dry = float(lk.get("dry") or 0.0)
            drz = float(lk.get("drz") or 0.0)
            group = str(lk.get("group") or "").strip()
        except (KeyError, TypeError, ValueError):
            warns.append(f"*ELASTICLINK 精确条目 #{idx} 格式非法，未导出：{lk!r}")
            continue
        if (ni == nj or ni not in node_ids or nj not in node_ids
                or kind not in ("GEN", "RIGID", "TENS", "COMP")
                or len(rigid) != 6 or len(stiffness) != 6
                or any(not math.isfinite(v) or v < 0.0 for v in stiffness)
                or any(not math.isfinite(v) for v in (dry, drz))
                or any(ch in group for ch in ",\r\n")
                or any(rigid[i] and stiffness[i] > 1e-12 for i in range(6))):
            warns.append(f"*ELASTICLINK 精确条目 #{idx} 节点/类型/刚度非法，未导出")
            continue
        if kind == "RIGID" and (not all(rigid) or any(v > 1e-12 for v in stiffness)):
            warns.append(f"*ELASTICLINK 精确条目 #{idx} RIGID 却非全刚零刚度，未导出")
            continue
        if kind in ("TENS", "COMP"):
            active = [i for i, v in enumerate(stiffness) if v > 1e-12]
            if (any(rigid) or len(active) != 1
                    or abs(dry) > 1e-12 or abs(drz) > 1e-12):
                warns.append(
                    f"*ELASTICLINK 精确条目 #{idx} {kind} 必须单自由度、"
                    "无 R_SD 刚性且 DR=0，未导出")
                continue
        exact_link_rows.append({
            "link_id": link_id, "node_i": ni, "node_j": nj, "link": kind,
            "rigid": rigid, "stiffness": stiffness,
            "dry": dry, "drz": drz, "group": group,
        })

    agg_in = (canonical.get("elastic_links_untagged")
              if "elastic_links_untagged" in canonical
              else canonical.get("elastic_links") or [])
    link_by_pair: dict[tuple[int, int], list[float]] = {}
    for idx, lk in enumerate(agg_in, start=1):
        try:
            n1, n2 = int(lk["node_i"]), int(lk["node_j"])
            raw = list(lk["stiffness"])
            if len(raw) != 6:
                raise ValueError("stiffness 需要 6 项")
            vals = [float(v) for v in raw]
        except (KeyError, TypeError, ValueError) as exc:
            warns.append(f"弹性连接条目 #{idx} 格式非法，未导出：{lk!r}（{exc}）")
            continue
        if n1 == n2 or n1 not in node_ids or n2 not in node_ids:
            warns.append(f"弹性连接条目 #{idx} 节点 {n1}/{n2} 非法，未导出")
            continue
        if any(not math.isfinite(v) or v < 0.0 for v in vals):
            warns.append(f"弹性连接条目 #{idx} 含负刚度或非有限值，未导出：{vals}")
            continue
        if not any(v > 0.0 for v in vals):
            continue
        pair = (n1, n2) if n1 < n2 else (n2, n1)
        acc = link_by_pair.setdefault(pair, [0.0] * 6)
        for k in range(6):
            acc[k] += vals[k]
    if exact_link_rows or link_by_pair:
        A("*ELASTICLINK")
        A("; iLINK, iNODE1, iNODE2, TYPE, ANGLE, R_SDx..R_SRz, SDx..SRz, "
          "bSHEAR, DRy, DRz, GROUP")
        used_link_ids: set[int] = set()
        next_link_id = max(
            [max((int(e["id"]) for e in elems), default=0)]
            + [r["link_id"] for r in exact_link_rows
               if r["link_id"] is not None and r["link_id"] > 0],
            default=0) + 1
        for row in exact_link_rows:
            lid = row["link_id"]
            if lid is None or lid <= 0 or lid in used_link_ids:
                lid = next_link_id
                next_link_id += 1
            used_link_ids.add(lid)
            if row["link"] in ("GEN", "TENS", "COMP"):
                rigid_txt = ", ".join(
                    "YES" if r else "NO" for r in row["rigid"])
                A(f"{lid}, {row['node_i']}, {row['node_j']}, {row['link']}, 0, "
                  f"{rigid_txt}, "
                  + ", ".join(_num(v) for v in row["stiffness"])
                  + f", NO, {_num(row['dry'])}, {_num(row['drz'])}, {row['group']}")
            else:
                A(f"{lid}, {row['node_i']}, {row['node_j']}, RIGID, 0, "
                  f"NO, {_num(row['dry'])}, {_num(row['drz'])}, {row['group']}")
        for n1, n2 in sorted(link_by_pair):
            vals = link_by_pair[(n1, n2)]
            while next_link_id in used_link_ids:
                next_link_id += 1
            A(f"{next_link_id}, {n1}, {n2}, GEN, 0, "
              "NO, NO, NO, NO, NO, NO, "
              + ", ".join(_num(v) for v in vals) + ", NO, 0, 0, ")
            used_link_ids.add(next_link_id)
            next_link_id += 1
        tc_n = sum(1 for r in exact_link_rows if r["link"] in ("TENS", "COMP"))
        if tc_n:
            warns.append(
                f"{tc_n} 条 Midas *ELASTICLINK TENS/COMP 单向连接已写入 MCT；"
                "ANSYS/Abaqus 当前不生成这些非线性连接")

    mass_by_node: dict[int, list[float]] = {}
    mass_keys = ("mX", "mY", "mZ", "rmX", "rmY", "rmZ")
    for idx, nm in enumerate(canonical.get("nodal_masses") or [], start=1):
        try:
            node = int(nm["node_id"])
            vals = [float(nm[k]) for k in mass_keys]
        except (KeyError, TypeError, ValueError) as exc:
            warns.append(f"节点质量条目 #{idx} 格式非法，未导出：{nm!r}（{exc}）")
            continue
        if node not in node_ids:
            warns.append(f"节点质量条目 #{idx} 引用了不存在的节点 {node}，未导出")
            continue
        if any(not math.isfinite(v) or v < 0.0 for v in vals):
            warns.append(f"节点质量条目 #{idx} 含负质量或非有限值，未导出：{vals}")
            continue
        if not any(v > 0.0 for v in vals):
            continue
        acc = mass_by_node.setdefault(node, [0.0] * 6)
        for k in range(6):
            acc[k] += vals[k]
    if mass_by_node:
        A("*NODALMASS")
        A("; NODE_LIST, mX, mY, mZ, rmX, rmY, rmZ")
        for node in sorted(mass_by_node):
            A(f"{node}, " + ", ".join(_num(v) for v in mass_by_node[node]))

    if stage_payload is not None:
        load_cases = stage_payload["load_cases"]
        if load_cases:
            A("*LOAD-GROUP")
            for lc in load_cases:
                A(lc["name"])
            A("*STLDCASE")
            A("; LCNAME, LCTYPE, DESC")
            for idx, lc in enumerate(load_cases, start=1):
                A(f"{lc['name']}, CS, BridgeStudio 施工阶段荷载组 {idx}")
            for lc in load_cases:
                A(f"*USE-STLD, {lc['name']}")
                if lc["cloads"]:
                    A("*CONLOAD")
                    A("; NODE, FX, FY, FZ, MX, MY, MZ, GROUP")
                    for node, vals in lc["cloads"]:
                        A(f"{node}, " + ", ".join(_num(v) for v in vals)
                          + f", {lc['name']}")
                if lc["beam_loads"]:
                    A("*BEAMLOAD")
                    A("; ELEM, BEAM, UNILOAD, DIR, bPROJ, ..., Q1, Q2, GROUP")
                    for eids, direction, q1, q2 in lc["beam_loads"]:
                        A(f"{_mct_elem_ranges(eids)}, BEAM, UNILOAD, {direction}, "
                          "NO, NO, LY, , , , "
                          f"0, {_num(q1)}, 1, {_num(q2)}, 0, 0, 0, 0, "
                          f"{lc['name']}, NO, 0, 0, NO,")
        A("*STAGE")
        A("; NAME=NAME, DURATION, bSAVESTAGE, bSAVESTEP, bLOADSTEP, MAXSTEP")
        for st in stage_payload["stages"]:
            A(f"  NAME={st['name']}, 0, YES, YES, NO, 5")
            if st["aelem"]:
                A(f"  AELEM={st['aelem']}, 0")
            if st["delem"]:
                A(f"  DELEM={st['delem']}, 0")
            if st["abndr"]:
                A("  ABNDR=" + ", ".join(f"{g}, DEFORMED"
                                         for g in st["abndr"]))
            if st["dbndr"]:
                A("  DBNDR=" + ", ".join(st["dbndr"]))
            if st["aload"]:
                A("  ALOAD=" + ", ".join(f"{g}, FIRST"
                                         for g in st["aload"]))
        if not include_selfweight:
            warns.append(
                "未写 *SELFWEIGHT：阶段荷载已按 *STAGE 荷载组写出；"
                "若恒载已包含在阶段荷载中，再叠加自重会双计。")
        warns.append(
            f"MCT *STAGE：{len(stage_payload['stages'])} 个施工阶段已写出"
            f"（{len(stage_payload['groups'])} 个结构组、"
            f"{len(stage_payload['bndr_groups'])} 个边界组、"
            f"{len(stage_payload['load_cases'])} 个阶段荷载组）")
        A("*ENDDATA")
        p.write_text("\n".join(L) + "\n", encoding="utf-8", newline="\n")
        return warns

    # ---- 荷载：没有 *STLDCASE + *USE-STLD，*CONLOAD 会被 MIDAS 静默忽略
    if beam_loads or has_temp or has_tdn:
        groups: list[str] = []
        if beam_loads:
            groups.append(load_case)
        if has_temp and temp_case not in groups:
            groups.append(temp_case)
        if has_tdn and ps_group not in groups:
            groups.append(ps_group)
        if groups:
            A("*LOAD-GROUP")
            for g in groups:
                A(g)
    if has_static or has_temp or has_tdn:
        A("*STLDCASE")
        A("; LCNAME, LCTYPE, DESC")
        if has_static:
            A(f"{load_case}, D, BridgeStudio 导出的荷载工况")
        if has_temp:
            A(f"{temp_case}, T, 温度荷载（最终温度；初始温度 0）")
        if has_tdn:
            A(f"{ps_case}, USER, Midas tendon prestress")
    if has_static:
        A(f"*USE-STLD, {load_case}")
        if cl:
            warns.append(
                f"节点力已写入荷载工况 {load_case}（{len(cl)} 条）。"
                "MIDAS 侧需确认该工况参与分析。")
            A("*CONLOAD")
            A("; NODE, FX, FY, FZ, MX, MY, MZ, GROUP")
            for ld in cl:
                comps = ["0", "0", "0", "0", "0", "0"]
                d = int(ld["dof"])
                if 1 <= d <= 6:
                    comps[d - 1] = _num(ld["value"])
                A(f"{ld['node_id']}, " + ", ".join(comps) + ", ")
        if beam_loads:
            warns.append(
                f"梁分布荷载已写入荷载工况 {load_case}（{len(beam_loads)} 条 *BEAMLOAD）。"
                "MIDAS 侧需确认该工况参与分析。")
            A("*BEAMLOAD")
            A("; ELEM, BEAM, UNILOAD, DIR, bPROJ, ..., Q1, Q2, GROUP")
            for eid, direction, q1, q2 in beam_loads:
                A(f"{eid}, BEAM, UNILOAD, {direction}, NO, NO, LY, , , , "
                  f"0, {_num(q1)}, 1, {_num(q2)}, 0, 0, 0, 0, {load_case}, NO, 0, 0, NO,")
        if include_selfweight:
            A("*SELFWEIGHT")
            A("; X, Y, Z, GROUP")
            A("0, 0, -1, ")
        elif cl or beam_loads:
            what = ("节点力与梁分布荷载" if cl and beam_loads
                    else "节点力" if cl else "梁分布荷载")
            warns.append(
                f"未写 *SELFWEIGHT：模型已含{what}，再加重力会双计。"
                "若要在 MIDAS 里用自重，请删掉相应重力分量或梁载。")
        if spdisp_rows:
            A("*SPDISP")
            A("; NODE_LIST, FLAG, Dx, Dy, Dz, Rx, Ry, Rz, GROUP")
            sp_group = load_case if beam_loads else ""
            for node, flag, vals in spdisp_rows:
                A(f"{node}, {flag}, "
                  + ", ".join(_num(v) for v in vals) + f", {sp_group}")
            warns.append(
                f"{len(spdisp_rows)} 个节点的支座强制位移写入 *SPDISP"
                f"（荷载工况 {load_case}）")
    if has_temp:
        A(f"*USE-STLD, {temp_case}")
        if emit_systemper and uniform_global is not None:
            A(f"*SYSTEMPER, {_num(uniform_global)}, {temp_case}")
        if eltemper_lines:
            A("*ELTEMPER")
            A("; ELEM, TEMPER, GROUP")
            for eid, temp in eltemper_lines:
                A(f"{eid}, {_num(temp)}, {temp_case}")
        if thergrad_lines:
            A("*THERGRAD")
            A("; ELEM, iETYP, TZ, bUSEHZ, HZ, TY, bUSEHY, HY, GROUP")
            for eid, tz, h in thergrad_lines:
                A(f"{eid}, 1, {_num(tz)}, NO, {_num(h)}, 0, NO, 0, {temp_case}")

    if has_tdn:
        A("*TDN-PROPERTY")
        A("; NAME, TYPE, MATL, AREA, DIA, RM, RC, FF, WF, US, YS, LT, ASB, ASE,"
          " bBONDED, ALPHA, bOSRF, FT, LR, FPK, ACHANGE, bRELAX, TDMFNAME,"
          " WobbleType, AngleDisp")
        for prop in tdn_props:
            A(f"{prop['name']}, INTERNAL, {prop['mat']}, {_num(prop['area'])},"
              f" 0, 0, 0, 0, 0, {_num(prop['fpk'])}, 0, POST, 0, 0, YES, 0,"
              f" , , , {_num(prop['fpk'])}, 0, YES, 0, 0, 0")
        A("*TDN-PROFILE")
        A("; NAME=NAME, TDN-PROPERTY, ELEM_LIST, BEGIN, END, CURVE, INPUT")
        for pr in tdn_profiles:
            A(f"NAME={pr['name']}, {pr['prop']}, {_mct_elem_ranges(pr['elems'])},"
              " 0, 0, SPLINE, 3D")
            A("     , USER, 0, 0, NO, , 0, 0")
            A("     STRAIGHT, 0, 0, 0, X, 0, 0")
            A("     0, YES, Y, 0")
            for x, y, z in pr["points"]:
                A(f"     {_num(x)}, {_num(y)}, {_num(z)}, NO, 0, 0, 0")
        A(f"*USE-STLD, {ps_case}")
        A("*TDN-PRESTRESS")
        A("; TDN-NAME, FORCE/STRESS, JACKING, BEGIN, END, iGROUTING, GROUP")
        for row in tdn_rows:
            A(f"{row['name']}, {row['mode']}, {row['jacking']},"
              f" {_num(row['value'])}, {_num(row['value'])}, 1, {row['group']}")

    A("*ENDDATA")
    p.write_text("\n".join(L) + "\n", encoding="utf-8", newline="\n")
    return warns


