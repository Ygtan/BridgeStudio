"""JTG D60-2015 竖向日照温度梯度：前处理共用预设、截面宽度剖面与写回助手。

规范口径（JTG D60-2015 §4.3.12）：
  * 顶面（不含铺装层）温度 T1；表面下 100 mm 处温度 T2；深度 A_std 处降为 0；
  * 混凝土上部结构：H>=400 mm 时 A_std=300 mm；H<400 mm 时 A_std=H-100 mm；
    带混凝土桥面板的钢结构：A_std=300 mm；
  * 竖向日照反温差 = 正温差 × (-0.5)。

注意程序/内核字段命名：
  TempProfileDef.A / TempProfile3D.A = T2 所在深度（规范为 0.10 m）；
  TempProfileDef.B / TempProfile3D.B = 温度归零深度（即规范 A_std）。
"""
from __future__ import annotations

import math
from typing import Any, Iterable

T2_DEPTH_M = 0.10
ZERO_DEPTH_DEEP_M = 0.30
DEEP_BEAM_THRESHOLD_M = 0.40

#: JTG D60-2015 表 4.3.12-3（℃），T1/T2 均指结构性桥面板表面（不含铺装）。
JTG_D60_PRESETS: dict[str, dict[str, Any]] = {
    "cement_concrete": {"label": "水泥混凝土铺装", "T1": 25.0, "T2": 6.7},
    "asphalt_50": {"label": "50 mm 沥青混凝土铺装", "T1": 20.0, "T2": 6.7},
    "asphalt_100": {"label": "100 mm 沥青混凝土铺装", "T1": 14.0, "T2": 5.5},
    "custom": {"label": "自定义 T1/T2", "T1": 14.0, "T2": 5.5},
}


def jtg_d60_profile_values(
    height: float,
    *,
    paving: str = "asphalt_100",
    reverse: bool = False,
    structure_type: str = "concrete",
    T1: float | None = None,
    T2: float | None = None,
    A: float | None = None,
    B: float | None = None,
    H: float | None = None,
) -> dict[str, Any]:
    """按规范预设/自定义参数生成可直接写入 TempProfileDef 的字段。

    ``height`` 为受温度梯度作用的截面结构高度（m）；``H`` 为内核覆盖高度，
    未给时同 ``height``。``paving='custom'`` 时必须显式给 T1/T2，或者直接给
    覆盖值。``A``/``B`` 是本程序字段：A=T2 深度（默认 0.10），B=归零深度。
    """
    key = str(paving or "asphalt_100").strip().lower()
    if key not in JTG_D60_PRESETS:
        raise ValueError(f"未知铺装档位 {paving!r}；可选：{', '.join(JTG_D60_PRESETS)}")
    height = float(height)
    if not math.isfinite(height) or height <= 0.0:
        raise ValueError("温度梯度截面高度 H 必须为大于 0 的有限数")
    hp = height if H is None or float(H) == 0.0 else float(H)
    if not math.isfinite(hp) or hp <= 0.0:
        raise ValueError("内核覆盖高度 H 必须为大于 0 的有限数")

    preset = JTG_D60_PRESETS[key]
    t1 = float(preset["T1"] if T1 is None else T1)
    t2 = float(preset["T2"] if T2 is None else T2)
    if not (math.isfinite(t1) and math.isfinite(t2)):
        raise ValueError("T1/T2 必须为有限数")
    if key == "custom" and (T1 is None or T2 is None):
        # custom 允许用模板默认值（14/5.5）起步；此处不强制报错，UI 会显示两框。
        pass

    st = str(structure_type or "concrete").strip().lower()
    if st not in ("concrete", "steel_concrete"):
        raise ValueError("structure_type 只能是 concrete 或 steel_concrete")
    a_t2 = T2_DEPTH_M if A is None else float(A)
    if B is None:
        b_zero = (ZERO_DEPTH_DEEP_M if (st == "steel_concrete"
                                       or height >= DEEP_BEAM_THRESHOLD_M)
                  else height - T2_DEPTH_M)
    else:
        b_zero = float(B)
        if b_zero == 0.0:
            b_zero = hp
    if not (math.isfinite(a_t2) and math.isfinite(b_zero)):
        raise ValueError("温度梯度控制深度 A/B 必须为有限数")
    if a_t2 <= 0.0:
        raise ValueError("T2 控制点深度 A 必须大于 0")
    if b_zero < a_t2:
        raise ValueError(f"归零深度 B={b_zero:g} 不能小于 T2 深度 A={a_t2:g}")
    if b_zero > hp + 1e-9:
        raise ValueError(f"归零深度 B={b_zero:g} 不能大于截面高度 H={hp:g}")

    if reverse:
        t1 *= -0.5
        t2 *= -0.5
    return {
        "T1": t1,
        "T2": t2,
        "A": a_t2,
        "B": b_zero,
        "H": hp,
        "paving": key,
        "paving_label": preset["label"],
        "reverse": bool(reverse),
        "structure_type": st,
    }


def profile_points(values: dict[str, Any]) -> list[tuple[float, float]]:
    """返回 (深度 z, 温度 T) 折线控制点，供预览和图例使用。"""
    H = float(values["H"])
    A = float(values["A"])
    B = float(values.get("B") or H)
    T1, T2 = float(values["T1"]), float(values["T2"])
    out = [(0.0, T1), (A, T2), (B, 0.0)]
    if H > B + 1e-12:
        out.append((H, 0.0))
    return out


def _effective_wall_dims(b: float, h: float, tw: float | None,
                         tf: float | None) -> tuple[float, float]:
    twv = float(tw) if tw is not None else max(0.01, b * 0.08)
    tfv = float(tf) if tf is not None else max(0.01, h * 0.10)
    if not (math.isfinite(twv) and math.isfinite(tfv) and twv > 0 and tfv > 0):
        raise ValueError("箱形/工形截面温度宽度剖面需要正的 tw/tf")
    if 2.0 * tfv >= h - 1e-12 or 2.0 * twv >= b - 1e-12:
        raise ValueError(
            f"截面壁厚不合法：需 2*tf<h 且 2*tw<b（当前 b={b:g}, h={h:g}, "
            f"tw={twv:g}, tf={tfv:g}）")
    return twv, tfv


def width_profile_for_shape(shape: str, b: float, h: float,
                            tw: float | None = None, tf: float | None = None,
                            *, n_circle: int = 96) -> list[tuple[float, float]]:
    """由常用截面形状生成 *TEMP_SECTION 的 (z, width) 控制点。

    相邻同 z 点表示宽度突变（顶板→腹板）。矩形可省 *TEMP_SECTION（内核
    用 A_sec/H 的等效矩形就是精确值，A_sec 是截面积）；本函数仍返回两点以便预览/校验。
    """
    sh = str(shape or "rectangular").strip().lower()
    b, h = float(b), float(h)
    if not (math.isfinite(b) and math.isfinite(h) and b > 0 and h > 0):
        raise ValueError("截面宽度 b 与高度 h 必须为正有限数")
    if sh == "rectangular":
        return [(0.0, b), (h, b)]
    if sh == "box":
        twv, tfv = _effective_wall_dims(b, h, tw, tf)
        return [(0.0, b), (tfv, b), (tfv, 2.0 * twv),
                (h - tfv, 2.0 * twv), (h - tfv, b), (h, b)]
    if sh == "i_beam":
        twv, tfv = _effective_wall_dims(b, h, tw, tf)
        return [(0.0, b), (tfv, b), (tfv, twv),
                (h - tfv, twv), (h - tfv, b), (h, b)]
    if sh == "circular":
        # 圆截面用分段宽度离散；温度梯度主要用于桥面板/梁，圆截面保留可用近似。
        r = h / 2.0
        n = max(16, int(n_circle))
        pts: list[tuple[float, float]] = []
        for i in range(n + 1):
            z = h * i / n
            val = max(0.0, r * r - (z - r) ** 2)
            pts.append((z, 2.0 * math.sqrt(val)))
        return pts
    raise ValueError(f"未知截面形状 {shape!r}")


def box_grillage_width_profile(B: float, h: float, tf: float, tw: float,
                               n_lines: int) -> list[tuple[float, float]]:
    """3D 箱梁梁格：单条纵梁的宽度剖面（全宽按 n_lines 均分）。"""
    n = int(n_lines)
    if n < 1:
        raise ValueError("n_lines 必须 >= 1")
    pts = width_profile_for_shape("box", float(B) / n, float(h), float(tw) / n,
                                  float(tf))
    return pts


def ids_to_selector(ids: Iterable[int]) -> str:
    """把单元号压缩成 1-3,5 形式（内核 parseElemRange3 使用）。"""
    vals = sorted({int(x) for x in ids})
    if not vals:
        return "ALL"
    parts: list[str] = []
    a = b = vals[0]
    for v in vals[1:]:
        if v == b + 1:
            b = v
        else:
            parts.append(str(a) if a == b else f"{a}-{b}")
            a = b = v
    parts.append(str(a) if a == b else f"{a}-{b}")
    return ",".join(parts)


def parse_2d_selector(selector: str | None) -> list[int]:
    """解析 2D 温度梯度单元选择符；AUTO/空值按 ALL 语义处理。"""
    raw = str(selector or "ALL").strip()
    if not raw or raw.upper() in ("AUTO", "BEAM_AUTO", "ALL"):
        return []
    ids: list[int] = []
    for part in raw.replace("，", ",").split(","):
        tok = part.strip()
        if not tok:
            raise ValueError(f"温度梯度单元选择符含空项：{selector!r}")
        if "-" in tok:
            a_s, b_s = tok.split("-", 1)
            try:
                a, b = int(a_s), int(b_s)
            except ValueError as exc:
                raise ValueError(f"温度梯度单元区间非法：{tok!r}") from exc
            if a <= 0 or b < a:
                raise ValueError(f"温度梯度单元区间非法：{tok!r}")
            ids.extend(range(a, b + 1))
        else:
            try:
                v = int(tok)
            except ValueError as exc:
                raise ValueError(f"温度梯度单元号非法：{tok!r}") from exc
            if v <= 0:
                raise ValueError(f"温度梯度单元号必须为正：{tok!r}")
            ids.append(v)
    return sorted(set(ids))


def normalize_2d_selector(selector: str | None) -> str:
    """把 2D 温度梯度选择符规范成内核可读的 ALL 或 1-3,5。"""
    ids = parse_2d_selector(selector)
    return ids_to_selector(ids) if ids else "ALL"


def default_3d_element_selector(model: Any) -> str:
    """3D 默认选带温度宽度剖面的 BEAM（梁格纵梁）；否则全部 BEAM。"""
    etypes = {int(t.id): t for t in getattr(model, "etypes", []) or []}
    reals = {int(r.id): r for r in getattr(model, "reals", []) or []}
    beam_ids = [int(e.id) for e in (getattr(model, "elements", []) or [])
                if getattr(etypes.get(int(e.etype)), "kind", "") == "BEAM"]
    prof_ids = []
    for e in getattr(model, "elements", []) or []:
        et = etypes.get(int(e.etype))
        if et is None or et.kind != "BEAM":
            continue
        r = reals.get(int(et.real))
        if r is not None and getattr(r, "temp_section", None):
            prof_ids.append(int(e.id))
    return ids_to_selector(prof_ids or beam_ids)


def infer_section_height(model: Any) -> float:
    """从 2D BridgeSpec / 3D ModelSpec3D / ModelSpec 推断温度梯度截面高度。"""
    hs: list[float] = []
    for r in getattr(model, "reals", []) or []:
        if getattr(r, "temp_section", None):
            hs.append(max(float(pt.z) for pt in r.temp_section))
        elif float(getattr(r, "H", 0.0) or 0.0) > 0.0:
            hs.append(float(r.H))
    for t in getattr(model, "elem_types", []) or []:
        if getattr(getattr(t, "kind", ""), "value", getattr(t, "kind", "")) == "BEAM" \
                and float(getattr(t, "H", 0.0) or 0.0) > 0.0:
            hs.append(float(t.H))
    sec = getattr(model, "section", None)
    if sec is not None and float(getattr(sec, "h", 0.0) or 0.0) > 0.0:
        hs.append(float(sec.h))
    return max(hs) if hs else 0.0


def _material_alpha(model: Any, mat_id: int) -> float:
    mats = {int(m.id): m for m in getattr(model, "materials", []) or []}
    m = mats.get(int(mat_id))
    if m is None:
        return 1.0e-5
    al = float(getattr(m, "alpx", 0.0) or 0.0)
    if al > 0.0:
        return al
    grade = str(getattr(m, "grade", "") or "").upper()
    if grade.startswith("Q") or float(getattr(m, "E", 0.0) or 0.0) >= 1.0e11:
        return 1.2e-5
    return 1.0e-5


def _selected_stage_indices(stages: list[Any], target: str) -> list[int]:
    if not stages:
        return []
    t = str(target or "final").strip().lower()
    if t in ("final", "last", "最终", "末阶段"):
        return [len(stages) - 1]
    if t in ("all", "全部"):
        return list(range(len(stages)))
    if t in ("top", "顶层"):
        raise ValueError("阶段模型请选择 last/all 或阶段号；顶层温度梯度不参与阶段求解")
    try:
        wanted = [int(x) for x in t.replace("，", ",").split(",") if x.strip()]
    except ValueError as exc:
        raise ValueError(f"temperature profile stage target 非法：{target!r}") from exc
    by_id = {int(getattr(s, "id", i + 1)): i for i, s in enumerate(stages)}
    bad = [x for x in wanted if x not in by_id]
    if bad:
        raise ValueError(f"温度梯度目标阶段不存在：{bad}")
    return [by_id[x] for x in wanted]


def apply_profile_to_bridge_spec(spec: Any, values: dict[str, Any], *,
                                 elements: str = "ALL",
                                 target: str = "final") -> str:
    """把规范折线写入 2D BridgeSpec（普通模型写顶层，阶段模型写阶段）。

    ``target='all'`` 会为每个阶段各写一条，内核按阶段增量分别施加；若只是让
    永久温度作用跨阶段保留，选 ``final`` 或温度开始作用的那个阶段即可。
    """
    from bridge_spec import TempProfileDef

    tp = TempProfileDef(elements=normalize_2d_selector(elements),
                        T1=float(values["T1"]), T2=float(values["T2"]),
                        A=float(values["A"]), B=float(values["B"]),
                        H=float(values["H"]))
    stages = list(getattr(spec, "stages", []) or [])
    spec.temp_profiles = []
    for st in stages:
        st.temp_profiles = []
    if stages:
        idxs = _selected_stage_indices(stages, target)
        for i in idxs:
            stages[i].temp_profiles = [TempProfileDef.model_validate(tp.model_dump())]
        return f"*STAGE_TEMP_PROFILE 阶段={[stages[i].id for i in idxs]}"
    if str(target or "final").lower() in ("final", "last"):
        spec.temp_profiles = [tp]
        return "*TEMP_PROFILE"
    raise ValueError("无阶段 2D 模型只支持最终/顶层温度梯度（target=final）")


def apply_profile_to_model3d(model: Any, values: dict[str, Any], *,
                             elements: str | None = None,
                             target: str = "final",
                             alpha: float | None = None) -> str:
    """把规范折线写入 3D ModelSpec3D（同步设置 BEAM 实常数的 ALPHA/H）。

    ``target='all'`` 会为每个阶段各写一条，内核按阶段增量分别施加；若只是让
    永久温度作用跨阶段保留，选 ``final`` 或温度开始作用的那个阶段即可。
    """
    from model_spec_3d import TempProfile3D

    sel = str(elements or "").strip()
    if not sel or sel.upper() in ("AUTO", "BEAM_AUTO"):
        sel = default_3d_element_selector(model)
    H = float(values["H"])
    tp = TempProfile3D(elements=sel, T1=float(values["T1"]),
                       T2=float(values["T2"]), A=float(values["A"]),
                       B=float(values["B"]), H=H)
    stages = list(getattr(model, "stages", []) or [])
    model.temp_profiles = []
    for st in stages:
        st.temp_profiles = []
    if stages:
        idxs = _selected_stage_indices(stages, target)
        for i in idxs:
            stages[i].temp_profiles = [TempProfile3D.model_validate(tp.model_dump())]
        what = f"*STAGE_TEMP_PROFILE 阶段={[stages[i].id for i in idxs]}"
    else:
        if str(target or "final").lower() not in ("final", "last"):
            raise ValueError("无阶段 3D 模型只支持顶层温度梯度（target=final）")
        model.temp_profiles = [tp]
        what = "*TEMP_PROFILE"

    # 温度等效荷载需要 BEAM 实常数带 ALPHA/H；仅在启用折线时补写，
    # 默认无温度 .dat 仍逐字节不变。
    etypes = {int(t.id): t for t in getattr(model, "etypes", []) or []}
    all_beam_reals = {int(et.real) for et in etypes.values() if et.kind == "BEAM"}
    selected_ids: set[int] | None = None
    if sel.upper() != "ALL":
        selected_ids = set()
        for part in sel.split(","):
            part = part.strip()
            if not part:
                continue
            if "-" in part:
                a, z = part.split("-", 1)
                selected_ids.update(range(int(a), int(z) + 1))
            else:
                selected_ids.add(int(part))
    target_reals: set[int] = set()
    for e in getattr(model, "elements", []) or []:
        if selected_ids is not None and int(e.id) not in selected_ids:
            continue
        et = etypes.get(int(e.etype))
        if et is not None and et.kind == "BEAM":
            target_reals.add(int(et.real))
    if selected_ids is None:
        target_reals = all_beam_reals
    for r in getattr(model, "reals", []) or []:
        if int(r.id) not in target_reals:
            continue
        if float(getattr(r, "H", 0.0) or 0.0) <= 0.0:
            r.H = H
        if float(getattr(r, "ALPHA", 0.0) or 0.0) <= 0.0:
            # 优先取引用该实常数的 BEAM 材料级别；无引用则默认混凝土 1e-5。
            al = None
            for et in etypes.values():
                if et.kind == "BEAM" and int(et.real) == int(r.id):
                    al = _material_alpha(model, int(et.mat))
                    break
            r.ALPHA = float(alpha) if alpha and alpha > 0 else (al or 1.0e-5)
    return what

