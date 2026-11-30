"""自然语言 → 离散机构（DiscreteModel）解析器。

独立于 2D 桥梁解析链（nl_parser / model_doc 的桥型分支）。离散机构走的是
FEM-Eigen 的 3D 解析器 ``readModel3D``（节点 `id x y z`、dof 1~6、*ET/*EN
离散单元 + *CE 约束方程），与 2D ``BridgeSpec`` 维度不同，故单独成模块，
复用 ``discrete_spec.DiscreteModel`` 作为唯一规范模型（见 D1）。

覆盖用户确认的全类型与能力（规则解析，离线可用）：
  - 质量点（主质量 m、辅助质量 m2）
  - 弹簧（刚度 k）
  - 阻尼器（阻尼系数 c）
  - 惯容器（惯容系数 b）
  - 变速器（CE 行程放大 u2 = alpha·u1，含位移相关变速比 VarRatio）
  - 动力时程（激励幅值 F / 频率 freq / dt / tend）与模态（端口基频闭式）

零污染：只在显式命中离散关键词时构建；不触碰任何桥梁 .dat/.cfg 基线。
"""
from __future__ import annotations

import re

from discrete_spec import (
    CeDef,
    CeTerm,
    DiscreteBoundary,
    DiscreteElem,
    DiscreteKind,
    DiscreteLoad,
    DiscreteModel,
    DiscreteNode,
    VarRatio,
)

# ------------------------------------------------------------------ 默认值
# 单自由度接地减振/惯容机构的声明式默认参数（kg / N/m / N·s/m / N）。
DISCRETE_DEFAULTS: dict[str, object] = {
    "m": 1000.0,        # 主质量 (kg)
    "k": 1.0e5,         # 弹簧刚度 (N/m)
    "c": 0.0,           # 阻尼系数 (N·s/m)，0 = 无阻尼器
    "b": 0.0,           # 惯容系数 (kg)，0 = 无惯容器
    "alpha": None,      # CE 变速比（行程放大 u2 = alpha·u1），None = 无变速器
    "m2": 50.0,         # 辅助质量 (kg)，仅 alpha 非 None 时使用
    "k2": 0.0,          # 辅助质量接地弹簧 (N/m)，0 = 无辅助接地支路
    "c2": 0.0,          # 辅助质量接地阻尼 (N·s/m)，0 = 无辅助接地支路
    "k_var": 0.0,       # 变速弹簧刚度 (N/m)，经独立 CE 变速接主质量，0 = 无
    "c_var": 0.0,       # 变速阻尼系数 (N·s/m)，经独立 CE 变速接主质量，0 = 无
    "var_points": [],   # 位移相关变速比折线 [(|u| m, ratio), ...]（CE1 辅助质量）
    "var_points_k": [],  # 变速弹簧的位移相关变速比折线（CE2）
    "var_points_c": [],  # 变速阻尼的位移相关变速比折线（CE3）
    "dof": 1,           # 主方向自由度（1=UX/X向, 2=UY/Y向, 3=UZ/Z向）
    "F": 0.0,           # 简谐激励幅值 (N)，0 = 无激励
    "freq": 0.0,        # 激励频率 (Hz)，0 = 无简谐
    "dt": 0.02,         # 时程步长 (s)
    "tend": 2.4,        # 时程总长 (s)
    "cycles": 1,        # 完整正弦周期数（freq=0 时用）
}

# 离散机构触发词：命中任一即判定为离散机构，不再落入桥型分类。
# 注意「弹簧/刚度」单独出现**不**在此表——它们可能是桥梁弹性支座（B4 已处理），
# 只有惯容/阻尼器/变速器/质量点等强词才判离散。
_DISCRETE_WORDS = re.compile(
    r"惯容|inerter|变速器|变速比|传动比|放大比|质量放大|减振|阻尼器|"
    r"质量点|质量块|主质量|辅助质量|TMD|动力时程|简谐激励|"
    r"位移相关变速|变传动比",
    re.I,
)


def is_discrete_text(text: str) -> bool:
    """该自然语言是否描述离散机构（弹簧/阻尼/惯容/变速器等）。"""
    return bool(_DISCRETE_WORDS.search(text or ""))


# ------------------------------------------------------------------ 数值与单位
# 与 nl_parser 同口径：长单位在前，避免 "m" 误匹配 "mm"。
_NUM = r"([0-9]+(?:\.[0-9]+)?(?:[eE][+-]?\d+)?)"


def _find_num(text: str, pattern: str, group: int = 1) -> float | None:
    m = re.search(pattern, text, re.I)
    return float(m.group(group)) if m else None


def _extract_mass(text: str) -> float | None:
    """主质量：『质量/主质量/质量点/质量块 N (kg|吨|t)』。吨 ×1000。

    先剥辅助接地/变速支路子句（与 k/c/alpha 同一清洗口径），防止支路
    描述里的数字在顺序变化时被误抓。
    """
    text = _clean_main_params(text)
    m = re.search(
        rf"(?<!辅助)(?<!副)(?:质量|主质量|质量点|质量块)"
        rf"[\s:：为约]*?{_NUM}\s*(kg|千克|吨|t|T)?",
        text, re.I)
    if not m:
        # 裸「m=1000kg」样式（惯容 b 也会带 kg，故关键词锚定在质量侧）。
        m = re.search(rf"\bm\s*[=:：]\s*{_NUM}\s*(kg|千克|吨|t|T)?", text, re.I)
    if not m:
        return None
    val = float(m.group(1))
    unit = (m.group(2) or "kg").lower()
    return val * 1000.0 if ("吨" in unit or unit == "t") else val


def _extract_aux_mass(text: str) -> float | None:
    """辅助质量 m2：『辅助质量 N (kg|吨)』或『m2=N』。"""
    m = re.search(
        rf"辅助质量[\s:：为约]*?{_NUM}\s*(kg|千克|吨|t|T)?", text, re.I)
    if m:
        val = float(m.group(1))
        unit = (m.group(2) or "kg").lower()
        return val * 1000.0 if ("吨" in unit or unit == "t") else val
    m = re.search(rf"\bm2\s*[=:：]\s*{_NUM}\s*(kg|千克|吨|t|T)?", text, re.I)
    if m:
        val = float(m.group(1))
        unit = (m.group(2) or "kg").lower()
        return val * 1000.0 if ("吨" in unit or unit == "t") else val
    return None


def _extract_damping_raw(text: str) -> float | None:
    """阻尼系数：『阻尼/阻尼系数/阻尼器 C=N (kN·s/m|N·s/m)』。kN·s/m ×1000。不做子句清洗。

    单位可缺省（与刚度一致）：『阻尼器400』按 N·s/m 取，否则无声丢主阻尼。
    """
    m = re.search(
        rf"(?:阻尼(?!比)|阻尼器|阻尼系数)[^\u3002\uff1b;]{{0,12}}?"
        rf"(?:C\s*[=:：]?\s*)?{_NUM}"
        rf"(?:\s*(kN|千牛|kn|N|牛)\s*[·・.]?\s*(?:s|秒|S)?\s*/\s*(?:m|米))?",
        text, re.I)
    if not m:
        m = re.search(rf"\bc\s*[=:：]\s*{_NUM}\s*(kN|千牛|kn|N|牛)?", text, re.I)
    if not m:
        return None
    val = float(m.group(1))
    unit = (m.group(2) or "N").lower()
    return val * 1000.0 if ("kn" in unit or "千牛" in unit) else val


def _extract_damping(text: str) -> float | None:
    """主阻尼系数。先剥辅助接地/变速支路子句，再按原规则提取。"""
    return _extract_damping_raw(_clean_main_params(text))


def _extract_aux_ground(text: str) -> tuple[float | None, float | None]:
    """辅助质量接地支路：『辅助质量通过弹簧 1e3 N/m、阻尼 40 N·s/m 与地面连接』。

    只在「辅助/副质量 … 接地/地面」子句内取数，避免把主弹簧/主阻尼误当 k2/c2。
    用 raw 提取器：本子句会被 `_clean_main_params` 整段剥掉，不能再走清洗版。
    """
    m = _AUX_CLAUSE_RE.search(text)
    if not m:
        return None, None
    seg = m.group(0)
    return _extract_stiffness_raw(seg), _extract_damping_raw(seg)


def _extract_inertance(text: str) -> float | None:
    """惯容系数：『惯容/惯容器/惯容系数 b=N (kg)』。吨 ×1000。"""
    m = re.search(
        rf"(?:惯容|惯容器|惯容系数|inerter)[^\u3002\uff1b;]{{0,12}}?"
        rf"(?:b\s*[=:：]?\s*)?{_NUM}\s*(kg|千克|吨|t|T)?",
        text, re.I)
    if not m:
        m = re.search(rf"\bb\s*[=:：]\s*{_NUM}\s*(kg|千克|吨|t|T)?", text, re.I)
    if not m:
        return None
    val = float(m.group(1))
    unit = (m.group(2) or "kg").lower()
    return val * 1000.0 if ("吨" in unit or unit == "t") else val


_VAR_TRIGGER_RE = re.compile(
    r"位移相关变速|变传动比|变速比随位移|位移变速", re.I)

_AUX_CLAUSE_RE = re.compile(
    r"(?:辅助质量|辅助|副质量|次级质量|m2)"
    r"(?:(?!主质量|位移相关变速|变速比)[^。；;\n]){0,120}?"
    r"(?:与地面|接地|与地|地面|ground)",
    re.I)


def _clean_main_params(text: str) -> str:
    """主参数（k/c/alpha）提取前的文本清洗。

    剥掉两类子句，防止顺序依赖误抓：
    1. 辅助质量接地支路『辅助质量通过弹簧 1e3…与地面连接』——里面的弹簧/阻尼
       是 k2/c2，不是主弹簧/主阻尼；
    2. 位移相关变速比子句（含逗号分隔的折线点）——里面的数字是折线点，
       不是常量 α，折线支路的弹簧/阻尼是 k_var/c_var 支路元件。
    """
    t = _AUX_CLAUSE_RE.sub(" ", text) if _AUX_CLAUSE_RE.search(text) else text
    segs = [s for s in re.split(r"[。；;，、\n]", t) if not _VAR_TRIGGER_RE.search(s)]
    return " ".join(segs)


def _extract_stiffness_raw(text: str) -> float | None:
    """弹簧刚度：『刚度/弹簧 K=N (kN/m|N/m)』。kN/m ×1000。不做子句清洗。"""
    m = re.search(
        rf"(?:刚度|弹簧)[^\u3002\uff1b;]{{0,12}}?"
        rf"(?:K\s*[=:：]?\s*)?{_NUM}\s*(kN/m|千牛/米|kn/m|N/m|牛/米)?",
        text, re.I)
    if not m:
        m = re.search(rf"\bk\s*[=:：]\s*{_NUM}\s*(kN/m|千牛/米|kn/m|N/m|牛/米)?",
                      text, re.I)
    if not m:
        return None
    val = float(m.group(1))
    unit = (m.group(2) or "N/m").lower()
    return val * 1000.0 if ("kn" in unit or "千牛" in unit) else val


def _extract_stiffness(text: str) -> float | None:
    """主弹簧刚度。先剥辅助接地/变速支路子句，再按原规则提取。"""
    return _extract_stiffness_raw(_clean_main_params(text))


def _extract_ratio(text: str) -> float | None:
    """CE 常量变速比/放大比/传动比：『变速比/传动比/放大比 = N』（无单位）。

    先剥位移相关变速比子句：否则『位移相关变速比：小于0.05m取3』会把折线
    第一个位移 0.05 误当常量 α（CE 初态系数与端口基频全错）。
    """
    m = re.search(
        rf"(?:变速比|传动比|放大比|变速器)[^\u3002\uff1b;]{{0,10}}?"
        rf"(?:alpha|α)?\s*[=:：]?\s*{_NUM}",
        _clean_main_params(text), re.I)
    return float(m.group(1)) if m else None


def _extract_var_points(text: str) -> list[tuple[float, float]]:
    """位移相关变速比折线：『位移相关变速比 / 变传动比』后的 (|u| m, ratio) 对。

    支持 aod-2026 的『小于/低于 0.05 m 取 3、大于/高于 0.2 m 取 5』，也支持
    成对『0.05m=3, 0.2m=5』写法；按位移升序返回。
    """
    if not re.search(r"位移相关变速|变传动比|变速比随位移|位移变速", text, re.I):
        return []
    pts: dict[float, float] = {}
    # 形式一：『(小于|低于|<|大于|高于|>) N m/米 … N』，锚定比值在位移之后。
    for m in re.finditer(
            rf"(?:小于|低于|<|大于|高于|>)\s*{_NUM}\s*(?:m|米|M)"
            rf"[^\u3002\uff1b;]{{0,12}}?{_NUM}",
            text, re.I):
        d = float(m.group(1))
        r = float(m.group(2))
        pts[d] = r
    # 形式二：成对『N m = N』。
    for m in re.finditer(
            rf"{_NUM}\s*(?:m|米|M)\s*[=:：,，]\s*{_NUM}",
            text, re.I):
        d = float(m.group(1))
        r = float(m.group(2))
        pts[d] = r
    # 形式三：紧凑箭头『≤0.05→2, ≥0.2→3』（用户习惯写法；m 单位可省）。
    for m in re.finditer(
            rf"(?:≤|<=?|≥|>=?|小于等于|大于等于)\s*{_NUM}\s*(?:m|米|M)?"
            rf"\s*(?:→|->|⇒|取|=)\s*{_NUM}",
            text, re.I):
        d = float(m.group(1))
        r = float(m.group(2))
        pts[d] = r
    return sorted(pts.items())


def _extract_var_branches(
        text: str) -> tuple[list[tuple[float, float]], float | None,
                            list[tuple[float, float]], float | None,
                            list[tuple[float, float]]]:
    """提取三支路位移相关变速比（aod-2026 变体）。

    依次剥除变速弹簧/变速阻尼支路子句，避免正则跨越误配，最后剩余独立的
    『位移相关变速比』子句归为 CE1 辅助质量。返回
    `(ce1_points, k_var, k_points, c_var, c_points)`，其中 `k_var`/`c_var`
    为变速弹簧刚度 / 变速阻尼系数（None=无该支路）。
    """
    k_var = c_var = None
    k_points: list[tuple[float, float]] = []
    c_points: list[tuple[float, float]] = []
    tail = text

    # 1) 变速弹簧支路：『位移相关变速比 … 连接/接 弹簧 N』。
    m = re.search(
        rf"位移相关变速[^。；;\n]*?弹簧\s*{_NUM}\s*"
        rf"(kN/m|千牛/米|kn/m|N/m|牛/米)?",
        tail, re.I)
    if m:
        seg = m.group(0)
        k_points = _extract_var_points(seg)
        k_var = float(m.group(1))
        unit = (m.group(2) or "N/m").lower()
        if "kn" in unit or "千牛" in unit:
            k_var *= 1000.0
        tail = tail.replace(seg, " ")

    # 2) 变速阻尼支路：『位移相关变速比 … 阻尼(器) N·s/m』。单位可缺省（默认 N·s/m），
    #    否则『…阻尼器40与地面连接』这类写法会无声丢掉整条支路。
    m = re.search(
        rf"位移相关变速[^。；;\n]*?阻尼(?:器|系数)?\s*{_NUM}"
        rf"(?:\s*(kN|千牛|kn|N|牛)\s*[·・.]?\s*(?:s|秒|S)?\s*/\s*(?:m|米))?",
        tail, re.I)
    if m:
        seg = m.group(0)
        c_points = _extract_var_points(seg)
        c_var = float(m.group(1))
        unit = (m.group(2) or "N").lower()
        if "kn" in unit or "千牛" in unit:
            c_var *= 1000.0
        tail = tail.replace(seg, " ")

    # 3) 剩余独立的位移相关变速比 → CE1 辅助质量。
    ce1_points = _extract_var_points(tail)
    return ce1_points, k_var, k_points, c_var, c_points


def _extract_dof(text: str) -> int:
    """主方向自由度：X/水平/纵向 → 1；Y/竖向/垂向 → 2；Z → 3。默认 1。"""
    if re.search(r"Y\s*向|竖向|垂向|垂直|竖直|UY", text, re.I):
        return 2
    if re.search(r"Z\s*向|横向2|UZ", text, re.I):
        return 3
    return 1


def _extract_excitation(text: str) -> tuple[float, float]:
    """简谐激励：(幅值 F (N), 频率 freq (Hz))；无激励时 (0, 0)。"""
    amp = None
    m = re.search(
        rf"(?:激励|简谐|正弦|幅值|荷载)[^\u3002\uff1b;]{{0,12}}?"
        rf"(?:F\s*[=:：]?\s*)?{_NUM}\s*(kN|千牛|kn|N|牛)?",
        text, re.I)
    if m:
        amp = float(m.group(1))
        unit = (m.group(2) or "N").lower()
        if "kn" in unit or "千牛" in unit:
            amp *= 1000.0
    freq = None
    # 频率：先认『频率/freq』；裸 f 必须带 Hz 单位才接受——否则幅值写法
    # 『F=10000N』的 F 会被当成频率符号（re.I 不区分大小写），freq 误成 10000。
    mf = re.search(rf"(?:频率|freq)\s*[=:：]?\s*{_NUM}\s*(Hz|赫兹|hz)?", text, re.I)
    if not mf:
        mf = re.search(rf"(?<![A-Za-z])f\s*[=:：]\s*{_NUM}\s*(Hz|赫兹|hz)",
                       text, re.I)
    if not mf:
        # 裸单位写法『2Hz』
        mf = re.search(rf"(?<![A-Za-z0-9.]){_NUM}\s*(?:Hz|赫兹|hz)", text, re.I)
    if mf:
        freq = float(mf.group(1))
    return amp or 0.0, freq or 0.0


def _extract_time(text: str) -> tuple[float, float]:
    """时程参数：(dt, tend)。支持『步长 dt=0.02s』『总长/时长 tend=2.4s』。"""
    dt = None
    m = re.search(rf"(?:步长|dt)\s*[=:：]?\s*{_NUM}\s*(?:s|秒)?", text, re.I)
    if m:
        dt = float(m.group(1))
    tend = None
    m = re.search(rf"(?:总长|时长|总时长|tend)\s*[=:：]?\s*{_NUM}\s*(?:s|秒)?",
                  text, re.I)
    if m:
        tend = float(m.group(1))
    return dt or 0.02, tend or 2.4


# ------------------------------------------------------------------ 组合解析
def extract_discrete_params(text: str) -> tuple[dict, list[str]]:
    """自然语言 → 离散机构声明参数 dict + 降级提示 notes。"""
    p: dict[str, object] = dict(DISCRETE_DEFAULTS)
    notes: list[str] = []

    m = _extract_mass(text)
    if m is not None:
        p["m"] = m
    k = _extract_stiffness(text)
    if k is not None:
        p["k"] = k
    c = _extract_damping(text)
    if c is not None:
        p["c"] = c
    b = _extract_inertance(text)
    if b is not None:
        p["b"] = b
    alpha = _extract_ratio(text)
    m2 = _extract_aux_mass(text)
    if alpha is not None:
        p["alpha"] = alpha
        if m2 is not None:
            p["m2"] = m2
    elif m2 is not None:
        notes.append("给了辅助质量但未给变速比（放大比）：辅助质量未接入机构")
    k2, c2 = _extract_aux_ground(text)
    if k2 is not None:
        p["k2"] = k2
    if c2 is not None:
        p["c2"] = c2
    if (k2 or c2) and alpha is None:
        notes.append("给了辅助质量接地弹簧/阻尼但未给变速比：辅助支路未接入机构")
    p["dof"] = _extract_dof(text)
    ce1_pts, k_var, k_pts, c_var, c_pts = _extract_var_branches(text)
    p["var_points"] = ce1_pts
    if k_var is not None:
        p["k_var"] = k_var
        p["var_points_k"] = k_pts
    if c_var is not None:
        p["c_var"] = c_var
        p["var_points_c"] = c_pts
    amp, freq = _extract_excitation(text)
    if amp:
        p["F"] = amp
    if freq:
        p["freq"] = freq
    dt, tend = _extract_time(text)
    p["dt"], p["tend"] = dt, tend
    return p, notes


def _dofs_except(dof: int) -> str:
    """除主方向 dof 外的自由度约束写法（如 1 → '2-6'，2 → '1,3-6'）。"""
    remaining = [d for d in range(1, 7) if d != dof]
    ranges: list[str] = []
    start = prev = remaining[0]
    for d in remaining[1:]:
        if d == prev + 1:
            prev = d
        else:
            ranges.append(f"{start}-{prev}" if start != prev else str(start))
            start = prev = d
    ranges.append(f"{start}-{prev}" if start != prev else str(start))
    return ",".join(ranges)


def build_discrete_model(p: dict) -> DiscreteModel:
    """声明参数 → DiscreteModel。

    支持两类离散机构：
      1. 标准单自由度接地振子（主质量 + 主弹簧 + 可选主阻尼/惯容）；
      2. CE 变速机构（aod-2026 变体，最多三条变速比支路）：
         - CE1 辅助质量：u2 = alpha·u1（可选位移相关变速比）
         - CE2 变速弹簧：u3 = rLo·u1（位移相关变速比，弹簧接地 0↔3）
         - CE3 变速阻尼：u4 = rLo·u1（位移相关变速比，阻尼接地 0↔4）
    """
    dof = int(p.get("dof", 1))
    m = float(p["m"])
    k = float(p["k"])
    c = float(p.get("c", 0.0))
    b = float(p.get("b", 0.0))
    alpha = p.get("alpha")
    m2 = float(p.get("m2", 50.0))
    var_points = list(p.get("var_points", []) or [])
    k_var = float(p.get("k_var", 0.0) or 0.0)
    var_points_k = list(p.get("var_points_k", []) or [])
    c_var = float(p.get("c_var", 0.0) or 0.0)
    var_points_c = list(p.get("var_points_c", []) or [])
    F = float(p.get("F", 0.0))
    # 变速比 None 或 ≤0 都视为「无变速器」（控件渲染会把 None 顶成 0.0）。
    has_transmission = alpha is not None and float(alpha) > 0

    nodes = [DiscreteNode(id=0), DiscreteNode(id=1, x=1.0)]
    elements: list[DiscreteElem] = []
    ces: list[CeDef] = []
    var_ratios: list[VarRatio] = []
    boundaries = [DiscreteBoundary(node=0, dofs="1-6"),
                  DiscreteBoundary(node=1, dofs=_dofs_except(dof))]
    loads: list[DiscreteLoad] = []

    # 主质量 + 主弹簧（接地 0 ↔ 主节点 1）。
    elements.append(DiscreteElem(id=1, kind=DiscreteKind.MASS, n1=1, param=m, dof=dof))
    elements.append(DiscreteElem(id=2, kind=DiscreteKind.SPRING, n1=0, n2=1,
                                 param=k, dof=dof))
    eid = 3
    if c > 0:
        elements.append(DiscreteElem(id=eid, kind=DiscreteKind.DAMP, n1=0, n2=1,
                                     param=c, dof=dof))
        eid += 1
    if b > 0 and not has_transmission:
        # 原生惯容（PORT 方式）：接地 0 ↔ 主节点 1。
        elements.append(DiscreteElem(id=eid, kind=DiscreteKind.INERTER, n1=0, n2=1,
                                     param=b, dof=dof))
        eid += 1

    ce_id = 1
    # CE1 变速器：辅助质量 m2（节点 2）行程 = alpha × 主节点行程。
    if has_transmission:
        a = float(alpha)
        nodes.append(DiscreteNode(id=2, x=1.0))
        boundaries.append(DiscreteBoundary(node=2, dofs=_dofs_except(dof)))
        elements.append(DiscreteElem(id=eid, kind=DiscreteKind.MASS, n1=2,
                                     param=m2, dof=dof))
        eid += 1
        # 辅助质量接地支路（与地面相连的弹簧/阻尼）：节点 0 全约束=地面。
        # 只在 CE 存在时接入——没有 CE 时节点 2 不存在，参数只记在 notes 里。
        k2 = float(p.get("k2", 0.0) or 0.0)
        c2 = float(p.get("c2", 0.0) or 0.0)
        if k2 > 0:
            elements.append(DiscreteElem(id=eid, kind=DiscreteKind.SPRING,
                                         n1=0, n2=2, param=k2, dof=dof))
            eid += 1
        if c2 > 0:
            elements.append(DiscreteElem(id=eid, kind=DiscreteKind.DAMP,
                                         n1=0, n2=2, param=c2, dof=dof))
            eid += 1
        ces.append(CeDef(id=ce_id, constant=0.0, terms=[
            CeTerm(node=1, dof=dof, coef=a),
            CeTerm(node=2, dof=dof, coef=-1.0)]))
        if var_points:
            var_ratios.append(VarRatio(
                ce_id=ce_id, term_index=0, master_node=1, master_dof=dof,
                base=1.0, points=[(float(d), float(r)) for d, r in var_points]))
        ce_id += 1

    # CE2 变速弹簧：弹簧（节点 3）接地 0↔3，行程 = rLo_k × 主节点行程。
    if k_var > 0 and var_points_k:
        rlo = float(var_points_k[0][1])
        nodes.append(DiscreteNode(id=3, x=1.0))
        boundaries.append(DiscreteBoundary(node=3, dofs=_dofs_except(dof)))
        elements.append(DiscreteElem(id=eid, kind=DiscreteKind.SPRING,
                                     n1=0, n2=3, param=k_var, dof=dof))
        eid += 1
        ces.append(CeDef(id=ce_id, constant=0.0, terms=[
            CeTerm(node=1, dof=dof, coef=rlo),
            CeTerm(node=3, dof=dof, coef=-1.0)]))
        var_ratios.append(VarRatio(
            ce_id=ce_id, term_index=0, master_node=1, master_dof=dof,
            base=1.0, points=[(float(d), float(r)) for d, r in var_points_k]))
        ce_id += 1

    # CE3 变速阻尼：阻尼（节点 4）接地 0↔4，行程 = rLo_c × 主节点行程。
    if c_var > 0 and var_points_c:
        rlo = float(var_points_c[0][1])
        nodes.append(DiscreteNode(id=4, x=1.0))
        boundaries.append(DiscreteBoundary(node=4, dofs=_dofs_except(dof)))
        elements.append(DiscreteElem(id=eid, kind=DiscreteKind.DAMP,
                                     n1=0, n2=4, param=c_var, dof=dof))
        eid += 1
        ces.append(CeDef(id=ce_id, constant=0.0, terms=[
            CeTerm(node=1, dof=dof, coef=rlo),
            CeTerm(node=4, dof=dof, coef=-1.0)]))
        var_ratios.append(VarRatio(
            ce_id=ce_id, term_index=0, master_node=1, master_dof=dof,
            base=1.0, points=[(float(d), float(r)) for d, r in var_points_c]))
        ce_id += 1

    if F:
        loads.append(DiscreteLoad(node=1, dof=dof, value=F))

    return DiscreteModel(
        title="discrete_mechanism",
        nodes=nodes, elements=elements, ces=ces, var_ratios=var_ratios,
        boundaries=boundaries, loads=loads,
    )


def parse_discrete_nl(text: str) -> tuple[DiscreteModel, dict, list[str]]:
    """自然语言 → (DiscreteModel, 求解参数 dict, notes)。"""
    p, notes = extract_discrete_params(text)
    return build_discrete_model(p), p, notes


# ------------------------------------------------------------------ 端口基频
def port_frequency(m: float, k: float, b: float, *,
                   k_aux: float = 0.0, alpha: float = 0.0) -> float:
    """端口基频 sqrt((k+α²·k_aux)/(m+b))/(2π)，供模态结果与界面回读对拍。

    ``b`` 是端口等效惯容（调用方已含 α²·m2）；``k_aux`` 是辅助质量接地弹簧
    k2，经 CE 折算为 α²·k2 叠加到端口刚度。默认 `k_aux=0` 与旧口径逐位一致。
    """
    import math
    denom = m + b
    if denom <= 0:
        raise ValueError("m+b 必须为正")
    numer = k + (alpha * alpha * k_aux if alpha else 0.0)
    if numer <= 0:
        raise ValueError("端口刚度必须为正")
    return math.sqrt(numer / denom) / (2 * math.pi)


if __name__ == "__main__":
    txt = ("主质量 1000kg，弹簧刚度 1e5 N/m，阻尼器 400 N·s/m，"
           "变速比 3、辅助质量 50kg，位移相关变速比：小于0.05m取3、大于0.2m取5，"
           "X 向，简谐激励幅值 10000N 频率 2Hz")
    model, params, notes = parse_discrete_nl(txt)
    print("params:", params)
    print("notes:", notes)
    print("validate:", model.validate_model() or "OK")
    print(model.to_dat())
    print(model.to_cfg(dt=params["dt"], tend=params["tend"], cycles=params["cycles"],
                       cnode=1, cdof=params["dof"], freq=params["freq"]))
