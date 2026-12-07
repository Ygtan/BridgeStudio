"""自然语言 → 结构化模型 (ModelSpec)。

两层实现：
1. 规则解析（默认，无需任何 API key 即可运行）——覆盖本 demo 范围：
   跨度、跨数、支座（含显式位置列表）、4 种截面及尺寸、
   均布（含局部区间）/集中荷载、材料。阶段 N 起「支座 0m 15m 40m」
   与「0~20m 均布」为正向识别，不再只登记降级 note。
2. 可选 LLM 解析：若配置了 DEEPSEEK_API_KEY，自动调用 DeepSeek（OpenAI 兼容）
   做结构化抽取，失败则回退到规则解析。

另外支持"自然语言迭代修改"：在已有 spec 基础上用中文微调尺寸/荷载。
"""

from __future__ import annotations

import re

from model_spec import Load, ModelSpec, Section, Support

# ---------- 数值与单位 ----------
# 单位匹配元组：长单位放前面，避免 "m" 误匹配 "mm"
UNIT = r"(毫米|mm|厘米|cm|米|m|M)?"

def _to_m(val: float, unit: str | None) -> float:
    unit = (unit or "").lower()
    if "mm" in unit or "毫" in unit:
        return val / 1000.0
    if "cm" in unit or "厘" in unit:
        return val / 100.0
    return val  # 默认按 m


# ---------- 各字段抽取 ----------
def extract_length(text: str) -> float | None:
    for p in [
        r"(?:跨度|跨径|总长|总长度|长度|桥长|梁长|长)[\s:：为约]*?([0-9]+(?:\.[0-9]+)?)\s*(毫米|mm|厘米|cm|米|m|M)?",
    ]:
        m = re.search(p, text)
        if m:
            return _to_m(float(m.group(1)), m.group(2))
    m = re.search(r"([0-9]+(?:\.[0-9]+)?)\s*(毫米|mm|厘米|cm|米|m|M)", text)
    if m:
        return _to_m(float(m.group(1)), m.group(2))
    return None


def extract_spans(text: str) -> int:
    m = re.search(r"([0-9]+)\s*跨", text)
    if m:
        return max(1, min(6, int(m.group(1))))
    for ch, n in {"一": 1, "两": 2, "二": 2, "三": 3, "四": 4, "五": 5, "六": 6}.items():
        if ch + "跨" in text:
            return n
    if "连续" in text:
        return 2
    return 1


def extract_section(text: str) -> dict:
    shape = "rectangular"
    if re.search(r"工字|工形|工字钢", text):
        shape = "i_beam"
    elif re.search(r"箱|箱梁|箱形", text):
        shape = "box"
    elif re.search(r"圆|圆柱", text):
        shape = "circular"
    elif re.search(r"矩形|长方", text):
        shape = "rectangular"

    sec: dict = {"shape": shape}
    if shape == "circular":
        m = re.search(r"直径[\s:：为]*?([0-9]+(?:\.[0-9]+)?)\s*(毫米|mm|厘米|cm|米|m|M)?", text)
        d = _to_m(float(m.group(1)), m.group(2)) if m else 1.0
        sec["h"], sec["b"] = d, d
        return sec

    h = b = None
    mh = re.search(r"(?:高|高度|截面高|深|深度)[\s:：为]*?([0-9]+(?:\.[0-9]+)?)\s*(毫米|mm|厘米|cm|米|m|M)?", text)
    if mh:
        h = _to_m(float(mh.group(1)), mh.group(2))
    mh2 = re.search(r"h[\s:：=]*?([0-9]+(?:\.[0-9]+)?)\s*(毫米|mm|厘米|cm|米|m|M)?", text, re.I)
    if h is None and mh2:
        h = _to_m(float(mh2.group(1)), mh2.group(2))

    mb = re.search(r"(?:宽|宽度|截面宽|b)[\s:：=]*?([0-9]+(?:\.[0-9]+)?)\s*(毫米|mm|厘米|cm|米|m|M)?", text, re.I)
    if mb:
        b = _to_m(float(mb.group(1)), mb.group(2))

    sec["h"] = h if h else 1.0
    sec["b"] = b if b else 0.5
    if shape in ("i_beam", "box"):
        mtw = re.search(r"(?:腹板|web|tw)[\s:：=]*?([0-9]+(?:\.[0-9]+)?)\s*(毫米|mm|厘米|cm|米|m|M)?", text, re.I)
        if mtw:
            sec["tw"] = _to_m(float(mtw.group(1)), mtw.group(2))
        mtf = re.search(r"(?:翼缘|flange|tf)[\s:：=]*?([0-9]+(?:\.[0-9]+)?)\s*(毫米|mm|厘米|cm|米|m|M)?", text, re.I)
        if mtf:
            sec["tf"] = _to_m(float(mtf.group(1)), mtf.group(2))
    return sec


#: 支座位置列表：紧跟「支座」的**连续**「数值+长度单位」序列（至少 2 个）。
#: 用连续序列而非"支座后 40 字符"，避免把后续截面尺寸 h=1.2m / b=0.6m
#: 也当成支座位置；正向解析与降级检测共用此口径。
_SUPPORT_POS_RE = re.compile(
    r"支座[^。；;]{0,12}?((?:[0-9]+(?:\.[0-9]+)?\s*(?:米|m|M)\s*){2,})", re.I)


def _support_positions(text: str) -> list[float]:
    m = _SUPPORT_POS_RE.search(text)
    if not m:
        return []
    return [float(x) for x in re.findall(
        r"([0-9]+(?:\.[0-9]+)?)\s*(?:米|m|M)", m.group(1))]


#: 弹簧（弹性）支座：「20m处弹簧支座刚度2e6N/m」「弹性支座 K=2e6」
#: 只识别刚度数值与位置；刚度单位 N/m，允许 e 记数与 kN/m（×1000）。
_SPRING_RE = re.compile(
    r"([0-9]+(?:\.[0-9]+)?)\s*(?:米|m|M)\s*处[^\u3002\uff1b;]{0,12}?"
    r"(?:弹簧|弹性)[^\u3002\uff1b;]{0,8}?刚度\s*(?:K\s*[=:：]?\s*)?"
    r"([0-9]+(?:\.[0-9]+)?(?:[eE][+-]?\d+)?)\s*(kN/m|N/m|牛/米)?",
    re.I)


def _spring_support(text: str, length: float) -> tuple[float, float] | None:
    """返回 (位置 m, 刚度 N/m)；无弹簧描述时 None。"""
    m = _SPRING_RE.search(text)
    if not m:
        return None
    pos = float(m.group(1))
    k = float(m.group(2))
    unit = (m.group(3) or "N/m").lower()
    if "kn" in unit or "千牛" in unit:
        k *= 1000.0
    if k <= 0.0 or pos < -1e-6 or pos > length + 1e-6:
        return None
    return pos, k


def extract_supports(text: str, length: float) -> list[Support] | None:
    t = text
    # 显式位置列表：「支座 0m 15m 40m」「支座位置 0m 20m 40m」。
    # 首尾须落在 0 / length 且严格递增；「支座间距 20m」「支座 2 个」
    # 因不足两个位置或首尾不闭合，不会被误当成位置列表。
    positions = _support_positions(t)
    if positions:
        if (abs(positions[0]) < 1e-6
                and abs(positions[-1] - length) < 1e-6
                and all(b > a for a, b in zip(positions, positions[1:]))):
            if "两端固支" in t or "双固支" in t:
                types = ["fixed"] + ["pinned"] * (len(positions) - 2) + ["fixed"]
            elif ("一端固定一端铰支" in t or "一端固支一端简支" in t
                  or "左固右铰" in t or ("固定" in t and "铰" in t)):
                types = ["fixed"] + ["pinned"] * (len(positions) - 2) + ["pinned"]
            else:
                types = ["pinned"] * len(positions)
            return [Support(position=p, type=tp) for p, tp in zip(positions, types)]
    # 以下为无显式位置列表时的关键词路径（保持既有句法不变）。
    if "两端固支" in t or "双固支" in t:
        return [Support(position=0, type="fixed"), Support(position=length, type="fixed")]
    if ("一端固定一端铰支" in t or "一端固支一端简支" in t or "左固右铰" in t
            or ("固定" in t and "铰" in t)):
        return [Support(position=0, type="fixed"), Support(position=length, type="pinned")]
    if "固支" in t or "固定端" in t or "固定" in t:
        return [Support(position=0, type="fixed"), Support(position=length, type="pinned")]
    if "简支" in t or "铰支" in t or "铰" in t:
        return [Support(position=0, type="pinned"), Support(position=length, type="pinned")]
    return None


#: 集中力位置：只在该荷载**前文近邻窗口**里找，避免多个集中力串位。
#: 支持「10m处 / 10米处 / 10米 处 / 跨中」；取窗口内最后一个标记即最近的一个。
_POINT_POS_RE = re.compile(
    r"([0-9]+(?:\.[0-9]+)?)\s*(?:米|m|M)\s*处|跨中", re.I)

#: 区间均布荷载：「0~20m 均布20kN/m」「0到20m…」「0-20m…」「0～20米…」。
#: 中间不允许再出现数字，避免跨过「30m处集中力…」误把后面的 kN/m 当成区间值。
_UDL_INTERVAL_RE = re.compile(
    r"([0-9]+(?:\.[0-9]+)?)\s*(?:~|～|到|至|-)\s*([0-9]+(?:\.[0-9]+)?)\s*"
    r"(?:米|m|M)[^。；;0-9]{0,20}?"
    r"([0-9]+(?:\.[0-9]+)?)\s*(?:kN/m|千牛/米|kn/m|KN/m)", re.I)


def extract_loads(text: str, length: float) -> list[Load]:
    loads: list[Load] = []
    # 弹簧刚度值（如「刚度2000kN/m」）不是荷载，记录数值区间后统一跳过，
    # 避免全跨 UDL 正则把刚度误读成 2020 kN/m（阶段 B4）。
    spring_value_span: tuple[int, int] | None = None
    sm = _SPRING_RE.search(text)
    if sm:
        spring_value_span = sm.span(2)
    # 区间 UDL：先抓，记录数值的匹配区间，避免被下面全跨正则重复抓一遍。
    interval_value_spans: list[tuple[int, int]] = []
    for m in _UDL_INTERVAL_RE.finditer(text):
        a, b = float(m.group(1)), float(m.group(2))
        loads.append(Load(type="udl", value=float(m.group(3)),
                          start=a, end=b))
        interval_value_spans.append(m.span(3))
    # 均布荷载：必须带 /m；已在区间里抓到的数值跳过；弹簧刚度数值也跳过。
    for m in re.finditer(r"([0-9]+(?:\.[0-9]+)?)\s*(?:kN/m|千牛/米|kn/m|KN/m)", text, re.I):
        if any(s <= m.start() < e for s, e in interval_value_spans):
            continue
        if spring_value_span and spring_value_span[0] <= m.start() < spring_value_span[1]:
            continue
        loads.append(Load(type="udl", value=float(m.group(1)), start=None, end=None))
    # 集中力：裸 kN（不带 /m）。位置逐条抓：早先版本全句只找一个
    # 「X米 处」再被全局「跨中」覆盖，导致「跨中100kN 10米处50kN」两个力
    # 都落到跨中、「10m处100kN 30m处200kN」两个力都丢位置。这里改为在每个
    # kN 匹配的前文 26 字符窗口内独立取最近标记；无标记的集中力 position=None
    # （由映射层显式登记，不再静默丢荷载）。
    # 负向断言必须同时挡住 `/m` 与中文 `/米`：re.I 只对字母生效，
    # "20千牛/米" 若不被挡会同时被上面 UDL 正则与这里集中力正则各抓一次，
    # 凭空多出一个 20 kN 集中力（荷载双计）。
    for m in re.finditer(
        r"([0-9]+(?:\.[0-9]+)?)\s*(?:kN|千牛|kn|KN)(?!/m|/米|/Ｍ)", text, re.I
    ):
        val = float(m.group(1))
        pos = None
        window = text[max(0, m.start() - 26):m.start()]
        hits = list(_POINT_POS_RE.finditer(window))
        if hits:
            h = hits[-1]
            pos = length / 2.0 if h.group(0).lower().startswith("跨中") else float(h.group(1))
        loads.append(Load(type="point", value=val, position=pos))
    return loads


def extract_material(text: str):
    if re.search(r"混凝土|砼|C50|C40|C30|桥面板", text):
        return ("混凝土 C50", 3.45e10, 2500.0)
    return ("钢材 Q345", 2.06e11, 7850.0)


_LANE_WORDS = r"车道|活载|影响线|汽车荷载|公路[--]?[IⅠ]级"


def extract_lane(text: str) -> bool:
    """是否启用 JTG D60 车道荷载。

    命中「车道 / 活载 / 影响线 / 汽车荷载 / 公路-I级」即为 True；
    但「不计 / 不考虑 / 不含 / 无车道活载」等否定式优先，返回 False。
    规范参数（qk / Pk / 冲击系数）默认由内核填，Python 侧不重复实现；
    仅当用户显式要求「Pk 按主跨跨径」时由映射层写同式显式 Q/P。
    """
    if re.search(r"(?:不计|不考虑|不含|不考虑|无|去掉|排除)[^。；;]{0,6}(?:" + _LANE_WORDS + r")", text):
        return False
    return bool(re.search(_LANE_WORDS, text, re.I))


_LANE_PK_MAIN_WORDS = (
    r"按主跨(?:跨径)?(?:内插|取|取值)?|主跨跨径[^。；;]{0,6}Pk|"
    r"Pk[^。；;]{0,8}按主跨|主跨[^。；;]{0,4}Pk[^。；;]{0,4}(?:内插|取)"
)


def extract_lane_pk_main(text: str) -> bool:
    """Pk 是否按主跨跨径内插（opt-in，默认 False）。

    命中「按主跨 / 主跨跨径取 Pk / Pk 按主跨」等显式表述才 True；
    未提主跨或只说「车道荷载」时 False，保持内核车道长口径零污染。
    """
    return bool(re.search(_LANE_PK_MAIN_WORDS, text, re.I))


# ---------- 无法精确表达的工况：显式降级登记（正向解析失败时的兜底） ----------
def _note_unsupported(text: str, length: float, n_spans: int,
                      notes: list[str], spec: ModelSpec | None = None) -> None:
    """规则解析覆盖不了的语义，显式登记，不静默按默认值算。

    阶段 N 起，显式位置支座与区间 UDL 已被 ``extract_supports`` /
    ``extract_loads`` 正向识别，并由映射层落到 BridgeSpec。这里退化为
    兜底：文本出现位置语义但 spec 里没有对应落地值时才 note（例如写法
    不在正则覆盖内），不把"已听懂且已落地"的工况再误报为降级。
    """
    # 非等跨支座：与 extract_supports 共用同一「连续位置序列」口径。
    positions = _support_positions(text)
    if positions:
        expected = [length * i / n_spans for i in range(n_spans + 1)]
        if len(positions) != len(expected) or any(
                abs(a - b) > 1e-6 for a, b in zip(sorted(positions), expected)):
            landed = (spec is not None
                      and len(spec.supports) == len(positions)
                      and all(abs(s.position - p) < 1e-6
                              for s, p in zip(spec.supports, sorted(positions))))
            if not landed:
                notes.append(
                    f"支座位置 {positions} 与等跨 {[round(x,2) for x in expected]} "
                    "不符：规则解析暂按等跨展开（非等跨支座需另建验证算例）")

    # 局部 UDL：宽松检测所有区间语义，只登记未被正向识别的部分。
    for m in re.finditer(
            r"([0-9]+(?:\.[0-9]+)?)\s*(?:~|～|到|至|-)\s*([0-9]+(?:\.[0-9]+)?)\s*"
            r"(?:米|m|M)[^。；;]{0,30}?(?:kN/m|千牛/米|kn/m|KN/m)", text, re.I):
        a, b = float(m.group(1)), float(m.group(2))
        if a > 1e-6 or b < length - 1e-6:
            landed = any(
                ld.type == "udl" and ld.start is not None and ld.end is not None
                and abs(ld.start - a) < 1e-6 and abs(ld.end - b) < 1e-6
                for ld in (spec.loads if spec is not None else []))
            if not landed:
                notes.append(
                    f"均布荷载区间 {a:g}~{b:g} m 非全跨：规则解析暂按全跨 "
                    f"{length:g} m 处理（局部 UDL 需另建验证算例）")
                break


# ---------- 组合成完整 spec ----------
def parse_full(text: str, notes: list[str] | None = None) -> ModelSpec:
    """一句话 → ModelSpec。

    `notes` 为可选出参：规则解析也会做单位哨兵（"梁高1200"这类裸数字），
    触发换算时把提示写进 `notes` 交给界面，而不是静默改数。
    """
    from units_guard import guard_spec

    length = extract_length(text) or 10.0
    n_spans = extract_spans(text)
    sec = Section(**extract_section(text))
    mat = extract_material(text)
    spec = ModelSpec(
        name="自然语言模型",
        length=length,
        n_spans=n_spans,
        section=sec,
        material_name=mat[0],
        E=mat[1],
        rho=mat[2],
        lane=extract_lane(text),
        lane_pk_main=extract_lane_pk_main(text),
    )
    sup = extract_supports(text, length)
    if sup is not None:
        spec.supports = sup
    # 阶段 B4：弹性/弹簧支座刚度落到位置最接近的既有支座（不新增支座）。
    # 位置必须与某支座重合才生效；否则登记 note，不静默改到别处。
    spring = _spring_support(text, length)
    if spring:
        spos, sk = spring
        near = min(spec.supports, key=lambda s: abs(float(s.position) - spos))
        if abs(float(near.position) - spos) <= 1e-6:
            near.k = sk
        else:
            out_notes = notes if notes is not None else []
            out_notes.append(
                f"弹簧描述位置 {spos:g} m 无重合支座（既有支座 "
                + "/".join(f"{s.position:g}" for s in spec.supports)
                + " m），未设刚度")
    spec.loads = extract_loads(text, length)
    out_notes = notes if notes is not None else []
    _note_unsupported(text, length, n_spans, out_notes, spec)
    return guard_spec(spec, out_notes)


# ---------- 自然语言迭代修改 ----------
def _get_field(obj, field):
    if isinstance(field, tuple):
        return getattr(getattr(obj, field[0]), field[1])
    return getattr(obj, field)


def _set_field(obj, field, val):
    if isinstance(field, tuple):
        setattr(getattr(obj, field[0]), field[1], val)
    else:
        setattr(obj, field, val)


def _apply_dim(t: str, kw: str, target, field):
    m = re.search(
        kw + r"[\s:：为约]*?(改为|设为|变为|加大到|减小到|增加到|减少到|加|减)?\s*"
        r"([0-9]+(?:\.[0-9]+)?)\s*(毫米|mm|厘米|cm|米|m|M)?",
        t,
    )
    if not m:
        return
    val = _to_m(float(m.group(2)), m.group(3))
    verb = m.group(1) or ""
    cur = _get_field(target, field)
    if "到" in verb or verb in ("改为", "设为", "变为"):
        new = val
    elif "减" in verb:
        new = cur - val
    elif "加" in verb:
        new = cur + val
    else:
        new = val
    _set_field(target, field, max(new, 1e-4))


def modify(text: str, spec: ModelSpec, notes: list[str] | None = None) -> ModelSpec:
    from units_guard import guard_spec

    s = spec.model_copy(deep=True)
    t = text
    _apply_dim(t, r"(?:跨度|总长|长度|梁长)", s, "length")
    _apply_dim(t, r"(?:截面高|截面高度|梁高|高度|高)", s, ("section", "h"))
    _apply_dim(t, r"(?:截面宽|截面宽度|梁宽|宽度|宽)", s, ("section", "b"))
    if re.search(r"添加|加|施加", t) and re.search(r"集中力|集中荷载|点荷载|kN|千牛", t):
        pm = re.search(r"([0-9]+(?:\.[0-9]+)?)\s*(?:kN|千牛|kn|KN)(?!/m)", t)
        if pm:
            val = float(pm.group(1))
            pos = None
            pmm = re.search(r"([0-9]+(?:\.[0-9]+)?)\s*米\s*处", t)
            if pmm:
                pos = float(pmm.group(1))
            if "跨中" in t:
                pos = s.length / 2.0
            s.loads.append(Load(type="point", value=val, position=pos))
    if re.search(r"去掉|删除|移除", t) and re.search(r"集中力|荷载", t):
        if "集中" in t:
            s.loads = [l for l in s.loads if l.type != "point"]
        else:
            s.loads = []
    return guard_spec(s, notes if notes is not None else [])


# ---------- 统一入口 ----------
def parse_nl(text: str, prev: ModelSpec | None = None, llm_config=None):
    """
    自然语言 → ModelSpec。

    返回 (spec, source, diag)：
      source ∈ {'llm', 'llm(mod)', 'rule', 'rule(mod)', 'rule(llm失败回退)'}
      diag    —— LLMResult | None，携带原始输出、失败原因、默认值提示（供界面显示）

    LLM 与规则的配合策略：
      - 配了 key → 优先 LLM（含上下文修改），**失败一律回退规则解析**，不静默吞错；
      - 没配 key 或 LLM 不可用 → 规则解析（离线可用）。
    """
    from llm_parser import LLMConfig, LLMResult, parse_with_llm

    diag: LLMResult | None = None

    # 兼容旧的 dict 形式配置
    if isinstance(llm_config, dict):
        llm_config = LLMConfig(
            api_key=llm_config.get("api_key", ""),
            base_url=llm_config.get("base_url", "https://api.deepseek.com"),
            model=llm_config.get("model", "deepseek-chat"),
        )

    if llm_config is not None and getattr(llm_config, "api_key", ""):
        # 有 prev 且句子像"修改"，就把当前模型一起发给 LLM 做上下文修改
        is_mod = bool(re.search(r"改|加大|减小|增加|减少|添加|去掉|删除|设为|变为|调整", text))
        diag = parse_with_llm(text, llm_config, prev=prev if (prev is not None and is_mod) else None)
        if diag.ok and diag.spec is not None:
            return diag.spec, ("llm(mod)" if is_mod and prev is not None else "llm"), diag

    # 回退：规则解析（含迭代修改）。规则路径同样过单位哨兵，
    # 触发的换算提示要带出去——否则用户看到跨度变成 120 m 却不知道为什么。
    notes: list[str] = []
    if prev is not None and re.search(r"改|加大|减小|增加|减少|添加|去掉|删除|设为|变为|调整", text):
        try:
            spec = modify(text, prev, notes)
            return spec, ("rule(llm失败回退)" if diag else "rule(mod)"), _rule_diag(diag, notes)
        except Exception:
            # 修改指令未生效会静默落到 parse_full 重建——必须留痕，否则用户
            # 以为「改 X」生效了，实际是全新模型。
            notes.append("修改指令未生效，已按整段描述重新建模（非增量修改）")
    spec = parse_full(text, notes)
    return spec, ("rule(llm失败回退)" if diag else "rule"), _rule_diag(diag, notes)


def _rule_diag(llm_diag, notes: list[str]):
    """规则路径的诊断对象：保留 LLM 失败原因，并带上哨兵提示。

    原先规则路径返回 `diag=None`，界面拿不到"替你改了什么"，只能靠猜。
    这里用与 LLM 诊断同构的 `Diag`（ok/notes/error/raw 四个字段），
    界面代码不必分叉。
    """
    if not notes:
        return llm_diag
    from model_doc import Diag

    if llm_diag is None:
        return Diag(ok=True, notes=notes)
    return Diag(ok=False, notes=notes, error=llm_diag.error, raw=llm_diag.raw)
