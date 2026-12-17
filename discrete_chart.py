"""离散机构结果的纯数据整理函数（不依赖 Streamlit，便于 CI 离线守卫）。"""
from __future__ import annotations


def ratio_series(res) -> dict[str, list[float]]:
    """把 T3 变速比序列按规则语义拆成 {rm: [...], rk: [...], rc: [...]}。

    rm=辅助质量、rk=变速弹簧、rc=变速阻尼（由 CE 从属节点单元类型推断，
    见 discrete_solve.ratio_labels）；未标注语义时退化为 r{idx}。
    多规则时内核每步交错输出 n_rules 条 T3（read_csv 记入 ratio_rule），
    直接整段画图会出现 len(ratios)=n_rules*steps ≠ len(t) 的错位；
    单规则旧格式 ratio_rule 为空，退化为 {"rm": ratios}。
    """
    if not res.ratios:
        return {}
    if not res.ratio_rule:
        return {"rm": list(res.ratios)}
    labels = getattr(res, "ratio_labels", {}) or {}
    out: dict[str, list[float]] = {}
    for r, v in zip(res.ratio_rule, res.ratios):
        name = labels.get(r) or f"r{r}"
        out.setdefault(name, []).append(v)
    return out
