"""E2 守卫：三支路位移相关变速比机构（辅助质量 / 变速弹簧 / 变速阻尼）。

覆盖：
  1. 自然语言解析：k_var/c_var + 三组位移相关变速比折线，主弹簧/主阻尼不误伤
  2. 建模：3 条 CE + 3 条 VarRatio + 变速弹簧(0↔3) / 变速阻尼(0↔4)
  3. 端口基频折算 sqrt((k+rm2²·k_var)/(m+rm1²·m2))/(2π)
  4. to_cfg 多规则导出（VARRATIO=3 + 编号键 VR_*_i），单规则旧格式逐位不变
  5. 端到端：跑 inerter_td_probe 回读 n_rules=3 + 三条 rm 序列（初态=各 rLo）
"""
from __future__ import annotations

import math
import sys
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from discrete_nl import parse_discrete_nl, port_frequency  # noqa: E402
from discrete_solve import modal_frequency, probe_available  # noqa: E402
from model_doc import ModelDoc  # noqa: E402

_OK = 0
_FAIL = 0
_SKIP = 0

TXT = ("主质量 1000kg，弹簧刚度 1e5 N/m，阻尼器 400 N·s/m，"
       "变速比 3、辅助质量 50kg，"
       "主质量通过位移相关变速比：小于0.05m取2、大于0.2m取3连接弹簧1e3 N/m、"
       "通过位移相关变速比：小于0.05m取2.5、大于0.2m取3.5，阻尼器 40 N·s/m与地面连接，"
       "位移相关变速比：小于0.05m取3、大于0.2m取5，"
       "X 向，简谐激励 10000N 频率 2Hz")


def check(name: str, cond: bool, detail: str = "") -> None:
    global _OK, _FAIL
    if cond:
        _OK += 1
        print(f"PASS {name}")
    else:
        _FAIL += 1
        print(f"FAIL {name}" + (f"  → {detail}" if detail else ""))


def skip(name: str, why: str) -> None:
    global _SKIP
    _SKIP += 1
    print(f"SKIP {name}（{why}）")


def main() -> None:
    m, p, notes = parse_discrete_nl(TXT)

    # ---- 1. 解析 ----
    check("k_var 解析 (1e3 N/m)", abs(p["k_var"] - 1000.0) < 1e-9, str(p["k_var"]))
    check("c_var 解析 (40 N·s/m)", abs(p["c_var"] - 40.0) < 1e-9, str(p["c_var"]))
    check("CE1 折线 3→5", p["var_points"] == [(0.05, 3.0), (0.2, 5.0)],
          str(p["var_points"]))
    check("CE2 折线 2→3", p["var_points_k"] == [(0.05, 2.0), (0.2, 3.0)],
          str(p["var_points_k"]))
    check("CE3 折线 2.5→3.5", p["var_points_c"] == [(0.05, 2.5), (0.2, 3.5)],
          str(p["var_points_c"]))
    check("主弹簧不被误当变速弹簧", abs(p["k"] - 1e5) < 1e-9, str(p["k"]))
    check("主阻尼不被误当变速阻尼", abs(p["c"] - 400.0) < 1e-9, str(p["c"]))
    check("辅助接地 k2/c2 不触发", abs(p["k2"]) < 1e-9 and abs(p["c2"]) < 1e-9,
          f"k2={p['k2']} c2={p['c2']}")
    check("模型自洽", m.validate_model() == [], str(m.validate_model()))

    # ---- 2. 建模 ----
    check("3 条 CE", len(m.ces) == 3, str(len(m.ces)))
    check("3 条 VarRatio", len(m.var_ratios) == 3, str(len(m.var_ratios)))
    kinds = [(e.kind.value, e.n1, e.n2, e.param) for e in m.elements]
    check("变速弹簧 SPRING(0↔3)", ("SPRING", 0, 3, 1000.0) in kinds, str(kinds))
    check("变速阻尼 DAMP(0↔4)", ("DAMP", 0, 4, 40.0) in kinds, str(kinds))
    ce2 = next(ce for ce in m.ces if any(t.node == 3 for t in ce.terms))
    ce3 = next(ce for ce in m.ces if any(t.node == 4 for t in ce.terms))
    check("CE2 主节点系数 = rLo 2.0",
          abs(next(t.coef for t in ce2.terms if t.node == 1) - 2.0) < 1e-9)
    check("CE3 主节点系数 = rLo 2.5",
          abs(next(t.coef for t in ce3.terms if t.node == 1) - 2.5) < 1e-9)
    check("变速比规则绑定各自 CE",
          {vr.ce_id for vr in m.var_ratios} == {ce.id for ce in m.ces})

    # ---- 3. 基频折算 ----
    f = modal_frequency(m)
    expect = math.sqrt((1e5 + 2.0 ** 2 * 1e3) / (1000 + 3.0 ** 2 * 50)) / (2 * math.pi)
    check("三支路基频闭式", abs(f - expect) < 1e-12, f"{f} vs {expect}")
    check("阻尼不参与基频", abs(f - math.sqrt(104000.0 / 1450.0) / (2 * math.pi)) < 1e-12)

    # ---- 4. to_cfg 多规则 ----
    cfg = m.to_cfg(dt=0.02, tend=2.4, cnode=1, cdof=1, freq=2.0)
    check("VARRATIO=3", "VARRATIO=3" in cfg)
    check("编号键 VR_CE_1/2/3",
          "VR_CE_1=0" in cfg and "VR_CE_2=1" in cfg and "VR_CE_3=2" in cfg, cfg[-200:])
    # 单规则旧格式逐位不变
    m1, _, _ = parse_discrete_nl(
        "主质量 1000kg，弹簧 1e5 N/m，变速比 3、辅助质量 50kg，"
        "位移相关变速比：小于0.05m取3、大于0.2m取5")
    cfg1 = m1.to_cfg(dt=0.02, tend=2.4, cnode=1, cdof=1, freq=2.0)
    check("单规则旧格式 VARRATIO=1 VR_CE=0",
          "VARRATIO=1 VR_CE=0 VR_TERM=0" in cfg1, cfg1[:120])

    # ---- 5. ModelDoc 端到端 ----
    doc, src, _ = ModelDoc.from_text(TXT)
    doc.build()
    check("ModelDoc 路由 discrete", doc.kind == "discrete" and src.startswith("rule"))
    summary = "\n".join(doc.summary()["lines"])
    check("摘要含变速弹簧/阻尼",
          "变速弹簧 1000 N/m" in summary and "变速阻尼 40 N·s/m" in summary,
          summary[:500])
    check("摘要基频 = 闭式", f"{expect:.4g}" in summary, summary[:500])
    if not probe_available():
        skip("探针端到端回读", "本机未编译 inerter_td_probe")
    else:
        try:
            res = doc.solve(out_dir=ROOT / "out" / "verify_multi_var",
                            dat_name="multi")
        except (PermissionError, OSError) as e:
            skip("探针端到端回读", f"产物目录不可写：{e}")
        else:
            check("求解收敛", res.converged, res.error)
            check("n_rules=3", res.n_rules == 3, str(res.n_rules))
            check("rm 序列 = 3×n", len(res.ratios) == 3 * res.n,
                  f"{len(res.ratios)} vs {3 * res.n}")
            d: dict[int, list[float]] = defaultdict(list)
            for idx, r in zip(res.ratio_rule, res.ratios):
                d[idx].append(r)
            check("rm0 初态=3（辅助质量 rLo）", abs(d[0][0] - 3.0) < 1e-9, str(d[0][0]))
            check("rm1 初态=2（变速弹簧 rLo）", abs(d[1][0] - 2.0) < 1e-9, str(d[1][0]))
            check("rm2 初态=2.5（变速阻尼 rLo）", abs(d[2][0] - 2.5) < 1e-9, str(d[2][0]))

    print(f"结果：{_OK} 通过 / {_FAIL} 失败 / {_SKIP} 跳过")
    sys.exit(1 if _FAIL else 0)


if __name__ == "__main__":
    main()
