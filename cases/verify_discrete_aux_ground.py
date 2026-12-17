"""D7 守卫：辅助质量接地弹簧/阻尼支路（k2/c2）。

覆盖：
  1. 自然语言解析与单位换算（N/m·N·s/m·kN/m·kN·s/m）
  2. 建模：仅 CE 存在时接 SPRING(0↔2)/DAMP(0↔2)，无 CE 给降级提示
  3. 端口基频折算 sqrt((k+α²·k2)/(m+α²·m2))/(2π)，k2=0 与旧口径逐位一致
  4. 拓扑图：辅助支路绕行，不横穿主质量块
  5. ModelDoc 端到端：自然语言 → summary → 跑探针 → 回读
"""
from __future__ import annotations

import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from discrete_nl import parse_discrete_nl, port_frequency  # noqa: E402
from discrete_solve import modal_frequency, probe_available  # noqa: E402
from discrete_topology import topology_svg  # noqa: E402
from model_doc import ModelDoc  # noqa: E402

_OK = 0
_FAIL = 0
_SKIP = 0

TXT = ("主质量 1000kg，弹簧刚度 1e5 N/m，阻尼器 400 N·s/m，变速比 3、辅助质量 50kg，"
       "辅助质量通过弹簧1e3 N/m、阻尼阻尼器 40 N·s/m与地面连接，"
       "位移相关变速比：小于0.05m取3、大于0.2m取5，X 向，简谐激励 10000N 频率 2Hz")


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
    # ---- 1. 解析与单位 ----
    m, p, notes = parse_discrete_nl(TXT)
    check("k2 解析 (1e3 N/m)", abs(p["k2"] - 1000.0) < 1e-9, str(p["k2"]))
    check("c2 解析 (40 N·s/m)", abs(p["c2"] - 40.0) < 1e-9, str(p["c2"]))
    check("主弹簧未被误当 k2", abs(p["k"] - 1e5) < 1e-9, str(p["k"]))
    check("主阻尼未被误当 c2", abs(p["c"] - 400.0) < 1e-9, str(p["c"]))
    check("模型自洽", m.validate_model() == [], str(m.validate_model()))
    _, p_kN, _ = parse_discrete_nl(
        "主质量 100kg 变速比 2 辅助质量 10kg "
        "辅助质量通过弹簧 2kN/m、阻尼 0.5kN·s/m 接地")
    check("kN/m 换算", abs(p_kN["k2"] - 2000.0) < 1e-9, str(p_kN["k2"]))
    check("kN·s/m 换算", abs(p_kN["c2"] - 500.0) < 1e-9, str(p_kN["c2"]))

    # ---- 2. 建模 ----
    kinds = [(e.kind.value, e.n1, e.n2, e.param) for e in m.elements]
    check("辅助接地弹簧 SPRING(0↔2)",
          ("SPRING", 0, 2, 1000.0) in kinds, str(kinds))
    check("辅助接地阻尼 DAMP(0↔2)",
          ("DAMP", 0, 2, 40.0) in kinds, str(kinds))
    m0, _, n0 = parse_discrete_nl("主质量 100kg 辅助质量 10kg 通过弹簧 500N/m 接地")
    check("无 CE 时不建辅助支路",
          all(not (e.n1 == 0 and e.n2 == 2) for e in m0.elements))
    check("无 CE 给降级提示", any("辅助支路未接入" in s for s in n0), str(n0))
    _, pm, _ = parse_discrete_nl("辅助质量 50kg")
    check("孤立辅助质量不误认主质量", pm["m"] == 1000.0 and pm["m2"] == 50.0,
          f"m={pm['m']} m2={pm['m2']}")

    # ---- 3. 基频折算 ----
    expect = math.sqrt((1e5 + 9 * 1000) / (1000 + 9 * 50)) / (2 * math.pi)
    f = modal_frequency(m)
    check("端口基频含 α²·k2", abs(f - expect) < 1e-12, f"{f} vs {expect}")
    check("闭式与参数口径一致",
          abs(port_frequency(1000, 1e5 + 9 * 1000, 9 * 50) - f) < 1e-12)
    m_old, _, _ = parse_discrete_nl(
        "主质量 1000kg 弹簧 1e5 N/m 变速比 3 辅助质量 50kg")
    f_old = modal_frequency(m_old)
    check("k2=0 旧口径逐位不变",
          f_old == math.sqrt(1e5 / (1000 + 9 * 50)) / (2 * math.pi),
          str(f_old))

    # ---- 4. 拓扑图绕行 ----
    svg = topology_svg(m, width=680)
    root = ET.fromstring(svg)
    springs = [e for e in root.iter() if e.get("data-kind") == "spring"]
    check("两条弹簧都画出", len(springs) == 2, str(len(springs)))
    def ys(el):
        return [float(pair.split(",")[1]) for pair in el.get("points", "").split()]
    aux = [el for el in springs if ys(el) and min(ys(el)) > 200]
    check("辅助接地弹簧绕行到下方", len(aux) == 1,
          str([[min(ys(e)), max(ys(e))] for e in springs]))
    check("主弹簧仍在节点行", len(springs) - len(aux) == 1)

    # ---- 5. ModelDoc 端到端 ----
    doc, src, _ = ModelDoc.from_text(TXT)
    doc.build()
    check("ModelDoc 路由离散", doc.kind == "discrete" and src.startswith("rule"))
    summary = "\n".join(doc.summary()["lines"])
    check("摘要含辅助接地", "辅助质量接地" in summary and "1000 N/m" in summary, summary[:400])
    check("摘要基频与闭式一致", f"{expect:.4g}" in summary, summary[:500])
    if not probe_available():
        skip("探针端到端回读", "本机未编译 inerter_td_probe")
    else:
        # 产物写项目 out/（gitignore）。沙箱禁止写盘时按 CI 同口径 SKIP。
        try:
            res = doc.solve(out_dir=ROOT / "out" / "verify_aux_ground",
                            dat_name="aux_ground")
        except (PermissionError, OSError) as e:
            skip("探针端到端回读", f"产物目录不可写：{e}")
        else:
            check("求解收敛", res.converged, res.error)
            check("步数 > 0", res.n > 0, str(res.n))
            check("结果频率 = 闭式", abs(res.frequency - expect) < 1e-12,
                  str(res.frequency))
            check("CE 内部状态可读", len(res.u2) == res.n,
                  f"{len(res.u2)} vs {res.n}")

    print(f"结果：{_OK} 通过 / {_FAIL} 失败 / {_SKIP} 跳过")
    sys.exit(1 if _FAIL else 0)


if __name__ == "__main__":
    main()
