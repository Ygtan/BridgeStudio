"""D6 守卫：离散机构求解前拓扑图。

覆盖：
  1. 全类型图元（质量/弹簧/阻尼/惯容/接地/激励）都在 SVG 里且有 data-kind；
  2. CE 变速器与位移相关变速比标注正确；
  3. 多节点自动加宽、空模型不崩、SVG 可被 XML 解析器接受（不产出坏标签）；
  4. 图元数量与 .dat 单元数一致（拓扑图不漏画、不多画）。
"""
from __future__ import annotations

import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from discrete_nl import parse_discrete_nl  # noqa: E402
from discrete_spec import DiscreteModel, DiscreteNode  # noqa: E402
from discrete_topology import topology_svg  # noqa: E402

_OK = 0
_FAIL = 0


def check(name: str, cond: bool, detail: str = "") -> None:
    global _OK, _FAIL
    if cond:
        _OK += 1
        print(f"PASS {name}")
    else:
        _FAIL += 1
        print(f"FAIL {name}" + (f"  → {detail}" if detail else ""))


def kinds(svg: str) -> set[str]:
    root = ET.fromstring(svg)
    return {e.get("data-kind") for e in root.iter() if e.get("data-kind")}


def main() -> None:
    # ---- 1. 全类型接地振子 ----
    m, _, _ = parse_discrete_nl(
        "主质量 100kg，弹簧刚度 2000N/m，阻尼器 5N·s/m，惯容 30kg，"
        "X 向，简谐激励 100N 频率 2Hz")
    svg = topology_svg(m)
    check("SVG 可解析", ET.fromstring(svg).tag.endswith("svg"))
    ks = kinds(svg)
    for want in ("node", "ground", "mass", "spring", "damper", "inerter", "load"):
        check(f"图元 {want} 存在", want in ks, str(sorted(ks)))
    check("弹簧参数标注", "k=2000 N/m" in svg, svg[:200])
    check("阻尼参数标注", "c=5 N·s/m" in svg)
    check("惯容参数标注", "b=30 kg" in svg)
    check("激励标注含幅值", "F=100 N" in svg)
    n_spring = sum(1 for e in m.elements if e.kind.value == "SPRING")
    n_svg_spring = svg.count('data-kind="spring"')
    check("弹簧图元数 = 单元数",
          n_svg_spring == n_spring,
          f"{n_svg_spring} vs {n_spring}")

    # ---- 2. CE 变速器 + 位移相关变速比 ----
    m2, _, _ = parse_discrete_nl(
        "主质量 1000kg，弹簧刚度 1e5 N/m，阻尼器 400 N·s/m，"
        "变速比 3、辅助质量 50kg，位移相关变速比：小于0.05m取3、大于0.2m取5，"
        "X 向，简谐激励 10000N 频率 2Hz")
    svg2 = topology_svg(m2)
    check("CE 图元存在", "ce" in kinds(svg2))
    check("CE 放大比标注", "u2=3·u1" in svg2, svg2[-900:])
    check("位移相关变速比标注", "位移相关变速比" in svg2 and "0.05" in svg2)
    n_mass = sum(1 for e in m2.elements if e.kind.value == "MASS")
    n_svg_mass = svg2.count('data-kind="mass"')
    check("两个质量块都画出", n_svg_mass == n_mass,
          f"{n_svg_mass} vs {n_mass}")

    # ---- 3. 多节点自适应 + 空模型 ----
    wide = DiscreteModel(nodes=[DiscreteNode(id=i) for i in range(6)])
    svg3 = topology_svg(wide)
    vb = ET.fromstring(svg3).get("viewBox", "")
    check("多节点自动加宽", int(vb.split()[2]) > 920, vb)
    empty = topology_svg(DiscreteModel())
    check("空模型不崩且有提示", "尚无节点" in empty and ET.fromstring(empty).tag.endswith("svg"))

    # ---- 4. 界面接入（静态确认拓扑区块在求解按钮之前）----
    ui = (ROOT / "ui_discrete.py").read_text(encoding="utf-8")
    if ui.startswith('"""兼容 shim：'):
        # B3c-3：根目录 shim → bridgestudio/{result,report,ui}/ 实现文件
        _target = ui.split("实现已迁至 ", 1)[1].split("（", 1)[0].strip()
        _impl = ROOT / _target
        if _impl.is_file():
            ui = _impl.read_text(encoding="utf-8")
    i_topo = ui.index("机构拓扑（求解前核对）")
    i_solve = ui.index("求解（离散机构）")
    check("拓扑区块在求解按钮之前", i_topo < i_solve, f"{i_topo} vs {i_solve}")
    check("SVG 以 base64 img 内嵌", "data:image/svg+xml;base64" in ui)

    print(f"结果：{_OK} 通过 / {_FAIL} 失败")
    sys.exit(1 if _FAIL else 0)


if __name__ == "__main__":
    main()
