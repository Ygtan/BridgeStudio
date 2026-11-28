#!/usr/bin/env python3
"""离散机构自然语言解析守卫（D2）：分类路由 / 全类型解析 / 构建 / 导出 / 端到端。

覆盖：
  1. 分类路由：惯容/阻尼器/变速器/质量点等强词 → discrete；「弹簧支座」不误伤桥型。
  2. 全类型解析：质量/弹簧/阻尼/惯容/变速器 CE/位移相关变速比/方向/激励，
     以及单位换算（吨→kg、kN/m→N/m、kN→N）。
  3. build_discrete_model：无变速器=质量+弹簧(+阻尼+惯容)接地振子；
     有变速器=CE u2=alpha·u1 + 辅助质量。
  4. ModelDoc.from_text 路由到 discrete kind，validate 空、summary 含端口基频。
  5. 端到端：解析 → DiscreteModel → to_dat/to_cfg → inerter_td_probe 跑出时程。
"""
from __future__ import annotations

import subprocess
import sys
import tempfile
from pathlib import Path

_BRIDGESTUDIO = Path(__file__).resolve().parent.parent
if str(_BRIDGESTUDIO) not in sys.path:
    sys.path.insert(0, str(_BRIDGESTUDIO))

from discrete_nl import (  # noqa: E402
    build_discrete_model,
    extract_discrete_params,
    is_discrete_text,
    parse_discrete_nl,
    port_frequency,
)
from model_doc import ModelDoc  # noqa: E402

_PASS = 0
_FAIL = 0


def check(name: str, cond: bool, detail: str = "") -> None:
    global _PASS, _FAIL
    if cond:
        _PASS += 1
        print(f"  PASS  {name}")
    else:
        _FAIL += 1
        print(f"  FAIL  {name}  {detail}")


def test_classify() -> None:
    print("== 分类路由 ==")
    check("惯容/阻尼器/变速器 → discrete",
          is_discrete_text("质量100kg 弹簧2000N/m 惯容50kg 阻尼器10 N·s/m 变速比3"))
    check("质量点/质量块 → discrete", is_discrete_text("质量点 500kg 弹簧 1e4 N/m"))
    check("TMD → discrete", is_discrete_text("TMD 减振，质量 200kg"))
    check("弹簧支座不误伤", not is_discrete_text("20m处弹簧支座刚度2e6 N/m"))

    doc, source, _ = ModelDoc.from_text(
        "主质量 1000kg，弹簧刚度 1e5 N/m，阻尼器 400 N·s/m，变速比 3、辅助质量 50kg")
    check("from_text 路由到 discrete kind", doc.kind == "discrete")
    check("source 标记 rule(离散机构)", source == "rule(离散机构)")

    doc2, _, _ = ModelDoc.from_text("跨度30米简支梁，20m处弹簧支座刚度2e6 N/m")
    check("弹簧支座仍走 beam 桥型", doc2.kind == "beam")


def test_parse_units() -> None:
    print("== 全类型解析 + 单位换算 ==")
    p, _ = extract_discrete_params(
        "主质量 2吨，弹簧刚度 200 kN/m，阻尼器 5 kN·s/m，惯容 0.5吨，"
        "变速比 4、辅助质量 100kg，竖向，简谐激励 50kN 频率 3Hz，"
        "步长 0.01s 总长 5s")
    check("吨→kg（主质量）", abs(float(p["m"]) - 2000.0) < 1e-9, str(p["m"]))
    check("kN/m→N/m（弹簧）", abs(float(p["k"]) - 200000.0) < 1e-9, str(p["k"]))
    check("阻尼系数", abs(float(p["c"]) - 5000.0) < 1e-9, str(p["c"]))
    check("吨→kg（惯容）", abs(float(p["b"]) - 500.0) < 1e-9, str(p["b"]))
    check("变速比 alpha", abs(float(p["alpha"]) - 4.0) < 1e-9, str(p["alpha"]))
    check("辅助质量 m2", abs(float(p["m2"]) - 100.0) < 1e-9, str(p["m2"]))
    check("竖向 → dof=2", int(p["dof"]) == 2, str(p["dof"]))
    check("kN→N（激励）", abs(float(p["F"]) - 50000.0) < 1e-9, str(p["F"]))
    check("频率 freq", abs(float(p["freq"]) - 3.0) < 1e-9, str(p["freq"]))
    check("步长 dt", abs(float(p["dt"]) - 0.01) < 1e-9, str(p["dt"]))
    check("总长 tend", abs(float(p["tend"]) - 5.0) < 1e-9, str(p["tend"]))


def test_build() -> None:
    print("== build_discrete_model ==")
    # 无变速器：质量 + 弹簧 + 阻尼 + 惯容（PORT）
    m = build_discrete_model({
        "m": 1000.0, "k": 1.0e5, "c": 400.0, "b": 300.0,
        "alpha": None, "m2": 50.0, "var_points": [], "dof": 1, "F": 0.0,
    })
    kinds = [e.kind.value for e in m.elements]
    check("无变速器含 INERTER（PORT）", "INERTER" in kinds, str(kinds))
    check("无变速器不含 CE", not m.ces)

    # 有变速器：CE u2 = alpha·u1 + 辅助质量，不另建 PORT 惯容
    m2 = build_discrete_model({
        "m": 1000.0, "k": 1.0e5, "c": 0.0, "b": 0.0,
        "alpha": 3.0, "m2": 50.0,
        "var_points": [(0.05, 3.0), (0.2, 5.0)], "dof": 1, "F": 0.0,
    })
    check("有变速器建 1 条 CE", len(m2.ces) == 1)
    ce = m2.ces[0]
    coefs = {t.node: t.coef for t in ce.terms}
    check("CE 系数：主节点 alpha、辅助节点 -1",
          abs(coefs.get(1, 0) - 3.0) < 1e-9 and abs(coefs.get(2, 0) + 1.0) < 1e-9,
          str(coefs))
    check("位移相关变速比绑定 CE", len(m2.var_ratios) == 1
          and m2.var_ratios[0].points == [(0.05, 3.0), (0.2, 5.0)])
    check("有变速器不含 PORT INERTER",
          all(e.kind.value != "INERTER" for e in m2.elements))

    # 端口基频闭式
    f0 = port_frequency(1000.0, 1.0e5, 0.0)
    check("端口基频闭式 sqrt(k/m)/2π", abs(f0 - 1.5915494309189535) < 1e-9, str(f0))


def test_modeldoc() -> None:
    print("== ModelDoc.from_text 集成 ==")
    doc, _, diag = ModelDoc.from_text(
        "主质量 1000kg，弹簧刚度 1e5 N/m，阻尼器 400 N·s/m，变速比 3、辅助质量 50kg，"
        "位移相关变速比：小于0.05m取3、大于0.2m取5，X 向，简谐激励 10000N 频率 2Hz")
    check("validate 为空", not doc.validate(), str(doc.validate()))
    sm = doc.summary()
    check("summary 含端口基频", any("端口基频" in ln for ln in sm["lines"]))
    check("summary 含变速器", any("变速器" in ln for ln in sm["lines"]))
    dat = doc.to_dat()
    check("to_dat 含 *CE", "*CE" in dat)
    check("to_dat 含离散单元 *ET", "1001 SPRING" in dat and "1003 DAMP" in dat)
    # to_cfg 由 DiscreteModel 提供；这里验证 doc.model 能导出含 VARRATIO 的 cfg
    cfg = doc.model.to_cfg(dt=0.02, tend=2.4, cnode=1, cdof=1, freq=2.0)
    check("to_cfg 含 VARRATIO", "VARRATIO=1" in cfg)


def test_end_to_end() -> None:
    print("== 端到端（解析 → 导出 → 探针跑时程）==")
    probe = Path("D:/AI-work/FEM-Eigen/build/inerter_td_probe.exe")
    if not probe.is_file():
        print("  SKIP  未找到 inerter_td_probe.exe，跳过端到端")
        return
    # 简单接地振子（无变速器），带简谐激励。
    model, params, _ = parse_discrete_nl(
        "主质量 1000kg，弹簧刚度 1e5 N/m，X 向，简谐激励 10000N 频率 2Hz")
    with tempfile.TemporaryDirectory() as td:
        td = Path(td)
        dat_path = td / "m.dat"
        cfg_path = td / "m.cfg"
        csv_path = td / "m.csv"
        dat_path.write_text(model.to_dat(), encoding="ascii")
        cfg_path.write_text(model.to_cfg(
            dt=params["dt"], tend=params["tend"], cycles=params["cycles"],
            cnode=1, cdof=params["dof"], freq=params["freq"],
            model_path=str(dat_path)), encoding="ascii")
        r = subprocess.run([str(probe), str(cfg_path), str(csv_path)],
                           capture_output=True, text=True)
        check("探针 exit=0", r.returncode == 0, f"stderr={r.stderr[-200:]}")
        rows = [ln for ln in csv_path.read_text().splitlines()
                if ln.startswith("T,")]
        check("CSV 产生位移时程 T 行", len(rows) > 0, f"rows={len(rows)}")


if __name__ == "__main__":
    test_classify()
    test_parse_units()
    test_build()
    test_modeldoc()
    test_end_to_end()
    print(f"\n结果：{_PASS} PASS, {_FAIL} FAIL")
    sys.exit(1 if _FAIL else 0)
