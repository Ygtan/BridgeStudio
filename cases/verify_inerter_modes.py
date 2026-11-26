"""S4：惯容两种模拟方式统一入口守卫（离线，不依赖 ANSYS/内核）。

覆盖：
  1) 方式 PORT：make_port_model 导出 .dat 含原生 INERTER/BI=，且零污染字段正确；
  2) 方式 CE：CE 折算 b=alpha²m2 与 PORT 同端口频率；MASS21 UY 实常数位置正确；
  3) 内部状态：CE 专有（u2/F2/F_port），PORT 无内部概念；
  4) 可选输出：with_internal=True/False 的 .inp 是否输出 U2；
  5) 端口不变性：不同 (alpha, m2) 同 b → 同频率，但内部行程/受力不同；
  6) 负例：非正参数显式拒绝。

真跑对拍在 cases/inerter_ce/verify_aod_grounded.py 与 verify_alpha_equivalence.py。
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))

from inerter_modes import (  # noqa: E402
    CeMechanism,
    PortSpec,
    make_ce_case,
    make_port_model,
    write_ce_case,
)


def check(cond: bool, msg: str) -> None:
    if not cond:
        raise AssertionError(msg)


def main() -> None:
    m, k, b = 1000.0, 100000.0, 800.0

    # 1) 方式 PORT：原生 INERTER .dat
    model = make_port_model(m, k, b)
    dat = model.to_dat()
    check("INERTER" in dat, "PORT .dat missing INERTER etype")
    check("BI=800" in dat, "PORT .dat missing BI=800")
    check("SD=1" in dat, "PORT .dat missing SD=1 (UX)")
    check(len(model.elements) == 3, "PORT model should have spring+mass+inerter")
    check(any(e.inerter_b == b for e in model.elements), "PORT inerter_b not set")
    check(not any(e.spring_k == 0 for e in model.elements if e.etype == 1),
          "PORT spring has zero stiffness")

    # 2) 两种方式端口频率一致
    mech = CeMechanism(m2=50.0, alpha=4.0)
    check(math.isclose(mech.b, b, rel_tol=1e-12), "CE b != alpha^2*m2")
    f_port = PortSpec(m, k, b).frequency
    f_ce = mech.port(m, k).frequency
    check(math.isclose(f_port, f_ce, rel_tol=1e-12), "PORT/CE port frequency differs")
    check(math.isclose(f_port, 1.1862709057, rel_tol=1e-9),
          f"port frequency {f_port} != 1.1862709057")

    # 3) 内部状态：CE 专有
    st = mech.internal_state(u1=0.01, a1=0.5555556)
    check(math.isclose(st["u2"], 0.04, rel_tol=1e-12), "u2 != alpha*u1")
    check(math.isclose(st["F2"], 111.11112, rel_tol=1e-6), "F2 wrong")
    check(math.isclose(st["F_port"], 444.44448, rel_tol=1e-6), "F_port wrong")
    check(math.isclose(st["mass_amplification"], 16.0, rel_tol=1e-12),
          "mass amplification != 16")

    # 4) 可选内部输出
    inp_on, _ = make_ce_case(m, k, 50.0, 4.0, name="t", with_internal=True)
    inp_off, _ = make_ce_case(m, k, 50.0, 4.0, name="t", with_internal=False)
    check("CE,1,0,3,UY,-1,1,UX,4" in inp_on, "CE line missing")
    check("R,3,0,50,0,0,0,0" in inp_on, "MASS21 UY real constant wrong")
    check("*GET,U2" in inp_on, "with_internal=True should output U2")
    check("*GET,U2" not in inp_off, "with_internal=False must not output U2")
    check("CE,1,0,3,UY,-1,1,UX,4" in inp_off, "with_internal=False must keep CE")

    # 5) 端口不变性：同 b 不同 alpha
    for alpha, m2 in ((2.0, 200.0), (3.0, 800.0 / 9.0), (4.0, 50.0)):
        mm = CeMechanism(m2=m2, alpha=alpha)
        check(math.isclose(mm.b, b, rel_tol=1e-9), f"b drift at alpha={alpha}")
        check(math.isclose(mm.port(m, k).frequency, f_port, rel_tol=1e-9),
              f"port frequency drift at alpha={alpha}")
        st2 = mm.internal_state(u1=0.01, a1=0.5555556)
        check(math.isclose(st2["u2"], alpha * 0.01, rel_tol=1e-9),
              f"u2 should scale with alpha={alpha}")
        check(math.isclose(st2["F_port"], st["F_port"], rel_tol=1e-6),
              f"F_port should be invariant at alpha={alpha}")

    # 6) 负例
    for bad in ((0.0, 50.0), (4.0, 0.0), (-1.0, 50.0)):
        try:
            CeMechanism(m2=bad[1], alpha=bad[0])
        except ValueError:
            pass
        else:
            raise AssertionError(f"CeMechanism accepted non-positive {bad}")
    try:
        PortSpec(m=0.0, k=k, b=b)
    except ValueError:
        pass
    else:
        raise AssertionError("PortSpec accepted m=0")

    # 7) 写盘路径
    out = HERE / "_inerter_modes_selftest.inp"
    try:
        write_ce_case(out, m, k, 50.0, 4.0, with_internal=False)
        check(out.exists() and "ANTYPE,MODAL" in out.read_text(),
              "write_ce_case did not produce valid .inp")
    finally:
        if out.exists():
            out.unlink()

    print("PASS verify_inerter_modes: PORT/CE same port, CE internal optional, "
          "zero-pollution spec export")


if __name__ == "__main__":
    main()
