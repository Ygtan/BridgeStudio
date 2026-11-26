"""演示：同一端口惯容 b=800 kg 的两种模拟方式（BridgeStudio 统一入口）。

方式 1 PORT：原生 INERTER，直接给 b —— 端口模型唯一确定，无内部概念。
方式 2 CE ：AOD 式质量放大，给 m2/alpha —— 端口相同，内部状态可选输出。

运行（不改文件）：
    python cases/inerter_ce/demo_two_modes.py

生成方式 2 的 ANSYS 算例（写到指定目录）：
    python cases/inerter_ce/demo_two_modes.py --ce-out <dir>
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
sys.path.insert(0, str(ROOT))

from inerter_modes import (  # noqa: E402
    CeMechanism,
    PortSpec,
    make_ce_case,
    make_port_model,
)

M, K = 1000.0, 100000.0
M2, ALPHA = 50.0, 4.0


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--ce-out", type=Path, help="写 CE 方式 .inp 的目录")
    args = ap.parse_args()

    port = PortSpec(m=M, k=K, b=CeMechanism(M2, ALPHA).b)
    print("=== 方式 1：原生 INERTER（端口 b） ===")
    print(f"  b = {port.b:g} kg,  f1 = {port.frequency:.9f} Hz")
    mdl = make_port_model(M, K, port.b)
    print(f"  模型：{len(mdl.elements)} 单元 = SPRING + MASS + INERTER")
    print("  .dat 片段：")
    for line in mdl.to_dat().splitlines():
        if "ET" in line or "EN" in line or "INERTER" in line:
            print("   ", line)

    print("\n=== 方式 2：CE 质量放大（真实 m2 + 放大比 alpha） ===")
    mech = CeMechanism(m2=M2, alpha=ALPHA)
    print(f"  m2={M2:g} kg, alpha={ALPHA:g}  →  b=alpha²m2={mech.b:g} kg")
    print(f"  端口 f1 = {mech.port(M, K).frequency:.9f} Hz（与方式 1 相同）")
    st = mech.internal_state(u1=0.01, a1=(2 * 3.141592653589793 * port.frequency) ** 2 * 0.01)
    print(f"  内部状态（可选输出）：u2={st['u2']:.4f} m, "
          f"F2={st['F2']:.4f} N, 端口力={st['F_port']:.4f} N, "
          f"质量放大={st['mass_amplification']:g}×")

    with_internal = True
    inp, _ = make_ce_case(M, K, M2, ALPHA, name="inerter_ce_demo",
                          with_internal=with_internal)
    print(f"  ANSYS .inp: with_internal={with_internal}, {len(inp.splitlines())} 行")

    if args.ce_out:
        args.ce_out.mkdir(parents=True, exist_ok=True)
        out = args.ce_out / "inerter_ce_demo.inp"
        out.write_text(inp, encoding="ascii", newline="\n")
        print(f"  已写出 {out}")


if __name__ == "__main__":
    main()
