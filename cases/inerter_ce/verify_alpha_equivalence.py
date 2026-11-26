"""端口等效 != 内部物理等效：不同 (alpha, m2) 组合给出同一 b=alpha^2*m2。

AOD 的 CE 质量放大里，"等效 800 kg"只约束了端口惯容 b；真实质量 m2 和
放大比 alpha 仍然各自是物理可观测量：
  - 辅助行程  u2 = alpha * u1            (随 alpha 变化)
  - 辅助受力  F2 = m2 * alpha * a1 = (b/alpha) * a1   (随 alpha 变化)
  - 端口受力  F_port = alpha * F2 = b * a1            (与 alpha 无关)

原生 INERTER b=800 只有端口本构 F=b*a，没有内部质量/行程概念。

三方数据：aod_no_spring(alpha=4)、aod_alpha2、aod_alpha3 的 ANSYS 真跑 CSV。
"""
from __future__ import annotations

import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
B_TARGET = 800.0
K1 = 100000.0
M1 = 1000.0
F_TOL = 1e-6          # alpha=3 用 88.8889 kg，ANSYS 频率有 ~3e-8 舍入差
RATIO_TOL = 1e-5


def read_row(name: str) -> tuple[float, float, float]:
    p = HERE / name
    if not p.exists():
        raise SystemExit(f"missing {p}")
    rows = [ln.split() for ln in p.read_text().splitlines() if ln.strip()]
    return float(rows[0][1]), float(rows[0][2]), float(rows[0][3])


def main() -> None:
    expected_f = math.sqrt(K1 / (M1 + B_TARGET)) / (2 * math.pi)
    cases = [("alpha=4", 4.0, "aod_no_spring_modal.csv"),
             ("alpha=2", 2.0, "aod_alpha2_modal.csv"),
             ("alpha=3", 3.0, "aod_alpha3_modal.csv")]
    print(f"closed-form port f = {expected_f:.9f} Hz  (b={B_TARGET:g} kg)")
    print(f"{'case':<10}{'m2':>10}{'f_ANSYS':>14}{'u2/u1':>10}{'b=alpha²m2':>12}")
    for label, alpha, csv in cases:
        f, u1, u2 = read_row(csv)
        m2 = B_TARGET / (alpha * alpha)
        ratio = u2 / u1
        if not math.isclose(f, expected_f, rel_tol=F_TOL):
            raise SystemExit(f"{label}: f={f:.12g} != {expected_f:.12g}")
        if not math.isclose(ratio, alpha, rel_tol=RATIO_TOL):
            raise SystemExit(f"{label}: u2/u1={ratio:.12g} != {alpha}")
        print(f"{label:<10}{m2:9.4f}kg{f:13.9f}{ratio:10.5f}{alpha*alpha*m2:12.4f}")

    # 内部量与端口量的解析对照（取同一个主位移幅值）
    u1 = 0.01
    a1 = (2 * math.pi * expected_f) ** 2 * u1
    print(f"\nsame port: F_port = b*a1 = {B_TARGET*a1:.4f} N")
    for label, alpha, _ in cases:
        m2 = B_TARGET / (alpha * alpha)
        f2 = m2 * alpha * a1          # 辅助质量实际受力
        print(f"  {label}: u2={alpha*u1:.4f} m, F2={f2:.4f} N, alpha*F2={alpha*f2:.4f} N")
    print("\n原生 INERTER b=800: 只有 F=b*a 端口本构，无内部质量/行程概念")
    print("PASS alpha_equivalence: same port response, different internal physics")


if __name__ == "__main__":
    main()
