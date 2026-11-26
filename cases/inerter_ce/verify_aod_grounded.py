"""验证：AOD 的 CE 质量放大（去掉附加弹簧/阻尼）== 接地惯容 b = alpha^2 * m2。

三方对照：
  1) ANSYS 180 真跑 aod_no_spring.inp -> aod_no_spring_modal.csv
  2) FEM-Eigen discrete_elements_probe.exe 的 AOD_GROUNDED 行（内核 INERTER）
  3) 闭式 sqrt(k1/(m1 + alpha^2*m2))/(2*pi)

只允许 1 个自由度：CE 把辅助质量节点完全缩聚到主节点，等效为接地惯容。
"""
from __future__ import annotations

import math
import re
import subprocess
from pathlib import Path

HERE = Path(__file__).resolve().parent
CSV = HERE / "aod_no_spring_modal.csv"
PROBE = Path("D:/AI-work/FEM-Eigen/build/discrete_elements_probe.exe")

M1 = 1000.0
K1 = 100000.0
M2 = 50.0
ALPHA = 4.0
TOL = 1e-8


def main() -> None:
    b = ALPHA * ALPHA * M2                       # 800 kg
    expected = math.sqrt(K1 / (M1 + b)) / (2 * math.pi)

    if not CSV.exists():
        raise SystemExit(f"missing {CSV} - run ANSYS180 with aod_no_spring.inp first")
    rows = [ln.split() for ln in CSV.read_text().splitlines() if ln.strip()]
    if len(rows) < 1:
        raise SystemExit("empty modal csv")
    f_ansys = float(rows[0][1])
    u1, u3 = float(rows[0][2]), float(rows[0][3])
    ratio = u3 / u1

    if not PROBE.exists():
        raise SystemExit(f"missing {PROBE}")
    out = subprocess.run([str(PROBE)], capture_output=True, text=True, timeout=120).stdout
    m = re.search(r"AOD_GROUNDED b=(\S+) f=(\S+)", out)
    if not m:
        raise SystemExit("AOD_GROUNDED line not found in probe output")
    b_kernel, f_kernel = float(m.group(1)), float(m.group(2))

    assert abs(b_kernel - b) < 1e-9, (b_kernel, b)
    for name, f in (("ANSYS", f_ansys), ("KERNEL", f_kernel)):
        if not math.isclose(f, expected, rel_tol=TOL, abs_tol=0.0):
            raise SystemExit(f"{name} f={f:.12g} != closed form {expected:.12g}")
    if not math.isclose(ratio, ALPHA, rel_tol=1e-8):
        raise SystemExit(f"CE ratio u3/u1={ratio:.12g} != {ALPHA}")

    print(f"AOD CE (no secondary spring) == grounded INERTER")
    print(f"  b = alpha^2*m2 = {ALPHA}^2*{M2:g} = {b:g} kg")
    print(f"  f_closed={expected:.12g} Hz  f_ansys={f_ansys:.12g} Hz  "
          f"f_kernel={f_kernel:.12g} Hz")
    print(f"  u3/u1={ratio:.12g} (kinematic amplification), "
          f"mass amplification={ALPHA**2:g}x")
    print("PASS aod_grounded_equivalence")


if __name__ == "__main__":
    main()
