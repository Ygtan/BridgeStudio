"""用 ANSYS COMBIN14 + MASS21 + CE 验证 FEM-Eigen 原生 INERTER 单元。

物理系统（两自由度，单位 SI）：
    主质量 M=1 kg 经弹簧 K1=1000 N/m 接地；
    次节点经弹簧 K2=100 N/m 接地；
    两节点间接惯容 b=10 kg。

ANSYS 没有原生惯容单元。这里用 MASS21 辅助质量 b 配 CE 约束
    UX(3) - UX(1) + UX(2) = 0   →   u3 = u1 - u2
实现：CE 拉格朗日乘子把 b·a3 按系数分配到节点 1(-)/节点 2(+)，
正好是 F = b·(a1-a2) 的两端惯容。

判据：
  1) CE 恒等式逐模态成立；
  2) ANSYS(CE) 与 FEM-Eigen(原生 INERTER) 的固有频率和振型比一致；
  3) 第一阶相对位移放大 |u2/u1| ≈ 9.91 > 5。
"""

from __future__ import annotations

import math
import re
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
CASES = HERE.parent
ROOT = CASES.parent
sys.path.insert(0, str(CASES))

from env_config import ENV  # noqa: E402

INP = HERE / "inerter_ce.inp"
OUT = HERE / "inerter_ce.out"
CSV = HERE / "inerter_ce_modal.csv"
REPORT = HERE / "verify_ce_inerter_report.txt"
PROBE = ROOT.parent / "FEM-Eigen" / "build" / "discrete_elements_probe.exe"


def check(cond: bool, msg: str) -> None:
    if not cond:
        raise AssertionError(msg)


def analytic() -> tuple[list[float], list[float]]:
    """2x2 闭式：M·b·ω⁴ − (K1·b + K2·M + K2·b)·ω² + K1·K2 = 0。"""
    M, K1, K2, b = 1.0, 1000.0, 100.0, 10.0
    aa = M * b
    bb = -(K1 * b + K2 * M + K2 * b)
    cc = K1 * K2
    disc = bb * bb - 4.0 * aa * cc
    w2 = [(-bb - math.sqrt(disc)) / (2 * aa),
          (-bb + math.sqrt(disc)) / (2 * aa)]
    freqs = [math.sqrt(x) / (2 * math.pi) for x in w2]
    # 次节点无物理质量：K2·u2 = b·(a1−a2) = −bω²(u1−u2)
    ratios = [-b * x / (K2 - b * x) for x in w2]
    return freqs, ratios


def run_ansys() -> None:
    exe = ENV.ansys_exe
    check(exe is not None and Path(exe).is_file(), "ANSYS180.exe 不可用")
    r = subprocess.run(
        [str(exe), "-b", "-j", "inerter_ce", "-i", INP.name, "-o", OUT.name],
        cwd=HERE, capture_output=True, text=True, timeout=300)
    check(r.returncode == 0, f"ANSYS 失败: {r.stderr[-400:]}")
    check(CSV.is_file(), f"ANSYS 未写出 {CSV}")
    check("*** ERROR" not in OUT.read_text(encoding="utf-8", errors="ignore"),
          "ANSYS 输出含 ERROR")


def read_ansys() -> list[tuple[int, float, float, float, float]]:
    rows = []
    for line in CSV.read_text(encoding="utf-8").splitlines():
        p = line.split()
        if len(p) == 5 and p[0].rstrip(".").isdigit():
            rows.append((int(float(p[0])), *(float(x) for x in p[1:])))
    check(len(rows) == 2, f"ANSYS 模态行数 != 2: {rows}")
    check([r[0] for r in rows] == [1, 2], "ANSYS 模态编号不是 1,2")
    return rows


def read_fem() -> tuple[float, float, float, float]:
    check(PROBE.is_file(), f"未找到 {PROBE}，请先编译 FEM-Eigen")
    r = subprocess.run([str(PROBE)], capture_output=True, text=True, timeout=120)
    check(r.returncode == 0, f"probe 失败: {r.stderr[-400:]}")
    m = re.search(
        r"CE_REF\s+f1=([-\d.eE+]+)\s+f2=([-\d.eE+]+)\s+"
        r"r1=([-\d.eE+]+)\s+r2=([-\d.eE+]+)", r.stdout)
    check(m is not None, "probe 未输出 CE_REF 锚点行")
    return tuple(float(x) for x in m.groups())  # type: ignore[return-value]


def main() -> None:
    run_ansys()
    rows = read_ansys()
    f1, f2, r1, r2 = read_fem()
    af, ar = analytic()

    # 1) CE 恒等式：u3 = u1 - u2
    for mode, _f, u1, u2, u3 in rows:
        err = abs(u3 - (u1 - u2))
        check(err < 1e-8 * max(1.0, abs(u1), abs(u2)),
              f"mode {mode}: CE 恒等式误差 {err:g}")

    # 2) 频率 / 振型比三方一致（ANSYS CE vs FEM 原生 vs 闭式）
    lines = [
        "ANSYS 18.0 COMBIN14+MASS21+CE  vs  FEM-Eigen 原生 INERTER",
        "M=1kg  K1=1000N/m  K2=100N/m  b=10kg",
        "",
        f"{'mode':<6}{'f_ANSYS[Hz]':>16}{'f_FEM[Hz]':>16}{'f_exact[Hz]':>16}"
        f"{'u2/u1 ANSYS':>16}{'u2/u1 FEM':>16}{'u2/u1 exact':>16}",
    ]
    for i, (mode, fa, u1, u2, _u3) in enumerate(rows):
        ff = (f1, f2)[i]
        rr = (r1, r2)[i]
        ra = u2 / u1
        check(abs(fa - ff) < 1e-6 * max(1.0, fa),
              f"mode {mode}: 频率 ANSYS={fa} FEM={ff} 不一致")
        check(abs(fa - af[i]) < 1e-6 * max(1.0, fa),
              f"mode {mode}: 频率 ANSYS 偏离闭式 {af[i]}")
        check(abs(ra - rr) < 1e-5 * max(1.0, abs(rr)),
              f"mode {mode}: 振型比 ANSYS={ra} FEM={rr} 不一致")
        check(abs(ra - ar[i]) < 1e-5 * max(1.0, abs(ar[i])),
              f"mode {mode}: 振型比 ANSYS 偏离闭式 {ar[i]}")
        lines.append(
            f"{mode:<6}{fa:>16.9f}{ff:>16.9f}{af[i]:>16.9f}"
            f"{ra:>16.7f}{rr:>16.7f}{ar[i]:>16.7f}")

    # 3) 相对位移放大
    amp = abs(rows[0][3] / rows[0][2])
    check(amp > 5.0, f"一阶相对位移未放大: |u2/u1|={amp:.4f}")
    lines += [
        "",
        f"一阶相对位移放大 |u2/u1| = {amp:.4f}  (>5 判据通过)",
        "CE 约束逐模态成立；ANSYS(CE 惯容) 与 FEM-Eigen(原生 INERTER) "
        "频率/振型比一致。",
        "结论：MASS21+CE 可等效 FEM-Eigen 的 INERTER；"
        "该算例为 ANSYS 18.0 真跑，不是口径折算。",
    ]
    REPORT.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))
    print(f"\nPASS verify_ce_inerter: report -> {REPORT}")


if __name__ == "__main__":
    main()
