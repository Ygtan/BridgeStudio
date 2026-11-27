#!/usr/bin/env python3
"""路径 3：生成 FEM-Eigen CE 精确缩聚机构算例（真实 m2 + 约束 u2=alpha*u1）。

与 S5 的原生 INERTER / 等效质量对照，固定端口惯容 b=alpha^2*m2=800 kg：
  - 主系统：m1=1000 kg(节点1 UX)，k1=1e5 N/m(节点0-1 接地弹簧)
  - 辅助质量：m2=b/alpha^2(节点2 UY)，通过 CE 绑定 UY(2)=alpha*UX(1)
  - 激励：F=1000*sin(2*pi*2*t) N，3 周期，DT=0.0025

物理系统端口方程：(m1+alpha^2*m2)*u1'' + k1*u1 = F(t)，即端口惯容 b=800。
内部状态 u2=alpha*u1、F2=m2*a2=(b/alpha)*a1 随 alpha 变化。

输出目录 cases/inerter_ce/ce_mechanism/：
  td_cefem_a{alpha}.dat  CE 机构模型
  td_cefem_a{alpha}.cfg  探针配置（含 SNODE/SDOF/SM2/ALPHA 输出内部状态）
"""
from pathlib import Path

TD = Path(__file__).resolve().parent / "ce_mechanism"
TD.mkdir(parents=True, exist_ok=True)

B = 800.0          # 端口惯容 kg（固定）
M1 = 1000.0        # 主质量 kg
K1 = 1.0e5         # 主弹簧 N/m
F0 = 1000.0        # 正弦力幅值 N
FREQ = 2.0         # 激励频率 Hz
DT = 0.0025        # 步长 s
CYCLES = 3
TEND = CYCLES / FREQ
ALPHAS = [2, 4, 8]


def dat(alpha: int) -> str:
    m2 = B / (alpha * alpha)
    return f"""*NODE
0 0 0 0
1 1 0 0
2 0 0 1
*ET
1 SPRING
2 MASS
3 CE_MECH
*CE_PARAMETER PENALTY=1e12
*TYPE,1
*EN,1,0,1 SK={K1:.10g} SD=1
*TYPE,2
*EN,2,1,1 SM={M1:.10g} SD=1
*EN,3,2,2 SM={m2:.10g} SD=2
*CE
1 0.0 1 1 {float(alpha):.10g} 2 2 -1.0
*BOUNDARY
0 1-6 0
1 2-6 0
2 1 0
2 3-6 0
*CLOAD
1 1 {F0:.10g}
*END
"""


def cfg(alpha: int) -> str:
    m2 = B / (alpha * alpha)
    return (f"MODEL=td_cefem_a{alpha}.dat\n"
            f"DT={DT} TEND={TEND:.10g} CYCLES={CYCLES}\n"
            f"CNODE=1 CDOF=1 MASSMODE=0 BETA=0.25 GAMMA=0.5\n"
            f"TOL=1e-10 MAXITER=50\n"
            f"SNODE=2 SDOF=2 SM2={m2:.10g} ALPHA={alpha}\n")


if __name__ == "__main__":
    for a in ALPHAS:
        (TD / f"td_cefem_a{a}.dat").write_text(dat(a), encoding="ascii")
        (TD / f"td_cefem_a{a}.cfg").write_text(cfg(a), encoding="ascii")
        print(f"alpha={a}: m2={B/(a*a):g} kg, b={B:g} kg, TEND={TEND:g}s")
    print(f"generated {len(ALPHAS)} CE mechanism cases in {TD}")
