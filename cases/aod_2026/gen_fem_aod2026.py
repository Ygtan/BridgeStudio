#!/usr/bin/env python3
"""把 ANSYS examples/aod-2026.txt 等价映射为 FEM-Eigen CE 变速比算例。

ANSYS 模型：
  MASS21 m1=1000@node1, m2=50@node3; COMBIN14 k1=1e5(1-2), k2=1e3(11-4),
  c=400(101-4); 节点2/4 全约束接地。
  CE1: ux3 = rm*ux1 (rm 随 |ux1| 变: 3 / 线性3→5 / 5)
  CE2: ux11 = 3*ux1 (RK=3)   CE3: ux101 = 2*ux1 (RC=2)
  激励 F=10000*sin(2π*2*t), DT=0.02, 120 步。

FEM 映射：接地节点 0（替代节点2/4），主节点 1，辅助节点 3/11/101。
  三组 CE 把从属自由度绑到主自由度；CE1 的 term0 系数由 VR_* 规则每步刷新。
  端口等效方程：(1000+50*rm²)ü + 1600u̇ + 109000u = 10000 sin(4πt)
  其中 1600=RC²*c=4*400, 109000=k1+RK²*k2=1e5+9*1000。
"""
from pathlib import Path

HERE = Path(__file__).resolve().parent

# MASS21 KEYOPT(3)=0：R1=MASSX 即 X 向平动质量。UX 是本题唯一自由方向，
# 故 m1=1000、m2=50。日志的 MASS SUMMARY=350 是 ANSYS 报告口径（(ΣR1)/3），
# 不参与 UX 向动力方程；固定 rm=3 时早期时程逐点吻合可反证。
M1, M2 = 1000.0, 50.0
K1, K2, C = 1.0e5, 1.0e3, 400.0
RK, RC = 3.0, 2.0
F0, FREQ = 10000.0, 2.0
DT, NSTEPS = 0.02, 120
TEND = DT * NSTEPS
D_LO, D_HI, R_LO, R_HI = 0.05, 0.2, 3.0, 5.0


def dat() -> str:
    return f"""*NODE
0 0 0 0
1 1 0 0
3 1 0 0
11 1 0 0
101 1 0 0
*ET
1 SPRING
2 MASS
3 DAMP
*TYPE,1
*EN,1,0,1 SK={K1:.10g} SD=1
*EN,2,0,11 SK={K2:.10g} SD=1
*TYPE,2
*EN,3,1,1 SM={M1:.10g} SD=1
*EN,4,3,1 SM={M2:.10g} SD=1
*TYPE,3
*EN,5,0,101 SC={C:.10g} SD=1
*CE
1 0.0 1 1 3.0 3 1 -1.0
2 0.0 1 1 {RK:.10g} 11 1 -1.0
3 0.0 1 1 {RC:.10g} 101 1 -1.0
*BOUNDARY
0 1-6 0
1 2-6 0
3 2-6 0
11 2-6 0
101 2-6 0
*CLOAD
1 1 {F0:.10g}
*END
"""


def cfg() -> str:
    # ANSYS TRANS 默认数值耗散（日志 "USING NEWMARK ALGORITHM"）：
    #   Newmark β=(γ+1/2)^2/4=0.25250625, γ=0.505（纯 Newmark，无 HHT 平衡偏移；
    #   β 必须取精确值，取 5 位小数 0.25251 会累积出 ~10% 时程漂移）。
    #   荷载 KBC,1 阶跃、步末 t 取值。用全自由度 Lagrange 逐位对齐 ANSYS。
    return (f"MODEL=fem_aod2026.dat\n"
            f"DT={DT} TEND={TEND:.10g} CYCLES=1 MASSMODE=0 BETA=0.25250625 GAMMA=0.505\n"
            f"TOL=1e-9 MAXITER=50\n"
            f"CNODE=1 CDOF=1\n"
            f"VARRATIO=1 VR_CE=0 VR_TERM=0 VR_MASTER=1:1 VR_BASE=1\n"
            f"VR_DLO={D_LO} VR_DHI={D_HI} VR_RLO={R_LO} VR_RHI={R_HI}\n"
            f"FREQ={FREQ} HHT_ALPHA=0\n")


if __name__ == "__main__":
    (HERE / "fem_aod2026.dat").write_text(dat(), encoding="ascii")
    (HERE / "fem_aod2026.cfg").write_text(cfg(), encoding="ascii")
    print(f"generated fem_aod2026.dat/.cfg in {HERE}")
    print(f"port eq: (1000+50*rm^2)u'' + 1600u' + 109000u = 10000*sin(4*pi*t)")
    print(f"rm rule: <= {D_LO} -> {R_LO}; {D_LO}~{D_HI} -> {R_LO}->{R_HI}; >= {D_HI} -> {R_HI}")
