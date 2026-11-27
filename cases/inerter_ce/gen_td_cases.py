"""生成惯容两种模拟方式的位移时程对拍数据文件（FEM-Eigen × ANSYS）。

物理系统（四方式端口一致）：
    主质量 m1=1000 kg 经主弹簧 k1=100000 N/m 接地，受正弦力 F0·sin(2πf t)。
    端口惯容固定 b = alpha^2 * m2（四种方式端口完全相同）。

    FEM  PORT   : 原生 INERTER 单元 b 接地（节点1 ↔ 全约束节点0）
    FEM  MASS   : 等效质量 MASS 单元 b 直接挂主节点（端口等价，无内部状态）
    ANSYS CE    : MASS21 辅助质量 m2 + CE 约束 u2 = alpha·u1（AOD 质量放大）
    ANSYS EQMASS: MASS21 直接给等效质量 b（不用 CE）

生成 alpha=2/4/8 三套，共 12 个模型文件 + FEM 侧 .cfg。
固定 b=alpha^2*m2=800 kg（与 examples/##AOD_ANSYS.TXT 一致）。
"""
from __future__ import annotations

import argparse
from pathlib import Path

HERE = Path(__file__).resolve().parent

M1 = 1000.0
K1 = 100000.0
B_TARGET = 800.0
F0 = 1000.0
FREQ = 2.0           # 激励频率 Hz
CYCLES = 3           # 完整正弦周期数
TEND = CYCLES / FREQ
DT = 0.0025          # 采样步长（CYCLES*200=600 步 → TEND=1.5 s，FEM/ANSYS 对齐）
ALPHAS = [2, 4, 8]
NSTEPS = CYCLES * 200


def fem_dat(kind: str, b: float) -> str:
    """FEM-Eigen *.dat：节点0 全约束接地，节点1 主振子，UX 自由度。"""
    if kind == "PORT":
        et = "*ET\n1 SPRING\n2 MASS\n3 INERTER\n"
        els = (
            "*TYPE,1\n*EN,1,0,1 SK=%.12g SD=1\n"
            "*TYPE,2\n*EN,2,1,1 SM=%.12g SD=1\n"
            "*TYPE,3\n*EN,3,0,1 BI=%.12g SD=1\n"
        ) % (K1, M1, b)
        title = "inerter_port_b%g" % b
    elif kind == "MASS":
        # 端口等效：把 b 作为附加质量并入主节点（两个 MASS 单元叠在同一节点）
        et = "*ET\n1 SPRING\n2 MASS\n"
        els = (
            "*TYPE,1\n*EN,1,0,1 SK=%.12g SD=1\n"
            "*TYPE,2\n*EN,2,1,1 SM=%.12g SD=1\n"
            "*EN,3,1,1 SM=%.12g SD=1\n"
        ) % (K1, M1, b)
        title = "inerter_eqmass_b%g" % b
    else:
        raise ValueError(kind)
    return (
        "*NODE\n"
        "0 0 0 0\n"
        "1 1 0 0\n"
        + et + els +
        "*BOUNDARY\n"
        "0 1-6 0\n"
        "1 2-6 0\n"
        "*CLOAD\n"
        "1 1 %.12g\n" % F0
    )


def fem_cfg(dat_path: Path, csv_path: Path) -> str:
    return (
        "MODEL=%s\n"
        "OUT=%s\n"
        "DT=%.12g TEND=%.12g CYCLES=%d\n"
        "CNODE=1 CDOF=1 MASSMODE=0\n"
        "BETA=0.25 GAMMA=0.5 TOL=1e-10 MAXITER=50\n"
        "FAMP=1.0\n"
    ) % (dat_path.as_posix(), csv_path.as_posix(), DT, TEND, CYCLES)


def ansys_ce(m2: float, alpha: int) -> str:
    """ANSYS CE 质量放大：MASS21 辅助质量 m2，CE u2 = alpha·u1（UY 方向）。"""
    return f"""/BATCH
FINISH
/CLEAR,NOSTART
/TITLE,TD CE mass amplification alpha={alpha} m2={m2:g} kg
/PREP7
ET,1,MASS21
ET,2,COMBIN14
KEYOPT,2,2,1
R,1,{M1:.12g}
R,2,{K1:.12g}
R,3,0,{m2:.12g},0,0,0,0
N,1,0,0,0
N,2,0,0,0
N,3,0,1,0
TYPE,1
REAL,1
E,1
TYPE,1
REAL,3
E,3
TYPE,2
REAL,2
E,1,2
CE,1,0,3,UY,-1,1,UX,{alpha:.12g}
D,1,UY,0
D,1,UZ,0
D,1,ROTX,0
D,1,ROTY,0
D,1,ROTZ,0
D,2,UX,0
D,2,UY,0
D,2,UZ,0
D,2,ROTX,0
D,2,ROTY,0
D,2,ROTZ,0
D,3,UX,0
D,3,UZ,0
D,3,ROTX,0
D,3,ROTY,0
D,3,ROTZ,0
FINISH
/SOLU
ANTYPE,TRANS
TRNOPT,FULL
TIMINT,ON
F,1,FX,1
KBC,1
OUTRES,ALL,ALL
*DO,I,1,{NSTEPS}
  TT=I*{DT:.12g}
  TIME,TT
  F,1,FX,{F0:.12g}*SIN(2*3.14159265358979*{FREQ:.12g}*TT)
  NSUBST,1,1,1
  SOLVE
*ENDDO
FINISH
/POST26
NUMVAR,10
NSOL,2,1,U,X,UX1
*DIM,TD,ARRAY,{NSTEPS},2
VGET,TD(1,1),1
VGET,TD(1,2),2
*CFOPEN,td_ce_a{alpha},csv
*VWRITE,TD(1,1),TD(1,2)
 (1X,E18.10,1X,E18.10)
*CFCLOS
FINISH
/EXIT,NOSAVE
"""


def ansys_eqmass(b: float) -> str:
    """ANSYS 等效质量：MASS21 直接给 b（不用 CE），与 FEM MASS 对应。"""
    return f"""/BATCH
FINISH
/CLEAR,NOSTART
/TITLE,TD equivalent mass b={b:g} kg
/PREP7
ET,1,MASS21
ET,2,COMBIN14
KEYOPT,2,2,1
R,1,{M1+b:.12g}
R,2,{K1:.12g}
N,1,0,0,0
N,2,0,0,0
TYPE,1
REAL,1
E,1
TYPE,2
REAL,2
E,1,2
D,1,UY,0
D,1,UZ,0
D,1,ROTX,0
D,1,ROTY,0
D,1,ROTZ,0
D,2,UX,0
D,2,UY,0
D,2,UZ,0
D,2,ROTX,0
D,2,ROTY,0
D,2,ROTZ,0
FINISH
/SOLU
ANTYPE,TRANS
TRNOPT,FULL
TIMINT,ON
F,1,FX,1
KBC,1
OUTRES,ALL,ALL
*DO,I,1,{NSTEPS}
  TT=I*{DT:.12g}
  TIME,TT
  F,1,FX,{F0:.12g}*SIN(2*3.14159265358979*{FREQ:.12g}*TT)
  NSUBST,1,1,1
  SOLVE
*ENDDO
FINISH
/POST26
NUMVAR,10
NSOL,2,1,U,X,UX1
*DIM,TD,ARRAY,{NSTEPS},2
VGET,TD(1,1),1
VGET,TD(1,2),2
*CFOPEN,td_eqmass,csv
*VWRITE,TD(1,1),TD(1,2)
 (1X,E18.10,1X,E18.10)
*CFCLOS
FINISH
/EXIT,NOSAVE
"""


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, default=HERE / "timehistory")
    args = ap.parse_args()
    out = args.out
    out.mkdir(parents=True, exist_ok=True)

    for alpha in ALPHAS:
        m2 = B_TARGET / (alpha * alpha)
        tag = f"a{alpha}"
        for kind in ("PORT", "MASS"):
            dat = out / f"td_{kind.lower()}_{tag}.dat"
            dat.write_text(fem_dat(kind, B_TARGET), encoding="ascii", newline="\n")
            cfg = out / f"td_{kind.lower()}_{tag}.cfg"
            csv = out / f"td_fem_{kind.lower()}_{tag}.csv"
            cfg.write_text(fem_cfg(dat, csv), encoding="ascii", newline="\n")
        (out / f"td_ce_{tag}.inp").write_text(
            ansys_ce(m2, alpha), encoding="ascii", newline="\n")
        print(f"alpha={alpha}: m2={m2:.6f} kg, b={B_TARGET:g} kg, "
              f"f_n={(__import__('math').sqrt(K1/(M1+B_TARGET))/(2*__import__('math').pi)):.6f} Hz")

    (out / "td_eqmass.inp").write_text(
        ansys_eqmass(B_TARGET), encoding="ascii", newline="\n")
    print(f"\n生成完毕: {out}")
    print(f"激励: F0={F0:g} N, f={FREQ:g} Hz, {CYCLES} 周期, TEND={TEND:g} s, DT={DT:g} s")


if __name__ == "__main__":
    main()
