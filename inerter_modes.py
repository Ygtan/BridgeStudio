"""惯容的两种模拟方式 —— 统一入口（S4）。

同一物理端口惯容 b，可以用两种模型表达，端口动力学完全一致，
但内部状态（辅助质量行程/受力）是否可观不同：

  方式 PORT（原生惯容端口）
      直接给 b，建 BridgeStudio 原生 ``INERTER`` 单元（F = b·(a1−a2)）。
      b 是纯端口本构参数，**没有内部质量/行程概念**，给定 b 即模型唯一确定。

  方式 CE（ANSYS CE 质量放大机构）
      给真实辅助质量 m2 与放大比 alpha，用 CE 约束 u2 = alpha·u1 放大行程。
      折算端口惯容 b = alpha²·m2；但 u2、F2 等内部量仍是物理可观的，
      不同的 (alpha, m2) 组合给出同一 b 却对应不同的内部模型。

本模块提供：
  - ``make_port_model``   方式 PORT：ModelSpec3D 原生 INERTER（可 .dat 导出求解）
  - ``make_ce_case``      方式 CE：AOD 式 ANSYS .inp（可真跑对拍）
  - ``port_frequency``    两种模式共用的端口基频闭式 sqrt(k/(m+b))/2π
  - ``internal_state``    方式 CE 的内部行程/受力（可选输出；方式 PORT 返回 None）

零污染：不写任何单元/文件即不改变既有模型；两种方式只在显式调用时生成。
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

from model_spec_3d import (
    Boundary3D,
    Element3D,
    ElemTypeDef3D,
    Material3D,
    ModelSpec3D,
    Node3D,
    RealConst3D,
)

PI = 3.14159265358979323846


@dataclass(frozen=True)
class PortSpec:
    """端口惯容规格（方式 PORT 与方式 CE 的公共端口）。m 为主质量，k 为主弹簧。"""

    m: float
    k: float
    b: float

    def __post_init__(self) -> None:
        if self.m <= 0 or self.k <= 0 or self.b <= 0:
            raise ValueError("PortSpec 要求 m/k/b 均为正的有限数")

    @property
    def frequency(self) -> float:
        """端口基频（单自由度接地振子）：sqrt(k/(m+b))/(2π)。"""
        import math
        return math.sqrt(self.k / (self.m + self.b)) / (2 * PI)


@dataclass(frozen=True)
class CeMechanism:
    """CE 质量放大机构（方式 CE）：真实辅助质量 m2 与放大比 alpha。"""

    m2: float
    alpha: float

    def __post_init__(self) -> None:
        if self.m2 <= 0 or self.alpha <= 0:
            raise ValueError("CeMechanism 要求 m2/alpha 均为正的有限数")

    @property
    def b(self) -> float:
        """折算端口惯容 alpha²·m2。"""
        return self.alpha * self.alpha * self.m2

    def port(self, m: float, k: float) -> PortSpec:
        return PortSpec(m=m, k=k, b=self.b)

    def internal_state(self, u1: float, a1: float) -> dict[str, float]:
        """内部状态（方式 CE 专有，方式 PORT 无此概念）。

        u2 = alpha·u1             辅助质量实际行程
        F2 = m2·alpha·a1          辅助质量实际受力 = (b/alpha)·a1
        F_port = alpha·F2 = b·a1  端口力（与 alpha 无关）
        """
        u2 = self.alpha * u1
        f2 = self.m2 * self.alpha * a1
        return {
            "u2": u2,
            "F2": f2,
            "F_port": self.alpha * f2,
            "mass_amplification": self.alpha * self.alpha,
        }


# ------------------------------------------------------------------ 方式 PORT
def make_port_model(m: float, k: float, b: float,
                    *, grounded: bool = True) -> ModelSpec3D:
    """方式 PORT：用原生 INERTER 单元表达端口惯容。

    默认 ``grounded=True``：惯容一端接全约束接地节点（节点0），
    等效为附加质量 b；端口基频 sqrt(k/(m+b))/(2π)。
    若 ``grounded=False``：惯容两端都接自由节点，需调用方自行补第二个振子。
    """
    spec = PortSpec(m=m, k=k, b=b)
    model = ModelSpec3D(title=f"inerter_port_b_{b:g}")
    model.materials.append(Material3D(id=1, E=2.0e11, dens=0.0))
    model.nodes = [
        Node3D(id=0, x=0.0, y=0.0, z=0.0),
        Node3D(id=1, x=1.0, y=0.0, z=0.0),
    ]
    # 主弹簧：SPRING 走 2 节点（自由节点1 ↔ 接地节点0），SD=1 (UX)
    model.etypes = [
        ElemTypeDef3D(id=1, kind="SPRING"),
        ElemTypeDef3D(id=2, kind="MASS"),
        ElemTypeDef3D(id=3, kind="INERTER"),
    ]
    model.elements = [
        Element3D(id=1, etype=1, n1=0, n2=1, spring_k=k, edof=1),
        Element3D(id=2, etype=2, n1=1, n2=1, point_mass=m, edof=1),
        Element3D(id=3, etype=3, n1=0, n2=1, inerter_b=b, edof=1),
    ]
    model.boundaries = [
        Boundary3D(node=0, dofs=(1, 6), value=0.0),
        Boundary3D(node=1, dofs=(2, 6), value=0.0),
    ]
    if not grounded:
        model.elements.pop()  # 去掉接地惯容，调用方自行接线
    return model


# -------------------------------------------------------------------- 方式 CE
def make_ce_case(m: float, k: float, m2: float, alpha: float,
                 *, name: str = "inerter_ce",
                 with_internal: bool = True) -> tuple[str, CeMechanism]:
    """方式 CE：生成 AOD 式 ANSYS .inp（MASS21 辅助质量 + CE 行程放大）。

    ``with_internal=False`` 时仍按同一端口 b 求解，只是 POST1 不输出内部量。
    返回 (inp 文本, 机构) —— 不落盘、不执行，交给调用方决定。
    """
    mech = CeMechanism(m2=m2, alpha=alpha)
    spec = mech.port(m, k)
    # 辅助节点只放开 UY：MASS21 实常数必须放在第二位 MASSY
    m2_line = f"R,3,0,{m2:.12g},0,0,0,0"
    ce_line = f"CE,1,0,3,UY,-1,1,UX,{alpha:.12g}"
    out_lines = [
        " SET,1,I",
        " *GET,F,MODE,I,FREQ",
        " *GET,U1,NODE,1,U,X",
    ]
    if with_internal:
        out_lines.append(" *GET,U2,NODE,3,U,Y")
    vwrite = " (1X,F8.0,3(1X,E18.10))" if with_internal else " (1X,F8.0,2(1X,E18.10))"

    inp = f"""/BATCH
/TITLE,{name} - CE mass amplification (port b={spec.b:g} kg)
/PREP7
ET,1,MASS21
ET,2,COMBIN14
KEYOPT,2,2,1
R,1,{m:.12g}
R,2,{k:.12g}
{m2_line}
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
{ce_line}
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
ANTYPE,MODAL
MODOPT,LANB,1
MXPAND,1,,,YES
SOLVE
FINISH
/POST1
*DIM,AMOD,ARRAY,1,{4 if with_internal else 3}
*DO,I,1,1
{chr(10).join(out_lines)}
 AMOD(I,1)=I
 AMOD(I,2)=F
 AMOD(I,3)=U1
{" AMOD(I,4)=U2" if with_internal else ""}
*ENDDO
*CFOPEN,{name}_modal,csv
*VWRITE,AMOD(1,1),AMOD(1,2),AMOD(1,3){",AMOD(1,4)" if with_internal else ""}
{vwrite}
*CFCLOS
FINISH
/EXIT,NOSAVE
"""
    return inp, mech


def write_ce_case(path: str | Path, m: float, k: float, m2: float, alpha: float,
                  *, with_internal: bool = True) -> CeMechanism:
    """生成并写盘方式 CE 的 .inp，返回机构对象。"""
    name = Path(path).stem
    inp, mech = make_ce_case(m, k, m2, alpha, name=name, with_internal=with_internal)
    Path(path).write_text(inp, encoding="ascii", newline="\n")
    return mech
