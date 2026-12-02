"""结构化有限元模型定义（单一数据源）。

所有自然语言解析、截面参数化、求解与可视化都围绕 `ModelSpec` 这个
Pydantic 模型展开。它是整个软件的"真相来源"（single source of truth）。
"""

from __future__ import annotations

from typing import Literal, Optional

from pydantic import BaseModel, Field, model_validator

# 截面形状
SectionShape = Literal["rectangular", "i_beam", "box", "circular"]
# 支座类型：pinned=铰支, fixed=固支, roller=滚动支座(仅竖向约束)
SupportType = Literal["pinned", "fixed", "roller"]
# 荷载类型：udl=均布荷载, point=集中力
LoadType = Literal["udl", "point"]


class Support(BaseModel):
    """支座：用沿梁轴线的坐标 position(m) 定位。

    ``k > 0`` 表示该自由度为接地弹簧（单位 N/m），对应 FEM-Eigen
    ``*BOUNDARY`` 第四列 ``K=``、ANSYS 接地 COMBIN14；``k = 0``（默认）
    为刚性支座，现有归档逐位不变。这是接地弹簧，不是任意方向耦合单元。
    """

    position: float = Field(..., description="沿梁轴线坐标，单位 m")
    type: SupportType = "pinned"
    k: float = Field(default=0.0, ge=0.0,
                     description="竖向接地弹簧刚度 N/m；0=刚性支座")

    def to_zh(self) -> str:
        name = {"pinned": "铰支", "fixed": "固支", "roller": "滚动"}[self.type]
        base = f"{self.position:g}m 处{name}座"
        return base + (f"（弹性 K={self.k:g} N/m）" if self.k > 0 else "")


class Load(BaseModel):
    """荷载。udl 用 start/end 定义作用区间(m)；point 用 position 定位(m)。"""

    type: LoadType
    value: float = Field(..., description="udl: kN/m；point: kN")
    start: Optional[float] = None
    end: Optional[float] = None
    position: Optional[float] = None

    def to_zh(self) -> str:
        if self.type == "udl":
            s = f"{self.start:g}" if self.start is not None else "0"
            e = f"{self.end:g}" if self.end is not None else "L"
            return f"均布荷载 {self.value:g} kN/m（{s}~{e}m）"
        return f"集中力 {self.value:g} kN（{self.position:g}m 处）"


class ElementTemperatureDef(BaseModel):
    """单元温度荷载（opt-in）。

    ``elements`` 用 FEM-Eigen 的区间写法：``1``、``1-10`` 或 ``ALL``。
    ``kind=UNIFORM`` 为整体升降温；``kind=GRADIENT`` 为梁高方向线性梯度，
    需要单元类型给出截面高度 H。
    """

    elements: str = Field(..., description="单元号/区间/ALL")
    kind: Literal["UNIFORM", "GRADIENT"] = "UNIFORM"
    dT: float = Field(..., description="温差 ℃（正=升温）")


class Section(BaseModel):
    """梁截面。h=高度/直径(m)，b=宽度(m)；i_beam/box 用 tw,tf 定义腹板/翼缘厚(m)。"""

    shape: SectionShape = "rectangular"
    h: float = Field(..., description="截面高度(或圆截面直径)，单位 m")
    b: float = Field(..., description="截面宽度，单位 m")
    tw: Optional[float] = None  # 腹板厚
    tf: Optional[float] = None  # 翼缘厚

    @model_validator(mode="after")
    def _fill_thickness(self) -> "Section":
        if self.shape in ("i_beam", "box"):
            if self.tw is None:
                self.tw = max(0.01, self.b * 0.08)
            if self.tf is None:
                self.tf = max(0.01, self.h * 0.1)
        return self

    def to_zh(self) -> str:
        shape_name = {
            "rectangular": "矩形",
            "i_beam": "工字形",
            "box": "箱形",
            "circular": "圆形",
        }[self.shape]
        if self.shape == "circular":
            return f"{shape_name}截面，直径 {self.h*1000:g} mm"
        if self.shape in ("i_beam", "box"):
            return (
                f"{shape_name}截面 h={self.h*1000:g}mm, b={self.b*1000:g}mm, "
                f"tw={self.tw*1000:g}mm, tf={self.tf*1000:g}mm"
            )
        return f"{shape_name}截面 h={self.h*1000:g}mm, b={self.b*1000:g}mm"


class ModelSpec(BaseModel):
    """完整的有限元前处理模型描述。"""

    name: str = "未命名模型"
    length: float = Field(..., description="梁总长，单位 m", gt=0)
    n_spans: int = Field(1, ge=1, le=6)
    supports: list[Support] = Field(default_factory=list)
    loads: list[Load] = Field(default_factory=list)
    section: Section
    material_name: str = "钢材 Q345"
    E: float = Field(2.06e11, description="弹性模量 Pa")
    rho: float = Field(7850.0, description="密度 kg/m^3")
    # JTG D60 车道荷载：命中车道/活载/影响线/汽车荷载词时为 True。
    # qk=10.5 kN/m、Pk 随跨径内插、冲击系数由内核按规范填，Python 侧不重复实现。
    # 默认 False，保证未提车道的既有模型 .dat 逐位不变。
    lane: bool = False
    # Pk 跨径口径 opt-in（阶段 S）：True = 按主跨跨径内插 Pk，由映射层
    # 写显式 Q/P（code=""），内核不再按车道首尾节点距覆盖；冲击系数 μ
    # 仍由内核按竖向一阶频率自动算（resolveLaneImpact2D 与 autoCode 无关）。
    # 默认 False 保持既有内核口径，所有既有模型 .dat 逐位不变。
    lane_pk_main: bool = False
    # 温度荷载（opt-in）：None / 空表时导出器一个字节都不多写。
    uniform_temperature: float | None = Field(
        default=None, description="全桥均匀温差 ℃；0 也表示显式写 0")
    element_temperatures: list[ElementTemperatureDef] = Field(
        default_factory=list, description="单元均匀/梯度温差 ℃")

    @property
    def main_span_m(self) -> float:
        """主跨跨径（m）：显式支座取最大相邻间距，否则等跨 length/n_spans。"""
        if len(self.supports) >= 2:
            xs = sorted(s.position for s in self.supports)
            return max(b - a for a, b in zip(xs, xs[1:]))
        return self.length / self.n_spans

    @model_validator(mode="after")
    def _check_consistency(self) -> "ModelSpec":
        # 默认支座：单跨两端简支；多跨在等分点布置铰支（连续梁）
        if not self.supports:
            if self.n_spans <= 1:
                self.supports = [
                    Support(position=0.0, type="pinned"),
                    Support(position=self.length, type="pinned"),
                ]
            else:
                self.supports = [
                    Support(position=self.length * i / self.n_spans, type="pinned")
                    for i in range(self.n_spans + 1)
                ]
        # 校验荷载位置落在 [0, length] 内
        for ld in self.loads:
            if ld.type == "point" and ld.position is not None:
                ld.position = min(max(ld.position, 0.0), self.length)
        return self

    def summary(self) -> str:
        lines = [
            f"模型：{self.name} | 总长 {self.length:g} m | {self.n_spans} 跨",
            f"材料：{self.material_name} (E={self.E/1e9:g} GPa)",
            f"截面：{self.section.to_zh()}",
            "支座：" + "；".join(s.to_zh() for s in self.supports),
            "荷载：" + ("；".join(l.to_zh() for l in self.loads) or "无"),
        ]
        if self.uniform_temperature is not None:
            lines.append(f"温度：全桥均匀 ΔT={self.uniform_temperature:g} ℃")
        for t in self.element_temperatures:
            lines.append(f"温度：单元 {t.elements} {t.kind} ΔT={t.dT:g} ℃")
        return "\n".join(lines)
