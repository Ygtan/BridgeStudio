"""集中参数减振/惯容机构的规范模型（3D 离散单元 + CE 变速器）。

为什么独立于 bridge_spec.BridgeSpec
----------------------------------
`BridgeSpec` 是 **2D 桥梁** 规范模型（节点 `id x y`、dof 1~3、有梁/材料）。
而 FEM-Eigen 的离散单元（SPRING/MASS/DAMP/INERTER）+ 约束方程（CE）动力分析
走的是 **3D** 解析器 `readModel3D`（节点 `id x y z`、dof 1~6），两者维度不同。

本模块定义「集中参数机构」的规范模型（canonical model），与 `.dat`(new format)
的 `*ET + *EN（SK/SM/SC/BI/SD）` 与 `*CE` 段一一对应，并额外生成
`inerter_td_probe` 的动力时程 `.cfg`（含位移相关变速比 VARRATIO）。

用途：惯容减振、TMD（质量+弹簧+阻尼器）、质量放大机构（CE 传动比）、
多变速比机构（aod-2026 对拍）等 lumped-parameter 系统的建模与动力分析。
"""
from __future__ import annotations

from enum import Enum

from pydantic import BaseModel, Field


class DiscreteKind(str, Enum):
    """FEM-Eigen 离散单元类型（readModel3D 的 `*ET` 段）。"""

    SPRING = "SPRING"    # 弹簧，SK (N/m)
    MASS = "MASS"        # 点质量，SM (kg)
    DAMP = "DAMP"        # 阻尼器，SC (N·s/m)
    INERTER = "INERTER"  # 惯容器，BI (kg)


# 离散单元在 `*ET` 段占用的类型 id（固定 1001+，同一种 kind 只占一行，
# 参数靠 `*EN` 行后缀区分，故不占 `*R` 实常数段）。
DISCRETE_TYPE_ID: dict[DiscreteKind, int] = {
    DiscreteKind.SPRING: 1001,
    DiscreteKind.MASS: 1002,
    DiscreteKind.DAMP: 1003,
    DiscreteKind.INERTER: 1004,
}

_SUFFIX = {"SPRING": "SK", "MASS": "SM", "DAMP": "SC", "INERTER": "BI"}


class DiscreteNode(BaseModel):
    id: int
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0


class DiscreteElem(BaseModel):
    """离散单元：`*EN,id,n1,n2 <SK|SM|SC|BI>=<param> SD=<dof>`。

    弹簧/阻尼/惯容器需两个不同端点（接地请连到全约束的接地节点，如 0）；
    质量点 `n2` 留空即自动等于 `n1`。
    """

    id: int
    kind: DiscreteKind
    n1: int
    n2: int = 0                     # MASS 时忽略（自动取 n1）
    param: float = Field(gt=0)      # SK / SM / SC / BI（随 kind 而定）
    dof: int = 0                    # 1~6；0=默认（非 MASS→2 UY，MASS→1~3 平动）

    @property
    def suffix(self) -> str:
        return _SUFFIX[self.kind.value]


class CeTerm(BaseModel):
    node: int
    dof: int
    coef: float


class CeDef(BaseModel):
    """约束方程（变速器/质量放大/机构绑定）：Σ coef_i·u_i = constant。"""

    id: int
    constant: float = 0.0
    terms: list[CeTerm] = Field(default_factory=list)


class VarRatio(BaseModel):
    """位移相关变速比：rm 随主自由度 |u| 分段（折线表），绑定某条 CE 的某个 term。

    对应 `inerter_td_probe` 的 `VARRATIO=1` 路径：每步按上一步主位移刷新
    该 term 系数 `coef = base * rm`。`points` 为 `(|u|, ratio)` 升序折线。
    """

    ce_id: int                       # 绑定到哪条 CE（按 CeDef.id）
    term_index: int = 0              # 该 CE 的第几个 term（0-based）
    master_node: int
    master_dof: int = 1
    base: float = 1.0
    points: list[tuple[float, float]] = Field(default_factory=list)


class DiscreteBoundary(BaseModel):
    """`*BOUNDARY`（6 dof）。dofs 写法："1-6" 固结、"2-6" 仅放开 UX 等。"""

    node: int
    dofs: str = "1-6"


class DiscreteLoad(BaseModel):
    """`*CLOAD` 节点集中力（N）。"""

    node: int
    dof: int = 1
    value: float = 0.0


def _dof_set(dofs: str) -> set[int]:
    """解析 "1-6" / "2-6" / "1,3" / "2" 成自由度集合。"""
    out: set[int] = set()
    for part in dofs.replace("，", ",").split(","):
        part = part.strip()
        if not part:
            continue
        if "-" in part:
            lo, hi = part.split("-", 1)
            try:
                out.update(range(int(lo), int(hi) + 1))
            except ValueError:
                continue
        else:
            try:
                out.add(int(part))
            except ValueError:
                continue
    return out


class DiscreteModel(BaseModel):
    """集中参数机构规范模型：节点 + 离散单元 + 约束方程 + 变速比 + 边界 + 荷载。"""

    title: str = "discrete_mechanism"
    nodes: list[DiscreteNode] = Field(default_factory=list)
    elements: list[DiscreteElem] = Field(default_factory=list)
    ces: list[CeDef] = Field(default_factory=list)
    var_ratios: list[VarRatio] = Field(default_factory=list)
    boundaries: list[DiscreteBoundary] = Field(default_factory=list)
    loads: list[DiscreteLoad] = Field(default_factory=list)

    # ------------------------------------------------------------ 校验

    def validate_model(self) -> list[str]:
        """返回问题列表；空列表表示可安全导出（离散机构维度校验，非桥梁结构校验）。"""
        errs: list[str] = []
        node_ids = {n.id for n in self.nodes}

        if len(node_ids) != len(self.nodes):
            errs.append("存在重复节点 id")
        if len({e.id for e in self.elements}) != len(self.elements):
            errs.append("存在重复离散单元 id")
        if len({ce.id for ce in self.ces}) != len(self.ces):
            errs.append("存在重复约束方程 CE id")
        if not self.nodes:
            errs.append("没有节点")
        if not self.elements:
            errs.append("没有离散单元")

        for e in self.elements:
            n2 = e.n1 if e.kind == DiscreteKind.MASS else e.n2
            if e.n1 not in node_ids or (e.kind != DiscreteKind.MASS and n2 not in node_ids):
                errs.append(f"离散单元 {e.id} 引用了不存在的节点（{e.n1} 或 {n2}）")
            if e.kind != DiscreteKind.MASS and e.n1 == n2:
                errs.append(f"离散单元 {e.id}（{e.kind.value}）两端节点不能相同"
                            f"（接地请连到全约束接地节点）")
            if e.dof < 0 or e.dof > 6:
                errs.append(f"离散单元 {e.id} 的 dof 必须在 0~6 之间")

        for ce in self.ces:
            if not ce.terms:
                errs.append(f"约束方程 CE {ce.id} 至少需要一个自由度项")
            for t in ce.terms:
                if t.node not in node_ids:
                    errs.append(f"约束方程 CE {ce.id} 引用了不存在的节点 {t.node}")
                if t.dof < 1 or t.dof > 6:
                    errs.append(f"约束方程 CE {ce.id} 的自由度必须在 1~6 之间")

        ce_ids = {ce.id for ce in self.ces}
        for vr in self.var_ratios:
            if vr.ce_id not in ce_ids:
                errs.append(f"变速比规则绑定的 CE {vr.ce_id} 不存在")
            if len(vr.points) < 2:
                errs.append(f"变速比规则（CE {vr.ce_id}）需要至少 2 个折线点")
            if vr.master_node not in node_ids:
                errs.append(f"变速比规则（CE {vr.ce_id}）主节点 {vr.master_node} 不存在")

        for b in self.boundaries:
            if b.node not in node_ids:
                errs.append(f"边界约束引用了不存在的节点 {b.node}")
            if not _dof_set(b.dofs):
                errs.append(f"边界约束 dofs='{b.dofs}' 非法")
        for ld in self.loads:
            if ld.node not in node_ids:
                errs.append(f"节点荷载引用了不存在的节点 {ld.node}")
            if ld.dof < 1 or ld.dof > 6:
                errs.append(f"节点荷载 dof={ld.dof} 越界（1~6）")
        return errs

    # ------------------------------------------------------------ 导出

    def to_dat(self) -> str:
        """生成 FEM-Eigen 3D `.dat`（new format），供 readModel3D 读入。"""
        out: list[str] = []
        out.append("# generated by DiscreteModel (discrete mechanism preprocessor)")
        out.append("# target: FEM-Eigen new format 3D, see FEM-Eigen/input_format_3d.md")
        out.append("*TITLE")
        out.append(self.title)
        out.append("")

        out.append("! nodes: id x y z")
        out.append("*NODE")
        for n in self.nodes:
            out.append(f"{n.id} {n.x:.6f} {n.y:.6f} {n.z:.6f}")
        out.append("")

        out.append("! discrete element types")
        out.append("*ET")
        used = {e.kind for e in self.elements}
        for kind, tid in DISCRETE_TYPE_ID.items():
            if kind in used:
                out.append(f"{tid} {kind.value}")
        out.append("")

        out.append("! discrete elements: grouped by kind, params in *EN suffix")
        for kind, tid in DISCRETE_TYPE_ID.items():
            group = [e for e in self.elements if e.kind == kind]
            if not group:
                continue
            out.append(f"*TYPE,{tid}")
            for e in group:
                n2 = e.n1 if e.kind == DiscreteKind.MASS else e.n2
                sd = f" SD={e.dof}" if e.dof else ""
                out.append(f"*EN,{e.id},{e.n1},{n2} {e.suffix}={e.param:.6g}{sd}")
        out.append("")

        if self.ces:
            out.append("! constraint equations (transmission ratio / mass amplification)")
            out.append("*CE")
            for ce in self.ces:
                terms = " ".join(
                    f"{t.node} {t.dof} {t.coef:.6g}" for t in ce.terms)
                out.append(f"{ce.id} {ce.constant:.6g} {terms}")
            out.append("")

        out.append("! boundary constraints")
        out.append("*BOUNDARY")
        for b in self.boundaries:
            out.append(f"{b.node} {b.dofs} 0")
        out.append("")

        if self.loads:
            out.append("! nodal loads (N)")
            out.append("*CLOAD")
            for ld in self.loads:
                out.append(f"{ld.node} {ld.dof} {ld.value:.6g}")
            out.append("")

        out.append("*END")
        return "\n".join(out) + "\n"

    def to_cfg(self, *, dt: float, tend: float, cycles: int = 1,
               cnode: int, cdof: int = 1, massmode: int = 0,
               beta: float = 0.25250625, gamma: float = 0.505,
               tol: float = 1.0e-9, maxiter: int = 50,
               freq: float = 0.0, hht_alpha: float = 0.0,
               model_path: str | None = None) -> str:
        """生成 `inerter_td_probe` 动力时程配置（`.cfg`）。

        默认 Newmark 参数取 ANSYS TRANS 口径（β=(γ+1/2)²/4=0.25250625、γ=0.505，
        纯 Newmark 无 HHT），与 aod-2026 对拍基准逐位一致。变速比（`var_ratios`）
        自动映射到 `VARRATIO` + `VR_*` 参数；无变速比时不写 VARRATIO。
        `freq>0` 时荷载取 `Fref*sin(2π·freq·t)`（连续正弦），否则用 `CYCLES/TEND`
        完整正弦。
        """
        lines = [f"MODEL={model_path or (self.title + '.dat')}"]
        lines.append(f"DT={dt:.10g} TEND={tend:.10g} CYCLES={cycles}")
        lines.append(f"MASSMODE={massmode} BETA={beta:.10g} GAMMA={gamma:.10g}")
        lines.append(f"TOL={tol:.10g} MAXITER={maxiter}")
        lines.append(f"CNODE={cnode} CDOF={cdof}")
        if self.var_ratios:
            # 位移相关变速比：单规则严格保持旧格式（VARRATIO=1 + VR_CE 同行、
            # VR_MASTER 独立一行、无编号键，逐位向后兼容）；多规则用编号键
            # VR_*_i（i 从 1 起）。每规则仍是两点折线（VR_DLO/VR_DHI/VR_RLO/
            # VR_RHI，平台-线性-平台），段间线性插值。
            if len(self.var_ratios) == 1:
                vr = self.var_ratios[0]
                if len(vr.points) != 2:
                    raise ValueError(
                        "变速比 cfg 暂只支持两点折线"
                        "（VR_DLO/VR_DHI/VR_RLO/VR_RHI）")
                ce_idx = next((j for j, c in enumerate(self.ces)
                               if c.id == vr.ce_id), -1)
                if ce_idx < 0:
                    raise ValueError(
                        f"变速比规则引用的 CE id={vr.ce_id} 不在模型中，"
                        "拒绝静默写出 VR_CE=-1 喂内核")
                lines.append(f"VARRATIO=1 VR_CE={ce_idx} VR_TERM={vr.term_index}")
                lines.append(
                    f"VR_MASTER={vr.master_node}:{vr.master_dof} "
                    f"VR_BASE={vr.base:.10g}")
                (dlo, rlo), (dhi, rhi) = vr.points
                lines.append(f"VR_DLO={dlo:.10g} VR_DHI={dhi:.10g} "
                             f"VR_RLO={rlo:.10g} VR_RHI={rhi:.10g}")
            else:
                lines.append(f"VARRATIO={len(self.var_ratios)}")
                for i, vr in enumerate(self.var_ratios, start=1):
                    if len(vr.points) != 2:
                        raise ValueError(
                            "变速比 cfg 暂只支持两点折线"
                            "（VR_DLO/VR_DHI/VR_RLO/VR_RHI）")
                    ce_idx = next((j for j, c in enumerate(self.ces)
                                   if c.id == vr.ce_id), -1)
                    if ce_idx < 0:
                        raise ValueError(
                            f"变速比规则 {i} 引用的 CE id={vr.ce_id} 不在模型中，"
                            "拒绝静默写出 VR_CE=-1 喂内核")
                    lines.append(
                        f"VR_CE_{i}={ce_idx} VR_TERM_{i}={vr.term_index} "
                        f"VR_MASTER_{i}={vr.master_node}:{vr.master_dof} "
                        f"VR_BASE_{i}={vr.base:.10g}")
                    (dlo, rlo), (dhi, rhi) = vr.points
                    lines.append(
                        f"VR_DLO_{i}={dlo:.10g} VR_DHI_{i}={dhi:.10g} "
                        f"VR_RLO_{i}={rlo:.10g} VR_RHI_{i}={rhi:.10g}")
        if self.ces:
            # CE 机构内部状态（探针 T2 行）：从首条 CE 推断辅助节点/自由度、
            # 辅助质量与放大比，让探针读对从属自由度的 u2/v2/a2/F2。
            ce = self.ces[0]
            master = next((t for t in ce.terms if t.coef > 0), None)
            slave = next((t for t in ce.terms if t.coef < 0), None)
            if master is not None and slave is not None:
                m2 = next((e.param for e in self.elements
                           if e.kind == DiscreteKind.MASS and e.n1 == slave.node),
                          0.0)
                lines.append(f"SNODE={slave.node} SDOF={slave.dof} "
                             f"SM2={m2:.10g} ALPHA={master.coef:.10g}")
        if freq > 0.0:
            lines.append(f"FREQ={freq:.10g} HHT_ALPHA={hht_alpha:.10g}")
        return "\n".join(lines) + "\n"


# ---------------------------------------------------------------- 自检

if __name__ == "__main__":
    # 复刻 aod-2026 的最小离散机构，验证导出格式。
    m = DiscreteModel(
        title="aod2026_mini",
        nodes=[DiscreteNode(id=0), DiscreteNode(id=1, x=1.0),
               DiscreteNode(id=3, x=1.0)],
        elements=[
            DiscreteElem(id=1, kind=DiscreteKind.SPRING, n1=0, n2=1,
                         param=1e5, dof=1),
            DiscreteElem(id=3, kind=DiscreteKind.MASS, n1=1, param=1000, dof=1),
            DiscreteElem(id=4, kind=DiscreteKind.MASS, n1=3, param=50, dof=1),
        ],
        ces=[CeDef(id=1, constant=0.0, terms=[
            CeTerm(node=1, dof=1, coef=3.0), CeTerm(node=3, dof=1, coef=-1.0)])],
        var_ratios=[VarRatio(ce_id=1, term_index=0, master_node=1, master_dof=1,
                             base=1.0, points=[(0.05, 3.0), (0.2, 5.0)])],
        boundaries=[DiscreteBoundary(node=0, dofs="1-6"),
                    DiscreteBoundary(node=1, dofs="2-6")],
        loads=[DiscreteLoad(node=1, dof=1, value=10000.0)],
    )
    errs = m.validate_model()
    print("validate:", errs if errs else "OK")
    print(m.to_dat())
    print(m.to_cfg(dt=0.02, tend=2.4, cycles=1, cnode=1, cdof=1, freq=2.0))
