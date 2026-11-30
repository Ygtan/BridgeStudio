"""离散机构动力时程求解 + 结果回读（D3）。

把 D1 的 `DiscreteModel` 跑进 FEM-Eigen 的 `inerter_td_probe`，并回读 CSV：
  - S 行 = 标量元数据（收敛/步数/质量/位移峰值/末值…）
  - T 行 = 每步位移时程（t, u, v, a, residual, iterations）
  - T2 行 = CE 机构内部状态（u2/v2/a2/F2，仅 CE 模型）
  - T3 行 = 位移相关变速比 rm 序列（仅 VARRATIO）

模态：离散机构是集中参数系统，端口基频有闭式 `sqrt(k/(m+b))/(2π)`，
由调用方（`ModelDoc.solve` 或 `discrete_nl.port_frequency`）算出并写入
`DiscreteResult.frequency`，无需另跑 FEM 模态求解器（闭式即精确）。

零污染：只写 `out_dir` 下的 `.dat/.cfg/.csv`，不触碰任何桥型归档。
"""
from __future__ import annotations

import os
import subprocess
from dataclasses import dataclass, field
from pathlib import Path

from discrete_spec import DiscreteModel

# 探针默认位置（FEM-Eigen 构建产物）。跨机部署时用环境变量 FEM_EIGEN_DIR
# 指向 FEM-Eigen 根目录（探针取 <FEM_EIGEN_DIR>/build/inerter_td_probe.exe），
# 与 fem_eigen_export 的内核定位口径一致。
_DEFAULT_PROBE = str(
    Path(os.environ.get("FEM_EIGEN_DIR", "D:/AI-work/FEM-Eigen"))
    / "build" / "inerter_td_probe.exe")


@dataclass
class DiscreteResult:
    """离散机构动力时程结果（与桥型 SolveResult 分叉，形态不同）。"""

    converged: bool = False
    steps: int = 0
    error: str = ""
    mass_total: float = 0.0
    u_max: float = 0.0
    u_final: float = 0.0
    # 时程（T 行）
    t: list[float] = field(default_factory=list)
    u: list[float] = field(default_factory=list)
    v: list[float] = field(default_factory=list)
    a: list[float] = field(default_factory=list)
    residual: list[float] = field(default_factory=list)
    iterations: list[int] = field(default_factory=list)
    # 位移相关变速比 rm 序列（T3 行）
    ratios: list[float] = field(default_factory=list)
    # 每条 ratio 对应的规则索引（多规则 T3 才有，单规则旧格式为空）
    ratio_rule: list[int] = field(default_factory=list)
    # 规则索引 → 语义名（rm=辅助质量 / rk=变速弹簧 / rc=变速阻尼）。
    # 由 model 推断：CE 从属节点挂的单元类型决定语义；单规则旧格式为空。
    ratio_labels: dict[int, str] = field(default_factory=dict)
    n_rules: int = 0
    # CE 机构内部状态（T2 行）
    u2: list[float] = field(default_factory=list)
    v2: list[float] = field(default_factory=list)
    a2: list[float] = field(default_factory=list)
    F2: list[float] = field(default_factory=list)
    # 端口基频（闭式，由调用方填入）
    frequency: float = 0.0
    # 产物路径（界面据此提供下载；不进 to_dict，保持结果摘要口径不变）
    dat_path: str = ""
    cfg_path: str = ""
    csv_path: str = ""

    @property
    def n(self) -> int:
        return len(self.t)

    def to_dict(self) -> dict:
        """给报告/界面的可序列化摘要（时程数组只留长度，不整段塞 JSON）。"""
        return {
            "converged": self.converged,
            "steps": self.steps,
            "error": self.error,
            "mass_total": self.mass_total,
            "u_max": self.u_max,
            "u_final": self.u_final,
            "n": self.n,
            "frequency": self.frequency,
            "n_ratios": len(self.ratios),
            "n_internal": len(self.u2),
            "ratio_labels": dict(self.ratio_labels),
        }


def probe_path(probe: str | Path | None = None) -> Path:
    return Path(probe) if probe else Path(_DEFAULT_PROBE)


def probe_available(probe: str | Path | None = None) -> bool:
    return probe_path(probe).is_file()


def read_csv(path: str | Path) -> DiscreteResult:
    """解析 inerter_td_probe 的 CSV 输出（S/T/T2/T3 行）。"""
    res = DiscreteResult()
    # error_msg 可能含内核写出的 UTF-8 中文；Windows 默认 cp936 会 UnicodeDecodeError。
    for ln in Path(path).read_text(encoding="utf-8", errors="replace").splitlines():
        p = ln.split(",")
        if not p:
            continue
        tag = p[0]
        if tag == "S":
            # S,key,value  —— value 可能是 error_msg 等非数值，故不统一转 float。
            if len(p) < 3:
                continue
            key, val = p[1], ",".join(p[2:])
            if key == "converged":
                res.converged = val.strip() == "1"
            elif key == "steps":
                res.steps = int(float(val))
            elif key == "error_msg":
                res.error = val
            elif key == "mass_total":
                res.mass_total = float(val)
            elif key == "u_max_abs":
                res.u_max = float(val)
            elif key == "u_final":
                res.u_final = float(val)
            elif key == "n_rules":
                res.n_rules = int(float(val))
        elif tag == "T":
            # T,step,t,lambda,u,v,a,residual,iterations
            if len(p) >= 9:
                res.t.append(float(p[2]))
                res.u.append(float(p[4]))
                res.v.append(float(p[5]))
                res.a.append(float(p[6]))
                res.residual.append(float(p[7]))
                res.iterations.append(int(float(p[8])))
        elif tag == "T2":
            # T2,step,t,u2,v2,a2,F2
            if len(p) >= 7:
                res.u2.append(float(p[3]))
                res.v2.append(float(p[4]))
                res.a2.append(float(p[5]))
                res.F2.append(float(p[6]))
        elif tag == "T3":
            # 单规则（旧）：T3,i,t,ratio（4 列）
            # 多规则（新）：T3,step,t,ruleIdx,ratio（5 列，ratioTrace 每步交错 n 条）
            if len(p) >= 5:
                res.ratios.append(float(p[4]))
                res.ratio_rule.append(int(float(p[3])))
            elif len(p) >= 4:
                res.ratios.append(float(p[3]))
    return res


def ratio_labels(model: DiscreteModel) -> dict[int, str]:
    """规则索引 → 语义名（rm/rk/rc），按内核 VARRATIO 的 1-based 顺序。

    语义由 CE 的从属节点（系数 <0 的 term 所指节点）上挂的单元决定：
      - MASS   → rm（辅助质量变速比，CE1）
      - SPRING → rk（变速弹簧，CE2）
      - DAMP   → rc（变速阻尼，CE3）
    这样即便只挂了其中一条 CE（例如只有变速弹簧而无辅助质量），
    ruleIdx=1 也会被正确标成 rk，而不是错位成 rm。
    无法判定时退化为 r{idx}（不猜语义）。
    """
    from discrete_spec import DiscreteKind

    out: dict[int, str] = {}
    for idx, vr in enumerate(model.var_ratios, start=1):
        ce = next((c for c in model.ces if c.id == vr.ce_id), None)
        label = f"r{idx}"
        if ce is not None:
            slave = next((t for t in ce.terms if t.coef < 0), None)
            if slave is not None:
                kinds = {e.kind for e in model.elements
                         if slave.node in (e.n1, e.n2)}
                if DiscreteKind.MASS in kinds:
                    label = "rm"
                elif DiscreteKind.SPRING in kinds:
                    label = "rk"
                elif DiscreteKind.DAMP in kinds:
                    label = "rc"
        out[idx] = label
    return out


def run_timehistory(
    model: DiscreteModel,
    *,
    dt: float,
    tend: float,
    cycles: int = 1,
    cnode: int = 1,
    cdof: int = 1,
    freq: float = 0.0,
    frequency: float = 0.0,
    hht_alpha: float = 0.0,
    out_dir: str | Path | None = None,
    dat_name: str | None = None,
    probe: str | Path | None = None,
) -> DiscreteResult:
    """写 .dat/.cfg、跑 inerter_td_probe、回读 CSV → DiscreteResult。"""
    out = Path(out_dir) if out_dir else Path("out") / "discrete"
    out.mkdir(parents=True, exist_ok=True)
    stem = dat_name or "discrete"
    if stem.endswith(".dat"):
        stem = stem[:-4]
    dat_path = out / f"{stem}.dat"
    cfg_path = out / f"{stem}.cfg"
    csv_path = out / f"{stem}.csv"

    dat_path.write_text(model.to_dat(), encoding="ascii")
    cfg_path.write_text(
        model.to_cfg(dt=dt, tend=tend, cycles=cycles, cnode=cnode, cdof=cdof,
                     freq=freq, hht_alpha=hht_alpha, model_path=str(dat_path)),
        encoding="ascii",
    )

    exe = probe_path(probe)
    if not exe.is_file():
        raise FileNotFoundError(
            f"未找到 inerter_td_probe：{exe}（请先在 FEM-Eigen 构建）")
    try:
        r = subprocess.run([str(exe), str(cfg_path), str(csv_path)],
                           capture_output=True, text=True,
                           encoding="utf-8", errors="replace",
                           timeout=600)
    except subprocess.TimeoutExpired:
        raise RuntimeError("inerter_td_probe 运行超过 600 s，判定挂起") from None
    if r.returncode != 0:
        raise RuntimeError(
            f"inerter_td_probe 退出码 {r.returncode}：{r.stderr[-500:]}")

    res = read_csv(csv_path)
    res.frequency = frequency
    res.ratio_labels = ratio_labels(model)
    res.dat_path = str(dat_path)
    res.cfg_path = str(cfg_path)
    res.csv_path = str(csv_path)
    return res


# ------------------------------------------------------------------ 模态闭式
def modal_frequency(model: DiscreteModel) -> float:
    """从机构反推端口线性化基频 sqrt(k_eff/(m+b_eff))/(2π)。

    主质量 = MASS(节点 1)、主弹簧 = SPRING(0↔1)、惯容 INERTER 记入 b。
    每条 CE 的从属节点（coef<0 的 term）上的 MASS 按 rm² 折算到端口质量、
    接地 SPRING 按 rm² 折算到端口刚度（rm 为该 CE 主节点项系数 |coef|，
    位移相关变速比取初值 = 折线下限 rLo）。阻尼不参与无阻尼基频。
    通用覆盖：接地振子 / PORT 惯容 / 单 CE 变速器 / 辅助接地支路 /
    aod-2026 多 CE 三支路。
    """
    from discrete_spec import DiscreteKind
    from discrete_nl import port_frequency

    m = k = b = 0.0
    m_eff_add = 0.0
    k_eff_add = 0.0

    # 主质量 / 主弹簧（直接接地 0↔1）/ 惯容。
    for e in model.elements:
        if e.kind == DiscreteKind.MASS and e.n1 == 1:
            m = e.param
        elif e.kind == DiscreteKind.SPRING and e.n1 == 0 and e.n2 == 1:
            k = e.param
        elif e.kind == DiscreteKind.INERTER:
            b = e.param

    # CE 支路折算：从属节点的质量/接地弹簧按 rm² 折算到端口。
    for ce in model.ces:
        master = next((t for t in ce.terms if t.coef > 0), None)
        slave = next((t for t in ce.terms if t.coef < 0), None)
        if master is None or slave is None:
            continue
        rm = abs(master.coef)
        sn = slave.node
        for e in model.elements:
            if e.kind == DiscreteKind.MASS and e.n1 == sn:
                m_eff_add += e.param * rm * rm
            elif e.kind == DiscreteKind.SPRING and e.n1 == 0 and e.n2 == sn:
                k_eff_add += e.param * rm * rm

    return port_frequency(m, k + k_eff_add, b + m_eff_add)


if __name__ == "__main__":
    from discrete_nl import parse_discrete_nl

    model, params, _ = parse_discrete_nl(
        "主质量 1000kg，弹簧刚度 1e5 N/m，X 向，简谐激励 10000N 频率 2Hz")
    res = run_timehistory(model, dt=params["dt"], tend=params["tend"],
                          cycles=params["cycles"], cnode=1, cdof=params["dof"],
                          freq=params["freq"], frequency=modal_frequency(model))
    print(res.to_dict())
    print("首 3 步 t/u/v/a：")
    for i in range(min(3, res.n)):
        print(f"  {res.t[i]:.4f}  u={res.u[i]:.6g}  v={res.v[i]:.6g}  a={res.a[i]:.6g}")
