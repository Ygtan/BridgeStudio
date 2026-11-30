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

import subprocess
from dataclasses import dataclass, field
from pathlib import Path

from discrete_spec import DiscreteModel

# 探针默认位置（FEM-Eigen 构建产物）。
_DEFAULT_PROBE = "D:/AI-work/FEM-Eigen/build/inerter_td_probe.exe"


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
        }


def probe_path(probe: str | Path | None = None) -> Path:
    return Path(probe) if probe else Path(_DEFAULT_PROBE)


def probe_available(probe: str | Path | None = None) -> bool:
    return probe_path(probe).is_file()


def read_csv(path: str | Path) -> DiscreteResult:
    """解析 inerter_td_probe 的 CSV 输出（S/T/T2/T3 行）。"""
    res = DiscreteResult()
    for ln in Path(path).read_text().splitlines():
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
            # T3,i,t,ratio
            if len(p) >= 4:
                res.ratios.append(float(p[3]))
    return res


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
    r = subprocess.run([str(exe), str(cfg_path), str(csv_path)],
                       capture_output=True, text=True)
    if r.returncode != 0:
        raise RuntimeError(
            f"inerter_td_probe 退出码 {r.returncode}：{r.stderr[-500:]}")

    res = read_csv(csv_path)
    res.frequency = frequency
    res.dat_path = str(dat_path)
    res.cfg_path = str(cfg_path)
    res.csv_path = str(csv_path)
    return res


# ------------------------------------------------------------------ 模态闭式
def modal_frequency(model: DiscreteModel) -> float:
    """从标准机构反推端口基频 sqrt(k/(m+b_eff))/(2π)。

    依赖 `discrete_nl.build_discrete_model` 的节点/单元布局：节点 1 是主质量、
    SPRING/INERTER 均接 0↔1；有 CE 时 b_eff = alpha²·m2（辅助质量放大）。
    非标准拓扑（如 aod-2026 多 CE）请用 discrete_nl.port_frequency 显式算。
    """
    from discrete_spec import DiscreteKind
    from discrete_nl import port_frequency

    m = k = b = k2 = 0.0
    alpha: float | None = None
    m2 = 0.0
    for e in model.elements:
        if e.kind == DiscreteKind.SPRING:
            if e.n1 == 0 and e.n2 == 2:
                k2 = e.param                     # 辅助质量接地弹簧
            else:
                k = e.param                      # 主弹簧
        elif e.kind == DiscreteKind.MASS and e.n1 == 1:
            m = e.param
        elif e.kind == DiscreteKind.MASS and e.n1 != 1:
            m2 = e.param
        elif e.kind == DiscreteKind.INERTER:
            b = e.param
    if model.ces:
        # 主节点项系数即放大比 alpha（build_discrete_model 约定）。
        alpha = abs(model.ces[0].terms[0].coef)
    b_eff = b if alpha is None else alpha * alpha * m2
    return port_frequency(m, k, b_eff, k_aux=k2, alpha=alpha or 0.0)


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
