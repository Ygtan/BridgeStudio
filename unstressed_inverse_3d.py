#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""无应力状态法 C 阶段：以成桥目标（线形 / 内力）反算无应力量。

问题
----
无应力状态法施工控制的正问题已经有通道（A+B2）：

- ``Stage3D.unstrained``（``L0=``）—— 给定下料长度，正演成桥态；
- ``Stage3D.tensions``（``TENSION=``）—— 给定**目标索力**，内核迭代 L0。

两者都只解决"单根索、目标已知"的情形。真正的施工控制反问题正相反：

    给定**成桥目标**（某几个节点的线形、某几根索的索力），
    反算**各构件的无应力量**（索的 L0、梁段的预制曲率 κ0、预抛高）。

多索体系里目标互相耦合（调一根索的 L0，所有控制点位移都变），
``TENSION=`` 逐根独立反算给不出这个解。2D 侧的 ``iterateStagePrestress``
只把控制变量限定为"预应力束 × 缩放系数"，泛化不到 L0/κ0。

做法（不动 FEM-Eigen 内核）
---------------------------
把内核当**黑箱**，在 Python 层做阻尼 Gauss-Newton（Levenberg-Marquardt）：

    r(x) = W · (response(x) − target)        归一化残差
    J    = ∂r/∂x                            首轮中心差分，之后 Broyden 秩一更新
    Δx   = −(JᵀJ + λ·diag(JᵀJ))⁻¹ Jᵀ r      带箱约束 + 回溯线搜索

- 一轮迭代 = 改模型副本的无应力量 + 跑一次 ``example_3d_stage_nl.exe``；
- 控制变量三类（可混用）：
  ``L0`` 索无应力长度、``KAPPA0`` 梁预制曲率、``CAMBER`` 节点预抛高；
- 目标两类：``DISP`` 成桥节点位移、``FORCE`` 成桥索力；
- 残差按 ``disp_scale``（默认 1 mm）/ ``force_scale``（默认 1 kN）归一，
  所以 ``tol=1e-3`` 的含义是"位移 1 μm、索力 1 N 量级"这类可解释量级。

纪律
----
- **opt-in**：只有显式调用才迭代；不写进 ``build_*`` 建模函数，不改归档算例。
- **零内核改动**：只调既有 exe；不新增 ``.dat`` 语法（L0=/K0Z=/节点坐标都是既有）。
- 迭代在临时目录跑，中间 ``.dat`` 不进归档；返回的模型是深拷贝，调用方模型不变。
- 不收敛不静默：返回 ``converged=False`` + ``reason``，由调用方决定是否采用。
- 解的唯一性：变量数 > 目标数（欠定）时给最小范数解并标 ``underdetermined``；
  目标数 > 变量数（超定）时给最小二乘解并标 ``least_squares``。
  **不宣称"得到了唯一正确的下料长度"**——这只在变量数=目标数且 J 满秩时成立。
"""
from __future__ import annotations

import copy
import tempfile
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Sequence

from fem_eigen_stage_nl import solve_stages_nonlinear

# --------------------------------------------------------------------- 规格
VAR_KINDS = ("L0", "KAPPA0", "CAMBER")
TARGET_KINDS = ("DISP", "FORCE")
_AXIS = {"y": "k0y", "z": "k0z"}


@dataclass
class Variable:
    """一个待反演的无应力量。

    参数
    ----
    kind : {"L0","KAPPA0","CAMBER"}
        - ``L0``：索的下料长度（m），写 ``stages[k].unstrained[elem]``；
        - ``KAPPA0``：梁的预制曲率（1/m），写 ``elements[elem].k0z``（或 k0y）；
        - ``CAMBER``：节点预抛高（m），直接改 ``nodes[node].z`` 坐标。
    elem : int
        ``L0`` / ``KAPPA0`` 必须给；``CAMBER`` 不用。
    node : int
        ``CAMBER`` 必须给。
    stage : int | None
        ``L0`` 写入哪个阶段（0 起）。None = 该单元**首次激活**的阶段
        （内核要求 L0 在首激活时给出，之后跨阶段守恒）。
    axis : {"z","y"}
        ``KAPPA0`` 的弯曲平面；``CAMBER`` 只支持 z（竖向）。
    lower / upper : float | None
        箱约束。None 时按类型给物理默认（L0>0、κ0 不限、camber ±5 m）。
    """

    kind: str
    elem: int = 0
    node: int = 0
    stage: int | None = None
    axis: str = "z"
    lower: float | None = None
    upper: float | None = None
    x0: float | None = None          # 初值；None = 从模型读（L0 见 read_variable）
    name: str = ""

    def __post_init__(self) -> None:
        if self.kind not in VAR_KINDS:
            raise ValueError(f"变量类型必须是 {VAR_KINDS}，收到 {self.kind!r}")
        if self.kind in ("L0", "KAPPA0") and self.elem <= 0:
            raise ValueError(f"{self.kind} 变量必须给 elem")
        if self.kind == "CAMBER":
            if self.node <= 0:
                raise ValueError("CAMBER 变量必须给 node")
            if self.axis != "z":
                raise ValueError("CAMBER 只支持竖向 z（预抛高改节点 z 坐标）")
        if self.axis not in _AXIS:
            raise ValueError(f"axis 必须是 'y' 或 'z'，收到 {self.axis!r}")
        if not self.name:
            tag = self.kind
            if self.kind == "CAMBER":
                self.name = f"{tag}:n{self.node}"
            else:
                self.name = f"{tag}:e{self.elem}"


@dataclass
class Target:
    """一个成桥目标。

    ``DISP``：节点 ``node`` 的 ``dof`` 位移目标（3D 中 3=竖向）。
    ``FORCE``：单元 ``elem`` 的成桥索力目标（N，拉力为正）。
    ``weight``：加权最小二乘权重（不同量纲的目标用 ``scale`` 归一后再加权）。
    """

    kind: str
    value: float
    node: int = 0
    dof: int = 0
    elem: int = 0
    weight: float = 1.0
    scale: float | None = None      # 归一化尺度；None 用全局默认
    # 位移目标的参照：False = 相对**当前节点坐标**的位移 u（有限元原生量）；
    # True = 成桥**绝对位置** = u + (当前坐标 − 初始坐标)，即"回到原设计线形"。
    # 用 CAMBER（预抛高）当控制变量时**必须**用 absolute=True：抬高节点本身
    # 不改变相对位移 u（那是平凡无解的），要约束的是绝对位置。
    absolute: bool = False
    name: str = ""

    def __post_init__(self) -> None:
        if self.kind not in TARGET_KINDS:
            raise ValueError(f"目标类型必须是 {TARGET_KINDS}，收到 {self.kind!r}")
        if self.kind == "DISP" and (self.node <= 0 or not 1 <= self.dof <= 6):
            raise ValueError("DISP 目标必须给 node 与 1..6 的 dof")
        if self.kind == "FORCE" and self.elem <= 0:
            raise ValueError("FORCE 目标必须给 elem")
        if self.weight <= 0:
            raise ValueError("weight 必须为正")
        if not self.name:
            self.name = (f"DISP:n{self.node}.{self.dof}" if self.kind == "DISP"
                         else f"FORCE:e{self.elem}")


# --------------------------------------------------------------------- 模型搬运
def _node_map(model: Any) -> dict[int, Any]:
    return {int(n.id): n for n in model.nodes}


def _elem_map(model: Any) -> dict[int, Any]:
    return {int(e.id): e for e in model.elements}


def _first_stage_of(model: Any, elem: int) -> int:
    """该单元首次出现的阶段下标（优先激活、其次已有的 L0/TENSION 写法）。"""
    for i, st in enumerate(model.stages):
        if elem in st.activate or elem in st.unstrained or elem in st.tensions:
            return i
    raise ValueError(f"单元 {elem} 在全部阶段里都没有出现（未激活也无 L0/TENSION）")


def read_variable(model: Any, var: Variable) -> float:
    """从模型读出一个变量的当前值（不修改模型）。

    ``L0`` 的初值有一条硬约束：**不能等于几何长度**。无应力长度=几何长度
    且无外载时，索恰好处于松弛临界，非线性内核报"零刚度自由度"（这是
    物理事实，不是数值问题）。因此模型没显式给 L0 时，初值取
    ``0.999·L``（预张 0.1%），并在结果 ``notes`` 里登记。
    """
    if var.kind == "L0":
        k = _first_stage_of(model, var.elem) if var.stage is None else int(var.stage)
        st = model.stages[k]
        if var.elem in st.unstrained:
            return float(st.unstrained[var.elem])
        # 只有 TENSION 没有 L0：L0 是内核迭代出来的状态量，模型里读不到，
        # 用 0.999·几何长度起步（工程上即"先按略短于几何长度下料"）。
        return 0.999 * _ref_length(model, var.elem)
    if var.kind == "KAPPA0":
        return float(getattr(_elem_map(model)[var.elem], _AXIS[var.axis]))
    return float(_node_map(model)[var.node].z)


def _ref_length(model: Any, elem: int) -> float:
    nm, em = _node_map(model), _elem_map(model)
    e = em[elem]
    a, b = nm[e.n1], nm[e.n2]
    return ((a.x - b.x) ** 2 + (a.y - b.y) ** 2 + (a.z - b.z) ** 2) ** 0.5


def write_variable(model: Any, var: Variable, value: float,
                   notes: list[str] | None = None) -> None:
    """把变量写进模型（就地修改传入的副本）。"""
    if var.kind == "L0":
        k = _first_stage_of(model, var.elem) if var.stage is None else int(var.stage)
        # 语义冲突：同一根索不能同时有 TENSION= 与 L0=（内核会报错）。
        # 反演的目的正是把"目标力"换成"下料长度"，故移除并**显式登记**。
        #
        # 必须清**所有阶段**的 TENSION=，不能只清首激活阶段：真实施工模拟里
        # 同一根索常在多个阶段分级张拉（实测 200 m 双塔斜拉 48 根索、15 阶段，
        # 每根索在后续阶段还有 TENSION=）。只清首个阶段时，后续阶段的
        # TENSION= 会把内核反算出的 L0 再写一遍，L0 变量**完全失效**——
        # 表现是 Jacobian 整列全 0、秩 0、线搜索一步不动。
        dropped: list[str] = []
        for i, st in enumerate(model.stages):
            if var.elem in st.tensions:
                st.tensions.pop(var.elem)
                dropped.append(str(st.id))
        if dropped and notes is not None:
            notes.append(f"elem {var.elem} 的 TENSION= 在阶段 {','.join(dropped)} "
                         f"被 L0 取代（多阶段分级张拉的每个阶段都要清）")
        model.stages[k].unstrained[var.elem] = float(value)
        return
    if var.kind == "KAPPA0":
        setattr(_elem_map(model)[var.elem], _AXIS[var.axis], float(value))
        return
    _node_map(model)[var.node].z = float(value)


def _bounds(var: Variable, x0: float, model: Any) -> tuple[float | None, float | None]:
    lo, hi = var.lower, var.upper
    if var.kind == "L0":
        if lo is None:
            lo = 0.05 * _ref_length(model, var.elem)     # 物理下限：不能压成 0
        if hi is None:
            hi = 2.0 * _ref_length(model, var.elem)
    elif var.kind == "CAMBER":
        if lo is None:
            lo = -5.0
        if hi is None:
            hi = 5.0
    return lo, hi


# --------------------------------------------------------------------- 响应
def _response(rows: list[dict], targets: Sequence[Target], *,
              stage_index: int, model: Any = None,
              init_coord: dict[tuple[int, int], float] | None = None
              ) -> list[float]:
    """从阶段结果里取出目标响应（原始量纲）。

    ``absolute=True`` 的 DISP 目标返回 ``u + (当前坐标 − 初始坐标)``：
    这才是"成桥标高回到原设计值"的量，改预抛高时必须看它。
    """
    if not rows:
        raise ValueError("求解没有返回任何阶段结果")
    row = rows[stage_index]
    if not row.get("converged", True):
        raise RuntimeError(f"阶段 {row.get('id')} 未收敛，拒绝用它的响应做反演")
    out: list[float] = []
    for t in targets:
        if t.kind == "DISP":
            key = (int(t.node), int(t.dof))
            if key not in row["u"]:
                raise ValueError(f"结果里没有节点 {t.node} dof {t.dof} 的位移"
                                 f"（该自由度是否被约束？约束后位移恒 0，不能当目标）")
            val = float(row["u"][key])
            if t.absolute:
                if init_coord is None or model is None:
                    raise ValueError("absolute=True 需要初始坐标快照")
                val += _coord(model, t.node, t.dof) - init_coord[key]
            out.append(val)
        else:
            if t.elem not in row["cables"]:
                raise ValueError(f"结果里没有单元 {t.elem} 的索力"
                                 f"（不是 CABLE 单元，或该阶段未激活）")
            out.append(float(row["cables"][t.elem]["T"]))
    return out


def _coord(model: Any, node: int, dof: int) -> float:
    """节点当前坐标（dof 1/2/3 → x/y/z；转动分量返回 0）。"""
    n = _node_map(model)[int(node)]
    return {1: float(n.x), 2: float(n.y), 3: float(n.z)}.get(int(dof), 0.0)


def _scales(targets: Sequence[Target]) -> list[float]:
    """每个目标的归一化尺度：位移默认 1 mm、索力默认 1 kN。"""
    out: list[float] = []
    for t in targets:
        if t.scale is not None:
            out.append(float(t.scale))
        elif t.kind == "DISP":
            out.append(1.0e-3)
        else:
            out.append(1.0e3)
    return out


# --------------------------------------------------------------------- 线性代数
def _solve_dense(a: list[list[float]], b: list[float]) -> list[float]:
    """高斯消元（带部分选主元）；奇异时抛错由调用方降 λ 重来。"""
    n = len(a)
    m = [row[:] + [b[i]] for i, row in enumerate(a)]
    for c in range(n):
        p = max(range(c, n), key=lambda i: abs(m[i][c]))
        if abs(m[p][c]) < 1e-300:
            raise ZeroDivisionError("Jacobian 奇异")
        m[c], m[p] = m[p], m[c]
        piv = m[c][c]
        for i in range(c + 1, n):
            f = m[i][c] / piv
            if f == 0.0:
                continue
            for j in range(c, n + 1):
                m[i][j] -= f * m[c][j]
    x = [0.0] * n
    for i in range(n - 1, -1, -1):
        s = m[i][n] - sum(m[i][j] * x[j] for j in range(i + 1, n))
        x[i] = s / m[i][i]
    return x


def _rank(mat: list[list[float]], tol: float = 1e-10) -> int:
    """行阶梯化求秩（仅用于如实登记变量的可辨识性，不参与求解）。"""
    if not mat or not mat[0]:
        return 0
    m = [row[:] for row in mat]
    rows, cols = len(m), len(m[0])
    scale = max((abs(v) for row in m for v in row), default=0.0) or 1.0
    r = 0
    for c in range(cols):
        p = max(range(r, rows), key=lambda i: abs(m[i][c]), default=r)
        if r >= rows or abs(m[p][c]) <= tol * scale:
            continue
        m[r], m[p] = m[p], m[r]
        for i in range(rows):
            if i != r and m[i][c] != 0.0:
                f = m[i][c] / m[r][c]
                for j in range(c, cols):
                    m[i][j] -= f * m[r][j]
        r += 1
        if r == rows:
            break
    return r


# --------------------------------------------------------------------- 主流程
def solve_inverse(model: Any, variables: Sequence[Variable],
                  targets: Sequence[Target], *,
                  max_iter: int = 20, tol: float = 1e-4,
                  fd_step_rel: float = 1e-6, fd_step_abs: float = 1e-4,
                  jacobian: str = "broyden", refresh_every: int = 5,
                  lam0: float = 1e-3, lam_max: float = 1e8,
                  step_tol: float = 1e-10,
                  stage_index: int = -1, timeout: int = 900,
                  out_dir: str | Path | None = None,
                  dat_name: str = "inv3d.dat",
                  verbose: bool = False,
                  prec: int | None = None,
                  tol_tension: float | None = None) -> dict[str, Any]:
    """以成桥目标反算无应力量（阻尼 Gauss-Newton，内核当黑箱）。

    参数
    ----
    model : ModelSpec3D
        施工阶段模型（含 ``stages``）。本函数不改它。
    variables : Sequence[Variable]
        待反演的无应力量。至少一个。
    targets : Sequence[Target]
        成桥目标。至少一个。
    max_iter : int
        最大 Newton 轮数（一轮 = 至少一次正演）。
    tol : float
        收敛判据：**归一化**残差的最大绝对值 ≤ tol。位移按 mm、索力按 kN 归一，
        所以 tol=1e-4 ≈ 位移 0.1 μm、索力 0.1 N。
    fd_step_rel / fd_step_abs : float
        差分步长 h = max(fd_step_abs, fd_step_rel·|x|)。
    jacobian : {"broyden","fd","fd_full"}
        ``broyden``（默认）：首轮差分，之后 Broyden 秩一更新 + 每 refresh_every
        轮重算一次；``fd``：每轮重算（贵但稳）；``fd_full``：中心差分（2n 次/轮）。
    stage_index : int
        用哪个阶段的响应当"成桥态"，默认 -1（末阶段）。
    out_dir : str | Path | None
        迭代工作目录；None 自动临时目录，返回前清理。
    prec : int | None
        内核结果文件的有效数字位数（opt-in）。默认 None = 不加开关，走历史口径
        （6 位有效数字，位移读数分辨率约 1e-7 m），此时反演稳定精度约 1e-6 m。
        传 17 可把读数拉到机器精度，配合更小的 ``fd_step_abs`` / ``tol`` 才用得上；
        提高精度不会改变解，只是把同样的数打印得更长——**精度天花板不是它，
        是 ``tol_tension``**（见下）。
    tol_tension : float | None
        内核 `TENSION=` 外层调索容差。默认 None = 保持内核 1e-4（历史口径，
        10 m 索约 1 mm 索力对应长度误差）。实测 1e-4 时索力对目标本身就有
        1.6e-5 的相对偏差、L0 差 0.04 mm；要下料级精度必须同时传 1e-8 与
        ``prec=17``。**只传 prec 不改解**。

    返回
    ----
    dict: ``x``（{变量名: 值}）、``model``（已写入解的深拷贝，未收敛时是末轮试解）、
    ``converged``、``iterations``、``n_solve``、``residual``（归一化）、
    ``residual_phys``（原量纲）、``jacobian``、``rank``、``do_type``、``trace``、
    ``reason``、``notes``、``prec``/``tol_tension``（本次实际使用的口径）。
    """
    if not variables:
        raise ValueError("至少给一个控制变量")
    if not targets:
        raise ValueError("至少给一个目标")
    if max_iter < 1:
        raise ValueError("max_iter 至少为 1")
    if jacobian not in ("broyden", "fd", "fd_full"):
        raise ValueError(f"jacobian 必须是 broyden/fd/fd_full，收到 {jacobian!r}")
    if not model.stages:
        raise ValueError("模型没有施工阶段；反演要求阶段化模型（L0 需在阶段里给）")

    nv = len(variables)
    names = [v.name for v in variables]
    if len(set(names)) != nv:
        raise ValueError("变量名重复（同一构件/节点给了两次）: " + str(names))
    scales = _scales(targets)
    weights = [float(t.weight) for t in targets]
    tvals = [float(t.value) for t in targets]

    scratch = out_dir is None
    work = Path(tempfile.mkdtemp(prefix="inv3d_")) if scratch else Path(out_dir)
    work.mkdir(parents=True, exist_ok=True)
    stem = Path(dat_name).stem

    notes: list[str] = []
    n_solve = 0
    trace: list[dict[str, Any]] = []

    # absolute 目标的初始坐标快照（取调用方模型的原始几何，不是 trial）
    init_coord: dict[tuple[int, int], float] = {
        (int(t.node), int(t.dof)): _coord(model, t.node, t.dof)
        for t in targets if t.kind == "DISP" and t.absolute
    }

    def run(x: list[float]) -> tuple[list[float], Any, list[float]]:
        """把一个 x 写进模型副本并正演，返回 (归一化残差, 模型副本, 响应)。"""
        nonlocal n_solve
        trial = copy.deepcopy(model)
        local_notes: list[str] = []
        for var, xi in zip(variables, x):
            write_variable(trial, var, xi, local_notes)
        for extra in local_notes:
            if extra not in notes:
                notes.append(extra)
        n_solve += 1
        rows = solve_stages_nonlinear(
            trial, out_dir=work, dat_name=f"{stem}_{n_solve:04d}.dat",
            timeout=timeout, prec=prec, tol_tension=tol_tension)
        resp = _response(rows, targets, stage_index=stage_index,
                         model=trial, init_coord=init_coord)
        r = [weights[i] * (resp[i] - tvals[i]) / scales[i] for i in range(len(targets))]
        return r, trial, resp

    def norm2(r: list[float]) -> float:
        return sum(v * v for v in r) ** 0.5

    # ---- 初值
    x: list[float] = []
    for v in variables:
        if v.x0 is not None:
            x.append(float(v.x0))
            continue
        x.append(read_variable(model, v))
        if v.kind == "L0":
            k = (_first_stage_of(model, v.elem) if v.stage is None
                 else int(v.stage))
            if v.elem not in model.stages[k].unstrained:
                notes.append(f"{v.name} 模型里无显式 L0，初值取 0.999×几何长度"
                             "（L0=L 是零刚度奇点）")
    lo_hi = [_bounds(v, x0, model) for v, x0 in zip(variables, x)]
    for i, (lo, hi) in enumerate(lo_hi):
        if lo is not None and x[i] < lo:
            x[i] = lo
        if hi is not None and x[i] > hi:
            x[i] = hi

    r, trial, resp = run(x)
    best = (norm2(r), list(x), r, trial, resp)
    lam = lam0
    converged = False
    reason = f"达到 max_iter={max_iter} 仍未命中 tol={tol:g}"
    jac: list[list[float]] | None = None
    jac_age = 0

    def need_jac() -> bool:
        if jac is None:
            return True
        if jacobian == "fd":
            return True
        if jacobian == "broyden":
            return refresh_every > 0 and jac_age >= refresh_every
        return False

    for it in range(max_iter):
        rmax = max((abs(v) for v in r), default=0.0)
        if verbose:
            print(f"  iter {it:2d}: max|r|={rmax:.3e}  "
                  + " ".join(f"{n}={xi:.6g}" for n, xi in zip(names, x)))
        trace.append({"iter": it, "max_r": rmax, "l2": norm2(r), "lam": lam,
                      "x": dict(zip(names, x)), "n_solve": n_solve})
        if rmax <= tol:
            converged = True
            reason = f"max|r|={rmax:.3e} ≤ tol={tol:g}"
            break

        # ---- Jacobian
        if need_jac():
            jac = []
            for j in range(nv):
                h = max(fd_step_abs, fd_step_rel * abs(x[j]))
                xp = list(x)
                xp[j] += h
                lo, hi = lo_hi[j]
                if (hi is not None and xp[j] > hi) or (lo is not None and xp[j] < lo):
                    xp[j] = x[j] - h          # 撞上界改后向差分
                    h = -h
                rp, _, _ = run(xp)
                col = [(rp[i] - r[i]) / h for i in range(len(r))]
                if jacobian == "fd_full":
                    xm = list(x)
                    xm[j] -= h
                    rm, _, _ = run(xm)
                    col = [(rp[i] - rm[i]) / (2.0 * h) for i in range(len(r))]
                jac.append(col)
            jac = [[jac[j][i] for j in range(nv)] for i in range(len(r))]  # 转成 m×n
            jac_age = 0
        else:
            jac_age += 1

        # ---- 步长：LM
        jtj = [[sum(jac[i][a] * jac[i][b] for i in range(len(r)))
                for b in range(nv)] for a in range(nv)]
        jtr = [sum(jac[i][a] * r[i] for i in range(len(r))) for a in range(nv)]
        accepted = False
        alpha = 1.0
        for _try in range(12):
            a = [row[:] for row in jtj]
            for i in range(nv):
                a[i][i] += lam * max(jtj[i][i], 1e-12)
            try:
                dx = _solve_dense(a, [-g for g in jtr])
            except ZeroDivisionError:
                lam = min(lam * 10.0, lam_max)
                continue
            xt = []
            clipped = False
            for i in range(nv):
                v = x[i] + alpha * dx[i]
                lo, hi = lo_hi[i]
                if lo is not None and v < lo:
                    v, clipped = lo, True
                if hi is not None and v > hi:
                    v, clipped = hi, True
                xt.append(v)
            rt, trial_t, resp_t = run(xt)
            if norm2(rt) < norm2(r):
                accepted = True
                break
            lam = min(lam * 8.0, lam_max)
            alpha *= 0.5 if clipped else 0.7
        if not accepted:
            reason = ("线搜索无法再下降：已达最小二乘解或局部极小"
                      f"（max|r|={max((abs(v) for v in r), default=0.0):.3e}, "
                      f"tol={tol:g}）")
            break

        # ---- Broyden 更新（good Broyden，用实际步与残差差）
        s = [xt[i] - x[i] for i in range(nv)]
        y = [rt[i] - r[i] for i in range(len(r))]
        snorm = sum(v * v for v in s)
        if jacobian == "broyden" and snorm > 1e-24:
            jac_s = [sum(jac[i][j] * s[j] for j in range(nv)) for i in range(len(r))]
            coef = [(y[i] - jac_s[i]) / snorm for i in range(len(r))]
            jac = [[jac[i][j] + coef[i] * s[j] for j in range(nv)]
                   for i in range(len(r))]

        moved = max((abs(v) for v in s), default=0.0)
        x, r, trial, resp = xt, rt, trial_t, resp_t
        lam = max(lam / 3.0, 1e-12)
        if norm2(r) < best[0]:
            best = (norm2(r), list(x), list(r), trial, resp)
        if moved <= step_tol * (1.0 + max((abs(v) for v in x), default=0.0)):
            if max((abs(v) for v in r), default=0.0) <= tol:
                converged = True
                reason = f"步长 {moved:.2e} 收敛且残差命中"
            else:
                reason = (f"步长 {moved:.2e} 收敛但残差 {max(abs(v) for v in r):.3e}"
                          f" > tol（目标可能不相容或已达最小二乘解）")
            break

    if scratch:
        import shutil
        shutil.rmtree(work, ignore_errors=True)

    if converged:
        pass
    else:
        # 用历史最好点作为返回解，但不冒充收敛
        _, x, r, trial, resp = best

    # ---- 可辨识性登记
    rank = _rank(jac) if jac else 0
    m = len(targets)
    if nv > m:
        do_type = "underdetermined"      # 欠定：只给了一族解里的一个
    elif m > nv:
        do_type = "least_squares"        # 超定：残差一般不为 0
    else:
        do_type = "square"
    if jac is not None and rank < min(nv, m):
        do_type += f"+rank_deficient({rank}/{min(nv, m)})"

    return {
        "x": dict(zip(names, x)),
        "model": trial,
        "converged": converged,
        "iterations": len(trace),
        "n_solve": n_solve,
        "residual": r,
        "residual_phys": [r[i] * scales[i] / weights[i] for i in range(m)],
        "response": resp,
        "target": dict(zip([t.name for t in targets], tvals)),
        "jacobian": jac,
        "rank": rank,
        "do_type": do_type,
        "trace": trace,
        "reason": reason,
        "tol": tol,
        "notes": notes,
        "names": names,
        # 本次实际使用的内核精度口径（None = 历史口径）。报告里要写出来，
        # 否则读者无法判断"残差 1e-6"是算法极限还是打印精度极限。
        "prec": prec,
        "tol_tension": tol_tension,
    }


# --------------------------------------------------------------------- 便捷封装
def inverse_l0_for_forces(model: Any, forces: dict[int, float], **kw: Any) -> dict:
    """便捷：给若干索的目标索力（N），反算它们的 L0。"""
    vs = [Variable(kind="L0", elem=e) for e in sorted(forces)]
    ts = [Target(kind="FORCE", elem=e, value=forces[e]) for e in sorted(forces)]
    return solve_inverse(model, vs, ts, **kw)


def inverse_l0_for_displacements(model: Any, disps: dict[tuple[int, int], float],
                                 elems: Sequence[int], **kw: Any) -> dict:
    """便捷：给若干 (节点, dof) 的目标位移（m），用若干索的 L0 去凑。"""
    vs = [Variable(kind="L0", elem=e) for e in elems]
    ts = [Target(kind="DISP", node=n, dof=d, value=v)
          for (n, d), v in sorted(disps.items())]
    return solve_inverse(model, vs, ts, **kw)


def trace_text(result: dict[str, Any]) -> str:
    """归档用的轨迹文本（只写派生记录，不冒充第二套数据源）。"""
    head = [
        "=" * 88,
        "无应力状态法 C 阶段：成桥目标 → 无应力量 反演轨迹（零内核改动）",
        "=" * 88,
        "每轮: 改 L0/κ0/预抛高 → example_3d_stage_nl.exe → 读成桥响应 → 阻尼 GN 步",
        f"收敛判据: max|r| ≤ {result['tol']:g}（位移按 mm、索力按 kN 归一）",
        f"变量 {len(result['names'])} 个、目标 {len(result['target'])} 个、"
        f"类型 {result['do_type']}、Jacobi 秩 {result['rank']}",
        "",
        "iter   max|r|      ||r||2      lam        n_solve   变量",
    ]
    rows = []
    for t in result["trace"]:
        rows.append("{:4d}  {:.4e}  {:.4e}  {:.3e}  {:8d}   {}".format(
            t["iter"], t["max_r"], t["l2"], t["lam"], t["n_solve"],
            " ".join(f"{k}={v:.6g}" for k, v in t["x"].items())))
    names = result["names"]
    tail = [
        "",
        "解:",
    ] + [f"  {n} = {result['x'][n]!r}" for n in names]
    tail += [
        "",
        "残差（原量纲）:",
    ] + [f"  {k}: {v:.6e}" for k, v in zip(result["target"], result["residual_phys"])]
    tail += ["", f"收敛: {'是' if result['converged'] else '否'} —— {result['reason']}"]
    nts = result["notes"]
    if nts:
        # 48 根索的真桥会把同类注记写成 48 条，这里只列前 4 条 + 汇总
        tail += ["", "注记:"] + [f"  - {x}" for x in nts[:4]]
        if len(nts) > 4:
            tail.append(f"  …… 另有 {len(nts) - 4} 条同类注记（逐构件略）")
    return "\n".join(head + rows + tail)
