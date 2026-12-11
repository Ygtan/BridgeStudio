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
class GroupVariable:
    """一组单元共享**一个**无应力量改动（工程上的"对称张拉组"）。

    为什么需要它
    ------------
    48 根索各自独立反演是**病态**的：远端索对近端锚点的影响只有 1e-4 量级，
    Jacobian 条件数可达 1e8 以上，解会顶到箱约束边界、逐根索长各不相同，
    物理上不可施工（同一圈对称的索不可能张成 48 个不同长度）。

    把"关于桥轴对称的同一索位"并成一个变量后，变量数从 48 降到 24，
    条件数掉几个数量级，解自动对称——这才是施工控制实际用的自由度。

    语义
    ----
    ``kind="L0"``：``x`` 是**相对下料长度的改动量**，
    该组每根索写 ``L0_e = L0_e⁰ · (1 + x)``。
    所以 ``x=0.001`` 就是"这一组索统一下料短 0.1%"，
    与逐根变量的正则尺度（相对改动量）是同一个量纲，两者能混用。

    ``kind="KAPPA0"``：``x`` 是曲率的**绝对增量**，
    写 ``κ0_e = κ0_e⁰ + x``（曲率的"相对量"没有物理意义）。

    参数
    ----
    elems : Sequence[int]
        组内单元号。至少 1 个；1 个时等价于一个逐根变量（但语义是相对量）。
    relative : bool
        仅对 ``L0`` 有效。True（默认）= 相对缩放；False = 绝对增量（米）。
    span : float | None
        ``L0`` 相对量的箱约束半宽，默认 0.05（±5% 下料长度，工程上已很宽）。
    k0_span : float | None
        ``KAPPA0`` 增量的箱约束半宽，默认 5e-3（1/m，即曲率半径最小 200 m）。
    """

    kind: str
    elems: Sequence[int] = ()
    relative: bool = True
    stage: int | None = None
    axis: str = "z"
    span: float | None = None
    k0_span: float | None = None
    lower: float | None = None
    upper: float | None = None
    x0: float | None = None
    name: str = ""

    def __post_init__(self) -> None:
        if self.kind not in ("L0", "KAPPA0"):
            raise ValueError(f"GroupVariable 只支持 L0 / KAPPA0，收到 {self.kind!r}")
        self.elems = tuple(sorted({int(e) for e in self.elems}))
        if not self.elems:
            raise ValueError("GroupVariable 必须给 elems")
        if self.axis not in _AXIS:
            raise ValueError(f"axis 必须是 'y' 或 'z'，收到 {self.axis!r}")
        if not self.name:
            self.name = (f"{self.kind}G:e{min(self.elems)}-{max(self.elems)}"
                         if len(self.elems) > 1
                         else f"{self.kind}G:e{self.elems[0]}")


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


# --------------------------------------------------------------------- 统一视图
class _Spec:
    """求解器内部的变量视图：把 ``Variable`` 与 ``GroupVariable`` 拉平成
    读 / 写 / 界 / 正则尺度四个闭包，主循环不再区分类型。

    ``scale`` 是**正则化的归一尺度**，语义统一为"相对改动 1 个单位"：

    - 逐根 ``L0``：``scale = L0⁰`` → ``(x−xref)/scale`` 就是相对下料改动量；
    - 分组 ``L0``：``x`` 本身就是相对量 → ``scale = 1``；
    - 逐根 ``κ0``：``scale = |κ0⁰|``（0 时退化到 1e-6）；
    - 分组 ``κ0``：``scale = 1e-3``（1/m 下的典型量）。

    于是"不同量纲的变量正则项能相加"这件事成立——不是靠拍系数。
    """

    __slots__ = ("name", "x0", "kind", "read", "write", "bounds", "scale", "src")

    def __init__(self, name: str, x0: float, kind: str, read, write, bounds,
                 scale, src: Any) -> None:
        self.name = name
        self.x0 = float(x0)
        self.kind = kind
        self.read = read
        self.write = write
        self.bounds = bounds
        self.scale = scale
        self.src = src


def _plain_spec(var: Variable, model: Any) -> _Spec:
    def read(m: Any) -> float:
        return read_variable(m, var)

    def write(m: Any, v: float, notes: list[str]) -> None:
        write_variable(m, var, v, notes)

    def bounds(m: Any) -> tuple[float | None, float | None]:
        return _bounds(var, read(m), m)

    def scale(m: Any) -> float:
        if var.kind == "L0":
            return max(_ref_length(m, var.elem), 1e-9)
        if var.kind == "KAPPA0":
            return max(abs(float(getattr(_elem_map(m)[var.elem],
                                          _AXIS[var.axis]))), 1e-6)
        return 1.0                       # CAMBER：单位 m

    x0 = var.x0 if var.x0 is not None else read_variable(model, var)
    return _Spec(var.name, x0, var.kind, read, write, bounds, scale, var)


def _group_spec(var: GroupVariable, model: Any) -> _Spec:
    elems = list(var.elems)
    # 基准值只在构造时算一次：否则第二次 write 会把上一次的结果当基准，
    # 相对缩放会变成"复利"（0.99 连乘两次 = 0.9801，静默累积漂移）。
    if var.kind == "L0":
        base = {e: read_variable(model, Variable(kind="L0", elem=e,
                                                 stage=var.stage))
                for e in elems}
    else:
        base = {e: float(getattr(_elem_map(model)[e], _AXIS[var.axis]))
                for e in elems}
    rel = bool(var.relative)

    def write(m: Any, v: float, notes: list[str]) -> None:
        for e in elems:
            if var.kind == "L0":
                tgt = base[e] * (1.0 + v) if rel else base[e] + v
                write_variable(m, Variable(kind="L0", elem=e, stage=var.stage),
                               tgt, notes)
            else:
                write_variable(m, Variable(kind="KAPPA0", elem=e,
                                           axis=var.axis), base[e] + v, notes)

    def bounds(m: Any) -> tuple[float | None, float | None]:
        lo, hi = var.lower, var.upper
        if var.kind == "L0" and rel:
            sp = 0.05 if var.span is None else float(var.span)
            if lo is None:
                lo = -sp
            if hi is None:
                hi = sp
        elif var.kind == "KAPPA0":
            sp = 5e-3 if var.k0_span is None else float(var.k0_span)
            if lo is None:
                lo = -sp
            if hi is None:
                hi = sp
        return lo, hi

    def scale(m: Any) -> float:
        return 1.0 if (var.kind == "L0" and rel) else 1e-3

    x0 = var.x0 if var.x0 is not None else 0.0
    return _Spec(var.name, x0, var.kind, lambda m: 0.0, write, bounds, scale, var)


def _make_spec(var: Any, model: Any) -> _Spec:
    if isinstance(var, GroupVariable):
        return _group_spec(var, model)
    if isinstance(var, Variable):
        return _plain_spec(var, model)
    raise TypeError(f"变量必须是 Variable 或 GroupVariable，收到 {type(var).__name__}")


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
def solve_inverse(model: Any, variables: Sequence[Any],
                  targets: Sequence[Target], *,
                  max_iter: int = 20, tol: float = 1e-4,
                  fd_step_rel: float = 1e-6, fd_step_abs: float = 1e-4,
                  jacobian: str = "broyden", refresh_every: int = 5,
                  lam0: float = 1e-3, lam_max: float = 1e8,
                  reg: float = 0.0, reg_ref: dict[str, float] | None = None,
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
    variables : Sequence[Variable | GroupVariable]
        待反演的无应力量。至少一个。两种可**混用**（关键索逐根、次要索分组）。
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
    reg : float
        **Tikhonov 正则的相对强度**，默认 0.0 = 关闭（此时结果与旧版逐位相同）。
        目标函数变成::

            min  ‖W·r(x)‖² + Σᵢ μᵢ·((xᵢ−xᵢʳᵉᶠ)/sᵢ)²

        ``sᵢ`` 是该变量的归一尺度（见 ``_Spec``），所以正则化的是**相对改动量**
        的平方和——"各索下料长度改得越少越好"，与量纲无关。
        ``μᵢ = reg · c · 1/sᵢ²``，其中 ``c = median((JᵀJ)ᵢᵢ·sᵢ²)``，
        于是 ``reg=0.01`` 的含义是"正则刚度 = 数据刚度的 1%"，
        与索长、单位、问题规模都无关。
        **μ>0 时问题严格凸**，即使变量数 > 目标数（欠定）也给唯一解，
        这是 Tikhonov 相对"最小范数伪逆"的实质区别。
    reg_ref : dict[str, float] | None
        正则中心 ``xᵢʳᵉᶠ``（按变量名给）；缺省 = 该变量初值，即"离出厂下料
        长度越近越好"。给别的值就是"有先验参考解，只在必要时偏离"。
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
    ``converged``（**残差**命中 tol）、``status``（converged / stationary /
    max_iter / line_search_stuck，正则化时"驻点"与"残差命中"是两件事）、
    ``iterations``、``n_solve``、``residual``（归一化）、
    ``residual_phys``（原量纲）、``jacobian``、``rank``、``do_type``、``trace``、
    ``reason``、``notes``、``prec``/``tol_tension``（本次实际使用的口径）、
    ``reg``/``reg_ref``（实际正则强度与中心）、``delta_l2``/``delta_max``
    （末点相对改动量的 L2 范数与最大绝对值）。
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
    if reg < 0:
        raise ValueError("reg 必须 ≥ 0（0 = 关闭正则）")

    specs = [_make_spec(v, model) for v in variables]
    nv = len(specs)
    names = [s.name for s in specs]
    if len(set(names)) != nv:
        raise ValueError("变量名重复（同一构件/节点给了两次）: " + str(names))
    # 分组变量与逐根变量不得覆盖同一个单元：否则两个 x 抢着写同一个 L0，
    # 后写的赢，前者变成"死变量"（Jacobian 整列 0），与第 65 条那个
    # TENSION= 静默失效是同一种失败模式。
    seen: dict[tuple[str, int], str] = {}
    for s in specs:
        if isinstance(s.src, GroupVariable):
            members = list(s.src.elems)
        elif s.kind in ("L0", "KAPPA0"):
            members = [s.src.elem]
        else:
            members = []
        for e in members:
            key = (s.kind, e)
            if key in seen:
                raise ValueError(
                    f"变量 {s.name} 与 {seen[key]} 都控制 {s.kind} 单元 {e}；"
                    "分组变量与逐根变量不能重叠，请把该单元只放进一种变量")
            seen[key] = s.name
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
        for spec, xi in zip(specs, x):
            spec.write(trial, xi, local_notes)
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
    x: list[float] = [s.x0 for s in specs]
    for s in specs:
        v = s.src
        if (isinstance(v, Variable) and v.kind == "L0" and v.x0 is None):
            k = (_first_stage_of(model, v.elem) if v.stage is None
                 else int(v.stage))
            if v.elem not in model.stages[k].unstrained:
                notes.append(f"{v.name} 模型里无显式 L0，初值取 0.999×几何长度"
                             "（L0=L 是零刚度奇点）")
        if isinstance(v, GroupVariable) and v.kind == "L0":
            notes.append(f"{v.name}：{len(v.elems)} 根索共享一个相对下料改动量"
                         f"（初值 {s.x0:+.6g}），每根的基准 L0 单独取几何长度")
    lo_hi = [s.bounds(model) for s in specs]
    for i, (lo, hi) in enumerate(lo_hi):
        if lo is not None and x[i] < lo:
            x[i] = lo
        if hi is not None and x[i] > hi:
            x[i] = hi

    # ---- 正则中心与归一尺度（尺度只算一次：它由初始几何决定）
    ref = [float(reg_ref[s.name]) if (reg_ref and s.name in reg_ref) else s.x0
           for s in specs]
    inv_s2 = [1.0 / max(s.scale(model), 1e-12) ** 2 for s in specs]

    # ---- 正则权重与总目标
    # μᵢ = reg · c / sᵢ²，c = median((JᵀJ)ᵢᵢ·sᵢ²)：这样 reg 是"正则刚度 / 数据
    # 刚度"的比值，与索长、单位、问题规模无关。
    #
    # **μ 只由首轮 Jacobian 定一次，之后固定**。这一点很关键：如果跟着
    # Broyden 更新逐轮变 μ，目标函数就逐轮变——严格凸性没了，同一个问题
    # 从不同初值出发会停在不同的"驻点"（实测 reg=0.1 时差 7.6e-3 m）。
    # Tikhonov 的 μ 是**超参数**，不是自适应阻尼；自适应的是 LM 的 λ。
    mu: list[float] = [0.0] * nv
    mu_ready = False

    def update_mu() -> None:
        nonlocal mu_ready
        if reg <= 0.0 or mu_ready:
            return
        cand = sorted(jtj[i][i] / inv_s2[i] for i in range(nv) if jtj[i][i] > 0)
        c = cand[len(cand) // 2] if cand else 1.0
        for i in range(nv):
            mu[i] = reg * c * inv_s2[i]
        mu_ready = True

    def cost(rr: list[float], xx: list[float]) -> float:
        """‖r‖² + Σμᵢδᵢ²（reg=0 时退化为纯残差平方和，与旧版等价）。"""
        val = sum(v * v for v in rr)
        if reg > 0.0:
            for i in range(nv):
                d = xx[i] - ref[i]
                val += mu[i] * d * d
        return val

    r, trial, resp = run(x)
    best = (cost(r, x), list(x), r, trial, resp)
    lam = lam0
    converged = False
    status = "max_iter"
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
        cur_cost = cost(r, x)
        if verbose:
            print(f"  iter {it:2d}: max|r|={rmax:.3e}  "
                  + " ".join(f"{n}={xi:.6g}" for n, xi in zip(names, x)))
        trace.append({"iter": it, "max_r": rmax, "l2": norm2(r), "lam": lam,
                      "cost": cur_cost, "n_solve": n_solve,
                      "delta_l2": sum((x[i] - ref[i]) ** 2 * inv_s2[i]
                                      for i in range(nv)) ** 0.5,
                      "x": dict(zip(names, x))})
        if rmax <= tol:
            converged = True
            status = "converged"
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

        # ---- 步长：LM + Tikhonov
        jtj = [[sum(jac[i][a] * jac[i][b] for i in range(len(r)))
                for b in range(nv)] for a in range(nv)]
        jtr = [sum(jac[i][a] * r[i] for i in range(len(r))) for a in range(nv)]
        update_mu()
        accepted = False
        alpha = 1.0
        for _try in range(12):
            a = [row[:] for row in jtj]
            g = list(jtr)
            for i in range(nv):
                a[i][i] += lam * max(jtj[i][i], 1e-12)
                if reg > 0.0:
                    # 正则项梯度：∂/∂xᵢ [μᵢ(xᵢ−refᵢ)²] = 2μᵢ(xᵢ−refᵢ)，
                    # 法方程里系数取 μᵢ（与 JᵀJ 同乘了 2，约掉）。
                    a[i][i] += mu[i]
                    g[i] += mu[i] * (x[i] - ref[i])
            try:
                dx = _solve_dense(a, [-v for v in g])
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
            # 接受判据必须用**总目标**（残差 + 正则）。只看 ‖r‖ 会让正则化
            # 完全失效：方向被正则拉住了，但一路照样走到残差最小点。
            if cost(rt, xt) < cur_cost:
                accepted = True
                break
            lam = min(lam * 8.0, lam_max)
            alpha *= 0.5 if clipped else 0.7
        if not accepted:
            if reg > 0.0:
                status = "stationary"
                reason = ("线搜索无法再下降：已到正则化最小二乘驻点"
                          f"（max|r|={max((abs(v) for v in r), default=0.0):.3e}, "
                          f"reg={reg:g}；正则化解的残差本来就不为 0）")
            else:
                status = "line_search_stuck"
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
        if cost(r, x) < best[0]:
            best = (cost(r, x), list(x), list(r), trial, resp)
        if moved <= step_tol * (1.0 + max((abs(v) for v in x), default=0.0)):
            rmax2 = max((abs(v) for v in r), default=0.0)
            if rmax2 <= tol:
                converged = True
                status = "converged"
                reason = f"步长 {moved:.2e} 收敛且残差命中"
            elif reg > 0.0:
                status = "stationary"
                reason = (f"步长 {moved:.2e} 收敛，已到正则化最小二乘驻点"
                          f"（max|r|={rmax2:.3e} > tol={tol:g}："
                          f"reg={reg:g} 的解残差不为 0，这是性质不是失败）")
            else:
                status = "line_search_stuck"
                reason = (f"步长 {moved:.2e} 收敛但残差 {rmax2:.3e}"
                          f" > tol（目标可能不相容或已达最小二乘解）")
            break

    if scratch:
        import shutil
        shutil.rmtree(work, ignore_errors=True)

    if status in ("converged", "stationary"):
        pass                            # 当前点就是解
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
    # Tikhonov 唯一性登记：μ>0 时目标严格凸，欠定/秩亏也给唯一解。
    # 这与"最小范数伪逆"不同——后者只在 δ 范数意义下挑一个，对噪声不设防。
    if reg > 0.0:
        do_type += "+tikhonov_unique"

    # 相对改动量恒计算：reg=0 时它不进目标函数，但仍然量化"解离正则中心多远"，
    # 否则扫描表里 reg=0 一栏是 0，看不出"无正则的解到底偏了多少"。
    delta_l2 = sum((x[i] - ref[i]) ** 2 * inv_s2[i] for i in range(nv)) ** 0.5
    delta_max = max((abs(x[i] - ref[i]) * inv_s2[i] ** 0.5
                     for i in range(nv)), default=0.0)

    return {
        "x": dict(zip(names, x)),
        "model": trial,
        "converged": converged,
        "status": status,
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
        # 正则化的实际口径：报告里必须写出来，否则"残差 9 mm 不收敛"与
        # "目标本身不相容"无法区分。
        "reg": reg,
        "reg_ref": dict(zip(names, ref)),
        "delta_l2": delta_l2,
        "delta_max": delta_max,
    }


# --------------------------------------------------------------------- 便捷封装
def mirror_groups(model: Any, elems: Sequence[int], *,
                  x_mid: float | None = None, deck_z: float = 0.0,
                  tol: float = 0.05, kind: str = "L0",
                  include_unmatched: bool = True,
                  **kw: Any) -> tuple[list[GroupVariable], dict[str, Any]]:
    """按"关于 ``x = x_mid`` 的镜像"把索两两配对，生成对称张拉组。

    为什么用镜像而不是"按序号分组"
    ------------------------------
    序号是建造器的内部产物，换一个 `n_cable` / `panel` 就全变；镜像由**几何**
    决定，模型改了也照样成立。而且它自动识别出"哪些索本来就不对称"
    （边跨 vs 主跨长度不同，绝不能强行同组）。

    配对规则
    --------
    1. 取每根索的**梁端**节点（``|z − deck_z|`` 较小的那端）；
    2. 求镜像坐标 ``x' = 2·x_mid − x``；
    3. 找梁端 ``x`` 最接近 ``x'`` 的另一根索；
    4. **必须互指**（A 的最优是 B 且 B 的最优是 A）才成组，
       否则视为"无镜像"——链式错配（A→B→C）比不配对更危险。

    返回
    ----
    (groups, info)：``groups`` 是 ``GroupVariable`` 列表；``info`` 含
    ``x_mid``、``pairs``（[(a, b)]）、``unmatched``（[e]）、``max_mismatch``
    （配对后两端 x 的最大偏差，用来判断"这模型到底对不对称"）。

    ``include_unmatched=True``（默认）时，配不上的索各自成一个单元素组，
    保证"每根索都有变量"，不会出现"这 3 根索没人管"的静默遗漏。
    """
    nm = _node_map(model)
    em = _elem_map(model)
    xs = [float(n.x) for n in model.nodes]
    if x_mid is None:
        x_mid = 0.5 * (min(xs) + max(xs))

    def deck_x(e: int) -> float:
        el = em[int(e)]
        a, b = nm[el.n1], nm[el.n2]
        na, nb = (a, b) if abs(a.z - deck_z) <= abs(b.z - deck_z) else (b, a)
        return float(na.x)

    dx = {int(e): deck_x(e) for e in elems}
    ids = sorted(dx)
    partner: dict[int, int] = {}
    for a in ids:
        want = 2.0 * x_mid - dx[a]
        best, best_d = 0, float("inf")
        for b in ids:
            if b == a:
                continue
            d = abs(dx[b] - want)
            if d < best_d:
                best, best_d = b, d
        if best and best_d <= tol and partner.get(best, a) == a and best != a:
            # 互指检查放在下面统一做：这里先记录"我选谁"，
            # 然后过滤掉非互指的，避免 A→B 而 B→C 的链式错配。
            partner[a] = best

    pairs: list[tuple[int, int]] = []
    seen: set[int] = set()
    for a in ids:
        b = partner.get(a)
        if b is None or partner.get(b) != a or a in seen or b in seen:
            continue
        pairs.append((a, b))
        seen.update((a, b))

    unmatched = [e for e in ids if e not in seen]
    max_mis = max((abs(dx[a] - (2.0 * x_mid - dx[b])) for a, b in pairs),
                  default=0.0)

    groups = [GroupVariable(kind=kind, elems=list(p), **kw) for p in pairs]
    if include_unmatched:
        groups += [GroupVariable(kind=kind, elems=[e], **kw) for e in unmatched]

    info = {"x_mid": float(x_mid), "pairs": pairs, "unmatched": unmatched,
            "max_mismatch": float(max_mis), "deck_x": dx}
    return groups, info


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
    ]
    if result.get("reg"):
        head.append(f"Tikhonov 正则 reg={result['reg']:g}（正则刚度为数据刚度的 "
                    f"{100 * result['reg']:.3g}%），中心 = 变量初值；"
                    f"末点相对改动量 ||δ||={result['delta_l2']:.3e}、"
                    f"max|δ|={result['delta_max']:.3e}")
    head += [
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
    tail += ["", f"status: {result.get('status', '?')}；"
                 f"收敛（残差命中）: {'是' if result['converged'] else '否'}"
                 f" —— {result['reason']}"]
    nts = result["notes"]
    if nts:
        # 48 根索的真桥会把同类注记写成 48 条，这里只列前 4 条 + 汇总
        tail += ["", "注记:"] + [f"  - {x}" for x in nts[:4]]
        if len(nts) > 4:
            tail.append(f"  …… 另有 {len(nts) - 4} 条同类注记（逐构件略）")
    return "\n".join(head + rows + tail)
