#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""BridgeStudio 纯空间桁架（全 TRUSS）-> ANSYS LINK180 同源导出与对拍。

与 ``ansys_bridge_3d.py``（纯 BEAM）和 ``ansys_bridge_cable.py``（BEAM+LINK
混合）平行、**完全独立**：本模块只处理「整个 ModelSpec3D 里所有 etype 都是
TRUSS」的情形，补齐 6 桥型 × ANSYS 对拍矩阵里最后缺的 truss 一格。

为什么不能复用 ``spec3d_to_apdl`` / ``spec_mixed_to_apdl``
------------------------------------------------------------
* ``spec3d_to_apdl`` 硬校验「单一 etype 且 kind=BEAM」且要求 A/IY/IZ/J/G
  全非零；纯桁架只有 A，直接被拒。
* ``spec_mixed_to_apdl`` 要求同时存在 BEAM 与轴向杆，且要求节点号 1..N
  连续；``truss_3d.build_truss_3d()`` 按 X20 §5.1 紧凑分块编号（节点
  1-9 / 11-18 / 21-29 / 31-38），会触发「要求节点号从 1 连续编号」。

本模块从**同一个 ModelSpec3D** 导出两条链：

    ModelSpec3D.to_dat(compact=False)   -> FEM-Eigen 3D example_3d_report.exe
    spec_truss_to_apdl()                -> ANSYS 18.0 LINK180（全杆单元）
    parse_fem_report_truss / parse_ansys_csv_3d / compare_truss -> 三方对照

关键口径（本机 ANSYS 18.0 + FEM-Eigen 实测，2026-11-20）
------------------------------------------------------------
1. **荷载双写口径**：FEM-Eigen 3D 有两个独立入口，读不同荷载段——线性
   报告器 ``example_3d_report.exe``（``solveModel3D``）只读顶层 ``*CLOAD``；
   阶段求解器（``solveModel3DStages``）只读 ``*STAGE_LOAD``；二者互不重叠
   （``finalStageBucklingModel3D`` 有 stages 时也只读 stage.loads）。
   ``truss_3d.build_truss_3d()`` 直接把同一组荷载写进两段（双写），两个入口
   各取所需、不重复计入。对拍 FEM 侧走线性报告器得到正确结果（跨中挠度
   ~131 mm，与闭式解 5qL⁴/384EI 一致），ANSYS 侧用同一组 F 施加，严格同源。
   注意：任何读模型荷载的代码都不得把顶层与 stage 两段相加，否则得到 2F。
2. **转动自由度**：ANSYS 对纯 LINK180 模型自动只激活 UX/UY/UZ 三自由度
   （转动 DOF 是 inactive，写 ``D,node,ROTX`` 会被忽略并刷警告）。这与
   FEM-Eigen 3D 的 ``buildDofMap3D`` 口径天然一致——纯 TRUSS 节点只有
   3 个平动 DOF。故本导出**不写任何转动约束**；后处理位移/反力的转动列
   补 0，仅为保持 7 列 CSV 与混合单元导出的格式一致。
3. **LINK180 轴力**：``ETABLE,lab,SMISC,1``（与 ansys_bridge_cable.py 同款，
   CB3D03/04 已真跑验证）。FEM report 的 TRUSS 轴力按幅值比较。
4. **非连续编号**：节点号、单元号都不要求从 1 连续。``*DIM`` 数组按
   「排序后的第 i 个 id」作行索引，数组首列写真实 id，后处理 ``*GET`` 用
   真实 id，CSV 首列即真实 id——避免 ANSYS 重编号造成的扁平序列错位。

坐标系：X 纵向 / Y 横向 / Z 竖向（向上为正）；竖向荷载 = DOF3 = ANSYS FZ。
"""
from __future__ import annotations

from pathlib import Path

from model_spec_3d import ModelSpec3D, validate_model_3d
from ansys_bridge_3d import parse_ansys_csv_3d  # noqa: F401  供驱动复用

DOF3_NAME = {1: "UX", 2: "UY", 3: "UZ",
             4: "ROTX", 5: "ROTY", 6: "ROTZ"}
DOF3_LOAD = {1: "FX", 2: "FY", 3: "FZ",
             4: "MX", 5: "MY", 6: "MZ"}


def _num(x: float, fmt: str = "{:.12g}") -> str:
    return fmt.format(float(x))


def _dofs(a: int, b: int) -> list[int]:
    return list(range(a, b + 1))


def _prepare(model: ModelSpec3D) -> tuple[ModelSpec3D, dict]:
    """校验纯桁架模型，导出前规范化荷载到顶层 ``*CLOAD``。

    返回 ``(prepared_model, info)``；不修改入参（用 model_copy 深拷贝）。
    ``info`` 含 etype/材料/real 映射与节点/单元 id 列表。

    荷载：``build_truss_3d()`` 产出的模型已双写（顶层 + stage 同值），本函数
    的聚合只做**幂等兜底**——兼容外部手工传入的、仅挂在 stage 上的模型。
    聚合按 (node, dof) 累加并去重：顶层与 stage 同值时不会重复计入。
    """
    errs, _ = validate_model_3d(model)
    if errs:
        raise ValueError("ModelSpec3D 校验未通过: " + "; ".join(errs))
    if not model.etypes or any(t.kind != "TRUSS" for t in model.etypes):
        raise ValueError("纯桁架导出要求所有 etype 均为 TRUSS")
    if len(model.materials) != 1:
        raise ValueError("纯桁架导出当前只支持单一材料")
    reals = {r.id: r for r in model.reals}
    mats = {m.id: m for m in model.materials}
    for t in model.etypes:
        if t.real not in reals:
            raise ValueError("etype {} 引用了不存在的实常数 {}".format(t.id, t.real))
        if reals[t.real].A <= 0:
            raise ValueError("实常数 {} 的 A 必须为正".format(t.real))
        if t.mat not in mats:
            raise ValueError("etype {} 引用了不存在的材料 {}".format(t.id, t.mat))
    kinds = {t.id: t.kind for t in model.etypes}
    for e in model.elements:
        if e.etype not in kinds:
            raise ValueError("单元 {} 的 etype={} 未定义".format(e.id, e.etype))

    # 荷载口径：顶层 *CLOAD 与阶段 *STAGE_LOAD 若同时存在且同值（建造器双写），
    # 只能算一份——两份相加会让线性报告器读到 2F（跨中挠度恰翻倍）。
    # 规则：顶层非空则以顶层为准（校验与 stage 聚合值是否一致，不一致说明口径
    # 歧义直接报错）；顶层为空才从 stage 聚合兜底（兼容外部仅挂 stage 的模型）。
    stage_acc: dict[tuple[int, int], float] = {}
    for st in model.stages:
        for ld in st.loads:
            stage_acc[(ld.node, ld.dof)] = stage_acc.get((ld.node, ld.dof), 0.0) + ld.value
    if model.loads:
        merged = {(ld.node, ld.dof): ld.value for ld in model.loads}
        for key, val in stage_acc.items():
            other = merged.get(key)
            if other is not None and abs(other - val) > 1e-9 * max(1.0, abs(val)):
                raise ValueError(
                    "顶层 *CLOAD 与阶段 *STAGE_LOAD 在 (node,dof)={} 处不一致"
                    "（{} vs {}），拒绝导出以免荷载翻倍".format(key, other, val))
    else:
        merged = dict(stage_acc)

    prepared = model.model_copy(deep=True)
    # 保留 stages：建造器已双写（顶层 + stage 同值），.dat 里两段都在，
    # 线性报告器读顶层、阶段求解器读 stage，各取所需。这里按上面去重后的
    # merged 重写顶层 loads（兼容外部仅挂 stage 的模型）。
    prepared.loads = [_nodal_load(nd, dof, val)
                      for (nd, dof), val in sorted(merged.items()) if val != 0.0]

    node_ids = sorted(n.id for n in prepared.nodes)
    elem_ids = sorted(e.id for e in prepared.elements)
    if len(set(node_ids)) != len(node_ids) or len(set(elem_ids)) != len(elem_ids):
        raise ValueError("节点/单元 id 不得重复")
    info = dict(
        node_ids=node_ids, elem_ids=elem_ids,
        etype_ids=sorted(t.id for t in model.etypes),
        real_ids=sorted(r.id for r in model.reals),
        mat_ids=sorted(m.id for m in model.materials),
        n_loads=len(prepared.loads),
    )
    return prepared, info


def _nodal_load(node: int, dof: int, value: float):
    from model_spec_3d import NodalLoad3D
    return NodalLoad3D(node=node, dof=dof, value=value)


def spec_truss_to_apdl(model: ModelSpec3D, *, jobname: str,
                       title: str | None = None) -> tuple[str, dict]:
    """把纯 TRUSS ``ModelSpec3D`` 转成 ANSYS 18.0 LINK180 命令流。

    返回 ``(apdl_text, info)``。ANYSIS 作业名 ``jobname`` 决定输出 CSV 前缀。
    """
    prepared, info = _prepare(model)
    mat = prepared.materials[0]
    reals = {r.id: r for r in prepared.reals}
    node_ids, elem_ids = info["node_ids"], info["elem_ids"]
    nnode, nelem = len(node_ids), len(elem_ids)
    row_of_node = {nid: i + 1 for i, nid in enumerate(node_ids)}
    row_of_elem = {eid: i + 1 for i, eid in enumerate(elem_ids)}

    L: list[str] = []
    add = L.append
    apdl_title = (title or prepared.title).encode("ascii", "backslashreplace").decode("ascii")
    add("/BATCH")
    add("/TITLE,{} - LINK180 truss".format(apdl_title))
    add("/PREP7")
    for tid in info["etype_ids"]:
        add("ET,{},LINK180".format(tid))
    for rid in info["real_ids"]:
        add("R,{},{},0.0".format(rid, _num(reals[rid].A)))
    add("MP,EX,{},{}".format(mat.id, _num(mat.E)))
    add("MP,PRXY,1,0.3")
    add("! ---- Nodes (X longitudinal, Y transverse, Z vertical) ----")
    for nd in sorted(prepared.nodes, key=lambda n: n.id):
        add("N,{},{},{},{}".format(nd.id, _num(nd.x), _num(nd.y), _num(nd.z)))
    add("! ---- Elements: FEM eid == ANSYS element number ----")
    for e in sorted(prepared.elements, key=lambda e: e.id):
        t = next(t for t in prepared.etypes if t.id == e.etype)
        add("TYPE,{}".format(t.id))
        add("MAT,{}".format(t.mat))
        add("REAL,{}".format(t.real))
        add("E,{},{}".format(e.n1, e.n2))
    add("! ---- Boundary conditions (LINK180 activates UX/UY/UZ only; no ROT DOF) ----")
    for b in prepared.boundaries:
        if b.k:
            raise ValueError("纯桁架 LINK180 导出暂不支持弹性支承")
        for d in _dofs(*b.dofs):
            if d > 3:
                continue  # 转动已全约束
            add("D,{},{},{}".format(b.node, DOF3_NAME[d], _num(b.value)))
    add("! ---- Nodal loads (same *CLOAD as FEM-Eigen 3D, merged per node/dof) ----")
    for ld in sorted(prepared.loads, key=lambda l: (l.node, l.dof)):
        add("F,{},{},{}".format(ld.node, DOF3_LOAD[ld.dof], _num(ld.value)))
    add("FINISH")
    add("/SOLU")
    add("ANTYPE,STATIC")
    add("SOLVE")
    add("FINISH")

    add("! ---- Post-processing: machine-readable CSV (row-index arrays) ----")
    add("/POST1")
    add("SET,LAST")
    add("*DIM,ADSP,ARRAY,{},7".format(nnode))
    for nid in node_ids:
        r = row_of_node[nid]
        add(" ADSP({},1)={}".format(r, nid))
        for k, comp in enumerate(("X", "Y", "Z"), start=2):
            add(" *GET,TMP,NODE,{},U,{}".format(nid, comp))
            add(" ADSP({},{})=TMP".format(r, k))
        for k in (5, 6, 7):
            add(" ADSP({},{})=0.0".format(r, k))
    add("*CFOPEN,{}_disp,csv".format(jobname))
    add("*VWRITE," + ",".join("ADSP(1,{})".format(k) for k in range(1, 8)))
    add(" (1X,F12.0,6(1X,E18.10))")
    add("*CFCLOS")
    add("*DIM,ARCT,ARRAY,{},7".format(nnode))
    for nid in node_ids:
        r = row_of_node[nid]
        add(" ARCT({},1)={}".format(r, nid))
        for k, comp in enumerate(("FX", "FY", "FZ"), start=2):
            add(" *GET,TMP,NODE,{},RF,{}".format(nid, comp))
            add(" ARCT({},{})=TMP".format(r, k))
        for k in (5, 6, 7):
            add(" ARCT({},{})=0.0".format(r, k))
    add("*CFOPEN,{}_reac,csv".format(jobname))
    add("*VWRITE," + ",".join("ARCT(1,{})".format(k) for k in range(1, 8)))
    add(" (1X,F12.0,6(1X,E18.10))")
    add("*CFCLOS")
    add("! ---- LINK180 axial force SMISC 1 ----")
    add("ETABLE,LKN,SMISC,1")
    add("*DIM,ALK,ARRAY,{},2".format(nelem))
    for eid in elem_ids:
        r = row_of_elem[eid]
        add(" ALK({},1)={}".format(r, eid))
        add(" *GET,TMP,ELEM,{},ETAB,LKN".format(eid))
        add(" ALK({},2)=TMP".format(r))
    add("*CFOPEN,{}_link,csv".format(jobname))
    add("*VWRITE,ALK(1,1),ALK(1,2)")
    add(" (1X,F12.0,1(1X,E18.10))")
    add("*CFCLOS")
    add("ESEL,ALL")
    add("FINISH")
    add("/EXIT,NOSAVE")
    info["apdl_bytes"] = len("\n".join(L))
    return "\n".join(L) + "\n", {**info, "prepared_model": prepared}


def parse_fem_report_truss(path: Path) -> dict:
    """解析 C++ ``example_3d_report.exe`` 的纯桁架 report。

    纯 TRUSS 节点只有 3 平动 DOF，位移段每行是 ``id ux uy uz``（3 值，
    非 6 值）。本函数补 0 成 6 分量，与 ANSYS ``_disp.csv`` 对齐。
    轴力段 ``<eid> TRUSS N=<val>`` 解析为 ``force[eid]["N"]``。
    """
    disp: dict[int, list[float]] = {}
    force: dict[int, dict[str, float]] = {}
    section = ""
    for raw in Path(path).read_text(encoding="utf-8", errors="replace").splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        if "节点位移" in line:
            section = "disp"
            continue
        if "单元内力" in line or "单元应力" in line or "支座反力" in line:
            section = "force" if "单元内力" in line else ""
            continue
        toks = line.replace(",", " ").split()
        try:
            key = int(toks[0])
        except (ValueError, IndexError):
            continue
        if section == "disp":
            try:
                vals = [float(v) for v in toks[1:4]]
            except ValueError:
                continue
            if len(vals) >= 3:
                disp[key] = vals + [0.0] * (6 - len(vals))
        elif section == "force":
            kv: dict[str, float] = {}
            for t in toks[1:]:
                if "=" in t:
                    k, _, v = t.partition("=")
                    try:
                        kv[k] = float(v)
                    except ValueError:
                        pass
            if "N" in kv:
                force[key] = kv
    return {"disp": disp, "force": force}


def compare_truss(model: ModelSpec3D, fem: dict,
                  adisp: dict, areac: dict, alink: dict,
                  *, stem: str, tol: float = 1e-3) -> tuple[str, bool]:
    """纯桁架三方对照：节点位移（3 平动）/ 杆轴力 / 竖向力平衡。"""
    lines: list[str] = []
    ok_all = True
    add = lines.append
    add("=" * 92)
    add("纯空间桁架校核: {}  (FEM-Eigen 3D / ANSYS LINK180)".format(stem))
    add("=" * 92)
    add("模型: {} 节点 / {} 单元 / 全 TRUSS / Z 竖向".format(
        len(model.nodes), len(model.elements)))
    for t in model.etypes:
        rc = next(r for r in model.reals if r.id == t.real)
        add("  etype {} TRUSS  A={:.6g} m2  real={}".format(t.id, rc.A, t.real))
    add("口径: 荷载双写（顶层 *CLOAD + 阶段 *STAGE_LOAD 同值，各入口只取一段）；"
        "ANSYS LINK180 全杆单元")
    add("      纯 TRUSS 节点只有 3 平动 DOF（LINK180 不激活转动，与 FEM 内核一致）")
    add("")

    # [1] 节点位移（3 平动）
    add("[1] 严格校核 — 节点位移 3 平动 (FEM-Eigen 3D vs ANSYS LINK180)")
    allv: list[tuple[int, int, float, float]] = []
    for nd in sorted(fem["disp"]):
        f, a = fem["disp"][nd], adisp.get(nd)
        if a is None or len(a) < 3:
            ok_all = False
            add("  缺少 ANSYS 节点 {} 位移".format(nd))
            continue
        for k in range(3):
            allv.append((nd, k + 1, f[k], a[k]))
    if allv:
        dmax = max(abs(f - a) for _, _, f, a in allv)
        scale = max(max(abs(f), abs(a)) for _, _, f, a in allv) or 1.0
        rel = dmax / scale
        ok = rel <= tol
        ok_all &= ok
        add("  {} 节点 x 3 DOF = {} 项; 最大绝对差 {:.6e}, 量级 {:.6e}, "
            "相对 {:.3e}  {}".format(len(fem["disp"]), len(allv), dmax, scale,
                                    rel, "PASS" if ok else "FAIL"))
        for lbl, k in (("UX", 0), ("UY", 1), ("UZ", 2)):
            sub = [(f, a) for _, d, f, a in allv if d == k + 1]
            if sub:
                add("    {:<3s} 最大幅值 {:<16.8g} 最大差 {:<12.4g}".format(
                    lbl, max(abs(f) for f, _ in sub),
                    max(abs(f - a) for f, a in sub)))
    else:
        ok_all = False
        add("  无可比位移数据  FAIL")

    # [2] 杆轴力幅值
    add("")
    add("[2] 严格校核 — 桁架杆轴力幅值 (FEM-Eigen 3D vs ANSYS LINK180 SMISC 1)")
    ax: list[tuple[int, float, float]] = []
    for e in sorted(fem["force"]):
        f = fem["force"][e].get("N")
        a = alink.get(e)
        if f is None or a is None or not a:
            ok_all = False
            add("  缺少单元 {} 轴力 (fem={}, ansys={})".format(
                e, f is not None, a is not None))
            continue
        ax.append((e, abs(f), abs(a[0])))
    if ax:
        dmax = max(abs(f - a) for _, f, a in ax)
        scale = max(max(f, a) for _, f, a in ax) or 1.0
        rel = dmax / scale
        ok = rel <= tol
        ok_all &= ok
        add("  {} 根杆; 最大绝对差 {:.6e}, 量级 {:.6e}, 相对 {:.3e}  {}".format(
            len(ax), dmax, scale, rel, "PASS" if ok else "FAIL"))
        add("  轴力 (FEM / ANSYS, N) 前 10 根 + 最大杆力:")
        for e, f, a in ax[:10]:
            add("    elem {:<4d} {:<18.8g} {:<18.8g}".format(e, f, a))
        mx = max(ax, key=lambda t: t[1])
        add("  最大杆力 {:.8g} N (elem {})".format(mx[1], mx[0]))
    else:
        ok_all = False
        add("  无可比轴力数据  FAIL")

    # [3] 竖向力平衡自查
    add("")
    add("[3] ANSYS 支座反力 / 外荷载 竖向力平衡自查")
    add("    注: 只统计有竖向约束的支座节点；无约束但受载节点的 RF 是残差，不计入。")
    # 顶层与 stage 双写同值时只算一份：顶层非空以顶层为准，否则退回 stage。
    load_src = model.loads if model.loads else [
        ld for st in model.stages for ld in st.loads]
    fz_load = sum(ld.value for ld in load_src if ld.dof == 3)
    sup = [b.node for b in model.boundaries if 3 in _dofs(*b.dofs)]
    fz_reac = sum(areac.get(nd, [0.0] * 6)[2] for nd in sup)
    bal = abs(fz_load + fz_reac)
    scale = max(abs(fz_load), 1.0)
    ok = bal / scale <= tol
    ok_all &= ok
    add("  外荷载 ΣFZ = {:.8g} N, 支座反力 ΣFZ = {:.8g} N, 残差 {:.6e} "
        "({:.3e})  {}".format(fz_load, fz_reac, bal, bal / scale,
                             "PASS" if ok else "FAIL"))
    add("  竖向支座 {} 个: {}".format(len(sup), sup))
    for nd in sup:
        add("    node {:<4d} RF_FZ = {:>16.8g} N".format(
            nd, areac.get(nd, [0.0] * 6)[2]))

    add("")
    add("=" * 92)
    add("总判定: " + ("PASS —— 空间桁架建模 -> FEM-Eigen 3D -> ANSYS LINK180 "
                     "校核流程打通，结果严格一致" if ok_all
                     else "FAIL —— 存在超差项，需排查"))
    add("=" * 92)
    return "\n".join(lines) + "\n", bool(ok_all)
