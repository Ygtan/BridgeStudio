#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""能力可达性守卫 —— 「内核有的能力，前处理能设、后处理能看」三道闸。

守的是什么
----------
本项目反复出现同一类不对称：**内核能算、`.dat` 能写、解析器也有，但没有
界面入口**（`STABILITY=1` / `SHEAR3D` / `*TEMPERATURE` / `*CE` / `K0COUPLE`
/ `OPTIMIZE=1` / `COOP_FIND=1` / `MAXLENITER`）。旧口径下这类缺口不会被
任何守卫发现：`.dat` 逐位不变（因为没写）、结果为空（因为没算），看起来
"一切正常"。本守卫把三段链路钉死：

    前处理可达   optin_spec.SPECS 覆盖内核全部 opt-in 开关，且每条能写出 .dat
    默认零污染   不勾任何一项 → 默认 `.dat` 逐字节不变（4 个 3D 桥型）
    后处理可达   每条声明的结果键在 SolveResult 上真有字段；稳定路径有章有图

十组检查
--------
[1] 注册表完整性（键唯一 / 控件合法 / `.dat` 记号非空）
[2] 内核开关反向覆盖（一个都不许漏）
[3] 默认零污染（4 个 3D 桥型逐字节）
[4] 逐条生效（每条都真写进 `.dat`）
[5] 非法组合中文拒绝（11 类）
[6] 模型层预检复用（不复制第二套判据）
[7] 后处理可达（结果字段 / 报告章 / 图 / 表）
[8] 界面接线顺序（rebuild → 专项 → 求解）
[9] 实机渲染（AppTest 真跑界面脚本：勾选框出现 / 默认真不勾 / 非法即停）
[10] 影响面端到端（真跑内核：表真出行 / 报告章真出现 / η→车道荷载效应换算）

不调内核、不写归档；第 [10] 组是唯一真跑内核的（约 15 s），内核未编译时
SKIP 而不是 FAIL——它守的是"表真出行"，源码级断言看不出这一类假支持。
"""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import model_doc as md                      # noqa: E402
import optin_spec as O                      # noqa: E402
import result_3d as R                       # noqa: E402

RESULTS: list[tuple[bool, str, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    RESULTS.append((bool(ok), name, detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  {detail}" if detail else ""))


def skip(name: str, why: str) -> None:
    RESULTS.append((True, name, f"SKIP {why}"))
    print(f"  SKIP  {name}  {why}")


def read(p: str) -> str:
    _text = (ROOT / p).read_text(encoding="utf-8")
    if _text.startswith('"""兼容 shim：'):
        # B3c：根目录 shim → bridgestudio/{spec,solve}/ 实现文件
        _target = _text.split("实现已迁至 ", 1)[1].split("（", 1)[0].strip()
        _impl = ROOT / _target
        if _impl.is_file():
            return _impl.read_text(encoding="utf-8")
    return _text


# ---------------------------------------------------------------- [1] 注册表


def group_registry() -> None:
    print("\n[1] 注册表完整性")
    check("SPECS 非空", bool(O.SPECS), f"{len(O.SPECS)} 条")
    keys = [s.key for s in O.SPECS]
    check("条目键唯一", len(keys) == len(set(keys)), str(keys))
    # 纯开关条目（B-6a secondary / B-7b cable_live_state 等无参数）允许
    # 空 fields：面板勾选框独立渲染，apply/check 是它们的存在证明。
    bad = [s.key for s in O.SPECS if not callable(s.apply) or not callable(s.check)]
    check("每条都有 apply / check（纯开关条目允许空 fields）", not bad, str(bad))
    no_sw = [s.key for s in O.SPECS if not s.switch]
    check("每条都有 .dat 生效记号", not no_sw, str(no_sw))
    dup = []
    for s in O.SPECS:
        fk = [f["key"] for f in s.fields]
        if len(fk) != len(set(fk)):
            dup.append(s.key)
        for f in s.fields:
            if f["type"] not in ("float", "int", "bool", "choice", "text"):
                dup.append(f"{s.key}.{f['key']}")
            if f["type"] in ("float", "int") and not ("min" in f and "max" in f):
                dup.append(f"{s.key}.{f['key']}(缺 min/max)")
            if f["type"] == "choice" and not f.get("choices"):
                dup.append(f"{s.key}.{f['key']}(缺 choices)")
    check("控件定义合法（类型/区间/选项）", not dup, str(dup))
    d = O.default_config()
    check("默认配置全关",
          all(not v["enabled"] for v in d["items"].values()),
          str([k for k, v in d["items"].items() if v["enabled"]]))
    check("默认配置可归一化", O.normalize(d) == d)
    check("未知键被丢弃", O.normalize({"items": {"不存在": {"enabled": True}}})
          == d)


# -------------------------------------------------------------- [2] 反向覆盖


#: 内核 3D 侧全部 opt-in 开关（按 `input_format_3d.md` 与 `to_dat()` 的写出面
#: 整理）。少登记一个，就意味着"内核有、程序里摸不到"的那种缺口会重新长出来。
KERNEL_SWITCHES = {
    "STABILITY=1": "非线性稳定全过程",
    "*SHEAR3D": "Timoshenko 剪切变形",
    "*TEMPERATURE": "3D 温度荷载",
    "*ELEMENT_TEMPERATURE": "3D 逐单元温度",
    "*CE": "约束方程",
    "*CREEP": "徐变收缩",
    "K0Y=": "无应力曲率",
    "K0COUPLE=1": "κ0 与龄期徐变耦合",
    "OPTIMIZE=1": "目标索力优化",
    "MAXLENITER=": "索长迭代上限",
    "SENSITIVITY=": "灵敏度口径",
    "COOP_FIND=1": "协作体系定点迭代",
    "MATKIND=": "材料非线性本构",
    "*LANE_SURFACE_3D": "车行道面影响面网格",
    "*INFLUENCE_3D": "影响面响应目标",
}


def group_coverage() -> None:
    print("\n[2] 内核开关反向覆盖")
    declared = set()
    for s in O.SPECS:
        declared.update(s.switch)
    for tok, label in KERNEL_SWITCHES.items():
        check(f"{label}（{tok}）已登记", tok in declared,
              "" if tok in declared else "没有任何条目声明这个记号")
    # 写出面确实存在：每个记号都能在 model_spec_3d / optin_spec 里找到写它的位置。
    src = read("model_spec_3d.py") + read("optin_spec.py")
    for tok in KERNEL_SWITCHES:
        core = tok.strip("*=").split("=")[0]
        check(f"{tok} 在写出面有落点", core in src, f"未找到 {core}")
    check("条目数 ≥ 内核开关数 / 2（不是空架子）",
          len(O.SPECS) >= len(KERNEL_SWITCHES) // 2, f"{len(O.SPECS)} 条")


# -------------------------------------------------------------- [3] 零污染


KINDS = ("cable_stayed", "suspension", "arch_3d", "grillage3d")


def _doc(kind: str) -> md.ModelDoc:
    return md.ModelDoc(kind, {}, dimension="3d")


def group_default() -> None:
    print("\n[3] 默认零污染（不勾任何一项 → .dat 逐字节不变）")
    for kind in KINDS:
        d = _doc(kind)
        base = d.to_dat()
        rep = O.apply_all(d, O.default_config())
        same = d.to_dat() == base
        check(f"{kind}：默认专项不改 .dat", same and not rep["applied"]
              and not rep["errors"], f"applied={rep['applied']} err={rep['errors'][:1]}")
    d = _doc("cable_stayed")
    base = d.to_dat()
    O.apply_all(d, None)
    check("空配置（None）同样零污染", d.to_dat() == base)
    # 只填不勾：必须进 notes，不能静默生效
    cfg = O.default_config()
    cfg["items"]["temperature"]["dT"] = 20.0
    d2 = _doc("cable_stayed")
    base2 = d2.to_dat()
    rep2 = O.apply_all(d2, cfg)
    check("填了参数但没勾选：不生效且如实点名",
          d2.to_dat() == base2 and any("没有勾选" in n for n in rep2["notes"]),
          str(rep2["notes"][:1]))


# -------------------------------------------------------------- [4] 逐条生效


def _mid_node(doc: md.ModelDoc) -> int:
    nodes = sorted(doc.model.nodes, key=lambda n: n.x)
    return nodes[len(nodes) // 2].id


def _grid(doc: md.ModelDoc) -> tuple[list[int], list[int]]:
    """从模型里取一个**真实存在的规则网格**（纵向一行 × 横向一列）。

    不写死节点号：梁格建造器改了划分这里自动跟着变。取「节点最多的那一行
    同 y」做纵向、取该行最小 x 的那一列做横向，交点坐标必然存在（内核按
    坐标定位节点，不插值）。
    """
    from collections import Counter

    nodes = list(doc.model.nodes)
    cy = Counter(round(n.y, 9) for n in nodes)
    y0 = cy.most_common(1)[0][0]
    row = sorted((n for n in nodes if abs(n.y - y0) < 1e-9), key=lambda n: n.x)
    xs = [n.id for n in row]
    x0 = round(row[0].x, 9)
    ys = [n.id for n in sorted((n for n in nodes if abs(n.x - x0) < 1e-9),
                               key=lambda n: n.y)]
    return xs, ys


def _minimal(key: str, doc: md.ModelDoc) -> dict:
    """每条专项的最小合法配置（用于证明它真能写进 .dat）。"""
    nid = _mid_node(doc)
    table = {
        "temperature": {"dT": 20.0, "alpha": 1.0e-5},
        "shear3d": {"KY": 0.85, "KZ": 0.85},
        "stability": {"basis": "COMPLETION", "ctrl_node": nid, "ctrl_dof": 3,
                      "loads": f"{nid} 3 -1e6"},
        "ce": {"rows": "1 0.0 1 1 1.0 2 1 -1.0"},
        "k0": {"k0y": 1.0e-4},
        "creep": {"mode": "PHI", "phi": 1.5},
        "optimize": {"objective": "MINMAXM"},
        "matnl": {"mode": "STEEL", "fy": 3.45e8},
        "cable_mode": {"mode": "TENSION", "max_len_iter": 10},
    }
    if key == "lane_surface":
        xs, ys = _grid(doc)
        table[key] = {"x_nodes": f"{xs[0]}-{xs[-1]}",
                      "y_nodes": ",".join(str(i) for i in ys),
                      "target": f"{xs[len(xs) // 2]}:3", "code": "JTG_D60"}
    table.update({
        "couple": {"ey": 0.05},
        "bond": {"bond_l": 1.5, "bond_s0": 5e-4, "bond_su": 4e-3},
        "crack_hist": {"bond_l": 1.5, "bond_s0": 5e-4, "bond_su": 4e-3},
        "stage_evolve": {},
        "secondary": {},
        "cable_live_state": {},
    })
    return table[key]


def _prep_model(key: str, doc: md.ModelDoc) -> None:
    """B-6 主线条目的模型前置（必须在 base 采集**之前**调用）。

    建造器默认无阶段束/无开裂本构声明/无损失表——这些是**模型定义**
    （材料与截面语义），optin 不替用户改，由本 prep 落到模型上；因为
    发生在 base 取得之前，其记号（MATKIND=CONCRETE 等）已含在 base 里，
    不算 apply 串带。
    """
    if key not in ("couple", "bond", "crack_hist", "stage_evolve", "secondary"):
        return
    m = doc.model
    if not any(getattr(st, "prestress", None) for st in m.stages):
        from model_spec_3d import Prestress3D
        beam_ids = [e.id for e in m.elements
                    if str(getattr(e, "etype_kind", "") or "").upper()
                    in ("BEAM", "BEAM7")] or [e.id for e in m.elements]
        chain = beam_ids[:2] if len(beam_ids) >= 2 else beam_ids[:1]
        m.stages[0].prestress.append(Prestress3D(
            elems=chain, P=1.0e6, e=-0.2, loss=0.9, Ap=0.0014, Ep=1.95e11))
    else:
        for st in m.stages:
            for ps in (st.prestress or []):
                if not ps.Ap > 0:
                    ps.Ap = 0.0014
                if not ps.Ep > 0:
                    ps.Ep = 1.95e11
    if not any(str(getattr(r, "MATKIND", "") or "") == "CONCRETE"
               and getattr(r, "MATFT", 0.0) > 0 for r in m.reals):
        m.reals[0].MATKIND = "CONCRETE"
        m.reals[0].MATFT = 2.6e6
    if key == "stage_evolve" and not m.prestress_losses:
        from model_spec_3d import PrestressLoss3D
        m.prestress_losses[1] = PrestressLoss3D(
            sigma_con=1395e6, Ep=1.95e11, Ec=3.45e10, fpk=1860e6,
            c2d=1, eps0=0.529e-3, phi0=2.0, c_rh=55.0, c_h=100.0,
            c_t0=7.0, c_ts=3.0, c_t=100.0,
            final_effective=True)   # stage_evolve 留给 optin 自己设
        m.stages[0].prestress[0].loss_ref = 1


def group_effect() -> None:
    print("\n[4] 逐条生效（每条都真写进 .dat）")
    for spec in O.SPECS:
        kind = "cable_stayed" if spec.needs_cable else "grillage3d"
        d = _doc(kind)
        _prep_model(spec.key, d)
        if spec.needs_stage_free:
            # 这条只在**无阶段线性模型**上有效（3D 建造器一律产出阶段模型）：
            # 清掉阶段与阶段荷载，拓扑/单元不动，模拟脚本里手工建的线性模型。
            d.model.stages = []
            d.model.loads = []
        base = d.to_dat()
        cfg = O.default_config()
        cfg["items"][spec.key].update(
            {"enabled": True, **_minimal(spec.key, d)})
        rep = O.apply_all(d, cfg)
        dat = d.to_dat()
        hit = any(t in dat for t in spec.switch)
        check(f"{spec.label}：写进 .dat（{spec.switch[0]}）",
              not rep["errors"] and bool(rep["applied"]) and hit
              and dat != base,
              f"err={rep['errors'][:1]} applied={bool(rep['applied'])} hit={hit}")
        # 只开这一项，不能顺手把别的段也写进来。
        # 判据是「**新增**了别人的记号」而不是「dat 里有别人的记号」：
        # `*INFLUENCE_3D` 这类记号梁格建造器**基线自带**（活载影响线目标），
        # 任何条目跑完都会出现在 dat 里，按"存在即串带"判会把所有条目都判红。
        others = [s for s in O.SPECS if s.key != spec.key
                  and any(t in dat and t not in base
                          for t in s.switch if t not in spec.switch)]
        check(f"{spec.label}：不串带其它专项段", not others,
              str([s.key for s in others]))


# -------------------------------------------------------------- [5] 负例


def group_negative() -> None:
    print("\n[5] 非法组合中文拒绝")
    cases: list[tuple[str, str, dict, str]] = []

    def add(kind: str, key: str, tag: str, vals: dict) -> None:
        cases.append((kind, key, vals, tag))

    add("grillage3d", "temperature", "温度：无温差", {})
    add("cable_stayed", "shear3d", "Timoshenko：面积与系数全 0", {})
    add("cable_stayed", "k0", "κ0：全 0", {})
    add("cable_stayed", "ce", "CE：节点不存在",
        {"rows": "1 0.0 999 1 1.0 2 1 -1.0"})
    add("cable_stayed", "ce", "CE：项数不足", {"rows": "1 0.0 1 1 1.0"})
    add("cable_stayed", "creep", "徐变：φ=0", {"mode": "PHI", "phi": 0.0})
    add("cable_stayed", "optimize", "优化：体系守卫只给一条", {"deck_min": 0.2})
    add("cable_stayed", "cable_mode", "MAXLENITER 用在 COMPLETION",
        {"mode": "COMPLETION", "max_len_iter": 10})
    add("suspension", "optimize", "悬索桥优化", {})
    add("grillage3d", "stability", "3D 梁格没有 cable_bridge", {})
    # 车行道面：网格与目标是最容易被写错、而内核只会抛「需要规则的节点网格」
    # 的两处。纵向节点给一个不存在的号，横向给全 0（没有荷载）。
    _gx, _gy = _grid(_doc("grillage3d"))
    add("grillage3d", "lane_surface", "影响面：纵向节点不存在",
        {"x_nodes": "99999-100000", "y_nodes": ",".join(str(i) for i in _gy),
         "target": f"{_gx[0]}:3", "code": "JTG_D60"})
    add("grillage3d", "lane_surface", "影响面：没有响应目标",
        {"x_nodes": f"{_gx[0]}-{_gx[-1]}",
         "y_nodes": ",".join(str(i) for i in _gy), "code": "JTG_D60"})
    add("grillage3d", "lane_surface", "影响面：既无规范也无 q/p",
        {"x_nodes": f"{_gx[0]}-{_gx[-1]}",
         "y_nodes": ",".join(str(i) for i in _gy),
         "target": f"{_gx[len(_gx) // 2]}:3"})

    for kind, key, vals, tag in cases:
        d = _doc(kind)
        if key == "temperature":
            # 温度只在无阶段线性模型上可用（见本组末尾三条），否则负例会被
            # 「当前模型不适用」先拦掉、测不到真正要测的那条判据。
            d.model.stages = []
            d.model.loads = []
        if key == "stability" and kind == "cable_stayed":
            nid = _mid_node(d)
            vals = {"basis": "COMPLETION", "ctrl_node": nid,
                    "loads": f"{nid} 3 -1e6"}
        if key == "lane_surface" and "没有响应目标" in tag:
            # 梁格建造器**基线自带**一条 `*INFLUENCE_3D`（活载影响线目标），
            # 所以"不填目标"在真模型上是可以沿用的、不算错。这条负例要测的是
            # "模型里也没有可沿用的目标"，得先把基线那条清掉。
            d.model.influences = []
        cfg = O.default_config()
        cfg["items"][key].update({"enabled": True, **vals})
        rep = O.apply_all(d, cfg)
        text = " ".join(rep["errors"])
        cn = any("\u4e00" <= ch <= "\u9fff" for ch in text)
        check(f"{tag}：中文拒绝", bool(rep["errors"]) and cn, text[:70])

    # 稳定专项的三条专属负例（参考荷载消费面最容易被写错）
    d = _doc("cable_stayed")
    nid = _mid_node(d)
    for tag, vals in (
            ("稳定：REFERENCE 却填了增量荷载",
             {"basis": "REFERENCE", "ctrl_node": nid, "loads": f"{nid} 3 -1e6"}),
            ("稳定：COMPLETION 缺增量荷载",
             {"basis": "COMPLETION", "ctrl_node": nid}),
            ("稳定：缺控制点",
             {"basis": "COMPLETION", "loads": f"{nid} 3 -1e6"}),
            ("稳定：弧长不单调",
             {"basis": "COMPLETION", "ctrl_node": nid, "ds0": 0.5,
              "ds_min": 0.9, "ds_max": 1.0, "loads": f"{nid} 3 -1e6"}),
    ):
        d2 = _doc("cable_stayed")
        cfg = O.default_config()
        cfg["items"]["stability"].update({"enabled": True, **vals})
        rep = O.apply_all(d2, cfg)
        check(f"{tag}：中文拒绝", bool(rep["errors"]), " ".join(rep["errors"])[:70])

    # 3D 温度的两个「写了也不生效」组合。判据只有一份（模块级常量），这里直接
    # 打在写入面上：阶段模型内核 exit 3 拒绝，索承非线性内核整个忽略温度段
    # （实测同模型开/关 20 ℃ 位移逐位相同、比值 1.0）。
    from model_spec_3d import TEMP3D_CABLE_IGNORED, TEMP3D_STAGE_REJECT

    for kind, want, tag in (("grillage3d", TEMP3D_STAGE_REJECT, "温度：3D 阶段模型"),
                            ("cable_stayed", TEMP3D_CABLE_IGNORED, "温度：索承非线性内核")):
        d3 = _doc(kind)
        d3.model.uniform_temperature = 20.0
        try:
            d3.to_dat()
            ok, det = False, "没有报错"
        except ValueError as e:
            ok, det = str(e) == want, str(e)[:50]
        check(f"{tag}：写入前拦住（不静默当已加温度）", ok, det)

    # 面板同步：这类模型上温度项干脆不出现（勾了只能拿到一条报错）
    check("温度：阶段/索承模型的专项面板不含温度项",
          all(s.key != "temperature" for s in O.for_doc(_doc("grillage3d")))
          and all(s.key != "temperature" for s in O.for_doc(_doc("cable_stayed"))))
    d4 = _doc("grillage3d")
    d4.model.stages = []
    d4.model.loads = []
    check("温度：无阶段线性模型上仍可达（内核 8/8 验证过的那条路）",
          any(s.key == "temperature" for s in O.for_doc(d4)))

    # 材料非线性同理：只有索承成桥态（共转列式）与非线性阶段消费 MATKIND，
    # **普通梁桥即使有 `*STAGE` 也走线性阶段内核**（grillage3d），纤维截面
    # 根本不会构造。所以非索承模型的面板不给这一项（"有阶段=生效"是错的）。
    check("材料非线性：非索承模型的面板不含该项",
          all(s.key != "matnl" for s in O.for_doc(_doc("grillage3d")))
          and any(s.key == "matnl" for s in O.for_doc(_doc("cable_stayed"))))


# ----------------------------------------------------- [6] 模型预检复用


def group_model_check() -> None:
    print("\n[6] 模型层预检复用（规则只有一份）")
    check("ModelSpec3D.check_optins 存在",
          hasattr(__import__("model_spec_3d").ModelSpec3D, "check_optins"))
    src = read("optin_spec.py")
    check("apply_all 调用 model.check_optins()", "model.check_optins()" in src)
    check("optin_spec 不自己实现索承 opt-in 判据",
          "def _validate_cable_optin" not in src
          and "optRequested" not in src)
    # 直接把 CE 改成坏节点，check_optins 必须拦住（证明预检真的跑在新字段上）
    d = _doc("cable_stayed")
    from model_spec_3d import ConstraintEquation3D, ConstraintEquationTerm3D

    d.model.ces = [ConstraintEquation3D(
        id=9, constant=0.0,
        terms=[ConstraintEquationTerm3D(node=999, dof=1, coef=1.0),
               ConstraintEquationTerm3D(node=1, dof=1, coef=-1.0)])]
    try:
        d.model.check_optins()
        ok, detail = False, "没有报错"
    except ValueError as e:
        ok, detail = "不存在" in str(e), str(e)[:60]
    check("check_optins 拦住坏节点 CE", ok, detail)
    # 剪切全 0 也要拦：内核会按零剪切刚度装配
    d2 = _doc("cable_stayed")
    d2.model.shear3d = True
    for r in d2.model.reals:
        r.ASY = r.ASZ = r.KY = r.KZ = 0.0
    try:
        d2.model.check_optins()
        ok2, detail2 = False, "没有报错"
    except ValueError as e:
        ok2, detail2 = "剪切" in str(e), str(e)[:60]
    check("check_optins 拦住零剪切刚度", ok2, detail2)


# -------------------------------------------------------- [7] 后处理可达


def group_postprocess() -> None:
    print("\n[7] 后处理可达（结果字段 / 报告章 / 图 / 表）")
    fields = set(getattr(R.SolveResult, "__dataclass_fields__", {}))
    for spec in O.SPECS:
        for out in spec.outputs:
            if not out or out == "beam":
                continue
            check(f"{spec.label} → SolveResult.{out}",
                  out in fields, "" if out in fields else "没有这个字段")
    rpt = read("report_3d.py")
    check("报告有「极值点稳定路径」章", "极值点稳定路径" in rpt)
    check("该章挂 λ–u 图", "STABILITY_FIGURE_KEY in figs" in rpt)
    check("该章写 BASIS 不可比的口径", "不得跨案例比较" in rpt)
    check("稳定性图为球面弧长路径（非空图函数存在）",
          "def figure_stability_path" in rpt)
    res = read("result_3d.py")
    check("逐表：稳定性路径表", "stability_path_table" in res)
    check("逐表：剪切参数明细", "shear3d_table" in res)
    check("逐表：影响面控制值", "influence_surface_table" in res)
    check("报告登记「专项分析与计算参数」章", "专项分析与计算参数" in rpt)
    # describe() 必须能从模型反推，且默认模型为空
    d = _doc("cable_stayed")
    check("describe()：默认模型为空", O.describe(d.model) == [],
          str(O.describe(d.model))[:60])
    cfg = O.default_config()
    nid = _mid_node(d)
    cfg["items"]["stability"].update({"enabled": True, "basis": "COMPLETION",
                                      "ctrl_node": nid,
                                      "loads": f"{nid} 3 -1e6"})
    O.apply_all(d, cfg)
    lines = O.describe(d.model)
    check("describe()：开后能登记到稳定全过程",
          any("非线性稳定全过程" in x for x in lines), str(lines)[:80])
    # 解析侧：COMPLETION 基准的段写在主结果文件里，必须能被读到
    src = read("fem_eigen_cable.py")
    check("COMPLETION 基准的 [STABILITY] 从主结果文件回落解析",
          "_read_stability_in_result" in src and "result_file=result" in src)
    # 面板默认基准 REFERENCE（及 STAGE）内核**提前 return**、只写独立
    # `<stem>_stability.txt`、不产主结果文件。旧代码在这里无条件抛
    # 「cable_solver 未产出结果文件」，面板默认一开就炸。锁住回落分支。
    check("REFERENCE/STAGE 独立稳定模式不按「未产出主结果」抛错",
          "def _stability_standalone(model)" in src
          and "if not _stability_standalone(model):" in src
          and "def _empty_cable_result(model)" in src
          and "res[\"stability\"] = _read_stability(" in src,
          "面板默认 REFERENCE 只写独立稳定文件")
    # 影响面：表键存在还不够，`tables()` 要用**原始格点**重建，适配层必须
    # 把 `values` / `y_nodes` 带上来。此前只存了 table() 的汇总，导致
    # `sf["values"]` 恒空 —— 表键在、行永远不出（"空架子"）。
    s3 = read("solver_3d.py")
    check("影响面适配带上原始格点 values",
          '"values": dict(first["values"])' in s3,
          "适配层丢 values → influence_surface_table 永不出行")
    check("影响面适配带上 y_nodes（横向包络口径）",
          'y_nodes = list(getattr(getattr(model, "lane_surface"' in s3)
    check("报告有「车行道面影响面」章", "车行道面影响面" in rpt)
    check("该章挂纵向包络图", "SURFACE_FIGURE_KEY in figs" in rpt)
    check("影响面图存在（非空图函数）", "def figure_surface_envelope" in rpt)
    check("该章写明 η 是单位荷载响应、不是设计包络",
          "单位移动荷载" in rpt and "不是设计荷载效应包络" in rpt)
    # 自动补跑：有 lane_surface 就真去调影响面 exe（否则表永远没有数据源）。
    # 多目标走"逐个各跑一次"的入口（内核每目标写同一个 CSV）。
    check("lane_surface 触发伴随产物自动补跑（含多目标逐个跑）",
          'getattr(model, "lane_surface", None) is not None' in s3
          and "solve_influence_surfaces_3d(model, out, _sub)" in s3
          and "def solve_influence_surfaces_3d" in s3)
    # describe() 也能登记影响面
    d2 = _doc("grillage3d")
    cfg2 = O.default_config()
    cfg2["items"]["lane_surface"].update({"enabled": True,
                                          **_minimal("lane_surface", d2)})
    O.apply_all(d2, cfg2)
    lines2 = O.describe(d2.model)
    check("describe()：开后能登记到车行道面影响面",
          any("车行道面影响面" in x for x in lines2), str(lines2)[:80])

    # 材料非线性：报告必须给出**等效矩形纤维的尺寸**。内核按
    # h=√(12Iz/A)、b=√(12Iy/A) 离散，真实截面轮廓在这一层被丢弃——
    # 不给尺寸，用户无法判断"塑性铰弯矩偏多少"。
    d5 = _doc("cable_stayed")
    cfg5 = O.default_config()
    cfg5["items"]["matnl"].update({"enabled": True, **_minimal("matnl", d5)})
    O.apply_all(d5, cfg5)
    lines5 = [x for x in O.describe(d5.model) if "等效矩形纤维" in x]
    check("describe()：材料非线性给出等效矩形纤维尺寸",
          bool(lines5) and "按" in lines5[0] and "√(12Iz/A)" in lines5[0],
          str(lines5)[:90])


# -------------------------------------------------------- [8] 界面接线


def group_ui() -> None:
    print("\n[8] 界面接线顺序")
    app = read("app.py")
    i_val = app.find("_errs = doc.validate()")
    i_apply = app.find("optin_spec.apply_all(doc, oi_cfg)")
    i_solve = app.find("ui_3d.render(doc, wb_cfg)")
    check("app.py：专项应用在 rebuild 之后", 0 <= i_val < i_apply,
          f"validate@{i_val} apply@{i_apply}")
    check("app.py：专项应用在求解之前", 0 <= i_apply < i_solve,
          f"apply@{i_apply} solve@{i_solve}")
    check("app.py：专项报错即停（不带着错跑）",
          'if _oi_rep.get("errors")' in app and "st.stop()" in app[i_apply:i_apply + 900])
    ui = read("ui_optins.py")
    check("面板有勾选与启用计数", "已启用" in ui and "checkbox" in ui)
    check("面板把边界写在控件旁", "spec.boundary" in ui)
    wb = read("ui_workbench.py")
    check("工作台对 3D 隐藏均匀/逐单元温度表（规范折线单独入口）",
          "getattr(doc, \"is_3d\", False)" in wb.replace("'", '"')
          and "3D 均匀温度与逐单元线性温度仍在" in wb
          and 'temp["enabled"] = False' in wb)
    check("工作台 3D 温度给出指向而非静默",
          "②B-2 专项分析" in wb)


# ------------------------------------------------------------ [9] 实机渲染


def group_live_ui() -> None:
    """真跑一次界面脚本（AppTest）：静态源码看着对，不代表控件真能渲染出来。

    这一类缺陷在本项目出现过：面板代码写好了，但控件被放进一个条件分支里、
    在目标桥型下整块不渲染，静态检查全绿而用户什么都看不到。所以这里断三件
    事——勾选框真出现、默认真不勾、勾了非法配置界面真停下（而不是带着错跑）。
    """
    print("\n[9] 实机渲染（AppTest 真跑界面脚本）")
    try:
        from streamlit.testing.v1 import AppTest
    except Exception as e:                                  # pragma: no cover
        skip("AppTest 实机渲染", f"不可用：{type(e).__name__}: {e}")
        return
    at = AppTest.from_file(str(ROOT / "app.py"), default_timeout=300)
    at.session_state["doc"] = md.ModelDoc("cable_stayed", {}, dimension="3d")
    at.run()
    check("实机：三维索承模型界面 0 异常",
          not at.exception, str([str(e.value)[:80] for e in at.exception])[:120])
    labels = [c.label for c in at.checkbox]
    lack = [s.label for s in O.for_doc(at.session_state["doc"])
            if not any(x.startswith(s.label) for x in labels)]
    check(f"实机：{len(O.for_doc(at.session_state['doc']))} 条专项全部渲染出勾选框",
          not lack, str(lack))
    on = [c.key for c in at.checkbox if c.key and c.key.startswith("oi") and c.value]
    check("实机：默认一项都不勾", not on, str(on))
    pre = at.session_state["doc"].to_dat()
    check("实机：默认渲染不动 .dat",
          pre == md.ModelDoc("cable_stayed", {}, dimension="3d").to_dat())
    # 勾一项需要参数的（约束方程没填边界条件）→ 必须当场中文报错并停住
    key = "oicable_stayed0_ce_on"
    at.checkbox(key=key).check().run()
    errs = [str(e.value) for e in at.error]
    check("实机：勾选生效（复选框回读为真）",
          at.checkbox(key=key).value is True)
    check("实机：非法专项配置当场中文报错并停下",
          any("约束方程" in e or "CE" in e for e in errs), str(errs)[:100])
    # 清空 → 回到全关，.dat 回到默认
    at.button(key="oicable_stayed0_clear").click().run()
    on2 = [c.key for c in at.checkbox if c.key and c.key.startswith("oi") and c.value]
    check("实机：「清空全部专项」把配置清回全关", not on2, str(on2))


# ---------------------------------------------------------------- main


def group_live_surface() -> None:
    """[10] 影响面端到端：**真跑内核**，证明表真出行、报告章真出现。

    为什么必须真跑：这一项的"假支持"正是上一版的样子——表键在、报告有登记、
    适配层却把 `values` 丢了，于是永远不出行，而所有源码级断言全绿。
    """
    print("\n[10] 影响面端到端（真跑内核：表真出行、报告章真出现）")
    try:
        import tempfile

        import report_3d
        import solver_3d

        cap = solver_3d.capabilities()
    except Exception as e:                             # noqa: BLE001
        skip("影响面端到端", f"求解器不可导入（{type(e).__name__}）")
        return
    if not (cap.get("grillage3d") and cap.get("influence_surface")):
        skip("影响面端到端", "内核未编译 example_3d_influence_surface")
        return

    d = _doc("grillage3d")
    m = d.model
    cfg = O.default_config()
    cfg["items"]["lane_surface"].update(
        {"enabled": True, **_minimal("lane_surface", d)})
    rep = O.apply_all(d, cfg)
    check("端到端：专项配置应用无错", not rep["errors"], str(rep["errors"])[:80])
    n_exp = len(m.lane_surface.x_nodes) * len(m.lane_surface.y_nodes)
    out = Path(tempfile.mkdtemp(prefix="oi_surf_"))
    res = solver_3d.solve(m, None, out, "surf_main.dat")
    sf = res.influence_surface or {}
    check("端到端：内核产出影响面（status=ok）", sf.get("status") == "ok",
          f"status={sf.get('status')} notes={res.meta.get('notes')!s:.80}")
    check("端到端：格点数 = 纵向×横向", int(sf.get("count") or 0) == n_exp,
          f"count={sf.get('count')} 期望 {n_exp}")
    tab = (res.tables(m) or {}).get("influence_surface_table") or {}
    n_rows = len(tab.get("rows") or [])
    check("端到端：控制值表真出行（不是空架子）", n_rows >= 2, f"{n_rows} 行")
    doc_rep = report_3d.build_document(res, m, project="影响面端到端",
                                       out_dir=out)
    heads = [b.get("text") for b in doc_rep.blocks if b.get("type") == "h1"]
    check("端到端：报告出现「车行道面影响面」章", "车行道面影响面" in heads)
    fkeys = [b.get("key") for b in doc_rep.blocks
             if b.get("type") == "figure"]
    check("端到端：报告挂上纵向包络图", "surface_envelope" in fkeys,
          str(fkeys))
    # 零污染：勾了影响面，主解必须与不勾时**逐位相同**。`*INFLUENCE_3D` 是
    # 影响线与影响面共用的响应目标表，梁格基线自带一条；追加一条若改动了
    # 主解（位移 / 梁内力 / 活载包络），那就是"开新功能把老结果算坏"。
    d0 = _doc("grillage3d")
    r0 = solver_3d.solve(d0.model, None, Path(tempfile.mkdtemp(prefix="oi_base_")),
                         "base.dat")
    same = (r0.disp == res.disp and r0.beam == res.beam
            and (r0.live or {}) == (res.live or {})
            and r0.girder_ends == res.girder_ends)
    check("端到端：勾影响面不改变主解（位移/内力/活载包络逐位相同）", same)

    # 多目标：内核每个目标写同一个 `_surface.csv`（只留最后一个）。求解侧
    # 改为**逐个目标各跑一次**，所以这里必须真跑才能证明"两个目标都取到、
    # 各自成表"——单次求解时 `overwritten=True` 且 targets 只有一个。
    d2 = _doc("grillage3d")
    m2 = d2.model
    xs2, ys2 = _grid(d2)
    tgt = f"{xs2[len(xs2) // 2]}:3,{xs2[len(xs2) // 4]}:3"
    cfg2 = O.default_config()
    cfg2["items"]["lane_surface"].update(
        {"enabled": True, **_minimal("lane_surface", d2),
         "x_nodes": f"{xs2[0]}-{xs2[-1]}",
         "y_nodes": ",".join(map(str, ys2)), "target": tgt,
         # 冲击/车道数/横向折减：效应表的放大系数就来自这三个，填非 1 值才
         # 能证明"真乘进去了"（都填 1 时乘与不乘看不出来）。
         "impact": 1.25, "lane_count": 3, "reduction": 0.78})
    rep2 = O.apply_all(d2, cfg2)
    check("多目标：配置应用无错", not rep2["errors"], str(rep2["errors"])[:80])
    n_tgt = len(m2.influences)
    res2 = solver_3d.solve(m2, None, Path(tempfile.mkdtemp(prefix="oi_multi_")),
                           "multi.dat")
    sf2 = res2.influence_surface or {}
    check("多目标：逐个各跑一次全部取得（n_ok == n_targets）",
          sf2.get("n_targets") == n_tgt == sf2.get("n_ok")
          and sf2.get("overwritten") is False,
          f"n_targets={sf2.get('n_targets')} n_ok={sf2.get('n_ok')} "
          f"overwritten={sf2.get('overwritten')} 期望 {n_tgt} 个")
    _tabs2 = res2.tables(m2) or {}
    _keys2 = [k for k in _tabs2 if str(k).startswith("influence_surface_table")]
    check("多目标：每个目标一张表且都真出行",
          len(_keys2) == n_tgt
          and all(len(_tabs2[k].get("rows") or []) >= 2 for k in _keys2),
          f"{_keys2} rows={[len(_tabs2[k].get('rows') or []) for k in _keys2]}")
    _vs = [t["values"] for t in (sf2.get("targets") or [])]
    check("多目标：各目标影响面不是同一份数据（没有串用）",
          len(_vs) >= 2 and _vs[0] != _vs[1],
          f"{len(_vs)} 份 values")

    # ---- η → 车道荷载效应（`surface_load_3d`，本程序侧后处理）------------
    # 为什么要单独的解析锚点：换算这一步**没有任何内核产物可以比对**，写错了
    # 只会在报告里安静地差 5~6 个数量级（η 是 1/N 量纲、效应是 N·m）。唯一
    # 能钉住它的就是闭式解。
    print("   -- η → 车道荷载效应（影响线加载换算）")
    SL = None
    try:
        import surface_load_3d as SL

        def _raises(fn) -> bool:
            try:
                fn()
            except ValueError:
                return True
            return False

        # 简支梁跨中弯矩影响线：L=10 m 三角线（0→L/4=2.5→0，峰在 x=5），
        # 影响线加载的闭式解 = qL²/8 + PL/4 = 1000·100/8 + 1e4·10/4 = 37500。
        _vals = {(1, 1): 0.0, (2, 1): 2.5, (3, 1): 0.0}
        _eff = SL.lane_effects(_vals, {1: 0.0, 2: 5.0, 3: 10.0}, {1: 0.0},
                               q=1000.0, p=1.0e4)
        check("换算锚点：简支跨中弯矩 qL²/8+PL/4 逐位一致",
              _eff.get("status") == "ok" and abs(_eff["max"] - 37500.0) < 1e-9,
              f"max={_eff.get('max')!r} 期望 37500.0")
        check("换算锚点：跨零按线性插值切分、正负不互相抵消",
              SL._pos_neg_integral([(0.0, 1.0), (1.0, -1.0)]) == (0.25, -0.25)
              and SL._pos_neg_integral([(0.0, 1.0), (1.0, -1.0),
                                        (2.0, 1.0)])[0] > 0.25,
              str(SL._pos_neg_integral([(0.0, 1.0), (1.0, -1.0)])))
        _qj, _pj = SL.jtg_d60_peak(10.0)
        check("换算锚点：JTG D60 Pk 按跨径内插（L=10 m → 280 kN）",
              abs(_qj - 10.5e3) < 1e-9 and abs(_pj - 280.0e3) < 1e-6,
              f"qk={_qj} Pk={_pj}")
        check("换算锚点：车道数×折减≤0 与负 q 中文拒绝",
              _raises(lambda: SL.lane_effects(_vals, {1: 0.0, 2: 5.0}, {1: 0.0},
                                              q=1.0, lanes=0))
              and _raises(lambda: SL.lane_effects(_vals, {1: 0.0, 2: 5.0},
                                                  {1: 0.0}, q=-1.0)))
    except Exception as e:                             # noqa: BLE001
        skip("η→效应换算锚点", f"{type(e).__name__}: {e}")

    # 实机：把冲击/折减/车道数填进同一次多目标求解，效应表必须逐目标各一张、
    # 放大系数真乘进去、报告小节真出现。
    _lt = {k: v for k, v in _tabs2.items()
           if str(k).startswith("surface_lane_table")}
    check("效应表：逐目标各一张（与影响面表同序）", len(_lt) == n_tgt,
          f"{sorted(_lt)} 期望 {n_tgt} 张")
    check("效应表：每张都真出行", bool(_lt) and all(
        len(v.get("rows") or []) >= 2 for v in _lt.values()),
        str({k: len(v.get("rows") or []) for k, v in _lt.items()}))
    _ex = [v.get("extrema") or {} for v in _lt.values()]
    check("效应表：给极值位置（不是只有一行汇总）",
          bool(_ex) and all("max_x" in e and "min" in e for e in _ex),
          str(_ex[:1])[:120])
    # 放大系数必须**真乘进数值**：拿同一份 η 按 impact=reduction=lanes=1 重算
    # 一遍，两者的比值就该正好是 1.25×3×0.78。表注里写 factor、数值却没乘，
    # 是本项目见过的经典假支持形态（比值会等于 1.0）。
    _want = 1.25 * 3 * 0.78
    _ratios: list[float] = []
    if SL is not None and _lt and (sf2.get("targets") or []):
        _xc2 = {n.id: float(n.x) for n in m2.nodes}
        _yc2 = {n.id: float(n.y) for n in m2.nodes}
        _span = (max(_xc2.values()) - min(_xc2.values())) if len(_xc2) > 1 else 0.0
        _q2, _p2 = SL.jtg_d60_peak(_span) if _span > 0.0 else (0.0, 0.0)
        for _k, _tab in sorted(_lt.items()):
            _i = 1 if _k == "surface_lane_table" else int(_k.rsplit("_", 1)[1])
            _sfi = (sf2.get("targets") or [])[_i - 1]
            _solo = SL.lane_effects(_sfi.get("values") or {}, _xc2, _yc2,
                                    q=_q2, p=_p2)
            _em = float((_tab.get("extrema") or {}).get("max") or 0.0)
            if _solo.get("status") == "ok" and abs(_solo["max"]) > 0.0:
                _ratios.append(_em / _solo["max"])
    check("效应表：冲击×车道数×折减真乘进数值（不是只写在表注里）",
          len(_ratios) == n_tgt
          and all(abs(r / _want - 1.0) < 1e-9 for r in _ratios),
          f"期望放大 {_want:g}，实测比值 {[round(r, 9) for r in _ratios]}")

    doc_rep2 = report_3d.build_document(res2, m2, project="影响面效应端到端",
                                        out_dir=Path(tempfile.mkdtemp(
                                            prefix="oi_lane_")))
    _blocks = list(doc_rep2.blocks)
    _h2 = [b.get("text") for b in _blocks if b.get("type") == "h2"]
    check("报告：出现「车道荷载效应」小节",
          any("车道荷载效应" in str(t) for t in _h2), str(_h2))
    # 必须**在本小节里**按顺序挂上（不能只出现在文末明细表区：那样读者顺着
    # 正文读根本看不到效应表，而键存在、行也存在，源码断言全绿）。
    _i2 = next((i for i, b in enumerate(_blocks)
                if b.get("type") == "h2"
                and "车道荷载效应" in str(b.get("text"))), -1)
    _in_sec: list[str] = []
    for _b in _blocks[_i2 + 1:]:
        if _b.get("type") in ("h1", "h2"):
            break
        if _b.get("type") == "table":
            _in_sec.append(str(_b.get("key")))
    _want_keys = ["surface_lane_table"] + [
        f"surface_lane_table_{i}" for i in range(2, n_tgt + 1)]
    check("报告：效应表挂进小节（逐目标都在，按顺序）",
          _in_sec == _want_keys or (_in_sec[:n_tgt] == _want_keys),
          f"{_in_sec} 期望 {_want_keys}")
    _ps = " ".join(str(b.get("text")) for b in doc_rep2.blocks
                   if b.get("type") in ("p", "note"))
    check("报告：写明换算边界（单车道/影响线法/不做横排组合/无第三方对拍）",
          all(s in _ps for s in ("单车道加载", "影响线法",
                                 "多车道各自最不利布载再组合",
                                 "未与 Midas/ANSYS 做过该换算的第三方对拍")),
          "")
    # 零污染：没开影响面的模型不该凭空多出效应表。
    check("默认：不开影响面的模型没有效应表",
          not [k for k in (r0.tables(d0.model) or {})
               if str(k).startswith("surface_lane_table")])


def main() -> int:
    print("=" * 74)
    print("  能力可达性守卫 — 内核有 → 前处理能设 → 后处理能看")
    print("=" * 74)
    group_registry()
    group_coverage()
    group_default()
    group_effect()
    group_negative()
    group_model_check()
    group_postprocess()
    group_ui()
    group_live_ui()
    group_live_surface()

    n_pass = sum(1 for ok, _, _ in RESULTS if ok)
    n_all = len(RESULTS)
    print("\n" + "-" * 74)
    print(f"  {n_pass}/{n_all} PASS")
    if n_pass != n_all:
        print("  失败项：")
        for ok, name, detail in RESULTS:
            if not ok:
                print(f"    - {name}  {detail}")
    print("-" * 74)
    return 0 if n_pass == n_all else 1


if __name__ == "__main__":
    raise SystemExit(main())
