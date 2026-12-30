"""verify_x20_contract.py
========================
把 ``X20_接入约定.md`` 从「写在文档里的规矩」变成「跑得出来的断言」。

X20 是已归档的资产库。以前用法散在几处：4 个建造器各写一遍编号规范、
两处各解释一遍「借 / 不借」、还有一个回归脚本直接读归档目录的 .dat。
本脚本锁住统一约定：

1. 契约文档九章齐全、三条铁律、术语澄清（两个 canonical 不同物）、
   §4 字段/单位/坐标口径、§7 资产登记表逐项可解析；
2. 铁律 2 唯一转换点：只有 ``export_formats.py`` 定义 ``to_canonical``，
   ``mct_io.py`` 只消费不自建，导出器签名保持 ``(model, path)``；
3. 铁律 3 只出不进：仓库根目录不得出现归档路径常量 / X20 模块导入，
   ``verify_fem_eigen_link.py`` 默认用例改用 FEM-Eigen 自带样例；
4. 各接触点注释统一指向契约，5 个建造器的编号表是 §5 的落地实例；
5. §4 映射表与代码常量对拍、信息有损必须走 warnings、§6 缺陷修正有回归；
   并对 ``to_canonical`` 做 §4 语义行为级断言（IW / 弹性支承 / 线膨胀系数）。

不依赖归档目录、不调用求解器、不写 ``.dat``，纯离线 + 内存冒烟。
"""

from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
if str(_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_ROOT))
del _sys, _Path, _ROOT
from console_utf8 import setup_console

setup_console()

import inspect
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

import export_formats
from cable_stayed_3d import build_cable_stayed_3d

ROOT = Path(__file__).resolve().parents[2]
CONTRACT = ROOT / "X20_接入约定.md"
RESULTS: list[tuple[bool, str, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    RESULTS.append((ok, name, detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  {detail}" if detail else ""))


#: B3b 迁入 bridgestudio/interop/ 的互操作模块（read() 重映射用）
_INTEROP_STEMS = frozenset({
    "mct_io", "apdl_io", "export_formats", "fem_midas_transfer",
    "midas_api_client", "midas_batch_compare", "midas_batch_compare_3d",
    "midas_cable_solver_adapter", "midas_cable_tuning",
    "midas_cable_tuning_closure", "midas_composite_stage",
    "midas_dynamic_transfer", "midas_link_transfer", "midas_links",
    "midas_moving_load_transfer", "midas_native_combination",
    "midas_nonlinear_stage", "midas_tendon_profile", "midas_tenscomp",
    "midas_triangulate",
    # 2026-12-28 mct_io 拆分出的子模块（同走 shim 重映射）
    "mct_io_common", "mct_io_export", "mct_io_import",
})


#: 2026-12-28 B3c 迁入 bridgestudio/spec/ 的规格层模块（同走 shim 重映射）
_SPEC_STEMS = frozenset({
    "model_spec_3d", "surface_load_3d", "grillage_3d",
    "optin_spec", "dual_plane_3d", "bridge_spec",
})


def read(name: str) -> str:
    # B3a/B3b：verify 脚本与互操作层已迁移，按新布局重映射（2026-12-28）
    if name.startswith("verify_") and (ROOT / "scripts" / "verify" / name).is_file():
        return (ROOT / "scripts" / "verify" / name).read_text(encoding="utf-8")
    impl = ROOT / "bridgestudio" / "interop" / name
    if impl.is_file() and name.split(".")[0] in _INTEROP_STEMS:
        return impl.read_text(encoding="utf-8")
    spec = ROOT / "bridgestudio" / "spec" / name
    if spec.is_file() and name.split(".")[0] in _SPEC_STEMS:
        return spec.read_text(encoding="utf-8")
    return (ROOT / name).read_text(encoding="utf-8")


#: 契约 §7 资产登记表：id → 档位。新增资产必须先改契约再改这里。
ASSET_REGISTRY: dict[str, str] = {
    "A0": "A", "A1": "A", "A2": "A", "A3": "A",
    "B1": "B", "B2": "B", "B3": "B", "B4": "B", "B5": "B", "B6": "B",
    "C1": "C", "C2": "C", "C3": "C",
}

SECTIONS = (
    "## 1. 定位与三条铁律",
    "## 2. 术语：两个 canonical 不是一回事",
    "## 3. 三档处理分级",
    "## 4. 统一数据、单位与坐标约定",
    "## 5. 统一分块编号规范",
    "## 6. 已知缺陷修正清单",
    "## 7. 资产登记表",
    "## 8. 新增 / 修改流程",
    "## 9. 禁止项",
)

#: 只拦截**可执行**的旁路；注释里说明「不依赖归档目录」是允许的（契约 §9）。
BANNED_SNIPPETS = (
    "X20_OUTPUTS =",
    r'r"D:\AI-work\前处理\explore-x20',
    "import bridge_fe_modeler",
    "from bridge_fe_modeler",
)

BUILDERS = ("grillage_3d.py", "arch_3d.py", "cable_stayed_3d.py",
            "suspension_3d.py", "truss_3d.py")

CANONICAL_KEYS = (
    "bridge", "materials", "element_types", "real_constants",
    "nodes", "elements", "boundary_conditions", "loads",
)

FIX_ASSERTIONS = (
    "ANSYS 节点力用 FZ（不是 MZ）",
    "ANSYS 无伪求解段",
    "Abaqus 节点力 dof 用 3（不是 6）",
    "Abaqus 截面带方向向量",
    "主梁 IYY = IY",
)


def contract_doc() -> None:
    print("\n[1] 契约文档：九章、铁律、术语与口径")
    check("X20_接入约定.md 存在", CONTRACT.is_file(), str(CONTRACT.name))
    text = CONTRACT.read_text(encoding="utf-8") if CONTRACT.is_file() else ""
    for i, sec in enumerate(SECTIONS, 1):
        check(f"契约含 §{i}：{sec[3:]}", sec in text)
    for law in ("唯一真源", "唯一转换点", "只出不进"):
        check(f"铁律文本：{law}", law in text)
    check("§2 澄清两个 canonical 不同物",
          "canonical dict 是「出去的格式」，不是「进来的模型」" in text
          and "同名不同物" in text)
    check("§3 三档处理分级齐全",
          all(c in text for c in ("A 直接复用", "B 重写适配", "C 刻意不借")))
    for why in ("拓扑被冻死", "结果不可复现", "无法离线"):
        check(f"C 档写明不借理由：{why}", why in text)
    check("§4 惯矩按绕轴同名映射",
          all(s in text for s in ("IY→IYY", "IZ→IZZ", "J→IXX")))
    check("§4 泊松比由 G 反算", "ν = E/(2G) − 1" in text)
    check("§4 自由度口径（FZ / UR3）", "FZ" in text and "UR3" in text)
    check("§4 信息有损必须 warnings",
          "静默丢信息比导出失败更难查" in text and "warnings" in text)
    check("§5 登记紧凑分块编号规范",
          all(s in text for s in ("BlockNumbering.allocate()", "第一组",
                                  "≥ 50", "< 50", "DEFAULT_DAT_SHA")))
    check("§5 写明宽参数仍要 live 闭式解守卫",
          "wide_numbering()" in text and "−P·loss/n_lines" in text)
    check("§9 禁止项不少于 6 条",
          len([ln for ln in text.split("## 9. 禁止项")[1].splitlines()
               if ln.startswith("- ")]) >= 6)
    check("§8 写明基线纪律", "dat_byte_regression" in text)


def asset_table() -> None:
    print("\n[2] 资产登记表：逐项可解析、档位与状态齐全")
    text = CONTRACT.read_text(encoding="utf-8") if CONTRACT.is_file() else ""
    rows: dict[str, list[str]] = {}
    for line in text.splitlines():
        s = line.strip()
        if not s.startswith("|"):
            continue
        cells = [c.strip() for c in s.strip("|").split("|")]
        if len(cells) >= 7 and re.fullmatch(r"`[ABC]\d`", cells[0]):
            rows[cells[0][1:-1]] = cells
    missing = sorted(set(ASSET_REGISTRY) - set(rows))
    check(f"§7 登记表覆盖 ASSET_REGISTRY 全部 {len(ASSET_REGISTRY)} 项",
          not missing and len(rows) == len(ASSET_REGISTRY),
          f"缺 {missing}" if missing else f"{len(rows)} 项")
    bad_grade = [k for k, g in ASSET_REGISTRY.items()
                 if k in rows and rows[k][3] != g]
    check("每项档位与契约一致（A/B/C）", not bad_grade, str(bad_grade))
    incomplete = [k for k, c in rows.items()
                  if not all(c[i] for i in (1, 2, 4, 5, 6))]
    check("每项都有资产 / 来源 / 落点 / 回归 / 状态", not incomplete,
          str(incomplete))
    check("B2 如实标注部分落地（斜拉-悬索已放行，梁拱仍待搬）",
          "B2" in rows and "部分" in rows.get("B2", [""] * 7)[6]
          and "combo_3d.py" in rows.get("B2", [""] * 7)[6])
    for cid in ("C1", "C2", "C3"):
        check(f"{cid} 标注为明确不借",
              cid in rows and "明确不借" in rows.get(cid, [""] * 7)[6])
    check("契约声明本表与守卫对拍",
          "verify_x20_contract.py::ASSET_REGISTRY" in text)


def unique_conversion() -> None:
    print("\n[3] 铁律 2：唯一转换点、签名不变、只消费不自建")
    files = sorted(p for p in ROOT.glob("*.py")
                   if p.name != "verify_x20_contract.py")
    interop_dir = ROOT / "bridgestudio" / "interop"
    if interop_dir.is_dir():  # B3b：实现已迁 interop，根目录 shim 不含 def
        files += sorted(p for p in interop_dir.glob("*.py")
                        if p.name != "__init__.py")
    definers = [p.name for p in files
                if re.search(r"^def to_canonical\(", p.read_text(encoding="utf-8"),
                             re.M)]
    check("只有 export_formats.py 定义 to_canonical",
          definers == ["export_formats.py"], str(definers))
    mct = read("mct_io_export.py")  # 2026-12-28 拆分后 write_mct_from_canonical 在此
    check("mct_io 局部 import to_canonical（不自建）",
          "from export_formats import to_canonical" in mct
          and "def to_canonical(" not in mct)
    check("mct_io 注释指向契约铁律 2", "X20_接入约定.md 铁律 2" in mct)
    for fn in ("write_ansys_file", "write_abaqus_file", "write_midas_file"):
        sig = inspect.signature(getattr(export_formats, fn))
        check(f"{fn} 签名保持 (model, path)",
              tuple(sig.parameters) == ("model", "path"),
              str(tuple(sig.parameters)))
    ef = read("export_formats.py")
    check("export_formats 自认唯一转换点",
          "X20_接入约定.md" in ef and "唯一转换点" in ef)
    check("to_canonical 返回 (canonical, warnings)",
          "def to_canonical(model: ModelSpec3D) -> tuple[dict[str, Any], list[str]]:" in ef)
    check("§4 字段对照表集中在 export_formats.py",
          "_REAL_FIELDS_BEAM" in ef and "_KIND_MAP" in ef)


def no_bypass() -> None:
    print("\n[4] 铁律 3：仓库内不得有归档旁路")
    files = sorted(p for p in ROOT.glob("*.py")
                   if p.name != "verify_x20_contract.py")
    blobs = {p.name: p.read_text(encoding="utf-8") for p in files}
    for snippet in BANNED_SNIPPETS:
        hits = [name for name, s in blobs.items() if snippet in s]
        check(f"无可执行旁路：{snippet[:34]}", not hits, str(hits))
    link = read("verify_fem_eigen_link.py")
    check("链路回归默认用例改用内核自带 .dat",
          'FEM_EIGEN_DIR / "arch_bridge_100m.dat"' in link
          and "X20_OUTPUTS" not in link)
    check("链路回归说明 C3 收口", "§3.3" in link and "C3" in link)
    check("链路回归仍允许显式传 .dat 路径",
          "args[0]" in link or "sys.argv" in link)
    bs = read("bridge_spec.py")
    check("bridge_spec 澄清 canonical 术语冲突",
          "同名不同物" in bs and "§2" in bs)


def contact_points() -> None:
    print("\n[5] 接触点注释统一指向契约")
    for name in BUILDERS:
        s = read(name)
        head = s.split('"""')[1] if '"""' in s else ""
        check(f"{name} 编号表指向 §5",
              "X20_接入约定.md" in head and "§5" in head)
    units = [name for name in BUILDERS if "m / N / Pa" in read(name)]
    check("5 个建造器单位统一 m / N / Pa",
          len(units) == len(BUILDERS), str(units))
    ll = read("bridge_llm.py")
    check("bridge_llm 标注 B4 借 / C2 不借",
          "B4" in ll and "C2" in ll and "X20_接入约定.md" in ll)
    check("model_doc 标注 C2", "C2" in read("model_doc.py")
          and "§3.2" in read("model_doc.py"))
    check("model_spec_3d 标注 A0 策略借用",
          "§7 A0" in read("model_spec_3d.py"))
    check("export_formats 标注资产档位 A0~A3",
          "A0/A1/A2/A3" in read("export_formats.py"))


def field_mapping() -> None:
    print("\n[6] §4 映射口径与代码常量对拍")
    f = export_formats._REAL_FIELDS_BEAM
    for x20, ours in (("AREA", "A"), ("IYY", "IY"), ("IZZ", "IZ"), ("IXX", "J")):
        check(f"{x20} → {ours}（按绕轴，不按竖向/横向）",
              f.get(x20) == ours, str(f.get(x20)))
    check("BEAM7 → BEAM3D 且注明格式限制",
          export_formats._KIND_MAP.get("BEAM7") == "BEAM3D")
    for name, key, want in (("ANSYS", "BEAM3D", "BEAM4"),
                            ("ABAQUS", "BEAM3D", "B31"),
                            ("MIDAS", "CABLE3D", "TENSTR")):
        table = getattr(export_formats, f"{name}_ELEMENT_TYPES")
        check(f"{name} 单元类型表 {key}={want}", table.get(key) == want)
    nu, from_g = export_formats._poisson(3.45e10, 3.45e10 / 2.4)
    check("ν = E/(2G) − 1 = 0.2（不随手填）",
          from_g and abs(nu - 0.2) < 1e-12, f"ν={nu:.6g}")
    ef = read("export_formats.py")
    check("G 缺失兜底必须带告警",
          "泊松比按 0.3 导出" in ef and "剪切刚度将与原模型不一致" in ef)


def behavioral_semantics() -> None:
    """§4 语义口径的行为级断言：用最小模型实跑 to_canonical，而非只搜源码字面量。"""
    print("\n[7] §4 导出语义：to_canonical 内存实跑（IW / 弹性支承 / 线膨胀系数）")
    from model_spec_3d import (Boundary3D, Element3D, ElemTypeDef3D,
                               Material3D, ModelSpec3D, Node3D, RealConst3D)

    def probe(alpha1: float, alpha2: float, *, iw: float = 0.0,
              boundaries: tuple[Boundary3D, ...] = ()) -> ModelSpec3D:
        return ModelSpec3D(
            title="x20 semantic probe",
            nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
                   Node3D(id=2, x=5.0, y=0.0, z=0.0)],
            materials=[Material3D(id=1, E=3.45e10, dens=2500.0)],
            reals=[RealConst3D(id=1, A=0.2, IY=1e-3, IZ=2e-3, J=1e-4,
                               G=1.44e10, IW=iw, ALPHA=alpha1),
                   RealConst3D(id=2, A=0.2, IY=1e-3, IZ=2e-3, J=1e-4,
                               G=1.44e10, ALPHA=alpha2)],
            etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1),
                    ElemTypeDef3D(id=2, kind="BEAM", mat=1, real=2)],
            elements=[Element3D(id=1, etype=1, n1=1, n2=2),
                      Element3D(id=2, etype=2, n1=2, n2=1)],
            boundaries=list(boundaries),
        )

    b_fixed = Boundary3D(node=1, dofs=(1, 6))
    b_ok = Boundary3D(node=2, dofs=(3, 3), k=1e6, value=0.0)
    b_offset = Boundary3D(node=2, dofs=(2, 2), k=2e6, value=0.01)
    b_negative = Boundary3D(node=1, dofs=(1, 1), k=-1.0)
    canonical, warns = export_formats.to_canonical(
        probe(1e-5, 2e-5, iw=1e-5,
              boundaries=(b_fixed, b_ok, b_offset, b_negative)))
    has = lambda needle: [w for w in warns if needle in w]

    iw_warns = has("翘曲常数 IW")
    check("IW 有损：IW≠0 触发 warning 且 canonical 实常数不含 IW 字段",
          len(iw_warns) == 1 and "IW=" in iw_warns[0]
          and all("IW" not in rc for rc in canonical["real_constants"]),
          str(iw_warns))

    springs = canonical.get("spring_boundaries") or []
    check("弹性支承合法项进 spring_boundaries，不混入 boundary_conditions",
          len(springs) == 1 and springs[0]["node_id"] == 2
          and springs[0]["dofs"] == [3] and springs[0]["stiffness"] == 1e6
          and not any(b["node_id"] == 2
                      for b in canonical["boundary_conditions"]),
          str(springs))
    off_warns = has("非零基准位移")
    check("弹性支承带非零基准位移跳过且进 warnings（不静默丢）",
          len(off_warns) == 1 and "弹性支承" in off_warns[0]
          and "2e+06" in off_warns[0]
          and not any(s["node_id"] == 2 and 2 in s["dofs"] for s in springs),
          str(off_warns))
    neg_warns = has("负刚度")
    check("弹性支承负刚度（非法）跳过且进 warnings（不静默丢）",
          len(neg_warns) == 1 and "未导出" in neg_warns[0]
          and not any(s["node_id"] == 1 for s in springs),
          str(neg_warns))

    alpha = canonical["materials"][0]["thermal_expansion"]
    conflict_warns = has("多个热膨胀系数")
    check("α 多值冲突取首个并进 warnings（不静默取首值）",
          abs(alpha - 1e-5) < 1e-12 and len(conflict_warns) == 1
          and "1e-05" in conflict_warns[0] and "2e-05" in conflict_warns[0],
          f"alpha={alpha}, warns={conflict_warns}")

    same, same_warns = export_formats.to_canonical(probe(1.5e-5, 1.5e-5))
    check("α 一致时照搬且不报冲突",
          abs(same["materials"][0]["thermal_expansion"] - 1.5e-5) < 1e-12
          and not any("热膨胀系数" in w for w in same_warns))

    legacy, legacy_warns = export_formats.to_canonical(probe(0.0, 0.0))
    alpha_row = next((ln for ln in CONTRACT.read_text(encoding="utf-8").splitlines()
                      if ln.startswith("| 线膨胀系数")), "")
    check("无 α 旧模型填 0.0，契约 §4 标为「已知限制」（不装作有、不伪造 warning）",
          legacy["materials"][0]["thermal_expansion"] == 0.0
          and not any("热膨胀系数" in w for w in legacy_warns)
          and "已知限制" in alpha_row and "0.0" in alpha_row,
          alpha_row[:64])


def smoke_and_fixes() -> None:
    print("\n[8] 内存冒烟与 §6 缺陷修正可核对")
    model, _ = build_cable_stayed_3d()
    canonical, warns = export_formats.to_canonical(model)
    check("to_canonical 返回 (dict, list)",
          isinstance(canonical, dict) and isinstance(warns, list))
    lack = [k for k in CANONICAL_KEYS if k not in canonical]
    check("canonical 八个顶层键齐全", not lack, str(lack))
    check("warnings 由返回值交给调用方（不是打印后吞掉）",
          isinstance(warns, list)
          and "return canonical, warnings" in read("export_formats.py"))
    vf = read("verify_export_formats.py")
    miss = [a for a in FIX_ASSERTIONS if a not in vf]
    check("§6 五处缺陷修正均有回归断言", not miss, str(miss))
    check("契约 §6 列出 X20 原版缺陷",
          "X20 原版" in CONTRACT.read_text(encoding="utf-8"))


def plane_chain() -> None:
    print("\n[9] 2D 平行链：§3.4 正交约定、B5 登记、物理隔离")
    text = CONTRACT.read_text(encoding="utf-8") if CONTRACT.is_file() else ""
    new_mod = ROOT / "export_2d_formats.py"
    src = read("export_2d_formats.py") if new_mod.is_file() else ""

    check("契约新增 §3.4 2D 平行链的正交约定",
          "### 3.4 2D 平行链的正交约定（B 档，2026-11-12 第十五次）" in text)
    check("§3.4 字面量：plane_frame_2d/v1 / dimension=2D / B5",
          all(k in text for k in ("plane_frame_2d/v1", "dimension=2D", "`B5`")))
    check("§3.4 字面量：dimension_not_plane / 格式占位 / 不适用 / 补 0",
          all(k in text for k in ("dimension_not_plane", "格式占位", "不适用", "补 0")))
    check("§3.4 字面量：不违反铁律 3 / 组合体系 / 不回流 / 正交",
          all(k in text for k in ("不违反铁律 3", "组合体系", "不回流", "正交")))

    b5_row = [ln for ln in text.splitlines()
              if ln.strip().startswith("|") and "`B5`" in ln]
    b5_cells: list[str] = []
    if b5_row:
        b5_cells = [c.strip() for c in b5_row[0].strip().strip("|").split("|")]
    check("§7 登记表含 B5 行且档位为 B",
          len(b5_row) == 1 and len(b5_cells) >= 7 and b5_cells[3] == "B",
          b5_cells[3] if len(b5_cells) >= 7 else "行缺失")

    b6_row = [ln for ln in text.splitlines()
              if ln.strip().startswith("|") and "`B6`" in ln]
    check("§7 登记表含 B6 行且 ASSET_REGISTRY 档位为 B",
          len(b6_row) == 1 and ASSET_REGISTRY.get("B6") == "B"
          and "compact_dat_2d.py" in b6_row[0])

    sec9 = text.split("## 9. 禁止项")[1] if "## 9. 禁止项" in text else ""
    n_forbid = len([ln for ln in sec9.splitlines() if ln.startswith("- ")])
    check("§9 新增 2D 禁止项且禁止项不少于 7 条",
          "把 2D 平面刚架中间表示（`plane_frame_2d/v1`）称作 canonical dict" in text
          and "3D 写出器链路" in text and n_forbid >= 7, f"{n_forbid} 条")

    n_h2 = len(re.findall(r"(?m)^## \d+\.", text))
    check("九章结构不变（§1–§9 齐全、无新增顶层章节）",
          all(sec in text for sec in SECTIONS) and n_h2 == 9, f"h2={n_h2}")

    check("export_2d_formats.py 存在", new_mod.is_file())
    symbols = ("PLANE_SCHEMA", 'DIMENSION = "2D"', "to_plane", "read_mct_2d",
               "write_ansys_2d", "write_abaqus_2d", "write_midas_2d",
               "export_2d_all", "PlaneMctImport")
    miss = [s for s in symbols if s not in src]
    check("2D 模块接口符号齐全（PLANE_SCHEMA / DIMENSION / to_plane / 三写出器 / ...）",
          not miss, str(miss))

    ef = read("export_formats.py")
    check("3D 链路未被动过：to_canonical 签名一字未改",
          "def to_canonical(model: ModelSpec3D) -> tuple[dict[str, Any], list[str]]:" in ef)

    banned = ("from export_formats import", "import export_formats", "def to_canonical(")
    hits = [b for b in banned if b in src]
    check("2D 模块无 import export_formats / 无 def to_canonical(",
          not hits, str(hits))

    # 精确判定「canonical 不作中间格式名」：用 tokenize 去掉字符串 / 注释 /
    # f-string 内容，只留代码 token；说明文字里的「不是 X20 canonical dict」不误伤。
    import io
    import tokenize
    skip = {tokenize.STRING, tokenize.COMMENT}
    for extra in ("FSTRING_START", "FSTRING_MIDDLE", "FSTRING_END"):
        if hasattr(tokenize, extra):
            skip.add(getattr(tokenize, extra))
    code_tokens: list[str] = []
    for tok in tokenize.generate_tokens(io.StringIO(src).readline):
        if tok.type not in skip:
            code_tokens.append(tok.string)
    code = " ".join(code_tokens)
    bad_ids = [w for w in ("canonical", "export_formats", "to_canonical") if w in code]
    check("2D 模块未把 canonical / export_formats / to_canonical 用作代码标识符",
          not bad_ids, str(bad_ids))

    doc0 = src.split('"""')[1] if '"""' in src else ""
    check("2D 模块 docstring 明确「不是 X20 canonical dict」",
          "不是 X20 canonical dict" in doc0)


def main() -> int:
    print("=" * 78)
    print("X20 资产接入约定：文档 / 唯一转换点 / 无旁路 / 口径对拍")
    print("=" * 78)
    contract_doc()
    asset_table()
    unique_conversion()
    no_bypass()
    contact_points()
    field_mapping()
    behavioral_semantics()
    smoke_and_fixes()
    plane_chain()
    n_pass = sum(1 for ok, _, _ in RESULTS if ok)
    print("\n" + "=" * 78)
    print(f"  {n_pass}/{len(RESULTS)} 通过")
    return 0 if n_pass == len(RESULTS) else 1


if __name__ == "__main__":
    sys.exit(main())
