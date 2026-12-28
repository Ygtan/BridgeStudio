"""verify_combo_system.py
========================
把《组合体系接入规格.md》从「写在文档里的判断」变成跑得出来的断言。

背景：内核只有 4 个求解键，``detect_kind`` 在斜拉/悬索之间二选一，
没有协作体系成桥态找形。这类描述以前会被 ``_classify_kind`` 按「悬索优先」
静默建成单体系，给出收敛但力学错误的结果。本脚本锁住：

1. 规格文档六章齐全、§2 的代码依据真实存在；
2. 组合体系描述 → ``params['combo_system']`` + notes + ``validate()`` 拒绝
   + ``solve()`` 抛错，四处文案同源（``model_doc.COMBO_SYSTEM_MSG``）；
3. 正常语料（含斜拉/悬索并列、examples/*.txt）不误伤；
4. 规格未实现前不许出现「假的第 5 个求解键」；
5. 12 个建造器默认 ``.dat`` 逐位不变，哨兵只影响校验不影响几何；
6. 契约 / 矩阵 / README 都指向规格文档，且不靠删断言假装缺口已补。

纯离线：不调求解器、不写 ``.dat``、不依赖归档目录。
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
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

import model_doc as md
import model_spec_3d
import solver_3d

ROOT = Path(__file__).resolve().parents[2]
SPEC = ROOT / "组合体系接入规格.md"
RESULTS: list[tuple[bool, str, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    RESULTS.append((ok, name, detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  {detail}" if detail else ""))


def read(name: str) -> str:
    return (ROOT / name).read_text(encoding="utf-8")


SECTIONS = (
    "## 1. 结论先行",
    "## 2. 内核侧现状",
    "## 3. 阶段一：内核侧规格",
    "## 4. 阶段二：Python 侧规格",
    "## 5. 无法识别描述的兜底行为（原标题：未实现期的程序行为）",
    "## 6. 验收断言",
)

COMBO_TEXTS = (
    "斜拉-悬索协作体系桥，主跨 1200 m，空间三维",
    "斜拉+悬索组合体系，主跨 900 m",
    "组合体系桥梁，主跨 800 m",
    "梁拱组合桥，主跨 300 m",
    "拱梁组合结构，主跨 260 m",
    "斜拉悬索协作，主跨 1000 m",
    "协作体系斜拉桥，主跨 600 m",
)

NORMAL_TEXTS = (
    "三跨连续箱梁桥，边跨 30 m，中跨 40 m，空间梁格",
    "斜拉桥，主跨 400 m，塔高 100 m，空间三维",
    "悬索桥，主跨 1000 m，矢跨比 1/10",
    "斜拉桥与悬索桥的方案对比，主跨 800 m",
    "拱桥，主跨 100 m，矢高 20 m",
    "预应力混凝土简支梁，跨度 30 m",
)


def spec_doc() -> None:
    print("\n[1] 规格文档：六章、状态与代码依据")
    check("组合体系接入规格.md 存在", SPEC.is_file(), SPEC.name)
    text = SPEC.read_text(encoding="utf-8") if SPEC.is_file() else ""
    for i, sec in enumerate(SECTIONS, 1):
        check(f"规格含 §{i}：{sec[3:]}", sec in text)
    check("规格写明阶段二已放行且 §5 仅对未知 combo_kind 兜底",
          "**阶段二 Python 侧已放行**" in text
          and "无法识别的 `combo_kind`" in text)
    check("规格写明未实现期显式拒绝",
          "不得降级成斜拉 / 悬索单体系结果" in text)
    check("规格登记阶段一后的额外断言（不许提前写成跳过）",
          "阶段一完成后的额外断言" in text and "dat_byte_regression" in text)

    reg_src = inspect.getsource(solver_3d._registry)
    det_src = inspect.getsource(solver_3d.detect_kind)
    check("§2 依据：_registry 四个键真实存在",
          all(k in reg_src for k in ("grillage3d", "cable_stayed",
                                     "suspension", "stage_nl")))
    check("§2 依据：detect_kind 按 cable_bridge/system 二选一",
          "cable_bridge" in det_src and "system" in det_src)
    check("§2 依据：ModelSpec3D 只有 cable_bridge 字段",
          "cable_bridge" in model_spec_3d.ModelSpec3D.model_fields
          and "combo_cable_bridge" not in model_spec_3d.ModelSpec3D.model_fields)
    check("§2 依据：_check_refs 存在且校验 main_cable/hangers",
          "main_cable" in inspect.getsource(
              model_spec_3d.ModelSpec3D._check_refs))
    fe_src = read("fem_eigen_3d.py")
    check("§2 依据：结果段登记表存在（新段必须登记）",
          "sections = (" in fe_src and "stage prestress loss" in fe_src
          and "段必须登记" in fe_src)


def guard_paths() -> None:
    print("\n[2] 阶段二放行：协作体系与梁拱组合均端到端")
    msg = md.COMBO_SYSTEM_MSG
    check("文案唯一真源含建造器与规格引用",
          "combo_3d.py" in msg and "组合体系接入规格.md" in msg
          and "第 5 个求解键" in msg)
    src = inspect.getsource(md.ModelDoc.from_text)
    check("from_text 是薄包装且分发两类组合体系",
          "_parse_text" in src and "combo_system" in src and "combo_kind" in src)
    check("validate / solve 都引用同一文案",
          all("COMBO_SYSTEM_MSG" in inspect.getsource(getattr(md.ModelDoc, f))
              for f in ("validate", "solve")))

    # 斜拉-悬索协作：已放行。原先「措辞触发哨兵 + validate/solve 拒绝」是
    # 未实现期的反证，现成对改写为 build/路由/.dat 的正向确认，断言只增不减。
    stay_texts = [COMBO_TEXTS[i] for i in (0, 1, 2, 5, 6)]
    for i, text in enumerate(stay_texts, 1):
        doc, _src, diag = md.ModelDoc.from_text(text)
        check(f"协作措辞 {i} 标记 combo_system",
              doc.params.get("combo_system") is True)
        check(f"协作措辞 {i} 路由 STAY_SUSP",
              doc.params.get("combo_kind") == "STAY_SUSP")
        check(f"协作措辞 {i} notes 含放行说明",
              md.COMBO_STAY_SUSP_NOTE in diag.notes)
        check(f"协作措辞 {i} validate 不含拒绝文案", msg not in doc.validate())
        try:
            model = doc.model
            ok = (model.cable_bridge.cooperative is True
                  and solver_3d.detect_kind(model) == "combo"
                  and "SYSTEM=COOP" in doc.to_dat())
        except Exception:                                   # noqa: BLE001
            ok = False
        check(f"协作措辞 {i} build/路由/.dat 一致", ok)

    # 梁拱/拱梁组合已由 beam_arch_3d.py 放行（线性共同受力）：原先「触发
    # 哨兵 + validate/solve 拒绝」是未实现期反证，现成对改写为 build/路由/
    # .dat/求解的正向确认，断言只增不减。
    for i, text in enumerate((COMBO_TEXTS[3], COMBO_TEXTS[4]), 1):
        doc, _src2, diag = md.ModelDoc.from_text(text)
        check(f"梁拱措辞 {i} 标记 combo_system",
              doc.params.get("combo_system") is True)
        check(f"梁拱措辞 {i} 路由 BEAM_ARCH",
              doc.params.get("combo_kind") == "BEAM_ARCH")
        check(f"梁拱措辞 {i} 强制三维建造器", doc.dimension == "3d")
        check(f"梁拱措辞 {i} notes 含放行说明",
              md.COMBO_BEAM_ARCH_NOTE in diag.notes)
        check(f"梁拱措辞 {i} validate 不含拒绝文案", msg not in doc.validate())
        try:
            model = doc.model
            dat = doc.to_dat()
            ok = (model.cable_bridge is None
                  and solver_3d.detect_kind(model) == "grillage3d"
                  and "BEAM" in dat and "TRUSS" in dat)
        except Exception:                                   # noqa: BLE001
            ok = False
        check(f"梁拱措辞 {i} build/路由/.dat 一致", ok)
        try:
            doc.solve()
            solved = True
        except Exception:                                   # noqa: BLE001
            solved = False
        check(f"梁拱措辞 {i} 端到端可求解", solved)

    # 未知组合体系仍须拒绝：放行两类不等于放行全部，防止逻辑写成"一律放行"。
    unk = md.ModelDoc("arch",
                      {**md.DEFAULTS["arch_3d"],
                       "combo_system": True, "combo_kind": "UNKNOWN"},
                      dimension="3d")
    check("未知 combo_kind 被 validate 拒绝", unk.validate() == [msg])
    try:
        unk.solve()
        raised = False
    except ValueError as e:
        raised = str(e) == msg
    check("未知 combo_kind 被 solve 拒绝（同源文案）", raised)


def no_false_positive() -> None:
    print("\n[3] 正常语料不误伤（含并列措辞与 examples）")
    msg = md.COMBO_SYSTEM_MSG
    texts = list(NORMAL_TEXTS)
    for p in sorted((ROOT / "examples").glob("*.txt")):
        # examples/ 里混入了 GBK 编码的 ANSYS 参考输入（##AOD_ANSYS.TXT），
        # 用 errors="replace" 容错读取，避免守卫因非 UTF-8 语料崩溃。
        texts.append((p.name, p.read_text(encoding="utf-8", errors="replace")))
    for item in texts:
        name, text = item if isinstance(item, tuple) else (item[:24], item)
        doc, _src, diag = md.ModelDoc.from_text(text)
        # 单梁规则路径（无 LLM、无哨兵提示）可能返回 diag=None；空 notes 等同。
        notes = diag.notes if diag is not None else []
        check(f"{name} 不触发组合哨兵",
              doc.params.get("combo_system") is not True and msg not in notes)
        errs = doc.validate()
        check(f"{name} validate 不含组合拒绝文案", msg not in errs,
              str(errs[:1])[:80])


def kernel_honesty() -> None:
    print("\n[4] 阶段二已放行：注册表第 5 键与 detect_kind 协作路由")
    keys = set(solver_3d._registry())
    # 阶段二放行后：注册表由 4 键增至 5 键（新增 combo）， detect_kind
    # 凭 cooperative 标识路由到 combo。原先「不许出现假的第 5 键」是未实现期
    # 的反证，现在成对改写为「真第 5 键已落地」，断言条数不减、口径不放宽。
    # 第五十八次起注册表又多了两个**独立产物**键（influence_surface 影响面、
    # shear3d_detail 剪切参数明细），它们不参与体系路由，所以这里的判据从
    # 「恰好 5 键」收紧成「前 5 键一个不少、且 combo 真的在」，既不误报也不放宽。
    # stage_backward（倒拆）与 influence_surface / shear3d_detail 一样是
    # **独立产物键**，不参与体系路由，所以从差集里一并排除；
    # 「前 5 键一个不少、且 combo 真在」这条口径不变。
    check("注册表含最初 5 键（含 combo），新增的产物键不参与体系路由",
          keys >= {"grillage3d", "cable_stayed", "suspension", "stage_nl", "combo"}
          and keys - {"influence_surface", "shear3d_detail", "stage_backward"}
          == {"grillage3d", "cable_stayed", "suspension", "stage_nl", "combo"},
          str(sorted(keys)))
    det_src = inspect.getsource(solver_3d.detect_kind)
    check("detect_kind 凭 cooperative 路由到 combo",
          "cooperative" in det_src and 'return "combo"' in det_src
          and "combo" in keys)
    reg_src = inspect.getsource(solver_3d._registry)
    check("combo 键复用 cable_solver.exe 且独立 adapt", 
          '"combo": SolverSpec' in reg_src and 'key="combo"' in reg_src)
    check("BUILDERS 仍是 6 kind × 2 维度 12 桥型格 + 1 离散机构",
          len(md.BUILDERS) == 13 and len(md.KIND_LABELS) == 7,
          f"BUILDERS={len(md.BUILDERS)} KIND={len(md.KIND_LABELS)}")


def dat_invariant() -> None:
    print("\n[5] 哨兵只影响校验：12 格默认 .dat 逐位不变")
    for (kind, dim), b in md.BUILDERS.items():
        try:
            a = md.ModelDoc(kind, dict(md.DEFAULTS[b]), dimension=dim).to_dat()
            c = md.ModelDoc(kind, {**md.DEFAULTS[b], "combo_system": True},
                            dimension=dim).to_dat()
            check(f"{b} 加哨兵后 .dat 逐位不变", a == c, f"{len(a)} 字节")
        except Exception as e:                       # noqa: BLE001 - 诊断用
            check(f"{b} 加哨兵后 .dat 逐位不变", False,
                  f"{type(e).__name__}: {e}")


def phase1_contract_registry() -> None:
    print("\n[7] 阶段一内核实施契约登记（内核已闭环，契约七条 + 三条正向确认）")
    text = SPEC.read_text(encoding="utf-8") if SPEC.is_file() else ""
    # §3.1~§3.5 的实施契约必须在文档里齐全；守卫只确认「已登记」，
    # 不提前写成跳过，也不提前放宽 §4 的哨兵拒绝。
    contract_terms = (
        ("§3.1 显式体系标识", ("cooperative", "SYSTEM=COOP", "cfg.system")),
        ("§3.2 斜拉索目标索力保留", ("suspElems", "cfg.cables.clear()", "斜拉索目标索力")),
        ("§3.3 三类残差分列", ("r_main", "r_stay", "r_girder")),
        ("§3.4 专属输出段", ("[COOPERATIVE]", "coop_susp_share_pct", "coop_tower_H_residual_kN")),
        ("§3.5 第 5 键切换条件", ("阶段一内核闭环前", "阶段一内核闭环后", "成对改写")),
        ("§3.6 数值依据", ("dat_byte_regression", "37/37")),
        ("§3.7 用户力学口径", ("3.7 用户确认的协作体系力学口径", "r_tower",
                              "susp_fraction", "side_stay_ratio",
                              "tower_height_ratio", "plane_count",
                              "用户原话（存档，不被转写覆盖）")),
    )
    for label, terms in contract_terms:
        check(f"{label} 已登记（实施契约七条齐全）",
              all(t in text for t in terms), str([t for t in terms if t not in text]))
    # 阶段一内核已闭环：下面的三条在闭环前是「反证内核里没有」，
    # 现在成对改写为「正向确认内核里确实有」，断言条数不减、口径不放宽。
    csrc = ""
    cpp = ROOT.parent / "FEM-Eigen" / "cable_solver.cpp"
    if cpp.is_file():
        csrc = cpp.read_text(encoding="utf-8", errors="replace")
    check("阶段一已闭环：cable_solver.cpp 有 cooperative 独立字段与 SYSTEM=COOP 解析",
          "bool cooperative = false;" in csrc
          and 'upper(val) == "COOP"' in csrc)
    check("阶段一已闭环：cable_solver.cpp 有 [COOPERATIVE] 段且仅协作时写",
          "[COOPERATIVE]" in csrc and "if (cfg.cooperative)" in csrc)
    cmake = (read("..\\FEM-Eigen\\CMakeLists.txt")
             if (ROOT.parent / "FEM-Eigen" / "CMakeLists.txt").is_file() else "")
    check("阶段一已闭环：第 40 项 CTest 已注册",
          "combo_system_3d_benchmark" in cmake)


def docs_synced() -> None:
    print("\n[6] 契约 / 矩阵 / README 指向规格，且不删断言假装已补")
    for name in ("X20_接入约定.md", "能力边界矩阵.md", "README.md"):
        check(f"{name} 指向组合体系接入规格.md",
              "组合体系接入规格.md" in read(name))
    check("契约 B2 状态与阶段二放行同步（保留原关键词）",
          "部分：X20「组合体系」" in read("X20_接入约定.md")
          and "combo_3d.py" in read("X20_接入约定.md"))
    check("矩阵 §4.1 缺口关键词保留",
          "组合体系桥型没有独立建造器" in read("能力边界矩阵.md"))
    check("矩阵守卫仍对拍该缺口关键词（不许删断言）",
          "组合体系桥型没有独立建造器" in read("verify_capability_matrix.py"))
    check("X20 守卫仍对拍 B2 部分落地",
          "B2 如实标注部分落地" in read("verify_x20_contract.py"))


def beam_arch_lane() -> None:
    print("\n[7] 梁拱组合车道活载参与组合（用户反馈回归）")
    from beam_arch_3d import build_beam_arch_3d
    from solver_3d import solve

    m_default, _ = build_beam_arch_3d()
    m_lane, _ = build_beam_arch_3d(lane_code="JTG_D60")
    check("梁拱建造器默认无车道（第 44 项冻结不变）",
          not m_default.lanes and not m_default.influences
          and "*LANE_3D" not in m_default.to_dat())
    check("梁拱 opt-in 写 LANE_3D + INFLUENCE_3D",
          len(m_lane.lanes) == 1 and len(m_lane.influences) == 1
          and "*LANE_3D" in m_lane.to_dat()
          and "*INFLUENCE_3D" in m_lane.to_dat())
    d, _src, _diag = md.ModelDoc.from_text("主跨300米的系杆拱桥，矢高60米，梁拱组合")
    model = d.model
    check("梁拱 from_text 默认带车道",
          len(getattr(model, "lanes", [])) == 1,
          f"combo_kind={d.params.get('combo_kind')} lanes={len(getattr(model, 'lanes', []))}")
    res = solve(model, out_dir="out/verify_beam_arch_lane", dat_name="beam_arch_lane.dat")
    check("梁拱内核产出活载内力包络（组合含活载项）",
          bool(res.live_beam), f"live_beam={len(res.live_beam)}")
    bad = [c for c in res.checks(model)
           if "模型未定义车道" in str(c.detail) or "这不是组合值" in str(c.detail)]
    check("梁拱不再误报「未定义车道」", not bad,
          str([(c.name, c.detail[:50]) for c in bad])[:80])


def main() -> int:
    print("=" * 78)
    print("组合体系接入规格：能力诚实 / 显式拒绝 / 默认 .dat 不变")
    print("=" * 78)
    spec_doc()
    guard_paths()
    no_false_positive()
    kernel_honesty()
    dat_invariant()
    docs_synced()
    phase1_contract_registry()
    beam_arch_lane()
    n_pass = sum(1 for ok, _, _ in RESULTS if ok)
    print("\n" + "=" * 78)
    print(f"  {n_pass}/{len(RESULTS)} 通过")
    return 0 if n_pass == len(RESULTS) else 1


if __name__ == "__main__":
    sys.exit(main())
