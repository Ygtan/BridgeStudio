"""verify_prestress_loss_profile_3d.py —— 2A：3D σl2(x) 沿程分布独立守卫。

锁住：
- FEM-Eigen 3D `stage prestress loss` 行确在 opt-in 下追加四中间量；
- BridgeStudio 只解析同批中间量，束长 L 从模型按 (阶段, 束) 取，
  绝不由 LF / BRANCH 反算；
- 附录 G 两支沿用 2D 唯一展开层，三项互核（峰值=SL2、σl2(0)=峰值、
  积分=Δσd·LF²）；
- 真跑样本（example_3d_grillage.exe / anti_3d 同参表）数值与 2D
  反摩擦 benchmark 同值；
- 负例一律显式中文状态、不摆空表；
- 报告 opt-in 章、默认零污染、四出口同源；两仓文档口径对拍。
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
import tempfile
from pathlib import Path
from types import SimpleNamespace

HERE = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(HERE))
_VERIFY_DIR = Path(__file__).resolve().parent
if str(_VERIFY_DIR) not in sys.path:
    sys.path.insert(0, str(_VERIFY_DIR))

import prestress_loss_profile_2d as P2
import prestress_loss_profile_3d as P3
import report_3d
import solver_3d
import workbench_config as wc
from fem_eigen_3d import fem_eigen_3d_available
from fem_eigen_export import FEM_EIGEN_DIR
from grillage_3d import build_box_grillage_3d
from result_3d import SolveResult
from _source_locator import read_studio_source  # noqa: E402

FE = FEM_EIGEN_DIR or Path("D:/AI-work/FEM-Eigen")
ANTI = FE / "tests" / "benchmark" / "prestress_loss_anti_2d" / "cases"
L2_KEYS = P2.L2_FIELDS
PASS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    PASS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}"
          + (f"  [{detail}]" if detail else ""))


def read(p: Path) -> str:
    try:
        return read_studio_source(p)
    except OSError:
        return ""


def kv_of(line: str) -> dict[str, str]:
    return dict(tok.split("=", 1) for tok in line.split() if "=" in tok)


def close(a: float, b: float, *, rel: float = 1e-10,
          abs_: float = 1e-8) -> bool:
    return abs(a - b) <= max(abs_, rel * max(abs(a), abs(b)))


# 真跑证据：D:/AI-work/FEM-Eigen/build/example_3d_grillage.exe 对
# tests/benchmark/prestress_loss_anti_2d/cases/anti_3d.dat 的完整求解输出。
# ACTIVE 改成逐号列出（完整求解器不吃 1-4 简写），损失表逐字未动。
ROW_3D = (
    "STAGE1 P1 SIGMA_CON=1395000000 SL1=87790888.5885 "
    "SL2=87965271.1028 SL3=40000000 SL4=45217391.3043 "
    "SL5=24028487.5486 SL6=108364004.044 SPE=1174026449 "
    "RATIO=0.841596020792 LF=5.00993169776 DSL2D=8779088.85885 "
    "DSL2PEAK=87965271.1028 BRANCH=1")
KV_3D = kv_of(ROW_3D)
RES_3D = SimpleNamespace(stage_prestress_loss={(1, 1): dict(KV_3D)})
MODEL_3D = SimpleNamespace(
    stages=[SimpleNamespace(id=1, prestress=[SimpleNamespace(loss_ref=1)])],
    prestress_losses={1: SimpleNamespace(l=10.0)})
LEN_3D = {(1, 1): 10.0}


# ---------------------------------------------------------------- 源码契约

print("\n[1] 源码契约")
src = read(HERE / "prestress_loss_profile_3d.py")
cpp = read(FE / "examples" / "example_3d_grillage.cpp")
check("3D 模块不 import 内核公式",
      not any(s in src for s in ("computePrestressLosses(", "from prestress_loss import")))
check("3D 模块复用 2D 唯一展开层",
      "_p2._expand_rows" in src and "_model_lengths" in src)
check("3D 源码契约：中间量只在 BRANCH>=1 追加",
      all(k in cpp for k in ('" LF="', '" DSL2D="',
                             '" DSL2PEAK="', '" BRANCH="',
                             "if (d.l2Branch >= 1)")))
check("3D 源码契约：旧字段在前、中间量在后",
      cpp.find('" RATIO="') < cpp.find('" LF="')
      and cpp.find('" LF="') < cpp.find('" BRANCH="'))
check("3D 段仍不写束长 L",
      '" L="' not in cpp.split("stage prestress loss")[-1][:1800])
check("束长按 (阶段, 束) 取，不反算",
      "out[(sid, idx)] = L" in src and "LF / BRANCH" in src)

# ---------------------------------------------------------------- 真样本

print("\n[2] 真跑 3D 样本 + 2D 同参对拍")
txt_le = read(ANTI / "anti_le.loss.txt")
row_le = next((s for s in txt_le.splitlines() if s.startswith("P1 ")), "")
kv_le = kv_of(row_le)
check("FEM 2D 反摩擦真样本可读", bool(row_le))
check("3D 真跑行四中间量齐备", all(k in KV_3D for k in L2_KEYS))
for key in L2_KEYS:
    check(f"2A 3D/2D 同参同值：{key}",
          key in kv_le and close(float(KV_3D[key]), float(kv_le[key])),
          f"{KV_3D.get(key)} / {kv_le.get(key)}")

d_ok = P3.parse_stage_profile(RES_3D, MODEL_3D)
check("真跑行解析 profile_ok", d_ok["status"] == "profile_ok",
      str(d_ok.get("status")))
if d_ok["status"] == "profile_ok":
    p = d_ok["profiles"][0]
    check("组织键含阶段号", p["stage"] == 1 and p["id"] == 1)
    check("分支=1 / lf≈5.0099",
          p["branch"] == 1 and abs(p["lf"] - 5.00993169776) < 1e-6)
    check("峰值=87.965 MPa", abs(p["peak"] - 87965271.1028) < 1e-3)
    check("束长 L=10 取自模型，不反算", p["length"] == 10.0)
    check("σl2(0)=峰值", abs(p["samples"][0][1] - p["peak"]) < 1e-3)
    check("x=L 处归零（支1）", abs(p["samples"][-1][1]) < 1e-9)
check("来源写明 3D stage prestress loss",
      "stage prestress loss" in str(d_ok.get("source", "")))

# ---------------------------------------------------------------- 表与负例

print("\n[3] 表结构与负例")
tab = P3.profile_table_3d(d_ok)
check("3D 表四键齐全", bool(tab)
      and all(k in tab for k in ("title", "headers", "rows", "note")))
check("3D 表比 2D 多阶段列",
      bool(tab) and tab["headers"][0] == "阶段"
      and len(tab["headers"]) == len(P2.profile_table(d_ok)["headers"]) + 1)
check("默认 21 采样点", bool(tab) and len(tab["rows"]) == 21)

NEG = [
    ("无结果段", P3.parse_stage_profile(SimpleNamespace(stage_prestress_loss={}),
                                    MODEL_3D), "profile_no_section"),
    ("无束长", P3.parse_stage_profile(RES_3D, None), "profile_no_length"),
    ("BRANCH=0", P3.parse_stage_profile(
        SimpleNamespace(stage_prestress_loss={
            (1, 1): dict(KV_3D, BRANCH=0)}), MODEL_3D), "profile_no_l2anti"),
    ("缺 LF", P3.parse_stage_profile(
        SimpleNamespace(stage_prestress_loss={
            (1, 1): {k: v for k, v in KV_3D.items() if k != "LF"}}),
        MODEL_3D), "profile_no_l2anti"),
    ("峰值≠SL2", P3.parse_stage_profile(
        SimpleNamespace(stage_prestress_loss={
            (1, 1): dict(KV_3D, SL2=9999999)}), MODEL_3D), "profile_bad_peak"),
    ("支1 LF>L", P3.parse_stage_profile(
        RES_3D, None, lengths={(1, 1): 3.0}), "profile_bad_length"),
    ("阶段束号串长", P3.parse_stage_profile(
        RES_3D, SimpleNamespace(stages=[], prestress_losses={
            1: SimpleNamespace(l=10.0)})), "profile_no_length"),
]
for name, got, want in NEG:
    check(f"负例 {name} → {want}", got["status"] == want,
          f'got={got["status"]}')
    check(f"负例 {name} 不出表", P3.profile_table_3d(got) is None)
    check(f"负例 {name} 中文状态非空", bool(P3.status_text(got)))

# ---------------------------------------------------------------- 报告接线

print("\n[4] 报告 opt-in + 默认零污染 + 四出口")
sig = inspect.signature(report_3d.build_document)
check("build_document 有 l2_profile opt-in 参数",
      "l2_profile" in sig.parameters)
rsrc = read(HERE / "report_3d.py")
check("章只在参数非 None 时进入", "if l2_profile is not None:" in rsrc)
check("非 ok 只给中文状态不出表",
      "profile_status_text(l2_profile)" in rsrc)
check("明细表不重复沿程表",
      'rest.pop("l2_profile_table", None)' in rsrc)
check("只在 opt-in 时改表注，默认表注逐位不变",
      "if l2_profile is not None and \"prestress_loss_table\" in tabs:" in rsrc)

from model_spec_3d import (Boundary3D, ElemTypeDef3D, Element3D,
                           Material3D, ModelSpec3D, Node3D,
                           Prestress3D, PrestressLoss3D, RealConst3D,
                           Stage3D)

base_res = SolveResult(kind="grillage3d", title="2A 沿程报告单测")
base_res.stage_prestress_loss = {(1, 1): dict(KV_3D)}
mini_model = ModelSpec3D(
    nodes=[Node3D(id=1, x=0, y=0, z=0), Node3D(id=2, x=10, y=0, z=0)],
    etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
    materials=[Material3D(id=1, E=3.45e10)],
    reals=[RealConst3D(id=1, A=1.0, IY=1.0, IZ=1.0, J=1.0, G=1e10)],
    elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
    boundaries=[Boundary3D(node=1, dofs=(1, 6))],
    prestress_losses={1: PrestressLoss3D(sigma_con=1.395e9, l=10.0,
                                        l2_anti=1)},
    stages=[Stage3D(id=1, activate=[1],
                    prestress=[Prestress3D(elems=[1], P=1.5e6,
                                           loss_ref=1)])],
)
d_report = P3.parse_stage_profile(base_res, mini_model)
with tempfile.TemporaryDirectory() as td:
    rep_on = report_3d.build_document(base_res, mini_model, out_dir=td,
                                      l2_profile=d_report)
    html_on = report_3d.render_html(rep_on)
    check("HTML 含沿程章",
          "σl2(x) 沿程分布（附录 G，设计辅助）" in html_on)
    check("HTML 含 3D 峰值数值", "87.965" in html_on)
    check("表只入专章不入明细表",
          "l2_profile_table" in rep_on.tables
          and sum(1 for b in rep_on.blocks
                  if b.get("key") == "l2_profile_table") == 1)
    paths = report_3d.write_all(rep_on, td, stem="l2_profile_3d", pdf=False)
    check("四出口（除 PDF）同源落盘",
          all(Path(p).is_file() for p in paths.values()), str(sorted(paths)))

    rep_off = report_3d.build_document(base_res, mini_model, out_dir=td)
    html_off = report_3d.render_html(rep_off)
    check("默认不传参数无沿程章",
          "σl2(x) 沿程分布（附录 G，设计辅助）" not in html_off)
    check("默认表注仍写不输出沿程分布", "不输出沿程分布" in html_off)
    check("默认无沿程表", "l2_profile_table" not in rep_off.tables)

    d_bad = P3.parse_stage_profile(
        SimpleNamespace(stage_prestress_loss={(1, 1): dict(KV_3D)}), None)
    rep_bad = report_3d.build_document(base_res, mini_model, out_dir=td,
                                       l2_profile=d_bad)
    html_bad = report_3d.render_html(rep_bad)
    check("非 ok 章内只有中文状态", "l2_profile_table" not in rep_bad.tables
          and "本次不出沿程表" in html_bad)

# ---------------------------------------------------------------- 主链 / 工作台接线

print("\n[4b] SolveResult / solver_3d / 工作台 / report_3d 自动消费")
check("SolveResult 有 profile 默认字段与只读取表口",
      SolveResult(kind="grillage3d").prestress_loss_profile.get("status")
      == "profile_not_requested"
      and SolveResult(kind="grillage3d").prestress_loss_profile_tables() == {})
sig3 = inspect.signature(solver_3d.solve)
check("solver_3d.solve 有 loss_profile_detail 且默认 False",
      "loss_profile_detail" in sig3.parameters
      and sig3.parameters["loss_profile_detail"].default is False)
res_auto = SolveResult(kind="grillage3d", title="2A 自动沿程",
                       stage_prestress_loss={(1, 1): dict(KV_3D)})
res_auto.prestress_loss_profile = d_report
check("result_3d.tables 提供 l2_profile_table",
      "l2_profile_table" in res_auto.tables(mini_model)
      and res_auto.tables(mini_model)["l2_profile_table"]["rows"]
      == P3.profile_table_3d(d_report)["rows"])
with tempfile.TemporaryDirectory(prefix="bs_l2prof3d_auto_") as td:
    rep_auto = report_3d.build_document(res_auto, mini_model, out_dir=td)
    html_auto = report_3d.render_html(rep_auto)
    check("report_3d 自动消费结果中的沿程表",
          "l2_profile_table" in rep_auto.tables
          and "σl2(x) 沿程分布（附录 G，设计辅助）" in html_auto
          and "87.965" in html_auto)
    rep_def = report_3d.build_document(
        SolveResult(kind="grillage3d", title="默认无沿程"),
        mini_model, out_dir=td)
    check("默认 SolveResult 报告无沿程章",
          "l2_profile_table" not in rep_def.tables)

check("workbench 白名单/分组/取表口接通 3D 沿程表",
      "l2_profile_table" in wc.ADVANCED_TABLE_KEYS
      and any("l2_profile_table" in keys for _, keys in wc.TABLE_GROUPS)
      and "prestress_loss_profile_tables" in wc._TABLE_METHODS_2D)
ui3_src = read(HERE / "ui_3d.py")
check("ui_3d 透传 solve_options 并纳入 lineage 对拍",
      "doc.solve(out_dir=str(_run_dir)," in ui3_src
      and "concurrent_3d=_concurrent3d_on, **_opts)" in ui3_src
      and "_expected_opts = dict(wc.solve_options(cfg))" in ui3_src)

if fem_eigen_3d_available():
    loss3_l2 = PrestressLoss3D(
        sigma_con=1395e6, Ep=1.95e11, Ec=3.45e10, fpk=1860e6,
        mu=0.25, k=0.0015, theta=0.2, x=10.0, delta_l=0.018, l=10.0,
        t1=15.0, t2=35.0, sigma_pc4=8e6, sigma_pc6=8e6, psi=1.0,
        zeta=0.3, eps_cs=2e-4, phi=2.0, rho=0.005, rho_ps=1.0,
        post=True, rebar=False, l2_anti=1)
    m_l2 = build_box_grillage_3d(
        staged=True, stage_tension_kN=3000.0,
        stage_tension_loss_table=loss3_l2, q_deck=0.0, dens=0.0,
        lane_code="")
    with tempfile.TemporaryDirectory(prefix="bs_l2prof3d_live_") as td:
        r_l2 = solver_3d.solve(m_l2, out_dir=td, loss_profile_detail=True)
        tb_l2 = r_l2.tables(m_l2).get("l2_profile_table")
        check("真实 3D grillage3d 产出 profile_ok 与 9×21 行沿程表",
              r_l2.prestress_loss_profile.get("status") == "profile_ok"
              and tb_l2 is not None and len(tb_l2["rows"]) == 189,
              str(r_l2.prestress_loss_profile.get("status")))
        check("真实 3D 沿程表进入工作台高级结果",
              "l2_profile_table" in wc.collect_advanced_tables(
                  r_l2, m_l2, is_3d=True))
        rep_l2 = report_3d.build_document(r_l2, m_l2, out_dir=td)
        check("真实 3D 结果 → report_3d 自动沿程表",
              "l2_profile_table" in rep_l2.tables)
        r_def = solver_3d.solve(m_l2, out_dir=td, loss_profile_detail=False)
        check("3D 默认关闭时不生成沿程表",
              r_def.prestress_loss_profile.get("status") == "profile_not_requested"
              and "l2_profile_table" not in r_def.tables(m_l2))

# ---------------------------------------------------------------- 文档口径

print("\n[5] 文档口径对拍")
mx = read(HERE / "能力边界矩阵.md")
fdoc = read(FE / "input_format_3d.md")
check("能力矩阵登记 3D 沿程表为设计辅助",
      "3D" in mx and "沿程" in mx and "设计辅助" in mx)
check("3D 输入格式登记四中间量与不接 Pe",
      all(k in fdoc for k in ("LF=", "DSL2D=", "DSL2PEAK=", "BRANCH="))
      and "不把沿程表接回" in fdoc)
check("未把 B4 / 沿程表升格为 Y", "2D=Y / 3D=Y" in mx)

bad = [n for n, ok, _ in PASS if not ok]
print(f"\n汇总: {len(PASS) - len(bad)}/{len(PASS)} 通过"
      + (f"；失败: {bad}" if bad else ""))
sys.exit(1 if bad else 0)
