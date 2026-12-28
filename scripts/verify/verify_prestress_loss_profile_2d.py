"""verify_prestress_loss_profile_2d.py —— σl2(x) 沿程分布独立守卫（阶段 C）。

锁住：
- 内核段四中间量解析（LF/DSL2D/DSL2PEAK/BRANCH），束长 L 只由调用方传入、
  绝不由 LF/BRANCH 反算；
- 附录 G 两支展开（支1 三角形 / 支2 梯形），三项同批互核（峰值=SL2、
  σl2(0)=峰值、积分=Δσd·LF²）；
- 用 FEM-Eigen 反摩擦 benchmark 的**真实** loss.txt 做数值正例
  （anti_le BRANCH=1 / anti_gt BRANCH=2，束长 L=10 取自对应 .dat）；
- 负例一律显式中文状态、拒绝出表、不补零；
- 报告 opt-in 章接线 + 端到端四出口同源；默认不传时既有报告零污染；
- 两仓文档口径对拍。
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
import os
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

import prestress_loss_profile_2d as P
import report_2d
from bridge_spec import Prestress2D, PrestressLoss2D, build_beam_bridge
from export_html import write_2d_html
from solve_2d import (Solve2DResult, _fem_eigen_dir, solve_2d,
                      static_solver_available)

FE = _fem_eigen_dir() or Path("D:/AI-work/FEM-Eigen")
OUT_ROOT = Path(os.environ.get("BRIDGESTUDIO_VERIFY_OUT", str(ROOT / "out")))
ANTI = FE / "tests" / "benchmark" / "prestress_loss_anti_2d" / "cases"
PASS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    PASS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}"
          + (f"  [{detail}]" if detail else ""))


def read(p: Path) -> str:
    if not p.is_file():
        return ""
    _text = p.read_text(encoding="utf-8", errors="replace")
    if _text.startswith('"""兼容 shim：'):
        # B3c：根目录 shim → bridgestudio/{interop,spec,solve}/ 实现文件
        _target = _text.split("实现已迁至 ", 1)[1].split("（", 1)[0].strip()
        _impl = ROOT / _target
        if _impl.is_file():
            return _impl.read_text(encoding="utf-8", errors="replace")
    return _text


# ---------------------------------------------------------------- 真实样本

TXT_LE = read(ANTI / "anti_le.loss.txt")   # BRANCH=1, lf=5.0099 < L=10
TXT_GT = read(ANTI / "anti_gt.loss.txt")   # BRANCH=2, lf=19.995 > L=10
LEN10 = {1: 10.0}

# 手工样本：四个中间量齐备、BRANCH=1、L=10、lf=5、Δσd=1e6、peak=1e7。
ROW_LE = ("P1 SIGMA_CON=1000000000 SL1=10000000 SL2=10000000 SL3=0 SL4=0 "
          "SL5=0 SL6=0 SPE=980000000 RATIO=0.98 "
          "LF=5 DSL2D=1000000 DSL2PEAK=10000000 BRANCH=1")
# 支2 自洽：peak=Δσd(LF²/L+L)=1e6(400/10+10)=5e7；积分=peak·L−Δσd·L²
# =5e7×10−1e6×100=4e8 = Δσd·LF²=1e6×400 ✓
ROW_GT = ("P1 SIGMA_CON=1000000000 SL1=10000000 SL2=50000000 SL3=0 SL4=0 "
          "SL5=0 SL6=0 SPE=940000000 RATIO=0.94 "
          "LF=20 DSL2D=1000000 DSL2PEAK=50000000 BRANCH=2")


def l2_text(row: str) -> str:
    return "[PRESTRESSLOSS2D]\nNPRESTRESS=1 BASIS=2d_global\n" + row + "\n"


# ---------------------------------------------------------------- 源码契约

print("\n[1] 源码契约")
src = read(ROOT / "prestress_loss_profile_2d.py")
hpp = read(FE / "include" / "fem" / "prestress_loss_output_2d.hpp")
check("模块不 import 内核公式",
      not any(s in src for s in (
          "from prestress_loss import", "import prestress_loss",
          "computePrestressLosses(")))
check("文档明确设计辅助、不接 Pe", "设计辅助" in P.NOTE
      and "不接进" in P.NOTE and "Pe" in P.NOTE)
check("四个中间量字段齐全", all(
    f'"{f}"' in src for f in P.L2_FIELDS))
check("内核段确有四中间量输出", all(
    f'" {f}="' in hpp for f in ("LF", "DSL2D", "DSL2PEAK", "BRANCH")))
check("内核段不写束长 L", '" L="' not in hpp.split("PRESTRESSLOSS2D")[1][:2200])
check("分支只认 1/2", "branch not in (1.0, 2.0)" in src)
check("三项互核齐全", all(k in src for k in (
    "profile_bad_peak", "profile_bad_anchor", "profile_bad_area")))

# ---------------------------------------------------------------- 真样本正例

print("\n[2] FEM 反摩擦 benchmark 真实 loss.txt 正例")
check("anti_le 真样本可读", bool(TXT_LE))
check("anti_gt 真样本可读", bool(TXT_GT))
d_le = P.parse_profile(TXT_LE, LEN10)
d_gt = P.parse_profile(TXT_GT, LEN10)
check("支1 真样本 profile_ok", d_le["status"] == "profile_ok",
      str(d_le.get("status")))
check("支2 真样本 profile_ok", d_gt["status"] == "profile_ok",
      str(d_gt.get("status")))
if d_le["status"] == "profile_ok":
    p = d_le["profiles"][0]
    check("支1 分支=1 / lf≈5.0099",
          p["branch"] == 1 and abs(p["lf"] - 5.00993169776) < 1e-6)
    check("支1 峰值=87.965 MPa", abs(p["peak"] - 87965271.1028) < 1e-3)
    x0, y0 = p["samples"][0]
    xend, yend = p["samples"][-1]
    check("支1 σl2(0)=峰值", abs(y0 - p["peak"]) < 1e-3 and x0 == 0.0)
    check("支1 x=L 处归零", abs(xend - 10.0) < 1e-9 and yend == 0.0)
    xmid = dict((round(x, 6), y) for x, y in p["samples"]).get(5.0)
    # x=5.0 略小于 lf=5.0099，σl2≈2·Δσd·0.00993≈0.174 MPa，接近归零。
    check("支1 x=lf 附近线性过零", xmid is not None and 0.0 <= xmid < 3e5,
          f"σl2(5)={xmid/1e6:.4f} MPa")
if d_gt["status"] == "profile_ok":
    p = d_gt["profiles"][0]
    check("支2 分支=2 / lf≈19.995",
          p["branch"] == 2 and abs(p["lf"] - 19.9953419596) < 1e-6)
    check("支2 峰值=438.791 MPa", abs(p["peak"] - 438790888.589) < 1e-2)
    yend = p["samples"][-1][1]
    check("支2 x=L 处仍为正（梯形底）", 0.0 < yend < p["peak"],
          f"σl2(L)={yend / 1e6:.3f} MPa")

# ---------------------------------------------------------------- 采样与表

print("\n[3] 采样与表契约")
t_le = P.profile_table(d_le)
check("表字典四键齐全", bool(t_le) and all(
    k in t_le for k in ("title", "headers", "rows", "note")))
check("默认 21 采样点", len(t_le["rows"]) == 21 if t_le else False)
check("表头含 x/σl2", bool(t_le) and "x (m)" in t_le["headers"]
      and "σl2 (MPa)" in t_le["headers"])
d5 = P.parse_profile(TXT_LE, LEN10, n_samples=5)
check("n_samples 可配（5 点）", d5["status"] == "profile_ok"
      and len(P.profile_table(d5)["rows"]) == 5)
check("非 ok 不出表",
      P.profile_table(P.parse_profile(TXT_LE, {}, n_samples=21)) is None)

# ---------------------------------------------------------------- 负例

print("\n[4] 负例：一律显式中文状态、不摆空表")
NEG = [
    ("无段", P.parse_profile("", LEN10), "profile_no_section"),
    ("无束长", P.parse_profile(TXT_LE, {}), "profile_no_length"),
    ("内核 ERROR", P.parse_profile(
        "[PRESTRESSLOSS2D]\nERROR=bad\n", LEN10), "profile_kernel_error"),
    ("BRANCH=0", P.parse_profile(l2_text(
        ROW_LE.replace("BRANCH=1", "BRANCH=0")), LEN10), "profile_no_l2anti"),
    ("缺 LF", P.parse_profile(l2_text(
        ROW_LE.replace(" LF=5", "")), LEN10), "profile_no_l2anti"),
    ("非数值", P.parse_profile(l2_text(
        ROW_LE.replace("LF=5", "LF=abc")), LEN10), "profile_bad_row"),
    ("非法分支", P.parse_profile(l2_text(
        ROW_LE.replace("BRANCH=1", "BRANCH=3")), LEN10), "profile_bad_row"),
    ("峰值≠SL2", P.parse_profile(l2_text(
        ROW_LE.replace("SL2=10000000", "SL2=9999999")), LEN10), "profile_bad_peak"),
    ("支1 LF>L", P.parse_profile(l2_text(ROW_LE), {1: 3.0}),
     "profile_bad_length"),
    ("支2 LF<L", P.parse_profile(l2_text(ROW_GT), {1: 25.0}),
     "profile_bad_length"),
    ("L 非正", P.parse_profile(l2_text(ROW_LE), {1: -5.0}),
     "profile_bad_length"),
    ("n_samples 非法", P.parse_profile(TXT_LE, LEN10, n_samples=1),
     "profile_bad_row"),
]
for name, got, want in NEG:
    check(f"负例 {name} → {want}", got["status"] == want,
          f'got={got["status"]}')
    check(f"负例 {name} 不出表", P.profile_table(got) is None)
    check(f"负例 {name} 中文状态非空", bool(P.status_text(got)))

# 面积互核负例：保持峰值互核（DSL2PEAK==SL2 一致）、BRANCH=1 的 LF<L
# 与锚点 σl2(0)=峰值都成立，但篡改 DSL2D 使 Δσd·LF² 与积分不再相等。
# 支1 σl2(0)=2Δσd·lf：要让锚点仍过，须 2Δσd·5=peak=1e7 → Δσd 只能 1e6，
# 故改用「峰值与 SL2 一起改、DSL2D 保持不变」会破坏锚点；正确做法是
# 同时改 peak/SL2 到自洽锚点值、但把 LF 改掉使积分 ≠ Δσd·LF² 无解。
# 因此面积互核的独立负例用「支2 梯形」：peak 固定，改 DSL2D 不影响锚点
# （梯形 σl2(0)=peak 与 DSL2D 无关），但积分 = peak·L − Δσd·L² 会变。
bad_area = P.parse_profile(l2_text(
    ROW_GT.replace("DSL2D=1000000", "DSL2D=1500000")), LEN10)
check("负例 面积不符(支2改Δσd) → profile_bad_area",
      bad_area["status"] == "profile_bad_area", str(bad_area.get("status")))

# ---------------------------------------------------------------- 报告接线

print("\n[5] 报告 opt-in 接线 + 端到端")
rsrc = read(ROOT / "report_2d.py")
check("build_2d_document 有 opt-in 参数",
      "l2_profile" in inspect.signature(report_2d.build_2d_document).parameters)
check("非 ok 只给中文状态不摆表", "profile_status_text" in rsrc)

res = Solve2DResult()
spec = type("S", (), {"title": "沿程守卫"})()
rep0 = report_2d.build_2d_document(res, spec)
check("默认无沿程章（零污染）",
      not any("沿程分布" in str(b.get("text", ""))
              for b in rep0.blocks))
rep1 = report_2d.build_2d_document(res, spec, l2_profile=d_le)
check("opt-in 出现沿程章", any("沿程分布" in str(b.get("text", ""))
                            for b in rep1.blocks))
check("opt-in 表进 tables 同源", "l2_profile_table" in rep1.tables
      and rep1.tables["l2_profile_table"]["rows"] == t_le["rows"])
rep2 = report_2d.build_2d_document(res, spec, l2_profile=d_gt)
check("支2 也能渲染", "l2_profile_table" in rep2.tables)
repb = report_2d.build_2d_document(
    res, spec, l2_profile=P.parse_profile(TXT_LE, {}, n_samples=21))
check("非 ok 章内只有状态、无表", "l2_profile_table" not in repb.tables
      and any("未提供" in str(b.get("text", "")) for b in repb.blocks))

out = OUT_ROOT / "verify_prestress_loss_profile_2d"
out.mkdir(parents=True, exist_ok=True)
paths = report_2d.write_2d_all(rep1, out, stem="l2_profile", pdf=False)
check("报告出口落盘", all(
    p.is_file() for p in paths.values()), str(sorted(paths)))
html = read(paths["html"])
check("HTML 含沿程表标题与数值", "沿程分布" in html
      and "87.965" in html)

# ---------------------------------------------------------------- 主链 / 工作台接线

print("\n[5b] 求解结果 / 四出口 / 工作台主链接线")
sig2 = inspect.signature(solve_2d)
check("solve_2d 有 loss_profile_detail 且默认 False",
      "loss_profile_detail" in sig2.parameters
      and sig2.parameters["loss_profile_detail"].default is False)
check("Solve2DResult 继承 profile 字段与只读取表口",
      Solve2DResult().prestress_loss_profile.get("status") == "profile_not_requested"
      and Solve2DResult().prestress_loss_profile_tables() == {})
s2 = read(ROOT / "solve_2d.py")
md = read(ROOT / "model_doc.py")
app = read(ROOT / "app.py")
wc = read(ROOT / "workbench_config.py")
uw = read(ROOT / "ui_workbench.py")
check("solve_2d 复用同一次 loss 运行并调用 lengths_from_spec/parse_profile",
      "loss_profile_detail" in s2 and "l2prof.lengths_from_spec(spec)" in s2
      and "l2prof.parse_profile" in s2
      and "l2prof.lengths_from_stage_spec(spec)" in s2
      and "l2prof.parse_stage_profile_2d" in s2
      and "def lengths_from_spec" in read(ROOT / "prestress_loss_profile_2d.py"))
check("ModelDoc.solve 透传 loss_profile_detail 给 2D/3D",
      "loss_profile_detail: bool = False" in md
      and md.count("loss_profile_detail=bool(loss_profile_detail)") >= 3)
check("工作台与 2D app 接通沿程表开关",
      'wb_solver_loss_profile' in uw and 'loss_profile_detail' in wc
      and 'l2_profile_table' in wc and 'prestress_loss_profile_tables' in wc
      and 'l2_stage_profile_table' in wc
      and 'prestress_stage_loss_profile_tables' in wc
      and 'loss_profile_detail=' in app)

res_prof = Solve2DResult(prestress_loss_profile=d_le)
rep_auto = report_2d.build_2d_document(res_prof, spec)
check("report_2d 自动消费结果中的沿程表",
      "l2_profile_table" in rep_auto.tables
      and rep_auto.tables["l2_profile_table"]["rows"] == t_le["rows"])
with tempfile.TemporaryDirectory(prefix="bs_l2prof2d_") as td:
    h0 = write_2d_html(Solve2DResult(), spec, Path(td) / "d0.html").read_text(encoding="utf-8")
    h1 = write_2d_html(Solve2DResult(), spec, Path(td) / "d1.html").read_text(encoding="utf-8")
    check("默认 write_2d_html 无沿程章且逐字节不变",
          h0 == h1 and "σl2(x) 沿程分布" not in h0)
    hp = write_2d_html(res_prof, spec, Path(td) / "p.html").read_text(encoding="utf-8")
    check("write_2d_html 请求时按结果渲染沿程表",
          "σl2(x) 沿程分布" in hp and "87.965" in hp)
    res_bad = Solve2DResult(
        prestress_loss_profile=P.parse_profile(TXT_LE, {}, n_samples=21))
    rep_bad_auto = report_2d.build_2d_document(res_bad, spec)
    hb = write_2d_html(res_bad, spec, Path(td) / "b.html").read_text(encoding="utf-8")
    check("非 ok 沿程状态自动给中文说明且不摆空表",
          "l2_profile_table" not in rep_bad_auto.tables
          and "本次不出沿程表" not in hb and "未提供" in hb)

if static_solver_available():
    cfg_l2 = {
        "sigma_con": 1395e6, "Ep": 1.95e11, "Ec": 3.45e10,
        "fpk": 1860e6, "mu": 0.25, "k": 0.0015, "theta": 0.2,
        "x": 10.0, "delta_l": 0.018, "l": 10.0, "t1": 15.0,
        "t2": 35.0, "sigma_pc4": 8e6, "sigma_pc6": 8e6, "psi": 1.0,
        "zeta": 0.3, "eps_cs": 2e-4, "phi": 2.0, "rho": 0.005,
        "rho_ps": 1.0, "post": True, "rebar": False, "l2_anti": 1,
    }
    spec_p = build_beam_bridge(
        span=10.0, n_spans=1, n_elem=4, material="混凝土 C50",
        udl_kN=0.0, gravity=0.0)
    spec_p.prestress_losses = {1: PrestressLoss2D(**cfg_l2)}
    spec_p.prestresses = [Prestress2D(
        id=1, elems=list(range(1, len(spec_p.elements) + 1)),
        P=1500e3, F=0.2, E1=0.0, E2=0.0, loss_ref=1, method="EQUIV")]
    r_p = solve_2d(
        spec_p, out_dir=OUT_ROOT / "profile2d_live", dat_name="l2prof.dat",
        loss_profile_detail=True)
    tb_p = r_p.prestress_loss_profile_tables().get("l2_profile_table")
    check("真实 2D solve_2d(loss_profile_detail=True) 产出 profile_ok",
          r_p.prestress_loss_profile.get("status") == "profile_ok"
          and tb_p is not None and len(tb_p["rows"]) == 21,
          str(r_p.prestress_loss_profile.get("status")))
    check("loss_profile_detail 独立于 loss_detail 且不污染主损失表",
          r_p.prestress_loss.get("status") == "not_requested")
    rep_p = report_2d.build_2d_document(r_p, spec_p)
    check("真实 2D 结果 → report_2d 自动沿程表同源",
          "l2_profile_table" in rep_p.tables
          and rep_p.tables["l2_profile_table"]["rows"] == tb_p["rows"])

# ---------------------------------------------------------------- 2D 阶段沿程分布

print("\n[5c] 2D 阶段 σl2(x) 沿程分布（STAGE<n> P<id>）")
_stage_lines = []
for _ln in TXT_GT.splitlines():
    if _ln.startswith("NPRESTRESS="):
        _ln = _ln.replace("BASIS=2d_global", "BASIS=2d_stage")
    elif _ln.startswith("P1 "):
        _ln = "STAGE1 " + _ln
    _stage_lines.append(_ln)
TXT_STAGE = "\n".join(_stage_lines) + "\n"

check("2D 阶段模块有 parse_stage_profile_2d / lengths_from_stage_spec",
      hasattr(P, "parse_stage_profile_2d")
      and hasattr(P, "lengths_from_stage_spec")
      and hasattr(P, "stage_profile_table"))
stage_len = type("S", (), {
    "prestress_losses": {1: type("L", (), {"l": 10.0})()},
    "stages": [type("St", (), {
        "id": 2,
        "prestresses": [type("Ps", (), {"loss_ref": 1})(),
                       type("Ps", (), {"loss_ref": 0})()],
    })()],
})()
check("阶段束长按 (阶段号, 束序号) 从模型读 L",
      P.lengths_from_stage_spec(stage_len) == {(2, 1): 10.0},
      str(P.lengths_from_stage_spec(stage_len)))

d_stage = P.parse_stage_profile_2d(TXT_STAGE, {(1, 1): 10.0})
st_tab = P.stage_profile_table(d_stage)
check("2D 阶段真样本解析 profile_ok",
      d_stage.get("status") == "profile_ok"
      and d_stage["profiles"][0]["stage"] == 1
      and d_stage["profiles"][0]["key"] == (1, 1),
      str(d_stage.get("status")))
check("2D 阶段表多一列阶段且 21 行",
      st_tab is not None and len(st_tab["headers"]) == 7
      and st_tab["headers"][0] == "阶段" and len(st_tab["rows"]) == 21,
      "" if st_tab is None else str(st_tab["headers"]))
check("2D 阶段表峰值与真实样本同源",
      st_tab is not None and st_tab["rows"][0][-1] == "438.791",
      "" if st_tab is None else st_tab["rows"][0][-1])
check("全局 P<n> 行不得冒充阶段行",
      P.parse_stage_profile_2d(TXT_GT, {(1, 1): 10.0}).get("status")
      == "profile_bad_row")
check("阶段缺 L → profile_no_length",
      P.parse_stage_profile_2d(TXT_STAGE, {}).get("status")
      == "profile_no_length")

check("Solve2DResult 阶段沿程默认字段与只读取表口",
      Solve2DResult().prestress_stage_loss_profile.get("status")
      == "profile_not_requested"
      and Solve2DResult().prestress_stage_loss_profile_tables() == {})
res_st = Solve2DResult(prestress_stage_loss_profile=d_stage)
check("Solve2DResult 阶段沿程表同源",
      res_st.prestress_stage_loss_profile_tables().get(
          "l2_stage_profile_table", {}).get("rows") == st_tab["rows"])
rep_st = report_2d.build_2d_document(res_st, spec)
_h1_st = [b.get("text") for b in rep_st.blocks if b.get("type") == "h1"]
check("report_2d 自动消费 2D 阶段沿程表且不冒全局章",
      "l2_stage_profile_table" in rep_st.tables
      and "2D 阶段 σl2(x) 沿程分布（附录 G，设计辅助）" in _h1_st
      and "σl2(x) 沿程分布（附录 G，设计辅助）" not in _h1_st)
with tempfile.TemporaryDirectory(prefix="bs_l2prof2d_st_") as td:
    hs = write_2d_html(res_st, spec, Path(td) / "st.html").read_text(
        encoding="utf-8")
    check("write_2d_html 请求时渲染 2D 阶段沿程章",
          "<h2>2D 阶段 σl2(x) 沿程分布（附录 G，设计辅助）</h2>" in hs
          and "<h2>σl2(x) 沿程分布（附录 G，设计辅助）</h2>" not in hs
          and "438.791" in hs)

if static_solver_available():
    spec_sp = build_beam_bridge(
        span=90.0, n_spans=3, n_elem=30, staged=True,
        stage_tension_kN=1000.0, material="混凝土 C50",
        udl_kN=0.0, gravity=0.0)
    spec_sp.prestress_losses = {1: PrestressLoss2D(**cfg_l2)}
    for _st in spec_sp.stages:
        for _ps in _st.prestresses:
            _ps.loss_ref = 1
            _ps.loss = 1.0
    r_sp = solve_2d(
        spec_sp, out_dir=OUT_ROOT / "profile2d_stage_live",
        dat_name="l2stageprof.dat", loss_profile_detail=True)
    tb_sp = r_sp.prestress_stage_loss_profile_tables().get(
        "l2_stage_profile_table")
    check("真实 2D 阶段 solve_2d(loss_profile_detail=True) 产出 profile_ok",
          r_sp.prestress_stage_loss_profile.get("status") == "profile_ok"
          and tb_sp is not None and len(tb_sp["rows"]) == 63,
          str(r_sp.prestress_stage_loss_profile.get("status")))
    check("2D 阶段沿程独立于 stage_loss_detail",
          r_sp.prestress_stage_loss.get("status") == "stage_not_requested")
    rep_sp = report_2d.build_2d_document(r_sp, spec_sp)
    check("真实 2D 阶段结果 → report_2d 阶段沿程表同源",
          "l2_stage_profile_table" in rep_sp.tables
          and rep_sp.tables["l2_stage_profile_table"]["rows"] == tb_sp["rows"]
          and "l2_profile_table" not in rep_sp.tables)

# ---------------------------------------------------------------- 文档口径

print("\n[6] 文档口径对拍")
mx = read(ROOT / "能力边界矩阵.md")
check("能力矩阵登记沿程表为设计辅助", "沿程" in mx and "设计辅助" in mx)
check("能力矩阵未把 B4 升格", "2D=Y / 3D=Y" in mx)

# ---------------------------------------------------------------- 汇总

bad = [n for n, ok, _ in PASS if not ok]
print(f"\n汇总: {len(PASS) - len(bad)}/{len(PASS)} 通过"
      + (f"；失败: {bad}" if bad else ""))
sys.exit(1 if bad else 0)
