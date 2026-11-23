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

from console_utf8 import setup_console

setup_console()

import inspect
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

import prestress_loss_profile_2d as P
import report_2d
from solve_2d import Solve2DResult, _fem_eigen_dir

FE = _fem_eigen_dir() or Path("D:/AI-work/FEM-Eigen")
ANTI = FE / "tests" / "benchmark" / "prestress_loss_anti_2d" / "cases"
PASS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    PASS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}"
          + (f"  [{detail}]" if detail else ""))


def read(p: Path) -> str:
    try:
        return p.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return ""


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
hpp = read(FE / "prestress_loss_output_2d.hpp")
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

out = ROOT / "out" / "verify_prestress_loss_profile_2d"
out.mkdir(parents=True, exist_ok=True)
paths = report_2d.write_2d_all(rep1, out, stem="l2_profile", pdf=False)
check("报告出口落盘", all(
    p.is_file() for p in paths.values()), str(sorted(paths)))
html = read(paths["html"])
check("HTML 含沿程表标题与数值", "沿程分布" in html
      and "87.965" in html)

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
