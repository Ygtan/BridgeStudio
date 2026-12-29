"""verify_curvature_3d.py
=========================
B5 第二十六次：3D 成桥态无应力曲率的 Python 口径层与两侧同源回归。

本脚本纯离线，锁住四件事：

1. **口径常量**：`SECTION` / `BASIS` / `SOURCE` 与 FEM-Eigen 的
   `[UNSTRESSED_CURVATURE]`、`BASIS=unstressed_curvature_fem_only`、
   `--curvature-detail` 严格一致；
2. **只解析不重算**：`curvature_3d.py` 不引求解器、不从位移/内力反推 κ0，
   `M0 = EI·κ0` 只作同批数字互核；缺段/缺字段/不一致一律中文状态且不出表；
3. **正负例**：标准段 → `ok`；BASIS 错、`ERROR=no_curvature_elements`、
   NELEM 缺/不符、缺字段、M0 与 EIκ0 不一致、乱行 → 各自显式状态；
4. **文档同源**：规格 §4.1 与 §6 第 28 条在位；FE 侧 `fem_3d.hpp` /
   `example_3d_report.cpp` 的关键字与段头未漂移。

运行：``python verify_curvature_3d.py``（退出码 0 = 全绿）。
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

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(HERE))
_VERIFY_DIR = Path(__file__).resolve().parent
if str(_VERIFY_DIR) not in sys.path:
    sys.path.insert(0, str(_VERIFY_DIR))

import curvature_3d as cv  # noqa: E402
from _source_locator import read_fem_headers, read_studio_source  # noqa: E402

FE_ROOT = HERE.parent / "FEM-Eigen"
RESULTS: list[tuple[bool, str, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    RESULTS.append((bool(ok), name, detail))


def _txt(basis: str = cv.BASIS, nelem_line: str = "NELEM=1",
         rows: str | None = None,
         error_line: str | None = None) -> str:
    body = [cv.SECTION, f"BASIS={basis}"]
    if error_line:
        body.append(f"ERROR={error_line}")
    else:
        body.append(nelem_line)
        if rows is None:
            rows = "1 K0Y=0 K0Z=0.001 EIY=3.45e10 EIZ=3.45e10 M0Y=0 M0Z=3.45e7"
        body.append(rows)
    return "\n".join(body) + "\n"


def main() -> int:
    # ---------------- 1. 口径常量 ----------------
    check("SECTION 与内核段头一致", cv.SECTION == "[UNSTRESSED_CURVATURE]")
    check("BASIS 与内核口径一致", cv.BASIS == "unstressed_curvature_fem_only")
    check("SOURCE 指向 --curvature-detail", "--curvature-detail" in cv.SOURCE)
    check("SOURCE 指向 .curvature.txt", ".curvature.txt" in cv.SOURCE)
    check("行必需键齐全（6 个）", cv.ROW_KEYS == ("K0Y", "K0Z", "EIY", "EIZ", "M0Y", "M0Z"))

    # ---------------- 2. 正例 ----------------
    d = cv.parse_curvature_txt(_txt())
    check("标准段解析为 ok", d["status"] == "ok", d["status"])
    check("NELEM 读出", d["nelem"] == 1)
    check("单元号读出", list(d["rows"]) == [1])
    check("K0Z 读出", d["rows"][1]["K0Z"] == 0.001)
    check("M0Z 读出", d["rows"][1]["M0Z"] == 3.45e7)

    rows2 = "\n".join([
        "1 K0Y=0 K0Z=0.001 EIY=3.45e10 EIZ=3.45e10 M0Y=0 M0Z=3.45e7",
        "2 K0Y=0.002 K0Z=0 EIY=3.45e10 EIZ=3.45e10 M0Y=6.9e7 M0Z=0",
    ])
    d2 = cv.parse_curvature_txt(_txt(nelem_line="NELEM=2", rows=rows2))
    check("两单元解析为 ok", d2["status"] == "ok", d2["status"])
    check("两单元都入表", len(d2["rows"]) == 2)

    # ---------------- 3. 负例 ----------------
    check("空输入 → no_section", cv.parse_curvature_txt(None)["status"] == "no_section")
    check("无段头 → no_section",
          cv.parse_curvature_txt("BASIS=xxx\nNELEM=0\n")["status"] == "no_section")
    check("BASIS 错 → bad_basis",
          cv.parse_curvature_txt(_txt(basis="other"))["status"] == "bad_basis")
    check("ERROR=no_curvature_elements → no_curvature",
          cv.parse_curvature_txt(
              _txt(error_line="no_curvature_elements"))["status"] == "no_curvature")
    check("缺 NELEM → bad_nelem",
          cv.parse_curvature_txt(
              f"{cv.SECTION}\nBASIS={cv.BASIS}\n"
              "1 K0Y=0 K0Z=0.001 EIY=3.45e10 EIZ=3.45e10 M0Y=0 M0Z=3.45e7\n"
          )["status"] == "bad_nelem")
    check("NELEM 与行数不符 → nelem_mismatch",
          cv.parse_curvature_txt(_txt(nelem_line="NELEM=3"))["status"]
          == "nelem_mismatch")
    check("缺 M0Z → missing_key",
          cv.parse_curvature_txt(_txt(
              rows="1 K0Y=0 K0Z=0.001 EIY=3.45e10 EIZ=3.45e10 M0Y=0"))["status"]
          == "missing_key")
    check("M0Z 与 EIZ*K0Z 不一致 → moment_mismatch",
          cv.parse_curvature_txt(_txt(
              rows="1 K0Y=0 K0Z=0.001 EIY=3.45e10 EIZ=3.45e10 M0Y=0 M0Z=1.0"))["status"]
          == "moment_mismatch")
    check("乱行（无键值）→ bad_row",
          cv.parse_curvature_txt(_txt(nelem_line="NELEM=0", rows="1 garbage"))["status"]
          == "bad_row")

    # ---------------- 4. 只解析不重算 ----------------
    src = (HERE / "curvature_3d.py").read_text(encoding="utf-8")
    check("不引求解器（无 solve_3d / solver_3d）",
          "solve_3d" not in src and "solver_3d" not in src)
    check("不引数值库（无 numpy）", "import numpy" not in src)
    check("不从位移反推 κ0（不解析位移段、不取 U）",
          "节点位移" not in src and "U[" not in src and "disp" not in src)
    check("M0 互核有显式容差 1e-9", "1e-9" in src)
    check("解析器有唯一入口 parse_curvature_txt",
          "def parse_curvature_txt" in src)

    # ---------------- 5. 状态与表格 ----------------
    for st in ("ok", "no_section", "bad_basis", "no_curvature", "bad_nelem",
               "nelem_mismatch", "bad_row", "missing_key", "moment_mismatch"):
        check(f"状态 {st} 有中文说明", st in cv._STATUS_TEXT)
    check("status_text(ok) 非空", bool(cv.status_text({"status": "ok"})))
    check("status_text(None) 给未请求", "未请求" in cv.status_text(None))
    t = cv.curvature_table(d)
    check("ok 状态出表", t is not None)
    check("表行数与 NELEM 一致", t is not None and len(t["rows"]) == 1)
    check("表带来源与口径", t is not None and t["basis"] == cv.BASIS
          and "--curvature-detail" in t["source"])
    check("表带边界说明（不 ANSYS 对拍）",
          t is not None and "ANSYS" in t["note"])
    check("非 ok 状态不出表",
          cv.curvature_table({"status": "bad_basis"}) is None)

    # ---------------- 5b. 四出口报告表结构（B1） ----------------
    rt = cv.curvature_report_table(d)
    check("报告表结构出表（ok）", rt is not None)
    check("报告表 7 列头齐全",
          rt is not None and len(rt["headers"]) == 7
          and "K0Z (1/m)" in rt["headers"] and "M0Z (N·m)" in rt["headers"])
    check("报告表行数 = NELEM",
          rt is not None and len(rt["rows"]) == 1)
    check("报告表写数据来源",
          rt is not None and "--curvature-detail" in rt["note"])
    check("报告表非 ok 不出表",
          cv.curvature_report_table({"status": "no_curvature"}) is None)

    import report_3d
    sig = __import__("inspect").signature(report_3d.build_document)
    check("build_document 有 curvature_txt opt-in 参数",
          "curvature_txt" in sig.parameters)
    src = read_studio_source(HERE / "report_3d.py")
    check("曲率章只在参数非 None 时进入",
          "if curvature_txt is not None:" in src)
    check("曲率章不摆空表（status 分支）",
          "status_text(cv)" in src and "本次不出曲率表" in src)
    check("明细表不重复曲率表",
          'rest.pop("curvature_table", None)' in src)

    # 端到端渲染：最小 SolveResult + curvature_txt -> HTML 真含表/数值；
    # 不传参数 -> 无「成桥态无应力曲率」章（默认零污染）。
    from result_3d import SolveResult
    from model_spec_3d import (ModelSpec3D, Node3D, ElemTypeDef3D,
                               Material3D, RealConst3D, Element3D,
                               Boundary3D)
    import tempfile
    base_res = SolveResult(kind="grillage3d", title="曲率报告单测")
    mini_model = ModelSpec3D(
        nodes=[Node3D(id=1, x=0, y=0, z=0), Node3D(id=2, x=10, y=0, z=0)],
        etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
        materials=[Material3D(id=1, E=3.45e10)],
        reals=[RealConst3D(id=1, A=1.0, IY=1.0, IZ=1.0, J=1.0, G=1e10)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6))],
    )
    with tempfile.TemporaryDirectory() as td:
        rep_on = report_3d.build_document(
            base_res, mini_model, out_dir=td, curvature_txt=_txt())
        html_on = report_3d.render_html(rep_on)
        check("HTML 含曲率章", "成桥态无应力曲率" in html_on)
        check("HTML 含 K0Z 数值", "0.001" in html_on)
        check("HTML 含同批 M0 数值", "34500000" in html_on or "3.45e+07" in html_on)
        check("表只入专章不入明细表",
              "curvature_table" in rep_on.tables
              and sum(1 for b in rep_on.blocks
                      if b.get("key") == "curvature_table") == 1)
        rep_off = report_3d.build_document(base_res, mini_model, out_dir=td)
        html_off = report_3d.render_html(rep_off)
        check("默认不传参数无曲率章", "成桥态无应力曲率" not in html_off)
        check("默认无曲率表", "curvature_table" not in rep_off.tables)
        rep_err = report_3d.build_document(
            base_res, mini_model, out_dir=td,
            curvature_txt=_txt(error_line="no_curvature_elements"))
        check("无曲率单元给中文状态不出表",
              "没有单元设置" in report_3d.render_html(rep_err)
              or "本次不出曲率表" in report_3d.render_html(rep_err)
              and "curvature_table" not in rep_err.tables)

    # ---------------- 6. 文档与 FE 同源 ----------------
    spec = (HERE / "B类后续项接入规格.md").read_text(encoding="utf-8")
    check("规格 §4.1 本轮实现范围在位", "### 4.1 本轮实现范围" in spec)
    check("规格 §4.1 含 K0Y/K0Z", "K0Y=" in spec and "K0Z=" in spec)
    check("规格 §6 第 28 条在位", "第二十六次 **B5 无应力曲率" in spec)
    check("规格如实登记未覆盖（共转列式）", "CRElemData" in spec)

    hpp = FE_ROOT / "include" / "fem" / "fem_3d.hpp"
    if hpp.exists():
        t_hpp = read_fem_headers(FE_ROOT)
        check("FE Element3D 含 k0y/k0z", "double k0y = 0.0, k0z = 0.0;" in t_hpp)
        check("FE 解析 K0Y=/K0Z=", '"K0Y="' in t_hpp and '"K0Z="' in t_hpp)
        rpt = FE_ROOT / "examples" / "example_3d_report.cpp"
        t_rpt = rpt.read_text(encoding="utf-8", errors="replace")
        check("FE 有 --curvature-detail", '"--curvature-detail"' in t_rpt)
        check("FE 段头 [UNSTRESSED_CURVATURE] 一致",
              cv.SECTION in t_rpt)
        check("FE 无曲率写显式 ERROR",
              "ERROR=no_curvature_elements" in t_rpt)
    else:
        check("FEM-Eigen 目录可达", False, str(hpp))

    ok = sum(1 for r in RESULTS if r[0])
    for passed, name, detail in RESULTS:
        if not passed:
            print(f"  FAIL  {name}" + (f"  {detail}" if detail else ""))
    print()
    print("=" * 62)
    print(f"  {ok}/{len(RESULTS)} 通过")
    return 0 if ok == len(RESULTS) else 1


if __name__ == "__main__":
    sys.exit(main())
