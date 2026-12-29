"""verify_curvature_cr_ansys.py — B5 共转列式 κ0 对拍口径守卫（纯离线）。

锁四件事：
1. FEM-Eigen 第 45 项 CTest 的冻结证据未漂移，圆弧闭式锚点仍成立；
2. χφ 同源：自由弯曲自平衡时 Eeff 消去，加 χφ 前后位移一致；端弯矩工况
   κ=κ0+M/(Eeff·Iz) 真用到 χφ；
3. 小转角共转解与 CB3D24 归档的 ANSYS BEAM4 位移同量级一致（不是把
   BEAM4 冒充 NLGEOM；大转角只认闭式圆弧锚点）；
4. 能力矩阵 3D=P 不升格、κ0=0 零污染、源码契约仍在位。
"""
from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
if str(_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_ROOT))
del _sys, _Path, _ROOT
import hashlib
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(HERE))
_VERIFY_DIR = Path(__file__).resolve().parent
if str(_VERIFY_DIR) not in sys.path:
    sys.path.insert(0, str(_VERIFY_DIR))
from console_utf8 import setup_console  # noqa: E402
from _source_locator import read_fem_headers  # noqa: E402
setup_console()

FE = HERE.parent / "FEM-Eigen"
BENCH = FE / "tests" / "benchmark" / "curvature_cr_3d"
REF = BENCH / "reference"
R: list[tuple[bool, str]] = []


def check(label: str, ok: bool) -> None:
    R.append((bool(ok), label))


def sha256(p: Path) -> str:
    h = hashlib.sha256()
    h.update(p.read_bytes())
    return h.hexdigest()


def parse(txt: str) -> dict:
    out: dict = {"u": {}, "beam": {}, "converged": False}
    sec = ""
    for line in txt.splitlines():
        s = line.strip()
        if s.startswith("[") and s.endswith("]"):
            sec = s
            continue
        if s.startswith("CONVERGED="):
            out["converged"] = s.split()[0].split("=")[1] == "1"
        elif sec == "[U]":
            p = s.split()
            if len(p) == 3:
                out["u"][(int(p[0]), int(p[1]))] = float(p[2])
        elif sec == "[BEAM]":
            p = s.split()
            if len(p) == 8:
                out["beam"][(int(p[0]), int(p[1]))] = [float(x) for x in p[2:]]
    return out


def close(a: float, b: float, rel: float = 1e-6, abs_: float = 1e-8) -> bool:
    return math.isclose(a, b, rel_tol=rel, abs_tol=abs_)


def arc(k: float, L: float) -> tuple[float, float]:
    th = k * L
    return math.sin(th) / k - L, (1.0 - math.cos(th)) / k


def main() -> int:
    doc = json.loads((REF / "curvature_cr_3d.json").read_text(encoding="utf-8"))
    data: dict[str, dict] = {}
    for name, want in doc["frozen_sha256"].items():
        p = REF / name
        check(f"冻结证据存在：{name}", p.exists())
        if not p.exists():
            continue
        check(f"冻结哈希未漂移：{name}", sha256(p) == want)
        data[p.stem] = parse(p.read_text(encoding="utf-8"))

    for stem, d in data.items():
        check(f"{stem} 收敛", d["converged"])

    # 大转角圆弧锚点：10 单元离散逼近，平动容差 5e-3（单三次单元不能精确复现圆弧）
    a = data.get("ccr01_free_k0", {})
    ux, uy = arc(0.05, 10.0)
    check("ccr01 自由端 UX ≈ sin(κL)/κ − L（10 单元）",
          close(a.get("u", {}).get((11, 1), 0.0), ux, 5e-3))
    check("ccr01 自由端 UY ≈ (1−cos(κL))/κ（10 单元）",
          close(a.get("u", {}).get((11, 2), 0.0), uy, 5e-3))
    check("ccr01 自由端 ROTZ = κL",
          close(a.get("u", {}).get((11, 6), 0.0), 0.5, 1e-9))

    b = data.get("ccr02_free_k0_chi", {})
    check("χφ 消去：自由弯曲两工况位移一致",
          all(close(a.get("u", {}).get((11, d), 0.0),
                    b.get("u", {}).get((11, d), 0.0), 1e-9, 1e-10)
              for d in (1, 2, 6)))
    c = data.get("ccr03_moment_k0_chi", {})
    check("端弯矩 χφ 折减：θ=κ0L+M·L/(Eeff·Iz)=0.3",
          close(c.get("u", {}).get((11, 6), 0.0), 0.3, 1e-5, 1e-7))

    z = data.get("ccr05_base", {})
    vals = list(z.get("u", {}).values()) + [v for x in z.get("beam", {}).values() for v in x]
    check("κ0=0 零污染：位移与内力全零",
          bool(vals) and all(abs(v) < 1e-10 for v in vals))

    # 与 CB3D24 归档 ANSYS BEAM4 小转角位移对拍（如实标注单元差异）
    disp = (HERE / "cases" / "CB3D24_unstressed_curvature"
            / "cb3d24_curvature_ansys_disp.csv")
    small = data.get("ccr04_small_k0", {})
    if disp.exists():
        rows = [ln.split() for ln in disp.read_text(encoding="utf-8").splitlines() if ln.strip()]
        n2 = next((r for r in rows if abs(float(r[0]) - 2.0) < 1e-9), None)
        check("CB3D24 ANSYS 位移行可读", n2 is not None and len(n2) >= 7)
        if n2:
            check("小转角共转 UY 与 ANSYS BEAM4 一致（rtol 2e-4）",
                  close(small.get("u", {}).get((2, 2), 0.0), float(n2[2]), 2e-4, 1e-9))
            check("小转角共转 ROTZ 与 ANSYS BEAM4 一致",
                  close(small.get("u", {}).get((2, 6), 0.0), float(n2[6]), 1e-9, 1e-10))
    else:
        check("CB3D24 ANSYS 位移归档存在", False)

    rep = (HERE / "cases" / "CB3D24_unstressed_curvature" / "compare_report.txt")
    if rep.exists():
        t = rep.read_text(encoding="utf-8")
        check("CB3D24 判定 PASS", "总判定: PASS" in t)
        check("声明 B5 仍 P", "B5 仍 P" in t)

    cr26 = (HERE / "cases" / "CB3D26_curvature_cr" / "compare_report.txt")
    if cr26.exists():
        t = cr26.read_text(encoding="utf-8")
        check("CB3D26 ANSYS NLGEOM 对拍 PASS", "总判定: PASS" in t)
        check("CB3D26 0 error / 0 warning", "errors=0 warnings=0" in t)
        check("CB3D26 不把全局恒向力矩冒充随动初弯矩",
              "全局恒向力矩" in t and "不把 ANSYS 全局恒向力矩冒充" in t)
    else:
        check("CB3D26 对拍归档存在", False)

    hpp = read_fem_headers(FE)
    check("内核 CRElemData 有 k0y/k0z", "double k0y = 0.0, k0z = 0.0;" in hpp)
    check("内核共转局部力加 κ0 固端矩", "ed.Eeff * ed.Iz * ed.k0z" in hpp)
    check("κ0 + 材料非线性显式拒绝", "无应力曲率 K0 与材料非线性纤维梁组合" in hpp)
    cm = (FE / "CMakeLists.txt").read_text(encoding="utf-8")
    check("第 45 项 CTest 已注册", "curvature_cr_3d_benchmark" in cm)

    matrix = (HERE / "能力边界矩阵.md").read_text(encoding="utf-8")
    check("能力矩阵 B5 仍 3D=P", "成桥态无应力曲率（B5，FEM 自洽） | N | P |" in matrix)

    ok = sum(1 for a, _ in R if a)
    for passed, name in R:
        if not passed:
            print("  FAIL  " + name)
    print("\n" + "=" * 62)
    print(f"  {ok}/{len(R)} 通过")
    return 0 if ok == len(R) else 1


if __name__ == "__main__":
    raise SystemExit(main())
