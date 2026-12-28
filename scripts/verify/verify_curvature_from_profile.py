#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""阶段 B2a 守卫：制造线形反算 κ0（设计辅助层，纯离线、零内核改动）。

锁住：
* 抛物线 y=κx²/2 的 y''=κ 闭式锚点（不等距采样也精确）；
* sign 翻转、EI 只算 M0 不参与反算、radius 多点点拟合抑噪；
* 负例：点数不足/x 不递增/EI 非正/单元区间非法/单元数不符；
* 深拷贝写回不就地改入参、默认零污染（未调用时 k0 全 0）；
* 报告文本同源（只列派生记录，不是第二套数据源）。
"""
from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
if str(_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_ROOT))
del _sys, _Path, _ROOT
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

from curvature_from_profile import (  # noqa: E402
    DEFAULT_SIGN, apply_curve_to_model, curvature_from_profile,
    profile_report_text,
)
from model_spec_3d import (  # noqa: E402
    Element3D, ElemTypeDef3D, Material3D, ModelSpec3D, Node3D, RealConst3D,
)

_total = 0
_failed: list[str] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    global _total
    _total += 1
    if not ok:
        _failed.append(name)
        print("FAIL [{}] {}".format(name, detail))
    else:
        print("ok   [{}]".format(name))


# ---------------------------------------------------------------- 闭式锚点
print("\n[1] 闭式锚点：抛物线 y=κx²/2 -> y''=κ")
kappa = 4e-4
xs = [0.0, 5.0, 10.0, 15.0, 20.0]
ys = [0.5 * kappa * x * x for x in xs]
nodes = [(0.0, 10.0), (10.0, 20.0)]
cv = curvature_from_profile(xs, ys, elem_nodes=nodes, EI=3.45e10)
check("默认 sign=-1", DEFAULT_SIGN == -1.0)
check("y''=κ 逐单元精确", all(abs(r["kappa_ydd"] - kappa) < 1e-12
                             for r in cv["rows"]),
      str([r["kappa_ydd"] for r in cv["rows"]]))
check("κ0=sign·y''", all(abs(r["k0"] + kappa) < 1e-12 for r in cv["rows"]))
check("EI 只算 M0=EI·κ0",
      all(abs(r["M0"] - 3.45e10 * r["k0"]) < 1e-2 for r in cv["rows"]))
check("单元中点正确", [r["x_mid"] for r in cv["rows"]] == [5.0, 15.0])
check("口径自述含一阶近似", "一阶近似" in cv["note"] and "不进求解" in cv["note"])

# 不等距采样同样精确
xs2 = [0.0, 3.0, 8.0, 14.0, 20.0]
ys2 = [0.5 * kappa * x * x for x in xs2]
cv2 = curvature_from_profile(xs2, ys2, elem_nodes=nodes)
check("不等距采样精确", all(abs(r["kappa_ydd"] - kappa) < 1e-10
                        for r in cv2["rows"]),
      str([r["kappa_ydd"] for r in cv2["rows"]]))

# sign 翻转
cvp = curvature_from_profile(xs, ys, elem_nodes=nodes, sign=+1)
check("sign=+1 翻转 κ0", all(abs(r["k0"] - kappa) < 1e-12 for r in cvp["rows"]))

# radius 多点拟合：抛物线仍精确
cv5 = curvature_from_profile(xs, ys, elem_nodes=nodes, radius=2)
check("radius=2 抛物线仍精确", all(abs(r["kappa_ydd"] - kappa) < 1e-12
                               for r in cv5["rows"]))

# 逐单元 EI
cvE = curvature_from_profile(xs, ys, elem_nodes=nodes, EI=[1e10, 2e10])
check("逐单元 EI 分别进 M0",
      abs(cvE["rows"][0]["M0"] - 1e10 * cvE["rows"][0]["k0"]) < 1e-2
      and abs(cvE["rows"][1]["M0"] - 2e10 * cvE["rows"][1]["k0"]) < 1e-2)

# 无 EI 不出 M0
cv0 = curvature_from_profile(xs, ys, elem_nodes=nodes)
check("无 EI 时无 M0 列", all("M0" not in r for r in cv0["rows"]))

# ---------------------------------------------------------------- 负例
print("\n[2] 负例拒绝")
def rejects(name: str, fn) -> None:
    try:
        fn()
        check(name, False, "未抛异常")
    except ValueError:
        check(name, True)


rejects("点数不足拒绝",
        lambda: curvature_from_profile([0, 1], [0, 1], elem_nodes=nodes))
rejects("xs 不递增拒绝",
        lambda: curvature_from_profile([0, 2, 1], [0, 4, 1], elem_nodes=nodes))
rejects("xs/ys 长度不等拒绝",
        lambda: curvature_from_profile([0, 1, 2], [0, 1], elem_nodes=nodes))
rejects("sign=0 拒绝",
        lambda: curvature_from_profile(xs, ys, elem_nodes=nodes, sign=0))
rejects("radius=0 拒绝",
        lambda: curvature_from_profile(xs, ys, elem_nodes=nodes, radius=0))
rejects("EI 非正拒绝",
        lambda: curvature_from_profile(xs, ys, elem_nodes=nodes, EI=0))
rejects("EI 长度不符拒绝",
        lambda: curvature_from_profile(xs, ys, elem_nodes=nodes, EI=[1e10]))
rejects("单元区间非法拒绝",
        lambda: curvature_from_profile(xs, ys, elem_nodes=[(10.0, 5.0)]))
rejects("空 elem_nodes 拒绝",
        lambda: curvature_from_profile(xs, ys, elem_nodes=[]))

# ---------------------------------------------------------------- 写回模型
print("\n[3] 写回深拷贝 / 默认零污染")
m = ModelSpec3D(
    nodes=[Node3D(id=1, x=0, y=0, z=0), Node3D(id=2, x=10, y=0, z=0),
           Node3D(id=3, x=20, y=0, z=0)],
    materials=[Material3D(id=1, E=3.45e10, dens=2500.0, grade="C50")],
    reals=[RealConst3D(id=1, A=1.0, IY=0.1, IZ=0.1, J=0.1, G=1.4e10)],
    etypes=[ElemTypeDef3D(id=1, kind="BEAM", mat=1, real=1)],
    elements=[Element3D(id=1, etype=1, n1=1, n2=2),
              Element3D(id=2, etype=1, n1=2, n2=3)],
)
check("默认 k0z=0（零污染）", all(e.k0z == 0.0 for e in m.elements))
m2 = apply_curve_to_model(m, cv)
check("写回不改入参", all(e.k0z == 0.0 for e in m.elements))
check("写回深拷贝生效", all(abs(e.k0z + kappa) < 1e-12 for e in m2.elements),
      str([e.k0z for e in m2.elements]))
cv3 = curvature_from_profile(xs, ys, elem_nodes=[(0, 10), (10, 20), (20, 30)])
try:
    apply_curve_to_model(m, cv3)
    check("单元数不符拒绝", False, "未抛异常")
except ValueError:
    check("单元数不符拒绝", True)

# 换轴字段
m3 = apply_curve_to_model(m, cv, field="k0y")
check("可显式换轴写 k0y", abs(m3.elements[0].k0y + kappa) < 1e-12
      and m3.elements[0].k0z == 0.0)

# ---------------------------------------------------------------- 报告同源
print("\n[4] 报告文本同源")
txt = profile_report_text(cv)
check("报告含口径与符号", "κ0 = -1" in txt and "设计辅助层" in txt)
check("报告逐单元行数一致",
      sum(1 for ln in txt.splitlines() if ln.strip()[:1].isdigit()) == len(cv["rows"]))
check("报告含 M0 列", "M0(N·m)" in txt)
txt0 = profile_report_text(cv0)
check("无 EI 报告无 M0 列", "M0(N·m)" not in txt0)

print("\n" + "=" * 72)
print("verify_curvature_from_profile: {}/{} PASS".format(
    _total - len(_failed), _total))
if _failed:
    print("失败: " + ", ".join(_failed))
    raise SystemExit(1)
