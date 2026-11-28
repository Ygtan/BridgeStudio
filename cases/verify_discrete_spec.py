#!/usr/bin/env python3
"""discrete_spec.DiscreteModel 前处理守卫：数据模型 / 导出 / 校验 / 端到端对拍。

覆盖：
  1. 合法模型 validate 通过；三类负例（两端点同/CE 引用缺失节点/变速比绑定缺失）显式报错。
  2. to_dat 导出 3D .dat（4 列节点 + *EN 离散单元 SK= 后缀 + *CE 约束方程）。
  3. to_cfg 导出动力配置（VARRATIO + VR_* 变速比参数）。
  4. 端到端：复刻 aod-2026 跑 inerter_td_probe，位移时程对拍 ANSYS max|Δu|=4.984e-11 m。
"""
from __future__ import annotations

import subprocess
import sys
import tempfile
from pathlib import Path

_BRIDGESTUDIO = Path(__file__).resolve().parent.parent
if str(_BRIDGESTUDIO) not in sys.path:
    sys.path.insert(0, str(_BRIDGESTUDIO))

from discrete_spec import (  # noqa: E402
    CeDef, CeTerm, DiscreteBoundary, DiscreteElem, DiscreteKind, DiscreteLoad,
    DiscreteModel, DiscreteNode, VarRatio,
)

_PASS = 0
_FAIL = 0


def check(name: str, cond: bool, detail: str = "") -> None:
    global _PASS, _FAIL
    if cond:
        _PASS += 1
        print(f"  PASS  {name}")
    else:
        _FAIL += 1
        print(f"  FAIL  {name}  {detail}")


def aod2026_model() -> DiscreteModel:
    """复刻 aod-2026 的多变速比离散机构（与 gen_fem_aod2026.py 同参数）。"""
    return DiscreteModel(
        title="fem_aod2026",
        nodes=[DiscreteNode(id=0), DiscreteNode(id=1, x=1),
               DiscreteNode(id=3, x=1), DiscreteNode(id=11, x=1),
               DiscreteNode(id=101, x=1)],
        elements=[
            DiscreteElem(id=1, kind=DiscreteKind.SPRING, n1=0, n2=1,
                         param=1e5, dof=1),
            DiscreteElem(id=2, kind=DiscreteKind.SPRING, n1=0, n2=11,
                         param=1e3, dof=1),
            DiscreteElem(id=3, kind=DiscreteKind.MASS, n1=1, param=1000, dof=1),
            DiscreteElem(id=4, kind=DiscreteKind.MASS, n1=3, param=50, dof=1),
            DiscreteElem(id=5, kind=DiscreteKind.DAMP, n1=0, n2=101,
                         param=400, dof=1),
        ],
        ces=[
            CeDef(id=1, constant=0.0, terms=[
                CeTerm(node=1, dof=1, coef=3.0), CeTerm(node=3, dof=1, coef=-1.0)]),
            CeDef(id=2, constant=0.0, terms=[
                CeTerm(node=1, dof=1, coef=3.0), CeTerm(node=11, dof=1, coef=-1.0)]),
            CeDef(id=3, constant=0.0, terms=[
                CeTerm(node=1, dof=1, coef=2.0), CeTerm(node=101, dof=1, coef=-1.0)]),
        ],
        var_ratios=[VarRatio(ce_id=1, term_index=0, master_node=1, master_dof=1,
                             base=1.0, points=[(0.05, 3.0), (0.2, 5.0)])],
        boundaries=[DiscreteBoundary(node=0, dofs="1-6"),
                    DiscreteBoundary(node=1, dofs="2-6"),
                    DiscreteBoundary(node=3, dofs="2-6"),
                    DiscreteBoundary(node=11, dofs="2-6"),
                    DiscreteBoundary(node=101, dofs="2-6")],
        loads=[DiscreteLoad(node=1, dof=1, value=10000.0)],
    )


def test_model_and_validate() -> None:
    print("== 数据模型 + 校验 ==")
    m = aod2026_model()
    check("合法模型 validate 通过", not m.validate_model())

    # 负例 1：弹簧两端点相同
    bad = aod2026_model()
    bad.elements[0].n2 = bad.elements[0].n1
    check("弹簧两端点相同被拒", any("两端节点不能相同" in e for e in bad.validate_model()))

    # 负例 2：CE 引用不存在的节点
    bad = aod2026_model()
    bad.ces[0].terms[0].node = 999
    check("CE 引用缺失节点被拒", any("不存在的节点" in e for e in bad.validate_model()))

    # 负例 3：变速比绑定不存在的 CE
    bad = aod2026_model()
    bad.var_ratios[0].ce_id = 99
    check("变速比绑定缺失 CE 被拒", any("绑定的 CE 99 不存在" in e for e in bad.validate_model()))


def test_dat_export() -> None:
    print("== to_dat 导出 ==")
    m = aod2026_model()
    dat = m.to_dat()
    check("4 列节点（id x y z）", "*NODE\n0 0.000000 0.000000 0.000000" in dat)
    check("离散单元类型 *ET", "1001 SPRING" in dat and "1002 MASS" in dat
          and "1003 DAMP" in dat)
    check("弹簧 SK= 后缀", "*EN,1,0,1 SK=100000 SD=1" in dat)
    check("质量 SM= 后缀", "*EN,3,1,1 SM=1000 SD=1" in dat)
    check("阻尼 SC= 后缀", "*EN,5,0,101 SC=400 SD=1" in dat)
    check("约束方程 *CE", "*CE\n1 0 1 1 3 3 1 -1" in dat)
    check("6 dof 边界", "0 1-6 0" in dat)


def test_cfg_export() -> None:
    print("== to_cfg 导出 ==")
    m = aod2026_model()
    cfg = m.to_cfg(dt=0.02, tend=2.4, cycles=1, cnode=1, cdof=1,
                   beta=0.25250625, gamma=0.505, freq=2.0, hht_alpha=0.0)
    check("VARRATIO 变速比", "VARRATIO=1 VR_CE=0 VR_TERM=0" in cfg)
    check("VR_MASTER/BASE", "VR_MASTER=1:1 VR_BASE=1" in cfg)
    check("VR_DLO/DHI/RLO/RHI", "VR_DLO=0.05 VR_DHI=0.2 VR_RLO=3 VR_RHI=5" in cfg)
    check("FREQ/HHT", "FREQ=2 HHT_ALPHA=0" in cfg)

    # 无变速比时不写 VARRATIO
    m2 = aod2026_model()
    m2.var_ratios = []
    cfg2 = m2.to_cfg(dt=0.01, tend=1.0, cnode=1, cdof=1)
    check("无变速比不写 VARRATIO", "VARRATIO" not in cfg2)


def test_end_to_end() -> None:
    print("== 端到端对拍（aod-2026 vs ANSYS）==")
    probe = Path("D:/AI-work/FEM-Eigen/build/inerter_td_probe.exe")
    if not probe.is_file():
        print("  SKIP  未找到 inerter_td_probe.exe，跳过端到端对拍")
        return
    aod_dir = _BRIDGESTUDIO / "cases" / "aod_2026"
    ans_file = aod_dir / "AOD-OUT.txt"
    if not ans_file.is_file():
        print("  SKIP  未找到 AOD-OUT.txt，跳过端到端对拍")
        return

    m = aod2026_model()
    with tempfile.TemporaryDirectory() as td:
        td = Path(td)
        dat_path = td / "aod.dat"
        cfg_path = td / "aod.cfg"
        csv_path = td / "aod.csv"
        dat_path.write_text(m.to_dat(), encoding="ascii")
        cfg_path.write_text(m.to_cfg(
            dt=0.02, tend=2.4, cycles=1, cnode=1, cdof=1,
            beta=0.25250625, gamma=0.505, freq=2.0, hht_alpha=0.0,
            model_path=str(dat_path)), encoding="ascii")
        r = subprocess.run([str(probe), str(cfg_path), str(csv_path)],
                           capture_output=True, text=True)
        check("探针 exit=0", r.returncode == 0, f"stderr={r.stderr[-200:]}")

        sys.path.insert(0, str(aod_dir))
        from compare_aod2026 import read_fem, read_two_col, aligned_delta  # noqa: E402
        _, fu = read_fem(csv_path)
        ans = read_two_col(ans_file)[:120]
        d = aligned_delta(fu, ans)
        maxdu = max(abs(x) for x in d)
        check("对拍 max|Δu|=4.984e-11 m（机器精度）",
              abs(maxdu - 4.984e-11) < 1e-14, f"maxdu={maxdu:.3e}")


if __name__ == "__main__":
    test_model_and_validate()
    test_dat_export()
    test_cfg_export()
    test_end_to_end()
    print(f"\n结果：{_PASS} PASS, {_FAIL} FAIL")
    sys.exit(1 if _FAIL else 0)
