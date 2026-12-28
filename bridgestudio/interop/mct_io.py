"""mct_io.py —— MIDAS Civil ``.mct`` 双向互导（导出 + 导入）。

为什么需要这个模块
------------------
``export_formats.py`` 里已经有 ``write_midas_file``，但它只做了半边，而且是
按「文件生成了」验收的。实测三个缺陷，都属于「打开不报错、结果不对」这一类：

1. **荷载一条都没写出去**。梁格的 141 条阶段荷载全丢，导出的 MIDAS 模型是
   「有刚度、有支座、零荷载」——求解得到全零位移，而文件完全合法。
   根因是代码只读 ``model.loads``，而三维内核的荷载**只挂在阶段上**
   （``solveModel3DStages`` 忽略 ``m.loads``，见 ``model_spec_3d`` 文档）。
2. **材料行错位**。MIDAS 的 ``*MATERIAL`` 头是 10 个字段
   ``iMAT, TYPE, MNAME, SPHEAT, HEATCO, PLAST, TUNIT, bMASS, DAMPRATIO, [DATA1]``，
   用户材料的 ``[DATA1]`` 再从 ``2, ELAST, POISN, THERMAL, DEN, MASS`` 接着写。
   旧代码把 ``2`` 放进了 PLAST 位、把 E 放进了 TUNIT 位——于是 E 变成「温度
   单位」、泊松比变成「是否用质量密度」。文件仍能读进去，E 取默认值。
3. **荷载工况段整个缺失**（``*STLDCASE`` / ``*USE-STLD`` / ``*CONLOAD``）。
   MIDAS 没有工况就等于没有荷载，即使 ``*CONLOAD`` 写了也不生效。

导入侧要小心的四件事（都是"合法但算错"）
------------------------------------------
1. **单位**。``*UNIT`` 可以是 ``N, MM`` / ``KN, M`` / ``KGF, CM``。坐标差 1000 倍
   的桥，几何一看就知道不对；但 ``I`` 差 1e12、``E`` 差 1e6，算出来的位移可能
   只差几倍，看着"像那么回事"。全部换算集中在本模块的 ``_UNITS`` 一处。
2. **重度和质量密度**。MIDAS 的 ``DEN`` 是**容重**（N/m³），``ModelSpec3D`` 存的是
   **质量密度**（kg/m³）。差一个 g，模态与自重全错。反算用文件里
   ``*STRUCTYPE`` 给的重力加速度，不是硬编码 9.8。
3. **截面来源**。``*SECTION`` 的 ``DBUSER``（截面库）只给「H 形、2 号、0.7 m」
   这类参数，拿不到 ``A / Iyy / Izz / Ixx``，必须查数据库。本程序不查库，
   所以这类截面**报错并跳过**，而不是猜一个——猜出来的刚度没人能发现。
4. **β 角**。MIDAS 梁单元第 7 个字段 ``ANGLE`` 是截面绕单元轴的转角。本程序的
   局部轴由全局 z 投影唯一确定，表示不了 β：β≠0 的单元，横向弯曲方向可能与
   MIDAS 不同。逐条告警，不静默。

映射表
------
    单元   BEAM→BEAM    TRUSS→TRUSS   TENSTR→CABLE
    惯矩   Iyy→IY       Izz→IZ        Ixx→J        （按「绕哪根轴」，同名）
    材料   ELAST→E      POISN→G=E/2(1+ν)            DEN/g→dens
    约束   "111100" → 自由度 1..4 的闭区间
    刚接   *RIGIDLINK ↔ *CE 主从刚体约束（含 θ×r 力臂；导入保留仅内存
           来源元数据，导出校验 CE/坐标仍一致后回写 *RIGIDLINK）
    释放   *FRAME-RLS → *RELEASE（局部 N/VY/VZ/T/MY/MZ 全释放）
    弹性   *ELASTICLINK GEN/RIGID ↔ SPRING / 等自由度 *CE；TENS/COMP 单向连接
           仅保留内存元数据并由 solver_3d 活动集迭代（导入保留来源，导出校验后
           按原类型/R_SD/组名/iLINK 回写；单位分平动/转动）
    弹簧   *SPRING LINEAR → *BOUNDARY K= 接地弹性支承（分平动/转动单位）
    刚域   *OFFSET ↔ 偏移端节点 + 刚体 *CE（导入保留仅内存来源，导出校验一致后
           还原原始节点/端点并回写 *OFFSET）
    质量   *NODALMASS → MASS 离散单元（平动 kg / 转动 kg·m²，随单位换算）
    阶段   *GROUP/*LOAD-GROUP/*STAGE → Stage3D（线性非时变子集：
           AELEM/DELEM、ABNDR/DBNDR、ALOAD/DLOAD；组合截面与时变控制
           等不可表达语义显式进入 losses）
    阶段写 多阶段线性非时变子集 → *GROUP/*BNDR-GROUP/*LOAD-GROUP/*STLDCASE/*STAGE
           （每阶段增量荷载组、AELEM/DELEM、ABNDR/DBNDR；不支持的特征回退静态汇总）
    回写   MASS → *NODALMASS；来源标记的 ELNK GEN/RIGID/TENS/COMP 按原行回写
           *ELASTICLINK，其余普通 SPRING 汇总为 GEN（离散单元不进 *ELEMENT；
           任意 CE 显式 warning）
    梁载   *BEAMLOAD UNILOAD ↔ ElemLoad3D / Stage3D.elem_loads
           （保留原生上下文以扣固端力；静态导出汇总为 *BEAMLOAD）
    钢束   *TDN-PROPERTY/*TDN-PROFILE（STRAIGHT、3D、共线 SPLINE）→ TendonDef；
           *TDN-PRESTRESS（两端相等 STRESS/FORCE）→ Stage3D.prestress 等效荷载
    钢束写 STRAIGHT POLYLINE TendonDef + 单阶段 Prestress3D ↔ *TDN-PROPERTY/
           *TDN-PROFILE/*TDN-PRESTRESS（无匹配腱材补 MCT 腱材；不支持项 warning）
    支座位移 *SPDISP ↔ Boundary3D.value（GCS；平动按长度单位、转动保持 rad）

与 ``export_formats`` 的分工：那边管「三种格式共用的字段搬运」，这边管
「MCT 特有的格式与语义」——``write_midas_file`` 现在只是一层转发。

拆分说明（2026-12-28）
------------------
本文件已按「导出 / 导入」两段拆分为 mct_io_export.py 与
mct_io_import.py，共享常量与小工具在 mct_io_common.py；本模块是
**聚合层**：re-export 三段全部公开名与私有名（``dir()`` 补齐），
对外 API（``__all__``）与私有名一字不变，调用方零改动。
"""

from __future__ import annotations

import sys as _sys
from pathlib import Path as _Path
_BS_ROOT = _Path(__file__).resolve().parents[2]
if str(_BS_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_BS_ROOT))
del _sys, _Path, _BS_ROOT

import sys
from pathlib import Path

from mct_io_common import GRAVITY
from mct_io_export import write_mct, write_mct_from_canonical
from mct_io_import import (MctImport, align_vertical_axes, read_mct,
                           read_mct_file, read_mct_text,
                           vertical_beam_elements)
import mct_io_common as _common
import mct_io_export as _exp
import mct_io_import as _imp

for _m in (_common, _exp, _imp):
    for _k in dir(_m):
        if _k.startswith('__') and _k.endswith('__'):
            continue
        if _k not in globals():
            globals()[_k] = getattr(_m, _k)

__all__ = [
    "GRAVITY", "MctImport", "write_mct", "write_mct_from_canonical",
    "read_mct", "read_mct_file", "read_mct_text",
    "align_vertical_axes", "vertical_beam_elements",
]

del _m, _k, _common, _exp, _imp

# ================================================================ CLI
def main(argv: list[str] | None = None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    if not argv or argv[0] in ("-h", "--help"):
        print("mct_io —— MIDAS Civil .mct 双向互导")
        print("用法：")
        print("  python mct_io.py import <in.mct> [out.dat]   导入，可选写出 .dat")
        print("  python mct_io.py export grillage|cable [out.mct]")
        return 0

    cmd = argv[0]
    if cmd == "import":
        if len(argv) < 2:
            print("缺少 .mct 路径")
            return 2
        imp = read_mct_file(argv[1])
        sm = imp.summary()
        print(f"节点 {sm['nodes']}  单元 {sm['elements']}  材料 {sm['materials']}  "
              f"截面 {sm['reals']}  约束 {sm['boundaries']}  节点力 {sm['loads']}")
        print(f"单位 {sm['unit']}  竖向合力 {sm['load_sum_z'] / 1e3:,.1f} kN")
        if sm.get("stages", 0) > 1 or sm.get("stage_elem_loads", 0):
            print(f"施工阶段 {sm['stages']}  阶段节点力 {sm.get('stage_loads', 0)}  "
                  f"阶段单元荷载 {sm.get('stage_elem_loads', 0)}")
        for tag, items in (("错误", imp.errors), ("告警", imp.warnings),
                           ("未还原", imp.losses)):
            for one in items:
                print(f"  [{tag}] {one}")
        if not imp.ok:
            return 1
        if len(argv) >= 3:
            try:
                dat_text = imp.model.to_dat()
            except ValueError as exc:
                print(f"不能写出线性 .dat：{exc}")
                return 1
            Path(argv[2]).parent.mkdir(parents=True, exist_ok=True)
            Path(argv[2]).write_text(dat_text, encoding="utf-8")
            print(f"已写出 {argv[2]}")
        return 0

    if cmd == "export":
        kind = argv[1] if len(argv) > 1 else "grillage"
        out = Path(argv[2] if len(argv) > 2 else f"out/{kind}.mct")
        if kind.startswith("cable"):
            from cable_stayed_3d import build_cable_stayed_3d
            model, _info = build_cable_stayed_3d()
        else:
            from grillage_3d import build_box_grillage_3d
            model = build_box_grillage_3d(staged=True, lane_code="JTG_D60")
        warns = write_mct(model, out)
        print(f"已写出 {out}（{out.stat().st_size / 1024:.0f} KB）")
        for w in warns:
            print(f"  · {w}")
        return 0

    print(f"未知子命令 {cmd!r}")
    return 2


if __name__ == "__main__":
    sys.exit(main())
