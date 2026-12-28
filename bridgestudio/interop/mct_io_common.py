"""mct_io_common.py —— MCT 双向互导的共享常量与小工具。

2026-12-28 自 mct_io.py 拆出（内容逐行未改）。单位换算
（_FORCE_TO_N/_LEN_TO_M）、单元类型映射（_KIND_*）、段级处置表
（_BENIGN/_LOSSY）、数值格式化（_num/_f）与 GRAVITY。
"""

from __future__ import annotations

import sys as _sys
from pathlib import Path as _Path
_BS_ROOT = _Path(__file__).resolve().parents[2]
if str(_BS_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_BS_ROOT))
del _sys, _Path, _BS_ROOT

import math
from typing import Any

#: 默认重力加速度。写文件与读文件都用这一个，往返才严格可逆。
GRAVITY = 9.806

#: ``*UNIT`` 第一字段（力的单位）→ 牛。
_FORCE_TO_N = {"N": 1.0, "KN": 1e3, "KGF": 9.80665, "TONF": 9.80665e3,
               "LBF": 4.4482216153, "KIP": 4.4482216153e3}
#: ``*UNIT`` 第二字段（长度单位）→ 米。
_LEN_TO_M = {"MM": 1e-3, "CM": 1e-2, "M": 1.0, "IN": 0.0254, "FT": 0.3048}

#: MIDAS 单元类型 → ModelSpec3D 的 kind。其余（PLATE/SOLID/RIGID…）不支持。
_KIND_FROM_MIDAS = {"BEAM": "BEAM", "TRUSS": "TRUSS", "TENSTR": "CABLE"}
#: canonical 的 kind → MIDAS 单元类型。键是 ``to_canonical`` 的词表
#: （BEAM3D/TRUSS3D/CABLE3D），不是 ModelSpec3D 的 kind——两套词表混用会让
#: 索被写成梁：文件仍是合法 MCT，只是整座斜拉桥的索变成了可压可弯的梁。
_KIND_TO_MIDAS = {"BEAM3D": "BEAM", "TRUSS3D": "TRUSS", "CABLE3D": "TENSTR",
                  # 兼容直接传 ModelSpec3D 词表的情形
                  "BEAM": "BEAM", "BEAM7": "BEAM", "TRUSS": "TRUSS",
                  "CABLE": "TENSTR"}

#: ``*SECTION`` 的已知类型。遇到不认识的类型说明跳行跳错了，要停下。
_SEC_TYPES = {"VALUE", "DBUSER", "DB", "PSC", "SRC", "COMBINED", "TAPERED",
              "COMPOSITE-B", "COMPOSITE-T", "CONSTRUCT", "USER"}

#: 读到不需要搬运、也不值得告警的段。
_BENIGN = {
    "VERSION", "UNIT", "STRUCTYPE", "ENDDATA", "STLDCASE", "USE-STLD",
    "GROUP", "BNDR-GROUP", "LOAD-GROUP", "STAGE",
    "MATL-COLOR", "SECT-COLOR", "VIEW", "POST-SETTING",
    "NODE", "ELEMENT", "MATERIAL", "SECTION", "CONSTRAINT", "CONLOAD",
    "SELFWEIGHT", "SECT-PSCVALUE",
    # RIGIDLINK 由 _parse_rigidlinks 消费（→ *CE，几何力臂由节点坐标计算）。
    "RIGIDLINK",
    # FRAME-RLS 由 _parse_frame_releases 消费（→ *RELEASE，仅 BEAM 全释放）。
    "FRAME-RLS",
    # ELASTICLINK 由 _parse_elasticlinks 消费（→ SPRING / 刚性 CE）。
    "ELASTICLINK",
    # SPRING 点弹簧由 _parse_springs 消费（→ 弹性 *BOUNDARY）。
    "SPRING",
    # OFFSET 梁端刚域由 _parse_offsets 消费（→ 新端点节点 + 刚体 CE）。
    "OFFSET",
    # NODALMASS 节点质量由 _parse_nodal_masses 消费（→ MASS 离散单元）。
    "NODALMASS",
    # SYSTEMPER / ELTEMPER / THERGRAD 由温度荷载解析消费。
    "SYSTEMPER", "ELTEMPER", "THERGRAD",
    # BEAMLOAD 由 _parse_loads 消费（→ ElemLoad3D → 折算成等效节点力）。
    # 之前从 _LOSSY 移出后忘了登记在这里，导致 losses 里出现
    # 「未识别的段 *BEAMLOAD 已跳过」的**误报**：荷载其实已经进模型了，
    # 但告警会让人以为整段丢了。凡是 _parse_* 消费掉的段都必须列入本集合。
    "BEAMLOAD",
    # SPDISP 由 _parse_mct_spdisp 消费（→ Boundary3D.value）。
    "SPDISP",
    # TDN-PROPERTY / TDN-PROFILE / TDN-PRESTRESS 由 _parse_mct_tendons 消费。
    "TDN-PROPERTY", "TDN-PROFILE", "TDN-PRESTRESS",
}

#: 能识别但**搬不动**的段 → 一句话说清丢了什么。
_LOSSY = {
    "BEAMLOAD-COM": "梁单元组合荷载未还原",
    "STAGEANAL": "施工阶段分析设置未还原",
    "STAGE-CTRL": "施工阶段分析控制未还原；当前按线性、非时变阶段导入，"
                  "不还原几何非线性、徐变/收缩、龄期模量或阶段内增量步选项",
    "ANAL-CTRL": "一般分析迭代控制未还原（自动转动约束与非线性迭代参数不导入）",
    "CPOSECT4CS": "施工阶段组合截面形成未还原：各阶段沿用同一截面刚度，"
                  "不还原 Part 随阶段参与或退出组合截面",
    "MOVLOAD": "移动荷载（车道）未还原：本程序的车道需按 LANE_3D 重建",
    "MVLOAD": "移动荷载（车道）未还原：本程序的车道需按 LANE_3D 重建",
    "PRESTRESS": "预应力钢束未还原",
    "NODALELASTIC": "节点弹性支承未还原",
    "NDTEMPER": "节点温度荷载未还原（FEM 3D 只支持均匀/逐单元温度）",
    "BSTEMPER": "梁截面多点温度分布未还原（FEM 3D 仅支持上下缘线性梯度）",
    "TEMP": "温度荷载未还原",
    "TEMPERATURE": "温度荷载未还原",
    "STLDCASE-STAGE": "施工阶段荷载工况未还原",
    "LOCALAXIS": "节点局部坐标系未还原（NCS 边界、强制位移与结果方向可能不一致）",
}


def _num(v: Any) -> str:
    """MCT 数值：10 位有效数字，-0.0 洗成 0。"""
    try:
        x = float(v)
    except (TypeError, ValueError):
        return "0"
    if x == 0.0:
        return "0"
    if not math.isfinite(x):
        raise ValueError(f"数值非法（nan/inf）：{v!r}")
    return f"{x:.10g}"


def _f(tok: str, default: float = 0.0) -> float:
    """宽松解析一个数值字段（MCT 里空格/空字段很常见）。"""
    t = (tok or "").strip()
    if not t:
        return default
    try:
        return float(t)
    except ValueError:
        return default


