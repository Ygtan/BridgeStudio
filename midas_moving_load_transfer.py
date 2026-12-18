"""midas_moving_load_transfer.py —— Midas 移动荷载数据口径层（opt-in）。

端点名按 Midas Civil NX 官方 MIDAS API JSON Manual 登记：车辆 ``/db/MVHL``、
线车道 ``/db/LLAN``、车面 ``/db/SLAN`` / ``/db/SLANch``、移动荷载工况
``/db/MVLD`` / ``/db/MVLDtr``、影响面单元 ``/db/SINF``、分析控制 ``/db/MVCT``、
冲击系数 ``/db/DYLA`` / ``/db/IMPF``。**本模块不调用 API、不构造 payload。**

只解析 Midas 用户自定义车辆（中国规范 ``VEH_CN`` 的 Truck/GC 类型）显式轴列
``LOAD_ITEMS``，标准车辆、均布车道荷载、斜交车道与横向优化一律显式拒绝，
不替用户猜规范谱。单位与 ``POINT_DIST`` 口径必须由调用方显式声明。

结果落到 ``influence_surface_2d.SurfaceVehicleCase``；不写 BridgeSpec、不写
`.dat`、不改内核。影响面网格本身仍需调用方提供（解析锚点或外部求解器），
本模块不宣称与 Midas 影响面结果一致。
"""

from __future__ import annotations

import math
from typing import Any, Iterable

from pydantic import BaseModel, Field, field_validator, model_validator

from influence_surface_2d import SurfaceAxle, SurfaceVehicleCase

SCOPE_NOTE = (
    "Midas 移动荷载数据口径层只解析官方端点的车辆/车面/工况字段，"
    "不调用 Midas、不构造 payload、不计算影响面；结果是可 scanning 的"
    "车队工况，来源与单位由调用方显式声明，不能写成已与 Midas 对拍。"
)

# 官方 API Manual 索引页登记的端点（仅登记，不调用）
MOVING_LOAD_ENDPOINTS: dict[str, str] = {
    "/db/MVCD": "Moving Load Code",
    "/db/LLAN": "Traffic Line Lanes",
    "/db/LLANch": "Traffic Line Lanes - China",
    "/db/LLANtr": "Traffic Line Lanes - Transverse",
    "/db/SLAN": "Traffic Surface Lanes",
    "/db/SLANch": "Traffic Surface Lanes - China",
    "/db/SLANop": "Traffic Surface Lanes - Moving Load Optimization",
    "/db/SINF": "Plate Element for Influence Surface",
    "/db/MVHL": "Vehicles（中国规范对象 VEH_CN）",
    "/db/MVHC": "Vehicle Classes",
    "/db/MVLD": "Moving Load Cases",
    "/db/MVLDtr": "Moving Load Cases - Transverse",
    "/db/MVCT": "Moving Load Analysis Control",
    "/db/DYLA": "Dynamic Load Allowance",
    "/db/IMPF": "Additional Impact Factor",
}

_LOAD_UNITS = {"N": 1.0, "kN": 1.0e3}
_LENGTH_UNITS = {"m": 1.0, "cm": 1.0e-2, "mm": 1.0e-3}
_SPACING_MODES = ("next", "previous", "cumulative")


def _unit_factor(unit: str, table: dict[str, float], what: str) -> float:
    key = str(unit).strip()
    if key not in table:
        raise ValueError(f"未知{what}单位 {unit!r}；可用：{', '.join(table)}")
    return table[key]


def _records(payload: Any, root_key: str,
             aliases: Iterable[str] = ()) -> list[dict[str, Any]]:
    """兼容 ``{root: {...}}`` / ``{"Assign": {...}}`` / 裸映射 / 列表。"""
    inner: Any = payload
    if isinstance(inner, dict):
        for key in (root_key, *aliases):
            if key in inner:
                inner = inner[key]
                break
    if isinstance(inner, dict) and "Assign" in inner:
        inner = inner["Assign"]
    if isinstance(inner, dict):
        def _key(t: Any) -> tuple[int, Any]:
            s = str(t)
            return (0, int(s)) if s.lstrip("-").isdigit() else (1, s)
        inner = [inner[k] for k in sorted(inner, key=_key)]
    if not isinstance(inner, list):
        raise ValueError(f"{root_key} payload 结构无法识别")
    out: list[dict[str, Any]] = []
    for r in inner:
        if not isinstance(r, dict):
            raise ValueError(f"{root_key} 记录必须是对象")
        out.append(r)
    return out


def _num(rec: dict[str, Any], key: str, *, required: bool = True,
         default: float = 0.0) -> float:
    if key not in rec:
        if required:
            raise ValueError(f"缺少 Midas 字段 {key!r}")
        return float(default)
    try:
        v = float(rec[key])
    except (TypeError, ValueError) as exc:
        raise ValueError(f"Midas 字段 {key!r} 不是有限数值：{rec[key]!r}") from exc
    if not math.isfinite(v):
        raise ValueError(f"Midas 字段 {key!r} 非有限值")
    return v


def _text(rec: dict[str, Any], key: str) -> str:
    v = rec.get(key)
    if not isinstance(v, str) or not v.strip():
        raise ValueError(f"缺少或非法的 Midas 字段 {key!r}")
    return v.strip()


class MidasAxle(BaseModel):
    load_N: float = Field(gt=0.0)
    offset_m: float = Field(ge=0.0)


class MidasVehicle(BaseModel):
    name: str
    code: int
    load_num: int
    vehicle_type: str
    user_load_type: str
    truck_type: int
    axles: list[MidasAxle] = Field(min_length=1)


class MidasSurfaceLane(BaseModel):
    name: str
    width_m: float = Field(gt=0.0)
    wheel_space_m: float = Field(ge=0.0)
    mv_dir: str
    lane_y_m: float
    node_ids: list[int] = Field(min_length=1)
    span_len_m: list[float] = Field(default_factory=list)

    @field_validator("mv_dir")
    @classmethod
    def _dir(cls, v: str) -> str:
        d = str(v).strip().upper()
        if d not in ("FORWARD", "BACKWARD", "BOTH"):
            raise ValueError(f"Midas MV_DIR 必须是 FORWARD/BACKWARD/BOTH，收到 {v!r}")
        return d


class MidasMovingLoadCase(BaseModel):
    name: str
    vehicle_name: str
    lane_name: str
    scale: float = Field(gt=0.0)
    factors: list[float] = Field(min_length=2)

    @field_validator("factors")
    @classmethod
    def _factors(cls, v: list[float]) -> list[float]:
        if any((not math.isfinite(t)) or t < 0.0 for t in v):
            raise ValueError("车道系数 ITEMS 必须非负有限")
        return v


class MidasInfluenceSurface(BaseModel):
    elem_ids: list[int] = Field(min_length=1)

    @field_validator("elem_ids")
    @classmethod
    def _elems(cls, v: list[int]) -> list[int]:
        if any(int(t) <= 0 for t in v) or len(set(v)) != len(v):
            raise ValueError("SINF ELEM_LISTS 必须是互不重复的正单元号")
        return [int(t) for t in v]


# ------------------------------------------------------------------ 解析


def parse_vehicles(payload: Any, *, load_unit: str = "N",
                   length_unit: str = "m",
                   spacing_mode: str = "next") -> list[MidasVehicle]:
    """解析 ``/db/MVHL`` 中国规范用户自定义车辆轴列。

    ``spacing_mode`` 必须显式给出：``next`` = ``POINT_DIST`` 为到后一轴的距离，
    ``previous`` = 到前一轴的距离，``cumulative`` = 距首轴的累计距离。默认
    ``next`` 仅为最常见 Midas 录入口径；不据此猜测其他来源文件。
    """
    if spacing_mode not in _SPACING_MODES:
        raise ValueError(f"未知 POINT_DIST 口径 {spacing_mode!r}；可用：{', '.join(_SPACING_MODES)}")
    lf = _unit_factor(load_unit, _LOAD_UNITS, "荷载")
    sf = _unit_factor(length_unit, _LENGTH_UNITS, "长度")
    out: list[MidasVehicle] = []
    for rec in _records(payload, "MVHL"):
        name = _text(rec, "VEHICLE_LOAD_NAME")
        code = int(_num(rec, "MVLD_CODE"))
        load_num = int(_num(rec, "VEHICLE_LOAD_NUM"))
        if code != 3:
            raise ValueError(f"车辆 {name!r} 的 MVLD_CODE={code} 不是中国规范(3)")
        if load_num != 2:
            raise ValueError(f"车辆 {name!r} 不是用户自定义车辆(VEHICLE_LOAD_NUM=2)，"
                             "标准车辆的轴列由 Midas 内部生成，不从本层推断")
        user_type = _text(rec, "USER_LOAD_TYPE")
        if user_type != "Truck/Lane":
            raise ValueError(f"车辆 {name!r} 的 USER_LOAD_TYPE={user_type!r} 不是 Truck/Lane")
        veh_cn = rec.get("VEH_CN")
        if not isinstance(veh_cn, dict):
            raise ValueError(f"车辆 {name!r} 缺少 VEH_CN 对象")
        truck_type = int(_num(veh_cn, "TRUCK_TYPE"))
        if truck_type not in (6, 2):
            raise ValueError(f"车辆 {name!r} 的 TRUCK_TYPE={truck_type} 不是"
                             " Truck Load(6)/GC Type Load(2)；均布车道/履带/列车需单独实现")
        items = veh_cn.get("LOAD_ITEMS")
        if not isinstance(items, list) or not items:
            raise ValueError(f"车辆 {name!r} 缺少 LOAD_ITEMS 轴列")
        dists: list[float] = []
        axles: list[MidasAxle] = []
        for i, item in enumerate(items):
            if not isinstance(item, dict):
                raise ValueError(f"车辆 {name!r} 的第 {i} 根轴不是对象")
            load = _num(item, "POINT_LOAD") * lf
            if load <= 0.0:
                raise ValueError(f"车辆 {name!r} 的第 {i} 根轴荷载非正")
            dist = _num(item, "POINT_DIST", required=False, default=0.0) * sf
            if dist < 0.0:
                raise ValueError(f"车辆 {name!r} 的第 {i} 根轴间距为负")
            dists.append(dist)
            axles.append(MidasAxle(load_N=load, offset_m=0.0))
        for i in range(len(axles)):
            if spacing_mode == "next":
                off = sum(dists[:i])
            elif spacing_mode == "previous":
                off = sum(dists[1:i + 1])
            else:
                off = dists[i]
            axles[i] = MidasAxle(load_N=axles[i].load_N, offset_m=off)
        out.append(MidasVehicle(
            name=name, code=code, load_num=load_num,
            vehicle_type=_text(rec, "VEHICLE_TYPE_NAME"),
            user_load_type=user_type, truck_type=truck_type, axles=axles))
    if not out:
        raise ValueError("MVHL payload 没有车辆记录")
    return out


def parse_surface_lanes(payload: Any, *, length_unit: str = "m",
                        allow_optimize: bool = False) -> list[MidasSurfaceLane]:
    """解析 ``/db/SLAN`` / ``/db/SLANch`` 车面；斜交与横向优化默认拒绝。"""
    sf = _unit_factor(length_unit, _LENGTH_UNITS, "长度")
    out: list[MidasSurfaceLane] = []
    for rec in _records(payload, "SLAN", ("SLANCH",)):
        name = _text(rec, "NAME")
        width = _num(rec, "WIDTH") * sf
        if width <= 0.0:
            raise ValueError(f"车面 {name!r} 的 WIDTH 非正")
        if bool(rec.get("bOPTIMIZE", False)) and not allow_optimize:
            raise ValueError(f"车面 {name!r} 启用横向优化(bOPTIMIZE)，本层不支持")
        for key in ("SKEW_START", "SKEW_END"):
            if abs(_num(rec, key, required=False, default=0.0)) > 1e-12:
                raise ValueError(f"车面 {name!r} 的斜交字段 {key} 非零，本层不支持")
        items = rec.get("LANE_ITEMS")
        if not isinstance(items, list) or not items:
            raise ValueError(f"车面 {name!r} 缺少 LANE_ITEMS")
        nodes: list[int] = []
        offsets: list[float] = []
        spans: list[float] = []
        for i, item in enumerate(items):
            if not isinstance(item, dict):
                raise ValueError(f"车面 {name!r} 的第 {i} 个 LANE_ITEM 不是对象")
            node = int(_num(item, "NODE"))
            if node <= 0:
                raise ValueError(f"车面 {name!r} 的 NODE 非正")
            nodes.append(node)
            offsets.append(_num(item, "OFFSET", required=False, default=0.0) * sf)
            spans.append(_num(item, "SPAN_LENGTH", required=False, default=0.0) * sf)
        if max(offsets) - min(offsets) > 1e-9:
            raise ValueError(f"车面 {name!r} 的 OFFSET 沿路径变化，"
                             "本层只支持直线等偏移车道")
        out.append(MidasSurfaceLane(
            name=name, width_m=width,
            wheel_space_m=_num(rec, "WHEEL_SPACE", required=False, default=0.0) * sf,
            mv_dir=_text(rec, "MV_DIR"), lane_y_m=offsets[0],
            node_ids=nodes, span_len_m=spans))
    if not out:
        raise ValueError("SLAN payload 没有车面记录")
    return out


def parse_moving_load_cases(payload: Any) -> list[MidasMovingLoadCase]:
    """解析 ``/db/MVLDtr`` 的工况与车道折减系数（``ITEMS`` 长度 = NUM_LANE+1）。"""
    out: list[MidasMovingLoadCase] = []
    for rec in _records(payload, "MVLDTR", ("MVLDCH", "MVLD")):
        n = int(_num(rec, "NUM_LANE"))
        if n < 1:
            raise ValueError("NUM_LANE 必须为正整数")
        items = rec.get("ITEMS")
        if not isinstance(items, list) or len(items) != n + 1:
            raise ValueError(f"工况 {rec.get('LCNAME')!r} 的 ITEMS 长度"
                             f" {len(items) if isinstance(items, list) else 0}"
                             f" 不等于 NUM_LANE+1={n + 1}")
        factors = [_num({"v": v}, "v") for v in items]
        out.append(MidasMovingLoadCase(
            name=_text(rec, "LCNAME"), vehicle_name=_text(rec, "MVHL_NAME"),
            lane_name=_text(rec, "LLAN_NAME"),
            scale=_num(rec, "SCALEFACTOR"), factors=factors))
    if not out:
        raise ValueError("MVLDtr payload 没有工况记录")
    return out


def parse_influence_surface(payload: Any) -> MidasInfluenceSurface:
    """解析 ``/db/SINF``：只是影响面分析用的单元号列表，不是数值影响面。"""
    recs = _records(payload, "SINF")
    if len(recs) != 1:
        raise ValueError("SINF 只接受一条 ELEM_LISTS 记录")
    elems = recs[0].get("ELEM_LISTS")
    if not isinstance(elems, list) or not elems:
        raise ValueError("SINF 缺少 ELEM_LISTS")
    return MidasInfluenceSurface(elem_ids=[int(e) for e in elems])


# ------------------------------------------------------------------ 构建


def build_surface_case(vehicle: MidasVehicle, lane: MidasSurfaceLane,
                       mcase: MidasMovingLoadCase, *, lane_index: int = 0,
                       direction: str | None = None, step_x_m: float = 0.5,
                       step_y_m: float = 0.5, speed_mps: float = 0.0,
                       split_wheels: bool = True,
                       name: str | None = None,
                       scan_y: bool | None = None) -> SurfaceVehicleCase:
    """把 Midas 车辆×车面×工况映射成可扫描的二维车队工况。

    车道横向折减用 ``ITEMS[lane_index]``；``BOTH`` 方向必须由调用方显式指定
    ``direction``。车道 ``OFFSET`` 是车道中心绝对横向坐标；轴的 ``dy_m``
    保存**相对车辆中心**的轮位，不混入车道中心。轮距非零且 ``split_wheels``
    时把每根轴等分为左右两个轮载（Midas 常见口径），否则轮载位于车辆中心。

    ``scan_y=None`` 时沿用既有口径：``scan_y=split_wheels``；显式布尔值可
    固定或开启横向扫描。开启时扫描车辆中心，范围按车道宽度扣除轮距后对称
    收缩，保证左右轮都在车道条带 ``[lane_y−width/2, lane_y+width/2]`` 内；
    关闭时车辆中心固定在 ``lane_y``。轮距大于车道宽度显式拒绝。
    """
    if vehicle.name != mcase.vehicle_name:
        raise ValueError(f"工况 {mcase.name!r} 引用了不存在的车辆 {mcase.vehicle_name!r}")
    if lane.name != mcase.lane_name:
        raise ValueError(f"工况 {mcase.name!r} 引用了不存在的车面 {mcase.lane_name!r}")
    if not 0 <= lane_index < len(mcase.factors):
        raise ValueError("lane_index 越界")
    scale = mcase.scale * mcase.factors[lane_index]
    if not math.isfinite(scale) or scale <= 0.0:
        raise ValueError(f"工况 {mcase.name!r} 的有效折减系数非正")
    if lane.mv_dir == "BOTH":
        if direction is None:
            raise ValueError("车道 MV_DIR=BOTH，必须显式指定 direction")
    elif direction is not None and direction.upper() != lane.mv_dir:
        raise ValueError(f"显式 direction={direction!r} 与车道 MV_DIR={lane.mv_dir!r} 冲突")
    chosen = (direction.upper() if direction is not None else lane.mv_dir)
    if chosen not in ("FORWARD", "BACKWARD"):
        raise ValueError("direction 必须是 FORWARD/BACKWARD")
    if not math.isfinite(float(lane.width_m)) or lane.width_m <= 0.0:
        raise ValueError(f"车面 WIDTH 必须为正有限数：{lane.width_m!r}")
    wheel_span = (lane.wheel_space_m
                  if split_wheels and lane.wheel_space_m > 0.0 else 0.0)
    if wheel_span > lane.width_m + 1e-12:
        raise ValueError(
            f"轮距 {wheel_span:g} m 大于车面宽度 {lane.width_m:g} m，"
            "轮位会越出车道条带")
    axles: list[SurfaceAxle] = []
    for a in vehicle.axles:
        load = a.load_N * scale
        if split_wheels and lane.wheel_space_m > 0.0:
            half = lane.wheel_space_m / 2.0
            axles.append(SurfaceAxle(load_N=load / 2.0, dx_m=a.offset_m,
                                     dy_m=-half))
            axles.append(SurfaceAxle(load_N=load / 2.0, dx_m=a.offset_m,
                                     dy_m=half))
        else:
            axles.append(SurfaceAxle(load_N=load, dx_m=a.offset_m,
                                     dy_m=0.0))
    center_half = max(0.0, (lane.width_m - wheel_span) / 2.0)
    use_scan_y = bool(split_wheels) if scan_y is None else bool(scan_y)
    return SurfaceVehicleCase(
        name=name or mcase.name, axles=axles,
        step_x_m=step_x_m, step_y_m=step_y_m,
        y_lo_m=lane.lane_y_m - center_half,
        y_hi_m=lane.lane_y_m + center_half,
        y_fixed_m=lane.lane_y_m,
        scan_y=use_scan_y, speed_mps=speed_mps, direction=chosen)


def plate_surface_from_sinf(sinf: MidasInfluenceSurface, plate_spec: Any,
                            response_xy: tuple[float, float],
                            *, kind: str = "w",
                            label: str | None = None) -> Any:
    """把 ``/db/SINF`` 单元号登记与板单元影响面求解关联起来。

    **只做数量一致性校验**：Midas 单元号到本模块规则网格节点没有几何映射，
    调用方须自行保证 ``plate_spec`` 与这些单元对应。返回的 ``InfluenceSurface2D``
    由 `plate_influence_surface` 真算得到，不是 Midas 影响面结果。
    ``kind='w'`` 为竖向挠度；``kind='mx'/'my'`` 为 Kirchhoff 弯矩影响面
    （值可正可负，正号口径见 ``plate_influence_surface``）。
    """
    from plate_influence_surface import plate_influence_surface, plate_moment_influence_surface

    expect = int(plate_spec.nx) * int(plate_spec.ny)
    if len(sinf.elem_ids) != expect:
        raise ValueError(f"SINF 单元数 {len(sinf.elem_ids)} 与板网格 {expect} 不一致；"
                         "本层不做 Midas 单元号→规则网格的几何映射")
    surf = (plate_moment_influence_surface(plate_spec, response_xy, kind, label=label)
            if kind != "w" else
            plate_influence_surface(plate_spec, response_xy, label=label))
    surf.label = label or f"SINF_{len(sinf.elem_ids)}_{surf.label}"
    return surf


def endpoint_names() -> tuple[str, ...]:
    """官方端点白名单（只读登记，不调用）。"""
    return tuple(sorted(MOVING_LOAD_ENDPOINTS))
