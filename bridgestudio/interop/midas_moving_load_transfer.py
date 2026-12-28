"""midas_moving_load_transfer.py —— Midas 移动荷载数据口径层（opt-in）。

端点名按 Midas Civil NX 官方 MIDAS API JSON Manual 登记：车辆 ``/db/MVHL``、
线车道 ``/db/LLAN``、车面 ``/db/SLAN`` / ``/db/SLANch``、移动荷载工况
``/db/MVLD`` / ``/db/MVLDtr``、影响面单元 ``/db/SINF``、分析控制 ``/db/MVCT``、
冲击系数 ``/db/DYLA`` / ``/db/IMPF``。**本模块不调用 API、不构造 payload。**

只解析 Midas 用户自定义车辆（中国规范 ``VEH_CN`` 的 Truck/GC 类型）显式轴列
``LOAD_ITEMS``，标准车辆、均布车道荷载、斜交车道与横向优化一律显式拒绝，
不替用户猜规范谱。单位与 ``POINT_DIST`` 口径必须由调用方显式声明。

结果可落到 ``influence_surface_2d.SurfaceVehicleCase``（3D 实际轮位）或
``vehicle_load_2d.MovingLoadCase2D`` / ``MovingLoadLaneGroup2D``（2D 单车道/
多车道纵向影响线）；都不写 BridgeSpec、不写 `.dat`、不改内核。影响面网格/
影响线本身仍需调用方提供（解析锚点或外部
求解器），本模块不宣称与 Midas 影响面或移动荷载结果一致。
"""

from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_BS_ROOT = _Path(__file__).resolve().parents[2]
if str(_BS_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_BS_ROOT))
del _sys, _Path, _BS_ROOT
import math
from typing import Any, Iterable, Mapping, Sequence

from pydantic import BaseModel, Field, field_validator

from influence_surface_2d import SurfaceAxle, SurfaceVehicleCase
from vehicle_load_2d import (Axle2D, MovingLoadCase2D,
                             MovingLoadLaneGroup2D)

SCOPE_NOTE = (
    "Midas 移动荷载数据口径层只解析官方端点的车辆/车面/工况字段，"
    "不调用 Midas、不构造 payload、不计算影响面或影响线；结果是可扫描的"
    "2D/3D 车队工况，来源与单位由调用方显式声明，不能写成已与 Midas 对拍。"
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


def build_surface_cases(
    vehicle: MidasVehicle, lane: MidasSurfaceLane,
    mcase: MidasMovingLoadCase, *,
    lane_indices: Sequence[int] = (0,),
    lane_centers_y_m: Sequence[float] | None = None,
    layout: str = "independent_group",
    direction: str | None = None,
    expand_both: bool = True,
    step_x_m: float = 0.5,
    step_y_m: float = 0.5,
    speed_mps: float = 0.0,
    split_wheels: bool = True,
    scan_y: bool | None = None,
    name: str | None = None,
) -> list[Any]:
    """把一条 Midas 车辆×车面×工况映射为 3D 实际轮位工况（一个或多个）。

    ``layout``：
      - ``independent_group``：返回 ``SurfaceLaneGroup``，各车道固定横向位置、
        独立取纵向最不利后叠加；
      - ``synchronous_convoy``：返回同一纵向车头基准的并排 ``SurfaceVehicleCase``
        （由 ``surface_load_3d.merge_lane_cases`` 合并）；
      - ``per_lane``：逐车道返回独立 ``SurfaceVehicleCase``（保留原单车道口径）。

    Midas ``SLAN`` 只给车面基准偏移 ``lane_y_m`` 与宽度，**不猜**多车道中心
    布置：``len(lane_indices)>1`` 时必须显式给 ``lane_centers_y_m``（每个中心须
    使左右轮留在车面条带内）。``MV_DIR=BOTH`` 且未给 ``direction`` 时默认按
    ``expand_both=True`` 展开 FORWARD/BACKWARD 两个工况并加后缀，避免静默漏向。
    """
    from surface_load_3d import SurfaceLaneGroup, merge_lane_cases

    lay = str(layout).strip().lower()
    if lay not in ("independent_group", "synchronous_convoy", "per_lane"):
        raise ValueError(
            f"未知 layout={layout!r}；可用：independent_group / "
            "synchronous_convoy / per_lane")
    idxs = [int(i) for i in lane_indices]
    if not idxs:
        raise ValueError("lane_indices 至少需要一个车道系数下标")
    if len(set(idxs)) != len(idxs):
        raise ValueError("lane_indices 不能包含重复下标")
    if any(i < 0 or i >= len(mcase.factors) for i in idxs):
        raise ValueError("lane_indices 越界（须在 0..len(ITEMS)-1 内）")
    if lay in ("independent_group", "synchronous_convoy") and scan_y is True:
        raise ValueError(
            "independent_group / synchronous_convoy 要求每条车道固定横向位置，"
            "scan_y 不能为 True")
    wheel_span = (lane.wheel_space_m
                  if split_wheels and lane.wheel_space_m > 0.0 else 0.0)
    if wheel_span > lane.width_m + 1e-12:
        raise ValueError(
            f"轮距 {wheel_span:g} m 大于车面宽度 {lane.width_m:g} m，"
            "轮位会越出车道条带")
    if lane_centers_y_m is None:
        if len(idxs) > 1:
            raise ValueError(
                "多车道工况必须显式给 lane_centers_y_m（Midas SLAN 只有车面"
                "基准偏移与宽度，本层不猜车道中心布置）")
        centers = [float(lane.lane_y_m)]
    else:
        centers = [float(c) for c in lane_centers_y_m]
        if len(centers) != len(idxs):
            raise ValueError("lane_centers_y_m 数量必须与 lane_indices 一致")
        if any(not math.isfinite(c) for c in centers):
            raise ValueError("lane_centers_y_m 必须全部为有限数")
        center_half = max(0.0, (lane.width_m - wheel_span) / 2.0)
        for idx, c in zip(idxs, centers):
            if abs(c - lane.lane_y_m) > center_half + 1e-9:
                raise ValueError(
                    f"lane_index={idx} 的中心 y={c:g} m 越出车面条带 "
                    f"[{lane.lane_y_m - center_half:g}, {lane.lane_y_m + center_half:g}]")
    if lane.mv_dir == "BOTH" and direction is None:
        if not expand_both:
            raise ValueError(
                "车道 MV_DIR=BOTH，必须显式指定 direction 或保持 expand_both=True")
        dirs = [("FORWARD", "_FWD"), ("BACKWARD", "_BWD")]
    else:
        d = direction.upper() if direction is not None else lane.mv_dir
        dirs = [(d, "")]
    base = str(name or mcase.name).strip()
    if not base:
        raise ValueError("工况名称不能为空")
    fixed_scan = False if lay in ("independent_group", "synchronous_convoy") else scan_y
    out: list[Any] = []
    for d, suffix in dirs:
        cases: list[SurfaceVehicleCase] = []
        for idx, center in zip(idxs, centers):
            if lay == "per_lane":
                cname = f"{base}{suffix}" if len(idxs) == 1 else f"{base}{suffix}_L{idx}"
            else:
                cname = f"{base}{suffix}_L{idx}"
            lane_i = lane.model_copy(update={"lane_y_m": center})
            cases.append(build_surface_case(
                vehicle, lane_i, mcase, lane_index=idx, direction=d,
                step_x_m=step_x_m, step_y_m=step_y_m, speed_mps=speed_mps,
                split_wheels=split_wheels, name=cname, scan_y=fixed_scan))
        if lay == "per_lane":
            out.extend(cases)
        elif lay == "independent_group":
            out.append(SurfaceLaneGroup(name=f"{base}{suffix}", lanes=cases))
        elif len(cases) == 1:
            out.append(cases[0].model_copy(update={"name": f"{base}{suffix}"}))
        else:
            out.append(merge_lane_cases(cases, name=f"{base}{suffix}"))
    return out


def _index_unique(items: Iterable[Any], what: str) -> dict[str, Any]:
    out: dict[str, Any] = {}
    for x in items:
        nm = str(getattr(x, "name", "") or "")
        if not nm:
            raise ValueError(f"{what}名称不能为空")
        if nm in out:
            raise ValueError(f"{what}名称重复：{nm!r}")
        out[nm] = x
    return out


def build_moving_load_surface_cases(
    vehicles: Sequence[MidasVehicle], lanes: Sequence[MidasSurfaceLane],
    mcases: Sequence[MidasMovingLoadCase], *,
    lane_indices: Sequence[int] = (0,),
    lane_centers_by_case: Mapping[str, Sequence[float]] | None = None,
    layout: str = "independent_group",
    expand_both: bool = True,
    **kwargs: Any,
) -> list[Any]:
    """按名称解析车辆/车面，把多条 Midas 移动荷载工况批量转为 3D 实际轮位工况。"""
    cases = list(mcases)
    if not cases:
        raise ValueError("mcases 至少需要一个 MidasMovingLoadCase")
    vmap = _index_unique(vehicles, "车辆")
    lmap = _index_unique(lanes, "车面")
    cmap = _index_unique(cases, "移动荷载工况")
    if lane_centers_by_case is not None:
        if not isinstance(lane_centers_by_case, Mapping):
            raise ValueError("lane_centers_by_case 必须是 {工况名: [车道中心 y, ...]}")
        unknown = sorted(set(lane_centers_by_case) - set(cmap))
        if unknown:
            raise ValueError(f"lane_centers_by_case 引用了不存在的工况：{unknown}")
    out: list[Any] = []
    for mcase in cases:
        veh = vmap.get(mcase.vehicle_name)
        if veh is None:
            raise ValueError(
                f"工况 {mcase.name!r} 引用了不存在的车辆 {mcase.vehicle_name!r}")
        lane = lmap.get(mcase.lane_name)
        if lane is None:
            raise ValueError(
                f"工况 {mcase.name!r} 引用了不存在的车面 {mcase.lane_name!r}")
        centers = (None if lane_centers_by_case is None
                   else lane_centers_by_case.get(mcase.name))
        out.extend(build_surface_cases(
            veh, lane, mcase, lane_indices=lane_indices,
            lane_centers_y_m=centers, layout=layout,
            expand_both=expand_both, **kwargs))
    names = [str(getattr(x, "name", "") or "") for x in out]
    if len(names) != len(set(names)):
        raise ValueError(f"生成的实际轮位工况名称重复：{sorted(names)}")
    return out


# ------------------------------------------------------------ 2D 线工况


def build_line_case(
    vehicle: MidasVehicle,
    mcase: MidasMovingLoadCase,
    *,
    label: str,
    direction: str,
    lane: int = 1,
    lane_index: int = 0,
    step_m: float = 0.5,
    speed_mps: float = 0.0,
    contact_length_m: float = 0.0,
    contact_order: int = 3,
    name: str | None = None,
) -> MovingLoadCase2D:
    """把一条 Midas 车辆×工况映射为单个方向的 2D 纵向车队工况。

    ``MVLDtr`` 只给车道折减系数而不携带 2D 影响线标签或行车方向：``label``
    必须由调用方显式指定（如 ``E1_M1``），``direction`` 必须显式给
    ``FORWARD``/``BACKWARD``；双向请用 ``build_line_cases()``。
    ``lane`` 是目标 2D 内核车道号（读取 ``_influence_lane<lane>.txt``，默认 1）；
    ``lane_index`` 直接索引 ``ITEMS``，有效轴重为
    ``POINT_LOAD × SCALEFACTOR × ITEMS[lane_index]``。本函数只做单位与数据口径
    转换，不计算影响线，也不替调用方判断多车道横向布置。
    """
    if vehicle.name != mcase.vehicle_name:
        raise ValueError(
            f"工况 {mcase.name!r} 引用了不存在的车辆 {mcase.vehicle_name!r}")
    if isinstance(lane_index, bool) or not isinstance(lane_index, int):
        raise ValueError("lane_index 必须是整数")
    if isinstance(lane, bool) or not isinstance(lane, int) or lane < 1:
        raise ValueError("2D 车道号 lane 必须是正整数")
    if not 0 <= lane_index < len(mcase.factors):
        raise ValueError("lane_index 越界")
    scale = float(mcase.scale) * float(mcase.factors[lane_index])
    if not math.isfinite(scale) or scale <= 0.0:
        raise ValueError(f"工况 {mcase.name!r} 的有效折减系数非正")
    chosen = str(direction).strip().upper()
    if chosen not in ("FORWARD", "BACKWARD"):
        raise ValueError(
            "build_line_case 的 direction 必须是 FORWARD/BACKWARD；"
            "双向展开请调用 build_line_cases()")
    label_text = str(label).strip() if isinstance(label, str) else ""
    if not label_text:
        raise ValueError("2D 影响线标签 label 不能为空")
    base = str(name if name is not None else mcase.name).strip()
    if not base:
        raise ValueError("2D 移动荷载工况名称不能为空")
    nums = (("step_m", step_m), ("speed_mps", speed_mps),
            ("contact_length_m", contact_length_m))
    for key, value in nums:
        try:
            finite = math.isfinite(float(value))
        except (TypeError, ValueError) as exc:
            raise ValueError(f"2D 移动荷载参数 {key} 必须为有限数") from exc
        if not finite:
            raise ValueError(f"2D 移动荷载参数 {key} 必须为有限数")
    axles = [Axle2D(load=a.load_N * scale, offset=a.offset_m)
             for a in vehicle.axles]
    return MovingLoadCase2D(
        name=base,
        label=label_text,
        lane=lane,
        axles=axles,
        step_m=float(step_m),
        speed_mps=float(speed_mps),
        direction=chosen,
        contact_length_m=float(contact_length_m),
        contact_order=contact_order,
    )


def build_line_cases(
    vehicle: MidasVehicle,
    mcase: MidasMovingLoadCase,
    *,
    label: str,
    direction: str,
    lane: int = 1,
    lane_index: int = 0,
    expand_both: bool = True,
    step_m: float = 0.5,
    speed_mps: float = 0.0,
    contact_length_m: float = 0.0,
    contact_order: int = 3,
    name: str | None = None,
) -> list[MovingLoadCase2D]:
    """把车辆×工况映射为 2D 线工况列表；``direction=BOTH`` 可展开双向。"""
    if vehicle.name != mcase.vehicle_name:
        raise ValueError(
            f"工况 {mcase.name!r} 引用了不存在的车辆 {mcase.vehicle_name!r}")
    chosen = str(direction).strip().upper()
    if chosen not in ("FORWARD", "BACKWARD", "BOTH"):
        raise ValueError(
            f"2D 行车方向必须是 FORWARD/BACKWARD/BOTH，收到 {direction!r}")
    base = str(name if name is not None else mcase.name).strip()
    if not base:
        raise ValueError("2D 移动荷载工况名称不能为空")
    if chosen == "BOTH":
        if not expand_both:
            raise ValueError(
                "direction=BOTH 时必须显式指定单方向或保持 expand_both=True")
        dirs = [("FORWARD", "_FWD"), ("BACKWARD", "_BWD")]
    else:
        dirs = [(chosen, "")]
    return [
        build_line_case(
            vehicle,
            mcase,
            label=label,
            direction=d,
            lane=lane,
            lane_index=lane_index,
            step_m=step_m,
            speed_mps=speed_mps,
            contact_length_m=contact_length_m,
            contact_order=contact_order,
            name=f"{base}{suffix}",
        )
        for d, suffix in dirs
    ]


def build_moving_load_line_cases(
    vehicles: Sequence[MidasVehicle],
    mcases: Sequence[MidasMovingLoadCase],
    *,
    direction: str,
    label: str | None = None,
    labels_by_case: Mapping[str, str] | None = None,
    lane: int = 1,
    lane_index: int = 0,
    expand_both: bool = True,
    step_m: float = 0.5,
    speed_mps: float = 0.0,
    contact_length_m: float = 0.0,
    contact_order: int = 3,
    name: str | None = None,
) -> list[MovingLoadCase2D]:
    """按名称批量解析 Midas 车辆/工况并转为 2D 线工况。

    ``label`` 作为所有工况的公共影响线标签；``labels_by_case`` 为按 Midas
    工况名指定不同标签（例如同一车队扫 E1_M1 / D3_2 两条响应）。两者都不给或
    某工况解析不到标签时显式拒绝，绝不猜内核标签。方向不由 MVLDtr 推断，
    必须由调用方显式给 FORWARD/BACKWARD/BOTH；BOTH 默认展开并加
    ``_FWD/_BWD`` 后缀。2D 单线模型每次只选一个 ``lane_index``，多车道横向
    联合受力应使用 3D 实际轮位入口；``lane`` 选择内核 ``_influence_lane<N>.txt``。
    """
    cases = list(mcases)
    if not cases:
        raise ValueError("mcases 至少需要一个 MidasMovingLoadCase")
    vmap = _index_unique(vehicles, "车辆")
    cmap = _index_unique(cases, "移动荷载工况")
    common_label: str | None = None
    if label is not None:
        common_label = label.strip() if isinstance(label, str) else ""
        if not common_label:
            raise ValueError("2D 公共影响线标签 label 不能为空")
    mapping: dict[str, str] = {}
    if labels_by_case is not None:
        if not isinstance(labels_by_case, Mapping):
            raise ValueError("labels_by_case 必须是 {工况名: 影响线标签}")
        unknown = sorted(set(labels_by_case) - set(cmap))
        if unknown:
            raise ValueError(f"labels_by_case 引用了不存在的工况：{unknown}")
        for key, value in labels_by_case.items():
            text = str(value).strip() if isinstance(value, str) else ""
            if not text:
                raise ValueError(f"工况 {key!r} 的 2D 影响线标签不能为空")
            mapping[str(key)] = text
    if common_label is None and not mapping:
        raise ValueError("必须给公共 label 或 labels_by_case")
    out: list[MovingLoadCase2D] = []
    for mcase in cases:
        veh = vmap.get(mcase.vehicle_name)
        if veh is None:
            raise ValueError(
                f"工况 {mcase.name!r} 引用了不存在的车辆 {mcase.vehicle_name!r}")
        selected = mapping.get(mcase.name, common_label)
        if selected is None:
            raise ValueError(f"工况 {mcase.name!r} 未提供 2D 影响线标签")
        out.extend(build_line_cases(
            veh,
            mcase,
            label=selected,
            direction=direction,
            lane=lane,
            lane_index=lane_index,
            expand_both=expand_both,
            step_m=step_m,
            speed_mps=speed_mps,
            contact_length_m=contact_length_m,
            contact_order=contact_order,
            name=name,
        ))
    names = [str(c.name) for c in out]
    if len(names) != len(set(names)):
        raise ValueError(f"生成的 2D 移动荷载工况名称重复：{sorted(names)}")
    return out


def _line_group_args(mode: str, lane_ids: Sequence[int],
                     lane_indices: Sequence[int] | None) -> tuple[str, list[int], list[int]]:
    chosen = str(mode).strip().lower()
    if chosen not in ("independent", "synchronous"):
        raise ValueError("2D 车道分组 mode 必须是 independent/synchronous")
    ids = list(lane_ids)
    if len(ids) < 2:
        raise ValueError("2D 多车道分组至少需要两个 lane_ids")
    if any(isinstance(x, bool) or not isinstance(x, int) or x < 1 for x in ids):
        raise ValueError("lane_ids 必须全部为正整数（内核影响线车道号）")
    if len(set(ids)) != len(ids):
        raise ValueError("lane_ids 不能重复")
    idxs = (list(range(len(ids))) if lane_indices is None
            else list(lane_indices))
    if len(idxs) != len(ids):
        raise ValueError("lane_indices 必须与 lane_ids 数量一致")
    if any(isinstance(x, bool) or not isinstance(x, int) or x < 0 for x in idxs):
        raise ValueError("lane_indices 必须全部为非负整数（ITEMS 下标）")
    return chosen, ids, idxs


def build_line_group(
    vehicle: MidasVehicle,
    mcase: MidasMovingLoadCase,
    *,
    label: str,
    direction: str,
    mode: str = "independent",
    lane_ids: Sequence[int],
    lane_indices: Sequence[int] | None = None,
    step_m: float = 0.5,
    speed_mps: float = 0.0,
    contact_length_m: float = 0.0,
    contact_order: int = 3,
    name: str | None = None,
) -> MovingLoadLaneGroup2D:
    """把一条 Midas 车辆×工况映射为一个方向的 2D 多车道车辆分组。

    ``lane_ids`` 是目标 2D 内核车道号（``_influence_lane<N>.txt``），
    ``lane_indices`` 是对应的 Midas ``ITEMS`` 下标（默认 ``0..len-1``）；
    两者必须显式对应，程序不猜 Midas 车道顺序。每条 2D 车道工况的有效轴重为
    ``POINT_LOAD × SCALEFACTOR × ITEMS[lane_index]``。
    """
    if vehicle.name != mcase.vehicle_name:
        raise ValueError(
            f"工况 {mcase.name!r} 引用了不存在的车辆 {mcase.vehicle_name!r}")
    chosen_mode, ids, idxs = _line_group_args(mode, lane_ids, lane_indices)
    chosen_dir = str(direction).strip().upper()
    if chosen_dir not in ("FORWARD", "BACKWARD"):
        raise ValueError(
            "build_line_group 的 direction 必须是 FORWARD/BACKWARD；"
            "双向请用 build_line_groups()")
    group_label = label.strip() if isinstance(label, str) else ""
    if not group_label:
        raise ValueError("2D 影响线标签 label 不能为空")
    base = str(name if name is not None else mcase.name).strip()
    if not base:
        raise ValueError("2D 多车道分组名称不能为空")
    lanes: list[MovingLoadCase2D] = []
    for lid, idx in zip(ids, idxs):
        lanes.append(build_line_case(
            vehicle, mcase, label=group_label, direction=chosen_dir,
            lane=lid, lane_index=idx, step_m=step_m, speed_mps=speed_mps,
            contact_length_m=contact_length_m, contact_order=contact_order,
            name=f"{base}_L{lid}"))
    return MovingLoadLaneGroup2D(
        name=base, label=group_label, mode=chosen_mode, lanes=lanes)


def build_line_groups(
    vehicle: MidasVehicle,
    mcase: MidasMovingLoadCase,
    *,
    label: str,
    direction: str,
    mode: str = "independent",
    lane_ids: Sequence[int],
    lane_indices: Sequence[int] | None = None,
    expand_both: bool = True,
    step_m: float = 0.5,
    speed_mps: float = 0.0,
    contact_length_m: float = 0.0,
    contact_order: int = 3,
    name: str | None = None,
) -> list[MovingLoadLaneGroup2D]:
    """把车辆×工况映射为 2D 多车道分组列表；``BOTH`` 展开双向。"""
    if vehicle.name != mcase.vehicle_name:
        raise ValueError(
            f"工况 {mcase.name!r} 引用了不存在的车辆 {mcase.vehicle_name!r}")
    chosen = str(direction).strip().upper()
    if chosen not in ("FORWARD", "BACKWARD", "BOTH"):
        raise ValueError(
            f"2D 行车方向必须是 FORWARD/BACKWARD/BOTH，收到 {direction!r}")
    base = str(name if name is not None else mcase.name).strip()
    if not base:
        raise ValueError("2D 多车道分组名称不能为空")
    if chosen == "BOTH":
        if not expand_both:
            raise ValueError(
                "direction=BOTH 时必须显式指定单方向或保持 expand_both=True")
        dirs = [("FORWARD", "_FWD"), ("BACKWARD", "_BWD")]
    else:
        dirs = [(chosen, "")]
    return [build_line_group(
        vehicle, mcase, label=label, direction=d, mode=mode,
        lane_ids=lane_ids, lane_indices=lane_indices,
        step_m=step_m, speed_mps=speed_mps,
        contact_length_m=contact_length_m, contact_order=contact_order,
        name=f"{base}{suffix}") for d, suffix in dirs]


def build_moving_load_line_groups(
    vehicles: Sequence[MidasVehicle],
    mcases: Sequence[MidasMovingLoadCase],
    *,
    direction: str,
    lane_ids: Sequence[int],
    mode: str = "independent",
    lane_indices: Sequence[int] | None = None,
    label: str | None = None,
    labels_by_case: Mapping[str, str] | None = None,
    expand_both: bool = True,
    step_m: float = 0.5,
    speed_mps: float = 0.0,
    contact_length_m: float = 0.0,
    contact_order: int = 3,
    name: str | None = None,
) -> list[MovingLoadLaneGroup2D]:
    """按名称批量把 Midas 车辆/工况转为 2D 多车道车辆分组。"""
    cases = list(mcases)
    if not cases:
        raise ValueError("mcases 至少需要一个 MidasMovingLoadCase")
    vmap = _index_unique(vehicles, "车辆")
    cmap = _index_unique(cases, "移动荷载工况")
    common_label: str | None = None
    if label is not None:
        common_label = label.strip() if isinstance(label, str) else ""
        if not common_label:
            raise ValueError("2D 公共影响线标签 label 不能为空")
    mapping: dict[str, str] = {}
    if labels_by_case is not None:
        if not isinstance(labels_by_case, Mapping):
            raise ValueError("labels_by_case 必须是 {工况名: 影响线标签}")
        unknown = sorted(set(labels_by_case) - set(cmap))
        if unknown:
            raise ValueError(f"labels_by_case 引用了不存在的工况：{unknown}")
        for key, value in labels_by_case.items():
            text = str(value).strip() if isinstance(value, str) else ""
            if not text:
                raise ValueError(f"工况 {key!r} 的 2D 影响线标签不能为空")
            mapping[str(key)] = text
    if common_label is None and not mapping:
        raise ValueError("必须给公共 label 或 labels_by_case")
    out: list[MovingLoadLaneGroup2D] = []
    for mcase in cases:
        veh = vmap.get(mcase.vehicle_name)
        if veh is None:
            raise ValueError(
                f"工况 {mcase.name!r} 引用了不存在的车辆 {mcase.vehicle_name!r}")
        selected = mapping.get(mcase.name, common_label)
        if selected is None:
            raise ValueError(f"工况 {mcase.name!r} 未提供 2D 影响线标签")
        out.extend(build_line_groups(
            veh, mcase, label=selected, direction=direction, mode=mode,
            lane_ids=lane_ids, lane_indices=lane_indices,
            expand_both=expand_both, step_m=step_m, speed_mps=speed_mps,
            contact_length_m=contact_length_m, contact_order=contact_order,
            name=name))
    names = [g.name for g in out]
    if len(names) != len(set(names)):
        raise ValueError(f"生成的 2D 多车道分组名称重复：{sorted(names)}")
    return out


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
