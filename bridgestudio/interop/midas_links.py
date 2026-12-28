#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Midas-only 边界 payload 构造器。

对应官方 API：
- `/db/FRLS` Beam End Release：`*RELEASE` 的 FEM 同构表达（2D `N/V/M` 与
  3D `N/VY/VZ/T/MY/MZ` 共用 7 位标志 `[Fx,Fy,Fz,Mx,My,Mz,Mb]`）；
- `/db/ELNK` Elastic Link：FEM-Eigen 2D 无同构单元；
- `/db/RIGD` Rigid Link：FEM-Eigen 2D 无输入对等单元；
- `/db/OFFS` Beam End Offsets：FEM-Eigen 2D 无对等输入。

这些函数只生成 Midas API 的 `Assign` body，不写 FEM `.dat`，避免静默兜底。
"""
from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_BS_ROOT = _Path(__file__).resolve().parents[2]
if str(_BS_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_BS_ROOT))
del _sys, _Path, _BS_ROOT
from typing import Iterable

# Midas 7 位释放标志位序：[Fx, Fy, Fz, Mx, My, Mz, Mb]
_RELEASE_INDEX_2D = {"N": 0, "V": 1, "M": 5}
_RELEASE_INDEX_3D = {"N": 0, "VY": 1, "VZ": 2, "T": 3, "MY": 4, "MZ": 5}


def _flag(items: Iterable[str]) -> str:
    norm = [str(item).strip().upper() for item in items]
    if not norm:
        raise ValueError("梁端释放至少需要一个分量")
    if all(item in _RELEASE_INDEX_2D for item in norm):
        index = _RELEASE_INDEX_2D
    elif all(item in _RELEASE_INDEX_3D for item in norm):
        index = _RELEASE_INDEX_3D
    else:
        unknown = [item for item in norm
                   if item not in _RELEASE_INDEX_2D
                   and item not in _RELEASE_INDEX_3D]
        if unknown:
            raise ValueError(
                f"未知释放类型 {unknown[0]}（2D 支持 N/V/M，"
                "3D 支持 N/VY/VZ/T/MY/MZ）")
        raise ValueError("不能混用 2D 与 3D 的释放分量：" + ",".join(norm))
    bits = ["0"] * 7
    for item in norm:
        bits[index[item]] = "1"
    return "".join(bits)


def _or_flag(left: str, right: str) -> str:
    return "".join("1" if a == "1" or b == "1" else "0"
                   for a, b in zip(left, right))


def beam_release_payload(releases) -> dict:
    """把 2D ``ReleaseDef`` / 3D ``Release3D`` 转成 `/db/FRLS` payload。

    同一单元两端/多条释放按位 OR 合并为一个 ``ITEMS`` 记录，避免后一条
    覆盖前一条；7 位标志顺序固定为 ``[Fx,Fy,Fz,Mx,My,Mz,Mb]``，
    3D 的 ``N/VY/VZ/T/MY/MZ`` 对应前 6 位，``Mb`` 保持 0（BEAM7 不释放）。
    """
    kinds: set[str] = set()
    for r in releases:
        cls = type(r).__name__
        if cls == "ReleaseDef":
            kinds.add("2d")
        elif cls == "Release3D":
            kinds.add("3d")
        else:
            norm = {str(t).strip().upper() for t in r.types}
            if norm & {"V", "M"}:
                kinds.add("2d")
            if norm & {"VY", "VZ", "T", "MY", "MZ"}:
                kinds.add("3d")
    if len(kinds) > 1:
        raise ValueError("不能混用 2D ReleaseDef 与 3D Release3D")
    by_elem: dict[int, dict] = {}
    for r in releases:
        elem = int(r.elem)
        item = by_elem.get(elem)
        if item is None:
            item = {
                "ID": len(by_elem) + 1,
                "GROUP_NAME": "",
                "bVALUE": False,
                "FLAG_I": "0000000",
                "VALUE_I": [0.0] * 7,
                "FLAG_J": "0000000",
                "VALUE_J": [0.0] * 7,
            }
            by_elem[elem] = item
        flag = _flag(r.types)
        key = "FLAG_I" if str(r.end_code).upper() == "I" else "FLAG_J"
        item[key] = _or_flag(item[key], flag)
    return {"Assign": {str(elem): {"ITEMS": [item]}
                       for elem, item in by_elem.items()}}


def elastic_link_payload(links) -> dict:
    """把 BridgeSpec.elastic_links 转成 `/db/ELNK` payload。"""
    assign: dict[str, dict] = {}
    for idx, ln in enumerate(links, start=1):
        if len(ln.stiffness) != 6:
            raise ValueError("ELNK stiffness 必须是 6 个值 [SDx,SDy,SDz,SRx,SRy,SRz]")
        if len(ln.rigid) != 6:
            raise ValueError("ELNK rigid 必须是 6 个布尔值")
        assign[str(idx)] = {
            "NODE": [ln.node_i, ln.node_j],
            "LINK": ln.link,
            "ANGLE": ln.angle,
            "R_S": [bool(v) for v in ln.rigid],
            "SDR": [float(v) for v in ln.stiffness],
            "bSHEAR": False,
            "DR": [0.0, 0.0],
            "BNGR_NAME": "",
        }
    return {"Assign": assign}


def rigid_link_payload(links) -> dict:
    """把 BridgeSpec.rigid_links 转成 `/db/RIGD` payload。"""
    assign: dict[str, dict] = {}
    for idx, ln in enumerate(links, start=1):
        assign[str(idx)] = {"ITEMS": [{
            "ID": idx,
            "GROUP_NAME": "",
            "DOF": int(ln.dof),
            "S_NODE": [int(n) for n in ln.slaves],
        }]}
    return {"Assign": assign}


def beam_offset_payload(offsets) -> dict:
    """把 BridgeSpec.beam_offsets 转成 `/db/OFFS` payload。"""
    assign: dict[str, dict] = {}
    for idx, off in enumerate(offsets, start=1):
        if off.type == "GLOBAL":
            item = {
                "ID": idx, "GROUP_NAME": "", "TYPE": "GLOBAL",
                "RGDXi": off.i[0], "RGDYi": off.i[1], "RGDZi": off.i[2],
                "RGDXj": off.j[0], "RGDYj": off.j[1], "RGDZj": off.j[2],
            }
        else:
            item = {
                "ID": idx, "GROUP_NAME": "", "TYPE": "ELEMENT",
                "RGDYi": off.i[1], "RGDZi": off.i[2],
                "RGDYj": off.j[1], "RGDZj": off.j[2],
            }
        assign[str(off.elem)] = {"ITEMS": [item]}
    return {"Assign": assign}
