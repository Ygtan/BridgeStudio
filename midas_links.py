#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Midas-only 边界 payload 构造器。

对应官方 API：
- `/db/FRLS` Beam End Release：`*RELEASE` 的 FEM 同构表达；
- `/db/ELNK` Elastic Link：FEM-Eigen 2D 无同构单元；
- `/db/RIGD` Rigid Link：FEM-Eigen 2D 无输入对等单元；
- `/db/OFFS` Beam End Offsets：FEM-Eigen 2D 无对等输入。

这些函数只生成 Midas API 的 `Assign` body，不写 FEM `.dat`，避免静默兜底。
"""
from __future__ import annotations

from typing import Iterable

# Midas 7 位释放标志位序：[Fx, Fy, Fz, Mx, My, Mz, Mb]
_RELEASE_INDEX = {"N": 0, "V": 1, "M": 5}


def _flag(items: Iterable[str]) -> str:
    bits = ["0"] * 7
    for item in items:
        idx = _RELEASE_INDEX.get(str(item).upper())
        if idx is None:
            raise ValueError(f"未知释放类型 {item}，只支持 N/V/M")
        bits[idx] = "1"
    return "".join(bits)


def beam_release_payload(releases) -> dict:
    """把 BridgeSpec.releases 转成 `/db/FRLS` payload。"""
    assign: dict[str, dict] = {}
    for rid, r in enumerate(releases, start=1):
        flag = _flag(r.types)
        item = {
            "ID": rid,
            "GROUP_NAME": "",
            "bVALUE": False,
            "FLAG_I": flag if r.end_code == "I" else "0000000",
            "VALUE_I": [0.0] * 7,
            "FLAG_J": flag if r.end_code == "J" else "0000000",
            "VALUE_J": [0.0] * 7,
        }
        assign[str(r.elem)] = {"ITEMS": [item]}
    return {"Assign": assign}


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
