#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Midas 连接边界表达守卫（纯离线）。

锁定 FRLS / ELNK / RIGD / OFFS 的 payload 形状，并确认 FEM-only `.dat`
不会静默丢弃 Midas-only 连接；这些连接不宣称 FEM 已能求解。
"""
from __future__ import annotations

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
    sys.path.insert(0, str(ROOT / "scripts" / "verify"))  # verify_* 已迁入 scripts/verify（2026-12-28）

from bridge_spec import (BeamOffsetDef, ElasticLinkDef, RigidLinkDef,  # noqa: E402
                         ReleaseDef)
from model_spec_3d import Release3D  # noqa: E402
from midas_links import (beam_offset_payload, beam_release_payload,  # noqa: E402
                         elastic_link_payload, rigid_link_payload)
from verify_beam_release import beam_spec  # noqa: E402


def main() -> int:
    checks: list[tuple[str, bool]] = []

    spec = beam_spec()
    spec.elastic_links = [ElasticLinkDef(
        node_i=2, node_j=3, stiffness=[1e6, 2e6, 3e6, 0, 0, 0])]
    spec.rigid_links = [RigidLinkDef(master=1, slaves=[2, 3])]
    spec.beam_offsets = [BeamOffsetDef(
        elem=1, type="ELEMENT", i=[0, 0.1, 0.2], j=[0, 0.1, 0.2])]

    frls = beam_release_payload(spec.releases)
    checks.append(("FRLS 端点键", set(frls) == {"Assign"} and "1" in frls["Assign"]))
    checks.append(("FRLS J 端 Mz 释放",
                   frls["Assign"]["1"]["ITEMS"][0]["FLAG_J"] == "0000010"
                   and frls["Assign"]["1"]["ITEMS"][0]["FLAG_I"] == "0000000"))

    # 3D Release3D：同一 7 位标志 [Fx,Fy,Fz,Mx,My,Mz,Mb]，T/MY/MZ 位序 3/4/5。
    frls3 = beam_release_payload([
        Release3D(elem=1, end="J", types=["T", "MY"]),
    ])
    item3 = frls3["Assign"]["1"]["ITEMS"][0]
    checks.append(("FRLS 3D J 端 T+MY 位序",
                   item3["FLAG_J"] == "0001100"
                   and item3["FLAG_I"] == "0000000"
                   and len(item3["VALUE_J"]) == 7))
    frls3_i = beam_release_payload([
        Release3D(elem=2, end="I", types=["N", "VY", "VZ", "MZ"]),
    ])
    item3_i = frls3_i["Assign"]["2"]["ITEMS"][0]
    checks.append(("FRLS 3D I 端 N+VY+VZ+MZ 位序",
                   item3_i["FLAG_I"] == "1110010"
                   and item3_i["FLAG_J"] == "0000000"))
    frls3_multi = beam_release_payload([
        Release3D(elem=3, end="I", types=["MZ"]),
        Release3D(elem=3, end="J", types=["MY"]),
        Release3D(elem=3, end="J", types=["T"]),
    ])
    multi_items = frls3_multi["Assign"]["3"]["ITEMS"]
    checks.append(("FRLS 3D 同单元两端/多分量合并",
                   len(frls3_multi["Assign"]) == 1
                   and len(multi_items) == 1
                   and multi_items[0]["FLAG_I"] == "0000010"
                   and multi_items[0]["FLAG_J"] == "0001100"))
    try:
        beam_release_payload([Release3D(elem=1, end="J", types=["MY"]),
                              ReleaseDef(elem=2, end="J", types=["M"])])
        mixed_rejected = False
    except ValueError:
        mixed_rejected = True
    checks.append(("FRLS 拒绝 2D/3D 混合列表", mixed_rejected))

    elnk = elastic_link_payload(spec.elastic_links)
    item = elnk["Assign"]["1"]
    checks.append(("ELNK GEN", item["LINK"] == "GEN" and item["NODE"] == [2, 3]))
    checks.append(("ELNK 6 刚度", len(item["SDR"]) == 6 and item["SDR"][0] == 1e6))

    rigd = rigid_link_payload(spec.rigid_links)
    checks.append(("RIGD 主/从节点",
                   rigd["Assign"]["1"]["ITEMS"][0]["S_NODE"] == [2, 3]
                   and rigd["Assign"]["1"]["ITEMS"][0]["DOF"] == 111111))

    offs = beam_offset_payload(spec.beam_offsets)
    o = offs["Assign"]["1"]["ITEMS"][0]
    checks.append(("OFFS ELEMENT", o["TYPE"] == "ELEMENT"
                   and o["RGDYi"] == 0.1 and o["RGDZi"] == 0.2))

    try:
        spec.to_dat()
        refused = False
    except ValueError as exc:
        refused = "Midas-only" in str(exc)
    checks.append(("拒绝静默丢弃 Midas-only 连接", refused))
    checks.append(("默认连接 payload 为空",
                   beam_release_payload([]) == {"Assign": {}}
                   and elastic_link_payload([]) == {"Assign": {}}
                   and rigid_link_payload([]) == {"Assign": {}}
                   and beam_offset_payload([]) == {"Assign": {}}))

    bad = [name for name, ok in checks if not ok]
    if bad:
        print("FAIL verify_midas_links:", ", ".join(bad))
        return 1
    print(f"PASS verify_midas_links: {len(checks)}/{len(checks)} "
          "FRLS/ELNK/RIGD/OFFS payload 与零污染边界均通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
