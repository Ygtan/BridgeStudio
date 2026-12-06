#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""守卫：Midas TDNA/TDNT → FEM TendonDef 的口径转换与零污染。"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
for p in (ROOT, HERE):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import midas_tendon_profile as mt  # noqa: E402
from grillage_3d import build_box_grillage_3d  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def close(a: float, b: float, *, atol: float = 1e-9) -> bool:
    return math.isclose(float(a), float(b), abs_tol=atol, rel_tol=1e-9)


def profile_payload(**over: Any) -> dict[str, Any]:
    rec: dict[str, Any] = {
        "NAME": "T1", "TDN_PROP": 1, "ELEM": [1, 2], "CURVE": "SPLINE",
        "INPUT": "2D", "LENG_OPT": "USER", "SHAPE": "STRAIGHT",
        "IP": [0.0, 0.0, 0.0], "AXIS": "X",
        "PROFY": [{"PT": [0.0, 0.0]}, {"PT": [5.0, 0.0]}, {"PT": [10.0, 0.0]}],
        "PROFZ": [{"PT": [0.0, -0.2]}, {"PT": [5.0, -0.5]}, {"PT": [10.0, -0.2]}],
    }
    rec.update(over)
    return {"TDNA": {"1": rec}}


PROPERTIES = {"TDNT": {"1": {
    "NAME": "Minimal_Magura", "TYPE": "INTERNAL", "MATL": 1,
    "AREA": 0.00504, "D_AREA": 0.0152, "RM": 0, "RV": 45,
    "US": 1860000.0, "FPK": 1860000.0, "LT": "POST"}}}


def main() -> int:
    # 1. 端点登记（Midas 官方 schema）
    check("TDNA/TDNT 端点", mt.TENDON_ENDPOINTS == {
        "profile": "/db/TDNA", "property": "/db/TDNT"})

    # 2. 2D Spline 三点抛物线 → PARABOLIC + 等效荷载候选
    conv = mt.convert_midas_tendon_profiles(
        profile_payload(), properties_payload=PROPERTIES,
        default_P_N=1.2e6, length_scale_to_m=1.0)
    check("正例转换 1 条", len(conv.tendons) == 1 and not conv.issues,
          f"issues={conv.issues}")
    t = conv.tendons[0]
    check("识别为 PARABOLIC", t.profile == "PARABOLIC", t.profile)
    check("Midas 几何一致",
          close(t.x0, 0.0) and close(t.x1, 10.0)
          and close(t.z0, -0.2) and close(t.z1, -0.2)
          and close(t.sag, -0.3), f"sag={t.sag:g}")
    check("Midas 跨中挠线一致", close(t.sample(3)[1]["z"], -0.5))
    check("属性来自 TDNT",
          close(t.Ap, 0.00504) and close(t.fpk, 1.86e6),
          f"Ap={t.Ap:g}, fpk={t.fpk:g}")
    kw = t.prestress_kwargs()
    check("等效荷载候选可表达",
          kw["elems"] == [1, 2] and close(kw["s"], -0.3)
          and close(kw["e"], -0.2), str(kw)[:160])

    # 3. 单位换算：mm 模型传 0.001 后仍得 m 口径
    mm = mt.convert_midas_tendon_profiles(
        profile_payload(
            IP=[0.0, 0.0, 0.0],
            PROFY=[{"PT": [0.0, 0.0]}, {"PT": [5000.0, 0.0]}, {"PT": [10000.0, 0.0]}],
            PROFZ=[{"PT": [0.0, -200.0]}, {"PT": [5000.0, -500.0]},
                   {"PT": [10000.0, -200.0]}]),
        properties_payload=PROPERTIES, default_P_N=1.2e6,
        length_scale_to_m=0.001)
    check("mm→m 换算一致",
          len(mm.tendons) == 1 and close(mm.tendons[0].x1, 10.0)
          and close(mm.tendons[0].sag, -0.3), f"issues={mm.issues}")

    # 4. 负例：不支持/数据不全显式拒绝，不猜 P，不拍平曲面参考轴
    def rejected(label: str, payload: dict[str, Any], **kwargs: Any) -> None:
        r = mt.convert_midas_tendon_profiles(
            payload, properties_payload=PROPERTIES, **kwargs)
        check(f"负例 {label}", bool(r.issues) and not r.tendons,
              str(r.issues)[:160])

    rejected("SHAPE=ELEMENT", profile_payload(SHAPE="ELEMENT"), default_P_N=1.2e6)
    rejected("缺少 P", profile_payload(), default_P_N=None)
    rejected("PROFY/PROFZ 站位不齐",
             profile_payload(PROFZ=[{"PT": [0.0, -0.2]},
                                    {"PT": [5.2, -0.5]},
                                    {"PT": [10.0, -0.2]}]), default_P_N=1.2e6)
    rejected("非递增 x",
             profile_payload(
                 PROFY=[{"PT": [0.0, 0.0]}, {"PT": [-1.0, 0.0]},
                        {"PT": [10.0, 0.0]}],
                 PROFZ=[{"PT": [0.0, -0.2]}, {"PT": [-1.0, -0.5]},
                        {"PT": [10.0, -0.2]}]), default_P_N=1.2e6)
    rejected("VECTOR 零向量",
             profile_payload(AXIS="VECTOR", VEC=[0.0, 0.0]), default_P_N=1.2e6)

    # 5. 非抛物线只落 POLYLINE，不进入等效荷载
    poly = mt.convert_midas_tendon_profiles(
        profile_payload(
            PROFY=[{"PT": [0.0, 0.0]}, {"PT": [3.0, 0.0]},
                   {"PT": [7.0, 0.0]}, {"PT": [10.0, 0.0]}],
            PROFZ=[{"PT": [0.0, -0.2]}, {"PT": [3.0, -0.8]},
                   {"PT": [7.0, -0.1]}, {"PT": [10.0, -0.2]}]),
        properties_payload=PROPERTIES, default_P_N=1.2e6)
    check("非抛物线保留 POLYLINE",
          len(poly.tendons) == 1 and poly.tendons[0].profile == "POLYLINE")
    fake = False
    try:
        poly.tendons[0].prestress_kwargs()
    except ValueError:
        fake = True
    check("POLYLINE 不伪造等效荷载", fake)

    # 6. 零污染：Converter 只返回对象，不把几何写进 .dat
    model = build_box_grillage_3d()
    before = model.to_dat()
    model.tendons = [t]
    check("tendons 不写 .dat", model.to_dat() == before)

    # 7. §46 Midas LIVE 证据（缺失 SKIP 不虚报）
    ev = ROOT / "out" / "midas_tendon_profile_live.json"
    if ev.is_file():
        d = json.loads(ev.read_text(encoding="utf-8"))
        if d.get("status") == "LIVE":
            check("§46 Midas 本体 LIVE", d["summary"]["failed"] == [],
                  f"{d['summary']['pass']}/{d['summary']['total']}")
            check("§46 LIVE 与离线同源",
                  close(d["converted"]["tendons"][0]["sag"], -0.3))
        else:
            check("§46 证据非 LIVE（跳过）", True, str(d.get("status")))
    else:
        check("§46 证据缺席（跳过）", True)

    ok = sum(1 for _, good, _ in CHECKS if good)
    for name, good, detail in CHECKS:
        print(f"{'PASS' if good else 'FAIL'} {name}" + (f"  {detail}" if detail else ""))
    print(f"verify_midas_tendon_profile: {ok}/{len(CHECKS)}")
    return 0 if ok == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
