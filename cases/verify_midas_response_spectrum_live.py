#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Midas 反应谱本体在线探测入口（不注册 CI，未连接返回 BLOCKED 2）。

按官方 NX 2026 schema 写入 ``/db/SPFC`` 谱函数与 ``/db/SPLC`` 谱工况并逐项
回读，再写入特征值控制 ``/db/EIGV`` 尝试 ``/doc/anal``：

* 若 Midas 云端 API 未连接 → 退出码 2（BLOCKED），绝不写成 PASS；
* 若 SPFC/SPLC 回读不一致 → 退出码 1（FAIL）；
* 若 ``/doc/anal`` 返回 ``Analysis is not allowed.``（NX 2026 当前实例实测）
  或反应谱结果表为空 → 如实写 ``BLOCKED_BY_MIDAS_ANALYSIS`` 与
  ``verdict=NOT_COMPARED``，退出码 2；脚本结束时删除 ``/db/EIGV``，
  恢复当前 Midas 文档可静力分析的状态；
* 若未来分析通道解除阻塞且反应谱结果表非空，本脚本也不擅自宣称
  FEM≡Midas 逐值一致：需另建与 Midas 质量矩阵同口径的 3D FEM 参考模型后
  再补逐值对拍，故返回 ``ANALYSIS_AVAILABLE_NEEDS_3D_REFERENCE``（退出码 2）。

证据落盘 ``out/midas_response_spectrum/spectrum_live_report.json``。
"""
from __future__ import annotations

import json
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "cases"))

import midas_dynamic_transfer as mdt  # noqa: E402
from dynamic_3d import SpectrumCase, SpectrumPoint  # noqa: E402

WORK = ROOT / "out" / "midas_response_spectrum"
REPORT = WORK / "spectrum_live_report.json"

POINTS = [(0.1, 5.0), (0.5, 3.0), (1.0, 2.0), (2.0, 1.0)]
FUNC_NAME = "RS_UNIF"
CASE_NAME = "RS_X"


def _conn(api) -> tuple[bool, str]:
    try:
        st, data = api.get_raw("/db/NODE", timeout=30)
        err = str(data.get("error", {}).get("message", "")) if isinstance(data, dict) else ""
        if st >= 400 or "client does not exist" in err:
            return False, f"HTTP {st} {err}"
        return True, ""
    except Exception as exc:  # noqa: BLE001
        return False, f"{type(exc).__name__}: {exc}"


def main() -> int:
    import midas_batch_compare as mbc
    from bridge_spec import BridgeSpec

    api = mbc.MidasAPI(timeout=120)
    ok, why = _conn(api)
    if not ok:
        print(f"BLOCKED: Midas 云端 API 客户端未连接或不可用：{why}")
        print("请先启动 Midas Civil NX GUI，并在「工具 → API 设置」确认状态=已连接。")
        return 2

    WORK.mkdir(parents=True, exist_ok=True)
    sc = SpectrumCase(name=FUNC_NAME, direction="X",
                      points=[SpectrumPoint(T=t, sa=sa) for t, sa in POINTS])
    spfc = mdt.build_spfc_payload(sc, name=FUNC_NAME, grav=9.80665)
    splc = mdt.build_splc_payload(CASE_NAME, spectrum_names=[FUNC_NAME],
                                  direction="XY", angle=0.0,
                                  combination="SRSS")

    spec = BridgeSpec.model_validate(json.loads(
        (ROOT / "cases" / "CB01_two_span_continuous_beam" / "cb01_2span.model.json")
        .read_text(encoding="utf-8")))
    mcb_path = mbc.build_model(api, spec, "RESPONSE_SPECTRUM")
    for ep in ("/db/SPFC", "/db/SPLC", "/db/EIGV"):
        api._req("DELETE", ep, {}, timeout=30)

    st, d = api.post("/db/SPFC", spfc)
    if "error" in d:
        raise RuntimeError(f"SPFC POST: {d['error']}")
    st, d = api.post("/db/SPLC", splc)
    if "error" in d:
        raise RuntimeError(f"SPLC POST: {d['error']}")

    st, d = api.get_raw("/db/SPFC", timeout=30)
    got_spfc = mdt.parse_spfc_payload(d)
    st, d = api.get_raw("/db/SPLC", timeout=30)
    got_splc = mdt.parse_splc_payload(d)
    spfc_ok = (FUNC_NAME in got_spfc and
               len(got_spfc[FUNC_NAME]["points"]) == len(POINTS) and
               all(abs(a - c) <= 1e-9 * max(1.0, c) and abs(b - e) <= 1e-9 * max(1.0, e)
                   for (a, b), (c, e) in zip(got_spfc[FUNC_NAME]["points"], POINTS)))
    splc_ok = (CASE_NAME in got_splc and
               got_splc[CASE_NAME]["aFUNCNAME"] == [FUNC_NAME] and
               got_splc[CASE_NAME]["COMTYPE"] == "SRSS")
    if not (spfc_ok and splc_ok):
        report = {"status": "FAIL", "verdict": "NOT_COMPARED",
                  "spfc_readback_ok": spfc_ok, "splc_readback_ok": splc_ok,
                  "spfc_readback": got_spfc, "splc_readback": got_splc}
        REPORT.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n",
                          encoding="utf-8")
        print("FAIL  SPFC/SPLC 回读不一致")
        return 1

    # 特征值与反应谱分析控制：NX 2026 当前实例写入后 /doc/anal 分析被拒
    st, d = api.post("/db/EIGV", {"Assign": {"1": {
        "TYPE": "LANCZOS", "iFREQ": 10, "bMINMAX": False, "bSTRUM": False}}})
    if "error" in d:
        raise RuntimeError(f"EIGV POST: {d['error']}")
    api.post("/doc/saveas", {"Argument": str(mcb_path)})
    st, d = api.post("/doc/anal", {}, timeout=180)
    anal_msg = str(d.get("message", "")) if isinstance(d, dict) else str(d)
    arg = {"TABLE_NAME": "cmp", "TABLE_TYPE": "DISPLACEMENTG",
           "STYLES": {"FORMAT": "Scientific", "PLACE": 12},
           "LOAD_CASE_NAMES": [CASE_NAME]}
    r = api._req("POST", "/post/table", {"Argument": arg}, timeout=60)
    resp = r["data"] if r["ok"] else {}
    tab = next((v for v in resp.values()
                if isinstance(v, dict) and "DATA" in v and "HEAD" in v), None) if isinstance(resp, dict) else None
    rows = tab["DATA"] if tab else []
    spectrum_rows = [row for row in rows
                     if str(row[tab["HEAD"].index("Load")]).split("(")[0] == CASE_NAME] if tab else []

    blocked = ("not allowed" in anal_msg.lower()) or not spectrum_rows
    status = "BLOCKED_BY_MIDAS_ANALYSIS" if blocked else "ANALYSIS_AVAILABLE_NEEDS_3D_REFERENCE"
    report = {
        "status": status, "verdict": "NOT_COMPARED",
        "spfc_readback_ok": spfc_ok, "splc_readback_ok": splc_ok,
        "spfc_points": POINTS, "spfc_func_name": FUNC_NAME,
        "splc_case_name": CASE_NAME,
        "anal_message": anal_msg,
        "spectrum_result_rows": len(spectrum_rows),
        "eigv_control": "/db/EIGV",
        "mcb": str(mcb_path),
        "note": ("NX 2026 实测：写入 /db/EIGV 后 /doc/anal 或返回 Analysis is not allowed，"
                 "或虽返回 command complete 但反应谱结果表为空；删除 EIGV 后静力分析立即恢复。"
                 "本入口只固化官方 SPFC/SPLC 契约层与在线阻塞证据，"
                 "不宣称 FEM≡Midas 反应谱逐值一致。"),
    }
    REPORT.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n",
                      encoding="utf-8")
    print(f"{status}: {anal_msg}；反应谱结果行数={len(spectrum_rows)}；"
          f"SPFC/SPLC 回读一致；未宣称逐值对拍。")
    # 清理特征值与动力定义，避免把当前 Midas 文档留在不可静力分析状态
    for ep in ("/db/EIGV", "/db/SPLC", "/db/SPFC"):
        api._req("DELETE", ep, {}, timeout=30)
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
