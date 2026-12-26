#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Midas 反应谱 ``/db/SPFC`` + ``/db/SPLC`` 官方 schema 契约层离线守卫（可注册 CI）。

校验：
1. ``build_spfc_payload`` / ``parse_spfc_payload`` 按 NX 2026 官方 User Type
   schema 构造并回读，iTYPE=2（绝对加速度 m/s²）与 iTYPE=1（归一化加速度
   Sa/GRAV）两种口径往返一致，``SpectrumCase`` 同源；
2. ``build_splc_payload`` / ``parse_splc_payload`` 的 DIR/COMTYPE/aFUNCNAME
   与官方字段逐项对齐，CQC 阻尼比显式；
3. 全部非法输入显式拒绝，不静默补零、不猜测单位；
4. 在线报告 ``out/midas_response_spectrum/spectrum_live_report.json`` 存在时
   额外锁定 DB 回读一致与 ``BLOCKED_BY_MIDAS_ANALYSIS`` 如实状态；
5. 默认零污染：纯契约层，不写任何默认 ``.dat`` 与报告。

**本守卫不宣称 FEM≡Midas 反应谱结果一致**。NX 2026 当前实例写入
``/db/EIGV`` 后 ``/doc/anal`` 返回 ``Analysis is not allowed.``，
反应谱本体逐值对拍保持阻塞，见在线入口
``cases/verify_midas_response_spectrum_live.py``。
"""
from __future__ import annotations

import json
import math
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "cases"))

import midas_dynamic_transfer as mdt  # noqa: E402
from dynamic_3d import SpectrumCase, SpectrumPoint  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []
LIVE_REPORT = ROOT / "out" / "midas_response_spectrum" / "spectrum_live_report.json"


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def close(a: float, b: float, rtol: float = 1e-9) -> bool:
    return math.isclose(float(a), float(b), rel_tol=rtol, abs_tol=1e-12)


def rejects(name: str, fn, fragment: str = "") -> None:
    try:
        fn()
    except ValueError as exc:
        ok = (not fragment) or (fragment in str(exc))
        check(name, ok, str(exc))
    except Exception as exc:  # noqa: BLE001
        check(name, False, f"异常类型不对：{type(exc).__name__}: {exc}")
    else:
        check(name, False, "未拒绝非法输入")


def main() -> int:
    # ---- 1) 端点登记 ----
    check("谱函数端点 SPFC", mdt.SPECTRUM_ENDPOINTS["function"] == "/db/SPFC")
    check("谱工况端点 SPLC", mdt.SPECTRUM_ENDPOINTS["case"] == "/db/SPLC")
    check("不使用旧 SPECTR", "SPECTR" not in mdt.SPECTRUM_ENDPOINTS["function"].upper()
          and "SPECTR" not in mdt.SPECTRUM_ENDPOINTS["case"].upper())

    # ---- 2) SPFC 契约与往返 ----
    pts = [(0.5, 1.0), (1.0, 2.5), (2.0, 1.5)]
    sc = SpectrumCase(name="RS_JTG", direction="X",
                      points=[SpectrumPoint(T=t, sa=sa) for t, sa in pts])
    p2 = mdt.build_spfc_payload(sc, name="RS_JTG", grav=9.80665)
    blk = p2["Assign"]["1"]
    check("SPFC 顶层 Assign 与官方字段",
          set(p2) == {"Assign"} and blk["NAME"] == "RS_JTG"
          and blk["iTYPE"] == 2 and blk["iMETHOD"] == 0
          and blk["SCALE"] == 1.0 and close(blk["GRAV"], 9.80665)
          and close(blk["DRATIO"], 0.05) and "aFUNC" in blk)
    check("iTYPE=2 写绝对加速度 m/s²",
          all(close(row["VALUE"], sa) for row, (_, sa) in zip(blk["aFUNC"], pts)))
    got2 = mdt.parse_spfc_payload(p2)
    check("SPFC iTYPE=2 往返一致",
          got2["RS_JTG"]["no"] == "1"
          and all(close(a, c) and close(b, d)
                  for (a, b), (c, d) in zip(got2["RS_JTG"]["points"], pts)))
    check("GET /db/SPFC 顶层形态可解析",
          mdt.parse_spfc_payload({"SPFC": {"1": blk}}) == got2)
    check("NX 2026 iTYPE=2 回读 GRAV=0 兼容",
          mdt.parse_spfc_payload({"SPFC": {"1": dict(blk, GRAV=0)}})["RS_JTG"]["points"]
          == got2["RS_JTG"]["points"])

    p1 = mdt.build_spfc_payload(sc, name="RS_NORM", i_type=1, grav=9.80665)
    check("iTYPE=1 写归一化 Sa/GRAV",
          all(close(row["VALUE"], sa / 9.80665)
              for row, (_, sa) in zip(p1["Assign"]["1"]["aFUNC"], pts)))
    got1 = mdt.parse_spfc_payload(p1)
    check("iTYPE=1 回读乘 GRAV 还原 m/s²",
          all(close(a, c) and close(b, d)
              for (a, b), (c, d) in zip(got1["RS_NORM"]["points"], pts)))

    p_scaled = mdt.build_spfc_payload(sc, name="RS_SCALED", scale=2.0)
    check("SCALE 在回读中显式生效",
          all(close(b, 2.0 * sa) for (_, b), (_, sa) in
              zip(mdt.parse_spfc_payload(p_scaled)["RS_SCALED"]["points"], pts)))

    # ---- 3) SPLC 契约与往返 ----
    sp = mdt.build_splc_payload(
        "RS_X", spectrum_names=["RS_JTG", "RS_NORM"],
        direction="XY", angle=0.0, combination="SRSS")
    sb = sp["Assign"]["1"]
    check("SPLC 顶层 Assign 与官方字段",
          set(sp) == {"Assign"} and sb["NAME"] == "RS_X"
          and sb["DIR"] == "XY" and sb["ANGLE"] == 0.0
          and sb["SCALE"] == 1.0 and sb["PMFT"] == 1.0
          and sb["aFUNCNAME"] == ["RS_JTG", "RS_NORM"]
          and sb["INTERP"] == "LINEAR" and sb["COMTYPE"] == "SRSS"
          and sb["bADDSIGN"] is False)
    check("SPLC 往返一致",
          mdt.parse_spfc_payload(p2) and
          mdt.parse_splc_payload(sp)["RS_X"]["COMTYPE"] == "SRSS")
    check("GET /db/SPLC 顶层形态可解析",
          mdt.parse_splc_payload({"SPLC": {"1": sb}}) == mdt.parse_splc_payload(sp))
    sp_cqc = mdt.build_splc_payload("RS_Z", spectrum_names=["RS_JTG"],
                                    direction="Z", combination="CQC",
                                    cqc_ratio=0.05)
    check("CQC 显式 CQCRATIO",
          sp_cqc["Assign"]["1"]["CQCRATIO"] == 0.05
          and sp_cqc["Assign"]["1"]["DIR"] == "Z")
    for combo in ("ABS", "Linear"):
        check(f"组合方式 {combo}",
              mdt.build_splc_payload("RS_A", spectrum_names=["RS_JTG"],
                                     combination=combo)["Assign"]["1"]["COMTYPE"] == combo)

    # ---- 4) 负例 ----
    rejects("拒绝空谱点", lambda: mdt.build_spfc_payload([], name="E"))
    rejects("拒绝重复周期", lambda: mdt.build_spfc_payload([(1.0, 1.0), (1.0, 2.0)]))
    rejects("拒绝零周期", lambda: mdt.build_spfc_payload([(0.0, 1.0)]))
    rejects("拒绝负谱加速度", lambda: mdt.build_spfc_payload([(1.0, -1.0)]))
    rejects("拒绝 NaN 谱加速度", lambda: mdt.build_spfc_payload([(1.0, float("nan"))]))
    rejects("拒绝非法 iTYPE", lambda: mdt.build_spfc_payload(pts, i_type=3))
    rejects("拒绝非法 GRAV", lambda: mdt.build_spfc_payload(pts, grav=0.0))
    rejects("拒绝 DRATIO≥1", lambda: mdt.build_spfc_payload(pts, damping=1.0))
    rejects("拒绝空函数名", lambda: mdt.build_spfc_payload(pts, name="  "))
    rejects("拒绝空 SPFC 表", lambda: mdt.parse_spfc_payload({"Assign": {}}))
    rejects("拒绝重复谱函数名", lambda: mdt.parse_spfc_payload(
        {"Assign": {"1": dict(blk), "2": dict(blk)}}))
    rejects("拒绝速度/位移谱回读", lambda: mdt.parse_spfc_payload(
        {"Assign": {"1": dict(blk, iTYPE=3)}}))
    rejects("拒绝非法 SPLC 方向", lambda: mdt.build_splc_payload(
        "RS", spectrum_names=["RS_JTG"], direction="YX"))
    rejects("拒绝非法 COMTYPE", lambda: mdt.build_splc_payload(
        "RS", spectrum_names=["RS_JTG"], combination="ENVELOPE"))
    rejects("拒绝空 aFUNCNAME", lambda: mdt.build_splc_payload("RS", spectrum_names=[]))
    rejects("拒绝 CQC 缺 CQCRATIO", lambda: mdt.build_splc_payload(
        "RS", spectrum_names=["RS_JTG"], combination="CQC", cqc_ratio=0.0))
    rejects("拒绝空 SPLC 表", lambda: mdt.parse_splc_payload({"Assign": {}}))

    # ---- 5) 在线阻塞证据（不写成 PASS） ----
    if LIVE_REPORT.exists():
        rep = json.loads(LIVE_REPORT.read_text(encoding="utf-8"))
        check("在线报告如实登记阻塞状态",
              rep.get("status") == "BLOCKED_BY_MIDAS_ANALYSIS",
              str(rep.get("status")))
        check("在线 SPFC 回读一致", bool(rep.get("spfc_readback_ok")))
        check("在线 SPLC 回读一致", bool(rep.get("splc_readback_ok")))
        check("在线未宣称逐值对拍", rep.get("verdict") == "NOT_COMPARED")

    failed = [name for name, ok, _ in CHECKS if not ok]
    for name, ok, detail in CHECKS:
        if not ok:
            print(f"FAIL  {name}  {detail}")
    print(f"\n{len(CHECKS) - len(failed)}/{len(CHECKS)} Midas 反应谱契约层守卫通过")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
