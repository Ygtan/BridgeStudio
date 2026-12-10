"""探针：``/db/SECT`` 的**数值截面**能不能写进去（结论：不能）。

为什么要探：``t_composite.mct`` / ``t_beam_30m.mct`` / ``cfst_2sp*A.mct`` 的截面
来自 ``*SECT-PSCVALUE`` 的**显式数值**（如 ``A=0.8、Iyy=0.113542、Izz=0.0906667``），
是 T 梁 / CFST / 组合截面，**不是矩形**。而对拍脚本在 Midas 侧只能挂
``DBUSER + SHAPE=SB``（矩形），"由 A/IY 反解 H、B"对 T 梁不成立（反解出的 IZ
会差 3.6 倍）。所以这几类模型能不能逐值对拍，取决于 Midas 侧能不能直接吃
A/Iyy/Izz 六个数值。

本探针按"能不能骗过校验"的顺序逐组试，每组都回读，不让"返回 201"冒充分成功：

1. 先回读一个**已知可写**的 ``DBUSER + SB``，拿到真实的嵌套结构与字段名 ——
   官方 Python 文档只给对象属性名、不给 payload，这是唯一可靠的信息源；
2. 再试数值截面的所有可想到的写法（``SECTTYPE`` × ``SHAPE`` × ``vSIZE`` 位数）。

实测结论（2026-12-10，Midas 通道 ``FORCE=TONF DIST=M``）：

===========================  ==========================================
写法                          返回
===========================  ==========================================
``VALUE`` + ``SHAPE=VALUE``   「截面号 1 的截面形状错误或程序不支持」
``VALUE`` + 无 SHAPE / NONE   同上
``VALUE`` + ``SHAPE=SB``      「截面输入数据有错误」
``VAL`` + ``SHAPE=VAL``       ``Wrong Field``
``USER`` + ``SHAPE=VALUE/SB`` ``Wrong Field``
``DBUSER`` + ``SB`` + 6位数   「截面尺寸输入有错误」
``DBUSER`` + ``SHAPE=VALUE``  「截面尺寸输入有错误」
===========================  ==========================================

即 **数值截面在 API 侧完全不可写**。矩形的 ``DBUSER+SB`` 可以（回读
``vSIZE`` 是 **10 位**、带 ``DATATYPE: 2``，且**不回算** ``AREA/Iyy/Izz``）。
因此非矩形模型只能走 ``.mct`` 文本导入，只能验到"能求解"，不能逐值对拍。

用法：``python cases/_probe_sect_numeric.py``
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from console_utf8 import setup_console

setup_console()

from midas_api_client import MidasAPI

TONF = 9806.65
A, IYY, IZZ, IXX = 0.8, 0.113542, 0.0906667, 0.2042


def _dump(tag: str, obj, limit: int = 500) -> None:
    print(f"  {tag}: {json.dumps(obj, ensure_ascii=False)[:limit]}")


def _reset(api) -> None:
    try:
        api._req("DELETE", "/db/SECT", {}, timeout=60)
    except Exception as e:                       # noqa: BLE001
        print(f"  DELETE /db/SECT: {e}")


def step1_readback(api) -> bool:
    """先回读一个能成功写入的 DBUSER+SB，拿真实结构。"""
    print("=== [1] 基准：DBUSER + SB（已知可写），回读真实结构 ===")
    _reset(api)
    base = {"SECTTYPE": "DBUSER", "SECT_NAME": "S1",
            "SECT_BEFORE": {"OFFSET_PT": "CC", "SHAPE": "SB",
                            "USE_SHEAR_DEFORM": False,
                            "USE_WARPING_EFFECT": False,
                            "SECT_I": {"vSIZE": [0.6, 0.4, 0, 0, 0, 0, 0, 0],
                                       "BUILT_FLAG": 0}}}
    w = api._req("POST", "/db/SECT", {"Assign": {"1": base}}, timeout=120)
    _dump("写入", w.get("data"))
    if "error" in str(w.get("data")).lower():
        print("  [基准就失败] 无法继续")
        return False
    one = (api.get("SECT").get("data") or {}).get("SECT", {}).get("1") or {}
    _dump("回读", one, 900)
    vs = ((one.get("SECT_I") or {}).get("vSIZE") or [])
    print(f"  回读 vSIZE 位数 = {len(vs)}，DATATYPE = "
          f"{(one.get('SECT_BEFORE') or {}).get('DATATYPE')}")
    return True


def step2_numeric(api) -> None:
    """逐组试数值截面。"""
    print("\n=== [2] 数值截面：SECTTYPE × SHAPE × vSIZE 位数 ===")
    cases: list[tuple[str, str, str | None, int]] = [
        ("VALUE+VALUE+6位",     "VALUE",  "VALUE",  6),
        ("VALUE+VALUE+10位",    "VALUE",  "VALUE", 10),
        ("VALUE+无SHAPE+10位",  "VALUE",  None,    10),
        ("VALUE+NONE+10位",     "VALUE",  "NONE",  10),
        ("VALUE+SB+10位",       "VALUE",  "SB",    10),
        ("VAL+VAL+10位",        "VAL",    "VAL",   10),
        ("USER+VALUE+10位",     "USER",   "VALUE", 10),
        ("USER+SB+10位",        "USER",   "SB",    10),
        ("DBUSER+SB+6位数",     "DBUSER", "SB",     6),   # 给 A/I 而不是 H/B
        ("DBUSER+VALUE+10位",   "DBUSER", "VALUE", 10),
    ]
    for tag, stype, shape, nvals in cases:
        _reset(api)
        v = [A, 0.0, 0.0, IXX, IYY, IZZ, 0.0, 0.0, 0.0, 0.0][:nvals]
        before: dict = {"OFFSET_PT": "CC", "USE_SHEAR_DEFORM": False,
                        "USE_WARPING_EFFECT": False}
        if shape is not None:
            before["SHAPE"] = shape
        body = {"SECTTYPE": stype, "SECT_NAME": "S1", "SECT_BEFORE": before,
                "SECT_I": {"vSIZE": v, "BUILT_FLAG": 0}}
        try:
            w = api._req("POST", "/db/SECT", {"Assign": {"1": body}}, timeout=120)
            d = w.get("data")
        except Exception as e:                   # noqa: BLE001
            print(f"  {tag:<22} 异常：{e}")
            continue
        msg = json.dumps(d, ensure_ascii=False)
        bad = "error" in msg.lower()
        print(f"  {tag:<22} {'FAIL' if bad else 'OK  '}  {msg[:90]}")
        if bad:
            continue
        one = (api.get("SECT").get("data") or {}).get("SECT", {}).get("1") or {}
        vs = ((one.get("SECT_I") or {}).get("vSIZE") or [])
        print(f"  {'':<22}       回读 vSIZE = {vs}")
        if vs:
            head6 = vs[:6]
            want = [A, 0.0, 0.0, IXX, IYY, IZZ]
            same = all(abs(p - q) <= 1e-6 * max(1.0, abs(q))
                       for p, q in zip(head6, want))
            print(f"  {'':<22}       前 6 位 = [A,0,0,Ixx,Iyy,Izz]? {same}")


def main() -> int:
    api = MidasAPI(timeout=120)
    info = api.get("UNIT")
    if "client does not exist" in str(info.get("data")):
        print("[ABORT] 云端未挂 client：Midas「工具 → API 设置」点连接")
        return 4
    print("UNIT:", json.dumps(info.get("data"), ensure_ascii=False))

    if not step1_readback(api):
        return 5
    step2_numeric(api)
    print("\n判读：若 [2] 全部 FAIL → 数值截面不可写，非矩形模型只能走 .mct 导入。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
