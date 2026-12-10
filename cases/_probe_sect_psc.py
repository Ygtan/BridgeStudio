"""探针：Midas ``/db/SECT`` 是否有**数值/参数化**截面类型可写。

为什么还要再探一次
------------------
``cases/_probe_sect_numeric.py`` 已证 ``SECTTYPE`` ∈ {``VALUE``, ``VAL``, ``USER``}
全部不可写，``DBUSER+SB``（矩形 H,B）可写。但 ``DBUSER+SB`` 只有 2 个尺寸自由度，
反解不出 T 梁 / CFST / 组合截面的 ``(A, Iyy, Izz)`` 三个量 —— 所以那批模型只能
"能求解"、不能逐值对拍。

Midas Civil 的界面上确实有一类**参数化/数值截面**（PSC 值、数值型截面），对应的
``.mct`` 写法就是 ``*SECT-PSCVALUE``（本程序的导入器已经能解析）。若 API 也能写，
T 梁那批就能进对拍。本探针只试 ``SECTTYPE`` 的候选字符串组合，不改任何模型。

已知约束（来自 ``references/pitfalls.md``）
-------------------------------------------
* ``/db/SECT`` 写入前先 ``DELETE /db/SECT``，否则同号截面互相干扰；
* 回读只回**输入参数**，不回算刚度 —— 判据必须比对输入而非"算出来的 A"；
* 任何 ``Wrong Field`` 都是 schema 不认这个字段名，不是值错。

结果（2026-12-10 实测）
-----------------------
* ``SECTTYPE`` ∈ {``PSC``, ``COMPOSITE``}、``DBUSER+SHAPE`` ∈ {``PSC``, ``T``, ...}
  报的是 **「截面尺寸输入有错误」**，**不是** ``Wrong Field`` —— 说明这些类型名 /
  形状码被 schema **接受**，只是 ``vSIZE`` 的内容不是它期望的尺寸序列；
* 其余候选（``PSCVALUE``/``NUMERIC``/``PARAM``/``DB``/``SECT``/``VALUE_PSC``）一律
  ``Wrong Field``，即名字本身就不存在；
* ``DBUSER+SB`` 的 ``vSIZE`` 语义是 **(H, B)**，把 ``(A, 0, 0, Ixx, Iyy, Izz, 0, 0)``
  灌进去报「截面尺寸输入有错误」→ 不能借用 SB 走"数值截面"。

由于 ``vSIZE`` 必须**正好 8 位**（6 位、10 位都报「截面尺寸输入有错误」），且 T 形 /
PSC 值截面的尺寸序列未知（需要逐个穷举 + 物理标定才能确证），**本轮不做该标定**：
T 梁 / CFST / 组合截面模型只能走 ``.mct`` 导入，只能验到「能求解」，
不进入逐值对拍。这条边界登记在 ``cases/midas_validation_report.md`` §68.4。

运行：``python cases/_probe_sect_psc.py``
"""

from __future__ import annotations

import json
import sys
import warnings
from pathlib import Path

warnings.filterwarnings("ignore")
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from midas_api_client import MidasAPI  # noqa: E402

# t_composite.mct 里 *SECT-PSCVALUE 给出的真实数值（SI）
A = 0.8
IXX = 0.1800
IYY = 0.113542
IZZ = 0.0906667


_DUMPED = [False]


def _reset(api) -> None:
    try:
        api._req("DELETE", "/db/SECT", {}, timeout=60)
    except Exception as e:                       # noqa: BLE001
        print(f"  DELETE /db/SECT: {e}")


def _try(api, tag: str, body: dict) -> None:
    _reset(api)
    try:
        w = api._req("POST", "/db/SECT", {"Assign": {"1": body}}, timeout=120)
        d = w.get("data")
    except Exception as e:                       # noqa: BLE001
        print(f"  {tag:<26} 异常：{e}")
        return
    msg = json.dumps(d, ensure_ascii=False)
    bad = "error" in msg.lower() or "wrong" in msg.lower()
    print(f"  {tag:<26} {'FAIL' if bad else 'OK  '}  {msg[:80]}")
    if bad:
        return
    one = (api.get("SECT").get("data") or {}).get("SECT", {}).get("1") or {}
    sb = one.get("SECT_BEFORE") or {}
    vs = ((sb.get("SECT_I") or {}).get("vSIZE")
          or (one.get("SECT_I") or {}).get("vSIZE") or [])
    st = one.get("SECTTYPE") or sb.get("SHAPE")
    print(f"  {'':<26}       回读 SECTTYPE={st!r} SHAPE={sb.get('SHAPE')!r} "
          f"vSIZE={vs}")
    if not _DUMPED[0]:
        _DUMPED[0] = True
        print(f"  {'':<26}       完整回读: "
              f"{json.dumps(one, ensure_ascii=False)[:600]}")


def main() -> int:
    api = MidasAPI(timeout=120)
    info = api.get("UNIT")
    if "client does not exist" in str(info.get("data")):
        print("[ABORT] 云端未挂 client：Midas「工具 → API 设置」点连接")
        return 4
    print("UNIT:", json.dumps(info.get("data"), ensure_ascii=False))

    # 基准：确认 DBUSER+SB 仍可写（否则是通道问题，不是类型问题）
    print("\n=== [0] 基准 DBUSER+SB ===")
    _try(api, "DBUSER+SB", {
        "SECTTYPE": "DBUSER", "SECT_NAME": "S1",
        "SECT_BEFORE": {"OFFSET_PT": "CC", "SHAPE": "SB",
                        "USE_SHEAR_DEFORM": False,
                        "USE_WARPING_EFFECT": False,
                        "SECT_I": {"vSIZE": [0.6, 0.4, 0, 0, 0, 0, 0, 0],
                                   "BUILT_FLAG": 0}}})

    # vSIZE 必须**正好 8 位**：给 6 位报「截面尺寸输入有错误」，给 10 位也报同一句。
    # （回读时 Midas 自己回填成 10 位，那是输出格式，不是输入格式。）
    v10 = [A, 0.0, 0.0, IXX, IYY, IZZ, 0.0, 0.0]
    before = {"OFFSET_PT": "CC", "USE_SHEAR_DEFORM": False,
              "USE_WARPING_EFFECT": False}

    print("\n=== [1] SECTTYPE 其余候选（都给 8 位 vSIZE）===")
    for stype in ("PSC", "PSCVALUE", "PSC_VALUE", "VALUE_PSC", "NUMBER",
                  "NUMERIC", "PARAM", "DB", "COMPOSITE", "SECT"):
        _try(api, f"{stype}（无SHAPE）",
             {"SECTTYPE": stype, "SECT_NAME": "S1",
              "SECT_BEFORE": {**before,
                              "SECT_I": {"vSIZE": list(v10), "BUILT_FLAG": 0}}})

    print("\n=== [2] DBUSER + SHAPE 候选（形状码写成参数化截面名）===")
    for shape in ("PSC", "VALUE", "NUM", "USER", "T", "PSC-T"):
        _try(api, f"DBUSER+SHAPE={shape}",
             {"SECTTYPE": "DBUSER", "SECT_NAME": "S1",
              "SECT_BEFORE": {**before, "SHAPE": shape,
                              "SECT_I": {"vSIZE": list(v10), "BUILT_FLAG": 0}}})

    print("\n=== [3] 若类型不通，退一步问：SB 能不能只给 (A, Iyy, Izz) ===")
    # 万一 SB 的 vSIZE 语义其实是"通用截面特性"，6 位数就够（已在 numeric 探针试过 6 位，
    # 这里补 10 位并把 A/I 直接放进去，与 [0] 的 (H,B) 语义做对比）
    _try(api, "DBUSER+SB+8位A/I",
         {"SECTTYPE": "DBUSER", "SECT_NAME": "S1",
          "SECT_BEFORE": {**before, "SHAPE": "SB",
                          "SECT_I": {"vSIZE": list(v10), "BUILT_FLAG": 0}}})

    _reset(api)
    print("\n结论：OK 的那一行才可用于对拍；全部 FAIL 则 T 梁/CFST 类只能走 .mct 导入、"
          "只能验到「能求解」。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
