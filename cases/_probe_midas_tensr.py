"""探针：Midas 侧索单元（TENSTR）能不能建、能不能解、结果能不能读。

为什么先探这个
--------------
本程序的缆索模型（`build_suspension_3d` / `build_cable_stayed_3d`）返回
`ModelSpec3D`，`write_mct` 把 kind=CABLE 写成 Midas 的 ``TENSTR``
（`mct_io._KIND_TO_MIDAS`）。但 `cases/midas_verify_external_mct.py` 的
`build_midas` 直接把 `kind[et.id]`（即 ``"CABLE"``）当 TYPE 写进 `/db/ELEM`
—— 索模型一进去就是 ``Wrong Field``。

在动手改对拍脚本之前必须先确认三件事，否则改了也是白改：

1. `/db/ELEM` 的 TYPE 认 ``"TENSTR"`` 还是 ``"CABLE"``？
2. **无初拉力**的 TENSTR 在拉伸荷载下是否等价于 TRUSS（δ=PL/EA、N=P）？
   若是，缆索对拍就能走"线性静力 + 两侧都不加初拉力"这条干净路；
3. TENSTR 是**只受拉**：受压时是退出工作（位移发散）还是照算？
   这一点直接决定"能不能照抄梁的对拍口径"——本程序线性内核把 CABLE 当
   TRUSS 处理**可压**（`solver_3d.py:171` 有显式告警），Midas 只受拉。
  这个差别不是 bug，是**功能差异**，要单独定量。

用例（同一根水平索，L=10 m、A=0.001 m²、E=1.9e11 Pa 钢绞线）
------------------------------------------------------------
======== ======= =========== ============ ===================
用例     单元     荷载        期望位移      期望轴力
======== ======= =========== ============ ===================
1        TENSTR  FX=+1e5 N   +5.263158e-3   +1e5 N（拉）
2        TENSTR  FX=−1e5 N   只受拉→退出工作 / 发散  0
3        TRUSS   FX=+1e5 N   +5.263158e-3   +1e5 N
======== ======= =========== ============ ===================

闭式：``δ = PL/EA = 1e5×10/(1.9e11×0.001) = 5.263158e-03 m``。

单文档复用（跳过会话坑）
------------------------
一个会话连续 `/doc/new` 到第 6~7 个文档后 `/post/table` 一律 ``no analysis
result``（见 skill `references/pitfalls.md` 第 6 条）。这里**只建一个文档**，
每个用例前 ``DELETE /db/*`` 清表重建。

运行：``python cases/_probe_midas_tensr.py``
"""

from __future__ import annotations

import json
import sys
import warnings
from pathlib import Path

warnings.filterwarnings("ignore")
ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from midas_api_client import MidasAPI  # noqa: E402

TONF = 9806.65
OUT = ROOT / "out" / "midas_ext"

L = 10.0                 # 索长 m
A_SEC = 1.0e-3           # 面积 m²
E_PA = 1.9e11            # 钢绞线 Pa
P_N = 1.0e5              # 端部荷载 N
DELTA = P_N * L / (E_PA * A_SEC)   # 5.263158e-3 m

# SB 截面只需面积对：H = B = sqrt(A)
HB = A_SEC ** 0.5

DB_TABLES = ("MATL", "SECT", "NODE", "ELEM", "CONS", "CNLD", "STAG", "GRUP",
             "STLDCASE", "BODYLOAD", "BMLD", "PRES", "UNLOAD")


def rows_of(data) -> list[dict]:
    if isinstance(data, dict):
        for v in data.values():
            if isinstance(v, dict) and "HEAD" in v and "DATA" in v:
                return [dict(zip(v["HEAD"], r)) for r in v["DATA"]]
    return []


def reset(api) -> None:
    for t in DB_TABLES:
        try:
            api._req("DELETE", f"/db/{t}", {}, timeout=60)
        except Exception:                        # noqa: BLE001
            pass


#: TENSTR 只认名字、缺字段（报"发现错误"而非 Wrong Field）。按 mct 的
#: ``iEL, TYPE, iMAT, iPRO, iN1, iN2, ANGLE, iSUB, EXVAL`` 顺序，第 9 字段
#: 是 EXVAL（初拉力 / 无应力长度相关）。这里逐个试 API 认哪个字段名。
ELEM_EXTRA: dict = {}


def ELEM_BODY(etype: str) -> dict:
    b = {"TYPE": etype, "MATL": 1, "SECT": 1, "NODE": [1, 2], "ANGLE": 0.0}
    b.update(ELEM_EXTRA)
    return b


def build(api, etype: str, fx_tonf: float) -> list[dict]:
    """一节索：node1 全约束、node2 端部集中力。返回写入日志。"""
    reset(api)
    log: list[dict] = []

    def post(path: str, body: dict) -> bool:
        r = api._req("POST", path, body, timeout=120)
        bad = r["status"] >= 400 or "error" in str(r["data"]).lower()
        log.append({"step": path, "status": r["status"], "bad": bad,
                    "data": str(r["data"])[:120]})
        return not bad

    post("/db/MATL", {"Assign": {"1": {
        "TYPE": "USER", "NAME": "M1",
        "PARAM": [{"P_TYPE": 2, "ELAST": round(E_PA / TONF, 6),
                   "POISN": 0.3, "THERMAL": 1.2e-5, "DEN": 0.0, "MASS": 0.0}]}}})
    post("/db/SECT", {"Assign": {"1": {
        "SECTTYPE": "DBUSER", "SECT_NAME": "S1",
        "SECT_BEFORE": {"OFFSET_PT": "CC", "SHAPE": "SB",
                        "USE_SHEAR_DEFORM": False,
                        "USE_WARPING_EFFECT": False,
                        "SECT_I": {"vSIZE": [round(HB, 9), round(HB, 9),
                                             0, 0, 0, 0, 0, 0],
                                   "BUILT_FLAG": 0}}}}})
    post("/db/NODE", {"Assign": {"1": {"X": 0.0, "Y": 0.0, "Z": 0.0},
                                 "2": {"X": L, "Y": 0.0, "Z": 0.0}}})
    post("/db/ELEM", {"Assign": {"1": ELEM_BODY(etype)}})
    # 组：结构组 / 边界组 / 荷载工况 / 荷载组 —— 缺任何一个，后面的
    # CONS/CNLD/STAG 都会报 "Unknown Error" / "Not Found Key" / "Wrong Field"。
    # 这三条是第一版探针漏掉的，白跑了一轮。
    post("/db/GRUP", {"Assign": {"1": {"NAME": "SG1", "P_TYPE": 0,
                                       "N_LIST": [1, 2], "E_LIST": [1]}}})
    post("/db/BNGR", {"Assign": {"1": {"NAME": "BG1", "AUTOTYPE": 0}}})
    post("/db/STLD", {"Assign": {"1": {"NAME": "P1", "TYPE": "D", "DESC": "all"}}})
    post("/db/LDGR", {"Assign": {"1": {"NAME": "LG1", "LCNAME": ["P1"]}}})
    post("/db/CONS", {"Assign": {"1": {"ITEMS": [
        {"ID": 1, "GROUP_NAME": "BG1", "CONSTRAINT": "1111111"}]}}})
    post("/db/CNLD", {"Assign": {"2": {"ITEMS": [
        {"ID": 1, "LCNAME": "P1", "GROUP_NAME": "LG1",
         "FX": fx_tonf, "FY": 0.0, "FZ": 0.0,
         "MX": 0.0, "MY": 0.0, "MZ": 0.0}]}}})
    post("/db/STAG", {"Assign": {"1": {"NAME": "CS1", "DURATION": 0.0,
                                       "bSV_RSLT": True,
                                       "ACT_ELEM": [{"GRUP_NAME": "SG1", "AGE": 0.0}],
                                       "ACT_BNGR": [{"BNGR_NAME": "BG1",
                                                     "POS": "ORIGINAL"}],
                                       "ACT_LOAD": [{"LOAD_NAME": "LG1",
                                                     "DAY": "FIRST"}]}}})
    return log


def analyze(api, tag: str) -> tuple[dict, dict | None]:
    """跑分析 + 读位移。返回 ({节点: {DX..}}, 原始 r) 。"""
    r = api._req("POST", "/doc/anal", {}, timeout=600)
    ok = "complete" in str(r["data"]).lower()
    print(f"    /doc/anal → {'complete' if ok else str(r['data'])[:80]}")
    if not ok:
        return {}, r
    arg = {"TABLE_NAME": "t", "TABLE_TYPE": "DISPLACEMENTG",
           "LOAD_CASE_NAMES": ["P1(ST)"],
           "STYLES": {"FORMAT": "Scientific", "PLACE": 12},
           "COMPONENTS": ["Node", "DX", "DY", "DZ"],
           "UNIT": {"DIST": "M", "FORCE": "N"}}
    t = api._req("POST", "/post/table", {"Argument": arg}, timeout=180)
    rows = rows_of(t["data"])
    d = {}
    for row in rows:
        try:
            nid = int(float(row["Node"]))
        except (KeyError, TypeError, ValueError):
            continue
        d[nid] = {k: float(row.get(k, 0) or 0) for k in ("DX", "DY", "DZ")}
    return d, t


def read_axial(api) -> list[dict]:
    """试读索/桁架轴力表。表类型不可用时返回空并打印状态。"""
    for ttype in ("TRUSSFORCE", "TRUSS FORCE", "CABLENFORCE", "TENSTRFORCE"):
        try:
            r = api._req("POST", "/post/table", {"Argument": {
                "TABLE_NAME": "tf", "TABLE_TYPE": ttype,
                "LOAD_CASE_NAMES": ["P1(ST)"],
                "STYLES": {"FORMAT": "Scientific", "PLACE": 12},
                "COMPONENTS": ["Elem", "Axial"],
                "UNIT": {"DIST": "M", "FORCE": "N"}}}, timeout=120)
        except Exception as e:                   # noqa: BLE001
            print(f"    {ttype}: 异常 {str(e)[:60]}")
            continue
        rows = rows_of(r["data"])
        msg = str(r["data"])[:70]
        print(f"    {ttype}: {len(rows)} 行  {'' if rows else msg}")
        if rows:
            return rows
    return []


def run_case(api, tag: str, etype: str, fx_tonf: float) -> None:
    print(f"\n=== {tag}：TYPE={etype}  FX={fx_tonf:+.6f} TONF "
          f"({fx_tonf * TONF:+.3e} N) ===")
    log = build(api, etype, fx_tonf)
    bad = [x for x in log if x["bad"]]
    for x in bad:
        print(f"    ! {x['step']}: {x['data']}")
    if bad:
        return
    d, _ = analyze(api, tag)
    if not d:
        return
    dx2 = d.get(2, {}).get("DX")
    print(f"    node2 DX = {dx2:+.9e} m" if dx2 is not None else "    node2 无位移")
    if dx2 is not None and abs(fx_tonf) > 0:
        want = DELTA * (1 if fx_tonf > 0 else -1)
        rel = abs(dx2 - want) / max(abs(want), 1e-15)
        print(f"    闭式 PL/EA = {want:+.9e}  相对偏差 {rel:.3e}")
    ax = read_axial(api)


def main() -> int:
    api = MidasAPI(timeout=120)
    info = api.get("UNIT")
    if "client does not exist" in str(info.get("data")):
        print("[ABORT] 云端未挂 client：Midas「工具 → API 设置」点连接")
        return 4
    print("UNIT:", json.dumps(info.get("data"), ensure_ascii=False))
    print(f"几何：L={L} m、A={A_SEC} m²、E={E_PA:.3e} Pa；"
          f"闭式 δ=PL/EA={DELTA:.6e} m")

    # 清掉旧的 .mcb（saveas 覆盖已存在文件会让结果不落盘）
    for s in ("_tensr",):
        for ext in (".mcb", ".OUT", ".CA1"):
            p = OUT / f"{s}{ext}"
            if p.exists():
                p.unlink()

    api._req("POST", "/doc/new", {}, timeout=60)
    mcb = OUT / "_tensr.mcb"
    r = api._req("POST", "/doc/saveas", {"Argument": str(mcb)}, timeout=120)
    print("saveas:", str(r["data"])[:70])

    run_case(api, "0 TRUSS  拉伸（基准）", "TRUSS", P_N / TONF)
    # TENSTR 缺字段：逐个试 API 认的字段名
    for fname, fval in (("EXVAL", 0.0), ("L0", L), ("LTYPE", 0),
                        ("TENS", 0.0), ("INIT_TENS", 0.0)):
        ELEM_EXTRA.clear()
        ELEM_EXTRA[fname] = fval
        run_case(api, f"0 TENSTR +{fname}={fval}", "TENSTR", P_N / TONF)

    print("\n判读：")
    print("  · 用例 1 若 DX≈+5.263158e-3 → 无初拉力 TENSTR ≡ TRUSS，缆索对拍可走线性静力；")
    print("  · 用例 2 若位移发散/分析失败 → TENSTR 真只受拉，与 FEM（TRUSS 可压）是功能差异；")
    print("  · 若 TYPE='TENSTR' 返 Wrong Field → API 只认别的写法，需查 .mct 导入路径。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
