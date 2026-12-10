# -*- coding: utf-8 -*-
"""用 Midas 本体验证「外部 .mct 文件」的导入链（第三方文件，非自有算例）。

为什么需要这个脚本
------------------
`mct_io` 以前的验收一直是"拿本程序自己导出的 .mct 再读回来"——那是自证，
测不出真实文件的写法差异。从 GitHub 取的 9 个第三方 MCT（悬索桥、装配式 T 梁、
CFST、刚架、梁桥）里，旧版**一个都导不进**（全部 0 个可用单元）。修完之后
要证明两件事，缺一不可：

1. **导进来的模型是"对的"**，不只是"能算"：几何、约束、截面特性、荷载
   都要与 Midas 一致；
2. **折算出的荷载是"对的"**：Midas 把梁上均布荷载当单元对象，FEM-Eigen 3D
   阶段求解器只认节点力，中间那一步等效折算必须与闭式固端力同值。

本脚本验第 1 件：把同一个 .mct 双路重建（FEM 解析 vs MAPI 逐条写 Midas），
Midas 侧**用 DBUSER + SB 让 Midas 自己算截面特性**，FEM 侧用 `_dbuser_rect`
反算，两边各算各的，最后比位移——一致性同时证明几何、约束、SB 反算都对。

第 2 件由 `verify_mct_load_transfer.py` 用闭式解独立验（悬臂 UDL / 梯形 / 自重）。

口径与边界
----------
* Midas 侧施加的是**本程序折算出的等效节点力**（`/db/CNLD`），不是 Midas 的
  `/db/BMLD`：实测 `/db/BMLD` 的 JSON 字段对不上（各种组合都返 ``Wrong Field``，
  官方 Python 文档只给对象属性名、不给 payload）。因此本脚本**不主张**
  "Midas 梁荷载 ≡ FEM 折算"，只主张"同一组节点力下两边同解"。
* 只做线弹性静力、小位移；模型必须约束充分（`beam_bridge.mct` 的原始文件
  只约束平动，本身就是机构，不进本对拍）。
* 单位：Midas 通道当前是 TONF/m，脚本内部统一换算，结果表按 m/N 读回。
* **轴系**：FEM 侧用 ``align_vertical_axes=True`` 导入（竖向构件的 IY/IZ 互换），
  因为本内核与 Midas 对沿全局 Z 构件的局部轴相差绕杆轴 −90°，见
  ``mct_io._axis_convention_warning`` 与 ``cases/_probe_sb_axis.py`` 的实测。
  因此**两侧的截面描述不是同一份**：Midas 侧用文件原始的 ``SB(H,B)``，
  FEM 侧用互换后的实常数。这个互换让矩形截面的 H/B 在 FEM 里换了方向——
  位移与杆端力可逐值对拍，**应力方向不可**。

  > 两个被实测逼出来的坑，写在这里省得下次再踩：
  > 1. ``/db/CONS`` 的 ``CONSTRAINT`` 串**必须 7 位**，前 6 位左对齐对应
  >    DX,DY,DZ,RX,RY,RZ，**第 7 位才是补位**。把 0 补在**开头**会把 DX 的
  >    约束挤掉，平滑方向的轴力无处可去 → 位移发散到 1e11~1e12 且不报错。
  > 2. 一个 Midas 会话连续 ``/doc/new`` + ``/doc/anal`` 到第 6~7 个文档后，
  >    ``/post/table`` 会一律报 ``no analysis result``（但 ``.OUT``/``.CA1``
  >    照写）。解法是**只建一个文档**、每个算例前 ``DELETE /db/*`` 清表重建。
  >    本脚本一个进程只做一个文件，不受影响；批量对拍必须按这个办法写。

用法::

    C:/Users/user/anaconda3/python.exe cases/midas_verify_external_mct.py frame_a.mct
    ... --offline        # 只做解析 + FEM 求解，不连 Midas
    ... --no-align       # 关掉轴系对齐（复现"没对齐时差多少"）
"""

from __future__ import annotations

import argparse
import json
import sys
import warnings
from pathlib import Path

warnings.filterwarnings("ignore")

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import mct_io                                    # noqa: E402
import solver_3d                                 # noqa: E402

TONF = 9806.65
OUT = ROOT / "out" / "midas_ext"


def rows_of(data) -> list[dict]:
    if isinstance(data, dict):
        for v in data.values():
            if isinstance(v, dict) and "HEAD" in v and "DATA" in v:
                return [dict(zip(v["HEAD"], r)) for r in v["DATA"]]
    return []


def build_midas(api, model, mcb: Path) -> tuple[dict, list[str]]:
    """按 ModelSpec3D 在 Midas 里重建同一模型。返回 (步骤日志, 告警)。"""
    log: list[dict] = []

    def post(path: str, body: dict, must: bool = True) -> bool:
        r = api._req("POST", path, body, timeout=120)
        bad = r["status"] >= 400 or "error" in str(r["data"]).lower()
        log.append({"step": path, "status": r["status"], "bad": bad,
                    "data": str(r["data"])[:140]})
        return not bad

    api._req("POST", "/doc/new", {}, timeout=60)

    # 材料：USER 显式 E（TONF/m²）。FORCE=TONF 时 E 必须一起换算。
    mats = {}
    for m in model.materials:
        mats[str(m.id)] = {"TYPE": "USER", "NAME": f"M{m.id}",
                           "PARAM": [{"P_TYPE": 2,
                                      "ELAST": round(m.E / TONF, 6),
                                      "POISN": 0.2, "THERMAL": 1.0e-5,
                                      "DEN": round(m.dens * TONF, 6),
                                      "MASS": 0.0}]}
    post("/db/MATL", {"Assign": mats})

    # 截面：DBUSER + SB(H, B)，让 Midas 自己算 A/I —— 与 FEM 的闭式反算互相独立
    secs = {}
    notes: list[str] = []
    for r in model.reals:
        # 从反算值反推 H、B：IY = B H³/12、IZ = H B³/12
        # H = sqrt(12 IY / B)，B = sqrt(12 IZ / H) → 直接用面积与两者关系更稳
        # 这里直接用 A 与 IY/IZ 解：B·H=A 且 B H³/12=IY → H²=12 IY/A
        h = (12.0 * r.IY / r.A) ** 0.5
        b = r.A / h
        secs[str(r.id)] = {"SECTTYPE": "DBUSER", "SECT_NAME": f"S{r.id}",
                           "SECT_BEFORE": {"OFFSET_PT": "CC", "SHAPE": "SB",
                                           "USE_SHEAR_DEFORM": False,
                                           "USE_WARPING_EFFECT": False,
                                           "SECT_I": {"vSIZE": [round(h, 9), round(b, 9),
                                                                0, 0, 0, 0, 0, 0],
                                                      "BUILT_FLAG": 0}}}
        notes.append(f"截面 {r.id} → SB H={h:.6g} B={b:.6g}（由 A/IY/IZ 反解）")
    post("/db/SECT", {"Assign": secs})

    nodes = {}
    for n in model.nodes:
        nodes[str(n.id)] = [n.x, n.y, n.z]
    post("/db/NODE", {"Assign": {k: {"X": v[0], "Y": v[1], "Z": v[2]}
                                 for k, v in nodes.items()}})

    # 单元类型映射：ModelSpec3D 用 CABLE，Midas 的对应词是 TENSTR，但
    # **TENSTR 在 API 侧不可写**（返「[错误] 发现错误，将数据单元输入给了单元号 1」，
    # 不是 Wrong Field —— 名字被接受、缺字段；EXVAL/L0/LTYPE/TENS 都试过无效，
    # 见 cases/_probe_midas_tensr.py）。而本程序线性内核本来就把 CABLE 当 TRUSS
    # 处理（solver_3d.py 有显式告警"可压"），所以用 **TRUSS 才是口径对等**的写法：
    # 两侧都是线弹性桁架，解应当逐值相同。写成 "CABLE" 会直接 Wrong Field。
    _MIDAS_TYPE = {"BEAM": "BEAM", "BEAM7": "BEAM", "TRUSS": "TRUSS",
                   "CABLE": "TRUSS"}
    kind = {t.id: _MIDAS_TYPE.get(t.kind, t.kind) for t in model.etypes}
    emap = {}
    for e in model.elements:
        et = next(t for t in model.etypes if t.id == e.etype)
        emap[str(e.id)] = {"TYPE": kind[et.id], "MATL": et.mat, "SECT": et.real,
                           "NODE": [e.n1, e.n2], "ANGLE": 0.0}
    post("/db/ELEM", {"Assign": emap})

    post("/db/GRUP", {"Assign": {"1": {"NAME": "SG1", "P_TYPE": 0,
                                       "N_LIST": [n.id for n in model.nodes],
                                       "E_LIST": [e.id for e in model.elements]}}})
    post("/db/BNGR", {"Assign": {"1": {"NAME": "BG1", "AUTOTYPE": 0}}})
    post("/db/STLD", {"Assign": {"1": {"NAME": "P1", "TYPE": "D", "DESC": "all"}}})
    post("/db/LDGR", {"Assign": {"1": {"NAME": "LG1", "LCNAME": ["P1"]}}})

    # 约束：FEM 存的是自由度闭区间 → 还原 6 位串 → API 长度校验要 7 位
    #
    # 7 位串的语义由 `cases/_probe_cons_str.py` 的最小悬臂标定确定，**不是猜的**：
    #   "111111" (6 位)  → /db/CONS 被整条丢弃，/doc/anal 报「边界条件 没有定义」
    #   "0111111"       → 根部 DX = 9.807e11（DX 没被约束住，刚体位移）
    #   "1111111"       → 根部 DX = 0、端部 DX = PL/EA 且比值 1.0000
    #   "1111110"       → 同上（末位取 0 结果不变）
    # 结论：前 6 位**左对齐**对应 DX,DY,DZ,RX,RY,RZ，**第 7 位是补位、内容不参与**。
    # 曾经的错误写法是把占位补在开头（"0"+bits），等于把 DX 的约束位挤掉 ——
    # 平滑方向的单元一旦轴力无处可去就发散到 1e12 量级，而且不报任何错。
    #
    # **同一节点的多条 boundary 必须先合并成一条 ITEMS**：ModelSpec3D 允许用
    # 多个闭区间描述同一节点的约束（例如索/桁架模型的自由端要分别约束
    # DY、DZ、RX..RZ，因为 TRUSS 只提供轴向刚度）。旧写法给每个 boundary 各发
    # 一条 ITEMS，Midas 对"同节点多条 ITEMS"逐条静默失败（返回 200、内容丢弃），
    # 症状与 CNLD 那次一模一样：位移全 0、判据只报"相对偏差 1.0"。
    # 三个缆索算例全部踩中（C1 节点 2 有 3 条、C2 节点 3 有 2 条、C3 节点 4 有 3 条），
    # 而 frame_a/frame_b/g11zero 每个节点只有 1 条，所以之前没暴露。
    cons_bits: dict[str, list[str]] = {}
    for b in model.boundaries:
        bits = cons_bits.setdefault(str(b.node), ["0"] * 6)
        for d in range(b.dofs[0], b.dofs[1] + 1):
            if 1 <= d <= 6:
                bits[d - 1] = "1"
    for node, bits in cons_bits.items():
        post("/db/CONS", {"Assign": {node: {"ITEMS": [
            {"ID": 1, "GROUP_NAME": "BG1", "CONSTRAINT": "".join(bits) + "0"}]}}})

    # 荷载：直接用 FEM 阶段里的全部节点力（含折算后的梁荷载/自重）。
    # 必须**按节点合并成一条 ITEMS**：Midas 对"同一节点多条 ITEMS、每条只填
    # 一个分量、其余填空零"返回「荷载值输入有错误」，且是逐条静默失败。
    # frame_a（每节点 1~2 个分量）侥幸没踩到，g11zero（33 节点/99 个分量）
    # 直接失败 29/33 条 → Midas 侧零荷载、位移全 0，判决却只报"相对偏差 1.0"。
    _DOF_NAME = {1: "FX", 2: "FY", 3: "FZ", 4: "MX", 5: "MY", 6: "MZ"}
    acc: dict[str, dict[str, float]] = {}
    for st in model.stages:
        for ld in st.loads:
            d = acc.setdefault(str(ld.node), {k: 0.0 for k in _DOF_NAME.values()})
            d[_DOF_NAME[ld.dof]] += ld.value / TONF
    for node, comp in acc.items():
        post("/db/CNLD", {"Assign": {node: {"ITEMS": [
            {"ID": 1, "LCNAME": "P1", "GROUP_NAME": "LG1",
             **{k: round(v, 6) for k, v in comp.items()}}]}}})

    post("/db/STAG", {"Assign": {"1": {"NAME": "CS1", "DURATION": 0.0,
                                       "bSV_RSLT": True,
                                       "ACT_ELEM": [{"GRUP_NAME": "SG1", "AGE": 0.0}],
                                       "ACT_BNGR": [{"BNGR_NAME": "BG1",
                                                     "POS": "ORIGINAL"}],
                                       "ACT_LOAD": [{"LOAD_NAME": "LG1",
                                                     "DAY": "FIRST"}]}}})
    post("/doc/saveas", {"Argument": str(mcb)})
    return {"log": log}, notes


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("mct", nargs="?", default="frame_a.mct")
    ap.add_argument("--offline", action="store_true")
    ap.add_argument("--no-align", action="store_true",
                    help="关掉竖向构件轴系对齐（用来复现'没对齐时差多少'）")
    a = ap.parse_args()

    path = OUT / a.mct if not Path(a.mct).is_absolute() else Path(a.mct)
    if not path.is_file():
        print(f"[ABORT] 找不到 {path}")
        return 2

    align = not a.no_align
    print(f"[1] 解析 {path.name}" + ("" if align else "（不做轴系对齐）"))
    # 两份解析来自同一份文件：
    #   raw  —— 文件里字面的截面描述，**Midas 侧用它重建**（Midas 按自己的轴系解释）；
    #   imp  —— 轴系对齐后的模型，**FEM 侧用它求解**（否则竖向构件的 IY/IZ 与
    #           Midas 换了方向用，见 mct_io._axis_convention_warning）。
    raw = mct_io.read_mct(str(path))
    imp = raw if not align else mct_io.read_mct(str(path),
                                                align_vertical_axes=True)
    if not imp.ok:
        print("  [ABORT] 导入失败：")
        for e in imp.errors[:6]:
            print("   -", e)
        return 3
    m = imp.model
    mr = raw.model
    vert = mct_io.vertical_beam_elements(mr)
    print(f"  节点 {len(m.nodes)}、单元 {len(m.elements)}、节点力 "
          f"{sum(len(s.loads) for s in m.stages)}、阶段 {len(m.stages)}、"
          f"沿 Z 的梁 {len(vert)}")
    for n in imp.notes:
        if "轴系对齐" in n:
            print("   ", n)

    print("[2] FEM 求解")
    res = solver_3d.solve(m, kind="grillage3d")
    fem = {k: v[0] for k, v in res.disp.items()}
    print(f"  ok={res.ok}  最大 |u| = {max(abs(v) for v in fem.values()):.6e} m")

    if a.offline:
        print(json.dumps({"nodes": len(m.nodes), "max_u":
                          max(abs(v) for v in fem.values())}, ensure_ascii=False))
        return 0

    print("[3] Midas 重建")
    from midas_api_client import MidasAPI
    api = MidasAPI(timeout=300)
    if "client does not exist" in str(api.get("UNIT")["data"]):
        print("  [ABORT] 云端未挂 client：Midas「工具 → API 设置」点连接")
        return 4
    mcb = OUT / f"{path.stem}_verify.mcb"
    # 覆盖已存在的 .mcb 会让 Midas 弹"是否替换"，API 侧表现为结果没落盘
    if mcb.exists():
        mcb.unlink()
    got, sec_notes = build_midas(api, mr, mcb)
    for n in sec_notes:
        print("   ", n)
    bad = [x for x in got["log"] if x["bad"]]
    print(f"  写入步骤 {len(got['log'])}，异常 {len(bad)}")
    for x in bad[:4]:
        print(f"   ! {x['step']}: {x['data']}")

    print("[4] Midas 分析")
    r = api._req("POST", "/doc/anal", {}, timeout=600)
    if "complete" not in str(r["data"]).lower():
        print("  [STOP] 分析未被接受：", str(r["data"])[:120])
        return 5

    print("[5] 读位移并逐节点比较")
    arg = {"TABLE_NAME": "cmp", "TABLE_TYPE": "DISPLACEMENTG",
           "LOAD_CASE_NAMES": ["P1(ST)"],
           "STYLES": {"FORMAT": "Scientific", "PLACE": 12},
           "COMPONENTS": ["Node", "DX", "DY", "DZ", "RX", "RY", "RZ"],
           "UNIT": {"DIST": "M", "FORCE": "N"}}
    rows = rows_of(api._req("POST", "/post/table", {"Argument": arg},
                            timeout=180)["data"])
    if not rows:
        print("  [STOP] 位移表为空")
        return 6

    table, worst = [], 0.0
    DOFS = ((1, "DX"), (2, "DY"), (3, "DZ"), (4, "RX"), (5, "RY"), (6, "RZ"))
    for row in rows:
        try:
            nid = int(float(row["Node"]))
        except (KeyError, TypeError, ValueError):
            continue
        for dof, key in DOFS:
            midas = float(row.get(key, 0) or 0)
            mine = fem.get((nid, dof), 0.0)
            den = max(abs(midas), abs(mine), 1e-12)
            rel = abs(midas - mine) / den
            # 两侧都"实质为零"时相对误差没有意义，按 0 处理
            if abs(midas) < 1e-14 and abs(mine) < 1e-14:
                rel = 0.0
            worst = max(worst, rel)
            table.append({"node": nid, "dof": dof, "midas": midas,
                          "fem": mine, "rel": rel})
    table.sort(key=lambda x: -x["rel"])
    print(f"  比较 {len(table)} 个自由度，最差相对偏差 {worst:.3e}")
    for x in table[:5]:
        print(f"   node {x['node']:3d} dof{x['dof']}  midas {x['midas']:+.9e}  "
              f"fem {x['fem']:+.9e}  rel {x['rel']:.2e}")
    # 阈值 1e-5 而不是 1e-6：内核摘要与 Midas 结果表**都只给 6~7 位有效数字**
    # （实测 frame_a 的 FEM 端值 −1.657750000e-01，Midas 端 −1.657745463e-01，
    #  差 4.5e-7 全部落在末位舍入里）。比这更紧的容差测的是输出位数。
    verdict = "PASS" if worst <= 1e-5 else ("WARN" if worst <= 1e-3 else "FAIL")

    out = {"file": path.name, "nodes": len(m.nodes),
           "elements": len(m.elements), "worst_rel": worst,
           "verdict": verdict, "table": table,
           "vertical_beams": vert, "align_vertical_axes": align,
           "steps": got["log"], "section_notes": sec_notes,
           "boundary": "Midas 侧施加的是 FEM 折算出的等效节点力（CNLD），"
                       "不是 Midas 的 /db/BMLD；不主张 Midas 梁荷载 ≡ FEM 折算。"
                       "FEM 侧启用了 align_vertical_axes（竖向构件 IY/IZ 互换），"
                       "该互换使矩形截面的 H/B 在 FEM 里换了方向：位移与杆端力"
                       "可对拍，应力方向不可"}
    js = OUT / f"verify_{path.stem}.json"
    js.write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"  {verdict}  →  {js.relative_to(ROOT)}")
    return 0 if verdict == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
