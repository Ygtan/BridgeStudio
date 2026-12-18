"""prestress_loss_profile_2d.py —— σl2(x) 沿程分布表（opt-in，设计辅助）。

背景与铁律
----------
2D 内核 `prestress_loss_output_2d.hpp` 在 opt-in `L2ANTI=1` 且存在摩擦时，
在全局 `[PRESTRESSLOSS2D]` 与阶段 `[PRESTRESSLOSS2D]`（`BASIS=2d_stage`）
行尾都追加四个中间量：

    LF=         反向摩擦影响长度 lf (m)
    DSL2D=      Δσd = σl1(l)/l (Pa/m)，锚固端摩擦梯度
    DSL2PEAK=   代表截面 x=0 的 σl2 峰值 Δσ (Pa)
    BRANCH=     1 = lf≤l（三角形），2 = lf>l（等腰梯形），0 = 未启用/无摩擦退化

本模块**只解析这四个量并按 JTG 3362-2018 附录 G 两支代数式展开采样**，
不重算 lf / Δσd / 峰值（那是内核 `computePrestressLosses` 唯一口径），
不反算束长 L（内核段不写 L，L 必须由调用方从模型 *PRESTRESS_LOSS 表
显式传入），不把沿程表接进 Pe / σpe / 任何求解结果。这是**设计辅助表**，
只描述锚具回缩损失沿管道的分布形状，程序不拿它再算一遍力学。

同源互核（同一批内核数字互相核对，不是第二套力学）
--------------------------------------------------
* 峰值：段内 DSL2PEAK == SL2（同一行代表值）；
* 锚点：展开式 σl2(0) == DSL2PEAK；
* 面积：数值积分 ∫₀ᴸ σl2 dx == DSL2D · LF²（附录 G 两支的 ΣΔl·Ep 恒等式，
  支1 三角形 ½·2Δσd·lf·lf，支2 梯形 Δσ′·l−Δσd·l²，两支同积 Δσd·lf²）。
任一不符 → 显式中文状态、拒绝出表；缺字段 / BRANCH=0 / 无 L 同理，
绝不补零、不摆空表、不静默套直线筋值。

默认关闭：不传 `l2_profile_txt` 时报告整章不出现，既有报告逐位不变。
"""

from __future__ import annotations

import re
from typing import Any

SECTION = "[PRESTRESSLOSS2D]"
SOURCE = ("FEM-Eigen 2D [PRESTRESSLOSS2D] 段中间量 + 模型 *PRESTRESS_LOSS 的 L "
          "→ JTG 3362-2018 附录 G 两支展开")
STAGE_SOURCE = ("FEM-Eigen 2D 阶段 [PRESTRESSLOSS2D] (<stem>.stage.loss.txt, "
                "BASIS=2d_stage) 中间量 + 模型 *PRESTRESS_LOSS 的 L "
                "→ JTG 3362-2018 附录 G 两支展开")

NOTE = (
    "σl2(x) 沿程分布是附录 G 反摩擦（L2ANTI=1）的设计辅助表，供复核锚具回缩"
    "损失沿管道的形状：支1（lf≤l）为三角形 σl2(x)=2Δσd(lf−x)，x>lf 取 0；"
    "支2（lf>l）为等腰梯形 σl2(x)=Δσ′−2Δσd·x。全部取自内核同一行的 "
    "LF/DSL2D/DSL2PEAK/BRANCH，束长 L 取模型录入值，本表不重算、不反推、"
    "不接进 σpe 或等效荷载 Pe（规范代表值仍取张拉端 x=0，Pe=P·σpe/σcon 不变）。"
    "σl2 代表值与三项互核（峰值=SL2、σl2(0)=峰值、积分=Δσd·lf²）任一不符即拒绝出表。"
)

# 四个可选中间量；只在内核写出时才解析，缺一即拒绝（不补零）。
L2_FIELDS = ("LF", "DSL2D", "DSL2PEAK", "BRANCH")
_ROW_RE = re.compile(r"^P(\d+)\s+(.*)$")
_STAGE_ROW_RE = re.compile(r"^STAGE(\d+)\s+P(\d+)\s+(.*)$")
_KV_RE = re.compile(r"([A-Z][A-Z0-9_]*)=([^\s]+)")

STATUS_TEXT: dict[str, str] = {
    "profile_not_requested": "本次未请求 σl2(x) 沿程分布（默认关闭），不出表、不补零。",
    "profile_unavailable": "未找到 example_mixed.exe；本次不做 σl2(x) 沿程分布，不出表、不补零。",
    "stage_profile_unavailable": "未找到 example_stage.exe；本次不做 2D 阶段 σl2(x) 沿程分布，不出表、不补零。",
    "profile_no_section": "结果文件没有 [PRESTRESSLOSS2D] 段，无法展开沿程分布，不出表。",
    "profile_kernel_error": "内核段写出 ERROR=，无反摩擦中间量，不出表。",
    "profile_no_l2anti": "本束未启用 L2ANTI 或摩擦退化为 BRANCH=0，内核没有反摩擦中间量；直线筋全跨均匀，无沿程形状可展开，不出表、不套零。",
    "profile_bad_row": "中间量字段缺失、非数值或分支非法，解析拒绝，不摆空表。",
    "profile_no_length": "模型未提供该束的束长 L；内核段不写 L，本模块不反算，拒绝出表。",
    "profile_bad_peak": "DSL2PEAK 与同段 SL2 不一致，同批数字互核失败，拒绝出表。",
    "profile_bad_anchor": "展开式 σl2(0) 与 DSL2PEAK 不一致，锚点互核失败，拒绝出表。",
    "profile_bad_area": "数值积分 ∫σl2 dx 与 Δσd·LF² 不一致，面积互核失败，拒绝出表。",
    "profile_bad_length": "束长 L 非正或 LF/L 关系与 BRANCH 不符，输入几何与中间量矛盾，拒绝出表。",
    "profile_ok": "σl2(x) 沿程分布：{n} 束，取自同段中间量按附录 G 展开，三项同批互核通过。",
}


def status_text(d: dict[str, Any] | None) -> str:
    d = d or {}
    st = str(d.get("status") or "profile_not_requested")
    text = STATUS_TEXT.get(st, "σl2(x) 沿程分布状态未知，不给表、不补零。")
    if st == "profile_ok":
        return text.format(n=len(d.get("profiles") or []))
    reason = d.get("reason")
    return text + (" 内核/模型信息：" + str(reason)[-200:] if reason else "")


def _fail(status: str, reason: str = "",
          source: str = SOURCE) -> dict[str, Any]:
    out: dict[str, Any] = {"status": status, "source": source, "profiles": []}
    if reason:
        out["reason"] = reason
    return out


def lengths_from_spec(spec: Any) -> dict[int, float]:
    """从 ``BridgeSpec`` 的非阶段 ``LOSSREF`` 束取 ``{束号: L(m)}``。

    内核 ``[PRESTRESSLOSS2D]`` 段不写束长 L；这里只读模型
    ``prestress_losses[loss_ref].l``，不由 LF/BRANCH 反推。缺失或非正 L
    不写入，交给 ``parse_profile`` 给显式中文状态。
    """
    out: dict[int, float] = {}
    tables = getattr(spec, "prestress_losses", None) or {}
    for ps in getattr(spec, "prestresses", None) or []:
        lref = int(getattr(ps, "loss_ref", 0) or 0)
        if lref <= 0 or lref not in tables:
            continue
        try:
            length = float(getattr(tables[lref], "l", 0.0) or 0.0)
        except (TypeError, ValueError):
            continue
        if length > 0.0:
            out[int(getattr(ps, "id", 0) or 0)] = length
    return out


def lengths_from_stage_spec(spec: Any) -> dict[tuple[int, int], float]:
    """从 ``BridgeSpec.stages[*].prestresses`` 取 ``{(阶段号, 束序号): L(m)}``。

    只收 ``loss_ref>0`` 的阶段束；键与内核 ``STAGE<n> P<id>`` 行一致，
    避免同束号跨阶段引用不同损失表时串值。
    """
    out: dict[tuple[int, int], float] = {}
    tables = getattr(spec, "prestress_losses", None) or {}
    for st in getattr(spec, "stages", None) or []:
        sid = int(getattr(st, "id", 0) or 0)
        for idx, ps in enumerate(getattr(st, "prestresses", None) or [], 1):
            lref = int(getattr(ps, "loss_ref", 0) or 0)
            if lref <= 0 or lref not in tables:
                continue
            try:
                length = float(getattr(tables[lref], "l", 0.0) or 0.0)
            except (TypeError, ValueError):
                continue
            if length > 0.0:
                out[(sid, idx)] = length
    return out


def _expand_rows(rows: list[dict[str, Any]],
                 lengths: dict[Any, float] | None,
                 n_samples: int,
                 source: str) -> dict[str, Any]:
    """把同批内核行展开为 σl2(x) 采样。

    2D 非阶段入口按 ``id`` 查束长；2D/3D 阶段入口按
    ``key=(阶段号, 束号)`` 查束长，避免同束号跨阶段对应不同损失表时串值。
    其余口径（三项互核、采样、状态文本）共用，公式仍只有附录 G 两支这一份。
    """
    profiles: list[dict[str, Any]] = []
    for r in rows:
        pid = r["id"]
        lf, dsd, peak, branch = (r["LF"], r["DSL2D"], r["DSL2PEAK"],
                                 r["BRANCH"])
        if branch not in (1.0, 2.0):
            return _fail("profile_bad_row", f"P{pid} BRANCH={branch} 非法", source)
        if not (lf > 0.0 and dsd > 0.0 and peak > 0.0):
            return _fail("profile_bad_row", f"P{pid} LF/DSL2D/DSL2PEAK 非正", source)
        # 峰值互核：同一行 DSL2PEAK 必须就是代表值 SL2。
        if abs(peak - r["SL2"]) > 1e-9 * max(1.0, abs(peak)):
            return _fail("profile_bad_peak",
                         f"P{pid} DSL2PEAK={peak} 与 SL2={r['SL2']} 不符", source)
        key = r.get("key", pid)
        L = (lengths or {}).get(key)
        if L is None and key != pid:
            L = (lengths or {}).get(pid)
        if L is None:
            return _fail("profile_no_length", f"P{pid} 缺 L", source)
        try:
            L = float(L)
        except (ValueError, TypeError):
            return _fail("profile_bad_length", f"P{pid} L 非数值", source)
        if not (L > 0.0):
            return _fail("profile_bad_length", f"P{pid} L={L} 非正", source)
        if branch == 1.0 and lf > L * (1.0 + 1e-9):
            return _fail("profile_bad_length",
                         f"P{pid} BRANCH=1 但 LF={lf}>L={L}", source)
        if branch == 2.0 and lf < L * (1.0 - 1e-9):
            return _fail("profile_bad_length",
                         f"P{pid} BRANCH=2 但 LF={lf}<L={L}", source)

        def sigma(x: float) -> float:
            if branch == 1.0:
                return 2.0 * dsd * (lf - x) if x <= lf else 0.0
            return peak - 2.0 * dsd * x  # 梯形；x∈[0,L] 恒为正

        # 锚点互核：σl2(0) == 峰值。
        if abs(sigma(0.0) - peak) > 1e-9 * max(1.0, abs(peak)):
            return _fail("profile_bad_anchor", f"P{pid} σl2(0) 与峰值不符", source)
        # 面积互核：梯形数值积分 == Δσd · LF²（附录 G 两支恒等式）。
        xs = [L * i / (n_samples - 1) for i in range(n_samples)]
        area = sum(0.5 * (sigma(xs[i]) + sigma(xs[i + 1]))
                   * (xs[i + 1] - xs[i]) for i in range(n_samples - 1))
        want_area = dsd * lf * lf
        # 21 点等距采样一般不恰好落在支1拐点 lf 上，容差只抓同批数字自相矛盾。
        if abs(area - want_area) > 2e-3 * max(1.0, abs(want_area)):
            return _fail("profile_bad_area",
                         f"P{pid} 积分={area} 与 Δσd·LF²={want_area} 不符", source)
        profiles.append({
            "id": pid, "stage": r.get("stage"), "key": key,
            "branch": int(branch),
            "lf": lf, "delta_sigma_d": dsd, "peak": peak, "length": L,
            "samples": [[x, sigma(x)] for x in xs],
        })
    return {"status": "profile_ok", "source": source,
            "profiles": profiles, "n_samples": n_samples}


def parse_profile(txt: str | None, lengths: dict[int, float] | None,
                  *, n_samples: int = 21) -> dict[str, Any]:
    """从 loss.txt 段展开每束的 σl2(x)。

    `lengths` 是 {束号: L(m)}，必须由调用方从模型 *PRESTRESS_LOSS 表读入；
    内核段不写 L，本函数绝不由 LF/BRANCH 反推。成功返回
    ``{"status": "profile_ok", "profiles": [{"id","branch","lf","delta_sigma_d",
    "peak","length","samples":[[x_m, sigma_mpa], ...]}, ...]}``。

    `n_samples` 为 [0, L] 上的等距采样数（含端点，默认 21）。任何异常都给
    显式 status，不返回半张表。
    """
    if not txt or SECTION not in txt:
        return _fail("profile_no_section")
    if not lengths:
        return _fail("profile_no_length", "lengths 为空")
    if not isinstance(n_samples, int) or n_samples < 2:
        return _fail("profile_bad_row", f"n_samples={n_samples} 非法")

    lines = txt.splitlines()
    try:
        start = next(i for i, s in enumerate(lines) if s.strip() == SECTION)
    except StopIteration:
        return _fail("profile_no_section")
    rows: list[dict[str, Any]] = []
    for raw in lines[start + 1:]:
        s = raw.strip()
        if not s:
            continue
        if s.startswith("["):
            break
        if s.startswith("ERROR="):
            return _fail("profile_kernel_error", s[len("ERROR="):])
        if s.startswith(("NOTE=", "NPRESTRESS=")):
            continue
        m = _ROW_RE.match(s)
        if not m:
            return _fail("profile_bad_row", s[:120])
        kv = dict(_KV_RE.findall(m.group(2)))
        pid = int(m.group(1))
        # 只有写了中间量的行才参与；BRANCH=0 明确拒绝。
        if "BRANCH" in kv:
            try:
                branch = float(kv["BRANCH"])
            except (ValueError, TypeError):
                return _fail("profile_bad_row", f"P{pid} BRANCH 非数值")
            if branch == 0.0:
                return _fail("profile_no_l2anti", f"P{pid} BRANCH=0")
        if not all(f in kv for f in L2_FIELDS):
            return _fail("profile_no_l2anti", f"P{pid} 无 L2ANTI 中间量")
        try:
            vals = {f: float(kv[f]) for f in L2_FIELDS}
            vals["SL2"] = float(kv["SL2"])
        except (ValueError, TypeError):
            return _fail("profile_bad_row", f"P{pid} 中间量非数值")
        vals["id"] = pid
        rows.append(vals)
    if not rows:
        return _fail("profile_no_l2anti", "段内没有带反摩擦中间量的束")

    return _expand_rows(rows, lengths, n_samples, SOURCE)


def parse_stage_profile_2d(txt: str | None,
                           lengths: dict[tuple[int, int], float] | None,
                           *, n_samples: int = 21) -> dict[str, Any]:
    """从 2D ``<stem>.stage.loss.txt`` 展开每阶段每束的 σl2(x)。

    与全局 ``parse_profile`` 严格隔离：只认 ``STAGE<n> P<id>`` 行，
    束长由 ``lengths_from_stage_spec`` 按 ``(阶段号, 束序号)`` 提供；
    缺字段 / BRANCH=0 / 缺 L / 三项互核失败一律显式中文状态、不出表。
    """
    if not txt or SECTION not in txt:
        return _fail("profile_no_section", source=STAGE_SOURCE)
    if not lengths:
        return _fail("profile_no_length", "阶段束长度为空", STAGE_SOURCE)
    if not isinstance(n_samples, int) or n_samples < 2:
        return _fail("profile_bad_row", f"n_samples={n_samples} 非法",
                     STAGE_SOURCE)
    lines = txt.splitlines()
    try:
        start = next(i for i, s in enumerate(lines) if s.strip() == SECTION)
    except StopIteration:
        return _fail("profile_no_section", source=STAGE_SOURCE)
    rows: list[dict[str, Any]] = []
    for raw in lines[start + 1:]:
        s = raw.strip()
        if not s:
            continue
        if s.startswith("["):
            break
        if s.startswith("ERROR="):
            return _fail("profile_kernel_error", s[len("ERROR="):], STAGE_SOURCE)
        if s.startswith(("NOTE=", "NPRESTRESS=")):
            continue
        m = _STAGE_ROW_RE.match(s)
        if not m:
            return _fail("profile_bad_row", s[:120], STAGE_SOURCE)
        sid, pid = int(m.group(1)), int(m.group(2))
        kv = dict(_KV_RE.findall(m.group(3)))
        if "BRANCH" in kv:
            try:
                branch = float(kv["BRANCH"])
            except (ValueError, TypeError):
                return _fail("profile_bad_row",
                             f"STAGE{sid} P{pid} BRANCH 非数值", STAGE_SOURCE)
            if branch == 0.0:
                return _fail("profile_no_l2anti",
                             f"STAGE{sid} P{pid} BRANCH=0", STAGE_SOURCE)
        if not all(f in kv for f in L2_FIELDS):
            return _fail("profile_no_l2anti",
                         f"STAGE{sid} P{pid} 无 L2ANTI 中间量", STAGE_SOURCE)
        try:
            vals = {f: float(kv[f]) for f in L2_FIELDS}
            vals["SL2"] = float(kv["SL2"])
        except (ValueError, TypeError):
            return _fail("profile_bad_row",
                         f"STAGE{sid} P{pid} 中间量非数值", STAGE_SOURCE)
        vals.update({"id": pid, "stage": sid, "key": (sid, pid)})
        rows.append(vals)
    if not rows:
        return _fail("profile_no_l2anti", "段内没有带反摩擦中间量的阶段束",
                     STAGE_SOURCE)
    return _expand_rows(rows, lengths, n_samples, STAGE_SOURCE)


def profile_table(d: dict[str, Any] | None) -> dict[str, Any] | None:
    """沿程表字典 `title/headers/rows/note`；状态非 profile_ok 返回 None。"""
    if not d or d.get("status") != "profile_ok" or not d.get("profiles"):
        return None
    rows: list[list[str]] = []
    for p in d["profiles"]:
        shape = "三角形(lf≤l)" if p["branch"] == 1 else "等腰梯形(lf>l)"
        for x, sig in p["samples"]:
            rows.append([
                str(p["id"]), shape, f'{p["lf"]:.3f}', f'{p["length"]:.3f}',
                f"{x:.4f}", f"{sig / 1e6:.3f}",
            ])
    return {
        "title": "σl2(x) 沿程分布（JTG 3362-2018 附录 G，设计辅助）",
        "headers": ["束号", "分支", "lf (m)", "L (m)", "x (m)", "σl2 (MPa)"],
        "rows": rows,
        "note": NOTE + " 来源：" + SOURCE + "。",
    }


def stage_profile_table(d: dict[str, Any] | None) -> dict[str, Any] | None:
    """2D 阶段沿程表；比非阶段多一列「阶段」，状态非 profile_ok 返回 None。"""
    if not d or d.get("status") != "profile_ok" or not d.get("profiles"):
        return None
    rows: list[list[str]] = []
    for p in d["profiles"]:
        shape = "三角形(lf≤l)" if p["branch"] == 1 else "等腰梯形(lf>l)"
        for x, sig in p["samples"]:
            rows.append([
                str(p.get("stage", "—")), str(p["id"]), shape,
                f'{p["lf"]:.3f}', f'{p["length"]:.3f}',
                f"{x:.4f}", f"{sig / 1e6:.3f}",
            ])
    return {
        "title": "2D 阶段 σl2(x) 沿程分布（JTG 3362-2018 附录 G，设计辅助）",
        "headers": ["阶段", "束号", "分支", "lf (m)", "L (m)",
                    "x (m)", "σl2 (MPa)"],
        "rows": rows,
        "note": NOTE + " 来源：" + STAGE_SOURCE + "。",
    }
