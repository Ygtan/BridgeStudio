"""3D Timoshenko 剪切参数明细的唯一 Python 口径层（第五十八次，opt-in）。

**只解析、不重算。** 数据来源是 FEM-Eigen 的独立 opt-in 文件
``<stem>.shear3d.txt``（``example_3d_report.exe --shear3d-detail``）：:

    [SHEAR3D]
    BASIS=timoshenko_fem_only
    NELEM=20
    1 ASY=0.15 ASZ=0.15 PHIY=103.68 PHIZ=25.92

四个量的内核定义（``fem_3d.hpp::beam3DShearParams``，逐字对应）::

    ASY = 用户给的 AsY，否则 KY·A
    ASZ = 用户给的 AsZ，否则 KZ·A
    PHIY = 12·Eeff·Iy / (G·ASZ·L²)     ← 绕 y 弯曲，剪切沿 z，故用 ASZ
    PHIZ = 12·Eeff·Iz / (G·ASY·L²)     ← 绕 z 弯曲，剪切沿 y，故用 ASY

**交叉要看清**：PHIY 配 ASZ、PHIZ 配 ASY。这不是笔误，是 Timoshenko 梁
「绕某轴弯曲时横向剪切发生在正交方向」的必然结果；本层只把内核写的数搬进
结构化字典，绝不重算 φ、不反推 κ、不替用户圆整。

为什么单独一层
--------------
在此之前 ``.shear3d.txt`` 只有一个算例脚本（``cases/run_cases_timoshenko.py``
的私有 ``_shear_detail``）会读它，**主求解链完全看不到**：模型开了
``shear3d=True`` 也拿不到「内核到底用了多少剪切面积、φ 有多大」。
本层补的就是这段消费侧，且保持 B4/B5 的独立段口径：段名固定、``BASIS``
固定、状态码显式中文、缺段/字段不符一律不出表、**不补零**。

状态码
------
``ok`` / ``disabled``（模型 ``SHEAR3D=0``，内核显式写
``ERROR=shear3d_disabled``）/ ``no_section`` / ``bad_basis`` / ``kernel_error``
/ ``bad_nelem`` / ``nelem_mismatch`` / ``bad_row`` / ``missing_key`` /
``nonpositive`` / ``not_requested``。
"""
from __future__ import annotations

import math
import re
from typing import Any

#: 段名（与 FEM-Eigen ``example_3d_report.cpp`` 的段头严格一致）
SECTION = "[SHEAR3D]"
#: 口径标签（FEM 自洽，不含规范 κ、不做 ANSYS 对拍）
BASIS = "timoshenko_fem_only"
#: 数据来源自述（计算书/报告直接引用，避免"来路不明"）
SOURCE = "FEM-Eigen example_3d_report.exe --shear3d-detail → <stem>.shear3d.txt"

#: 每行必须齐全的键（缺一不出表，不补零）
ROW_KEYS = ("ASY", "ASZ", "PHIY", "PHIZ")

_HDR_BASIS_RE = re.compile(r"^BASIS=(\S+)$")
_NELEM_RE = re.compile(r"^NELEM=(\d+)$")
_ERROR_RE = re.compile(r"^ERROR=(\S+)$")
_ROW_RE = re.compile(r"^(\d+)\s+(.*)$")
_KV_RE = re.compile(r"([A-Za-z_][A-Za-z0-9_]*)=(\S+)")

#: 状态码 → 中文说明
_STATUS_TEXT = {
    "ok": "已读出剪切参数明细",
    "disabled": "模型 SHEAR3D=0，内核显式声明未启用剪切变形",
    "no_section": "无 [SHEAR3D] 段（未启用 --shear3d-detail）",
    "bad_basis": "BASIS 与 FEM 自洽口径不符，拒绝出表",
    "kernel_error": "内核在明细里显式报了错误，拒绝出表",
    "bad_nelem": "NELEM 缺失或非法",
    "nelem_mismatch": "NELEM 与数据行数不一致，拒绝出表",
    "bad_row": "存在无法解析的数据行，拒绝出表",
    "missing_key": "数据行缺必需字段，拒绝出表",
    "nonpositive": "剪切面积或 φ 非正 / 非有限，拒绝出表",
    "not_requested": "未请求剪切参数明细",
}

#: 口径说明（报告/界面图注直接引用，三条都不许省）
NOTES = (
    "φ = 12·E·I / (G·As·L²) 是 Timoshenko 剪切柔度参数，不是应力、不是规范 κ。",
    "PHIY 配 ASZ、PHIZ 配 ASY（绕 y 弯曲时剪切沿 z），交叉不是笔误。",
    "E 取 effectiveModulus3D（含徐变折减）；本层不重算 φ，只搬内核写出的数。",
)


def status_text(d: dict[str, Any] | None) -> str:
    """把解析状态翻译成一句中文（报告/界面直接用）。"""
    if not d:
        return _STATUS_TEXT["not_requested"]
    return _STATUS_TEXT.get(d.get("status", ""), f"未知状态 {d.get('status')!r}")


def parse_shear3d_txt(txt: str | None) -> dict[str, Any]:
    """解析 ``<stem>.shear3d.txt``，返回结构化字典（只解析、不重算）。

    返回键：``status`` / ``basis`` / ``nelem`` / ``rows`` / ``source`` /
    ``raw_error``。``rows`` 以单元号为键，值为 ``{ASY,ASZ,PHIY,PHIZ}``（float）。
    """
    out: dict[str, Any] = {
        "status": "no_section",
        "basis": None,
        "nelem": None,
        "rows": {},
        "source": SOURCE,
        "raw_error": None,
    }
    if not txt:
        return out

    lines = [ln.strip() for ln in txt.splitlines() if ln.strip()]
    if SECTION not in lines:
        return out

    basis: str | None = None
    nelem: int | None = None
    raw_error: str | None = None
    rows: dict[int, dict[str, float]] = {}
    bad_row = False
    missing_key = False

    for ln in lines:
        if ln.startswith("["):
            continue
        m = _HDR_BASIS_RE.match(ln)
        if m:
            basis = m.group(1)
            continue
        m = _NELEM_RE.match(ln)
        if m:
            nelem = int(m.group(1))
            continue
        m = _ERROR_RE.match(ln)
        if m:
            raw_error = m.group(1)
            continue
        m = _ROW_RE.match(ln)
        if not m:
            continue
        eid = int(m.group(1))
        try:
            kv = {k: float(v) for k, v in _KV_RE.findall(m.group(2))}
        except ValueError:
            bad_row = True
            continue
        if not kv:
            bad_row = True
            continue
        if any(k not in kv for k in ROW_KEYS):
            missing_key = True
            continue
        rows[eid] = {k: kv[k] for k in ROW_KEYS}

    out["basis"] = basis
    out["nelem"] = nelem
    out["raw_error"] = raw_error
    out["rows"] = rows

    if basis is None or basis != BASIS:
        out["status"] = "bad_basis"
        return out
    # 显式 disabled 是**正常状态**，不是错误：模型 SHEAR3D=0 时内核就这么写。
    if raw_error == "shear3d_disabled":
        out["status"] = "disabled"
        return out
    if raw_error is not None:
        out["status"] = "kernel_error"
        return out
    if bad_row:
        out["status"] = "bad_row"
        return out
    if missing_key:
        out["status"] = "missing_key"
        return out
    if nelem is None or nelem < 0:
        out["status"] = "bad_nelem"
        return out
    if nelem != len(rows):
        out["status"] = "nelem_mismatch"
        return out
    if nelem == 0:
        # SHEAD3D=1 而内核写出 NELEM=0：模型里没有 BEAM 单元。内核会在求解期
        # 报错退出，走到这里说明文件是旧的/被手工改过 —— 不出表，不补零。
        out["status"] = "bad_nelem"
        return out
    for kv in rows.values():
        for k in ROW_KEYS:
            if not math.isfinite(kv[k]):
                out["status"] = "nonpositive"
                return out
        # ASY/ASZ 是面积、PHIY/PHIZ 是无量纲柔度参数，四者都必须为正
        if kv["ASY"] <= 0.0 or kv["ASZ"] <= 0.0:
            out["status"] = "nonpositive"
            return out
        if kv["PHIY"] <= 0.0 or kv["PHIZ"] <= 0.0:
            out["status"] = "nonpositive"
            return out
    out["status"] = "ok"
    return out


def shear_table(d: dict[str, Any] | None) -> dict[str, Any] | None:
    """把解析结果转成报告可直接渲染的表；状态非 ``ok`` 一律返回 ``None``。

    ``rows`` 每项含 ``elem / asy / asz / phiy / phiz``；表尾附 ``max_phi``
    与 ``shear_dominated``（φ>1 表示剪切变形量级已超过弯曲，用于提醒
    「深梁 / 短单元」不是可忽略项）。
    """
    if not d or d.get("status") != "ok":
        return None
    rows = []
    for eid in sorted(d.get("rows", {})):
        kv = d["rows"][eid]
        rows.append({
            "elem": eid,
            "asy": kv["ASY"],
            "asz": kv["ASZ"],
            "phiy": kv["PHIY"],
            "phiz": kv["PHIZ"],
        })
    max_phi = max((max(r["phiy"], r["phiz"]) for r in rows), default=0.0)
    return {
        "rows": rows,
        "count": len(rows),
        "nelem": d.get("nelem"),
        "basis": d.get("basis"),
        "max_phi": max_phi,
        # φ>1 不是错误：只说明剪切柔度与弯曲柔度同量级或更大（深梁/短单元）。
        "shear_dominated": max_phi > 1.0,
        "source": d.get("source", SOURCE),
        "notes": NOTES,
    }


def phi_reference(E: float, I: float, G: float, As: float, L: float) -> float:
    """闭式互核用：``φ = 12·E·I/(G·As·L²)``。

    **只给守卫/计算书做互核，不参与求解、不在此反推 As 或 κ。**
    与内核 ``beam3DShearParams`` 逐字同式，但内核用的是 ``effectiveModulus3D``
    的 E（含徐变折减），互核时须传同一个 E，否则差值来自徐变不是来自剪切。
    """
    if not (E > 0.0 and I > 0.0 and G > 0.0 and As > 0.0 and L > 0.0):
        raise ValueError("phi_reference 需要 5 个正数（E/I/G/As/L）")
    return 12.0 * E * I / (G * As * L * L)


__all__ = [
    "SECTION", "BASIS", "SOURCE", "ROW_KEYS", "NOTES",
    "status_text", "parse_shear3d_txt", "shear_table", "phi_reference",
]
