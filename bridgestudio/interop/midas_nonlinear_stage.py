"""midas_nonlinear_stage.py —— Midas 施工阶段分析控制 → FEM 非线性施工口径。

目标：把 Midas ``/db/STCT`` 的非线性/时变施工控制字段，显式转成 FEM
``solver_3d.solve(kind=...)`` 的内核选择（``stage_nl`` / ``grillage3d``），
不修改 FEM-Eigen 内核、不写新 ``.dat`` 语法、默认不改任何既有模型。

硬边界（必须先读）：

* Midas ``iINC_NLA=1`` 是几何非线性；FEM 对应 ``example_3d_stage_nl.exe``
  的**全量平衡累计阶段**解。两者都是几何非线性，但不是同一套增量格式，
  不能宣称逐值 FEM≡Midas。
* ``iNLA_TYPE=0``（独立阶段）在本机 FEM 内核没有同构输入，显式拒绝；
  ``iNLA_TYPE=1``（累积阶段）才允许转 ``stage_nl``。
* ``bINC_PDL=true`` 的线性 P-Delta 只给 ``stage_nl`` **候选**，并带警告：
  FEM 以全量平衡而非 Midas 线性增量 P-Delta 计算，不宣称数值等价。
* ``iINC_NLA=2``（材料非线性）和 ``bINC_TDE=true``（时变）显式拒绝，
  不把 FEM 的 ``creep_dphi`` / ``Stage3D.time`` 伪装成 Midas TDE。
* 收敛/高级字段（``iLSTEP`` / ``iMAXITER`` / ``DV`` / ``bDISP`` /
  ``bFORC`` / ``bCNS`` / ``TYPE`` 等）只登记到 ``controls``，不作为 FEM
  输入，也不参与内核选择。
* 字段缺失或非法值一律拒绝，不猜默认值。

用法::

    conv = convert_midas_nonlinear_stage(stct_payload)
    res = solver_3d.solve(model, kind=conv.solver_kind, out_dir=..., dat_name=...)
"""
from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_BS_ROOT = _Path(__file__).resolve().parents[2]
if str(_BS_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_BS_ROOT))
del _sys, _Path, _BS_ROOT
from typing import Any

from pydantic import BaseModel, Field

SOURCE = "midas_nonlinear_stage.py"

NONLINEAR_STAGE_ENDPOINT = "/db/STCT"

#: iINC_NLA 的 Midas 官方取值（Construction Stage Analysis Control Data）
NLA_MODES = {
    0: "LINEAR",
    1: "GEOMETRIC_NONLINEAR",
    2: "MATERIAL_NONLINEAR",
}

#: iNLA_TYPE 的 Midas 官方取值
STAGE_OPTIONS = {
    0: "INDEPENDENT",
    1: "ACCUMULATIVE",
}

#: 只登记、不转成 FEM 输入的 Midas 控制字段。
CONTROL_FIELDS = (
    "iLSTEP", "iMAXITER", "CF", "BSSTEP", "ADSTEP", "bENEG", "EV",
    "bDISP", "DV", "bFORC", "FV", "bIEMF", "CPFC", "bCONV", "bTRUSS",
    "bBEAM", "bCHANGE_CABLE", "bAPPLY_IMF", "bCAMBER", "iBSC",
    "bCNS", "TYPE", "iITER_CR", "TOL_CR", "bTTLE_CS", "bRCE", "bVAR",
    "bTTLE_ES", "iTTLE_ES", "bAPPLY_ELA", "bOUCC", "bITS", "iITS",
    "bATS", "iT10", "iT100", "iT1K", "iT5K", "iT10K", "bSAVE_OCS",
)

SCOPE_NOTE = (
    "Midas 施工阶段分析控制 → FEM 内核选择：只把 /db/STCT 的 iINC_NLA / "
    "iNLA_TYPE / bINC_PDL 显式映射为 stage_nl 或 grillage3d；材料非线性、"
    "独立阶段、时变效应与收敛参数不转成 FEM 输入。FEM 非线性施工为全量平衡"
    "累计解，Midas 结果表不可读时只认 DB 本体数据对拍 + FEM 真跑，不宣称 "
    "FEM≡Midas 逐值一致。不改 FEM-Eigen 内核、不写新 .dat 语法、默认不改"
    "既有模型。"
)


class MidasStageControl(BaseModel):
    """一条 Midas ``/db/STCT`` 控制记录的显式化视图。"""

    control_id: int
    last_final: bool | None = None
    final_stage: str = ""
    nla_mode: int | None = None
    nla_mode_name: str = ""
    stage_option: int | None = None
    stage_option_name: str = ""
    inc_pdelta: bool = False
    inc_tde: bool = False
    controls: dict[str, Any] = Field(default_factory=dict)


class NonlinearStageConversion(BaseModel):
    """一次施工阶段控制转换的完整产物。"""

    endpoint: str = NONLINEAR_STAGE_ENDPOINT
    control: MidasStageControl
    solver_kind: str                  # "stage_nl" | "grillage3d"；拒绝时为空串
    mode: str                         # LINEAR / GEOMETRIC_NONLINEAR / ...
    stage_option: str                 # ACCUMULATIVE / INDEPENDENT / ""
    unsupported: list[dict[str, Any]] = Field(default_factory=list)
    issues: list[str] = Field(default_factory=list)
    warnings: list[str] = Field(default_factory=list)
    scope_note: str = SCOPE_NOTE

    def tables(self) -> dict[str, dict[str, Any]]:
        """控制映射表；行与 conversion 同源，不在表现层重算。"""
        c = self.control
        rows: list[list[Any]] = [
            ["iINC_NLA", c.nla_mode, c.nla_mode_name,
             "stage_nl" if self.solver_kind == "stage_nl" else "grillage3d"],
            ["iNLA_TYPE", c.stage_option, c.stage_option_name,
             "累积阶段" if c.stage_option == 1 else "不转成 FEM 输入"],
            ["bINC_PDL", c.inc_pdelta, "", "P-Delta 候选（非逐值等价）"
             if c.inc_pdelta else "-"],
            ["bINC_TDE", c.inc_tde, "", "拒绝" if c.inc_tde else "-"],
        ]
        for key, val in c.controls.items():
            rows.append([key, val, "", "仅登记，不改 FEM"])
        for item in self.unsupported:
            rows.append([item.get("key", ""), item.get("value", ""),
                         item.get("reason", ""), "不支持，仅登记"])
        return {
            "nonlinear_stage_control_table": {
                "title": "Midas 施工阶段控制 → FEM 内核选择",
                "headers": ["Midas 字段", "值", "含义", "FEM 处理"],
                "rows": rows,
                "note": SCOPE_NOTE,
            }
        }

    def as_dict(self) -> dict[str, Any]:
        return self.model_dump()


def _as_bool(value: Any, label: str, issues: list[str]) -> bool | None:
    if value is None:
        return None
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)) and value in (0, 1):
        return bool(value)
    issues.append(f"{label} 不是布尔量：{value!r}")
    return None


def _as_int(value: Any, label: str, issues: list[str]) -> int | None:
    if value is None:
        return None
    try:
        out = int(value)
    except (TypeError, ValueError):
        issues.append(f"{label} 不是整数：{value!r}")
        return None
    return out


def _reject(control: MidasStageControl, issues: list[str],
            reason: str, key: str, value: Any) -> NonlinearStageConversion:
    issues.append(reason)
    return NonlinearStageConversion(
        control=control, solver_kind="", mode="", stage_option="",
        unsupported=[{"key": key, "value": value, "reason": reason}],
        issues=issues,
    )


def convert_midas_nonlinear_stage(
    stct_payload: dict[str, Any],
    *,
    control_id: int | None = None,
) -> NonlinearStageConversion:
    """把 Midas ``/db/STCT`` payload 转成 FEM 内核选择。

    ``stct_payload`` 既可接受 ``{"STCT": {...}}``（GET 回读格式），也可
    接受直接的控制字典 ``{"1": {...}}``（POST 请求体）。多个控制 ID 时必须
    显式给出 ``control_id``，不隐式选第一条。
    """
    issues: list[str] = []
    warnings: list[str] = []
    unsupported: list[dict[str, Any]] = []

    if not isinstance(stct_payload, dict):
        raise ValueError("stct_payload 必须是 dict")
    raw = stct_payload.get("STCT", stct_payload)
    if not isinstance(raw, dict) or not raw:
        raise ValueError("STCT 控制为空或格式错误")

    try:
        keys = sorted(int(k) for k in raw.keys())
    except (TypeError, ValueError) as exc:
        raise ValueError(f"STCT 控制键不是整数：{raw.keys()}") from exc
    if control_id is None:
        if len(keys) != 1:
            raise ValueError(
                f"STCT 有多个控制（{keys}），必须显式给 control_id，"
                "不隐式选第一条")
        control_id = keys[0]
    if control_id not in keys:
        raise ValueError(f"control_id={control_id} 不在 STCT 控制 {keys} 中")

    rec = raw[str(control_id)]
    if not isinstance(rec, dict):
        raise ValueError(f"STCT 控制 {control_id} 不是对象")

    nla = _as_int(rec.get("iINC_NLA"), "iINC_NLA", issues)
    opt = _as_int(rec.get("iNLA_TYPE"), "iNLA_TYPE", issues)
    last_final = _as_bool(rec.get("bLAST_FINAL"), "bLAST_FINAL", issues)
    pdelta = _as_bool(rec.get("bINC_PDL"), "bINC_PDL", issues) or False
    tde = _as_bool(rec.get("bINC_TDE"), "bINC_TDE", issues) or False

    control = MidasStageControl(
        control_id=control_id,
        last_final=last_final,
        final_stage=str(rec.get("FINAL_STAGE") or ""),
        nla_mode=nla,
        nla_mode_name=NLA_MODES.get(nla, "") if nla is not None else "",
        stage_option=opt,
        stage_option_name=STAGE_OPTIONS.get(opt, "") if opt is not None else "",
        inc_pdelta=bool(pdelta),
        inc_tde=bool(tde),
        controls={k: rec[k] for k in CONTROL_FIELDS if k in rec},
    )

    if issues:
        return NonlinearStageConversion(
            control=control, solver_kind="", mode="", stage_option="",
            unsupported=unsupported, issues=issues, warnings=warnings)

    if nla not in NLA_MODES:
        return _reject(control, issues,
                       f"iINC_NLA={nla} 不是官方取值 {sorted(NLA_MODES)}",
                       "iINC_NLA", nla)
    if opt not in STAGE_OPTIONS:
        return _reject(control, issues,
                       f"iNLA_TYPE={opt} 不是官方取值 {sorted(STAGE_OPTIONS)}",
                       "iNLA_TYPE", opt)
    if nla == 2:
        return _reject(control, issues,
                       "Midas 材料非线性施工阶段在 FEM 无同构输入，显式拒绝",
                       "iINC_NLA", nla)
    if opt == 0:
        return _reject(control, issues,
                       "Midas 独立阶段（iNLA_TYPE=0）在 FEM 无同构输入，"
                       "显式拒绝；请用累积阶段",
                       "iNLA_TYPE", opt)
    if tde:
        return _reject(control, issues,
                       "Midas 时变效应（bINC_TDE=true）不转成 FEM "
                       "creep_dphi / Stage3D.time，显式拒绝",
                       "bINC_TDE", tde)
    if last_final is False and not control.final_stage:
        return _reject(control, issues,
                       "bLAST_FINAL=false 时必须给 FINAL_STAGE",
                       "FINAL_STAGE", control.final_stage)

    mode = NLA_MODES[nla]
    stage_option = STAGE_OPTIONS[opt]
    if nla == 1:
        solver_kind = "stage_nl"
        warnings.append(
            "FEM stage_nl 是全量平衡累计解，与 Midas 几何非线性施工阶段的"
            "增量格式不同，不宣称逐值一致")
    elif pdelta:
        solver_kind = "stage_nl"
        warnings.append(
            "Midas 线性阶段 P-Delta 只作 stage_nl 候选：FEM 用全量平衡，"
            "不是 Midas 增量 P-Delta，必须另做数值对拍")
    else:
        solver_kind = "grillage3d"

    for key, value in control.controls.items():
        unsupported.append({
            "key": key, "value": value, "reason": "仅登记，不作为 FEM 输入",
        })

    return NonlinearStageConversion(
        control=control,
        solver_kind=solver_kind,
        mode=mode,
        stage_option=stage_option,
        unsupported=unsupported,
        issues=issues,
        warnings=warnings,
    )
