"""calcbook_regen.py —— 动态计算书重生成（同源四出口 + 版本一致性）。

把「当前模型 + 当前 SolveResult」交给统一 `Report`，重生成
HTML / DOCX / CSV(zip) / PDF。默认严格校验：若模型导出的 .dat 与结果
记录的 .dat 不一致，直接拒绝，防止把上一版模型的计算书当成当前版。

本模块不新增力学计算，不改求解结果；只复用 `report_2d` /
`report_3d` 的同一套  Report → 四出口链。
"""

from __future__ import annotations

import datetime as _dt
import hashlib
import json
from pathlib import Path
from typing import Any

import report_2d
import report_3d


SOURCE = "calcbook_regen.py"


def _sha1(text: str) -> str:
    return hashlib.sha1(text.encode("utf-8")).hexdigest()[:12]


def _is_3d_source(source: Any) -> bool:
    # ModelSpec3D 有 reals；BridgeSpec 没有。
    return hasattr(source, "reals") and hasattr(source, "etypes")


def regenerate(
    res: Any,
    source: Any,
    out_dir: str | Path,
    stem: str = "calcbook",
    *,
    pdf: bool = True,
    allow_stale: bool = False,
    expect_fingerprint: str | None = None,
) -> dict[str, Any]:
    """按当前模型和结果重生成四出口，返回路径与一致性清单。

    `allow_stale=True` 只用于明确知道结果来自旧模型、仍要导出作对照的场景，
    清单会如实写 ``stale=True``，绝不伪装成同源。
    """
    out = Path(out_dir).resolve()
    out.mkdir(parents=True, exist_ok=True)
    current_dat = str(source.to_dat())
    recorded_dat = str(getattr(res, "dat_text", "") or "")
    stale = bool(recorded_dat) and current_dat != recorded_dat
    if stale and not allow_stale:
        raise ValueError(
            "模型 .dat 与结果记录不一致，拒绝重生成计算书；请重新求解，"
            "或显式 allow_stale=True 仅作旧结果对照。"
        )

    result_fp = str(getattr(res, "fingerprint", "") or _sha1(recorded_dat))
    if expect_fingerprint and result_fp != expect_fingerprint:
        raise ValueError(
            f"结果指纹不匹配：期望 {expect_fingerprint}，实得 {result_fp}")

    is3d = _is_3d_source(source)
    if is3d:
        rep = report_3d.build_document(res, source, out_dir=out)
    else:
        rep = report_2d.build_2d_document(res, source)
    paths = report_3d.write_all(rep, out, stem=stem, pdf=pdf)

    manifest = {
        "source": SOURCE,
        "mode": "3d" if is3d else "2d",
        "generated_at": _dt.datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        "result_fingerprint": result_fp,
        "model_fingerprint": _sha1(current_dat),
        "stale": stale,
        "pdf": bool(pdf),
        "report_fingerprint": str(getattr(rep, "fingerprint", "") or ""),
        "outputs": {k: str(v) for k, v in paths.items()},
    }
    mp = out / f"{stem}_manifest.json"
    mp.write_text(json.dumps(manifest, ensure_ascii=False, indent=2),
                  encoding="utf-8")
    return {"manifest": mp, "report": rep, "paths": paths, "info": manifest}
