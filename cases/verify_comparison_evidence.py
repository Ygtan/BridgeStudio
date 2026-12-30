#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""C-10 商业对拍证据账本守卫（纯离线，云端 CI 必跑）。

钉死：账本 schema/版本、六项必填字段、声明值与证据原文逐字一致、
归档商业/非商业对拍全覆盖、summary 与 gaps 如实统计；三项负向突变
（篡改声明值 / 漏收算例 / 伪造完整标记）必须被检出。
"""

from __future__ import annotations

import copy
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "cases"))

import comparison_evidence as CE  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""))


def main() -> int:
    data = json.loads(CE.LEDGER.read_text(encoding="utf-8"))
    ok, errors = CE.verify_ledger(data)
    check("账本 schema/版本、证据原文一致性与归档全覆盖", ok,
          "; ".join(errors[:3]))
    s = data["summary"]
    check("汇总统计如实区分商业/非商业对拍",
          s["commercial_total"] + s["non_commercial_total"] == s["total"]
          and s["commercial_complete"] + s["commercial_incomplete"] == s["commercial_total"]
          and s["commercial_total"] >= 20,
          f"{s['commercial_complete']}/{s['commercial_total']} 商业全字段完整")
    check("六项商业对拍证据字段完整定义",
          CE.REQUIRED_FIELDS == ("software_version", "solver_settings", "tolerance",
                                 "max_error_location", "max_error_value",
                                 "difference_explanation")
          and CE.EVIDENCE_SCHEMA == data["schema"]
          and CE.EVIDENCE_VERSION == data["schema_version"])
    commercial = [e for e in data["entries"] if e["comparison_kind"] == "commercial"]
    full = [e for e in commercial if e["evidence_complete"]]
    check("至少有一条六字段齐全的商业对拍锚点",
          bool(full) and all(e["verdict"] == "PASS" for e in full),
          ",".join(e["case_id"] for e in full[:3]))
    gaps = [e for e in commercial if e["gaps"]]
    check("证据缺口如实入账（不伪造软件版本/容差）",
          len(gaps) == s["commercial_incomplete"]
          and all(e["gaps"] and not e["evidence_complete"] for e in gaps)
          and sum(s["gap_field_counts"].values()) == sum(len(e["gaps"]) for e in commercial),
          f"{len(gaps)} 条有缺口，共 {sum(s['gap_field_counts'].values())} 项")
    check("账本与归档原文重生成逐字一致（无人工补填字段）",
          CE.build_ledger() == data,
          "抽取器仅补原文逐字存在的判据/口径/对拍行，剩余缺口确属原文未标注")

    # 负向突变 1：篡改声明值
    bad = copy.deepcopy(data)
    for e in bad["entries"]:
        if e["evidence_complete"]:
            e["tolerance"] = "相对误差 <= 9.999e-99"
            break
    check("负向突变：篡改容差声明值会被检出", not CE.verify_ledger(bad)[0])

    # 负向突变 2：漏收一份归档证据
    bad2 = copy.deepcopy(data)
    bad2["entries"].pop()
    check("负向突变：漏收归档商业对拍会被检出", not CE.verify_ledger(bad2)[0])

    # 负向突变 3：伪造完整标记
    bad3 = copy.deepcopy(data)
    for e in bad3["entries"]:
        if e["comparison_kind"] == "commercial" and e["gaps"]:
            e["evidence_complete"] = True
            break
    check("负向突变：伪造完整标记会被检出", not CE.verify_ledger(bad3)[0])

    # 负向突变 4：脱离抽取口径的手工补填（即使字面在原文中）会被幂等守卫检出
    bad4 = copy.deepcopy(data)
    for e in bad4["entries"]:
        if e["comparison_kind"] == "commercial" and e["gaps"]:
            e["tolerance"] = "PASS"
            break
    check("负向突变：脱离抽取口径的手工补填会被检出", CE.build_ledger() != bad4)

    n_pass = sum(ok_ for _, ok_, _ in CHECKS)
    print(f"\n汇总: {n_pass}/{len(CHECKS)} PASS")
    return 0 if n_pass == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
