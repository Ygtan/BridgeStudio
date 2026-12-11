"""合流计算书正确性守卫（纯标准库，CI 可跑）。

校验四件事，任何一项失败即 FAIL：
1. 档位映射 `TIER_MAP` 覆盖 golden 全部算例（新增算例未登记 → 硬失败）；
2. 每份冻结报告都有对应 `*_calcbook.html`，且首章标注的档位与映射一致；
3. 计算书内嵌的原文与当前报告逐字一致（html 转义后比对），判定行无遗漏；
4. 冻结报告 SHA 与 golden 一致（合流器只读、未污染归档）。

不 import 求解器 / pydantic / numpy；直接用标准库解析文本。
用法::

    python cases/verify_calcbook.py
    python cases/verify_calcbook.py --json
"""

from __future__ import annotations

import argparse
import csv
import html
import json
import sys
from pathlib import Path

from merge_calcbook import (
    HERE, GOLDEN, TIER_MAP, TIER_INFO, case_tier, load_rows, parse_report, sha256_file,
)


class Checks:
    def __init__(self) -> None:
        self.items: list[tuple[str, bool, str]] = []

    def check(self, name: str, ok: bool, detail: str = "") -> None:
        self.items.append((name, bool(ok), detail))

    @property
    def passed(self) -> int:
        return sum(1 for _, ok, _ in self.items if ok)

    @property
    def total(self) -> int:
        return len(self.items)


def run() -> Checks:
    ck = Checks()
    rows = load_rows()
    ck.check("golden 非空", bool(rows), "{} 份报告".format(len(rows)))

    # 1. 档位映射全覆盖
    missing = sorted({r["case"].split("_")[0] for r in rows} - set(TIER_MAP))
    ck.check("档位映射覆盖全部算例", not missing,
             "未登记: " + ", ".join(missing) if missing else "{} 个短码全登记".format(len(TIER_MAP)))

    # 档位标注文案齐备
    ck.check("四档标注文案齐备", set(TIER_MAP.values()) == set(TIER_INFO.keys()),
             "档位=" + ",".join(sorted(set(TIER_MAP.values()))))

    for row in rows:
        case, report = row["case"], row["report"]
        d = HERE / case
        rp = d / report
        cb = d / (Path(report).stem + "_calcbook.html")
        tag = case.split("_")[0]

        # 4. 冻结报告 SHA 未变（合流器零污染）
        ck.check(tag + " 报告 SHA 未变",
                 rp.is_file() and sha256_file(rp) == row["sha256"], report)

        # 2. 计算书存在 + 档位标注正确
        if not cb.is_file():
            ck.check(tag + " 计算书存在", False, str(cb.name))
            continue
        doc = cb.read_text(encoding="utf-8")
        tier = case_tier(case)
        ck.check(tag + " 计算书存在且档位=" + tier,
                 "<title>" in doc and TIER_INFO[tier][0] in doc,
                 cb.name + " · " + TIER_INFO[tier][0])

        # 低档必须带不得误读的警示语（按档位精确匹配，不能虚绿）
        WARN_TEXT = {"B*": "不是商业软件对标", "C": "已通过商业软件校核"}
        if tier in WARN_TEXT:
            ck.check(tag + " 低档误读警示", WARN_TEXT[tier] in doc,
                     "须含「" + WARN_TEXT[tier] + "」声明")

        # 3. 原文逐字搬运（统一 LF 后 html 转义；与合流器的换行规范化一致）
        raw_html = html.escape(rp.read_text(encoding="utf-8").replace("\r\n", "\n"))
        ck.check(tag + " 原文逐字搬运", raw_html in doc,
                 "{} 字符转义原文完整内嵌".format(len(raw_html)))

        # 判定行无遗漏：报告里每条 PASS/FAIL 行都应出现在计算书判定表
        parsed = parse_report(rp.read_text(encoding="utf-8"))
        lost = [line for line, _ in parsed["checks"] if html.escape(line) not in doc]
        ck.check(tag + " 判定行无遗漏", not lost,
                 "{} 条判定行全部搬运".format(len(parsed["checks"]))
                 if not lost else "丢失: " + str(lost[:2]))

        # 总判定传递：计算书展示的判定 = 报告里的总判定；报告**没有**总判定行时
        # 取归档冻结判定（合流器正是这么做的，页面上也写明了来源）。守卫口径必须
        # 与合流器一致，否则「只有逐条判据、没有收尾总判定」的报告（如 CB3D15）
        # 会永远假 FAIL —— 那会逼着人去删掉正确行为，而不是发现真问题。
        expected = parsed["total"] if parsed["total"] != "UNKNOWN" else row["verdict"]
        ck.check(tag + " 总判定=" + expected,
                 ">{}</span>".format(html.escape(expected)) in doc,
                 "总判定入计算书")

    return ck


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="合流计算书正确性守卫")
    ap.add_argument("--json", action="store_true")
    args = ap.parse_args(argv)
    ck = run()
    ok = ck.passed == ck.total and ck.total > 0
    if args.json:
        print(json.dumps(dict(ok=ok, passed=ck.passed, total=ck.total,
                              items=[dict(name=n, ok=o, detail=d)
                                     for n, o, d in ck.items]),
                         ensure_ascii=False, indent=2))
    else:
        for name, passed, detail in ck.items:
            if not passed:
                print("  [FAIL] {} — {}".format(name, detail))
        print("汇总: {}/{} 通过  ({})".format(ck.passed, ck.total, "PASS" if ok else "FAIL"))
        print("说明: 校验档位全覆盖 / 计算书存在且档位正确 / 原文逐字搬运 / 判定行无遗漏 / 报告 SHA 未变。")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
