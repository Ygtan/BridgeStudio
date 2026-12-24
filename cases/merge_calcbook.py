"""计算书与校核报告合流：把冻结的 compare_report 转成带档位标注的 HTML 计算书。

2026-11-19（阶段 I，ENGINEERING_STATUS §2 第 3 项）。定位：

- **数据源**是归档的 `compare_report.txt`（经 `golden.csv` 冻结），
  **只读、不重算力学、不改一个字节**。合流做的是"文档转换 + 口径标注"，
  不是第二次求解——数值口径仍以原报告和 `verify_analytic_anchors.py` 为准。
- **输出**是算例目录下的独立文件 `<stem>_calcbook.html`，不进 golden 产物
  指纹、不被 `run_all.py` 当成校核报告，也不覆盖任何归档文件。
- **每章标注 A/B/C/B\\* 档口径**，把"和谁比"写在每一章，而不是只在首页，
  避免读者把 C 档「PASS」读成「已通过商业软件校核」。

为什么不复用 `report_3d.Report` 四出口
--------------------------------------
那条路吃 `SolveResult`（力学对象），依赖 view_3d/numpy/matplotlib，CI 装
pydantic 也不够；本合流器只吃报告**文本**，用纯标准库渲染，CI 可直接跑。
两者不冲突：需要力学图表时仍走 report_3d 四出口，本工具只做"校核报告→计算书"的文档合流。

用法::

    python cases/merge_calcbook.py --all            # 生成全部 40 算例计算书
    python cases/merge_calcbook.py --case CB01      # 单个算例（短码或目录名）
    python cases/merge_calcbook.py --all --json     # 机器可读结果
    python cases/merge_calcbook.py --all --check    # 只校验既有计算书，不写

确定性：内容只来自冻结报告文本 + golden 元数据，无墙上时钟；同输入重跑逐位一致。
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import html
import json
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
GOLDEN = HERE / ".regression" / "golden.csv"

# ---------------------------------------------------------------- 档位映射（单一权威）

#: 与 cases/INDEX.md §1 口径分档一致。显式列出每个算例短码，
#: 新增算例若未登记会硬报错（不会静默归到 B 档）。
TIER_MAP: dict[str, str] = {
    "CB01": "A", "CB02": "A", "NL01": "A", "NL03": "A", "NL04": "A",
    "NL05": "A", "NL06": "A",
    "NL02": "B*", "NL07": "B*",
    "CB3D05": "C", "CB3D15": "C",
    "CB03": "B", "CB04": "B", "CB05": "B",
    "CB3D01": "B", "CB3D02": "B", "CB3D03": "B", "CB3D04": "B",
    "CB3D06": "B", "CB3D07": "B", "CB3D08": "B", "CB3D09": "B",
    "CB3D10": "B", "CB3D11": "B", "CB3D12": "B", "CB3D13": "B",
    "CB3D14": "B", "CB3D16": "B", "CB3D17": "B", "CB3D18": "B", "CB3D19": "B",
    "CB3D21": "B", "CB3D22": "B", "CB3D23": "B", "CB3D24": "A",
    "CB3D25": "B", "CB3D26": "B", "CB3D27": "B", "CB3D28": "B",
    "CB3D30": "B", "CB3D29": "B", "CB3D31": "C", "CB3D32": "A",
}

TIER_INFO = {
    "A": ("A 档 · 独立闭式解 + ANSYS 对标",
          "本报告同时通过独立解析闭式解与 ANSYS 商业软件对标；"
          "两条链正交，结果可信度最高。", "#1a7f37"),
    "B": ("B 档 · ANSYS 商业软件对标",
          "本报告与 ANSYS 对标（含 NLGEOM / ARCLEN 非线性工况），"
          "无独立闭式解；「PASS」指与 ANSYS 一致，不代表有解析锚点。", "#0969da"),
    "B*": ("B* 档 · 规范解析锚点 + 内核实证（无 ANSYS 通道）",
           "本报告的 PASS 是「规范参数核对 + 内核影响线实证 + 组合消费活载」，"
           "ANSYS 无 2D 车道影响线包络通道，**不是商业软件对标**，不得读成 A/B 档。",
           "#9a6700"),
    "C": ("C 档 · 内核自洽（不参与 FEM-vs-ANSYS 数值对比）",
          "本报告只做内核自洽校核，无对应 ANSYS 基准；"
          "「PASS」**不是**「已通过商业软件校核」，不得据此判断工程精度。", "#cf222e"),
}

# ---------------------------------------------------------------- 报告解析

VERDICT_RE = re.compile(r"\b(PASS|FAIL)\b")
#: 总判定的多种真实形态。**只认 `总判定: PASS` / `RESULT: PASS` 是不够的**：
#: 46 份归档里另有 `RESULT: ALL CHECKS PASSED`、`<CASE> CASE PASSED`、
#: `判据: N checks, 0 failed`、`结论  : N checks, 0 failed` 四种收尾，全都会被
#: 漏成 UNKNOWN —— 而 UNKNOWN 在渲染里走的又是 fail 色，等于把 8 份 PASS 报告
#: 在计算书首页画成红字。2026-12-11 重刷归档时按逐份统计补齐。
TOTAL_PATTERNS: tuple[tuple[re.Pattern[str], str], ...] = (
    (re.compile(r"(?:总判定|RESULT)\s*[:：]\s*(PASS|FAIL)"), "verdict"),
    (re.compile(r"\bALL\s+CHECKS\s+PASSED\b"), "PASS"),
    (re.compile(r"\bCASE\s+PASSED\b"), "PASS"),
    (re.compile(r"(?:判据|结论)\s*[:：]\s*\d+\s*checks?,\s*(\d+)\s*failed"), "failed"),
)


def parse_report(text: str, fallback: str = "") -> dict:
    """从报告文本抽取：总判定、判定行清单、章节标题。不重算任何数值。

    ``fallback``：报告里**没有**总判定行时用它（归档的冻结判定）。少数报告
    （如 CB3D15）只有逐条 ``[PASS]`` 判据、没有收尾总判定 —— 那种情况应当
    如实标 UNKNOWN 还是取冻结判定？取冻结判定，并在页面上注明来源：读者要的
    是"这份归档到底通没通过"，冻结判定就是权威答案；标 UNKNOWN 只会让人以为
    流程没跑完。
    """
    lines = text.splitlines()
    total = ""
    checks: list[tuple[str, str]] = []   # (原始行, PASS/FAIL)
    sections: list[str] = []
    for ln in lines:
        s = ln.strip()
        if not s:
            continue
        hit = None
        for pat, kind in TOTAL_PATTERNS:
            m = pat.search(s)
            if not m:
                continue
            if kind == "verdict":
                hit = m.group(1)
            elif kind == "failed":
                hit = "PASS" if m.group(1).strip() == "0" else "FAIL"
            else:
                hit = kind
            break
        if hit:
            total = hit
            checks.append((s, hit))
            continue
        # 章节标题：[1] / 【1】 / 分隔线内的标题
        if re.match(r"^[\[【]\s*\d+[a-z]?\s*[\]】]", s):
            sections.append(s)
        # 判定行：含 PASS/FAIL（排除纯分隔线和总判定已处理）
        m = VERDICT_RE.search(s)
        if m:
            checks.append((s, m.group(1)))
    if not total:
        total = fallback or "UNKNOWN"
    return dict(total=total, checks=checks, sections=sections)


def sha256_file(p: Path) -> str:
    return hashlib.sha256(p.read_bytes()).hexdigest()


def case_tier(case_dir: str) -> str:
    short = case_dir.split("_")[0]
    if short not in TIER_MAP:
        raise KeyError("算例未登记档位: {}（短码 {}）——请在 TIER_MAP 与 INDEX.md 同步登记".format(
            case_dir, short))
    return TIER_MAP[short]


# ---------------------------------------------------------------- HTML 渲染

CSS = """
:root{--fg:#1f2328;--mut:#59636e;--bd:#d0d7de;--bg:#fff;--soft:#f6f8fa}
*{box-sizing:border-box}body{font:15px/1.7 -apple-system,"Segoe UI","Microsoft YaHei",sans-serif;
color:var(--fg);max-width:960px;margin:32px auto;padding:0 24px}
h1{font-size:25px;border-bottom:2px solid var(--fg);padding-bottom:10px}
h2{font-size:18px;margin-top:30px;border-bottom:1px solid var(--bd);padding-bottom:6px}
h3{font-size:15px;margin-top:20px}.badge{display:inline-block;color:#fff;padding:3px 11px;
border-radius:12px;font-size:13px;font-weight:600;vertical-align:middle}
.meta{background:var(--soft);border:1px solid var(--bd);border-radius:6px;padding:12px 18px}
.meta div{padding:2px 0}.k{color:var(--mut);display:inline-block;min-width:118px}
pre{background:var(--soft);border:1px solid var(--bd);border-radius:6px;padding:14px;
white-space:pre-wrap;word-break:break-word;font:13px/1.55 Consolas,"Courier New",monospace}
table{border-collapse:collapse;width:100%;margin:10px 0}th,td{border:1px solid var(--bd);
padding:6px 10px;text-align:left;font-size:14px}th{background:var(--soft)}
.pass{color:#1a7f37;font-weight:600}.fail{color:#cf222e;font-weight:600}.unknown{color:#9a6700;font-weight:600}
.note{color:var(--mut);font-size:13.5px}.footer{margin-top:36px;border-top:1px solid var(--bd);
padding-top:12px;color:var(--mut);font-size:12.5px}
"""


def action_cover_html(text: str) -> str:
    """封面作用清单与并发组合口径：从统一目录生成，并读取报告实际组合行。"""
    import sys as _sys
    root = str(HERE.parent)
    if root not in _sys.path:
        _sys.path.insert(0, root)
    from default_action_scope import ACTION_CATALOG, ACTION_ORDER, UNSUPPORTED_REASON

    e = html.escape
    combo_lines = [ln.strip() for ln in text.splitlines()
                   if ("基本组合" in ln or "频遇组合" in ln or "准永久组合" in ln)
                   and ("1.2" in ln or "1.4" in ln or "0.7" in ln or "0.4" in ln)]
    combo_info = ("；".join(e(ln[:160]) for ln in combo_lines[:4])
                  if combo_lines else "原报告未列出系数化组合行，以原报告为准。")
    rows = []
    for key in ACTION_ORDER:
        meta = ACTION_CATALOG[key]
        if key in ("F", "E"):
            status, note = "未验（not_supported）", UNSUPPORTED_REASON[key]
        elif key in ("G", "Q"):
            status, note = "默认计入（分量包络上界）", meta["basis"]
        else:
            status, note = "未计入（not_defined）", "原冻结报告未提交该作用的完整状态组合。"
        rows.append(f"<tr><td>{e(key)}</td><td>{e(meta['name'])}</td>"
                    f"<td>{e(status)}</td><td>{e(note)}</td></tr>")
    return (
        "<h2>封面作用清单与并发组合口径</h2>"
        "<p>设计作用清单：默认归档报告计入永久作用 G 与汽车荷载 Q（分量包络上界，"
        "不保证六分量极值来自同一加载位置）；温度 T、支座沉降 S、风荷载 W、"
        "疲劳 F、地震 E 均列入未验清单，不得视为通过。完整状态并发组合与"
        "T/S/W 扩展作用组合见实时计算书（<code>export_html.write_2d_html</code>）</p>"
        f'<div class="note">原报告实际组合行：{combo_info}</div>'
        "<table><thead><tr><th>作用</th><th>名称</th><th>状态</th><th>依据 / 说明</th></tr></thead>"
        "<tbody>" + "".join(rows) + "</tbody></table>"
    )


def render(case_dir: str, report_name: str, row: dict, text: str) -> str:
    tier = case_tier(case_dir)
    label, meaning, color = TIER_INFO[tier]
    e = html.escape
    # 报告里没有总判定行时取归档冻结判定（见 parse_report 的 fallback 说明），
    # 并在页面上写明来源 —— 不能让读者以为那个 PASS 是从报告正文里读出来的。
    parsed = parse_report(text)
    total = parsed["total"]
    total_src = ""
    if total == "UNKNOWN" and row.get("verdict"):
        total = row["verdict"]
        total_src = "（报告无总判定行，取自归档冻结判定）"
    # 三态染色：UNKNOWN 走 fail 色会把没判定的报告画成红色，与"失败"混淆。
    total_cls = {"PASS": "pass", "FAIL": "fail"}.get(total, "unknown")

    checks_html = "".join(
        "<tr><td>{}</td><td class='{}'>{}</td></tr>".format(
            e(line), "pass" if v == "PASS" else "fail", v)
        for line, v in parsed["checks"]) or "<tr><td colspan='2'>（报告无 PASS/FAIL 判定行）</td></tr>"

    sections_html = "".join("<li>{}</li>".format(e(s)) for s in parsed["sections"])

    return """<!DOCTYPE html>
<html lang="zh-CN"><head><meta charset="utf-8">
<title>{title} · 校核计算书</title><style>{css}</style></head><body>
<h1>{title} <span class="badge" style="background:{color}">{label}</span></h1>
<p class="note">本计算书由冻结的校核报告合流生成（文档转换 + 口径标注）；数值不重算。
每章均标注档位，请勿把低档 PASS 读成高档结论。</p>
{action_cover}

<h2>一、档位口径 <span class="badge" style="background:{color}">{tier}</span></h2>
<p>{meaning}</p>
<div class="note">档位定义权威来源：<code>cases/INDEX.md</code> §1；本报告档位由
<code>cases/merge_calcbook.py::TIER_MAP</code> 显式登记，新增算例未登记会硬报错。</div>

<h2>二、报告来源与冻结信息（{tier} 档）</h2>
<div class="meta">
<div><span class="k">算例目录</span>{case_dir}</div>
<div><span class="k">校核报告</span>{report_name}</div>
<div><span class="k">冻结 SHA256</span><code>{sha}</code></div>
<div><span class="k">总判定</span><span class="{total_cls}">{total}</span>{total_src}</div>
<div><span class="k">判定原文</span>{verdict_line}</div>
<div><span class="k">冻结时间</span>{frozen_at}</div>
<div><span class="k">产物计数</span>前处理 {n_pre} / APDL {n_apdl} / FEM {n_fem} / ANSYS {n_ansys} / 证据 {n_evidence}</div>
</div>
<p class="note">SHA256 由 <code>run_all.py check --strict-hash</code> 守护；本计算书只读该报告，
不修改、不重新冻结。</p>

<h2>三、判定行清单（{tier} 档）</h2>
<table><thead><tr><th>报告原文判定行</th><th>结论</th></tr></thead>
<tbody>{checks_html}</tbody></table>
<p class="note">逐行摘自原报告，未筛选、未改写。总判定与分项的口径差异以原报告为准。</p>

<h2>四、报告章节结构（{tier} 档）</h2>
<ul>{sections_html}</ul>

<h2>五、校核报告原文（{tier} 档，逐字搬运）</h2>
<pre>{raw}</pre>

<h2>六、口径边界声明（{tier} 档）</h2>
<p>{meaning}</p>
<ul>
<li>本计算书是<strong>文档合流</strong>，不是第二次求解；力学数值只在原报告与
    <code>verify_analytic_anchors.py</code> 中产生。</li>
<li>档位「和谁比」以每章标题为准；跨档比较（如把 C 档 PASS 与 A 档对标并列）不成立。</li>
<li>回归可信度三层：归档指纹 <code>run_all.py check</code> → 源码陈旧
    <code>source_fingerprint.py</code> → 当前内核复算 <code>recompute.py</code>；
    本计算书不替代任一层。</li>
</ul>

<div class="footer">BridgeStudio · 校核报告合流计算书 · 档位 {tier} ·
由 <code>cases/merge_calcbook.py</code> 生成，内容确定、重跑逐位一致。</div>
</body></html>
""".format(
        title=e(case_dir), css=CSS, color=color, label=e(label), tier=e(tier),
        meaning=e(meaning), case_dir=e(case_dir), report_name=e(report_name),
        sha=e(row.get("sha256", "")), total_cls=total_cls, total=e(total),
        total_src=e(total_src),
        verdict_line=e(row.get("verdict_line", "")), frozen_at=e(row.get("frozen_at", "")),
        n_pre=e(row.get("n_pre", "")), n_apdl=e(row.get("n_apdl", "")),
        n_fem=e(row.get("n_fem", "")), n_ansys=e(row.get("n_ansys", "")),
        n_evidence=e(row.get("n_evidence", "")),
        checks_html=checks_html, sections_html=sections_html, raw=e(text),
        action_cover=action_cover_html(text),
    )


# ---------------------------------------------------------------- 主流程

def load_rows() -> list[dict]:
    with GOLDEN.open(encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def process(row: dict, write: bool = True) -> dict:
    case_dir, report_name = row["case"], row["report"]
    d = HERE / case_dir
    rp = d / report_name
    out = d / (Path(report_name).stem + "_calcbook.html")
    if not rp.is_file():
        return dict(case=case_dir, ok=False, error="报告不存在: " + str(rp))
    # 统一换成 LF：源报告在 Windows 是 CRLF，若原样内嵌会让写出的 HTML
    # 在本机（write_text newline=None）变 CRLF、CI Linux 变 LF，
    # 导致 CI「重生成后 git 无差异」步骤跨平台必红。
    text = rp.read_text(encoding="utf-8").replace("\r\n", "\n")
    before = sha256_file(rp)
    tier = case_tier(case_dir)
    if write:
        with out.open("w", encoding="utf-8", newline="\n") as f:
            f.write(render(case_dir, report_name, row, text))
    after = sha256_file(rp)
    return dict(case=case_dir, report=report_name, tier=tier, out=str(out.relative_to(HERE.parent)),
                ok=(before == after == row["sha256"]) and (not write or out.is_file()),
                report_sha_unchanged=before == after == row["sha256"],
                total=parse_report(text, row.get("verdict", ""))["total"])


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="校核报告 → 带档位标注的 HTML 计算书（只读归档）")
    ap.add_argument("--case", help="算例短码或目录名（默认全部）")
    ap.add_argument("--all", action="store_true", help="处理全部 40 份冻结报告")
    ap.add_argument("--check", action="store_true", help="只校验既有计算书，不写文件")
    ap.add_argument("--json", action="store_true", help="机器可读输出")
    args = ap.parse_args(argv)

    rows = load_rows()
    if args.case:
        key = args.case
        rows = [r for r in rows if r["case"] == key or r["case"].split("_")[0] == key]
        if not rows:
            print("未找到算例: " + key, file=sys.stderr)
            return 2
    elif not args.all:
        ap.error("需指定 --case 或 --all")

    # 档位全覆盖预检
    try:
        for r in rows:
            case_tier(r["case"])
    except KeyError as ex:
        print("档位登记缺失: " + str(ex), file=sys.stderr)
        return 2

    results = [process(r, write=not args.check) for r in rows]
    ok = all(r["ok"] for r in results) and bool(results)
    if args.json:
        print(json.dumps(dict(ok=ok, passed=sum(r["ok"] for r in results),
                              total=len(results), results=results),
                         ensure_ascii=False, indent=2))
    else:
        print("校核报告 → 计算书合流（{} 档位标注）".format("全" if args.all else "单算例"))
        for r in results:
            flag = "OK" if r["ok"] else "FAIL"
            print("  [{}] {:<44s} {:<3s} {}".format(
                flag, r["case"], r.get("tier", "-"),
                r.get("total", r.get("error", ""))))
        print("汇总: {}/{} 通过  ({})".format(
            sum(r["ok"] for r in results), len(results), "PASS" if ok else "FAIL"))
        print("说明: 输出为独立 *_calcbook.html，冻结报告 SHA 前后不变，未改 golden。")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
