"""按算例定向刷新 golden.csv 的冻结行（只改点名的算例，其余逐字节不动）。

为什么需要它
------------
``run_all.py freeze`` 是**全量重建**：它给每一行都盖当前时间戳，于是「重刷
5 个算例的归档」会连带把另外 35 行的 ``frozen_at`` 也改掉 —— 40 行全红，
评审时根本看不出这轮到底动了什么。归档重刷是常做的事（建造器改编号、换
内核版本、补口径注记），应当有办法只动该动的那几行。

口径与 ``run_all.freeze`` 完全一致（直接复用它的函数，不另写一份判定）：
    sha256          = run_all.sha256(报告文件)
    verdict         = run_all.judge_report(报告)
    verdict_line    = run_all.verdict_line(报告文本)
    n_pre/n_apdl/...= run_all.artifact_counts(算例目录)

用法::

    python cases/refresh_golden.py --case CB3D21,CB3D22
    python cases/refresh_golden.py --case CB3D05 --dry-run

任何点名的算例若判定不是 PASS，**整体不写盘**并返回非零 —— 冻结基线不允许
留一行 FAIL 进去（那会让 ``run_all check`` 永远红，且分不清是回归还是本来
就没通过）。
"""

from __future__ import annotations

import argparse
import csv
import io
import re
import sys
from datetime import datetime
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import run_all as RA  # noqa: E402  （复用其判定与计数口径，不复制一份）


def resolve(token: str) -> tuple[str, Path, list[Path]]:
    """把 ``CB3D21`` / 目录名 解析成 (目录名, 目录, 报告路径列表)。

    一个算例目录可能有多份 ``*report*.txt``（例如 ``*_report.txt`` 与
    ``*_compare_report.txt``），全部都要刷 —— golden 是按 (算例, 报告文件)
    两元组作键的，漏一份就会留下过期的 sha256。
    """
    token = token.strip()
    if not token:
        raise SystemExit("空的算例名")
    dirs = [d for d in RA.case_dirs() if d.name == token or d.name.split("_")[0] == token]
    if not dirs:
        raise SystemExit("找不到算例目录: {}".format(token))
    if len(dirs) > 1:
        raise SystemExit("算例名不唯一: {} -> {}".format(
            token, ", ".join(d.name for d in dirs)))
    d = dirs[0]
    # 复用 run_all 的报告发现口径（含 "*report*.txt" 与排除内核原始报告两条规则），
    # 只按目录过滤，不另抄一份 glob 条件。
    reports = [rep for cname, rep in RA.discover_reports() if cname == d.name]
    if not reports:
        raise SystemExit("{} 下没有可冻结的校核报告".format(d.name))
    return d.name, d, reports


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="定向刷新 golden.csv 的冻结行")
    ap.add_argument("--case", required=True,
                    help="算例短码或目录名，逗号分隔（CB3D21,CB3D22）")
    ap.add_argument("--dry-run", action="store_true", help="只打印将要写入的内容")
    args = ap.parse_args(argv)

    tokens = [t for t in args.case.split(",") if t.strip()]
    targets: list[tuple[str, Path, list[Path]]] = [resolve(t) for t in tokens]

    # ---- 先算、后写：任何一份报告非 PASS 就整体不落盘 ----
    now = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    new_rows: dict[tuple[str, str], dict] = {}
    bad: list[str] = []
    for case_name, case_dir, reports in targets:
        for rep in reports:
            text = rep.read_text(encoding="utf-8", errors="replace")
            v = RA.judge_report(rep)
            c = RA.artifact_counts(case_dir)
            print("  {:<38} {:<44} {}".format(case_name, rep.name, v))
            if v != "PASS":
                bad.append("{} / {} 判定 {}".format(case_name, rep.name, v))
            new_rows[(case_name, rep.name)] = dict(
                case=case_name, report=rep.name, sha256=RA.sha256(rep),
                verdict=v, verdict_line=RA.verdict_line(text),
                n_pre=c["pre"], n_apdl=c["apdl"], n_fem=c["fem"],
                n_ansys=c["ansys"], n_evidence=c["evidence"], frozen_at=now)
    if bad:
        print("\n拒绝写盘：以下报告判定非 PASS")
        for b in bad:
            print("  - " + b)
        return 1

    # ---- 按「原文逐行替换」写回，不用 csv.DictWriter 整表重写 ----
    # 为什么不能用 csv 模块重写：golden.csv 是历史文件，行尾极不统一
    # （实测同时存在 `\r\r\r\n` 与 `\r\n` 两种，是早年文本模式多次转换的
    # 残留）。用 csv 重写会把 44 行全部规整成一种行尾 → 整个文件变成
    # 43 行假 diff，评审时看不出这轮只改了 4 行。这里只在命中的行上换内容，
    # 每行**保留自己的原行尾字节**。
    raw = RA.GOLDEN.read_bytes().decode("utf-8")
    segs = re.split(r"(?<=\n)", raw)
    out_segs: list[str] = []
    seen: set[tuple[str, str]] = set()
    changed = 0
    for seg in segs:
        if not seg:
            continue
        body = seg.rstrip("\r\n")
        tail = seg[len(body):]
        try:
            fields = next(csv.reader([body]))
        except (csv.Error, StopIteration):
            out_segs.append(seg)
            continue
        if len(fields) != len(RA.GOLDEN_FIELDS):
            out_segs.append(seg)
            continue
        cur = dict(zip(RA.GOLDEN_FIELDS, fields))
        k = (cur["case"], cur["report"])
        if k not in new_rows:
            out_segs.append(seg)
            continue
        seen.add(k)
        # 先看「除时间戳外」有没有实质变化：没有就不碰这一行 ——
        # frozen_at 是「这个冻结值什么时候算出来的」，不是「上次跑本工具的时间」。
        # 报告逐字节没变却把时间戳盖掉，等于伪造一次重冻结。
        content_fields = [f for f in RA.GOLDEN_FIELDS if f != "frozen_at"]
        if all(str(cur.get(f)) == str(new_rows[k].get(f)) for f in content_fields):
            out_segs.append(seg)
            continue
        changed += 1
        diff = [f for f in RA.GOLDEN_FIELDS if str(cur.get(f)) != str(new_rows[k].get(f))]
        print("  更新 {:<34} 字段: {}".format(k[0], ", ".join(diff)))
        buf = io.StringIO()
        csv.writer(buf, lineterminator="").writerow(
            [new_rows[k][f] for f in RA.GOLDEN_FIELDS])
        out_segs.append(buf.getvalue() + tail)
    missing = set(new_rows) - seen
    if missing:
        print("\n以下报告不在 golden 里（需先 freeze 建行）:")
        for k in sorted(missing):
            print("  - {} / {}".format(*k))
        return 1

    if args.dry_run:
        print("\n(dry-run) 未写盘；命中 {} 行，其中 {} 行有实质变化".format(
            len(seen), changed))
        return 0
    if not changed:
        print("\n内容与既有冻结值一致，未改写 golden.csv")
        return 0

    RA.GOLDEN.write_bytes("".join(out_segs).encode("utf-8"))
    print("\n已刷新 golden.csv：{} 行（总 {} 行）".format(len(seen), len(segs) - 1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
