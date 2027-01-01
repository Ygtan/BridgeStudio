#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第 114 批：Midas MCT ``*ELASTICLINK`` GEN/RIGID 导出回写守卫。

覆盖：
1. MCT 导入在 SPRING/CE 上保留仅内存来源（iLINK/节点/GEN-RIGID/R_SD/刚度/
   DR/组名），不写 ``.dat``/JSON；
2. ``to_canonical()`` 输出精确 ``mct_elastic_links``，同时保留旧 ``elastic_links``
   聚合与 ``elastic_links_untagged`` 普通弹簧；
3. ``write_mct`` / ``write_midas_file`` 按原 GEN/RIGID、R_SD、iLINK、DR、组名回写，
   支持多行、混合 GEN、KN,MM 与未标记普通 SPRING 的旧汇总路径；
4. 改/删 SPRING 或 CE、元数据冲突、非法 canonical 拒写并告警；
5. 真实 FEM-Eigen 3D：TRUSS+GEN 弹簧并联与 RIGID ELNK 悬臂闭式解和 MCT 往返。
"""
from __future__ import annotations

import copy
import math
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
    sys.path.insert(0, str(ROOT / "scripts" / "verify"))  # verify_* 已迁入 scripts/verify（2026-12-28）
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from console_utf8 import setup_console  # noqa: E402

setup_console()

import export_formats as EF  # noqa: E402
import mct_io  # noqa: E402
import verify_mct_elasticlink as E  # noqa: E402
import verify_mct_offset as O  # noqa: E402
import verify_mct_rigidlink as R  # noqa: E402

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}"
          + (f"  [{detail}]" if detail else ""))


def near(a: float, b: float, rel: float = 1e-8, abs_: float = 1e-10) -> bool:
    return abs(a - b) <= max(abs_, rel * max(abs(a), abs(b)))


def _terms(ce) -> dict[tuple[int, int], float]:
    out: dict[tuple[int, int], float] = {}
    for t in ce.terms:
        node = int(t.node) if hasattr(t, "node") else int(t[0])
        dof = int(t.dof) if hasattr(t, "node") else int(t[1])
        coef = float(t.coef) if hasattr(t, "node") else float(t[2])
        out[(node, dof)] = out.get((node, dof), 0.0) + coef
    return out


def _ce_sets_equal(ca, cb, tol: float = 1e-9) -> bool:
    if len(ca) != len(cb):
        return False
    used = [False] * len(cb)
    for a in ca:
        ta = _terms(a)
        for i, b in enumerate(cb):
            if used[i]:
                continue
            tb = _terms(b)
            if (abs(float(a.constant) - float(b.constant)) <= tol
                    and set(ta) == set(tb)
                    and all(abs(ta[k] - tb[k]) <= max(
                        tol, tol * max(abs(ta[k]), abs(tb[k])))
                        for k in ta)):
                used[i] = True
                break
        else:
            return False
    return True


def _write_read(model, tmp: Path, stem: str):
    p = tmp / f"{stem}.mct"
    w = mct_io.write_mct(model, p)
    txt = p.read_text(encoding="utf-8")
    return w, txt, mct_io.read_mct_text(txt, title=stem)


def _springs(model) -> list[tuple[int, float]]:
    kinds = {t.id: t.kind for t in model.etypes}
    return sorted((int(e.edof), float(e.spring_k)) for e in model.elements
                  if kinds.get(e.etype) == "SPRING")


def _multi_gen_mct() -> str:
    """同一节点对两行 GEN，不同 iLINK/刚度/组名，不应合并成一行。"""
    txt = E._gen_mct()
    row2 = ("102, 2, 3, GEN, 0, NO, NO, NO, NO, NO, NO, "
            "3e9, 0, 0, 0, 0, 0, NO, 0.5, 0.5, GRP2")
    return txt.replace("*STLDCASE", row2 + "\n*STLDCASE", 1)


def _no_id_gen_mct() -> str:
    """旧写法：省略 iLINK，导出时应补唯一 iLINK。"""
    row = ("2, 3, GEN, 0, NO, NO, NO, NO, NO, NO, "
           "2e9, 0, 0, 3e9, 0, 0, NO, 0.5, 0.5, GRP")
    return E._gen_mct(link_line=row)


def offline_canonical() -> None:
    print("[1] 来源元数据、canonical mct_elastic_links 与旧 elastic_links 兼容（离线）")
    imp = mct_io.read_mct_text(E._gen_mct(), title="gen")
    m = imp.model
    cv, warns = EF.to_canonical(m)
    want_gen = [{
        "row": 1, "link_id": 101, "node_i": 2, "node_j": 3,
        "link": "GEN", "rigid": [False] * 6,
        "stiffness": [2e9, 0.0, 0.0, 3e9, 0.0, 0.0],
        "dry": 0.5, "drz": 0.5, "group": "GRP",
    }]
    check("GEN 21 字段：canonical 复原 iLINK/GEN/R_SD/刚度/DR/组名",
          imp.ok and _springs(m) == [(1, 2e9), (4, 3e9)]
          and cv.get("mct_elastic_links") == want_gen
          and cv.get("elastic_links_untagged") == []
          and not any("ELASTICLINK" in x or "约束方程" in x for x in warns),
          f"links={cv.get('mct_elastic_links')} warns={warns}")
    check("旧 canonical elastic_links 聚合保持不变（后端兼容）",
          cv.get("elastic_links") == [{
              "node_i": 2, "node_j": 3,
              "stiffness": [2e9, 0.0, 0.0, 3e9, 0.0, 0.0]}],
          str(cv.get("elastic_links")))
    check("来源元数据只驻内存：不写 .dat/JSON，SPRING 带 mct_elasticlink",
          "mct_elasticlink" not in m.model_dump_json()
          and "mct_elasticlink" not in m.to_dat()
          and all(e.source and e.source.get("kind") == "mct_elasticlink"
                  for e in m.elements if e.spring_k > 0),
          f"springs={len(_springs(m))}")
    m_copy = m.model_copy(update={"title": "copy"})
    check("model_copy 后 ELNK 来源仍保留",
          EF.to_canonical(m_copy)[0].get("mct_elastic_links") == want_gen,
          str(EF.to_canonical(m_copy)[0].get("mct_elastic_links")))

    rig = mct_io.read_mct_text(E._rigid_beam_mct(), title="rigid")
    rcv, rw = EF.to_canonical(rig.model)
    want_rig = [{
        "row": 1, "link_id": 201, "node_i": 2, "node_j": 3,
        "link": "RIGID", "rigid": [True] * 6,
        "stiffness": [0.0] * 6, "dry": 0.5, "drz": 0.5, "group": "GRP",
    }]
    check("RIGID：6 条 CE 带来源，canonical 保留 RIGID/iLINK/DR/组名",
          rig.ok and len(rig.model.ces) == 6
          and rcv.get("mct_elastic_links") == want_rig
          and rcv.get("elastic_links") == []
          and not any("无法映射为 Midas *RIGIDLINK" in x for x in rw),
          f"links={rcv.get('mct_elastic_links')} warns={rw}")
    check("RIGID 明示 ANSYS/Abaqus 不生成刚接，来源不泄漏 .dat/JSON",
          any("含刚性自由度的 Midas *ELASTICLINK" in x for x in rw)
          and "mct_elasticlink" not in rig.model.model_dump_json()
          and "mct_elasticlink" not in rig.model.to_dat()
          and rig.model.to_dat().count("*CE") == 7,
          str([x for x in rw if "ELASTICLINK" in x])[:180])

    per_dof = ("102, 2, 3, GEN, 0, YES, NO, NO, NO, NO, NO, "
               "0, 0, 0, 0, 0, 0, NO, 0.5, 0.5, GRP")
    one = mct_io.read_mct_text(E._gen_mct(link_line=per_dof))
    ocv, ow = EF.to_canonical(one.model)
    check("GEN R_SDx=YES：1 条 CE、canonical rigid[0]=True/刚度全 0",
          one.ok and len(one.model.ces) == 1
          and ocv.get("mct_elastic_links")[0]["rigid"] == [True, False, False, False, False, False]
          and ocv.get("mct_elastic_links")[0]["stiffness"] == [0.0] * 6
          and ocv.get("mct_elastic_links")[0]["link_id"] == 102
          and any("含刚性自由度的 Midas *ELASTICLINK" in x for x in ow),
          str(ocv.get("mct_elastic_links")))

    mix_line = ("103, 2, 3, GEN, 0, NO, NO, NO, YES, NO, NO, "
                "2e9, 0, 0, 0, 0, 0, NO, 0.5, 0.5, GRP")
    mix = mct_io.read_mct_text(E._gen_mct(link_line=mix_line))
    mcv, _mw = EF.to_canonical(mix.model)
    mrow = (mcv.get("mct_elastic_links") or [{}])[0]
    check("GEN 混合刚性+刚度：同时保留 1 SPRING 与 1 CE 到同一行",
          mix.ok and _springs(mix.model) == [(1, 2e9)]
          and len(mix.model.ces) == 1
          and mrow.get("rigid") == [False, False, False, True, False, False]
          and mrow.get("stiffness") == [2e9, 0.0, 0.0, 0.0, 0.0, 0.0]
          and mrow.get("link_id") == 103,
          str(mrow))

    mm = mct_io.read_mct_text(E._gen_mct(mm=True))
    check("KN,MM GEN 单位换算到 N/m 与 N·m/rad 后 canonical 与 N,M 相同",
          mm.ok and _springs(mm.model) == [(1, 2e9), (4, 3e9)]
          and EF.to_canonical(mm.model)[0].get("mct_elastic_links") == want_gen,
          str(EF.to_canonical(mm.model)[0].get("mct_elastic_links")))

    none_id = mct_io.read_mct_text(_no_id_gen_mct())
    nicv, _ = EF.to_canonical(none_id.model)
    check("旧写法省略 iLINK：导入 link_id=None，仍保留 GEN/刚度/组名",
          none_id.ok and nicv.get("mct_elastic_links")[0]["link_id"] is None
          and nicv.get("mct_elastic_links")[0]["stiffness"] == [2e9, 0, 0, 3e9, 0, 0]
          and nicv.get("mct_elastic_links")[0]["group"] == "GRP",
          str(nicv.get("mct_elastic_links")))

    mult = mct_io.read_mct_text(_multi_gen_mct())
    mul_cv, _ = EF.to_canonical(mult.model)
    mlinks = mul_cv.get("mct_elastic_links") or []
    check("同一节点对两行 GEN：canonical 保留两行 101/102 与各自刚度/组名",
          mult.ok and len(mlinks) == 2
          and [x["link_id"] for x in mlinks] == [101, 102]
          and [x["group"] for x in mlinks] == ["GRP", "GRP2"]
          and mlinks[0]["stiffness"][0] == 2e9 and mlinks[1]["stiffness"][0] == 3e9,
          str([(x['link_id'], x['group'], x['stiffness'][0]) for x in mlinks]))


def offline_export_roundtrip() -> None:
    print("\n[2] *ELASTICLINK GEN/RIGID 回写、往返与未标记普通弹簧（离线）")
    with tempfile.TemporaryDirectory(prefix="bs_elnk_exp_") as td:
        tmp = Path(td)
        gen_imp = mct_io.read_mct_text(E._gen_mct())
        gen = gen_imp.model
        cv, _ = EF.to_canonical(gen)
        w, txt, back = _write_read(gen, tmp, "gen")
        glines = [ln for ln in txt.splitlines() if ln.startswith("101,")]
        check("GEN 导出按原 iLINK/6 R_SD/6 刚度/DR/组名写回",
              len(glines) == 1
              and "101, 2, 3, GEN, 0, NO, NO, NO, NO, NO, NO, " in glines[0]
              and "2000000000, 0, 0, 3000000000, 0, 0, NO, 0.5, 0.5, GRP" in glines[0],
              str(glines))
        check("GEN 导出回读：SPRING 刚度/mct_elastic_links/elastic_links 一致",
              back.ok and not back.errors and not back.losses
              and _springs(back.model) == _springs(gen)
              and EF.to_canonical(back.model)[0].get("mct_elastic_links")
              == cv.get("mct_elastic_links")
              and EF.to_canonical(back.model)[0].get("elastic_links")
              == cv.get("elastic_links"),
              f"springs={_springs(back.model)} errs={back.errors}")
        p2 = tmp / "gen_canon.mct"
        EF.write_midas_file(cv, str(p2))
        t2 = p2.read_text(encoding="utf-8")
        check("write_midas_file(canonical) 与 write_mct 同源写精确 GEN",
              any(ln.startswith("101, 2, 3, GEN, 0,") for ln in t2.splitlines()),
              str([ln for ln in t2.splitlines() if ln.startswith("101,")]))

        rig_imp = mct_io.read_mct_text(E._rigid_beam_mct())
        rig = rig_imp.model
        _w, rtxt, rback = _write_read(rig, tmp, "rigid")
        check("RIGID 导出写原行并回读 6 CE 与行定义",
              "201, 2, 3, RIGID, 0, NO, 0.5, 0.5, GRP" in rtxt.splitlines()
              and rback.ok and len(rback.model.ces) == 6
              and _ce_sets_equal(rig.ces, rback.model.ces)
              and EF.to_canonical(rback.model)[0].get("mct_elastic_links")
              == EF.to_canonical(rig)[0].get("mct_elastic_links"),
              f"errs={rback.errors} ces={len(rback.model.ces)}")
        _w, rtxt2, _rb2 = _write_read(rback.model, tmp, "rigid_again")
        check("RIGID 二次导出保持同一行（幂等）",
              "201, 2, 3, RIGID, 0, NO, 0.5, 0.5, GRP" in rtxt2.splitlines())

        per = "102, 2, 3, GEN, 0, YES, NO, NO, NO, NO, NO, 0, 0, 0, 0, 0, 0, NO, 0.5, 0.5, GRP"
        one_imp = mct_io.read_mct_text(E._gen_mct(link_line=per))
        one = one_imp.model
        _w, otxt, oback = _write_read(one, tmp, "one")
        check("GEN R_SDx=YES 导出保留 YES 旗标，回读 1 CE 一致",
              per in otxt.splitlines() and oback.ok
              and len(oback.model.ces) == 1
              and _ce_sets_equal(one.ces, oback.model.ces),
              str([ln for ln in otxt.splitlines() if ln.startswith("102,")]))

        mix_line = ("103, 2, 3, GEN, 0, NO, NO, NO, YES, NO, NO, "
                    "2e9, 0, 0, 0, 0, 0, NO, 0.5, 0.5, GRP")
        mix_imp = mct_io.read_mct_text(E._gen_mct(link_line=mix_line))
        mix = mix_imp.model
        _w, mtxt, mback = _write_read(mix, tmp, "mix")
        expected_mix = ("103, 2, 3, GEN, 0, NO, NO, NO, YES, NO, NO, "
                        "2000000000, 0, 0, 0, 0, 0, NO, 0.5, 0.5, GRP")
        check("GEN 混合 R_SD+刚度导出同一行，回读 SPRING 与 CE 均一致",
              expected_mix in mtxt.splitlines() and mback.ok
              and _springs(mback.model) == _springs(mix)
              and _ce_sets_equal(mix.ces, mback.model.ces),
              f"errs={mback.errors} springs={_springs(mback.model)}")

        mm_imp = mct_io.read_mct_text(E._gen_mct(mm=True))
        mm = mm_imp.model
        _w, mmtxt, mmback = _write_read(mm, tmp, "mm")
        check("KN,MM GEN 导出为 N,M 的 2e9/3e9 并回读一致",
              any(ln.startswith("101, 2, 3, GEN, 0,")
                  and "2000000000, 0, 0, 3000000000, 0, 0" in ln
                  for ln in mmtxt.splitlines())
              and mmback.ok and _springs(mmback.model) == [(1, 2e9), (4, 3e9)]
              and EF.to_canonical(mmback.model)[0].get("mct_elastic_links")
              == EF.to_canonical(mm)[0].get("mct_elastic_links"),
              str([ln for ln in mmtxt.splitlines() if ln.startswith("101,")]))

        noid_imp = mct_io.read_mct_text(_no_id_gen_mct())
        noid = noid_imp.model
        _w, ntxt, nback = _write_read(noid, tmp, "noid")
        check("省略 iLINK 的旧 GEN 导出自动补正整数 iLINK 并回读一致",
              nback.ok and _springs(nback.model) == [(1, 2e9), (4, 3e9)]
              and any(", GEN, 0, NO, NO, NO, NO, NO, NO, 2000000000" in ln
                      for ln in ntxt.splitlines())
              and any(", 0.5, 0.5, GRP" in ln for ln in ntxt.splitlines()),
              str([ln for ln in ntxt.splitlines() if ", GEN, 0," in ln]))

        mult_imp = mct_io.read_mct_text(_multi_gen_mct())
        mult = mult_imp.model
        _w, mutxt, muback = _write_read(mult, tmp, "multi")
        check("同一节点对两行 GEN 独立回写 101/102，不合并、不丢组名",
              muback.ok and len(_springs(muback.model)) == 3
              and "101, 2, 3, GEN, 0," in mutxt and "GRP\n" in mutxt
              and "102, 2, 3, GEN, 0," in mutxt and "GRP2" in mutxt
              and len(EF.to_canonical(muback.model)[0].get("mct_elastic_links") or []) == 2,
              str([(x['link_id'], x['group']) for x in
                   (EF.to_canonical(muback.model)[0].get('mct_elastic_links') or [])]))

        # 无来源的普通 SPRING 仍走旧聚合 GEN 路径
        untag = gen.model_copy(deep=True)
        for e in untag.elements:
            if e.source is not None:
                e.source = None
        ucv, _ = EF.to_canonical(untag)
        _w, utxt, uback = _write_read(untag, tmp, "untag")
        check("去标记普通 SPRING：mct_elastic_links=[]，旧聚合 GEN 仍可往返",
              ucv.get("mct_elastic_links") == []
              and ucv.get("elastic_links_untagged") == ucv.get("elastic_links")
              and uback.ok and _springs(uback.model) == _springs(untag)
              and any(", GEN, 0, NO, NO, NO, NO, NO, NO, " in ln
                      for ln in utxt.splitlines()),
              str(ucv.get("elastic_links_untagged")))

        empty = mct_io.read_mct_text(E._gen_mct(include_link=False))
        ecv, ew = EF.to_canonical(empty.model)
        _w, etxt, _b = _write_read(empty.model, tmp, "empty")
        check("无 *ELASTICLINK 零污染：不写 *ELASTICLINK、无 ELNK/CE 告警",
              empty.ok and ecv.get("mct_elastic_links") == []
              and "*ELASTICLINK" not in etxt
              and not any("ELASTICLINK" in x or "约束方程" in x for x in ew),
              str(ew)[:140])


def offline_guards_and_stale() -> None:
    print("\n[3] 改/删 SPRING 或 CE、元数据冲突、非法 canonical 与不误判（离线）")
    with tempfile.TemporaryDirectory(prefix="bs_elnk_guard_") as td:
        tmp = Path(td)

        gen_imp = mct_io.read_mct_text(E._gen_mct())
        gen = gen_imp.model
        # 改弹簧刚度 → 精确 ELNK 行失效，保留普通 GEN 汇总并告警
        m_bad_k = gen.model_copy(deep=True)
        sp = next(e for e in m_bad_k.elements if e.spring_k > 0)
        sp.spring_k *= 1.5
        bcv, bw = EF.to_canonical(m_bad_k)
        _w, btxt, _b = _write_read(m_bad_k, tmp, "bad_k")
        check("改 SPRING 刚度后拒绝精确 ELNK 行，降为普通 GEN 并告警",
              bcv.get("mct_elastic_links") == []
              and bcv.get("elastic_links_untagged")
              and any("SPRING/*CE 与元数据不一致" in x for x in bw)
              and "101, 2, 3, GEN" not in btxt,
              str([x for x in bw if "ELASTICLINK" in x])[:170])

        rig_imp = mct_io.read_mct_text(E._rigid_beam_mct())
        rig = rig_imp.model
        r1 = rig.model_copy(deep=True)
        r1.ces[0].terms[0].coef += 0.1
        c1, w1 = EF.to_canonical(r1)
        _w, t1, _b = _write_read(r1, tmp, "bad_ce")
        check("改 RIGID ELNK 的 CE 系数后拒绝回写 *ELASTICLINK RIGID",
              c1.get("mct_elastic_links") == [] and "RIGID, 0," not in t1
              and any("SPRING/*CE 与元数据不一致" in x for x in w1)
              and any("无法映射为 Midas *RIGIDLINK" in x for x in w1),
              str([x for x in w1 if "ELASTICLINK" in x or "CE" in x])[:220])

        r2 = rig.model_copy(deep=True)
        r2.ces = r2.ces[:-1]
        c2, w2 = EF.to_canonical(r2)
        _w, t2, _b = _write_read(r2, tmp, "drop_ce")
        check("删除一条 RIGID ELNK CE 后拒绝回写 *ELASTICLINK RIGID",
              c2.get("mct_elastic_links") == [] and "RIGID, 0," not in t2
              and any("SPRING/*CE 与元数据不一致" in x for x in w2),
              str([x for x in w2 if "ELASTICLINK" in x])[:170])

        g2 = gen.model_copy(deep=True)
        springs_src = [e for e in g2.elements if e.spring_k > 0]
        springs_src[0].source["group"] = "OTHER"
        c3, w3 = EF.to_canonical(g2)
        check("同一 ELNK 行的 SPRING 来源元数据不一致时拒绝按原行回写",
              c3.get("mct_elastic_links") == []
              and any("来源元数据不一致" in x for x in w3),
              str([x for x in w3 if "ELASTICLINK" in x])[:170])

        r3 = rig.model_copy(deep=True)
        r3.ces[0].source["stiffness"][0] = 10.0
        c4, w4 = EF.to_canonical(r3)
        check("RIGID 来源元数据混入非零刚度时拒绝按原行回写",
              c4.get("mct_elastic_links") == []
              and any("RIGID 却不满足全刚零刚度" in x for x in w4),
              str([x for x in w4 if "ELASTICLINK" in x])[:170])

        cv, _ = EF.to_canonical(rig)
        bad = copy.deepcopy(cv)
        bad["mct_elastic_links"] = [
            {"link_id": 201, "node_i": 2, "node_j": 99, "link": "RIGID",
             "rigid": [True] * 6, "stiffness": [0.0] * 6,
             "dry": 0.5, "drz": 0.5, "group": ""},
            {"link_id": 202, "node_i": 2, "node_j": 2, "link": "GEN",
             "rigid": [False] * 6, "stiffness": [1e9, 0, 0, 0, 0, 0],
             "dry": 0.5, "drz": 0.5, "group": ""},
            {"link_id": 203, "node_i": 2, "node_j": 3, "link": "RIGID",
             "rigid": [True] * 6, "stiffness": [1e9, 0, 0, 0, 0, 0],
             "dry": 0.5, "drz": 0.5, "group": ""},
        ]
        bad["elastic_links_untagged"] = []
        p_bad = tmp / "bad.mct"
        w_bad = mct_io.write_mct_from_canonical(bad, p_bad)
        t_bad = p_bad.read_text(encoding="utf-8")
        check("canonical 非法 mct_elastic_links（坏节点/重合/RIGID带刚度）逐条拒写",
              "*ELASTICLINK" not in t_bad
              and sum(1 for x in w_bad if "*ELASTICLINK 精确条目" in x) == 3,
              str([x for x in w_bad if "ELASTICLINK" in x])[:240])

        # 刚接/偏移 CE 不应被误判为 ELNK
        for label, txt in (("*RIGIDLINK", R._rigid_mct()),
                           ("*OFFSET", O._offset_mct())):
            mm_imp = mct_io.read_mct_text(txt)
            mm = mm_imp.model
            mcv, _ = EF.to_canonical(mm)
            _w, mtxt, _b = _write_read(mm, tmp, f"ce_{label.strip('*')}")
            check(f"{label} 的 CE 不误判为 *ELASTICLINK",
                  mcv.get("mct_elastic_links") == [] and "*ELASTICLINK" not in mtxt,
                  f"links={mcv.get('mct_elastic_links')}")


def offline_export_all() -> None:
    print("\n[4] export_all：GEN/RIGID 写回与 ANSYS/Abaqus 边界（离线）")
    with tempfile.TemporaryDirectory(prefix="bs_elnk_all_") as td:
        rig_imp = mct_io.read_mct_text(E._rigid_beam_mct())
        rig = rig_imp.model
        out = EF.export_all(rig, td, stem="rigid")
        ans = Path(out["paths"]["ansys"]).read_text(encoding="utf-8")
        abq = Path(out["paths"]["abaqus"]).read_text(encoding="utf-8")
        mct = Path(out["paths"]["midas"]).read_text(encoding="utf-8")
        check("export_all：RIGID ELNK 写入 MCT，warnings 明示 ANSYS/Abaqus 不生成刚接",
              "201, 2, 3, RIGID, 0, NO, 0.5, 0.5, GRP" in mct
              and any("*ELASTICLINK 已写入 MCT" in x and "不生成这些刚接" in x
                      for x in out["warnings"]),
              str([x for x in out["warnings"] if "ELASTICLINK" in x]))
        check("ANSYS/Abaqus 文件内写 RIGID ELNK 未导出警告注释",
              "*ELASTICLINK rigid link(s) not exported to APDL" in ans
              and "*ELASTICLINK rigid link(s) not exported to Abaqus" in abq
              and all(ln.lstrip().startswith("!")
                      for ln in ans.splitlines() if "*ELASTICLINK" in ln)
              and all(ln.lstrip().startswith("**")
                      for ln in abq.splitlines() if "*ELASTICLINK" in ln),
              f"ans={'ELASTICLINK' in ans} abq={'ELASTICLINK' in abq}")

        gen_imp = mct_io.read_mct_text(E._gen_mct())
        gen = gen_imp.model
        out_g = EF.export_all(gen, td, stem="gen")
        gmct = Path(out_g["paths"]["midas"]).read_text(encoding="utf-8")
        check("export_all：GEN 写精确行，既有离散弹簧未导出 warning 保留",
              "101, 2, 3, GEN, 0, NO, NO, NO, NO, NO, NO," in gmct
              and any("离散弹簧已写入 MCT" in x for x in out_g["warnings"]),
              str([x for x in out_g["warnings"] if "ELASTICLINK" in x]))


def real_kernel() -> None:
    print("\n[5] 真实 FEM-Eigen 3D：GEN 弹簧与 RIGID ELNK 闭式解及往返（无内核时 SKIP）")
    try:
        from fem_eigen_3d import fem_eigen_3d_available
        from solver_3d import solve
    except Exception as exc:  # noqa: BLE001
        print(f"  SKIP 真实 *ELASTICLINK 往返（{exc}）")
        return
    if not fem_eigen_3d_available():
        print("  SKIP 真实 *ELASTICLINK 往返（缺 example_3d_grillage.exe）")
        return

    with tempfile.TemporaryDirectory(prefix="bs_elnk_real_") as td:
        tmp = Path(td)
        gen0_imp = mct_io.read_mct_text(E._gen_mct())
        gen0 = gen0_imp.model
        _w, _t, gen_back = _write_read(gen0, tmp, "gen_rt")
        rg0 = solve(gen0_imp.solve_model(), out_dir=tmp / "g0")
        rg1 = solve(gen_back.solve_model(), out_dir=tmp / "g1")
        du_g = max(abs(rg0.final_disp[k] - rg1.final_disp.get(k, 0.0))
                   for k in rg0.final_disp)
        want_gen = 1000.0 / (2.0e9 + 2.0e9)
        ux = rg1.final_disp.get((2, 1), math.nan)
        check("真实 FEM 3D TRUSS+GEN 弹簧：往返位移一致且命中 P/(EA/L+k)",
              gen_back.ok and du_g < 1e-10 and near(ux, want_gen, 2e-5, 1e-12),
              f"u={ux:.9g} want={want_gen:.9g} dU={du_g:.3g}")

        rig0_imp = mct_io.read_mct_text(E._rigid_beam_mct())
        rig0 = rig0_imp.model
        _w, _t, rig_back = _write_read(rig0, tmp, "rig_rt")
        rr0 = solve(rig0_imp.solve_model(), out_dir=tmp / "r0")
        rr1 = solve(rig_back.solve_model(), out_dir=tmp / "r1")
        du_r = max(abs(rr0.final_disp[k] - rr1.final_disp.get(k, 0.0))
                   for k in rr0.final_disp)
        db_r = max(abs((rr0.final_beam.get(k) or {}).get(c, 0.0)
                       - (rr1.final_beam.get(k) or {}).get(c, 0.0))
                   for k in set(rr0.final_beam) & set(rr1.final_beam)
                   for c in ("N", "Vy", "Vz", "T", "My", "Mz"))
        want_rig = -1000.0 * 10.0 ** 3 / (3.0 * 2.0e11 * 1.0e-4)
        u2 = rr1.final_disp.get((2, 3), math.nan)
        u3 = rr1.final_disp.get((3, 3), math.nan)
        rigid_eq = all(
            math.isfinite(rr1.final_disp.get((2, k), math.nan))
            and abs(rr1.final_disp.get((2, k), 0.0)
                    - rr1.final_disp.get((3, k), 0.0)) < 1e-8
            for k in range(1, 7))
        check("真实 FEM 3D RIGID ELNK：往返差 0，悬臂 -PL³/(3EI) 且主从 6 DOF 相等",
              rig_back.ok and du_r < 1e-10 and db_r < 1e-4
              and near(u2, want_rig, 2e-5, 1e-9) and near(u3, want_rig, 2e-5, 1e-9)
              and rigid_eq,
              f"u2={u2:.9g} u3={u3:.9g} want={want_rig:.9g} dU={du_r:.3g} dB={db_r:.3g}")

        mm0_imp = mct_io.read_mct_text(E._gen_mct(mm=True))
        mm0 = mm0_imp.model
        _w, _t, mm_back = _write_read(mm0, tmp, "mm_rt")
        rm0 = solve(mm0_imp.solve_model(), out_dir=tmp / "m0")
        rm1 = solve(mm_back.solve_model(), out_dir=tmp / "m1")
        du_m = max(abs(rm0.final_disp[k] - rm1.final_disp.get(k, 0.0))
                   for k in rm0.final_disp)
        ux_mm = rm1.final_disp.get((2, 1), math.nan)
        check("KN,MM GEN 导出 N,M 回读求解：P/(EA/L+k) 与往返一致",
              mm_back.ok and du_m < 1e-10
              and near(ux_mm, want_gen, 2e-5, 1e-12),
              f"u={ux_mm:.9g} want={want_gen:.9g} dU={du_m:.3g}")


def main() -> int:
    offline_canonical()
    offline_export_roundtrip()
    offline_guards_and_stale()
    offline_export_all()
    real_kernel()
    passed = sum(1 for _, ok, _ in CHECKS if ok)
    print("\n" + "=" * 74)
    print(f"  {passed}/{len(CHECKS)} 通过")
    print("=" * 74)
    if passed != len(CHECKS):
        for name, ok, detail in CHECKS:
            if not ok:
                print(f"  FAIL  {name}  {detail}")
    return 0 if passed == len(CHECKS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
