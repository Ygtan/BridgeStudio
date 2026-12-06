# -*- coding: utf-8 -*-
"""§44 施工过程 FEM↔Midas LIVE 对拍守卫（证据锁定，缺失 SKIP）。

证据 `out/midas_stage_live_result.json` 由 `midas_compare_stage_live.py`
真跑生成，含 GUI+API 通道下的 Midas `/db/STAG` 两阶段模型与
`/post/table DISPLACEMENTG` 工况位移，以及 FEM 同构单工况/两阶段
链结果。换机器无 Midas 通道时该文件缺失 → SKIP，不虚报 PASS。

守卫复核：
1. 若证据存在：逐项重算 FEM 闭式锚点；核对 Midas 工况位移与 FEM
   成桥态单工况逐值一致；核对 worst_rel 与 PASS 计数；
2. 若证据缺失：SKIP 并核对脚本/报告口径边界仍在（不声称 Midas
   阶段累计位移 PASS）。
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "cases"))

CHECKS: list[tuple[str, bool, str]] = []
E, A, IY, P = 3.0e10, 1.0, 1e-3, 5000.0
L = 10.0
ATOL, RTOL = 1e-7, 1e-5


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def close(a: float, b: float) -> bool:
    return math.isclose(float(a), float(b), rel_tol=RTOL, abs_tol=ATOL)


def main() -> int:
    print("=" * 70)
    print("§44 施工过程 FEM↔Midas LIVE 对拍守卫")
    print("=" * 70)

    script = ROOT / "midas_compare_stage_live.py"
    st = script.read_text(encoding="utf-8")
    check("对拍脚本存在且声明 STAG/STCT",
          "/db/STAG" in st and "/db/STCT" in st)
    check("声明成桥态口径边界",
          "成桥态" in st and "不宣称" in st and "cs_stage" in st)
    check("声明 Midas 累计表本机不可用",
          "DISP_OPT" in st and "返回全零" in st)

    ev = ROOT / "out" / "midas_stage_live_result.json"
    if not ev.is_file():
        check("LIVE 证据缺失 → SKIP", True, str(ev.relative_to(ROOT)))
        print("[SKIP] 无 Midas LIVE 证据，按缺失 SKIP 处理，不虚报 PASS")
    else:
        d = json.loads(ev.read_text(encoding="utf-8"))
        check("证据模型 = 两阶段悬臂", "2 阶段" in d.get("model", ""))
        th = d["theory"]
        EI = E * IY
        # 闭式独立重算
        check("闭式 s1_u2",
              close(th["s1_u2"], -P * 5 ** 3 / (3 * EI)))
        check("闭式 s1_u3",
              close(th["s1_u3"], -P * 25 * (3 * L - 5) / (6 * EI)))
        check("闭式 s2_u3",
              close(th["s2_u3"], -P * L ** 3 / (3 * EI)))

        fem = d["fem"]
        check("FEM 阶段1 未激活 N3=0",
              close(fem["stage1"]["3"], 0.0))
        check("FEM 成桥态 N3 = 全载闭式",
              close(fem["final"]["3"], th["s2_u3"]))
        check("FEM 成桥态 N2 = 两阶段增量之和",
              close(fem["final"]["2"],
                    fem["stage1"]["2"] + fem["stage2_increment"]["2"]))

        midas = d["midas"]
        check("Midas 两阶段定义", len(midas["stag"].get("STAG", {})) == 2)
        check("Midas 线性无时变控制",
              midas["stct"]["STCT"]["1"]["iINC_NLA"] == 0
              and midas["stct"]["STCT"]["1"]["bINC_TDE"] is False)

        worst = 0.0
        # Midas 工况表 vs FEM 成桥态单工况，逐节点 DZ
        for tag in ("P1", "P2"):
            for n in (1, 2, 3):
                m = float(midas[tag][str(n)]["DZ"])
                f = float(fem["final_cases"][tag][str(n)])
                check(f"{tag} N{n} DZ FEM≡Midas", close(m, f),
                      f"{m:.6g}/{f:.6g}")
                if max(abs(m), abs(f)) > 1e-12:
                    worst = max(worst, abs(m - f) / max(abs(m), abs(f)))
        check("worst_rel < 1e-5", worst < 1e-5, f"{worst:.3e}")
        check("证据 worst_rel 自洽",
              close(d["worst_rel"], worst) if worst > 0
              else d["worst_rel"] < 1e-5)
        n_ok = sum(1 for c in d["checks"] if c["ok"])
        check("证据计数全通过", n_ok == len(d["checks"]),
              f"{n_ok}/{len(d['checks'])}")

    n_pass = sum(1 for _, ok, _ in CHECKS if ok)
    print(f"\n  {n_pass}/{len(CHECKS)} PASS")
    for name, ok, detail in CHECKS:
        if not ok:
            print(f"  FAIL  {name}  {detail}")
    return 0 if n_pass == len(CHECKS) else 1


if __name__ == "__main__":
    sys.exit(main())
