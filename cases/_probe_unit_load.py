# -*- coding: utf-8 -*-
"""诊断：单位力单工况（-1 N @ node46）在 ANSYS 与 FEM 的位移是否一致。

若一致 -> 影响线提取环节（/SOLU 里 *GET 的时机）有问题；
若不一致 -> 力或刚度的量级有问题。
"""
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts" / "verify"))  # verify_* 已迁入 scripts/verify（2026-12-28）

from bridge_spec import NodalLoadDef, build_beam_bridge
from env_config import ENV
from solve_2d import solve_2d
from verify_rc_prestress_lane import H, B, TW, TF, NELEM, L_SPAN, write_inp

OUT = ROOT / "out" / "rc_prestress"
sp = build_beam_bridge(span=L_SPAN * 3, n_spans=3, n_elem=NELEM, shape="box",
                       h=H, b=B, tw=TW, tf=TF, material="混凝土 C50",
                       udl_kN=0.0, gravity=0.0)

for k in (16, 46, 31):
    sp1 = sp.model_copy(deep=True)
    sp1.nodal_loads = [NodalLoadDef(node=k, dof=2, value=-1.0)]
    stem = f"diag_unit_{k}"
    res = solve_2d(sp1, out_dir=OUT, dat_name=f"{stem}.dat")
    write_inp(stem, sp1, nodal=[(k, "FY", -1.0)])
    r = subprocess.run([str(ENV.ansys_exe), "-b", "-j", stem, "-i",
                        str(OUT / f"{stem}.inp"), "-o", str(OUT / f"{stem}_ansys.out")],
                       cwd=str(OUT), capture_output=True, text=True,
                       encoding="gbk", errors="replace")
    a = {}
    f = OUT / f"{stem}_disp.csv"
    if f.exists():
        for line in f.read_text(encoding="utf-8", errors="replace").splitlines():
            t = line.split()
            if len(t) >= 4:
                try:
                    a[int(float(t[0]))] = float(t[2])
                except ValueError:
                    pass
    fe = {n: v for (n, dof), v in res.final_disp.items() if dof == 2}
    print(f"\n--- 单位力 -1N @ node{k}  exit={r.returncode}  ansys行={len(a)} ---")
    for n in sorted({16, 31, 46, 61} & set(fe)):
        print(f"  node{n}: FEM {fe[n]:+.9e}  ANSYS {a.get(n, float('nan')):+.9e}"
              f"  比 {a.get(n, 0)/fe[n] if fe[n] else 0:.6f}")
