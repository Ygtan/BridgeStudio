"""3D 施工阶段倒拆（无应力状态法）验证。

为什么要这个脚本
--------------
无应力状态法要「从成桥态逆推出各阶段的无应力状态量」，因此必须有倒拆。
内核原本只有正装（``solveModel3DStages`` / ``...Nonlinear``），本次新增两条
**opt-in** 倒拆路径（线性 / 非线性），原有正装的输入输出口径一行未动：

    example_3d_stage_backward <model.dat>        # 线性，误差 O(ε0²)
    example_3d_stage_backward <model.dat> --nl   # 非线性，与正装同精度

判据设计的关键点
--------------
1. **倒拆顺序**：``out[0]`` 是成桥态（与正装相反）。取 ``back()`` 会拿到初始态
   并看起来"位移全 0"，这是最容易踩的坑，单列一条判据钉住。
2. **倒拆 vs 正装必须一致**：同求解器下应逐位相同。不一致说明累计状态
   （单元生死 / 荷载累计 / L0 继承）有错。
3. **线性倒拆的 ε0² 误差**：索的预应力靠 ``istrn=(L_ref−L0)/L0`` 折算，
   与精确解的差是 O(ε0²)。这是线性化的固有性质，不是缺陷——
   但**索承体系必须用 ``--nl``**，判据里把两者的差距量化出来。

用法::

    python cases/verify_3d_backward.py
    python cases/verify_3d_backward.py --report cases/BACKWARD3D_report.txt

产物只写 ``out/backward/``，不写 cases 归档、不动冻结基线。
"""
from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
for p in (str(ROOT), str(HERE)):
    if p not in sys.path:
        sys.path.insert(0, p)

from env_config import ENV                                   # noqa: E402
from model_spec_3d import (                                  # noqa: E402
    Boundary3D, Element3D, ElemTypeDef3D, Material3D, ModelSpec3D,
    Node3D, NodalLoad3D, RealConst3D, Stage3D,
)

OUT = ROOT / "out" / "backward"
NL_EXE = Path(ENV.fem_exe("example_3d_stage_nl.exe"))
BW_EXE = Path(ENV.fem_exe("example_3d_stage_backward.exe"))

CHECKS: list[dict] = []


def check(name: str, ok: bool, detail: str) -> None:
    CHECKS.append(dict(name=name, ok=bool(ok), detail=detail))


# ------------------------------------------------------------------ 解析
def parse_stage_file(p: Path) -> list[dict]:
    """读 .nlstage.txt / .backward*.txt：STAGE 号 + U(node,dof) + CABLE(elem→T,L0)。"""
    stages: list[dict] = []
    cur: dict | None = None
    sec = ""
    for raw in p.read_text(encoding="utf-8").splitlines():
        s = raw.strip()
        if s.startswith("STAGE "):
            parts = s.split()
            ndof = 0
            for tok in parts[2:]:
                if tok.startswith("ndof="):
                    ndof = int(tok.split("=", 1)[1])
            cur = dict(sid=int(parts[1]), U={}, cab={}, ndof=ndof)
            stages.append(cur)
            sec = ""
        elif s == "[U]":
            sec = "U"
        elif s == "[CABLE]":
            sec = "CABLE"
        elif s.startswith("["):
            sec = ""
        elif cur is not None and s and not s.startswith("#") and sec:
            t = s.split()
            try:
                if sec == "U" and len(t) >= 3:
                    cur["U"][(int(t[0]), int(t[1]))] = float(t[2])
                elif sec == "CABLE" and len(t) >= 3:
                    cur["cab"][int(t[0])] = (float(t[1]), float(t[2]))
            except ValueError:
                pass
    return stages


def run(exe: Path, dat: Path, *args: str) -> list[dict]:
    p = subprocess.run([str(exe), dat.name, *args], cwd=str(dat.parent),
                       capture_output=True, text=True, timeout=1800)
    if p.returncode != 0:
        raise RuntimeError(f"{exe.name} exit={p.returncode}: {p.stderr.strip()[:300]}")
    suffix = ".backward_nl.txt" if "--nl" in args else (
        ".backward.txt" if "backward" in exe.name else ".nlstage.txt")
    f = dat.parent / (dat.name + suffix)
    if not f.is_file():
        raise RuntimeError(f"没找到输出 {f}")
    return parse_stage_file(f)


# ------------------------------------------------------------------ 模型 A：三跨梁分批架设
def build_three_span() -> ModelSpec3D:
    """三跨连续箱梁，按跨分三阶段架设（单元 1-5 / 6-10 / 11-15）。"""
    from ansys_bridge_3d import build_box_beam_3d
    m = build_box_beam_3d(n_elem_per_span=5, udl_kN=20.0)
    nodes = {n.id: n for n in m.nodes}
    # 荷载按节点归属到跨：1..6 / 7..11 / 12..16
    buckets = [[], [], []]
    for ld in m.loads:
        x = nodes[ld.node].x
        k = 0 if x <= 30.0 + 1e-9 else (1 if x <= 60.0 + 1e-9 else 2)
        buckets[k].append(ld)
    stages = [
        Stage3D(id=1, activate=list(range(1, 6)), loads=buckets[0]),
        Stage3D(id=2, activate=list(range(6, 11)), loads=buckets[1]),
        Stage3D(id=3, activate=list(range(11, 16)), loads=buckets[2]),
    ]
    return m.model_copy(update=dict(title="three_span_staged", stages=stages,
                                    loads=[]))


# ------------------------------------------------------------------ 模型 B：单索（L0 守恒）
def build_cable() -> ModelSpec3D:
    E, A, L, l0 = 2.0e11, 1e-3, 10.0, 9.9
    return ModelSpec3D(
        title="cable_l0",
        nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
               Node3D(id=2, x=L, y=0.0, z=0.0)],
        materials=[Material3D(id=1, E=E, dens=0.0)],
        reals=[RealConst3D(id=1, A=A, IY=1e-8, IZ=1e-8, J=1e-8, G=8e10)],
        etypes=[ElemTypeDef3D(id=1, kind="CABLE", mat=1, real=1)],
        elements=[Element3D(id=1, etype=1, n1=1, n2=2)],
        boundaries=[Boundary3D(node=1, dofs=(1, 6)), Boundary3D(node=2, dofs=(2, 3))],
        stages=[Stage3D(id=1, activate=[1], unstrained={1: l0}),
                Stage3D(id=2, loads=[NodalLoad3D(node=2, dof=1, value=1.0e6)])],
    )


# ------------------------------------------------------------------ 比较
def worst_delta(a: dict, b: dict, scale: float) -> tuple[float, str]:
    worst, at = 0.0, ""
    for key, va in a.items():
        vb = b.get(key)
        if vb is None:
            continue
        d = abs(va - vb) / scale if scale > 0 else abs(va - vb)
        if d > worst:
            worst, at = d, f"N{key[0]}-d{key[1]}"
    return worst, at


def uz_scale(stages: list[dict]) -> float:
    vals = [abs(v) for s in stages for (n, d), v in s["U"].items() if d == 3]
    return max(vals) if vals else 1.0


# ------------------------------------------------------------------ 主流程
def main() -> tuple[int, str]:
    if not BW_EXE.is_file():
        print(f"内核缺失：{BW_EXE}", file=sys.stderr)
        return 2, ""
    OUT.mkdir(parents=True, exist_ok=True)
    lines: list[str] = ["3D 施工阶段倒拆验证（无应力状态法）", "=" * 72, ""]

    # ============ 模型 A：三跨梁分批架设 ============
    ma = build_three_span()
    dat = OUT / "three_span.dat"
    dat.write_text(ma.to_dat(), encoding="utf-8")
    for f in OUT.glob("three_span.dat.*"):
        f.unlink()
    fw = run(NL_EXE, dat)
    bw = run(BW_EXE, dat, "--nl")
    bw_lin = run(BW_EXE, dat)

    lines += [f"[模型 A] 三跨连续箱梁，按跨分 {len(ma.stages)} 阶段架设",
              f"  正装顺序 {[s['sid'] for s in fw]}",
              f"  倒拆顺序 {[s['sid'] for s in bw]}（非线性） / "
              f"{[s['sid'] for s in bw_lin]}（线性）", ""]

    order_fw = [s["sid"] for s in fw]
    order_bw = [s["sid"] for s in bw]
    check("倒拆首项 = 成桥态（不是初始态）", order_bw and order_bw[0] == order_fw[-1],
          f"倒拆首项 {order_bw[:1]}，正装末项 {order_fw[-1:]}")
    check("倒拆顺序与正装严格互逆", order_bw == list(reversed(order_fw)),
          f"{order_bw} vs reversed{fw and order_fw}")

    scale = uz_scale(fw)
    by_fw = {s["sid"]: s for s in fw}
    worst_nl, at_nl = 0.0, ""
    for s in bw:
        ref = by_fw.get(s["sid"])
        if ref is None:
            continue
        w, at = worst_delta(ref["U"], s["U"], scale)
        if w > worst_nl:
            worst_nl, at_nl = w, at
    check("非线性倒拆 = 正装（逐阶段 ≤1e-9）", worst_nl <= 1e-9,
          f"最差 {worst_nl:.3e} @ {at_nl}（归一基准 {scale:.3e} m）")

    worst_lin, at_lin = 0.0, ""
    for s in bw_lin:
        ref = by_fw.get(s["sid"])
        if ref is None:
            continue
        w, at = worst_delta(ref["U"], s["U"], scale)
        if w > worst_lin:
            worst_lin, at_lin = w, at
    # 纯梁模型里线性与非线性只差几何非线性效应，量级是「由大位移才产生的小量」
    # （中间支座节点的 x 向位移，竖向位移 2.3 mm 时约 0.5 μm）。用竖向位移极值
    # 归一后 1e-3 是合理带宽；收紧到 1e-4 会把物理正常的二阶效应判成错误。
    check("线性倒拆 ≈ 非线性正装（≤1e-3，几何非线性效应）", worst_lin <= 1e-3,
          f"最差 {worst_lin:.3e} @ {at_lin}（归一基准 {scale:.3e} m；"
          f"差异集中在二阶小量）")

    # 累计状态：倒拆按阶段号递减，自由度规模应单调不增
    ndofs = [s["ndof"] for s in bw]
    check("倒拆自由度规模随阶段号递减（逆序累计正确）",
          len(ndofs) >= 2 and all(a >= b for a, b in zip(ndofs, ndofs[1:])),
          f"各阶段 ndof {ndofs}（成桥在前）")

    # ============ 模型 B：单索 L0 守恒 ============
    mb = build_cable()
    dat2 = OUT / "cable_l0.dat"
    dat2.write_text(mb.to_dat(), encoding="utf-8")
    for f in OUT.glob("cable_l0.dat.*"):
        f.unlink()
    fw2 = run(NL_EXE, dat2)
    bw2 = run(BW_EXE, dat2, "--nl")
    l0s = [(s["sid"], s["cab"].get(1, (0.0, float("nan")))[1]) for s in bw2]
    check("索的 L0 逐阶段恒定（无应力状态法基本假定）",
          all(abs(v - 9.9) <= 1e-12 for _, v in l0s),
          " / ".join(f"阶段{sid}:{v!r}" for sid, v in l0s))

    Ts = [(s["sid"], s["cab"].get(1, (float("nan"), 0.0))[0]) for s in bw2]
    check("倒拆首项（成桥）索力 = 外载 1e6 N",
          abs(Ts[0][1] - 1.0e6) <= 1e-6 * 1e6, f"T={Ts[0][1]:.6f} N")
    check("倒拆末项（初始）索力 = 0（无应力）",
          abs(Ts[-1][1]) <= 1e-6, f"T={Ts[-1][1]:.3e} N")

    lines += [f"[模型 B] 单索 10 m，L0=9.9 m，两阶段",
              f"  L0 逐阶段 {[f'{s}:{v:.6f}' for s, v in l0s]}",
              f"  索力 {[f'{s}:{v:.3e}' for s, v in Ts]}", ""]

    # ============ 汇总 ============
    for c in CHECKS:
        lines.append(f"  [{'PASS' if c['ok'] else 'FAIL'}] {c['name']}")
        lines.append(f"         {c['detail']}")
    bad = [c for c in CHECKS if not c["ok"]]
    lines += ["", f"合计：{len(CHECKS) - len(bad)}/{len(CHECKS)} 通过，失败 {len(bad)} 条"]
    lines += [
        "",
        "-" * 72,
        "口径与边界",
        "1. 倒拆输出 out[0] 是成桥态；正装是 out[-1]。取错会拿到初始态。",
        "2. 线性倒拆的索预应力靠 istrn=(L_ref-L0)/L0 折算，误差 O(ε0²)：",
        "   ε0=1% 时单根索约 1 mm。索承体系必须用 --nl。",
        "3. 倒拆不施加预应力束 / 徐变 / 收缩 / 温度（与 2D 倒拆同口径），",
        "   含这些项的模型只能「倒拆给初值、正装做最终判定」。",
        "4. 阶段写 TENSION= 会被拒绝：它是反算 L0 的正问题，方向与倒拆相反。",
        "   先用正装求出 L0，再改写成 L0= 即可。",
        "5. 索鞍滑移重分配不在本路径内；悬索桥主缆走 cable_solver 的总长守恒。",
    ]
    text = "\n".join(lines)
    print(text)
    return (0 if not bad else 1), text


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--report", default=str(HERE / "BACKWARD3D_report.txt"))
    args = ap.parse_args()
    rc, txt = main()
    if txt:
        Path(args.report).write_text(txt + "\n", encoding="utf-8")
    sys.exit(rc)
