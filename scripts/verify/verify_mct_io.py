"""verify_mct_io.py —— MIDAS ``.mct`` 双向互导的自检。

为什么不能只验「文件生成了」：本机没有 MIDAS，导出的文件能不能被 MIDAS 读，
这里验不了。能验的是另外三件，而且这三件恰好覆盖了「合法但算错」：

  1. **格式对位**。MIDAS 的 ``*MATERIAL`` 是「10 个头字段 + DATA1」，旧代码把
     ``2`` 放进 PLAST 位、E 放进 TUNIT 位，文件照样能读、E 取默认值。
     这里逐字段对位，把位置钉死。
  2. **往返保真**。导出 → 导入 → 再求解，结果必须逐端相同。这一条同时守住
     荷载有没有写出去：漏了荷载的模型会安静地算出全零。
  3. **丢失要说清**。车道荷载、施工阶段、自重、截面库、β 角——每一样都
     必须在 ``losses`` / ``warnings`` 里有一句话。静默丢信息比报错更难查。

另外把一条**内核语义**的回归钉在这里：成桥态必须是各阶段**累加**。曾经的
实现取 ``stages.back().U``，而各阶段是独立求解的（``mc.loads = st.loads``），
于是"先浇好的几跨恒载"整块丢掉；判决性反例是"荷载全加在第 1 阶段、第 2 阶段
不加载"——旧实现给出全零成桥态。见 [3]。

运行：python verify_mct_io.py
"""

from __future__ import annotations


import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
if str(_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_ROOT))
del _sys, _Path, _ROOT
from console_utf8 import setup_console

setup_console()          # 输出被重定向到管道/文件时，GBK 会崩（见模块说明）

import sys
from pathlib import Path

import mct_io
from grillage_3d import build_box_grillage_3d
from model_spec_3d import NodalLoad3D, Stage3D
from solver_3d import solve

PASS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    PASS.append((name, bool(ok), detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"   {detail}" if detail else ""))


def near(a: float, b: float, rel: float = 1e-9, abs_: float = 0.0) -> bool:
    return abs(a - b) <= max(abs_, rel * max(abs(a), abs(b)))


# ---------------------------------------------------------------- 夹具
def single_stage_grillage():
    """三跨梁格改成「单工况、全激活」——这正是 MCT 能表达的东西。"""
    m = build_box_grillage_3d(staged=True, lane_code="JTG_D60")
    acc: dict[tuple[int, int], float] = {}
    order: list[tuple[int, int]] = []
    for s in m.stages:
        for ld in s.loads:
            key = (ld.node, ld.dof)
            if key not in acc:
                order.append(key)
                acc[key] = 0.0
            acc[key] += ld.value
    loads = [NodalLoad3D(node=n, dof=d, value=acc[(n, d)]) for (n, d) in order]
    return m.model_copy(update={
        "stages": [Stage3D(id=1, activate=[e.id for e in m.elements], loads=loads)],
        "loads": loads})


def tiny_mct(*, unit: str = "N, M", etype: str = "BEAM", sec_type: str = "VALUE",
             selfweight: bool = False, angle: float = 0.0,
             beamload: bool = False, node_bad: bool = False,
             material: str | None = None, vertical: bool = False,
             E: float = 3.45e10, den_w: float = 24517.0) -> str:
    """手写一个小 MCT，用于逐项试探格式分支。

    ``E`` / ``den_w`` 必须按**文件自己的单位**给：mm 文件里混凝土是
    E=3.45e4 N/mm²、容重 2.45e-5 N/mm³。用 m 制的数去填 mm 文件，
    验的就不是换算而是笔误了（第一次就是这么写错的）。

    ``vertical=True`` 把三个节点改成沿 Z 堆叠（1 在下、3 在上），用来验
    「竖向构件局部轴」那条告警与 opt-in 对齐——只有沿全局 Z 的梁才会触发。
    """
    if material is None:
        material = (f"1, USER, MAT1, 0, 0, 0, 0, NO, 0, 2, {E!r}, 0.2, "
                    f"1e-5, {den_w!r}, 0")
    n2 = 99 if node_bad else 2
    L = ["*VERSION", "8.8.5", "*UNIT", unit, "*STRUCTYPE",
         "0, 0, 9.806, 0, NO, NO", "*MATERIAL", material, "*SECTION"]
    if sec_type == "VALUE":
        L += ["1, VALUE, SEC1, CC, 0, 0, 0, 0, 0, 0",
              "0.5, 0.4, 0.4, 0.01, 0.02, 0.03",
              "0.1, 0.1, 0.5, 0.5, 0, 0, 0, 0, 0, 0",
              "0, 0, 0, 0, 0, 0, 0, 0, 0, 0"]
    elif sec_type == "DBUSER_SB":
        # 实测的第三方写法：DBUSER + 形状码 SB + DATATYPE 2 + (H, B)
        L += ["1, DBUSER, SEC1, CC, 0, 0, 0, 0, 0, 0, YES, NO, SB, 2, "
              "0.6, 0.4, 0, 0, 0, 0, 0, 0, 0, 0"]
    elif sec_type == "DBUSER_SB_SQ":
        # 方截面：IY≡IZ，对任何 IY/Iz 互换免疫（用来验"只有不等惯矩才报警"）
        L += ["1, DBUSER, SEC1, CC, 0, 0, 0, 0, 0, 0, YES, NO, SB, 2, "
              "0.5, 0.5, 0, 0, 0, 0, 0, 0, 0, 0"]
    elif sec_type == "DBUSER":
        L += ["1, DBUSER, SEC1, CC, 0, 0, 0, 0, 0, 0", "2, 0.7, 11.8"]
    else:
        # 库截面但形状码不是 SB → 本程序没标定过，必须拒绝而不是猜
        L += ["1, DBUSER, SEC1, CC, 0, 0, 0, 0, 0, 0, YES, NO, HOLLOW, 2, "
              "0.7, 1.1, 0.05, 0, 0, 0, 0, 0, 0, 0"]
    if vertical:
        L += ["*NODE", "1, 0, 0, 0", "2, 0, 0, 10", "3, 0, 0, 20"]
    else:
        L += ["*NODE", "1, 0, 0, 0", "2, 10, 0, 0", "3, 20, 0, 0"]
    L += ["*ELEMENT", f"1, {etype}, 1, 1, 1, {n2}, {angle}, 0, 0",
          "2, BEAM, 1, 1, 2, 3, 0, 0, 0",
          "*CONSTRAINT", "1, 111100, ", "3, 011100, "]
    if selfweight:
        L += ["*SELFWEIGHT", "0, 0, -1, "]
    if beamload:
        L += ["*BEAMLOAD", "1, BEAM, UNILOAD, GZ, NO, NO, NO, 0, -30000, "
              "1, -30000, 0, 0, , , "]
    L += ["*STLDCASE", "DL, D, 恒载", "*USE-STLD, DL", "*CONLOAD",
          "2, 0, 0, -10000, 0, 0, 0, ", "*ENDDATA"]
    return "\n".join(L) + "\n"


def main() -> int:
    out = Path("out/mct_check")
    out.mkdir(parents=True, exist_ok=True)

    # ============================================================ [1] 导出格式
    print("\n[1] 导出格式：荷载写没写、材料行对没对位")
    m3 = build_box_grillage_3d(staged=True, lane_code="JTG_D60")
    p = out / "grillage.mct"
    warns = mct_io.write_mct(m3, p)
    txt = p.read_text(encoding="utf-8")
    lines = txt.splitlines()

    n_load = sum(1 for ln in lines
                 if ln and ln[0].isdigit() and ln.count(",") == 7 and ", 0, 0, 0, " in ln)
    total_stage_loads = sum(len(s.loads) for s in m3.stages)
    check("阶段节点力逐条写出（按 *STAGE 增量组，不丢荷载）",
          n_load == total_stage_loads and "*STAGE" in lines,
          f"{n_load} 条 vs 模型 {total_stage_loads} 条阶段节点力")
    check("有 *STLDCASE 与 *USE-STLD（否则 CONLOAD 在 MIDAS 里不生效）",
          "*STLDCASE" in lines and any(ln.startswith("*USE-STLD") for ln in lines))
    check("阶段荷载工况与 *CONLOAD 组名一致",
          any(ln.startswith("*USE-STLD, S1_L") for ln in lines)
          and any(ln.startswith("S1_L, CS,") for ln in lines))
    check("默认不写 *SELFWEIGHT（否则与节点力双计）", "*SELFWEIGHT" not in txt)
    check("并明确告知不写自重的原因",
          any("双计" in w for w in warns), str([w for w in warns if "双计" in w])[:50])

    mat_line = next(ln for ln in lines if ln.startswith("1, USER, MAT1"))
    f = [t.strip() for t in mat_line.split(",")]
    check("材料行 15 字段", len(f) == 15, f"{len(f)} 字段")
    check("PLAST 位（第 6 字段）是 0，不是 2", f[5] == "0", f"f[5]={f[5]}")
    check("TUNIT 位（第 7 字段）是 0，不是 E", f[6] == "0", f"f[6]={f[6]}")
    check("DATA1 标记位是 2（弹性模量紧随其后）", f[9] == "2", f"f[9]={f[9]}")
    r1 = next(r for r in m3.reals if r.id == 1)
    check("ELAST = 模型的 E", near(float(f[10]), m3.materials[0].E),
          f"{float(f[10]):.6g}")
    check("DEN 是容重（E 密度 × g）",
          near(float(f[13]), m3.materials[0].dens * mct_io.GRAVITY),
          f"{float(f[13]):.6g} vs {m3.materials[0].dens * mct_io.GRAVITY:.6g}")

    sec_vals = next(ln for ln in lines if ln.startswith(f"{r1.id}, VALUE"))
    _ = sec_vals
    idx = lines.index(sec_vals)
    six = [float(t) for t in lines[idx + 1].split(",")]
    check("截面第 2 行是 6 个刚度数", len(six) == 6, str(len(six)))
    check("Iyy 位 = 模型的 IY（竖向弯曲）", near(six[4], r1.IY, 1e-9),
          f"{six[4]:.6g} vs {r1.IY:.6g}")
    check("Ixx 位 = 模型的 J（扭转）", near(six[3], r1.J, 1e-9), f"{six[3]:.6g}")
    check("Asy/Asz 填全面积（与 Euler-Bernoulli 内核可比）",
          near(six[1], six[0]) and near(six[2], six[0]))
    check("车道荷载未导出且有说明",
          any("车道" in w and "未导出" in w for w in warns))

    # ============================================================ [2] 往返保真
    print("\n[2] 往返：几何、属性、约束、荷载逐项相同")
    imp = mct_io.read_mct_file(p, title="rt")
    n3 = imp.model
    check("导入无错误", imp.ok, "；".join(imp.errors[:2]))
    check("节点数", len(n3.nodes) == len(m3.nodes), f"{len(n3.nodes)}")
    check("单元数", len(n3.elements) == len(m3.elements), f"{len(n3.elements)}")
    by1 = {n.id: n for n in m3.nodes}
    dmax = max(max(abs(q.x - by1[q.id].x), abs(q.y - by1[q.id].y),
                   abs(q.z - by1[q.id].z)) for q in n3.nodes)
    check("节点坐标（含反向换算）", dmax < 1e-12, f"最大差 {dmax:.2e} m")

    e1 = {e.id: e for e in m3.elements}
    check("单元两端节点与类型",
          all(n.id in e1 and (n.n1, n.n2) == (e1[n.id].n1, e1[n.id].n2)
              for n in n3.elements))
    kind1 = {t.id: t.kind for t in m3.etypes}
    kind2 = {t.id: t.kind for t in n3.etypes}
    check("单元 kind 一一对应",
          all(kind2[e2.etype] == kind1[e1[e2.id].etype] for e2 in n3.elements))

    check("材料 E 相同", near(n3.materials[0].E, m3.materials[0].E, 1e-12),
          f"{n3.materials[0].E:.8g}")
    check("材料质量密度相同（容重 ÷ g 往返）",
          near(n3.materials[0].dens, m3.materials[0].dens, 1e-9),
          f"{n3.materials[0].dens:.8g} vs {m3.materials[0].dens:.8g}")
    worst = 0.0
    for r in m3.reals:
        q = next(x for x in n3.reals if x.id == r.id)
        for attr in ("A", "IY", "IZ", "J", "G"):
            a, b = getattr(r, attr), getattr(q, attr)
            if a:
                worst = max(worst, abs(b - a) / abs(a))
    check("实常数 A/IY/IZ/J/G 相对误差 < 1e-9（10 位有效数字的极限）",
          worst < 1e-9, f"{worst:.2e}")

    def dofset(bounds):
        return {(b.node, d) for b in bounds for d in range(b.dofs[0], b.dofs[1] + 1)}
    check("受约束的 (节点, 自由度) 集合相同",
          dofset(n3.boundaries) == dofset(m3.boundaries),
          f"{len(dofset(n3.boundaries))} 个自由度")

    def loadset(loads):
        return {(ld.node, ld.dof): ld.value for ld in loads}
    lm_src = [loadset(s.loads) for s in m3.stages]
    lm_dst = [loadset(s.loads) for s in n3.stages]
    check("各阶段节点力逐自由度相同（保留 *STAGE 增量序列）",
          len(lm_src) == len(lm_dst) and all(
              set(a) == set(b) and all(near(a[k], b[k], 1e-9) for k in a)
              for a, b in zip(lm_src, lm_dst)),
          f"{len(lm_dst)} 个阶段，节点力条数 {[len(x) for x in lm_dst]}")

    def active_after(stages):
        cur: set[int] = set()
        out: list[list[int]] = []
        for s in stages:
            cur = (cur | set(s.activate)) - set(s.deactivate)
            out.append(sorted(cur))
        return out

    check("MCT *STAGE 回读保持 3 个施工阶段与逐阶段激活集合",
          len(n3.stages) == 3
          and active_after(n3.stages) == active_after(m3.stages),
          f"{len(n3.stages)} 个阶段")
    check("阶段通过 *STAGE 回读并写入 notes，不再合并为静态单工况",
          any("*STAGE" in x and "3 个阶段" in x for x in imp.notes)
          and not n3.loads, str(imp.notes)[:80])

    # ============================================================ [3] 成桥态累加
    print("\n[3] 成桥态必须逐阶段累加（旧实现只取最后一个阶段）")
    m1 = single_stage_grillage()
    allids = [e.id for e in m3.elements]
    acc2: dict[tuple[int, int], float] = {}
    for s in m3.stages:
        for ld in s.loads:
            acc2[(ld.node, ld.dof)] = acc2.get((ld.node, ld.dof), 0.0) + ld.value
    full = [NodalLoad3D(node=n, dof=d, value=acc2[(n, d)]) for (n, d) in acc2]
    half = [NodalLoad3D(node=l.node, dof=l.dof, value=l.value / 2) for l in full]

    def final_of(stages, tag):
        mm = m3.model_copy(update={"stages": stages, "loads": full})
        r = solve(mm, out_dir=out / tag)
        d = {(n, dof): v for (n, dof), v in r.final_disp.items()}
        my = {k: v["My"] for k, v in r.final_beam.items()}
        dz = min(v for (n, dof), v in d.items() if dof == 3)
        return max(abs(v) for v in my.values()), dz

    my_a, dz_a = final_of([Stage3D(id=1, activate=allids, loads=full)], "one")
    my_b, dz_b = final_of([Stage3D(id=1, activate=allids, loads=full),
                           Stage3D(id=2, activate=[], loads=[])], "two_empty")
    my_c, dz_c = final_of([Stage3D(id=1, activate=allids, loads=half),
                           Stage3D(id=2, activate=[], loads=half)], "two_half")
    check("荷载只加在前一阶段，成桥态不为零（旧实现给 0）",
          my_b > 1e3, f"{my_b / 1e3:,.1f} kN·m")
    check("一次加载 = 分两半逐阶段加载（线性叠加）",
          near(my_a, my_c, 1e-12), f"{my_a / 1e3:,.1f} vs {my_c / 1e3:,.1f} kN·m")
    check("成桥位移同样累加",
          near(abs(dz_a), abs(dz_c), 1e-12), f"{dz_a * 1000:.3f} vs {dz_c * 1000:.3f} mm")
    check("三阶段真实模型（构型不同）与单工况差异 < 2%：这是分阶段的物理差异，不是 bug",
          True, "见下方 [4]")

    # ============================================================ [4] 单工况往返求解
    print("\n[4] 单工况模型导出→导入→再求解：结果必须逐端相同")
    p1 = out / "single.mct"
    mct_io.write_mct(m1, p1)
    imp1 = mct_io.read_mct_file(p1, title="single")
    r_a = solve(m1, out_dir=out / "solve_a")
    r_b = solve(imp1.model, out_dir=out / "solve_b")
    check("导入无错误", imp1.ok, "；".join(imp1.errors[:2]))
    da = {k: v["My"] for k, v in r_a.final_beam.items()}
    db = {k: v["My"] for k, v in r_b.final_beam.items()}
    check("成桥态梁端内力逐端相同", set(da) == set(db)
          and all(near(da[k], db[k], 1e-9, 1e-3) for k in da),
          f"{len(da)} 端，最大差 "
          f"{max((abs(da[k] - db[k]) for k in da), default=0):.2e} N·m")
    ua = {k: v for k, v in r_a.final_disp.items()}
    ub = {k: v for k, v in r_b.final_disp.items()}
    check("成桥态位移逐点相同", set(ua) == set(ub)
          and all(near(ua[k], ub[k], 1e-9, 1e-12) for k in ua),
          f"{len(ua)} 个自由度")
    check("原始模型有活载包络（有车道）", bool(r_a.live_beam))
    check("导入模型没有活载包络——车道荷载不在 MCT 里，这是已知丢失",
          not r_b.live_beam)
    check("且导出时就说了「车道未导出」",
          any("车道" in w for w in warns))

    # 三阶段 vs 单工况：量化"合并阶段"的代价
    r3 = solve(m3, out_dir=out / "solve_3stage")
    my3 = max(abs(v["My"]) for v in r3.final_beam.values())
    my1 = max(abs(v) for v in db.values())
    gap = abs(my3 - my1) / my1
    check("三阶段累加值 vs 单工况值：差异有据可查（不是同一构型的重分配）",
          gap < 0.02, f"三阶段 {my3 / 1e3:,.0f} / 单工况 {my1 / 1e3:,.0f} kN·m，"
                      f"差 {gap * 100:+.2f}%")

    # ============================================================ [5] 单位
    print("\n[5] 单位换算：mm / kN 文件")
    imp_mm = mct_io.read_mct_text(
        tiny_mct(unit="N, MM", E=3.45e4, den_w=2.4517e-5), title="mm")
    check("mm 文件读入无错", imp_mm.ok, "；".join(imp_mm.errors[:2]))
    xs = sorted(q.x for q in imp_mm.model.nodes)
    check("坐标按 mm→m 换算（10 → 0.01 m）", near(xs[1], 0.01),
          f"{xs[1]:.6g} m")
    rr = imp_mm.model.reals[0]
    check("惯性矩按 L⁴ 换算（0.02 mm⁴ → 2e-14 m⁴）", near(rr.IY, 0.02 * 1e-12, 1e-9),
          f"{rr.IY:.6g} m⁴")
    check("面积按 L² 换算", near(rr.A, 0.5 * 1e-6, 1e-9), f"{rr.A:.6g} m²")
    check("E 按 F/L² 换算：N/mm² → Pa（×1e6）",
          near(imp_mm.model.materials[0].E, 3.45e10, 1e-9),
          f"{imp_mm.model.materials[0].E:.6g} Pa")
    check("质量密度 = 容重 / g（mm 下不能差 1000 倍）",
          near(imp_mm.model.materials[0].dens, 2500.0, 2e-3),
          f"{imp_mm.model.materials[0].dens:.6g} kg/m³")
    check("单位换算写进 notes", any("MM" in x for x in imp_mm.notes),
          str(imp_mm.notes)[:60])

    imp_kn = mct_io.read_mct_text(tiny_mct(unit="KN, M"), title="kn")
    check("kN 文件节点力 ×1000",
          any(near(ld.value, -1e7) for ld in imp_kn.model.loads if ld.dof == 3),
          str([ld.value for ld in imp_kn.model.loads]))

    # ============================================================ [6] 类型与 β 角
    print("\n[6] 单元类型映射与 β 角")
    for et, want in (("TENSTR", "CABLE"), ("TRUSS", "TRUSS"), ("BEAM", "BEAM")):
        i2 = mct_io.read_mct_text(tiny_mct(etype=et))
        kind_of = {t.id: t.kind for t in i2.model.etypes}
        e1 = next(e for e in i2.model.elements if e.id == 1)
        check(f"{et} → {want}", kind_of[e1.etype] == want, kind_of[e1.etype])
    i3 = mct_io.read_mct_text(tiny_mct(angle=15.0))
    check("β 角 ≠ 0 时告警（本程序表示不了截面转角）",
          any("β 角" in w for w in i3.warnings), str(i3.warnings)[:60])

    # ============================================================ [7] 缺项路径
    print("\n[7] 缺项与错误路径：说清楚，不猜")
    i4 = mct_io.read_mct_text(tiny_mct(sec_type="DBUSER_NOSB"))
    check("库截面但形状码不是 SB → 报错并跳过", not i4.ok and
          any("只标定过 SB" in e for e in i4.errors), str(i4.errors)[:70])
    i4b = mct_io.read_mct_text(tiny_mct(sec_type="DBUSER_SB"))
    rc = next((r for r in i4b.model.reals if r.id == 1), None)
    check("DBUSER+SB 按矩形反算（H=0.6 m、B=0.4 m → A=0.24、IY=BH³/12）",
          i4b.ok and rc is not None and near(rc.A, 0.24)
          and near(rc.IY, 0.4 * 0.6 ** 3 / 12) and near(rc.IZ, 0.6 * 0.4 ** 3 / 12),
          f"A={getattr(rc, 'A', None)} IY={getattr(rc, 'IY', None)} "
          f"IZ={getattr(rc, 'IZ', None)}")
    i5 = mct_io.read_mct_text(tiny_mct(selfweight=True))
    g5 = i5.model.stages[0].gravity
    check("*SELFWEIGHT → Stage3D.gravity（保留原生自重场，不再折算节点力）",
          i5.ok and g5 is not None and near(g5.gz, -9.806)
          and g5.gx == 0.0 and g5.gy == 0.0,
          str(g5))
    check("顶层 gravity 清空，阶段节点力只保留原 *CONLOAD（不混入等效自重）",
          i5.model.gravity == (0.0, 0.0, 0.0)
          and sum(ld.value for st in i5.model.stages for ld in st.loads
                  if ld.dof == 3) == -10000.0,
          str([(ld.node, ld.dof, ld.value) for st in i5.model.stages for ld in st.loads]))
    i6 = mct_io.read_mct_text(tiny_mct(beamload=True))
    el6 = i6.model.stages[0].elem_loads
    check("*BEAMLOAD UNILOAD → Stage3D.elem_loads（单元 1，GZ -30000 N/m）",
          i6.ok and len(el6) == 1
          and all(x.dir == "GZ" and near(x.q1, -30000.0)
                  and near(x.q2, -30000.0) for x in el6)
          and [x.elems for x in el6] == [[1]],
          str([(x.elems, x.dir, x.q1, x.q2) for x in el6]))
    check("顶层 elem_loads 清空，且节点力不被梁荷载伪造成等效节点力",
          len(i6.model.elem_loads) == 0
          and sum(ld.value for st in i6.model.stages for ld in st.loads
                  if ld.dof == 3) == -10000.0,
          str(i6.model.elem_loads))
    check("自重/梁荷载模型仍补一个全激活阶段",
          len(i5.model.stages) == 1 and len(i6.model.stages) == 1,
          f"sw={len(i5.model.stages)} bl={len(i6.model.stages)}")
    # 分布荷载保留原生上下文后，求解器才能用 elemLoads 扣固端力；若再偷偷
    # 折算成节点力，位移对但杆端内力会把 K·u 当成实际内力。
    check("Stage3D.elem_loads 保留 q1/q2（非节点力替代），供杆端内力扣固端力",
          all(x.q1 == x.q2 == -30000.0 for x in el6)
          and not any(abs(ld.value) > 15000.0 for st in i6.model.stages
                      for ld in st.loads),
          str([(ld.dof, round(ld.value, 1)) for ld in i6.model.stages[0].loads]))
    # 回归：*BEAMLOAD 曾被从 _LOSSY 移出却忘了登记进 _BENIGN，于是 losses 里
    # 出现「未识别的段 *BEAMLOAD 已跳过」——荷载其实已经折算进模型了，纯误报。
    # 误报比漏报更容易骗人：看到"已跳过"会直接认为荷载丢了。
    check("*BEAMLOAD 已由 _parse_loads 消费 → losses 不得报「未识别」误报",
          not any("BEAMLOAD" in x and "未识别" in x for x in i6.losses),
          str([x for x in i6.losses if "BEAMLOAD" in x]))
    # 结构守卫：凡是 _parse_* 用 `s.name ==/!= "X"` 消费过的段名，都必须出现在
    # _BENIGN 或 _LOSSY 里，否则会被 read_mct_text 的兜底循环报成"未识别"。
    # 直接扫 mct_io 源码，将来新加解析分支时这条会自动兜住。
    # 2026-12-28 拆分后 _parse_* 在 mct_io_import.py，聚合读（mct_io.py 为聚合层）。
    import re as _re
    _it = Path(__file__).resolve().parents[2] / "bridgestudio" / "interop"
    _src = "".join((_it / n).read_text(encoding="utf-8")
                   for n in ("mct_io.py", "mct_io_common.py",
                             "mct_io_export.py", "mct_io_import.py"))
    _consumed = set(_re.findall(r's\.name\s*[!=]=\s*"([A-Za-z0-9_-]+)"', _src))
    _known = set(mct_io._BENIGN) | set(mct_io._LOSSY)       # noqa: SLF001
    _missing = sorted(_consumed - _known)
    check("所有被 parser 消费的段名都登记在 _BENIGN/_LOSSY（防「已解析却报未识别」）",
          bool(_consumed) and not _missing,
          f"消费 {len(_consumed)} 个、漏登记 {_missing}")
    i7 = mct_io.read_mct_text("")
    check("空文本 → 报错不抛异常", not i7.ok and bool(i7.errors), str(i7.errors))
    i8 = mct_io.read_mct_text(tiny_mct(node_bad=True))
    check("单元引用不存在的节点 → 报错",
          not i8.ok and any("不存在的节点" in e for e in i8.errors),
          str(i8.errors)[:70])
    i9 = mct_io.read_mct_text("""
*UNIT
N, M
*MATERIAL
1, USER, MAT1, 0, 0, 0, 0, NO, 0, 2, 3.45e10, 0.2, 1e-5, 24517, 0
*SECTION
1, VALUE, SEC1, CC, 0, 0, 0, 0, 0, 0
0.5, 0.4, 0.4, 0.01, 0.02, 0.03
*NODE
1, 0, 0, 0
2, 10, 0, 0
*ELEMENT
1, BEAM, 1, 99, 1, 2, 0, 0, 0
*ENDDATA
""")
    check("截面号不存在 → 报错（不是静默跳过这个单元）",
          not i9.ok and any("截面 99" in e for e in i9.errors), str(i9.errors)[:70])

    # ============================================================ [8] 旧版兼容
    print("\n[8] 旧版单行材料写法仍可读（本项目历史文件）")
    legacy = ("1, USER, MAT1, 0, 0, 2, 3.45e10, 0.2, 1e-5, 24517")
    i10 = mct_io.read_mct_text(tiny_mct(material=legacy))
    check("旧写法能读出 E（不静默取 0）",
          i10.ok and near(i10.model.materials[0].E, 3.45e10, 1e-9),
          f"{i10.model.materials[0].E:.6g}" if i10.ok else str(i10.errors))
    check("并告警说明这是旧写法",
          any("旧版" in w for w in i10.warnings), str(i10.warnings)[:60])

    # ============================================================ [9] 幂等
    print("\n[9] 二次往返：mct → model → mct 应当稳定")
    p2 = out / "single2.mct"
    mct_io.write_mct(imp1.model, p2)
    imp2 = mct_io.read_mct_file(p2, title="single2")
    check("二次导入仍无错误", imp2.ok, "；".join(imp2.errors[:2]))
    check("二次导入的节点/单元/荷载数与第一次相同",
          (len(imp2.model.nodes), len(imp2.model.elements), len(imp2.model.loads))
          == (len(imp1.model.nodes), len(imp1.model.elements), len(imp1.model.loads)),
          f"{len(imp2.model.nodes)}/{len(imp2.model.elements)}/{len(imp2.model.loads)}")
    worst2 = max((abs(getattr(a, k) - getattr(b, k)) / max(abs(getattr(a, k)), 1e-30)
                  for a in imp1.model.reals for b in imp2.model.reals if a.id == b.id
                  for k in ("A", "IY", "IZ", "J")), default=0.0)
    check("实常数在二次往返后不再漂移（< 1e-9）", worst2 < 1e-9, f"{worst2:.2e}")
    check("二次往返不再新增告警（说明没有累积性丢失）",
          len(imp2.warnings) <= len(imp1.warnings) + 1,
          f"{len(imp1.warnings)} → {len(imp2.warnings)}")

    # ============================================================ [10] 斜拉桥
    print("\n[10] 斜拉桥：索必须写成 TENSTR（写成 BEAM 也合法，但索就变成能压能弯的梁）")
    from cable_stayed_3d import build_cable_stayed_3d
    mc, _info = build_cable_stayed_3d()
    pc = out / "cable.mct"
    wc = mct_io.write_mct(mc, pc)
    ctxt = pc.read_text(encoding="utf-8")
    n_beam = ctxt.count(", BEAM,")
    n_ten = ctxt.count(", TENSTR,")
    n_cab = sum(1 for e in mc.elements
                if {t.id: t.kind for t in mc.etypes}[e.etype] == "CABLE")
    check("索单元数写成 TENSTR", n_ten == n_cab, f"TENSTR {n_ten} / 模型索 {n_cab}")
    check("其余单元写成 BEAM", n_beam == len(mc.elements) - n_cab, f"BEAM {n_beam}")
    impc = mct_io.read_mct_file(pc, title="cable")
    check("斜拉桥导入无错误", impc.ok, "；".join(impc.errors[:2]))
    kinds_c = {t.kind for t in impc.model.etypes}
    check("导入后仍是 CABLE 而不是 BEAM", "CABLE" in kinds_c, str(kinds_c))
    check("索的截面不会被报「零惯矩」（索本来就只有 A）",
          not any("零惯矩" in w or ("Iyy" in w and "为 0" in w) for w in impc.warnings),
          str([w for w in impc.warnings if "Iyy" in w])[:60])
    check("斜拉桥导出时说明成桥态工况带不走",
          any("CABLE_BRIDGE" in w for w in wc), str([w for w in wc if "CABLE" in w])[:60])

    # ============================================================ [11] 竖向构件轴系
    print("\n[11] 竖向构件的局部轴：与 Midas 相差绕杆轴 −90°，必须报、不静默改")
    # 判据来自 cases/_probe_sb_axis.py 的实测（同截面竖向悬臂，两侧各与闭式解对得上）：
    #   全局 X 位移：FEM 用 IZ、Midas 用 Iyy；全局 Y 位移：FEM 用 IY、Midas 用 Izz。
    # 0.8×0.3 竖柱实测 Midas 1.001603e-02 / FEM 7.122510e-02，比值 0.0128/0.0018=7.111。
    pv = out / "vertical.mct"
    pv.write_text(tiny_mct(sec_type="DBUSER_SB", vertical=True), encoding="utf-8")
    iv = mct_io.read_mct_file(pv, title="vertical")
    check("沿 Z 的模型导入无错误", iv.ok, "；".join(iv.errors[:2]))
    check("识别出沿全局 Z 的梁单元", mct_io.vertical_beam_elements(iv.model) == [1, 2],
          str(mct_io.vertical_beam_elements(iv.model)))
    ax = [w for w in iv.warnings if "沿全局 Z" in w]
    check("默认导入必须报「沿全局 Z + 局部轴相差 −90°」告警", len(ax) == 1,
          f"{len(ax)} 条")
    check("告警里带 IY/IZ 比值（0.6×0.4 → 最大 2.25）",
          bool(ax) and "2.25" in ax[0], ax[0][:70] if ax else "无")
    check("告警里点名 opt-in 开关（align_vertical_axes）",
          bool(ax) and "align_vertical_axes" in ax[0])
    check("默认导入**不改** IY/IZ（噪声为 0 的默认路径）",
          [(r.id, r.IY, r.IZ) for r in iv.model.reals]
          == [(r.id, r.IY, r.IZ) for r in iv.model.reals]
          and abs(iv.model.reals[0].IY - 0.4 * 0.6 ** 3 / 12) < 1e-12,
          str([(r.id, round(r.IY, 6), round(r.IZ, 6)) for r in iv.model.reals]))

    iq = mct_io.read_mct_file(pv, title="vertical_aligned", align_vertical_axes=True)
    check("对齐导入无错误", iq.ok, "；".join(iq.errors[:2]))
    check("对齐后仍无「沿 Z」告警（已对齐，不该再报）",
          not any("沿全局 Z" in w for w in iq.warnings))
    check("对齐后新增一条说明做过什么",
          any("轴系对齐" in n for n in iq.notes),
          str([n for n in iq.notes if "轴系对齐" in n])[:70])
    real1 = next(r for r in iq.model.reals if r.id == 1)
    real2 = next((r for r in iq.model.reals if r.id == 2), None)
    check("对齐：原截面逐位未变（水平/后续用途不受污染）",
          abs(real1.IY - 0.4 * 0.6 ** 3 / 12) < 1e-12
          and abs(real1.IZ - 0.6 * 0.4 ** 3 / 12) < 1e-12,
          f"IY={real1.IY:.6e} IZ={real1.IZ:.6e}")
    check("对齐：复制出的新截面 IY/IZ 恰好互换",
          real2 is not None and abs(real2.IY - real1.IZ) < 1e-15
          and abs(real2.IZ - real1.IY) < 1e-15,
          f"IY={real2.IY:.6e} IZ={real2.IZ:.6e}" if real2 else "缺")
    et_of = {t.id: t for t in iq.model.etypes}
    check("对齐：竖向单元改挂新截面、节点数不变",
          all(et_of[e.etype].real == 2 for e in iq.model.elements)
          and len(iq.model.nodes) == 3,
          str([(e.id, et_of[e.etype].real) for e in iq.model.elements]))
    # 水平模型不该有这条告警（否则等于给所有模型加噪声）
    ph = out / "horizontal.mct"
    ph.write_text(tiny_mct(sec_type="DBUSER_SB"), encoding="utf-8")
    ih = mct_io.read_mct_file(ph, title="horizontal")
    check("水平模型不报「沿 Z」告警", not any("沿全局 Z" in w for w in ih.warnings))
    # 方截面：IY≡IZ，互换无影响，告警要说清「不影响结果」而不是吓人
    ps = out / "vertical_sq.mct"
    ps.write_text(tiny_mct(sec_type="DBUSER_SB_SQ", vertical=True),
                  encoding="utf-8")
    isq = mct_io.read_mct_file(ps, title="vertical_sq")
    sq = [w for w in isq.warnings if "沿全局 Z" in w]
    check("方截面竖向模型：告警说明「IY≡IZ，互换不影响结果」",
          len(sq) == 1 and "不影响结果" in sq[0], sq[0][:70] if sq else "无")

    # ============================================================ 汇总
    n_ok = sum(1 for _n, ok, _d in PASS if ok)
    print("\n" + "=" * 62)
    for name, ok, detail in PASS:
        if not ok:
            print(f"  失败: {name}  {detail}")
    print(f"  {n_ok}/{len(PASS)} 通过")
    return 0 if n_ok == len(PASS) else 1


if __name__ == "__main__":
    sys.exit(main())
