#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""MIDAS 对拍报告与密钥卫生守卫（纯离线、只读）。

检查：
1. cases/midas_validation_report.md 存在且声明 2D 10/10、3121 项与 3D 10/10、3198 项；
2. 2D 10 个 + 3D 10 个算例逐行均 PASS；
3. 全量盘点 A/B/C/D 四类计数分别为 21/1/14/10；
4. 3D 口径章节覆盖局部轴、固端力、自重、Timoshenko 等关键坑位；
5. IND01 独立 APDL、10 个 2D + 11 个 3D 三方一致性与 C 类 5 项可比子集已写回报告；
6. 当前源码不含 JWT 形式明文密钥，且 .gitignore 已忽略 midas_api_config.json；
7. 若本地存在 out/midas_triangulate_result.txt，锁定 21 条 JSON 明细与汇总文本一致。

本守卫不调用 Midas API，不要求云端密钥，适合 CI 运行。
"""
from __future__ import annotations

import json
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
REPORT = HERE / "midas_validation_report.md"
SCRIPTS = [
    ROOT / "bridgestudio" / "interop" / "midas_api_client.py",
    ROOT / "bridgestudio" / "interop" / "midas_batch_compare.py",
    ROOT / "bridgestudio" / "interop" / "midas_batch_compare_3d.py",
    ROOT / "midas_compare_cb01.py",
    ROOT / "midas_compare_ind01.py",
    ROOT / "bridgestudio" / "interop" / "midas_triangulate.py",
    ROOT / "midas_compare_curvature.py",
    ROOT / "midas_compare_temperature.py",
    ROOT / "midas_compare_release.py",
    ROOT / "bridgestudio" / "interop" / "midas_links.py",
    ROOT / "midas_compare_beam7.py",
    ROOT / "midas_compare_gtmp.py",
    ROOT / "midas_compare_sdsp.py",
    ROOT / "midas_compare_sdsp_3d.py",
    ROOT / "settlement_combo.py",
    ROOT / "midas_compare_sdsp_combo.py",
    ROOT / "midas_compare_links_3d.py",
    ROOT / "midas_compare_temp_3d.py",
    ROOT / "bridgestudio" / "interop" / "midas_tenscomp.py",
    ROOT / "midas_compare_tenscomp.py",
    ROOT / "bridgestudio" / "interop" / "midas_dynamic_transfer.py",
    ROOT / "midas_compare_dynamic.py",
    ROOT / "bridgestudio" / "interop" / "midas_moving_load_transfer.py",
    ROOT / "influence_surface_2d.py",
    ROOT / "midas_compare_moving_load.py",
    ROOT / "plate_influence_surface.py",
    ROOT / "midas_compare_plate_surface.py",
    ROOT / "midas_compare_plate_moment.py",
    ROOT / "midas_compare_plate_principal.py",
    ROOT / "moment_combo.py",
    ROOT / "midas_compare_moment_combo.py",
    ROOT / "midas_compare_g08_nonlinear.py",
    ROOT / "principal_stress_envelope.py",
    ROOT / "midas_compare_principal_stress.py",
    ROOT / "midas_compare_principal_stress_native.py",
]
CASES = ["CB01", "CB02", "CB03", "CB04", "CB05", "NL01", "NL03",
         "NL04", "NL05", "NL06"]
CASES_3D = ["CB3D01", "CB3D02", "CB3D03", "CB3D04", "CB3D06", "CB3D07",
            "CB3D08", "CB3D09", "CB3D18", "CB3D32"]
JWT = re.compile(r"\beyJ[A-Za-z0-9_-]{20,}\.[A-Za-z0-9_-]{20,}")


def main() -> int:
    if not REPORT.exists():
        print("FAIL 缺少 MIDAS 对拍报告:", REPORT)
        return 1
    text = REPORT.read_text(encoding="utf-8")

    checks = [
        ("10/10 PASS", "**10/10 PASS**" in text),
        ("3121 项", "**3121 项逐值检查，0 失败**" in text),
        ("未扩大结论", "不应写成“所有桥梁算例均已完成 Midas 对拍”" in text),
    ]
    for c in CASES + CASES_3D:
        checks.append((f"{c} 行 PASS",
                       bool(re.search(rf"^\|\s*{c}\s*\|.*\|\s*PASS\s*\|$",
                                      text, re.M))))

    checks.extend((
        ("3D 3198 项", "**3198 项逐值检查，0 失败**" in text),
        ("3D 结果章节", "### 3.3 3D 线弹性静力算例（10）" in text),
        ("3D 口径章节", "## 9. 3D 对拍口径与踩坑（B 类）" in text),
        ("3D 局部轴映射", "Shear-z→−Vy" in text and "Moment-y→Mz" in text),
        ("3D 固端力修正", "K·u − f_eq" in text),
        ("3D 自重口径", "DENS·A + ADDMASS" in text),
        ("3D Timoshenko", "ASY=KY·A" in text),
        ("3D 桁架轴力路径", "TRUSSFORCE.Force-I" in text),
    ))

    for tag, want in (("A", 21), ("B", 1), ("C", 14), ("D", 10)):
        m = re.search(rf"^### {tag}\.[^\n]*（(\d+)）", text, re.M)
        checks.append((f"{tag} 类计数 {want}", bool(m and int(m.group(1)) == want)))

    checks.extend((
        ("专项章节", "## 7. 预应力 / 徐变 / 车道荷载专项复核" in text),
        ("预应力 640/640", "**640/640 PASS**" in text),
        ("徐变 54/54", "**54/54 PASS**" in text),
        ("徐变 θ2 锚点", "0.2926502" in text and "1153501.1 Pa" in text),
        ("车道 50/50 + 3366", "**50/50 PASS + 3366 项真跑值**" in text),
        ("Pk 两口径", "`Pk=340 kN`" in text and "`Pk=300 kN`" in text),
        ("前处理整改章节", "## 8. 前处理 MCT 直接可读性整改（CB05）" in text),
        ("MCT SPRING 字段口径",
         "NODE_LIST, LINEAR, SDx, SDy, SDz, SRx, SRy, SRz, GROUP, FROMTYPE, "
         "EFFAREA, Kx, Ky, Kz" in text),
        ("CB05 SPRING 行",
         "11, LINEAR, 0, 2000000, 0, 0, 0, 0, Default, 0, 0, 0, 0, 0" in text),
        ("弹簧项 2 项 PASS", "弹簧项 2 项 PASS" in text),
    ))

    checks.extend((
        ("IND01 章节", "## 10. 三方一致性与独立 APDL 交叉验证" in text),
        ("IND01 306 项", "**306** | **0** | **PASS**" in text
         and "306 项逐值检查，0 失败" in text),
        ("IND01 最差误差", "1.0000147e-06" in text),
        ("均匀温度专项", "### 3.4 2D 均匀温度荷载专项（P0-1）" in text
         and "**5 项逐值检查、0 失败**" in text),
        ("温度 API 口径", "`/db/ETMP`" in text and "`TEMP(ST)`" in text),
        ("温度解析锚点", "720000 N" in text and "`M=EIαΔT/H`" in text),
        ("梁端释放专项", "### 3.5 2D 梁端释放专项（P0-2）" in text
         and "**5 项逐值检查、0 失败**" in text),
        ("连接 API 边界", "`/db/FRLS`" in text and "`/db/ELNK`" in text
         and "`/db/RIGD`" in text and "`/db/OFFS`" in text),
        ("BEAM7 章节", "### 3.6 BEAM7 七自由度梁结果闭环与 Midas 6DOF 子集（P0-3）"
         in text and "| 126 | PASS |" in text),
        ("BEAM7 边界", "φ/B 是 FEM-only 结果" in text
         and "翘曲正应力/剪应力" in text and "T_sv/T_w" in text),
        ("BEAM7 闭式锚点", "1.831543878e-05" in text
         and "4.278e-08" in text),
        ("三方章节", "### 10.1 FEM ↔ ANSYS ↔ Midas 三方同解" in text),
        ("三方 21/21", "**21/21 PASS**" in text
         and "**6465 项逐值检查，0 失败**" in text),
        ("三方 CB3D01 186 项",
         "| CB3D01 | 186 项，`3.762e-08` | 186 项，`3.752e-08` |"
         in text),
        ("三方 ANSYS/Midas 交叉", "186 项，`4.567e-10`" in text),
        ("三方 b4 口径边界", "属另一工况，故该例只用 b4" in text
         and "没有反力段" in text
         and "9 例 worst ≤`4.7e-08`" in text),
        ("三方覆盖 10 个 2D", "### 10.1 FEM ↔ ANSYS ↔ Midas 三方同解（10 个 2D + 11 个 3D）"
         in text and "10 个 2D 算例才有" in text),
        ("CB3D32 三方边界", "CB3D32 未纳入三方" in text
         and "8.6e-03" in text),
        ("独立 APDL 参考口径", "nodalized_force_ref(\"CB01\")" in text),
        ("CB3D14 尝试边界", "### 10.3 CB3D14 Midas 可表达性尝试" in text
         and "不把 CB3D14 计入 Midas 已对拍算例" in text
         and "`/doc/anal` **300 s 超时**" in text),
        ("CB3D14 GUI 复核", "2026-12-03 GUI 复核" in text
         and "分析 → 运行分析" in text
         and "CIVILNX / 遇到不适当的参数。" in text
         and "GUI 与\nAPI 两条通道都不能求解该几何非线性单索链" in text
         and "仍不计入 Midas\n已对拍算例" in text),
        ("C 类章节", "## 11. C 类可比子集验证" in text),
        ("C 类 737 项", "**737** | **0** | — | **5/5 PASS**" in text),
        ("C 类曲率映射", "MZ(i)=−EIz·κ0z" in text
         and "MZ(j)=+EIz·κ0z" in text),
        ("C 类小转角边界", "共转几何缩短" in text and "明确不列入" in text),
        ("C 类车道边界", "不等于 Midas 移动荷载包络验证" in text),
        ("C 类 8 项剩余", "### 11.3 仍无 Midas 可比子集的 8 项" in text),
        ("剩余 18 项证据总表", "### 11.4 其余 18 项的现有验证证据（非 Midas）"
         in text and "并非完全未验证" in text),
        ("动力后处理章节", "## 13. P1-1 动力后处理闭环" in text
         and "不属 Midas 对拍" in text),
        ("动力解析锚点", "`V=m·Sa`" in text and "`u=Sa/ω²`" in text
         and "1.2e-06" in text),
        ("动力 Midas 边界", "谱函数 `/db/SPFC`" in text
         and "动力结果没有 Midas 对拍" in text),
        ("车辆列阵章节", "## 14. P1-2 车辆列阵与 Tracer" in text
         and "不属 Midas 对拍" in text),
        ("车辆列阵锚点", "P·ηmax" in text and "37950 N" in text
         and "26/26" in text),
        ("车辆列阵 Midas 边界", "移动荷载\n端点未验证" in text
         and "本节不并入前面任何 Midas PASS 计数" in text),
        ("SFD/BMD 与动态计算书章节", "### 3.7 SFD/BMD 统一明细表与动态计算书重生成（P1-3）"
         in text and "15/15" in text
         and "不并入任何 Midas PASS 计数" in text),
        ("工法向导章节", "## 15. P1-4 施工工法向导" in text
         and "29/29" in text and "ILM/FCM/MSS/FSM" in text
         and "不并入任何 Midas PASS 计数" in text),
        ("钢束几何章节", "## 16. P1-5 钢束几何对象与 PSC 辅助表" in text
         and "40/40" in text and "不属 Midas 对拍" in text),
        ("钢束映射边界", "折线、两端不同偏心、缺单元链都写明原因拒绝" in text
         and "候选表不自动写 `.dat`" in text),
        ("PSC 信息性边界", "`Ap/fpk/Ep` 不写进内核输入" in text
         and "伸长量规范验算" in text
         and "不并入任何 Midas PASS 计数" in text),
        ("性能基准章节", "## 17. P1-6 FEM 内部求解性能基准" in text
         and "18/18" in text and "不属 Midas 对拍" in text),
        ("性能基准三档规模", "414 DOF" in text and "1350" in text
         and "3738" in text and "0.111 / 0.277 / 0.705 s" in text),
        ("性能基准不比 Midas", "不调用\nMidas" in text
         and "不与 Midas 比性能" in text
         and "不并入\n任何 Midas PASS 计数" in text),
        ("UI 工作台章节", "## 18. P1-UI Streamlit 工作台" in text
         and "50/50" in text and "不属 Midas 对拍" in text),
        ("UI 工作台边界", "不是 Midas GUI 等价物" in text
         and "不并入\n任何 Midas PASS 计数" in text),
        ("官方 GUI 算例章节", "## 19. FEM 复现 Midas 官方 GUI 算例" in text
         and "10_Cable_Stayed_Forward" in text),
        ("官方 GUI 运行事实", "TOTAL SOLUTION TIME... 6.02 [SEC]" in text
         and "6.02 [SEC]" in text
         and "无** `遇到不适当的参数。` 弹窗" in text),
        ("官方 GUI 与 CB3D14 判别", "API 两通道均失败" in text
         and "而非“AI 不能驱动 GUI”" in text),
        ("官方算例位移对拍 7 工况", "7 个工况 × 35 节点 × 6 位移分量，全部 PASS" in text
         and "`4.08e-05 m`" in text),
        ("官方算例内力边界", "梁端内力不作逐值 PASS 计数" in text
         and "局部轴符号约定差" in text),
        ("官方算例不扩结论", "不构成 CB3D14 通过 Midas 的证据" in text
         and "不并入 §1 的 2D/3D PASS 计数" in text),
        ("悬索对拍边界章节", "## 20. 悬索桥 FEM↔Midas GUI 对拍尝试与边界" in text
         and "未达逐值 PASS" in text),
        ("悬索 GUI 建模可达", "out/midas_susp11_linear.mcb" in text
         and "**7.5 s 完成、无参数错误弹窗**" in text),
        ("悬索线性对拍两证据", "相对残差过大 885" in text
         and "1e11~1e12" in text
         and "assembleGeometricStiffness3D" in text),
        ("悬索不虚报 PASS", "不把 CB3D11 等计为 Midas 已对拍算例" in text
         and "不宣称“悬索桥已通过 Midas 对拍”" in text),
        ("悬索 FEM-ANSYS 证据", "位移 243 项相对 `6.145e-04`" in text
         and "索力 37 项相对 `7.129e-06`" in text),
    ))
    for name, count in (("CB01", 63), ("CB02", 93), ("CB03", 63), ("CB04", 63),
                        ("CB05", 63), ("NL01", 63), ("NL03", 63), ("NL04", 33),
                        ("NL05", 75), ("NL06", 63), ("CB3D01", 186),
                        ("CB3D02", 186), ("CB3D03", 78), ("CB3D04", 144),
                        ("CB3D06", 186), ("CB3D07", 186), ("CB3D08", 186),
                        ("CB3D09", 120), ("CB3D18", 102), ("CB3D24", 12),
                        ("CB3D30", 78)):
        checks.append((f"三方行 {name}",
                       bool(re.search(rf"^\|\s*{name}\s*\|\s*{count} 项，", text, re.M))))
    for c in ("CB3D24", "CB3D26", "CB3D30", "NL02", "NL07"):
        checks.append((f"C 类 {c} 行 PASS",
                       bool(re.search(rf"^\|\s*{c}\s*\|.*\|\s*PASS\s*\|$",
                                      text, re.M))))

    # out/ 为忽略目录；本地有三方结果文件时，额外锁定 JSON 明细与汇总文本一致，
    # 避免“合计 21/21 PASS”但某行仍残留旧 FAIL 的假绿。
    result_path = ROOT / "out" / "midas_triangulate_result.txt"
    if result_path.exists():
        lines = result_path.read_text(encoding="utf-8").splitlines()
        detail: dict[str, bool] = {}
        summary: dict[str, bool] = {}
        for ln in lines:
            if ln.startswith("{"):
                row = json.loads(ln)
                detail[str(row["case"])] = bool(row.get("ok"))
            else:
                m = re.match(r"^\s+(\S+)\s+(PASS|FAIL)\b", ln)
                if m:
                    summary[m.group(1)] = m.group(2) == "PASS"
        checks.append(("三方结果明细 21 PASS",
                       len(detail) == 21 and all(detail.values())))
        checks.append(("三方结果汇总一致", bool(detail) and summary == detail))
        checks.append(("三方结果合计 21/21", "合计: 21/21 PASS" in "\n".join(lines)))

    beam7_result = ROOT / "out" / "midas_beam7_result.json"
    if beam7_result.exists():
        b7 = json.loads(beam7_result.read_text(encoding="utf-8"))
        checks.append(("BEAM7 结果全绿",
                       b7.get("case") == "BEAM7_MIDAS_6DOF_SUBSET"
                       and bool(b7.get("ok")) and b7.get("bad") == 0))
        checks.append(("BEAM7 结果 126 项",
                       b7.get("checks") == 126
                       and b7.get("n_disp_checks") == 66
                       and b7.get("n_force_checks") == 60))
        checks.append(("BEAM7 不扩大结论",
                       b7.get("warping_comparable") is False
                       and b7.get("bimoment_comparable") is False))

    # BEAM7 **主解**（阶段线性内核）对拍：与上面那份"φ/B 明细路径"是两条
    # 代码路径，不能互相代替——建造器漏写 ACTIVATE 时主解全零而 φ/B 照样对。
    b7main = ROOT / "out" / "midas_beam7_main.json"
    if b7main.exists():
        m7 = json.loads(b7main.read_text(encoding="utf-8"))
        checks.append(("BEAM7 主解对拍全绿",
                       m7.get("case") == "BEAM7_MIDAS_MAIN_SOLVE"
                       and bool(m7.get("ok")) and m7.get("bad") == 0))
        checks.append(("BEAM7 主解 306 项（51 节点×6 分量）",
                       m7.get("checks") == 306 and m7.get("n_disp_checks") == 306))
        checks.append(("BEAM7 主解端部挠度/转角对闭式",
                       abs(m7.get("fem_tip_dz", 0.0)
                           / m7.get("exact_tip_dz", 1.0) - 1.0) < 1e-5
                       and abs(m7.get("fem_tip_ry", 0.0)
                               / m7.get("exact_tip_ry", 1.0) - 1.0) < 1e-5))

    # 单位荷载响应 η（影响线/影响面的基元）逐个位置对拍 Midas 静力工况。
    eta = ROOT / "out" / "midas_eta_result.json"
    if eta.exists():
        e = json.loads(eta.read_text(encoding="utf-8"))
        checks.append(("η 单位荷载对拍全绿",
                       e.get("case") == "ETA_UNIT_LOAD_VS_MIDAS_STATIC"
                       and bool(e.get("ok")) and e.get("bad") == 0))
        checks.append(("η 对拍 300 项（50 位置×6 分量）",
                       e.get("checks") == 300 and e.get("n_positions") == 50
                       and e.get("worst_rel", 1.0) < 1e-5))

    # 索力优化：Midas 当**独立的目标函数求值器**。两侧的优化问题不同
    # （FEM = min max|M|，Midas ULFC = 约束满足 + 系数平方和，且 ULFC/调索
    # 的求解端点与结果表在本机 API 全不可用），所以比的是"同一组索力下
    # 主梁 max|My| 谁更小"，而不是"两侧优化解相同"。
    copt = ROOT / "out" / "midas_cable_opt_result.json"
    if copt.exists():
        o = json.loads(copt.read_text(encoding="utf-8"))
        cands = [c for c in (o.get("candidates") or []) if "peak_my" in c]
        best = min(cands, key=lambda c: c["peak_my"]) if cands else {}
        checks.append(("索力优化：Midas 侧最优就是 T*（不是基线/均匀/扰动）",
                       str(best.get("label", "")).startswith("T*（")))
        checks.append(("索力优化：候选齐全（T0/T*/±扰动/均匀）",
                       len(cands) == 5
                       and {c["label"][:2] for c in cands} >= {"T0", "T*", "均匀"}))
        checks.append(("索力优化：PTNS 校准到目标索力（resid<1e-6）",
                       all(c.get("resid", 1.0) < 1e-6 for c in cands)))
        base = next((c for c in cands if c["label"].startswith("T0")), None)
        opt = next((c for c in cands if c["label"].startswith("T*（")), None)
        checks.append(("索力优化：Midas 侧降幅 >40%（优化真有效）",
                       bool(base and opt)
                       and opt["peak_my"] / base["peak_my"] < 0.6))
        uni = next((c for c in cands if c["label"].startswith("均匀")), None)
        checks.append(("索力优化：均匀索力明显更差（不是「平均一下就好」）",
                       bool(uni and opt) and uni["peak_my"] > 2.0 * opt["peak_my"]))
        checks.append(("索力优化：FEM 侧最大弯矩真下降",
                       o.get("fem_opt_peak", 1.0) < 0.7 * o.get("fem_base_peak", 0.0)))

    # out/ 忽略目录：本地有官方 GUI 算例复现结果时，锁定 7 工况逐行 PASS 与
    # 报告声明的 4.08e-05 m 最差误差一致，避免"写了全绿但明细残留旧值"。
    wagle_result = (ROOT / "out" / "midas_reference" / "wagle_fem"
                    / "comparison_summary.txt")
    if wagle_result.exists():
        wl = wagle_result.read_text(encoding="utf-8").splitlines()
        wrows = [ln for ln in wl if ln and not ln.startswith("#")
                 and not ln.startswith("case,")]
        wcases = {r.split(",")[0] for r in wrows}
        want_cases = {"Self Weight", "Additional Load", "Tension 1", "Tension 2",
                      "Tension 3", "Tension 4", "Jack Up"}
        wmax = max(float(r.split(",")[2]) for r in wrows) if wrows else float("inf")
        checks.append(("官方 GUI 算例 7 工况齐全", wcases == want_cases
                       and len(wrows) == 7))
        checks.append(("官方 GUI 算例最差误差", abs(wmax - 4.078103e-05) < 1e-10
                       and "4.08e-05 m" in text))

    susp_evidence = (ROOT / "out" / "susp_gui_fem" / "evidence.txt")
    if susp_evidence.exists():
        se = susp_evidence.read_text(encoding="utf-8")
        checks.append(("悬索边界证据三条", "证据 1：FEM 线性内核" in se
                       and "证据 2：Midas 线性 TRUSS" in se
                       and "证据 3：FEM 几何刚度 Kg" in se))
        checks.append(("悬索证据不虚报", "全部 PASS" in se
                       and "非 Midas" in se))

    # §21 Wizard 建模通道：报告必须保留"通道可用但不计 PASS"的口径
    checks.append(("Wizard 通道可用但不虚报", "Suspension Bridge Wizard 建模通道验证" in text
                   and "82 节点 / 81 单元" in text
                   and "不构成 FEM↔Midas 悬索位移 PASS" in text
                   and "不并入 §1 的 2D/3D PASS 计数" in text))
    checks.append(("Wizard 病态归因精确", "手建裸 TRUSS" in text
                   and "assembleGeometricStiffness3D" in text
                   and "完全不读 L0" in text))
    wizard_evidence = (ROOT / "out" / "susp_gui_fem" / "wizard_evidence.txt")
    if wizard_evidence.exists():
        we = wizard_evidence.read_text(encoding="utf-8")
        checks.append(("Wizard 证据五条", "证据 1：Wizard GUI 建模成功" in we
                       and "证据 2：Midas 悬索线性分析成功" in we
                       and "证据 3：悬索桥分析控制" in we
                       and "证据 4：FEM 对拍口径" in we
                       and "证据 5：Wizard 成桥态自洽性" in we))

    # §22 数据传递换算层守卫（2026-12-03）
    transfer = ROOT / "bridgestudio" / "interop" / "fem_midas_transfer.py"
    verify_transfer = HERE / "verify_fem_midas_transfer.py"
    checks.extend((
        ("§22 数据传递章节", "## 22. FEM↔Midas 专用数据传递换算层" in text),
        ("§22 NON_LEN 双口径", "LU_RATIO" in text and "ABS_LENGTH" in text
         and "19.502951" in text),
        ("§22 换算层存在", transfer.is_file() and verify_transfer.is_file()),
        ("§22 往返误差", "1.422e-16" in text and "0.000e+00" in text),
    ))

    adapter = ROOT / "bridgestudio" / "interop" / "midas_cable_solver_adapter.py"
    verify_nl = HERE / "verify_wizard_nonlinear_rebuild.py"
    checks.extend((
        ("§23 非线性重建章节", "## 23. Wizard 悬索 L0 落位与非线性重建" in text),
        ("§23 适配器与验证存在", adapter.is_file() and verify_nl.is_file()),
        ("§23 同源重建边界", "同源重建" in text and "不宣称" in text
         and "独立" in text),
        ("§23 位移量级", "3.098879e-05" in text and "37946" in text),
    ))

    verify_sf = HERE / "verify_midas_shape_finding.py"
    checks.extend((
        ("§24 形状寻找章节", "## 24. Midas 形状寻找成桥态交叉验证" in text),
        ("§24 验证脚本存在", verify_sf.is_file()),
        ("§24 平衡态量级", "0.000047" in text and "0.173265" in text),
        ("§24 GRUP 端点纠错", "/db/GRUP" in text and "404" in text),
    ))

    # §25 梯度温度专项（2026-12-03）
    gtmp_live = ROOT / "midas_compare_gtmp.py"
    verify_gtmp = HERE / "verify_midas_gtmp.py"
    checks.extend((
        ("§25 梯度温度章节", "## 25. 2D 梯度温度 FEM↔Midas 对拍" in text),
        ("§25 11/11 全绿", "**11/11 PASS、0 失败、最差相对误差 `0`**" in text),
        ("§25 脚本存在", gtmp_live.is_file() and verify_gtmp.is_file()),
        ("§25 坐标映射", "`DZ_midas = −v_fem`" in text
         and "`RY_midas = θ_fem`" in text
         and "`MY_midas = M_fem(dof3)`" in text),
        ("§25 静默漏载坑", "parseRange" in text
         and "_expand_elem_selector" in text and "不改内核" in text),
        ("§25 不扩计数", "不改写 §1 既有 2D 10/10" in text),
    ))
    gtmp_result = ROOT / "out" / "midas_gtmp_result.json"
    if gtmp_result.exists():
        gt = json.loads(gtmp_result.read_text(encoding="utf-8"))
        checks.append(("§25 证据全绿",
                       gt.get("case") == "GTMP_GRADIENT_2D"
                       and gt.get("checks") == 11 and gt.get("bad") == 0
                       and bool(gt.get("ok"))
                       and all(gt.get("detail", {}).values())))
        checks.append(("§25 证据逐位一致",
                       float(gt.get("worst_rel", 1.0)) <= 1e-12))

    # §26 支座指定位移专项（2026-12-03）
    sdsp_live = ROOT / "midas_compare_sdsp.py"
    verify_sdsp = HERE / "verify_midas_sdsp.py"
    checks.extend((
        ("§26 支座沉降章节", "## 26. 2D 支座指定位移（沉降）" in text),
        ("§26 15/15 全绿", "**15/15 PASS、0 失败" in text),
        ("§26 脚本存在", sdsp_live.is_file() and verify_sdsp.is_file()),
        ("§26 坐标映射", "`FZ_midas = −Fy_fem`" in text
         and "`MY_midas = M_fem(dof3)`" in text),
        ("§26 不改源码边界", "不改任何源码与内核" in text
         and "不是 Midas 沉降荷载组" in text),
    ))
    sdsp_result = ROOT / "out" / "midas_sdsp_result.json"
    if sdsp_result.exists():
        sp = json.loads(sdsp_result.read_text(encoding="utf-8"))
        checks.append(("§26 证据全绿",
                       sp.get("case") == "SDSP_SETTLEMENT_2D"
                       and sp.get("checks") == 15 and sp.get("bad") == 0
                       and bool(sp.get("ok"))
                       and all(sp.get("detail", {}).values())))
        checks.append(("§26 证据误差 ≤1e-6",
                       float(sp.get("worst_rel", 1.0)) <= 1e-6))

    # §27 3D 支座指定位移专项（2026-12-03）
    sdsp3_live = ROOT / "midas_compare_sdsp_3d.py"
    verify_sdsp3 = HERE / "verify_midas_sdsp_3d.py"
    seg27 = text.split("## 27. ")[-1] if "## 27. " in text else ""
    checks.extend((
        ("§27 3D 支座沉降章节", "## 27. 3D 支座指定位移" in text),
        ("§27 15/15 全绿", "**15/15 PASS、0 失败" in seg27),
        ("§27 脚本存在", sdsp3_live.is_file() and verify_sdsp3.is_file()),
        ("§27 3D 映射口径", "`DZ_midas = UZ_fem`" in text
         and "`Shear-z_midas = −Vz_fem`" in text),
        ("§27 不改写 3D 10/10", "不改写 §1 既有 3D 10/10" in text),
    ))
    sdsp3_result = ROOT / "out" / "midas_sdsp3d_result.json"
    if sdsp3_result.exists():
        sp3 = json.loads(sdsp3_result.read_text(encoding="utf-8"))
        checks.append(("§27 证据全绿",
                       sp3.get("case") == "SDSP_SETTLEMENT_3D"
                       and sp3.get("checks") == 15 and sp3.get("bad") == 0
                       and bool(sp3.get("ok"))
                       and all(sp3.get("detail", {}).values())))
        checks.append(("§27 证据误差 ≤1e-6",
                       float(sp3.get("worst_rel", 1.0)) <= 1e-6))

    # §28 沉降荷载组 / 组合链专项（2026-12-03）
    combo_live = ROOT / "midas_compare_sdsp_combo.py"
    verify_combo = HERE / "verify_midas_sdsp_combo.py"
    seg28 = text.split("## 28. ")[-1] if "## 28. " in text else ""
    checks.extend((
        ("§28 沉降组合链章节", "## 28. 沉降荷载组 / 组合链" in text),
        ("§28 23/23 全绿", "**23/23 PASS、0 失败" in seg28),
        ("§28 脚本存在", combo_live.is_file() and verify_combo.is_file()),
        ("§28 叠加原理口径", "U_comb = Σ c_i·U_i" in text),
        ("§28 可选真跑边界", "组合真跑为**可选证据**" in text),
    ))
    combo_result = ROOT / "out" / "midas_sdsp_combo_result.json"
    if combo_result.exists():
        cb = json.loads(combo_result.read_text(encoding="utf-8"))
        checks.append(("§28 证据全绿",
                       cb.get("case") == "SDSP_COMBO_2D"
                       and cb.get("checks") == 23 and cb.get("bad") == 0
                       and bool(cb.get("ok"))
                       and all(cb.get("detail", {}).values())))
        checks.append(("§28 证据误差 ≤1e-6",
                       float(cb.get("worst_rel", 1.0)) <= 1e-6))

    # §29 Midas 连接 → FEM 3D 专项（2026-12-04）
    links_live = ROOT / "midas_compare_links_3d.py"
    transfer_live = ROOT / "bridgestudio" / "interop" / "midas_link_transfer.py"
    verify_links = HERE / "verify_midas_links_3d.py"
    seg29 = text.split("## 29.", 1)[-1] if "## 29." in text else ""
    checks.extend((
        ("§29 连接对标章节", "## 29. Midas 连接 → FEM 3D" in text),
        ("§29 32/32 全绿", "**32/32 PASS、0 失败" in seg29),
        ("§29 脚本存在", links_live.is_file() and transfer_live.is_file()
         and verify_links.is_file()),
        ("§29 单位口径", "unit_scale" in seg29 and "N·m/rad" in seg29),
        ("§29 Midas 未验证边界", "不宣称 FEM≡Midas" in seg29),
    ))
    links_result = ROOT / "out" / "midas_links_3d_result.json"
    if links_result.exists():
        lk = json.loads(links_result.read_text(encoding="utf-8"))
        checks.append(("§29 证据全绿",
                       lk.get("case") == "MIDAS_LINKS_TO_FEM3D"
                       and lk.get("checks") == 32 and lk.get("bad") == 0
                       and bool(lk.get("ok"))
                       and all(lk.get("detail", {}).values())))
        checks.append(("§29 证据误差 ≤1e-6",
                       float(lk.get("worst_rel", 1.0)) <= 1e-6))
        checks.append(("§29 Midas 不虚报",
                       lk.get("midas", {}).get("verified") is False))

    # §30 3D 温度内核入口（2026-12-04）
    temp3d_live = ROOT / "midas_compare_temp_3d.py"
    verify_temp3d = HERE / "verify_midas_temp_3d.py"
    seg30 = text.split("## 30.", 1)[-1] if "## 30." in text else ""
    checks.extend((
        ("§30 3D 温度章节", "## 30. 3D 温度荷载内核入口" in text),
        ("§30 8/8 全绿", "**8/8 PASS、0 失败" in seg30),
        ("§30 脚本存在", temp3d_live.is_file() and verify_temp3d.is_file()),
        ("§30 均匀温度公式", "EAαΔT" in seg30 and "αΔT·L" in seg30),
        ("§30 梯度温度公式", "EIαΔT/h" in seg30 or "E·Iy·αΔT/h" in seg30),
        ("§30 Midas 未验证边界", "不宣称 FEM≡Midas" in seg30),
    ))
    temp3d_result = ROOT / "out" / "midas_temp_3d_result.json"
    if temp3d_result.exists():
        tp = json.loads(temp3d_result.read_text(encoding="utf-8"))
        checks.append(("§30 证据全绿",
                       tp.get("case") == "TEMP_3D"
                       and tp.get("checks") == 8 and tp.get("bad") == 0
                       and bool(tp.get("ok"))
                       and all(tp.get("detail", {}).values())))
        checks.append(("§30 证据误差 ≤1e-6",
                       float(tp.get("worst_rel", 1.0)) <= 1e-6))
        checks.append(("§30 Midas 不虚报",
                       tp.get("midas", {}).get("status") == "SKIP"))

    # §31 TENS/COMP 单向连接（2026-12-04）
    tc_live = ROOT / "midas_compare_tenscomp.py"
    verify_tc = HERE / "verify_midas_tenscomp.py"
    seg31 = text.split("## 31.", 1)[-1] if "## 31." in text else ""
    checks.extend((
        ("§31 TENS/COMP 章节", "## 31. TENS/COMP 只受拉/只受压连接" in text),
        ("§31 23/23 全绿", "**23/23 PASS、0 失败" in seg31),
        ("§31 脚本存在", tc_live.is_file() and verify_tc.is_file()
         and (ROOT / "bridgestudio" / "interop" / "midas_tenscomp.py").is_file()),
        ("§31 active-set 口径", "活动集" in seg31 and "g > tol" in seg31),
        ("§31 拉压解析锚点", "P/(k0+k1)" in seg31 and "P/k0" in seg31),
        ("§31 Midas 未验证边界", "不宣称 FEM≡Midas" in seg31),
    ))
    tc_result = ROOT / "out" / "midas_tenscomp_result.json"
    if tc_result.exists():
        tc = json.loads(tc_result.read_text(encoding="utf-8"))
        checks.append(("§31 证据全绿",
                       tc.get("case") == "MIDAS_TENSCOMP_TO_FEM3D"
                       and tc.get("checks") == 23 and tc.get("bad") == 0
                       and bool(tc.get("ok"))
                       and all(tc.get("detail", {}).values())))
        checks.append(("§31 证据误差 ≤1e-6",
                       float(tc.get("worst_rel", 1.0)) <= 1e-6))
        checks.append(("§31 Midas 不虚报",
                       tc.get("midas", {}).get("status") == "SKIP"))

    # §32 Midas 动力数据口径层（2026-12-04）
    dyn_live = ROOT / "midas_compare_dynamic.py"
    verify_dyn = HERE / "verify_midas_dynamic_transfer.py"
    seg32 = text.split("## 32.", 1)[-1] if "## 32." in text else ""
    checks.extend((
        ("§32 动力数据口径章节", "## 32. Midas 动力数据口径" in text),
        ("§32 27/27 全绿", "**27/27 PASS、0 失败" in seg32),
        ("§32 脚本存在", dyn_live.is_file() and verify_dyn.is_file()
         and (ROOT / "bridgestudio" / "interop" / "midas_dynamic_transfer.py").is_file()),
        ("§32 官方端点名", all(x in seg32 for x in
                              ("/db/SPFC", "/db/SPLC", "/db/THIS", "/db/THFC"))),
        ("§32 纠正旧端点", "/db/SPECTR" in seg32 and "并非官方端点" in seg32),
        ("§32 单位显式声明", "sa_unit" in seg32 and "acc_unit" in seg32),
        ("§32 解析锚点", "Sa/ω²" in seg32 and "m·Sa" in seg32),
        ("§32 Midas 未验证边界", "不宣称 FEM≡Midas" in seg32),
    ))
    dyn_result = ROOT / "out" / "midas_dynamic_transfer_result.json"
    if dyn_result.exists():
        dy = json.loads(dyn_result.read_text(encoding="utf-8"))
        checks.append(("§32 证据全绿",
                       dy.get("case") == "MIDAS_DYNAMIC_TRANSFER"
                       and dy.get("checks") == 27 and dy.get("bad") == 0
                       and bool(dy.get("ok"))
                       and all(dy.get("detail", {}).values())))
        checks.append(("§32 证据误差 ≤1e-6",
                       float(dy.get("worst_rel", 1.0)) <= 1e-6))
        checks.append(("§32 Midas 不虚报",
                       dy.get("midas", {}).get("status") == "SKIP"))

    # §33 Midas 移动荷载数据口径层与二维影响面（2026-12-04）
    ml_live = ROOT / "midas_compare_moving_load.py"
    verify_ml = HERE / "verify_midas_moving_load.py"
    seg33 = text.split("## 33.", 1)[-1] if "## 33." in text else ""
    checks.extend((
        ("§33 移动荷载章节", "## 33. Midas 移动荷载数据口径层与二维影响面" in text),
        ("§33 43/43 全绿", "**43/43 PASS、0 失败" in seg33),
        ("§33 脚本存在", ml_live.is_file() and verify_ml.is_file()
         and (ROOT / "bridgestudio" / "interop" / "midas_moving_load_transfer.py").is_file()
         and (ROOT / "influence_surface_2d.py").is_file()),
        ("§33 官方端点", all(x in seg33 for x in
                            ("/db/MVHL", "/db/SLANch", "/db/MVLDtr", "/db/SINF"))),
        ("§33 显式口径", "POINT_DIST" in seg33 and "显式" in seg33),
        ("§33 解析锚点", "P·ηmax" in seg33 and "worst_rel=0" in seg33),
        ("§33 Midas 未验证边界", "不宣称 FEM≡Midas" in seg33),
    ))
    ml_result = ROOT / "out" / "midas_moving_load_result.json"
    if ml_result.exists():
        ml = json.loads(ml_result.read_text(encoding="utf-8"))
        s33 = ml.get("summary", {})
        checks.append(("§33 证据全绿",
                       s33.get("pass") == 43 and s33.get("total") == 43
                       and not s33.get("failed")))
        checks.append(("§33 证据误差 ≤1e-9",
                       float(s33.get("worst_rel", 1.0)) <= 1e-9))
        checks.append(("§33 内核真跑证据",
                       ml.get("fem", {}).get("kernel_1d_evidence", {})
                       .get("status") == "ok"))

    # §34 板单元真算二维影响面（2026-12-04）
    plate_live = ROOT / "midas_compare_plate_surface.py"
    verify_plate = HERE / "verify_midas_plate_surface.py"
    seg34 = text.split("## 34.", 1)[-1] if "## 34." in text else ""
    checks.extend((
        ("§34 板单元影响面章节", "## 34. 板单元真算二维影响面" in text),
        ("§34 20/20 全绿", "**20/20 PASS、0 失败" in seg34),
        ("§34 脚本存在", plate_live.is_file() and verify_plate.is_file()
         and (ROOT / "plate_influence_surface.py").is_file()),
        ("§34 16 自由度协调单元", "16 DOF/节点" in seg34
         and "Maxwell–Betti" in seg34),
        ("§34 Navier 锚点", "Navier 独立级数" in seg34
         and "worst_rel=0.00121" in seg34),
        ("§34 Midas 未验证边界", "不宣称 FEM≡Midas" in seg34),
    ))
    plate_result = ROOT / "out" / "midas_plate_surface_result.json"
    if plate_result.exists():
        pl = json.loads(plate_result.read_text(encoding="utf-8"))
        s34 = pl.get("summary", {})
        checks.append(("§34 证据全绿",
                       s34.get("pass") == 20 and s34.get("total") == 20
                       and not s34.get("failed")))
        checks.append(("§34 证据误差 ≤0.5%",
                       float(s34.get("worst_rel", 1.0)) <= 5e-3))
        checks.append(("§34 板网格证据",
                       pl.get("fem", {}).get("mesh", {}).get("dofs") == 676))

    # §35 板弯矩影响面 Mx/My（2026-12-04）
    moment_live = ROOT / "midas_compare_plate_moment.py"
    verify_moment = HERE / "verify_midas_plate_moment.py"
    seg35 = text.split("## 35.", 1)[-1] if "## 35." in text else ""
    checks.extend((
        ("§35 板弯矩影响面章节", "## 35. 板弯矩影响面 Mx/My" in text),
        ("§35 28/28 全绿", "**28/28 PASS、0 失败" in seg35),
        ("§35 脚本存在", moment_live.is_file() and verify_moment.is_file()),
        ("§35 Navier 均布弯矩锚点", "Navier `0.39722715`" in seg35
         and "worst_rel=0.00334" in seg35),
        ("§35 互等与口径边界", "Maxwell–Betti 互等" in seg35
         and "远场对称误差随网格递减" in seg35),
        ("§35 Midas 未验证边界", "不宣称 FEM≡Midas" in seg35),
    ))
    moment_result = ROOT / "out" / "midas_plate_moment_result.json"
    if moment_result.exists():
        pm = json.loads(moment_result.read_text(encoding="utf-8"))
        s35 = pm.get("summary", {})
        checks.append(("§35 证据全绿",
                       s35.get("pass") == 28 and s35.get("total") == 28
                       and not s35.get("failed")))
        checks.append(("§35 证据误差 ≤0.5%",
                       float(s35.get("worst_rel", 1.0)) <= 5e-3))
        checks.append(("§35 弯矩网格证据",
                       pm.get("fem", {}).get("mesh", {}).get("dofs") == 676))

    # §36 Mxy 扭矩、主弯矩与应力影响面（2026-12-04）
    principal_live = ROOT / "midas_compare_plate_principal.py"
    verify_principal = HERE / "verify_midas_plate_principal.py"
    seg36 = text.split("## 36.", 1)[-1] if "## 36." in text else ""
    checks.extend((
        ("§36 主弯矩与应力章节", "## 36. Mxy 扭矩、主弯矩 M1/M2" in text),
        ("§36 29/29 全绿", "**29/29 PASS、0 失败" in seg36),
        ("§36 脚本存在",
         principal_live.is_file() and verify_principal.is_file()),
        ("§36 Mxy Navier 锚点", "Navier `-0.115986561`" in seg36
         and "worst_rel=0.000357" in seg36),
        ("§36 非线性组合口径", "非线性组合，不能对单张影响面" in seg36
         and "principal_envelope()" in seg36),
        ("§36 主弯矩控制位置边界", "M1/M2 的控制位置" in seg36),
        ("§36 Midas 未验证边界", "不宣称 FEM≡Midas" in seg36),
    ))
    principal_result = ROOT / "out" / "midas_plate_principal_result.json"
    if principal_result.exists():
        pp = json.loads(principal_result.read_text(encoding="utf-8"))
        s36 = pp.get("summary", {})
        checks.append(("§36 证据全绿",
                       s36.get("pass") == 29 and s36.get("total") == 29
                       and not s36.get("failed")))
        checks.append(("§36 证据误差 ≤0.1%",
                       float(s36.get("worst_rel", 1.0)) <= 1e-3))
        th36, fem36 = pp.get("theory", {}), pp.get("fem", {})
        checks.append(("§36 偏心非线性证据",
                       float(fem36.get("control_off_M1", 0.0))
                       > max(float(fem36.get("control_off_Mx", 0.0)),
                             float(fem36.get("control_off_My", 0.0)))))
        checks.append(("§36 主弯矩三态证据",
                       th36.get("principal_pure_twist") == [2.0, -2.0]))

    # §37 板弯矩组合设计值（2026-12-05）
    combo_live = ROOT / "midas_compare_moment_combo.py"
    verify_combo = HERE / "verify_midas_moment_combo.py"
    seg37 = text.split("## 37.", 1)[-1] if "## 37." in text else ""
    checks.extend((
        ("§37 弯矩组合设计值章节", "## 37. 板弯矩组合设计值" in text),
        ("§37 39/39 全绿", "**39/39 PASS、0 失败" in seg37),
        ("§37 脚本存在",
         combo_live.is_file() and verify_combo.is_file()
         and (ROOT / "moment_combo.py").is_file()),
        ("§37 非线性不可交换口径", "非线性不可交换" in seg37
         and "M1(γ_G·G + γ_Q·Q)" in seg37 and "上界" in seg37),
        ("§37 JTG 系数复用", "combination.ALL" in seg37
         and "1.2/1.4" in seg37),
        ("§37 严格不可交换证据", "10.69%" in seg37),
        ("§37 Midas 未验证边界", "不宣称 FEM≡Midas" in seg37),
    ))
    combo_result = ROOT / "out" / "midas_moment_combo_result.json"
    if combo_result.exists():
        mmc = json.loads(combo_result.read_text(encoding="utf-8"))
        s37 = mmc.get("summary", {})
        checks.append(("§37 证据全绿",
                       s37.get("pass") == 39 and s37.get("total") == 39
                       and not s37.get("failed")))
        checks.append(("§37 证据误差 ≤0.1%",
                       float(s37.get("worst_rel", 1.0)) <= 1e-3))
        th37, fem37 = mmc.get("theory", {}), mmc.get("fem", {})
        checks.append(("§37 控制 M1 证据逐值",
                       abs(float(fem37.get("control", {}).get("m1", 0.0))
                           - float(th37.get("control", {}).get("m1", 1.0)))
                       <= 1e-8 * abs(float(th37.get("control", {}).get("m1", 1.0)))))
        checks.append(("§37 次可加性上界证据",
                       float(th37.get("naive_upper", 0.0))
                       >= float(fem37.get("correct_m1", 0.0)) - 1e-9))
        checks.append(("§37 严格不可交换证据",
                       float(th37.get("dom_rel_diff", 0.0)) > 0.05))

    # §38 G08 非线性分析产品化口径层（2026-12-05）
    seg38 = text.split("## 38.", 1)[-1] if "## 38." in text else ""
    checks.extend((
        ("§38 G08 章节", "## 38. G08 非线性分析产品化" in text),
        ("§38 41/41 全绿", "**41/41 PASS" in seg38),
        ("§38 脚本与模块存在",
         (ROOT / "g08_nonlinear.py").is_file()
         and (ROOT / "midas_compare_g08_nonlinear.py").is_file()
         and (HERE / "verify_g08_nonlinear.py").is_file()),
        ("§38 P-Delta 闭式口径", "3(tan a − a)/a³" in seg38
         and "π/2)√(P/Pcr)" in seg38 and "1.328877796" in seg38),
        ("§38 λ₁ 联动与 Euler 锚点", "P/Pcr = (P/P_ref)/λ₁" in seg38
         and "20.33138507" in seg38 and "20.33138614" in seg38),
        ("§38 阶段顺序对照", "0.003666667" in seg38
         and "0.004000000" in seg38 and "回退" in seg38),
        ("§38 Midas 边界", "不宣称 FEM≡Midas" in seg38
         and "不升能力矩阵 Y/P/N" in seg38),
    ))
    g08_result = ROOT / "out" / "midas_g08_nonlinear_result.json"
    if g08_result.exists():
        g08 = json.loads(g08_result.read_text(encoding="utf-8"))
        s38 = g08.get("summary", {})
        checks.append(("§38 证据 41/41",
                       s38.get("pass") == 41 and s38.get("total") == 41))
        checks.append(("§38 证据误差 ≤0.1%",
                       float(s38.get("worst_rel_vs_ansys_csv", 1.0)) <= 1e-3))
        checks.append(("§38 Midas 本体标为不可用",
                       "unavailable" in str(s38.get("midas_native", ""))))

    # §39 主应力 σ1/σ2 与 θp 方向包络（2026-12-05）
    seg39 = text.split("## 39.", 1)[-1] if "## 39." in text else ""
    checks.extend((
        ("§39 主应力包络章节", "## 39. 板主应力" in text),
        ("§39 79/79 全绿", "**79/79 PASS" in seg39),
        ("§39 脚本与模块存在",
         (ROOT / "principal_stress_envelope.py").is_file()
         and (ROOT / "midas_compare_principal_stress.py").is_file()
         and (HERE / "verify_principal_stress.py").is_file()),
        ("§39 圆统计口径", "doubling angle" in seg39
         and "最小覆盖弧" in seg39 and "180°" in seg39 and "2°" in seg39),
        ("§39 不可交换证据", "45°" in seg39 and "σ1 控制方向" in seg39),
        ("§39 显著性阈值边界", "min_sigma_fraction=0.05" in seg39
         and "concentrated=False" in seg39),
        ("§39 Midas 未验证边界", "不宣称 FEM≡Midas" in seg39
         and "不升能力矩阵 Y/P/N" in seg39),
    ))
    stress_result = ROOT / "out" / "midas_principal_stress_result.json"
    if stress_result.exists():
        ps = json.loads(stress_result.read_text(encoding="utf-8"))
        s39 = ps.get("summary", {})
        checks.append(("§39 证据全绿",
                       s39.get("pass") == 79 and s39.get("total") == 79
                       and not s39.get("failed")))
        checks.append(("§39 证据误差 ≤0.1%",
                       float(s39.get("worst_rel", 1.0)) <= 1e-3))
        checks.append(("§39 Midas 本体未伪装",
                       "not claimed" in str(ps.get("midas_native", ""))))
        cb39 = ps.get("theory", {}).get("circular_boundary", {})
        checks.append(("§39 覆盖弧 2° 证据",
                       abs(float(cb39.get("cover_span_deg", 0.0)) - 2.0)
                       < 1e-9))
        checks.append(("§39 朴素 180° 证据",
                       abs(float(cb39.get("naive_span_deg", 0.0)) - 180.0)
                       < 1e-9))

    # §40 Midas 本体主应力公式对拍（2026-12-05，LIVE）
    seg40 = text.split("## 40.", 1)[-1] if "## 40." in text else ""
    checks.extend((
        ("§40 本体对拍章节", "## 40. Midas 本体板结果表" in text),
        ("§40 20/20 LIVE", "**20/20 PASS、status=LIVE**" in seg40),
        ("§40 脚本与守卫存在",
         (ROOT / "midas_compare_principal_stress_native.py").is_file()
         and (HERE / "verify_midas_principal_stress_native.py").is_file()),
        ("§40 结果表口径", "PLATEFORCEUL" in seg40
         and "PLATESTRESSG" in seg40 and "6/h²" in seg40),
        ("§40 误差证据", "3.68e-12" in seg40 and "5.31e-12" in seg40),
        ("§40 公式口径边界", "后处理公式" in seg40
         and "不是" in seg40 and "不升" in seg40),
    ))
    native_result = ROOT / "out" / "midas_principal_stress_native_result.json"
    if native_result.exists():
        mn = json.loads(native_result.read_text(encoding="utf-8"))
        s40 = mn.get("summary", {})
        checks.append(("§40 证据 LIVE", mn.get("status") == "LIVE"))
        checks.append(("§40 证据 20/20",
                       s40.get("pass") == 20 and s40.get("total") == 20
                       and not s40.get("failed")))
        th40 = mn.get("theoretic", {})
        checks.append(("§40 误差 <1e-9",
                       float(th40.get("max_rel_moment", 1.0)) < 1e-9
                       and float(th40.get("max_rel_stress", 1.0)) < 1e-9))

    gitignore = (ROOT / ".gitignore").read_text(encoding="utf-8")
    checks.append(("密钥配置已忽略", "midas_api_config.json" in gitignore))
    for p in SCRIPTS:
        src = p.read_text(encoding="utf-8")
        checks.append((f"{p.name} 无明文密钥", not JWT.search(src)))

    bad = [name for name, ok in checks if not ok]
    if bad:
        print("FAIL verify_midas_report:", ", ".join(bad))
        return 1
    print(f"PASS verify_midas_report: {len(checks)}/{len(checks)} "
          "2D/3D 各 10/10、IND01/三方/C 类可比子集、盘点计数与密钥卫生均通过")
    return 0


if __name__ == "__main__":
    sys.exit(main())
