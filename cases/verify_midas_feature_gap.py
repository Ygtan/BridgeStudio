#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""MIDAS 功能差距报告守卫（纯离线、只读）。

锁定：
1. cases/midas_feature_gap.md 存在；
2. 对标基线为 Midas Civil NX 2026 功能表 A0-A8 / M1-M5，并引用官方来源；
3. 明确区分功能实现状态、第三方对拍状态与规范设计闭环；
4. 15 组差距条目 G01~G15 均存在；
5. P0/P1/P2 优先级与对标纪律均保留；
6. 不把 Midas 未对拍误写成 FEM 未实现，也不把可比子集写成整例通过。
"""
from __future__ import annotations

import re
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPORT = HERE / "midas_feature_gap.md"
GAP_IDS = [f"G{i:02d}" for i in range(1, 16)]


def main() -> int:
    if not REPORT.exists():
        print("FAIL 缺少 Midas 功能差距报告:", REPORT)
        return 1
    text = REPORT.read_text(encoding="utf-8")

    checks = [
        ("基线 A0-A8", "A0-A8" in text),
        ("基线 M1-M5", "M1-M5" in text),
        ("官方中文来源", "product.midasit.cn" in text),
        ("官方英文来源", "midasuser.com" in text),
        ("已对拍结果", "21/21 PASS、6465 项" in text),
        ("功能实现状态", "功能实现状态" in text),
        ("第三方对拍状态", "第三方对拍状态" in text),
        ("规范设计闭环", "规范/工程设计闭环" in text),
        ("禁止全量宣称", "不能写成“所有 Midas 功能均已实现”" in text),
        ("P0 优先级", "### P0" in text),
        ("P1 优先级", "### P1" in text),
        ("P2 优先级", "### P2" in text),
        ("未对拍不等于未实现", "功能缺 ≠ 未验证" in text),
        ("可比子集不等于整例", "可比子集 ≠ 整例通过" in text),
        ("P/N 不自动升格", "P/N 不自动升格" in text),
        ("对拍口径固定", "每一项新对标先定义口径" in text),
        ("P0-1 已完成", "P0-1 已完成" in text and "`/db/ETMP`" in text),
        ("P0-2 已完成", "P0-2 已完成" in text and "`/db/FRLS`" in text),
        ("P0-3 已完成", "P0-3 已完成" in text and "φ" in text
         and "126 项" in text and "翘曲正应力" in text),
        ("P1-1 已完成", "P1-1 已完成" in text
         and "spectrum_response" in text and "_newmark_mode" in text
         and "Midas 动力对拍" in text and "不查 JTG 表" in text),
        ("P1-2 已完成", "P1-2 已完成" in text
         and "vehicle_load_2d.py" in text and "移动荷载 Tracer" in text
         and "二维影响面" in text),
        ("P1-3 已完成", "P1-3 已完成" in text
         and "diagram_tables.py" in text and "calcbook_regen.regenerate()" in text
         and "Midas M3" in text),
        ("P1-4 已完成", "P1-4 已完成" in text
         and "construction_wizard.py" in text and "ILM/FCM/MSS/FSM" in text
         and "组合截面阶段激活" in text),
        ("P1-5 已完成", "P1-5 已完成" in text
         and "tendon_geometry.py" in text and "generate_tendons" in text
         and "psc_check_table" in text and "Tendon Profile Converter" in text
         and "不构成规范合格判定" in text),
        ("G08 GUI 复核边界", "当前 Midas API / GUI 对拍不可用" in text
         and "CB3D14 `.mcb`" in text and "20 步/50 迭代" in text
         and "cases/midas_validation_report.md` §10.3" in text),
        ("G08 §38 口径层已补", "§38 已补（2026-12-05" in text
         and "g08_nonlinear.py" in text and "amp=3(tan a−a)/a³" in text
         and "20.33138507 vs 内核 20.33138614" in text
         and "不升 Y/P/N" in text and "不宣称 FEM≡Midas" in text
         and "回退荷载控制" in text),
        ("P1-6 已完成", "P1-6 已完成" in text
         and "performance_benchmark.py" in text and "scale_scan" in text
         and "不与 Midas 比性能" in text and "exe SHA256" in text),
        ("P1-UI 已完成", "P1-UI 已完成" in text
         and "workbench_config.py" in text and "ui_workbench.py" in text
         and "diagram_tables" in text and "JSON/CSV" in text
         and "不等同 Midas GUI" in text and "50/50" in text),
        # §7 外部第三方 MCT 实测：新增 G16/G17 两条，不能只写在验证报告里
        ("§7 第三方 MCT 实测章节", "## 7. 外部第三方 MCT 互导实测" in text),
        ("§7 导入通过率 0/9 → 8/9", "0/9" in text and "8/9" in text),
        ("G16 竖向构件轴系", "§7.1 G16" in text
         and "align_vertical_axes" in text and "7.111" in text
         and "1.001603e-02" in text and "7.122510e-02" in text
         and "约定差而非算错" in text),
        ("G17 分布荷载通道", "§7.2 G17" in text
         and "mct_load_transfer.py" in text and "*STAGE_ELEMENT_LOAD" in text
         and "257/257" in text and "136/136" in text
         and "内核原生" in text),
        ("§7 不并入 PASS 计数", "不并入" in text and "不升格 `能力边界矩阵.md`" in text),
        ("§7 只有 frame_a 做了逐值对拍",
         "只有 `frame_a.mct` 完成**逐值**对拍" in text
         and "能导入、能求解" in text),
        ("§7 不主张梁荷载等价", "不主张**「Midas 梁荷载 ≡ FEM 折算」" in text
         or ("不主张" in text and "/db/BMLD" in text)),
        # §7.5 立面约定（G18）与内核 Z-up 硬编码（G19）
        ("G18 立面约定差", "#### G18 立面约定" in text
         and "XY" in text and "XZ" in text and "绕全局 X 轴 −90°" in text
         and "plane_convention.rotate_to_plane" in text
         and "35/35" in text and "截面实常数不动" in text),
        ("G19 内核 Z 向上硬编码", "#### G19" in text
         and "ez=(0,0,1)" in text and "2.250000" in text
         and "warn_if_not_xz" in text),
        ("§7.5 说明 G16/G19 同源但不互相替代",
         "G16、G19 同源" in text and "解决一个不等于解决另一个" in text),
        ("§7.5 API 写不进去的两条（CNLD 合并 / 数值截面）",
         "按节点合并成一条 ITEMS" in text and "全部不可写" in text
         and "失败 29/33" in text),
        # §7.5 补充 + §7.6（G20/G21）+ §7.7（等价子集判定法）
        ("§7.5 补充：PSC/COMPOSITE 类型名被接受、vSIZE 必须 8 位",
         "类型名/形状码是被 schema 接受的" in text
         and "正好 8 位" in text and "SECT_BEFORE" in text),
        ("G20 刚性连接（RIGIDLINK）",
         "#### G20 刚性连接" in text and "*RIGIDLINK" in text
         and "唯一的结构性项" in text and "约束方程" in text
         and "rigid_link_equations" in text and "θ×r" in text
         and "96 条 `*CE`" in text and "13/13" in text
         and "Midas API 当前不可用" in text),
        ("G21 梁端释放（FRAME-RLS）",
         "#### G21 梁端释放" in text and "*FRAME-RLS" in text
         and "静力凝聚" in text and "_parse_frame_releases" in text
         and "frame_b.mct" in text and "部分刚接" in text
         and "10/10" in text and "7/7" in text),
        ("G02 MCT *SPRING 点弹簧支座导入",
         "第 100 批" in text and "_parse_springs" in text
         and "verify_mct_spring.py" in text and "9/9" in text
         and "8/8" in text),
        ("G21 MCT *OFFSET 梁端刚域导入",
         "第 101 批" in text and "_parse_offsets" in text
         and "verify_mct_offset.py" in text and "9/9" in text
         and "7/7" in text),
        ("G04 MCT *NODALMASS 节点质量导入",
         "第 102 批" in text and "_parse_nodal_masses" in text
         and "verify_mct_nodalmass.py" in text and "8/8" in text
         and "6/6" in text),
        ("MCT *SPRING/*FRAME-RLS 导出往返与 canonical 分离",
         "第 103 批" in text and "spring_boundaries" in text
         and "verify_mct_export_support_release.py" in text
         and "8/8" in text and "6/6" in text),
        ("G06 MCT *STAGE 施工阶段/荷载组/边界组导入",
         "第 104 批" in text and "_build_mct_stages" in text
         and "verify_mct_stage.py" in text and "31/31" in text
         and "22/22" in text and "CPOSECT4CS" in text),
        ("M04 MCT *NODALMASS/*ELASTICLINK GEN 导出往返",
         "第 105 批" in text and "nodal_masses" in text
         and "elastic_links" in text and "verify_mct_discrete_roundtrip.py" in text
         and "22/22" in text and "18/18" in text
         and "DAMP/INERTER" in text),
        ("G17 MCT *BEAMLOAD 导出与阶段分布荷载/卸荷汇总",
         "第 106 批" in text and "_collect_element_loads" in text
         and "verify_mct_beamload_export.py" in text and "18/18" in text
         and "13/13" in text and "StageGravity3D" in text),
        ("G02 MCT *SYSTEMPER/*ELTEMPER/*THERGRAD 温度导入导出",
         "第 107 批" in text and "_parse_mct_temperatures" in text
         and "_collect_temperatures" in text
         and "verify_mct_temperature.py" in text and "22/22" in text
         and "19/19" in text and "BSTEMPER" in text),
        ("G07 MCT 钢束 *TDN-PROPERTY/*TDN-PROFILE/*TDN-PRESTRESS 直线束导入",
         "第 108 批" in text and "_parse_mct_tendons" in text
         and "verify_mct_tendon.py" in text and "45/45" in text
         and "40/40" in text and "TDN-PRESTRESS" in text
         and "t_beam_30m.mct" in text),
        ("G07 MCT 直线钢束 *TDN-* 导出往返",
         "第 109 批" in text and "_mct_tendon_export" in text
         and "verify_mct_tendon_export.py" in text and "27/27" in text
         and "24/24" in text and "export_all" in text),
        ("G03 MCT *SPDISP 支座强制位移导入导出",
         "第 110 批" in text and "_parse_mct_spdisp" in text
         and "_mct_rigid_boundaries" in text
         and "verify_mct_spdisp.py" in text and "31/31" in text
         and "27/27" in text and "*SPDISP" in text),
        ("G06 MCT *STAGE 施工阶段导出回写",
         "第 111 批" in text and "_mct_stage_export" in text
         and "_collect_stages" in text
         and "verify_mct_stage_export.py" in text and "33/33" in text
         and "26/26" in text and "*STAGE" in text),
        ("G20 MCT *RIGIDLINK 主从刚体约束导出回写",
         "第 112 批" in text and "_collect_rigid_links" in text
         and "verify_mct_rigidlink_export.py" in text
         and "23/23" in text and "20/20" in text
         and "*RIGIDLINK" in text),
        ("G21 MCT *OFFSET 梁端刚域导出回写",
         "第 113 批" in text and "_collect_offsets" in text
         and "verify_mct_offset_export.py" in text
         and "33/33" in text and "29/29" in text
         and "*OFFSET" in text),
        ("G02 MCT *ELASTICLINK GEN/RIGID 导出回写",
         "第 114 批" in text and "_collect_elastic_links" in text
         and "verify_mct_elasticlink_export.py" in text
         and "37/37" in text and "34/34" in text
         and "*ELASTICLINK" in text),
        ("G02 MCT *ELASTICLINK TENS/COMP 活动集与导出回写",
         "第 115 批" in text and "mct_tenscomp_links" in text
         and "verify_mct_tenscomp.py" in text
         and "31/31" in text and "23/23" in text
         and "TENS/COMP" in text),
        ("§7.7 等价子集判定法（判据是方程组是否相同，不是有没有不支持段）",
         "等价子集" in text and "两侧都省略" in text
         and "1 个模型（`frame_a`）扩到 3 个" in text),
        ("§7.7 逐值对拍三个模型的实测偏差",
         all(x in text for x in ("4.171e-06", "1.204e-06", "3.190e-06"))),
        ("§7.7 仍不可对拍的 5 个模型及原因分类",
         "不是能力差距" in text and "文件本身不完整" in text
         and "本身是机构" in text),
    ]
    for gid in GAP_IDS:
        checks.append((f"{gid} 差距条目",
                       bool(re.search(rf"^### {gid}\b", text, re.M))))

    bad = [name for name, ok in checks if not ok]
    if bad:
        print("FAIL verify_midas_feature_gap:", ", ".join(bad))
        return 1
    print(f"PASS verify_midas_feature_gap: {len(checks)}/{len(checks)} "
          "Midas 功能差距、官方基线、优先级与口径边界均通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
