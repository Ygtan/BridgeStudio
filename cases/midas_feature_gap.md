# Midas Civil NX 功能对标：FEM 当前差距清单

> 建立日期：2026-12-02。本文回答“下面 FEM 主要对标 Midas，Midas 软件有哪些功能 FEM 还不能实现”。
>
> 对标基线：Midas Civil NX 2026 功能表中的 **A0-A8** 分析模块与 **M1-M5** 专属模块，另参考 Midas Civil NX 官方 Features / Online Manual / API Manual。
> 官方来源：
> - <https://product.midasit.cn/index/products-civil.asp>
> - <https://www.midasuser.com/en/product/civil/features>
> - <https://support.midasuser.com/hc/en-us/articles/16994598644249-MIDAS-CIVIL-NX-Online-Manual>
> - <https://support.midasuser.com/hc/en-us/articles/33016922742937-MIDAS-API-Online-Manual>
>
> 对标对象不是“复制 Midas GUI”，而是判断桥梁有限元分析主链上：FEM 已实现什么、部分实现什么、缺什么、哪些缺口应优先补。
> **不能写成“所有 Midas 功能均已实现”**；本文中的状态也不自动升格 `能力边界矩阵.md` 的 Y/P/N。

## 1. 状态口径

本文把三件事分开：

- **功能实现状态**：`Y` 已实现并接通；`P` 部分实现或有明确边界；`N` 未实现。
- **第三方对拍状态**：是否已在 Midas Civil NX 上取得同口径数值证据。
- **规范/工程设计闭环**：是否有从建模、分析到规范验算、计算书、设计结果的完整闭环。

已完成的 Midas 证据是：2D 10/10、3D 10/10、IND01 306 项、C 类可比子集 737 项，三方一致性 **21/21 PASS、6465 项、0 失败**。这不等于所有 Midas 功能可复现，也不等于所有 46 个算例已做 Midas 对拍。

## 2. 当前 FEM 已具备且已有 Midas 证据的部分

| 功能 | FEM 状态 | Midas 证据 | 说明 |
| --- | --- | --- | --- |
| 2D/3D 线弹性静力 | Y | 2D 10/10 PASS、3D 10/10 PASS | 位移、反力、梁内力、索/桁架轴力等已按同口径对拍 |
| 接地弹簧支座 | Y | CB05 PASS | 前处理 MCT 已能直接写 `*SPRING LINEAR`，Midas 可读取 |
| 一致节点荷载 / 自重 / 梯形荷载 / 局部轴 | Y | CB3D06/07/08 等 PASS | 已固化 3D 口径：固端力修正、泊松比反算、Timoshenko 剪切面积 |
| 无应力曲率 κ0 等效节点力矩 | P | CB3D24/26/30 PASS | 只证明 κ0→节点力矩映射，不表示 Midas 支持 κ0 本构 |
| JTG D60 车道等效静力节点荷载 | P | NL02/NL07 PASS | 不等于 Midas 移动荷载包络验证 |
| 三方一致性 | Y | 21/21 PASS、6465 项 | FEM 与 ANSYS、Midas 在同口径算例上同解 |

## 3. 主要差距清单

### G01 单元库广度

| Midas 功能 | FEM 状态 | 差距说明 | 建议 |
| --- | --- | --- | --- |
| 空间梁、变截面梁、桁架、索 | Y/P | 梁/桁架已对拍；3D CABLE 在线性内核中按 TRUSS 处理，只受拉/垂度需专用链 | 保持现有边界，补 CABLE 只受拉与 Midas 可比子集 |
| 只受压单元、间隙、只受拉/钩单元 | P（单向连接 opt-in）/ N（间隙、钩） | **§31 已补 ELNK TENS/COMP 单向连接**：Python 活动集 + FEM SPRING，拉/压切换与解析锚点 23/23 PASS；Midas 本体真跑未取得，不宣称 FEM≡Midas。独立的只受压/间隙/钩**单元**仍 N | 保持 3D 单自由度小位移边界；间隙/钩单元与支座脱空动力另立 |
| 板单元、平面应力/应变、轴对称、实体单元 | P（opt-in Kirchhoff 薄板静力入桥梁主链） | §34~§40 影响面 + §45 单板静力：`plate_shell_3d.py` 16 DOF Hermite 协调板挂在 `ModelSpec3D.plate_cases` → `SolveResult.plate` → 统一表/报告；Midas 本体按网格收敛到 Navier 对拍 7/7 LIVE（细网格 FEM↔Midas 差 1.592%），非粗网格逐值相等。平面应力/应变、轴对称、实体单元仍 N | 保持 opt-in 单板局部分析边界；Mindlin 剪切、板-梁耦合、材料非线性、自动网格与实体单元另立 |
| 自动网格、三角/四边形板网格 | N | 无 Midas 式自动网格划分 | 与板/实体单元一起评估 |

### G02 边界与连接库

| Midas 功能 | FEM 状态 | 差距说明 | 建议 |
| --- | --- | --- | --- |
| 一般支承、点弹簧、接地弹性支承 | Y | 2D CB05 已对拍；**§42 新增 3D NSPR+RIGD 本体真跑 7/7 PASS、worst_rel=2.51e-12**，Midas 接地弹簧 ↔ FEM SPRING/`*CE`。**第 100 批已补 MCT `*SPRING` 点弹簧导入**：`mct_io._parse_springs()` 将常见 `NODE, LINEAR, SDx..SRz, GROUP, FROMTYPE, EFFAREA, Kx..Kz` 与旧无类型格式写为 `Boundary3D(k=...)` → `*BOUNDARY K=`，平动/转动刚度单位分开换算；非 LINEAR、负值/非有限、未知节点、非零附加参数、新 F_SD 旗标/阻尼格式与冲突重复定义显式拒绝，`cases/verify_mct_spring.py` 本机 **9/9** / 无内核 **8/8** | 已满足主需求；ELNK 本体真跑另立 |
| 弹性连接、刚性连接、一般连接、非线性连接 | 3D Y（GEN 刚度 / rigid、TENS/COMP opt-in）/ 2D N | **P0-2 已补 Midas payload + §29 3D 求解对等**：`midas_link_transfer.py` 把 ELNK 刚度→`SPRING`、ELNK rigid/RIGD→`*CE` 主从约束，32/32 PASS；**§31 补 TENS/COMP**：`midas_tenscomp.py` 活动集迭代 + FEM SPRING，23/23 PASS。Midas 本体 ELNK/GEN、TENS/COMP、OFFS 真跑未取得；**§42 只把 NSPR+RIGD 3D 小位移通道升为 LIVE 对拍**（7/7 PASS）。**第 99 批已补 MCT `*ELASTICLINK` GEN/RIGID 导入**：`mct_io._parse_elasticlinks()` 按真实 21 字段导出格式解析 6 个 R_SD 旗标、SDx..SRz 与 bSHEAR/DR/GROUP，平动按 force/length、转动按 force×length 换算，生成 SPRING 与等自由度 CE；TENS/COMP、非零 ANGLE、bSHEAR=YES 或非法节点显式拒绝，`cases/verify_mct_elasticlink.py` 本机 **9/9** / 无内核 **6/6**。**第 105 批已补 SPRING→*ELASTICLINK GEN 导出往返**；**第 114 批已补来源化 GEN/RIGID（含 R_SD/混合 GEN/iLINK/DR/组名）导出回写**（`verify_mct_elasticlink_export.py` 本机 37/37、无内核 34/34，§88），TENS/COMP 与任意 CE 仍不反向写回 | 保持 3D 单自由度小位移边界；GEN/RIGID 已支持 MCT 往返；ELNK 刚度未进 Midas 分析的通道问题、多自由度耦合与大转动刚臂另立 |
| 梁端释放、梁端刚域、板端释放 | 2D Y / 3D 线性释放与模态/屈曲 Y + 刚域 Y（不含大转动） | **2D 释放已闭环，3D 释放内核+前处理已补**：FEM 2D `*RELEASE` ↔ `/db/FRLS` 5 项 0 失败；三维 `BEAM` `*RELEASE` 已支持 N/VY/VZ/T/MY/MZ 静力凝聚（线性静力/线性阶段，释放端内力 0、分布/自重/温度/曲率/收缩初应变同凝聚），入口含 grillage3d 建造器/ModelDoc `releases_json`（释放模型可与 JTG 车道活载同用，留空/1.0 按释放模态自动冲击，非 1.0 可显式覆盖）及 Python API/.dat；`midas_links.beam_release_payload` 已补 3D 7 位 `/db/FRLS` 标志与同单元合并（离线守卫），但 Midas 云端 API 当前 `client does not exist`，尚未做 Midas `*FRAME-RLS` 本体逐值对拍；模态与线性屈曲通过释放凝聚支持（解析/无释放参考对拍），BEAM7/非线性/稳定路径/索力优化仍拒绝；`/db/OFFS` 刚域 → 含 `ω×r` 耦合的 6 条刚体 `*CE`（§29）。板端释放仍 N | 刚域限小位移；3D 释放待 Midas API 可用后补 `*FRAME-RLS` 本体对拍，非线性/稳定路径释放扩展另立（模态/屈曲已支持）；板端释放与大转动随动刚臂另立 |
| 土弹簧、阻尼器、隔震支座、滞回系统 | P/N | 离散阻尼/质量已 opt-in；无 Midas seismic device 库 | P2，除非做桥梁抗震专项 |

### G03 荷载类型

| Midas 功能 | FEM 状态 | 差距说明 | 建议 |
| --- | --- | --- | --- |
| 节点荷载、梁分布荷载、自重 | Y | 已对拍 | 保持 |
| 温度荷载 / 非线性温度梯度 | 2D Y / 3D Y（杆系梁单元） | **P0-1 + §30 + 规范折线完成**：2D/3D 无阶段均匀/线性梯度导出与解析锚点已通；3D 线性施工阶段新增 *STAGE_TEMPERATURE / *STAGE_ELEMENT_TEMPERATURE 阶段增量（BridgeStudio Stage3D.uniform_temperature/element_temperatures 与 base_stage_temperatures 审计，FEM test_3d 280/280、verify_stage_temperature.py 17/17）；新增 JTG D60-2015 §4.3.12 双折线 `*TEMP_PROFILE` / `*STAGE_TEMP_PROFILE`，2D/3D 共转与阶段梁单元均消费，`*TEMP_SECTION` 按真实箱形/工形宽度剖面精确积分（矩形回退 A_sec/H），`cases/verify_temperature_gradient.py` 54/54 + 内核 CTest 解析锚点；阶段 2 第八十五批已将阶段温度梯度纳入 2D/3D 命名作用组合永久 G（`base_temperature_effects` 审计，可变温度仍在清阶段温度后的成桥弹性结构独立增量）。**边界**：Midas `/db/GTMP` 现有 11/11 只验证线性梯度，双折线逐值对拍尚未补齐；不含板壳温度场、纤维级自应力与 BEAM7 **第 107 批已补 MCT 温度荷载导入导出**：`mct_io._parse_mct_temperatures()` 解析 `*SYSTEMPER`（最终温度−STRUCTYPE 初始温度）、`*ELTEMPER`（逐单元最终温度）、`*THERGRAD`（BEAM 局部 z 线性梯度，bUSEHZ=NO/YES）；材料 THERMAL→`RealConst3D.ALPHA`，梯度梁高写入 `Element3D.H`/`h`；`export_formats._collect_temperatures()` 与 MCT 写出器生成独立 TEMP 型工况下的 `*SYSTEMPER/*ELTEMPER/*THERGRAD`，并消解全局均温+单元覆盖的 Midas 覆盖歧义；`*NDTEMPER/*BSTEMPER`、多温度工况、SYSTEMPER+ELTEMPER 混用、板/TY 梯度、未知截面高与 `*STAGE`+温度显式 losses；`cases/verify_mct_temperature.py` 本机 **22/22** / 无内核 **19/19**，真实内核闭式解 −EAαΔT=−480000 N、−EIαΔT/H=−4800 N·m 往返一致 | 保持线性/折线均可用；MCT 阶段温度组激活、NDTEMPER/BSTEMPER 与 Midas 本体双折线对拍另立 |
| 压力荷载、平面荷载、楼面荷载 | N | 主要服务板/实体模型 | 与板单元一起评估 |
| 流体荷载、波浪荷载、疲劳荷载 | N | 无对应对象 | P2/场景驱动 |
| 强制位移、支座沉降组 | 2D/3D Y（单工况）+ 组合链 Y（叠加层） | **单工况已完成**：`BoundaryDef.value` / `Boundary3D.value` → FEM `*BOUNDARY` 第三列 ↔ Midas `/db/SDSP` 真跑，两端固结梁单端沉降各 15/15 PASS、worst_rel=3e-9（§26/§27）。**组合链已补**：opt-in `settlement_combo.py` 按 `U_comb=Σc_i·U_i` 叠加多沉降工况，23/23 PASS、worst_rel=0（§28）；只在线弹性静力成立，Midas 组合真跑为可选证据未取得，施工阶段时变沉降仍 N。**第 110 批已补 MCT 导入导出**：`_parse_mct_spdisp()` 解析 `*SPDISP`（未在 `*CONSTRAINT` 出现的指定 DOF 自动补刚性支承，与既有约束按值拆合为 `Boundary3D.value`），`_mct_rigid_boundaries()` 将含非零位移节点整体写 `*SPDISP`、全零保持旧 `*CONSTRAINT`，纯沉降模型也声明 `*STLDCASE`/`*USE-STLD`；新守卫本机 31/31、无内核 27/27（§84）；仅全局坐标/单工况，`*LOCALAXIS`、`*STAGE`、弹性支承重叠、多强制位移工况与 Midas 支座沉降组 `SM-GROUP`/`SMLDCASE` 显式 losses/边界 | 保持直梁边界；Midas 组合真跑通道、支座沉降组 `SM-GROUP`/`SMLDCASE` 与时变沉降另立 |
| 节点动力荷载、时变静力荷载 | P/Y | 离散机构有正弦动力时程；桥梁主链已 opt-in 接地面加速度时程（模态后处理，不写进 `.dat`，不是节点动力荷载对象） | 已完成 MVP；节点动力荷载对象仍 P |

### G04 动力与抗震分析

| Midas 功能 | FEM 状态 | 差距说明 | 建议 |
| --- | --- | --- | --- |
| 特征值 / 模态 | Y | 2D/3D 已接通频率、周期、振型、参与质量；**第 102 批已补 MCT `*NODALMASS` 节点质量导入**：`mct_io._parse_nodal_masses()` 将 NODE_LIST,mX,mY,mZ,rmX,rmY,rmZ 按平动 kg、转动 kg·m² 单位换算为 FEM MASS 离散单元，负值/非有限/未知节点/冲突重复显式拒绝，`cases/verify_mct_nodalmass.py` 本机 **8/8** / 无内核 **6/6**；**第 105 批已补 MCT *NODALMASS 导出往返与离散单元 canonical 分离**：`export_formats.to_canonical()` 将 MASS 聚合为 nodal_masses、SPRING 聚合为 elastic_links（不再默认成 BEAM3D，也不再污染截面/G 告警），`mct_io.write_mct_from_canonical()` 写回 *NODALMASS 与 *ELASTICLINK GEN；DAMP/INERTER 与 CE 占位/约束显式过滤并告警；`cases/verify_mct_discrete_roundtrip.py` 本机 **22/22** / 无内核 **18/18** | 已具备 |
| 反应谱分析 | Y（后处理） | **P1-1 已完成**：`ModelSpec3D.spectrum_cases` opt-in 给 T–Sa 谱，`dynamic_3d.spectrum_response` 逐阶 Sa/Sd 后 SRSS/CQC 组合，进 `SolveResult.dynamic`、报告表与校核；单阶锚点 `m·Sa` / `Sa/ω²` 精确。谱由用户给定，不查 JTG 表，Γ 取正幅值 → CQC 偏保守 | 保持边界；规范谱表与 Midas `/db/SPFC`/`/db/SPLC` 对拍仍待做（§32 已纠正端点名并补数据口径层） |
| 线性时程分析 | Y（模态叠加） | **P1-1 已完成**：`TimeHistoryCase` opt-in 地面加速度时程，`dynamic_3d._newmark_mode()` 平均加速度 Newmark（β=1/4 γ=1/2）在模态坐标积分后叠加；阶跃荷载与闭式解相对误差 1.2e-06。非逐自由度直接积分 | 直接积分 / 多点激励仍 N；Midas 动力对拍未接通 |
| Midas 动力端点对拍 | P（数据口径层）/ N（本体真跑） | **§32 已核实官方端点**：谱 `/db/SPFC`+`/db/SPLC`、时程 `/db/THIS`+`/db/THFC`，旧登记 `/db/SPECTR` 并非官方端点；新增 opt-in `midas_dynamic_transfer.py` 做显式单位换算 + 数据自检 + 工况写入，27/27 锚点 PASS。当前 API 通道仍未取得 Midas 本体动力真跑，不把 Python 后处理写成已与 Midas 对拍 | 保持数据口径边界；端点 payload 与动力结果表真跑待 Midas 通道可用 |
|  Pushover / 静力弹塑性 | N/P | FEM 有材料非线性/弧长探针，但不是 Midas pushover 产品链 | P2 |
| 动力弹塑性 / 非弹性时程 / 纤维铰 | N/P | 有局部探针，无统一铰/纤维截面结果链 | P2 |
| 多点激励、地震波生成器、动力边界非线性 | N | 无 | P2/抗震专项 |

### G05 移动荷载完整能力

| Midas 功能 | FEM 状态 | 差距说明 | 建议 |
| --- | --- | --- | --- |
| JTG D60 影响线包络、车道荷载组合 | Y/P | FEM 已实现并锁定 50/50 + 3366 真跑值；2026-12-17 增补 2D `--live-state-influence` 同位置 N/My/Vz 完整状态影响线，及 `generate_multilane_response_states` 固定车道线多车道联合完整状态（显式组系数、每条车道独立 q/P 纵向位置，交 `live_state_concurrent` + 完整状态组合引擎） | 已有等价能力，但口径是本程序后处理；实际车轮/多轴车辆轮位、非线性联合泛函与 Midas 移动荷载对拍仍为边界 |
| 车辆列阵、移动荷载工况、影响面、移动荷载 Tracer | Y（1D 后处理）/ P（2D opt-in） | **P1-2 MVP**：`vehicle_load_2d.py` 读内核影响线扫描包络与 Tracer；**§33** opt-in `influence_surface_2d.py` 网格扫描 + `midas_moving_load_transfer.py` 解析官方 `/db/MVHL` 轴列、`/db/SLANch` 车面、`/db/MVLDtr` 车道系数（43/43 PASS）；**第四十七批** 增 `build_line_case/build_line_cases/build_moving_load_line_cases`，把 `MVHL+MVLDtr` 批量转成 2D 线工况（显式标签/方向、ITEMS 折减、接触长度透传、工作台 JSON 往返，68/68 PASS）；**第四十八批** 工作台支持多工况选择/复制/删除/JSON 替换，2D 计算书按表→图嵌入同源 Tracer PNG（HTML/DOCX，80/80 + 38/38 PASS）；**§34** `plate_influence_surface.py` 用 16 DOF 协调板单元真算挠度影响面，Maxwell–Betti 一次求解，Navier 锚点 20/20 PASS、worst_rel=0.00121；**§35** 补 Mx/My 弯矩影响面（广义力偶 + 互等，Navier 均布弯矩与常曲率补片，28/28 PASS、worst_rel=0.00334）；**§36** 补 Mxy 扭矩、主弯矩 M1/M2 三面联合扫描与表面应力 σ=6M/h²（闭式 + Navier 锚点，29/29 PASS、worst_rel=0.000357）；**§37** `moment_combo.py` 接通影响面与 JTG D60 组合出弯矩设计值（主弯矩按位置重组、非线性不可交换，39/39 PASS、worst_rel=1.89e-16）；**§39** `principal_stress_envelope.py` 补 σ1/σ2 分别包络与 θp 轴方向 doubling-angle 最小覆盖弧（跨边界 2° vs 朴素 180°，σ1 单点方向漏 45° 反例，79/79 PASS、worst_rel=1.33e-15）；**§40** Midas 本体板结果表 LIVE 对拍（FEM 主应力公式逐值复现 Midas PLATEFORCEUL/PLATESTRESSG，20/20 PASS、误差 ~5e-12） | Midas 本体影响面真跑与 API payload 仍 N；σ1/σ2/θp 后处理公式已 FEM≡Midas（§40 真跑），但板单元绝对弯矩不作逐值宣称；仅挠度、Mx/My/Mxy、M1/M2、表面应力、弯矩组合设计值与 σ1/σ2/θp 包络，无 von Mises/主应力差设计值、Mindlin、板梁耦合；节点曲率单元口径在近场不对称（远场随网格收敛）；横向优化/斜交/标准车列仍拒绝 |
| 横向车辆布置优化、冲击系数、铁路动力系数 | N/P | 冲击系数已在 JTG 后处理中有；横向优化和列车动力系数缺 | P1/P2 |
| 移动荷载转静力荷载批处理 | P | 第五十五/五十六批新增 2D/3D 控制位置 → 等效静力节点荷载批量转换（`vehicle_load_2d.moving_load_nodal_loads`、`surface_load_3d.vehicle_nodal_loads`，单车辆/同步并排、含接触积分点、面外轮载单列，汇总/明细进入报告）；仍非 Midas 全量移动荷载转静力荷载批处理，不调用 Midas API | P1 |

### G06 施工阶段与成桥状态

| Midas 功能 | FEM 状态 | 差距说明 | 建议 |
| --- | --- | --- | --- |
| 施工阶段激活/钝化、阶段荷载组 | Y | FEM `*STAGE` 已接通；**§44 补最小模型 Midas 本体 LIVE 对拍**：`/db/STAG`+`/db/STCT`+`/db/GRUP`/`/db/BNGR`/`/db/LDGR` 真跑，线性施工阶段工况表 FEM≡Midas 16/16 PASS、worst_rel=8e-7；该 Midas 对照仅取线弹性子集；FEM 自身已支持线性/非线性阶段与 3D 线性龄期徐变/JTG 收缩（2D 梁桥与 3D 梁格/ModelDoc 均已接龄期参数入口），阶段温度梯度在 2D 阶段模型/3D 多阶段已进入命名作用组合永久 G（2D 累计平衡、3D 阶段增量，3D 单阶段仍拒绝）；2D/3D 阶段支座增减（*STAGE_BOUNDARY/*STAGE_UNBOUNDARY）均已进入命名作用组合永久 G，成桥增量沿用最终阶段约束且约束值归零（3D 多阶段正装线性/非线性均支持阶段支座增减，命名组合基准取 3D 线性阶段增量；3D 倒拆拒绝阶段支座变换、单阶段组合拒绝阶段支座增减）；2D/3D 阶段卸荷（*STAGE_UNLOAD；2D/3D 支持节点/单元）已接通 2D 累计/3D 线性与非线性正装、3D 倒拆与屈曲参考荷载，并进入命名组合永久 G 与 base_stage_unloads 审计（2D 记单元/节点清载荷，3D 记节点清载荷），2D/3D 建造器与 ModelDoc stage_unloads/stage_unloads_json 入口已接通；3D 线性阶段重力/自重（*STAGE_GRAVITY / *STAGE_SELF_WEIGHT）已接通线性正装、线性倒拆、屈曲参考荷载、grillage_3d/ModelDoc 与命名组合 base_stage_gravity/base_stage_self_weights 审计（自动密度自重按单元首次计重一次、显式自重按阶段增量叠加，非线性正装/倒拆显式拒绝），并修复阶段分布荷载/自重成桥杆端内力扣固端力；3D 线性阶段均匀/逐单元温度（*STAGE_TEMPERATURE / *STAGE_ELEMENT_TEMPERATURE）已接通线性正装与命名组合 base_stage_temperatures 审计（非线性/倒拆拒绝，屈曲参考荷载不含阶段温度）；**第 104 批已补 MCT `*STAGE` 施工阶段导入**：`mct_io.py` 解析 `*GROUP`/`*LOAD-GROUP`/`*STAGE`，把 `AELEM/DELEM`、`ABNDR/DBNDR`、`ALOAD/DLOAD` 展开为 `Stage3D` 激活/钝化、逐阶段 `removed_boundaries`、增量节点力/单元分布荷载；`*SELFWEIGHT` 按 ρ·A·g 转阶段单元荷载，DLOAD 反号卸荷且重叠组互不干扰；`*CPOSECT4CS`/`*STAGE-CTRL`/`*ANAL-CTRL`/`ABNDR=ORIGINAL`/`DELEM REDIST` 显式进入 losses；同步修正 BEAMLOAD 在 N/MM 等单位下 q 的 force/length 换算；`cases/verify_mct_stage.py` 本机 **31/31** / 无内核 **22/22**；但 Midas 时变阶段结果逐值对拍未取得，阶段累计位移表与正装倒拆亦未逐值对拍，不宣称累计逐值 PASS。**第 111 批已补 MCT `*STAGE` 导出回写**：`export_formats._collect_stages()` 与 `mct_io._mct_stage_export()` 将多阶段线性非时变可表达子集写为 `*GROUP`/`*BNDR-GROUP`/`*LOAD-GROUP`/`*STLDCASE`/`*STAGE`，单阶段保持静态零污染；不支持特征及钝化后再激活/节点重入显式回退静态并告警；`verify_mct_stage_export.py` 本机 33/33、无内核 26/26（§85）；仍不宣称 Midas 本体逐值复跑 | 保持对拍边界；时变/组合截面阶段与 Midas 逐值对拍、几何非线性/索力调整另立 |
| 斜拉/悬索/悬臂浇筑等施工工法向导 | Y（既有阶段序列 opt-in）/ Y | **P1-4 已完成**：`construction_wizard.py` 把 2D 逐跨、2D/3D 斜拉悬臂、3D 拱肋吊装、3D 梁格逐跨的既有建造器参数化成阶段计划表；不等于 Midas ILM/FCM/MSS/FSM，也不自动推断组合截面 | 保持边界；显式 CSCS 转换见 §48 |
| 组合截面分阶段激活、钢管混凝土阶段 | P（opt-in CSCS 转换） | **§48**：新增 `midas_composite_stage.py`，把 Midas `/db/CSCS`+`/db/STAG` 的 TYPE=USER 部件刚度/参与阶段转成 FEM separate-element 阶段切换；DB 本体回读 15/15 PASS、FEM 换算截面真跑；Midas 组合截面结果表为空，结果表 SKIP，不宣称 FEM≡Midas | 保持 P；GENERAL 自动截面库、tapered、时变/徐变/收缩与板梁耦合仍边界 |
| 索力调整 / 未知荷载系数约束 | P（opt-in PTNS+ULFC 目标传递 + 多目标闭环 + 自重/解析锚点） | **§49** 新增 `midas_cable_tuning.py`：PTNS 基线 + ULFC 的 TRUSS 等式力约束转 FEM `Stage3D.tensions`，DB 本体 14/14 LIVE + FEM 真跑命中；**§51** 新增 `midas_cable_tuning_closure.py`：3 条 ULFC 目标一次写入、真跑、逐索残差表，DB 本体 8/8 LIVE + FEM 三索残差 0/1.39e-6/5.67e-7；**§53~§55** FEM 自身补强：`cable_self_weight.py`（W→等效节点荷载走 *STAGE_LOAD，16/16）、`cable_l0_anchor.py`（闭式 T→L0 独立真值，9/9）、`cable_stage_audit.py`（三源统一审计表，14/14）；Midas 优化结果表不可读、未知荷载系数组无 API 回读，不反算因子 | 保持 P；BEAM/DISP/REAC、不等式、目标函数/加权/符号、Midas 迭代调谐结果仍边界；等效自重不产生垂度、三种自重口径不互相代替 |
| 几何非线性施工阶段控制 | P（opt-in STCT → stage_nl） | **§50**：新增 `midas_nonlinear_stage.py`，`/db/STCT` 的 `iINC_NLA=1+iNLA_TYPE=1` 转 FEM `stage_nl` 全量平衡累计解；线性 P-Delta 只作候选，材料/独立/时变显式拒绝；Midas 通道超时 SKIP，FEM 真跑 4/4 + 守卫 29/29 | 保持 P；不宣称 FEM≡Midas 逐值一致；材料非线性、独立阶段、时变、正装倒拆与阶段累计表仍边界 |
| 预拱度/施工线形控制、阶段安全验算 | P/N | 有 κ0 与制造线形辅助，但不是 Midas A4 全线形控制闭环 | P2 |
| 施工阶段结果图、阶段历史、重启动分析 | P/N | FEM 有阶段报告，缺 Midas 式交互结果表/重启动 | P2 |

### G07 PSC / 预应力工程前端

| Midas 功能 | FEM 状态 | 差距说明 | 建议 |
| --- | --- | --- | --- |
| 预应力损失计算 | Y/P | FEM 六项损失 JTG 3362 同源，640/640 守卫通过；边界是真实制造参数未接 | 保持并登记边界 |
| 钢束属性、钢束线形、批量钢束生成、Tendon Profile Converter | P（Midas TDNA/TDNT 数据口径 Converter） | **P1-5 已完成 Python 侧对象层**；§46 新增 `midas_tendon_profile.py`，真实 Midas `/db/TDNA` + `/db/TDNT` 本体回读 12/12 LIVE，2D Spline 可识别抛物线矢高并转 `TendonDef` 等效荷载候选。仍非 Midas 钢束属性库/PSC 向导；CURVE/ELEMENT/NODE 参考轴与 PSC 应力/伸长量验算仍 N | 保持 STRAIGHT 参考轴边界；张拉力 P 由调用方显式给；PSC 向导与验算另立 |
| PSC 箱梁桥向导、PSC 组合桥向导、钢束应力限值/伸长量检查 | N/P | **P1-5 信息性辅助表已出**：`psc_check_table` 取同批 Pe 算 σpe=Pe/Ap 与平均力弹性伸长量粗估；不做 Midas PSC 向导，也不构成规范合格判定 | P1/P2 |
| 预应力损失时变图、钢束布置图 | P | FEM 可输出沿程分布与钢束中心线采样辅助，但不是 Midas 图形/结果体系 | P2 |

**第 108 批（MCT 钢束 `*TDN-PROPERTY`/`*TDN-PROFILE`/`*TDN-PRESTRESS` 导入）**：
`mct_io._parse_mct_tendons()` 补齐非施工阶段 MCT 的直线内部钢束导入：区分旧版
13 列与 Civil NX 25 列（含 RM/FPK，兼容省略行尾默认）的 `*TDN-PROPERTY`，按
`AREA→m²`、`US/YS/FPK→Pa`、材料表取腱材 E；`*TDN-PROFILE` 支持 STRAIGHT 3D、
AXIS=X、零旋转、IP 平移与共线 SPLINE 点列，转 `TendonDef(POLYLINE)`；
`*TDN-PRESTRESS` 两端相等时按 STRESS/FORCE 换算恒定 P，并由 `Stage3D.prestress`
逐节点 PROFILE 进入真实 3D 求解，与静态荷载/温度共用单阶段。曲线/2D/ROUND、
非共线、旋转、典型束复制、脱粘、传递长度、固定切线、横桥向变化、两端不等/单端
张拉及 `*STAGE`+`*TDN-*` 均显式进入 losses，坏引用与非法数值进入 errors；MCT
回写仍显式 warning。案例 `t_beam_30m.mct` 还原 25 束（P=1,757,700 N/束），
`cases/verify_mct_tendon.py` 本机 **45/45** / 无内核 **40/40**；仍不含孔道摩阻、
锚固回缩/松弛沿程分布、注浆阶段、阶段张拉或 Midas 本体逐值复跑。

**第 109 批（MCT 直线钢束 `*TDN-PROPERTY`/`*TDN-PROFILE`/`*TDN-PRESTRESS` 导出往返）**：
`export_formats.to_canonical()` 新增 `tendons`、`loads.prestress` 与 `prestress_context`；
`mct_io._mct_tendon_export()` / `_mct_tendon_straight_export()` 对单阶段、无放张/重张
生命周期、`loss=1`/`loss_ref=0` 的直线 `TendonDef(POLYLINE)` + `Prestress3D` 写 25 列
`*TDN-PROPERTY`、共线 SPLINE `*TDN-PROFILE`、`FORCE/JACKING=BOTH` 的 `*TDN-PRESTRESS`，
声明 `PS` 工况/`PSG` 荷载组并处理重名冲突；canonical 无匹配腱材时补写仅被
`*TDN-PROPERTY` 引用的 MCT 材料。曲线/非共线、PROFILE/P 不一致、loss/loss_ref、生命周期、
多阶段、缺 TendonDef 或阶段束、缺单元均 warning 拒导；`export_all()` 对 ANSYS/Abaqus
不生成预应力显式告警。真实 FEM 3D 原模型与 MCT 往返模型位移/六分量差 0；本地
`t_beam_30m.mct` 25 束回读 P=1,757,700 N 全一致，预压上拱增量差 3e-8 m、轴力差 0。
新守卫 `cases/verify_mct_tendon_export.py` 本机 **27/27** / 无内核 **24/24**。
边界：仅单阶段直线内部钢束与恒定 FORCE 等效张拉，不含孔道摩阻/锚固回缩/松弛、
生命周期/阶段张拉或曲线束回写，不宣称 Midas 本体逐值复跑。

**第 110 批（MCT 支座强制位移 `*SPDISP` 导入导出）**：
`mct_io._parse_mct_spdisp()` 解析 `NODE_LIST, FLAG, Dx..Rz, GROUP`，校验节点、六位
FLAG 与六个有限位移；平动按长度单位换算、转动保持 rad；未在 `*CONSTRAINT` 出现的
指定 DOF 按 Midas 语义自动补刚性支承，与既有约束按值拆成连续同值 `Boundary3D.value`。
`mct_io._mct_rigid_boundaries()` 与 `write_mct_from_canonical()` 导出时保持全零边界
旧 `*CONSTRAINT` 逐行不变；某节点含任意非零位移时将其全部刚性自由度合并写一条
`*SPDISP`，避免重复约束；纯沉降模型声明 `*STLDCASE`/`*USE-STLD`。
`export_formats.to_canonical()` 不再把纯沉降模型误报为“无荷载”，并明示 ANSYS/Abaqus 按 `D/*Boundary`
写出边界位移。多强制位移工况、`*STAGE`+`*SPDISP`、`*LOCALAXIS`+`*SPDISP`、与
`*SPRING` 同自由度重叠均显式进入 losses，冲突重复进入 errors，完全相同可合并。
真实 FEM-Eigen 3D 悬臂端强制 `Uz=-0.005 m` 的端/中位移、端转角、固定端剪力与弯矩
均命中闭式解，原模型与 MCT 往返及 `CLOAD+SPDISP` 往返位移/六分量差为 0；新守卫
`cases/verify_mct_spdisp.py` 本机 **31/31** / 无内核 **27/27**。
边界：仅全局坐标、单荷载工况；不还原 `*LOCALAXIS` 局部方向、`*STAGE` 阶段强制位移/
支座组激活、弹性支承与同自由度强制位移组合、多强制位移工况或 Midas `SM-GROUP`/
`SMLDCASE` 支座沉降组，不宣称 Midas 本体逐值复跑。

**第 111 批（MCT `*STAGE` 施工阶段导出回写）**：
`export_formats._collect_stages()` 把阶段激活/钝化、增量节点/单元荷载、边界启停和
不支持特征原样带入 canonical `stages`；`mct_io._mct_stage_export()` 仅对多阶段线性
非时变可表达子集写 `*GROUP`（AE/DE）、`*BNDR-GROUP`/`*CONSTRAINT`、`*LOAD-GROUP`/
`*STLDCASE`/`*USE-STLD`/`*CONLOAD`/`*BEAMLOAD` 与 `*STAGE`（AELEM/DELEM、ABNDR/
DBNDR、ALOAD），每阶段增量荷载独立成组；单阶段模型保持旧静态导出不写 `*STAGE`。
卸荷、重力/自重、温度、龄期/徐变/CE 覆盖、新增支座、支座强制位移、预应力、非 BEAM
分布荷载、未激活节点荷载、同节点不同 DOF 启停、钝化后再激活单元或节点退出再接入
均显式回退静态单工况汇总并告警，不猜 Midas 持久荷载组重入语义。真实 FEM-Eigen 3D
两阶段线性叠加、边界启停（`u_p,u_p,2u_p`）、延迟激活/阶段单元荷载、单调钝化与综合
三阶段模型经 MCT 往返位移/六分量差均为 0；4 个第 104 批真实 MCT 阶段样例导入→
回写→再读逐阶段等价。新守卫 `cases/verify_mct_stage_export.py` 本机 **33/33** /
无内核 **26/26**；`verify_mct_io.py` **91/91** 已把阶段回读断言同步为真实 `*STAGE`
往返。边界：不还原 `*CPOSECT4CS` 组合截面形成、时变/非线性阶段、`*STAGE-CTRL`、
阶段卸荷/重力/温度/预应力、钝化后再激活或节点重入，不宣称 Midas 本体逐值复跑。

**第 112 批（MCT `*RIGIDLINK` 主从刚体约束导出回写）**：
`ConstraintEquation3D` 新增仅内存 `source` 元数据（`exclude=True`，不写 `.dat`/不进
JSON），`mct_io._parse_rigidlinks()` 为每条刚接生成的 `*CE` 记录主节点、规范化六位
DOF、从节点列表与组名。`export_formats._collect_rigid_links()` 只接受带
`mct_rigidlink` 来源的 CE，用当前节点坐标经 `rigid_link_equations()` 重算后逐项比对
系数/常数，一致才输出 `canonical.rigid_links`；改坐标、改/删 CE、来源不一致均拒绝
回写并告警，`*OFFSET`/`*ELASTICLINK RIGID`/一般 CE 不误判为刚接。
`write_mct_from_canonical()` 校验 `master/dof/slaves/group` 后写 `*RIGIDLINK`；
`export_all()`、ANSYS/Abaqus 文件明确不生成刚体主从约束。真实 FEM-Eigen 3D 悬臂+
1 m 刚臂闭式解 `u=-0.0191667 m`、`ry=0.003 rad`，MCT 往返位移/六分量差 0；修正第 97
批 KN,MM 夹具 E 量纲为 `200 kN/mm² = 2e11 Pa`。新守卫
`cases/verify_mct_rigidlink_export.py` 本机 **23/23** / 无内核 **20/20**；第 97 批导入
守卫 **13/13**、`*OFFSET` **9/9**、`*ELASTICLINK` **9/9** 保持通过。边界：仅 MCT
导入来源或显式同格式来源元数据、来源仅驻内存（JSON 序列化后丢失）；不回写大转动/
随动刚臂、`*OFFSET`、`*ELASTICLINK RIGID` 或一般 CE，不宣称 Midas 本体逐值复跑。

**第 113 批（MCT `*OFFSET` 梁端刚域/节点偏心导出回写）**：
`mct_io._parse_offsets()` 在改造后的 BEAM 端点与 6/12 条刚域 CE 上保留仅内存来源，
记录原始/偏移节点、GLOBAL 向量或 ELEMENT/LOCAL 标量、类型与组名；
`export_formats._collect_offsets()` 校验当前梁端点、原始/偏移节点坐标、标量/向量
一致性、CE 重算及偏移节点外部引用后输出 `beam_offsets`。`write_mct_from_canonical()`
移除偏移节点、还原原始梁端点并写 `*OFFSET`，与 `*FRAME-RLS` 共存；含刚域的多阶段
模型显式回退静态并告警。去标记、改坐标/端点/CE、删 CE、外部引用冲突及非法
canonical 均拒绝回写；ANSYS/Abaqus 与 `export_all()` 明示不生成刚域刚臂。真实
FEM-Eigen 3D 偏移悬臂 `-P(L-2)³/(3EI)=-0.0085333 m`、固定端 `My=8000 N·m`、
自由端≈0，MCT 往返位移/六分量差 0，KN,MM 同解。新守卫
`cases/verify_mct_offset_export.py` 本机 **33/33** / 无内核 **29/29**；
`cases/verify_mct_offset.py` **9/9**、`*RIGIDLINK` 导入 **13/13**/导出 **23/23**、
`*ELASTICLINK` **9/9**、`verify_mct_io.py` **91/91** 保持通过。边界：来源仅驻内存
（JSON 序列化后丢失），不支持大转动/随动刚域、与阶段/预应力叠加或 Midas 本体逐值复跑。

**第 114 批（MCT `*ELASTICLINK` GEN/RIGID 导出回写）**：
`mct_io._parse_elasticlinks()` 在生成的 SPRING/CE 上保留仅内存来源（iLINK/节点/
GEN-RIGID/6 位 R_SD/换算后刚度/DR/组名），`elastic_link_to_fem()` 与
`LinkTransfer.apply()` 透传。`export_formats._collect_elastic_links()` 逐自由度校验
SPRING/CE 与元数据一致后输出 `mct_elastic_links`，保留旧 `elastic_links` 聚合与未标记
普通弹簧的 `elastic_links_untagged`；改/删 SPRING 或 CE、元数据冲突拒写并告警。
`write_mct_from_canonical()` 按原 GEN/RIGID、R_SD、iLINK、DR、组名写 `*ELASTICLINK`，
支持混合 GEN、同一节点对多行、旧无 iLINK 自动补号与 KN,MM 往返；未标记 SPRING 仍走
旧聚合 GEN。ANSYS/Abaqus 与 `export_all()` 明示含刚性自由度 ELNK 不生成；
`*RIGIDLINK`/`*OFFSET` 的 CE 不误判为 ELNK。真实 FEM-Eigen 3D TRUSS+GEN 命中
`P/(EA/L+k)=2.5e-7 m`、RIGID ELNK 悬臂命中 `-PL³/(3EI)=-0.0166667 m` 且主从 6 DOF
相等，MCT 往返位移/六分量差 0。新守卫 `cases/verify_mct_elasticlink_export.py` 本机
**37/37** / 无内核 **34/34**；`verify_mct_elasticlink.py` **9/9**、`*RIGIDLINK` 导出
**23/23**、`*OFFSET` 导出 **33/33**、离散单元 **22/22**、`verify_mct_io.py` **91/91**
保持通过。边界：来源仅驻内存（JSON 序列化后丢失），TENS/COMP 非线性、非零 ANGLE、
bSHEAR=YES、多自由度耦合或 Midas 本体逐值复跑不在此范围。

**第 115 批（MCT `*ELASTICLINK TENS/COMP` 单向连接活动集与导出回写）**：
修正第 99/114 批“TENS/COMP 显式拒绝”的边界：真实 21 字段 TENS/COMP 行现按
单自由度正刚度、ANGLE=0、R_SD 全 NO、bSHEAR=NO、DRy=DRz=0 校验后，存入
`ModelSpec3D.mct_tenscomp_links`（仅内存，不写 `.dat`/JSON）；`solver_3d.solve()`
通过现有 `midas_tenscomp` 活动集迭代调用 `example_3d_grillage.exe`，TENS 只受拉、
COMP 只受压，结果记录迭代/激活连接/伸长量；与 `*STAGE`、多阶段、BEAM7 或索承
组合显式拒绝。`export_formats._collect_elastic_links()` 与
`write_mct_from_canonical()` 将有效 TENS/COMP 按原 iLINK、节点、6 位 R_SD、刚度、
DR、组名精确回写（支持与 GEN 混合、KN,MM→N,M）；ANSYS/Abaqus 明示不生成非线性
连接。真实 FEM 3D 闭式解：TENS +3000 → `0.0272727 m`、-3000 → `-0.3 m`，COMP
对称；GEN 背景弹簧 + TENS 并联受拉 `0.01875 m`、受压脱开 `-0.05 m`，MCT 往返
再解一致。新守卫 `cases/verify_mct_tenscomp.py` 本机 **31/31** / 无内核 CI **23/23**。
边界：单自由度、无刚性/剪切位置、小位移线性静力单工况、单阶段全激活梁格；不含
Midas 本体逐值对拍、多自由度/非线性阶段或 JSON 持久化。

### G08 非线性分析产品化

**§38 已补（2026-12-05，Python 侧口径层）**：`g08_nonlinear.py` 提供
P-Delta 闭式放大（`amp=3(tan a−a)/a³`，CB3D16 ANSYS 归档 41/41）、
λ₁→P/Pcr 联动控制（Euler 20.33138507 vs 内核 20.33138614）与阶段
荷载增量/累计 + 换顺序解析对照；不写 `.dat`、不改内核、不升 Y/P/N。
Midas 非线性 API/GUI 通道仍不可用，不宣称 FEM≡Midas；回退荷载控制、
φ 屈曲模态向量/图与规范判定仍为边界。

| Midas 功能 | FEM 状态 | 差距说明 | 建议 |
| --- | --- | --- | --- |
| 大位移/大变形、正装倒拆几何非线性 | P/Y | FEM 有共转、弧长、成桥态、稳定性全过程，多为 opt-in 且有 FEM/ANSYS 证据；**§50 已补 `/db/STCT` → `stage_nl` 控制口径转换 + FEM 真跑**，但 Midas 本体通道超时、结果表 SKIP，不宣称逐值等价 | 不把“Midas 未对拍”写成“功能没有”；若需 Midas 对拍，先恢复 API 通道 |
| 荷载顺序、非线性施工阶段回退荷载 | P | **§38 已补 Python 侧阶段增量/累计表与换顺序解析对照**（线性可交换、割线刚度退化下不可交换，`*STAGE_LOAD` 导出顺序已验证）；负荷载是普通反向荷载，**仍无 Midas 式回退/卸载控制**，换顺序非线性对照是解析示意非 FEM 真跑 | 保持边界；回退控制需新内核语义，不升格 |
| 屈曲分析控制、P-Delta 控制、屈曲模态结果表 | P | **§38 已补 P-Delta 闭式放大**（只依赖 P/Pcr，CB3D16 ANSYS 归档 41/41）与 **λ₁→P/Pcr 联动控制**（20 段悬臂柱 Euler vs 内核 <1e-4）；内核已有 λ/Pcr 表与稳定性路径，仍缺 φ 屈曲模态向量、模态图与规范判定 | 保持边界，不升格 |
| 当前 Midas API / GUI 对拍不可用 | 边界 | 最小 2 节点梁 `/doc/anal` 弹「遇到不适当的参数。」；CB3D14 `.mcb` 经 GUI「分析 → 运行分析」同样弹窗，降至 20 步/50 迭代后仍失败 | 保持边界，不伪装为通过；详见 `cases/midas_validation_report.md` §10.3 |

### G09 材料非线性与实体分析

| Midas 功能 | FEM 状态 | 差距说明 | 建议 |
| --- | --- | --- | --- |
| Tresca / von Mises / Mohr-Coulomb / Drucker-Prager | N/P | FEM 有材料非线性探针，不是产品化材料库 | P2 |
| 各向同性/随动硬化、纤维截面、非弹性铰 | N/P | 局部探针存在，未进入桥梁主链 | P2 |
| 实体/板壳材料非线性 | N | 需要板/实体单元基础 | P2，且需单独立项 |

### G10 七自由度梁结果链

| Midas 功能 | FEM 状态 | 差距说明 | 建议 |
| --- | --- | --- | --- |
| 7 DOF 梁、翘曲自由度、约束扭转、双力矩、翘曲正应力/剪应力 | P | **P0-3 已补** `beam7_results.py` 接通 FEM-Eigen 已有的 φ（第 7 DOF）与双力矩 B，进统一结果表/CSV/Markdown；Midas 只对 6DOF 共有子集做 126 项对拍。翘曲正应力/剪应力、T_sv/T_w 分解与 Midas A7 全量结果仍缺 | 已闭环已有结果；剩余项按边界登记，不虚报 FEM 已实现 |

### G11 设计规范验算与评级

| Midas 功能 | FEM 状态 | 差距说明 | 建议 |
| --- | --- | --- | --- |
| Steel / RC / PSC / Composite / SRC 设计 | P | FEM 有 JTG 截面应力/承载力辅助，3D 更强，但不是多规范完整设计模块 | P1/P2，取决于是否要做设计软件 |
| AASHTO / Eurocode / 中国规范等多规范 | N/P | FEM 主要按 JTG 口径 | 场景驱动 |
| P-M 相互作用、裂缝应力、配筋设计、优化设计 | P/N | 局部截面工具有，缺少 Midas GSD 那套设计结果体系 | P2 |
| 桥梁评级 Rating、AASHTO / CS454 | N | FEM 无评级模块 | P2 |

### G12 后处理与计算书

| Midas 功能 | FEM 状态 | 差距说明 | 建议 |
| --- | --- | --- | --- |
| 位移/内力/应力云图、动画、SFD/BMD、结果图与表 | Y（SFD/BMD 明细表 opt-in）/ Y | **P1-3 已完成**：`diagram_tables.py` 把已有单元端内力/包络整理成统一 SFD/BMD 表，2D/3D 同表进 HTML/DOCX/CSV/PDF；动画与 Midas 图形完整度仍 P | 保持边界；动画导出留 P2 |
| 动态计算书生成器 | Y（opt-in 重生成）/ Y | **P1-3 已完成**：`calcbook_regen.regenerate()` 用当前模型 + SolveResult 同源重生成四出口，模型 .dat 与结果指纹不一致时默认拒绝；不等于 Midas M3 全动态计算书 | 保持版本守卫；Midas M3 全动态仍 P |
| 影响线/影响面图、Moving Load Tracer | N/P | FEM 有数值影响线包络，缺交互式 Tracer 与影响面 | 与 G05 一起做 |
| 施工阶段历史图、索力调谐图、钢束损失图 | P/N | 有部分 CSV/报告，缺统一图形后处理 | P2 |

### G13 建模生态与自动化

| Midas 功能 | FEM 状态 | 差距说明 | 建议 |
| --- | --- | --- | --- |
| 桥梁建模助手（板桥/刚架/悬臂/顶推/PSC 等） | P | FEM 有自然语言与 6 桥型建造器，但工法向导数量少 | P1 |
| Rhino/Grasshopper、Dynamo、IFC/DWG/BIM 转分析模型 | P/N | FEM 有 DXF 断面读入，无 BIM/参数化设计生态 | P2 |
| Excel Add-in、Plugin Marketplace、批量设计/批量分析 | N/P | FEM 有 Python 脚本、守卫和 API 对拍器，无 Excel/插件生态 | P2 |
| Midas API 全量 DB 读写 | P | 本项目只消费了与对拍相关的端点；非“全 API 覆盖” | 按场景扩展 |

### G14 专项模块

| Midas 功能 | FEM 状态 | 差距说明 | 建议 |
| --- | --- | --- | --- |
| A4 施工线形控制、预拱度真实变形 | P | FEM 有 κ0/制造线形辅助，非完整闭环 | P2 |
| A5 调索、未知荷载系数优化 | P/Y（opt-in 目标传递 + 多目标闭环） | FEM 有目标索力优化与迭代；**§49** 已把 Midas PTNS+ULFC 的 TRUSS 等式目标转成 FEM 阶段目标索力，DB 本体 14/14 LIVE + FEM 真跑命中；**§51** 三目标一次调索闭环 8/8 LIVE，逐索残差 ≤1.39e-6。**§70 已确证（2026-12-14）**：Midas API 侧**没有优化通道**——ULF/ULFG/ULC/CC/CABLECONTROL/TUNE/TUNING/CAGEOPT 端点全 404，UNKNOWNLOADFACTOR/LOADFACTOR/CABLECONTROL/TUNINGRESULT 结果表报 `error creating utbl`（表类型不存在），ANAL/ANOPT/ANCTL/NLGEOM 也全 404（开不了几何非线性）；§49 所说的「PTNS+ULFC」只有 GUI 入口。故改为「Midas 当独立目标函数求值器」验候选排序：T* 17.05 MN·m 最小、T*×1.05 17.06、T*×0.95 27.21、基线 35.50、均匀索力 78.52（比基线还差 2.21 倍）。同索力两侧绝对值差 10.4%/19.5%，**不宣称 FEM≡Midas 优化结果** | 保持 P；目标函数/加权/符号、不等式约束、Midas 迭代调谐结果仍边界（API 侧不可达，只能 GUI） |
| A6 高级梁格法（Hambly/折面/空间网格） | P/N | FEM 有梁格/箱梁截面能力，缺 Midas 全套自动梁格建模助手 | P1/P2 |
| A8 轨道-结构相互作用 | N | 无轨道分析模块 | 场景驱动 |
| M5 钢束快速生成器 | P/N | 同 G07：P1-5 已有按跨/横向偏移批量生成几何；§46 只补 Midas TDNA/TDNT → `TendonDef` 数据口径 Converter（12/12 LIVE），仍无 Midas 钢束库与 PSC 向导 | 保持边界 |

### G15 求解器与工程化

| Midas 功能 | FEM 状态 | 差距说明 | 建议 |
| --- | --- | --- | --- |
| 64 位多核求解、大规模模型性能 | P | **P1-6 已完成 FEM 内部三档基准**：`performance_benchmark.py` 记录 414/1350/3738 DOF 的墙钟、子进程峰值 RSS、exe SHA256 与线程口径；不与 Midas 比性能 | 保持边界；多核可扩展性与 Midas 性能仍未知 |
| 批处理分析、重启、自动校验 | P | FEM 有 run_all/guard，但不是 Midas 式分析任务管理 | P2 |
| GUI 建模、结果交互、快捷键与工作流 | P | **P1-UI 已把 Streamlit 升级为自然语言 + 结构化高级输入 + 专业结果视图工作台**：新增温度/释放/动力/车辆/钢束/施工/性能 opt-in 页签、JSON/CSV 导入导出与分组结果表；仍无模型树、图上点选、钢束绘制、动画与快捷键，不等同 Midas GUI | 保持边界；CAD 式交互留 P2 |

## 4. 建议优先级

### P0：低风险、高价值，应优先补

1. **温度荷载接通（P0-1 已完成 2D，§30 补 3D 线性）**：2D 均匀经 Midas `/db/ETMP` 5 项 0 失败、梯度经 `/db/GTMP` 11/11 0 失败；3D 新增 opt-in 温度入口（alpha/h + 全局/单元温度段），闭式锚点 8/8 PASS、内核 CTest 7/7。Midas 3D 温度真跑未取得，不宣称 FEM≡Midas；JTG 非线性温度梯度仍 N。
2. **梁端释放 / 刚域 / 弹性连接 / 刚性连接（P0-2 已完成 2D 释放 + 3D 求解对等）**：2D 梁端释放已 FEM↔Midas `/db/FRLS` 对拍；三维 `BEAM` `*RELEASE` 线性静力/阶段已接通静力凝聚，第七十八批通过释放凝聚支持模态与线性屈曲及释放模型自动冲击；释放模型已接入 2D/3D 命名作用组合（释放端永久/各作用状态/组合包络零值审计与车道冲击因子回显），前处理入口含 `grillage3d`/ModelDoc `releases_json`（`cases/verify_beam_release.py` 本机 36/36 / 无内核 CI 28/28，闭式与独立静力及梁格真跑对拍），Midas payload 已补 3D 7 位 `/db/FRLS` 标志与同单元合并（`cases/verify_midas_links.py` 12/12），但 Midas API 当前不可用，尚未做 Midas `*FRAME-RLS` 本体逐值对拍，BEAM7/非线性/稳定路径等仍显式拒绝（模态/屈曲已支持）；§29 新增 opt-in `midas_link_transfer.py`，ELNK 刚度→`SPRING`、ELNK rigid/RIGD→`*CE`、OFFS→刚体 `*CE`，32/32 PASS；**§31 补 TENS/COMP 单向连接**（活动集 + FEM SPRING，23/23 PASS）。Midas 本体真跑未取得，不宣称 FEM≡Midas。非零连接角、多自由度耦合、大转动刚臂仍 N。
3. **七自由度梁结果闭环（P0-3 已完成）**：`beam7_results.py` 把 FEM-Eigen 已输出的 φ（第 7 DOF）与双力矩 B 接进统一结果表、CSV 与 Markdown；`midas_compare_beam7.py` 用纯弯曲悬臂梁完成 6DOF 共有子集 126 项 0 失败。翘曲正应力/剪应力、约束扭矩分解与 Midas A7 全量结果仍显式登记为边界。
4. **结果文件一致性守卫**：已完成；后续所有新增对拍都应有“报告汇总 + 原始结果 + JSON 明细”一致性守卫。

### P1：桥梁常用工程链

1. 反应谱与线性时程（**P1-1 已完成**：opt-in 模态后处理闭环；Midas 动力对拍、规范谱表、直接积分仍为边界）；
2. 完整移动荷载车辆列阵 / 影响面 / Tracer（**P1-2 已完成 MVP + §33/§34 opt-in**：1D 影响线 + 车队扫描 + Tracer，第四十七批补 `MVHL+MVLDtr → MovingLoadCase2D` 批量转换与 2D 接触长度工作台输入；二维影响面网格扫描 43/43 PASS；§34 板单元真算挠度影响面 20/20 PASS；§35 板弯矩 Mx/My 影响面 28/28 PASS；§36 Mxy/主弯矩/应力影响面 29/29 PASS；§37 弯矩组合设计值 39/39 PASS；§39 σ1/σ2 与 θp 轴方向包络 79/79 PASS；§40 Midas 本体板结果表主应力公式对拍 20/20 PASS（LIVE）；Midas 本体影响面真跑、API payload 与图形 Tracer 仍为边界）；
3. 施工阶段工法向导与组合截面阶段激活（**P1-4 MVP 已完成**：既有阶段序列已参数化出表；**§48 已补 Midas CSCS → separate-element 显式转换，DB 本体回读 15/15 + FEM 真跑，结果表 SKIP**；通用向导仍不自动推断，GENERAL/tapered/时变仍为边界）；
4. 钢束几何对象、批量生成、PSC 信息性辅助表（**P1-5 MVP 已完成**：3D `TendonDef` 与 `generate_tendons` 已出清单/采样/等效荷载候选/PSC 信息表；**§46 已补 Midas TDNA/TDNT Profile Converter 数据口径本体回读 12/12 LIVE**；Midas PSC 向导与规范应力/伸长量验算仍为边界）；
5. SFD/BMD、动画、动态计算书重生成（**P1-3 MVP 已完成**：统一 SFD/BMD 明细表 + 带指纹守卫的四出口重生成；动画导出与 Midas M3 全动态仍为边界）；
6. 大规模求解性能基准（**P1-6 已完成**：FEM 内部小/中/大三档绝对基准；不比 Midas 性能）。
7. Streamlit 工作台高级输入与专业结果视图（**P1-UI 已完成**：结构化输入 + JSON/CSV 归档 + 分组结果表；不是 Midas GUI 等价交互）。
8. 索力调整 / 未知荷载系数目标传递（**§49 已完成**：Midas PTNS+ULFC 的 TRUSS 等式力约束转 FEM `Stage3D.tensions`，DB 本体 14/14 LIVE + FEM 真跑 33/33 守卫；不反算 Midas 优化因子，迭代调索/时变仍边界）。
9. 非线性施工阶段控制口径（**§50 已完成**：Midas `/db/STCT` 的非线性/累积/时变字段转 FEM `stage_nl` 或 `grillage3d`，FEM 真跑 4/4 + 守卫 29/29；Midas 通道超时 SKIP，不宣称逐值等价，材料非线性/独立阶段/时变仍边界）。
10. 调索二期多目标闭环（**§51 已完成**：Midas 3 条 PTNS 基线 + 3 条 ULFC 目标 DB 本体回读，`midas_cable_tuning_closure.py` 一次写入 FEM 阶段、真跑、逐索残差表，DB LIVE 8/8 + 守卫 24/24；不是 Midas 未知荷载系数求解，不反算优化因子）。

**P1-5 已完成（2026-12-03，信息性辅助层）**：`tendon_geometry.py` 新增 3D
`TendonDef` / `TendonPoint3D`，支持抛物线与折线中心线采样、束长积分、按跨和
横向偏移批量生成；`prestress_kwargs()` 只把共线、首尾等高的抛物线束映射成
`Prestress3D` 候选，折线/变高/缺单元链显式拒绝。`result_3d.tables()` 在模型
显式给 `tendons` 时出钢束清单、线形采样、等效荷载候选与 PSC 信息表，
`report_3d.build_document()` 同步出章；默认空列表不写 `.dat`、不出表。
守卫 `cases/verify_tendon_geometry.py` 40/40，含解析锚点、负例、零污染与
结果表同源。§46 另补 `midas_tendon_profile.py`，只做 Midas `/db/TDNA`
+ `/db/TDNT` 数据口径转换（12/12 LIVE、离线守卫 18/18），不是 Midas PSC
向导或应力/伸长量规范验算；`Ap/fpk/Ep` 不进内核输入，σpe 与伸长量只作
信息性整理。

**P1-6 已完成（2026-12-03，FEM 内部基准）**：`performance_benchmark.py`
把既有 `build_box_grillage_3d` 的 `panel/n_lines` 固化为小/中/大三档
（414 / 1350 / 3738 自由度）。`scale_scan()` 只做 build + `to_dat()` 规模扫描，
CI 可跑且不调用 exe；显式 `--run` 才调用现有
`example_3d_grillage.exe`，记录墙钟、psutil 子进程峰值 RSS、Python
tracemalloc 峰值、CPU/线程环境变量与 exe SHA256，写独立 `out/` 子目录。
本机实测墙钟 `0.111 / 0.277 / 0.705 s`，峰值 RSS `8.5 / 10.2 / 16.1 MB`。
守卫 `cases/verify_performance_benchmark.py` 18/18。边界：只给绝对规模—耗时—
内存关系，不调用 Midas、不与 Midas 比性能，也不构成数值正确性或规范判定。

**P1-UI 已完成（2026-12-03，Streamlit 工作台）**：保留自然语言与基础参数面板，
新增 `workbench_config.py` / `ui_workbench.py` 作为结构化高级输入真源：
温度与梁端释放走已有 FEM 段；动力工况、车辆列阵、钢束几何、Midas-only
连接、施工预览与性能基准全部 opt-in，默认空配置不写 `.dat`。
界面提供表格编辑、CSV/JSON 导入导出、`diagram_tables` 开关和分组专业结果视图
（动力 / 车辆 / 钢束 PSC / SFD-BMD / 7DOF-预应力），可同源重生成四出口计算书。
`cases/verify_workbench_ui.py` 50/50，含零污染、字段互斥、CSV 解析、求解开关
签名与 UI 接线守卫。边界：无模型树、图上点选、钢束绘制、动画、快捷键与
Midas GUI 工作流，不替代 CAD 式前后处理界面。

### P2：完整商业软件替代才需要

1. 板/壳/实体单元与时变/材料非线性；
2. Pushover、动力弹塑性、纤维铰、隔震/阻尼装置库；
3. Steel/RC/PSC/Composite/SRC 多规范设计和桥梁评级；
4. BIM/IFC/DWG/Rhino/Grasshopper 生态；
5. Excel Add-in、插件市场、Midas GUI 级交互。

## 5. 对标纪律

1. **功能缺 ≠ 未验证**：D 类非线性算例多数已有 FEM↔ANSYS 或闭式解证据，只是当前 Midas API 通道不可用。
2. **可比子集 ≠ 整例通过**：κ0、车道荷载、预应力徐变只能报告可比量，不能说整例与 Midas 1:1 对拍。
3. **Midas 有 ≠ 必须做**：Midas 是商业软件全集；FEM 当前目标是桥梁有限元数值内核与前处理，不应盲目复制 GUI/插件/设计模块。
4. **P/N 不自动升格**：任何新增 opt-in 能力、探针通过或单一算例 PASS，都不自动把 `能力边界矩阵.md` 的 P 改 Y。
5. **每一项新对标先定义口径**：输入文件、单位、工况、输出表、容差、参考源和守卫必须固定，避免再次出现“看起来同名但实际不同荷载口径”的假失败或假通过。

## 6. 与已有报告的关系

- `cases/midas_validation_report.md`：记录已完成的 Midas 数值对拍证据和边界。
- `cases/ENGINEERING_STATUS.md`：记录工程化接入状态和 Y/P/N 纪律。
- `能力边界矩阵.md`：能力口径唯一可核对来源。
- 本文：只回答“对标 Midas 还缺什么功能”，不改写上述报告中的任何 PASS 或 P/N 结论。
## 7. 外部第三方 MCT 互导实测新增条目（2026-12-09）

§1~§6 的功能差距是拿 Midas **功能表**逐项对出来的。本节是另一条来源：
把 9 个 GitHub 上的**真实第三方 `.mct`** 直接喂给导入器（收集口径与清单见
`cases/midas_validation_report.md` §66.1）。旧版通过率 **0/9**，修完后 **8/9**。
过程中发现两类**功能**层面的差距（不是格式 bug），登记为 G16/G17；
第三类是本程序侧的格式适配，已收口，列在 §7.3 免得与功能差距混在一起。

> 本节新增条目**只登记状态，不升格 `能力边界矩阵.md` 的 Y/P/N**，也**不并入**
> §2 表里的 Midas PASS 计数。

### §7.1 G16 沿全局 Z 构件的局部轴约定（与 Midas 差 −90°）

| Midas 功能 | FEM 状态 | 差距说明 | 建议 |
| --- | --- | --- | --- |
| 梁单元截面绕杆轴转角（β / `ANGLE`） | P（只支持 `ANGLE=0` 的可表达子集） | 本程序梁局部轴由"全局 z 投影"唯一确定：`ex=(p2−p1)/L`；`ez=(0,0,1)`，若 `\|ex·ez\|>0.999` 改取 `(0,1,0)`；`ey=ez×ex`；`ez=ex×ey`。**退化情形（沿全局 Z）**取到 `局部 y∥全局 X`，而 Midas 取 `局部 z∥全局 X`（等价于绕杆轴 −90°）。实测 0.8×0.3 竖柱：X 向 Midas `1.001603e-02` / FEM `7.122510e-02`，Y 向严格互补，比值 `0.0128/0.0018=7.111`，**两侧各自都与 `PL³/3EI` 对得上** → 约定差而非算错。后果：从 Midas 导入的模型只要有竖向不等惯矩构件，位移就错数倍且**不报任何错** | 短期：导入侧默认**逐条告警**（量化到"最多差 IY/IZ 倍"），`read_mct(..., align_vertical_axes=True)` 提供 opt-in 对齐（复制实常数互换 IY/IZ，不动原截面）。中期：内核需要支持单元 beta 角才能真正表达任意朝向，属内核级特性，本轮未做 |

实测与守卫：`cases/_probe_sb_axis.py`（探针）、`verify_mct_io.py` §[11]（14 项）。

### §7.2 G17 分布荷载在阶段求解器里的通道

| Midas 功能 | FEM 状态 | 差距说明 | 建议 |
| --- | --- | --- | --- |
| 梁单元分布荷载 / 自重（`*BEAMLOAD` / `*SELFWEIGHT`）直接进分析 | P（3D 线性阶段内核原生 + 前处理折算） | **第 91 批已补 3D 线性施工阶段原生分布荷载**：FEM-Eigen `fem_3d.hpp` 新增 `*STAGE_ELEMENT_LOAD <阶段号> ELEM=<列表/区间> DIR=<GX/GY/GZ/LX/LY/LZ> Q1= Q2=` 与 `*STAGE_UNLOAD ELEM=`，线性正装经一致节点荷载（含 BEAM 端部释放凝聚）增量求解，`buildStageCumulative3D()` 保存 `elemLoadsAfter` 快照使线性倒拆可复现，`finalStageBucklingModel3D()` 同步累计/扣除；仅 BEAM/TRUSS/CABLE（BEAM7/离散拒绝），每阶段单元须已激活；非线性正装与非线性倒拆显式拒绝。顶层 `*ELEMENT_LOAD`/`*GRAVITY`/`*SELF_WEIGHT` 在含阶段模型仍拒绝，非阶段静力摘要输出在第 91 批时未改（已由第 96 批补齐）；**第 92 批已接入 BridgeStudio**：`StageElemLoad3D` / `Stage3D.elem_loads`、`StageUnload3D.elems`、`build_box_grillage_3d(stage_elem_loads=...)`、`ModelDoc.stage_elem_loads_json` 与命名组合 `base_stage_elem_loads`/`base_stage_unloads` 审计（`verify_stage_elem_load.py` 10/10、`verify_staged_action_combinations.py` 65/65），`mct_load_transfer.py` 折算仍可用。**第 104 批已补 MCT `*STAGE` 导入**：`_build_mct_stages()` 将 `AELEM/DELEM` 结构组、`ABNDR/DBNDR` 边界组、`ALOAD/DLOAD` 荷载组展开为 `Stage3D` 增量；`*SELFWEIGHT` 按 ρ·A·g 转 `*STAGE_ELEMENT_LOAD` 并支持组级反号卸荷，`BEAMLOAD` 单位改为 `force/length`（N,MM 的 N/mm 正确换算为 N/m）；组合截面/阶段控制/ORIGINAL/REDIST/STEP 显式进 losses。FEM `test_3d` 257/257、`test_3d_nl` 136/136、键位对拍 45/45（第 91/92 批基线）。**第 94 批已补 3D 线性阶段重力/自重**：FEM `*STAGE_GRAVITY <阶段> GX= GY= GZ=` 与 `*STAGE_SELF_WEIGHT <阶段> ELEM=<ALL|列表> RULE=<RHO|MASS> VALUE=`，重力自声明阶段起延续，自动密度自重按单元首次计重一次，显式自重按阶段增量叠加；`gravityLoads` 进入线性正装、`StageResult3D`/`buildStageCumulative3D()` 倒拆与 `finalStageBucklingModel3D()` 屈曲参考荷载；同时修复 `StageResult3D` 携带 `elemLoads`/`gravityLoads` 使成桥/阶段杆端内力扣固端力。非线性正装/倒拆显式拒绝。BridgeStudio 接入 `StageGravity3D`/`StageSelfWeight3D`、`grillage_3d`/`ModelDoc` 控件与 `base_stage_gravity`/`base_stage_self_weights` 审计；FEM `test_3d` 270/270、`test_3d_nl` 138/138、键位对拍 45/45；`verify_stage_gravity.py` 16/16、`verify_staged_action_combinations.py` 68/68、组合报告 20/20。**第 95 批已补 3D 线性阶段均匀/逐单元温度**：FEM `*STAGE_TEMPERATURE <阶段> DT=` 与 `*STAGE_ELEMENT_TEMPERATURE <阶段> ELEM= KIND=UNIFORM/GRADIENT DT=` 按本阶段已激活单元增量施加，`StageResult3D` 携带 `uniformTemp`/`elemTemps` 使杆端内力回扣热固端力（非 BEAM 包络同步扣热应变）；非线性正装/倒拆显式拒绝，线性倒拆拒绝阶段温度；BridgeStudio 接入 `StageElemTemp3D`、`Stage3D.uniform_temperature/element_temperatures`、`grillage_3d`/`ModelDoc` 控件、命名组合 `base_stage_temperatures` 审计与报告/UI；FEM `test_3d` 280/280、`test_3d_nl` 140/140、键位对拍 45/45、`verify_stage_temperature.py` 17/17、`verify_staged_action_combinations.py` 70/70、组合报告 21/21；**第 96 批已补无 `*STAGE` 非阶段静力主链输出**：FEM-Eigen `solveModel3DStages()` 对无阶段模型静态回退 `solveModel3D()` 并包装为单阶段 `StageResult3D`，`example_3d_grillage` / BridgeStudio `solver_3d.solve()` 正常产出成桥位移、六分量杆端力、阶段/梁包络与活载结果（与等价阶段模型 `beam_diff=0`/`disp_diff=0`）；`model_spec_3d.validate_model_3d()` 与 `to_dat()` 以 `LOAD3D_STAGE_REJECT` 对含阶段模型混用顶层分布/重力/自重做同口径预检拒绝。FEM `test_3d` **285/285**、`test_3d_nl` **140/140**；BridgeStudio 新增 `cases/verify_nonstage_static_3d.py` 本机 **7/7** / 无内核 **2/2**，`verify_truss_dual_load.py` 10/10、能力矩阵 **433/433**、键位 **45/45** 保持通过 **第 106 批已补 MCT *BEAMLOAD 导出与阶段分布荷载/卸荷汇总**：`export_formats._collect_element_loads()` 按内核语义展开 `ElemLoad3D` 区间、累加 `Stage3D.elem_loads`，先处理 `StageUnload3D` 节点/单元卸荷，节点力也同步清累计值；canonical `loads.element_loads` → MCT `*LOAD-GROUP`/`*STLDCASE`/`*BEAMLOAD UNILOAD`（全局/局部方向与梯形 q1/q2）。非阶段 MCT 导入保留 `StageElemLoad3D`/`StageGravity3D` 原生上下文，不再折算成等效节点力，杆端内力可正确扣固端力；阶段重力/自重、非 BEAM 分布荷载、ANSYS/Abaqus 未导出均显式告警；`cases/verify_mct_beamload_export.py` 本机 **18/18** / 无内核 **13/13**（含带 MY 释放梁的 BEAMLOAD 位移/六分量 0 差异往返） | 静态导出已保留累计分布荷载；完整 *STAGE 序列回写与带释放梁原生固端力回读另立 |

### §7.3 本程序侧已收口的五类真实写法差异（不是功能差距）

| # | 第三方写法 | 旧版行为 | 现状 |
| --- | --- | --- | --- |
| 1 | 规范库材料 `CONC, JTG04(RC), C50`（不给 `ELAST`） | 跳过材料 → 全部单元失效 | 已内置 JTG04/GB 标号 E 表，C50 的 3.45e10 Pa 有独立互证 |
| 2 | 库截面 `DBUSER` + `SHAPE=SB` | 报"不查库"整例拒绝 | 已按 `SB(H,B)` 闭式反算 A/Iy/Iz/J（参数顺序经物理标定确证，非猜测） |
| 3 | `*SECT-PSCVALUE` 显式给 A/Asy/Asz/Ixx/Iyy/Izz | 整段丢弃 | 已解析（本来就不需要查库） |
| 4 | `*CONSTRAINT` 首字段是多节点列表 | `int()` 失败后**静默丢弃全部约束** | 已按多节点展开 |
| 5 | `*STRUCTYPE` 新旧两版字段位置 | 把 `iSMAS=1` 当重力 → 密度放大 9.8 倍、不报错 | 已改为按量级扫描识别重力加速度 |

### §7.4 对拍口径与边界

* 目前只有 `frame_a.mct` 完成**逐值**对拍（位移 ≤4.2e-6 相对偏差，残差全在
  6~7 位有效数字的末位舍入里）；其余 7 个模型是"**能导入、能求解**"，不是"已验证"。
* Midas 侧施加的是本程序折算出的**等效节点力**（`/db/CNLD`），不是 `/db/BMLD`：
  该端点的 JSON schema 在所有已知字段组合下都返 `Wrong Field`，无法确认。
  因此**不主张**「Midas 梁荷载 ≡ FEM 折算」。
* 轴系对齐模式下矩形截面的 H/B 在 FEM 里换了方向：**位移与杆端力可对拍，
  应力方向不可**。
* 本轮新发现的 5 个 Midas API 静默陷阱（`/db/UNIT` 不生效、7 位约束串、
  `/db/MATL` 不收库材料、单会话 6~7 个文档后结果表停摆、`/db/BMLD` 不通）
  记在 `cases/midas_validation_report.md` §66.6，供后续所有 Midas 真跑脚本复用。

### §7.5 G18/G19 立面约定差与 3D 内核的 Z-up 硬编码（2026-12-10）

G16（§7.1）说的是**沿全局 Z 构件的局部轴**相差 −90°。这一节是另一层、
更靠上游的问题：**整个模型站在哪个立面上**。两者同源（都源自"局部轴由全局 z
投影决定"），但影响面完全不同，必须分开登记。

#### G18 立面约定：本程序 2D 桥型族 XY（Y 竖向），Midas 与 3D 通道 XZ（Z 竖向）

| Midas 功能 | FEM 状态 | 差距说明 | 建议 |
| --- | --- | --- | --- |
| 模型整体坐标系（XZ 立面、Z 竖向） | P（仅 3D 通道可直接对应） | 本程序**并存两套立面**：2D 桥型族（`BridgeSpec` → APDL / FEM-Eigen 2D）在 **XY** 立面、重力 **−Y**（`ansys_bridge.py`：`SFBEAM` 正 q 产生 −Y）；3D 通道（`ModelSpec3D` / `mct_io`）与 Midas 同为 **XZ**、重力 −Z（`model_spec_3d.py:17`）。两者差一个绕全局 X 轴 −90° 的旋转 `(x,y,z)→(x,z,−y)`。直接互换而不变换，得到的是**躺倒的桥**：跨径仍在 X 向、桥面立到 Y 向、竖向荷载变横向，而位移云图看不出来 | 短期：`plane_convention.rotate_to_plane(model, to='XY'\|'XZ')` 做可逆变换（节点/荷载分量/约束自由度/全局向单元荷载/重力；**截面实常数不动**，刚体旋转）；局部向单元荷载显式拒绝。守卫 `cases/verify_plane_convention.py` 35/35。中期：给 2D 桥型族补 `.mct` 出口（目前只有 ANSYS APDL 通道） |

#### G19 3D 内核把 Z 当竖向是硬编码的

| Midas 功能 | FEM 状态 | 差距说明 | 建议 |
| --- | --- | --- | --- |
| 任意立面建模（独立于全局竖轴） | N（3D 内核只接受 XZ 立面） | `beam3DTransformation` 的参考向量硬编码 `ez=(0,0,1)`（沿 Z 时退化取 `(0,1,0)`），"局部 z"永远贴全局 Z。把模型转成 Y-up 再喂 3D 内核，竖向荷载会落到**局部 y**、改用 `IZ` → 矩形截面竖向挠度整体差 `IY/IZ` 倍（0.3×0.4 实测 **2.250000**，静默无报错）。守卫 `verify_plane_convention.py` 第 [6] 组把这个倍数钉成判据 | 保持"3D 通道只用 XZ 立面"；`plane_convention.warn_if_not_xz(model)` 作为送进 `solver_3d` 前的入口检查。根治需内核支持单元 beta 角 / 可配置参考向量，属内核改动 |

> G16、G19 同源：**内核的局部轴完全由"全局 z"这一个参考决定**，既造成竖向构件的
> −90° 约定差，也造成 Y-up 模型用错惯矩。解决一个不等于解决另一个：
> 互换 IY/IZ（G16 的 opt-in 对齐）只对"沿 Z 的构件"有效，对"整体 Y-up 的模型"
> 完全无效。

#### 附：本轮在 Midas API 侧新撞到的两个"写不进去"

| # | 端点 | 现象 | 处置 |
| --- | --- | --- | --- |
| 1 | `/db/CNLD` | 同一节点拆成多条 `ITEMS`、每条只填一个分量 → 「荷载值输入有错误」，**逐条静默失败**。`frame_a`（每节点 1~2 分量）侥幸通过，`g11zero`（99 分量 / 33 节点）失败 29/33 条 → 位移全 0、判据只报「相对偏差 1.0」 | 按节点合并成一条 ITEMS、6 分量齐全 |
| 2 | `/db/SECT` | 数值截面（`SECTTYPE` = `VALUE`/`VAL`/`USER`，`SHAPE` = `VALUE`/`VAL`/`NONE`，`vSIZE` 6 或 10 位）**全部不可写**：`VALUE` 报「截面形状错误或程序不支持」，其他报 `Wrong Field` | 矩形走 `DBUSER + SHAPE=SB`；非矩形（T/CFST/组合）改走 `.mct` 导入，只能验到"能求解" |

这两条**不是**本程序的功能差距，是 Midas API 的限制，记在这里是为了让后面写
真跑脚本的人不再重复试探（完整清单见 `cases/midas_validation_report.md` §66.6 与 §67.4）。

> **补（2026-12-10 晚）**：上表第 2 行的探针范围后来扩大到 18 种组合
> （`cases/_probe_sect_psc.py`），结论要修一句：`SECTTYPE ∈ {PSC, COMPOSITE}` 与
> `DBUSER + SHAPE ∈ {PSC, T, VALUE, NUM, USER}` 报的是**「截面尺寸输入有错误」**
> 而不是 `Wrong Field` —— **类型名/形状码是被 schema 接受的，只是 `vSIZE` 的尺寸
> 序列未知**。另外 `vSIZE` 必须**正好 8 位**（6 位/10 位都报同一句），且 `SECT_I`
> 必须嵌在 `SECT_BEFORE` 内部。详见 §7.7。

### §7.6 G20/G21 刚性连接与梁端释放（2026-12-10 晚新增）

这两个是**真正的功能差距**（Midas 有、本程序没有），而且本轮对拍量化了后果：
缺了它们，两侧模型会在**不报任何错**的情况下解出不同结果。

#### G20 刚性连接（`*RIGIDLINK`）

| Midas 功能 | FEM 状态 | 差距说明 | 建议 |
| --- | --- | --- | --- |
| 刚性连接 / 主从节点（`*RIGIDLINK`，一主多从） | P（3D 经 `*CE` 罚函数；MCT 导入/导出往返已接通，Midas 本体未复验） | **第 97 批已补 3D 刚体主从约束与 MCT 导入**：FEM-Eigen/AI 侧 `midas_link_transfer.rigid_link_equations()` 按 Midas 刚体关系 `u_s = u_m + θ×r`、`θ_s = θ_m` 将选中的 DOF 转为罚函数 `*CE`，同时选平动与转动时必须使用按 `*UNIT` 换算后的米制节点坐标（仅选单向平动可退化为等自由度）；`rigid_link_to_fem()` 再批量转换 `/db/RIGD`。`mct_io._parse_rigidlinks()` 解析 `*RIGIDLINK` 的六位 DOF 编码与 `S-NODE LIST`（支持 `1to5`、`7to33`），将其从 losses 移入已消费段，并在模型构建后写入 `ModelSpec3D.ces`；`g11zero.mct` 的平面刚接 `110001`（DX/DY/RZ）生成 96 条 `*CE`、不再报“刚性连接未还原”。同时修复 `model_spec_3d.validate_model_3d()`：`edof>3` 的离散占位节点也按 6 DOF 校验，与内核 `buildDofMap3D()` 同口径。历史背景：`g11zero.mct` 把 32 个节点刚接于节点 6（`*RIGIDLINK` 是当时 12 条 losses 里唯一的结构性项）；早期本程序既不能表达从属节点位移 = 主节点位移 + 角速度×力臂，也没有约束方程通道，本轮由 `*CE` 补齐。新增守卫 `cases/verify_mct_rigidlink.py` 本机 **13/13** / 无内核 **11/11**：覆盖 XY 平面刚接与全 3D 刚接符号、单位换算、非法输入 errors、无刚接零污染，并用真实内核悬臂末端刚臂闭式解验证主节点位移/转角与从节点刚体位移。边界：小位移线性罚函数刚接；MCT 导入→导出来源元数据回写已接通（第 112 批），任意 CE/刚域不误判；大转动/随动刚臂另立；Midas API 当前不可用，`g11zero` 未做本体逐值复跑，不宣称 FEM≡Midas。**第 112 批已补 MCT 导出回写**：`ConstraintEquation3D.source` 仅内存保存 `*RIGIDLINK` 来源（不写 `.dat`/JSON）；`export_formats._collect_rigid_links()` 用当前节点坐标重算 CE 校验一致后输出 `canonical.rigid_links`，`mct_io.write_mct_from_canonical()` 写回 `*RIGIDLINK`；改坐标/改删 CE/非法条目拒写并告警，`*OFFSET`/`*ELASTICLINK RIGID`/一般 CE 不误判；`verify_mct_rigidlink_export.py` 本机 23/23、无内核 20/20（§86），真实 FEM 3D 悬臂+刚臂往返差 0；仍不宣称 Midas 本体逐值复跑 | Midas API 恢复后补 `g11zero`/自建刚臂模型本体逐值对拍；大转动/随动刚臂另立 |

#### G21 梁端释放（`*FRAME-RLS`）

| Midas 功能 | FEM 状态 | 差距说明 | 建议 |
| --- | --- | --- | --- |
| 梁端铰接释放（`*FRAME-RLS`，按单元端部释放指定自由度） | P（3D 静力/阶段/模态/屈曲与 MCT 导入已接通；Midas 本体 3D 对拍未做） | **第 98 批已补 MCT 导入**：`mct_io._parse_frame_releases()` 解析 `*FRAME-RLS` 两行记录（`ELEM_LIST, FLAG-i...` / `FLAG-j...`），六位旗标按局部 `N/VY/VZ/T/MY/MZ` 映射为 `Release3D` 并写 `*RELEASE`；支持 `1to5` 元素列表、重复声明按自由度并集合并；部分刚接非零数值、非法旗标、未知/非 BEAM 单元与奇数行显式进入 errors，`*FRAME-RLS` 从 losses 移入已消费段。`frame_b.mct` 的 3J/4I MY 铰转为 2 条释放，实跑释放端 My=0。此前 `frame_b.mct` 有 4 行 `*FRAME-RLS`。FEM-Eigen 已为三维 `BEAM` 实现 `*RELEASE` 静力凝聚（N/VY/VZ/T/MY/MZ，释放端内力 0，分布/自重/温度/曲率/收缩初应变同凝聚；内铰零刚度转角自动约束）；`ModelSpec3D.Release3D` + `grillage3d`/ModelDoc `releases_json` 可导出 FEM `.dat`，模态/屈曲通过释放变换 CᵀFC 凝聚刚度、Guyan 一致质量与几何刚度（第七十八批）；释放模型车道活载留空或 `IMPACT=1.0` 时按释放模态基频自动求冲击，非 1.0 可显式覆盖，均可出内力与完整状态包络；释放模型已进入 2D/3D 命名作用组合（第七十九批，释放端归零审计与自动冲击因子回显）。`beam_release_payload` 已补 3D `/db/FRLS` 7 位标志与同单元两端合并（离线守卫），但 Midas API 当前返回 `client does not exist`，未做本体逐值对拍；BEAM7/非线性/稳定路径/索力优化及部分刚接/半刚接仍不支持。新增 `cases/verify_mct_frame_release.py` 本机 **10/10** / 无内核 **7/7**。**第 101 批已补 MCT `*OFFSET` 梁端刚域/节点偏心导入**：`mct_io._parse_offsets()` 将 GLOBAL 六分量与 ELEMENT/LOCAL 标量偏移转为偏移端新节点 + 主从刚体 `*CE`，BEAM 端点改接偏移点、原节点保留荷载/支座，梁长按 `L=L0-RGDi-RGDj` 调整；TRUSS/CABLE、负偏移、零/负长度、未知单元、坏类型与冲突重复定义显式拒绝；`cases/verify_mct_offset.py` 本机 **9/9** / 无内核 **7/7**。**第 103 批补 MCT 导出往返**：`to_canonical()` 将弹性支承与释放从硬约束分离为 `spring_boundaries`/`releases`，`write_mct_from_canonical()` 写出 `*SPRING LINEAR` 与两行 `*FRAME-RLS` 并可回读；ANSYS/Abaqus 不再把弹性支承误写成硬约束，`export_all()` 明示未导出边界；`cases/verify_mct_export_support_release.py` 本机 **8/8** / 无内核 **6/6**。**第 113 批已补 MCT `*OFFSET` 导出回写**：导入在改造后的 BEAM 端点与 6/12 条刚域 CE 上保留仅内存来源（原始/偏移节点、GLOBAL 向量/ELEMENT 标量、类型、组名）；`export_formats._collect_offsets()` 校验端点、节点坐标、标量/向量、CE 与外部引用后输出 `beam_offsets`，`write_mct_from_canonical()` 还原原始节点/梁端点并写 `*OFFSET`，与 `*FRAME-RLS` 可共存；改坐标/端点/CE、外部引用冲突或非法 canonical 拒写并告警；`verify_mct_offset_export.py` 本机 33/33、无内核 29/29（§87），真实 FEM 3D 偏移悬臂闭式解与 MCT 往返差 0；仍不宣称 Midas 本体逐值复跑 | Midas API 恢复后补 3D `*FRAME-RLS` 本体逐值对拍；部分刚接/半刚接、非线性/稳定路径释放另立；OFFSET 已支持导入→导出往返（第 113 批）；`losses` 须如实说明边界 |

### §7.7 对拍范围的判定法：等价子集（方法论，可复用）

本轮踩到一个判断错误，值得固化：`g11zero`/`frame_b` 一度被排除在"对拍范围"外，
理由写的是"文件里有本程序不支持的段"。**这个理由不成立**。

正确判据不是"文件里有没有不支持的段"，而是**两侧实际装配出来的方程组是否相同**：

1. 读 `imp.losses`，把未还原项分成**结构性**（改变刚度/约束/荷载分布）与
   **非结构性**（移动荷载、绘图、钢束标注、分组管理、配色）；
2. 结构性项逐个问：`build_midas` 是否**也主动省略**了同一项？
   * **两侧都省略** → **等价子集，可对拍**。`*RIGIDLINK`（`g11zero`）与
     `*FRAME-RLS`（`frame_b`）的原实测均属这种情况：`ModelSpec3D` 当时没有承载
     它们的字段，`build_midas` 也不会写 `/db/RIGIDLINK` / `/db/FRAME-RLS`。
     第七十五批起 `ModelSpec3D.releases` 已能表达三维 FEM `*RELEASE`，
     `midas_links.beam_release_payload` 也已能生成 3D `/db/FRLS` payload，但
     `frame_b` 的既有实测仍未把三维释放写入 Midas 重算，所以仍必须按
     "去掉释放后的等价子集"解读，不能写成 Midas 原始模型逐值通过；
   * **只省略一侧** → 不等价，才是真排除；
3. 结论必须写明"验证的是去掉 X 后的子集，不是原始模型"——否则会把"子集对拍通过"
   误读成"Midas 刚性连接/梁端释放行为已验证"。

按这个方法，逐值对拍从 **1 个模型（`frame_a`）扩到 3 个**
（`frame_a` 4.171e-06 / `frame_b` 1.204e-06 / `g11zero` 3.190e-06，自由度 30/30/198，
6 个分量全覆盖，转动更准一个量级）。明细见 `cases/midas_validation_report.md` §68。

仍不可对拍的 5 个，原因各不相同，都已确认：

| 模型 | 不可对拍的原因 | 性质 |
| --- | --- | --- |
| `t_composite` / `t_beam_30m` / `cfst_2span_A` / `cfst_2span_B` | 非矩形截面（T 梁/CFST/组合），Midas API 侧无法重建等价截面（§7.5 补充） | **工具限制**，不是能力差距 |
| `beam_bridge` | 原始文件只约束平动，本身是机构 | 文件本身不可解 |
| `suspension_demo` | 无 `MATERIAL`/`SECTION` 段（几何生成器产物） | 文件本身不完整 |

> **2026-12-22 第 97 批更新**：`g11zero.mct` 的 `*RIGIDLINK` 现已由
> `mct_io._parse_rigidlinks()` 转为 `*CE`（含 `θ×r` 力臂），`*RIGIDLINK` 不再
> 出现在 losses。上面 §68 的三个逐值数字仍对应“去掉刚性连接后的等价子集”；
> FEM 新解（本地存档模型 max|displacement|=0.30453 m）尚无 Midas 本体刚接重算
> 作为对拍证据，不能把两者混写为 Midas 刚接逐值 PASS。

> **2026-12-22 第 98 批更新**：`frame_b.mct` 的 `*FRAME-RLS` 现由
> `mct_io._parse_frame_releases()` 转为 `*RELEASE`（3 J MY、4 I MY），该段不再
> 出现在 losses。§68 的 `frame_b` 偏差 1.204e-06 仍是无梁端释放等价子集；
> FEM 释放模型（本地存档实跑释放端 My=0、max|displacement|=0.00570125 m）
> 尚无 Midas 本体 `*FRAME-RLS` 重算作对拍，不能写成原始 `frame_b` 逐值 PASS。

### §7.8 G22 索单元"只受拉"行为（2026-12-10 下午新增）

#### G22 索/桁架的受压退出（`TENSTR`）未实现，也未验证

| Midas 功能 | FEM 状态 | 差距说明 | 建议 |
| --- | --- | --- | --- |
| 只受拉单元 `TENSTR`（索/吊杆）：受拉才提供刚度，受压即退出并按非线性重分配 | N（线性内核把 `CABLE` **当 TRUSS 处理且可压**） | `solver_3d.py` 对含 `CABLE` 的模型显式告警"线性内核把它们当 TRUSS 处理（可压）"。后果是：**索一旦受压**，本程序会给出负轴力并继续提供刚度，而 Midas 会让该索退出、把荷载重分配给它旁边的构件 → 两者位移可差一个量级，且本程序**不报错** | 短期：把告警升级为"含 CABLE 的模型，受压区结果不可信"的显式结论（本轮已能在报告里写明，但告警文本仍是提醒级）。中期：内核支持只受拉（迭代去激活 / 单边约束），属内核改动 |

**本轮没有验证这一项，而且是刻意回避的**：`cases/midas_verify_cable.py` 的 C1/C2/C3
三个算例全部布置成**受拉**（C2 的固定点 z=10、吊点 z=4，向下加载使索受拉；
C3 的索力 112578.7 全为正），所以对拍口径是"受拉线性状态"，**不含受压退出**。

**为什么不直接对拍 `TENSTR`**：Midas 的 API 侧写不进去 ——
`/db/ELEM` 的 `TYPE: "TENSTR"` 返「[错误] 发现错误，将数据 单元 输入给了单元号 1」，
**不是 `Wrong Field`**（说明名字被接受、缺字段）；补 `EXVAL`/`L0`/`LTYPE`/`TENS`/
`INIT_TENS` 全部无效（`cases/_probe_midas_tensr.py`）。`TRUSS` 可写可解
（同探针基准用例吻合到 2.5e-08），故本轮用 `CABLE→TRUSS` 映射做**口径对等**的验证。

> **注意区分两类"不行"**：`TENSTR` 写不进去是**工具限制**（Midas API 的 schema 不可知），
> 而"本程序不支持只受拉"是**能力差距**。前者换个通道（`.mct` 导入 + GUI 手工分析）
> 或许能绕开；后者只能改内核。不要把二者混为一谈。

**验证这一项所需的前置条件**：① Midas 侧能执行分析（当前环境失效，见
`cases/midas_validation_report.md` §69.3）；② 找到能写入 `TENSTR` 的 payload，
或改走 `.mct` 导入；③ 设计一个**明确含受压索**的算例（例如把 C2 的吊点改到固定点
上方，向下加载使索受压），观察两侧是否出现"一侧有负轴力、一侧该索退出"的分岔。

#### 2026-12-25 更新：线性三维 CABLE 只受拉（opt-in）已实现，Midas 逐值对拍仍未闭环

- **能力变化**：`ModelSpec3D.cable_tension_only=True` 导出 `*CABLE_TENSION_ONLY
  [MAX_ITER=...] [TOL=...]`；FEM-Eigen 线性三维内核 `solveModel3D()` 在每次解出
  位移后按 `cableAxialForce3D()` 检查激活 CABLE 轴力（拉为正），受压者从刚度、
  等效荷载与初应变中退出并重解，单调删刚度直到无受压索，诊断输出 `tension_only /
  rounds / deactivated / min_active_n`。默认 `False`，全部既有 `.dat`/结果逐位不变。
  守卫：`test_cable_tension_only.cpp`（CTest `cable_tension_only_active_set_3d`）
  与 `cases/verify_cable_tension_only.py`（三索汇交算例，受压索退出后水平位移翻倍）。
- **显式拒绝与路由**：带垂度 `W=`、无应力索长 `L0=`、`*STAGE`、`cable_bridge`
  或无 CABLE 单元时拒绝并指向 `cable_stayed` 共转列式内核；线性只受拉路径**不含**
  垂度 / Ernst 等效模量 / 几何非线性，不替代成桥态只受拉 + 垂度链。
- **仍然未闭环（不升格）**：`/db/ELEM` 的 `TENSTR` 写入仍受 Midas API schema 限制，
  故**没有与 Midas 只受拉索的逐值对拍**；上一段「G22 未验证」的结论就对拍而言
  依然成立，只是「本程序线性内核不能只受拉」这一半已由 opt-in 通道补齐。

### §7.9 地震等效静力物理通道与 Midas 抗震对拍（2026-12-25 新增）

- **已实现（3D opt-in）**：`*SEISMIC_EQUIV` 让内核模态段追加 `Q` 行输出
  `Mφ`（6 自由度），`seismic_combination.py` 按 `p=ω²q·Mφ` 构造等效静力恢复力
  送入 3D 六分量完整状态组合，按 JTG/T 2231-01—2020 §3.6/§5.1.3 做三向
  SRSS 与永久+地震（系数 1.0、不计汽车活载、支座连接验算可计 50% 均匀温度）。
  守卫 `test_seismic_equiv.cpp`（CTest `seismic_equivalent_inertia_3d`）与
  `cases/verify_seismic_combination.py` **29/29**。
- **仍未对拍（不升格）**：未与 Midas 反应谱工况 / 地震荷载组合做逐值对拍；
  本通道不含设计反应谱表查询、E1/E2 重要性系数、γ_RE、支座/墩柱延性与
  能力保护、多点激励/行波/SSI/动水压力，**不能替代施工图抗震设计或 Midas
  抗震计算书**。
- **2026-12-26 补充（第 205 条）**：`midas_dynamic_transfer.py` 已按官方
  schema 补 `/db/SPFC` + `/db/SPLC` 的 payload 构造/回读契约层（离线守卫
  `cases/verify_midas_spectrum_payload.py` **38/38**）；在线入口
  `cases/verify_midas_response_spectrum_live.py` 在 Midas 已连接下完成
  SPFC/SPLC DB 回读一致，但写入 `/db/EIGV` 后 `/doc/anal` 无反应谱结果
  （或返回 `Analysis is not allowed.`），如实登记 `BLOCKED_BY_MIDAS_ANALYSIS` /
  `NOT_COMPARED`（退出码 2，`out/midas_response_spectrum/spectrum_live_report.json`），
  删除 EIGV 后静力分析恢复。实测端点与阻塞细节见 `pitfalls.md` §30；
  Midas 反应谱本体逐值对拍与质量矩阵口径对齐仍未闭环，G04 动力端点
  维持「P（数据口径层）/ N（本体真跑）」。

### §7.10 2D TENDON 协同主/次弯矩分离与 B 类 PSC 裂缝宽度（2026-12-26 新增）

- **已实现（2D opt-in）**：内核 `*PRESTRESS ... METHOD=TENDON` 的
  `CABLE+RIGID_PIN` 初应变协同已在 `psc_secondary_2d.py` 接入真跑分离：
  仅预应力工况求 `M_r` 与协同束力 `N_p`，按 §6.1.6 `M_p2=M_r−M_1` 逐梁端
  输出次弯矩；`crack_width_3362.py::_evaluate_psc` 按 §6.4.4-11/12/5 与
  表 6.4.2 按束种选列计算 B 类 PSC 裂缝宽度，缺参整章拒绝。守卫
  `cases/verify_psc_secondary_crack.py` **30/30**，静定梁 `M_p2` 相对 1.70e-8、
  两跨连续梁 3549.6 kN·m。
- **仍未对拍（不升格）**：未与 Midas 原生预应力次弯矩 / 裂缝宽度验算逐值
  对拍；不含阶段束时变次内力重分布、A 类/全预应力抗裂与 PSC 疲劳，
  **不替代 Midas PSC 施工图签章计算书**（`能力边界矩阵.md` 标 2D=P）。

### §7.11 Midas 原生荷载组合表 `/db/LCOM-GEN` 在线逐值对拍（2026-12-26）

- **已实现（离线契约层，opt-in）**：按官方 `Load Combinations - General` 的
  `POST/GET/PUT/DELETE /db/LCOM-GEN` 与 `Assign/vCOMB` schema 构造并回读组合表
  （`midas_native_combination.py`），`LCNAME` 与 `/db/STLD` 的 `NAME` 逐字相同
  且不带 `(ST)`；ULU/ULF/FREQ 系数与既有设计组合对拍同源。守卫
  `cases/verify_midas_native_combination.py` **27/27**（CB01 真跑 558 项线性
  叠加 worst_rel=5.00e-7，残差来自 `.dat` 6 位有效数字）。
- **NX 2026 实测口径（坑清单补录）**：旧端点 `/db/LCOM` 返回 404；General
  组合表为 `/db/LCOM-GEN`，POST 顶层 `Assign`、GET 按编号 `/db/LCOM-GEN/<NO>`
  返回顶层 `LCOM-GEN`；组合结果表查询键为 `ULU(CB)` / `ULF(CB)` / `FREQ(CB)`。
- **在线对拍（3/3 PASS）**：`cases/verify_midas_native_combination_live.py`
  （不注册 CI，未连接返回 BLOCKED 2）只建 `DL`/`LL` 静力工况并用
  `/db/LCOM-GEN` 建原生组合表，回读分项系数后 `/doc/anal`，逐组合读
  DISPLACEMENTG / REACTIONG / BEAMFORCE 与 FEM 逐值比对；CB01 747 项、
  CB02 1110 项、CB03 747 项，合计 **2604 项、bad=0、worst_rel=1.404e-4**，
  报告落盘 `out/midas_native_combo/native_combo_report.json`。同日复核既有
  `verify_midas_continuous_beam_design.py`（1069 项、worst 1.67e-6）与
  `verify_midas_design_combination.py`（4340 项、worst 1.40e-4）均 3/3 PASS。
- **仍未对拍（不升格）**：Midas 原生移动荷载包络、Envelope/ABS/SRSS 求和方式、
  原生组合设计验算及阶段/非线性路径逐值对拍；与既有设计组合入口边界一并保留。

### 7.12 3D 非线性阶段荷载通道打通（第 209 条，2026-12-26）

- **原缺口（外部审核 P1）**：`fem_3d_nl.hpp` 的正装/倒拆非线性阶段显式拒绝
  `*STAGE_ELEMENT_LOAD` / `*STAGE_UNLOAD ELEM=`、`*STAGE_GRAVITY` /
  `*STAGE_SELF_WEIGHT`、`*STAGE_TEMPERATURE` / `*STAGE_ELEMENT_TEMPERATURE`，
  线性阶段已支持的作用在非线性阶段需折算或改走线性。
- **已实现**：`solveModel3DNonlinear` 的 `Fext` 增补机械等效节点荷载
  （与线性内核 `elementEquivalentLoad3D` 同源）；正装 `solveModel3DStagesNonlinear`
  按累计快照传递阶段分布荷载、重力/自重，温度按 αΔT 初应变与 αΔT/h 初曲率
  固化到共转列式内力侧（不进 Fext，避免与 `crMakeElemData` 重复）；倒拆
  `solveModel3DStagesBackwardNonlinear` 复用 `buildStageCumulative3D` /
  `stageModelAt3D` 消费累计分布荷载与重力。小变形极限与线性阶段同口径，
  非线性等效荷载按参考构形冻结为保守外力（死荷载）；**倒拆仍显式拒绝阶段
  温度**（时变不可逆）。
- **验证**：`test_3d_nl.cpp` 原三条显式拒绝测试改为解析解 + 线性对拍正向测试，
  `test_3d_nl` **148/148**、CTest **59/59**；BridgeStudio 严格回归
  **45/45 FRESH**（默认 `.dat` 与结果哈希逐位不变）。
- **仍未对拍（不升格）**：Midas 本体几何非线性施工阶段（含阶段重力/分布
  荷载/温度）逐值结果仍无在线对拍；`CB3D14` 几何非线性在 Midas GUI/API 两侧
  均未跑通，不宣称 FEM≡Midas 非线性阶段一致。

### 7.13 疲劳荷载物理通道与 Midas 疲劳对拍边界（第 210 条，2026-12-28）

- **已实现（opt-in，纯 Python）**：`fatigue_d60.py` 按 JTG D60-2015 §4.3.7
  模型 I/II/III 复用同批影响线真跑，输出 RC 受拉纵筋应力幅
  `Δσs=ΔM/(0.87 As h0)`；默认不设限值、不作合格判定，显式限值才对照。
  JTG 3362-2018 全文无混凝土疲劳验算专章，F 作用标
  `evaluated_check_only` 且不进设计组合已计入集合。
- **仍未对拍（不升格）**：未与 Midas 疲劳荷载工况或疲劳验算表逐值对拍；
  不含 PSC 预应力筋应力幅、钢筋连接细节、S-N/Miner 累积损伤与恒载应力比
  限值表，不替代施工图疲劳验算。

### 7.14 剪力滞有效宽度报告层与 Midas 对标边界（第 211 条，2026-12-28）

- **已实现（opt-in，纯 Python）**：`shear_lag_report.py` 委托
  `shear_lag_jtg.py`（JTG 3362-2018 §4.3.4），从 3D 箱梁截面几何推导逐腹板
  翼缘宽 b_i（含悬挑顶板），逐跨输出跨中 / 支点 / 过渡段的 ρ、b_mi 与
  `b_eff/B` 可审查表，接入 `report_3d` 与工作台 opt-in 附录；默认零污染。
- **仍未对拍（不升格）**：未与 Midas 有效宽度指定、板单元剪力滞分布或
  板梁耦合结果逐值对拍；本层不接回求解、不改 A/IY/IZ/It，不含局部应力，
  不宣称 FEM≡Midas 板梁耦合一致。

### 7.15 疲劳 S-N 数据源与 Miner 累积损伤（第 221 条，2027-01-01）

- **已实现（opt-in，纯 Python）**：`fatigue_sn.py` 提供雨流计数（ASTM
  E1049-85 §4.4）、显式 S-N 曲线 `SNCurve`（不内置规范细节类别）、交通通过
  次数数据源与 Palmgren-Miner 线性累积损伤；`fatigue_d60.evaluate` 经
  `sn_curve` / `traffic` / `damage_limit` 挂接，输出 D、最不利梁端与明细表，
  缺数据源如实拒绝。等幅近似（每次通过一个模型应力循环）、线弹性应力幅 +
  线性 Miner，不含平均应力修正 / 次序效应 / 裂纹扩展 / PSC 预应力筋应力幅。
- **仍未对拍（不升格）**：未与 Midas 疲劳荷载工况、疲劳应力历史 / 雨流计数
  或疲劳寿命表逐值对拍；S-N 曲线与交通量均需使用方提供，程序不认领构造细节
  类别，不替代施工图疲劳验算。

### 7.16 疲劳变幅应力谱（逐位置雨流计数）与 Miner 分档累计（第 222 条，2027-01-01）

- **已实现（opt-in）**：`fatigue_d60.evaluate(..., spectrum=True)` 对模型 II/III
  逐车头位置应力时程做 ASTM E1049-85 雨流计数，得到单次通过变幅谱（每端档位
  `Δσ / 均值 / n`、`range_MPa`、`cycles_per_pass`）；Miner 改为逐档累计
  `D_i = n_pass_i·n_total/N_i`（`miner.method='rainflow_spectrum'`），新增
  `fatigue_pass_spectrum_table` 与 `fatigue_spectrum_miner_table`。模型 I 无
  逐位置时程显式拒绝、不退回等幅近似；缺端谱档如实拒绝、常数时程标零循环。
- **仍未对拍 / 未覆盖**：未与 Midas 疲劳应力谱或疲劳寿命逐值对拍；仍为单次
  通过谱（等幅车队、无车队混合谱叠加），线弹性应力幅 + 线性 Miner，不含平均
  应力修正 / 次序效应 / 裂纹扩展 / PSC 预应力筋应力幅。

### 7.17 疲劳通道计算书四出口与逐端血缘（B-8 阶段 9，第 223 条，2027-01-01）

- **已补齐（报告/血缘层，不改变力学口径）**：`report_2d` 新增疲劳章（状态、
  应力幅 / 变幅谱 / Miner / 逐档表、未验项；默认零污染），`ok`/`fail` 的
  疲劳判定条目进 2D 工程校核章；`result_trace.fatigue_traces_2d` 逐端产出
  `2D-疲劳应力幅`（显式许用值对照）与 `2D-疲劳累积损伤`（Palmgren-Miner，
  含 S-N 来源/通过次数/变幅谱口径）血缘，注册两族并可 `bind_check_traces`
  呈现；`stress_range_only`（无判据）不产出、不进校核章。
- **仍未改变**：未与 Midas 疲劳逐值对拍；无 PSC 预应力筋应力幅；单次通过谱
  （无车队混合谱叠加）；线弹性应力幅 + 线性 Miner。F 仍列未验清单，不升格。

### 7.18 B 类 PSC 疲劳应力幅（第 224 条，2027-01-01）

- **已实现（opt-in，2D 后处理）**：`fatigue_d60.evaluate` 对含预应力束模型不再
  整章拒绝，按 B 类 PSC 走 Δσ=ΔM/[(Ap+As) z]（JTG 3362 §6.4.4-11 开裂截面受拉
  钢筋应力对荷载弯矩的线性差分）；z 由成桥恒载 |M_G| 与同向 |M_p2| 按
  §6.4.4-12/§6.4.4-5 求（≤0.87h0），M_p2 取 `psc_crack.Mp2` 或同批
  `psc_secondary` 真跑分离值；契约沿用 `RebarSpec2D.psc_crack`（Ap/Np0/ep，
  可选 gamma_f/Mp2）。模型 II/III 变幅雨流谱与 Palmgren-Miner 复用同一
  (Ap+As)z 分母；显式 allowable_MPa 判定条目与应力幅表（M0/Mp2/z/Ap+As/Δσ）
  为 PSC 口径；缺 psc_crack / Mp2 / M_G 拒绝不补零。F 作用仍
  `evaluated_check_only` 并仍列未验清单。
- **仍未对拍 / 未覆盖**：z 取恒载状态固定内力臂（小幅循环线性差分），不做开裂
  截面换算惯性矩逐状态重算或未裂截面刚度；不含 A 类/全预应力抗裂、平均应力
  修正、次序效应、裂纹扩展、钢筋连接细节；未与 Midas PSC 疲劳或 Midas 疲劳
  荷载工况逐值对拍，不升格能力矩阵。

### 7.19 正截面抗裂验算（第 225 条，2027-01-01）

- **已实现（opt-in，2D 后处理）**：新增 `crack_resistance_3362.py`，按 JTG 3362
  §6.3.1 第 1 款对预应力混凝土受弯构件做正截面抗裂：全预应力 σ_st − 0.85σ_pc ≤ 0
  （预制）/ 0.80σ_pc（分段浇筑或砂浆接缝纵向分块），A 类频遇 σ_st − σ_pc ≤
  0.7 f_tk 与准永久 σ_lt − σ_pc ≤ 0 双判据；σ_st = M_s/W_0、σ_lt = M_l/W_0
  （§6.3.2），σ_pc = N_p0/A_0 ∓ N_p0·e_p0/W_0（§6.1.6），f_tk 按表 3.1.3；
  A_0/W_0 取 `ElemTypeDef` 的 A/WT/WB。契约沿用 `RebarSpec2D.psc_crack`
  （Np0/e_p0_mm/crack_class，全预应力另需 fabrication="precast"/"segmental"），
  B 类、缺参、缺并发频遇/准永久状态一律整章中文拒绝。`solve_2d(...,
  crack_resistance=True)` opt-in，计算书四出口与校核章、B-8 阶段 10 逐端血缘
  同源接入；默认零污染。
- **仍未对拍 / 未覆盖**：不做孔道换算截面折减与后张法预施应力阶段净截面 W_n；
  不含斜截面主拉应力 σ_tp（§6.3.3，需 S_0/(b I_0) 与 σ_cy 契约）与 B 类
  「结构自重作用下受拉边缘不得消压」；未与 Midas PSC 抗裂验算逐值对拍，
  不升格能力矩阵。

### 7.20 斜截面抗裂验算（第 226 条，2027-01-01）

- **已实现（opt-in，2D 后处理）**：新增 `shear_crack_3362.py`，按 JTG 3362
  §6.3.1 第 2 款与 §6.3.3 计算主拉应力 σ_tp：全预应力预制 ≤ 0.6 f_tk、现场
  浇筑（含预制拼装）≤ 0.4 f_tk，A/B 类预制 ≤ 0.7 f_tk、现场浇筑 ≤ 0.5 f_tk；
  σ_tp/σ_cp 按式(6.3.3-1) 由 σ_cx=σ_pc+M_s·y0/I0、σ_cy 与 τ=V_s·S0/(b·I0)
  −τ_bend 逐频遇并发状态计算后取包络。契约 `psc_crack["oblique"]` 显式给
  b/S0/I0/y0/σ_cy/τ_bend/site_type，缺项拒绝不补零；`solve_2d(..., shear_crack=True)`
  opt-in，四出口与校核章、B-8 阶段 11 逐端血缘同源接入，默认零污染。
- **仍未对拍 / 未覆盖**：b/S0/I0/y0 由使用方显式给出（不由模型反推）、A0 以
  模型 A 代替且不做孔道换算折减；σ_cy 只取显式合计（不自动算 σ_cy,pv，不含
  横向预应力/温度梯度/汽车偏载框架效应）；不含扭矩剪应力与箱梁顶底板面内
  主应力；未与 Midas 斜截面抗裂逐值对拍，不升格能力矩阵。

### 7.21 B 类结构自重下受拉边缘不消压（第 228 条，2027-01-02）

- **已实现（opt-in，2D 后处理 + 独立自重工况真跑）**：新增
  `self_weight_state_2d.py`，克隆模型只保留几何/截面/材料/约束与 `gravity`，
  清空 `*SELF_WEIGHT`（显式自重/二期恒载）、预应力（含 TENDON 协同束与损失
  表）、节点/单元荷载、温度、沉降与车辆，用 `example_mixed.exe` 真跑仅结构
  自重工况，得逐梁端 `M_G1`（N·m）。`crack_resistance_3362` 支持
  `crack_class="B"`：§6.3.1 第 1 款 3) `σ_G1 − σ_pc ≤ 0`（限值 0，σ_G1 只计
  拉、按弯矩符号取上/下缘控制边）。`solve_2d(..., crack_resistance=True)`
  只在模型含 B 类时自动调用该自重工况；B 类出 `b_decompression_table`
  （11 列）与判定条目，未验清单移除 `b_class_decompression`，B-8 逐端血缘
  上限 `limit=0`，校核章 bound_complete；默认零污染。
- **仍未对拍 / 未覆盖**：结构自重只计自动重力自重，不含 `*SELF_WEIGHT`
  二期恒载与附加自重；阶段模型的逐阶段自重累计未开展（`not_supported`），
  不拿阶段包络或成桥态合并值代替；截面 A_0/W_0 以 `ElemTypeDef` 的
  A/WT/WB 代替、不做孔道换算折减；未与 Midas「自重单独工况」逐值对拍；
  不升格能力矩阵。

### 7.22 全预应力 / A 类 PSC 疲劳应力幅（第 229 条，2027-01-02）

- **已实现（opt-in，2D 后处理）**：`fatigue_d60.evaluate` 按
  `psc_crack["crack_class"]` 分流，全预应力 / A 类按未裂截面线弹性平截面假定输出
  预应力筋应力幅 `Δσp=(Ep/Ec)·ΔM·|e_p0|/I0` 与混凝土上/下缘 `Δσc=ΔM/W0`
  （W0 取同批 `ElemTypeDef.WT/WB`，不做孔道换算折减）；契约显式给
  Ep/Ec/I0_mm4/e_p0_mm，缺参、未知 crack_class 或缺 WT/WB 整章拒绝、不补零；
  As=0 全预应力仍可算。主判量 Δσp，显式限值、Miner、模型 III 变幅雨流谱（同一
  应力换算系数）、B-8 逐端血缘（`fiber=tendon`）与 2D 校核章绑定同源接入；未裂
  截面与 B 类混用两表并存；默认零污染。
- **仍未对拍 / 未覆盖**：未裂截面平截面假定、W0 以模型截面代替且不做孔道换算
  折减；不含平均应力修正（Goodman）、应力比 ρ、次序效应、裂纹扩展与钢筋连接
  细节；未与 Midas PSC 疲劳或疲劳应力历史 / 寿命表逐值对拍；JTG 3362-2018 未设
  混凝土疲劳验算专章，显式限值不构成规范合格判定，不升格能力矩阵。

### 7.23 车队混合谱叠加（第 230 条，2027-01-02）

- **已实现（opt-in，2D 后处理）**：`fatigue_d60.evaluate(..., fleet=[...])` 接受显式车型
  清单 `{name, share, axles_kN, spacings_m}`（仅车辆模型 II/III，模型 I 显式拒绝）：逐车型
  按自身轴载/轴距真跑影响线扫描 → 逐端取最不利车道/标签弯矩时程 → 按同一应力换算口径
  （RC / B 类 PSC / 全预应力·A 类）→ ASTM E1049-85 雨流计数得单次通过谱；占比之和必须为 1
  （容差 1e-6、不自动归一化），缺参 / 未知键 / 占比不闭合整章拒绝。挂接 `sn_curve` +
  `traffic` 时 Miner 按 `n = 占比 × 总通过次数 × n_pass` 逐车型逐档叠加
  （`method='fleet_spectrum'`，优先于单次通过谱、拒绝时不回退等幅），追加
  `fatigue_fleet_spectrum_table` / `fatigue_fleet_miner_table`、判定条目、逐端血缘与 2D
  校核章绑定、作用清单 F 注记；默认零污染。
- **仍未对拍 / 未覆盖**：车型轴载/轴距/占比均由使用方显式给出（不内置交通调查或标准车队
  占比）；逐端取最不利车道/标签；不含平均应力修正（Goodman）、应力比 ρ、次序效应、裂纹
  扩展与钢筋连接细节；未与 Midas 疲劳或车队混合疲劳逐值对拍；JTG 3362-2018 未设混凝土
  疲劳验算专章，限值由使用方显式给出、不构成规范合格判定，不升格能力矩阵。

### 7.24 Goodman 平均应力修正（第 231 条，2027-01-02）

- **已实现（opt-in，2D 后处理）**：`fatigue_sn` 新增 `goodman_equivalent` /
  `goodman_contract`，`miner` / `evaluate_history` / `attach_traffic_damage` 与
  `fatigue_d60.evaluate` 接受 `goodman={"ultimate_MPa": σ_u, "mean_offset_MPa": 常值}`：
  仅 Goodman 线性修正 `Δσ_eq=Δσ·σ_u/(σ_u−max(σ_m,0))`，`σ_m` = 谱档均值 + 显式常值
  （标量或按 `"<单元>.<端>"` 映射，缺端拒绝）；`σ_u` 必填不内置材料强度、`σ_m≤0` 不折减、
  `σ_m≥σ_u` 拒绝；须与 `sn_curve` + `traffic` 同给，否则整章拒绝。贯通等幅 / 变幅雨流谱 /
  车队混合谱三通道，逐档按 `Δσ_eq` 反查 S-N；产出 `miner.goodman`、逐档
  `delta_sigma_eq_MPa` / `mean_total_MPa`、`fatigue_goodman_table`，血缘位置/参数/假设、
  作用清单 F 注记、状态句与 HTML 表同步；默认零污染。
- **仍未对拍 / 未覆盖**：只做 Goodman 线性修正（不含 Gerber / Smith / 平均应力斜线修正
  与焊后残余应力系数）；`σ_u` 与常值平均应力由使用方显式给出，压侧不折减是保守处理而
  非规范条文；等幅近似无逐档均值只取常值；未与 Midas 疲劳或平均应力修正逐值对拍；
  JTG 3362-2018 未设混凝土疲劳验算专章，限值由使用方显式给出、不构成规范合格判定，
  不升格能力矩阵。

### 7.16 2D 施工阶段循环退化（第 232 条，2027-01-03）

- **已实现（2D 内核 opt-in，唯象）**：`*STAGE FATIGUE=1` + `*FATIGUE2D` 在 2D 施工阶段
  按 Miner `D=Σn_i/N_i`、`E_eff=E·(1−D)` 折减求解刚度，逐阶段输出 `[FATIGUE2D]` 明细；
  BridgeStudio 用 `BridgeSpec.fatigue_2d` + `Stage2D.fatigue` 显式给出 S-N 曲线与逐单元
  应力谱档，`solve_2d` 只读消费；C ABI v1.3 同源导出。
- **仍未做 / 未对拍（不升格）**：3D 内核侧同缺口仍列；倒拆不消费；不含平均应力修正、
  次序效应、裂纹扩展与钢筋连接细节；不构成规范疲劳验算合格判定；未与 Midas 疲劳荷载
  工况、疲劳应力历史或疲劳寿命表逐值对拍。
