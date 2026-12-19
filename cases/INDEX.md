# CB / NL 算例索引与归档分层

> 43 个算例目录（36 CB + 7 NL）/ 45 份校核报告 / 22 个驱动脚本。全局入口见 `run_all.py`，
> 环境配置见 `env_config.py` + `REPRODUCE.md`，冻结基线见 `.regression/golden.csv`。
> 本索引是人工可读口径表；机器判定以 `run_all.py check` 为准。
>
> **分档计算书**（阶段 I 起，随算例扩档滚动增长）：`python cases/merge_calcbook.py --all`
> 把冻结报告转成本目录各算例 `*_calcbook.html`（每章标注 A/B/C/B\* 档、原文逐字
> 搬运、不重算力学），`python cases/verify_calcbook.py` 校验零污染与档位正确
> （当前 238/238，以 ENGINEERING_STATUS.md B2c 行为准）。合流计算书**不在
> golden 指纹内**、不被 `run_all.py` 当校核报告；档位口径仍以本文 §1 为准。
>
> **回归可信度三层**（2026-11-19 H 阶段）：归档指纹 `run_all.py check` 只证「归档未被删改」；
> 源码指纹 `source_fingerprint.py` 报「归档相对当前源码是否陈旧」；当前内核复算
> `recompute.py` 证「当前源码能复现归档」。STALE 时跑 `python cases/recompute.py --case all`，
> 数值一致再 `source_fingerprint.py --freeze`。CI（`.github/workflows/guards.yml`）跑前两层，
> 不跑 ANSYS/recompute（无 Windows 许可/exe），详见 `ENGINEERING_STATUS.md` §1b。
>
> **重刷单个算例的归档**（2026-12-11 起）：`python cases/refresh_golden.py --case CB3D21`
> 只刷新点名算例的 golden 行，其余行逐字节不动、内容无变化时不盖 `frozen_at`。
> 不要用 `run_all.py freeze` 全量重建来「只更新一个算例」—— 它会把 46 行时间戳全改。
>
> **独立 APDL 对拍**（阶段 M，不纳入上表 32 个 CB/NL 口径）：`IND01_independent_apdl`
> 用 `independent_apdl.py` 手写参数化 APDL（不经 `spec_to_apdl`）重建 CB01 同物理模型，
> `verify_independent_apdl.py` 12/12 证明两条生成路径的 ANSYS 结果逐位一致 + 闭式解锚点。
> 口径：仍为 ANSYS 18.0 / BEAM3，**是独立生成路径对拍，不是第三方软件验证**；
> MIDAS 等非同源软件对拍仍需外部环境。
>
> **单元加密的口径（2026-12-11 更正）**：要「单元数 ×3」用
> `mesh_refine_3d.subdivide_model(model, k=3)`——每段 BEAM 沿自身轴线一分为 k，
> 原节点与缆索/吊杆连接一根不动。**不要用建造器参数重建**（`panel/3`、
> `n_elem*3`）当加密：那会移动吊杆/索锚，等于换一座桥。详见 ENGINEERING_STATUS 第 63 条，
> 实测证据见 `GENERALITY3D_report.txt`（含「改参数重建」对照与索切分即机构）。

## 1. 口径分档（先分清「和谁比」）

| 档 | 含义 | 算例 |
|---|---|---|
| **A** | 有独立闭式解 + ANSYS 对标 | CB01 / CB02 / NL01 / NL03 / NL04 / NL05 / NL06 / RC01 |
| **B** | ANSYS 商业软件对标（无闭式解，含 NLGEOM / ARCLEN） | CB03–CB05、CB3D01–04、06–14、16–19、21–23、25–27 |
| **B\*** | 规范/解析锚点 + 内核实证，**无商业软件对标**（车道影响线 / TENDON 协同） | NL02 / RC01-T |
| **C** | 内核自洽，**不参与 FEM-vs-ANSYS 数值对比** | CB3D05 / CB3D15 |

B\* 档必须显式标注：2D 车道影响线包络在 ANSYS 侧无对应通道，NL02 的 PASS 是
「规范参数核对 + 内核影响线实证 + 组合消费活载」，**不是**商业软件对标。

> 2026-12-10 补充：`RC01` 用 **91 个单工况的 ANSYS 数值影响线**（LSWRITE/LSSOLVE，不调内核影响线模块）按 JTG D60 组合式复现了位移与弯矩包络，逐值 rel ≤ 1e-8，冲击系数 1+μ 的 f1 也由 ANSYS 模态独立锚定（差 0.36%）。
> 因此「车道影响线包络」在**算法层面**已有独立软件锚点（见 `RC_prestress_lane_report.txt`）。
> 但 NL02/NL07 的归档、12 格冻结哈希与三组合表**不动**，其档位仍标 **B\***：
> 那是既成算例的历史标记，不因新算例而改判；引用时请以 RC01 为算法锚点、
> 以 NL02/NL07 为规范参数与组合消费的证据。

> 2026-12-10 再补：`RC01-T`（TENDON 方式）也标 **B\***，但理由不同 —— 它**有**
> 解析锚点而不是商业软件对标：κ 闭式在跑之前写死，Ap→0 时逐值退回归档的 RC01 解
> （rel 3.7e-6），且筋力/梁弯矩/自平衡三条内力通道互校。**它的 B\* 不是因为缺通道，
> 而是因为"协同折减"这个量本身没有独立的第三方口径可对**（Midas 钢束单元会另带
> 摩阻/锚固/滑移，不可比）。见 STATUS 第 56 条与 `RC_tendon_report.txt` 口径 1~9。

C 档必须显式标注，不能把「PASS」读成「已通过商业软件校核」：
- CB3D05：共转列式非线性成桥态 / 索长迭代，无线性 ANSYS 基准；ANSYS 对标在 CB3D10/11/12。
- CB3D15：带索自重空缆态差分，无 APDL / 无 ANSYS 证据；W>0 对标在 CB3D14，5 阶段对标在 CB3D13。

## 2. 算例清单

| 编号 | 主题 | 驱动脚本 | 校核报告 | 档 |
|---|---|---|---|---|
| CB01 | 两跨连续梁 2×20 m，UDL 20 kN/m，闭式解逐点 | run_cases.py（自然语言→映射层） | compare_report.txt | A |
| NL01 | 自然语言驱动两跨梁（一句话→ModelSpec→BridgeSpec），与 CB01 同几何荷载、.dat 逐位一致 | run_nl_cases.py | compare_report.txt | A |
| NL02 | 自然语言驱动 JTG D60 车道荷载：影响线包络 S_Q + 恒载 S_G + 三组合（qk/Pk/μ 规范核对） | run_lane_cases.py | compare_report.txt | **B\*** |
| NL03 | 多集中力：两跨跨中各100kN，验证 extract_loads 逐条定位（修复全局串位 bug）；闭式解 R_end=5P/16 | run_nl_cases.py | compare_report.txt | A |
| NL04 | 混合支座：一端固支一端铰支，验证 2D 竖向弯曲下 fixed 退化为 pinned；简支梁闭式解锚定 | run_nl_cases.py | compare_report.txt | A |
| NL05 | 非等跨支座：支座 0/15/40 m，15 m 按分数精确落 node10（不就近到 16 m）；三弯矩闭式解 M_B=−q(a³+b³)/[8(a+b)] | run_nl_cases.py | compare_report.txt | A |
| NL06 | 局部 UDL：仅首跨 0~20 m 满布 20 kN/m，落地为单元区间 1-10（非全跨）；闭式解 R_C=−qL/16 上拔、次跨上拱 | run_nl_cases.py | compare_report.txt | A |
| NL07 | Pk 按主跨跨径内插（opt-in）：显式 Q/P + 影响线包络 + 三组合；默认车道长口径仍走 NL02 | run_lane_cases.py | compare_report.txt | **B\*** |
| CB02 | 三跨箱梁 3×30 m，UDL 20 kN/m，闭式解支座弯矩（腹板/翼缘厚显式写出） | run_cases.py（自然语言→映射层） | compare_report.txt | A |
| CB03 | 两跨连续梁 + 自重（DENS + ACEL，自重由算例开关显式开启） | run_cases.py（自然语言→映射层） | compare_report.txt | B |
| CB04 | 两跨连续梁 + 双 200 kN 集中力（按位置落节点6/16） | run_cases.py（自然语言→映射层） | compare_report.txt | B |
| CB05 | 两跨连续梁 + 中支座 COMBIN14 弹性支承 | run_cases.py | compare_report.txt | B |
| RC01 | 三跨混凝土连续梁 3×30 m（C50 箱形 h=2.0/b=8.0/tw=0.30/tf=0.25）+ 每跨抛物束（Pe=3000 kN、F=1.2 m）+ JTG D60 车道包络；闭式(0.100/0.025/0.075 wL²) + ANSYS BEAM3 + 91 工况数值影响线 + 模态 f1 | verify_rc_prestress_lane.py | RC_prestress_lane_report.txt | A |
| RC01-T | 同上截面的 **TENDON 方式**（内核自动建 CABLE 筋 + 销接刚臂）：Ap→0 退化极限、内力自洽、协同折减闭式 κ=1/(1+(Ap·Ep/E)(1/A+⟨e²⟩/(IL)))、三跨连续；**锚点是退化极限 + 跑前写死的解析式**，无商业软件对标 | verify_rc_tendon.py | RC_tendon_report.txt | **B\*** |
| CONTRACT2D | 前处理契约缺口全量打通：内核 `readModel2D` 能解析的 15 类能力（NU/K 剪切、梯形荷载、`*SELF_WEIGHT`、`*TEMP_PROFILE`、`*CE`、阶段支座/卸荷/徐变/收缩/温度、`*ANALYSIS` 五参数、徐变收缩全参数与曲线、`*CAMBER`/`*FEEDBACK`/`*STAGE_TARGET`/`*STAGE_CONTROL`/`*STAGE_CONSTRAINT`、`IMPACT=`）全部可从 `BridgeSpec` 触达；H0 零污染字节哈希 + H0b 自由度静默 bug + H1~H13 逐项闭式锚点 + H14 反算/迭代三段；**第五十八次扩至 H18：H15 `*INFLUENCE` 四类目标对经典影响线（110/110）**、H16 顶层 `*CREEP`/`*SHRINKAGE` 无阶段一次性折减（`1+χφ`）、H17 倒拆法 `--backward`（成桥态在 `stages[0]`）、H18 `_camber.txt` 预拱度一次解（`installation = original + camber`）；**锚点是闭式解/退化极限/内核定义式，无商业软件对标** | verify_2d_contract_gaps.py | CONTRACT2D_report.txt | **B\*** |
| CONTRACT3D | 3D 契约缺口对账：`*LANE_SURFACE_3D` 车行道面（K1 单线退化对闭式 rel 9.85e-07、K2 三线横向对称逐位相等、K3 缺交点预检、K4 四类拦截）、3D 材料非线性 5 键 `MATKIND/MATFY/MATFT/MATNFY/MATNFZ`（K5 弹性段与 `Kl12` 逐位一致、CONCRETE 开裂不得给弹性量级）、影响面消费侧（K6 注册键→解析→报告表、多目标 `overwritten`）、剪切参数明细（K7 φ 与 `12EI/(G·As·L²)` 闭式逐位对拍 rel<1e-9）；K0 零污染（只新增行、既有行未改）；**50/50**，锚点是闭式解/退化极限，无商业软件对标 | verify_3d_contract_gaps.py | CONTRACT3D_report.txt | **B\*** |
| OUTPUT_PARITY | 输出侧对账：内核 **27 个**机读产物 × 前处理解析器。产物清单每次重扫内核 `*.{cpp,hpp}` 字符串面量（表格过期即 FAIL）；「有解析器」三重可验证（模块存在 + 源码出现产物名 + 入口可调用）；状态四分 `pipeline` 22 / `module` 3 / `redundant` 2 / `gap` 0，`redundant` 必须写 `covered_by` 且覆盖者自己也被读；**5/5** | verify_output_parity.py | OUTPUT_PARITY_report.txt | **B\*** |
| KEYPARITY3D | **3D 段内键位级**对账：键清单每次现扫 `readModel3D`（fem_3d.hpp）与 `readCfg`（cable_solver.cpp），映射表须**恰好覆盖**（多/少都 FAIL）；补齐 `*CABLE_BRIDGE` 28 键（优化 5、体系守卫 4、协作找形 2、稳定路径 15、迭代/下限/灵敏度 3）与 `*STABILITY_LOAD` 段；C4 每条拦截验两道（构造器 raise + `validate_model_3d` errors）；C5/C6 REFERENCE·STAGE 字段版与手拼版**逐字节相同**（49/41 点），C7 COMPLETION 一键一行改写后 `[STABILITY]` **246 点逐字节相同**，C8 优化键真跑生效（`TMAXSRC=USER`/`TMIN=MINABS`）；**40/40**，锚点是内核定义式与自比对，无商业软件对标 | verify_3d_key_parity.py | KEYPARITY3D_report.txt | **B\*** |
| GENERALITY3D | **前处理通用性（单元细分，不改拓扑）+ 荷载参数化**：8 族（梁/梁格/桁架/60m 独塔斜拉/60m 拱/200m 双塔斜拉/300m 悬索/120m 协作）。`mesh_refine_3d` 把每段 BEAM 沿轴线**一分为 k**：原节点逐位不动、缆索/吊杆连接不动、新点共线（≤1.8e-15 m）、梁总长不变 → 结构不变，只有离散密度变；**第 62 条的"改参数重建"已更正**（斜拉 12→36 根吊杆=换了一座桥，`--rebuild-contrast` 量化共有节点位移差 0.68~8.13 倍）。判据三层：结构不变量 6 条 + 原节点位移不变（线性 ≤1e-6 实测 0~1e-10；索承 ≤5e-4 实测 ≤7.2e-5）+ dat 荷载总量逐位不变；k=3/k=4 两组。**"吊杆之间 ≥1 节点"这条规则首次可兑现**：基准 suspension/combo 实测 0 个 → k=3 得 2 个，`refine_deck()` 自动定 k=2。CABLE/TRUSS 一律不切（轴力杆插点即机构、索长是垂度参数）。ANSYS 同网格对拍：梁/独塔斜拉/拱 **0.0**、桁架 2.4e-08；BEAM188 按 max\|u\| 归一差 4.6%（只量化）。Midas 会话 404，未完成如实标注。**8/8 族、118 条判据** | verify_generality_3d.py | GENERALITY3D_report.txt | **B\*** |
| UNSTRESSED3D | **无应力状态法正演**：`Stage3D.unstrained`（`*STAGE ... L0=`）此前只有代码、无算例。11 条解析判据全绿：回读 L0 逐位、自由收缩 u=L0-L、受拉 u=L0(1+P/EA)-L（1.3e-15）、索力=P、跨阶段 L0 守恒、阶段 2 全量平衡、`TENSION` 反算 L0=L/(1+T/EA)（相对 1.25e-07）、往返回到目标 T（2.5e-05）、du/dP=L0/EA。**精度天花板**：`fem_3d_nl.hpp:3017` 硬编码 `tolTension=1e-4`，折算 L0 为 10m 索 1mm / 200m 索 20mm，不可配；要出下料单须开成 opt-in 参数 | verify_unstressed_state_3d.py | UNSTRESSED3D_report.txt | **B\*** |
| BACKWARD3D | **3D 施工阶段倒拆（opt-in，原有正装一行未动）**：`fem_3d.hpp` 新增 `solveModel3DStagesBackward`（线性）、`fem_3d_nl.hpp` 新增 `solveModel3DStagesBackwardNonlinear`（非线性）、独立 exe `example_3d_stage_backward [--nl]`；`solveModel3DStages`/`...Nonlinear`/两个正装 exe 零改动。8 条判据全绿：**非线性倒拆与正装逐位相同（0.000e+00）**、顺序严格互逆、倒拆首项=成桥态（取 `back()` 会拿到初始态且不报错）、ndof 96→81→66、L0 逐阶段恒定、成桥索力=外载。线性倒拆误差 1.97e-04（O(ε0²)，**索承体系必须用 --nl**）；不起初应变于参考几何会振荡。不施加预应力束/徐变/收缩/温度，`TENSION=` 直接拒绝。Python 侧注册 `stage_backward` 键，fallback 8 键已核对一致 | verify_3d_backward.py | BACKWARD3D_report.txt | **B\*** |
| INVERSE3D | **无应力状态法反问题（C）：成桥目标 → 无应力量**，零内核改动（内核当黑箱做阻尼 Gauss-Newton，首轮差分 Jacobian + Broyden 秩一更新 + LM 阻尼 + 箱约束回溯线搜索）。控制变量三类 `L0`(索下料长度)/`KAPPA0`(梁预制曲率)/`CAMBER`(节点预抛高)，目标两类 `DISP`/`FORCE`。**33 条判据全绿**：单索解析 `L0=L+u*`（2.7e-08）、`L0=L/(1+T/EA)` 且与内核 `TENSION=` 互核（1.26e-06）、**三索耦合 Jacobian 非对角 17.4%**（逐根独立反算再合并偏差 1.29e-03 m，差 32 万倍 → 耦合闭合必要）、κ0 反演 1.666667e-03 与预抛高 83.341 mm **两条独立通道互核 0.01%**、多阶段施工 3 轮收敛、**换张拉顺序（5-6-7 → 7-5-6）成桥线形与索力逐位相同（0.00e+00）→ 无应力状态法核心断言在 3D 阶段非线性通道上成立**、欠定给最小范数解/超定给最小二乘解且 `do_type`+秩如实返回。**真桥规模（族 7）**：200 m 双塔斜拉 48 索 / 15 阶段 / 67 主梁节点，从 −0.1% 扰动出发 **6 轮 55 次正演 24 s 收敛、Jacobi 满秩 48/48、48 个目标索力残差 0**；但"48 索同时把 48 个锚点挠度压到 25%"不可达（残差停在 9.3 mm、ΔL0 顶到 ±2% 界）——位移目标是病态问题，工程上应给"设计线形+目标索力"组合目标。**关键坑**：多阶段分级张拉的每根索在末阶段还有一次 `TENSION=`，只清首激活阶段会让 L0 变量**完全失效且不报错**（Jacobian 整列 0、秩 0、ΔL0 恒等于初始扰动）。**精度天花板**：`.nlstage.txt` 的 [U] 行是 6 位有效数字（位移读数 ~1e-7 m），收紧 tol 下不去——够施工控制（mm），不够出下料单（0.1 mm）。**未覆盖**：BEAM 轴向无应力长度无输入通道、κ0 与材料非线性互斥、Midas 无应力状态法对拍 | verify_inverse_l0_3d.py | INVERSE3D_report.txt | **B\*** |
| PRECISION3D | **精度 opt-in（`--prec=N` / `--tol-tension=X`）**：把第 65 条登记的两处硬编码开成**默认关闭**的开关——`fem_3d_nl.hpp` 阶段求解的 `TENSION=` 外层调索容差（硬编码 1e-4 → `NonlinearOptions3D::tolTensionStage`）、`example_3d_stage_nl` / `example_3d_stage_backward` 结果文件的有效数字（6 位 → `--prec`）。**默认路径零改动**：不带开关时输出与历史版本**逐字节相同**（提交前用 `git stash` 编译旧版 exe 做过 `cmp` 对照）。**13 条判据全绿**：A 组幂等 + `[U]` 段有效数字仍 ≤6；B 组 `prec=17` 不改变解（6 位内相对差 6.3e-07）、位移读数误差 **3.2e-8 → 2.0e-10 m（改善 160 倍）**；C 组 200 m 双塔斜拉 48 索上 `tol-tension=1e-8` 使索力对目标的相对偏差 **1.06e-5 → 1.0e-9**、L0 差中位 0.0002 mm；D 组同一反演 L0 误差 **2.9e-8 → 5.0e-10 m**、末轮残差 3.2e-5 → 2.0e-7（改善 160 倍）。**纠正第 65 条**：那里「反演稳定 1e-6 m、不够出下料单（0.1 mm）」过于悲观——分离两个因素后实测默认口径 L0 精度已是 **2.9e-8 m = 0.00003 mm**，下料单本来就够；opt-in 的真实用途是把 Jacobian 差分的可用步长从 1e-9 推到 1e-12，供灵敏度 / 优化型反演用。剩余天花板是 `.dat` 的 `.10g` 写入（位移 2e-10 m），**未动**（改它会让全部既有 `.dat` 字节变化）。 | verify_precision_optin_3d.py | PRECISION3D_report.txt | **B\*** |
| INVERSE_GROUP | **无应力状态法 C2：索分组 + Tikhonov 正则**。`GroupVariable`（一组单元共享一个**相对**改动量 `L0_e = L0_e⁰(1+x)`）让「关于桥轴对称的同一索位」成为一个变量；`mirror_groups()` 按**几何镜像**配对（不按序号，且要求互指，防链式错配），真桥 48 索 → 24 组、偏差 0。`solve_inverse(reg=...)` 加 Tikhonov：`μᵢ = reg·c/sᵢ²`、`c = median((JᵀJ)ᵢᵢ·sᵢ²)`，即「正则刚度/数据刚度」的比值，与索长/单位无关；**μ 只由首轮 J 定一次**（跟着更新会破坏凸性，实测不同初值停在不同驻点，差 7.6e-3 m）。**20 条判据全绿**：① **推翻第 65 条 (f) 的「真桥位移目标不可达」**——用同一设置重跑残差 **0.095 mm**、`|ΔL0|/L` max **0.372%**（离 2% 界 5 倍余量），那是 `write_variable` 只清首阶段 `TENSION=` 的 bug 残影；② 分组**不是降维近似**——逐根解组内两根 L0 相对差 **1.14e-14**，对称模型下逐根解本来就左右相等，分组残差 0.137 mm、位移镜像差 0.00e+00；③ Tikhonov 是**可调权衡**：逐根 reg=0.1 把 max|ΔL0|/L **0.372% → 0.104%**、代价残差 0.095 → 3.10 mm，小算例 δ 与 res 严格单调；④ 逐根 + 分组可**混用**，覆盖检查防重叠。**不宣称**「reg>0 让欠定唯一」（数学成立，秩亏算例上数值测不出）。顺带修 `_run_exe` 的 GBK 解码崩溃 | verify_inverse_grouped_3d.py | INVERSE_GROUP_report.txt | **B\*** |
| INVERSE_PLANE | **无应力状态法 C3：多索面自动分层配对**（补第 67 条 (g) 的未完成项）。`mirror_groups()` 只按 `x` 镜像，只对**单索面**成立；真实斜拉桥是双索面（梁端 `y=±b`），照旧配会把「上游某根」与「下游同一索位」配成一组——两根 y 差 2b、几何上并不镜像。新增 `plane_groups()`：梁端 `y` 聚类分索面 → 索面按 `y` 镜像配对 → 层内 `x` 镜像 → 跨层**同索位同 x**；四条边都互指才成 **4 元组**（= 绕竖直轴 180° 旋转），48 索 → **12 组**（单索面仍 24 组）。缺边退化为 2 元组/单元素组并写进 `info["partial"]`（含 `missing` 成员），`planes=int` 与几何识别不一致时**当场报错**（层数认错＝每组全错）。**16 条判据全绿**：A 单索面真桥与 `mirror_groups` 逐组相同（向后兼容）、双索面 12 组且层内/跨层/索面三项偏差均 0.00e+00；B 12 组变量把 48 锚点压到 25%（残差 **0.004 mm**，自由态 1.7 mm，改善 452 倍）、同组 4 根 L0 逐位相同、解满足 180° 旋转对称（差 **0.00e+00 m**）、**逐根 48 变量解的组内 4 根相对差 1.05e-15**（与 C2-D6 同构：分组是精确利用对称性）；C 缺一根索 → 1 条 partial + 1 单元素组、上游层错位 0.5 m → 0 个 4 元组 / 24 个 2 元组 / 24 条 partial 且 `max_xshift` 如实报 0.50 m。**坑**：① 四元组闭合条件曾写错一层（查成 q 层自身的 xpartner）→ 12 组全退化成 2 元组且 partial 为空；② `x_mid` 默认取「索的中点」时，只要一个索面沿 x 错位中点就漂、另一索面本来成立的镜像全部失效 → 改取**全模型** x 中点；③ `max_xshift` 用互指的 cross_map 统计，失配时为空会把 0.50 m 误报成 0 → 改取最近邻距离。算例模型自带于验证脚本（双主梁+横梁+双塔双腿，48 索；**故意用 IY=IZ 对称截面**，把竖轴口径差按零处理） | verify_inverse_plane_3d.py | INVERSE_PLANE_report.txt | **B\*** |
| DUALBUILDER | **双索面真实建造器（参数化路径）**：第 68 条只做了「索怎么配对」，参数化建造器 `build_cable_stayed_3d` 本身没有双索面入口（UI / 施工向导 / `fem_eigen_cable` / `mct_io` 都直接调它）。加 `cable_planes=1\|2`（默认 1，`.dat` 哈希 `8a1f870f5e286412` 逐字节不变），拓扑仍由 `dual_plane_3d` 镜像；镜像侧新增两项 **opt-in**：`tower_struts=(0.5,0.75,1.0)`（两肢塔柱在指定标高互联，命中不了实际标高就报错；60 m 塔 → 3 道/塔共 6 根）与 `release_deck_torsion`（解除主梁 `DOF4` 扭转定位）。**实质发现**：单索面为消除机构给每个主梁节点挂的 `(4,4)` 被镜像复制后把扭转锁成 ∞——同一偏载（单侧 `q=100 kN/m`）差异挠度 **0.294 mm**，解除后 **44.6 mm**，**差 152 倍**；对称恒载看不出来（此前 45/45 全绿也没暴露），只有偏载才暴露。故参数化建造器双索面**默认解除**，NL 路径保持旧口径（改了要重刷 CB3D27/28 归档）。**25 条判据全绿**：A 契约（节点 91→182、单元 136→343=272+横梁 65+横撑 6、索 48→96、15 阶段 343 单元各激活一次、约束 81→32/片）；B 静力（15/15 阶段 Newton 收敛、成桥态 96 根索目标偏差 max **4.40e-05**、180°/y 镜像位移差 **0.00e+00**、索力镜像差 0、**总钢量守恒口径下双索面左片与单索面位移逐位相同**、同截面软化 1.330 倍且索重清零后回到 1.063 → 差额全是索自重翻倍、中间阶段调索 8/11 未达标如实登记）；C 分组（96 索 → 24 个四元组、0 partial）；D 反演（32 索→8 组、秩 8/8、残差 0.205 mm vs 自由 1.03 mm、组内 L0 逐位相同）；E 扭转 tripwire（0.294 mm vs 44.6 mm，152 倍）。**坑**：`trib` 右半边符号写反使偏载荷载变成"端节点为正、其余 0"，结果恰好 0.0 像"约束锁死"；对称判据用 `(x,y)` 建索引会把 13 个塔肢节点塌成一个（判据恒过）；`L0` 在该索首激活阶段而非 `stages[0]` | verify_dual_plane_builder.py | DUAL_PLANE_report.txt 　**第 72 条再补三族（I/J/K，12 条 → 合计 51/51）**：塔柱横撑自重 `A·ρ·g·B`（沿用塔肢 A=6.75 m² 时 6 根 11.92 MN = 桥面恒载 33%，`tower_strut_box` 给真实截面后 0.12 MN；桥面只动 0.08 mm、塔顶 1.20 mm）、桥面板作横梁上翼缘 `cross_deck=(tt,bt)`（裸横梁 IY 0.0341→0.1758、IZ 0.0047→1.180，偏载差 93.4→75.5 mm = 旧口径 44.6 的 1.69 倍）、拱肋交叉斜撑 `rib_brace_form='X'`（14 节间×2=28 根、自重 5.92 MN、镜像 0.00e+00；K 撑明确拒绝：中间节点平面外转角无刚度）。　**第 73 条再加 L 族（界面，7 条 → 合计 58/58）**：三族「索面」开关 + 双索面展开塔柱横梁道数/自重/截面、横梁真实截面、真实间距、桥面板翼缘（拱桥为横撑形式与截面）；面板默认值写回 params 后三族 `.dat` 逐字节不变（斜拉仍 `8a1f870f5e286412`）；分项输入与四元组输入 `.dat` 逐字节相同；NL 与建造器默认塔柱横梁统一为「3 道、按塔节点等分、含塔顶」。| **B\*** |
| INVERSE_UI | **无应力状态法反演接 UI**：第 67/69 条登记的「反演未接 UI」。`ui_3d._inverse_block` 只在「斜拉桥 + 施工阶段」出现：目标是每根索的梁端节点竖向位移（设计线形 0，可填预拱 mm），变量按双索面 `plane_groups`（四元组）/ 单索面 `mirror_groups` / 逐根，参数只有目标、分组、`reg`、迭代上限 4 个；结果出下料表（组名/索数/相对改动%/L0 min-max/索号）+CSV+轨迹，**不回写模型**（施工控制要的是下料表），按 `res.fingerprint` 失效，**不点按钮不迭代**。换算收口到一个纯函数 `_inverse_rows`（分组相对 `L0=L0⁰(1+x)` / 分组绝对 `L0=L0⁰+x` / 逐根 `x` 即 L0）。**18 条判据**：A 换算 6、B 源码契约 5、C 分组 2、D 端到端 2（小模型 2 轮 11 次正演、表与 x 逐个吻合）、E AppTest 3（未点击无表 / 点击出表+CSV / 上限=1 如实报未收敛）。**坑**：`residual_phys` 是逐目标**列表**不是标量（界面第一版 TypeError，靠 AppTest 抓到）；「主梁节点」不能按坐标筛（塔梁固结节点也满足 z≈0、|y|=B/2，会把六向固结的 (4,4) 当漏解，F1/F2 各误报 4 条） | verify_inverse_ui_3d.py | INVERSE_UI_report.txt | **B\*** |
| PLANE71 | **横梁截面标定 + 拱桥横向联系（第 71 条，两族 opt-in）**：① `cross_box=(b,h,tf,tw)` 真实横梁箱形截面（旧口径「主梁半截面」：斜拉算例 A=4.233 m² vs 真实 0.066 m²，**63.7 倍**），`cross_spacing` 按「模型横梁间距 / 真实间距」折算等效根数（6.25/3=2.083，截面线性放大）；实测**只改扭转不改竖向**：单侧 `q=100 kN/m` 偏载差 44.6→93.4 mm（2.09 倍）、平均挠度 391.8→391.3 mm（0.1%）。② `rib_braces` 给拱桥双索面加拱肋横撑（按建造器 `arch_node_ids` 逐站、跳过两端拱脚 → 15 根；独立小箱 A=0.066 m²，**不是**等强 1.12 m² 拱肋箱——等强自重会与两片肋总重同量级），自重 1.842 MN 以节点力写进各自激活阶段；有横撑才允许删拱肋 `(2,2)` 并解除主梁 `(4,4)`，NL 三族口径统一，**F3「拱桥仍保留」登记项关闭**。坑：`first_stage_of_node` 用 `setdefault` 取「先碰到的那一段」，而右半跨吊装段的激活阶段是**递减**的 → 7 根横撑被推迟 1~2 个阶段，必须取 min。守卫 `verify_dual_plane_builder` **39/39**（A–F 29 + G4 + H6） | verify_dual_plane_builder.py | DUAL_PLANE_report.txt | **B** |
| PKGSYNC | **发布包整包同步（第 74 条）**：`BridgeStudio-App` 是仓库外、不受 git 管理的发布包（前端 .py 子集 94 + 求解器 exe + 内嵌 python）。旧同步口径只覆盖「3 个核心 + 8 个缺失依赖 = 11 个文件」，实测核心 `model_doc.py` 副本对应提交 `b504d9a`（12-03），其后 **87 个提交未同步**、**21 个发货模块与主仓不同**（含 `solver_3d`/`result_3d`/`report_3d`/`dual_plane_3d`/`mct_io`——包内算出来的数与主仓不是一回事而守卫照绿）、**8 个闭包依赖在包里不存在**（函数内懒引用，点到功能才 `ModuleNotFoundError`）、求解器还是 11-17/18 的构建且**缺 4 个 exe**（`stage_backward`/`influence_surface`/`shear3d_detail` 在 `capabilities()` 里直接 False）。改法：默认作用域 **full = 发货子集全量 + 闭包缺失依赖**（94）+ 求解器 exe（12，靠 `*.exe` 面量发现、不维护第二份清单），备份分 `solver-build/`；`core` 保留给临时试探；孤儿只报不删。**判据不是「能导入」**：内嵌 runtime 导入 91 个模块 0 失败、各族 `.dat` 8 格与主仓同哈希、三族端到端指标逐字相同、AppTest 界面 0 异常且双索面控件出现/单索面隐藏。守卫 **39/39**。未做：`runtime/` 未升级、exe 不校验来源构建指纹 | `cases/sync_independent_pkg.py` + `cases/verify_independent_pkg_sync.py` | — | **B** |
| OPTIN | **能力可达性（第 75 条）：内核有 → 前处理能设 → 后处理能看**。内核侧 13 个 opt-in 开关（`STABILITY=1`/`*SHEAR3D`/`*TEMPERATURE`/`*ELEMENT_TEMPERATURE`/`*CE`/`*CREEP`/`K0Y=`/`K0COUPLE=1`/`OPTIMIZE=1`/`MAXLENITER=`/`SENSITIVITY=`/`COOP_FIND=1`/`MATKIND=`）在 `ModelSpec3D` 里有逐条中文校验、内核有实现、结果解析器也在，**但界面没有任何入口**——最刺眼的一例：计算书里早有一整章「带约束成桥目标索力优化」，而没有任何界面路径能把 `OPTIMIZE=1` 打开。旧守卫看不见这类缺口，因为**不勾就什么都不写**：`.dat` 逐位不变（哈希类守卫全绿）、结果为空（报告类守卫也全绿），缺的不是「算错」是「入口不存在」。改法：`optin_spec.py` 声明式注册表（10 条 `OptIn`，各带 `fields`/`apply`/`check`/`switch`/`outputs`/`boundary`）+ `ui_optins.py` 五组面板（荷载→单元→材料→非线性→索承体系）+ `ModelSpec3D.check_optins()` **复用同一套判据**（界面是「先 build 再改字段」，不补这个入口就漏检）；`app.py` 应用点钉在 `validate()` 之后、求解之前，报错即 `st.stop()`，并用 **`.dat` 指纹**挂钩结果说明（模型一改自动失效）。后处理补 4 张表（稳定路径/剪切明细/曲率/影响面）+ **图 15 λ–\|控制位移\|** + 「专项分析与计算参数」章（`describe(model)` 从模型反推，报告脱离界面可复现）；`shear3d`/`k0` 的伴随产物自动补跑（`--shear3d-detail`/`--curvature-detail`），**默认模型一次 exe 都不多跑**。三类真缺陷：① `COMPLETION` 基准的 `[STABILITY]` 段内核写在**主结果文件** `[END]` 前，旧解析只找独立 `*_stability.txt` → `res.stability` 恒空、界面当「没请求」；② `shear3d_table` 把已是列表的 `rows` 又喂给 `shear_table` → `TypeError`；③ 「清空全部专项」按了没反应（控件 key 恢复上一轮值 + `st.rerun()` 跳过 `_save`，两处都要清）。实测：稳定全过程 `COMPLETION`/1e6 N → **133 个平衡点**、剪切明细 **222 个单元** `max_phi=11.294`、κ0 明细 **18308 字节**（`BASIS=unstressed_curvature_fem_only`）、4 个 3D 桥型默认 `.dat` **逐字节不变**。守卫 **136/136**（十组），其中第 [2] 组是**反向**的——拿 13 个内核开关去要求注册表覆盖，少一个就红，专防这类缺口重新长出来。**温度这一项是反例**：3D 顶层温度段只在无阶段线性模型上成立（内核 10 m 梁 8/8），而 3D 建造器一律产出阶段模型 / 索承非线性模型——阶段求解对温度段 直接 `exit 3`，`cable_solver` 则整个忽略它（实测同一悬索模型开/关 20 ℃ 位移逐位相同、比值 1.0）。处置是**写入面硬拦 + 面板不出现**（`OptIn.needs_stage_free`），不把它当 Y 项登记，矩阵 3D 列保持 N。第 76 条补上**车行道面影响面**（`*LANE_SURFACE_3D` + `*INFLUENCE_3D`）：网格逐交点预检抽成 `ModelSpec3D._lane_surface_check()`（建模校验与 `check_optins()` 共用同一份）、`solver_3d.solve()` 第 3 段伴随产物自动补跑、报告「车行道面影响面」章 + 纵向包络图（横轴用里程 x 而非节点号）；实测 45×3=**135 格点**、控制值表 **45 行**、勾选前后主解（位移/内力/活载包络）**逐位相同**。同时修掉三个「表键在、行永远不出」的真缺陷：适配层丢 `values` 导致 `influence_surface_table` 从上线起就是空架子；`*INFLUENCE_3D` 是影响线与影响面**共用**目标表，覆盖写法会顶掉活载包络（改为保留+追加）；默认值非 0 的字段被误报「已填写」。**第 77 条逐项补齐四项**：① 影响面多目标不再「只留最后一个」（内核每目标写同一个 surface CSV）——求解侧**逐个目标各跑一次**，梁格 3 目标 **3/3 取得**、各 45 行、`overwritten=False`，主解位移/内力/活载包络逐位不变；② 新增第 7 个桥型 **`beam7`（七自由度薄壁梁）**：工字形闭式 IW/A/Iy/Iz/J，L=5 m/50 段/T=100 kN·m 实测 θ(L) 与约束扭转闭式 rel<1e-4、自由端 φ=−0.4719 rad/m、端部 B=−3048.7 N·m；**该处曾经的「BEAM7 + 显式 `ACTIVE` 列表 → 堆损坏 `0xC0000374`」是内核 bug**（`uTotal` 用 `array<double,6>` 越界写第 7 个分量），已在 FEM-Eigen `edf2b8f` 修为 6→7；同时查出建造器漏写 `ACTIVE` 时**主解全零而 φ/B 照有**（active 初值 0），已改为全覆盖 ACTIVE 并加守卫；另修 `validate_model_3d` 自由度上限硬写 1~6（任何 BEAM7 模型都过不了建模校验）；③ `MATKIND` 口径核查：不是「只支持矩形」，是**一律按等效矩形离散**（内核 h=√(12Iz/A)、b=√(12Iy/A)）且只被共转列式非线性链路消费——修掉「有阶段＝生效」的错误判据（`.dat` 写了 MATKIND、内核静默按弹性算），`describe()` 直接给每个实常数的等效矩形尺寸；④ **η → 车道荷载效应**：新增 `surface_load_3d.py`（q 满布正/负影响区、跨零线性切分、P 置 η 极值、逐横向节点取最不利、乘冲击×车道数×折减），解析锚点 `qL²/8+PL/4=37500.0` **逐位一致**，报告新增「车道荷载效应」小节（五条边界，含「**未与 Midas/ANSYS 对该换算做过第三方对拍**」）。守卫 **154/154**。**第 79 条：索力优化**——查出 IRLS 取「最后一轮」等于取最差一轮（p=2/4/8/16 的真实 max|M主梁| 为 17.05/19.19/40.02/120.82 MN·m，起点 35.50），于是 `objective_not_improved` 恒成立、**从上线起一次都没采纳过**；修为**保留 best-so-far** 并在 `[OPT]` 段加 `IRLSBEST=n`（否则报告 MPEAK 与迭代表最后一行对不上）。修后成桥态 **39.64 → 21.18 MN·m（−46.6%）**，内核回归 115/115、86/86。另查出**体系守卫恒拒绝的根因是目标函数缺平滑项**（min max|M| 把边跨索压到下限，同跨相邻比 3.97 对 1.5 限值；属目标缺项不是数值 bug，加正则是新增力学、本轮不做），故对拍用放宽守卫取得可采纳算例。**Midas 侧无优化通道**：`/db/ULF`/`/db/ULFG`/`/db/ULC`/`/db/CC` 全 404、`UNKNOWNLOADFACTOR` 等结果表报 `error creating utbl`、`/db/ANAL` 等分析控制端点全 404（**开不了几何非线性**）；改把 Midas 当**独立的目标函数求值器**：5 个候选索力逐个校准 PTNS（残差 ≤1.1e-12）、解静力读主梁峰值，**T\* 17.05 MN·m 最小**（基线 35.50、T\*×0.95 27.21、T\*×1.05 17.06、均匀索力 78.52）——「均匀张拉」比基线还差 2.2 倍。同索力下两侧绝对值差 10.4%/19.5%（FEM 共转列式非线性 vs Midas 线性），**不宣称逐值一致**。守卫 346/346。仍未做：影响面**无第三方对拍**、索力优化只核到「候选排序」、默认守卫下 min-max 解恒不采纳（缺平滑正则）、几何非线性成桥态对拍需 Midas GUI、3D 温度不可用、BEAM7 只支持链度≤2 且不能带显式 ACTIVE。**材料非线性已有第三方对拍（第 80 条）**：理想弹塑性矩形悬臂纯弯，闭式 M/My=1.5−0.5(κy/κ)² 三方一致——FEM 纤维梁（64×64）对闭式 ≤2e-3、ANSYS 二维平面应力对闭式 ≤1.6e-2、两侧重叠区 ≤1.6e-2；边界：等效矩形只对矩形精确、默认 8×4 网格近 Mp 偏差非单调（1.3 处 +12%/1.45 处 −23%）、BEAM188 默认 2×2 截面积分点不能判纤维梁塑性；只对拍单一构件 M–κ，不宣称框架/索承体系整体弹塑性已对拍。**稳定全过程已有第三方对拍（第 81 条）**：BridgeStudio 面板 opt-in `stability` 的 REFERENCE 基准（默认双塔三跨斜拉桥，索 W=0 同构研究构型）与 ANSYS BEAM4+LINK180+ARCLEN 逐点一致——53 个平衡点（λ 0→2.6409，跨中 UZ 0→−1.0025 m）、52 个重叠控制位移 worst|Δλ|=5.6e−3（平均 1.1e−3、相对 2.1e−3）；边界：索 W=0 研究构型（默认 W=462.051 时 FEM 浅垂度自应力折返 λ≈0.1667、LINK180 无垂度单元不可同构）、λ=TIME、只覆盖单调大变形段（越过极值点/下降段仍由 CB3D22 证明）；守卫 `cases/verify_stability_ansys.py` 28/28；另修面板默认 REFERENCE 基准被 `fem_eigen_cable.py` 当「未产出结果文件」抛错的缺陷 | `cases/verify_optin_reachability.py` | — | **B\*** |
| LIVE2D | **2D 活载完整状态影响线（阶段 2 第五批）**：FEM `example_influence.exe --live-state-influence` 在同组位置单位集中力下逐车道/逐 BEAM 两端输出 N/My/Vz 完整向量；BridgeStudio `solve_2d(live_state_influence=True)` 解析并经 `live_state_concurrent` 接入 `load_combination`。守卫 10/10：解析负例、默认零污染、完整状态重建包络=旧活载包络、并发线性应力与审计 CLI JSON。边界：本守卫覆盖 LINEAR + METHOD=LINEAR 单车道候选，多车道联合见 MULTILANE 行，非线性仍拒绝 | verify_live_state_2d.py | — | **B\*** |
| ACTION2D | **2D 命名作用与完整状态组合（阶段 2 第六/七/八/九批）**：永久基准 + 命名温度（正/反）/沉降/附加荷载/活载分别求解并由线性叠加隔离，交 `load_combination` 完整状态组合；输出保留逐端 G/T/S/Q/L 控制状态与线性应力分量，另有 Q=0 温度+沉降对独立直接求解锚点；`bridgestudio.action_cases_2d` v1 JSON 工程 + CLI 真跑；JTG D60-2015 §4.1.5/4.1.6 基本/频遇/准永久规则模板与覆盖；活载 `impact_mode` 分离冲击，频遇/准永久不计冲击，基本组合用 `vehicle_impact_factor` 补回（显式或一致影响系数推断）。守卫 28/28 | verify_action_combinations_2d.py | — | **B\*** |
| MULTILANE | **多车道同时布载完整状态（阶段 2 第十批）**：从既有逐车道影响线对选定车道集合独立选 q/P 纵向位置后按同一联合加载求和，输出 N/My/Vz 完整状态与并发线性应力；支持 `include_impact=False` 与显式 `lane_group_factor`，CLI `--joint-lanes/--lane-group-factor/--exclude-impact`。守卫 9/9：联合 510 vs 单车道 360/150、去冲击450、组系数0.78→397.8、负例与CLI。边界：固定车道线，不是实际轮位/多轴车辆/非线性联合最值 | verify_multilane_live_states.py | — | **B\*** |
| MULTILANE3D | **3D 梁格显式多车道完整状态（阶段 2 第十二批）**：`build_box_grillage_3d` 按 `lane_ys` 为每条车道绑定真实纵梁节点链，界面可填逗号分隔中心坐标；内核 3D 完整状态影响线回显 `nodes=...`，BridgeStudio 核对并输出审计布局；4 车道联合 max/min 与同一组节点荷载直接静力解逐分量一致。守卫 17/17（无内核 CI 执行 9 项离线锚点并明确 SKIP 真跑）。边界：线车道必须落在既有纵梁节点线上，不含梁间插值、实际轮位/轮迹、面道或非线性联合最值 | verify_grillage_multilane.py | — | **B\*** |
| SURFVEH3D | **3D 车行道面实际轴列/轮位扫描（阶段 2 第十七批）**：`surface_load_3d.py` 把节点编号影响面还原为真实坐标网格，按实际轴距/轮距在非网格轮位双线性扫描并输出 Tracer；`merge_lane_cases` 按显式横向偏移合并固定车道为并排列车，不乘隐藏横向分布系数；修正 `midas_moving_load_transfer.build_surface_case` 轮位相对中心且保持在车道条带内。守卫离线 11/11、本机真跑 13/13。边界：点轮位双线性插值，不含轮迹面积分/车桥耦合/独立车道纵向位置/Midas 对拍，未自动挂入现有报告 | verify_surface_vehicle_3d.py | — | **B\*** |
| SURFVEHPIPE | **3D 实际轮位扫描接入主链与计算书（阶段 2 第十八批）**：`ModelSpec3D.surface_vehicle_cases`（Python-only，不写 `.dat`）经 `solver_3d._adapt_surface_vehicle_cases` 消费已算影响面，结果挂 `SolveResult.surface_vehicle`；`result_3d.tables()` 生成 `surface_vehicle_table`（多目标×多车型 `/_2/_3…`）；`report_3d` 新增「实际轴列/轮位影响面扫描」小节并接通 HTML/DOCX/CSV ZIP，失败项不补零，不自动判定承载力/裂缝；修复默认报告因 `not_requested` 为真误出影响面章。守卫离线 20/20、本机真跑 25/25。边界：点轮位双线性插值，不含轮迹面积分/车桥耦合/独立车道纵向最不利/Midas 对拍 | verify_surface_vehicle_pipeline_3d.py | — | **B\*** |
| SURFLANEIND | **3D 多车道独立纵向最不利叠加（阶段 2 第十九批）**：`surface_load_3d.SurfaceLaneGroup` / `independent_lane_effects` 让每条固定横向位置车道各自扫描纵向最不利车头位置后线性叠加 max/min，严格区别于 `merge_lane_cases` 的同一车头同步车队，并声明不保证多响应分量并发；`solver_3d` 适配单车辆+分组、`result_3d.tables()` 生成逐车道控制+合计行、`report_3d` 输出非同步边界并进 HTML/DOCX/CSV ZIP。守卫 `verify_surface_vehicle_3d.py` 离线 15/15、本机真跑 18/18；`verify_surface_vehicle_pipeline_3d.py` 离线 25/25、本机真跑 31/31。边界：点轮位双线性插值，不含轮迹面积分/车桥耦合/Midas 逐值对拍 | verify_surface_vehicle_3d.py / verify_surface_vehicle_pipeline_3d.py | — | **B\*** |
| SURFVTRACER | **3D 实际轮位扫描 Tracer 曲线图（阶段 2 第二十批）**：`report_3d.figure_surface_vehicle_tracer` 只消费已算 `effects.tracer`，单工况画响应-车头 x 曲线并标 max/min/控制点（速度非零加顶轴时间），独立车道分组逐车道画曲线并叠加逐车道 max/min 线性包络虚线（不伪造同步合计曲线）；`figures()` 生成同号 `surface_vehicle_tracer`/`_2…`，报告按「表→表注→图」挂接并进 HTML/DOCX，图注声明离散扫描边界、不自动判定承载力/裂缝。守卫 `verify_surface_vehicle_pipeline_3d.py` 离线 28/28、本机真跑 35/35 | verify_surface_vehicle_pipeline_3d.py | — | **B\*** |
| SURFOPTIN | **3D 实际轮位扫描工作台入口（阶段 2 第二十一批）**：`optin_spec` 车行道面面板新增 `vehicles` JSON 文本框，支持单车况与 `SurfaceLaneGroup` 多车道独立分组，严格校验 JSON/字段/`scan_y=False`/重名；`_apply_surface` 写入 Python-only `surface_vehicle_cases`（不写 `.dat`，留空清空），`_check_surface`/`apply_all` 预检拦截，`describe` 反推登记；`ui_optins` 文本框高度可配。守卫 `verify_surface_vehicle_pipeline_3d.py` 离线 35/35、本机真跑 42/42；`verify_optin_reachability.py` 153/153 | verify_surface_vehicle_pipeline_3d.py | — | **B\*** |
| TENDONGEOM | **预应力束几何转角/弧长与损失联动（阶段 2 第二十二批）**：`tendon_profile.TendonGeometry` 与 `slope/tangent_angle/arc_length/turning_angle/kinks/geometry/loss_geometry/apply_geometry_to_loss` 从 LINE/PARABOLA 控制点束线解析求真实弧长、累计切线转角（含折角），默认远端全长（保守）只覆盖 `*PRESTRESS_LOSS` 的 `THETA/X/L`，保留 `MU/K/DELTA_L` 等；`app.py` 2D 束线面板显示几何并显式勾选覆盖，纳入过期判断。守卫 `verify_tendon_profile.py` 离线 18/18、本机真跑 31/31 | verify_tendon_profile.py | — | **B\*** |
| TENDONGEOM3D | **3D 钢束几何转角/弧长与 3D 损失联动（阶段 2 第二十三批）**：`tendon_geometry.TendonGeometry3D` 与 `TendonDef.kinks/arc_length/turning_angle/geometry/loss_geometry`、`apply_geometry_to_loss` 对抛物线/空间折线解析求三维弧长与累计转角（含三维折角），默认远端全长（保守）只覆盖 `PrestressLoss3D` 的 `THETA/X/L`，保留 `MU/K/DELTA_L` 等。守卫 `cases/verify_tendon_geometry.py` 48/48 | cases/verify_tendon_geometry.py | — | **B\*** |
| MIDASMV3D | **Midas 移动荷载批量转换为 3D 实际轮位（阶段 2 第二十四批）**：`midas_moving_load_transfer.build_surface_cases` / `build_moving_load_surface_cases` 按车辆/车面/工况名称生成 `SurfaceLaneGroup`（独立纵向最不利叠加）、同步并排 `SurfaceVehicleCase` 或逐车道列表；多车道必须显式给车道中心并在车面条带内，不猜 Midas 横向布置；`MV_DIR=BOTH` 展开双向，ITEMS 折减生效，固定车道拒绝 `scan_y=True`。守卫 `cases/verify_midas_moving_load.py` 58/58，含解析面端到端 190 N 锚点 | cases/verify_midas_moving_load.py | — | **B\*** |
| TENDONAUDIT | **钢束几何与损失输入只读审计表（阶段 2 第二十五批）**：`tendon_geometry.geometry_table` 逐束列三维弧长/累计转角/折角数/投影弦长/关联损失表及表内 THETA/X/L，给出只读核对（一致（全长）/非全长或手填/l 不一致/缺表）；`result_3d.tables` 传入 `prestress_losses`，`report_3d` 钢束章挂出，不重算 σl1~σl6、不改写损失表。守卫 `cases/verify_tendon_geometry.py` 52/52 | cases/verify_tendon_geometry.py | — | **B\*** |
| TENDONAUDIT2D | **2D 控制点束线几何与损失输入只读审计表（阶段 2 第二十六批）**：`Prestress2D.tendon_profile`（Python-only/exclude）与 `tendon_profile.geometry_table_2d` 逐束列线形段/弧长/转角/折角/投影弦长及表内 THETA/X/L 只读核对，`report_2d` 挂 `prestress_loss_geometry_table`；E1/E2/F 快捷束不近似反推，不重算 σl1~σl6、不改写损失表。守卫 `verify_tendon_profile.py` 离线 19/19、本机真跑 34/34；`verify_report_2d.py` 151/151 | verify_tendon_profile.py / verify_report_2d.py | — | **B\*** |
| STAGEPC2DUI | **2D 阶段分项损失与有效预加力工作台入口（阶段 2 第二十七批）**：`app.py` 新增 `stage_loss2ddetail_opt`/`stage_force2ddetail_opt` 默认关闭开关，透传 `doc.solve(stage_loss_2d_detail=..., stage_force_2d_detail=...)`，结果区展示 `prestress_stage_loss_table`/`prestress_stage_force_table` 并纳入过期判断；非成功后中文告警不补零。守卫 `verify_prestress_loss_2d.py` 313/313 | verify_prestress_loss_2d.py | — | **B\*** |
| WORKBENCHADV | **工作台高级结果视图补齐 2D 预应力与 3D 几何审计表（阶段 2 第二十八批）**：`workbench_config` 登记真实表键并将 `tendon_geometry_table`/`prestress_loss_table`/`prestress_loss_geometry_table`/`psc_tendon_table`/`prestress_stage_loss_table`/`prestress_stage_force_table` 分组；`collect_advanced_tables` 只读 2D 表口、过滤空表；`app.py` 去重并由专业结果视图统一展示/CSV 下载。守卫 `cases/verify_workbench_ui.py` 63/63 | cases/verify_workbench_ui.py | — | **B\*** |
| STAGELOSSREF | **分项预应力损失表接入 2D/3D 阶段束 LOSSREF（阶段 2 第二十九批）**：2D `app.py` 新增 `stage_lossref2d_on`，把同一张 `*PRESTRESS_LOSS` 表挂到逐跨施工阶段束并纳入过期判断；3D `grillage_3d` 新增 `stage_tension_loss_table`、`ModelDoc` 新增 `stage_loss_json`，写 `*PRESTRESS_LOSS` + `LOSSREF=1` 且与总损失系数互斥；非法 JSON/未知键/缺 `sigma_con` 中文拒绝。守卫 `verify_stage_tension_3d.py` 106/106、`verify_prestress_loss_2d.py` 317/317、`verify_stage_tension_2d.py` 27/27 | verify_stage_tension_3d.py / verify_prestress_loss_2d.py | — | **B\*** |
| L2PROFILE | **σl2(x) 沿程分布接入求解主链与工作台（阶段 2 第三十批）**：`Solve2DResult`/`SolveResult` 增 `prestress_loss_profile` 与 `prestress_loss_profile_tables`；`solve_2d`/`solver_3d` 的 `loss_profile_detail` 接入真实结果；`ModelDoc.solve`/工作台 `wb_solver_loss_profile`/`ui_3d`/`app.py` 全通路；`report_2d`/`report_3d`/`write_2d_html` 自动成章，`l2_profile_table` 进高级结果视图。守卫 `verify_prestress_loss_profile_2d.py` 84/84、`verify_prestress_loss_profile_3d.py` 71/71、`verify_workbench_ui.py` 67/67 | verify_prestress_loss_profile_2d.py / verify_prestress_loss_profile_3d.py | — | **B\*** |
| L2PROFILE2D | **2D 阶段 σl2(x) 沿程分布闭环（阶段 2 第三十一批）**：`prestress_loss_profile_2d` 增 `lengths_from_stage_spec`/`parse_stage_profile_2d`/`stage_profile_table`，只读阶段 `STAGE<n> P<id>` 中间量与阶段束长；`solve_2d` 的 `loss_profile_detail` 同时产出非阶段/阶段沿程字段，`report_2d`/`write_2d_html`/工作台自动消费 `l2_stage_profile_table`。守卫 `verify_prestress_loss_profile_2d.py` 98/98、`verify_workbench_ui.py` 67/67 | verify_prestress_loss_profile_2d.py | — | **B\*** |
| GRILLAGEPSC | **3D 梁格阶段张拉接入 Ap/fpk 与自动 PSC 钢束辅助表（阶段 2 第三十二批）**：`grillage_3d` 增 `stage_tension_Ap_mm2`/`stage_tension_fpk_MPa`，自动生成与 `Stage3D.prestress` 同序的 `TendonDef` 并写入 `Prestress3D.Ap/fpk`（不写 .dat）；`result_3d` 自动出清单/几何审计/PSC 五表与 σpe≤0.75fpk 信息比较，报告与工作台同步；`ModelDoc` 增控件/中文校验。守卫 `verify_stage_tension_3d.py` 122/122 | cases/verify_stage_tension_3d.py | — | **B\*** |
| STAGE2DPSC | **2D 阶段张拉接入 Ap/Ep/fpk 与 PSC 信息表（阶段 2 第三十三批）**：`StagePrestressDef` 增 Python-only Ap/Ep/fpk，`build_beam_bridge`/`ModelDoc` 增控件与校验（不改 .dat）；`psc_stage_2d` 消费 `force_ok` Pe 输出 σpe/0.75fpk/梁链长度/伸长量信息表，`Solve2DResult` 新表口、报告与工作台自动展示。守卫 `verify_stage_tension_2d.py` 43/43、`verify_capability_matrix.py` 393/393 | verify_stage_tension_2d.py | — | **B\*** |
| TENDONPSC2D | **2D METHOD=TENDON 真实协同筋力接入 PSC 应力/伸长量信息表（阶段 2 第三十四批）**：`psc_tendon_2d` 新增 `evaluate_psc`/`psc_table`，按同批自动筋单元力与模型束链重建筋段长度，算 σpe=Fmed/Ap、0.75fpk 信息性比较与端力积分伸长量；`Solve2DResult.tendon_psc`/`tendon_psc_table`、2D 报告 TENDON 章和工作台「钢束 / PSC」分组同步。守卫 `verify_psc_tendon_2d.py` 35/35、`cases/verify_workbench_ui.py` 69/69、`verify_capability_matrix.py` 393/393 | verify_psc_tendon_2d.py | — | **B\*** |
| PSCPARAMS | **3D 阶段束 Ep 补齐与 Python-only PSC 参数结果失效（阶段 2 第三十五批）**：`grillage_3d` 增 `stage_tension_Ep_GPa` 写入 `TendonDef.Ep`（不写 `.dat`），`ModelDoc` 增控件/校验；真实 Ep=200 GPa 伸长量 99.11 mm。单梁/2D/3D 界面把 `doc.content_sha256` 纳入结果失效判断，Ap/Ep/fpk 变化即使 `.dat` 不变也隐藏旧结果。守卫 `verify_stage_tension_3d.py` 128/128、`verify_stage_tension_2d.py` 47/47 | verify_stage_tension_3d.py / verify_stage_tension_2d.py | — | **B\*** |
| PSCBEAM | **3D 单梁 ps_beam 自动生成 TendonDef 与 PSC 辅助表（阶段 2 第三十六批）**：`ModelDoc` 增 `Ep_GPa` 与 Ap/Ep/fpk 中文校验；`Ap_mm2>0` 时 `_build_ps_beam` 自动生成 Python-only `TendonDef`（不写 `.dat`），结果层自动出清单/几何/采样/候选/PSC 五表，报告自动成章；`Ap=0` 默认零污染。守卫 `verify_stage_prestress.py` 98/98、`verify_stage_tension_3d.py` 128/128、`verify_model_doc.py` 56/56、`verify_capability_matrix.py` 393/393 | verify_stage_prestress.py | — | **B\*** |
| STAGE2DCURVE | **2D 阶段曲线钢束 F 输入与离散束线 PSC 几何（阶段 2 第三十七批）**：`build_beam_bridge`/`ModelDoc` 增 `stage_tension_F`（写 `*STAGE_PRESTRESS F=`，默认 0 零污染），校验 |F|≤h/2 与 |e+F|≤h/2；`psc_stage_2d` 改按 ELEM 链 + E1/E2/F 离散束线长度算伸长量。守卫 `verify_stage_tension_2d.py` 60/60、`verify_capability_matrix.py` 393/393 | verify_stage_tension_2d.py | — | **B\*** |
| EQUIVPSC2D | **2D 非阶段 EQUIV 预应力 PSC 信息表（阶段 2 第三十八批）**：`psc_equiv_2d` 消费 `[PRESTRESSLOSS2D]` 的 RATIO/SPE 与模型 P/Ap/Ep，输出 Pe=P·RATIO、σpe=Pe/Ap、0.75fpk 与离散束线伸长量；`Solve2DResult` 新表口、报告损失章与工作台 7DOF/预应力分组同步，Ap=0/TENDON/默认关闭不出表。守卫 `verify_prestress_loss_2d.py` 328/328 | verify_prestress_loss_2d.py | — | **B\*** |
| FINALPRESTRESS | **FINAL=1 最终有效预应力 opt-in（阶段 2 第三十九批）**：FEM `PrestressLossInput` 增 `FINAL=0/1`，启用时 `sigmaPe`/`RATIO` 扣除 σl3/σl5/σl6 作为最终有效量；BridgeStudio `PrestressLoss2D/3D` 增 `final_effective` 并显式写 `FINAL=1`，2D/3D LOSSREF、PSC 表与检查同步。守卫 `verify_prestress_loss_2d.py` 331/331、`verify_stage_prestress.py` 102/102、FEM `test_2d` 141/141 | verify_prestress_loss_2d.py / verify_stage_prestress.py | — | **B\*** |
| STAGEEVOL2D | **2D 施工阶段龄期演化 STAGEEVOL=1（阶段 2 第四十批）**：FEM `PrestressLossInput` 增 `STAGEEVOL` 与 `computePrestressLossesAtAge`，2D `solveModel2DStages` 按 t0=首次张拉 TIME、t=后续阶段 TIME 重算 σl6 并施加 ΔPe 增量等效荷载；要求 FINAL=1/C2D=1/全部 TIME>0 且不倒退，演化期间改变轴向约束或 3D 引用均显式拒绝。BridgeStudio `PrestressLoss2D` 增 `stage_evolve` 与模型校验。守卫 `verify_prestress_loss_2d.py` 345/345、FEM `test_2d` 158/158、`test_3d` 129/129 | verify_prestress_loss_2d.py / FEM test_2d | — | **B\*** |
| STAGEEVOL3D | **3D 施工阶段龄期演化 STAGEEVOL=1（阶段 2 第四十一批）**：FEM 3D 线性 `solveModel3DStages` 与非线性 `solveModel3DStagesNonlinear` 均按首次张拉 TIME=t0、后续 TIME=t 重算 σl6 并施加 ΔPe 增量等效荷载；`PrestressLoss3D` 增 `stage_evolve`，`grillage_3d` 增 `stage_times_days`，`ModelDoc` 增 `stage_time_days` 与中文校验；缺 FINAL/C2D、C_SKIP 冲突、TIME 缺失/非正/倒退均拒绝。包含单梁与三跨梁格真实求解。守卫 FEM `test_3d` 137/137、`test_3d_nl` 99/99、`verify_stage_prestress.py` 114/114、`verify_stage_tension_3d.py` 143/143 | verify_stage_prestress.py / verify_stage_tension_3d.py | — | **B\*** |
| STAGESTATE | **STAGEEVOL=1 逐阶段当前状态留痕（阶段 2 第四十二批）**：2D/3D 线性和非线性阶段结果新增 `prestressStates`（稳定键 T&lt;t0阶段&gt; P&lt;id&gt;、t0/t、P/LOSS/PE/SPE/SL6）；2D 写 `.stage.state.txt`，3D summary 与 `[PRESTRESSSTATE]` 同源输出；BridgeStudio 新增 `prestress_stage_state.py` 只读解析/10 列状态表，2D/3D 报告、工作台分组与 app 入口自动消费，异常行校验显式拒绝。守卫 FEM `test_2d` 162/162、`test_3d` 140/140、`test_3d_nl` 100/100；`verify_prestress_loss_2d.py` 355/355、`verify_stage_prestress.py` 118/118、`verify_stage_tension_3d.py` 145/145 | verify_prestress_loss_2d.py / verify_stage_prestress.py / verify_stage_tension_3d.py | — | **B\*** |
| ACTIONCOMBOUI | **2D/3D 命名作用完整状态组合 Streamlit 入口（阶段 2 第四十三批）**：新增 `ui_action_combinations.py`，当前模型自动注入 `permanent_spec`，用户只填 actions+规则 JSON；2D/3D 结果区共享面板，复用既有 `run_action_project_2d/3d` 与 `action_combination_tables`，显示四表、下载审计 JSON/四出口计算书，模型指纹变化隐藏旧结果，边界不满足中文拒绝。守卫 `cases/verify_action_combination_ui.py` 21/21 | cases/verify_action_combination_ui.py | — | **B\*** |
| STAGEPSC | **STAGEEVOL 最后阶段 PSC 信息表（阶段 2 第四十四批）**：2D `psc_stage_2d.evaluate_state` 与 3D `tendon_geometry.evolved_psc_check_table` 只消费 `prestress_stage_state` 最后阶段当前 Pe，生成 `prestress_state_psc_table`（σpe=Pe/Ap、0.75fpk 信息性比较），不复算损失；`Solve2DResult`/`SolveResult.tables`、2D/3D 报告与工作台同源，默认未启用 STAGEEVOL 不出表。守卫 `verify_prestress_loss_2d.py` 358/358、`verify_stage_prestress.py` 120/120 | verify_prestress_loss_2d.py / verify_stage_prestress.py | — | **B\*** |
| ACTION3D | **3D 命名作用完整状态组合（阶段 2 第十三/十四/十五批）**：`action_combinations_3d.py` 把永久基准、温度折线、支座沉降、附加节点荷载与线车道活载统一为完整状态组合；沉降按自由度拆分共用 `*BOUNDARY`，避免竖向沉降连带横向位移；温度默认纵梁，活载支持逐车道/显式联合/去冲击；`bridgestudio.action_cases_3d` v1 工程 JSON/CLI 可严格校验、重建基准并输出同源审计结果；`rule_template` 自动生成 JTG D60-2015 基本/频遇/准永久规则，基本组合可显式给冲击或在显式一致车道下推断，自动冲击不猜数。守卫离线 15/15、本机真跑 26/26。边界：仅单阶段固定线性 BEAM；不含多阶段/徐变/预应力/索/非线性，3D 计算书见下一行 | verify_action_combinations_3d.py | — | **B\*** |
| ACTIONREPORT3D | **3D 命名作用组合计算书四出口（阶段 2 第十六批）**：`action_combination_report.py` 兼容 2D/3D 组合 schema，3D 结果整理为作用/最终系数/规范依据/逐梁端控制四张同源表；保留 ML[...] 联合车道、冲击口径、组系数与真实 G/T/S/L/Q 状态 ID；CLI `--report-dir` 写 HTML/DOCX/CSV ZIP，PDF opt-in。报告只读结果，不重算力学、不自动判定承载力或裂缝。守卫离线 12/12、本机真跑 14/14 | verify_action_combination_report_3d.py | — | **B\*** |
| ACTIONREPORT | **2D 命名作用组合计算书四出口（阶段 2 第十一批）**：`action_combination_report.py` 将组合结果整理为作用状态、最终系数、规则 basis、逐截面控制结果四张同源表，保留真实控制状态 ID 与去冲击口径；复用 report_3d HTML/DOCX/CSV/PDF，CLI `--report-dir/--report-pdf`。守卫 12/12（指纹稳定、HTML 内容、限行声明、三件套与 CSV 分表、非法 schema 拒绝） | verify_action_combination_report.py | — | **B\*** |

| CB3D01 | 三跨 3D 箱梁，BEAM4(EB) 严格一致 + BEAM188 差异量化 | run_cases_3d.py | compare_report.txt | B |
| CB3D02 | 3D 空间效应，同上双基准 | run_cases_3d.py | compare_report.txt | B |
| CB3D03 | 3D 斜拉桥，BEAM4 + LINK180 | run_cases_cable.py | compare_report.txt | B |
| CB3D04 | 3D 拱桥，BEAM4 + LINK180 | run_cases_cable.py | compare_report.txt | B |
| CB3D05 | 非线性成桥态 / 索长迭代（48 索，6 次收敛） | run_cable_solver_smoke.py | smoke_report.txt | **C** |
| CB3D06 | 3D 真实分布荷载（UDL） | run_cases_3d_loads.py | compare_report.txt | B |
| CB3D07 | 3D 真实分布自重 | run_cases_3d_loads.py | compare_report.txt | B |
| CB3D08 | 3D 梯形分布荷载 | run_cases_3d_loads.py | compare_report.txt | B |
| CB3D09 | 真实竖直塔柱斜拉桥 | run_cases_tower.py | compare_report.txt | B |
| CB3D10 | 非线性成桥态 vs ANSYS NLGEOM + LINK180（rtol 2e-3） | run_cases_nl.py | compare_report.txt | B |
| CB3D11 | 地锚式悬索桥成桥态 | run_cases_susp.py | cb3d11_susp_earth_nl_compare_report.txt | B |
| CB3D12 | 自锚式悬索桥成桥态 | run_cases_susp.py | cb3d12_susp_self_nl_compare_report.txt | B |
| CB3D13 | 平衡悬臂施工 5 阶段 + 自动平衡边跨（3 份报告） | run_cases_erection.py | *_nl / *_balance / *_erection_compare_report.txt | B |
| CB3D14 | 索垂度 / Ernst 等效弹模，7 组 LINK180 细索链 | run_cases_sag.py | cb3d14_cable_sag_compare_report.txt | B |
| CB3D15 | 带索自重悬索桥空缆态（H 从 354 → 3346 kN） | run_cases_sag.py | cb3d15_cable_selfweight_report.txt | **C** |
| CB3D16 | 大转动梁柱 CR 梁 vs BEAM188 + NLGEOM（9 组） | run_cases_beamnl.py | cb3d16_beam_nl_compare_report.txt | B |
| CB3D17 | snap-through 球面弧长法 vs ARCLEN + 解析锚点 | run_cases_snap.py | cb3d17_snap_through_arc_length_compare_report.txt | B |
| CB3D18 | 60m 空间钢桁架全 TRUSS vs LINK180（荷载双写：顶层 + stage） | run_cases_truss.py | compare_report.txt | B |
| CB3D19 | CR 梁刚架后屈曲 vs BEAM188 + ARCLEN | run_cases_frame.py | cb3d19_frame_postbuckling_compare_report.txt | B |
| CB3D21 | 成桥态起点全过程稳定，ANSYS 两段对标 | run_cases_completion.py | cb3d21_completion_stability_compare_report.txt | B |
| CB3D22 | 真实斜拉桥越过极值点 + 下降段（45 checks，`--check-only` 路径只跑其中 20 条） | run_cases_limit_point.py | cb3d22_limit_point_compare_report.txt | B |
| CB3D23 | 施工阶段中间态起点全过程稳定（72 checks） | run_cases_stage_state.py | cb3d23_stage_state_compare_report.txt | B |
| CB3D24 | B5 无应力曲率 κ0 vs ANSYS BEAM4 等效节点力矩（12 逐值 + 2 解析锚点） | run_cases_curvature.py | compare_report.txt | A |
| CB3D25 | 斜拉-悬索协作体系真实分担 35%（20 根斜拉索）vs ANSYS NLGEOM+LINK180；coop_ok=0 如实登记 | run_cases_combo.py | cb3d25_combo_nl_compare_report.txt | B |
| CB3D26 | B5 共转列式 κ0 小转角交叉核对 vs ANSYS BEAM188+NLGEOM 等效端弯矩（大转动只认闭式圆弧） | run_cases_curvature_cr.py | compare_report.txt | B |
| CB3D27 | 3A 双索面斜拉-悬索协作体系（`susp_planes=2`/8 根斜拉索）vs ANSYS NLGEOM+LINK180；coop_ok=0 如实登记 | run_cases_combo.py | cb3d27_combo_dual_nl_compare_report.txt | B |
| CB3D28 | 3B 双索面协作体系成桥态自洽目标力（16 轮定点迭代）coop_ok=1 vs ANSYS NLGEOM+LINK180 | run_cases_combo.py | cb3d28_combo_state_nl_compare_report.txt | B |
| CB3D30 | B2b 全桥 12 单元阶梯 κ0（My 图离散演示）vs ANSYS BEAM4 等效节点力矩（80 项逐值，相对差 0） | run_cases_curvature_fullbridge.py | compare_report.txt | B |
| CB3D29 | B1-B 内核级协作体系成桥态找形 COOP_FIND=1：内核自身 coop_ok=1 + 16 轮写回，成桥索力与 CB3D28 逐值一致（ANSYS 链沿用 CB3D28） | run_cases_combo_find.py | compare_report.txt | B |
| CB3D31 | B2c dφ-κ0 龄期松弛耦合：K0COUPLE=1 两步闭式 + FEM 真跑（8 项逐值），默认 Δφ 口径 off 基线；无商业软件按 C 档保守登记，不升能力矩阵 | run_cases_creep_kappa.py | compare_report.txt | C |
| CB3D32 | B3 3D Timoshenko 悬臂：SHEAR3D=1 闭式锚点 + ANSYS BEAM188 RECT/SHEAR 逐节点对拍（端挠度相对差 1.12e-3） | run_cases_timoshenko.py | compare_report.txt | A |

**编号跳空**：CB3D20 为预留未立项（阶段态起点已由 CB3D23 覆盖）；CB3D18 已于
2026-11-20 立项为空间钢桁架 vs ANSYS LINK180 对拍算例（补 truss 一格）。
稳定路径已由 CB3D17/CB3D22 覆盖。详见 `run_all.py list`。

## 3. 归档分层（体积以实际 `du -sh cases` 为准，ANSYS 中间文件占大头）

**最小证据集（必须保留，已入库）**
- 前处理：`.dat` / `.model.json` / `.cfg.json` / 探针参数（`.sag` / `.beam` / `.snap` / `.frame`）
- APDL：`.inp`（含 `_b4.inp`、`_nl.inp`、各阶段/子任务 `.inp`）
- FEM 结果：`.result` / `*_cable.txt` / `*_fem.csv` / `*.report.txt` / `*_stage_stability.txt`
- ANSYS 证据：`*_ansys.out`、`*_disp.csv` / `*_reac.csv` / `*_elem.csv` / `*_link.csv` / `*_spring.csv`
- 判定与复现：`compare_report.txt`（或 `*_compare_report.txt`）、`manifest.txt`、`run_log.txt`
- 回归基线：`.regression/golden.csv`

**可压缩 / 不入库（ANSYS 每次重跑再生成，`.gitignore` 已排除）**
`.rst` / `.full` / `.emat` / `.esav` / `.DSP` / `.mntr` / `.ldhi` / `.rdb` /
`.db` / `.r001` / `.arc` / `.stat` / `.err` / `.log`
这些占 261 MB 的大头。若需把归档整体搬机，建议只打包「最小证据集」，
ANSYS 二进制结果按算例单独压缩、不放进 git。

**结果形态不统一的事实**（不要当成缺失）：
- 2D 五例的 FEM 结果是 `.result`；
- 3D 线性算例是 `*.report.txt` + `*_disp/_reac/_elem.csv`；
- 非线性 / 探针算例是 `*_cable.txt`、`*_fem.csv`、`.sag` / `.snap` / `.beam` / `.frame`；
- CB3D05 / CB3D15 为 C 档，无 `.result`、无 APDL（已在各自报告写明）。

## 4. 已知口径更新

CB3D21 报告首版生成于 2026-11-15，文末「起点不同源缺陷待修 / B3 仍 P」在
第 22 次收口（2026-11-16）后已过时；报告末尾的更新说明保留原文作历史证据，
不改任何冻结数值。

**该说明现在由报告生成脚本产出**（`run_cases_completion.compare_report`），
不再是手工追加 —— 手工追加的内容一重跑归档就没了，2026-12-11 重刷时实测
丢过三次（CB3D05 / CB3D21 / CB3D22）。CB3D15 的同类注记也已回填进
`ansys_bridge_sag.bridge_report()`（见 ENGINEERING_STATUS.md 第 61 条 (b)(i)）。
