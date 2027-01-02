# BridgeStudio — 自然语言驱动的桥梁设计与施工计算软件

> 目标：结合 FEM-Eigen C++ 求解内核，构建一套覆盖「自然语言建模 → 有限元求解 →
> 规范设计验算 → 成果输出」全流程的桥梁设计、施工计算软件。
> 追求两个极致：**处理问题的深度**（非线性成桥态、施工全过程、规范全自动验算）
> 与**速度**（稀疏模态/屈曲求解 O(n·k)、参数即时重算、自然语言分钟级建模）。

## 项目组成

| 部分 | 位置 | 说明 |
|---|---|---|
| BridgeStudio（本仓库） | `D:\AI-work\BridgeStudio` | 前处理 + 界面 + 规范验算 + 成果输出 |
| FEM-Eigen 求解内核 | `D:\AI-work\FEM-Eigen` | C++/Eigen，git 管理，独立演进 |
| 归档（不再投入） | `D:\AI-work\前处理\fe_nl_preprocessor` | NL-FE 原型，本项目的前身 |
| 归档（不再投入） | `D:\AI-work\前处理\explore-x20` | X20 原型，多格式导出器的来源；接入约定见 `X20_接入约定.md` |

> **跨机提示**：2026-10-28 是换机交接点（FEM-Eigen 早期由 `FEM-Eigen Dev` 提交 47 次，
> 此后为 `Ygtan`）。上表两个「归档（不再投入）」目录**在本机不存在**，不要按旧路径找。
> 本机现存的历史副本（备份 / 导出包 / 独立包）与换机后最小复现步骤见 **`REPRODUCE.md`**；
> paths 解析统一走 `cases/env_config.py` + `cases/config.local.json`。
> **2026-12-01 MIDAS 状态（含 B 类 3D）**：2D 平面梁 10 个算例（含 CB05 弹性支承）与 3D 线弹性静力 10 个算例已完成第三方数值对拍（2D 10/10 PASS、3121 项；3D 10/10 PASS、3198 项；均 0 失败），详见 `cases/midas_validation_report.md`；施工/成桥态、非线性路径与自定义动力单元仍未逐项对拍。
> **2026-12-16 阶段 0 可信修复**：单梁/2D/3D 界面改用独立作业目录；求解器必须返回 0 且结果结构、数值有限才接受，失败不再继承旧 `.result`；每次作业写出输入/求解器/输出哈希清单。`BeamCombo` 已纳入活载轴力 `NMin/NMax`，各分量包络角点明确标为保守上界（不是并发设计值）；`Check.status` 区分通过/提示/不通过/说明，说明项不再计入通过。Midas 客户端恢复 TLS 校验，Word 路径改走环境变量；FEM 直接输入开始拒绝重复/非有限编号。守卫见 `verify_reliability_hardening.py`。
> **2026-12-16 阶段 1 第一批契约**：`ModelDoc` 工程文件升为 `bridgestudio.project` v2，声明输入单位、规范内容 SHA-256 和来源血缘；v1 可迁移，v2 默认拒绝被改动但未更新哈希的内容，保存采用原子替换。单梁/2D/3D 共用 `artifact_lineage.py` 写运行清单，2D 也记录求解器与同批产物；`SolveResult.to_dict` / `Solve2DResult.to_dict` 携带结果模式 v2 并回验清单哈希。界面侧栏可保存/打开工程文件。守卫见 `verify_phase1_contracts.py`。
> **2026-12-16 阶段 1 第二批基础**：界面每次重绘回验结果清单，求解器二进制、结果/附件或分析选项变化会隐藏旧缓存；MCT/APDL 导入的 `ModelSpec3D` 显式网格另存为 `bridgestudio.imported_model` v1 工程包，保留来源文件哈希、提示/告警与完整 `.dat` 可逆往返，并可在三维互导面板重新打开和试算。
> **2026-12-17 阶段 2 第一批**：新增 `load_combination.py` 完整状态多作用组合引擎。每个作用输入是“同一加载布置下完整 N/My/Vz 向量”，按多个永久系数和多个可变作用完整状态笛卡尔积组合，输出各分量控制值、永久系数和实际参与的状态 ID；不把不同位置的边际极值拼成伪并发。支持 `bridgestudio.effect_states` v1 JSON 批处理。现有恒载+汽车硬编码路径保持兼容；待内核输出逐位置完整状态后直接接入，当前角点仍只标保守上界。守卫见 `verify_load_combination.py`。
> **2026-12-17 阶段 2 第二批**：FEM-Eigen `example_3d_grillage.exe --live-state-influence` 显式输出单车道逐位置 N/My/Vz 完整状态影响线（默认运行产物不变）；BridgeStudio `fem_eigen_3d.solve_live_state_influences()` 读回，`live_state_concurrent.py` 按同一加载布置把完整向量转成上下缘正应力/signed shear 并发状态并接入完整状态组合引擎，支持命令行审计 JSON。该能力仅覆盖线性成桥单车道模型；多车道同时布载、非线性承载力和 von Mises 精确最值仍不冒称覆盖。
> **2026-12-17 阶段 2 第三批**：2D 一次线性静力 `METHOD=TENDON` 的自动筋单元结果已正式进入产品层：`solve_2d` 将内核生成的筋单元从原始梁单元中分离，保留纯梁 `final_beam`，单独输出 `res.tendon` 筋力与闭合校验，并进入四出口计算书；三跨连续梁不再把 90 根自动筋误报成 180 条梁端内力。已用单跨解析 κ 公式验证协同筋力；边界仍为一次线性静力，不是时变施工阶段/规范设计闭环。
> **2026-12-17 阶段 2 第四批**：预应力束控制点线形第一版落地。`tendon_profile.py` 支持沿梁链里程 `s`、相对形心向上为正的偏心 `e`、分段 `LINE/PARABOLA` 与附加矢高 `sag`；旧 `E1/E2/F`（向下为正）可无损转换。2D 分项损失面板可选控制点表、实时预览并校验范围/段型；内核 `*PRESTRESS PROFILE=` 接收逐梁节点偏心并覆盖快捷参数，仅支持 `METHOD=TENDON`。首版不在梁单元内部追加独立筋节点，暂不做 ARC 或图形拖拽。
> **2026-12-17 规范日照温度梯度（2D/3D）**：新增 `temperature_gradient.py` 统一 JTG D60-2015 §4.3.12 的 `T1→T2→0` 折线、铺装预设、反温差 `×-0.5`、程序 `A=T2深度 / B=归零深度 A_std` 映射、箱形/工形/圆截面及 3D 梁格纵梁的 `*TEMP_SECTION` 宽度剖面。工作台「高级输入 → 边界与荷载」2D/3D 共用同一入口，阶段模型写 `*STAGE_TEMP_PROFILE`；2D/3D 导出、阶段、计算书与内核真跑由 `cases/verify_temperature_gradient.py` 守卫。Midas 现有 GTMP 对拍仍是线性梯度，未冒称双折线逐值对拍完成。
> **2026-12-17 阶段 2 第五批（2D 活载完整状态）**：FEM-Eigen `example_influence.exe --live-state-influence` 写出逐车道、逐 2D BEAM 两端的 N/My/Vz 完整状态影响线；`solve_2d(..., live_state_influence=True)` 读回并由 `live_state_concurrent.py` 生成同一加载布置的完整 `EffectState`，接入现有 `load_combination.py` 并发线性应力组合。默认关闭；仅支持 2D 线性静力 + `METHOD=LINEAR` 车道，非线性显式拒绝；多车道同时布载、非线性泛函与 Midas 移动荷载对拍仍是边界。守卫 `cases/verify_live_state_2d.py`。
> **2026-12-17 阶段 2 第六批（2D 命名作用与完整状态组合）**：新增 `action_combinations_2d.py`，把无阶段 2D 线性基准（永久作用）与命名活载、正/反日照温度梯度、支座沉降、附加节点/单元荷载分别求解；利用线性叠加隔离可变作用并保留每个控制结果的 `G/T/S/Q` 状态 ID，交现有完整状态组合引擎。`CombinationRule` 系数仍由调用方显式给出并记录 basis；支持原子 JSON 输出。守卫 `cases/verify_action_combinations_2d.py`，覆盖 Q=0 时温度+沉降包络与独立直接求解逐端一致。
> **2026-12-17 阶段 2 第七批（2D 作用组合 JSON 工程与 CLI）**：`action_combinations_2d.py` 新增 `bridgestudio.action_cases_2d` v1 工程契约、严格字段/版本校验、`action_project_to_dict` / `load_action_project_2d` / `run_action_project_2d` 与 CLI `python action_combinations_2d.py project.json -o result.json`。工程师可在 JSON 中显式列出永久基准、命名作用、正反温差/沉降/荷载状态及带 basis 的组合规则，输出逐截面完整状态组合审计 JSON；未知名、未来版本、非法作用/荷载格式显式拒绝。守卫扩至 13/13。
> **2026-12-17 阶段 2 第八批（JTG D60-2015 基本组合规则模板与覆盖）**：`action_combinations_2d.py` 新增 `jtg_d60_2015_basic_rules()` / `JtgRuleBook` 与 JSON `rule_template`：按 §4.1.5 自动生成安全等级（1.1/1.0/0.9）、永久作用 1.2/1.0、主导/伴随可变作用（γQ1=1.4、ψc=0.75、风 1.1、γLj=1.0）和支座变位 0.5/1.0 的组合规则，支持按最终系数覆盖并把覆盖写入 basis；默认枚举每个非支座变位作用为主导，也可指定 leading_actions。第八批当时因活载冲击口径未分离而只开放基本组合。
> **2026-12-17 阶段 2 第九批（活载冲击分离 + JTG 频遇/准永久组合）**：`generate_linear_response_states(..., include_impact=False)` 从车道总系数中除掉冲击系数，保留其余横向/车道系数；`LiveLoadAction2D.impact_mode='exclude'` 可生成不计冲击活载状态。新增 `jtg_d60_2015_frequent_rules()` / `jtg_d60_2015_quasi_rules()` 与 `rule_template.limit_state=basic/frequent/quasi/all`：频遇 Q=0.7、准永久 Q=0.4，人群 0.4、风 0.75、温度梯度 0.8、其他 1.0；含冲击活载用于频遇/准永久会被拒绝。基本组合 + 不计冲击活载须给 `vehicle_impact_factor`（或从所有车道一致显式 impact 推断）；自动冲击系数需由内核计算后显式传入。守卫 28/28。
> **2026-12-17 阶段 2 第十批（多车道同时布载完整状态）**：`live_state_concurrent.py` 新增 `generate_multilane_response_states()` 与 `multilane_stress_envelope()`：对选定车道集合的同一线性泛函，每条车道在自身影响线同号区布置 q、在自身峰值位置布置 P，再把同一联合加载下的 N/My/Vz 向量求和并乘显式 `lane_group_factor`（多车道横向折减/偏载由调用方给）；支持 `include_impact=False` 去冲击。CLI 新增 `--joint-lanes 0,1|all --lane-group-factor X --exclude-impact`。守卫 `cases/verify_multilane_live_states.py` 9/9：联合 max My=510（单车道 360/150）、去冲击 450、组系数 0.78→397.8、并发应力与负例。仍非实际车轮/多轴车辆横向轮位模型。
> **2026-12-17 阶段 2 第十一批（2D 命名作用组合计算书四出口）**：新增 `action_combination_report.py`，把 `ActionCombinationResult` 整理为同源 `Report`：作用与完整状态表、规则最终系数表、规范/覆盖依据表、逐截面控制结果表（保留 `G/T/S/Q/L` 真实控制状态 ID，禁止边际角点冒充并发），并复用 HTML/DOCX/CSV/PDF 渲染器。`action_combinations_2d.py project.json -o result.json --report-dir out/report [--report-pdf]` 可一次输出 JSON 与计算书；`write_action_combination_report(..., pdf=False)` 默认三件套、PDF 明确 opt-in。守卫 `cases/verify_action_combination_report.py` 12/12。
> **2026-12-18 阶段 2 第十二批（3D 梁格显式多车道完整状态）**：`grillage_3d.build_box_grillage_3d` 新增 `lane_ys/lane_impacts`，每条显式车道必须绑定真实纵梁节点链，界面参数面板可填逗号分隔的车道中心 y；不再用 `lane_count/reduction/eccentricity` 把多车道压成一条中线。FEM-Eigen 3D 完整状态影响线逐车道回显 `nodes=...`，BridgeStudio 严格核对节点链并写入审计 JSON；4 条车道联合 max/min 状态与同一组节点荷载直接静力求解逐分量一致。守卫 `cases/verify_grillage_multilane.py` 本机真跑 17/17。边界：仍是落在纵梁节点线上的线车道，不含梁间插值、实际轮位/轮迹、面道或非线性联合最值。
> **2026-12-18 阶段 2 第十三批（3D 命名作用完整状态组合）**：新增 `action_combinations_3d.py`，在单阶段一次成桥线性 BEAM 模型上求解永久基准、温度折线、支座沉降、附加节点荷载与线车道活载，并交 `load_combination` 做 `N/My/Vz` 及线性应力的完整状态组合。温度默认只施加到带宽度剖面的梁格纵梁；支座沉降若原约束跨多个自由度共值则按自由度拆行，避免仅竖向沉降连带横向位移；活载支持逐车道候选或显式多车道联合、冲击包含/排除。完整 `G/T/S/L/Q` 状态与直接静力叠加逐分量对拍，守卫 `cases/verify_action_combinations_3d.py` 本机真跑 16/16。边界：仅单阶段固定线性 BEAM，不含多阶段/徐变/预应力/索单元/非线性；附加荷载只收节点荷载；自动规范规则模板留后续批次。
> **2026-12-18 阶段 2 第十四批（3D 作用工程 JSON 与 CLI 审计）**：新增 `bridgestudio.action_cases_3d` v1 工程契约，把完整 `ModelSpec3D`、四类命名作用与显式 `CombinationRule` 固化进 JSON；`action_project_to_dict` / `load_action_project_3d` / `run_action_project_3d` 与 CLI `python action_combinations_3d.py project.json -o result.json --work-dir work` 一键重跑并写逐梁端审计结果。严格拒绝未知字段、未来版本、重复作用/规则、缺失 temp/load/settlement 字段、非法 live 联合参数、规则未显式列出的作用以及阶段/非 BEAM 基准；回读后的 ModelSpec3D 生成 `.dat` 与内存基准逐字节一致。作用工程守卫现扩至离线 15/15、本机真跑 26/26（工程 CLI 与内存包络逐分量、控制状态 ID 同源）。3D 作用组合计算书留后续批次。
> **2026-12-18 阶段 2 第十五批（3D JTG D60-2015 组合规则模板）**：`action_combinations_3d.py` 提供 `jtg_d60_2015_basic_rules` / `jtg_d60_2015_frequent_rules` / `jtg_d60_2015_quasi_rules` 与 `categories_from_actions`，直接复用 2D 同一系数内核；工程 JSON 的 `rule_template` 支持 `basic/frequent/quasi/all`、安全等级、主导作用、`coefficient_overrides` 与 `vehicle_impact_factor`。频遇/准永久要求活载 `impact_mode='exclude'`；基本组合使用去冲击状态时可显式给冲击系数，或在各车道系数显式且一致时推断，遇到内核自动冲击（impact=1）不猜数；所有生成规则仍显式记录系数与规范 basis。守卫 `cases/verify_action_combinations_3d.py` 离线 15/15、本机真跑 26/26，模板工程经 CLI 真跑生成 `JTG_D60_2015_ULS__Q` 与 §4.1.5 依据。边界：仍只支持单阶段固定线性 BEAM，尚无 3D 作用组合计算书与设计验算联动。
> **2026-12-24~12-26 阶段 C 第一~三组（G22 只受拉 / RC 裂缝宽度 / 地震等效静力 / 2D TENDON 主次弯矩）**：详见 `使用说明.md` 附录；Mid as 原生 `/db/LCOM` 组合表在线逐值对拍 3/3 PASS，反应谱 `/db/SPFC+/db/SPLC` 契约层与在线阻塞证据分离；施工图级连续梁在线对拍（单工况 + 设计组合 + 活载挠度）落地。
> **2026-12-28~12-29 工程化与布局重构（B 组）**：ruff 工程化（真实缺陷修复 + pytest 骨架 + CI 锁定）；仓库分层迁移——互操作层 20 模块入 `bridgestudio/interop/`、solve/result/report/spec/ui 分包 + 根 shim（B3b/B3c），81 个守卫脚本入 `scripts/verify/`，`mct_io.py`（5941 行）拆三子模块；独立包补全 solver DLL 闭包并验证干净 PATH 启动；CI 跨平台修复（指纹行尾、Python 3.11、离线守卫 solver 无关）；JTG 3362 §4.3.4 箱梁翼缘有效宽度可审查报告层与 JTG D60 §4.3.7 疲劳荷载应力幅通道落地；x20 契约弹性支承/ALPHA 行为升级。
> **2026-12-29~12-30 评审建议 C 组与 B-8 血缘（`评审建议落实对照表.md`）**：C-10 商业对拍证据账本（版本化 schema、六项必填、声明值与原文逐字一致、缺口如实入账 + 防伪造守卫）；C-9 AI 可审查变更方案契约（explicit/inferred/default/missing 逐字段标注 + 界面采纳记录）；B-8 控制结果血缘统一契约 `ControlTrace`（定位阶段/工况/车辆位置/单元/纤维，完整性门禁止缺失项冒充「校核完成」）与真实 `SolveResult` 自动派生。
> **2026-12-30 B-5 C ABI v1.1 / B-6a / B-7a**：FEM-Eigen 稳定 C ABI（`fem_eigen_c.dll`：3D 线性 + 3D 几何非线性施工阶段，产物与 exe 逐字节一致、诊断 JSON 结构化、异常不跨 ABI）+ Python ctypes 客户端；B-6a 逐阶段损失/张拉历史/截面形成时间轴（`STAGEEVOL=1`）；B-7a 面道多车道同位置并发完整状态与统一组合。缺口专项恢复证据字段、2D 血缘表与输出对账枚举。
> **2026-12-30~12-31 B-6 内核主线（主次弯矩/组合截面/粘结滑移/累计裂缝）**：`SECONDARY=1` 仅预应力工况真跑回算逐梁端 M_1=Σ(−Pe·e_pn)、M_p2=M_r−M_1（JTG 3362 §6.1.6）；`COUPLE=1` 活跃钢束平行轴并入 EA/EIy，`EY=/EYPROFILE=` 水平偏心再并入 EIz/GJ 并按 Eeff(t) 折减混凝土；`BOND=1` 8×4 Gauss 纤维开裂比 ρcr + 双线性 bond-slip 固定点迭代折减钢束组合刚度；`CRACKHIST=1` 受拉开裂不可逆跨阶段累计包络（RHOHIST）。全部 opt-in，默认逐位不变；B-6d 修存量缺陷（非水平偏心阶段未保存 Iz）。
> **2026-12-31 B-7b 索承全并发与 B-8 全报告逐条血缘（阶段 1–7）**：`*CABLE_BRIDGE LIVE_STATE=1` 成桥态一致切线刚度下逐车道×逐梁端 N/My/Vz 影响线（`[GIRDER_LIVE_STATE]`），同车头位置多车道并发完整状态与恒载组合，CB3D05 双塔三跨真内核端到端（128 断面、16640 并发状态）；B-8 阶段 1–7：Check×血缘族绑定（源头声明 + 显式注册表、五态如实）、应力/承载力并发路径源头声明、B-6 主线三项进工程校核章、2D PSC 闭环与裂缝宽度对称接入——HTML/DOCX/PDF 计算书逐条「血缘」列，没验算的条目如实写「未校核完成」。守卫 `verify_report_trace_binding.py` 51/51。
> **2026-12-31 C ABI v1.2（2D 线性）**：`fem_eigen_c_solve_2d` 与 `example_mixed.exe` 同一 `readModel2D + solveModel2D + writeResult` 内核入口，`.result` 逐字节一致；ctypes 客户端 `solve_2d` 并修复 `version` 字段少调用括号的既有缺陷；守卫 `verify_c_abi.py` 27/27。至此 C ABI 稳定面覆盖 3D 线性 + 3D 非线性 + 2D 线性。
> **2027-01-01 守卫全景扫描与回归修复**：固化 `cases/guard_sweep.py`（本地实跑 guards.yml 全部 157 条命令、完整命令行含参数、串行结论为准 + `--jobs` 仅初筛的并行边界如实标注），工具契约守卫 `verify_guard_sweep.py` 15/15 进 CI；全景暴露并修复三类被「CI 无内核 SKIP」掩盖的问题——B-7b 引入的 `fem_eigen_cable` 未初始化变量（真内核下全部索承 3D 求解崩溃的生产级回归）、MCT 导入 solve-ready 适配（16 项守卫转绿）、live_state_2d 过期断言；stage_nl 存量专项收口（C ABI 未收敛照常回读已写出结果、单索固定端奇异如实登记不冒充未命中、重力改阶段语义）。全景最终 157 条除预期流程态外全部真实 PASS；`程序分类清单.md` 100% 覆盖。
> **2027-01-01 疲劳 S-N 数据源与 Palmgren-Miner**：新增 `fatigue_sn.py`（ASTM E1049-85 雨流计数、显式 S-N 曲线 `SNCurve` 不内置规范细节类别、交通通过次数 `traffic_cycles`、Palmgren-Miner 线性累积损伤），`fatigue_d60.evaluate` 新增 opt-in 参数 `sn_curve`/`traffic`/`damage_limit` 挂接 `fatigue_miner_table` 与判定级 Check，缺数据源如实拒绝、默认零污染；守卫 `cases/verify_fatigue_sn.py` 57/57。边界：等幅近似 + 线弹性应力幅 + 线性 Miner，不含平均应力修正、次序效应、裂纹扩展与 PSC 预应力筋应力幅，未与 Midas 疲劳逐值对拍。
> **2027-01-01 疲劳变幅应力谱（第 221 条续）**：`fatigue_d60.evaluate(..., spectrum=True)` 对模型 II/III 用逐车头位置弯矩时程换算应力时程做 ASTM E1049-85 雨流计数，产出单次通过变幅谱 `spectrum` 与 `fatigue_pass_spectrum_table`；`fatigue_sn.attach_traffic_damage` 检测到变幅谱后按逐档 `n_pass·n_total` 累计 Miner（`miner.method='rainflow_spectrum'`）并出 `fatigue_spectrum_miner_table`，模型 I 无逐位置时程或谱被拒绝时如实拒绝、不退回等幅近似；默认零污染。守卫 `cases/verify_fatigue_sn.py` 77/77。边界：单次通过谱、线弹性应力幅 + 线性 Miner，不含平均应力修正、次序效应、裂纹扩展与 PSC 预应力筋应力幅，未与 Midas 疲劳逐值对拍。
> **2027-01-01 B-8 阶段 9 疲劳计算书与血缘**：`report_2d` 新增疲劳章（与 HTML 同源四出口，默认零污染）且 `ok`/`fail` 的疲劳判定条目进 2D 工程校核章；`result_trace.fatigue_traces_2d` 逐端派生 `2D-疲劳应力幅` / `2D-疲劳累积损伤` 血缘并注册两族（动态模型名前缀 + Miner 精确名），`derive_traces_from_result` 自动覆盖；`stress_range_only` 无判据不进校核章、不产生血缘。守卫 `verify_report_trace_binding.py` 67/67、`verify_fatigue_sn.py` 80/80。
> **2027-01-01 B 类 PSC 疲劳应力幅（第 224 条）**：`fatigue_d60.evaluate` 对含预应力束模型不再整章拒绝，改按 JTG 3362 §6.4.4-11 线性差分 Δσ=ΔM/[(Ap+As) z] 输出受拉预应力筋+普通钢筋应力幅（z 取成桥恒载 |M_G| 与同向 |M_p2| 状态内力臂、≤0.87h0，M_p2 取 psc_crack.Mp2 或同批 psc_secondary 分离值）；缺 psc_crack/Ap/Np0/ep 或 Mp2 拒绝不补零，变幅雨流谱与 Miner 复用同一 (Ap+As)z 分母，F 仍 evaluated_check_only 并列未验清单；守卫 `verify_fatigue_sn.py` 92/92。边界：恒载内力臂固定差分，不含 A 类/全预应力抗裂与平均应力修正，未与 Midas PSC 疲劳逐值对拍。
> **2027-01-02 全预应力 / A 类 PSC 疲劳应力幅（第 229 条）**：`fatigue_d60.evaluate` 按 `psc_crack["crack_class"]` 分流，全预应力 / A 类走未裂截面线弹性 Δσp=(Ep/Ec)·ΔM·|e_p0|/I0（另列混凝土边缘 Δσc=ΔM/W0，W0 取同批 ElemTypeDef WT/WB、不做孔道换算折减），需 `psc_crack` 显式给 Ep/Ec/I0_mm4/e_p0_mm；缺参或未知 crack_class 整章拒绝，全预应力无普通纵筋（As=0）仍可算；显式限值、Miner、模型 III 变幅谱、B-8 逐端血缘（fiber=tendon）与 2D 校核章绑定同源接入，未裂截面 / B 类混用两表并存；默认零污染。守卫 `cases/verify_fatigue_sn.py` 111/111。边界：未裂截面平截面假定、不含平均应力修正与应力比 ρ，未与 Midas 疲劳逐值对拍，不升格能力矩阵。
> **2027-01-02 车队混合谱叠加（第 230 条）**：`fatigue_d60.evaluate` 新增 opt-in `fleet=[{name, share, axles_kN, spacings_m}, ...]`（仅车辆模型 II/III；模型 I 为等效车道荷载、无车辆轴列显式拒绝）：各车型按自身显式轴载/轴距逐车头位置扫描（逐端取最不利车道/标签）→ 按同一应力换算口径（RC / B 类 / 全预应力·A 类）→ ASTM E1049-85 雨流计数得单次通过谱，产出 `fleet` 键与 `fatigue_fleet_spectrum_table`；占比之和必须为 1（容差 1e-6，不自动归一化），缺参 / 未知键 / 占比不闭合整章拒绝。挂接 `sn_curve` + `traffic` 时 `fatigue_sn` 按 `n = 占比 × 总通过次数 × n_pass` 逐车型逐档叠加 Miner 损伤（`method='fleet_spectrum'`，优先于单次通过谱），追加 `fatigue_fleet_miner_table`、判定条目、B-8 逐端血缘（`load_case` 标车队混合谱）与 2D 校核章绑定、作用清单 F 注记同步；默认零污染。守卫 `cases/verify_fatigue_sn.py` 133/133。边界：占比与轴载由使用方显式给出、不内置车队统计；不含平均应力修正与应力比 ρ、次序效应与连接细节，未与 Midas 疲劳逐值对拍，不升格能力矩阵。
> **2027-01-02 Goodman 平均应力修正（第 231 条）**：`fatigue_sn` 新增 opt-in Goodman 线性修正 Δσ_eq=Δσ·σ_u/(σ_u−max(σ_m,0))（σ_u 必填不内置材料强度；σ_m=谱档均值+显式常值平均应力，可标量或按 `"<单元>.<端>"` 映射、缺端拒绝；σ_m≤0 不折减、σ_m≥σ_u 拒绝）：`goodman_equivalent` / `goodman_contract` / `miner(..., goodman=)` / `evaluate_history(..., goodman=)` / `attach_traffic_damage(..., goodman=)` 与 `fatigue_d60.evaluate(..., goodman=)` 贯通等幅、变幅雨流谱、车队混合谱三通道（须与 `sn_curve` + `traffic` 同给，否则整章拒绝）；逐档以 Δσ_eq 反查 S-N，新增 `miner.goodman`、逐档 `delta_sigma_eq_MPa`/`mean_total_MPa` 与 `fatigue_goodman_table`，血缘参数/假设/位置、判定条目注记、作用清单 F 注记与 HTML 表同步；默认不启用、零污染。守卫 `cases/verify_fatigue_sn.py` 158/158。边界：仅 Goodman 线性修正（不含 Gerber/Smith 或平均应力斜线修正），σ_u 与常值平均应力由使用方显式给出，未与 Midas 疲劳逐值对拍，不升格能力矩阵。
> **2027-01-03 2D 施工阶段循环退化（内核 opt-in `*STAGE FATIGUE=1` + `*FATIGUE2D`，C ABI v1.3）**：FEM-Eigen 2D 施工阶段按 Miner 线性损伤 `D=Σn_i/N_i` 折减 `E_eff=E·(1−D)`（S-N 两段折线 + 截止限与 `fatigue_sn.SNCurve` 同源，曲线与逐单元应力谱档全部由输入显式给出），逐阶段逐单元写出 `[FATIGUE2D]` 明细；C ABI 新增 `fem_eigen_c_solve_2d_stage`（v1.3.0，ABI 主版本仍 1，与 `example_stage.exe` 逐字节一致）。BridgeStudio 侧 `BridgeSpec.fatigue_2d` + `Stage2D.fatigue` → `solve_2d` 追加 `--fatigue-detail` 并读入 `res.kernel_fatigue`（表 `kernel_fatigue_tables()`），校验与内核同口径、默认零污染、与 `backward_stages` 互斥。唯象刚度折减，未含平均应力修正/次序效应/裂纹扩展，不构成规范疲劳验算合格判定、不升格能力矩阵。守卫 `cases/verify_kernel_fatigue_2d.py` 46/46、`cases/verify_c_abi.py` 38/38。
> **2026-12-18 阶段 2 第十六批（3D 命名作用组合计算书四出口）**：`action_combination_report.py` 现同时识别 `bridgestudio.action_combination_2d` 与 `action_combination_3d`，对 3D 结果生成作用/最终系数/规范依据/逐梁端控制结果四张同源表，保留 `ML[...]` 联合车道、冲击口径、组系数和真实 `G/T/S/L/Q` 状态 ID；报告只读已算结果，不重新求解、不作承载力或裂缝合格判定。`action_combinations_3d.py` CLI 新增 `--report-dir / --report-stem / --report-max-rows / --report-pdf`，默认输出 HTML/DOCX/CSV ZIP，PDF 显式 opt-in。守卫 `cases/verify_action_combination_report_3d.py` 离线 12/12、本机真跑 14/14；既有 2D 计算书守卫 12/12。
> **2026-12-18 阶段 2 第十七批（3D 车行道面实际轮位扫描）**：`surface_load_3d.py` 新增 `surface_from_nodes` / `vehicle_effects` / `merge_lane_cases` / `vehicle_table`：把 `*LANE_SURFACE_3D` 的节点编号影响面按真实坐标还原为规则网格，按 `SurfaceVehicleCase` 的实际轴距/轮距在非网格轮位做双线性扫描并输出 Tracer；多车道并排列车显式写实际轮位，不乘隐藏的 `lane_count/reduction` 横向分布系数。同步修正 `midas_moving_load_transfer.build_surface_case`：轮位 `dy_m` 一律相对车辆中心，`lane_y` 仅作车道中心/扫描区间基准，固定或扫描后车轮均留在车道条带内，轮距大于车宽显式拒绝。守卫 `cases/verify_surface_vehicle_3d.py` 离线 11/11、本机真跑 13/13（真实 3D 影响面 7×5 网格 + y=1.5 m 非网格轮位与手算一致）。边界：点轮位双线性插值，不含有限轮迹面接触积分、车桥耦合、各车道独立纵向最不利位置或 Midas 移动荷载对拍。
> **2026-12-18 阶段 2 第十八批（3D 实际轮位扫描接入主链与计算书）**：`solver_3d.solve()` 在影响面结果之后调用 `_adapt_surface_vehicle_cases()`，直接消费 `res.influence_surface` 已算出的 η 网格，按 `model.surface_vehicle_cases`（Python-only，不写 `.dat`）逐「响应目标 × 车辆工况」扫描并挂到 `SolveResult.surface_vehicle`：无工况 `not_requested`、无可用影响面 `unavailable`、非法工况单独 `error/partial` 且不补零。`result_3d.tables()` 生成 `surface_vehicle_table`（多目标×多车型顺延 `/_2/_3…`），`report_3d` 在「车行道面影响面」章新增「实际轴列/轮位影响面扫描」小节并接通 HTML/DOCX/CSV ZIP；同时修复默认 3D 报告因 `{'status':'not_requested'}` 为真而误出「车行道面影响面」章的问题。守卫 `cases/verify_surface_vehicle_pipeline_3d.py` 离线 20/20、本机真跑 25/25（2 目标 × 2 车型、非网格 y=1.5 m 与手算一致、失败项保留、三出口与零污染）。边界不变：点轮位双线性插值，不含轮迹面积分、车桥耦合、独立车道纵向最不利或 Midas 对拍；报告只展示已算响应，不自动判定承载力、裂缝或正常使用是否合格。
> **2026-12-18 阶段 2 第十九批（3D 多车道独立纵向最不利叠加）**：`surface_load_3d.py` 新增 `SurfaceLaneGroup` / `independent_lane_effects()` / `independent_lane_table()`：每条车道固定横向位置（`scan_y=False`），各自独立扫描取自身纵向最不利车头位置，再按同一响应目标线性叠加 max/min；明确区别于 `merge_lane_cases()` 的同一纵向车头同步车队，不乘隐藏横向分布系数，也不保证不同响应分量并发。`solver_3d._adapt_surface_vehicle_cases()` 兼容单车辆与多车道分组，`SolveResult.surface_vehicle` 记录 `kind` 和逐车道结果；`result_3d.tables()` 生成逐车道控制 + 合计行表，`report_3d` 在「实际轴列/轮位影响面扫描」小节输出「多车道独立纵向最不利叠加」表与边界，仍不自动判定承载力/裂缝。守卫 `cases/verify_surface_vehicle_3d.py` 离线 15/15、本机真跑 18/18；`cases/verify_surface_vehicle_pipeline_3d.py` 离线 25/25、本机真跑 31/31（含 2 目标 × 2 车型 + 1 独立车道分组，真实影响面逐车道包络之和与手算一致）。边界：点轮位双线性插值，不含有限轮迹面接触积分、车桥耦合或 Midas 移动荷载逐值对拍。
> **2026-12-18 阶段 2 第二十批（3D 实际轮位扫描 Tracer 曲线图）**：`report_3d.py` 新增 `figure_surface_vehicle_tracer()` 与 `SURFACE_VEHICLE_TRACER_FIGURE_PREFIX`，把 `solver_3d` 已算出的 `effects["tracer"]`（单工况）或逐车道 `lanes[*]["tracer"]`（独立纵向分组）画成与同源表同号的 `surface_vehicle_tracer` / `_2` / `_3…` 曲线图：单工况标出 max/min 标记点与车头 x/y，速度非零时加上 `t=x/v` 顶轴；独立分组画每条固定横向位置车道的曲线并用水平虚线标出逐车道 max/min 线性叠加包络，不伪造同步合计曲线。报告在「实际轴列/轮位影响面扫描」小节按「表 → 表注 → 同号 Tracer 图」顺序挂接，HTML/DOCX 由既有渲染器自动嵌入，图注注明折线连接离散扫描位置、不是连续轨迹积分/车桥耦合，仍不自动判定承载力/裂缝。守卫 `cases/verify_surface_vehicle_pipeline_3d.py` 扩至离线 28/28、本机真跑 35/35（4 张单车况图 + 2 张独立分组图 + 真实 6 张图，零污染与边界文本）；`cases/verify_surface_vehicle_3d.py` 保持离线 15/15、本机真跑 18/18。
> **2026-12-18 阶段 2 第二十一批（3D 实际轮位扫描工作台入口）**：`optin_spec.py` 的「车行道面影响面」专项面板新增 `vehicles` JSON 文本框（`ui_optins.py` 文本框支持自定义高度）：留空 = 不扫描；JSON 数组逐项接受 `SurfaceVehicleCase` 单工况或 `SurfaceLaneGroup` 多车道独立分组，`_surface_vehicle_cases_from_text()` 严格校验语法/数组/字段/`scan_y=False`/重名等并中文报错；`_apply_surface()` 写入 `ModelSpec3D.surface_vehicle_cases`（Python-only，不写 `.dat`，留空清空旧工况），`_check_surface()` 预检非法工况且 `apply_all` 在写入模型前拦截；`describe()` 从模型反推实际轮位扫描项数、单工况/分组数、总车道数与名称。守卫 `cases/verify_surface_vehicle_pipeline_3d.py` 扩至离线 35/35、本机真跑 42/42（含 JSON 单车况+独立分组落模型、`.dat` 逐字节不变、describe 摘要、三类非法输入与 apply 前拦截）；`cases/verify_optin_reachability.py` 保持 153/153。
> **2026-12-18 阶段 2 第二十二批（预应力束几何转角/弧长与损失参数联动）**：`tendon_profile.py` 新增解析几何层 `TendonGeometry`、`slope()`/`tangent_angle()`/`arc_length()`/`turning_angle()`/`kinks()`/`geometry()`/`loss_geometry()`/`apply_geometry_to_loss()`：LINE/PARABOLA 段给出精确斜率、切线角与解析闭式真实弧长，累计转角计入段内弯曲与控制点非相切折角；`loss_geometry()` 默认取张拉端至远端全长截面（θ 最大，保守）并支持 `s` 指定中间截面与 `tension_from='start'|'end'`；`apply_geometry_to_loss()` 只覆盖 `theta/x/l`，保留 `mu/k/delta_l/sigma_con` 等其余损失参数，内核 `computePrestressLosses` 仍是唯一损失公式。`app.py` 的 2D 控制点束线面板新增束线几何摘要与显式勾选「用束线几何覆盖损失表 THETA / X / L」，过期判断纳入该开关。守卫 `verify_tendon_profile.py` 离线 18/18、本机真跑 31/31（对称抛物线解析弧长对数值积分、折线 45° 折角、末端张拉对称、损失参数只覆盖三项、内核 σl1 回读闭式一致）。
> **2026-12-18 阶段 2 第二十三批（3D 钢束几何转角/弧长与 3D 损失参数联动）**：`tendon_geometry.py` 为 `TendonDef`（PARABOLIC / POLYLINE）新增 `TendonGeometry3D` 与 `kinks()`/`arc_length()`/`turning_angle()`/`geometry(x, tension_from="start"|"end")`/`loss_geometry(x=None, tension_from=...)`/`apply_geometry_to_loss(tendon, loss)`：抛物线用与 2D 同源的解析闭式弧长，空间折线按三维逐段弧长与相邻段单位方向夹角累计转角（计入所有三维折角）；默认张拉端至远端全长（保守），`apply_geometry_to_loss` 只覆盖 `PrestressLoss3D` 或 dict 的 `theta/x/l`，保留 `mu/k/delta_l/sigma_con` 等其余参数，内核 `computePrestressLosses` 仍是唯一损失公式。守卫 `cases/verify_tendon_geometry.py` 扩至 48/48（抛物线三维弧长与束长一致、末端张拉对称、平面/空间折线三维折角与弧长、3D 损失表覆盖与保留参数、越界/非法张拉端拒绝）。
> **2026-12-18 阶段 2 第二十四批（Midas 移动荷载批量转换为 3D 实际轮位工况）**：`midas_moving_load_transfer.py` 新增 `build_surface_cases()` 与 `build_moving_load_surface_cases()`：按 Midas 车辆/车面/工况名称批量生成可直接放入 `ModelSpec3D.surface_vehicle_cases` 的 3D 工况——支持 `independent_group`（交 `SurfaceLaneGroup` 独立纵向叠加）、`synchronous_convoy`（`merge_lane_cases` 同一车头同步并排）、`per_lane` 逐车道；多车道必须显式给 `lane_centers_y_m`（校验中心使左右轮留在车面条带内，不猜车道中心），`MV_DIR=BOTH` 默认展开 FORWARD/BACKWARD 并加后缀，`ITEMS` 折减系数按车道下标生效，固定车道布局拒绝 `scan_y=True`。守卫 `cases/verify_midas_moving_load.py` 扩至 58/58（BOTH 双向、独立分组/同步并排/逐车道、折减与轴载、显式中心负例、批量名称解析与重名/未知引用拒绝、Midas 分组端到端 → 3D 车行道面实际轮位扫描 190 N 锚点）。
> **2026-12-18 阶段 2 第二十五批（钢束几何与损失输入只读审计表）**：`tendon_geometry.py` 新增 `geometry_table(tendons, loss_tables)` 并纳入 `tendon_geometry.tables(..., loss_tables=...)` 与 3D 报告「钢束几何与 PSC 辅助表」章：逐束列出三维弧长 l、累计转角 θ（rad/°）、三维折角数、投影弦长、关联损失表及表内 THETA/X/L，并给出只读核对结论（一致（全长）/ x·θ 非全长或手填 / l 不一致（需核对）/ 未关联 LOSSREF / LOSSREF 表缺失）。`result_3d.tables(model)` 把模型 `prestress_losses` 传入；审计表只比几何量，不重算 σl1~σl6、不改写损失表、不做 PSC 合格判定。守卫 `cases/verify_tendon_geometry.py` 扩至 52/52。
> **2026-12-18 阶段 2 第二十六批（2D 控制点束线几何与损失输入只读审计表）**：`Prestress2D` 新增 Python-only 字段 `tendon_profile`（`exclude=True`，不进入 `model_dump()`、不写 `.dat`），`apply_to_tendon()` 自动保存原始 `TendonProfile.to_dict()`；`tendon_profile.py` 新增 `geometry_table_2d(prestresses, loss_tables)`，逐控制点束线列线形段、真实弧长 l、累计转角 θ（rad/°）、折角数、投影弦长、关联损失表与表内 THETA/X/L，并给出与 3D 同口径的只读核对结论；E1/E2/F 快捷束不由本表近似反推。`report_2d` 在「2D 分项预应力损失明细」章挂出 `prestress_loss_geometry_table`。守卫 `verify_tendon_profile.py` 离线 19/19、本机真跑 34/34；`verify_report_2d.py` 151/151。
> **2026-12-18 阶段 2 第二十七批（2D 阶段分项损失与有效预加力工作台入口）**：`app.py` 补齐此前只在 `ModelDoc.solve`/`solve_2d` 中存在、界面未接通的 2D 阶段预应力明细入口：新增 `stage_loss2ddetail_opt` 与 `stage_force2ddetail_opt` 两个默认关闭的复选框，分别传给 `doc.solve(stage_loss_2d_detail=..., stage_force_2d_detail=...)`，结果过期判断纳入两开关并在结果区以表格展示 `prestress_stage_loss_table` / `prestress_stage_force_table`（非 `stage_ok`/`force_ok` 时给中文状态，不补零）。阶段损失与阶段有效预加力是不同文件、不同段，互不依赖、可同时开启；默认关闭时命令行、产物、报告不变。守卫 `verify_prestress_loss_2d.py` 扩至 313/313（含 app 开关/参数/结果区/过期判断检查）。
> **2026-12-18 阶段 2 第二十八批（工作台高级结果视图补齐 2D 预应力与 3D 几何审计表）**：`workbench_config.py` 修正高级表白名单为真实结果键，纳入 `tendon_geometry_table`、`prestress_loss_table`、`prestress_loss_geometry_table`、`psc_tendon_table`、`prestress_stage_loss_table`、`prestress_stage_force_table`（删去无产出的旧占位键 `stage_prestress_loss_table` / `stage_prestress_force_table`）；`collect_advanced_tables()` 对 2D 只读消费 `moving_load_tables()` / `tendon_tables()` / `prestress_loss_tables()` / `prestress_stage_loss_tables()` / `prestress_stage_force_tables()`，按与 `report_2d` 同口径挂控制点束线几何核对表，非成功状态或空表一律不展示。`app.py` 的 2D 分项损失/阶段损失/阶段有效预加力不再在正文重复内联渲染，统一进入「专业结果视图」分组并提供 CSV 下载，失败时仍显示对应中文状态告警；`ui_workbench.py` 空结果提示覆盖 2D 专项开关。守卫 `cases/verify_workbench_ui.py` 扩至 63/63（原 50 + 13：3D 几何审计/分项损失与 2D 钢束力、三张预应力表同源/分组/空态/不补零、app 去重）；`verify_prestress_loss_2d.py` 313/313、`verify_psc_tendon_2d.py` 18/18、`verify_tendon_geometry.py` 52/52、`verify_tendon_profile.py` 34/34、`verify_report_2d.py` 151/151、`verify_capability_matrix.py` 393/393 保持通过。
> **2026-12-18 阶段 2 第二十九批（分项预应力损失表接入 2D/3D 阶段束 LOSSREF）**：补齐主桥前处理入口。2D `app.py` 在 2D 分项损失面板新增默认不勾的「将分项损失表同时应用到逐跨施工阶段束（LOSSREF=1）」选项（key `stage_lossref2d_on`）：校验 JSON 后把同一张 `*PRESTRESS_LOSS` 表挂到各阶段 `StagePrestressDef`，写入 `loss_ref=1`、`loss=1.0`，并纳入 `st.session_state.solve2d` 过期判断；配合既有阶段损失/有效预加力开关即可真跑 `stage_ok`/`force_ok`。3D `grillage_3d.build_box_grillage_3d` 新增可选 `stage_tension_loss_table`（`PrestressLoss3D`/dict），`ModelDoc` 的 `grillage3d` 新增 `stage_loss_json` 文本控件：填表时写 `*PRESTRESS_LOSS` 并把逐跨阶段束改为 `LOSSREF=1`，与总损失系数互斥；非法 JSON/未知键/缺 `sigma_con`/互斥/无张拉力给中文错误。默认空值不写表、不写 `LOSSREF`，12 格默认 `.dat` 哈希保持。验证：`verify_stage_tension_3d.py` 扩至 106/106（真跑 9 束 `Pe=P·RATIO`、成桥轴力与 `prestress_loss_table` 同源，含 ModelDoc/非法参数/高级结果视图）；`verify_prestress_loss_2d.py` 扩至 317/317（新增 app 开关/过期判断与 2D 阶段束 `LOSSREF=1` 真跑 `stage_ok`/`force_ok`）；`verify_stage_tension_2d.py` 27/27、`verify_workbench_ui.py` 63/63、`verify_capability_matrix.py` 393/393 保持通过。边界：仍为等效荷载法 + 同批 JTG 3362 §6.2 分项损失，未实现逐阶段时变损失演化、真实钢束单元协同或设计承载力/裂缝判定。
> **2026-12-18 阶段 2 第三十批（σl2(x) 沿程分布接入求解主链、工作台与 UI）**：此前独立的 `prestress_loss_profile_2d.py` / `prestress_loss_profile_3d.py` 及报告 opt-in 参数现已接入真实求解链。`Solve2DResult` / `SolveResult` 新增 `prestress_loss_profile` 与只读取表口 `prestress_loss_profile_tables()`；`solve_2d(..., loss_profile_detail=True)` 复用同一次 `example_mixed.exe --loss-detail-only` 写出的 `<stem>.loss.txt`，经 `lengths_from_spec()` 读模型 L 并按附录 G 展开 2D 非阶段 σl2(x)，`solver_3d.solve(..., loss_profile_detail=True)` 从已解析的 `stage_prestress_loss` 同批中间量与模型 L 展开 3D 阶段 σl2(x)。`ModelDoc.solve`、`workbench_config.solver.loss_profile_detail`（工作台「施工与性能」页新增默认关闭开关 `wb_solver_loss_profile`）、`ui_3d` 与 2D `app.py` 通路全接通；`report_2d` / `report_3d` 与 `export_html.write_2d_html` 自动消费结果中的沿程结果，四出口与动态计算书无需再手工传 `l2_profile`；`l2_profile_table` 进入工作台「7DOF / 预应力」高级结果分组并可下载 CSV。非 ok 状态只显示中文状态、不摆空表、不改 σpe/Pe；默认关闭时不运行额外求解、不写 diagnostics，仍以 `profile_not_requested` 零污染。验证：`verify_prestress_loss_profile_2d.py` 72→84/84（含真实 2D `solve_2d`、`report_2d`/`write_2d_html` 自动消费与默认逐字节不变），`verify_prestress_loss_profile_3d.py` 60→71/71（含真实 3D 9×21 行沿程表、工作台与 `report_3d` 同源），`cases/verify_workbench_ui.py` 63→67/67，`verify_report_2d.py` / `verify_report_3d.py` 默认零污染保持通过。
> **2026-12-19 阶段 2 第三十一批（2D 阶段 σl2(x) 沿程分布闭环）**：`prestress_loss_profile_2d.py` 新增 `lengths_from_stage_spec` / `parse_stage_profile_2d` / `stage_profile_table`，只读 `<stem>.stage.loss.txt` 的 `STAGE<n> P<id>` 同批 `LF/DSL2D/DSL2PEAK/BRANCH` 与阶段束 L，按附录 G 展开 2D 阶段 σl2(x)，与非阶段 `P<id>` 行严格隔离并复用同一 `_expand_rows` 三项互核。`solve_2d(..., loss_profile_detail=True)` 对有阶段束的模型追加 `--stage-loss-detail` 并同时产出 `prestress_loss_profile` / `prestress_stage_loss_profile`；两者独立于 `loss_detail`/`stage_loss_detail`，无对应上下文时给显式中文状态。`Solve2DResult` 新增 `prestress_stage_loss_profile` 与 `prestress_stage_loss_profile_tables()` → `l2_stage_profile_table`；`report_2d` 新增 `l2_stage_profile` 参数并自动消费结果字段，`export_html.write_2d_html` 同步输出「2D 阶段 σl2(x) 沿程分布」章；工作台 `l2_stage_profile_table` 进入「7DOF / 预应力」分组并给 CSV 下载。验证：`verify_prestress_loss_profile_2d.py` 扩至 **98/98**（含阶段解析/负例、真实 2D 三跨阶段束 `loss_profile_detail=True` 产出 63 行、`stage_loss_detail` 独立、report/HTML 自动成章与互补上下文不重复出章）；`verify_prestress_loss_profile_3d.py` 71/71、`cases/verify_workbench_ui.py` 67/67、`verify_prestress_loss_2d.py` 317/317、`verify_stage_tension_3d.py` 106/106、`verify_report_2d.py` 151/151、`verify_report_3d.py` 149/149、`verify_capability_matrix.py` 393/393 保持通过。边界：仍为只读设计辅助表，不接 σpe/Pe，不实现逐阶段时变损失演化或真实钢束单元协同。
> **2026-12-19 阶段 2 第三十二批（3D 梁格阶段张拉接入 Ap/fpk 与自动 PSC 钢束辅助表）**：`grillage_3d.build_box_grillage_3d` 新增 `stage_tension_Ap_mm2` / `stage_tension_fpk_MPa`（默认 0 / 1860）：存在阶段张拉力时按「阶段 × 纵梁线」自动生成 `TendonDef`（`(stage, ordinal)` 与 `Stage3D.prestress` 同序，Ap/fpk 同步写入 `Prestress3D`），全为 Python-only、不写 `.dat`。`result_3d.checks` 的 σpe=Pe/Ap ≤ 0.75fpk 信息性比较与 `tendon_geometry.tables` 的钢束清单、几何审计、线形采样、等效候选、PSC 应力/伸长量表因此在 3D 梁格主桥自动出现，并进入 `report_3d` 与工作台高级结果视图；Ap=0 时写「未做：未给 Ap」，不猜面积。`ModelDoc` 的 `grillage3d` 参数面板新增两个信息性控件与中文校验；默认 `.dat` 黄金哈希不变。验证：`verify_stage_tension_3d.py` 106 → **122/122**（含自动 TendonDef 组织键同序、Ap/fpk 不写 .dat、真实 9 束 PSC 表/0.75fpk 校核/报告与工作台、非法参数中文拒绝）；`verify_capability_matrix.py` 覆盖表 `grillage3d` 更新为 18/19/0，393/393 保持通过。
> **2026-12-19 阶段 2 第三十三批（2D 阶段张拉接入 Ap/Ep/fpk 与 PSC 应力/伸长量信息表）**：与第三十二批的 3D 能力对称，2D 主桥阶段张拉补齐 PSC 信息链。`bridge_spec.StagePrestressDef` 新增 Python-only `Ap` / `Ep` / `fpk`（不写入 `.dat`），`build_beam_bridge` 新增 `stage_tension_Ap_mm2` / `stage_tension_Ep_GPa` / `stage_tension_fpk_MPa` 与非法参数校验，`ModelDoc` 的 `beam_bridge` 面板新增对应控件与中文校验。新增 `psc_stage_2d.py`：在 `solve_2d(..., stage_force_detail=True)` 产出 `force_ok` 后，只读同批 Pe 与模型阶段束 Ap/Ep/fpk，计算 σpe=Pe/Ap、0.75fpk 上限与平均力弹性伸长量粗估（梁链长度取 ELEM 链几何），写入 `Solve2DResult.prestress_stage_psc` / `prestress_stage_psc_tables()`（表键 `prestress_stage_psc_table`）；Ap=0 写「未做：未给 Ap」，无 force_ok 不摆空表、不补零。`report_2d` 自动新增「2D 阶段 PSC 应力/伸长量信息表（信息性）」章，工作台高级结果视图「7DOF / 预应力」分组同步展示并可下载 CSV，2D 结果区显示中文状态。验证：`verify_stage_tension_2d.py` 27 → **43/43**（含 StagePrestressDef Ap/Ep/fpk、`.dat` 不变、Ap=0/无 force 负例、非法参数中文拒绝，以及真实三跨阶段束 σpe=607.14 MPa、上限 1395.0 MPa、伸长量 101.65 mm、报告与工作台同源）；`verify_capability_matrix.py` 覆盖表 `beam_bridge` 更新为 18/18/0，393/393 保持通过；`cases/verify_workbench_ui.py` 67/67 保持通过。边界：PSC 表仍是信息性设计辅助，不反算 Pe、不含真实钢束单元/曲线矢高/孔道摩阻/锚固回缩/时变损失，也不构成规范承载力或裂缝合格判定。
> **2026-12-19 阶段 2 第三十四批（2D METHOD=TENDON 真实协同筋力接入 PSC 应力/伸长量信息表）**：`psc_tendon_2d.py` 新增 `evaluate_psc` / `psc_table` / `psc_status_text`：在 2D 一次线性静力 `METHOD=TENDON` 解出自动筋单元后，只消费同批 `Solve2DResult.tendon.forces` 与 `BridgeSpec.prestresses` 的 TENDON 束顺序，按内核同一线形规则重建筋节点折线长度（支持控制点 `profile` 与 `E1/E2/F`），取同束筋单元轴力中位值算 σpe=Fmed/Ap 并与 0.75fpk 作信息性比较，伸长量按逐筋段端力积分 `Σ[0.5(N1+N2)·Lseg/(Ap·Ep)]`。`Solve2DResult` 新增 `tendon_psc` 与 `tendon_tables()` 表键 `tendon_psc_table`，与原有 `psc_tendon_table` 同源进入 2D 计算书「METHOD=TENDON」章和工作台「钢束 / PSC」分组；Ap=0 写「未做：未给 Ap」，自动筋单元数与束链不符写 `bad_mapping` 拒绝猜测分组，默认无 TENDON 模型不出表、不作规范承载力/裂缝判定。验证：`verify_psc_tendon_2d.py` 18 → **35/35**（同一批真实筋力口径、σpe=289.42 MPa、0.75fpk=1395.0 MPa、伸长量 44.47 mm、曲线束长 30.022 m、三跨分束及负例），`cases/verify_workbench_ui.py` 67 → **69/69**，`verify_capability_matrix.py` 393/393、`verify_tendon_profile.py` 34/34、`verify_stage_tension_2d.py` 43/43、`verify_report_2d.py` 151/151 等保持通过。
> **2026-12-19 阶段 2 第三十五批（3D 阶段束 Ep 补齐与全入口 Python-only PSC 参数失效修正）**：`grillage_3d.build_box_grillage_3d` 新增 `stage_tension_Ep_GPa`（默认 195），与 Ap/fpk 一样只写 Python 侧 `TendonDef.Ep`、不写 `.dat`，3D PSC 表伸长量现可由模型参数控制（真实 200 GPa 锚点 99.11 mm）；`ModelDoc` 的 `grillage3d` 增控件、透传与中文校验。单梁 `ps_beam`、2D 梁桥、3D 梁格界面在求解时同时记录 `doc.content_sha256` 参数指纹（单梁/2D 存于结果会话，3D 存 `SS_PARAMS_SHA`），只要 Ap/Ep/fpk 等 Python-only 参数变化，即使 `.dat` 与 `.dat` 指纹不变也会隐藏旧结果并提示重新求解。验证：`verify_stage_tension_3d.py` 122 → **128/128**、`verify_stage_tension_2d.py` 43 → **47/47**（含参数指纹变化、不改 `.dat`、非法 Ep、真实 Ep 伸长量、界面接线）；`verify_app.py` 126/126、`verify_solver_3d.py` 72/72、`verify_capability_matrix.py` 393/393、`cases/verify_workbench_ui.py` 69/69 等保持通过。
> **2026-12-19 阶段 2 第三十六批（3D 单梁 ps_beam 自动钢束对象与 PSC 辅助表）**：`ModelDoc` 的 `ps_beam` 新增 `Ep_GPa`（默认 195）控件及 Ap/Ep/fpk 中文校验；给出 `Ap_mm2 > 0` 时 `_build_ps_beam` 自动生成 Python-only `TendonDef`（x0=0、x1=L、z0=z1=e、sag=s、elems=1..n、stage=1/ordinal=1，写 Ap/Ep/fpk 与损失引用，不写 `.dat`），使 `result_3d.tables(model)` 自动输出钢束清单、几何核对、线形采样、等效候选和 `tendon_psc_table` 五表，`report_3d` 自动挂「钢束几何与 PSC 辅助表」章；`Ap=0` 仍不生成 TendonDef，默认报告与 12 格 `.dat` 黄金哈希零变化。真实 10 m 预应力单梁锚点：σpe=714.29 MPa、0.75fpk=1395.0 MPa、伸长量 36.72 mm；Ep=200 GPa 时伸长量 35.80 mm 而 `.dat` 不变。验证：`verify_stage_prestress.py` 88 → **98/98**，`verify_stage_tension_3d.py` 128/128、`verify_model_doc.py` 56/56、`verify_solver_3d.py` 72/72、`verify_app.py` 126/126、`verify_report_3d.py` 149/149、`verify_capability_matrix.py` 393/393、`cases/verify_workbench_ui.py` 69/69 保持通过。
> **2026-12-19 阶段 2 第三十七批（2D 阶段曲线钢束 F 输入与离散束线 PSC 几何）**：`build_beam_bridge` 新增 `stage_tension_F`（默认 0，向下为正），映射 `StagePrestressDef.F` 写入 `*STAGE_PRESTRESS F=`；`ModelDoc` 的 `beam_bridge` 增控件与中文校验（有限、|F|≤h/2、|e+F|≤h/2），F=0 时既有 `.dat` 逐位不变。`psc_tendon_2d.tendon_polyline_geometry` 公开共享给 `psc_stage_2d`，2D 阶段 PSC 信息表束线长度改按 ELEM 链节点坐标与 E1/E2/F 重建离散折线长度（F=0 退化为梁链），伸长量同步。真实 3×30 m 三跨模型 F=±0.5 m 产生等值反向竖向位移且成桥轴压仍为 −P·loss；曲线 PSC 表 L=30.022 m、伸长量 101.72 mm，F=0 保持 30.000 m / 101.65 mm。验证：`verify_stage_tension_2d.py` 47 → **60/60**（含 F 写出、默认零污染、e+F/F 半高校验、反向竖向位移、曲线束 PSC 长度/伸长量），`verify_psc_tendon_2d.py` 35/35、`verify_capability_matrix.py` 393/393、`cases/verify_workbench_ui.py` 69/69、`verify_app.py` 126/126 等保持通过。
> **2026-12-19 阶段 2 第三十八批（2D 非阶段 EQUIV 预应力 PSC 应力/伸长量信息表）**：新增 `psc_equiv_2d.py`，只消费 `Solve2DResult.prestress_loss` 同批 `[PRESTRESSLOSS2D]` 的 `RATIO/SPE/SIGMA_CON` 与模型 `Prestress2D` 的 `P/Ap/Ep/loss_ref/线形`：`Pe=P·RATIO`（与内核等效荷载同式）、`σpe=Pe/Ap`、`0.75fpk` 信息性比较与基于 `tendon_polyline_geometry` 的弹性伸长量粗估；`Ap=0` 写「未做：未给 Ap」，TENDON 束不重复出表，非 ok 状态不出空表。`Solve2DResult` 新增 `prestress_equiv_psc` / `prestress_equiv_psc_tables()`（表键 `prestress_equiv_psc_table`），`solve_2d(loss_detail=True)` 自动派生；`report_2d` 在「2D 分项预应力损失明细」章挂表与边界注，工作台「7DOF / 预应力」分组同步并可下载 CSV。验证：`verify_prestress_loss_2d.py` 317 → **328/328**（含真实 EQUIV loss_detail：σpe=1144.99 MPa、0.75fpk=1395.0 MPa、伸长量 65.13 mm，Ap=0/TENDON/默认关闭负例与报告/工作台同源）；`verify_psc_tendon_2d.py` 35/35、`verify_capability_matrix.py` 393/393、`cases/verify_workbench_ui.py` 69/69、`verify_report_2d.py` 151/151 保持通过。
> **2026-12-19 阶段 2 第三十九批（FINAL=1 最终有效预应力 opt-in：把后期损失 σl3/σl5/σl6 计入有效预加力）**：FEM-Eigen 共用 `prestress_loss.hpp::PrestressLossInput` 新增 `FINAL`（默认 0）与解析；`FINAL=1` 时 `computePrestressLosses()` 在传力锚固应力基础上扣除 σl3/σl5/σl6，`sigmaPe/effectivePrestressRatio` 改报最终有效量并拒绝非正结果；默认 0 逐位不变。BridgeStudio `PrestressLoss2D` / `PrestressLoss3D` 新增 `final_effective: bool=False`，仅启用时在 `*PRESTRESS_LOSS` 行尾追加 `FINAL=1`，2D/3D JSON 面板未知键校验自动接受该字段。真实验证：2D/3D 的 SPE 从传力锚固 1144.99 MPa 变为最终 975.98 MPa、RATIO 0.820783→0.699628，2D EQUIV PSC 表 Pe 1603.0→1366.4 kN、σpe=975.98 MPa、伸长量 65.13→60.79 mm；`test_2d` 141/141、`verify_prestress_loss_2d.py` 328→**331/331**、`verify_stage_prestress.py` 98→**102/102**，默认 `FINAL=0` `.dat`/结果不变。
> **2026-12-19 阶段 2 第四十批（2D 施工阶段龄期演化 STAGEEVOL=1：按 TIME 重算 σl6 并增量更新 Pe）**：FEM-Eigen `PrestressLossInput` 新增 `STAGEEVOL`（默认 0）；`STAGEEVOL=1` 仅用于 2D 施工阶段束，要求 `FINAL=1`、`C2D=1`、`C_SKIP=0` 且全部阶段 `TIME>0` 并按阶段号不倒退，以首次张拉阶段 `TIME` 为 `t0`、后续阶段 `TIME` 为 `t` 复用 `computePrestressLosses` 重算 σl6 与最终有效比，并在后续阶段对已张拉束施加 `ΔPe=P·(ratio_new−ratio_old)` 增量等效荷载；新张拉阶段仍以 `t0=t` 计入 σl6=0 的即时损失。演化期间若已张拉束两端轴向约束变化则显式拒绝，避免增量等效荷载在体系转换后失真。BridgeStudio `PrestressLoss2D` 新增 `stage_evolve`（仅启用写 `STAGEEVOL=1`），并补充阶段 TIME 缺失/非有限/倒退、`c_skip` 冲突、非阶段束误用、缺 FINAL/C2D 的中文校验；3D 手写表与 JSON 均明确拒绝。真实 2D 测试：t0=7→t=100 d 时单跨轴力由 −1000 kN 演化为 −944.837 kN（阶段包络 Nmin=−1000 kN、Nmax=−944.837 kN），静态对照两阶段均为 −944.837 kN；`.stage.force/loss` 仍只记录张拉阶段即时明细。验证：FEM `test_2d` 141→**158/158**、`test_3d` 128→**129/129**；`verify_prestress_loss_2d.py` 331→**345/345**、`verify_stage_prestress.py` 102→**103/103**、`verify_stage_tension_2d.py` 60/60、`verify_capability_matrix.py` 393/393；默认 `STAGEEVOL=0` 的 `.dat` 与数值逐位不变。
> **2026-12-19 阶段 2 第四十一批（3D 施工阶段龄期演化 STAGEEVOL=1：线性/非线性阶段与 BridgeStudio 梁格阶段时间）**：FEM-Eigen `resolvePrestressLosses3D()` 接受三维 `STAGEEVOL=1` 表并改为阶段期动态计算；新增共用 `EvolvedStagePrestress3D` / `stagePrestressAgeEvolution3D()`。3D 线性 `solveModel3DStages()` 在后续阶段施加 `ΔPe` 增量等效荷载；非线性 `solveModel3DStagesNonlinear()` 在全量平衡 `psKeep` 中保留初始 `Pe(t0)` 与各阶段 ΔPe（`prestressEquivalentLoadsAtPe()` 共用同式）。要求 `FINAL=1`、`C2D=1`、`C_SKIP=0`、全部阶段 `TIME>0` 且不倒退；默认 0 逐位不变。BridgeStudio `PrestressLoss3D` 新增 `stage_evolve`，`grillage_3d` 新增 `stage_times_days`（默认 None 不写 TIME，零哈希变化），`ModelDoc` 增 `stage_time_days` 控件与中文校验，覆盖缺失/数量/非正/倒退及 `c_skip` 冲突。真实三跨梁格：t0=7/30/100 d 张拉，成桥 t=100 d 三跨轴力分别按 `ratio(7,100)=0.944837`、`ratio(30,100)` 与 `1.0` 演化，各张拉阶段即时 Pe=P 且 σl6=0。验证：FEM `test_3d` 129→**137/137**、`test_3d_nl` 95→**99/99**；`verify_stage_prestress.py` 103→**114/114**、`verify_stage_tension_3d.py` 128→**143/143**、`verify_model_doc.py` 56/56、`verify_solver_3d.py` 72/72、`verify_report_3d.py` 149/149、`verify_prestress_loss_profile_3d.py` 71/71、`cases/verify_workbench_ui.py` 69/69 保持通过。
> **2026-12-19 阶段 2 第四十二批（STAGEEVOL=1 逐阶段当前状态留痕：2D/3D 状态文件、表格、报告与工作台）**：FEM-Eigen 新增共用 `StagePrestressState` 与 `StageResult`/`StageResult3D`/`NLStageResult3D::prestressStates`，每阶段末登记全部已张拉演化束的稳定束键 `T<t0阶段> P<束号>`、t0、t、P、当前有效比、Pe、σpe、σl6；2D `example_stage --stage-prestress-state` 写 `.stage.state.txt`（`[PRESTRESSSTATE2D]`），3D summary 写 `stage prestress state`，非线性阶段文件写 `[PRESTRESSSTATE]`，默认路径零变化。BridgeStudio 新增 `prestress_stage_state.py` 只读解析/10 列状态表，2D `solve_2d` 对 STAGEEVOL 模型自动读取并派生 `prestress_stage_state_table`；3D `fem_eigen_3d`/`solver_3d`/`result_3d` 承接 summary 段；2D/3D 计算书与工作台「7DOF / 预应力」分组同源展示，检验 PE=P·LOSS、LOSS=SPE/σcon、行数与稳定束键。真实单梁阶段1/2 `PE=1000→944.837 kN`、`σl6=0→76.953 MPa`；三跨梁格 18 行历史按三跨 t0=7/30/100 区分。验证：FEM `test_2d` 158→**162/162**、`test_3d` 137→**140/140**、`test_3d_nl` 99→**100/100**；`verify_prestress_loss_2d.py` 345→**355/355**、`verify_stage_prestress.py` 114→**118/118**、`verify_stage_tension_3d.py` 143→**145/145**。
> **2026-12-19 阶段 2 第四十三批（2D/3D 命名作用完整状态组合 Streamlit 主界面入口）**：新增 `ui_action_combinations.py`，用当前模型自动作为 `permanent_spec`（模型指纹变化隐藏旧结果），用户只需填写 `actions` 与 `rules`/`rule_template` JSON；2D 结果区（`app.py`）与 3D 结果区（`ui_3d.py`）共用同一面板，调用既有 `run_action_project_2d/3d` 与 `action_combination_tables`，不另写力学。面板展示作用/规则/依据/逐截面控制四张同源表，下载审计 JSON；可按需写 HTML/DOCX/CSV ZIP/PDF 四出口计算书，固定线性一次成桥 BEAM 边界不满足时由引擎中文拒绝。新增 `cases/verify_action_combination_ui.py` 并接入 CI：21/21（2D/3D 自动注入与加载器回读、非法输入、四表/JSON、Streamlit 源码与 AppTest 渲染烟测、真实 2D run_from_ui live）；`verify_app.py` 126/126、既有 action combinations 2D/3D 及报告守卫保持通过。
> **2026-12-19 阶段 2 第四十四批（STAGEEVOL 最后阶段当前状态的 PSC 信息表：2D/3D 同源）**：新增 `prestress_state_psc_table`，只消费 `prestress_stage_state` 最后阶段的当前 Pe 与模型 Ap/Ep/fpk，避免对演化模型误用张拉阶段即时 Pe 做 0.75fpk 信息比较。2D `psc_stage_2d.evaluate_state()` 复用既有 `evaluate()` 由稳定键 `(tension_stage,id)` 取最终状态，生成 `Pe=944.8 kN、σpe=674.88 MPa`（t0=7→t=100 锚点）；3D `tendon_geometry.evolved_psc_check_table()` 按 TendonDef `(stage,ordinal)` 匹配最后阶段状态；`Solve2DResult`/`SolveResult.tables` 派生表口，2D/3D 报告与工作台「7DOF / 预应力」分组自动展示，`app.py` 输出最终状态信息摘要。原有张拉阶段 PSC 表语义保持不变，默认未启用 STAGEEVOL 时不生成最终状态表。验证：`verify_prestress_loss_2d.py` 355→**358/358**、`verify_stage_prestress.py` 118→**120/120**、`verify_capability_matrix.py` 393/393、`verify_app.py` 126/126、`verify_report_2d.py` 151/151、`verify_report_3d.py` 149/149 等通过。
> **2026-12-19 阶段 2 第四十五批（3D 车行道面有限轮迹面接触面积分，opt-in）**：`SurfaceVehicleCase` 新增 `contact_length_m`/`contact_width_m`/`contact_order`（1~5，默认全 0/3），默认点轮位结果逐位不变；两者同时 >0 时 `surface_load_3d.vehicle_effects` 用 `order×order` Gauss-Legendre 在矩形轮迹面上平均 η，新增 `contact_patch_average()` 与结果 `contact_patch` 元数据，面外积分点取零影响。通用 `scan_surface` 遇接触面显式拒绝避免静默忽略；`merge_lane_cases` 校验并继承相同接触面、`independent_lane_effects` 保留逐车道接触面口径，`vehicle_table`/`independent_lane_table` 与工作台 `vehicles` JSON 帮助同步。真实 7×5 影响面 `y=1.5 m` 接触面手算对拍一致；三角峰值面独立数值积分参考 `0.75`，order 3/5 为 `0.78483/0.76379`，高阶更接近参考。验证：`verify_surface_vehicle_3d.py` 18→**28/28**、`verify_surface_vehicle_pipeline_3d.py` 42→**43/43**、Midas 移动荷载 58/58、矩组合 38/38、板面/板弯矩 31/31、35/35 等保持通过。
> **2026-12-19 阶段 2 第四十六批（2D 车辆列阵有限轴载接触长度，opt-in）**：`vehicle_load_2d.MovingLoadCase2D` 新增 `contact_length_m`（默认 0，沿行驶方向轴载接触长度 m）与 `contact_order`（1~5，默认 3），并与 3D 共用 `influence_surface_2d.gauss_legendre_rule()`；`line_patch_average()` 对影响线里程区间做 Gauss-Legendre 平均，里程外按零响应。两项为 0 时仍逐位复现原有点轴载；启用后 `moving_load_response()` 增加 `contact_patch`/`interpolation` 元数据并写入表注，工作台 `moving_load.cases` JSON 自动接受新键。三角峰值影响线连续数值参考 `1.75`，点轴载 2.0，order 3/5 为 `1.78483/1.76379`，高阶更接近参考；真实内核影响线链路保持不变。守卫 `cases/verify_vehicle_load_2d.py` 26→**31/31**、3D 接触面 28/28 与 43/43、Midas 移动荷载 58/58、能力矩阵 393/393、主界面 126/126 保持通过。
> **2026-12-19 阶段 2 第四十七批（Midas 移动荷载批量转换为 2D 纵向工况）**：`midas_moving_load_transfer.py` 新增 `build_line_case()` / `build_line_cases()` / `build_moving_load_line_cases()`，把已解析的 Midas `MVHL` 用户车辆与 `MVLDtr` 工况/车道折减系数转换为可直接放入 `BridgeSpec.moving_load_cases` 的 `MovingLoadCase2D`。有效轴重=`POINT_LOAD×SCALEFACTOR×ITEMS[lane_index]`；`MVLDtr` 不带 2D 影响线标签和行车方向，因此 `label`（或 `labels_by_case`）与 `direction` 必须显式给出，`BOTH` 展开为 `_FWD/_BWD` 两工况，未知车辆、越界/零折减、空标签与重名显式拒绝；`contact_length_m/contact_order` 可随转换透传。工作台 2D 车辆页同时新增接触长度与积分阶数输入并把工况写入既有 Python-only 数据位（不写 `.dat`）；批量结果可直接经 `workbench_config` JSON 往返。守卫 `cases/verify_midas_moving_load.py` 58→**68/68**（含合成三角影响线 180 N 端到端、接触长度 Tracer、JSON 往返与负例），`verify_vehicle_load_2d.py` 31/31、`verify_workbench_ui.py` 69→**71/71**、3D 接触面保持通过。边界：不调用 Midas API、不解析 `LLAN` 方向、不代替 3D 多车道横向布置，不宣称与 Midas 移动荷载结果逐值对拍。
> **2026-12-19 阶段 2 第四十八批（2D 移动荷载多工况工作台与同源 Tracer 曲线图）**：`workbench_config.py` 新增 `parse_moving_load_cases()`，统一校验/规范化多条 2D 车队工况并拒绝重名、非数组、空轴列和非法参数；`apply_config()` 改为同源消费该解析器，完整挂接全部工况且不写 `.dat`。`ui_workbench.py` 车辆页从单工况覆盖改为可切换选中工况的编辑器：表单按当前选中项回填并保留其余工况，支持复制当前工况（自动生成唯一 `_copy` 名称）、删除当前工况、清空及多工况 JSON 批量替换；配置导入/恢复和 JSON 替换后通过修订号刷新控件，不再截断 Midas 批量转换结果。`report_2d.py` 新增 `figure_vehicle_tracer()` 与 `attach_vehicle_tracer_figures()`，在 `write_2d_all()` 时只读取 Report 已生成的包络/Tracer 两表，为每条工况输出同号 `vehicle_tracer` 曲线 PNG（速度非零加顶部时间轴），按“表→图”顺序进入 HTML/DOCX，CSV ZIP 保持原表不变；`build_2d_document()` 仍不写文件，重复写四出口不重复挂图。守卫 `cases/verify_workbench_ui.py` 71→**80/80**（含 AppTest 多工况保留、切换编辑、JSON 替换与复制新工况）、`cases/verify_vehicle_load_2d.py` 31→**38/38**（含两条工况图块、接触长度图注、HTML/DOCX 嵌图与幂等性）、`verify_report_2d.py` 151/151、`verify_midas_moving_load.py` 68/68 保持通过。边界：Tracer 仍为离散扫描点折线，不含横向接触宽度、车桥耦合或规范合格判定。
> **2026-12-19 阶段 2 第四十九批（2D 车辆列阵同位置完整状态 N/My/Vz 与并发线弹性应力）**：`vehicle_load_2d.py` 新增 `force_state_group()`、`moving_load_state_response()`、`moving_load_effect_states()`。当影响线文件对同一 `(elem,end)` 提供完整 FORCE `N/M/V` 三条曲线时，`apply_vehicle_cases()` 在原有标量包络/Tracer 之外自动追加 `state_scan`：同一车头位置、同一轴列/方向/接触长度高斯积分同时计算 N、My、Vz，绝不把不同位置的边际极值拼成并发状态；里程网格不一致或重复分量显式拒绝。若 `BridgeSpec.elem_types` 提供 A/WT/WB/AW，复用 `live_state_concurrent.to_stress_state()` 由同位置完整内力换算 `sigma_top_pa`/`sigma_bot_pa`/可选 `signed_shear_pa`，无截面参数只出内力并显式写 `stress.status=unavailable`。`moving_load_effect_states()` 可直接产出 `load_combination.EffectState` 列表（内力或应力两套），在合成锚点上验证 1.4Q 的 N/My/Vz 与上下缘正应力极值均来自 s=2 同一状态。`moving_load_tables()` 在完整状态存在时新增 `vehicle_state_envelope_table` 并被 `report_2d`、CSV ZIP 与工作台「车辆列阵」专业结果分组自动消费；单曲线旧模型不增加该表，默认逐位不变。守卫 `cases/verify_vehicle_load_2d.py` 38→**54/54**（含合成解析锚点、组合引擎同源、接触长度三响应同积分、缺截面/坏网格/重复分量负例、报告图表顺序及真实内核三曲线 `*INFLUENCE` 自动并发）；`verify_report_2d.py` 151/151、`verify_workbench_ui.py` 80/80、`verify_midas_moving_load.py` 68/68 保持通过。边界：仅 2D 单车道 `FORCE` 完整三曲线；应力为线弹性截面换算，不含预应力/徐变/动力与规范承载力或裂缝合格判定。
> **2026-12-19 阶段 2 第五十批（3D 固定横向多目标同位置并发状态与负值 Tracer 修正）**：`surface_load_3d.py` 新增 `surface_state_effects()`、`surface_state_effects_from_effects()`、`surface_state_effect_states()`、`surface_state_table()`。对固定横向位置（`scan_y=False`）的单车辆/同步并排车队，当全部响应目标成功时，按同一车头纵向位置 x 同时组装全部目标响应为并发状态向量；独立纵向车道组因各车道最不利 x 不同、横向扫描因各目标最不利 y 不同，明确不进入并发状态。`solver_3d._adapt_surface_vehicle_cases()` 直接消费已算出的各目标 `effects`（不重扫）在 `res.surface_vehicle.state_scans` 记录状态、分量映射与同位置极值，`result_3d.tables()` 新增 `surface_vehicle_state_table`，`report_3d` 新增「固定横向多目标并发状态」小节并进入 HTML/DOCX/CSV；`surface_state_effect_states()` 可转为 `EffectState` 或施加显式线性泛函后交完整状态组合引擎。另修复 `influence_surface_2d.scan_surface()` 与 `surface_load_3d._scan_surface_patch()` 把逐 x 行最大值初始化为 0 的缺陷：当影响面为负时 Tracer 不再把真实负响应夹成 0（横向扫描的 Tracer 是逐 x 对 y 的最大值，仍不代表有符号极小值）。守卫 `cases/verify_surface_vehicle_3d.py` 28→**36/36**、`cases/verify_surface_vehicle_pipeline_3d.py` 43→**53/53**（含离线组合锚点、独立车道/横向扫描/目标不齐拒绝、报告三出口、真实 2 目标内核并发状态与负值 Tracer）。边界：仅固定横向单车辆/同步并排且全部目标成功；响应沿用内核单位，不含规范承载力/裂缝判定。
> **2026-12-19 阶段 2 第五十一批（2D 车辆列阵按 lane 读取多车道影响线）**：`MovingLoadCase2D` 新增 `lane: int = 1`（正整数；默认 1 保持 `_influence_lane1.txt` 既有结果不变），`moving_load_response()` 在结果和表注中写回车道号；`apply_vehicle_cases()` 改为按各工况 `lane` 读取 `<stem>_influence_lane<N>.txt`，缓存多车道文件并把逐车道完整状态扫描、`vehicle_state_envelope_table` 的「车道」列、报告与工作台分组统一到同一车道口径。缺失任一引用车道文件时显式 `skipped`：单车道保持 `no_influence_file`，多车道报 `missing_lane_influence` 与 `missing_lanes/missing_files`，不输出部分伪结果。`midas_moving_load_transfer.build_line_case/build_line_cases/build_moving_load_line_cases` 新增 `lane` 透传（区别于 `ITEMS` 的 `lane_index`）；工作台车辆页新增车道号输入并纳入多工况 JSON/复制/删除/过期逻辑。守卫 `cases/verify_vehicle_load_2d.py` 54→**61/61**（多车道 lane1/lane2 分流、完整状态仅在有完整三曲线的 lane2 生效、摘要表车道列、缺文件 skipped、真实 `example_influence.exe` 两车道写出并分别扫描），`cases/verify_midas_moving_load.py` 68/68、`cases/verify_workbench_ui.py` 80/80 保持通过。边界：2D 单工况只选一个车道（多车道联合横向受力仍走 3D 实际轮位入口），不改变 `.dat`，不构成规范判定。
> **2026-12-19 阶段 2 第五十二批（2D 多车道车辆分组：独立纵向叠加与同步并排）**：`vehicle_load_2d.py` 新增 `MovingLoadLaneGroup2D`（`mode=independent|synchronous`）与 `moving_load_group_response()`，`BridgeSpec.moving_load_groups` 以 Python-only 保存分组（不写 `.dat`）。独立模式各车道在自身影响线上独立扫描后线性求和、明确标记 `simultaneous_positions=False`；同步模式要求各车道使用相同 direction/step_m/speed_mps 与相同车头纵向位置，按同一 s 线性叠加并标记 `simultaneous_positions=True`。同步组内每条车道都具备完整 FORCE N/M/V 且目标截面一致时，输出跨车道完整状态 `state_scan`（N/My/Vz 逐位置求和、可用时线弹性应力求和）；缺任一车道完整三曲线时只出标量，不造并发状态。`moving_load_tables()` 新增 `vehicle_group_envelope_table`（分组+逐车道行）并将同步组并发状态并入 `vehicle_state_envelope_table`（车道列 `1+2`），自动进入 2D 报告、CSV 与工作台分组；`workbench_config` 新增 `moving_load.groups` 严格解析/挂接，车辆页新增车道分组 JSON 入口。守卫 `cases/verify_vehicle_load_2d.py` 61→**67/67**（同步/独立标量、并发状态、缺三曲线不造状态、分组表与报告、真实内核双车道同步组），`cases/verify_workbench_ui.py` 80→**83/83**（分组解析/负例/挂接/UI 入口）。边界：同步/独立均在显式车道影响线上线性叠加，不乘隐藏横向分布系数，不含车桥耦合或规范合格判定。
> **2026-12-19 阶段 2 第五十三批（2D 多车道分组 Tracer 表与同源曲线图）**：`moving_load_tables()` 新增 `vehicle_group_tracer_table`：同步并排列出「合计」与逐车道曲线（同 s 相加），独立纵向叠加只列逐车道曲线、不伪造合计曲线，表头保留分组/曲线/模式/s/时间/kN 响应。`report_2d.py` 新增 `figure_vehicle_group_tracer()` 与 `attach_vehicle_group_tracer_figures()`，在 `write_2d_all()` 时只读分组包络表与分组 Tracer 表生成同号 `vehicle_group_tracer` PNG：同步图画同 s 合计曲线与逐车道虚线、标合计极值（有车速时附 `t=s/v` 顶轴）；独立图只画逐车道曲线并用水平虚线标独立叠加 max/min，不画伪造的同步总计曲线。图块按「分组表→图」挂入 2D 报告并进入 HTML/DOCX，CSV ZIP 保留原表；`build_2d_document()` 仍不写文件；工作台「车辆列阵」分组纳入 `vehicle_group_tracer_table`。守卫 `cases/verify_vehicle_load_2d.py` 67→**69/69**（同步 27 行/独立 18 行分组 Tracer、图注与 HTML 嵌图、独立不伪造合计、工作台表键），`verify_workbench_ui.py` 83/83、`verify_report_2d.py` 151/151 保持通过。边界：折线只连接离散扫描位置，只反映显式 2D 车道影响线叠加，不含隐藏横向分布系数、车桥耦合或规范合格判定。
> **2026-12-19 阶段 2 第五十四批（Midas 移动荷载 → 2D 多车道车辆分组）**：`midas_moving_load_transfer.py` 新增 `build_line_group()` / `build_line_groups()` / `build_moving_load_line_groups()`，把已解析的 `MVHL` 用户车辆与 `MVLDtr` 车道折减转换为 `MovingLoadLaneGroup2D`。必须显式提供内核影响线车道号 `lane_ids`（对应 `_influence_lane<N>.txt`）及数量一致的 `ITEMS` 下标 `lane_indices`（默认 `0..len(lane_ids)-1`），有效轴重按 `POINT_LOAD × SCALEFACTOR × ITEMS[lane_index]` 计算，不猜 Midas 车道顺序；支持 `mode=independent|synchronous` 与 `direction=BOTH` 展开 `_FWD/_BWD`，分组/车道命名按显式内核车道号唯一生成。转换结果可直接经 `workbench_config` 的 `moving_load.groups` JSON 往返（不写 `.dat`），并接第五十二/五十三批的同步并发状态、分组包络表与 Tracer 图。守卫 `cases/verify_midas_moving_load.py` 68→**74/74**（同步分组轴载折减/参数透传、BOTH 独立组、批量与单车同源、工作台 groups JSON、合成端到端 380 N、缺失/重复 lane_ids 与非法模式负例）。边界：仅 Midas 用户自定义 Truck/GC 轴列的数据口径转换，不调用 Midas API，不替代 3D 车面横向布置或 Midas 移动荷载逐值对拍。

> **2026-12-19 阶段 2 第五十五批（3D 移动荷载控制轮位 → 等效静力节点荷载批量转换）**：`surface_load_3d.py` 新增 `_grid_nodes_by_coord()`、`_bilinear_nodal_weights()`、`vehicle_nodal_loads()`：给定控制车头 `(head_x, head_y)`，按实际轴列/方向把每个轮载按车行道面网格双线性形函数分配到相邻真实节点（`dof` 取影响面加载自由度，默认 3）；有限轮迹面沿用 `contact_length_m/contact_width_m/contact_order` 的 Gauss-Legendre 积分点逐点分配，面外轮载记入 `outside_load_N`，不伪造节点力。`solver_3d._adapt_surface_vehicle_cases()` 对每个单车辆（含 `scan_y=True` 的逐目标控制位置）的最大/最小控制位置自动生成 `equivalent_static_loads`；独立纵向车道组因各车道最不利位置不同，不生成单一静力轮位。`result_3d.tables()` 新增 `surface_vehicle_static_load_summary_table` 与 `surface_vehicle_static_load_table`，`report_3d` 新增「移动荷载控制轮位 → 等效静力节点荷载」小节并进入 HTML/DOCX/CSV，`to_dict` 记录荷载组数。对双线性影响面，节点荷载加权响应与原轮载扫描极值一致。守卫 `cases/verify_surface_vehicle_3d.py` 36→**40/40**（单轮位四节点权重、双轴反向、接触面积分、面外/缺交点/非法 DOF 负例）、`cases/verify_surface_vehicle_pipeline_3d.py` 53→**58/58**（真实内核控制轮位节点荷载加权响应=扫描极值、汇总/明细表、HTML/DOCX/CSV 与独立车道组排除）。边界：只生成静力接口荷载数据，不直接做规范组合或承载力/裂缝合格判定，未与 Midas 静力转换逐值对拍。

> **2026-12-19 阶段 2 第五十六批（2D 移动荷载控制位置 → 等效静力节点荷载）**：`vehicle_load_2d.py` 新增 `_lane_mileage_nodes()`、`_distribute_lane_point()`、`moving_load_nodal_loads()`、`_merge_group_static_loads()`：按 2D 车道节点里程用线性形函数把控制车头位置的轴载（点轴载或 `contact_length_m` 的 Gauss-Legendre 积分点）分配到相邻车道节点，DOF 取车道 `dir`（GX→1、GY→2，可显式覆盖），车道外轴载计为 `outside_load_N`。`apply_vehicle_cases()` 为每个单车工况及同步并排分组在 `s_max/s_min` 自动生成 `equivalent_static_loads`；独立纵向分组各车道最不利位置不同，不合成单一静力轮位。`moving_load_tables()` 新增 `vehicle_static_load_summary_table` 与 `vehicle_static_load_table`，进入 2D 报告 HTML/DOCX/CSV 和工作台高级结果分组。对分段线性 2D 影响线，节点荷载加权响应与原轴载扫描严格同值。守卫 `cases/verify_vehicle_load_2d.py` 69→**75/75**（单轴中点 50/50 分配、接触长度高斯点、反向多轴与面外/非法车道/DOF 负例、同步组合同源荷载、独立组排除、报告表与真实内核影响线同值）；`verify_workbench_ui.py` 83/83、`verify_report_2d.py` 151/151、`verify_midas_moving_load.py` 74/74 保持通过。边界：只作静力接口荷载，不含规范组合或承载力/裂缝合格判定，未与 Midas 静力转换逐值对拍。

> **2026-12-19 阶段 2 第五十七批（等效静力节点荷载统一导出、真 FEM 静力回代与 Midas 单工况）**：新增 `equivalent_static_loads.py`，只消费已算出的 2D `res.moving_load` / 3D `res.surface_vehicle`：`from_result()` 自动分派并规范化 `bridgestudio.equivalent_static_loads` v1 JSON（唯一 `id`/`load_case`、节点/DOF/N 节点力、轮载/已分配/面外合计、目标与控制侧、接触面/网格与来源指纹）；`validate_document()` 校验汇总平衡、唯一工况名、有限值与节点存在性，`write_json()/read_json()` UTF-8 往返。`replay_model_2d()` 与 `replay_model_3d()` 生成不修改原模型的纯静力回代副本（清空恒载、阶段、车道/影响线、温度、预应力等非目标作用；3D 写全激活单阶段并双写顶层荷载），`backcheck_response_2d()/3d()` 用真实 FEM 静力解对照扫描极值。`export_midas_2d()/export_midas_3d()` 将单组荷载导出为 Midas `.mct` 的 `*STLDCASE + *USE-STLD + *CONLOAD`（单组单文件，明确不是移动荷载定义）；2D `write_midas_2d()` 新增可配置工况名并保持默认 `DL` 逐字节不变。工作台专业结果视图新增 JSON 全量下载与单组 `.mct` 下载。真实 2D `example_influence` 位移/梁端弯矩与真实 3D 影响面节点位移回代均与扫描极值一致，MCT 可回读。守卫 `cases/verify_equivalent_static_loads.py` 离线 **18/18**、本机真跑 **24/24**（含零污染/负例/JSON/MCT 往返）；移动荷载 75/75、3D 轮位 40/40、3D 主链 58/58、工作台 83/83、Midas 移动荷载 74/74、MCT 91/91、2D/3D 报告 151/151 与 149/149、能力矩阵 409/409 保持通过。边界：只导出已算出的静力接口荷载，不重算影响线、不自动判定承载力/裂缝，不等同 Midas 移动荷载逐值对拍。

> **2026-12-19 阶段 2 第五十八批（2D 实际车辆完整状态接入命名作用组合）**：`action_combinations_2d.py` 新增 `vehicle_action_states_2d()`：只消费已算出的 `Solve2DResult.moving_load` 中带 `state_scan.status=ok` 的单车/同步分组，把同位置 N/My/Vz 按截面 A/WT/WB/AW 换算成与永久状态一致的完整 `EffectState`（N/My/Vz + 上下缘线性应力/剪应力），状态 ID 保留车辆工况/分组名与车头位置（如 `CAR@s17`），标量项不冒充完整状态；缺失、重复、非完整扫描与非法名称显式拒绝。`solve_action_combinations_2d(..., vehicle_action_states=...)` 可让对应 `LiveLoadAction2D` 直接使用预计算车辆状态而不重算影响线；当提供预计算状态时组合截面范围收敛到车辆状态覆盖的 BEAM 梁端，多个覆盖作用截面集合不一致直接拒绝，未覆盖截面不补零。`ActionCombinationResult` 新增 `permanent_states` / `action_states` 审计字段，`_clean_base()` 清空 `influences` 使含影响线定义的模型可求静力基准；`action_combination_report.py` 的作用表标注“来源=已算车辆完整状态扫描（未重算影响线）”。真实 FEM-Eigen 2D 车辆列阵 → JTG 基本规则（`vehicle_impact_factor=1.3`）与附加荷载组合，控制状态 `G/P/Q` 可独立回算，沿用既有四表组合计算书。守卫 `cases/verify_vehicle_action_combinations_2d.py` 离线 **10/10**、本机真跑 **14/14**；既有 2D 组合 28/28、组合报告 12/12、组合 UI 21/21、2D 车辆列阵 75/75 保持通过。边界：预计算车辆扫描按轴载原值，不自动乘冲击（基本组合用 `vehicle_impact_factor` 传入）；仍只做线性完整状态组合，不自动判定承载力/裂缝；该入口目前为 Python API，JSON 工程/主界面的车辆预计算状态持久化留后续。

> **2026-12-19 阶段 2 第五十九批（3D 车行道面实际车辆目标响应接入命名作用组合）**：`action_combinations_3d.py` 新增 `VehicleScanAction3D`、`vehicle_scan_action_3d()` 与 `combine_vehicle_response_actions_3d()`，形成 `bridgestudio.vehicle_response_combination_3d` v1。只消费 `res.surface_vehicle.state_scans` 中 `status=ok` 的固定横向多目标并发状态，逐分量保留 `component_map` 的目标节点/DOF 与 `case@x` 状态 ID；横向扫描、独立纵向车道组、目标不齐、error 项、重复 case、目标分量或节点/DOF 不一致均显式拒绝。永久基准、`TemperatureAction3D`、`SettlementAction3D`、`LoadDeltaAction3D` 在同一组目标节点/DOF 上按静力解差值生成完整 `EffectState`，与车辆 `state_scan` 一起交给 `load_combination.combine_rules`；`LiveLoadAction3D` 的梁端 N/My/Vz 通道与目标响应通道显式分离，不混用。`VehicleResponseCombination3DResult` 保留 `permanent_state`、`action_states`、`component_map` 与 `envelopes`；`action_combination_report.py` 新增该 schema 的计算书分支，控制表首列改为“响应目标”，作用表标注预计算车辆来源，概要写“目标数”。真实 FEM-Eigen 3D 箱梁梁格双目标固定横向车辆并发状态 + JTG 基本规则（`vehicle_impact_factor=1.3`）+ 附加节点荷载，控制状态 `G/P/Q` 可独立回算，原模型 `.dat` 与车辆登记未改动。守卫 `cases/verify_vehicle_response_combinations_3d.py` 离线 **9/9**、本机真跑 **13/13**；既有 3D 命名作用组合 26/26、3D 组合报告 14/14、2D 组合报告 12/12、组合 UI 21/21、能力矩阵 413/413 保持通过。边界：仍为单阶段固定线性 BEAM 响应目标组合，不含多阶段/徐变/预应力/索/非线性；车辆状态按轴载原值，不自动叠加冲击；当前为 Python API，JSON 工程与主界面持久化留后续；不自动判定承载力、裂缝或正常使用限值。

> **2026-12-19 阶段 2 第六十批（2D 预计算车辆状态工程 JSON / CLI / 主界面入口）**：`action_combinations_2d.py` 新增 `serialize_vehicle_action_states_2d()` / `parse_vehicle_action_states_2d()`，把 `{作用key: {截面: EffectState[]}}` 序列化为 `{"Q": {"E2_i": [{"state_id":...,"components":...}]}}` 并严格回读；`action_project_to_dict(..., vehicle_action_states=...)` 可把已算车辆状态写入 `bridgestudio.action_cases_2d` v1 工程（默认不传该字段时工程 JSON 不含此键），`load_action_project_2d_full()` 额外返回车辆状态，`load_action_project_2d()` 保持既有三返回兼容；`run_action_project_2d()` 与 CLI `action_combinations_2d.py project.json -o result.json` 自动把工程中的预计算车辆状态传给 `solve_action_combinations_2d`，不重算活载影响线且保留车辆来源/状态 ID。`ui_action_combinations.build_project_payload()` 允许 2D payload 透传 `vehicle_action_states` 并在 3D 显式拒绝；主界面面板说明同步更新。守卫 `cases/verify_vehicle_action_combinations_2d.py` 扩至离线 **14/14**、本机真跑 **18/18**（新增序列化往返、坏截面/重复状态/保留名负例、可选字段零污染、`run_action_project_2d`/`_cli`/主界面入口）；既有 2D 组合 28/28、组合报告 12/12、组合 UI 21/21、能力矩阵 415/415 保持通过。边界：该工程字段仅用于 2D 预计算车辆完整状态组合，车辆轴载原值不自动叠加冲击；3D 工程持久化留后续；不自动判定承载力/裂缝或正常使用限值。

> **2026-12-20 阶段 2 第六十一批（3D 预计算车辆响应工程 JSON / CLI / 主界面入口）**：`action_combinations_3d.py` 新增 `VEHICLE_RESPONSE_PROJECT_SCHEMA = bridgestudio.vehicle_response_cases_3d` v1、`vehicle_response_project_to_dict()`、`load_vehicle_response_project_3d()` 与 `run_vehicle_response_project_3d()`：把 `ModelSpec3D` 基准、`VehicleScanAction3D`（canonical `state_scan`，含 case/component_map/tracer/固定横向元数据）、温度/沉降/附加荷载与显式 `rules` 固化为可审计工程；加载时重新校验 state_scan 目标分量/节点/DOF 一致性与唯一状态 ID，拒绝无 vehicle_scan、梁端 live、坏扫描、规则缺作用与未知字段。CLI `action_combinations_3d.py` 自动识别 `action_cases_3d` 与 `vehicle_response_cases_3d` 两种 schema，`--report-dir` 可一次写出响应目标 HTML/DOCX/CSV ZIP 计算书。`ui_action_combinations.build_project_payload()` 在 3D actions 含 `kind='vehicle_scan'` 时自动构造响应工程（显式 rules，拒绝 rule_template），`run_from_ui()` 调用响应组合入口并复用同源四表/JSON/计算书展示。守卫 `cases/verify_vehicle_response_combinations_3d.py` 扩至离线 **13/13**、本机真跑 **17/17**（新增工程往返、坏扫描/规则缺作用/无车辆/live/坏 kind 负例、run/CLI/报告/主界面入口）；既有 3D 作用工程 26/26、3D 组合报告 14/14、组合 UI 21/21、能力矩阵 417/417 保持通过。边界：3D 响应工程只支持显式 rules（暂不自动 rule_template），仍为单阶段固定线性 BEAM 目标响应组合；车辆轴载原值不自动叠加冲击；不自动判定承载力、裂缝或正常使用限值。

> **2026-12-20 阶段 2 第六十二批（3D 车辆目标响应工程 JTG D60-2015 规则模板闭环）**：`action_combinations_3d.py` 新增 `_parse_rule_template_header()` 与 `_rules_from_template_response_3d()`，让 `vehicle_response_project_to_dict(..., rule_template=...)`、`load_vehicle_response_project_3d()` 和 `run_vehicle_response_project_3d()` 在 3D 目标响应工程中支持 JTG D60-2015 `basic/frequent/quasi/all` 模板：显式 `rules` 与 `rule_template` 必须且只能给一个；`VehicleScanAction3D` 的 `impact_mode=exclude` 用于基本组合时必须显式给 `vehicle_impact_factor`（预计算 state_scan 不自动推算车道冲击系数），频遇/准永久要求 `exclude` 且拒绝冲击系数，`include` 模式不允许叠加冲击系数；模板生成 ULS/频遇/准永久系数并写 basis（如 Q=1.4×1.3=1.82、频遇 0.7、准永久 0.4）。`ui_action_combinations.build_project_payload()` 在 3D `vehicle_scan` 模式下不再拒绝 `rule_template`，`run_from_ui()` 与 CLI/报告四表同源。守卫 `cases/verify_vehicle_response_combinations_3d.py` 扩至离线 **15/15**、本机真跑 **19/19**（新增 all 模板系数/依据、缺冲击系数/含冲击 SLS/include 叠加冲击负例与 UI 模板运行）；既有 3D 作用工程 26/26、3D 组合报告 14/14、组合 UI 21/21、能力矩阵 419/419 保持通过。边界：模板仍是系数生成器，不构成规范合格判定；3D 响应仅限单阶段固定线性 BEAM，车辆轴载原值不自动叠加冲击；不自动判定承载力、裂缝或正常使用限值。

> **2026-12-20 阶段 2 第六十三批（永久作用分量与逐分量分项系数闭环）**：`load_combination.py` 的 `CombinationRule` 新增 `permanent_coefficients`（按永久作用名给 `unfavorable/favorable` 完整系数或二元系数）；`combine_state_envelope()` 逐分量应用系数并仍只枚举“全部永久分量取不利”与“全部取有利”两种全局模式，包络记录 `permanent_mode_min/max` 与 `permanent_action_factors_min/max`，`verify_controlling_state()` 按真实逐分量系数回算；未列分量沿用标量默认，单 `G` 旧口径保持逐位兼容。`action_combinations_2d.py` 新增 `PermanentLoadComponent2D`（追加节点/单元荷载）与 `JTG_PERMANENT_CATEGORIES`，`action_combinations_3d.py` 新增 `PermanentLoadComponent3D`（追加 `NodalLoad3D`）；基准永久作用仍为 `G`，各分量单独求静力差值并作为独立永久状态进入 2D/3D 梁端及 3D 车辆目标响应组合。JTG D60-2015 §4.1.5 表 4.1.5-2 分类乘 `γ0`：混凝土/圬工结构重力 1.2/1.0、钢桥面板钢结构重力 1.1/1.0、预加力 1.2/1.0、土的重力 1.2/1.0、收缩徐变 1.0/1.0、土侧压力 1.4/1.0、水浮力 1.0/1.0；模板支持 `permanent_categories` 与显式最终系数 `permanent_coefficients`，频遇/准永久保持标准值 1.0。工程 JSON 新增可选 `permanent_components` 与规则 `permanent_coefficients`，`load_*_bundle()` 完整往返，`run_*`/CLI/主界面同源；旧三/四元加载器遇永久分量显式拒绝并提示 bundle，不静默丢弃。计算书单列追加永久分量、系数表按分量显示最终系数、控制状态 ID 保留全部分量。守卫 `cases/verify_permanent_action_components.py` 本机 **34/34**（含真实 2D/3D 内核加法对拍）、无内核 CI **30/30**；既有组合内核 24/24、2D 组合 28/28、3D 组合 26/26、2D/3D 组合报告 12/12 与 14/14、组合 UI 21/21、2D 车辆组合 18/18、3D 车辆响应 19/19、2D 活载完整状态 10/10、多车道并发 9/9 保持通过。边界：仍限单阶段固定线性 BEAM；3D 永久分量只收节点荷载；基准变位仍走支座沉降类别；不自动判定承载力、裂缝或正常使用限值，也不宣称 Midas 逐值对拍。

> **2026-12-20 阶段 2 第六十四批（3D 梁端六分量活载状态影响线与命名组合闭环）**：FEM-Eigen `fem_3d.hpp` 的 `LiveBeamStateInfluence3D` / `compute3DLiveBeamStateInfluences()` 将 3D 活载完整状态影响线由 N/My/Vz 扩为 N/Vy/Vz/T/My/Mz 六分量，`example_3d_grillage.cpp` 的 `_live_state.txt` 同步写出六分量（输出顺序 N,Vy,Vz,T,My,Mz），`test_live_state_3d.cpp` 增加横向 lane（DOF=2）的 Vy/Mz 与绕梁轴扭矩 lane（DOF=4）的 T 闭式锚点。BridgeStudio `live_state_concurrent.py` 的 `TargetInfluence` 新增可选 Vy/T/Mz，`parse_live_state_text()` 兼容旧三力文件并拒绝只给部分六分量或长度不一致；`generate_linear_response_states()` / `generate_multilane_response_states()` 支持 3 元 (N,My,Vz) 旧泛函与 6 元 (N,Vy,Vz,T,My,Mz) 六分量泛函且禁止混用。`action_combinations_3d.py` 的 `_section_functionals()` 改为六内力 + N/My 正应力 + Vz 剪应力共 9 个泛函，`_effect_state()` / `_delta_from_base()` 要求并保留六分量，`solve_action_combinations_3d()` 对旧内核缺 Vy/T/Mz 的影响线显式拒绝并提示重编译 `example_3d_grillage.exe`；`component_scope` 更新为 N/Vy/Vz/T/My/Mz，计算书同源输出六分量内力与线性应力。离线/真跑守卫：`cases/verify_action_combinations_3d.py` 扩至离线 **20/20**、本机真跑 **31/31**（解析/旧三力兼容/缺项与长度负例/六元泛函/六分量直接静力对拍/36 状态候选）；`cases/verify_grillage_multilane.py` **17/17**；`cases/verify_permanent_action_components.py` **34/34**；`verify_live_state_concurrent.py` 21/21、2D 活载完整状态 10/10、多车道并发 9/9 保持通过；FEM-Eigen `live_state_influences_3d` 与 `live_state_influences_2d` CTest **2/2** 通过。边界：T/Vy/Mz 仅作梁端内力分量，未做弯扭组合应力、翘曲应力、设计验算或 Midas 移动荷载逐值对拍；3D 组合仍限单阶段一次成桥固定线性 BEAM。

> **2026-12-20 阶段 2 第六十五批（施工阶段成桥态接入 2D/3D 命名作用组合）**：`action_combinations_2d.py` 新增 `_validate_staged_base_2d()` / `_completion_base_2d()`，`action_combinations_3d.py` 的 `_validate_base_spec()` 接受多阶段固定线性基准并新增 `_completion_base_3d()`；`solve_action_combinations_2d/3d()` 与 `combine_vehicle_response_actions_3d()` 对施工阶段序列只解一次原阶段模型，以最终阶段累计成桥内力（2D N/My/Vz、3D 六分量、车辆目标为最终位移）作为永久基准 G，温度/沉降/活载/附加荷载与追加永久分量在成桥线性零永久模型（2D 无阶段零荷载、3D 单阶段全激活零荷载）上增量求差，绝不把施工阶段包络或半成品构型混入运营组合。阶段基准允许固定线性阶段荷载与非 STAGEEVOL 固定有效系数等效预张拉（3D 信息性 `tendons` 不参与求解），最终阶段须激活全部单元；阶段徐变/收缩/龄期 TIME、阶段支座增减、阶段温差、STAGEEVOL、索张拉/下料长度、阶段 CE 覆盖、CABLE/STRUT、K0、非 BEAM 与非线性一律显式拒绝。结果记录 `base_stages` / `stage_ids` / `base_permanent_source='staged_final_cumulative'` / `variable_increment_basis='completed_structure_linear_elastic'`；工程 JSON/CLI/主界面/车辆响应工程与 [action_combination_report.py](action_combination_report.py) 计算书概要/表注同源。新增守卫 `cases/verify_staged_action_combinations.py` 本机 **21/21**、无内核 CI **15/15**（2D/3D 阶段校验负例、替身变体确认 G 来自阶段最终累计而动作在成桥零模型增量、阶段工程/CLI/UI/车辆响应工程往返、真实 2D/3D 阶段与等效预张拉最终累计及活载对拍）；`cases/verify_action_combinations_2d.py` 28/28、`cases/verify_action_combinations_3d.py` 本机 **32/32** / 离线 **21/21**、`cases/verify_permanent_action_components.py` 34/34、2D/3D 组合报告 12/12 与 14/14、组合 UI 21/21、2D/3D 车辆组合 18/18 与 19/19、`verify_live_state_concurrent.py` 21/21、2D 活载完整状态 10/10、多车道并发 9/9、3D 梁格多车道 17/17、组合内核 24/24 保持通过；能力矩阵 **425/425**。边界：G 是最终阶段累计成桥状态，可变作用增量按成桥弹性刚度线性叠加；不包含阶段时变徐变/收缩、阶段温度、截面形成、钢束—混凝土逐阶段协同、承载力/裂缝验算或 Midas 逐值对拍。
> **2026-12-20 阶段 2 第六十六批（阶段预应力放张/重新激活闭环 PRESTRESS_OFF/ON）**：FEM-Eigen `Model2D::Stage` / `Model3D::Stage3D` 新增 `prestressRelease` / `prestressReactivate`，2D `*STAGE` 与 3D `*STAGE` 支持 `PRESTRESS_OFF=<张拉阶段>:<束号>,...` / `PRESTRESS_ON=<张拉阶段>:<束号>,...`；束号按张拉阶段内输入顺序从 1 编号，放张施加 `-Pe` 等效荷载、重新激活施加 `+Pe` 等效荷载，2D 累计荷载精确抵消/恢复，3D 增量求解按当前激活构型卸载/重新加载。同一阶段不能放张并激活同一束，只能引用更早阶段已存在的束，禁止重复放张与未放张激活；与 `STAGEEVOL=1`、2D `TENDON`/`PROFILE` 阶段束、2D/3D 非线性阶段、倒拆法混用一律显式拒绝。程序化构造与 `.dat` 解析统一按阶段内顺序规范化束号；`example_stage` 对生命周期正装跳过仅作诊断的正装-倒拆残差，`--backward` 仍明确报错。BridgeStudio `Stage2D` / `Stage3D` 新增 `prestress_release` / `prestress_reactivate`、`.dat` 确定性输出（排序）与校验，命名作用组合继续以最终阶段累计成桥内力作为 G，结果新增 `stage_prestress_lifecycle` 元数据并在计算书表注写明放张/重新激活。守卫 `cases/verify_stage_prestress_lifecycle.py` 本机 **26/26**、无内核 CI **17/17**；FEM-Eigen `test_2d` 186/186、`test_3d` 166/166、`test_3d_nl` 102/102；`verify_staged_action_combinations.py` 本机 21/21、`verify_action_combinations_2d.py` 28/28、`verify_action_combinations_3d.py` 本机 32/32、组合报告/UI/永久分量/车辆组合保持通过；能力矩阵 **427/427**。边界：生命周期仅作用于固定有效系数阶段等效预张拉，不建立真实钢束单元、不含龄期演化、非线性或阶段徐变耦合，也不自动判定承载力或裂缝；当前入口为 Python API 与 `.dat`，Streamlit 暂未单列生命周期控件。
> **2026-12-20 阶段 2 第六十七批（阶段预应力生命周期接入建造器、ModelDoc 与工作台）**：新增 `stage_lifecycle.py` 的 `parse_stage_lifecycle()` / `apply_stage_lifecycle()`，统一解析并规范化 `[{"stage":4,"release":[[1,1]]},{"stage":5,"reactivate":[[1,1]]}]` JSON（仅允许 stage/release/reactivate，拒绝非正、重复、未知键、空项与非法引用格式）。`build_beam_bridge(..., stage_lifecycle=...)` 与 `build_box_grillage_3d(..., stage_lifecycle=...)` 可直接接收 JSON 字符串或列表；非空要求已开启逐跨施工并设置张拉力 > 0，必要时按连续阶段号补空阶段承载动作，最终由 `BridgeSpec.validate_model()` / `ModelSpec3D` 统一校验引用、状态转换、梁单元激活与 STAGEEVOL/非线性边界。`ModelDoc` 的 `beam_bridge` / `grillage3d` 新增 `stage_lifecycle_json` 参数（默认空；Streamlit 参数面板在逐跨施工且张拉力 > 0 时自动显示文本框），工程 JSON 往返保留；`to_dat()` 写出排序后的 `PRESTRESS_OFF/ON`，空默认 `.dat` 逐字节不变。扩展守卫 `cases/verify_stage_prestress_lifecycle.py` 本机 **45/45**、无内核 CI **33/33**（JSON 正负例、2D/3D ModelDoc 校验/阶段追加/`.dat`/工程往返/面板控件、真实 2D/3D ModelDoc 求解与最终 G 对拍）；`verify_workbench_ui.py` 83/83、`verify_stage_tension_2d.py` 60/60、`verify_stage_tension_3d.py` 145/145、`verify_staged_action_combinations.py` 21/21、能力矩阵 **427/427** 保持通过。边界：生命周期仍只作用于固定有效系数阶段等效预张拉，不建立真实钢束单元，不含龄期演化、非线性或阶段徐变耦合；不自动判定承载力或裂缝，也不宣称与 Midas 逐值对拍。
> **2026-12-20 阶段 2 第六十八批（2D/3D 非线性正装阶段预应力生命周期闭环）**：FEM-Eigen `fem_2d.cpp` 的 2D 非线性正装解除生命周期拒绝，继续用累计荷载求解器，在放张/重新激活阶段追加 `-Pe`/`+Pe` 精确抵消/恢复（非线性下 `AUTO` 按 `TENDON` 解释，生命周期仍显式拒绝）；保留 `TENDON`/`PROFILE`、`STAGEEVOL=1` 与倒拆拒绝。`fem_3d_nl.hpp` 的 `solveModel3DStagesNonlinear()` 新增 `LifecyclePrestress3D` 与 `lifecyclePrestresses`：三维非线性全量平衡在 `psKeep` 中保留原 `+Pe`，放张追加 `-Pe`、重新激活再追加 `+Pe`，按阶段束号（程序化构造统一规范为 1..n）查找并校验引用/状态/激活单元，`STAGEEVOL` 混用与非线性倒拆仍显式拒绝。2D/3D 正装均支持固定有效系数阶段束的生命周期；BridgeStudio 现有 `Stage2D`/`Stage3D`、`ModelDoc` JSON 与组合链路无需改契约，并新增真实 2D `example_stage`、3D `example_3d_stage_nl` 对拍。守卫 `cases/verify_stage_prestress_lifecycle.py` 本机 **49/49**、无内核 CI **33/33**；FEM-Eigen `test_2d` **189/189**、`test_3d` **166/166**、`test_3d_nl` **114/114**；能力矩阵 **427/427** 保持通过。边界：仍只支持固定有效系数等效预张拉，不建立真实钢束单元，不含龄期演化、阶段徐变耦合或规范设计验算；非线性倒拆不支持生命周期，不宣称 Midas 逐值对拍。
> **2026-12-20 阶段 2 第六十九批（阶段预应力生命周期审计、预加力与 PSC/校核口径闭环）**：`stage_lifecycle.py` 新增 `lifecycle_summary()` / `final_status_text()` / `lifecycle_report_table()`，按模型输入整理放张/重新激活动作与每根阶段束的最终活动状态。2D `psc_stage_2d.evaluate()`、`Solve2DResult.prestress_stage_force_tables()` 与 3D `tendon_geometry.psc_check_table()` / `SolveResult.tables()` / `_checks_stage_prestress()` 识别最终已放张束：保留张拉阶段 Pe 历史，但不再计算 σpe / 0.75fpk 的「信息性通过」，改标「最终已放张（不评估）」，重新激活束恢复比较；3D 校核改为仅对最终有效束做张拉控制应力比较，并单列「最终有效预应力合计」。2D/3D 计算书新增「阶段预应力生命周期审计」章，工作台高级表与「7DOF / 预应力」分组同源登记 `stage_prestress_lifecycle_table`；无生命周期模型的默认表头、报告、结果与工作台保持不变。守卫 `cases/verify_stage_prestress_lifecycle.py` 本机 **60/60**、无内核 CI **43/43**；`verify_prestress_loss_2d.py` 358/358、`verify_stage_prestress.py` 120/120、`verify_stage_tension_2d.py` 60/60、`verify_stage_tension_3d.py` 145/145、`verify_report_2d.py` 151/151、`verify_report_3d.py` 149/149、`verify_workbench_ui.py` 83/83、能力矩阵 **427/427** 保持通过。边界：生命周期审计表只整理模型输入，不重新求解；PSC 表仍是信息性辅助，不是规范承载力、裂缝或 Midas PSC 验算。
> **2026-12-20 阶段 2 第七十批（STAGEEVOL=1 与阶段预应力放张/重新激活联动、ACTIVE=0 状态与终态校核）**：FEM-Eigen 2D/3D 线性与非线性正装阶段均支持 `STAGEEVOL=1` 演化束的生命周期：保留首次张拉 `t0`，放张阶段先按当前 `TIME` 演化到理论 `Pe(t)` 再施加 `-Pe(t)`，放张期间继续记录理论龄期状态但不向结构追加 `ΔPe`/预应力增量荷载，重新激活按同一 `t0` 在当前龄期的 `+Pe(t)` 恢复；`StagePrestressState.active` 默认 `true`，仅最终放张状态在 2D `[PRESTRESSSTATE2D]`、3D `stage prestress state` 与非线性 `[PRESTRESSSTATE]` 行末写 `ACTIVE=0`，默认未启用生命周期的输出逐字节不变；倒拆仍拒绝生命周期。BridgeStudio 解除 `STAGEEVOL=1` 与生命周期混用拒绝（命名作用组合仍拒绝 `STAGEEVOL`），`stage_lifecycle` JSON 新增可选 `time`（给追加阶段或原 `TIME=0` 阶段设置龄期，已有正龄期冲突报错）；`prestress_stage_state` 解析可选 `ACTIVE=0/1`（缺省 1），状态表仅在存在放张行时增加「状态」列并保留理论 `LOSS/PE/σpe/σl6`；2D/3D PSC 表与 3D 校核合并模型生命周期与 `ACTIVE=0`，最终放张束标「最终已放张（不评估）」并排除 σpe≤0.75fpk 比较，3D 最终有效合计与张拉控制应力改用 `STAGEEVOL` 最后阶段当前 PE，同时修复 `fem_eigen_stage_nl` 将 `[PRESTRESSSTATE]` 误当梁端内力解析的问题。守卫 `cases/verify_stage_prestress_lifecycle.py` 本机 **97/97**、无内核 CI **63/63**；FEM-Eigen `test_2d` **196/196**、`test_3d` **170/170**、`test_3d_nl` **119/119**；`verify_prestress_loss_2d.py` 358/358、`verify_stage_prestress.py` 120/120、`verify_stage_tension_2d.py` 60/60、`verify_stage_tension_3d.py` 145/145、`verify_report_2d.py` 151/151、`verify_report_3d.py` 149/149、`verify_workbench_ui.py` 83/83、`cases/verify_staged_action_combinations.py` 21/21、能力矩阵 **427/427** 通过。边界：报告只消费本次求解结果，不重新求解、不自动给出承载力或裂缝合格判定；逐跨施工梁格在成桥构型放张后轴压归零，但分期激活形成的次内力残差保留，重新激活与对应参考模型一致；不宣称 Midas 逐值对拍。
> **2026-12-20 阶段 2 第七十一批（命名作用组合接纳 STAGEEVOL=1 与生命周期阶段基准）**：`action_combinations_2d.py` 的 `_validate_staged_base_2d()` 与 `action_combinations_3d.py` 的 `_validate_base_spec()` 解除对 `STAGEEVOL=1` 的一律拒绝：阶段基准允许固定线性阶段荷载及固定有效系数或 `STAGEEVOL=1` 龄期演化的等效预张拉（含 `PRESTRESS_OFF/ON` 生命周期）；阶段 `TIME` 仅允许用于纯弹性 `STAGEEVOL=1` 预张拉演化，要求全部阶段 `TIME>0`、有限且不倒退，并继续拒绝阶段 `creep_specs/shrinkage_specs/creep_dphi` 与模型徐变收缩/K0 耦合、阶段支座增减、阶段温差、索张拉、阶段 CE 覆盖、CABLE/STRUT、非 BEAM 与非线性。阶段求解器仍只解一次，以最终累计 `final_beam`／最终位移作为 G；温度、沉降、附加荷载、活载与追加永久分量仍在成桥零永久模型上增量求解。STAGEEVOL 阶段结果新增 `stage_prestress_evolve=true` 与 `stage_times` 审计字段，2D/3D 常规组合与 3D 车辆目标响应组合均通过工程 JSON/CLI/主界面/计算书同源透传；`action_combination_report.py` 表注写明“STAGEEVOL=1 龄期演化预张拉、最终累计 G 已反映末阶段有效力与生命周期、组合侧不重算损失”。守卫 `cases/verify_staged_action_combinations.py` 本机 **32/32**、无内核 CI **24/24**（新增 STAGEEVOL+生命周期校验、缺 TIME/倒退/徐变负例、阶段时间与工程往返、2D/3D 真实内核 G/增量对拍）；`cases/verify_stage_prestress_lifecycle.py` 本机 **99/99**、无内核 CI **65/65**；`verify_prestress_loss_2d.py` 358/358、`verify_stage_prestress.py` 120/120、`verify_stage_tension_2d.py` 60/60、`verify_stage_tension_3d.py` 145/145、`verify_report_2d.py` 151/151、`verify_report_3d.py` 149/149、`verify_workbench_ui.py` 83/83、能力矩阵 **427/427** 保持通过。边界：STAGEEVOL 龄期演化仍只作用于等效预张拉（不建立真实钢束单元）；组合不含阶段/模型徐变收缩、截面形成、钢束—混凝土逐阶段协同、承载力/裂缝判定或 Midas 逐值对拍。
> **2026-12-20 阶段 2 第七十二批（3D 阶段预应力束逐节点 PROFILE 与钢束几何转换）**：FEM-Eigen `Model3D::Prestress3D` 新增 `profile`，`*STAGE ... PRESTRESS=<elems>:P=<P>:PROFILE=e0,e1,...[:LOSS=...|:LOSSREF=...]` 与旧 `E/S` 互斥、点数必须等于单元数 + 1；三维线性 `solveModel3DStages()` 与非线性正装 `solveModel3DStagesNonlinear()` 共用 `prestressProfileEquivalentLoads3D()`，按相邻梁节点间直线筋段施加端点力 `±Pe·u` 与关于梁节点的力矩 `r×±Pe·u`，支持变高梁、梁节点抛物线采样与非共线折线链；常量 PROFILE 在直梁链上退化为旧 `E=`，生命周期放张/重新激活与 `STAGEEVOL=1` 龄期增量沿用同组逐节点荷载。BridgeStudio `Prestress3D.profile` 的校验/`.dat` 输出保留 ELEM 链序与 `LOSS`/`LOSSREF` 分支；`TendonDef.prestress_profile_kwargs(model, elems=...)` 将变高 `PARABOLIC` / `POLYLINE` 在模型梁节点 x 上采样为局部竖向偏心 `profile_k = tendon_z(x_k) - beam_node_z_k`，校验无分支开链、x 严格递增、首末 x 与 `x0/x1` 一致、节点横向 y 与束横向 y 一致；多单元链按较小 x 端出发，单单元按 `EN` 的 `n1→n2` 自动定向，不修改模型、不写文件，仍须调用方显式 `Prestress3D(**kw)` 才进入求解。旧 `TendonDef.prestress_kwargs()` 与 `candidate_row()` 的共线抛物线候选边界不变。守卫 `cases/verify_tendon_geometry.py` **71/71**、`verify_stage_prestress.py` 本机 **132/132** / 离线 **42/42**（含真实 3D 线性变高抛物线/折线/反向单单元/常量旧 `E=` 对拍与非线性折线对拍）；FEM-Eigen `test_3d` **185/185**、`test_3d_nl` **122/122**、`test_2d` **196/196**；`verify_report_3d.py` 149/149、`verify_workbench_ui.py` 83/83、`cases/verify_staged_action_combinations.py` 32/32、能力矩阵 **427/427** 保持通过。边界：PROFILE 只表达相对梁节点的竖向偏心，不表达独立横桥向偏位，不建立独立钢束单元或钢束—混凝土逐阶段协同，不自动判定承载力或裂缝；报告只消费已算结果，不重新求解、不自动给出承载力或裂缝合格判定，也不宣称 Midas 逐值对拍。

> **2026-12-20 阶段 2 第七十三批（3D 梁格曲线钢束归一化输入接入建造器、ModelDoc 与工作台）**：`tendon_geometry.py` 新增 `LocalTendonPoint3D` / `LocalTendonProfile3D` 与 `parse_local_tendon_profile()`，用归一化跨内里程 `s∈[0,1]` 定义一跨重复使用的局部竖向偏心 `e`（m，形心上方为正）：`PARABOLIC` 给 `e0/e1/sag`，`POLYLINE` 给 `points:[{s,e}]`（`s` 必须从 0 严格递增到 1）；含全跨最大偏心解析检查、`to_tendon_def()` 清单/几何对象生成，非法 JSON/未知键/段型/控制点/非有限值给中文拒绝。`grillage_3d.build_box_grillage_3d()` 新增 `stage_tension_profile`（JSON 字符串/字典/已建对象），逐跨按梁节点实际 x 采样成 `Prestress3D.profile`：默认空不写 `PROFILE=`、既有 `.dat` 与 12 格黄金哈希逐位不变；非空要求 `staged=True`、`stage_tension_kN>0`，与标量 `stage_tension_e/stage_tension_s` 互斥，按线形真实极值检查截面半高并生成 9 条同源 `TendonDef`（弧长/采样/几何审计/PSC 辅助表可用）；与 `LOSS=`/`LOSSREF=`、生命周期、`STAGEEVOL=1` 可组合。`ModelDoc.DEFAULTS/FIELDS["grillage3d"]` 新增 `stage_tension_profile_json`（默认空，逐跨施工时显示，Streamlit 参数面板自动出现），`_grillage3d_tension_checks()` 对语法、未知键、标量互斥、无张拉力、超截面半高给中文提示，`.dat` 与建造器同源。守卫 `verify_stage_tension_3d.py` **177/177**（新增归一化线形采样、`.dat` PROFILE、LOSSREF/生命周期/STAGEEVOL 组合、20+ 负例、ModelDoc/控件与真实 3D 梁格 PROFILE 对手算节点荷载线性对拍）、`cases/verify_tendon_geometry.py` **77/77**、`verify_capability_matrix.py` **427/427**（§3 `grillage3d` 覆盖更新为 22/23/0）；`verify_model_doc.py` 56/56、`cases/verify_workbench_ui.py` 83/83 保持通过。边界：归一化线形按当前箱梁梁格梁形心 z=0 使用，剖面偏心仅表示竖向局部偏心；不建立独立钢束单元、不含横向偏位/钢束—混凝土协同，不自动判定承载力或裂缝，报告只消费已算结果。

> **2026-12-20 阶段 2 第七十四批（2D 梁桥阶段预应力逐节点 PROFILE 与归一化曲线输入）**：FEM-Eigen `Model2D::Prestress.profile` 扩展至 `*STAGE_PRESTRESS` 阶段 EQUIV：支持 `PROFILE=e0,e1,...`（m，向下为正，与 `E1/E2/F` 互斥、点数=单元数+1），按相邻梁节点直线筋段施加端点力 `±Pe·u` 与节点力矩 `r×F`，常量偏心与旧 `E1=E2` 逐位一致，多点折线/抛物线采样可表达，并与 `STAGEEVOL=1` 的 `ΔPe` 增量联动；两端 dof1 固定与生命周期 `PRESTRESS_OFF/ON` + PROFILE 继续显式拒绝，非阶段 `*PRESTRESS METHOD=EQUIV PROFILE` 仍保持拒绝边界。BridgeStudio `StagePrestressDef` 新增 `profile`（Pydantic/`validate_model()` 校验点数、有限性、E1/E2/F 互斥）并在 `.dat` 写 `PROFILE=`；`build_beam_bridge(stage_tension_profile=...)` 复用与 3D 相同的归一化 PARABOLIC/POLYLINE JSON（`s∈[0,1]`，e/sag 相对梁形心向上为正），每跨按梁节点采样后集中换算成内核向下为正的 `PROFILE`，检查全跨最大偏心不超截面半高、与旧标量 e/F 互斥；`ModelDoc.DEFAULTS/FIELDS["beam_bridge"]` 新增 `stage_tension_profile_json`（默认空，逐跨施工时显示），中文校验、项目 JSON/`content_sha256` 与 Streamlit 参数面板同源。PSC 阶段辅助表按逐节点 `profile` 重建束长/平均力伸长量。守卫 `verify_stage_tension_2d.py` 60→**80/80**（真实 2D 阶段 PROFILE 与独立手算节点荷载对拍、PSC 束长、ModelDoc/负例）、FEM `test_2d` 196→**211/211**、`test_tendon_profile_2d` 保持通过；`verify_capability_matrix.py` **427/427**（§3 `beam_bridge` 更新为 21/21/0）；`verify_model_doc.py` 56/56、`cases/verify_workbench_ui.py` 83/83、`verify_prestress_loss_2d.py` 358/358 保持通过。边界：仍为等效荷载法，不建立真实钢束单元或钢束—混凝土协同；`PROFILE` 只表示竖向局部偏心，不自动判定承载力或裂缝，报告只消费已算结果。

> **2026-12-20 阶段 2 第七十五批（三维梁端释放接入 ModelSpec3D / FEM `*RELEASE`）**：FEM-Eigen 三维 `BEAM` 新增 `*RELEASE`，对标 Midas `FRAME-RLS` 的 6 个局部自由度 `N/VY/VZ/T/MY/MZ`，按静力凝聚修正刚度、分布荷载/自重、温度/无应力曲率等一致节点荷载及收缩初应变；杆端内力恢复时释放端强制为 0，内铰造成的零刚度节点转角在无节点弯矩时自动补零、有节点弯矩时显式报错。仅支持线性静力与线性施工阶段；`BEAM7`、非线性静力/非线性阶段、模态/屈曲等共用刚度入口显式拒绝。BridgeStudio `model_spec_3d.py` 新增 `Release3D` 与 `ModelSpec3D.releases`，`to_dat()` 在 `*BOUNDARY` 后输出 `*RELEASE`（默认空不写、既有 `.dat` 逐位不变），Pydantic 与 `validate_model_3d()` 双重拒绝不存在单元、非 `BEAM`/`BEAM7`、重复分量与非法分量；工作台 2D 释放表不再污染 3D 模型并给出入口提示。守卫 `cases/verify_beam_release.py` 本机 **18/18**（2D/3D 导出、负例与真实 3D 跨中内铰闭式挠度/释放端 `My=0` 对拍；无内核 exe 的 CI 自动跳过真跑，执行 **13/13** 离线锚点）、FEM `test_3d` **204/204**、`test_3d_nl` **124/124**；`verify_capability_matrix.py` 427/427、`verify_workbench_ui.py` 83/83 保持通过。边界：3D 释放未做 Midas `*FRAME-RLS` 本体逐值对拍；`ModelSpec3D` 暂无 Streamlit 控件，当前为 Python API / `.dat` opt-in；不自动判定承载力或裂缝。

> **2026-12-20 阶段 2 第七十六批（三维梁端释放前处理可达与 Midas 3D FRLS payload）**：`model_spec_3d.py` 新增 `parse_release_3d_spec()`，统一解析 `Release3D` 数组/dict/JSON（严格键 `elem`/`end`/`types`，`end` 兼容 `I/J/1/2`，`types` 仅 `N/VY/VZ/T/MY/MZ`，中文拒绝坏 JSON/未知键/旧 2D `M`/重复分量）；`grillage_3d.build_box_grillage_3d()` 新增 `releases` 参数，默认 None 不写 `*RELEASE`、既有 `.dat` 与 12 格黄金哈希不变；第七十六批时与车道活载互斥（第七十七批起允许显式冲击），不存在梁格单元显式中文报错。`ModelDoc.DEFAULTS/FIELDS["grillage3d"]` 新增默认空 `releases_json` 文本控件，Streamlit 参数面板按元数据自动显示，`_grillage3d_release_checks()` 在建模前拦截坏 JSON/旧分量/非法冲击配置，`content_sha256` 与工程 JSON 自动纳入。`midas_links.beam_release_payload()` 扩展为 2D `N/V/M` 与 3D `N/VY/VZ/T/MY/MZ` 共用的 7 位 `/db/FRLS` 标志（`[Fx,Fy,Fz,Mx,My,Mz,Mb]`），同一单元两端/多条释放按位 OR 合并，拒绝 2D/3D 混合列表。守卫 `cases/verify_beam_release.py` 由 18 扩至 29（无内核 exe CI 23），`cases/verify_midas_links.py` 8→**12/12**；`verify_capability_matrix.py` **427/427**、`verify_model_doc.py` 56/56、`cases/verify_workbench_ui.py` 83/83、`verify_stage_tension_3d.py` 177/177 保持通过。边界：Midas 云端 API 当前返回 `client does not exist`，3D `/db/FRLS` 仅完成离线 payload 契约，未做 Midas 本体逐值对拍；3D 释放仅支持线性静力/线性阶段，模态/屈曲/非线性/BEAM7 拒绝；报告只消费已算结果，不自动判定承载力或裂缝。

> **2026-12-20 阶段 2 第七十七批（三维释放模型显式冲击活载与 lane_impacts 前处理入口）**：FEM-Eigen `fem_3d.hpp::resolveLaneImpact3D()` 检测到成桥构型含端部释放时直接中文报错，不再由通用 `catch` 静默按 `1+μ=1.0` 输出包络；释放模型在全部车道显式给出 `IMPACT=1+μ`（≠1.0）时，`scanLane3D()` 走支持释放的 `assembleModel3D()`/`beam3DLocalEndForces()`，可正常计算 `*LANE_3D` 内力包络与 `--live-state-influence` 完整状态影响线，释放端对应内力为 0；位移包络按规范本就不计冲击，不依赖模态。`grillage_3d.build_box_grillage_3d()` 去除释放+车道一刀切互斥：未给 `lane_impacts` 或给 `1.0`（自动冲击哨兵）时中文拒绝，给显式 `1+μ≠1.0` 时允许并同时写出 `*LANE_3D` 与 `*RELEASE`。`ModelDoc.FIELDS["grillage3d"]` 新增默认空文本控件 `lane_impacts`（与 `lane_ys` 同为 extra control，不进 DEFAULTS，故 12 格默认 `.dat` 哈希不变），`_parse_lane_impacts_text()`、`_grillage3d_release_checks()` 与 `_param_checks_3d()` 校验数值/数量/自动冲击 1.0 边界，Streamlit 参数面板自动显示。守卫 `cases/verify_beam_release.py` 本机 **35/35** / 无内核 exe CI **28/28**（新增释放+显式冲击活载真跑，检查基准释放端活载 `My` 非零、释放后 `E1J` 活载 `My≈0` 且另一端仍非零；新增 ModelDoc 显式冲击/1.0/数量不符正负例）；FEM `test_3d` **209/209**、`test_3d_nl` **124/124**；`verify_capability_matrix.py` **427/427**（§3 `grillage3d` 更新为 23/25/0）；`verify_model_doc.py` 56/56、`cases/verify_workbench_ui.py` 83/83、`verify_stage_tension_3d.py` 177/177、`cases/verify_grillage_multilane.py` 17/17 保持通过。边界：自动冲击（`IMPACT` 缺省/1.0）、模态/屈曲、非线性和 BEAM7 仍不支持释放；显式 `IMPACT` 必须由用户提供并核对规范值，程序不自动查表；Midas 云端 API 仍不可用；报告只消费已算结果。

> **2026-12-20 阶段 2 第七十八批（三维释放模型模态/屈曲凝聚与自动冲击恢复）**：FEM-Eigen `fem_3d.hpp` 新增 `beamReleaseTransform3D()`，统一以局部释放变换 `C` 对 12×12 刚度 `K`、Euler/Timoshenko 一致质量 `M`（Guyan 静力凝聚 `CᵀMC`）和一致几何刚度 `Kg`（先由 `Krr⁻¹Krf` 恢复释放端位移求物理轴力，再作 `CᵀKgC`）投影，释放行列严格为 0；`assembleStiffness3D(m, dm, allowBeamReleases)` 默认仍拒绝释放以保护非线性/稳定/索力优化路径，`computeNaturalFrequencies3D()` 与 `computeBucklingResult3D()/Factors` 走 `allowBeamReleases=true`，带释放模型传外部切线 `Kt` 显式拒绝；`resolveLaneImpact3D()` 对释放模型按成桥释放模态竖向基频自动求 `1+μ`，模态失败或无有效基频直接抛错不静默按 1.0，显式 `IMPACT≠1.0` 仍为手动覆盖。BridgeStudio `grillage_3d.build_box_grillage_3d()` 与 `ModelDoc` 解除释放模型自动冲击禁令：`lane_impacts` 缺省/`1.0` 均交内核按释放模态自动求冲击，非 `1.0` 显式值仍可覆盖，12 格默认 `.dat` 黄金哈希不变。守卫 `cases/verify_beam_release.py` 本机 **36/36** / 无 exe CI **28/28**（新增释放模态自动冲击真跑：`impact_factor>1`、释放端 `My≈0`、固定端仍非零；保留显式 1.25 冲击对拍）、FEM `test_3d` **216/216**、`test_3d_nl` **124/124**；`verify_capability_matrix.py` **427/427**（§3 `grillage3d` 23/25/0）、`verify_model_doc.py` 56/56、`cases/verify_workbench_ui.py` 83/83、`verify_stage_tension_3d.py` 177/177 保持通过。边界：释放凝聚只覆盖 BEAM 线性模态与线性屈曲，非线性静力/阶段、稳定路径、索力优化与 `BEAM7` 仍不支持释放；Midas 云端 API 仍不可用，3D `*FRAME-RLS` 仅离线 payload 契约，不宣称 Midas 本体逐值对拍；报告只消费已算结果，不自动判定承载力或裂缝。

> **2026-12-20 阶段 2 第七十九批（2D/3D 释放模型接入命名作用组合、释放端归零审计与自动冲击回显）**：`action_combinations_2d.py` / `action_combinations_3d.py` 新增释放配置校验与 `release_condensation` 审计：校验释放单元存在且为 BEAM、分量合法且不重复；在永久基准、各可变作用状态与组合包络上逐一核查释放端对应 `N/My/Vz`（2D）或 `N/Vy/Vz/T/My/Mz`（3D）保持 0，残差超过 `max(1e-7, 1e-9×同分量全局幅值)` 直接中文报错，不把释放端非零内力带入组合；无释放模型不写 `release_condensation`，既有结果零污染。3D 释放模型车道活载进入命名组合时按内核释放模态自动冲击，结果 `release_condensation.live_lane_factors` 回显逐车道 `impact/factor`（2D 同口径）；2D/3D 工程 JSON/CLI、Streamlit 当前模型注入与 `action_combination_report.py` 作用表注/报告边界同步展示释放数量、已核查分量与最大残差/容差，报告仍只消费已算结果、不重新求解、不自动判定承载力或裂缝。守卫 `cases/verify_action_combinations_2d.py` 本机 **32/32** / 无内核 CI **24/24**、`cases/verify_action_combinations_3d.py` 本机 **36/36** / 离线 **23/23**、`cases/verify_staged_action_combinations.py` 本机 **33/33** / 无内核 CI **24/24**、`cases/verify_action_combination_report.py` **13/13**、`cases/verify_action_combination_ui.py` **22/22**。边界：只支持静力线性 BEAM 释放（非线性/稳定路径/BEAM7 仍拒绝）；车辆目标预计算响应组合只登记释放配置、不做全梁端零值审计；Midas 云端 API 仍不可用，不宣称 Midas 3D 本体对拍。

> **2026-12-20 阶段 2 第八十批（2D 阶段束 PROFILE 与预应力生命周期联动）**：FEM-Eigen `fem_2d.cpp` 解除 `solveModel2DStages()` 对 `PROFILE` 阶段束的生命周期拒绝，放张/重新激活复用 `applyEquivPrestressLoads2D()` 的逐节点荷载分支：固定束按 `-Pe/+Pe` 精确抵消/恢复，`STAGEEVOL=1` 束放张期间保留理论龄期状态且不追加增量，重新激活按当前龄期有效力恢复（2D 线性累计荷载与非线性正装均支持；`TENDON`/非线性 `METHOD=AUTO`、两端 `dof1` 固定与倒拆边界不变）。3D 线性/非线性原有 `prestressProfileEquivalentLoads3D()` 生命周期路径经回归确认。BridgeStudio `BridgeSpec.validate_model()`、`build_beam_bridge()` 与 `ModelDoc` 解除 2D `PROFILE+生命周期` 拒绝，2D/3D 曲线束均可与 `PRESTRESS_OFF/ON`、`STAGEEVOL=1`、`LOSSREF` 同用；PSC 信息表按 PROFILE 重建束长，最终已放张束不参与 σpe≤0.75fpk 比较。守卫 `cases/verify_stage_prestress_lifecycle.py` 本机 **111/111** / 无内核 CI **69/69**、FEM `test_2d` **218/218**、`test_3d` **223/223**、`test_3d_nl` **130/130**。边界：仍为等效荷载法，不建立真实钢束单元或钢束—混凝土逐阶段协同，不自动判定承载力或裂缝，不宣称 Midas 逐值对拍。

> **2026-12-21 阶段 2 第八十一批（施工阶段徐变/收缩/阶段 DPHI 纳入命名作用组合永久基准 G）**：复用 FEM-Eigen 既有阶段时变求解器，`action_combinations_2d.py` 的 `_validate_staged_base_2d()` 与 `action_combinations_3d.py` 的 `_validate_base_spec()` 解除对施工阶段时变的一律拒绝。2D 接纳阶段 `StageCreepDef`/`StageShrinkageDef` 与模型龄期曲线（`creep_model`/`shrinkage_model`、解析式/曲线/JTG 参数）+ 阶段 `TIME`，并允许与 `STAGEEVOL=1`、`PRESTRESS_OFF/ON` 叠加；非 `STAGEEVOL` 的正 `TIME` 必须有模型徐变/收缩龄期曲线、有限且不倒退，同一阶段 `TIME` 与阶段级徐变/收缩互斥；模型顶层 `*CREEP`/`*SHRINKAGE` 在多阶段求解中会被阶段参数覆盖，组合校验显式拒绝并提示改用阶段参数或模型龄期曲线。3D 多阶段接纳 `creep_phi`/`creep_chi`/`shrinkage_ecs` 与阶段 `creep_dphi`（有限、DPHI≥0）；继续拒绝非 `STAGEEVOL` 阶段 `TIME`、模型龄期曲线字段 `creep_phi0`/`creep_rh`/`shrinkage_ts` 与 `k0_creep_couple`。阶段模型仍只解一次，最终累计 `final_beam`（2D N/My/Vz、3D 六分量）作为永久 G 并已含徐变/收缩/阶段龄期效应；温度/沉降/附加荷载/活载/追加永久分量在 `_completion_base_2d()` / `_completion_base_3d()` 清除模型与阶段时变参数后的成桥弹性结构上瞬时增量求解，`_completion_base_2d` 清空全部徐变收缩字段，`_completion_base_3d` 重置为全激活单阶段零永久模型，组合侧不重演时变。2D/3D 常规组合与 3D 车辆目标响应结果在配置时变时写 `base_time_effects` 审计（2D 模型/阶段来源与阶段时间，3D `creep_phi`/`creep_chi`/`shrinkage_ecs`/`stage_dphis`）；`action_combination_report.py` 表注与报告边界写明 G 含时变、增量清时变、组合侧不重演；UI 说明同步。验证：`cases/verify_staged_action_combinations.py` 本机 **40/40**、无内核 CI **29/29**（新增 2D/3D 阶段时变校验负例、顶层 `*CREEP` 拒绝、2D 阶段徐变/收缩真实核跨中弯矩差 390.625 且 G/增量对拍、3D `creep_phi/shrinkage_ecs/DPHI` 真实六分量差 4.72e6 且 G/增量对拍）；`cases/verify_action_combinations_2d.py` 本机 **32/32** / 无内核 **24/24**、`cases/verify_action_combinations_3d.py` 本机 **36/36** / 无内核 **23/23**、`cases/verify_action_combination_report.py` **14/14**、`cases/verify_action_combination_report_3d.py` **15/15**、`cases/verify_action_combination_ui.py` **22/22**、`verify_capability_matrix.py` **427/427**、`verify_model_doc.py` 56/56、`cases/verify_workbench_ui.py` 83/83、`verify_stage_tension_3d.py` 177/177、`cases/verify_stage_prestress_lifecycle.py` 111/111、`cases/verify_midas_links.py` 12/12、`cases/verify_midas_feature_gap.py` 60/60 保持通过。边界：本批只把阶段求解器一次算出的徐变/收缩/龄期效应纳入永久 G，可变作用不重新发展徐变/收缩；3D 模型龄期曲线与非 `STAGEEVOL` `TIME` 仍不支持；不含钢束-混凝土逐阶段协同、截面形成、承载力/裂缝验算或 Midas 逐值对拍，报告只消费已算结果、不重新求解、不自动给出合格判定。

> **2026-12-21 阶段 2 第八十二批（3D 线性阶段龄期徐变与 JTG 收缩增量补齐并接入命名作用组合）**：FEM-Eigen `fem_3d.hpp::solveModel3DStages()` 补齐 3D 线性阶段龄期徐变：配置解析式 `*CREEP PHI0/T0/BETAH/POWER` 或 JTG 3362 `RH/H/HTH/FCM/T0/[TS]` 曲线时，阶段 `TIME>0` 按 `Δφ=φ(t)−φ(t_prev)` 对上一阶段已积累梁端应力施加徐变松弛等效荷载；同阶段 `TIME` 与手写 `DPHI` 并存时 `TIME` 优先（与非线性 3D 同口径），配置龄期曲线且 `TIME` 倒退时显式拒绝。JTG `RH/FCM` 混凝土模型未写 `*SHRINKAGE ECS=` 时按附录 C.1 从首次激活龄期（阶段 `TIME`，缺省 `T0`）至当前 `TIME` 逐阶段施加收缩增量，收缩应力进入后续阶段 `Δφ` 徐变松弛；显式 `ECS=` 仍只在首次激活施加一次；默认无龄期曲线或 `TIME=0` 保持原静态 `PHI/ECS` 与 `DPHI` 数值路径。BridgeStudio `action_combinations_3d.py` 新增 `_model_age_curve_info_3d()` 并扩展 `_time_effect_info_3d()` / `_validate_base_spec()`：多阶段命名组合接纳上述 3D 模型龄期曲线 + 阶段 `TIME`，要求全部阶段 `TIME>0`、有限不倒退，解析 `creep_phi0` 与 JTG `creep_rh/creep_fcm` 互斥；JTG 曲线须 `creep_rh/creep_fcm` 同时大于 0 且模型 `creep_h>0` 或 BEAM 实常数 `HTH>0`，`shrinkage_ts` 仅与 JTG 曲线同用，龄期曲线模式下同阶段 `TIME` 与 `creep_dphi` 互斥；`k0_creep_couple` 与元素无应力曲率继续显式拒绝。阶段求解器只解一次，最终累计 G 含龄期曲线效应，温度/沉降/活载/附加荷载/追加永久分量在清除全部时变参数后的成桥弹性模型上瞬时增量求解；`base_time_effects` 审计新增 `creep_phi0/creep_t0/creep_beta_h/creep_power/creep_rh/creep_h/creep_fcm/shrinkage_ts/age_curve/jtg_curve`，报告、UI 与文档同步写明组合侧不重演时变。验证：FEM-Eigen `test_3d` **233/233**（新增解析 `PHI0` 端位移 `(1+Δφ)u1`、手写 `DPHI` 等价、JTG `RH/FCM` 按理论厚度、JTG 收缩增量与徐变松弛递推、中间阶段轴力、龄期倒退拒绝 10 项锚点）、`test_3d_nl` **130/130**；BridgeStudio `cases/verify_staged_action_combinations.py` 本机 **44/44** / 无内核 CI **31/31**（3D 真实核：解析龄期曲线与逐阶段手写 `DPHI` 最大差 `1.48e-11`、对弹性解最大差 `1.87e4`；JTG 曲线对弹性解最大差 `5.47e6`，G/增量逐分量对拍）；`cases/verify_action_combinations_3d.py` 本机 **36/36** / 离线 **23/23**、`verify_action_combinations_2d.py` 本机 **32/32** / 无内核 **24/24**、组合报告 14/14 与 15/15、组合 UI 22/22、能力矩阵 **427/427**、模型文档 56/56、工作台 UI 83/83、3D 阶段预应力 177/177、阶段生命周期 111/111、Midas links 12/12、Midas 功能差距 60/60 保持通过；顺带补齐 `verify_3d_key_parity.py` 对 `FINAL`/`STAGEEVOL`/`PRESTRESS_OFF`/`PRESTRESS_ON` 四项历史映射（33→35 键）后，3D 键同源守卫 **45/45** 通过。边界：仍不使用 K0 耦合、非线性 3D 阶段、索承体系或板壳进入命名组合；可变作用不重新发展徐变/收缩，不含钢束—混凝土逐阶段协同、截面形成、承载力/裂缝验算或 Midas 逐值对拍，报告只消费已算结果、不自动给出合格判定。

> **2026-12-21 阶段 2 第八十三批（3D 梁格施工阶段龄期徐变/收缩前处理与工作台入口）**：`grillage_3d.py` 新增 `parse_age_creep_params_3d()` 严格解析 `age_creep` JSON/对象：`mode=PHI0` 用 `creep_phi0/creep_t0/creep_beta_h/creep_power`，`mode=JTG` 用 `creep_rh/creep_h/creep_fcm/creep_t0/shrinkage_ts`，拒绝未知键/混用/非有限/负值/缺必填项；`build_box_grillage_3d()` 新增 `creep_phi`/`creep_chi`/`shrinkage_ecs` 与 `age_creep`，输出到 `ModelSpec3D` 对应字段，默认全零不写 `*CREEP`/`*SHRINKAGE`/`TIME`，既有 `.dat` 逐位不变；启用龄期曲线时要求 `staged=True`、给出三阶段 `stage_times_days` 且全部阶段 `TIME>0` 不倒退，生命周期追加阶段须在 JSON entry 给 `time`，JTG 模式要求 `creep_h>0` mm。`ModelDoc`/Streamlit `grillage3d` 新增 `creep_phi`、`creep_chi`、`shrinkage_ecs` 三个数值控件和 `age_creep_json` 文本控件，`_grillage3d_creep_checks()` 与 `_grillage3d_merge_lifecycle_times()` 提供中文先验校验，工程 JSON 往返保留并重建逐位一致 `.dat`；`result_3d.py::stage_time_effect_note()` 修正旧文案，明确线性 3D 阶段在 `TIME>0` 时按相邻正龄期施加徐变松弛、`TIME=0` 不发展曲线。验证：新增 `cases/verify_stage_creep_3d.py` 本机 **14/14** / 无内核 CI **11/11**（默认零污染、PHI0/JTG JSON 与非法输入、建造器/ModelDoc/工程往返、生命周期缺 time 拒绝、阶段说明、真实内核 PHI0 与手写 DPHI 差 `1.48e-11` 且组合 G/增量对拍、JTG 真跑改变六分量 `5.47e6`）；`verify_model_doc.py` **56/56**（更新线性 3D 阶段说明断言）、`verify_workbench_ui.py` 83/83、`verify_capability_matrix.py` **429/429**、`cases/verify_optin_reachability.py` **155/155**、`cases/verify_stage_tension_3d.py` 177/177、`cases/verify_staged_action_combinations.py` 本机 44/44 / 无内核 31/31、`cases/verify_action_combinations_3d.py` 36/36 / 23/23 保持通过。边界：JTG 梁格需统一理论厚度 `creep_h>0` mm；显式 `shrinkage_ecs` 非 0 时优先于 JTG 阶段收缩增量，`creep_phi` 可与龄期曲线叠加；仍不接 K0 耦合、非线性 3D 组合、钢束—混凝土逐阶段协同、承载力/裂缝验算或 Midas 逐值对拍，报告只消费已算结果。

> **2026-12-21 阶段 2 第八十四批（2D 梁桥施工阶段龄期徐变/收缩前处理与 ModelDoc 工作台入口）**：`bridge_spec.py::build_beam_bridge()` 新增 `age_creep`（复用严格 JSON 解析，支持 `PHI0` 解析曲线或 `JTG RH/H/FCM` 曲线）与 `creep_t_end`，启用时要求 `creep_t_end > t0` 且与旧 `creep_rh/creep_h/creep_fcm/shrinkage_ts` 互斥；非逐跨施工自动生成加载/读数两阶段，逐跨施工自动为各阶段填 `t0+i·7` 并在需要时追加最终读数阶段，生命周期追加阶段须在 entry 中给正 `time`，最终校验阶段 TIME >0、不倒退；PHI0/JTG 参数写回 `BridgeSpec`（JTG 未给 `creep_h` 时沿用截面几何理论厚度），默认不写 `*CREEP_MODEL`/`TIME`，既有 `.dat` 逐位不变。`ModelDoc` 的 `beam_bridge` 新增 `creep_t_end` 数值控件与 `age_creep_json` 文本控件，`_bridge_param_checks()` 提供坏 JSON、缺读数龄期、旧参数混用、生命周期缺 time 等中文错误；工程 JSON 往返保留并重建逐位一致 `.dat`。验证：新增 `cases/verify_stage_creep_2d.py` 本机 **11/11** / 无内核 CI **9/9**（默认零污染、PHI0/JTG 自动三阶段、非逐跨两阶段、非法输入拒绝、ModelDoc 控件/校验/工程往返、真实 2D PHI0/JTG 位移变化及 PHI0 命名组合 G/增量对拍）；`verify_capability_matrix.py` **431/431**（`beam_bridge` §3 覆盖更新为 22/23/0，新增 2D 龄期前处理能力行）、`verify_model_doc.py` 56/56、`cases/verify_workbench_ui.py` 83/83、`cases/verify_optin_reachability.py` 155/155、`verify_stage_tension_2d.py` 80/80、`verify_prestress_loss_2d.py` 358/358、`verify_report_2d.py` 151/151、`cases/verify_stage_prestress_lifecycle.py` 111/111 保持通过。边界：2D 不做阶段级 `StageShrinkageDef` 自动生成或真实钢束协同，JTG 收缩按模型龄期曲线由内核计算；不含 K0 耦合、非线性 3D 组合、规范承载力/裂缝验算或 Midas 逐值对拍，报告只消费已算结果。

> **2026-12-21 阶段 2 第八十五批（施工阶段温度梯度纳入命名作用组合永久基准 G）**：复用 FEM-Eigen 既有 2D/3D 阶段温度求解器，`action_combinations_2d.py` 的 `_validate_staged_base_2d()` 接纳阶段 `Stage2D.temp_profiles`（含单阶段阶段序列），`action_combinations_3d.py` 的 `_validate_base_spec()` 接纳多阶段 `Stage3D.temp_profiles`；3D 单阶段阶段温度、2D/3D 顶层温度仍显式拒绝。每条阶段温度梯度校验 T1/T2/A/B/H 有限、A>0、B=0 或不小于 A、单元选择符合法，并至少命中本阶段一个已激活 BEAM；否则中文拒绝。阶段模型仍只解一次，最终累计 G 已含阶段温度梯度效应（2D 内核按累计平衡保留已施加温度，3D 线性阶段按阶段增量累加）；结果写 `base_temperature_effects` 审计（profile_count、stage_count、stage_ids、各条 profiles 的 stage/elements/resolved_element_count/T1/T2/A/B/H）。`_completion_base_2d()` / `_completion_base_3d()` 同时清除顶层与阶段温度，命名温度作用 `TemperatureAction2D/3D` 与其他可变作用在无阶段温度/无时变的成桥弹性结构上独立增量求解，组合侧不重算阶段温度；报告表注/边界、UI、工程 JSON/CLI 与 3D 车辆目标响应同源透传。验证：`cases/verify_staged_action_combinations.py` 本机 **52/52** / 无内核 CI **36/36**（2D 阶段温度真实核与无温度模型最大分量差 `9.64e6`、3D 多阶段最大差 `3.09e6`，G/增量/闭式包络逐分量对拍，3D 释放端归零审计通过）、`cases/verify_action_combinations_3d.py` **37/37**、`cases/verify_action_combinations_2d.py` **32/32**、`cases/verify_action_combination_report.py` **15/15**、`cases/verify_action_combination_report_3d.py` **16/16**、`cases/verify_action_combination_ui.py` **22/22**、`cases/verify_temperature_gradient.py` **54/54**、`verify_capability_matrix.py` **431/431** 保持通过。边界：本批只把阶段求解器一次算出的阶段温度纳入 G，不改变 FEM 阶段温度力学口径；2D 累计平衡与 3D 阶段增量在中间阶段的保持方式不同，若需成桥全结构温度效应请将梯度挂最终全激活阶段或使用 TemperatureAction；不含 Midas 双折线逐值对拍、板壳温度场、承载力/裂缝验算或自动合格判定，报告只消费已算结果。

> **2026-12-21 阶段 2 第八十六批（2D 阶段支座增减进入命名作用组合永久基准 G 与成桥增量基准）**：`action_combinations_2d.py` 的 `_validate_staged_base_2d()` 解除对 `Stage2D.added_boundaries/removed_boundaries` 的一律拒绝，按 2D 内核阶段局部语义校核每阶段增减约束：节点存在、DOF 为 1~3、同阶段无重复、解除项必须存在于基础 `*BOUNDARY`、新增项不得与未解除的基础约束重复、基础同 node/dof 可在同阶段先解除再新增；逐阶段记录并写 `base_stage_boundary_changes` 审计（stage_ids/changes/final_stage/final_removed/final_added/base_boundary_dof_count/final_boundary_dof_count）。阶段模型仍只解一次，最终累计 `final_beam` 作为 G 已含全部阶段支座变换与新增约束 VALUE（含施工阶段强制位移）。`_completion_base_2d()` 按内核语义只用最终阶段的增减约束作用于基础边界（前序阶段新增支座是阶段局部，不累计带入），并把最终约束值归零，使可变作用/追加永久分量在最终约束构型的成桥弹性结构上增量求解；组合侧不重演阶段支座变换。结果透传 `base_stage_boundary_changes`，`action_combination_report.py` 表注/边界与 `ui_action_combinations.py` 同步说明“G 已含阶段支座增减、成桥增量沿用最终约束且约束值归零、组合侧不重演阶段支座变换”。3D `Stage3D` 无阶段支座变换字段，本批不改 3D 内核/组合边界。验证：`cases/verify_staged_action_combinations.py` 本机 **55/55** / 无内核 CI **38/38**（新增 2D 非法支座变换负例、审计与最终约束替身检查、真实 2D 阶段支座增减：最终累计 G 与无变换模型最大分量差 `1.36e7`，成桥增量误用原基础约束与最终约束解最大差 `1.49e3`，G/增量/包络逐分量对拍）、`cases/verify_action_combinations_2d.py` **32/32**、`cases/verify_action_combination_report.py` **16/16**、`cases/verify_action_combination_ui.py` **22/22**、`verify_capability_matrix.py` **431/431** 保持通过。边界：2D 阶段新增支座仅本阶段有效；落架时临时支墩应写入基础 `*BOUNDARY` 再在落架阶段用 `removed_boundaries` 解除；最终阶段新增约束 VALUE 只计入永久 G，成桥增量中约束值归零（运营沉降用 SettlementAction）；不含 3D 阶段支座增减、非线性、钢束—混凝土协同或 Midas 逐值对拍，报告只消费已算结果、不自动判定承载力或裂缝。

> **2026-12-21 阶段 2 第八十七批（3D 阶段支座增减进入命名作用组合与 3D 内核/前处理）**：FEM-Eigen `fem_3d.hpp` 新增 `Model3D::Stage3D::addedConstraints/removedConstraints`、`stageConstraints3D()` 与 `*STAGE_BOUNDARY`/`*STAGE_UNBOUNDARY` 解析/校验；线性 `solveModel3DStages()` 与非线性 `solveModel3DStagesNonlinear()` 按阶段局部语义从基础约束移除本阶段解除项并追加本阶段新增项，`finalStageModel3D()` 使用最终阶段约束且约束值归零，3D 倒拆显式拒绝。BridgeStudio `model_spec_3d.py` 新增 `StageBoundary3D`、`Stage3D.added_boundaries/removed_boundaries`、`.dat` 输出与建模校验；`action_combinations_3d.py` 的 `_validate_base_spec()` 接纳多阶段阶段支座增减（单阶段继续拒绝），逐阶段校验节点/DOF/重复项/基础引用/同阶段替换，写 `base_stage_boundary_changes`；`_completion_base_3d()` 只把最终阶段增减应用到基础边界并归零约束值，可变作用在最终约束构型上增量求解；`action_combination_report.py`/UI/工程 JSON/CLI/3D 车辆响应同源透传。验证：FEM `test_3d` **242/242**、`test_3d_nl` **132/132**；BridgeStudio `cases/verify_staged_action_combinations.py` 本机 **58/58** / 无内核 CI **40/40**（3D 真实阶段支座增减 G 与无变换模型最大差 `3.55e6`，G/增量/包络对拍）、`cases/verify_action_combinations_3d.py` **37/37**、`cases/verify_3d_key_parity.py` **45/45**、`verify_grillage_3d.py` **13/13**、`verify_model_doc.py` **56/56**、`cases/verify_3d_contract_gaps.py` **50/50**、组合报告 **16/16** 等保持通过；能力矩阵 **431/431**。边界：阶段新增支座仅本阶段有效，落架须把临时支墩写入基础约束再在落架阶段解除；最终阶段新增约束 VALUE 只计入永久 G，成桥增量归零；3D 单阶段阶段支座增减/温度与顶层温度拒绝；不含非线性组合、索承/板壳、承载力/裂缝自动判定或 Midas 逐值对拍。

> **2026-12-21 阶段 2 第八十八批（3D 施工阶段卸荷进入正装/倒拆/屈曲与命名作用组合审计）**：FEM-Eigen `fem_3d.hpp` 新增 `Model3D::Stage3D::unloadNodeDofs` 与 `*STAGE_UNLOAD` 解析/校验（`<阶段号> NODE=<节点> DOF=<单值或 a-b>`；`ELEM=` 显式拒绝）。线性 `solveModel3DStages()` 按被卸除累计值的相反数叠加卸载增量，非线性 `solveModel3DStagesNonlinear()` 在累计 `loadSum` 中同步移除；`buildStageCumulative3D()` 的阶段荷载快照与 `finalStageBucklingModel3D()` 屈曲参考荷载同步扣除卸荷，3D 线性/非线性倒拆可直接消费。BridgeStudio `model_spec_3d.py` 新增 `StageUnload3D` 与 `Stage3D.unloads`、Pydantic/`validate_model_3d()` 双通道校验与 `.dat` 输出（默认空表不写、既有 `.dat` 逐位不变）；`action_combinations_3d.py` 对 3D 多阶段接纳阶段卸荷（3D 单阶段继续拒绝），逐阶段校验节点/DOF/重复项并写 `base_stage_unloads` 审计（stage_ids、changes、cleared 实际清掉的累计值、total_unloaded_dofs、total_cleared_loads、final_nodal_load_dof_count）。组合仍只解一次原阶段模型，最终累计 G 已含卸荷效应，可变作用与追加永久分量在成桥弹性结构上增量求解，组合侧不重演阶段卸荷。报告表注/边界、UI、工程 JSON/CLI 与 3D 车辆目标响应同源透传。验证：FEM `test_3d` **249/249**、`test_3d_nl` **134/134**；BridgeStudio `cases/verify_staged_action_combinations.py` 本机 **61/61** / 无内核 CI **42/42**（真实 3D 卸荷使成桥内力差 `5e4`、卸载后末态内力残差 `<1e-6`，G/增量/包络逐分量对拍），`cases/verify_action_combinations_3d.py` **37/37**、`cases/verify_3d_key_parity.py` **45/45**、组合报告 **16/16**（2D/3D）、组合 UI **22/22**、`verify_capability_matrix.py` **431/431**、`cases/verify_midas_feature_gap.py` **60/60** 保持通过。边界：`*STAGE_UNLOAD` 仅卸除累计阶段节点荷载，不卸除阶段预应力等效荷载或支座约束；3D 阶段求解不支持 `*ELEMENT_LOAD`，`ELEM=` 显式拒绝；3D 单阶段阶段卸荷拒绝；不含非线性命名组合、索承/板壳、承载力/裂缝自动判定或 Midas 逐值对拍。

> **2026-12-21 阶段 2 第八十九批（2D/3D 阶段卸荷前处理、ModelDoc 与工作台入口）**：`bridge_spec.py` 新增 `parse_stage_unloads_2d()`，`build_beam_bridge()` 新增 `stage_unloads` 参数；JSON 数组条目支持 `{"stage":2,"elems":[3,4]}`（按单元卸除累计均布荷载）或 `{"stage":2,"node":5,"dofs":"2"}`（按节点自由度卸除累计节点荷载，dofs 1~3 严格解析并规范化）。`model_spec_3d.py` 新增 `parse_stage_unloads_3d()`，`grillage_3d.build_box_grillage_3d()` 新增 `stage_unloads`（仅 NODE/DOF，dofs 单值/`a-b`/`[a,b]` 按 1~7 解析、普通 BEAM 建造器限 1~6，`elems` 明确拒绝）；两者要求已有至少两个施工阶段（逐跨施工/生命周期追加阶段，2D 也支持龄期自动加载/读数两阶段），引用不存在阶段/节点/单元或重复卸荷给中文 `ValueError`。`ModelDoc` 在 `beam_bridge` / `grillage3d` 控件面板新增 `stage_unloads_json`（默认空 extra 控件），`_bridge_param_checks()` / `_grillage3d_unload_checks()` 做中文先验校验，`_build_beam_bridge()` / `_build_grillage3d()` 同源传建造器；工程 JSON 往返保留并重建逐位一致 `.dat`，默认不写 `*STAGE_UNLOAD`、既有 `.dat` 与 12 格默认哈希不变。验证：新增 `cases/verify_stage_unload.py` 本机 **20/20** / 无内核 CI **18/18**（解析正负例、2D/3D 建造器、生命周期追加阶段、ModelDoc 控件/校验/工程 JSON 往返、真实 2D 直接删载对拍 `diff=2.81e4`、真实 3D 显式反向卸载荷载对拍 `diff=1.65e4`）；`verify_capability_matrix.py` **431/431（`beam_bridge` §3 覆盖更新为 22/24/0、`grillage3d` 26/30/0）、`verify_model_doc.py` 56/56、`cases/verify_workbench_ui.py` 83/83、`cases/verify_optin_reachability.py` 155/155、`verify_grillage_3d.py` 13/13、`cases/verify_staged_action_combinations.py` 61/61、`cases/verify_stage_creep_3d.py` 14/14、`cases/verify_stage_creep_2d.py` 11/11 保持通过。边界：2D `elems` 卸荷的是累计阶段均布荷载，2D/3D 节点卸荷只作用于阶段节点荷载，不改预应力/支座；3D 阶段不支持 `*ELEMENT_LOAD`，`elems` 拒绝；不含非线性命名组合、索承/板壳、承载力/裂缝自动判定或 Midas 逐值对拍。

> **2026-12-21 阶段 2 第九十批（2D 阶段卸荷纳入命名作用组合校验、base_stage_unloads 审计与报告）**：`action_combinations_2d.py` 的 `_validate_staged_base_2d()` 接纳 `Stage2D.unloads`（对应 `*STAGE_UNLOAD`），按阶段顺序模拟 2D 内核“先按 node/dof 移除累计节点荷载、按 elems 移除累计单元均布荷载，再加入本阶段 loads/elem_loads”的累计口径，逐条校验节点、DOF（1~3）、单元、同阶段重复以及 `elems` 与 `node/dofs` 互斥；2D 单阶段基准继续拒绝阶段卸荷。逐阶段写 `base_stage_unloads` 审计（enabled、stage_count、stage_ids、changes[stage/unloads/cleared]、total_unloaded_dofs、total_unloaded_elems、total_cleared_nodal_loads、total_cleared_elem_loads、final_nodal_load_dof_count、final_elem_load_count），其中 cleared 记录实际清掉的累计节点荷载值与单元荷载条数。阶段模型只解一次，最终累计 G 已含卸荷效应；`_completion_base_2d()` 成桥增量模型无阶段、无阶段荷载，组合侧不重演阶段卸荷。`solve_action_combinations_2d()` 透传 `base_stage_unloads`；`action_combination_report.py` 作用表注/边界与 `ui_action_combinations.py` 说明同步支持 2D 单元/节点卸荷格式并写明“G 已含阶段卸荷、组合侧不重演阶段卸荷”。验证：`cases/verify_staged_action_combinations.py` 本机 **63/63** / 无内核 CI **43/43**（新增 2D 卸荷审计/非法输入负例与真实 2D 卸荷：与直接删载模型 G 逐分量对拍 `diff=2.81e4`，最终单元荷载条数 2、节点累计归零；3D 卸荷回归保持）；`cases/verify_action_combination_report.py` **17/17**（新增 2D 单元/节点卸荷表注与报告边界检查）、`cases/verify_action_combinations_2d.py` **32/32**、`cases/verify_action_combinations_3d.py` **37/37**、`cases/verify_action_combination_report_3d.py` **16/16**、`cases/verify_action_combination_ui.py` **22/22**、`verify_capability_matrix.py` **431/431**、`cases/verify_midas_feature_gap.py` **60/60** 保持通过。边界：2D 卸荷只作用于累计阶段节点/均布荷载，不改阶段预应力/支座约束；2D/3D 单阶段阶段卸荷拒绝；3D 阶段仍仅支持 NODE/DOF 且不支持 `*ELEMENT_LOAD`；不含非线性命名组合、索承/板壳、承载力/裂缝自动判定或 Midas 逐值对拍。

> **2026-12-21 阶段 2 第九十一批（FEM-Eigen 3D 线性阶段单元分布荷载与按单元卸荷内核）**：FEM-Eigen `fem_3d.hpp` 新增 `Stage3D.elemLoads` / `unloadElems`，`readModel3D()` 解析 `*STAGE_ELEMENT_LOAD <阶段号> ELEM=<列表/区间> DIR=<GX/GY/GZ/LX/LY/LZ> Q1= Q2=` 并扩展 `*STAGE_UNLOAD ELEM=`（与 NODE/DOF 互斥）；每阶段先按单元移除累计阶段分布荷载再加入本阶段荷载，线性正装经静态装配一致节点荷载（含 BEAM 端部释放凝聚）增量求解，`buildStageCumulative3D()` 保存 `elemLoadsAfter` 快照使线性倒拆可复现，`finalStageBucklingModel3D()` 屈曲参考荷载同步累计/扣除；仅 BEAM/TRUSS/CABLE，BEAM7/离散拒绝，非线性正装与倒拆显式拒绝。FEM `test_3d` **257/257**、`test_3d_nl` **136/136**；BridgeStudio `cases/verify_3d_key_parity.py` 已登记新内核键位 **45/45**。边界：BridgeStudio `Stage3D`/建造器/工作台与命名作用组合入口留待下一批接入，本批不改变默认 `.dat`；顶层 `*ELEMENT_LOAD`/`*GRAVITY`/`*SELF_WEIGHT` 在含阶段模型仍拒绝。

> **2026-12-21 阶段 2 第九十二批（3D 线性阶段单元分布荷载与 ELEM 卸荷接入 BridgeStudio 前处理/工作台/命名组合）**：`model_spec_3d.py` 新增 `StageElemLoad3D`、`Stage3D.elem_loads`，并扩展 `StageUnload3D` 支持 `elems`（与 node/dofs 互斥）；Pydantic 与 `validate_model_3d()` 双通道校验单元存在、类型 BEAM/TRUSS/CABLE、方向 GX/GY/GZ/LX/LY/LZ、Q1/Q2 有限、本阶段已激活、同阶段无重复卸荷单元，`to_dat()` 输出 `*STAGE_ELEMENT_LOAD` 与 `*STAGE_UNLOAD ELEM=`（默认空表不写、既有 `.dat` 逐位不变）。`model_spec_3d.parse_stage_elem_loads_3d()` 与扩展后的 `parse_stage_unloads_3d()` 提供严格 JSON 解析；`grillage_3d.build_box_grillage_3d()` 新增 `stage_elem_loads`、`stage_unloads` 支持 elems（逐阶段激活检查）；`ModelDoc` 的 `grillage3d` 新增 `stage_elem_loads_json` 控件并更新 `stage_unloads_json` 说明，`_grillage3d_elem_load_checks()` 与 `_grillage3d_unload_checks()` 给中文先验校验，工程 JSON 往返保留并重建逐位一致 `.dat`、默认零污染。`action_combinations_3d.py` 对 3D 多阶段基准接纳 `Stage3D.elem_loads` 与 `StageUnload3D.elems`，校验阶段激活/类型/方向/重复并写 `base_stage_elem_loads` 审计（stage_ids、changes[loads]、load_entry_count、element_load_count、final_element_load_count），`base_stage_unloads` 增加 total_unloaded_elems、total_cleared_elem_loads、final_elem_load_count；3D 单阶段继续拒绝阶段单元分布荷载与卸荷。最终累计 G 已含 3D 阶段分布荷载与 ELEM 卸荷，成桥增量模型无阶段荷载，组合侧不重演阶段荷载；结果 JSON/CLI/3D 车辆响应透传审计，`action_combination_report.py` 作用表注/边界与 `ui_action_combinations.py` 说明同步。验证：新增 `cases/verify_stage_elem_load.py` 本机 **10/10** / 无内核 CI **9/9**（解析/建造器/ModelDoc/工程往返/真实 3D 内核 `diff=1e4`）；`cases/verify_stage_unload.py` **20/20** / 无内核 **18/18**（3D ELEM 卸荷入口）；`cases/verify_staged_action_combinations.py` 本机 **65/65** / 无内核 **44/44**（新增 3D 阶段分布荷载 离线审计与真实 G/审计/报告对拍）；`cases/verify_action_combination_report.py` **18/18**、3D 组合 37/37、组合 UI 22/22、能力矩阵 **431/431**、Midas 差距表 **60/60**、键位对拍 **45/45** 保持通过。边界：3D 阶段单元分布荷载仅线性阶段内核支持（非线性正装/倒拆显式拒绝），仅梁格普通 BEAM 单元且须本阶段已激活；不卸除预应力/支座约束；不含非线性命名组合、索承/板壳、承载力/裂缝自动判定或 Midas 逐值对拍。

> **2026-12-21 阶段 2 第九十三批（2D/3D 施工阶段节点荷载与 2D 阶段单元分布荷载审计闭环）**：`action_combinations_2d.py` 的 `_validate_staged_base_2d()` 对阶段节点荷载 `Stage2D.loads` 校验节点/DOF 1~3/VALUE 有限，对阶段单元分布荷载 `Stage2D.elem_loads` 校验 elems/方向 GX/GY/LX/LY/Q1/Q2 有限，并按 2D 内核“先卸后加、累计求解”口径逐阶段累计；新增 `base_stage_loads` 审计（stage_ids、changes[stage/loads]、load_entry_count、final_nodal_load_dof_count）与 `base_stage_elem_loads` 审计（stage_ids、changes、load_entry_count、element_load_count、final_element_load_count），`solve_action_combinations_2d()` 结果 JSON/CLI 透传。`action_combinations_3d.py` 对 3D 多阶段 `Stage3D.loads` 同样校验节点/DOF（BEAM7 节点上限 7，其余 6）/VALUE 有限并新增 `base_stage_loads` 审计，与既有 `base_stage_elem_loads`/`base_stage_unloads` 对齐；2D/3D 单阶段既有拒绝边界不变。`action_combination_report.py` 表注/边界与 `ui_action_combinations.py` 同步写明阶段节点/单元分布荷载已计入 G、组合侧不重演阶段荷载，支持 `N3/DOF2=-1000`、`单元 1,2` 等格式。验证：`cases/verify_staged_action_combinations.py` 本机 **66/66** / 无内核 CI **45/45**（新增 2D 节点/单元分布荷载审计与 3D 节点荷载审计断言；2D/3D 卸荷及 3D 分布荷载回归保持）、`cases/verify_action_combination_report.py` **19/19**（新增阶段节点荷载表注/边界检查）、2D 组合 32/32、3D 组合 37/37、组合 UI 22/22、能力矩阵 431/431、Midas 差距表 60/60 保持通过。边界：审计只读已解阶段模型与组合结果，不重新求解；2D 卸荷/分布荷载只作用累计阶段荷载，不改预应力/支座；不含非线性命名组合、索承/板壳、承载力/裂缝自动判定或 Midas 逐值对拍。

> **2026-12-21 阶段 2 第九十四批（3D 线性施工阶段重力/自重原生化、倒拆/屈曲同步与杆端内力修复）**：FEM-Eigen `fem_3d.hpp` 新增 `*STAGE_GRAVITY <阶段号> GX= GY= GZ=` 与 `*STAGE_SELF_WEIGHT <阶段号> ELEM=<ALL|列表> RULE=<RHO|MASS> VALUE=`，重力自声明阶段起延续，自动密度自重 `(DENS·A+ADDMASS)·|g|` 按单元首次处于有重力阶段只计一次、显式自重按阶段增量叠加；`GravityLoad3D`/`gravityLoads` 进入线性正装、`buildStageCumulative3D()`/`stageModelAt3D()` 倒拆快照与 `finalStageBucklingModel3D()` 屈曲参考荷载；修复 `StageResult3D` 未携带阶段 `elemLoads`/`gravityLoads` 导致成桥/阶段杆端内力漏扣固端力（分布荷载与自重均同源回扣）。非线性正装/倒拆显式拒绝，顶层 `*GRAVITY`/`*SELF_WEIGHT` 含阶段仍拒绝。BridgeStudio 新增 `StageGravity3D`/`StageSelfWeight3D`、`parse_stage_gravities_3d()`/`parse_stage_self_weights_3d()`、`build_box_grillage_3d(stage_gravity=..., stage_self_weights=...)`、`ModelDoc` 的 `stage_gravity_json`/`stage_self_weights_json`，Pydantic 与 `validate_model_3d()` 双通道校验；命名组合多阶段写 `base_stage_gravity`/`base_stage_self_weights` 审计并透传结果/车辆响应，报告表注/边界与 UI 同步，成桥增量模型清空阶段重力/自重。验证：FEM `test_3d` **270/270**、`test_3d_nl` **138/138**；BridgeStudio 新增 `cases/verify_stage_gravity.py` 本机 **16/16** / 无内核 CI **14/14**，`cases/verify_staged_action_combinations.py` 本机 **68/68** / 无内核 **46/46**，`cases/verify_action_combination_report.py` **20/20**，`cases/verify_3d_key_parity.py` **45/45**（新增 6 键位），能力矩阵 **431/431**、Midas 差距表 **60/60** 通过。边界：阶段重力/自重仅 3D 线性阶段支持；自动密度自重每单元只计一次，显式自重须有非零重力；不含非线性命名组合、索承/板壳、承载力/裂缝自动判定或 Midas 逐值对拍。

> **2026-12-22 阶段 2 第九十五批（3D 线性施工阶段均匀/线性温度原生化与审计）**：FEM-Eigen `fem_3d.hpp` 新增 `*STAGE_TEMPERATURE <阶段号> DT=` 与 `*STAGE_ELEMENT_TEMPERATURE <阶段号> ELEM=<列表> KIND=UNIFORM/GRADIENT DT=`，与 `*STAGE_TEMP_PROFILE` 同为本阶段增量、不跨阶段继承；线性正装经既有温度等效节点荷载（含 BEAM 端部释放凝聚）求解，`StageResult3D` 保存 `uniformTemp`/`elemTemps` 使成桥/阶段杆端内力回扣热固端力，`compute3DStageEnvelope()` 对非 BEAM 轴向单元扣 `α·ΔT` 热应变；线性倒拆与非线性正装/倒拆显式拒绝阶段温度，顶层 `*TEMPERATURE`/`*ELEMENT_TEMPERATURE` 含阶段模型仍拒绝。BridgeStudio 新增 `StageElemTemp3D`、`Stage3D.uniform_temperature/element_temperatures`、`parse_stage_temperatures_3d()`/`parse_stage_element_temperatures_3d()`、`build_box_grillage_3d(stage_temperature=..., stage_element_temperatures=...)` 与 `ModelDoc` 的 `stage_temperature_json`/`stage_element_temperatures_json` 控件，双通道校验类型/激活/GRADIENT 仅 BEAM/H 依赖，建造器启用阶段温度且 ALPHA/H 为 0 时自动补 1e-5/h；命名组合多阶段写 `base_stage_temperatures` 审计并透传结果/车辆响应，报告表注/边界与 UI 同步，成桥增量模型清空阶段温度。验证：FEM `test_3d` **280/280**、`test_3d_nl` **140/140**；BridgeStudio 新增 `cases/verify_stage_temperature.py` 本机 **17/17** / 无内核 CI **14/14**，`cases/verify_staged_action_combinations.py` 本机 **70/70** / 无内核 **47/47**，`cases/verify_action_combination_report.py` **21/21**，`cases/verify_3d_key_parity.py` **45/45**（新增 4 键位、32 段），能力矩阵 **431/431**（`grillage3d` 26/35/0）、Midas 差距表 **60/60** 通过。边界：仅 3D 线性阶段支持阶段均匀/线性温度；屈曲参考荷载不含阶段温度（与既有 `*STAGE_TEMP_PROFILE` 一致）；2D 阶段均匀/线性温度另立；不含非线性命名组合、索承/板壳、承载力/裂缝自动判定或 Midas 逐值对拍。

> **2026-12-22 阶段 2 第九十六批（3D 非阶段静力模型顶层荷载经主链输出闭环）**：FEM-Eigen `solveModel3DStages()` 对无 `*STAGE` 模型新增静态回退：调用 `solveModel3D()` 并把结果包装为 `StageResult3D`（`stage=1`、`staticFallback=true`、全单元 `activeElems`），`compute3DStageEnvelope()`/`compute3DBeamEnvelope()`/`compute3DFinalStageBeamForces()` 保留顶层 `g`/`selfWeights`/`elemLoads`/温度上下文并按激活单元过滤，`compute3DStageLiveEnvelope()` 输出 `STAGE1`，`compute3DLiveBeamEnvelope()`/`compute3DLiveBeamStateInfluences()` 不再因无阶段早退；`example_3d_grillage` 与 BridgeStudio `solver_3d.solve()` 对顶层 `*CLOAD`/`*ELEMENT_LOAD`/`*GRAVITY`/`*SELF_WEIGHT`/温度与车道活载产出成桥位移、六分量杆端力、阶段/梁包络，不再静默全零，并与等价阶段模型逐值对拍（`beam_diff=0`/`disp_diff=0`）。BridgeStudio `model_spec_3d.py` 新增 `LOAD3D_STAGE_REJECT`，在 `validate_model_3d()`/`to_dat()` 对含 `*STAGE` 混用顶层 `*ELEMENT_LOAD`/`*GRAVITY`/`*SELF_WEIGHT` 提前显式拒绝（与内核同口径，顶层 `*CLOAD` 双写通道保留）；`mct_load_transfer.py` 保留为阶段/Midas 导入折算通道。新增 `cases/verify_nonstage_static_3d.py` 本机 **7/7** / 无内核 **2/2**；FEM `test_3d` **285/285**、`test_3d_nl` **140/140**；`verify_truss_dual_load.py` 10/10、`verify_stage_gravity.py` 16/16、`verify_stage_temperature.py` 17/17、`verify_staged_action_combinations.py` 70/70、组合报告 21/21、键位 45/45、能力矩阵 **433/433**、模型文档 56/56、工作台 83/83、可达性 155/155、温度梯度 54/54、多车道 17/17 保持通过。边界：仅无 `*STAGE` 线性静力模型回退；含阶段顶层分布/重力/自重/温度仍拒绝；不改变 3D 非线性、索承/板壳、承载力/裂缝自动判定或 Midas 逐值对拍。

> **2026-12-22 阶段 2 第九十七批（Midas *RIGIDLINK 主从刚体约束与 MCT 导入闭环）**：Midas Rigid Link 在同时约束平动与转动时满足小位移刚体关系 u_s=u_m+θ×r、θ_s=θ_m；FEM-Eigen 3D 内核已有 `*CE` 罚函数约束通道，本批不改 FEM 源码，只在 BridgeStudio 补齐口径与导入。`midas_link_transfer.py` 新增 `rigid_link_equations()`，按六位 DOF 编码（DX/DY/DZ/RX/RY/RZ）将选中自由度转为 `*CE`：选中平动方程加入主节点转角×米制力臂项，选中转动方程做等值约束；仅约束单一平动/转动可退化等自由度，同时选平动+转动但缺坐标时显式拒绝；`rigid_link_to_fem()` 支持可选 `node_coords`。`mct_io.py` 新增 `_parse_rigidlinks()` 解析 `*RIGIDLINK` 的 `M-NODE, DOF, S-NODE LIST, GROUP`（支持 `1to5`/`7to33`），按 `*UNIT` 换算后的节点坐标生成并写入 `ModelSpec3D.ces`；`*RIGIDLINK` 从 losses 移入已消费段，非法行/未知节点/主从相同/从节点重复进入 errors。同步修复 `validate_model_3d()`：`edof>3` 的离散占位节点按 6 DOF 校验 CE，与内核 `buildDofMap3D()` 同口径。验证：新增 `cases/verify_mct_rigidlink.py` 本机 **13/13** / 无内核 **11/11**（平面 110001 与全 3D 111111 符号、N/M 与 KN/MM 单位、非法输入、零污染、真实内核悬臂末端刚臂闭式解及主从刚体位移）；`verify_mct_io.py` **91/91**、`verify_midas_links_3d.py` **35/35**、`verify_midas_feature_gap.py` **60/60**、能力矩阵 **435/435**、模型文档 56/56、工作台 83/83 保持通过；本地存档 `g11zero.mct` 解析为 96 条 `*CE`/52 单元/198 DOF 并可求解。边界：小位移线性罚函数刚接；只导入不回写 `*RIGIDLINK`；不含大转动/随动刚臂、一般连接或 Midas 本体逐值对拍。

> **2026-12-22 阶段 2 第九十八批（Midas MCT *FRAME-RLS 梁端释放导入闭环）**：Midas `*FRAME-RLS` 每组两行（ELEM_LIST/FLAG-i 与 FLAG-j/GROUP），六位旗标依次对应局部 Fx/Fy/Fz/Mx/My/Mz（即 FEM N/VY/VZ/T/MY/MZ），1=全释放。`mct_io.py` 新增 `_parse_frame_releases()`，支持 1to5 元素列表与重复声明按自由度并集合并，生成 `Release3D` 并写 `*RELEASE`；`*FRAME-RLS` 从未知段/losses 移入已消费段；部分刚接非零数值、非法旗标、未知/非 BEAM 单元与奇数行进入 errors。FEM-Eigen 既有 3D `*RELEASE` 静力凝聚直接复用，本批不改 FEM 源码。验证：新增 `cases/verify_mct_frame_release.py` 本机 **10/10** / 无内核 **7/7**（旗标/元素列表/重复合并/部分刚接拒绝/零污染，真实内核跨中双 MY 铰位移 `-0.0104167 m` 命中闭式解、释放端 My=0）；本地存档 `frame_b.mct` 的 3J/4I MY 铰转为 2 条 `*RELEASE`，FEM 求解 max|displacement|=0.00570125 m 且释放端 My=0（仅自洽，非 Midas 本体对拍）。`verify_mct_io.py` **91/91**、`verify_midas_links_3d.py` **35/35**、`verify_midas_feature_gap.py` **60/60**、`verify_midas_report.py` **346/346**、能力矩阵 **435/435**、模型文档 56/56、工作台 83/83 保持通过。边界：MCT 仅导入全释放旗标，非零部分刚接/半刚接显式拒绝；不回写 `*FRAME-RLS`；BEAM7/非线性/稳定路径释放与 Midas 本体逐值复跑另立。

> **2026-12-22 阶段 2 第九十九批（Midas MCT *ELASTICLINK GEN/RIGID 弹簧与等值刚接导入）**：`mct_io.py` 新增 `_parse_elasticlinks()`，同时兼容真实 Midas 21 字段导出（首列 iLINK、6 个 R_SD 旗标、SDx..SRz、bSHEAR/DR/GROUP）与省略 iLINK 的旧格式；GEN 非零刚度生成 SPRING、R_SD*=YES 生成等值 CE，Link=RIGID 生成 6 条等值 CE，平动刚度按 force/length、转动刚度按 force×length 分别换算。TENS/COMP 只拉压非线性、非零 ANGLE、bSHEAR=YES、未声明 bSHEAR 的非零 DRy/DRz、负刚度或未知节点均显式进入 errors，`*ELASTICLINK` 从 losses 移入已消费段。`midas_link_transfer.elastic_link_to_fem()` 新增 `rot_unit_scale` 并支持 `kind=RIGID`；MCT 导入自动分配 SPRING 类型/单元号并与 `*RIGIDLINK` CE 合并应用。验证：新增 `cases/verify_mct_elasticlink.py` 本机 **9/9** / 无内核 **6/6**；N,M 与 KN,MM 平动/转动刚度均换算为 2e9 N/m、3e9 N·m/rad；真实 FEM 3D TRUSS+GEN 轴簧并联 u=2.5e-7 m 命中 P/(EA/L+k)，RIGID ELNK 悬臂 -0.0166667 m 命中 -PL³/(3EI) 且主从 6 DOF 位移一致；本机 `suspension_demo.mct` 的 4 条 ELASTICLINK 解析为 10 个 SPRING、14 个自由 DOF 且不再列 losses（该归档另缺材料/截面，整模型仍按 errors 拒绝）。`verify_mct_io.py` **91/91**、`verify_midas_links_3d.py` **35/35**、`verify_midas_feature_gap.py` **60/60**、`verify_midas_report.py` **346/346**、能力矩阵 **435/435**、模型文档 56/56、工作台 83/83 保持通过。边界：仅 GEN/RIGID 全局自由度线性弹簧/等值刚接；不覆盖 TENS/COMP、非零 ANGLE、bSHEAR 剪切位置耦合、MCT 回写或 Midas 本体逐值复跑。

> **2026-12-22 阶段 2 第一百批（Midas MCT *SPRING 点弹簧支座导入闭环）**：`mct_io.py` 新增 `_parse_springs()`，支持 Midas 常见 `NODE, LINEAR, SDx..SRz, GROUP, FROMTYPE, EFFAREA, Kx..Kz` 与旧无类型格式，非零刚度转为 `Boundary3D(k=...)` 并写出 `*BOUNDARY K=`；平动按 force/length、转动按 force×length 换算，`NODE_LIST` 支持 `1to2`，`*SPRING` 从 losses 移入已消费段。非 LINEAR、负值/非有限、未知节点、非零附加参数、新版 F_SD 旗标/阻尼格式与同节点同 DOF 冲突刚度均进入 errors。FEM-Eigen 复用既有弹性支承装配，本批无源码改动。验证：新增 `cases/verify_mct_spring.py` 本机 **9/9** / 无内核 **8/8**（SDx=2e9 N/m、SRx=3e9 N·m/rad 双单位、旧格式、1to2、负例与零污染；真实内核 TRUSS+接地弹簧 2e9 并联 u=2.5e-7 m 命中闭式解）；CB05 归档的 *SPRING 解析为 k=2e6 弹性支承且不再列 losses（2D 截面在 3D 导入仍按既有 IY/J 校验拒绝）。`verify_mct_io.py` **91/91**、`verify_midas_links_3d.py` **35/35**、`verify_midas_feature_gap.py` **61/61**、`verify_midas_report.py` **346/346**、能力矩阵 **437/437**、模型文档 56/56、工作台 83/83 保持通过。边界：仅 LINEAR 点弹簧接地刚度；不含 TENS/COMP/MULTI、阻尼/F_SD 新扩展、面分布弹簧、MCT 回写或 Midas 本体逐值复跑。

> **2026-12-22 阶段 2 第一百零一批（Midas MCT *OFFSET 梁端刚域/节点偏心导入）**：`mct_io.py` 新增 `_parse_offsets()`，按 Midas Beam End Offsets 的 GLOBAL 六分量与 ELEMENT/LOCAL 标量偏移语义，保留原节点为主节点（荷载/支座不变），为非零偏移端创建新从节点并生成 6 条刚体 `*CE`，BEAM 单元端点改接偏移节点；ELEMENT 型按局部 +x/-x 内移并满足 `L=L0-RGDi-RGDj`，KN/MM 等单位换算为米。`*OFFSET` 从未知段移入已消费段；TRUSS/CABLE、负偏移、零长度、未知单元、坏类型与冲突重复显式进入 errors；偏移处理先于 `_wire_types`/释放/连接解析，与 `*RIGIDLINK`、`*ELASTICLINK`、`*SPRING`、`*FRAME-RLS` 共存。验证：新增 `cases/verify_mct_offset.py` 本机 **9/9** / 无内核 **7/7**（ELEMENT/GLOBAL、双端偏移、KN/MM、共存、负例、零污染；真实内核 8 m 悬臂两种输入挠度 `-0.0085334 m` 命中 `-P(L−2)³/(3EI)`，固定端 My=8000 N·m、自由端 My≈0）。既有 `verify_mct_io.py` **91/91**、`verify_mct_spring.py` **9/9**、`verify_mct_elasticlink.py` **9/9**、`verify_mct_frame_release.py` **10/10**、`verify_mct_rigidlink.py` **13/13**、`verify_midas_feature_gap.py` **62/62**、`verify_midas_report.py` **346/346**、能力矩阵 **439/439**、模型文档 56/56、工作台 83/83 保持通过。边界：小位移线性刚体 CE 等价；不回写 MCT `*OFFSET`，不含截面形心偏置、变截面特殊处理、大转动/随动刚臂或 Midas 本体逐值复跑。

> **2026-12-22 阶段 2 第一百零二批（Midas MCT *NODALMASS 节点质量导入闭环）**：`mct_io.py` 新增 `_parse_nodal_masses()`，解析 `NODE_LIST, mX, mY, mZ, rmX, rmY, rmZ` 并转为 FEM 逐自由度 `MASS` 离散单元；平动质量按 force/length 换算 kg、转动质量按 force×length 换算 kg·m²，零质量保持自由，自动分配 MASS 类型/单元号并随全激活阶段进入模态主链。`*NODALMASS` 从未知段移入已消费段；负值/非有限、未知节点、缺字段与冲突重复显式 errors。验证：新增 `cases/verify_mct_nodalmass.py` 本机 **8/8** / 无内核 **6/6**（N,M mX=1000 与 KN,MM mX=0.001 均 1000 kg，rmX=2000 均 2000 kg·m²，1to2、负例、零污染；真实 FEM 3D TRUSS+1000 kg 点质量模态 f=225.079079 Hz 命中 sqrt(EA/L/m)/(2π)）。既有 `verify_mct_io.py` **91/91**、`verify_midas_feature_gap.py` **63/63**、`verify_midas_report.py` **346/346**、能力矩阵 **441/441**、模型文档 56/56、工作台 83/83 保持通过。边界：仅对角节点质量（无 6×6 耦合质量矩阵）、不含 `*LOADTOMASS`、不回写 MCT、不宣称 Midas 本体动力逐值对拍。

> **2026-12-22 阶段 2 第一百零三批（MCT *SPRING/*FRAME-RLS 导出往返与 canonical 弹性支承分离）**：修复 `export_formats.to_canonical()` 把 `Boundary3D(k>0)` 混入硬约束导致 MCT/ANSYS/Abaqus 误写固定支承的缺陷；canonical 现将硬约束、弹性支承、梁端释放分别存入 `boundary_conditions`/`spring_boundaries`/`releases`，非零基准位移弹簧显式 warning 且不导出。`write_mct_from_canonical()` 按节点汇总写 `*SPRING LINEAR`、按单元汇总写两行 `*FRAME-RLS` 并可回读；ANSYS/Abaqus 文件注释与 `export_all()` warnings 明示未导出弹簧/释放。验证：新增 `cases/verify_mct_export_support_release.py` 本机 **8/8** / 无内核 **6/6**：canonical 分离、`write_mct`/`write_midas_file` 往返、非零基准位移告警、零污染、ANSYS/Abaqus 不出现 `D,2,3` 硬约束；真实 FEM 3D 10 m 悬臂弹簧 60000 N/m + MY 释放挠度 `-0.00833333 m` 命中 `P/(3EI/L³+k)`，原模型与 MCT 往返位移/六分量一致。`verify_export_formats.py` **34/34**、`verify_mct_io.py` **91/91**、`verify_midas_feature_gap.py` **64/64**、`verify_midas_report.py` **346/346**、能力矩阵 **443/443**、模型文档 56/56、工作台 83/83 保持通过。边界：仅导出零基准 LINEAR 点弹簧与全释放 `*FRAME-RLS`；其他 MCT 连接/质量/偏移只导入不回写，不宣称 Midas 本体逐值复跑。

> **2026-12-22 阶段 2 第一百零四批（Midas MCT `*STAGE` 施工阶段/结构组/荷载组/边界组导入）**：`mct_io.py` 新增 `_parse_stage_blocks()`、`_parse_mct_group_defs()`、`_parse_stage_boundary_tags()`、`_parse_stage_load_defs()` 与 `_build_mct_stages()`，把 `*GROUP`/`*LOAD-GROUP`/`*STAGE` 的 `AELEM/DELEM`、`ABNDR/DBNDR`、`ALOAD/DLOAD` 展开为 `Stage3D`：结构组激活/钝化、边界组持续启停（基础约束全集 + 逐阶段 `removed_boundaries`）、增量节点力与单元分布荷载。DLOAD 只反号卸除对应荷载组，重叠组互不干扰；仍激活荷载组遇到后激活单元会自动补加；`*SELFWEIGHT` 按 ρ·A·g 转为阶段单元分布荷载以便精确卸荷。同步修正 `*BEAMLOAD` 的 force/length 单位换算（N,MM 下 N/mm 正确换算为 N/m，无阶段导入路径也生效）。`*CPOSECT4CS` 组合截面形成、`*STAGE-CTRL` 非线性/徐变收缩、`*ANAL-CTRL`、ABNDR=ORIGINAL、DELEM REDIST≠0、STEP/材料非线性增量步显式进入 losses，LAST/数值加载时刻与未激活荷载组等进入 warnings；`*STAGE` 从 `_LOSSY` 移入已消费段，无阶段 MCT 仍保持原契约。验证：新增 `cases/verify_mct_stage.py` 本机 **31/31** / 无内核 **22/22**，覆盖 N,M/KN,M/N,MM、梯形与重叠 BEAMLOAD、P+Q+ρAg 的 ALOAD→DLOAD 抵消→重加、延迟元素承接、边界组加入/解除与负例；真实 FEM 3D 阶段前缀求解命中 `-0.0190589067 m`、卸荷回零、重加 `-0.0106666667 m`、边界组截断/解除 `-0.0106666667/-0.0213333333 m`、重叠组仅卸 Q1 后 `-0.0032 m` 闭式解。`verify_mct_io.py` **91/91**、`verify_export_formats.py` **34/34**、能力矩阵 **445/445**、Midas 差距 **65/65**、对拍报告 **346/346**、模型文档 56/56、工作台 83/83 保持通过；本机 `t_composite.mct`/`cfst_2span_A.mct` 均还原 4 阶段并可进入真实 3D 求解（仍因 CPOSECT4CS 明确列 losses，不是 Midas 逐值对拍）。边界：仅线性非时变阶段静力子集；不还原组合截面形成、时变/非线性、阶段内多步、内力重分配、ORIGINAL 位置回压、阶段温度/预应力、MCT 阶段回写或 Midas 逐值对拍。

> **2026-12-22 阶段 2 第一百零五批（MCT 离散单元 `*NODALMASS`/`*ELASTICLINK GEN` 导出往返与 canonical 过滤）**：修复 `export_formats.to_canonical()` 把 `MASS/SPRING` 默认成 `BEAM3D` 的缺陷——旧导出会把节点质量写成零长度 BEAM（`2, BEAM, 1, 1, 2, 2`）并把离散共享实常数误拆成假截面。`to_canonical()` 现将连续杆系 BEAM/BEAM7/TRUSS/CABLE 与离散族分开：`MASS` 聚合为 `nodal_masses` → `*NODALMASS`（`edof=0` 三平动、同节点/DOF 累加），两节点 `SPRING` 聚合为 `elastic_links` → `*ELASTICLINK ... GEN`（`edof=0` 按内核默认 UY/DOF2；平动 N/m、转动 N·m/rad，反向节点对合并）。`Element3D.role`（`exclude=True`，不改变既有 model_dump/JSON/.dat）标记 CE 的 `dof_placeholder` MASS，导出跳过；DAMP/INERTER 不再误写成 BEAM，任意 `*CE` 不导出时显式 warnings；ANSYS/Abaqus 文件头与 `export_all()` 说明 MCT 已写离散单元、ANSYS/Abaqus 未生成。验证：新增 `cases/verify_mct_discrete_roundtrip.py` 本机 **22/22** / 无内核 **18/18**，覆盖 N,M 与 KN,MM、两条导出路径、默认 edof、TRUSS/离散共享 real 不误拆截面、占位过滤、DAMP/INERTER、ANSYS/Abaqus 边界与零污染；真实 FEM 3D 中 BEAM+ELNK 并联与 1000 kg 点质量原模型/往返模型位移均 `2.5e-7 m`、首阶模态均 `318.309886 Hz`（`sqrt(4e9/1000)/(2π)`），KN,MM 回读同值。`verify_export_formats.py` **34/34**、`verify_mct_io.py` **91/91**、`cases/verify_midas_links_3d.py` **35/35**、`cases/verify_equivalent_static_loads.py` **24/24**、能力矩阵 **447/447**、Midas 差距 **66/66**、对拍报告 **346/346**、模型文档 56/56、工作台 83/83 保持通过。边界：只回写两节点对角 SPRING 为 `*ELASTICLINK GEN`；不回写耦合/非线性 TENS/COMP、RIGID ELNK、`*RIGIDLINK`、`*OFFSET` 或任意 `*CE`；DAMP/INERTER 仍仅 FEM 内部模型；回读重新分配离散单元号但物理质量/刚度/模态等价，不宣称 Midas 本体逐值复跑。

> **2026-12-22 阶段 2 第一百零六批（MCT `*BEAMLOAD` 导出与阶段分布荷载/卸荷汇总）**：修复两条静默数据损失——`to_canonical()` 的 `loads.element_loads` 此前恒为空，顶层 `ElemLoad3D`/阶段 `Stage3D.elem_loads` 导出后全丢；无阶段 MCT 导入又把 `*BEAMLOAD`/`*SELFWEIGHT` 折算成等效节点力，位移正确但杆端内力少扣固端力。现 `_collect_element_loads()` 按内核语义将区间 `1-2 q1 q2` 展开到逐单元（每单元各自 q1→q2）、累加阶段单元荷载、先执行 `StageUnload3D.elems` 清累计，并过滤非 BEAM/不存在单元；`_collect_loads()` 同步处理节点卸荷并修复卸荷重加导致 `*CONLOAD` 双写。MCT 写出 `*LOAD-GROUP`/`*STLDCASE`/`*USE-STLD`/`*BEAMLOAD UNILOAD`（保留 GX..LZ 与梯形 q1/q2）；导入保留 `StageElemLoad3D`/`StageGravity3D` 原生上下文，不再折算节点力，杆端内力可正确扣固端力；阶段重力/自重、非 BEAM 分布荷载和 ANSYS/Abaqus 未导出显式警告。验证：新增 `cases/verify_mct_beamload_export.py` 本机 **18/18** / 无内核 **13/13**；真实 FEM 3D 两单元悬臂 GZ/LY 梯形端挠度均 `-0.00258 m` 命中分段虚功闭式解，原模型/往返位移与六分量一致；带 MY 释放梁 `disp_diff=0/beam_diff=0`；阶段分布荷载累加/卸荷往返 `disp_diff=0/beam_diff=3.64e-12`。`verify_mct_io.py` **91/91**、`verify_export_formats.py` **34/34**、`cases/verify_mct_load_transfer.py` **23/23**、`cases/verify_mct_stage.py` **31/31**、`cases/verify_mct_discrete_roundtrip.py` **22/22**、能力矩阵 **449/449**、Midas 差距 **67/67**、对拍报告 **346/346**、模型文档 56/56、工作台 83/83 保持通过；本机 `t_composite.mct`/`cfst_2span_A.mct` 回写 20/60 条净 BEAMLOAD，重读求解与原阶段模型 `dd=0/bd=0` 与 `dd=4.05e-18/bd=0`。边界：仅静态单工况汇总导出，不回写完整 `*STAGE`；阶段重力/自重不折算，TRUSS/CABLE 分布荷载不导出，不宣称 Midas 本体逐值复跑。

> **2026-12-22 阶段 2 第一百零七批（MCT 温度荷载 `*SYSTEMPER`/`*ELTEMPER`/`*THERGRAD` 导入导出）**：`mct_io.py` 新增 `_parse_mct_temperatures()`，材料 `THERMAL` 经 `_apply_thermal_alpha()` 写 `RealConst3D.ALPHA`（多材料 α 冲突时逐单元覆盖）；`*SYSTEMPER`/`*ELTEMPER` 按 final−initial（读取新旧 `*STRUCTYPE` 初始温度）转温差，`*THERGRAD` 的 BEAM 局部 z 向 TZ 直接作 GRADIENT，bUSEHZ=NO 用显式 HZ、YES 从截面恢复 H 并写 `Element3D.h`；纯温度保留顶层温度，静态荷载+温度进单阶段 Stage3D 原生温度增量。`export_formats._collect_temperatures()` 汇总顶层/阶段温度，材料 thermal_expansion 从 ALPHA 导出，MCT 写独立 `TEMP, T` 工况与 `*SYSTEMPER`/`*ELTEMPER`/`*THERGRAD`；全局均温+单元覆盖归一化为全单元 `*ELTEMPER`，避免 Midas 覆盖歧义。`*NDTEMPER`/`*BSTEMPER`、多温度工况、SYSTEMPER+ELTEMPER 混用、板/TY 梯度、未知截面高、`*STAGE`+温度显式 losses，不猜语义。验证：新增 `cases/verify_mct_temperature.py` 本机 **22/22** / 无内核 **19/19**；真实 FEM 3D 固定梁均匀 N=-EAαΔT=-480000 N、梯度 My=-EIyαΔT/H=-4800 N·m 与组合均命中，原 MCT 与往返 MCT 结果一致。`verify_mct_io.py` **91/91**、`verify_export_formats.py` **34/34**、`cases/verify_midas_temp_3d.py` **19/19**、能力矩阵 **451/451**、Midas 差距 **68/68**、对拍报告 **346/346**、模型文档 56/56、工作台 83/83 保持通过。边界：仅无阶段单温度工况的均匀/逐单元均匀与 BEAM 局部 z 向线性梯度；不含阶段温度 ALOAD、节点温度、多点截面温度、规范折线降阶或 Midas 本体逐值复跑。

> **2026-12-22 阶段 2 第一百零八批（MCT 钢束 `*TDN-PROPERTY`/`*TDN-PROFILE`/`*TDN-PRESTRESS` 导入）**：MCT 导入此前把钢束属性/线形/张拉荷载列为未识别或 losses。现 `mct_io.py` 新增 `_parse_mct_tdn_properties()` / `_parse_mct_tdn_profiles()` / `_parse_mct_tdn_prestress()` / `_parse_mct_tendons()`：区分旧版 13 列与 Civil NX 25 列（含 RM/FPK 列位，兼容省略行尾默认），AREA→m²、US/YS/FPK→Pa、腱材 E 取 MCT 材料；STRAIGHT 3D/AXIS=X/零旋转/共线 SPLINE（含 IP 平移）转为 `TendonDef(POLYLINE)`，STRESS/FORCE 两端相等时换算恒定 P 并生成 `Stage3D.prestress` 逐节点 PROFILE，与静态荷载/温度共用单阶段。CURVE/2D/ROUND/非共线/旋转/典型束复制/脱粘/传递长度/固定切线/横桥向变化/两端不等张拉/单端张拉及 `*STAGE`+`*TDN-*` 显式进入 losses，坏引用与非法数值进入 errors；`to_canonical()` 对暂未写出的预应力明确 warning。验证：新增 `cases/verify_mct_tendon.py` 本机 **45/45** / 无内核 **40/40**，真实 FEM 3D 直线束跨中上拱 `P|e|L²/(8EI)=0.00125 m`、轴缩 `-PL/(2EA)=-0.00025 m`、端部 `N=-1e6 N`、`My=+2e5 N·m`、`Pe=1e6 N`，KN,M 同解；本地 `t_beam_30m.mct` 还原 25 束（每束 P=1,757,700 N），真实 3D 轴力 -8,788,500 N、跨中上拱增量 +0.032871 m。`verify_mct_io.py` **91/91**、`verify_export_formats.py` **34/34**、能力矩阵 **453/453**、Midas 差距 **69/69**、对拍报告 **346/346**、模型文档 **56/56**、工作台 **83/83** 保持通过。边界：仅非施工阶段直线内部钢束；恒定 P 等效荷载，不含孔道摩阻/锚固回缩/松弛沿程分布、注浆阶段或 MCT 钢束回写，不自动判定承载力/裂缝，也不宣称 Midas 本体逐值对拍。

> **2026-12-23 阶段 2 第一百一十批（MCT 支座强制位移 `*SPDISP` 导入导出）**：`mct_io.py` 新增 `_parse_mct_spdisp()` 与 `_mct_rigid_boundaries()`；`*SPDISP` 的 `NODE_LIST, FLAG, Dx..Rz, GROUP` 按长度单位换算平动、转动保持 rad，校验节点/六位 FLAG/六个有限位移，FLAG 未启用却给非零位移整行进 losses，FLAG=000000 视为无操作。按 Midas 语义，未在 `*CONSTRAINT` 出现的指定自由度自动补为刚性支承，与既有约束按值拆合为连续同值 `Boundary3D.value`；多强制位移工况、`*STAGE`+`*SPDISP`、`*LOCALAXIS`+`*SPDISP`、与 `*SPRING` 同自由度重叠均显式 losses，重复冲突进 errors、完全相同可合并。导出时全零边界仍只写 `*CONSTRAINT`（零污染），含任意非零位移的节点将其全部刚性自由度合并写一条 `*SPDISP`，纯沉降模型也声明 `*STLDCASE`/`*USE-STLD`；`export_formats.to_canonical()` 识别纯沉降模型并明示 MCT 写 `*CONSTRAINT/*SPDISP`、ANSYS/Abaqus 按 `D/*Boundary` 写出边界位移。验证：新增 `cases/verify_mct_spdisp.py` 本机 **31/31** / 无内核 **27/27**；真实 FEM-Eigen 3D 两单元 10 m 悬臂端强制 `Uz=-0.005 m`，端/中位移 `-0.005/-0.0015625 m`、端转角 `+0.00075 rad`、固定端 `Vz=+30000 N`、`My=+300000 N·m`，原模型与 MCT 往返及 `CLOAD+SPDISP` 同工况位移/六分量差均为 0。`verify_mct_io.py` **91/91**、`verify_export_formats.py` **34/34**、梁载 **18/18**、阶段 **31/31**、离散 **22/22**、温度 **22/22**、钢束 **45/45**、钢束导出 **27/27**、能力矩阵 **457/457**、Midas 差距 **71/71**、对拍报告 **346/346**、模型文档 **56/56**、工作台 **83/83** 保持通过。边界：仅全局坐标、单荷载工况 `*SPDISP`；不还原 `*LOCALAXIS` 局部方向、`*STAGE` 阶段强制位移/支座组激活、弹性支承与同自由度强制位移组合、多强制位移工况、Midas `SM-GROUP`/`SMLDCASE` 支座沉降组，不宣称 Midas 本体逐值复跑，不自动给出承载力/裂缝合格判定。

> **2026-12-23 阶段 2 第一百一十一批（MCT `*STAGE` 施工阶段导出回写）**：`export_formats.to_canonical()` 新增 `stages`（保留阶段激活/钝化、增量节点/单元荷载、边界启停及不支持特征）；`mct_io._mct_stage_export()` 将多阶段线性非时变可表达子集写成 `*GROUP`（AE/DE 结构组）、`*BNDR-GROUP`/`*CONSTRAINT`（按节点阶段启停建组）、`*LOAD-GROUP`/`*STLDCASE`/`*USE-STLD`/`*CONLOAD`/`*BEAMLOAD`（每阶段增量荷载独立成组）和 `*STAGE`（AELEM/DELEM、ABNDR/DBNDR、ALOAD）。单阶段模型保持旧静态导出不写 `*STAGE`（零污染）；多阶段模型含卸荷、重力/自重、阶段温度、龄期/徐变/CE 覆盖、新增支座、支座强制位移、预应力、非 BEAM 分布荷载、未激活节点荷载、同节点不同 DOF 启停，或钝化后再激活单元/节点退出再接入时，显式回退静态单工况汇总并告警，不猜测 Midas 持久荷载组重入语义。验证：新增 `cases/verify_mct_stage_export.py` 本机 **33/33** / 无内核 **26/26**；真实 FEM-Eigen 3D 两阶段线性叠加命中 `-P L³/(3EI)` 与 `-(P1+P2)L³/(3EI)`、边界启停命中 `u_p,u_p,2u_p`，延迟激活/阶段单元分布荷载、单调钝化及综合三阶段模型经 MCT 往返位移与六分量差均为 0；4 个第 104 批真实 MCT 阶段样例（P+Q+自重/DLOAD、边界组、延迟激活、重叠荷载组）导入→回写→再读逐阶段等价。`verify_mct_io.py` **91/91**（阶段回读断言改为真实 `*STAGE` 往返）、`verify_export_formats.py` **34/34**、MCT 阶段 **31/31**、离散 **22/22**、梁载 **18/18**、温度 **22/22**、钢束 **45/45**、钢束导出 **27/27**、SPDISP **31/31**、能力矩阵 **459/459**、Midas 差距 **72/72**、对拍报告 **346/346**、模型文档 **56/56**、工作台 **83/83** 保持通过。边界：仅多阶段线性非时变子集；不还原 `*CPOSECT4CS` 组合截面形成、时变/非线性阶段、`*STAGE-CTRL`、阶段卸荷/重力/温度/预应力、钝化后再激活或节点重入，不宣称 Midas 本体逐值复跑，不自动判定承载力/裂缝。

> **2026-12-23 阶段 2 第一百一十二批（MCT `*RIGIDLINK` 刚体主从约束导出回写）**：`ConstraintEquation3D` 新增 Python-only `source` 元数据（`exclude=True`，不写 `.dat`/不进 JSON）；`mct_io._parse_rigidlinks()` 为每条 `*RIGIDLINK`（主节点、六位 DOF、从节点列表、GROUP）生成的 `*CE` 附 `mct_rigidlink` 来源并规范化 DOF/组名。`export_formats._collect_rigid_links()` 只从带该来源标记的 CE 复原 `canonical["rigid_links"]`，并用当前节点坐标经 `rigid_link_equations()` 重算后逐条比对 CE 项/系数/常量；一致才输出，改坐标、改/删 CE 或来源元数据不一致均拒绝回写并告警。`mct_io.write_mct_from_canonical()` 写 `*RIGIDLINK`（`M-NODE, DOF, S-NODE LIST, GROUP`）；`*OFFSET`/`*ELASTICLINK RIGID`/一般 CE 不带该来源标记，不会被误判为刚接，仍保留未导出 CE 告警；ANSYS/Abaqus 文件与 `export_all()` 明示不生成刚体主从约束。验证：新增 `cases/verify_mct_rigidlink_export.py` 本机 **23/23** / 无内核 **20/20**，覆盖全 3D/平面 `110001`/仅平动 `1000→001000`/仅转动/多从节点 `3to4`/组名、N,M 与 KN,MM 往返、零污染、`*OFFSET`/`*ELASTICLINK RIGID`/去标记 CE 不误判、改坐标/改 CE/删 CE/非法 canonical 拒写；真实 FEM-Eigen 3D 悬臂+1 m 刚臂闭式解与 MCT 往返位移/六分量差 0，并修正旧守卫 KN,MM 夹具 `E=200 kN/mm²` 量纲（原 2e5 使材料刚度放大 1000 倍）。`cases/verify_mct_rigidlink.py` **13/13**、`cases/verify_mct_offset.py` **9/9**、`cases/verify_mct_elasticlink.py` **9/9**、`verify_mct_io.py` **91/91**、`verify_export_formats.py` **34/34**、3D 键位 **45/45**、能力矩阵 **461/461**、Midas 差距 **73/73**、对拍报告 **346/346**、模型文档 **56/56**、工作台 **83/83** 保持通过。边界：仅 MCT 导入来源或显式带同格式来源元数据的刚接；来源元数据仅驻内存，JSON 序列化后丢失；不回写大转动/随动刚臂、`*OFFSET`、`*ELASTICLINK RIGID`、一般 CE，不宣称 Midas 本体逐值复跑。

> **2026-12-23 阶段 2 第一百一十三批（MCT `*OFFSET` 梁端刚域/节点偏心导出回写）**：`Element3D` 新增 Python-only `source`（`exclude=True`，不写 `.dat`/不进 JSON）；`mct_io._parse_offsets()` 保留原始节点、偏移节点、GLOBAL 向量/ELEMENT 标量、类型与组名，`beam_offset_to_fem()` 将同一来源写入 6/12 条刚域 CE。`export_formats._collect_offsets()` 仅从带 `mct_offset` 来源的单元/CE 复原 `canonical["beam_offsets"]`，校验当前梁端点、原始/偏移节点坐标、标量/向量一致性、CE 项与外部引用；一致才输出，改坐标/端点/CE、删 CE、篡改标量、偏移节点被其他单元/荷载/边界/CE 引用均拒绝回写并告警。`write_mct_from_canonical()` 在写出 `*NODE`/`*ELEMENT` 前还原原始节点与梁端点、移除偏移节点并写 `*OFFSET`（GLOBAL/ELEMENT/LOCAL、组名）；与 `*FRAME-RLS` 可共存，含刚域的多阶段模型显式回退静态并告警；ANSYS/Abaqus 与 `export_all()` 明示不生成刚域刚臂。验证：新增 `cases/verify_mct_offset_export.py` 本机 **33/33** / 无内核 **29/29**，覆盖 GLOBAL/ELEMENT/LOCAL、单双端、组名、N,M 与 KN,MM、重复往返、与释放共存、零偏移零污染、去标记/陈旧坐标/端点/CE/外部引用/非法 canonical 拒写；真实 FEM-Eigen 3D 偏移悬臂 `-P(L-2)³/(3EI)=-0.0085333 m`、固定端 `My=8000 N·m`、自由端≈0，原模型与 MCT 往返位移/六分量差 0，KN,MM 同解。`cases/verify_mct_offset.py` **9/9**、`cases/verify_mct_rigidlink.py` **13/13**、`cases/verify_mct_rigidlink_export.py` **23/23**、`cases/verify_mct_elasticlink.py` **9/9**、`verify_mct_io.py` **91/91**、`verify_export_formats.py` **34/34**、能力矩阵 **463/463**、Midas 差距 **74/74**、对拍报告 **346/346**、模型文档 **56/56**、工作台 **83/83** 保持通过。边界：仅 MCT 导入来源或显式同格式来源元数据、来源仅驻内存（JSON 序列化后丢失）；不回写大转动/随动刚域、与阶段/预应力叠加或 Midas 本体逐值复跑。

> **2026-12-23 阶段 2 第一百一十四批（MCT `*ELASTICLINK` GEN/RIGID 导出回写）**：`FEMSpring`/`Element3D` 与刚接 CE 上保留仅内存 `source`（`exclude=True`，不写 `.dat`/JSON）；`mct_io._parse_elasticlinks()` 记录 iLINK/节点/GEN-RIGID/6 位 R_SD/换算后刚度/DR/组名并透传 `elastic_link_to_fem()`。`export_formats._collect_elastic_links()` 逐自由度校验 SPRING/CE 与元数据一致后输出 `mct_elastic_links`，同时保留旧 `elastic_links` 聚合与未标记弹簧 `elastic_links_untagged`；改/删 SPRING 或 CE、元数据冲突拒写并告警。`write_mct_from_canonical()` 按原 GEN/RIGID、R_SD、iLINK、DR、组名写 `*ELASTICLINK`，支持混合 GEN、多行同节点对、KN,MM 往返；未标记普通 SPRING 仍走旧聚合 GEN。ANSYS/Abaqus 与 `export_all()` 明示不生成含刚性自由度的 ELNK 刚接。验证：新增 `cases/verify_mct_elasticlink_export.py` 本机 **37/37** / 无内核 **34/34**，覆盖 GEN/RIGID/混合 GEN/多行/无 iLINK 旧格式/KN,MM/旧聚合兼容/零污染/改删 SPRING 或 CE/非法 canonical/不误判 `*RIGIDLINK`/`*OFFSET`；真实 FEM-Eigen 3D TRUSS+GEN 命中 `P/(EA/L+k)=2.5e-7 m`、RIGID ELNK 悬臂命中 `-PL³/(3EI)=-0.0166667 m` 且主从 6 DOF 相等，MCT 往返位移/六分量差 0。`cases/verify_mct_elasticlink.py` **9/9**、`*RIGIDLINK` 导出 **23/23**、`*OFFSET` 导出 **33/33**、离散单元 **22/22**、`verify_mct_io.py` **91/91**、`verify_export_formats.py` **34/34**、能力矩阵 **465/465**、Midas 差距 **75/75**、对拍报告 **346/346**、模型文档 **56/56**、工作台 **83/83** 保持通过。边界：仅 MCT 导入来源或显式同格式来源元数据、来源仅驻内存（JSON 序列化后丢失）；TENS/COMP 非线性连接、非零 ANGLE、bSHEAR=YES、多自由度耦合或 Midas 本体逐值复跑不在此范围。

> **2026-12-23 缺陷修复（3D CLI 异常处理与失败现场）**：`example_3d_grillage.exe` 原先在 `main()` 中没有捕获异常，模型校验/矩阵奇异/阶段引用等任何 `std::runtime_error` 都会在 Windows 上升级为 `abort()` 并挂起，表现为“程序异常”或上层 120 s 超时。FEM-Eigen 现将主体抽为 `runGrillage()`，`main()` 调用 `setupConsoleUTF8()` 并统一捕获 `std::exception`/未知异常，向 stderr 输出 `错误: ...` 后返回 1；摘要文件打开失败也显式抛错，正常求解产物保持不变。新增 FEM CTest `example_3d_grillage_cli_error`。BridgeStudio `fem_eigen_3d.py` 统一封装 3D 子进程启动与超时/崩溃映射；`solve_3d()` 启动前先删除旧 summary（活载/明细伴随文件同样清理），不再误读残留；`solver_3d.solve()` 失败时写出 `status=failed` 的 `run_manifest.json`（求解键、错误类型、截断到 8000 字符的错误文本），UI 显示失败清单路径，AppTest 检查三维求解后的 `st.error`。`artifact_lineage.atomic_write_text()` 改用随机名 + `O_EXCL` 一次打开，权限拒绝时不再由 `tempfile.mkstemp` 在 Windows 上重试上万个候选名。验证：新增 `cases/verify_3d_cli_errors.py` 本机 **20/20** / 无内核 CI **16/16**（源码 main 捕获、旧 summary 清理、超时/OSError/Windows 崩溃码映射、失败清单、权限拒绝快速失败、真实 exe 缺文件与坏节点 0.02 s 返回码 1）；`verify_solver_3d.py` **72/72**、`verify_nonstage_static_3d.py` **7/7**、`verify_reliability_hardening.py` **23/23**、`verify_phase1_contracts.py` **29/29**、`verify_app.py` **126/126** 保持通过。边界：本次修复命令行错误路径与诊断，不改变任何正常模型的力学口径或结果哈希。

> **2026-12-23 阶段 2 第一百一十五批（MCT `*ELASTICLINK` TENS/COMP 单向连接活动集闭环）**：`mct_io._parse_elasticlinks()` 现支持真实 21 字段 `TENS/COMP` 行：要求 ANGLE=0、R_SD 全 NO、bSHEAR=NO、DRy=DRz=0、恰好一个正刚度自由度，平动/转动单位换算到 SI；连接定义仅保存在 `ModelSpec3D.mct_tenscomp_links`（`exclude=True`、不写 `.dat`/JSON），不生成伪线性 SPRING。`model_spec_3d.py` 校验元数据并禁止直接导出线性 `.dat`（`solver_3d.solve()` 活动集入口会临时生成激活 SPRING）；`midas_tenscomp.active_model()` 可自动建立 SPRING 类型并同步全激活单阶段的 ACTIVE 列表。`solver_3d.solve()` 对线性梁格中的 TENS/COMP 调用现有活动集迭代，每轮运行 `example_3d_grillage.exe`，最终结果/原始 dat 来自稳定活动集，并在 `res.meta`/`res.stats`/diagnostics 记录轮数、活动连接与伸长量；与 `*STAGE`、多阶段、BEAM7 或索承体系的组合显式拒绝。`export_formats._collect_elastic_links()` 与 `mct_io.write_mct_from_canonical()` 支持 TENS/COMP 精确回写原 iLINK、节点、类型、六位 R_SD、刚度、DR、组名（含与原 GEN 行混合、KN,MM→N,M）；非法 canonical/元数据拒写并告警，ANSYS/Abaqus 明示不生成非线性连接。验证：新增 `cases/verify_mct_tenscomp.py` 本机 **31/31** / 无内核 CI **23/23**（21 字段导入/单位换算/负例/仅内存校验/混合 GEN 行序/导出回写/ANSYS-Abaqus 告警/真实活动集 TENS 拉压与 COMP 压拉闭式解/MCT 往返）；`cases/verify_mct_elasticlink.py` **9/9**、`cases/verify_mct_elasticlink_export.py` **37/37**、`cases/verify_midas_tenscomp.py` **33/33**、`verify_mct_io.py` **91/91**、`verify_export_formats.py` **34/34**、`verify_phase1_contracts.py` **29/29** 保持通过。边界：单向连接只支持全局单自由度、无刚性/剪切位置、线性小位移单荷载工况与单阶段全激活梁格；不宣称 Midas 本体逐值对拍。

## 契约

前处理与求解内核**只通过 `.dat` 文件耦合**（FEM-Eigen new format），
目录通过 `fem_eigen_export.py` 的多候选自动探测定位（可用环境变量
`FEM_EIGEN_DIR` 覆盖），两边可以独立演进、独立提交。

## X20 资产接入

X20 原型只作**器官库**，不做骨架、不做数据源。三条铁律（唯一真源
`ModelSpec3D` / 唯一转换点 `to_canonical` / 只出不进）、A/B/C 三档处理分级、
统一字段·单位·坐标与分块编号规范、已知缺陷修正清单、资产登记表、禁止项，
全部收敛在 **`X20_接入约定.md`**，并由 **`verify_x20_contract.py`**（97/97，
含 §4 导出语义行为级断言）做成可执行守卫。新增或修改 X20 资产必须先登记再实现；仓库内不得出现
归档目录的路径常量或 `bridge_fe_modeler` 导入。
第十五次起 2D 三格式导出 / `.mct` 反向导入另走平面专用平行链，正交约定见
`X20_接入约定.md` §3.4（不改 3D 唯一转换点 `to_canonical`、两条链互不冒充）。

## 能力边界矩阵

`X20_接入约定.md` 管「X20 资产怎么接」，**`能力边界矩阵.md` 管「接到之后到底有哪些能力、哪些还没有」**：
6 桥型 × 2 维度主矩阵（建造器键 / 求解入口 / 阶段·活载·预应力参数逐格对拍）、
20 项维度级能力的 `文件::符号` 依据、参数覆盖契约与刻意隐藏白名单、
3 条真实缺口 + 历次闭环记录（编号容量 / 包络云图 / PDF 记载纠正 / B 类）。由 **`verify_capability_matrix.py`**（当前 328/328，逐格守卫）纯离线守卫：
主矩阵与 `BUILDERS` / `SOLVER_OF` 对拍、依据符号真实存在、
`DEFAULTS ⊆ FIELDS ∪ 白名单`、额外控件带 `default`、默认值在区间内、
12 个建造器「控件渲染写回 params 后默认 `.dat` 逐位不变」、
以及新补控件「改值确实改变 `.dat`」的生效性对拍。

本轮据矩阵补齐了 16 个「有默认值、真实参与建模、界面却改不了」的参数
（材料 E/A/I、钢束 fpk、徐变 χ、冲击系数、斜拉桥离散 panel、
2D 斜拉塔基与锚点、悬索加劲梁板厚与车道折减、拱桥主梁板厚等），
`app.py` 的 float 控件支持可选 `format`（默认仍 `%.3f`）。
**默认值一个没改，`.dat` 逐位不变。**

## 融合来源（两版前处理器优缺点结论）

- **NL-FE（骨架）**：ModelDoc 统一外壳、规则+LLM 双通道、单位哨兵、
  8 个 verify 回归脚本约 150 项断言、FEM-Eigen 内核独立回归；
  界面已移除 anastruct 草算与互校，开发期仍保留 anastruct 作独立 oracle。
- **X20（器官库）**：5 种桥型建造器（含斜拉/悬索/组合体系）、BEAM/TRUSS/CABLE
  2D/3D 六种单元表达、组件分块编号规范（SKILL.md）、ANSYS/Abaqus/MIDAS/自研
  四格式导出器、严格 validate_model。

> 上述「器官库」具体怎么用，以 `X20_接入约定.md` 为准；本段只是来源摘要。
> 特别提醒：`bridge_spec.py` 里的「canonical model」是内部真源，与 X20 导出用的
> 「canonical dict」同名不同物，见契约 §2。

## 架构（五层）

```
① 自然语言层    规则解析 + DeepSeek 双通道（继承 NL-FE）
② 参数化建模层  组件分块编号 + 梁/拱/桁架/斜拉/悬索建造器（移植 X20）
③ 统一模型层    ModelDoc 3D：BEAM/BEAM7/TRUSS/CABLE + 施工阶段 + 预应力体系
④ 求解层        FEM-Eigen：静力/模态/屈曲/影响面/车道/施工阶段 → 阶段二非线性
⑤ 规范+成果层   JTG D60 组合、3362 预应力、3363 验算 → 计算书/包络图/多格式互导
```

## 快速开始

```bat
:: 双击 run_app.bat（自动清端口 → 启动 → 开浏览器）
:: 或命令行：
cd /d D:\AI-work\BridgeStudio
C:\Users\user\anaconda3\python.exe -m streamlit run app.py
```

依赖见 `requirements.txt`（运行依赖：streamlit / matplotlib / pydantic / numpy；
anastruct 仅用于开发期独立校验 oracle，界面运行时不加载）。
无 DeepSeek API Key 时自动走规则解析，完全离线可用。

## 路线图

- [x] **P0** 修复 FEM-Eigen 内核路径断链（多候选自动探测）——2026-10-28
- [x] **P1** ModelDoc 3D 化（第一步）：`model_spec_3d.py`（BEAM/BEAM7/TRUSS/CABLE +
       3D 实常数 + 6 自由度边界 + 施工阶段 + to_dat 3D 导出）、`grillage_3d.py`
       （三跨连续箱梁空间梁格建造器，含横隔板与 Hambly 横向条带刚度）、
       `fem_eigen_3d.py`（对接 example_3d_grillage.exe 求解与包络解析）——
       2026-10-28，`verify_grillage_3d.py` 12/12 全绿：中跨跨中挠度 8.21mm
       vs anastruct 理论 8.11mm（1.2%），与三弯矩闭式解独立吻合
- [x] **P1** ModelDoc 3D 化（ModelSpec / 3D `.dat` / 梁格基准）：
       `model_spec_3d.py` 的 3D 实常数含 IY/IZ/J/IW（BEAM7 翘曲常数单独校验）、
       6 自由度边界，`to_dat()` 已能导出 `*STAGE` / `*LANE_3D` /
       `*INFLUENCE_3D` / `*PRESTRESS` 等 3D 段；基准为三跨连续箱梁 3D 梁格，
       对 FEM-Eigen `bridge_3d_grillage.dat` 黄金算例，`verify_grillage_3d.py`
       现行 13/13（上一条记的 12/12 是 2026-10-28 当时的项数；中跨跨中
       挠度 -8.21 mm vs anastruct -8.11 mm，1.2%），
       并与三弯矩闭式解独立吻合 —— 2026-11-10 核销
- [x] **P1** X20 资产接入统一约定：`X20_接入约定.md` 定死三条铁律与
       A/B/C 三档处理，把散在 5 个建造器编号表、两处「借 / 不借」注释、
       导出器 docstring 里的口径收口到一处；`verify_fem_eigen_link.py`
       去掉归档目录旁路，默认用例改用 FEM-Eigen 自带 `.dat`。
       `verify_x20_contract.py` 78/78 守卫唯一转换点、无旁路、字段映射与
       C 档不借理由 —— 2026-11-10。注意：这**不等于** X20 桥型全量移植，
       下一条仍是真实能力缺口。
- [x] **P1 能力口径可核对化 + 界面参数覆盖**：新增 `能力边界矩阵.md`
       与 `verify_capability_matrix.py` 232/232，把「哪些有 / 哪些没有」逐格
       钉到代码符号；据矩阵补齐 16 个只在 DEFAULTS 里、界面改不了的参数
       （`ps_beam` E/A/I/fpk/χ/1+μ、`truss_3d` 材料、`cable_stayed` panel、
       `cable_stayed_2d` 塔基与锚点、`suspension` 板厚与车道折减、
       `arch_3d` 主梁板厚），并给 `cable_stayed.panel` 写明「布索覆盖下界
       主导、小幅调大不改网格」的边界。默认 `.dat` 逐位不变 —— 2026-11-10
- [ ] **P1** X20 桥型建造器全量移植：`BUILDERS` 的 6 kind × 2 维度 12 格
       都有建造器键；「斜拉-悬索协作 / 梁拱组合」两类组合体系现已分别由
       `combo_3d.py` / `beam_arch_3d.py` 放行；且原 7 项高级能力（分项损失、索长/Newton/`[OPT]`、
       承载力、四出口计算书、多格式导出、严格校验）仍不对齐：第九次收官时
       其中 4 项只在 3D 链路，**3 项部分接入**（`2D=P`）：截面应力只出组合内力的
       应力表、承载力 Mu/Vu 因 2D 无配筋契约显式拒绝；引用完整性中文校验
       按源码事实纠正并补齐，但 2D 仍窄于 3D；同源计算书四出口接通了
       `report_2d.py` 的 `Report` 旁路与原样复用的 HTML/DOCX/CSV/PDF
       写出器，但 2D 计算书内容仍窄于 3D、且 opt-in 默认关闭。
       第十次由 FE opt-in 补 `[PRESTRESSLOSS2D]` 段把「分项预应力损失」
       由 `N` 改 `P`（只出非阶段 `LOSSREF` 束明细，**不等于 3D 的阶段
       分项损失**），现为 3 项只在 3D 链路、**4 项部分接入**（`2D=P`）。
       均见 `能力边界矩阵.md`
       §2 备注。2D 模态 / 屈曲已按内核事实接通（opt-in）；第九次由 FE
       `--modal-detail` 追加 `[MODAL2D]` 段（`BASIS=xy`）补出周期 T / X·Y
       两向参与质量 / 节点振型，其余 2D ↔ 3D 当时仍不对齐（**第十次收官当时
       B2 剩余 2 项**，逐次收口见下方与本节末「当前状态」）。
       第十一次由 FE opt-in 留痕补 `[NEWTON2D]` 段，只把「内层 Newton /
       共转列式过程量」一格由 `N` 改 `P`（当时为 2 项只在 3D 链路、
       **5 项部分接入**）；`[LENGTH]` / `[OPT]` 两层经只读调研确认 2D 内核
       当时没有对应力学，两格当时继续标 `N`、不造占位，
       **第十一次收官当时 B2 剩余 2 项**但内容收窄为「两层力学 + 多格式导出」。
       逐条依据见 `能力边界矩阵.md` §4.1 / §4.2。
       **这些是 2026-11-10 当时的真实能力缺口、不是文档滞后**（后续逐项收口见下）。
       当时内核侧尚无协作体系求解键（注册表 4 键、`detect_kind` 二选一），
       分阶段规格与验收断言见 `组合体系接入规格.md`；未知组合体系输入的显式拒绝
       由 `verify_combo_system.py` 守卫覆盖（该守卫已随阶段二改为「已放行、仅对
       未知 `combo_kind` 兜底」口径）—— 2026-11-10
       **2026-11-18 阶段二更新**：斜拉-悬索协作已由 `combo_3d.py` + 第 5 求解键
       `combo` 放行（复用悬索主体 + 塔顶斜拉索 + 目标索力，第 43 项 CTest
       36/36）、梁拱/拱梁组合已由 `beam_arch_3d.py` 放行（线性共同受力、
       第 44 项 CTest 30/30），注册表 5 键、`BUILDERS` 仍 12 格。
       **当前状态（2026-11-24）**：B2 逐次接入已全部收口、**剩余 0 项**
       （§4.2 为 0 个 `2D=N` + 9 个 `2D=P`，`P ≠ Y` 边界不变）；组合体系成桥态
       目标力自洽迭代另见阶段 3B。本项仍未勾选只因 2D↔3D 高级能力仍 `P ≠ Y`、
       未达 `Y`，并非上述历史缺口仍在。
- [x] **P2** 高级能力暴露（STAGE / LANE_3D / INFLUENCE_3D / 模态 / 屈曲 /
       过程量 / JTG D60 组合）：施工阶段 `*STAGE`（`TENSION=` / `L0=` 调索、
       全过程索力包络）、车道荷载与影响面 `*LANE_3D` / `*INFLUENCE_3D`
       （含横向分布与冲击系数）、模态（2026-11-08）、线性屈曲因子与
       `[LENGTH]` / `[NEWTON]` / `[OPT]` 过程量（2026-11-09~10）均已走通
       内核 → 解析 → 结果 → 报告 → 四出口；`combination.py` 按
       JTG D60-2015 表 4.1.5 / 4.1.7 给基本 / 频遇 / 准永久三组合。
       **边界**：组合只计恒载 + 汽车，多可变作用的组合值系数未做；
       3D 预应力的分项损失不含筋-混凝土协同、次内力与截面应力验算
       —— 2026-11-10 核销
- [x] **P2** 三维桥型车道活载补齐（2026-11-19）：`arch_3d.py` / `truss_3d.py` / `beam_arch_3d.py` 增加 opt-in `lane_code`（默认空，12 个建造器默认 `.dat` 哈希逐位不变）；自然语言入口对拱桥 / 空间桁架 / 梁拱组合默认开启 JTG D60 车道并取跨中竖向影响线，组合表真正含活载项，不再退化为「恒载乘系数、不是组合值」。纯 TRUSS 只有 [LIVE] 位移包络、无 [LIVE_BEAM] 梁内力包络（物理预期），报告层区分「未定义车道」与「有车道无梁内力包络」，不再误报。`verify_arch_3d` / `verify_truss_3d` / `verify_combo_system` 成对加回归断言。
- [x] **P2** 3D 预应力分项损失（JTG 3362-2018 §6.2）：3D 新增
       `*PRESTRESS_LOSS` 表 + `*STAGE ... :LOSSREF=<编号>`，与 2D **共用**
       `prestress_loss.hpp` 的键名解析与 σl1~σl6 公式；内核新增
       `stage prestress loss` 结果段（12 位有效数字）。前端贯通
       `PrestressLoss3D` → `to_dat()` → `fem_eigen_3d` 段解析 →
       `result_3d` 明细表与两条同源校核 → `report_3d` 专章 → 四出口；
       `ps_beam` 参数面板有「分项损失参数 JSON」入口，留空时 `.dat`
       逐位不变。**边界**：σl3/σl5/σl6 是后期损失，不进 σpe 与 Pe；
       σl2 只按直线筋，εcs/φ 需按附录 C 查表输入 —— 2026-11-10
- [x] **P3** 内核攻坚：共转列式非线性 + 索长迭代 → 斜拉桥成桥态 —— 2026-10-30
- [x] **P3** 悬索桥成桥态（自锚式 / 地锚式）：主缆索多边形找形（对 H 二分命中
       矢高）→ 平衡态弦长反算 L₀ → 索长迭代；两体系共用同一套内核，只差边界。
       `verify_suspension_3d.py` 61/61 全绿，含两条内核硬校验的负例
       （塔顶不共用节点、端节点悬空都会报错而不会静默算错）—— 2026-10-31
- [x] **P3** 截面应力验算：`code_material.py`（JTG 3362-2018 表 3.1.3~3.1.5、
       JTG D64-2015 表 3.2.1 的强度设计值，按板厚分档）+ `section_strength.py`
       （钢按 D64 §5.3.1 三款算正应力/剪应力/折算应力，混凝土按 3362 §7.1.5
       算 0.5fck）；荷载组合扩到含轴力 N。`verify_section_strength.py` 46/46。
       **边界**：应力验算不算承载力；混凝土按 0.5fck 只作量级判据
       —— 2026-10-31
- [x] **P3** 正截面/斜截面承载力验算：`section_strength.py` 加
       `CapacitySection` + `flexural_capacity`/`shear_capacity`（JTG 3362-2018
       §5.2.2/5.2.3/5.2.9：矩形/工形正截面单筋 + 仅配箍筋斜截面，ξb 用 2018
       修订值）；`model_spec_3d.RebarSpec3D` 挂 `RealConst3D.rebar`（不进 .dat）；
       `grillage_3d` 按全截面配筋率给混凝土箱梁填配筋。`result_3d` 的
       `_checks_capacity` 把基本组合设计内力换成 Mu/Vu 利用率，出校核条目 +
       `capacity_table` 明细表。`verify_capacity.py` 22/22（矩形/工形/斜截面
       手算对拍 + 超筋/未配筋负例 + 梁格端到端）。
       **边界**：只做普通钢筋混凝土（无预应力、无弯起）；工形/T 形压弯、
       负弯矩区与非对称配筋已由后续条目补齐 —— 2026-11-08
- [x] **P3** 桥塔压弯 / 轴心受压承载力：`section_strength` 加
       `eccentric_capacity`（§5.3.4 矩形对称配筋，大偏心 σs=fsd / 小偏心按
       §5.1.5 平截面二分迭代）、`eta_second_order`（§5.3.9 二阶效应）、
       `check_axial`（§5.3.1 轴心受压 0.9·φ·(fcd·A+f'sd·A's)）；`cable_stayed_3d`
       /`suspension_3d` 塔柱对称配筋接 `RebarSpec3D`；`result_3d._checks_capacity`
       按轴力+偏心距三分派（轴心受压 / 偏心受压 / 受弯），索承体系也接上承载力
       验算。`verify_capacity.py` 42/42（含大/小偏心、η、轴心受压手算对拍 +
       斜拉桥塔柱端到端）。
       **边界**：非对称配筋与工形/T 形/箱形压弯见后续条目 —— 2026-11-08
- [x] **P3** 桥塔稳定系数 φ：`section_strength.stability_factor` 按长细比
       查 JTG 3362-2018 表 5.3.1（线性插值）——矩形用 l0/b、箱形用 l0/i
       （最小回转半径）；`check_axial`/`check_eccentric` 从 `sec.l0` 取计算
       长度；`cable_stayed_3d`/`suspension_3d` 塔柱默认 l0=2×塔高（附录 E，
       一端固定一端自由，最保守，可调 `tower_k`）。`verify_capacity.py` 63/63
       （含 φ 表值对拍 + 箱形对拍）。—— 2026-11-08
- [x] **P3** 箱形塔柱截面（§5.3.5 工形压弯 + l0/i 回转半径）：`CapacitySection`
       加 `hollow` 标志 + 毛面积/最小回转半径（空心矩形外减内）；`eccentric_capacity`
       扩到工形/箱形（第一类 x≤hf 按 bf 宽矩形、第二类 x>hf 按工形，受压区面积
       在 x=hf 处连续）；`cable_stayed_3d`/`suspension_3d` 加 `tower_wall`（>0
       用空心箱形塔柱，等效工形 bf=外宽、hf=壁厚、b=两片腹板厚之和）。箱形
       回转半径大于实心，故 φ 更大、更抗屈曲。—— 2026-11-08
- [x] **P3** 承载力计算书（逐项复核）：把 x、ξ、ξb、σs、η、φ、λ、Ac、e0、e'
       等中间量连同 JTG 3362-2018 / JTG D60-2015 条文号写进报告。
       `section_strength` 各纯函数只增加返回键（不改数值），拆出
       `eta_second_order_detail` / `reverse_failure_detail` /
       `axial_capacity_detail` 让结论与计算书共用同一份公式；新增 `CalcCase` +
       `capacity_calculation_sheet`（六列：部位 / 验算链 / 计算量 / 数值 / 单位 /
       条文出处）。`result_3d._capacity_cases` 让工程校核与 `tables()` 共用一份
       分派结果，`report_3d` 新增独立「承载力计算书」章（汇总表 + 逐项复核表，
       不落进文末明细表章）；梁格与索承体系（塔柱 φ/λ）都出表，HTML / DOCX /
       CSV 三种出口同源（PDF 出口见下一条）。`verify_capacity.py` 130/130。—— 2026-11-08
- [x] **P3** 模态 / 自振特性全量暴露：内核 `computeNaturalFrequencies3D` 与
       `cable_solver` 的 `modalFromTangent` 本来就在算模态（只为冲击系数留下
       一个 `f1_vertical`）。新增 `FEM-Eigen/modal_output_3d.hpp` 把同一份
       `ModalResult3D` 写成 `modal` / `[MODAL]` 段（前 8 / 12 阶频率、周期、
       X/Y/Z 有效参与质量、φᵀMφ、节点三平动振型）；Python 侧 `modal_3d.py`
       统一解析，`fem_eigen_3d.py` / `fem_eigen_cable.py` 共用一份正则，
       `SolveResult.modal` → 指标卡 / 三条 info 校核 / `modal_table` → 报告独立
       「模态与自振特性」章与振型图 → HTML / DOCX / CSV / PDF 四出口。
       线性内核用成桥态构型 + 线弹性刚度，索承体系用**成桥态一致切线刚度**，
       与 `f1_vertical` 出自同一次特征求解，不另造一套频率。
       `verify_modal_3d.py` 54/54（含 10 m 简支梁 Euler-Bernoulli 闭式解
       f₁=119.9534 Hz 对拍误差 0.0007%、黄金基线前 6 阶、无质量负例、
       斜拉桥切线刚度端到端）；全套 27 个 verify 脚本 rc=0。—— 2026-11-08
- [x] **P3** PDF 计算书出口：`report_3d.write_pdf` 把 `render_html()` 的**同一份
       自包含 HTML** 交给本机无头 Edge / Chrome 按 A4 打印，不另写一套排版，
       也不引 reportlab 之类第三方 PDF 库——中文、ξ/φ/η/σs、200+ 行明细表的
       断行与插图缩放因此与 HTML 完全一致。加强 `@media print`：`@page A4`、
       `thead` 逐页重复、按 `tr` 分页（整表 `break-inside:avoid` 会在长表上
       留大片空白）、图与标题不跨页。`_pdf_browser()` 按环境变量
       `BRIDGESTUDIO_PDF_BROWSER` → PATH → 常见安装位置查找；找不到或打印
       失败抛 `PDFExportError`，界面显式告警并保留 Word/HTML/CSV 三份，
       **不生成占位 PDF**。先打到临时文件、校验 `%PDF-` 头与大小后才复制，
       避免目标路径上的旧 PDF 被误当新产物。`write_all(pdf=True)` 默认含
       PDF，界面 `ui_3d._report_block` 四按钮下载。`verify_report_3d.py`
       125/125（含 PDF 逐页文本、条文号、插图、空白页与故障注入）、
       `verify_capacity.py` 131/131。—— 2026-11-08
- [x] **P3** 线性屈曲因子全量暴露：内核 `computeBucklingResult3D` 本来就在解
       `(K+λ·Kg)φ=0`（此前只在 `example_3d_modal` / `modal_bench` 打印到控制台）。
       新增 `FEM-Eigen/buckling_output_3d.hpp` 写 `buckling` / `[BUCKLING]` 段
       （前 6 阶 λ、Pcr=λ·P_ref、Kg 非零元数/受压标志/自由自由度等诊断）；
       `finalStageBucklingModel3D` 用成桥态构型 + 成桥态恒载合力作参考荷载
       （阶段增量按节点/自由度累加）。几何刚度补齐 TRUSS/CABLE 的横向投影式
       （原来只装 BEAM，空间桁架桥 Kg 恒为 0、永远算不出 λ）。Python 侧
       `buckling_3d.py` 统一解析 → `SolveResult.buckling` → 指标卡 / info 校核 /
       `buckling_table` → 报告独立「线性屈曲与稳定」章与 λ 柱状图 → 四出口。
       **口径**：λ 是荷载整体放大倍数，不是 JTG 3362 §5.3 的稳定系数 φ，
       规范没有 λ 的合格限值；`STATUS=no_compression`（梁格只受竖向荷载、无压杆）
       是物理预期，不摆空表；索承体系成桥态为几何非线性、切线刚度已含几何刚度，
       内核写 `ERROR=nonlinear_state_not_supported`，报告如实标注「本次未产出」。
       `verify_buckling_3d.py`（含 20 段悬臂柱 Euler 闭式解 λ₁=20.33138507 对拍，
       误差 5×10⁻⁸）。—— 2026-11-09
- [x] **P3** PDF 归档增强（页码 / 章节书签）：`write_pdf` 在 Chromium 打印后
       加一层 pypdf 后处理——页脚叠 `N / 总页数`（Helvetica 标准字体，
       不嵌中文字体）、按 `render_html` 打印的 4px 白色锚点 `BKSEC<块号>Z`
       精确定位章节页并写 `/Outlines`（h1 一级 / h2 二级）、补齐标题与结果
       指纹等元数据。**Chromium 仍是唯一排版器**，pypdf 不改正文一个字。
       锚点丢失 / 书签为空 / pypdf 缺失一律抛 `PDFExportError`，界面保留
       Word/HTML/CSV，不交付"假归档版"；`navigation=False` 为显式降级对照。
       `verify_buckling_3d.py` + `verify_report_3d.py` 逐页对拍页码、书签标题与
       目标页顺序。—— 2026-11-09
- [x] **P3** 阶段二 A「暴露索长迭代过程量」：内核 `fem_3d_nl.hpp` 的两类外层
       迭代（影响矩阵 `J = M·D` 的 Newton 求下料 L0、Woodbury 低秩 Newton +
       回溯线搜索求制造线形 ΔX）原本只把每轮误差打到控制台，结果文件里只有
       4 个汇总标量。新增 `FEM-Eigen/cable_length_output_3d.hpp` 把同一份
       `IterationTrace3D` 写成 `[LENGTH]` 段（逐轮 `I` 行、逐索 `E` 行、完整
       `NJ`+`J`、`SENS` 诊断），**数值口径一字未改**；Python 侧
       `cable_length_3d.py` 唯一解析 → `SolveResult.cable_length` → 指标卡 /
       info 校核 / 逐轮表 / 逐索表 → 报告独立「索长迭代与成桥态几何闭合」章 +
       双轴收敛图 → 四出口同源。**口径**：`KIND=cable_length`（TENSION，
       判据是最大相对索力偏差）与 `KIND=erection_geometry`（COMPLETION，
       判据是 max|ΔX+u|，单位 m）控制误差单位不同、不能画同一根轴；
       `geomErr` 只是结果量，实测索力收敛到 3e-8 而弦长偏差稳定在 0.15 m，
       即「索力命中 ≠ 线形闭合」；STATIC / 悬索桥找形本无外层迭代，内核写
       ERROR 段、报告写明原因，不摆空表冒充「0 轮收敛」。过程量**不构成
       规范意义上的合格判定**。`verify_cable_length_3d.py` 58/58：手写段逐
       字段对拍 + 10 类故障注入 + 段分派不串段 + 独立 oracle（J 对角全负、
       误差单调下降、两段同源）+ 三模式实跑 + 四出口 PDF 读回。—— 2026-11-09
- [x] **P3** 阶段二 A 续「暴露内层共转列式 Newton 过程量」：上一轮只补了
       **外层**迭代，`solveModel3DNonlinear` 的荷载步 / 逐次 Newton 残差仍只
       打在 verbose 控制台。内核新增 `NewtonStep3D` / `NewtonTrace3D` 与
       `FEM-Eigen/newton_output_3d.hpp`，写 `[NEWTON]` 段（逐迭代 `S` 行：
       荷载步、步内迭代、λ、|R|、|du|、|Ftarget|、重建分解、本步收敛）；
       `cable_solver` 输出最终成桥态那一段，`example_3d_stage_nl` 每阶段
       各输出一段（`STAGE=<id>`）。Python 侧 `newton_3d.py` 唯一解析 →
       `SolveResult.newton`（bundle，支持多阶段）→ 指标卡 / info 校核 /
       逐荷载步表 / 逐迭代表 / 阶段汇总表 → 报告独立「内层 Newton 与共转
       列式求解」章 + 残差收敛图 → 四出口同源。**口径**：收敛判据是
       `|R| ≤ tolForce·max(|Ftarget|,1e-12)` **或** `|du| ≤ tolDisp·max(1,|u|)`，
       每个荷载步都要满足；换步时 |Ftarget| 变大、残差允许跳升，不是一根
       单调收敛曲线；规范没有 Newton 迭代轮数限值，不判合格。
       顺带核销 `TODO(P3-2b)`（影响矩阵复用同一次分解早已实现，只是注释
       过时），并对 `TODO(P3-3b)` 做了取证：实测 COMPLETION 六轮全走
       Newton 步、零次 FALLBACK，收敛比约 0.025，故未盲改成桥态数值路径，
       把完整敏感度的实现规格与验收 oracle 写进 `USER_MANUAL.md` §9.8。
       `verify_newton_3d.py` 52/52（离线 34 + live 18）。—— 2026-11-09
- [x] **P3** 阶段二 B「架构口径收口」：`example_3d_stage_nl.exe` 正式注册进
       `solver_3d.py` 的 `_registry()`（第四个键 `stage_nl`），`SolverSpec`
       加 `result_key` 让结果对象仍表现为 `grillage3d`、不破坏界面缓存与
       报告分支；`fem_eigen_stage_nl.solve_staged_result` 拆成两段式
       `run` / `adapt`，去掉 `model_doc.solve()` 的硬编码旁路（4 处）；
       `ui_3d.py` 的求解器名从注册表取，不再写死 exe 名。修正
       `example_cable_stayed_nl.py` 头部注释与实际非线性链路的矛盾，
       并给 `nl_steps` / `newton` / `max_iter` / `mint` 补界面参数入口
       （默认值下 `.dat` 一字不变）。`verify_stage_nl.py` 14/14、
       `verify_solver_3d.py` 67/67，两条链路的 `.dat` / 索力 / 位移 /
       梁端内力逐项一致。—— 2026-11-09
- [x] **P3** 阶段二 D「真正的带约束成桥目标索力优化」：内核新增
       `cable_opt_3d.hpp`，用已有 `Ld` / `solveMulti` / `beamEndForcesAt`
       组装弯矩影响矩阵，解带索力箱约束 + 逐塔 `ΣT·cos=0` 软约束的二次型
       （`MINMAXM` 用 IRLS、`MINENERGY` 用弯曲应变能），T\* 写回后仍走既有
       索长/几何闭合命中路径。`OPTIMIZE=1` 显式开启，默认全关、
       既有算例逐位不变。前端 `cable_opt_3d.py` 唯一解析 `[OPT]` 段 →
       `SolveResult.cable_opt` → 指标卡 / info 校核 / 逐轮表 / 逐索表 →
       报告独立「带约束成桥目标索力优化」章 → 四出口同源。
       **口径**：线性化弯矩目标、成桥态 `[GIRDEREND]` 实际 `max|My|`、
       无量纲归一化目标三者分列，禁止互相相减冒充改善量；
       `APPLIED=0`（守卫拦下）时 T\* 未写回、只是过程量；塔顶平衡是软约束
       且与 min max|M| 有实测权衡，未采纳 / 未收敛都不冒充通过。
       `verify_cable_opt_3d.py` 82/82。—— 2026-11-09
- [x] **P3** 阶段二 D 补「成桥体系守卫」：原示例 `MINENERGY+OPTBALANCE=0`
       数学上收敛（`NITER=196`、成桥态弯矩降 26.5 %），却把边跨索压到
       `TMIN`，索承担桥面恒载 99.31 % → 89.04 %、同跨相邻索力比
       1.08 → 31.98，计算书工程校核表出现两处不通过。内核在**写回 T\*
       之前**按与计算书同一口径预估三条体系判据（索承担恒载 > 90 %、
       支座不上拔、同跨相邻比 ≤ 1.5），不合格写
       `STATUS=system_check_rejected` / `APPLIED=0`、**不写回 T\***、
       `REJECT` 列原因码；成桥态求解后回填 `SYSCHECK_FINAL`
       （`APPLIED=0` 时属原方案）。新增 `SYSGUARD/SYSDECKMIN/
       SYSDECKMAX/SYSADJMAX`，默认开启，`SYSGUARD=0` 仅供诊断。
       前端新增体系守卫表与中文结论，`verify_cable_opt_3d.py` 119/119
       （离线 72 / live 47）；**当时**全套 32 脚本 1384 项断言、内核 ctest 7/7。
       实测原示例被拦下后工程校核表两处不通过消失，`MINMAXM+MINT=0.30`
       三条全过正常放行。—— 2026-11-10
- [x] **P3** 负弯矩区双向验算 + 非对称配筋（JTG 3362 §5.2.2/5.2.3、
       §5.3.4-4/5）：`CapacitySection` 加 `FaceSpec negative`（底板宽厚与顶板
       纵筋可单独登记）和 `Asp_given`（显式受压筋，可为 0=单筋）；
       `mirror_section_for_negative` 把截面上下翻转后复用 §5.2 公式；
       `check_capacity` 对正/负弯矩各算一次 Mu、取利用率大者控制，新增
       `capacity_faces_table` 两面留痕，未登记负弯矩面给「对称近似」告警；
       `eccentric_capacity` 支持非对称配筋，`reverse_failure_util` 按
       §5.3.4-4/5 补小偏心反向破坏；`grillage_3d` 加 `rebar_ratio_neg`
       单独配支点顶板纵筋。`result_3d._checks_capacity` 不再取 |My| 丢掉符号，
       压弯链也按两个弯矩方向取不利面。`verify_capacity.py` 104/104。
       **边界**：工形/箱形非对称配筋的反向破坏（含受压较小边翼缘项）
       未覆盖，结果里如实标注。—— 2026-11-08
- [x] **P3** 索承体系梁应力：`cable_solver` 新增 `[GIRDEREND]`（每端一行，两种桥型
       都输出），斜拉桥第一次有主梁内力；`result_3d._checks_strength_cable` 用
       `_strength_sections + section_strength` 做正应力/剪应力/折算应力，报告增
       「控制截面应力」表。`verify_section_strength.py` 59/59（含同端配对的手算对拍）。
       **口径**：成桥态恒载标准值 + 活载包络，按 JTG D60 系数组合（基本/频遇/准永久），
       正应力枚举 N×My 角点取最不利（包络法偏保守）；钢超限 error、混凝土 warn。
       —— 2026-11-01 组合接入
- [x] **P3** 索承体系梁内力图（`girder` 键）：把 `[GIRDEREND]` 的每端内力拼成
       纵向梁分段，画 My/Vz/N 三联（沿桥长）。**边界**：这是成桥态单一状态、
       **不是活载包络**（活载包络另见下一条目），图注写死；桥塔按几何筛除（同框会压平主梁）；
       两端连线即真弯矩图——分布荷载已节点化、单元内弯矩严格线性（实测 ΔM/Vz=−5 m）。
       `verify_report_3d.py` 91/91 —— 2026-10-31
- [x] **P3** 施工阶段调索（`*STAGE` 的 `TENSION=` / `L0=`）：内核在阶段内迭代命中目标
       索力（`ΔP = N目标 − N当前`，按索力状态而非参考几何算），跨阶段继承索力状态与
       按节点累积的位移；前端 `Stage3D.tensions/unstrained` → `.dat` → 结果解析 →
       两条校核（索无受压、末阶段索力 vs 设计目标）。`verify_stage_cable.py` 21/21。
       **边界**：线弹性调索；分批张拉时先张的索会被带跑（分两批实测 193.7%），内核输出
       `devDes` 量化而不静默，二次调索可拉回（实测 1e-15）—— 2026-10-31
- [x] **P3** 施工期索力全过程与包络：`SolveResult.stage_cable_summary()` 把逐阶段
       平铺压成"每根索一条过程"（峰值/谷值及阶段、`ratio`、`devRange`、`notYet`/`dropped`）；
       表「施工阶段索力全过程」+ 图「施工阶段索力过程」（线的起点 = 张拉阶段，不补零）+
       四条校核（全过程无受压、峰值 ≤ A·fpu/2.0、末阶段 vs 目标、全程峰值 vs 目标）。
       **口径**：索力可跨阶段取极值但不能累加；"被带成负值"的索峰值恰好等于目标
       （`ratio=1.00`），排序与高亮用 `devRange` 才抓得住；校核必须走全过程，只查末阶段
       会漏掉"中途压负、后来补调回来"。`verify_stage_cable.py` 45/45 —— 2026-11-01
- [x] **P3** 施工阶段预应力（`*STAGE` 的 `PRESTRESS=`，直线筋 + 曲线筋等效荷载法）：
       直线束翻译成两端轴压 `Pe` + 两端偏心弯矩 `Pe·e`（`Pe=P·loss`）；曲线筋再叠加
       两端锚固切线竖向力 `4Pe·S/L` + 跨内均布 `q=−8Pe·S/L²` 节点化。按增量法在张拉
       阶段施加；前端 `Stage3D.prestress`（`Prestress3D`）→ `.dat` → 结果解析
       （`stage_prestress`）→ 校核（有效预加力为正、阶段末合计）。
       **边界**：直线筋**不产生上拱**；上拱来自曲线筋（`S<0` → 跨中筋更低 → 向上
       均布力），闭式解 `−Pe·S·L²/(12EI)` 已锁，但依赖跨内单元细分（单元内弯矩仍
       线性）；应力判据（σ≤0.75fpk）没做——缺束面积 `Ap` 输入，不下假判据。
       `verify_stage_prestress.py` 8/8 —— 2026-10-31（曲线筋 2026-11-01）
- [x] **P3** 索承体系活载梁内力包络（`girder_live` 键）：`cable_solver` 新增
       `[GIRDER_LIVE]`（N/My/Vz 包络），影响线在**成桥态切线刚度**上算（张紧索切线
       刚度远大于弹性刚度，不能用线弹性装配），恒载由非线性精确算入、活载增量用
       切线刚度求位移 + 线性弹性刚度提取梁端内力（P-Δ 一阶略去）。前端显式
       `*LANE_3D` 优先、空则自动识别主梁；活载包络三联图（填充带 + 灰虚线恒载对照）。
       **边界**：横向布载用横向分布系数法（车道数 × 多车道横向折减 × 偏载增大，
       默认 3×0.78×1.15=2.691，偏载系数为经验值，严格做法需梁格横向影响面）。
       汽车冲击按 JTG D60 计入（成桥态切线刚度求竖向一阶弯曲基频 f1→μ，活载放大
       1+μ）。
       组合应力验算已接入（基本/频遇/准永久，正应力枚举 N×My 角点取最不利、
       包络法偏保守）。
       `verify_report_3d.py` 92/92、`verify_section_strength.py` 59/59 —— 2026-11-01
- [x] **P3** 大跨钢箱拱桥施工（`arch_3d`）：`arch_3d.py` 参数化建造器，下承式单肋平面
       模型（拱轴线二次抛物线、无铰拱拱脚固结、塔顶锚点简化为固定边界），施工序列
       18 阶段：拱脚段 → 对称吊装 + 斜拉扣索张拉（`TENSION=` 目标 = 段自重 / 竖向方向
       余弦，截断到 0.7·A·fpu）→ 拱顶合拢 → 拆扣索（`DEACTIVE`）→ 吊杆主梁 → 二期铺装。
       自然语言识别：`arch_3d` 关键字（拱肋/分段吊装/扣索/合拢）先于「斜拉」判（
       「斜拉扣索」是拱肋吊装的临时扣索、不是斜拉桥）；`model_doc` 加 `arch_3d` kind、
       `units_guard` 登记单位阈值、`result_3d._checks_stage_cable` 识别被 `DEACTIVE` 的
       临时索（「末阶段 vs 目标」与「受压」降级为提示——合拢后卸载到松弛是正常施工物理）。
       `verify_arch_3d.py` 21/21、`example_arch_500m_nl.py` 端到端 —— 2026-11-04
- [x] **P3.5** 自然语言输入文件：三个算例（悬索/斜拉/拱）的描述统一落到 `examples/*.txt`
      （唯一真源），`run_nl.py` 作命令行统一入口（`--list` / 跑全部 / 跑单个），三个
      `example_*_nl.py` 的 `DESC` 改为从 `.txt` 读 —— 2026-11-05
- [x] **第五类工程性老坑 ①②③**：① 2D `NONLINEAR` 端部释放（静态凝聚按完整 6 自由度投影 + 一阶几何刚度；顺带修 `condenseBeamGlobal()` 只散射 nf 个自由度的同源错位，无释放路径逐位不变）；② 2D 逐跨施工张拉入口；③ AppTest 环境性超时守卫。逐跨张拉：`beam_bridge` 勾选「逐跨施工」后多出**逐跨张拉力 / 钢束偏心 / 总损失系数**三个控件，每阶段写一条 `*STAGE_PRESTRESS`；内核 `EQUIV` 补「梁组两端 `dof1` 都自由 → 自平衡轴力对 `+Pe/-Pe`」分支，连续梁中间跨终于能张拉，外围结构不背附加轴力。默认张拉力 0，既有 `.dat` 逐位不变；`loss` 是总损失系数，不是 JTG 3362 分项损失，也不做 TENDON 筋-混凝土协同。③ 的超时阈值可用 `BRIDGESTUDIO_APP_TIMEOUT` 配置，只对明确的墙钟超时单次重试并给诊断，真实功能异常原样抛出、断言一条不放宽。`verify_stage_tension_2d.py` 27/27（live 三跨成桥态轴力精确 = −P·loss）、`test_2d` 129/129、`ctest` 7/7。—— 2026-11-10
- [x] **P2 真缺口收口：3D 分项预应力损失**：内核 2D/3D 共用
      `parsePrestressLossLine()` 与 `computePrestressLosses()`；3D
      `resolvePrestressLosses3D()` 把 `σpe/σcon` 写回 `loss`，`LOSSREF` 与
      `LOSS` 互斥，引用缺失、有效比越界、未解析就求解全部硬报错。
      `example_3d_grillage` 新增 `stage prestress loss` 段（仅 LOSSREF
      路径有，12 位有效数字；`stage prestress force` 段逐位不变）。
      BridgeStudio 在 `fem_eigen_3d.sections` 登记新段防串段，新增
      `PrestressLoss3D` 契约、`prestress_loss_table` 明细表、两条同源校核
      与报告专章；`ps_beam` 界面用一行 JSON 表达 22 个规范参数，留空即
      回到原 `loss` 路径。`test_3d` 88 → 115/115（[27] 27 项）、
      `verify_stage_prestress.py` 64 → 88/88（新增 24 项）、`ctest` 7/7、
      `dat_byte_regression` 37/37 无需刷新基线。—— 2026-11-10
- [x] **P2 真缺口收口：3D 梁格逐跨施工张拉**：内核 3D 的
      `*STAGE ... PRESTRESS=`（等效荷载法）、`stage prestress force` 段与
      结果校核本来就齐，缺的是建造器不生成束、界面没有控件。现
      `grillage_3d.build_box_grillage_3d()` 增 `stage_tension_kN/e/loss/s`，
      逐跨每阶段给每条纵梁线各挂一束首尾相接的开链，**全宽张拉力按纵梁线
      均分**（每束 P=P_total/n_lines，全截面轴压合计仍为 P·loss）；
      `ps_beam` 的 `LOSSREF` 分项损失路径不变。界面勾选「逐跨施工」后多
      四个控件、就地写明口径；`ModelDoc.to_dat()` 顺带改为按维度分流
      （3D ps_beam 原先会掉进 2D `spec_to_dat` 并抛 `AttributeError`）。
      结果层新增 `stage_prestress_table`、报告「施工阶段预应力」专章与
      四出口同源；默认张拉力 0 时 `.dat` 逐位不变。
      `verify_stage_tension_3d.py` **84/84**（live 无外荷载时每条纵梁成桥态
      轴力精确 = −P·loss，loss / e / s 各自对拍；编号容量放开后另加
      12 格默认 `.dat` 黄金哈希与 wide 号段 live 闭式解断言）—— 2026-11-10
- [x] **P1 组合体系：先定规格 + 显式拒绝，不静默降级**：内核只有
      `grillage3d / cable_stayed / suspension / stage_nl` 4 键，`detect_kind()`
      在斜拉/悬索间二选一，**没有协作体系成桥态找形**；Python 侧硬拼模型
      会给出收敛但力学错误的结果。新增 `组合体系接入规格.md`（内核/Python
      两阶段规格、编号段登记、验收断言），`ModelDoc.from_text()` 识别
      「斜拉-悬索协作 / 梁拱组合」写 `combo_system` 哨兵，`validate()` 与
      `solve()` 用同源中文文案拒绝。`verify_combo_system.py` **86/86**
      锁住拒绝路径、正常语料不误伤、注册表仍是 4 键、12 格默认 `.dat`
      逐位不变。契约 §7 `B2` 仍如实标「部分」—— 2026-11-10
      **2026-11-18 阶段二**：`combo_3d.py` 落地，§3.7 口径参数（悬索段占比 /
      边跨比 / 塔高比 / 索面数 / 分界节点）入库，斜拉-悬索协作走第 5 键
      `combo` 完成协作成桥态找形（`r_tower` 命中），第 43 项 CTest 36/36。
- [x] **P1 全部建造器切换紧凑分块编号，默认 `.dat` 哈希已刷新**：唯一分配入口
      `block_numbering.BlockNumbering.allocate()`；节点与单元各自按组件组顺序
      分配，首组从 1 起，后续组数量 ≥50 按百位 +1 起、<50 按十位 +1 起，组内
      连续（规则与组顺序见 `X20_接入约定.md` §5.1/§5.2）。阶段激活与张拉链按
      元素元数据查表，不再从单元号反解。12 格默认 `.dat` 的 sha256 黄金哈希
      已在 `verify_stage_tension_3d.py::DEFAULT_DAT_SHA` 按新字节刷新；
      wide 的唯一性/阶段覆盖/张拉链/live `N = −P·loss/n_lines` 全绿。**只改编号
      标签、不改力学输出行，`dat_byte_regression` 37/37 基线不受影响**；能力矩阵
      §4 缺口由 5 条减为 4 条并留闭环记录 —— 2026-11-18
- [x] **P4 前半：3D 活载包络结构云图**（纯展示层，零内核改动、零 `.dat` 改动）。
      新增 `envelope_3d.py` 作两套内核口径的唯一真源：线性梁格读
      `live_beam`（My/Vz，`live beam envelope`），索承体系读 `girder_live`
      （N/My/Vz，`[GIRDER_LIVE]` 成桥态切线刚度影响线）；`view_3d.fields()`
      按**实际有量的分量**出 `live_*` 着色场（界面可旋转、悬停给两端 min/max），
      `report_3d` 新增「3D 包络视图」章出同场景轴测云图 + 填充带 + 峰值表，
      `result_3d.tables()` 出逐单元 · 逐端明细表。`status()` 五种分流
      （ok / 全零段 / 未定义车道 / 定义了车道却缺段 / min>max）都**章节照出、
      不出图不出表**，不补零、不静默兜底。图注、表注、章节说明统一写明
      「**不是规范全工况最不利包络**（未枚举温度/沉降/风/人群与多可变作用组合）、
      施工阶段过程量不相加、缺分量不补零」。`verify_envelope_3d.py` 守卫
      （离线口径 + live 两类模型云图/报告 + 不静默兜底 + 12 格默认 `.dat`
      黄金哈希逐位不变）。能力矩阵 §4.3 收窄为「MIDAS 数值对拍未做」，
      §2 增加该能力行 —— 2026-11-10
- [ ] **P4** 成果层：**3D 包络视图已闭环**（结构云图 / 沿桥长填充带 / 峰值表 / 逐端明细表，见下条）；**MIDAS 2D/3D 线弹性静力数值对拍已闭环**——2D 10/10、3121 项，3D 10/10、3198 项，均 0 失败，见 `cases/midas_validation_report.md`；施工/非线性/自定义单元仍未逐项对拍。Word/DOCX 与 PDF 计算书已支持，含承载力逐项复核章。两条边界的逐条说明见 `使用说明.md` 第十一章。

### 2D 模态明细（`BASIS=xy`，第九次）

FE 2D 内核本来就算出了全阶振型与一致质量矩阵，只是 `example_modal.exe`
只写频率 / λ / μ。第九次由 `modal_output_2d.hpp::formatModalSection2D`
把同一份结果写成 opt-in 的 `[MODAL2D]` 段：`--modal-detail` 才追加，
不加开关时 `.modal.txt` 与默认 `.dat` 逐字节不变、回归黄金基线不刷新。
`modal_2d.py::parse_modal_detail` 只解析，出「周期 / 参与质量」与
「节点振型（全阶）」两张表，同步进 `write_2d_html` / 四出口 `Report` /
界面 ⑥；CLI `solve_2d(modal=True, modal_detail=True)` 与界面第二层开关
都是 opt-in 默认关闭。`verify_modal_detail_2d.py` 守卫 FE 源码契约、
12 类负例、零污染、12 格黄金哈希与四出口同源。**用户拍板的方向口径**：
2D 每节点 3 dof（水平 u / 竖向 v / 转角 θz），没有出平面自由度，
Z 向参与质量**不存在（不是 0，不补零）**，θz 只作振型展示；
`T=1/f` 由内核写出，Python 不得现算。参与质量是模态截断判据，
不是规范合格判定。

### 2D 分项预应力损失明细（`[PRESTRESSLOSS2D]`，第十次）

FE 的 `prestress_loss.hpp::computePrestressLosses` 六项公式 2D / 3D 同源，
但 2D 入口原先只取 `effectivePrestressRatio` 一个标量，六项算完当场丢弃。
第十次（用户授权破例改 FE 内核）**不新算力学**：`loss` 行一字不动，另取
一份同源明细，由 `prestress_loss_output_2d.hpp` 写成 opt-in 的
`[PRESTRESSLOSS2D]` 段（`BASIS=2d_global`、`P<id> SIGMA_CON= SL1=..SL6=
SPE= RATIO=`，12 位有效数字、单位 Pa，字段与 3D `stage prestress loss`
同源）。`example_mixed.exe <dat> --loss-detail` 写 `<stem>.loss.txt`；
`--loss-detail-only` **只取明细、不求解、不写 `.result`**，避让
`example_stage.exe` 施工阶段主路径。默认 `.result` / 控制台 / 12 格默认
`.dat` 逐位不变，FE 回归黄金基线不刷新；只收录 `LOSSREF` 束，缺束写
`ERROR=no_lossref_prestress` 不摆空表。**2D 没有阶段维度**：不设 `STAGE`
占位、不造阶段号，`P<id>` 是输入行首显式束号，不等于 3D 的阶段分项损失。
BS 侧 `bridge_spec.py` 补 22 键 `*PRESTRESS_LOSS` 表与非阶段
`*PRESTRESS ... LOSSREF=` 束（显式挂 `BridgeSpec`，不进 `DEFAULTS` /
`FIELDS`）、`prestress_loss_2d.py` 唯一口径层只解析不现算不补零；
`solve_2d(loss_detail=True)` / `ModelDoc.solve(loss_2d_detail=True)` /
界面第二层开关 `loss2ddetail_opt` 双层 opt-in 默认全关，HTML 与四出口
`Report` 用同一张表。`verify_prestress_loss_2d.py` 守卫 FE 源码契约、
独立闭式解、12 类负例、默认 HTML 零污染、12 格黄金哈希与四出口同源。
矩阵该格 `2D=P` 不是 `Y`；**B2 剩余 2 项**（三层迭代过程量 / 被 X20
契约锁死的多格式导出与 `.mct` 反向导入）继续写「没有」。

### 2D 内层 Newton 逐迭代过程量（`[NEWTON2D]`，第十一次）

只读调研先纠偏：2D 内核全文无 `[OPT]` / `[LENGTH]` / `[NEWTON]` 三个段头，
也没有 `std::cout` 过程量打印（「只打控制台」是 3D CHANGELOG 历史描述被
误套）。2D 有方案C 几何非线性 Newton-Raphson，但逐迭代的 `dU` / `alpha` /
`lamTarget` / `Fint` / `Fext` 全是局部变量用完即丢。**第十一次只闭环内层
Newton 一层**：FE `fem_2d.hpp` 新增 `NewtonStep2D` / `NewtonTrace2D` 挂进
`ModelResult`，`fem_2d.cpp` 循环里只 `push_back` 留痕，残差判据 / 位移
增量判据 / 线搜索 / 收敛与荷载步细分**一字未改**；
`newton_output_2d.hpp` 写 opt-in 的 `[NEWTON2D]` 段
（`BASIS=2d_global`、头部 10 键、逐迭代 `S` 行、`setprecision(10)` 与 3D
`[NEWTON]` 同源）。字段按 2D 事实取舍：直接求解故**不写 `REFACT`**，
只有一个 tol 故**写 `TOL` 不拆 `TOLF`/`TOLD`**，没有阶段维度故**不设
阶段占位**；`|du|=0` 是「残差已达标、本步未解增量」的事实值，不是补零。
`example_mixed.exe <dat> --newton-detail` 把段写进 `<stem>.newton.txt`；
`--newton-detail-only` 求解后只写明细、不写 `.result`（过程量必须求解后
才有，与 `--loss-detail-only` 的「不求解」不同），避让施工阶段主路径。
默认 `.result` / 控制台 / 12 格默认 `.dat` 逐位不变，FE 黄金基线不刷新；
线性模型写 `ERROR=no_newton_solution`，不摆空表。BS 侧 `newton_2d.py`
唯一口径层只解析、不重算 `K·ΔU=R`、不补零；`solve_2d(newton_detail=True)`
/ `ModelDoc.solve(newton_2d_detail=True)` / 界面 `newton2ddetail_opt`
双层 opt-in 默认全关且只对显式 `*ANALYSIS TYPE=NONLINEAR` 生效，HTML 与
四出口 `Report` 用同两张表。`verify_newton_2d.py` 守卫 FE 源码契约、
端到端 oracle、20 类负例、默认 HTML 零污染、12 格黄金哈希与四出口同源。
矩阵该格 `2D=P` 不是 `Y`；**第十三次已按 opt-in 首次真正新造 2D 力学、
接通 `[LENGTH2D]` 平面索长闭合一层（该格 `N→P`、仍 `P` 不 `Y`）；第十四次
起 `[OPT2D]` 2D 平面索力优化已按 opt-in 新造接入**（该格 `N→P`、仍 `P` 不
`Y`），只 MINMAXM + 显式索力箱，3D 的 SYSGUARD / MINENERGY / `J=M·D`
影响矩阵在 2D 仍没有、不等于 3D `[OPT]`；2D 版不等于
3D 的垂度 / Ernst / 共转成桥态 / 闭式影响矩阵，本项不等于 3D 三层迭代
已移植。过程量只说明数值如何收敛，不是规范合格判定。

## 质量保障闭环（铁律）

1. 改完任何 `.py` 必须重跑全部 verify 脚本再提交（当前根目录 75 个 +
   `cases/` 17 个 verify 脚本全绿，清单以 `ls verify_*.py cases/verify_*.py`
   为准；带汇总输出的脚本合计断言数随新增滚动增长，
   `verify_capability_matrix.py` 328/328、`verify_b_class_spec.py` 234/234、
   `verify_report_2d.py` 150/150、`verify_combo_cooperative.py`、
   `verify_discrete_*.py`（cases/ 下 7 组）等逐脚本计数见
   `开发使用手册.md` §11 与 `cases/ENGINEERING_STATUS.md`，内核侧另有
   `ctest` 50/50 与 `dat_byte_regression` 黄金基线）。
2. 任何数值新功能必须先有理论解或交叉校验（anastruct / MIDAS / 黄金基线）。
3. 内核目录只在 `fem_eigen_export.py` 一处探测，其他模块一律复用。
4. **ANSYS 算例归档回归守卫（独立于上面的 verify 脚本，不计入其统计）**：
   `python cases/run_all.py check` 只读扫描 43 个算例目录 /
   45 份校核报告，核对判定为 PASS 且关键产物数量不低于冻结值，输出
   `45/45 通过` 并写 `cases/_regression_summary.txt`；`--strict-hash` 追加
   报告字节级指纹校验，`--json` 供 CI 消费。基线在
   `cases/.regression/golden.csv`，只有确认结果变更合理后才用
   `run_all.py freeze` 显式刷新。真正重跑求解器走 `run_all.py run`
   （默认不执行，且会覆盖现有报告）。登记 19 个驱动脚本的归属与
   CB3D20 跳空原因见 `run_all.py list`。
5. **独立解析锚点（破解「同源共犯」，与上一条正交）**：
   `python cases/verify_analytic_anchors.py` 用 `cases/analytic_anchors.py`
   的纯闭式解（不 import BridgeSpec / FEM-Eigen，不读任何算例配置）直接
   校验 CB01~CB05 与 NL01/NL03/NL04/NL05/NL06 的 ANSYS 反力 / 挠度 / 支座弯矩 / 弹簧力，
   **50/50 通过**（NL03/NL04 为阶段 J，NL05 非等跨支座 / NL06 局部 UDL 为阶段 N 新增）。
   `run_all.py check` 只能证明「双求解器 + 同源导出」自洽，本守卫能发现
   `.dat` 与 `.inp` 同时写错这一类共同失效。3D 的 EB-vs-BEAM188 差异
   边界见 `cases/BEAM188_BOUNDARY.md`（未跑过的 L/h 扫描表不虚构）。
6. **工程化接入状态如实登记**：`cases/ENGINEERING_STATUS.md` 区分「组件存在 /
   环节打通 / 自动编排」三层。`verify_nl_to_cases.py` 16/16 实证自然语言 → 建模
   参数；`nl_to_bridge.py` + `cases/run_nl_cases.py` NL01 打通「自然语言 →
   FEM/ANSYS → 对比」等跨工况端到端；`cases/run_lane_cases.py` NL02 打通
   「自然语言 → JTG D60 车道 → 影响线包络 S_Q → 三组合」（B\* 档：无 ANSYS
   车道通道）；`verify_lane_load.py` 20/20 守卫车道词识别 / Lane2D 映射 /
   qk-Pk-μ 规范参数 / 真实组合消费。**已做 2D 10 + 3D 10 算例**：非同源 MIDAS 对拍（见 `cases/midas_validation_report.md`）；
   **仍未做**：承载力验算（opt-in）。历次改动未改内核，能力矩阵
   P/N 项（Timoshenko、B5、σl2 沿程分布等）一律不升格。
7. **回归可信度三层（第 4 条的补丁）**：第 4 条的 `check` 只读归档指纹，
   证明不了「归档生成后内核改动仍能复现」（归档 11-13~15，内核 11-19 又有提交）。
   新增：① `python cases/source_fingerprint.py --freeze/--compare` 对 240 个源码
   文件（FEM 内核 + Studio + 驱动）做 sha256 指纹，`check` 增源码状态行，
   `--require-fresh-source` 令 STALE 计入失败；② `python cases/recompute.py
   --case all` 备份归档 → 当前内核真跑 → 结果数值按 rtol=1e-6 比对（非字节）
   → 始终恢复归档，证明当前内核能复现（实测 11/11 个 2D 算例一致：CB01~CB05 + NL01~NL06，归档 SHA 不变）；
   ③ `.github/workflows/guards.yml` CI 跑编译/check/严格指纹/独立锚点/nl+lane
   守卫/源码陈旧报告。**CI 明确不跑 ANSYS 端到端与 recompute**（无 Windows
   许可/exe），由本机 recompute 补位。口径：STALE ≠ 归档错误，触发本机复算，
   一致后才重新 freeze。详见 `cases/ENGINEERING_STATUS.md` §1b。
8. **计算书与校核报告合流（阶段 I 起，随算例扩档滚动增长）**：`python cases/merge_calcbook.py --all`
   把 golden.csv 的冻结报告转成独立 `*_calcbook.html`（当前 45 份，A/B/B\*/C
   四档），
   **每章标注档位口径**、原文逐字搬运、附冻结 SHA 与判定行清单；只读归档、
   不重算力学、不改 golden（报告 SHA 前后不变）。档位映射 `TIER_MAP` 显式登记，
   新增算例未登记会硬报错。`python cases/verify_calcbook.py` **238/238** 校验
   档位全覆盖 / 原文完整 / 判定行无遗漏 / 低档误读警示 / 报告 SHA 未变；
   CI 加两步（守卫 + 重生成后 git 无差异）。合流计算书不在 golden 指纹内、
   不被 `run_all.py` 当校核报告；力学图表计算书仍走 `report_2d/3d` 四出口。
   详见 `cases/INDEX.md` §1 与 `cases/ENGINEERING_STATUS.md`。
9. **映射层剩余工况（阶段 J / N）**：`verify_nl_to_cases.py` 16/16 校验多集中力逐条
   定位、混合支座语义与非等跨 / 局部 UDL 正向落地。NL03（两跨跨中各100kN，修复
   `extract_loads` 的全局串位 bug）、NL04（一端固支一端铰支，2D 竖向弯曲下 fixed
   退化为 pinned）为阶段 J；NL05（15+25 非等跨支座）/ NL06（仅首跨 UDL）为阶段 N，
   三弯矩闭式解直打 CSV。均 FEM + ANSYS 对拍 PASS（锚点守卫 50/50）。
   原「降级 note」仅作解析失败时的兜底，不再是当前状态。回归基线已扩至 **45/45**。

### B 类后续项的口径文档

2D 模态 / 线性屈曲已按内核事实接通（opt-in，见 `能力边界矩阵.md` §2 备注）；
B2 的「截面应力」半部随后按 `P` 口径接入（`strength_2d.py`，承载力当时显式拒绝；第十二次另由 opt-in `RebarSpec2D` 接通 Mu / Vu 半部，见下文），
第十次由 FE opt-in 补 `[PRESTRESSLOSS2D]` 段闭环「2D 分项预应力损失
明细」后曾 **B2 剩余 2 项**；第十一次只闭环三层迭代中的内层 Newton 一层
（`[NEWTON2D]`，该格 `2D=P`），当时 `[LENGTH]` / `[OPT]` 两层 2D 内核
没有对应力学、两格仍标 `N`；第十三次首次真正新造 2D 力学、按 opt-in
接通 `[LENGTH2D]` 平面索长闭合一层（该格 `N→P`、仍 `P` 不 `Y`），
第十三次收官时 `[OPT]` 仍标 `N`、**B2 剩余 2 项**（内容曾再收窄为
「`[OPT]` 一层力学 + 多格式导出 / `.mct` 反向导入」）；**第十四次起
`[OPT2D]` 2D 平面索力优化按 opt-in 首次新造第二层力学接通**（该格
`N→P`、仍 `P` 不 `Y`），§4.2 现为 **0 个 `2D=N` + 9 个 `2D=P`**、
**B2 剩余 0 项**——第十五次 B2「2D 平行导出 / 导入链」的多格式导出 / `.mct` 反向导入已按 B 档平行链接通（两格 `N→P`、仍 `P` 不 `Y`），B2 逐次接入全部收口；
B2 已收口的这两格（`P ≠ Y` 的如实边界、见下文新增节）与组合体系（B1，用户本轮暂缓）、
B3 非线性稳定全过程、B4 预应力损失两处规范口径、B5 无应力曲率的
**现状、两阶段规格与验收断言**统一写在
`B类后续项接入规格.md`，由 `verify_b_class_spec.py` 纯离线守卫。这些项目里
B3 已于 2026-11-14 第十七次按 `STABILITY=1` opt-in 接入主链路球面弧长法
（`[STABILITY]` 段 + 解析锚点 + 第 20 项 CTest，默认全关、**仍 `P` 不 `Y`**，
边界见 `B类后续项接入规格.md` §2.5）；**2026-11-14 第十八次（N 阶段）**
另由 `frame_probe.exe` 完成 CB3D19 共转 CR 梁刚接框架后屈曲全过程
与 ANSYS `BEAM188 + ARCLEN` 的**独立探针层**对标（第 21 项 CTest、
12513 项黄金值、三套线性刚度锚点），`fem_3d_nl.hpp` /
`stability_path_3d.hpp` / `cable_solver.cpp` 零改动，故 B3 在**第十八次
收官时**继续 `P ≠ Y`、不等于成桥态闭环已具备全过程稳定分析；
**2026-11-15 第十九次（a 阶段 ①）** 新增 `STABASIS=COMPLETION` 与
`*STABILITY_LOAD`，把平衡路径起点换成成桥态收敛位移 `u0` + 恒定荷载
`F0`（`R = F0 + λ·Finc − Fint(u)`），`[STABILITY] BASIS=completion_state`
挂在主链路结果文件 `[END]` 前；第 22 项 CTest 用 V 形双索单自由度
体系的独立闭式 `λ(v)` 逐点对拍 `MODE=STATIC` / `TENSION` 两种成桥态
闭环。**B3 仍 `P` 不 `Y`**：① 只有 FEM 自洽与解析锚点，真实桥梁
ANSYS 两段对标属 ②、B3 推 `Y` 属 ③，验收表见 `B类后续项接入规格.md`
§2.6；**2026-11-15 第十九次 ②** 已交付 CB3D21 真实双塔三跨斜拉桥
与 ANSYS 两段求解逐子步对标（`ansys_bridge_completion.py` /
`cases/run_cases_completion.py` / 第 23 项 CTest，2392 项黄金值、
28 子步 `worst|ΔUZ|=1.85e-5 m`、`--live-ansys max|d|≤1e-11`），
同一份设计线形 + 16 根索 `L0` + `INISTATE eps` 同源，
`RES0` 与 `[NEWTON] RESLAST` 同量级；② 完成**仍 `P` 不 `Y`**
（路径单调硬化无极限点、`MODE=COMPLETION` 起点不同源缺陷未修、
施工阶段链路未接入，③ 才推 `Y`，见规格 §2.5 / §2.6）；
**2026-11-15 第十九次 ③a** 已修 `MODE=COMPLETION` 起点不同源缺陷
（`basisModel` 回传同源模型，CB3D10 `RES0/|F0|` 由 `1.06` 降到
`2.502e-9`，第 24 项 CTest）、核对 CB3D13 施工阶段五段与
`[STABILITY]` **并列输出互不污染**、并补 CB3D22 真实斜拉桥
**越过极值点 / 下降段**算例（FEM `λ_max=1.624941`、
下降段 207 步 vs ANSYS 两段 `ARCLEN λ_max=1.622748`，
第 25 项 CTest）；干净构建全量 `ctest` 25/25。
**③a 完成仍 `P` 不 `Y`**：§2.5 的分支屈曲 / 初始缺陷 /
材料非线性 / 施工阶段中间态稳定等边界未收口，见规格 §2.5 / §2.6；
**2026-11-15 第二十次 ③b** 按「按建议做」继续 §2.5 收口，
把施工阶段中间态从「完全未覆盖」推进为「主链路有 opt-in
研究构型算例」：`fem_3d_nl.hpp::NLStageResult3D` 回传同源
`Model3D model`，`cable_solver.cpp` 新增 `STABASIS=STAGE` +
`STAGEID=<id>` 独立 opt-in（`BASIS=stage_state`、`[STAGES]` /
`STAGE=` 留痕、未知阶段 `ERROR=stage_not_found` 不降级）；
`ansys_stage_stability.py` / `cases/run_cases_stage_state.py`
同源导出 CB3D23（4 节点 3 杆 `TRUSS` 浅拱、3 阶段取阶段 2），
`STAGE=2 NELEM=3 NDOF=12`、`RES0/|F0|=6.34e-13`、
FEM `NPOINT=134` / `λ_end=2.57577583`、两个 ANSYS job 0 error、
按 `|ΔUY|` 插值 λ `worst|Δλ|≈0.0051`；第 26 项 CTest
214 项检查。第二十次 Riks 闭环新增第 27 项
`riks_stage_stability_3d_benchmark`（63 项守卫、3109 checks）：
`PATHMETHOD=RIKS` 仅 STAGE 起点 opt-in（Wempner–Riks 正交轨迹），
闭式逐点 `4.6e-14`、双方法交叉 `1.47e-4`，与 ANSYS `ARCLEN`
不同源。干净构建 `ctest` **27/27**、
`run_tests.ps1 -BuildDir _d_build` `ALL TESTS PASSED`。
**仍 `P` 不 `Y`**：`STAGE` / `RIKS` 都是独立 opt-in、算例是研究构型
不是真实桥梁施工阶段，位移控制 / 线搜索、分支屈曲、初始缺陷、
材料非线性、动力 snap-through 仍未闭环，见规格 §2.5 / §2.6；
B4 / B5 仍**只立规格、未实现力学**；
B2 的 `[LENGTH2D]` 一层自第十三次
起、2D 平面索力优化 `[OPT2D]` 一层自第十四次起已按 opt-in 真正新造 2D
力学接通（两格都 `N→P`、仍 `P` 不 `Y`），`[OPT2D]` 只 MINMAXM + 显式
索力箱、不等于 3D `[OPT]`；未实现期 `[BUCKLING] ERROR=nonlinear_state_not_supported`
与「σl2 只按直线筋 / εcs·φ 需查表输入」等如实边界一律保留，不虚报能力。

**2026-11-16 第二十二次收口：B3 由 `P` 推 `Y`**（任务 #165）。§2.6 三阶段全部走完：①/② 成桥态起点同源 + CB3D21 真实斜拉桥 ANSYS 两段对标（第 22/23 项 CTest）、③a/③b 施工阶段中间态 opt-in（CB3D23 / 第 24—27 项 CTest）、第二十一次补齐 §2.5 五项力学（① 位移控制 / 线搜索 25/25、② 初始缺陷 35/35、③ 材料非线性 491/491、④ 分岔切换 42/42、⑤ 动力 snap-through 88/88，第 28—32 项 CTest）。干净构建全量回归 `ctest` **32/32**、`run_tests.ps1 -BuildDir _d_build` `ALL TESTS PASSED`。能力矩阵「非线性稳定全过程」3D 格由 `P` 改 `Y`，三守卫同步全绿。**`Y` 的边界**：全部能力 opt-in 默认关闭、`STABILITY=0` 既有输出逐位不变；五项力学多在 `snap_probe` / `mat_nl_probe` / `dyn_probe` 独立探针层、不进 `cable_solver` 默认求解链；与 ANSYS 瞬态 / 动力不同源，λ 不是 JTG 稳定安全系数；B4 / B5、四出口内容补齐、MIDAS 数值对拍、B2 各格 `P ≠ Y` 均不受影响。逐项实测见 `B类后续项接入规格.md` §6 第二十二次记录。

**2026-11-16 第二十三次：B4 σl2 附录 G 反摩擦 opt-in 收口（任务 #167–#170）**。用户「同意建议的顺序」后按 σl2 → σl6 → B5 推进，本轮仅 σl2：FE 内核 `prestress_loss.hpp` 增 opt-in `L2ANTI` / `L2REPX`（默认 `0/0`），`L2ANTI=1` 按附录 G、`x=0` 张拉端峰值代表值计算（`lf≤l` / `lf>l` 两支闭式，缺参与非 x=0 代表值显式拒绝）；2D 明细段仅在启用时追加 `LF=` / `DSL2D=` / `DSL2PEAK=` / `BRANCH=`；BS 侧 22 键扩到 24 键且默认两键不写、12 格 `.dat` 哈希不变。新增第 33 项 CTest `prestress_loss_anti_2d_benchmark`（117/117 checks：独立闭式 oracle、两支交叉 / `lf=l` 连续、两个负例、默认逐位零污染、2D/3D 同参同值；3D 只读探针 `loss_probe_3d.exe` 不自带力学）。守卫 `verify_prestress_loss_2d.py` 219/219、`verify_b_class_spec.py` 211/211。**边界**：只给代表截面峰值、不输出 `σl2(x)` 沿程分布；σl6 仍需用户录入规范表值、不按龄期自动发展；不跑 ANSYS、B4 整项与能力矩阵均不推 `Y`。`lf>l` 分支 σl5 可能为负（JTG 6.2.6-1 数学行为）已如实登记。上文「σl2 只按直线筋」是历史边界文字，保留不删；默认路径仍逐位不变。

**2026-11-16 第二十三次：B4 σl6 附录 C 显式表值 opt-in 收口（任务 #172–#176）**。用户「同意建议的顺序」后按 σl2 → σl6 → B5 推进，本轮仅 σl6，沿用 opt-in 默认零污染：FE 内核 `prestress_loss.hpp` 增 opt-in `C2D` / `C_SKIP`（默认 `0/0`）与 7 个附录 C 表值键 `EPS0` / `PHI0` / `C_RH` / `C_H` / `C_T0` / `C_TS` / `C_T`；默认 ECS/PHI 直给路径逐位不变，`C_SKIP=1` 显式不参与（`C_SOURCE=2`），`C2D=1` 按表 C.1.2 / C.2.2 用户核对表值 + 解析发展公式（βs/βH/βc，RH 取区间代表值 55/80）算 εcs/φ，**不查表、不调用 `code_loads.hpp` 拟合值兜底**，缺任一表值 / RH 越界 / 龄期倒挂 / 两开关冲突均显式拒绝。2D 明细段与 3D `loss_probe_3d.exe` 仅在启用时追加 `C_SOURCE=` / `ECS_DEV=` / `PHI_DEV=` / `BETAS=` / `BETAS0=` / `BETAC=` / `BETAH=` / `RHREP=`。新增第 34 项 CTest `prestress_loss_creep_2d_benchmark`（142/142 checks：独立闭式 oracle、βH 两区间切换、φ=φ0·βc / εcs=εcs0(βs−βs0) 交叉、四负例、默认零污染、C_SKIP 区分、2D/3D 同参同值；σl6≈45.4MPa 与规范算例书吻合）。**边界**：表值由用户录入、程序不查表不拟合；只给代表截面标量、不输出沿程分布；不跑 ANSYS、B4 整项与能力矩阵均不推 `Y`。上文「σl6 需用户录入、不按龄期自动发展」是 σl2 阶段历史边界文字，保留不删；默认路径仍逐位不变。

### 2D 截面应力验算的 P 口径（2026-11-10）

`能力边界矩阵.md` §2 的「截面应力 / 承载力验算」2D 格从 `N` 改成 **`P`**：
只接通**应力**半部。`strength_2d.py::evaluate` 的效应侧只取
`Solve2DResult.final_beam` 经 `combination.beam_combinations` 的三种组合内力，
**不解析内核「单元应力 (Pa)」段**（那是同一批内力经 WT/WB 换算的第二套 σ，
且施工阶段结果文件没有该段），按 N 单值 × My/Vz 两侧 × 三种组合共 12 个角点
枚举取利用率最大者，交 `section_strength.check` / `result_table` 出表。
`ElemTypeDef.AW` / `t_plate` 与 `MaterialDef.grade` / `kind` 是 opt-in
Python-only 契约，不写进 `.dat`；缺任一项整章 `refused` 并逐条列原因
（缺 AW 让 τ 静默取 0、缺板厚让 `steel(grade, 0)` 落最薄板档偏不安全）。
承载力 Mu / Vu 见下一节：第十二次按 opt-in 的 `RebarSpec2D` 配筋契约接通；
未请求或缺配筋时整章拒绝，不拿应力利用率冒充承载力。
默认关闭（`strength_2d=False`），默认 `.dat` / 默认 HTML 逐位不变；
`verify_strength_2d.py` 168/168 含混凝土 / 钢闭式解 oracle 与缺参拒绝负例。

### 2D 承载力 Mu / Vu 的 opt-in 半部（2026-11-11，第十二次）

纯 BridgeStudio 侧闭环，**不改 FE 内核、不改 `to_dat()`**。新增
`bridge_spec.py::RebarSpec2D`（挂在 `ElemTypeDef.rebar`，Python-only，
几何与配筋全部必填）与 `capacity_2d.py`（唯一口径层）：

- **只走 flex 链**：正截面抗弯 Mu（JTG 3362-2018 §5.2.2 / §5.2.3）+
  斜截面抗剪 Vu（§5.2.9，仅配箍筋）；My 正 / 负两面各算 Mu、缺筋 `util=∞`。
  本章不设 3D 的 5% / 1% 分派阈值（`BeamCombo.rows` 的 N 按历史口径只有
  恒载单值）；压弯 / 轴心受压由**2026-11-12 第十六次**独立 opt-in 章
  `capacity_axial_2d.py` 接通（直接消费内核活载轴力包络 `NMin/NMax`），
  两章不共用效应源、不互相覆盖。
- **效应只取 `ultimate` 基本组合的逐端最不利** M_pos / M_neg / Vd，
  与 3D `result_3d._capacity_cases` 同源；不用 2D 应力的 12 角点相乘。
  `γ0=1.0 / α1=1.0 / α3=1.1` 与 3D 分派同源硬编码，不猜参数。
- **公式与三张表唯一来源** `section_strength.check_capacity` /
  `capacity_table` / `capacity_faces_table` / `capacity_calculation_sheet`，
  不重写规范公式；缺配筋 / 缺混凝土 grade 整章 `refused`，不补零、不编配筋。
- 链路 `solve_2d(capacity=)` → `ModelDoc.solve(capacity_2d=)` → 界面
  `capacity2d_opt` + 显式配筋 JSON → HTML 与四出口同源章，双层 opt-in
  默认全关；`strength_2d.capacity_note_for()` 让应力章按 `res.capacity`
  状态挑措辞，不与新章自相矛盾。`verify_capacity_2d.py` 独立守卫。

能力矩阵「截面应力 / 承载力验算」2D **仍标 `P`、不标 `Y`**：2D 逐分量
独立极值不等于同一工况的联合最不利 (N, M)，预应力、受扭、Mz / Vy 与
3D 全套承载力仍未覆盖；§4.2 计数与
**B2 剩余 2 项**当时均不变；第十三次 `[LENGTH2D]` 一层按 opt-in 首次真正
新造 2D 力学接通后，第十三次收官时 §4.2 为 **1 个 `2D=N` + 6 个 `2D=P`**、
**B2 剩余 2 项**；**第十四次起 `[OPT2D]` 2D 平面索力优化按 opt-in 新造
接通**（该格 `N→P`、仍 `P` 不 `Y`），**2026-11-12 第十五次**起 B2「2D 平行导出 / 导入链」两格按 B 档平行链接通（`2D=N` → `2D=P`、**仍 `P` 不 `Y`**），§4.2 现为 **0 个 `2D=N` + 9 个 `2D=P`**、**B2 剩余 0 项**（第十五次两格按 `P` 接通，仍 `P ≠ Y`；B2 逐次接入全部收口）。

### 2D 平面索长闭合 `[LENGTH2D]`（2026-11-11，第十三次）

B2 里**首次真正新造 2D 力学**：此前 2D 连索长输入契约都没有。用户拍板只做
`[LENGTH2D]` **一层**（无垂度线性杆本构 `N=EA·((L-Lu)/Lu+istrn)`、闭式
初值 `Lu0=L*/(1+T*/EA)`、中心有限差分 Jacobian + LM 阻尼最小二乘、唯一
判据 `max|N/T*-1| <= TOLT` 即 `ERRKIND=tension_rel`），`[OPT]` 带约束目标
索力优化**仍不做、仍标 `N`、不造占位**。FE 侧新增 `*CABLE_LENGTH2D`
段（`LENGTH2D=1 TOLT= MAXLENITER=` + 逐行 `<CABLE单元号> <T*_N>`）、
`Model2D::Element::Lu` 独立无应力下料长度（`Lu<=0` 时本构逐位不变）、
`fem_2d.cpp::iterateCableLength2D()` 与
`cable_length_output_2d.hpp::formatCableLengthSection2D()`；
`example_mixed.exe --length-detail[-only]` 写 `<stem>.length.txt` 的
`[LENGTH2D]` 段（`--length-detail-only` 求解后返回、不写 `.result`），
无契约写 `KIND=none STATUS=not_applicable` + `ERROR=no_length_request`
不摆空表；`[LENGTH2D]` 段按 2D 事实取舍，不写 sag / Ernst / SENS /
NJ / J / geomErr / STAGE 占位。BS 侧 `length_2d.py` 唯一口径层只解析、
不重算、不补零（三张表），`bridge_spec.py::LengthSpec2D` +
`BridgeSpec.length_2d` 默认 None、`to_dat()` 一个字节不多写、
12 格 `DEFAULT_DAT_SHA` 不变；`solve_2d(length_detail=)` /
`Solve2DResult.length` / `length_tables()` /
`ModelDoc.solve(length_2d_detail=)` / `capability()["length2d"]` /
界面 `length2ddetail_opt` + `length2d_cfg` 双层 opt-in 默认全关，
`export_html.py` 新章、`report_2d.py` 新章 ⑩（诊断顺延 ⑪）。
闭式解 oracle：`verify_length_2d.dat` 两端固定单根 CABLE + 非零 `ISTRN`
使闭式初值不直接命中，真实迭代 3 轮收敛到 `3.83e-13`、
`Lu=9.952229299 m = 10/(1+T*/EA−istrn)`、`N=T*=1e6 N`；不进
`compare_regression.py` 的 `CASES`、不刷新基线。`ctest` 7/7（含
`dat_byte_regression` 37/37），默认不带开关时 `.result` / 控制台 /
37 个黄金基线逐位不变。该格 `2D=N` → `2D=P`、**仍 `P` 不 `Y`**（opt-in
默认全关，不等于 3D 的垂度 / Ernst / 共转成桥态 / 闭式影响矩阵 /
`[OPT]`→`[LENGTH]`→`[NEWTON]` 三层迭代），`[OPT]` 仍 N，§4.2 变
**1 个 `2D=N` + 6 个 `2D=P`**，**B2 剩余仍 2 项**。

### 2D 平面索力优化 `[OPT2D]`（2026-11-12，第十四次）

B2 里**首次新造第二层力学**（FE `631c1d1`、BS `222b7d3`）：2D 平面索力
优化按 opt-in 接通。用户拍板只做 `MINMAXM`——最小化**用户显式登记的
BEAM 单元端弯矩集合**的 `max|M|`，内核不自动识别「主梁」、不补零；约束
只有**显式索力箱** `TMIN` / `TMAX`（必填、`0<TMIN<TMAX`、
`BND_SRC=USER`，缺一写 `ERROR=missing_tension_bounds`），**绝不猜 3D 的
`1.5×RIGID`**；不做 `MINENERGY`（2D 无裸结构弯曲应变能柔度 `Fm` /
影响矩阵），2D 无 DECKLOAD / 塔顶 `ΣT·cos` / SYSGUARD 三判据、不造占位。
变量是无量纲名义索力 `x=T/Tscale`，经
`Lu(x)=Lgeom/(1+Tscale·x/EA−istrn)` 落到第十三次无垂度线性杆本构，
**中心有限差分 Jacobian + IRLS(p=2/4/8/16) + 投影梯度**求解——
**不是 3D 的 `J=M·D` 闭式影响矩阵**，也**不等于 3D
`[OPT]`→`[LENGTH]`→`[NEWTON]` 三层迭代**。`APPLIED=1` 只表示建议
`T*` 被采纳，命中 `T*` 属 `[LENGTH2D]` 职责；`[OPT2D]` 只定目标、
**不写回 `.dat` / `.result`**，`T` 行只是过程量不能当设计索力；峰值不降写
`objective_not_improved` / `APPLIED=0`；`Nfinal ≠ T*`（结构柔性使
`Lu(T)` 闭式只是近似）。

FE 侧新增 `*CABLE_OPT2D` 契约（`OPT2D=1 TMIN= TMAX= TOL= MAXITER= IRLS=
ROUNDTOL=` 参数行 + 逐索 `T0` 行 + 逐个 `M` 登记行）、
`fem_2d.cpp::iterateCableOpt2D()`、`<stem>.opt.txt` 的 `[OPT2D]` 段
（`I` / `T` / `M` 行与 `STATUS` / `CONVERGED` / `CONVBY` / `APPLIED` /
`REJECT`），`example_mixed.exe --opt-detail` / `--opt-detail-only`；无契约写
`ERROR=no_opt_request` 不摆空表。BS 侧 `opt_2d.py` 唯一口径层（14 态 +
4 张表 `opt_2d_summary_table` / `opt_2d_iter_table` / `opt_2d_cable_table` /
`opt_2d_moment_table`）、`OptSpec2D` + `BridgeSpec.opt_2d`、
`solve_2d(opt_detail=)` ⑧ 分支、`ModelDoc.solve(opt_2d_detail=)`、
`capability()["opt2d"]`、界面开关 `opt2ddetail_opt` / `opt2d_cfg`、
`export_html.py` 的 `opt_html`、`report_2d.py` 章 ⑪（诊断顺延 ⑫），
双层 opt-in 默认全关。两个 oracle：正例 `verify_opt_2d.dat`
`T*=TMIN=200000`、`MPEAK0=1304347.826`、`MPEAK=260869.5652`、
`APPLIED=1`、`CONVERGED=1`；负例 `verify_opt_2d_negative.dat`
`objective_not_improved` / `APPLIED=0`。编译 rc=0、`ctest` 7/7
（37/37 黄金基线未刷新）、三条零污染证据通过；默认 `.dat` / 默认
`.result` / 默认 HTML 逐位不变，12 格 `DEFAULT_DAT_SHA` 与 37 个黄金基线
都不刷新。该格 `2D=N` → `2D=P`、**仍 `P` 不 `Y`**：2D 版缺 SYSGUARD /
MINENERGY / 影响矩阵 / 垂度 / Ernst / 共转成桥态 / 三维制造线形，
**不等于 3D `[OPT]`**；**2026-11-12 第十五次**起 B2「2D 平行导出 / 导入链」两格按 B 档平行链接通（`2D=N` → `2D=P`、**仍 `P` 不 `Y`**），§4.2 现为 **0 个 `2D=N` + 9 个 `2D=P`**、**B2 剩余 0 项**（第十五次两格按 `P` 接通，仍 `P ≠ Y`；B2 逐次接入全部收口）。

### 2D 平行导出 / 导入链（2026-11-12，第十五次）

B2 最后两格（ANSYS / Abaqus / MIDAS 多格式导出、`.mct` 反向导入）按
`X20_接入约定.md` §3.4 的 **B 档平行链**接通（§8「先登记 §7 再实现」新增
资产 `B5`，`ASSET_REGISTRY` 由 11 项变 12 项、§1–§9 九章结构不变），
两格 `2D=N` → `2D=P`、**仍 `P ≠ Y`**，B2 剩余 0 项。两条链**正交、互不冒充**：

- **契约形态**：新建 `export_2d_formats.py` 定义 `plane_frame_2d/v1`
  **平行 2D 中间表示**（**不叫 canonical dict**）；3D 的
  `export_formats.to_canonical(model: ModelSpec3D)` 与三个写出器签名
  **一字不动**、3D 唯一转换点不经过。
- **接口 / CLI**：导出 `to_plane` → `write_ansys_2d` / `write_abaqus_2d` /
  `write_midas_2d` / `export_2d_all`（`.ans` / `.inp` / `.mct`）；导入
  `read_mct_2d` / `read_mct_2d_text` / `PlaneMctImport` 读回 `BridgeSpec`。
  只有模块 API + CLI，**无 GUI 入口**（界面按钮仍只走 3D）。
- **维度语义**：显式 `dimension="2D"`，只有 x/y、平面 3 dof `UX/UY/ROTZ`、
  单一惯矩 `I`；**不写 z / 6dof / `IYY`·`IZZ`·`IXX`，缺项标「不适用」
  而不是补 0**。写 `.mct` 时 z=0（平面几何事实）与平面外 dof 固定（格式要求）
  逐条进 `warnings`；导入只接受 z 全 0 且平面外约束一致的平面模型，否则
  `errors` 写 `dimension_not_plane` 且 `spec=None`，**绝不静默投影丢信息**。
- **有损项只登记不还原**：车道 / 影响线 / 成桥态 / 施工阶段 / 自重 /
  预应力 / β 角 / DBUSER / 分布荷载一律进 `warnings`、不补 0、不猜值。
- **仍 `P ≠ Y`**：2D 版格式覆盖窄于 3D、无 GUI 入口、MIDAS 2D 10 + 3D 10 算例已对拍
  （见 `cases/midas_validation_report.md`）；3D `.mct` 反向导入是 `mct_io.MctImport` 的完整双向互导，
  2D 只是平面专用平行链，不等于 3D。
- **默认零污染 / FE 仓零改动**：本轮不改 `export_formats.py` / `mct_io.py` /
  `bridge_spec.py` / `app.py` / `solve_2d.py` / `export_html.py`，默认 `.dat` /
  默认 `.result` / 默认 HTML 逐位不变，12 格 `DEFAULT_DAT_SHA` 与 FE 37 个
  黄金基线不刷新；B1 仍暂缓、B3 / B4 / B5 仍只立规格、MIDAS 数值对拍未闭环。
  FE 仓本轮零改动、零文档改动，BS 侧闭环不等于 FE 内核已实现 3D 等价能力。
  独立守卫 `verify_2d_export_import.py`（264/264，覆盖契约正交 / 三格式写出 / .mct 往返 oracle / 维度拒绝 / 默认零污染 / 两仓文档对拍）。

> **2026-11-17 补齐（建模后 APDL 导出入口）**：上面“无 GUI 入口，界面按钮仍只走
> 3D”是第十五次当时的历史事实，现已改变——三维侧 `ui_3d.py::_export_block`
> 提升为全桥型通用出口（梁格 / 桁架 / 拱桥 / 斜拉 / 悬索建模求解后都能导出 ANSYS
> `.ans` APDL / Abaqus / MIDAS），且导出块已前移到求解结果顶部（指标卡之前），
> 不再藏在报告与 `.dat` 原文之后。二维侧 `app.py` 的导出按钮前移到 ③ 模型区
> 最上方（模型摘要 / JSON 结构文件之前）：`BridgeSpec` 桥型调 `export_2d_all`
> 出三格式；`ModelSpec` 单梁调新增 `export_beam_apdl.py::export_beam_apdl`
> 出 `.ans`（与 FEM-Eigen `.dat` 共用同一网格与截面口径，只建模不含求解控制）。
> 三条链按输入契约正交、互不冒充。`2D=P` 口径不变（格式覆盖窄、有损项只登记、
> MIDAS 数值对拍未做），只补界面入口、不改任何默认 `.dat`。界面守卫
> `verify_app.py` 121/121。

> **2026-11-18 补齐（APDL 只读导入，用户选 a+b）**：此前只有「导出 APDL」与
> 「读 ANSYS CSV 结果」，不能把 APDL 命令流读回来。新增 `apdl_io.py`，按
> **a. 几何拓扑 + b. 荷载边界**只读导入：`N`/`FILL`/`E`/`EN`/`ET`/`MP`/`R`/
> `RMORE`/`SECDATA`/`TYPE`/`MAT`/`REAL` + `D`/`F`/`SFBEAM`/`SFE`/`ACE`，
> 统一输出 `ModelSpec3D` → FEM-Eigen `.dat` 试算。入口在 `ui_3d.py` 互导区，
> 与 MIDAS `.mct` 面板并列，导入后展示「已读入 / 已忽略 / 显式拒绝 + 告警」
> 三段报告，**不覆盖当前 doc**。三条硬边界：`BEAM3`、两坐标 `N`、建模段
> `*DO` 与未知命令显式拒绝（不产出半吊子模型）；`BEAM188→BEAM`、
> `LINK180→TRUSS`、面荷载方向假定逐条告警；`/SOLU` 之后的求解控制忽略。
> 默认 12 格哈希与既有黄金基线一个不刷新，四个导出器一字未动。规格见
> `APDL导入规格.md`，守卫 `verify_apdl_import.py` 63/63、`verify_app.py` 125/125。

### 2D 压弯 / 轴压半部（2026-11-12，第十六次）

B2 收官后补齐第十二次留下的承载力另一半，**纯 BridgeStudio 侧、FE 仓
零改动、零文档改动**。用户四项拍板全选推荐，并在动手前先做三路只读调研：

- **一条调研纠偏**：`combination.py` 旧注释「内核的 live beam envelope 段
  只输出 My/Vz 包络，没有活载轴力」与两仓源码矛盾。FE
  `defaultEnvelopeSpecs()` 已为每单元每端登记 `FORCE/N` 并写出
  `E<id>_N1/N2`（`fem_2d.cpp:4457`），BS `_parse_lane_envelope()` 已解析成
  `NMin/NMax`（`solve_2d.py:362-363`）；只是 `beam_combinations()` 按历史
  口径取 `q.get("N", 0.0)`（键名不匹配，恒取 0），组合 N 才退化成恒载
  单值。第十二次据此拒绝压弯 / 轴压，属**过时注释造成的误判**。
- **不修组合层**：那是 `strength_2d` 12 角点应力的效应源，改它就等于改
  默认计算书数值。新建 opt-in 独立口径层 `capacity_axial_2d.py`，直接读
  `final_beam` + `live_beam`，按 `combination.ULTIMATE` 系数在**同一
  (单元, 端)** 配对并枚举 2×2 角点；不写回 `BeamCombo.rows`、不跨端、
  不跨分量。**逐分量独立极值不冒充同一车辆位置的联合最不利 (N, M)**。
- **三链分派与 3D 同源**：`Nc = max(-N_comb, 0)`、`n_axial = fcd·b·h`，
  `Nc > 5%·n_axial` 才进本章，再按 `e0 = Md/Nc < 1%·截面高` 分轴心受压
  （§5.3.1）/ 偏心受压（§5.3.4）；不显著的角点归 flex 链、本章不出表。
  公式与表唯一来源 `section_strength.check_eccentric` / `check_axial` /
  `eccentric_table` / `axial_table` / `capacity_calculation_sheet`，
  不重写规范公式、不重算 `K·ΔU=R`。
- **不静默兜底**：`RebarSpec2D.l0`（mm）必填，缺失整章 `refused`、不静默
  取短柱 `φ=1` / `η=1`；内核没有活载轴力包络整章 `no_axial_live`，不拿
  恒载单值冒充完整判定。状态非 `ok` 一律 `tables() == {}`。
- **接线与同源**：`solve_2d(axial_capacity=)` →
  `ModelDoc.solve(axial_capacity_2d=)` → 界面 `axialcapacity2d_opt`（复用
  同一份配筋 JSON）→ `res.axial_capacity_tables()` 唯一取数口 → HTML 与四
  出口 ⑨′ 章（不重排后续章号）。双层 opt-in 默认全关，默认 `.dat` /
  `.result` / HTML 逐位不变，12 格 `DEFAULT_DAT_SHA` 与 FE 37 个黄金基线
  不刷新。独立守卫 `verify_capacity_axial_2d.py`，含纠偏证据、闭式 oracle、
  13 类拒绝负例、默认零污染、四出口同源与两仓文档对拍。
- **仍 `P ≠ Y`**：矩阵该格 2D 仍 `P`、§4.2 仍 **0 个 `2D=N` + 9 个
  `2D=P`**、**B2 剩余 0 项**；2D 逐分量包络近似、无 GUI 入口、不等于 3D
  全套承载力。B1 仍暂缓、B3 / B4 / B5 仍只立规格、MIDAS 数值对拍未闭环。

### 2D `.dat` 紧凑写法 `*FILL` / `*DO`（2026-11-12，第十七次）

用户指出「节点和单元有规律增加时，X20 里的 `*FILL` / `*DO` 语法在 2D 出口没有保留」。
调研结论：**3D 主链一直在**（`ModelSpec3D.to_dat(compact=True)` 默认开），FE 2D 内核
`fem_2d.hpp::expandLines` 也一直能读回；真正缺的是 `BridgeSpec.to_dat()` 主链与
`fem_eigen_export.spec_to_dat` 等旁路。本轮按四项拍板（节点 `*FILL` + 单元 `*DO`、
严格可逆自检、求解与展示统一、只做 `BridgeSpec` 主链）补上 **opt-in 默认关闭**的
2D 紧凑导出。

- **独立 2D 压缩器**：`compact_dat_2d.py` 不 import 3D 压缩器 / `export_formats` /
  `to_canonical`（`X20_接入约定.md` §3.4 正交约定、§7 新增 `B6`）。2D 只有 x/y 且写
  `%.6f`；2D 内核 `substituteLoopVar` 只认 `VAR` / `k*VAR` / `VAR±m` / `k*VAR±m`，
  不支持括号、除法与嵌套循环。
- **严格可逆性自检（本轮新发现）**：内核 `*FILL` 用 `setprecision(15)` 线性插值后重新写出
  中间点，逐行版却是 `%.6f`；`0→10 m` 分 3 段时插值给 `3.3333333333333335`、逐行版是
  `3.333333`，差 3.3e-7 m，属**真实几何漂移**而非格式差异。因此每个候选宏都先用
  参考展开器 `expand_lines()`（按 `fem_2d.hpp` 语义）展开，节点字典 / 单元列表必须与
  逐行版逐字段相同才允许压；不合格整段退回逐行，绝不静默近似。`arch` 拱肋曲线点、
  `0→10` 分 3 段都属于「压不动」。
- **默认零污染**：`BridgeSpec.to_dat(compact=False)` → `ModelDoc.to_dat(compact_2d=)`
  / `solve(compact_2d_dat=)` → `solve_2d(compact_dat=)` → 界面 `compact2ddat_opt`
  与结果区 `.dat` 下载。3D 分支保持 `to_dat()` 原样调用（原 `compact=True` 不受影响），
  单梁 `spec_to_dat` 本轮**不覆盖**。默认 `.dat` / `.result` / 默认 HTML 逐位不变，
  12 格 `DEFAULT_DAT_SHA` 与 FE 37 个黄金基线不刷新。
- **真跑内核对拍**：同一模型逐行版 / 紧凑版分别交 `example_mixed.exe`，`.result`
  逐字节相同，`final_beam` / `final_disp` 完全相同；5 个 2D 桥型主链实测
  `beam_bridge` 121→47 行、`suspension_2d` 413→226 行，全部模型级等价。紧凑开关
  会在 `diagnostics` 如实登记口径（四出口同源），`res.fingerprint` 按写盘文本计算，
  两版不同属预期。
- **如实边界**：这只是**文本层压缩、不是新力学能力**，不改索长、共转、垂度、Ernst
  或任何判定；能力矩阵仍按原口径、`P ≠ Y`，B2 剩余 0 项不变。独立守卫
  `verify_compact_dat_2d.py`。

### 2D 引用完整性校验（`P` 口径）

`bridge_spec.py::validate_model` 早有中文引用校验，能力矩阵这一格原记
`2D=N` 属文档漂移。2026-11-11 按 3D 覆盖面补齐材料号引用、重复材料 / 阶段
id、施工阶段 ACTIVE / DEACTIVE / 荷载 / 单元荷载 / 预应力引用、车道节点引用、
dof 与边界自由度范围、零长度单元；仍是单一中文 error 列表，没有 3D 的
warnings 两级，`beam` 走旧 `ModelSpec` 契约，故标 `P` 不标 `Y`。
`verify_validate_2d.py` 守卫逐类断引用负例、合法模型不误报、12 格默认
`.dat` 黄金哈希与三入口同源；校验只读模型，默认 `.dat` 逐位不变。

### 2D 同源计算书四出口（`P` 口径）

`report_2d.py::build_2d_document(res, spec)` 把同一份 `Solve2DResult`
装成 `report_3d.Report`，`write_2d_all` 原样复用 3D 的四个写出器
（**没有第二个渲染器**），PDF 由 HTML 打印并补页码 / 章节书签。数值与
`write_2d_html` 逐格同源（N→kN 除 1e3、位移 m→mm 乘 1e3），不重算力学、
不解析内核「单元应力 (Pa)」段、不补零。CLI `--four-exports` 与界面
`report2d_opt` 都是 **opt-in 默认关闭**；PDF 失败抛 `PDFExportError` 并
只降级这一个出口，中文告警后保留另外三份，绝不生成占位 PDF。
`verify_report_2d.py` 守卫四出口落盘、CSV / DOCX / PDF 读回、页码书签
对拍、缺数据不补零、opt-in 章条件出现、12 格默认 `.dat` 黄金哈希与
默认 HTML 逐字节不变。**能力矩阵仍标 `P` 不标 `Y`**：2D 计算书没有
figures、没有振型 / 参与质量 / 承载力 Mu、Vu / 结构云图，默认 2D 出口
仍是单份 `write_2d_html`；导出机制对齐不等于 2D 力学能力对齐。

### 回归守卫自身的「假绿」修复（2026-11-10）

`verify_envelope_3d.py` 的汇总曾写成 `sum(1 for ok, _, _ in PASS if ok)`，
而 `PASS` 元组是 `(名称, 布尔, 细节)` —— 非空名称恒为真，2 条真实失败长期
被报成「152/152 通过」。本轮改为按布尔位统计，并把这 2 条断言按实际口径
修正（峰值表「控制 |·|」按绝对值选取但**保留 min/max 原符号**；云图色标
上限与该值的绝对值对拍），`envelope_3d.py` 表注补上这条口径。
`verify_b_class_spec.py` 加源码级断言锁住元组顺序，防止再退化。

### 跑 verify 时的控制台编码

所有 verify 脚本入口都调了 `console_utf8.setup_console()`，把 stdout/stderr
强制成 UTF-8。**这不是装饰**：脚本里带 `✅`、`↔`、`mm²` 的 `²`，而 Windows
默认控制台是 cp936——一旦把输出重定向到管道或文件（`> log.txt`、CI 收集日志、
编辑器的"运行"按钮），`print` 就抛 `UnicodeEncodeError`，脚本跑到一半崩掉、
退出码 1，看起来像"用例失败"，其实是"输出失败"。

因此：

- 用 `python scripts/verify/verify_x.py | tee log.txt` 或 `> log.txt` 都是安全的；
- 若在 cmd.exe 里直接看，建议先 `chcp 65001`（或改用 Windows Terminal）；
- **不要**在脚本里删掉那两行 setup——删了就又回到"偶尔崩在 emoji 上"。

### 第二十七次：2D 阶段有效预加力段 + B4 收口推 Y（2026-11-17，任务 #196–#200）

B4 收口的最后一项可补缺口：3D 早有 `stage prestress force` 段，2D 一直没有。
力学上 2D 一直在算 `Pe = ps.P * loss`（`processPrestress`，`loss` 已含 `LOSSREF`
解析出的 `σpe/σcon`，并经 `cumulativeLoads` 跨阶段累积），缺的只是**结果段**。

- **FE**：`PrestressStageForce2D{id, P, loss, Pe, sigmaCon}` 与 `Pe` 同一次计算填一次
  （不重算）；`example_stage.exe --stage-prestress-force` 写独立
  `<stem>.stage.force.txt`（`[PRESTRESSFORCE2D]` / `BASIS=2d_stage` /
  `STAGE<n> P<id> SIGMA_CON= P= LOSS= PE=`），默认不写。
- **BS**：`prestress_loss_2d.py` 增 `parse_stage_force_txt` / `stage_force_table` /
  `force_status_text`（只解析、不重算、PE≠P·LOSS 显式拒绝）；
  `solve_2d(stage_force_detail=)`、`report_2d` 新增「2D 阶段有效预加力明细」章、
  `model_doc.solve(stage_force_2d_detail=)` 透传；两个阶段开关互不依赖。
- **证据**：第 36 项 CTest 由 167 扩至 **269 checks**（force 段冻结证据、独立 oracle、
  多束多阶段编号、软负例、默认不写、FE 契约）；`verify_prestress_loss_2d.py`
  新增 `force_contract()`；`verify_capability_matrix.py` 286/286。
- **能力矩阵**：该格由 `2D=P` 推 `2D=Y`，并把 `Y` 口径**定稿为「平面内完整」**
  （六项公式同源 + 非阶段/阶段明细段 + 阶段维度 + 阶段有效预加力 + 独立闭式锚点）。
  `Y` **不冒充三向空间量**；真实制造参数与分项损失 ANSYS 对拍 2D/3D 同样没有。

### 第二十六次：B5 成桥态无应力曲率 FEM 自洽（2026-11-17，任务 #188–#194）

用户：「先做 b5 然后一起收口」。按此前拍板「先做 FEM 自洽深度，**不接真实
制造参数、不做 ANSYS 对拍**」，本轮只验证「给一个 κ0，FEM 是否自洽」。

- FE：`Element3D` 增 `k0y`/`k0z`（1/m，默认 0），只在 `*EN` 单元行接受
  `K0Y=`/`K0Z=`；非 `BEAM` 或值非有限 → 显式 `throw`。
  `elementEquivalentLoad3D()` 追加固端力 `f_eq(θ₁)=−EI·κ0`、`f_eq(θ₂)=+EI·κ0`
  （局部，`Tᵀ` 转全局）。**该函数同时供组装 `F0` 与端内力 `fl−T·fe`**，
  故一处接入两端自洽：`K·u = f_ext + f_eq`、`M = EI(κ−κ0)`；曲率模态用
  `Eeff` 与刚度同源，零外荷载 `K·u0 = f_eq` 精确成立；`κ0=0` 逐位不变。
- 输出：`example_3d_report.exe --curvature-detail` 写独立
  `<stem>.curvature.txt`（`[UNSTRESSED_CURVATURE]`），默认不写。
- BS：`curvature_3d.py` 唯一解析口径层（`parse_curvature_txt` /
  `curvature_table` / `status_text`），**只解析不重算**、`M0=EI·κ0` 只作同批
  数字互核。**本轮 BS 侧不进 3D 计算书**（`example_3d_grillage` 走 summary、
  `solver_3d` 注册表改造面大），已在规格 §4.1 如实登记。
- 证据：FEM-Eigen 第 37 项 CTest `unstressed_curvature_3d_benchmark`
  （111/111 checks，9 份 `.dat`、13 份冻结证据、独立闭式 oracle 自检
  1.35e-10、两个硬负例、自平衡 / 刚度不变 / J 不变强断言、默认逐位零污染）；
  `verify_curvature_3d.py` 51/51。
- 边界：未覆盖共转列式 `CRElemData` 初曲率、真实制造参数、成桥态 `My`
  全桥 ANSYS 对拍、`χφ` 与 κ0 耦合；不得把「节点预抬高 / 制造线形 `Xm`」
  写成「无应力曲率已实现」。

### 第二十五次：2D 分项预应力损失阶段维度（2026-11-17，任务 #182–#187）

用户：「既然3D 侧早已是 Y，补 2D 阶段维度：让 `[PRESTRESSLOSS2D]` 支持
STAGE、把 σl2/σl6 的选项映射到 2D」。本轮**只补 2D 缺的阶段维度**，
**能力矩阵该格仍标 `2D=P`，B4 整项与 B4/B5 收口均未宣称完成**。

- FE：`*STAGE_PRESTRESS` 支持 `LOSSREF=<表号>`（与 `LOSS` 二选一），σl2
  `L2ANTI/L2REPX` 与 σl6 `C2D/C_SKIP/EPS0/PHI0/C_RH/C_H/C_T0/C_TS/C_T`
  经同一张 `*PRESTRESS_LOSS` 表自动映射；`example_stage.exe
  --stage-loss-detail` 写独立 `<stem>.stage.loss.txt`（`BASIS=2d_stage`、
  行首 `STAGE<n> P<id>`），与旧 `<stem>.loss.txt`（`BASIS=2d_global`）
  严格隔离，默认不写、冻结证据逐位不变。
- BS：`StagePrestressDef.loss_ref`（默认 0 → 写 `LOSS=`，历史 `.dat` 逐位
  不变）+ 引用完整性校验；`prestress_loss_2d.py::parse_stage_loss_txt`
  以 `(阶段号, 束号)` 为键、只解析不重算；`solve_2d(stage_loss_detail=...)`
  与 `ModelDoc.solve(stage_loss_2d_detail=...)` 两个 opt-in 开关；报告挂
  `prestress_stage_loss_table`。旧 `parse_loss_txt()` 一字未改。
- 证据：FEM-Eigen 第 36 项 CTest `stage_loss_2d_benchmark`（269/269 checks，
  独立闭式 oracle + 冻结证据 + 硬/软负例 + 默认逐位零污染 + 2D/3D 同参同值）；
  `verify_prestress_loss_2d.py` 扩到 269/269。


### 第二十六次：索鞍顶推 CE 耦合方程（2026-11-18，口径 C + 全链路）

用户：「索鞍顶推用 ce 耦合方程」，并确认 `c，c`（口径 C + 范围 c 全链路）。
本轮在三维悬索桥上实现**主缆端相对塔顶纵向滑移 Δ** 的索鞍顶推工况，
默认 `saddle_jack_dx=0` 完全走原路径，既有冻结证据逐位不变。

- **口径 C（每塔 6 条 CE）**：新建塔顶结构节点 T（连塔身 BEAM）与索鞍孤立
  节点 S，原塔顶节点保留为主缆端 C（仍连主缆）。CE1 `UX(S)−UX(T)=Δ`
  （顶推）、CE2 `UX(C)−UX(S)=0`（缆鞍固结）、CE3~6 UY/UZ 固结（传力+给
  孤立节点刚度）。净效果 `UX(C)−UX(T)=Δ`。
- **自然语言**：`索鞍顶推 50mm / 顶推量 5cm / 0.05m` → `saddle_jack_dx=0.05`；
  仅写「顶推施工」不触发（须带「索鞍」）。
- **内核**：`fem_3d.hpp` 线性 CE 装配、`fem_3d_nl.hpp` 非线性 CE 装配
  （常数项只进内力侧，避免顶推量翻倍的 2b 缺陷）、`cable_solver.cpp`
  找形"塔位必须有梁单元"校验在 `m.ces` 非空时 opt-in 豁免；
  `input_format_3d.md` 新增 3D `*CE` 章节。
- **证据**：`verify_saddle_ce.py` 30/30；第 39 项 CTest
  `ce_3d_constraint_equations`（线性+非线性两路径、无效 dof 拒绝、
  重复系数合并、空 CE 确定性）；端到端 100 m 地锚式 Δ=20 mm 实测
  S−T=0.0199999、C−S≈0、C−T=0.02、竖向平衡 0.00%、收敛。
- **边界**：未做 APDL `CE` 读入（导入仍明确不读耦合方程）；分级顶推的
  i 阶段 constant 尚未接入 stage，当前为成桥态单次顶推；独立包已同步
  3 个核心 `.py` 与重编译的 `cable_solver.exe`。

### 阶段 B：B5 无应力曲率补 ANSYS 对拍 + 3D 计算书（2026-11-23，用户选 A+B）

- **ANSYS 对拍**：新增 `ansys_bridge_curvature.py` + CB3D24 算例。FEM 初曲率的固端等效力矩写成 ANSYS BEAM4 等效节点力矩 `MZ(i)=−EIz·κ0z`、`MZ(j)=+EIz·κ0z`（节点累加；`F,node,MZ` 才是合法标签，`ROTZ` 会被忽略）。12 项逐值对拍相对差全 0、2 项解析锚点（UY=κ0L²/2、ROTZ=κ0L）、0 error/0 warning；`verify_curvature_ansys.py` 17/17。
- **3D 计算书**：`report_3d.build_document(..., curvature_txt=...)` opt-in 入参，传入 `<stem>.curvature.txt` 原文才出「成桥态无应力曲率」章，默认 `None` 零污染；四出口（HTML/DOCX/CSV/PDF）同源；`verify_curvature_3d.py` 67/67（含真渲染与负例）。
- **模型契约**：`ModelSpec3D.Element3D` 加 `k0y/k0z` 可选字段写 `K0Y=/K0Z=`，默认 0 时 12 格 `.dat` 哈希逐位不变（85/85 守卫）。
- **边界**：单元级常曲率悬臂；未接真实制造参数、未覆盖共转列式初曲率、未做全桥 My 对拍——B5 仍 `2D=N / 3D=P`，内核零改动。
- **回归**：`run_all.py check --strict-hash` 37/37、2D 复算 12/12 + CB3D24 复算 1/1、计算书 192/192。

### 阶段 D：斜拉-悬索协作体系真实分担 + ANSYS 对拍（2026-11-23，用户选 C+D）

- **问题**：FEM 冻结算例 `combo_system_3d` 只挂 4 根塔附近斜拉索，恒载分担
  `coop_stay_share_pct≈0.13%`，只验证 SYSTEM=COOP 机制，不是真实协作桥。
- **实现（零内核改动）**：新增 `cases/run_cases_combo.py` + CB3D25 算例，
  用 `combo_3d.build_combo_3d(stay_per_side=5)` 生成 20 根斜拉索（每塔每侧 5 根），
  目标力按 120 m 量级标定，斜拉恒载分担 35.23%（悬索 64.77%），量级真实。
- **ANSYS 对拍**：复用悬索 NLGEOM+LINK180 链路（`spec_nl_to_apdl` +
  `compare_susp`），FEM 找形的设计几何 D=[ERECTED]+[U] 与绝对 L0 作初应变。
  位移相对差 4.85e-4、索力 8.55e-5、反力 1.22e-4 全 PASS，0 error / 2 warning。
- **独立锚点**：`verify_combo_cooperative.py` 29/29，从同一份 cable.txt 的索力
  与设计几何方向余弦独立重算 stay_share=35.232729%，与内核 [COOPERATIVE]
  的 35.2327% 逐位一致——证明分担是同批数字派生量，不另立口径。
- **诚实口径**：`coop_ok=0` 表示斜拉索目标力未与 MINENERGY 成桥平衡索力对齐，
  **非求解失败**（converged=1、索长迭代闭合、对拍 PASS）；报告如实登记四类残差，
  不粉饰为协作收敛。阶段 3A 已放行双索面 `plane_count=2`（见下节）；
  能力矩阵组合体系格不升格，FEM-Eigen 内核零改动。

### 阶段 C：σl2(x) 沿程分布表（2026-11-23，用户选 C+D）

- **问题**：B4 的 σl2 附录 G 反摩擦只给张拉端 `x=0` 代表值，内核段已有
  `LF/DSL2D/DSL2PEAK/BRANCH` 四个中间量，但 2D 明细表只列九项、把中间量
  丢弃，拿不到沿程形状。
- **实现（零内核改动）**：新增 `prestress_loss_profile_2d.py`，只读这四个量
  按附录 G 两支展开（支1 三角形 `2Δσd(lf−x)`、支2 梯形 `Δσ′−2Δσd·x`）；
  束长 L 由调用方从模型 `*PRESTRESS_LOSS` 显式传入，内核段不写 L、**绝不反算**。
  三项同批互核：峰值 `DSL2PEAK==SL2`、锚点 `σl2(0)==峰值`、面积
  `∫=Δσd·lf²`；BRANCH=0 / 缺字段 / 无 L / 任一互核失败都给显式中文状态，
  不摆空表、不补零。
- **证据**：FEM 反摩擦 benchmark 两份真实 `.loss.txt` 做正例——anti_le
  （支1，lf=5.01<L=10，峰值 87.965 MPa，x=L 归零）、anti_gt（支2，
  lf=20>L=10，峰值 438.791 MPa，x=L 仍为正）；`verify_prestress_loss_
  profile_2d.py` 72/72（含 12 类负例与四出口真渲染）。
- **接线**：`report_2d.build_2d_document(..., l2_profile=...)` opt-in 章，默认
  `None` 零污染、既有报告逐位不变。
- **边界**：设计辅助表，不接 σpe / Pe、不参与求解；B4 仍 `2D=Y / 3D=Y`，
  不升格；FEM-Eigen 内核零改动。

### 阶段 2A：3D σl2 中间量与沿程表同源补齐（2026-11-23，用户选 2a）

- **问题**：2D 已能从 `LF/DSL2D/DSL2PEAK/BRANCH` 出沿程设计辅助表，但 3D
  `example_3d_grillage.cpp` 的 `stage prestress loss` 行仍丢弃这四个中间量。
- **实现**：3D 结果行在 `L2ANTI=1` 且存在摩擦时同源追加四字段（12 位有效数字、
  `BRANCH>=1` 才写），默认路径与无摩擦退化逐位不变；新增
  `prestress_loss_profile_3d.py`，按 `(阶段号, 束号)` 从 `*PRESTRESS_LOSS`
  取 L（不反算），复用 2D 唯一展开层，表多一列阶段号。
- **证据**：FEM 第 36 项 CTest 真跑完整 3D 求解器，四中间量与 2D 反摩擦
  benchmark 同参同值；`verify_prestress_loss_profile_3d.py` 60/60，
  `verify_prestress_loss_profile_2d.py` 72/72；报告 opt-in 章四出口同源，
  默认报告零污染。
- **边界**：只解析、不重算，不接 σpe / Pe、不参与求解；B4 仍
  `2D=Y / 3D=Y`，不升格。

### 阶段 3A：双索面组合体系第一版（2026-11-23，用户选 3a）

- **问题**：阶段 D 的 CB3D25 只做单索面；`combo_3d.py` 过去显式拒绝 `plane_count=2`，双索面组合体系没有可验证的建模/对拍链。
- **实现（零内核改动）**：`build_combo_3d(plane_count=2)` 先 `mirror_to_dual_plane()` 镜像完整悬索主体（双梁线/横梁/双索面主缆吊索），再给两片索面各铺一套斜拉索；`stay_tension_main/side` 按两索面合计输入，每根乘 `1/2`，不因镜像悄悄翻倍。
- **证据**：CB3D27 真跑 `cable_solver` 报 `susp_planes=2` / `stay_cables=8`，同参单索面 4 根 → 双索面 8 根；ANSYS BEAM4+LINK180+NLGEOM 位移/索力/反力相对差 3.97e-4 / 3.19e-5 / 3.14e-5 全 PASS，0 error / 2 warning；`verify_combo_cooperative.py` 独立重算双索面分担 9.511411% 与内核逐位一致，`coop_ok=0` 仍如实登记。
- **边界**：只放行双索面几何/目标力口径，3B 成桥态找形更高阶版本未做；能力矩阵组合体系格不升格，FEM-Eigen 内核零改动。

### 阶段 3B：成桥态自洽目标力迭代（2026-11-23，用户续 3B）

- **问题**：CB3D25/CB3D27 虽真实分担，`coop_ok=0` 卡在 `r_stay`（目标力≠成桥实际索力）与 `r_tower`（塔两侧水平力不平衡）；冻结算例 `coop_ok=1` 只是 0.13% 机制值。
- **实现（零内核改动）**：`coop_completion_3d.iterate_completion_targets()` 把内核当黑箱做定点迭代——每轮把 `[CABLE]` 成桥实际索力写回下一轮目标力，直到 `[COOPERATIVE] coop_ok=1`；只改 `*CABLE` 目标力数字，深拷贝入参模型，迭代在临时目录做。
- **证据**：单索面 6 轮、双索面 16 轮收敛（双索面 `r_stay=3.37e-3` / `r_tower=4.76e-2`，四类比同时命中）；CB3D28 归档真跑 `coop_ok=1`、ANSYS BEAM4+LINK180+NLGEOM 位移/索力/反力 PASS、0 error / 2 warning；双索面目标总量差 0.016%（单索面 1.04%，如实登记非严格守恒）。
- **边界**：只做目标力自洽标定，不等于规范意义上的成桥优化或真实制造参数；能力矩阵组合体系格不升格，FEM-Eigen 内核零改动。CB3D25/CB3D27 归档目标力与 `coop_ok=0` 逐位不变。

### 阶段 P1：参数化箱梁截面核心层（2026-11-24，用户选核心层）

- **问题**：CAD 截面解析只覆盖几何一层，且不可复现；参数化结构图才能一条参数链贯通几何/材料/阶段/荷载。箱梁多室抗扭常数的正确口径是薄壁闭口 Bredt 多室剪流矩阵。
- **实现（零内核改动、默认不写 .dat）**：新增 `box_section_3d.py`（纯标准库 + pydantic）。`BoxSection3D` 支持单箱单室/单箱多室：`A/IY/IZ` 用外减内精确算（多室按各室水平位置平行移轴到 `IZ`），`It` 用 `4·A_mᵀB⁻¹A_m`（柔度矩阵对角为各室壁的 `∫ds/t`、非对角为共享壁负值，高斯消元解环流，尺度取壁厚中线）。开口/含糊输入显式 `ValueError` 拒绝。
- **证据**：`verify_box_section_3d.py` 43/43——单室分支与既有冻结函数 `ansys_bridge_3d.box_section_3d` 逐位一致；对称双室三算法互证 `44.689655 m⁴`、三室 `71.454545 m⁴`，与独立手写 Cramer 求解器同源；不对称共享壁净剪流非零；负例 + 端到端 `ModelSpec3D`/`to_dat` smoke。CI 登记 `5e/9`。
- **边界**：矩形截面 + 竖直腹板；梯形腹板、畸变扭转、剪力滞沿宽度分布不在本层，多室效应只折算进 `J` 与有效翼缘宽度，梁单元仍是等效梁。App 副本 `BridgeStudio-App/app/box_section_3d.py` 同步。
### 阶段 P2：参数化箱梁截面交互图（2026-11-24，用户选交互层）

- **问题**：核心层 `BoxSection3D` 只出字典，审图/调参不直观；需要所见即所得的二维截面结构图，拖参数即看几何与特性联动。
- **实现（零内核改动、单文件离线）**：新增 `section_diagram.py`，生成内嵌 CSS/JS/SVG 的 HTML——无 CDN、无 `<script src>`、无 `fetch`，双击即开。滑块改 `h/tf/tw/B/tw_mid/n_cells`，截面 SVG 与 `A/IY/IZ/J(It)/G/WT/WY/AW` 实时联动。页面内 JS 引擎与 Python 核心逐式同构（含多室 Bredt 剪流与高斯消元）；生成器 CLI 支持 `single/twin/triple` 预设。
- **证据**：`verify_section_diagram.py` 57/57——Node 真跑页面 JS 引擎，6 组截面（单室/对称双室/不对称/三室/四室/非默认材料）× 10 量交叉比对 Python 核心，最坏相对差 2.19e-15；页面 ANCHOR 与核心逐位一致、自检阈值 1e-9、自包含/负例/默认零污染/CLI 三预设全过；Node 检查内嵌脚本语法 OK。CI 登记 `5f/9`。
- **边界**：图形交互层，不改力学口径、不写 `.dat`；诚实边界同 P1（矩形+竖直腹板、等效梁、开口拒绝）。App 副本 `BridgeStudio-App/app/section_diagram.py` 同步。生成命令 `python section_diagram.py --preset twin --out xxx.html`。
### 阶段 Q1+Q2：梯形腹板与剪力滞有效宽度（2026-11-24，用户选两项一起做 / JTG 3362 口径）

- **Q1 梯形腹板**：新增 `box_section_skew.py`——`TrapezoidBoxSection3D` 以 P1 参数 + opt-in `inset`（单侧底宽内收，默认 0）做统一仿射模型；`inset=0` 定义级委托 P1 逐位一致，非零时 A/IY/IZ 用多边形格林定理、It 用多室 Bredt（斜壁 + Simpson）。独立条带积分对拍 6 组相对差 <1e-14，单室 Bredt 闭式逐位一致。
- **Q2 剪力滞**：新增 `shear_lag_jtg.py`——JTG 3362-2018 §4.3.4 翼缘有效宽度 `b_mi=ρ·b_i`（ρ_f/ρ_s 四次多项式、表 4.3.4 五种体系 li、h≥bi/0.3 与 bi/li≤0.25 边界、过渡段 c=0.1l 插入）。纯设计辅助量，不接回求解。
- **证据与边界**：`verify_box_section_advanced.py` 121/121，CI 登记 `5g/9`。Q1 是等效梁一阶仿射模型（非板壳精细解），Q2 只出 b_mi/ρ；畸变扭转、剪力滞沿宽分布不在本层。能力矩阵 Q1 P/Y、Q2 P/P 不升格；App 副本同步。
### 阶段 R1：DXF 断面读入 + CAD↔参数化对拍 + 形心/梁轴偏移（2026-11-24，用户提供 section-c.dwg/dxf）

- **DXF 解析** `dxf_section.py`：纯标准库读 R2000 ASCII DXF 的 LINE 实体、拓扑追踪闭合环（度数≠2 拒绝），最大环为外轮廓其余为洞；绕向统一后带符号格林积分算 A/IY/IZ + 形心，先平移到 bbox 中心避免数值抵消，单位显式参数（`unit=m` 图面数值即米，本图 16m/0.3m 板厚自洽）。三角扇独立算法对拍 A/IY/IZ/形心到 1e-11，m/mm 换算精确 1e6/1e12。
- **形心/梁轴偏移（用户当场指出）**：本截面真实形心距底 1.4592m / 距顶 1.0408m，**相对几何中心偏高 0.2092m（8.4% 梁高）**——顶板悬挑+顶底不等厚所致。P1/P2 形心固定在 h/2（几何中心）；梁轴若据此取值，每 1N 轴力附加弯矩 0.2092 N·m，预应力偏心距系统性偏差。对拍器据此独立升格 MISMATCH。
- **对拍结论（诚实）**：真值 A=10.45m² / IY=10.0843m⁴ / IZ=175.1394m⁴；P1 等效 A 差 −19.7% / IZ 差 −43.9%，Q1 仿射更差。严格分解 `DXF−P1=Δ外轮廓1.58−Δ内腔(−0.48)=2.06m²` 残差 1.78e-15，证明差异源于参数模型不含悬挑顶板/不等厚/倒角，非解析错误。**判定 MISMATCH：该 CAD 断面不能由 P1/Q1 代表，禁止据此出图或送求解链。**
- **证据与边界**：`verify_dxf_section.py` 49/49，CI 登记 `5h/9`；能力矩阵两行记 P/P 不升格；只读几何，不写 .dat、不进 ModelSpec3D。App 副本 `dxf_section.py` / `dxf_section_compare.py` 同步。**未做**：悬挑顶板/不等厚/倒角的参数化建模（P1/Q1 无法表达），需另立 R2。
### 阶段 R2：真实箱梁截面参数模型 + 同步交互图 + 普通钢筋派生（2026-11-24，用户要求悬挑/斜腹板入前处理并考虑形心/钢筋输入）

- **几何核心** `box_section_girder.py::GirderBoxSection3D`：悬挑顶板 + **等厚斜腹板**（`web_skew` 度，水平投影厚 `tw` 口径、法向厚 tw·cosθ，非 Q1 仿射）+ 顶底不等厚 + 加腋 + 内腔倒角；多边形格林定理算 A/IY/IZ 并平行移到**真实形心**，It 用多室 Bredt 斜壁 `∫ds/tn=(h_mid²+Δ²)/(h_mid·tw)`、顶底板壁分别除 `tf_top/tf_bot`。默认零污染（无悬挑/等厚/竖直/无加腋倒角时委托 P1，8 量逐位 0 差）；逐位复现 `section-c.dxf` 真值 A/IY/IZ ~1e-13、EY=0.209226——R1 判 MISMATCH 的断面现可建模。生成命令 `python girder_section_diagram.py --preset section-c --out xxx.html`。
- **同步交互图** `girder_section_diagram.py`：SVG 顶点直接取页面 JS 引擎的 OUTER/HOLES（图形与数值同源），滑块联动悬挑/倾角/顶底厚/加腋/倒角，标真实形心红十字 + 几何中心灰虚线 + N·EY 提示；JS 引擎逐式移植 Python 核心，单文件离线无 CDN/fetch；预设 section-c/skew/twin。
- **普通钢筋派生（用户要求预留输入原则）**：`derive_rebar_fields()` / `to_rebar_spec()` opt-in——**几何字段全派生**（正弯矩面 bf=顶全宽含悬挑/hf=顶板厚、负弯矩面 bf_neg=底宽/hf_neg=底板厚、b=Σ腹板水平投影、hollow、EY/形心距底留痕），**配筋量显式必填**（As 不给即拒绝，绝不编配筋），负弯矩面默认启用、梁格 n_lines 均分。派生 `RebarSpec3D` 经 `result_3d._capacity_sections` → `flexural_capacity`/`shear_capacity` 全链贯通，正/负弯矩面各按 16000/11000 宽度验算。复用既有契约，不新建、不写 .dat、不进求解。
- **证据与边界**：`verify_box_section_girder.py` 64/64——默认零污染、真值复现、三角扇独立对拍、斜腹板 Bredt 闭式、钢筋派生/验算链贯通、负例、Node 真跑 JS 引擎 4 组×9 量交叉（worst 5.31e-15）、App 副本；CI 登记 `5i/9`。能力矩阵几何/图形 P/Y、钢筋派生 P/P 不升格。边界：等效梁一阶模型（非板壳精细解）、畸变扭转/剪力滞沿宽分布不在本层；钢筋派生只给 RebarSpec3D，Mu/Vu 判定仍由既有验算层负责。App 副本 `box_section_girder.py` / `girder_section_diagram.py` 同步。





### 阶段 S：Pk 按主跨跨径口径 opt-in（2026-11-23，用户选 A+B）

- **问题**：内核 `applyJtgD60LaneLoads2D` 按车道首尾节点距取 Pk 的 L，多跨连续梁即全桥长，高于「按主跨跨径内插」的工程惯例；NL02 此前仅并列两种口径。
- **实现（零内核改动）**：`ModelSpec.lane_pk_main` opt-in（默认 False，自然语言命中「按主跨跨径取 Pk / Pk 按主跨」才 True）→ `nl_to_bridge` 按与内核同式的 `bridge_spec.py::jtg_d60_pk_kn` 算主跨 Pk，写显式 `Q=-10500 N/m` / `P`，`code=""` 令 `autoCode=false`，内核不覆盖；μ 仍由内核 `resolveLaneImpact2D` 按频率自动算。
- **证据**：NL07 真跑 PASS（生效 Pk=300 kN @ 主跨 20 m，qk/μ/组合全过，冲击系数与 NL02 同源）；NL02 的 `.dat` 与 Pk=340 kN 逐位不变；`verify_pk_span_basis.py` 30/30；`verify_lane_load.py` 20/20；2D 复算 12/12（含 NL07）；`run_all.py check --strict-hash` 36/36；计算书 187/187。
- **边界**：只是口径选择，不是新力学；能力矩阵 Y/P/N 不升格，不修改 FEM-Eigen，同一报告仍并列车道长口径供对照。

### 阶段 ①A：B5 共转列式 κ0 解禁内核（2026-11-23，用户选 1a）

- **内核**：`fem_3d_nl.hpp::CRElemData` 增 `k0y/k0z`，`crMakeElemData()` 从 `Element3D` 拷贝；`crElementInternal()` 在局部端力 `q` 追加与线性链同式的固端矩，含 κ0 的 `q` 同时进解析几何刚度。非 BEAM 与 K0+纤维材料非线性显式拒绝。χφ 第一版只按「总 χφ 同源」：`Eeff=E/(1+χφ)` 同时进刚度与固端矩。
- **基准**：新增第 45 项 CTest `curvature_cr_3d`（52/52）与 `curvature_cr_probe.exe`：10 单元离散在 `κ0L=0.5 rad` 对齐圆弧闭式解（平动 rtol 5e-3、转角 1e-9），χφ 自由弯曲消去、端弯矩工况 `κ=κ0+M/(Eeff·Iz)=0.03`，`κ0=0` 零污染，非 BEAM 硬负例；既有 44 项 CTest 全绿。
- **ANSYS**：CB3D26 真跑 BEAM188+NLGEOM 等效端弯矩，小转角 `κ0L=0.01 rad` 交叉核对 UY/ROTZ 相对差 6.2e-7、0 error/0 warning；`verify_curvature_cr_ansys.py` 31/31。ANSYS 端弯矩是全局恒向力矩，不是 FEM 局部随动初弯矩，大转动只认闭式圆弧。
- **边界**：龄期增量 `dphi` 与 κ0 耦合未研究；真实制造参数、全桥 `My` 的 ANSYS 非线性对拍未做。B5 仍 `2D=N / 3D=P` 不升格，12 格默认 `.dat` 哈希逐位不变。

### 第二十八次：组合体系阶段一内核规格先行（2026-11-18，用户选 A）

用户从「组合体系 / B5 五项边界 / CE 小边界」三方向中选组合体系，再从切入点
中选 **A 规格先行**。本轮只写规格契约，不动任何内核或 Python 实现：

- `组合体系接入规格.md` §3 由 5 条结论性描述细化为**实施契约**：
  - §3.1 显式体系标识：`Cfg` 新增独立 `cooperative`（默认 false），
    `*CABLE_BRIDGE SYSTEM=COOP` 置位；**严禁复用** `cfg.system` 空/非空
    或 `*CABLE` 非空推断协作；协作 `.dat` 必备 5 段，缺段显式拒绝。
  - §3.2 斜拉索目标索力保留：协作模式构造 `suspElems` 集合，只清属于它的
    `cfg.cables`，保留斜拉索目标力；非协作仍走旧 `clear()` 全量重填逐位不变；
    缺省目标力 / 单元编号冲突显式拒绝。
  - §3.3 三类残差分列 `r_main` / `r_stay` / `r_girder`：各自独立计算与报告，
    同时满足各自容差才标记收敛，不得合并成单一标量。
  - §3.4 专属输出段 `[COOPERATIVE]`（恒载份额/索力梯度/塔顶水平力平衡），
    段头必须登记进 `fem_eigen_3d.py::sections`；非协作不写该段。
  - §3.5 第 5 求解键切换条件：闭环前保持 4 键 + 哨兵拒绝，闭环后才注册
    `combo` 并成对改写守卫断言；阶段二 Python 侧方可开工。
  - §3.6 数值依据：改 `.dat`/结果段须跑 `dat_byte_regression` 37/37 或写依据；
    协作力学口径由用户确认，不得由实现者臆定。
- §6 阶段一验收清单按 §3.1~§3.5 分列（内核第 40 项 CTest + 阶段二桥型接入）。
- **守卫**：`verify_combo_system.py` 由 89 项增至 **95/95**，新增 `[7]` 契约登记组
  确认六条实施契约齐全，且内核侧确无 `cooperative` / `[COOPERATIVE]` / 第 5 键
  （防止提前实现假缺口）；哨兵拒绝、注册表 4 键、12 格默认 `.dat` 逐位不变全部保持。
- **未做（如实登记）**：阶段一内核实现、第 40 项 CTest、第 5 键注册、`combo_3d.py`
  建造器均未开工；协作力学口径待用户确认后写入 §3.6。当前工作区不含本轮提交。

**用户确认的协作体系力学口径（2026-11-18 晚，写入规格 §3.7）**：主跨中段悬索约占一半（居中），主跨两端各余约 1/4 斜拉；边跨斜拉约为主跨斜拉合计长度的一半略短（≈单侧斜拉段略短），以「塔顶水平力平衡残差 `r_tower`」判定与主跨斜拉桥基本平衡；塔高介于斜拉桥与悬索桥典型值之间（默认 ≈1/6~1/7 主跨）；双索面（`plane_count=2`）；恒载下主梁与索力平衡=合理成桥状态（`r_girder` 命中 + 主梁弯矩包络入计算书），非主梁弯矩恒为零。定性词全部实现为可配置参数 `susp_fraction`/`side_stay_ratio`/`tower_height_ratio`/`plane_count`/`coop_boundary_node`，默认取转写值；用户原话原样存档 §3.7 末尾，不被转写覆盖。**口径已确认（2026-11-19）**：用户澄清原话"一半是双索面"系打字错误，应为"一般是双索面"，§3.7 已按此口径落地，不另设"一半比例"限制。守卫 `verify_combo_system.py` 96/96（契约登记增至七条）。

### 第二十九次：组合体系阶段一内核实现闭环（2026-11-18，用户选 A → 开工内核实现）

用户确认协作体系力学口径（§3.7）后指令「开工内核实现」。本轮在 FEM-Eigen 内核
完成阶段一，BridgeStudio 只做段头登记与守卫同步，**未放行第 5 键、未动 12 格
默认 `.dat`**：

- **`cable_solver.cpp`**：`Cfg` 新增独立 `bool cooperative=false`；
  `*CABLE_BRIDGE SYSTEM=COOP` 置位（与 `*SUSP_BRIDGE SYSTEM=EARTH/SELF` 独立存储、互不覆盖）。
  协作模式构造 `suspElems` 主缆/吊索集合，悬索找形后**只覆盖**这些索，`*CABLE` 里的
  斜拉索目标索力保留并一并进入既有索长闭环，无需另造联合迭代。斜拉索缺省目标力 /
  与悬索索编号冲突均显式拒绝。
- **四类残差**：`r_main`（矢高闭合）/ `r_stay`（斜拉索目标力）/ `r_girder`（相对变形
  `closure_err/span`，约 L/1000）/ `r_tower`（塔两侧水平力平衡，对应 §3.7 用户口径），
  任一超容差则 `coop_ok=0`。实测 `r_main=1.4e-16`、`r_stay=6.3e-3`、
  `r_girder=1.3e-4`、`r_tower=2.0e-2`。
- **`[COOPERATIVE]` 输出段**：仅协作时写，置于 `[END]` 前；非协作结果文件不含该段、
  既有段行序与取值逐位不变。`fem_eigen_3d.py::sections` 已登记段头。
- **文档**：`input_format_3d.md` 登记 `SYSTEM=COOP`、`[COOPERATIVE]` 段与四类残差口径；
  规格 §6 补入实测证据，状态改为「阶段一内核已闭环、阶段二 Python 侧仍未实现」。
- **第 40 项 CTest `combo_system_3d_benchmark`**：冻结 `combo_case.dat`
  （sha256 `ad55c4ea…`）重放，**32/32 通过**：协作重放收敛、斜拉索目标力保留、
  四类残差命中、`coop_ok=1`、负例拒绝、去 `SYSTEM=COOP` 默认零污染、FE/BS 源码契约齐全。
  算例仅作机制验证（斜拉索分担恒载约 0.13%），**不是真实均分协作桥**，真实比例属阶段二
  `combo_3d.py` 口径。
- **守卫**：`verify_combo_system.py` 的三条「阶段一未闭环」反证断言成对改写为
  「已闭环」正向确认，条数不减、口径不放宽，仍 **96/96**。
- **未做（如实登记）**：第 5 键注册、`combo_3d.py` 建造器、双索面协作算例、分级顶推
  stage 均未开工；当前工作区不含本轮提交。

### B3/B2c 后续收口（2026-11-25，文档口径同步）

上方各次记录中的“未研究 χφ 耦合 / 3D 只有 EB / 未做全桥 My 对拍”等均为对应
日期的历史边界。当前事实：B2a 已可由制造线形反算 κ0，B2b CB3D30 完成三跨
阶梯 κ0 与 ANSYS BEAM4 对拍，B3 已新增 opt-in `SHEAR3D`（CB3D32 闭式 +
BEAM188 RECT 逐值 48/48），B2c 已新增 opt-in `K0COUPLE/K0T`（CB3D31 +
第 48 项 CTest）。两仓对应提交为 FEM-Eigen `bfd0509`/`a16ea8d` 与
BridgeStudio `f803699`/`f481e19`。**全部仍按 `P` 管理，不升 `Y`**：默认
链逐位不变，新能力必须显式开启；MIDAS 数值对拍因许可未闭环仍为真实缺口。
> **2027-01-01 正截面抗裂验算（第 225 条）**：新增 `crack_resistance_3362.py`，按 JTG 3362-2018 §6.3.1 第 1 款 / §6.3.2 / §6.1.6 对 2D 预应力混凝土受弯构件做正截面抗裂：全预应力按工艺取 σ_st − 0.85σ_pc ≤ 0（预制，式 6.3.1-1）/ 0.80σ_pc（分段浇筑或砂浆接缝纵向分块，式 6.3.1-2）；A 类双判据（频遇 σ_st−σ_pc ≤ 0.7f_tk，式 6.3.1-3；准永久 σ_lt−σ_pc ≤ 0，式 6.3.1-4）；σ_pc 取 Np0/A_0 ± Np0·e_p0/W_0，A_0/W_0 以 ElemTypeDef 的 A/WT/WB 代替，f_tk 按表 3.1.3；契约沿用 `RebarSpec2D.psc_crack`（Np0/e_p0_mm/crack_class，全预应力另需 fabrication），缺参、无并发频遇/准永久状态或 B 类整章中文拒绝；`solve_2d(..., crack_resistance=True)` opt-in，默认 `not_requested` 零污染、diagnostics 仅 +1；HTML/DOCX/CSV 四出口计算书新增「正截面抗裂验算（JTG 3362 §6.3.1）」章与校核章判定条目，B-8 阶段 10 血缘逐端派生 `2D-正截面抗裂`（A 类另出 `2D-正截面抗裂准永久`）；`psc_closed_loop` 未验清单补 `anticrack`。守卫 `cases/verify_crack_resistance_3362.py` 46/46。边界：不做孔道换算截面折减与净截面 W_n，不含斜截面主拉应力 σ_tp 与 B 类自重不消压，未与 Midas PSC 抗裂逐值对拍。
> **2027-01-01 斜截面抗裂验算（第 226 条）**：新增 `shear_crack_3362.py`，按 JTG 3362-2018 §6.3.1 第 2 款 / §6.3.3 对 2D 预应力混凝土受弯构件做斜截面抗裂：全预应力预制 σ_tp ≤ 0.6 f_tk、现场浇筑（含预制拼装）0.4 f_tk，A/B 类预制 0.7 f_tk、现场浇筑 0.5 f_tk；σ_tp/σ_cp 按式(6.3.3-1) 由 σ_cx=σ_pc+M_s·y0/I0（§6.3.3-2）、σ_cy 与 τ=V_s·S0/(b·I0)−τ_bend 逐频遇并发状态计算后取 σ_tp 包络；契约在 `RebarSpec2D.psc_crack["oblique"]` 显式给 b/S0/I0/y0/σ_cy/τ_bend/site_type（缺项、负 τ_bend、缺并发状态整章中文拒绝，不补零）；`solve_2d(..., shear_crack=True)` opt-in、默认零污染，四出口计算书新增「斜截面抗裂验算」章与校核章判定条目，B-8 阶段 11 逐端血缘 `2D-斜截面抗裂`（40 条）。守卫 `cases/verify_shear_crack_3362.py` 60/60。边界：几何量由使用方显式给出、A0 以模型 A 代替且不做孔道换算折减；σ_cy 只取显式合计（不自动算 σ_cy,pv）；不含扭矩剪应力、σ_cy 分项反算与箱梁面内主应力，未与 Midas 斜截面抗裂逐值对拍。
> **2027-01-02 2D 抗裂通道接入工作台与 ModelDoc.solve（第 227 条）**：`ModelDoc.solve` 新增 `crack_resistance_2d` / `shear_crack_2d` 参数并透传 `solve_2d(crack_resistance=..., shear_crack=...)`；2D 工作台新增两个 opt-in 勾选框（默认关闭，`anticrack2d_opt` / `shearcrack2d_opt`），纳入「本次自动请求的 2D 设计验算」回显、求解存档与旧结果失效检测；同步订正疲劳勾选框仍写「PSC 整章拒绝」的旧文案（B 类 PSC 疲劳已按 `psc_crack` 走 Δσ=ΔM/[(Ap+As)z]）。默认不勾时 `.dat` / diagnostics / 计算书逐位不变。守卫 `verify_crack_resistance_3362.py` 51/51、`verify_shear_crack_3362.py` 65/65（各 +5 条可达性断言）。
> **2027-01-02 B 类结构自重下受拉边缘不消压（第 228 条）**：补齐 JTG 3362-2018 §6.3.1 第 1 款 3)（B 类在结构自重作用下控制截面受拉边缘不得消压，`σ_G1 − σ_pc ≤ 0`）。新增 `self_weight_state_2d.py`：克隆模型只保留几何/截面/材料/约束与 `gravity`，清空 `*SELF_WEIGHT`（显式自重/二期恒载）、预应力（含 TENDON 协同束）、节点/单元荷载、温度、沉降与车辆，用 `example_mixed.exe` 真跑仅结构自重工况得逐梁端 `M_G1`（非阶段、只计 `*GRAVITY` + 材料 `DENS`/`ADDMASS` 自动自重；阶段模型 `not_supported`，`gravity=0` 为 `not_applicable`）。`crack_resistance_3362` 接受 `crack_class="B"`：`σ_G1 = M_G1/W_0`（上/下缘按弯矩符号），控制值 `σ_G1 − σ_pc ≤ 0`、限值 0，不再要求 `fabrication`/`f_tk`；缺结构自重单独状态、缺梁端或非 ok 状态整章中文拒绝，不按 A 类算、不补零弯矩。`solve_2d(..., crack_resistance=True)` 只在模型含 B 类时自动调用 `self_weight_state_2d.evaluate`（全预应力/A 类模型不重跑）；B 类产出 `b_decompression_table`（11 列）与判定条目「B 类预应力混凝土受弯构件结构自重下受拉边缘不得消压（JTG 3362 §6.3.1）」，未验清单移除 `b_class_decompression` 只留斜截面主拉应力；B-8 血缘逐端 1 条 `2D-正截面抗裂`（value=σG1−σpc 控制值、limit=0）。默认不请求零污染；B 类启用后主 `.dat` 逐字节不变、diagnostics 仅 +1。守卫 `cases/verify_crack_resistance_3362.py` 79/79。边界：不含二期恒载与阶段模型自重、未与 Midas 逐值对拍，不升格能力矩阵。
