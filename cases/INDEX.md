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
| VEHEQSTATIC2D | **2D 移动荷载控制位置 → 等效静力节点荷载（阶段 2 第五十六批）**：`vehicle_load_2d.moving_load_nodal_loads` 按车道节点里程线性分配轴载（含接触长度积分点、面外轴载单列）；单车/同步分组生成 `equivalent_static_loads`，独立纵向组不造单一静力轮位；`vehicle_static_load_summary_table`/`vehicle_static_load_table` 入报告/CSV/工作台；分段线性影响线加权响应与扫描值一致。守卫 `verify_vehicle_load_2d.py` 75/75 | verify_vehicle_load_2d.py | — | **B\*** |
| VEHEQEXPORT | **等效静力节点荷载统一导出、静力回代与 Midas 单工况（阶段 2 第五十七批）**：`equivalent_static_loads.py` 收集 2D/3D 已算静力组为 v1 JSON（校验/选择/往返），生成不改原模型的纯静力回代副本；2D/3D 真实 FEM 静力解与扫描极值一致；单组导出 `.mct` 并回读；工作台提供 JSON/`.mct` 下载。守卫 `verify_equivalent_static_loads.py` 离线 18/18、本机真跑 24/24 | verify_equivalent_static_loads.py | — | **B\*** |
| VEHCOMB2D | **2D 实际车辆完整状态 → 命名作用组合（阶段 2 第五十八批）**：`action_combinations_2d.vehicle_action_states_2d` 只读已算 `state_scan`，保留车辆工况/分组与车头位置状态 ID，按截面换算完整线性应力分量；`solve_action_combinations_2d(..., vehicle_action_states=...)` 免重算活载并收敛到车辆覆盖截面，未覆盖截面不补零；真实 FEM-Eigen 车辆列阵 + JTG 基本规则 + 附加荷载组合可独立回算控制状态，组合计算书标注来源。守卫 `verify_vehicle_action_combinations_2d.py` 离线 14/14、本机真跑 18/18 | verify_vehicle_action_combinations_2d.py | — | **B\*** |
| VEHJSON2D | **2D 预计算车辆状态工程 JSON / CLI / 主界面入口（阶段 2 第六十批）**：`serialize_vehicle_action_states_2d`/`parse_vehicle_action_states_2d` 往返 `vehicle_action_states`（`E<单元>_<i|j>` 截面键与完整分量）；`action_project_to_dict(..., vehicle_action_states=...)` 可选写入 `action_cases_2d` v1 工程，默认不写；`load_action_project_2d_full`/`run_action_project_2d`/CLI/`ui_action_combinations.build_project_payload` 自动透传并拒绝 3D/坏字段；真实/替身求解审计与状态 ID 保持。守卫 `verify_vehicle_action_combinations_2d.py` 离线 14/14、本机真跑 18/18 | verify_vehicle_action_combinations_2d.py | — | **B\*** |
| VEHRESP3D | **3D 车行道面实际车辆目标响应 → 命名作用组合（阶段 2 第五十九批）**：`action_combinations_3d.VehicleScanAction3D` / `vehicle_scan_action_3d` 只读固定横向多目标并发 `state_scan`，保留 `component_map` 与 `case@x` 状态 ID；`combine_vehicle_response_actions_3d` 将永久/温度/沉降/附加荷载在同一目标节点/DOF 的差值状态与车辆状态组合，`LiveLoadAction3D` 目标响应通道显式拒绝；同源计算书按响应目标列/目标数输出。守卫 `verify_vehicle_response_combinations_3d.py` 离线 13/13、本机真跑 17/17 | verify_vehicle_response_combinations_3d.py | — | **B\*** |
| VEHPROJ3D | **3D 预计算车辆响应工程 JSON / CLI / 主界面入口（阶段 2 第六十一批）**：`vehicle_response_project_to_dict` / `load_vehicle_response_project_3d` / `run_vehicle_response_project_3d` 固化并校验 ModelSpec3D + vehicle_scan canonical scans + 静态作用 + 规则（schema `vehicle_response_cases_3d` v1）；CLI 自动识别两种 3D 工程、支持响应目标计算书；UI 3D payload 识别 vehicle_scan 并复用同源四表/JSON/报告。守卫 `verify_vehicle_response_combinations_3d.py` 离线 15/15、本机真跑 19/19 | verify_vehicle_response_combinations_3d.py | — | **B\*** |
| VEHTPL3D | **3D 车辆目标响应 JTG D60-2015 规则模板（阶段 2 第六十二批）**：`rule_template` 支持 basic/frequent/quasi/all；`impact_mode=exclude` 基本组合须显式 `vehicle_impact_factor`，频遇/准永久拒绝冲击系数，`include` 不可再叠加；`all` 生成 ULS/频遇/准永久系数与 basis，工程/CLI/主界面同源。守卫 `verify_vehicle_response_combinations_3d.py` 离线 15/15、本机真跑 19/19 | verify_vehicle_response_combinations_3d.py | — | **B\*** |
| PERMCOMP | **永久作用分量与逐分量分项系数（阶段 2 第六十三批）**：`CombinationRule.permanent_coefficients` 逐分量给不利/有利完整系数，`CombinedEnvelope` 记录两种全局永久模式与每分量实际系数并可独立回算；2D `PermanentLoadComponent2D`（节点/单元荷载）、3D/车辆响应 `PermanentLoadComponent3D`（NodalLoad3D）单独求差值进入组合；JTG D60-2015 表4.1.5-2 `permanent_categories` 分类乘 γ0 或显式最终系数，SLS 保持 1.0；工程 JSON/CLI/UI/计算书同源，旧加载器遇永久分量提示 bundle；单 G 旧口径兼容。守卫 `verify_permanent_action_components.py` 离线 30/30、本机真跑 34/34 | verify_permanent_action_components.py | — | **B\*** |
| LIVE6FORCE3D | **3D 梁端六分量活载状态影响线与命名组合（阶段 2 第六十四批）**：FEM-Eigen `LiveBeamStateInfluence3D` / `compute3DLiveBeamStateInfluences` 输出 N/Vy/Vz/T/My/Mz；BridgeStudio `TargetInfluence` 兼容旧三力并读六分量，泛函支持 3 元 (N,My,Vz) 与 6 元 (N,Vy,Vz,T,My,Mz) 且不混用；3D `solve_action_combinations_3d` 以六内力 + 正应力/剪应力共 9 泛函选位置并组合完整六分量，旧内核缺 Vy/T/Mz 显式拒绝。守卫 `verify_action_combinations_3d.py` 离线 20/20、本机真跑 31/31；`verify_grillage_multilane.py` 17/17 | verify_action_combinations_3d.py / verify_grillage_multilane.py | — | **B\*** |
| STAGECOMB | **施工阶段成桥态接入 2D/3D 命名作用组合（阶段 2 第六十五批）**：阶段模型只解一次，最终阶段累计成桥内力（含固定有效系数等效预张拉）作为 G；温度/沉降/活载/附加荷载/追加永久分量在成桥线性零永久模型上增量求解，不混入阶段包络；阶段徐变/龄期、阶段支座增减、阶段温差、STAGEEVOL、索张拉、CE 覆盖、CABLE/STRUT、K0、非 BEAM、非线性与最终未全激活显式拒绝；工程/CLI/UI/车辆响应工程/计算书同源并记录 base_stages/base_permanent_source/variable_increment_basis。守卫 `verify_staged_action_combinations.py` 离线 15/15、本机真跑 21/21 | verify_staged_action_combinations.py | — | **B\*** |
| STAGELIFE | **阶段预应力放张/重新激活闭环 PRESTRESS_OFF/ON（阶段 2 第六十六批）**：2D/3D `*STAGE` 新增 `PRESTRESS_OFF=<张拉阶段>:<束号>` / `PRESTRESS_ON=...`，对更早阶段固定有效系数等效阶段束施加 -Pe/+Pe 等效荷载；束号按阶段内输入顺序 1..n 规范化，非法/未来/不存在引用、同阶段冲突、重复放张、未放张激活、`STAGEEVOL=1`、2D TENDON/PROFILE、非线性与倒拆显式拒绝；`Stage2D`/`Stage3D` 校验与 `.dat` 排序输出、命名组合 `stage_prestress_lifecycle` 元数据及计算书表注同源；默认不写新键零污染。守卫 `verify_stage_prestress_lifecycle.py` 本机 26/26、离线 17/17 | verify_stage_prestress_lifecycle.py | — | **B\*** |
| STAGELIFEUI | **阶段预应力生命周期接入建造器、ModelDoc 与工作台（阶段 2 第六十七批）**：新增 `stage_lifecycle.py` 严格 JSON 解析与连续空阶段挂接；`build_beam_bridge` / `build_box_grillage_3d` 接受 `stage_lifecycle`，`ModelDoc` 新增默认空的 `stage_lifecycle_json` 参数与自动显示的参数面板文本框；拒绝未知键/非正引用/重复阶段/缺张拉力，越界与状态转换由 `BridgeSpec`/`ModelSpec3D` 统一校验；空默认 `.dat` 零污染，工程 JSON 往返保留。守卫 `verify_stage_prestress_lifecycle.py` 本机 45/45、离线 33/33 | verify_stage_prestress_lifecycle.py | — | **B\*** |
| STAGELIFENL | **2D/3D 非线性正装阶段预应力生命周期闭环（阶段 2 第六十八批）**：FEM-Eigen 2D 非线性累计荷载与 3D 非线性全量平衡 `psKeep` 均支持固定有效系数阶段束放张 `-Pe` / 重新激活 `+Pe`；直线/曲线束精确抵消/恢复，程序化束号规范为 1..n；未来/不存在/重复/冲突引用、未激活束、`STAGEEVOL=1`、2D 非线性 `AUTO→TENDON`、2D/3D 非线性倒拆均显式拒绝；BridgeStudio 现有生命周期字段、ModelDoc JSON 与作用组合契约不变。守卫 `verify_stage_prestress_lifecycle.py` 本机 49/49、离线 33/33 | verify_stage_prestress_lifecycle.py | — | **B\*** |
| STAGELIFEAUDIT | **阶段预应力生命周期审计、预加力与 PSC/校核口径闭环（阶段 2 第六十九批）**：`lifecycle_summary`/`lifecycle_report_table` 按模型输入整理放张/激活动作与最终状态；2D/3D 阶段有效预加力表增加最终状态列，最终已放张束在 PSC 表标「最终已放张（不评估）」且不再给出 σpe≤0.75fpk 信息性通过，重新激活束恢复比较；3D 校核只比较最终有效束并输出最终有效预应力合计；2D/3D 报告新增生命周期审计章，工作台 7DOF/预应力分组同源；无生命周期模型默认输出不变。守卫 `verify_stage_prestress_lifecycle.py` 本机 60/60、离线 43/43 | verify_stage_prestress_lifecycle.py | — | **B\*** |
| STAGEEVOLLIFE | **STAGEEVOL=1 与阶段预应力生命周期联动、ACTIVE=0 状态与终态校核（阶段 2 第七十批）**：2D/3D 线性与非线性正装均保留首次张拉 `t0`，放张阶段先演化到当前理论 `Pe(t)` 再卸除、期间保留理论龄期状态但不追加结构增量，重新激活按当前龄期 `+Pe(t)` 恢复；状态历史仅在放张行末写 `ACTIVE=0`（缺省 1）；BridgeStudio 支持 `STAGEEVOL+lifecycle` 直接模型、`stage_lifecycle` 可选 `time`（追加/零龄期阶段）、状态解析 `ACTIVE=0/1`、PSC 与 3D 校核排除最终放张束并改用最后阶段当前 PE；修复非线性 `[PRESTRESSSTATE]` 解析；命名作用组合仍拒绝 `STAGEEVOL`。守卫 `verify_stage_prestress_lifecycle.py` 本机 97/97、离线 63/63 | verify_stage_prestress_lifecycle.py | — | **B\*** |
| STAGEEVOLCOMB | **命名作用组合接纳 STAGEEVOL=1 与生命周期阶段基准（阶段 2 第七十一批）**：2D/3D 施工阶段命名组合校验解除 STAGEEVOL 一律拒绝，阶段 TIME 仅允许用于纯弹性 STAGEEVOL=1 预张拉演化（全部阶段 TIME>0 且不倒退，继续拒绝阶段/模型徐变收缩、支座增减、阶段温差、索张拉、CE 覆盖、非 BEAM、K0、非线性）；阶段求解器只解一次并以最终累计 G/最终位移进入组合，可变作用与追加永久分量在成桥零永久模型增量求解；结果新增 `stage_prestress_evolve=true`/`stage_times`，2D/3D 常规与 3D 车辆目标响应计算书表注同源，工程 JSON/CLI/主界面往返保留阶段 TIME、损失表与生命周期。守卫 `verify_staged_action_combinations.py` 本机 32/32、离线 24/24；`verify_stage_prestress_lifecycle.py` 本机 99/99、离线 65/65 | verify_staged_action_combinations.py | — | **B\*** |
| TENDONPROFILE3D | **3D 阶段束逐节点 PROFILE 与变高/折线钢束转换（阶段 2 第七十二批）**：FEM-Eigen `Prestress3D` 新增 `profile`，`PRESTRESS=<elems>:P=<P>:PROFILE=e0,e1,...[:LOSS=...|:LOSSREF=...]` 与 E/S 互斥、点数=单元数+1，线性与非线性阶段共用 `prestressProfileEquivalentLoads3D()` 按相邻节点直线筋段施加 `±Pe·u` 与 `r×±Pe·u`，支持非共线梁链/变高梁，常量 PROFILE 与旧 E= 一致，生命周期与 STAGEEVOL 沿用同组荷载；BridgeStudio `Prestress3D.profile` 校验并保持 ELEM 链序输出，`TendonDef.prestress_profile_kwargs(model)` 将变高 PARABOLIC/POLYLINE 按梁节点 x 采样为局部竖向偏心，校验开链/递增 x/端点/横向 y，单单元按 EN n1→n2 自动定向，不修改模型/不写文件。守卫 `cases/verify_tendon_geometry.py` 71/71、`verify_stage_prestress.py` 本机 132/132、离线 42/42；FEM `test_3d` 185/185、`test_3d_nl` 122/122 | cases/verify_tendon_geometry.py / verify_stage_prestress.py | — | **B\*** |
| TENDONPROFILE3DUI | **3D 梁格曲线钢束归一化 JSON 接入建造器、ModelDoc 与工作台（阶段 2 第七十三批）**：`tendon_geometry.py` 新增 `LocalTendonProfile3D` / `LocalTendonPoint3D` / `parse_local_tendon_profile`，支持归一化 `s∈[0,1]` 的 `PARABOLIC(e0/e1/sag)` 与 `POLYLINE(points)`、全跨最大偏心（含抛物线顶点）与几何对象生成；`grillage_3d.stage_tension_profile` 逐跨按梁节点 x 采样为 `Prestress3D.profile`，校验截面半高并与标量 e/s 互斥，默认空不写 `PROFILE=`、12 格默认 `.dat` 黄金哈希不变，可与 `LOSS`/`LOSSREF`/生命周期/`STAGEEVOL=1` 组合；`ModelDoc` 与 Streamlit 参数面板新增 `stage_tension_profile_json` 与中文校验。守卫 `verify_stage_tension_3d.py` 177/177（真实 3D 梁格 PROFILE vs 独立手算节点荷载对拍）、`cases/verify_tendon_geometry.py` 77/77、`verify_model_doc.py` 56/56、`cases/verify_workbench_ui.py` 83/83 | verify_stage_tension_3d.py / cases/verify_tendon_geometry.py | — | **B\*** |
| STAGEPROFILE2D | **2D 梁桥阶段预应力逐节点 PROFILE 与归一化曲线 JSON（阶段 2 第七十四批）**：FEM-Eigen `*STAGE_PRESTRESS PROFILE=` 支持逐节点偏心（向下为正、与 E1/E2/F 互斥、点数=单元数+1），相邻直线筋段施加端点力与节点力矩，常量偏心与旧 E1/E2 一致，支持折线/抛物线采样及 `STAGEEVOL=1` 增量，两端 dof1 固定与生命周期+PROFILE 拒绝；BridgeStudio `StagePrestressDef.profile` 校验并写 `.dat`，`build_beam_bridge(stage_tension_profile)` 用归一化 PARABOLIC/POLYLINE JSON 按跨采样并换算内核口径，`ModelDoc`/Streamlit 新增 `stage_tension_profile_json` 与中文校验，PSC 表按 PROFILE 重建束长。守卫 `verify_stage_tension_2d.py` 80/80（真实 2D 阶段 PROFILE vs 独立手算节点荷载对拍）、FEM `test_2d` 211/211、`test_tendon_profile_2d` 通过 | verify_stage_tension_2d.py | — | **B\*** |
| RELEASE3D | **三维梁端释放接入 ModelSpec3D / FEM `*RELEASE`（阶段 2 第七十五批）**：对标 Midas `FRAME-RLS`，支持三维 `BEAM` 的 `N/VY/VZ/T/MY/MZ` 静力凝聚（刚度、分布/自重、温度/无应力曲率、收缩初应变与杆端力恢复；释放端内力为 0，内铰零刚度转角无弯矩自动补零、有节点弯矩报错），仅线性静力与线性阶段；`BEAM7`/非线性/模态/屈曲显式拒绝。BridgeStudio `model_spec_3d.Release3D` + `ModelSpec3D.releases` 校验并输出 `*RELEASE`，默认空逐字不变；工作台 2D 释放表对 3D 不下发并提示入口。守卫 `cases/verify_beam_release.py` 本机 18/18（真实 3D 跨中内铰闭式挠度与释放端 `My=0` 对拍，无内核 exe 的 CI 13/13 跳过真跑）、FEM `test_3d` 204/204、`test_3d_nl` 124/124 | cases/verify_beam_release.py | — | **B\*** |
| RELEASE3DUI | **三维梁端释放前处理可达与 Midas 3D FRLS payload（阶段 2 第七十六批）**：`model_spec_3d.parse_release_3d_spec()` 统一解析 Release3D 数组/dict/JSON 并中文拒绝未知键/坏 JSON/旧 2D 分量/重复分量；`grillage_3d.build_box_grillage_3d(releases=...)` 与 `ModelDoc` `releases_json` 控件接入 Streamlit 参数面板，默认空零污染，与 JTG 车道活载互斥并拒绝不存在梁格单元；`midas_links.beam_release_payload` 扩展 3D `N/VY/VZ/T/MY/MZ` 的 7 位 `/db/FRLS` 标志（T/MY/MZ 位 3/4/5），同单元两端按位 OR 合并、拒绝 2D/3D 混合。守卫 `verify_beam_release.py` 本机 29/29 / 无 exe CI 23/23（含真实梁格释放 E1J My=0）、`verify_midas_links.py` 12/12；Midas API 当前不可用，仅离线 payload 契约，不宣称本体逐值对拍 | cases/verify_beam_release.py / cases/verify_midas_links.py | — | **B\*** |
| RELEASE3DLANE | **三维释放模型显式冲击活载与 `lane_impacts` 前处理入口（阶段 2 第七十七批）**：FEM `resolveLaneImpact3D()` 对含释放构型直接报错，不再静默按 1.0；显式 `IMPACT=1+μ≠1.0` 时 `scanLane3D()` 走支持释放的装配/杆端力恢复，可算 `*LANE_3D` 内力包络与完整状态影响线（释放端为 0，位移包络不计冲击）。`grillage3d` 允许释放+车道活载但缺省/1.0 冲击拒绝；`ModelDoc.FIELDS["grillage3d"]` 增 extra 控件 `lane_impacts`（默认空、不进 DEFAULTS），校验数值/数量/自动冲击边界。守卫 `verify_beam_release.py` 本机 35/35 / 无 exe CI 28/28（真实梁格释放+显式冲击活载基准非零→释放端≈0）、FEM `test_3d` 209/209、`test_3d_nl` 124/124；能力矩阵 427/427（`grillage3d` 23/25/0） | cases/verify_beam_release.py | — | **B\*** |
| RELEASE3DMODAL | **三维释放模型模态/屈曲凝聚与自动冲击恢复（阶段 2 第七十八批）**：FEM-Eigen `fem_3d.hpp` 新增 `beamReleaseTransform3D()`，以同一 12×12 释放变换 `C` 对刚度、Euler/Timoshenko 一致质量（Guyan `CᵀMC`）和一致几何刚度（恢复释放端位移求轴力后 `CᵀKgC`）做凝聚；`assembleStiffness3D(m,dm,allowBeamReleases)` 默认仍拒绝释放以保护非线性/稳定/索力优化路径，`computeNaturalFrequencies3D()` 与 `computeBucklingResult3D()/Factors` 走释放凝聚入口，带释放模型传外部切线 `Kt` 显式拒绝；`resolveLaneImpact3D()` 按释放模态基频自动求冲击，模态失败或无有效基频直接抛错不静默 1.0，显式 `IMPACT≠1.0` 仍可覆盖。BridgeStudio `grillage3d`/ModelDoc 允许释放模型留空或 `lane_impacts=1.0` 自动冲击，非 1.0 继续作显式覆盖，12 格默认 `.dat` 黄金哈希不变。守卫 `verify_beam_release.py` 本机 **36/36** / 无 exe CI **28/28**、FEM `test_3d` **216/216**、`test_3d_nl` **124/124**；能力矩阵 427/427、`verify_model_doc.py` 56/56、`verify_workbench_ui.py` 83/83、`verify_stage_tension_3d.py` 177/177 保持通过。边界：仅 BEAM 线性模态/线性屈曲；非线性、稳定路径、索力优化与 BEAM7 仍不支持释放；Midas API 不可用，未做 3D 本体逐值对拍 | cases/verify_beam_release.py | — | **B\*** |
| RELEASEACTION | **2D/3D 释放模型接入命名作用组合、释放端归零审计与自动冲击回显（阶段 2 第七十九批）**：`action_combinations_2d.py` / `action_combinations_3d.py` 校验 `BridgeSpec.releases` / `ModelSpec3D.releases`（不存在/非 BEAM/重复分量显式中文拒绝），结果仅在含释放模型时写入 `release_condensation`；在永久基准、各可变作用状态与组合包络上逐分量核查释放端 N/My/Vz（2D）或 N/Vy/Vz/T/My/Mz（3D）保持 0，残差超 `max(1e-7, 1e-9×同分量全局幅值)` 直接报错，无释放模型结果零污染。3D 释放模型车道活载进入命名组合按释放模态自动冲击，`release_condensation.live_lane_factors` 回显逐车道内核 `impact/factor`（2D 同口径）；2D/3D 工程 JSON/CLI、Streamlit 当前模型注入保留 `*RELEASE`，`action_combination_report.py` 作用表注/报告边界写清零值审计与冲击回显，报告只消费已算结果、不重新求解、不自动判定承载力或裂缝。守卫 `verify_action_combinations_2d.py` 本机 **32/32** / 无内核 CI **24/24**、`verify_action_combinations_3d.py` 本机 **36/36** / 离线 **23/23**、`verify_staged_action_combinations.py` 本机 **33/33** / 无内核 CI **24/24**、`verify_action_combination_report.py` **13/13**、`verify_action_combination_ui.py` **22/22**。边界：仅线性 BEAM 释放，非线性/稳定路径/BEAM7 仍拒绝；预计算车辆目标响应只登记释放配置、不做全梁端零值审计；Midas API 不可用，不宣称 Midas 3D 本体逐值对拍 | cases/verify_action_combinations_2d.py / cases/verify_action_combinations_3d.py / cases/verify_staged_action_combinations.py | — | **B\*** |
| TENDONPROFILELIFE | **2D 阶段束 PROFILE 与预应力生命周期联动（阶段 2 第八十批）**：FEM-Eigen `fem_2d.cpp::solveModel2DStages()` 解除生命周期对 PROFILE 阶段束的拒绝，放张/重新激活复用 `applyEquivPrestressLoads2D()` 的逐节点荷载分支：固定束 `-Pe/+Pe` 精确抵消/恢复，`STAGEEVOL=1` 束放张期间保留理论龄期状态且不追加增量、重新激活按当前龄期有效力恢复；2D 线性累计荷载与非线性正装均支持，`TENDON`/非线性 `AUTO`、两端 `dof1` 固定及倒拆仍拒绝；3D 线性/非线性原有 PROFILE 生命周期路径经回归确认。BridgeStudio `bridge_spec.py::BridgeSpec.validate_model` 与 `build_beam_bridge()`、`ModelDoc` 解除 2D `stage_tension_profile` 与 `stage_lifecycle` 互斥，曲线束可与 `LOSSREF`、`STAGEEVOL=1`、`PRESTRESS_OFF/ON` 同写；PSC 表按 PROFILE 重建离散束长、最终放张束标「最终已放张（不评估）」、重新激活束恢复比较。守卫 `cases/verify_stage_prestress_lifecycle.py` 本机 **111/111** / 无内核 CI **69/69**、FEM `test_2d` **218/218**、`test_3d` **223/223**、`test_3d_nl` **130/130**。边界：仍为等效荷载法，不建立真实钢束单元或钢束—混凝土逐阶段协同，不自动判定承载力或裂缝，不宣称 Midas 逐值对拍 | verify_stage_prestress_lifecycle.py | — | **B\*** |
| STAGETIMECOMB | **施工阶段徐变/收缩/阶段 DPHI 纳入命名作用组合永久基准 G（阶段 2 第八十一批）**：2D 接纳阶段 `StageCreepDef`/`StageShrinkageDef` 或模型龄期曲线 + 阶段 `TIME`，允许与 `STAGEEVOL=1`、`PRESTRESS_OFF/ON` 叠加；非 `STAGEEVOL` 正 `TIME` 必须有模型龄期曲线、有限不倒退，同阶段 `TIME` 与阶段徐变/收缩互斥，模型顶层 `*CREEP`/`*SHRINKAGE` 因阶段求解覆盖而显式拒绝。3D 多阶段接纳 `creep_phi`/`creep_chi`/`shrinkage_ecs` 与阶段 `creep_dphi`（有限、DPHI≥0）；继续拒绝非 `STAGEEVOL` 阶段 `TIME`、模型龄期曲线字段与 K0 耦合。阶段只解一次，最终累计 G 已含徐变/收缩/阶段龄期，温度/沉降/活载/附加荷载/追加永久分量在清除时变参数后的成桥弹性模型上瞬时增量求解，组合侧不重演时变；结果写 `base_time_effects`，计算书/UI 同源说明。守卫 `verify_staged_action_combinations.py` 本机 **40/40** / 无内核 CI **29/29**、`verify_action_combinations_2d.py` 本机 **32/32** / 无内核 **24/24**、`verify_action_combinations_3d.py` 本机 **36/36** / 无内核 **23/23**、`verify_action_combination_report.py` **14/14**、`verify_action_combination_report_3d.py` **15/15** | verify_staged_action_combinations.py | — | **B\*** |
| STAGEAGE3D | **3D 线性阶段龄期徐变与 JTG 收缩增量接入命名作用组合（阶段 2 第八十二批）**：FEM `fem_3d.hpp::solveModel3DStages()` 支持解析 `PHI0/T0/BETAH/POWER` 或 JTG `RH/H/HTH/FCM/T0/[TS]` 曲线，阶段 `TIME>0` 按 `Δφ=φ(t)−φ(t_prev)` 施加徐变松弛，`TIME` 优先于 `DPHI`，倒退显式拒绝；JTG 未显式给 `ECS=` 时按附录 C.1 施加逐阶段收缩增量并允许后续 Δφ 松弛，默认静态 `PHI/ECS` 与 `DPHI` 逐位不变。BridgeStudio `_model_age_curve_info_3d()` / `_time_effect_info_3d()` / `_validate_base_spec()` 接纳 3D 多阶段模型龄期曲线 + 阶段 `TIME`（全阶段 `TIME>0` 不倒退、同阶段 `TIME`/`DPHI` 互斥、解析/JTG 互斥、JTG 需理论厚度、`shrinkage_ts` 仅配 JTG，`k0_creep_couple` 仍拒绝），`_completion_base_3d()` 清空时变，`base_time_effects` 记 `age_curve`/`jtg_curve`/参数/阶段时间。守卫 `verify_staged_action_combinations.py` 本机 44/44 / 无内核 31/31、`verify_action_combinations_3d.py` 36/36 / 23/23；FEM `test_3d` 233/233、`test_3d_nl` 130/130。边界：不含 K0 耦合、非线性 3D 组合、钢束-混凝土协同或 Midas 逐值对拍 | verify_staged_action_combinations.py | — | **B\*** |
| STAGEAGEUI | **3D 梁格施工阶段龄期徐变/收缩前处理与工作台入口（阶段 2 第八十三批）**：`grillage_3d.parse_age_creep_params_3d()` 严格解析 `age_creep` JSON/对象（`PHI0` 解析曲线或 JTG `RH/FCM` 曲线，拒绝未知键/混用/非有限/负值）；`build_box_grillage_3d()` 新增 `creep_phi`/`creep_chi`/`shrinkage_ecs` 与 `age_creep`，默认全零不写 `*CREEP`/`*SHRINKAGE`/`TIME`，龄期曲线要求 `staged=True`、三阶段 `TIME>0` 不倒退、JTG 需 `creep_h>0`，生命周期追加阶段须给 `time`。`ModelDoc` 新增三个数值控件与 `age_creep_json` 文本控件，中文校验、工程 JSON 往返、默认 `.dat` 零污染；`result_3d.stage_time_effect_note()` 同步线性 3D 阶段说明。守卫 `cases/verify_stage_creep_3d.py` 本机 **14/14** / 无内核 CI **11/11**，`verify_model_doc.py` 56/56、`verify_workbench_ui.py` 83/83、能力矩阵 429/429。边界：不含 K0 耦合、非线性 3D 组合、钢束-混凝土逐阶段协同或 Midas 逐值对拍 | verify_stage_creep_3d.py | — | **B\*** |
| STAGEAGE2D | **2D 梁桥施工阶段龄期徐变/收缩前处理与工作台入口（阶段 2 第八十四批）**：`bridge_spec.build_beam_bridge()` 新增 `age_creep`（复用严格 JSON，`PHI0` 解析曲线或 JTG `RH/FCM` 曲线）与 `creep_t_end`，非逐跨自动生成加载/读数两阶段、逐跨自动填 `TIME=t0+i×7` 并追加最终读数阶段，生命周期追加阶段须给正 `time`；默认零污染。`ModelDoc` beam_bridge 新增 `creep_t_end` 与 `age_creep_json` 控件、中文校验、工程 JSON 往返；真实 2D PHI0/JTG 位移与命名组合 G/增量对拍。守卫 `cases/verify_stage_creep_2d.py` 本机 **11/11** / 无内核 CI **9/9**，能力矩阵 431/431（beam_bridge 22/23/0）、`verify_model_doc.py` 56/56、`verify_stage_tension_2d.py` 80/80、`verify_prestress_loss_2d.py` 358/358。边界：不做阶段级 StageShrinkageDef 自动生成、真实钢束协同或 Midas 逐值对拍 | verify_stage_creep_2d.py | — | **B\*** |
| STAGETEMPCOMB | **施工阶段温度梯度纳入命名作用组合永久基准 G（阶段 2 第八十五批）**：2D 阶段模型（Stage2D.temp_profiles）与 3D 多阶段模型（Stage3D.temp_profiles）接纳规范折线阶段温度，逐条校验 T1/T2/A/B/H 有限、A>0、B=0 或不小于 A 且至少命中本阶段一个已激活 BEAM；3D 单阶段阶段温度、2D/3D 顶层温度、阶段支座增减、索张拉、CE 覆盖、K0、非 BEAM/非线性仍拒绝。阶段求解器只解一次，最终累计 G 已含阶段温度（2D 累计平衡、3D 阶段增量）；可变温度作用在清除阶段温度与时变参数后的成桥弹性结构上独立增量；结果写 base_temperature_effects（profile_count/stage_count/stage_ids/profiles.resolved_element_count/T1/T2/A/B/H），报告表注/边界、UI、工程 JSON/CLI 与 3D 车辆响应同源透传。真实 2D/3D 核阶段温度 G/增量与 3D 释放端归零对拍。守卫 verify_staged_action_combinations.py 本机 52/52、无内核 CI 36/36，verify_action_combinations_3d.py 37/37、verify_action_combinations_2d.py 32/32、组合报告 15/15 与 16/16、组合 UI 22/22 | verify_staged_action_combinations.py | — | **B\*** |
| STAGEBOUNDCOMB | **2D 阶段支座增减进入命名作用组合永久基准 G（阶段 2 第八十六批）**：`action_combinations_2d.py::_validate_staged_base_2d()` 接纳 `Stage2D.added_boundaries`/`removed_boundaries`，按内核阶段局部语义校验节点/DOF/重复项/基础引用与同阶段替换，写 `base_stage_boundary_changes` 审计；阶段只解一次，最终累计 G 已含全部阶段支座变换与新增约束 VALUE；`_completion_base_2d()` 只应用最终阶段增减到基础约束（前序临时支座不累计带入）并归零约束值，可变作用在最终约束构型上增量求解，组合侧不重演阶段支座变换；报告表注/边界、UI、工程 JSON/CLI 同源。3D `Stage3D` 无阶段支座变换字段，本批不改 3D。真实 2D 阶段支座增减 G/增量/包络对拍（G 差 `1.36e7`、误用原基础约束差 `1.49e3`）。守卫 `verify_staged_action_combinations.py` 本机 **55/55** / 无内核 CI **38/38**、`verify_action_combinations_2d.py` 32/32、组合报告 16/16、组合 UI 22/22 | verify_staged_action_combinations.py | — | **B\*** |
| STAGEBOUND3D | **3D 阶段支座增减进入命名作用组合与 3D 内核/前处理（阶段 2 第八十七批）**：FEM `fem_3d.hpp` 新增 `*STAGE_BOUNDARY`/`*STAGE_UNBOUNDARY`、`stageConstraints3D()`，线性和非线性正装按阶段局部语义装配，`finalStageModel3D()` 用最终阶段约束且值归零，倒拆显式拒绝；BridgeStudio `StageBoundary3D`/`Stage3D` 增字段、`.dat` 与建模校验；`action_combinations_3d.py` 接纳 3D 多阶段阶段支座增减，写 `base_stage_boundary_changes`，`_completion_base_3d()` 最终约束清零值；报告/UI/JSON/CLI/车辆响应同源。FEM `test_3d` **242/242**、`test_3d_nl` **132/132**；组合守卫本机 **58/58** / 无内核 CI **40/40**，真实 3D 阶段支座 G 差 `3.55e6`；键位 45/45、3D 契约 50/50、ModelDoc 56/56、梁格 13/13 | verify_staged_action_combinations.py | — | **B\*** |
| STAGEUNLOAD3D | **3D 施工阶段卸荷进入正装/倒拆/屈曲与命名作用组合审计（阶段 2 第八十八批）**：FEM `fem_3d.hpp` 新增 `*STAGE_UNLOAD`（`NODE/DOF`，`ELEM=` 拒绝），线性增量按被卸除累计值相反数叠加，非线性 `loadSum` 同步移除；`buildStageCumulative3D()` 与 `finalStageBucklingModel3D()` 消费卸荷，3D 线性/非线性正装与倒拆一致。BridgeStudio `StageUnload3D`/`Stage3D.unloads`、`.dat`、双通道校验；`action_combinations_3d.py` 3D 多阶段接纳并写 `base_stage_unloads` 审计（cleared 实际清除累计值），3D 单阶段拒绝；报告/UI/JSON/CLI/车辆响应同源。FEM `test_3d` **249/249**、`test_3d_nl` **134/134**；组合守卫本机 **61/61** / 无内核 CI **42/42**（真实 G 差 `5e4`、末态残差 `<1e-6`），3D 组合 37/37、键位 45/45、报告 16/16、UI 22/22 | verify_staged_action_combinations.py | — | **B\*** |
| STAGEUNLOADFE | **2D/3D 阶段卸荷前处理与 ModelDoc/工作台入口（阶段 2 第八十九批）**：`bridge_spec.parse_stage_unloads_2d()` / `model_spec_3d.parse_stage_unloads_3d()` 严格解析 JSON（2D 支持 elems 或 node/dofs 1~3；3D 仅 NODE/DOF，dofs 1~7，`elems` 拒绝）；`build_beam_bridge(stage_unloads=...)` 与 `build_box_grillage_3d(stage_unloads=...)` 在阶段序列确定后挂接 `unloads`，校验阶段/节点/单元存在与重复项；`ModelDoc` 新增 `stage_unloads_json` 控件、`_bridge_param_checks()` / `_grillage3d_unload_checks()` 校验、工程 JSON 往返与默认零污染。守卫 `cases/verify_stage_unload.py` 本机 **20/20** / 无内核 CI **18/18**（真实 2D 直接删载 diff `2.81e4`、真实 3D 显式反向卸载荷载 diff `1.65e4`）；能力矩阵 431/431（`beam_bridge` 22/24/0、`grillage3d` 26/30/0）、ModelDoc 56/56、工作台 83/83、opt-in 155/155 | verify_stage_unload.py | — | **B\*** |
| STAGEUNLOAD2D | **2D 阶段卸荷纳入命名作用组合审计与计算书（阶段 2 第九十批）**：`action_combinations_2d.py::_validate_staged_base_2d()` 接纳 `Stage2D.unloads`（node/dofs 或 elems），校验节点/DOF 1~3/单元/重复项/互斥写法；按 2D 内核累计口径写 `base_stage_unloads` 审计（changes、cleared 累计节点值与单元荷载条数、total_unloaded_dofs/elems、final_nodal_load_dof_count、final_elem_load_count）；阶段只解一次，最终 G 已含卸荷，成桥增量无阶段/阶段荷载，组合侧不重演。结果 JSON/CLI 透传，报告表注/边界与 UI 支持 `单元 1,2` / `N5/DOF2`。守卫 `verify_staged_action_combinations.py` 本机 **63/63** / 无内核 CI **43/43**（真实 2D 卸荷 `diff=2.81e4` 直接删载对拍），`verify_action_combination_report.py` **17/17**、2D 组合 32/32、3D 组合 37/37、报告 16/16、UI 22/22 | verify_staged_action_combinations.py | — | **B\*** |
| STAGEELEM3D | **3D 线性阶段单元分布荷载与 ELEM 卸荷接入 BridgeStudio 前处理/工作台/命名组合（阶段 2 第九十二批）**：`StageElemLoad3D`/`Stage3D.elem_loads` 与 `StageUnload3D.elems`、`.dat` 输出与双通道校验；`parse_stage_elem_loads_3d()` / 扩展 `parse_stage_unloads_3d()`、`build_box_grillage_3d(stage_elem_loads=...)`、`ModelDoc.stage_elem_loads_json`；`action_combinations_3d.py` 写 `base_stage_elem_loads` 并扩展 `base_stage_unloads`，报告/UI/车辆响应同源。守卫 `verify_stage_elem_load.py` 本机 **10/10** / 无内核 **9/9**、`verify_stage_unload.py` 20/20、`verify_staged_action_combinations.py` 本机 **65/65** / 无内核 **44/44**、组合报告 18/18、键位 45/45 | verify_stage_elem_load.py / verify_staged_action_combinations.py | — | **B\*** |
| STAGELOADAUDIT | **2D/3D 施工阶段节点荷载与 2D 阶段单元分布荷载审计闭环（阶段 2 第九十三批）**：`action_combinations_2d.py` 校验 `Stage2D.loads`/`Stage2D.elem_loads` 并写 `base_stage_loads`/`base_stage_elem_loads`；`action_combinations_3d.py` 校验 `Stage3D.loads` 并写 `base_stage_loads`；结果 JSON/CLI 透传，报告表注/边界与 UI 支持 `N3/DOF2=-1000` 与 `单元 1,2`。守卫 `verify_staged_action_combinations.py` 本机 **66/66** / 无内核 **45/45**、组合报告 **19/19**、2D 组合 32/32、3D 组合 37/37、组合 UI 22/22 | verify_staged_action_combinations.py | — | **B\*** |
| STAGEGRAV3D | **3D 线性阶段重力/自重原生化、倒拆/屈曲同步与杆端内力修复（阶段 2 第九十四批）**：FEM `*STAGE_GRAVITY` / `*STAGE_SELF_WEIGHT` 原生重力与增量显式自重（自动密度自重每单元只计一次），`GravityLoad3D` 进入线性正装、倒拆累计快照与屈曲参考荷载；`StageResult3D` 携带 `elemLoads`/`gravityLoads` 使成桥/阶段杆端内力扣固端力（修复阶段分布荷载漏扣）。BridgeStudio 新增 `StageGravity3D`/`StageSelfWeight3D`、严格 JSON 解析、`grillage_3d`/ModelDoc 控件与双通道校验；命名组合写 `base_stage_gravity`/`base_stage_self_weights` 审计并透传报告/UI/车辆响应。FEM `test_3d` 270/270、`test_3d_nl` 138/138；守卫 `verify_stage_gravity.py` 本机 **16/16** / 无内核 **14/14**、`verify_staged_action_combinations.py` 本机 **68/68** / 无内核 **46/46**、组合报告 20/20、键位 45/45 | verify_stage_gravity.py / verify_staged_action_combinations.py | — | **B\*** |
| STAGETEMP3D | **3D 线性阶段均匀/逐单元温度原生化与审计（阶段 2 第九十五批）**：FEM `*STAGE_TEMPERATURE` / `*STAGE_ELEMENT_TEMPERATURE` 本阶段增量温度，`StageResult3D` 携带阶段温度使成桥/阶段杆端内力回扣热固端力，非 BEAM 包络扣热应变；BridgeStudio 新增 `StageElemTemp3D`、严格 JSON 解析、`grillage_3d`/ModelDoc 控件、自动补 ALPHA/H 与双通道校验；命名组合写 `base_stage_temperatures` 审计并透传报告/UI/车辆响应。FEM `test_3d` 280/280、`test_3d_nl` 140/140；守卫 `verify_stage_temperature.py` 本机 **17/17** / 无内核 **14/14**、`verify_staged_action_combinations.py` 本机 **70/70** / 无内核 **47/47**、组合报告 21/21、键位 45/45 | verify_stage_temperature.py / verify_staged_action_combinations.py | — | **B\*** |
| NONSTAGE3D | **3D 非阶段静力模型顶层荷载经主链输出闭环（阶段 2 第九十六批）**：FEM `solveModel3DStages()` 对无 `*STAGE` 模型自动静态回退并包装单阶段 `StageResult3D`，成桥位移、六分量杆端力、阶段/梁包络与活载不再静默全零，并与等价阶段模型逐值对拍；BridgeStudio 新增 `LOAD3D_STAGE_REJECT` 预检/导出拦截含阶段顶层分布/重力/自重混用，`mct_load_transfer.py` 保留阶段/Midas 导入折算通道。FEM `test_3d` 285/285、`test_3d_nl` 140/140；守卫 `verify_nonstage_static_3d.py` 本机 **7/7** / 无内核 **2/2**、`verify_truss_dual_load.py` 10/10、`verify_staged_action_combinations.py` 70/70、能力矩阵 **433/433** | verify_nonstage_static_3d.py / verify_truss_dual_load.py | — | **B\*** |
| MCTRIGIDLINK | **Midas *RIGIDLINK 主从刚体约束与 MCT 导入闭环（阶段 2 第九十七批）**：`midas_link_transfer.rigid_link_equations()` 按六位 DOF 与米制坐标生成 `u_s=u_m+θ×r`、`θ_s=θ_m` 的罚函数 `*CE`，`mct_io._parse_rigidlinks()` 解析 `*RIGIDLINK`（支持 `1to5`/`7to33`、单位换算、非法输入 errors）并从 losses 移入已消费段；`model_spec_3d.validate_model_3d()` 修复 `edof>3` 离散节点 CE 6 DOF 校验。新守卫 `verify_mct_rigidlink.py` 本机 **13/13** / 无内核 **11/11**、`verify_mct_io.py` 91/91、`verify_midas_links_3d.py` 35/35、能力矩阵 **435/435** | verify_mct_rigidlink.py / verify_mct_io.py | — | **B\*** |
| MCTFRAMERLS | **Midas MCT *FRAME-RLS 梁端释放导入（阶段 2 第九十八批）**：`mct_io._parse_frame_releases()` 解析 `ELEM_LIST, FLAG-i / FLAG-j` 两行记录，六位旗标映射局部 `N/VY/VZ/T/MY/MZ`；支持 `1to5`、重复声明并集合并，部分刚接非零值/非法旗标/非 BEAM/奇数行进入 errors，`*FRAME-RLS` 不再列 losses；复用 FEM 3D `*RELEASE` 静力凝聚。新守卫 `verify_mct_frame_release.py` 本机 **10/10** / 无内核 **7/7**，本地 `frame_b.mct` 3J/4I My 铰可求解；`verify_mct_io.py` 91/91、`verify_midas_links_3d.py` 35/35、能力矩阵 **435/435** | verify_mct_frame_release.py / verify_mct_io.py | — | **B\*** |
| MCTELASTICLINK | **Midas MCT *ELASTICLINK GEN/RIGID 导入（阶段 2 第九十九批）**：`mct_io._parse_elasticlinks()` 兼容真实 21 字段与旧格式；GEN 非零刚度→SPRING、R_SD*=YES→等值 CE，RIGID→6 条 CE；平动/转动刚度按 force/length 与 force×length 分别换算；TENS/COMP/ANGLE/bSHEAR/负刚度/未知节点 errors，`*ELASTICLINK` 不再列 losses。新守卫 `verify_mct_elasticlink.py` 本机 **9/9** / 无内核 **6/6**，真实内核并联弹簧与 RIGID 悬臂闭式解通过；`verify_mct_io.py` 91/91、`verify_midas_links_3d.py` 35/35、能力矩阵 **435/435** | verify_mct_elasticlink.py / verify_mct_io.py | — | **B\*** |
| MCTSPRING | **Midas MCT *SPRING 点弹簧支座导入（阶段 2 第一百批）**：`mct_io._parse_springs()` 将 NODE, LINEAR, SDx..SRz, GROUP, FROMTYPE, EFFAREA, Kx..Kz 与旧无类型格式转为 `Boundary3D(k)` → `*BOUNDARY K=`；平动 force/length、转动 force×length 分开换算，支持 `1to2`；非 LINEAR/负值/非有限/未知节点/非零附加/F_SD 新格式/冲突重复进入 errors，`*SPRING` 不再列 losses。新守卫 `verify_mct_spring.py` 本机 **9/9** / 无内核 **8/8**，真实内核并联弹簧闭式解通过；能力矩阵 **437/437**、Midas 差距 **61/61** | verify_mct_spring.py / verify_mct_io.py | — | **B\*** |
| MCTOFFSET | **Midas MCT *OFFSET 梁端刚域/节点偏心导入（阶段 2 第一百零一批）**：`mct_io._parse_offsets()` 支持 GLOBAL 与 ELEMENT/LOCAL，创建偏移节点 + 刚体 CE、BEAM 端点改接偏移点；ELEMENT `L=L0-RGDi-RGDj`，KN/MM 换算、释放/刚接/弹性连接/点弹簧共存；负偏移/零长度/非 BEAM/冲突重复 errors，`*OFFSET` 不再列 losses。新守卫 `verify_mct_offset.py` 本机 **9/9** / 无内核 **7/7**；Midas 差距 **62/62**、能力矩阵 **439/439** | verify_mct_offset.py / verify_mct_io.py | — | **B\*** |
| MCTNODALMASS | **Midas MCT *NODALMASS 节点质量导入（阶段 2 第一百零二批）**：`mct_io._parse_nodal_masses()` 将 NODE_LIST,mX,mY,mZ,rmX,rmY,rmZ 转为 FEM 逐自由度 MASS；平动 force/length→kg、转动 force×length→kg·m²，零质量自由、支持 1to2；负值/非有限/未知节点/缺字段/冲突重复 errors，`*NODALMASS` 不再列 losses。新守卫 `verify_mct_nodalmass.py` 本机 **8/8** / 无内核 **6/6**，真实模态频率 225.079079 Hz 命中闭式解；Midas 差距 **63/63**、能力矩阵 **441/441** | verify_mct_nodalmass.py / verify_mct_io.py | — | **B\*** |
| MCTEXPORTROUNDTRIP | **MCT *SPRING/*FRAME-RLS 导出往返与 canonical 弹性支承分离（阶段 2 第一百零三批）**：`to_canonical()` 分离 `boundary_conditions`/`spring_boundaries`/`releases`，修复弹性支承误写硬约束；`write_mct_from_canonical()` 写 `*SPRING LINEAR` 与两行 `*FRAME-RLS` 可回读；非零基准位移 warning 不导出，ANSYS/Abaqus 不再误固定并明示边界。新守卫 `verify_mct_export_support_release.py` 本机 **8/8** / 无内核 **6/6**、真实弹簧-悬臂闭式解与往返一致；导出格式 34/34、MCT 91/91、Midas 差距 **64/64**、能力矩阵 **443/443** | verify_mct_export_support_release.py / verify_export_formats.py | — | **B\*** |
| MCTSTAGE | **Midas MCT `*STAGE` 施工阶段/结构组/荷载组/边界组导入（阶段 2 第一百零四批）**：`mct_io._parse_stage_blocks()`/`_build_mct_stages()` 解析 `*GROUP`+`AELEM/DELEM`、`ABNDR/DBNDR`、`ALOAD/DLOAD`，展开为 `Stage3D` 激活/钝化、逐阶段 `removed_boundaries` 与增量节点/单元荷载；`*SELFWEIGHT` 转 ρ·A·g 阶段单元荷载并支持 DLOAD 反号卸荷，重叠组互不干扰，延迟单元自动承接；BEAMLOAD 统一 force/length，修复 N/mm→N/m；`*CPOSECT4CS`/`*STAGE-CTRL`/`*ANAL-CTRL`/ORIGINAL/REDIST/STEP 显式 losses。新守卫 `verify_mct_stage.py` 本机 **31/31** / 无内核 **22/22**，真实内核阶段前缀/边界组增删/闭式解通过；MCT 91/91、Midas 差距 **65/65**、能力矩阵 **445/445** | verify_mct_stage.py / verify_mct_io.py | — | **B*** |
| MCTDISCRETEEXPORT | **MCT 离散单元 `*NODALMASS`/`*ELASTICLINK GEN` 导出往返与 canonical 过滤（阶段 2 第一百零五批）**：修复 `to_canonical()` 把 MASS/SPRING 默认成 BEAM3D、写出零长度 BEAM 与假截面；连续杆系与离散族分离，MASS→nodal_masses→*NODALMASS（edof=0 三平动），SPRING→elastic_links→*ELASTICLINK GEN（edof=0 UY/DOF2，平动/转动分别 N/m 与 N·m/rad）；CE 占位 MASS/DAMP/INERTER 过滤并告警，ANSYS/Abaqus 不生成伪离散单元。新守卫 `verify_mct_discrete_roundtrip.py` 本机 **22/22** / 无内核 **18/18**，真实内核静力/模态往返一致；导出 34/34、MCT 91/91、Midas 差距 **66/66**、能力矩阵 **447/447** | verify_mct_discrete_roundtrip.py / verify_export_formats.py | — | **B*** |
| MCTBEAMLOADEXPORT | **MCT `*BEAMLOAD` 导出与阶段分布荷载/卸荷汇总（阶段 2 第一百零六批）**：`export_formats._collect_element_loads()` 展开顶层区间并累加 `Stage3D.elem_loads`，先处理 `StageUnload3D` 节点/单元卸荷并修复 CLOAD 重加双写；MCT 写 `*LOAD-GROUP`/`*STLDCASE`/`*BEAMLOAD UNILOAD`（GX..LZ、梯形 q1/q2）；无阶段导入保留 `StageElemLoad3D`/`StageGravity3D` 原生上下文，杆端内力扣固端力正确。新守卫 `verify_mct_beamload_export.py` 本机 **18/18** / 无内核 **13/13**，真实内核 GZ/LY、MY 释放梁、阶段卸荷往返一致；MCT 91/91、导出 34/34、Midas 差距 **67/67**、能力矩阵 **449/449** | verify_mct_beamload_export.py / verify_export_formats.py | — | **B*** |
| MCTTEMPERATURE | **MCT 温度荷载 `*SYSTEMPER`/`*ELTEMPER`/`*THERGRAD` 导入导出（阶段 2 第一百零七批）**：`mct_io._parse_mct_temperatures()` 读取 STRUCTYPE 初始温度，SYSTEMPER/ELTEMPER final−initial→温差、THERGRAD BEAM 局部 z 梯度（bUSEHZ=NO/YES），材料 THERMAL→ALPHA、梯度梁高→Element.h；纯温度保留顶层，静态+温度进单阶段原生温度。导出材料 THERMAL、独立 TEMP 工况与三段温度，全局均温+单元覆盖归一为全单元 ELTEMPER。NDTEMPER/BSTEMPER、多工况、混用、板/TY、未知 H、STAGE+温度显式 losses。新守卫 `verify_mct_temperature.py` 本机 **22/22** / 无内核 **19/19**，真实固定梁轴力 -480000 N/端矩 -4800 N·m；MCT 91/91、导出 34/34、Midas 差距 **68/68**、能力矩阵 **451/451** | verify_mct_temperature.py / verify_export_formats.py | — | **B*** |
| MCTTENDON | **MCT 钢束 `*TDN-PROPERTY`/`*TDN-PROFILE`/`*TDN-PRESTRESS` 直线束导入（阶段 2 第一百零八批）**：`mct_io._parse_mct_tdn_properties()` 区分旧版 13 列与 Civil NX 25 列（含 RM/FPK，兼容省略行尾默认），AREA→m²、US/YS/FPK→Pa、腱材 E 取 MCT 材料；`_parse_mct_tdn_profiles()` 将 STRAIGHT 3D/AXIS=X/零旋转/共线 SPLINE（含 IP 平移）转 `TendonDef(POLYLINE)`；`_parse_mct_tdn_prestress()` 在 STRESS/FORCE 两端相等时换算恒定 P，由 `_parse_mct_tendons()` 写单阶段 `Stage3D.prestress` 逐节点 PROFILE，与静态荷载/温度共存。CURVE/2D/ROUND/非共线/旋转/典型束复制/脱粘/传递长度/固定切线/横桥向变化/不等或单端张拉/`*STAGE`+`*TDN-*` 显式 losses，坏引用/非法数值进入 errors；`export_formats.to_canonical()` 对尚未导出的钢束/预应力显式 warning。新守卫 `verify_mct_tendon.py` 本机 **45/45** / 无内核 **40/40**，真实 FEM 3D 闭式解与 `t_beam_30m.mct` 25 束导入通过；MCT 91/91、导出 34/34、Midas 差距 **69/69**、能力矩阵 **453/453** | verify_mct_tendon.py / verify_export_formats.py | — | **B*** |
| MCTTENDONEXPORT | **MCT 直线钢束 `*TDN-PROPERTY`/`*TDN-PROFILE`/`*TDN-PRESTRESS` 导出往返（阶段 2 第一百零九批）**：`export_formats.to_canonical()` 新增 `tendons`/`loads.prestress`/`prestress_context`；`mct_io._mct_tendon_export()` 校验单阶段直线 `TendonDef(POLYLINE)` + `Prestress3D`，写 25 列 `*TDN-PROPERTY`、共线 SPLINE `*TDN-PROFILE`、`FORCE/JACKING=BOTH` 的 `*TDN-PRESTRESS` 与 PS/PSG 工况（冲突自动 PS2/PSG2）；无匹配腱材时补写仅被属性引用的 MCT 材料，`export_all()` 明示 ANSYS/Abaqus 不生成预应力；曲线/非共线/PROFILE 或 P 不一致/loss/LOSSREF/生命周期/多阶段/缺属性/缺单元均 warning 拒导。新守卫 `verify_mct_tendon_export.py` 本机 **27/27** / 无内核 **24/24**，真实 FEM 往返位移/六分量差 0；本地 `t_beam_30m.mct` 25 束回读 P 全一致、预压上拱增量差 3e-8 m、轴力差 0；MCT 91/91、导出 34/34、Midas 差距 **70/70**、能力矩阵 **455/455** | verify_mct_tendon_export.py / verify_export_formats.py | — | **B*** |
| MCSPDISP | **Midas MCT `*SPDISP` 支座强制位移导入导出（阶段 2 第一百一十批）**：`mct_io._parse_mct_spdisp()` 解析 `NODE_LIST, FLAG, Dx..Rz, GROUP`，平动按长度单位换算、转动保持 rad；未在 `*CONSTRAINT` 出现的指定 DOF 自动补刚性支承，并与既有约束按值拆成连续同值 `Boundary3D.value`；`_mct_rigid_boundaries()` 对含非零位移的节点整体写 `*SPDISP`、全零保持旧 `*CONSTRAINT`，纯沉降模型声明 `*STLDCASE`/`*USE-STLD`；多工况、`*STAGE`、`*LOCALAXIS`、与 `*SPRING` 同 DOF 重叠、FLAG 误用与冲突重复均显式 losses/errors。新守卫 `verify_mct_spdisp.py` 本机 **31/31** / 无内核 **27/27**，真实 FEM 3D 悬臂闭式解与 MCT 往返位移/六分量差 0；Midas 差距 **71/71**、能力矩阵 **457/457** | verify_mct_spdisp.py / verify_mct_io.py | — | **B*** |
| MCSTAGEEXPORT | **Midas MCT `*STAGE` 施工阶段导出回写（阶段 2 第一百一十一批）**：`export_formats.to_canonical()` 新增 `stages`；`mct_io._mct_stage_export()` 将多阶段线性非时变子集写成 `*GROUP`/`*BNDR-GROUP`/`*CONSTRAINT`/`*LOAD-GROUP`/`*STLDCASE`/`*USE-STLD`/`*STAGE`，每阶段增量节点/单元荷载独立成组，AELEM/DELEM、ABNDR/DBNDR、ALOAD 可回读；单阶段保持旧静态零污染；卸荷、重力/自重、温度、龄期、新增支座、强制位移、预应力、非 BEAM 分布荷载、未激活节点、同节点不同 DOF 启停、钝化后再激活或节点重入均显式回退静态并告警。新守卫 `verify_mct_stage_export.py` 本机 **33/33** / 无内核 **26/26**，真实 FEM 3D 阶段闭式解与 MCT 往返位移/六分量差 0；Midas 差距 **72/72**、能力矩阵 **459/459** | verify_mct_stage_export.py / verify_mct_stage.py | — | **B*** |
| MCRIGIDLINKEXPORT | **Midas MCT `*RIGIDLINK` 主从刚体约束导出回写（阶段 2 第一百一十二批）**：`mct_io._parse_rigidlinks()` 在生成的 `*CE` 上保留仅内存可见的 `source` 元数据（主节点/六位 DOF/从节点/组名，不写 `.dat`、不进 JSON）；`export_formats._collect_rigid_links()` 仅按该来源标记复原 `rigid_links`，并用当前节点坐标重算 CE 逐项校验，改坐标/改删 CE 或不一致时拒导并告警，不把 `*OFFSET`/`*ELASTICLINK RIGID`/一般 CE 误判为刚接；`write_mct_from_canonical()` 写 `*RIGIDLINK`，ANSYS/Abaqus 与 `export_all()` 明示不生成刚体主从约束。新守卫 `verify_mct_rigidlink_export.py` 本机 **23/23** / 无内核 **20/20**，真实 FEM 3D 悬臂+刚臂闭式解与 MCT 往返差 0；Midas 差距 **73/73**、能力矩阵 **461/461** | verify_mct_rigidlink_export.py / verify_mct_rigidlink.py | — | **B*** |
| MCOFFSETEXPORT | **Midas MCT `*OFFSET` 梁端刚域/节点偏心导出回写（阶段 2 第一百一十三批）**：`mct_io._parse_offsets()` 在修改后的 BEAM 端点与刚域 CE 上保留仅内存来源（原始/偏移节点、GLOBAL 向量/ELEMENT 标量、类型、组名，不写 `.dat`/JSON）；`export_formats._collect_offsets()` 校验端点、节点坐标、标量/向量、CE 与外部引用后输出 `beam_offsets`；`write_mct_from_canonical()` 还原原始节点/梁端点并写 `*OFFSET`，与 `*FRAME-RLS` 共存，含刚域的多阶段模型回退静态并告警；去标记/改坐标/改删 CE/外部冲突/非法 canonical 均拒写。新守卫 `verify_mct_offset_export.py` 本机 **33/33** / 无内核 **29/29**，真实 FEM 3D 偏移悬臂闭式解与 MCT 往返差 0；Midas 差距 **74/74**、能力矩阵 **463/463** | verify_mct_offset_export.py / verify_mct_offset.py | — | **B*** |
| MCELASTICLINKEXPORT | **Midas MCT `*ELASTICLINK` GEN/RIGID 导出回写（阶段 2 第一百一十四批）**：`mct_io._parse_elasticlinks()` 在 SPRING/CE 上保留仅内存来源（iLINK/节点/GEN-RIGID/R_SD/换算后刚度/DR/组名）；`export_formats._collect_elastic_links()` 校验后输出 `mct_elastic_links`，保留旧 `elastic_links` 聚合与未标记弹簧；`write_mct_from_canonical()` 按原 GEN/RIGID、R_SD、iLINK、DR、组名写 `*ELASTICLINK`，支持混合 GEN、多行、KN,MM 和旧无 iLINK 格式；改删 SPRING/CE、元数据冲突及非法 canonical 拒写并告警。新守卫 `verify_mct_elasticlink_export.py` 本机 **37/37** / 无内核 **34/34**，真实 FEM 3D TRUSS+GEN 与 RIGID ELNK 闭式解及 MCT 往返一致；Midas 差距 **75/75**、能力矩阵 **465/465** | verify_mct_elasticlink_export.py / verify_mct_elasticlink.py | — | **B*** |
| VEHEQSTATIC | **3D 移动荷载控制轮位 → 等效静力节点荷载（阶段 2 第五十五批）**：`surface_load_3d.vehicle_nodal_loads` 按双线性形函数分配轮载（含接触面积分点、面外轮载单列），`solver_3d` 对单车辆/同步并排控制位置生成 `equivalent_static_loads`，独立纵向组不合成单一静力轮位；`result_3d/report_3d` 新增汇总/明细表进入 HTML/DOCX/CSV；加权响应与扫描极值一致。守卫 `verify_surface_vehicle_3d.py` 40/40、`verify_surface_vehicle_pipeline_3d.py` 58/58 | verify_surface_vehicle_3d.py / verify_surface_vehicle_pipeline_3d.py | — | **B\*** |
| MIDASGROUP2D | **Midas 移动荷载 → 2D 多车道车辆分组（阶段 2 第五十四批）**：`build_line_group/build_line_groups/build_moving_load_line_groups` 转 `MVHL+MVLDtr` 为 `MovingLoadLaneGroup2D`；显式 `lane_ids`/`lane_indices`，支持 independent/synchronous、BOTH 展开与工作台 groups JSON 往返，不写 `.dat`；只做数据口径转换、不调用 Midas API。守卫 `verify_midas_moving_load.py` 74/74 | verify_midas_moving_load.py | — | **B\*** |
| VEHTRACER2D | **2D 多车道分组 Tracer 表与同源曲线图（阶段 2 第五十三批）**：`vehicle_group_tracer_table` + `vehicle_group_tracer` PNG；同步组同 s 合计与逐车道曲线并标极值，独立组逐车道曲线+独立叠加 max/min 水平包络、不伪造合计；只读已算表并进报告/HTML/DOCX/CSV/工作台。守卫 `verify_vehicle_load_2d.py` 69/69、`verify_workbench_ui.py` 83/83 | verify_vehicle_load_2d.py / verify_workbench_ui.py | — | **B\*** |
| VEHGROUP2D | **2D 多车道车辆分组（阶段 2 第五十二批）**：`MovingLoadLaneGroup2D` 支持 independent（逐车道独立纵向最不利求和）与 synchronous（同方向/步长/速度、同 s 线性叠加）；同步组全车道完整 N/M/V 时出跨车道并发状态/应力，缺一条只出标量；`BridgeSpec.moving_load_groups` Python-only，`vehicle_group_envelope_table` 入报告/CSV/工作台；工作台 `moving_load.groups` JSON 入口。守卫 `verify_vehicle_load_2d.py` 67/67、`verify_workbench_ui.py` 83/83 | verify_vehicle_load_2d.py / verify_workbench_ui.py | — | **B\*** |
| LANEVEH2D | **2D 车辆列阵按 lane 读取多车道影响线（阶段 2 第五十一批）**：`MovingLoadCase2D.lane` 默认 1，`apply_vehicle_cases` 按工况读取 `_influence_lane<N>.txt`，完整状态摘要表标车道；缺失任一引用车道文件显式 skipped（`no_influence_file`/`missing_lane_influence`）；Midas 2D 转换与工作台保留 lane；单工况只选一车道。守卫 `verify_vehicle_load_2d.py` 61/61（含真实内核双车道文件） | verify_vehicle_load_2d.py | — | **B\*** |
| SYNCSURF3D | **3D 固定横向多目标同位置并发状态与负值 Tracer 修正（阶段 2 第五十批）**：`surface_load_3d.surface_state_effects/surface_state_effect_states` 在固定横向单车辆/同步并排且目标齐备时按同一车头 x 组装并发状态，可转 EffectState 或施加显式线性泛函；`solver_3d` 消费已算 effects 不重扫，`result_3d/report_3d` 新增 `surface_vehicle_state_table` 与独立小节；独立车道组/横向扫描/目标不齐拒绝伪并发；修复负值影响面 Tracer 夹 0。守卫 `verify_surface_vehicle_3d.py` 36/36、`verify_surface_vehicle_pipeline_3d.py` 53/53 | verify_surface_vehicle_3d.py / verify_surface_vehicle_pipeline_3d.py | — | **B\*** |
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
| KEYPARITY3D | **3D 段内键位级**对账：键清单每次现扫 `readModel3D`（fem_3d.hpp）与 `readCfg`（cable_solver.cpp），映射表须**恰好覆盖**（多/少都 FAIL）；补齐 `*CABLE_BRIDGE` 28 键（优化 5、体系守卫 4、协作找形 2、稳定路径 15、迭代/下限/灵敏度 3）与 `*STABILITY_LOAD` 段；C4 每条拦截验两道（构造器 raise + `validate_model_3d` errors）；C5/C6 REFERENCE·STAGE 字段版与手拼版**逐字节相同**（49/41 点），C7 COMPLETION 一键一行改写后 `[STABILITY]` **246 点逐字节相同**，C8 优化键真跑生效（`TMAXSRC=USER`/`TMIN=MINABS`）；补齐 `FINAL`/`STAGEEVOL`/`PRESTRESS_OFF`/`PRESTRESS_ON` 四项映射后 `*PRESTRESS_LOSS` 35 键、映射全覆盖，**45/45**，锚点是内核定义式与自比对，无商业软件对标 | verify_3d_key_parity.py | KEYPARITY3D_report.txt | **B\*** |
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
| PATCHVEH | **3D 车行道面有限轮迹面接触面积分（阶段 2 第四十五批）**：`SurfaceVehicleCase` 增 `contact_length_m/contact_width_m/contact_order`（默认 0/0/3 点轮位不变），opt-in 时 `contact_patch_average` 做 Gauss-Legendre 面平均并写 `contact_patch` 元数据；`scan_surface` 对接触面拒绝；并排列车继承同一口径、独立分组保留逐车道口径；工作台 vehicles JSON 支持三键。守卫 `verify_surface_vehicle_3d.py` 28/28、`verify_surface_vehicle_pipeline_3d.py` 43/43 | verify_surface_vehicle_3d.py / verify_surface_vehicle_pipeline_3d.py | — | **B\*** |
| PATCH2D | **2D 车辆列阵有限轴载接触长度（阶段 2 第四十六批）**：`MovingLoadCase2D` 增 `contact_length_m/contact_order`（默认 0/3 点轴载不变），`line_patch_average` 与 3D 共用 Gauss-Legendre 规则做沿程接触长度平均，里程外零响应，结果写 `contact_patch` 元数据与表注。守卫 `verify_vehicle_load_2d.py` 31/31 | verify_vehicle_load_2d.py | — | **B\*** |
| MIDASLINE2D | **Midas 移动荷载批量转换为 2D 纵向工况（阶段 2 第四十七批）**：`midas_moving_load_transfer.py` 增 `build_line_case/build_line_cases/build_moving_load_line_cases`，把 `MVHL` 用户车辆与 `MVLDtr` 折减系数转成 `MovingLoadCase2D`；显式 `label/labels_by_case` 与 `direction`（BOTH 展开 `_FWD/_BWD`），透传步长/速度/接触长度，拒绝未知车辆/越界或零折减/空标签/重名；工作台车辆页补接触长度输入；不调用 Midas API、不猜 `LLAN` 方向、不等同逐值对拍。守卫 `verify_midas_moving_load.py` 68/68、`verify_workbench_ui.py` 71/71 | verify_midas_moving_load.py / verify_workbench_ui.py | — | **B\*** |
| VEH2DUI | **2D 移动荷载多工况工作台与同源 Tracer 曲线图（阶段 2 第四十八批）**：`workbench_config.parse_moving_load_cases` 统一校验多条 `MovingLoadCase2D` 并拒绝重名；车辆页可选工况回填编辑、复制/删除/清空、多工况 JSON 批量替换，不再截断 Midas 转换列表；`report_2d.figure_vehicle_tracer/attach_vehicle_tracer_figures` 只读已有两表生成每工况同号 PNG，按表→图进入 HTML/DOCX，CSV 不变且重复写出幂等。守卫 `verify_workbench_ui.py` 80/80、`verify_vehicle_load_2d.py` 38/38、`verify_report_2d.py` 151/151 | verify_workbench_ui.py / verify_vehicle_load_2d.py | — | **B\*** |
| VEHSTATE2D | **2D 车辆同位置完整状态 N/My/Vz 与并发应力（阶段 2 第四十九批）**：同 elem/end 的 FORCE N/M/V 三曲线齐备时自动出 `state_scan`，同一车头位置与接触长度积分同时算三分量；有 A/WT/WB/AW 时复用 `live_state_concurrent.to_stress_state` 派生上下缘/剪应力；`moving_load_effect_states` 直接交完整状态组合；`vehicle_state_envelope_table` 进报告/CSV/工作台，单曲线旧路径不增表。守卫 `verify_vehicle_load_2d.py` 54/54 | verify_vehicle_load_2d.py | — | **B\*** |
| VEH2DUI | **2D 移动荷载多工况工作台与同源 Tracer 曲线图（阶段 2 第四十八批）**：`workbench_config.parse_moving_load_cases` 统一校验多条 `MovingLoadCase2D` 并拒绝重名；车辆页可选工况回填编辑、复制/删除/清空、多工况 JSON 批量替换，不再截断 Midas 转换列表；`report_2d.figure_vehicle_tracer/attach_vehicle_tracer_figures` 只读已有两表生成每工况同号 PNG，按表→图进入 HTML/DOCX，CSV 不变且重复写出幂等。守卫 `verify_workbench_ui.py` 80/80、`verify_vehicle_load_2d.py` 38/38、`verify_report_2d.py` 151/151 | verify_workbench_ui.py / verify_vehicle_load_2d.py | — | **B\*** |
| MIDASLINE2D | **Midas 移动荷载批量转换为 2D 纵向工况（阶段 2 第四十七批）**：`midas_moving_load_transfer.py` 增 `build_line_case/build_line_cases/build_moving_load_line_cases`，把 `MVHL` 用户车辆与 `MVLDtr` 折减系数转成 `MovingLoadCase2D`；显式 `label/labels_by_case` 与 `direction`（BOTH 展开 `_FWD/_BWD`），透传步长/速度/接触长度，拒绝未知车辆/越界或零折减/空标签/重名；工作台车辆页补接触长度输入；不调用 Midas API、不猜 `LLAN` 方向、不等同逐值对拍。守卫 `verify_midas_moving_load.py` 68/68、`verify_workbench_ui.py` 71/71 | verify_midas_moving_load.py / verify_workbench_ui.py | — | **B\*** |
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

## 5. 3D CLI 异常处理守卫（2026-12-23）

`cases/verify_3d_cli_errors.py` 锁定 `example_3d_grillage.cpp::main()` 的
`std::exception`/兜底捕获（错误输出 `错误: ...` 并返回 1，禁止 Windows `abort()`
挂起）、BridgeStudio 的旧 summary/伴随产物清理、超时/启动失败/异常终止码映射、
`solver_3d.solve()` 失败清单，以及真实 exe 缺文件/坏节点输入的快速受控失败。
原子写盘权限拒绝只尝试一次（不发散到 `mkstemp` 万次重试）。
本机 **20/20** / 无内核 CI **16/16**。

## 6. MCT ELNK TENS/COMP 单向连接（第 115 批，2026-12-23）

`cases/verify_mct_tenscomp.py` 锁定 Midas 21 字段 `*ELASTICLINK TENS/COMP` 的
导入、单位换算、仅内存元数据、非法行/`*STAGE` 拒绝、MCT 精确回写与 ANSYS/Abaqus
边界，并用真实 FEM 3D 活动集验证 TENS/COMP 拉压开闭、与 GEN 背景弹簧混合及
MCT 往返后重新求解。本机 **31/31** / 无内核 CI **23/23**。

## 7. 输入守卫、求解诊断与校核状态语义（第 196 条，2026-12-23）

`cases/verify_input_guards.py` 锁定 2D 重复节点/单元/非有限坐标拒绝、2D/3D
*DO 展开上限与 3D 语法错误提升、Factorization3D 回代残差守卫、`solver info`
结果段解析、`Check.status` 统计口径与「分量包络上界」「按可压桁架计算」
报告措辞；离线源码/解析锚点全跑，真实 exe 故障注入在无内核时 SKIP。
本机 **28/28** / 无内核 CI **23/23**。

## 8. 默认并发设计组合与推断确认门（第 197 条，2026-12-24）

`cases/verify_default_concurrent_combo.py` 锁定默认完整状态影响线、
G（γ_G 1.2/1.0 分支）+ 汽车并发设计组合、2D 应力/承载力逐完整状态验算、
自然语言推断确认门与 MCT 试算按模型类型路由；离线源码/反例全跑，
真实 exe 端到端在无内核时 SKIP。本机 **30/30** / 无内核 CI **21/21**。

## 9. 作用清单、工程属性持久化、PSC 闭环与图形建模（第 198 条，2026-12-24）

`cases/verify_action_scope.py`（21/21）锁定 G/Q/T/S/W/F/E 作用清单、
未验清单与温度/沉降/风 JTG 扩展并发组合；`verify_design_attributes.py`
（9/9）锁定 2D 配筋/牌号工程 JSON 往返；`verify_mct_semantics.py`（11/11）
锁定刚域/单向连接语义持久化；`verify_psc_closed_loop.py`（13/13）与
`verify_graphical_modeling.py`（11/11）锁定 PSC 三阶段应力闭环与图形建模
基础层。有内核时真跑端到端，无内核 CI 如实 SKIP。

## 10. 阶段 B 默认口径收口（第 199 条，2026-12-24）

`cases/verify_action_scope.py`（27/27）在既有作用清单守卫上增锁 2D 默认
开启应力/承载力开关与模型顶层命名沉降 `settlement_actions` 自动并入默认
并发组合（.dat / diagnostics 逐位不变）；`cases/verify_concurrent_3d.py`
（15/15）锁定 3D 默认 GUI 完整状态并发设计值、`iter_concurrent_vectors`
与 `combine_state_envelope` 数值同源、应力/承载力逐并发状态验算，以及
总长 L/600 只作量级对照、活载 L₁/600 为条文判定。

`cases/verify_midas_continuous_beam_design.py` 为连续梁 Midas 施工图级
对拍的在线入口（不注册 CI）：Midas GUI/API 客户端未连接时返回退出码 2
（BLOCKED），不写成 PASS，也不把「Midas 没算出来」写成「已对齐」。

## 11. Midas 连续梁施工图级在线对拍（第 200 条，2026-12-25）

Midas Civil NX GUI/API 在线后实跑两个在线入口（均不注册 CI，离线退出码 2
BLOCKED）：`verify_midas_continuous_beam_design.py`（CB01/CB02/CB03 单工况
DL 位移/反力/梁端内力 **3/3 PASS、1069 项、最差 1.67e-6**）与新增
`verify_midas_design_combination.py`（基本组合 γ_G=1.2/1.0、γ_Q=1.4 与频遇
组合的等效组合节点荷载工况逐工况位移/反力/梁端内力 + 并发包络一致性 +
活载挠度 L₁/600，**3/3 PASS、4340 项、最差 1.40e-4**，落盘
`out/midas_design_combo/design_combo_report.json`）。边界：Midas 侧为等效
组合节点荷载工况，非原生组合表/移动荷载包络；施工/非线性路径未对拍。

## 12. 阶段 C 第一组：G22 只受拉与 RC 裂缝宽度（第 201 条，2026-12-25）

`cases/verify_cable_tension_only.py`（19/19）锁定
`*CABLE_TENSION_ONLY` 无阶段静力 opt-in 活动集迭代、受压索退出后位移翻倍、
诊断轮数/退出索号/最小激活轴力，以及垂度 W= / 无应力索长 L0= / 阶段 /
cable_bridge / 无 CABLE 的显式拒绝与 `cable_stayed` 路由；FEM-Eigen CTest
**58/58**（新增 `cable_tension_only_active_set_3d`）。
`cases/verify_crack_width_3362.py`（21/21）锁定 JTG 3362 §6.4 RC 受弯
最大裂缝宽度公式复算、截断、缺 d/c/牌号整章拒绝、B 类 PSC 未验、
HTML 默认不出现/启用出现与真实 `solve_2d` 联动。两项均不改默认 `.dat` /
冻结归档；边界：未与 Midas `TENSTR` 或裂缝宽度逐值对拍，B 类 PSC 裂缝
宽度、钢束-混凝土协同与次内力分离仍未验。

## 13. 阶段 C 第二组：地震等效静力通道与 JTG 抗震组合（第 202 条，2026-12-25）

`cases/verify_seismic_combination.py`（初版 29/29；方案 A 后 34/34，见 §31）与 FEM-Eigen CTest
`seismic_equivalent_inertia_3d`（全量 **59/59**）锁定 `*SEISMIC_EQUIV`
opt-in 模态段 Q 行输出 Mφ、按 `p=ω²q·Mφ` 构造与内核 K/M 同源的等效静力
恢复力、JTG/T 2231-01—2020 §3.6 地震组合规则（系数 1.0、不计汽车活载、
可计 50% 均匀温度）与 §5.1.3 三向 SRSS、缺 Q 行显式拒绝、作用清单 E 转
included 与工作台/ModelDoc 闭环。默认关闭时既有 `.dat`、模态段与归档逐位
不变；边界：谱由用户给定不查规范表，不含 γ_RE / E1·E2 重要性系数 / 支座
墩柱延性与能力保护，未与 Midas 抗震对拍，不能替代施工图抗震设计。

## 14. 阶段 C 第三组：2D TENDON 协同主/次弯矩分离与 B 类 PSC 裂缝宽度（第 203 条，2026-12-26）

`cases/verify_psc_secondary_crack.py`（30/30）锁定：克隆模型清空外荷载后
真跑 `example_mixed.exe` 分离仅预应力 `M_r` 与协同束力 `N_p`，按
JTG 3362 §6.1.6 `M_p2=M_r−M_1` 逐梁端分离（静定相对 1.70e-8、两跨连续
3549.6 kN·m）；B 类 PSC 按 §6.4.4-11/12/5、§6.4.3 与表 6.4.2 按束种选列
验算，缺 `N_p0/e_p/Ap/Ep/束种/M_p2` 或 RC 参数整章拒绝、不套 RC 公式。
默认 `psc_secondary=False` 且 `crack_width` 的 PSC 分支未配置 `psc_crack`
时保持零污染；边界：仅 2D 非阶段 METHOD=TENDON，无时变次内力重分布、
无 A 类/全预应力抗裂与 PSC 疲劳，未与 Midas 次弯矩或裂缝宽度对拍。

## 15. 阶段 D：Midas 原生荷载组合表 `/db/LCOM-GEN` 在线逐值对拍（第 204 条，2026-12-26）

`midas_native_combination.py` 按官方 `/db/LCOM-GEN` 的 Assign/vCOMB schema
构造并回读 ULU/ULF/FREQ 原生组合表，`LCNAME` 与 `/db/STLD` 逐字相同不带
`(ST)`，系数与既有设计组合对拍同源；离线守卫
`cases/verify_midas_native_combination.py` **27/27**（CB01 真跑 558 项线性
叠加 worst_rel=5.00e-7）。NX 2026 实测：`/db/LCOM` 为 404，GET 按编号
`/db/LCOM-GEN/<NO>` 回读，组合结果键为 `ULU(CB)` 等。在线入口
`cases/verify_midas_native_combination_live.py`（不注册 CI，未连接 BLOCKED 2）
**3/3 PASS、2604 项、bad=0、worst_rel=1.404e-4**，落盘
`out/midas_native_combo/native_combo_report.json`；同日复核既有两份在线对拍
1069 项与 4340 项均 3/3 PASS。边界：仅 Add 线性组合，不含移动荷载包络、
Envelope/ABS/SRSS 与原生组合设计验算，不升格 Y。

## 16. Midas 反应谱 `/db/SPFC` + `/db/SPLC` 契约层与在线阻塞证据（第 205 条，2026-12-26）

`midas_dynamic_transfer.py` 按 NX 2026 官方 User Type schema 补
`/db/SPFC` 谱函数与 `/db/SPLC` 谱工况的 payload 构造/回读契约层，兼容
`iTYPE=1/2` 单位口径与 GET 回读 `GRAV=0` 实测差异；离线守卫
`cases/verify_midas_spectrum_payload.py` **38/38**（注册 CI）。
在线入口 `cases/verify_midas_response_spectrum_live.py`（不注册 CI，未连接
退出码 2）在 Midas 已连接下完成 SPFC/SPLC DB 回读一致，但写入 `/db/EIGV`
后 `/doc/anal` 无反应谱结果，如实登记 `BLOCKED_BY_MIDAS_ANALYSIS` /
`NOT_COMPARED`（退出码 2），落盘
`out/midas_response_spectrum/spectrum_live_report.json`；删除 EIGV 后静力
分析恢复。坑清单 `pitfalls.md` §30 记录实测端点与阻塞细节。
**不宣称 FEM≡Midas 反应谱逐值一致。**

## 17. 能力判定诊断与斜拉桥 Word 结论口径（第 206 条，2026-12-26）

`model_doc.py` 保持 `capability() -> dict[str, bool]` 契约不变，新增
`capability_diagnostics()` 暴露 3D 路由异常阶段/类型/消息，`ui_3d.py`
在内核不可用分支显示原始失败原因，不再吞异常；`report_docx.py` 第 5.3 节
与第 7 章把斜拉桥最小索力安全系数限定为「恒载成桥态单工况量级判据」，
明确不构成规范验算结论，删除「满足规范」绝对表述。守卫
`cases/verify_capability_diagnostics.py` **23/23**（含故障注入与真实 Word
渲染文本核对），已注册 CI。默认 `.dat` 与能力矩阵零污染。

## 18. 2D/3D 平行差异显式诊断与 opt-in 对齐开关（第 207 条，2026-12-26）

`dim_parity.py` 静态读取同一工程 2D/3D 两份 `.dat`，逐项诊断输入身份、
重力默认、索单元物理、平面约定、阶段荷载语义五类差异，给出判据、口径、
影响与对齐建议；`require_aligned(strict=True)` 仅对高危差异阻止跨维度引用。
`workbench_config.py` 新增默认关闭的 `dimension_parity` 开关，`ui_workbench.py`
与 `report_3d.py` / `report_2d.py` opt-in 接线展示差异清单，默认 `.dat` 与
报告逐位不变。守卫 `cases/verify_dim_parity.py` **29/29**（注册 CI）。
输入身份守卫已于阶段 A 对齐；**本模块不宣称 2D≡3D，不提供自动数值变换**。

## 19. 独立包使用说明文件数口径自动维护（第 208 条，2026-12-26）

`cases/sync_independent_pkg.py` 新增 `IMPORT_SKIP` 与 `readme_declared_counts()` /
`refresh_readme()` / `check_readme()`，把 `BridgeStudio-App/使用说明.txt` 的
三处数字口径绑定到实际发货面量（124 个 .py、12 个 .exe、121 个导入模块），
同步自动刷新、`--check` 将漂移判 FAIL；刷新只改数字、保留 CRLF。`cases/
verify_independent_pkg_sync.py` 新增临时目录闭环与实机口径检查，**48/48**
（注册 CI）。第 197 条已收口自然语言推断字段强制确认页，本条不重复实现。

## 20. 3D 非线性阶段重力 / 分布荷载 / 温度通道（第 209 条，2026-12-26）

FEM-Eigen `fem_3d_nl.hpp` 打通外部审核 P1 缺口：机械等效节点荷载与线性内核
`elementEquivalentLoad3D` 同源进入 `Fext`（参考构形冻结为死荷载），正装按累计
快照传递阶段分布荷载与重力/自重，阶段温度按 αΔT 初应变与 αΔT/h 初曲率固化到
共转列式内力侧；倒拆复用累计快照消费分布荷载与重力，仍拒绝阶段温度。
`test_3d_nl` 三条拒绝测试改为解析解 + 线性对拍正向测试，**148/148**、CTest
**59/59**、BridgeStudio 严格回归 **45/45 FRESH**。Midas 本体非线性阶段逐值
对拍仍未取得，不升格能力矩阵。

## 21. JTG D60 §4.3.7 疲劳荷载物理通道（第 210 条，2026-12-28）

`fatigue_d60.py` 纯 Python opt-in 复用同批影响线，实现疲劳荷载模型 I（0.3q/
0.7p 去冲击）、II（双车中心距≥40 m）、III（单车 4×120 kN）真跑与 RC
受拉纵筋应力幅 `Δσs=ΔM/(0.87 As h0)`；默认不设规范限值（仅输出应力幅，
不作合格判定），显式给 `allowable_MPa` 才逐端对照，PSC 整章拒绝。
`solve_2d` / `model_doc.solve` / `app.py` / `export_html.py` opt-in 接线，
默认 `.dat`、diagnostics、HTML 与作用清单零污染；F 真跑时标
`evaluated_check_only` 且仍列未验清单（JTG 3362-2018 无混凝土疲劳专章）。
守卫 `cases/verify_fatigue_d60.py` **40/40**（注册 CI）。

## 22. 箱梁翼缘有效宽度（剪力滞）可审查报告层（第 211 条，2026-12-28）

`shear_lag_report.py` 唯一委托 `shear_lag_jtg.py`（JTG 3362-2018 §4.3.4），
从 `BoxSection3D` / `GirderBoxSection3D` 或显式字典推导顶板与底板逐腹板
翼缘宽 b_i（悬挑顶板计入两侧外腹板带），按简支 / 悬臂 / 连续梁逐跨输出
跨中、支点与过渡段（c=0.1l）的 ρ、b_mi、有效宽合计与 `b_eff/B`；
`h≥b_i/0.3` 取实际宽、ρ>1 截断、`b_i/l_i>0.25` 及非法输入显式拒绝。
`report_3d.build_document`、`workbench_config.py`、`ui_workbench.py` 均默认
关闭 opt-in 接线，默认报告零污染；守卫 `cases/verify_shear_lag_report.py`
**31/31**（注册 CI）。只作设计辅助量展示，不接回求解、不改 A/IY/IZ/It，
不含板梁耦合 / 剪力滞沿宽分布 / 局部应力，未与 Midas 对拍、不升格 Y。

## 23. 便携包运行 DLL 闭包自动打包（第 212 条，2026-12-29）

`cases/sync_independent_pkg.py` 纯 Python 解析 PE 导入表，递归收集求解器
exe 的非系统 DLL 闭包并纳入备份、复制、哈希复核；构建编译器 bin 优先于
PATH，`api-ms-win-*` / `ext-ms-win-*` 不打包。便携包现有 12 个 exe + 12 个
运行 DLL，`使用说明.txt` 同步维护数量。`cases/verify_independent_pkg_sync.py`
覆盖二级依赖、缺失拒绝、旧说明升级、DLL 一致性及脱离工具链 PATH 的真实
启动；本机 57/57，`--check` 153/153。

## 24. GitHub CI Python 3.11 编译门禁修复（第 213 条，2026-12-29）

`export_html.py` 将 f-string 表达式内带反斜杠转义的 HTML 片段预计算为
`action_cover_html`，兼容 Python 3.11（PEP 701 之前的语法限制）；GitHub 工作流
继续保留 Python 3.11 全仓 `py_compile` 门禁。Python 3.11.15 全仓 595/595
通过，`verify_report_2d` 151/151、`verify_action_scope` 27/27。
源码指纹同时改为把 CRLF/CR 规范化为 LF 后哈希，消除 Windows 与 Linux
Runner 的换行差异；干净 `git archive` 模拟对照 579/579 一致。

## 25. B3/B2 后 CI 守卫路径与离线替身收口（第 214 条，2026-12-29）

新增 `scripts/verify/_source_locator.py` 统一穿透 B3 shim 与 FEM 主题头；修正
曲率、徐变、沿程、阶段张紧、可信发布守卫的旧路径读取，并把车辆/永久/阶段
组合替身改为 patch `bridgestudio.solve.*` 实现模块。无 exe 时裂缝宽度、
Midas 原生组合与输入守卫明确 SKIP，不再让离线部分崩溃。Python 3.11
`py_compile` 595/595、ruff 全绿，相关守卫全部通过或按口径 SKIP。

## 26. 剪力滞连续梁支点/过渡段完善（第 215 条，2026-12-29）

`shear_lag_jtg.effective_width_along_span()` 支持独立 `support_system`；
`shear_lag_report.py` 对支点与过渡段按 `side=left/right` 输出，内部支点传真实
相邻跨，末跨右端恢复 0.8l 外边支点，三跨报告不再降级；旧字典缺 `side`
仍可回读。`verify_shear_lag_report` 33/33、`verify_box_section_advanced`
121/121，仍为设计辅助报告层。

## 27. G22 只受拉活动集与初应变恢复完善（第 216 条，2026-12-29）

`cableAxialForce3D` 补入 `ISTRN/ECS` 并与装配同用 `Eeff`；活动集每轮允许
受压索退出、已退出索在试探受拉时重新激活，并显式诊断 `cycle/max_iter`。
FEM `test_cable_tension_only` 29/29、BridgeStudio 端到端 23/23，覆盖单索
收缩闭式值和四索冗余重激活；仍限定无阶段、无垂度/Ernst 的线性范围。

## 28. 3D 非线性阶段顶层荷载混用守卫（第 217 条，2026-12-29）

含 `*STAGE` 的 `.dat` 顶层 `*CLOAD` 现与顶层分布/重力/温度一样硬拒绝；
非线性正装/倒拆统一拒绝所有顶层荷载，避免静默丢弃。新增两阶段均匀温度 +
重力累计全量平衡闭式锚点，FEM `test_3d_nl` 152/152。

## 29. 工作台 2D 设计验算默认请求范围回显（第 218 条，2026-12-29）

按用户决定取消强制报告边界：2D 截面应力、承载力与裂缝宽度默认开启，工作台
在开关下明确列出本次自动请求的验算项；缺参数时对应章整章拒绝、不补零。
`verify_action_scope` 28/28、`verify_workbench_ui` 83/83，便携包已同步。

## 30. FEM-Eigen CTest 60/60 跨 Runner 数值回归收口（第 219 条，2026-12-29）

11:10 邮件对应 `bcdbc8c` 的 Setup MINGW64 toolchain 失败（MSYS2 已不提供
`suitesparse`/`python-numpy`），改用可用 MINGW64 包与 CHOLMOD-off。GitHub Runner
与开发机的稳定性路径末位/力残差差异通过 `replay_tolerance.compare_numeric_output`
及字段感知容差（RES 0.1 N、路径量 1e-7~1e-9 相对）收口，冻结 sha256 与物理
判据不变。本机 CTest 60/60、私有 GCC 16.2.0-9 下六项稳定性基准 6/6，远端
`FEM-Eigen CTest - main (18227b1)` 60/60 success。

## 31. 3D 地震组合结果 schema v2：方案 A 单一最终包络（第 220 条，2026-12-29）

`seismic_combination.py` 将 `combination_result` 重建为唯一最终三向 SRSS
包络（兼容 `action_combination_3d` 的 `sections`/规则结构，`min_values`/
`max_values = G ± (E_srss + T_50)`），逐方向线性组合旧数据移入
`directional_audit`（`role=audit_only`），顶层移除 `sections`，结果 schema
升至 v2。`seismic_section_table` 只消费最终包络。`verify_seismic_combination`
34/34、`verify_workbench_ui` 83/83，便携包同步。

## 32. 疲劳 S-N 数据源与 Palmgren-Miner 累积损伤（第 221 条，2027-01-01）

`fatigue_sn.py` 补齐疲劳数据源层：ASTM E1049-85 §4.4 四点雨流计数
（`reversals` / `rainflow_bins`，残余段默认半循环 0.5 次）、显式 S-N 曲线
`SNCurve`（Δσ_C / m / source 必填，可选折点 Δσ_D/N_D/m_beyond 与截止限 Δσ_L，
不内置规范细节类别）、交通通过次数 `traffic_cycles`（日均通过量 / 设计基准期 /
增长率 / 车道系数）与 `miner(curve, bins)` / `evaluate_history(history, curve)`；
`fatigue_d60.evaluate` 新增 opt-in 参数 `sn_curve` / `traffic` / `damage_limit`，
等幅近似挂接 `miner` 键、`fatigue_miner_table` 与判定级 Check，缺数据源如实
拒绝且应力幅口径不变。默认零污染；守卫 `cases/verify_fatigue_sn.py` **57/57**
（注册 CI）；未与 Midas 疲劳逐值对拍，不升格能力矩阵。

## 33. 疲劳变幅应力谱与 Miner 分档累计（第 222 条，2027-01-01）

`fatigue_d60.evaluate(..., spectrum=True)` 对模型 II/III 用逐车头位置弯矩时程
（`moving_load_state_response` 的 `tracer`）换算 σ(s) 做 ASTM E1049-85 雨流计数，
产出单次通过变幅谱 `spectrum` 与 `fatigue_pass_spectrum_table`；模型 I 等效车道
荷载无逐位置时程，显式拒绝且 Miner 不退回等幅近似。`fatigue_sn.attach_traffic_damage`
检测到 ok 谱时改按逐档 `n_i = n_pass_i·n_total` 累计（`miner.method='rainflow_spectrum'`），
新增 `fatigue_spectrum_miner_table`；无谱时仍等幅近似、默认零污染。守卫
`cases/verify_fatigue_sn.py` **77/77**（真内核模型 II/III 端到端）；未与 Midas
疲劳逐值对拍，不升格能力矩阵。

## 34. B-8 阶段 9：疲劳通道进 2D 计算书与逐端血缘（第 223 条，2027-01-01）

`report_2d.build_2d_document` 新增疲劳章（与 `_fatigue_html` 同源：状态句 +
全部疲劳表 + 未验项，`not_requested` 零污染），`ok`/`fail` 的疲劳判定条目
进工程校核章；`result_trace.fatigue_traces_2d` 对已判定条目逐端出
`2D-疲劳应力幅` / `2D-疲劳累积损伤` 血缘（缺判据的 `stress_range_only` 不
产出），血缘族注册（动态模型名前缀 + Miner 精确名）与公开入口
`families_for_check`；`derive_traces_from_result` 自动派生。
`verify_report_trace_binding` **67/67**、`verify_fatigue_sn` **80/80**；
不改变 F 未验口径与能力矩阵。

## 35. B 类 PSC 疲劳应力幅（第 224 条，2027-01-01）

`fatigue_d60.evaluate` 对含预应力束的模型改走 B 类 PSC 支路：Δσ=ΔM/[(Ap+As) z]，
z 按 JTG 3362 §6.4.4-12/§6.4.4-5 取成桥恒载 |M_G| 与同向 |M_p2| 状态内力臂
（≤0.87h0），M_p2 取 `psc_crack.Mp2` 或同批 `psc_secondary` 分离值；契约沿用
`RebarSpec2D.psc_crack`（Ap/Np0/ep，可选 gamma_f/Mp2）。行带 `section_type='PSC'`
与 psc 明细，变幅雨流谱与 Miner 复用同一分母；缺 psc_crack / 缺 Mp2 / 缺 M_G 整章
或逐端拒绝。`psc_closed_loop` 与 `crack_width_3362` 的 `psc_fatigue` 未验原因指向
该通道（状态仍 not_supported）。守卫 `cases/verify_fatigue_sn.py` **92/92**；
RC 路径逐位不变，不升格能力矩阵。

## 36. 正截面抗裂验算（第 225 条，2027-01-01）

新增 `crack_resistance_3362.py`：JTG 3362-2018 §6.3.1 第 1 款（全预应力预制
0.85σ_pc / 分段 0.80σ_pc，A 类频遇 0.7f_tk 与准永久 0）、§6.3.2 σ_st=M_s/W_0、
σ_lt=M_l/W_0、§6.1.6 σ_pc=N_p0/A_0∓N_p0·e_p0/W_0、表 3.1.3 f_tk；契约沿用
`RebarSpec2D.psc_crack`（Np0/e_p0_mm/crack_class，全预应力另需 fabrication），
B 类与缺参整章拒绝。`solve_2d(..., crack_resistance=True)` opt-in、默认零污染，
四出口新增「正截面抗裂验算（JTG 3362 §6.3.1）」章与校核章判定条目；B-8 阶段 10
逐端血缘 `2D-正截面抗裂`（A 类另 `2D-正截面抗裂准永久`）；`psc_closed_loop`
未验清单补 `anticrack`（斜截面主拉应力与 B 类自重不消压仍未开展）。守卫
`cases/verify_crack_resistance_3362.py` **46/46**；未与 Midas 逐值对拍，不升格
能力矩阵。

## 37. 斜截面抗裂验算（第 226 条，2027-01-01）

新增 `shear_crack_3362.py`：JTG 3362-2018 §6.3.1 第 2 款限值（全预应力预制
0.6 f_tk / 现浇 0.4 f_tk；A、B 类预制 0.7 / 现浇 0.5）与 §6.3.3 主拉应力
σ_tp（σ_cx=σ_pc+M_s·y0/I0、τ=V_s·S0/(b·I0)−τ_bend，逐频遇并发状态包络）。
契约 `RebarSpec2D.psc_crack["oblique"]` 显式给 b/S0/I0/y0/σ_cy/τ_bend/site_type，
缺参、负 τ_bend、缺并发状态或 Vz 整章拒绝，B 类在此允许（0.7/0.5）。`solve_2d(...,
shear_crack=True)` opt-in、默认零污染，四出口新增章节与校核章判定条目；B-8
阶段 11 逐端血缘 `2D-斜截面抗裂`。`crack_resistance_3362` 的 `shear_anticrack`
与 `psc_closed_loop` 的 `anticrack` 改为指向本模块（B 类自重不消压仍未开展）。
守卫 `cases/verify_shear_crack_3362.py` **60/60**；未与 Midas 逐值对拍，不升格。

## 38. 2D 抗裂通道接入工作台与 ModelDoc.solve（第 227 条，2027-01-02）

`ModelDoc.solve` 新增 `crack_resistance_2d` / `shear_crack_2d` 并透传
`solve_2d`；`app.py` 新增默认关闭的 `anticrack2d_opt` / `shearcrack2d_opt`
勾选框，进本次自动请求清单回显、求解存档与旧结果失效检测；订正疲劳勾选框
「PSC 整章拒绝」旧文案为 RC / B 类 PSC 双口径。默认不勾零污染。守卫
`cases/verify_crack_resistance_3362.py` **51/51**、`cases/verify_shear_crack_3362.py`
**65/65**（各 +5 条可达性断言）。

## 39. B 类结构自重下受拉边缘不消压（第 228 条，2027-01-02）

新增 `self_weight_state_2d.py`：克隆模型清空 `*SELF_WEIGHT`、预应力、节点/
单元荷载、温度、沉降与车辆，只保留 `*GRAVITY` + 材料 `DENS`/`ADDMASS` 自动
自重与约束，用 `example_mixed.exe` 真跑仅结构自重工况得 `M_G1`（非阶段；
阶段 `not_supported`、`gravity=0` `not_applicable`）。`crack_resistance_3362`
支持 `crack_class="B"`：`σ_G1 = M_G1/W_0`、`σ_G1 − σ_pc ≤ 0`（限值 0），
不再要求 `fabrication`/`f_tk`；缺自重状态整章拒绝。`solve_2d(..., crack_resistance=True)`
仅在模型含 B 类时触发重跑；B 类产出 `b_decompression_table`（11 列）与判定条目，
未验清单移除 `b_class_decompression`；B-8 血缘逐端 1 条 `2D-正截面抗裂`（limit=0）。
守卫 `cases/verify_crack_resistance_3362.py` **79/79**（新增 B 类离线闭式、
自重状态模块单测、真内核两跨连续梁闭式自重弯矩 −wL²/8 与 M(8m)、fail/ok
路径、血缘 40 条 bound_complete）；未与 Midas 逐值对拍，不升格能力矩阵。

## 40. 全预应力 / A 类 PSC 疲劳应力幅（第 229 条，2027-01-02）

`fatigue_d60.evaluate` 按 `psc_crack["crack_class"]` 分流：全预应力 / A 类走未裂截面
线弹性 `Δσp=(Ep/Ec)·ΔM·|e_p0|/I0`、混凝土边缘 `Δσc=ΔM/W0`（W0 取同批 ElemTypeDef
WT/WB，不做孔道换算折减）；契约显式给 Ep/Ec/I0_mm4/e_p0_mm，缺参或未知类别整章拒绝，
As=0 全预应力仍可算。主判量 Δσp，显式限值、Palmgren-Miner、模型 III 变幅谱（同一
应力换算系数）、逐端血缘（fiber=tendon）与 2D 校核章绑定同源接入；未裂截面与 B 类混用
两表并存。默认零污染。守卫 `cases/verify_fatigue_sn.py` **111/111**；未与 Midas 疲劳
逐值对拍，不升格能力矩阵。

## 41. 车队混合谱叠加（第 230 条，2027-01-02）

`fatigue_d60.evaluate(..., fleet=[{name, share, axles_kN, spacings_m}, ...])`（仅车辆模型
II/III）：各车型按自身显式轴载/轴距逐车头位置扫描（逐端取最不利车道/标签）→ 同一应力换算
口径（RC / B 类 / 全预应力·A 类）→ ASTM E1049-85 雨流计数得单次通过谱，产出 `fleet` 键与
`fatigue_fleet_spectrum_table`；占比之和必须为 1（容差 1e-6、不自动归一化），缺参 / 未知键 /
占比不闭合整章拒绝。挂接 `sn_curve` + `traffic` 时 `fatigue_sn` 按
`n = 占比 × 总通过次数 × n_pass` 逐车型逐档叠加 Miner（`method='fleet_spectrum'`，优先于
单次通过谱），追加 `fatigue_fleet_miner_table`、判定条目、逐端血缘（`load_case` 标车队混合谱）
与 2D 校核章绑定、作用清单 F 注记同步；默认零污染。守卫 `cases/verify_fatigue_sn.py`
**133/133**；不含平均应力修正、不内置车队统计，未与 Midas 疲劳逐值对拍，不升格能力矩阵。

## 42. Goodman 平均应力修正（第 231 条，2027-01-02）

`fatigue_sn` 新增 opt-in Goodman 线性修正 `Δσ_eq=Δσ·σ_u/(σ_u−max(σ_m,0))`：`σ_u`
（`ultimate_MPa`）必填且不内置材料强度，`mean_offset_MPa` 缺省 0、可标量或按
`"<单元>.<端>"` 映射、缺端整表拒绝；`σ_m` = 谱档均值 + 常值，`σ_m≤0` 不折减、`σ_m≥σ_u`
拒绝。`miner(..., goodman=)`、`evaluate_history(..., goodman=)`、
`attach_traffic_damage(..., goodman=)` 与 `fatigue_d60.evaluate(..., goodman=)` 贯通等幅 /
变幅雨流谱 / 车队混合谱三通道（须与 `sn_curve` + `traffic` 同给，否则整章拒绝），逐档按
`Δσ_eq` 反查 S-N 曲线；产出 `miner.goodman`、逐档 `delta_sigma_eq_MPa` /
`mean_total_MPa`、`fatigue_goodman_table`，判定条目注记、血缘位置/参数/假设、作用清单 F
与 HTML 表同步；默认不启用、零污染。守卫 `cases/verify_fatigue_sn.py` **158/158**；
不含 Gerber/Smith 修正，σ_u 与常值平均应力由使用方显式给出，未与 Midas 疲劳逐值对拍，
不升格能力矩阵。

## 43. 2D 施工阶段循环退化（内核 opt-in `*STAGE FATIGUE=1` + `*FATIGUE2D`，第 232 条，2027-01-03）

FEM-Eigen 2D 施工阶段按 Miner `D=Σn_i/N_i`、`E_eff=E·(1−D)` 折减刚度（S-N 两段折线 +
截止限，曲线与逐单元谱档显式输入），`[FATIGUE2D]` 逐阶段逐单元明细由
`example_stage.exe --fatigue-detail` 与 C ABI v1.3 `fem_eigen_c_solve_2d_stage`
双出口逐字节一致写出；BridgeStudio 侧 `BridgeSpec.fatigue_2d` + `Stage2D.fatigue`
→ `solve_2d` 读入 `res.kernel_fatigue`（`kernel_fatigue_tables()`），校验与内核同口径，
默认零污染，与倒拆互斥。唯象刚度折减，不构成规范疲劳验算合格判定。守卫
`cases/verify_kernel_fatigue_2d.py` **46/46**、`cases/verify_c_abi.py` **38/38**；
未与 Midas 疲劳逐值对拍，不升格能力矩阵。
