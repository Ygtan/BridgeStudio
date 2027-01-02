# 工程化接入状态（如实登记，不把 P 写成 Y）

> 2026-11-19 盘点。本文区分「组件存在」「环节已打通」「已自动编排」三件事：
> 组件存在 ≠ 端到端打通，端到端打通 ≠ 从自然语言一键完成。

> §1 表格前 10 行是 2026-11-19 基线快照（当时的算例数/报告数），
> 后续 B4/B1/B2/B3/B2c 行才是当前增量；实测计数以 `run_all.py check`、
> `verify_calcbook.py` 与 `source_fingerprint.py` 的当次输出为准。

> **CTest 计数注记（2026-11-30）**：S1~S5 各行写的「CTest 50/50」为当时快照；
> aod-2026 对拍落地后 FEM-Eigen 已注册第 50 项 `aod2026_ce_benchmark`，
> 当前全量为 **50/50**（以 FEM-Eigen `CMakeLists.txt` 为准）。

> **MIDAS 对拍更新（2026-12-01，B 类 3D 收口）**：已用 Midas Civil NX 云端 API
> 完成 2D 平面梁 10 个算例（CB01~CB05 / NL01 / NL03~NL06）与 3D 线弹性静力
> 10 个算例（CB3D01/02/03/04/06/07/08/09/18/32）的位移、反力、内力数值对拍：
> 2D **10/10 PASS、3121 项、0 失败**，3D **10/10 PASS、3198 项、0 失败**；
> IND01 独立手写 APDL 另做 Midas 交叉验证 **306 项、0 失败**；
> 10 个 2D + 11 个 3D 三方（FEM↔ANSYS↔Midas）一致性 **21/21 PASS、6465 项、0 失败**；C 类曲率 3 项 +
> 车道荷载 2 项可比子集 **737 项、0 失败**，详见 `cases/midas_validation_report.md`
> §10/§11。这不等于全量算例通过：施工/成桥态、非线性路径、组合体系与
> 自定义动力单元仍未逐项对拍，盘点见该报告 §4/§11.3。
>
> **CB3D14 GUI 复核（2026-12-03）**：直接用 Midas Civil NX GUI 打开
> `out/midas_cb3d14_probe.mcb`，模型树含 81 节点 / 80 单元 / 非线性分析数据；
> 「分析 → 运行分析」弹出 `CIVILNX / 遇到不适当的参数。`。把 NLCT 参数降到
> 20 步 / 50 迭代并仅保留位移控制后仍报同一错误。GUI 与 API 两条通道都不能
> 求解该几何非线性单索链，CB3D14 仍不计入 Midas PASS；证据见
> `cases/midas_validation_report.md` §10.3。

> **MIDAS 功能差距盘点（2026-12-02）**：以 Midas Civil NX 2026 功能表
> A0-A8 / M1-M5 为基线，新增 `cases/midas_feature_gap.md`，逐项登记 FEM
> 已实现、部分实现、未实现以及第三方对拍状态，并给出 P0/P1/P2 优先级。
> 该文只做功能差距盘点，不改写 `能力边界矩阵.md` 的 Y/P/N，也不扩大
> `cases/midas_validation_report.md` 的 PASS 结论；守卫为
> `cases/verify_midas_feature_gap.py`。

> **P0-1 温度荷载（2026-12-02）**：2D ModelSpec / BridgeSpec / `.dat` 已 opt-in 接通
> `*TEMPERATURE` / `*ELEMENT_TEMPERATURE`，默认零污染；Midas `/db/ETMP` 均匀温度
> 专项 5 项 0 失败（FEM=Midas=解析 `N=720000 N`）。梯度温度 `/db/GTMP`
> 于 2026-12-03 完成 11/11 对拍（`M=EIαΔT/H`，最差相对差 0，§25），
> 并修正 BridgeSpec 逗号单元列表静默漏载；3D 温度入口仍 N。
> 新守卫 `cases/verify_temperature_load.py`，真跑脚本 `midas_compare_temperature.py`。

> **P0-2 梁端释放 / Midas 连接边界（2026-12-02）**：2D `BridgeSpec.releases`
> 写出 FEM `*RELEASE`，Midas `/db/FRLS` 两跨梁 5 项对拍 0 失败；ELNK/RIGD/OFFS
> 由 `midas_links.py` 生成 Midas payload，`BridgeSpec.to_dat()` 对 Midas-only
> 连接显式拒绝，不静默丢弃。守卫 `cases/verify_beam_release.py` 7/7、
> `cases/verify_midas_links.py` 8/8。FEM-Eigen 无 ELNK/RIGD/OFFS 同构单元，
> 不把表达层写成 FEM 已可求解。
>
> **P0-3 BEAM7 七自由度结果闭环（2026-12-02）**：`beam7_results.py` 接通
> FEM-Eigen `example_3d_report.exe` 已输出的第 7 自由度 φ 与双力矩 B，进
> `SolveResult.beam7`、统一结果表、CSV/Markdown；`fem_eigen_3d.py` 在含
> BEAM7 时追加 report 入口，`solver_3d.py`/`result_3d.py` 负责适配与出表。
> 约束扭转闭式 θ(L) 真跑相对误差 `4.278e-08`。`midas_compare_beam7.py`
> 对纯弯曲悬臂梁完成 Midas 6DOF 共有子集 126 项 0 失败；φ/B 明确登记为
> FEM-only，翘曲正应力/剪应力与 T_sv/T_w 分解仍为边界。守卫
> `cases/verify_beam7_results.py` 22/22。
>
> **P1-1 反应谱 / 线性时程（2026-12-02）**：按 P1 优先级补齐桥梁主链 opt-in
> 动力后处理。`ModelSpec3D.spectrum_cases` / `time_history_cases` 只作数据位，
> **不写进 `.dat`**；求解后 `dynamic_3d.apply_dynamic_cases()` 基于内核模态
> 做 T–Sa 谱 SRSS/CQC 与模态坐标 Newmark 积分，结果挂 `SolveResult.dynamic`，
> 进统一结果表与报告动力章。单阶谱锚点 `V=m·Sa`、`u=Sa/ω²` 精确；
> 无阻尼阶跃时程 vs 闭式解 rel `1.2e-06`。守卫
> `cases/verify_dynamic_3d.py` 32/32（含零污染、负例与真跑同链）。
> 边界：谱由用户给定不查 JTG 表，Γ 取正幅值使 CQC 偏保守，不含多点激励、
> 风振、直接积分与非线性动力；Midas 动力端点未验证，动力结果无 Midas 对拍。
> 能力矩阵 3D 两格升 Y，均限定为「模态后处理」口径。
>
> **P1-2 车辆列阵 / Tracer（2026-12-02）**：`vehicle_load_2d.py` 复用内核
> 单位荷载影响线，按 `BridgeSpec.moving_load_cases` 的轴重/轴距逐位置扫描，
> 出 2D 响应包络与 Tracer，`moving_load_cases` **不写进 `.dat`**；默认链
> 逐位不变。守卫 `cases/verify_vehicle_load_2d.py` 26/26，含单轴/双轴
> 解析锚点、负例、缺文件 skipped、报告章 opt-in 与内核真跑同链。
> 边界：仍是 1D 纵向影响线 + 既有横向系数，不是 2D 影响面；不含车桥耦合、
> 动力冲击；Midas 移动荷载端点未验证，本节不并入 Midas PASS 计数。
>
> **P1-3 SFD/BMD 与动态计算书（2026-12-03）**：`diagram_tables.py` 把 2D
> `final_beam/live_beam` 与 3D `beam` 包络整理成统一 SFD/BMD 明细表，2D/3D
> 报告、CSV 四出口同源；不做单元内插值，3D 只列纵梁。`calcbook_regen.py`
> 用当前模型 + `SolveResult` 同源重生成 HTML/DOCX/CSV/PDF，模型 `.dat`
> 与结果指纹不一致时默认拒绝。守卫 `cases/verify_diagram_calcbook.py`
> 15/15（含 2D/3D 真跑、四出口与旧结果拒绝）。边界：不是 Midas SFD/BMD
> 图形/动画，也不是 Midas M3 全动态计算书，本节不并入 Midas PASS 计数。
>
> **P1-4 施工工法向导（2026-12-03）**：`construction_wizard.py` 把 2D 逐跨、
> 2D/3D 斜拉悬臂、3D 拱肋吊装、3D 梁格逐跨这五类既有建造器阶段序列参数化，
> 出工法摘要与逐阶段计划表，并可写单文件 HTML。守卫
> `cases/verify_construction_wizard.py` 29/29（五种工法 `.dat` 均含 `*STAGE`、
> 中文别名归一、不支持工法拒绝、默认建造器不变、2D 逐跨真跑有内力）。
> 边界：不等于 Midas ILM/FCM/MSS/FSM；组合截面 MAT/SECT 阶段切换与一般
> 顶推工法无 FEM 同构输入，显式拒绝，不并入 Midas PASS 计数。
>
> **P1-5 钢束几何对象与 PSC 辅助表（2026-12-03）**：`tendon_geometry.py`
> 新增 3D opt-in `TendonDef` / `TendonPoint3D`，支持抛物线/折线中心线采样、
> 束长积分、按跨和横向偏移批量生成；`prestress_kwargs()` 只把共线、首尾等高
> 的抛物线束映射为 `Prestress3D` 候选，折线、变高、缺单元链显式拒绝。
> `ModelSpec3D.tendons` 默认空，**不写 `.dat`、不参与求解**；有钢束时
> `result_3d.tables()` 出钢束清单、线形采样、等效荷载候选、PSC 信息表，
> `report_3d.build_document()` 同步出章。守卫
> `cases/verify_tendon_geometry.py` 40/40（解析锚点、负例、零污染、结果表同源）。
> 边界：不是 Midas PSC 向导 / Tendon Profile Converter / 规范验算；
> `Ap/fpk/Ep` 不进内核，σpe=Pe/Ap 与平均力弹性伸长量只作信息性整理，
> 不并入 Midas PASS 计数。
>
> **P1-6 FEM 内部求解性能基准（2026-12-03）**：`performance_benchmark.py`
> 固化小/中/大三档梁格规模（414 / 1350 / 3738 DOF）。`scale_scan()` 纯 Python
> 规模扫描、CI 可跑且不调 exe；显式 `--run` 才调用现有
> `example_3d_grillage.exe`，记录墙钟、psutil 子进程峰值 RSS、Python
> tracemalloc 峰值、CPU/线程环境变量与 exe SHA256，只写独立 `out/` 子目录。
> 本机实测墙钟 `0.111 / 0.277 / 0.705 s`、峰值 RSS `8.5 / 10.2 / 16.1 MB`。
> 守卫 `cases/verify_performance_benchmark.py` 18/18。边界：不调用 Midas、
> 不与 Midas 比性能，不改内核/黄金哈希，不作为数值正确性或规范判定。
>
> **P1-UI Streamlit 工作台（2026-12-03）**：保留自然语言与基础参数面板，
> 新增结构化高级输入层 `workbench_config.py` / `ui_workbench.py`：温度、
> 梁端释放、动力工况、车辆列阵、钢束批量生成、Midas-only 连接、施工预览、
> 性能基准与 `diagram_tables` 开关全部 opt-in；提供表格编辑、CSV/JSON
> 导入导出、配置指纹过期与分组专业结果视图（动力 / 车辆 / 钢束 PSC /
> SFD-BMD / 7DOF-预应力），可同源重生成四出口计算书。默认空配置不改模型、
> 不写 `.dat`、不改既有算例。守卫 `cases/verify_workbench_ui.py` 50/50。
> 边界：无模型树、图上点选、钢束绘制、动画与快捷键，不等同 Midas GUI；
> 不并入 Midas PASS 计数。
>
> **外部第三方 MCT 导入与逐值对拍（2026-12-09）**：从 GitHub 取了 9 个
> 真实第三方 `.mct`（装配式 T 梁、CFST 两跨、组合 T 梁、平面刚架、33 节点梁格、
> 悬索桥几何生成产物），旧版导入器 **0/9**（全部 0 个可用单元），修完后 **8/9**
> 可导入并求解；唯一不行的 `suspension_demo.mct` 本身没有 `*MATERIAL` /
> `*SECTION` 段（几何生成器产物），不是解析问题。
> 五类真实写法差异全部补齐：规范库材料（`CONC/JTG04(RC)/C50` 不给 ELAST）、
> 库截面 `DBUSER + SHAPE=SB`、`*SECT-PSCVALUE` 显式给 A/Iy/Iz、`*CONSTRAINT`
> 首字段为多节点列表（旧版静默丢掉**全部**约束）、`*STRUCTYPE` 新旧两版字段
> 位置（旧版把 `iSMAS=1` 当重力，密度放大 9.8 倍且不报错）。守卫
> `verify_mct_io.py` **89/89**（新增 14 项）。
>
> 同时补了两件前处理能力：
> 1. **分布荷载折算层** `mct_load_transfer.py`。内核两条路都堵死——非阶段静力
>    路径装配 `*ELEMENT_LOAD`/`*GRAVITY` 但摘要只出「stage displacement envelope」，
>    没有 `*STAGE` 就整段为 0 且不报错；阶段求解器又在 `readModel3D` 硬拒这三段。
>    折算公式与内核 `distributedLoadEquivalent3D` 逐行同式、局部轴与
>    `beam3DTransformation` 同源，守卫 `cases/verify_mct_load_transfer.py`
>    **23/23**（局部轴三分支、合力/合力矩、四条闭式挠度、自重、合并语义）。
> 2. **竖向构件轴系告警 + opt-in 对齐**。实测：沿全局 Z 的梁，本内核取
>    「局部 y∥全局 X」，Midas 取「绕杆轴 −90°」，同一 `SB(H,B)` 下两者
>    **IY/IZ 换了方向用**。0.8×0.3 竖柱实测 Midas 1.001603e-02 m / FEM
>    7.122510e-02 m（比值 7.111），且两侧各自都与闭式解 `PL³/3EI` 对得上
>    —— 是**约定差不是算错**。默认只报不改（`mct_io._axis_convention_warning`），
>    `read_mct(..., align_vertical_axes=True)` 才复制实常数做互换。
>
> **逐值对拍结果（2026-12-10 晚扩到 3 个模型）**：`frame_a.mct` 修正约束串 +
> 轴系对齐后 **4.171e-06**、`frame_b.mct` **1.204e-06**（`*FRAME-RLS` 两侧均省略）、
> `g11zero.mct` **3.190e-06**（33 节点/52 单元/**198 个自由度**，49 步写入零异常，
> 同时压住 CNLD 合并修复、自重折算、C50 库材料、`SB(H,B)` 反算、多节点约束展开
> 五件事）。三者都覆盖 6 个自由度、含转动分量，且**转动比平动更准一个量级**
> （8.59e-07 / 9.00e-07 / 2.03e-06）—— 残差全部落在 6~7 位有效数字的末位舍入里。
> 对拍脚本 `cases/midas_verify_external_mct.py`，明细见报告 §68。
> 边界：Midas 侧施加的是本程序折算出的等效节点力（`/db/CNLD`），**不是**
> `/db/BMLD`（该端点的 JSON schema 各种组合都返 `Wrong Field`，无法确认），
> 因此不主张「Midas 梁荷载 ≡ FEM 折算」；对齐模式下矩形截面的 H/B 在 FEM 里
> 换了方向，**位移与杆端力可对拍、应力方向不可**；本节不升 Y/P/N，
> 也不并入既有 Midas PASS 计数。详见 `cases/midas_validation_report.md` §66
> 与 `cases/midas_feature_gap.md` §7。
>
> **立面约定差与 3D 内核 Z-up 硬编码（2026-12-10）**：本程序**并存两套立面**——
> 2D 桥型族（`BridgeSpec` → APDL / FEM-Eigen 2D）在 **XY** 立面、重力 **−Y**
> （`ansys_bridge.py`：`SFBEAM` 正 q 产生 −Y）；3D 通道（`ModelSpec3D` /
> `mct_io`）与 Midas 同为 **XZ**、重力 −Z（`model_spec_3d.py:17`）。两者差一个
> 绕全局 X 轴 −90° 的旋转 `(x,y,z)→(x,z,−y)`；直接互换而不变换得到的是
> **躺倒的桥**（跨径仍在 X、桥面立到 Y），而位移云图看不出来。
> 新增前处理 `plane_convention.py`：`detect_plane` / `rotate_to_plane(to='XY'|'XZ')`
> / `warn_if_not_xz`，变换节点、荷载分量、约束自由度、全局向单元荷载、重力，
> **截面实常数不动**（刚体旋转）；局部向单元荷载显式拒绝。守卫
> `cases/verify_plane_convention.py` **35/35**，最强判据是「同一悬臂在两种立面上
> 顶端位移分量满足 `u'=R u`」，用**矩形截面（IY≠IZ）**，一旦旋转后换用了另一根
> 惯矩立刻挂。
>
> 该守卫第 [6] 组顺带钉死一条**内核边界**：`beam3DTransformation` 的参考向量
> 硬编码 `ez=(0,0,1)`，"局部 z"永远贴全局 Z，所以 **Y-up 模型喂 3D 内核会把
> 竖向弯曲落到 IZ 上**，矩形截面竖向挠度差 `IY/IZ` 倍（0.3×0.4 实测 **2.250000**，
> 静默无报错）。结论：3D 内核只接受 XZ 立面，`to='XY'` 的产物只给 2D 通道用。
> 边界：不改内核、不升 Y/P/N、不并入 Midas PASS 计数，详见
> `cases/midas_validation_report.md` §67 与 `cases/midas_feature_gap.md` §7.5。
>
> 同期修了两处前处理正确性问题：① `_BENIGN` 漏登记 `*BEAMLOAD`，导致 losses
> 里出现「未识别的段 `*BEAMLOAD` 已跳过」的**误报**（荷载其实已折算进模型）；
> 加两条结构守卫（含**扫源码**比对"被 parser 消费的段名 vs `_BENIGN|_LOSSY`"），
> `verify_mct_io.py` **91/91**。② `/db/CNLD` 旧写法"每自由度一条 ITEMS"在大模型
> 上**逐条静默失败**（`g11zero` 失败 29/33 条 → 位移全 0、判据只报「相对偏差 1.0」），
> 改为按节点合并成一条 ITEMS、6 分量齐全。
>
> **等价子集判定法（本轮方法论收获）**：判定"能否对拍"的标准**不是**"文件里有
> 没有本程序不支持的段"，而是**两侧实际装配出的方程组是否相同**。结构性未还原项
> （`*RIGIDLINK` / `*FRAME-RLS`）若 `build_midas` 也主动省略（`ModelSpec3D` 里没有
> 承载它们的字段），则两侧都是"去掉该项后的子集" → **等价，可对拍**；只省略一侧
> 才是真排除。结论必须写明"验证的是去掉 X 后的子集，不是原始模型"。
> 按此法，`g11zero`（12 条 losses 里唯一结构性项是 `*RIGIDLINK`，其余 11 条全是
> 移动荷载/绘图/钢束标注/分组等非结构段）与 `frame_b` 都从"排除"变成"可对拍"。
>
> **真正的功能差距（新登记 G20/G21）**：`*RIGIDLINK`（刚性连接，一主多从）与
> `*FRAME-RLS`（梁端铰接释放）本程序**都不支持**，缺了它们杆端弯矩与挠度都会错
> 且不报错；根治分别需内核支持约束方程 / 单元端部释放静力凝聚，属内核改动。
>
> **仍未对拍（工具限制，非能力差距）**：`t_composite` / `t_beam_30m` /
> `cfst_2span_A|B` 的截面是数值型（T/CFST/组合）。探针扩到 18 种组合
> （`cases/_probe_sect_psc.py`）后确认：`SECTTYPE ∈ {PSC, COMPOSITE}`、
> `DBUSER+SHAPE ∈ {PSC, T, ...}` 报的是「截面尺寸输入有错误」而**不是** `Wrong Field`
> ——**类型名/形状码被接受、`vSIZE` 尺寸序列未知**，需像 `SB(H,B)` 那样物理标定才能用。
> 另钉死：`vSIZE` 输入必须**正好 8 位**（6/10 位都报同一句），`SECT_I` 必须嵌在
> `SECT_BEFORE` **内部**（写成顶层也报同一句，极易误判成"类型不对"）。
> 故这批模型仍只能验到"能导入、能求解"。

## 1. 已实证打通的四个环节

| 环节 | 证据 | 状态 |
|---|---|---|
| 自然语言 → 建模参数 | `verify_nl_to_cases.py` 16/16：CB01 参数逐项一致 + 多集中力逐条定位 + 混合支座语义 + 阶段 N 非等跨支座/局部 UDL 正向落地断言（规则通道，不联网） | ✅ 已实证 |
| 自然语言 → 车道荷载 → 组合 | `verify_lane_load.py` 20/20（车道词含否定式识别、Lane2D 映射、规范 qk/Pk/μ、真实组合消费）；NL02 端到端 PASS（影响线包络 + 三组合 has_live=True） | ✅ 已打通（B\* 档，无 ANSYS 车道通道） |
| 自然语言 → BridgeSpec（映射层） | `nl_to_bridge.py::model_spec_to_bridge`：以 `ModelSpec` 为真源，一句话生成的 `.dat`/`.inp` 与 CB01 归档 SHA 逐位一致；跨中集中力按坐标落最近节点 | ✅ 已打通（等跨工况） |
| 自然语言 → FEM/ANSYS → 对比（端到端） | `run_nl_cases.py` NL01/NL03/NL04/NL05/NL06 真跑：FEM-Eigen + ANSYS 18.0 均 exit=0，对拍 PASS；独立闭式解 50 项（UDL / 多集中力 / 简支梁 / 三弯矩非等跨与局部 UDL）直打 ANSYS CSV 全过 | ✅ 已打通（等跨 + 多集中力 + 混合支座 + 非等跨 + 局部 UDL） |
| BridgeSpec → FEM-Eigen `.dat` | 33 个算例目录均有前处理输出；`run_all.py check` 产物指纹 | ✅ 已打通 |
| BridgeSpec → ANSYS `.inp` | `ansys_bridge.spec_to_apdl()` 单一数据源；BEAM3/BEAM4/LINK180/BEAM188/COMBIN14/NLGEOM 均有归档 | ✅ 已打通 |
| FEM / ANSYS / 闭式解对拍 | `run_all.py check --strict-hash` 35/35 + `verify_analytic_anchors.py` 50/50（独立闭式解，正交双链） | ✅ 已打通 |
| 空间桁架 vs ANSYS LINK180（2026-11-20） | `run_cases_truss.py` CB3D18：60m 空间钢桁架（34 节点/109 全 TRUSS）真跑 FEM-Eigen 3D + ANSYS 18.0 LINK180，0 error/0 warning，位移相对差 2.4e-8、109 根杆轴力逐位一致、反力平衡残差 0；补上 6 桥型 × ANSYS 对拍矩阵最后缺的 truss 一格。荷载双写（顶层 `*CLOAD` + 阶段 `*STAGE_LOAD` 同值），线性报告器与阶段求解器各读一段、不重复；`verify_truss_dual_load.py` 10/10 锁住口径。根因是两入口读不同荷载段（非阶段求解 bug），未改内核 | ✅ 已打通（荷载双写；非线性/索单元/施工阶段桁架链不含） |
| 校核报告 → 分档计算书 | `merge_calcbook.py` 35 份 `*_calcbook.html`（每章标注 A/B/C/B\* 档），`verify_calcbook.py` 181/181；只做文档合流、不重算力学、报告 SHA 未变 | ✅ 已打通（阶段 I/N，CB3D18 加入后 35/181） |
| 映射层剩余工况 | **已落地（阶段 J/N）**：NL03 多集中力（`extract_loads` 逐条定位修复了全局串位 bug）、NL04 混合支座（fixed 在 2D 竖向弯曲退化为 pinned）、NL05 非等跨支座、NL06 局部 UDL（三弯矩闭式解直打 CSV）；原降级 note 降为解析失败时的兜底 | ✅ 可表达工况全部打通 |
| 统一自然语言入口（阶段 K，B4 覆盖 CB05） | `run_cases.py` 的 CB01~CB04 改由等价中文描述经 `parse_full → model_spec_to_bridge` 生成；`verify_unified_entry.py` 逐位比对生成的 `.dat/.inp` 与冻结归档（CB02 显式写腹板2cm/翼缘2.5cm，CB03 自重由算例开关显式开启，CB04 按位置落节点6/16）。**阶段 B4** 起 CB05 弹性支座由 `ModelSpec.Support.k`（N/m，记数与 kN/m 换算均支持）表达、映射层落到 node 11，守卫 12/12 逐位比对；`verify_spring_support.py` 25/25（默认零污染、位置重合才落地、刚度不误读为荷载、非等跨透传） | ✅ 可表达工况全部统一，无手写入口 |
| 独立 APDL 生成路径对拍（阶段 M） | `independent_apdl.py` 手写参数化 APDL（不经 `spec_to_apdl`）→ `IND01_independent_apdl`，真跑 ANSYS；`verify_independent_apdl.py` 12/12：两 `.inp` 结构不同（参数化 *DO vs 逐条 N/E + 独立数组/ETABLE 名），结果 CSV 与 CB01 逐位一致（最大差 0），闭式解锚点全过；`midas_compare_ind01.py` 另做 Midas 交叉验证 306 项 0 失败 | ✅ 已打通（阶段 M 本身仍 ANSYS BEAM3；第三方 Midas 验证已完成） |
| MIDAS 第三方数值对拍（2026-12-01，含 B 类 3D） | `midas_batch_compare.py --all`：2D CB01~CB05、NL01、NL03~NL06 比对 `DISPLACEMENTG`/`REACTIONG`/`BEAMFORCE`，**10/10 PASS、3121 项、0 失败**（位移 ≤4.16e-10、反力 ≤6.42e-09、梁内力 ≤4.36e-06）；`midas_batch_compare_3d.py --all`：3D CB3D01/02/03/04/06/07/08/09/18/32 建 VALUE 截面、折算一致节点荷载与自重、桁架轴力走 `TRUSSFORCE`，**10/10 PASS、3198 项、0 失败**（最差 ≤4.74e-08）；`midas_compare_ind01.py` 独立 APDL 306 项 0 失败；`midas_triangulate.py --all` 对 10 个 2D + 11 个 3D 做 FEM↔ANSYS↔Midas 三方一致性 **21/21 PASS、6465 项**（位移 worst ≤1.05e-06、ANSYS↔Midas ≤2.26e-09；CB3D32 因 ANSYS 剪切口径差未纳入）；C 类可比子集：`midas_compare_curvature.py --all`（CB3D24/26/30，κ0→等效节点力矩）+ `midas_batch_compare.py --case NL02/NL07`（车道等效静力荷载），**737 项 0 失败**；报告 `cases/midas_validation_report.md` §3.3/§9/§10/§11，守卫 `cases/verify_midas_report.py` 已同步 | ✅ 已打通（**2D 10 + 3D 10 算例**，另含 IND01、2 个三方算例与 5 个 C 类可比子集；非线性/自定义单元见报告 §4/§11.3，不扩大结论） |
| 预应力 / 徐变 / 车道荷载专项复核（2026-12-01） | 预应力 6 组守卫 **640/640 PASS**；徐变 `verify_creep_kappa_3d` 46/46 + CB3D31 真跑 8/8（θ₂=0.2926502、φκ=0.91731475、Eeff=1153501.1 Pa）；车道荷载 `verify_lane_load` 20/20、`verify_pk_span_basis` 30/30，真跑 NL02/NL07 各 1683 项 0 坏值；三类 Midas 可表达性均记 C（仅等效子集可比）。顺带修复 14 个守卫因新增 `discrete` 触发的 `DEFAULT_DAT_SHA` 缺键回归，并同步 5 处过时 MIDAS 断言；详见 `cases/midas_validation_report.md` §7 | ✅ 可执行验证全绿；Midas 整例 1:1 对拍仍不可宣称，能力矩阵 P/N 不升格 |
| 非等跨支座 / 局部 UDL 端到端（阶段 N） | `nl_parser` 正向识别「支座 0m 15m 40m」与「0~20m 均布」，`nl_to_bridge` 在 build 之后落地 `BoundaryDef` / 多条 `ElemLoadDef`（分数精确对齐网格：15 m 在 40 m 梁上取 24 单元→node10，不就近到 16 m）；NL05/NL06 FEM+ANSYS 双求解器 PASS，三弯矩闭式解 14 项直打 CSV（锚点 50/50）；`verify_nl_to_cases.py` 16/16 把原降级断言改为正向落地断言 | ✅ 原降级工况已打通；弹簧刚度 `k` 于阶段 B4 纳入 ModelSpec |

| 运行产物清理（阶段 O） | `cases/clean_artifacts.py` 白名单 + git 跟踪文件保护的 dry-run/--apply 清理：回收 Studio `out/`、`output/`、`__pycache__`、`cases/` ANSYS 中间文件、`nl_closure/` 产物与 FEM 三个历史构建目录（`_d_build`/`_clean_build`/`_c_build`），保留当前 `build/` 与全部入库证据。实测删 4422 文件 / 990 MB，全绿（34/34+FRESH，守卫全过），环境诊断五项 OK | ✅ 已落地（可重复执行，不改源码/归档） |
| 弹性支座统一入口（阶段 B4，2026-11-24） | `model_spec.py::Support.k`（N/m，默认 0、负值拒绝）+ `nl_parser` 识别「20m处弹簧支座刚度2e6N/m」「2000kN/m」换算并排除误读为荷载 + 位置不重合登记 note + `nl_to_bridge` 等跨/非等跨两路落地 `BoundaryDef.k`。CB05 `.dat/.inp` 与冻结归档逐位一致、ANSYS 接地 COMBIN14 弹簧力对拍在 recompute 12/12 内 PASS（反力平衡残差 0）；`verify_spring_support.py` 25/25、`verify_unified_entry.py` 12/12；默认零污染（无弹簧时全部 k=0、CB01 `.dat` 逐位不变） | ✅ 已打通（接地弹簧，非耦合单元；FEM-Eigen 内核零改动） |
| 惯容两种模拟方式统一入口（阶段 S4，2026-11-26） | 新增 `inerter_modes.py`：方式 PORT 直接给 b 建原生 INERTER（.dat 含 `BI=`、零污染），方式 CE 给 m₂/α 生成 AOD 式 ANSYS CE+MASS21 .inp（`b=α²m₂`），内部状态 u₂=αu₁ / F₂=(b/α)a₁ 可选输出（with_internal）。两种方式端口频率同一闭式 sqrt(k/(m+b))/2π；模块生成的 .inp 经 ANSYS18 真跑得 1.186270906 Hz，与手写基准逐位一致。新增 `cases/verify_inerter_modes.py` 守卫与 `cases/inerter_ce/demo_two_modes.py` 演示。能力矩阵 P 不升 Y | ✅ 双模式可选、真跑对拍 |
| ANSYS aod-2026 多变速比 CE（阶段 S7，2026-11-27） | ANSYS `examples/aod-2026.txt` 用三组 CE 实现位移相关的多传动比：辅助质量 m₂ 的 rm 随 \|ux1\| 分段变化（3 → 线性 3→5 → 5），RK=3 放大弹簧 k₂=1000，RC=2 放大阻尼 c=400。FEM-Eigen 新增 `dynamic_newmark_ce_3d.hpp::solveNewmarkDynamic3D_CeVariable`：`CeRatioRule` 每步用上一步主位移刷新 CE 系数、重建 TᵀMT（步首冻结、步内固定，与 APDL 循环同口径），`forceFreq` 支持连续正弦荷载，`T3,` 行输出 rm 序列。等价端口式 (1000+50rm²)ü+1600u̇+109000u=10000sin(4πt)。验算：ANSYS 真跑 exit=0；三组 CE 位移关系 u₃=rm·u₁（6e-8）、u₁₁=3u₁、u₁₀₁=2u₁（1e-10）精确；用 ANSYS ux1 序列按同规则复算 rm 误差 5e-7（规则逐位一致）；固定 rm=3 线性对照 2Hz 稳态 FEM 0.0684 vs ANSYS 0.0662 m、相位差 0.068 rad。变速比全历程 max\|Δu\|=0.059m（44%），源于 ANSYS 把从属自由度保留为独立 Newmark 状态（v_slave 含 ṙm·u 附加项，实测峰值 1.36 m/s），FEM 精确缩聚取 v_slave=rm·v_main；rm 频繁跳变下该差异逐步累积为瞬态相位差，不影响规则/位移关系/稳态幅值。报告 `aod2026_report.html`。此项 P（能力已实现、数值口径待收敛），不升 Y | ⚠️ 已由 S8 修复（缩聚→全自由度 Lagrange） |
| ANSYS aod-2026 多变速比 CE 逐位对拍（阶段 S8，2026-11-27，修复 S7 的 44% 差） | 修复 S7 两处根因，实现与 ANSYS **逐位对齐**：① 新增 `dynamic_newmark_ce_3d.hpp::solveNewmarkDynamic3D_CeVariableLagrange`——**全自由度 + Lagrange 乘子**（每步步首用上一步主位移刷新 CE 系数、重建 G/c，从属自由度保留独立 Newmark 状态、速度含 ṙm·u 历史项），替代 S7 的精确缩聚（缩聚强制 v_slave=rm·v_main 丢历史项）；② 积分改为**纯 Newmark β=0.25250625、γ=0.505**（ANSYS 日志 "USING NEWMARK ALGORITHM"，β=(γ+1/2)²/4，γ>1/2 带轻微数值耗散），β 必须取精确值（5 位小数 0.25251 会在 rm 非线性反馈下累积 ~10% 漂移）。结果：全 120 步位移时程 max\|Δu\|=4.98e-11 m（相对 3.8e-10，机器精度），变速比 rm 序列逐位一致；S7 的 44% 差彻底消除。`compare_aod2026.py` 修复索引错位 bug（aod[i]→aod[i-1]）。报告 `aod2026_report.html` 更新 | ✅ 真跑对拍（机器精度逐位一致） |
| 惯容四方式正弦力位移时程对拍（阶段 S5，2026-11-26） | FEM-Eigen 增 `inerter_td_probe.cpp`（读通用 `.dat`，Newmark `loadType=3` 完整正弦，opt-in 零污染）；新增 `cases/inerter_ce/gen_td_cases.py` 生成四方式数据文件：FEM PORT（原生 INERTER b）/ FEM MASS（等效质量 b）/ ANSYS CE（MASS21 m₂+CE 放大 α）/ ANSYS EQMASS（MASS21 直接给 b）。固定端口 b=α²m₂=800kg，α=2/4/8，正弦力 F0=1000N、f=2Hz、3 周期、600 步。`compare_td.py` 按共同时刻对齐逐点比：`FEM PORT vs FEM MASS` 与跨 α **逐点差 0**；`ANSYS CE` 跨 α 差 0、CE vs EQMASS 差 ≈1e-12；**FEM vs ANSYS 最大相对差 5.0e-4（0.05%）**，与 α 无关（两家 Newmark 实现/时间步差异，非物理差异）。ANSYS 四例真跑 exit=0、无 ERROR/WARNING。报告 `inerter_timehistory_report.html`（内嵌 Chart.js 曲线）+ `compare_td_report.txt`。结论：端口等效四方式时程一致，α 只改 CE 内部状态（u₂=αu₁、F₂=(b/α)a₁）；CTest 50/50、`run_all.py check --strict-hash` 45/45 全绿。能力矩阵 P 不升 Y | ✅ 真跑对拍（误差量化，非折算） |
| FEM 侧 CE 精确缩聚机构（阶段 S6，2026-11-27） | 新增 `FEM-Eigen/dynamic_newmark_ce_3d.hpp`（独立 opt-in 模块，不改既有求解器）：含 `*CE` 的模型自动走精确缩聚动力路径，选 CE 从属自由度构造 u=Tq+c，对 M/K/C/F 做 TᵀMT 缩聚，等价复现 ANSYS CE 质量放大机构且无罚函数伪刚度。`inerter_td_probe.cpp` 增 `T2,` 行输出内部状态 u₂/v₂/a₂/F₂=m₂a₂（非 CE 模型 CSV 逐字不变）。`gen_ce_mechanism.py` 生成 α=2/4/8 真 CE 机构 `.dat`（真实 m₂=200/50/12.5kg，约束 α·UX(1)−UY(2)=0，b=α²m₂=800kg）。`verify_ce_mechanism.py` 验收：FEM CE 跨 α 及 vs PORT/MASS/等效质量**端口逐点差 0**（精确缩聚机器精度）；vs ANSYS CE 相对差 5.015e-4（同 S5，与 α 无关）；内部 u₂=αu₁ 误差 1e-15、a₂=αa₁ 误差 1e-13、F₂=(b/α)a₁ 误差 ≤3e-11，α=2→8 内部行程峰值 0.029→0.117m（×4）、真实质量受力峰值 546→136N（÷4）。至此 FEM 侧三条路径（原生 INERTER / 等效质量 MASS / CE 缩聚机构）齐备，端口等效与内部物理差异均可在本程序内验证。能力矩阵 P 不升 Y | ✅ 真跑对拍（内部状态可观） |
| 端口等效 ≠ 内部物理等效（阶段 S3c，2026-11-26） | 同一端口惯容 b=α²m₂=800kg，AOD 的不同 (α,m₂) 组合给出**相同频率/端口力**、但**不同内部行程与质量受力**：u₂=αu₁（2u/3u/4u），F₂=(b/α)a₁（222/148/111N），而端口 F=αF₂=b·a₁=444N 恒定。ANSYS 真跑 α=2/3/4 三例频率同为 1.1862709Hz、行程比严格 2/3/4；`verify_alpha_equivalence.py` 复核。**原生 INERTER 只有 F=b·a 端口本构，没有内部质量/行程概念**，因此 b 相同即完全等效；AOD 的等效质量相同不代表物理模型相同 | ✅ 真跑对拍 |
| AOD 质量放大 = 接地惯容（阶段 S3b，2026-11-26） | `examples/##AOD_ANSYS.TXT` 的 `CE,next,0,2,Ux,4.0,4,UY,-1` 是 u4=4u2 的固定比质量放大；去掉附加弹簧(R,4=4000)与 Rayleigh 阻尼后等效为接地惯容 b=α²m₂=800kg。新增 `cases/inerter_ce/aod_no_spring.inp` ANSYS18 真跑：单自由度 f1=1.186270906 Hz、u4/u2=4；FEM 探针第 11 项 `AOD_GROUNDED` 用原生 INERTER b=800 得 1.1862709057 Hz，闭式同值，`verify_aod_grounded.py` 三方逐位一致。**注意** ANSYS MASS21 的 R 实常数按 MASSX/MASSY/... 顺序，辅助节点只放开 UY 时必须写 `R,3,0,50,0,0,0,0`。能力矩阵 P 不升 Y | ✅ 真跑对拍（非折算） |
| ANSYS CE 弹簧质量验证惯容 + 相对位移放大（阶段 S3，2026-11-25） | 新增 `cases/inerter_ce/inerter_ce.inp`：ANSYS 18.0 真跑，用 `MASS21` 辅助质量 b 加 `CE,1,0,3,UX,1,1,UX,-1,2,UX,1`（u3=u1−u2）实现两端惯容，配 `COMBIN14` 弹簧 K1/K2；主质量 M=1kg、K1=1000N/m、K2=100N/m、b=10kg。`verify_ce_inerter.py` 同时核对 CE 恒等式、ANSYS(CE)/FEM-Eigen(原生 INERTER)/2×2 闭式三方频率与振型比：f1=0.479670389Hz、f2=5.280771230Hz 逐位一致，一阶 `u2/u1=-9.9092`（放大 9.91 倍），二阶 +1.0092；ANSYS 无 ERROR/WARNING。FEM 探针增第 10 项 `CE_REF` 锚点（闭式+放大判据），CTest 仍 50/50。**边界**：这是 ANSYS 等效实现验证，不是 ANSYS 原生惯容单元；能力矩阵仍 P 不升 Y | ✅ 真跑对拍（非折算），可重复执行 |
| 离散惯容单元（阶段 S2，2026-11-25） | FEM-Eigen `fem_3d.hpp` 新增 `*ET INERTER` / `*EN BI=惯容kg SD=自由度`，按 `F=b(a1−a2)` 装配一致质量阵 `b[[1,−1],[−1,1]]`（半正定、无自重、静力 K 与阻尼 C 均零贡献）；`dynamic_newmark_3d.hpp` 对 `massMode=1` 行和集中模式显式拒绝，避免抹掉惯容的非对角质量。BridgeStudio `model_spec_3d.py::Element3D.inerter_b` + `BI=` 零污染导出、校验；`apdl_io.py` 识别自扩展 `INERTER`（`R,BI`、`KEYOPT(2)` 定自由度）。验收：`discrete_elements_probe` 质量阵四项锚点 + 接地惯容模态 `sqrt(k/(m+b))` + 静力零贡献 + Newmark 阶跃闭式 + 集中质量负例全过，CTest 50/50（第 49 项探针扩展为 9 项）；`verify_discrete_elements.py` 零污染/opt-in/负例/APDL/端到端全过。**边界**：无 ANSYS 原生惯容单元可对拍，仅闭式锚点；接地需连全约束节点，能力矩阵 3D 记 P 不升 Y | ✅ 内核 opt-in（默认零污染） |
| 离散弹簧/质量/阻尼单元（阶段 S1，2026-11-25） | FEM-Eigen `fem_3d.hpp` 新增 `*ET SPRING/MASS/DAMP` 与 `*EN SK=/SM=/SC=/SD=`（与 B3 剪切修正 `K=` 不冲突），分别装配进 K/M/C；`assembleDampingMatrix3D()` 与 Newmark 的 Rayleigh 阻尼叠加。BridgeStudio `model_spec_3d.py::Element3D` 增对应字段与零污染导出；`apdl_io.py` 把 COMBIN14/MASS21 正向导入（KEYOPT(2) 映射自由度，转动质量/各向异性质量显式拒绝）。验收：FEM `discrete_elements_probe` 四项（解析含负例、TRUSS+SPRING 并联静力、点质量模态、DAMP 阶跃响应）全过，CTest 50/50；`verify_discrete_elements.py` 零污染/opt-in/负例/端到端全过，既有守卫 308+234+56+34+70 全绿。**边界**：接地请连至全约束接地节点；无 ANSYS 瞬态对拍，能力矩阵 3D 记 P 不升 Y | ✅ 内核 opt-in（默认零污染，非接地弹簧支座新入口） |
| 组合体系 Python 侧加固（阶段 B1-A，2026-11-24） | `solver_3d.detect_kind()` 对 `cooperative=True` 但 `system` 缺失的矛盾模型显式 `ValueError`（原静默落 `cable_stayed`，丢弃协作意图）；`coop_completion_3d.iterate_completion_targets()` 的逐轮 `trace` 增 `sum_drift_rel` 与四类阈值余量 `margin_*`（**设计辅助量，不参与 `coop_ok` 判据**）。`verify_solver_3d.py` 69/69、`verify_coop_completion_3d.py` 51/51、`verify_combo_system.py` 115/115；既有 CB3D25/27/28 归档逐位不变、能力矩阵组合体系格不升格 | ✅ 已落地（消除静默落单；FEM-Eigen 内核零改动） |
| 制造线形反算 κ0（阶段 B2a，2026-11-24） | 新增 `curvature_from_profile.py`：离散线形 `y(x)` 用局部二次拟合求 `y''`，`κ0=sign·y''`（默认 -1=制造上拱抵消下挠），`EI` 只算对照量 `M0=EI·κ0` 不参与反算；`apply_curve_to_model()` 深拷贝写回 `ModelSpec3D.Element3D.k0y/k0z`（opt-in、不就地改）。`verify_curvature_from_profile.py` 29/29（抛物线/不等距闭式锚点、9 类负例、深拷贝零污染、报告同源）；B5 三守卫 67/17/34 不变。**边界**：一阶几何近似、非实测制造参数、不进求解、`3D=P` 不升格 | ✅ 已落地（设计辅助层，FEM-Eigen 内核零改动） |
| 全桥阶梯 κ0 对拍（阶段 B2b，2026-11-24） | 新增 CB3D30：3×10 m 三跨连续梁 12 单元阶梯 `K0Z`（My 图离散演示），FEM `example_3d_report --curvature-detail` vs ANSYS 18.0 BEAM4 等效节点力矩真跑：80 项逐节点位移/转角逐值对拍**最大相对差 0**、0 error/0 warning；共享节点力矩正确累加、曲率明细 NELEM=10（非零单元）。`verify_curvature_fullbridge.py` 30/30；登记 run_all/recompute（42/42 golden）、计算书 B 档（merge_calcbook 42/42、verify_calcbook 217/217）。**边界**：演示阶梯非真实全桥 My 反算、端内力需扣 `EI·κ0` 才与 ANSYS 本构同口径、B5 仍 P | ✅ 已打通（多单元变曲率，FEM-Eigen 内核零改动） |
| 内核级协作体系成桥态找形（阶段 B1-B，2026-11-24，**用户放行内核**） | FEM-Eigen `cable_solver.cpp` 新增 opt-in `COOP_FIND=1`（默认 0）：内层无应力索长循环外再包一层定点迭代，把斜拉索成桥实际索力写回目标力（悬索不写回），16 轮到自洽；`[COOPERATIVE]` 段内联 `coop_find_cycles` / `coop_find_drift` 两行（仅 opt-in）。新增 CB3D29 归档：内核自身 `coop_ok=1`、`r_tower=4.760094e-2` 四类同时命中，82 根成桥索力与 Python 3B 的 CB3D28 逐值一致（最大相对差 6.2e-10）。FEM 第 46 项 CTest 46/46（默认零污染：去开关 `coop_ok=0`、无新行）；BS `verify_combo_kernel_find.py` 24/24、golden 43/43、计算书 227/227、recompute 12/12。**边界**：ANSYS 链沿用 CB3D28（不重复真跑、不冒充新第三方验证）、目标力非严格守恒、不宣称规范成桥优化、组合体系格不升 `Y` | ✅ 已打通（内核 opt-in，既有 45 项 CTest 与归档逐位不变） |
| 3D Timoshenko 剪切变形梁（阶段 B3，2026-11-24，**用户放行内核**） | FEM-Eigen 新增 opt-in `SHEAR3D`（默认关）：`ASY/ASZ` 有效剪切面积与 `KY/KZ`/`K` 修正系数两种输入，缺项/双给/负值/非 BEAM 显式拒绝；线性装配、杆端力、共转链共用 `beam3DStiffnessForElement`，opt-in 质量矩阵补 ρA/ρI。第 47 项 CTest 28/28。CB3D32：2 m 悬臂 20 单元，SHEAR3D 端挠度 1.7527572e-5 m 命中闭式；ANSYS BEAM188 RECT+显式剪切修正真跑 0 error/0 warning，48 项逐节点 UZ/ROTY 对拍 PASS（端挠度 rel 1.12e-3，近固端小量 1e-8 绝对带），`verify_timoshenko_3d.py` 只读守卫。**边界**：单元级课题，不覆盖全桥/阶段/dφ-κ0；能力矩阵仍 P 不升 Y | ✅ 已打通（内核 opt-in，既有 46 项 CTest 与归档逐位不变） |
| dφ-κ0 龄期松弛耦合（阶段 B2c，2026-11-24，**用户放行内核**） | FEM-Eigen 新增 opt-in `K0COUPLE`/`K0T`（模型级 + 单元级），默认全关：`φκ(t)=φ0·((t−tκ)/(βH+t−tκ))^power`、`Eeff(t)=E/(1+χφκ)` 同时进线性装配/共转链/κ0 固端矩，χφ 消去自平衡继续成立；旧 `DPHI` 在耦合下关闭，避免同一应力被 χφ 与 Δφ 双计。龄期倒退、无 κ0、负 K0T 显式拒绝；阶段模型补齐徐变曲线参数。第 48 项 CTest 36/36、全量 50/50。CB3D31：10 m 悬臂 tκ=7 d、t=7→28 d 端弯矩，8 项逐值 PASS（θ₂=0.2926502，闭式 rel≤6.6e-11），off 基线仍走旧 Δφ（θ₂=0.3130350），`verify_creep_kappa_3d.py` 守卫全绿、golden 45/45、计算书 238/238。**边界**：两步解析 + FEM 真跑，无商业软件，按 C 档保守登记；不覆盖全桥/索/大转动，能力矩阵仍 P 不升 Y | ✅ 已打通（内核 opt-in，既有 47 项 CTest 与归档逐位不变） |
| 离散机构数据模型与导出器（阶段 D1，2026-11-28） | 新增 `discrete_spec.py`：3D 离散机构规范模型 `DiscreteModel`（独立于 2D `BridgeSpec`，因 `readModel3D` 需 4 列节点/dof 1~6），覆盖 SPRING/MASS/DAMP/INERTER 四种离散单元 + CE 约束方程 + 位移相关变速比 `VarRatio`；`to_dat()` 导出 `*ET/*EN(SK/SM/SC/BI/SD)/*CE/*BOUNDARY/*CLOAD`，`to_cfg()` 映射 `VARRATIO/VR_*/FREQ/HHT`。`cases/verify_discrete_spec.py` 18/18（含端到端复刻 aod-2026 跑 inerter_td_probe 对拍 ANSYS max\|Δu\|=4.984e-11 m 机器精度）。能力矩阵 P 不升 Y | ✅ 数据模型 + 导出 + 对拍锚点 |
| 自然语言解析离散单元（阶段 D2，2026-11-28） | 新增 `discrete_nl.py`：规则解析（离线）把「质量/弹簧/阻尼器/惯容器/变速器 CE/位移相关变速比/方向/简谐激励」一句话建成 `DiscreteModel`，含单位换算（吨→kg、kN/m→N/m、kN·s/m→N·s/m、kN→N）；`model_doc` 注册第 13 格 `discrete`（`Kind`/`BUILDERS`/`SOLVER_OF`/`DEFAULTS`/`FIELDS` + `_DISCRETE_KIND_RE` 强词分类 + `from_text` 路由 + `build`/`summary`/`capability`/`validate` 分支），「弹簧支座」不误伤桥型。`cases/verify_discrete_nl.py` 33/33（分类/全类型解析/单位/构建/ModelDoc 集成/端到端跑探针）；能力矩阵 §1 主矩阵与 §3 白名单同步 13 格，`verify_capability_matrix` 324/324 | ✅ 解析 + 导出 + 端到端 |
| 离散机构动力求解 + 结果回读（阶段 D3，2026-11-28） | 新增 `discrete_solve.py`：`DiscreteResult`（标量 converged/steps/u_max/u_final + 时程 t/u/v/a + rm 序列 + CE 内部状态 u2/v2/a2/F2 + 端口基频）、`read_csv`（解析 `inerter_td_probe` 的 S/T/T2/T3 四类行）、`run_timehistory`（写 `.dat`+`.cfg`、跑探针、回读）、`modal_frequency`（从标准机构反推端口基频 sqrt(k/(m+b_eff))/(2π)）；`discrete_spec.to_cfg` 输出 `SNODE/SDOF/SM2/ALPHA` 让探针读对 CE 从属自由度；`model_doc.solve` 离散分支接入（端口基频闭式填入结果）。`cases/verify_discrete_solve.py` 19/19（read_csv 四类行、模态闭式三式、接地振子端到端、CE 内部状态 u2/u1=rm、ModelDoc.solve）。能力矩阵 P 不升 Y | ✅ 求解 + 回读 + 模态闭式 |
| 离散机构守卫整合与对拍锚点（阶段 D4，2026-11-28） | 三守卫入 CI（`guards.yml` 5o/9 + `py_compile` 清单加 `discrete_spec/nl/solve`）：`verify_discrete_spec` 18/18（含 aod-2026 vs ANSYS max\|Δu\|=4.984e-11 m **机器精度第三方锚点**）、`verify_discrete_nl` 33/33、`verify_discrete_solve` 19/19（**闭式锚点**：端口基频 sqrt(k/(m+b_eff))/2π 三式、CE 约束 u2/u1=rm、F2=m2·a2）；端到端探针段在 CI 无 exe 时 SKIP、纯 Python 段全跑。对拍锚点齐备：第三方（ANSYS aod-2026）+ 闭式（基频/CE 约束）。能力矩阵 P 不升 Y | ✅ 守卫入 CI + 双锚点 |
| 三支路位移相关变速比机构（阶段 E1-E4，2026-11-30） | 用户增量「主质量通过位移相关变速比连接弹簧/阻尼」→ 三支路变速机构（CE1 辅助质量 rm₁ 3→5、CE2 变速弹簧 rm₂ 2→3、CE3 变速阻尼 rm₃ 2.5→3.5，**全部线性**）。**FEM-Eigen**（提交 47f1ef0）：`inerter_td_probe` 支持多 `VARRATIO`（编号键 `VR_*_i`，单规则旧语法逐位兼容），内核零改动；旧 aod-2026 锚点 17 项逐位不变（umax=0.132010），三支路线性冒烟 u_max=0.1428 m 稳定（0.5 次方幂律在显式滞后更新下发散/混沌，用户拍板放弃）。**BridgeStudio**（提交 fca9342）：`discrete_nl` 新增 `k_var/c_var/var_points_k/var_points_c` 与 `_extract_var_branches`（依序剥除弹簧/阻尼变速子句，剩余归 CE1），`build_discrete_model` 建 3 CE + 3 VarRatio（节点2辅助/3弹簧/4阻尼），加固 `_extract_aux_ground` 负向前瞻避免误配；`discrete_spec.to_cfg` 多变速比导出（单规则旧格式逐位不变、多规则编号键），β/γ 默认对齐 aod-2026 ANSYS 口径 0.25250625/0.505；`discrete_solve.read_csv` 兼容多规则 T3（`T3,step,t,ruleIdx,ratio`）、`modal_frequency` 通用 CE 折算（从属质量/接地弹簧按 rm² 折算）；`discrete_topology` 阻尼器改标准 dashpot 符号（水平缸体+竖直活塞线偏右）；`model_doc` 摘要列出变速弹簧/阻尼支路。`cases/verify_discrete_multi_var.py` 30/30（解析/建模/基频 sqrt((1e5+2²×1e3)/(1000+3²×50))/2π=1.3479 Hz/to_cfg/端到端 n_rules=3 + 三条 rm 序列初态=rLo）。能力矩阵白名单 +4（k_var/c_var/var_points_k/var_points_c）、覆盖 19/13/6。全量回归全绿（capability 328）。`examples/aod-2026.txt` 恢复线性版。能力矩阵 P 不升 Y | ✅ 三支路变速 + 多规则回读 + dashpot |
| 辅助质量接地弹簧/阻尼支路（阶段 D7，2026-11-30） | 按用户增量要求「辅助质量通过弹簧 1e3 N/m、阻尼阻尼器 40 N·s/m 与地面连接」扩展：`discrete_nl` 新增 `k2/c2` 参数与 `_extract_aux_ground()`（只在「辅助…接地/地面」子句内取数，不误取主弹簧/主阻尼；kN/m、kN·s/m 换算），`build_discrete_model` 在有 CE 时追加 `SPRING(0↔2)`/`DAMP(0↔2)`（无 CE 给降级提示）；`port_frequency(m,k,b,k_aux,alpha)` 端口刚度折算 `k+α²·k2`，基频 `sqrt((k+α²k2)/(m+α²m2))/(2π)`，`model_doc.solve`/`_summary_discrete` 与 `discrete_solve.modal_frequency` 同口径（顺带修正摘要此前 CE 时 `b_eff=0` 的口径不一致）；拓扑图对跨中间节点的边绕到下方，辅助支路不穿主质量块；FIELDS 新增 `k2/c2` 控件，能力矩阵覆盖数 13/11/2→15/13/2、白名单口径同步；修复孤立「辅助质量 50kg」被 `_extract_mass` 误认主质量的隐患。`cases/verify_discrete_aux_ground.py` 21/21 + 1 SKIP（沙箱禁止写产物目录，端对端探针按 CI 同口径跳过），闭式锚点 `sqrt((1e5+9×1000)/(1000+9×50))/2π=1.3799056 Hz`。CI 加 5r/9。全量回归全绿（含 capability 324、model_doc 56） | ✅ 解析+建模+折算+拓扑+守卫 |
| 离散机构求解前拓扑图（阶段 D6，2026-11-30） | 新增 `discrete_topology.py`：纯标准库 SVG 拓扑图生成器 `topology_svg(model)`，按 `DiscreteModel` 的力学连接绘制接地符号、质量块、弹簧/阻尼器/惯容器（并联错行，标注参数与 dof）、CE 变速器虚线与放大比 `u2=α·u1`、位移相关变速比折线（`|u|≤dlo→rlo，≥dhi→rhi`）、节点激励箭头；多节点自动加宽、空模型有提示，图元带 `data-kind` 便于守卫。`ui_discrete.render` 在**求解按钮之前**以 base64 `<img>` 内嵌该图（白底、按 .dat 拓扑，不按几何尺寸）。`cases/verify_discrete_topology.py` 21/21（XML 可解析、七类图元齐备、图元数与单元数一致、放大比/变速比标注、多节点自适应、空模型、区块顺序）。CI `guards.yml` 加 5q/9 + py_compile 清单加 `discrete_topology.py`。能力矩阵 P 不升 Y | ✅ 求解前可视化 + 守卫入 CI |
| 离散机构界面路由修复（阶段 D5，2026-11-30） | 修复 `AttributeError: 'DiscreteModel' object has no attribute 'materials'`：根因是 `app.py` 原按 `doc.is_3d` 把所有 3d 模型送进 `ui_3d.render`，其 `hints_3d()` 把 `DiscreteModel` 喂给 `validate_model_3d`（期望 materials/sections），且后续假设结果是 `SolveResult`。修复三层：① `model_doc.hints_3d()/warnings_3d()` 对 discrete 短路（validate 本已短路），桥型仍走原校验器；② 新增 `ui_discrete.py` 专用区块（模型摘要 / .dat+.cfg 导出 / 求解 / 指标卡 / 位移与变速比时程 / CE 内部状态 u2、u2/u1、F2 / 时程 CSV 下载），`app.py` 在 `is_3d` 前按 `doc.kind == "discrete"` 分流；③ `DiscreteResult` 增加产物路径字段（`to_dict()` 口径不变）。`cases/verify_discrete_ui.py` 19/19：模型层短路 + app 路由顺序 + AST 确认 UI 不碰桥梁校验器/材料字段 + 产物路径 + **Streamlit AppTest 真渲染**（CI 无 streamlit 自动 SKIP 该项）。CI `guards.yml` 加 5p/9 + `py_compile` 加 `app.py/ui_discrete.py`。全量回归：discrete_ui 19 + discrete_solve 19 + discrete_nl 33 + discrete_spec 18 + model_doc 56 + capability 324 + b_class 234 + combo 120 | ✅ 界面崩溃修复 + UI 守卫入 CI |

## 1b. 回归可信度加固（2026-11-19 H 阶段）

> 解决的问题：`check` 绿只证明归档未被删改，**证明不了当前内核能复现**——
> 归档报告生成于 11-13~15，而 FEM-Eigen 内核 11-19 又有提交。H 阶段补齐
> 「源码变动可见 + 当前内核可复算 + CI 常态拦截」三层，不改内核、不动归档。

| 机制 | 文件 | 结论 |
|---|---|---|
| 源码指纹 | `cases/source_fingerprint.py`、`.regression/source_baseline.json` | 源码文件（FEM 内核 C/C++ + Studio Python + cases 驱动/守卫）sha256 聚合；`--compare` 报 FRESH/STALE/NO_BASELINE。baseline 只锚定建立时刻，不回溯假装证明历史归档一致 |
| 陈旧可见 | `run_all.py check` 增源码状态行 | 默认 STALE 仅提示不计入 N/N；`--require-fresh-source` 计入失败（CI 防回归用） |
| 当前内核复算 | `cases/recompute.py` | 备份归档 → 原驱动脚本在当前 FEM-Eigen/ANSYS 真跑 → 抽结果文件浮点序列按 rtol=1e-6 比对（非字节）→ **覆盖式恢复归档**。`--case 2d` 实测 11/11 一致（CB01~CB05 + NL01~NL06，全部 worst_rel=0），报告 `.regression/recompute_report.json`（FEM ff4e51c / Studio c4f3f84，复算时 HEAD）；归档 SHA 前后不变、strict check 34/34。阶段 L 修掉批量跑时 `rmtree` 触发环境删除保护导致的 CSV 竞态误判（改为从备份抽基准 + 覆盖式恢复） |
| CI 守卫 | `.github/workflows/guards.yml` | 9 编号步骤：编译 / check / check --strict-hash / 独立锚点 / nl+lane 守卫(pydantic) / 统一入口逐位守卫 / 独立 APDL 对拍守卫 / 分档计算书合流守卫 / 合流确定性复核，外加源码陈旧报告。**明确不跑 ANSYS 端到端与 recompute**（CI 无 Windows/许可/exe）；独立 APDL 守卫只读已归档 CSV，故 CI 可跑。本机 recompute 与其互补 |

口径：STALE ≠ 归档错误，只表示「归档可能不代表当前源码」，触发本机 recompute 复算；
复算一致才重新 freeze baseline。

## 2. 尚未自动编排的环节（本次未做，不伪称完成）

| 缺口 | 现状 | 最小接入路径 |
|---|---|---|
| **自然语言 → APDL/ANSYS 一键校核** | **已落地，含全部可表达工况**：`nl_to_bridge.py` 映射层 + NL01（等跨 UDL）/ NL03（多集中力）/ NL04（混合支座）/ NL05（非等跨支座）/ NL06（局部 UDL）端到端 PASS（见第 1 节）。阶段 K 起 CB01~CB04 并入同一映射入口；**阶段 B4** 起 CB05 弹性支座由 `ModelSpec.Support.k` 表达后并入（`verify_unified_entry.py` 12/12 逐位复现归档），全系列不再有两套建模入口 | 弹簧为接地弹簧（`*BOUNDARY K=` / COMBIN14），非任意方向耦合单元；非等跨/局部 UDL 已于阶段 N 消除降级 |
| **JTG D60 组合进入 CB 算例链** | **已落地，含真实 S_Q**：`emit_combo_section.py` 生成独立 `<stem>_combo.txt`，不碰冻结的 `compare_report.txt`。无车道算例（CB01/NL01）显式声明「S_Q 缺项、不是组合验算」；带车道算例 NL02 读 `combo_summary.json` 出真实三组合控制值（has_live=True，S_Q 由 example_influence.exe 影响线包络提供）。默认不调用则零产出 | 完整承载力验算仍需配筋/截面（capacity_2d / capacity_axial_2d，opt-in）；本附件只给组合内力，不给「验算通过」结论 |
| **计算书与 ANSYS 对比报告合流** | **已落地（阶段 I/N）**：`cases/merge_calcbook.py` 读 golden.csv 的 34 份冻结报告（纯标准库、只读、不重算力学），生成 34 份独立 `*_calcbook.html`（A:7/B:24/B\*:1/C:2）；**每章标注档位口径**，原文逐字搬运，附冻结 SHA / 判定行清单 / 口径边界声明。`cases/verify_calcbook.py` 176/176 校验档位全覆盖、原文完整、判定行无遗漏、报告 SHA 未变；CI 加两步（守卫 + 重生成无 diff）。力学图表仍走 `report_3d` 四出口（吃 SolveResult），本合流只做"校核报告→计算书"的文档转换，二者互补 | 完整力学计算书（含图表/截面验算）仍走 `report_2d/3d` 四出口；本合流不替代求解，也不把 C 档 PASS 升格 |
| **非同源独立建模对拍（MIDAS）** | **2D 与 3D 线弹性静力均已完成**：阶段 M 的独立 APDL 证明结果不依赖 `spec_to_apdl`；2026-12-01 起 Midas Civil NX 云端 API 对 10 个 2D 算例（3121 项）和 10 个 3D 静力算例（3198 项）完成位移/反力/内力对拍，0 失败，是真正的第三方软件数值验证，见 `cases/midas_validation_report.md` | 施工阶段 / 非线性路径 / 组合体系 / 惯容·CE·变速比尚未逐项对拍；按报告 §4 的 A/B/C/D 分类推进，不覆盖既有归档 |

## 3. 能力矩阵项：保持原口径

本次 A~E 五阶段工作**没有改动内核**，下列项维持 `能力边界矩阵.md` 的原标记，
不因新增守卫或文档而升格：

> 以下 2026-11-23 各条是当时的**历史边界快照**，不得回读为当前事实。
> B2a（线形反算 κ0）/ B2b（全桥 My 阶梯 κ0 对拍）/ B3（opt-in SHEAR3D）
> / B2c（opt-in K0COUPLE）后续已完成，当前证据见本文 §1 第 30、31 行；
> 四项均保持 `P ≠ Y`，未因 opt-in 能力升格。

- **Timoshenko / 剪切变形梁单元（阶段 B3，2026-11-24 已完成 opt-in）**：
  FEM-Eigen 3D **默认仍是 Euler-Bernoulli 三次梁**；写 `SHEAR3D=1` 后启用
  Timoshenko，`ASY/ASZ` 有效剪切面积与 `KY/KZ`/`K` 修正系数两种输入，
  线性装配、杆端力、共转链共用同源刚度。CB3D32 独立闭式 +
  ANSYS BEAM188 RECT 逐节点 50/50 PASS。能力矩阵相应格仍按 `P` 管理，
  **不因 opt-in 升 `Y`**；差异边界见 `BEAM188_BOUNDARY.md`。
- **B5 无应力曲率（2026-11-23 阶段 B 部分补齐）**：3D FEM 自洽本就在位；
  本轮补 ① ANSYS 对拍链（CB3D24：κ0 等效节点力矩，12 逐值 + 2 锚点全 PASS，
  0 error/0 warning）与 ② 3D 计算书 opt-in 章（`curvature_txt` 入参，默认
  零污染，四出口同源）。`ModelSpec3D.Element3D` 加 `k0y/k0z` 可选字段
  写 `K0Y=/K0Z=`，默认 0 时 12 格 `.dat` 哈希逐位不变。守卫
  `verify_curvature_ansys.py` 17/17、`verify_curvature_3d.py` 67/67。
  **边界**：单元级常曲率悬臂，非全桥 My 对拍；未接真实制造参数、未覆盖
  共转列式初曲率、未研究 χφ 耦合——能力矩阵 `3D=P` 不变，内核零改动。
- **B5 共转列式 κ0（2026-11-23 ①A 已解禁并完成）**：用户放行内核后，
  `fem_3d_nl.hpp::CRElemData` 增 `k0y/k0z`，`crMakeElemData()` 从
  `Element3D` 拷贝；`crElementInternal()` 在局部端力 `q` 追加与线性链同式
  的固端矩，并把含 κ0 的 `q` 送进解析几何刚度。χφ 第一版只按
  「总 χφ 同源」：`Eeff=E/(1+χφ)` 同时进刚度与初曲率固端矩。
  新增第 45 项 CTest `curvature_cr_3d`（52/52）与 `curvature_cr_probe.exe`：
  10 单元离散在 `κ0L=0.5 rad` 对齐圆弧闭式解，χφ 自由弯曲消去、端弯矩工况
  κ=κ0+M/(Eeff·Iz)=0.03，`κ0=0` 零污染、非 BEAM/材料非线性组合显式拒绝。
  CB3D26 真跑 ANSYS 18.0 BEAM188+NLGEOM 小转角交叉核对，UY/ROTZ 相对差
  6.2e-7、0 error/0 warning；`verify_curvature_cr_ansys.py` 31/31。
  **边界**：龄期增量 `dphi` 与 κ0 耦合未研究；ANSYS 为全局恒向等效端弯矩，
  非局部随动初弯矩，大转动只认闭式圆弧；真实制造参数与全桥 My 对拍未做，
  能力矩阵 `3D=P` 不升格。既有 44 项 CTest 与 12 格默认哈希逐位不变。
- **σl2 沿程分布（2026-11-23 阶段 C 已补为 opt-in 设计辅助）**：默认仍只给
  代表截面标量；显式请求时 `prestress_loss_profile_2d.py` 只读内核段
  `LF/DSL2D/DSL2PEAK/BRANCH`、束长 L 由模型录入值传入（不反算），按附录 G
  两支展开 σl2(x) 采样表，三项同批互核（峰值=SL2 / 锚点 / 面积=Δσd·lf²）。
  两份 FEM 反摩擦真实 `.loss.txt` 做正例、`verify_prestress_loss_profile_2d.py`
  72/72（含负例与四出口渲染）。**边界**：设计辅助表，不接 σpe/Pe、不进求解，
  B4 仍 `2D=Y / 3D=Y` 不升格，内核零改动。
- **σl2 3D 中间量（2026-11-23 阶段 2A 已完成）**：`example_3d_grillage.cpp`
  在 `L2ANTI=1` 且存在摩擦时于 `stage prestress loss` 行尾同源追加
  `LF/DSL2D/DSL2PEAK/BRANCH`；第 36 项 CTest 真跑 3D 完整求解器，
  四中间量与 2D 反摩擦 benchmark 同参同值，默认路径逐位不变。
  BridgeStudio 新增 `prestress_loss_profile_3d.py`，按
  `(阶段号, 束号)` 从模型取 L 并复用 2D 唯一展开层出沿程设计辅助表；
  `verify_prestress_loss_profile_3d.py` 60/60（含负例与四出口渲染）。
  **边界**：表不接 σpe/Pe、不参与求解，B4 仍 `2D=Y / 3D=Y` 不升格。
- **B3 非线性稳定全过程**：本轮未触碰；其 `Y` 边界（opt-in 默认关闭、
  λ 非 JTG 安全系数）以 README 第 22 次收口记录为准。
- **2D 承载力**：继续受 `RebarSpec2D`、B1「暂不做组合体系」等
  既有约束，不越线。
- **斜拉-悬索协作体系（2026-11-23 阶段 D 已补真算例）**：新增 CB3D25
  （`cases/run_cases_combo.py`，20 根斜拉索、120 m 量级）真跑 cable_solver
  + ANSYS NLGEOM+LINK180：位移相对差 4.85e-4、索力 8.55e-5、反力 1.22e-4，
  0 error、2 warning（KEYOPT(3)=1 已知）。斜拉恒载分担 35.23%（冻结算例
  仅 0.13% 机制值），`verify_combo_cooperative.py` 用设计几何 D=[ERECTED]+[U]
  独立重算分担比例与内核 [COOPERATIVE] 逐位一致（35.232729%）。
  **诚实口径**：coop_ok=0 表示目标力未与 MINENERGY 成桥平衡索力对齐，
  **非求解失败**（converged=1、索长迭代闭合）；不粉饰为协作收敛。
  **阶段 3A（2026-11-23）**：双索面 `plane_count=2` 已放行——先
  `mirror_to_dual_plane()` 镜像完整悬索主体，再给两片索面各铺一套斜拉索；
  `stay_tension_main/side` 仍按两索面合计输入，每根索按 `1/plane_count`
  分摊。新增 CB3D27（同参单索面 4 根 → 双索面 8 根，每根 250/375 kN），
  真跑 `cable_solver` 报 `susp_planes=2` / `stay_cables=8`，ANSYS
  NLGEOM+LINK180 位移/索力/反力逐值 PASS（3.97e-4 / 3.19e-5 / 3.14e-5），
  0 error / 2 warning；`verify_combo_cooperative.py` 独立重算双索面分担
  9.511411% 与内核逐位一致，`coop_ok=0` 仍如实登记为目标力未对齐。
  **边界**：3A 只放行双索面几何与目标力口径，不等于 3B 成桥态找形更高阶
  版本；能力矩阵组合体系格不升格，FEM-Eigen 内核零改动。
- **阶段 3B（2026-11-23）成桥态自洽目标力迭代**：新增 `coop_completion_3d.py`
  （opt-in，零内核改动）：把 `[CABLE]` 成桥实际索力逐轮写回目标力，直到
  `[COOPERATIVE] coop_ok=1`。实测单索面 6 轮、双索面 16 轮收敛；CB3D28
  双索面归档 `coop_ok=1`（`r_stay=3.37e-3` / `r_tower=4.76e-2`，四类同时命中），
  ANSYS NLGEOM+LINK180 位移/索力/反力 PASS、0 error / 2 warning。双索面目标
  总量差 0.016%，单索面 1.04%；不冒充严格守恒、不宣称规范成桥优化。
  CB3D25/CB3D27 归档目标力与 `coop_ok=0` 逐位不变。
- **阶段 P1（2026-11-24）参数化箱梁截面核心层**：新增 `box_section_3d.py`
  （纯标准库 + pydantic，零内核改动、默认不写 `.dat`）。`BoxSection3D` 支持
  单箱单室/单箱多室，几何用外减内精确算 `A/IY/IZ`（多室按各室水平位置平行移轴），
  扭转用薄壁闭口 Bredt 多室剪流 `It=4·AᵀB⁻¹A`（高斯消元解环流，中线尺寸），
  并提供 `to_real_const_kwargs()` / `to_material_kwargs()` 直接构造 3D 单元。
  单室分支与既有冻结函数 `ansys_bridge_3d.box_section_3d` 逐位一致；
  对称双室三算法互证 44.689655 m⁴、三室 71.454545 m⁴；开口/含糊输入显式拒绝。
  新增 `verify_box_section_3d.py` 43/43（独立 Cramer 求解器对拍 + 负例 + 端到端），
  登记 CI `5e/9`。**边界**：矩形截面+竖直腹板，梯形腹板/畸变扭转/剪力滞沿宽
  分布不在本层；多室效应只折算进 `J` 与有效翼缘，梁单元仍是等效梁；
  App 副本 `BridgeStudio-App/app/box_section_3d.py` 同步。
- **阶段 P2（2026-11-24）参数化箱梁截面交互图（交互层）**：新增
  `section_diagram.py`，把 P1 核心层做成单文件离线 HTML（内嵌 CSS/JS/SVG，
  无 CDN / `<script src>` / `fetch`，双击即开）。滑块改 `h/tf/tw/B/tw_mid/n_cells`，
  二维截面 SVG 与 `A/IY/IZ/J(It)/G/WT/WY/AW` 实时联动；页面 JS 引擎与 Python
  `box_section_properties` 逐式同构（含多室 Bredt 剪流 + 高斯消元），载页时用
  Python 核心生成的 ANCHOR 自检（阈值 1e-9）。CLI 支持 `single/twin/triple`
  预设与逐参数覆盖。`verify_section_diagram.py` 57/57：Node 真跑页面 JS 引擎，
  6 组截面（单室/对称双室/不对称/三室/四室/非默认材料）× 10 量与 Python 核心
  交叉比对（最坏相对差 2.19e-15），另验自包含、ANCHOR 同源、负例拒绝、默认
  零污染、CLI 三预设；Node 缺失时交叉项 SKIP 不误报。CI 登记 `5f/9`。
  **边界**：图形交互层，不改力学口径、不写 `.dat`、不进求解；诚实边界同 P1；
  App 副本 `BridgeStudio-App/app/section_diagram.py` 同步。能力矩阵各格不升格。
- **阶段 Q1+Q2（2026-11-24，用户选两项一起做 / 剪力滞按 JTG 3362-2018）**：
  - **Q1 梯形腹板** `box_section_skew.py`：`TrapezoidBoxSection3D` 以 P1 参数 +
    opt-in `inset`（单侧底宽内收，>0 上宽下窄、<0 下宽上窄，默认 0）做统一
    仿射模型 `x'=x·s(z), s(z)=1−(2Δ/B)(h−z)/h`。`inset=0` **定义级委托 P1**
    （逐位一致，含 P1 对不对称多室形心/IZ 的既有口径）；非零时 A/IY/IZ 用
    多边形格林定理精确积分、It 用同模型多室 Bredt（斜壁长 + Simpson ∫ds'/t'）。
    独立水平条带积分（不同算法路径）对拍 6 组 inset 的 A/IY/IZ 相对差 <1e-14；
    单室 Bredt 独立闭式逐位一致；Δ>0 单调降、Δ<0 单调升。2Δ≥B 显式拒绝。
  - **Q2 剪力滞有效宽度** `shear_lag_jtg.py`：JTG 3362-2018 §4.3.4 箱梁翼缘
    有效宽度 `b_mi=ρ·b_i`，ρ_f/ρ_s 两个四次多项式（以三份规范 PDF 逐字一致的
    五项式为准，readthedocs 网页版末次项排版有误已交叉核对）；表 4.3.4 五种
    体系 li（简支 l / 悬臂 1.5l / 边跨 0.8l / 中跨跨中 0.6l / 中间支点
    0.2(l1+l2)）；h≥bi/0.3 取实际宽、ρ>1 截到 bi、bi/li>0.25 按规范注1 拒绝；
    过渡段 c=0.1l 直线插入（中跨缺相邻跨时降级并标注）。纯设计辅助量。
  - **证据**：`verify_box_section_advanced.py` 121/121——ρ_f/ρ_s 硬编码手算锚点
    （0/0.1/0.2/0.25）、li 表格、三 govern、非正与超范围负例、翼缘带划分、
    沿跨过渡、契约与 App 副本；CI 登记 `5g/9`。
  - **边界**：Q1 是等效梁一阶仿射模型（腹板水平厚随 s(z) 缩变，真实等厚斜腹板
    有 O(Δ/B) 差，非板壳精细解）；Q2 只给 b_mi/ρ 不接回 A/IY/IZ/It、不进求解。
    二者的畸变扭转、剪力滞沿宽分布、顶板横坡均不在本层；能力矩阵 Q1 记 P/Y、
    Q2 记 P/P 不升格。App 副本 `box_section_skew.py` / `shear_lag_jtg.py` 同步。
- **阶段 R1（2026-11-24，用户提供 `section-c.dwg/dxf` 桥梁截面图）：DXF 读入 + CAD↔参数化对拍**
  - **DXF 解析** `dxf_section.py`：纯标准库读 R2000 ASCII DXF 的 LINE 实体、端点
    拓扑追踪闭合环（度数≠2 拒绝）、最大环为外轮廓其余为洞、绕向统一后带符号
    格林积分算 A/IY/IZ + 形心；单位为显式参数（`unit='m'` 图面数值即米，本图
    16.0m/0.3m 板厚自洽；`$INSUNITS=4` 遗留 mm 声明不静默信任）。先平移到 bbox
    中心再积分，避免 ~1e8 量级抵消；单位换算精确 1e6/1e12。
  - **形心/梁轴偏移**（用户当场指出，本阶段关键）：解析输出形心相对几何中心
    `EX/EY`、距底/距顶。本截面真实形心距底 1.4592m / 距顶 1.0408m，**相对几何
    中心偏高 0.2092m（占梁高 8.4%）**——顶板悬挑 + 顶底不等厚所致。P1/P2 均
    把形心固定在 h/2（几何中心），梁轴若据此取值，每 1N 轴力产生 0.2092 N·m
    附加弯矩，预应力偏心距系统性偏差。对拍器据此独立升格 MISMATCH。
  - **对拍结论（诚实）**：`section-c.dxf` 三室、上宽16m/下宽11m、顶板0.30m/
    底板0.25m/腹板0.30m、内腔 0.4×0.2 倒角、顶宽悬挑带加腋。真值 A=10.45m²、
    IY=10.0843m⁴、IZ=175.1394m⁴。P1 等效 A 差 −19.7%/IZ 差 −43.9%；Q1 仿射
    更差（模型不匹配，非 bug）。严格分解 `DXF−P1=Δ外轮廓1.58−Δ内腔(−0.48)=2.06m²`
    残差 1.78e-15，证明差异来自参数模型不含悬挑顶板/不等厚/倒角。**判定
    MISMATCH：该 CAD 断面不能由 P1/Q1 代表，禁止据此出图或送求解链。**
  - **证据与边界**：`verify_dxf_section.py` 50/50——三角扇分解（独立算法路径）
    对拍 A/IY/IZ/形心到 1e-11、单位换算、等效参数锚定、形心校核、分级与负例、
    严格分解、App 副本。CI 登记 `5h/9`；能力矩阵两行记 P/P 不升格；只读几何，
    不写 .dat、不进 ModelSpec3D。App 副本 `dxf_section.py` / `dxf_section_compare.py`
    同步。**未做**：悬挑顶板/不等厚/倒角的参数化建模（P1/Q1 无法表达），需另立 R2。
- **阶段 R2（2026-11-24，用户提供截面图 + 当场要求考虑形心/梁轴 + 钢筋输入原则）：真实箱梁参数模型 + 同步交互图 + 普通钢筋派生**
  - **几何核心** `box_section_girder.py::GirderBoxSection3D`：悬挑顶板 + **等厚斜腹板**
    （``web_skew`` 度，水平投影厚 ``tw`` 口径，法向厚 tw·cosθ，非 Q1 仿射）+ 顶底
    不等厚 + 腹板加腋 + 内腔倒角；外/内腔多边形格林定理算 A/IY/IZ 并平行移到**真实
    形心**，It 用多室 Bredt 斜壁 ``∫ds/tn=(h_mid²+Δ²)/(h_mid·tw)``、顶底板壁分别除
    ``tf_top/tf_bot``。**默认零污染**：无悬挑/等厚/竖直/无加腋倒角时定义级委托 P1，
    多组 8 量逐位 0 差。逐位复现 `section-c.dxf` 真值 A/IY/IZ 相对差 ~1e-13、EY=0.209226
    一致——R1 判 MISMATCH 的断面现可建模。
  - **同步交互图** `girder_section_diagram.py`：SVG 多边形顶点直接取页面内 JS 引擎算出的
    OUTER/HOLES（与数值同源，图形表格不可能分叉），滑块联动悬挑/倾角/顶底厚/加腋/倒角，
    标真实形心红十字 + 几何中心灰虚线 + N·EY 提示；JS 引擎逐式移植 Python 核心，
    单文件离线无 CDN/fetch。CLI 预设 section-c/skew/twin。
  - **普通钢筋派生（用户要求预留输入原则）**：`derive_rebar_fields()` / `to_rebar_spec()`
    opt-in——**几何字段全派生**（h、正弯矩面 bf=顶全宽含悬挑/hf=顶板厚、负弯矩面
    bf_neg=底宽/hf_neg=底板厚、b=Σ腹板水平投影、hollow、outer_bf 留痕、EY/形心距底留痕），
    **配筋量显式必填**（As 不给即拒绝，绝不编配筋），负弯矩面默认启用（底窄顶宽不沿用）、
    梁格 n_lines 均分。派生 `RebarSpec3D` 经 `result_3d._capacity_sections` →
    `flexural_capacity`/`shear_capacity` 全链贯通，正/负弯矩面各自按 16000/11000 宽度验算。
    复用既有 `RebarSpec3D` 契约，不新建、不写 .dat、不进求解。
  - **证据与边界**：`verify_box_section_girder.py` 64/64——默认零污染 3 组、section-c 真值
    复现、三角扇独立算法对拍、斜腹板单调 + 单室 Bredt 闭式、钢筋派生字段/验算链贯通/拒绝
    编配筋、几何负例、Node 真跑 JS 引擎与 Python 4 组×9 量交叉（worst 5.31e-15）、契约与
    App 副本。CI 登记 `5i/9`；能力矩阵几何/图形 P/Y、钢筋派生 P/P 不升格。App 副本
    `box_section_girder.py` / `girder_section_diagram.py` 同步。边界：等效梁一阶模型
    （非板壳精细解）、畸变扭转/剪力滞沿宽分布仍不在本层；钢筋派生只给 RebarSpec3D，
    实际配筋设计与 Mu/Vu 判定由既有验算层负责。
- **历史守卫口径同步（随 3A 验收）**：`verify_combo_system.py` 由旧「规格未实现」
  改为「阶段二已放行、§5 仅对未知 `combo_kind` 兜底」115/115；
  `verify_completion_stability_3d.py` 保留 23/25/26 项历史锚点，按当前
  FEM 基准索引 45 个 CTest 复核 100/100，不删断言、不放宽冻结证据。
- **独立包一致性**：同步 `BridgeStudio-App/app/model_spec_3d.py` 到主线
  （B5 `k0y/k0z` 与 stage 荷载双写口径），`verify_saddle_ce.py` 43/43。
- **Pk 跨径口径（默认 + opt-in，2026-11-23 阶段 S 已补）**：内核
  `applyJtgD60LaneLoads2D` 以「车道首尾节点距离」作 JTG D60 Pk 的 L
  （Lane2D 覆盖全桥 → L=全桥长），多跨连续梁按此会高于「按主跨跨径内插」
  惯例。新增 `ModelSpec.lane_pk_main=True`（自然语言「按主跨跨径取 Pk」）
  由映射层写与内核同式的显式 Q/P、`code=""`，μ 仍由内核按频率自动算；
  NL07 真跑生效 Pk=300 kN（主跨 20 m），NL02 默认口径 Pk=340 kN 与 `.dat`
  逐位不变。`verify_pk_span_basis.py` 30/30、2D 复算 12/12。这是口径选择
  而非新力学，能力矩阵各格不升格，内核零改动。
- **混合支座的竖向退化**：2D 梁内核 `build_beam_bridge` 的 fixed 端 dofs=1-2
  （UX+UY，不约束转角 ROT），故「一端固支一端铰支」的竖向弯曲解与简支梁相同。
  NL04 用简支闭式解锚定，不是漏约束转角。

## 4. 建议的下一步（按依赖顺序）

1. ~~映射层 + 新验证算例（自然语言 → BridgeSpec）~~ **已完成 2026-11-19**：
   `nl_to_bridge.py` + NL01 端到端 PASS，已纳入 `run_all.py`（当时 29/29，
   现 34/34）与独立锚点（当时 22/22，现 50/50）；
2. ~~规范组合 opt-in 附件~~ **已完成 2026-11-19**：`emit_combo_section.py`，
   零污染 + 缺活载诚实标注 + 力平衡自检；
3. ~~计算书与校核报告合流 + 每章档位标注~~ **已完成 2026-11-19**：
   `merge_calcbook.py` 生成 34 份分档计算书，`verify_calcbook.py` 176/176，
   CI 接入确定性复核；
4. ~~映射层剩余工况验证算例~~ **已完成 2026-11-19（阶段 J）**：
   NL03 多集中力 + NL04 混合支座端到端 PASS（各带独立闭式解锚点）；
   非等跨支座 / 局部 UDL 当时登记降级 note，已于阶段 N 正向落地（见第 6 条）；
5. ~~统一 CB 系列自然语言入口~~ **已完成 2026-11-19（阶段 K），2026-11-24 阶段 B4 覆盖 CB05**：CB01~CB05 全部由等价中文描述经映射层生成，`.dat/.inp` 与冻结归档逐位一致（守卫 12/12）；CB05 弹性支座由 `ModelSpec.Support.k` 表达，无手写入口；
6. ~~非等跨支座 / 局部 UDL 端到端~~ **已完成 2026-11-19（阶段 N）**：NL05（15+25 非等跨）/ NL06（仅首跨 UDL）双求解器 PASS，三弯矩闭式解直打 CSV（锚点 50/50），原降级 note 改正向落地断言（16/16）；
7. ~~运行产物清理（阶段 O）~~ **已完成 2026-11-19**：`clean_artifacts.py` 白名单清理 4422 文件 / 990 MB，全绿、环境诊断五项 OK；
8. ~~非同源 MIDAS 对拍待外部软件环境就绪后单独立项~~ **已完成 2D + 3D 线弹性静力（2026-12-01）**：云端 API 对 10 个平面梁算例 3121 项 + 10 个 3D 静力算例 3198 项 PASS；非线性/自定义单元按 `cases/midas_validation_report.md` §4 继续推进。
9. **FEM 复现 Midas 官方 GUI 算例（2026-12-03，反向交叉验证）**：GUI 打开 Midas 官方附件 `10_Cable_Stayed_Forward.mcb` 并成功运行分析（6.02 s，无参数错误弹窗），证明 GUI 自动化链可用、失败仅限 CB3D14 几何非线性单索链；`out/midas_reference/wagle_fem/build_and_run.py` 经 API 读回模型反建 FEM 等价 `.dat`，7 工况 × 35 节点 × 6 位移分量全 PASS，最大绝对误差 `4.08e-05 m`、各工况 rms `9.5e-10~6.95e-06 m`，可逐位复现。梁内力因局部轴/索张拉分配差只作参考、不计数；不并入 §8 的 2D/3D PASS，不构成 CB3D14 通过证据。详见 `cases/midas_validation_report.md` §19；守卫 `verify_midas_report.py` 141/141。
10. **悬索桥 FEM↔Midas GUI 对拍尝试（2026-12-03，未达逐值 PASS）**：GUI 经 API 建 CB3D11 成桥几何线性模型（`out/midas_susp11_linear.mcb`，50 节点/65 单元）7.5 s 分析成功，证明 GUI/API 线性通道可用。但悬索体系不构成同口径线性对拍模型：FEM 线性静力 K 不含索几何刚度 Kg（仅在屈曲装配），共线/零初应变索奇异；Midas 同构线性 TRUSS 主缆/塔顶位移 1e11~1e12 病态。根因是 Midas 悬索精确平衡态须走非线性通道（本机 CB3D14 已证不可用），非工具/驱动问题。悬索数值正确性仍由 FEM cable_solver↔ANSYS NLGEOM 保证（CB3D11 位移 243 项 6.145e-04、索力 37 项、反力 12 项全 PASS）。不虚报 Midas PASS、不并入计数；证据 `out/susp_gui_fem/evidence.txt`，详见 `cases/midas_validation_report.md` §20；守卫 148/148。
11. **Suspension Bridge Wizard 建模通道验证（2026-12-03，§21）**：专攻 Wizard 路线——结构 Ribbon→索桥→悬索桥（必须在空文档打开），先用 API 定义 6 材料+6 截面（`wizard_matsec.py`）填充下拉，默认 3 跨自锚式几何点"确认"生成 **82 节点/81 单元全 TENSTR 索**（主缆 42+吊杆 39，带 NON_LEN 无应力长），存 `out/susp_gui_fem/midas_wizard_susp.mcb`。API `/doc/anal` 7.46 s 成功、位移最大 0.502 m、**异常节点 0**——修正 §20 归因：病态来自"手建裸 TRUSS 缺几何刚度初始荷载"，Wizard 自带几何刚度初始荷载的模型不病态，Midas 悬索线性分析通道完整可用。悬索桥分析控制（形状寻找）对话框已探明，须建更新节点组/垂点组，API 不支持结构组表故未执行。FEM 反建（`wizard_fem_compare.py`）把 N0 翻成等效荷载后线性解出 2e7 m，根因精确为 FEM 线性 K 不读 L0、Kg 只在屈曲装配（内核边界，不改内核）。不构成 FEM↔Midas PASS、不并入计数；证据 `out/susp_gui_fem/wizard_evidence.txt`，详见 §21；守卫 151/151。
12. **FEM↔Midas 专用数据传递换算层（2026-12-03，§22）**：新增 `fem_midas_transfer.py`，
    只做数据传递、不侵入内核/生产导出链/既有算例。补 `mct_io.py` 不搬运无应力索长
    的缺口：FEM 绝对 L0 ↔ Midas NON_LEN 双向换算 + 初应变 eps0=(chord−L0)/L0，
    并整体转换 NODE/MATL/SECT/ELEM/CONS/CNLD。实测钉死两处口径矛盾：
    (a) Midas NON_LEN 官方写入是 Lu 比值 0.5~1.5、Wizard 回读却是绝对米数
        （elem1 chord=19.509038 / NON_LEN=19.502951，81 索全 ABS_LENGTH），
        必须显式声明 convention，`detect_convention()` 只给候选不猜；
    (b) 初应变分母必须是 L0（与 FEM 共转列式、ANSYS INISTATE 同源）。
    往返验证 `cases/verify_fem_midas_transfer.py` 全 PASS：纯换算 1.422e-16、
    模型级 82 节点/81 单元/81 索往返 0.000e+00、误用口径 0.946 相对误差被检出。
    仅保证字段往返一致，**不宣称** FEM↔Midas 悬索位移 PASS（求解通道差异仍在，§21.4）；
    证据 `out/fem_midas_transfer_verify.txt`，详见 `cases/midas_validation_report.md` §22；
    守卫 155/155。
13. **Wizard 悬索 L0 落位与非线性重建（2026-12-03，§23）**：回答「转换层能否解锁
    过去 Midas 非线性走不通的算例」——分层结论：CB3D14 够不着（Midas 本体拒算）、
    裸 TRUSS 病态已由 Wizard NON_LEN 绕开、Wizard 反建 2e7 m 才是转换层能推进的一条。
    新增 `midas_cable_solver_adapter.py`：把转换层还原的逐索 L0 写到内核真正读的
    单元级 `*EN ... L0= W=`（截面级 *R L0 无逐索分辨力），按 etype 分组补
    `*TYPE/*MAT/*REAL`（漏写会报零刚度自由度），W 由 MATL DEN=7.85 算。
    `MODE=STATIC` 不写 `*SUSP_BRIDGE`（否则内核走找形、L0 变输出且拒 STATIC）。
    `cases/verify_wizard_nonlinear_rebuild.py` 全 PASS：cable_solver 83 次迭代收敛
    （不再 2e7 m），82 节点×3 平移 max|Δ|=3.098879e-05 m / mean=4.03e-06 m /
    max rel=1.57e-03；反向对照去掉 L0 后 max|Δ| 放大 37946 倍至 1.1759 m，
    证明 L0 是复现平衡态的关键量。**边界：同源重建，不宣称独立 FEM↔Midas 对拍 PASS**
    （节点/截面/L0 与 Midas 位移同源于一份 Wizard 快照）；独立对拍仍缺 Midas 形状
    寻找成桥态基准（GUI 建组，API 404）与独立建模。CB3D14 仍不计入。
    证据 `out/wizard_nonlinear_rebuild_verify.txt`；守卫 159/159。
14. **Midas 形状寻找成桥态交叉验证（2026-12-03，§24）**：放行继续攻 Midas 在线
    那关。关键纠错：结构组 API 端点是 `/db/GRUP`（不是 GROUP/SGRP，那两个 404
    是查错名字），一次 POST 即可建组并批量分配 N_LIST/E_LIST，彻底绕开 GUI
    逐节点拖放；API 掉线（client does not exist）在工具→API 设置点"连接"恢复。
    建更新节点组(主缆节点2~42)、垂点组(10/22/34)、主缆组(单元1~42)，符合
    官方"更新节点组含垂点组"定义。对话框初始内力法/迭代20/收敛1e-6，工况
    "自重"须"添加"入列表（否则报输入数据错误），点确定仅保存控制数据、
    须再 `/doc/anal`(15.09s) 才执行。结果：39 节点坐标更新(max 0.450511m)、
    81 索 NON_LEN 全重算(max 0.191183m)。`cases/verify_midas_shape_finding.py`
    9 PASS：FEM cable_solver 用形状寻找收敛 L0 重建位移 max|U| 从 0.501972m
    降到 **0.000047m**（垂点10/34=0），反向对照形状几何配初始L0=0.173265m
    （放大3700×）证明 L0 是关键量。**边界：物理平衡态交叉验证，不宣称位移
    逐值对拍 PASS**（输入同源，但 L0 是 Midas 独立迭代产物）；形状寻找后
    Midas 无常规位移表（成桥态位移本就近零）。补齐 §21.3/§23 两项未完项。
    证据 `out/midas_shape_finding_verify.txt`、快照 `out/susp_gui_fem/shape_api/`；
    守卫 163/163。
15. **2D 梯度温度 FEM↔Midas 对拍（2026-12-03，§25）**：补齐 P0-1 的
    `/db/GTMP` 空白。10 m 梁（3 节点/2 单元）用 FEM 逐单元
    `*ELEMENT_TEMPERATURE ... GRADIENT` 与 Midas Beam 型 `TZ=20/HZ=1`
    真跑对拍：简支跨中 0.003 m、端转角 0.0012 rad、固端反力矩 4800 N·m，
    **11/11 PASS、0 失败、最差相对差 0**。实测坐标映射
    `DZ_midas=−v_fem`、`RY_midas=θ_fem`、`MY_midas=M_fem(dof3)`，
    按数值反推固定为判据，不靠绝对值相近放宽。对拍中发现 FEM-Eigen
    `*ELEMENT_TEMPERATURE` 用 `parseRange`，逗号列表 `1,2` 会被 `std::stoi`
    静默截成单元 1；**不改内核**，在 `bridge_spec._expand_elem_selector()`
    导出侧展开为逐单元行（默认无温度零污染）。新增
    `midas_compare_gtmp.py`、`cases/verify_midas_gtmp.py` 20/20、
    `cases/verify_midas_report.py` 172/172，`verify_temperature_load.py`
    13/13 回归通过。边界：仅 2D 线性温度梯度，不是 JTG 非线性温度曲线、
    不含 3D 温度入口；不改写 §1 既有 2D 10/10 与 3D 10/10 计数。
    证据 `out/midas_gtmp_result.json`、`out/midas_gtmp_{simple,fixed}.mcb`。
16. **2D 支座指定位移（沉降）FEM↔Midas 对拍（2026-12-03，§26）**：补 G03
    "强制位移 / 支座沉降组"2D 可比子集。10 m 梁两端固结，右端沉降
    Δ=0.01 m：FEM 用既有 `BridgeSpec.BoundaryDef.value` 写
    `*BOUNDARY 3 2 0.01`，Midas 用 `/db/SDSP` 指定 `DZ=−0.01`；
    解析 `v_mid=Δ/2`、`θ_mid=1.5Δ/L`、`F=12EIΔ/L³=2400 N`、
    `M=6EIΔ/L²=12000 N·m`，**15/15 PASS、0 失败、worst_rel=3e-9**。
    实测映射 `DZ_midas=−v_fem`、`RY_midas=θ_fem`、
    `FZ_midas=−Fy_fem`、`MY_midas=M_fem(dof3)`；结果表请求名
    `SETTLE(ST)`、表内 `Load=SETTLE`。**不改任何源码/内核**（既有字段
    与内核第三列本就支持），新增 `midas_compare_sdsp.py` 与
    `cases/verify_midas_sdsp.py` 20/20。边界：仅 2D 单工况指定位移，
    不是 Midas 沉降荷载组 / 组合链、施工阶段时变沉降或 3D；
    不改写 §1 既有计数。证据 `out/midas_sdsp_result.json`、
    `out/midas_settle.mcb`、`out/sdsp_guard/sdsp_settlement.dat`。
17. **3D 支座指定位移 FEM↔Midas 对拍（2026-12-03，§27）**：把沉降对拍扩到
    3D。`ModelSpec3D.Boundary3D.value` → `*BOUNDARY 3 3 0.01` 对 Midas
    `/db/SDSP` 的 `DZ=+0.01`：跨中 `UZ=+0.005`、`ROTY=−0.0015`、
    I 端 `Vz=−2400 N`、`My=−12000 N·m`，Midas 全局量同号、
    单元内力反号，**15/15 PASS、0 失败、worst_rel=3e-9**。
    实测映射 `DZ_midas=UZ_fem`、`RY_midas=ROTY_fem`、
    `Shear-z_midas=−Vz_fem`、`Moment-y_midas=−My_fem`（与 2D 不同）。
    新增 `midas_compare_sdsp_3d.py` 与 `cases/verify_midas_sdsp_3d.py`
    17/17；**不改任何源码/内核**。边界：单工况直梁指定位移，
    不是沉降组/组合链、施工阶段时变沉降或大转动；不改写既有计数。
    证据 `out/midas_sdsp3d_result.json`、`out/midas_sdsp3d.mcb`、
    `out/sdsp3d_guard/sdsp3d_settlement.dat`。
18. **沉降荷载组 / 组合链（2026-12-03，§28）**：对标 Midas `/db/STLD`
    多工况 + 组合系数，新增 opt-in 纯函数层 `settlement_combo.py`，
    按线弹性叠加 `U_comb=Σc_i·U_i` 组合三个 FEM 真跑单工况
    （右端 +Δ / 左端 +Δ / 右端 −Δ/2）。`COMB_AB` 刚体平移、
    `COMB_AC` 等效 0.75Δ 单沉降，**23/23 PASS、worst_rel=0**；
    叠加结果与两端同时沉降直接解逐值一致，负例显式拒绝。
    `cases/verify_midas_sdsp_combo.py` 30/30；**不改任何源码/内核，
    默认路径不 import、不写 `.dat`**。边界：只在线弹性静力成立，
    非线性/脱空/接触拒绝；Midas 组合真跑为可选证据，本轮 API 通道
    不可用未取得，不虚报对拍；施工阶段时变沉降仍 N。
    证据 `out/midas_sdsp_combo_result.json`、`out/sdsp_combo/*.dat`。
19. **Midas 连接 → FEM 3D 对标（2026-12-04，§29）**：新增 opt-in
    `midas_link_transfer.py`，ELNK 刚度 → 3D `SPRING`（`SK=`/`SD=`）、
    ELNK rigid / RIGD → `*CE` 主从约束、OFFS 刚域 → 含 `ω×r` 耦合的
    6 条刚体 `*CE`；单位以 FEM 为权威，显式 `unit_scale`。
    算例 A 双接地弹簧+RIGD：`δ=P/(k1+k2)=0.01 m`，去 CE 退化为
    `P/k1=0.03`；算例 B 悬臂刚臂偏心 0.5 m：`u2=−0.017916667 m`、
    `θ2y=+0.00275 rad`，刚臂解=等效弯矩解=解析（FEM 弯矩项反号口径），
    **32/32 PASS、worst_rel=1.7e-9**（CE 罚函数残差）。
    `cases/verify_midas_links_3d.py` 35/35；12 项负例 + 4 项零污染
    （默认 `.dat` 无 `SK=`/`*CE`）。**不改任何源码/内核**；
    刚臂节点自动补 MASS 占位升 6 自由度，不进静力 K。边界：
    Midas 本体真跑未取得（API `client does not exist`），不宣称
    FEM≡Midas；TENS/COMP、非零连接角、大转动刚臂与 2D 连接仍不支持。
    证据 `out/midas_links_3d_result.json`、`out/link_guard/*.dat`。
20. **3D 温度荷载内核入口（2026-12-04，§30）**：FEM-Eigen 3D 新增 opt-in 温度通道：
    `*R ALPHA=/H=` + `*EN ALPHA=/H=` + `*TEMPERATURE` / `*ELEMENT_TEMPERATURE`，
    均匀 `N=EAαΔT`、梯度（竖向局部 z，绕局部 y）`My=E·Iy·αΔT/h`。
    `alpha=0`/无温度段整段早退、逐字节零污染；BEAM7/非 BEAM 梯度/缺梁高/
    非法 kind/阶段温度均显式拒绝。10 m 梁四场景：简支自由伸长 0.0024 m、
    固结轴力 −480000 N、固结梯度端矩 −4800 N·m、单元 UNIFORM≡全局，
    **8/8 PASS、worst_rel=4.3e-19**。内核 CTest `temperature_3d_kernel_validation`
    7/7；BridgeStudio `cases/verify_midas_temp_3d.py` 19/19。Midas 本体
    3D 温度真跑未取得（API `client does not exist`），不宣称 FEM≡Midas；
    JTG 非线性温度曲线仍 N。不改既有能力；证据 `out/midas_temp_3d_result.json`、
    `out/temp3d_guard/*.dat`。
21. **TENS/COMP 只受拉/受压连接（2026-12-04，§31）**：补 §29 明确拒绝的
    `/db/ELNK` `link=TENS/COMP`。FEM-Eigen 的 `SPRING` 是线性双向单元，
    新增 opt-in `midas_tenscomp.py` 用 **Python 活动集迭代**在单自由度
    全局轴上复现开/关：按节点坐标（转动/重合按节点号）定正方向，
    `g>tol` 拉激活、`g<-tol` 压激活，集合稳定即收敛、重复即振荡拒绝。
    GEN 仍走 §29 通道；多自由度、非零连接角、刚性与刚度同开、零/负刚度
    显式拒绝。三算例（TENS 拉/压、COMP 压/拉、两支反向 TENS 两轮迭代）
    **23/23 PASS、worst_rel=2.7e-10**，解析锚点 `P/(k0+k1)` 与 `P/k0`
    逐值命中；7 项负例 + 3 项默认零污染（裸 `.dat` 无 `SK=`/`*CE`）。
    `cases/verify_midas_tenscomp.py` 33/33、报告守卫扩到 227/227，
    CI 加 8u/9。顺带修复 §30 引入的既存回归：`workbench_config.apply_config()`
    曾把 3D `ModelSpec3D` 误判为 2D 温度模型（两者都有 `uniform_temperature`），
    现按 `etypes` 字段识别 3D 并只记 note、不建假字段，`verify_workbench_ui`
    恢复 50/50。**不改内核、不改默认导出、不升能力矩阵 Y/P/N**；
    Midas 本体 TENS/COMP 真跑未取得（API 通道不可用），不宣称 FEM≡Midas。
    边界：小位移单自由度全局轴，非零连接角、多自由度耦合、大转动随动、
    间隙/钩单元与脱空动力仍 N。证据 `out/midas_tenscomp_result.json`、
    `out/tenscomp_guard/tenscomp_*.dat`。
22. **Midas 动力数据口径层与端点名纠正（2026-12-04，§32）**：核对官方
    API Manual 索引页，纠正长期登记错误——反应谱不是 `/db/SPECTR`，
    而是谱函数 `/db/SPFC` + 谱荷载工况 `/db/SPLC`；时程是荷载工况
    `/db/THIS` + 时程函数 `/db/THFC`。新增 opt-in
    `midas_dynamic_transfer.py`：显式 `sa_unit` / `acc_unit` 换算
    （m/s²、g、cm/s²、mm/s²），谱点周期正且唯一、谱加速度非负，
    支持 Midas 谱表文本（注释/逗号/制表符/可选表头），`apply_transfer`
    默认不覆盖已有工况。**27/27 PASS、worst_rel=3.5e-18**：单自由度
    `Sa=9.80665 m/s²`、`Sd=Sa/ω²=0.248405 m`、`V=m·Sa=980665 N`、
    两阶 SRSS `0.028320 m` 逐位命中；10 项负例 + 3 项默认零污染。
    `cases/verify_midas_dynamic_transfer.py` 37/37，既有动力守卫
    32/32，CI 加 8v/9。**不改内核、不改默认导出、不升能力矩阵 Y/P/N**；
    真跑对象是 `dynamic_3d` 后处理函数（质量归一合成模态），
    Midas 本体动力真跑未取得，不宣称 FEM≡Midas。边界：不查规范谱表、
    不构造 Midas payload、不做动力结果表对拍。证据
    `out/midas_dynamic_transfer_result.json`。
23. **Midas 移动荷载数据口径层与二维影响面（2026-12-04，§33，G05）**：按
    官方 API Manual 登记 `/db/MVHL`、`/db/SLAN` / `/db/SLANch`、`/db/MVLDtr`、
    `/db/SINF`、`/db/MVCT`、`/db/DYLA` / `/db/IMPF`。新增 opt-in
    `midas_moving_load_transfer.py`（显式荷载/长度单位与 `POINT_DIST`
    next/previous/cumulative 口径，解析中国规范用户自定义车辆轴列、车面、
    车道系数与 SINF 单元号；标准车列/斜交/横向优化/BOTH 未定方向拒绝）
    与 `influence_surface_2d.py`（双线性插值、网格外取零、纵横向逐位置
    包络与 Tracer，单列网格与 1D 车队同链逐值退化）。
    **43/43 PASS、0 失败、worst_rel=0**：单轴/双轴/横向偏距/车道折减/
    左右轮解析锚点逐位命中；14 项负例 + 2 项零污染；内核影响线基线
    （5 点、max_eta=1.1161411874e-07）经单列抬升真跑，峰值
    0.01953247077948 N 与 1D 同链一致。`cases/verify_midas_moving_load.py`
    49/49、既有车辆守卫 26/26，CI 加 8w/9。**不改内核、不改默认导出、
    不升能力矩阵 Y/P/N**；Midas 本体影响面真跑未取得，不宣称
    FEM≡Midas 移动荷载一致；网格由调用方提供，不含车桥耦合/冲击与
    图形 Tracer 对拍。证据 `out/midas_moving_load_result.json`。
24. **板单元真算二维影响面（2026-12-04，§34，G05 扩展）**：FEM-Eigen
    无板壳单元与影响面内核入口，本轮不改内核，在 BridgeStudio opt-in
    新增 `plate_influence_surface.py`：规则矩形 Kirchhoff 薄板，
    **16 自由度 Hermite 张量积协调单元**（每节点 w/w_x/w_y/w_xy），
    2×2 Gauss 组装，四边 S/C/F 与刚体模态拒绝；用 Maxwell–Betti
    互等定理一次求解得到整张竖向挠度影响面。
    `plate_surface_from_sinf()` 只做 `/db/SINF` 单元号与网格的**数量
    一致性校验**，不做 Midas 单元号→几何映射。12×12 板（169 节点、
    676 DOF）对 Navier 独立级数：中心挠度 6.25210583e-09 vs
    6.25965767e-09 m（差 0.12%），偏心点 1.35713908e-09 vs
    1.35713724e-09 m，互等定理逐值一致；双轴车队控制位置手算与扫描
    同为 6.25210583e-04 N。**20/20 PASS、worst_rel=0.00121**；
    常曲率补片、边界零位移、对称性、SINF 数量不符、非节点响应点、
    单边支承刚体模态负例与 `.dat` 零污染全绿。
    `cases/verify_midas_plate_surface.py` 31/31，CI 加 8x/9。
    **不改内核、不改默认导出、不升能力矩阵 Y/P/N**；不是 Midas 本体
    影响面真跑，不宣称 FEM≡Midas；仅竖向挠度，无弯矩/应力影响面、
    Mindlin 剪切、大挠度、板梁耦合、车桥耦合与冲击。证据
    `out/midas_plate_surface_result.json`。
25. **板弯矩影响面 Mx/My（2026-12-04，§35，G05 扩展）**：在 §34 的
    16 自由度 Hermite 协调板单元上补弯矩影响面，不改内核、不调用
    Midas。弯矩按 Kirchhoff 正号 Mx=-D(w_xx+ν·w_yy)、My=-D(w_yy+ν·w_xx)，
    曲率取响应节点所在单元的形函数二阶导（与 B 矩阵同口径），用
    Maxwell–Betti 互等一次求解整张影响面；`plate_surface_from_sinf`
    增 `kind` 参数扩展到弯矩通道，§33 车队可直接扫描。
    **28/28 PASS、worst_rel=0.00334**：常曲率补片 Mx=-D 逐值，
    中心均布 Mx 0.39762768 vs Navier 0.39722715（0.10%）、My
    0.61699810 vs 0.61494523（0.33%），互等 Mx/My 逐值一致，
    双轴车队控制位置手算与扫描逐值命中（33175.3141 / 37390.6175
    N·m/m）；5 项负例 + 2 项零污染。`cases/verify_midas_plate_moment.py`
    35/35，CI 加 8y/9。**不改内核、不改默认导出、不升能力矩阵 Y/P/N**；
    不是 Midas 本体真跑，不宣称 FEM≡Midas。口径边界：C¹ 单元节点
    曲率在相邻单元不逐值相等，近场左右不对称（12×12 Mx 约 0.32），
    远场误差随网格收敛（Mx 8×8 0.102→12×12 0.052→16×16 0.041），
    守卫按收敛趋势判定。仅 Mx/My，无组合/主弯矩/应力面、Mindlin、
    大挠度、板梁耦合、车桥耦合与冲击。证据
    `out/midas_plate_moment_result.json`。
26. **Mxy 扭矩、主弯矩 M1/M2 与表面应力影响面（2026-12-04，§36，G05 扩展）**：
    在 §35 的 16 自由度 Hermite 协调板上补齐三层，不改内核、不调用
    Midas。Mxy 广义力偶按 Dmat 第三行 `D(1-ν)/2·κxy` 同口径，
    `Mxy=-D(1-ν)·w_xy`；主弯矩 `M1,2=(Mx+My)/2±sqrt(((Mx-My)/2)²+Mxy²)`
    是**非线性组合，不能对单张影响面用 Maxwell–Betti**，新增
    `principal_envelope()` 对 Mx/My/Mxy 三面逐位置联合扫描后组合；
    表面应力 `σ=6M/h²` 线性缩放影响面。
    **29/29 PASS、worst_rel=0.000357**：常曲率补片 Mxy=-D(1-ν)
    三点逐值；偏心点 Navier -0.115986561 vs FE -0.116027942（0.036%），
    对称中心按绝对容差判零；同一泛函 Betti 逐值；主弯矩三态与
    纯扭主方向 π/4 闭式逐值；应力系数 150；中心车队 M1=37390.6175
    （Mxy≈0 退化为 max(Mx,My)），偏心车队 M1=37482.5252 严格大于
    max(Mx,My)=36533.2552（Mxy=-2373.27），手算逐值命中。
    7 项负例 + 2 项零污染。`cases/verify_midas_plate_principal.py`
    43/43，CI 加 8z/9。**不改内核、不改默认导出、不升能力矩阵 Y/P/N**；
    不是 Midas 本体真跑，不宣称 FEM≡Midas。口径边界：C¹ 节点曲率
    近场不对称（远场随网格收敛），主弯矩包络是后处理组合，M1/M2
    控制位置可能与 Mx/My 各自控制位置不同；弯矩组合设计值由第 27 条
    补齐，仍无主应力方向包络、Mindlin、大挠度、板梁耦合、车桥耦合与冲击。
    证据 `out/midas_plate_principal_result.json`。
27. **板弯矩组合设计值（2026-12-05，§37，G05 扩展）**：
    新增 opt-in `moment_combo.py` 接通 §36 影响面扫描与 `combination.ALL`
    JTG D60 组合，补齐第 26 条边界「无弯矩组合设计值」。`M_k(pos)=
    γ_G·M_k^dead+γ_Q·ΣP·η_k`，`M1/M2` 按每车队位置先重组三分量再取包络。
    **关键科学锚点**：主弯矩是最大特征值，1 次齐次且凸，次可加性
    `M1(γG·G+γQ·Q) ≤ γG·M1(G)+γQ·M1(Q)`——错误做法（先组合主弯矩）恒为
    上界，恒载与活载主方向不一致时严格大于（Mx 主导恒载相对差 10.69%），
    共线/恒载零时取等号；线性分量 Mx/My/Mxy 则恰好可交换。
    **39/39 PASS、worst_rel=1.89e-16**：组合三分量与手算逐值、控制位置
    M1=53645.2765、线性 Mx max=45200.1013、齐次退化、三组合系数与单调、
    σ=6M1/h²；6 项负例 + 2 项零污染。`cases/verify_midas_moment_combo.py`
    38/38，CI 加 8aa/9。**不改内核、不改默认导出、不升能力矩阵 Y/P/N**；
    不是 Midas 本体组合结果，不宣称 FEM≡Midas。口径边界：单一响应点
    （逐点出图需调用方逐点重算），只对线弹性静力恒载成立；仍无主应力
    方向包络、Mindlin、大挠度、板梁耦合、车桥耦合与冲击。
    证据 `out/midas_moment_combo_result.json`。
28. **G08 非线性分析产品化口径层（2026-12-05，§38）**：
    新增 opt-in `g08_nonlinear.py`，把已有 FEM/ANSYS 证据接成可复核的
    控制链；不重算刚度/特征值、不写 `.dat`、不改内核。
    ① P-Delta 闭式 `amp=3(tan a−a)/a³`、`a=(π/2)√(P/Pcr)`，只依赖
    荷载比；与 CB3D16 ANSYS 归档 pd000~pd075 逐值对拍，r=0.75 放大
    3.957766。② 屈曲 λ₁ 联动 `P/Pcr=(P/P_ref)/λ₁`；20 段悬臂柱
    Euler 闭式 20.33138507 vs 内核 20.33138614（<1e-4），达到临界
    即拒绝、不做规范合格判定。③ 阶段荷载增量/累计表 + 换顺序解析
    对照：线弹性可交换、割线刚度退化下不可交换（0.0036667 vs
    0.0040000）；`*STAGE_LOAD` 导出顺序由最小模型验证。
    **41/41 PASS、worst_rel(vs ANSYS CSV)=1.29e-4**；守卫 51/51。
    **边界**：闭式只适用简支梁柱+跨中集中力，λ₁ 联动只在同模式放大
    时成立，阶段顺序是解析示意非 FEM 真跑、不是 Midas 回退荷载控制；
    Midas 非线性 API/GUI 通道不可用，不宣称 FEM≡Midas；不升 Y/P/N。
    证据 `out/midas_g08_nonlinear_result.json`。
29. **板主应力 σ1/σ2 与 θp 方向包络（2026-12-05，§39）**：
    新增 opt-in `principal_stress_envelope.py`，补第 27 条边界的
    「无主应力方向包络」。① σ1=6M1/h²、σ2=6M2/h² 逐位置重组后取
    包络，σ1 max 与 σ2 min 控制位置可不同；② θp 是轴方向（周期 π），
    用 doubling angle φ=2θ 求**最小覆盖弧**，跨 ±90° 边界锚点
    89°/91°/−89° 的真值 2°（朴素 min/max 错报 180°），并给圆均值、
    集中性判据与控制位置；③ `min_sigma_fraction=0.05` 排除近零应力
    的 atan2 噪声，σ1/σ2 包络不受阈值影响。
    **79/79 PASS、worst_rel=1.33e-15**；守卫 68/68。
    **边界**：σ1/σ2 为代数值（下表面最大拉/上表面最大压），非 von
    Mises 或主应力差设计值；覆盖弧 ≥π/2 时方向分散、不伪装单一方向；
    σ1 单点方向 ≠ 方向包络端点（合成反例差 45°）；恒载须线弹性；
    Midas 本体主应力真跑不可用，不宣称 FEM≡Midas；不升 Y/P/N。
    证据 `out/midas_principal_stress_result.json`。
30. **Midas 本体板结果表 × FEM 主应力公式对拍（2026-12-05，§40，LIVE）**：
    本机 Midas GUI 启动恢复云端 API 通道，真实建 2×2 薄板（4×3 m、
    t=0.2、E=3e10、ν=0.2、四边简支、中心力 −1000 N）→ `/doc/anal`
    → `/post/table` 读 `PLATEFORCEUL`（Mxx/Myy/Mxy/Mmax/Mmin/弯矩角）
    与 `PLATESTRESSG`（Top/Bot Sig-XX/YY/XY/Sig-Max/Min/ANG）。
    **FEM 公式逐值复现 Midas 本体**：M1/M2 3.68e-12、主应力 5.31e-12、
    弯矩角 1.42e-13°、应力角 4.69e-13°、Top/Bot 反对称 4/4。
    **20/20 PASS、status=LIVE**；守卫 20/20（证据缺失 SKIP 不虚报）。
    **边界**：这是主应力**后处理公式**口径对拍，不是 FEM 板单元
    绝对弯矩 == Midas 板单元（16 DOF Kirchhoff vs Midas 薄板）；
    σ1/σ2 直接取应力张量主值不再乘 6/h²；轴角按 180° 周期比较；
    不改内核、不写默认 `.dat`、不升 Y/P/N。
    证据 `out/midas_principal_stress_native_result.json`。
31. **3D 温度 ETMP/GTMP FEM↔Midas 本体对拍（2026-12-05，§41，LIVE）**：
    真实建 3D 梁并经 Midas `/db/ETMP` `/db/GTMP` → `/doc/anal` →
    `/post/table`：均匀升温固端轴力 480000 N×2、简支自由伸长 0.0024 m；
    梯度升温固端弯矩 4800 N·m×2、简支跨中 DZ=0.003 m。FEM 同模型
    `N=-480000 N`、`My=-4800 N·m`、跨中 UZ=0.003 m；3D 弯矩符号反号
    按绝对值对拍。**13/13 PASS、LIVE、worst_rel=4.34e-19**；守卫
    `cases/verify_midas_temp_3d_live.py` 23/23（证据缺失 SKIP）。
    边界：只覆盖线弹性均匀温度与 TZ/HZ 线性梯度，不含 JTG 非线性
    温度梯度；不改内核、不写默认 `.dat`、不升 Y/P/N。
    证据 `out/midas_temp_3d_live_result.json`。
32. **3D NSPR+RIGD FEM↔Midas 本体对拍（2026-12-05，§42，LIVE）**：
    ELNK `/db/ELNK` 写入成功但 DZ 刚度未进入分析，位移等同无弹簧梁，
    **不宣称 ELNK 已对拍**。改走 `/db/NSPR` + `/db/RIGD`：Midas u2/u3
    `1.24843945e-05 m`，FEM 同构 BEAM+SPRING+`*CE` `1.24843950e-05 /
    1.24843920e-05 m`，RIGD/CE 均强制 u2=u3。**7/7 PASS、LIVE、
    worst_rel=2.51e-12**；守卫 `cases/verify_midas_nspr_3d_live.py`
    15/15。边界：只声明 NSPR/RIGD，小位移 3D；ELNK GEN、TENS/COMP、
    OFFS 本体真跑仍未取得，保持 P 不升格。
    证据 `out/midas_nspr_3d_live_result.json`。
33. **Midas 官方可下载算例来源核验（2026-12-05，§43）**：从 Midas
    技术支持页下载 `10_Cable_Stayed_Forward.mcb` 与 PDF 到
    `out/midas_official_examples/`，`.mcb` SHA256
    `ffca8044d28c2b5ab3ff41003cb77dcc6282f7889980bd5516cb966105a7da86`
    与 §19 已用官方模型逐位一致；§19 的 FEM 反建 PASS 不重跑。同页
    索力调优、倒拆/正装、Unknown 索力模型与 AASHTO 拱桥教程只登记
    来源与功能边界，不虚报 FEM 复现 PASS。
34. **施工过程计算 FEM↔Midas 本体对拍（2026-12-06，§44，LIVE）**：
    打通 `/db/STAG`+`/db/STCT`+`/db/GRUP`/`/db/BNGR`/`/db/LDGR`
    施工阶段链路，`/doc/anal` 真跑。线性施工阶段工况表为成桥态解，
    Midas P1/P2 工况逐节点 DZ 与 FEM 同工况成桥态真跑逐值一致，
    **16/16 PASS、LIVE、worst_rel=8.00e-07**；FEM 真两阶段链增量/
    累计与闭式锚点同轮验证。守卫 `cases/verify_midas_stage_live.py`
    21/21（证据缺失 SKIP）。边界：仅线弹性施工阶段，无时变/几何
    非线性/索力调整/正装倒拆；Midas 阶段累计位移表未取得，不宣称
    FEM≡Midas 累计位移逐值 PASS；CB3D13 与 D 类仍保持未对拍。不改
    内核、不写默认 `.dat`、不升 Y/P/N。证据
    `out/midas_stage_live_result.json`。
35. **板壳单元进桥梁主链与 Midas 收敛对拍（2026-12-06，§45，LIVE）**：
    把 §34~§40 的 16 DOF Kirchhoff 协调薄板接入 `ModelSpec3D.plate_cases`
    → `SolveResult.plate` → 统一结果表 / 3D 报告板壳章，默认空配置不写
    `.dat`、不改梁系静力/模态/动力。Midas 本体 4 m×3 m 四边简支薄板
    2/4/8/12 网格中心点载挠度与 FEM 共同收敛到 Navier 解析
    （`-6.259985e-06 m`）：FEM `5.134%→0.126%`、Midas `28.468%→1.466%`，
    细网格两者相差 `1.592%`，**7/7 PASS、LIVE**。守卫
    `cases/verify_plate_shell.py` **28/28 PASS**（Navier 锚点、平衡、
    主弯矩/应力、负例、`.dat` 零污染、主链真跑、报告同源、§45 证据）。
    边界：证明共同网格收敛，不证明粗网格 FEM≡Midas；无 Mindlin 剪切、
    板-梁耦合、大挠度、材料非线性、自动网格与实体单元；一期只支持单块
    规则矩形板。不改内核、不写默认 `.dat`、不升 Y/P/N。证据
    `out/midas_plate_absolute_result.json`（`out/` gitignore，换机重跑）。
36. **PSC 钢束 Profile Converter Midas 本体回读（2026-12-06，§46，LIVE）**：
    新增 `midas_tendon_profile.py`，把 Midas 官方 `/db/TDNA`（钢束线形）
    + `/db/TDNT`（钢束属性）转成 FEM `TendonDef`。真实写入并 GET 回读
    2D Spline 钢束：三点 `(0,-0.2)/(5,-0.5)/(10,-0.2)` 识别为
    PARABOLIC，`sag=-0.3`、`elems=[1,2]`、`Ap=0.00504`、`fpk=1.86e6`，
    等效荷载候选 `e=-0.2`、`s=-0.3` 可表达。**12/12 PASS、LIVE**；
    离线守卫 `cases/verify_midas_tendon_profile.py` 18/18（端点、正例、
    mm→m、负例、POLYLINE 伪等价拒绝、`.dat` 零污染、LIVE 证据）。
    边界：仅 STRAIGHT 参考轴；CURVE/ELEMENT/NODE 显式拒绝；P 必须由
    调用方给，不猜值；不是 Midas PSC 应力/伸长量/摩擦/规范验算对拍；
    不写 .dat、不改内核、不升 Y/P/N。证据
    `out/midas_tendon_profile_live.json`（`out/` gitignore，换机重跑）。
37. **动力与移动荷载结果表最小复核（2026-12-06，§47，SKIP）**：
    不重跑已完成口径守卫，只复核 Midas API 通道与结果表：API 正常
    （`GET /db/NODE` 200），但 `EIGENVALUEMODE` /
    `PARTICIPATIONVECTORMODE` 仍无分析结果，`RS1(RS)` / `RS1(RS:max)`
    与 `MV1(MV:max)` / `MV1(MV:min)` 的 `DISPLACEMENTG` 仍为空。
    动力/移动荷载保持数据口径层与受阻边界，不宣称 Midas 本体数值
    对拍。证据 `out/midas_dyn_mv_result_recheck.json`（SKIP）。
38. **组合截面分阶段激活 CSCS 本体回读 + FEM 等效（2026-12-06，§48，DB LIVE / 结果表 SKIP）**：
    新增 `midas_composite_stage.py`，把 Midas `/db/CSCS` +
    `/db/STAG` 转成 FEM separate-element 阶段切换模型。真实写入并 GET
    回读 `TYPE=USER` 两部件组合截面：钢梁 `A=0.02/Iyy=0.001`、
    混凝土板 `A=0.33/Iyy=0.002`，`PART/MTYPE/MAT/CSTAGE/AGE` 与
    `STIFF_USER` 逐项一致。CS1 只激活钢梁；CS2 换算 `A*=0.0695`、
    `Iy*=0.00357913669`。FEM 两阶段真跑末位移 `-0.000465662 m`，
    与换算截面悬臂解析 `-0.000465661642 m` 一致。**15/15 PASS、
    DB LIVE + FEM 真跑**；离线守卫 `cases/verify_midas_composite_stage.py`
    34/34。边界：Midas 组合截面结果表为空，结果表 SKIP，不宣称
    FEM≡Midas 数值结果；只接受 TYPE=USER + STIFF_USER，拒绝 tapered、
    GENERAL、缺 E、未定义阶段；不含时变/徐变/收缩/剪力滞后/板梁耦合；
    不改内核、不写默认 `.dat`、不升 Y/P/N。证据
    `out/midas_composite_stage_result.json`（`out/` gitignore，换机重跑）。
39. **索力调整 / 未知荷载系数 PTNS+ULFC 本体回读 + FEM 目标索力真跑（2026-12-06，§49，DB LIVE / 优化结果表 SKIP）**：
    新增 `midas_cable_tuning.py`，把 Midas `/db/PTNS` 张拉基线与 `/db/ULFC`
    的 `TRUSS` 等式力约束转成 FEM `Stage3D.tensions`，力单位显式换算，
    只接受 `EQ=true + bVALUE=true`，其他约束只登记不求解。真实写入并 GET
    回读单 TRUSS：`TONF` 单位下基线 `120`、ULFC 目标 `100`；换算后目标
    `980665 N`。FEM 最小阶段调索真跑索力 `T=980665 N`、`dev=0`，
    **14/14 PASS、DB LIVE + FEM 真跑**；离线守卫
    `cases/verify_midas_cable_tuning.py` 33/33。边界：Midas 优化结果表与
    索力调谐图不可读，结果表 SKIP，不宣称 FEM≡Midas 优化结果；不解未知
    荷载系数、目标函数/加权/符号、迭代调索、时变/徐变与施工阶段索力迭代；
    不改内核、不写默认 `.dat`、不升 Y/P/N。证据
    `out/midas_cable_tuning_result.json`（`out/` gitignore，换机重跑）。
40. **非线性施工阶段 STCT → FEM `stage_nl` 口径（2026-12-06，§50，DB SKIP / FEM 真跑）**：
    新增 `midas_nonlinear_stage.py`，把 Midas `/db/STCT` 的 `iINC_NLA /
    iNLA_TYPE / bINC_PDL` 显式映射成 `stage_nl` 或 `grillage3d`；
    几何非线性累积阶段走 `stage_nl` 全量平衡解，线性 P-Delta 只作候选，
    材料非线性/独立阶段/时变/收敛参数显式拒绝或只登记。Midas 最小 payload
    因缺 `iLSTEP` 被官方拒绝；本次写入完整 payload 后本机 API 通道持续超时，
    DB 回读与结果表未取得，记 SKIP 不虚报。FEM `stage_nl` 真跑两阶段收敛、
    端挠度 `-0.0555544 m` 对欧拉解 `-0.0555556 m`。对拍脚本 4/4、
    离线守卫 `cases/verify_midas_nonlinear_stage.py` 29/29。边界：不宣称
    FEM≡Midas 非线性施工逐值一致；不含材料非线性、独立阶段、时变/徐变、
    正装倒拆、阶段累计位移表与回退荷载控制；不改内核、不写新 `.dat`、
    不升 Y/P/N。证据 `out/midas_nonlinear_stage_result.json`（`out/` gitignore）。
41. **调索二期：多目标 ULFC → FEM 一次调索闭环（2026-12-06，§51，DB LIVE + FEM 真跑）**：
    新增 `midas_cable_tuning_closure.py`，把 §49 转出的多条目标索力一次写入
    FEM 阶段，真跑并逐索核对残差，出 `cable_closure_table`。Midas 本体写入
    3 根 TRUSS + 3 条 PTNS 基线（120/130/140 TONF）+ 3 条 ULFC 目标
    （100/110/90 TONF）并 GET 回读；换算 980665/1078731.5/882598.5 N。
    FEM 三索一次闭环实测残差 `0 / 1.39e-06 / 5.67e-07`，默认阈值 1e-5
    全部命中。**8/8 PASS、DB LIVE + FEM 真跑**；离线守卫
    `cases/verify_midas_cable_closure.py` 24/24。边界：只证明 FEM 目标命中，
    不是 Midas 未知荷载系数求解（`/db/ULF`/`ULFG`/`ULC` 无端点，目标函数
    不可回读），不反算优化因子、不宣称 FEM≡Midas 优化结果；不含时变索力、
    BEAM/DISP/REAC 与不等式约束；不改内核、不写新 `.dat`、不升 Y/P/N。
    证据 `out/midas_cable_closure_result.json`（`out/` gitignore）。
42. **索自重/调索口径三级隔离（2026-12-07，§52，FEM 两内核自隔离）**：
    给 `midas_cable_tuning_closure.run_cable_tuning_closure()` 增加显式
    `solver_kind`（默认 `grillage3d` 保持零污染；Midas 非线性口径须显式
    `stage_nl`），新增 `cable_weight_audit()` 登记 `W` / `DENS·A·g` /
    阶段禁用荷载字段，并新增 `cable_weight_audit_table`。三级隔离真跑：
    L1 无 W 单索两路都命中，L0 相对差 `1.226e-03`；L2 W=7700 N/m
    两路 L0 相对差 `1.068e-03`，负例证明 3D 阶段求解器拒绝 `*GRAVITY`；
    L3 双索两阶段 `stage_nl` 实测 `200008/300003 N`，前索 L0 跨阶段
    `11.222600 m` 保持不变。守卫 `cases/verify_cable_weight_isolation.py`
    22/22，证据 `out/cable_weight_isolation/isolation.json`。结论：线性阶段
    确实用初应变等效荷载且 W 不进荷载；`stage_nl` 已是 L0 迭代，偏差剩余
    来自阶段语义、自重实现、ULFC 目标非最终优化值等。边界：不是 Midas
    本体对拍，不宣称 FEM≡Midas；不改内核、不写新 `.dat`、不升 Y/P/N。
43. **FEM 自身补强三件套（2026-12-07，§53~§55，非 Midas 对拍）**：按用户
    "逐步完善 FEM 自身功能"放行，在**不改内核**前提下补施工/调索口径三缺口：
    ① `cable_self_weight.py` 把 CABLE 的 `W` 沿水平投影/弦长折算成等效
    竖向节点力，挂进内核唯一接受的 `*STAGE_LOAD`（幂等、opt-in），解析
    锚点 `W·Lh` 两端各半、真跑证明内核计入且线性倍数成立，守卫
    `cases/verify_cable_self_weight.py` 16/16；② `cable_l0_anchor.py` 用
    闭式 `sag=w²Lh³/(24T²)`、`L0=(Ln+sag)/(1+T/EA)` 给调索独立真值，
    两端固定时与内核 L0 差 ≤4.05e-06、活动端按边界单列（1.47e-03），
    反解自洽 6.13e-11，守卫 `cases/verify_cable_l0_anchor.py` 9/9；
    ③ `cable_stage_audit.py` 把内核 T/L0 × 解析 L0 × 自重口径汇总成
    逐索逐阶段统一审计表（12 列），守卫 `cases/verify_cable_stage_audit.py`
    14/14。三件套均默认零污染、不改模型 `.dat`、不宣称 FEM≡Midas、
    不升 Y/P/N；等效集中荷载不产生垂度曲线（垂度仍须 stage_nl 的 L0
    迭代），三种自重口径（等效节点荷载 / Midas 分布自重 / stage_nl 的
    W·L0/2 端载）不得互相代替。CI 注册 8ap~8ar。
    **交叉检查修正（2026-12-07）**：① 幂等去重的 `(node,dof,value)` 集合
    导致两索共享节点时第二份等值荷载被漏挂（节点 `-38500` 应为 `-77000`、
    总 `-115500` 应为 `-154000`），改 `Counter` 重数计数；② 水平投影旧用
    `|Δx|`，3D 横向斜索低估总重（`dx=dy=10` 时 `10` 应为 `14.142 m`），改
    `√(Δx²+Δy²)`，与内核 `horiz()` 及审计表 `_cable_geometry()` 一致；
    ③ 解析反解默认上界 `1e9` 无法覆盖 `T>1e9`，改未显式缩窄区间时自适应
    扩展，显式窄区间负例仍拒绝。守卫自重 16/16→19/19、锚点 9/9→10/10。
44. **Midas 调索对拍接双内核口径刻画（2026-12-07，§56）**：`midas_compare_cable_closure.py`
    新增 `--offline` 与 `fem_dual_kernel_probe()`，同一组 3 条 ULFC 目标分别走
    `grillage3d`（水平索、初应变）与 `stage_nl`（斜索 5 m + W=7700 N/m + 弹簧端、
    L0 迭代）真跑，接 §55 统一审计表；两路三索残差分别
    0/1.39e-06/5.67e-07 与 5.10e-06/7.88e-06/7.36e-06，L0 口径差
    0.112/0.112/0.113 逐索登记。`cable_stage_audit.build_stage_audit()` 新增
    可选 `solver_kind`（默认取 result.kind 零污染），避免 stage_nl 内核复用
    grillage3d 标识误记。守卫 `cases/verify_midas_cable_closure_dual.py` 16/16、
    离线脚本 8/8（均为本节提交时计数；§57 扩展后见第 45 条 22/22 与 10/10）。
    **Midas 通道实测**：进程存活、`GET /db/NODE` 200；线性施工
    结果表 `PRET(ST)` 的 DISPLACEMENTG/TRUSSFORCE 可读，但 PTNS 须经 LDGR
    荷载组激活、两端固定索 PTNS 轴力被支座吸收为 0，不能当调索真值；非线性
    施工 `/doc/anal` 本机云端 read timeout（180 s），结果表仍不可读，边界在
    Midas 云端算力。**边界**：本节是 FEM 自身口径可审计证据，不是与 Midas
    施工结果逐值对拍，不反算优化因子、不宣称 FEM≡Midas，不升 Y/P/N。CI 注册 8as。
45. §57 L0 口径差正交归因（2026-12-07）：新增 `cable_l0_attribution.py`，用 2×2×2 全因子在
    同因子水平上真跑两内核并按主效应分解。先做索力命中判定：`stage_nl` 需要
    活动端自由度，两端硬约束 4 组目标未命中（T=0 或迭代上限），按
    `target_hit=False` 剔除，不拿回读 L0 冒充命中值；仅弹簧端 4 组参与归因。
    代表性 200 kN：几何 +1.18120 m（归一化占比 94.0%、几何/总gap 96.1%）、
    自重 +0.06240 m、内核 −0.01363 m（相对基线 −0.14%、相对几何 1.15%）、
    边界 +0.00133 m（仅 grillage3d 可测）；分解残差 0.05%。两内核 L0 反算
    用同一个内核函数 `cableUnstrainedLengthForTension()`，差异来自求解路径
    的节点位移/弦长不同（弹簧端越软、索力越大越明显）。跨索力 100kN~1MN
    复核：归一化几何占比 82.3%~94.2%，内核/几何 0.58%~5.86%，残差 <0.16%，
    同口径内核最大相对差 1.45e-03。**纠正 §56 解读**：0.112 的 L0 差是
    几何/自重/边界混杂差，不是内核口径差；内核差也不是固定比例，随索力变化。
    `geometry_over_gap` 在高索力因内核负抵消可 >100%，不作占比用。归因两表
    随 `--offline` 证据落盘。守卫 `verify_cable_l0_attribution.py` 29/29（含
    跨索力稳健性与失败/未命中分类）、`verify_midas_cable_closure_dual.py` 22/22、
    离线脚本 10/10。**边界**：FEM
    自身归因，不是 Midas 对拍，不宣称 FEM≡Midas，不升 Y/P/N。CI 注册 8at。
46. §58 索链路边界守卫（2026-12-07，交叉检查建议放行）：新增
    `cases/verify_cable_edge_cases.py` **16/16**，固化三类系统性盲区。
    ① 重载/共享节点：3 索不等值汇入同节点荷载守恒（-462000 N）；**修复
    `apply_cable_self_weight` 多阶段重复加载**——阶段荷载是本阶段增量且
    跨阶段累加，旧版每阶段全挂未激活索的荷载，累积重复计入（节点2
    -154000 错误值）；新增 `active_only=True`（默认）只挂本阶段 activate
    中的索，节点2 累加为 -77000 正确，旧行为需显式 `active_only=False`。
    ② 3D 横向几何：纯 y/负 x/大横向偏移按 √(dx²+dy²) 折算，与内核
    horiz() 同源；垂直索显式跳过登记。③ 极端参数：T=1e3~1e12、
    W=1e-9~1e6 解析反解自洽 2.6e-11~4.7e-8，垂度随 w² 单调有限。
    **边界**：FEM 自身口径守卫，非 Midas 对拍，不升 Y/P/N。CI 注册 8au。
47. §59 审计表边界三态（2026-12-07，"继续完善"查出的口径缺陷）：
    `cable_stage_audit._is_fixed_both_ends()` 旧版"非弹簧即固定"，把竖向
    完全无约束的自由端（只约束水平 / 无边界记录）误判为两端固定，令解析
    闭式 L0 被错误当可比真值、且不触发 issue。修复为三态：新增
    `_vertical_support()` 判单节点竖向 dof3 的 fixed/spring/free，
    `_boundary_state()` 给出"两端固定 / 活动/弹簧端 / 竖向自由端"；
    自由端登记"解析 L0 不适用、偏差不可当内核误差"issue。
    回归：hard 与 split_yz（build_multi 拆条 y/z 约束）仍两端固定、
    spring 仍活动/弹簧端，零污染；`_is_fixed_both_ends()` 保留布尔兼容
    入口并收紧语义。真跑固定探针解析/内核 L0 相对差 2.12e-06、目标命中
    不变。守卫 `verify_cable_stage_audit.py` 14/14→25/25。
    **边界**：FEM 自身口径纠错，非 Midas 对拍，不升 Y/P/N。CI 注册 8av。
48. §60 全面检查 FEM 自身错误（2026-12-07，"全面检查"放行）：五个只读
    审查 agent 分模块覆盖 2D/3D 求解链、截面/荷载、专项单元、转换/映射层，
    逐条最小复现甄别后确认并修复八处真实缺陷：① `nl_parser` 中文"千牛/米"
    被 UDL+point 双正则双计；② `units_guard` 桁架 `udl` 未登记哨兵、
    node_load 派生放大 1000 倍；③ `dynamic_3d` 时程基底剪力漏有效质量
    （m/s² 冒充 N）；④ `result_3d` 最大挠度取阶段增量而非成桥态累加；
    ⑤ `dxf_section` scale≠1 偏移/面积换算错乱；⑥ `box_section_skew` WT/WB
    未按真实形心；⑦ `box_section_girder` AW 多乘 1/cosθ；⑧ `dual_plane_3d`
    横梁截面二次折半。统一守卫 `verify_fem_self_audit.py` 16/16；截面修复
    同步交互图内嵌 JS 与 App 副本（advanced 121/121、girder 68/68）。
    **已识别未纳入**：`solver_3d`/`performance_benchmark` 的 `_dofs` 按元组
    长度扣约束（仅统计展示，修复牵动性能基准缓存与 App 副本），本轮回退、
    §60 登记，后续单独立项。**边界**：FEM 自身纠错，非 Midas 对拍，不改
    内核、不写新 .dat，不升 Y/P/N。CI 注册 8aw。
49. **非线性施工/调索对拍尝试 + 索力回读口径定位（2026-12-08，§61，DB SKIP /
    FEM 双内核真跑）**：重建两阶段斜拉悬臂算例（BEAM + 竖向 CABLE，阶段 2
    目标索力 1500 kN），修正 §50"模型无索、两端硬约束 PTNS 被吸收"的缺陷。
    Midas 侧零数值：`POST /doc/new` 240.3 s、`GET /db/NODE` 60.2 s 读超时，
    而无效 MAPI-Key 0.27 s 返回 401（服务与网络正常），判定为**密钥/会话需
    产品端刷新**，只登记 SKIP 与建模口径（PTNS 精确 152.957 TONF、须挂
    LDGR 并在阶段 2 激活），未验脚本不入库。
    FEM 侧：阶段 1 两内核均为 −7.9365 mm（=PL³/3EI）；阶段 2 `stage_nl`
    +111.10 mm、索力 1499.98 kN、与梁端静力自洽（相对差 6e-5），`grillage3d`
    +76.41 mm、回读 1500 kN 但梁端静力反算仅 1062.8 kN（**+29.1% 残差**、
    `dev` 仍报 0）。纯索不可达目标试验（1 kN 荷载要 5 kN 索力）回读 5000 N，
    `stage_nl` 回读 1000 N，坐实线性路**目标回显**；机理为 `tensionRounds=6`
    固定点迭代（谱半径≈0.838，需约 50 轮）末轮代数补正 T 而 U 滞后。
    守卫 `verify_cable_tension_readback.py` 12/12；对拍表脚本
    `midas_compare_nl_cable_stage.py`（`--offline` 10/10，Midas payload 未验）。**边界**：不宣称 FEM≡Midas，
    内核缺陷登记不修复，不改内核/不写新 .dat，不升 Y/P/N。CI 注册 8ax。
50. **Midas 本体真跑通：阶段 1 三方对拍成立，阶段 2 未闭环（2026-12-08，§62，
    部分 PASS / 部分 SKIP）**：GUI 通道恢复后 Midas 首次给出可对拍数值。
    **阶段 1（纯悬臂，`cases/midas_stage1_beam_only.py` 一键复现）**：
    Midas `−7.936507835328e-03 m` vs 解析 `−7.936507937e-03`，相对偏差
    **`−1.28e-08`**；反力 `9.99999987e+04 N`（施加 1e5）。同一格上 FEM
    `grillage3d` 为 `+2.6e-07`、`stage_nl` 为 `−1.0e-06`，Midas 更贴近解析
    （无离散/收敛容差）。产物 `out/midas_stage1_beam_only.json`。
    **阶段 2 未闭环**（三条路均受阻，不宣称一致）：① `PTNS` 施工阶段路索力只
    到 2.4356e5 N（目标 1.5e6），与 FEM 的目标索力迭代不同源；② 施工阶段快照
    `CS1(CS)/CS2(CS)` 恒 0 行，`.CS` 结果文件不生成，`bSAVE_OCS=True` 无效；
    ③ `TYPE=TENSTR` + `NON_LEN`（与 `stage_nl` 的 L0 同源）被 `/doc/anal`
    拒绝，OUT 明确 `CABLE ELEMENT 2 HAVE NO WEIGHT DENSITY`，材料级
    `DEN/MASS/bMASS_DENS` 全填仍报错，判定为**单元级字段、schema 待取**。
    **新增 10 条 MAPI 静默陷阱**（详见 §62.3），关键三条：`UNIT=TONF` 时
    `ELAST` 必须同步换算（只换力则刚度放大 9806.65 倍）；`CNLD`/`PTNS`/`CONS`
    的 key 分别是节点号/单元号/节点号且 CONS 记录须连号（跳号组合无法表达，
    只能重编号）；`ACT_BNGR` 的 `POS=ORIGINAL` 只作用于该阶段已存在的节点
    （塔锚在 CS2 才激活 → 约束永不生效，表现为索把塔锚自由下拉 23.077 mm、
    索力归零，结果自洽故极难察觉）。另：`/doc/saveas` 是绕开「另存为」模态
    的唯一干净路径；`TRUSSFORCE` 列名是 `Force-I`；`TENSTR.NON_LEN` 是 Lu
    绝对长度（传比值会被静默改回 1.0）；`MATL` 改已存在键须用 PUT。
    **边界**：阶段 1 可直接引用；阶段 2 只登记未闭环与证据链，不宣称 FEM≡Midas，
    不改内核/不写新 .dat/不改既有算例与冻结基线，不升 Y/P/N。

51. **【阶段 2 闭环：TRUSS + 温度初应变等价 L0】** §62 判"未闭环"的三条路
    （`PTNS`/`(CS)` 快照/`TENSTR` 重量密度）本轮用一条等效表达全部绕过：
    索改 `TRUSS` + `/db/ETMP` 温度荷载，令 `αΔT = L0/L − 1`（与 `NON_LEN`
    是同一物理量），且只建单个 CS1 阶段使 `P2(ST)` 即全模型静力解。
    脚本 `cases/midas_static_pretension.py`（A/B 双变体），JSON
    `out/midas_static_pretension.json`。结果：解析 `UZ=+1.111111111111e-01`、
    `T=1.500000000e+06`；**Midas 变体 B `UZ=+1.111111111305e-01`、
    `T=1.500000001e+06`（残差 1.7e-9 / 8.0e-10）**；FEM `stage_nl`
    `+1.111000e-01` / `1.499980e+06`（差 1.0e-4，等于其 `tensionTol`）。
    同 L0 直接换算的变体 A 给 `1.494574e6`（−0.36%），该差由**应变参考系**
    （L0 参考 vs 原长 L 参考，索应变 2.2%）解释，并被闭式先验预测到 1.2e-5。
    新增 MAPI 事实 3 条（§63.4）：`ETMP` key=单元号且"先字段后键"；
    `TENSTR` 不接受温度荷载（换 TRUSS 即 201）；温度荷载下 `TRUSSFORCE`
    正常出 `Force-I`。
    **边界**：阶段 2 数值可引用，但 Midas 侧为等效初应变而非原生 `NON_LEN` 索，
    口径差已定量，仍不宣称 FEM≡Midas；不改内核/不写新 .dat/不改既有算例，不升 Y/P/N。

52. **【Midas 阶段累计位移表：契约打全后判定"不可读"，线性叠加替代口径 1.3e-8】**
    §62 把"阶段结果读不到"记成工况名写错，本轮按官方 JSON 手册把契约打全并做
    判定性探针（`cases/midas_stage_cs_probe.py`，证据
    `out/midas_stage_cs_probe.json`），结论改写为**结果集里没有 CS 这一族数据**。
    契约：`LOAD_CASE_NAMES=["Summation(CS)"]` + `STAGE_STEP=["CS1:001(first)…
    (last)"]` + `OPT_CS:true`(布尔，传字符串报 `second query is wrong`) +
    `COMPONENTS` 必含 `Stage/Step` + `DISP_OPT∈{Accumulative,Current,Real}`。
    判定证据：两阶段悬臂上 `STAG.bSV_RSLT/bSV_STEP=true`、`STCT.bSAVE_OCS=true`
    （回读为真）、分析日志确认两阶段两步骤真跑，但 3 表类型 × 5 工况名 × 4 阶段步
    = **60 组全空**；同通道静态 `(ST)` 表立即出行（对照成立）；`*.CS` 结果文件
    从不生成（开 `bSAVE_OCS` 前后 `CA6` 79,560→14,620 字节，改了输出但没改出
    可读 CS 集）。→ **阶段表 MAPI 不可读，放弃"CS 快照逐阶段对拍"**。
    替代口径：线性分阶段满足顺序无关，`U_cum(k)=Σ_{lc≤k}U_(ST),lc`，右端全可读。
    同一模型三方对齐：CS1 node2 `−9.920634794160e-04`、CS2 node2
    `−3.472222177956e-03`、CS2 node3 `−1.041666653387e-02`，闭式解
    `−9.920634920635e-04 / −3.472222222222e-03 / −1.041666666667e-02`，
    三者相对偏差**同为 `−1.27e-08`**（来源单一：`ELAST` 以 TONF/m² 写入取 3 位
    小数，属输入量化非解法误差）。
    **边界**：替代口径只对线性、无应力生成、无时间依存、小位移成立；徐变/索松弛/
    几何非线性分阶段不适用。CB3D13/23/28 属线性施工阶段、方法上可覆盖，但需先
    建出对应 Midas 模型，本轮未建，故 Midas 侧证据仍 0，§62 的 17 项对拍仍 `0/17`。
    另：本判定只针对 MAPI 通道，本机 GUI 结果页是否可见未验证。不改内核/不写新
    `.dat`/不改既有算例与冻结基线，不升 Y/P/N，不宣称 FEM≡Midas。

53. **【GUI 复核：结果页同样无施工阶段位移，归因改为"结果集缺失"】** 打开
    `D:/Program Files\CVLw.exe` 载入 §64 的 `stage_cs_probe.mcb`（同一份文档：
    两阶段、`STCT.bSAVE_OCS=true`、`bSV_RSLT/bSV_STEP=true`、日志有两阶段两步骤），
    结果页三处探测全空：① 结果表格→位移(整体) 的荷载工况清单只有 `L1(ST)/L2(ST)`，
    无任何 `Summation(CS)`/阶段-步骤项；② 结果表格→施工阶段 子菜单只有
    `任一阶段单元特性值`/`最终阶段梁截面特性值`（截面特性，非位移表）；
    ③ 施工阶段/非线性→阶段/步骤图表 触发后 Command 面板打印
    `正在读取位移结果 - 施工阶段分析`，随后结果页为空表。
    **结论修正**：不是 MAPI 通道限制（产品自带结果浏览器在同一份结果上也读不到），
    而是**这次分析没有产出/落盘 CS 结果集**；功能位齐全（阶段图表按钮、`bSAVE_OCS`、
    阶段表 schema 都在），属结果缺失而非读取失败。§64 的"此路不通"结论不变，
    归因由"通道"改为"结果集"（报告 §65）。
    **未验证**：GUI 手工跑一次分析是否产出 CS——本轮点"运行分析"无响应
    （`stage_cs_probe.OUT/.CA1/.CA6` 时间戳停在 18:24:45 未重写，按钮疑似在结果
    上下文下禁用）。判别方法已写入 §65.4：GUI 前处理上下文点一次运行分析，再看
    位移表工况清单是否出现 `Summation(CS)`。
    不改内核/不写新 `.dat`/不改既有算例与冻结基线，不升 Y/P/N。

54. **【缆索三算例构造完成 + API 两处修复；Midas 侧对拍被"分析静默不执行"阻断】**
    按 §68 之后的新任务，新建 `cases/midas_verify_cable.py`，构造三个**几何给定、
    不做找形**的缆索算例：

    | 编号 | 结构 | 验什么 |
    |---|---|---|
    | C1 | 单索 | 纯轴向刚度 `EA/L`（闭式 `δ=PL/EA`） |
    | C2 | 三角索架 | 两索斜交的力分解（竖向分量与几何耦合） |
    | C3 | 张弦梁 | 索+梁+撑杆三种刚度混装，索力经撑杆传给梁 |

    **FEM 侧全部通过**（`--offline`）：C1 `δ=5.000000e-03`，与闭式偏差 **0**；
    C2 轴力 `N=65085.4`，与 `PL/(2H)` 吻合；C3 索力 `112578.7`，全受拉。
    索轴力按桁架精确式从位移反算 `N=EA/L·(u_j−u_i)·e_x`；Midas 侧对应列是
    `TRUSSFORCE.Force-I`。

    **口径选择（不是图省事）**：本程序线性内核把 `kind=CABLE` 当 TRUSS 且显式告警
    "可压"；Midas 的对应词 `TENSTR` **API 侧写不进去**（返「发现错误」，非
    `Wrong Field`；`EXVAL/L0/LTYPE/TENS/INIT_TENS` 全试过无效，见
    `cases/_probe_midas_tensr.py`）；`TRUSS` 可写可解、`Force-I` 可读。故 CABLE→TRUSS
    映射，验的是"索在受拉线性状态下的刚度装配与荷载分配"，**不验只受拉（受压退出）**——
    后者是功能差异 **G22**，单独登记。

    **两处 API 修复**（`cases/midas_verify_external_mct.py`）：
    ① `_MIDAS_TYPE` 增加 `"CABLE": "TRUSS"`（原先会落到 `Wrong Field`）；
    ② `CONS` 改**按节点合并成一条 ITEMS**，7 位串第 7 位补 0。旧写法给每个 boundary
       各发一条，Midas 对"同节点多条 ITEMS"**逐条静默失败**。三算例全踩中
       （C1 节点 2 有 3 条、C2 节点 3 有 2 条、C3 节点 4 有 3 条），而
       `frame_a/frame_b/g11zero` 每节点只有 1 条，所以此前未暴露。

    **阻断（本轮未取得 Midas 逐值数字）**：`/doc/anal` 200 `command complete`、
    耗时 2~3 s，GUI 只到 `生成施工阶段分析数据(完成了百分之 100)`（无 STAG 时到
    `生成分析用数据。`），`.OUT/.CA1/.CA6` 全不生成，`/post/table` 报
    `no analysis result`，**全程无报错**。八步判定（详见 skill
    `pitfalls.md` 第 25 条）：目录无 `.OUT` → 30 s 采样**无任何新进程**（`FES.exe`
    从不出现）→ `FORT.76` 只有模型路径与约束串 → **历史成功模型**
    （`_probe_cons_1111111`/`_ax_A_sq`/`g11zero_verify`）重跑同样失败 → **官方教程模型**
    `Tutorial/610/cable stayed.mcb` 复制到可写目录同样失败 → 换 `Skyline` 求解器同样失败
    → 杀进程重启成干净单文档同样失败 → 去掉 `/db/STAG` 同样失败。
    全部排除后判定为**环境级**（许可/安装），与模型、脚本、施工阶段、求解器、会话均无关。
    当天时间锚点：`g11zero_verify.OUT` 在 10:45 还是新的，12:22 之后启动的实例全部失效；
    与 §53（12-08 已记"点运行分析无响应、OUT 未重写"）一致 → **该失效是间歇性的**。

    **边界**：C1/C2/C3 的 FEM 侧结论成立且可复算；**Midas 侧逐值对拍未成立**，
    不得据本次结果宣称 FEM≡Midas，也不得把 C2/C3 记为"已对拍"。不改内核/不写新
    `.dat`/不改既有算例与冻结基线，不升 Y/P/N。

55. **【混凝土连续梁 + 预应力 + 车道荷载 三项对拍成立（31/31）；车道包络首次拿到 ANSYS 独立锚点】**
    按用户"不用缆索，验证混凝土连续梁、预应力、车道荷载"的要求，新建
    `cases/verify_rc_prestress_lane.py`，同一套 C50 箱形截面
    （h=2.0 / b=8.0 / tw=0.30 / tf=0.25，A=4.9000 m²、I=3.252083 m⁴、EI=1.121969e11）
    分六段验证：

    | 段 | 内容 | 锚点 | 结果 |
    |---|---|---|---|
    | A1 | 单跨简支 30m + 直线偏心束 e=1.2、Pe=3000kN | 闭式 M=Pe·e、δ=Pe·e·L²/(8EI) | δ=+3.609730 vs +3.609726 mm，rel **1.02e-06**；弯矩恒为 −3.6e6（散布 0）；N 恒 −3000kN |
    | A2 | 单跨简支 + 抛物束 F=1.2、端部偏心 0 | 闭式 w=8PeF/L²=32000 N/m、δ=5wL⁴/(384EI) | +3.008108 vs +3.008105 mm，rel **1.04e-06** |
    | B | 三跨连续 3×30m + 每跨抛物束 | ANSYS BEAM3（同一等效荷载集）+ 连续梁系数 | 位移 rel 1.06e-06；弯矩/轴力/剪力**归一化误差 1e-13**；中支座 0.100wL²、中跨 0.025wL²、边跨 x=0.5L 0.075wL² 全 rel=0 |
    | C1 | 车道确定工况 q=10.5 满布 + P=320kN 于中跨跨中 | ANSYS 静力 | 位移 rel 1.07e-06；弯矩 **1.46e-15**；剪力 0 |
    | C2 | 车道包络 | ANSYS **91 工况单位力影响线**（LSWRITE/LSSOLVE，+1N 向上，与内核同口径）+ JTG D60 组合式 | 位移包络 4 项 rel 1.02e-06；**弯矩包络 3 项 rel ≤2.4e-08** |
    | F | 冲击系数链 | ANSYS 模态（MODOPT,LANB） | f1：FEM 5.282014 vs ANSYS 5.262899 Hz（**0.36%**）；μ=0.278383 与 JTG 公式 rel 1e-6 |

    **最重要的一条**：既有 `NL02`/`NL07` 是 **B\* 档**，理由写的是"2D 车道影响线包络在
    ANSYS 侧无对应通道"。本轮用 **91 个单工况的 ANSYS 数值影响线**（不是调内核的影响线
    模块）把 qk/Pk 组合式与冲击放大逐值复现到 **1e-8**，等于给"包络算法"这一环补上了
    独立软件锚点。C1（静力逐值）与 C2（影响线包络）合起来，车道荷载从"规范参数核对"
    升级为"算法级对拍"。**但** NL02 的 12 格冻结哈希与三组合表仍不动，本轮只新增独立
    算例，不改既有归档。

    **同轮定位的三个"看似算错、实则口径差"的坑**（都写进脚本注释）：
    1. 抛物线束闭式是 **5wL⁴/(384EI)**，不是 wL⁴/(384EI)——首版按 1/384 写，实测差
       恰好 5.000005 倍，一度以为等效荷载错了 5 倍；
    2. 三跨边跨的 **0.080wL² 峰值在 x=0.446L**，1 m 网格取不到，x=0.5L 处精确值是
       **0.075wL²**（M(x)=0.4wL·x−wx²/2）。用 0.08 作判据会报 6.25% "超差"；
    3. 内核影响线施加的是 **+1 N（向上）**（`Fk(d) += 1.0`）。ANSYS 侧若用 −1 N，η 整体
       反号，按 JTG 公式组装后 max/min 互换且符号反，**数值一模一样**——这是最容易
       被当成算错的符号约定差。

    **两处 ANSYS 用法修正**（写进脚本与算法差异记录）：
    * `E` 命令**没有单元号参数**（`E,1,1,2` 会被读成"节点 I=1、J=1"→零长度单元），
      要按顺序 `E,n1,n2` 自动编号，或 `EN,eid,...`；
    * 91 工况影响线**不能用 `/SOLU` 循环内 `SOLVE`+`FDDELE`+`*GET`**——实测读到的是
      别的载荷步的值（符号与量级都不对，单工况静力对拍却是 0.999999）。改用
      `LSWRITE` + `LSSOLVE` + `/POST1` 逐集 `SET,k` 才正确。

    **登记的预应力口径差**（编号用 RC-P，不占用 `midas_feature_gap.md` 的 G 台账）：
RC-P1（EQUIV 多束时自平衡轴力对互相抵消，轴力图只反映端点净力）、
RC-P2（EQUIV 用固定 Pe 外力，无筋-混凝土协同，也不含分项损失的时变演化）；
    车道 Pk 口径差（内核按车道全长取 Pk，三跨 90m 取 360 kN vs 按单跨 30m 的 320 kN，
    中支座 MyMin 偏 +5.90%、中跨剪力偏 +8.90%）**已由 NL07 的 opt-in 主跨口径覆盖**，
    本轮只做量级复核、不重复登记新条目。

    **边界**：不改 FEM-Eigen 内核、不写新 `.dat` 语法、不动 12 格冻结哈希与既有算例、
    不升 Y/P/N。**Midas 侧本算例不可行，两条独立原因**：(a) 箱形截面在 Midas API
    不可重建（数值截面全不可写、`DBUSER` 只认 `SHAPE=SB` 矩形、`PSC`/`T` 报「截面尺寸
    输入有错误」，非矩形只能 `.mct` 导入而 `/doc/import` 被接受不应用）；(b) 实例仍是
    §54 的环境级分析失效。等效矩形（h=2.823/b=1.736）会引入额外口径差且撞上轴系约定差，
    不具对拍价值——**不得据本节宣称 FEM≡Midas**。预应力验的是
    "等效荷载 -> 响应"（B 段），"束线形 -> 等效荷载"由 A1/A2 闭式锁定，两环合起来才
    覆盖全链；EQUIV 不含筋-混凝土协同与分项损失的时变演化。

56. **【TENDON 方式打通：修掉内核多束 TENDON 的悬垂指针 bug，并给协同折减找到闭式锚点（24/24）】**
    承接第 55 条未做项「TENDON 需要 `Ap` 面积，下一轮做」。本轮三件事：契约补参、
    内核缺陷修复、协同差异的解析锚点。

    **(a) 契约（opt-in，零污染）**：`Prestress2D` 加 `Ap`（m²）/ `Ep`（Pa），默认 0；
    `to_dat()` 仅在给值时追加 `APS=/EPS=`，故既有 `.dat` 逐字节不变（G0 直接断言）。
    `validate_model()` 拦四类：TENDON 缺参、AUTO+NONLINEAR 缺参（该组合内核会走
    TENDON）、Ap/Ep 只给一个、负值。AUTO+LINEAR 不要求（内核走 EQUIV）。

    **(b) 内核真实缺陷（必修，非本轮功能）**：`processPrestress` 在 `for ps` 循环**外**
    缓存 `Element*`（`elemById`），而 TENDON 分支在循环**内** `push_back` 筋单元与
    销接刚臂 → `std::vector` 扩容 → 全部指针悬垂。单束时第一次 `getElem` 发生在
    任何 `push_back` 之前，侥幸正确；**连续梁每跨一束必然读脏 type**，误报
    「`*PRESTRESS` 目前只支持施加到 BEAM 单元」（实测三跨 3 束 100% 复现）。
    改为缓存**下标** `elemIndexById`，访问时 `&m.elements[idx]` 现取，语义逐位相同。
    **零污染证据**：2D 族 `recompute --case 2d` **12/12**（worst_rel=0）、归档指纹
    **45/45**、能力矩阵 **362/362**、`verify_prestress_loss_2d` **308/308**、
    `verify_bridge` 6/6、RC01 **31/31** 重跑全绿。

    **(c) 验证 24/24**（`cases/verify_rc_tendon.py`，同一 C50 箱形截面，Pe=3000 kN、
    Ap=0.01 m²、Ep=1.95e11）：

    | 段 | 内容 | 判据 | 结果 |
    |---|---|---|---|
    | G0 | 契约（6 项） | 默认不写 APS/EPS；缺参中文拦下 | 全通过 |
    | G1 | Ap→0 退化极限（Ap=1e-6） | TENDON 必须逐值退回 EQUIV | 挠度/弯矩/轴力 rel **3.7e-6**，筋力=Pe |
    | G2 | 内力自洽 | 筋力沿程恒定、梁 M/e=N、ΣRx=0 | 内点极差 2.6e-3；M/e vs N **3.5e-7**；ΣRx=5.8e-7 N |
    | G3 | 折减闭式三档 | κ 闭式 | 直线 e=1.2 **2.9e-5**；e=0.6 **3.0e-5**；抛物 F=1.2 筋力 4.7e-4 / 位移 7.9e-3 |
    | G4 | 三跨 3×30m 每跨抛物束 | κ 闭式 + 绝对偏差 | 最大挠度比 0.9709 vs κ 0.9757（4.9e-3）；中支座弯矩 0.9807（5.0e-3）；中跨绝对偏差 0.66%；三跨筋力极差 1.9e-2 |
    | G5 | Ap 三档工程口径 | κ 闭式 | 0.003/0.010/0.030 → κ 0.9891/0.9647/0.9011，与闭式 rel ≤8.8e-5 |

    **闭式（本轮最有用的产出）**：κ = 1/(1 + (Ap·Ep/E)·(1/A + ⟨e²⟩/(I·L)))，
    ⟨e²⟩：直线束 = e²，抛物束（端部偏心 0）= 16F²/30。这个式子在**跑之前写死**，
    不是从结果拟合的系数。两项含义不同：
    * **1/A 项 = 梁轴向压缩**，正是规范 σl4（弹性压缩损失）的物理来源；
    * **⟨e²⟩/I 项 = 截面转角使偏心筋端纵向移动的几何项**，JTG 3362 的 σl4 公式里
      **没有**这一项。直线 e=1.2 实测弯曲项是轴压项的 **2.17 倍**。

    **登记 RC-P3（口径差，不占 G 台账）**：TENDON 相对 EQUIV 的折减 κ **主要来自弯曲
    几何项，不是 σl4**。若 EQUIV 的 Pe 已按规范扣过 σl4，则 TENDON 会再折一次 κ，
    属二次计入。**要做规范口径的成桥态仍走 EQUIV + `PrestressLoss2D` 六项分项**；
    TENDON 的用途是量化「筋-混凝土协同」的量级与方向（EQUIV 偏大 1.10%/3.66%/10.98%
    对应 Ap=0.003/0.010/0.030），不是规范验算值。

    **边界力口径差（新发现，也写进报告口径 9）**：EQUIV 在简支单跨把轴向压力传给
    支座（一端锚固于支座的构造，实测支座水平反力 = Pe = 3.0e6 N）；TENDON 两端自锚，
    ΣRx ≈ 9e-7 N。**关心支座水平反力时两者不可混用**；位移与梁内力在 G1 极限下逐值一致。
    三跨时 EQUIV 的中间跨走自平衡力对，两侧都自锚，反力口径一致。

    **κ 的成立条件（如实登记，报告口径 8）**：严格条件是「单跨、单束、静定」。抛物束
    （筋力沿程非均匀，位移是 w(x)∝N(x)·e''(x) 的加权积分）偏离筋力比 0.8%；三跨
    （多束轴向串接 + 超静定次内力）偏离 0.5%。这两类是**物理耦合，不是实现误差**——
    实现精度的证据是单跨直线束的 **3e-5**。

    **边界**：线性分析下的 TENDON 是「带初应变的轴向杆 + 销接刚臂」的线性装配，不做
    索松弛判断、不含几何非线性、不含摩阻/锚固/松弛分项损失；3D 通道无对应契约；
    不宣称 FEM≡Midas、不宣称 TENDON 等于任何商业软件的钢束口径、不升 Y/P/N。

57. **【前处理契约缺口全量打通：内核 `readModel2D` 能解析的 15 类能力全部可从 `BridgeSpec` 触达（79/79）】**
    以 FEM-Eigen `fem_2d.cpp::readModel2D`（4613 行）为唯一基准，把每一个段/每一个键
    与 `BridgeSpec.to_dat()` 实际发出的内容逐项对照，找出「内核认、前处理不给参数」的
    全部缺口。**只补输入契约，不改内核力学、不新增 `.dat` 语法**。

    **(a) 缺口清单与契约（15 类，全部 opt-in、非空才写）**

    | # | 内核能力 | 原缺口 | 本轮契约 |
    |---|---|---|---|
    | 1 | `*MP … NU=` | 无泊松比 | `MaterialDef.nu`（默认 0，>0 才写） |
    | 2 | `*R … K=` | 无剪切修正系数 | `ElemTypeDef.K`（默认 0，>0 才写） |
    | 3 | `*ELEMENT_LOAD` 的 `q2` | 只有均布/单端 | `ElemLoadDef.q2`（梯形）+ `dir` 六向 |
    | 4 | `*SELF_WEIGHT … RHO\|MASS` | 只有 `*GRAVITY` | `SelfWeightDef(rule, value)` 逐单元 |
    | 5 | `*TEMP_PROFILE T1/T2/A/B/H` | 只有均匀/折线梯度 | `TempProfileDef`（任意梁高分段） |
    | 6 | `*CE_PARAMETER PENALTY\|ALPHA` | 无 | `BridgeSpec.ce_penalty` |
    | 7 | `*CE` 约束方程 | 无 | `ConstraintEquationDef`（dof 1..3、coef≠0 校验） |
    | 8 | `*ANALYSIS TYPE=… TOL=` | 只有 `TYPE` | `nonlinear_tol/max_iter/load_steps/line_search/throw` |
    | 9 | `*STAGE_BOUNDARY`/`*STAGE_UNBOUNDARY` | 无 | `Stage2D.added_boundaries/removed_boundaries` |
    | 10 | `*STAGE_UNLOAD NODE\|ELEM` | 无 | `StageUnloadDef(node, dofs, elems)` 两种写法 |
    | 11 | `*STAGE_CREEP`/`*STAGE_SHRINKAGE` | 只能顶层 | `StageCreepDef`/`StageShrinkageDef` |
    | 12 | `*STAGE_TEMP_PROFILE` | 无 | `Stage2D.temp_profiles` |
    | 13 | `*CREEP_MODEL` 全参数 + `*CREEP_CURVE` | 只 3 个 | `creep_phi0/beta_h/power` + `creep_curve` |
    | 14 | `*SHRINKAGE_MODEL` 全参数 + `*SHRINKAGE_CURVE` | 只 `ECS_INF` | `shrinkage_alpha_ds/power` + `shrinkage_curve` |
    | 15 | `*CAMBER`/`*FEEDBACK`/`*STAGE_TARGET`/`*STAGE_CONTROL`/`*STAGE_CONSTRAINT`/`*LANE_LOAD IMPACT=` | 全无 | 各自契约类 + `solve_2d` 三开关 |

    **语义坑（都在内核源码核实过，不是猜的）**：`beamShearParameter` 有
    `if (nu<=0 || K<=0 || A<=0) return 0.0` → **NU 与 K 必须成对**，只给一侧**静默**
    退回 Euler-Bernoulli（H1 用「剪切分量占比」单独锚定这一条）；`distributedLoadEquivalent`
    对 BEAM 用**精确梯形** `L/20(7q1+3q2)`、`L²/60(3q1+2q2)`，且 `*ELEMENT_LOAD`
    是**逐单元一行**（不是区间共享两端值，H2/H12 都靠这点）；`tempProfileResultants`
    400 段数值积分，`B<=0||B>H → B=H`、`B<A` 报错；施工阶段每阶段从 `m.constraints`
    重建 → **`*STAGE_BOUNDARY` 是本阶段局部的**，临时支墩写基础 `*BOUNDARY`、落架用
    `*STAGE_UNBOUNDARY`（H6 专门锚定这半条，先用错写法拿到「落架后位移仍为 0」才改对的）；
    阶段里 `uniformTemp=0; elemTemps.clear()` → 顶层温度梯度**不进阶段**；`*STAGE_CREEP`
    只在阶段**不写 TIME** 时生效（写了 TIME 走 `creepCoefficientAt` 龄期曲线，H13 拦）；
    `laneImpactFactor` 的 `impact==1.0` 是「按竖弯基频自动取 1+μ」，其它值**直接用**（已是 1+μ）。

    **(b) 顺带修掉的两个缺陷（都不是本轮功能，是排查时撞上的）**
    1. **前处理侧真 bug（静默错结果）**：新契约用了 `dofs="1-2-3"` 表示三自由度全约束，
       实测两端固结梁的端部转角竟然不是 0 —— 内核 `detail::parseRange("1-2-3")` 只取
       **第一个** `-`，后半段交给 `std::stoi` → 解析成 `1..2`，**转角自由度静默丢失**。
       而前处理的 `_dof_set("1-2-3")` 理解成 `{1,2,3}`，两边口径不一致。这是全库范围的
       隐患：任何人写 `dofs="1-2-3"` 都以为固结、实际铰接。**实测旧写法（L=6 m、
       P=10 kN 跨中、两端固结）**：端部转角 **-1.758e-4 rad**（应为 0）、跨中挠度
       3.076e-4 m 而被正确固结应为 1.758e-4 m（**放大 1.75 倍**）、反力 **3125/6875**
       不再均分（应为 5000/5000）、固端弯矩 11250 而非 7500（**1.5 倍**）—— 全程
       **没有任何报错**。新增 `_dof_ranges()` 把自由度写法规范化成 `1-3`（排序 + 合并
       连号，对既有 `"1-2"`/`"2"`/`"1-3"` 逐字节不变），应用于 `*BOUNDARY`/
       `*STAGE_BOUNDARY`/`*STAGE_UNBOUNDARY`/`*STAGE_UNLOAD` 四处；修复后由 H0b 的
       `PL³/192EI`、端部转角 0、`R=P/2`、`M=PL/8` 四条经典闭式锁定。
    2. **内核侧可用性缺陷（不影响求解）**：`example_stage.exe` 的 `--feedback` /
       `--camber-iterate` / `--iterate` 三个模式只有中文控制台输出，没有任何机读文件，
       前处理拿不到迭代轨迹。新增三个 opt-in 机读文件（默认路径零变化）：
       `<stem>_feedback.txt`（`NODE/DOF/MEASURED/CURRENT/DERIVATIVE/CORRECTION`）、
       `<stem>_camber_iterated.txt`（`ITER` + `node dof camber final_displacement target`）、
       `<stem>_iterate.txt`（`ITER` / `CONTROL k scale` / `TARGET j value`）。
       `solve_2d()` 对应加 `camber_iterate`/`feedback`/`stage_iterate` 三参数（**三者互斥**，
       内核是 if/else 链，同时给直接 `ValueError`），并加三个 `_parse_*_txt` 解析器；
       `_stages.txt` 路径按模式切换，`Solve2DResult` 加三字段（未请求时为
       `{"status": "not_requested"}`）。

    **(c) 验证 79/79**（`cases/verify_2d_contract_gaps.py`，报告 `cases/CONTRACT2D_report.txt`）：

    | 段 | 内容 | 判据 | 结果 |
    |---|---|---|---|
    | H0 | 零污染（三模型 × 字节哈希 + 行数 + 新键扫描） | 改动前实测值硬编码 | `plain_beam` e84977d6/97 行、`two_span_lane` cf065ac0/166 行、`three_span_full` 79755c91/244 行，新键命中 `[]` |
    | H0b | 自由度写法（修静默丢转角） | `1-2-3` 必须等于 `1-3` + 四条经典闭式 | 展开表全对；`*BOUNDARY` 写 `1-3`；跨中挠度 **1.7578152e-4** vs `PL³/192EI`=1.7578125e-4；端部转角 **0**；`R=5000/5000`；`M=7500=PL/8` |
    | H1 | NU + K（Timoshenko） | `δ=PL³/48EI+PL/(4κGA)` | 不给时 EB 闭式 rel **2.0e-6**；给时 **1.5e-6**；剪切分量占比吻合到 1e-3 |
    | H2 | 梯形荷载 `q2` | `R_A=L(2q₁+q₂)/6`、`M中=L²(q₁+q₂)/16` | rel **5.5e-7** / **1.8e-7**；`q2=q` 与不写 q2 同解 **0** |
    | H3 | `*LANE_LOAD IMPACT=` | 表头 `impact_factor=` + 包络比 | 自动 1.278383；写 1.25 则恰为 1.25；包络弯矩比 0.977798 = 1.25/1.278383（1e-9） |
    | H4 | `*TEMP_PROFILE` 四工况 | 解析积分（不复用内核数值积分） | 固结 M **4.589961e4** vs 4.59e4（沿程极差 0）、N 310800=N；固结-铰 `1.5M_th` 且铰端 **1.5e-11**；简支 M=0（1.2e-9）且跨中 `κL²/8`（3.3e-3 / 3.3048e-3）；双端轴向约束 N=310800 |
    | H5 | `*CE` + `*CE_PARAMETER` | 罚函数误差量级 | 等式残差 1.0e-10（自由位移 2.5e-5）；1 mm 工况误差 3.9e-4；罚系数 1e15 时误差 3.9e-7（**小 1000 倍**） |
    | H6 | `*STAGE_UNBOUNDARY` 落架 | 落架后 = 悬臂 `wL⁴/8EI` | **0.2025005 vs 0.2025**（1e-5）；不解除时仍 0；并锚定 `*STAGE_BOUNDARY` 阶段局部性 |
    | H7 | `*STAGE_UNLOAD`（节点 / 单元两种写法） | 卸荷后位移回零 | 阶段1 -3.333e-3 → 阶段2 **0**，两种写法都回零 |
    | H8 | `*STAGE_CREEP`/`*STAGE_SHRINKAGE` | `1+χφ` 与 `εcs·L` | 位移比 **2.599999984** vs 2.6（1e-7）；收缩 8.0000e-4 = εcs·L（1e-9） |
    | H9 | `*STAGE_TEMP_PROFILE` | 与顶层同梯度静态解一致 | -8.124912110e-4 vs -8.124912100e-4（1e-7）；阶段不给梯度则忽略（0） |
    | H10 | `*ANALYSIS` 五个控制参数 | 不收敛时的行为分叉 | 带 TOL/MAXITER/STEPS 跑通；**THROW=ON → rc=1**；**THROW=OFF → rc=0 且写部分结果** |
    | H11 | `*CREEP_CURVE` 插值 | φ(50)=1.0 → 比 1.8 | **1.799999989**（1e-7） |
    | H12 | `*SELF_WEIGHT` 两种规则 | MASS 与 RHO 等价 + 单单元 `ρgA` | 两种写法挠度 **1.635004e-02 完全相同**（0）；RHO 规则 2.912351e-4 vs 闭式（1e-12） |
    | H13 | `validate_model()` 中文拦截（抽查） | 必须报错而不是静默 | NU/K 只给一侧、阶段 id 跳号 `[1,3]`、TIME+STAGE_CREEP 同给、`*TEMP_PROFILE` B<A 全部拦下 |
    | H14 | `*CAMBER` / `*STAGE_CONTROL`+`*STAGE_TARGET` / `*FEEDBACK` 三段端到端 | 解由迭代求得、无闭式解 → 三种替代锚点 | CAMBER 2 次迭代找到 **-0.022916 m**、成桥总位移 **4.6e-15**（命中 target=0）；STAGE_CONTROL 收敛到**先算的 x=1.2**（1.8e-6）、目标终值 rel 1.5e-6；FEEDBACK 修正量 **-1.111110937** = (实测−当前)/灵敏度（1e-9）、灵敏度 = d₁（1e-5）；三模式同请求被拦 |

    **零污染证据（改动全部落地后复跑）**：`recompute --case 2d` → **12/12**（worst_rel=0）、
    `verify_capability_matrix` → **362/362**、`verify_2d_export_import` → **268/268**、
    `verify_validate_2d` → **83/83**、`verify_prestress_loss_2d` → **308/308**、
    `verify_solve_2d` **20/20**、`verify_bridge` **6/6**、`verify_rc_tendon` **24/24**、
    `verify_rc_prestress_lane` **31/31**。

    **口径与边界（报告头 8 条 + 本条补充，如实登记）**：
    1. 本脚本只验「前处理能把参数写出去、内核按该语义算」；每项都有闭式解、退化极限
       或与另一条已锁定路径的等价关系作锚点，**不接受「跑通就算」**。
    2. **H0 的三份哈希是改动前实测**。任何一行注释改动都会让它失败 —— 本轮就抓到过一次
       （改了 `! 单元分布荷载…` 注释 → `two_span_lane` 变成 `d36050d0…`），已回退。
       这条本身就是「默认逐字节不变」守卫在起作用的证据。
    3. H1 的 Timoshenko 闭式成立条件是节点集中力、等宽截面、κ 与 G 沿程常数（κ=5/6 矩形）。
    4. H4 的 N/M 由**解析积分**给出，不复用内核的 400 段数值积分，否则等于自己验自己。
    5. H6 的「落架后 = 悬臂」成立是因为内核每阶段按当前约束集与累计荷载**整体重解**
       （线性问题路径无关）；**非线性下不成立**。
    6. H8/H11 的 `1+χφ` 只对**静定、轴力不重分配**的梁成立；连续梁里徐变会重分配内力，
       比值不再恰为 `1+χφ`。
    7. **本轮不改内核力学**：TENDON 之外的装配、求解、结果格式逐位未动；
       `example_stage.exe` 只新增三个 opt-in 模式的机读文件。`.result` 只打印约 8 位
       有效数字，故 H1/H2/H4 的判据放宽到 1e-5~1e-7 并在判据名里注明。
    8. `*CE` 是**罚函数**实现，固有误差约 1e-4 相对量级，达不到 1e-9；H5 因此改成
       「误差 < 1e-3·自由位移」+「罚系数 1e15 时误差至少小 50 倍」（后者才是
       `*CE_PARAMETER` 真正生效的直接证据）。
    9. 不宣称 FEM≡Midas、不宣称这些段与任何商业软件逐值等价、不升 Y/P/N。

58. **【输入侧补完 + 输出侧对账：P0~P3 全量落地，2D 110/110、3D 50/50、产物对账 5/5】**
    承接第 57 条的「2D 契约 15 类全通」与实际核实结论「**没有完全匹配**」。本轮按
    P0→P3 逐项收口，并把「输出侧」从文档里的一句话变成**机器可校验**的表。
    **全程不改 FEM-Eigen 内核力学、不写新 `.dat` 语法、不动 12 格冻结哈希、不升 Y/P/N**，
    全部 opt-in 且默认 `.dat` 逐字节不变。

    **(a) P0 — 2D `*INFLUENCE`（前处理此前无源头，内核解析器早已存在）**
    `InfluenceDef(id, kind, node/dof 或 elem/component/end)`，四类目标
    `DISP`/`REACTION`/`FORCE`/`STRESS`；`solve_2d` 按车道读
    `_influence_lane<id>.txt`（复用 `vehicle_load_2d.parse_influence_file`）进
    `res.influence`。H15 九条判据，锚点全是闭式：

    | 判据 | 锚点 | 实测 |
    |---|---|---|
    | 左支座反力影响线 | `-(1-x/L)`（含符号） | max\|Δ\|=**3.33e-13**，η(L/2)=−0.5 |
    | 右支座反力影响线 | `-x/L` | η(L/2)=−0.5 |
    | 跨中位移影响线 | `x(3L²-4x²)/48EI` | rel **1.56e-06**（位移量级仅 7e-8 m，受线性求解器精度限制） |
    | 截面 x0 弯矩影响线 | 三角形，峰 `-x0(L-x0)/L` | rel **2.50e-12**，峰 −1.333333 |
    | 加载点被约束 | η=0（不经结构，**不是 bug**） | η(0)=0、η(L)=0 |

    **两条必记语义**：单位荷载是 `+1.0` 沿车道 `DIR` 的 dof，配合「向下为负」的业务
    约定等价于**向上的单位荷载**（故反力取负、位移取正）；η 是**相对基准态的增量**
    （`evaluateInfluenceResponse − baseValue`），不是绝对值。**必须有 `*LANE_LOAD`**，
    s 坐标与加载点都来自车道节点。

    **(b) P1 — 3D `*LANE_SURFACE_3D`（车行道面）**
    `LaneSurface3D(x_nodes, y_nodes, q, p, dof=3, reduction, lane_count, impact, code)`。
    `validate_model_3d` 增加**网格完整性预检**：按内核同容差
    `1e-6·max(1,坐标跨度)` 逐交点查 `(nodes[xn].x, nodes[yn].y)` 处是否真有节点，
    报「x_node=… y_node=… 处最近节点相距 … m」；`REDUCTION<=0` 直接拦
    （**为 0 会把整条车道荷载静默清零**）。K1~K4：单横线退化 rel **9.85e-07**、
    三线横向对称 `max_rel=0.00e+00`（逐位相等）、缺格被拦、四类拦截全过。

    **(c) P2 — 2D 顶层 `*CREEP` / `*SHRINKAGE`（不带施工阶段时的唯一可达路径）**
    内核 `readModel2D` 末尾调 `processTimeEffects(m, nullptr, 0)` → `now=0` →
    `useAge=false` → 直接用 `*CREEP` 给的 φ 一次性按 `E ← E0/(1+χφ)` 折减；
    `*SHRINKAGE ECS=` 走 `uniformTempEquivalent(E, A, 1, -ecs)`。H16 九条：
    位移比 **1.799999964** vs 闭式 1.8（rel 1e-7）、收缩端部 `-1.2e-3`（rel 1e-9）、
    ALL 与显式单元列表逐值相同、四类拦截。

    **(d) P2 — 3D 材料非线性 5 键（`MATKIND/MATFY/MATFT/MATNFY/MATNFZ`，此前完全不可达）**
    只在 `BEAM` 且 `matKind∈{STEEL,CONCRETE}` 时构造矩形等效纤维截面
    （**Gauss-Legendre 网格**，中点离散会给 Iz 带来 1.6% 误差），弹性段与 `Kl12` 的
    EA/EIy/EIz **逐位一致**（rel<1e-12）。K5：屈服后位移 **1.1074** 倍、
    CONCRETE 未开裂逐位一致、五类拦截。
    **硬坑（已在前处理侧强制告警）**：3D 纤维截面**没有钢筋纤维**，CONCRETE 一旦受拉
    开裂 → 切线刚度奇异。实测硬截面报「三维求解：矩阵分解失败」非零退出；软截面给出
    溢出值 `dz≈2.83e147`、`du=inf`，而 `.nlstage.txt` 里**仍写 `CONVERGED=1`**
    （残差 `RESLAST=1.9e7` 对 `TOLF=1e-6`）。判据因此改成「不得静默给出弹性量级结果」。

    **(e) P3 — 影响面消费侧 `influence_surface_3d` + `solver_3d` 第 6 键**
    `parse_surface_csv`（表头固定 `x_node,y_node,eta`，**inf/nan 跳过并计数**，全无效抛错）、
    `surface_envelope`（逐 x 取横向 max/min，与内核 `envelope3DFromSurface` 同口径）。
    K6 九项：21 格点、7 行、极值 `max_x=14`、单线极值 = `L³/48EI`、
    **多目标 `overwritten=True`**（内核每个 `*INFLUENCE_3D` 都写同一个 `_surface.csv`，
    只留最后一个，不冒充拿到全部）。

    **(f) 本轮新增（由输出侧枚举反推出的三个真缺口 + 一张对账表）**

    | # | 缺口 | 性质 | 处置与锚点 |
    |---|---|---|---|
    | 1 | `example_stage.exe --backward`（**倒拆法**） | 内核具备、前处理**零入口** | `solve_2d(backward_stages=True)` → 读 `_stages_backward.txt`。H17 九条 |
    | 2 | `<stem>_camber.txt`（预拱度**一次解** + 安装标高） | 内核**无条件写**、前处理从不读 | `_parse_plain_camber_txt` → `res.camber_auto`。H18 六条 |
    | 3 | `<stem>.shear3d.txt`（Timoshenko 剪切参数） | 只有算例脚本私有函数读，主链看不到 | 新模块 `shear3d_detail_3d.py` + 注册表第 7 键。K7 十条 |

    **倒拆法三条必读口径**（H17 锚点全部由此推出）：
    1. **成桥态在 `stages[0]`，不是 `[-1]`**。倒拆按阶段号**递减**写盘（实测
       `order=[3,2,1]`、`final_stage=3`）。取错位置拿到的是全拆状态，后期激活单元
       在内力表里**直接缺键**（实测缺 `[(4,'i'),(4,'j'),(5,'i'),(5,'j'),(6,'i'),(6,'j')]`）
       → 下游 KeyError，**不是静默 0**。
    2. 内核自己的定义式就是锚点：`forwardBackwardStageResidual` =
       `forward.back() − backward.front()`，即「倒拆第一行就是成桥态」。对纯恒载、线性、
       无束无时变的模型，倒拆与正装装配出的是同一串方程组（只是写盘顺序反过来），
       故**按 stage 号对齐后逐阶段内力完全相同**（实测 `max rel=0.000e+00`）。
    3. **倒拆不施加预应力、不计时变与温度**：`buildActiveModel` 里显式
       `prestresses.clear()` / `creepSpecs.clear()` / `shrinkageSpecs.clear()` /
       `tempProfiles.clear()`，而正装逐阶段带 `st.prestresses`。带束模型的两种结果
       **必然不同**，那是真实力学差、不是 bug，**不许相加、不许互相冒充**。
    4. `--backward` 挂在 `if(feedback)/camber-iterate/iterate` 之后的**最后一个 else**，
       同一命令行同时给会被**静默忽略** → 前处理提前拦（`feedback` 不在此列：它是求解后
       再单跑一次的「查询」，不共用主调用命令行）。

    **(g) 输出侧对账：`cases/verify_output_parity.py`（5/5）**
    把内核 **27 个**机读产物与解析器做成机器可校验的表。三条不能糊的口径：
    产物清单每次重新扫内核 `*.{cpp,hpp}` 的字符串面量（**表格过期即 FAIL**）；
    「有解析器」必须可验证（模块文件存在 + 模块源码里真的出现该产物名 + 入口可调用）；
    状态四分 `pipeline`/`module`/`redundant`/`gap`，**`redundant` 必须写 `covered_by`
    且覆盖者自己也被读**。当前分布：**pipeline 22、module 3、redundant 2、gap 0**。

    两个 `redundant` 都不是遁词，各自写明覆盖关系：`_stage_envelope.txt`
    （`example_stage_envelope.exe` 前处理从未调用，同量由 `solve_2d._stage_envelope`
    从 `_stages.txt` 逐阶段 min/max 得到）、`_live_envelope.csv`
    （`example_3d_beam_live.exe` 从未调用，3D 梁活载包络由 `_summary.txt` 的
    live beam envelope 段经 `parse_summary` 进 `res.live_beam`）。
    三个 `module` 如实登记「模块在、主链未接线」：`_stability.txt`（本轮补了文件级入口
    `stability_3d.parse_stability_file`）、`_stage_stability.txt`、`.curvature.txt`。

    **(h) 零污染证据（全部改动落地后复跑）**
    `recompute --case 2d` → **12/12**（worst_rel=0、1m29s）；
    `verify_2d_contract_gaps` → **110/110**（H0~H18）、`verify_3d_contract_gaps` → **50/50**
    （K0~K7）、`verify_output_parity` → **5/5**；
    `verify_capability_matrix` **362/362**、`verify_2d_export_import` **268/268**、
    `verify_validate_2d` **83/83**、`verify_solve_2d` **20/20**、`verify_solver_3d` **71/71**、
    `verify_validate_3d` **19/19**、`verify_grillage_3d` **13/13**、`verify_arch_3d` **26/26**、
    `verify_truss_3d` **24/24**、`verify_combo_system` **120/120**、
    `verify_report_3d` **149/149**、`verify_report_2d` **150/150**、
    `verify_model_doc` **56/56**、`verify_modal_2d` **111/111**、`verify_newton_2d` **251/251**。

    **两条守卫因注册表扩容而同步更新（不是放宽，是改判据形态）**：
    `verify_solver_3d` 的「恰好 5 键」改为「7 键显式集合」；`verify_combo_system` 的
    「恰好 5 键」改为「前 5 键一个不少 + 第 6/7 键只能是那两个独立产物键」。
    `solver_3d._fallback_hints()` 补齐第 6/7 键 —— 少一个键，用户在模块导入失败时
    会看到「未知内核键」而不是「请先编译」，降级提示就白写了。

    **边界**：本轮**仍未**覆盖「3D 段内键位级对账」「专用读入器（`cable_solver` /
    `discrete_solver`）的输入契约」「建模层能力矩阵」三面；`module` 状态的三项
    缺的是**接线点**（计算书章节 / 界面出口），不是解析能力，不因此升格为已打通。
    不宣称 FEM≡Midas。

59. **【3D 段内键位级对账：补齐 `*CABLE_BRIDGE` 28 个键 + `*STABILITY_LOAD`；稳定产物接线进报告，45/45】**
    承接第 58 条末尾如实登记的三面之一「3D 段内键位级对账」。上一轮的 3D 契约
    守卫只做到**段级**（`*LANE_SURFACE_3D` / 材料非线性 5 键），段内的其它键
    是人工看的 —— 一看就露了：`*CABLE_BRIDGE` 的 39 个键里，前处理只写了 11 个。

    **(a) 缺口是怎么暴露的**
    不是靠读代码发现的，是靠读**算例脚本**发现的：`ansys_bridge_limit_point.py`
    里有一段 `STAB_KEYS = "STABILITY=1 STABASIS=COMPLETION …"`，被
    `lines.extend(STAB_KEYS.split("\n"))` 手拼进 `.dat`。需要手拼文本行才能表达
    的键，就是契约缺的键。同一手法还有 `ansys_stage_stability.py`（STAGE 基底）
    与 `verify_combo_kernel_find.py`（COOP_FIND）。

    **(b) 补的键（28 个，全部"有值才写"，默认 `.dat` 逐字节不变）**

    | 组 | 键 | 内核消费点 |
    |---|---|---|
    | 迭代 | `MAXLENITER` | **只** MODE=TENSION（`co.maxIter`） |
    | 索力下界 | `MINABS` | 最小能量 `minTension` / 优化 `tMin` |
    | 灵敏度 | `SENSITIVITY` | **只** MODE=COMPLETION |
    | 优化 | `OPTIMIZE` `OPTOBJ` `OPTBALANCE` `TMAX` | 三种 MODE 之前先定 T\\*，再交 TENSION/COMPLETION |
    | 体系守卫 | `SYSGUARD` `SYSDECKMIN` `SYSDECKMAX` `SYSADJMAX` | 三条判据 + 诊断开关 |
    | 协作找形 | `COOP_FIND` `COOP_FIND_MAX` | 仅 `SYSTEM=COOP` |
    | 稳定路径 | `STABILITY` `STABASIS` `PATHMETHOD` `CTRLNODE` `CTRLDOF` `CTRLTARGET` `DS0` `DSMIN` `DSMAX` `PSI` `MAXPATHSTEP` `STABITER` `STABTOL` `STRAIN` `STAGEID` | 三种基底各走不同入口 |

    外加新段契约 `*STABILITY_LOAD`（增量参考荷载，**不进 `model.loads`**）。

    **(c) 一条差点写反的口径：三种 `STABASIS` 的参考荷载来源不同**
    我最初假定「`*STABILITY_LOAD` 是三条路径共用的增量荷载，REFERENCE 缺了就
    报 `zero_incremental_load`」，实测是错的：

    | 基底 | 入口 | 参考荷载来自 | 缺了报什么 | 产物 |
    |---|---|---|---|---|
    | `REFERENCE`（默认） | `runStabilityMode` | **顶层 `*CLOAD`**（`m.loads`） | `zero_reference_load` | `_stability.txt` |
    | `COMPLETION` | 主链 + `formatCompletionStabilitySection` | `*STABILITY_LOAD` | `zero_incremental_load` | 主结果 `[END]` 前 |
    | `STAGE` | `runStageStabilityMode` | `*STABILITY_LOAD` | `zero_incremental_load` | `_stage_stability.txt` |

    结论：REFERENCE 下写 `*STABILITY_LOAD` 是**静默无效**（前处理已拦），
    COMPLETION/STAGE 下不给则 λ 全空。三条都是"文件有产物、里面没数"。

    **(d) 另外三条"只在某个 MODE 生效"的键（都做成预检拦截）**
    - `MAXLENITER` 只对 `MODE=TENSION`；写进 COMPLETION 会被忽略（COMPLETION 用 `MAXITER`）。
    - `SENSITIVITY` 只对 `MODE=COMPLETION`（`CompletionStateOptions3D`）。
    - `OPTIMIZE=1` 在 `MODE=STATIC` 下无效：优化产出的是**目标索力 T\\***，
      STATIC 按 `*CABLE` 的 L0 直接算，`[OPT]` 段照写、结果不变。

    **(e) 守卫 `cases/verify_3d_key_parity.py`（45/45；C0~C8 属第一批，C9 属 (i)）**
    补的是「段内键位」这一层，做法与 2D 契约守卫不同：**键清单从内核源码现扫**，
    不维护静态表。扫描面 = `readModel3D`（fem_3d.hpp）+ `readCfg`（cable_solver.cpp），
    共 21 段 / 约 200 个键位；映射表必须**恰好覆盖**，多一个少一个都 FAIL。
    段归属用「先定位全部段头、再按位置切块」，不用"往前找最近段头"——后者在
    `if/else if` 链里会被同一行的多个段头弄错（实测把 `*R` 的 27 键归到空段名）。

    | 判据 | 内容 |
    |---|---|
    | C0 | 现扫出 18 段、`*CABLE_BRIDGE` 39 键、`*R` 27 键、`*PRESTRESS_LOSS` 33 键 |
    | C1 | 内核每个键都在映射表里，且映射表没有内核不认的键（双向） |
    | C2 | 声明可触达的键：字段真在类上 **且** `model_spec_3d.py` 源码里真有该字面量 |
    | C3 | 裸 `CableBridge3D` 一个 opt-in 键都不写、不写 `*STABILITY_LOAD` |
    | C4 | 14 条预检拦截，**每条都验两道**：构造器 raise + `validate_model_3d` 的 errors |
    | C5 | REFERENCE 真跑：字段版 vs 手拼版 **逐字节相同**，49 点，λ=3.100847 |
    | C6 | STAGE 真跑：同上，41 点，λ=2.301021，`[STAGES]` 证明取的是第 2 阶段 |
    | C7 | COMPLETION：归档 `.dat` 的 3 行 14 键改写成「一键一行 + `fmt()`」，`[STABILITY]` 段 **246 点逐字节相同**，λ=4.553068 |
    | C8 | 优化键真跑生效：`TMAXSRC=USER`、`TMIN=50000`（=MINABS）、`OBJECTIVE=MINENERGY`、`SYSCHECK_LIMITS` 出现 |
    | C9 | **稳定产物进报告主链**：输入能触达 → 产物有解析 → 报告出章（见 (i)） |

    **(f) C4 为什么必须验两道**
    界面是在**已存在的对象上改字段**，不会重建对象、
    也就不会重跑 pydantic validator。只挂 validator 的话，用户在界面上把
    `SENSITIVITY` 写成错值，要等到内核深处才抛异常。所以
    `validate_model_3d` 里也把 `_validate_cable_optin` 走一遍、转成 errors 条目。

    **(g) 零污染**
    默认 `.dat` 逐字节不变：用 HEAD 版与当前版 `model_spec_3d` 对同一模型
    （梁格 + `*CABLE_BRIDGE`/`*CABLE`/`*SUSP_BRIDGE` 全段）各生成一次，
    `to_dat()` 输出 **完全相同**。
    回归：`verify_3d_contract_gaps` 50/50、`verify_validate_3d` 19/19、
    `verify_solver_3d` 71/71、`verify_combo_system` 120/120、`verify_grillage_3d` 13/13、
    `verify_arch_3d` 26/26、`verify_truss_3d` 24/24、`verify_report_3d` 149/149、
    `verify_model_doc` 56/56、`verify_2d_export_import` 268/268。

    **(h) 顺带发现一处既有归档漂移（不是本轮改动引起）**
    `recompute --case CB3D05` 报 `MISMATCH`（`old=9001 new=111`）与
    `smoke_report.txt LEN_DIFF 31→24`。**把 `model_spec_3d.py` 退回 HEAD 版重跑，
    同样 FAIL** —— 与本轮键位契约无关。根因是提交 `2584445 全量切换紧凑分块编号`
    之后，CB3D05 的归档 `.dat` / `_cable.txt` 没有跟着重刷：归档里索单元从 9001 起、
    当前建造器从 111 起，节点编号整体平移。
    处置：本轮**不动**归档（重刷要先确认新编号下的结果仍与报告口径一致，是独立一件事），
    如实登记在此，避免下次把它误判成本轮回归。

    **(i) 第二批：稳定产物接线进报告主链（`module` → `pipeline`）**
    (a)~(h) 只解决了**输入侧**：参数能写进 `.dat`、内核也真按它算。但产物侧
    还差最后一段 —— 内核写出 `_stability.txt` 之后没人读，报告里没有章。
    这正是第 58 条留的 3 个 `module` 状态里的 2 个。补法：

    | 层 | 改动 | 作用 |
    |---|---|---|
    | 解析 | `stability_3d.parse_stability_text(text)` | 从 `parse_stability_file` 抽出：报告层手里已有文本时不必落盘再读 |
    | 解析 | `stability_3d.stability_report_table(res)` | **表结构与数值口径一处定义**，调用方不再各自拼表头（`步/λ/CTRL/残差/迭代/ds/PIVOT/收敛`） |
    | 接线 | `fem_eigen_cable.solve_cable_bridge` 末尾写 `res["stability"]` | **按 `STABASIS` 定文件名优先级**，不按"谁先存在" |
    | 容器 | `result_3d.SolveResult.stability` + `solver_3d._adapt_cable` | 进结果容器才能被报告层看见 |
    | 报告 | `report_3d.build_document` 新增「极值点稳定路径」章 | 无平衡点时只出 note 不出空表 |

    **文件名为什么必须按 BASIS 取、不能"先到先得"**：同一目录里可能同时留着
    上一次 `REFERENCE` 的 `_stability.txt` 与这一次 `STAGE` 的
    `_stage_stability.txt`。先到先得会把上一次的 λ 路径当这一次的量报出去 ——
    数字有形、来源是错的，比缺章更坏。所以 `_read_stability(out, stem, basis)`
    在 `basis == "STAGE"` 时先读 `_stage_stability.txt`，其余先读 `_stability.txt`。
    C9 直接验这件事：两文件同时存在时，`basis` 一反，`source_file` 就跟着反。

    `_stage_stability.txt` 的 parser 从 `ansys_stage_stability.parse_fem_stability`
    改成 `stability_3d.parse_stability_text`（主链真正读它的那条），原入口降为
    `alt_parser`，说明里写明：`[STAGES]` 中间态段**只有它能读**，那一条仍停在
    `module` 侧，没跟着升格。

    **`verify_output_parity.py` 两处口径加严**（状态数字跟着变）：
    - 新增可选字段 `reader="mod.entry"`（**接线点证据**）：写了就必须能验
      —— 模块在 + 有 `def` + 可调用 + 源码里出现该产物名（证明它读的确实是这个文件）。
    - 新增可选字段 `alt_parser`：同产物的第二解析入口，同样要能验。
    - 结果：27 产物 / **7 判据全绿**，状态分布 `pipeline=24、module=1、redundant=2`
      （上一轮 22/3/2，剩的 `module` 是 `.curvature.txt`）。reader 覆盖 `2/24`，
      **如实写进判据明细**，不拿"大部分都有"冒充"已验证"。

    C9 五条全过：产物原文能被读到（49 点）；`basis` 反则文件名反；有产物时报告出
    「极值点稳定路径」章；表 49 行 8 列含 λ/CTRL/PIVOT；**无产物时不出章**（默认零污染）。

    **(j) 行尾复核纪律（本轮差点踩）**
    改完立即 `git diff --numstat` 对 `git diff --ignore-cr-at-eol --numstat`。
    本轮 6 个改动文件全是 **LF**（逐个 `b'\r\n' in bytes` 验过），没有整篇假 diff。
    **不要假定全仓统一行尾**：`bridge_spec.py` 在仓库里就是 CRLF。

    **边界**：本轮补的是 `*CABLE_BRIDGE` 段、`*STABILITY_LOAD` 段，以及
    `_stability.txt` / `_stage_stability.txt` 两个产物的接线（`module` → `pipeline`）。
    **未**覆盖「专用读入器（`cable_solver` / `discrete_solver`）的完整输入契约」、
    「建模层能力矩阵」两面；`.curvature.txt` 的接线点（计算书章节 / 界面出口）仍未做；
    `[STAGES]` 中间态段的独立解析入口仍停在 `module`。不宣称 FEM≡Midas。

60. **【数值契约之外的一层：算例脚本与复算工具被「紧凑重编号」打断的三处硬编码】**
    第 59 条收的是「输入契约 / 产物接线」。这一轮把探针转向**回归工具本身**，
    一按下就弹出一个 `RUN_FAILED`，顺着挖出 5 个真实缺陷 —— 全都不是内核问题，
    而是**脚本层写死了节点号 / 单元号 / 临时构建目录**，在提交
    `2584445 全量切换紧凑分块编号` 之后悄悄失效。

    **(a) 复算工具：注册表说能单例复算，13/26 个驱动根本不认 `--case`**
    `recompute --case CB3D21` 永远拿到 `RUN_FAILED (exit=2)`。exit=2 其实是
    argparse 的 "unrecognized arguments"，**和数值回归长得一模一样**，
    最容易被人当成"内核变了"去查（我就查错过一次，见 (c)）。
    修法（`cases/recompute.py`）：
    - 启动时静态审计驱动 CLI（扫源码是否含 `--case`），打印
      「14 个支持 / 12 个只能整脚本跑」；
    - 不支持的走**整脚本模式**：跑一次驱动（它会写自己那一组算例），
      只比对点名的算例；
    - 快照/恢复必须覆盖**同组全部目录**，不能只覆盖被点名的那一个 ——
      否则「复算 A」会顺手把 B 的归档刷成当前结果；
    - 恢复后删掉本次新产出的直系文件（只删快照里没有的那些），不留残留。
    - 报告里每个算例记 `run_mode = per_case | whole_script`。

    **(b) 三处写死的编号（同一个坑，三个位置）**

    | 位置 | 写死的东西 | 重编号后 | 症状 |
    |---|---|---|---|
    | `ansys_bridge_completion.CTRL_NODE` | `1016` | 桥面节点变 `16` | `safeDof(1016)=-1` → Finc 全零 → `ERROR=zero_incremental_load` |
    | `ansys_bridge_completion.fem_dat` | `*DO I 9006 9008` | 那三根索变 `66~68` | 块不匹配 → 三根索**丢掉显式 L0** → 成桥态 u0 从 −9.93 mm 偏到 −14.91 mm |
    | `ansys_bridge_limit_point.CTRL_NODE` | `2009` | 左塔顶变 `49` | 同上 `zero_incremental_load`；外壳只看 returncode 就报"不收敛" |

    外加两处：`run_cases_limit_point.py` 写死 `_c_build/cable_solver.exe`、
    `run_cases_stage_state.py` 写死 `_d_build/cable_solver.exe` —— 临时构建目录
    早被清掉，脚本在 `subprocess` 处抛 `FileNotFoundError`。改用
    `ENV.fem_exe("cable_solver.exe")`（跨机解析）。

    修法：**控制点按坐标反查，不按节点号**
    - CB3D21：`ctrl_node(model)` = x 最接近 `CTRL_X=67.3333333` 的桥面节点（y=z=0）；
    - CB3D22：`ctrl_node(model)` = z 最高节点里 x 最小者（左塔顶）；
    - 索 L0 展开：不再认块号，改成「块内 id **全部**落在 `l0` 里就展开」，
      并把 `*EN,I,<expr>,<expr>` 的 `I` / `I±k` 表达式求值（`_do_en_expr`）；
    - 改写逻辑抽成公共函数 `ansys_bridge_completion.dat_with_l0_and_stability()`，
      两个算例共用 —— 先前各写一份，于是同一个坑在两边各埋一次。

    **(c) 一处必须收回的旧结论**
    第 59 条曾把 CB3D22 记成「对迭代极敏感，重编译后手拼版同样失败，不是契约问题」。
    **这个结论是错的**：rc=2 是 argparse 不认 `--case`，真正跑不出来是因为
    控制点 `2009` 不存在 → `zero_incremental_load`。改成按坐标定位后，
    同一个 exe、同一份 ANSYS 许可，CB3D22 直接 `all 20 checks passed`
    （λmax FEM=1.62494051 vs ANSYS=1.62274808，与原冻结值同位）。

    **(d) 修复后实测（不是"应该能跑"，是跑过）**

    | 算例 | 判据 | 关键数值 | 与原冻结值 |
    |---|---|---|---|
    | CB3D21 | `RESULT: ALL CHECKS PASSED` | `NPOINT=246`、`CTRL0=-0.00993250616197`、`LAMBDA_FINAL=4.55306751`、vs ANSYS `|d|=1.736e-06 m` | **逐位相同** |
    | CB3D22 | `all 20 checks passed` | `NPOINT=553`、λmax 1.62494051、上升段 125 点 worst\|dλ\|=5.493e-03、下降段 427 点 mean=3.273e-03 | **同位** |

    两例的 FEM 侧都先用「生成的 .dat 直接喂 `cable_solver.exe`」单独验过
    （CB3D21 `NPOINT=246`、CB3D22 `NPOINT=553`），确认不是外壳碰巧绿。

    **(e) 本轮**没有**做的事（说清楚，不冒充已收口）**
    5 个算例的**归档**仍是分块编号（`CB3D05 / CB3D11 / CB3D12 / CB3D21 / CB3D22`），
    因为重刷归档会连带动 `cases/.regression/golden.csv` 的 sha256 与
    `*_calcbook.html`（合流器逐字搬运 + 报告 SHA 两道判据）。本轮只修脚本，
    **不动冻结基线**：`git checkout` 把两个算例目录原样还原，
    `verify_calcbook` 仍 238/238。
    重刷步骤（下次做，按此顺序即可）：
    1. 跑驱动（`run_cases_completion.py` / `run_cases_limit_point.py` /
       `run_cases_susp.py` / `run_cable_solver_smoke.py`）；
    2. `cases/merge_calcbook.py --case <短码>` 重生成计算书；
    3. 更新 `golden.csv` 该行 sha256 与产物计数，再跑 `recompute --case <短码>`
       确认 `PASS`（此时归档与当前建造器同编号，数值比对才真正可比）。
    在此之前，这 5 个算例的 `recompute` 报 `MISMATCH` 是**已知归档漂移**，
    不是数值回归 —— 判据是「拿归档 `.dat` 重跑，产物与归档逐字节一致
    （只差 `elapsed_ms`）」，CB3D11 已实测过这条。
    **→ 2026-12-11 已按上面四步做完，见第 61 条**（用户授权动基线）。

    **(f) 零污染 / 回归**
    - 默认 `.dat` 不受影响：`dat_with_l0_and_stability()` 只在算例脚本里被调用，
      `model_spec_3d.to_dat()` 一行未改；`verify_completion_stability_3d` 100/100、
      `verify_stability_3d` 30/30、`verify_3d_key_parity` 45/45、
      `verify_output_parity` 7/7、`verify_calcbook` 238/238、2D 复算 12/12。
    - 两个算例目录已 `git checkout` 还原，`git status` 只剩 6 个源码/脚本文件。

61. **【动冻结基线：5 个算例归档按当前建造器重刷 + golden 定向刷新 + 三处「脚本不产出」的归档内容回填】**
    第 60 条 (e) 把「5 个算例归档仍是分块编号」登记为已知漂移。用户 2026-12-11
    授权「可以动基线」，本轮一次做完：跑驱动 → 刷 golden → 重生成计算书 →
    `recompute` 验 PASS。过程中又挖出 4 个**只在重刷时才暴露**的缺陷，一并修。

    **(a) 重刷前后：只差编号，判定与数值逐位不变**

    | 算例 | 驱动 | 判据 | 关键数值（重刷后 = 重刷前） |
    |---|---|---|---|
    | CB3D05 | `run_cable_solver_smoke.py` | PASS | cables=48 iterations=6 closure_err=1.422e-09 |
    | CB3D11 | `run_cases_susp.py` | PASS | 位移 243 项相对 6.145e-04、索力 37 项相对 7.129e-06 |
    | CB3D12 | `run_cases_susp.py` | PASS | 位移 237 项相对 1.013e-03、索力 37 项 |
    | CB3D21 | `run_cases_completion.py` | `RESULT: ALL CHECKS PASSED` | NPOINT=246、CTRL0=-0.00993250616197、LAMBDA_FINAL=4.55306751 |
    | CB3D22 | `run_cases_limit_point.py` | `all 45 checks passed` | λmax FEM 1.62494051 / ANSYS 1.62274808、d-λ=0.001349 |

    `.dat` / `.inp` / `*_cable.txt` / `*.model.json` 的 diff 全部是编号
    （1001→1、2009→49、9006→68 之类）。`*.model.json` 另有一批**新默认字段**
    （`spectrum_cases` / `element_temperatures` / `shear3d` / `ces` / `tendons` /
    `plate_cases` / `k0_creep_*`）—— 这是 `ModelSpec3D` 后续新增字段的序列化，
    节点/单元/荷载/边界计数逐项相同。

    **(b) 三处归档内容「脚本不产出」—— 一重跑就丢**

    这是本轮最该记住的一条。归档报告里有人手追加的口径注记，而写报告的
    脚本里没有这段 —— 重刷归档 = 注记静默消失。

    | 位置 | 注记内容 | 丢了会怎样 |
    |---|---|---|
    | `CB3D05/smoke_report.txt` | 「本例是内核自洽判据，不是商业软件对标」 | C 档 PASS 被读成「已通过商业软件校核」 |
    | `CB3D21/*_compare_report.txt` | 「λ 不是 JTG 稳定安全系数」「B3 由 P 推 Y 的边界」 | completion_state 的 λ 被当规范安全系数 |
    | `CB3D15/...report.txt` | 同上（本轮未重刷） | 下次重刷会丢；已回填脚本，见 (i) |

    修法不是「重跑完再手工补一遍」—— 那样下一个重跑的人还会丢。改成把注记
    写进**报告生成代码**：`run_cable_solver_smoke.py` / `run_cases_completion.py` /
    `run_cases_limit_point.py` 各追加一段固定文本。CB3D05 重跑后报告与归档
    **逐字节相同**（`git diff` 无输出），证明回填正确。

    **(c) `cases/refresh_golden.py`：定向刷新，且不伪造冻结时间**

    `run_all.py freeze` 是全量重建，会给全部 46 行盖当前时间戳 —— 只动 5 个
    算例也会让整表 43 行全红。新工具只替换点名的行：

    - 复用 `run_all` 的 `sha256` / `judge_report` / `verdict_line` /
      `artifact_counts`，不另写一份判定；
    - **内容字段无变化时不动 `frozen_at`**（CB3D05 报告逐字节未变 → 该行一字不改）；
    - 任一报告非 PASS 则整体不写盘（冻结基线不许留 FAIL 行）。

    另一个坑：`golden.csv` 的行尾是历史脏数据 —— 实测同时存在 `\r\r\r\n`
    与 `\r\n` 两种（早年文本模式多次转换的残留）。用 `csv.DictWriter` 重写会
    把全表规整成一种行尾，43 行假 diff。所以工具改成**按 `\n` 切段、每段
    保留自己的原行尾字节**，只换命中段的内容。实测 diff 从 43 行降到 4 行。

    **(d) `verdict_line` 被注记抢位**

    原实现从后往前找「含`判定`/`RESULT`/`通过`」的行。加了注记之后，
    CB3D21 的 verdict_line 从 `RESULT: ALL CHECKS PASSED` 退化成注记末句
    「判定与数值口径逐位不变：以上方 [PASS] 行与 RESULT 行为准」。
    改成**先认行首标记、再退回包含匹配**（`VERDICT_HEAD_MARKERS` /
    `VERDICT_ANY_MARKERS`）。对全部 45 份报告做新旧对照：只有 2 处变化，
    且都是改进 —— CB3D21 恢复真判定行，CB3D22 从空串变成
    `判据: 45 checks, 0 failed`。

    **(e) 计算书首页把 8 份 PASS 画成红字 UNKNOWN**

    `merge_calcbook.parse_report` 只认 `总判定: PASS` / `RESULT: PASS` 两种形态，
    而归档里另有 `RESULT: ALL CHECKS PASSED`、`<CASE> CASE PASSED`、
    `判据: N checks, 0 failed`、`结论: N checks, 0 failed` 四种收尾 →
    8 份判成 UNKNOWN；而渲染里 `total_cls = "pass" if total=="PASS" else "fail"`
    又把 UNKNOWN 染成 fail 红 —— 首页对一份通过的报告显示红字。
    修：`TOTAL_PATTERNS` 补齐五种形态；`total_cls` 三态（UNKNOWN 用中性色）；
    报告确实没有总判定行时（CB3D15 只有逐条 `[PASS]`）取归档冻结判定，
    并在页面写明「（报告无总判定行，取自归档冻结判定）」。
    修后 46/46 份计算书判定与 golden 全一致（此前 8 份不一致）。

    **(f) 守卫自己也在写死编号 —— 重刷后立刻假红**

    `verify_completion_stability_3d` 有 3 条判据写死了旧世界：
    `F,1016,FZ,`（现 16）、`"20 checks, 0 failed"`（完整流程现 45 条）。
    重刷归档后 100/100 掉到 97/100，**而归档完全正常**。改为：控制点号从同目录
    `.dat` 的 `CTRLNODE=` 读，判据数用 `\d+ checks, 0 failed` 模式匹配。
    教训与第 60 条同源：**任何写死编号的断言，都会在下一次重编号时变成假警报**。

    **(g) ANSYS 重跑存在末位 1 ulp 抖动（如实登记）**

    CB3D21 的 `cs_load_curve.csv` 第 9 步 `-0.494520153337` → `-0.494520153336`；
    CB3D12 位移最大绝对差 `1.864466e-06` → `1.864465e-06`。同 `.inp` 重跑，
    末位差 1 ulp。判据阈值都在 1e-3 量级，不受影响；但这条要写下来——
    否则下次有人看到归档末位变了会去查内核。

    **(h) 实测（真跑，不是推断）**

    | 项 | 结果 |
    |---|---|
    | `recompute --case CB3D11,CB3D12` | 2/2 一致 PASS |
    | `recompute --case CB3D05,CB3D21,CB3D22` | 3/3 一致 PASS（整脚本模式） |
    | `run_all check --strict-hash` | 45/45（报告 SHA 与冻结值一致） |
    | `verify_calcbook` | 238/238（修前 237/238，CB3D15 假红） |
    | `verify_completion_stability_3d` | 100/100（修前 97/100） |
    | 其余 | stability 30/30、report_3d 149/149、validate_3d 19/19、solver_3d 71/71、3d_key_parity 45/45、output_parity 7/7、3d_contract_gaps 50/50、combo_system 120/120、grillage_3d 13/13、apdl_import 89/89 |

    **(i) 本轮**没有**做的**
    - `_calcbook.html` 全部 45 份各多 1 行 diff（CSS 里加了 `.unknown` 类）。
      这是共享模板的真实改动，不是噪声；若要做成零 diff 只能每份内联 style，
      不值得。
    - CB3D15 本轮未重刷（它连带 CB3D14 的 ANSYS，重刷会再引入 1 ulp 抖动），
      但**注记已回填进 `ansys_bridge_sag.bridge_report()`**：用一份假 `res`
      直接调该函数，输出末 9 行与归档报告逐字节相同（已验）。下次重刷不会丢。
    - `verify_apdl_import` 里的 `1000/1016` 与本轮无关（那是它自带测试模型的
      节点号，不是 CB3D21 的桥面节点），未动。

    **(j) 零污染**
    `model_spec_3d.to_dat()` 一行未改；本轮改的脚本只在算例驱动里被调用。
    默认 `.dat` 逐字节不变这一点未受影响（第 59 条已验）。

62. **【前处理通用性：单元数 ×3 重建 + 荷载参数化 + 对拍（2026-12-11）】**
    用户要求：把原有算例的单元数量增加 3 倍，用前处理程序重新建模、导入
    FEM 计算，验证前处理是否通用；再改工况/荷载数值，验证荷载有没有被写死；
    尽量与 Midas 对拍，Midas 不行的用 ANSYS。

    新增 `cases/verify_generality_3d.py`（8 族、62 条判据、产物只写
    `out/generality/`，报告落 `cases/GENERALITY3D_report.txt`）。**不手改
    `.dat`、不手搭节点**：每族都用建造器按参数重建，再走 FEM 求解。

    **(a) 覆盖与实测**

    | 族 | 建造器 | 主梁单元 | Δ₁₂ | Δ₂₃ | 位移响应 ×2 / ×0.375 | 对拍 |
    |---|---|---|---|---|---|---|
    | beam 三跨连续箱梁 | `build_box_beam_3d` | 30→90 | 1.73% | 0.154% | 2.000000 / 0.375000 | ANSYS BEAM4 **逐位相同** |
    | grillage 箱梁梁格 | `build_box_grillage_3d` | 222→662 | 0.254% | 0.053% | 2.000000 / 0.375000 | 多实常数，未导出 |
    | truss 60m 钢桁架 | `build_truss_3d` | 41→121 | 拓扑 | 拓扑 | 2.000000 / 0.375000 | LINK180 rel 3.27e-08 |
    | stayed_small 60m 独塔 | `ansys_bridge_cable.build_cable_stayed_3d` | 12→36 | 拓扑 | 拓扑 | 2.000000 / 0.375000 | BEAM4+LINK180 **逐位相同** |
    | arch_small 60m 拱 | `build_arch_bridge_3d` | 12→36 | 拓扑 | 拓扑 | 2.000000 / 0.375000 | BEAM4+LINK180 **逐位相同** |
    | stayed_big 200m 双塔 | `cable_stayed_3d` | 64→193 | 2.227% | 0.796% | 1.993453 / 0.379092 | cable_bridge 无 ISTRN，未导出 |
    | suspension 300m | `build_suspension_3d` | 50→150 | 拓扑 | 拓扑 | 2.525 / 0.597（仅方向+幅度） | 找形体系，未导出 |
    | combo 120m 协作 | `build_combo_3d` | 20→60 | 拓扑 | 拓扑 | 0.995 / 1.003（仅记录） | 同上 |

    全部 8/8 通过，FEM 侧无异常退出；两个「逐位相同」是 BEAM4 / BEAM4+LINK180
    与 EB 内核同解的直接证据。

    **(b) 三个必须先想清楚的口径，否则判据会假红**

    - **「单元数 ×3」不能数总单元**。索承体系的塔柱、斜拉索、吊杆数量不随
      `panel` 变：`stayed_small` 总数 18→42 只有 2.33×，而主梁 12→36 正是 3.00×。
      判据改用「两端都在桥面线（z≈0）的单元数」，并把总数一并报出。
    - **`panel/3` 不等于单元数 ×3**。斜拉桥段数取
      `max(span/panel, n_cable+4, 布索覆盖需求)`：基准 `panel=8` 时主跨段数被
      布索覆盖抬到 32，`panel/3` 只得到 2.11×。脚本改为**按单元数反求参数**
      （`fit_refine`，迭代 3 次，只建模不求解），实测 `panel=1.8848` 得到
      64→193 = 3.016×。这类「参数→单元数」的非线性，靠拍参数永远差一截。
    - **一次加密差 3.4% 不是误差**。2 节点梁单元在均布荷载下节点位移误差是
      O(h²)：实测 10→30 差 1.73%（另一组 3.42%）、30→90 差 0.154%（收敛比
      11.2）。若判「一次加密 ≤2%」会把物理上完全正常的离散误差判成失败；
      判据必须是**收敛趋势** Δ₂₃ ≤ max(3%, Δ₁₂/2)。

    **(c) 荷载不是写死：怎么证、证到什么程度**

    - 文本层：`.dat` 里 CLOAD/STAGE_LOAD 合计**混着与 q 无关的常数**（索自重、
      塔重）。直接判「合计等比」会得到 1.66、1.23 这类假失败。改用两个缩放
      水平解 `sum(s)=C+s·Q`：Q = (sum₂−sum₀.₃₇₅)/1.625，C = sum₂−2Q，
      再要求 `sum₁ = C+Q`。实测残差 0~1.3e-10，且 Q 与理论值逐位相符
      （beam 20 kN/m×90 m=−1.8e6 N；stayed_big 100×360=−3.6e7；
      suspension 100×500=−5.0e7；combo 20×200=−4.0e6）。
    - 响应层：梁/梁格/桁架/两座 60 m 桥的位移比都是 **2.000000 / 0.375000**
      （1e-6 级），即荷载通道没有任何写死或截断。`stayed_big` 1.993453 /
      0.379092（2% 带宽内，偏差来自与 q 无关的索自重常数项）。
    - 索承体系必须分开说：悬索的桥面挠度随 q 是 2.53 / 0.597（主缆分担荷载，
      本就不等比），只判方向+幅度；**协作体系成桥态由目标索力控制** ——
      `build_combo_3d` 的 q 只改 `DECKLOAD` 与找形初值，内核源码
      `cable_solver.cpp:285` 写明 `deckLoad // 桥面恒载合计 N（仅用于校核报告）`。
      实测 q 翻倍只让桥面挠度动 −0.5%，而索力目标翻倍精确 ×2.0005。
      所以 combo 的 q 响应**只记录不判定**，另用索力目标 ×2 证明荷载通道。
      这一点必须让使用者知道：改了协作体系的桥面恒载，成桥态位移基本不动，
      不是没写进去，是设计上由索力控制（q=0 时内核直接报"节点上没有向下的
      荷载"，反过来证明它确实读了 q）。

    **(d) Midas 侧：会话不可用（如实登记，未冒充完成）**

    `midas_probe` 与脚本内探测都返回 `404 client does not exist` —— 本机
    Midas Civil NX 未登录/未开 API（云 API 端点 `moa-engineers.midasit.cn`）。
    `--midas` 通道已接好（复用 `midas_batch_compare_3d.build_model_3d` 读
    `to_dat(compact=False)`，逐节点比 6 分量位移），一旦会话可用即可跑；
    本轮 4 族 Midas 对拍**未完成**，不计入判据，报告里逐族写明原因。
    不做的三族及原因：梁格（多实常数 → `build_model_3d` 的 VALUE/SB 单截面
    表达不了）、悬索/协作（`*CABLE_BRIDGE` 找形，Midas 侧无对应初张力口径）。

    **(e) 覆盖边界（未做的 37 个算例及理由）**

    本轮只做「几何可参数化加密」的 8 族。未做：几何/材料非线性族
    （CB3D16 大转动、CB3D17 跳变、CB3D19 后屈曲、CB3D21/22 极值点）——
    它们的判据是荷载-位移曲线与 λ，加密会改变弧长步进而非收敛更快；
    阶段族（CB3D13/23）——阶段激活顺序与网格耦合，属另一类问题；
    其余为专用后处理族（模态/屈曲/影响面/徐变），加密不改变本质。
    这些不是"已验证通过"，是**明确未覆盖**。

    **(f) 零污染**
    新脚本只在 `out/generality/` 写中间产物，不碰 `cases/*` 归档，不改
    `model_spec_3d.to_dat()`；`git status` 只有新增脚本 + 报告 + 本文档。
    `grillage` 族在**验证脚本内**调用既有的
    `ModelSpec3D.with_top_loads_from_stages()`（单阶段一次成桥等价），
    建造器默认输出未变。

63. **【更正第 62 条：单元数 ×3 必须靠"细分"，不能靠"改参数重建"（2026-12-11）】**
    用户指出第 62 条的根本问题：**改参数重建会改变结构**。斜拉桥 `n_elem
    12→36`、悬索桥 `panel/3`、桁架 `n_panel*3`，吊杆/斜拉索的锚固位置跟着
    移动，12 根吊杆变 36 根 —— 那已经不是同一座桥，位移变化里混着"离散
    误差"和"结构改变"，判据没有意义。第 62 条的实测数字仍然有效，但**不能
    用来证明"前处理通用"**。

    新增 `mesh_refine_3d.py`：把每段既有单元沿自身轴线一分为 k，**原节点一个
    不动、缆索/吊杆连接关系一个不动**，只在单元内部插共线节点，几何多段线
    逐点相同 → 结构形状不变、拓扑不变，只有离散密度变。这才是"增加单元数量"。

    **(a) 哪些能切、哪些不能（力学理由，不是口味）**

    - 能切：`BEAM` / `BEAM7`。2 节点梁多一个中间节点仍是稳定的；Hermite 形
      函数能再现三次解，荷载一致时**节点位移是精确的**。
    - 不切 `CABLE`：非线性通道按只受拉 + 垂度/Ernst 处理，单元长度本身就是
      垂度参数；线性内核里 CABLE 是纯轴力杆（`fem_3d.hpp:984` 的 `axial`
      分支），切开同样出机构。
    - 不切 `TRUSS`：轴力杆中间节点横向无刚度，插进去就是机构（刚度阵奇异）。
    - 不切 `SPRING/MASS/DAMP/INERTER`：离散单元没有长度。
    - **线性单元要模拟悬链线，正确做法是把中间节点放在悬链线线形上（改几何），
      不是把直杆切短**。切直杆只会得到"更短更硬的直杆"，不会产生垂度。

    **(b) 8 族实测（判据 118 条，0 失败）**

    | 族 | 单元 | k=3 与原节点位移差 | 索力差 | 备注 |
    |---|---|---|---|---|
    | 三跨连续箱梁 | 30→90 | **0**（逐位） | — | ANSYS BEAM4 同网格**逐位相同** |
    | 箱梁梁格 | 222→666 | 1.2e-10 | — | 多实常数，未导出 |
    | 60m 独塔斜拉 | 18→42（主梁 12→36） | **0** | — | BEAM4+LINK180 **逐位相同** |
    | 60m 抛物拱 | 35→83（主梁 12→36） | **0** | — | BEAM4+LINK180 **逐位相同** |
    | 200m 双塔斜拉 | 136→312 | 3.3e-6 | 8.5e-10 | 找形重收敛 |
    | 300m 悬索 | 159→283 | 7.2e-5 | 1.6e-8 | 找形重收敛 |
    | 120m 协作 | 85→141 | 9.3e-6 | 7.8e-7 | q 响应仅记录 |
    | 60m 空间桁架 | 109（不切） | — | — | 全 TRUSS，切开即机构 |

    位移差按**桥面线位移极值**归一：线性族要求 ≤1e-6（实测 0~1e-10），索承
    族 ≤5e-4（实测 ≤7.2e-5）。k=4 同样全部通过（不变量 6/6、位移差同量级）。

    **(c) 结构不变量（6 条，与数值无关）**
    原节点 id 与坐标逐位不变 / 缆索·吊杆·桁架拓扑指纹不变（按坐标三角关系，
    不看编号）/ 新增节点全落在原单元轴线上（实测 ≤1.8e-15 m）/ 梁总长不变
    （Δ=0）/ 被切单元数严格按 ``n_old+(k−1)·n_sub`` 增长 / 非梁单元一根不多不少。

    **(d) 荷载：细分不改变荷载，且荷载通道仍严格线性**
    `.dat` 竖向荷载合计**逐位不变**（只在单元内部插节点，荷载仍挂在原节点
    上，实测 Δ=0）。再在加密模型上做 ×2 / ×0.375：二水平分解
    `sum(s)=C+s·Q` 残差 0~1.9e-10，Q 与理论逐位相符；响应比 2.000000 /
    0.375000（1e-6 级）。

    **(e) "吊杆之间至少一个节点"这条建模规则，现在能兑现了**
    新增 `nodes_between_anchors()` / `refine_deck()`：基准模型实测
    `suspension` **0** 个、`combo` **0** 个（桥面只在吊杆处离散，主梁单元
    长度 = 吊杆间距）；k=3 后变 2 个；`refine_deck()` 按规则自动定 `k=2`
    （只切桥面单元）即可到 1~3 个。这是建造器原来**做不到**的事：它的
    `panel` 同时是"吊杆间距"和"桥面单元长"，想加密桥面就得移动吊杆。

    **(f) 对照：改参数重建到底改了多少（量化"为什么必须细分"）**
    `--rebuild-contrast` 逐族给出：`stayed_small` 非梁杆件 6→6 但指纹
    新增 6/丢失 6（每根索都换了位置）、`suspension` 97→297、`combo` 57→137、
    `truss` 109→333；共有节点位移最差 0.68~8.13 倍（**同号同位置，量级
    完全变了**）。这些数说明第 62 条的"收敛趋势"结论是"另一个结构的收敛"，
    不能作为通用性证据。

    **(g) 对拍**
    ANSYS 用**同一套细分网格**（BEAM4 / LINK180）逐节点比 6 分量：梁 546 项
    **0.0**、独塔斜拉 228 项 **0.0**、拱 432 项 **0.0**、桁架 204 项 2.4e-08。
    这是"前处理产出的模型 = 内核认识的模型"的最强证据。BEAM188 按 `max|u|`
    归一差 4.6%（Timoshenko 剪切柔度），只量化不判定 —— 早期按分量归一会
    得到 155% 的假数字（近零分量上的相对差），已在脚本里改正。
    Midas 会话仍不可用（`404 client does not exist`，未登录/未开 API），
    `--midas` 通道保留，本轮未完成、不计入判据。

    **(h) 覆盖边界**
    仍未覆盖第 62 条 (e) 列的 37 个算例（几何/材料非线性、阶段族、专用后处理
    族）。本条的 8 族是"几何可细分"的族；其余族要么单元类型不可切（TRUSS/
    CABLE），要么判据不是位移收敛（荷载-位移曲线、λ、影响面）。

64. **【无应力状态法：L0 正演验证 + 3D 倒拆（opt-in，原有正装一行未动）（2026-12-11）】**
    用户问「无应力状态施工方法能不能实现、有什么困难」，随后拍板 **A + B2**，
    并强调**保留原有施工模拟算法、提供选项**。本条记录落地的能力与边界。

    **(a) 先厘清概念（否则会以为"调索力"就是无应力状态法）**

    - `TENSION=` 是**正问题**：已知目标索力 T，反算 L0（"这根索要 3200 kN"）。
    - 无应力状态法要的是**反问题**：已知成桥线形/内力，反算 L0（"这根索下多长"）。
    - 方向相反，必须迭代。内核原本只有正问题，反问题仍缺（第 65 条待办）。

    **(b) A：`Stage3D.unstrained`（`*STAGE ... L0=`）正演能力，11 条判据全绿**

    新增 `cases/verify_unstressed_state_3d.py`。此前这条路径**只有代码、
    没有任何算例验证过**。判据全部可与手算对照：

    | 判据 | 解析式 | 实测 |
    |---|---|---|
    | 回读 L0 = 输入 | — | 逐位 |
    | 自由收缩 | u = L0 − L | −0.100000000000 |
    | 受拉位移 | u = L0(1+P/EA) − L | 误差 1.3e-15 |
    | 索力 = 外载 | T = P | 1.000000e6 |
    | 跨阶段守恒 | 阶段 2 不写 L0 时继承 | 9.9 → 9.9 |
    | 阶段 2 全量平衡 | 非增量累加 | 与解析 1e-12 |
    | TENSION 反算 | L0 = L/(1+T/EA) | 相对 1.25e-07 |
    | 往返 | L0 正演回到目标 T | 相对 2.50e-05 |
    | du/dP | L0/EA | 逐位 |

    **一个必须记住的精度天花板**：`fem_3d_nl.hpp:3017` 硬编码
    `co.tolTension = 1e-4`（索力相对容差），且不能由 `.dat` 或命令行调整。
    折算到下料长度：**10 m 索约 1 mm、200 m 索约 20 mm**。用于施工控制偏粗，
    要真出下料单必须把它开成 opt-in 参数（默认 1e-4 保持不变）。

    **(c) B2：3D 倒拆，新增独立 exe，原有正装路径零改动**

    - `fem_3d.hpp`：新增 `StageCumulative3D` / `buildStageCumulative3D` /
      `stageModelAt3D` / `solveModel3DStagesBackward`（线性口径）。
    - `fem_3d_nl.hpp`：新增 `solveModel3DStagesBackwardNonlinear`（非线性口径）。
    - `example_3d_stage_backward.cpp` + CMake target：`--nl` 切非线性。
    - `solveModel3DStages` / `solveModel3DStagesNonlinear` / `example_3d_stage.cpp`
      / `example_3d_stage_nl.cpp` **一行未改**。
    - Python：`fem_eigen_stage_nl` 加 `run_stage_backward` / `parse_backward`，
      `solver_3d` 注册新键 `stage_backward`，`_fallback_hints` 同步补键
      （注册表 8 键与降级提示 8 键已核对一致）。

    **(d) 8 条判据（`cases/verify_3d_backward.py`）**

    模型 A 三跨连续箱梁按跨分 3 阶段架设；模型 B 单索 L0 守恒。

    | 判据 | 实测 |
    |---|---|
    | 倒拆首项 = 成桥态 | [3] = 正装末项 [3] |
    | 倒拆顺序与正装严格互逆 | [3,2,1] vs reversed[1,2,3] |
    | **非线性倒拆 = 正装** | 最差 **0.000e+00**（逐位相同） |
    | 线性倒拆 ≈ 非线性正装 | 1.97e-04（几何非线性小量，≤1e-3） |
    | 自由度规模随阶段号递减 | ndof 96 → 81 → 66 |
    | L0 逐阶段恒定 | 阶段2:9.9 / 阶段1:9.9 |
    | 成桥索力 = 外载 | 1.000000e6 N |
    | 初始索力 = 0 | 0.000e+00 |

    **非线性倒拆与正装逐位相同**，这是"倒拆口径正确"最硬的证据。

    **(e) 三个会踩的坑（都已在代码注释里写明原因）**

    1. **倒拆 `out[0]` 是成桥态，不是 `back()`**。取 `back()` 拿到初始态，
       表现为"位移全是 0"，而且不会报错。Python 侧用 `raw["backward"]` 标记
       让 `as_solve_result` 取 `rows[0]`。
    2. **线性装配里 CABLE 不读 `e.L0`**（`assembleModel3D` 走
       `truss3DStiffness`，只有 `istrn` 进方程）。倒拆必须自己把 L0 折成
       初应变。
    3. **初应变必须用参考几何弦长**。若拿变形后弦长回代，ε0 随位移变，
       形成正反馈（ε0↑→u↑→Ln↓→ε0↓），实测直接振荡到 +2 mm 这种无意义值。
       符号也要注意：正 ε0 让两端相互拉近（缩短）。

    **(f) 口径边界（不静默少算）**

    - 倒拆**不施加**预应力束 / 徐变 / 收缩 / 温度（与 2D 倒拆同口径）。含这些
      项的模型只能"倒拆给初值、正装做最终判定"，两者结果不可相加。
    - 阶段写 `TENSION=` 会被**直接拒绝**：它是反算 L0 的正问题，与倒拆方向相反。
      正确处理是先用正装求出 L0，再改写 `L0=`。
    - 线性倒拆的索预应力误差 O(ε0²)：ε0=1% 时单根索约 1 mm。**索承体系必须
      用 `--nl`**。
    - 索鞍滑移重分配不在本路径内；悬索桥主缆仍走 `cable_solver` 的
      总长守恒口径（`findErectionState`）。

    **(g) 零污染核对**

    `model_spec_3d.to_dat()` 一行未改；既有算例 `.dat` 不重生成；新脚本产物
    只写 `out/unstressed/` 与 `out/backward/`。内核是**新增函数**而非修改
    现有函数，重编译后既有守卫须全绿（见提交说明）。
65. **【无应力状态法 C：成桥目标反算无应力量（零内核改动）（2026-12-11）】**
    第 64 条打通了正问题（给定 L0 正演）与倒拆，剩下的是**反问题**：设计给
    成桥线形 / 目标索力，要反算各构件的无应力量。本条落地，33 条判据全绿（六族解析算例 + 真桥族）。

    **(a) 为什么 `TENSION=` 不够（三个通道的分工）**

    | 通道 | 输入 | 输出 | 局限 |
    |---|---|---|---|
    | `L0=`（`Stage3D.unstrained`） | 下料长度 | 成桥态 | 正问题 |
    | `TENSION=` | 单根索目标力 | 该索 L0 | **逐根独立**，多索体系互相影响 |
    | 2D `*STAGE_CONTROL` | 预应力束 × 缩放系数 | 预应力 | 控制变量只有一种，泛化不到 L0/κ0 |

    判据 3.5 把"逐根独立"的局限量出来了：三索体系里各索按自己那个控制点
    独立反算、再合并 → 三点最大偏差 **1.287e-03 m**；耦合反演 4.0e-09 m，
    **差 32 万倍**。这就是必须做外层耦合迭代的硬证据。

    **(b) 做法：把内核当黑箱的阻尼 Gauss-Newton（新增 `unstressed_inverse_3d.py`）**

    `r(x) = W·(response(x) − target)`（位移按 mm、索力按 kN 归一）
    → 首轮中心差分求 Jacobian、之后 Broyden 秩一更新、每 5 轮重算
    → `Δx = −(JᵀJ + λ·diag(JᵀJ))⁻¹Jᵀr`，箱约束 + 回溯线搜索（λ 自适应）。
    一轮 = 改模型副本的无应力量 + 跑一次 `example_3d_stage_nl.exe`。

    控制变量三类（可混用）：`L0`（索下料长度，自动写到该单元**首激活阶段**）、
    `KAPPA0`（梁预制曲率 `k0y`/`k0z`）、`CAMBER`（节点预抛高）。
    目标两类：`DISP`（成桥位移，可选 `absolute=True` 表示绝对标高）、`FORCE`（成桥索力）。
    **内核一行未改**，不新增 `.dat` 语法，既有算例 `.dat` 不重生成。

    **(c) 33 条判据（`cases/verify_inverse_l0_3d.py`，七族）**

    | 族 | 判据要点 | 实测 |
    |---|---|---|
    | 1 单索·位移 | `L0 = L + u*` | 差 2.7e-08 m |
    | 2 单索·索力 | `L0 = L/(1+T/EA)`；与内核 `TENSION=` 互核 | 1.9e-09 / 1.26e-06 |
    | 3 三索耦合 | Jacobian 非对角项；独立反算对照 | **17.4%** / 差 32 万倍 |
    | 4 κ0 与预抛高 | κ0 反演；预抛高；两通道互核 `κ0L²/8 ≈ Δz` | 1.666667e-03、83.341 mm、**0.01%** |
    | 5 多阶段施工 | 3 轮收敛；**换张拉顺序成桥态不变** | 位移/索力差 **0.00e+00** |
    | 6 欠定/超定 | `do_type` + Jacobi 秩如实返回 | underdetermined / least_squares |
    | 7 真桥规模 | 200 m 双塔斜拉 48 索 / 15 阶段 / 67 主梁节点，恢复测试 | 6 轮 55 次正演 24 s、秩 48/48、残差 0 |

    族 5 是最有价值的一条：索按 5→6→7 顺序张拉解出的 L0，改成 7→5→6
    顺序**逐位相同**地复现成桥线形与索力（差 0.00e+00）。这是无应力状态法
    "L0 相同则成桥态与施工过程无关"的核心断言，首次在 3D 阶段非线性通道上
    被逐位验证。

    **(d) 三个必须记住的坑**

    1. **改节点坐标不改变相对位移**。预抛高把节点 z 抬高 1 cm，`[U]` 里的
       `u` 几乎不变（它相对的是**当前**节点坐标）。所以用 `CAMBER` 反演时
       目标必须写 `absolute=True`（成桥绝对标高），否则是平凡无解的方程、
       迭代一步不动。第一次实现就是这样：`Δz` 始终 0。
    2. **3D 竖向弯曲的曲率是 `k0y` 不是 `k0z`**。梁沿 x、竖向为 z 时，
       竖向弯曲是绕 y 轴。用 `k0z` 反演竖向挠度，2e-3 只让挠度动 1e-5
       （且方向相反），看着像"κ0 不起作用"。另外 3D **阶段**求解内核
       不接受 `*ELEMENT_LOAD`，阶段荷载必须写进 `*STAGE_LOAD`。
    3. **多阶段分级张拉必须清掉所有阶段的 `TENSION=`**。真实施工模拟里同一根
       索常在末阶段再张拉一次（实测 48 根索每根都同时在"首次激活阶段"与
       "阶段 15"有 `TENSION=`）。只清首个阶段时，阶段 15 的 `TENSION=` 会把
       内核反算出的 L0 又写一遍，**L0 变量完全失效**——表现为 Jacobian 整列
       全 0、秩 0、`ΔL0` 恒等于初始扰动、线搜索一步不动，而且**不报任何错误**。

    **(e) 精度天花板（如实登记，不是缺陷）**

    `.nlstage.txt` 的 `[U]`/`[CABLE]` 行用内核默认 ostream 精度（**6 位有效
    数字**，如 `2 1 -0.05`），位移只能读到 ~1e-7 m。所以反演稳定精度是
    1e-6 m 量级（实测 L0 2.7e-08、跨中 4e-09）。收紧 tol 下不去 —— 这不是
    算法问题。要再往下必须改内核输出格式，而那会让既有归档结果的
    `.nlstage.txt` 逐字节变化（45/45 严格哈希会红），**故不做**。
    结论：**够施工控制（mm 级），不够直接出下料单（0.1 mm 级）**；
    与第 64 条 `tolTension=1e-4` 的天花板是同一量级。

    > **2026-12-11 更正（见第 66 条）**：上面"1e-6 m 量级"是粗估，与它自己给的
    > 实测值（L0 2.7e-08）矛盾。分离两个因素后实测：默认口径的反演 L0 精度是
    > **2.9e-8 m = 0.00003 mm**，`tol-tension=1e-4` 的真实影响是 **L0 差
    > 0.0002 mm** —— 两者都远小于 0.1 mm，**下料单本来就够**。第 66 条已把
    > 两处硬编码开成 opt-in 开关（默认关闭），用途是灵敏度/优化型反演所需的
    > 导数信噪比，不是"够不够施工控制"。

    **(f) 能力边界与未完成项**

    - 控制变量只覆盖 CABLE 的 L0、BEAM 的 κ0、节点预抛高。**BEAM 的轴向
      无应力长度（梁段下料长度）没有输入通道**（`Stage3D` 只有索的
      `unstrained`），梁的无应力状态量目前只能靠 κ0 + 预抛高表达。
    - κ0 与材料非线性纤维梁**互斥**（`fem_3d_nl.hpp:614` 直接抛错）。
    - 欠定给最小范数解、超定给最小二乘解，均**不宣称唯一**；残差未命中时
      `converged=False` 并给出原因。
    - 真桥规模已验（族 7）。但**「48 根索同时把 48 个锚点挠度压到目标值」是
      病态/不可达的**：压到 25% 时残差停在 9.3 mm、`ΔL0` 顶到 ±2% 索长界。
      工程上应给「设计线形 + 目标索力」的组合目标，而不是「锚点位移全零」。
      > **本条结论已在第 67 条被推翻**：那 9.3 mm 与"顶到 ±2% 界"是
      > `write_variable` 只清首阶段 `TENSION=` 的 bug 残影（正是本条 (d) 第 3
      > 点记的那个 bug）。修好之后用**完全相同的设置**重跑，残差 0.095 mm、
      > `|ΔL0|/L` max 0.372%，离 2% 的界还有 5 倍余量。原文保留以留痕，
      > 读者以第 67 条为准。
    - 未做：与 Midas Civil 无应力状态法（未知荷载系数反算）对拍；把反演接进 UI。

    **(g) 零污染核对**

    `model_spec_3d.py`、`fem_eigen_stage_nl.py`、`solver_3d.py` 一行未改；
    内核零改动；既有 `.dat` 不重生成；新脚本产物只写 `out/inverse/`。

66. **【3D 精度 opt-in：`--prec` / `--tol-tension`（默认关闭，归档逐字节不变）（2026-12-11）】**
    第 65 条把两处硬编码登记成"精度天花板"：`fem_3d_nl.hpp` 阶段求解里
    `TENSION=` 调索容差写死 `1e-4`，结果文件 `.nlstage.txt` 的 `[U]` 行用内核
    默认 ostream 精度（**6 位有效数字**）。直接改默认值会让 45 个归档的严格
    哈希全红，所以做成**默认关闭**的两个开关。13 条判据全绿。

    **(a) 改了什么**

    | 层 | 原来 | 现在 |
    |---|---|---|
    | 外层调索容差 | `co.tolTension = 1e-4` 硬编码 | `NonlinearOptions3D::tolTensionStage`（默认仍 1e-4），CLI `--tol-tension=X` |
    | 结果文件精度 | 流默认 6 位有效数字 | `--prec=N`（0..17），**不带时一行 `setprecision` 都不执行** |

    `example_3d_stage_nl` 与 `example_3d_stage_backward` 都加了 `--prec`；
    后者没有 `TENSION=` 调索这一层，所以不需要 `--tol-tension`。
    Python 侧 `fem_eigen_stage_nl.py` 的 `_run_exe` / `solve_stages_nonlinear` /
    `run_stage_backward` 与 `unstressed_inverse_3d.solve_inverse` 都加了
    keyword-only 的 `prec` / `tol_tension`，**默认 None = 不加开关**。

    **(b) 默认路径零污染（硬证据）**

    提交前做过一次对照：先用新版 exe 跑 200 m 双塔斜拉（15 阶段、13 处
    `TENSION=`）存下结果，然后 `git stash` 掉内核改动、重编旧版 exe、跑同一个
    `.dat`，`cmp` **逐字节相同**。这条不写成常驻判据（要求同时存在两个版本的
    exe），但 A 组两条常驻守卫覆盖它的两个必要条件：同一模型两次运行结果文件
    sha256 相同（A1）、默认 `[U]` 段最大有效数字 **6 位**（A2）。

    **(c) 13 条判据（`cases/verify_precision_optin_3d.py`）**

    | 组 | 判据 | 实测 |
    |---|---|---|
    | A 零污染 | 幂等 / 有效数字 ≤6 / 位移与解析 `u=L0−L` 一致 | sha256 同；6 位；相对 6.3e-07 |
    | B 只改打印 | `prec=17` 到 17 位 / 解不变 / 读数更精 | 17 位；6 位内相对差 6.3e-07；**3.2e-8 → 2.0e-10 m（160 倍）** |
    | C 真改解 | 48 索真桥 `tol-tension` 1e-4 vs 1e-8 | 索力相对偏差 **1.06e-5 → 1.0e-9**；L0 差中位 **0.0002 mm** |
    | D 天花板 | 同一反演默认 vs `prec=17` | L0 误差 **2.9e-8 → 5.0e-10 m**；残差 3.2e-5 → 2.0e-7 |

    **(d) 这条要把第 65 条的悲观估计改过来**

    第 65 条写"反演稳定在 1e-6 m 量级 —— 够施工控制（mm 级），不够直接出
    下料单（0.1 mm 级）"。那是把**两个因素混在一起**估的：
    `36.3781`（6 位打印）与 `36.378058` 的 0.04 mm 差，看起来像 tol_tension
    的锅，其实是打印精度。分离后实测：

    - `tol-tension=1e-4` 的真实影响在 48 索 / 36 m 索上是 **L0 差 0.0002 mm**；
    - 默认口径下反演的 L0 精度是 **2.9e-8 m = 0.00003 mm**。

    两者都比下料单阈值（0.1 mm）小三个数量级以上。**所以：默认口径本来就
    够出下料单**，第 65 条的"不够"是错的。已在该条 (e) 保留原文并在本条目
    更正（归档报告 `INVERSE3D_report.txt` 里判据 1.1 的 detail 仍写"文本天花板"，
    **不改归档**，读者以本条为准）。

    **(e) 那 opt-in 的价值在哪**

    不是"够不够施工控制"，是**导数信噪比**。反演的 Jacobian 用差分算
    `h = max(fd_step_abs, fd_step_rel·|x|)`：读数分辨率 2e-10 m 时，`h` 小于
    1e-9 就被噪声吃掉，梯度全是垃圾；`prec=17` 后可以推到 1e-12。对
    "几十个变量 + 病态"的真桥反演、以及任何基于梯度的索力优化，这是可用的
    前提。D 组 158 轮实际只用 17 次正演就撞到地板，说明地板确实在读数不在算法。

    **(f) 剩余天花板：`.dat` 的 `.10g` 写入（未动，如实登记）**

    D 组高精度解停在哪：位移 2.0e-10 m。来源不是打印，是 `model_spec_3d.fmt`
    的 `.10g`（`L0=9.9487654322` 写成 `9.948765432`）。要再往下必须改 `fmt`
    的默认精度 —— 那会让**全部既有 `.dat` 文件字节变化**，违反"默认 `.dat`
    逐字节不变"，**故不做**。2e-10 m 对任何工程用途都富余，且反演在
    `prec=17` 下已到 5e-10 m，两者同量级、门当户对。

    **(g) 零污染核对**

    `fem_3d_nl.hpp` 只加一个默认 1e-4 的字段、把一处 `1e-4` 换成读该字段；
    两个 exe 只在**显式带开关时**才执行 `setprecision` / 覆盖容差。既有
    `.dat` 不重生成，既有归档不重算；`run_all --strict-hash` **45/45**、
    `output_parity` 7/7、`solver_3d` 72/72、`combo_system` 120/120、
    `verify_inverse_l0_3d` 33/33、`verify_unstressed_state_3d` 11/11 全绿。
    新脚本产物只写 `out/precision/`。

67. **【无应力状态法 C2：索分组 + Tikhonov 正则（真桥位移目标工程化）（2026-12-11）】**
    第 65 条给反演框架，第 66 条开精度开关；本条补上"真桥怎么用"，
    并**推翻第 65 条 (f) 的"不可达"结论**。20 条判据全绿。

    **(a) 第 65 条 (f) 是错的，错因已在第 65 条自己的 (d) 里记着**

    第 65 条 (f) 写"48 根索同时把 48 个锚点挠度压到 25% 是病态/不可达：
    残差停在 9.3 mm、ΔL0 顶到 ±2% 索长界"。那组数字来自 `write_variable`
    **修复之前**的探针——当时只清首激活阶段的 `TENSION=`，末阶段的重张拉
    把 L0 又写了一遍，L0 变量部分失效，表现就是"顶界、残差下不去"。
    (d) 第 3 点已经把那个 bug 写清楚了，但 (f) 的结论没回头复核。

    用**完全相同的设置**（frac=0.25、±2% 界、`fd_step_abs=2e-3`、
    `max_iter=25`）重跑：

    | 量 | 第 65 条 (f) 记的 | 实测（同一设置） |
    |---|---|---|
    | 残差 max | 9.3 mm | **0.095 mm** |
    | 残差中位 | — | 0.010 mm |
    | \|ΔL0\|/L max | 顶到 2%（界） | **0.372%**（余量 5 倍） |
    | \|ΔL0\|/L 中位 | — | 0.048% |

    48 变量 / 48 目标是**方阵**，本来就有精确解。所以"不可达"从来不是
    物理事实。这是本项目的第 3 个同类错误（第 66 条纠正的"精度不够出
    下料单"是第 2 个）：**把当时的数值现象当结论写进文档，之后参数或代码
    变了却不回头复核**。三次都记在案，作为方法上的警告。

    **(b) 分组：不是降维近似，是把对称性显式化**

    新增 ``GroupVariable``：一组单元共享**一个相对改动量**
    （``L0_e = L0_e⁰·(1+x)``，``x=0.001`` 即"整组统一下料短 0.1%"）。
    语义上 ``x`` 与逐根变量的正则尺度（相对改动量）同量纲，两者可混用。

    新增 ``mirror_groups(model, elems)``：按**几何镜像**配对，不按序号
    （序号是建造器的内部产物，换 `n_cable`/`panel` 就全变）。规则是
    "梁端 x 关于 ``x_mid`` 镜像 + **必须互指**"——链式错配（A→B→C）
    比不配对更危险。实测真桥 48 索 → **24 组、0 单根、镜像偏差 0.00e+00 m**
    （x_mid=180.0）。人为把一根索的梁端挪 0.5 m，它和它原来的镜像都
    如实进 `unmatched`，不硬配。

    **分组的性质由族 D6 定性**：逐根解的 24 个镜像对里，两根 L0 的相对差
    **1.14e-14**——对称模型 + 对称目标下，逐根解本来就左右相等。所以
    分组是**精确降维**，不是"牺牲精度换可施工"：分组残差 **0.137 mm**
    （逐根 0.095 mm），位移场镜像最大差 **0.00e+00 m**。

    代价只在"结构或目标不对称"时出现。这是必须带条件说的结论——第 65 条
    那种"一句 LS 下界"的写法就是没带条件。

    **(c) Tikhonov：可调的改动量，不是"唯一性"**

    ``reg`` 是"正则刚度 / 数据刚度"的比值：
    ``μᵢ = reg·c/sᵢ²``，``c = median((JᵀJ)ᵢᵢ·sᵢ²)``。``sᵢ`` 是变量的归一
    尺度（逐根 L0 用 L0⁰、分组 L0 用 1、κ0 用 |κ0⁰|），所以正则化的是
    **相对改动量的平方和**，与索长、单位、问题规模无关。

    | 组 | 判据 | 实测 |
    |---|---|---|
    | A | 分组语义 = 相对缩放；与逐根等价；重叠报错；s=0 不动模型 | 解析差 2.06e-08、两通道差 1.78e-15 |
    | B | **reg ↑ → δ 单调降、残差单调升**；reg→大回到中心；reg_ref 生效 | 7.06e-3/0.000 → 1.18e-3/41.7 mm；中心偏离 0.010 mm |
    | C | 镜像配对 / 不硬配 | 24 组、偏差 0；破坏对称 → 2 个 unmatched |
    | D | 真桥可达性 / 分组无损 / 正则权衡 | 见上表与 (a)(b) |
    | E | 逐根 6 + 分组 24 混用，覆盖 48 根 | 20 轮 63 次正演、残差 max 0.26 mm |

    族 B 的权衡曲线（串联两索、2 变量 1 目标）：

    ```
    reg=0     δ=7.064e-03  res=0.000 mm
    reg=0.01  δ=7.029e-03  res=0.249 mm
    reg=0.1   δ=6.727e-03  res=2.386 mm
    reg=1     δ=4.712e-03  res=16.651 mm
    reg=10    δ=1.177e-03  res=41.667 mm
    ```

    真桥上：逐根 + ``reg=0.1`` 把 max|ΔL0|/L 从 **0.372% → 0.104%**、
    中位 0.048% → 0.021%，代价残差 **0.095 → 3.10 mm**。这就是
    "出下料单时按改动量保守一点"的旋钮。

    **不宣称"reg>0 让欠定问题唯一"**。数学上成立（目标严格凸），但本脚本
    在秩亏算例上**测不出来**：LM 阻尼与线搜索的困难会掩盖它（实测 reg=0.1
    时从两个初值出发停在不同的残差水平）。所以只登记"秩 1 < 2 变量"这个
    事实，不拿"唯一性"当判据。这与第 66 条"不宣称 FEM≡Midas"是同一条纪律。

    **(d) 三个必须记住的坑**

    1. **Tikhonov 的 μ 只能由首轮 Jacobian 定一次，之后固定**。跟着
       Broyden 更新逐轮改 μ，目标函数就逐轮变——严格凸性没了，同一问题
       从不同初值出发停在不同的"驻点"（实测差 **7.6e-3 m**）。自适应的是
       LM 的 λ，不是 μ。
    2. **线搜索的接受判据必须用总目标**（残差 + 正则），不能只看 ‖r‖。
       只看 ‖r‖ 的话正则化完全失效：方向被正则拉住，但一路照样走到残差
       最小点。
    3. **分组变量与逐根变量覆盖同一单元必须当场报错**。否则两个 x 抢写
       同一个 L0，后写的赢，前者变成"死变量"（Jacobian 整列 0）——
       与第 65 条那个 `TENSION=` 静默失效是同一种失败模式。已在
       `solve_inverse` 入口做覆盖检查。

    **(e) 顺手修的一个静默故障（不在本条范围，但会主动咬人）**

    `fem_eigen_stage_nl._run_exe` 的 `subprocess.run(..., text=True)` 用
    locale 编码解码内核输出。内核的提示信息是 **GBK 中文**，而 UTF-8 模式
    （`PYTHONUTF8=1` / `-X utf8`）下 `text=True` 按 utf-8 解码，直接抛
    `UnicodeDecodeError` 到 reader thread——结果是"程序看着跑完了，但
    `proc.stdout` 是空的"。已显式给 `encoding="utf-8", errors="replace"`。
    成功路径不读 stdout，所以对既有行为零影响；只有失败时才看得出差别
    （现在能看到内核的中文错误信息了）。

    **(f) 零污染核对**

    `model_spec_3d.py` 一行未改；内核一行未改；既有 `.dat` 不重生成；
    新脚本产物只写 `out/grouped/`。守卫：
    `run_all --strict-hash` **45/45**、`output_parity` 7/7、
    `solver_3d` 72/72、`combo_system` 120/120、`verify_inverse_l0_3d`
    33/33、`verify_precision_optin_3d` 13/13、`verify_unstressed_state_3d`
    11/11、`verify_3d_backward` 8/8、本脚本 20/20 全绿。

    **(g) 未完成项（如实登记）**

    - 本模型是**单索面**（一条纵梁、索在 y=0 平面内），所以镜像只能配
      "左跨 ↔ 右跨"。真实斜拉桥是双索面，还能按"上游 ↔ 下游"再配一层，
      48 索可降到 12 组甚至按索位分组。这个工具支持任意 `GroupVariable`，
      但**多索面的自动分层配对未做**（**已由第 68 条补上**：`plane_groups()`，
      双索面 48 索 → 12 组四元组）。
    - 与 Midas Civil 的无应力状态法（未知荷载系数反算）对拍仍未做（等 API）。
    - 反演未接 UI；`reg` 的工程推荐值（本例 0.01~0.1）需要在更多桥型上
      积累。

68. **【无应力状态法 C3：多索面自动分层配对（双索面 48 索 → 12 组）（2026-12-12）】**
    第 67 条 (g) 登记的第一个未完成项。16 条判据全绿，纯 Python，内核一行未改。

    **(a) 为什么"只按 x 镜像"在双索面上是错的**

    `mirror_groups()` 只看梁端 `x`。单索面（所有索 y=0）没问题；双索面
    （梁端 `y=±b`）时它会把"上游的 e_a"和"下游的 e_b"配成一组——两根
    `y` 差 2b，**几何上并不镜像**。共享一个相对改动量在数学上仍能算，
    但语义错了：它把"左右跨的对称"错认成"同跨上下游的对称"，工程上
    根本无法按这个组张拉。

    正确的对称轨道是**四根一组**（`x` 镜像 × `y` 镜像 = 绕竖直轴的 180°
    旋转）：

    ```
    (x, +b)  ⇄  (2·x_mid − x, +b)
       ⇅                ⇅
    (x, −b)  ⇄  (2·x_mid − x, −b)
    ```

    于是 48 根索 **48 → 12 组**（单索面仍是 24 组）。

    **(b) 规则（`plane_groups`，每步都要求互指，不做链式匹配）**

    1. 取每根索梁端 `(x, y)`；按 `y` 用 `y_tol` 一维聚类得**索面**；
    2. 索面按 `y` 关于 `y_mid` 镜像配对（上游 ↔ 下游）；
    3. 层内按 `x` 关于 `x_mid` 镜像配对；
    4. 跨层要求**同一索位同 `x`**；
    5. 四条边都闭合才成 4 元组；缺任何一条退化为 2 元组（层内镜像）并
       写进 `info["partial"]`（带 `missing` 成员），连 `x` 镜像都没有
       则成单元素组。

    `planes="auto"` 自动识别层数；`planes=int` 与几何识别结果不一致时
    **当场报错**（层数认错 → 每组全错，不能静默重聚类）；也可直接给
    索面中心的 `y` 序列。

    **(c) 判据（16 条）**

    | 族 | 判据 | 实测 |
    |---|---|---|
    | A | 单索面真桥：层数=1、与 `mirror_groups` **逐组相同**（向后兼容） | 24 组、组集合相同 |
    | A | 双索面 48 索 → 12 组 4 元组、0 单根、0 退化 | 层内 x 偏差 / 跨层同索位偏差 / 索面 y 偏差均 **0.00e+00 m** |
    | A | 组名能反查成员（4 个非连续号用 `+` 连接，不写 `e1-e31`） | `L0G:e200+e201+e236+e237` |
    | A | `planes=1` 与几何 2 层冲突 / `planes` 显式给的与 auto 一致 | 报错 / 12 组相同 |
    | B | 12 组变量把 48 个锚点压到 25% | 16 轮 49 次正演，残差 max **0.004 mm**（自由态 1.7 mm，改善 **452 倍**），秩 12/12，\|s\| max 0.037% |
    | B | 同组 4 根 L0 由构造逐位相同 | 差 **0.00e+00 m** |
    | B | 解写回后位移场满足 180° 旋转对称 | 49 对梁节点，最大差 **0.00e+00 m** |
    | B | **逐根 48 变量解的组内 4 根本来就相等** | 相对差 **1.05e-15**（与第 67 条 D6 的 1.14e-14 同构） |
    | C | 缺一根索 | 11 组 4 元组 + 1 组 2 元组 + 1 单元素组 + 1 条 partial（写明缺 e201） |
    | C | 上游层错位 0.5 m（自身仍对称） | 0 个 4 元组、24 个 2 元组、24 条 partial、`max_xshift` **0.50 m** |
    | C | 破坏一根索的 x 镜像 | 该索与其原镜像都进单元素组（不硬配） |
    | C | 单索面模型不会凭空产生 4 元组 | 4 元组 0、2 元组 24 |

    族 B 的结论与第 67 条 (b) 完全同构：**分组是把已存在的对称性显式化，
    不是降维近似**。差别在约束更强——单索面 24 组只约束"左右跨"，双索面
    12 组同时约束"左右跨 + 上游/下游"，正好对应现场"一次对称张拉的四根索"。

    **(d) 四个坑（都是本轮实测撞出来的）**

    1. **四元组闭合条件写错一层**。判据应是"b 的对面同索位是不是 d"，
       我最初写成"q 层里 c 的 x 镜像是不是 d"——那是 d 的对面同索位，
       方向错了一层，结果 **12 个 4 元组全部退化成 2 元组，且 partial 为空**
       （看着"很正常"，只是组数不对）。这是"静默退化"的典型：不报错、
       数一数才发现 48→24 而不是 48→12。
    2. **`x_mid` 默认取"这些索的中点"是错的**。只要一个索面沿 `x` 有
       0.5 m 偏移，中点就跟着漂 0.25 m，**另一索面本来成立的镜像也随之
       全部失效**（实测 48 根全成单元素组）。改成与 `mirror_groups` 一致：
       取**全模型**节点 `x` 的中点（桥轴）。
    3. **`max_xshift` 不能用要求互指的 `cross_map` 统计**。错位时
       `cross_map` 是空字典，于是 0.5 m 的错位被报成 **0.00 m**，看起来
       "完全对齐"。改成最近邻距离。
    4. **约束不对称会造成"假不对称"**。算例最初只在 `x=0` 端约束纵向
       （另一端自由），边界条件本身不满足 180° 旋转对称（`x=0` 固结 ↔
       `x=L` 自由），模型自己就给出 **1.4e-4 m** 的不对称位移——族 B 的
       对称性判据会把它误判成"分组有偏"。改成两个塔位都约束纵向后
       不对称降为 **0.00e+00**。**模型不对称时，不要先怀疑算法。**

    **(e) 算例模型（自带于验证脚本，不进 `cable_stayed_3d`）**

    `build_double_plane()`：双主梁（`y=±5 m`）+ 每节点横梁 + 双塔双腿
    （含 3 道横撑）+ 上下游两排索，每塔每侧每索面 6 根 → **48 根**，
    单阶段、索按 L0 预张 3e-4。截面**故意取 `IY=IZ`**：3D 内核梁局部轴由
    `ez=(0,0,1)` 投影决定，竖向构件（塔柱沿 z）会退化到 IY/IZ 互换的已知
    口径差（见本文件竖轴条目）。本条要验的是"索面配对"，不该被那个口径差
    搅进来，所以把它按零处理。

    不在 `cable_stayed_3d.py` 里重做拓扑：双索面仍由 `dual_plane_3d` 镜像
    （两片梁、横梁、悬臂阶段划分都在那里）。构造函数上只加一个 opt-in 开关
    `cable_planes=2`（第 69 条），**真实双索面斜拉桥建造器**由此可用。

    **(f) 零污染核对**

    `model_spec_3d.py` / 内核 / 既有 `.dat` 一行未改；`mirror_groups` 的
    公开行为与 `info` 键保持不变（族 A1 逐组相同；`verify_inverse_grouped_3d`
    的 A/B/C 12/12 通过）。新产物只写 `out/plane/`。

    **(g) 未完成项（如实登记）**

    - ~~双索面**真实斜拉桥建造器**未做（本条的模型只存在于验证脚本里）。~~
      已由第 69 条补上（`build_cable_stayed_3d(cable_planes=2)`）。
    - 与 Midas Civil 无应力状态法对拍仍等 API。
    - 反演仍未接 UI；`plane_groups` 目前只有 Python 接口。

69. **【双索面真实建造器：`cable_planes=2` + 塔柱横撑 + 扭转定位解除（2026-12-13）】**

    **(a) 缺口是什么**

    第 68 条把"索怎么配对"（`plane_groups`）做完了，但**参数化建造器**
    `cable_stayed_3d.build_cable_stayed_3d` 没有双索面入口：UI / 施工向导 /
    `fem_eigen_cable` / `mct_io` 都是直接调它，调它就只能得到单索面。
    双索面此前只有两条来源——NL 文本路径（`model_doc` 调 `mirror_to_dual_plane`）
    与验证脚本自带的 `build_double_plane`。

    做法：**不重做拓扑**，镜像仍由 `dual_plane_3d` 负责（两片梁各半截面 +
    横梁逐站 + 索数翻倍 + 阶段映射），建造器只加 `cable_planes=1|2`（默认 1，
    `.dat` 哈希 `8a1f870f5e286412` 逐字节不变）。镜像侧新增两件事——塔柱横撑、
    主梁扭转定位解除——都做成 opt-in（默认关，既有归档不动）。

    **(b) 塔柱横撑（`tower_struts=(0.5,0.75,1.0)`）**

    镜像出来的"两肢塔柱"原本是两根**独立柱**（各自固结在基础、各自承担本
    索面的索力），没有横撑。加撑的判据是几何自证：两个节点是镜像对、都不是
    主梁节点、`x` 与 `z` 逐位相等；高度比必须**命中实际节点标高**，命中不了
    就当场报错并列出可用标高——就近吸附会把横撑放到设计没有的位置，图上
    看不出来、刚度却变了。横撑沿用塔肢的单元类型/实常数（镜像后已是"一条腿"
    的量），随塔柱在第 1 阶段激活。实测：60 m 塔 → 3 道撑（30/45/60 m）、
    每塔 3 根共 6 根、单元 272 → 343。
    **横撑自重不计入**（是后加的单元，未补分布荷载），量级 < 全桥 0.1%。

    **(c) 主梁 `(4,4)` 扭转定位必须解除（本条的实质发现）**

    单索面建造器给**每个**主梁节点挂一条 `DOF4`（绕纵轴转角）约束——一条
    梁线的扭转刚度为 0，不锁住就是机构，所以它必须留。镜像把这个约束原样
    复制到两片梁上，于是双索面模型的扭转被锁成 ∞：实测同一偏载（单侧
    `q=100 kN/m`）下，两片梁差异挠度 **0.294 mm**；解除后 **44.6 mm**，
    **差 152 倍**。对称恒载看不出任何异常（B3/B4 位移逐位对称），所以此前
    45/45 的双索面守卫全绿也没暴露它——**只有偏载才暴露**。
    处置：镜像加 `release_deck_torsion`（默认 `False`，NL 路径与 CB3D27/28
    归档不动），参数化建造器双索面默认 `True`。只解**主梁节点**上的 `(4,4)`：
    塔底那组是 `(d,d)` 逐个写的固结约束，按 `dofs` 全局匹配会把塔从地上拔起来。
    实测解除 65 条/片、约束总数 81→32/片，残留的 `(2,2)` 只在塔底那 4 个
    （6 向固结）节点上。

    **(d) 实测（真实尺度：主跨 200 m、每塔每侧 12 根 → 单 48 / 双 96 根索）**

    | 判据 | 结果 |
    |---|---|
    | 拓扑 | 节点 91→182、单元 136→343（272 + 横梁 65 + 横撑 6）、索 48→96 |
    | 阶段 | 15 阶段；343 个单元**各激活一次**（无重复无遗漏）；横撑在阶段 1 |
    | 收敛 | 15/15 阶段 Newton 收敛；成桥态 96 根索目标偏差 max **4.40e-05**、中位 1.04e-06 |
    | 对称 | 绕竖轴 180° 与 y 镜像：位移差 **0.00e+00**（91 对节点）；索力镜像差 0 |
    | **总钢量守恒等价** | 单根截面减半（3000 mm²）时，双索面左片 91 个同号节点位移与单索面**逐位相同**（uz 差 0.00e+00、u1..3 差 6.1e-14 m） |
    | 同截面软化 | 双索面跨中 −149.5 mm vs 单 −112.5 mm（比 **1.330**）；截面减半后 −112.5 mm（比 1.000） |
    | 软化归因 | 索自重清零后比 **1.063**（结构本身只差 6%）→ 差额全是"索数翻倍而单根截面不变"带来的索自重翻倍 |
    | 分组 | 96 索 → **24 个四元组**、0 partial、几何偏差全 0 |
    | 反演 | 小双索面（32 索 → 8 组）12 轮 29 次正演、秩 8/8、残差 0.205 mm（自由态 1.03 mm）；组内 L0 逐位相同；解场 180° 对称 0.00e+00 |

    **最强的一条锚点是"总钢量守恒等价"**：两片梁各半截面 + 两倍索各半力，
    对称响应本来就该等价，实测逐位相同——说明镜像没有引入任何力学走样，
    也说明同截面那 1.33 倍不是"双索面更柔"，而是总钢量真的翻倍了。要保持
    总钢量不变就传 `cable_area_mm2/2`（建造器注释已写明）。

    **(e) 四个新坑**

    1. **`trib` 右半边符号写反**（`(x - xs[i+1])` 应为 `(xs[i+1] - x)`）：
       偏载工况的节点荷载变成"端节点为正、其余为 0"，两片梁差异挠度恰好
       0.0 ——看起来像"约束把扭转锁死了"，其实是**荷载没加上**。凡"结果恰好
       等于某条期望值"，先查输入。
    2. **对称判据用 `(x,y)` 建索引**：塔肢节点与塔底/塔位主梁节点在 `(x,y)`
       上同坐标，13 个塔肢节点塌成一个，判据退化成"自己和自己比"（恒过）。
       键必须带 `z`，且容忍同坐标多节点（塔底与塔位主梁 z 也相同）。
    3. **`l0_of` 不能只看 `stages[0]`**：施工模型的 `L0` 写在**该索首次激活
       的阶段**上，`stages[0]` 只有 0 号块，直接取会 KeyError（不是静默 0）。
    4. **中间阶段调索本来就未达标**：双索面未达标在阶段 8/11、单索面在
       10/12（各自 2 个），最低 T/目标 **0.031 / 0.065**——这不是镜像引入的，
       是"把成桥目标力直接作为中途张拉目标"这个既有口径的性质；成桥态由
       末阶段统一调索闭合（96 根目标偏差 ≤4.4e-5）。**如实登记，未修**。
    5. **"塔肢"识别被索节点污染**：只用"镜像对 + 非主梁节点"筛塔肢，悬索的
       主缆/吊索节点全部符合（同为镜像对、不在主梁上），于是 `h_max` 变成索
       标高、横撑可能被架到索节点之间——不报错、但结构是错的。改为只认
       **竖直梁单元的端点**后，悬索塔肢清单回到 `[0.833, 9.667, 18.5,
       27.333, 36.167, 45]`（6 段塔），斜拉桥仍是 30/45/60。

    **(f) 零污染核对**

    内核一行未改；`model_spec_3d.py` 未改；`cable_planes=1` 的 `.dat` 哈希
    与冻结值逐字节相同（A1）；`mirror_to_dual_plane` 的两个新参数默认关，
    NL 路径 `verify_dual_plane_3d` **45/45**、`run_all check --strict-hash`
    **45/45**、`output_parity` **7/7**、`verify_cable_3d` 32/32、`verify_mct_io`
    91/91 全部不变。新守卫 `cases/verify_dual_plane_builder.py` **25/25**；
    后续为 NL 路径统一补了 F 族 4 条（F1/F2 斜拉悬索主梁无 `(4,4)`、F3 拱桥
    仍保留、F4 CB3D25 单索面 `.dat` 逐字节不变），现 **29/29**。

    **(g) 未完成项（如实登记）**

    - **NL 文本路径已统一（本条收口）**：`model_doc` 的斜拉 / 悬索两处镜像
      调用现在传 `release_deck_torsion=True`，与参数化建造器同口径；
      CB3D27/28 的 `.dat` / `.inp` / ANSYS 结果已重刷重跑（PASS，见 (h)）。
      拱桥双索面**仍保留** `(4,4)`：镜像对 `arch_3d` 不解主梁定位，且两片
      拱肋之间没有横撑（横向联系未建模）——由 F3 显式锁住的登记项，不是漏改。
    - 双索面**横梁截面**取"主梁半截面"（`dual_plane_3d` 既有口径），没有按
      真实横梁高度/间距标定；横撑自重未计入。
    - 塔柱 `IY=IZ` 的既有简化未改（竖向构件 IY/IZ 口径差见本文件竖轴条目，
      横向偏刚 `(h/b)²=2.25` 倍）——改它会动单索面冻结基线。
    - 与 Midas Civil 无应力状态法对拍仍等 API。
    - 反演已接 UI，见第 70 条。

    **(h) NL 路径统一的连带重刷（含一个此前未发现的遗留）**

    重刷 CB3D27/28 时发现归档**本来就已过期**：`2a562ef` 把横梁截面从
    "二次折半（1/4 原截面）"改成"与单条梁线同为 1/2"，但只改了代码与守卫，
    这两个归档的 `.dat` 一直没重跑。所以本次重刷同时带进两处差异：
    横梁截面 0.19744 → 0.39488 m²（IY/IZ/J/WT/WB 同倍）、主梁 (4,4) 解除
    42 条/模型。对拍结果与旧归档逐项对照：

    | 项 | CB3D27 | CB3D28 |
    |---|---|---|
    | 求解 | 10 轮收敛、converged=1 | 16 轮 completion、coop_ok=1 |
    | 协作指标 | 分担 90.4886 / 9.5114%、四类残差**逐字节不变** | r_stay=3.3750e-3、r_tower=4.7601e-2，与旧归档相同 |
    | 对拍相对差 | 位移 3.97e-4 / 索力 3.19e-5 / 反力 3.14e-5 | 位移 3.16e-4 / 索力 2.48e-5 / 反力 2.71e-5（判据 2e-3） |
    | 总判定 | PASS | PASS |
    | `_completion_trace.txt` | — | **逐字节不变** |

    唯一可见的数值变化是 CB3D27 的基频：`f1_vertical` **9.56226 → 8.61926 Hz**
    （冲击系数 1.38326 → 1.36491）。来源是横梁截面翻倍后的**质量**——频率按
    √(k/m)，横梁只做横向传力、对竖向刚度贡献很小，质量却随 A 翻倍（50 根
    ×12 m×0.39488 m² ≈ 1.8 kt）。这条不进对拍判据，也不宣称"更正确"，它是
    横梁截面口径修正的必然结果；要按真实横梁标定仍是 (g) 的未完成项。

70. **【无应力状态法反演接入 UI（2026-12-14）】**

    **(a) 缺口**

    反演只有 Python 接口（`solve_inverse`），界面用户拿不到。第 67 条 (g)
    把它登记为未完成项；第 69 条 (g) 又重申了一次。

    **(b) 实现（`ui_3d._inverse_block`，只在"斜拉桥 + 施工阶段"上出现）**

    - 目标：每根索的**梁端节点**竖向位移（设计线形 = 0，可填预拱偏移 mm）；
    - 变量：双索面按 `plane_groups` 分层（四元组）、单索面按 `mirror_groups`
      配对，另给"逐根（不分组）"；
    - 参数只有 4 个：目标位移 mm、分组方式、Tikhonov `reg`（0/0.01/0.05/0.1）、
      迭代上限（默认 8）；
    - 结果：状态 / 残差 max / 轮数 / 正演次数 / 秩 + 下料表（组名、索数、
      相对改动 %、L0 min/max、索号）+ CSV 下载 + 轨迹文本；
    - **不回写模型**：施工控制要的是一张下料表，不是自动改掉用户填的 L0；
    - 结果按 `res.fingerprint` 失效（换模型或改参数后旧表立即隐藏）；
    - **不点按钮不迭代**：opt-in 落在 UI 层，页面刷新不会偷偷跑几十次正演。

    **(c) `_inverse_rows` 抽成纯函数**

    三种变量形态在这里收口：分组相对量 `L0=L0⁰(1+x)`、分组绝对量
    `L0=L0⁰+x`、逐根 `x` 本身是 L0（米）。**换算只此一处**——界面里再算一遍
    就会与求解器分叉（A 族锁的就是这件事）。

    **(d) 两个坑**

    1. **`residual_phys` 是逐目标的列表，不是标量**（`[r_i·scale_i/w_i]`）。
       直接 `f"{r['residual_phys']*1e3:.3f}"` 报
       `TypeError: can't multiply sequence by non-int`，界面第一版就是这么崩的。
       靠 AppTest 渲染判据抓到——纯函数测试与端到端力学测试都碰不到 st 参数。
    2. **"主梁节点"不能按坐标筛**：塔梁固结节点只连塔柱（六向固结，含
       `(4,4)`），但坐标同样是 z≈0、|y|=B/2。按坐标筛会把固结约束当成
       "主梁没解除"，F1/F2 第一版各误报 4 条。判据改为"real=1 梁单元端点"。
    3. **函数内 `import` 只在按钮 if 体执行的那次 rerun 绑定**：结果分支用
       `Variable` 读基准 L0，第一次写成了按钮块里的局部 import，于是第二次
       rerun（button 回到 False）走结果分支时 `NameError`。AppTest 只跑一次
       抓不到——**必须显式再 run 一次**（E4）。

    **(e) 判据 19 条（`cases/verify_inverse_ui_3d.py`，19/19）**

    A 换算 6 条（三种形态 / 解里没有该变量就跳过 / 非 L0 变量不进表 /
    极端值不做静默截断）；B 源码契约 5 条（定义与调用点、`solve_inverse`
    只在按钮 if 体内、指纹失效、出现条件、双索面才给分层）；C 分组 2 条
    （双索面四元组无 partial、单索面二元组）；D 端到端 2 条（小模型真跑
    2 轮 11 次正演、表里 L0 与 `x` 逐个吻合）；E AppTest 4 条（渲染无异常
    且未点击无表、点击后出表 + CSV、迭代上限=1 时如实报未收敛并给建议、
    二次 rerun 结果仍可渲染）。

    **(f) 零污染**

    内核未改、反演核心未改、`model_spec_3d` 未改。`_inverse_block` 只在
    `res.kind == "cable_stayed"` 分支调用，其余桥型与非施工阶段模型完全不
    经过它。回归：`verify_inverse_ui_3d` 19/19、`verify_inverse_l0_3d` 33/33、
    `verify_inverse_grouped_3d` 20/20、`verify_precision_optin_3d` 13/13、
    `verify_dual_plane_3d` 45/45、`verify_dual_plane_builder` 29/29、
    `output_parity` 7/7、`run_all check --strict-hash` 45/45。

71. **【横梁截面标定 + 拱桥横向联系（2026-12-14）】**

    **(a) 两处口径缺口（都登记在第 69 条 (g)）**

    1. **横梁截面**一直是「主梁半截面」的替身：镜像直接 `deepcopy` 单条梁线
       的实常数。斜拉算例里这等于给横梁一个 **4.233 m²** 的混凝土箱（24 m 宽
       主梁箱的一半），而真实横梁是 0.6×2.0 m、板厚 16/12 mm、**A=0.066 m²**
       的独立钢箱——差 **63.7 倍**。CB3D27 的基频正是被这份虚高质量压下去的
       （第 69 条 (h)）。
    2. **拱桥双索面没有横向联系**：镜像只在**主梁**节点之间加横梁，两片拱肋
       之间什么都没有，于是拱肋 `(2,2)` 平面外定位与主梁 `(4,4)` 扭转定位
       必须留着（删了早期阶段直接奇异）。F3 把这条登记成「如实保留，未统一」。

    **(b) 实现（两族都是 opt-in，默认 `.dat` 逐字节不变）**

    - `mirror_to_dual_plane(..., cross_box=(b,h,tf,tw), cross_spacing=...)`：
      A/IY/IZ/J/WT/WB/AW 全部按箱形解析式重算（强轴与扭转取
      `grillage_3d.box_section`，弱轴 `IZ` 由同一箱形假设的 `∫y²dA` 现算，
      新增 `_box_iz`）；`cross_spacing` 按
      `n = 模型横梁间距(中位数) ÷ 真实间距` 把截面线性放大（等效集中）。
      `cross_spacing` 不给 `cross_box` 直接报错；非法截面（翼缘超厚、非四元、
      负间距）一律中文硬拦，不静默回落旧口径。
    - `mirror_to_dual_plane(..., rib_braces=True, rib_brace_box=(b,h,tf,tw),
      rib_brace_step, rib_brace_skip_ends)`：在 `info["arch_node_ids"]` 上逐站
      加横撑（跳过两端拱脚），横撑**另建实常数 + 单元类型**——不是等强拱肋：
      500 m 拱的拱肋箱 5×7 m/45 mm、A=1.121 m²，15 道 24 m 等强横撑自重约
      31 MN，与两片拱肋总重同量级；自重 `A·ρ·g·B` 以竖向节点力写进各自
      激活阶段。有横撑时才允许（并由 NL 路径默认）解除拱肋 `(2,2)`、主梁
      `(4,4)`；`release_deck_torsion=True` 而无 `rib_braces` 直接报错。
    - 建造器/入口：`build_cable_stayed_3d(cross_box=, cross_spacing=)`；
      `model_doc._build_arch_3d` 传 `rib_braces`（默认 True）+ 构造横撑截面
      `(0.5·arch_b, 0.4·arch_h, 20 mm, 16 mm)`；三个 NL 镜像调用都读
      `cross_box / cross_spacing`（缺省 None → 旧口径）。

    **(c) 实测**

    | 项 | 结果 |
    |---|---|
    | 横梁截面 | 半截面 A=4.2330 m² → 真实 0.06643 m²（**63.7 倍**）；IZ 0.00466 m⁴ |
    | 间距折算 | 模型中位间距 6.250 m ÷ 3.0 m = **2.083 根/道**，A 0.13840 m² 线性放大 |
    | 偏载（单侧 q=100 kN/m，200 m 斜拉） | 差 44.6 → **93.4 mm（2.09 倍）**；平均挠度 391.8 → 391.3 mm（**0.1%**） |
    | 拱肋横撑 | 15 根（17 个拱肋节点跳过 2 个拱脚）、A 0.06643 m²（拱肋 1.1210 m²） |
    | 横撑自重 | 122.8 kN/根 × 15 = **1.842 MN**，逐阶段只差竖向、总量吻合 |
    | 拱桥双索面静力 | 72 节点 / 150 单元 / 18 阶段 **18/18 收敛**；成桥 uz 的 y 镜像差 **0.00e+00**（36 对） |
    | 横向风载（单侧 20 kN/节点） | 带横撑两肋跨中 uy **101.1 / 101.0 mm（差 0.0%）**、横撑最大轴力 10.4 kN；无横撑被 `(2,2)` 锁死**恒 0** |

    **(d) 四个坑**

    1. **`first_stage_of_node` 的 `setdefault` 取的是「先碰到的那一段」**：
       拱肋节点同属相邻两个吊装段，而右半跨段的激活阶段是**递减**的
       （合拢段编号在跨中、阶段号最大），按单元 id 顺序 setdefault 会拿到
       较晚那一段 → 7 根横撑被推迟 1~2 个阶段激活、自重晚到。必须取 min。
       塔柱横撑走同一张表，一并修正。
    2. **横撑不能沿用拱肋截面**：等强横撑（A=1.121 m²）在 24 m 跨径上自重
       约 2.07 MN/根 × 15 根 ≈ 31 MN，与两片拱肋（各 ≈15.8 MN）同量级，
       等于凭空把拱圈压重一倍。截面必须由调用方显式给。
    3. **横撑单元类型要「两端都是拱肋节点」才认**：拱肋节点上同时挂着吊杆
       TRUSS 与扣索 CABLE，按「第一个碰到的单元」取类型会得到一根只受拉的
       横撑（不报错、结构是错的）。
    4. **竖向偏载验不出横撑在传力**：拱桥的偏载差异挠度在「解除/锁死」间是
       4.5 → 111 mm（25 倍，与 E 族同方向），但那 111 mm 全来自主梁
       `(4,4)`：竖向偏载经吊杆只传竖向，两片拱肋之间没有横向外载，横撑
       几乎不受力（最大 3.4 kN）。要验「横撑真在传力」必须另加横向工况（H5）。

    **(e) 判据**

    `cases/verify_dual_plane_builder.py` **39/39**（原 A–F 29 条 + 新两族 10 条）：

    - G1 截面按箱形解析值（A/IY/IZ 逐位核对）且与旧口径差 ≥10 倍；
      G2 折算根数与中位间距一致、A 线性；G3 只改扭转不改竖向（≥1.5 倍、
      平均挠度 ≤1%）；G4 非法截面/间距四类中文硬拦。
    - H1 拓扑（15 根、y=±B/2、同 x、z>0、独立小箱）；H2 阶段归属与激活完备
      （150/150、0 重复 0 遗漏 0 错位）；H3 自重逐阶段比差 1.842 MN、只差
      竖向；H4 18/18 收敛 + 镜像 0.00e+00；H5 横向风载两肋同步且横撑有轴力、
      无横撑恒 0；H6 不给横撑时与既有口径逐项一致（`(2,2)` 30、`(4,4)` 34、
      单元 135 = 2×59+17）。

    F3 判据随之改写：拱双索面 NL 现在**有 15 根拱肋横撑、`(2,2)` 与 `(4,4)`
    全 0**——第 69 条 (g) 那条「拱桥仍保留」的登记项**关闭**，NL 三族口径统一。

    **(f) 零污染与回归**

    内核一行未改、`model_spec_3d` 未改；`cable_planes=1` 的 `.dat` 哈希
    `8a1f870f5e286412` 逐字节不变，CB3D25 单索面归档逐字节相同（F4）。
    回归：`run_all check --strict-hash` **45/45**、`output_parity` **7/7**、
    `verify_dual_plane_builder` **39/39**、`verify_inverse_plane_3d` 16/16、
    `verify_inverse_grouped_3d` 20/20、`verify_inverse_l0_3d` 33/33、
    `verify_inverse_ui_3d` 19/19、`verify_generality_3d --ansys
    --rebuild-contrast` 8 族/118 条（报告与归档逐字节相同）、
    `verify_3d_contract_gaps` 50/50、`verify_precision_optin_3d` 13/13、
    `verify_nl_to_cases` 16/16。源码指纹按本次 4 个文件（3 个 Studio 源 +
    1 个驱动）重新 freeze。**命名不一致如实登记**：第 70 条 (f) 引用的
    `verify_dual_plane_3d` 在仓库里没有同名文件，实际对应
    `verify_inverse_plane_3d`（16/16）；不改历史条目，仅在此更正。

    **(g) 未完成项**

    - 横撑截面仍是**构造假定**（0.5·拱肋宽 × 0.4·拱肋高、20/16 mm 板），真实
      设计要按图纸传 `rib_brace_box`；且只建了一字撑，没有 K 撑/斜撑。
    - **横梁换成真实截面会让桥面扭转变软 2.09 倍**：本模型的桥面只有两条
      梁线 + 横梁，**没有板单元**，旧口径的「半个主梁箱」实际上同时在替桥面
      板承担横向传力。要真按真实横梁标定，得先补桥面板/横向分布口径（否则
      偏载结果偏柔）——这也是 `cross_box` 默认不打开的原因，如实登记。
    - 塔柱横撑自重仍未计入（< 全桥 0.1%），与第 69 条 (g) 同一条。
    - Midas 无应力状态法对拍仍等 API。

72. **【塔柱横撑自重 + 桥面板翼缘 + 拱肋交叉斜撑（2026-12-14）】**

    **(a) 三条缺口（都是第 71 条 (g) 里登记的"未完成")**

    1. **塔柱横撑自重未计**。第 69 条写的"< 全桥 0.1%"是错的：横撑沿用塔肢
       实常数（3×4.5 m 的混凝土柱，镜像折半后 A=6.75 m²），12 m 一根
       **1.99 MN**、6 根 **11.92 MN ≈ 桥面恒载（36 MN）的 33%**。
    2. **桥面板没有位置**。`cross_box` 换成真实横梁后偏载差从 44.6 mm 涨到
       93.4 mm，因为旧口径的"主梁半截面"一直在替未建模的桥面板传力；
       不补板的刚度就不敢开 `cross_box`。
    3. **拱肋横撑只有一字撑**，没有交叉斜撑，也没有对 K 撑的明确拒绝。

    **(b) 实现（全部 opt-in，默认逐字节不变）**

    - `mirror_to_dual_plane(..., strut_self_weight=True, tower_strut_box=None)`：
      塔柱横撑自重按 `A·ρ·g·B` 两端各半、写进自己的激活阶段；
      `tower_strut_box=(b,h,tf,tw)` 另建实常数/单元类型给横撑真实截面。
    - `cross_deck=(板厚, 有效翼缘宽)`：新增 `_t_section`，把桥面板并作横梁
      **上翼缘**（总高不变，板占顶部 `tt`、底板 `tf`、腹板夹在中间），
      重算 A/IY/IZ/J/WT/WB/AW；Bredt 扭转的顶板换成板。`bt` 是**每道横梁
      分到的板宽**，乘折算根数超过模型横梁间距即报错（同一块板被相邻两道
      横梁重复叠加，刚度虚高且看不出来）。
    - `rib_brace_form="single"|"X"`：X = 一字撑 + 每相邻两站一对交叉斜撑，
      斜撑可另给 `rib_brace_diag_box`（真实斜撑以轴力为主、通常更细）。
      `"K"` **明确拒绝**：K 撑的中间节点只连平面内杆件，平面外转角没有任何
      刚度，会直接把矩阵带成奇异/病态；真实 K 撑靠节点板与相邻横撑形成空间
      框架，没有图纸不臆造拓扑。

    **(c) 实测（200 m 斜拉双索面 96 索 / 500 m 钢箱拱）**

    | 项 | 数字 |
    |---|---|
    | 塔柱横撑自重 | 沿用塔肢 A=6.75 m² → 6 根 **11.92 MN**（桥面恒载 33%）；`tower_strut_box` 0.8×1.2 m 小箱 A=0.069 m² → **0.12 MN** |
    | 自重对响应的影响 | 桥面 uz 最大差 **0.080 mm**、塔顶 uz **1.204 mm**、全模型最大分量 **3.237 mm**（顺塔肢进基础，只有很小一部分经索回主梁） |
    | 板翼缘截面 | 裸横梁 IY 0.0341 / IZ 0.0047 → 组合（0.25 m×3.0 m、折算 2.083 根）IY **0.1758**（5.1×）/ IZ **1.180**（253×）、A 1.669 m²、y_c 1.801 m |
    | 偏载差异挠度（q=100 kN/m 单侧） | 旧口径 **44.63 mm** → 裸横梁 **93.44** → +板翼缘 **75.49 mm**（比裸横梁收回 19%，仍是旧口径的 **1.69 倍**） |
    | 平均挠度 | 392.1 / 391.7 / 391.9 mm（三者差 ≤1%，横梁只做横向传力） |
    | 交叉斜撑 | 14 节间 × 2 = **28 根**、斜长 39.4~44.3 m、自重 **5.921 MN** 写进激活阶段；18/18 收敛、成桥 uz 镜像 **0.00e+00** |

    结论必须这样读：**补上板翼缘并没有把偏载差拉回旧口径**——旧口径的
    "半个主梁箱"比"真实横梁 + 桥面板翼缘"还要刚 1.69 倍。所以真实横梁
    口径下偏载结果**本来就该比归档柔约 1.7 倍**，这不是新缺陷，而是旧口径
    一直在借板（且借多了）的暴露。`cross_box`/`cross_deck` 仍保持默认关：
    在补上独立的板单元（或桥面板有效宽度按规范标定）之前，不宣称哪个更真。

    **(d) 三个坑**

    1. **`_add_rib_braces` 的阶段表不能共用一张**：斜撑也写进 `by_stage`
       会让同一根斜撑在阶段里被激活两次（内核不报错，刚度被重复装配）。
       改为 `_emit(..., stage_map)` 由调用方给表。
    2. **`etype_by_id` 是快照**：给横撑新建单元类型后忘了补进字典，
       `_area_dens` 直接 `KeyError: 5`（单元类型 id 不等于实常数 id）。
    3. **`cross_spacing=None` 时 `panel` 是 0**，"板宽 × 根数 ≤ 横梁间距"的
       判据会把**所有**合法用例判成重复计入。给 `cross_deck` 时也要先量
       横梁间距（不折算时 `lump` 仍为 1）。

    **(e) 零污染与回归**

    内核一行未改；`cable_planes=1` 的 `.dat` 哈希 `8a1f870f5e286412` 不变；
    CB3D25/27/28 归档逐字节不变（NL 路径不传 `tower_struts`，横撑自重只影响
    参数化建造器的双索面模型）。B6 这条"镜像不引入走样"的锚点显式关掉横撑
    自重——横撑是镜像后**新加**的结构件，单索面根本没有，自重一进来就不再
    逐位可比（实测差 1.2e-3 m）。

    回归：`run_all check --strict-hash` **45/45**、`output_parity` 7/7、
    `verify_dual_plane_builder` **51/51**（新 I/J/K 三族 12 条）、
    `verify_inverse_plane_3d` 16/16、`grouped` 20/20、`l0` 33/33、
    `verify_inverse_ui_3d` 19/19、`verify_generality_3d --ansys
    --rebuild-contrast` 8 族/118 条（报告逐字节相同）、
    `verify_3d_contract_gaps` 50/50、`verify_precision_optin_3d` 13/13、
    `verify_nl_to_cases` 16/16。源码指纹按本次 5 个文件重新 freeze。

    **(f) 未完成项**

    - **K 撑未实现**（理由见 (b)，需要节点板与设计图纸的杆件拓扑）。
    - **横撑/斜撑/塔柱横撑截面仍是构造假定**，没有图纸；`tower_strut_box`
      与 `rib_brace_diag_box` 只是把"可标定"这件事做出来了。
    - **桥面板仍是"有效翼缘"等效**，没有板单元、没有按规范算有效宽度；
      `cross_box`/`cross_deck` 在 UI 上尚未暴露（只走 NL 参数）。
    - **塔肢自身自重仍未计**（与横撑同性质，量级更大：两条 60 m 腿各约
      10 MN）；补它要同时给塔肢自重与横撑自重，否则"横撑有重量、塔腿没
      重量"自相矛盾——本次只补了横撑，如实登记。
      **【更正，2026-12-14，见第 73 条 (a)】这条登记本身是错的**：塔肢自重
      一直都在计（`cable_stayed_3d` 的 `w_tower` 与阶段的 `tower_loads()`），
      200 m 算例实测塔节点荷载合计 **38.08 MN**，与 `A·ρ·g·H·2 = 39.7 MN`
      （3×4.5 m 截面、60 m、两根）一致（差 4% 是最下一段 5 m 未计入）。
      第 72 条只补了横撑自重，把"横撑此前没计"误写成"塔肢也没计"。
    - Midas 无应力状态法对拍仍等 API。

73. **【界面暴露双索面口径 + 统一 NL 塔柱横梁 + 一处错误登记更正（2026-12-14）】**

    **(a) 先纠正一条错登记：塔肢自重一直都在计**

    第 72 条 (f) 写"塔肢自身自重仍未计（两条 60 m 腿各约 10 MN）"，这是错的。
    实测（`build_cable_stayed_3d(main_span=200, side_span=80)`）：塔节点荷载
    合计 **38.08 MN**，而 `A·ρ·g·H·2 = 13.5 m² × 2500 × 9.81 × 60 m × 2
    = 39.7 MN`——差 4% 是因为最下一段（0~5 m）的节点不在 `z>0` 的统计里。
    代码上 `w_tower = tower_A * dens_conc * G` 在成桥态 `loads` 与阶段的
    `tower_loads()` 里都写了。第 72 条补的只是**横撑**自重，把"横撑此前漏了"
    误推成"塔肢也漏了"。该登记项**关闭**，原文保留并加更正标注（不涂改历史结论）。

    **(b) 新发现的真缺陷：NL 双索面没有塔柱横撑**

    `build_cable_stayed_3d` 默认 `tower_struts=(0.5, 0.75, 1.0)`（有横撑），
    而 `model_doc` 的三处镜像调用**从不传**塔柱横撑——同一座"双索面斜拉桥"，
    点界面/写自然语言出来的是两根互不联系的独立塔柱，调建造器 API 出来的是
    有横梁的门形塔。第 71 条统一了 `(4,4)` 扭转口径，漏了这一项。

    修法不能直接抄比例：NL 斜拉的塔是 12 层（比 0.5/0.75/1.0 恰好都能命中），
    但悬索的塔层数由 `tp` 决定（默认 6 层 → 0.75 落在 4.5/6 处**没有节点**），
    而"就近吸附"是明令禁止的。新增 `tower_strut_count`：**按该塔实际节点
    标高等分取 n 道（含塔顶）**，与塔分段数解耦、永远命中。建造器的默认也从
    高度比改成 `tower_strut_count=3`（保留 `tower_struts` 供精确控制）。

    **(c) 界面暴露（第 72 条 (f) 明确列的"未在 UI 暴露"）**

    参数面板是元数据驱动（`model_doc.FIELDS` + `app._render_field`，只有
    float/int/choice/bool/text 五种控件），四元组截面没有对应控件。做法是把
    截面拆成**分项 float**，在 `model_doc` 里拼回元组：

    - 三族新增「索面」choice（1 单 / 2 双）；`when` 控制其余控件只在双索面出现。
    - 斜拉/悬索各 +13 个控件：塔柱横梁道数、计自重、四个截面分项、
      横梁四个截面分项、真实横梁间距、桥面板厚 + 板有效翼缘宽。
    - 拱桥 +7 个：拱肋横撑开关、形式（一字/交叉）、每几站一道、四个截面分项。
    - `_box_parts_of(p, key, parts)`：分项**全空或全 0 = 不启用**；只填一半或
      有负数一律中文报错（"要么全给，要么全留空/全 0"）——半截输入静默变成
      "没启用"是用户看不见的口径变化。
    - `app._render_field` 的 bool 分支改为读 `field.get("default", False)`：
      「塔柱横梁计自重」「拱肋横撑」默认是**开**，沿用 `params.get(key, False)`
      会被渲染成未勾选，用户不动就静默关掉了结构构件。没有写 `default` 的
      既有布尔字段仍然得到 `False`，逐位不变。

    **(d) 实测**

    | 项 | 数字 |
    |---|---|
    | 面板控件数（单→双） | 斜拉 19→32、悬索 23→36、拱 18→25 |
    | 面板默认值零污染 | 三族 `.dat` 与"没有这些键"逐字节相同；斜拉仍是 `8a1f870f5e286412`（与建造器 A1 同一哈希） |
    | 分项 vs 四元组 | `cross_box_b/_h/_tf/_tw` + `cross_deck_tt/_bt` 与 `cross_box=(...)`、`cross_deck=(...)` 建出的 `.dat` **逐字节相同**；横梁 A 1.66920、IY 0.175780 |
    | NL 斜拉 400 m 双索面 | 226 节点 / 397 单元 / 13 阶段 / 6 根塔柱横梁（z=36/84/120，塔高 120）**23.84 MN** |
    | NL 悬索 1000 m 双索面 | 444 节点 / 753 单元 / **无阶段**（横撑自重走顶层 `loads`）/ 6 根（z=29.67/67.33/105）**29.58 MN** |
    | NL 与建造器默认 | 都是 3 道、等分、含塔顶（200 m 算例两边都是 z=20/40/60、6 根、11.92 MN） |
    | 拱桥关掉横撑 | 横撑 0 根、`(2,2)` 30 条、`(4,4)` 34 条全部保留（回到两片互不联系的平行拱肋） |

    **(e) 五个坑**

    1. **无阶段模型的横撑自重必须有去处**：悬索成桥态模型没有 `*STAGE`，
       原来 `_add_tower_struts` 只往 stage 里写、拿不到阶段就抛"自重无处
       安放"。改为 `plain` 列表 → 镜像第 5 步后追加进顶层 `out.loads`。
       **不能分半**：两端节点已是镜像后的节点，各半就是一根横撑的全部重量。
    2. **分项键名前缀必须与实际控件一致**：`_box_parts_of(p, "tower_strut_box",
       ...)` 会去找 `tower_strut_box_b`，而面板给的是 `tower_strut_b`——写错
       不报错、只是**静默不生效**（实测 `tower_strut_A` 仍是塔肢的 6.75 m²）。
       同理 `rib_brace_box` 要写成 `rib_brace`。
    3. **`ModelDoc._info` 只在 `model` 建过之后才有值**：先取 `_info` 再取
       `model` 会拿到 `None`（守卫里连踩两处，表现为 `TypeError: 'NoneType'
       object is not subscriptable`）。
    4. **`rib_braces=False` 时不能顺手解约束**：镜像里已有 `no_rib_link`
       判定，关掉横撑必须同时保留拱肋 `(2,2)` 与主梁 `(4,4)`，否则早期阶段
       直接矩阵奇异。
    5. **横撑标高从高度比改等分后，施工过程的中期调索会变**：未达标阶段从
       2 个变 4 个（阶段 7/8/11 的 T/目标 最低 0.028~0.049，都是"该阶段那根
       索还没张拉到目标"）。B9 的判据由"≤2 个"改为"不超过总阶段数一半、
       且末阶段收敛"，并把每一个列出来——阈值不能绑死在某一个具体建模上。

    **(f) 接口**

    - `mirror_to_dual_plane(..., tower_strut_count=None)` 与 `tower_struts`
      二选一（同时给直接报错）；`count=0` = 不加。
    - `build_cable_stayed_3d(tower_struts=None, tower_strut_count=3)`。
    - `model_doc`：`cable_stayed` / `suspension` / `arch_3d` 三张字段表各加
      1~4 行；`_box_parts_of` / `_rib_brace_box_of` / `_tower_strut_count_of`。

    **(g) 零污染与回归**

    内核一行未改。`cable_planes=1` 的 `.dat` 哈希 `8a1f870f5e286412` 不变；
    CB3D25/27/28 归档逐字节不变（combo 走 `combo_3d` → 镜像，不经 `model_doc`，
    也不传 `tower_strut_count`）。守卫 `verify_dual_plane_builder` **58/58**
    （新增 L1~L7 界面族）。其余：`run_all check --strict-hash` **45/45**
    （源码指纹按本次 5 文件重新 freeze）、`output_parity` 7/7、
    `verify_inverse_plane_3d` 16/16、`grouped` 20/20、`l0` 33/33、
    `verify_inverse_ui_3d` 19/19、`verify_generality_3d --ansys
    --rebuild-contrast` 8 族/118 条（报告逐字节相同）、`verify_3d_contract_gaps`
    50/50、`verify_precision_optin_3d` 13/13、`verify_nl_to_cases` 16/16、
    `verify_construction_wizard` 29/29、`verify_workbench_ui` 50/50、
    `verify_unstressed_state_3d` 11/11。

    **(h) 未完成项**

    - **K 撑**仍未实现（需节点板与杆件拓扑图纸，理由见第 72 条 (b)）。
    - **截面仍是构造假定**：`tower_strut_box` / `rib_brace_box` / `cross_box`
      现在界面上**可以标定**了，但默认值没有图纸依据（塔柱横梁沿用塔肢
      6.75 m²、拱肋横撑取 0.5·肋宽 × 0.4·肋高、横梁取主梁半截面）。
    - **桥面板仍是"有效翼缘"等效**，没有板单元、没有按规范算有效宽度；
      `cross_deck_bt` 是"每道横梁分到的板宽"，规范有效宽度仍需另行确定。
    - **独立包（BridgeStudio-App）早已不同步**：`sync_independent_pkg --check`
      报 0/11 一致，连本次**没改**的 `model_spec_3d.py` / `ui_3d.py` 都 DIFF。
      这是比本次改动更早的既有状态，需要单独一轮同步 + 回归，本次不动。
      **【已完成，2026-12-14，见第 74 条】**，且实际范围远大于此：不是 11 个
      文件，是**整包 94 个前端 + 12 个求解器**。
    - Midas 无应力状态法对拍仍等 API。

74. **【独立包整包同步 + 回归（2026-12-14）】**

    **(a) 问题不是"落后一点"，是三块都漂了**

    1. **前端 21 个发货模块与主仓不同**：`app.py`、`bridge_spec`、
       `cable_stayed_3d`、`combo_3d`、`construction_wizard`、`dual_plane_3d`、
       `export_2d_formats`、`fem_eigen_3d`、`fem_eigen_cable`、
       `fem_eigen_export`、`fem_eigen_stage_nl`、`mct_io`、`model_doc`、
       `model_spec`、`model_spec_3d`、`report_2d`、`report_3d`、`result_3d`、
       `solve_2d`、`solver_3d`、`ui_3d`。核心 `model_doc.py` 的副本对应提交
       `b504d9a`（2026-12-03），此后 **87 个提交**没同步。**全部 21 个旧副本
       的 blob 都用 `git hash-object` 在主仓历史里逐一命中**——是纯历史快照、
       没有独立包私有改动，覆盖安全；这是本次敢整包覆盖的唯一依据（包里没有
       任何源里找不到的改动，孤儿文件也为 0）。
    2. **8 个闭包依赖在包里根本不存在**：`influence_surface_2d/3d`、
       `mct_load_transfer`、`plate_influence_surface`、`plate_shell_3d`、
       `shear3d_detail_3d`、`stability_3d`、`unstressed_inverse_3d`。它们被
       `solver_3d` / `result_3d` / `report_3d` / `mct_io` / `ui_3d` 在**函数内**
       懒引用，所以模块导入正常、点到该功能才 `ModuleNotFoundError`。
    3. **求解器还是 11-17/18 的构建**（内核已到 12-11，差约 3 周），且**缺 4 个
       exe**：`example_3d_report`、`example_3d_influence_surface`、
       `example_3d_stage_backward`、`inerter_td_probe`。同步前
       `solver_3d.capabilities()` 里 `stage_backward` / `influence_surface` /
       `shear3d_detail` 三项是 False，包内对应功能按下去只会报"没编译"。

    **(b) 为什么旧口径看不见这些**

    旧默认作用域是「3 个核心文件 + 闭包缺失依赖 = 11 个」：它只保证
    `verify_apdl_import` / `verify_saddle_ce` 点名的几个文件相等，其余发货模块
    一律不查。于是包里 `solver_3d` / `result_3d` / `report_3d` 与主仓差几周、
    算出来的数不是一回事，守卫照样 11/11 报绿。**发布包的正确性判据是
    「整包子集 == 源」，不是「几个文件相等」。**

    另一处不对称：`SEEDS` 只有 3 个文件，而两个守卫实际点名 5 个
    （`suspension_3d`、`apdl_io` 不在种子里）——种子比守卫窄，`core` 口径
    本身就补不全守卫要求。

    **(c) 改法**

    - `discover_targets(..., scope="full")` 作默认：`full` = **发货子集全量**
      （App 已有 .py ∩ 源）+ 闭包缺失依赖 = 94 个；`core` 保留给临时试探。
      「发货子集」用 App 现有文件定义，**新增模块不自动进发布面**——那是发布
      决策，不由同步脚本代劳。
    - 新增求解器通道：扫发货 .py 的 `*.exe` 字符串面量 → 取 `FEM-Eigen/build`
      里真实存在的（不维护第二份清单，扫描范围限定在发货模块内，所以
      `snap_probe` 之类的验算探针不会被拖进发布包）→ 再并上包里已带的 exe
      = **12 个**。备份分 `solver-build/` 子目录，前端仍在备份根。
    - `SEEDS` 补到守卫点名要求的 5 个。
    - 孤儿（App 有、源已无）**只报不删**，不替发布包做删除决定。

    **(d) 实测**

    | 项 | 同步前 | 同步后 |
    |---|---|---|
    | 前端 | 65/94 一致（21 DIFF + 8 缺失） | **94/94** |
    | 求解器 | 0/12（8 个版本旧 + 4 个缺失） | **12/12** |
    | 备份 | — | `.sync_backup/20261214_110604_810900`，33 MB（前端 29 + exe 8） |
    | 内嵌 runtime 导入 | — | 91 个发货模块 **0 失败** |
    | 各族 `.dat` | — | 8 格（梁/拱/斜拉/悬索 × 2D/3D）与主仓**同哈希** |
    | 端到端（包内自带 exe） | 3 个内核能力 False | **8 个内核全可用**，三族指标与主仓逐字相同 |
    | 界面（AppTest） | — | 0 异常；双索面控件出现、单索面时整行隐藏 |

    **(e) 守卫 `verify_independent_pkg_sync` 39/39**

    A 依赖与作用域 6（含"full 与 core 在存在未被引用的发货模块时必须不同"，
    否则 full 等于白设）、B 求解器发现与备份路径 6、C 备份/同步/复核 7、
    D 负例 3、E 实机整包 94+12 一致 + 无孤儿 + 5 个核心 8、F runtime 导入 +
    `.dat` 同哈希 2、G 端到端 2、H 界面 5。

    **(f) 四个坑**

    1. **AppTest 不把脚本目录加进 `sys.path`**：直接 `AppTest.from_file` 会
       在 `from llm_parser import ...` 处报 `ModuleNotFoundError`，而
       `streamlit run` 自己是会把脚本目录插进去的（`bootstrap` 的
       `_fix_sys_path`）。守卫里必须显式把 App 目录放进 `PYTHONPATH`，否则
       得到的是假失败。
    2. **条件渲染的控件不能按"面板里有"来断言**：`塔柱横梁道数`、`拱肋横撑`
       都挂在 `cable_planes == 2` 下，用默认参数（单索面）取样会全部缺，看
       起来像界面没暴露。判据要成对：单索面**必须没有**、双索面**必须有**
       ——这才验证的是"条件渲染"，不是"写了就渲染"。
    3. **`_exe_literals` 会捞到 `Path(...) / "build" / "xxx.exe"` 这种拼路径**
       的面量（`discrete_solve.py` 的 `inerter_td_probe.exe`），这不是误报，
       按名字过滤后它确实该进包。
    4. **备份目录结构要跟通道分开**：前端文件留在备份根（旧断言
       `backup/a.py` 仍成立），exe 进 `solver-build/`，否则同名文件会互相覆盖。

    **(g) 未完成项**

    - 包内 `runtime/`（python 3.13.5 + pydantic 2.10.3）本次**未动**：与主仓
      解释器/pydantic 恰好同版本，所以 `.dat` 同哈希；**换版本要重跑 (d) 那
      三行**，同哈希不成立就得查是不是 pydantic 序列化差异。
    - exe 同步只按名字对齐，**没有校验来源构建指纹**（不知道某个 exe 是不是
      当前内核 HEAD 编的）。要彻底闭环得让内核构建写版本戳、同步时比对。
    - 求解器集合靠 `*.exe` 面量发现，若某功能把 exe 名拼成 f-string 就漏；
      当前打包集与源码引用一致，但这是**发现式**而非声明式。
    - 包内 `__pycache__` 未清（python 按 mtime 自行失效，本次 91 个模块导入
      未出现 stale pyc 问题）。

75. **【能力可达性：内核有 → 前处理能设 → 后处理能看（2026-12-14）】**

    **(a) 问题不是"少一个开关"，是整条链路只有中间那一段**

    内核侧有一批 opt-in 能力：**校验规则写了**（`ModelSpec3D` 里逐条中文
    报错）、**内核实现了**、**结果解析器也有**，但**界面上没有任何入口**。
    用户只能在脚本里 `model.shear3d = True` 这样手改对象。最刺眼的一例：
    计算书里早就有一整章「带约束成桥目标索力优化」，而界面**没有任何一条
    路径**能把 `OPTIMIZE=1` 打开——那一章永远只能是空的。

    逐个核对的 9 类能力（对应内核 13 个开关）：

    | 能力 | 内核开关 | 缺口形态 |
    |---|---|---|
    | 3D 温度荷载 | `*TEMPERATURE` / `*ELEMENT_TEMPERATURE` | 工作台只有 2D 温度表，3D 无入口；**且 3D 建造器产出的模型上它根本不会生效**（见 (f)） |
    | Timoshenko 剪切 | `*SHEAR3D` + `ASY/ASZ/KY/KZ` | 实常数字段存在，界面无从填 |
    | 非线性稳定全过程 | `STABILITY=1` | 四个 BASIS 全无入口 |
    | 约束方程 | `*CE` + `*CE_PARAMETER` | 罚函数项只能脚本写 |
    | 无应力曲率 κ0 | `K0Y=/K0Z=/K0T=` | 单单元级，无批量入口 |
    | 徐变收缩 | `*CREEP` 三种口径 | 只在 2D 通道有 |
    | 目标索力优化 | `OPTIMIZE=1` | 报告有章、界面无门 |
    | 材料非线性本构 | `MATKIND=` | 无入口 |
    | 成桥态模式与迭代 | `MODE= / MAXLENITER= / SENSITIVITY= / COOP_FIND=1` | 只有默认值 |

    **(b) 为什么旧守卫看不见**

    因为这批能力**不勾的时候什么都不写**：`.dat` 逐位不变（所以哈希类守卫
    全绿）、结果为空（所以报告类守卫也全绿）。缺的既不是"算错"也不是
    "写错"，是**入口不存在**——而所有既有守卫检查的都是"已有入口的行为"。
    这正是要新建一类守卫的原因：判据必须是"内核有 → 界面摸得到 → 后处理
    看得见"三段闭合，而不是"某个已知路径算得对"。

    **(c) 改法：声明式注册表 + 一处判据**

    - `optin_spec.py`（新，9 条 `OptIn`）：每条自带 `fields`（面板控件元
      数据）/`apply`（落到**已建**模型）/`check`（中文预检）/`switch`
      （`.dat` 里的生效记号）/`outputs`/`report`/`needs_cable`/`boundary`。
      新增能力只加一条，不碰界面代码。
    - `ui_optins.py`（新）：按 `GROUPS` 分五组渲染（荷载 → 单元 → 材料 →
      非线性 → 索承体系），勾选后才展开参数；边界写在控件 help 里。
    - `app.py`：应用点钉在 **`doc.validate()` 之后、`ui_3d.render()` 之前**
      ——先让几何参数重建出模型，再把 opt-in 落到这个模型上；报错即
      `st.stop()`，不带着非法配置去求解；`stash()` 存 `applied/notes` 与
      **`.dat` 指纹**，模型一改这块说明自动不再显示。
    - `ModelSpec3D.check_optins()`（新，约 30 行）：**规则只有一份**。原来
      预检写在各字段的 setter 里，只有"先设字段再 build"的时序能跑到；
      界面是"先 build 再改字段"，所以补一个入口把这些规则再跑一遍——而不
      是复制第二套判据（复制出来的两套迟早分叉）。

    **(d) 后处理补齐（对标点）**

    | 新增 | 内容 |
    |---|---|
    | 图 15「非线性稳定全过程」 | λ–\|控制位移\| 曲线 + 极值点标注 + 下降段（球面弧长法真实路径） |
    | 表 `stability_path_table` | 逐增量点 λ / 位移 / 弧长半径 |
    | 表 `shear3d_table` | 逐单元 ASY/ASZ/φy/φz + 三条口径注 |
    | 表 `curvature_table` | 逐单元 κ0y/κ0z + `BASIS` |
    | 表 `influence_surface_table` | 影响面控制值 |
    | 章「专项分析与计算参数」 | 由 `describe(model)` **从模型反推**本次生效了什么，报告能脱离界面复现 |

    伴随产物自动补跑：`shear3d=True` → 自动 `--shear3d-detail`；有
    `K0Y/K0Z` → 自动 `--curvature-detail`。**默认模型一次 exe 都不多跑。**

    **(e) 四类真缺陷（不是"没做"，是"做了但读不到 / 写了但不算"）**

    1. **`COMPLETION` 基准的 `[STABILITY]` 段永远读不到**：内核把它写在
       **主结果文件** `[END]` 前，而 `fem_eigen_cable._read_stability` 只
       找独立的 `*_stability.txt`。于是 `res.stability` 恒为 `{}`，界面与
       报告都当"用户没请求"——静默。修法：新增 `_read_stability_in_result`
       + `result_file` 回落参数（先找独立文件，都没有才读主文件）。
    2. **`shear3d_table` 二次加工同一批 rows**：`_adapt_shear3d_detail`
       存进去的 `rows` 已经是 `shear_table` 产出的**列表**，`tables()` 又
       喂给 `shear_table` → `TypeError: '<' not supported between dict`。
       改为 `isinstance(_rows, dict)` 时才重算。
    3. **「清空全部专项」按了没反应**（实机才发现）：两处叠加——① 带 `key`
       的控件会恢复**上一轮自己存的值**，`value=` 在 key 已存在时被忽略；
       ② `st.rerun()` 会跳过函数末尾的 `_save`，会话里的配置根本没重置。
       两处都清才对。
    4. **3D 温度"写了但不算"**（本轮最值得记的一条）：第 20 条登记的 3D 温度
       通道只在**无阶段线性模型**上验证过（10 m 梁 8/8）。但 3D 建造器
       （`grillage3d` / `beam_bridge` / `arch` / `truss`）**一律产出阶段模型**，
       而阶段求解对顶层温度段直接 `exit 3` 抛 `std::runtime_error`；索承模型
       走 `cable_solver` 非线性找形，**温度段写进去了却被整个忽略**——实测
       同一悬索模型开/关 20 ℃，最大位移**逐位相同（比值 1.0）**。也就是说：
       面板上摆一个「温度荷载」勾选框，用户勾了要么拿到内核 C++ 崩溃串，要么
       拿到一份"看着算了温度、其实没有"的结果。修法两层：
       - `to_dat()` 写入前硬拦（`TEMP3D_STAGE_REJECT` / `TEMP3D_CABLE_IGNORED`
         两个模块级常量，判据文本只有一份，界面预检引用同一份）；
       - `OptIn.needs_stage_free` 让面板在阶段/索承模型上**不出现**该项
         ——摆一个必然报错的勾选框比不摆更糟。

    **(f) 实测（真跑内核，非桩）**

    | 项 | 结果 |
    |---|---|
    | 稳定全过程（`COMPLETION`，增量荷载 1e6 N） | `status=ok`、**133 个平衡点**、报告出章 + 表 + 图 |
    | 剪切明细（`grillage3d` + `KY=KZ=0.85`） | `status=ok`、**222 个单元**、`max_phi=11.294` |
    | 无应力曲率（`k0y=-2.5e-4`） | `curvature_txt` **18308 字节**、`BASIS=unstressed_curvature_fem_only`、出表 |
    | 默认零污染 | 4 个 3D 桥型（斜拉/悬索/拱/梁格）`to_dat()` **逐字节不变** |
    | 界面对照 | 默认全关 → 勾一项 → 非法配置当场中文报错并停 → 清空回全关 |

    稳定全过程的首个可用参数是扫出来的：增量荷载 `1e5 N` 直接
    `ERROR=arc_length_step_collapsed`；`1e6 N` → 133 点 ok；`1e6 / ds0=0.005`
    → 160 点；`5e6 / ds0=0.01` → 70 点。

    **(g) 守卫 `cases/verify_optin_reachability` 111/111（九组）**

    [1] 注册表完整性 8 · [2] **内核开关反向覆盖 27**（13 个开关逐个对拍"有没有
    条目声明"，再逐个查"写出面有没有落点"）· [3] 默认零污染 6 · [4] 逐条生效
    18 · [5] 非法组合中文拒绝 18 · [6] 模型层预检复用 5 · [7] 后处理可达 15
    （每条声明的结果键在 `SolveResult` 上真有字段）· [8] 界面接线顺序 7（AST
    定位 `validate@…` → `apply@…` → `solve@…`）· [9] **实机渲染 7**（AppTest
    真跑界面脚本）。

    第 [2] 组是这轮真正的收获：它是**反向**的——不是"我实现了什么就测什么"，
    而是拿内核开关清单去要求注册表覆盖，少一个就红。以后内核再加开关而前处理
    没跟上，这条会先叫。

    **(h) 连带修复与坑**

    1. **`KINDS_3D` 用错命名空间**：`ModelDoc.kind` 是**逻辑桥型**
       （`arch`/`beam_bridge`），不是建造器键（`arch_3d`/`grillage3d`）；
       `ps_beam` 不是合法 kind（直接抛）。`for_doc` 必须查 `doc.is_3d`。
    2. **`Element3D` 没有 `.real`**：实常数编号在 `ElemTypeDef3D.real` 上，
       取梁实常数要经 `et[e.etype].real` 两层映射。
    3. **`switch=("MODE=",)` 太宽**：所有索承模型都写 `MODE=COMPLETION`，用它
       判"索承专项是否生效"会把默认模型误判成开启。改为
       `("MAXLENITER=","SENSITIVITY=","MODE=TENSION","COOP_FIND=1")`。
    4. **两个内核开关根本没登记**：`*ELEMENT_TEMPERATURE`、`COOP_FIND=1`。
       第 [2] 组一上来就抓到。
    5. **`report_3d.py` 中文里用直引号 `"` 会提前闭合字符串**（SyntaxError），
       改「」。
    6. **图键与表键不是一回事**：图是 `stability_curve`，表是
       `stability_path_table`；查 HTML 时用错键会以为图没出。
    7. **报告里已有「极值点稳定路径」章，不另开新章**——增强既有那一章（加图 +
       BASIS 不可比口径说明），否则同一件事在报告里出现两次。
    8. **`ModelDoc.build()` 返回的是 `ModelDoc` 自己、不是 `ModelSpec3D`**：
       `m = doc.build(); m.uniform_temperature = 20.0` 是在 **doc 对象上挂了个
       野属性**，`m.to_dat()` 走的是 `ModelDoc.to_dat()` → 委托给 spec，于是
       `.dat` 里根本没有温度段——看起来"温度不生效"（本轮真踩：先得到一个
       错误结论）。要改字段一律走 `doc.model`。

    **(i) 未完成项（如实登记）**

    - **3D 温度实际不可用（本轮确认，不是"入口没做"而是"能力不成立"）**：
      内核那条通道（第 20 条，10 m 梁 8/8）只在**无阶段线性模型**上成立，而
      3D 建造器一律产出阶段模型 / 索承非线性模型。所以本轮的处置是「写入面
      硬拦 + 面板不出现」，**不是**把它当 Y 项登记。要真正可用需要二选一：
      给 `Stage3D` 加温度增量字段并让阶段求解消费它（内核 + 前处理都要动），
      或让 3D 建造器支持产出"无阶段线性模型"（现在没有这条路）。矩阵
      `温度荷载` 的 3D 列**保持 N**，不升格。
    - **3D 影响面仍无前处理入口**：`influence_surface` 只在 `solver_3d` 注册
      表里，界面上没有车行道面控件；后处理表 `influence_surface_table` 已就位，
      但用户目前只能经自然语言/工作台间接打开。
    - **`BEAM7`（`kind="BEAM7"`）仍无建造器**：7DOF 梁结果链已闭环（文首
      P0-3 条，2026-12-02），但没有"选一个 7DOF 桥型"的入口。
    - **`MATKIND` 只覆盖 BEAM 矩形等效纤维截面**：工字/箱形截面走不了材料非
      线性，界面上没有提示这一限制（`boundary` 里写了"矩形"）。
    - **稳定全过程的 λ 不是规范稳定安全系数**：它是参考荷载放大倍数，且
      `REFERENCE` / `COMPLETION` / `STAGE` 三种 BASIS 的参考构形不同、**互相
      不可比**。报告里已标注，但界面没有强制用户选 BASIS。
    - **`K0COUPLE=1` 需要同时有 `K0Y/K0Z`**，没有单独的入口——这是内核口径，
      不是界面遗漏，`check` 里已明确报错。
    - Midas 对拍：9 类专项里只有徐变有 Midas 通道（3D 温度那条因能力不成立
      已排除），稳定全过程/目标索力优化/材料非线性**没有第三方对拍**，验证
      依据目前是解析锚点与零污染。

76. **【车行道面影响面：把「内核有、后处理有表、但没人能开」的最后一项接上（2026-12-14）】**

    **(a) 边界条件比别的专项硬：网格必须真实存在**

    影响面不是"勾一个开关"就完事的专项：内核 `surfaceGridNode` 用**交点坐标**
    找节点（给定 `X_NODES`/`Y_NODES`，每个交点必须是坐标 (x_i, y_j) 处真实
    存在的节点），找不到就报「需要规则的节点网格」，**不插值**。所以前处理侧
    必须逐交点预检，否则用户拿到的是指不清哪个交点的内核错误。

    处置：把 `validate_model_3d()` 里那段车行道面预检**抽成
    `ModelSpec3D._lane_surface_check()`**，建模校验（errors+warnings）与
    `check_optins()`（界面"先 build 再改字段"的时序，只用 errors 阻断）共用
    同一份判据。文档里写"规则只有一份"的，这次是真只有一份——不是复制。

    **(b) 三个真缺陷（都是"表键在、行永远不出"那一类）**

    1. **`influence_surface_table` 从上线起就是空架子**：`_adapt_influence_surface`
       只存了 `table()` 的**汇总**（rows/max/min/count），丢了 `values` 与
       `y_nodes`；而 `result_3d.tables()` 要用 `sf["values"]` 才能重建逐纵向
       控制值表。于是表键在、报告有登记、所有源码级断言全绿，**一行也出不来**。
       这正是本轮"假支持"的样本——上一轮那条"新表 influence_surface_table"
       实际是空的。修：适配层把 `values`/`y_nodes` 一起带上来。
    2. **`*INFLUENCE_3D` 是影响线与影响面共用的目标表**：梁格建造器**基线
       自带一条**（活载包络用）。第一版写成 `model.influences = tgts` 直接
       覆盖 → 勾了影响面就把活载包络的响应目标顶掉。改成**保留原有目标、
       新目标追加在后**（内核每个目标写同一个 CSV、只保留最后一个，追加在后
       才轮到本次要看的目标），并实测"主解逐位不变"。
    3. **默认值不为 0 的字段被误报"已填写"**：`apply_all` 的"填了参数但没
       勾选"检查拿 0 当基线，而 `alpha`(1e-5)、`chi`(0.8)、`ctrl_dof`(2)
       这些东西的默认值本身不是 0 → 用户什么都没填也会收到三条"已填写…但
       没有勾选启用"，把真提示淹掉。改成与**字段默认值**比。

    **(c) 实现**

    - `optin_spec.py` 第 10 条 `lane_surface`：网格（纵向/横向节点，支持
      `1-45` 连号）/ 响应目标（`node:dof`）/ 规范或 q、P / DOF / 折减 /
      车道数 / 冲击放大倍数；`switch=("*LANE_SURFACE_3D","*INFLUENCE_3D")`
    - `solver_3d.solve()` 第 3 段伴随产物：模型有 `lane_surface` 才跑
      `example_3d_influence_surface.exe`（默认模型一次 exe 都不多跑）
    - 报告新增「车行道面影响面」章 + `figure_surface_envelope`（逐纵向横向
      最不利包络，横轴用**里程 x** 而不是节点号——节点号顺序不等于里程顺序，
      拿节点号当横轴会画出一条来回折的线）；该图从通用图循环里排除，一图一处
    - `describe()` 同步登记（报告要能脱离界面复现"这些专项到底开没开"）

    **(d) 实测**

    梁格 45 纵向 × 3 横向 = **135 格点**，`influence_surface_table` **45 行**，
    纵向最大 η=4.974e-09（x_node=23）；报告出现该章并挂上包络图。
    **零污染**：勾影响面前后 `disp` / `beam` / `live` / `girder_ends` 逐位相同
    （只有 `influence_surface` 字段与路径不同）。

    **(e) 守卫 `cases/verify_optin_reachability` 136/136（十组）**

    新增 [10] 组是**唯一真跑内核**的一组（约 15 s）：配置应用无错 → 内核
    `status=ok` → 格点数 = 纵向×横向 → 表真出行（≥2 行）→ 报告章出现 →
    包络图挂上 → **主解逐位不变**。前三项源码级断言看不出"表键在、行不出"
    这类假支持，所以必须有这一组。另外 [2] 组补 `*LANE_SURFACE_3D` /
    `*INFLUENCE_3D` 两个内核开关，[5] 组补三条负例（纵向节点不存在 /
    无响应目标 / 既无规范也无 q,p）。"不串带"判据同步修正为「**新增**了
    别人的记号」——`*INFLUENCE_3D` 基线自带，按"存在即串带"会把所有条目判红。

    **(f) 未完成项（如实登记）**

    - **影响面仍是"每模型一个目标"**：内核写同一个 `_surface.csv`，多目标
      只有最后一个。要全部目标得内核改文件名（本轮不改内核），前处理只能
      如实说明"其余目标未取得"。
    - **η 是单位荷载响应（柔度量纲）**，不是设计荷载效应：乘车道荷载、冲击、
      折减、多车道组合那一步没做（报告已写明，不冒充包络）。
    - **无第三方对拍**：影响面没有 Midas/ANSYS 对照，验证依据是"格点数 =
      纵向×横向"、零污染与解析量级（1 N → 1e-9 m 级）。
    - 3D 温度仍不可用（第 75 条 (i) 已登记处置与前提）；`BEAM7` 仍无建造器；
      `MATKIND` 仍只覆盖矩形等效纤维截面。

77. **【逐项完善：影响面多目标 / BEAM7 建造器 / MATKIND 口径 / η→车道荷载效应（2026-12-14）】**

    上一条末尾如实登记了五项"未完成项"。本条按**逐项**口径把它们做掉四项，
    第五项（3D 温度）确认不可做并写明前提。四项各自都修掉了一个"看着是支持、
    实际算不出来"的缺口，也各自留下一条只有真跑才能发现的边界。

    **(a) 影响面多目标：从"只留最后一个"到"逐个各跑一次"**

    内核 `example_3d_influence_surface` 对每个 `*INFLUENCE_3D` 目标都写**同一个**
    `<stem>_surface.csv`，只留最后一个。上一轮的做法是"如实说明其余未取得"——
    那是登记，不是能力。本轮改成 BridgeStudio 侧**逐目标各跑一次**：
    `solver_3d.solve_influence_surfaces_3d()` 对每个目标 `deepcopy` 模型、
    只留一个 `influences`、stem 加 `_t<i>` 后缀，单目标仍只跑一次
    （`len(infs) <= 1` 直接走原路径，不多起进程）。

    适配层 `_adapt_influence_surface` 改为吃 `dict | list`，并修了一个真错：
    单次求解时内核产物是**最后一个**目标，旧代码却把 `targets[0]` 标成来源，
    标签错指。现在 `idx = [len(infs)-1] if single else range(len(raws))`。

    `overwritten` 语义收敛：逐目标路径恒 `False`；`SolverSpec.adapt` 单次直调
    （内核只留最后一个）仍 `True`——旧读者不会 KeyError。

    实测（梁格 45×3 = 135 格点、3 个目标）：**3/3 取得**、三张表各 **45 行**、
    三份 `values` 互不相同、`overwritten=False`；主解 `disp`/`beam`/`live`/
    `girder_ends` 与不开影响面**逐位相同**。

    **(b) BEAM7 建造器：第 7 个桥型，且只能是链状梁**

    新增 `kind="beam7"`（界面「七自由度梁 / 薄壁梁 / 约束扭转」），
    `BUILDERS[("beam7","3d")]="beam7"`、`SOLVER_OF[...]="grillage3d"`。
    双轴对称工字形：`IW=tf·b³·h₀²/24`（填非 0 则覆盖）、`A/Iy/Iz/J` 闭式，
    主解走 `grillage3d`，φ/B 由 `solver_3d` 补跑 `example_3d_report.exe`。

    实测（L=5 m、50 段、T=100 kN·m）：`θ(L)=-1.6533 rad`，与约束扭转闭式
    `TL/(GJ)·[1−tanh(λL)/(λL)]` **rel<1e-4**；自由端 φ=-0.4719 rad/m、
    端部 B=-3048.7 N·m。

    **两条内核崩溃边界（前处理不绕过，直接不产生这种模型）：**

    - **显式 `ACTIVE=1,2,…,n` + BEAM7 → 堆损坏 `0xC0000374`**。同模型去掉
      ACTIVE 就正常；10/20/30/40/50 段全部复现。建造器**不写 ACTIVATE**。
    - **节点度 >2（梁格/网格）改 BEAM7 → 同样堆损坏**，合并 etype 也崩。
      所以 BEAM7 只做独立建造器（链状梁），**不提供"梁格开 BEAM7"的入口**。

    另修一个真缺陷：`validate_model_3d` 的边界/荷载自由度上限硬写 1~6，导致
    **任何挂 BEAM7 的模型都过不了建模校验**。改为按单元类型算 BEAM7 节点集，
    这些节点的自由度上限才放到 7（文案点明"第 7 自由度只给 BEAM7 节点"）。

    **(c) MATKIND：不是"只支持矩形"，是"一律按等效矩形离散"**

    读内核 `fem_3d_nl.hpp::buildCRElemData` 确证三件事：① 只在
    `e.type=="BEAM"` 且 `matKind∈{STEEL,CONCRETE}` 时构造纤维截面；
    ② 任意截面都能算，但按 `h=√(12·Iz/A)`、`b=√(12·Iy/A)` 反推成**等效矩形**，
    真实轮廓（翼缘集中面积）被摊到全高——塑性铰弯矩与屈服顺序有偏差；
    ③ **只有共转列式非线性链路消费**（索承成桥态 `*CABLE_BRIDGE`、
    悬索/斜拉的 `stage_nl`），普通梁桥即便有 `*STAGE` 也走线性阶段内核。

    据此修了两处：`_check_matnl` 原判据 `cable_bridge or stages` 会把"有阶段但
    线性"的模型放行（`.dat` 里写了 MATKIND、内核静默按弹性算）——改为只认
    `cable_bridge`，并给条目加 `needs_cable=True`（非索承模型面板不出现该项）；
    `describe()` 现在直接给出**每个实常数的等效矩形尺寸**（`R1 按 0.300×0.500 m`），
    让"截面被等效了"这件事在报告里可核对，而不是留在源码里。

    **(d) η → 车道荷载效应：把"乘车道荷载"那一步做出来并钉住**

    新增 `surface_load_3d.py`（纯后处理，不动内核）：q 满布正/负影响区（跨零
    按线性插值切分，正负不互相抵消）、P 置于 η 极值处、逐横向网格节点各当
    一条车道中心线取最不利、再乘 `冲击 × 车道数 × 横向折减`。规范模式
    `jtg_d60_peak()` 与内核 `*LANE_3D CODE=JTG_D60` 同口径（qk=10.5 kN/m；
    Pk：L≤5 m 取 270 kN、L≥50 m 取 360 kN，中间线性）。

    解析锚点（**这一步没有任何内核产物可比对，唯一能钉住它的就是闭式解**）：
    简支梁跨中弯矩影响线 L=10 m 三角线峰 L/4=2.5 → `qL²/8+PL/4 = 37500.0`，
    实测**逐位一致**；`_pos_neg_integral([(0,1),(1,-1)]) == (0.25,-0.25)`。

    实测（梁格 3 目标 × 3 横向、JTG D60、冲击 1.25、车道数 3、折减 0.78）：
    `surface_lane_table` / `_2` / `_3` 各 3 行，`extrema` 例
    `max=0.0077825 @x=55.0`、`min=-0.0018711 @x=17.5`；表注与正文写明
    `放大系数 = 1.25 × 3 × 0.78 = 2.925`。守卫另用"同一份 η 按 1/1/1 重算，
    比值必须正好等于 2.925"来证明**系数真乘进数值**——不是只写在表注里。

    报告新增小节「车道荷载效应（η 按影响线加载换算）」：逐目标一张表、
    紧跟影响面表，并写明五条边界（单车道加载 / 影响线法不考虑轴距车长 /
    不做多车道最不利横排组合 / 横向分辨率＝网格间距 / **未与 Midas、ANSYS
    做过该换算的第三方对拍**）。

    **(e) 守卫当前计数**

    `verify_optin_reachability` **154/154**（原 142，新增解析锚点 4 条 +
    效应表 5 条 + 报告小节 3 条 + 默认零污染 1 条）、
    `verify_3d_contract_gaps` **50/50**（K4/K6 判据从"只留最后一个"改为
    "逐个各跑一次、n_ok==n_targets"）、`verify_beam7_results` **32/32**、
    `verify_capability_matrix` **375/375**、`verify_output_parity` **7/7**。

    **(f) 仍未做（不在本轮范围内的部分）**

    - **影响面 / 稳定全过程 / 索力优化 / 材料非线性仍无第三方对拍**：
      这四项的验证依据是解析闭式解、零污染与量级合理性，不是 Midas/ANSYS
      逐值对照（对拍清单见 `cases/midas_validation_report.md` §4/§11）。
    - 3D 温度仍不可用（第 75 条 (i)）：内核温度通道只在无阶段线性模型成立，
      而 3D 建造器一律产出阶段模型或索承非线性模型。
    - BEAM7 只支持链状梁（节点度 ≤2）且不能带显式 `ACTIVE` 列表——
      两条都是内核缺陷，前处理只是不产生这种模型，**不是修好了**。

78. **【BEAM7「能算」是假的：内核越界写 + 建造器漏写 ACTIVE（2026-12-14 修正第 77 条）】**

    第 77 条 (b) 把「BEAM7 + 显式 `ACTIVE=` → 堆损坏 `0xC0000374`」「梁格
    （节点度>2）改 BEAM7 同样崩」当成**内核缺陷边界**登记，并用「不写 ACTIVE」
    绕开。本轮按用户要求**修 bug**，结论是那两条现象背后有**两个真 bug**，
    而且绕开的写法让"主解"一直是假的。

    **(a) 内核 bug：`uTotal` 只有 6 个分量，BEAM7 节点是 7**

    `fem_3d.hpp::solveModel3DStages` 用 `std::map<int, std::array<double,6>>
    uTotal` 按节点累计跨阶段位移，提交时按 `dm.count(id)` 写前 k 个分量。
    BEAM7 节点 k=7，于是 `uTotal[id][6]` **越界写进 std::map 节点（堆）**。
    症状具有欺骗性：崩在求解之后、无错误信息，`returncode=0xC0000374`；
    同一模型把 ACTIVE 去掉就"正常"——因为那时**一个单元都不激活**。
    修：`array<double,7>`，`chordOf` 形参同步（FEM-Eigen `edf2b8f`）。
    BEAM/杆系只写前 6 个分量，数值逐位不变：`test_3d` 115/115、
    `test_3d_nl` 86/86。

    **(b) 前处理 bug：不写 ACTIVE ≠ 全激活，主解全零而报告有数**

    内核 `active` 初值是 0、只按 `st.activate` 置 1。第 77 条的建造器为了
    绕崩溃**不写 ACTIVE**，于是阶段求解的模型里没有任何单元：
    `disp` 全零（不报错、`status=ok`），而 `example_3d_report` 走顶层
    `*CLOAD` 的独立路径照旧给出 φ/B——「报告有 φ/B、主解是 0」能同时成立，
    守卫当时只比 φ/B，全绿。

    实测（修前，默认参数 L=5 m/50 段/T=100 kN·m）：`disp max = 0.0`、
    `n disp = 153`（51 节点 × 3 平动，全零），`beam7.status=ok`。

    **(c) 修后实测**

    - 建造器写全覆盖 `ACTIVE=1..50`：主解 `disp max = 1.6533 rad`，
      θ(L) 与约束扭转闭式 1.6533028 **rel = 1.7e-6**（此前该数只来自
      report 路径，不是主解）。
    - 梁格（45×3 节点、222 单元、**节点度 4**）改 BEAM7：945 个自由度
      正常求解，`disp max = 0.01679 m`，**不再崩溃**。
    - 守卫 `verify_beam7_results` **32 → 34/34**：把「不写 ACTIVE」改成
      「全覆盖 ACTIVE」，新增「主解真有位移（不是全 0）」与「主解 θ(L) 对
      闭式 rel<1e-4」两条。

    **(d) Midas 对拍：主解 306/306（第 77 条 (f) 的"BEAM7 无对拍"部分关闭）**

    新增 `midas_compare_beam7_main.py`：FEM 侧走**主解**（`solver_3d.solve`
    → `grillage3d` 阶段线性内核），Midas 侧普通 6DOF BEAM 同几何/同截面
    （AREA/RXX/RYY/RZZ 取 FEM 实常数），节点 1 固结 `1111110`。

    结果：**306/306 项一致（51 节点 × DX/DY/DZ/RX/RY/RZ），worst_rel
    3.9e-06**（受 Midas 结果表 6 位有效数字限制）；FEM 端部挠度/转角与
    闭式 `PL³/3EI`、`PL²/2EI` 相对偏差 <1e-6。既有 `midas_compare_beam7`
    （φ/B 明细路径）126/126 仍通过。

    口径边界：φ（第 7 自由度）与双力矩 B 是 **FEM-only**，Midas 普通 BEAM
    为 6DOF，不作对拍通过项；比的是 6DOF 共有子集。

    **(e) 影响线/影响面的**基元**也补了 Midas 对拍：η 300/300**

    影响面的可信度取决于 η（单位荷载响应）。新增 `midas_compare_eta_unit.py`：
    在梁的每个节点各放一个 **1 N** 竖向单位荷载当独立静力工况（50 个），
    Midas 解一次、逐工况读位移，与 FEM 同一位置单点荷载的解逐值比较。

    结果：**300/300 一致（50 位置 × 6 分量），worst_rel 3.9e-06**（结果表 6 位
    有效数字的限制）。过程中踩到三条会静默失败的口径，已写进
    `midas-api-verify` skill 第 27 条：

    - `/db/STLD` 的 `Assign` 键必须是**数字 id**（`"P2"` 当键 → 工况不落库，
      随后 `/db/CNLD` 报 `Not Found Key`，看着像节点键错）；
    - `LCNAME` 必须与 `NAME` **逐字相同**，`(ST)` 只是内部后缀：建工况/写荷载
      都不带、**结果表查询要带**（`LOAD_CASE_NAMES=["P2(ST)"]`）；
    - `/db/CNLD` 的力值按 **N** 解释，**不要**按结果表头 `FORCE=TONF` 折算
      （按 9806.65 折会让位移小 4 个数量级）；一次写入 50 个工况可以，但一次
      读 50 个工况的结果表返回空表，按 10 个一批读。

    **(f) 仍未做**

    - **稳定全过程 / 索力优化 / 材料非线性**仍无第三方对拍。
    - η → 车道荷载效应（q/P × 冲击 × 折减 × 多车道）那层仍是本程序侧换算，
      **没有第三方对拍**：已对拍的是 η 本身，不是这一层组合。
    - 「梁格上的 BEAM7」现在**能算**，但其物理语义（多杆交汇处的翘曲率）
      不作本程序宣称能力，建造器仍只造链状梁。

79. **【索力优化：IRLS 取到最差一轮（真 bug）+ Midas 独立求值器对拍（2026-12-14）】**

    用户指令「直接开始索力优化」。这一项此前一直登记为「无第三方对拍」，
    开工第一步就发现它**根本跑不出结果**——不是没对拍，是恒定不采纳。

    **(a) 真 bug：IRLS 取最后一轮 = 取最差一轮**

    `cable_opt_3d.hpp` 的 min-max（切比雪夫）目标用 IRLS：p = 2 → 4 → 8 → 16
    四轮，每轮解一个加权二次型。实测 48 索斜拉桥（Lm=200、Ht=60、q=100 kN/m）：

    | 轮次 | p | 真实 max\|M主梁\| |
    | --- | --- | --- |
    | 起点 | — | 35.50 MN·m |
    | 1 | 2 | **17.05** |
    | 2 | 4 | 19.19 |
    | 3 | 8 | 40.02 |
    | 4 | 16 | 120.82 |

    p 递增只保证**加权二次目标**单调，不保证真实 max|M| 单调（权重被压成
    「只压最强的几个点」，其余点自由漂移，IRLS 的经典退化）。而内核收尾写的是

    ```cpp
    T = Tscale * X;                     // X 是**最后一轮**的解
    out.momentPeak = momentPeak(T);     // 120.82 MN > 35.50 MN
    ```

    于是 `objective_not_improved` 恒成立、`APPLIED=0` 恒成立：**这个功能从上线
    起就没采纳过一次**，而守卫当时只验「段能写出、键能回读」，全绿。

    修法：**保留 best-so-far**（min-max 的语义就是「取各轮里真实达到的峰值
    最小者」，不插值、不回缩），并把「采纳第几轮」写进 `[OPT]` 段新行
    `IRLSBEST=n`——否则报告里 MPEAK（17.05）与迭代表最后一行（120.82）对不上，
    读的人会以为数据自相矛盾。收敛状态取**被采纳那一轮**的状态，不拿最后
    一轮的 `CONVERGED=1` 去标第 1 轮的解。

    修后（默认参数）：`irls_best=1`、`mpeak 35.50 → 17.05 MN`（−52.0%）、
    **成桥态 `[GIRDEREND]` 39.64 → 21.18 MN（−46.6%）**。内核回归
    `test_3d` 115/115、`test_3d_nl` 86/86（BEAM 路径逐位不变）。

    **(b) 另一个真问题：体系守卫恒拒绝，根因是目标函数缺平滑项**

    修好 (a) 之后仍不能采纳——`SYSCHECK_PRED` 显示：

    | 判据 | 预估值 | 判据 | 原方案实测 |
    | --- | --- | --- | --- |
    | 索承担桥面恒载 | 96.09% | >90% 通过 | 99.31% |
    | 支座不上拔 | 1408.5 kN | ≥0 通过 | 250.0 kN |
    | 同跨相邻索力比 | **3.97** | ≤1.5 不通过 | 1.076 |

    少索模型更极端（n=6 → adj 35.7、n=4 → adj 49.7）。这是 min max|M| 的
    **数学必然**：目标只看峰值、约束只有索力箱，没有「相邻索力平滑」项，
    解就会把边跨索压到下限、把少数索顶到上限。**不是数值 bug，是目标函数
    缺项**——加平滑正则属于新增力学能力，不在「修 bug」范围内，本轮不动。

    所以对拍用**用户口径放宽**的体系守卫（`deck_min=80 / deck_max=100 /
    adj_max=8`）取得可采纳算例；放宽不代表默认阈值下也会采纳，结论里写明。

    **(c) Midas 侧：ULFC / Cable Control 没有求解通道**

    逐个探测确认（不只是"没试过"）：

    - `/db/ULF`、`/db/ULFG`、`/db/ULC`、`/db/CC`、`/db/CABLECONTROL`、
      `/db/TUNE`、`/db/TUNING`、`/db/CAGEOPT`… 全部 **404**；只有
      `/db/ULFC`（约束）与 `/db/PTNS`（张拉）可读写。
    - 结果表 `UNKNOWNLOADFACTOR`/`LOADFACTOR`/`CABLECONTROL`/`TUNINGRESULT`
      全部报 `MIDAS CIVIL NX there was an error creating utbl`——**表类型不
      存在**（不是空数据）。
    - 分析控制端点 `/db/ANAL`、`/db/ANOPT`、`/db/ANCTL`、`/db/NLGEOM` 全 **404**，
      **无法通过 API 打开几何非线性**。

    即：Midas 既不能解 min-max 优化，也读不到它自己的调索系数。

    **(d) 换一种对拍：Midas 当独立的目标函数求值器**

    既然两侧的**优化问题不同**（FEM = min max|M|；Midas ULFC = 约束满足 +
    系数平方和），就不存在"优化解逐值相同"这回事。改成可核验的命题：

    > 同一几何 / 截面 / 材料 / 约束 / 恒载，只换索力，主梁 max|My| 在
    > 第三方求解器里是不是 T\* 最小？

    5 个候选，Midas 逐个校准 PTNS（残差 ≤1.1e-12）、解静力、读主梁峰值：

    | 候选索力 | Midas 主梁 max\|My\| |
    | --- | --- |
    | **T\*（FEM 优化解）** | **17.05 MN·m** |
    | T\*×1.05 | 17.06 MN·m |
    | T\*×0.95 | 27.21 MN·m |
    | T0（基线） | 35.50 MN·m |
    | 均匀索力（所有索取 T\* 均值） | 78.52 MN·m |

    **Midas 独立判定 T\* 最优**，比基线降 52.0%；「凭直觉均匀张拉」比基线
    还差 2.2 倍——这条比"某个数对上了"更能说明优化不是凑出来的。

    **(e) 口径差如实登记：不宣称逐值一致**

    同索力下两侧绝对值差 10.4%（基线 39.64 vs 35.50）与 19.5%（T\* 21.18 vs
    17.05）；降幅 FEM −46.6% vs Midas −52.0%。原因：FEM 走共转列式非线性
    （`NLSTEPS=3 / NEWTON=30`），Midas 只有线性静力（API 开不了大位移）。
    为此另试了「两侧都走线性」——FEM 的 `grillage3d` + `Stage3D.tensions`：
    位移 −0.229 m，比非线性（−0.176）更柔，而 Midas 线性是 −0.131，
    **两侧线性口径也不等价**（索长迭代 vs 初拉力，`girder_ends` 在该路径还
    为空）。所以最终**不比成桥态逐值，只比「Midas 侧的候选排序」**——这个
    命题不受口径差污染。

    **(f) 本轮踩到的 Midas 口径（已进 skill/pitfalls 待补）**

    - `/db/STLD` 的 `Assign` 键**必须数字 id**（`"DL"` 当键 → 工况不落库，
      随后分析报「没有输入分析所需的荷载」，看着像荷载没写）；
    - 工况名查询**必须带 `(ST)`**，而 **PS 类型工况也用 `(ST)`**（`PT1(PS)`
      恒空）；建工况/写 `LCNAME` 时都不能带；
    - `/db/PTNS` 的 `TENSION` 按 **N** 解释（输入 682510 → 平衡后 650306，
      差 4.7% 是结构变形，不是 9806.65 的量纲错）；
    - 结果表**不带 `LOAD_CASE_NAMES` 一次读全部**最可靠；带 48 个工况名过滤
      会返回空表，得按 10 个一批；
    - **主梁与塔柱必须分开取峰值**：混在一起时"峰值"变成塔底弯矩
      （153.8 vs 主梁 35.5 MN·m，差 4 倍），对拍直接失真；
    - 线性结构下 PTNS 校准用**影响矩阵一次求解**（每个 PT 工况就是影响矩阵
      的一列），不要用不动点硬撞（实测 15 轮仍在 1.7e3）。

    **(g) 守卫与仍未做**

    `verify_midas_report` **340 → 346/346**（新增 6 条：Midas 侧最优是 T\*、
    候选齐全、PTNS 校准 resid<1e-6、降幅 >40%、均匀索力比 T\* 差 2 倍以上、
    FEM 侧峰值真下降）；`verify_3d_key_parity` 45/45、`verify_optin_reachability`
    154/154、`verify_report_3d` 149/149、`verify_solver_3d` 72/72、
    `verify_capability_matrix` 375/375、`test_3d` 115/115、`test_3d_nl` 86/86。

    **仍未做**：

    - **稳定全过程 / 材料非线性仍无第三方对拍**；索力优化现在有了第三方
      核验，但核的是"候选排序"，不是"成桥态逐值一致"。
    - **目标函数缺平滑项**：默认体系守卫下 min-max 解恒不采纳（adj 4~50
      对 1.5 限值）。要真能用，得在目标里加相邻索力正则——属新增力学，
      不在本轮范围。
    - 几何非线性下的成桥态对拍：需要 Midas GUI 打开大位移（API 无入口），
      或内核提供线性成桥态出口。
    - BEAM7 的 φ/双力矩仍是 FEM-only（Midas 6DOF 无数值）。

80. **【材料非线性有了第三方对拍：理想弹塑性矩形纯弯的三方一致（2026-12-14）】**

    第 79 条 (f) 里「稳定全过程 / 材料非线性仍无第三方对拍」两项，本轮把
    **材料非线性**这一项做掉。做法不是「让两侧算同一个桥梁模型」（那会同时
    引入索长迭代、几何非线性、施工阶段三重口径差），而是挑一个**有严格
    解析解、且只含材料非线性**的最小命题：**理想弹塑性矩形截面悬臂纯弯**。

    **(a) 命题与闭式**

    方截面 0.15×0.15、L=1.0 m、E=2.0e11、fy=235 MPa、切线模量 0：
    `My = fy·I/(h/2) = 132.187 kN·m`、`Mp = fy·b·h²/4 = 198.281 kN·m`
    （`Mp/My = 1.5`，矩形恒等式，可手算复核）、`κy = My/(EI) = 0.0156667`。

    理想弹塑性矩形（深度 h、弹核 |z| ≤ ζ、ζ = (κy/κ)·h/2）的严格解：

        M/Mp = 1 − (4/3)(ζ/h)²  ⇒  **M/My = 1.5 − 0.5(κy/κ)²**（κ ≥ κy）
        ⇒  **κ = κy / √(3 − 2·M/My)**（1 ≤ M/My < 1.5）

    第 79 条那轮我曾把它写错成 `κy/√(1.5 − M/My)`，导致误判「FEM 偏刚 27%」。
    核对方式：把 κ 代回看 M 是否等于目标值——截面探针在 κ=1.291κy 处给
    M/My=1.2，而错式要求 1.826κy。**结论必须用「代回自洽」验，不能只看趋势
    对不对**。

    **(b) FEM 侧（荷载控制，64×64 纤维网格）**

    `solver_3d.solve(model, kind="stage_nl")` → `example_3d_stage_nl.exe`；
    `*R` 写 `MATKIND=STEEL MATFY=2.35e8 MATNFY=64 MATNFZ=64`，端部集中弯矩
    `MY`，κ 由端部挠度反推（纯弯 κ = 2δ/L²）：

    | M/My | κ/κy (FEM 64²) | κ/κy (闭式) | 相对偏差 | 默认 8×4 的偏差 |
    | --- | --- | --- | --- | --- |
    | 0.50 | 0.5000 | 0.5000 | −4.3e−06 | −4.3e−06 |
    | 0.90 | 0.9000 | 0.9000 | −1.6e−05 | −1.6e−05 |
    | 1.10 | 1.1180 | 1.1180 | −1.9e−05 | −1.6e−02 |
    | 1.20 | 1.2911 | 1.2910 | +8.0e−05 | +3.2e−02 |
    | 1.30 | 1.5817 | 1.5811 | +3.8e−04 | **+1.22e−01** |
    | 1.35 | 1.8267 | 1.8257 | +5.4e−04 | +9.3e−02 |
    | 1.40 | 2.2317 | 2.2361 | −1.9e−03 | −8.6e−03 |
    | 1.45 | 3.1557 | 3.1623 | −2.1e−03 | **−2.29e−01** |

    即：**64×64 网格下 FEM 与闭式全段一致到 2×10⁻³**；而**内核默认纤维网格
    （nfy=8、nfz=4）在塑性段偏差是非单调的**（1.3 处 +12%、1.45 处 −23%），
    因为 Gauss 点最外只到 0.906·h/2，既改变「首次屈服曲率」也改变离散塑性
    极限。这是**内核默认参数的精度边界**，不是 bug——但足以说明：接近 Mp
    的算例必须显式给 `MATNFY/MATNFZ`（建议 ≥24），且不能拿默认网格的结果
    去做第三方判据。前处理面板已暴露这两个字段（默认 0 = 用内核默认）。

    **(c) ANSYS 侧（位移控制，二维平面应力）**

    `PLANE182` + `TB,BISO(235e6, 0)` + `NLGEOM,ON`，截面同尺寸、厚 0.15，
    端面按 `Ux = θ·y` 强加刚性转角（**位移控制**；理想弹塑性在极限附近用
    力控制必然发散），反力矩 `M = Σ RFx·y`：

    | κ/κy | M/My (ANSYS) | M/My (闭式) | 相对偏差 |
    | --- | --- | --- | --- |
    | 0.50 | 0.5018 | 0.5000 | +3.5e−03 |
    | 0.90 | 0.9067 | 0.9000 | +7.5e−03 |
    | 1.10 | 1.0950 | 1.0868 | +7.6e−03 |
    | 1.20 | 1.1622 | 1.1528 | +8.2e−03 |
    | 1.30 | 1.2153 | 1.2041 | +9.3e−03 |
    | 1.40 | 1.2574 | 1.2449 | +1.0e−02 |
    | 1.60 | 1.3202 | 1.3047 | +1.2e−02 |
    | 2.00 | 1.3967 | 1.3750 | +1.6e−02 |

    系统偏差 +0.35%→+1.6%（24 个单元沿厚度、全积分 8 节点四边形的离散），
    单调递增、凹向 `Mp = 1.5My` 且未穿透。**FEM 与 ANSYS 在 κ/κy ≤ 1.6 的
    重叠区互相一致到 1.6%** —— 两个独立实现给出同一条 M–κ，这才是
    「第三方」这三个字的落点。

    **(d) 为什么第三方不是 BEAM188**

    一开始就用 BEAM188 + BISO，结果：`M/My = 1.1` 时端部转角仍是
    `1.1·κy·L`（**完全弹性**），到 1.4 时反而比闭式大 45%。原因不是模型错，
    而是 **BEAM188 标准矩形截面的默认截面积分点只有 2×2**，塑性段无法表示
    渐进屈服。试过 `SECTYPE,BEAM,MESH` + `SECWRITE/SECREAD` 给用户截面网格，
    SECWRITE 只接受 PLANE82/PLANE183、`/CLEAR` 后截面失效、pilot 节点在纯
    实体模型里没有转动自由度（`CERIG` 无效，`N` 建的节点只有 3 个平动）——
    三处都是 ANSYS 侧的使用限制，**不是 FEM 的问题**。最终用二维平面应力
    绕开「截面积分点」这一层，连续体的塑性解才是干净基准。**这条要记住：
    拿 BEAM188 判纤维梁的塑性，判的是 ANSYS 的截面积分点，不是你的本构。**

    **(e) 途中修掉的三个「看着像力学错、其实是用法错」**

    - 二维力控制 + 端部集中力偶 → 角点应力集中，`PLANE182` 直接
      `highly distorted`；改成沿端边按 `Fx ∝ y` 分配（解析纯弯轴力）后正常；
    - 理想弹塑性力控制在 1.2My 之后失稳（`LOAD STEP 4 SUBSTEP 5 NOT
      COMPLETED` + 单元畸变）；改**位移控制**（刚性端转动）一次通过；
    - APDL 里 `RF(ii)` 不是合法函数（`No dimensions set for parameter=RF`），
      必须 `*GET,RXi,NODE,ii,RF,FX`；反力只在被约束的自由度上有值。

    **(f) 产物、守卫与口径**

    - `ansys_compare_matnl.py`：生成 APDL → 跑 ANSYS → 同时跑 FEM（64×64 与
      默认 8×4 两组）→ 写 `out/ansys_matnl_result.json`；`--offline` 只做
      闭式 + FEM（CI 无 ANSYS 时用）。
    - `cases/verify_matnl_ansys.py` **18/18**：闭式自洽（Mp/My=1.5、反解互逆）、
      FEM 与闭式 ≤5e−3、ANSYS 与闭式 ≤2e−2、FEM↔ANSYS 重叠区 ≤2e−2、
      M(κ) 严格单调且 κ=2.0κy 仍 <Mp、塑性段刚度递减、**默认 8×4 的偏差
      >5% 且 64×64 至少小一个量级**、三条口径边界在位。产物缺失时整段
      SKIP 并明说，不静默算通过。
    - 截面对比的前提是**矩形**：FEM 的等效矩形离散（h=√(12Iz/A)、
      b=√(12Iy/A)）对真实矩形**精确**，所以可以用它判误差；**非矩形截面
      不适用**，不能拿这条结论去替非矩形截面背书。
    - 不宣称：稳定全过程仍无第三方对拍；不宣称弹塑性**框架/索承体系**
      整体行为已对拍（本轮只对拍了单一构件的 M–κ）；不宣称 ANSYS 侧做了
      硬化/开裂本构（只有 STEEL 的理想弹塑性）。

81. **【稳定全过程有了第三方对拍：面板 opt-in 稳定路径 vs ANSYS 弧长法（2026-12-15）】**

    第 80 条 (f) 里「稳定全过程仍无第三方对拍」这一项本轮做掉。补的不是从零
    开始——内核层已有 CB3D21 成桥态两段对标、CB3D22 越过极值点/下降段、
    CB3D23 施工阶段中间态（`ansys_bridge_completion.py` / `ansys_bridge_limit_point.py` /
    `ansys_stage_stability.py`）；缺的是**面板真正会走的那条路**：
    `optin_spec.apply_all` → `solver_3d.solve` → `cable_solver.exe` 的
    `STABASIS=REFERENCE`（面板默认基准，参考荷载取模型自身顶层 `*CLOAD`）。

    **(a) 顺带修掉面板默认基准整条堵死的真 bug**

    `cable_solver.cpp` 的三种基准分流：`STABASIS=REFERENCE` → `runStabilityMode`
    **提前 return**、只写独立文件 `<stem>_stability.txt`、不产 `<stem>_cable.txt`；
    `STAGE` → `runStageStabilityMode` 提前 return、写 `<stem>_stage_stability.txt`；
    只有 `COMPLETION` 落到主链路、把 `[STABILITY]` 挂在主结果文件 `[END]` 前。
    而 `fem_eigen_cable.solve_cable_bridge` 在 `cable_solver` 返回 0/3 但
    `<stem>_cable.txt` 不存在时一律 `raise RuntimeError("cable_solver 未产出结果文件")`
    ——面板默认基准一开就「求解失败」，其实内核算完了、独立稳定文件已落盘。
    修法（只动包装层、零默认影响）：`_stability_standalone(model)` 判
    `STABILITY=1` 且基准非 `COMPLETION` → 用 `_empty_cable_result(model)` 建
    最小 raw 形状（与 `parse_cable_result` 同键）+ `_read_stability()` 读独立文件，
    `converged` 按 `status=="ok"` 置位；非独立模式仍照旧抛错。已加回归断言到
    `cases/verify_optin_reachability.py`（154 → **155/155**）。

    **(b) 命题与模型：两侧同一物理模型**

    BridgeStudio 默认双塔三跨斜拉桥：**91 节点 / 136 单元 / 48 索 / 113 条竖向
    节点荷载**，`ΣFz = −7.57305e7 N`，控制点为 x 居中的跨中节点 33、DOF=3。
    FEM 侧只填面板必填项（基准 REFERENCE、控制点、控制自由度），其余保持面板默认
    （0 = 内核默认：ds0=0.02、ψ=1、CTRLTARGET=1.0、maxSteps=400）。

    关键的口径处理：默认模型的索实常数带自重 `W=462.051 N/m`，FEM 的 `CABLE`
    在 `W>0` 时走**浅垂度悬链线**关系 `cableTensionFromChord`（`L0=弦长` 时
    参考位形自带自应力），而 ANSYS `LINK180` 是直杆只受拉单元、没有一维垂度
    单元。为让两侧是同一个物理模型，本算例把研究构型的索 `W` 置 0（两侧都是
    **直索 / 只受拉 / 零初应变 / 零自重**）：几何、材料、约束、节点荷载一字不改，
    只动这一个研究参数。

    顺带记录：带索自重的默认构型在 REFERENCE 基准下的路径在 `λ≈0.1667` 折返
    （STATIC 全荷载 `uz33=−0.3821 m`），这是**浅垂度自应力**造成的折返、不是
    数值失稳；且 `u=0` 处 `Fint(0)≠0`，行内起点 `RES=0` 仍按「参考构形」约定
    记录。本轮不改这两处内核约定（会动既有冻结输出），只登记为解读边界。

    **(c) FEM 路径（面板 opt-in 默认路线）**

    `res.stability["points"]`：**53 个平衡点**，`status=ok`、全程 converged；
    `λ` 从 0 严格递增到 **2.640912**，跨中 `UZ` 从 0 单调降到 **−1.002511 m**；
    每步残差最大 0.20 N（相对参考荷载 2.6e−9）、迭代数最多 2。

    **(d) ANSYS 路径（独立实现、`λ=TIME`）**

    同一份模型由 `ansys_bridge_nl.spec_nl_to_apdl` 落成 APDL：BEAM4 + LINK180
    （`KEYOPT,3,3,1` 只受拉）+ `NLGEOM,ON` + `ARCLEN,ON,0.02,1e-8` +
    `NSUBST,2000,5000,20` + `NEQIT,60`。单荷载步把 `*CLOAD` 放大 `LAMMAX=3.0`
    倍、`TIME=3.0`：任意子步施加荷载为 `(t/3)·3F = t·F`，故 **`λ = TIME`**
    （用逐点重合验证了这条，不靠反力求和换算 λ）。实测 **90 个子步**，
    `TIME` 0.0015 → 3.0、`UZ` 0 → −1.1416 m，`NUMBER OF ERROR MESSAGES = 0`。

    **(e) 逐点结果：两侧同一条曲线**

    | 控制位移 u=−UZ (m) | λ_FEM | λ_ANSYS | 差 |
    | --- | --- | --- | --- |
    | 0.10 | 0.263339 | 0.263283 | 5.7e−5 |
    | 0.30 | 0.790125 | 0.789616 | 5.1e−4 |
    | 0.50 | 1.317008 | 1.315600 | 1.4e−3 |
    | 0.80 | 2.107402 | 2.103810 | 3.6e−3 |
    | 1.0025 | 2.640912 | 2.635286 | 5.6e−3 |

    52 个重叠控制位移上：**worst|Δλ| = 5.626e−3**（相对 2.135e−3）、
    **mean|Δλ| = 1.055e−3**；反向插值 `λ=1` 处两侧控制位移
    `u_FEM=0.37967 m` / `u_ANSYS=0.37998 m`（差 3.1e−4 m）。
    误差随 λ 单调增大、量级 0.2%，来源是 BEAM4 应力刚化 vs FEM 共转列式梁
    在同一（研究构型）模型上的单元差异；容差按实测 + 约 2~4 倍余量定标
    （逐点 ≤1e−2、平均 ≤2.5e−3、相对 ≤5e−3），不是编造的合格限值。

    **(f) 产物、守卫与口径**

    - `ansys_compare_stability.py`：建桥 → opt-in → FEM → APDL → 跑 ANSYS →
      逐点比较 → 写 `out/ansys_stability_result.json`；`--offline` 只跑 FEM 并
      **另写** `out/ansys_stability_result_offline.json`（不覆盖完整产物）。
    - `cases/verify_stability_ansys.py` **28/28**：锁模型/入口口径、索 W=0
      研究构型、FEM/ANSYS 路径单调与端点、`λ=TIME`、以及**独立复算**——守卫
      不信 JSON 汇总，自己从原始点列重新插值算最差/平均/相对偏差并与汇总比对；
      含反例断言（终点 λ≥2.5、u≥0.99 m、λ=1 处 u∈[0.30,0.45] m）；
      产物缺失时整段 SKIP 并明说。
    - 边界三条：①索 W=0 研究构型（默认 W=462.051 的带垂度路径不能与 LINK180
      同构，不在本算例）；②`λ=TIME`；③本算例是**单调大变形**路径（λ 0→2.64、
      u 0→1.0 m），**不覆盖越过极值点/下降段**——那部分仍由既有 CB3D22
      （COMPLETION 基准、ANSYS ARCLEN 两段）证明。
    - **细塔构型复核（2026-12-16 更正上一版误记）**：上一版把「塔刚度缩放
      0.02（塔实常数 A×0.02、I/J×0.02²，索 W=0）」试算记成「FEM 在 λ≈0.433
      折返、ANSYS 先在 λ≈0.032 横向失稳并终止，两侧不是同一失稳模式」。
      复核 ANSYS 原始输出后确认这是误读，两侧其实同一条路径：
      ① ANSYS 在 `TIME≈0.0315` 的那行是 `*** WARNING *** One indefinite
      tangent matrix is detected`（切线矩阵出现负特征值的告警、不是终止）。
      对同一细塔模型，FEM 线性屈曲给出最低两阶 λ=0.028783 / 0.028796，模态
      为塔顶纯 UY（侧向分岔）；但模型/荷载关于 y=0 完全对称，球面弧长在对称
      子空间内不扰动就保持 UY≡0（ANSYS 全程 1936 个子步中 33/83/103 号节点
      UY 全为 0），于是两侧都沿同一条对称面内分支走到同一个极值点：
      FEM λmax=0.433090 / u=0.910311 m，ANSYS λmax=0.433528 / u=0.913758 m
      （Δλ=4.4e−4、Δu=3.4e−3 m）。极值点前 72 个控制位移点 worst|Δλ|=8.4e−5；
      极值点后的下降段 329 个点（u 0.221→0.910 m）worst|Δλ|=1.1e−3，两侧在
      上下两条分支上都逐点重合。要进入侧向分支需加侧向扰动/初始缺陷（内核
      `bifurcate` opt-in 默认未从 CLI 启用），这不是 FEM 与 ANSYS 的模型差异。
      ② 上一版看到的 `MAX DISPLACEMENT −24.9 m` 出自未设 `ARCTRM` 的旧探针：
      跑满 2400 子步、在下降段（TIME≈0.0317）收敛失败前最后一个子步的值；
      该值是塔顶**竖向**位移 `UZ83`（对应时刻 `UY83=0`，见上），不是横向位移，
      且发生在折返之后的下降段，不是「先在 λ≈0.032 失稳」。故细塔构型并非
      两侧失稳模式不同；本算例仍以不缩放塔的默认桥型作单调大变形对拍。
    - 顺带修两处既有守卫陈旧项（与稳定力学无关、但让本轮全绿能真跑）：
      `verify_stage_tension_3d.DEFAULT_DAT_SHA` 补第 8 个桥型 `beam7` 的默认
      `.dat` 哈希 `f0007ecf68616dbf`（第 77 条加桥型时漏登记，`verify_stage_tension_3d`
      与 `verify_b_class_spec` 跑到该键即 `KeyError`）；`verify_b_class_spec` 里两处
      第 77 条前的旧计数断言更新为当前值（`solver_3d._registry()` 5→8、
      `model_doc.BUILDERS` 13→14），不新增任何力学。
    - 不宣称：影响面仍无第三方对拍；不宣称带索垂度/自重的 REFERENCE 路径已
      第三方对拍；不宣称面板 opt-in 的 COMPLETION/STAGE 基准由本脚本覆盖
      （由 CB3D21/CB3D22/CB3D23 覆盖）；不宣称 λ 是规范稳定安全系数。

82. **【规范日照折线温度梯度 2D/3D 完整化（2026-12-17）】**

    **(a) 前处理统一口径。** 新增 `temperature_gradient.py`：JTG D60-2015 §4.3.12
    三档铺装预设（水泥混凝土 25/6.7、50 mm 沥青 20/6.7、100 mm 沥青 14/5.5）、
    自定义 T1/T2、反温差 ×-0.5、程序 `A=T2深度(0.10m)` / `B=规范归零深度 A_std`
    映射（H≥0.40 m 取 0.30 m，H<0.40 m 取 H-0.10 m，钢-混凝土取 0.30 m）。箱形/
    工形/圆截面建造器自动生成 `*TEMP_SECTION` 宽度剖面；3D 梁格按纵梁线数拆分，
    默认 `AUTO` 只选带剖面的箱梁纵梁；矩形缺省等效矩形 `A_sec/H`。2D
    `TempProfileDef` 的 A 默认从 0.25 修正为 0.10，选择符 AUTO/空值规范为 ALL，
    修复工作台默认字串 `AUTO` 直接写进 2D `.dat` 导致内核解析报错的问题。

    **(b) 工作台与导出。** 2D/3D 共用「高级输入工作台→边界与荷载→规范日照温度梯度」
    面板（`temperature.profile` 持久化）：铺装/结构类型/反温差/自定义 T1T2/
    H/自动 A-B/单元范围/施加阶段/实时折线预览。2D 无阶段写 `*TEMP_PROFILE`，
    阶段写 `*STAGE_TEMP_PROFILE`；3D 阶段模型只写阶段段并补写参与 BEAM 实常数
    `ALPHA/H`。3D 阶段模型调用 `check_optins()` 复验选择器与阶段契约。2D/3D
    计算书新增「日照温度梯度」输入表，标明 A/B 与规范符号对应关系及组合边界。

    **(c) FEM 内核。** 新增 `temperature_profile.hpp` 共享积分层：分段折线
    `T1→T2→0`、真实 `b(z)` 线性宽度剖面 3 点 Gauss 积分、面积/形心与等效热轴力/
    热弯矩；2D/3D 均解析 `*TEMP_PROFILE`、`*STAGE_TEMP_PROFILE`、`*TEMP_SECTION`。
    3D 线性阶段消费阶段温度并扣除固端力；共转非线性换算为初始轴向应变与曲率，
    跨阶段固化到当时激活的 BEAM（不污染后来激活构件）；2D 多阶段全量平衡补齐
    已施加温度的跨阶段保留（修复旧实现只在当前阶段保留、下一阶段消失）；3D
    倒拆显式拒绝阶段温度，2D 倒拆保留旧不施加行为；非有限参数/非 BEAM/缺梁高显式报错。

    **(d) 验证。** FEM `test_2d` 139/139、`test_3d` 128/128、`test_3d_nl` 95/95；
    BridgeStudio `cases/verify_temperature_gradient.py` **54/54**（含 2D/3D 真跑
    箱形宽度剖面热轴力/热弯矩解析锚点、反温差、阶段、简支自由热变形）、
    `verify_workbench_ui` 50/50、`verify_optin_reachability` 155/155、
    `verify_temperature_load` 13/13、`verify_2d_contract_gaps` 110/110（H4/H9
    精确 Gauss 积分值较旧 400 段矩形积分更贴近解析解，已刷新归档报告）、
    `verify_report_2d` 151/151、`verify_phase1_contracts` 29/29、
    `verify_capability_matrix` 377/377、`verify_midas_feature_gap` 60/60。

    **(e) 边界。** 规范折线仅支持 BEAM（不含 BEAM7/板壳三维温度场/纤维级温度
    自应力），要求竖向对称截面；圆截面宽度剖面为 96 段离散近似。当前温度梯度
    作为独立静力工况，不自动并入恒载+汽车规范组合；Midas 现有 GTMP 对拍仍是
    线性梯度，未宣称双折线逐值对拍完成；2D/3D 倒拆不支持阶段温度。

83. **【阶段 2 第五批：2D 活载完整状态影响线（2026-12-17）】**

    **(a) FEM 内核。** 新增 `live_state_influence_2d.hpp` 与
    `compute2DLiveBeamStateInfluences()`：对每条车道、每个 2D BEAM 两端，在
    同一组位置单位集中力下同时输出 N/My/Vz 影响线、梯形权重、q/P 与冲击系数。
    `example_influence.exe` 新增 opt-in `--live-state-influence`，写
    `<stem>_live_state.txt`（同一 `bridgestudio.live_state_influence` v1 文本，
    basis=`linear_elastic_2d_lane_model`）；不带参数时默认包络/输出不变。
    实现放在 `fem_2d.cpp`，与 `ReusableSolver` 同编译单元，避免 CHOLMOD 头文件
    可见性差异导致类布局/ODR 冲突（本次实测否则 `example_influence` 退出
    `0xC0000374`）。新增 `test_live_state_2d`：逐分量 `computeInfluenceCurve` 同值、
    简支梁 `L/4`/`0.5` 闭式锚点、文本模式与非线性负例。

    **(b) BridgeStudio。** `live_state_concurrent.py` 接受 2D/3D 两种 basis，沿用
    同一完整状态生成与并发线性应力算法；`solve_2d.py` 新增默认关闭的
    `live_state_influence=True` 与 `Solve2DResult.live_state / live_state_data()`：
    显式请求时调用内核新参数并解析文件，缺 exe/缺文件/解析失败直接报错，
    不静默退化。完整状态重建的 N/My/Vz 包络与既有 `live_beam` 同值，并可把
    同一位置的真实 `EffectState` 送 `load_combination.py` 得到并发上下缘应力。

    **(c) 验证。** 新增 `cases/verify_live_state_2d.py` 10/10（解析负例、默认零污染、
    真跑完整状态、包络同值、并发组合、审计 CLI JSON）；FEM `test_live_state_2d` 8/8、
    CTest `live_state_influences_2d` 通过；既有 `verify_live_state_concurrent.py` 21/21、
    `verify_load_combination.py` 24/24；能力矩阵 379/379。

    **(d) 边界。** 仅覆盖 2D `LINEAR` 静力与 `METHOD=LINEAR` 车道；几何非线性/
    非线性车道显式拒绝。仍是单车道候选状态，不等于多车道联合布载、车辆轴距/
    车长完整轮位或非线性 von Mises 最值；2D 温度/沉降的命名作用编排留后续批次。

84. **【阶段 2 第六批：2D 命名作用与完整状态组合（2026-12-17）】**

    **(a) 命名作用编排。** 新增 `action_combinations_2d.py`：
    `TemperatureAction2D`（支持正/反温差多个完整状态）、`SettlementAction2D`
    （按现有支座给出沉降布置）、`LoadDeltaAction2D`（附加节点/单元荷载）与
    `LiveLoadAction2D`（复用第五批 2D 完整状态影响线）。基准模型先经
    `_clean_base()` 清空活载/温度并求纯永久状态；温度、沉降、附加荷载用同刚度
    基准相对解 `variant.final_beam - base.final_beam` 隔离作用，活载按
    N/My/Vz 与上下缘应力/剪力线性泛函展开为同位置完整状态。

    **(b) 组合与输出。** 每个梁端的每个状态同时转成原始 N/My/Vz 与线性应力
    分量，逐截面调用 `load_combination.combine_rules()`；结果保留控制状态 ID
    （永久 `G:base`、温度 `T_pos/T_neg`、沉降、活载位置）与完整向量，并可经
    `write_action_combination_json()` 原子写审计 JSON。组合规则由调用方显式给
    `CombinationRule` 系数与 basis，模块不猜 JTG 多作用系数。

    **(c) 验证。** 新增 `cases/verify_action_combinations_2d.py` 10/10：
    纯组合控制状态回算、规则缺作用/阶段/非线性拒绝、真跑恒载+正反温度+
    支座沉降+活载+附加集中荷载；`Q=0` 时温度+沉降组合包络与独立直接求解逐端
    一致，主规则的控制状态均保留 `G/T/S/Q/L` 完整 ID。能力矩阵 381/381。

    **(d) 边界。** 仅支持无施工阶段、`analysis='LINEAR'`、不含 CABLE/STRUT 活动集
    的固定线性系统；基准不得自带温度或非零支座位移（须放入命名作用）。当前
    不是阶段/非线性并发组合，也不自动生成或覆盖规范系数表；后续可将规则模板
    与 UI 入口接入同一编排器。

85. **【阶段 2 第七批：2D 作用组合 JSON 工程与 CLI 审计（2026-12-17）】**

    新增 `bridgestudio.action_cases_2d` v1 工程契约（`action_project_to_dict` /
    `load_action_project_2d` / `run_action_project_2d`）：JSON 内显式包含
    `permanent_spec`（BridgeSpec）、命名作用（temperature/settlement/load_delta/
    live）与带 basis 的 `CombinationRule`；严格拒绝未知字段、未来版本、未知
    作用 kind、重复 key/state_id、缺温度控制点、非法沉降 dof、非有限值及
    Pydantic 荷载/车道格式错误，不静默忽略拼错字段。

    CLI：`python action_combinations_2d.py project.json -o result.json
    [--work-dir ...] [--timeout ...] [--max-states ...]` 一键运行全部命名作用、
    写逐截面组合包络审计 JSON；`--work-dir` 隔离各作用求解产物，默认输出
    同目录 `<stem>_work`，失败返回非零码并打印中文原因。

    验证：`cases/verify_action_combinations_2d.py` 扩至 **13/13**（JSON 工程
    往返、未知字段/未来版本/未知 kind 负例、CLI 真跑、Q=0 温度+沉降包络对
    独立直接求解、G/T/S/Q/L 控制状态与并发标记）；能力矩阵 381/381。

    边界：仍未接入规范多作用系数模板或 UI 入口；组合系数必须由工程 JSON /
    CombinationRule 显式给出并人工核对 basis。

86. **【阶段 2 第八批：JTG D60-2015 基本组合规则模板与覆盖（2026-12-17）】**

    新增 `jtg_d60_2015_basic_rules()` / `JtgRuleBook`：按 JTG D60-2015 §4.1.5
    通用式自动生成承载能力基本组合——安全等级 I/II/III = 1.1/1.0/0.9，永久
    作用 1.2/1.0（聚合基准默认按重力/预加力，钢桥面板 1.1、土侧压力 1.4、
    水浮力 1.0 等专用组成须覆盖），主导可变作用 γQ1=1.4，伴随作用 ψc=0.75
    （一般 γQ=1.4、风 γQ=1.1），γLj=1.0，车道荷载 γQ1=1.4（非车辆荷载 1.8），
    支座变位按表 4.1.5-2 混凝土 0.5/钢结构 1.0。默认对每个非支座变位作用各建
    一条主导规则，也可用 `leading_actions` 限定；`coefficient_overrides` 按最终
    系数覆盖，所有取值与覆盖写入 rule.basis 供审计。

    工程 JSON 扩展 `rule_template`（与 `rules` 必须且只能给一个），支持
    `{"standard":"JTG D60-2015","limit_state":"basic","safety_class":"II",
    ...}`；未知模板字段/非法类别/未知覆盖/非正安全系数显式拒绝。频遇/准永久
    自动模板显式拒绝并提示“汽车不计冲击”——当前活载完整状态含冲击，须先
    完成冲击分离，避免把含冲击效应误用于正常使用组合（该边界已由第 87 条补齐）。

    验证：`cases/verify_action_combinations_2d.py` 扩至 **21/21**（安全等级、
    Q/T 主导系数、风/沉降/伴随系数、覆盖生效与 basis、非法类别/安全等级/
    支座主导/未知覆盖、JSON rule_template、频遇拒绝、既有恒载+温度+沉降+
    活载真跑、Q=0 对独立直接求解锚点、CLI 真跑）；能力矩阵 381/381。

    边界：自动模板仅覆盖基本组合且不改变/不猜项目实际作用语义；类别须由
    作用声明（默认 temperature/vehicle/settlement_concrete/other）或工程师
    显式给出；频遇/准永久与荷载组合 UI 入口仍待后续批次。

87. **【阶段 2 第九批：活载冲击分离 + JTG D60 频遇/准永久组合（2026-12-17）】**

    **(a) 冲击分离。** `live_state_concurrent.generate_linear_response_states()`
    新增 `include_impact=False`：只从车道总系数除掉 `lane.impact`，保留 3D/2D
    其他横向/车道系数。`LiveLoadAction2D` 新增 `impact_mode='include'|'exclude'`
    （默认 include 保持既有兼容），工程 JSON 同步序列化/严格校验；`exclude`
    生成不计冲击原始活载状态。

    **(b) JTG D60-2015 §4.1.6。** 新增 `jtg_d60_2015_frequent_rules()` /
    `jtg_d60_2015_quasi_rules()`：频遇组合永久 1.0、汽车 0.7（不计冲击）、
    其他按准永久值（人群/汽车 0.4、风 0.75、温度梯度 0.8、其他 1.0、支座
    变位 1.0）；准永久组合汽车/人群 0.4、风 0.75、温度 0.8、其他 1.0。规则
    覆盖与 basis 仍保留。基本组合新增 `vehicle_impact_factor`，对 vehicle 类别
    乘入 1.4 主导/伴随系数，basis 写明冲击系数来源。

    **(c) JSON/CLI。** `rule_template.limit_state` 支持 `basic/frequent/quasi/all`；
    含冲击 `impact_mode='include'` 活载用于频遇/准永久显式拒绝。`all` 或
    `exclude` 活载生成基本组合时须显式给 `vehicle_impact_factor`；若所有车道
    impact 显式且一致则自动推断，自动冲击系数须待内核计算后显式传入，避免
    用 1.0 猜测。CLI 一次可输出基本+频遇+准永久完整状态组合审计 JSON。

    **(d) 验证。** `cases/verify_action_combinations_2d.py` 扩至 **28/28**：
    基本 Q/T 系数、冲击 1.25 后基本 Q=1.75、频遇 Q=0.7、准永久 Q=0.4、
    风/温度/人群/沉降系数、`include_impact=False` 精确除冲击、`limit_state=all`
    JSON 生成四条规则、自动冲击未给系数拒绝、一致显式 impact 自动推断、
    含冲击 SLS 拒绝，以及原 2D 真跑/CLI 审计锚点。能力矩阵 381/381。

    **(e) 边界。** 频遇/准永久模板要求调用方先准备 `impact_mode='exclude'` 活载；
    多车道冲击系数不一致时基本组合不能用单一 `vehicle_impact_factor` 自动生成，
    需拆分为独立作用或显式规则。当前仍是 2D 线性固定刚度命名作用模型。

88. **【阶段 2 第十批：多车道同时布载完整状态（2026-12-17）】**

    新增 `live_state_concurrent.generate_multilane_response_states()`：对指定
    `lane_ids`（或全部车道），对每个线性响应泛函逐车道在自身影响线同号区布置
    q、在自身峰值布置 P，把同一联合加载的 N/My/Vz 向量求和后乘显式
    `lane_group_factor`。因此联合泛函极值等于各车道各自最不利贡献之和，P 位置
    可因车道不同；不是把单车道候选状态简单取外包。支持 `include_impact=False`
    逐车道扣除 impact；缺失任一选中车道目标、空/重复/不存在 lane id、非有限
    或非正组系数均显式拒绝。

    `multilane_stress_envelope()` 将联合状态按截面属性转上下缘应力/剪力并交
    `load_combination`；CLI 增加 `--joint-lanes 0,1|all`、`--lane-group-factor`、
    `--exclude-impact`，输出 scope `linear_edge_normal_and_signed_shear_multilane_joint`
    及 joint_lanes/组系数/impact 元数据。原有单车道 `concurrent_stress_envelope()`
    默认路径和 CLI 不填 `--joint-lanes` 时保持原口径。

    验证：新增 `cases/verify_multilane_live_states.py` **9/9**：单车道 360/150、
    联合 max My=510、联合去冲击=450、组系数 0.78→397.8、联合线性应力包络、
    缺目标/空/不存在车道/零组系数负例、CLI joint/exclude-impact 输出；既有
    `verify_live_state_concurrent.py` 21/21、`verify_action_combinations_2d.py` 28/28；
    能力矩阵 383/383。

    边界：仍基于固定车道线的影响线线性叠加，不是实际车轮/多轴车辆横向轮位、
    横向轮迹优化或非线性联合最值；`lane_group_factor` 及每条车道 factor 的
    横向折减/偏载组合由调用方显式给，不自动猜 JTG 表 4.3.1-5 口径；Midas
    多车道移动荷载对拍尚未完成。

89. **【阶段 2 第十一批：2D 命名作用组合计算书四出口（2026-12-17）】**

    新增 `action_combination_report.py`：`action_combination_tables()` /
    `build_action_combination_document()` 把 `ActionCombinationResult` 或 JSON
    转成同源 `report_3d.Report`，四张表为 `action_states_table`（作用/类别/
    impact_mode）、`combination_factors_table`（永久与可变最终系数）、
    `combination_basis_table`（规范/覆盖依据与用途）、`combination_control_table`
    （逐截面/规则/分量 min/max 与真实控制状态 ID）；`max_control_rows` 可限行
    并在表注明完整结果见 JSON。fingerprint 由 canonical JSON SHA-1 前 12 位
    计算，同输入重复构建稳定。

    `write_action_combination_report()` 复用 `report_3d.write_all()` 出 HTML/
    DOCX/CSV ZIP；PDF 由 `pdf=True` 显式开启（依赖本机浏览器）。CLI
    `action_combinations_2d.py project.json -o result.json --report-dir out/report
    [--report-pdf]` 一次完成求解与计算书四出口。报告只消费已算结果，不重算
    力学、不把 basis 当合格判定、不将不同状态 N/My/Vz 边际极值拼成伪并发。

    验证：`cases/verify_action_combination_report.py` **12/12**（四表、冲击口径、
    最终系数、basis、真实控制状态 ID、fingerprint 稳定、HTML 同源、限行标注、
    三件套落盘与 CSV 分表、非法 schema 拒绝）；`verify_action_combinations_2d.py`
    28/28（真跑 CLI 同时产出计算书 HTML/DOCX/ZIP）；能力矩阵 385/385。

    边界：只整理 2D 命名作用线性组合结果；尚未接入 Streamlit 主界面按钮、
    设计承载力/裂缝/挠度规范判定或 Midas/ANSYS 对拍；PDF 需本机 Chromium/Edge。

90. **【阶段 2 第十二批：3D 梁格显式多车道完整状态（2026-12-18）】**

    `grillage_3d.build_box_grillage_3d()` 新增 `lane_ys` / `lane_impacts`：非空
    `lane_ys` 时每条车道必须精确落在一条已有纵梁节点线上，按纵梁节点链分别
    生成 `Lane3D`（`reduction=1/lane_count=1/eccentricity=1`），不再用一条中线
    加横向分布系数冒充多车道；梁间位置、重复/越界、数量不符、非正冲击、未知
    CODE 或缺 `lane_code` 均显式拒绝。`ModelDoc` 参数面板增加逗号分隔的
    `lane_ys` 文本控件；留空沿用原中梁单车道，默认与既有中线车道 `.dat` 的
    SHA-256 黄金哈希保持不变。

    FEM-Eigen `example_3d_grillage --live-state-influence` 在每条 `L#` 记录追加
    `nodes=...` 真实纵列节点编号，明确支持多条显式 `*LANE_3D` 分别输出；
    BridgeStudio `solve_live_state_influences()` 回读后逐车道核对节点链与输入
    模型一致，`live_state_concurrent.py` 保留 `LaneInfluence.nodes`、拒绝节点链
    长度/重复或 factor 不一致，CLI JSON 增加 `lane_layout` 审计。

    验证：`cases/verify_grillage_multilane.py` 本机真跑 **17/17**：旧默认/中线
    车道黄金哈希不变；4 车道 × 110 单元 × 2 端 = 880 条完整影响线；目标梁
    横向最大 `|My|` 按车道位置 224.4/150.2/85.3/33.3 kN·m 单调衰减；联合
    max/min 状态与同一组节点荷载直接静力求解的 N/My/Vz 逐分量一致；CLI
    审计保留 4 条车道的真实节点链。无 FEM exe 的 CI 执行 9 项离线锚点并明确
    SKIP 真跑，不将未执行的活载计算计为通过。

    边界：当前是落在既有纵梁节点线上的线性线车道；不含梁间插值、桥面板横向
    轮迹/实际车轮位置、多轴车辆面道、非线性联合最值或 Midas 多车道对拍；
    横向折减/偏载仍由调用方通过 `lane_group_factor` 或车道系数显式给出。

91. **【阶段 2 第十三批：3D 命名作用完整状态组合（2026-12-18）】**

    新增 `action_combinations_3d.py`：在“恰好一个一次成桥阶段、全单元激活、
    固定线性 BEAM”模型上，先求永久阶段荷载基准，再分别求
    `TemperatureAction3D`（多个正反温差完整状态）、`SettlementAction3D`、
    `LoadDeltaAction3D` 和 `LiveLoadAction3D`，每个作用用线性差值从基准中
    隔离，逐 BEAM 梁端保留 `N/My/Vz` 与按实常数换算的上下缘正应力/轴向
    应力/signed shear，交 `load_combination.combine_rules()` 生成完整状态
    包络；每条结果保留真实 `G/T/S/L/Q` 控制状态 ID、规则系数与 `basis`，
    支持 `write_action_combination_3d_json()` 输出审计 JSON。

    **(a) 两个真实前处理口径修复。** ① 3D 温度作用默认沿用
    `temperature_gradient.apply_profile_to_model3d` 的纵梁选择器（带
    `temp_section` 的梁格纵梁），不把温度梯度误施加到横梁；只有显式给
    `elements="ALL"` 才包含横梁。② 支座沉降若遇到原模型把多个自由度写成
    共值区间（如 `(2,3)`），`_apply_settlement_deltas` 按自由度拆成独立
    `Boundary3D`，只对请求的 dof 写入增量；否则只沉降竖向 dof=3 会连带
    强加横向 dof=2 位移。未受影响支座仍保持原区间写法。

    **(b) 活载与附加荷载边界。** `LiveLoadAction3D` 复用 3D 完整状态
    影响线，未给 `joint_lane_ids` 时逐车道生成候选状态；给出 `joint_lane_ids`
    时与 `lane_group_factor` 一起调用多车道联合状态，`impact_mode` 支持
    `include/exclude`。`LoadDeltaAction3D` 只接受已折算的 `NodalLoad3D`，
    阶段求解不支持的 `*ELEMENT_LOAD` / 重力 / 自重显式拒绝并由上层决定
    折算方式；基准含既有温度/沉降、多阶段、部分激活/钝化、索张拉、预应
    力束、CE、徐变收缩、索承体系或非 BEAM 单元均在求解前拒绝。

    **(c) 验证。** 新增 `cases/verify_action_combinations_3d.py`：离线边界/
    沉降拆行/负例 7/7；本机 FEM-Eigen 真跑 16/16。真跑用 2 条显式线车道
    与四类作用：116 个梁端的全部控制状态逐项用源状态 ID 回算，沉降 DAT
    实证只有目标竖向自由度获 0.001 而其它支座区间不变；按规则系数
    `G=1.2, T=0.8, S=0.5, L=1.0, Q=1.4` 构造的同时施加直接静力解与组合
    完整状态在 `N/My/Vz` 上一致（最差相对差低于输出精度门限）；去冲击
    单车道路径保留 L0/L1 状态并与完整影响线一致。能力矩阵 389/389。

    **(d) 边界。** 当前不覆盖多阶段施工/时变、徐变收缩、预应力、索单元、
    非线性、板壳或 3D `ELEMENT_LOAD`；尚未提供 3D 作用工程 JSON/CLI、自动
    JTG 规则模板与 3D 作用组合计算书四出口；组合系数由调用方显式给出。

92. **【阶段 2 第十四批：3D 作用工程 JSON 与 CLI 审计（2026-12-18）】**

    新增 `bridgestudio.action_cases_3d` v1 工程契约：`action_project_to_dict()`
    把完整 `ModelSpec3D`（含节点、BEAM 单元、实常数、边界与永久阶段荷载）、
    四类命名作用（温度/沉降/节点荷载/活载）与显式 `CombinationRule` 序列化；
    `load_action_project_3d()` 严格校验后恢复同类型对象，模型回读导出 `.dat`
    与内存基准逐字节一致。温度 T1/T2/A/B/H、`elements`、沉降 node/dof/value、
    节点荷载、活载 lanes/joint_lane_ids/lane_group_factor/impact_mode 逐项
    校验；拒绝未知字段、未来版本、重复作用/规则 key、未知作用 kind、规则
    缺少或多出作用系数、温度缺项/非有限、沉降重复/DOF 越界、附加荷载夹带
    elem_loads、非法活载联合配置以及多阶段/非 BEAM 基准。

    `run_action_project_3d()` 与 CLI
    `python action_combinations_3d.py project.json -o result.json --work-dir work`
    可独立读工程、求解并原子写出逐梁端审计 JSON；非法工程返回非零且不落
    半成品。守卫 `cases/verify_action_combinations_3d.py` 扩至离线 **11/11**、
    本机真跑 **21/21**：16 项工程契约负例全拒绝，CLI 真跑与内存组合在同一
    梁端的 6 个分量 min/max 值及控制状态 ID 全部一致，规则系数与 basis 原样
    保留。既有 2D 组合链、能力矩阵 389/389、模型/工作台回归保持通过。

    边界：本版仅支持显式 `rules`，不提供 JTG 自动规则模板；没有 3D 组合
    计算书四出口；固定单阶段线性 BEAM、附加荷载仅节点力等上批边界保持不变。

93. **【阶段 2 第十五批：3D JTG D60-2015 组合规则模板（2026-12-18）】**

    `action_combinations_3d.py` 新增 `jtg_d60_2015_basic_rules()` /
    `jtg_d60_2015_frequent_rules()` / `jtg_d60_2015_quasi_rules()` 与
    `categories_from_actions()`，直接复用 `action_combinations_2d` 的同一 JTG
    系数内核并统一包装为 `ActionCombination3DError`。基本组合按 §4.1.5 生成安全
    等级、永久作用、主导/伴随可变作用、风、支座变位及覆盖 basis（安全等级 I 时
    基本 Q=1.54、II 时 1.4；伴随 1.05、混凝土沉降 0.5）；频遇按 §4.1.6 取汽车
    0.7、准永久取 0.4，温度 0.8、其他/支座 1.0。

    工程 JSON 的 `rule_template` 支持 `basic/frequent/quasi/all`、
    `safety_class` / `safety_factor`、`leading_actions`、`coefficient_overrides`、
    `vehicle_impact_factor`。频遇/准永久（含 `all`）要求活载 `impact_mode='exclude'`；
    基本组合使用去冲击状态时优先取显式 `vehicle_impact_factor`，缺省时仅在各车道
    均有显式且一致的冲击系数时推断；`impact=1.0` 表示内核自动冲击，拒绝猜数并
    要求显式输入。`action_project_to_dict()` 可序列化 `rule_template` 并预校验，
    工程必须且只能给 `rules` 或 `rule_template` 之一。

    验证：`cases/verify_action_combinations_3d.py` 扩至离线 **15/15**、本机真跑
    **26/26**。新增覆盖基本/频遇/准永久系数与安全等级缩放、`limit_state=all`
    在显式车道冲击 1.25 下生成 ULS Q=1.75 与 SLS 0.7/0.4 三条规则、未知标准/
    状态/覆盖项/含冲击 SLS/all 主导沉降/自动冲击缺因子等负例；模板工程经 CLI
    真跑生成 `JTG_D60_2015_ULS__Q`，Q=1.4、永久 1.2/1.0 与 §4.1.5 basis 均与
    内核输出一同落盘。

    边界：仍为单阶段固定线性 BEAM 作用组合；模板不改变 2D 侧系数与行为，
    3D 组合计算书四出口与设计承载力/裂缝验算联动仍留后续。

94. **【阶段 2 第十六批：3D 命名作用组合计算书四出口（2026-12-18）】**

    `action_combination_report.py` 从仅 2D 扩展为同时识别
    `bridgestudio.action_combination_2d` 与 `action_combination_3d`；按输入
    schema 自动选择标题（“3D 命名作用完整状态组合计算书”）、`kind=
    3d_action_combination`、默认边界与报告元数据。四张同源表继续为作用与
    完整状态、最终系数、规范依据、逐梁端控制结果；3D 作用表额外保留
    `impact_mode`、`load_layout`、`joint_lane_ids`、`lane_group_factor` 与
    `ML[...]` 真实状态 ID，控制表仍逐分量保留同一完整状态的 G/T/S/L/Q 来源。
    报告只消费既有结果，不调求解器、不重算力学、不把 basis 当合格判定。

    `action_combinations_3d.py` CLI 新增 `--report-dir`、`--report-stem`、
    `--report-pdf`、`--report-max-rows`；一次真跑可原子写结果 JSON 并复用
    `report_3d.write_all` 输出 HTML/DOCX/CSV ZIP，PDF 仍为显式 opt-in。报告
    控制表始终带“不自动判定承载力、裂缝或正常使用限值”的固定说明，限行时
    标明完整结果见 JSON。

    验证：新增 `cases/verify_action_combination_report_3d.py` 离线 **12/12**、
    本机真跑 **14/14**，覆盖四表元数据、系数/basis、ML 状态 ID、指纹稳定、
    HTML 不含“校核完成/验算通过”、限行、HTML/DOCX/CSV ZIP、CSV 独立分表与
    真实 CLI 一次产出。既有 `cases/verify_action_combination_report.py`
    仍 **12/12**，能力矩阵 **391/391**。

    边界：3D 计算书只整理已算出的组合包络；不含设计承载力/裂缝验算判定，
    不代表 Midas/ANSYS 对拍完成，也不改变单阶段固定线性 BEAM 的求解边界。

95. **【阶段 2 第十七批：3D 车行道面实际轮位扫描与横向定位修正（2026-12-18）】**

    `surface_load_3d.py` 新增四条后处理入口：`surface_from_nodes()` 将 3D
    `*LANE_SURFACE_3D` 的 `(x_node,y_node)->eta` 按模型节点真实坐标还原为
    `InfluenceSurface2D`，要求完整笛卡尔网格并拒绝缺交点/额外点/重复坐标/
    缺节点/非有限值；`vehicle_effects()` 用 `SurfaceVehicleCase` 的实际轴距、
    轮距与方向在非网格轮位做双线性扫描，返回极值位置与 Tracer；
    `merge_lane_cases()` 将 `scan_y=False` 的多条固定车道按显式
    `lateral_offsets_m` 合并为同一纵向车头基准的并排列车，实际轮位直接相加，
    不再乘隐藏 `lane_count/reduction` 横向分布系数；`vehicle_table()` 提供
    极值与位置表物料。

    同步修正 `midas_moving_load_transfer.build_surface_case()` 的横向定位
    缺陷：原实现把 `lane_y_m` 既放在轴 `dy_m` 又放在 `y_fixed/y_lo/y_hi`，
    导致不拆轮时实际轮位变成 `2·lane_y`，拆轮扫描时轮对中心整体偏移出
    车道条带。现在轴 `dy_m` 一律相对车辆中心（拆轮为 `±wheel_space/2`），
    `lane_y_m` 只作车道中心/扫描范围基准；扫描时按车道宽度扣除轮距对称收缩，
    固定或扫描后左右轮均留在车道条带内；轮距大于车道宽度显式拒绝；
    `scan_y=None` 保持既有 `scan_y=split_wheels` 兼容口径，并允许显式布尔覆盖。

    验证：新增 `cases/verify_surface_vehicle_3d.py` 离线 **11/11**、本机真跑
    **13/13**。覆盖乱序节点链还原、5 类网格负例、y=1.0 m 非网格轮位插值、
    双轴四轮手算/Tracer、两车道并排（总响应=实际轮位和而非隐藏系数乘2）、
    显式横向偏移改变轮位、并排负例、Midas 固定/扫描轮位均在车道条带内及
    轮距超宽拒绝；FEM-Eigen 真跑 7×5 网格影响面并用 y=1.5 m 非网格轮位
    扫描，极值与手算 `P·η(x,y)` 一致。既有 Midas 移动荷载 **49/49**、板面/
    板弯矩/主弯矩/弯矩组合守卫继续通过。

    边界：当前是点轮位在规则 3D 车行道面影响面上的双线性插值，不是有限
    轮迹面积分；并排列车共用同一纵向车头基准，不做各车道独立纵向最不利
    位置优化；不含车桥耦合、冲击自动取值或 Midas 移动荷载逐值对拍。
    该 API 尚未自动挂入 `result_3d`/报告主链，调用方需显式传入车辆工况。

96. **【阶段 2 第十八批：3D 实际轮位扫描接入求解主链与计算书（2026-12-18）】**

    `ModelSpec3D.surface_vehicle_cases` 作为 Python-only 车辆工况列表（`SurfaceVehicleCase`
    或等价 dict），不写 `.dat`，默认导出与既有求解逐字节不变。`solver_3d.solve()`
    在影响面补跑之后调用 `_adapt_surface_vehicle_cases()`：只消费
    `res.influence_surface` 已算出的 η 网格，不再调用影响面内核；对每个成功
    响应目标 × 每个车辆工况调用 `surface_load_3d.vehicle_effects()`，结果挂
    `SolveResult.surface_vehicle`（状态 `ok/partial/error/unavailable/not_requested`
    及 `cases/targets/effects/errors`）。无车辆工况保持 `not_requested`；无可用
    影响面记 `unavailable`；非法车辆或扫描异常按项记 `error`，有成功项时整体
    `partial`，失败项 `effects=None` 不补零。

    `result_3d.tables()` 为每个成功结果生成 `surface_vehicle_table`（多目标×
    多车型顺延 `surface_vehicle_table_2/_3…`），直接调用
    `surface_load_3d.vehicle_table()`，不在报告层重算插值；`to_dict()` 增加
    `surface_vehicle_status/n_surface_vehicle_cases/n_surface_vehicle_results`。
    `report_3d` 在「车行道面影响面」章新增「实际轴列/轮位影响面扫描」小节，
    张贴全部同源表、车辆/目标口径与五条扫描边界（点轮位双线性插值、显式轮位
    不乘隐藏横向分布系数、无轮迹面积分/车桥耦合/独立车道纵向最不利/Midas
    对拍、不自动判定承载力/裂缝或正常使用合格），并显式列出失败项。同时修复
    默认 3D 报告误出「车行道面影响面」章的既有缺陷：`{'status':'not_requested'}`
    是 truthy dict，旧 `if res.influence_surface:` 判据恒真；新增
    `_surface_requested()` 统一判定，未请求且无 `lane_surface` 不出章。

    验证：新增 `cases/verify_surface_vehicle_pipeline_3d.py`，离线 **20/20**、
    本机真跑 **25/25**（2 响应目标 × 2 车型 = 4 张表；真实内核 7×5 影响面上
    y=1.5 m 非网格轮位与 `vehicle_effects` 手算极值/位置/Tracer 一致；非法工况
    与无影响面不补零；HTML/DOCX/CSV ZIP 保留车型、边界与“不自动判定”且无
    自动合格用语；登记车辆工况前后 `.dat` 逐字节一致）。既有报告 149/149、
    求解器 72/72、可选项可达性 153/153、能力矩阵 393/393，Midas 移动荷载/
    板面/板弯矩/主弯矩/弯矩组合守卫继续通过。

    边界：仍是点轮位双线性插值，不含有限轮迹面积分、车桥耦合、各车道独立
    纵向最不利位置优化或 Midas 移动荷载逐值对拍；报告只消费已算扫描结果，
    不重新求解，也不自动给出承载力、裂缝或正常使用合格判定。

97. **【阶段 2 第十九批：3D 多车道独立纵向最不利叠加（2026-12-18）】**

    `surface_load_3d.py` 新增 `SurfaceLaneGroup(name, lanes)`、
    `independent_lane_effects()` 与 `independent_lane_table()`。每条车道固定
    横向位置（`scan_y=False`，组内名称不可重复），各车道可独立设置轴列、方向
    与纵向步长；求解时逐车道在 3D 车行道面 η 上扫描自身纵向最不利车头位置，
    再按同一响应目标线性叠加 max/min（`mode=independent_longitudinal_lanes`、
    `simultaneous_positions=False`、`max_controls/min_controls`、逐车道 Tracer）。
    它与 `merge_lane_cases()` 的“同一纵向车头基准同步并排车队”严格区分：
    独立叠加是包络，不是同步车队，也不保证不同响应分量并发；同样不乘隐藏
    的 `lane_count/reduction` 横向分布系数。

    `ModelSpec3D.surface_vehicle_cases` 现同时接受 `SurfaceVehicleCase` 与
    `SurfaceLaneGroup`（或含 `lanes` 的 dict），仍为 Python-only、不写 `.dat`。
    `solver_3d._adapt_surface_vehicle_cases()` 对分组调用
    `independent_lane_effects()`，结果项带 `kind=independent_lanes`；非法分组
    （如 `scan_y=True`、重名、未知字段）按项记错、成功项保留（`partial`），不
    补零。`result_3d.tables()` 生成逐车道控制 + 合计行的同源表（表键仍为
    `surface_vehicle_table` 及 `_2/_3…`），`report_3d` 在「实际轴列/轮位影响面
    扫描」小节展示「多车道独立纵向最不利叠加」表、逐车道 `x_max/x_min` 与
    非同步/非并发边界；仍不自动判定承载力、裂缝或正常使用合格。

    验证：`cases/verify_surface_vehicle_3d.py` 离线 **15/15**、本机真跑 **18/18**
    （三条车道各在不同 x 达峰的合成影响面：独立叠加 max=200 kN，而同步并排
    仅 100 kN；真实 7×5 影响面独立叠加与逐车道手算之和一致）。
    `cases/verify_surface_vehicle_pipeline_3d.py` 离线 **25/25**、本机真跑
    **31/31**（2 响应目标 × 2 单车况 + 1 独立车道分组 = 6 张表；分组表 3 行
    （2 车道 + 合计）、HTML/DOCX/CSV ZIP 含分组标题与非同步边界、非法分组
    partial 不补零）。既有报告 149/149、求解器 72/72、可选项可达性 153/153、
    能力矩阵 393/393 与 Midas 移动荷载/板壳守卫继续通过。

    边界：点轮位双线性插值，不含有限轮迹面接触积分、悬架/轮胎接触、车桥
    耦合或 Midas 移动荷载逐值对拍；独立纵向叠加仅对同一响应目标的线性叠加
    包络成立，不构成多响应分量并发状态。

98. **【阶段 2 第二十批：3D 实际轮位扫描 Tracer 曲线图（2026-12-18）】**

    `report_3d.py` 新增 `SURFACE_VEHICLE_TRACER_FIGURE_PREFIX`、
    `figure_surface_vehicle_tracer(eff, path)`、`_surface_vehicle_tracer_key()`
    与 `_surface_vehicle_result_entries()`。图只消费 `solver_3d` 已算出的
    `effects["tracer"]`：单工况画响应—车头 x 折线、标出 max/min 标记点与
    控制 x/y，`speed_mps>0` 时加顶轴 `t=x/v`；独立纵向车道分组逐车道画各自
    固定横向位置的 Tracer，并用水平虚线标出逐车道 max/min 线性叠加后的合计
    包络，不伪造同一纵向车头位置的合计曲线。`figures()` 生成与表同号的
    `surface_vehicle_tracer` / `_2` / `_3…` 图键；`build_document()` 在
    「实际轴列/轮位影响面扫描」小节按「表 → 表注 → 同号 Tracer 图」顺序挂接，
    并从通用图循环 `skip_fig` 排除重复；HTML/DOCX 自动嵌入图与图注，图注声明
    折线连接离散扫描位置，不是连续轨迹积分、轮迹面接触积分或车桥耦合，且
    仍不自动判定承载力、裂缝或正常使用合格。

    验证：`cases/verify_surface_vehicle_pipeline_3d.py` 扩至离线 **28/28**、
    本机真跑 **35/35**。覆盖未请求模型零 Tracer 图；2 目标 × 2 单车况生成
    4 张非空同号图并按表→图顺序挂接、图题含目标与车型、HTML/DOCX 保留图题
    与离散扫描边界；独立纵向分组生成 2 张逐车道 Tracer 图并保留非同步说明；
    真实 7×5 影响面（2 目标 × 2 单车况 + 1 独立分组）生成 6 张图且独立分组
    图题/边界进入 HTML/DOCX。`cases/verify_surface_vehicle_3d.py` 保持离线
    **15/15**、本机真跑 **18/18**；既有报告 149/149、求解器 72/72、可选项
    可达性 153/153、能力矩阵 393/393 继续通过。

    边界：Tracer 图是给定步长下离散扫描位置响应的折线连接，不是连续移动
    轨迹积分、有限轮迹面接触积分、车桥耦合或 Midas 移动荷载逐值对拍；
    独立纵向分组合计仅为同一响应目标的线性包络，不是同步车队或多分量并发。

99. **【阶段 2 第二十一批：3D 实际轮位扫描工作台入口（2026-12-18）】**

    `optin_spec.py` 的「车行道面影响面」专项面板新增 `vehicles` 文本框字段
    （`type=text`、`height=150`、默认空串），`ui_optins._field` 的 `text_area`
    支持字段自定义高度。新增 `_surface_vehicle_cases_from_text(v)`：留空返回 `[]`；
    否则解析 JSON 数组，每项为单车况（`SurfaceVehicleCase`）或含 `lanes` 的
    多车道独立纵向分组（`SurfaceLaneGroup`，要求 `scan_y=False`、车道名不重复、
    不允许未知字段）；JSON 语法错误、非数组、非对象项或非法字段均转成中文
    `ValueError`。`_surface_vehicle_counts()` 统计单工况数、分组数、总车道数与名称。

    `_apply_surface()` 先校验再写入 `model.surface_vehicle_cases`（Python-only，
    不写 `.dat`；留空会清除旧工况），返回摘要含车辆项数与车道数；`_check_surface()`
    把非法车辆工况作为预检错误返回，`apply_all()` 在写入模型前拦截；`describe()`
    从模型反推并登记「实际轮位扫描：N 项工况/分组（单工况 x、多车道独立分组 y，
    共 z 条车道；名称…）；按已算 3D 车行道面 η 逐目标扫描，不写 .dat」。

    验证：`cases/verify_surface_vehicle_pipeline_3d.py` 扩至离线 **35/35**、
    本机真跑 **42/42**（在原有 28/35 基础上新增 7 项：字段登记与高度、留空可应用、
    单车况+独立分组 JSON 落模型、`.dat` 与留空逐字节一致、describe 摘要、JSON
    语法/非数组/非法分组三类预检错误、`apply_all` 预检拦截且不写入模型）。
    `cases/verify_optin_reachability.py` 保持 **153/153**；既有报告 149/149、
    求解器 72/72、能力矩阵 393/393 继续通过。

    边界：工作台 JSON 入口只完成配置落地与校验，不改变扫描/插值算法，
    不自动判定承载力、裂缝或正常使用合格，也不替代 Midas 逐值对拍。

100. **【阶段 2 第二十二批：预应力束几何转角/弧长与损失参数联动（2026-12-18）】**

     `tendon_profile.py` 新增 `TendonGeometry` 数据类与解析几何接口：
     `slope(s)` / `tangent_angle(s)` / `arc_length(s)` / `turning_angle(s)` /
     `kinks()` / `geometry(s, tension_from="start"|"end")`。对 `LINE` 与
     `PARABOLA` 段给出精确斜率、切线角、解析闭式弧长
     `∫√(1+(de/ds)²)ds`（抛物线用 `F(u)=0.5(u√(1+u²)+asinh u)` 闭式），
     累计绝对切线转角计入段内弯曲与控制点处非相切折角；`kinks()` 显式列出
     折角里程与角度。新增 `loss_geometry(s=None, tension_from=...)` 返回
     `theta(rad)`、`x(m)`（张拉端至截面真实弧长）、`l(m)`（束线总弧长），
     默认 `s=None` 取张拉端至远端全截面（`σl1` 最大、保守）；新增
     `apply_geometry_to_loss(profile, loss)` 只覆盖 `theta/x/l` 三项，支持
     `PrestressLoss2D` 或 dict，不触碰 `mu/k/delta_l/sigma_con` 等其余参数，
     内核 `computePrestressLosses` 仍是唯一损失公式。

     `app.py` 2D 分项损失/控制点束线面板现在显示总弧长 `l`、累计转角 `θ`
     （rad/°）与折角状态，并新增默认不勾的复选框「用束线几何覆盖损失表
     THETA / X / L（保留其余损失参数）」；勾选时在构造 `PrestressLoss2D` 后
     调用 `apply_geometry_to_loss`，并把 `profile2dautoloss` 纳入结果过期判断。

     验证：`verify_tendon_profile.py` 离线 **18/18**、本机真跑 **31/31**。
     新增覆盖零矢高直线（弧长=投影、θ=0）、对称抛物线解析弧长与 20000 段
     Simpson 数值积分一致（`30.127512919 m`）、`θ=2atan(0.16)`、中点/末端
     张拉对称、两根直线 `45°` 折角与闭式弧长、越界/非法 `tension_from` 拒绝、
     `loss_geometry` 全长/中间截面、`apply_geometry_to_loss` 保留 `mu/k/delta_l`
     并写入 `.dat`、dict 输入拒绝缺字段对象，以及真实内核 `loss_detail` 回读
     `SL1` 与 `σcon(1-exp(-(μθ+kx)))` 闭式一致。

     边界：本批只把控制点线形几何转换为损失表的 `THETA/X/L` 输入，不重算
     `σl1~σl6`、不做逐阶段时变损失、徐变收缩/松弛耦合或预应力混凝土设计闭环；
     摩擦系数 `μ`、偏差系数 `k`、锚具回缩 `DELTA_L` 等仍由工程师显式填写。

101. **【阶段 2 第二十三批：3D 钢束几何转角/弧长与 3D 损失参数联动（2026-12-18）】**

     `tendon_geometry.py` 新增 `TendonGeometry3D` 数据类与 `TendonDef`
     方法 `kinks()`、`arc_length(x)`、`turning_angle(x)`、
     `geometry(x, tension_from="start"|"end")`、`loss_geometry(x=None, ...)`，
     以及模块级 `apply_geometry_to_loss(tendon, loss)`。PARABOLIC 束用与 2D
     同源的解析闭式弧长 `∫√(1+z'²)dx` 和竖平面切线角；POLYLINE 按三维逐段
     `math.dist` 求和弧长，在控制点按相邻段单位方向夹角
     `atan2(|u×v|, u·v)` 计算三维折角（支持中间控制点 y 横向变化）；
     `turning_angle(x)` 累计从 x0 至 x 的绝对转角，`tension_from="end"` 对称
     计算。`loss_geometry()` 默认取张拉端至远端全长截面（σl1 最大、保守），
     返回 `theta(rad)`、`x(m)`、`l(m)`、`kink_count` 等；只覆盖
     `PrestressLoss3D` 或 dict 的 `theta/x/l`，不触碰 `mu/k/delta_l/sigma_con`
     等其余损失参数，`computePrestressLosses` 仍是内核唯一损失公式。

     验证：`cases/verify_tendon_geometry.py` 扩至 **48/48**（原 40 项 + 8 项）：
     抛物线三维弧长与 `length(2000)` 一致且总转角 `2atan(0.08)`、中点/末端
     张拉对称；平面折线 `2atan(0.1)` 与空间折线 `2atan(0.2)` 三维折角、
     三维弧长闭式一致；`loss_geometry` 全长/中间 x；覆盖 `PrestressLoss3D`
     后保留 `mu/k/delta_l` 并写入 `.dat`；dict 输入覆盖/缺字段对象拒绝；
     越界与非法 `tension_from` 拒绝。既有 `verify_tendon_profile.py`
     （离线 18/18、本机真跑 31/31）、能力矩阵 393/393、可选项可达性 153/153 与
     TENDON 主链 18/18 继续通过。

     边界：本批只把 3D 钢束几何转换为 `PrestressLoss3D` 的 `THETA/X/L` 输入，
     不重算 σl1~σl6、不做逐阶段时变损失/徐变收缩松弛耦合或 3D PSC 设计闭环；
     POLYLINE 只做几何/转角/弧长供损失输入，不因此升级其等效荷载候选能力。

102. **【阶段 2 第二十四批：Midas 移动荷载批量转换为 3D 实际轮位工况（2026-12-18）】**

     `midas_moving_load_transfer.py` 新增 `build_surface_cases()` 与
     `build_moving_load_surface_cases()`。单个工况构造器把
     `MidasVehicle`×`MidasSurfaceLane`×`MidasMovingLoadCase` 按
     `lane_indices`（ITEMS 折减系数下标）和显式 `lane_centers_y_m` 映射为
     3D 实际轮位工况：`layout="independent_group"` 返回 `SurfaceLaneGroup`
     （各车道固定横向位置、独立纵向最不利叠加）；`"synchronous_convoy"` 用
     `merge_lane_cases` 合并为同一纵向车头基准的并排 `SurfaceVehicleCase`；
     `"per_lane"` 返回逐车道工况列表。多车道未给 `lane_centers_y_m` 显式
     拒绝（Midas SLAN 只有车面基准偏移/宽度，不猜车道中心）；车道中心必须满足
     `|center-lane_y_m| ≤ (width-wheel_span)/2`，轮距大于车宽提前拒绝；
     `MV_DIR=BOTH` 且未给 `direction` 时按 `expand_both=True` 展开
     FORWARD/BACKWARD（`_FWD/_BWD` 后缀）；固定车道布局拒绝 `scan_y=True`。
     批量入口按名称解析车辆/车面/工况，拒绝重复名称、未知引用、未知
     `lane_centers_by_case` 键及生成名称重复。

     验证：`cases/verify_midas_moving_load.py` 扩至 **58/58**（原 49 项 + 9 项）：
     BOTH 展开 2 个独立分组（`C_FWD/C_BWD`）；显式中心 -0.8/+0.8 m、折减
     1.0/0.9、固定扫描与唯一名称；同步并排 4 轴/总载 380 N；`per_lane` 显式
     BACKWARD 2 工况；中心未给/数量不符/越出条带/重复下标/未知 layout/
     `scan_y=True` 六类负例；批量入口名称解析与未知车辆/未知中心映射/空工况/
     重名拒绝；Midas 独立分组在解析 3D 影响面上端到端实际轮位扫描 max=190 N
     （单车道 100 N + 折减 90 N）。既有 3D 实际轮位守卫 18/18 与主链 42/42、
     能力矩阵 393/393 保持通过。

     边界：本层只做 Midas 数据口径到 3D 实际轮位工况的显式映射，不调用 Midas
     API，不代表 Midas 本体移动荷载逐值对拍；车道中心布置必须由调用方显式提供，
     不推断横向优化或斜交车道。

103. **【阶段 2 第二十五批：钢束几何与损失输入只读审计表（2026-12-18）】**

     `tendon_geometry.py` 新增 `geometry_table(tendons, loss_tables=None)`，
     并纳入 `tables(..., loss_tables=...)` 为 `tendon_geometry_table`。逐束
     列出三维弧长 l、累计转角 θ（rad/°）、三维折角数、投影弦长、关联
     `*PRESTRESS_LOSS` 表号与表内 THETA/X/L，并按几何计算值给出只读核对：
     一致（全长）、x/θ 非全长或手填、l 不一致（需核对）、未关联 LOSSREF、
     LOSSREF 表缺失、表内非有限/缺字段。表只比对几何量，不重算 σl1~σl6、
     不改写损失表、不构成 PSC 规范合格判定。

     `result_3d.tables(model)` 现在把 `model.prestress_losses` 传入
     `tendon_geometry.tables(...)`；`report_3d` 在「钢束几何与 PSC 辅助表」
     章按表循环挂出 `tendon_geometry_table` 并在章引言声明只读核对边界。默认
     无 `model.tendons` 的模型仍不出表、不写 .dat，既有报告逐位不变。

     验证：`cases/verify_tendon_geometry.py` 扩至 **52/52**（原 48 项 + 4 项）：
     几何核对表值（C1 弧长/转角/折角数）与 `TendonDef` 同源且未关联损失表显示
     未关联；几何覆盖后的 THETA/X/L 判“一致（全长）”；中间截面手填判
     “x/θ 非全长或手填”；l 不一致判“l 不一致（需核对）”；缺表/未提供表不补零；
     `result_3d.tables` 把 `prestress_losses` 传入并得到一致结论。既有能力
     矩阵 393/393 保持通过。

     边界：审计表只读模型输入与几何对象，不重算任何损失项、不修改
     `prestress_losses`，也不将信息性核对写成规范合格判定；仅覆盖 3D
     `TendonDef`+`PrestressLoss3D` 的几何输入核对，不替代 Midas/ANSYS 对拍。

104. **【阶段 2 第二十六批：2D 控制点束线几何与损失输入只读审计表（2026-12-18）】**

     `bridge_spec.Prestress2D` 新增 Python-only 字段 `tendon_profile`
     （`Field(default=None, exclude=True)`），`apply_to_tendon()` 把原始
     `TendonProfile.to_dict()` 同步写入；该字段不写 `.dat`、不进入默认
     `model_dump()`，E1/E2/F 快捷束保持无痕。`tendon_profile.py` 新增
     `geometry_table_2d(prestresses, loss_tables=None)`，只列带控制点束线的
     `Prestress2D`：列出线形段组成、真实弧长 l、累计转角 θ（rad/°）、折角数、
     投影弦长、关联损失表与表内 THETA/X/L；与 3D 同口径给出只读核对结论
     （一致（全长）/ x/θ 非全长或手填 / l 不一致（需核对）/ 未关联 LOSSREF /
     LOSSREF 表缺失 / 表内非有限缺字段 / 轮廓定义非法）。不重算 σl1~σl6、
     不改写损失表，E1/E2/F 快捷束不由本表近似反推。

     `report_2d.build_2d_document()` 在「2D 分项预应力损失明细」章内挂出
     `prestress_loss_geometry_table`（仅在模型有控制点束线时出现）；即使内核
     明细不可用，该只读几何审计仍可展示。默认模型无字段、不出表、报告不变。

     验证：`verify_tendon_profile.py` 离线 **19/19**、本机真跑 **34/34**
     （原 31 项 + 3 项）：2D 几何核对表与几何覆盖后的 THETA/X/L 判一致（全长）、
     中间截面/l 不一致/缺表/快捷束不出表；原始控制点束线仅 Python 保存、不写
     .dat/默认序列化；真实内核 `geo_spec`+`r_geo` 生成的
     `report_2d` 报告含 `prestress_loss_geometry_table` 且结论一致（全长）。
     `verify_report_2d.py` **151/151**、能力矩阵 **393/393** 保持通过。

     边界：只读比对 2D 控制点线形几何与损失表 THETA/X/L，不重算任何损失项、
     不修改损失表、不构成规范合格判定；未把 E1/E2/F 快捷束近似反推成控制点
     线形，也不替代 Midas/ANSYS 对拍。

105. **【阶段 2 第二十七批：2D 阶段分项损失与有效预加力工作台入口（2026-12-18）】**

     `app.py` 补齐此前 `ModelDoc.solve`/`solve_2d` 已有、界面未接通的
     2D 阶段预应力明细入口：新增默认关闭的复选框
     `stage_loss2ddetail_opt`（→ `stage_loss_2d_detail=_stage_loss2d_on`）与
     `stage_force2ddetail_opt`（→ `stage_force_2d_detail=_stage_force2d_on`）；
     `st.session_state.solve2d` 与结果过期判断纳入 `stageloss2ddetail` /
     `stageforce2ddetail`。结果区在 `stage_ok` 时展示
     `prestress_stage_loss_tables()`，在 `force_ok` 时展示
     `prestress_stage_force_tables()`；非成功状态调用对应中文状态函数告警，
     不补零、不伪造表。两项是不同结果文件/段（`.stage.loss.txt` 与
     `.stage.force.txt`），互不依赖、可同时开启；默认全关时命令行、输出
     文件、诊断与报告保持逐字节不变。

     验证：`verify_prestress_loss_2d.py` 扩至 **313/313**（原 309 项 + 4 项）：在
     既有 FE 段/解析/四出口回归之上新增 app 接线断言——阶段损失开关与
     `doc.solve` 参数、结果区阶段损失表与过期判断、阶段有效预加力开关与
     `doc.solve` 参数、结果区阶段有效预加力表与过期判断。既有
     `verify_report_2d.py` 151/151、能力矩阵 393/393 与能力矩阵守卫保持通过。

     边界：界面只负责开关透传与只读展示；σl1~σl6/σpe/Pe 均由内核结果段解析，
     Python 不重算、不反推、不补零；默认关闭不影响任何既有算例。

106. **【阶段 2 第二十八批：工作台高级结果视图补齐 2D 预应力与 3D 几何审计表（2026-12-18）】**

     `workbench_config.py` 的 `ADVANCED_TABLE_KEYS` / `TABLE_GROUPS` 改为
     登记真实结果键：删去从未产出的 `stage_prestress_loss_table` /
     `stage_prestress_force_table`，纳入 `tendon_geometry_table`、
     `prestress_loss_table`、`prestress_loss_geometry_table`、
     `psc_tendon_table`、`prestress_stage_loss_table`、
     `prestress_stage_force_table`。`collect_advanced_tables()` 对 2D 统一只读
     消费 `moving_load_tables()` / `tendon_tables()` / `prestress_loss_tables()` /
     `prestress_stage_loss_tables()` / `prestress_stage_force_tables()`，并由
     `_put_advanced_table()` 对 3D/2D 统一过滤非白名单与无 rows 的空表；2D 控制点
     束线几何审计表按 `report_2d` 同口径仅在请求分项损失时由模型只读生成，不重算
     σl1~σl6，快捷 E1/E2/F 束不近似反推。

     `app.py` 的 2D 分项损失、阶段分项损失、阶段有效预加力不再在正文重复内联
     渲染 Markdown 表，保留开关、过期判断与成功/失败状态文案，并明确指向下方
     「专业结果视图」；统一由 `ui_workbench.render_advanced_results()` 按「钢束 /
     PSC」与「7DOF / 预应力」分组展示并给 CSV 下载。空结果提示改为同时覆盖
     「②B 高级输入工作台」与 2D 专项开关，避免 2D 开关失败时误报为未启用高级工况。

     验证：`cases/verify_workbench_ui.py` 扩至 **63/63**（原 50 + 13）：白名单
     无旧占位键、3D 几何审计/分项损失/阶段预应力进对应分组、真实
     `SolveResult` 与 `Solve2DResult` 的 2D 钢束力/分项损失/阶段损失/阶段
     预加力与结果方法同源、2D 默认结果无非空表、非成功状态不摆空表、2D 控制点
     束线几何审计进工作台且未请求损失时不附出、app 不再内联重复渲染。既有
     `verify_prestress_loss_2d.py` 313/313、`verify_psc_tendon_2d.py` 18/18、
     `verify_tendon_geometry.py` 52/52、`verify_tendon_profile.py` 34/34、
     `verify_report_2d.py` 151/151、`verify_capability_matrix.py` 393/393 与
     `cases/verify_optin_reachability.py` AppTest 实机渲染均保持通过。

     边界：工作台只整理既有结果对象中的表，不重新求解、不调用内核重算损失、不改变
     默认 `.dat` 或任何既有报告；非成功状态一律不补零、不摆空表，也不据此给出
     承载力、裂缝或正常使用合格判定。

107. **【阶段 2 第二十九批：分项预应力损失表接入 2D/3D 阶段束 LOSSREF（2026-12-18）】**

     2D `app.py` 在「2D 分项损失参数 JSON」面板新增默认关闭的复选框
     `stage_lossref2d_on`（仅当已勾选 `loss2ddetail_opt` 且模型存在逐跨施工阶段束时
     出现）：用同一张 `*PRESTRESS_LOSS` 表给 `doc.model.stages[*].prestresses` 写入
     `loss_ref=1`、`loss=1.0`，并在 `validate_model()` 前完成引用校验；
     `st.session_state.solve2d` 与过期判断纳入 `stagelossref2d`。配合既有
     `stage_loss2ddetail_opt` / `stage_force2ddetail_opt` 输出开关，界面现在可以直接
     生成带 `LOSSREF=1` 的阶段预应力模型并真跑回读 `stage_ok` / `force_ok`，不再只能
     依赖手写 `.dat` 或已保存工程文件。非阶段损失表仍走独立文件/段，与本开关不混行。

     3D `grillage_3d.build_box_grillage_3d()` 新增可选参数
     `stage_tension_loss_table`（`PrestressLoss3D` 或 dict）：给出时要求 `staged=True`、
     `stage_tension_kN > 0`、`stage_tension_loss == 1.0`（LOSS 与 LOSSREF 互斥），
     生成 `ModelSpec3D.prestress_losses={1: table}`，每跨每条纵梁线的 `Prestress3D`
     写 `loss_ref=1, loss=1.0`，`.dat` 输出 `*PRESTRESS_LOSS` 与 `LOSSREF=1`。
     `model_doc.ModelDoc` 的 `grillage3d` 新增默认空字符串 `stage_loss_json` 控件
     （`when=staged`）：解析 `PrestressLoss3D` JSON 并传入建造器；非法 JSON、非对象、
     未知键、缺 `sigma_con`、非法参数、与总损失系数互斥或无张拉力均给中文诊断，
     不静默忽略。默认空值不写表、不写 `LOSSREF`，12 格默认 `.dat` 黄金哈希保持
     `fbd10208e5a52f96`（grillage3d）。

     验证：`verify_stage_tension_3d.py` 扩至 **106/106**（原 86 + 20）：离线
     `*PRESTRESS_LOSS` + `LOSSREF=1` + 互斥/负例，ModelDoc `stage_loss_json` 合法/
     六类非法中文校验，live 9 束 `RATIO` 与闭式一致、`Pe=P·RATIO`、成桥态纵梁轴力
     `−P·RATIO`，以及 `SolveResult.prestress_loss_table` 与高级结果视图同源。
     `verify_prestress_loss_2d.py` 扩至 **317/317**（原 313 + 4）：新增 app 开关与
     过期判断源码接线，以及 2D 三跨阶段束 `LOSSREF=1` 真跑 `stage_ok`/`force_ok`、
     `Pe=P·(σpe/σcon)` 闭式对拍。既有 `verify_stage_tension_2d.py` 27/27、
     `verify_workbench_ui.py` 63/63、`verify_capability_matrix.py` 393/393（覆盖表
     `grillage3d` 更新为 16/17/0）保持通过。

     边界：本批仍是等效荷载法（`EQUIV`）加同一批 JTG 3362-2018 §6.2 分项损失表；
     没有实现逐阶段时变损失演化、真实钢束单元—混凝土协同/次内力、截面形成与钢束
     重新激活，也不做承载力或裂缝合格判定。默认不勾选/留空时既有模型、命令行、
     结果段与报告逐字节不变。

108. **【阶段 2 第三十批：σl2(x) 沿程分布接入求解主链、工作台与 UI（2026-12-18）】**

     此前 `prestress_loss_profile_2d.py` / `prestress_loss_profile_3d.py` 与
     `report_2d` / `report_3d` 的 `l2_profile` 参数虽已存在并通过独立守卫，但
     真实求解从不生成、工作台无入口、报告调用方亦不传该参数。本轮把这条链接通：
     `Solve2DResult` / `SolveResult` 新增 `prestress_loss_profile`
     （默认 `profile_not_requested`）和唯一取表口 `prestress_loss_profile_tables()`；
     `prestress_loss_profile_2d.lengths_from_spec()` 从 `BridgeSpec.prestresses` +
     `prestress_losses[loss_ref].l` 取束长 L，不由 LF/BRANCH 反算。

     `solve_2d(..., loss_profile_detail=True)` 复用同一次
     `example_mixed.exe --loss-detail-only` 写出的 `<stem>.loss.txt`，从同批
     `LF/DSL2D/DSL2PEAK/BRANCH` 按 JTG 3362-2018 附录 G 展开 2D 非阶段 σl2(x)
     并做峰值/锚点/面积三项互核；不重算 lf/Δσd/峰值、不接入 σpe/Pe，独立于
     `loss_detail`（单独打开也能取沿程表，`prestress_loss` 保持 `not_requested`）。
     `solver_3d.solve(..., loss_profile_detail=True)` 从已解析的
     `stage_prestress_loss` 与模型 L 调用 `prestress_loss_profile_3d.parse_stage_profile`
     生成 3D 阶段沿程表，并在 `diagnostics` 写入中文状态。

     `ModelDoc.solve` 增加 `loss_profile_detail` 并同时透传 2D/3D；
     `workbench_config.solver.loss_profile_detail` 默认 False，工作台「施工与性能」页
     新增 `wb_solver_loss_profile` 复选框，`solve_options()` 仅在开启时返回该键
     （默认返回值仍逐键不变）；`ui_3d` 用 `**_opts` 调 `doc.solve` 并把
     `solve_options(cfg)` 原样纳入 `lineage_status` 对拍；2D `app.py` 将同一开关
     传给 `doc.solve`。`report_2d` / `report_3d` 在 `l2_profile=None` 时自动消费
     `res.prestress_loss_profile`（显式实参优先），`export_html.write_2d_html` 同步
     渲染沿程章；`l2_profile_table` 进入 `workbench_config.ADVANCED_TABLE_KEYS` 与
     「7DOF / 预应力」分组，专业结果视图可直接显示并下载 CSV。非 ok 状态只给
     中文说明、不摆空表；默认关闭时无额外 exe、无 diagnostics、`.dat` 与默认报告
     逐字节不变。

     验证：`verify_prestress_loss_profile_2d.py` 扩至 **84/84**（原 72 + 12：
     `solve_2d` 签名/Result 字段/ModelDoc 透传/工作台与 app 接线、report_2d 自动
     消费、`write_2d_html` 默认不变与 opt-in 渲染、非 ok 中文状态，以及真实 2D
     `solve_2d(loss_profile_detail=True)` 产出 profile_ok、21 行表与报告同源）；
     `verify_prestress_loss_profile_3d.py` 扩至 **71/71**（原 60 + 11：SolveResult
     默认字段、`result_3d.tables`、report_3d 自动消费、默认报告无痕、工作台
     白名单/分组/取表口、ui_3d 透传与 lineage，以及真实 3D 9×21 行沿程表、
     工作台/报告同源和默认关闭零污染）；`cases/verify_workbench_ui.py` 扩至
     **67/67**（原 63 + 4：默认/开启 `solve_options`、白名单分组与 UI 接线）。
     既有 `verify_prestress_loss_2d.py` 317/317、`verify_stage_tension_3d.py`
     106/106、`verify_stage_tension_2d.py` 27/27、`verify_report_2d.py`
     151/151、`verify_report_3d.py` 149/149、`verify_capability_matrix.py`
     393/393 保持通过。

     边界：沿程表仍是设计辅助（只读同批中间量与模型 L），不接 σpe/Pe、不参与
     求解；2D 仅覆盖非阶段 `[PRESTRESSLOSS2D]`（`BASIS=2d_global`），3D 覆盖
     阶段 `stage prestress loss`，不替代逐阶段时变损失、真实钢束单元协同、次内力
     或设计承载力/裂缝验算；不据此提高能力矩阵 B4 等级。

109. **【阶段 2 第三十一批：2D 阶段 σl2(x) 沿程分布闭环（2026-12-19）】**

     承接第三十批：2D 阶段 `*STAGE_PRESTRESS LOSSREF=` 的
     `<stem>.stage.loss.txt`（`BASIS=2d_stage`）早已在 `L2ANTI=1` 且有摩擦时写出
     `LF/DSL2D/DSL2PEAK/BRANCH`，但此前沿程模块只认全局 `P<id>` 行。
     `prestress_loss_profile_2d.py` 新增：`lengths_from_stage_spec(spec)` 按
     `(阶段号, 束序号)` 读阶段束 L；`parse_stage_profile_2d(txt, lengths)` 只读
     `STAGE<n> P<id>` 行（全局行混入即 `profile_bad_row`），复用 `_expand_rows`
     做峰值/锚点/面积三项互核；`stage_profile_table(d)` 输出多「阶段」列的 21 点/束
     表。`profile` 字典新增 `key=(阶段号, 束序号)`，`BRANCH` 非数值也走
     `profile_bad_row` 不再抛异常。

     `Solve2DResult` 新增 `prestress_stage_loss_profile`（默认
     `profile_not_requested`）与 `prestress_stage_loss_profile_tables()`
     （表键 `l2_stage_profile_table`）。`solve_2d(..., loss_profile_detail=True)`
     对存在阶段束的模型追加 `--stage-loss-detail`，复用同一次 `example_stage.exe`
     输出：有阶段束但无 LOSSREF/L2ANTI 时按显式中文状态拒绝；非阶段 / 阶段沿程
     分别写入 `prestress_loss_profile` 与 `prestress_stage_loss_profile`，与
     `loss_detail` / `stage_loss_detail` 相互独立；无阶段或无非阶段上下文只写
     对应状态，不补零。`report_2d.build_2d_document` 新增 `l2_stage_profile` 参数
     并在为 None 时自动消费结果，`export_html.write_2d_html` 同步输出「2D 阶段
     σl2(x) 沿程分布」章；当一侧为 `profile_no_section` 而另一侧为 `profile_ok` 时
     报告/HTML 不重复摆缺失上下文、也不因此冒全局章。

     工作台：`l2_stage_profile_table` 纳入 `ADVANCED_TABLE_KEYS` / 「7DOF / 预应力」
     分组，`collect_advanced_tables` 的 2D 取表口加入
     `prestress_stage_loss_profile_tables`；`render_advanced_results` 只要有任一侧
     `profile_ok` 就展示有效表，不因另一侧缺少上下文重复告警；两侧都失败时显示
     去重后的中文状态。默认关闭时命令行、`.dat`、diagnostics 与报告逐字节不变。

     验证：`verify_prestress_loss_profile_2d.py` 扩至 **98/98**（原 84 + 14）：
     新增阶段模块 API / `lengths_from_stage_spec`、真样本 `profile_ok` 与阶段
     7 列表 / 峰值 438.791 MPa、全局行不得冒充阶段行、缺 L 负例、
     `Solve2DResult` 阶段字段/同源表、report_2d/HTML 自动成章且不冒全局章，
     以及真实 2D 三跨阶段束 `loss_profile_detail=True` 产出 3×21=63 行、
     独立于 `stage_loss_detail`、report_2d 自动表同源。既有
     `verify_prestress_loss_profile_3d.py` 71/71、`cases/verify_workbench_ui.py`
     67/67、`verify_prestress_loss_2d.py` 317/317、`verify_stage_tension_3d.py`
     106/106、`verify_report_2d.py` 151/151、`verify_report_3d.py` 149/149、
     `verify_capability_matrix.py` 393/393 保持通过。

     边界：2D 阶段沿程表仍只是附录 G 反摩擦形状的只读设计辅助，不重算
     lf/Δσd/峰值、不反推 L、不接 σpe/Pe、不参与求解；不实现逐阶段时变损失演化、
     真实钢束单元—混凝土协同、次内力或设计承载力/裂缝判定。

110. **【阶段 2 第三十二批：3D 梁格阶段张拉接入 Ap/fpk 与自动 PSC 钢束辅助表（2026-12-19）】**

     此前 3D `Prestress3D` 已有 `Ap`/`fpk` 字段、`result_3d.checks()` 已有
     σpe = Pe/Ap ≤ 0.75fpk 的信息性比较、`tendon_geometry.tables()` 已有
     清单/几何审计/线形采样/等效候选/PSC 应力伸长量表，但 `grillage_3d`
     主桥建造器既不写入 `Ap/fpk`、也不生成 `model.tendons`，因此真实 3D
     梁格主桥的 PSC 表与张拉控制应力校核一直显示「未做」。

     `grillage_3d.build_box_grillage_3d()` 新增 `stage_tension_Ap_mm2`（默认 0）
     与 `stage_tension_fpk_MPa`（默认 1860）两个信息性参数：
     * 逐跨张拉力 > 0 时，按「阶段 × 纵梁线」为每束生成与 `Stage3D.prestress`
       同序的 `TendonDef`（`id=G<阶段>-<线号>`，`(stage, ordinal)` 一一对应，
       `x0/x1` 取本跨支承断面、`y` 取纵梁线坐标、`z0=z1=e`、`sag=s`、
       `elems=本跨纵梁链`），并同步把 `Ap/fpk` 写入每个 `Prestress3D`；
     * `Ap=0` 时仍生成钢束对象（供几何审计与等效候选），但 PSC 表写
       「未做：未给 Ap」，`checks()` 写「未给钢束面积 Ap，不做 σpe ≤ 0.75 fpk
       校核」；负 Ap / 非正 fpk 在建造器与 `ModelDoc` 均中文拒绝；
     * `tendons` / `Ap` / `fpk` 全为 Python-only：`.dat` 不写、默认 `grillage3d`
       黄金哈希 `fbd10208e5a52f96` 逐位不变；`ModelDoc` 参数面板新增
       `stage_tension_Ap_mm2`、`stage_tension_fpk_MPa` 两个控件（`when=staged`）。

     结果/报告/工作台无需另写取数口：`result_3d.tables(model)` 自动输出
     `tendon_schedule_table`、`tendon_geometry_table`、`tendon_profile_table`、
     `tendon_equivalence_table`、`tendon_psc_table`，`result_3d.checks()` 出现
     「有效预应力未超过 0.75 fpk」，`report_3d` 自动生成「钢束几何与 PSC
     辅助表（设计辅助）」章，工作台「专业结果视图」按白名单分组展示并可下载 CSV。

     验证：`verify_stage_tension_3d.py` 扩至 **122/122**（原 106 + 16）：离线
     自动 9 条 `TendonDef` 与阶段束组织键同序、Ap/fpk 写入两类模型对象、
     Ap/fpk 不改变 `.dat`、Ap=0「未给 Ap」、负参数中文拒绝，ModelDoc 控件/
     校验/不改 `.dat`，以及真实 9 束 live PSC 表（σpe=607.14 MPa、上限
     1395.0 MPa、信息性通过）、`有效预应力未超过 0.75 fpk` 通过、报告章与
     工作台高级结果视图同源。`verify_capability_matrix.py` 覆盖表 `grillage3d`
     更新为 18/19/0，393/393 保持通过；`verify_workbench_ui.py` 67/67、
     `verify_prestress_loss_profile_3d.py` 71/71、`verify_report_3d.py` 149/149
     等既有守卫不受影响。

     边界：`stage_tension_Ap_mm2` / `stage_tension_fpk_MPa` 仅供 Python 侧
     PSC 信息表与 σpe≤0.75fpk 信息性比较，不是规范承载力/裂缝合格判定；
     3D 梁格逐跨张拉仍是 `EQUIV` 等效荷载法，不建立真实钢束单元、不含次内力/
     时变损失，也不把工作台「钢束 / PSC」生成器里的任意 `TendonDef` 自动
     映射为阶段张拉（需显式给出 `stage_tension_*` 参数）。

111. **【阶段 2 第三十三批：2D 阶段张拉接入 Ap/Ep/fpk 与 PSC 应力/伸长量信息表（2026-12-19）】**

     承接第三十二批 3D 能力，本轮对称补齐 2D 阶段张拉的 PSC 信息链。
     `bridge_spec.StagePrestressDef` 新增 Python-only 字段 `Ap`（m²，默认 0）、
     `Ep`（Pa，默认 1.95e11）、`fpk`（Pa，默认 0），`to_dat()` 一字不改，
     `.dat` 逐字节不变。`build_beam_bridge` 新增 `stage_tension_Ap_mm2`、
     `stage_tension_Ep_GPa`、`stage_tension_fpk_MPa`（默认 0 / 195 / 1860）及
     非负/正值有限校验，构造 `StagePrestressDef` 时换算为 SI 写入；
     `ModelDoc.DEFAULTS/FIELDS["beam_bridge"]` 与 `_bridge_param_checks` 增加
     对应控件/中文校验，`_build_beam_bridge` 透传。

     新增 `psc_stage_2d.py`（`evaluate` / `table` / `status_text`）：在
     `solve_2d(..., stage_force_detail=True)` 得到 `force_ok` 后，只读
     `res.prestress_stage_force` 同批 Pe 与模型阶段束 Ap/Ep/fpk（fpk 缺省回退），
     计算 σpe=Pe/Ap、0.75fpk 上限、ELEM 梁链几何长度 L 与平均力弹性伸长量粗估
     `(P+Pe)·L/(2·Ap·Ep)`，给出「信息性通过/信息性超限/未做：未给 Ap/未做：
     无同阶段有效预加力结果」状态；不反算 Pe、不重算损失、不建立真实筋单元。
     `Solve2DResult` 新增 `prestress_stage_psc` 与
     `prestress_stage_psc_tables()`（表键 `prestress_stage_psc_table`）；
     `report_2d` 自动生成「2D 阶段 PSC 应力/伸长量信息表（信息性）」章，
     `workbench_config` 白名单/「7DOF / 预应力」分组/2D 取表口接通，
     `app.py` 结果区显示中文状态并统一由专业结果视图展示 CSV。

     验证：`verify_stage_tension_2d.py` 扩至 **43/43**（原 27 + 16）：离线
     StagePrestressDef Ap/Ep/fpk、不改 `.dat`、Ap=0 / 无 force_ok 负例、
     Ap/Ep/fpk 非法值中文拒绝；ModelDoc 默认值/控件/校验/不改 `.dat`；
     真实三跨阶段束 `force_ok` → PSC 表 3 行（σpe=607.14 MPa、0.75fpk=1395.0 MPa、
     L=30.000 m、伸长量 101.65 mm、信息性通过）、`report_2d` 自动章与工作台
     高级结果同源；默认不请求 stage force 不生成 PSC 表。
     `verify_capability_matrix.py` 覆盖表 `beam_bridge` 更新为 18/18/0，
     393/393 保持通过；`cases/verify_workbench_ui.py` 67/67、
     `verify_stage_tension_3d.py` 122/122 等既有守卫不受影响。

     边界：PSC 表是信息性设计辅助，只消费已算出的阶段 Pe 与模型显式录入的
     Ap/Ep/fpk；伸长量按 ELEM 梁链几何长度粗估，不含曲线矢高、孔道摩阻、锚具
     回缩、松弛收缩徐变、真实钢束单元协同、次内力或设计承载力/裂缝合格判定。

112. **【阶段 2 第三十四批：2D METHOD=TENDON 真实协同筋力接入 PSC 应力/伸长量信息表（2026-12-19）】**

     承接第三批 2D TENDON 协同主链与第三十三批 PSC 信息表，本轮补齐
     `METHOD=TENDON` 一次线性静力结果到 `Ap/Ep/fpk` 信息表的闭环。
     `psc_tendon_2d.py` 新增 `PSC_SOURCE` / `PSC_BOUNDARY_NOTE` /
     `psc_status_text()` / `evaluate_psc()` / `psc_table()`：从
     `Solve2DResult.tendon.forces` 读取内核自动生成的 CABLE 单元端力，按模型
     `prestresses` 中有效方式为 `TENDON` 的束链长度顺序分组（`AUTO` 按
     `analysis` 是否 `NONLINEAR` 判定）；以同一批端力积分
     `Σ[0.5(N1+N2)·Lseg/(Ap·Ep)]` 计算弹性伸长量，束段长度按内核同式由梁链
     节点坐标与控制点 `profile` 或 `E1/E2/F` 偏移点重建；取同束轴力中位值
     计算 `σpe=Fmed/Ap`，并与 `0.75fpk` 作信息性比较。`Ap=0` 写
     「未做：未给 Ap」，自动筋单元数与束链期望不符写 `bad_mapping` 并拒绝
     猜测分组，非 `ok` 状态不摆空表、不补零。

     `Solve2DResult` 新增 `tendon_psc` 字段与 `tendon_tables()` 表键
     `tendon_psc_table`（保留原 `psc_tendon_table` 逐筋单元力表）；
     `solve_2d` 在一次线性静力分支自动调用 `evaluate_psc` 并写 diagnostics；
     `report_2d` 的「2D 预应力筋—混凝土协同（METHOD=TENDON 静力）」章自动
     挂出应力/伸长量信息表和边界注；工作台白名单/「钢束 / PSC」分组已有键名
     直接消费 `tendon_tables()`，无需新增开关。默认无 TENDON 模型保持
     `not_requested`、无表、报告与 `.dat` 逐字节不变。

     验证：`verify_psc_tendon_2d.py` 扩至 **35/35**（原 18 + 17）：离线束链/
     控制点/抛物线几何、同束中位与端力积分、多束顺序与 EQUIV 隔离、Ap=0、
     超 0.75fpk、筋单元数量不符负例；真实三跨单跨 TENDON 筋力锚点
     σpe=289.42 MPa、0.75fpk=1395.0 MPa、伸长量 44.47 mm、曲线束长 30.022 m、
     三跨每跨一束 30 m，报告/工作台与 `Solve2DResult` 同源。
     `cases/verify_workbench_ui.py` 扩至 **69/69**；`verify_capability_matrix.py`
     393/393、`verify_tendon_profile.py` 34/34、`verify_stage_tension_2d.py`
     43/43、`verify_report_2d.py` 151/151 等既有守卫保持通过。

     边界：PSC 表只整理一次线性静力 `METHOD=TENDON` 的协同筋力，不代表逐阶段
     时变损失、松弛/收缩徐变/锚固回缩迭代更新、次内力时效重分布或设计承载力/
     裂缝合格判定；束长是内核离散筋节点折线长，不替代曲线精确弧长或规范验算。

113. **【阶段 2 第三十五批：3D 阶段束 Ep 补齐与全入口 Python-only PSC 参数失效修正（2026-12-19）】**

     2D/3D 阶段张拉的 `Ap/Ep/fpk` 只存在 Python 侧、不写 `.dat`，因此此前只改
     这些参数时 `.dat` 指纹不变，界面可能继续展示旧 PSC 表。
     `grillage_3d.build_box_grillage_3d` 新增 `stage_tension_Ep_GPa`（默认
     195）并写入自动生成 `TendonDef.Ep`（不写 `.dat`），与 Ap/fpk 对称；
     `model_doc.DEFAULTS/FIELDS["grillage3d"]` 与 `_grillage3d_tension_checks`
     增控件、透传和正有限校验。3D PSC 表伸长量现在由模型 Ep 控制：真实
     9 束梁格模型在 Ep=200 GPa 时首跨表值 99.11 mm（默认 195 GPa 为 101.65 mm）。

     结果失效链改为“`.dat` 文本指纹 + 完整参数指纹”：单梁 `app.py`
     `fe_result` 与 2D 梁桥 `solve2d` 保存 `params_sha256 = doc.content_sha256`；
     3D `ui_3d.py` 新增 `SS_PARAMS_SHA = "r3d_params_sha256"`，求解成功时写入、
     重绘时与 `doc.content_sha256` 比较并隐藏旧结果。这样 Ap/Ep/fpk 变化
     即使不改变 `.dat` 也会触发“模型参数已修改 / 上一次求解”提示；原单梁、
     2D 梁桥和 3D 梁格的 `.dat`、黄金哈希与默认输出均不变。

     验证：`verify_stage_tension_3d.py` 扩至 **128/128**（原 122 + 6：默认值/
     控件、非法 Ep、TendonDef.Ep、真实 200 GPa 伸长量 99.11 mm、Ap/Ep/fpk
     参数指纹变化但 `.dat` 不变、`ui_3d` 接线）；`verify_stage_tension_2d.py`
     扩至 **47/47**（原 43 + 4：2D Ap/Ep/fpk 参数指纹变化不改 `.dat`、
     `app.py` 接线）；`verify_app.py` 126/126（AppTest 全流程）、
     `verify_solver_3d.py` 72/72、`verify_capability_matrix.py` 393/393、
     `cases/verify_workbench_ui.py` 69/69、`verify_phase1_contracts.py` 29/29
     等既有守卫保持通过。

     边界：参数指纹解决的是结果展示失效与信任问题，不改变 PSC 表的信息性
     定位，不新增逐阶段时变损失、规范承载力/裂缝判定；既有 `.dat` 契约及
     12 格默认黄金哈希保持逐位不变。

114. **【阶段 2 第三十六批：3D 单梁 ps_beam 自动钢束对象与 PSC 辅助表（2026-12-19）】**

     3D 单梁 `ps_beam` 支持 `Ap_mm2/fpk_MPa` 与分项损失，但此前只写入
     `Prestress3D`，没有 `ModelSpec3D.tendons`，结果层只出阶段预应力和
     σpe≤0.75fpk 校核，不出钢束几何清单、线形采样与 PSC 应力/伸长量信息表。
     本轮 `model_doc.DEFAULTS/FIELDS["ps_beam"]` 新增 `Ep_GPa`（默认 195）
     控件并在 build 前提供 Ap/Ep/fpk 中文校验。`_build_ps_beam` 在
     `Ap_mm2 > 0` 时自动生成一条与 `Prestress3D` 同源的 Python-only
     `TendonDef`（x0=0、x1=L、z0=z1=e、sag=s、elems=1..n、stage=1、ordinal=1，
     写 Ap/Ep/fpk/loss_ref），`Ap=0` 时保持空列表，因此默认模型、默认报告与
     `.dat` 黄金哈希零变化。

     `result_3d.tables(model)` 通过既有 `tendon_geometry.tables` 自动获得
     `tendon_schedule_table`、`tendon_geometry_table`、`tendon_profile_table`、
     `tendon_equivalence_table`、`tendon_psc_table` 五表；`report_3d` 自动输出
     「钢束几何与 PSC 辅助表（设计辅助）」章；工作台已有白名单和分组直接消费。
     真实 10 m 曲线预应力单梁（P=1000 kN、e=0、s=-0.3 m、Ap=1400 mm²、
     Ep=195 GPa、fpk=1860 MPa）实测：束长 10.02395 m、σpe=714.29 MPa、
     0.75fpk=1395.0 MPa、伸长量 36.72 mm；Ep=200 GPa 时伸长量 35.80 mm，
     σpe/上限与 `.dat` 不变。

     验证：`verify_stage_prestress.py` 88 → **98/98**（新增 ps_beam TendonDef、
     DEFAULTS/控件、非法 Ap/Ep/fpk 中文校验、不改 `.dat`、真实 PSC 表锚点、
     Ep 对伸长量影响、报告章）；`verify_stage_tension_3d.py` 128/128（含 12 格
     默认 `.dat` 黄金哈希不变）、`verify_model_doc.py` 56/56、
     `verify_solver_3d.py` 72/72、`verify_app.py` 126/126、
     `verify_report_3d.py` 149/149、`verify_capability_matrix.py` 393/393（覆盖表
     `ps_beam` 更新为 20/19/1）、`cases/verify_workbench_ui.py` 69/69 保持通过。

     边界：新增 `TendonDef` 仅驱动几何与 PSC 信息表，不写 `.dat`、不参与求解，
     不替代逐阶段时变损失、真实钢束单元协同或规范承载力/裂缝合格判定。

115. **【阶段 2 第三十七批：2D 阶段曲线钢束 F 输入与离散束线 PSC 几何（2026-12-19）】**

     2D 内核 `*STAGE_PRESTRESS F=` 早已支持曲线束跨中下垂量，但
     `build_beam_bridge` 与 `ModelDoc` 的 2D 梁桥参数链只暴露端部偏心 `e`，
     阶段 PSC 表也仍按直线梁链长度粗估。本轮 `build_beam_bridge` 新增
     `stage_tension_F`（默认 0，向下为正）并写入 `StagePrestressDef.F`；
     `ModelDoc.DEFAULTS/FIELDS["beam_bridge"]` 增控件与中文校验：F 必须有限、
     |F| ≤ h/2、|e+F| ≤ h/2；F=0 时 `.dat` 逐位不变。

     `psc_tendon_2d.tendon_polyline_geometry` 公开为共享几何口径，
     `psc_stage_2d` 改用它按 ELEM 链节点坐标与 E1/E2/F 重建离散束线折线长度
     （F=0 退化为梁链长度），PSC 表头标注「束线 L (m)」并同步伸长量；
     `psc_tendon_2d.evaluate_psc` 仍用同一几何函数，2D TENDON 与阶段 EQUIV
     的束长口径保持一致。

     验证：`verify_stage_tension_2d.py` 47 → **60/60**：F=0.5 进入数据类并写
     `F=0.5`、F=0 不改变既有 `.dat`、F 非有限/|F|>h/2/|e+F|>h/2 中文拒绝、
     ModelDoc 控件与校验、三跨 live 模型 F=±0.5 m 产生等值反向竖向位移且
     成桥轴压仍为 −P·loss，曲线 PSC 表 L=30.022 m、伸长量 101.72 mm；F=0
     保持原锚点 L=30.000 m、伸长量 101.65 mm。`verify_psc_tendon_2d.py` 35/35、
     `verify_capability_matrix.py` 393/393（覆盖表 `beam_bridge` 更新为
     19/19/0）、`cases/verify_workbench_ui.py` 69/69、`verify_app.py` 126/126
     等既有守卫保持通过。

     边界：F 是 2D 阶段 EQUIV 等效荷载法已有的曲线束参数，本次只补齐前处理/
     信息表入口；仍不建立真实钢束单元，不含孔道摩阻、锚具回缩、松弛收缩徐变/
     逐阶段时变损失或规范承载力/裂缝合格判定。

116. **【阶段 2 第三十八批：2D 非阶段 EQUIV 预应力 PSC 信息表（2026-12-19）】**

     补齐 2D 非阶段 EQUIV 预应力束的 PSC 信息链：此前 `solve_2d(loss_detail=True)`
     已从内核 `[PRESTRESSLOSS2D]` 解析 `SIGMA_CON/SPE/RATIO`，但只输出损失表，
     不整理 σpe≤0.75fpk 与伸长量。本轮新增 `psc_equiv_2d.py`（`evaluate` /
     `table` / `status_text`）：只消费同批 `Solve2DResult.prestress_loss` 与模型
     `Prestress2D` 的 `P/Ap/Ep/loss_ref/线形`，按 `Pe=P·RATIO`（与内核
     `processPrestress` 等效荷载同式）、`σpe=Pe/Ap`、`0.75fpk` 信息性比较和
     `tendon_polyline_geometry` 离散束线伸长量整理；`Ap=0` 写「未做：未给 Ap」，
     TENDON 束不重复出表，非 ok 不摆空表，不重算 σl1~σl6/RATIO。

     `Solve2DResult` 新增 `prestress_equiv_psc` 与
     `prestress_equiv_psc_tables()`（表键 `prestress_equiv_psc_table`）；
     `solve_2d(loss_detail=True)` 自动派生并写 diagnostics；`report_2d` 在
     「2D 分项预应力损失明细」章挂表与边界注；`workbench_config` 白名单、
     「7DOF / 预应力」分组和 2D 取表口接通，工作台直接展示并可下载 CSV。
     默认 `loss_detail=False` 时状态 `not_requested`、无表、`.dat` 与报告不变。

     验证：`verify_prestress_loss_2d.py` 317 → **328/328**（原 317 + 11）：新增
     `Solve2DResult` 默认态、离线表 Pe/σpe/0.75fpk/伸长量、Ap=0、非 ok 负例、
     TENDON 隔离、报告/工作台同源，以及真实 2D EQUIV `loss_detail` 求解锚点
     σpe=1144.99 MPa、0.75fpk=1395.0 MPa、伸长量 65.13 mm 与默认关闭零污染。
     `verify_psc_tendon_2d.py` 35/35、`verify_capability_matrix.py` 393/393、
     `cases/verify_workbench_ui.py` 69/69、`verify_report_2d.py` 151/151
     等既有守卫保持通过。

     边界：结果层仅整理内核已算出的 RATIO/SPE 与模型输入；不重算损失、不反推
     位移、不建立真实钢束单元，仍不替代逐阶段时变损失、规范承载力或裂缝验算。

117. **【阶段 2 第三十九批：FINAL=1 最终有效预应力 opt-in（2026-12-19）】**

     此前 `*PRESTRESS_LOSS` + `LOSSREF=` 的 `SPE/RATIO` 只表示传力锚固应力
     （σcon−σl1−σl2−σl4 或先张 σcon−σl2），σl3/σl5/σl6 明确为不进 Pe 的
     后期损失。本轮在 FEM-Eigen 共用 `prestress_loss.hpp::PrestressLossInput`
     新增 `finalEffective`（解析 `FINAL=0/1`，默认 0）：`FINAL=1` 时在传力
     锚固应力上扣 σl3/σl5/σl6，`sigmaPe` 与 `effectivePrestressRatio` 改报
     最终有效量；若扣后 ≤0 显式抛错。默认 `FINAL=0` 的 σl1~σl6/SPE/RATIO
     与既有 `.dat` 逐位不变。

     BridgeStudio 的 `bridge_spec.PrestressLoss2D` 与
     `model_spec_3d.PrestressLoss3D` 新增 `final_effective: bool=False`，仅
     启用时在 `*PRESTRESS_LOSS` 行尾追加 `FINAL=1`；2D/3D 面板 JSON 的未知键
     校验自动接受该字段。LOSSREF 的等效预加力、分项损失段、σl2(x) 与 PSC
     信息表都自动消费最终 `RATIO/Pe`，无需另写口径。

     验证：FEM `test_2d` 139 → **141/141**（新增 FINAL=1 最终应力/有效比闭式
     检查）；`verify_prestress_loss_2d.py` 328 → **331/331**（2D FINAL=1 真实
     求解 SPE=975.98 MPa、RATIO=0.699628，PSC 表 Pe=1366.4 kN、σpe=975.98 MPa、
     伸长量 60.79 mm，默认 0 仍为 1144.99 MPa/0.820783/65.13 mm）；
     `verify_stage_prestress.py` 98 → **102/102**（3D 阶段 FINAL=1 同值
     SPE=975.98 MPa、RATIO=0.699628、Pe=699.628 kN；默认不写 FINAL，启用写
     FINAL=1）。两仓共同验证：2D/3D 一致、独立闭式解对拍通过，默认零污染。

     边界：FINAL=1 按给定表值一次性计入后期损失，不等于逐阶段时变损失演化、
     真实钢束单元协同或规范承载力/裂缝合格判定；仅显式启用后改变有效比。

118. **【阶段 2 第四十批：2D 施工阶段龄期演化 STAGEEVOL=1（2026-12-19）】**

     此前 `FINAL=1` 只能把表内 `C_T` 对应的一次性后期损失计入有效比，不能
     随 2D 施工阶段推进。本轮在 FEM-Eigen `prestress_loss.hpp` 新增
     `stageEvolve`（解析 `STAGEEVOL=0/1`，默认 0）与
     `computePrestressLossesAtAge(in,t0,t)`：要求 `FINAL=1`、`C2D=1`、
     `C_SKIP=0`、`t0>0/t>0` 且 `t≥t0`；`t=t0` 时 σl6=0（`C_SOURCE=1`），
     后续以 `C_T0=t0`、`C_T=t` 复用附录 C 公式重算 εcs/φ 与 σl6。

     2D `solveModel2DStages` 检测到阶段束引用 `STAGEEVOL=1` 表后，记录每束
     首次张拉龄期与有效比；后续阶段计算新最终有效比并施加
     `ΔPe=P·(ratio_new−ratio_old)` 的轴向、端弯矩与曲线 F 增量等效荷载。
     全部阶段须 `TIME>0`、按阶段号不倒退；已张拉束演化期间若两端轴向约束
     改变则显式拒绝，防止增量等效荷载在体系转换后失真。3D 手写 `.dat` 与
     非阶段 `*PRESTRESS` 引用该表均显式拒绝；默认 `STAGEEVOL=0` 逐位不变。

     BridgeStudio `PrestressLoss2D` 新增 `stage_evolve: bool=False`（仅启用时
     写 `STAGEEVOL=1`），校验缺 FINAL/C2D、`c_skip` 冲突、阶段 TIME 缺失/
     非有限/倒退与非阶段束误用；3D `ModelDoc` 未知键中文拒绝。

     验证：FEM `test_2d` 141 → **158/158**（t=t0 零 σl6、t0=7→t=100 闭式
     有效比 0.944836521、阶段轴力 −1000→−944.837 kN、缺参/冲突/原始输入
     时间倒退/轴向约束变更拒绝）；`test_3d` 128 → **129/129**（手写
     `STAGEEVOL=1` 拒绝）；`verify_prestress_loss_2d.py` 331 → **345/345**
     （C_SKIP 冲突 + 真实求解阶段加固定端被中文拒绝）、
     `verify_stage_prestress.py` 102 → **103/103**；
     `verify_stage_tension_2d.py` 60/60、`verify_psc_tendon_2d.py` 35/35、
     `verify_capability_matrix.py` 393/393 保持通过。

     边界：仅 2D 施工阶段 EQUIV；`.stage.force/loss` 仍只输出张拉阶段即时
     明细，不重复输出后续包络；不建立真实钢束单元，不构成规范承载力或裂缝
     合格判定；3D 阶段龄期演化第四十批暂留后续（已由第 119 条补齐）。

119. **【阶段 2 第四十一批：3D 施工阶段龄期演化 STAGEEVOL=1（2026-12-19）】**

     本轮把第四十批的 2D 龄期演化口径补齐到 3D 线性与非线性施工阶段求解。
     FEM-Eigen `resolvePrestressLosses3D()` 读入 `*PRESTRESS_LOSS STAGEEVOL=1`
     时校验 `FINAL=1`、`C2D=1`、`C_SKIP=0`、`SIGMA_CON>0`，标记
     `stageEvolveConfigured`；不再提前用静态 `C_T` 写死有效比，而是到各阶段
     用 `computePrestressLossesAtAge()` 按 t0/t 计算。新增共用
     `EvolvedStagePrestress3D` 与 `stagePrestressAgeEvolution3D()`。

     3D 线性 `solveModel3DStages()` 在后续阶段施加 ΔPe 的轴力、偏心弯矩与
     曲线筋 S 增量等效荷载，累计位移自然得到当前 `Pe(t)`；3D 非线性
     `solveModel3DStagesNonlinear()` 在全量平衡的 `psKeep` 中保留初始 Pe(t0)
     并逐阶段追加 ΔPe，抽出 `prestressEquivalentLoadsAtPe()` 共享同式。
     全部三维阶段要求 `TIME>0`、有限且按阶段号不倒退；默认 `STAGEEVOL=0`
     路径、结果与 12 格 `.dat` 哈希逐位不变。

     BridgeStudio `PrestressLoss3D` 新增 `stage_evolve`（仅启用写
     `STAGEEVOL=1`），`grillage_3d.build_box_grillage_3d` 新增
     `stage_times_days`（默认 None 不写 TIME），`ModelDoc` 的 `grillage3d`
     新增 `stage_time_days` 控件与 DEFAULTS 键，并校验缺 FINAL/C2D、
     `c_skip` 冲突、TIME 缺失、数量不等于 3、非正或倒退；非分项损失默认
     `.dat` 与黄金哈希零变化。

     验证：FEM `test_3d` 129 → **137/137**（3D t0=7→100 d 轴力
     −1000→−944.837 kN、阶段1 σl6=0/Pe=P、缺 FINAL/C2D、C_SKIP 冲突、
     TIME=0 与原始输入全局倒退拒绝）；`test_3d_nl` 95 → **99/99**（共转
     非线性两阶段收敛、位移按 t0/t 演化与 TIME 倒退拒绝）；BridgeStudio
     `verify_stage_prestress.py` 103 → **114/114**、
     `verify_stage_tension_3d.py` 128 → **143/143**（三跨梁格 t0=7/30/100
     张拉、成桥 100 d 轴力分别按 ratio(7,100)/ratio(30,100)/1.0 演化，
     张拉阶段 Pe=P 且 σl6=0）、`verify_model_doc.py` 56/56、
     `verify_solver_3d.py` 72/72、`verify_report_3d.py` 149/149、
     `verify_prestress_loss_profile_3d.py` 71/71、
     `cases/verify_workbench_ui.py` 69/69 保持通过。

     边界：3D 仍为等效荷载近似，不建立真实钢束单元；结果 PSC 信息表与
     `stage prestress force` 仍报张拉阶段即时 Pe，成桥态内力按最终演化值；
     不构成规范承载力或裂缝合格判定。

120. **【阶段 2 第四十二批：STAGEEVOL=1 逐阶段当前状态留痕（2026-12-19）】**

     第四十/四十一批已把 2D/3D 阶段龄期演化接入求解，但结果段仍只报
     张拉当阶段的即时明细，后续阶段的当前 Pe/σl6 只能由结构内力间接印证。
     本轮在内核 `prestress_loss.hpp` 新增共用 `StagePrestressState`，并在
     2D `StageResult`、3D `StageResult3D`、非线性 `NLStageResult3D` 新增
     `prestressStates`；线性/非线性阶段求解器每阶段末记录全部已张拉演化束
     的当前 t0/t、稳定束键 T&lt;t0阶段&gt; P&lt;id&gt;、P/LOSS/PE/SPE/SL6，
     默认无 STAGEEVOL 时保持空向量、旧结果与哈希逐位不变。

     输出层新增：2D `example_stage --stage-prestress-state` 写
     `<stem>.stage.state.txt`（`[PRESTRESSSTATE2D]`，NSTATE/BASIS 头与 12 位
     有效数字）；3D `example_3d_grillage` 在 summary 追加 `stage prestress
     state`；`example_3d_stage_nl` 在每阶段追加 `[PRESTRESSSTATE]`。

     BridgeStudio 新增 `prestress_stage_state.py` 统一解析/校验/10 列状态表
     （PE=P·LOSS、LOSS=SPE/σcon、T≥T0、stage≥tension_stage、重复键与行数
     检查，任一坏行不出半表）；`Solve2DResult` 对 STAGEEVOL 模型自动请求
     并读 `<stem>.stage.state.txt`，`fem_eigen_3d.parse_summary` →
     `solver_3d` → `result_3d.tables` 承接 3D summary 段；`report_2d` /
     `report_3d` 自动挂表，`workbench_config`「7DOF / 预应力」分组可用，
     `app.py` 展示状态摘要。

     验证：FEM `test_2d` 158 → **162/162**、`test_3d` 137 → **140/140**、
     `test_3d_nl` 99 → **100/100**；单梁阶段1/2 `PE=1000→944.837 kN`、
     `σl6=0→76.953 MPa`；三跨梁格输出 18 行（3+6+9）并按 t0=7/30/100 区分。
     `verify_prestress_loss_2d.py` 345 → **355/355**（自动读取、报告/工作台
     同源、坏行/不一致/行数拒绝与静态不请求）、`verify_stage_prestress.py`
     114 → **118/118**（3D summary、表格、报告、工作台）、
     `verify_stage_tension_3d.py` 143 → **145/145**（多跨历史与阶段3状态
     对拍）；既有 `verify_report_2d.py` 151/151、`verify_report_3d.py`
     149/149、`verify_stage_tension_2d.py` 60/60、`verify_workbench_ui.py`
     69/69、`verify_capability_matrix.py` 393/393、`verify_app.py` 126/126
     保持通过。

     边界：状态表是工程审计与追溯的只读展示，不重算任何损失、不由成桥
     位移反推预应力，不构成规范承载力或裂缝合格判定；`.stage.force/.loss`
     与 3D force/loss 的张拉即时语义保持不变。

121. **【阶段 2 第四十三批：2D/3D 命名作用完整状态组合 Streamlit 主界面入口（2026-12-19）】**

     此前 2D/3D 命名作用组合、JTG 规则模板和同源计算书已具备，但只能经脚本/
     API/CLI 使用，Streamlit 结果页只显示内置恒载+活载组合。本轮新增
     `ui_action_combinations.py`：`build_project_payload()` 只接受用户填写的
     actions 与 rules/rule_template，严禁重复填写 permanent_spec，并自动把当前
     ModelDoc 模型注入为 `bridgestudio.action_cases_2d/3d` v1 永久基准；
     `run_from_ui()` 直接复用既有 `run_action_project_2d/3d`，`result_tables()`
     复用 `action_combination_tables()`，不另写力学。

     `render_panel()` 接入 `app.py` 2D 结果区与 `ui_3d.py` 3D 结果区：提供
     JSON 编辑、运行按钮、作用/规则/依据/逐截面控制四张同源表、审计 JSON
     下载及 HTML/DOCX/CSV ZIP/可选 PDF 计算书生成与下载；以 `doc.content_sha256`
     隐藏过期结果，当前模型不满足一次成桥固定线性 BEAM 边界时给出引擎中文
     拒绝原因，不静默退回普通恒载组合。

     验证：新增 `cases/verify_action_combination_ui.py` 并接入 `guards.yml`
     `8d4b/9`，本地 **21/21**（2D/3D 自动注入并由既有加载器回读、5 类非法输入、
     四表/JSON/并发状态 ID、Streamlit 源码契约、AppTest 实际渲染烟测、真实
     2D `run_from_ui` live；CI 无 streamlit/内核时跳过对应项，纯离线 18 项
     仍运行）；`verify_app.py` 126/126、`cases/verify_action_combinations_2d.py`、
     `cases/verify_action_combinations_3d.py` 与 2D/3D 报告守卫保持通过。

     边界：界面只收集输入和组织已有结果，不扩展组合前提；当前仍不支持
     施工阶段/徐变/预应力/索/非线性进入命名作用组合，不构成规范承载力或
     裂缝合格判定。

122. **【阶段 2 第四十四批：STAGEEVOL 最后阶段当前状态的 PSC 信息表（2026-12-19）】**

     第四十二批已留下逐阶段 `prestress_stage_state_table`，但既有 PSC 辅助表
     仍消费张拉阶段即时 `stage_prestress`，对 STAGEEVOL 模型会显示较高的
     t0 Pe 而非最后阶段实际 Pe。本轮新增 `prestress_state_psc_table`：2D
     `psc_stage_2d.evaluate_state()` 按稳定束键 `(tension_stage,id)` 取最后
     阶段当前状态，转换成既有 `evaluate()` 的输入复用其几何/伸长量/信息比较，
     不重算损失；3D `tendon_geometry.evolved_psc_check_table()` 用
     `TendonDef(stage,ordinal)` 匹配最后阶段状态并复用 `psc_check_table()`。

     `Solve2DResult.prestress_stage_state_psc` + 表口、`result_3d.tables()`
     均已派生；2D/3D 计算书在施工阶段预应力章自动挂表，工作台
     「7DOF / 预应力」分组可下载 CSV，`app.py` 显示最终状态 PSC 信息摘要。
     原 `psc_stage_2d` 与 `tendon_psc_table` 的张拉阶段即时语义保持不变，
     默认未启用 STAGEEVOL 时不请求、不出表。

     验证：真实锚点 t0=7→t=100 d 的最后阶段 `Pe=944.8 kN`、
     `σpe=674.88 MPa`、`0.75fpk=1395.0 MPa`、平均力伸长量约 106.86 mm（2D）
     与 35.62 mm（3D 10m 单梁测试束）；`verify_prestress_loss_2d.py` 355 →
     **358/358**、`verify_stage_prestress.py` 118 → **120/120**、
     `verify_capability_matrix.py` 393/393、`verify_report_2d.py` 151/151、
     `verify_report_3d.py` 149/149、`verify_workbench_ui.py` 69/69、
     `verify_app.py` 126/126 通过。

     边界：仍是信息性辅助表，σpe=Pe/Ap 与 0.75fpk 仅作当前状态比较，伸长量
     按平均力粗估，不建立真实钢束单元、不迭代耦合、不构成规范承载力或裂缝
     合格判定。

123. **【阶段 2 第四十五批：3D 车行道面有限轮迹面接触面积分（2026-12-19）】**

     此前 3D 实际轮位扫描只做点轮位双线性插值。本轮在 `SurfaceVehicleCase`
     新增 opt-in `contact_length_m`/`contact_width_m`/`contact_order`（1~5，
     默认 0/0/3）；两项尺寸都为 0 时原有点轮位路径与结果逐位不变。两项
     同时 >0 时 `surface_load_3d.vehicle_effects()` 路由到 `_scan_surface_patch()`，
     每个轮位按矩形轮迹面做 `order×order` Gauss-Legendre 积分求 η 平均值：
     新增 `contact_patch_average()`，面外积分点取零影响（不外推），结果写
     `contact_patch` 元数据与 `gauss_legendre_contact_patch_average_on_bilinear_eta`
     口径；只给一项、负值、阶数越界均中文拒绝。通用 `scan_surface()` 遇接触面
     显式拒绝，防止被无关调用方静默退化为点轮位。

     `merge_lane_cases()` 校验并继承相同接触面口径，混用点轮位/不同尺寸/阶数
     显式拒绝；`independent_lane_effects()` 保留逐车道 `contact_patch` 汇总；
     `vehicle_table`/`independent_lane_table` 与工作台 `vehicles` JSON 帮助同步。
     验证：三角峰值面连续均值参考 0.75，order 3/5 为 0.78483/0.76379（高阶
     趋近参考），默认点轮位仍 1.0；单双线性单元对称接触面平均值精确等于中心值；
     真实 7×5 影响面 y=1.5 m 接触面扫描与 `contact_patch_average` 手算逐值一致，
     原有点轮位结果不变。`verify_surface_vehicle_3d.py` 18 → **28/28**、
     `verify_surface_vehicle_pipeline_3d.py` 42 → **43/43**；Midas 移动荷载
     58/58、矩组合 38/38、板面 31/31、板弯矩 35/35、主应力 68/68 保持通过。

     边界：仍是规则影响面上的矩形轮迹面后处理积分，不是有限元面接触、连续
     轨迹积分、悬架/轮胎接触或车桥耦合，不构成规范承载力/裂缝合格判定，也
     不等同 Midas 移动荷载逐值对拍。

124. **【阶段 2 第四十六批：2D 车辆列阵有限轴载接触长度（2026-12-19）】**

     为补齐 2D/3D 移动荷载接触长度口径，本轮在 `vehicle_load_2d.MovingLoadCase2D`
     新增 opt-in `contact_length_m`（沿行驶方向长度 m，默认 0）与
     `contact_order`（1~5，默认 3）。默认 0 保持原有点轴载逐位置叠加；启用后
     新增 `line_patch_average()`，复用 `influence_surface_2d.gauss_legendre_rule()`
     在 `[s−L/2, s+L/2]` 上平均影响线 η，里程外积分点按零响应，不向桥外外推。
     结果增加 `contact_patch` 与 `interpolation` 元数据并写入包络表说明；工作台
     `moving_load.cases` JSON 直接构造 `MovingLoadCase2D(**r)` 接收新键。

     验证：三角峰值影响线连续数值积分参考 1.75，点轴载峰值 2.0，order 3/5
     为 1.78483/1.76379（高阶趋近参考）；真实内核影响线链路保持通过。
     `cases/verify_vehicle_load_2d.py` 26 → **31/31**；3D 有限轮迹面
     `verify_surface_vehicle_3d.py` 28/28、`verify_surface_vehicle_pipeline_3d.py`
     43/43、Midas 移动荷载 58/58、能力矩阵 393/393、主界面 126/126 保持通过。

     边界：2D 只有一维沿程接触长度，不含横向接触宽度、有限元面接触、车桥耦合
     或 Midas 逐值对拍，不构成规范净空/承载力/裂缝合格判定。

125. **【阶段 2 第四十七批：Midas 移动荷载批量转换为 2D 纵向工况（2026-12-19）】**

     承接第三十三批 Midas 数据口径层与第四十六批 2D 接触长度，本轮补齐
     Midas 车辆/工况到 2D `MovingLoadCase2D` 的批量转换入口：
     `build_line_case()` 转换单方向单车况，`build_line_cases()` 支持
     `direction=BOTH` 展开为 `_FWD/_BWD`，`build_moving_load_line_cases()`
     按名称批量解析 `MidasVehicle` / `MidasMovingLoadCase` 并用公共 `label`
     或 `labels_by_case` 显式绑定 2D 影响线响应标签。

     有效轴重按 `POINT_LOAD × SCALEFACTOR × ITEMS[lane_index]` 计算；
     `step_m`、`speed_mps`、`contact_length_m`、`contact_order` 透传。
     `MVLDtr` 不含影响线标签与方向、`LLAN` 方向未解析，因此两者必须显式给；
     未知车辆、越界车道、零折减、空标签、未知映射键与重复生成名均中文拒绝。
     工作台 2D 车辆页新增接触长度与积分阶数输入，生成工况可经
     `workbench_config` JSON 往返且不写 `.dat`。

     验证：`cases/verify_midas_moving_load.py` 58 → **68/68**（含合成三角
     影响线 180 N 端到端、接触长度改变 Tracer、JSON 往返及负例）；
     `cases/verify_vehicle_load_2d.py` 31/31、`cases/verify_workbench_ui.py`
     69 → **71/71**、`cases/verify_surface_vehicle_3d.py` 28/28 保持通过。

     边界：仍是数据口径转换，不调用 Midas API、不计算影响线、不解析 `LLAN`
     方向、不做 2D 多车道联合横向布置，不宣称与 Midas 移动荷载逐值对拍。

126. **【阶段 2 第四十八批：2D 移动荷载多工况工作台与同源 Tracer 曲线图（2026-12-19）】**

     承接第四十六/四十七批的接触长度与 Midas 批量转换，本轮修正工作台只保留
     第一条 2D 车队工况的截断问题，并补齐 2D 计算书 Tracer 曲线。
     `workbench_config.parse_moving_load_cases()` 统一解析 `MovingLoadCase2D`
     数组，规范化默认字段并拒绝非数组、非对象、非法轴列和重复工况名；
     `apply_config()` 改为调用这个唯一解析入口并挂接全部工况，仍不写 `.dat`。

     `ui_workbench._tab_vehicle()` 新增工况选择器，按选中项回填表单并保留其余
     工况；支持复制当前工况（自动生成唯一 `_copy` 名称）、删除当前、清空以及
     多工况 JSON 批量编辑/替换。配置导入、恢复默认与 JSON 替换通过修订号刷新
     表单控件，Midas `build_moving_load_line_cases()` 的多工况结果不会再被截断。

     `report_2d.figure_vehicle_tracer()` / `attach_vehicle_tracer_figures()`
     在 `write_2d_all()` 时只读取 Report 已生成的包络/Tracer 两表，为每条工况
     生成同号 `vehicle_tracer` PNG（速度非零带顶部时间轴），按“表→图”顺序
     进入 HTML/DOCX；CSV ZIP 保持原表，`build_2d_document()` 仍不写文件，
     重复写出不重复挂图块。

     验证：`cases/verify_workbench_ui.py` 71 → **80/80**（含 AppTest 多工况
     保留、切换编辑、JSON 替换与复制新工况）、`cases/verify_vehicle_load_2d.py`
     31 → **38/38**（两工况 PNG、图注、HTML/DOCX 嵌图、CSV 原表与幂等性），
     `verify_report_2d.py` 151/151、`verify_midas_moving_load.py` 68/68 保持通过。

     边界：Tracer 仍连接离散扫描点，只反映 2D 纵向影响线叠加，不含横向接触
     宽度、有限元面接触、车桥耦合或规范承载力/裂缝合格判定。

127. **【阶段 2 第四十九批：2D 车辆列阵同位置完整状态与并发线弹性应力（2026-12-19）】**

     为关闭 2D 车辆列阵只能逐曲线取边际包络、无法构造同一车头位置 N/My/Vz
     完整状态的缺口，`vehicle_load_2d.py` 新增 `force_state_group()`、
     `moving_load_state_response()` 与 `moving_load_effect_states()`。当同一
     `(elem,end)` 的 FORCE `N/M/V` 三条影响线齐备且里程网格一致时，
     `apply_vehicle_cases()` 在原标量包络/Tracer 外自动增加 `state_scan`：每个
     车头位置按同一轴列、方向与接触长度高斯积分同时计算 N/My/Vz；缺一条
     曲线时不造零值，重复分量或网格不一致显式拒绝。

     若 `BridgeSpec.elem_types` 提供 A/WT/WB/AW，复用
     `live_state_concurrent.to_stress_state()` 从同位置完整内力换算上/下缘
     线弹性正应力与可选有符号剪应力；无有效截面时只出内力并写
     `stress.status=unavailable`。`moving_load_effect_states()` 将逐位置状态
     转成 `load_combination.EffectState` 列表（内力或应力两套），可直接进入
     已有完整状态组合引擎；合成锚点验证 1.4Q 的 N/My/Vz、上下缘应力极值均
     来自 s=2 同一状态，而非不同位置角点。

     `moving_load_tables()` 在完整状态存在时新增 `vehicle_state_envelope_table`
     并入 `report_2d`、CSV ZIP 与工作台「车辆列阵」分组；单曲线旧结果不增加
     此表。报告仍先列全部车队表再挂 Tracer 图，`build_2d_document()` 不写文件。

     验证：`cases/verify_vehicle_load_2d.py` 38 → **54/54**（完整状态解析锚点、
     组合引擎 1.4Q 并发状态 ID、接触长度三响应同积分、缺截面/坏网格/重复分量
     负例、报告图表顺序以及真实内核一次写出 M/N/V 三条 `*INFLUENCE` 的真跑）；
     `verify_report_2d.py` 151/151、`verify_workbench_ui.py` 80/80、
     `verify_midas_moving_load.py` 68/68 保持通过。

     边界：仅 2D 单车道 `FORCE` 完整三曲线；应力为线弹性截面换算，不含预应力、
     徐变、动力冲击、车桥耦合或规范承载力/裂缝合格判定。

128. **【阶段 2 第五十批：3D 固定横向多目标同位置并发状态与负值 Tracer 修正（2026-12-19）】**

     此前 3D 实际轮位扫描按「响应目标 × 车辆工况」逐项给包络，多目标之间
     没有同位置状态向量。本轮 `surface_load_3d.py` 新增
     `surface_state_effects()`、`surface_state_effects_from_effects()`、
     `surface_state_effect_states()` 与 `surface_state_table()`：对固定横向位置
     （`scan_y=False`）的单车辆/同步并排车队，全部目标成功时按同一车头纵向
     位置 x 组装多目标并发状态；横向扫描（各目标最不利 y 不同）、独立纵向
     车道组（各车道最不利 x 不同）或目标不齐时不生成，避免伪并发。

     `solver_3d._adapt_surface_vehicle_cases()` 直接消费逐目标已算 effects，
     不重扫影响面，在 `res.surface_vehicle.state_scans` 写分量映射、同位置
     Tracer 与极值；`result_3d.tables()` 新增 `surface_vehicle_state_table`，
     `report_3d` 新增独立「固定横向多目标并发状态」小节并进入 HTML/DOCX/CSV。
     `surface_state_effect_states()` 可输出完整 `EffectState` 或施加显式线性
     泛函后交完整状态组合引擎；离线锚点验证 1.4Q 下两个目标极值均来自同一
     `x=15` 状态。

     同时修复 `influence_surface_2d.scan_surface()` 与
     `surface_load_3d._scan_surface_patch()` 行最大值初值 0 导致负影响面
     Tracer 被夹成 0 的缺陷：固定横向与接触面 Tracer 现保留真实负响应，横向
     扫描 Tracer 保留逐 x 对 y 的真实最大值（不等于有符号极小值）。

     验证：`cases/verify_surface_vehicle_3d.py` 28 → **36/36**、
     `cases/verify_surface_vehicle_pipeline_3d.py` 43 → **53/53**（含离线并发/
     组合锚点、独立车道/横向扫描/目标不齐负例、报告三出口、真实 2 目标内核
     同 x 并发状态和负值 Tracer）。

     边界：仅固定横向单车辆/同步并排且全部目标成功；响应沿用内核单位，不含
     规范承载力、裂缝或正常使用合格判定。

129. **【阶段 2 第五十一批：2D 车辆列阵按 lane 读取多车道影响线（2026-12-19）】**

     此前 2D 车辆列阵固定读取 `_influence_lane1.txt`，与内核已逐车道输出
     `_influence_lane<N>.txt` 的能力不一致。本轮 `MovingLoadCase2D` 新增正整数
     `lane`（默认 1），`moving_load_response()` 把车道号写入结果与表注；
     `apply_vehicle_cases()` 按各工况 `lane` 读取对应文件并缓存多车道曲线，
     完整状态扫描仍只消费该车道的 FORCE N/M/V 完整组，状态摘要表新增「车道」列。
     缺失任一引用车道文件时整体显式 `skipped`（单车道 `no_influence_file`；
     多车道 `missing_lane_influence` 并列出 `missing_lanes/missing_files`），
     不留部分伪结果。

     `midas_moving_load_transfer` 的 `build_line_case()` / `build_line_cases()` /
     `build_moving_load_line_cases()` 新增 `lane` 透传（区别于 `ITEMS` 的
     `lane_index`）；工作台车辆页新增 `wb_veh_lane` 输入，多工况 JSON、复制、
     删除与 Midas 转换均保留车道号。2D 单工况只选一个车道，多车道联合横向
     受力仍走 3D 实际轮位入口。

     验证：`cases/verify_vehicle_load_2d.py` 54 → **61/61**（默认 lane=1 与非法
     值拒绝、lane1/lane2 分流、完整状态仅在 lane2 生效、摘要表车道列、缺文件
     `skipped`、真实 `example_influence.exe` 两车道分别写出并扫描）；
     `verify_midas_moving_load.py` 68/68、`verify_workbench_ui.py` 80/80 保持通过。

     边界：`lane` 是内核车道影响线编号，不是 Midas 横向 `ITEMS` 下标；不改变
     `.dat`，不声称多车道联合横向优化或规范合格判定。

130. **【阶段 2 第五十二批：2D 多车道车辆分组（2026-12-19）】**

     本轮在逐车道 `lane` 基础上新增 `MovingLoadLaneGroup2D` 与
     `moving_load_group_response()`：`independent` 模式各车道在自身影响线上
     独立取纵向最不利位置后线性相加并标记 `simultaneous_positions=False`；
     `synchronous` 模式要求各 lane direction/step_m/speed_mps 与 label 一致，
     在同一车头位置 s 相加并标记 `simultaneous_positions=True`。同步组内全部
     车道均具备完整 FORCE N/M/V 且目标截面一致时，输出跨车道 `state_scan`
     （三分量同位置求和、线弹性应力可加时求和）；缺任一车道完整三曲线时只出
     标量分组响应，不造并发状态。

     `BridgeSpec.moving_load_groups` 保存为 Python-only 数据（不写 `.dat`）；
     `moving_load_tables()` 新增 `vehicle_group_envelope_table`（分组+逐车道行），
     同步并发状态并入 `vehicle_state_envelope_table`（车道列 `1+2`），自动进入
     2D 报告、CSV 与工作台车辆列阵分组。`workbench_config` 增
     `moving_load.groups` 与 `parse_moving_load_groups()`；工作台车辆页新增
     「多车道车辆分组 JSON」编辑/应用入口；`action_combinations_2d` 清空
     车辆分组，避免组合基准误触发车辆后处理。

     验证：`cases/verify_vehicle_load_2d.py` 61 → **67/67**（分组模型负例、
     同步标量/并发状态/应力、独立纵向叠加、分组表与报告、缺三曲线只出标量、
     真实内核两车道同步组）；`cases/verify_workbench_ui.py` 80 → **83/83**
     （分组解析/负例/挂接/工作台 JSON 入口）；`verify_report_2d.py`
     151/151、`verify_midas_moving_load.py` 68/68 保持通过。

     边界：两个模式均在显式车道影响线上线性叠加，不乘隐藏横向分布系数，不含
     车桥耦合或规范承载力/裂缝合格判定。

131. **【阶段 2 第五十三批：2D 多车道分组 Tracer 表与同源曲线图（2026-12-19）】**

     第五十二批分组只有包络/并发状态表，缺逐位置曲线。本轮
     `moving_load_tables()` 新增 `vehicle_group_tracer_table`：同步并排列出
     「合计」与逐车道曲线（同 s 求和），独立纵向叠加只列逐车道曲线、不伪造
     同步合计。`report_2d.figure_vehicle_group_tracer()` /
     `attach_vehicle_group_tracer_figures()` 只读分组包络/Tracer 两表生成
     `vehicle_group_tracer` PNG（多组顺延 `_2/_3…`）：同步组画合计粗线、逐车道
     虚线并标合计极值（车速>0 附 `t=s/v` 顶轴）；独立组画逐车道曲线及独立叠加
     max/min 水平包络，明确不伪造合计曲线。图按「分组表→图」进入 2D 报告和
     HTML/DOCX，CSV 保留原表，`build_2d_document()` 不写文件；工作台高级结果
     分组纳入新表。

     验证：`cases/verify_vehicle_load_2d.py` 67 → **69/69**（同步 27 行/独立
     18 行分组 Tracer、同步合计+逐车道图与 HTML、独立不伪造合计、报告图块顺序、
     工作台表键），`cases/verify_workbench_ui.py` 83/83、`verify_report_2d.py`
     151/151 保持通过。

     边界：折线只连接离散扫描位置，只反映显式 2D 车道影响线线性叠加，不含隐藏
     横向分布系数、车桥耦合或规范承载力/裂缝合格判定。

132. **【阶段 2 第五十四批：Midas 移动荷载 → 2D 多车道车辆分组（2026-12-19）】**

     本轮把 Midas 数据口径转换从单车道 2D 工况延伸到多车道分组：
     `midas_moving_load_transfer.build_line_group()` 将一条 Midas 车辆×工况
     映射为一个方向的 `MovingLoadLaneGroup2D`，`build_line_groups()` 支持
     `BOTH` 展开，`build_moving_load_line_groups()` 提供车辆/工况名称批量入口。
     `lane_ids`（内核 `_influence_lane<N>.txt` 车道号）与 `lane_indices`
     （Midas `ITEMS` 下标）必须显式对应，默认下标为 `0..len-1`；轴重按
     `POINT_LOAD × SCALEFACTOR × ITEMS[lane_index]` 换算，不猜 Midas 车道顺序。

     转换结果支持 `mode=independent|synchronous` 和 `step_m/speed_mps/`
     接触长度透传，可直接经 `workbench_config` 的 `moving_load.groups` JSON
     往返（不写 `.dat`），并接入第五十二/五十三批的并发状态、分组包络表、
     Tracer 表与曲线图。

     验证：`cases/verify_midas_moving_load.py` 68 → **74/74**（同步分组轴载
     折减与参数透传、BOTH 独立组、批量与单车同源、工作台 groups 往返、合成
     三角影响线 380 N 端到端、缺失/重复 lane_ids、长度不符及非法模式负例）；
     既有 2D 单元/接触/Midas 移动荷载解析守卫保持通过。

     边界：仅 Midas 用户自定义 Truck/GC 轴列的数据口径转换，不调用 Midas API，
     不替代 3D 车面实际轮位或 Midas 移动荷载结果逐值对拍。

133. **【阶段 2 第五十五批：3D 移动荷载控制轮位 → 等效静力节点荷载（2026-12-19）】**

     本轮补齐移动荷载到静力接口的批量转换：`surface_load_3d.vehicle_nodal_loads()`
     按车行道面双线性形函数把给定控制车头位置的轮载分配到真实网格节点（DOF 取
     影响面加载自由度，默认 3）；有限轮迹面沿用 Gauss-Legendre 积分点逐点分配，
     面外轮载单列 `outside_load_N`，不伪造节点力。对任一与网格双线性一致的线性
     影响面，节点荷载加权响应与原轮载扫描值一致；缺交点或非法 DOF 显式拒绝。

     `solver_3d._adapt_surface_vehicle_cases()` 对每个单车辆（含 `scan_y=True` 的
     逐目标控制位置）在最大/最小控制位置生成 `equivalent_static_loads`；独立纵向
     车道组因各车道最不利位置不同，不生成单一静力轮位。`result_3d.tables()` 新增
     `surface_vehicle_static_load_summary_table` 与 `surface_vehicle_static_load_table`，
     `report_3d` 新增「移动荷载控制轮位 → 等效静力节点荷载」小节并写入 HTML/DOCX/
     CSV；`to_dict` 记录静力荷载组数。

     验证：`cases/verify_surface_vehicle_3d.py` 36 → **40/40**（单轮位四节点权重、
     双轴反向、接触面积分、面外/缺交点/非法 DOF 负例）；
     `cases/verify_surface_vehicle_pipeline_3d.py` 53 → **58/58**（多目标固定/横向扫描
     节点荷载加权响应=扫描极值、独立组排除、汇总/明细表与报告三出口、真实内核
     控制轮位节点荷载同值）。

     边界：只生成静力接口荷载数据，不直接做规范组合或承载力/裂缝合格判定，未与
     Midas 静力转换逐值对拍。

134. **【阶段 2 第五十六批：2D 移动荷载控制位置 → 等效静力节点荷载（2026-12-19）】**

     本轮把静力节点荷载转换补齐到 2D：`vehicle_load_2d.moving_load_nodal_loads()`
     按车道节点里程用线性形函数分配控制车头位置的实际轴载（点轴载或接触长度
     Gauss-Legendre 积分点），DOF 默认按车道 `dir` 取 GX→1/GY→2，车道外轴载
     单列 `outside_load_N`。对分段线性 2D 影响线，节点荷载加权响应与原轴载扫描
     严格同值；非法车道/DOF 显式拒绝。

     `apply_vehicle_cases()` 对每条单车工况与同步并排分组在 `s_max/s_min` 生成
     `equivalent_static_loads`；独立纵向分组因各车道最不利位置不同，不合成单一
     静力轮位。`moving_load_tables()` 新增 `vehicle_static_load_summary_table` 与
     `vehicle_static_load_table`，进入 2D 报告 HTML/DOCX/CSV 与工作台车辆列阵分组。

     验证：`cases/verify_vehicle_load_2d.py` 69 → **75/75**（中点 50/50 分配、
     接触长度高斯积分、反向多轴/面外/非法车道与 DOF、同步组合同源荷载、独立组
     排除、报告表、真实 `example_influence.exe` 影响线上节点荷载加权响应=峰值）；
     `verify_workbench_ui.py` 83/83、`verify_report_2d.py` 151/151、
     `verify_midas_moving_load.py` 74/74 保持通过。

     边界：只生成静力接口荷载数据，不直接做规范组合或承载力/裂缝合格判定，未与
     Midas 静力转换逐值对拍。

135. **【阶段 2 第五十七批：等效静力节点荷载统一导出、静力回代与 Midas 单工况（2026-12-19）】**

     新增 `equivalent_static_loads.py`，统一消费已算出的 2D `res.moving_load` 与
     3D `res.surface_vehicle`：`from_result()` 自动分派并规范化
     `bridgestudio.equivalent_static_loads` v1 JSON（唯一 id/load_case、节点/DOF/N
     节点力、总轮载/已分配/面外汇总、控制位置、目标、接触面/网格与结果指纹）；
     `validate_document()` 拒绝重复工况、重复节点/DOF、非有限值、越界 DOF、
     汇总不平衡及模型缺节点；`write_json()`/`read_json()` 完成带换行 UTF-8 往返；
     `select_set()` 按 id/load_case/index 精确选择。

     `replay_model_2d()`/`replay_model_3d()` 返回不改原模型的纯静力副本：清空
     恒载、阶段、车道/影响线、温度、预应力与其他永久作用并强制线性；3D 写入
     全单元激活单阶段并双写顶层 loads，匹配影响面全构件刚度且满足阶段内核读取。
     `backcheck_response_2d()`/`backcheck_response_3d()` 对照 `control_response_N`
     返回误差与容差。`export_midas_2d()`/`export_midas_3d()` 按单组导出 Midas
     `.mct`（`*STLDCASE + *USE-STLD + *CONLOAD`），明确面外未分配、接触面积分与
     “非移动荷载定义”边界；2D `write_midas_2d()` 支持可选工况名且默认 `DL` 输出
     不变。`ui_workbench.render_advanced_results()` 新增全量 JSON 下载与单组 `.mct`
     下载；`Solve2DResult.to_dict()` 增加静力组计数。

     验证：`cases/verify_equivalent_static_loads.py` 离线 **18/18**、本机真跑
     **24/24**，含真实 `example_influence` 下 2D DISP/FORCE 位移/弯矩回代=扫描
     峰值、真实 3D 影响面节点位移回代=扫描峰值、MCT 导出回读与负例；
     `verify_vehicle_load_2d.py` 75/75、`verify_surface_vehicle_3d.py` 40/40、
     `verify_surface_vehicle_pipeline_3d.py` 58/58、`verify_workbench_ui.py` 83/83、
     `verify_midas_moving_load.py` 74/74、`verify_mct_io.py` 91/91、
     `verify_report_2d.py` 151/151、`verify_report_3d.py` 149/149、
     `verify_capability_matrix.py` 409/409 保持通过。

     边界：只导出已算出的静力接口荷载，不重算影响线、不自动给出承载力/裂缝/
     正常使用合格判定，不等同 Midas 移动荷载逐值对拍；3D 索承/成桥态模型拒绝
     静力回代，不把非线性体系静默降为线弹性。

136. **【阶段 2 第五十八批：2D 实际车辆完整状态接入命名作用组合（2026-12-19）】**

     `action_combinations_2d.py` 新增 `vehicle_action_states_2d(spec, vehicle_result,
     *, names=None, include_groups=True, action_key=None)`：只消费已算出的
     `Solve2DResult.moving_load` 中 `state_scan.status=ok` 的单车/同步分组，经
     `moving_load_effect_states()` 与 `_effect_state()` 转成与永久状态同模式的
     N/My/Vz、上下缘线性应力和有值剪应力；状态 ID 保留工况/分组与车头位置
     （如 `CAR@s17`）。标量包络项不伪装成完整状态，缺失/重复/非完整扫描名称
     显式拒绝；`action_key` 可把多个工况合并为同一组合作用。

     `solve_action_combinations_2d(..., vehicle_action_states=...)` 可让对应
     `LiveLoadAction2D` 直接消费预计算车辆状态而不重算活载影响线；提供预计算
     状态时组合截面收敛到这些状态覆盖的 BEAM 梁端，未覆盖截面不补零，多个
     覆盖作用截面集合不一致显式拒绝。`ActionCombinationResult` 新增
     `permanent_states` / `action_states` 审计字段；`_clean_base()` 清空
     `influences` 避免含 `*INFLUENCE` 的基准模型被无车道校验拒绝；
     `action_combination_report.py` 作用表标注“来源=已算车辆完整状态扫描
     （未重算影响线）”。

     验证：`cases/verify_vehicle_action_combinations_2d.py` 离线 **10/10**、
     本机真跑 **14/14**（真实 FEM-Eigen 车辆列阵完整状态 + JTG 基本规则
     `vehicle_impact_factor=1.3` + 附加荷载，控制状态 G/Q/P 独立回算，计算书
     四表同源）；既有 2D 命名作用组合 28/28、组合报告 12/12、组合 UI 21/21、
     2D 车辆列阵 75/75、能力矩阵 411/411 保持通过。

     边界：预计算车辆状态按轴载原值，不自动叠加冲击；仍是 2D 线性完整状态
     组合，不自动判定承载力/裂缝；当前为 Python API，JSON 工程与主界面持久化
     留后续；3D 车行道面目标位移状态组合另立。

137. **【阶段 2 第五十九批：3D 车行道面实际车辆目标响应接入命名作用组合（2026-12-19）】**

     `action_combinations_3d.py` 新增 `VehicleScanAction3D`、
     `vehicle_scan_action_3d()` 与 `combine_vehicle_response_actions_3d()`，形成
     `bridgestudio.vehicle_response_combination_3d` v1。只消费
     `SolveResult.surface_vehicle.state_scans` 中 `status=ok` 的固定横向多目标
     并发状态，保留 `component_map` 的目标节点/DOF/标签与 `case@x` 状态 ID；
     横向扫描、独立纵向车道组、目标不齐、error 项、重复 case、目标分量或
     节点/DOF 不一致均显式拒绝。

     永久基准、`TemperatureAction3D`、`SettlementAction3D`、
     `LoadDeltaAction3D` 在同一组目标节点/DOF 上按静力解差值生成完整
     `EffectState`，与车辆 `state_scan` 一起交给 `load_combination.combine_rules`；
     `LiveLoadAction3D` 的梁端 N/My/Vz 通道与目标响应通道显式分离。
     `VehicleResponseCombination3DResult` 保留 `permanent_state`、`action_states`、
     `component_map` 与 `envelopes`；`action_combination_report.py` 新增该 schema
     分支，控制表首列改为“响应目标”、概要写“目标数”、作用表标注预计算车辆
     来源。

     验证：`cases/verify_vehicle_response_combinations_3d.py` 离线 **9/9**、
     本机真跑 **13/13**，含真实 FEM-Eigen 3D 箱梁梁格双目标固定横向车辆并发
     状态 + JTG 基本规则（`vehicle_impact_factor=1.3`）+ 附加节点荷载，控制
     状态 `G/P/Q` 独立回算、原模型 `.dat` 与车辆登记未改、同源四表计算书
     正确；既有 3D 命名作用组合 26/26、3D 组合报告 14/14、2D 组合报告 12/12、
     组合 UI 21/21、能力矩阵 413/413 保持通过。

     边界：仍为单阶段固定线性 BEAM 响应目标组合，不含多阶段/徐变/预应力/
     索/非线性；车辆状态按轴载原值，不自动叠加冲击；当前为 Python API，
     JSON 工程与主界面持久化留后续；不自动判定承载力/裂缝或正常使用限值。

138. **【阶段 2 第六十批：2D 预计算车辆状态工程 JSON / CLI / 主界面入口（2026-12-19）】**

     `action_combinations_2d.py` 新增 `serialize_vehicle_action_states_2d()` /
     `parse_vehicle_action_states_2d()`：把 `{作用key: {截面: EffectState[]}}`
     序列化为 `{"Q": {"E2_i": [{"state_id":...,"components":{...}}]}}` 并严格
     回读；拒绝坏截面键、重复状态 ID、保留名 G、非有限值和空状态。
     `action_project_to_dict(..., vehicle_action_states=...)` 将已算车辆状态写入
     `bridgestudio.action_cases_2d` v1 工程的可选字段（默认不传时不写该键）；
     `load_action_project_2d()` 保持三返回兼容，新增 `load_action_project_2d_full()`
     返回 `(spec, actions, rules, vehicle_states)`；`run_action_project_2d()`
     自动向 `solve_action_combinations_2d` 传入工程中的预计算车辆状态，CLI
     `action_combinations_2d.py project.json -o result.json` 同步生效且不重算
     活载影响线。`ui_action_combinations.build_project_payload()` 允许 2D
     payload 透传 `vehicle_action_states`，3D 显式拒绝并更新面板说明。

     验证：`cases/verify_vehicle_action_combinations_2d.py` 扩至离线 **14/14**、
     本机真跑 **18/18**（新增车辆状态序列化往返、坏截面/重复状态/保留名负例、
     默认工程零污染、`run_action_project_2d`/`_cli`/主界面入口与真实 2D 车辆
     列阵组合）；既有 2D 命名作用组合 28/28、组合报告 12/12、组合 UI 21/21、
     2D 车辆列阵 75/75、3D 响应组合 13/13、能力矩阵 415/415 保持通过。

     边界：该工程字段仅用于 2D 预计算车辆完整状态组合；轴载不自动叠加冲击；
     3D 工程 JSON/主界面车辆扫描持久化留后续；不自动判定承载力、裂缝或正常
     使用限值。

139. **【阶段 2 第六十一批：3D 预计算车辆响应工程 JSON / CLI / 主界面入口（2026-12-20）】**

     `action_combinations_3d.py` 新增 `VEHICLE_RESPONSE_PROJECT_SCHEMA`
     （`bridgestudio.vehicle_response_cases_3d` v1）、
     `vehicle_response_project_to_dict()`、`load_vehicle_response_project_3d()` 与
     `run_vehicle_response_project_3d()`：把 `ModelSpec3D` 基准、canonical
     `VehicleScanAction3D`（case/component_map/tracer/固定横向元数据）、温度/
     沉降/附加荷载作用及显式 `rules` 固化进工程；加载时重新校验 state_scan
     目标一致性/唯一状态 ID、规则作用集合与模型节点，拒绝无 vehicle_scan、
     live 梁端活载、坏扫描与未知字段。抽出 `_serialize_static_action_3d()` 供
     梁端工程与响应工程共用，原 `action_cases_3d` 序列化输出保持兼容。

     CLI `action_combinations_3d.py` 自动识别 `action_cases_3d` 与
     `vehicle_response_cases_3d` schema，`--report-dir` 可一次写出响应目标
     HTML/DOCX/CSV ZIP 计算书；`ui_action_combinations.build_project_payload()`
     在 3D actions 含 `kind='vehicle_scan'` 时自动构造响应工程（仅显式 rules，
     拒绝 rule_template），`run_from_ui()` 复用响应组合入口、四表、审计 JSON
     与计算书展示。

     验证：`cases/verify_vehicle_response_combinations_3d.py` 扩至离线 **13/13**、
     本机真跑 **17/17**（新增工程往返、规则缺作用/无车辆/坏扫描/live/坏 kind
     负例、run/CLI/报告/主界面入口）；既有 3D 作用工程 26/26、3D 组合报告
     14/14、组合 UI 21/21、能力矩阵 417/417 保持通过。

     边界：3D 响应工程只支持显式 rules，暂不自动 rule_template；仍为单阶段
     固定线性 BEAM 目标响应组合，车辆轴载原值不自动叠加冲击；不自动判定
     承载力、裂缝或正常使用限值。

140. **【阶段 2 第六十二批：3D 车辆目标响应工程 JTG D60-2015 规则模板闭环（2026-12-20）】**

     `action_combinations_3d.py` 新增 `_parse_rule_template_header()`（梁端与
     目标响应工程共用模板头校验）与 `_rules_from_template_response_3d()`；
     `vehicle_response_project_to_dict(..., rule_template=...)`、
     `load_vehicle_response_project_3d()` 与 `run_vehicle_response_project_3d()`
     现支持 JTG D60-2015 `basic/frequent/quasi/all` 模板，显式 `rules` 与模板
     必须且只能给一个。

     `VehicleScanAction3D.impact_mode='exclude'` 的基本组合须显式给
     `vehicle_impact_factor`（预计算 state_scan 不自动推算车道冲击系数）；频遇/
     准永久要求 `exclude` 且拒绝冲击系数；`include` 模式不允许再叠加冲击系数；
     `limit_state='all'` + exclude + 显式系数会生成 ULS/频遇/准永久规则并写 basis
     （Q=1.4×1.3=1.82、频遇 0.7、准永久 0.4）。
     `ui_action_combinations.build_project_payload()` 在 3D `vehicle_scan` 模式
     下不再拒绝 `rule_template`，`run_from_ui()` 与 CLI/计算书同源。

     验证：`cases/verify_vehicle_response_combinations_3d.py` 扩至离线 **15/15**、
     本机真跑 **19/19**（新增 all 模板系数/依据、缺冲击系数/含冲击 SLS/include
     叠加冲击负例与 UI 模板运行）；既有 3D 作用工程 26/26、3D 组合报告 14/14、
     组合 UI 21/21、能力矩阵 419/419 保持通过。

     边界：规则模板只生成显式系数与 basis，不构成规范合格判定；3D 目标响应
     仍限单阶段固定线性 BEAM，车辆轴载原值不自动叠加冲击；不自动判定承载力、
     裂缝或正常使用限值。

141. **【阶段 2 第六十三批：永久作用分量与逐分量分项系数闭环（2026-12-20）】**

     `load_combination.py` 扩展 `CombinationRule`：新增可选
     `permanent_coefficients`（永久作用名 → `unfavorable/favorable` 完整系数，
     Python 亦接受二元组），未列分量沿用 `permanent_unfavorable/favorable`
     标量默认。`combine_state_envelope()` 仍在“全部永久分量取不利系数”与
     “全部取有利系数”两种全局模式下枚举，但每个分量按其自身系数参与求和，
     不把不同永久分量拆成独立符号组合；`CombinedEnvelope` 新增
     `permanent_mode_min/max` 与 `permanent_action_factors_min/max`，
     `verify_controlling_state()` 按逐分量系数独立回算，
     `parse_effect_document()` / `combine_effect_document()` 往返该字段。
     单 `G` 且未给逐分量系数时，旧标量口径与 JSON 输出保持兼容。

     `action_combinations_2d.py` 新增 `PermanentLoadComponent2D`（追加节点/单元
     荷载，求解前校验保留名/重名/空荷载/节点/单元区间/非有限值）与 JTG
     D60-2015 表 4.1.5-2 永久作用分类表 `JTG_PERMANENT_CATEGORIES`
     （concrete_gravity 1.2/1.0、steel_gravity 1.1/1.0、prestress 1.2/1.0、
     soil_gravity 1.2/1.0、shrinkage_creep 1.0/1.0、earth_pressure 1.4/1.0、
     buoyancy 1.0/1.0）；`action_combinations_3d.py` 新增
     `PermanentLoadComponent3D`（仅 `NodalLoad3D`，与阶段求解边界一致）。
     基准永久作用仍为 `G`，每个追加分量单独求“基准 + 分量”减基准解，作为
     独立永久状态进入 2D/3D 梁端及 3D 车辆目标响应组合；结果新增
     `permanent_keys` / `permanent_components` 审计元数据，
     `_combine_section` 与 `combine_section_action_states*` 支持多永久映射。

     JTG 基本组合模板新增 `permanent_actions` / `permanent_categories` /
     `permanent_coefficients`：分类系数乘 γ0，显式最终系数不再乘 γ0，未列
     分量沿用标量默认（可被 `coefficient_overrides` 全局覆盖）；同一分量不得
     同时给分类和显式覆盖，未知分类/未知分量显式拒绝。频遇/准永久永久作用
     保持标准值 1.0，仅 SLS 模板拒绝永久分类/覆盖，`limit_state='all'` 只把
     分类用于 ULS。工程 JSON 新增可选 `permanent_components` 与规则
     `permanent_coefficients`；新增 `load_action_project_2d_bundle()` /
     `load_action_project_3d_bundle()` /
     `load_vehicle_response_project_3d_bundle()` 完整往返，`run_*`、CLI 与
     `ui_action_combinations.build_project_payload()` 同源；旧三/四元加载器遇
     `permanent_components` 显式拒绝并提示 bundle，不静默丢失分量。
     `action_combination_report.py` 在作用表末尾追加永久分量行，系数表按
     分量显示最终系数（如 `G=1.1；G_pav=1.4`），控制状态 ID 保留全部分量；
     报告仍只消费已算结果，不重新求解、不判定承载力/裂缝。

     验证：新增 `cases/verify_permanent_action_components.py` 本机 **34/34**、
     无内核 CI **30/30**（组合闭式与负例、JSON 往返、JTG 表4.1.5-2 分类与
     模板负例、2D/3D 替身求解与工程/CLI/UI、车辆目标响应与计算书、真实
     2D/3D 内核分量差值 = 独立静力解之差且控制状态可回算）；既有
     `verify_load_combination.py` 24/24、2D 组合 28/28、3D 组合 26/26、2D/3D
     组合报告 12/12 与 14/14、组合 UI 21/21、2D 车辆组合 18/18、3D 车辆响应
     19/19、2D 活载完整状态 10/10、多车道并发 9/9、能力矩阵 **421/421**
     保持通过。

     边界：仅单阶段固定线性 2D/3D BEAM；3D 永久分量只收 `NodalLoad3D`；
     基础变位仍走支座沉降作用类别；不接多阶段/徐变/预应力/索/非线性，不自动
     判定承载力、裂缝或正常使用限值，也不宣称与 Midas 逐值对拍。

142. **【阶段 2 第六十四批：3D 梁端六分量活载状态影响线与命名组合闭环（2026-12-20）】**

     FEM-Eigen `fem_3d.hpp` 的 `LiveBeamStateInfluence3D` 新增 `Vy/T/Mz`，
     `compute3DLiveBeamStateInfluences()` 将每车道每梁端影响线由
     N/My/Vz 扩为 N/Vy/Vz/T/My/Mz 六分量；`example_3d_grillage.cpp` 的
     `<stem>_live_state.txt` 目标行同步写出 `N/Vy/Vz/T/My/Mz`（旧三力字段
     仍在，旧解析器可忽略新增字段）。`test_live_state_3d.cpp` 增加横向
     lane（DOF=2）的 Vy/Mz 与绕梁轴扭矩 lane（DOF=4）的 T 单位荷载闭式
     锚点，验证 Vy=-1、Mz=10、T=±1 与零无关分量。

     BridgeStudio `live_state_concurrent.py` 的 `TargetInfluence` 增加可选
     `Vy/T/Mz`、`has_full_forces` 与 `vector()`；`parse_live_state_text()`
     保留六分量，兼容旧 3 分量文件，并显式拒绝只给部分 Vy/T/Mz 或向量
     长度与车道位置数不一致。`_functional_spec()` / `_functional_plan()`
     支持旧 3 元 (N,My,Vz) 与 6 元 (N,Vy,Vz,T,My,Mz) 泛函，同一调用混用
     显式拒绝；`generate_linear_response_states()` 与
     `generate_multilane_response_states()` 按泛函长度输出三力或六分量，
     2D/旧 CLI 并发应力路径保持三力 + 线性应力旧口径。

     `action_combinations_3d.py` 的 `_section_functionals()` 改为六分量内力
     + N/My 正应力 + Vz 剪应力共 9 个 6 元泛函；`_effect_state()` 与
     `_delta_from_base()` 要求并保留 N/Vy/Vz/T/My/Mz；
     `solve_action_combinations_3d()` 对缺少 Vy/T/Mz 的旧内核影响线显式
     拒绝并提示重新编译 `example_3d_grillage.exe`；`component_scope` 与
     `action_combination_report.py` 的 3D 边界说明同步更新为六分量内力，
     控制表/计算书仍只消费已算状态，不重新求解，不自动给出承载力或裂缝
     合格判定。

     验证：FEM-Eigen CTest `live_state_influences_3d` 与
     `live_state_influences_2d` **2/2**；`live_state_3d` 锚点
     `ALL PASS — live six-component state influences`。BridgeStudio
     `cases/verify_action_combinations_3d.py` 离线 **20/20**、本机真跑
     **31/31**（旧三力兼容、缺项/混用负例、六元泛函、过零/单位荷载锚点、
     四作用直接静力解六分量逐项对拍、单车道 2×9×2=36 候选）；
     `cases/verify_grillage_multilane.py` **17/17**；
     `verify_live_state_concurrent.py` 21/21、2D 活载完整状态 10/10、多车道
     并发 9/9、永久分量守卫 34/34、2D/3D 组合报告 12/12 与 14/14、组合 UI
     21/21、3D 车辆响应 19/19 保持通过；能力矩阵新增六分量行后
     **423/423**。

     边界：T/Vy/Mz 仅作为梁端内力分量进入组合，未做弯扭组合应力、扭转
     翘曲应力或规范设计验算；2D/旧三力文件继续可用，但 3D 命名作用组合
     不静默降级为三力；仍是单阶段一次成桥固定线性 BEAM，不宣称与 Midas
     移动荷载逐值对拍。

143. **【阶段 2 第六十五批：施工阶段成桥态接入 2D/3D 命名作用组合（2026-12-20）】**

     `action_combinations_2d.py` 新增 `_validate_staged_base_2d()` /
     `_completion_base_2d()` / `_zero_beam_result_2d()`；
     `action_combinations_3d.py` 的 `_validate_base_spec()` 改为返回基准信息
     （`staged/stage_count/stage_ids`）并接受多阶段固定线性基准，新增
     `_completion_base_3d()` / `_zero_beam_result_3d()`。无阶段/一次成桥单阶段
     仍走既有单次基准，单阶段旧行为保持。

     多阶段固定线性基准只解一次原阶段模型：2D 取最终阶段累计 `final_beam`
     （N/My/Vz），3D 取最终阶段累计六分量 `final_beam`，3D 车辆目标响应取
     最终阶段累计 `final_disp`，作为永久基准 G；温度、沉降、附加荷载、活载
     与追加永久分量全部在成桥线性零永久模型（2D 无阶段零荷载、3D 单阶段
     全激活零荷载）上增量求差，避免把施工阶段包络或半成品构型混入运营组合。
     2D 允许固定线性阶段荷载与固定有效系数等效预张拉，3D 允许阶段
     `Stage3D.prestress`（信息性 `tendons` 不参与求解）；多阶段最终阶段须
     激活全部单元，显式拒绝阶段徐变/收缩/龄期 `TIME`、阶段支座增减
     （2D added/removed boundaries）、阶段温差、`STAGEEVOL`、索张拉/无应力
     长度、阶段 `CE` 常量覆盖、`CABLE/STRUT`、K0、非 BEAM 与非线性。

     结果 JSON 新增 `base_stages`、`stage_ids`、`base_permanent_source`
     （`staged_final_cumulative` / `single_stage_base`）与
     `variable_increment_basis`（`completed_structure_linear_elastic` /
     `single_stage_linear_elastic`）；`action_combination_report.py` 在表注与
     计算书概要写入最终阶段累计基准，工程 JSON/CLI/Streamlit 主界面/3D 车辆
     响应工程同源；报告仍只消费已算结果，不重新求解、不自动判定承载力或裂缝。

     验证：新增 `cases/verify_staged_action_combinations.py` 本机 **21/21**、
     无内核 CI **15/15**（2D/3D 阶段校验负例、2D/3D 替身确认最终累计 G 与
     零成桥模型增量、2D/3D 阶段工程/CLI/UI 与车辆响应工程往返、真实 2D/3D
     阶段最终累计、阶段等效预张拉进入 G、2D/3D 活载增量对拍）；
     `cases/verify_action_combinations_2d.py` 28/28、
     `cases/verify_action_combinations_3d.py` 本机 **32/32** / 离线 **21/21**、
     `cases/verify_permanent_action_components.py` 34/34、2D/3D 组合报告 12/12
     与 14/14、组合 UI 21/21、2D/3D 车辆组合 18/18 与 19/19、
     `verify_live_state_concurrent.py` 21/21、2D 活载完整状态 10/10、多车道
     并发 9/9、3D 梁格多车道 17/17、组合内核 24/24；能力矩阵新增施工阶段
     成桥态行后 **425/425**。

     边界：G 是最终阶段累计成桥状态，温度/沉降/活载等增量按成桥弹性刚度
     线性叠加；不包含阶段时变徐变/收缩、阶段温度、截面形成、钢束—混凝土
     逐阶段协同、规范设计验算或 Midas 逐值对拍。

144. **【阶段 2 第六十六批：阶段预应力放张/重新激活闭环 PRESTRESS_OFF/ON（2026-12-20）】**

     FEM-Eigen `Model2D::Stage` / `Model3D::Stage3D` 新增
     `prestressRelease` / `prestressReactivate`，2D `*STAGE` 与 3D `*STAGE`
     支持逗号分隔的 `PRESTRESS_OFF=<张拉阶段>:<束号>,...` /
     `PRESTRESS_ON=<张拉阶段>:<束号>,...`。阶段束在张拉阶段内按输入顺序从 1
     编号，程序化构造默认 `id=0` 也在求解时统一规范化；2D 在
     `processPrestress(mc)` 后按同一次 `applyEquivPrestressLoads2D(ps, Pe)`
     记录该束等效荷载，后续放张/激活分别追加 `-Pe` / `+Pe` 并随
     `cumulativeLoads` 延续，线性求解下与初始等效荷载精确抵消/恢复；3D 复用
     `buildPsEquiv(ps, ±Pe)` 把放张/激活作为对应阶段增量等效荷载，按当前激活
     构型卸载/重新加载。非法/未来/不存在引用、重复引用、同阶段同时放张与
     激活、连续两次放张、未放张就重新激活均显式报错；与 `STAGEEVOL=1`、
     2D `TENDON`/`PROFILE` 阶段束、2D/3D 非线性阶段及线性/非线性倒拆显式拒绝。
     `example_stage` 对带生命周期的正装跳过仅作诊断的正装-倒拆残差（`--backward`
     仍明确报错），默认不写新增键时既有 `.dat`、数值与黄金基线逐位不变。

     BridgeStudio `Stage2D` / `Stage3D` 新增 `prestress_release` /
     `prestress_reactivate`；`BridgeSpec.validate_model()` 与 `ModelSpec3D`
     Pydantic 校验按阶段顺序模拟束活动状态，`to_dat()` 按排序后的确定性顺序
     输出 `PRESTRESS_OFF=` / `PRESTRESS_ON=`，JSON 往返保留引用。命名作用组合
     的 2D/3D 阶段基准校验接受生命周期并保持 STAGEEVOL 拒绝，结果 JSON 新增
     `stage_prestress_lifecycle`，`action_combination_report.py` 在作用表注
     写明各阶段放张/重新激活（仍只消费已算出的最终阶段累计 G，不重新求解、
     不自动给出承载力或裂缝合格判定）。当前入口为 Python API 与 `.dat`，
     Streamlit 暂未单列生命周期控件。

     验证：新增 `cases/verify_stage_prestress_lifecycle.py` 本机 **26/26**、
     无内核 CI **17/17**（序列化/排序/JSON 往返/默认零污染、2D/3D 非法状态
     负例、组合元数据与报告表注、真实 2D/3D 张拉→放张→重新激活、选择性放张、
     全部放张归零与命名组合最终 G 对拍）；FEM-Eigen `test_2d` **186/186**、
     `test_3d` **166/166**、`test_3d_nl` **102/102**（C++ 专项覆盖程序化与
     `.dat` 两条路径、直线/曲线束、非法引用与非线性/倒拆拒绝）。
     BridgeStudio `cases/verify_staged_action_combinations.py` 本机 **21/21**、
     `cases/verify_action_combinations_2d.py` 28/28、
     `cases/verify_action_combinations_3d.py` 本机 **32/32**、
     `cases/verify_permanent_action_components.py` 34/34、2D/3D 组合报告 12/12
     与 14/14、组合 UI 21/21、2D 车辆组合 18/18 保持通过；能力矩阵新增生命
     周期行后 **427/427**。

     边界：生命周期只作用于固定有效系数阶段等效预张拉，不建立真实钢束单元、
     不含 `STAGEEVOL` 龄期演化、非线性阶段、阶段徐变/收缩耦合或规范设计验算；
     3D 放张/重新激活按释放阶段当前激活构型施加反向/正向等效荷载，因此结果
     取决于阶段体系转换历史，不宣称与 Midas 逐值对拍。

145. **【阶段 2 第六十七批：阶段预应力生命周期接入建造器、ModelDoc 与工作台（2026-12-20）】**

     新增 `stage_lifecycle.py`：`parse_stage_lifecycle()` 严格解析并规范化
     `[{"stage":4,"release":[[1,1],[2,1]]},{"stage":5,"reactivate":[[1,1]]}]`，
     仅允许 `stage` / `release` / `reactivate`，拒绝非 JSON、非数组、未知键、
     空动作、非正/布尔值、重复阶段与重复引用；`apply_stage_lifecycle()` 按连续
     阶段号追加空 `Stage2D` / `Stage3D` 到最大引用阶段，再把动作挂接到对应阶段，
     并拒绝已存在生命周期引用的阶段覆盖。

     `build_beam_bridge(..., stage_lifecycle=...)` 与
     `build_box_grillage_3d(..., stage_lifecycle=...)` 可直接接收 JSON 字符串或
     解析后列表；非空要求已开启逐跨施工并设置逐跨张拉力 > 0，否则显式报错。
     引用束号是否存在、状态转换、梁单元激活与 STAGEEVOL/非线性等边界仍由
     `BridgeSpec.validate_model()` / `ModelSpec3D` 唯一校验器把关。`ModelDoc`
     的 `beam_bridge` / `grillage3d` 在 DEFAULTS 新增默认空 `stage_lifecycle_json`，
     在 FIELDS 新增文本框（仅 `staged` 且张拉力 > 0 显示），`_build_*` 解析透传，
     `validate()` 给中文错误，工程 JSON 往返保留；空默认 `.dat` 与 12 格黄金
     哈希逐位不变。

     验证：扩展 `cases/verify_stage_prestress_lifecycle.py` 至本机 **45/45**、
     无内核 CI **33/33**（JSON 正负例、2D/3D ModelDoc 阶段追加/校验/`.dat`/
     工程往返/面板控件、真实 2D/3D ModelDoc 求解与最终 G 对拍）；
     `verify_workbench_ui.py` 83/83、`verify_stage_tension_2d.py` 60/60、
     `verify_stage_tension_3d.py` 145/145、
     `cases/verify_staged_action_combinations.py` 21/21、能力矩阵 **427/427**
     保持通过；能力矩阵 §3 覆盖计数同步为 `beam_bridge 20/20/0`、
     `grillage3d 21/22/0`。

     边界：生命周期仍只作用于固定有效系数阶段等效预张拉，不建立真实钢束单元，
     不含龄期演化、非线性或阶段徐变耦合；不自动判定承载力或裂缝，也不宣称
     与 Midas 逐值对拍。

146. **【阶段 2 第六十八批：2D/3D 非线性正装阶段预应力生命周期闭环（2026-12-20）】**

     FEM-Eigen 2D `solveModel2DStages()` 解除非线性生命周期拒绝：固定有效系数
     EQUIV 阶段束在非线性累计荷载求解器中放张追加 `-Pe`、重新激活追加 `+Pe`，
     累计荷载精确抵消/恢复；非线性下 `METHOD=AUTO` 按 TENDON 解释，与显式
     TENDON/PROFILE 阶段束一并拒绝，`STAGEEVOL=1` 与 2D 倒拆仍显式拒绝。

     3D `solveModel3DStagesNonlinear()` 新增 `LifecyclePrestress3D` /
     `lifecyclePrestresses`，阶段束按输入顺序规范为 1..n；三维非线性全量平衡
     在 `psKeep` 中保留原 `+Pe`，放张追加 `-Pe`、重新激活再追加 `+Pe`，直线与
     曲线束复用同一 `prestressEquivalentLoadsAtPe()`，总节点荷载精确抵消/恢复。
     校验未来/不存在/重复/冲突引用、状态转换、放张/激活阶段束单元激活、
     `STAGEEVOL=1` 混用；线性/非线性倒拆继续通过 `buildStageCumulative3D()`
     显式拒绝。BridgeStudio `Stage2D`/`Stage3D`、`ModelDoc.stage_lifecycle_json`
     与命名作用组合契约保持不变，现有生命周期模型可直接进入非线性正装。

     验证：FEM-Eigen `test_2d` **189/189**、`test_3d` **166/166**、
     `test_3d_nl` **114/114**（直线/曲线束三阶段张拉→放张→重新激活、非线性放张
     归零、程序化束号、非法引用/未激活/STAGEEVOL/倒拆拒绝）；BridgeStudio
     `cases/verify_stage_prestress_lifecycle.py` 本机 **49/49**、无内核 CI
     **33/33**（新增真实 2D `example_stage` 与 3D `example_3d_stage_nl` 非线性
     正装放张/恢复与归零对拍）；能力矩阵 **427/427** 保持通过。

     边界：仍为固定有效系数等效预张拉，不建立真实钢束单元，不含龄期演化、
     阶段徐变耦合或规范设计验算；非线性倒拆不支持生命周期，不宣称与 Midas
     逐值对拍。

147. **【阶段 2 第六十九批：阶段预应力生命周期审计、预加力与 PSC/校核口径闭环（2026-12-20）】**

     `stage_lifecycle.py` 新增 `lifecycle_summary()`、`final_status_text()` 与
     `lifecycle_report_table()`：按施工阶段顺序整理 `PRESTRESS_OFF/ON` 动作，
     输出每根阶段束的最终活动状态、重新激活标记与只读审计表；该表来源明确为
     `model_stage_input`，不重新求解。

     2D `solve_2d.py` 在 `Solve2DResult` 记录生命周期摘要；
     `prestress_stage_force_tables()` 在生命周期模型上增加「最终状态」列并生成
     `stage_prestress_lifecycle_table`；`psc_stage_2d.evaluate()` 对最终已放张束
     保留张拉控制力与张拉阶段 Pe 历史，但将 σpe / 0.75fpk / 伸长量记为「—」、
     状态标为「最终已放张（不评估）」，重新激活束恢复正常比较。

     3D `result_3d.py` 的 `tables(model)` 同步为阶段束表增加最终状态列并输出
     `stage_prestress_lifecycle_table`；`tendon_geometry.psc_check_table()` 新增
     `final_active` / `lifecycle_used` 参数标记最终放张束；
     `_checks_stage_prestress()` 在生命周期模型上输出「阶段预应力生命周期」
     与「最终有效预应力合计」，`_checks_strand_stress()` 只对最终有效束做
     张拉控制应力比较并注明排除数量。`report_2d.py` / `report_3d.py` 新增
     「阶段预应力生命周期审计」章并消费同源表；`workbench_config.py` 将新表
     登记到高级表白名单与「7DOF / 预应力」分组。无生命周期模型的默认表头、
     报告、校核与工作台保持不变。

     验证：扩展 `cases/verify_stage_prestress_lifecycle.py` 至本机 **60/60**、
     无内核 CI **43/43**（生命周期摘要/审计表、2D/3D 最终放张 PSC 不评估、
     重新激活恢复比较、阶段预加力表最终状态列、3D 校核排除与最终合计、工作台
     表登记、真实 2D `example_stage --stage-prestress-force` 集成）；
     `verify_prestress_loss_2d.py` 358/358、`verify_stage_prestress.py` 120/120、
     `verify_stage_tension_2d.py` 60/60、`verify_stage_tension_3d.py` 145/145、
     `verify_report_2d.py` 151/151、`verify_report_3d.py` 149/149、
     `verify_workbench_ui.py` 83/83、能力矩阵 **427/427** 保持通过。

     边界：生命周期审计表是模型输入整理，不重新求解；PSC 表仍是信息性辅助，
     不构成规范承载力、裂缝或 Midas PSC 合格判定。

148. **【阶段 2 第七十批：STAGEEVOL=1 与生命周期联动、ACTIVE=0 状态与终态校核（2026-12-20）】**

     FEM-Eigen `StagePrestressState` 新增 `active`（默认 `true`）；仅最终放张
     状态在 2D `[PRESTRESSSTATE2D]`、3D `stage prestress state` 和非线性
     `[PRESTRESSSTATE]` 行末输出 `ACTIVE=0`，默认未启用生命周期的文本保持逐
     字节不变。`fem_2d.cpp`、`fem_3d.hpp` 与 `fem_3d_nl.hpp` 支持
     `STAGEEVOL=1` 与 `PRESTRESS_OFF/ON` 联动：保留每束首次张拉 `t0`，放张
     阶段先按当前 `TIME` 演化到理论 `Pe(t)` 再施加 `-Pe(t)`，放张期间继续
     更新理论龄期状态但不向结构追加 `ΔPe`/预应力荷载，重新激活按同一 `t0`
     在当前龄期的 `+Pe(t)` 恢复；2D 累计荷载、3D 线性增量和 3D 非线性
     `psKeep` 全量平衡同口径，线性和非线性倒拆仍显式拒绝生命周期。

     BridgeStudio `stage_lifecycle.py` 新增可选 `time`（追加阶段或原 `TIME=0`
     阶段设置龄期，已有正龄期冲突报错）；`bridge_spec.py`、`model_spec_3d.py`
     与 `model_doc.py` 解除 `STAGEEVOL+生命周期` 拒绝并统一校验全部阶段
     `TIME>0`、非倒退，命名作用组合仍显式拒绝 `STAGEEVOL`。
     `prestress_stage_state.py` 解析可选 `ACTIVE=0/1`（缺省 1），存在放张行时
     状态表增加「状态」列并保留理论 `LOSS/PE/σpe/σl6`；`psc_stage_2d.py`、
     `tendon_geometry.py` 与 `result_3d.py` 合并模型生命周期和 `ACTIVE=0`，
     最终放张束标「最终已放张（不评估）」并排除 σpe≤0.75fpk 比较，3D 最终
     有效预应力合计与张拉控制应力改用演化最后阶段当前 PE；
     `fem_eigen_stage_nl.parse_nlstage()` 修复 `[PRESTRESSSTATE]` 被误当作
     `[BEAM]` 行解析的漏洞。

     验证：FEM-Eigen `test_2d` **196/196**、`test_3d` **170/170**、
     `test_3d_nl` **119/119**；BridgeStudio
     `cases/verify_stage_prestress_lifecycle.py` 本机 **97/97**、无内核 CI
     **63/63**；`verify_prestress_loss_2d.py` 358/358、
     `verify_stage_prestress.py` 120/120、`verify_stage_tension_2d.py` 60/60、
     `verify_stage_tension_3d.py` 145/145、`verify_report_2d.py` 151/151、
     `verify_report_3d.py` 149/149、`cases/verify_workbench_ui.py` 83/83、
     `cases/verify_staged_action_combinations.py` 21/21、
     `verify_capability_matrix.py` **427/427** 通过。

     边界：逐跨激活梁格在成桥构型放张后轴压归零，但分期激活形成的次内力
     残差保留，重新激活与对应参考模型一致；报告只消费本次已算出的结果，
     不重新求解、不自动给出承载力或裂缝合格判定，也不宣称 Midas 逐值对拍。

149. **【阶段 2 第七十一批：命名作用组合接纳 STAGEEVOL=1 与生命周期阶段基准（2026-12-20）】**

     `action_combinations_2d._validate_staged_base_2d()` 与
     `action_combinations_3d._validate_base_spec()` 的多阶段分支现识别
     `STAGEEVOL=1` 阶段束，允许其与固定有效系数束、`PRESTRESS_OFF/ON`
     生命周期共同进入阶段最终累计 G。阶段 `TIME` 仅允许用于纯弹性
     `STAGEEVOL=1` 预张拉演化：全部阶段须有限、`TIME>0` 且不倒退；2D 新增
     `_model_has_time_effects_2d()` 检查模型/阶段徐变收缩，3D 继续检查
     `creep_dphi` 与模型徐变收缩/K0 字段。阶段支座增减、阶段温差、索张拉、
     阶段 CE 覆盖、CABLE/STRUT、非 BEAM、K0 与非线性等原边界保持不变。

     阶段求解器仍只解一次，以最终累计 `final_beam` / 最终位移作为 G；温度、
     沉降、附加荷载、活载与追加永久分量仍在成桥零永久模型上增量求解。
     STAGEEVOL 阶段基准在 `ActionCombinationResult`（2D/3D 常规组合与 3D
     车辆目标响应组合）新增 `stage_prestress_evolve=true` 与 `stage_times`
     审计字段；`action_combination_report.py` 表注写明“STAGEEVOL=1 龄期
     演化预张拉（各阶段 TIME）、最终累计 G 已反映末阶段有效力与生命周期、
     组合侧不重算损失”。工程 JSON/CLI/主界面与计算书同源，2D/3D 阶段工程
     往返保留阶段 TIME、损失表与生命周期。

     验证：`cases/verify_staged_action_combinations.py` 本机 **32/32**、无内核
     CI **24/24**（新增 STAGEEVOL+生命周期 2D/3D 校验、缺 TIME/倒退/阶段或
     模型徐变负例、工程往返、结果/报告元数据、真实 2D/3D 内核 G/增量对拍）；
     `cases/verify_stage_prestress_lifecycle.py` 本机 **99/99**、无内核 CI
     **65/65**；`verify_prestress_loss_2d.py` 358/358、
     `verify_stage_prestress.py` 120/120、`verify_stage_tension_2d.py` 60/60、
     `verify_stage_tension_3d.py` 145/145、`verify_report_2d.py` 151/151、
     `verify_report_3d.py` 149/149、`cases/verify_workbench_ui.py` 83/83、
     能力矩阵 **427/427** 保持通过。

     边界：STAGEEVOL 仍为等效预张拉龄期演化，不建立真实钢束单元；组合不含
     阶段/模型徐变收缩、截面形成、钢束—混凝土逐阶段协同、承载力/裂缝判定
     或 Midas 逐值对拍。

150. **【阶段 2 第七十二批：3D 阶段束逐节点 PROFILE 与钢束几何转换（2026-12-20）】**

     FEM-Eigen `Model3D::Prestress3D` 新增逐节点竖向偏心 `profile`（m，形心
     上方为正），`*STAGE` 新增关键字语法
     `PRESTRESS=<elems>:P=<P>:PROFILE=e0,e1,...[:LOSS=...|:LOSSREF=...]`；
     `PROFILE` 与 `E/S` 互斥，点数必须等于单元数 + 1，拒绝非有限值、重复/
     不连续 ELEM、非梁/未激活单元、自环和零长度筋段。`ELEM` 必须按连续开链
     顺序给出：多单元链从首列出单元的自由端出发，单单元链按 `EN` 的 `n1→n2`
     读取；旧位置模式与 `E/S` 输出保持逐位不变。

     新增共用 `prestressProfileEquivalentLoads3D()`：每个相邻梁节点间的直线
     筋段在起点施加 `+Pe·u`、终点施加 `-Pe·u`，并分别按 `r_k=(0,0,e_k)`
     施加 `r×F` 节点力矩，中间节点累加前后两段。三维线性
     `solveModel3DStages()` 与非线性正装 `solveModel3DStagesNonlinear()` 共用
     该函数，因此支持变高梁、梁节点抛物线采样和非共线折线链；常量 PROFILE
     在直梁链上退化为旧 `E=` 的轴压 + 端弯矩。生命周期放张/重新激活及
     `STAGEEVOL=1` 龄期增量沿用该束的逐节点 PROFILE 荷载。

     BridgeStudio `Prestress3D` 新增 `profile` 与 Pydantic / `validate_model_3d()`
     双重校验（`_prestress_profile_errors()` 核对互斥、长度、有限性、BEAM/
     BEAM7、开链顺序与重复/自环）；`.dat` 对带 profile 的束保留 `elems` 原链
     序且不压缩为范围，支持 `LOSS=` 与 `LOSSREF=` 两个分支。新增
     `TendonDef.prestress_profile_kwargs(model, elems=...)`：将变高 `PARABOLIC`
     与 `POLYLINE` 按模型梁节点 x 采样为
     `profile_k = tendon_z(x_k) - beam_node_z_k`，校验无分支开链、x 严格递
     增、首末 x 与 `x0/x1` 一致、节点横向 y 与束横向 y 一致；单单元若 `n1`
     位于较大 x 端会自动反转 profile 以符合 `n1→n2`。该方法不修改模型、不写
     文件，仍须调用方显式 `Prestress3D(**kw)` 才进入求解；旧
     `prestress_kwargs()` / `candidate_row()` 的共线等端高候选边界保持不变。

     验证：FEM-Eigen `test_3d` 扩至 **185/185**（单单元两端偏心手算对拍、
     非共线多单元逐段手算、常量 PROFILE=旧 `E=`、生命周期放张归零/恢复、
     反向单单元 `EN` 方向、`.dat` 解析与冲突/重复/断链负例），`test_3d_nl`
     扩至 **122/122**（三维非线性非共线多单元 PROFILE 与手算节点荷载一致），
     `test_2d` **196/196**；BridgeStudio `cases/verify_tendon_geometry.py` 扩至
     **71/71**（变高抛物线/折线采样、反向单单元、Pydantic/`validate_model_3d`
     负例、LOSS/LOSSREF 输出与字段变异复检），`verify_stage_prestress.py`
     本机 **132/132** / 离线 **42/42**（新增真实 3D 线性变高抛物线/折线/反向
     单单元/常量旧 `E=` 对拍与非线性折线对拍）；`verify_report_3d.py` 149/149、
     `cases/verify_workbench_ui.py` 83/83、
     `cases/verify_staged_action_combinations.py` 32/32、能力矩阵 **427/427**
     保持通过。

     边界：PROFILE 只表达相对梁节点的竖向局部偏心，不表达独立横桥向偏位，
     仍是等效荷载法而非独立钢束单元或钢束—混凝土逐阶段协同；不自动判定
     承载力或裂缝。报告只消费已算出的结果，不重新求解、不自动给出承载力或
     裂缝合格判定，也不宣称与 Midas 逐值对拍。

151. **【阶段 2 第七十三批：3D 梁格曲线钢束归一化 JSON 接入建造器、ModelDoc 与工作台（2026-12-20）】**

     第七十二批把内核 `PROFILE` 和 `TendonDef.prestress_profile_kwargs()` 打通，
     但三跨箱梁梁格建造器仍只能用统一端部偏心 `e` 与单一矢高 `s`，用户无法在
     界面直接输入多点折线或自定义抛物线，也未获得逐跨逐节点采样与截面越界
     校验。本批把用户输入到 `.dat`、几何审计与求解主链补齐。

     `tendon_geometry.py` 新增 `LocalTendonPoint3D`、`LocalTendonProfile3D` 与
     `parse_local_tendon_profile()`：以归一化跨内里程 `s∈[0,1]` 与相对梁形心
     的竖向偏心 `e`（m，向上为正）描述一跨线形；`PARABOLIC` 使用
     `e(s)=e0+(e1-e0)s+4sag·s(1-s)`，`POLYLINE` 由 `points:[{s,e}]` 线性连接，
     要求 `s` 从 0 严格递增到 1；`sample()` 按梁节点里程采样，
     `max_abs_eccentricity()` 计算端点/控制点及抛物线顶点（若在跨内）的真实
     最大偏心，`to_tendon_def()` 生成用于清单/几何审计的同源 `TendonDef`。
     解析严格拒绝未知键、错误段型、非有限值、点数不足、控制点乱序或端点未
     覆盖 `[0,1]`，并给中文定位信息。

     `grillage_3d.build_box_grillage_3d()` 新增 `stage_tension_profile`（JSON
     字符串、字典或 `LocalTendonProfile3D`）。非空时要求 `staged=True`、
     `stage_tension_kN>0` 且与标量 `stage_tension_e/stage_tension_s` 互斥，按
     每跨实际梁节点 x 采样为 `Prestress3D.profile`，并检查全跨最大偏心不超过
     `h/2`；每跨每条纵梁线生成对应 `TendonDef`（PARABOLIC/POLYLINE），PSC、
     弧长和几何审计可自动消费。`.dat` 写出 `:PROFILE=...`，可与 `LOSS=`、
     `LOSSREF=`、生命周期 `PRESTRESS_OFF/ON`、`STAGEEVOL=1` 组合；默认空时
     逐字节保持旧位置/E/S 输出与 12 格默认 `.dat` 黄金哈希不变。

     `ModelDoc.DEFAULTS/FIELDS["grillage3d"]` 新增默认空的
     `stage_tension_profile_json` 文本控件（逐跨施工即显示，Streamlit 参数面板
     经统一渲染获得入口）；`_grillage3d_tension_checks()` 对非法 JSON、未知键、
     无张拉力、与标量 e/s 互斥、真实最大偏心超截面半高中文拦截；
     `content_sha256` 与项目 JSON 自动保留该参数。

     验证：`verify_stage_tension_3d.py` 由 145 扩至 **177/177**（归一化
     PARABOLIC/POLYLINE 采样、全跨顶点偏心、`.dat` PROFILE、LOSSREF/生命周期/
     STAGEEVOL 组合、20+ 非法参数、ModelDoc/控件/中文校验，以及真实 3D 梁格
     `PROFILE` 与独立手算节点荷载位移/梁端六分量对拍）；
     `cases/verify_tendon_geometry.py` 由 71 扩至 **77/77**（归一化线形对象
     采样/极值/对象生成与负例）；`verify_capability_matrix.py` **427/427**
     （§3 `grillage3d` 覆盖更新为 `22/23/0`）；`verify_model_doc.py` 56/56、
     `cases/verify_workbench_ui.py` 83/83、`cases/verify_optin_reachability.py`
     155/155 保持通过；默认 12 格 `.dat` 黄金哈希逐位不变。

     边界：归一化线形按当前等截面箱梁梁格梁形心 z=0 解释，`e` 仅表示竖向
     局部偏心；不提供独立横桥向偏位、真实钢束单元或钢束—混凝土逐阶段协同，
     不自动判定承载力或裂缝。报告仍只消费已算结果，不重新求解、不自动给出
     承载力或裂缝合格判定，也不宣称与 Midas 逐值对拍。

152. **【阶段 2 第七十四批：2D 梁桥阶段预应力逐节点 PROFILE 与归一化曲线输入（2026-12-20）】**

     第七十三批已给 3D 梁格接入归一化曲线 JSON，但 2D 梁桥逐跨施工的阶段束
     `*STAGE_PRESTRESS` 仍只有统一 E1/E2 与单一抛物线 F，不能表达多点折线/
     自定义曲线；且内核非阶段 `*PRESTRESS PROFILE=` 只允许 `METHOD=TENDON`，
     阶段 EQUIV 没有对应的逐节点线形。本批补齐 2D 阶段等效荷载 PROFILE 主链。

     FEM-Eigen `fem_2d.cpp`：`*STAGE_PRESTRESS` 新增 `PROFILE=e0,e1,...`
     解析（向下为正，与 E1/E2/F 同号；点数=单元数+1，空值/非有限/混用拒绝）；
     `applyEquivPrestressLoads2D()` 新增 PROFILE 分支，以锚固弦方向/法向构造
     筋点，对相邻节点直线筋段施加端点力 `±Pe·u` 与节点力矩 `r×F`，中间节点
     累加；固定端按旧 EQUIV 同口径去掉弦向轴力分量，使常量 PROFILE 与旧
     `E1=E2` 逐值一致。两端 dof1 仍固定时显式拒绝，生命周期 `PRESTRESS_OFF/ON`
     仍拒绝 PROFILE；`STAGEEVOL=1` 的 ΔPe 走同一 PROFILE 分支。非阶段
     `*PRESTRESS METHOD=EQUIV PROFILE` 仍按原边界拒绝，`test_tendon_profile_2d`
     保持通过。`Model2D::Prestress.profile` 注释同步更新。

     BridgeStudio `bridge_spec.py`：`StagePrestressDef` 新增 `profile` 与
     Pydantic/`validate_model()` 校验（长度、非有限、E1/E2/F 互斥），`to_dat()`
     追加 `PROFILE=` 且默认空时逐位不变；`build_beam_bridge()` 新增
     `stage_tension_profile`，复用与 3D 相同的归一化 `PARABOLIC/POLYLINE` JSON
     （`s∈[0,1]`、e/sag 相对形心向上为正），按每跨梁节点采样并集中换算为内核
     向下为正口径；校验全跨最大偏心不超截面半高、与旧标量 e/F 互斥，生命周期+
     PROFILE 显式拒绝。`ModelDoc.DEFAULTS/FIELDS["beam_bridge"]` 新增
     `stage_tension_profile_json`（默认空，逐跨施工显示），`_bridge_param_checks()`
     给中文语法/未知键/互斥/超截面/无张拉力错误；Streamlit 参数面板与工程 JSON/
     `content_sha256` 自动接入。`psc_stage_2d` 消费 `profile` 重建 PSC 束长与
     平均力伸长量。

     验证：FEM-Eigen `test_2d` 由 196 扩至 **211/211**（常量 PROFILE=旧 E1/E2
     位移与内力、曲线 PROFILE=独立手算节点荷载、STAGEEVOL 末阶段=最终 Pe 单次
     施加、点数/E 混用/非有限/两端固定/生命周期负例、`.dat` 解析往返）；
     `test_tendon_profile_2d` 保持通过；BridgeStudio `verify_stage_tension_2d.py`
     由 60 扩至 **80/80**（归一化 PARABOLIC/POLYLINE 采样、.dat PROFILE、
     ModelDoc 控件与中文校验、PSC 束长/伸长量、真实 2D 阶段 PROFILE 与独立手算
     节点荷载位移/内力对拍）；`verify_capability_matrix.py` **427/427**（§3
     `beam_bridge` 更新为 `21/21/0`）；`verify_model_doc.py` 56/56、
     `cases/verify_workbench_ui.py` 83/83、`verify_prestress_loss_2d.py` 358/358
     保持通过。

     边界：仍为等效荷载法，不建立真实钢束单元或钢束—混凝土逐阶段协同；
     PROFILE 仅表达竖向局部偏心，生命周期与 PROFILE 暂不共存，也不自动判定
     承载力或裂缝；报告只消费已算结果，不重新求解。

153. **【阶段 2 第七十五批：三维梁端释放（静力凝聚）与 ModelSpec3D `*RELEASE`（2026-12-20）】**

     第七十五批补齐三维梁端释放，对标 Midas FRAME-RLS。此前三维模型遇到铰接
     梁端只能按固结计算；本批把释放能力接到三维 BEAM 线性主链，并与 2D
     既有释放口径保持一致。

     FEM-Eigen `fem_3d.hpp`：`Element3D.releases` 记录局部自由度 0..11；新增
     `BeamRelease3D` / `condenseBeamRelease3D()` 对 12×12 局部刚度与等效荷载
     做静力凝聚（`Kc=Kff−Kfr·Krr⁻¹·Krf`、`Fc=Ff−Kfr·Krr⁻¹·Fr`，`Krr` 奇异
     显式报错）；`validateBeamReleases3D()` 拒绝非 BEAM 与越界/重复自由度。
     `assembleModel3D()` 对带释放 BEAM 同步凝聚刚度、分布荷载/自重、温度/
     无应力曲率一致节点荷载与收缩初应变；释放造成节点转动零刚度时，仅在模型
     含释放时启用自动补零约束（节点仍承受弯矩则显式报错，无释放模型既有零
     刚度诊断逐位不变）。`beam3DLocalEndForces()` 恢复释放端位移并强制释放
     杆端力为 0；线性阶段回算收缩初应变时按同一凝聚局部荷载扣除（释放 N 时
     收缩不产生轴力）。`readModel3D()` 解析 `*RELEASE`（`<单元/区间> I|J
     <N/VY/VZ/T/MY/MZ...>`，兼容 `1/2` 与 `FX/FY/FZ/MX`；拒绝 BEAM7、非法
     端部/分量、不存在单元与奇异组合）。`fem_3d_nl.hpp` 非线性静力/非线性阶段、
     `assembleStiffness3D()` 模态/屈曲等共用入口显式拒绝释放。

     BridgeStudio `model_spec_3d.py`：新增 `Release3D(elem, end, types)` 与
     `ModelSpec3D.releases`；`to_dat()` 在 `*BOUNDARY` 后输出 `*RELEASE`，
     默认空逐位不变；Pydantic `_check_refs()` 与 `validate_model_3d()` 拒绝
     不存在单元、非 BEAM/BEAM7、重复分量与非法分量。`workbench_config.py`
     修复新增字段带来的集成回归：工作台释放表是 2D N/V/M 口径，对 3D 不再
     下发 `ReleaseDef`（避免把 `M` 当成 `MY/MZ` 或污染 `.dat`），而是明确提示
     改用 `ModelSpec3D.releases`/`Release3D` 或 `.dat`。

     验证：FEM-Eigen `test_3d` 198→**204/204**（无释放/内铰闭式位移、正交
     平面释放不影响竖向弯曲、阶段与静力一致、分布荷载凝聚、收缩初应变与 N/M
     释放端力、无释放零扭转诊断不变、BEAM7 拒绝、`.dat` 解析与非法端部/分量/
     单元/自由度）、`test_3d_nl` **124/124**（非线性静力/阶段拒绝）；
     BridgeStudio `cases/verify_beam_release.py` 7→本机 **18/18** / 无内核 exe
     CI **13/13**（2D/3D 导出与负例、真实 3D 跨中内铰闭式挠度、释放端 My=0、
     MZ 不影响 Z 向弯曲）；`verify_capability_matrix.py` **427/427**（§2 梁端
     释放行 3D 记 P）、`verify_model_doc.py` 56/56、`cases/verify_workbench_ui.py`
     83/83、`verify_stage_prestress.py` 132/132、`verify_stage_tension_3d.py`
     177/177、`verify_stage_tension_2d.py` 80/80、`verify_solver_3d.py` 72/72、
     `cases/verify_midas_feature_gap.py` 60/60、`cases/verify_midas_links.py`
     8/8、`cases/verify_temperature_gradient.py` 54/54、
     `cases/verify_staged_action_combinations.py` 32/32、
     `cases/verify_beam7_results.py` 34/34、`cases/verify_optin_reachability.py`
     155/155 保持通过。

     边界：3D 释放仅支持线性 BEAM 静力与线性阶段；BEAM7、非线性静力/阶段、
     模态/屈曲显式拒绝。当前入口为 Python API 与 `.dat`，`ModelSpec3D` 暂无
     Streamlit 释放控件。3D 释放已用闭式解与独立静力对拍，但尚未做 Midas
     `*FRAME-RLS` 本体逐值对拍，不宣称与 Midas 等价；不自动判定承载力或裂缝，
     报告仍只消费已算结果。

154. **【阶段 2 第七十六批：三维梁端释放前处理可达与 Midas 3D FRLS payload（2026-12-20）】**

     第七十五批补齐了 FEM 内核与 `ModelSpec3D`，但三维梁格参数面板尚不能填
     释放，Midas 侧 `/db/FRLS` 也仍只有 2D N/V/M 映射。本批把释放能力接到
     `grillage3d` 建造器、`ModelDoc`/Streamlit 参数面板，并补齐 3D `/db/FRLS`
     离线 payload 契约。

     `model_spec_3d.py` 新增 `parse_release_3d_spec()`：接受 `Release3D` 数组、
     dict 或 JSON 字符串，空值/空串返回空表；JSON 键严格限制为 `elem`/`end`/
     `types`，`end` 兼容 `I/J/1/2`，`types` 统一大写并仅允许 `N/VY/VZ/T/MY/MZ`，
     中文拒绝坏 JSON、未知键、空/重复/不支持分量（如旧 2D `M`）。
     `grillage_3d.build_box_grillage_3d()` 新增 `releases` 参数：默认 None 不写
     `*RELEASE`，既有 `.dat` 与 12 格黄金哈希逐位不变；非空检查梁格单元存在，
     当前与 `lane_code='JTG_D60'` 活载影响线互斥（活载自动冲击需要模态基频，
     尚未接入释放），冲突显式中文报错，不静默忽略。

     `ModelDoc.DEFAULTS/FIELDS["grillage3d"]` 新增默认空 `releases_json` 文本
     控件（Streamlit 参数面板按元数据自动显示）；`_grillage3d_release_checks()`
     在 `validate()` 建模前拦截坏 JSON/旧分量/与 JTG 车道活载冲突，建造器再统一
     复核单元存在性；`content_sha256` 与工程 JSON 自动保留该参数，默认空不改变
     `.dat`。`workbench_config.py` 原有 2D 释放表继续不向 3D 下发，提示同步指向
     三维梁格参数面板、Python API 或 `.dat`。

     `midas_links.beam_release_payload()` 由仅 2D `N/V/M` 扩展为 2D/3D 共用
     `/db/FRLS` 7 位标志 `[Fx,Fy,Fz,Mx,My,Mz,Mb]`：三维 `N/VY/VZ/T/MY/MZ`
     对应前 6 位（T/MY/MZ 为第 3/4/5 位），`Mb` 恒 0；同一单元两端/多条释放
     按位 OR 合并为一个 `ITEMS` 记录，避免后者覆盖前者；拒绝 2D/3D 混合定义。

     验证：`cases/verify_beam_release.py` 本机 18→**29/29** / 无内核 exe CI
     **13→23/23**（新增 grillage3d 建造器与 ModelDoc 的默认零污染、写段、车道
     冲突、坏 JSON、旧分量、不存在单元正负例；有 3D exe 时真跑小梁格释放，
     核对 E1J `My=0` 且节点位移相对无释放模型改变）；`cases/verify_midas_links.py`
     8→**12/12**（3D J 端 T+MY、I 端 N+VY+VZ+MZ 位序、同单元两端合并、拒绝
     2D/3D 混合）；`verify_capability_matrix.py` **427/427**（§2 更新释放行、
     §3 `grillage3d` 23/24/0）、`verify_model_doc.py` 56/56、
     `cases/verify_workbench_ui.py` 83/83、`verify_stage_tension_3d.py` 177/177
     保持通过。

     边界：本批探测 Midas Civil NX 云端 API 返回 `client does not exist`，因此
     3D `/db/FRLS` 只完成离线 payload 形状守卫，未做 Midas `*FRAME-RLS` 本体
     逐值对拍，不宣称与 Midas 等价；三维释放仍仅支持线性 BEAM 静力/阶段，
     与车道活载、模态/屈曲、非线性及 BEAM7 互斥；报告只消费已算结果，不自动
     判定承载力或裂缝。

155. **【阶段 2 第七十七批：三维释放模型显式冲击活载与 `lane_impacts` 前处理入口（2026-12-20）】**

     第七十六批把释放接入 grillage3d/ModelDoc 时，为避开模态基频自动冲击，
     将释放与 JTG 车道活载整段互斥。但实际上 `scanLane3D()` 已经走支持释放的
     `assembleModel3D()` 与 `beam3DLocalEndForces()`，只要冲击系数显式给出，
     活载内力包络与完整状态影响线本就可算；同时发现 `resolveLaneImpact3D()`
     的原通用 `catch` 会把模态失败静默变成“自动冲击不可用”，调用方随后按
     `IMPACT=1.0` 继续出包络——这对释放模型会少算冲击且不报错。本批收口这两点。

     FEM-Eigen `fem_3d.hpp`：`resolveLaneImpact3D()` 检测到成桥构型含
     `Element3D::releases` 非空时直接抛出中文错误，不再进入通用 `catch`。
     调用方只在存在 `IMPACT==1.0`（缺省即自动冲击）车道时进入该函数，因此
     释放模型使用自动冲击会在 `compute3DLiveBeamEnvelope()` 与
     `compute3DLiveBeamStateInfluences()` 两条路径显式失败；全部车道显式
     `IMPACT=1+μ`（≠1.0）时不调用模态，`scanLane3D()` 正常计算梁端内力包络与
     `--live-state-influence` 完整状态影响线，释放端对应分量为 0。位移包络
     `compute3DStageLiveEnvelope()` 按 JTG D60 不计冲击，不依赖模态基频。

     BridgeStudio `grillage_3d.py`：去掉 `releases` 与 `lane_code='JTG_D60'` 的
     一刀切互斥；释放模型未给 `lane_impacts` 或任一值为 `1.0`（内核自动冲击
     哨兵）时中文拒绝，显式 `1+μ≠1.0` 时允许并同时写出 `*LANE_3D` 与
     `*RELEASE`。`model_doc.py` 新增 `_parse_lane_impacts_text()`，在
     `FIELDS["grillage3d"]` 增加 extra 文本控件 `lane_impacts`（默认空、
     `when=lane`，不进 DEFAULTS，故 12 格默认 `.dat` 黄金哈希不变）；
     `_grillage3d_release_checks()` 先验拦截缺冲击/自动 1.0，`_param_checks_3d()`
     校验数值正有限、与车道数量一致及释放模型的 1.0 禁令。工程 JSON 与
     `content_sha256` 自动保留该参数。

     验证：FEM-Eigen `test_3d` 204→**209/209**（显式 1.25 冲击下释放模型活载
     包络/完整状态影响线可用且释放端 `My=0`，`IMPACT=1.0` 两条路径显式报错）、
     `test_3d_nl` **124/124**；BridgeStudio `cases/verify_beam_release.py`
     29→本机 **35/35** / 无 kernel exe CI 23→**28/28**（新增释放+显式冲击活载
     真跑：基准 E1J 活载 My 非零，释放后 E1J 活载 My≈0 且 E1I 非零；新增
     ModelDoc 显式冲击/1.0/数量不符正负例）；`verify_capability_matrix.py`
     **427/427**（§3 `grillage3d` 23/25/0）、`verify_model_doc.py` 56/56、
     `cases/verify_workbench_ui.py` 83/83、`verify_stage_tension_3d.py` 177/177、
     `cases/verify_grillage_multilane.py` 17/17 保持通过。

     边界：自动冲击（`IMPACT` 缺省/1.0）、模态/屈曲、非线性与 BEAM7 仍不支持
     释放；程序只校验 `lane_impacts` 为正有限且不等于 1.0，不自动查 JTG D60
     表或替用户推断 μ；Midas 云端 API 仍不可用；报告只消费已算结果，不自动
     判定承载力或裂缝。

156. **【阶段 2 第七十八批：三维释放模型模态/屈曲凝聚与自动冲击恢复（2026-12-20）】**

     第七十七批把释放模型车道活载限定为显式冲击，根因是 `assembleStiffness3D()`
     不支持释放，继而 `computeNaturalFrequencies3D()` 与屈曲入口均不可用。本批用
     同一静力凝聚变换统一刚度、一致质量与几何刚度，并把释放模态接入自动冲击；
     非线性/稳定路径/索力优化等高级共用入口保持拒绝，避免非预期放开。

     FEM-Eigen `fem_3d.hpp`：新增 `beamReleaseTransform3D()`，由 `BeamRelease3D`
     构造 12×12 变换 `C`（自由局部自由度取单位列、释放自由度按 `u_r = −Krr⁻¹Krf·u_f`
     跟随）；`assembleStiffness3D(m, dm, allowBeamReleases=false)` 默认仍拒绝释放，
     显式传 `true` 时对 `BEAM`（含 `SHEAR3D`）刚度凝聚后再坐标变换；
     `computeNaturalFrequencies3D()` / `computeBucklingResult3D()` /
     `computeBucklingFactors3D()` 使用允许释放的装配入口，带释放模型传外部切线
     `Kt` 时显式拒绝。`assembleMassMatrix3D()` 对释放梁的 Euler/Timoshenko 一致
     质量以同一 `C` 作 Guyan 凝聚 `CᵀMC`；`assembleGeometricStiffness3D()` 先按
     `Krr⁻¹Krf` 恢复释放端局部位移形成物理轴力，再作 `CᵀKgC`。释放局部自由度
     行列严格为 0，避免零刚度自由度凭空模态。`resolveLaneImpact3D()` 移除对释放
     模型的“模态不支持”拒绝：模态成功时按成桥释放基频自动求 `1+μ`，模态异常
     或未能得到有效基频均直接抛错，不再静默回退 1.0；显式 `IMPACT≠1.0` 仍覆盖。

     BridgeStudio：`grillage_3d.build_box_grillage_3d()` 解除释放模型对
     `lane_impacts` 的强制要求，留空或 1.0 自动冲击，非 1.0 显式覆盖；
     `model_doc.py` 同步更新字段说明与校验，删除释放模型的 1.0 禁令，保留数值
     正有限与车道数量校验，12 格默认 `.dat` 黄金哈希不变。

     验证：FEM-Eigen `test_3d` 209→**216/216**（新增简支梁释放模型前 3 阶频率
     对 Euler-Bernoulli 闭式与无释放参考、两端释放轴压柱屈曲对无释放铰支参考
     并逼近 `π²EI/L²`、固结柱约为铰支柱 4 倍、释放模型自动冲击包络与完整状态
     影响线可用且释放端 `My=0`、无有效模态自动冲击显式报错、默认共用刚度入口
     仍拒绝释放）；`test_3d_nl` **124/124** 保持通过。BridgeStudio
     `cases/verify_beam_release.py` 本机 **36/36** / 无 exe CI **28/28**
     （新增释放模态自动冲击真跑：`impact_factor>1`、释放端 `My≈0`、固定端仍非零，
     保留显式 1.25 冲击对拍）；`verify_capability_matrix.py` **427/427**
     （§3 `grillage3d` 仍 23/25/0）、`verify_model_doc.py` 56/56、
     `cases/verify_workbench_ui.py` 83/83、`verify_stage_tension_3d.py` 177/177、
     `cases/verify_grillage_multilane.py` 17/17 保持通过。

     边界：释放凝聚只覆盖 `BEAM` 线性模态与线性屈曲；三维非线性静力/阶段、
     稳定路径、索力优化等仍调用默认 `assembleStiffness3D()` 并拒绝释放；`BEAM7`
     不支持释放；Midas 云端 API 当前仍不可用，3D `/db/FRLS` 只完成离线 payload
     契约，未做本体逐值对拍；报告只消费已算结果，不自动判定承载力或裂缝。

157. **【阶段 2 第七十九批：2D/3D 释放模型接入命名作用组合、释放端归零审计与自动冲击回显（2026-12-20）】**

     第七十五至七十八批已让梁端释放进入静力、线性阶段、模态与自动冲击，但
     命名作用组合此前只是随模型深拷贝透传 `*RELEASE`，既未显式校验释放引用，
     也未核实释放端在永久基准、各可变作用状态与组合包络中始终为 0，自动冲击
     因子亦未进入组合审计。本批把释放模型正式纳入 2D/3D 命名作用组合契约。

     `action_combinations_2d.py` 新增 `_release_condensation_info_2d()` /
     `_audit_release_condensation_2d()`，`action_combinations_3d.py` 新增
     `_release_condensation_info_3d()` / `_audit_release_condensation_3d()`：
     校验释放单元存在且为 BEAM、端部/分量合法且不重复（2D N/My/Vz、3D
     N/Vy/Vz/T/My/Mz）；在永久分量、全部可变作用状态与控制包络上逐释放分量
     核查零值，残差超过 `max(1e-7, 1e-9×同分量全局幅值)` 直接抛领域错误，不
     允许带非零释放端内力进入组合。结果仅在释放模型存在时写
     `release_condensation`（释放端点/分量、已核查/未纳入分量、逐分量残差与
     容差、`max_residual_ratio`），无释放模型不增加字段，既有结果零污染；
     2D 预计算车辆状态只覆盖部分截面时如实把未覆盖分量列入 `unchecked_dofs`。
     3D 释放模型车道活载在组合内按内核释放模态基频自动求冲击，结果
     `release_condensation.live_lane_factors` 回显逐车道 `impact/factor`（2D
     同口径）；显式 `lane_impacts` 仍作为手动覆盖。

     `action_combination_report.py` 的作用表注与报告边界同步写清零值审计结果、
     最大残差/容差与冲击因子回显；报告仍只读已算结果，不重新求解、不自动判定
     承载力或裂缝。2D/3D 工程 JSON/CLI、Streamlit 当前模型自动注入与施工阶段
     释放基准均保留 `*RELEASE` 与审计信息；无释放模型的结果字段和 `.dat` 保持
     原口径。

     验证：`cases/verify_action_combinations_2d.py` 本机 **32/32** / 无内核 CI
     **24/24**（新增释放元数据/工程往返、非法引用/重复/非零残差拒绝，真实内铰
     释放模型永久/活载自动冲击/组合包络归零与车道因子>1）；
     `cases/verify_action_combinations_3d.py` 本机 **36/36** / 离线 **23/23**
     （新增四类作用+双车道自动冲击组合，`impact_factor=1.45`、释放端全状态与
     包络 `My=0`、固定端非零、无释放模型无 `release_condensation`）；
     `cases/verify_staged_action_combinations.py` 本机 **33/33** / 无内核 CI
     **24/24**（施工阶段 3D 释放模型最终累计 G 与成桥增量释放端归零）；
     `cases/verify_action_combination_report.py` **13/13**、
     `cases/verify_action_combination_ui.py` **22/22**（界面当前模型注入保留
     `*RELEASE`）。

     边界：释放模型仍仅支持线性静力/线性阶段 BEAM，非线性、稳定路径、索力
     优化与 BEAM7 拒绝；车辆目标预计算响应组合只登记基准释放配置，不做全梁端
     零值审计；Midas API 不可用，不宣称 3D 本体逐值对拍；报告不自动判定承载力
     或裂缝，也不重新求解。

158. **【阶段 2 第八十批：2D 阶段束 PROFILE 与预应力生命周期联动（2026-12-20）】**

     第 66–71 批已打通阶段束放张/重新激活与 `STAGEEVOL=1`，第 72–74 批已打通
     2D/3D 逐节点 `PROFILE`，但 2D 内核与 `BridgeSpec`/`build_beam_bridge` 仍对
     `PROFILE + PRESTRESS_OFF/ON` 显式拒绝，导致曲筋无法按施工阶段放张再激活。
     3D 内核原本已把 PROFILE 荷载复用进生命周期路径，本轮补齐 2D 并做全链回归。

     FEM-Eigen `fem_2d.cpp` 移除 `solveModel2DStages()` 生命周期前置校验中的
     `!ps.profile.empty()` 拒绝：`applyEquivPrestressLoads2D()` 的 PROFILE 分支
     直接用于固定束 `-Pe/+Pe` 与 `STAGEEVOL=1` 当前龄期有效力；放张阶段累计
     荷载精确抵消、保留理论龄期状态但不再追加增量，重新激活恢复当前有效力。
     2D 线性累计荷载求解与非线性正装均支持；`TENDON`、非线性下 `METHOD=AUTO`
     按 TENDON 解释、两端 `dof1` 固定与线形/非线性倒拆仍显式拒绝。3D 线性与
     非线性 `prestressProfileEquivalentLoads3D()` 生命周期路径经新增断言确认。

     BridgeStudio `bridge_spec.py` 移除 `BridgeSpec.validate_model()` 与
     `build_beam_bridge()` 对 `PROFILE + 生命周期` 的拒绝；`ModelDoc` 参数说明
     更新，`stage_tension_profile_json` 与 `stage_lifecycle_json` 可同时校验并写
     `PROFILE=` 与 `PRESTRESS_OFF/ON`。2D PSC 信息表由 `tendon_polyline_geometry()`
     按逐节点 PROFILE 重建束长：最终已放张束标「最终已放张（不评估）」且不参与
     σpe≤0.75fpk 比较，重新激活束恢复比较。

     验证：FEM-Eigen `test_2d` 211→**218/218**（新增固定/STAGEEVOL PROFILE
     生命周期放张归零、重新激活恢复、非线性正装与 `.dat` 往返），`test_3d`
     216→**223/223**（新增 3D 线性 PROFILE 生命周期与 `.dat` 往返），`test_3d_nl`
     124→**130/130**（新增 3D 非线性固定与 STAGEEVOL+PROFILE 生命周期）；
     BridgeStudio `cases/verify_stage_prestress_lifecycle.py` 本机 **111/111** /
     无内核 CI **69/69**（新增 2D/3D PROFILE 序列化与 ModelDoc 校验、2D 线性/
     非线性/STAGEEVOL 真实生命周期与 PSC 束长、3D 线性/非线性固定与
     STAGEEVOL+PROFILE 真实生命周期）。

     边界：仍为等效荷载法，不建立真实钢束单元或钢束—混凝土逐阶段协同；
     `TENDON`/非线性 `AUTO`、两端 `dof1` 固定与倒拆仍拒绝；不自动判定承载力或
     裂缝，不宣称 Midas 逐值对拍。

159. **【阶段 2 第八十一批：施工阶段徐变/收缩/阶段 DPHI 纳入命名作用组合永久基准 G（2026-12-21）】**

     第 65/71 批的阶段基准此前将阶段/模型徐变收缩一律拒绝，导致已经由 FEM-Eigen
     阶段求解器算出的徐变、收缩与阶段龄期效应不能进入命名作用组合。本批复用既有
     阶段时变求解器，将时变结果纳入永久 G，并保持可变作用为成桥弹性瞬时增量。

     `action_combinations_2d.py` 新增 `_model_age_curve_flags_2d()` /
     `_time_effect_info_2d()`：`_validate_staged_base_2d()` 接纳阶段
     `StageCreepDef` / `StageShrinkageDef`（`creep_specs` / `shrinkage_specs`）
     及模型龄期曲线 + 阶段 `TIME`，允许与 `STAGEEVOL=1`、`PRESTRESS_OFF/ON`
     叠加。非 `STAGEEVOL` 正 `TIME` 必须有模型徐变/收缩龄期曲线、有限且不倒退；
     配置龄期曲线却所有阶段 `TIME=0` 显式拒绝；同一阶段 `TIME>0` 与阶段级
     徐变/收缩互斥（内核写 `TIME` 会忽略 `*STAGE_CREEP` / `*STAGE_SHRINKAGE`）；
     模型顶层 `*CREEP` / `*SHRINKAGE` 会被 `solveModel2DStages()` 的阶段参数
     覆盖，阶段组合显式拒绝并提示改用阶段参数或模型龄期曲线。
     `_completion_base_2d()` 清除模型与阶段全部徐变/收缩字段，保证后续作用与
     追加永久分量在无时变的成桥弹性结构上瞬时增量。

     `action_combinations_3d.py` 新增 `_time_effect_info_3d()`：多阶段 `_validate_base_spec()`
     接纳 `creep_phi` / `creep_chi` / `shrinkage_ecs` 与阶段 `creep_dphi`
     （有限，`creep_phi` / `creep_chi` / `creep_dphi` 非负），允许与
     `STAGEEVOL=1`、生命周期叠加；继续拒绝非 `STAGEEVOL` 阶段 `TIME`、模型
     龄期曲线字段 `creep_phi0` / `creep_rh` / `shrinkage_ts`、`k0_creep_couple`
     与元素无应力曲率。`_completion_base_3d()` 将全部徐变/收缩/K0 参数清零
     或复位，并把阶段替换为全激活单阶段空阶段。2D/3D 阶段求解器仍只解一次，
     最终累计 `final_beam` 作为永久 G 且已含阶段时变；2D/3D 常规组合与 3D
     车辆目标响应在配置时变时写 `base_time_effects`（2D 记录模型/阶段来源与
     `stage_times`，3D 记录系数、`stage_dphis` 与 `stage_times`）。
     `action_combination_report.py` 作用表注/报告边界与 `ui_action_combinations.py`
     面板说明同步写明永久 G 含时变、增量前清除时变参数、组合侧不重演时变；
     报告仍只消费已算结果，不重新求解、不自动判定承载力或裂缝。

     验证：`cases/verify_staged_action_combinations.py` 本机 **40/40**、无内核
     CI **29/29**（新增 2D/3D 时变校验负例、顶层 `*CREEP` 与无曲线/倒退 TIME
     拒绝、2D 阶段徐变/收缩真实核跨中弯矩差 390.625、3D `creep_phi` /
     `shrinkage_ecs` / `creep_dphi` 真实六分量差 4.72e6，以及 G/增量对拍）；
     `cases/verify_action_combinations_2d.py` 本机 **32/32** / 无内核 **24/24**、
     `cases/verify_action_combinations_3d.py` 本机 **36/36** / 无内核 **23/23**、
     `cases/verify_action_combination_report.py` **14/14**、
     `cases/verify_action_combination_report_3d.py` **15/15**、
     `cases/verify_action_combination_ui.py` **22/22**、`verify_capability_matrix.py`
     **427/427**、`verify_model_doc.py` 56/56、`cases/verify_workbench_ui.py` 83/83、
     `verify_stage_tension_3d.py` 177/177、`cases/verify_stage_prestress_lifecycle.py`
     111/111、`cases/verify_midas_links.py` 12/12、`cases/verify_midas_feature_gap.py`
     60/60 保持通过。

     边界：只将阶段求解器一次算出的徐变/收缩/阶段龄期纳入永久 G，可变作用不
     重新发展徐变/收缩；3D 模型龄期曲线与非 `STAGEEVOL` 阶段 `TIME` 仍拒绝；
     模型顶层 2D `*CREEP`/`*SHRINKAGE` 在阶段组合拒绝；不含钢束—混凝土逐阶段
     协同、截面形成、规范承载力/裂缝验算或 Midas 逐值对拍，报告不自动给出合格
     判定。

160. **【阶段 2 第八十二批：3D 线性阶段龄期徐变与 JTG 收缩增量补齐并接入命名作用组合（2026-12-21）】**

     第 81 批组合已接纳 3D 静态 `creep_phi/creep_chi/shrinkage_ecs` 与阶段
     `creep_dphi`，但 FEM-Eigen 线性 `solveModel3DStages()` 尚未消费模型龄期
     曲线（`PHI0/T0/BETAH/POWER` 或 JTG `RH/H/FCM/T0`）与阶段 `TIME`，且
     JTG 收缩只记录/不按龄期增量施加；非线性 3D 阶段已有对应龄期递推。本批
     先在内核补齐线性路径，再放开 BridgeStudio 3D 多阶段组合的对应边界。

     FEM-Eigen `fem_3d.hpp`：`solveModel3DStages()` 新增 `codeCreepModel` /
     `ageCreepModel` 与逐阶段 `codeCreep`/`ageCreep`/`stageCreepDphi`；解析曲线
     按 `creepCoefficientAt3D(m,t)` 取 `φ(t)−φ(t_prev)`，JTG 曲线按各 BEAM
     的 `HTH`（或统一 `creep_h`）取逐单元 Δφ；同阶段同时写 `TIME>0` 与
     `DPHI` 时 `TIME` 优先，配置龄期曲线且 `TIME` 倒退显式报错。新增
     `shrinkBirth` / `shrinkApplied`：当 `shrinkageEcs==0` 且 `RH/FCM` 有效时，
     对 BEAM 以首次激活龄期（阶段 `TIME`，缺省 `creepT0`）为出生龄期，按
     JTG 3362 附录 C.1 的累计收缩应变之差逐阶段写入 `e.ecs`；收缩侧力进入
     `creepForce`，后续 Δφ 会对已积累的收缩应力施加徐变松弛；显式
     `*SHRINKAGE ECS=` 仍保持首次激活只施加一次。无 `PHI0`/JTG 曲线或
     `TIME=0` 时保持原静态 `PHI/ECS` 与 `DPHI` 路径。

     BridgeStudio `action_combinations_3d.py` 新增 `_model_age_curve_info_3d()`：
     校验参数有限非负、解析 `creep_phi0` 与 JTG `creep_rh/creep_fcm` 互斥、
     JTG 两参数必须同时 >0、`shrinkage_ts` 仅与 JTG 曲线同用、JTG 必须有
     `creep_h>0` 或 BEAM 实常数 `HTH>0`。`_validate_base_spec()` 多阶段接纳
     上述龄期曲线 + 阶段 `TIME`：要求全部阶段 `TIME>0`、有限且不倒退；龄期
     曲线模式下同阶段 `TIME` 与 `creep_dphi` 互斥；`k0_creep_couple` 与元素
     无应力曲率继续拒绝。`_completion_base_3d()` 已清空全部时变参数并替换为
     全激活单阶段零永久模型；`base_time_effects` 新增龄期曲线参数、
     `age_curve`、`jtg_curve` 与阶段时间审计；报告与 UI 说明同步。

     验证：FEM-Eigen `test_3d` 223→**233/233**（解析 `PHI0` 端位移
     `(1+Δφ)u1`、与逐阶段手写 `DPHI` 同值、`TIME` 优先、无 `TIME` 零污染、
     JTG `RH/FCM` 按理论厚度施加、JTG 收缩增量与徐变松弛递推、中间阶段轴力、
     龄期倒退拒绝），`test_3d_nl` **130/130** 保持通过；BridgeStudio
     `cases/verify_staged_action_combinations.py` 本机 **44/44** / 无内核 CI
     **31/31**（新增 3D 龄期曲线审计/负例与真实核：解析曲线与手写 DPHI 最大差
     `1.48e-11`、与弹性解最大差 `1.87e4`；JTG 曲线与弹性解最大差
     `5.47e6`，G/增量逐分量对拍）；`cases/verify_action_combinations_3d.py`
     本机 **36/36** / 离线 **23/23**；`cases/verify_action_combinations_2d.py`
     本机 32/32 / 无内核 24/24、组合报告 14/14 与 15/15、组合 UI 22/22、
     `verify_capability_matrix.py` **427/427**、`verify_model_doc.py` 56/56、
     `cases/verify_workbench_ui.py` 83/83、`verify_stage_tension_3d.py` 177/177、
     `cases/verify_stage_prestress_lifecycle.py` 111/111、
     `cases/verify_midas_links.py` 12/12、`cases/verify_midas_feature_gap.py`
     60/60 保持通过。顺带补齐 `cases/verify_3d_key_parity.py` 对 `FINAL`/`STAGEEVOL`/`PRESTRESS_OFF`/`PRESTRESS_ON` 四项历史键的映射（`*PRESTRESS_LOSS` 33→35 键，报告同步），3D 键同源守卫 **45/45**。

     边界：3D 命名组合仍不使用 K0 耦合、非线性 3D 阶段、索承体系、板壳、
     索张拉或阶段 CE 覆盖；可变作用不重新发展徐变/收缩；不含钢束—混凝土
     逐阶段协同、截面形成、规范承载力/裂缝验算或 Midas 逐值对拍，报告只消费
     已算结果、不自动给出合格判定。

161. **【阶段 2 第八十三批：3D 梁格施工阶段龄期徐变/收缩前处理与工作台入口（2026-12-21）】**

     第 81/82 批已让 3D 施工阶段时变进入命名作用组合，但三跨梁格建造器与
     `ModelDoc` 工作台没有静力徐变/收缩及模型龄期曲线的前处理入口；同时
     `result_3d.stage_time_effect_note()` 仍写旧口径“线性阶段不读龄期”，与
     FEM 第 82 批已实现的线性龄期曲线事实不符。本批补齐前处理闭环并修正文案。

     `grillage_3d.py` 新增 `parse_age_creep_params_3d()` 严格解析 `age_creep`
     JSON/对象：`mode=PHI0` 接受 `creep_phi0/creep_t0/creep_beta_h/creep_power`，
     `mode=JTG` 接受 `creep_rh/creep_h/creep_fcm/creep_t0/shrinkage_ts`；拒绝
     未知键、两族混用、缺必填项、布尔/非有限/负值，空值返回全零默认。
     `build_box_grillage_3d()` 新增 `creep_phi/creep_chi/shrinkage_ecs` 与
     `age_creep` 参数，写到 `ModelSpec3D` 对应字段；默认全零不写
     `*CREEP`/`*SHRINKAGE`/`TIME`，既有 `.dat` 逐位不变。启用龄期曲线要求
     `staged=True`、三阶段 `stage_times_days` 全部 >0 且不倒退，JTG 模式还需
     `creep_h>0` mm；生命周期追加阶段须在 JSON entry 提供 `time`，构建器在
     挂接生命周期后统一复核所有阶段 TIME >0、不倒退。

     `ModelDoc` 的 `grillage3d` DEFAULTS/FIELDS 新增 `creep_phi`、`creep_chi`、
     `shrinkage_ecs` 三个数值控件与 `age_creep_json` extra 文本控件（默认空、
     `when=staged`），`_build_grillage3d()` 透传建造器；`_grillage3d_creep_checks()`
     与 `_grillage3d_merge_lifecycle_times()` 提供中文先验校验（坏 JSON、缺
     厚度、缺/零/倒退 TIME、生命周期 time 冲突等）；工程 JSON 往返保留参数并
     重建逐位一致 `.dat`。`result_3d.stage_time_effect_note()` 改为线性 3D
     阶段在 `TIME>0` 时按相邻正龄期 Δφ 施加徐变松弛，`TIME=0` 明确提示不
     按曲线发展；旧断言同步修正。

     验证：新增 `cases/verify_stage_creep_3d.py` 本机 **14/14** / 无内核 CI
     **11/11**（默认零污染、PHI0/JTG JSON 正负例、建造器静态/龄期曲线、生命周期
     缺 time 拒绝、ModelDoc 控件/中文校验/工程往返、阶段说明、真实内核 PHI0
     与逐阶段手写 DPHI 最大差 `1.48e-11` 且组合 G/增量对拍、JTG 真跑改变六分量
     `5.47e6`）；`verify_model_doc.py` **56/56**、`cases/verify_workbench_ui.py`
     83/83、`verify_capability_matrix.py` **429/429**（新增 3D 龄期前处理能力行，
     `grillage3d` §3 覆盖更新为 26/29/0）、`cases/verify_optin_reachability.py`
     155/155、`cases/verify_stage_tension_3d.py` 177/177、
     `cases/verify_staged_action_combinations.py` 本机 44/44 / 无内核 31/31、
     `cases/verify_action_combinations_3d.py` 本机 36/36 / 离线 23/23 保持通过。

     边界：JTG 梁格需统一理论厚度 `creep_h>0` mm；显式 `shrinkage_ecs` 非 0
     时优先于 JTG 阶段收缩增量且只施加一次，`creep_phi` 可与龄期曲线叠加；
     仍不含 K0 耦合、非线性 3D 组合、钢束—混凝土逐阶段协同、规范承载力/裂缝
     验算或 Midas 逐值对拍，报告只消费已算结果、不自动给出合格判定。

162. **【阶段 2 第八十四批：2D 梁桥施工阶段龄期徐变/收缩前处理与工作台入口（2026-12-21）】**

     第 81 批已让 2D 阶段时变进入命名作用组合，但 `build_beam_bridge()` 仍只
     支持旧 JTG `creep_rh/fcm/t0/t_end` 参数，`ModelDoc` 的 `beam_bridge` 没有
     徐变/收缩控件，无法从工作台或工程 JSON 直接配置阶段龄期曲线。本批补齐
     2D 前处理入口，并与 3D 使用同一严格龄期参数解析。

     `bridge_spec.py::build_beam_bridge()` 新增 `age_creep`（复用
     `parse_age_creep_params_3d()` 的严格 JSON/对象模式：`PHI0` 解析曲线或
     `JTG RH/H/FCM` 曲线）与 `creep_t_end`；启用时要求 `creep_t_end > t0`、
     与旧 `creep_rh/creep_h/creep_fcm/shrinkage_ts` 互斥，并与显式非默认
     `creep_t0` 一致。非逐跨施工自动生成加载/读数两阶段；逐跨施工自动为各
     阶段写 `TIME=t0+i×7` 并在需要时追加最终读数阶段；生命周期追加阶段须在
     entry 提供正 `time`，构建器挂接后复核全部阶段 TIME>0 且不倒退。PHI0/JTG
     参数字段写回 `BridgeSpec`（JTG 未给 `creep_h` 时沿用截面外轮廓理论厚度），
     默认不写 `*CREEP_MODEL`/`TIME`，既有 `.dat` 逐位不变。

     `ModelDoc.DEFAULTS/FIELDS["beam_bridge"]` 新增 `creep_t_end` 数值控件与
     `age_creep_json` extra 文本控件（默认空），`_build_beam_bridge()` 透传；
     `_bridge_param_checks()` 提供坏 JSON、缺读数龄期、旧参数混用、生命周期
     追加阶段缺 time 等中文错误；工程 JSON 往返保留全部参数并重建逐位一致
     `.dat`。

     验证：新增 `cases/verify_stage_creep_2d.py` 本机 **11/11** / 无内核 CI
     **9/9**（默认零污染、PHI0/JTG 自动三阶段、非逐跨两阶段、旧参数混用/缺
     读数龄期/冲突 t0/生命周期缺 time 拒绝、ModelDoc 控件/校验/工程往返、真实
     2D PHI0/JTG 位移变化及 PHI0 命名组合 G/增量对拍）；
     `verify_capability_matrix.py` **431/431**（`beam_bridge` §3 更新为 22/23/0、
     新增 2D 龄期前处理能力行）、`verify_model_doc.py` 56/56、
     `cases/verify_workbench_ui.py` 83/83、`cases/verify_optin_reachability.py`
     155/155、`verify_stage_tension_2d.py` 80/80、
     `verify_prestress_loss_2d.py` 358/358、`verify_report_2d.py` 151/151、
     `cases/verify_stage_prestress_lifecycle.py` 111/111 保持通过。

     边界：2D 本批不自动生成阶段级 `StageShrinkageDef`，JTG 收缩按模型龄期
     曲线由内核计算；不含 K0 耦合、非线性 3D 组合、真实钢束协同、规范承载力/
     裂缝验算或 Midas 逐值对拍，报告只消费已算结果、不自动给出合格判定。

163. **【阶段 2 第八十五批：施工阶段温度梯度纳入命名作用组合永久基准 G（2026-12-21）】**

     FEM-Eigen 2D/3D 阶段求解器已能消费 `*STAGE_TEMP_PROFILE`（2D 累计平衡保留
     已施加温度，3D 线性阶段按阶段增量累加并固化到当时已激活的梁），但 BridgeStudio
     命名作用组合仍把阶段 `temp_profiles` 一律拒绝，导致阶段温度无法作为施工阶段
     最终累计 G 的组成部分。本批复用既有阶段求解器，不在组合层重算温度力学。

     `action_combinations_2d.py` 的 `_validate_staged_base_2d()` 接纳任意含阶段模型的
     `Stage2D.temp_profiles`，顶层温度仍拒绝；`action_combinations_3d.py` 的
     `_validate_base_spec()` 接纳 3D 多阶段 `Stage3D.temp_profiles`，3D 单阶段阶段温度
     与 2D/3D 顶层温度仍显式拒绝。2D/3D 分别新增
     `_stage_temp_profile_row_2d()`/`_temperature_effect_info_2d()` 与
     `_stage_temp_profile_row_3d()`/`_temperature_effect_info_3d()`：逐条检查
     T1/T2/A/B/H 有限、A>0、B=0 或不小于 A、选择符合法，且必须至少命中本阶段
     一个已激活 BEAM，不命中不静默跳过。结果写 `base_temperature_effects`
     （`profile_count`、`stage_count`、`stage_ids` 与每条 `profiles` 的 `stage`、
     `elements`、`resolved_element_count`、T1/T2/A/B/H）；无阶段温度时不写该字段。

     `_completion_base_2d()` 与 `_completion_base_3d()` 构造的成桥增量模型同时清除
     顶层与阶段温度；阶段模型仍只解一次，最终累计 G 已含阶段温度。命名温度作用
     `TemperatureAction2D/3D` 以及其他可变作用在清除阶段温度与时变参数后的成桥
     弹性结构上独立增量求解，组合侧不重算阶段温度。`action_combination_report.py`
     作用表注与报告边界、`ui_action_combinations.py` 面板说明同步；
     `solve_action_combinations_2d/3d()` 与 `combine_vehicle_response_actions_3d()`
     均透传 `base_temperature_effects`，工程 JSON/CLI/UI/计算书同源。

     验证：`cases/verify_staged_action_combinations.py` 本机 **52/52** / 无内核 CI
     **36/36**（2D 阶段温度真实核与无温度模型最大分量差 `9.64e6`、3D 多阶段最大差
     `3.09e6`，G/增量/闭式包络逐分量对拍；3D 释放模型释放端 My 归零、固定端非零）；
     `cases/verify_action_combinations_3d.py` **37/37**、`cases/verify_action_combinations_2d.py`
     **32/32**、`cases/verify_action_combination_report.py` **15/15**、
     `cases/verify_action_combination_report_3d.py` **16/16**、
     `cases/verify_action_combination_ui.py` **22/22**、
     `cases/verify_temperature_gradient.py` **54/54**、`verify_capability_matrix.py`
     **431/431** 保持通过。

     边界：2D 内核按累计平衡保留阶段温度、3D 线性内核按阶段增量累加，中间阶段的
     延续口径不同；若希望温度梯度作用于成桥全结构，建议挂最终全单元激活阶段或使用
     TemperatureAction。本批不改变阶段温度力学公式，不含 Midas 双折线逐值对拍、
     板壳温度场、纤维级温度自应力、钢束—混凝土协同、承载力/裂缝验算或自动合格判定，
     报告只消费已算结果。

164. **【阶段 2 第八十六批：2D 阶段支座增减进入命名作用组合永久基准 G（2026-12-21）】**

     第 85 批已让阶段温度进入命名组合永久 G，但 2D 阶段支座增减
     （`Stage2D.added_boundaries` / `removed_boundaries`，对应
     `*STAGE_BOUNDARY` / `*STAGE_UNBOUNDARY`）仍在组合校验阶段被
     一律拒绝，无法在命名作用组合中表达支架、临时支墩、落架和体系转换。FEM-Eigen
     2D 内核本已支持这两类阶段约束，本批复用内核口径，不改力学公式。

     `action_combinations_2d.py` 新增 `_boundary_dofs_2d()` /
     `_dofs_to_text_2d()` / `_base_boundary_dofs_2d()` /
     `_final_boundaries_2d()`；`_validate_staged_base_2d()` 接纳阶段增减约束，
     逐阶段校核：节点存在、DOF 为 1~3、同阶段无重复、解除项必须存在于基础
     `*BOUNDARY`、新增项不得与未解除的基础约束重复、基础同 node/dof 可在同阶段先
     解除再新增。按内核“每阶段从基础边界重新开始，只应用本阶段
     removed/added”的阶段局部语义，结果写 `base_stage_boundary_changes` 审计
     （stage_ids、changes、final_stage、final_removed、final_added、
     base_boundary_dof_count、final_boundary_dof_count）。

     阶段模型仍只解一次，最终累计 `final_beam` 作为永久 G，已含全部阶段支座
     变换与新增约束 VALUE（包括施工阶段强制位移）。`_completion_base_2d()` 在
     最终阶段有增减约束时只把最终阶段的增减应用到基础约束（前序阶段新增的
     临时支座是阶段局部，不累计带入），并将最终约束值归零；可变作用与追加永久
     分量在最终约束构型的成桥弹性结构上增量求解，运营沉降仍由
     `SettlementAction2D` 叠加。结果 JSON/CLI/计算书透传
     `base_stage_boundary_changes`，`action_combination_report.py` 作用表注与
     报告边界、`ui_action_combinations.py` 面板说明同步写明“G 已含阶段支座
     增减、成桥增量沿用最终约束且约束值归零、组合侧不重演阶段支座变换”。
     3D `Stage3D` 无阶段支座变换字段，本批不改 3D 内核或组合边界。

     验证：`cases/verify_staged_action_combinations.py` 本机 **55/55** / 无内核 CI
     **38/38**（新增 2D 非法支座增减负例、审计与最终约束替身检查、真实 2D 阶段支座
     增减：G 与无变换模型最大分量差 `1.36e7`，成桥增量误用原基础约束与最终
     约束解最大差 `1.49e3`，G/增量/包络逐分量对拍）；
     `cases/verify_action_combinations_2d.py` **32/32**、
     `cases/verify_action_combination_report.py` **16/16**、
     `cases/verify_action_combination_ui.py` **22/22**、
     `verify_capability_matrix.py` **431/431** 保持通过。

     边界：2D 阶段新增支座仅本阶段有效；落架阶段解除临时支墩应把临时支墩写入
     基础 boundaries，再在落架阶段用 removed_boundaries 解除；最终阶段新增约束
     VALUE 只计入永久 G，成桥增量中约束值归零；不含 3D 阶段支座增减、非线性、
     钢束—混凝土协同、承载力/裂缝验算或 Midas 逐值对拍，报告只消费已算结果、
     不自动给出合格判定。

165. **【阶段 2 第八十七批：3D 阶段支座增减进入正装求解与命名作用组合永久基准 G（2026-12-21）】**

     第 86 批已让 2D 阶段支座增减进入命名作用组合永久 G，但 3D 阶段支座
     增减（`Stage3D.added_boundaries` / `removed_boundaries`，对应
     `*STAGE_BOUNDARY` / `*STAGE_UNBOUNDARY`）尚未实现：FEM-Eigen 3D 求解器
     没有阶段局部约束集合，BridgeStudio `Stage3D`、`.dat` 导出与命名组合
     校验也均无此入口。本批补齐 3D 阶段支座增减的完整链路，覆盖支架、临时
     支墩、落架与体系转换。

     FEM-Eigen：`fem_3d.hpp` 的 `Stage3D` 新增 `addedConstraints` /
     `removedConstraints`，新增 `stageConstraints3D()` 从基础约束移除本阶段
     解除项并追加本阶段新增项；`solveModel3DStages()` 每阶段使用本阶段局部
     约束，`finalStageModel3D()` 使用最终阶段约束且约束值归零。`readModel3D()`
     解析 `*STAGE_BOUNDARY <阶段> NODE=<节点> DOF=<单值或 a-b> [VALUE=<强制位移>]`
     与 `*STAGE_UNBOUNDARY <阶段> NODE=<节点> DOF=<单值或 a-b>`，读入后校验
     节点存在、DOF 范围（BEAM7 1~7，其余 1~6）、同阶段无重复、解除项须命中
     基础 `*BOUNDARY`、新增项不得与未解除的基础约束冲突，同阶段允许先解除
     再新增。`fem_3d_nl.hpp` 非线性正装同样改用 `stageConstraints3D()`；
     线性/非线性 3D 倒拆显式拒绝阶段支座增减。`test_3d.cpp` 新增
     `test3DStageBoundaryChanges()` 9 项，`test_3d_nl.cpp` 新增
     `testNonlinearStageBoundary()` 2 项。

     BridgeStudio：`model_spec_3d.py` 新增 `StageBoundary3D` 与
     `Stage3D.added_boundaries/removed_boundaries`，Pydantic 与
     `validate_model_3d()` 双通道校验；`to_dat()` 输出 `*STAGE_BOUNDARY` /
     `*STAGE_UNBOUNDARY`（仅非零 VALUE 写 VALUE=），默认空表不输出、既有
     `.dat` 逐位不变。`action_combinations_3d.py` 新增 `_boundary_dofs_3d()` /
     `_base_boundary_dofs_3d()` / `_final_boundaries_3d()`；`_validate_base_spec()`
     对 3D 单阶段继续拒绝阶段支座增减，多阶段接纳并按内核阶段局部语义校验，
     写 `base_stage_boundary_changes` 审计（stage_ids、changes、final_stage、
     final_removed、final_added、base_boundary_dof_count、
     final_boundary_dof_count）；`_completion_base_3d()` 仅把最终阶段增减应用
     到基础约束并归零约束值，前序阶段临时支座不累计带入成桥增量模型。
     `action_combination_report.py` 与 `ui_action_combinations.py` 说明同步，
     `cases/verify_3d_key_parity.py` 映射新段，键位守卫 45/45。

     验证：FEM-Eigen `test_3d` **242/242**、`test_3d_nl` **132/132**；
     BridgeStudio `cases/verify_staged_action_combinations.py` 本机 **58/58** /
     无内核 CI **40/40**（新增 3D 非法支座增减负例、审计与最终约束替身检查、
     真实 3D 阶段支座增减：G 与无变换模型最大分量差约 `3.55e6`，G/增量/包络
     逐分量对拍）；`cases/verify_action_combinations_3d.py` **37/37**、
     `cases/verify_action_combination_report_3d.py` **16/16**、
     `cases/verify_action_combination_report.py` **16/16**、
     `cases/verify_action_combination_ui.py` **22/22**、
     `cases/verify_3d_key_parity.py` **45/45**、`verify_grillage_3d.py` **13/13**、
     `verify_model_doc.py` **56/56**、`cases/verify_3d_contract_gaps.py` **50/50**、
     `verify_capability_matrix.py` **431/431**、`cases/verify_midas_feature_gap.py`
     **60/60**。

     边界：3D 阶段新增支座仅本阶段有效；落架阶段解除临时支墩应把临时支墩
     写入基础 boundaries，再在落架阶段用 removed_boundaries 解除；最终阶段
     新增约束 VALUE 只计入永久 G，成桥增量中约束值归零；3D 单阶段阶段支座
     增减/阶段温度与顶层温度仍拒绝；3D 倒拆不含阶段支座变换；不含 Midas 逐值
     对拍、钢束—混凝土协同、承载力/裂缝验算或自动合格判定，报告只消费已算结果。

166. **【阶段 2 第八十八批：3D 施工阶段卸荷进入正装/倒拆/屈曲与命名作用组合审计（2026-12-21）】**

     第 87 批补齐 3D 阶段支座增减后，3D 施工阶段仍只有 `*STAGE_LOAD` 逐阶段施加，
     不能撤除此前的临时节点荷载（施工临时堆载、张拉设备反力等）；2D 内核早已支持
     `*STAGE_UNLOAD`，但 3D 内核无对应字段与解析，BridgeStudio `Stage3D` 与命名组合
     校验也无该入口。本批打通 3D 阶段卸荷完整链路，并让 3D 线性/非线性正装、正装-
     倒拆与屈曲参考荷载共享同一阶段荷载历史。

     FEM-Eigen：`fem_3d.hpp::Model3D::Stage3D` 新增 `unloadNodeDofs`；`readModel3D()`
     解析 `*STAGE_UNLOAD <阶段号> NODE=<节点> DOF=<单值或 a-b>`，预检阶段/节点存在、
     DOF 上限（BEAM7 节点 1~7，其余 1~6）与同阶段无重复；`ELEM=` 显式拒绝（3D 阶段
     求解不消费 `*ELEMENT_LOAD`）。线性 `solveModel3DStages()` 在不含卸荷的模型上保持
     原 `mc.loads = st.loads` 路径逐位不变；含卸荷时按 `(node,dof)` 维护累计阶段节点
     荷载，在本阶段叠加“被卸除累计值的相反数”再加入本阶段 `loads`，张力迭代轮次改用
     `mc.loads` 以免丢掉卸载增量。非线性 `solveModel3DStagesNonlinear()` 在累计
     `loadSum` 中先 erase 再累加本阶段荷载；`buildStageCumulative3D()` 的 `loadsAfter`
     快照同步扣除卸荷，使 3D 线性/非线性倒拆无需特判即可复现各阶段累计荷载；
     `finalStageBucklingModel3D()` 的屈曲参考荷载同步扣除卸荷。`test_3d.cpp` 新增
     `test3DStageUnload()` 7 项（解析、线性卸载抵消、倒拆、屈曲参考荷载、同阶段卸荷
     再加载、ELEM/越界/DOF7 拒绝、重复与坏阶段拒绝），`test_3d_nl.cpp` 新增
     `testNonlinearStageUnload()` 2 项。

     BridgeStudio：`model_spec_3d.py` 新增 `StageUnload3D(node, dofs)` 与
     `Stage3D.unloads`，Pydantic 与 `validate_model_3d()` 双通道校验节点/DOF/重复项，
     `to_dat()` 输出 `*STAGE_UNLOAD`（默认空表不写、既有 `.dat` 逐位不变）。
     `action_combinations_3d.py` 对 3D 单阶段继续拒绝阶段卸荷；多阶段接纳并校验
     `st.unloads`，按阶段顺序模拟累计节点荷载，记录 `base_stage_unloads` 审计
     （enabled、stage_count、stage_ids、changes[stage/unloads/cleared]、
     total_unloaded_dofs、total_cleared_loads、final_nodal_load_dof_count）。阶段模型
     仍只解一次，最终累计 G 已含卸荷效应；`_completion_base_3d()` 成桥增量模型为
     全激活单阶段零荷载，组合侧不重演阶段卸荷。结果 JSON/CLI/3D 车辆目标响应透传
     `base_stage_unloads`；`action_combination_report.py` 作用表注/边界与
     `ui_action_combinations.py` 说明同步写明“G 已含阶段卸荷、组合侧不重演阶段卸荷”。
     `cases/verify_3d_key_parity.py` 映射 `STAGE_UNLOAD.NODE/DOF` 并登记 `ELEM=` 显式拒绝。

     验证：FEM-Eigen `test_3d` **249/249**、`test_3d_nl` **134/134**；BridgeStudio
     `cases/verify_staged_action_combinations.py` 本机 **61/61** / 无内核 CI **42/42**
     （新增 3D 卸荷离线和替身检查、真实 3D 卸荷对照：保留阶段 1 临时荷载的模型与卸荷
     模型成桥内力最大差 `5e4`，卸荷模型末态内力残差 `<1e-6`，G/增量/包络逐分量对拍）；
     `cases/verify_action_combinations_3d.py` **37/37**、`cases/verify_action_combination_report.py`
     **16/16**、`cases/verify_action_combination_report_3d.py` **16/16**、
     `cases/verify_action_combination_ui.py` **22/22**、`cases/verify_3d_key_parity.py` **45/45**、
     `verify_capability_matrix.py` **431/431**、`cases/verify_midas_feature_gap.py` **60/60** 等通过。

     边界：`*STAGE_UNLOAD` 只卸除累计阶段节点荷载，不卸除阶段预应力等效荷载或支座约束；
     3D 阶段求解不支持 `*ELEMENT_LOAD`，`ELEM=` 与 `*STAGE_UNLOAD` 的单元卸荷显式拒绝；
     3D 单阶段一次成桥基准不支持阶段卸荷；3D 阶段卸荷不涉及非线性命名组合、索承/板壳、
     承载力/裂缝自动判定或 Midas 逐值对拍，报告只消费已算结果。

167. **【阶段 2 第八十九批：2D/3D 阶段卸荷前处理、ModelDoc 与工作台入口（2026-12-21）】**

     第 88 批补齐 3D `*STAGE_UNLOAD` 内核与命名组合审计，并把 `StageUnload3D`
     接到 `ModelSpec3D`；但 2D/3D 建造器与 `ModelDoc`/Streamlit 仍没有阶段卸荷
     输入入口，用户只能手写 `.dat` 或直接改 `Stage2D/Stage3D`。本批补齐前处理与
     工作台可达性，覆盖临时堆载卸除、张拉设备反力卸载等常见施工场景。

     `bridge_spec.py`：新增 `_parse_unload_dofs_2d()` 与 `parse_stage_unloads_2d()`，
     严格解析 JSON 字符串/列表，条目只允许 `{"stage", "elems"}` 或
     `{"stage", "node", "dofs"}` 二选一；stage/node 为正整数，elems 非空不重复，
     dofs 仅 1~3（支持单值/`a-b`/逗号列表并规范化），同阶段重复节点自由度或单元
     卸荷中文拒绝。`build_beam_bridge()` 新增 `stage_unloads` 参数，在逐跨施工、二期、
     龄期两阶段与生命周期追加阶段全部确定后挂接 `StageUnloadDef`，要求至少两个
     阶段并校验阶段/节点/单元存在。

     `model_spec_3d.py`：新增 `_parse_unload_dofs_3d()` 与 `parse_stage_unloads_3d()`，
     条目严格为 `{"stage", "node", "dofs"}`（dofs 单值/`a-b`/`[a,b]`，1<=a<=b<=7），
     `elems` 显式拒绝（3D 阶段求解不支持 `*ELEMENT_LOAD`）。`grillage_3d.py` 的
     `build_box_grillage_3d()` 新增 `stage_unloads`，在三阶段/生命周期追加阶段确定后
     挂接 `StageUnload3D`，要求 `staged=True` 且至少两个阶段，校验阶段/节点存在、
     普通 BEAM 节点 DOF 上限 6 与重复卸荷。

     `model_doc.py`：`FIELDS["beam_bridge"]` 与 `FIELDS["grillage3d"]` 新增
     `stage_unloads_json` 文本控件（`default=""`，extra 不进 DEFAULTS，默认 `.dat`
     与 12 格默认哈希不变）；`_build_beam_bridge()` / `_build_grillage3d()` 原样传
     `stage_unloads`。新增 `_grillage3d_unload_checks()` 并在 `validate()` 调用，
     `_bridge_param_checks()` 增加 2D 阶段卸荷校验：坏 JSON、非法字段、未开逐跨
     施工/无阶段、越界阶段、DOF7 等均给中文先验提示；工程 JSON 往返保留控件值并
     重建逐位一致 `.dat`。

     验证：新增 `cases/verify_stage_unload.py` 本机 **20/20** / 无内核 CI **18/18**（2D/3D 解析正负例、默认零
     污染、2D/3D 建造器与生命周期追加阶段、ModelDoc 控件/校验/JSON 往返；本机真实
     2D 阶段卸荷与直接删载模型对拍 `diff=2.81e4`、`err=0`，真实 3D 阶段卸荷与显式
     反向卸载节点荷载模型对拍 `diff=1.65e4`、`err=0`，无内核时自动 SKIP）；
     `verify_capability_matrix.py` **431/431**（`beam_bridge` §3 覆盖 22/24/0、
     `grillage3d` 26/30/0）、`verify_model_doc.py` **56/56**、
     `cases/verify_workbench_ui.py` **83/83**、`cases/verify_optin_reachability.py`
     **155/155**、`verify_grillage_3d.py` **13/13**、
     `cases/verify_staged_action_combinations.py` **61/61**、
     `cases/verify_stage_creep_3d.py` **14/14**、
     `cases/verify_stage_creep_2d.py` **11/11**、
     `cases/verify_action_combinations_2d.py` **32/32**、
     `cases/verify_action_combinations_3d.py` **37/37** 保持通过。

     边界：2D `elems` 卸荷只作用于累计阶段均布荷载，2D/3D 节点自由度卸荷只作用于
     累计阶段节点荷载，不卸除阶段预应力等效荷载或支座约束；3D 阶段求解仍不支持
     `*ELEMENT_LOAD`，`elems` 显式拒绝；3D 单阶段组合仍拒绝阶段卸荷；不含非线性
     命名组合、索承/板壳、承载力/裂缝自动判定或 Midas 逐值对拍，报告只消费已算结果。

168. **【阶段 2 第九十批：2D 阶段卸荷纳入命名作用组合校验、审计与计算书（2026-12-21）】**

     第 89 批已把 2D `Stage2D.unloads` 接入建造器与 ModelDoc/工作台，但命名作用
     组合层只对 3D 阶段卸荷写 `base_stage_unloads` 审计，2D 阶段卸荷没有逐阶段
     校验/清载荷审计，报告表注也只识别 3D 的 NODE/DOF 格式。本批补齐 2D 阶段
     卸荷在命名组合中的校验、审计、报告与 UI 同源，使 2D/3D 口径一致。

     `action_combinations_2d.py`：`_validate_staged_base_2d()` 对 2D 单阶段基准
     含 `unloads` 显式拒绝；多阶段逐条校验 `StageUnloadDef`：只允许 `elems` 或
     `node+dofs` 二选一，节点/单元必须存在、DOF 1~3、同阶段不得重复卸荷单元或
     节点自由度。按 2D 内核“每阶段先按 node/dof 移除累计节点荷载、按 elems 移除
     累计单元均布荷载，再加入本阶段 loads/elem_loads”的累计口径模拟，写
     `base_stage_unloads` 审计（enabled、stage_count、stage_ids、changes[
     stage/unloads/cleared]、total_unloaded_dofs、total_unloaded_elems、
     total_cleared_nodal_loads、total_cleared_elem_loads、
     final_nodal_load_dof_count、final_elem_load_count），其中 cleared 记录实际
     清掉的累计节点荷载值与单元荷载条数。阶段模型仍只解一次，最终累计 G 已含
     卸荷效应；`_completion_base_2d()` 成桥增量模型无阶段、无阶段荷载，组合侧
     不重演阶段卸荷。`solve_action_combinations_2d()` 结果 JSON 透传该审计。

     `action_combination_report.py` / `ui_action_combinations.py`：作用表注的
     阶段卸荷块同时识别 `{"elems":[...]}` 与 `{"node":...,"dof":...}`，输出
     `单元 1,2` 与 `N5/DOF2` 标签；2D/3D schema 边界与 UI 说明同步写明 2D/3D
     多阶段阶段卸荷计入 G、2D/3D 单阶段阶段卸荷拒绝、组合侧不重演阶段卸荷。

     验证：`cases/verify_staged_action_combinations.py` 本机 **63/63** / 无内核
     CI **43/43**（新增 2D 卸荷离线和非法输入检查：elems/node-dofs 清载荷审计、
     `*STAGE_UNLOAD` 输出、单阶段/坏节点/坏单元/混写/重复拒绝；真实 2D 阶段卸荷
     与直接删载模型成桥 G 逐分量对拍 `diff=2.81e4`，最终单元荷载条数 2、节点
     累计归零，表注含施工阶段卸荷/卸除 单元 1,2/组合侧不重演阶段卸荷；3D 卸荷
     回归保持）；`cases/verify_action_combination_report.py` **17/17**（新增 2D
     单元/节点卸荷表注与报告边界检查）、`cases/verify_action_combinations_2d.py`
     **32/32**、`cases/verify_action_combinations_3d.py` **37/37**、
     `cases/verify_action_combination_report_3d.py` **16/16**、
     `cases/verify_action_combination_ui.py` **22/22**、
     `verify_capability_matrix.py` **431/431**、
     `cases/verify_midas_feature_gap.py` **60/60** 保持通过。

     边界：2D 卸荷只作用于累计阶段节点荷载/单元均布荷载，不卸除阶段预应力等效
     荷载或支座约束；2D/3D 单阶段阶段卸荷拒绝；3D 阶段仅支持 NODE/DOF 且不支持
     `*ELEMENT_LOAD`；不含非线性命名组合、索承/板壳、承载力/裂缝自动判定或
     Midas 逐值对拍，报告只消费已算结果。

169. **【阶段 2 第九十一批：FEM-Eigen 3D 线性阶段单元分布荷载与按单元卸荷内核（2026-12-21）】**

     G17 差距表长期登记「3D 阶段求解器硬拒顶层 *ELEMENT_LOAD，当前由 mct_load_transfer
     前处理折算为节点荷载」。本批在 FEM-Eigen 内核原生补齐 **3D 线性施工阶段单元
     分布荷载** `*STAGE_ELEMENT_LOAD` 与按单元卸荷 `*STAGE_UNLOAD ELEM=`，不改变
     顶层 `*ELEMENT_LOAD`/`*GRAVITY`/`*SELF_WEIGHT` 含阶段仍拒绝的边界，也不改
     非阶段静力摘要输出。

     `fem_3d.hpp`：`Model3D::Stage3D` 新增 `elemLoads`（复用 `Model3D::ElemLoad3D`，
     解析期展开为逐单元 `e1=e2`）与 `unloadElems`；`readModel3D()` 解析
     `*STAGE_ELEMENT_LOAD <阶段号> ELEM=<单元/区间/列表> DIR=<GX/GY/GZ/LX/LY/LZ> Q1= Q2=`
     （阶段存在、字段齐全、Q1/Q2 有限、方向合法），并扩展 `*STAGE_UNLOAD` 支持
     `ELEM=`（与 `NODE=/DOF=` 互斥、非空）。读入后校验单元存在、同阶段不重复卸荷、
     分布荷载仅允许 BEAM/TRUSS/CABLE（BEAM7 与离散单元拒绝）。

     求解语义：线性 `solveModel3DStages()` 维护每单元累计阶段分布荷载，每阶段先按
     `unloadElems` 追加被卸除累计荷载的相反数，再加入本阶段 `elemLoads`（同阶段先卸
     后加），并要求引用单元在本阶段已激活；随后将这些增量 `ElemLoad3D` 交给既有静态
     装配 `elementEquivalentLoad3D` / `distributedLoadEquivalent3D` 转一致节点荷载
     （BEAM 端部释放沿用 `condenseBeamRelease3D`）。`StageCumulative3D` 新增
     `elemLoadsAfter` 快照，`buildStageCumulative3D()` / `stageModelAt3D()` 使线性倒拆
     按各阶段末累计分布荷载复现；`finalStageBucklingModel3D()` 的参考荷载同步累计并
     扣除卸荷。非线性 `solveModel3DStagesNonlinear()` 与
     `solveModel3DStagesBackwardNonlinear()` 对 `*STAGE_ELEMENT_LOAD` /
     `*STAGE_UNLOAD ELEM=` 显式拒绝（提示改线性阶段或折算为阶段节点荷载），不静默
     少算。

     验证：FEM-Eigen `test_3d` **257/257**（新增 8 项：解析、阶段分布荷载与直接静力/
     悬臂闭式解 `-qL⁴/(8EI)`、按单元卸荷末态位移/成桥内力回零、线性倒拆快照、屈曲
     参考荷载、同阶段先卸后加、`STAGE_ELEMENT_LOAD` 坏阶段/坏单元/坏方向/缺字段/
     非有限值拒绝、`STAGE_UNLOAD ELEM=` 混写/重复/不存在单元拒绝）；`test_3d_nl`
     **136/136**（新增 2 项：非线性正装与非线性倒拆显式拒绝阶段分布荷载）。
     BridgeStudio `cases/verify_3d_key_parity.py` 已登记 `STAGE_ELEMENT_LOAD` 的
     `ELEM/DIR/Q1/Q2` 与 `STAGE_UNLOAD.ELEM` 新语义，**45/45** 通过；
     `cases/midas_feature_gap.md` G17 与 `README.md` 同步记录内核原生状态与后续入口边界。

     边界：BridgeStudio `model_spec_3d.Stage3D` / `grillage_3d` 建造器 / `ModelDoc`
     工作台 / 命名作用组合审计尚未接入阶段分布荷载与 ELEM 卸荷，本批保持默认 `.dat`
     与既有前处理行为不变，下一批再补前处理与组合闭环；顶层 `*ELEMENT_LOAD` /
     `*GRAVITY` / `*SELF_WEIGHT` 在含阶段模型中仍拒绝；非线性阶段分布荷载不做，报告
     只消费已算结果，不自动判定承载力或裂缝。

170. **【阶段 2 第九十二批：3D 线性阶段单元分布荷载与 ELEM 卸荷接入 BridgeStudio 前处理/工作台/命名组合（2026-12-21）】**

     第 91 批已在 FEM-Eigen 内核补齐 3D 线性阶段 `*STAGE_ELEMENT_LOAD` 与
     `*STAGE_UNLOAD ELEM=`；本批把该能力接入 BridgeStudio `ModelSpec3D`、
     `grillage_3d` 建造器、`ModelDoc`/Streamlit 工作台、3D 多阶段命名作用组合
     审计、计算书表注与 UI，形成前处理—求解—报告闭环。

     `model_spec_3d.py`：新增 `StageElemLoad3D(elems, dir, q1, q2)`（dir 大写校验，
     仅 GX/GY/GZ/LX/LY/LZ；elems 非空不重复；Q1/Q2 有限）与 `Stage3D.elem_loads`；
     `StageUnload3D` 扩展为 `node/dofs` 或 `elems` 二选一（旧 node/dofs 构造与默认
     dofs=(3,3) 兼容）。`ModelSpec3D._check_refs` 与 `validate_model_3d()` 双通道校验
     单元存在、BEAM/TRUSS/CABLE 类型、本阶段已激活、卸荷单元不重复；`to_dat()` 输出
     `*STAGE_ELEMENT_LOAD` 与 `*STAGE_UNLOAD ELEM=`（默认空表不写，既有 `.dat` 逐位
     不变）。新增 `parse_stage_elem_loads_3d()` 并扩展 `parse_stage_unloads_3d()` 支持
     `{"stage":2,"elems":[...]}`。

     `grillage_3d.py` / `model_doc.py`：`build_box_grillage_3d()` 新增
     `stage_elem_loads`、`stage_unloads` 支持 `elems`，在阶段序列（含生命周期追加
     阶段）确定后计算每阶段激活集合，校验单元存在且已激活、同阶段重复卸荷；
     `ModelDoc` 的 `grillage3d` FIELDS 新增 `stage_elem_loads_json` 并更新
     `stage_unloads_json` 说明，新增 `_grillage3d_elem_load_checks()`、更新
     `_grillage3d_unload_checks()` 支持 elems，`_build_grillage3d()` 同源传参；工程
     JSON 往返保留并重建逐位一致 `.dat`，默认不写 `*STAGE_ELEMENT_LOAD`/`ELEM=`。

     `action_combinations_3d.py`：3D 单阶段继续拒绝阶段单元分布荷载与阶段卸荷；
     多阶段逐条校验 `st.elem_loads`（单元存在/类型/方向/有限强度/本阶段已激活）与
     `StageUnload3D.elems`（存在/已激活/无重复），按先卸后加模拟累计单元分布荷载。
     新增 `base_stage_elem_loads` 审计（enabled、stage_count、stage_ids、changes[
     stage/loads]、load_entry_count、element_load_count、final_element_load_count）；
     `base_stage_unloads` 扩展 total_unloaded_elems、total_cleared_elem_loads、
     final_elem_load_count（节点字段保持兼容）。结果 JSON/CLI/3D 车辆响应透传两个
     审计；`action_combination_report.py` 作用表注/边界与 `ui_action_combinations.py`
     说明同步支持阶段单元分布荷载与 ELEM 卸荷，组合侧不重演阶段荷载。

     验证：新增 `cases/verify_stage_elem_load.py` 本机 **10/10** / 无内核 CI **9/9**
     （解析正负例、建造器默认零污染/阶段/生命周期/激活校验、ModelDoc 控件/校验/工程
     JSON 往返、真实 3D 内核消费 `*STAGE_ELEMENT_LOAD` 改变成桥六分量 `diff=1e4`）；
     `cases/verify_stage_unload.py` **20/20** / 无内核 **18/18**（3D ELEM 卸荷入口、
     重复/未激活/不存在单元拒绝）；`cases/verify_staged_action_combinations.py` 本机
     **65/65** / 无内核 **44/44**（新增 3D 阶段分布荷载/ELEM 卸荷离线审计与真实内核
     G/审计/报告对拍）；`cases/verify_action_combination_report.py` **18/18**（新增
     阶段单元分布荷载表注与报告边界检查）、3D 组合 37/37、组合 UI 22/22、
     `cases/verify_3d_key_parity.py` **45/45**、能力矩阵 **431/431**、Midas 差距表
     **60/60** 通过。

     边界：3D 阶段单元分布荷载仅线性阶段内核支持（非线性正装/倒拆显式拒绝），
     梁格建造器仅普通 BEAM 单元且须本阶段已激活；不卸除阶段预应力或支座约束；
     顶层 `*ELEMENT_LOAD`/`*GRAVITY`/`*SELF_WEIGHT` 在含阶段模型仍拒绝；不含非线性
     命名组合、索承/板壳、承载力/裂缝自动判定或 Midas 逐值对拍，报告只消费已算结果。

171. **【阶段 2 第九十三批：2D/3D 施工阶段节点荷载与 2D 阶段单元分布荷载审计闭环（2026-12-21）】**

     第 90/92 批已把阶段卸荷与 3D 阶段单元分布荷载纳入命名组合审计，但 2D 阶段
     节点荷载/单元分布荷载本身尚无逐阶段记录，2D 也缺少与 3D 对等的
     `base_stage_elem_loads` 审计；3D 阶段节点荷载同样未单独登记。本批补齐阶段
     荷载的校验、审计、结果透传与报告/UI 展示，不改变既有求解与 `.dat`。

     `action_combinations_2d.py`：`_validate_staged_base_2d()` 对每阶段 `Stage2D.loads`
     校验节点存在、DOF 1~3、VALUE 有限；对 `Stage2D.elem_loads` 校验 elems 非空/
     存在、方向 GX/GY/LX/LY、Q1/Q2 有限。按先卸后加累计口径新增 `base_stage_loads`
     （stage_ids、changes[stage/loads]、load_entry_count、
     final_nodal_load_dof_count）与 `base_stage_elem_loads`（stage_ids、changes[
     stage/loads]、load_entry_count、element_load_count、
     final_element_load_count）审计；`base_stage_unloads` 的最终计数同步基于累计状态。
     `solve_action_combinations_2d()` 结果 JSON 透传两个审计。

     `action_combinations_3d.py`：`_validate_base_spec()` 对多阶段 `Stage3D.loads` 校验
     节点存在、DOF 上限（BEAM7 7，其余 6）、VALUE 有限，写 `base_stage_loads` 审计
     （stage_ids、changes[loads]、load_entry_count、final_nodal_load_dof_count）；
     与既有 `base_stage_elem_loads` / `base_stage_unloads` 一起透传到 3D 组合与车辆
     目标响应结果。

     `action_combination_report.py` / `ui_action_combinations.py`：作用表注/边界新增
     阶段节点荷载块（`N3/DOF2=-1000` 等标签）与 2D 阶段单元分布荷载块（`单元 1,2`），
     与 3D 阶段单元分布荷载块共享“G 已含阶段荷载、组合侧不重演阶段荷载”文案；
     2D/3D schema 边界与 UI 说明同步。

     验证：`cases/verify_staged_action_combinations.py` 本机 **66/66** / 无内核 CI
     **45/45**（新增 2D 阶段节点/单元分布荷载审计与方向非法负例、3D 阶段节点荷载
     审计断言；真实 2D/3D 卸荷与 3D 分布荷载回归保持）；
     `cases/verify_action_combination_report.py` **19/19**（新增阶段节点荷载表注与
     报告边界检查）；`cases/verify_action_combinations_2d.py` **32/32**、
     `cases/verify_action_combinations_3d.py` **37/37**、
     `cases/verify_action_combination_report_3d.py` **16/16**、
     `cases/verify_action_combination_ui.py` **22/22**、
     `verify_capability_matrix.py` **431/431**、`cases/verify_midas_feature_gap.py`
     **60/60** 保持通过。

     边界：本批只补前处理校验、命名组合审计与报告/UI 展示，不重新求解、不改变
     2D/3D 阶段求解或既有 `.dat`/数值；2D 阶段分布荷载方向仅 GX/GY/LX/LY；不含
     非线性命名组合、索承/板壳、承载力/裂缝自动判定或 Midas 逐值对拍，报告只消费
     已算结果。

172. **【阶段 2 第九十四批：3D 线性施工阶段重力/自重原生化、倒拆/屈曲同步与杆端内力修复（2026-12-21）】**

     G17 差距表登记的“阶段自重/顶层荷载另立”中，3D 线性阶段自重/重力本批闭环到
     前处理—求解—倒拆/屈曲—命名组合审计—报告/UI；同时修复第 91 批引入的阶段
     单元分布荷载成桥/阶段杆端内力漏扣固端力缺陷。

     FEM-Eigen `fem_3d.hpp`：`Model3D::Stage3D` 新增 `hasGravity`/`gravity`/`selfWeights`，
     `Model3D` 新增内部 `GravityLoad3D` 与 `gravityLoads`；`readModel3D()` 解析
     `*STAGE_GRAVITY <阶段号> GX= GY= GZ=`（三列必填、有限、同阶段不重复）与
     `*STAGE_SELF_WEIGHT <阶段号> ELEM=<ALL|单元/区间/列表> RULE=<RHO|MASS> VALUE=`，
     校验阶段/单元存在、类型 BEAM/TRUSS/CABLE、本阶段已激活、规则与有限值、显式自重
     必须有本阶段或更早阶段非零重力。重力自声明阶段起延续；自动密度自重
     `(DENS·A+ADDMASS)·|g|` 按单元首次处于有重力阶段只计一次（重复同重力不重复计重），
     显式自重每次声明按阶段增量叠加（可用于二期铺装）。`advanceStageGravity3D()` 统一
     驱动 `solveModel3DStages()`、`buildStageCumulative3D()`/`stageModelAt3D()` 线性倒拆
     与 `finalStageBucklingModel3D()` 屈曲参考荷载；任意方向重力按单位向量进入既有
     `elementEquivalentLoad3D`（含 BEAM 端部释放凝聚）。`StageResult3D` 新增本阶段净增量
     `elemLoads`（含 ELEM= 卸荷反号）与 `gravityLoads`，`compute3DFinalStageBeamForces()`、
     `compute3DStageEnvelope()`、`compute3DBeamEnvelope()` 回算杆端力时用同一批等效荷载
     扣除固端力——修复前阶段分布荷载位移正确但杆端内力多出固端项。非线性
     `solveModel3DStagesNonlinear()` 与 `solveModel3DStagesBackwardNonlinear()` 对两段
     显式拒绝；顶层 `*GRAVITY`/`*SELF_WEIGHT` 在含阶段模型仍拒绝。默认不写两段时既有
     `.dat` 与数值路径逐位不变。FEM `test_3d` **270/270**（新增 13 项：阶段分布荷载成桥
     杆端内力与静力对拍、阶段重力/自重解析、闭式/静力、任意方向重力、分阶段只计新激活、
     重复重力幂等、显式自重增量、倒拆快照、屈曲参考荷载、无重力/BEAM7 与非法输入拒绝）、
     `test_3d_nl` **138/138**（新增 2 项：非线性正装/倒拆显式拒绝）。

     BridgeStudio：`model_spec_3d.py` 新增 `StageGravity3D`、`StageSelfWeight3D`、
     `parse_stage_gravities_3d()`、`parse_stage_self_weights_3d()`，`Stage3D` 新增
     `gravity`/`self_weights`，`_check_refs` 与 `validate_model_3d()` 双通道校验，`to_dat()`
     输出 `*STAGE_GRAVITY` 与 `*STAGE_SELF_WEIGHT`（默认空不写）。`grillage_3d.py` 的
     `build_box_grillage_3d()` 新增 `stage_gravity`/`stage_self_weights`（要求至少两个阶段，
     校验阶段/单元存在与激活、显式自重重力依赖，支持生命周期追加阶段）；`model_doc.py`
     的 `grillage3d` 新增 `stage_gravity_json`/`stage_self_weights_json` 控件与
     `_grillage3d_gravity_checks()`，工程 JSON 往返保留并重建逐位一致 `.dat`。
     `action_combinations_3d.py` 单阶段继续拒绝阶段重力/自重；多阶段校验重力/显式自重并写
     `base_stage_gravity`（stage_ids、changes[gravity/magnitude]、auto_weight_element_count、
     auto_weight_elements）与 `base_stage_self_weights`（stage_ids、changes[weights]、
     rule_count、all_rule_count、element_rule_count、explicit_element_count、
     targeted_element_count、targeted_elements）审计，结果 JSON/CLI/3D 车辆响应透传，
     `_completion_base_3d()` 成桥增量清空阶段重力/自重；`action_combination_report.py` 表注/
     边界与 `ui_action_combinations.py` 同步。验证：新增 `cases/verify_stage_gravity.py` 本机
     **16/16** / 无内核 CI **14/14**（解析正负例、ModelSpec 双通道、建造器/生命周期/ModelDoc/
     工程 JSON 往返、真实 3D 内核自动密度自重与逐阶段显式 RHO 自重位移/内力完全一致
     `beam_diff=0/disp_diff=0`、后阶段显式自重叠加生效）；`cases/verify_staged_action_combinations.py`
     本机 **68/68** / 无内核 **46/46**（新增 3D 阶段重力/自重离线审计与真实 G/报告对拍
     `g_diff=4.29e5`）；`cases/verify_action_combination_report.py` **20/20**（新增重力/自重
     表注与边界检查）；`cases/verify_3d_key_parity.py` **45/45**（新增 6 键位）；
     `verify_stage_elem_load.py` **10/10**、`verify_stage_unload.py` **20/20**、
     `verify_action_combinations_2d.py` **32/32**、`verify_action_combinations_3d.py` **37/37**、
     `verify_action_combination_report_3d.py` **16/16**、`verify_action_combination_ui.py` **22/22**、
     `verify_model_doc.py` **56/56**、`verify_workbench_ui.py` **83/83**、
     `verify_optin_reachability.py` **155/155**、`verify_capability_matrix.py` **431/431**
     （`grillage3d` §3 覆盖 26/33/0）、`verify_midas_feature_gap.py` **60/60** 保持通过。

     边界：阶段重力/自重仅 3D 线性阶段支持（非线性正装/倒拆显式拒绝）；自动密度自重按
     单元首次计重一次，显式自重须有非零重力；BEAM7（非零自重）与离散单元不参与静力自重；
     顶层 `*GRAVITY`/`*SELF_WEIGHT` 在含阶段模型仍拒绝；不含非线性命名组合、索承/板壳、
     承载力/裂缝自动判定或 Midas 逐阶段自重逐值对拍，报告只消费已算结果。

173. **【阶段 2 第九十五批：3D 线性施工阶段均匀/线性温度原生化与审计（2026-12-22）】**

     前两批补齐 3D 线性阶段单元分布荷载、重力/自重后，本批把温度荷载的剩余
     阶段通道补齐：均匀温度与逐单元均匀/线性梯度温度可按阶段原生输入并进入
     命名组合永久 G 审计；规范折线温度梯度 `*STAGE_TEMP_PROFILE` 口径不变。

     FEM-Eigen `fem_3d.hpp`：`Model3D::Stage3D` 新增 `hasUniformTemp`/`uniformTemp`/`elemTemps`，
     `StageResult3D` 新增 `uniformTemp`/`elemTemps`；`readModel3D()` 解析
     `*STAGE_TEMPERATURE <阶段号> DT=<dT>`（均匀温度增量，同阶段不重复）与
     `*STAGE_ELEMENT_TEMPERATURE <阶段号> ELEM=<单元/区间/列表> KIND=UNIFORM/GRADIENT DT=<dT>`
     （显式 ELEM 不支持 ALL，重复/非正/不存在/非 BEAM/TRUSS/CABLE/未激活/KIND 非法/非有限值拒绝，
     GRADIENT 仅 BEAM 且需梁高 H，激活 BEAM7 遇非零均匀升温拒绝）。语义与 `*STAGE_TEMP_PROFILE`
     相同：本阶段增量施加到当前已激活单元、不跨阶段继承，后续阶段可写反向 DT 降温/卸载。
     线性 `solveModel3DStages()` 将阶段温度写入 `mc.uniformTemp`/`mc.elemTemps`，复用既有
     `temperatureEquivalent3D` 与 BEAM 端部释放凝聚；`StageResult3D` 保存阶段温度增量，
     `compute3DFinalStageBeamForces()`、`compute3DStageEnvelope()`、`compute3DBeamEnvelope()`
     回算杆端力时扣除热固端力；`compute3DStageEnvelope()` 对非 BEAM 轴向单元同步扣 `α·ΔT`
     热应变（自由 TRUSS 不输出虚假热轴力）。线性倒拆（`buildStageCumulative3D()` /
     `solveModel3DStagesBackward()`）与非线性正装/倒拆对新增两段显式拒绝；顶层
     `*TEMPERATURE`/`*ELEMENT_TEMPERATURE` 在含阶段模型仍拒绝。默认不写两段时逐位不变。
     FEM `test_3d` **280/280**（新增 10 项：解析、固端均匀热轴压闭式、固端梯度热弯矩闭式、
     悬臂自由膨胀与后阶段增量、悬臂自由梯度弯曲、自由 TRUSS 包络热应变、倒拆拒绝、
     非 BEAM 梯度/BEAM7 拒绝、两段非法输入拒绝）；`test_3d_nl` **140/140**（新增 2 项：
     非线性正装/倒拆显式拒绝）。

     BridgeStudio：`model_spec_3d.py` 新增 `StageElemTemp3D`、`Stage3D.uniform_temperature`
     与 `element_temperatures`、`parse_stage_temperatures_3d()`、`parse_stage_element_temperatures_3d()`，
     Pydantic 与 `validate_model_3d()` 双通道校验（单元存在/类型/本阶段激活/GRADIENT 仅 BEAM 且需 H/
     BEAM7 均匀升温拒绝），`to_dat()` 输出 `*STAGE_TEMPERATURE` 与 `*STAGE_ELEMENT_TEMPERATURE`
     （默认空不写）；更新 `TEMP3D_STAGE_REJECT` 指引顶层温度改用阶段字段。`grillage_3d.py` 的
     `build_box_grillage_3d()` 新增 `stage_temperature`/`stage_element_temperatures`（要求至少两个阶段，
     校验阶段/单元存在与激活，生命周期追加阶段可用；启用时对 ALPHA/H 为 0 的梁实常数自动补
     `ALPHA=1e-5`、`H=h`，不覆盖已有值）；`model_doc.py` 的 `grillage3d` 新增
     `stage_temperature_json`/`stage_element_temperatures_json` 控件与 `_grillage3d_temperature_checks()`，
     工程 JSON 往返保留并重建逐位一致 `.dat`。`action_combinations_3d.py` 单阶段继续拒绝阶段温度；
     多阶段校验均匀/逐单元温度并写 `base_stage_temperatures` 审计（stage_ids、uniform_changes[stage/dt]、
     element_changes[stage/loads]、uniform_entry_count、element_entry_count、element_reference_count），
     结果 JSON/CLI/3D 车辆响应透传，`_completion_base_3d()` 成桥增量清空阶段温度；
     `action_combination_report.py` 表注/边界与 `ui_action_combinations.py` 同步。验证：新增
     `cases/verify_stage_temperature.py` 本机 **17/17** / 无内核 CI **14/14**（解析/ModelSpec 双通道/
     建造器/生命周期/ModelDoc/工程 JSON 往返、真实 3D 内核阶段均匀温度与逐单元 UNIFORM 温度位移/内力
     完全一致 `beam_diff=0/disp_diff=0`、均匀温差 15→30℃ 线性缩放、阶段梯度产生弯曲位移且不同于
     均匀温度）；`cases/verify_staged_action_combinations.py` 本机 **70/70** / 无内核 **47/47**
     （新增 3D 温度离线审计与真实 G/报告对拍 `t_diff=1.88e6`）；`cases/verify_action_combination_report.py`
     **21/21**（新增阶段均匀/线性温度表注与边界检查）；`cases/verify_3d_key_parity.py` **45/45**
     （新增 4 键位、扫描 32 段）；`verify_capability_matrix.py` **431/431**（`grillage3d` 26/35/0）、
     `verify_midas_feature_gap.py` **60/60**、`verify_model_doc.py` **56/56**、
     `verify_workbench_ui.py` **83/83**、`verify_stage_gravity.py` 16/16 保持通过。

     边界：阶段均匀/线性温度仅 3D 线性阶段支持；按阶段增量施加、不跨阶段继承；线性倒拆与
     非线性正装/倒拆拒绝阶段温度（既有非线性 `*STAGE_TEMP_PROFILE` 边界不变）；屈曲参考荷载不含
     阶段温度（与既有 `*STAGE_TEMP_PROFILE` 一致）；2D 阶段均匀/线性温度另立；顶层温度在含阶段
     模型仍拒绝；不含非线性命名组合、索承/板壳、承载力/裂缝自动判定或 Midas 阶段温度逐值对拍。

174. **【阶段 2 第九十六批：3D 非阶段静力模型顶层荷载经主链输出闭环（2026-12-22）】**

     第 95 批补齐阶段温度后，复核 G17 剩余缺口：`example_3d_grillage` 始终调用
     `solveModel3DStages()`，无 `*STAGE` 时阶段列表为空，导致可被静态装配消费的顶层
     `*CLOAD` / `*ELEMENT_LOAD` / `*GRAVITY` / `*SELF_WEIGHT` / 温度在摘要里静默输出空或 0。
     本批在不改变含阶段模型语义的前提下，补齐无阶段静力模型的主链输出与 BridgeStudio
     对拍守卫。

     FEM-Eigen `fem_3d.hpp`：新增 `solveModel3DStaticAsStages3D()`，在
     `solveModel3DStages()` 检测到 `m.stages.empty()` 时调用真实静态 `solveModel3D(m)`，
     并把 `dm`/`U`/顶层 `elemLoads`/`tempProfiles`/`uniformTemp`/`elemTemps` 与全单元
     `activeElems` 包装为 `stage=1`、`staticFallback=true` 的 `StageResult3D`（新增字段
     追加在结构体末尾，保持既有成员顺序）。`compute3DStageEnvelope()`、
     `compute3DBeamEnvelope()`、`compute3DFinalStageBeamForces()` 对 `staticFallback` 保留
     `m` 的顶层 `g`/`selfWeights`/`gravityLoads`/`elemLoads`/温度上下文，并按 `activeElems`
     跳过本阶段未激活单元；正常阶段结果也填 `hasActiveElems/activeElems`。
     `compute3DStageLiveEnvelope()` 对无阶段模型以全模型计算一次并返回 `STAGE1`；
     `compute3DLiveBeamEnvelope()` 与 `compute3DLiveBeamStateInfluences()` 取消
     `m.stages.empty()` 早退，活载梁包络/完整状态影响线对非阶段模型也可用。含 `*STAGE`
     模型混用顶层分布/重力/自重/温度仍在 `readModel3D()` 显式拒绝；顶层 `*CLOAD` 保留
     单阶段一次成桥模型的线性报告双写通道，不被阶段求解重复叠加。

     BridgeStudio：`model_spec_3d.py` 新增 `LOAD3D_STAGE_REJECT`，在 `validate_model_3d()`
     与 `to_dat()` 同口径拦截含 `*STAGE` 模型混用顶层 `*ELEMENT_LOAD`/`*GRAVITY`/
     `*SELF_WEIGHT`（在启动内核前给出中文错误，避免 Windows 未捕获异常导致超时）；
     `mct_load_transfer.py` 说明同步更新：无阶段主链现已可直接消费顶层荷载，折算层保留
     作为阶段模型/Midas 导入通道。新增 `cases/verify_nonstage_static_3d.py`：离线校验无阶段/
     等价阶段 `.dat` 荷载段与导出契约；真实内核校验 `solver_3d.solve()` 产出
     `final_beam/final_disp/beam/disp`、无阶段顶层荷载与等价 `*STAGE_*` 模型成桥位移/六分量
     内力/阶段梁包络一致（`beam_diff=0`/`disp_diff=0`）、相对零载模型非零，且三类顶层混用
     在预检/导出被拒绝。

     验证：FEM `test_3d` **285/285**（新增 5 项）、`test_3d_nl` **140/140**；BridgeStudio
     新守卫本机 **7/7** / 无内核 **2/2**；`verify_truss_dual_load.py` **10/10**、
     `verify_stage_gravity.py` **16/16**、`verify_stage_temperature.py` **17/17**、
     `verify_staged_action_combinations.py` **70/70**、`verify_action_combination_report.py`
     **21/21**、`verify_3d_key_parity.py` **45/45**、`verify_capability_matrix.py` **433/433**
     （`grillage3d` 26/35/0）、`verify_midas_feature_gap.py` **60/60**、`verify_model_doc.py`
     **56/56**、`verify_workbench_ui.py` **83/83**、`verify_optin_reachability.py` **155/155**、
     `verify_temperature_gradient.py` **54/54**、`verify_grillage_multilane.py` **17/17** 通过。

     边界：静态回退仅在 `m.stages.empty()` 生效；含阶段模型的顶层分布/重力/自重/温度仍拒绝；
     不改变 3D 非线性、索承/板壳、承载力/裂缝自动判定或 Midas 阶段加载逐值对拍边界。

175. **【阶段 2 第九十七批：Midas `*RIGIDLINK` 主从刚体约束与 MCT 导入闭环（2026-12-22）】**

     12 月 19 日四次 Actions 失败的根因已查明：`88964cf` 起新增的 2D 车辆状态组合
     守卫在无 `example_mixed.exe` 的 CI 环境里，从“非法截面的负例”误入真实 2D 求解，
     抛出 `SolverUnavailable2D` 而非预期的 `ActionCombinationError`；后续 `33fe7e7`
     改为先校验车辆截面再求解，其 Actions run `50504270281` 及当前 `HEAD` 均成功。

     本批继续补 Midas 功能差距 G20：`mct_io.py` 此前把 `*RIGIDLINK` 列为
     “刚性连接未还原”，`midas_link_transfer.rigid_link_to_fem()` 仅生成等自由度
     `u_s−u_m=0`，没有使用主从坐标与主节点转角力臂，无法保证真实几何下的刚体约束。
     `midas_link_transfer.py` 新增 `rigid_link_equations()`：按 Midas 六位编码
     `DX DY DZ RX RY RZ` 将选中自由度转为罚函数 `*CE`，同时约束平动与转动时使用
     `u_s = u_m + θ_m×r`、`θ_s = θ_m`；仅选单向平动时无需坐标并退化为等自由度，
     同时选平动/转动却缺坐标时显式拒绝。`rigid_link_to_fem()` 扩展可选
     `node_coords`，保留既有 DOF-only 调用兼容。

     `mct_io.py` 新增 `_parse_rigidlinks()`：解析 `*RIGIDLINK` 的
     `M-NODE, DOF, S-NODE LIST, GROUP`（支持 `1to5`/`7to33` 与多从节点），按已换算为
     米的节点坐标生成 CE，经 `LinkTransfer.apply()` 写入 `ModelSpec3D.ces`；
     `*RIGIDLINK` 从 `_LOSSY` 移入 `_BENIGN`，非法行/未知节点/主从相同/从节点重复
     进入 `errors` 而不静默少约束。同步修复 `model_spec_3d.validate_model_3d()` 的 CE
     自由度校验：`edof>3` 的离散占位节点与内核 `buildDofMap3D()` 同口径拥有 6 DOF，
     解决刚接转动自由度被误报越界的真实缺陷。

     验证：新增 `cases/verify_mct_rigidlink.py` 本机 **13/13** / 无内核 **11/11**；
     XY 平面 `110001`、全三维 `111111` 的力臂符号、`N,M` 与 `KN,MM` 单位换算、
     非法输入 errors、无刚接零污染全部通过；真实 3D 内核 10 m 悬臂 + 1 m 末端刚臂的
     主节点位移/转角命中闭式解，从节点满足 `u_s=u_m+θ×r`、`θ_s=θ_m`。既有
     `verify_mct_io.py` **91/91**、`verify_midas_links_3d.py` **35/35**、
     `verify_midas_feature_gap.py` **60/60** 保持通过；能力矩阵随新增能力行变为
     **435/435**。本机存档 `g11zero.mct` 实测 96 条 CE、52 单元、198 DOF，可求解
     （仅 FEM 自洽，不作 Midas 本体对拍）。

     边界：小位移线性罚函数刚接；MCT 只导入 `*RIGIDLINK`，不回写 `*RIGIDLINK`；
     不含大转动/随动刚臂、一般连接或 Midas 本体逐值复跑。

176. **【阶段 2 第九十八批：Midas MCT `*FRAME-RLS` 梁端释放导入闭环（2026-12-22）】**

     第 97 批补齐 `*RIGIDLINK` 后，MCT 外部模型链的下一处结构性丢失是
     `*FRAME-RLS`：`frame_b.mct` 的 3J/4I 两处 My 铰此前被当作未知段跳过，
     §68 的 1.204e-06 仅是无释放等价子集。本批复用 FEM-Eigen 既有 3D `*RELEASE`
     静力凝聚，不改 FEM 源码，把 MCT 释放段接入 `ModelSpec3D.releases`。

     `mct_io.py` 新增 `_parse_frame_releases()`：按两行记录解析
     `ELEM_LIST, FLAG-i, Fxi..Mzi` 与 `FLAG-j, Fxj..Mzj, GROUP`；六位旗标依次
     映射局部 `N/VY/VZ/T/MY/MZ`，支持 `1to5` 元素列表，同元素端重复声明按
     自由度并集合并，最终生成 `Release3D` 并写 `*RELEASE`。`*FRAME-RLS` 移入
     `_BENIGN`，不再列 losses；部分刚接/半刚接的非零数值、非法旗标、未知或
     非 BEAM 单元、奇数行全部进入 errors，避免把半刚接静默降成全释放。

     验证：新增 `cases/verify_mct_frame_release.py` 本机 **10/10** / 无内核 **7/7**：
     六位旗标映射、`1to2` 展开、重复合并、部分刚接与非法输入 errors、无释放
     零污染；真实 3D 内核总长 10 m 固结梁跨中双 MY 铰的挠度 `-0.0104167 m`
     命中 `-PL³/(6EI)`，无释放对照 `-0.00260417 m` 命中固结闭式解，释放端
     My=0，两模型位移差 `-0.007813 m`。本机存档 `frame_b.mct` 解析出 3J MY /
     4I MY 两条释放，`*FRAME-RLS` 不再列 losses；FEM 3D 求解 max|displacement|=
     0.00570125 m，3J/4I 的 My=0（仅 FEM 自洽，不是 Midas 本体对拍）。既有
     `verify_mct_io.py` **91/91**、`verify_midas_links_3d.py` **35/35**、
     `verify_midas_feature_gap.py` **60/60**、`verify_midas_report.py` **346/346**、
     能力矩阵 **435/435**、模型文档 **56/56**、工作台 **83/83** 保持通过。

     边界：仅支持 MCT 全释放旗标；非零部分刚接/半刚接显式拒绝；不回写 MCT
     `*FRAME-RLS`；BEAM7、非线性/稳定路径释放与 Midas 本体 3D `*FRAME-RLS`
     逐值复跑仍留后续。

177. **【阶段 2 第九十九批：Midas MCT `*ELASTICLINK` GEN/RIGID 导入闭环（2026-12-22）】**

     第 97/98 批补齐 `*RIGIDLINK` 与 `*FRAME-RLS` 后，连接链的剩余缺口是 MCT
     `*ELASTICLINK`：此前只列 losses；且 `elastic_link_to_fem()` 只处理 GEN，
     一个 ``unit_scale`` 同时缩放平动/转动，未体现 `force/length` 与
     `force×length` 的量纲差。G02 中的 ELNK 刚度仍未在 Midas 本体逐值复跑，
     但 FEM 侧可先把 MCT 导入主线补齐。

     `midas_link_transfer.py`：`elastic_link_to_fem()` 支持 `kind=RIGID`（六
     自由度等值 CE，禁止同时给非零刚度），新增 `rot_unit_scale` 让平动与转动
     刚度分别换算，缺省沿用 `unit_scale` 保持旧调用兼容；TENS/COMP 非线性仍
     显式拒绝。`mct_io.py` 新增 `_parse_elasticlinks()`：同时兼容真实 Midas
     导出（首列 iLINK + 六个 R_SD 旗标 + SDx..SRz + bSHEAR/DR/GROUP）与旧
     省略 iLINK 的格式；GEN 非零刚度→SPRING、R_SD*=YES→等值 CE，RIGID→6 条
     等值 CE；平动乘 `force/length`、转动乘 `force×length`。TENS/COMP、非零
     ANGLE、bSHEAR=YES、未声明 bSHEAR 的非零 DRy/DRz、负刚度或未知节点均
     进入 errors。`*ELASTICLINK` 从 `_LOSSY` 移入 `_BENIGN`；模型构建时自动
     分配独立 SPRING 类型/单元号并与 `*RIGIDLINK` CE 合并后应用。

     验证：新增 `cases/verify_mct_elasticlink.py` 本机 **9/9** / 无内核 **6/6**：
     N,M 与 KN,MM 平动/转动刚度均换算为 `2e9 N/m`、`3e9 N·m/rad`；GEN
     R_SDx=YES 单自由度 CE；RIGID 6 条 CE；负例与零污染。真实 FEM 3D：
     TRUSS(EA/L=2e9)+GEN 轴簧(2e9) 并联，P=1000 N 得 u=2.5e-7 m 命中闭式解；
     RIGID ELNK 悬臂 P=-1000 N 得 -0.0166667 m 命中 -PL³/(3EI)，主从 6 DOF
     位移一致。本机 `suspension_demo.mct` 的 4 条 ELASTICLINK 解析为 10 个
     SPRING、14 个自由 DOF 且不再列 losses（该归档另缺材料/截面，整模型仍按
     既有 errors 拒绝）。既有 `verify_mct_io.py` **91/91**、`verify_midas_links_3d.py`
     **35/35**、`verify_midas_feature_gap.py` **60/60**、能力矩阵 **435/435**、
     模型文档 **56/56**、工作台 **83/83** 保持通过。

     边界：仅 GEN/RIGID 全局自由度线性弹簧/等值刚接；不覆盖 TENS/COMP 非线性、
     非零 ANGLE、bSHEAR=YES 剪切位置耦合、MCT 回写或 Midas 本体逐值复跑。

178. **【阶段 2 第一百批：Midas MCT `*SPRING` 点弹簧支座导入闭环（2026-12-22）】**

     MCT 点弹簧此前直接列 losses，3D 前处理无法把 Midas 的接地弹簧转成 FEM
     `*BOUNDARY ... K=`。本批复用既有 `Boundary3D.k` 与内核弹性支承装配，不改
     FEM 源码，补齐 `*SPRING LINEAR` 导入、单位换算与错误边界。

     `mct_io.py` 新增 `_parse_springs()`：支持 Midas 常见导出
     `NODE, LINEAR, SDx..SRz, GROUP, FROMTYPE, EFFAREA, Kx..Kz` 与旧省略类型/附加列
     格式，`NODE_LIST` 支持 `1to2`；非零刚度转为 `Boundary3D(node,(d,d),k=...)`，
     平动乘 `force/length`、转动乘 `force×length`，零刚度保持自由，`*SPRING` 从
     `_LOSSY` 移入 `_BENIGN`。非 LINEAR（TENS/COMP/MULTI）、负值/非有限、未知
     节点、非零 FROMTYPE/EFFAREA/Kx..Kz、新版带 F_SD 旗标/阻尼扩展格式以及同节点
     同 DOF 冲突重复刚度全部进入 errors。

     验证：新增 `cases/verify_mct_spring.py` 本机 **9/9** / 无内核 **8/8**：平动
     SDx 在 N,M 与 KN,MM 下均为 2e9 N/m，转动 SRx 均为 3e9 N·m/rad；旧无类型
     格式、`1to2` 节点范围、负例与无弹簧零污染通过；真实 FEM 3D TRUSS(EA/L=2e9)
     与接地弹簧(2e9)并联 P=1000 N 得 u=2.5e-7 m 命中闭式解。本机 CB05 归档的
     `*SPRING` 段解析为 1 个 k=2e6 N/m 弹性支承自由度且不再列 losses（归档为
     2D 截面、在 3D 导入中因缺 IY/J 按既有校验拒绝）。既有 `verify_mct_io.py`
     **91/91**、`verify_midas_links_3d.py` **35/35**、`verify_midas_feature_gap.py`
     **61/61**、能力矩阵 **437/437**、模型文档 **56/56**、工作台 **83/83** 通过。

     边界：仅 LINEAR 点弹簧六自由度接地刚度；不含 TENS/COMP/MULTI 非线性、
     阻尼/F_SD 新扩展、面分布弹簧、MCT 回写或 Midas 本体逐值复跑。

179. **【阶段 2 第一百零一批：Midas MCT `*OFFSET` 梁端刚域/节点偏心导入（2026-12-22）】**

     MCT `*OFFSET` 此前未识别；本批按 Midas Beam End Offsets 定义把 GLOBAL 六分量
     与 ELEMENT/LOCAL 标量偏移接入 FEM 3D。原节点保留为主节点（荷载/支座不变），
     每个非零偏移端新增从节点，并用 `beam_offset_to_fem()` 生成 6 条刚体 `*CE`，
     BEAM 单元端点改接新偏移节点；ELEMENT 型按局部 +x/-x 内移并满足
     `L=L0-RGDi-RGDj`，KN/MM 等单位按米换算。

     `mct_io.py` 新增 `_parse_offsets()`，在任何 `_wire_types`/释放/连接解析前
     创建新节点并改接 rows；TRUSS/CABLE、负偏移、零长度、未知单元、坏类型和
     冲突重复定义进入 errors，`*OFFSET` 移入 `_BENIGN`。偏移刚体 CE 与
     `*RIGIDLINK`/`*ELASTICLINK`/`*SPRING`/`*FRAME-RLS` 共存并统一编号。

     验证：新增 `cases/verify_mct_offset.py` 本机 **9/9** / 无内核 **7/7**：
     ELEMENT RGDi=2 与 GLOBAL (2,0,0) 均新增 x=2 节点、梁 `(3→2)`、6 CE；
     两端偏移得 x=1/x=8、梁长 7、12 CE；KN/MM RGDi=2000→2 m；与 `*FRAME-RLS`
     共存；真实内核 8 m 悬臂 ELEMENT/GLOBAL 两种输入挠度均 `-0.0085334 m`
     命中 `-P(L−2)³/(3EI)`，固定端 My=8000 N·m、自由端 My≈0。既有
     `verify_mct_io.py` **91/91**、`verify_mct_spring.py` **9/9**、
     `verify_mct_elasticlink.py` **9/9**、`verify_mct_frame_release.py` **10/10**、
     `verify_mct_rigidlink.py` **13/13**、`verify_midas_feature_gap.py` **62/62**、
     能力矩阵 **439/439**、模型文档 **56/56**、工作台 **83/83** 通过。

     边界：小位移线性刚体 CE 等价；不回写 MCT `*OFFSET`，不含截面形心偏置、
     变截面特殊处理、大转动随动刚臂或 Midas 本体逐值复跑。

180. **【阶段 2 第一百零二批：Midas MCT `*NODALMASS` 节点质量导入闭环（2026-12-22）】**

     MCT `*NODALMASS` 此前未识别。本批把 `NODE_LIST, mX, mY, mZ, rmX, rmY, rmZ`
     映射为 FEM 逐自由度 `MASS` 离散单元：平动质量乘 `force/length` 得 kg，
     转动质量乘 `force×length` 得 kg·m²；零质量保持自由，非零按节点/DOF
     生成独立 MASS 单元与类型，并随全激活阶段进入模态分析。`*NODALMASS` 移入
     `_BENIGN`，负值、非有限、未知节点、缺字段与同节点同 DOF 冲突重复进入 errors。

     验证：新增 `cases/verify_mct_nodalmass.py` 本机 **8/8** / 无内核 **6/6**：
     N,M mX=1000 与 KN,MM mX=0.001 均为 1000 kg；rmX=2000 均为 2000 kg·m²；
     `1to2` 节点展开、负例、无质量段零污染通过；真实 FEM 3D 1 m TRUSS
     (EA/L=2e9)+1000 kg 点质量模态 f=225.079079 Hz 命中 `sqrt(EA/L/m)/(2π)`，
     N,M 与 KN,MM 一致。既有 `verify_mct_io.py` **91/91**、
     `verify_midas_feature_gap.py` **63/63**、能力矩阵 **441/441**、模型文档
     **56/56**、工作台 **83/83** 保持通过。

     边界：仅对角节点质量（逐自由度 MASS，无 6×6 耦合质量矩阵），不含
     `*LOADTOMASS`，不回写 MCT，不宣称 Midas 本体动力逐值对拍。

181. **【阶段 2 第一百零三批：MCT `*SPRING`/`*FRAME-RLS` 导出往返与 canonical 弹性支承分离（2026-12-22）】**

     修复两处导出缺陷：`export_formats.to_canonical()` 此前把 `Boundary3D(k>0)`
     混在 `boundary_conditions` 中并告警无法导出，MCT 写出时却误变为硬约束
     `*CONSTRAINT`，ANSYS/Abaqus 同样误写固定支承；`ModelSpec3D.releases` 未进
     canonical，MCT 导出静默丢失梁端释放。

     `to_canonical()` 现将硬约束/弹性支承/释放分别存入
     `boundary_conditions`/`spring_boundaries`/`releases`；非零基准位移弹簧显式
     warning 且不导出。`write_mct_from_canonical()` 按节点汇总刚度写
     `*SPRING LINEAR`（单位 N/m、N·m/rad），按单元汇总释放写两行 `*FRAME-RLS`
     （N/VY/VZ/T/MY/MZ 六位旗标），均可被本程序读回。ANSYS/Abaqus 写出器不再
     生成误固定约束，文件注释与 `export_all()` warnings 明示未导出边界。

     验证：新增 `cases/verify_mct_export_support_release.py` 本机 **8/8** /
     无内核 **6/6**：canonical 分离、write_mct/write_midas_file 往返、非零基准
     位移告警、无弹簧/释放零污染、ANSYS/Abaqus 不出现硬约束；真实 FEM 3D
     10 m 悬臂梁端弹簧 60000 N/m + MY 释放，P=-1000 N 挠度 `-0.00833333 m`
     命中 `P/(3EI/L³+k)`，原模型与 MCT 往返成桥位移/六分量一致。既有
     `verify_mct_io.py` **91/91**、`verify_export_formats.py` 保持通过，
     `verify_midas_feature_gap.py` **64/64**、能力矩阵 **443/443**。

     边界：仅导出零基准 LINEAR 点弹簧与全释放 `*FRAME-RLS`；其他 MCT 连接/
     质量/偏移只导入不回写，不宣称 Midas 本体逐值复跑。

182. **【阶段 2 第一百零四批：Midas MCT `*STAGE` 施工阶段/结构组/荷载组/边界组导入（2026-12-22）】**

     MCT 导入此前把 `*STAGE` 列入 losses 并把所有荷载合并为单一全激活阶段；
     本批补齐线性、非时变可表达子集的阶段还原，并修正 BEAMLOAD 单位换算。

     `mct_io.py` 新增 `_parse_stage_blocks()`、`_parse_mct_group_defs()`、
     `_parse_stage_boundary_tags()`、`_parse_stage_load_defs()` 与
     `_build_mct_stages()`：解析 `*GROUP`/`*LOAD-GROUP`/`*STAGE` 的
     `AELEM/DELEM/ABNDR/DBNDR/ALOAD/DLOAD/STEP`，将结构组激活/钝化写入
     `Stage3D.activate/deactivate`；把边界组持续启停表达为“基础约束全集减去
     本阶段未激活组”的 `removed_boundaries`；按荷载组维护节点力、梁分布荷载和
     自重的已施加状态，ALOAD 在当前激活结构上施加增量，DLOAD 仅反号卸除对应
     组，重叠组互不干扰；后激活单元会自动承接仍激活的荷载组。

     `*SELFWEIGHT` 按群组启停与单元激活时点转成 `q=ρ·A·g·方向系数` 的
     `Stage3D.elem_loads`（不写全局重力场），因此 DLOAD 可以精确反号卸荷；
     `*BEAMLOAD` 的分布荷载改为统一乘 `force/length`，N,MM 文件 `-5 N/mm`
     正确得到 `-5000 N/m`（旧实现漏除 `len_to_m`）。`*CPOSECT4CS`、
     `*STAGE-CTRL`、`*ANAL-CTRL`、`ABNDR=ORIGINAL`、`DELEM REDIST≠0`、
     `STEP`/材料非线性增量步显式进入 losses；`LAST`/数值日、未知组、负龄期、
     空阶段和末阶段无激活单元等有明确 warnings/errors。`*STAGE` 从 `_LOSSY`
     移入已消费段，无阶段 MCT 仍保持原单阶段契约。

     验证：新增 `cases/verify_mct_stage.py` 本机 **31/31** / 无内核 **22/22**，
     覆盖 N,M/KN,M/N,MM 三单位、梯形与重叠 BEAMLOAD、P+Q+ρAg 的 ALOAD→DLOAD
     抵消→重新 ALOAD、延迟激活单元承接、边界组加入/解除、losses/warnings/
     errors 与无阶段单位回归；真实 FEM-Eigen 3D 阶段前缀求解命中
     `-0.0190589067 m`、卸荷回零、重加 `-0.0106666667 m`、边界组截断
     `-0.0106666667 m`、解除后 `-0.0213333333 m` 与重叠组仅卸 Q1 的 `-0.0032 m`
     闭式解。既有 `verify_mct_io.py` **91/91**、`cases/verify_mct_load_transfer.py`
     **23/23**、`verify_export_formats.py` **34/34**、近期 MCT 守卫
     8/8、8/8、9/9、9/9、9/9、10/10、13/13、模型文档 **56/56**、工作台 **83/83**、
     Midas 差距 **65/65**、对拍报告 **346/346**、能力矩阵 **445/445** 通过。
     本机归档 `t_composite.mct` / `cfst_2span_A.mct` 还原为 4 阶段并可进入
     真实 3D 求解（阶段单元荷载 20/20/0/20 与 60/60/60/60）；`*CPOSECT4CS` 仍明确
     列 losses，仅证明导入主链可执行，不是 Midas 逐值对拍。

     边界：仅线性、非时变 Midas 阶段静力子集；不还原组合截面形成、几何/
     材料非线性、徐变/收缩/龄期模量、阶段内多步、单元内力重分配、ORIGINAL
     位置回压、阶段温度/预应力或 Midas 阶段结果逐值对拍；阶段导出仍汇总为单
     静力工况，不回写 `*STAGE`。

183. **【阶段 2 第一百零五批：MCT 离散单元 `*NODALMASS` / `*ELASTICLINK GEN` 导出往返与 canonical 过滤（2026-12-22）】**

     第 99/102 批导入的 SPRING/MASS 在导出时被
     `_KIND_MAP.get(kind, "BEAM3D")` 默认成 BEAM3D：`write_mct()` 会把节点质量写
     成零长度 BEAM（实测 `2, BEAM, 1, 1, 2, 2`），还会把离散单元共享实常数额外
     拆出不存在的截面。本批把离散族与连续杆系族彻底分开。

     `export_formats.to_canonical()` 新增 `_CONTINUOUS_KINDS`/
     `_DISCRETE_KINDS`：连续 `element_types`/`elements`/`real_constants` 与材料 G
     告警只基于 BEAM/BEAM7/TRUSS/CABLE；MASS 聚合为逐节点六分量
     `nodal_masses`（`edof=0` 按内核默认作用三平动，同节点/DOF 累加），两节点
     SPRING 聚合为 `elastic_links`（每对节点 6 个 SI 刚度，`edof=0` 按内核默认
     UY/DOF2，反向节点对合并）。`mct_io.write_mct_from_canonical()` 写出
     `*NODALMASS` 与 `*ELASTICLINK ... GEN`（R_SD 全 NO、bSHEAR=NO、DR=0）。

     `Element3D.role`（`exclude=True`，不进入既有 `model_dump()`/JSON/.dat）标记
     刚体 CE 的 `dof_placeholder` MASS；`midas_link_transfer.apply()` 创建占位
     时写入，导出跳过，避免把占位 1 kg·m² 当真实质量。DAMP/INERTER 不再误写为
     BEAM，过滤并进 warnings；任意 `*CE`（RIGIDLINK、RIGID ELNK、OFFSET 等）
     不导出时显式告警。ANSYS/Abaqus 文件头与 `export_all()` warnings 明示 MCT
     已写离散单元而 ANSYS/Abaqus 未生成。

     验证：新增 `cases/verify_mct_discrete_roundtrip.py` 本机 **22/22** /
     无内核 **18/18**；N,M 与 KN,MM 的 1000 kg/2000 kg·m² 节点质量、
     2e9 N/m/3e9 N·m/rad 弹性连接经两条导出路径往返一致；TRUSS 与离散共用
     real 时仅一份 TRUSS3D 截面且无伪 G 告警；默认 edof、CE 占位、DAMP/INERTER、
     ANSYS/Abaqus 边界与零污染全覆盖。真实 FEM 3D 中 BEAM+ELNK 并联与 1000 kg
     点质量：原模型/往返模型位移均为 `2.5e-7 m`，首阶模态均为
     `318.309886 Hz`（`sqrt(4e9/1000)/(2π)`），KN,MM 回读后同值。
     `verify_export_formats.py` **34/34**、`verify_mct_io.py` **91/91**、
     `cases/verify_discrete_elements.py`、`cases/verify_midas_links_3d.py` **35/35**、
     `cases/verify_equivalent_static_loads.py` **24/24**、模型文档 **56/56**、
     工作台 **83/83**、Midas 差距 **66/66**、对拍报告 **346/346**、
     能力矩阵 **447/447** 通过。

     边界：只回写两节点对角 SPRING 为 `*ELASTICLINK GEN`；不回写耦合/非线性
     TENS/COMP、RIGID ELNK、`*RIGIDLINK`、`*OFFSET` 或任意 `*CE`；DAMP/INERTER
     仅保留 FEM 内部模型。回读会重新分配离散单元号，物理质量/刚度与模态等价；
     不宣称 Midas 本体逐值复跑。

184. **【阶段 2 第一百零六批：MCT `*BEAMLOAD` 导出与阶段分布荷载/卸荷汇总（2026-12-22）】**

     发现两条静默数据损失：`export_formats.to_canonical()` 的
     `loads.element_loads` 永远为空，顶层 `ElemLoad3D`/逐阶段 `Stage3D.elem_loads`
     导出后全丢；同时 `read_mct_text()` 把无阶段 MCT 的 `*BEAMLOAD`/`*SELFWEIGHT`
     折算成等效节点力，位移正确但杆端内力把 `K·u` 当实际内力、少扣固端力。
     本批两条一起收口。

     `export_formats.py` 新增 `_collect_element_loads()`：顶层区间 `1-2 q1 q2`
     按内核语义展开到逐单元（每单元各自 q1→q2）；逐阶段
     `Stage3D.elem_loads` 线性累加，`StageUnload3D.elems` 先清除累计分布荷载；
     非 BEAM/BEAM7 与不存在单元显式告警。`_collect_loads()` 同步处理
     `StageUnload3D` 节点/自由度清累计，并修复卸荷后重加时 `order` 重复导致
     `*CONLOAD` 双写。canonical `loads.element_loads` → MCT
     `*LOAD-GROUP`/`*STLDCASE`/`*USE-STLD`/`*BEAMLOAD UNILOAD`，保留
     GX..LZ 与梯形 q1/q2；ANSYS/Abaqus 文件头与 `export_all()` 明示未导出。

     `mct_io.read_mct_text()` 对无 `*STAGE` MCT 改为保留 `StageElemLoad3D` /
     `StageGravity3D` 原生上下文（不再调用等效节点力折算），确保阶段求解器
     正确扣固端力；`mct_load_transfer.py` 保留为独立显式折算工具（并注明
     不含 BEAM 端部释放凝聚）。`verify_mct_io.py` 中旧“折算成节点力”断言同步
     改为验证原生字段与节点力零污染。

     验证：新增 `cases/verify_mct_beamload_export.py` 本机 **18/18** /
     无内核 **13/13**：顶层区间+梯形、局部 LY、两条导出路径、阶段累加+
     节点/单元卸荷、阶段自重/重力告警、TRUSS 拒绝、ANSYS/Abaqus 边界与零污染。
     真实 FEM 3D：两单元悬臂 GZ/LY 梯形端挠度均 `-0.00258 m` 命中分段虚功
     闭式解，原模型/往返位移与六分量一致；带 MY 释放梁 `disp_diff=0`、
     `beam_diff=0`；阶段分布载荷累加/卸荷原阶段模型与静态 MCT 往返
     `disp_diff=0`、`beam_diff=3.64e-12`。`verify_mct_io.py` **91/91**、
     `verify_export_formats.py` **34/34**、`cases/verify_mct_load_transfer.py`
     **23/23**、`cases/verify_mct_stage.py` **31/31**、
     `cases/verify_mct_discrete_roundtrip.py` **22/22**、
     `cases/verify_mct_export_support_release.py` **8/8**、
     `cases/verify_nonstage_static_3d.py` **7/7**、模型文档 **56/56**、
     工作台 **83/83**、Midas 差距 **67/67**、对拍报告 **346/346**、
     能力矩阵 **449/449** 通过。

     本机归档回写自洽：`t_composite.mct` 净 20 条 `-40000 N/m` BEAMLOAD、
     `cfst_2span_A.mct` 60 条；重读并对原阶段模型求解分别为
     `dd=0/bd=0` 与 `dd=4.05e-18/bd=0`。

     边界：导出仍为静态单工况汇总，不回写完整 `*STAGE`；阶段重力/自重不折算，
     显式 warning；`*BEAMLOAD` 只写 BEAM/BEAM7，TRUSS/CABLE 分布荷载拒绝；
     不宣称 Midas 本体逐值复跑。

185. **【阶段 2 第一百零七批：MCT 温度荷载 `*SYSTEMPER` / `*ELTEMPER` / `*THERGRAD` 导入导出（2026-12-22）】**

     MCT 温度段此前未识别/列入 losses，Midas 温度荷载无法进入已完成验证的
     FEM-Eigen 3D 温度求解；导出侧 `loads.uniform_temperature` 固定 None、
     `materials.thermal_expansion` 固定 0。本批闭合该链路。

     `mct_io.py` 新增 `_parse_initial_temperature()`（兼容新旧 STRUCTYPE 位置）、
     `_mct_section_heights()`（VALUE/PSC 纤维线与 DBUSER SB）、
     `_parse_mct_temperatures()`。材料 `THERMAL` 由 `_parse_materials()` 返回，
     经 `_apply_thermal_alpha()` 写 `RealConst3D.ALPHA`（多 α 共用同一实常数时
     改逐单元 `Element3D.alpha`）。`*SYSTEMPER`/`*ELTEMPER` 最终温度减初始温度
     得温差；`*THERGRAD` TZ 直接作 BEAM 局部 z 向 GRADIENT，bUSEHZ=NO 用 HZ，
     YES 从截面恢复 H 并写 `Element3D.h`，无法恢复时显式 loss。纯温度模型保留
     顶层温度字段；静态荷载+温度写入单阶段 Stage3D 原生温度增量，避免顶层温度
     与阶段互斥。

     `export_formats.py` 新增 `_collect_temperatures()` 汇总顶层/阶段温度，
     材料 thermal_expansion 从 ALPHA 导出；MCT 写独立 `TEMP, T` 工况与
     `*SYSTEMPER`/`*ELTEMPER`/`*THERGRAD`。全局均温+逐单元覆盖时归一化为全连续
     单元 `*ELTEMPER`，避免 SYSTEMPER/ELTEMPER 覆盖语义歧义。`*NDTEMPER`、
     `*BSTEMPER`、多温度工况、SYSTEMPER+ELTEMPER 同工况混用、THERGRAD 板/TY、
     未知截面高、`*STAGE`+温度组均进入 losses，不静默降阶或猜测。

     验证：新增 `cases/verify_mct_temperature.py` 本机 **22/22** / 无内核 **19/19**；
     真实 FEM-Eigen 3D 固定梁均匀升温 `N=-EAαΔT=-480000 N`、梯度端矩
     `My=-EIyαΔT/H=-4800 N·m`、组合同时命中，原 MCT 与导出→回读 MCT 结果一致。
     `verify_mct_io.py` **91/91**、`verify_export_formats.py` **34/34**、
     `cases/verify_midas_temp_3d.py` **19/19**、近期 MCT 守卫
     31/31、22/22、18/18、8/8 等保持通过，模型文档 **56/56**、工作台 **83/83**、
     Midas 差距 **68/68**、对拍报告 **346/346**、能力矩阵 **451/451** 通过。

     边界：仅无阶段单温度工况的均匀/逐单元均匀与 BEAM 局部 z 向线性梯度；
     不还原 MCT 阶段温度组激活、NDTEMPER/BSTEMPER、非零 TY 或规范多折线
     `*TEMP_PROFILE` 降阶；不宣称 Midas 本体逐值复跑。

186. **【阶段 2 第一百零八批：MCT 钢束 *TDN-PROPERTY / *TDN-PROFILE / *TDN-PRESTRESS 导入（2026-12-22）】**

     MCT 导入此前把钢束属性列入未识别、钢束形状列入 losses，Midas 的直线
     预应力束无法进入已验证的 FEM-Eigen 3D 等效荷载链。本批接通可核验的
     非施工阶段直线内部钢束；曲线、旋转、复制束、脱粘与不等端张拉均显式
     进入 losses，不拍平、不猜 P。

     `mct_io.py` 新增 `_mct_elem_token_ids()`、`_tdn_opt_float()`、
     `_parse_mct_tdn_properties()`、`_parse_mct_tdn_profiles()`、
     `_parse_mct_tdn_prestress()` 与 `_parse_mct_tendons()`。
     `*TDN-PROPERTY` 区分旧版 13 列与 Civil NX 25 列（DIA 与 RC 间多 RM，
     行尾 FPK 在第 20 列；兼容省略行尾默认的 14 列新行），AREA×L²→m²、
     US/YS/FPK×F/L²→Pa，优先 FPK、其次 US、再 YS；Ep 取 MATL 指向的 MCT
     材料 E。缺材料、非正 AREA、非法/负值或重复属性名进入 errors。

     `*TDN-PROFILE` 按 NAME= 分块，接受 STRAIGHT 参考轴、AXIS=X、零旋转角、
     任意 IP 平移、y 恒定且 x 严格递增的 3D 共线 SPLINE 点列（2 点或共线
     多点），写为 `TendonDef(POLYLINE)`。SHAPE=CURVE、INPUT=2D、CURVE=ROUND、
     非共线 SPLINE、x 非递增、横桥向 y 变化、非零 XAR_ANGLE/GR_ANGLE、
     BEGIN/END 非零、LENGOPT=AUTO、传递长度、bTP/rNUM 典型束复制、脱粘段、
     固定切线/半径及非 INTERNAL 属性逐束进入 losses，不降阶成直束。

     `*TDN-PRESTRESS` 解析 STRESS/FORCE、JACKING、BEGIN/END、注浆阶段与组：
     两端相等时 STRESS 按 P=σ·Ap、FORCE 按文件力单位直接转 N；两端不等或
     单端张拉显式 loss（等效荷载只支持恒定 P）。钢束与 `TendonDef` 同序生成
     单阶段 `Stage3D.prestress` 逐节点 PROFILE，并与顶层静态节点力/梁载/自重/
     温度共用自动补建的全激活 Stage3D；`*STAGE` 与 `*TDN-*` 同文件时显式 loss，
     不把张拉顺序错误并入单阶段。MctImport.summary 增加 tendons/stage_prestress；
     `export_formats.to_canonical()` 对尚未写出的钢束/预应力显式 warning。

     验证：新增 `cases/verify_mct_tendon.py` 本机 **45/45** / 无内核 **40/40**，
     覆盖旧/新属性列、N,M/KN,M/N,MM 换算、IP 平移、多点共线、STRESS/FORCE、
     静态荷载与温度共存、CURVE/2D/ROUND/非共线/旋转/复制/脱粘/传递长度/
     固定切线/不等与单端张拉/STAGE+TDN 负例、坏引用 errors 及零污染。
     真实 FEM-Eigen 3D 直线束 P=1e6 N、e=-0.2 m、L=10 m 得端部
     `N=-1e6 N`、`My=+2e5 N·m`、跨中上拱 `P|e|L²/(8EI)=0.00125 m`、
     轴缩 `-PL/(2EA)=-0.00025 m`，KN,M 单位同解，CONLOAD 与钢束位移严格叠加；
     本地归档 `t_beam_30m.mct` 还原 25 束（每束 P=1,757,700 N），真实 3D
     轴力 -8,788,500 N、跨中上拱增量 +0.032871 m，PSC 信息表 25 行。
     `verify_mct_io.py` **91/91**、`verify_export_formats.py` **34/34**、
     `cases/verify_midas_feature_gap.py` **69/69**、能力矩阵 **453/453**、
     对拍报告 **346/346**、模型文档 **56/56**、工作台 **83/83** 保持通过。

     边界：只支持无施工阶段的直线内部钢束；恒定 P 等效荷载不还原孔道摩阻、
     锚具回缩、松弛、张拉顺序/沿程应力分布或注浆阶段，不建立真实钢束单元；
     暂不回写 MCT `*TDN-*`，不自动判定承载力/裂缝，也不宣称 Midas 本体逐值对拍。

187. **【阶段 2 第一百零九批：MCT 直线钢束 *TDN-PROPERTY / *TDN-PROFILE / *TDN-PRESTRESS 导出往返（2026-12-22）】**

     第 108 批接通 MCT 钢束导入后，导出仍只给出笼统 warning，导入的直线钢束在
     MCT 往返中会丢失。本批把同一可核验子集反向写回，不把曲线、损失或阶段语义
     静默降阶。

     `export_formats.to_canonical()` 新增 `tendons`（每条 TendonDef 的几何/属性/
     stage/ordinal）、`loads.prestress`（各阶段 Prestress3D 的 elems/P/profile/
     loss/loss_ref/Ap/fpk）与 `prestress_context`（stage_count/lifecycle_stage_ids）；
     旧 canonical 缺这些键时 MCT 写出器按空处理，保持向后兼容。

     `mct_io.py` 新增 `_mct_elem_ranges()`、`_mct_unique_name()`、
     `_mct_tendon_straight_export()` 与 `_mct_tendon_export()`，并在
     `write_mct_from_canonical()` 接入：仅当模型单阶段、无预应力放张/重新激活、
     `loss=1` 且 `loss_ref=0`、TendonDef 为 POLYLINE 且控制点共线/横桥向 y 恒定、
     PROFILE 逐节点与直线一致、P 与 TendonDef 一致时，写 25 列 `*TDN-PROPERTY`、
     共线 SPLINE `*TDN-PROFILE` 与 `FORCE / JACKING=BOTH` 的 `*TDN-PRESTRESS`，
     同步声明 `PS` 工况与 `PSG` 荷载组，名称冲突自动改 `PS2`/`PSG2`。属性按
     `(MAT,Ap,fpk)` 去重；canonical 无匹配腱材时补写只被 `*TDN-PROPERTY` 引用的
     MCT 材料（EXPORT 明确 warning，不参与结构单元刚度）。

     CURVE/非共线/PARABOLIC、PROFILE 或 P 不一致、loss/LOSSREF、生命周期、多阶段、
     无 TendonDef 或阶段束、缺单元等情况逐条 warning 并拒绝导出钢束，文件其余结构
     与合法载荷照常写出。`export_formats.export_all()` 对 ANSYS/Abaqus 不生成预应力
     钢束显式告警。

     验证：新增 `cases/verify_mct_tendon_export.py` 本机 **27/27** / 无内核 **24/24**，
     覆盖 canonical 扩展、PS/PSG 写出、属性/线形/PROFILE 回读、补腱材、静态+温度
     共存、工况冲突、多束属性去重、export_all、旧 canonical 兼容、零污染与 11 类
     拒导语义。真实 FEM-Eigen 3D 原模型与 MCT 往返模型（纯钢束、CONLOAD+钢束、
     补腱材）位移与梁端六分量差均为 0，闭式 `dz=0.00125 m`、`N=-1e6 N`、
     `My=+2e5 N·m`。本地归档 `t_beam_30m.mct` 25 束导出再回读，P 全部保持
     1,757,700 N，预压上拱增量差 3e-8 m、轴力差 0。
     `cases/verify_mct_tendon.py` **45/45**、`verify_mct_io.py` **91/91**、
     `verify_export_formats.py` **34/34**、MCT 阶段 **31/31**、离散单元 **22/22**、
     梁载往返 **18/18**、温度 **22/22**、能力矩阵 **455/455**、Midas 差距 **70/70**、
     对拍报告 **346/346**、模型文档 **56/56**、工作台 **83/83** 保持通过。

     边界：仅支持单阶段直线内部钢束与恒定 FORCE 等效张拉；不导出孔道摩阻/锚固回缩/
     松弛、生命周期/阶段张拉、曲线束、真实钢束单元或规范合格判定，也不宣称 Midas
     本体逐值复跑。

188. **【阶段 2 第一百一十批：MCT 支座强制位移 *SPDISP 导入导出（2026-12-23）】**

     支座沉降/强制位移在 FEM-Eigen 已由 `Boundary3D.value` → `*BOUNDARY` 支持，但 MCT
     导入此前只读 `*CONSTRAINT` 的标志位、把 `*SPDISP` 当未识别段，导出则直接告警
     不写沉降。本批接通全局坐标、单荷载工况的 MCT `*SPDISP` 往返，仍不静默降阶。

     `mct_io.py` 新增 `_parse_mct_spdisp()`、`_mct_rigid_boundaries()`；`_BENIGN` 登记
     `SPDISP`，`_LOSSY` 登记 `LOCALAXIS`。导入按 `NODE_LIST, FLAG, Dx, Dy, Dz, Rx,
     Ry, Rz, GROUP` 解析：校验节点、六位 FLAG、六个有限位移；平动按文件长度单位换算
     到 m，转动保持 rad；FLAG 未启用却给非零位移、多 `*USE-STLD` 工况含 `*SPDISP`、
     `*STAGE`+`*SPDISP`、`*LOCALAXIS`+`*SPDISP` 以及和 `*SPRING` 同节点同 DOF 重叠
     逐条进入 losses；同节点同 DOF 不同值进入 errors、完全相同可合并。按 Midas 语义，
     被 `FLAG` 指定的自由度即使未出现在 `*CONSTRAINT` 也自动成为刚性支承；既有约束
     与强制位移按值拆分为连续同值区间并写 `Boundary3D.value`。

     导出侧 `write_mct_from_canonical()` 通过 `_mct_rigid_boundaries()` 把刚性边界拆分：
     无任何非零位移时保持旧 `*CONSTRAINT` 输出逐行不变（零污染）；某节点含任意非零
     位移时，把该节点全部刚性自由度（含同列 0 值）合并写成一条 `*SPDISP`，避免在
     `*CONSTRAINT` 与 `*SPDISP` 重复约束。`has_static` 纳入强制位移，纯沉降模型也会
     声明 `*STLDCASE`/`*USE-STLD`；与 `*CONLOAD`/`*BEAMLOAD`/自重/温度/预应力共存时
     沿用单静态工况。`export_formats.to_canonical()` 统计非零刚性边界，不再把纯沉降
     模型误报为“无荷载”，并说明 MCT 写 `*CONSTRAINT/*SPDISP`、ANSYS/Abaqus 按
     `D/*Boundary` 写出边界位移。

     验证：新增 `cases/verify_mct_spdisp.py` 本机 **31/31** / 无内核 **27/27**，覆盖
     自动补支承、区间拆合、N/M 与 N/MM 平移/转动单位、FLAG 误用、多工况、冲突重复、
     `*STAGE`/`*LOCALAXIS`/弹簧重叠、零污染、纯沉降/CLOAD 导出与回读。真实 FEM-Eigen
     3D 两单元 10 m 悬臂端强制 `Uz=-0.005 m`：端/中位移 `-0.005/-0.0015625 m`、
     端转角 `+0.00075 rad`、固定端 `Vz=+30000 N`、`My=+300000 N·m` 均命中闭式解；
     原模型与 MCT 往返模型、`CLOAD+SPDISP` 同工况往返位移与六分量差均为 0。
     `verify_mct_io.py` **91/91**、`verify_export_formats.py` **34/34**、MCT 阶段
     **31/31**、离散单元 **22/22**、梁载往返 **18/18**、温度 **22/22**、钢束导入
     **45/45**、钢束导出 **27/27**、能力矩阵 **457/457**、Midas 差距 **71/71**、
     对拍报告 **346/346**、模型文档 **56/56**、工作台 **83/83** 保持通过。

     边界：仅支持全局坐标、单个荷载工况的 `*SPDISP`；不还原 `*LOCALAXIS` 局部方向、
     `*STAGE` 施工阶段强制位移/支座组激活、弹性支承与同自由度强制位移组合、多个
     强制位移工况以及 Midas 支座沉降组 `SM-GROUP`/`SMLDCASE`；不宣称 Midas 本体
     逐值复跑，不自动给出承载力/裂缝合格判定。

189. **【阶段 2 第一百一十一批：MCT *STAGE 施工阶段导出回写（2026-12-23）】**

     第 104 批已能把 Midas `*STAGE` 还原为 `Stage3D`，但导出仍把多阶段折叠成静态
     单工况汇总（钝化、边界启停和阶段顺序均丢失）。本批把线性非时变可表达子集
     反向写回 MCT，并对不能等价表达的阶段语义显式回退静态、逐条告警。

     `export_formats.py` 新增 `_collect_stages()`，`to_canonical()` 增加 `stages`：
     逐阶段保留 id、activate/deactivate、增量节点力、StageElemLoad3D、removed/added
     boundaries 以及 `has_unloads`/`has_gravity`/`has_temperature`/`has_prestress`/
     `has_time` 标志；同时把阶段节点力/单元荷载的静态汇总告警明确为供 ANSYS/Abaqus
     使用，MCT 可表达时另写 `*STAGE`。

     `mct_io.py` 新增 `_mct_stage_export()` 并在 `write_mct_from_canonical()` 接入：
     - 仅多阶段（≥2）模型尝试 `*STAGE` 回写；单阶段保持原静态导出逐行不变。
     - 结构组：按累计激活集计算每阶段新增激活/实际钝化，写 AE<k>/DE<k> `*GROUP`，
       阶段块用 `AELEM=AE<k>, 0` / `DELEM=DE<k>, 0`。
     - 阶段荷载：每阶段增量节点力按节点聚合为六分量 `*CONLOAD`，增量单元分布荷载
       按 (方向,q1,q2) 合并为 `*BEAMLOAD` 范围行；每阶段独立 `*LOAD-GROUP`/
       `*STLDCASE`（S<k>_L, CS）与 `*USE-STLD`，阶段块用 `ALOAD=S<k>_L, FIRST`。
       各组按阶段增量定义且持续生效，ALOAD 累计恰好复现线性阶段增量（DLOAD 导入后的
       反号增量也写成新组）。
     - 边界组：基础刚性约束全零时，按节点统计各 DOF 的逐阶段活跃掩码；同节点全部
       DOF 排程一致才建 BG<n>，在阶段切换处写 ABNDR/DBNDR；始终活跃的约束保持空白
       组；同节点不同 DOF 排程不同显式回退。
     - 不支持特征（`*STAGE_UNLOAD`、阶段重力/自重、阶段温度、龄期/徐变/CE 覆盖、
       阶段新增支座、支座强制位移/SPDISP、钢束/预应力、非 BEAM 分布荷载、未激活
       节点荷载、同节点不同 DOF 启停、钝化后再激活单元或节点退出再接入）一律不写
       `*STAGE`，保留既有静态汇总并追加“MCT 未写 *STAGE（原因）”告警。钝化后再激活
       的发现来自真实 FEM 3D 对拍：Midas ALOAD 组在新激活/重入节点上会重新施加历史
       荷载，与 FEM 增量阶段语义不同，故不做静默近似。

     验证：新增 `cases/verify_mct_stage_export.py` 本机 **33/33** / 无内核 **26/26**，
     覆盖 canonical stages、单阶段零污染、多阶段写出格式、按顺序写 CS1..CSk、钝化、
     无荷载阶段、13 类回退与真实 MCT 样例导入→回写→再读等价。真实 FEM-Eigen 3D：
     两阶段线性叠加命中 `-P L³/(3EI)` / `-(P1+P2)L³/(3EI)`，边界组 ABNDR/DBNDR
     命中 `u_p,u_p,2u_p`，延迟激活/阶段单元分布荷载、单调钝化、综合三阶段模型 MCT
     往返位移与六分量差均为 0；第 104 批 4 个 MCT 阶段样例（P+Q+自重与 DLOAD、
     边界组、延迟激活、重叠荷载组）逐阶段等价。`verify_mct_io.py` 阶段回读断言同步
     更新为真实 `*STAGE` 往返后仍 **91/91**；`verify_export_formats.py` **34/34**、
     MCT 阶段 **31/31**、离散 **22/22**、梁载 **18/18**、温度 **22/22**、钢束导入
     **45/45**、钢束导出 **27/27**、SPDISP **31/31**、能力矩阵 **459/459**、
     Midas 差距 **72/72**、对拍报告 **346/346**、模型文档 **56/56**、工作台
     **83/83** 保持通过。

     边界：仅多阶段线性非时变子集；不还原 `*CPOSECT4CS` 组合截面形成、时变/非线性
     阶段、`*STAGE-CTRL`、阶段卸荷/重力/温度/预应力、钝化后再激活或节点重入，不宣称
     Midas 本体逐值复跑，不自动判定承载力/裂缝。

190. **【阶段 2 第一百一十二批：MCT *RIGIDLINK 主从刚体约束导出回写（2026-12-23）】**

     第 97 批已把 MCT `*RIGIDLINK` 转为 `*CE`，但导出时仍只提示“不还原 `*CE`”，
     刚接连同刚臂模型无法回到 Midas。本批在 CE 上保留 Python-only 来源元数据，
     校验当前 CE 与节点坐标一致后回写 `*RIGIDLINK`；不以几何/方程猜测，避免把
     `*OFFSET` 刚域、`*ELASTICLINK RIGID` 或一般 CE 误判成刚接。

     `model_spec_3d.ConstraintEquation3D` 新增 `source: dict | None`（`exclude=True`，
     `repr=False`），不写 `.dat`、不进 `model_dump_json`；
     `midas_link_transfer.FEMConstraint` 增加可选 `source`，`LinkTransfer.apply()` 透传到
     `ConstraintEquation3D`。`mct_io._parse_rigidlinks()` 记录每行
     `source={"kind":"mct_rigidlink","row":..., "master":..., "dof":规范化六位,
     "slaves":[...], "group":...}`，保留原行序和组名；DOF 支持 `110001`/`1000`
     等写法并统一 6 位。

     `export_formats._collect_rigid_links()` 按 `row` 分组，使用当前节点坐标调用
     `rigid_link_equations()` 重算期望 CE，按项集合/系数/常量容差比对现有 CE；仅完全
     一致时写入 `canonical["rigid_links"]`。改 CE 系数、改节点坐标、删 CE、元数据
     不一致或不完整均不输出该行并给出中文告警，未映射 CE 仍按“无法映射为 Midas
     *RIGIDLINK”告警。`write_mct_from_canonical()` 校验 `master/dof/slaves/group`
     后写 `*RIGIDLINK`（`M-NODE, DOF, S-NODE LIST, GROUP`）；非法 canonical 条目
     逐条告警不写出。`export_all()`、ANSYS/Abaqus 文件显式标注刚接不导出到 APDL/Abaqus。
     同时修正第 97 批 KN,MM 夹具的 E 量纲（`200 kN/mm² = 2e11 Pa`，原 2e5 使材料
     刚度放大 1000 倍），真实求解按同一闭式解校核。

     验证：新增 `cases/verify_mct_rigidlink_export.py` 本机 **23/23** / 无内核 **20/20**：
     全 3D/平面 110001/仅平动 1000→001000/仅转动/多从节点 3to4/组名，N,M 与 KN,MM
     往返，来源元数据不泄漏 `.dat`/JSON、`model_copy` 保留，零污染，`*OFFSET`/
     `*ELASTICLINK RIGID`/去标记 CE 不误判，改坐标/改 CE/删 CE/非法 canonical 拒写，
     `export_all` 与 ANSYS/Abaqus 告警；真实 FEM-Eigen 3D 悬臂+1 m 刚臂闭式解
     `u=-0.0191667 m`、`ry=0.003 rad`，原模型与 MCT 往返位移/六分量差 0。
     `cases/verify_mct_rigidlink.py` **13/13**、`cases/verify_mct_offset.py` **9/9**、
     `cases/verify_mct_elasticlink.py` **9/9**、`verify_mct_discrete_roundtrip.py`
     **22/22**、`verify_mct_io.py` **91/91**、`verify_export_formats.py` **34/34**、
     3D 键位 **45/45**、能力矩阵 **461/461**、Midas 差距 **73/73**、对拍报告
     **346/346**、模型文档 **56/56**、工作台 **83/83** 保持通过。

     边界：仅 MCT 导入来源或显式带同格式 `source` 元数据的刚接；来源元数据仅驻内存，
     经 JSON 序列化后丢失；不回写大转动/随动刚臂、`*OFFSET`、`*ELASTICLINK RIGID`
     或一般 CE，不宣称 Midas 本体逐值复跑。

191. **【阶段 2 第一百一十三批：MCT *OFFSET 梁端刚域/节点偏心导出回写（2026-12-23）】**

     第 101 批已把 `*OFFSET` 转为偏移端节点 + 6/12 条刚体 CE，但导出仍只保留
     缩短后的梁并漏掉 `*OFFSET`/刚域 CE，无法回到 Midas 的梁端刚域模型。本批
     在单元与刚域 CE 上保留仅内存来源，校验坐标/端点/CE/外部引用一致后，导出时
     还原原始节点与梁端点并写 `*OFFSET`；不猜测、不破坏已改动模型。

     `model_spec_3d.Element3D` 新增 `source: dict | None`（`exclude=True`，
     `repr=False`），不写 `.dat`、不进 JSON。`midas_link_transfer.beam_offset_to_fem()`
     将 `off.source` 复制到每条刚域 CE；`mct_io._parse_offsets()` 记录每单元
     `{"kind":"mct_offset","elem":..., "type":"GLOBAL/ELEMENT/LOCAL",
     "orig_n1":..., "orig_n2":..., "offset_n1":..., "offset_n2":...,
     "vi":[...], "vj":[...], "di":..., "dj":..., "group":...}`，并附到
     改造后的 `Element3D` 与 CE 上；保留原类型和组名，支持单端/双端、GLOBAL
     六分量与 ELEMENT/LOCAL 标量。

     `export_formats._collect_offsets()` 仅处理带 `mct_offset` 来源的单元和 CE：
     校验 BEAM 类型、当前端点、原始/偏移节点存在与不重合、偏移节点坐标=原节点+
     向量、ELEMENT/LOCAL 标量/向量一致、6/12 条 CE 与 `beam_offset_to_fem()` 重算
     一致；再检查偏移节点没有被其他单元、节点/阶段荷载、边界/弹簧、节点质量、
     弹性连接、刚体连接或其他 CE 引用。任何一项不满足即拒绝该刚域回写并给出中文
     告警，未映射 CE 继续走通用告警。`to_canonical()` 输出 `beam_offsets` 并对
     ANSYS/Abaqus 不生成刚域刚臂作说明，`remaining_ces` 同时扣除 rigidlink 与
     offset 已表达 CE。

     `write_mct_from_canonical()` 校验 `beam_offsets` 后，写 `*NODE`/`*ELEMENT` 时
     移除偏移节点、把梁端点还原为原始主节点，并写 `*OFFSET`（GLOBAL/ELEMENT/
     LOCAL，组名原样）；非法 canonical 条目逐条拒写。含刚域的多阶段模型使
     `_mct_stage_export()` 显式返回“含 *OFFSET 梁端刚域”并回退静态汇总告警；
     `export_all()` 与 ANSYS/Abaqus 文件同步标注刚域未导出。与 `*FRAME-RLS` 可
     共存导出/回读。

     验证：新增 `cases/verify_mct_offset_export.py` 本机 **33/33** / 无内核 **29/29**：
     GLOBAL/ELEMENT/LOCAL、单端/双端、组名、N,M 与 KN,MM、重复往返幂等、与
     `*FRAME-RLS` 共存、无/零偏移零污染、去标记不误判、改原节点/偏移节点坐标、
     改/删 CE、改单元端点、篡改标量、偏移节点被其他单元/荷载/CE 引用及非法
     canonical 逐项拒写。真实 FEM-Eigen 3D 偏移悬臂 2 m 刚域：挠度
     `-P(L-2)³/(3EI)=-0.0085333 m`、固定端 `My=8000 N·m`、自由端 `My≈0`；
     ELEMENT/GLOBAL 原模型与 MCT 往返位移/六分量差 0，双端偏移往返差 0，KN,MM
     导出 N,M 回读求解同解。`cases/verify_mct_offset.py` **9/9**、
     `cases/verify_mct_rigidlink.py` **13/13**、`cases/verify_mct_rigidlink_export.py`
     **23/23**、`cases/verify_mct_elasticlink.py` **9/9**、`verify_mct_io.py` **91/91**、
     `verify_export_formats.py` **34/34**、能力矩阵 **463/463**、Midas 差距
     **74/74**、对拍报告 **346/346**、模型文档 **56/56**、工作台 **83/83** 保持通过。

     边界：仅 MCT 导入来源或显式带同格式 `source` 元数据的刚域；来源仅驻内存，
     JSON 序列化后丢失；不回写大转动/随动刚域、与阶段/预应力叠加，不宣称 Midas
     本体逐值复跑。

192. **【阶段 2 第一百一十四批：MCT *ELASTICLINK GEN/RIGID 导出回写（2026-12-23）】**

     第 99/105 批已支持 `*ELASTICLINK` GEN/RIGID 导入与普通 SPRING→GEN 导出，
     但 RIGID 及 GEN 的 R_SD、iLINK、DR、组名仍丢失，RIGID 被当未导出 CE。
     本批在 SPRING 与 CE 上保留仅内存来源，校验一致后按原行回写。

     `midas_link_transfer.FEMSpring` 新增 `source`，`LinkTransfer.apply()` 写入
     `Element3D.source`；`elastic_link_to_fem(..., source=...)` 将同一来源附到
     生成的 SPRING 与等自由度 CE。`mct_io._parse_elasticlinks()` 捕获原始 iLINK
     （旧无 iLINK 格式为 None）、节点、GEN/RIGID、R_SD 六位、换算到 N/m 与
     N·m/rad 后的刚度、bSHEAR=NO 下的 DRy/DRz 与组名，写入
     `{"kind":"mct_elasticlink","row":..., ...}` 并透传。

     `export_formats._collect_elastic_links()` 按 row 分组，校验节点/类型/刚度/
     R_SD 合法性及逐自由度 SPRING（节点/方向/刚度）与 CE（u_i−u_j=0）是否和元数据
     一致；有效行写入 `canonical["mct_elastic_links"]`，未被覆盖的普通 SPRING 聚合为
     `elastic_links_untagged`，旧 `elastic_links` 聚合保持不变以兼容既有后端。
     修改或删除 SPRING/CE、篡改刚度/组名/RIGID 元数据均拒绝按原行回写并告警，
     对应 CE 进入通用“无法映射”告警。`to_canonical()` 在存在含刚性自由度行时提示
     ANSYS/Abaqus 不生成这些刚接；`remaining_ces` 扣除 rigidlink、offset 与
     elasticlink 已表达 CE。

     `write_mct_from_canonical()` 读取 `mct_elastic_links`（无此键时兼容旧 canonical）
     与 `elastic_links_untagged`：有效行按原 iLINK（缺失/重复时自动补唯一正整数）、
     GEN/RIGID、6 位 R_SD、6 个 SI 刚度、DRy/DRz 与组名写 `*ELASTICLINK`；未标记
     普通 SPRING 继续按旧 GEN 聚合写入；非法 canonical 条目逐条告警不写出。
     `export_all()` 与 ANSYS/Abaqus 文件对含刚性自由度 ELNK 写未导出警告。同步更新
     第 112 批刚接守卫：ELNK RIGID 不再期待通用未映射 CE 告警，而由 `*ELASTICLINK`
     独立回写。

     验证：新增 `cases/verify_mct_elasticlink_export.py` 本机 **37/37** / 无内核
     **34/34**：GEN 21 字段、RIGID、GEN R_SDx=YES、混合 GEN、两行同节点对不合并、
     旧无 iLINK 自动补号、KN,MM 导出 N,M、旧 `elastic_links` 聚合兼容、去标记普通
     SPRING 旧汇总、零污染、改/删 SPRING 或 CE、来源元数据不一致、RIGID 带刚度、
     非法 canonical、`*RIGIDLINK`/`*OFFSET` 不误判、export_all 与 ANSYS/Abaqus 告警。
     真实 FEM-Eigen 3D：TRUSS+GEN 弹簧位移 `P/(EA/L+k)=2.5e-7 m`，RIGID ELNK 悬臂
     `-PL³/(3EI)=-0.0166667 m` 且主从 6 DOF 相等，原模型与 MCT 往返位移/六分量差
     0，KN,MM 同解。`cases/verify_mct_elasticlink.py` **9/9**、
     `cases/verify_mct_rigidlink_export.py` **23/23**、
     `cases/verify_mct_offset_export.py` **33/33**、
     `cases/verify_mct_discrete_roundtrip.py` **22/22**、`verify_mct_io.py`
     **91/91**、`verify_export_formats.py` **34/34**、能力矩阵 **465/465**、Midas
     差距 **75/75**、对拍报告 **346/346**、模型文档 **56/56**、工作台 **83/83** 保持通过。

     边界：仅 MCT 导入来源或显式同格式来源元数据的 GEN/RIGID 连接；来源仅驻内存，
     JSON 序列化后丢失；TENS/COMP 非线性连接、非零 ANGLE、bSHEAR=YES、多自由度耦合
     或 Midas 本体逐值复跑不在此范围。

193. **【缺陷修复：3D CLI 异常处理与失败现场（2026-12-23）】**

     用户反馈 `example_3d_grillage.exe` 反复“运行异常”。根因是
     `example_3d_grillage.cpp::main()` 没有 try/catch：`readModel3D()`、
     `solveModel3DStages()`、模态/屈曲/活载等任意 `std::runtime_error` 在 Windows
     上直接升级为 `abort()` 并阻塞子进程，上层表现为程序异常或 120 s 超时；其他内核
     （`example_mixed`、`cable_solver`、`example_3d_report`、`example_3d_stage_nl`）
     均有受控捕获，因此只有该入口反复异常。

     FEM-Eigen 将主体抽为 `runGrillage()`，`main()` 调用 `setupConsoleUTF8()` 后
     捕获 `std::exception` 与未知异常，向 stderr 输出 `错误: ...` 并返回 1；摘要文件
     打开失败也显式抛错。有效模型的计算顺序与输出保持不变。新增 CTest
     `example_3d_grillage_cli_error`：缺文件与坏节点输入必须在 10 s 内返回 1 且
     stderr 非空。

     BridgeStudio `fem_eigen_3d.py` 统一封装 3D 子进程启动：`TimeoutExpired`、
     `OSError` 与 Windows 异常终止码转为可读错误；主求解与活载/剪切/曲率/BEAM7
     伴随产物启动前统一清理旧文件，`solve_3d()` 不再可能误读上一次 summary。
     `solver_3d.solve()` 在 `spec.run` 抛错时写出 `status=failed` 的
     `run_manifest.json`（solver_key、failure_stage、error_type、限长错误文本、
     分析选项），写清单失败不覆盖原异常。`ui_3d.py` 在失败时显示清单路径；
     `verify_app.py` 对三次三维求解补充 `st.error` 检查，避免“界面报错但 AppTest
     只查 exception 误判无异常”的假绿。`artifact_lineage.atomic_write_text()`
     同时改为随机文件名 + `O_EXCL` 一次打开：Windows 权限拒绝目录下
     `tempfile.mkstemp` 会因 `os.access` 误判而重试 10000 次，现会立即抛错。

     验证：`cases/verify_3d_cli_errors.py` 本机 **20/20** / 无内核 CI **16/16**；
     真实 `example_3d_grillage.exe` 缺文件返回码 1、耗时约 0.02 s，坏节点模型经
     `solve_3d()` 约 0.03 s 返回 `code=1` 与“单元 1 引用了不存在的节点”。
     `verify_solver_3d.py` **72/72**、`verify_nonstage_static_3d.py` **7/7**、
     `verify_reliability_hardening.py` **23/23**、`verify_phase1_contracts.py`
     **29/29**、`verify_app.py` 本机 **126/126** 保持通过；FEM CTest
     `example_3d_grillage_cli_error` 通过。

     边界：本次只修复错误路径、残留产物隔离与诊断留痕，不改变正常模型的力学口径、
     结果哈希或界面计算流程。

194. **【阶段 2 第一百一十五批：MCT `*ELASTICLINK` TENS/COMP 单向连接闭环（2026-12-23）】**

     `mct_io._parse_elasticlinks()` 现消费真实 21 字段 `TENS/COMP` 行：校验
     ANGLE=0、R_SD 全 NO、bSHEAR=NO、DRy=DRz=0、恰好一个正刚度自由度、节点
     存在且不重合；平动/转动刚度按原单位换算到 N/m、N·m/rad，保留 iLINK、组名、
     行序与原始类型。连接定义只进 `ModelSpec3D.mct_tenscomp_links`（`exclude=True`，
     不写 `.dat`/JSON），不伪造成线性 SPRING；与源文件 `*STAGE` 组合直接进入
     errors，避免静默按 GEN 求解。

     `model_spec_3d.validate_model_3d()` 复验元数据；含 TENS/COMP 的模型直接
     `to_dat()` 显式拒绝（防止丢失单向性）。`midas_tenscomp.active_model()` 在
     缺失 SPRING 类型时自动创建并复用材料/实常数，同时把当前活动弹簧号写入
     全激活单阶段的 `activate`。`solver_3d._run_grillage_tenscomp()` / `solve()`
     复用 `solve_tenscomp()` 活动集：每轮用 `example_3d_grillage.exe` 真解，最终
     result/dat 取稳定活动集；`res.meta`/`res.stats`/diagnostics 记录迭代数、激活
     单元、连接映射、伸长量与历史。多阶段、BEAM7、索承路由显式拒绝。

     `export_formats._collect_elastic_links()` 将有效 TENS/COMP 元数据并入
     `canonical.mct_elastic_links`，与 GEN/RIGID 按原 row 排序；
     `write_mct_from_canonical()` 支持原类型、iLINK、6 位 R_SD、6 刚度、DR 与组名
     精确回写，非法条目（多自由度/R_SD/非零 DR）拒写告警；ANSYS/Abaqus 文件与
     warnings 明示不生成非线性连接。MCT 导入面板在 `to_dat()` 被拒绝时给出说明，
     并提示 JSON 工程不保存仅内存元数据。

     验证：`cases/verify_mct_tenscomp.py` 本机 **31/31** / 无内核 CI **23/23**；
     真实 FEM 3D 基准 `EA/L=1e4 N/m`：TENS 拉 `u=0.0272727 m`（1 轮激活）、
     压 `u=-0.3 m`（2 轮脱开），COMP 压 `-0.0272727 m`、拉 `0.3 m`；GEN 背景弹簧
     + TENS 并联受拉 `0.01875 m`、受压脱开 `-0.05 m`，MCT 导出→回读再解一致。
     `verify_mct_elasticlink.py` 9/9、`verify_mct_elasticlink_export.py` 37/37、
     `cases/verify_midas_tenscomp.py` 33/33、`verify_mct_io.py` 91/91、
     `verify_export_formats.py` 34/34、`verify_phase1_contracts.py` 29/29 保持通过。

     边界：仅全局单自由度、无 R_SD/剪切位置、小位移线性静力单荷载工况与单阶段
     全激活梁格；不含 Midas 本体逐值对拍、多自由度耦合、非线性阶段或 JSON 持久化。
195. **【审核收口：源码指纹重冻结 / 独立包同步 / CI 阻断 / 温度剖面形心轴说明（2026-12-23）】**

    对 12/16→12/23 两仓约 80 次提交做只读审核后，按放行范围完成 6 项收口：

    - **指纹与归档**：12/16 起的大批功能开发未重冻结源码基线，归档 45/45 逐字节
      指纹虽全绿但源码状态为 STALE（93 变更 / 73 新增）。在现内核上跑
      `cases/recompute.py --case all`：前 **27/43** 算例（CB01~CB3D23）数值逐项
      复算 PASS；第 28 个起触发单轮批量删除安全阈值（50 次）中断，未重试等价
      批量删除。归档经 `run_all.py check --strict-hash` 确认 **45/45 + 字节指纹 Y**
      完整恢复、未受污染；随后 `source_fingerprint.py --freeze` 重冻结 **527 文件**，
      `run_all.py check --strict-hash --require-fresh-source` **45/45 FRESH**，
      `merge_calcbook.py --all` **46/46**（归档 HTML 零差异）。剩余算例由各专项守卫
      覆盖，不宣称全量 recompute 跑完。
    - **CI 防回归**：`.github/workflows/guards.yml` 第 3/9 步启用
      `--require-fresh-source`（STALE 由仅报告升为阻断）；末尾新增条件化独立包同步
      守卫（仅存在 `BridgeStudio-App/app` 时执行，云端 CI 自动跳过）。
    - **独立包同步**：先用 `git hash-object` 证明 App 中 97 个 `.py` 的 blob 全部来自
      BridgeStudio 历史提交、无私有改动（12/14 旧快照），再执行
      `cases/sync_independent_pkg.py`：`--check` **127/127**（前端 115/115 + 求解器
      12/12），`cases/verify_independent_pkg_sync.py` **39/39**。
    - **温度剖面形心轴**：`temperature_profile.hpp::integrateTempProfile` 的弯矩参考轴
      为 `*TEMP_SECTION` 宽度剖面形心 `yc=H/2−zc`（无剖面时退化为等效矩形、形心即
      几何中心 `H/2`，与旧 400 中点积分等价）。`test_2d.cpp` 补非对称宽度剖面闭式
      锚点 + 「不等于绕 H/2」反例（**221/221**），`使用说明.md` §3.5 与 FEM
      `CHANGELOG.md` 同步写明。
    - **C++ 小修**：`example_3d_grillage.cpp` 补 `#include <stdexcept>`；
      `tests/check_grillage_cli_error.cmake` 改用 `${WORKDIR}/grillage_cli_error`
      独立子目录避免并行 ctest 争用固定文件名（CTest 通过）。
    - **未跟踪产物**：FEM-Eigen 两处运行残留（`combo_case_summary.txt`、
      `uc01_cantilever_z.report.txt`）与 `reference/` 正式冻结证据重复或无关，已清理
      并在 `.gitignore` 精确忽略，不碰其他 benchmark 的 `*.report.txt` 归档惯例。
    - **守卫复核**：`verify_capability_matrix` 467/467、`verify_3d_cli_errors` 20/20、
      `verify_temperature_gradient` 54/54、`verify_app` 126/126、`verify_mct_io` 91/91、
      `verify_load_combination` 24/24、`verify_staged_action_combinations` 70/70、
      `verify_optin_reachability` 155/155、`verify_stability_ansys` 28/28、
      `verify_stability_3d` 30/30、`verify_completion_stability_3d` 100/100、
      `verify_b_class_spec` 235/235、`verify_stage_tension_3d` 177/177。
196. **【第三方审核建议落地：2D/3D 输入守卫、求解诊断与校核状态语义（2026-12-23）】**

    按外部 AI 审核与本轮复核结论，只落地**正确性守卫与报告口径**，不改默认
    数值路径、不发默认并发组合、不动黄金值：

    - **2D 输入身份守卫**：`fem_2d.cpp::readModel2D` 的 `*NODE` 拒绝重复编号与
      非有限坐标，`*EN` 与旧式 `*ELEMENT` 拒绝重复单元编号，行为与 3D 对齐
      （此前重复节点后写覆盖坐标、重复单元叠加刚度且退出码 0）。
    - **宏展开上限与错误提升**：2D `fem_2d.hpp::expandLines` 增加 `*DO`
      展开次数上限 100000 / 展开行数上限 200000；3D `fem_3d.hpp` 的 `*DO`
      语法错误、多余/缺失 `*ENDDO`、非法循环体改为抛错，并加同样上限，
      不再只写 stderr 警告后继续。
    - **残差与后端诊断**：`solveRelativeResidual3D` / `linearResidual3D`
      统一一次求解与 `Factorization3D`（含 `solveMulti`）的残差判据；
      非线性 Newton 的试探切线由外层平衡残差收敛判定，构造时显式
      `enforceResidual=false`，避免把病态试探步误判为硬错误。
      `SolveDiagnostics3D` 记录实际后端/回退原因/最大相对残差/回代次数，
      `example_3d_grillage.cpp` 写入 `<stem>_summary.txt` 的 `solver info`
      段，`fem_eigen_3d.parse_summary` 解析进 `solver_info`、
      `solver_3d.solve` 并入 `res.meta` 与报告诊断。
    - **校核状态与报告口径**：`run_nl.py` / `verify_app.py` / `solver_3d.py`
      改用 `Check.status` 统计（`info` 含 `ok=False` 的「没做」不混入通过数，
      保留 `Check.passed` 兼容既有守卫）；主界面旧组合表与 `combination.py`
      文档明确标注「分量包络上界（非同一车辆位置的并发设计值）」；
      3D 线性含 CABLE 时诊断写明「按可压桁架计算」。
    - **测试与基线**：FEM-Eigen 新增 `test_input_guard_2d.cpp`（CTest
      `input_identity_and_macro_guard_2d`）并扩展 3D 守卫测试，CTest **57/57**；
      `tests/benchmark/beam_arch/compare_beam_arch.py` 的 BUILDERS 过时计数
      12 格/6 kind 更新为 13 格/7 kind（beam7 建造器）；`verify_temp_profile.result`
      基线按第 73fe292 次温度剖面形心轴口径重冻结（相对差 9.81e-6，
      与本轮输入守卫无关）。BridgeStudio 新增 `cases/verify_input_guards.py`
      **28/28**（离线源码/解析锚点 + 真实 exe 故障注入）并加入 CI。
    - **仍不做（本条范围）**：默认打开并发状态影响线、默认组合/应力/承载力
      改走并发状态、自然语言推断字段强制确认页、γ_G 有利分支、MCT 工程 JSON
      持久化与图形建模。其中前四项已于第 197 条落地，其余留待后续。

197. **【第三方审核建议落地：默认并发设计组合、推断确认门与 MCT 试算路由（2026-12-24）】**

    在第 196 条「不改默认数值路径与黄金值」的纪律下，把默认设计口径从
    「分量包络上界」升级为「同一加载位置的并发设计值」，`.dat` / `.result` /
    兼容包络表与 `res.diagnostics` 逐位不变：

    - **默认完整状态影响线**：`solve_2d.solve_2d` 的 `live_state_influence`
      默认 `None`（尽力而为）：有 `example_influence.exe` 即追加
      `--live-state-influence` 并解析 `<stem>_live_state.txt`；缺 exe / 缺文件
      诚实降级写 `res.live_state` 与 `res.concurrent_combos` 的 status，
      不污染 `res.diagnostics`。显式 `True` 仍为硬要求（缺产物报错），
      显式 `False` 完全不请求。
    - **默认并发组合与 γ_G 分支**：新增
      `live_state_concurrent.default_concurrent_combinations` /
      `concurrent_combo_tables` / `concurrent_section_states`，以成桥态 G
      单值 + 汽车 Q 完整并发状态（N/My/Vz 同位置同时积分）产出基本/频遇/
      准永久三条 `CombinationRule`；基本组合 γ_G 同时枚举 1.2（不利）与
      1.0（有利）、γ_Q=1.4 含冲击，频遇/准永久 ψ1=0.7 / ψ2=0.4 不计冲击。
      结果存 `Solve2DResult.concurrent_combos`，界面首表展示并发设计值，
      旧 `combination.beam_combinations` 保留为「分量包络上界」对照。
    - **2D 应力/承载力消费并发状态**：`strength_2d.evaluate` /
      `capacity_2d.evaluate` 增 `use_concurrent`（`solve_2d` 在 opt-in
      验算时传入 True）；并发状态可用时逐完整状态调用
      `section_strength.check` / `check_capacity`，不再拼 N×My×Vz 或
      M±/V 角点，并在表注写明 `basis=concurrent_state`；缺并发状态时
      回退旧包络并标 `component_envelope_upper_bound`。
    - **自然语言推断确认门**：`app.py` 在「解析诊断」中列出所有推断/默认
      字段并要求勾选确认，`nl_solve_gate` 约束全部三个求解按钮
      （单梁 / 2D 桥型 / 3D），换描述或模型时重置确认。
    - **MCT 试算与降级**：`ui_3d.py` 三处导入试算改走
      `solver_3d.detect_kind` 按模型内容路由（不再写死 `grillage3d`）；
      `mct_io.py` 未设刚度 `*ELASTICLINK` 自由度明确写明「可能比 Midas
      更柔、线性响应不可直接等同原模型」，降级说明随 `imp.notes` 进入
      导入工程 JSON。
    - **守卫与 CI**：新增 `cases/verify_default_concurrent_combo.py`
      **30/30**（γ_G 有利/不利反例 + 真实 NL02 并发对拍 + 确认门与路由锚点）
      并注册 CI；`verify_strength_2d` 169/169、`verify_capacity_2d` 272/272
      源码锚点同步放宽为接受新增可选参数。
    - **仍不做（须单独放行与重冻结）**：默认组合纳入温度/沉降/风/疲劳/抗震，
      计算书 HTML 并发组合章与封面作用清单同步重冻结，2D 配筋/牌号写入
      工程文件，MCT 工程 JSON 持久化刚域/单向连接语义，PSC 闭环与图形建模。

198. **【第三方审核建议落地：作用清单/未验清单、计算书重冻结、工程属性持久化、PSC 闭环与图形建模（2026-12-24）】**

    用户显式放行默认路径与冻结基线；本条按审核意见继续推进六项，仍保持
    `.dat` / `.result` / 冻结归档报告文本与字节指纹逐位不变，**只对实时
    计算书 HTML 与合流归档 HTML 按新口径重冻结**：

    - **默认组合纳入温度/沉降/风/疲劳/抗震**：新增
      `default_action_scope.py`，以 G/Q/T/S/W/F/E 七类作用清单与未验清单
      披露实际计入范围；模型显式定义顶层温度时自动调用
      `action_combinations_2d.solve_action_combinations_2d` 产出 JTG 基本/
      频遇/准永久完整状态扩展并发组合，沉降与风可经
      `solve_2d(extra_variable_actions=...)` 并入；F（疲劳）与 E（抗震）在
      2D 线性静力链无通道，一律 `not_supported` 进未验清单，不混入通过统计。
      真实温度剖面样例产出 40 梁端截面、4 条 JTG 规则。
    - **计算书 HTML 并发组合章与封面作用清单同步重冻结**：
      `export_html.write_2d_html` 增加并发设计组合章、设计作用清单与未验
      清单章、封面作用清单与 PSC 闭环章，旧「规范组合（控制弯矩）」表
      明确标为「分量包络上界」对照；`report_3d.py` 封面按实际口径列出
      已计入项与未验项；`cases/merge_calcbook.py` 增加封面作用清单章，
      46 份归档 `*_calcbook.html` 已重生成，冻结报告与 golden SHA 未动。
    - **2D 配筋/牌号写入工程文件**：`ModelDoc.design_attributes` 随工程
      JSON v2 顶层持久化（不进 `content_sha256` 数值身份），保存再打开后
      经 `_apply_design_attributes` 挂回 `RebarSpec2D` 与材料 grade/kind；
      `app.py` 配筋/牌号控件从工程文件恢复并写回，无效引用显式报错。
    - **MCT 工程 JSON 持久化刚域/单向连接语义**：新增 `mct_semantics.py`，
      `ImportedProject` 顶层带版本化 `mct_semantics`，采集并恢复
      `Element3D.source`（*OFFSET）、`ConstraintEquation3D.source`
      （*RIGIDLINK）、`mct_tenscomp_links` 与 `dof_placeholder` 角色；
      `model_dump()` 与 `.dat` 契约不变，TENS/COMP 与 *STAGE 冲突显式标记。
    - **PSC 闭环与图形建模**：新增 `psc_closed_loop.py`，把分项损失同批
      明细、成桥态 `final_beam` 与运营并发组合串成张拉/成桥/运营三阶段
      可追溯应力链，复用 `section_strength` 的 JTG 3362 应力/承载力判据；
      裂缝宽度、钢束-混凝土协同与疲劳明确进未验清单，不宣称施工图签章。
      新增 `graphical_modeling.py` 提供模型树、节点/网格捕捉、钢束折线
      绘制与施工阶段动画（纯 SVG/HTML），在 `ui_workbench.py` opt-in 展示。
    - **守卫与 CI**：新增 `cases/verify_action_scope.py` **21/21**、
      `verify_design_attributes.py` **9/9**、`verify_mct_semantics.py`
      **11/11**、`verify_psc_closed_loop.py` **13/13**、
      `verify_graphical_modeling.py` **11/11**，全部注册 CI。
    - **边界**：风/疲劳/抗震仍未建立对应物理效应通道，只能列入未验清单；
      2D 线性索按可压桁架计算（G22）；图形建模不是 Midas 级交互式 CAD；
      PSC 无钢束-混凝土协同与裂缝宽度计算，不替代施工图签章计算书。

199. **【阶段 B 默认口径收口：2D 默认应力/承载力、命名沉降自动并入、3D 并发与挠度口径（2026-12-24）】**

    按推荐顺序推进审核 §7 阶段 B 剩余主链项；保持 `.dat` / `.result` /
    兼容包络表 / 冻结归档报告文本与字节指纹逐位不变，仅 GUI 默认选项与
    实时校核口径改变：

    - **2D 默认打开应力与承载力**：`app.py` 的 `strength2d_opt` /
      `capacity2d_opt` 默认 `True`（仍可手动关闭），`axialcapacity2d_opt`
      保持默认 False；配筋/牌号缺失时两章仍整章中文拒绝、不补零。
      `ModelDoc.solve` / `solve_2d` 的函数签名默认值保持 False，故严格回归
      与归档黄金值不受影响。
    - **命名沉降自动并入默认组合**：`BridgeSpec` 新增 Python-only
      `settlement_actions: list[SettlementActionDef]`（不写 `.dat`）；
      `default_action_scope` 新增 `_settlement_action`，与顶层温度一样默认
      自动转为 `SettlementAction2D` 并入 JTG 完整状态扩展并发组合；显式
      `extra_variable_actions` 传入 S 时不重复叠加。W/F/E 仍无物理通道，
      列未验清单。
    - **3D 并发组合与挠度口径对齐**：新增 `concurrent_3d.py`，通过
      `action_combinations_3d.solve_action_combinations_3d` 与
      `iter_concurrent_vectors`（与 `combine_state_envelope` 数值同源）产出
      N/My/Vz 同加载位置的并发设计值；`solver_3d.solve` /
      `ModelDoc.solve` 增 `concurrent_3d=False`（GUI 默认 `True`），
      `result_3d._checks_strength` / `_checks_capacity` 逐并发状态调用
      `section_strength.check*`；关闭时明确标注「分量包络上界」。
      `_checks_grillage` 的结构总长 L/600 条目改为 `info` 量级对照，
      车道活载 L₁/600 保留为条文判定。
    - **守卫与 CI**：`verify_action_scope.py` 27/27、
      `verify_concurrent_3d.py` 15/15，均注册 `.github/workflows/guards.yml`。
    - **Midas 施工图级对拍（受阻，未宣称完成）**：新增在线入口
      `cases/verify_midas_continuous_beam_design.py`（CB01/CB02/CB03 连续梁，
      不注册 CI）。本机 Midas Civil NX 云端 API 返回 `404 client does not
      exist`（GUI 未运行 / 客户端未连接），脚本如实返回退出码 2（BLOCKED）；
      内力/位移/支座反力施工图级对拍与并发组合/挠度逐值对拍均待 Midas
      GUI 在线后执行，不把「Midas 没算出来」写成「已对齐」。

200. **【Midas 连续梁施工图级在线对拍：单工况 + 设计组合 + 活载挠度（2026-12-25）】**

    用户启动 Midas Civil NX GUI 并确认 API 连接后，按第 199 条预留的两个
    在线入口实跑（均不注册 CI，离线返回退出码 2 / BLOCKED）：

    - **`cases/verify_midas_continuous_beam_design.py`**：CB01 两跨 /
      CB02 三跨 / CB03 自重，共 **3/3 PASS、1069 项逐值对拍、bad=0**，
      最差相对偏差 `1.67e-6`；覆盖位移、支座反力、梁端内力（I[1] 与
      1/4、2/4、3/4 截面；节点化 FEM 参考同源）。
    - **`cases/verify_midas_design_combination.py`**（新增）：以
      `midas_case_export.nodalize` 把原模型自重+均布荷载折算为一致节点力 G，
      叠加跨中汽车等效节点力 Q；BridgeStudio 侧用
      `solve_action_combinations_2d` 求并发设计状态（基本组合 γ_G=1.2/1.0、
      γ_Q=1.4、频遇 γ_Q=0.7），Midas 侧用 `/db/STLD` + `/db/CNLD` 建
      DL/LL/ULU/ULF/FREQ 五个等效组合节点荷载工况，一次 `/doc/anal` 后逐工况
      读 `/post/table` 比对位移、反力、梁端内力。结果 **3/3 PASS、
      4340 项逐值对拍、bad=0**，最差相对偏差 `1.40e-4`；并发组合包络
      一致性 True，活载最大竖向挠度（CB01/CB03 1.48 mm ≤ L₁/600=33.33 mm；
      CB02 1.27 mm ≤ 50.00 mm）均满足。报告落盘
      `out/midas_design_combo/design_combo_report.json`。
    - **边界（如实保留）**：Midas 侧重建的是等效组合节点荷载工况（线弹性
      下与原生线性组合代数等价），非 Midas 原生荷载组合表或原生移动荷载
      包络；Q 为一个固定布置状态，不主张覆盖 JTG 车道全包络。施工/非线性
      路径仍未做 Midas 数值对拍，PSC 施工图签章计算书边界不变。

201. **【阶段 C 第一组：线性三维 CABLE 只受拉（G22）+ JTG 3362 §6.4 RC 裂缝宽度（2026-12-25）】**

    按「按推荐顺序完善」与「继续」推进推荐清单阶段 C/D 第一组，两项均默认
    opt-in、既有 `.dat`/`.result`/冻结归档与默认 HTML 逐位不变：

    - **G22 线性三维 CABLE 只受拉受压退出**：`ModelSpec3D.cable_tension_only`
      导出 `*CABLE_TENSION_ONLY [MAX_ITER=...] [TOL=...]`；FEM-Eigen
      `solveModel3D()` 活动集迭代按 `cableAxialForce3D()` 判激活 CABLE 轴力，
      受压退出刚度/等效荷载/初应变后重解，单调删刚度至无受压索；结果摘要
      输出 `tension_only / rounds / deactivated / min_active_n`。`solver_3d.py`
      把摘要里被通用解析器转成浮点的索号/轮数规范回整数，联动
      `converged/iterations`，并用活动集诊断替换「按可压桁架计算」旧措辞。
      含垂度 `W=`、无应力索长 `L0=`、`*STAGE`、`cable_bridge` 或无 CABLE 单元
      显式拒绝并路由 `cable_stayed`。FEM-Eigen CTest **58/58**（新增
      `cable_tension_only_active_set_3d`）、`cases/verify_cable_tension_only.py`
      **19/19**（三索汇交闭式：受压索 2 退出后水平位移翻倍至 500/EA；
      两轮收敛、最小激活轴力 500 N）。
    - **JTG 3362 §6.4 RC 受弯最大裂缝宽度**：新增 `crack_width_3362.py`，
      以作用频遇组合并发设计状态算 σss、准永久组合算 C2，按
      `Wcr=C1·C2·C3·(σss/Es)·(c+d)/(0.30+1.4ρte)` 与表 6.4.2 限值验算；
      `c>50` 截断为 50、`ρte` 截断 [0.01,0.10]、Es 查 `code_material.rebar`；
      `RebarSpec2D` 增 bar_diameter/cover/rebar_surface/exposure_class/
      member_type 五个 Python-only 字段（不进 `.dat`），GUI 默认开启裂缝章，
      缺 d/c/牌号整章中文拒绝；`solve_2d(..., crack_width=False)` 默认关闭，
      `ModelDoc.solve(crack_width_2d=...)` 与 `export_html.py` 接入；
      `psc_closed_loop.py` 未验清单收窄为「B 类 PSC 裂缝宽度验算」
      （§6.4.4-11 需 N_p0/e_p/M_p2，不以 RC 公式或应力比替代）。
      `cases/verify_crack_width_3362.py` **21/21**。
    - **边界（如实保留）**：线性只受拉路径不含垂度/Ernst/几何非线性，未与
      Midas `TENSTR` 逐值对拍（`cases/midas_feature_gap.md` §7.8 同步更新）；
      RC 裂缝宽度无 Midas 逐值对拍，B 类 PSC 裂缝宽度、钢束-混凝土协同与
      次内力分离、PSC 疲劳、反应谱/时程抗震物理通道仍未开展。
    - **终验**：能力矩阵 **471/471**；源码指纹重冻结 547 文件（FEM HEAD
      82f65de / Studio HEAD c9030a6，aggregate ff6d1049727b6503）；
      严格回归 **45/45 FRESH**；独立包同步并复核 **39/39**；Midas 施工图级
      在线对拍（第 200 条）结果不变。

202. **【阶段 C 第二组：地震等效静力物理通道与 JTG 抗震组合（2026-12-25）】**

    第 201 条边界中「反应谱/时程抗震物理通道仍未开展」由本条补齐（仅 3D
    opt-in，不改变既有 `.dat` / 模态段 / 归档报告任何字节）：

    - **内核 Mφ 惯性力向量输出**：`FEM-Eigen` 新增 `*SEISMIC_EQUIV` opt-in 标志，
      `modal_output_3d.hpp::formatModalSection3D` 在该标志下于模态段 `S` 行后
      追加 `Q <i> <node> <q1..q6>` 行输出 `(M·φ)` 全 6 自由度分量。由
      `Kφ=ω²Mφ` 保证等效静力恢复力 `p=ω²q·Mφ` 与内核 K/M 完全同源；默认关闭
      时模态段逐位不变。新增 CTest `seismic_equivalent_inertia_3d`
      （`test_seismic_equiv.cpp`），验证 Q 行与 `M·φ` 逐分量一致、φᵀ(Mφ)=mnorm、
      自由自由度残差 `‖Kφ−ω²Mφ‖/‖Kφ‖<1e-6` 与默认无 Q 行。
    - **等效静力地震荷载与 JTG 组合**：`ModelSpec3D.seismic_equiv` 导出
      `*SEISMIC_EQUIV`（要求同时声明反应谱/时程工况）；新增
      `seismic_combination.py`：反应谱按 `p_i=Γ_i·Sa_i·Mφ_i` 逐阶 SRSS/CQC
      组合荷载幅值，线性时程按 `p(t)=Σ ω_i²·Γ_i·q̄_i(t)·Mφ_i` 逐分量取
      `max|p|`；工况按 `LoadDeltaAction3D(key="E", category="seismic")` 送入
      `action_combinations_3d` 在真实 3D 模型上求六分量完整状态，按
      JTG/T 2231-01—2020 §3.6.1/3.6.2 与永久标准值组合（系数 1.0、不计汽车
      活载、支座等连接构件验算可计 50% 均匀温度），§5.1.3 三向效应逐分量
      SRSS `E=sqrt(E_X²+E_Y²+E_Z²)`，输出 `G±E` 逐梁端包络与两张报告表。
      `modal_3d.py` 解析 Q 行、缺 Q 行显式拒绝（不退化集中质量近似或应力比）；
      `default_action_scope.build_action_scope` 接收 `seismic_result` 后 E 由
      `not_supported` 转 `included`，未算时仍列未验清单；E 依据更正为
      JTG/T 2231-01—2020（原写 JTG 2230-2011 编号有误）。
    - **界面与报告可达性**：`workbench_config.py` 动力页新增
      `seismic_equiv` 开关与两张地震表键；`ui_workbench.py::_tab_dynamic` 增
      3D opt-in 复选框；`ModelDoc.solve()` 3D 分支在开启时自动挂 `res.seismic`，
      `result_3d.SolveResult.tables()` 出「地震等效静力工况汇总 / 逐梁端地震
      组合六分量效应」两张表；`solver_3d.py` 增诊断提示（默认不出现）。
    - **守卫与终验**：`cases/verify_seismic_combination.py` **29/29**（SDOF
      反应谱 `p=m·Sa`、无阻尼阶跃时程峰值恢复力 `2·m·ag` rel=1.2e-6、缺 Q 行
      与不同源拒绝、三向真跑端到端、作用清单 E 转 included、ModelDoc 与工作台
      闭环）；FEM-Eigen CTest **59/59**；受影响守卫批次全绿（能力矩阵
      **473/473**、Midas 差距 **76/76**、工作台 UI **83/83**、作用清单
      **27/27**、动力后处理 **32/32**、`verify_workbench_ui` 断言同步兼容第
      201 条 `crack_width` 参数）；源码指纹重冻结 550 文件（FEM HEAD de86e16 /
      Studio HEAD c1ffd92，aggregate 3068cb0fdaf73154）；严格回归
      **45/45 FRESH**；计算书合流 **46/46**；独立包同步并复核 **39/39**。
    - **边界（如实保留）**：设计谱 Sa 由用户给定、不查 JTG 设计反应谱表；
      不含 γ_RE、E1/E2 重要性系数、支座/墩柱延性与能力保护验算、多点激励、
      行波、SSI、动水压力与塑性铰；未与 Midas 反应谱/地震组合逐值对拍，
      不替代施工图抗震设计或 Midas 抗震计算书（`能力边界矩阵.md` 标 3D=P，
      `cases/midas_feature_gap.md` §7.9 同步登记）。

  - **第 203 条（2026-12-26，阶段 C 第三组：2D TENDON 协同主/次弯矩分离与
    B 类 PSC 裂缝宽度，opt-in）**
    - **缺口定位**：FEM-Eigen 2D 内核 `*PRESTRESS ... METHOD=TENDON` 早已实现
      `CABLE` 筋单元 + `RIGID_PIN` 销接刚臂 + `istrn=Pe/(Ep·Ap)` 初应变协同
      （`fem_2d.cpp::processPrestress`），但 BridgeStudio 从未把「仅预应力」工况
      的次内力分离出来，导致 JTG 3362 §6.4.4-11 B 类 PSC 裂缝宽度所需的
      `N_p0 / e_p / M_p2` 长期缺失。本组不改内核、不改默认数值路径。
    - **次内力分离（`psc_secondary_2d.py`）**：克隆同一次模型，清空全部外荷载
      （`*CLOAD` / `*ELEMENT_LOAD` / `*SELF_WEIGHT` / `*TEMPERATURE` /
      `*ELEMENT_TEMPERATURE` / `*TEMP_PROFILE` / `gravity=0`），保留 TENDON 束、
      初应变、截面与约束，真跑 `example_mixed.exe` 得原梁端弯矩 `M_r` 与自动
      `CABLE` 协同轴力 `N_p`；按内核同源束线几何重建逐段偏心 `e_pn`，按
      JTG 3362 §6.1.6 条文说明逐梁端分离 `M_1=−N_p·e_pn`、
      `M_p2=M_r−M_1`。静定梁 `max|M_p2|/max|M_r|=1.70e-8`（数值舍入级），
      两跨连续梁 `max|M_p2|=3549.6 kN·m`、`N_p=2952.0 kN ≠ P=3000 kN`
      （真协同变形）；`METHOD=EQUIV`、阶段束与无束显式 `not_supported` /
      `not_applicable`。
    - **B 类 PSC 裂缝宽度（`crack_width_3362.py::_evaluate_psc`）**：按
      §6.4.4-11 `σss=[Ms±Mp2−Np0(z−ep)]/[(Ap+As)z]`、§6.4.4-12
      `e=ep+(Ms±Mp2)/Np0`、§6.4.4-5 `z=[0.87−0.12(1−γ'f)(h0/e)²]h0≤0.87h0`、
      §6.4.3 `Wcr=C1·C2·C3·(σss/Ep)·(c+d)/(0.30+1.4ρte)` 与表 6.4.2 按束种
      选列（预应力螺纹钢筋 / 钢丝钢绞线）；`M_p2` 取同批 `res.psc_secondary`
      或 `psc_crack.Mp2` 显式值；`RebarSpec2D.psc_crack` 为 Python-only 契约，
      缺 `d/c/牌号/Ap/Ep/Np0/ep/束种/Mp2` 任一项整章中文拒绝，不以 RC 公式或
      应力比替代；σss≤0 时 W_cr=0；RC 路径逐位不变，并修复 `best["w_cr"]`
      历史键名笔误（多频遇状态时触发）。
    - **接入与可达性**：`solve_2d(psc_secondary=...)`、`ModelDoc.solve`、
      `app.py` 2D 求解页新增 opt-in 复选框（默认关闭）；`export_html` 在启用时
      渲染次弯矩表、协同束力表与 B 类裂宽表，默认输出空串不变。
    - **守卫**：`cases/verify_psc_secondary_crack.py` **30/30**（静定/连续梁、
      逐端 `M_r=M_1+M_p2`、协同束力、拒绝口径、§6.4.4-11/12/5 独立复算、
      表 6.4.2 按束种选列与 V 类禁止、逐项缺参拒绝、端到端自动供 `M_p2`、
      HTML 默认/启用、RC 路径回归）；`verify_crack_width_3362.py` **21/21**；
      受影响守卫批次全绿（能力矩阵 **475/475**、Midas 差距 **76/76**、工作台
      UI **83/83**、PSC 闭环 **13/13**、TENDON PSC **35/35**、作用清单
      **27/27**）。
    - **边界（如实保留）**：仅 2D 非阶段 `METHOD=TENDON` 线性静力；不含
      时变次内力重分布、阶段束协同、A 类/全预应力抗裂与 PSC 疲劳；未与
      Midas 原生次弯矩或裂缝宽度逐值对拍，不替代施工图 PSC 签章计算书
      （`能力边界矩阵.md` 标 2D=P，`cases/midas_feature_gap.md` §7.10 同步登记）。

204. **Midas 原生荷载组合表 `/db/LCOM-GEN` 在线逐值对拍（2026-12-26，阶段 D）**：
    - **背景**：`verify_midas_design_combination.py`（4340 项、3/3 PASS）在
      Midas 侧重建的是等效组合节点荷载工况，不是原生组合表；本条把原生
      `/db/LCOM-GEN` 的契约层与在线对拍入口补齐，仍不升格为 Y。
    - **离线契约层**：新增 `midas_native_combination.py`，按官方
      `Load Combinations - General` 构造/回读 `Assign`/`vCOMB`，`LCNAME` 与
      `/db/STLD` 逐字相同且不带 `(ST)`；`from_case_factors` 与既有
      `COMB_FACTORS` 同源，ULU=1.2DL+1.4LL、ULF=DL+1.4LL、FREQ=DL+0.7LL；
      `result_case_names` 按 `(CB)` → 无后缀 → `(ST)` 探测组合结果表查询键。
      拒绝空表、非法 iTYPE/KIND/ACTIVE、空/重复组合名、带 `(ST)` 的 LCNAME、
      NaN/Inf 系数与非 Add 组合回读。离线守卫
      `cases/verify_midas_native_combination.py` **27/27**（CB01 真跑 558 项
      线性叠加 worst_rel=5.00e-7，`.dat` 6 位有效数字），已注册 CI。
    - **NX 2026 实测口径（补录坑清单）**：旧端点 `/db/LCOM` 返回 404；真实
      通用组合表为 `/db/LCOM-GEN`，POST 顶层 `Assign`、GET 按编号
      `/db/LCOM-GEN/<NO>` 回读顶层 `LCOM-GEN`；General 组合结果表键为
      `ULU(CB)` / `ULF(CB)` / `FREQ(CB)`。
    - **在线对拍（3/3 PASS）**：`cases/verify_midas_native_combination_live.py`
      （不注册 CI，未连接返回 BLOCKED 2）只建 `DL`/`LL` 静力工况 +
      `/db/LCOM-GEN` 原生组合表，逐编号回读分项系数后 `/doc/anal`，
      逐组合读 DISPLACEMENTG/REACTIONG/BEAMFORCE 与 FEM 逐值比对：
      CB01 747 项（worst 6.79e-7）、CB02 1110 项（worst 1.04e-6）、
      CB03 747 项（worst 1.404e-4），合计 **2604 项、bad=0**，
      报告 `out/midas_native_combo/native_combo_report.json`。同日复核既有
      `verify_midas_continuous_beam_design.py`（3/3、1069 项、worst 1.67e-6）
      与 `verify_midas_design_combination.py`（3/3、4340 项、worst 1.40e-4）
      均 PASS。
    - **边界（如实保留）**：仅 Add（iTYPE=0）线性组合；不含 Midas 原生移动
      荷载包络、Envelope/ABS/SRSS 组合、原生组合设计验算与阶段/非线性路径
      逐值对拍；Q 为固定布置的等效节点力，不主张覆盖 JTG 车道全包络；
      `能力边界矩阵.md` 标 2D=P，`cases/midas_feature_gap.md` §7.11 同步登记。


205. **Midas 反应谱 `/db/SPFC` + `/db/SPLC` 官方契约层与在线阻塞证据（2026-12-26，阶段 D）**：
    - **背景**：第 202 条已补 3D 抗震等效静力物理通道，但 §7.9 明确「未与 Midas
      反应谱/地震组合逐值对拍」；`midas_dynamic_transfer.py` 此前只做 Midas
      导出数据→FEM 工况转换，不构造 Midas payload。本条按第 204 条同样节奏
      固化官方 schema 契约层，并如实登记在线阻塞，不升格为 Y。
    - **官方 schema 契约层（离线，opt-in）**：`midas_dynamic_transfer.py` 新增
      `build_spfc_payload` / `parse_spfc_payload` / `build_splc_payload` /
      `parse_splc_payload`。按 NX 2026 实测字段构造 `/db/SPFC` User Type
      （`iTYPE=1` 归一化 `Sa/GRAV`、`iTYPE=2` 绝对加速度 m/s²、`aFUNC` 谱点）
      与 `/db/SPLC`（`DIR`/`PMFT`/`aFUNCNAME`/`COMTYPE`/CQC `CQCRATIO`），
      兼容 GET 顶层 `SPFC`/`SPLC` 与 `iTYPE=2` 回读 `GRAV=0` 的实测差异；
      周期重复、非法 iTYPE/COMTYPE/DIR、空谱/空函数名、非有限值显式拒绝。
      离线守卫 `cases/verify_midas_spectrum_payload.py` **38/38**（含在线证据
      锁定 5 项），已注册 CI。
    - **NX 2026 在线实测与阻塞（不写成 PASS）**：`cases/verify_midas_response_spectrum_live.py`
      （不注册 CI，未连接退出码 2）干净建 CB01 模型后写入 SPFC/SPLC 并逐项
      回读一致；写入特征值控制 `/db/EIGV`（实测 `/db/EIGV-M1` 为 404）后，
      `/doc/anal` 或返回 `Analysis is not allowed.`，或虽返回 `command complete`
      但 `/post/table` 无任何结果（连 `DL(ST)` 也空）；`DELETE /db/EIGV` 后
      静力分析立即恢复（21 行位移结果）。证据落盘
      `out/midas_response_spectrum/spectrum_live_report.json`：
      `status=BLOCKED_BY_MIDAS_ANALYSIS`、`verdict=NOT_COMPARED`，退出码 2。
      坑清单补录 `pitfalls.md` §30。
    - **边界（如实保留）**：Midas 反应谱本体逐值对拍、FEM 3D 质量矩阵与 Midas
      质量口径对齐、地震组合与线性时程 Midas 本体结果仍全部未验；不宣称
      FEM≡Midas 动力一致，不替代施工图抗震设计或 Midas 抗震计算书。

206. **外部审核 P2 细项收口：`capability()` 异常诊断与斜拉桥 Word 结论口径（2026-12-26）**：
    - **背景**：外部第三方审核 P2 明确两条口径/鲁棒性缺陷：①
      `model_doc.capability()` 捕获全部异常后把三维求解标成不可用，界面看不到
      原始失败原因；② 斜拉桥 Word 结论以恒载成桥态最小索力安全系数写出
      「满足规范」，同时声明本计算仅含恒载成桥态，两处自相矛盾。本条按
      「不吞异常、不夸口径、默认零污染」原则收口。
    - **`capability()` 诊断（不改 bool 契约）**：`model_doc.py` 新增
      `capability_diagnostics()`，返回最近一次判定的只读副本
      `{"ok", "stage", "error_type", "error", "detail"}`；`capability()` 仍
      返回纯 `dict[str, bool]`，3D 分支的 `detect_kind` / `capabilities` /
      `capabilities:stage_nl` 失败不再静默吞掉，阶段、异常类型与原始消息全部
      写入诊断，每次判定重置避免旧异常残留。`ui_3d.py` 在「内核不可用」分支
      显式显示原始失败原因，不再把建模/导入异常统一伪装成「未找到内核」。
    - **斜拉桥 Word 结论口径**：`report_docx.py` 第 5.3 节与第 7 章结论把
      `sf_min ≥ CABLE_SAFETY_MIN` 限定为「恒载成桥态单工况量级判据」，
      明确「不构成规范验算结论，活载、温度、风、地震及施工阶段索力波动尚未
      计入，施工图阶段须另行组合验算」；表内结论列改为「恒载态通过 /
      恒载态不满足」，删除「满足规范不小于」「安全系数满足 JTG」
      「已满足全部校核」三处绝对表述。
    - **守卫与边界**：新增 `cases/verify_capability_diagnostics.py` **23/23**
      （故障注入三条异常路径、UI 接线、真实 `_Writer` 渲染第 5/7 章正文与
      表格文案、默认 `.dat` 零污染），已注册 CI。边界：该诊断只覆盖能力自述
      路由，不改变三维内核选择与求解分流；Word 结论口径收口不替代施工图
      斜拉桥规范验算与组合计算。

207. **2D/3D 平行差异显式诊断与 opt-in 对齐守卫（2026-12-26，外部审核建设性意见第三条）**：
    - **背景与现状核对**：2D 与 3D 是两套平行产品，平面约定、重力默认、
      索单元物理、重复编号守卫、阶段荷载语义不一致。核对源码确认输入身份
      守卫（重复节点/单元、非有限坐标、`*DO` 次数上限与语法错误）已在阶段 A
      对齐并非零退出；仍存在的真实差异为：2D 内核 `gy=-9.81` vs 3D `g=(0,0,0)`、
      2D 线性 CABLE 按线弹性杆 vs 3D 线性可压 TRUSS（G22 `*CABLE_TENSION_ONLY`
      仅 opt-in）、2D x-y（y 竖向）vs 3D Z-up（G19）+ 竖柱局部轴 −90°（G16）、
      阶段卸荷与阶段重力语义不同（§7.2/§7.6、第 167/171 条）。
    - **显式诊断层（纯 Python，零污染）**：新增 `dim_parity.py`，静态读取同一
      工程 2D 与 3D 两份 `.dat`，输出五类 `ParityItem`
      （`aligned` / `differs` / `requires_opt_in` / `invalid_input`），逐项给出
      判据、2D/3D 口径、影响与对齐建议；提供 `require_aligned(strict=)` 高危
      差异中文守卫（`strict=True` 抛 `ParityViolation`，只拦显式跨维度引用）、
      `to_markdown()` / `to_blocks()` / `as_report()`。**不宣称 2D≡3D**，
      平面约定与 Z-up 只作显式提示、不提供数值变换。
    - **opt-in 接线与默认不变**：`workbench_config.py` 新增
      `dimension_parity: {enabled: false, strict: false}`（含布尔类型校验）；
      `ui_workbench.py` 勾选后上传两份 `.dat` 展示差异表与严格模式错误；
      `report_3d.build_document()` / `report_2d.build_2d_document()` 新增
      `parity_report=None`，非 None 时在报告文末追加「2D / 3D 平行差异显式诊断」
      附录，默认 None 时既有报告逐位不变。
    - **守卫与边界**：新增 `cases/verify_dim_parity.py` **29/29**（五类判定、
      重力/索/输入违规/阶段正负例、`*DO` 循环体不误报、严格模式、报告往返、
      配置与报告默认零污染），已注册 CI。边界：诊断只核对输入口径，不重算
      力学、不改内核、不自动把 2D/3D 数值对齐；跨维度引用数值仍须按单项
      口径逐项核对。

208. **独立包 `使用说明.txt` 文件数口径自动维护与守卫（2026-12-26，外部审核 P2 细项收口）**：
    - **背景**：外部审核 P2 指出 `BridgeStudio-App\使用说明.txt` 文件数口径
      与实际发货面量漂移（曾写 52 个 .py，后改 120 个，实际 124 个 .py /
      12 个 .exe）；`cases/sync_independent_pkg.py` 的 docstring 亦残留「源
      250 个 .py，独立包 86 个」的过时数字，且 `--check` 只校验源码逐字节
      一致、不校验说明口径，导致每次发货子集增长后再次漂移。另核对第 197 条
      已收口「自然语言推断字段强制确认页」（`nl_solve_gate` 约束三个求解按钮），
      无需重复实现。
    - **口径唯一真源**：`cases/sync_independent_pkg.py` 新增 `IMPORT_SKIP`、
      `README_NAME`、`readme_declared_counts()`、`refresh_readme()`、
      `check_readme()`，把说明中三处数字分别绑定到实际发货面量：
      目录 `.py` 总数（124）、`solver/build/*.exe` 总数（12）、导入自检覆盖
      模块数（124−3 个界面脚本=121，与守卫 `IMPORT_CODE` 共用 `IMPORT_SKIP`）。
      刷新只替换数字本身、保留 CRLF 与其余文字逐位不变；模式不全抛
      `ValueError` 不静默改写。`--check` 将口径漂移并入 FAIL 判定，同步成功
      后自动刷新说明。
    - **守卫与边界**：`cases/verify_independent_pkg_sync.py` 新增 8 项临时目录
      闭环（解析、漂移检出、刷新、CRLF 保留、幂等、模式缺失报错、文件缺失）
      与 1 项实机口径校验，**48/48**（原 39/39）；独立包 `--check --no-solver`
      **124/124**。边界：仅维护文件数量口径，不自动替发布包决定新增/删除
      发货模块；`使用说明.txt` 位于独立包目录（不受 git 管理），由同步脚本
      按当前发货面量重建。

209. **外部审核 P1 内核缺口收口：3D 非线性阶段重力 / 分布荷载 / 温度（2026-12-26）**：
    - **背景**：`fem_3d_nl.hpp` 正装 `solveModel3DStagesNonlinear` 与倒拆
      `solveModel3DStagesBackwardNonlinear` 此前显式拒绝线性阶段已支持的
      `*STAGE_ELEMENT_LOAD` / `*STAGE_UNLOAD ELEM=`、`*STAGE_GRAVITY` /
      `*STAGE_SELF_WEIGHT`、`*STAGE_TEMPERATURE` / `*STAGE_ELEMENT_TEMPERATURE`，
      属外部审核 P1「线性阶段已支持的作用，非线性阶段仍要折算或改走线性」。
    - **内核改动（FEM-Eigen）**：
      ① `solveModel3DNonlinear` 的 `Fext` 增补机械等效节点荷载，与线性内核
      `elementEquivalentLoad3D` 同源（覆盖阶段分布荷载、阶段重力/自重；
      按参考构形冻结为保守外力/死荷载），清空温度与 κ0 字段避免与共转列式
      内力侧重复；相关字段全空时整段早退。
      ② 正装 `solveModel3DStagesNonlinear` 维护与节点荷载 `loadSum` 同口径的
      累计快照：分布荷载按单元累计并处理 `*STAGE_UNLOAD ELEM=`，重力/自重
      复用 `advanceStageGravity3D` 保证密度自重每单元只计一次；阶段均匀/逐单元
      温度按 αΔT 初应变（`e.istrn`）与 αΔT/h 初曲率（`e.k0y`）固化到已激活
      单元并跨阶段保留，与 `crMakeElemData` 的 `istrnEff`/`k0y` 同源。
      ③ 倒拆 `solveModel3DStagesBackwardNonlinear` 复用
      `buildStageCumulative3D` / `stageModelAt3D` 消费累计分布荷载与重力；
      **阶段温度仍显式拒绝**（时变不可逆），错误文案对齐线性倒拆。
    - **测试与口径**：`test_3d_nl.cpp` 原三条「显式拒绝」测试改写为解析解 +
      线性阶段同口径正向对拍（悬臂 `qL⁴/(8EI)`、`wL⁴/(8EI)`、`αΔTL`、
      `ELEM=` 卸荷回零、GRADIENT 自由热曲率端弯矩≈0、倒拆支持与温度拒绝）。
      `test_3d_nl` **148/148**、CTest **59/59**；BridgeStudio `model_doc.py`
      四处字段 help 文案同步更新；严格回归 **45/45 FRESH**，默认 `.dat` 与
      结果哈希逐位不变。
    - **边界（如实保留）**：非线性机械等效荷载按参考构形冻结（非跟随荷载）；
      不含梁端释放、BEAM7 阶段重力/温度；倒拆不支持阶段温度；Midas 本体
      几何非线性施工阶段仍无逐值对拍，不宣称 FEM≡Midas 非线性阶段一致。

210. **JTG D60-2015 §4.3.7 疲劳荷载物理通道（opt-in，2026-12-28，外部审核 P2 疲劳缺口）**：
    - **背景与规范核对**：放行清单中 F（疲劳）长期为 `not_supported`，且
      `default_action_scope.ACTION_CATALOG["F"]` 原把依据误标为
      「JTG D60 §4.2.6、JTG 3362 疲劳验算章节」。核对交通运输部官方
      JTG D60-2015 与 JTG 3362-2018 全文确认：疲劳荷载计算模型在
      **JTG D60-2015 §4.3.7**（模型 I 等效车道荷载 0.7Pk/0.3qk、模型 II 双车
      40/60/105/80/80/80 kN 轴距 2.0/2.5/7.0/1.4/1.4 m 且中心距≥40 m、
      模型 III 单车 4×120 kN 轴距 1.2/6.0/1.2 m），§4.1.7 规定抗疲劳取标准值、
      分项系数 1.0；**JTG 3362-2018 全文无混凝土构件疲劳验算专章**
      （第 6 章仅 §6.1~§6.5，第 7 章 §7.1~§7.2）。
    - **物理通道（纯 Python，默认零污染）**：新增 `fatigue_d60.py`，只读同批
      `solve_2d` 已算出的 `_live_state.txt` 与 `_influence_lane<id>.txt`：
      模型 I 用 `dataclasses.replace` 把车道影响线缩为 0.3q/0.7p 并去冲击
      （`impact→1.0`，factor 校验仍成立），复用
      `generate_linear_response_states`；模型 II/III 按 §4.3.7 轴列构造
      `MovingLoadCase2D`，复用 `moving_load_state_response` 扫描。逐梁端在
      真实加载位置集合上取 ΔN/ΔMy/ΔVz，RC 受拉纵筋按与 JTG 3362 §6.4.4-2
      同口径的 `Δσs=ΔM/(0.87 As h0)` 输出应力幅。**默认不设规范限值**：
      无显式 `allowable_MPa` 时 `status=stress_range_only`，不作合格判定；
      显式给出正有限限值时才逐端对照（ok/fail，限值来源须由使用方说明）。
      PSC、缺 As/h/as_ 配筋契约、缺影响线或非法参数整章中文拒绝，不补零、
      不按 RC 公式替代 PSC、不按应力比替代。
    - **接线与清单口径**：`solve_2d` 新增 `fatigue=None` 参数与
      `Solve2DResult.fatigue`；`model_doc.solve` 新增 `fatigue_model` /
      `fatigue_allowable_MPa`；`app.py` 新增默认关闭的 opt-in 复选框与模型/限值
      控件（含缓存失效判断）；`export_html.py` 新增 `_fatigue_html`，默认空串。
      `default_action_scope.ACTION_CATALOG["F"]` 依据更正为 §4.3.7；
      `build_action_scope(..., fatigue_result=)` 在真跑时把 F 标为
      `evaluated_check_only`——**不进设计组合已计入集合，仍列未验清单并说明
      不构成 JTG 3362 规范合格判定**，默认 `fatigue_result=None` 时 F 仍
      `not_supported`，作用清单与封面逐位不变。
    - **守卫与边界**：新增 `cases/verify_fatigue_d60.py` **40/40**（规范常量、
      模型 I 缩放与原对象不变、模型 II 中心距 40 m、模型 III 轴重、整章拒绝、
      CB01 拒绝路径、40 m 两跨连续梁三模型真跑与量纲锚定、显式限值通过/失败、
      `.dat` 与既有 diagnostics 逐位不变、默认 HTML 零污染），已注册 CI。
      边界：只覆盖 RC 受弯纵筋应力幅（不含 PSC、钢筋连接细节、S-N/Miner
      累积损伤、恒载应力比限值表），未与 Midas 疲劳结果逐值对拍，不升格能力
      矩阵为 Y，不替代施工图疲劳验算。

211. **外部审核阶段 D：箱梁翼缘有效宽度（剪力滞）进入可审查报告（2026-12-28，opt-in）**：
    - **背景**：外部审核 §7 阶段 D 要求「板梁耦合、局部应力、剪力滞与有效宽度
      进入可审查报告」。既有 `shear_lag_jtg.py`（第 390 条 Q2）已按 JTG 3362-2018
      §4.3.4 实现 ρ_f/ρ_s 四次多项式与表 4.3.4 五体系理论跨径，但定位为
      「纯设计辅助量，不接回求解」，从未接入任何报告链，工程师在默认报告与
      工作台里看不到有效宽度校核表。
    - **报告组装层（纯 Python，零污染）**：新增 `shear_lag_report.py`，公式
      唯一委托 `shear_lag_jtg`，只做几何推导与工况组织：
      ① `flange_strips_from_section()` 接受 `BoxSection3D` /
      `GirderBoxSection3D` 或等价字典，按 `box_flange_bi()` 推导逐腹板顶板与
      底板翼缘实际宽 b_i；悬挑顶板单侧宽计入两侧外腹板带并如实标注，斜腹板 /
      加腋 / 倒角按等效外轮廓取值并写明近似；顶宽小于底宽或划分不自洽报错。
      ② `build_shear_lag_report()` 按简支 / 悬臂 / 连续梁逐跨给出跨中段、
      支点段与过渡段（c=0.1l 线性插值）的 `l_i(跨中)` / `l_i(工况)`、逐腹板
      b_i/ρ/b_mi/govern、有效宽合计与 `b_eff/B` 比值；两跨连续梁两跨均按边跨
      0.8l，三跨及以上中间跨按 0.6l，中间支点按 0.2(l_left+l_right)。
      ③ `h ≥ b_i/0.3` 取实际宽、ρ>1 截到实际宽；`b_i/l_i > 0.25`（§4.3.4
      注 1）、非法体系 / 跨径 / 位置 / `x_fraction` / 截面一律显式拒绝，不补零、
      不静默降级为 ρ=1。
    - **接线与默认不变**：`report_3d.build_document()` 新增
      `shear_lag_report=None`，非 None 时在文末追加「箱梁翼缘有效宽度（剪力滞）
      可审查表」附录；`workbench_config.py` 新增默认关闭的 `shear_lag_report`
      段（含类型与范围校验）；`ui_workbench.py` 勾选后显式填写截面与跨径生成
      Markdown 表，不推断、不补默认。默认 `.dat`、求解结果、诊断、冻结报告与
      能力矩阵逐位不变。
    - **守卫与边界**：新增 `cases/verify_shear_lag_report.py` **31/31**（规范
      公式锚点、单室/多室/悬挑截面、简支与三跨连续梁逐值、过渡段与高度口径、
      超范围拒绝、字典往返与 HTML 渲染、配置与报告零污染），已注册 CI。
      边界：本层只给 §4.3.4 翼缘有效宽度设计辅助量，不接回求解、不改
      A/IY/IZ/It、不含板梁耦合 / 剪力滞沿宽分布 / 畸变扭转 / 局部应力，
      未与 Midas 板单元或有效宽度对拍，不升格能力矩阵为 Y。

212. **P0 便携包运行 DLL 闭包自动打包与最小 PATH 启动守卫（2026-12-29）**：
    - **问题**：`example_3d_grillage.exe` 因 CHOLMOD 依赖启动时找不到
      `libcholmod.dll`；原同步器只复制 exe，`使用说明.txt` 只写“运行 DLL”
      而不核对数量，开发机 MSYS2 PATH 又掩盖了缺失，导致便携包换机后
      三维梁格入口直接弹出系统错误框。
    - **实现**：`cases/sync_independent_pkg.py` 增加纯 Python PE32/PE32+
      导入表解析，递归收集非 Windows 系统 DLL；优先从构建编译器 bin 解析
      （读取 `CMakeCache.txt`），再查显式目录、`FEM_DLL_DIRS` 与 PATH，最后
      用包内已有文件兜底。`api-ms-win-*` / `ext-ms-win-*` 由操作系统解析，
      不随开发机缓存误打包。`solver/build` 下 DLL 与 exe 同批备份、复制、
      哈希复核，任一依赖未解析即拒绝同步；`使用说明.txt` 增加 DLL 数量口径。
    - **交付结果**：便携包 `solver/build` 现含 12 个 exe + 12 个运行 DLL，
      新增 `libcholmod`、`libamd`、`libcamd`、`libccolamd`、`libcolamd`、
      `libsuitesparseconfig`、`libopenblas`、`libgomp-1`、`libgcc_s_seh-1`、
      `libgfortran-5`、`libquadmath-0`。在仅保留 Windows 系统目录的最小
      PATH 下，`--solver=ldlt` 与 `--solver=cholmod` 均完成一次 3D 求解。
    - **守卫**：`cases/verify_independent_pkg_sync.py` 新增二级依赖递归、
      未解析依赖、API-set 过滤、旧说明升级、DLL 同步复核及最小 PATH 真启动
      检查；实机 57/57（本机含便携包），`--check` 153/153（前端 129 +
      exe 12 + DLL 12）。

213. **GitHub CI Python 3.11 编译门禁修复（2026-12-29）**：
    - **根因**：`bridgestudio/report/export_html.py` 在一个 f-string 表达式内部用
      `\"` 转义双引号。Python 3.12+（PEP 701）允许该写法，本机 3.13/3.14
      正常；GitHub `guards.yml` 使用 Python 3.11，在全仓 `py_compile` 第一步
      报 `SyntaxError: f-string expression part cannot include a backslash`，
      后续全部守卫被跳过，导致多日所有提交持续显示红色。
    - **修复**：把作用清单封面的 `<div class="note">…</div>` 在 f-string 之前
      预计算为 `action_cover_html`，模板只插值变量；HTML 输出语义逐字不变。
      未降低 CI Python 版本，未绕过编译门禁。
    - **验证**：临时 Python 3.11.15 对 `git ls-files '*.py'` 全部 **595/595**
      通过 `py_compile`；`verify_action_scope` 27/27；`verify_report_2d`
      151/151（含 HTML 逐字节同源、空结果与四出口回归）；源码指纹重冻结
      FRESH。该案例已沉淀为用户技能 `python311-fstring-backslash`。
    - **跨平台指纹连带修复**：Python 编译门禁放行后，Linux Runner 按
      `.gitattributes` 检出 LF，而 Windows 工作区部分源码仍是 CRLF，原
      `_sha256()` 直接哈希物理字节导致同一提交被判 STALE。现统一把源码
      CRLF/CR 规范化为 LF 后再哈希；用 `git archive` 模拟 Linux 干净检出，
      579 个指纹键与 baseline 逐项一致，aggregate
      `bc6f4bb0fd0f3b43`。

214. **B3/B2 后的 CI 守卫路径与离线替身收口（2026-12-29）**：
    - **现象**：编译门禁与指纹通过后，CI 在曲率、徐变、沿程分布、阶段张紧、
      车辆/永久/阶段组合、可信发布、3D CLI 异常、输入守卫、裂缝宽度和 Midas
      原生组合等步骤失败；本机有求解器或只跑新脚本时不易暴露。
    - **根因**：守卫存在三类重构遗留：① 直接读根目录 shim 文本；② 直读已拆
      分的单一大头文件；③ 用 `import action_combinations_*` 取根 shim 后改
      `_solve_variant`，实现模块的 `__globals__` 根本没被替换，导致 GitHub
      无 exe 时仍真调求解器。
    - **修复**：新增 `scripts/verify/_source_locator.py` 统一穿透 shim/聚合
      主题头；相关曲率、徐变、沿程、阶段张紧、可信发布守卫接入该入口。
      五个组合替身守卫改为直接 import `bridgestudio.solve.*`，并在 3D CLI
      守卫中 patch 真实 `solver_3d.require`。裂缝宽度、Midas 原生组合、输入
      守卫补足无 exe 时的明确 SKIP；不再让离线部分因缺内核崩溃。
    - **验证**：Python 3.11 全仓 `py_compile` 595/595、ruff 全绿；
      curvature 67/67 + cr 34/34、creep_kappa 46/46、profile 3D 71/71、
      stage_tension_3d 133/133、车辆组合 14/14 + 15/15、永久分量 30/30、
      阶段组合 47/47、生命周期 69/69、3D CLI 16/16、可信发布 23/23、
      输入守卫 23/23、Midas 原生组合 23/23。

215. **剪力滞有效宽度连续梁支点/过渡段完善（2026-12-29）**：
    - **修正**：`shear_lag_jtg.effective_width_along_span()` 新增可选
      `support_system`，保持旧调用兼容，同时允许“跨中用 0.8l/0.6l、支点用
      `0.2(l_left+l_right)`”分别取值；`build_shear_lag_report()` 对每个
      `support` / `transition` 工况输出 `side=left/right`，连续梁内部支点
      传入真实左右跨，最后跨右端恢复为外边支点 0.8l。删除不可达的
      `i == len(span_vals)` 分支，完整报告不再出现降级标注。
    - **兼容性**：`SpanCase` 新增 `side` 字段，`to_dict` / `as_report` /
      Markdown / HTML 块同步输出；旧字典缺少 `side` 时按空端标记回读。
    - **验证**：`verify_shear_lag_report` **33/33**（三跨六个支点与六个过渡段
      逐点理论跨径、末跨右端 0.8l、左右过渡非降级、旧字典兼容）；
      `verify_box_section_advanced` **121/121**；便携包两个剪力滞模块已同步，
      仍不接回求解、不升格能力矩阵。

216. **G22 三维线性只受拉 CABLE 活动集与初应变恢复完善（2026-12-29）**：
    - **轴力口径**：`cableAxialForce3D()` 补回 `ISTRN + ECS` 项，并与装配
      同用 `effectiveModulus3D()`；此前初应变/收缩只进等效荷载没进轴力判据，
      会把受拉索误判为受压或把自由收缩杆报成压杆。
    - **活动集**：由单调删除改为每轮查两类 KKT 条件——激活索受压退出，已
      退出索在当前位移下试探受拉则重新激活；记录活动集重复 (`cycle`) 与
      `max_iter`，不再假称收敛。简单三索结果保持两轮、位移逐值不变。
    - **验证**：FEM `test_cable_tension_only` **29/29**，新增 ISTRN/收缩闭式
      单索与四索冗余“先退出后重激活”闭式位移；BridgeStudio
      `verify_cable_tension_only` **23/23** 真跑核验。仍仅限无阶段、无垂度、
      无线弹性 `L0` 的小位移线性范围，不等同 Midas TENSTR。

217. **3D 非线性施工阶段顶层荷载混用守卫与两阶段累计对拍（2026-12-29）**：
    - **问题**：含 `*STAGE` 的模型若在顶层再写 `*CLOAD`，旧解析器只拒绝了顶层
      `*ELEMENT_LOAD/*GRAVITY/*TEMPERATURE`，`*CLOAD` 会被阶段求解器静默忽略；
      程序化传入顶层分布/重力/温度也存在同类静默丢失路径。
    - **修复**：解析校验纳入顶层 `*CLOAD` 并明确提示改用 `*STAGE_LOAD`；
      非线性正装/倒拆共用 `rejectNonlinearStageTopLevelLoads3D()`，对全部顶层
      机械/温度荷载入口显式拒绝，避免“写进去却没算”。
    - **验证**：FEM `test_3d_nl` **152/152**（新增阶段1均匀温度 + 阶段2重力
      两阶段累计全量平衡解析锚点，以及正/倒拆顶层 `*CLOAD` 拒绝）和
      `test_input_guard_3d` 新增 `*CLOAD + *STAGE` 解析拒绝；异常相位在
      0.05% 级有限步长误差内命中闭式温度伸长与 `qL⁴/(8EI)`。

218. **工作台 2D 设计验算默认请求范围显式回显（2026-12-29）**：
    - **口径调整**：按用户决定取消“报告只消费已算结果、不自动给出承载力/
      裂缝结论”的强制边界；2D 截面应力、正截面抗弯/斜截面抗剪承载力、
      裂缝宽度三项开关默认开启，仍允许用户手动关闭。
    - **透明回显**：`app.py` 在三个开关下汇总 `_requested_checks`，以中文
      caption 明确列出本次求解自动请求的 2D 设计验算项；缺配筋、钢筋
      直径或保护层时对应章仍整章中文拒绝、不补零。
    - **验证**：`verify_action_scope` **28/28**（新增默认 `crack2d_opt=True`
      与请求清单回显守卫）、`verify_workbench_ui` **83/83**、Python 3.11
      全仓编译 **656/656**、ruff 全仓通过；`verify_independent_pkg_sync`
      **57/57**，便携包已同步。

219. **FEM-Eigen CTest 60/60 跨 Runner 数值回归收口（2026-12-29）**：
    - **11:10 失败根因**：`bcdbc8c` 运行在 `Setup MINGW64 toolchain` 失败，
      MSYS2 MINGW64 仓库已不再提供 `suitesparse` / `python-numpy`；改用仓库
      现有 MINGW64 包并设 `FEM_USE_CHOLMOD=OFF`，保留 `solver_audit_cholmod_3d`
      对显式 CHOLMOD 请求的拒绝审计。
    - **跨 Runner 浮点末位/残差**：GitHub Runner 与开发机在非线性/稳定性路径
      存在 ~1e-13 级舍入或 ~1e-10 N 级力残差差异；`frame_postbuckling_3d` 的
      `k0` 锚点改 `1e-10` 相对容差，`completion_bridge_3d` /
      `completion_stability_3d` / `completion_basis_3d` / `stable_path_3d` /
      `snap_through_ansys_3d` 的 CLI 重跑改按冻结归档 sha256 锁原证据、重跑输出
      用 `replay_tolerance.compare_numeric_output` 或字段感知容差（结构严格、
      整数精确、`RES/RES0/RESFIRST/RESLAST` 0.1 N 绝对、路径量 1e-7~1e-9
      相对）；物理判据未被放宽。
    - **CI 诊断**：CTest 失败时以注解输出失败用例与失败行后 5 行上下文，并上传
      `ctest-results.xml` / `LastTest.log` 诊断产物。
    - **验证**：本机完整 CTest **60/60**；私有 GCC 16.2.0-9 + Python 3.14.11
      下六项稳定性基准 **6/6**；远端 `FEM-Eigen CTest - main (18227b1)`
      **success（60/60）**。相关 FEM 提交：`bcdbc8c`、`71b497d`、`3161ef1`、
      `e224a8f`、`65d86c1`、`25966d4`、`18227b1`。

220. **3D 地震组合结果 schema v2：方案 A 单一最终包络与方向审计分离（2026-12-29）**：
    - **问题**：旧结果同时输出顶层 `sections`（三向 SRSS 最终值）和
      `combination_result`（通用 3D 组合引擎的逐方向线性 G±E 中间结果），
      两处结果容易被下游误读为“两套最终结果”。
    - **方案 A**：`combination_result` 重建为唯一最终地震组合结果，兼容
      `bridgestudio.action_combination_3d` 的 `sections`/规则包络结构，
      `min_values/max_values = G ± (E_srss + T_50)`，并附 `seismic` 明细、
      `combination_method` 与 `synthesis`；原逐方向线性组合结果和各方向分量
      移入 `directional_audit`（`role=audit_only`）。顶层不再输出 `sections`，
      外层 schema 升为 `bridgestudio.seismic_combination` v2。
    - **消费端**：`seismic_section_table` 只读取 `combination_result` 的最终
      包络，旧版顶层 `sections` 仅作只读兼容回退；`ModelDoc`/工作台结果表
      名称不变。
    - **验证**：`cases/verify_seismic_combination.py` **34/34**（含唯一最终
      结果、schema v2、G±(E_srss+T_50) 自洽、由方向审计反算 E_srss、严格
      JSON 序列化、报告表、ModelDoc 与工作台真跑）；`verify_workbench_ui`
      **83/83**；便携包已同步。

221. **疲劳 S-N 数据源：雨流计数、显式 S-N 曲线与 Palmgren-Miner 累积损伤（2027-01-01，外部审核 P2 疲劳数据源缺口）**：
    - **问题**：第 210 条已打通 JTG D60 §4.3.7 疲劳荷载应力幅通道，但「循环
      荷载退化（疲劳 S-N）」长期标注「无输入数据源」——既无应力谱计数、也无
      S-N 曲线口径与累积损伤判据，F 作用只能给单次通过应力幅，回答不了设计
      基准期内的疲劳寿命。
    - **数据源契约（三条入口，各归其主）**：新增 `fatigue_sn.py`（纯函数、
      opt-in）：
      ① 实测 / 仿真应力时程 → `reversals()` 峰谷压缩 + `rainflow_bins()`
         ASTM E1049-85 §4.4 四点雨流计数（栈实现；残余段默认半循环 0.5 次，
         `residual='discard'` 显式丢弃）；
      ② 交通调查数据 → `traffic_cycles()` / `spectrum_from_traffic()`：
         `n = 365·日均通过量·车道系数·Σ_{k=0}^{years-1}(1+g)^k`，日通过量与
         设计基准期年数无默认值、零通过量显式拒绝；
      ③ 外部雨流直方图或实测时程 → `miner(curve, bins)` / `evaluate_history()`。
      S-N 曲线 `SNCurve` 的 Δσ_C、m、`source` 必填，可选折点
      Δσ_D/N_D/m_beyond 与截止限 Δσ_L；**不内置任何规范细节类别或默认曲线**
      （JTG D64 / GB 50017 / EN 1993-1-9 的类别要按构造细节选定，程序不替
      使用方认领）；缺 source、未知键、Δσ_D 缺配套参数、N_D 与
      N_C·(Δσ_C/Δσ_D)^m 不自洽一律中文拒绝。
    - **累积损伤**：`D = Σ n_i/N_i`，N_i 由 S-N 反算（双斜段按 m_beyond，
      Δσ<Δσ_L 落在无限寿命区记 0 损伤并如实记 N_f=None）；判据
      `D ≤ damage_limit`（默认 1.0，可显式改写）；输出 D、最不利梁端、寿命
      倍数 lim/D、逐档明细与边界说明。
    - **通道接线**：`fatigue_d60.evaluate` 新增 opt-in 参数 `sn_curve` /
      `traffic` / `damage_limit`，等幅近似取疲劳荷载模型真跑得到的梁端 Δσ ×
      总通过次数，挂接 `miner` 键、`fatigue_miner_table` 表与判定级 Check；
      缺数据源 / 曲线非法时 `miner.status=refused` 且应力幅口径与状态不变，
      不补零。默认（不传）输出逐位不变；`.dat` 逐字节不变、diagnostics 仅
      追加一行；`default_action_scope` 的 F 说明同步 Miner 损伤值（仍
      `evaluated_check_only`、仍列未验清单）。HTML 疲劳章自动渲染 Miner 表。
    - **边界**：线弹性应力幅 + 线性 Miner，不含平均应力修正（Goodman）/ 次序
      效应 / 裂纹扩展 / PSC 预应力筋应力幅；未与 Midas 疲劳逐值对拍，不升格
      能力矩阵。
    - **验证**：`cases/verify_fatigue_sn.py` **57/57**（雨流计数锚点含嵌套与
      残余半循环、SNCurve 校验与反算、Miner 判定、交通通过次数、挂接拒绝分支、
      真内核 CB01 模型 I 端到端缺数据源拒绝 / 通过次数翻倍损伤翻倍 / 超限 fail /
      `.dat` 零污染 / diagnostics 仅 +1 / HTML 表）；`verify_fatigue_d60.py`
      **40/40** 保持；便携包已同步。

222. **疲劳变幅应力谱：模型 II/III 逐车头位置应力时程的雨流谱与 Miner 分档累计（2027-01-01，第 221 条续）**：
    - **问题**：第 221 条 Miner 仍是等幅近似——每次通过只取疲劳荷载模型
      全过程的单一应力幅 Δσ（max−min）乘总通过次数，忽略了多轴车辆过桥
      时逐位置应力反复与较小幅值循环，累积损伤口径偏粗。
    - **数据源与实现**：`fatigue_d60.evaluate` 新增 opt-in 参数
      `spectrum=True`（仅接受 bool，其余显式拒绝）：
      ① 模型 II/III 复用 `moving_load_state_response` 的逐车头位置弯矩
         时程 `tracer`（`My(s)`），按 `σ(s)=My(s)/(0.87·As·h0)` 换算应力
         时程，交 `fatigue_sn.rainflow_bins` 做 ASTM E1049-85 §4.4 雨流
         计数，产出单次通过变幅谱 `spectrum`（逐端 `samples` / `range_MPa`
         / `cycles_per_pass` / 档位 `bins`）与
         `fatigue_pass_spectrum_table`；档位 `n` 为每通过一次的次数，可含
         半循环 0.5；既有应力幅行不变（`range_MPa` 与 Δσs 逐位一致）。
      ② 模型 I 为等效车道荷载（0.3q 满布同号区 + 0.7P 最不利位置），
         没有逐车头位置时程：`spectrum=True` 时 `spectrum.status=refused`
         并中文说明改用模型 II/III 或对实测时程用
         `fatigue_sn.evaluate_history`，应力幅口径照常产出、不补零。
      ③ 常数时程（无变幅）该端谱档为空、如实标「无变幅循环」。
      缺逐端时程 / 配筋参数 / 雨流失败一律整段拒绝并给具体端号，不静默
      退回等幅近似。
    - **Miner 变幅累计**：`fatigue_sn.attach_traffic_damage` 检测到
      `spectrum.status=ok` 时改走 `_spectrum_miner_rows`：每端逐档
      `n_i = n_pass_i · n_total`、`D_i = n_i/N(Δσ_i)`、端损伤为逐档和；
      `miner.method='rainflow_spectrum'`（无谱时仍 `equal_amplitude`，
      默认输出逐位不变），新增逐档表 `fatigue_spectrum_miner_table`
      （单元/端/档/Δσ/均值/n_pass/设计期 n/N_f/D_i）。谱被拒绝或任一端
      缺谱档时 `miner.status=refused`，**不退回等幅近似**。
    - **零污染与呈现**：默认（不传 spectrum）输出逐位不变、结果无
      `spectrum` 键；`.dat` 逐字节不变、diagnostics 仅追加一行（状态标注
      「变幅雨流谱」）；`default_action_scope` 的 F 仅加注「变幅雨流谱」，
      仍 `evaluated_check_only`、仍列未验清单。HTML 自动渲染两张谱表。
    - **验证**：`cases/verify_fatigue_sn.py` 升级 **77/77**（新增 20 项：谱
      基准 4 转折点两档、挂接 D=0.608 与逐档明细、无谱仍等幅 0.5625、谱
      拒绝 / 缺端 / 空谱与常数时程、非 bool 拒绝、真内核模型 III/II 变幅谱
      与逐档手工累计一致、等幅 vs 变幅口径差异、通过次数翻倍损伤翻倍、
      模型 I 拒绝且 Miner 不退回、只请求谱不作 Miner、`.dat`/diagnostics
      零污染、HTML 双表）；`verify_fatigue_d60.py` 40/40、
      `verify_action_scope.py` 28/28 保持。
    - **边界**：仍为线弹性应力幅 + 线性 Miner，不含平均应力（Goodman）/
      次序效应 / 裂纹扩展 / PSC 预应力筋；谱为单次通过的一次性时程（等幅
      车队），不含车队混合谱叠加；未与 Midas 疲劳逐值对拍，不升格能力矩阵。

223. **B-8 阶段 9：疲劳通道进 2D 计算书四出口、工程校核章与逐端血缘（2027-01-01）**：
    - **问题**：第 210/221/222 条把疲劳应力幅、S-N Miner 累积损伤与变幅谱
      做进了求解与 diagnostics，但 2D 报告侧只有单页 HTML 的疲劳章——
      DOCX/PDF/Report 四出口没有疲劳章，工程校核章不收疲劳判定条目，
      B-8 血缘也没有疲劳族；求出了判定却进不了计算书。
    - **计算书章（`report_2d.build_2d_document`）**：新增 ⑪′ 章「疲劳荷载
      应力幅与累积损伤（JTG D60 §4.3.7）」，与 `_fatigue_html` 同源：状态
      句 + `res.fatigue.tables` 全部表（应力幅 / 单次通过变幅谱 / Miner /
      逐档 Miner）+ 未验项逐条；`not_requested` 时整章不出现（既有归档零
      污染），`refused` / `stress_range_only` 也出章但如实写状态、不摆空表。
      四出口（HTML/DOCX/CSV/PDF）经同一 `Report` 自动带出。
    - **工程校核章**：`res.fatigue.status` 为 `ok`/`fail` 时把 `checks`
      转判定级 Check 进校核章（显式许用应力幅对照、Palmgren-Miner 累积
      损伤两条），说明自带「使用方显式限值 / 显式 S-N 曲线」口径；
      `stress_range_only`（无判据）不进校核章、不冒充判定。作用清单 F 仍
      `evaluated_check_only` 且仍列未验清单（不构成规范验算通过）。
    - **B-8 血缘（`result_trace.fatigue_traces_2d`）**：只对**已判定**条目
      逐端出 trace——① `2D-疲劳应力幅 E{e}/{end}`（status pass/fail，
      值/限值 MPa，loc stage/load_case/element/end/fiber=rebar，来源
      `Solve2DResult.fatigue#rows`）；② `2D-疲劳累积损伤 E{e}/{end}`
      （D 值/限值、S-N 曲线来源、通过次数、`cycles_per_pass` 与变幅谱
      口径，`code_version` 记显式曲线来源，`code_clause` 写明 Palmgren-Miner
      非规范条文判定）。`stress_range_only` / `refused` / `not_requested`
      不产出血缘。血缘族注册：精确名 `疲劳累积损伤 Palmgren-Miner（显式
      S-N 曲线与通过次数）` → `2D-疲劳累积损伤`；前缀 `JTG D60 §4.3.7
      疲劳模型 ` → `2D-疲劳应力幅`；新增公开入口 `families_for_check`
      供报告层解析（源头声明优先，注册表回退）。`derive_traces_from_result`
      自动派生；`batch_solve --trace` 随之覆盖疲劳通道。
    - **验证**：`cases/verify_report_trace_binding.py` 升级 **67/67**
      （新增 [9] 10 项：逐端血缘 4 条完成、Miner 口径与数值锚点 D=0.5 /
      1.6875、stress_range_only/refused 不产血缘、动态名前缀与精确名注册、
      2D 校核章绑定两族 bound_complete、疲劳章与三表、HTML 血缘列、DOCX
      含疲劳章、not_requested 零污染、无判据不进校核章）；
      `cases/verify_fatigue_sn.py` 升级 **80/80**（真内核模型 III 变幅谱
      自动派生 Miner 血缘、`report_2d` 校核章 bound_complete、显式许用
      应力幅逐端血缘绑定）；`verify_control_trace_report` 19/19、
      `verify_fatigue_d60` 40/40 保持；独立包 175/175。
    - **边界**：血缘只证「验算已做且对照完成」，不改变 F 作用未验状态与
      能力矩阵；不含 PSC 预应力筋应力幅与 Midas 疲劳逐值对拍。

224. **B 类 PSC 疲劳通道：§6.4.4-11 开裂截面受拉钢筋应力幅差分（2027-01-01，PSC 侧续）**：
    - **问题**：第 210/221/222/223 条疲劳通道只覆盖 RC 受弯构件，模型含预应力束
      一律整章拒绝（「预应力筋应力幅需 σpe/Ap/Ep 与开裂截面换算惯性矩」）；F 作用
      对 PSC 模型仍写「未开展」，PSC 闭环与裂缝宽度未验清单亦写「无疲劳应力幅通道」。
    - **口径（与 JTG 3362 同源，不另造力学）**：B 类 PSC 受弯构件取 §6.4.4-11
      开裂截面纵向受拉钢筋（预应力筋+普通钢筋）应力表达式对荷载弯矩的线性差分：
      Δσ = ΔM / [(Ap+As) z]。内力臂 z 按 §6.4.4-12/§6.4.4-5 由成桥恒载弯矩
      M_G（同批 final_beam，取幅值）与同向 |M_p2| 求 e = ep + (|M_G|+|M_p2|)/Np0，
      z = [0.87 − 0.12(1−γ'_f)(h0/e)^2]·h0 且 z ≤ 0.87h0；M_p2 取 psc_crack.Mp2
      显式值或同批 psc_secondary（METHOD=TENDON 真跑分离），两者皆无整章拒绝、
      不按 0 计算。契约沿用 crack_width_3362 同一 RebarSpec2D.psc_crack
      （Ap>0、Np0>0、ep，可选 gamma_f/Mp2；疲劳不需 d/c/牌号/束种，也不要 Ep）。
    - **通道接线**：fatigue_d60.evaluate 去掉「含预应力束整章拒绝」，按模型是否
      含预应力束分 RC / B 类 PSC 两路：行带 section_type='PSC' 与 psc 明细
      （M0/Mp2/e/z/Ap+As/mp2_source）、stress_denom_mm3=(Ap+As)z；模型 II/III
      变幅雨流谱的应力换算与 Miner 均复用同一分母（range_MPa 与 Δσ 逐位一致）；
      显式 allowable_MPa 判定条目名与 basis 改 PSC 口径；应力幅表列改为
      M0/Mp2/z/Ap+As/Δσ；缺 psc_crack / 缺 Mp2 / 缺 M_G / e≤0 / z≤0 逐端拒绝并
      汇总原因，部分端未算在注中如实列出。诊断句加「B 类 PSC」、作用清单 F 说明
      分 RC / PSC 两种措辞（仍 evaluated_check_only、仍列未验清单）。
    - **未验清单同步**：psc_closed_loop 与 crack_width_3362 的 psc_fatigue 项
      原因由「无疲劳应力幅/循环次数通道」改为指向 2D opt-in 疲劳通道（需
      psc_crack 的 Ap/Np0/ep 与 psc_secondary 或显式 Mp2），状态仍 not_supported
      （闭环/裂缝章本身不含疲劳，JTG 3362 未设混凝土疲劳验算专章）。
    - **默认零污染**：RC 路径文案 / 表列 / 数值逐位不变；PSC 路径 .dat 逐字节
      不变、diagnostics 仅追加一行；默认不传 fatigue 时输出与旧版逐位一致。
    - **验证**：cases/verify_fatigue_sn.py 升级 80→**92/92**（新增 12 项：PSC 模型
      不再拒绝且逐端与 §6.4.4-11/12/5 手工复算一致、z≤0.87h0、表列与表注、零污染、
      显式限值 ok/fail 两态与判定条目、缺 psc_crack 与缺 Mp2 拒绝不按 RC 公式/不按
      0 替代、同批 psc_secondary 分离逐端取 M_p2 一致、Miner 逐行与手工一致且表注
      更新、作用清单同步、模型 III 变幅谱 range_MPa 对齐与零污染）；
      verify_fatigue_d60 40/40、verify_psc_secondary_crack 30/30、
      verify_psc_closed_loop 13/13、verify_crack_width_3362 21/21 保持。
    - **边界**：线弹性应力幅 + 线性 Miner 仍不变；z 取恒载+同向 Mp2 状态的固定
      内力臂（小幅循环线性差分），不做开裂截面换算惯性矩逐状态重算 / 未裂截面
      刚度，不含 A 类/全预应力抗裂、平均应力修正、次序效应、裂纹扩展、钢筋连接
      细节；未与 Midas PSC 疲劳逐值对拍，不升格能力矩阵。

225. **JTG 3362 §6.3.1 / §6.3.2 正截面抗裂验算（2027-01-01，PSC 验算链续）**：
    - **问题**：PSC 验算链长期只有 §6.4 裂缝宽度（B 类）与 §6.2 承载力/应力，
      **正截面抗裂**（全预应力 σ_st − k·σ_pc ≤ 0、A 类频遇 0.7f_tk 与准永久
      σ_lt−σ_pc ≤ 0）各文档边界反复写「不含 A 类/全预应力抗裂」，PSC 闭环与
      疲劳/裂缝注只能把使用方引到规范条文，程序不产出可审查结果。
    - **口径（逐条对规范）**：新增 `crack_resistance_3362.py`。§6.3.1 第 1 款
      1) 全预应力：预制 0.85σ_pc（式 6.3.1-1）、分段浇筑或砂浆接缝纵向分块
      0.80σ_pc（式 6.3.1-2），限值 0；2) A 类：作用频遇 σ_st − σ_pc ≤ 0.7 f_tk
      （式 6.3.1-3）、作用准永久 σ_lt − σ_pc ≤ 0（式 6.3.1-4），两条同时判；
      §6.3.2 σ_st = M_s/W_0、σ_lt = M_l/W_0；§6.1.6 σ_pc(上/下) =
      N_p0/A_0 ∓ N_p0·e_p0/W_0（压为正）；f_tk 按表 3.1.3 经
      `code_material.concrete(grade).ftk`；σ 以拉为正，只计拉（max(0,·)）。
    - **契约与拒绝**：沿用 `RebarSpec2D.psc_crack` 字典，本项取 `Np0`（N，压为
      正，>0）、`e_p0_mm`（mm，向下缘为正）、`crack_class`（"full"/"A"），全预
      应力另需 `fabrication`（"precast"/"segmental"）。B 类按 §6.3.1 第 1 款
      3) 只有「结构自重作用下控制截面受拉边缘不得消压」一条，需结构自重单独状
      态，本模块未开展、整章中文拒绝，不当作 A 类算。无预应力束模型
      `not_applicable`（指回 §6.4 裂缝宽度）；缺 psc_crack / 缺 Np0 / 缺
      e_p0_mm / 缺 crack_class / 全预应力缺 fabrication / 材料无 kind='concrete'
      或 grade / 缺 A、WT、WB（不按轴应力退化）/ 缺频遇并发状态 / A 类缺准永久
      并发状态 / 单元类型未挂配筋契约，一律逐条中文原因拒绝，不补零、不猜工艺。
    - **截面与符号**：A_0/W_0 取同批 `ElemTypeDef` 的 A/WT/WB（m / m³ 换算
      mm² / mm³），**不做孔道换算截面折减**、未单独建模后张法预施应力阶段净截
      面 W_n。抗裂必须区分上下缘受拉边，故 `_my_states` 保留 My **符号**并按
      「各并发状态逐状态取上下缘再包络」，与 `crack_width_3362._states` 取
      |My| 的口径区分开。σ_st 取 `frequent` 并发状态，σ_lt 取 `quasi` 并发
      状态（汽车不计冲击）。
    - **接线**：`solve_2d(..., crack_resistance=True)` 新增 opt-in 参数与
      `Solve2DResult.crack_resistance`（默认 `not_requested`），产出逐梁端行 +
      按类别各一条判定 `全预应力/A 类预应力混凝土受弯构件正截面抗裂（JTG 3362
      §6.3.1）` + `crack_resistance_table`（14 列）+ 未验两项（`shear_anticrack`
      斜截面主拉应力 §6.3.3、`b_class_decompression` B 类自重不消压）+ 注；
      `report_2d` 校核章进判定级 Check、新增 ⑪″ 章（与 `_crack_resistance_html`
      同源四出口）；`result_trace` 新增 `SOURCE_2D_ANTICRACK`、
      `crack_resistance_traces_2d` 与两族注册（`2D-正截面抗裂` 全预应力/A 类频遇、
      `2D-正截面抗裂准永久` A 类），`derive_traces_from_result` 自动派生（仅
      rows 非空时）；`psc_closed_loop` 未验清单补 `anticrack`。
    - **未验清单与文案**：疲劳与裂缝宽度注改为指向 `crack_resistance_3362 §6.3`
      （不再笼统写「不含 A 类/全预应力抗裂」）；`psc_closed_loop` 的 `anticrack`
      明确指出斜截面主拉应力与 B 类自重不消压仍未开展。
    - **默认零污染**：默认不传 `crack_resistance` 时 `.dat` 逐字节不变、
      diagnostics 逐位不变、四出口无「正截面抗裂」章；启用后 `.dat` 逐字节不
      变、diagnostics 仅追加一行。
    - **验证**：新增 `cases/verify_crack_resistance_3362.py` **46/46**（[1] 全预
      制 0.85 闭式复算；[2] 分段 0.80 与预制 0.85 工艺分界（同一 M_s 下 0.85
      pass / 0.80 fail）；[3] A 类 0.7f_tk=1.68 MPa（C40）与准永久 ≤ 0 双判据；
      [4] 逐并发状态包络；[5] 等号 1e-9 容差；[6] 10 类拒绝 + A 类缺准永久拒绝
      + 无预应力 not_applicable；[7] 表 / 未验 / 状态文本 / 默认零污染；[8] 全预
      应力真内核 40 个梁端端到端（探针超限 → 提高 Np0 后全满足且逐端手算一致、
      .dat 逐字节不变、diagnostics +1、HTML/四出口、B-8 血缘 40 条与校核章
      bound_complete 40/40、降 Np0 后 fail）；[9] A 类真内核 40 行带 σ_lt、双判
      据 ok、血缘 80 条）。回归 `verify_fatigue_sn` 92/92、`verify_crack_width_3362`
      21/21、`verify_psc_closed_loop` 13/13、`verify_psc_secondary_crack` 30/30、
      `verify_report_trace_binding` 67/67 保持。
    - **边界**：不做孔道换算截面折减与净截面 W_n；不含斜截面主拉应力 σ_tp
      （§6.3.3，需 S_0/(b I_0) 与 σ_cy 契约，不按 V/AW 冒充）与 B 类自重不消压；
      未与 Midas PSC 抗裂逐值对拍；不升格能力矩阵。

226. **JTG 3362 §6.3.1 第 2 款 / §6.3.3 斜截面抗裂验算（2027-01-01，PSC 验算链续）**：
    - **问题**：第 225 条补齐正截面抗裂后，§6.3 章仍缺斜截面：上一轮
      `crack_resistance_3362` 的未验项 `shear_anticrack` 与 `psc_closed_loop`
      的 `anticrack` 只能写「斜截面主拉应力未开展」，模型只给 A/WT/WB/AW，
      不按 V/AW 冒充主拉应力。
    - **口径（逐条对规范）**：新增 `shear_crack_3362.py`。§6.3.1 第 2 款限值：
      全预应力预制 0.6 f_tk（式 6.3.1-5）、现场浇筑（含预制拼装）0.4 f_tk
      （式 6.3.1-6）；A 类与 B 类预制 0.7 f_tk（式 6.3.1-7）、现场浇筑 0.5
      f_tk（式 6.3.1-8）。§6.3.3 主拉应力 σ_tp / 主压应力 σ_cp 按式(6.3.3-1)：
      σ_cx = σ_pc + M_s·y0/I0（式 6.3.3-2）、τ = V_s·S0/(b·I0) − τ_bend（式
      6.3.3-5 第二项）、σ_tp 以拉为正 / σ_cp 以压为正；σ_pc 在计算点取
      N_p0/A_0 + N_p0·e_p0·y0/I_0；f_tk 按表 3.1.3。
    - **契约**：沿用 `RebarSpec2D.psc_crack` 顶层 `Np0`/`e_p0_mm`/`crack_class`
      （此处 **B 类也允许**，区别于正截面 B 类整章拒绝），并新增
      `psc_crack["oblique"]`：`b_mm`（>0）、`S0_mm3`（>0）、`I0_mm4`（>0）、
      `y0_mm`（向下为正）、`sigma_cy_MPa`（合计竖向压应力，压为正）、
      `tau_bend_MPa`（弯起束剪应力扣减项，显式；无弯起束写 0）、`site_type`
      （"precast" / "cast_in_situ"）。缺任一项、tau_bend<0、材料无
      kind='concrete'/grade、缺 A、缺频遇并发状态（含缺 Vz 分量）一律逐条
      中文原因整章拒绝，不补零、不按 0 剪力/0 σ_cy 假定；无预应力束模型
      not_applicable。
    - **包络口径**：σ_tp 对 M_s、V_s 非线性耦合，`_mv_states` 取同一频遇并发
      状态同时含 My 与 Vz，**逐完整状态**代入式(6.3.3-1) 后取 σ_tp 最大值
      （控制状态同时记录 M_s/V_s/τ），不拆成 M/V 包络再代入；汽车不计冲击。
    - **接线**：`solve_2d(..., shear_crack=True)` 新增 opt-in 参数与
      `Solve2DResult.shear_crack`（默认 not_requested）；产出逐梁端行 +
      按类别各一条判定 `全预应力/A 类/B 类预应力混凝土受弯构件斜截面抗裂
      （JTG 3362 §6.3.1 第 2 款）` + `shear_crack_table`（13 列）+ 未验三项
      （`torsion_shear` 扭矩剪应力、`sigma_cy_components` σ_cy 分项反算、
      `box_plate_plane_stress` 箱梁面内主应力）+ 注；`report_2d` 校核章判定级
      Check + 新增 ⑪‴ 章（与 `_shear_crack_html` 同源四出口）；`result_trace`
      新增 `SOURCE_2D_SHEAR_ANTICRACK`、`shear_crack_traces_2d` 与族
      `2D-斜截面抗裂`（三个判定名），`derive_traces_from_result` 自动派生；
      `crack_resistance_3362` 的 `shear_anticrack` 与 `psc_closed_loop` 的
      `anticrack` 文案改为指向本模块（B 类自重不消压仍未开展）。
    - **默认零污染**：默认不传 `shear_crack` 时 `.dat`/diagnostics/四出口逐位
      不变；启用后 `.dat` 逐字节不变、diagnostics 仅追加一行。
    - **验证**：新增 `cases/verify_shear_crack_3362.py` **60/60**（[1] 闭式复算
      σ_pc/σ_cx/τ/σ_tp/σ_cp 与限值 0.6f_tk=1.44；[2] 四档限值 0.6/0.4/0.7/0.5
      与预制/现浇分界（同一 σ_tp≈1.315 下 0.6 满足、0.4 不满足）与 B 类允许；
      [3] 逐状态包络与「不拆 M/V 包络」见证；[4] 等号 1e-9 容差与略增剪力超限；
      [5] τ_bend 扣减、负剪力 τ² 不敏感、σ_cy 增大 σ_tp 下降；[6] B 类斜截面
      0.7f_tk；[7] 16 类缺参拒绝 + tau_bend<0/site_type 非法 + 缺频遇状态/缺
      Vz/A=0 拒绝 + 无预应力 not_applicable；[8] 表 13 列/未验三项/符号约定
      表注/状态文本；[9] 全预应力真内核 40 梁端与同批并发状态闭式复算一致、
      .dat 逐字节不变、diagnostics +1、HTML/四出口/血缘 40 条 bound_complete
      40/40、缩小 I0 的 fail 路径；[10] A 类现浇 0.5f_tk=1.2 真跑 40 行与血缘）。
      回归 `verify_crack_resistance_3362` 46/46、`verify_crack_width_3362`
      21/21、`verify_fatigue_sn` 92/92、`verify_psc_closed_loop` 13/13、
      `verify_psc_secondary_crack` 30/30、`verify_report_trace_binding` 67/67
      保持。
    - **边界**：b/S_0/I_0/y_0 由契约显式给出，不由模型 A/WT/WB 反推；A_0 以
      ElemTypeDef.A 代替、不做孔道换算截面折减；σ_cy 只接受显式合计值，不按
      §6.3.3-4 自动算 σ_cy,pv，也不含横向预应力/横向温度梯度/汽车偏载框架效应
      σ_cy,ph/t/l；不含扭矩剪应力与箱梁顶底板面内主应力；未与 Midas 斜截面
      抗裂逐值对拍；不升格能力矩阵。

227. **2D 正/斜截面抗裂通道接入工作台与 `ModelDoc.solve`（2027-01-02，可达性补齐）**：
    - **问题**：第 225/226 条新增的 `crack_resistance_3362` / `shear_crack_3362`
      只挂在 `solve_2d(...)` 关键字上；`ModelDoc.solve` 签名未暴露、2D 工作台
      无勾选框，界面与文档对象均无法触达（属「能算但入口没有」）。同时疲劳
      勾选框 help 仍写「PSC 整章拒绝」，与第 224 条 B 类 PSC 疲劳已接通的现状
      不符。
    - **改动**：`model_doc.py::solve` 新增 `crack_resistance_2d: bool=False`、
      `shear_crack_2d: bool=False`，透传 `solve_2d(crack_resistance=...,
      shear_crack=...)`（默认 False → `not_requested`，不写 `.dat`、不改
      diagnostics/报告）；`app.py` 新增两个 opt-in checkbox（默认 False，
      `anticrack2d_opt` / `shearcrack2d_opt`），进「本次求解自动请求的 2D
      设计验算」回显、`st.session_state.solve2d` 存档与旧结果失效检测；疲劳
      勾选框 help 改为 RC / B 类 PSC 双口径说明。
    - **验证**：`verify_crack_resistance_3362.py` 46 → **51/51**、
      `verify_shear_crack_3362.py` 60 → **65/65**（各补 5 条：ModelDoc.solve
      签名、透传字符串、checkbox 默认关闭、结果存档与失效检测、请求清单
      回显）；回归 `verify_workbench_ui` 83/83、`verify_action_scope` 28/28、
      `verify_psc_closed_loop` 13/13、`verify_optin_reachability` 173/173、
      `verify_crack_width_3362` 21/21、`ruff` 全过。
    - **边界**：只是可达性接线，不改抗裂公式与拒绝口径；两个开关同样默认
      关闭（opt-in 零污染），不在默认开启之列。

228. **JTG 3362 §6.3.1 第 1 款 3) B 类结构自重下受拉边缘不消压（2027-01-02，PSC 验算链补最后一条 §6.3 缺口）**：
    - **问题**：第 225 条补了全预应力 / A 类正截面抗裂后，`crack_resistance_3362`
      的 `b_class_decompression` 与 `psc_closed_loop` 的 `anticrack` 一直写
      「B 类结构自重不消压仍未开展」。该判据要「结构自重单独状态」——`final_beam`
      是成桥态合并值（含预应力、二期、次内力/阶段累计），不能直接当结构自重。
    - **口径（本轮拍板）**：结构自重单独状态 = **仅** `*GRAVITY` + 材料
      `DENS`/`ADDMASS` 的自动自重；**排除** `*SELF_WEIGHT`（该段混着二期
      恒载与附加质量，不区分，一律不计入结构自重）、预应力（预加力另按
      §6.1.6 以 `σ_pc` 计入判据，不重复进 `M_G1`）、节点/单元荷载、温度、
      支座沉降与车辆活载；**非阶段模型一次落架**——阶段模型中自重按激活
      单元逐阶段施加，一次落架不等于阶段累计，显式 `not_supported`，不用
      阶段包络或成桥态合并值代替；`gravity=0` 且无自动质量时 `not_applicable`。
    - **新模块**：`self_weight_state_2d.py` 沿用 `psc_secondary_2d` 独立重跑
      范式：深拷贝模型 → 清空 `nodal_loads` / `elem_loads` / `self_weights` /
      `element_temperatures` / `temp_profiles` / `prestresses` /
      `prestress_losses` / `settlement_actions` / `moving_load_*` /
      `uniform_temperature` / `opt_2d` / `length_2d`，保留几何、截面、
      材料（DENS）、约束与 `gravity` → 用 `example_mixed.exe` 真跑只写
      `self_weight_only.dat` → 解析原梁单元 `M1/M2` 得逐梁端 `M_G1`（N·m）。
      不改主 `.dat` 与默认结果。
    - **判据**：`σ_G1 = M_G1 / W_0`（上/下缘按弯矩符号，只计拉 `max(0,·)`）；
      控制值 `max(σ_G1上 − σ_pc上, σ_G1下 − σ_pc下) ≤ 0`（限值 0，容差 1e-9）。
      `crack_class="B"` 与全预应力 / A 类共用 `RebarSpec2D.psc_crack`
      （`Np0`、`e_p0_mm`、`crack_class`）；B 类不再要求 `fabrication` 与
      `f_tk`（限值 0），仍要求 `Np0>0`、材料 `kind='concrete'`、`A/WT/WB`。
      缺 `self_weight` 状态、状态非 ok、或状态缺该梁端 → 整章中文拒绝，不按
      A 类算、不补零弯矩。
    - **接线**：`solve_2d(..., crack_resistance=True)` 且
      `crack_resistance_3362.has_b_class(spec)` 为真时才调
      `self_weight_state_2d.evaluate(spec, out_dir=out, timeout=timeout)`，
      把状态作为 `self_weight=` 传给 `crack_resistance_3362.evaluate`（全预
      应力 / A 类模型不触发额外重跑）。B 类行进 `rows`、判定条目「B 类预应力
      混凝土受弯构件结构自重下受拉边缘不得消压（JTG 3362 §6.3.1）」；表按类别
      分：`crack_resistance_table` 只含全预应力/A 类，B 类另有
      `b_decompression_table`（11 列：单元/端/类别/σpc 上/下/M_G1/σG1 上/下/
      控制值/限值/结论）；未验清单移除 `b_class_decompression`，只留
      `shear_anticrack`。`result_trace` 新增 B 类逐端 1 条 `2D-正截面抗裂`
      （`value=ctrl_g1_MPa`、`limit=0`、clause 指 §6.3.1 第 1 款 3)，参数
      含 `M_G1_kNm`/`sigma_g1_*`，fiber 按控制边），族注册 B 类判定名；
      `psc_closed_loop.anticrack` 文案更新为「B 类并入正截面，另有自重单独
      工况」；`app.py` 正截面抗裂 checkbox 标题/help 与 `model_doc.solve`
      docstring 同步（B 类不再写「未开展、整章拒绝」）。`report_2d` 校核章
      与 ⑪″ 章、`export_html` 表遍历均自动容纳 B 类。
    - **默认零污染**：默认 `crack_resistance=False` 时 `.dat` / diagnostics /
      四出口逐位不变；B 类启用后主 `.dat` 逐字节不变、diagnostics 仅 +1；
      额外在 out 目录写 `self_weight_only.dat/.result`（opt-in，不动主结果）。
    - **验证**：`cases/verify_crack_resistance_3362.py` 46 → **79/79**：
      [6b] B 类离线闭式（σ_G1=M/W、控制值 σ_G1−σ_pc、限值 0、控制边按符号
      转上缘、等号 1e-9 容差与略增超限、B 类不依赖并发状态、grade 空可算、
      状态非 ok/缺梁端 refused、`has_b_class`）；[6c] `self_weight_state_2d`
      独立单测（阶段 `not_supported`、`gravity=0` `not_applicable`、克隆
      清空 `*SELF_WEIGHT`/`*PRESTRESS`/节点荷载/温度且保留 `*GRAVITY` 与
      DENS、deepcopy 不改原模型、状态文本）；[10] B 类真内核端到端：两跨
      连续梁 L=20m、A=0.72 m²、DENS=7850、gravity=−9.81 真跑仅结构自重
      工况，中支点 `M_G1 = −wL²/8 = −2772.306 kN·m`、`M(8m)` 与闭式
      `w(3Lx/8−x²/2)` 一致；逐端 `σ_G1=M_G1/W` 手算；探针 Np0 超限 fail、
      提高 Np0 后全满足、判定 ok；主 `.dat` 逐字节不变、diagnostics 仅 +1；
      HTML/四出口 `b_decompression_table` 与 B 类判定条目；B-8 血缘 40 条
      均校核完成、参数含 `M_G1_kNm`/`sigma_g1_bot_MPa`、`limit=0.0`、校核章
      bound_complete 40/40；全预应力/A 类模型无 `self_weight` 键（不重跑）。
      回归：`verify_shear_crack_3362` 65/65、`verify_crack_width_3362`
      21/21、`verify_psc_closed_loop` 13/13、`verify_psc_secondary_crack`
      30/30、`verify_fatigue_sn` 92/92、`verify_report_trace_binding` 67/67、
      `verify_action_scope` 28/28、`verify_optin_reachability` 173/173、
      `verify_workbench_ui` 83/83、`verify_control_trace_report` 19/19、
      `verify_default_concurrent_combo` 30/30、ruff 与 pytest 全过。
    - **边界**：结构自重口径不含 `*SELF_WEIGHT`（二期恒载/显式自重）与
      预应力；阶段模型不自作主张取阶段累计或包络；截面 A_0/W_0 仍以
      `ElemTypeDef` 的 A/WT/WB 代替、不做孔道换算折减；B 类裂缝宽度仍走
      §6.4 `crack_width_3362`；未与 Midas 自重单独工况逐值对拍；不升格
      能力矩阵任何一项为 Y。

229. **全预应力 / A 类 PSC 疲劳应力幅：未裂截面 Δσp=(Ep/Ec)·ΔM·|e_p0|/I0（2027-01-02，疲劳通道续）**：
    - **问题**：第 221~224 条疲劳通道只覆盖 RC 与 B 类开裂截面 PSC；全预应力 /
      A 类模型含预应力束却只能走 B 类公式或被「缺 psc_crack」拒绝，`midas_feature_gap`
      与能力矩阵反复写「不含 PSC 预应力筋应力幅 / 未裂截面刚度」。设计基准期疲劳
      对未裂截面的预应力筋与混凝土边缘应力幅没有出口。
    - **口径（JTG 3362 未设疲劳专章，按线弹性同口径取应力幅、不虚构限值）**：
      全预应力 / A 类受弯构件按**未裂截面线弹性平截面假定**——
      ① 预应力筋应力幅 `Δσp = (Ep/Ec)·ΔM·|e_p0|/I0`；
      ② 混凝土上/下缘应力幅 `Δσc = ΔM/W0`（W0 取同批 `ElemTypeDef.WT/WB`，
      不做孔道换算折减、不反推毛截面矩）。
      主判量为预应力筋应力幅 Δσp（显式 `allowable_MPa` 对照对象也是 Δσp），
      混凝土边缘只作信息列；不含平均应力修正与应力比 ρ。
    - **契约与分流**：仍用 `RebarSpec2D.psc_crack`，按 `crack_class` 分流——
      `"full"` / `"A"` 需显式给 `Ep`（MPa）、`Ec`（MPa）、`I0_mm4`（mm⁴）、
      `e_p0_mm`（mm，向下缘为正，取绝对值；`=0` 时 Δσp=0、仍出边缘 Δσc）；
      `"B"` 或缺省维持第 224 条开裂截面 `Δσ=ΔM/[(Ap+As) z]` 逐位不变；
      未知类别、缺 Ep/Ec/I0_mm4/e_p0_mm、缺 WT/WB 一律整章中文拒绝、不补零、
      不互相按对类公式替代；全预应力 / A 类不再强制 `As/h/as_`（As=0 可用），
      B 类仍要求。
    - **接线**：`fatigue_d60.evaluate` 逐类产出 `psc_class`、`psc` 明细
      （Ep/Ec/alpha_Ep/I0_mm4/e_p0_mm/WT/WB/Δσc上/下）与 `stress_scale`
      （模型 III 变幅谱按同一应力换算系数换算时程）；应力幅表
      `fatigue_stress_range_table`（14 列：单元/端/模型/ΔN/ΔMy/ΔVz/e_p0/I0/
      α_Ep/Δσp/Δσc上/Δσc下/限值/结论）；同模型混用未裂截面类与 B 类时两张表
      并存（`fatigue_stress_range_table` + `fatigue_stress_range_uncracked_table`）。
      判定条目名「JTG D60 §4.3.7 疲劳模型 {m} 全预应力/A 类 PSC 未裂截面预应力筋
      应力幅（显式限值）」；`default_action_scope` 的 F 分 RC / B 类 / 全预应力·A 类
      三种措辞（仍 `evaluated_check_only`、仍列未验清单）；`result_trace.
      fatigue_traces_2d` 对未裂截面行 `fiber="tendon"`、参数带
      α_Ep/I0_mm4/e_p0_mm/Ep/Ec/Δσc，Miner 血缘边界同步去掉「无 PSC 预应力筋
      应力幅」；`report_2d` 校核章与 ⑪′ 章、HTML 表遍历自动容纳；`app.py` 疲劳
      勾选框标题/help 与许用应力幅标签同步为 RC / PSC 双口径。
    - **默认零污染**：未请求疲劳时 `.dat` / diagnostics / 四出口逐位不变；启用后
      主 `.dat` 逐字节不变、diagnostics 仅 +1。
    - **验证**：`cases/verify_fatigue_sn.py` 92 → **111/111**（新增 19 项：全预应力
      逐端 Δσp 与 Δσc 手工复算、status/basis/note 口径、14 列表头与表注、默认
      零污染、A 类标签、e_p0 负值同幅值 / 零值 Δσp=0、缺 Ep/Ec/I0_mm4/e_p0_mm /
      未知 crack_class / 缺 WT/WB 拒绝、As=0 可算、显式限值 ok/fail 判定条目、
      作用清单 F 措辞、Miner 挂接与表注、逐端血缘 fiber=tendon 与 2D 校核章
      bound_complete、Miner 血缘边界、模型 III 变幅谱 range 一致与零污染、
      未裂截面 / B 类混用两表并存）。回归 `verify_fatigue_d60` 40/40、
      `verify_report_trace_binding` 67/67、`verify_action_scope` 28/28、
      `verify_workbench_ui` 83/83、`verify_optin_reachability` 173/173、
      `verify_psc_closed_loop` 13/13、`verify_crack_width_3362` 21/21、ruff 全过。
    - **边界**：未裂截面线弹性平截面假定，W0 以 `ElemTypeDef` WT/WB 代替、不做
      孔道换算折减（无 I0 反推）；不含平均应力修正（Goodman）、应力比 ρ、次序
      效应、裂纹扩展与钢筋连接细节；JTG 3362-2018 未设混凝土疲劳验算专章，显式
      限值不构成规范合格判定，F 仍列未验清单；未与 Midas PSC 疲劳逐值对拍，
      不升格能力矩阵。

230. **车队混合谱叠加：逐车型逐车头位置雨流计数 + 按占比叠加 Miner（2027-01-02，疲劳通道续）**：
    - **问题**：第 221~229 条的 Miner 累积只有「单一谱 × 总通过次数」一个口径——
      等幅近似用一个疲劳车应力幅乘全部通过次数，变幅谱（模型 II/III）也只是单一
      标准车单次通过谱；实际交通为多车型混合，不同轴载/轴距车型的应力谱不同，
      `D = Σ_车型 share·N·Σ n_pass/N_f` 没有出口，只能人工在表外拼算。
    - **口径（显式数据源，不内置车队统计）**：`fatigue_d60.evaluate(..., fleet=[...])`
      给车型清单 `{name, share, axles_kN, spacings_m}`：每车型按其显式轴载（kN）与
      轴距（m）构造 `MovingLoadCase2D` 影响线扫描工况，逐端取最不利车道/标签弯矩
      时程（N·mm）→ 按模型同一应力换算口径（全预应力/A 类 `stress_scale`、B 类
      `stress_denom_mm3`、RC `0.87As·h0`）得应力时程 → ASTM E1049-85 雨流计数得
      该车型单次通过谱。占比之和必须为 1（容差 1e-6、不自动归一化），缺参 / 未知键 /
      重复车型名 / 轴载或轴距非正 / 轴距数量与轴数不匹配 / 模型 I 一律整章中文拒绝、
      不补默认车。
    - **接线**：`fatigue_sn._fleet_miner_rows` 逐端逐车型逐档
      `n = share · n_total · n_pass`、`D_i = n / N_i`，端损伤为全部车型档位之和，
      `cycles_per_pass` 为占比加权；`attach_traffic_damage` 在 `state["fleet"]` 存在时
      走 `method='fleet_spectrum'`（优先于单次通过谱，不回退等幅近似），产出
      `fatigue_fleet_miner_table`（车型/占比/单元/端/Δσ/均值/n_pass/设计期 n/N_f/D_i）、
      判定条目「疲劳累积损伤 Palmgren-Miner（显式 S-N 曲线、通过次数与车队混合谱）」、
      行标签「N 档（K 车型）」；`fatigue_d60` 产出 `fleet` 键与
      `fatigue_fleet_spectrum_table`（车型/占比/单元/端/Δσ/均值/n）。血缘
      `fatigue_traces_2d` 的 `load_case` 标「车队混合谱（各车型逐车头位置雨流计数，
      按占比叠加）」、注册名入 `CHECK_TRACE_FAMILIES` 绑定 `2D-疲劳累积损伤`；
      `default_action_scope` F 的 Miner 说明标「，车队混合谱」；`report_2d` 校核章与
      ⑪′ 章、HTML 疲劳章按通用表遍历自动容纳；`status_text` 标「车队混合谱 K 车型」。
    - **默认零污染**：未请求 `fleet` 时不出现 `fleet` 键与两张车队表、`.dat` 与
      diagnostics 逐位不变；启用后 `.dat` 逐字节不变、diagnostics 仅 +1。
    - **验证**：`cases/verify_fatigue_sn.py` 111 → **133/133**（新增 22 项：离线
      `D = Σ share·N·n_pass/N_f` 手工复算 0.7655、占比加权 cycles_per_pass、
      逐车型逐档表与行标签、车队谱优先于单次谱、入参不被改写、车队拒绝不回退、
      缺车型某端整表拒绝、空车型/零占比拒绝、15 类契约/模型 I 拒绝与不自动归一化、
      默认无 fleet 键；真内核：单车型=标准模型 III 轴列占比 1.0 与标准变幅谱通道
      逐档一致、0.7/0.3 混合损伤 = 0.7·D_重 + 0.3·D_轻、两张车队表与占比合计 1、
      `.dat` 逐字节与 diagnostics +1、作用清单 F、HTML 车队表、Miner 逐端血缘
      load_case、2D 计算书判定条目 bound_complete、模型 I 请求整章拒绝零污染、
      B 类与全预应力 PSC 车队谱 range 与 Δσ 同源一致）。回归 `verify_fatigue_d60`
      40/40、`verify_report_trace_binding` 67/67、`verify_action_scope` 28/28、
      `verify_workbench_ui` 83/83、`verify_optin_reachability` 173/173、
      `verify_psc_closed_loop` 13/13、`verify_default_concurrent_combo` 30/30、
      `verify_control_trace_report` 19/19、ruff 全过、合流 46/46 无差异。
    - **边界**：车型轴载/轴距/占比全部由使用方显式给出（不内置交通调查或标准车队
      占比）；逐端取最不利车道/标签（单车道多标签结果一致）；不含平均应力修正
      （Goodman）、应力比 ρ、次序效应、裂纹扩展与钢筋连接细节；JTG 3362-2018 未设
      混凝土疲劳验算专章，显式限值/损伤限值不构成规范合格判定，F 仍列未验清单；
      未与 Midas 疲劳逐值对拍，不升格能力矩阵。

231. **Goodman 平均应力修正（opt-in，2027-01-02，疲劳通道续）**：
    - **问题**：第 221~230 条的应力幅与 Miner 都是“对称循环（R=-1）”口径——雨流谱已带
      `mean_MPa` 但未被使用：谱档里正平均应力（恒载 / 预应力静应力 + 活载均值）会低估
      损伤，S-N 曲线本身又按对称循环定义，不能默认代入；同时使用方不能把常值平均应力
      从全桥统一基准按端显式给出。
    - **口径（显式数据源，不内置材料强度）**：`goodman={"ultimate_MPa": σ_u,
      "mean_offset_MPa": 常值}`，仅 Goodman 线性修正
      `Δσ_eq = Δσ·σ_u/(σ_u − max(σ_m,0))`；`σ_u` 必填（>0，不内置任何材料强度），
      `mean_offset_MPa` 缺省 0、可标量或按 `"<单元>.<端>"` 映射且缺端整表拒绝（不补零）；
      `σ_m ≤ 0` 不折减（保守取 Δσ），`σ_m ≥ σ_u` Goodman 线失效、中文拒绝（不输出负寿命）。
    - **接线**：`fatigue_sn.goodman_equivalent` / `goodman_contract`；
      `miner(..., goodman=)` 与 `evaluate_history(..., goodman=)`（单独调用只接受标量常值）；
      `attach_traffic_damage(..., goodman=)` 贯通等幅（`σ_m` 只取常值）、变幅雨流谱与车队
      混合谱（`σ_m`=档均值+常值）三通道，逐档以 `Δσ_eq` 反查 S-N 曲线算 `N_f`/`D_i`；
      `fatigue_d60.evaluate(..., goodman=)` 早校验：未同时给 `sn_curve` + `traffic` 或
      契约非法一律整章拒绝、不产出 `miner` 键。产出 `miner.goodman`（σ_u / 常值 /
      公式 / basis）、逐档 `delta_sigma_eq_MPa` 与 `mean_total_MPa`、逐端主档
      `delta_sigma_eq_MPa`、`fatigue_goodman_table`（Δσ/档均值/常值/合计/σ_u/Δσ_eq）、
      `miner.note` 与表注口径由“不含平均应力修正”改为“已作 Goodman 平均应力修正”，
      应力幅表注“不含平均应力修正”改为“平均应力修正见疲劳 Goodman 修正表”。
    - **血缘 / 作用清单 / 展示**：`result_trace.fatigue_traces_2d` 的 Miner 血缘
      `load_case` 追加“Goodman 平均应力修正 σ_u=… MPa”、`parameter_sources` 增
      `goodman.ultimate_MPa` / `mean_offset_MPa` / `formula` 与 `delta_sigma_eq_MPa`、
      `assumptions` 改为“含 Goodman 平均应力修正（σ_u 使用方显式给出、非规范条文规定），
      不含次序效应、裂纹扩展…”；`default_action_scope` F 注记追加“，Goodman 平均应力
      修正”；`status_text` 与 HTML 疲劳章按通用表遍历自动容纳。
    - **默认零污染**：未传 `goodman` 时无 `goodman` 键、无 `fatigue_goodman_table`、
      逐档无 `delta_sigma_eq_MPa`/`mean_total_MPa`、`note` 与旧版逐字一致；启用后
      `.dat` 逐字节不变、diagnostics 仅 +1。
    - **验证**：`cases/verify_fatigue_sn.py` 133 → **158/158**（新增 25 项：公式锚点
      125.0 与 σ_m≤0 不折减、σ_m≥σ_u 拒绝、miner/evaluate_history 手算、契约非法 9 类、
      单独 miner 拒绝按端映射、谱档 σ_m+常值≥σ_u 拒绝、变幅谱 / 等幅 / 车队三通道手算、
      逐端映射缺端拒绝、对照表两行逐列、未传 goodman 零污染四查、`evaluate` 未配
      sn_curve+traffic 拒/契约非法拒/默认无键、真跑模型 III+变幅谱+Goodman 逐档 Δσ_eq 与
      N_f 手算一致且 D 与逐档再算一致、对照表齐全、诊断/表注、`.dat` 与 diagnostics +1、
      作用清单 F、HTML 含表且默认链不含、Miner 逐端血缘位置/参数/假设、默认链无 Goodman
      字样、全预应力 PSC 等幅通道逐端 Δσ_eq 与表注改指 Goodman 表）。回归
      `verify_fatigue_d60` 40/40、`verify_report_trace_binding` 67/67、
      `verify_action_scope` 28/28、`verify_workbench_ui` 83/83、
      `verify_optin_reachability` 173/173、`verify_psc_closed_loop` 13/13、
      `verify_default_concurrent_combo` 30/30、`verify_control_trace_report` 19/19、
      `verify_capability_matrix` 477/477、`verify_midas_feature_gap` 76/76、ruff 全过。
    - **边界**：只做 Goodman 线性修正（不含 Gerber / Smith 或平均应力斜线修正，不做
      焊后 / 残余应力单独系数）；σ_u 与常值平均应力由使用方显式给出，压侧不折减是保守
      处理而非规范条文；等幅近似无逐档均值只取常值；JTG 3362-2018 未设混凝土疲劳验算
      专章，显式限值/损伤限值不构成规范合格判定，F 仍列未验清单；未与 Midas 疲劳逐值
      对拍，不升格能力矩阵。

232. **2D 施工阶段循环退化（内核 opt-in `*STAGE FATIGUE=1` + `*FATIGUE2D` + C ABI v1.3，2027-01-03）**：
    - **问题**：3D `CRACKHIST=1` 注释里长期挂着「循环荷载退化（疲劳 S-N）无输入数据源」；
      2D 施工阶段此前只有徐变/收缩/预应力折减，没有循环荷载下的刚度退化通道，内核侧
      「有 S-N 后处理（Python 侧 `fatigue_sn`）却回不到施工阶段刚度」。
    - **内核口径（唯象，显式数据源）**：`*STAGE` 行新增 `FATIGUE=0/1`（缺省 0），新段
      `*FATIGUE2D` 给一条 S-N 参数行（`SNC/M/NC[/DSD/ND/M2][/DSL]`，与 `fatigue_sn.SNCurve`
      同源两段折线 + 截止限）与逐单元谱档行（`ELEM/DSIG/N`，同单元多档求和）；解析期校验
      开关/曲线/谱档三者同时存在、`FATIGUE=1` 仅一阶段、折点三键成对且 `ND` 与
      `NC·(SNC/DSD)^M` 相对差 ≤1e-3、`DSL` 不超折点/SNC、单元须存在且在疲劳阶段已激活；
      求解期按 `D=Σn_i/N_i`、`E_eff=E·(1−D)` 只折减本阶段求解用单元副本，累计损伤跨阶段
      保持、`D≥1` 显式拒绝；明细 `<stem>.stage.fatigue.txt` 含 `[FATIGUE2D]`
      `SCHEMA/NROW` 与逐行 `STAGE E DAMAGE_STAGE DAMAGE_TOTAL E_BASE E_EFF`，无疲劳
      阶段写 `ERROR=no_stage_fatigue` 不摆零值行。默认（无该开关）读取、求解、输出逐位不变；
      倒拆分支不消费；不含平均应力修正、次序效应、裂纹扩展与钢筋连接细节。
    - **C ABI**：语义版本 1.2.0 → 1.3.0（ABI 主版本仍 1，只增符号），新增
      `fem_eigen_c_solve_2d_stage(dat, stages_path, fatigue_path, out_diag_json)`，与
      `example_stage.exe` 共用 `formatStageResults2D` / `formatStageFatigueSection2D`
      写出，`_stages.txt` 与 `<stem>.stage.fatigue.txt` 逐字节一致；诊断 JSON
      `kind=2d_stage` 含 stages/nodes/elements/fatigue_stages/fatigue_rows/
      fatigue_max_damage/stages_path/fatigue_path/version/elapsed_ms。
    - **FEM-Eigen 验证**：新增 `fatigue_degradation_2d`（`tests/test_fatigue_2d.cpp`）与
      `c_abi_2d_stage`（`tests/test_c_abi_2d_stage.py`）两项 CTest，全量 **71/71 PASS**；
      D=0.5 全单元折减位移恰为基准 ×2、跨阶段保持、截止限 D=0 位移不变、17 类解析拒绝 +
      D≥1/未激活求解拒绝、DLL 与 exe 两出口逐字节一致；`examples/example_stage.cpp`
      新增 `--fatigue-detail`；`README/USER_MANUAL/input_format/CHANGELOG` 同步。
    - **BridgeStudio 接入**：`bridge_spec.Fatigue2DSpec` / `FatigueBin2D` /
      `Stage2D.fatigue` / `BridgeSpec.fatigue_2d`（真源在 BridgeSpec、不进 model_doc，
      与 `length_2d`/`opt_2d` 同约定），`to_dat()` 仅显式给出时写 `*STAGE ... FATIGUE=1`
      与 `*FATIGUE2D`，`validate_model()` 13 类中文拒绝（含激活校验与 `n_d` 自洽）；
      `solve_2d` 追加 `--fatigue-detail`、读入 `res.kernel_fatigue` 与
      `kernel_fatigue_tables()`、诊断 +1、运行清单 `kernel_fatigue` 登记、与
      `backward_stages` 互斥；新增 `fatigue_kernel_2d.py`（`[FATIGUE2D]` 解析/表格/
      中文状态，坏段不给半表）；`fem_eigen_cabi.py` v1.3.0 新增 `solve_2d_stage`，
      `verify_output_parity` 登记 `.stage.fatigue.txt`（32/32 一一对应）。
    - **验证**：`cases/verify_kernel_fatigue_2d.py` **46/46**（契约/零污染/13 类拒绝/
      解析坏段 10 类/真跑 D=0.5 位移 ×2、跨阶段保持、表可达、清单、倒拆互斥）；
      `cases/verify_c_abi.py` 升级 **38/38**（v1.3 符号 + 2D 阶段与疲劳明细 DLL↔exe
      逐字节 + 无疲劳默认不写 + ERROR 段 + 4 类负向）；回归 `verify_fatigue_sn` 158/158、
      `verify_output_parity` 7/7、`verify_optin_reachability` 173/173、ruff 全过。
    - **边界**：唯象刚度折减、S-N 曲线与谱档全由使用方显式给出，单阶段单曲线、
      倒拆不消费、未含 Goodman 平均应力修正与疲劳验算限值判定，3D 侧同缺口仍列；
      未与 Midas 疲劳逐值对拍，不升格能力矩阵。
