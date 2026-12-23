# MIDAS 数值对拍报告（2026-12-01）

## 1. 结论

本轮已打通 **Midas Civil NX 2026 云端 API** 通道，并完成 20 个桥梁算例的
位移、支座反力、梁端/截面内力数值对拍（10 个 2D + 10 个 3D）；
CB05 另做接地弹簧力专项对拍：

- 2D：**10/10 PASS**，**3121 项逐值检查，0 失败**
- 3D：**10/10 PASS**，**3198 项逐值检查，0 失败**
- 2D 位移最差相对误差约 `4.16e-10`；反力约 `6.42e-09`；梁内力约 `4.36e-06`；
  接地弹簧力约 `1.87e-08`
  （梁内力参考由 FEM-Eigen 重新真跑节点化模型得到，受其 8 位有效数字输出精度限制）。
- 3D 最差相对误差约 `4.74e-08`（CB3D07 位移），内力约 `4.39e-08`（CB3D09）；
  参考来自 FEM-Eigen `<stem>.report.txt` 与 ANSYS 归档 CSV。
- IND01 独立手写 APDL 另送 Midas 对拍：**306 项逐值检查，0 失败**，
  最差相对误差 `1.0000147e-06`（受 FEM 节点化参考 8 位有效数字限制）。
- 三方一致性：10 个 2D + 11 个 3D 算例以 FEM 为唯一参考，同时与 ANSYS、
  Midas 对照，**21/21 PASS、6465 项、0 失败**，位移最差相对误差约
  `1.05e-06`，ANSYS vs Midas 交叉印证约 `2.26e-09`，详见 §10。
- C 类可比子集：曲率 3 项 + 车道荷载 2 项完成 Midas 对照，**737 项逐值检查、
  0 失败**，详见 §11；其余 8 项仍维持 C/B 边界，不整例升格。
- 均匀温度专项：2D 单跨两端固结梁，FEM / Midas / 解析 `N=720000 N` 三方一致，
  **5 项逐值检查、0 失败**，详见 §3.4。
- 梁端释放专项：2D 两跨梁单元 1 的 J 端释放 Mz，FEM `*RELEASE` 与 Midas
  `/db/FRLS` 对拍，**5 项逐值检查、0 失败**，详见 §3.5。
- 未改动任何既有冻结 `golden.csv`、`.dat`、`.result`。
- 前处理 2D Midas 导出链已补齐接地弹簧：`BoundaryDef.k>0` 写出 MCT
  `*SPRING LINEAR`，对应自由度不再写进 `*CONSTRAINT`，Midas 可直接读取。

> 当前结论的准确表述是：
> **“2D 平面梁 10 个算例（含 CB05 弹性支承）与 3D 线弹性静力 10 个算例
> （含分布荷载、自重、斜拉索、拱、桁架、Timoshenko）已完成 Midas 第三方数值对拍；
> 施工/成桥态、非线性路径、组合体系及自定义动力单元算例尚未逐项对拍。”**
> 不应写成“所有桥梁算例均已完成 Midas 对拍”。

---

## 2. 对拍通道与环境

| 项目 | 事实 |
| --- | --- |
| 本机版本 | Midas Civil NX 9.8.0.1 |
| 通道 | GUI「工具 → API 设置」显示的云端 API，Base URL 见配置文件 |
| 鉴权 | 请求头 `MAPI-Key`，密钥存 `midas_api_config.json`（已 `.gitignore`） |
| 客户端 | `midas_api_client.py::MidasAPI` |
| 批量脚本 | `midas_batch_compare.py --all --out out/midas_batch_result.txt` |
| 3D 批量脚本 | `midas_batch_compare_3d.py --all --out out/midas_3d_batch_result.txt` |
| 单算例脚本 | `midas_batch_compare.py --case CB01` / `midas_compare_cb01.py` |
| 3D 单算例脚本 | `midas_batch_compare_3d.py --case CB3D09` |
| 独立 APDL 脚本 | `midas_compare_ind01.py --out out/midas_ind01_result.txt` |
| 三方一致性脚本 | `midas_triangulate.py --all --out out/midas_triangulate_result.txt` |
| C 类曲率脚本 | `midas_compare_curvature.py --all --out out/midas_curvature_result.txt` |
| C 类车道脚本 | `midas_batch_compare.py --case NL02` / `--case NL07` |

### 2.1 建模端点

`MATL → SECT → NODE → ELEM → CONS → NSPR（仅弹性支承） → STLD → CNLD → /doc/saveas → /doc/anal`

2D 模型在 Midas 中用 3D BEAM 模拟：所有节点约束平面外 `DZ/RX/RY`，
保留 `UX/UY/ROTZ`；2D 支座 dof `1/2/3` 映射到 `DX/DY/RZ`。

官方 `/db/CONS` schema 只有 `ITEMS.ID/GROUP_NAME/CONSTRAINT`，不携带弹簧刚度。
接地弹簧走 `/db/NSPR`：`TYPE=LINEAR`，`SDR[1]=SDy=2e6`，`F_S` 全 false；
弹簧自由度的 `CONS` 位必须保持 0，否则会变成刚性支座。前处理导出的 MCT
对应写 `*SPRING LINEAR`（14 字段）并同步从 `*CONSTRAINT` 移除该自由度。

### 2.2 结果表口径

| 类别 | `TABLE_TYPE` | 单位处理 | 映射 |
| --- | --- | --- | --- |
| 位移 | `DISPLACEMENTG` | `UNIT={"DIST":"M"}` | `DX→UX`, `DY→UY`, `RZ→ROTZ` |
| 反力 | `REACTIONG` | **不传 `UNIT`** | `FX/FY/MZ` 对 FEM `.result` 的 `(node,dof)` |
| 梁内力 | `BEAMFORCE` | **不传 `UNIT`** | `Axial→N`, `Shear-y→-V`, `Moment-z→M` |

关键坑位：

1. `REACTIONG` 若传 `UNIT={"FORCE":"N"}` 会被放大 1000 倍；默认单位才与 FEM 的 N 对齐。
2. `BEAMFORCE` 不传 `COMPONENTS` 才能得到默认完整字段
   `Axial / Shear-y / Shear-z / Torsion / Moment-y / Moment-z`。
3. 工况名必须写 `DL(ST)`，写 `DL` 返回空表。
4. `CONS` 不能带 `GROUP_NAME`，否则 `Unknown Error`。
5. 未保存项目时 `/doc/anal` 会弹「另存为」模态框并阻塞 API；必须先 `/doc/saveas`。
6. Midas GUI 有 `#32770` 模态弹窗时 API 会超时；请求前须确保 GUI 无模态框。

---

## 3. 已完成算例结果

参考文件：

- 位移：`cases/<算例>/<stem>_disp.csv`
- 反力：`cases/<算例>/<stem>.result`（FEM-Eigen 原始 `reaction[(node,dof)]`）
- 梁内力：由 `cases/midas_case_export.py::nodalize()` 真跑节点化 FEM 得到
  （MCT 使用一致节点荷载，不能直接拿原模型 `_elem.csv` 对 Midas 的 J 端行）

| 算例 | 位移项 | 反力项 | 梁内力项 | 弹簧项 | 合计 | 最差相对误差 | 判定 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| CB01 | 63 | 3 | 240 | 0 | 306 | 1.000e-06 | PASS |
| CB02 | 93 | 4 | 360 | 0 | 457 | 4.088e-10 | PASS |
| CB03 | 63 | 3 | 240 | 0 | 306 | 1.670e-06 | PASS |
| CB04 | 63 | 3 | 240 | 0 | 306 | 4.159e-10 | PASS |
| CB05 | 63 | 2 | 240 | 2 | 307 | 5.000e-07 | PASS |
| NL01 | 63 | 3 | 240 | 0 | 306 | 1.000e-06 | PASS |
| NL03 | 63 | 3 | 240 | 0 | 306 | 2.733e-10 | PASS |
| NL04 | 33 | 2 | 120 | 0 | 155 | 1.250e-06 | PASS |
| NL05 | 75 | 3 | 288 | 0 | 366 | 4.358e-06 | PASS |
| NL06 | 63 | 3 | 240 | 0 | 306 | 2.200e-06 | PASS |
| **合计** | **621** | **29** | **2469** | **2** | **3121** | — | **10/10 PASS** |

### 3.1 梁内力为何只比 I 与 1/4、2/4、3/4 截面

MCT 为把均布荷载/自重送进 Midas，使用了 Euler-Bernoulli 一致节点荷载
`[pL/2, pL²/12, pL/2, -pL²/12]`。这保证位移与反力等价，但 Midas 的
`BEAMFORCE` 在 `J[...]` 端行对该端弯矩的口径与 FEM 节点化端值不同
（实测 CB01 少一个 `qL²/12` 项）。因此本次逐值比较采用：

- `I[...]`、`1/4`、`2/4`、`3/4` 四个截面；
- 排除 `J[...]` 行，避免把不同的端值约定误判成数值错误。

反力已独立闭合，J 端不直接比对不影响“同一工况”的判定。该限制在本报告中显式登记，
不把 P 项升格为 Y。

### 3.2 CB05 接地弹簧口径

CB05 中支座 `node 11` 的 `k=2e6 N/m` 是弹性支承而非刚性约束：
FEM-Eigen 把该自由度当自由自由度，`.result` 反力段不列出弹簧力；
ANSYS 归档 `*_spring.csv` 写 COMBIN14 SMISC1（与“向上为正”反号）。

因此弹簧项按两条独立链路核对：

1. Midas 位移 `DY` 反算 `F=-K*DY`，与 FEM `-K*UY` 逐值比较；
2. 同一 Midas 反算值与 ANSYS 归档 `-SMISC1` 逐值比较。

两项均 PASS，最差相对误差约 `1.86e-08`。前处理 MCT 已同步写出
`*SPRING LINEAR`，不是对拍脚本临时注入。

### 3.3 3D 线弹性静力算例（10）

3D 对拍器 `midas_batch_compare_3d.py` 直接读 FEM `.dat` 建模
（`MATL → SECT → NODE → ELEM → CONS → STLD → CNLD → /doc/saveas → /doc/anal`），
避免 `model.json` 与归档 `.dat` 不一致；参考来自 `<stem>.report.txt`
（位移 + 单元 i 端内力）与 ANSYS `*_reac.csv`。

| 算例 | 位移项 | 反力项 | 内力项 | 合计 | 最差相对误差 | 判定 |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| CB3D01 | 186 | 24 | 180 | 390 | 3.752e-08 | PASS |
| CB3D02 | 186 | 24 | 180 | 390 | 3.264e-08 | PASS |
| CB3D03 | 78 | 18 | 78 | 174 | 3.721e-08 | PASS |
| CB3D04 | 144 | 12 | 155 | 311 | 3.828e-08 | PASS |
| CB3D06 | 186 | 24 | 180 | 390 | 3.562e-08 | PASS |
| CB3D07 | 186 | 24 | 180 | 390 | 4.737e-08 | PASS |
| CB3D08 | 186 | 24 | 180 | 390 | 4.387e-08 | PASS |
| CB3D09 | 120 | 18 | 114 | 252 | 4.391e-08 | PASS |
| CB3D18 | 102 | 48 | 109 | 259 | 3.836e-08 | PASS |
| CB3D32 | 126 | 6 | 120 | 252 | 3.571e-08 | PASS |
| **合计** | **1500** | **222** | **1476** | **3198** | — | **10/10 PASS** |

CB3D18 为纯桁架，只有 3 个平动自由度（位移 102 项），反力按实际约束自由度取；
CB3D03/04/09 的 CABLE/TRUSS 轴力走 Midas `TRUSSFORCE` 表，不混入 `BEAMFORCE`。

### 3.4 2D 均匀温度荷载专项（P0-1）

`cases/verify_temperature_load.py` 把 FEM-Eigen 2D 已有温度入口接通到
`ModelSpec` / `BridgeSpec` / `.dat` 导出：默认 `None` / 空表时逐字节不写，
显式给值时写 `*TEMPERATURE` 或 `*ELEMENT_TEMPERATURE`。Midas 侧
`midas_compare_temperature.py` 用官方 `/db/ETMP` 施加单元温度，
温度工况在结果表中的名字是 `TEMP(ST)`（不是 DB 中的 `TEMP`）。

| 算例 | 模型 | 解析锚点 | FEM 反力 | Midas 反力 | 判定 |
| --- | --- | ---: | ---: | ---: | --- |
| TEMP_UNIFORM_2D | 10 m 单跨梁、两端固结、E=2e11 Pa、A=0.01 m²、α=1.2e-5/℃、ΔT=30℃ | 720000 N | 720000 N | 720000 N | PASS |

5 项检查为：FEM 两项反力、Midas 两项反力、FEM=解析、Midas=解析、Midas=FEM；
最差相对误差 `0`。本小节只覆盖**2D 均匀温度**；梯度温度已有导出和解析锚点
`M=EIαΔT/H`，`/db/GTMP` 对拍已于 2026-12-03 补齐，见 §25。3D 温度入口仍为 N，
不扩大结论。

### 3.5 2D 梁端释放专项（P0-2）

`BridgeSpec.releases` 写出 FEM-Eigen `*RELEASE`（`<elem> I|J N/V/M`，静态凝聚），
Midas 侧 `midas_compare_release.py` 用 `/db/FRLS` 释放单元 1 的 J 端 Mz。
算例为 10 m + 10 m 两跨梁：node1 固结、node3 竖向支承，node2 竖向力
`-10000 N`；释放端弯矩在 FEM 真跑中为 0。

| 算例 | 位移项 | 反力项 | 合计 | 判定 |
| --- | ---: | ---: | ---: | --- |
| BEAM_END_RELEASE_2D | 3 | 2 | 5 | PASS |

`/db/ELNK`、`/db/RIGD`、`/db/OFFS` 已由 `midas_links.py` 生成 Midas payload
并由 `verify_midas_links.py` 锁定形状；FEM-Eigen 2D 无同构单元，
`BridgeSpec.to_dat()` 遇到这些 Midas-only 连接会显式拒绝，不会静默丢弃。

### 3.6 BEAM7 七自由度梁结果闭环与 Midas 6DOF 子集（P0-3）

`beam7_results.py` 调用 FEM-Eigen 已有的 `example_3d_report.exe`，把 BEAM7
节点的第 7 自由度 φ=dθx/dx 与单元 i 端双力矩 B 解析到
`SolveResult.beam7`，再统一进结果表、CSV 与 Markdown；主线 summary 原本
没有 B，BridgeStudio 此前只保留 6 个位移分量。约束扭转算例 50 单元真跑的
θ(L)=`1.8315438e-05`，闭式 `TL/(GJ)·[1−tanh(λL)/(λL)]=1.831543878e-05`，
相对误差 `4.278e-08`。

Midas 侧用普通 6DOF BEAM 对同一纯弯曲悬臂梁（φ=0、B=0）比 6DOF 共有子集：

| 算例 | 位移项 | 单元力项 | 合计 | 判定 |
| --- | ---: | ---: | ---: | --- |
| BEAM7_MIDAS_6DOF_SUBSET | 66 | 60 | 126 | PASS |

这只是 6DOF 共有子集：φ/B 是 FEM-only 结果；内核不输出翘曲正应力/剪应力，
也不拆分约束扭矩 T_sv/T_w。不写成 Midas A7 全量对拍通过。

### 3.7 SFD/BMD 统一明细表与动态计算书重生成（P1-3）

`diagram_tables.py` 不新增力学量，只把求解器已经输出的单元端内力/包络
整理成统一表：2D 读 `final_beam` / `live_beam`，3D 读与弯矩图、剪力图同源的
`beam` 包络；3D 按既有图形规则只列纵梁，横梁与桥塔不混入主梁 SFD/BMD。
`calcbook_regen.regenerate()` 用当前模型 + `SolveResult` 走同一份 `Report`
重生成 HTML/DOCX/CSV(zip)/PDF；模型 `.dat` 与结果记录不一致时默认拒绝，
`allow_stale=True` 只作旧结果对照并在清单中如实标注。

守卫 `cases/verify_diagram_calcbook.py` 15/15：含单轴端值/活载包络锚点、
3D 纵梁过滤、默认零污染、2D/3D 内核真跑同链表、四出口落盘与旧结果拒绝。
本节是后处理/归档链能力，**不并入任何 Midas PASS 计数**；Midas SFD/BMD
图形、动画导出与 M3 全动态计算书仍为边界。

---

## 4. 全量算例 Midas 可表达性盘点

当前 `cases/` 下 46 个一级算例目录（不含 `.regression`）：

### A. 已完成数值对拍（21）

2D（10）：`CB01`, `CB02`, `CB03`, `CB04`, `CB05`, `NL01`, `NL03`, `NL04`, `NL05`, `NL06`

3D（10）：`CB3D01`, `CB3D02`, `CB3D03`, `CB3D04`, `CB3D06`, `CB3D07`,
`CB3D08`, `CB3D09`, `CB3D18`, `CB3D32`

补充（1）：`IND01_independent_apdl`（独立手写 APDL，与 CB01 同构，另做
Midas 交叉验证 306 项、0 失败，见 §10.2）。

2D 为平面梁/连续梁，CB05 另完成接地弹簧力专项对拍；3D 为线弹性静力，
覆盖 VALUE 截面、一致节点荷载、密度/自重、斜拉索与拱、空间桁架和 Timoshenko。

### B. 可表达但本轮未做（1）

| 算例 | 可表达路径 | 未做原因 |
| --- | --- | --- |
| CB3D14_cable_sag_ernst | 索单元 + Ernst 等效弹性模量 | 已尝试 Midas `TENSTR` + `NLCT` 几何非线性建模（见 §10.3），`/doc/anal` 超过 300 s 未返回，未取得可比结果；FEM 闭式解 vs ANSYS 80 段 LINK180 已 PASS |

### C. 部分可表达 / 需专项映射（14）

这些算例的主体结构可在 Midas 中建立，但核心验证量依赖本程序特有口径，
需先定义“可比子集”，不得整例宣称通过：

- `CB3D11_suspension_earth_anchored`、`CB3D12_suspension_self_anchored`、
  `CB3D15_suspension_cable_selfweight`：悬索体系静力可建，
  找形/索长迭代需专项映射。
- `CB3D25_combo_cooperative`、`CB3D27_combo_dual_plane`、
  `CB3D29_combo_kernel_find`：组合体系内力分担/内核找形无直接对等机制。
- `CB3D24_unstressed_curvature`、`CB3D26_curvature_cr`、
  `CB3D30_fullbridge_curvature`、`CB3D31_creep_kappa`：
  无应力曲率/徐变耦合需逐项定义输出量口径。
  前三项已按等效节点力矩形成可比子集并通过（§11.1）；CB3D31 仍只有
  FEM+ANSYS+闭式解专项复核（§7.2），Midas 整例不可宣称。
- `NL02_jtg_d60_lane`、`NL07_pk_main_span`：
  规范车道荷载与主跨口径属于后处理/组合层，Midas 静态工况只能对等效节点荷载。
  两项已按等效静力节点荷载形成可比子集并通过（§11.2），
  不等于 Midas 移动荷载包络验证。
- `aod_2026`：位移相关变速比机构为自定义离散单元，Midas 无同构单元；
  仅可对时程外荷载/等效节点力做有限比较。
- `inerter_ce`：惯容 / CE 缩聚为本程序 opt-in 内核能力，Midas Civil 无直接对等单元。

### D. 暂不可直接对等（10）

这些算例的核心是非线性路径、施工阶段或自定义求解控制，
当前 API 通道尚未实现同算法/同输出口径的自动对拍：

`CB3D05_cable_solver_completion`, `CB3D10_completion_vs_ansys_nl`,
`CB3D13_suspension_balanced_erection`, `CB3D16_large_rotation_beam_column`,
`CB3D17_snap_through_arc_length`, `CB3D19_frame_postbuckling_arc_length`,
`CB3D21_completion_stability_vs_ansys`, `CB3D22_limit_point_vs_ansys`,
`CB3D23_stage_state_vs_ansys`, `CB3D28_combo_completion_state`

---

## 5. 未覆盖项与后续顺序

1. B 类剩余 1 项：`CB3D14_cable_sag_ernst` 需 Ernst 等效模量与索垂度专项映射，
   本轮已做建模尝试但未取得 Midas 可比结果（§10.3）；
   `IND01_independent_apdl` 已完成 Midas 交叉验证（306 项、0 失败）。
2. C 类已完成 5 项可比子集（曲率 3 + 车道 2，§11），剩余 8 项因找形/
   内核专用机制/自定义离散单元仍无对等口径；只报告可比项，不扩大结论。
3. D 类需确认 Midas 非线性/阶段分析 API 能力与许可范围后再立项。
4. 所有新增对拍结果必须写回本报告并更新 `ENGINEERING_STATUS.md`，
   不覆盖既有冻结基线。

---

## 6. 安全事项

`midas_compare_cb01.py` 早期版本曾把 MAPI-Key 硬编码入库。本轮已改为从
`midas_api_config.json` 读取，并清除了当前源码中的明文密钥。
由于 Git 历史中仍保留旧值，**建议在 Midas「API 设置」中轮换一次密钥**，
并更新本地 `midas_api_config.json`；本报告不记录密钥内容。

---

## 7. 预应力 / 徐变 / 车道荷载专项复核（2026-12-01）

### 7.1 结论

这三类专项**不能用当前 Midas API 通道整例 1:1 对拍**，但已经用
FEM-Eigen + ANSYS + 独立闭式解 + 规则守卫完成可执行复核，结果全绿：

| 专项 | 可执行验证 | 结果 | Midas 可表达性判定 |
| --- | --- | --- | --- |
| 预应力 | `verify_prestress_loss_2d` 308/308、`verify_prestress_loss_profile_2d` 72/72、`verify_prestress_loss_profile_3d` 60/60、`verify_stage_prestress` 88/88、`verify_stage_tension_2d` 27/27、`verify_stage_tension_3d` 85/85 | **640/640 PASS** | C：`.mct` 有损丢预应力/损失，Midas 需另建钢束与张拉；只能对等效节点力做有限比较 |
| 徐变 | `verify_creep_kappa_3d` 46/46；CB3D31 真跑对拍报告 8/8 | **54/54 PASS** | C：`K0COUPLE` 是 opt-in 两步龄期耦合，Midas 需材料时变曲线 + 施工阶段，当前 API 无对等映射 |
| 车道荷载 | `verify_lane_load` 20/20、`verify_pk_span_basis` 30/30；真跑报告 NL02/NL07 各 1683 项、0 坏值 | **50/50 PASS + 3366 项真跑值** | C：JTG D60 影响线包络 + 组合是后处理层，Midas 移动荷载需另建车道/工况；仅等效静力 nodal load 可比 |

**能力矩阵 P/N 项不因此升格。**

### 7.2 徐变锚点（CB3D31）

`cases/CB3D31_creep_kappa/compare_report.txt` 的 8 项逐值结果：

- 耦合阶段 1 端转角 `θ = 0.21111111`，闭式相对差 `5.26e-11`；
- 耦合阶段 2 端转角 `θ = 0.2926502`，两步解析解相对差 `6.58e-11`；
- 龄期系数 `φκ(28) = 0.91731475`，有效模量 `Eeff(28) = 1153501.1 Pa`，两者逐位一致；
- 默认口径（不启用 `K0COUPLE`）仍走旧 `Δφ`，阶段 2 `θ = 0.31303497`，相对差 `6.81e-11`；
- opt-in 默认零污染：不写 `K0COUPLE` 时 `.dat` 不带开关。

### 7.3 车道荷载锚点（NL02 / NL07）

`build_live_compare_report.py` 真跑复核 12/12，其中：

| 算例 | 规范参数 | 真跑比对数值 | 坏值 | 判定 |
| --- | --- | ---: | ---: | --- |
| NL02 | `qk=10.5 kN/m`，`Pk=340 kN`，冲击系数 `1.32735063383` | 1683 | 0 | PASS |
| NL07 | `qk=10.5 kN/m`，`Pk=300 kN`（`pk_basis=main_span`），冲击系数同上 | 1683 | 0 | PASS |

三组合控制值（`elem=4, end=j`）：

- NL02 基本 / 频遇 / 准永久：`3.3515577e6` / `1.6757788e6` / `9.575879e5 N·m`；
- NL07 基本 / 频遇 / 准永久：`3.0447167e6` / `1.5223584e6` / `8.699191e5 N·m`。

差额来自 `Pk` 口径（全桥 vs 主跨），这是设计口径差异，不是求解器误差。

### 7.4 本轮顺带修复的守卫回归

新增 `discrete` 作为第 13 个建造器后，多个历史守卫仍按「12 格 `DEFAULT_DAT_SHA`」
遍历 `model_doc.BUILDERS`，触发 `KeyError: 'discrete'`。本轮统一按
`verify_b_class_spec.py` 既有口径修复：离散机构不在 12 格桥型黄金哈希冻结范围，
由 `verify_discrete_spec` / `verify_discrete_nl` 单独锁定。涉及：

`verify_2d_export_import.py`、`verify_capacity_2d.py`、`verify_capacity_axial_2d.py`、
`verify_compact_dat_2d.py`、`verify_dual_plane_3d.py`、`verify_envelope_3d.py`、
`verify_length_2d.py`、`verify_modal_detail_2d.py`、`verify_newton_2d.py`、
`verify_opt_2d.py`、`verify_strength_2d.py`、`verify_validate_2d.py`、
`verify_prestress_loss_2d.py`、`verify_stage_tension_3d.py`。

同时把仍写「MIDAS 数值对拍未做 / 本机无 MIDAS」的历史守卫断言改为
「2D 10 算例已对拍、3D 未覆盖」的当前口径，涉及 `verify_b_class_spec.py`、
`verify_newton_2d.py`、`verify_2d_export_import.py`、`verify_opt_2d.py`、
`B类后续项接入规格.md` 与 `cases/build_live_compare_report.py`。

---

## 8. 前处理 MCT 直接可读性整改（CB05）

用户要求：**前处理输出的 Midas 模型必须能被 Midas 软件直接读取**，不能只在
对拍脚本里补弹簧。本轮据此整改 2D 平行导出链：

| 位置 | 整改前 | 整改后 |
| --- | --- | --- |
| `to_plane()` | `BoundaryDef.k` 未进入 `plane`，MCT 丢失弹性支承 | 新增 `spring_boundaries`，保留节点/dofs/k |
| `write_midas_2d()` | 弹簧节点写进 `*CONSTRAINT` 刚性约束码 | 从 `*CONSTRAINT` 移除弹簧 dof，写 `*SPRING LINEAR` |
| `read_mct_2d_text()` | `*SPRING` 记为“弹簧单元未还原” | 反解 `SDx/SDy/SRz` 到 `BoundaryDef.k` |
| `midas_batch_compare.py` | 从 `model.json` 临时注入弹簧 | 直接读 MCT 回读的 `BoundaryDef.k`，写 `/db/NSPR` |

`*SPRING LINEAR` 采用 Midas MCT 命令口径：
`NODE_LIST, LINEAR, SDx, SDy, SDz, SRx, SRy, SRz, GROUP, FROMTYPE, EFFAREA, Kx, Ky, Kz`。
CB05 实际写出：

```text
*SPRING
11, LINEAR, 0, 2000000, 0, 0, 0, 0, Default, 0, 0, 0, 0, 0
```

该改动只作用于 2D Midas 写出器；FEM/ANSYS/Abaqus 写出器仍按原 `dofs` 输出，
既有冻结算例逐位结果未变。CB05 全量对拍 307 项、0 失败，其中弹簧项 2 项 PASS。

---

## 9. 3D 对拍口径与踩坑（B 类）

`midas_batch_compare_3d.py` 映射 FEM `.dat` 到 Midas API 时，以下几处口径经实测校准：

1. **材料泊松比**：FEM 3D 的 `G` 来自 `*R`，Midas 由 `E/(2(1+ν))` 推导 `G`，
   因此按 `ν = E/(2G) − 1` 反算；固定取 0.3 会让扭转/转角类位移失配（CB3D02）。
2. **截面**：`SECTTYPE=VALUE`，`STIFF={AREA, RXX=J, RYY=IY, RZZ=IZ}`；
   CABLE/TRUSS 在 Midas 里建为 TRUSS，轴力读 `TRUSSFORCE.Force-I`。
3. **梁局部轴**：FEM 与 Midas 局部轴约定不同，按单元主轴分类映射：
   - 水平梁（主梁）：`Shear-y→−Vy`、`Shear-z→−Vz`、`Moment-y→−My`、`Moment-z→Mz`；
   - 竖向梁（塔柱，如 CB3D09 单元 13~18）：FEM 局部 y 指向全局 X、局部 z 指向全局 Y，
     故 `Shear-z→−Vy`、`Moment-y→Mz`，不能照搬水平梁映射。
4. **分布荷载**：`*ELEMENT_LOAD` 折算为一致节点荷载再写 `/db/CNLD`。
   弯矩符号踩坑：内核 `fem_3d.hpp::distributedLoadEquivalent3D` 对 local-z 弯曲取
   `fl(4)=−L²(3w1+2w2)/60`、`fl(10)=+L²(2w1+3w2)/60`，与教科书 local-y 式反号，
   起初照搬导致 CB3D06 位移差 40%（修正后 worst_rel `3.56e-08`）。
5. **自重**：`w = (DENS·A + ADDMASS)·|g|` 与 `*SELF_WEIGHT` 的 `MASS`/`RHO` 规则叠加，
   不能只解析 `*SELF_WEIGHT`（CB3D07 初版漏掉 `DENS=2500` 造成位移差 115%）。
6. **固端力**：Midas 荷载已节点化，`BEAMFORCE` 输出 `K·u`；FEM report 输出截面内力
   `K·u − f_eq`。内力对拍需把 Midas 映射值减去 i 端等效节点荷载
   （Vz 减 `eq_FZ`，My 加 `eq_MY`），否则剪力/弯矩稳定偏差一个固端力。
7. **Timoshenko**：Midas 用剪切面积 `ASY/ASZ` 而非修正系数，
   `ASY=KY·A`、`ASZ=KZ·A` 与 FEM 的 `1/(K·G·A)` 柔度等价；
   需同时置 `USE_SHEAR_DEFORM=true`（CB3D32）。
8. **纯桁架**：report 位移段只有 3 个平动分量，用 `parse_fem_report_truss` 补零，
   只比 `DX/DY/DZ`；反力文件名带 `_ansys_` 前缀（CB3D18）。
9. **反力参考优先级**：`*_b4_reac.csv`（FEM 节点化荷载口径）> `*_reac.csv` >
   `*_ansys_reac.csv`；无约束自由度上归档 CSV 写的是残差，只取实际约束自由度。
10. **worst_rel 显著性**：低于 `1e-6` 的力/弯矩参考值按数值噪声处理，
    与 2D 对拍器一致，避免 `1.8e-9 N·m` 的近零项显示成 4% 误差。

---

## 10. 三方一致性与独立 APDL 交叉验证

### 10.1 FEM ↔ ANSYS ↔ Midas 三方同解（10 个 2D + 11 个 3D）

用户关心的问题是「FEM 是否能与 ANSYS 和 Midas 都相同」。`midas_triangulate.py`
以 FEM 为**唯一参考**，对同一算例同时取三列数值，不做“两两互相比对后取大意”
的近似：

- FEM 侧：2D 读 `.result`，3D 读 `<stem>.report.txt`；
- ANSYS 侧：优先 `*_b4_disp.csv`；仅 2 个算例有 b4。其余 3D 用普通
  `*_disp.csv` / `*_ansys_disp.csv`，但先逐例验证与 FEM report 同荷载口径
  （9 例 worst ≤`4.7e-08`）。CB3D01 是反例：普通 `*_disp.csv` 节点 2 为
  `-4.724e-04`，b4 为 `-4.581e-04`，属另一工况，故该例只用 b4；
- Midas 侧：与 §2 同构建模，读 `DISPLACEMENTG` / `REACTIONG`。

| 算例 | FEM vs ANSYS 位移 | FEM vs Midas 位移 | 反力对照 | ANSYS vs Midas 位移 | 判定 |
| --- | ---: | ---: | ---: | ---: | --- |
| CB01 | 63 项，`2.245e-08` | 63 项，`2.275e-08` | 3 项（FEM vs Midas），`0` | 63 项，`3.367e-10` | PASS |
| CB02 | 93 项，`1.043e-06` | 93 项，`1.043e-06` | 4 项，`0` | 93 项，`4.088e-10` | PASS |
| CB03 | 63 项，`2.060e-08` | 63 项，`2.075e-08` | 3 项，`5.302e-13` | 63 项，`2.607e-10` | PASS |
| CB04 | 63 项，`2.848e-08` | 63 项，`2.852e-08` | 3 项，`0` | 63 项，`4.159e-10` | PASS |
| CB05 | 63 项，`3.121e-08` | 63 项，`3.131e-08` | 2 项，`9.396e-09` | 63 项，`2.372e-10` | PASS |
| NL01 | 63 项，`2.245e-08` | 63 项，`2.275e-08` | 3 项，`0` | 63 项，`3.367e-10` | PASS |
| NL03 | 63 项，`2.848e-08` | 63 项，`2.852e-08` | 3 项，`0` | 63 项，`2.733e-10` | PASS |
| NL04 | 33 项，`2.938e-08` | 33 项，`2.923e-08` | 2 项，`0` | 33 项，`2.023e-10` | PASS |
| NL05 | 75 项，`8.056e-07` | 75 项，`8.057e-07` | 3 项，`6.419e-09` | 75 项，`3.558e-10` | PASS |
| NL06 | 63 项，`3.201e-08` | 63 项，`3.196e-08` | 3 项，`4.000e-13` | 63 项，`3.060e-10` | PASS |
| CB3D01 | 186 项，`3.762e-08` | 186 项，`3.752e-08` | 8 项（ANSYS b4 vs Midas），`0` | 186 项，`4.567e-10` | PASS |
| CB3D02 | 186 项，`3.277e-08` | 186 项，`3.264e-08` | 8 项（ANSYS b4 vs Midas），`2.060e-11` | 186 项，`6.180e-10` | PASS |
| CB3D03 | 78 项，`2.599e-08` | 78 项，`2.603e-08` | 9 项，`1.530e-10` | 78 项，`2.965e-10` | PASS |
| CB3D04 | 144 项，`4.016e-08` | 144 项，`3.828e-08` | 6 项，`0` | 144 项，`1.879e-09` | PASS |
| CB3D06 | 186 项，`3.582e-08` | 186 项，`3.562e-08` | 8 项，`0` | 186 项，`4.703e-10` | PASS |
| CB3D07 | 186 项，`4.722e-08` | 186 项，`4.737e-08` | 8 项，`0` | 186 项，`4.340e-10` | PASS |
| CB3D08 | 186 项，`4.403e-08` | 186 项，`4.387e-08` | 8 项，`0` | 186 项，`4.703e-10` | PASS |
| CB3D09 | 120 项，`2.556e-08` | 120 项，`2.572e-08` | 12 项，`2.344e-10` | 120 项，`2.253e-09` | PASS |
| CB3D18 | 102 项，`3.825e-08` | 102 项，`3.836e-08` | 14 项，`3.556e-10` | 102 项，`3.971e-10` | PASS |
| CB3D24 | 12 项，`0` | 12 项，`0` | 6 项，`0` | 12 项，`0` | PASS |
| CB3D30 | 78 项，`0` | 78 项，`1.279e-13` | 31 项，`0` | 78 项，`1.279e-13` | PASS |
| **合计** | **2106** | **2106** | **147** | **2106** | **21/21 PASS** |

五组（含两类反力组）合计 **6465 项逐值检查，0 失败**。FEM 与两商业软件的
位移差均在 `1.05e-06` 以内（最大为 CB02），两商业软件互比在 `2.26e-09`
以内（最大为 CB3D09）。

CB3D32 未纳入三方：其 ANSYS 普通位移与 FEM report 有 19 项约 `8.6e-03`
偏差（Timoshenko 剪切口径不同），归档又无 b4 节点化口径位移，不能在
同荷载口径下做三列比较；它仍由 B 类 Midas 静力对拍器单独锁定。
CB3D24/CB3D30 的 Midas 侧按 `K0Z→±EIz·κ0z` 节点力矩折算，与 §11.1 同口径。

口径边界（不扩大结论）：

1. 3D 的 FEM report **没有反力段**，因此 CB3D01 的反力组是
   「ANSYS b4 反力 vs Midas 反力」，不是 FEM 反力；10 个 2D 算例才有
   FEM `.result` 反力逐值对照。
2. 两个商业软件之间的位移交叉印证达到 `1e-10` 量级，FEM 与两者分别为
   `1e-8` 量级，差值在 FEM 报告 8 位有效数字的舍入范围内。
3. 内力口径不同：Midas 表走一致节点荷载，ANSYS 归档为真实分布荷载端力。
   内力对拍需用 nodalized FEM 参考，已在 §3.1、§9.6 单独登记，不在本表内。
4. 三方结论目前覆盖 CB01、CB3D01 两个算例，不推及全部 20 个对拍算例。

### 10.2 IND01 独立手写 APDL 与 Midas 交叉验证

`midas_compare_ind01.py` 用 CB01 同构 MCT 在 Midas 建模，把结果与 IND01
**独立手写**（非 `spec_to_apdl` 产物）的 APDL 输出逐值对拍：

| 类别 | 项数 | 坏值 | 最差相对误差 |
| --- | ---: | ---: | ---: |
| 位移 | 63 | 0 | `3.367e-10` |
| 反力 | 3 | 0 | `0` |
| 梁内力 | 240 | 0 | `1.0000147e-06` |
| **合计** | **306** | **0** | **PASS** |

反力参考取 CB01 `.result`（IND01 的 `*_reac.csv` 为 APDL 数组写出的累计量，
非支座节点不可逐值比）；梁内力取 `nodalized_force_ref("CB01")`，因为 MCT
使用一致节点荷载，而 IND01 原始 `*_elem.csv` 是真实分布荷载端力。
最差项 `E13:2/4-M` 的 `1e-06` 来自 FEM 节点化参考的 8 位有效数字输出精度，
不是求解器差异。

### 10.3 CB3D14 Midas 可表达性尝试（未完成，不宣称通过）

CB3D14 不是普通 3D `.dat` 算例：它是单根 CABLE 单元的 Ernst 等效弹模探针，
FEM 侧为 `cable_sag_probe.exe` 调内核闭式，ANSYS 侧为 80 段 LINK180 +
`NLGEOM,ON` + 逐段 `INISTATE,EPEL` 初应变 + 水平均布节点自重，
对比量是 `T(L0)` 曲线、跨中垂度 `f` 与 Ernst 切线 `dT/dL0`。

本轮按官方 API schema 做了建模可行性验证（探针 `out/_cb3d14_probe.py`，
非正式对拍脚本）：

| 环节 | API 字段 | 结果 |
| --- | --- | --- |
| 材料 / 截面 | `/db/MATL` E=195 GPa；`/db/SECT` VALUE A=0.006 | 接受 |
| 节点 / 约束 | 81 节点 X-Z 平面；全节点锁 Y，两端锁 X/Z | 接受 |
| 索单元 | `/db/ELEM` `TYPE=TENSTR`, `STYPE=3`, `CABLE=3`, `NON_LEN=L0_seg/L_seg≈0.9992` | 接受 |
| 荷载 | `/db/CNLD` 逐节点 FZ（端点半载 -288.78 N，内部 -577.56 N） | 接受 |
| 几何非线性 | `/db/NLCT` `NONLINEAR_TYPE=GEOM`, `ITERATION_METHOD=NEWTON`, 100 步 / 200 迭代 | 接受 |
| 求解 | `/doc/saveas` 成功，`/doc/anal` **300 s 超时** | 未取得结果 |

因此**不把 CB3D14 计入 Midas 已对拍算例**，也不宣称三方一致。
其既有结论仍是：FEM 闭式解与 ANSYS 分段索链 7/7 PASS（见
`cases/CB3D14_cable_sag_ernst/cb3d14_cable_sag_compare_report.txt`）。
后续复核进一步确认：即使换成最小 2 节点悬臂梁、`NLCT` 按官方 schema
写 `GEOM/NEWTON/20 步` 且去掉 `LOAD_FACTORS`，`/doc/anal` 仍弹
「遇到不适当的参数。」并阻塞 API。因此**本机 Midas 云端 API 的几何非线性
分析通道不可用**，不是 CB3D14 索参数单独的问题。悬索/组合成桥态与 D 类
非线性路径均不能经此通道新增对拍；在此之前维持 B/C/D 边界不变。

**2026-12-03 GUI 复核**：不经过 API，直接用 Midas Civil NX 2026 GUI 打开
`out/midas_cb3d14_probe.mcb`：窗口标题包含该 `.mcb`，模型树显示 81 节点、
80 单元、1 材料和「非线性分析数据」；在「分析 → 运行分析」点击后，
Midas 弹出 `CIVILNX / 遇到不适当的参数。`，没有进入求解。随后在 GUI 的
「非线性分析控制」中把加载步骤降为 20、子步骤迭代降为 50，并去掉荷载
控制与能量控制，仅保留位移控制，再次运行仍得到同一错误。截图证据见
`out/midas_gui_cb3d14_opened.png`、`out/midas_gui_cb3d14_run_analysis.png`、
`out/midas_gui_cb3d14_nonlinear_dialog2.png` 与
`out/midas_gui_cb3d14_min_nonlinear_run.png`。因此该失败不是 API payload
字段问题，也不是 CB3D14 的 100 步/200 迭代参数过大；**当前 Midas GUI 与
API 两条通道都不能求解该几何非线性单索链**。CB3D14 仍不计入 Midas
已对拍算例，FEM↔ANSYS 7/7 PASS 的既有结论不变。

---

## 11. C 类可比子集验证（2026-12-01）

C 类的 14 项都含本程序特有口径，**不能整例宣称 Midas 通过**。本轮按
「只比可比量」的原则，先完成 5 项：

| 算例 | 可比子集 | 项数 | 坏值 | 最差相对误差 | 判定 |
| --- | --- | ---: | ---: | ---: | --- |
| CB3D24 | κ0→等效节点力矩，位移 + 反力 | 18 | 0 | `0` | PASS |
| CB3D30 | 阶梯 κ0→等效节点力矩，位移 + 反力 | 109 | 0 | `1.279e-13` | PASS |
| CB3D26 | 小转角共转 κ0，Midas 线性 vs FEM 探针 + ANSYS | 4 | 0 | `4.167e-06` | PASS |
| NL02 | JTG D60 车道等效静力节点荷载，位移 + 梁内力 | 303 | 0 | `0` | PASS |
| NL07 | 主跨 Pk 口径等效静力节点荷载，位移 + 梁内力 | 303 | 0 | `0` | PASS |
| **合计** | — | **737** | **0** | — | **5/5 PASS** |

### 11.1 无应力曲率 κ0 的 Midas 表达

FEM 内核把 `*EN ... K0Z=` 折算为单元固端力矩
`MZ(i)=−EIz·κ0z`、`MZ(j)=+EIz·κ0z`（见
`ansys_bridge_curvature.py::curvature_equivalent_loads`）。Midas 无原生
「无应力曲率」参数，故把这一对力矩写进 `/db/CNLD`，再比较：

- **位移**：Midas `DISPLACEMENTG` 对 FEM `<stem>.report.txt`（CB3D24/30）；
- **反力**：Midas `REACTIONG` 对 ANSYS `*_ansys_reac.csv`，
  只取实际约束自由度（CB3D24/30）；
- **CB3D26**：Midas 线性解只对 FEM 共转探针与 ANSYS NLGEOM 的
  `UY(节点2)`、`ROTZ(节点2)` 两项。共转几何缩短 `UX≈−1.25e-4`
  属线性模型不具备的量，**明确不列入**；大转动工况仍只认 FEM 圆弧闭式锚点。

该子集证明的是「κ0→等效节点力矩」映射与 Midas 线弹性解一致，
不表示 Midas 支持无应力曲率本构。

### 11.2 车道荷载的 Midas 表达

NL02/NL07 通过 `cases/midas_case_export.py` 导出 MCT。两个算例的
`elem_loads`/自重折算项均为 0（车道荷载已在 `.result` 前处理成节点荷载），
FEM 折算等价性复核 `0.00e+00`。Midas 对拍取：

- 位移：FEM `.result` 的 `(node,{u,v,rot})`（归档无 ANSYS `_disp.csv`）；
- 反力：FEM `.result` 的 `reaction`，两例均为空集合，故反力项为 0；
- 梁内力：`nodalized_force_ref` 的 I 端与 1/4、2/4、3/4 截面，
  与 §3.1 同口径排除 J 端。

这只验证**等效静力节点荷载**下的线弹性响应；JTG D60 影响线包络、
冲击系数、组合仍是本程序后处理层，Midas 移动荷载未参与，不扩大结论。
`Pk=340 kN`（全桥）与 `Pk=300 kN`（主跨）的口径差异见 §7.3。

### 11.3 仍无 Midas 可比子集的 8 项

| 算例 | 未做原因 |
| --- | --- |
| `CB3D11_suspension_earth_anchored`、`CB3D12_suspension_self_anchored`、`CB3D15_suspension_cable_selfweight` | 核心量是 `cable_solver.exe` 找形/无应力索长与成桥态，Midas 静态工况无对等 API 路径；`.dat` 的 `*FILL`/`*DO`/`*HANGER` 展开后也只是找形输入，不是同一工况 |
| `CB3D25_combo_cooperative`、`CB3D27_combo_dual_plane`、`CB3D29_combo_kernel_find` | 协作体系内力分担与内核找形为专用机制，Midas 需未知荷载系数/施工阶段另行定义，当前 API 通道未打通 |
| `aod_2026` | 位移相关变速比机构为自定义离散单元，Midas 无同构单元 |
| `inerter_ce` | 惯容/CE 缩聚为 opt-in 内核能力，Midas Civil 无对等单元 |

`CB3D31_creep_kappa` 已在 §7.2 以 FEM+ANSYS+闭式解完成专项复核（54/54 中
含其 8/8），但不计入 Midas 对拍项。

### 11.4 其余 18 项的现有验证证据（非 Midas）

为区分「未做 Midas」与「完全未验证」，对 C 类剩余 8 项与 D 类 10 项逐项核对归档：

| 分组 | 算例 | 已有第三方/独立验证证据 | Midas 状态 |
| --- | --- | --- | --- |
| D | CB3D10、CB3D16、CB3D17、CB3D19、CB3D21、CB3D22、CB3D23 | 各带 FEM↔ANSYS NL `compare_report.txt`，归档判定 PASS | 未对拍（需几何非线性/弧长/阶段 API） |
| D | CB3D13 | 成桥平衡 + 架设 + NL 三份 compare report，归档判定 PASS | 未对拍（施工阶段路径） |
| D | CB3D05、CB3D28 | 前者 cable solver smoke report；后者组合成桥态 NL compare report | 未对拍（专用求解分支） |
| C | CB3D11、CB3D12、CB3D25、CB3D27 | FEM 找形 ↔ ANSYS BEAM4+LINK180 NLGEOM compare report，归档判定 PASS | 未对拍（索初应变 + 几何非线性） |
| C | CB3D15、CB3D29 | 索自重/内核找形专项 report，归档判定 PASS | 未对拍（内核专用机制） |
| C | aod_2026、inerter_ce | `aod2026_report.html`、`compare_td_report.txt` + `verify_ce_inerter_report.txt`，闭式/时程锚点 | 未对拍（自定义离散单元） |

这 18 项的归档报告判定均由 `cases/run_all.py check`（45/45）锁定为 PASS，
说明**并非完全未验证**：FEM↔ANSYS 或闭式解证据已存在。本轮新增的
Midas 证据只覆盖 §3/§3.3 的 20 个算例、IND01、5 个 C 类可比子集和
§10 的 21 个三方算例；上述 18 项仍不计入 Midas 结论。

---

## 12. Midas 功能差距对标（2026-12-02）

本报告记录“已经做了哪些 Midas 数值对拍”。若问题是“Midas 软件还有哪些功能 FEM 尚未实现”，
见 `cases/midas_feature_gap.md`。该文件以 Midas Civil NX 2026 功能表 A0-A8 / M1-M5 为基线，
逐项区分**功能实现状态**、**第三方对拍状态**与**规范设计闭环**，并给出 P0/P1/P2 优先级。
它不改写本报告任何 PASS 结论，也不自动升格 `能力边界矩阵.md` 的 Y/P/N。

---

## 13. P1-1 动力后处理闭环（2026-12-02，不属 Midas 对拍）

按 `cases/midas_feature_gap.md` 的 P1 顺序，先补齐反应谱与线性时程的
**桥梁主链 opt-in 后处理**。本节明确不是 Midas 对拍结果，不并入前面任何
PASS 计数。

- 实现：`ModelSpec3D.spectrum_cases` / `time_history_cases` 只作为数据位，
  **不写进 `.dat`**；`solver_3d.solve()` 在模态结果出来后调用
  `dynamic_3d.apply_dynamic_cases()`，结果只挂 `SolveResult.dynamic`，
  静力/模态/屈曲与既有报告逐位不变。
- 反应谱：`dynamic_3d.spectrum_response()` 逐阶取用户给定 T–Sa 谱的
  `Sa`、`Sd=Sa/ω²`，按 SRSS / CQC 组合节点位移与基底剪力。单阶解析锚点
  `V=m·Sa`、`u=Sa/ω²` 精确命中。
- 线性时程：`dynamic_3d._newmark_mode()` 在模态坐标上做平均加速度
  Newmark（β=1/4、γ=1/2），再叠加回节点。无阻尼阶跃荷载与闭式解
  `u_max=2a₀/ω²` 相对误差 `1.2e-06`。
- 结果出口：`result_3d.tables()` 出 `dynamic_summary_table` /
  `spectrum_mode_table`，`report_3d.build_document()` 只在真有工况时出
  「动力工况（opt-in 模态后处理）」章；无工况时报告与校核不变。
- 守卫：`cases/verify_dynamic_3d.py` **32/32**（含零污染、负例、解析锚点、
  真跑同链）。能力矩阵 3D 的「反应谱」「线性时程」两格升为 Y，均限定为
  **模态后处理口径**。

边界（不得写成已实现或已对拍）：谱由用户给定，程序不查 JTG 设计谱；
内核只给非负有效参与质量，Γ 取正幅值，CQC 交叉项不抵消负相关振型，
结果偏保守；不含多点激励、行波、风振、逐自由度直接积分与非线性动力；
Midas 动力端点（谱函数 `/db/SPFC`、谱工况 `/db/SPLC`，时程工况 `/db/THIS`、
时程函数 `/db/THFC`；旧登记的 `/db/SPECTR` 并非官方端点）尚未取得本体真跑，
动力结果没有 Midas 对拍。

---

## 14. P1-2 车辆列阵与 Tracer（2026-12-02，不属 Midas 对拍）

按 P1 顺序补齐第二项。内核 `example_influence.exe` 已能输出单位荷载影响线，
但 BridgeStudio 此前只有 q/P 最不利布载包络，没有车队对象和逐位置效应。

- 实现：`BridgeSpec.moving_load_cases` 只作 opt-in 数据位，**不写进 `.dat`**；
  `vehicle_load_2d.py` 解析 `<stem>_influence_lane1.txt`，按轴重/轴距逐位置
  线性叠加，出响应包络与 Tracer（里程、时间、响应），进 2D 报告表。
- 解析锚点：三角影响线上单轴峰值 `P·ηmax`、双轴线性叠加、正反方向对称、
  里程外轮重不计、速度写入时间列，全部精确命中。
- 内核真跑：给临时 `.dat` 追加 `*INFLUENCE 1 FORCE 1 M 2`，真写出影响线
  文件后扫描双轴车队，峰值有限且为正（实测 37950 N，随影响线量纲变化）。
- 守卫：`cases/verify_vehicle_load_2d.py` **26/26**（含零污染、负例、
  缺文件 skipped、报告章 opt-in 与真跑同链）。

边界：这是 1D 纵向影响线 + 既有横向系数，不是 Midas 二维影响面；不含
车桥耦合、轴重动力冲击；峰值依赖扫描步长并在报告中写明。Midas 移动荷载
端点未验证，本节不并入前面任何 Midas PASS 计数。

---

## 15. P1-4 施工工法向导（2026-12-03，不属 Midas 对拍）

按推荐顺序补齐第二项。`construction_wizard.py` 只把已有建造器的
`*STAGE` 序列参数化，不改 FEM-Eigen 内核，也不生成新的 `.dat` 语法：

- 工法入口：2D 逐跨施工、2D/3D 斜拉悬臂、3D 拱肋分段吊装、3D 梁格逐跨浇筑，
  另收中文别名（逐跨施工、悬臂施工、拱肋吊装、梁格逐跨等）。
- 产物：`ErectionPlan.tables()` 给出「工法摘要 + 阶段计划」两张表，逐阶段列
  激活/钝化单元数、荷载项、索张拉、预应力束、CE 覆盖和龄期；可写单文件 HTML。
- 守卫 `cases/verify_construction_wizard.py` **29/29**：五种工法均生成非空阶段
  序列且 `.dat` 含 `*STAGE`，阶段表行数与模型一致，中文别名归一，不支持工法
  显式拒绝，既有建造器默认不被改动，2D 逐跨真跑有内力。

边界：这是既有阶段序列的参数化向导，**不是 Midas ILM/FCM/MSS/FSM 工法向导**；
一般顶推工法在 FEM-Eigen 无同构输入，显式拒绝；组合截面阶段切换 MAT/SECT
亦不由本向导自动推断，后续 §48 另给显式 CSCS → separate-element 转换器。
本节不并入任何 Midas PASS 计数。

---

## 16. P1-5 钢束几何对象与 PSC 辅助表（2026-12-03，不属 Midas 对拍）

按推荐顺序继续第三项。`tendon_geometry.py` 只补 Python 侧钢束几何与信息性
结果表，不改 FEM-Eigen 内核，也不把已有等效荷载/分项损失重新包装成新能力：

- 几何对象：`TendonDef` / `TendonPoint3D` 支持抛物线
  `z=z0+(z1-z0)t+4·sag·t(1-t)` 与空间折线；`sample()` 出 x/y/z/斜率，
  `length()` 对抛物线做 Simpson 积分、对折线逐段求和，直线束长与弦长一致。
- 批量生成：`generate_tendons()` 按跨表与横向偏移生成确定编号/阶段序号，
  重复偏移显式拒绝；同参两次生成逐字段一致。
- 等效荷载候选：只有 `PARABOLIC`、首尾等高、给了 `elems` 的束才给
  `Prestress3D` 候选；折线、两端不同偏心、缺单元链都写明原因拒绝，
  候选表不自动写 `.dat`，须调用方显式构造才会进入求解。
- PSC 辅助表：`psc_check_table()` 取同批 FEM `stage prestress force` 的 Pe，
  出 σpe=Pe/Ap、0.75fpk 信息性比较与平均力弹性伸长量粗估
  `(P+Pe)·L/(2·Ap·Ep)`；缺结果或缺面积写“未做”，不摆零值空表。
- 接入：`ModelSpec3D.tendons` 默认空，空时 `.dat` 与结果表逐位不变；
  非空时 `result_3d.tables()` 出四张表，`report_3d.build_document()` 出
  「钢束几何与 PSC 辅助表（设计辅助）」章。守卫
  `cases/verify_tendon_geometry.py` **40/40**。

边界：不是 Midas Tendon Profile Converter / PSC 箱梁桥向导 / 钢束应力与
伸长量规范验算；`Ap/fpk/Ep` 不写进内核输入，等效荷载法仍不建力筋单元、
不算次内力与筋-混凝土协同。本节不并入任何 Midas PASS 计数。

---

## 17. P1-6 FEM 内部求解性能基准（2026-12-03，不属 Midas 对拍）

补齐 P1 最后一项。`performance_benchmark.py` 只建立 BridgeStudio 调现有
FEM-Eigen 3D 梁格 exe 的绝对规模—耗时—内存关系：

- 三档口径：既有 `build_box_grillage_3d` 固定 3 跨连续箱梁，仅以
  `panel/n_lines` 分档，规模为 small 69 节点 / 112 单元 / 414 DOF，
  medium 225 / 400 / 1350，large 623 / 1150 / 3738；同一档两次
  build + `to_dat()` 的规模与字节数完全一致。
- 两层运行：`scale_scan()` 纯 Python，CI 可跑且不调用 exe；显式
  `performance_benchmark.py --run` 才调用 `example_3d_grillage.exe`，
  记录墙钟、psutil 子进程峰值 RSS、Python tracemalloc 峰值，
  以及 CPU / 逻辑核数 / OMP·MKL·OPENBLAS 线程环境变量 / exe SHA256。
- 本机实测：exe SHA256 `b170ba73d63fd335c88698ed63f1cac5fa93a8ecd95012ec4309f34cc06b1ade`，
  Windows 10 / Python 3.13.5 / 8 逻辑核；墙钟
  **0.111 / 0.277 / 0.705 s**，峰值 RSS **8.5 / 10.2 / 16.1 MB**，
  Python tracemalloc 峰值 **3.17 / 2.45 / 7.28 MB**。
- 产物：`out/performance_benchmark/benchmark.json` 与 `benchmark.md`，
  独立目录，不改任何既有 `.dat`、归档 golden 或 FEM-Eigen 源码。
- 守卫：`cases/verify_performance_benchmark.py` **18/18**，含“扫描阶段
  禁止调用 exe”注入、规模单调、确定性、opt-in 真跑与内存缺失不补零。

边界：墙钟含 exe 启动、模型读入、求解与 summary 落盘，不含模型构建；
psutil 缺失时 `peak_rss_mb` 记 `null`，不写 0 冒充测量值。本基准不调用
Midas、不与 Midas 比性能，也不构成数值正确性或规范合格判定，不并入
任何 Midas PASS 计数。

---

## 18. P1-UI Streamlit 工作台（2026-12-03，不属 Midas 对拍）

把 P0/P1 后端能力接进 Streamlit，但不改 FEM-Eigen 内核、不改既有算例：

- 保留原「自然语言 → 参数面板 → 求解 → 报告」主链；新增
  `workbench_config.py` / `ui_workbench.py` 作为结构化高级输入真源与
  专业结果视图。
- 高级输入分六页：温度与边界、动力工况、车辆列阵、钢束 / PSC、
  施工与性能、配置与校验。支持表格编辑、T–Sa / 时程 / 轴列 CSV 导入、
  完整配置 JSON 导入导出、Midas payload 预览与施工阶段计划预览。
- 温度与梁端释放走 FEM 已有 `.dat` 段；动力 / 车辆 / 钢束 / ELNK-RIGD-OFFS /
  施工 / 性能全部是 opt-in 数据位或后处理，默认空配置不改 `.dat`。
- `diagram_tables` 开关接入 `ModelDoc.solve → solve_2d / solver_3d`，
  结果页新增分组专业视图：动力、车辆、钢束 / PSC、SFD / BMD、
  7DOF / 预应力；可同源重生成四出口计算书。
- 守卫 `cases/verify_workbench_ui.py` **50/50**，覆盖零污染、非法配置、
  CSV 解析、钢束批量可复现、求解开关签名、UI 接线与结果分组。

边界：这是 Streamlit 工作台升级，不是 Midas GUI 等价物；没有模型树、
图上点选、钢束绘制、云图动画、快捷键与 Midas 式工作流。本节不并入
任何 Midas PASS 计数。

---

## 19. FEM 复现 Midas 官方 GUI 算例：10_Cable_Stayed_Forward（2026-12-03）

方向与前面各节相反：前面是「BridgeStudio/FEM 建模 → 送 Midas 对拍」，本节是
「**Midas 官方教程模型 → 反建 FEM 等价模型 → 与 Midas GUI 结果对拍**」，用于回答
“GUI 已被驱动、FEM 独立求解器能否复现 Midas 官方斜拉桥算例”这一判别问题。

- **GUI 事实**：`out/midas_reference/official_cable_models/10_Cable_Stayed_Forward.mcb`
  （Midas 技术支持页官方附件，`MCVL` 头，35 节点 / 40 单元 / 4 材料 / 4 截面）
  经 GUI「文件 → 打开 → 分析 → 运行分析」成功求解，日志 `TOTAL SOLUTION TIME... 6.02 [SEC]`，
  **无** `遇到不适当的参数。` 弹窗。对照 §10.3 的 CB3D14 几何非线性单索链：GUI 与
  API 两通道均失败，证明失败是该模型/路径本身，而非“AI 不能驱动 GUI”或本机 Midas 整体故障。
- **反建脚本**：`out/midas_reference/wagle_fem/build_and_run.py`（out/ 忽略目录，产物不入库）。
  经 Midas API `/db/NODE`…`/db/BMLD` 读回节点、BEAM/TRUSS 单元、材料、截面、约束、
  `*PTNS` 索初张力、`*BMLD` 梁荷载，转 FEM-Eigen 3D `.dat`（`*GRAVITY`/`*ELEMENT_LOAD`/
  `*CLOAD`/`*SPRING` 两节点弹簧），tonf-m → N-m-Pa（×9806.65）。
- **弹性连接口径**：Midas ELNK 塔梁连接（SDR 竖向 500000 / 横向 100000000 / 纵向 1000 tonf/m）
  以塔节点 26/27 → 主梁节点 5/17 的 `*SPRING` 两节点弹簧表达；经 6 组候选映射扫描
  ，选定全局 `UX=1000 / UZ=500000 / UY=100000000 tonf/m` 组合（默认无弹簧、交换、
  三种错配组合的 rms 分别高 1~2 个数量级，见脚本注释）。这是本算例的显式建模简化，
  不是 FEM 内核新产品能力。
- **对拍结果**：7 个工况 × 35 节点 × 6 位移分量，全部 PASS，**最大绝对误差 `4.08e-05 m`
  （Self Weight，节点 11 DZ，−0.116152 vs −0.116193 m）**，各工况 rms `9.5e-10 ~ 6.95e-06 m`。
  自重工况绝对误差约 4e-5 m 对应相对误差 `~3.5e-04`，受 8 位有效数字输出与弹性连接简化限制；
  张拉 / 顶升工况误差在 `1e-8 m` 量级。明细见
  `out/midas_reference/wagle_fem/comparison_summary.txt`，可 `build_and_run.py` 逐位复现。
- **梁内力边界**：FEM `.report.txt` 只给 i 端内力；与 Midas BEAMFORCE 的 `I[节点]` 相比，
  轴力最大差 `8.6e+03 N`（相对 ~1e6 N 量级约 0.86%，主因是索初张力等效节点力与
  Midas 索单元张拉的分配差）；剪力/弯矩存在局部轴符号约定差（Vz、My 反号），
  桥塔竖杆（单元 21/22，沿 Z）的 Mz 分量因两程序局部轴定义不同不可直接对等。
  故**本节主判据为位移，梁端内力不作逐值 PASS 计数**。

边界：本节是“用 Midas 官方 GUI 算例检验 FEM 独立求解器”的交叉验证，
不构成 CB3D14 通过 Midas 的证据，不并入 §1 的 2D/3D PASS 计数，也不把
10_Cable_Stayed_Forward 计为 BridgeStudio 既有算例。它证明：GUI 自动化链路可用、
FEM-Eigen 3D 梁-索-弹簧线弹性静力链能复现 Midas 官方斜拉桥位移响应。

---

## 20. 悬索桥 FEM↔Midas GUI 对拍尝试与边界（2026-12-03，未达逐值 PASS）

承 §19，用户要求“悬索桥也用 FEM 验算 GUI”。本轮结论是：**GUI 建模与线性分析
通道可用，但悬索体系不构成同口径线性对拍模型，故不给出 Midas 逐值 PASS；
悬索桥的数值正确性仍由 FEM↔ANSYS 非线性通道保证。**

- **GUI 建模可达**：把 CB3D11 成桥几何（50 节点 / 65 单元 / 37 节点荷载，
  主缆 CABLE→TRUSS）经 API `/db/NODE`…`/db/CNLD` 送入
  `out/midas_susp11_linear.mcb`，`/doc/anal` **7.5 s 完成、无参数错误弹窗**，
  再次证明 GUI/API 链路正常、本机 Midas 线性求解器可用。
- **线性对拍不成立（两条独立证据）**：
  1. FEM 线性内核对“共线 `*FILL` 主缆链”与“零初应变抛物线单索”都奇异
     （`零刚度自由度…节点2 第2自由度`、`相对残差过大 885`）：索的横向刚度来自
     轴力几何刚度 `Kg=(N/L)·(I−n⊗n)`，而 FEM 静力刚度 K 不含 Kg——
     `assembleGeometricStiffness3D` 唯一调用点在屈曲求解（约 1594/1624 行）。
  2. Midas 同构线性 TRUSS 模型在 19 个主缆/塔顶节点位移达 `1e11~1e12`
     量级（病态），补纯桁架节点转动约束后仍病态。两程序对“仅轴向连接节点”
     的自由度处理不同（FEM `buildDofMap3D` 给 3 平动并消零刚度，Midas 装配 6 DOF），
     不构成同口径可比模型。
- **根因不在工具**：Midas 悬索桥专题教程（§四）明确：索体系精确平衡态必须走
  “几何刚度初始荷载 + 悬索桥分析控制”的**非线性**通道；该路径与 §10.3 CB3D14
  一样在本机报“遇到不适当的参数”。这是口径/通道问题，不是 AI 驱动 GUI 失败，
  也不是 Midas 整体故障（§19 官方斜拉桥模型 6.02 s 正常求解）。
- **FEM 侧悬索验证证据（非 Midas）**：CB3D11 地锚式成桥态 FEM cable_solver
  FormFinding ↔ ANSYS BEAM4+LINK180 NLGEOM，位移 243 项相对 `6.145e-04`、
  索力 37 项相对 `7.129e-06`、反力 12 项相对 `4.496e-06`，全 PASS；
  CB3D12/13/14/15 同类 FEM↔ANSYS/闭式解对拍见各算例 compare_report。

边界：本节不并入 §1 的 2D/3D PASS 计数，不把 CB3D11 等计为 Midas 已对拍算例，
也不宣称“悬索桥已通过 Midas 对拍”。可复现证据在
`out/susp_gui_fem/evidence.txt`（`boundary_evidence.py` 生成，纯离线只读）：
FEM 线性病态、Midas 线性病态、Kg 只在屈曲装配三条，以及现有 FEM↔ANSYS 证据。
后续若要真正的悬索 Midas 对拍，须先让本机 Midas 悬索桥非线性通道可用
（排查安装/授权/模块），或按官方教程用 Suspension Bridge Wizard 重建模型走非线性。

## 21. Suspension Bridge Wizard 建模通道验证（2026-12-03）

用户要求"专攻 Wizard 建模那条路"。结论：**Wizard 建模通道与 Midas 悬索
线性分析通道均可用**，且修正了 §20 的归因——病态来自"手建裸 TRUSS 模型
缺几何刚度初始荷载"，而非 Midas 悬索通道整体不可用。本节是通道可用性验证，
**不构成 FEM↔Midas 悬索位移 PASS，不并入 §1 的 2D/3D PASS 计数**。

### 21.1 Wizard GUI 建模成功

- 入口：结构 Ribbon → 索桥 SplitButton → 悬索桥（建模助手）。关键坑：
  **必须在空文档（`/doc/new`）下打开**，载入既有模型时该菜单项被禁用。
- 空文档缺材料/截面导致 Wizard 下拉为空；先经 API `/db/MATL` + `/db/SECT`
  定义 6 材料 + 6 截面（`out/susp_gui_fem/wizard_matsec.py`）后重开 Wizard，
  下拉正常显示"1: Cable Steel"等 6 项。
- 采用 Wizard 默认 3 跨自锚式几何（X=6.25~543.75 m，塔顶 Z=93.511 m，
  主跨 300 m，桥面系 25.447 tonf/m，m/tonf 单位）。点"确认"生成：
  **82 节点 / 81 单元，全部 TENSTR 索单元**（主缆 42 + 吊杆 39），每单元
  带 `NON_LEN` 无应力索长——几何刚度初始荷载的载体。模型存为
  `out/susp_gui_fem/midas_wizard_susp.mcb`（193 KB）。

### 21.2 Midas 悬索线性分析成功（无病态）

- API `/doc/anal` 运行 7.46 s、返回 200、无"遇到不适当的参数"弹窗。
- 位移表 246 行覆盖 82 节点，最大 |位移| `0.502 m`（节点 17），
  异常节点（>1 m）为 **0**。对比 §20 手建裸 TRUSS 模型 19 节点
  `1e11~1e12` 病态——差异根因是 Wizard 生成了几何刚度初始荷载，
  裸 TRUSS 没有，纯线性索在无 Kg 时奇异。

### 21.3 悬索桥分析控制（形状寻找）已探明但未执行

- 菜单"结构 → 索桥 → 悬索桥非线性分析 → 悬索桥分析控制"对话框已打开，
  默认：迭代 5 次、收敛 1e-5、初始内力法、工况"自重"系数 1。
- 跑"进行形状寻找分析"须先指定"更新节点组"与"垂点组"；Wizard 不自动建
  这两个结构组，API 也不暴露结构组表（GROUP/SGRP 均 404）。GUI 树可右键
  "结构组→新建"建组，但逐节点分配成本高。本轮未走此路，直接用 API
  `/doc/anal` 已得正常结果。

### 21.4 FEM 对拍口径的精确边界

- 尝试 FEM 反建 Wizard 模型（同节点/单元/材料截面/边界），把初张力
  `N0=E·A·(L−L0)/L0` 翻成初应变等效节点荷载
  （`out/susp_gui_fem/wizard_fem_compare.py`）。FEM 线性静力解出
  `2e7 m` 巨大位移，Midas 为 0.5 m。
- 根因（`FEM-Eigen/fem_3d.hpp`）：线性静力 `assembleStiffness3D` 把 CABLE
  当桁架、**完全不读 L0**；几何刚度 `assembleGeometricStiffness3D` 只在
  屈曲分析（约 1594 行）装配。Midas"几何刚度初始荷载"把初张力 N0 加进
  线性 K，FEM 线性 K 没有这一项，故仅有等效荷载而无 Kg 平衡即病态。
  这是内核能力边界（硬约束：不改 FEM-Eigen 内核），非 GUI/建模失败。

### 21.5 边界与证据

- Wizard 成桥态主缆水平分力反算 `2.94e7~3.09e7 N`，与抛物线粗估
  `H≈wL²/(8f)` 理论 `2.11e7 N` 同量级（比值 1.45，差异来自双索面分摊
  与跨中定位粗假设），仅作量级确认，不作 PASS 判据。
- 完整证据 `out/susp_gui_fem/wizard_evidence.txt`（5 条），可复现脚本
  `wizard_matsec.py`/`wizard_driver.py`/`read_wizard_result.py`/
  `wizard_fem_compare.py`/`wizard_selfcheck.py`。
- 悬索桥数值正确性仍由 FEM `cable_solver` ↔ ANSYS NLGEOM 保证
  （CB3D11~15，见 §20）。若要真正的 FEM↔Midas 悬索逐值对拍，须为 FEM
  线性静力增加"初始内力几何刚度"通道（涉及内核改动，本阶段不做），
  或让 FEM 走非线性 `cable_solver` 并与 Wizard 形状寻找分析同口径重建。

## 22. FEM↔Midas 专用数据传递换算层（2026-12-03）

用户指出"FEM 与 Midas 数据不是直接对应的，需要把其中一个换算成另一个的数据格式"。
新增独立模块 `fem_midas_transfer.py`（只做数据传递，不侵入内核、不改生产导出链、
不改既有算例任何一位结果），专门补齐 `mct_io.py` 不搬运无应力索长的缺口。

### 22.1 三种口径必须显式声明（实测，不猜）

- **L0 唯一权威 = FEM 侧绝对米数**（`*EN ... L0=` / `RealConst3D.L0`）。
- **Midas `NON_LEN` 同名字段两种单位**：
  - `LU_RATIO` = L0/chord，官方 `/db/ELEM` 文档规定 `CABLE=3` 区间 0.5~1.5；
  - `ABS_LENGTH` = 绝对米数，Wizard 建模后回读口径。
  - 实测 Wizard elem 1：chord=19.509038 m、NON_LEN=19.502951 m（比值 0.999688），
    81 根索全部为 ABS_LENGTH。`detect_convention()` 只给候选 + 歧义告警，不替用户拍板。
- **初应变分母是 L0**：`eps0=(chord−L0)/L0`，与 FEM 共转列式、ANSYS `INISTATE,EPEL`
  同源；写成 `/chord` 就差 O(eps²)。

### 22.2 换算闭环与 API

`l0_to_eps0` / `eps0_to_l0` / `l0_to_nonlen` / `nonlen_to_l0` / `eps0_to_nonlen` /
`nonlen_to_eps0` 均为纯函数；`fem_to_midas_db()` 产出可直接 POST 到 `/db/*` 的
payload（NODE/MATL/SECT/ELEM/CONS/CNLD/STLD），`midas_db_to_fem()` 反向还原
`ModelSpec3D` + 逐索 `CableLength`。材料 E 的 tonf/m²↔Pa（×9806.65）、明荷载合并、
支座沉降/弹性支承未搬运均有显式 notes/warnings，不静默丢数据。

### 22.3 往返验证（`cases/verify_fem_midas_transfer.py`）

- 纯换算：CB3D14 七个 L0 + Wizard 真实索段，往返最大相对误差 `1.422e-16` PASS；
- 模型级：Wizard 82 节点 / 81 单元 / 81 索 `/db` JSON → FEM → `/db` payload，
  节点坐标与索 NON_LEN 往返相对 `0.000e+00`，TYPE/MATL/SECT/STYPE/CABLE 逐字段一致 PASS；
- 口径守卫：把 Lu 误当 ABS_LENGTH，18.64 m 变 0.999 m（相对误差 0.946）被检出 PASS。
- 离线快照 `wizard_api/MATL.json`、`SECT.json` 由 `wizard_matsec.py` 同一组参数补齐，
  验证不依赖 Midas 在线。结果归档 `out/fem_midas_transfer_verify.txt`。

**边界**：本层只保证数据字段往返一致，**不宣称** FEM↔Midas 悬索位移 PASS——
求解通道差异（Midas 几何刚度初始荷载 vs FEM 线性静力无 Kg）仍在，见 §21.4。

## 23. Wizard 悬索 L0 落位与非线性重建（2026-12-03）

用户问：新增的 `fem_midas_transfer.py` 能否进一步验证过去 Midas 非线性走不通的算例。
结论分层：转换层是「数据口径」钥匙，只解开三把锁中的一把，不是让所有算例复活的开关。
据此按推荐路径做了第一步（不需要 Midas 在线）：把转换层还原的 L0 落位到 FEM 非线性通道。

### 23.1 三类算例的卡点层级（如实，不混为一谈）

- **CB3D14 / 单索找形：转换层够不着。** Midas GUI 与 API 都报
  `CIVILNX / 遇到不适当的参数`，降 NLCT 到 20 步/50 迭代仍拒算。对拍需双方都能算，
  Midas 无基准值，与数据格式无关。
- **手建裸 TRUSS 悬索 1e11~1e12 病态：不是转换层解决的。** Wizard 的 TENSTR+NON_LEN
  自带几何刚度初始荷载已绕开（`§21.3`）。转换层的作用是保住 NON_LEN 不被旧
  `mct_io.py` 丢掉（旧导出退化成几何长）。
- **Wizard FEM 反建 2e7 m：转换层能推进的一条。** 根因是
  `wizard_fem_compare.py` 把 N0 翻成等效节点荷载塞进**线性**静力，线性 K 不读 L0、
  Kg 只在屈曲装配。转换层恰好能做相反的事——按正确口径还原 L0，喂给非线性链。

### 23.2 新增模块与输入链

新增 `midas_cable_solver_adapter.py`（独立、不侵入内核/不改转换层既有 API）：
把 `CableLength` 的逐索 L0 写到内核真正读的**单元级覆盖** `*EN,id,n1,n2 L0=<m> W=<N/m>`
（截面级 `*R L0=` 只有 6 个截面、无逐索分辨力，见 fem_3d.hpp 的 `e.L0`/`e.w` 解析）。
关键坑：初版漏写 `*MAT`/`*REAL` 三元组，内核读不到截面（E/A=0）报「零刚度自由度」；
按 etype 分组补上后，81 根索 / 4 组三元组正确装配。
`W = DEN × 9806.65 × A`（tonf/m³→N/m³×m²），取自 Wizard MATL 的 DEN=7.85。
`MODE=STATIC` 且不写 `*SUSP_BRIDGE`——一旦写悬索段内核会走 `formFindSuspension`
找形（L0 变输出）且明确拒绝 STATIC，要的是「给定 L0 求非线性平衡」。

### 23.3 结果（`cases/verify_wizard_nonlinear_rebuild.py`）

- 转换层：82 节点 / 81 索 / 43 约束，L0 按 ABS_LENGTH 还原 5.331~57.832 m PASS。
- 落位：81 条 `*EN`，每条带 L0= 与 W=（769.8~38491.1 N/m）PASS。
- **非线性求解收敛**：`cable_solver.exe MODE=STATIC`，83 次迭代 19.5 ms，converged=1，
  不再是线性链的 2e7 m 病态。
- 位移：82 节点 × 3 平移 = 246 分量，FEM max|U|=0.501972 m vs Midas 0.501976 m，
  **max|Δ|=3.098879e-05 m、mean|Δ|=4.033811e-06 m、max rel=1.5699e-03**
  （median rel 6.78e-05）PASS。
- **反向对照（证明非巧合）**：去掉全部 `*EN ... L0=`（等价旧 mct_io 丢 NON_LEN），
  max|Δ| 从 3.10e-5 m 退化为 1.1759 m，放大 **37946 倍**——还原的 L0 是复现
  同一平衡态的关键量。
- 索力粗算 `EA·(L−L0)/L0=3.0606e7 N`（eps0=3.121e-04）与 Wizard 独立反算
  `2.94~3.09e7 N` 同量级；`cable_solver` 加载自重后给 7.3e7~9.6e7 N，
  量级差异源于纯索快照缺梁塔单元、边界与实桥不同，不作精确判据。

### 23.4 边界（严格口径，不虚报）

这是**同源重建**：FEM 的节点坐标、截面、材料、L0 全部来自同一份 Wizard `/db` 快照，
Midas 位移也来自同一次 Wizard 线性分析（+几何刚度初始荷载）。它证明的是
「转换层数据口径正确 + FEM 非线性通道能到达同一平衡态」，**不宣称独立 FEM↔Midas
悬索对拍 PASS**。要真正独立对拍仍缺两块：(a) Midas 形状寻找成桥态基准（需 GUI 建
「更新节点组/垂点组」，API 的 GROUP/SGRP 均 404）；(b) 一份不共享几何/L0 的独立
建模。CB3D14 仍不计入。归档 `out/wizard_nonlinear_rebuild_verify.txt`。

## 24. Midas 形状寻找成桥态交叉验证（2026-12-03）

用户放行继续攻「Midas 在线那关」——过去因 API 查错端点名而未执行的悬索桥
形状寻找分析。本轮跑通并做了一次**比 §23 更强的物理平衡态交叉验证**。

### 24.1 关键纠错：结构组端点是 `/db/GRUP`，不是 GROUP/SGRP

§21.3/§23 记「API 不暴露结构组表（GROUP/SGRP 均 404）」——**这是查错端点名**。
Midas MAPI 官方 Structure Group 端点是 **`db/GRUP`**（POST/GET/PUT），payload
`{"Assign":{"2":{"NAME":...,"P_TYPE":0,"N_LIST":[...],"E_LIST":[...]}}}`。
实测 `GET /db/GRUP` 200，`POST` 一次建组并批量分配节点/单元成功，彻底绕开
"GUI 逐节点拖放分配"的高成本路径。另：Midas「工具→API 设置」状态掉为
"已断开"时云端报 `client does not exist`，点"连接"即可恢复（本轮已恢复）。

### 24.2 形状寻找执行（GUI + API 混合）

- 建组：更新节点组 = 主缆节点 2~42（41 个，含塔顶 10/34、跨中 22）；
  垂点组 = 塔顶+跨中最低点 (10,22,34)；主缆组 = 主缆单元 1~42。
  符合 Midas 官方「更新节点组含垂点组、垂点=塔顶+跨中最低点」定义。
- 对话框（结构→索桥→悬索桥非线性分析→悬索桥分析控制）：初始内力法，
  迭代 20、收敛 1e-6，工况「自重」须用"添加"按钮加入列表（只填下拉不够，
  否则报"悬索桥分析控制输入数据有错误"）。点"确定"仅保存控制数据，
  **须再跑 `/doc/anal`**（15.09 s）才真正执行形状寻找。
- 执行结果：39 个主缆节点坐标更新（max Δ=0.450511 m），81 根索 NON_LEN
  全部重算（max Δ=0.191183 m）——Wizard 初始 NON_LEN 是近似值，形状寻找
  迭代收敛到精确成桥态无应力长。快照存 `out/susp_gui_fem/shape_api/`。

### 24.3 交叉验证结果（`cases/verify_midas_shape_finding.py`，9 PASS）

用转换层+适配器把两份 NON_LEN 还原为 FEM 绝对 L0，各跑 `cable_solver.exe`
MODE=STATIC（共转列式几何非线性，与 Midas 悬链线索+初始内力法为独立内核）：

| 几何 | L0 | FEM 平衡态 max\|U\| |
|---|---|---|
| Wizard 初始 | Wizard 初始 | 0.501972 m |
| 形状寻找后 | Wizard 初始（反向对照） | 0.173265 m |
| **形状寻找后** | **形状寻找收敛后** | **0.000047 m（0.047 mm）** |

- 形状寻找收敛的 L0 让 FEM 位移从 0.502 m 降到 **4.7e-5 m**（缩小 1 万倍），
  垂点 10/34 位移为 0、跨中 22 为 4.7e-5 m——Midas 找形的成桥态被 FEM
  独立内核确认为近零位移平衡态。
- 反向对照（形状几何配 Wizard 初始 L0）位移 0.173 m，放大 **3700×**，
  证明收敛归功于形状寻找重算的 L0，不是几何本身。
- 形状寻找后 Midas 无常规位移结果表（`No analysis result`）——成桥态位移
  本来就近零；结果以更新后的节点坐标 + NON_LEN 形式保存。

### 24.4 边界（严格口径，不虚报）

这是**物理平衡态交叉验证**，不宣称 FEM↔Midas 位移逐值对拍 PASS：双方输入
（节点坐标/截面/L0）仍来自同一份 Wizard 快照，但 L0 是 Midas 形状寻找独立
迭代的产物，FEM 用其重建后到达同一近零平衡态，验证的是两套独立内核的
力学一致性。索力绝对值因快照缺梁塔单元、边界与实桥不同，不作判据。
归档 `out/midas_shape_finding_verify.txt`。§21.3"形状寻找已探明但未执行"
与 §23"独立对拍缺成桥态基准"两项未完项，本轮已补齐。

## 25. 2D 梯度温度 FEM↔Midas 对拍（2026-12-03，P0-1 收口）

§3.4 留下的 `/db/GTMP` 空白已补齐。`midas_compare_gtmp.py` 用同一根
10 m 梁（3 节点 / 2 单元，E=2e11 Pa、A=0.01 m²、I=1e-4 m⁴、
α=1.2e-5/℃、梁高 h=1 m、界面温差 ΔT=20℃）跑两条通道：FEM 写逐单元
`*ELEMENT_TEMPERATURE ... GRADIENT 20` 由 `example_mixed.exe` 真跑；
Midas 用官方 `/db/GTMP` Beam 型 `TZ=20 / USE_HZ=false / HZ=1` 真跑，
工况名在结果表里是 `GTMP(ST)`。

| 工况 | 解析锚点 | FEM | Midas | 判定 |
| --- | ---: | ---: | ---: | --- |
| 简支跨中位移 | 0.003 m | −0.003 m | +0.003 m | PASS |
| 简支端转角 | 0.0012 rad | ±0.0012 rad | ±0.0012 rad | PASS |
| 两端固结端反力矩 | 4800 N·m | +4800 / −4800 N·m | +4800 / −4800 N·m | PASS |
| 温度轴力 | 0 | 0 | 0 | PASS |

**11/11 PASS、0 失败、最差相对误差 `0`**（逐位一致，不是"同量级"）。
实测坐标映射：FEM 2D 的 +y 对应 Midas 全局 −Z，故
`DZ_midas = −v_fem`、`RY_midas = θ_fem`、`MY_midas = M_fem(dof3)`；
该映射由数值反推后固定为判据，未靠"绝对值相近"放宽。

对拍中查出一个**静默漏载坑**：FEM-Eigen `fem_2d.cpp` 的
`*ELEMENT_TEMPERATURE` 分支用 `parseRange`（只认单值/区间），不是
`parseIntList`，所以 `1,2 GRADIENT 20` 会被 `std::stoi` 截成单元 1，
单元 2 无温度荷载（简支跨中会错成 0.0015 m、固端反力矩错成 6000/1200 N·m）。
本轮**不改内核**，改 BridgeStudio 导出侧 `bridge_spec._expand_elem_selector()`：
opt-in 温度表遇到逗号列表时展开成逐单元行；默认无温度时逐字节不变。
`verify_midas_gtmp.py` 20/20 锁住"两行 GRADIENT、无逗号列表、解析锚点、
证据 11 项全绿"；`verify_temperature_load.py` 13/13 回归通过。

边界：只覆盖 2D 梁的**线性温度梯度**（截面温差沿梁高线性、等效端弯矩
`M=EIαΔT/h`），不是 JTG 非线性温度梯度曲线，也不是 3D 温度入口；
不改写 §1 既有 2D 10/10 与 3D 10/10 计数，作为 P0-1 专项独立登记。
证据：`out/midas_gtmp_result.json`、`out/midas_gtmp_simple.mcb`、
`out/midas_gtmp_fixed.mcb`、`out/gtmp_guard/gtmp_{simple,fixed}.dat`。

## 26. 2D 支座指定位移（沉降）FEM↔Midas 对拍（2026-12-03，G03 空白补齐）

`midas_feature_gap.md` G03 登记的"强制位移 / 支座沉降组"空白已补 2D 可比子集。
`midas_compare_sdsp.py` 用与 §25 同一根 10 m 梁（3 节点 / 2 单元，
E=2e11 Pa、A=0.01 m²、I=1e-4 m⁴）：两端固结，右端指定竖向位移
Δ=0.01 m（FEM +y；Midas `DZ=−0.01 m`）。FEM 侧用已有
`BridgeSpec.BoundaryDef.value` 写 `*BOUNDARY 3 2 0.01`，`example_mixed.exe`
真跑；Midas 侧用 `/db/SDSP` 的 `VALUES[2].OPT_FLAG=true / DISPLACEMENT=−0.01`
真跑，静力工况名 `SETTLE`，结果表请求名仍是 `SETTLE(ST)`（表内 `Load`
字段显示 `SETTLE`）。

解析锚点（两端固结梁单端沉降 Δ）：跨中 `|v|=Δ/2`、跨中 `|θ|=1.5Δ/L`、
端竖向反力 `|F|=12EIΔ/L³`、端反力矩 `|M|=6EIΔ/L²`。

| 项目 | 解析 | FEM | Midas | 判定 |
| --- | ---: | ---: | ---: | --- |
| 跨中位移 | 0.005 m | +0.005 m | −0.005 m | PASS |
| 跨中转角 | 0.0015 rad | +0.0015 rad | +0.0015 rad | PASS |
| 端竖向反力 | 2400 N | −2400 / +2400 N | +2400 / −2400 N | PASS |
| 端反力矩 | 12000 N·m | −12000 / −12000 N·m | −12000 / −12000 N·m | PASS |
| 轴力 | 0 | 0 | 0 | PASS |

**15/15 PASS、0 失败、最差相对误差 `3e-9`**（来自 Midas 自身输出精度，
FEM 与解析逐位一致）。实测坐标映射沿用 §25 并在本工况补两项：
`DZ_midas = −v_fem`、`RY_midas = θ_fem`、
`FZ_midas = −Fy_fem`、`MY_midas = M_fem(dof3)`。
"指定位移节点实测 = 给定值"与"沉降不产生轴力"均为独立判据；
`verify_midas_sdsp.py` 20/20 锁住导出格式、解析锚点与可选真跑证据。

本轮**不改任何源码与内核**：`BoundaryDef.value` 与 FEM 内核
`*BOUNDARY` 第三列本来就能表达指定位移，之前只是没有 Midas 对拍。
边界：只覆盖 2D 单工况指定位移，不是 Midas 沉降荷载组 / 工况组合链，
不是施工阶段时变沉降，也不是 3D；不改写 §1 既有 2D 10/10 与 3D 10/10
计数，作为 G03 专项独立登记。
证据：`out/midas_sdsp_result.json`、`out/midas_settle.mcb`、
`out/sdsp_guard/sdsp_settlement.dat`。

## 27. 3D 支座指定位移 FEM↔Midas 对拍（2026-12-03，G03 3D 侧补齐）

`midas_compare_sdsp_3d.py` 把 §26 的沉降对拍扩到 3D：同一根 10 m 梁
（3 节点 / 2 BEAM 单元，E=2e11 Pa、A=0.01 m²、IY=IZ=1e-4 m⁴），
两端固结，右端沿全局 Z 指定位移 **+0.01 m**。FEM 侧用
`ModelSpec3D.Boundary3D.value` 写 `*BOUNDARY 3 3 0.01`，
`example_3d_report.exe` 真跑；Midas 侧仍用 `/db/SDSP` 的
`VALUES[2].DISPLACEMENT=+0.01`，结果表请求名 `SETTLE(ST)`。

解析锚点（与 §26 同幅值，沿全局 Z）：跨中 `|UZ|=Δ/2`、
`|ROTY|=1.5Δ/L`、I 端 `|Vz|=12EIΔ/L³`、`|My|=6EIΔ/L²`。

| 项目 | 解析 | FEM | Midas | 判定 |
| --- | ---: | ---: | ---: | --- |
| 跨中竖向位移 | 0.005 m | +0.005 m | +0.005 m | PASS |
| 跨中绕 Y 转角 | 0.0015 rad | −0.0015 rad | −0.0015 rad | PASS |
| 单元 1 I 端剪力 | 2400 N | −2400 N | +2400 N | PASS |
| 单元 1 I 端弯矩 | 12000 N·m | −12000 N·m | +12000 N·m | PASS |
| 轴力 | 0 | 0 | 0 | PASS |

**15/15 PASS、0 失败、最差相对误差 `3e-9`**。3D 与 2D 的映射口径不同，
实测钉死为：全局量同号 `DZ_midas = UZ_fem`、`RY_midas = ROTY_fem`；
单元内力按既有 3D 对拍口径反号
`Shear-z_midas = −Vz_fem`、`Moment-y_midas = −My_fem`。
解析转角按幅值比对（右端上移时跨中绕 Y 为负），不是用绝对值相近放宽。
`verify_midas_sdsp_3d.py` 17/17 锁住导出、解析锚点与可选真跑证据。

边界：仅 2 单元直梁的**单工况指定位移**，不是 Midas 沉降荷载组 /
组合链，不是施工阶段时变沉降，也不是曲线梁/大转动；
本轮不改任何源码与内核，`Boundary3D.value` 与内核 `*BOUNDARY`
第三列原本就支持，默认 `value=0` 导出格式不变。
不改写 §1 既有 3D 10/10 计数，作为 G03 专项独立登记。
证据：`out/midas_sdsp3d_result.json`、`out/midas_sdsp3d.mcb`、
`out/sdsp3d_guard/sdsp3d_settlement.dat`。

## 28. 沉降荷载组 / 组合链（线弹性叠加，G03 扩展）

对标 Midas `/db/STLD` 沉降工况组 + 荷载组合系数。FEM-Eigen 没有工况组合
段，也不改内核：新增 opt-in 纯函数层 `settlement_combo.py`，按线弹性叠加
原理 `U_comb = Σ c_i·U_i` 组合各单工况的解；每个单工况由 `solve_2d`
真跑，叠加覆盖位移 / 反力 / 单元力三类量。

两端固结梁（3 节点 / 2 单元，E=2e11、A=0.01、I=1e-4、L=10 m），三个沉降工况：
- A：右端 node3 +Δ（Δ=0.01 m）；
- B：左端 node1 +Δ；
- C：右端 node3 −Δ/2。

两条组合链及解析锚点：
- `COMB_AB = 1·A + 1·B`：整梁刚体平移，位移全 Δ、转角 0、内力 / 反力全 0；
- `COMB_AC = 1·A + 0.5·C`：等效右端 `0.75Δ` 单沉降，跨中 `0.375Δ`、
  端剪力 `12EI·0.75Δ/L³=1800 N`、端矩 `6EI·0.75Δ/L²=9000 N·m`。

| 项目 | 解析 | FEM 组合 | 判定 |
| --- | ---: | ---: | --- |
| COMB_AB 跨中位移 | 0.01000 m | +0.01000 m | PASS |
| COMB_AB 端反力 | 0 N | 0 N | PASS |
| COMB_AC 跨中位移 | 0.00375 m | +0.00375 m | PASS |
| COMB_AC 端反力 | 1800 N | 1800 N | PASS |
| COMB_AC 端反力矩 | 9000 N·m | 9000 N·m | PASS |

**23/23 PASS、0 失败、最差相对误差 `0`**。另验证两条自洽：叠加结果与
「两端同时沉降」直接求解逐值一致；负例（缺工况引用 / 非线性标志 /
未知通道）均显式拒绝，不静默补零。

`cases/verify_midas_sdsp_combo.py` 30/30 守卫生效：叠加算子纯函数性质、
解析锚点、零污染（默认路径不 import 叠加模块、不写 `.dat`）与有证据时
锁定真跑值。Midas 侧 `/db/STLD` 多工况 + 组合真跑为**可选证据**
（`midas_compare_sdsp_combo.py --with-midas`），本轮本机 Midas API 通道
不可用（GUI 进程无法在会话中常驻），未取得真跑 JSON，不虚报 Midas 对拍。

边界：只在线弹性静力成立，几何非线性 / 支座脱空 / 接触时拒绝；单工况
沉降仍是 §26/§27 的 Midas 真跑对拍，本轮组合链是 FEM 侧叠加能力补齐，
不与 Midas 逐值对比即不宣称 FEM≡Midas 组合结果。施工阶段时变沉降仍 N。
证据：`out/midas_sdsp_combo_result.json`、`out/sdsp_combo/sdsp_{A,B,C}.dat`。

## 29. Midas 连接 → FEM 3D 对标（ELNK / RIGD / OFFS）

Midas 独有的连接边界在 FEM-Eigen 2D 无同构输入（§P0-2 原登记为
Midas-only），但 3D 内核已有 `SPRING` 离散单元与 `*CE` 罚函数约束方程。
本轮新增 opt-in 转换层 `midas_link_transfer.py`，**不改内核、不改默认导出**：

| Midas | FEM 3D 落点 | 口径 |
| --- | --- | --- |
| `/db/ELNK` 刚度 | `*EN … SK=<k> SD=<dof>` | 6 自由度逐一展开，平动 N/m、转动 N·m/rad |
| `/db/ELNK` rigid / `/db/RIGD` | `*CE` → `u_i−u_j=0` | RIGD 六位编码按 DX DY DZ RX RY RZ 解析 |
| `/db/OFFS` 刚域 | 6 条刚体 `*CE` | 含 `ω×r` 平动耦合；零偏移端跳过 |

单位以 FEM 为权威，调用方须显式传 `unit_scale`；TENS/COMP 只受拉/受压、
非零连接角、刚性与刚度同开、非 0/1 的 RIGD 编码一律显式拒绝。

**算例 A（两接地弹簧 + RIGD 强制同位移）**：k1=1e5、k2=2e5 N/m，
P=3000 N。解析 `δ=P/(k1+k2)=0.01000 m`；FEM 耦合解 u2≈+0.010000001、
u3≈+0.009999999。去掉 CE 后退化为 u2=P/k1=0.03000、u3=0；给节点 3
单独加载得 u3=P/k2=0.01500，证明两条弹簧与 CE 各自生效。

**算例 B（OFFS 刚臂偏心 H=0.5 m）**：悬臂梁 L=10 m、EI=2e7 N·m²，
刚臂端受 P=−1000 N，等效梁端弯矩 `M=−H·P=+500 N·m`。按 FEM 3D
符号约定（弯矩项与数学梁公式反号）：

- `u_z = P·L³/(3EI) − M·L²/(2EI) = −0.017916667 m`
- `θ_y = −P·L²/(2EI) + M·L/(EI) = +0.002750000 rad`

刚臂 CE 解、梁端等效弯矩解与解析值三方逐值一致，刚体关系
`u3 = u2 − H·θ2` 亦成立。刚臂节点原本只有平动自由度，转换层自动补一个
MASS 占位单元把节点升到 6 自由度；MASS 不进静力刚度矩阵，不扰动结果。

**32/32 PASS、0 失败、worst_rel=1.7e-9**（残差来自 CE 罚函数，绝对量级
1e-9）。另验证 12 项负例与 4 项默认零污染：默认 `.dat` 不含 `SK=`、
`*CE`、`*CE_PARAMETER`。

`cases/verify_midas_links_3d.py` 35/35 守卫生效：转换层纯函数性质、
单位换算、负例拒绝、零污染与有证据时锁定真跑值。

边界：Midas 本体 `/db/ELNK` `/db/RIGD` `/db/OFFS` 真跑**未取得**
（本机 API 通道返回 `client does not exist`），本轮是 FEM 侧对标能力补齐
+ 解析/等效建模交叉验证，**不宣称 FEM≡Midas 连接结果逐值一致**；
只受拉/受压连接、非零连接角、大转动随动刚臂、2D 侧连接仍不支持。
证据：`out/midas_links_3d_result.json`、`out/link_guard/case_{a,b}_*.dat`。

## 30. 3D 温度荷载内核入口（对标 Midas ETMP/GTMP）

此前 2D 均匀/梯度温度已与 Midas `/db/ETMP` `/db/GTMP` 对拍（§3.4/§25），
但 FEM-Eigen 3D 没有热膨胀系数 α 入口。本轮在内核新增 opt-in 温度通道，
**默认逐字节零污染**：

| 输入 | FEM-Eigen 3D 落点 | 公式 |
| --- | --- | --- |
| `*MP`/`*R ALPHA=`、单元 `*EN ALPHA=` | `Element3D.alpha` | 线膨胀系数 1/℃ |
| `*R H=`、单元 `*EN H=` | `Element3D.h` | 梁高 m（梯度用） |
| `*TEMPERATURE <dT>` | `Model3D.uniformTemp` | 全场均匀温升 |
| `*ELEMENT_TEMPERATURE <es> <UNIFORM\|GRADIENT> <dT>` | `Model3D.elemTemps` | 逐单元温度 |

均匀温度等效轴力 `N=EAαΔT`；梯度温度沿竖向（局部 z）绕局部 y 轴，等效
固端弯矩 `My=E·Iy·αΔT/h`（与 κ0y 同式，3D 弯矩项与数学梁公式反号）。
`alpha=0` 或无温度段时整段早退，既有算例逐位不变；BEAM7、非 BEAM 梯度、
缺梁高、非法 kind 与阶段求解中的温度均显式拒绝，不静默漏载。

10 m 梁（E=2e11、A=0.01、Iy=1e-4、h=1 m、α=1.2e-5/℃、ΔT=20℃）四个工程场景：

| 场景 | 解析锚点 | FEM | 判定 |
| --- | ---: | ---: | --- |
| 简支均匀升温自由伸长 | αΔT·L=0.0024 m | +0.0024 m | PASS |
| 两端固结均匀升温轴力 | −EAαΔT=−480000 N | −480000 N | PASS |
| 两端固结梯度升温端矩 | −EIαΔT/h=−4800 N·m | −4800 N·m | PASS |
| 单元 UNIFORM≡全局温度 | −480000 N | −480000 N | PASS |

**8/8 PASS、0 失败、worst_rel=4.3e-19**（逐位一致）。内核侧另有 CTest
`temperature_3d_kernel_validation` 7/7（自由/固支均匀+梯度、单元等价、
零污染、2 项负例），BridgeStudio 侧 `cases/verify_midas_temp_3d.py` 19/19。

边界：Midas 本体 3D `/db/ETMP` `/db/GTMP` 真跑**未取得**（本机 API
`client does not exist`），本轮是内核入口补齐 + 闭式锚点验证，**不宣称 FEM≡Midas 3D 温度逐值一致**；JTG 非线性温度曲线、温度沿截面非线性分布
仍 N。证据：`out/midas_temp_3d_result.json`、`out/temp3d_guard/*.dat`。

## 31. TENS/COMP 只受拉/只受压连接（G01/G02 扩展）

§29 把 Midas `/db/ELNK` 的 GEN / rigid 与 `/db/RIGD` `/db/OFFS` 落到 FEM
3D，但明确拒绝 `link=TENS` / `COMP`（只受拉/只受压）。FEM-Eigen 的 `SPRING`
是线性双向单元，没有单向本构；本轮在不改内核、不改默认导出的前提下，
新增 opt-in 转换层 `midas_tenscomp.py`，用 **Python 侧活动集（active-set）
迭代**复现单向连接的开/关：

1. 假定全部单向弹簧激活，写 `SPRING`（`SK=` / `SD=`）并真跑 FEM；
2. 由节点位移算每根弹簧沿作用轴的伸长 `g`；平动自由度按该轴节点坐标
   定正方向，转动自由度与坐标重合时按节点号定正方向，`g > 0` 为拉伸；
3. `TENS` 仅当 `g > tol` 激活，`COMP` 仅当 `g < -tol` 激活；刷新活动集重跑，
   集合稳定即收敛，集合重复出现判振荡并显式拒绝，不给伪解。

GEN 定义仍走 §29 的 `elastic_link_to_fem`，本层显式拒绝；多自由度、非零
连接角、刚性与刚度同开、零/负刚度一律拒绝。`unit_scale` 由调用方显式给出，
不隐式猜测单位。

三个算例（节点沿 Z 排列，只有节点 2 的 DZ 自由，背景 GEN 弹簧 `k0=1e4`）：

| 场景 | 解析 | FEM | 判定 |
| --- | ---: | ---: | --- |
| A TENS `k1=1e5`，拉 `P=+3000 N` | `u=P/(k0+k1)=+0.027272727 m`，激活 | `+0.027272727 m`，1 轮收敛 | PASS |
| A TENS，压 `P=−3000 N` | 脱开，`u=P/k0=−0.300000000 m` | `−0.300000000 m`，2 轮收敛 | PASS |
| B COMP `k1=1e5`，压 `P=−3000 N` | `u=P/(k0+k1)=−0.027272727 m`，激活 | `−0.027272727 m`，1 轮收敛 | PASS |
| B COMP，拉 `P=+3000 N` | 脱开，`u=P/k0=+0.300000000 m` | `+0.300000000 m`，2 轮收敛 | PASS |
| C 两支反向 TENS（`k1=1e5`、`k2=2e5`） | `u=P/(k0+k1)=+0.027272727 m` | `+0.027272727 m`，2 轮收敛 | PASS |

**23/23 PASS、0 失败、worst_rel=2.7e-10**。另验证 7 项负例（含活动集振荡
显式拒绝）与 3 项默认零污染：裸模型 `.dat` 不含 `SK=` / `*CE` / 单向连接段。
`cases/verify_midas_tenscomp.py` 33/33 守卫生效：纯函数性质、方向判据、
负例、零污染与可选真跑证据锁定。

边界：这是 **FEM 侧单向连接能力补齐 + 解析锚点验证**，Midas 本体
`/db/ELNK` TENS/COMP 真跑**未取得**，不宣称 FEM≡Midas 逐值一致；
小位移单自由度全局轴口径，不含非零连接角、多自由度耦合连接、大转动
随动与接触/脱空动力学；迭代是线性互补的活动集算法，不是几何非线性
本构。不改内核、不改能力矩阵 Y/P/N。
证据：`out/midas_tenscomp_result.json`、`out/tenscomp_guard/tenscomp_*.dat`。

## 32. Midas 动力数据口径层（端点名纠正 + G04 扩展）

核对 Midas Civil NX 官方 API Manual 索引页后，纠正一处长期登记错误：
反应谱不是 `/db/SPECTR`（旧登记并非官方端点），而是**谱函数
`/db/SPFC` + 谱荷载工况 `/db/SPLC`**；时程是**荷载工况 `/db/THIS`
+ 时程函数 `/db/THFC`**。本轮只登记端点名与做数据口径转换，不构造
Midas payload、不调用 API。

新增 opt-in `midas_dynamic_transfer.py`：

| Midas 数据 | FEM 落点 | 口径 |
| --- | --- | --- |
| `/db/SPFC` 谱点 `(T, Sa)` | `SpectrumCase` / `SpectrumPoint` | `T` 正且唯一，`Sa` 非负；单位由 `sa_unit` 显式声明（m/s²、g、cm/s²、mm/s²） |
| `/db/THFC` 时程加速度 | `TimeHistoryCase` | `dt>0`、加速度有限；单位由 `acc_unit` 显式声明 |
| 谱表文本 / JSON 映射 | 原始 `(T, Sa)` 对 | 注释行、逗号/制表符、可选表头；换算仍需显式单位 |

写入走 `apply_transfer(..., replace=True)` 显式覆盖；默认模型无动力工况，
`.dat` 不写任何反应谱/时程段。未知单位、空谱点、重复周期、零/负周期、
负谱加速度、非法方向/组合、非有限加速度均显式拒绝。

**解析锚点（单自由度 T=1 s、m=1e5 kg，Midas 谱点以 g 给出）**：

| 量 | 解析 | FEM 后处理 | 判定 |
| --- | ---: | ---: | --- |
| 换算谱加速度 `Sa` | `1 g = 9.80665 m/s²` | `9.80665 m/s²` | PASS |
| 谱位移 `Sd=Sa/ω²` | `0.248405 m` | `0.248405 m` | PASS |
| 基底剪力 `V=m·Sa` | `980665 N` | `980665 N` | PASS |
| 两阶 SRSS 节点位移 | `0.028320 m` | `0.028320 m` | PASS |

**27/27 PASS、0 失败、worst_rel=3.5e-18**（逐位一致）。另验证 Midas 谱表
mm/s² → m/s² 线性插值、时程 g → m/s² 换算、10 项负例与 3 项默认零污染。
`cases/verify_midas_dynamic_transfer.py` 37/37 守卫生效：端点登记、单位
口径、数据自检、opt-in 写入与可选真跑证据锁定。

边界：本轮真跑对象是 `dynamic_3d` 的真实后处理函数（质量归一合成模态，
形状与内核解析结果一致），**不是 Midas 本体动力真跑**，不宣称 FEM≡Midas 动力结果一致；不查 JTG 规范谱表、不构造 `/db/SPFC` `/db/SPLC`
payload、不做动力结果表对拍；参与质量不足、Γ 取正幅值、SRSS 丢符号等
既有边界不变。不改内核、不改能力矩阵 Y/P/N。
证据：`out/midas_dynamic_transfer_result.json`。

## 33. Midas 移动荷载数据口径层与二维影响面（G05，2026-12-04）

§14 的 1D 车队扫描登记了边界：不是二维影响面，Midas 移动荷载端点未验证。
按 Midas Civil NX 官方 API Manual 索引页登记端点：车辆 `/db/MVHL`（中国规范
对象 `VEH_CN`）、线车道 `/db/LLAN`、车面 `/db/SLAN` / `/db/SLANch`、移动荷载
工况 `/db/MVLD` / `/db/MVLDtr`、影响面单元 `/db/SINF`、分析控制 `/db/MVCT`、
冲击系数 `/db/DYLA` / `/db/IMPF`。本轮**只登记与解析数据口径，不调用 API、
不构造 Midas payload**。

新增 opt-in 层：

| 层 | 职责 | 明确口径 |
| --- | --- | --- |
| `midas_moving_load_transfer.py` | 解析 `LOAD_ITEMS` 轴列（`POINT_LOAD`/`POINT_DIST`）、车面 `WIDTH`/`WHEEL_SPACE`/`LANE_ITEMS`/`MV_DIR`、工况 `ITEMS` 车道系数与 `SINF` 单元号 | 荷载单位 N/kN、长度 m/cm/mm 由调用方显式给出；`POINT_DIST` 的 next/previous/cumulative 口径也必须显式给出 |
| `influence_surface_2d.py` | 接收 `(x,y,eta)` 网格，双线性插值、网格外取零，按纵/横向偏移逐位置扫描出包络与 Tracer | 网格由调用方提供，本层不计算影响面；峰值依赖 `step_x` / `step_y` |

标准车辆、均布车道/履带/列车荷载、斜交车道、横向优化、变偏移车道、轮距与
车道系数不自洽、`MV_DIR=BOTH` 未指定行驶方向，一律显式拒绝，不替用户猜
规范。轮距非零时每根轴等分左右轮；单列网格按横向不变的一维影响线处理，
与 `vehicle_load_2d.moving_load_response` 逐值退化一致。

**解析锚点（可分离影响面 eta_x=[0,1,2,1,0]、eta_y=[0.5,1,0.5]）**：

| 场景 | 解析 | FEM 后处理 | 判定 |
| --- | ---: | ---: | --- |
| 单轴峰值 `P·ηmax` | 200 N | 200 N | PASS |
| 双轴纵向叠加（轴距 1 m） | 300 N | 300 N | PASS |
| 双轴横向偏距 1 m | 275 N | 275 N | PASS |
| Midas 车辆轴距 2 m | 200 N | 200 N | PASS |
| `ITEMS[1]=0.9` 车道折减 | 180 N | 180 N | PASS |
| 轮距 1.8 m 拆左右轮 | 155 N | 155 N | PASS |

**43/43 PASS、0 失败、worst_rel=0**（全部逐位命中）。另有 14 项负例与
2 项默认零污染：解析、映射与扫描前后 `.dat` 逐字相同，默认不含 `MVLD` /
`INFLUENCE` 段。`cases/verify_midas_moving_load.py` 49/49 守卫生效。

**真跑证据的诚实边界**：真跑对象是 FEM-Eigen 内核已写出的单位荷载影响线基线
`verify_influence_influence_lane1.txt`（5 点、max_eta=1.1161411874e-07），
经单列抬升后由二维层按双轴 100 kN、步长 1 m 扫描，峰值
`0.01953247077948 N` 与 1D 同链逐值一致。横向形状不是内核结果，
**不是 Midas 二维影响面真跑**；不宣称 FEM≡Midas 移动荷载结果一致，
不查 JTG 规范车列、不做横向车道优化与移动荷载 Tracer 图形对拍。
不改内核、不改默认导出、不升能力矩阵 Y/P/N。证据：
`out/midas_moving_load_result.json`。

## 34. 板单元真算二维影响面（G05 扩展，2026-12-04）

§33 的二维影响面网格**由调用方提供**，这一步把它接到真实板单元求解上。
FEM-Eigen 内核只有梁/杆/索/弹簧/质量单元，**没有板壳单元，也没有影响面
内核入口**；本轮不改内核，在 BridgeStudio 侧新增 opt-in
`plate_influence_surface.py`：规则矩形 Kirchhoff 薄板、**每节点 4 自由度
`(w, w_x, w_y, w_xy)` 的 Hermite 张量积协调板单元（16 DOF/节点）**，
2×2 Gauss 积分组装刚度，支持四边 S/C/F 组合与刚体模态拒绝。

整张挠度影响面用 **Maxwell–Betti 位移互等定理**一次求解得到：

    eta(x,y) = w(响应点 | 单位荷载在 (x,y))
             = w((x,y) | 单位荷载在响应点)

`midas_moving_load_transfer.plate_surface_from_sinf()` 把官方 `/db/SINF`
单元号登记与板网格做**数量一致性校验**（不做 Midas 单元号→规则网格的
几何映射），再把 §33 的车队工况直接扫到真算影响面上。

**解析锚点（四边简支方板 a=4 m、b=3 m、h=0.2 m、E=3e10 Pa、ν=0.2，
12×12 单元 / 169 节点 / 676 DOF）**：

| 量 | Navier 独立级数 | 板单元 FE | 判定 |
| --- | ---: | ---: | --- |
| 中心单位荷载挠度 | 6.25965767e-09 m | 6.25210583e-09 m（差 0.12%） | PASS |
| 偏心点互等挠度 | 1.35713724e-09 m | 1.35713908e-09 m | PASS |
| 互等定理 `eta(A→B)=eta(B→A)` | 3.08966305654e-09 | 3.08966305654e-09 | PASS |
| 双轴车队控制位置响应 | 手算逐值 6.25210583e-04 N | 扫描逐值 6.25210583e-04 N | PASS |

**20/20 PASS、0 失败、worst_rel=0.00121**（误差来自 12×12 离散，
非解析偏差）。另验证简支边界零位移、方板对称、常曲率补片能量守恒、
SINF 数量不符拒绝、非节点响应点拒绝、单边支承刚体模态拒绝与
`.dat` 零污染。`cases/verify_midas_plate_surface.py` 31/31 守卫生效。

边界：这是 **BridgeStudio 侧板单元能力补齐 + 独立 Navier 解析锚点**，
不是 Midas 本体影响面真跑，**不宣称 FEM≡Midas**；只算竖向挠度影响面，
不含弯矩/应力影响面、Mindlin 剪切变形、大挠度、板–梁耦合、车桥耦合与
动力冲击；网格仍由调用方给定，Midas 单元号只校验数量不映射几何。
不改内核、不改默认导出、不升能力矩阵 Y/P/N。
证据：`out/midas_plate_surface_result.json`。

## 35. 板弯矩影响面 Mx/My（G05 扩展，2026-12-04）

§34 的板单元影响面只覆盖竖向挠度。本轮在同一 16 自由度 Hermite 协调板
单元上补 Mx/My 弯矩影响面，仍不改内核、不调用 Midas、不构造 payload。

弯矩按 Kirchhoff 正号 `Mx=-D(w_xx+ν·w_yy)`、`My=-D(w_yy+ν·w_xx)`，
曲率从响应节点所在单元（右/上优先，边界自动取侧单元）的形函数二阶导
插值得到，与刚度组装的 B 矩阵同口径。用 Maxwell–Betti 互等一次求解
整张弯矩影响面：

    eta_M(x,y) = M(响应点 | 单位竖向荷载在 (x,y))
               = w((x,y) | 在响应点施加 M 的广义力偶)

`midas_moving_load_transfer.plate_surface_from_sinf(..., kind='mx'/'my')`
把 SINF 数量校验通道扩展到弯矩，§33 车队工况可直接扫描（弯矩影响面
有正有负，扫描层 `best/worst` 以 0 为不加载基线，语义不变）。

**解析锚点（12×12 板，a=4 m、b=3 m、h=0.2 m、E=3e10 Pa、ν=0.2）**：

| 量 | 独立锚点 | FE | 判定 |
| --- | ---: | ---: | --- |
| 常曲率补片 `w=x²/2` 的 Mx | `-D=-9.15750916e-05` | `-9.15750916e-05` | PASS（逐值） |
| 中心均布荷载 Mx | Navier `0.39722715` | `0.39762768`（差 0.10%） | PASS |
| 中心均布荷载 My | Navier `0.61494523` | `0.61699810`（差 0.33%） | PASS |
| Maxwell–Betti 互等 Mx | `0.0270074114712` | `0.0270074114712` | PASS（逐值） |
| Maxwell–Betti 互等 My | `0.0949388757048` | `0.0949388757048` | PASS（逐值） |
| 双轴车队 Mx 控制位置 | 手算 `33175.3141 N·m/m` | 扫描逐值 | PASS |
| 双轴车队 My 控制位置 | 手算 `37390.6175 N·m/m` | 扫描逐值 | PASS |

**28/28 PASS、0 失败、worst_rel=0.00334**（误差来自 12×12 离散）。
另验证 5 项负例（非法类型、非节点响应点、SINF 数量不符、非法 Navier
类型与节点索引）与 2 项默认零污染。`cases/verify_midas_plate_moment.py`
35/35 守卫生效。

**口径边界（必须登记）**：C¹ 协调板单元的节点曲率在相邻单元不保证
逐值相等，本轮固定取响应节点所在单元，因此响应点邻域左右值不对称。
实测 Mx 远场对称误差随网格递减（8×8: 0.102 → 12×12: 0.052 → 16×16:
0.041），My 同趋势（0.015 → 0.010 → 0.008）；守卫按**收敛趋势**判定，
不伪装成逐值对称。近场误差 12×12 时 Mx 仍约 0.32，属已知离散边界。

边界：这是 **BridgeStudio 侧弯矩影响面能力补齐 + 独立 Navier 锚点**，
不是 Midas 本体影响面真跑，**不宣称 FEM≡Midas**；只有 Mx/My，不含
弯矩组合、主弯矩、应力影响面，不含 Mindlin 剪切、大挠度、板梁耦合、
车桥耦合与冲击。不改内核、不改默认导出、不升能力矩阵 Y/P/N。
证据：`out/midas_plate_moment_result.json`。

## 36. Mxy 扭矩、主弯矩 M1/M2 与表面应力影响面（G05 扩展，2026-12-04）

§35 的弯矩影响面只有 Mx/My，登记边界为「无弯矩组合/主弯矩/应力
影响面」。本轮在同一 16 自由度 Hermite 协调板单元上补齐三层，仍
不改内核、不调用 Midas、不构造 payload。

1. **Mxy 扭矩广义力偶**：按 Dmat 第三行 `D(1-ν)/2` 同口径取
   `κxy = 2·∂²Ni/∂x∂y`，沿用弯矩负号约定得
   `Mxy = -D(1-ν)/2·κxy = -D(1-ν)·w_xy`；广义力偶仍只在响应节点
   所在单元的 16 个自由度上非零。
2. **主弯矩 `M1,2 = (Mx+My)/2 ± sqrt(((Mx-My)/2)² + Mxy²)`**：
   这是**非线性组合，不能对单张影响面用 Maxwell–Betti**，新增
   `principal_envelope()` 对 Mx/My/Mxy 三张线性影响面逐位置联合
   扫描后再组合，返回 `max_M1` / `min_M2` 及控制位置与 Tracer。
3. **表面应力 `σ=6M/h²`**：线性换算，`stress_influence_surface()`
   直接缩放弯矩影响面（正号为下表面拉应力）。

**解析锚点（12×12 板，a=4 m、b=3 m、h=0.2 m、E=3e10 Pa、ν=0.2）**：

| 量 | 独立锚点 | FE | 判定 |
| --- | ---: | ---: | --- |
| 常曲率补片 `w=x·y` 的 Mxy | `-D(1-ν)=-6.41025641e-05`（3 点） | 逐值 | PASS |
| 偏心点均布荷载 Mxy | Navier `-0.115986561` | `-0.116027942`（差 0.036%） | PASS |
| 对称中心均布 Mxy | Navier `≈0`（浮点残差 2e-33） | `≈0`（1e-12），按绝对容差 | PASS |
| 同一弯矩泛函 Betti 互等 | `-0.0360986242158` | `-0.0360986242154` | PASS |
| 主弯矩三态 | 单轴 `(3,-1)`、纯扭 `(2,-2)`、等双向 `(1,1)` | 逐值 | PASS |
| 纯扭主方向 | `π/4 rad` | `π/4 rad` | PASS |
| 应力系数 `6/h²` | `150 Pa/(N·m/m)` | `150` | PASS |
| 中心车队 M1（Mxy≈0 退化） | `max(Mx,My)=37390.6175` | `37390.6175 N·m/m` | PASS |
| 偏心车队 M1（真非线性） | 手算 `37482.5252` | `37482.5252 N·m/m` | PASS |

**29/29 PASS、0 失败、worst_rel=0.000357**（仅 Navier 12×12 离散误差）。
偏心点 `Mxy=-2373.27`，`M1=37482.53` 严格大于 `max(Mx,My)=36533.26`，
证明联合扫描不是单张影响面的线性替代。另有 7 项负例（非法类型、
零/负厚度、网格不一致、非有限输入等）与 2 项默认零污染。
`cases/verify_midas_plate_principal.py` 43/43 守卫生效。

**口径边界（必须登记）**：沿用 §35 的 C¹ 离散口径——响应节点曲率
取所在单元，相邻单元不逐值相等，响应点近场主弯矩左右不对称；
远场误差随网格收敛。**主弯矩包络是后处理组合**，M1/M2 的控制位置
可能与 Mx/My 各自的控制位置不同，不能直接用单分量包络替代。
这是 **BridgeStudio 侧能力补齐 + 独立 Navier/闭式锚点**，不是
Midas 本体影响面真跑，**不宣称 FEM≡Midas**；只有竖向荷载下的
Mx/My/Mxy、M1/M2 与表面应力，弯矩组合设计值由 §37 补齐，仍不含
主应力方向包络、Mindlin 剪切、大挠度、板梁耦合、车桥耦合与冲击。
不改内核、不改默认导出、不升能力矩阵 Y/P/N。证据：
`out/midas_plate_principal_result.json`。

## 37. 板弯矩组合设计值（G05 扩展，2026-12-05）

§36 登记边界「无弯矩组合设计值」。`combination.py` 原本只做**梁端内力**
的 JTG D60 线性组合，`plate_influence_surface.py` 只做活载影响面扫描，
两者之间没有通道；本轮新增 opt-in 层 `moment_combo.py` 把它们接通，
仍不改内核、不调用 Midas、不构造 payload。

组合系数直接复用 `combination.ALL`（不在本层另立口径）：

    M_k(pos) = γ_G·M_k^dead + γ_Q·Σ_axle P·η_k(pos)   k ∈ {Mx, My, Mxy}
    M1,M2(pos) = (Mx+My)/2 ± sqrt(((Mx-My)/2)² + Mxy²)
    设计值 = M1 最大值 / M2 最小值（取控制车队位置）

**关键口径——非线性不可交换**：主弯矩是 `[[Mx,Mxy],[Mxy,My]]` 的最大
特征值，1 次齐次且凸，由次可加性有严格不等式

    M1(γ_G·G + γ_Q·Q) ≤ γ_G·M1(G) + γ_Q·M1(Q)

因此必须**先逐车队位置按组合系数重组三分量、再算主弯矩取包络**；
把 §36 活载 M1 包络直接乘 γ_Q 加上恒载 M1 是**上界**，不是设计值。
本层用 `naive_linear_principal()` 把这个错误做法显式保留为反例对照，
只在验证中证明差异，不进报告结论。线性分量 Mx/My/Mxy 相反可交换
（`γ_G·G_k + γ_Q·max(Q_k)` 与扫描层逐值对齐）——同一算例两类分量
的对比是判别性证据。恒载为零时按齐次性退化到 `γ_Q·M1_live`。

**解析锚点（12×12 板，a=4 m、b=3 m、h=0.2 m、E=3e10 Pa、ν=0.2，
偏心响应点 (1,1)，均布恒载 q=2000 N/m，三分量 Mx/My/Mxy 由板求解）**：

| 量 | 独立锚点 | FE | 判定 |
| --- | ---: | ---: | --- |
| 组合三分量 Mx/My/Mxy（位置 (2,1)） | `γ_G·M_dead + γ_Q·手算活载` | 逐值 | PASS |
| 控制位置 M1 | 手算 `53645.2765` | `53645.2765 N·m/m` | PASS |
| 线性 Mx max 可交换 | `γ_G·Mx_G + γ_Q·max(Mx_Q)` | `45200.1013` 逐值 | PASS |
| 次可加性上界 | `naive=53665` | `correct=53645.3`（上界成立） | PASS |
| 主方向不一致严格不可交换 | Mx 主导恒载 | 相对差 **10.69%** | PASS |
| 恒载零齐次退化 | `γ_Q·M1_live=52475.5353` | `52475.5353` 逐值 | PASS |
| 三组合系数 | 1.2/1.4、1.0/0.7、1.0/0.4 | 逐值 | PASS |
| 正弯矩单调 | ULTIMATE > FREQUENT > QUASI | `5.365e4>2.721e4>1.597e4` | PASS |
| 应力 `6/h²` | `150 Pa/(N·m/m)` | `150` | PASS |

**39/39 PASS、0 失败、worst_rel=1.89e-16**（纯浮点舍入）。另有 6 项
负例（非有限恒载、空标签、缺分量、网格不一致、非法厚度等）与 2 项
默认零污染。`cases/verify_midas_moment_combo.py` 38/38 守卫生效。

**口径边界（必须登记）**：单一响应点（逐点出设计值图需调用方逐点重算）；
组合只对线弹性静力恒载生效，几何非线性/接触不成立；影响面仍是 §34~§36
的 Kirchhoff 协调板 opt-in 结果。这是 **BridgeStudio 侧能力补齐 +
逐位置手算锚点**，不是 Midas 本体组合结果，**不宣称 FEM≡Midas**；
仍不含主应力方向包络、Mindlin 剪切、大挠度、板梁耦合、车桥耦合与冲击。
不改内核、不改默认导出、不升能力矩阵 Y/P/N。证据：
`out/midas_moment_combo_result.json`。

## 38. G08 非线性分析产品化（2026-12-05）

G08 登记的四项中，第 1 项（大位移/大变形、正装倒拆几何非线性）FEM 已有
共转/弧长/成桥态/稳定性全过程且多为 opt-in，第 4 项（Midas 非线性通道）
仍是边界。本轮补的是**Python 侧口径层**，把已有的 FEM/ANSYS 证据接成可
复核的控制链，不重算刚度、不重算特征值、不写 `.dat`、不改内核。

**1. P-Delta 放大**：简支梁柱跨中集中力下的闭式
`amp = y_pd/y_linear = 3(tan a − a)/a³`，`a = (π/2)√(P/Pcr)`，
`Pcr = π²EI/L²`，`y_linear = QL³/(48EI)`。放大系数**只依赖 P/Pcr**，
与 Q/EI/L 无关；`r→1⁻` 时 tan 发散，显式拒绝而非给出伪安全系数。
与 `ansys_bridge_beamnl.py::exact_values` 及 CB3D16 的 ANSYS
BEAM188+NLGEOM 归档 `pd000~pd075_disp.csv` 逐值对拍。

**2. 线性屈曲 λ₁ 联动**：内核 `(K+λKg)φ=0` 已给 λ₁，本轮把
`P/Pcr = (P/P_ref)/λ₁`（轴力与参考荷载同模式放大）接回放大系数。
20 段悬臂柱 Euler 闭式 `λ=π²EI/(4L²)/P_ref = 20.33138507` 对内核
`20.33138614`（相对差 < 1e-4）。λ₁ 是**荷载整体放大倍数**，不是规范
稳定安全系数；达到临界即拒绝，不给"验算通过"判定。

**3. 阶段荷载顺序**：阶段增量按 `(node,dof)` 累加为成桥态总荷载，与
内核 `finalStageBucklingModel3D` 参考荷载口径一致；最小模型验证
`*STAGE_LOAD` 按阶段顺序导出。同一荷载集换顺序：线弹性静力终值
可交换（`u=ΣΔP/k`），割线刚度退化模型下不可交换
（`fwd=0.003666667` vs `rev=0.004000000`）。负荷载是普通反向荷载，
**不是** Midas 式回退/卸载语义，显式登记为边界。

| 量 | 独立锚点 | FE / 证据 | 判定 |
| --- | ---: | ---: | --- |
| amp(r=0.25) | `1.328877796` | 逐值 | PASS |
| amp(r=0.50) | `1.986287824` | 逐值 | PASS |
| amp(r=0.75) | `3.957766249` | 逐值 | PASS |
| pd075 ANSYS 归档放大比 | `3.957257` | `3.957766`（相对差 1.29e-4） | PASS |
| λ₁ Euler vs 内核 | `20.33138507` | `20.33138614` | PASS |
| λ₁ 联动 P/Pcr | `0.25/0.50/0.75` | 逐值 | PASS |
| 阶段累计 | `-3000` | `-3000` | PASS |
| 换顺序线性可交换 | `0.003000` | `0.003000` | PASS |
| 换顺序非线性不可交换 | `fwd≠rev` | `0.0036667 vs 0.0040000` | PASS |

**41/41 PASS、worst_rel(vs ANSYS CSV)=1.29e-4**；守卫
`cases/verify_g08_nonlinear.py` 51/51（含硬编码闭式锚点、发散/拉力/
内核错误码/阶段重复等负例与零污染）。新模块 `g08_nonlinear.py` 是
opt-in 口径层：不进默认 `.dat`、不调用内核求解器、不升能力矩阵 Y/P/N。

**口径边界（必须登记）**：P-Delta 闭式只适用于简支梁柱 + 跨中集中力，
不含初始缺陷、材料非线性、大挠度路径；λ₁ 联动只在轴力与参考荷载同模式
放大时成立；阶段顺序对照是解析示意（割线刚度退化），不是 FEM 真跑，
不实现 Midas 回退荷载控制；Midas 云端 API / GUI 几何非线性通道仍不可用
（§10.3），**不宣称 FEM≡Midas**。证据 `out/midas_g08_nonlinear_result.json`。

## 39. 板主应力 σ1/σ2 与 θp 方向包络（2026-12-05）

§36/§37 与状态第 27 条登记「无主应力方向包络」。新增 opt-in
`principal_stress_envelope.py`，补两项：σ1=6M1/h²、σ2=6M2/h² 分别
逐位置取包络（控制位置可不同），以及 θp=0.5·atan2(2Mxy, Mx−My)
主方向的**圆周包络**。

**为什么 θp 必须做圆统计**：θp 是**轴方向**（周期 π），直接 min/max
会在 ±90° 边界跳变。锚点 89°/91°/−89° 的朴素跨度是 **180°**，
而 doubling angle φ=2θ 的最小覆盖弧真值只有 **2°**；两者差两个数量级，
不是数值修饰。守卫同时核对圆均值在轴等价意义下 ≈90°（90.33°≡−89.67°）。

**σ1 控制方向不能代表全场**：合成三状态（σ1 max 处 θ=0°，另两处
±Mxy 给 ±45° 两轴）中，σ1 最大处的方向 0° 与方向弧端点相差 45°；
`naive_angle_at_sigma1_control()` 保留此错误做法作反例，不用于设计。
σ1/σ2 与 θp 都是三分量的非线性组合，必须先逐位置重组再统计。

零/近零应力处的 atan2 方向是数值噪声。`min_sigma_fraction=0.05`
（默认）只把 `|σ1| ≥ 5%·max|σ1|` 的位置纳入方向统计，并回报丢弃数；
σ1/σ2 包络本身不受阈值影响。真实板扫描中保留 95 个方向、丢弃 127 个
低应力样本，跨度从含噪声的 163.44° 收敛到统计口径内的值，诚实登记为
**方向分散（concentrated=False）**，不伪装成单一主方向。

| 量 | 独立锚点 | FEM / 证据 | 判定 |
| --- | ---: | ---: | --- |
| 纯弯 σ1/σ2 (h=0.2) | `150000 / 30000` | 逐值 | PASS |
| 纯扭 σ1/σ2 | `45000 / −45000` | 逐值 | PASS |
| 迹 σ1+σ2 | `6(Mx+My)/h²` | 与 Mxy 无关 | PASS |
| θp 特征方程残差 | `(Mx−My)sin2θ−2Mxy cos2θ=0` | `<1e-9` | PASS |
| 跨边界最小覆盖弧 | `2°` | 朴素 `180°` | PASS |
| 合成 σ1 max / σ2 min | `150000 / −45000` | 逐值 | PASS |
| σ1 单点方向漏 45° | `fwd≠arc` | `0° vs ±45°` | PASS |
| 活载 σ1 max | `6·M1max/h²` | `5.622379e6` | PASS |
| 组合 σ1 max vs moment_combo | `σ(M1)` 同源 | `8.046791e6` | PASS |

**79/79 PASS、worst_rel=1.33e-15**；守卫 `cases/verify_principal_stress.py`
68/68（含硬编码闭式锚点、圆统计边界、阈值负例与零污染）。新模块是
opt-in 口径层：不进默认 `.dat`、不调用内核求解器、不升能力矩阵 Y/P/N。

**口径边界（必须登记）**：σ1≥σ2 是代数值，σ1 max 对应下表面最大拉、
σ2 min 对应上表面最大压，不是 von Mises 或主应力差设计值；恒载须来自
线弹性静力工况；方向覆盖弧 ≥π/2 时方向分散，不得当作单一主方向；
影响面仍是 §34~§36 的 Kirchhoff 协调板 opt-in 结果；§39 当时 Midas 本体
通道不可用，**不宣称 FEM≡Midas 影响面**；该边界已由 §40 用 Midas 本体
真跑补齐「主应力公式口径」对拍（非影响面整体）。证据
`out/midas_principal_stress_result.json`。

## 40. Midas 本体板结果表 × FEM 主应力公式对拍（2026-12-05，LIVE）

§39 明确登记「未与 Midas 本体对拍」。本节补上真正的 Midas 本体真跑：
本机 Midas GUI（`D:/Program Files/CVLw.exe`）启动后恢复云端 API 通道，
真实建板模型 → `/doc/anal` 求解 → `/post/table` 读回板结果表，把 Midas
自己算出的弯矩/应力三分量代入 FEM 的主应力公式，逐值复现 Midas 的
主弯矩/主应力/主轴角。

**模型**：4×3 m 矩形板、t=0.2 m、E=3e10 Pa、ν=0.2，2×2 薄板单元
（Midas `PLATE` `STYPE=2`），四边简支，中心节点竖向集中力 −1000 N。
本机 `.mcb` 与结果 JSON 归档于 `out/midas_principal_stress_native*`。

**结果表口径（Midas 官方 JSON Manual 实测钉死）**：
- `PLATEFORCEUL` 单位长度板力：Mxx/Myy/Mxy/Mmax/Mmin 与两个 Angle
  列（第 10 列是轴向力角，第 16 列才是弯矩主轴角）；每单元 5 行，
  只取 `Node=Cent`；
- `PLATESTRESSG` 板应力：每单元 5 行 × Top/Bot 两组同名列，按列位置
  区分；Sig-XX/YY/XY 是厚度方向的面内应力，主值直接取应力张量特征值，
  **不再乘 6/h²**（6/h² 只用于从单位宽度弯矩换算表面应力）。

| 对拍量 | Midas 本体 | FEM 公式复现 | 相对差 |
| --- | ---: | ---: | ---: |
| M1 = Mmax（4 单元） | 逐值 | `principal_moments(Mxx,Myy,Mxy)` | 3.68e-12 |
| M2 = Mmin | 逐值 | 同上 | 3.68e-12 |
| 弯矩主轴 Angle | 逐值 | `principal_angle` | 1.42e-13° |
| σ1 = Sig-Max（Top/Bot） | 逐值 | 应力张量主值 | 5.31e-12 |
| σ2 = Sig-Min | 逐值 | 同上 | 5.31e-12 |
| 应力主轴 ANG | 逐值 | `atan2(2Sxy,Sxx−Syy)/2` | 4.69e-13° |
| Top/Bot 反对称 | 等值反号 | 主值互换 | 4/4 |

**20/20 PASS、status=LIVE**；守卫 `cases/verify_midas_principal_stress_native.py`
20/20（证据缺失时 SKIP，不虚报本体对拍）。联合包络证据：Midas 本体
Mmax 包络 104.8762 = FEM 主弯矩包络，且 > max(Mx=42.4336, My=61.8913)，
再次证明主弯矩联合扫描不可由单分量包络替代。

**口径边界（必须登记）**：这是对**主应力后处理公式**的本体对拍——
用 Midas 真实板单元结果验证 FEM σ1/σ2/θp 公式与 Midas 本体一致；
**不是**「FEM 板单元位移/弯矩 == Midas 板单元」（16 DOF Kirchhoff vs
Midas 薄板，绝对弯矩值不作逐值宣称）。轴角按周期 180° 比较；Midas
弯矩角/应力角分属不同表，不混用。不改内核、不写默认 `.dat`、不升
Y/P/N。证据 `out/midas_principal_stress_native_result.json`（`out/` 被
gitignore，不随仓库分发；换机器后须在有 Midas GUI+API 的环境重跑
`midas_compare_principal_stress_native.py` 取新证据，守卫无证据时 SKIP
不虚报）。

---

## 41. 3D 温度 ETMP/GTMP FEM↔Midas 本体对拍（2026-12-05，LIVE）

§30 此前只有 FEM 3D 温度入口 + 闭式锚点，Midas 本体 3D `/db/ETMP`
`/db/GTMP` 真跑未取得。本轮本机 GUI/API 通道在线，补上真实建模 →
`/doc/anal` → `/post/table` 的本体对拍：

- 均匀升温两端固结：Midas 轴力 480000 N ×2；FEM `N=-480000 N`；解析
  `EAαΔT=480000 N`。
- 均匀升温简支：Midas 自由端 DX=0.0024 m；FEM 同值；解析 `αΔT L=0.0024 m`。
- 梯度升温两端固结：Midas 端弯矩 4800 N·m ×2；FEM `My=-4800 N·m`；
  解析 `EIαΔT/h=4800 N·m`（3D 弯矩符号反号，按绝对值对拍）。
- 梯度升温简支：Midas 跨中 DZ=0.003 m；FEM 节点 2 UZ=0.003 m；
  解析 `αΔT L²/(8h)=0.003 m`。
- 两类温度均不产生轴力污染（简支均匀固端 FX=0，梯度固端 FX=0）。

**13/13 PASS、status=LIVE、worst_rel=4.34e-19**。守卫
`cases/verify_midas_temp_3d_live.py` 23/23（证据缺失时 SKIP）。边界：
只覆盖 3D 梁线弹性均匀温度与 TZ/HZ 线性梯度，不含 JTG 非线性温度
梯度与施工阶段温度；不改内核、不写默认 `.dat`、不升 Y/P/N。证据
`out/midas_temp_3d_live_result.json`（`out/` gitignore，换机需重跑
`midas_compare_temp_3d_live.py`）。

## 42. 3D NSPR + RIGD FEM↔Midas 本体对拍（2026-12-05，LIVE）

§29 的 ELNK/RIGD/OFFS 此前只有 FEM 侧转换 + 解析锚点。本轮尝试
Midas 本体 `/db/ELNK` 真跑，API 能写入 `SDR`，但同一模型分析时 DZ
刚度未进入结果，位移等同无弹簧梁；**不据此宣称 ELNK 已对拍**。
改走已验证的 `/db/NSPR` 接地弹簧 + `/db/RIGD` 主从：

- Midas 3D 梁 + 节点 2/3 DZ 接地弹簧 + RIGD `DOF=1000`；
- FEM 同构 BEAM + SPRING + `*CE` 真跑；
- `u2_midas=1.24843945e-05 m` vs `u2_fem=1.24843950e-05 m`；
  `u3_midas=1.24843945e-05 m` vs `u3_fem=1.24843920e-05 m`；
  RIGD/CE 均强制 `u2=u3`。

**7/7 PASS、status=LIVE、worst_rel=2.51e-12**。守卫
`cases/verify_midas_nspr_3d_live.py` 15/15。边界：只声明 NSPR/RIGD
小位移 3D 对拍；**ELNK GEN、TENS/COMP、OFFS 刚臂仍未取得本体真跑**，
保持 P 而不升格。证据 `out/midas_nspr_3d_live_result.json`。

## 43. 可下载 Midas 官方算例的来源核验（2026-12-05）

按用户要求检索了 Midas 官方技术支持附件。下载
`10_Cable_Stayed_Forward.mcb` 与 `10. Cable Stayed Forward.pdf`
到 `out/midas_official_examples/`，`.mcb` 的 SHA256 为
`ffca8044d28c2b5ab3ff41003cb77dcc6282f7889980bd5516cb966105a7da86`，
与 §19 已用的 `out/midas_reference/official_cable_models/` 源文件逐位一致。
因此 §19 的 FEM 反建与 7 工况 × 35 节点 × 6 分量位移 PASS 已有官方
下载来源背书；本轮**不重跑**已完成对拍。

同页还提供 `22 Cable Force Tuning`、`8 Cable Stayed Forward Unknown`、
`2 Cable Stayed Backward` 等官方模型；另有 AASHTO 单跨拱桥教程压缩包。
这些算例涉及索力调优未知荷载系数、倒拆/正装施工阶段、移动荷载 AASHTO
HL93 或非线性时程，当前 FEM 主链无同口径完整映射，本轮只登记来源与
功能边界，不虚报复现 PASS。

## 44. 施工过程计算 FEM↔Midas 本体对拍（2026-12-06，LIVE）

按用户「验证施工过程计算」要求，首次打通 Midas 施工阶段在线通道并完成
FEM↔Midas 本体真跑对拍。**这是 D 类施工阶段路径的第一条 Midas 证据**，
此前 §11.4 把 CB3D13 等列为「未对拍（施工阶段路径）」，本节的仅有最小
模型对拍不改变那一批算例的状态。

### 44.1 Midas 施工阶段 API 链路（本地实测可用）

- 端点：`/db/STAG`（阶段定义）、`/db/STCT`（分析控制）、`/db/GRUP`
  （结构组）、`/db/BNGR`（边界组）、`/db/LDGR`（荷载组）。结构组用
  `N_LIST`/`E_LIST` 挂节点单元；边界组须在 `/db/CONS` 的 ITEMS 里带
  `GROUP_NAME` 关联，否则 `/doc/anal` 报「边界条件没有定义」；荷载组
  须在 `/db/CNLD` 的 ITEMS 里带 `GROUP_NAME`，否则阶段激活不到荷载。
- 分析控制：`iINC_NLA=0`（线性）、`iNLA_TYPE=1`（累积）、
  `bINC_TDE=false`（关时变）、`bLAST_FINAL=true`。`/doc/anal` 真跑通过。
- 结果：线性施工阶段下 `/post/table DISPLACEMENTG` 按荷载工况读到的
  是该工况作用在**成桥态结构**上的解——P2 工况下 node2 有非零曲率
  （RY=6.25e-3）可证不是「阶段2 瞬时构型」。`cs_stage` 累计表在本机
  返回全零、`DISP_OPT` 三模式结果一致，故不宣称 Midas 阶段累计位移
  逐值 PASS。

### 44.2 模型与结果

3 节点 2 单元悬臂梁（x=0/5/10 m），E=3e10、A=1、I=1e-3；CS1 激活
单元1 并在 node2 施加 -5000 N，CS2 激活单元2 并在 node3 施加 -5000 N。

- Midas 工况表：P1(ST) node2 DZ=-6.944444e-3、node3=-1.736111e-2；
  P2(ST) node2=-1.736111e-2、node3=-5.555556e-2。
- FEM 同工况成桥态（单阶段全激活 + 单荷载，`example_3d_grillage` 真跑）
  逐节点逐值一致，**worst_rel=8.00e-07**（FEM 报告 7 位有效数字舍入）。
- FEM 真正两阶段链：阶段包络 `disp`=各阶段增量（阶段1 未激活 N3=0，
  阶段2 增量 N3=-5.555556e-2），成桥态 `final_disp`=累计（N2=-2.430556e-2、
  N3=-5.555556e-2），闭式 `PL³/3EI`、`P·a²(3L−a)/6EI` 逐项命中。

**16/16 PASS、worst_rel=8.00e-07**。守卫
`cases/verify_midas_stage_live.py` 21/21（证据缺失 SKIP 不虚报）。
证据 `out/midas_stage_live_result.json`、`out/midas_stage_live.mcb`。

### 44.3 边界

只覆盖**线弹性施工阶段**（无时变/徐变、无几何非线性、无索力调整、
无正装倒拆）。Midas 阶段累计位移表未取得，累计值由 FEM 两阶段链 +
Midas 分工况叠加互证，不宣称 FEM≡Midas 的施工阶段累计位移逐值一致；
CB3D13、D 类 10 项、官方倒拆/正装算例仍保持未对拍。不改内核、不写
默认 `.dat`、不升能力矩阵 Y/P/N。

## 45. 板壳单元进桥梁主链：FEM↔Midas 绝对结果收敛对拍（2026-12-06，LIVE）

按用户「板壳单元进桥梁主链」要求，把 §34~§40 已有的 16 自由度
Kirchhoff 薄板能力从影响面专项接入桥梁主链：`ModelSpec3D.plate_cases`
显式给工况 → `SolveResult.plate` → 统一结果表 / 3D 报告板壳章。
默认空配置不进 `.dat`、不改梁系静力/模态/动力结果。

### 45.1 对拍口径

粗网格下 FEM 的 16 DOF Hermite 协调板与 Midas 薄板单元公式不同，
**绝对弯矩不逐值相等**。本节改用共同基准：同一块 4 m × 3 m、厚 0.2 m
四边简支板，`E=3e10 N/m²`、`ν=0.2`，中心竖向点载 `-1000 N`，
在 2×2 / 4×4 / 8×8 / 12×12 四个网格上分别求解中心挠度，看两者是否
共同收敛到 Navier 双重级数解析解。

- Navier 中心挠度：`-6.259985e-06 m`。
- FEM 相对误差：`5.134% → 0.516% → 0.271% → 0.126%`。
- Midas 相对误差：`28.468% → 9.283% → 2.932% → 1.466%`。
- 最细 12×12 网格 FEM↔Midas 相差 `1.592%`（以 Navier 为分母）。

**7/7 PASS、LIVE**。证据 `out/midas_plate_absolute_result.json`；
`out/` 为 gitignore 证据目录，换机需重跑
`midas_compare_plate_absolute.py`。

### 45.2 主链接入与零污染

- 新模块 `plate_shell_3d.py`：点荷载 / 均布荷载 → 挠度场、
  Mx/My/Mxy、主弯矩、表面应力、支反力与平衡残差。
- opt-in 数据位：`ModelSpec3D.plate_cases`、`SolveResult.plate`；
  `solver_3d.solve()` 仅在有板工况时调用后处理。
- 统一出口：`result_3d.tables()` 出 `plate_summary_table` /
  `plate_moment_table`，`report_3d.build_document()` 出
  「板壳静力（Kirchhoff 薄板，设计辅助）」章，表与结果同源。
- 守卫 `cases/verify_plate_shell.py` **28/28 PASS**：Navier 挠度/弯矩
  锚点、平衡、主弯矩/应力公式、负例、`.dat` 逐字节零污染、无工况不出
  板表、报告同源、3D 主链真跑，以及 §45 LIVE 证据检查。

### 45.3 边界

本节证明的是**同一解析基准下的网格收敛一致性**，不证明粗网格 FEM
板单元与 Midas 板单元逐值相等。只覆盖小挠度、均质各向同性、线弹性
Kirchhoff 薄板静力；**不含 Mindlin 剪切、板-梁耦合、大挠度、材料
非线性、自动网格与实体单元**。多块板显式拒绝，一期只支持单块规则
矩形板局部分析。不改 FEM-Eigen 内核、不写默认 `.dat`、不升能力矩阵
Y/P/N。

## 46. PSC 钢束 Profile Converter：Midas TDNA/TDNT 本体回读（2026-12-06，LIVE）

按用户同意的推荐顺序，处理 FEM 没有但 Midas 桥梁计算必需的钢束
Profile 转换能力。Midas 官方 API 端点：`/db/TDNA`（Tendon Profile）
与 `/db/TDNT`（Tendon Property）。本轮真实建最小梁 + 钢束属性 +
2D Spline 钢束，`/db/TDNA` / `/db/TDNT` POST 后 GET 回读成功。

### 46.1 转换口径

- `PROFY` / `PROFZ` 按同一站位 s 合并；`PT` 是参考轴局部坐标，
  单位为 Midas 当前模型单位，调用方必须显式传 `length_scale_to_m`。
- `SHAPE=STRAIGHT` 支持 `AXIS=X/Y/VECTOR` 与 `XAR_ANGLE`；
  `CURVE/ELEMENT/NODE` 参考轴显式拒绝，不把曲面参考轴钢束拍平。
- 三点或拟合残差在容差内的二次线形输出 `PARABOLIC`，可进一步走
  `TendonDef.prestress_kwargs()` 生成 FEM 等效荷载候选；非抛物线
  只输出 `POLYLINE` 几何，显式拒绝伪等效荷载。
- 张拉力 P 不在 TDNA/TDNT 中，必须由调用方给 `P_N` 映射或
  `default_P_N`；缺失即拒绝，不猜值。
- 束面积 `AREA`、强度 `FPK`/`US` 来自 `/db/TDNT`；本 Converter
  不做 Midas PSC 设计验算、摩擦/伸长量或锚具计算。

### 46.2 本体证据与守卫

Midas 回读模型：2 单元 10 m 梁，TDNA 2D Spline 三点
`(s,z)=(0,-0.2),(5,-0.5),(10,-0.2)`。转换得到 FEM
`TendonDef`：`x0=0`、`x1=10`、`z0=z1=-0.2`、`sag=-0.3`、
`elems=[1,2]`，`Ap=0.00504`、`fpk=1.86e6`；跨中线 `-0.5`
与 Midas 回读逐点一致。等效荷载候选 `e=-0.2`、`s=-0.3` 可表达。

**12/12 PASS、LIVE**。证据 `out/midas_tendon_profile_live.json`；
`out/` 为 gitignore 证据目录，换机需重跑
`midas_compare_tendon_profile.py`。离线守卫
`cases/verify_midas_tendon_profile.py` **18/18 PASS**，覆盖端点、
正例、mm→m 换算、负例、POLYLINE 拒绝伪等价、`.dat` 零污染与
LIVE 证据检查。

### 46.3 边界

这是**数据口径本体对拍**：Midas 钢束几何/属性 → FEM 钢束对象，
不是 Midas PSC 应力、伸长量、摩擦损失、锚具或规范验算对拍。
不写 `.dat`、不改内核；只有调用方显式把转换结果挂到
`ModelSpec3D.tendons` 并构造 `Prestress3D` 才进入既有求解链。
不升能力矩阵 Y/P/N。

## 47. 动力与移动荷载 Midas 结果表最小复核（2026-12-06，SKIP）

为避免把历史受阻项当成永久结论，本轮只做最小复核，不重跑已完成
的动力/移动荷载口径守卫：Midas API 通道正常（`GET /db/NODE` 200），
但既有探测工程的特征值表 `EIGENVALUEMODE` /
`PARTICIPATIONVECTORMODE` 仍报「无分析结果」；反应谱工况
`RS1(RS)` / `RS1(RS:max)` 与移动荷载包络 `MV1(MV:max)` /
`MV1(MV:min)` 的 `DISPLACEMENTG` 均返回空消息。

结论不变：动力与移动荷载保持数据口径层/离线守卫，**不宣称
Midas 本体数值对拍**。证据 `out/midas_dyn_mv_result_recheck.json`
（SKIP，非 LIVE）。

## 48. 组合截面分阶段激活：Midas CSCS DB 本体回读 + FEM 等效（2026-12-06，DB LIVE / 结果表 SKIP）

按推荐顺序处理 FEM 没有但 Midas 桥梁施工计算必需的下一项。Midas 官方
端点 `/db/CSCS`（Composite Section for Construction Stage）可写入并回读
组合截面部件、参与阶段与用户自定义刚度；FEM-Eigen `*STAGE` 不支持阶段
直接切换 MAT/SECT，因此本轮新增 `midas_composite_stage.py`，把 CSCS
显式转成 **separate-element 阶段切换模型**，不改内核、不发明 `.dat` 语法。

### 48.1 转换口径

- 只接受 `TYPE=USER` 且部件给出 `STIFF_USER` 的 CSCS；`GENERAL`
  截面库自动计算刚度不读取，避免把不同刚度口径混为一谈。
- `ASTAGE` 表示截面激活阶段；部件 `CSTAGE` 为空表示该阶段即参与，
  非空则按该施工阶段参与。阶段顺序取 `/db/STAG` 的 `NO` / 键序。
- `MTYPE=ELEM` 用调用方显式给的 `element_E`；`MTYPE=MATL` 用显式
  `material_E[材料号]`；缺 E 即拒绝，不猜值。
- `CYP/CYM/CZP/CZM` 按 Midas 截面特性口径解释为中和轴到部件 ±y/±z
  边缘纤维距离，部件形心取 `(p-m)/2`；按 `E_i/E_ref` 做 EA、EI 平行轴
  换算。扭转 G 由显式 `poisson` 参数换算，只用于三维梁自由度检查。
- 输出模型去掉原梁单元，改为每阶段一套同节点、互斥激活的重复梁单元；
  原模型不被修改，`loads_by_stage` 显式传入阶段荷载。

### 48.2 本体证据与 FEM 真跑

Midas 本体建立 2 单元 10 m 悬臂 + 组合截面 + CS1/CS2 两阶段；
`TYPE=USER` 部件刚度：钢梁 `A=0.02, Iyy=0.001, z=(0.7-0)/2=0.35`，
混凝土板 `A=0.33, Iyy=0.002, z=(-0.1-0)/2=-0.05`，`E_s=2e11`，
`E_c=3e10`。POST 后 GET 回读，`SEC/ASTAGE/TYPE`、两个部件的
`PART/MTYPE/MAT/CSTAGE/AGE` 与全部 `STIFF_USER` 数值逐项一致。

转换后：CS1 只激活钢梁，`A=0.02, Iy=0.001`；CS2 钢梁+板均激活，
`A*=0.0695`、`Iy*=0.00357913669`、`z*=0.0651079137`。FEM 两阶段
separate-element 模型真跑，最终 DZ `-0.000465662 m`，与换算截面悬臂
解析 `-0.000465661642 m` 一致。**15/15 PASS，DB LIVE + FEM 真跑**。
证据 `out/midas_composite_stage_result.json`；离线守卫
`cases/verify_midas_composite_stage.py` **34/34 PASS**。

### 48.3 边界

Midas 本机 `DISPLACEMENTG` / `COMPSECTBEAMFORCE` /
`COMPSECTBEAMSTRESS` 在该组合截面施工阶段工况下仍返回空表，
**结果表 SKIP**：本节不宣称 FEM≡Midas 组合截面数值结果，只证明
CSCS 本体数据回读、阶段语义转换和 FEM 换算截面模型可运行。
不含时变、徐变、收缩、温度、剪力滞后、板梁耦合、大挠度与材料
非线性；`GENERAL` 自动截面库、tapered 组合截面、未知材料 E 显式拒绝。
不改 FEM-Eigen 内核、不写默认 `.dat`、不升能力矩阵 Y/P/N。

## 49. 索力调整 / 未知荷载系数：Midas PTNS+ULFC DB 本体回读 + FEM 目标索力真跑（2026-12-06，DB LIVE / 优化结果表 SKIP）

继续按“FEM 已有能力先对拍、再补桥梁必需缺口”的顺序，本节补索力调整
数据链。Midas 官方端点 `/db/PTNS`（Pretension Loads）和 `/db/ULFC`
（Unknown Load Factor Constraints）可写入并 GET 回读真实 payload；
本机没有可回读的未知荷载系数组（目标函数/符号/加权）端点，结果表也读不到
优化因子。因此新增 `midas_cable_tuning.py`，只做“基线 + 已写明的目标”
到 FEM 目标索力的显式转换，不反算 Midas 优化因子。

### 49.1 转换口径

- `/db/PTNS` 给每条索/桁架的张拉基线（荷载工况、荷载组、TENSION）。
  `/db/ULFC` 给未知荷载系数约束；只接受 `TYPE=TRUSS` + `EQ=true` +
  `bVALUE=true` + `VALUE` 的桁架力等式值约束，`COMP=0/1` 为 I/J 端。
- 力单位由调用方读 `/db/UNIT` 后显式给出 `force_scale_to_N`；
  `N / KN / TONF` 有明确换算表，未知单位拒绝，不按默认猜。
- `element_map` 显式给出 `{Midas 单元号: FEM 单元号}`；不给时按恒等映射
  并在结果里写明。多个 PTNS 工况或多个 ULFC 目标指向同一单元时拒绝，
  不隐式选一条。
- 目标通过 `apply_to_stage()` 写进调用方给定的 `Stage3D.tensions`；
  同单元若已有不同目标则报错。转换本身不写 `.dat`、不改内核、不改默认模型。
- `BEAM/DISP/REAC` 约束、不等式上下界、以另一构件为目标的约束只登记到
  `unsupported`；不把未经求解的 Midas 约束伪装成 FEM 索力目标。

### 49.2 本体证据与 FEM 真跑

Midas 本体建立 2 节点单 TRUSS + `PS` 荷载工况 `PRET` + PTNS 基线
`TENSION=120`（当前单位 `TONF`） + ULFC 约束 `C1-TARGET`
（`TYPE=TRUSS, COMP=0, EQ=true, bVALUE=true, VALUE=100`）。
GET 回读逐项一致。换算后基线 `1176798 N`、目标 `980665 N`，目标/基线
`0.833333`，显式证明目标不是拿张拉基线冒充。

FEM 最小阶段调索模型（单根 CABLE，一端全固结、另一端仅轴向自由）真跑：
`.dat` 写出 `TENSION=1:980665`，内核阶段成桥索力 `T=980665 N`、
`dev=0`，精确命中 ULFC 目标。**14/14 PASS、DB LIVE + FEM 真跑**。
证据 `out/midas_cable_tuning_result.json`；离线守卫
`cases/verify_midas_cable_tuning.py` **33/33 PASS**，覆盖端点、单位换算、
映射、正例、负例、零污染、阶段冲突、FEM 真跑与 LIVE 证据。

### 49.3 边界

Midas 本体分析可完成，但 `TRUSSFORCE` 结果表仍返回空消息；未知荷载系数
结果/索力调谐图也无 API 结果表，因此**优化结果表 SKIP**。本节不宣称
FEM≡Midas 优化结果，只证明 DB 本体数据回读、TRUSS 等式目标传递和 FEM
阶段索力真跑精确命中。不解 Midas 目标函数、符号、加权与迭代调索；
不含时变、徐变、施工阶段索力迭代、板梁耦合与材料非线性。不改内核、
不写默认 `.dat`、不升能力矩阵 Y/P/N。

## 50. 非线性施工阶段：Midas STCT 控制口径 → FEM `stage_nl`（2026-12-06，DB 探测 SKIP / FEM 真跑）

按“桥梁计算必需、尽量 Midas 本体对拍”的顺序补施工阶段非线性控制口径。
Midas 官方 `/db/STCT`（Construction Stage Analysis Control Data）已确认：
`iINC_NLA=0/1/2` 分别是线性、几何非线性、材料非线性；
`iNLA_TYPE=0/1` 分别是独立阶段、累积阶段；线性累积阶段另有
`bINC_PDL` 与 `bINC_TDE`。本机最小 payload 因缺 `iLSTEP`（荷载步数）被
Midas 明确拒绝，官方完整 payload（`iINC_NLA=1, iNLA_TYPE=1,
iLSTEP=1, iMAXITER=30`）才被接受。

### 50.1 转换口径

新增 `midas_nonlinear_stage.py`，把 `/db/STCT` 显式映射为
`solver_3d.solve(kind=...)`：

- `iINC_NLA=1 + iNLA_TYPE=1` → `stage_nl`，即
  `example_3d_stage_nl.exe` 的全量平衡累计解；
- `iINC_NLA=0 + bINC_PDL=true + iNLA_TYPE=1` → `stage_nl` **候选**，
  明确警告不是 Midas 增量 P-Delta；
- `iINC_NLA=0 + iNLA_TYPE=1` → 既有 `grillage3d` 线性阶段；
- `iINC_NLA=2`（材料非线性）、`iNLA_TYPE=0`（独立阶段）、
  `bINC_TDE=true`（时变）显式拒绝，不把 FEM `creep_dphi` /
  `Stage3D.time` 伪装成 Midas TDE；
- `iLSTEP/iMAXITER/DV/bDISP/bFORC/bCNS` 等收敛与高级字段只登记到
  `controls` / `unsupported`，不作为 FEM 输入，也不参与内核选择；
- 缺字段、非法值、多控制未指定 `control_id` 一律拒绝，不猜默认值。

### 50.2 FEM 真跑与本体边界

FEM 侧用已注册 `stage_nl` 内核真跑两阶段悬臂索：两阶段收敛、Newton
trace 2 条、阶段 1 端挠度 `-0.0555544 m` 对欧拉解 `-0.0555556 m`
（相对差约 2e-5），`.dat` 不含材料非线性语义。**4/4 PASS**。

Midas 侧本次通道在写入非线性 STCT 后持续超时，`GET /db/NODE` 也无法
恢复，未能取得回读与分析结果表。因此本节记为 **SKIP**，不宣称
FEM≡Midas 非线性施工数值结果；证据 `out/midas_nonlinear_stage_result.json`
明确写入通道超时与“不逐值等价”边界。离线守卫
`cases/verify_midas_nonlinear_stage.py` **29/29 PASS**，覆盖官方取值、
正例、P-Delta 候选、材料/独立/时变负例、非法字段、高级字段只登记、
表同源、零污染、`stage_nl` 真跑与 SKIP 证据检查。

### 50.3 边界

只证明 FEM 目标内核可用、STCT 字段语义被严格拒绝/登记；不证明
Midas 非线性施工阶段逐值等价。不含材料非线性、独立阶段、时变/徐变、
收缩、正装倒拆、Midas 阶段累计位移表与回退荷载控制。不改 FEM-Eigen
内核、不写新 `.dat` 语法、默认不改既有模型、不升能力矩阵 Y/P/N。

## 51. 调索二期：Midas 多目标 ULFC → FEM 一次调索闭环（2026-12-06，DB LIVE + FEM 真跑）

§49 只做单目标的 PTNS→ULFC 目标传递。本节补**多目标闭环**：三条索的
张拉基线与 ULFC 目标一次写入 Midas 并 GET 回读，经 §49 转换器转出三条
FEM 目标，再用新增 `midas_cable_tuning_closure.py` 一次写入同一阶段、
真跑内核、逐索核对残差。Midas API 通道在非线性施工阶段探测中卡死后已
重启并在 GUI 里重新注册客户端，本节为恢复后的首个 LIVE 对拍。

### 51.1 闭环口径

- `apply_targets_to_stage()` 把 `target_tensions_N` 一次写入显式给定的
  `Stage3D.tensions`；目标必须有限正，同单元已有不同目标时报错，同值幂等。
- `build_multi_cable_stage_model()` 为每条目标建一对独立节点 + 一根
  CABLE 的最小模型，单元号沿用目标键，横向自由度显式约束。
- `run_cable_tuning_closure()` 真跑 `grillage3d` 阶段调索，逐索读回
  `stage_cables[(阶段, 单元)].T`，与目标比较相对残差，生成
  `cable_closure_table`（目标/实测/残差/无应力索长/判定）；默认阈值
  1e-5，只区分"命中"与"超差"，不是工程合格判定。
- 残差超限时登记 issue、`all_converged=False`，不静默吞掉。

### 51.2 本体证据与 FEM 真跑

Midas 本体建立 3 根 TRUSS + 3 个 `PS` 张拉工况 + 3 条 PTNS 基线
（120/130/140 TONF）+ 3 条 ULFC 等式目标（100/110/90 TONF）。GET 回读
三条基线与三条目标均一致。当前单位 TONF 显式换算 `1 TONF = 9806.65 N`，
转出 FEM 目标：`980665 / 1078731.5 / 882598.5 N`。

FEM 三索一次调索真跑，逐索实测：

- 单元 1：目标 `980665 N`，实测 `980665 N`，残差 `0`，L0 `9.96079 m`；
- 单元 2：目标 `1078731.5 N`，实测 `1078730 N`，残差 `1.39e-06`，L0 `9.95687 m`；
- 单元 3：目标 `882598.5 N`，实测 `882598 N`，残差 `5.67e-07`，L0 `9.96471 m`。

**8/8 PASS、DB LIVE + FEM 真跑**。证据 `out/midas_cable_closure_result.json`；
离线守卫 `cases/verify_midas_cable_closure.py` **24/24 PASS**，覆盖目标写入、
冲突/非正/非有限负例、多索模型、FEM 闭环、残差表同源、阶段越界、
零污染与 LIVE 证据。

### 51.3 边界

本节是 **FEM 目标索力命中闭环**，不是 Midas 未知荷载系数求解。
`/db/ULF`、`/db/ULFG`、`/db/ULC` 本机无端点，目标函数/符号/加权不可
回读，优化因子不可反算；不宣称 FEM≡Midas 优化结果。不含迭代调索的
Midas 结果表对照、时变/徐变索力、BEAM/DISP/REAC 约束、不等式上下界。
不改 FEM-Eigen 内核、不写新 `.dat` 语法、默认不改既有模型、不升 Y/P/N。

## 52. 索自重/调索口径三级隔离（2026-12-07，FEM 两内核，非 Midas 对拍）

§50/§51 的偏差排查把 FEM 自身两条索张拉路径拆开。结论不是简单的
"Midas 无应力索长、FEM 初应变"：`stage_nl` 已经用无应力索长迭代，
但 §51 闭环默认走的 `grillage3d` 用初应变等效荷载；同时 3D 阶段求解器
在 `readModel3D` 就拒绝 `*GRAVITY` / `*SELF_WEIGHT` / `*ELEMENT_LOAD`，
所以索自重不能靠这些字段混进阶段算例。

### 52.1 代码口径

- `run_cable_tuning_closure(..., solver_kind="grillage3d"|"stage_nl")`
  显式选择内核；默认值保持 §51 既有口径，未登记内核键硬拒绝。
- `cable_weight_audit(model)` 逐索登记 `W`、`DENS·A·g`、阶段禁用荷载字段，
  在闭环结果里新增 `weight_audit` 与 `cable_weight_audit_table`；
  只登记，不把 `W=` 偷换成"已算自重"。
- `build_multi_cable_stage_model()` 新增 opt-in `drop_m / real_W /
  density / gravity / spring_k / stages`；默认参数 `.dat` 逐字节不变。

### 52.2 三级隔离真跑

守卫 `cases/verify_cable_weight_isolation.py` **22/22 PASS**，证据
`out/cable_weight_isolation/isolation.json`（`out/` gitignore）。

1. **L1 单索无 W、单阶段**：斜索 + 活动端弹性支承，目标 `200000 N`。
   `grillage3d` 实测 `200000 N`、L0 `11.17290 m`；`stage_nl` 实测
   `200018 N`、L0 `11.15920 m`；两路 L0 相对差 `1.226e-03`。
   两条路都命中，无应力索长参数化没有结构性冲突。
2. **L2 单索 W=7700 N/m**：`grillage3d` L0 `11.23460 m`，
   `stage_nl` L0 `11.22260 m`，相对差 `1.068e-03`；两路 L0 相对无 W
   分别增加 `0.06170 m` / `0.06340 m`。线性阶段里 `W` 只进 L0/垂度/
   Ernst，不产生荷载；`stage_nl` 才按 `W·L0/2` 施加两端竖向节点力。
   负例确认带 `*GRAVITY` 的阶段模型被内核硬拒绝。
3. **L3 双索两阶段、W=7700 N/m**：`stage_nl` 实测索力 `200008 /
   300003 N`，前索阶段 1→2 的 L0 保持 `11.222600 m`，后激活索不污染
   阶段 1；`grillage3d` 同阶段前索 L0 `11.23460 m`，与 `stage_nl`
   相对差 `1.068e-03`。

### 52.3 边界与结论

- 这是 **FEM 两内核自隔离**，不是 Midas 本体对拍；不宣称 FEM≡Midas。
- 不能把 §51 偏差全部归因于"初应变"：线性阶段路确实不同，但 `stage_nl`
  的口径已是无应力索长；更大的剩余差异来自阶段全量/增量语义、W 自重
  实现、ULFC 目标非最终优化值、单位/端点/激活时机。
- 对 Midas 几何非线性施工/调索，必须用 `stage_nl` 路径并逐阶段核对
  `T` 与 `L0`；保留 `grillage3d` 结果时须标明"初应变目标命中"。
- 不改 FEM-Eigen 内核、不写新 `.dat` 语法、默认不改既有算例、不升 Y/P/N。

## 53. 索自重等效节点荷载通道（2026-12-07，FEM 自身补强，非 Midas 对拍）

§52 确认 3D 阶段求解器拒绝 `*GRAVITY` / `*SELF_WEIGHT` / `*ELEMENT_LOAD`，
线性阶段里索的 `W` 只进 L0/垂度、不产生荷载。本节在 **不改内核** 前提下
补上这条缺口：把 CABLE 的线重沿参考长度折算成两端等效竖向节点力，挂进
内核唯一接受的阶段荷载通道 `*STAGE_LOAD`（已被 §44 验证）。

- 新模块 `cable_self_weight.py`：`cable_weight_nodal_loads()` 纯计算、
  `apply_cable_self_weight()` opt-in 挂进 `Stage3D.loads`（按
  `(node,dof,value)` 幂等，重复调用不叠加）、`cable_weight_equilibrium()`
  静力自检。`projection` 支持 `horizontal`（默认，总重 `W·|Δx|`）与
  `chord`（`W·弦长`）。**水平投影为 `√(Δx²+Δy²)`，含 y 分量**，
  与内核 `horiz(e)`（`fem_3d.hpp:1901`）同源。
- 解析锚点：水平索 `W=7700 N/m`、`Lh=10 m` → 总重 `77000 N`、两端各
  `-38500 N`；斜索弦长 `√(10²+5²)=11.180 m`，两种口径相差超过 1% 时
  显式登记。真跑确认无荷载模型位移为 0、加等效荷载后 `dz=-0.00385 m`、
  `W` 翻倍位移翻倍（线性），证明内核确实计入。
- **交叉检查修正两处静默错误（2026-12-07）**：
  ① 幂等去重用 `(node,dof,value)` 集合，两根索共享节点且荷载值相同时，
  同一次调用内的第二份被误判为重复 → 共享节点只挂 `-38500` 而非 `-77000`、
  总荷载 `-115500` 而非 `-154000`。改用 `Counter` 重数计数，共享节点现
  各挂一次、重复调用仍幂等；
  ② 水平投影旧实现只用 `|Δx|`，对横向偏移 3D 斜索低估总重（`dx=dy=10`
  时取 `10 m` 而非 `14.142 m`、总重 `-77000` 而非 `-108894 N`），已改为
  `√(Δx²+Δy²)`，与内核 `horiz()` 及审计表 `_cable_geometry()` 一致。
- 守卫 `cases/verify_cable_self_weight.py` **19/19 PASS**（含上述两处回归）。
- **边界**：这是等效集中荷载，线性阶段下**不产生垂度曲线**；垂度仍须
  `stage_nl` 的 L0 迭代表达。与 Midas 分布自重、`stage_nl` 的 `W·L0/2`
  端载是三种不同口径，不得互相代替。不宣称 FEM≡Midas，不升 Y/P/N。

## 54. 目标索力 → 无应力索长 L0 独立解析锚点（2026-12-07，FEM 自身补强）

给调索一条**不依赖内核**的可审计真值链，复现内核初值公式
（`fem_3d_nl.hpp:1695-1699`）：
`sag = w²Lh³/(24T²)`，`L0 = (Ln + sag)/(1 + T/EA)`。

- 新模块 `cable_l0_anchor.py`：`analytic_unstrained_length()` 闭式 L0、
  `analytic_tension()` 二分反解（下料长度→预期索力）、`l0_anchor_table()`
  对照表。
- 真跑对照（`stage_nl`，`T=200000 N`、`Ln=11.180 m`、`Lh=10 m`）：

  | 边界 | W (N/m) | 解析 L0 (m) | 内核 L0 (m) | 相对偏差 |
  | --- | --- | --- | --- | --- |
  | 两端固定 | 0 | 11.179222 | 11.179200 | 1.96e-06 |
  | 两端固定 | 7700 | 11.240976 | 11.241000 | 2.12e-06 |
  | 两端固定 | 20000 | 11.595847 | 11.595800 | 4.05e-06 |
  | 活动端弹簧 | 0/7700/20000 | 同上 | 11.1592/11.2226/11.5788 | 1.47e-03~1.79e-03 |

- 反解自洽 `T(解析 L0)` 与输入 `T` 相对差 `6.13e-11`；`T≤0`、二分区间
  不同号均显式拒绝。**交叉检查修正**：默认二分上界 `1e9` 不足以覆盖
  `T>1e9` 的下料长度反解（`T=2e9` 的 `L0=5.590 m` 会被误报区间不同号），
  现对用户未显式缩窄区间的调用自适应扩展上下界，显式窄区间仍拒绝负例。
  `T=2e9/5e9` 反解相对差 `2.17e-11/1.64e-11`。
  守卫 `cases/verify_cable_l0_anchor.py` **10/10 PASS**。
- **边界**：闭式解只对**两端节点固定**精确；活动端/结构耦合时内核回读 L0
  因节点位移分离（~1.5e-3），属边界条件不同、非内核错误，表内按
  `boundary` 标签分列。内核 L0 文本仅 6 位小数，残差 ~1e-6 正常。
  不宣称 FEM≡Midas，不升 Y/P/N。

## 55. 施工/调索统一审计表（2026-12-07，FEM 自身补强，非 Midas 对拍）

把 §53/§54 三条链汇总到一张逐索逐阶段表，让差异可定位到项：内核回读
`T/L0` × 解析闭式 `L0` × 索自重口径（`W`/投影/等效荷载）。

- 新模块 `cable_stage_audit.py::build_stage_audit(model, result)`：不改模型、
  不调内核，从 `SolveResult.stage_cables` + 模型几何构造
  `cable_stage_audit_table`（12 列）；活动端按 `boundary` 单列并登记 issue。
- 真跑验证：两端固定单索审计行解析 L0 `11.240976` vs 内核 `11.241000`
  （`2.12e-06`），目标索力 `200000 N` 命中；离线验证两索逐行、目标读回、
  投影口径切换（horizontal `77000 N` → chord `86089 N`）均不改 `.dat`。
- 守卫 `cases/verify_cable_stage_audit.py` **14/14 PASS**。
- **边界**：三张表分属不同口径，只做汇总展示，不把任一项写成
  "FEM≡Midas"；不宣称解析 L0 与活动端内核 L0 相等。不升 Y/P/N。

## 56. Midas 调索对拍接双内核口径刻画（2026-12-07，FEM 自身链路 + 通道探测）

§51 的调索对拍脚本 `midas_compare_cable_closure.py` 原本只跑 `grillage3d`
初应变路。本节把它接上 `stage_nl` 无应力索长路 + §55 统一审计表，并新增
`--offline` 模式：Midas 云端不可用时仍能产出 FEM 侧口径证据，不虚报。

**Midas 通道实测（本机，2026-12-07）**：进程 `CVLw` 存活、`GET /db/NODE`
返回 200；线性施工阶段模型可写入并 `/doc/anal`，结果表 `PRET(ST)` 工况下
`DISPLACEMENTG` / `TRUSSFORCE` 均返回 `HEAD`+`DATA`（轴力列 `Force-I/J`）。
但两点使线性表不能当调索真值：① PTNS 为 PS 荷载，须经 `LDGR` 荷载组激活
（`ACT_LOAD` 直接用工况名会被 Midas 拒 `Unknown Error`）；② 两端全固定索
的 PTNS 张拉力被支座反力完全吸收，`Force-I/J=0`，与 FEM 目标索力不同口径。
非线性施工（§50 完整 `STCT`，`iINC_NLA=1`）`/doc/anal` 本机云端 read
timeout（180 s），结果表仍不可读——边界在 Midas 云端算力，不在 FEM。

**FEM 双内核刻画（离线真跑，同一组 3 条 ULFC 目标）**：

| 内核路径 | 建模口径 | 三索残差 | 审计表 |
|---|---|---|---|
| `grillage3d` | 水平索、`W=0`、初应变等效荷载 | `0 / 1.39e-06 / 5.67e-07` | 3 行 12 列 |
| `stage_nl` | 斜索 5 m、`W=7700 N/m`、弹簧端、L0 迭代 | `5.10e-06 / 7.88e-06 / 7.36e-06` | 3 行 12 列 |

两路 L0 相对差 `0.112 / 0.112 / 0.113`，逐索登记于 `L0_rel_diff_by_kernel`；
差来自建模口径（斜索+自重+活动端 vs 水平索+无自重），不是残差超限。
`cable_stage_audit.build_stage_audit()` 新增可选 `solver_kind`：默认取
`result.kind`（零污染），对拍脚本显式传路径名，避免 `stage_nl` 内核复用
grillage3d 标识导致误记。

- 守卫 `cases/verify_midas_cable_closure_dual.py` **21/21 PASS**；离线脚本
  `midas_compare_cable_closure.py --offline` 自身 10/10。

## §57 L0 口径差正交归因：0.112 到底差在哪

§56 登记的 `0.112/0.112/0.113` 是**混杂差**：那条对比同时改了几何
（水平 → 5 m 斜索）、自重（`W=0` → `7700 N/m`）和边界（固定 → 弹簧），
不能整体解释成"内核口径差"。新增 `cable_l0_attribution.py`，用 2×2×2
全因子（G 几何 / W 自重 / B 边界）在**同一组因子水平上**分别跑
`grillage3d` 与 `stage_nl`，再按主效应分解。

**先做命中判定，再做归因。** 实测发现 `stage_nl` 的无应力索长迭代需要
活动端自由度：两端硬约束的 4 组（000/010/100/110）回读 `T=0` 或达到
迭代上限，目标索力根本没建立。这些样本一律按 `target_hit=False` 登记
并从配对中剔除，绝不用回读的 L0 冒充"命中目标"值。只有弹簧端 4 组
（001/011/101/111）两路都命中，才用于归因。

| 因子 | 平均边际 ΔL0 (m) | 占基线比例 | 有效配对 |
|---|---:|---:|---:|
| 几何（drop 0→5 m） | +1.18120 | +11.82% | 2/2 |
| 自重（W 0→7700 N/m） | +0.06240 | +0.62% | 2/2 |
| 内核（stage_nl − grillage3d） | −0.01363 | −0.14% | 4/4 |
| 边界（仅 grillage3d 可测） | +0.00133 | +0.01% | 4/4 |
| **分解残差**（不进 gap 分解） | **−0.00058** | **0.05%** | — |

代表性索力 200 kN；终态对基线的总 gap 为 `1.22939 m`。**占比口径必须
分开写**：归一化占比（几何效应 / 各效应绝对值之和）为 **94.0%**；
`geometry_over_gap`（几何效应 / 总 gap）为 96.1%，但内核项是负抵消，
高索力下该值会 **>100%**，不能当占比用。分解残差 0.05%，说明三项主效应
已闭合。同口径（弹簧端）两内核 L0 相对差最大 `1.45e-03`，全部 <1%。

**跨索力复核纠正了"内核差固定 0.14%"的说法。** 两内核的 L0 反算用的是
**同一个内核函数** `cableUnstrainedLengthForTension()`（fem_3d.hpp:231，
`grillage3d` 在 2213 行调用），公式本身同源；差异来自求解路径造成的
节点位移/弦长不同——弹簧端越软、目标索力越大，位移差越明显：

| 目标索力 | 归一化几何占比 | 内核效应 (m) | 内核/几何 | 分解残差 |
|---:|---:|---:|---:|---:|
| 100 kN | 82.3% | −0.00680 | 0.58% | 0.02% |
| 200 kN | 94.0% | −0.01363 | 1.15% | 0.05% |
| 500 kN | 96.3% | −0.03443 | 2.92% | 0.09% |
| 1000 kN | 94.2% | −0.06924 | 5.86% | 0.16% |

所以结论应表述为：**`0.112` 的绝大部分是建模几何设定不同；内核口径差
随索力与活动端刚度变化（200 kN 下约 1.15% 的几何量级，1 MN 下约
5.86%），不是固定常数**。把混杂差整体写成内核差异是错误的解读，
现已纠正；把内核差写成固定比例同样错误，也已纠正。

归因结果随 `--offline` 证据落盘于 `out/midas_cable_closure_dual_result.json`
的 `l0_attribution` / `l0_attribution_tables`，两张表（全因子命中表、
主效应表，含残差行与两种占比）可直接审计。守卫
`cases/verify_cable_l0_attribution.py` **29/29 PASS**（含跨索力稳健性与
失败/未命中分类登记），`cases/verify_midas_cable_closure_dual.py` **22/22 PASS**。

- **边界**：这是 FEM 自身口径归因，**不是与 Midas 施工结果逐值对拍**；
  Midas 优化因子仍不可回读，不反算、不宣称 FEM≡Midas 优化结果，不升
  Y/P/N。不改内核、不写新 `.dat` 语法、默认不改既有模型。

## 58. 索链路边界守卫：共享节点 / 3D 几何 / 极端参数（2026-12-07）

前几轮守卫的系统性盲区（重载/共享节点、3D 横向几何、极端参数）单独
固化成 `cases/verify_cable_edge_cases.py`，**16/16 PASS**。三类边界：

- **A 重载/共享节点**：3 索不等值汇入同一节点，荷载各挂一次、总重守恒
  （`-462000 N`）；多阶段部分激活时 `apply_cable_self_weight()` 默认
  `active_only=True` 只挂本阶段 activate 中的索——因 `Stage3D.loads` 是
  **本阶段增量、跨阶段累加**，旧版每阶段全挂会在未激活阶段加载、累积后
  重复计入（回归负例 `active_only=False` 复现节点 `-154000` 的错误值）。
  修复后两阶段累加节点 2 为 `-77000`（两索各半），未激活索有显式登记。
- **B 3D 横向几何**：纯 y 向索（`ref=10`）、负 x 向索（`ref=10`）、大横向
  偏移（`ref=√(10²+30²)=31.6228`）均按 `√(Δx²+dy²)` 折算，与内核
  `horiz()` 同源；垂直索（水平投影为 0）显式跳过并登记 warning，不静默
  算出 0 荷载。
- **C 极端参数**：`T=1e3~1e12`、`W=1e-9~1e6` 下解析 L0 与二分反解自洽
  （相对差 `2.6e-11~4.7e-8`），垂度随 `w²` 单调有限。

**边界**：纯 FEM 自身口径边界守卫，不是 Midas 对拍；不改内核、不写新
`.dat` 语法、默认不改既有模型，不升 Y/P/N。CI 注册 8au。

## 59. 审计表边界三态：竖向自由端不再误判为固定（2026-12-07）

继续查潜在错误时抓到一个**口径缺陷**：`cable_stage_audit._is_fixed_both_ends()`
只把"竖向弹簧端"标为活动端，凡不是弹簧的端点一律当成硬约束。于是**竖向
完全无约束的自由端**（只约束水平、或根本没有边界记录）被误判为"两端固定"，
解析闭式 L0（`sag=w²Lh³/(24T²)`、`L0=(Ln+sag)/(1+T/EA)`，假设两端节点位置
固定）就被错误地当作可比真值——这类偏差本应单列为"不适用"，却会被当成
"两端固定仍对不上"的疑点，或因为布尔值为真而不触发 issue。

修复：新增 `_vertical_support()` 按单节点竖向 dof=3 的约束覆盖判定
`fixed/spring/free`，再由 `_boundary_state()` 给出三态标签：

| 端点竖向约束 | 边界标签 | 解析 L0 可比性 | 布尔兼容 |
|---|---|---|---|
| 两端均竖向硬约束（含 `dofs=(2,2)+(3,3)` 拆条约束） | 两端固定 | 可比（残差 ~1e-6） | True |
| 任一竖向弹簧（k>0） | 活动/弹簧端 | 分离属边界效应，单列 | False |
| 任一竖向无约束（自由端 / 无边界） | 竖向自由端 | **不适用**，L0 偏差不可当内核误差 | False |

- `free_z`（只约束 dof1）与 `no_bc`（索端无边界）旧版均返回"两端固定"，
  修复后均为"竖向自由端"，并显式登记 issue；
- `hard`、`split_yz`（build_multi 的 y/z 拆条约束）仍为"两端固定"，
  `spring` 仍为"活动/弹簧端"，既有两态语义零污染；
- `_is_fixed_both_ends()` 保留为布尔兼容入口，语义由"非弹簧即固定"收紧为
  "两端竖向均硬约束"。

真跑复核：两端固定探针解析 L0 `11.240976` vs 内核 `11.241000`（相对差
`2.12e-06`）、目标索力命中（T=200000 N），与修复前一致。守卫
`cases/verify_cable_stage_audit.py` **14/14 → 25/25 PASS**（新增三态判定、
单节点状态、自由端 issue 登记与零污染；内核缺席时真跑步骤仍 SKIP）。

**边界**：纯 FEM 自身口径纠错，不是 Midas 对拍；不改内核、不写新 `.dat`
语法、默认不改既有模型，不升 Y/P/N。CI 注册 8av。

## 60. 全面检查 FEM 自身错误：八处真实缺陷（2026-12-07）

五个只读审查 agent 分模块覆盖 2D/3D 求解链、截面/荷载后处理、专项单元、
转换/映射层，静态推断逐条最小复现甄别（排除误报），确认并修复八处真实
缺陷。统一守卫 `cases/verify_fem_self_audit.py` **16/16 PASS**。

| # | 模块 | 缺陷 | 复现（修复前 → 修复后） | 严重度 |
|---|---|---|---|---|
| 1 | `nl_parser.py` | 中文"千牛/米"被 UDL 与裸集中力正则各抓一次，荷载双计 | `20千牛/米` → `[udl,point]` → 仅 `[udl]` | 高 |
| 2 | `units_guard.py`/`bridge_llm.py` | 桁架 `udl` 未登记单位哨兵，`fill_defaults` 派生的 `node_load` 在哨兵之后，放大 1000 倍 | `udl=20000` → `node_load=150000 kN` → `20 kN/m`、`150 kN` | 高 |
| 3 | `dynamic_3d.py` | 时程基底剪力用 `ΣΓ·q̈`（量纲 m/s²），漏有效质量 | 单阶 `m_eff=1e6` → 约 990 → `9.879e5 N` | 高 |
| 4 | `result_3d.py` | 最大竖向挠度取阶段增量包络 `disp` 而非成桥态累加 `final_disp` | 多阶段取临时构型 → 取成桥态；单阶段逐位不变 | 高 |
| 5 | `dxf_section.py` | `scale≠1` 时偏移未乘 scale、面积重复乘 scale² | `CX=8000,CY=1250,AREA=4e-5` → `8,1.25,40` | 中 |
| 6 | `box_section_skew.py` | 梯形箱梁 `WT/WB` 沿用 `h/2`，未按真实形心取距 | `inset=1` 下缘模量放大、应力低估 → 按远缘 `max(cy,h-cy)` | 中 |
| 7 | `box_section_girder.py` | 斜腹板 `AW` 多乘 `1/cosθ`（tw 是水平投影厚度） | 30° 时 `AW` 放大 15.5%、`τ=V/AW` 低估 → 与倾角无关 | 中 |
| 8 | `dual_plane_3d.py` | 双索面横梁截面基于已折半主梁再折半 → 1/4 | 横梁 `A=A0/4` → `A0/2`（与单梁线一致） | 中 |

**口径要点**：
- 第 3 项与反应谱分支 `base_shear=m_eff·sa` 统一：`Γ=√(m_eff·mnorm)`、
  `mnorm=1/M_n`，故 `Γ²/mnorm=m_eff`；位移叠加仍用 Γ 正幅值。
- 第 4 项采用"优先成桥态、回退包络"：`final_disp` 非空取成桥态真值，
  为空（老结果/单阶段）回退旧 `disp`，既有黄金结果逐位不变。
- 第 6/7 项须同步交互图内嵌 JS（`girder_section_diagram.py`）与 App 副本，
  `verify_box_section_advanced` 121/121、`verify_box_section_girder` 68/68
  的 JS↔Python 交叉一致与逐字节副本守卫均通过。
- 本轮所有源文件改动已逐字节同步到 `BridgeStudio-App/app/` 副本。

**已识别但未纳入本轮**：`solver_3d._dofs()` / `performance_benchmark._dofs()`
按约束元组长度 `len(dofs)` 而非闭区间宽扣自由度（`dofs=(1,6)` 时统计偏大），
仅影响报告展示与规模登记、不进刚度矩阵；修复会牵动本机性能基准缓存的
规模字段与 App 副本，按最小变更原则本轮回退、如实登记，后续单独立项。

**边界**：纯 FEM 自身纠错，不是 Midas 对拍；不改内核、不写新 `.dat`
语法，除 opt-in 解析/截面口径外默认不改既有算例，不升 Y/P/N。CI 注册 8aw。

## §61 非线性施工/调索对拍尝试：Midas 通道受阻 + 索力回读口径定位（2026-12-08）

**这次做了什么**：换一个模型独立重建两阶段斜拉悬臂算例（BEAM 1-2 +
竖向 CABLE 3-2；阶段 1 梁 + 节点 2 下压 100 kN，阶段 2 激活索并给目标索力
1500 kN），两侧同源同几何同荷载；FEM 双内核真跑，同时对 Midas 本体发起
建模型/分析/读表尝试。**修正了 §50 的两个致命缺陷**：那次的 Midas 模型里
没有索单元、且索两端硬约束使 PTNS 轴力被支座吸收为 0，所以"调索对拍"
此前根本不成立。

**Midas 侧（SKIP，未取到任何数值）**
- `POST /doc/new` `ReadTimeout` 240.3 s；`GET /db/NODE` `ReadTimeout` 60.2 s；
  `GET /db/UNIT` 12 s 超时。
- 反证：无效 MAPI-Key **0.27 s 返回 401**、缺 Key 0.2 s 返回 401 —— 服务与
  网络正常（同一 IP `52.82.125.171` 与 CVLw 的连接一致）。
- 结论：有效 Key 卡在**文档会话层**，需在产品端刷新密钥/会话；本次只登记
  SKIP 边界与建模口径，**未入库未执行的 Midas 脚本**（避免"看起来能跑"的
  假通道）：BEAM+TRUSS 两单元、两阶段 ACT_ELEM，PTNS 单位 TONF 须写精确等值
  `152.957 TONF`（150 TONF 只有 1470997.5 N，比 1.5e6 N 低 1.93%），且 PTNS
  必须挂进 `LDGR` 荷载组并在阶段 2 激活，否则张拉根本不参与分析。

**FEM 侧（双内核真跑，指标可判）**

| 指标 | 解析锚点 | `grillage3d`（初应变） | `stage_nl`（L0 迭代） |
|---|---|---|---|
| 阶段 1 端部 UZ | −7.9365 mm | −7.93651 mm | −7.93650 mm |
| 阶段 2 端部 UZ | +111.111 mm | +76.412 mm | +111.100 mm |
| 阶段 2 索力（内核回读） | 1500 kN | 1500.00 kN | 1499.98 kN |
| 阶段 2 索力（梁端静力反算） | 1500 kN | **1062.8 kN** | 1499.89 kN |
| 索 L0 | 5.8663 m | 5.90089 m | 5.86634 m |

梁端静力反算不依赖任何内核自报量：`T = −Vz(elem i 端) − F_ext`。

完整对拍表由 `midas_compare_nl_cable_stage.py` 产出：`--offline` 秒级跑完
FEM 双侧 + 解析锚点（10/10）；不带参数时同时尝试 Midas 本体（通道挂起则写
SKIP）。该脚本的 Midas payload 未经理性通道验证，PTNS→`LDGR` 的 `LCNAME`
关联已按 Midas 语义补上，恢复通道后须先验 payload 再读结果表。

**关键发现：线性路的索力回读是代数补正，不是平衡力**
- 纯索不可达目标试验（只挂 1 kN 却要 5 kN 索力）：`grillage3d` 回读
  **5000 N**、`stage_nl` 回读 **1000 N**（物理真值）。回显证据最干净。
- 斜拉算例：`grillage3d` 阶段 2 梁端 `Vz=−962.79 kN`，加回外载 100 kN 得
  实际索力 1062.8 kN，与回读 1500 kN 差 **+29.1%**，而 `dev` 仍报 0。
- 机理（读内核源码 `fem_3d.hpp` 阶段调索循环，**未改动**）：TENSION 走固定点
  迭代，默认 `tensionRounds=6` / `tensionTol=1e-4`；本算例 `k_cable/k_beam≈5.16`、
  谱半径 ≈0.838，需约 50 轮；末轮按 `Tnew=Ngoal+corr+EA/c0·Δc` 把 T 补正到
  目标，而 `U` 仍是上一轮解 —— `dev=0` 是账务自洽，不是平衡自洽。
- 影响：此前"`grillage3d` 目标索力命中 `dev=0`"**不能**作为强度/调索证据；
  与 Midas 的索力对拍只能用 `stage_nl`，或对 `grillage3d` 另做梁端静力反算。

**守卫**：`cases/verify_cable_tension_readback.py` **12/12** —— 不可达目标回显、
无目标时两内核一致、`stage_nl` 静力自洽、`grillage3d` 已知缺陷登记、阶段 1
解析锚点、阶段 2 目标口径、求解不改模型，全部变成可回归契约。

**通道恢复操作要点（2026-12-08 复现，供下次直接用）**
- GUI 上压着 `另存为`（`#32770`）模态框时，API 的 `/db/*`、`/doc/new` 会挂起
  或直接报 `client does not exist`；清掉模态框后 API **0.2~0.3 s 秒回**。
- 清完模态框仍报 `client does not exist` 时，对应 §24.1 的「工具 → API 设置
  已断开」，需在该对话框点「连接」恢复客户端会话。
- 本机 `D:\Program Files\DgnPlugIn` 对当前用户**不可写**，Midas 写
  `_restore.mcb` 报「拒绝访问」（`CIVILNX / 拒绝访问 ...\_restore.mcb`），
  `Ctrl+S` 会弹出该错误框并再次打断 API。建议以管理员身份启动 CVLw（或授予
  该目录写权限），否则每次保存都会复发。

**边界**：不宣称 FEM≡Midas（Midas 侧为零数值 SKIP）；不改 FEM-Eigen 内核、
不写新 `.dat` 语法、默认不改任何既有模型与算例，不升 Y/P/N。`grillage3d`
的调索迭代缺陷在守卫里**登记不修复**（内核域），后续单独立项。CI 注册 8ax。

---

## §62 Midas 本体真跑通：阶段 1 三方对拍成立（1.3e-8），阶段 2 仍未闭环（2026-12-08）

§61 的 Midas 侧是零数值 SKIP。本轮把通道彻底打通后，**Midas 本体第一次给出
可对拍的数值**，并且阶段 1 的精度超预期；阶段 2 仍卡在 Midas 的预张力表达上，
如实登记为未闭环。

### 62.1 阶段 1：Midas 本体 vs 解析 vs FEM（纯悬臂，同一物理量）

`cases/midas_stage1_beam_only.py` 一键复现（`doc/new → 建模 → saveas → anal →
读 P1(ST)`），产物 `out/midas_stage1_beam_only.json`。

| 来源 | 端部 UZ (m) | 相对解析锚点 |
|---|---|---|
| 解析 `−PL³/(3EI)` | `−7.936507937e-03` | — |
| FEM `grillage3d` | `−7.936510e-03` | `+2.6e-07` |
| FEM `stage_nl` | `−7.936500e-03` | `−1.0e-06` |
| **Midas 本体 `P1(ST)`** | **`−7.936507835328e-03`** | **`−1.28e-08`** |

反力 `FZ = 9.99999987e+04 N`（施加 `1e5 N`）。Midas 这一格比两个 FEM 内核都更
贴近解析锚点——它没有 FEM 侧的离散/收敛容差，属于"同物理量的独立实现"。

**为什么阶段 1 必须用"只含 BEAM"的模型**：不是偷懒，是 MAPI 表达力所限，见 62.3。

### 62.2 阶段 2：三条路都未打通（未闭环，不宣称一致）

| 尝试 | 结果 | 阻塞点 |
|---|---|---|
| `PTNS` 预张力 + 施工阶段 | 索力只到 `2.4356e+05 N`（目标 `1.5e+06`） | 阶段 1 的索内已有张力，阶段 2 施加后净张力远低于目标；Midas 侧语义与 FEM 的"目标索力固定点迭代"不同源 |
| 读施工阶段快照 `CS1(CS)/CS2(CS)` | 恒 0 行 | `.CS` 结果文件根本不生成；`STCT.bSAVE_OCS=True` 无效，结果目录只有 `CA1/CA4/CA6` |
| `TYPE=TENSTR` 无应力索长（与 FEM 的 L0 同源） | `/doc/anal` 拒绝 | OUT 明确终止：`CABLE ELEMENT NO : 2 HAVE NO WEIGHT DENSITY`；材料级 `DEN/MASS/bMASS_DENS` 全部填了仍报错，说明这是**单元级**字段，schema 未取得 |

结论：**阶段 1 对拍成立并可回归；阶段 2 不成立**。FEM 侧阶段 2 的
`+111.100 mm / 1499.98 kN` 仍只有解析锚点与 ANSYS 支撑，没有 Midas 佐证。
`TYPE=TENSTR` 是最有希望的同源路径（`NON_LEN` 就是 Lu，与 `stage_nl` 的 L0
是同一物理量），下一步只需拿到索单元级重量密度的字段名即可接上。

### 62.3 本轮新增的 MAPI 静默陷阱（都是"返回 201 但语义不同"）

1. **`/db/UNIT FORCE=TONF` 时 `ELAST` 也必须用 TONF/m²**。只换算力不换算 E，
   刚度放大 `9806.65` 倍、位移小同样倍数。阶段 1 早期读数 `−8.09e-07` 乘以
   `9806.65` 正好是 `−7.9365e-03`，就是这条的指纹。
2. **`/db/CNLD` 的 key 是节点号**。写在固定端 key 上，荷载被支座直接吃掉，
   位移 0、反力恰好 1e5，看着"完全合理"。
3. **`/db/PTNS` 的 key 是单元号**。写在 BEAM 单元上被静默丢弃，索从没张拉过。
4. **`/db/CONS` 的 key 是节点号、且记录必须连号**；约束串是 7 位
   `0111111`（第 1 位占位，后 6 位 = 6 DOF）；`ITEMS.ID` 是无效字段（改成
   1/2/3 结果完全一样）。所以"约束节点 1 和 3"这种跳号组合在 MAPI 里**无法
   表达**，只能重编号。
5. **`ACT_BNGR` 的 `POS="ORIGINAL"` 只作用于该阶段已存在的节点**。塔锚节点
   要到 CS2 才激活，它在 CS1 拿不到约束，表现为索把塔锚自由下拉
   `23.077 mm`（正好 `T/(EA/L)`）、索力归零——结果自洽，所以极难察觉。
   解法是拆成两个边界组，各自在自己的阶段激活。
6. **结果表工况名后缀区分 `(ST)` / `(CS)`**。`<LC>(ST)` 是"最终模型在该工况
   下的解"而非阶段快照：带索模型里 `P1(ST)` 给 `−1.2887e-03`，正好等于梁与
   索串联刚度 `k_beam+EA/H` 的解析解，会被误读为"阶段 1 位移"。
7. **`/doc/saveas` 是绕开「另存为」模态框的唯一干净途径**。文档没有磁盘路径
   时 `/doc/anal` 必先弹该框，模态框一压，云端 client 整个冻死（历史三次挂死
   都是这个机理）。`/doc/saveas` 0.5 s 落盘、无框。
8. **`TRUSSFORCE` 列名是 `Force-I` / `Force-J`**，不是 `Force`。
9. **`TENSTR` 的 `NON_LEN` 是 Lu（绝对长度，m）不是比值**；传 `0.9777` 会被
   判越界（`Lu/L ∈ [0.5,1.5]`）并静默改回 `1.0`（即 Lu=L、无初始张力）。
10. **`/db/MATL` 用 POST 改已存在的键会报 `Key Already Exist`**，必须用 PUT。

### 62.4 通道与实例

- 团队工具进程无法提权、也看不到用户桌面：`Start-Process -Verb RunAs` 静默
  返回 exit 0 且不创建进程；普通启动的实例只出现在工具自己的不可交互桌面上
  （python 枚举到 0 个 CVLw 顶层窗口），约 30 s 自行退出。**GUI 侧操作必须由
  用户完成**（启动 + 「工具 → API 设置 → 连接」）。
- 中断超过 240 s 的 `/doc/anal` 之后，分析器会进入 `Analysis is not allowed`
  状态，`/doc/save`、`/doc/close+open` 都解不开，只能重启 Midas 复位。
- 本轮把 `D:\Program Files\DgnPlugIn` 的 `_restore.mcb` 写权限问题作为独立
  议题留在 §61，未在本轮改动安装目录 ACL。

**边界**：阶段 1 结论可直接引用（有脚本、有 JSON、偏差 1.3e-8）；阶段 2 只登记
未闭环与证据链，**不宣称 FEM≡Midas**。不改 FEM-Eigen 内核、不写新 `.dat`
语法、不改任何既有算例与冻结基线，不升 Y/P/N。

---

## 63. 阶段 2 闭环：TRUSS + 温度初应变等价 L0（Midas 本体三方对拍成立）

§62 把阶段 2 判为"未闭环"，三条路全堵。本轮换一条等效表达，三条阻塞同时消失，
并拿到 Midas 本体的阶段 2 数值。

### 63.1 为什么换路

`TENSTR`（CABLE）只差一个"**单元级**重量密度"字段名（材料级 `DEN/MASS/bMASS_DENS`
全部填好仍报 `HAVE NO WEIGHT DENSITY`），而该字段在自重工况不激活时**对物理结果
没有任何影响**。所以改用等效初应变：

```
TRUSS 单元 + 温度荷载 ΔT ，使  ε₀ = α·ΔT = L0/L − 1
```

初应变与"无应力索长短于现长得出的张力"是同一个物理量（`N = EA(ε − ε₀)`），
而 TRUSS 没有重量密度这一强制字段。另外只建**一个**施工阶段（CS1 激活全部），
于是 `P2(ST)` 就是全模型静力解本身，**不需要阶段快照**——§62 的
"`.CS` 结果文件不生成"与"`PTNS` 净张力只到 2.44e5"两条阻塞一并绕过。

脚本：`cases/midas_static_pretension.py`（一次跑 A/B 两个变体），结果 JSON：
`out/midas_static_pretension.json`。

### 63.2 三方对拍（阶段 2 / 成桥态）

| 来源 | 端部 UZ (m) | 索力 T (N) | 相对解析 |
|---|---|---|---|
| 解析（L0 参考，闭式） | `+1.111111111111e-01` | `1.500000000e+06` | — |
| FEM `stage_nl` | `+1.111000000000e-01` | `1.499980000e+06` | `−1.0e-04` / `−1.3e-05` |
| **Midas 本体（变体 B）** | **`+1.111111111305e-01`** | **`1.500000001e+06`** | **`+1.7e-09` / `+8.0e-10`** |
| Midas 本体（变体 A，同 L0 直接换算） | `+1.106804608407e-01` | `1.494573805e+06` | `−3.88e-03` / `−3.62e-03` |

反力自洽性：节点 1 `FZ = −1.400000002e+06 N = −(T − P)`（自重不激活）。

FEM `stage_nl` 那 `−1.0e-04` 正是它自己的张拉迭代容差（`tensionTol=1e-4`），
不是新增误差。

### 63.3 A/B 的 0.36% 是**应变参考系之差**，不是数值误差

两个变体的物理输入是同一个 `L0 = 5.866326096 m`（`L0/L = 0.977721016`），
差别只在应变算在哪个长度上：

```
FEM stage_nl  : T = EA (Lf − L0) / L0                —— 参考无应力索长
Midas 线性温度 : T = EA [(Lf − L) / L  − αΔT]         —— 参考原始长度 L
```

索内应变已达 **2.2%**，两式不可互换。于是：

- **变体 A**：`ΔT = (L0/L − 1)/α = −1856.5820 °C`，即把 FEM 的物理输入原样喂进
  Midas。Midas 给出 `1.494574e6 N`。而按 Midas 自身参考系闭式**先验预测**为
  `1.494556e6 N`，实测/预测相对差 **1.2e-5**——这 0.36% 是被代数式预测出来的，
  不是拟合出来的。
- **变体 B**：按 Midas 自身参考系把 ΔT 标定到同一平衡态
  （`ΔT = −1863.7227 °C`，与 A 差 **7.141 °C**）。Midas 随即复现解析解到
  **1.7e-9**（位移）与 **8e-10**（索力），说明模型接线、`EA`、`k_beam`、
  荷载施加、约束位置全部正确，残余偏差为零。

**结论口径**：Midas 本体在"同一平衡态"下与解析解机器精度一致；把它当作
"输入 L0 的索"来用会产生 −0.36% 的系统差，该差可完整解释、可先验预测，属
**建模约定差异**。FEM `stage_nl` 与解析解差 1.0e-4，等于其迭代容差。

### 63.4 本轮新增的 MAPI 事实

11. **`/db/ETMP` 的 key 是单元号**，字段为 `ITEMS[{ID, LCNAME, GROUP_NAME, TEMP}]`；
    校验顺序是"先字段后键"（错字段报 `Wrong Field`，字段合法但键非法报
    `Wrong Key`），可用这个顺序反推 schema。
12. **`TENSTR`（索）单元不接受温度荷载**（`key=索单元号` 报 `Wrong Key`），
    换 `TRUSS` 后同键同字段直接 `201`。这是"索 → 桁架 + 初应变"可行的直接依据。
13. **温度荷载会让 `TRUSSFORCE` 正常出 `Force-I`**，无需非线性开关；单一 CS1
    阶段下 `P2(ST)` 即全模型静力解（再一次印证 §62 的 "(ST) 不是阶段快照"）。

**边界**：阶段 1 见 §62（偏差 1.3e-8），阶段 2 见 §63.2（变体 B 残差 1.7e-9），
两者均**可引用**。但 Midas 侧阶段 2 用的是"等效初应变"而非原生 `NON_LEN` 索，
口径差异已在 §63.3 定量给出，**故仍不宣称 FEM≡Midas**。不改 FEM-Eigen 内核、
不写新 `.dat` 语法、不改任何既有算例与冻结基线，不升 Y/P/N。



## §64 Midas 阶段累计位移表：调用契约打全后判定"不可读"，并给出可验证的叠加替代口径（2026-12-08）

§62 把"阶段结果读不到"记成**工况名写错**（`CS1(CS)/CS2(CS)` 恒 0 行）。本轮按
Midas 官方 JSON 手册把阶段结果表的**完整契约**打全，并在一个合法两阶段模型上
做判定性探针，结论改写为：**不是参数问题，是结果集里没有 CS 这一族数据。**
同时给出一条可数值自证的替代口径。脚本 `cases/midas_stage_cs_probe.py`，
证据 `out/midas_stage_cs_probe.json`。

### 64.1 阶段结果表的正确调用契约（官方 schema，此前完全没打全）

| 要素 | 正确写法 | §62 当时的写法 |
|---|---|---|
| 工况名 | `LOAD_CASE_NAMES = ["Summation(CS)"]`（阶段结果"序列名"） | `CS1(CS)` / `CS2(CS)`（把阶段名当工况名） |
| 阶段步 | `STAGE_STEP = ["CS1:001(first)","CS1:001(last)",…]`，格式 `<阶段名>:<3 位步号>(first\|last)` | `["CS1"]` / `["1"]` |
| 开关 | `OPT_CS: true` + `STAGE_STEP` 同时给 | 同上 |
| 位移口径 | `DISP_OPT ∈ {Accumulative, Current, Real}` | 未给 |
| 分量 | `COMPONENTS` 必须含 `Stage`/`Step` 两列 | 只给 `Node/DX/DY/DZ` |

另追加两条 schema 级事实（本次实测）：
14. `OPT_CS` **必须是布尔**；传字符串 `"true"` 直接报
    `MIDAS CIVIL NX second query is wrong`（这是"字段类型错"的专属报错，
    与"非法字段/非法表类型"报 `there was an error creating utbl` 区分得开）。
15. `STAGE_STEP` 的元素格式错误**不会报错**，只会静默返回 0 行——所以
    "0 行"永远不能反推"结果不存在"，必须配合下文的对照实验。

### 64.2 判定性证据

模型：两阶段悬臂，节点 1(0,0,0) 固定 → 2(5,0,0) → 3(10,0,0)，BEAM，
`EI=4.2e9`、`P=1e5 N`；CS1 生单元 1 并加荷载 L1@node2，CS2 生单元 2 并加 L2@node3。
两处"保存阶段结果"开关**都打开并回读为真**：

* `STAG.bSV_RSLT = true`、`STAG.bSV_STEP = true`（两个阶段各一份）；
* `STCT.bSAVE_OCS = true`（GET `/db/STCT` 回读 `bSAVE_OCS=True`，
  `bLAST_FINAL=True`，`iNLA_TYPE=0` 线性）。

分析日志确认**两阶段两步骤都真跑了**：
`CONSTRUCTION STEP NO 1/2 (STAGE 1, STEP 1)`、`2/2 (STAGE 2, STEP 1)`。

结果：

1. **60 组全空**。3 种表类型（`DISPLACEMENTG` / `REACTIONG` / `BEAMFORCE`）
   × 5 种工况名（`Summation(CS)` / `Dead Load(CS)` / `CS1(CS)` / `CS1` / `Summation`）
   × 4 种阶段步写法（4 步全给 / 只给 last / 不给后缀 / `all`）
   = 60 组，**非空 0 组**，返回体一律 `{"message": ""}`。
2. **对照成立**：同一通道、同一参数风格下，静态表 `L1(ST)`/`L2(ST)`
   立即出行（3 节点 × 2 工况），说明请求体、单位、key 都对，**唯独 CS 一族没有数据**。
3. **`*.CS` 结果文件从不生成**：分析目录只有 `stage_cs_probe.CA1/.CA6/.OUT/.mcb`
   （`bSAVE_OCS` 打开前后 `CA6` 体积从 79,560 变 14,620 字节，说明该开关
   *确实改了输出*，但改的不是可读的 CS 结果集）。

**判定**：MAPI 通道**读不到**施工阶段累计位移表。这不是"再换几个参数"的问题，
任何依赖该表的对拍（含 §62 设想的"用 CS 快照逐阶段对拍"）都应直接放弃。
**边界**：本判定只针对 MAPI 通道；本机 GUI（结果 → 施工阶段）是否可见未验证，
需 GUI 在场时人工确认一次，在此之前不宣称"Midas 阶段结果不可读"。

### 64.3 替代口径：线性分阶段累计位移 = 已激活荷载在最终模型上的叠加

线性分阶段分析（无徐变/收缩、无松弛迭代、小位移、单元"无应力生成"）满足
**顺序无关**：最终态就是"全部单元 + 全部荷载"的一次静力解，故

    U_cum(k) = Σ_{lc ∈ 阶段 ≤ k} U_{(ST), lc}

右端全部来自**可读**的静态表。用同一模型验证（闭式解取向下为负）：

| 量 | Midas 叠加值 | 闭式解 | 相对偏差 |
|---|---|---|---|
| CS1 累计 node2 | `−9.920634794160e-04` | `−9.920634920635e-04` | `−1.27e-08` |
| CS2 累计 node2 | `−3.472222177956e-03` | `−3.472222222222e-03` | `−1.27e-08` |
| CS2 累计 node3 | `−1.041666653387e-02` | `−1.041666666667e-02` | `−1.27e-08` |

三个量偏差**同为** `1.27e-08`，来源单一且已知：`ELAST` 以 TONF/m² 写入时按
3 位小数取整（`21414040.473` vs 精确 `2.1e11/9806.65`），属输入量化，不是解法误差。
分项校验也成立：`L1(ST)` 的 node2 `−9.920634794160e-04 = Pa³/(3EI)`、
node3 `−2.480158698540e-03 = Pa²(3L−a)/(6EI)`；
`L2(ST)` 的 node2 `−2.480158698540e-03`、node3 `−7.936507835328e-03 = PL³/(3EI)`。

**该口径的适用边界（必须与数值一起引用）**：
* 成立：线性、单元无应力生成、无时间依存效应、小位移；
* 不成立：徐变/收缩、索松弛迭代与目标索力迭代、几何非线性分阶段
  （`stage_nl` 那类）、合龙/加载龄期差、`bITD`/`bCAMBER`/`bLFFC` 等初值类选项；
* 对 CB3D13/23/28 这类**线性施工阶段**算例，方法上可用叠加口径产出 Midas 侧
  逐阶段数值；但**前提是先把对应 Midas 模型建出来**——本轮没有建，故
  CB3D13/23/28 的 Midas 侧证据仍是 0，状态不变。

### 64.4 对"差距盘点"的影响

§62 的 17 项（D 类 10 + C 类悬索/组合 6 + B 类 1）里，Midas 逐值对拍仍是
`0/17`，本轮**没有**增加任何一项——只是把"读表"这条路的可行性从"未验证"
改成"已证伪"，并把线性分阶段的可审计替代口径建立起来（精度 1.3e-8）。
`stage_nl` 那类非线性分阶段，Midas 侧证据链依旧缺失，差距仍按 §62 的三分法
（能力/证据/口径）记账。

**边界**：不改 FEM-Eigen 内核、不写新 `.dat` 语法、不改既有算例与冻结基线，
不升 Y/P/N；不宣称 FEM≡Midas。

## §65 GUI 侧复核：结果页同样看不到施工阶段位移 → 不是"通道限制"，是"结果集缺失"（2026-12-08）

§64 把"阶段表读不到"判为 **MAPI 通道不可用**，并把"GUI 结果页是否可见"列为未验证。
本轮把 GUI 打开、载入同一份 `stage_cs_probe.mcb`，把结果页逐层点到底，**修正**该表述。

### 65.1 现场

* 启动：`D:/Program Files\CVLw.exe "out\midas_live\stage_cs_probe.mcb"`，
  窗口 `MIDAS CIVIL NX 2026 - [stage_cs_probe]`，模型（两段悬臂 + 两阶段）正常显示。
* 该文档正是 §64 建的那份：`STAG` 两阶段（CS1/CS2）、`STCT.bSAVE_OCS=true`、
  `bSV_RSLT/bSV_STEP=true`，分析日志有两阶段两步骤。

### 65.2 三处探测点，全部为空

| 探测点（GUI 路径） | 看到的 |
|---|---|
| 结果 → 结果表格 → **位移（整体）** 的"荷载工况"清单 | 只有 `L1(ST)`、`L2(ST)`，**没有任何 `Summation(CS)` / `CS1(CS)` / 阶段-步骤项** |
| 结果 → 结果表格 → **施工阶段** 的子菜单 | 只有 `任一阶段单元特性值`、`最终阶段梁截面特性值`（阶段相关**截面特性**），**没有阶段位移表** |
| 结果 → 施工阶段/非线性 → **阶段/步骤图表** | Command 面板出现 `正在读取位移结果 - 施工阶段分析`、`正在读取梁单元分析结果 - 施工阶段分析`，随后生成的结果页为空表（`结果-[最终阶段截面特性值]`，0 行） |

（截图证据：`out/gui_s7.png`（结果表格全清单）、`out/gui_sub.png`（施工阶段子菜单）、
`out/gui_s11.png`（空结果页）、`out/gui_s5.png`（位移表只有 L1/L2）。）

### 65.3 结论

1. **不是 MAPI 的读取能力限制**。GUI 是产品自带的结果浏览器，在同一份结果上
   同样拿不到 CS 数据；两个前端表现一致 ⇒ 问题在**结果集本身**。
2. 产品**有**这个功能位：结果功能区有"阶段/步骤图表"、`STCT` 有"保存当前阶段输出"
   (`bSAVE_OCS`)、阶段表 schema 也存在（§64.1）。功能位齐全但结果为空 ⇒
   属"**分析没有产出/没有落盘阶段结果**"，而不是"读不出来"。
3. §64 的判定需要收敛为：**MAPI 与 GUI 均读不到，因这次分析的 CS 结果集缺失**；
   §64 的"通道判定"在结论上仍成立（此路不通），但归因从"通道"改为"结果集"。

### 65.4 仍未验证的一点（需一次人工点击）

**GUI 手工触发一次分析，是否会产出 CS 结果集**——未验证。本轮在该 GUI 内点击
"分析 → 运行分析"多次无响应（`stage_cs_probe.OUT/.CA1/.CA6` 的时间戳始终停在
18:24:45，未被重写；按钮疑似在"结果"上下文下被禁用）。因此无法排除
"API 触发方式不产出阶段结果"这一可能。

判别方法（一次点击即可定性）：

* 在已打开的 GUI 里点 **分析 → 运行分析**（前处理上下文，非"结果"页）；
* 跑完后看 **结果 → 结果表格 → 位移** 的"荷载工况"清单：
  * 若出现 `Summation(CS)` / `CS1(CS)` 之类 ⇒ **通道/触发方式限制**，
    §64 的叠加口径可作为交叉校验继续用；
  * 若仍只有 `L1(ST)/L2(ST)` ⇒ **产品/设置限制**（该版本线性独立阶段不落盘
    逐阶段结果），Midas 侧阶段证据链只能在 GUI 交互式查看或改用其他输出选项，
    对拍口径继续以 §64 的叠加法为准。

**边界**：本节只记录现象与归因，不改 FEM-Eigen 内核、不写新 `.dat`、不改既有算例
与冻结基线，不升 Y/P/N；CB3D13/23/28 的 Midas 侧证据仍为 0。

## 66. 外部第三方 MCT 导入：五类真实写法差异 + 竖向构件轴系约定差（2026-12-09，LIVE）

§1~§65 的 Midas 证据都是用**本程序自己导出的** `.mct` 回读、或在云端 API 上从零
搭同一个模型。这两条都不能暴露"别人写的文件"长什么样。本章换了个题目：
**从 GitHub 收集 9 个真实第三方 `.mct`，直接喂给导入器**，结果旧版一个都进不来。

### 66.1 收集口径

`raw.githubusercontent.com` 在本机被 SSL 拦截（`curl` exit 35），改走
`api.github.com/repos/.../contents/...` 取 base64 后解码。落盘在
`out/midas_ext/`（已在 `.gitignore`，**不进仓库**）：

| 文件 | 来源 | 规模与特征 |
| --- | --- | --- |
| `t_beam_30m.mct` | `shi-zhong111/midas-mct-wizard` | 85 节点/100 单元装配式 T 梁，`*SECT-PSCVALUE` + 钢束 + 多工况 `BEAMLOAD` |
| `cfst_2span_A/B.mct` | 同上 | 61 节点/60 单元 CFST 两跨 |
| `t_composite.mct` | 同上 | 21 节点/20 单元组合 T 梁 |
| `frame_a/b.mct` | 同上 | 5 节点/4 单元平面刚架（最小、最干净） |
| `beam_bridge.mct` | 同上 | 2 节点单梁 |
| `g11zero.mct` | `11Zero/Midas-Civil` | 33 节点梁格，JTG04 C50 + 库截面 + 刚性连接 + 自重 + 移动荷载 |
| `suspension_demo.mct` | `justin121710/midas-curve-gen` | 108 KB 悬索桥，**无 MATERIAL/SECTION 段** |

### 66.2 五类真实写法差异（旧版全部踩中，且都是"打开不报错"）

| # | 第三方写法 | 旧版行为 | 后果 |
| --- | --- | --- | --- |
| 1 | 规范库材料 `CONC, JTG04(RC), C50`（**不给 ELAST**） | 跳过材料 | 全部单元失效 → 0 个可用单元 |
| 2 | 库截面 `DBUSER` + `SHAPE=SB` | 报"本程序不查库" | 整例拒绝 |
| 3 | `*SECT-PSCVALUE` **显式给 A/Asy/Asz/Ixx/Iyy/Izz** | 整段丢弃 | 实际上**无需查库**，白丢 |
| 4 | `*CONSTRAINT` 首字段是**多节点列表**（`1 18 35 52 69`） | `int()` 失败后**静默丢弃全部约束** | 模型变机构 → "矩阵奇异" |
| 5 | `*STRUCTYPE` 有新旧两版字段位置 | 按 `f[2]` 取，把 `iSMAS=1` 当重力 | 密度放大 9.8 倍，**不报错** |

修完后导入通过率 **0/9 → 8/9**；`suspension_demo.mct` 缺 MATERIAL/SECTION 段
（几何生成器产物，不是合法可解模型），属文件本身不完整，不计入失败。

8 个可解模型的 FEM 最大位移（`solver_3d.solve(kind="grillage3d")`）：
`t_composite 2.1231e-02`、`cfst_A 1.0820e-03`、`cfst_B 9.3768e-04`、
`t_beam_30m 1.7278e-02`、`frame_a 2.5895e-01`、`frame_b 3.3373e-03`、
`g11zero 3.0413e-01`；`beam_bridge.mct` 原始文件只约束平动（本身是机构），
按设计不进对拍。

### 66.3 内核双重死结与前处理折算

导入进来的分布荷载（`*BEAMLOAD` 折算成的 `*ELEMENT_LOAD`、`*SELFWEIGHT`）在
FEM-Eigen 3D 内核里**两条路都堵死**：

* 非阶段静力装配里 `elementEquivalentLoad3D()` 会算一致节点荷载，但
  `example_3d_grillage` 的摘要唯一出口是 `stage displacement envelope`，
  **没有 `*STAGE` 就整段为 0 且不报错**（实测两节点悬臂带 UDL、带 GRAVITY，
  位移一律 0）；
* 阶段求解器在 `readModel3D` 就硬拒 `*ELEMENT_LOAD` / `*GRAVITY` / `*SELFWEIGHT`
  （`fem_3d.hpp:4093`）。

因此在**前处理**把分布荷载折算成等效节点力挂进 `Stage3D.loads`
（`mct_load_transfer.py`），公式与内核 `distributedLoadEquivalent3D` 逐行同式、
局部轴与 `beam3DTransformation` 同源。闭式解守卫
`cases/verify_mct_load_transfer.py` **23/23**：

* 局部轴三分支（沿 X / Y / Z）逐位对照；
* 合力 `L(q₁+q₂)/2`、对固定端合力矩 `L²(q₁+2q₂)/6`（注意内核 θy 与物理弯矩
  **反号**，判据写成 `−want_m`）；轴向 `L/6(2q₁+q₂)`、`L/6(q₁+2q₂)`；
* 四条闭式挠度：`qL⁴/8EI`（均布竖向）、`q₁L⁴/8EI + 11(q₂−q₁)L⁴/120EI`（梯形）、
  `qL²/2EA`（轴向）、`qL⁴/8EI`（侧向用 IZ）；自重 `ρAg` 折算与挠度。

> 踩坑记录：梯形闭式解第一版写成 `(q₂−q₁)L⁴/30EI`（等价于把积分臂长从自由端
> 算起）。均布对两个式子同值，所以**均布能过、梯形差 37%**，一度误判成折算层
> 写错。最后用"16 段分段均布网格"仲裁——细分收敛值与单单元梯形完全一致
> （−2.370370e-03），才定案是闭式解错。判据的价值就在这里。

**2026-12-22 第 96 批后续更新（上述 §66.3 保留为当时实测快照）**：FEM-Eigen
`solveModel3DStages()` 已在 `m.stages.empty()` 时回退静态 `solveModel3D()` 并把结果包装为
单阶段 `StageResult3D`，`example_3d_grillage` 与 BridgeStudio `solver_3d.solve()` 因此能对
无 `*STAGE` 模型消费顶层 `*CLOAD` / `*ELEMENT_LOAD` / `*GRAVITY` / `*SELF_WEIGHT` /
温度并输出成桥位移、六分量杆端力、阶段/梁包络和活载；与等价 `*STAGE_*` 模型对拍
`beam_diff=0`、`disp_diff=0`。新增守卫 `cases/verify_nonstage_static_3d.py` 本机 **7/7** /
无内核 **2/2**。含 `*STAGE` 模型混用顶层分布/重力/自重仍在 BridgeStudio `LOAD3D_STAGE_REJECT`
预检和内核 `readModel3D()` 显式拒绝；`mct_load_transfer.py` 仍作为阶段模型与 Midas 导入的
折算通道保留。此处“无阶段摘要整段为 0”的缺口已闭环，§66.3 的公式与历史踩坑记录保留。

### 66.4 竖向构件的轴系约定差（本轮最重要的功能差异）

沿全局 Z 的梁是局部轴定义的**退化情形**，两个程序各自选了一套：

| | 局部 y | 局部 z | 全局 X 位移用哪根抗弯 | 全局 Y 位移用哪根抗弯 |
| --- | --- | --- | --- | --- |
| FEM（`beam3DTransformation`） | +全局 X | +全局 Y | `IZ` | `IY` |
| Midas（`ANGLE=0`，实测） | −全局 Y | +全局 X | `Iyy` | `Izz` |

即两者相差**绕杆轴 −90°**。实测（`cases/_probe_sb_axis.py`，同截面 0.8×0.3、
L=5 m、端部 1e5 N，闭式 `PL³/3EI`：`EIY→1.0016e-02`、`EIZ→7.1225e-02`）：

| 工况 | Midas | FEM | 比值 |
| --- | --- | --- | --- |
| 竖向悬臂 + 全局 X 力 | 1.001603e-02 | 7.122510e-02 | 7.111 |
| 竖向悬臂 + 全局 Y 力 | 7.122507e-02 | 1.001600e-02 | 1/7.111 |

严格互补，且**两侧各自都与闭式解对得上**——是约定差，不是算错。同批探针还
钉死了另外两件事：`SB` 的参数顺序是 `(H, B)`（水平悬臂写 `[h,b]` 才与 FEM 同值，
写 `[b,h]` 差 0.86）；方截面（Iy≡Iz）两侧到 1e-6 一致，说明几何/约束/单位/E
口径本来就没问题。

处置：默认**只报不改**（`mct_io._axis_convention_warning`，量化到"最多差
IY/IZ 倍"），`read_mct(..., align_vertical_axes=True)` 才复制一份互换 IY/IZ 的
实常数并新建对应单元类型（水平单元仍用原实常数，不污染原截面）。

### 66.5 `frame_a.mct` 逐值对拍

`cases/midas_verify_external_mct.py` 双路重建：FEM 侧解析同一份文件，Midas 侧
用云端 API 逐条写 `MATL/SECT/NODE/ELEM/GRUP/BNGR/CONS/CNLD/STAG` 再 `saveas`。
Midas 侧用**文件原始的 `SB(H,B)`**、FEM 侧用对齐后的实常数。

| 节点 | Midas DX (m) | FEM DX (m) | 相对偏差 |
| --- | --- | --- | --- |
| 2 | −4.983351974e-02 | −4.98335e-02 | 4.0e-7 |
| 3 | −4.996172487e-02 | −4.99617e-02 | 5.0e-7 |
| 4 | −1.657745463e-01 | −1.65775e-01 | 2.7e-6 |
| 5 | −1.034165687e-01 | −1.03417e-01 | 4.2e-6 |

未做轴系对齐时同一模型最差相对偏差 **3.6e-01~4.0e-01**——0.6/0.64 的比值就是
`IY/IZ` 在竖柱与横梁上被交换使用的直接后果。

**判据取 1e-5 而不是 1e-6**：内核摘要与 Midas 结果表**都只给 6~7 位有效数字**，
上表 2.7e-6/4.2e-6 全部落在末位舍入里（FEM 端值就是 `−1.657750e-01` 这个
6 位有效数字）。比这更紧的容差测的是输出位数，不是物理。

### 66.6 Midas API 侧新增的五个静默陷阱

本轮为搭对拍通道而实测到的（都不是本程序的问题，但都会伪造"通过"）：

1. `/db/UNIT` 写入返 201 但**不生效**（回读仍是 TONF/m）→ 只能按 TONF 口径换算；
2. `/doc/new` 之后必须先 `/doc/saveas`，否则 `/doc/anal` 报"边界条件没有定义"；
3. `CONSTRAINT` 串**必须 7 位**，前 6 位左对齐 DX,DY,DZ,RX,RY,RZ，**第 7 位才是
   补位**。把 `0` 补在**开头**会把 DX 的约束挤掉 → 位移发散到 1e11~1e12 且不报错。
   探针 `cases/_probe_cons_str.py`：`111111`（6 位）整条被丢弃、`0111111` 根部
   DX=9.807e11、`1111111`/`1111110` 根部 DX=0 且端部等于 `PL/EA`（比值 1.0000）；
4. `/db/MATL` **不接受**规范库材料（只给标号报"弹性模量输入有错误"）；
   `FORCE=TONF` 时 `ELAST` 也必须按 TONF/m² 换算；
5. 一个会话连续 `/doc/new`+`/doc/anal` 到第 6~7 个文档后，`/post/table` 一律报
   `no analysis result`（`.OUT`/`.CA1` 照写）。解法：**只建一个文档**，每个算例前
   `DELETE /db/*` 清表重建（实测 DELETE 可用，空模型分析报"没有输入荷载"）。

另：`/db/BMLD`（梁单元荷载）的 JSON 字段在**所有**已知组合下都返 `Wrong Field`，
官方 Python 文档只给对象属性名、不给 payload，schema 无法确认 → 对拍改走等效
节点力 `/db/CNLD`，并在脚本 `boundary` 字段写明不主张"两者等价"。

### 66.7 边界

* 本章**不改** FEM-Eigen 内核、不写新 `.dat` 语法、不动既有算例与冻结基线、
  不升 `能力边界矩阵.md` 的 Y/P/N，也**不并入** §10/§11 的 Midas PASS 计数；
* "8/9 可导入"是**能读能解**，不等于这 8 个模型的位移都已与 Midas 逐值对拍——
  目前只有 `frame_a` 完成了逐值对拍（§66.5）；其余模型是"能求解"，不是"已验证"；
* 轴系对齐模式使矩形截面的 H/B 在 FEM 里换了方向：**位移与杆端力可对拍，
  应力方向不可**；
* `frame_a` 对拍依赖 Midas 云端会话可用。本轮收尾时云端引擎卡死
  （`/db/UNIT` 读超时、连健康检查都挂起，疑似 Midas Civil 窗口停在弹窗/分析状态），
  因此 §66.5 的数值来自卡死前那次成功运行，**脚本的 JSON 落盘需在会话恢复后
  重跑一次复核**。

## 67. 立面约定差（XY vs XZ）与 3D 内核的 Z-up 硬编码（2026-12-10，LIVE）

§66 是在「Midas 文件 → 本程序」这一个方向上找差异。这一章来自一个提问点出的
另一条线：**本程序自己内部就有两套立面**，而 Midas 只认其中一套。

### 67.1 两套立面并存（不是笔误，各有依据）

| 通道 | 立面 | 竖轴 | 重力 | 依据 |
| --- | --- | --- | --- | --- |
| 2D 桥型族（`BridgeSpec` → APDL / FEM-Eigen 2D） | **XY** | **Y** | **−Y** | `ansys_bridge.py` 模块头：「`SFBEAM` 正 q 产生全局 −Y」；自由度 `UX/UY/ROTZ` |
| 3D 通道（`ModelSpec3D` / `mct_io`） | XZ | Z | −Z | `model_spec_3d.py:17`「z：竖向（向上为正）」 |
| Midas Civil | XZ | Z | −Z | —— |

所以 **2D 桥型族与 Midas 差一个绕全局 X 轴 −90° 的旋转**：`(x,y,z) → (x, z, −y)`。
同一座桥，2D 通道里「桥面高 8 m」是 `y=8`，Midas 里是 `z=8`。直接互换而不做变换，
得到的是一张**躺倒的桥**：跨径仍在 X 向，桥面立到 Y 向、竖向荷载变成横向荷载。
这类错误在位移云图上看不出来（都是一个"东西"在变形），只能靠对照暴露。

原来 2D 桥型族**根本没有 `.mct` 出口**（只走 ANSYS APDL），所以这条差异一直没
被撞上。一旦要做「2D 桥型 ↔ Midas」的对照，它就是第一道坎。

### 67.2 `plane_convention.py`（新增，纯前处理）

```python
from plane_convention import detect_plane, rotate_to_plane, warn_if_not_xz
detect_plane(model)                       # 'XZ' / 'XY' / 'MIXED'
m2, notes = rotate_to_plane(model, to="XY")
```

变换范围与**刻意不动**的部分：

| 对象 | 处理 |
| --- | --- |
| 节点坐标 | `p' = R p` |
| 节点荷载（平动 + 转动） | 同一节点的 3 个平动 / 3 个转动分量**成组**乘 `R`（单独一个自由度变换后的值依赖同组另两个分量） |
| 约束 | 自由度按 `R` 的 ±1 模式跟随；旋转后不再连续的闭区间自动拆成多条 |
| 全局向单元分布荷载 | `GX→GX`、`GZ→GY`（值不变）、`GY→GZ`（**符号取负**） |
| 重力加速度 | 按 `R` 变换 |
| **截面实常数** | **不动**。这是刚体旋转（`det R = +1`），`A/Iyy/Izz/J` 在随体坐标系里不变 |
| **局部向**（`LX/LY/LZ`）单元荷载 | **显式拒绝**并留话：局部轴由全局 z 投影决定，旋转后"局部 LY"对应的物理方向会变 |

> 特别记一笔：**不要在这里"顺手把 IY/IZ 互换"**。那是另一件事（§66.4 的退化
> 情形局部轴差），两者会互相污染。刚体旋转与"两程序对同一退化分支取不同参考"
> 是两个独立问题，混在一起就再也说不清哪个错了。

守卫 `cases/verify_plane_convention.py` **35/35**，其中最强的一条是「同一根悬臂
在两种立面上的顶端位移分量必须满足 `u' = R u`」——用**矩形截面（IY≠IZ）**，
所以只要旋转后内核换用了另一根惯矩，这条立刻挂。

### 67.3 3D 内核把 Z 当竖向是**硬编码**的（本轮最重要的新边界）

守卫第 [6] 组本来想验「旋转前后物理不变」，结果**差 `IY/IZ` 倍**（0.3×0.4 截面
实测 2.250000）。查下来不是变换错了，是内核本身：

`beam3DTransformation` 的参考向量硬编码 `ez=(0,0,1)`（沿 Z 时退化成 `(0,1,0)`），
所以**"局部 z"永远贴着全局 Z**。在 Y-up 模型里，竖向（Y 向）荷载落到**局部 y**、
改用 `IZ` 抗弯 —— 矩形截面竖向挠度整体差 `IY/IZ` 倍，**静默无报错**。

因此：

* `rotate_to_plane(..., to='XY')` 的产物**只给 2D 桥型族 / 2D 内核**用，
  或拿去与 2D 结果对照；**不要**转完再喂 `solver_3d`；
* `warn_if_not_xz(model)` 给"要送进 `solver_3d`"的调用方做入口检查：
  XY 立面返回一句说清后果的告警，XZ / MIXED 返回 `None`。

这条与 §66.4 是同一条根的子问题：**内核的局部轴完全由"全局 z"这个参考决定**，
既导致了竖向构件的 −90° 约定差，也导致了 Y-up 模型用错惯矩。根治都需要内核
支持单元 beta 角（属内核级特性，本轮未做）。

### 67.4 第二个模型对拍：`g11zero.mct` 暴露的两个新坑

`g11zero`（33 节点 / 52 单元梁格，`JTG04(RC) C50` 库材料 + 两个 `SB` 截面 + 自重）
是比 `frame_a` 大一个量级的真实模型，适合做第二个对拍对象。跑出两个坑：

1. **`/db/CNLD` 同节点多条 ITEMS → 逐条静默失败。** 旧写法"每个自由度一条 ITEMS、
   其余 5 个分量填空零"，`frame_a`（每节点 1~2 个分量）侥幸能过，`g11zero`
   （99 个分量 / 33 节点）**失败 29/33 条** → Midas 侧零荷载、位移全 0，
   而判据只报「相对偏差 1.0」，看起来像两侧算错。改为**按节点合并成一条 ITEMS、
   6 分量齐全**即可。
2. **数值截面在 API 侧完全不可写。** 想把 T 梁的 `A/Iyy/Izz` 直接灌进去，
   `SECTTYPE` 取 `VALUE`/`VAL`/`USER`、`SHAPE` 取 `VALUE`/`VAL`/`NONE`、
   `vSIZE` 给 6 位或 10 位 —— 全部失败（「截面形状错误或程序不支持」/ `Wrong Field`）。
   矩形走 `DBUSER + SHAPE=SB` 可以；非矩形（T / CFST / 组合）只能改走 `.mct` 文本
   导入，因此 `t_composite` / `t_beam_30m` / `cfst_*` 这几类模型**只能验到"能求解"**。

另一个模型侧的限制：`g11zero` 有 `*RIGIDLINK`（节点 6 主、其余 32 节点从属，
DOF 串 `110001`），本程序未支持刚性连接 → 两侧模型不等价，**不进入对拍**。
因此 `g11zero` 的逐值对拍**尚未成立**，登记为待办。

### 67.5 前处理告警正确性：`*BEAMLOAD` 曾被误报"未识别"

`_BENIGN` 是一份"已由 parser 消费、不必再报"的段名白名单。`*BEAMLOAD` 之前从
`_LOSSY`（"搬不动"清单）移出、却**忘了登记进 `_BENIGN`**，于是 `read_mct_text` 的
兜底循环把它报成「未识别的段 `*BEAMLOAD`（20 行）已跳过」——而实际
`_parse_loads` 已经解析出 60 个单元荷载并折算进模型了。

这类**误报比漏报更骗人**：看到"已跳过"会直接认为荷载丢了，去查一个不存在的 bug。

处置：把 `BEAMLOAD` 登记进 `_BENIGN`，并在 `verify_mct_io.py` 加两条结构守卫：

* 断言 `losses` 里不得出现「`BEAMLOAD` + 未识别」；
* **扫 `mct_io.py` 源码**，把所有 `s.name ==/!= "X"` 消费过的段名与
  `_BENIGN | _LOSSY` 取差集，要求为空 —— 将来新加解析分支时会自动兜住。

守卫 89/89 → **91/91**。

### 67.6 边界

* 本章不改 FEM-Eigen 内核、不写新 `.dat` 语法、不动既有算例与冻结基线、
  不升 `能力边界矩阵.md` 的 Y/P/N，不并入 §10/§11 的 Midas PASS 计数；
* `plane_convention` 是**前处理**工具，不改变内核能力：3D 内核仍然只接受 XZ 立面；
* 目前逐值对拍成立的仍只有 `frame_a`（≤4.2e-6）。`g11zero` 因 `*RIGIDLINK`
  未支持而**不在对拍范围**；`t_composite` / `t_beam_30m` / `cfst_*` 因数值截面
  在 API 侧不可写，只能验到"能导入、能求解"；
* 本轮收尾时 Midas 云端通道再次断开（`client does not exist`），`g11zero` 的
  CNLD 修复**未取得 LIVE 复核**，需在通道恢复后重跑一次。

> **↑ 以上三条已被 §68 更新**（2026-12-10 晚，通道恢复后重跑）：逐值对拍现为
> **3 个模型**；`g11zero` 经 losses 分析确认为**等价子集**、已 PASS；
> CNLD 修复已取得 LIVE 复核（49 步零异常）。原记录保留不改，读时以 §68 为准。

## 68. 三个外部模型的逐值对拍成立；等价子集判定法；数值截面 API 边界（2026-12-10 晚，LIVE）

§66~§67 收尾时只有 `frame_a` 一个模型完成逐值对拍，且 `g11zero` 被登记为"不在对拍
范围"。通道恢复后重跑，结论有两处变化：**逐值对拍从 1 个变成 3 个**，而 `g11zero`
本就可以对拍 —— 之前的排除判断是错的，错在把"文件里有未还原段"直接等同于"两侧模型
不等价"。本章记下这个判定方法，它是可复用的。

### 68.1 三个模型的实测指标

`cases/midas_verify_external_mct.py`，判据 `worst_rel ≤ 1e-5` PASS（理由见 §66.5：
两侧输出都只有 6~7 位有效数字）。

| 模型 | 节点/单元 | 比较自由度 | 含转动 | 最差相对偏差 | 转动最差 | 写入步骤（异常） | 判定 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `frame_a.mct` | 5 / 4 | 30（6 向全覆盖） | 15 | **4.171e-06** | 8.59e-07 | 16（0） | PASS |
| `frame_b.mct` | 5 / 4 | 30（6 向全覆盖） | 15 | **1.204e-06** | 9.00e-07 | 14（0） | PASS |
| `g11zero.mct` | 33 / 52 | **198**（6 向全覆盖） | 99 | **3.190e-06** | 2.03e-06 | 49（0） | PASS |

最差分量全部落在**位移**上（`g11zero` 是 node 14 `DZ −1.239876045e-01` vs
`−1.239880000e-01`），转动比位移更准一个量级 —— 符合"位移先被 6 位有效数字截断"的
预期。三个模型都覆盖 6 个自由度，不是只比平动。

`g11zero` 这一次的信息量最大，它同时压住了五件事：

1. `/db/CNLD` **按节点合并成一条 ITEMS、6 分量齐全**的修复有效（49 步零异常，
   99 个荷载分量全部写入；旧写法是 29/33 条静默失败）；
2. **自重折算**正确：52 个单元的 `ρAg` 等效节点力（含固端弯矩）经 Midas 独立求解
   复现，说明 §66.3 的折算公式与 `distributedLoadEquivalent3D` 同式不是巧合；
3. **规范库材料** C50 取 `E=3.45e10 Pa` 正确（Midas 侧 `ELAST` 是同值换算成
   TONF/m² 后写入，两侧 E 完全一致才能对上）；
4. **库截面 `SB(H,B)` 反算**正确：0.8×0.5 → `A=0.4`、`IY=2.133333e-02`、
   `IZ=8.333333e-03`，与 `BH³/12`、`HB³/12` 逐位相符；
5. **多节点 CONSTRAINT 展开**正确（原文件 `1 18 35 52 69` 这类写法，旧版静默丢弃
   全部约束 → 变机构）。

### 68.2 等价子集判定法（本轮方法论收获）

`g11zero` 被排除的理由是"有 `*RIGIDLINK` 未支持"。这个理由**不成立**，因为：

* 判定"能否对拍"的标准不是"文件里有没有本程序不支持的段"，而是**两侧实际建出来的
  模型是否同一组方程**；
* `build_midas` 根本**不写** `/db/RIGIDLINK`（`ModelSpec3D` 里没有承载它的结构），
  所以 Midas 侧也没有刚性连接；
* FEM 侧同样没有。**两侧都是"去掉刚性连接后的梁格子集"** → 同一组方程 → 可对拍。

正确的判定流程（建议固化进 skill）：

1. 读 `imp.losses`，把未还原项分成**结构性**（改变刚度/约束）与**非结构性**
   （移动荷载、绘图、钢束标注、分组管理）；
2. 结构性项逐个问：`build_midas` 是否也**主动省略**了它？
   * 两侧都省略 → **等价子集，可对拍**（本次 `*RIGIDLINK`：12 条 losses 里唯一
     结构项，其余 11 条是 `*LINELANE(CH)`/`*VEHICLE`/`*MVLDCASE(CH)`/`*CUTLINE`
     等非结构段）；
   * 只省略一侧 → 不等价，不可对拍（真·排除）；
3. 边界字段必须写明"两侧均未施加 X，因此验证的是去掉 X 后的子集，不是原始模型"。

`frame_b` 同理：`*FRAME-RLS`（4 行梁端释放）两侧都没施加，也是等价子集；
它顺带成了**轴系对齐的第二个独立证据**（2 个沿全局 Z 的单元，`SB H=0.6 B=0.4`，
`worst_rel 1.204e-06`）。

### 68.3 `*SECT-PSCVALUE` 类模型：API 侧对拍封死（探针结论）

`cases/_probe_sect_psc.py` 试了 18 种 `SECTTYPE` × `SHAPE` × `vSIZE` 组合：

| 写法 | 返回 | 判读 |
| --- | --- | --- |
| `SECTTYPE ∈ {PSC, COMPOSITE}` | 「截面尺寸输入有错误」 | **类型名被 schema 接受**，是尺寸序列不对 |
| `DBUSER + SHAPE ∈ {PSC, VALUE, NUM, USER, T, PSC-T}` | 同上 | **形状码存在**，尺寸序列未知 |
| `PSCVALUE / PSC_VALUE / VALUE_PSC / NUMERIC / PARAM / DB / SECT / NUMBER` | `Wrong Field` | 名字本身不存在 |
| `DBUSER + SB` 灌 `(A, 0, 0, Ixx, Iyy, Izz, 0, 0)` | 「截面尺寸输入有错误」 | `SB` 的 `vSIZE` 语义就是 `(H, B)`，**借不来数值截面** |

另钉死两个 payload 细节（都会静默失败）：

* **`vSIZE` 必须正好 8 位**：给 6 位、给 10 位都报同一句「截面尺寸输入有错误」；
  而**回读**时 Midas 自己回填成 10 位（`[0.6, 0.4, 0, 0, 0, 0, 0, 0, 0, 0]`）——
  把输出格式当输入格式用，基准用例都写不进去（本轮第一版探针就栽在这）；
* **`SECT_I` 嵌在 `SECT_BEFORE` 内部**，不是顶层兄弟字段。写成顶层也报同一句
  「截面尺寸输入有错误」，跟"类型不对"长得完全一样，极易误判。

**结论**：T 梁 / CFST / 组合截面（`t_composite` / `t_beam_30m` / `cfst_2span_A|B`）
在 API 侧**无法重建等价截面**，因此只能走 `.mct` 导入、只能验到"能导入、能求解"，
**不进入逐值对拍**。要在 API 侧对拍它们，须先把 T 形 / PSC 值截面的 `vSIZE` 尺寸
序列用物理标定确证（同 §66 标定 `SB(H,B)` 的做法），属独立工作量，本轮不做。

### 68.4 边界

* 逐值对拍 **3/9**（`frame_a`、`frame_b`、`g11zero`）；其余 5 个可导入可求解的模型
  （`t_composite`、`t_beam_30m`、`cfst_2span_A`、`cfst_2span_B`、另有 `beam_bridge`
  本身是机构）**不是已验证**；
* `g11zero` 的对拍验证的是**去掉 `*RIGIDLINK` 后的梁格子集**，不是原始模型；
  原始模型的刚性连接行为（节点 6 主、其余 32 从属）本程序不支持，属功能差距；
* `frame_b` 的对拍验证的是**去掉 `*FRAME-RLS` 后的子集**；
* Midas 侧施加的仍是折算等效节点力（`/db/CNLD`），**不是** `/db/BMLD`
  （schema 不可知，见 §66.6）→ 不主张"两者等价"；
* 本章**不改** FEM-Eigen 内核、不写新 `.dat` 语法、不动既有算例与冻结基线、
  不升 `能力边界矩阵.md` 的 Y/P/N，**不并入** §10/§11 的 Midas PASS 计数。

## 69. 缆索三算例：FEM 侧成立，Midas 侧被"分析静默不执行"阻断（2026-12-10 下午，LIVE）

承接 §68 的"多找两个程序功能差异"，本轮转向**缆索结构**。新建
`cases/midas_verify_cable.py`，三个算例几何给定、不做找形：

| 编号 | 结构 | 验什么 | FEM 侧结果 | 闭式/互比 |
|---|---|---|---|---|
| C1 | 单索 | 纯轴向 `EA/L` | `δ=5.000000e-03` m | 与 `PL/EA` 偏差 **0** |
| C2 | 三角索架 | 两索斜交力分解 | `N=65085.4` | 与 `PL/(2H)` 吻合 |
| C3 | 张弦梁 | 索+梁+撑杆混装 | 索力 `112578.7`，全受拉 | 无闭式，靠两侧互比 |

索轴力按桁架精确式从位移反算：`N = EA/L · (u_j−u_i)·e_x`；Midas 侧对应列
`TRUSSFORCE.Force-I`（§66 记录）。

### 69.1 为什么用 `TRUSS` 而不是 `TENSTR`（口径对等，不是图省事）

* 本程序线性内核把 `kind=CABLE` 当 **TRUSS** 处理，且显式告警"可压"
  （`solver_3d.py`）；
* Midas 的对应词 `TENSTR` **API 侧写不进去**：返「[错误] 发现错误，将数据 单元
  输入给了单元号 1」——不是 `Wrong Field`，说明名字被接受、缺字段；
  `EXVAL`/`L0`/`LTYPE`/`TENS`/`INIT_TENS` 全试过无效
  （`cases/_probe_midas_tensr.py`）；
* `TRUSS` 可写、可解、`TRUSSFORCE.Force-I` 可读，同探针基准用例已吻合到
  **2.5e-08**。

**因此本脚本验证的是"索在受拉线性状态下的刚度装配与荷载分配"，
不验证"只受拉（受压退出）"。** 后者两侧本就不同（FEM 可压、Midas 只受拉），
登记为功能差异 **G22**，不当成对拍失败。

### 69.2 同轮修掉的两个 API 静默失败

| 症状 | 根因 | 修法 |
|---|---|---|
| `CABLE` 落 `Wrong Field` | `_MIDAS_TYPE` 没有 `CABLE` 项 | 加 `"CABLE": "TRUSS"` |
| C1/C2/C3 位移全 0、判据只报"相对偏差 1.0" | `CONS` 给每个 boundary 各发一条 `ITEMS`，Midas 对**同节点多条 ITEMS 逐条静默失败** | 按节点合并成一条 7 位串（前 6 位左对齐，第 7 位补 `0`） |

三算例全踩中后者：C1 节点 2 有 3 条、C2 节点 3 有 2 条、C3 节点 4 有 3 条
（TRUSS 只提供轴向刚度，自由端其余 5 个自由度须按铰接约束，故每节点多条）。
`frame_a`/`frame_b`/`g11zero` 每节点只有 1 条，所以此前未暴露。

### 69.3 阻断：`/doc/anal` 不启动求解器（环境级，非模型问题）

`POST /doc/anal {}` 返回 200 `command complete`、**耗时仅 2~3 s**；GUI 底部消息只到
`生成施工阶段分析数据(完成了百分之 100)`（去掉 `STAG` 时到 `生成分析用数据。`），
`.OUT`/`.CA1`/`.CA6` **全不生成**，`/post/table` 报
`[cmp] Cannot generate table data as there is no analysis result.`，**全程无报错**。

八步判定（每步独立排除一类原因）：

1. 目录无 `.OUT` → **没进求解器**，不是"结果读不出来"；
2. 触发后 30 s 每 0.5 s 采样 `tasklist`：**一个新进程都没有**（`FES.exe` 从不出现）；
3. `FORT.76` 里只有模型路径与 5 条约束串（`1111111`/`0111011`…）→ 只走到
   "生成分析数据"；
4. **历史确实产出过 `.OUT` 的模型**（`_probe_cons_1111111.mcb`、`_ax_A_sq.mcb`、
   `g11zero_verify.mcb`）重跑：全部失败；
5. **官方教程模型** `Tutorial/610/cable stayed.mcb` 复制到可写目录重跑：失败；
6. 「分析选项」换 `Skyline`（原为 `Multi Frontal Sparse Gaussian`）：失败；
7. 杀进程重启、干净单文档重跑：失败；
8. 跳过 `POST /db/STAG` 重跑：失败。

全部排除 → **环境级**（许可 / 安装），与模型、脚本、施工阶段、求解器 DLL、会话
状态均无关。

**时间锚点**（用 `.OUT` 的 mtime 定，不靠记忆）：`g11zero_verify.OUT` 在当天
**10:45** 仍是新的（环境当时正常），**12:22 之后启动的实例全部失效**。与 §53
（12-08 已记"点'运行分析'无响应、`stage_cs_probe.OUT/.CA1/.CA6` 时间戳未重写"）
一致 → 该失效是**间歇性**的，不是一次性损坏。

**反例（证明通道本身是活的）**：空模型上 `/doc/anal` 会**真报错**
`[错误] 没有输入分析所需的荷载。` —— "报错"不等于通道坏，**"静默 complete"才是可疑信号**。

### 69.4 边界

* C1/C2/C3 的 **FEM 侧**结论成立、可复算（`--offline`）；
* **Midas 侧逐值对拍未成立** → 不得据本轮结果宣称 FEM≡Midas，不得把 C1/C2/C3
  记入"已对拍"计数（仍为 **3/9**，即 §68.4 的 `frame_a`/`frame_b`/`g11zero`）；
* "索只受拉"行为未验证（G22）；
* 本章不改 FEM-Eigen 内核、不写新 `.dat` 语法、不动既有算例与冻结基线、
  不升 `能力边界矩阵.md` 的 Y/P/N。

---

## §70 索力优化对拍：不比优化解、比候选排序（2026-12-14）

§61/§69 都是"想让两侧算同一个非线性问题"然后卡在 Midas 通道上。本章换命题：
**不问"两侧优化解是否相同"，只问"同一组索力下，谁算出的主梁峰值更小"** ——
把 Midas 当**独立的目标函数求值器**，验的是 FEM 优化解在第三方求解器里是否
真的更优（候选排序），而不是两边数值是否逐位相同。

### 70.1 先确证 Midas 侧确实没有优化通道

不是"我们没找到"，是逐个端点打出来的：

| 探测对象 | 结果 |
| --- | --- |
| `/db/ULF`、`/db/ULFG`、`/db/ULC`、`/db/CC`、`/db/CABLECONTROL`、`/db/TUNE`、`/db/TUNING`、`/db/CAGEOPT` | 全部 `404 Not Found` |
| 结果表 `UNKNOWNLOADFACTOR` / `LOADFACTOR` / `CABLECONTROL` / `TUNINGRESULT` | 全部 `MIDAS CIVIL NX there was an error creating utbl`（**表类型不存在**，不是空数据；空数据返回 `{"message": ""}`） |
| `/db/ANAL`、`/db/ANOPT`、`/db/ANCTL`、`/db/NLGEOM` | 全部 `404` → **API 开不了几何非线性** |

结论：Midas 的未知荷载系数法只有 GUI 入口，API 侧既不能调、也读不到结果；
而且只能线性静力，索承结构的成桥态在 Midas 侧本来就**无法与 FEM 的共转列式
非线性逐值比较**（§61 已试过让 FEM 退线性，`grillage3d` + `Stage3D.tensions`
走初应变等效荷载、不重解无应力索长，反而比非线性更柔：DZ −0.229 vs −0.176，
Midas −0.131，且 `girder_ends` 为空）。所以逐值对拍这条路是**关的**，不是难。

### 70.2 建模口径与 PTNS 标定

同一 48 索双索面算例，Midas 侧 MATL/SECT/NODE/ELEM/CONS/STLD/CNLD/PTNS
全量重建，**只施加恒载**，索力用 `/db/PTNS` 的 `TENSION` 直接加（按 **N**
解释，同 CNLD，不按结果表头 `FORCE=TONF` 折算）。

标定不能用不动点：PT1 工况只对目标索有效（650306），其余索被交叉影响拉到
−38175 / −34281，硬撞 15 轮残差仍是 1.7e3。线性结构下
`N = b + Σ_i (t_i/t_i0)·N_PT_i`，**每个 PT 工况就是影响矩阵的一列**，
一次 `np.linalg.solve(A, rhs)` 就把残差压到 1e-12。五个候选的实测残差：

| 候选 | PTNS 标定残差 |
| --- | --- |
| T0（基线索力） | 1.13e-12 |
| T*（FEM 优化解） | 7.05e-13 |
| T*×0.95 | 5.12e-13 |
| T*×1.05 | 1.04e-12 |
| 均匀索力（T* 均值） | 6.69e-13 |

即：**每个候选都真的被加载到目标索力上了**，后面的峰值差异不是标定误差。

峰值只取主梁单元（1..64）。塔柱（71..102）混进去会把"峰值"变成塔底弯矩
（实测 153.8 vs 主梁 35.5 MN·m，差 4 倍），对拍直接失真。

### 70.3 结果：Midas 独立判定 T\* 最小

主梁 `max|My|`（MN·m，Midas 侧独立求解）：

| 候选索力 | Midas 主梁 max\|My\| | 相对 T\* |
| --- | --- | --- |
| **T\*（FEM 优化解）** | **17.05** ← 最小 | 1.000 |
| T\*×1.05（偏大扰动） | 17.06 | 1.001 |
| T\*×0.95（偏小扰动） | 27.21 | 1.596 |
| T0（基线索力） | 35.50 | 2.082 |
| 均匀索力（T\* 均值） | 78.52 | 4.605 |

三点值得记：

1. **±5% 扰动都不如 T\***：偏大只差 0.001（说明峰值对"整体同步放大"不敏感
   ——放大索力只抬高轴力、不改变弯矩分布），但偏小差 1.60 倍（索力不足会让
   主梁真回到受弯状态）。这个**不对称**本身就是物理上应该的样子。
2. **均匀索力比基线还差 2.21 倍**。"凭直觉平均张拉"是本项目最容易犯的错，
   这条比"T\* 最小"更有说服力：优化不是在一个平坦地形上随便挑了个点。
3. **降幅**：FEM 侧 39.64 → 21.18 MN·m（−46.6%），Midas 侧 35.50 → 17.05
   （−52.0%）。两侧**方向、量级一致，绝对值不等**。

### 70.4 顺带修掉的内核真 bug（本轮主发现）

做这个对拍时先发现：**3D 侧 IRLS 从来没采纳过任何一轮**。
`cable_opt_3d.hpp` 原实现 IRLS 结束后直接 `T = Tscale * X`（X 是**最后一轮**
的解）。而 p = 2 → 4 → 8 → 16 只保证**加权二次目标**单调，**不保证真实
max|M| 单调**。实测四轮真实峰值：

| 轮次 | 起点 | p=2 | p=4 | p=8 | p=16 |
| --- | --- | --- | --- | --- | --- |
| 真实 max\|M\|（MN·m） | 35.50 | **17.05** | 19.19 | 40.02 | 120.82 |

最后一轮（p=16）比起点还差 3.4 倍，于是 `objective_not_improved`
**恒成立、一次都没采纳过** —— 上线以来 MINMAXM 一直静默退回起点解。

修法：保留 **best-so-far**，并把"采纳的是第几轮"写进结果段
（`IRLSBEST=n`），让报告的 `MPEAK` 与迭代表对得上（否则读者会看到
"表里 17 MN、段里 120 MN"这种表面矛盾）。收敛状态取**被采纳那一轮**的状态，
不能拿最后一轮的 `true` 去标一个来自第 1 轮的解（那是虚构收敛）。
`MINENERGY` 是单轮凸问题、不受影响。

修后：`irls_best=1`、`MPEAK` 35.50 → 17.05 MN·m（−52.0%）、成桥态 39.64 →
21.18（−46.6%）。FEM-Eigen `test_3d` 115/115、`test_3d_nl` 86/86 全过，
BEAM 路径数值逐位不变（`OPTIMIZE=0` 与本改动无交集）。

### 70.5 边界（不宣称的部分）

* **不宣称 FEM ≡ Midas 优化解**：两侧口径不同（FEM 共转列式非线性 + 索长
  迭代；Midas 线性静力 + 初拉力）。同索力下绝对值差 **10.4%（基线）/ 19.5%
  （T\*）**，降幅 −46.6% vs −52.0%。本章验的是**候选排序**，不是逐值。
* **不宣称 Midas 侧做了优化**：Midas 只被当求值器，优化是 FEM 做的。
* **默认体系守卫下 min-max 解仍恒不采纳**：`SYSCHECK_PRED` 实测
  `adjratio=3.9679`（限值 1.5，48 索；少索模型 n=6 → 35.7、n=4 → 49.7）。
  根因是**目标函数缺相邻索力平滑项**（min-max 只看峰值、约束只有索力箱
  → 边跨索被压到下限、少数索顶到上限），属**目标缺项不是数值 bug**，
  加正则项属新增力学，不在"修 bug"范围，如实登记为未做。
* 本章不改 FEM-Eigen 内核的默认数值路径、不升 `能力边界矩阵.md` 的 P 为 Y。

脚本：`midas_compare_cable_opt.py`（5 候选逐个清表复用同一文档，避开
"同会话第 6~7 个文档后读表恒坏"的坑）；守卫 `cases/verify_midas_report.py`
新增 6 条断言（最优是 T\* / 候选齐全 / 标定残差 / 降幅 >40% / 均匀索力明显
更差 / FEM 侧峰值真下降）。

## 71. Midas `*RIGIDLINK` 主从刚体约束进入 MCT 导入与 FEM 3D（2026-12-22，离线/解析验证）

§66/§67/§68 把 `g11zero.mct` 的 `*RIGIDLINK` 作为「未还原的结构性项」登记，
当时两侧都省略它，只能按无刚接等价子集对拍。本节补齐 MCT 导入与 FEM 3D
约束方程通道，但**不宣称已与 Midas 本体复跑逐值对拍**（云端 API 当前不可用）。

Midas 官方说明中，Rigid Link 在同时约束平动与转动时满足小位移刚体关系：
`u_s = u_m + θ_m × r`、`θ_s = θ_m`，其中 `r = (X_s-X_m, Y_s-Y_m, Z_s-Z_m)`；
仅选任一平动分量且不选转动时退化为对应自由度等值。实现落在
`midas_link_transfer.rigid_link_equations()`：六位 DOF 编码按
`DX DY DZ RX RY RZ` 展开，选中的平动方程加入主节点转角与米制力臂项，
选中的转动方程做等值约束；同时选平动与转动而缺坐标时显式拒绝，避免
把相距较远的节点静默折算成错误等自由度。

`mct_io._parse_rigidlinks()` 解析 `*RIGIDLINK` 的 `M-NODE, DOF, S-NODE LIST, GROUP`
并在模型构建后写入 `ModelSpec3D.ces`；`*UNIT` 为 `KN, MM` 时节点坐标先换算为
米再计算力臂。`*RIGIDLINK` 从 `_LOSSY` 移入已消费段，非法 DOF/未知节点/
主从相同/从节点重复均进入 `errors`。`validate_model_3d()` 同步修复 CE 的节点
自由度判定：`edof>3` 的离散占位节点与 `buildDofMap3D()` 一样拥有 6 DOF，
不再误报刚接转动自由度越界。

验证：

* 新增 `cases/verify_mct_rigidlink.py` 本机 **13/13** / 无内核 **11/11**。
* 纯公式：XY 平面 `110001`（DX/DY/RZ）和全三维 `111111` 的 `θ×r` 各项符号、
  仅 DZ 旧调用兼容、缺坐标/重复节点/非法 DOF 负例、无 `*RIGIDLINK` 时零污染。
* MCT 解析：`N, M` 与 `KN, MM` 两种单位生成的 CE 力臂均为米制；非法
  `*RIGIDLINK` 不静默丢约束。
* 真实 FEM-Eigen 3D：10 m 悬臂 + 1 m 末端刚臂、端力 `P=-1000 N` 的闭式解
  `u_m=-0.0191667 m`、`ry_m=0.003 rad`；从节点 `u_sz=-0.0221667 m` 满足
  `u_sz = u_mz - ry_m·H`，转动与主节点一致（罚函数 CE 误差在容差内）。
* 本机存档 `g11zero.mct`：原 1 条 `*RIGIDLINK`（32 主从、`110001`）解析为
  96 条 `*CE`，`*RIGIDLINK` 不再出现在 losses；导入模型为 52 单元 / 198 DOF，
  FEM 3D 可求解（max|displacement|=0.30453 m，仅作自洽证据，不是 Midas 对拍）。

边界：本轮只做小位移线性罚函数刚接（与现有 `*CE` 相同），不覆盖大转角/
随动刚臂、非线性阶段释放或多自由度耦合连接；MCT 只导入 `*RIGIDLINK`，
不把 `ModelSpec3D.ces` 回写为 MCT `*RIGIDLINK`；Midas API 恢复后仍需用
`g11zero.mct` 或独立刚臂模型做本体逐值对拍。

## 72. Midas MCT `*FRAME-RLS` 梁端释放进入 `*RELEASE`（2026-12-22，离线与真实内核）

§66~§68 对 `frame_b.mct` 的逐值数字（相对偏差 1.204e-06）对应的是去掉
`*FRAME-RLS` 后的等价子集：当时 MCT 导入未消费释放段，Midas 侧重算也没有写
梁端释放，不能当作原始模型已验证。第 98 批补上 MCT 释放段导入。

MCT 中 `*FRAME-RLS` 每组两行：第一行 `ELEM_LIST, FLAG-i, Fxi..Mzi`，第二行
`FLAG-j, Fxj..Mzj, GROUP`；六位旗标依次是局部 `Fx/Fy/Fz/Mx/My/Mz`，对应 FEM
`*RELEASE` 的 `N/VY/VZ/T/MY/MZ`，1 表示该端完全释放。`mct_io._parse_frame_releases()`
将其转成 `ModelSpec3D.releases`（`Release3D`），支持 `1to5` 元素列表与重复声明
按自由度并集合并；部分刚接/半刚接数值、非法旗标、未知/非 BEAM 单元及奇数行
均进入 `errors`，不会静默当成全释放。`*FRAME-RLS` 已从“未识别段”移入已消费段。

验证：

* 新增 `cases/verify_mct_frame_release.py` 本机 **10/10** / 无内核 **7/7**：
  两行解析、六位旗标到 `N/VY/VZ/T/MY/MZ` 的映射、`1to2` 元素列表、重复合并、
  非零部分刚接/非法输入 errors、无释放零污染。
* 真实 FEM-Eigen 3D：总长 10 m 的固结梁（两单元各 5 m）在跨中设置
  1 J MY + 2 I MY 双铰，跨中 `P=-10000 N`；跨中挠度 `-0.0104167 m` 命中铰接闭式解
  `-P·L³/(6EI)`，无释放对照 `-0.00260417 m` 命中固结闭式解，释放端 My=0，
  两模型跨中位移差 `-0.007813 m`。
* 本机存档 `frame_b.mct`：`*FRAME-RLS` 的 3J/4I MY 铰转为 2 条 `*RELEASE`，
  `*FRAME-RLS` 不再出现在 losses；FEM 3D 求解 max|displacement|=0.00570125 m，
  3J 与 4I 的 My 均为 0（仅自洽证据，不是 Midas 对拍）。

边界：仅支持 Midas 的全释放旗标；非零部分刚接/半刚接数值显式拒绝；MCT 导入
不回写为 `*FRAME-RLS`；BEAM7、非线性/稳定路径释放与 Midas 本体 3D `*FRAME-RLS`
逐值复跑仍留后续。

## 73. Midas MCT `*ELASTICLINK` GEN/RIGID 进入 SPRING / 等自由度 CE（2026-12-22）

MCT 真实导出（例如 `suspension_demo.mct`）的 `*ELASTICLINK` GEN 行含首列
`iLINK`、两节点、类型、`ANGLE`、六个 `R_SD` 旗标（YES/NO）、六个刚度
`SDx..SRz`、`bSHEAR`、`DRy/DRz` 与 `GROUP`；旧文档格式省略首列 `iLINK`。
`mct_io._parse_elasticlinks()` 同时兼容两种写法，GEN 的非零刚度生成 FEM
`SPRING`、`R_SD*=YES` 生成等自由度 `*CE`；`Link=RIGID` 生成六自由度全等
`*CE`。

单位不能共用一个系数：平动 `SDx/SDy/SDz` 是 force/length，换算系数
`force_to_n/len_to_m`；转动 `SRx/SRy/SRz` 是 force×length/rad，系数
`force_to_n×len_to_m`。例如 `KN, MM` 中 `SDx=2000 kN/mm` 得 `2e9 N/m`，
`SRx=3e9 kN·mm` 得 `3e9 N·m/rad`。

`TENS/COMP` 只受拉/受压非线性连接、非零 `ANGLE`、`bSHEAR=YES`、未声明
`bSHEAR` 的非零 `DRy/DRz`、负刚度或未知节点均显式进入 errors，不会静默
按 GEN 线性弹簧或忽略方向/偏心。`*ELASTICLINK` 已从未知段移入已消费段。

验证：

* 新增 `cases/verify_mct_elasticlink.py` 本机 **9/9** / 无内核 **6/6**：
  真实 21 字段 GEN 解析为 SDx/SRx 两个 SPRING、`KN,MM` 与 `N,M` 物理刚度一致、
  RIGID 六自由度 CE、GEN `R_SDx=YES` 单自由度 CE、TENS/COMP/角度/负刚度/
  bSHEAR/未知节点负例与无连接零污染。
* 真实 FEM-Eigen 3D：TRUSS（EA/L=2e9 N/m）与 GEN 轴簧（k=2e9 N/m）并联，
  `P=1000 N` 时 `u=2.5e-7 m` 命中 `P/(EA/L+k)`；RIGID ELNK 悬臂
  `P=-1000 N` 时主节点位移 `-0.0166667 m` 命中 `-PL³/(3EI)`，主从节点 6 DOF
  位移全部一致（罚函数 CE 误差在 1e-5 相对容差内）。
* 本机 `suspension_demo.mct` 的 `*ELASTICLINK` 段：4 条 GEN 定义解析为
  10 个 SPRING、14 个未设刚度自由 DOF，`*ELASTICLINK` 不再列 losses；该
  归档文件另有缺失材料/截面，仍按既有 errors 拒绝整模型，未据此声称全模型可算。

边界：仅 GEN/RIGID 的全局自由度线性弹簧/等自由度刚接；不覆盖 TENS/COMP
非线性、非零 ANGLE、bSHEAR=YES 剪切位置耦合、`/db` 与 MCT 回写或 Midas
本体逐值复跑。

## 74. Midas MCT `*SPRING` 点弹簧支座进入 `*BOUNDARY K=`（2026-12-22）

MCT 常见点弹簧行（CB05 归档与真实导出）为：

```text
*SPRING
11, LINEAR, 0, 2e6, 0, 0, 0, 0, Default, 0, 0, 0, 0, 0
```

字段依次是 `NODE, LINEAR, SDx, SDy, SDz, SRx, SRy, SRz, GROUP, FROMTYPE,
EFFAREA, Kx, Ky, Kz`；旧格式可省略 `LINEAR` 与附加列。
`mct_io._parse_springs()` 把非零刚度转为 `Boundary3D(node, (d,d), k=...)`
并写出 `*BOUNDARY ... K=`：平动 `SDx/SDy/SDz` 按 `force/length` 换算为 N/m，
转动 `SRx/SRy/SRz` 按 `force×length` 换算为 N·m/rad。零刚度保持自由；
非 LINEAR（TENS/COMP/MULTI）、负值/非有限、未知节点、非零 FROMTYPE/
EFFAREA/Kx..Kz、带 `F_SD` 旗标/阻尼的新版扩展格式以及同节点同 DOF 冲突
重复刚度均显式进入 errors。`*SPRING` 已从 losses 移入已消费段。

验证：

* 新增 `cases/verify_mct_spring.py` 本机 **9/9** / 无内核 **8/8**：N,M 与
  KN,MM 平动弹簧均换算为 `2e9 N/m`，SRx 转动弹簧均换算为 `3e9 N·m/rad`；
  旧无类型格式、`NODE_LIST=1to2` 展开、负例与无弹簧零污染全部通过。
* 真实 FEM-Eigen 3D：TRUSS（EA/L=2e9 N/m）与节点 2 接地弹簧（2e9 N/m）
  并联，`P=1000 N` 时 `u=2.5e-7 m` 命中 `P/(EA/L+k)`。
* 本机 `cb05_elastic_support.mct` 等 CB05 归档：`*SPRING` 段解析 notes 记为
  1 个弹性支承自由度（k=2e6 N/m）且不再列 losses；这些归档是 2D 平面模型，
  解析后为 3D 梁缺少 IY/J 被既有 ModelSpec 校验拒绝，不能据此宣称整模型导入。

边界：仅 `*SPRING LINEAR` 点弹簧（六自由度接地刚度），不含 TENS/COMP/MULTI
非线性、阻尼/新版 F_SD 扩展、面分布弹簧或 Midas 本体逐值复跑。

## 75. Midas MCT `*OFFSET` 梁端刚域/节点偏心进入 FEM 3D（2026-12-22）

[Midas 官方 Beam End Offsets](https://manual.midasuser.com/EN_Common/Civil/865/Start/04_Model/06_Boundaries/Beam_End_Offsets.htm#1)
定义 GLOBAL（节点到偏移点的全局向量）与 ELEMENT（沿单元局部 `+x/-x` 的标量，
`L=L0-RGDi-RGDj`）两种梁端偏移；偏移后单元局部轴、长度与刚度按偏移点调整，
且仅可用于 BEAM。

`mct_io._parse_offsets()` 把该语义落到 FEM 几何：原节点保留为主节点（其上
荷载/支座不变），每个非零偏移端创建新从节点，原节点与新端点之间生成 6 条
刚体 `*CE`（复用 `beam_offset_to_fem()`），BEAM 单元端点改接偏移新节点；
GLOBAL/ELEMENT/LOCAL、`*UNIT` 换算、两端同时偏移与 `*FRAME-RLS` 共存均支持。
TRUSS/CABLE、负偏移、偏移后长度 ≤0、未知单元、坏类型与冲突重复定义进入
errors；偏移处理在任何 `_wire_types`/释放/连接解析之前完成，后续单元/荷载/
释放编号保持稳定。

验证：

* 新增 `cases/verify_mct_offset.py` 本机 **9/9** / 无内核 **7/7**：
  ELEMENT RGDi=2 与 GLOBAL (2,0,0) 均创建 x=2 偏移节点、梁 `(3→2)`、6 CE；
  两端 RGDi=1/RGDj=2 得 x=1/x=8、梁长 7、12 CE；KN/MM RGDi=2000 得 2 m；
  `*OFFSET` 与 `*FRAME-RLS` 共存、负例和零污染均通过。
* 真实 FEM-Eigen 3D：固定端内移 2 m 后悬臂梁长 8 m，ELEMENT 与 GLOBAL 两种
  输入端挠度均 `-0.0085334 m`，命中 `-P(L−2)³/(3EI)`（`-0.0085333333 m`）；
  释放自由端 My≈0、固定端 My=8000 N·m。

边界：小位移线性刚体 CE 等价；不回写 MCT `*OFFSET`，不含截面形心偏置
（section offset）、变截面特殊处理、大转动/随动刚臂或 Midas 本体逐值复跑。

## 76. Midas MCT `*NODALMASS` 节点质量进入 FEM MASS（2026-12-22）

Midas MCT `*NODALMASS` 行格式为 `NODE_LIST, mX, mY, mZ, rmX, rmY, rmZ`
（可在末尾附 GROUP）。`mct_io._parse_nodal_masses()` 将六个分量映射为
FEM 3D 的逐自由度 `MASS` 离散单元：平动质量按 `force/length` 换算为 kg
（N,M 下 1 N·s²/m = 1 kg；KN,MM 下 1 kN·s²/mm = 1e6 kg），转动质量按
`force×length` 换算为 kg·m²（N,M 与 KN,MM 下对应系数不同）。零质量保持
自由；负值、非有限、未知节点、缺字段以及同节点同 DOF 冲突重复定义进入
errors。导入模型自动分配独立 MASS 类型与单元号，节点质量随全激活阶段
进入模态主链；`*NODALMASS` 移入已消费段而不是 losses。

验证：

* 新增 `cases/verify_mct_nodalmass.py` 本机 **8/8** / 无内核 **6/6**：
  N,M mX=1000 与 KN,MM mX=0.001 均为 1000 kg；rmX=2000 两种单位均为
  2000 kg·m²；`1to2` 节点展开、负例和零污染通过。
* 真实 FEM-Eigen 3D：1 m TRUSS（EA/L=2e9 N/m）+ 节点 2 点质量 1000 kg，
  模态频率 `f=225.079079 Hz` 命中 `sqrt(EA/L/m)/(2π)`，N,M 与 KN,MM 两种
  输入一致。

边界：仅对角节点质量（逐自由度 MASS，不建立 6×6 耦合质量矩阵），不支持
`*LOADTOMASS` 等派生质量命令；不回写 MCT `*NODALMASS`，不宣称与 Midas
本体动力结果逐值对拍。

## 77. MCT 导出 `*SPRING` / `*FRAME-RLS` 往返与 canonical 弹性支承分离（2026-12-22）

此前 `export_formats.to_canonical()` 把 `Boundary3D(k>0)` 留在
`boundary_conditions` 并告警“无法导出”，导致 MCT `write_mct_from_canonical()`
把它们当硬约束写成 `*CONSTRAINT`，ANSYS/Abaqus 也误写成固定约束；
`ModelSpec3D.releases` 则没有进入 canonical/MCT，梁端释放静默丢失。

本批修复：

* `to_canonical()` 分离硬约束 `boundary_conditions`、弹性支承
  `spring_boundaries`（node/dofs/stiffness）与 `releases`；非零基准位移的
  弹性支承不能由零基准 `*SPRING` 等价表达，显式 warning 且不误导出。
* `write_mct_from_canonical()` 按节点汇总弹性刚度写 `*SPRING LINEAR`（平动/
  转动均为 FEM 原始 N/m、N·m/rad），按单元汇总释放写两行 `*FRAME-RLS`
  （`N/VY/VZ/T/MY/MZ` 六位旗标），均可被本程序 MCT 导入器回读。
* `write_ansys_file()` / `write_abaqus_file()` 不再把弹性支承写成硬约束，并在
  文件头注释明示未导出边界；`export_all()` 的 warnings 明示 MCT 已导出而
  ANSYS/Abaqus 当前不生成弹簧/释放。

验证：

* 新增 `cases/verify_mct_export_support_release.py` 本机 **8/8** / 无内核 **6/6**：
  canonical 分离、`write_mct`/`write_midas_file(canonical)` 回读、非零基准
  位移告警不导出、无弹簧/无释放零污染、ANSYS/Abaqus 不再出现 `D,2,3` 硬约束。
* 真实 FEM-Eigen 3D：10 m 悬臂梁端垂直弹簧 k=60000 N/m + 自由端 MY 释放，
  `P=-1000 N` 时挠度 `-0.00833333 m` 命中 `P/(3EI/L³+k)`；原模型与 MCT
  导出→回读模型成桥位移/六分量一致。

边界：仅导出零基准 LINEAR 点弹簧与全释放 `*FRAME-RLS`；`*ELASTICLINK`、
`*RIGIDLINK`、`*OFFSET`、`*NODALMASS` 等其他导入能力尚不反向写回 MCT，
不宣称 Midas 本体逐值复跑。

## 78. MCT `*STAGE` 施工阶段/结构组/荷载组/边界组导入（2026-12-22）

此前 MCT 导入将 `*STAGE` 整体列为 losses，并把全部静力荷载合并到了单一
全激活阶段。第 104 批补上线性、非时变可表达子集的阶段还原：

* `_parse_stage_blocks()` 解析 `NAME/AELEM/DELEM/ABNDR/DBNDR/ALOAD/DLOAD/STEP`；
  `_parse_mct_group_defs()` 解析 `*GROUP`、`*BNDR-GROUP`、`*LOAD-GROUP`，
  `_parse_stage_boundary_tags()` 从 `*CONSTRAINT`/`*SPRING` 回收边界组成员。
* `_parse_stage_load_defs()` 按 `*USE-STLD` 与荷载行 GROUP 字段把
  `*CONLOAD`/`*BEAMLOAD`/`*SELFWEIGHT` 分到各荷载组。`_build_mct_stages()`
  将 `AELEM/DELEM` 展开为 `Stage3D.activate/deactivate`；边界组启停表达为
  「全部基础约束 − 当阶段未激活组」的 `removed_boundaries`；`ALOAD` 在当前
  激活结构上施加增量荷载，`DLOAD` 对相应组反号卸荷，重叠组互不干扰。
* 已激活荷载组遇到后激活单元时自动补加该单元荷载；`*SELFWEIGHT` 按群组启停
  和单元激活时点换算为 `q=ρ·A·g·方向系数` 的 `*STAGE_ELEMENT_LOAD`，因此
  `DLOAD` 可精确反号卸荷而无需依赖不可取消的全局重力场。
* 同步修复 `BEAMLOAD` 单位换算：分布荷载是 force/length，N,MM 文件中
  `-5 N/mm` 现在正确换算为 `-5000 N/m`（旧代码只乘 force 换算、漏了
  `1/len_to_m`）。
* 无法等价表达的语义不静默吞掉：`*CPOSECT4CS`（组合截面形成）、
  `*STAGE-CTRL`（非线性/徐变/收缩/龄期模量）、`*ANAL-CTRL`、
  `ABNDR=ORIGINAL`、`DELEM REDIST≠0`、`STEP`/材料非线性增量步进入 losses；
  `LAST`/数值加载日、阶段内是否无激活单元、未 ALOAD 激活的荷载组进入 warnings。

验证：

* 新增 `cases/verify_mct_stage.py` 本机 **31/31** / 无内核 **22/22**：覆盖
  N,M / KN,M / N,MM 三单位、梯形 BEAMLOAD、P+Q+ρAg 同时加载后 DLOAD 全卸、
  部分重叠荷载组只卸一组、延迟激活单元承接已激活荷载组、边界组阶段 2 加入/
  阶段 3 解除、CPOSECT/STAGE-CTRL/ANAL-CTRL/ORIGINAL/REDIST/STEP 提示、
  8 类非法输入 errors，以及无阶段 `BEAMLOAD` 单位回归。
* 真实 FEM-Eigen 3D 阶段前缀求解：阶段 1 P+Q+自重端挠度
  `-0.0190589067 m` 命中闭式解；阶段 2 DLOAD 后累计位移回到 0；阶段 3 重加 P
  为 `-0.0106666667 m`；N,MM 同值；边界组加入后新增位移被截住（累计保持
  `-0.0106666667 m`），解除后再次加载为 `-0.0213333333 m`；重叠组只卸 Q1 后
  剩余 `q=-2000 N/m` 端挠度 `-0.0032 m`。
* 本地真实归档自洽检查：`t_composite.mct` 与 `cfst_2span_A.mct` 均还原为 4 个
  `Stage3D`（`t_composite` 阶段单元荷载数 20/20/0/20，`cfst_2span_A` 为
  60/60/60/60），能进入真实 3D 求解并分别得到 max|u|=0.0212737 m、
  max|My|=2.000e6 N·m 与 max|u|=0.000937546 m、max|My|=4.06122e5 N·m。
  这两个归档仍因 `*CPOSECT4CS` 明确列 losses（截面刚度不随阶段组合变化），
  该求解只证明导入—阶段序列—内核主链可执行，不是 Midas 逐值对拍。
* `verify_mct_io.py` **91/91**、`verify_export_formats.py` **34/34**、
  `verify_model_doc.py` **56/56**、`verify_workbench_ui.py` **83/83** 保持通过。

边界：只支持线性、非时变的 Midas `*STAGE` 静力子集；不还原组合截面形成、
几何非线性、徐变/收缩/龄期模量、阶段内多步、单元内力重分配、`ORIGINAL`
位置重新压回原坐标、阶段温度/预应力和 Midas 阶段结果表逐值对拍；
`*ELASTICLINK` 转出的 SPRING / `*NODALMASS` 转出的 MASS 不属于原始 AELEM
结构组时显式列 losses。MCT 导出仍把阶段汇总为单静力工况，不回写 `*STAGE`。

## 79. MCT `*NODALMASS` / `*ELASTICLINK GEN` 导出往返与离散单元 canonical 过滤（2026-12-22）

第 99、102 批已把 `*ELASTICLINK GEN` 导入为单自由度 `SPRING`、把
`*NODALMASS` 导入为逐自由度 `MASS`，但导出侧沿用了连续杆系的默认映射：
`export_formats._KIND_MAP.get(t.kind, "BEAM3D")` 会把 MASS/SPRING 都当成
BEAM3D。实测导入点质量后再次 `write_mct()` 会生成 `2, BEAM, 1, 1, 2, 2`
（零长度梁），并把离散共享的实常数额外拆出不存在的截面。

本批修复：

* `to_canonical()` 先按 `_CONTINUOUS_KINDS` 过滤 BEAM/BEAM7/TRUSS/CABLE；连续
  `element_types`、`elements`、`real_constants` 与材料 G 判断不再纳入离散单元，
  离散专用实常数不生成假截面。
* 物理 `MASS` 聚合为 canonical `nodal_masses`：逐节点汇总 mX/mY/mZ/rmX/rmY/rmZ；
  `edof=0` 按内核合同作用三平动，同节点同 DOF 相加。MCT 写出器生成
  `*NODALMASS` 行。
* 两节点 `SPRING` 聚合为 canonical `elastic_links`（每对节点 6 个 SI 刚度）：
  `edof=0` 按内核默认 UY(DOF2)，平动 N/m、转动 N·m/rad；MCT 写出器生成
  一条 `*ELASTICLINK ... GEN`（R_SD 全 NO、bSHEAR=NO、DR=0）。
* `model_spec_3d.Element3D.role`（内部元数据，`exclude=True`，不改变
  `model_dump()`/JSON/.dat）标记刚体 CE 的 `dof_placeholder` MASS；
  `midas_link_transfer.apply()` 在创建转动自由度占位时写入该角色，导出时跳过，
  不把 1 kg·m² 占位误写成真实 `*NODALMASS`。
* `DAMP`/`INERTER` 不再默认成 BEAM3D，过滤并在 warnings 明示不支持；
  任意 `*CE`（RIGIDLINK、RIGID ELNK、OFFSET 或一般约束方程）不导出时也显式
  告警。ANSYS/Abaqus 文件头与 `export_all()` 说明 MCT 已写离散单元、
  ANSYS/Abaqus 侧未生成。

验证：

* 新增 `cases/verify_mct_discrete_roundtrip.py` 本机 **22/22** / 无内核 **18/18**：
  N,M 与 KN,MM 的 `*NODALMASS`（1000 kg、2000 kg·m²）和 `*ELASTICLINK GEN`
  （SDx=2e9 N/m、SRx=3e9 N·m/rad）经 `write_mct()` 与
  `write_midas_file(canonical)` 回读不变；零长度伪 BEAM 消失、仅保留原连续梁；
  TRUSS 与离散共用 real 时只输出一份 TRUSS3D 截面且无伪 G 告警；
  MASS/SPRING `edof=0` 的默认语义、CE 占位过滤、DAMP/INERTER 过滤、
  ANSYS/Abaqus 注释与 warnings、无离散单元零污染全部覆盖。
* 真实 FEM-Eigen 3D：BEAM(EA/L=2e9)+ELNK SDx=2e9 并联、节点 2 质量 1000 kg，
  P=1000 N 时原模型与往返模型位移均为 `2.5e-7 m`；模态首阶均为
  `318.309886 Hz`，命中 `sqrt(4e9/1000)/(2π)`；KN,MM 输入导出回读后同值。
* `verify_export_formats.py` **34/34**、`verify_mct_io.py` **91/91**、
  `cases/verify_discrete_elements.py`、`cases/verify_midas_links_3d.py` **35/35**、
  近期 MCT 守卫、`verify_model_doc.py` **56/56**、
  `cases/verify_workbench_ui.py` **83/83** 保持通过。

边界：只回写两节点对角 `SPRING` 为 `*ELASTICLINK GEN`，不回写多自由度耦合、
非线性 TENS/COMP、RIGID ELNK、`*RIGIDLINK`、`*OFFSET` 或任意 `*CE`；
`DAMP`/`INERTER` 仍只支持 FEM 内部模型。NODALMASS/ELASTICLINK 回读会重新分配
内部离散单元号，物理质量/刚度与模态结果保持等价；不宣称 Midas 本体逐值复跑。

## 80. MCT `*BEAMLOAD` 导出与阶段分布荷载/卸荷汇总（2026-12-22）

第 106 批补齐两条此前静默丢失的通道：

* `export_formats.to_canonical()` 的 `loads.element_loads` 此前永远为空，顶层
  `ElemLoad3D` 和逐阶段 `Stage3D.elem_loads` 都不会写进 MCT，含分布荷载的模型
  导出后变成无载模型。现新增 `_collect_element_loads()`：顶层区间
  `1-2 q1 q2` 按内核语义展开到逐单元（每个单元各自 q1→q2，而非整段插值）；
  阶段按先后累加 q1/q2；`StageUnload3D.elems` 先清除该单元全部累计分布荷载；
  非 BEAM/BEAM7 或不存在的单元显式告警。
* `export_formats._collect_loads()` 同步处理 `StageUnload3D` 的节点/自由度清累计，
  并修复“卸荷后再加载”会在 `order` 中重复登记同一节点自由度、导致 `*CONLOAD`
  重复两遍的缺陷。
* `mct_io.write_mct_from_canonical()` 在有梁分布荷载时写 `*LOAD-GROUP`、
  `*STLDCASE`、`*USE-STLD` 与 `*BEAMLOAD` UNILOAD（保留 GX/GY/GZ/LX/LY/LZ
  方向和梯形 q1/q2）。ANSYS/Abaqus 文件头与 `export_all()` warnings 明示
  MCT 已写 `*BEAMLOAD`、ANSYS/Abaqus 当前不生成分布单元荷载。
* `mct_io.read_mct_text()` 对无 `*STAGE` 的 MCT 不再把 `*BEAMLOAD`/
  `*SELFWEIGHT` 折算为等效节点力，而是保留 `StageElemLoad3D` /
  `StageGravity3D` 原生上下文。旧折算路径位移虽对，但求解器不知道节点力来自
  分布荷载，杆端内力会把 `K·u` 当实际内力、少扣固端力：实测梯形两单元悬臂
  端位移相同 `-0.00258 m`，杆端剪力/弯矩却相差 1700 N·m 量级。保留原生上下文
  后位移与六分量同时正确；独立工具 `mct_load_transfer.py` 保留给显式折算调用。

验证：

* 新增 `cases/verify_mct_beamload_export.py` 本机 **18/18** / 无内核 **13/13**：
  覆盖顶层区间+梯形 `ElemLoad3D`、局部方向 LY、`write_mct` 与
  `write_midas_file(canonical)`、阶段 `elem_loads` 累加与节点/单元 `unloads`、
  阶段重力/自重告警、TRUSS 分布荷载拒绝、ANSYS/Abaqus 注释/warnings 与零污染。
* 真实 FEM-Eigen 3D：两单元 4 m 悬臂每单元 GZ/LY 分别 `-1000→-2000 N/m`，
  原模型与 MCT 往返模型端挠度均 `-0.00258 m`，与虚功分段梯形闭式解一致；
  MY 释放梁往返位移与六分量差异均为 0；阶段分布荷载累加/卸荷后原阶段模型与
  静态 MCT 往返 `disp_diff=0`、`beam_diff=3.64e-12`。
* 本地真实归档回写：`t_composite.mct` 导入后再导出得到 20 条净 `-40000 N/m`
  `*BEAMLOAD`（SW+WET1+DL2 合计），`cfst_2span_A.mct` 得到 60 条；重读后与原
  阶段模型求解对比分别 `disp_diff=0/beam_diff=0` 与
  `disp_diff=4.05e-18/beam_diff=0`。该检查只证明静态汇总导出与 FEM 自洽，
  不替代 Midas 本体分析。
* `verify_mct_io.py` **91/91**、`verify_export_formats.py` **34/34**、
  `cases/verify_mct_load_transfer.py` **23/23**、`cases/verify_mct_stage.py` **31/31**、
  `cases/verify_mct_discrete_roundtrip.py` **22/22**、
  `cases/verify_mct_export_support_release.py` **8/8**、
  `cases/verify_nonstage_static_3d.py` **7/7** 保持通过。

边界：导出仍是**静态单工况汇总**，不回写完整 `*STAGE` 序列；阶段重力/自重
`*STAGE_GRAVITY`/`*STAGE_SELF_WEIGHT` 未折算进静态导出，显式 warning；
`*BEAMLOAD` 只导出 BEAM/BEAM7，TRUSS/CABLE 分布荷载不入文件；
不宣称 Midas 本体逐值复跑。

## 81. MCT 温度荷载 `*SYSTEMPER` / `*ELTEMPER` / `*THERGRAD` 导入导出（2026-12-22）

第 107 批把已有 FEM-Eigen 3D 温度求解与 Midas MCT 温度荷载接通：

* `mct_io._parse_materials()` 现返回材料 `THERMAL`（热膨胀系数 α），
  `_apply_thermal_alpha()` 将其写入 `RealConst3D.ALPHA`；同一实常数被不同 α
  材料共用时改为逐单元 `Element3D.alpha`，避免静默覆盖。
* `_parse_initial_temperature()` 按实测新旧两种 `*STRUCTYPE` 位置读取初始温度；
  `*SYSTEMPER` / `*ELTEMPER` 的最终温度按 `final − initial` 转为 FEM 温差。
  `*THERGRAD` 的 TZ 本身就是上下缘温差，直接映射为 BEAM 的 GRADIENT；
  `bUSEHZ=NO` 使用显式 HZ，`bUSEHZ=YES` 从 VALUE 纤维线/PSC 线或 DBUSER SB
  尺寸恢复截面高度并写入 `Element3D.h`；恢复不出时显式 loss，不猜 H。
* 纯温度 MCT 保留顶层 `uniform_temperature` / `element_temperatures`；静态
  CONLOAD/BEAMLOAD/自重与温度同时存在时，温度写入单阶段原生
  `Stage3D.uniform_temperature` / `element_temperatures`，避免与顶层温度段互斥。
* `export_formats._collect_temperatures()` 从顶层或阶段增量汇总均匀/逐单元温度；
  材料 `thermal_expansion` 从 `RealConst3D.ALPHA`（及单元覆盖）导出。MCT 写出器
  使用独立 `TEMP, T` 工况及 `*SYSTEMPER` / `*ELTEMPER` / `*THERGRAD`；当全局
  均温与逐单元 UNIFORM 同时存在时，归一化为全连续单元的 `*ELTEMPER`，避免
  Midas 对 SYSTEMPER/ELTEMPER 的覆盖歧义。
* 显式边界：`*NDTEMPER`（节点温度）、`*BSTEMPER`（多点截面温度）、多温度工况、
  `SYSTEMPER+ELTEMPER` 同工况混用、THERGRAD 板单元/非零 TY/未知截面高度、
  `*STAGE`+温度组激活均进入 losses，不静默降阶或猜 Midas 语义。

验证：

* 新增 `cases/verify_mct_temperature.py` 本机 **22/22** / 无内核 **19/19**：
  SYSTEMPER/初始温度换算、ELTEMPER、THERGRAD bUSEHZ=NO/YES、SYSTEMPER+THERGRAD、
  独立 TEMP 工况与材料 THERMAL、全局均温+单元覆盖导出消歧、静态荷载+温度混合、
  多工况/混用/NDTEMPER/BSTEMPER/板/TY/未知 H/STAGE 负例与零污染。
* 真实 FEM-Eigen 3D 固定梁（E=2e11、A=0.01、α=1.2e-5、ΔT=20℃、H=1m）：
  均匀升温轴力 `N=-EAαΔT=-480000 N`；梯度端矩 `My=-EIyαΔT/H=-4800 N·m`；
  两者组合同时命中；原 MCT 与导出→回读 MCT 求解结果一致。
* `verify_mct_io.py` **91/91**、`verify_export_formats.py` **34/34**、
  `cases/verify_midas_temp_3d.py` **19/19**、模型文档 **56/56**、
  工作台 **83/83** 保持通过。

边界：MCT 温度仅覆盖无阶段单工况的均匀/逐单元均匀与 BEAM 局部 z 向线性梯度；
不还原 `*STAGE` 内温度组激活、节点温度、多点梁截面温度或规范多折线 `*TEMP_PROFILE`
到 Midas 的降阶；Midas 本体温度工况仍以既有 `/db/ETMP`/`/db/GTMP` 证据为准，
本批 MCT 输出不宣称未经 Midas 本体复跑逐值一致。

## 82. MCT 钢束 `*TDN-PROPERTY` / `*TDN-PROFILE` / `*TDN-PRESTRESS` 直线束导入（2026-12-22）

第 108 批将 Midas MCT 的钢束属性、线形与张拉荷载接入 FEM-Eigen 3D 等效预应力链。
字段口径按 Midas MCT Quick Reference / Civil NX 实际导出核对，不外推未确认语义：

* `*TDN-PROPERTY` 同时存在旧版 13 列与 Civil NX 25 列：25 列在 DIA 与 RC 之间多出
  RM，并在后部给出 FPK；两者 RC/FF/WF/US/YS/LT/ASB/ASE 下标不同，必须按列位分流，
  同时兼容省略行尾默认的 14 列 Civil NX 行。AREA×L²→m²，US/YS/FPK×F/L²→Pa，
  fpk 优先取 FPK、其次 US、再 YS；腱材弹模 Ep 取 MATL 指向的 MCT 材料 E。
* `*TDN-PROFILE` 按 `NAME=` 分块：本批只接收 STRAIGHT 参考轴、AXIS=X、XAR_ANGLE=0、
  GR_ANGLE=0、IP 任意平移、y 恒定且 x 严格递增的 3D 共线 SPLINE（2 点或共线多点），
  经 `TendonDef(POLYLINE)` + `prestress_profile_kwargs()` 采样为逐梁节点 PROFILE。
  CURVE、2D、ROUND、非共线 SPLINE、x 非递增、横桥向变位、非零旋转、BEGIN/END 非零、
  LENGOPT=AUTO、传递长度、bTP/rNUM 典型束复制、脱粘段、固定切线/半径等均逐束进入
  losses，不静默拍平或丢几何。
* `*TDN-PRESTRESS` 解析 STRESS/FORCE、JACKING、BEGIN/END、注浆阶段与组。两端数值
  相等时分别按 `P=σ·Ap` 或文件力单位直接转 N；两端不等或单端张拉显式 loss（FEM
  等效荷载只有一个恒定 P，不能表达沿程摩擦衰减）。施工阶段 MCT 与 `*TDN-*` 同文件
  时显式 loss，避免把张拉荷载错误并入单阶段。
* 可导入钢束同时生成 Python 侧 `TendonDef` 与 `Stage3D.prestress`，与顶层静态荷载
  （节点力/梁载/自重）或温度共用自动补建的全激活单阶段；`MctImport.summary()` 增加
  tendons/stage_prestress 计数。`export_formats.to_canonical()` 对当前尚未写出的
  钢束/预应力显式 warning，防止 MCT 往返静默丢预加力。

验证：

* 新增 `cases/verify_mct_tendon.py` 本机 **45/45** / 无内核 **40/40**：旧 13 列与
  Civil NX 25 列（含显式 FPK、省略行尾 14 列）、N/M/KN,M/N,MM 单位换算、IP 平移、
  多点共线、STRESS/FORCE、静态荷载与温度共存、13 类不可表达 profile、两端不等/单端
  张拉、混入不支持束时的 ordinal 连续性、STAGE+TDN、坏引用/非法数值 errors 及零污染。
* 真实 FEM-Eigen 3D 直线束（P=1e6 N、e=-0.2 m、L=10 m、EI=2e9 N·m²）：
  端部 `N=-1e6 N`、全梁 `My=+2e5 N·m`、跨中上拱 `P|e|L²/(8EI)=0.00125 m`、
  中点轴缩 `-PL/(2EA)=-0.00025 m`、`Pe=1e6 N`；KN,M 同解；CONLOAD -1000 N 与
  钢束位移严格叠加为 `0.00123958333 m`；同批 PSC 信息表给出 Ap=1000 mm²、
  Pe=1000 kN、σpe=1000 MPa、0.75fpk=1395 MPa。
* 本地归档 `out/midas_ext/t_beam_30m.mct` 实测导入无错：25 条 `TendonDef` + 25 条
  `Prestress3D`，每束 P=1,757,700 N（1395 MPa × 1260 mm²）；真实 3D 求解相对
  无钢束模型轴力从 0 变为 -8,788,500 N、跨中竖向位移增量 +0.032871 m，
  `validate_model_3d()` 无错，PSC 表 25 行。原 MCT 的唯一 TDN loss 为明确声明的
  孔道摩阻/锚固回缩/松弛/注浆边界，不再出现未识别段或“钢束形状未还原”。
* `verify_mct_io.py` **91/91**、`verify_export_formats.py` **34/34**、
  `cases/verify_midas_feature_gap.py` **69/69**、能力矩阵 **453/453**、
  对拍报告 **346/346**、模型文档 **56/56**、工作台 **83/83** 保持通过。

边界：本批仅覆盖非施工阶段直线内部钢束，采用恒定 P 等效荷载；不还原孔道摩阻、
锚具回缩、松弛、张拉顺序/沿程应力分布、注浆阶段、典型束复制、脱粘或非共线曲线束；
暂不支持 MCT `*TDN-*` 导出和阶段张拉映射，不建立真实钢束单元，不自动判定承载力/
裂缝，也不宣称与 Midas 本体逐值复跑一致。

## 83. MCT 直线钢束 `*TDN-PROPERTY` / `*TDN-PROFILE` / `*TDN-PRESTRESS` 导出往返（2026-12-22）

第 109 批把第 108 批的 MCT 钢束导入补成可核验的导出往返，仍坚持“不静默降阶”：

* `export_formats.to_canonical()` 新增 `tendons`、`loads.prestress` 与
  `prestress_context`：保留每条 `TendonDef` 的几何/`Ap`/`fpk`/`Ep`/`stage`/`ordinal`，
  以及各阶段 `Prestress3D` 的 `elems`/`P`/`profile`/`loss`/`loss_ref`/`Ap`/`fpk`。
  旧 canonical 不含这些键时 MCT 写出器按空处理。
* `mct_io._mct_tendon_export()` 仅导出单阶段、无放张/重张生命周期、`loss=1` 且
  `loss_ref=0` 的直线内部钢束：要求 `TendonDef` 为 POLYLINE，控制点 x 严格递增、
  横桥向 y 恒定、控制点共线，`Prestress3D` 与 `TendonDef` 的 stage/ordinal、P、
  逐节点 PROFILE 与 ELEM 梁链一致，且 Ap/fpk/Ep 合法。通过后写 25 列
  `*TDN-PROPERTY`、共线 SPLINE `*TDN-PROFILE`、`FORCE / JACKING=BOTH` 的
  `*TDN-PRESTRESS`，声明 `PS` 工况/`PSG` 荷载组（冲突自动改 `PS2`/`PSG2`）。
* 没有匹配腱材 E 时，写出器新增仅被 `*TDN-PROPERTY` 引用的 MCT 材料，并给出
  明确 warning；结构单元仍只引用原 canonical 材料。曲线/PARABOLIC、非共线、
  PROFILE 或 P 不一致、总损失/loss_ref、生命周期、多阶段、缺 TendonDef 或阶段束、
  缺单元等均逐条 warning 拒绝导出钢束，不静默丢载荷或改控制张拉力。
* `export_all()` 新增 ANSYS/Abaqus 不生成预应力钢束的显式 warning；MCT 文件写
  `*LOAD-GROUP`、`*STLDCASE`、`*USE-STLD`、`*TDN-PROPERTY`、`*TDN-PROFILE`、
  `*TDN-PRESTRESS`。

验证：

* 新增 `cases/verify_mct_tendon_export.py` 本机 **27/27** / 无内核 **24/24**：
  canonical 扩展、直束导出/回读、PS/PSG 与冲突改名、无匹配腱材补写、静态+温度+钢束
  单阶段共存、多束属性去重、export_all、旧 canonical 兼容、零污染，以及 11 类不可
  表达语义的 warning 拒导。
* 真实 FEM-Eigen 3D 对拍原模型与 MCT 往返模型（纯钢束、CONLOAD+钢束、补腱材）
  位移和梁端六分量差均为 0；闭式 `dz=0.00125 m`、`N=-1e6 N`、`My=+2e5 N·m`。
* 本地归档 `t_beam_30m.mct`：25 束导出再回读，P 全部保持 1,757,700 N，预压上拱
  增量差 3e-8 m、轴力差 0；原 MCT 静态阶段重力不纳入静态导出的既有边界保持不变。
* `cases/verify_mct_tendon.py` **45/45**、`verify_mct_io.py` **91/91**、
  `verify_export_formats.py` **34/34**、MCT 阶段 **31/31**、离散单元 **22/22**、
  梁载往返 **18/18**、温度 **22/22**、能力矩阵 **455/455**、Midas 差距 **70/70**、
  对拍报告 **346/346**、模型文档 **56/56**、工作台 **83/83** 保持通过。

边界：导出只覆盖单阶段直线内部钢束与恒定 FORCE 等效张拉，`*TDN-PROPERTY` 规范化为
INTERNAL/POST、FF/WF/ASB/ASE/RC=0；不还原孔道摩阻/锚固回缩/松弛、生命周期/阶段
张拉、曲线束、脱粘或真实钢束单元，不自动判定承载力/裂缝，也不宣称与 Midas 本体
逐值复跑一致。

## 84. MCT 支座强制位移 `*SPDISP` 导入导出（2026-12-23）

第 110 批补齐 Midas Civil 的支座强制位移：FEM-Eigen 3D 已支持
`Boundary3D.value` → `*BOUNDARY` 第三列，但 MCT 导入此前只读 `*CONSTRAINT`，把
`*SPDISP` 当未识别段；导出则直接告警不写沉降。本批接通全局坐标、单荷载工况的
`*SPDISP` 往返，并把不能等价表达的组合显式登记为 losses/errors。

* `mct_io._parse_mct_spdisp()` 解析 `NODE_LIST, FLAG, Dx, Dy, Dz, Rx, Ry, Rz, GROUP`：
  校验节点、六位 `0/1` FLAG 与六个有限位移；平动按文件长度单位换算到 m，转动保持
  rad；`FLAG=000000` 为无操作，FLAG 未启用却输入非零位移时整行进入 losses。
* 按 Midas 语义，被 FLAG 指定的自由度即使未出现在 `*CONSTRAINT` 也自动成为刚性
  支承；与既有 `*CONSTRAINT` 合并后按值拆为连续同值的 `Boundary3D.value` 区间，
  不产生重复约束告警。
* 多 `*USE-STLD` 工况含 `*SPDISP`、`*STAGE`+`*SPDISP`、`*LOCALAXIS`+`*SPDISP`、与
  `*SPRING` 同节点同 DOF 重叠均显式进入 losses；同节点同 DOF 不同值进入 errors，
  完全相同重复定义可合并。
* `mct_io._mct_rigid_boundaries()` 与 `write_mct_from_canonical()` 导出时：全零刚性
  边界保持旧 `*CONSTRAINT` 输出逐行不变；含任意非零位移的节点将其全部刚性自由度
  （含同列 0 值）合并写一条 `*SPDISP`，避免在 `*CONSTRAINT` 重复；纯沉降模型也会
  声明 `*STLDCASE`/`*USE-STLD`，与 `*CONLOAD`/`*BEAMLOAD`/自重/温度/预应力共存时
  沿用同一静态工况。
* `export_formats.to_canonical()` 统计非零刚性边界，不再把纯沉降模型误报为“无荷载”，
  并明示 MCT 写 `*CONSTRAINT/*SPDISP`、ANSYS/Abaqus 按 `D/*Boundary` 写出边界位移。

验证：

* 新增 `cases/verify_mct_spdisp.py` 本机 **31/31** / 无内核 **27/27**：覆盖自动补支承、
  区间拆合与合并、N/M 与 N/MM 平移/转动单位、FLAG 误用、多工况、冲突重复、
  `*STAGE`/`*LOCALAXIS`/弹簧重叠、零污染、纯沉降/CLOAD/BEAMLOAD 导出与回读。
* 真实 FEM-Eigen 3D 两单元 10 m 悬臂端强制 `Uz=-0.005 m`（EA=2e10 N、EI=2e9 N·m²）：
  端/中位移 `-0.005/-0.0015625 m`、端转角 `+0.00075 rad`、固定端 `Vz=+30000 N`、
  `My=+300000 N·m` 均命中闭式解；原模型与 MCT 往返模型、`CLOAD+SPDISP` 同工况往返
  位移与梁端六分量差均为 0。
* `verify_mct_io.py` **91/91**、`verify_export_formats.py` **34/34**、MCT 阶段 **31/31**、
  离散单元 **22/22**、梁载往返 **18/18**、温度 **22/22**、钢束导入 **45/45**、钢束导出
  **27/27**、能力矩阵 **457/457**、Midas 差距 **71/71**、对拍报告 **346/346**、模型
  文档 **56/56**、工作台 **83/83** 保持通过。

边界：仅全局坐标、单个荷载工况的 `*SPDISP`；不还原 `*LOCALAXIS` 局部方向、`*STAGE`
施工阶段强制位移/支座组激活、弹性支承与同自由度强制位移组合、多强制位移工况或
Midas `SM-GROUP`/`SMLDCASE` 支座沉降组，不宣称与 Midas 本体逐值复跑一致，不自动
判定承载力或裂缝。

## 85. MCT `*STAGE` 施工阶段导出回写（2026-12-23）

第 111 批把第 104 批的 MCT `*STAGE` 导入补成可核验的导出往返，使多阶段线性非时变
模型不再在导出时被折叠成静态单工况（丢失阶段顺序、钝化与边界启停）。仍坚持不能
等价表达的阶段语义显式回退并告警，不静默降阶。

* `export_formats._collect_stages()` 将 `Stage3D` 原样整理为 canonical `stages`，保留
  id、activate/deactivate、增量节点力、`StageElemLoad3D`、removed/added boundaries，
  以及 unloads/gravity/temperature/prestress/time 等不支持特征标志。
* `mct_io._mct_stage_export()` 仅对多阶段（≥2）线性非时变可表达子集写出：
  * 结构组 `*GROUP`：按累计激活集归一化每阶段新增激活（AE<n>）与实际钝化（DE<n>），
    阶段块写 `AELEM=AE<n>, 0` / `DELEM=DE<n>, 0`；
  * 阶段荷载：每阶段增量节点力按节点聚合为六分量 `*CONLOAD`，增量单元分布荷载按
    (方向,q1,q2) 合并为 `*BEAMLOAD` 范围行；每阶段独立 `*LOAD-GROUP`/`*STLDCASE`
    （`S<n>_L, CS`）和 `*USE-STLD`，阶段块写 `ALOAD=S<n>_L, FIRST`；
  * 边界组 `*BNDR-GROUP`：全零基础刚性约束按节点统计逐阶段活跃掩码，同节点所有 DOF
    排程一致才生成 `BG<n>`，在阶段切换处写 `ABNDR`/`DBNDR`；始终活跃约束留空组；
  * `*STAGE` 按顺序写 `NAME=CS1..CSk, 0, YES, YES, NO, 5`，duration 0 不做时变。
* 单阶段模型保持旧静态导出逐行不变（不写 `*STAGE`）。
* 卸荷、阶段重力/自重、阶段温度、龄期/徐变/CE 覆盖、阶段新增支座、支座强制位移、
  钢束/预应力、非 BEAM 分布荷载、未激活节点荷载、同节点不同 DOF 启停均不写
  `*STAGE`，回退静态汇总并追加 `MCT 未写 *STAGE（原因）` 告警。
* **真实对拍发现并已拦截的语义陷阱**：钝化后再激活同一单元（或节点退出后再接入）
  时，Midas `ALOAD` 持久荷载组会在重入时再次施加历史荷载，而 FEM 线性阶段按增量
  求解，二者不等价；导出器检测到再激活/节点重入即显式回退静态汇总并告警，不做
  静默近似。

验证：

* 新增 `cases/verify_mct_stage_export.py` 本机 **33/33** / 无内核 **26/26**：覆盖
  canonical stages、单阶段零污染、多阶段写出格式、钝化、无荷载阶段、13 类不支持/重入
  回退，以及第 104 批 4 个真实 MCT 阶段样例（P+Q+自重/DLOAD、边界组、延迟激活、
  重叠荷载组）导入→回写→再读逐阶段等价。
* 真实 FEM-Eigen 3D：两阶段线性叠加命中 `-P L³/(3EI)` 与 `-(P1+P2)L³/(3EI)`；
  边界启停命中 `u_p,u_p,2u_p`；延迟单元激活+阶段单元荷载、单调钝化、综合三阶段
  模型经 MCT 往返后的位移与梁端六分量差均为 0。
* `verify_mct_io.py` 的阶段断言同步更新为真实 `*STAGE` 往返后仍 **91/91**；
  `verify_export_formats.py` **34/34**、MCT 阶段 **31/31**、离散单元 **22/22**、梁载
  **18/18**、温度 **22/22**、钢束导入 **45/45**、钢束导出 **27/27**、SPDISP **31/31**、
  能力矩阵 **459/459**、Midas 差距 **72/72**、对拍报告 **346/346**、模型文档
  **56/56**、工作台 **83/83** 保持通过。

边界：仅多阶段线性非时变子集；不还原 `*CPOSECT4CS` 组合截面形成、时变/非线性
阶段、`*STAGE-CTRL`、阶段卸荷/重力/温度/预应力、钝化后再激活或节点重入，不宣称
与 Midas 本体逐值复跑一致，不自动判定承载力或裂缝。

## 86. MCT `*RIGIDLINK` 主从刚体约束导出回写（2026-12-23）

第 112 批把第 97 批的 MCT `*RIGIDLINK` 导入补成可核验的导出往返：刚接仍用
小位移罚函数 `*CE`（`u_s = u_m + θ×r`、`θ_s = θ_m`）求解，但仅在 CE 带有可信来源
且与当前节点坐标重新计算一致时，才回写 `*RIGIDLINK`，避免把 `*OFFSET` 刚域、
`*ELASTICLINK RIGID` 或一般约束方程猜成刚接。

* `model_spec_3d.ConstraintEquation3D` 新增 `source` 字段（`exclude=True`、`repr=False`），
  只驻内存，不写 `.dat`、不进 `model_dump_json()`；`FEMConstraint` 增加可选 `source`，
  `LinkTransfer.apply()` 原样透传。
* `mct_io._parse_rigidlinks()` 为每行 `M-NODE, DOF, S-NODE LIST, GROUP` 生成的每条 CE
  记录 `{"kind":"mct_rigidlink","row":k,"master":m,"dof":六位规范化,
  "slaves":[...],"group":...}`；支持 `110001`、`1000` 等 DOF 写法与 `3to4` 从节点列表。
* `export_formats._collect_rigid_links()` 按行分组，使用当前节点坐标调用
  `rigid_link_equations()` 重算期望 CE，按项集合、系数与常量逐条比对现有 CE；全部
  匹配才写入 `canonical["rigid_links"]`。改 CE 系数、改节点坐标、删 CE、来源元数据
  不一致或不完整均拒绝回写该行并给中文告警；剩余无法映射 CE 继续按原边界告警。
* `write_mct_from_canonical()` 校验 `master/dof/slaves/group` 后写 `*RIGIDLINK`；
  非法 canonical 条目（主从不合法、坏 DOF、未知节点）逐条告警不写出。
* `export_all()` 明示 N 条 `*RIGIDLINK` 已写 MCT、ANSYS/Abaqus 不生成刚体主从约束；
  ANSYS/Abaqus 文件内同步写 `*RIGIDLINK` 未导出警告注释。
* 同时修正第 97 批 `verify_mct_rigidlink.py` KN,MM 夹具的 E 值：`200 kN/mm² = 2e11 Pa`
  （原 `2e5` 表示 2e14 Pa，使位移缩小 1000 倍）。

验证：

* 新增 `cases/verify_mct_rigidlink_export.py` 本机 **23/23** / 无内核 **20/20**：
  全 3D/平面 `110001`/仅平动 `1000→001000`/仅转动/多从节点 `3to4`/组名、N,M 与
  KN,MM 往返、零污染、`model_copy` 保留与 `.dat`/JSON 不泄漏；`*OFFSET`、
  `*ELASTICLINK RIGID`、去标记 CE 均不误判；改坐标/改 CE/删 CE/非法 canonical 均拒写；
  `export_all` 与 ANSYS/Abaqus 告警可核对。
* 真实 FEM-Eigen 3D 悬臂 10 m + 末端 1 m 刚臂：主节点 `u=-0.0191667 m`、
  `ry=0.003 rad` 命中闭式解，从节点满足 `u_s=u_m+θ×r`、`θ_s=θ_m`；原模型与
  MCT 往返模型位移/六分量差 0；KN,MM 导入→导出 N,M→回读求解命中同一闭式解，
  与原模型位移差 0。
* `cases/verify_mct_rigidlink.py` **13/13**、`cases/verify_mct_offset.py` **9/9**、
  `cases/verify_mct_elasticlink.py` **9/9**、`cases/verify_mct_discrete_roundtrip.py`
  **22/22**、`cases/verify_mct_export_support_release.py` **8/8**、`verify_mct_io.py`
  **91/91**、`verify_export_formats.py` **34/34**、3D 键位 **45/45**、能力矩阵
  **461/461**、Midas 差距 **73/73**、对拍报告 **346/346**、模型文档 **56/56**、
  工作台 **83/83** 保持通过。

边界：仅支持 MCT 导入来源或显式携带同格式 `source` 元数据的刚接；来源元数据仅驻
内存，经 JSON 序列化后丢失；不回写大转动/随动刚臂、`*OFFSET`、`*ELASTICLINK RIGID`
或一般 CE，不宣称与 Midas 本体逐值复跑一致。

## 87. MCT `*OFFSET` 梁端刚域/节点偏心导出回写（2026-12-23）

第 113 批把第 101 批的 MCT `*OFFSET` 导入补成可核验的导出往返：FEM 仍以“缩短后的
短梁 + 6/12 条刚体 CE”求解；导出时仅在来源元数据、当前节点坐标、梁端点和 CE 均
一致且偏移节点无外部引用时，才移除临时偏移节点、还原原始梁端点并写回 `*OFFSET`。

* `model_spec_3d.Element3D` 新增仅内存 `source`（`exclude=True`、`repr=False`），
  不写 `.dat`、不进 JSON；`beam_offset_to_fem()` 将来源元数据写入每条刚域 CE。
* `mct_io._parse_offsets()` 记录每单元 `{"kind":"mct_offset","elem":eid,
  "type":"GLOBAL/ELEMENT/LOCAL","orig_n1":...,"orig_n2":...,"offset_n1":...,
  "offset_n2":...,"vi":[...],"vj":[...],"di":...,"dj":...,"group":...}`，
  支持 GLOBAL 六分量、ELEMENT/LOCAL 标量、单端/双端，保留组名与类型。
* `export_formats._collect_offsets()` 验证：单元仍为 BEAM、当前端点与元数据一致、
  原始/偏移节点存在且不重合（坐标按原节点+向量校验）、ELEMENT/LOCAL 标量与向量
  一致、6/12 条 CE 与 `beam_offset_to_fem()` 重算一致；并确认偏移节点不被其他
  单元、节点/阶段荷载、边界/弹簧、节点质量、弹性连接、刚体连接或其他 CE 引用。
  任一不满足即拒绝该刚域回写并给中文告警；未映射 CE 继续走通用告警。
* `to_canonical()` 新增 `beam_offsets`，并在 `remaining_ces` 中扣除 rigidlink 与
  offset 已表达 CE；`write_mct_from_canonical()` 校验后输出 `*OFFSET`，写
  `*NODE`/`*ELEMENT` 时移除偏移节点并将梁端点还原为原始主节点；非法 canonical
  条目逐条拒写。含 `*OFFSET` 的多阶段模型显式回退静态并告警，`export_all()` 与
  ANSYS/Abaqus 文件明示不生成刚域刚臂。
* 与 `*FRAME-RLS` 可在同一模型共存导出/回读；第 112 批 `*RIGIDLINK` 回归同步验证
  `*OFFSET` CE 不再被误判为刚接，而是由 `*OFFSET` 独立回写。

验证：

* 新增 `cases/verify_mct_offset_export.py` 本机 **33/33** / 无内核 **29/29**：
  GLOBAL/ELEMENT/LOCAL、单/双端偏移、组名、N,M 与 KN,MM、重复往返幂等、与
  `*FRAME-RLS` 共存、无/零偏移零污染、去标记不误判；改原节点/偏移节点坐标、
  改/删 CE、改单元端点、篡改标量、偏移节点被其他单元/荷载/CE 引用及非法 canonical
  逐项拒写并告警。
* 真实 FEM-Eigen 3D 偏移悬臂（刚域 2 m）：挠度命中 `-P(L-2)³/(3EI)=-0.0085333 m`、
  固定端 `My=8000 N·m`、自由端 `My≈0`；ELEMENT/GLOBAL 原模型与 MCT 往返位移、
  梁端六分量差均为 0，双端偏移往返差 0，KN,MM 导入后导出 N,M 回读求解同解。
* `cases/verify_mct_offset.py` **9/9**、`cases/verify_mct_rigidlink.py` **13/13**、
  `cases/verify_mct_rigidlink_export.py` **23/23**、`cases/verify_mct_elasticlink.py`
  **9/9**、`verify_mct_io.py` **91/91**、`verify_export_formats.py` **34/34**、
  能力矩阵 **463/463**、Midas 差距 **74/74**、对拍报告 **346/346**、模型文档
  **56/56**、工作台 **83/83** 保持通过。

边界：仅支持 MCT 导入来源或显式携带同格式 `source` 元数据的刚域；来源元数据仅驻
内存，经 JSON 序列化后丢失；不回写大转动/随动刚域、与阶段/预应力叠加，不宣称与
Midas 本体逐值复跑一致。

## 88. MCT `*ELASTICLINK` GEN/RIGID 导出回写（2026-12-23）

第 114 批把第 99 批的 `*ELASTICLINK` 导入补成可核验的导出往返：既有普通 SPRING→
`*ELASTICLINK GEN` 聚合路径保持不变，同时为导入来源保留 iLINK、GEN/RIGID、R_SD、
刚度、DR 与组名；只有 SPRING/CE 仍与元数据一致时才按原行回写，避免把改过的弹簧
或 CE 静默写错。

* `FEMSpring` 新增仅内存 `source`，`LinkTransfer.apply()` 写入 `Element3D.source`；
  `elastic_link_to_fem(..., source=...)` 将来源附到生成的所有 SPRING 与等自由度 CE。
* `mct_io._parse_elasticlinks()` 记录每行 `{"kind":"mct_elasticlink","row":k,
  "link_id":iLINK或None,"node_i":...,"node_j":...,"link":"GEN/RIGID",
  "rigid":六位,"stiffness":换算后SI六项,"dry":...,"drz":...,"group":...}`；
  支持真实 21 字段与旧无 iLINK 格式，TENS/COMP、非零 ANGLE、bSHEAR=YES 仍显式拒绝。
* `export_formats._collect_elastic_links()` 按 row 校验节点、类型、刚度与 R_SD 后，
  逐个自由度核对 SPRING（节点/edof/刚度）与 CE（`u_i−u_j=0`）；有效行写入
  `canonical["mct_elastic_links"]`，未覆盖的普通 SPRING 聚合为
  `elastic_links_untagged`，既有 `elastic_links` 聚合原样保留以兼容旧后端。改/删
  SPRING 或 CE、元数据冲突/组名不一致、RIGID 带刚度均拒写并告警。
* `write_mct_from_canonical()` 优先写精确 `mct_elastic_links`（保留/补唯一 iLINK、
  GEN/RIGID、R_SD、刚度、DR、组名），再写未标记弹簧的旧式 GEN 聚合；旧 canonical
  缺新键时按旧 `elastic_links` 行为。非法精确条目逐条告警不写出。
* `export_all()` 与 ANSYS/Abaqus 文件对含刚性自由度的 ELNK 明示未导出；第 112 批
  `*RIGIDLINK` 守卫同步更新：ELNK RIGID 不再期待通用未映射 CE 告警，而由
  `*ELASTICLINK RIGID` 独立回写。

验证：

* 新增 `cases/verify_mct_elasticlink_export.py` 本机 **37/37** / 无内核 **34/34**：
  GEN 21 字段、RIGID、GEN R_SDx=YES、混合 GEN（SDx 刚度+SRx 刚性同处一行）、同一
  节点对两行 GEN 独立保留、旧无 iLINK 自动补号、KN,MM 导出 N,M、旧 `elastic_links`
  聚合兼容、去标记普通 SPRING 旧汇总、零污染、改/删 SPRING 或 CE、来源不一致、
  RIGID 带刚度、非法 canonical、`*RIGIDLINK`/`*OFFSET` 不误判、export_all 与
  ANSYS/Abaqus 告警。
* 真实 FEM-Eigen 3D：TRUSS+GEN 弹簧位移 `P/(EA/L+k)=2.5e-7 m`、RIGID ELNK 悬臂
  `-PL³/(3EI)=-0.0166667 m` 且主从节点 6 DOF 位移相等；原模型与 MCT 往返位移、
  六分量差均为 0；KN,MM 导出 N,M 再回读求解 `2.5e-7 m` 且往返差 0。
* `cases/verify_mct_elasticlink.py` **9/9**、`cases/verify_mct_rigidlink_export.py`
  **23/23**、`cases/verify_mct_offset_export.py` **33/33**、
  `cases/verify_mct_discrete_roundtrip.py` **22/22**、`verify_mct_io.py` **91/91**、
  `verify_export_formats.py` **34/34**、能力矩阵 **465/465**、Midas 差距 **75/75**、
  对拍报告 **346/346**、模型文档 **56/56**、工作台 **83/83** 保持通过。

边界：仅支持 MCT 导入来源或显式同格式 `source` 元数据的 GEN/RIGID 连接；来源仅驻
内存，经 JSON 序列化后丢失；不还原 TENS/COMP 非线性连接、非零 ANGLE、bSHEAR=YES、
多自由度耦合或 Midas 本体逐值复跑。

## 89. MCT `*ELASTICLINK` TENS/COMP 单向连接活动集与导出回写（2026-12-23）

第 115 批把第 99/114 批的 TENS/COMP 显式拒绝边界升级为可求解、可回写的闭环。
FEM-Eigen 内核仍只有线性 SPRING，本批不改内核，沿用 `midas_tenscomp.py` 的活动集
迭代：TENS 仅在伸长 `g>tol` 激活，COMP 仅在压缩 `g<-tol` 激活，集合稳定后输出
最终结果，历史与伸长量写入 `SolveResult`。

* `mct_io._parse_elasticlinks()` 消费真实 21 字段 `TENS/COMP`：校验节点、
  ANGLE=0、R_SD 全 NO、bSHEAR=NO、DRy=DRz=0、恰好一个正刚度自由度；平动/转动
  刚度按 `force/length`、`force×length` 换算到 SI，保留 iLINK、组名、行序和原类型。
  与源文件 `*STAGE` 组合显式进入 errors；旧短格式、多自由度、刚性、剪切位置、
  角度、负刚度均拒绝。
* `ModelSpec3D.mct_tenscomp_links` 仅保存内存元数据（`exclude=True`、`repr=False`），
  `validate_model_3d()` 复验；含元数据的模型直接 `to_dat()` 显式拒绝，避免把单向
  连接静默导出成双向线性弹簧。`midas_tenscomp.active_model()` 补 SPRING 类型/阶段
  ACTIVE 列表；`solver_3d._run_grillage_tenscomp()` 每轮调用真实
  `example_3d_grillage.exe`，最终 result/dat 取稳定活动集，并记录轮数、激活单元、
  连接映射、伸长量和历史。多阶段、BEAM7、索承或其它注册路由显式拒绝。
* `export_formats._collect_elastic_links()` 把有效 TENS/COMP 行并入 canonical
  `mct_elastic_links`（按原 row 与 GEN/RIGID 排序），`write_mct_from_canonical()`
  写回原 iLINK/节点/类型/6 位 R_SD/6 刚度/DR/组名，支持与 GEN 混合及 KN,MM→N,M；
  非法 canonical 条目拒写告警。ANSYS/Abaqus 文件/warnings 明示不生成非线性连接。
  界面在直接 `.dat` 下载被拒绝时给出活动集说明，并提示 JSON 工程不保存仅内存元数据。

验证：新增 `cases/verify_mct_tenscomp.py` 本机 **31/31** / 无内核 CI **23/23**；
基准 `EA/L=1e4 N/m`、`k1=1e5 N/m`、`P=3000 N`：TENS 拉 `u=0.0272727 m`（1 轮），
压 `u=-0.3 m`（2 轮脱开）；COMP 压 `-0.0272727 m`、拉 `0.3 m`；GEN 背景弹簧
`5e4 N/m` + TENS 并联受拉 `0.01875 m`、受压脱开 `-0.05 m`，MCT 导出→回读再解
一致。`cases/verify_mct_elasticlink.py` 9/9、`cases/verify_mct_elasticlink_export.py`
37/37、`cases/verify_midas_tenscomp.py` 33/33、`verify_mct_io.py` 91/91、
`verify_export_formats.py` 34/34、`verify_phase1_contracts.py` 29/29 保持通过。

边界：仅全局单自由度、无刚性/剪切位置、小位移线性静力单荷载工况、单阶段全激活
梁格；不宣称与 Midas 本体逐值复跑一致，不覆盖多自由度耦合、非线性施工阶段、
索承/板壳或 JSON 持久化。
