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

---

## 4. 全量算例 Midas 可表达性盘点

当前 `cases/` 下 46 个一级算例目录（不含 `.regression`）：

### A. 已完成数值对拍（20）

2D（10）：`CB01`, `CB02`, `CB03`, `CB04`, `CB05`, `NL01`, `NL03`, `NL04`, `NL05`, `NL06`

3D（10）：`CB3D01`, `CB3D02`, `CB3D03`, `CB3D04`, `CB3D06`, `CB3D07`,
`CB3D08`, `CB3D09`, `CB3D18`, `CB3D32`

2D 为平面梁/连续梁，CB05 另完成接地弹簧力专项对拍；3D 为线弹性静力，
覆盖 VALUE 截面、一致节点荷载、密度/自重、斜拉索与拱、空间桁架和 Timoshenko。

### B. 可表达但本轮未做（2）

| 算例 | 可表达路径 | 未做原因 |
| --- | --- | --- |
| CB3D14_cable_sag_ernst | 索单元 + Ernst 等效弹性模量 | 需索单元参数口径校准；归档无普通 3D `.dat` |
| IND01_independent_apdl | 与 CB01 同构 | 已做独立 APDL 路径对拍；尚未单独送 Midas |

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
- `NL02_jtg_d60_lane`、`NL07_pk_main_span`：
  规范车道荷载与主跨口径属于后处理/组合层，Midas 静态工况只能对等效节点荷载。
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

1. B 类剩余 2 项：`CB3D14_cable_sag_ernst` 需 Ernst 等效模量与索垂度专项映射；
   `IND01_independent_apdl` 与 CB01 同构，可单独送 Midas 做交叉验证。
2. 再对 C 类逐项定义“可比子集”，只报告可比项，不扩大结论。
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
