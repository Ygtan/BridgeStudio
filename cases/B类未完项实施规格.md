# B 类未完项实施规格（2026-11-24 调研稿，待用户逐项放行）

> 本文只描述**尚未做完**的四项的精确改动面、验收口径与风险，不改动任何既有规格。
> 事实来源：两仓当前源码 + `能力边界矩阵.md` + `ENGINEERING_STATUS.md`。
> 原则：默认零污染、既有冻结 `.dat`/`.result`/黄金哈希逐位不变、`P ≠ Y` 不虚报。
> 需改 FEM-Eigen 内核的项**必须用户明确放行**，否则只在 BS 侧做能做的部分。

---

## B1. 组合体系成桥态找形（内核级）

### 1.1 现状精确事实

| 项 | 事实 | 位置 |
|---|---|---|
| 求解键判定 | `detect_kind()` **在 Python 不在内核**：`cooperative=True` 且 `system` 非空 → `"combo"`；否则 `suspension`/`cable_stayed`。注册表现 5 键 | `solver_3d.py:377-392`、`:300-363` |
| 内核组合标记 | `*CABLE_BRIDGE SYSTEM=COOP` → `cooperative`；`*SUSP_BRIDGE SYSTEM=EARTH/SELF` 是锚固类型，不冲突 | `cable_solver.cpp:389`、`:306` |
| `coop_ok` | `rMain≤1e-3 && rStay≤1e-2 && rGirder≤1e-3 && rTower≤0.05`；`coop_ok=0` 时内核**不补救**，只写 `[COOPERATIVE]` 段；退出码只看 `converged` | `cable_solver.cpp:1877-1921`、`:2560-2588` |
| 已有找形 | `formFindSuspension()`（给定矢高反算 H）→ 清悬索目标力重建 `fit.T`、保留斜拉索目标力 → 索长闭式反算 8 轮 `dev<1e-3`；`TENSION` 走 `iterateCableUnstrainedLengths()`，`COMPLETION` 走 `solveCompletionState3D()` | `cable_solver.cpp:1092`、`:1458-1505`、`:1680-1705`、`:1789`、`:1834` |
| Python 侧迭代 | `iterate_completion_targets()` 深拷贝模型 → 写回 `c.tension` → 调 `solve_cable_bridge()` → 从 `[CABLE]` 读成桥力作下一轮目标；终止仅 `coop_ok==1`；单索面 6 轮、双索面 16 轮 | `coop_completion_3d.py:81-171` |
| 归档数字 | CB3D25/27 `coop_ok=0`（分担 35.2327% / 9.5114%）；CB3D28 双索面 16 轮后 `r_stay=3.3750e-3`、`r_tower=4.7601e-2`、`coop_ok=1`，Σtarget 变化 1.61e-4（**不严格守恒**） | `cases/CB3D2{5,7,8}*` |

### 1.2 两种方案

**方案 A（不改内核，仅加固 Python 侧）——2026-11-24 已完成**：`detect_kind()` 对 `cooperative=True` 且 `system` 缺失显式 `ValueError`（消除静默落 `cable_stayed`）；`iterate_completion_targets()` 的 `trace` 增 `sum_drift_rel` 与四类 `margin_*`（设计辅助量，不参与 `coop_ok` 判据）；`verify_solver_3d.py` 69/69、`verify_coop_completion_3d.py` 51/51、`verify_combo_system.py` 115/115。以下为原始规格，保留供核对：

**方案 A（不改内核，仅加固 Python 侧）**——推荐先做
- 把 `iterate_completion_targets()` 从「只写回目标力」扩展为同时记录每轮四类残差、目标力总量漂移、收敛轨迹，出 opt-in 报告段；
- 修 `model_doc.py:974-976`：组合措辞静默折成 `suspension` 的问题，改为显式拒绝或要求 `combo_kind=STAY_SUSP`；
- 修 `detect_kind()`：当 `cooperative=True` 但 `system` 缺失时**显式报错**，消除静默落单体系；
- 守卫：`verify_coop_completion_3d.py` 加「静默落单拒绝」负例、`verify_combo_system.py` 加 `detect_kind` 三分支真值表。

**方案 B（内核级联合找形）——2026-11-24 已放行并完成**：FEM-Eigen `309aefb`，opt-in `COOP_FIND=1` 在悬索 L0 内层循环外包一层定点迭代（每轮外层重置 chordNow 为设计弦长——关键，否则 r_tower 停在 0.117）；16 轮后内核自身 `coop_ok=1`、`r_tower=4.760094e-2` 与 Python 3B 逐位一致，82 根索力最大相对差 6.2e-10。第 46 项 CTest 46/46、CB3D29 归档、BS 守卫 24/24。以下为原始规格，保留供核对：

**方案 B（内核级联合找形）**——需放行内核
- 在 `cable_solver.cpp` cooperative 分支（`:1455-1505`）之后，把 4 类残差 + 目标力写回下沉为内核迭代：复用 `formFindSuspension` / `cableUnstrainedLengthForTension` / `iterateCableUnstrainedLengths` / `solveCompletionState3D`，新增 `iterateCooperativeTargets()`；
- 新增 opt-in `COOP_FIND=1`（默认 0，旧 `.dat` 逐位不变），新 `[COOPERATIVE_FIND]` 结果段须登记 `fem_eigen_3d.py:104` 的 `sections`；
- 新增第 46 项 CTest（双索面 16 轮闭式/归档锚点）+ ANSYS NLGEOM+LINK180 对拍算例 CB3D29；
- 验收：`coop_ok=1` 由内核自身产出、Python 侧无需写回；CB3D25/27/28 归档逐位不变；默认 45 项 CTest 全绿。

### 1.3 风险与边界

- `coop_ok` 不进退出码，须防止把「报告达标」误读为「求解收敛」；独立收敛标志仍是 `converged`。
- 目标力总量非严格守恒（CB3D28 差 1.61e-4），**不宣称严格守恒、不宣称规范成桥优化**。
- 内核级找形需处理「悬索 fit.T 重建 vs 斜拉索目标力」的交替写回顺序，顺序错会破坏现有 8 轮索长闭合。

---

## B2. B5 无应力曲率剩余三点

已实现：线性链 `K0Y/K0Z`（`fem_3d.hpp:274-277`、`:3086-3103`）、共转列式 κ0（`fem_3d_nl.hpp:503-535`、`:821-826`）、χφ 第一版 `Eeff=E/(1+χφ)`（`:839/:871/:935`）。三点缺口如下。

### B2a. 真实制造参数接入（κ0 反算）— **不改内核可完成，2026-11-24 已完成**

新增 `curvature_from_profile.py`（`verify_curvature_from_profile.py` 29/29）：局部二次拟合求 `y''`，`κ0=sign·y''`（默认 -1），`EI` 只算 `M0=EI·κ0` 对照、`apply_curve_to_model()` 深拷贝写回 `k0y/k0z`。抛物线/不等距闭式锚点、9 类负例、零污染、报告同源全过。以下为原始规格，保留供核对：

- 现状：κ0 仅 opt-in 手写数值（`model_spec_3d.py:328-329` 字段，`:986-989` 写 `K0Y=/K0Z=`）；`ansys_bridge_curvature.py:23-24` 明写「不反算 κ0」。
- 改动面：新增 `curvature_from_profile.py`——输入预拱度/制造线形采样 `y(x)` + `EI(x)` + 边界工况，按 `κ0≈−y″` 差分反算并输出逐单元 `k0y/k0z`；所有中间量只解析不重算、opt-in 默认关闭。
- 验收：`verify_curvature_from_profile.py` 至少含闭式圆弧/抛物线锚点、采样敏感性、负例（缺 EI/非连续）、12 格默认 `.dat` 哈希不变、四出口同源。
- 边界：一阶几何近似、非板壳精细解；反算结果仅作设计输入，不冒充实测制造参数。

### B2b. 全桥 My 对拍 — **不改内核可完成（算例层），2026-11-24 已完成**

新增 CB3D30（3×10 m 三跨连续梁、12 单元阶梯 K0Z）真跑 FEM+ANSYS BEAM4：80 项逐值对拍最大相对差 0、0 error/0 warning；`verify_curvature_fullbridge.py` 30/30；登记 run_all/recompute/golden 42/42、计算书 B 档 217/217。以下为原始规格，保留供核对：

- 现状：内核**已支持逐单元变 κ0**（字段在 `Element3D` 上），但每单元内为常曲率；现有算例 CB3D24 只是单元级常曲率悬臂、CB3D26 只有圆弧闭式锚点。
- 改动面：新增多跨连续梁算例 CB3D30——把真实 My 图离散为阶梯 κ0(i) 写 `K0Y=`，ANSYS 侧用等效节点力矩（CB3D24 同法）逐单元对拍；新增 opt-in 报告章列逐单元 κ0/My/端内力。
- 验收：`verify_curvature_fullbridge_ansys.py` 逐单元逐值 PASS、0 error/0 warning、默认路径逐位不变。
- 边界：阶梯近似误差需显式量化；ANSYS 全局恒向等效端弯矩≠FEM 局部随动初弯矩，大转动仍只认闭式圆弧。

### B2c. dφ 与 κ0 松弛耦合 — **需改内核，2026-11-24 已完成**

已新增 opt-in `K0COUPLE` / `K0T`（模型级 + 单元级），默认全关。耦合律
`φκ(t)=φ0·((t−tκ)/(βH+t−tκ))^power`、`Eeff(t)=E/(1+χ·φκ(t))` 同时进入
线性装配、共转链与 κ0 等效固端矩；自由弯曲仍消去 χφ。开启耦合后旧
`DPHI` 等效荷载关闭，避免同一应力被 χφ 与 Δφ 各松弛一次（静定悬臂
会多出 `Δφ·ML/EI` 项）。第 48 项 CTest `creep_kappa_3d_benchmark`
36/36，全量 CTest 48/48；BridgeStudio CB3D31 两步解析 + FEM 真跑
8/8 PASS，`verify_creep_kappa_3d.py` 守卫全绿；能力矩阵仍 P 不升 Y。
以下为原始规格，保留供核对：

- 现状：χφ 经 `Eeff` 同时进刚度与固端矩；`prestress_loss.hpp` 的龄期量（`phi/eps0/phi0/cRh/...` 与结果 `phiDev/betaC/betaH`）与 `creepPhi` 是两条**独立通道**；阶段循环已有 `dphi`（`fem_3d_nl.hpp:2930-2978`）但只松弛已积累应力，`mc.creepPhi=m.creepPhi` 固定（`:2871`），未回灌 Eeff。
- 改动面：让 `crMakeElemData`/`assembleModel3D` 的 Eeff 用随阶段 φ(t)；需定义 dφ 与 κ0 的耦合律与数值稳定性策略。
- 验收：新增第 47 项 CTest（龄期增量两步解析解）+ CB3D31 真跑对拍；全部既有 χφ 锚点（尤其 `verify_curvature_cr_ansys.py:94-101` 的「χφ 消去自平衡」）必须继续通过。
  **勘误（2026-11-30）**：本句「第 47 项」与下文 B3 原始规格的「第 48 项」写反了——实际落定为 **47=timoshenko_3d_benchmark（B3）、48=creep_kappa_3d_benchmark（B2c）**，以 FEM-Eigen CHANGELOG 为准。
- 风险：可能破坏 χφ 消去不变量与 κ0+纤维梁互斥不变量；这是三项中唯一可能改变既有数值结果的内核改动。**建议最后做、单独放行、单独提交。**

---

## B3. Timoshenko / 剪切变形梁（3D）——**内核放行后已完成，2026-11-24**

已完成：FEM-Eigen 新增 opt-in `SHEAR3D`（默认关），线性装配/杆端力/共转链
共用 `beam3DStiffnessForElement`；`ASY/ASZ` 与 `KY/KZ`/`K` 两种输入，
缺项/双给/负值/非 BEAM 显式拒绝；ρA/ρI 质量矩阵与 `--shear3d-detail`。
第 47 项 CTest `timoshenko_3d_benchmark` 28/28；BridgeStudio CB3D32 以
20 单元悬臂真跑：闭式 `d=PL³/(3EIY)+PL/(G·ASZ)` 命中，ANSYS BEAM188
RECT + 显式剪切修正逐节点 UZ/ROTY 对拍 48 项 PASS（端挠度 rel 1.12e-3，
近固端小量用 1e-8 绝对带），0 error/0 warning；`verify_timoshenko_3d.py`
只读归档守卫。**能力矩阵仍 P，不升 Y**；ANSYS ASEC 口径未标定，改用
等效矩形 RECT 截面同源导出，边界如实登记。以下为原始规格，保留供核对：

- 现状：2D **已有 opt-in Timoshenko**（`fem_2d.hpp:95-96` `nu/K`、`:156-159` `beamShearParameter()`、`fem.hpp:1008-1077` `EulerBeam2D::localStiffness(Phi)`）；3D 主路径 `fem_3d.hpp:38-63 beam3DLocalStiffness()` 为纯 EB，`fem.hpp:1118-1214 BeamElement` 虽预留 `PhiY/PhiZ` 但 `fem_3d.hpp:226-236` 不传，质量矩阵无 ρI 项。`BEAM188_BOUNDARY.md` 明确记差异边界（L/h=15 差 3.01%，单单元剪切锁定 0.859）。
- 改动面（若放行）：给 `beam3DLocalStiffness()` 增 Phi 参数或切到 `BeamElement.PhiY/PhiZ`（4 处调用点）、`crMakeElemData`、输入 As/K 解析、质量矩阵补 ρI、端力与过程量；新增 opt-in `SHEAR3D=1`、第 48 项 CTest、ANSYS BEAM188 真对拍算例 CB3D32。
- 验收：默认 3D `.dat` 与 45 项 CTest 逐位不变；`L/h<15` 时 opt-in 与 BEAM188 差异收敛到量化带内。
- **硬约束冲突**：与「不修改 FEM-Eigen 内核」直接冲突（能力矩阵 §0「只暴露内核已有能力」）。严守约束时**只能**沿用现有 BEAM188 APDL 对拍 + `cases/BEAM188_BOUNDARY.md` 差异量化，不得宣称新单元、`P` 不升 `Y`。历史破例均需用户明确授权。

---

## B4. 弹簧刚度 k 纳入统一自然语言入口——**已完成，2026-11-24**

已完成：`ModelSpec.Support.k`（2D）落地，「弹簧/刚度 K=数值」进统一
自然语言入口（接地弹簧支座对应 ANSYS COMBIN14，已完成对拍）；
`verify_spring_support.py` 25/25、`verify_unified_entry.py` 12/12 全绿；
默认零污染（`if b.k>0` 才写 `K=`，12 格默认 `.dat` 哈希不变）。
**勘误**：原验收句中的「NL08 端到端」未立项——CB05 改走统一入口实现，
该验收路径作废。以下为原始规格，保留供核对：

- 现状：**底层能力齐全**——`Boundary3D.k`（`model_spec_3d.py:332-337`，导出 `K=` 于 `:1008-1011`）、`BridgeSpec::BoundaryDef.k`（`bridge_spec.py:145-156`，`:906-907`）、内核 2D（`fem_2d.cpp:1145-1157`、`:2071-2078`）与 3D（`fem_3d.hpp:3298-3313`、`:947-956`）均已装配接地弹簧（对角加刚度，非 COMBIN14 单元）。
- 唯一缺口：2D `Support` 无 k 字段（`model_spec.py:16-29`），`nl_parser::extract_supports()`（`:116-143`）不识别「弹簧/刚度」，`nl_to_bridge.py:234` 不传 k；CB05 靠手写 `kwargs + setup=_as_spring()`（`run_cases.py:59-65`、`:116-130`）绕过。
- 改动面：`model_spec.py::Support` 加 `k: float=0.0` → `nl_parser` 增「弹簧/刚度 K=数值」识别与未解析 note → `nl_to_bridge.py:234` 透传 k → 更新 `run_cases.py:126` 文案与 `verify_unified_entry.py` 断言 → 新增守卫锁 12 格默认 `.dat` 哈希不变。
- 验收：CB05 可由自然语言一句话生成且 `.dat` 与冻结归档逐位一致；NL08 端到端 FEM+ANSYS 双求解器 PASS；默认零污染由 `if b.k>0` 才写 `K=` 保证。
- 边界：接地弹簧 ≠ COMBIN14 单元；不扩展为任意方向耦合弹簧。

---

## 5. 建议放行顺序

| 顺序 | 项 | 是否需内核 | 建议 |
|---|---|---|---|
| 1 | B4 弹簧 k | 否 | 改动最小、底层齐全，先做 |
| 2 | B1-A Python 加固 | 否 | 消除静默落单，低风险高价值 |
| 3 | B2a κ0 反算 + B2b 全桥 My 对拍 | 否 | 两项都是新增 opt-in 层/算例，互不依赖 |
| 4 | B1-B 内核级找形 | **是** | 用户放行后单独一期 |
| 5 | B2c dφ-κ0 耦合 | 已完成 | 用户放行内核后单独一期；K0COUPLE opt-in，CB3D31 + 第 48 项 CTest，仍 P 不升 Y |
| 6 | B3 3D Timoshenko | 已完成 | 用户放行内核；CB3D32 + 第 47 项 CTest，仍 P 不升 Y |

每完成一项且守卫全绿即按项目约定提交，不问。
