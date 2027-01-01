# 跨机复现指南（BridgeStudio + FEM-Eigen + ANSYS 18.0）

> 这套代码历史上在另一台电脑开发过：FEM-Eigen 最早提交 2026-10-07，作者
> `FEM-Eigen Dev`（47 次，10-07~10-28）；**2026-10-28 是换机交接点**，此后
> 作者 `Ygtan`（73 次，至 11-19）。BridgeStudio 从 10-28 起 126 次全为 `Ygtan`。
> 两仓 remote 均为 GitHub，换机后按本文复现，不要假设历史路径仍然存在。

## 1. 本机必需环境

| 组件 | 用途 | 探测方式 |
|---|---|---|
| Python 3.13 + `pydantic` / `matplotlib` | 前处理、算例编排 | `config.local.json` → `PYTHON_EXE` → `sys.executable` |
| FEM-Eigen C++ 内核（MinGW 构建） | `.dat` → 位移/内力/索力 | `config.local.json` → `FEM_EIGEN_DIR` → `../FEM-Eigen` |
| MSYS2 `mingw64/bin` | MinGW exe 的运行库 | `config.local.json` → `MSYS_BIN` → `C:\msys64\mingw64\bin` |
| ANSYS Mechanical APDL 18.0（或更高版本） | `.inp` → 商业软件对标 | `config.local.json` → `ANSYS_EXE` → `AWP_ROOT180` → `C:\Program Files\ANSYS Inc\v*\...` |
| ANSYS 许可 | 仅 `run` / 重跑求解需要 | 由 ANSYS 安装环境提供，**不写入任何配置文件** |

只读守卫 `run_all.py check` **不需要** ANSYS、不需要 FEM-Eigen exe，只要有归档文件即可。

## 2. 换机后最小复现步骤

```bat
:: 1) 两仓同级放置（目录名可改，但需在第 2 步配置）
D:\AI-work\BridgeStudio
D:\AI-work\FEM-Eigen

:: 2) 生成本机配置（模板入库，local 被 gitignore）
copy cases\config.local.example.json cases\config.local.json
::    用文本编辑器改路径；所有键都可删，删掉后走环境变量/默认探测

:: 3) 环境自检：五项全 OK 才算就绪
python cases\env_config.py --diagnose

:: 4) 只读回归：秒级，不需要 ANSYS，输出 45/45 通过
python cases\run_all.py check
python cases\run_all.py check --strict-hash   :: 加字节级指纹

:: 5) 内核（需要时）：先编译再 ctest（当前 build/ 为 Ninja + mingw64 g++，
::    与冻结证据同工具链；生成器可换 MinGW Makefiles，但工具链必须 mingw64）
::    cmake -S D:\AI-work\FEM-Eigen -B D:\AI-work\FEM-Eigen\build -G Ninja
::    cmake --build D:\AI-work\FEM-Eigen\build -j2
::    ctest --test-dir D:\AI-work\FEM-Eigen\build

:: 6) 当前内核复算（不改归档：备份→真跑→数值比对→覆盖式恢复）
python cases\recompute.py --case 2d             :: 11 个 2D 算例，需 ANSYS 许可
::   报告写入 cases\.regression\recompute_report.json；实测 11/11 一致
::   （rtol=1e-6，FEM ff4e51c / Studio c4f3f84 复算时 HEAD，worst_rel=0）

:: 7) 真正重跑算例（会覆盖报告！仅在确认要刷新基线时执行）
python cases\run_all.py run --script run_cases.py
python cases\run_all.py freeze                 :: 人工核对数值后显式刷新 golden
```

## 3. 历史资产位置（换机时不要假设存在）

| 位置 | 内容 | 本机状态 |
|---|---|---|
| `D:\AI-work\BridgeStudio` | Python 前处理 / 界面 / `cases/` 算例归档 | 存在，git 管理 |
| `D:\AI-work\FEM-Eigen` | C++/Eigen 求解内核，git 管理，独立演进 | 存在，git 管理 |
| `D:\AI-work\FEM-Eigen-bak2026-11` | 11-13 备份，13191 文件 | 存在，仅备份 |
| `C:\Users\user\Documents\Codex\2026-09-15\new-chat\FEM-Eigen-export-final` | 9-21 导出包，103 文件 | 存在，仅历史 |
| `D:\AI-work\BridgeStudio-App` | 独立包，46233 文件 | 存在，仅历史 |
| `D:\AI-work\前处理\fe_nl_preprocessor`、`explore-x20` | README 提到的前身原型 | **本机不存在**，勿依赖 |

## 4. 已知坑（跨机相关）

1. **`--generate-only` 有破坏性**：它会 `unlink` 算例目录里的
   `*_disp.csv` / `*_reac.csv` / `*_elem.csv` 并重写 `run_log.txt`。
   不要在归档目录直接跑；确需生成时先备份。`run_all.py check` 已把
   ANSYS CSV 与 run_log 纳入产物指纹，能抓到这类破坏（实测 27/28 FAIL）。
2. **换行符导致哈希失配**：仓库已有提交 `39fa4e0`（冻结证据按字节入库，
   消除换机换行符哈希失配）。`--strict-hash` 在换机后若报不一致，先比对
   内容而非直接 `freeze`；确认只是 CRLF/LF 差异再刷新。
3. **配置优先级**：`config.local.json` > 环境变量 > 安装器变量
   （`AWP_ROOT180` / `ANSYS180_DIR`）> 默认探测。诊断输出会显示每项来源。
4. **算例编号跳空**：仅 CB3D20 为预留未立项，原因登记在
   `cases/run_all.py list`，不是归档遗漏。CB3D18 已于 2026-11-20 立项
   （`cases/CB3D18_truss_3d/` 空间钢桁架；与 FEM 侧
   `tests/benchmark/stable_path_3d/` 的同名 benchmark 编号复用，注意区分）。
5. **守卫全景扫描要串行**：`python cases/guard_sweep.py` 默认串行实跑
   guards.yml 全部 157 条命令（cases 142 + scripts/verify 14 + ruff）。
   `--jobs` 并行对共享 `out/` 产物目录或 safe-delete 清理预算
   （`scope=turn` 按进程组累计，阈值 50）的守卫不安全——会出现
   `SAFE_DELETE_BULK_CONFIRM_REQUIRED` 假 FAIL 与对拍计数失真；
   `--jobs` 仅作快速初筛，FAIL 项必须串行复核后再定性。
6. **CI 无内核 SKIP 掩盖真内核语义漂移**：Ubuntu runner 上没有
   FEM-Eigen exe，部分守卫在无内核环境整段 SKIP（或退化到离线锚点），
   真内核路径的回归 CI 看不见（2027-01-01 实例：live_state_2d 默认行为
   变更、MCT solve-ready 适配缺失均靠本地全景实跑暴露）。换机/大版本后
   先在有内核的环境跑一次 `guard_sweep.py` 串行全景。

## 5. 运行产物清理（阶段 O）

工作区文件数远大于入库数（BridgeStudio 约 4900 vs 694；FEM-Eigen 约
2500 vs 1337），差异几乎全是求解/编译中间产物。它们已被 `.gitignore`
覆盖、下次运行自动重建，可用白名单脚本安全回收：

```bat
python cases\clean_artifacts.py                 :: dry-run，打印逐类精确清单
python cases\clean_artifacts.py --apply         :: 真删（本机实测 4422 文件 / 990 MB）
```

保护名单：**git 跟踪文件一律不删**；FEM 当前 `build/`（exe 运行依赖）
保留，`_d_build` / `_clean_build` / `_c_build` 三个历史构建探针目录才在
清理范围；冻结归档 `golden.csv` / `source_baseline.json` 与 `cases/` 下
`.dat/.inp/.csv/.txt/.out/.model.json` 等证据文件全部保留。脚本默认
dry-run，整目录在确认无跟踪文件后才纳入删除。

清理后实测：归档 `check --strict-hash --require-fresh-source` 34/34 + FRESH，
锚点 50/50、自然语言 16/16、车道 20/20、统一入口 10/10、独立对拍 12/12、
合流 176/176 全绿；`env_config --diagnose` 五项全 OK，FEM `build/` 47 个
exe 与 44 项 CTest 注册完好。

