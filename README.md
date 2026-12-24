<p align="center"><img src="docs/images/hero.jpg" alt="CARLA CoSim Studio v0.2" width="100%"></p>

<h1 align="center">CARLA CoSim Studio</h1>

<p align="center">
  <strong>CarSim ⇄ CARLA 全图形界面联合仿真与工程曲线分析平台（v0.2）</strong><br>
  控制算法驱动 CarSim / PyChrono 车辆动力学，CARLA 实时同步场景渲染、交通流、多传感器与数据集生产
</p>

<p align="center">
  <img src="https://img.shields.io/badge/version-v0.2-2563eb?style=flat-square" alt="v0.2">
  <img src="https://img.shields.io/badge/CARLA-0.9.16-0ea5e9?style=flat-square" alt="CARLA 0.9.16">
  <img src="https://img.shields.io/badge/GUI-C%2B%2B17%20%C2%B7%20ImGui%20%C2%B7%20ImPlot-10b981?style=flat-square" alt="C++17 ImGui ImPlot">
  <img src="https://img.shields.io/badge/Dynamics-CarSim%20%7C%20PyChrono%20%7C%20Mock-f59e0b?style=flat-square" alt="Dynamics">
</p>

> **版本与致谢说明**：原始版本（`v0.1` 分支）由 **Claude Opus 5.5**（Anthropic）构建；2026-10-02 多拓扑 NMPC 决策修复与验证由 **Codex** 协助完成；**`v0.2` 全链路架构重构、C99/CUDA 性能优化与界面/纯曲线工作台升级**由 **Antigravity** 协助完成。  
> CarSim 接口基于开源项目 **[python_carsim_env](https://github.com/dyZhou2001/python_carsim_env)**（原作者 [dyZhou2001](https://github.com/dyZhou2001)，MIT 协议），衷心感谢原作者的贡献。

```
你的控制算法 (Python) ──油门 / 制动 / 方向盘──▶ CarSim / PyChrono（车辆动力学）
                                                     │ 位姿 · 四轮转向 · 轮速 · 悬架（逐帧同步）
                                                     ▼
                           CARLA 0.9.16（场景 · 交通 · 多视角渲染 · 传感器套件 · 同步采集与导出）
```

## 目录

- [⚡ v0.2 核心升级](#-v02-核心升级)
- [📸 界面实景](#-界面实景)
- [✨ 核心功能](#-核心功能)
- [🚀 快速开始](#-快速开始)
- [🧠 内置算法、场景测试与强化学习](#-内置算法场景测试与强化学习)
- [🖥️ 远程使用与 CARLA 版本选择](#-远程使用与-carla-版本选择)
- [🏗️ 系统架构与仓库结构](#-系统架构与仓库结构)
- [📖 使用文档与测试验证](#-使用文档与测试验证)
- [🙏 致谢](#-致谢)

---

## ⚡ v0.2 核心升级

`v0.2` 在保持全部外部协议、配置文件与 `kmppi_learned` 原始算法文件 100% 兼容的前提下，从**界面与分析体验**和**底层求解与架构性能**两个维度完成了全面升级（原版保留在 `v0.1` 分支）：

### 1. 界面美学与工程分析工作台

- **一键“纯曲线模式”（快捷键 `F9`）**：不想看 3D 渲染画面时，点击工具栏 **`纯曲线`** 或按 **`F9`**，自动发送 `view_stop` 暂停 CARLA 实时相机流（释放 GPU/CPU 与网络带宽），同时让曲线工作台铺满整个中央区域；再次按 `F9` 无损恢复原 3D 视口布局与相机流。
- **CarSim 风格自定义 X-Y 多图工作台**：在 `曲线` 面板切换至 **`自定义 X-Y (CarSim)`**，支持最多 8 张图表自由排布（`自动列 / 1列 / 2列 / 3列`），每张图可**独立搜索选择任意横坐标（X 轴）与多路叠加纵坐标（Y 轴）**——覆盖基础运动、控制输入、位姿与车道、车轮悬架、**CarSim 实时导出变量（`Xo / Yo / Vx / Vy / Ax / Ay / AVz / Beta / Roll / Steer_L1 / Fy_L1` 等）**及算法 `self.debug`；内置 `⇄` X/Y 轴互换、`1:1` 等比例锁定、自动/手动缩放框选、非时间 X-Y 实时工况圆点标记、4 套 **CarSim 预设**（标准四图 / 操纵稳定性 / 算法跟踪与相平面 / 单图大图）及配置自动记忆。
- **双主题视觉与驾驶舱 HUD**：全新 **Deep Midnight Slate**（深色）与 **Studio Paper**（浅色）高对比主题，工具栏右上角一键切换，支持 `90%–130%` 界面缩放；视口内置 **240° 弧形车速仪表 HUD** 与半透明毛玻璃相机控制栏。
- **异步双频 VLA 大模型驾驶 + 物理安全盾（`vla_shield`）**：新增 **Slow-Fast 双系统**前沿驾驶控制器——慢系统（异步后台线程）原生支持微调后的 **`Qwen/Qwen3-VL-4B-Instruct` QLoRA 适配器**（附带在 4 张 CARLA 地图 × 7 种天气、1,240 帧 6 意图均衡数据上微调的 `models/qwen3_vl_4b_lora/`，支持 FP16 原地合并与 4-bit NF4 量化）、本地轻量神经 VLA、OpenAI / vLLM / Ollama 与 Gemini 多模态接口，输出结构化中文思维链（CoT）、6 类驾驶意图、目标车速与 12 点轨迹；快系统（20 Hz 同步物理控制）以 **SE(2) 延迟补偿 + 纵/横向控制障碍函数（CBF）+ Kamm 轮胎摩擦圆（$\sqrt{a_x^2+a_y^2}\le \eta\mu g$）** 提供硬物理兜底；C++ 界面新增 **VLA 思维链与安全盾实时毛玻璃浮窗 HUD** 及 `F9` 专属曲线预设。
- **高频日常效率增强**：驾驶模式页新增内置算法一键快选胶囊（含 `VLA + 安全盾`）；底部 `输出` 新增关键词实时搜索与一键复制；`车辆状态` 升级 KPI 卡片与胶囊进度条；`self.debug` 超过 4 路自动呈现可筛选信号胶囊条。

### 2. 全链路性能优化与模块化重构

| 优化模块 | 关键改动 | 实测收益 |
|---|---|---|
| **VLA 大模型 + 安全盾** | 新增异步双频 [`vla_shield/`](carsim_carla_bridge/controllers/vla_shield/controller.py)（Qwen3-VL-4B QLoRA 微调 + SE(2) 补偿 + 纵/横向 CBF + Kamm 摩擦圆）与 C++ 视口 HUD | 未见过 CARLA 场景意图准确率 **`25.0% → 79.2%`**、ADE **`7.53 m → 0.56 m`**（↓92.5%）；闭环 0 碰撞、0.0 s 越界，湿滑 μ=0.45 幻觉压测摩擦圆精准锁死 **`0.820`**（裸 VLA `1.658` 失控） |
| **多拓扑 NMPC** | 新增 C99 原生 AL-iLQR 求解核 [`_nmpc_fast.c`](carsim_carla_bridge/controllers/topo_nmpc/_nmpc_fast.c) / [`nmpc_fast.py`](carsim_carla_bridge/controllers/topo_nmpc/nmpc_fast.py) 与向量化 NumPy 回退 | 单帧求解 **`174 ms → 5–9 ms`**（远低于 50 ms 控制周期，可实时运行） |
| **KMPPI 物理模型** | 新增 C99/OpenMP CPU 融合核 [`_kmppi_cpu.c`](carsim_carla_bridge/controllers/kmppi/_kmppi_cpu.c) / [`kmppi_cpu.py`](carsim_carla_bridge/controllers/kmppi/kmppi_cpu.py)；[`kmppi_gpu.py`](carsim_carla_bridge/controllers/kmppi/kmppi_gpu.py) 融合 RBF/限幅/噪声校正/33 步推演进单个 CUDA 核 + Pinned 缓冲 | Colab L4 GPU 单周期 **`6.3 ms → 2.4 ms`** |
| **KMPPI 世界模型** | [`fast_rollout.py`](carsim_carla_bridge/controllers/kmppi_learned/fast_rollout.py) 融合 MLP 线性层与 CUDA Graph 捕获（原 `kmppi_controller.py` / `dream_config.py` / `world_model.py` 逐字节未改） | Colab L4 **`78.7 ms → 18.0 ms`**，数值误差 **`0.0`** |
| **PyChrono 与桥接 IPC** | `FlatTerrain` + 单线程 PyChrono、支持同进程免子进程 IPC（[`chrono_plant.py`](carsim_carla_bridge/chrono_bmw/chrono_plant.py)、[`chrono_carsim_env.py`](carsim_carla_bridge/chrono_bmw/chrono_carsim_env.py)）、`bytearray` 缓冲与加速重置 | 显著降低进程通信与单步积分开销 |
| **场景 / 视图 / 采集** | 快速包围盒间距与按需车道查询（[`scene.py`](carsim_carla_bridge/scene.py)）、异步二进制视图（[`views.py`](carsim_carla_bridge/views.py)）、并行落盘（[`collector.py`](carsim_carla_bridge/collector.py)）、O(1) 索引（[`dataset.py`](carsim_carla_bridge/dataset.py)） | 降低每帧准备与多视图/落盘延迟 |
| **后端与 C++ GUI 拆分** | 将原巨型 `backend_server.py`、`session.py` 及 `cosim_gui/src/{panels,launcher,ui_layout}.cpp` 按职责解耦（见 [v0.2 模块化清单](#v02-模块化目录清单)） | 结构精简清晰，全套离线与 Colab GPU 回归通过 |

---

## 📸 界面实景

| VLA 思维链 + 物理安全盾 C++ 实时 HUD（深色） | Qwen3-VL-4B-LoRA + CBF 物理安全盾 CARLA 3D 轨迹闭环实测 |
|---|---|
| ![VLA 思维链与安全盾 HUD](docs/images/vla_shield_gui_hud.jpg) | ![Qwen3-VL-4B-LoRA 3D 轨迹闭环](docs/images/vla_shield_3d_closedloop.jpg) |
| **纯曲线模式（`F9`）+ CarSim 风格自定义 X-Y 2×2 看板（深色）** | **纯曲线模式 + 分组可搜索横/纵轴变量选择器（浅色）** |
| ![纯曲线模式与自定义 X-Y](docs/images/plot_only_xy.jpg) | ![自定义 X-Y 变量选择器](docs/images/plot_xy_picker.jpg) |
| **驾驶模式 · 240° 仪表 HUD · `self.debug` 曲线（深色）** | **Studio Paper 浅色主题 · 实时联仿视图** |
| ![驾驶模式](docs/images/driving_modes.jpg) | ![浅色主题](docs/images/light_theme.jpg) |
| **多视图 2×2：相机 · 语义分割 · 激光雷达 · 深度** | **多视图 1+3：主画面 + 三路传感器同步监视** |
| ![多视图 2×2](docs/images/multiview_2x2.jpg) | ![多视图 1+3](docs/images/multiview_1p3.jpg) |
| **传感器套件编辑器（nuScenes 俯/侧视拖拽）** | **数据浏览：3D 真值框 · 点云俯视 · KITTI / nuScenes 导出** |
| ![传感器套件](docs/images/sensor_rig.jpg) | ![数据浏览](docs/images/dataset_browser.jpg) |

---

## ✨ 核心功能

| 类别 | 模块 | 能力摘要 |
|---|---|---|
| **联合仿真与动力学** | **CarSim / Chrono / Mock** | CarSim（经 `python_carsim_env`）、服务器内置 PyChrono 宝马 E90 替身、以及无许可证模拟 CarSim；四轮转向（阿克曼/柔度）、轮速、悬架行程、俯仰侧倾逐帧同步；运行前一键“检查 `.sim`”核对导出变量与步长 |
| | **驾驶模式与运行控制** | CarSim 联合仿真（自定义 Python 算法热重载、测试用演示/路线跟随/键盘）与纯 CARLA 物理模式；支持运行/暂停/单步/继续/停止（`F5` / `F6` / `F10` / `Shift+F5`）与 `F9` 纯曲线模式 |
| | **统一 CarSim 坐标系** | 给算法的障碍物、车道、红绿灯和传感器外参统一采用 CarSim 坐标系与单位（自车原点在参考点，x 向前、y 向左，默认 `km/h`、`deg`），按需勾选“给算法 / 写记录” |
| **场景与自动验证** | **测试场景与动态目标** | Town04 高速施工封道（4 套锥桶/护栏预设）+ 动态目标（前车慢行/急刹、旁车切入、行人横穿）；固定世界配置复现地图、天气与交通种子 |
| | **算法参数与干扰注入** | 自动解析算法文件顶部大写常数在界面直接调参（无需改代码）；支持执行器延迟、测量延迟、导出变量噪声与车道丢帧鲁棒性注入（运行记录仍保留真值） |
| | **运行记录、对比与批量测试** | 每次运行生成独立目录（CSV + `run.json` KPI + `output.txt` + 算法副本）；支持最多 4 次运行并排对比与时间轴在 CARLA 中回放、一键轮胎参数辨识、多场景多参数批量跑测（可关渲染约提速 2.5×，CARLA 崩溃自动重连续跑） |
| **感知、采集与交互** | **传感器套件与数据采集** | 单前视 / KITTI / nuScenes / 量产车等预设，俯/侧视拖拽调整安装位姿并显示 FOV；同步采集 RGB/语义/深度/实例/点云/雷达/IMU/GNSS，自动写内外参标定与 3D 真值框，支持磁盘保护估算与一键导出 **KITTI / nuScenes** |
| | **视口、自定义曲线与布局** | 单画面 / 1+3 / 2×2 多视图、240° 仪表 HUD 与小地图；默认曲线 + CarSim 风格自定义 X-Y 工作台 + `self.debug` 实时曲线；可停靠拖拽面板、深浅主题、工程模板与最近打开 |

---

## 🚀 快速开始

### 1. 准备 CARLA 0.9.16

- **原版 CARLA（推荐入门）**：从 [CARLA 0.9.16 Releases](https://github.com/carla-simulator/carla/releases/tag/0.9.16) 下载解压即可直接运行。
- **改版 CARLA（可选）**：如需真实 `get_velocity()` / IMU 读数与悬架动画，可用本仓库 `carla_patches/` 自行编译（详见 [原版与改版 CARLA 对照](#原版-carla-与改版-carla)）。

### 2. 安装 Python 后端依赖与 `python_carsim_env`

```bash
pip install numpy pillow shapely networkx
pip install carla==0.9.16                  # 原版包；如已编译改版 CARLA 则安装生成的 .whl
# 可选加速与强化学习依赖：
# pip install cupy-cuda12x                 # KMPPI GPU CUDA 核加速（NVIDIA 显卡）
# pip install torch==2.5.1 gymnasium       # KMPPI 世界模型 & Gymnasium 强化学习环境
```

在仓库根目录克隆 CarSim 接口（界面默认路径为 `../python_carsim_env`；无 CarSim 许可证可在界面勾选 **模拟 CarSim**）：

```bash
git clone https://github.com/Mrchengyuan/python_carsim_env
```

> `python_carsim_env` 溯源：[dyZhou2001/python_carsim_env](https://github.com/dyZhou2001/python_carsim_env)（原仓库）→ [yongqianxiao/python_carsim_env](https://github.com/yongqianxiao/python_carsim_env) → [Mrchengyuan/python_carsim_env](https://github.com/Mrchengyuan/python_carsim_env)。

### 3. 编译或获取 C++ 图形界面

**Ubuntu 22.04 / 24.04**：
```bash
sudo apt install build-essential cmake libx11-dev libxrandr-dev libxinerama-dev \
                 libxcursor-dev libxi-dev libgl1-mesa-dev fonts-noto-cjk
cd cosim_gui && cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j
./build/carla_cosim_studio
```

**Windows**：可从 [Releases](../../releases) 下载 `CARLA_CoSim_Studio_Windows.zip`，或用 VS 2022 编译：
```bat
cd cosim_gui
cmake -S . -B build -G "Visual Studio 17 2022" -A x64
cmake --build build --config Release
```

### 4. 一键启动与运行

- **Ubuntu**：运行一次 `bash scripts/install_desktop_icons.sh`，桌面将生成 **CARLA CoSim Studio**（原版）、**CARLA CoSim Studio（改版）** 与 **关闭 CARLA** 三个图标。
- **Windows**：运行 `scripts\windows\install_shortcuts.bat` 创建快捷方式，或先启动 CARLA 再运行 `carla_cosim_studio.exe`。
- **界面操作**：`连接` → `车辆与视角` 生成主车 → `CarSim 动力学` 配置 `.sim`（或勾选 `模拟 CarSim` / `Chrono 宝马`）→ `驾驶模式` 选算法 → 按 **`F5`** 运行；按 **`F9`** 可随时切入纯曲线模式。

### 5. 接入自定义控制算法与命令行运行

在 `carsim_carla_bridge/controllers/` 下编写 Python 算法（每次运行自动热重载，写 `self.debug = {...}` 即可在界面实时画曲线）：

```python
class Controller:
    def reset(self):
        self.debug = {}

    # 3 参数 (exports, t, dt) 仅用 CarSim 导出量；写 4 参数自动接收 CARLA 场景 scene（CarSim 坐标与单位）
    def control(self, exports, t, dt, scene):
        vx = exports["Vx"]                     # CarSim 导出变量
        lane = scene.get("lane")               # 车道 offset / heading_err / center_rel
        objs = scene["objects"]                # 自车 50 m 内车辆 / 行人 / 锥桶障碍物
        self.debug = {"lane_err": lane["offset"] if lane else 0.0}
        return [throttle, brake, steer_sw]     # 按 .sim 导入变量顺序返回

    def finish(self, reason):                  # 可选：运行结束时回调
        pass
```

命令行与界面共用同一份 JSON 配置文件：
```bash
cd carsim_carla_bridge
python run_cosim.py --config cosim_config.json                                    # 使用界面保存的配置
python run_cosim.py --sim simfile.sim --controller controllers/my_controller.py --duration 0
python run_cosim.py --mock --duration 20                                          # 无 CarSim 模拟运行
```

---

## 🧠 内置算法、场景测试与强化学习

| 模块 / 算法 | 路径 | 定位与 v0.2 关键特性 |
|---|---|---|
| **基础示例与避障** | `controllers/{example_controller,path_follower,scene_controller,lane_change_avoid,simple_path_follower}.py` | 定速蛇形、纯跟踪弯前降速、跟车停车、以及配合 **Town04 高速 4 套施工封道预设** 自动换道绕行并归道（最近锥桶间距 `0.65 m`） |
| **KMPPI 物理模型** | `controllers/kmppi/controller.py` | 3DOF 动态自行车 + Pacejka、RBF 参数化、`K=2048` 对称采样；**v0.2 融合 CUDA 核 `2.4 ms`/周期（L4）** + C99/OpenMP CPU 核；支持 Chrono 宝马替身、轮胎参数辨识与 `OUTPUT="carsim"`；Town04 800 m 闭环偏差 RMS **`0.035 m`** |
| **KMPPI 世界模型** | `controllers/kmppi_learned/controller.py` | 基于 `kmppi_dream` 监督神经网络动力学（附带 7 组已训练权重）；**v0.2 融合 MLP + CUDA Graph `18.0 ms`/周期（L4）**，与原路径误差 **`0.0`**；Town04 800 m 闭环偏差 RMS **`0.022 m`** |
| **VLA 大模型 + 物理安全盾** | `controllers/vla_shield/controller.py` | **Slow-Fast 异步双频架构**：慢系统原生挂载微调后的 `Qwen/Qwen3-VL-4B-Instruct` LoRA（附带 48 MB 适配器 `models/qwen3_vl_4b_lora/`，亦支持 OpenAI / vLLM / Gemini / 零依赖 `sim_vla`）输出中文思维链 CoT、6 类意图与 12 点轨迹；快系统 20 Hz **SE(2) 延迟补偿 + 纵/横向 CBF + Kamm 摩擦圆**兜底；未见过验证集准确率 **`25.0% → 79.2%`**、ADE **`7.53 m → 0.56 m`**，CARLA 7 组闭环 0 碰撞 / 0.0 s 越界 |
| **多拓扑 NMPC（规控一体）** | `controllers/topo_nmpc/controller.py` | Frenet 动力学 + AL-iLQR 并行多拓扑优化（本车道 / 左换道 / 右换道 / 让行）+ 学习车道价值网络 + 在线 RLS 轮胎估计 + RSS 安全层；**v0.2 原生 C99 加速核将求解从 `174 ms` 降至 `5–9 ms`/帧**；Town04 五场景验收 **5/5** |
| **Gymnasium 强化学习** | `carsim_carla_bridge/gym_env.py` | 标准 `CoSimEnv` 接口，支持自定义奖励/观测、直接复用控制算法作策略、以及 `scripts/carla_pool.sh` + `AsyncVectorEnv` 多 CARLA 并行训练（2 环境 `17.9 步/秒`） |

<details>
<summary><b>展开查看：Qwen3-VL-4B-LoRA 微调与 CARLA 闭环 A/B 验收、Gymnasium 示例、KMPPI 权重与 NMPC 详情</b></summary>

#### Qwen3-VL-4B-Instruct QLoRA（4 地图 × 7 天气 · 1,240 均衡训 / 311 独立验）
| 评测指标（5 个完全未见过场景 · 24 帧分层高危集） | 裸基座（Zero-Shot） | Qwen3-VL-4B-LoRA（r=12, 48 MB） | 提升 |
|---|---:|---:|---|
| JSON 结构合法率 | 100.0% | **100.0%** | 稳定结构化输出 |
| **6 意图综合准确率**（制动/回归/停车/跟车/巡航/绕行） | 25.0% | **79.2%** | **+54.2%（3.17×）** |
| **12 点轨迹 ADE / 2.4 s 终点 FDE** | 7.525 m / 12.897 m | **0.561 m / 1.403 m** | **↓ 92.5% / ↓ 89.1%** |
| **目标车速 MAE** | 5.95 km/h | **3.64 km/h** | **↓ 38.8%** |

#### CARLA 0.9.16 真机闭环 A/B 消融（FP16 合并 LoRA，裸 VLA vs 物理安全盾）
| CARLA 场景 | 控制模式 | 碰撞 | 偏离车道 | 摩擦圆峰值 | 安全盾介入率 |
|---|---|---:|---:|---:|---:|
| 高速巡航 | LoRA + 物理安全盾 | **0** | **0.0 s** | **0.363** | 72.5% |
| 施工封道（锥桶） | 裸 LoRA ⇄ **+ 安全盾** | 0 ⇄ **0** | 8.3 s ❌ ⇄ **0.0 s ✅**（净距 0.70 m） | 0.149 ⇄ **0.740** | 0% ⇄ 47.1% |
| 前车急刹 | 裸 LoRA ⇄ **+ 安全盾** | 0 ⇄ **0** | 6.0 s ❌ ⇄ **0.0 s ✅** | 0.109 ⇄ **0.730** | 0% ⇄ 39.6% |
| 湿滑 μ=0.45 + 幻觉扰动 | 裸 LoRA ⇄ **+ 安全盾** | 0 ⇄ **0** | 7.1 s ❌ ⇄ **0.0 s ✅** | 1.658 ❌ ⇄ **0.820 ✅**（精准锁死 η=0.82） | 0% ⇄ 66.2% |

> 主要文件：[controller.py](carsim_carla_bridge/controllers/vla_shield/controller.py)、[vla_providers.py](carsim_carla_bridge/controllers/vla_shield/vla_providers.py)、[vla_safety.py](carsim_carla_bridge/controllers/vla_shield/vla_safety.py)、[vla_types.py](carsim_carla_bridge/controllers/vla_shield/vla_types.py)、[vla_lora_train.py](carsim_carla_bridge/controllers/vla_shield/vla_lora_train.py)，以及离线单测 [test_offline_vla_shield.py](carsim_carla_bridge/tests/test_offline_vla_shield.py)。

#### Gymnasium 快速示例（详见 [强化学习接口](docs/强化学习接口.md)）
```python
import gym_env
env = gym_env.CoSimEnv(carla_port=2100)  # 先运行 scripts/carla_pool.sh start 2100
obs, info = env.reset(seed=0)
obs, reward, terminated, truncated, info = env.step(env.action_space.sample() * 0.1)
```

#### KMPPI 世界模型附带权重（Town04 高速 40 s / 800 m，Chrono 宝马 20 m/s）
| 权重 | 偏差均方根 (m) | 最大偏差 (m) |
|---|---:|---:|
| `models/world_model.pt`（默认） | 0.022 | 0.168 |
| `models/world_model_wide.pt` | 0.024 | 0.170 |
| `models/wm_wide_H2_128.pt` | 0.026 | 0.172 |
| `models/wm_wide_H2_256.pt` | 0.024 | 0.170 |
| `models/peml/mse_branches.pt` | 0.022 | 0.170 |
| `models/peml/cc_b1_s100.pt` | 0.030 | 0.172 |
| `models/peml/peml_2tr.pt` | 0.030 | 0.171 |

#### 多拓扑 NMPC 五场景 CARLA 验收（详见 [NMPC 修复验收报告](docs/nmpc-validation-2026-10-02.md)）
| CARLA 场景 | 最终结果 | 最小包围盒间距 | 换道发起 / 取消 |
|---|---|---:|---:|
| 没有障碍 | PASS | 不适用 | 0 / 0 |
| 封闭本车道 | PASS（绕过并归道） | 0.63 m | 2 / 0 |
| 前车慢行 | PASS（左侧超车并归道） | 1.52 m | 2 / 0 |
| 旁车切入 | PASS（减速让行） | 18.02 m | 2 / 2 |
| 前车急刹 | PASS（稳停，无反复重试） | 5.05 m | 1 / 1 |

![急刹修复前后的换道决策事件](docs/images/nmpc-decisions.png)

> 额外离线回归为 8/9（`blocked_left` 仍存在右超未满足左超限制，碰撞/附着/间距均通过）。  
> 主要文件：[controller.py](carsim_carla_bridge/controllers/topo_nmpc/controller.py)、[_nmpc_fast.c](carsim_carla_bridge/controllers/topo_nmpc/_nmpc_fast.c) / [nmpc_fast.py](carsim_carla_bridge/controllers/topo_nmpc/nmpc_fast.py)、[nmpc_decision.py](carsim_carla_bridge/controllers/topo_nmpc/nmpc_decision.py)、[nmpc_value.py](carsim_carla_bridge/controllers/topo_nmpc/nmpc_value.py)、[train_value.py](carsim_carla_bridge/controllers/topo_nmpc/train_value.py)、[value_net.npz](carsim_carla_bridge/controllers/topo_nmpc/value_net.npz)、[nmpc_model.py](carsim_carla_bridge/controllers/topo_nmpc/nmpc_model.py)、[nmpc_solver.py](carsim_carla_bridge/controllers/topo_nmpc/nmpc_solver.py)、[nmpc_reference.py](carsim_carla_bridge/controllers/topo_nmpc/nmpc_reference.py)，以及单测 [test_nmpc_decision.py](carsim_carla_bridge/tests/test_nmpc_decision.py)、[test_nmpc_execution.py](carsim_carla_bridge/tests/test_nmpc_execution.py)、[test_nmpc_recovery.py](carsim_carla_bridge/tests/test_nmpc_recovery.py)、[test_nmpc_clearance.py](carsim_carla_bridge/tests/test_nmpc_clearance.py)。

</details>

---

## 🖥️ 远程使用与 CARLA 版本选择

### 远程使用（轻薄本 + 云端 GPU 服务器）

本地电脑只有集显时，可将 **CARLA、Python 后端与控制算法部署在云端 GPU 服务器**，本机仅运行 **CarSim 求解器与图形界面**，通过单条 SSH 隧道逐帧同步（无需本机公网 IP）。解压打包好的 Windows 启动包后，每次只需双击 **`启动远程仿真.exe`** 即可自动检环境、建隧道、连 CarSim 并启动界面（断网自动重连）。详阅 [远程使用指南](docs/远程使用指南.md)。

### 原版 CARLA 与改版 CARLA

两种 CARLA 均可与 CarSim 联合仿真且视觉位姿同步完全一致；**不确定先用原版**，仅当需要真实 `get_velocity()` / IMU 读数或悬架动画时再编译改版：

| 对比项 | 原版 CARLA 0.9.16 | 改版 CARLA 0.9.16（打 `carla_patches/` 自行编译） |
|---|---|---|
| 获取方式 | 官方直接下载（约 8 GB） | 自行编译（Ubuntu 约 150 GB / 2–3 h；Windows 约 165–200 GB） |
| 车身位姿、四轮转向与车轮转动 | ✅ 同步（兼容模式） | ✅ 同步（外部动力学接口） |
| 悬架行程（车轮上下跳动） | ❌ 无 | ✅ 同步 |
| `get_velocity()`、角速度、IMU 陀螺仪 | ❌ 读数为 0（IMU 陀螺仪为 0，加速度计为位姿差分） | ✅ CarSim 真实值 |
| 默认端口 / 界面状态 | `2000` / 黄色“兼容模式” | `3000` / 绿色“改版 CARLA：可用” |

本仓库 `carla_patches/` 包含全部补丁源码（不分发庞大的 UE4/CARLA 二进制）：
- `carla_0.9.16_external_dynamics.patch`：新增 `enable_external_dynamics()` / `apply_external_state()`，同时修复 CARLA 0.9.16 多轮车物理越界、Traffic Manager 死循环与后台线程崩溃；
- `carla_0.9.16_release_gil.patch`：Python 包等待服务器时释放 GIL，避免与相机回调死锁；
- `carla_0.9.16_linux_libpng_url_fix.patch`：Linux 编译期 libpng 下载地址修复。

<details>
<summary><b>展开查看：Ubuntu 改版 CARLA 一键编译步骤与 Python 包说明</b></summary>

1. 将 GitHub 账号关联到 Epic Games（免费，一次即可）。
2. `./scripts/build_ue4.sh`：下载并编译 CARLA 定制版 UE4（约 1 h、95 GB）。
3. `./scripts/build_carla.sh`：拉取 CARLA 0.9.16 源码 → 自动应用 `carla_patches/` 补丁 → 编译 Python 包与服务器（约 1 h）。
4. 将改版 `.whl` 安装至独立环境 `venv_build`：
   ```bash
   python3 -m venv venv_build
   venv_build/bin/pip install carla_src/PythonAPI/carla/dist/carla-0.9.16-cp310-cp310-linux_x86_64.whl numpy pillow shapely networkx
   venv_build/bin/python -c "import carla; print(hasattr(carla.Vehicle, 'apply_external_state'))"  # True
   ```
5. `bash scripts/install_desktop_icons.sh`，双击桌面 **CARLA CoSim Studio（改版）**；可用 `venv_build/bin/python carsim_carla_bridge/tests/test_modified_carla.py --port 3000` 验收。

> **Python `carla` 包说明**：改版包连改版服务器走外部动力学接口、连原版服务器自动降级兼容模式（同时保留对 TM 死循环和后台线程崩溃的修复）；桌面图标与 `start_studio.sh` 会自动优先使用 `venv_build`。Windows 编译见 [Windows 编译指南](carsim_carla_bridge/docs/Windows编译指南.md)。

</details>

---

## 🏗️ 系统架构与仓库结构

```
┌─ CARLA CoSim Studio ─────────┐  本机 TCP / JSON   ┌─ backend_server.py ──────────────┐   RPC   ┌─ CARLA 0.9.16 ─────────┐
│ C++17 · Dear ImGui · ImPlot  │ ── 命令 ─────────▶ │ carla 客户端                     │ ──────▶ │ 原版：兼容模式          │
│ 界面 · 多视图 · 自定义 X-Y    │ ◀─ 实时遥测 / 画面 │ CarSim 桥接 · 驾驶 · 数据采集    │         │ 改版：外部动力学接口    │
└──────────────────────────────┘                    └──────────────┬───────────────────┘         └────────────────────────┘
                                                                   │ ctypes (VS API) / PyChrono
                                                           ┌───────▼────────┐
                                                           │ CarSim / Chrono │
                                                           └────────────────┘
```

- **坐标与同步约定**：CarSim（ISO 8855：x 前 y 左 z 上）→ CARLA（x 前 y 右 z 上）执行 `y → -y`、`yaw → -yaw`、`pitch → -pitch`、`roll` 不变、车轮转角取反；CARLA 同步模式每帧步进 `帧周期 / t_step` 步，`apply_external_state` 阻塞提交确保 0 帧延迟（约 `0.65 ms`/帧）。

| 目录 | 内容 |
|---|---|
| `cosim_gui/` | C++17 图形界面与远程启动器（`launcher*.cpp`，启动包为 `启动远程仿真.exe`）；`third_party/` 已内置 ImGui / ImPlot / GLFW / json / stb_image / Font Awesome，离线可编译 |
| `carsim_carla_bridge/` | Python 后端、CarSim / PyChrono 桥接、控制器（KMPPI / 世界模型 / 多拓扑 NMPC / 示例）、数据采集与测试套件 |
| `carla_patches/` | CARLA 0.9.16 补丁：`carla_0.9.16_external_dynamics.patch`、`carla_0.9.16_release_gil.patch`、`carla_0.9.16_linux_libpng_url_fix.patch` |
| `scripts/` | Ubuntu：`build_ue4.sh`、`build_carla.sh`、`carla_server.sh`、`carla_mod_server.sh`、`start_studio.sh`、`stop_carla.sh`、`install_desktop_icons.sh`、`env.sh`、`carla_stop_lib.sh`；远程端：`remote_session.sh`、`install_remote_key.sh`、`build_remote_package.sh`；RL 并行池：`carla_pool.sh`；Windows（`scripts/windows/`）：`start_studio.bat`、`stop_carla.bat`、`install_shortcuts.bat`、`env.bat` |
| `docs/` | 完整中文文档（Ubuntu / Windows / 远程指南、界面操作手册、控制算法编写指南、场景与数据接口、强化学习接口、NMPC 验收报告、[测试与已知问题](docs/测试与已知问题.md)）；`docs/images/` 存放界面与验收截图 |

### v0.2 模块化目录清单

| 层级 | 模块文件 | 职责 |
|---|---|---|
| Python 后端 | [backend_carla.py](carsim_carla_bridge/backend_carla.py)、[backend_cosim.py](carsim_carla_bridge/backend_cosim.py)、[backend_io.py](carsim_carla_bridge/backend_io.py)、[backend_protocol.py](carsim_carla_bridge/backend_protocol.py) | CARLA 连接与世界管理、联合仿真调度、独立 I/O 线程、JSON/二进制帧协议 |
| 仿真会话 | [controller_loader.py](carsim_carla_bridge/controller_loader.py)、[run_checks.py](carsim_carla_bridge/run_checks.py)、[run_record.py](carsim_carla_bridge/run_record.py) | 算法热加载与参数解析、`.sim` 与导出变量校验、运行记录与 KPI 落盘 |
| 控制器加速核 | [_nmpc_fast.c](carsim_carla_bridge/controllers/topo_nmpc/_nmpc_fast.c) / [nmpc_fast.py](carsim_carla_bridge/controllers/topo_nmpc/nmpc_fast.py)、[_kmppi_cpu.c](carsim_carla_bridge/controllers/kmppi/_kmppi_cpu.c) / [kmppi_cpu.py](carsim_carla_bridge/controllers/kmppi/kmppi_cpu.py) | 多拓扑 NMPC 与 KMPPI 的原生 C99 / OpenMP 加速后端（缺编译器自动回退 NumPy） |
| C++ GUI (`cosim_gui/src/`) | [panel_cosim.cpp](cosim_gui/src/panel_cosim.cpp)、[panel_scenario.cpp](cosim_gui/src/panel_scenario.cpp)、[panel_world.cpp](cosim_gui/src/panel_world.cpp)、[ui_bottom_tabs.cpp](cosim_gui/src/ui_bottom_tabs.cpp)、[ui_viewport.cpp](cosim_gui/src/ui_viewport.cpp)、[tour.cpp](cosim_gui/src/tour.cpp) | 按页面拆分的联合仿真/场景/世界面板、CarSim 自定义 X-Y 曲线工作台、3D 视口与自动导览 |
| 远程启动器 (`cosim_gui/src/`) | [launcher_env.cpp](cosim_gui/src/launcher_env.cpp)、[launcher_ui.cpp](cosim_gui/src/launcher_ui.cpp)、[launcher_tour.cpp](cosim_gui/src/launcher_tour.cpp)、[launcher_internal.h](cosim_gui/src/launcher_internal.h) | 环境检测与 SSH 隧道、启动器界面与自动化测试 |

---

## 📖 使用文档与测试验证

| 文档 | 内容说明 |
|---|---|
| **[Ubuntu 使用指南](docs/Ubuntu使用指南.md)** | 从零安装、原版/改版 CARLA、Python 环境、编译界面、桌面一键启动、命令行与常见问题 |
| **[Windows 使用指南](docs/Windows使用指南.md)** | 从零安装、Python 与界面、一键启动、**接入真实 CarSim**、改版 CARLA 与常见问题 |
| **[远程使用指南](docs/远程使用指南.md)** | 轻薄本 + 云 GPU 服务器部署、`启动远程仿真.exe` 打包与日常使用 |
| **[界面操作手册](docs/界面操作手册.md)** | 每个页面与按钮详解、数据采集格式与常用操作流程 |
| **[控制算法编写指南](docs/控制算法编写指南.md)** | 算法格式、`exports` / `scene` 接口、`self.debug` / `self.draw` 调试与 5 个完整示例 |
| **[场景与数据接口](docs/场景与数据接口.md)** | `scene` 字段、坐标系与单位约定、运行记录 CSV 列定义 |
| **[强化学习接口](docs/强化学习接口.md)** | Gymnasium `CoSimEnv` 动作/观测/奖励/终止、并行加速与策略评估 |
| **[CarSim 导出变量清单](carsim_carla_bridge/docs/CarSim导出变量清单.md)** | CarSim 需配置的导出变量名称、单位与坐标约定 |
| **[Windows 编译指南](carsim_carla_bridge/docs/Windows编译指南.md)** | 在 Windows 上用 VS 2022 编译改版 CARLA |
| **[NMPC 修复验收报告](docs/nmpc-validation-2026-10-02.md)** | 多拓扑 NMPC 五场景实测曲线、修复前后对比与已知限制 |
| **[测试矩阵与 CARLA 已知问题](docs/测试与已知问题.md)** | 37 组完整离线/实机测试清单、CARLA 0.9.16 补丁修复与绕开策略、已知限制 |

> **v0.2 回归状态**：离线全套测试 **377 / 377 通过**，C++ 界面与远程启动器零警告编译并通过 `Xvfb` 视觉与 `F9` 纯曲线模式往返验证，Colab L4 + CARLA 0.9.16 联合仿真与加速核实测通过。完整测试明细与 CARLA 已知问题见 [测试矩阵与 CARLA 已知问题](docs/测试与已知问题.md)。

---

## 🙏 致谢

[python_carsim_env](https://github.com/dyZhou2001/python_carsim_env)（CarSim 接口，原作者 [dyZhou2001](https://github.com/dyZhou2001)） · [CARLA](https://github.com/carla-simulator/carla) · [Dear ImGui](https://github.com/ocornut/imgui) · [ImPlot](https://github.com/epezent/implot) · [GLFW](https://github.com/glfw/glfw) · [nlohmann/json](https://github.com/nlohmann/json) · [stb_image](https://github.com/nothings/stb) · [Font Awesome](https://fontawesome.com)
