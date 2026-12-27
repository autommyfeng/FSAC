# 27赛季无人系统组秋招大作业 —— FSAC 仿真规控与噩梦模式纯雷达闭环系统

基于 **ROS2 Jazzy + Gazebo Harmonic 8.16.0 + BetterLiDAR.Gazebo + PyTorch GPU** 搭建的无人驾驶方程式赛车（FSAC）全栈闭环仿真系统，**已完整攻克“噩梦模式”全部两项挑战**：
1. 在 Gazebo 赛车上实车挂载 **`BetterLiDAR.Gazebo` 赫赛 AT128P 128 线物理反射率激光雷达**，并将感知作业中基于真实 `dataset_fsds_at128_tall`（3,490 帧）训练的 **`Pillar-CenterPoint` 3D 点云检测与辨色网络** 经 Sim-to-Sim 域适应后部署为实时 GPU ROS2 推理节点，在 RViz2 中同步可视化 **实时 128 线点云** 与 **发光 3D 神经网络锥桶检测框**；
2. **完全关闭并替换官方模拟感知节点 `map_node`**（默认 `perception_mode:=lidar`），赛车从零先验出发，仅凭原始点云 + GPS + 磁力计自主完成 **首圈在线局部探索建图 -> 100% 精准 67 桶闭环锁定 -> 二圈 7.0 m/s 全速竞速**！

---

## 一、实测效果对比（基准模式 vs 噩梦模式纯雷达闭环）

在 `small_track_world.sdf`（37 蓝桶 + 30 黄桶 = 67 桶，全长 `102.4 m`）连续多圈实测对比：

| 指标 | 基准模式（`perception_mode:=sim`） | **噩梦模式（默认 `perception_mode:=lidar`，无 `map_node`）** |
| :--- | :---: | :---: |
| 感知输入源 | `autofuture_sim/map_node`（全图真值） | **`BetterLiDAR.Gazebo` AT128P 实时 `/lidar/points`（~4.3 万点/帧）** |
| 神经网络推理延迟（GTX 1650） | — | **`14.8 ~ 22.0 ms`（`46 ~ 68 FPS` 上限）** |
| 全赛道 SLAM 建图检出率 | 67 / 67（直接给定） | **`67 / 67`（TP=67, FP=0, FN=0，100.0%）** |
| 纯点云 SLAM 蓝/黄辨色准确率 | 100%（真值给定） | **`67 / 67`（100.0%，纯靠点云反光条物理特征）** |
| 首圈用时（探索建图 -> 自动闭环） | `19.22 s` | **`19.80 s`**（`4.3 m/s` 稳健探索 -> 自动触发 `LOOP CLOSED & LOCKED`） |
| 二圈竞速用时（最高 `7.0 m/s`） | `17.60 s` | **`17.22 s`** |
| 横向跟踪误差（CTE RMSE） | `0.309 m` | **`0.217 m`** |
| 全程最小锥桶中心净距 | `1.33 m`（零碰撞） | **`1.10 m`（车身半宽 `0.625 m`，零碰撞）** |

### 演示录屏与实时预览
- **噩梦模式 RViz2（实时 AT128P 点云 + 神经网络 3D 检测框 + 首圈动态建图到二圈竞速）**：[recordings/run-rviz-nightmare.mp4](recordings/run-rviz-nightmare.mp4)
- **噩梦模式 Gazebo 俯视录屏**：[recordings/run-gazebo-nightmare.mp4](recordings/run-gazebo-nightmare.mp4)
- 基准模式录屏：[recordings/run-rviz.mp4](recordings/run-rviz.mp4)、[recordings/run-gazebo.mp4](recordings/run-gazebo.mp4)

![噩梦模式 RViz2 实时可视化预览（AT128P 点云 + 3D 神经网络锥桶检测框 + 闭环赛车线）](recordings/preview-rviz-nightmare.png)

---

## 二、一键构建与一键运行

本机为 Ubuntu 22.04 + 系统 ROS Humble，采用 **Conda（RoboStack `ros_jazzy` + `conda-forge`）** 隔离管理 ROS2 Jazzy + Gazebo Harmonic 8.16.0 构建环境，并隔离 **`pytorch` GPU 环境**运行深度学习推理，彻底避免依赖冲突。

### 1. 一键构建（自动编译 `fsd_common_msgs`、`better_lidar`、`autofuture_sim`、`fsd_autonomy`）

```bash
/home/fyr/formula_racing/Homework-FSAC/build.sh
```

### 2. 一键运行（默认直接启动噩梦模式：Gazebo GUI + AT128P + GPU 雷达感知 + 规控 + RViz2）

```bash
/home/fyr/formula_racing/Homework-FSAC/run.sh
```

也支持按需切换模式或调速：

```bash
# 噩梦模式（默认，关闭 map_node，纯 BetterLiDAR + Pillar-CenterPoint 闭环）
/home/fyr/formula_racing/Homework-FSAC/run.sh perception_mode:=lidar v_max:=7.0

# 基准模式（使用官方 map_node 模拟感知）
/home/fyr/formula_racing/Homework-FSAC/run.sh perception_mode:=sim v_max:=7.0
```

---

## 三、系统架构与模块拆分

在 `src/fsd_autonomy` 中按职责完全解耦为 **5 个核心节点**（外加隔离的 GPU PyTorch 推理常驻进程）：

```mermaid
flowchart LR
    subgraph GZ["Gazebo Harmonic + BetterLiDAR.Gazebo"]
        SIM["small_track_world.sdf<br/>AckermannSteering + AT128P 挂载车头"]
        BRIDGE["ros_gz_bridge"]
        SIM --> BRIDGE
    end

    subgraph PERC["雷达深度学习感知子系统 (替代 map_node)"]
        LPN["lidar_perception_node<br/>地面调平 + ROI 滤波 + 坐标变换"]
        GPU["lidar_infer_worker (CUDA)<br/>Pillar-CenterPoint 3D 检测与辨色"]
        LPN <--> GPU
    end

    subgraph AUTO["fsd_autonomy (SLAM / 规划 / 控制 / 可视化)"]
        LOC["localization_node<br/>WGS84 ENU + 磁力计 + 运动补偿多帧投票 SLAM"]
        PLAN["planner_node<br/>首圈局部在线探索 -> 闭环锁定周期样条 + 速度规划"]
        CTRL["controller_node<br/>自适应 Pure Pursuit + Stanley 混合控制"]
        VIZ["visualizer_node<br/>RViz2 3D 点云 + 实时检测框 + 地图/路径/HUD"]
    end

    BRIDGE -- "/lidar/points (10Hz)" --> LPN
    BRIDGE -- "/lidar/points" --> VIZ
    LPN -- "/perception/lidar_cones (实时检测框)" --> VIZ
    LPN -- "/map/cones (替代 map_node)" --> LOC
    BRIDGE -- "/navsat, /magnetometer, /clock" --> LOC
    LOC -- "TF map->base_link->lidar_link<br/>/vehicle/odom, /slam/global_cones" --> PLAN
    PLAN -- "/planning/path, /planning/is_closed<br/>/planning/velocity_profile" --> CTRL
    LOC -- "/vehicle/odom" --> CTRL
    CTRL -- "/controller/cmd (Twist)" --> BRIDGE
    LOC --> VIZ
    PLAN --> VIZ
    CTRL -- "/control/lookahead_point, /control/metrics" --> VIZ
    VIZ -- "/viz/markers" --> RVIZ["RViz2 GUI"]
```

### 各模块核心实现逻辑

1. **实车 AT128P 挂载与 `BetterLiDAR` 集成（`car.sdf.xacro` + `small_track_world.sdf`）**
   - 在 `car.sdf.xacro` 车头位置 `(0.65, 0, 0.55)` 固定挂载 `at128_lidar`（128 线 × 1200 水平采样、±60° HFOV、10 Hz、`AT128_channel.lut.exr`），插件内置 `BelongsToModel` 自动屏蔽车体自身遮挡，地面添加 `BetterLidarPlugin` 漫反射属性，并通过 `static_transform_publisher` 广播 `base_link -> lidar_link` TF。

2. **雷达深度学习感知节点（`lidar_perception_node.py` + `lidar_infer_worker.py`）**
   - **跨环境零冲突 GPU 推理架构**：ROS2 Jazzy（Python 3.14）节点通过二进制管道与常驻的 `pytorch` CUDA 子进程通信，仅传输地面滤波后的 ~1,000 个 ROI 点（约 15 KB），在 GTX 1650 上实现 `14.8 ~ 22.0 ms` 实时推理。
   - **双话题解耦输出**：实时将 36 m 内全部神经网络检测输出至 `/perception/lidar_cones`（供 RViz2 渲染发光 3D 检测框），并将 22 m 内高置信度检测发布至 `/map/cones` 直接接管 `map_node`。

3. **运动补偿定位与多帧投票锥桶 SLAM（`localization_node.py` + `geo_utils.py`）**
   - 精确 WGS84 `Geodetic -> ECEF -> ENU` 定位（初始误差 `< 10^-9 m`）+ 磁力计前 5 帧自适应零偏标定；
   - 维护 200 帧时间戳位姿环形缓冲，按 `/map/cones` 扫描时间戳线性插值车辆位姿以消除高速转弯投影拖影；地标采用 `1.0 m` 空间最近邻关联 + **多帧加权颜色投票** + 2 帧确认门控，实现全赛道 **67/67 锥桶 0 误检、100.0% 颜色准确**。

4. **双阶段规控：首圈在线探索 -> 二圈闭环竞速（`planner_node.py` + `controller_node.py`）**
   - **Lap 1（`MAP` 模式）**：仅基于已发现锥桶做局部 Delaunay 异色边中心线提取，动态锚定车体当前位置并以 `4.3 m/s` 稳健前向探索，避免未闭环时路径索引非法回绕；
   - **Lap 2+（`RACE` 模式）**：当闭环弧长 `> 65 m`、首尾间距闭合且地图达 `≥ 58` 桶时自动触发 **`LOOP CLOSED & LOCKED`**，经 4 轮周期拉普拉斯平滑 + 周期三次样条（`256` 点、`102.4 m`）+ 曲率前/后向速度规划，无缝切换至 `7.0 m/s` 全速竞速。
   - 控制器采用速度自适应 Pure Pursuit（85%）+ Stanley（15%）混合横向控制、5.5 m 速度前瞻与阿克曼物理转角限幅。

5. **RViz2 噩梦模式全景可视化（`visualizer_node.py` + `rviz/fsd_sim.rviz`）**
   - 同步呈现：**AT128P 实时 128 线点云**（按强度彩虹着色）、**实时神经网络 3D 锥桶检测框与顶部发光信标**（`lidar_detections` 命名空间）、持久化 SLAM 蓝/黄锥桶圆柱、红色赛车 3D 模型、青色闭合中心线、红色 18 m 局部规划线、绿色前视跟踪球及实时模式/速度/CTE/圈数/检测数悬浮 HUD。

---

## 四、踩坑记录与最引以为豪的工程调优

1. **FSDS 到 `BetterLiDAR.Gazebo` 的 Sim-to-Sim 反光条域偏移定位与域适应（噩梦模式核心突破）**
   - 最初把在真实 `dataset_fsds_at128_tall`（3,490 帧，未见赛道 3D F1 `99.97%`、辨色 `99.81%`）上训好的 `Pillar-CenterPoint` 直接零样本部署到 Gazebo 的 `BetterLiDAR` 点云上时，出现了一个非常耐人寻味的现象：**3D 锥桶定位零样本直接达到 `40/40`（100% 精度/召回），但颜色分类只有 `50%`！**
   - 对 Gazebo 实测点云按每 `5 cm` 高度切片统计反射强度后立刻找到了根因：`dataset_fsds_at128_tall` 锥桶反光带位于**中上段 `[0.18, 0.30] m`**，而 `BetterLiDAR.Gazebo` 的 `.glb` 模型反光带位于**中下段 `[0.08, 0.18] m`**（蓝桶白带 `94.5` vs 黄桶黑带 `4.3`），导致垂直强度梯度符号恰好反转！
   - 我们采集 120 帧时间戳插值对齐的 `BetterLiDAR` 实测点云，配合 **50% 随机 Y 轴镜像翻转**对预训练权重执行 28 轮 Sim-to-Sim 域适应微调（75 秒），将 Gazebo 实测辨色准确率直接拉升至 **`100.0%`（静帧 `34/34`，全圈闭环 SLAM `67/67`）**，且完全没有死记赛道左右分布。

2. **Delaunay 原始中点折线的“锯齿曲率爆炸”平滑调优**
   - 原始 Delaunay 异色边中点拟合周期样条时最大曲率达 `max |κ| = 0.852 m^-1`（小于赛车物理最小转弯半径 `2.80 m`）。引入 4 轮周期拉普拉斯平滑后，`max |κ|` 骤降至 `0.279 m^-1`，弯道丝滑度质变，纯雷达闭环二圈稳定跑出 `17.22 s`、CTE RMSE 低至 `0.217 m`。

3. **Ubuntu 22.04 + Conda `ros_jazzy` 的 `libsystemd` 符号冲突与新版 `setuptools` 增量编译坑**
   - 通过 `run.sh` 中 `LD_PRELOAD=/lib/x86_64-linux-gnu/libsystemd.so.0` 优雅解决 conda 新版 `libsystemd.so.0` 与 Ubuntu 22.04 `glibc 2.35` 的 `removexattrat` 符号冲突；
   - 在 `build.sh` 中重编前清理 `fsd_autonomy` 旧缓存，确保反复执行 `./build.sh` 100% 幂等成功。

4. **双环境隔离下的实时 GPU 推理架构**
   - ROS2 Jazzy（Python 3.14）与深度学习 PyTorch CUDA（Python 3.10）无法直接混装；通过常驻子进程 + 二进制管道传输地面滤除后的稀疏点云，既保持两个 Conda 环境绝对纯净，又实现了稳定 `15~22 ms` 的低延迟 GPU 实时推理。

---

## 五、后续构想与改进方向

1. **TensorRT / C++ 全原生雷达感知节点**：将 `PillarFeatureNet + BEV FPN + CenterPoint` 全链路编译为 TensorRT FP16/INT8 引擎并用 C++ `rclcpp` 节点直接执行体素化与推理，将端到端延迟进一步压至 `< 5 ms`。
2. **因子图后端优化（GraphSLAM / GTSAM）**：在无 GPS 或 GPS 噪声较大场景下，基于锥桶数据关联引入回环约束与轮速/IMU 预积分，构建无漂移图优化后端。
3. **最小曲率赛车线（QP）与非线性 MPC 控制**：结合赛道边界安全裕度求解全局最小曲率赛车线，并引入动力学轮胎模型 MPC 进一步刷新圈速。
