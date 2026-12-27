# Changelog

## [1.0.0] - 2026-12-27 (Nightmare Mode Complete)
### Added
- **噩梦模式（纯雷达深度学习闭环）全面通关**：
  - 集成并编译 `src/BetterLiDAR.Gazebo`（`better_lidar` 插件），在 `car.sdf.xacro` 车头 `(0.65, 0, 0.55)` 实车挂载 Hesai AT128P 128 线物理反射率激光雷达，在 `small_track_world.sdf` 地面注入 `BetterLidarPlugin` 漫反射属性，并通过 `ros_gz_bridge` 桥接 `/lidar/points`。
  - 定位并解决 `dataset_fsds_at128_tall`（反光带 `[0.18, 0.30] m`）至 `BetterLiDAR.Gazebo`（反光带 `[0.08, 0.18] m`）的 Sim-to-Sim 域偏移，完成域适应微调并落盘模型 `src/fsd_autonomy/models/pillar_centerpoint_betterlidar.pth`（静帧 100% 精度/辨色，RMSE `3.1 cm`）。
  - 新增 `lidar_perception_node` 与常驻 CUDA 推理子进程 `lidar_infer_worker`，默认 `perception_mode:=lidar` 下**彻底关闭并替代 `map_node`**，以 `14.8 ~ 22.0 ms` 实时输出 `/perception/lidar_cones` 与 `/map/cones`。
  - 升级 `localization_node`（时间戳位姿插值运动补偿 + 多帧颜色投票 + 确认门控）、`planner_node` & `controller_node`（首圈在线探索 `MAP` -> 自动闭环锁定 -> 二圈 `7.0 m/s` 竞速 `RACE`）与 `visualizer_node` / `fsd_sim.rviz`（新增实时 AT128P 128 线点云与发光 3D 神经网络检测框可视化）。
  - 纯雷达闭环实测：**`67/67` 全赛道锥桶 100% 检出（FP=0, FN=0）、`67/67` 辨色 100% 准确**，首圈建图 `19.80 s` -> 二圈竞速 `17.22 s`，CTE RMSE `0.217 m`，最小净距 `1.10 m`（零碰撞）。
  - 新增噩梦模式演示视频（[recordings/run-rviz-nightmare.mp4](recordings/run-rviz-nightmare.mp4)、[recordings/run-gazebo-nightmare.mp4](recordings/run-gazebo-nightmare.mp4)）与预览截图，并全面更新 [README.md](README.md)。

## [0.4.0] - 2026-12-26
### Added
- 录制基准模式完整自主跑圈演示视频（[recordings/run-rviz.mp4](recordings/run-rviz.mp4)、[recordings/run-gazebo.mp4](recordings/run-gazebo.mp4)）与预览图。
- 编写项目文档 [README.md](README.md) 与更新日志 `CHANGELOG.md`，梳理架构、核心算法、实测数据、踩坑记录与改进构想。

## [0.3.0] - 2026-12-26
### Fixed
- 修复 Ubuntu 22.04 (`glibc 2.35`) 与 conda `ros_jazzy` 中 `libsystemd.so.0` 的 `removexattrat` 符号冲突，确保 `autofuture_sim::ConeMapSystem` 插件稳定加载。
- 锁定闭合赛道全局中心线重规划条件，消除跑圈中途路径索引跳变；单圈实测稳定在 `17.6 s`、CTE RMSE `0.309 m`、最小锥桶净距 `1.33 m`。
- 修复新版 `setuptools` 下重复运行 `build.sh` 报 `--uninstall` 异常的问题，保证一键构建 100% 幂等；优化全部节点 `SIGINT` 优雅退出。

## [0.2.0] - 2026-12-26
### Added
- 新增模块化 ROS2 功能包 `src/fsd_autonomy`：
  - `localization_node`：WGS84 ECEF->ENU 精确定位、磁力计自动零偏标定与全局锥桶地图关联。
  - `planner_node`：Delaunay 异色边中心线提取、4 轮周期拉普拉斯平滑、周期三次样条与曲率速度包络规划。
  - `controller_node`：速度自适应 Pure Pursuit + Stanley 混合控制与阿克曼物理限幅。
  - `visualizer_node` & `rviz/fsd_sim.rviz`：RViz2 3D 锥桶/车辆/规划线/跟踪点/HUD 可视化。
  - `launch/fsd_sim.launch.py`：统一启动 Gazebo GUI、桥接、模拟感知、规控与 RViz2。
- 新增一键构建脚本 `build.sh` 与一键运行脚本 `run.sh`；清理 `0_fsd_common` / `autofuture_sim` 嵌套 `.git` 目录，使全部源码纳入仓库跟踪。

## [0.1.0] - 2026-12-26
### Added
- 初始化 `Homework-FSAC` Git 仓库并配置 `.gitignore` 与基础仿真资产。
