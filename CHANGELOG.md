# Changelog

## [0.4.0] - 2026-12-26
### Added
- 录制完整自主跑圈演示视频（[recordings/run-rviz.mp4](recordings/run-rviz.mp4)、[recordings/run-gazebo.mp4](recordings/run-gazebo.mp4)）与预览图。
- 编写完整的项目文档 [README.md](README.md) 与更新日志 `CHANGELOG.md`，梳理架构、核心算法、实测数据、踩坑记录与改进构想。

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
