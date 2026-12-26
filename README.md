# 27赛季无人系统组秋招大作业 —— FSAC 仿真规控与可视化系统

基于 **ROS2 Jazzy + Gazebo Harmonic 8.16.0** 搭建的无人驾驶方程式赛车（FSAC）闭环仿真与规划控制系统。赛车仅依赖仿真传感器话题（`/navsat` GPS、`/magnetometer` 磁力计与 `/map/cones` 车体系锥桶感知），自主完成定位建图、Delaunay 中心线规划、曲率约束速度规划、自适应 Pure Pursuit + Stanley 混合控制与 RViz2 全要素实时可视化。

---

## 一、运行效果与实测指标

在 `small_track_world.sdf`（37 个蓝桶 + 30 个黄桶，全长约 `102.4 m` 的闭合赛道）连续多圈实测数据：

| 指标 | 实测结果 |
| :--- | :--- |
| 规划闭合中心线长度 | `102.4 m`（256 个均匀重采样路径点，间距 `0.4 m`） |
| 规划速度包络 | 直道 `7.00 m/s`，急弯自动减速至 `3.88 m/s` |
| 单圈用时（Lap 1 / Lap 2 / Lap 3） | `19.22 s` / `17.60 s` / `17.66 s` |
| 稳态横向跟踪误差（CTE RMSE） | `0.309 m`（直道低至 `0.015 ~ 0.07 m`） |
| 全程最小锥桶中心净距 | `1.33 m`（车身半宽 `0.625 m`，零碰撞） |

运行录屏与预览截图位于 [recordings/](recordings/) 目录：
- RViz2 可视化运行视频：[recordings/run-rviz.mp4](recordings/run-rviz.mp4)
- Gazebo Harmonic 俯视运行视频：[recordings/run-gazebo.mp4](recordings/run-gazebo.mp4)

![RViz2 实时可视化预览](recordings/preview-rviz.png)

---

## 二、一键构建与一键运行

本机为 Ubuntu 22.04 + 系统 ROS Humble，为了避免与深度学习环境及旧版 Gazebo 发生依赖冲突，采用 **Conda（RoboStack `ros_jazzy` + `conda-forge`）** 隔离管理 ROS2 Jazzy + Gazebo Harmonic 8.16.0 构建与运行环境。

### 1. 一键构建

```bash
/home/fyr/formula_racing/Homework-FSAC/build.sh
```

脚本内部自动清理系统 ROS Humble 环境变量、激活 `conda activate ros_jazzy` 并执行 `colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release`，依次编译 `fsd_common_msgs`、`autofuture_sim` 与 `fsd_autonomy`。

### 2. 一键运行（同时启动 Gazebo GUI + 全部规控节点 + RViz2）

```bash
/home/fyr/formula_racing/Homework-FSAC/run.sh
```

也支持按需传参，例如调整最高巡航速度或仅启动 Gazebo：

```bash
/home/fyr/formula_racing/Homework-FSAC/run.sh v_max:=6.0
/home/fyr/formula_racing/Homework-FSAC/run.sh use_rviz:=false
```

---

## 三、系统架构与模块拆分

为了避免把定位、规划、控制和可视化硬耦合在一个脚本里，我新建了独立的 `src/fsd_autonomy` 功能包，将系统拆解为 4 个职责单一、通过标准 ROS2 话题解耦的节点：

```mermaid
flowchart LR
    subgraph GZ["Gazebo Harmonic + autofuture_sim"]
        SIM["small_track_world.sdf<br/>AckermannSteering + ConeMapSystem"]
        BRIDGE["ros_gz_bridge"]
        MAPN["map_node (车体系锥桶)"]
        SIM --> BRIDGE
        SIM --> MAPN
    end

    subgraph AUTO["fsd_autonomy (自研核心功能包)"]
        LOC["localization_node<br/>WGS84 ENU + 磁力计标定 + 锥桶关联建图"]
        PLAN["planner_node<br/>Delaunay + 拉普拉斯平滑周期样条 + 速度规划"]
        CTRL["controller_node<br/>自适应 Pure Pursuit + Stanley 混合控制"]
        VIZ["visualizer_node<br/>RViz2 3D MarkerArray + HUD"]
    end

    BRIDGE -- "/navsat, /magnetometer, /clock" --> LOC
    MAPN -- "/map/cones (base_link)" --> LOC
    LOC -- "TF map->base_link<br/>/vehicle/odom" --> PLAN
    LOC -- "/slam/global_cones" --> PLAN
    PLAN -- "/planning/path<br/>/planning/velocity_profile" --> CTRL
    LOC -- "/vehicle/odom" --> CTRL
    CTRL -- "/controller/cmd (Twist)" --> BRIDGE
    LOC --> VIZ
    PLAN --> VIZ
    CTRL -- "/control/lookahead_point<br/>/control/metrics" --> VIZ
    VIZ -- "/viz/markers" --> RVIZ["RViz2 GUI"]
```

### 各模块核心实现逻辑

1. **定位与建图（`localization_node.py` + `geo_utils.py`）**
   - **WGS84 精确坐标转换**：依据 `small_track_world.sdf` 设定的参考原点 `(23.1291°, 113.2644°, 0)`，使用完整 WGS84 椭球 `Geodetic -> ECEF -> ENU` 变换（而非粗略平面近似），实测初始位姿误差 `< 10^-9 m`。
   - **磁力计自适应零偏标定**：发车静止前 5 帧自动采集地磁场参考向量 $\vec{B}_0$，利用 ENU 坐标系下车体逆时针旋转 $\psi$ 对应磁向量顺时针旋转 $-\psi$ 的关系实时解算航向角与横摆角速度，不写死特定地磁偏角。
   - **全局锥桶地图关联**：订阅 `transient_local` QoS 的 `/map/cones`，将车体系检测转换至 `map` 系，按颜色 + `1.0 m` 最近邻半径关联并以指数滑动平均（EMA）维护全局锥桶地标。

2. **路径与速度规划（`planner_node.py`）**
   - **Delaunay 三角剖分中心线提取**：对全局蓝/黄锥桶点集做 Delaunay 剖分，筛选长度在 `[2.2 m, 8.5 m]` 范围内的异色边（一蓝一黄）并取中点。
   - **航向一致性链式排序与闭环判定**：从车体前方最近中点出发，利用 `cos(θ) >= 0.15` 角度约束与距离加权代价依次串联中点，防止在窄椭圆弯道处错误跨赛道跳跃；再通过叉积投票确认“左蓝右黄”行驶方向。
   - **周期拉普拉斯平滑 + 周期三次样条（Periodic CubicSpline）**：先对有序中点做 4 轮周期拉普拉斯平滑，再按弧长拟合 $C^2$ 连续周期样条并每 `0.4 m` 均匀重采样。
   - **曲率约束前向/后向速度规划**：由样条一、二阶导数解析求解曲率 $\kappa(s)$，按最大侧向加速度 $a_{lat,max}=4.2\text{ m/s}^2$ 限速后，执行前向加加速约束与后向制动约束双向扫描，实现入弯前提前平滑减速、出弯顺畅加速。

3. **轨迹跟踪控制（`controller_node.py`）**
   - **速度自适应前视距离**：$L_d = \text{clip}(2.1 + 0.35 v,\ 2.1,\ 5.0)\text{ m}$，低速灵活、高速防画龙。
   - **Pure Pursuit + Stanley 混合横向控制**：以 Pure Pursuit 几何曲率为主（85%），叠加温和的 Stanley 横向误差与航向误差阻尼项（15%），明显减轻连续急弯处的切内弯稳态偏移。
   - **前瞻速度预览与阿克曼物理限幅**：取前方 `5.5 m` 窗口内速度包络最小值作为目标速度，按最大加/减速度斜坡滤波，并将指令横摆角速度严格钳位在 $|\omega| \le \frac{v \tan(0.50)}{1.60}$ 之内，匹配 `car.sdf.xacro` 的转向限位。

4. **RViz2 可视化（`visualizer_node.py` + `rviz/fsd_sim.rviz`）**
   - 通过 `/viz/markers` 同步渲染：蓝/黄 3D 锥桶标记、红色赛车 3D 车体与绿色航向箭头、青色全局闭合中心线、高亮红色前方 `18 m` 活跃规划曲线、绿色前视跟踪球及牵引连线、历史行驶轨迹尾迹、实时速度/CTE/圈数悬浮 HUD，并额外保留可勾选的 `/planning/delaunay_edges` 调试图层。

---

## 四、踩坑记录与重点逻辑调优

做这个作业过程中踩了不少非常真实的工程坑，把最有价值的几个记在这里：

1. **Delaunay 原始中点折线的“锯齿曲率爆炸”问题（最满意的一次算法调优）**
   - 一开始直接拿 Delaunay 异色边中点拟合周期样条，跑离线校验脚本时发现最大曲率竟然高达 `max |κ| = 0.852 m^-1`（对应转弯半径 `1.17 m`），远小于赛车的物理最小转弯半径 `1.60 / tan(0.52) ≈ 2.80 m`！原因在于左右两侧锥桶并非严格对称排布，相邻三角形的异色边中点会来回微幅抖动，三次样条强制穿过每个点就会剧烈震荡。
   - 后来在拟合样条前加入了 **4 轮周期拉普拉斯平滑**（$p_i \leftarrow 0.25 p_{i-1} + 0.5 p_i + 0.25 p_{i+1}$），实测最大曲率瞬间从 `0.852` 降到 `0.279 m^-1`（最小转弯半径 `3.58 m`），同时保持了 `> 1.75 m` 的锥桶安全净距。实车跑起来后弯道丝滑非常多，单圈稳定跑进 `17.6 s`。

2. **Ubuntu 22.04 + Conda `ros_jazzy` 加载 Gazebo 插件报 `undefined symbol: removexattrat`**
   - 第一次启动仿真时，GPS 和磁力计全正常，但 `ConeMapSystem` 世界插件死活加载失败，日志里报 conda 的 `libsystemd.so.0` 找不到 `removexattrat` 符号。查下来是因为 Ubuntu 22.04 的系统 glibc 是 `2.35`，而 conda-forge 新编译的 `libsystemd.so.0.46` 依赖了 glibc 2.39 新增的系统调用封装。
   - 在 `run.sh` 里通过 `LD_PRELOAD=/lib/x86_64-linux-gnu/libsystemd.so.0` 优先加载宿主系统库，完美解决，同时不破坏任何 conda 环境文件。

3. **嵌套 Git 仓库与新版 `setuptools` 增量编译坑**
   - 初始模板里的 `src/0_fsd_common` 和 `src/autofuture_sim` 内部自带 `.git` 目录，直接 `git add` 会变成没有 `.gitmodules` 的残缺 gitlink，别人 clone 仓库时代码会是空的；已清理内部 `.git` 使全部源码完整纳入主仓库版本控制。
   - 另外 conda 环境自带新版 `setuptools`，`colcon build --symlink-install` 和二次重编 Python 包时会触发 `--editable` / `--uninstall` 不识别错误；在 `build.sh` 中改为标准构建并在重编前自动清理 `fsd_autonomy` 旧缓存，确保反复执行 `./build.sh` 100% 幂等成功。

4. **中段无意义重规划导致索引跳变**
   - 早期测试发现车跑着跑着 `planner_node` 会反复重规划，导致路径起点索引发生突变、瞬间拉大 CTE。改为“地图锥桶数达到闭合规模（≥ 60 个）后锁定全局中心线”后，单圈 CTE RMSE 从 `0.417 m` 稳步收敛至 `0.309 m`。

---

## 五、后续构想与改进方向

1. **接入真实点云感知（噩梦模式衔接）**：将 `BetterLiDAR.Gazebo` AT128P 雷达挂载至 `car.sdf.xacro`，并把在感知子系统作业中训练好的 `Pillar-CenterPoint`（实测 3D F1=99.67%、79.4 FPS）封装为 ROS2 推理节点，替换当前的模拟感知节点 `map_node`，实现真正的“原始点云 -> 3D 锥桶检测 -> 局部建图 -> 规控”端到端闭环。
2. **盲区渐进式在线局部规划**：当前 `map_node` 一次性输出全图 67 个锥桶；若面对真实传感器 `15~20 m` 视距限制，首圈应采用“局部视场内前向 Delaunay 树搜索 + 动态延长”，完成首圈回环检测后再切换全局最优赛车线。
3. **最小曲率赛车线与非线性 MPC 控制**：进一步利用二次规划（QP）求解带赛道宽度硬约束的最小曲率赛车线（Minimum-Curvature Racing Line），配合考虑轮胎侧偏刚度的非线性 MPC，将单圈速度继续推向物理抓地力极限。
