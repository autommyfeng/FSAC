# 资产介绍

所有资产用于帮助你更快的完成作业，如果你觉得原有的配置一派胡言，可以随意拆掉或重写

- `autofuture_sim`：仿真相关的 package
  - Gazebo插件以及ros2节点，发布车辆坐标系下的锥桶位置（模拟感知节点）
- `0_fsd_common`：话题通信接口功能包，包含锥桶地图类型

## 启动

一个构建用于Gazebo仿真插件以及相关节点的启动脚本

``` bash
colcon build --packages-select autofuture_sim
```

启动后，你可以看到小车静止在 Gazebo 世界中

``` bash
source install/setup.bash
ros2 launch autofuture_sim sim_gazebo.launch.py
```
