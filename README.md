# Graduation-Project

本科毕业设计代码仓库

## Gazebo Fortress 交通信号灯仿真

在 Dev Container 中使用 ROS 2 Humble。容器镜像的依赖定义在 `.devcontainer/Dockerfile`。
从工作区根目录编译并加载功能包。

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

单独启动交通灯演示场景。

```bash
ros2 launch traffic_light_plugin traffic_light.launch.py
```

启动 PX4 Baylands 场景，交通灯默认位于园区道路转弯外侧的绿化边缘。
Launch 使用 `src/PX4-gazebo-models/worlds/baylands.sdf` 的安装副本，首次运行会按需从 Gazebo Fuel 下载 Baylands 和 Coast Water 模型。已有的 Fortress Fuel 缓存可直接使用，也可通过 `IGN_FUEL_CACHE_PATH` 指定缓存目录。

```bash
ros2 launch traffic_light_plugin baylands.launch.py
```

两个入口均支持 `gui:=false`、`pose:='x y z roll pitch yaw'` 以及
`red_seconds`、`green_seconds`、`yellow_seconds`。位姿采用世界坐标，长度单位为米，角度单位为弧度。默认灯色顺序为红、绿、黄，各持续 10、10、3 仿真秒。

车辆侧可订阅 `/traffic_lights/road_signal/state`（`std_msgs/msg/String`）。该话题由 Gazebo 插件的当前相位驱动，使用 `transient_local` 保留最新一次灯色。仿真时间由 `/clock` 提供。

```bash
ros2 topic echo /traffic_lights/road_signal/state --qos-durability transient_local
```
