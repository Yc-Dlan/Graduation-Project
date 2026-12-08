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

仿真入口位于 `src/nav_driver/launch`，Python 模块可放在 `src/nav_driver/nav_driver`。场景和独立模型位于 `src/nav_driver/model`。已有的 `ros2 launch traffic_light_plugin ...` 命令在构建并加载 `nav_driver` 后仍可用。

### Prius 键盘驾驶和相机

```bash
ros2 launch nav_driver prius.launch.py
```

这个入口使用平地演示场景。Prius 出生时朝向交通灯，Gazebo 窗口中的图像面板显示实时前视画面。点击 3D 视图后使用键盘。

| 按键 | 操作 |
| --- | --- |
| ↑ 或 W | 直行 |
| ↓ 或 S | 倒车 |
| ← 或 A | 向左转弯前进 |
| → 或 D | 向右转弯前进 |
| 空格 | 停车并回正 |

车辆保持上一次指令，直到按下新的控制键。驾驶由键盘控制，交通灯按设定周期切换，并通过 `/traffic_lights/road_signal/state` 发布当前灯色。

前、后、左、右相机分别在 `/prius/camera/{front,back,left,right}/image_raw` 发布 ROS 2 图像。首次启动时，如果本地 Fuel 缓存缺少 Prius 车身和网格，程序会下载这个依赖。

### 单独运行交通灯

单独启动交通灯演示场景。

```bash
ros2 launch nav_driver traffic_light.launch.py
```

启动 PX4 Baylands 场景，交通灯默认位于园区道路转弯外侧的绿化边缘。
Launch 使用 `src/nav_driver/model/baylands/baylands.sdf` 的安装副本，首次运行会按需从 Gazebo Fuel 下载 Baylands 和 Coast Water 模型。已有的 Fortress Fuel 缓存可直接使用，也可通过 `IGN_FUEL_CACHE_PATH` 指定缓存目录。

```bash
ros2 launch nav_driver baylands.launch.py
```

两个入口均支持 `gui:=false`、`pose:='x y z roll pitch yaw'` 以及
`red_seconds`、`green_seconds`、`yellow_seconds`。位姿采用世界坐标，长度单位为米，角度单位为弧度。默认灯色顺序为红、绿、黄，各持续 10、10、3 仿真秒。

车辆侧可订阅 `/traffic_lights/road_signal/state`（`std_msgs/msg/String`）。该话题由 Gazebo 插件的当前相位驱动，使用 `transient_local` 保留最新一次灯色。仿真时间由 `/clock` 提供。

```bash
ros2 topic echo /traffic_lights/road_signal/state --qos-durability transient_local
```
