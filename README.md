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

仿真入口位于 `src/nav_driver/launch`，Python 模块位于 `src/nav_driver/nav_driver`。模块职责和数据流见 [nav_driver 架构](docs/island_v06/architecture.md)。`traffic_light_plugin` 仍提供 `prius.launch.py` 和 `traffic_light.launch.py` 的兼容入口。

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

### 海岛地图 Island V0.6

从工作区根目录运行以下命令。预览模式可直接打开地图。Prius 模式需要先加载工作区环境。

```bash
bash src/nav_driver/model/island_v06/run_preview.sh
source install/setup.bash
bash src/nav_driver/model/island_v06/run_prius.sh P1
```

把 `P1` 换成 `P2` 可从另一座停车场启动。前视图像发布在 `/prius/camera/front/image_raw`。[模型与摆放说明](src/nav_driver/model/island_v06/README.md)

海岛的车道、公共路口和建筑编号见[地图划分说明](docs/island_v06/README.md)及[划分效果图](docs/island_v06/lane-partitions.png)。

从工作区根目录按编号搜索全局路线。规划器读取车道方向和人工裁断，导出车道序列与路口动作。

```bash
mkdir -p log/island-drive/manual
ros2 run nav_driver island_route P1 P2 --output log/island-drive/manual/route.json
```

地图点选入口为 `ros2 run nav_driver island_route_view`。选好起点和终点后，点击 **Generate route** 查看路线和动作，或点击 **Run simulation** 生成轨迹并自动驾驶。

其他起终点写法见[全局路线搜索](docs/island_v06/README.md#全局路线搜索)。

已有海岛路线时，可用以下入口叠加参考线。路线 JSON 的 `frame_id` 必须为 `island_v06`，`vehicle` 为 `prius`。可视化读取 `points` 二维坐标和含 `x`、`y`、`z`、`yaw_rad` 的 `spawn`。首点必须等于出生位置。

```bash
ros2 launch nav_driver prius_route.launch.py route_file:=/absolute/path/route.json
```

用界面导出的全局路线生成并验证 Prius 轨迹，再启动自主驾驶仿真。

```bash
RUN_DIR="$PWD/log/island-drive/manual"
ros2 run nav_driver island_trajectory "$RUN_DIR/route.json" --method quintic_centerline --output "$RUN_DIR/trajectory.json"
ros2 run nav_driver prius_speed_profile "$RUN_DIR/trajectory.json" --output "$RUN_DIR/timed.json"
ros2 launch nav_driver prius_route.launch.py route_file:="$RUN_DIR/timed.json" autonomous:=true tracking_method:=rear_feedforward drive_log:="$RUN_DIR/drive.csv"
```

在另一终端加载工作区环境后，运行 `ros2 service call /nav_driver/prius/start std_srvs/srv/Trigger '{}'`。停止服务为 `/nav_driver/prius/stop`。轨迹点保存为 `[s, x, y, yaw, curvature, speed]`，行驶日志记载参考位置、实际位置和跟踪误差。

### Prius 激光雷达与锥桶测试

```bash
source install/setup.bash
ros2 launch nav_driver prius_lidar.launch.py
```

独立的平地场景放置一辆 Prius 和两个施工锥桶。启动后会打开 Gazebo 和实时点云俯视窗口。点击 Gazebo 的 3D 视图后按方向键或 WASD 驾驶，按空格停车。车辆保持上一条指令，直到按下新的控制键。点云和测距随车辆移动持续更新。无窗口测试可传入 `gui:=false`，激光雷达仍需可用的渲染环境。

| ROS 2 话题 | 输出 |
| --- | --- |
| `/prius/lidar/scan/points` | `sensor_msgs/msg/PointCloud2` 原始点云 |
| `/prius/lidar/top_view` | `sensor_msgs/msg/Image` 点云俯视图 |
| `/prius/lidar/distance/left`、`/prius/lidar/distance/right` | `std_msgs/msg/Float32` 左右前方最近障碍物距离，单位米 |

距离以激光雷达为原点；测距窗口按平地测试的安装高度过滤地面点。当前场景左、右分别约为 5.52 m 和 7.47 m。某一侧没有有效障碍物回波时输出 `inf`。

### 单独运行交通灯

单独启动交通灯演示场景。

```bash
ros2 launch nav_driver traffic_light.launch.py
```

该入口支持 `gui:=false`、`pose:='x y z roll pitch yaw'` 以及
`red_seconds`、`green_seconds`、`yellow_seconds`。位姿采用世界坐标，长度单位为米，角度单位为弧度。默认灯色顺序为红、绿、黄，各持续 10、10、3 仿真秒。

车辆侧可订阅 `/traffic_lights/road_signal/state`（`std_msgs/msg/String`）。该话题由 Gazebo 插件的当前相位驱动，使用 `transient_local` 保留最新一次灯色。仿真时间由 `/clock` 提供。

```bash
ros2 topic echo /traffic_lights/road_signal/state --qos-durability transient_local
```
