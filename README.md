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

### 在 Baylands 试驾

```bash
ros2 launch nav_driver prius_baylands.launch.py
```

车辆从弯道前的直路起步。点击 Gazebo 的 3D 视图后，使用方向键或 WASD 驾驶，按空格停车。前视画面显示在 Gazebo 图像面板中，并以 `sensor_msgs/msg/Image` 发布到 `/prius/camera/front/image_raw`。

在另一个终端可检查图像流是否持续输出。

```bash
source install/setup.bash
ros2 topic hz /prius/camera/front/image_raw
```

在 Gazebo 中叠加主路和步道的几何中心线时，给 Baylands 启动命令加上 `centerlines:=true`。

```bash
ros2 launch nav_driver prius_baylands.launch.py centerlines:=true
```

同样可用于 `baylands.launch.py`。青色表示主路，黄色表示步道。标线贴地显示，没有碰撞体，也没有行驶方向或通行规则。

### 在地图上设置出生点和目标点

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to nav_driver
source install/setup.bash
ros2 run nav_driver baylands_picker
```

界面使用系统 PyQt5（Ubuntu 依赖 `python3-pyqt5`）和 ROS 2 Humble 的 `rclpy`。选择 **Spawn** 或 **Goal** 后在地图上点击，已有标记可拖动，按住 Shift 拖动标记可以调整箭头朝向。滚轮缩放，中键或右键拖动平移。选中标记后可在侧栏精调 X、Y、Z 和朝向，在地图获得焦点时也可用方向键每次移动 0.1 m，按住 Shift 则每次移动 1 m。底图只提供 X/Y，Z 需要按所在位置的路面高度填写。

**Publish spawn + goal** 将两个点作为一条 `geometry_msgs/msg/PoseArray` 发到 `/nav_driver/selection`。下游读取 `poses[0]` 为出生位姿，`poses[1]` 为目标位姿。消息的 `frame_id` 为 `baylands`，坐标使用 Gazebo 世界坐标和米，朝向用四元数。发布采用可靠、瞬态本地 QoS 和深度 1。只在点击发布时更新，后来启动的兼容订阅者可在界面仍运行时收到最近一次发布。

```bash
ros2 topic echo /nav_driver/selection geometry_msgs/msg/PoseArray --qos-durability transient_local --once
```

点击 **Copy spawn launch command** 可复制带有 `prius_pose` 的启动命令，用所选出生点开启一次新的仿真。**Save JSON** 和 **Open JSON** 可以保存并复用两个位姿。目标点通过 ROS 2 话题交给后续规划节点。

### 在 Baylands 划分道路区段

```bash
source install/setup.bash
ros2 run nav_driver baylands_lane_editor
```

独立划分工具使用 PyQt5 和 Shapely。ROS 依赖名为 `python3-shapely`。选择 **Dark road**、**Yellow path**、**North parking lot**、**South parking lot** 或 **Light grey paving**（灰白色人行道和混凝土铺装），然后用滚轮放大，用中键或右键拖动平移。草地、水面、道路隔离岛和停车场绿化岛无法选中。标注黄色步道会单独保存为 `path`，下游可以按通行规则过滤。

**Trunk cuts** 模式下，在同一条道路带内点两下。程序会沿两点确定的直线向两端延伸，裁到相交的两侧边缘。重复一次，便可保存两条切线围出的区段。如果两条切线在环路上围出两个区域，在高亮区域内再点一次即可选定。右侧可以查看已保存编号。**Undo last step** 或 Ctrl+Z 可以撤销，Esc 放弃正在编辑的两刀。

**Trunk polygon** 模式下，沿边界顺序点击至少三个顶点，再按 **Close & save polygon** 闭合并编号。多边形必须完整位于所选路面内，也可以用 Ctrl+Z 逐点撤销。

先沿长直道或长弯道标主干道，把面向岔口的一端切到两侧路缘，给路口留出空白。切换到 **Junction** 后选择主路、黄色步道、南北停车场或灰白色铺装，然后点击该地表内的空白区域，界面会预览由已保存主干道边界和实际路缘围出的连续区域，用黄色标出相接边，并列出相邻主干道编号。如果高亮延伸到下一个路口，先补齐缺失的主干道端边。确认后点 **Save junction**，保存为 `J001` 等独立编号。JSON 的 `connections` 保存相邻区段编号 `section_id` 和相接边 `boundary`；连接是几何邻接，后续可以为它补上单向通行和允许转弯动作。 如果闭环由不同地表边界组成，在 **Junction** 模式勾选 **Combine connected surfaces**。预览会跨越实际相接的地表，保存时在 `surfaces` 中列出涉及的地表类型。独立的草地、水面和间隙仍将区域隔开。

在 **Junction actions** 模式下，点击地图或右侧列表中的已保存岔口，选择绿色入口和橙色出口，再选 Follow（沿当前连接自然延续）、Straight（直行）、Turn Left、Turn Right、U-turn（掉头）、Change Lane Left（向左变道）或 Change Lane Right（向右变道）。**Focus entry, junction and exit** 会将三块区域同时纳入视野。**Save action** 把有序的入口和出口及其动作写入该岔口的 `maneuvers`。反向通行允许时，保存会自动补齐缺失的反向动作。左转与右转互换，Follow、Straight、U-turn 和变道在反向保持同一动作。反向经过变道连接时，车头朝向和横向位移同时反转，相对车头的变道侧保持相同。已保存的反向动作若与镜像规则不同，界面会提示核对。选 **Unassigned** 后保存可清除当前方向的动作。

已完成的区段、有效切线和多边形草稿会自动保存到 `src/nav_driver/map/baylands_lanes.json`。也可以用 `--output /path/to/map.json` 管理多份地图，重新打开同一路径可继续标注。JSON 的 `segments` 记录稳定编号、路面类型、选区方式、切线或有序顶点，以及 Polygon 格式的外环和内环。所有坐标均为 `baylands` 世界坐标，单位米。该文件采用本地平面坐标，使用 GeoJSON 形式描述几何。切线围出的区域取决于选定的道路带，每条区段和岔口带有 `direction` 属性，默认 `bidirectional`（双向）。`one_way` 表示单向，启用单向时还需为规划器指定允许的起止方向。

区段级 `vehicle_access` 优先于 `vehicle_access_defaults` 中的路面默认值。`allowed` 表示开放，`review_required` 表示待确认，`destination_only` 表示只能从已标注连接到达，路线在此结束。构建车网时使用 `connections` 中已标注的连接。停车场的对外连接仅保留 `J054`、`J050`、`J060`、`J069` 四个入口，`J071` 从 `J015` 到达，`L081` 和 `L082` 通过 `J011` 接入车网。

### 单辆 Prius 路线预览

```bash
source install/setup.bash
ros2 run nav_driver baylands_route
```

在 Qt 俯视图上选起点和终点，或点击 **Demo route** 查看驶往景观点的示例。规划使用已标注的连接和有向动作。点击右侧动作可跳到对应位置，**Play** 会移动地图上的 Prius 标记。

**Open Gazebo** 会在所选起点生成一辆 Prius，并在场景里绘制整条路线和终点标记。Qt 回放和 Gazebo 路线标记用于预览，Gazebo 内可用 WASD 手动驾驶。**Export JSON** 会保存出生位姿、路线坐标、区段编号和动作序列。可用以下命令在 Gazebo 中重开已导出的路线。

```bash
ros2 launch nav_driver prius_route.launch.py route_file:=/absolute/path/to/baylands_route.json
```

### 单辆 Prius 自主驾驶

首次使用先运行 `colcon build --symlink-install --packages-select nav_driver`，随后加载 `install/setup.bash`。

在同一个 Qt 窗口选点，或点击 **Demo route**，然后点击 **Start autonomous drive**。该按钮会重新生成并校验可跟踪轨迹，以约 1 m/s 的速度上限在 Gazebo 闭环行驶。选点太靠近路缘或转弯半径不足时，界面显示需要调整的区段。已打开手动试驾时，先关闭该 Gazebo 实例。

曲率或车身净空校验失败时，俯视图会标出限制位置，右侧显示区段、世界坐标和失败原因。典型操作是沿同一车道把起点或终点挪离弯道与路缘，再重新生成轨迹。

北停车场的 `L092 ↔ J054 ↔ J002 ↔ L002` 使用局部车辆姿态规划。跨界位置随起终点重新计算，并按原有区段顺序逐段验证。停车姿态放不下车时，Qt 会提示并在能找到替代点时标出建议位置，等待手动确认。开始自动驾驶后，橙色线表示车辆实际使用的参考轨迹。所有自主路线均检查规划点之间的车身扫掠范围。

**Stop** 停车，**Close Gazebo** 关闭仿真。自主模式使用 Gazebo 真值里程计、Pure Pursuit 和独立的命令看门狗，避免键盘和自主节点同时控制车辆。日志写入 `ROS_LOG_DIR` 或 `~/.ros/log` 下的 `prius-drive-*.csv`，鼠标悬停在界面底部提示上可查看路径。

从 Qt 启动的每次仿真都有独立的 Gazebo 通信分区和 ROS 名称前缀。命令行并行启动多套路线仿真时，可为每套仿真指定不同的 `session:=prius_run_a` 等名称。此时 ROS 话题和服务前面加上对应的会话名，例如 `/prius_run_a/nav_driver/prius/start`。

#### 复跑验证

```bash
source install/setup.bash
python3 src/nav_driver/tools/prius_validation_routes.py log/prius-validation
case_name=straight  # 依次使用 straight、curve、demo
ros2 launch nav_driver prius_route.launch.py gui:=false autonomous:=true \
  route_file:="$PWD/log/prius-validation/$case_name.json" \
  drive_log:="$PWD/log/prius-validation/$case_name.csv"
```

另开终端加载同一工作区，调用 `ros2 service call /nav_driver/prius/start std_srvs/srv/Trigger '{}'` 启动。CSV 出现 `arrived` 后关闭这一轮仿真，再运行下一轮。全部完成后运行 `python3 src/nav_driver/tools/prius_validation_routes.py log/prius-validation --audit`。

通过标准为末速低于 0.08 m/s、终点误差低于 0.35 m、最大横向误差低于 0.35 m，且记录的车辆轮廓始终在路线允许区域内。直线案例增加了 0.11 rad 的初始航向偏差。

| Gazebo 实测路线 | 里程 | 最大横向误差 | 停车误差 | 车身越界采样 |
| --- | ---: | ---: | ---: | ---: |
| `L012` 直线 | 12.00 m | 0.074 m | 0.161 m | 0 |
| `L005 → J004` 缓弯 | 39.85 m | 0.050 m | 0.157 m | 0 |
| `L012 → J013 → L013 → J015 → J071` | 121.74 m | 0.215 m | 0.169 m | 0 |

停车保护使用 `fault.json` 重跑直线。在速度达到约 0.5 m/s 后，分别调用 `/nav_driver/prius/stop`、暂停本次仿真的 `prius_feedback_bridge` 进程、终止本次仿真的 `prius_route_controller` 进程。验收读取 Gazebo 中实际车辆位姿，要求触发后位移小于 1.35 m 且停车后 1 秒漂移小于 0.03 m。三种实测触发后的位移分别为 0.246 m、0.327 m、0.266 m，停车后的漂移均低于 0.001 m。恢复里程计后，车辆等待重新发出启动指令。

北停车场验证使用同样的流程，`case_name` 依次设为 `parking_near`、`parking_center`、`parking_reverse`，最后在审计命令后加 `--parking`。三条实测停车误差依次为 0.204 m、0.178 m、0.193 m，记录的车身越界采样均为零。另在 `L002` 的 `(-35, 160)` 附近确认了靠路缘选点会被起步前检查拦截。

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
