# nav_driver 架构

从工作区根目录加载 ROS 2 环境后，运行 `ros2 run nav_driver island_route_view`。Qt 界面支持选起终点、查看路线和启动 Gazebo。地图编号、裁断与参数用法见[海岛地图说明](README.md)。

## 工作区目录

| 位置 | 内容 |
| --- | --- |
| `src/nav_driver/nav_driver/` | Python 功能包，包含 Qt 界面、规划器、控制器和仿真启动逻辑 |
| `src/nav_driver/nav_driver/demo/` | 独立演示的 Python 模块。目前包含锥桶场景使用的 Prius 雷达点云与距离显示 |
| `src/nav_driver/launch/` | ROS 2 启动入口。海岛路线用 `prius_route.launch.py`，另有手动驾驶、雷达、道路道具和交通灯演示 |
| `src/nav_driver/map/island_v06/` | 可供规划读取的地图、人工裁断和地图生成源数据 |
| `src/nav_driver/model/` | Gazebo 世界、Prius 传感器配置及地形、建筑、路标等资产 |
| `src/nav_driver/tools/` | 地图重建、地图和路线绘图、图片视觉识别等离线工具 |
| `src/traffic_light_plugin/` | Gazebo 交通灯 C++ 插件、ROS 灯色节点和兼容启动入口 |
| `build/`、`install/`、`log/` | Colcon 构建、安装与运行输出。Qt 仿真默认把每次运行写入 `log/island-drive/` |

`package.xml` 声明依赖，`setup.py` 注册 `ros2 run` 命令并安装地图、模型和启动文件。`resource/nav_driver` 用于 ROS 2 发现功能包。

## 从选点到车辆执行

```mermaid
flowchart TD
    Map["partitions.geojson + turn-reviews.json"] --> Planner["island_route.py<br/>车道图、全局路线"]
    UI["island_route_view.py<br/>Qt 选点"] --> Planner
    Planner --> Route["route.json<br/>有向车道序列和路口动作"]
    Route --> Runner["island_route_simulation.py<br/>准备轨迹、启动和监控"]
    Runner --> Local["island_trajectory.py<br/>局部轨迹与走廊检查"]
    Local --> Speed["prius_speed_profile.py<br/>按曲率和加减速约束配速"]
    Speed --> Trajectory["trajectory.json<br/>出生位姿、轨迹点、目标速度"]
    Trajectory --> Launch["prius_route.launch.py + simulation.py<br/>加载世界、生成 Prius 和桥接"]
    Launch --> Gazebo["Gazebo Fortress"]
    Trajectory --> Control["prius_autonomy.py<br/>跟踪、停车和状态反馈"]
    Gazebo -->|里程计| Control
    Control -->|速度与转向请求| Guard["CommandGuard<br/>请求或里程计超时后清零"]
    Guard --> Gazebo
    Control -->|状态| Runner
    Runner --> UI
```

| 层 | 主要模块 | 职责 |
| --- | --- | --- |
| 地图和裁断 | `island_map.py`、`island_geometry.py`、`island_turn_review.py` | 处理有向车道标识、路口切口和人工通行裁断。审核界面写入 `turn-reviews.json` |
| 全局规划 | `island_route.py`、`route_search.py`、`route_astar.py` | 由地图构建转向图。Dijkstra 和 A* 共用道路长度代价与转向许可 |
| 局部轨迹 | `island_trajectory.py`、`island_centerline_anchors.py`、`island_cubic_fillet.py` | 将车道序列转换为有序走廊，按选点方法连接相邻路段，检查转向约束及车身扫掠。Qt 默认使用 `quintic_centerline` |
| 曲线和几何 | `prius_quintic_hermite.py`、`prius_trajectory.py` | 五次 Hermite 插值、三次 Bézier 接续、Prius 尺寸与转向约束 |
| 速度和跟踪 | `prius_speed_profile.py`、`prius_lateral_tracking.py`、`prius_autonomy.py` | 按曲率和加减速上限分配速度，使用后轴前馈与误差反馈跟踪，输出停车状态和行驶日志 |
| 仿真编排 | `island_route_view.py`、`island_route_simulation.py`、`simulation.py` | Qt 保存路线并启动后台进程。后台进程完成轨迹验证，启动 Gazebo，等待里程计并触发驾驶 |

## 输入数据和运行输出

- `map/island_v06/source.json.gz` 是地图重建输入。`tools/build_island_partitions.py` 结合场景模型生成 `partitions.geojson`，其中包含车道、路口和切口。
- `turn-reviews.json` 保存人工裁断。规划时人工裁断优先于地图生成器给出的转向候选。
- `route.json` 保存起终点、带方向的车道序列和路口动作。路网距离按参考轴计算。
- `trajectory.json` 在全局路线基础上增加 `spawn` 和 `trajectory`，轨迹行格式为 `[s, x, y, yaw, curvature, speed]`。
- `drive.csv` 记录车辆实际位姿、速度和控制指令。`launch.log` 记录 Gazebo 与 ROS 进程状态。两者和本次路线、轨迹保存在同一个运行目录中。
