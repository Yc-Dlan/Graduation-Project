# Island V0.6 车道与地块划分

[划分效果图](lane-partitions.png)的左侧是全岛，右侧放大中央十字路口 `J19` 和斜交路口 `J65`。颜色用于区分地图对象，坐标采用 Gazebo 的 `island_v06` 世界坐标，单位为米。

[地图数据](../../src/nav_driver/map/island_v06/partitions.geojson)按以下层级组织。

| 对象 | 编号示例 | 含义 |
| --- | --- | --- |
| 主路 | `M02 → M02:4 → M02:4/L1、L2` | 道路、两个路口之间的路段、两条子车道。沿原中心线的正向看，`L1` 在右，`L2` 在左。|
| 黄路 | `A01 → A01:1` | 按路口划分路段，无子车道。 |
| 公共路口 | `J19` | 独立多边形，`approaches` 列出相邻路段、入口位置与各路段的车道编号。 |
| 切口 | `M02:4/G2` | 连接公共路口和接入路段的一条直线，双方共享这条边。 |
| 停车区 | `P1`、`P2` | 单独区域，记录与主路的接入口。 |
| 建筑 | `BLD-SW-05` | 取自 Gazebo 实例 `sw_5_house`。按象限和实例序号稳定编号，`building_use` 留空，可在任务定义里赋予商店、家、饭店等名称。 |
| 自然地块 | `G001`、`W01` | 草地和海面。草地是地表层，建筑为叠加其上的对象。 |

十字路口的公共区连到四条**接入路段**。例如 `J19` 的四条接入路段都是黑色主路，每段还有两个车道子区，所以总计是四个接入口、八个车道子区。路口内的方向和许可动作可在此基础上继续标注。现有图中的两条 `J65` 禁转记录随 `forbidden_transitions` 保留。

## 宏观行驶方向

| 道路 | 沿路段行驶的方向 |
| --- | --- |
| 外圈 `M01` | `L1` 顺时针，`L2` 逆时针 |
| 竖向主路 `M02` 及停车场接入段 `M04`、`M05` | 俯视图左侧向上（北），右侧向下（南） |
| 横向主路 `M03` | 俯视图下侧向左（西），上侧向右（东） |
| 黄路 | 双向通行，每段使用一个路面区 |

`allowed_axis_directions` 中，`1` 表示从路段的第一个切口沿 `reference_axis_xy_m` 的坐标顺序行驶，`-1` 表示反向。外圈方向根据闭环中心线的实际绕行方向换算。该字段只描述沿路段行驶的方向。

## 路口入口、出口和动作候选

每条接入边的 `incoming` 是能驶入公共区的车道或黄路方向，`outgoing` 是能驶出的车道或黄路方向。黄路两种行驶方向仍引用同一个路段编号，通过 `axis_direction` 区分。公共路口的 `movement_candidates` 枚举入口与出口组合，按切口附近的航向给出直行、沿原路、左转、右转或掉头提示。沿同一路继续过弯可标为沿原路，车头航向变化会保留在数据里。

每个入口按实际车头朝向预选标准动作。直行允许偏离 0° 最多 20°，左转、右转允许偏离 ±90° 最多 25°，掉头要求返回同一接入路段且航向接近 180°。同一路同向延续时，5° 以内仍归为直行，超过 5° 按沿原路归类，最多在 55° 内自动预选。同一个入口、同一动作只预选最接近标准角度的一个出口。如果前两个出口的偏差相差不到 5°，两个都留待人工确认。

标准候选标为 `auto_selected`，其余候选为 `unreviewed`。已有的两条 `J65` 禁转保持 `forbidden`。自动预选只依据朝向，实际通行还需确认路权、横穿对向车道时的让行条件，以及车辆的转弯空间。

### 审核转向

```bash
source install/setup.bash
ros2 run nav_driver island_turn_review
```

默认显示[22 条待审动作和 2 条历史禁转](turn-review-list.md)。点选一条后，绿色显示驶入方向，橙色显示驶出方向，紫色显示公共路口。箭头沿各自切口的车道朝向。界面显示进出航向和两个航向的差值。在 **Current junction** 可以同时查看同一路口的其他走法。可改动作标签、填写说明，再点击 **Allow**、**Forbid** 或 **Leave pending**。**Restore source** 可撤回本地决定，回到地图生成时的状态。

从工作区根目录启动时，决定保存在 `src/nav_driver/map/island_v06/turn-reviews.json`。也可用 `--reviews` 指定文件。此文件与自动生成的 GeoJSON 分开保存，重建地图保留人工决定。路线规划接入时应显式读取审核文件。

边界从原有道路轮廓和标线中心线生成。每条接入路段在横向以一段直线与路口分隔。斜交路口的不同切口可有不同方向。短接续段表示相邻路口间实际剩余的铺装，不应直接当作停车位。编号和几何是规划输入，尚未为每一对进出口生成满足车辆转弯半径的轨迹。

### 全局路线搜索

```bash
ros2 run nav_driver island_route_view
```

在地图上依次点选起点和终点，也可从右侧下拉框选择编号。点击黄路时可选择行驶方向。点击 **Generate route** 后，蓝色显示经过的车道，白箭头标出方向，虚线连接路口的进出口。右栏显示路口动作和目标车道，并可通过 **Save route JSON** 导出。滚轮缩放，鼠标中键拖动地图。

```bash
ros2 run nav_driver island_route M01:7/L1 M03:9/L1
ros2 run nav_driver island_route A02:1:+1 J19
ros2 run nav_driver island_route P1 P2 --algorithm astar --output island_route.json
python3 src/nav_driver/tools/render_island_route.py island_route.json --output log/island-route-p1-p2.png
```

Dijkstra 和 A* 使用同一张有向车道图和同一套距离代价。默认使用 Dijkstra，命令行可加 `--algorithm astar`，地图界面可在 **Algorithm** 中选择。人工裁断优先于地图状态，搜索可使用 `allowed` 和 `auto_selected` 动作。车道起终点按路段中点计算。黄路需指定 `:+1` 或 `:-1`。路口和停车区起终点使用该区域的出入口切口。停车区可作起点或终点，场内路径尚未定义。

JSON 中 `lanes` 记录有方向的车道序列，`actions` 记录每次过路口的入口、出口、动作、转角和许可来源。遇到同一入口有两个同名动作时，以出口编号区分。`road_distance_m` 以道路参考轴长度计费，路口内部和停车场内的行驶距离未计入。全局路线供后续轨迹生成使用。

搜索逻辑分在 `nav_driver.route_search.dijkstra` 和 `nav_driver.route_astar.astar`，规划器负责把车道、方向和裁断转换为图。A* 用车道中点到目标车道中点的直线距离估计剩余代价。当前路口内部免费通行，因此先根据图中每条可通行边的实际代价缩放直线距离，再加上最后一段到接入口的代价。多个目标接入口取估计值最小的一个。

绘图脚本读取已有路线 JSON，在俯视图高亮经过的车道，虚线表示路口里的进出关系。

### Prius 轨迹和仿真

```bash
ros2 run nav_driver island_trajectory island_route.json --output prius_trajectory.json
ros2 launch nav_driver prius_route.launch.py route_file:="$PWD/prius_trajectory.json" autonomous:=true drive_log:="$PWD/prius_drive.csv"
```

轨迹生成器按顺序穿过指定车道和路口的切口，检查 Prius 的转向曲率和扫过的车身范围。车道起终点位于各自路段中点。停车场或路口作为起终点时，车辆沿所选车道的接入方向从切口向场内退开数米，留出车辆出生或停车的空间。未找到符合约束的轨迹时，命令会报出所在路段并退出。

仿真启动后，在另一终端运行 `ros2 service call /nav_driver/prius/start std_srvs/srv/Trigger '{}'`。可用 `gui:=false` 在无窗口模式运行。

### 重建地图

从工作区根目录重建地图和图片。生成需要 Shapely 2，绘图需要 Matplotlib。

```bash
python3 src/nav_driver/tools/build_island_partitions.py
python3 src/nav_driver/tools/render_island_partitions.py
```

生成器在 `map/island_v06/source.json.gz` 中读取原海岛的道路中心线、路口、铺装边界及禁转记录，重新从当前 SDF 获取建筑位置。
