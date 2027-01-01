# Island V0.6 车道与地块划分

Qt、规划器和仿真的模块职责见 [nav_driver 架构](architecture.md)。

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

选好起终点后，直接点击 **Run simulation**，界面会生成全局路线并检查五次 Hermite 轨迹，再启用速度包络和后轴前馈控制，启动 Gazebo 并自动开始驾驶。**Trajectory** 默认选 **Centerline anchors**，可以切换到 **Tangent-circle anchors** 对照。选中 **Show Gazebo** 可显示仿真窗口，取消勾选则后台运行。到达后 Prius 会停车，窗口模式下可继续查看车辆，点击 **Stop simulation** 结束仿真。**Open run files** 可查看本次的轨迹、行驶 CSV 和启动日志。

```bash
ros2 run nav_driver island_route M01:7/L1 M03:9/L1
ros2 run nav_driver island_route A02:1:+1 J19
mkdir -p log/island-drive/manual
ros2 run nav_driver island_route P1 P2 --algorithm astar --output log/island-drive/manual/route.json
python3 src/nav_driver/tools/render_island_route.py log/island-drive/manual/route.json --output log/island-route-p1-p2.png
```

Dijkstra 和 A* 使用同一张有向车道图和同一套距离代价。默认使用 Dijkstra，命令行可加 `--algorithm astar`，地图界面可在 **Algorithm** 中选择。人工裁断优先于地图状态，搜索可使用 `allowed` 和 `auto_selected` 动作。车道起终点按路段中点计算。黄路需指定 `:+1` 或 `:-1`。路口和停车区起终点使用该区域的出入口切口。停车区可作起点或终点，场内路径尚未定义。

JSON 中 `lanes` 记录有方向的车道序列，`actions` 记录每次过路口的入口、出口、动作、转角和许可来源。遇到同一入口有两个同名动作时，以出口编号区分。`road_distance_m` 以道路参考轴长度计费，路口内部和停车场内的行驶距离未计入。全局路线供后续轨迹生成使用。

搜索逻辑分在 `nav_driver.route_search.dijkstra` 和 `nav_driver.route_astar.astar`，规划器负责把车道、方向和裁断转换为图。A* 用车道中点到目标车道中点的直线距离估计剩余代价。当前路口内部免费通行，因此先根据图中每条可通行边的实际代价缩放直线距离，再加上最后一段到接入口的代价。多个目标接入口取估计值最小的一个。

绘图脚本读取已有路线 JSON，在俯视图高亮经过的车道，虚线表示路口里的进出关系。

### 千问全局规划实验

`island_llm_route` 向千问提供起终点和允许通行的有向车道图。千问输出起始车道和每一步的路口、动作、目标车道。脚本用当前人工裁断逐步校验，再按本地地图计算里程，并输出与普通全局规划相同结构的路线 JSON。通过路网校验的路线可继续交给 `island_trajectory` 检查车辆能否通过。

文本版和视觉版共用同一份道路通行约束。`lane_rules` 列出各相关车道的所属道路、参考方向和允许行驶方向。 `connections` 列出可用的路口动作，`blocked_connections` 单列图内已有的禁行或待审动作。模型需按许可表选路。全局通行许可与车辆能否通过局部转弯分别检查。

需要同一接入渠道的 API Key 和 OpenAI 兼容 Base URL。文本和视觉入口默认使用 `qwen3.7-plus`，方便对照加入总览图前后的规划结果。可在控制台确认当前接入渠道支持的模型。[Token Plan 支持的模型](https://help.aliyun.com/zh/model-studio/token-plan-team-overview) · [兼容接口配置](https://help.aliyun.com/zh/model-studio/compatibility-of-openai-with-dashscope)

从工作区根目录复制一份[本地配置模板](llm-config.example.json)。在 `.nav_driver_llm.json` 中填入 `base_url` 和 `api_key`，也可在同一个文件修改模型、起终点和输出路径。配置文件已在 Git 忽略列表中。

```bash
(umask 077 && cp -n docs/island_v06/llm-config.example.json .nav_driver_llm.json)
source install/setup.bash
ros2 run nav_driver island_llm_route
```

加 `--dry-run` 可以在本地查看提示词和路网输入。命令行参数可以临时覆盖配置。配置没有填密钥或接入地址时，也可使用 `DASHSCOPE_API_KEY` 和 `DASHSCOPE_BASE_URL` 环境变量。模型给出违规连接时，脚本会报出步骤编号。

### 千问视觉路线实验

`island_vlm_route` 使用与 Qt 选点界面相同的总览地图。绿色箭头表示出发朝向，红色箭头表示到达朝向。一个起终区域有多个合规方向时，图上会显示各个选项。视觉模型同时读取图和路网 JSON，输出同样的有向车道序列和路口动作，便于和纯文本入口对照。

它复用 `.nav_driver_llm.json` 的接入地址和 API Key。配置中的 `model` 和 `vlm_model` 分别控制文本和视觉入口的模型，单次调用可用 `--model` 覆盖。[千问视觉兼容接口](https://help.aliyun.com/zh/model-studio/qwen-vl-compatible-with-openai)

```bash
ros2 run nav_driver island_vlm_route P1 P2 --dry-run
ros2 run nav_driver island_vlm_route P1 P2
```

默认在 `log/island-drive/` 保存 `vlm-route-input.png`、`vlm-route.json` 和高亮路线的 `vlm-route-preview.png`。试运行只生成输入图并打印本地提示词。需要指定唯一朝向时，可加 `--start-lane M04:1/L1:-1 --goal-lane M05:1/L2:+1`。也可通过 `vlm_output` 或 `--output` 指定路线文件，图片使用同一文件名前缀。

`vlm-route-answers.json` 保存模型的 JSON 原答。加 `--repair` 时，首答违反路网规则会带校验反馈重试一次，原答和纠错答复均可用于评测。

### Prius 轨迹和仿真

```bash
RUN_DIR="$PWD/log/island-drive/manual"
ros2 run nav_driver island_trajectory "$RUN_DIR/route.json" --method cubic_fillet --output "$RUN_DIR/trajectory.json"
ros2 launch nav_driver prius_route.launch.py route_file:="$RUN_DIR/trajectory.json" autonomous:=true drive_log:="$RUN_DIR/drive.csv"
```

轨迹生成器按顺序穿过指定车道和路口的切口，检查 Prius 的转向曲率和扫过的车身范围。车道起终点位于各自路段中点。停车场或路口作为起终点时，车辆沿所选车道的接入方向从切口向场内退开数米，留出车辆出生或停车的空间。未找到符合约束的轨迹时，命令会报出所在路段并退出。

`cubic_fillet` 根据车道切线的交点和相切圆计算起转点及回正点，再用三次 Bézier 连接。圆半径满足 Prius 的最小转弯半径，并给切口两侧预留至少 0.55 米以放置轨迹端点。接近直行时直接用进出切口间距确定连接范围。掉头需要其他轨迹生成方法。JSON 的 `trajectory_method` 标识使用的方法，`turn_guides` 记录圆和切点。默认方法 `cubic_fixed` 保留原有固定距离规则，便于对照。

`quintic_fillet` 沿用相切圆选点，改用五次 Hermite 插值。接缝两侧共用位置、航向和曲率。曲率用锚点附近的车道航向变化估计。轨迹继续受原有走廊和转向限制，沿用原有速度规划和 Prius 跟踪控制器。

```bash
ros2 run nav_driver island_trajectory "$RUN_DIR/route.json" --method quintic_fillet --output "$RUN_DIR/trajectory.json"
```

`quintic_centerline` 在进出口车道中心线上选取候选锚点，并在相邻路口之间的短路段共用一个衔接状态。先用车道切向作为航向，必要时在同一中心线上试探小范围航向调整。按切口顺序检查车身扫掠和曲率限制，车身朝向由与跟踪器相同的后轴模型计算。结果的 `trajectory_anchors` 记录实际选中的状态，每项为 `[x, y, yaw, curvature]`。

```bash
ros2 run nav_driver island_trajectory "$RUN_DIR/route.json" --method quintic_centerline --output "$RUN_DIR/trajectory.json"
```

### Prius 速度规划

```bash
ros2 run nav_driver prius_speed_profile "$RUN_DIR/trajectory.json" --output "$RUN_DIR/timed.json" \
  --max-speed 1.0 --lateral-accel 0.075 --accel 0.45 --decel 0.35
ros2 launch nav_driver prius_route.launch.py route_file:="$RUN_DIR/timed.json" autonomous:=true drive_log:="$RUN_DIR/drive.csv"
```

速度规划只更新轨迹的速度列。弯道速度由横向加速度上限和曲率确定，先从起点向前限制加速，再从终点向后限制减速。起终点目标速度均为零。控制器沿当前进度插值参考速度，并限制发给 Gazebo 的速度指令变化率。`--max-speed` 单位为 m/s，三个加速度参数单位为 m/s²。`--decel` 输入减速度的正值。

### Prius 横向跟踪

```bash
ros2 launch nav_driver prius_route.launch.py route_file:="$RUN_DIR/timed.json" \
  autonomous:=true tracking_method:=rear_feedforward drive_log:="$RUN_DIR/tracking.csv"
```

默认 `pure_pursuit` 保留原来的纯追踪控制器。`rear_feedforward` 使用 Prius 车体原点到后轴的 1.45 米距离，将参考轨迹转换为后轴参考，先按后轴参考曲率转向，再用后轴横向误差和车身航向误差修正。弯内跟踪目标向外侧留出最多 5 厘米，给车身内侧留出净空。两种模式使用同一份速度曲线和停车判定。对比时用里程计位置到连续参考曲线的距离计算横向误差。

仿真启动后，在另一终端运行 `ros2 service call /nav_driver/prius/start std_srvs/srv/Trigger '{}'`。可用 `gui:=false` 在无窗口模式运行。

### 重建地图

从工作区根目录重建地图和图片。生成需要 Shapely 2，绘图需要 Matplotlib。

```bash
python3 src/nav_driver/tools/build_island_partitions.py
python3 src/nav_driver/tools/render_island_partitions.py
```

生成器在 `map/island_v06/source.json.gz` 中读取原海岛的道路中心线、路口、铺装边界及禁转记录，重新从当前 SDF 获取建筑位置。
