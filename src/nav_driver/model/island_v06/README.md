# 海岛 Gazebo 场景

在本目录运行 `bash run_preview.sh` 预览。加载 ROS 2 工作区后，运行 `bash run_prius.sh P1` 或 `bash run_prius.sh P2` 启动手动驾驶和前视相机。

中央田字路口的左下象限摆放五栋房屋，其余三个象限各四栋，共 17 栋。每栋占用一块独立的草地。房屋来自用户提供的五个模型压缩包，其 Gazebo 模型目录以 `island_house` 或 `island_indian_house` 命名。

- 单栋的摆放位置和方向在 `island_v06_houses/model.sdf`，修改对应实例的 `<pose>` 即可。实例名称前缀 `nw`、`ne`、`sw` 和 `se` 对应四个象限。
- 同一款房屋的尺寸在各自的 `model.sdf`。调整视觉网格 `<scale>` 时，同步调整碰撞盒 `<size>` 和中心高度。
- 路面、车道线、海岸与树木资产集中在 `island_v06_terrain`。原始房屋压缩包、旧地标、离线底图、路网数据和生成工具归档在工作区 `log/island-v06-central-houses/backup/`。
