# finenav_demo

默认导航链：`tomography_ndt_view` + `finenav_route_planner` 中的 `finenav::AstarPathSearch`
完成全局三维规划，再由 `ndt_local_mppi_view` + `finenav_mppi_SE2::MPPISE2`
以 20 Hz 跟踪。`navigate` 分支连接 `global_planner` 和 `local_planner`，
内置 `ChassisCmdVel` 发布 `/cmd_vel`。行为树包含目标发布、故障恢复、目标到达
判定与停车。全局路径通过全局层反馈单独发布，不占用底盘输出通道。

| Topic | Type | Purpose |
|---|---|---|
| `/localization_pose` | PoseWithCovarianceStamped | 定位输入，地图在首次有效定位后初始化 |
| `/goal_pose` | PoseStamped | 导航目标 |
| `/cloud_registered_body` | PointCloud2 | 局部 NDT 在线更新 |
| `/global_path` | Path | 全局路径，transient local QoS |
| `/local_mppi_costmap` | OccupancyGrid | 局部二值障碍与 EDT 膨胀代价 |
| `/cmd_vel` | Twist | 局部 MPPI 底盘速度，到达/失败时零速停车 |

## 一键拉取、更新与构建（clone.sh）

`clone.sh` 用于新工作空间初始化以及已有工作空间的日常同步与编译：

```bash
# 1. 新工作空间首次拉取并编译
mkdir -p ~/ws_finenav/src
git clone --branch feat/wheelchair-stvl-nav \
  https://github.com/H1llo/finenav_icra_demo.git ~/ws_finenav/src/finenav_demo
source /opt/ros/humble/setup.bash
bash ~/ws_finenav/src/finenav_demo/clone.sh

# 2. 已有工作空间一键更新（先更新本脚本所在仓库，再同步其余仓库）
bash ~/ws_finenav/src/finenav_demo/clone.sh           # 拉取更新并编译
bash ~/ws_finenav/src/finenav_demo/clone.sh --no-build # 仅拉取更新，不编译
```

行为说明：
- 若仓库目录不存在，自动按对应分支执行 `git clone`；
- 若仓库已存在，会先检查工作区与暂存区是否有未提交改动（有改动则报错退出，不会覆盖本地修改），干净时自动切到目标分支并执行 `git pull --ff-only`；
- 管理的仓库与分支：
  - `FineNav-Engine` (`main`)
  - `finenav_map` (`main`)
  - `finenav_planner` (`feat/wheelchair-ndt-nav`)
  - `finenav_path_decorator` (`main`)
  - `finenav_demo` (`feat/wheelchair-stvl-nav`)

## 编译与环境

依赖包需已编译安装；`tomography_ndt_view` 需已使用
`-DTOMOGRAPHY_NDT_WITH_FINENAV=ON` 编译，`finenav_route_planner` 需已注册 `AstarPathSearch`。

```bash
source /opt/ros/humble/setup.bash
source ~/finenav_ws/install/setup.bash
source ~/ws_finenav_icra/install/setup.bash
cd ~/ws_finenav_icra
colcon build --symlink-install --packages-select finenav_demo \
  --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
```

使用 `--symlink-install` 后，安装目录中的配置和 Launch 文件链接到源码。
修改现有 YAML 后，重新启动对应 Launch 即可生效，无需重新编译；新增或重命名文件后需重新构建。

## 实机：real.launch.py + config/real.yaml

实机调参直接修改 `config/real.yaml`，其中没有 Launch 占位符：

- `/finenav_demo/ndt_hierarchical_map` 下的 `ndt_hierarchical_map.map_file`：离线 `.ot` 地图绝对路径；默认指向实验 1 的 `wheelchair.ot`。
- 同一命名空间下的 `ndt_hierarchical_map.local_resolution`：默认 `0.05`，必须与地图一致。
- `/finenav_demo` 下的 `use_sim_time` 固定为 `false`，使用实机时间。
- 定位输入、全局规划与局部 MPPI 的全部参数均在此文件中调整。

```bash
ros2 launch finenav_demo real.launch.py
# 可选启动 RViz；默认配置为 /home/h1llo/Desktop/global_planning_viz.rviz。
ros2 launch finenav_demo real.launch.py rviz:=true
# 可选使用另一份实机配置和 RViz 配置。
ros2 launch finenav_demo real.launch.py \
  params_file:=/path/to/real.yaml rviz:=true rviz_config:=/path/to/view.rviz
```

实机 Launch 仅提供 `params_file`、`rviz`、`rviz_config` 三个参数，直接加载 YAML，
不启动 bag 回放。定位和传感器输入由实机系统提供。

## 仿真/回放：sim.launch.py + config/sim.yaml

`config/sim.yaml` 独立保存仿真与测试参数，修改它不会影响实机配置。
`map_file: "$(var map_file)"` 和 `local_resolution: $(var map_resolution)`
由 Launch 替换，也供集成测试生成临时地图配置。

```bash
# 默认回放实验 1 bag，加载 wheelchair.ot；可选启动 RViz。
ros2 launch finenav_demo sim.launch.py rviz:=true
# 切换离线地图与 bag，调整播放速度或循环播放。
ros2 launch finenav_demo sim.launch.py \
  map_file:=/path/to/map.ot map_resolution:=0.05 \
  bag_file:=/path/to/rosbag2 bag_rate:=0.5 bag_loop:=true rviz:=true
# 外部仿真器提供 /clock、定位和传感器数据时，关闭内置回放。
ros2 launch finenav_demo sim.launch.py \
  play_bag:=false use_sim_time:=true map_file:=/path/to/map.ot map_resolution:=0.05
```

| Launch 参数 | 默认值 / 用途 |
|---|---|
| `params_file` | 包安装目录中的 `config/sim.yaml`，支持 Launch 占位符替换 |
| `map_file` | `/home/h1llo/Desktop/毕设实验数据/实验1/wheelchair.ot` |
| `map_resolution` | `0.05`，必须与离线 NDT 文件一致 |
| `play_bag` | `true`，使用 `ros2 bag play --clock` |
| `bag_file` | `/home/h1llo/Desktop/毕设实验数据/实验1/rosbag2_2026_11_30-15_37_11` |
| `bag_rate` | `1.0` |
| `bag_loop` | `false` |
| `use_sim_time` | `false`；启用回放且 bag 路径非空时自动设为 `true`，同时应用于 demo 和 RViz |
| `rviz` | `false` |
| `rviz_config` | `/home/h1llo/Desktop/global_planning_viz.rviz` |

`BAG_REPLAY_TOPICS` 仅回放 `/localization_pose`、`/cloud_registered_body`、
`/cloud_registered`、`/Odometry`、`/map`、`/tf`、`/tf_static`。
排除 bag 中的 `/global_map_viz`、`/global_path`、`/goal_pose`，避免与实时输出或手动目标冲突。
若不回放且输入使用系统时间，可设置 `play_bag:=false use_sim_time:=false`。

## 调参

实机修改 `config/real.yaml`，仿真/回放修改 `config/sim.yaml`；两份文件互不引用。
两套配置均保留已调优的 `tomography_ndt_view`、`astar_planner`、
`ndt_local_mppi_view` 和 `finenav_mppi_SE2` 参数，包括 MPPI 可视化开启、
`visualizer_publish_rate: 10.0` 与 `CostCritic.near_goal_distance: 0.35`。

调整 `/finenav_demo/local_planner` 参数命名空间内的
`ndt_local_mppi_view.robot_base_height_offset`，使机器人定位参考点换算到地面高度。
地面搜索高度范围默认为 1.5 m；坡度与粗糙度仅决定二值障碍，
局部代价完全来自障碍 EDT 膨胀。完整参数见 `../ndt_local_mppi_view/README.md`。
圆形模式直接省略 `footprint_points`；当前配置使用矩形 footprint。
地图外默认代价为零且不判碰，允许 MPPI 检查超过局部窗口的整条参考路径；
可在对应模式的配置中改为保守策略。

## 测试

```bash
colcon test --packages-select finenav_demo
colcon test-result --test-result-base build/finenav_demo
```

默认集成 GTest 从 `config/sim.yaml` 替换地图占位符生成临时配置，不读取 `real.yaml`。
测试在同一 ROS context 运行实际 demo 入口与观测节点，加载真实插件、离线斜坡地图、
两层控制分支及行为树，验证 `/global_path`、`/local_mppi_costmap`、非零 `/cmd_vel`、
目标到达后零速停车和不可达目标故障恢复/停车。测试向定位输入注入目标到达位置，
验证导航生命周期；不模拟机器人动力学。所有数据经过真实 ROS topic，
不使用规划器或地图 mock。模板中的 `use_sim_time: false` 使无 `/clock` 的测试正常运行；
bag 回放的仿真时间由 `sim.launch.py` 覆盖启用。

支持 DDS 网络的机器还可启用独立进程测试，同样使用 `config/sim.yaml`：

```bash
colcon build --symlink-install --packages-select finenav_demo \
  --cmake-args -DBUILD_TESTING=ON -DFINENAV_DEMO_PROCESS_TEST=ON
colcon test --packages-select finenav_demo
```
