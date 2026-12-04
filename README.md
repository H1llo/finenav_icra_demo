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

```bash
cd ~/ws_finenav_icra
source /opt/ros/humble/setup.bash
source install/setup.bash
# install/setup.bash 链式引入 ~/finenav_ws/install 中的 finenav_route_planner。
# tomography_ndt_view 需已使用 -DTOMOGRAPHY_NDT_WITH_FINENAV=ON 编译并注册 AstarPathSearch。
CMAKE_BUILD_PARALLEL_LEVEL=4 colcon build \
  --packages-select ndt_local_mppi_view finenav_demo \
  --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
ros2 launch finenav_demo finenav_demo.launch.py \
  map_file:=/path/to/map.ot map_resolution:=0.05
```

`map_resolution` 必须与离线 NDT 文件一致。调整
`local_planner.ndt_local_mppi_view.robot_base_height_offset`（位于对应节点的参数
命名空间内），使机器人定位参考点换算到地面高度。地面搜索高度范围默认为 1.5 m；坡度与粗糙度仅决定二值障碍，
局部代价完全来自障碍 EDT 膨胀。完整参数见
`../ndt_local_mppi_view/README.md`。圆形模式直接省略 `footprint_points`；
矩形示例见配置文件注释。地图外默认代价为零且不判碰，允许 MPPI 检查超过
局部窗口的整条参考路径；可在配置中改为保守策略。

```bash
colcon test --packages-select ndt_local_mppi_view finenav_demo
colcon test-result --test-result-base build/finenav_demo --verbose
```

默认集成 GTest 在同一 ROS context 运行实际 demo 入口与观测节点，加载真实
插件、离线斜坡地图、两层控制分支及行为树，验证 `/global_path`、
`/local_mppi_costmap`、非零 `/cmd_vel`、两次目标到达后零速停车和不可达目标
故障恢复/停车。测试向定位输入注入目标到达位置，验证导航生命周期；
不模拟机器人动力学。所有数据经过真实 ROS topic，不使用规划器或地图 mock。

支持 DDS 网络的机器还可启用独立进程测试：

```bash
colcon build --packages-select finenav_demo \
  --cmake-args -DBUILD_TESTING=ON -DFINENAV_DEMO_PROCESS_TEST=ON
colcon test --packages-select finenav_demo
```
