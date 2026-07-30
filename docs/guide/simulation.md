# 仿真方案

`robot_sim_bringup` 通过 `sim_profile` 和 `sim_mode` 组合启动仿真。

## 模式

| 模式 | Gazebo | 控制链 | 传感器 | MoveIt/RViz | 场景 |
| --- | --- | --- | --- | --- | --- |
| `mock` | 否 | `mock_components/GenericSystem` | 否 | 默认关闭 | 快速验证 launch、controller 和 action |
| `light` | 是 | `gz_ros2_control/GazeboSimSystem` | 默认关闭 | 默认关闭 | 日常控制链调试 |
| `full` | 是 | `gz_ros2_control/GazeboSimSystem` | 默认开启 | 默认开启 | 传感器、规划和演示 |

表中的“传感器”指 Gazebo sensor 与 ROS bridge topic。健康诊断 receiver 是独立进程，
`sim.launch.py` 不会自动启动；需要时运行 `sensor_receivers.launch.py`。

## Profile

内置 profile：

```text
panda
fanuc_m20id12l
fanuc_m20id12l_industrial_cell
```

启动示例：

```bash
ros2 launch robot_sim_bringup sim.launch.py sim_profile:=panda sim_mode:=light
ros2 launch robot_sim_bringup sim.launch.py sim_profile:=fanuc_m20id12l sim_mode:=full
```

外部 profile：

```bash
ros2 launch robot_sim_bringup sim.launch.py \
  sim_profile_file:=/path/to/custom_robot.yaml \
  sim_mode:=light
```

## 传感器开关

`full` 默认开启 profile 声明的传感器。可以用 `sensor_overrides` 覆盖：

```bash
ros2 launch robot_sim_bringup sim.launch.py \
  sim_mode:=light \
  sensor_overrides:=camera=true,depth=false,lidar=true,imu=true
```

## MoveIt

`full` 默认开启 MoveIt 与 RViz：

```bash
ros2 launch robot_sim_bringup sim.launch.py sim_profile:=fanuc_m20id12l sim_mode:=full
```

自动检查规划执行：

```bash
scripts/sim_smoke_test.sh --profile fanuc_m20id12l --mode full --with-moveit --timeout 120
```

如果只想快速验证控制链和 MoveIt，可先用 mock：

```bash
ros2 run robot_sim_bringup run_case --case empty_motion --mode mock --no-rosbag --output-dir robot_sim_runs
```

## 场景

场景由 `robot_sim_scenarios` 生成：

- `worlds/base/`：base world。
- `assets/`：桌子、目标物、障碍物等可复用 SDF。
- `world_presets/`：组合 base world 与 assets 的启动 preset。
- `scenes/`：可复用 scene library YAML。

## 验收用例

validation case 使用 `run_case` 执行，并生成报告、metrics、日志和 rosbag：

```bash
ros2 run robot_sim_bringup run_case --case panda_pick_place --output-dir robot_sim_runs --no-rosbag --timeout 180
ros2 run robot_sim_bringup run_case --case empty_motion --output-dir robot_sim_runs
ros2 run robot_sim_bringup run_case --case industrial_fixture_to_pallet --output-dir robot_sim_runs
ros2 run robot_sim_bringup run_case --case industrial_obstacle_clearance --output-dir robot_sim_runs
```

`panda_pick_place` 是当前推荐的真实演示基线：它会在 Gazebo 中执行 6 段 Panda pick/place 轨迹、夹爪打开/闭合/释放、DetachableJoint attach/detach 状态确认、稳定后的最终物体落点验证，并输出 `media/final.png` 和 `media/pick_place.mp4`。每次运行的 `report.html` 是可直接分享的结构化报告，包含状态卡片、阶段表、业务动作、任务事件、`goal_position_error_m`、`object_position_error_m`、媒体预览和 artifact 链接。

抓取依赖 Gazebo DetachableJoint 创建固定逻辑连接；由于 Gazebo DetachableJoint 默认以 attached 状态启动，`run_case` 会在 smoke motion 前先执行 setup detach，正式抓取/放置验收再确认运行期 `attached` / `detached` 状态。夹爪开合是真实控制动作，但 attach 不依赖手指接触、摩擦力或夹持力，不代表高保真接触抓取。

更多说明见 [快速上手](quick-start.md) 和 [测试验收](../workflow/testing.md)。
