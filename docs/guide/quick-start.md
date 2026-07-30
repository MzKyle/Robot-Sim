# 快速上手

这一页按“第一次把验收跑起来”的路径写。目标不是打开一个演示窗口，而是生成一份可复查的 `report.html`、`metrics.json`、日志和 rosbag。

## 1. 准备环境

支持环境：

- Ubuntu 22.04
- ROS 2 Humble
- Gazebo Harmonic / `gz sim 8`
- MoveIt2
- `colcon`、`rosdep`、`git`

详细安装见 [环境依赖](prerequisites.md)。每个新终端先加载 ROS 和 Gazebo 版本：

```bash
source /opt/ros/humble/setup.bash
export GZ_VERSION=harmonic
```

## 2. 构建

```bash
git clone https://github.com/MzKyle/Robot-Sim.git robot_sim
cd robot_sim

colcon build --symlink-install \
  --allow-overriding gz_ros2_control \
  --packages-select \
    gz_ros2_control \
    robot_sim_description robot_sim_control robot_sim_config robot_sim_scenarios \
    robot_sim_moveit_config \
    robot_sim_sensor_camera robot_sim_sensor_depth robot_sim_sensor_lidar robot_sim_sensor_imu \
    robot_sim_bringup robot_task_interfaces simulation_interfaces

source install/setup.bash
```

如果构建失败，先确认 `gz sim --versions` 能看到 Harmonic，并确认 ROS 依赖已通过 `rosdep` 安装。

## 3. 跑第一个验收

先跑不依赖 Gazebo 的最小闭环，适合确认本机 ROS、MoveIt、ros2_control 和本项目入口都正常：

```bash
ros2 run robot_sim_bringup run_case \
  --case empty_motion \
  --mode mock \
  --no-rosbag \
  --output-dir robot_sim_runs \
  --timeout 120
```

这个用例会启动 Panda mock 控制链和 MoveIt，检查 controller、joint state、TF 和 MoveIt，并执行两个空场目标点。确认通过后，再按第 7 节启动 `light/full` Gazebo 仿真。

打开报告：

```bash
latest_run="$(ls -td robot_sim_runs/*_empty_motion_panda | head -1)"
xdg-open "${latest_run}/report.html"
```

命令行退出码为 `0` 表示本次验收通过；退出码非 `0` 时也会保留同样的产物目录。

## 4. 看懂产物

每次运行都会创建独立目录：

```text
robot_sim_runs/<UTC timestamp>_<case>_<profile>/
  manifest.json
  effective_case.yaml
  effective_profile.yaml
  robot.urdf
  metrics.json
  validation_metrics.json
  report.md
  report.html
  logs/
    sim.launch.log
    profile_lint.log
    moveit.log
    validation_case.log
  rosbag/
```

常用入口：

| 文件 | 用途 |
| --- | --- |
| `report.html` | 给人看的验收报告，包含通过/失败摘要、步骤表、指标表和日志路径 |
| `metrics.json` | 给脚本和 CI 用的结构化指标 |
| `manifest.json` | 本次运行的 case、profile、scene、命令、git commit、开始/结束时间和产物路径 |
| `logs/sim.launch.log` | mock/Gazebo、controller、MoveIt、bridge 等启动日志 |
| `effective_case.yaml` | 应用 CLI 覆盖和 scene 参数后的最终 case |
| `media/final.png` | `panda_pick_place` 的最终导演机位截图 |
| `media/pick_place.mp4` | `panda_pick_place` 的完整夹取演示视频 |
| `rosbag/metadata.yaml` | rosbag 元数据；传入 `--no-rosbag` 时不会生成 |

## 5. 跑工业用例

先跑 Panda 的真实 pick-place 闭环，适合作为项目演示和功能验收基线：

```bash
ros2 run robot_sim_bringup run_case \
  --case panda_pick_place \
  --output-dir robot_sim_runs \
  --no-rosbag \
  --timeout 180
```

这个用例会启动 Gazebo、Panda 控制链、传感器、MoveIt smoke 检查，并执行完整业务流程：

- 6 段 pick/place 轨迹；
- 夹爪打开、闭合、释放；
- Gazebo DetachableJoint attach/detach，并确认 `attached` / `detached` 状态；
- 物体稳定后的最终落点验证，`object_position_error_m <= 0.05 m`；
- `report.html`、`metrics.json`、`events.ndjson`、`media/final.png`、`media/pick_place.mp4` 和日志产物。

注意：这个抓取闭环依赖 Gazebo DetachableJoint 创建固定的逻辑连接。由于 Gazebo DetachableJoint 默认以 attached 状态启动，`run_case` 会在 smoke motion 前先执行 setup detach；正式抓取/放置验收再确认运行期 `attached` / `detached` 状态。夹爪开合是真实控制动作，但 attach 不依赖手指接触、摩擦力或夹持力，不代表高保真接触抓取。

通过后打开最新报告：

```bash
latest_run="$(ls -td robot_sim_runs/*_panda_pick_place_panda | head -1)"
xdg-open "${latest_run}/report.html"
```

报告首页会显示通过/失败状态、关键指标卡片、运行步骤、业务动作、任务事件、传感器频率、最终截图、演示视频和 artifact 链接。

也可以继续跑工业场景用例：

```bash
ros2 run robot_sim_bringup run_case \
  --case industrial_obstacle_clearance \
  --output-dir robot_sim_runs \
  --timeout 120

ros2 run robot_sim_bringup run_case \
  --case industrial_fixture_to_pallet \
  --output-dir robot_sim_runs \
  --timeout 120
```

这两个用例使用 `fanuc_m20id12l_industrial_cell` profile 和 `industrial_cell` scene，会应用 collision objects，并执行 MoveIt 规划/轨迹。

## 6. 使用 scene 参数

部分 scene 支持参数、variant 和确定性随机生成：

```bash
ros2 run robot_sim_bringup run_case \
  --case industrial_obstacle_clearance \
  --scene-variant dense_obstacles \
  --scene-param generated_obstacle_count=6 \
  --scene-param seed=41 \
  --output-dir robot_sim_runs
```

参数只允许引用 YAML 中声明过的字段；不执行任意 Python 代码。

## 7. 启动交互式仿真

只想打开仿真环境时使用 launch：

```bash
ros2 launch robot_sim_bringup sim.launch.py sim_profile:=panda sim_mode:=light
ros2 launch robot_sim_bringup sim.launch.py sim_profile:=panda sim_mode:=full
ros2 launch robot_sim_bringup sim.launch.py sim_profile:=fanuc_m20id12l_industrial_cell sim_mode:=full
```

| 模式 | 用途 |
| --- | --- |
| `mock` | 不启动 Gazebo，快速验证 launch、controller 和 action |
| `light` | 启动 Gazebo 和控制链，默认关闭传感器、MoveIt 和 RViz |
| `full` | 启动完整 Gazebo、传感器、MoveIt、RViz 链路 |

## 8. 接入自己的机器人

先生成模板：

```bash
ros2 run robot_sim_bringup scaffold_robot \
  --package my_robot_sim \
  --robot-name my_robot \
  --output /tmp \
  --planning-group manipulator \
  --tool-link tool0 \
  --joint-names joint_1 joint_2 joint_3 joint_4 joint_5 joint_6 \
  --sensor-set camera,depth,lidar,imu \
  --with-gripper true
```

构建外部 package 后，用 package 名发现配置：

```bash
ros2 run robot_sim_bringup profile_lint \
  --profile-package my_robot_sim \
  --profile my_robot \
  --mode full \
  --require-moveit

ros2 run robot_sim_bringup run_case \
  --profile-package my_robot_sim \
  --profile my_robot \
  --case-package my_robot_sim \
  --case smoke_empty_motion
```

标准发现路径是：

```text
share/<pkg>/robot_sim/profiles/*.yaml
share/<pkg>/robot_sim/validation_cases/*.yaml
share/<pkg>/robot_sim/scenes/*.yaml
```

## 9. Deb 安装后的入口

```bash
robot-sim-check
robot-sim run-case --case empty_motion --output-dir robot_sim_runs
robot-sim sim_profile:=panda sim_mode:=light
```

`robot-sim` 无子命令时等价于 `ros2 launch robot_sim_bringup sim.launch.py`；`run-case`、`migrate-config`、`scaffold-robot` 会转发到对应 Python CLI。

## 10. 第一次失败时看哪里

先看 `report.html` 的 Steps 表，找到第一个 `FAIL`。常见定位方式：

| 失败步骤 | 优先检查 |
| --- | --- |
| `profile_lint` | profile 路径、ROS package 名、schema 版本、MoveIt/controller 配置 |
| `render_urdf` / `validate_urdf` | xacro 参数、mesh 路径、ros2_control 标签 |
| `simulation_start` | `logs/sim.launch.log`、Gazebo resource path、插件是否存在 |
| `controllers_active` | controller yaml、controller manager namespace、joint 名称 |
| `sensor_hz` | bridge topic、sensor xacro 开关；Gazebo 消息按 header 的仿真时间计算频率 |
| `tf_tree` | robot_state_publisher、URDF link、fixed joint、frame 名 |
| `moveit_plan_execute` | SRDF、planning group、IK、场景碰撞对象、目标点可达性 |

更多排查见 [常见问题](../faq/troubleshooting.md) 和 [日志与产物](../logging/data-storage.md)。
