# 测试验收

`robot_sim` 的测试分三层：单元测试保证 schema/loader/runner 逻辑可靠；profile lint 和 smoke test 保证机器人接入闭环；validation case 生成可交付的验收产物。

## 推荐顺序

```bash
source /opt/ros/humble/setup.bash
export GZ_VERSION=harmonic
source install/setup.bash

colcon test --packages-select robot_sim_config robot_sim_bringup robot_sim_scenarios
colcon test-result --verbose

ros2 run robot_sim_bringup profile_lint --profile panda --mode full --require-moveit --require-receivers
ros2 run robot_sim_bringup profile_lint --profile fanuc_m20id12l_industrial_cell --mode full --require-moveit --require-receivers

ros2 run robot_sim_bringup run_case --case empty_motion --mode mock --no-rosbag --output-dir robot_sim_runs --timeout 120
```

## 单元测试

```bash
colcon test --packages-select robot_sim_config robot_sim_bringup robot_sim_scenarios
colcon test-result --verbose
```

当前单元测试覆盖内容包括：

- 内置 v3 `sim_profile` 和 `validation_case` schema 校验，包括 robot arm 与 welding legacy case。
- `robot_sim_scenarios` 的 scene/world preset schema、scene 参数、variant、generator 和 world 构建。
- v3 profile/case 加载，以及 registry 对内置 robot arm 和 welding 资产的解析。
- typed profile/case 与旧 loader 字典 round-trip，以及 canonical validator 的
  jsonschema/fallback 一致性。
- `GazeboObjectInteraction` production/in-memory adapter interface 的状态时序、重试和
  稳定 pose 规则。
- `ValidationPipeline` 成功/失败/清理生命周期、typed 结果和最终产物。
- `ReportModel` 的 Markdown/HTML 共用视图，以及 `sim_smoke_helper` 13 个 CLI contract。
- `schema: 4` case 被 `robot_sim_bringup run_case` 拒绝，并提示迁移到 `robot_validation`。
- `scaffold_robot` 生成的外部机器人 package 文件通过 v3 schema 校验，且不再生成 v4 目录。
- v2 -> v3 `migrate_config`，以及 v2 配置加载时的迁移提示。
- legacy module adapter 动态 ROS 类型依赖和 topic 断言谓词。
- controller 使用单 spawner 成组激活，并显式继承 profile timeout。
- 传感器频率优先使用消息 header 的仿真时间，时间戳无效时回退墙钟。

不会在单元测试中启动完整 Gazebo；完整仿真由 `scripts/sim_smoke_test.sh` 和
`simulation-smoke.yml` 覆盖。

## Profile Lint

Profile lint 用来验证机器人接入配置是否完整，不启动完整验收流程。

```bash
ros2 run robot_sim_bringup profile_lint --profile panda --mode full --require-moveit --require-receivers
ros2 run robot_sim_bringup profile_lint --profile fanuc_m20id12l --mode full --require-moveit --require-receivers
ros2 run robot_sim_bringup profile_lint --profile fanuc_m20id12l_industrial_cell --mode full --require-moveit --require-receivers
```

外部 package：

```bash
ros2 run robot_sim_bringup profile_lint \
  --profile-package my_robot_sim \
  --profile my_robot \
  --mode full \
  --require-moveit \
  --require-receivers
```

Lint 会检查 schema、ROS package、xacro、controller、MoveIt、bridge、sensor receiver、world source 和 smoke 规则。

## Smoke Test

Smoke test 是 shell 层的快速仿真检查，适合 CI 或调试 launch。

快速 mock：

```bash
scripts/sim_smoke_test.sh --profile panda --mode mock --timeout 60
```

完整 Gazebo：

```bash
scripts/sim_smoke_test.sh --profile panda --mode full --timeout 120
scripts/sim_smoke_test.sh --profile fanuc_m20id12l --mode full --with-moveit --timeout 120
```

保留失败日志：

```bash
scripts/sim_smoke_test.sh --profile fanuc_m20id12l --mode full --with-moveit --keep-logs
```

## Validation Case

`run_case` 是用户级验收入口。它读取 `validation_case`，启动仿真，执行标准任务族，录制 rosbag，并生成报告。

```bash
ros2 run robot_sim_bringup run_case \
  --case industrial_fixture_to_pallet \
  --output-dir robot_sim_runs \
  --timeout 120
```

常用参数：

| 参数 | 说明 |
| --- | --- |
| `--case <name|path>` | 内置 case 名或 YAML 路径，必填 |
| `--case-package <pkg>` | 从外部包 `share/<pkg>/robot_sim/validation_cases/` 查找 case |
| `--profile <name>` | 覆盖 case 中的 `launch.profile` |
| `--profile-package <pkg>` | 从外部包 `share/<pkg>/robot_sim/profiles/` 查找 profile |
| `--profile-file <path>` | 显式指定 profile YAML |
| `--scene <name|path>` | 覆盖 case 中的 scene |
| `--scene-package <pkg>` | 从外部包 `share/<pkg>/robot_sim/scenes/` 查找 scene |
| `--scene-variant <name>` | 应用 scene variant |
| `--scene-param name=value` | 覆盖 scene 参数，可重复 |
| `--mode mock|light|full` | 覆盖启动模式 |
| `--sensor-overrides ...` | 覆盖传感器开关 |
| `--timeout <sec>` | 覆盖 case timeout |
| `--rosbag-duration <sec>` | rosbag 录制时长 |
| `--no-rosbag` | 关闭本次 rosbag |
| `--keep-sim` | 验收结束后保留仿真进程 |

## Run Case 流程

一次 `run_case` 会按顺序执行：

1. 读取 case/profile/scene，并执行 JSON Schema 校验和语义校验。
2. 应用 CLI 覆盖、scene variant、scene 参数和传感器覆盖。
3. 创建 `robot_sim_runs/<UTC timestamp>_<case>_<profile>/`。
4. 写入 `manifest.json`、`effective_case.yaml`、`effective_profile.yaml`。
5. 执行 profile lint。
6. 渲染 URDF 到 `robot.urdf` 并运行 `check_urdf`。
7. 启动 `sim.launch.py`，日志写入 `logs/sim.launch.log`。
8. 等待 Gazebo spawn；对 `detachable_joint.require_state=true` 的 case，先执行 setup detach，让 Gazebo DetachableJoint 从默认 attached 状态进入正式验收前的 detached 状态。
9. 等待 joint state、controller active、trajectory action、sensor topic 和 TF，并执行 MoveIt smoke。
10. 如果 case 启用 media，在业务 validation 前启动导演相机录制。
11. 按 `task.type` 分发 task runner，并执行 MoveIt/planning scene/业务事件验收。
12. 完成物体稳定/落点验证后停止媒体录制，生成 `media/final.png` 和 `media/pick_place.mp4`。
13. 按 case 配置录 rosbag。
14. 汇总 `metrics.json`、`validation_metrics.json`、`report.md`、`report.html`。
15. 清理仿真进程；如果传入 `--keep-sim`，则保留进程用于人工检查。

失败时流程会尽量继续写出 manifest、metrics、report 和日志路径，方便定位第一个失败步骤。

## 内置 Case

| Case | Profile | Scene | Task | 默认执行方式 |
| --- | --- | --- | --- | --- |
| `empty_motion` | `panda` | `debug_empty` | `empty_motion` | MoveIt plan + execute |
| `industrial_obstacle_clearance` | `fanuc_m20id12l_industrial_cell` | `industrial_cell` | `obstacle_clearance` | MoveIt plan + execute |
| `industrial_fixture_to_pallet` | `fanuc_m20id12l_industrial_cell` | `industrial_cell` | `fixture_to_pallet` | MoveIt plan + execute |
| `industrial_planning_goal` | `fanuc_m20id12l_industrial_cell` | `industrial_cell` | `obstacle_clearance` | MoveIt plan + execute |
| `panda_pick_place` | `panda` | `tabletop_pick_place` | `pick_place` | 6 段轨迹执行、夹爪动作、DetachableJoint attach/detach、稳定落点验证、PNG/MP4 产物 |
| `sensor_calibration` | `panda` | `tabletop_pick_place` | `sensor_calibration` | 规划/传感器验收，`execute: false` |
| `conveyor_sorting` | `panda` | `conveyor_sorting` | `conveyor_sorting` | 规划/业务事件验收，`execute: false` |
| `weld_pre_positioning_scan_and_move` | `fanuc_m20id12l_industrial_cell` | `industrial_cell` | `module_validation` | 外部焊前 3D 定位 + dataset `/scan_3d`，真实图片/点云优先，缺点云时合成 |
| `weld_2d_lateral_correction_dry_run` | `fanuc_m20id12l_industrial_cell` | `industrial_cell` | `module_validation` | 外部 2D 纠偏干运行 |

批量手动验证：

```bash
ros2 run robot_sim_bringup run_case --case empty_motion --mode mock --no-rosbag --output-dir robot_sim_runs --timeout 120
ros2 run robot_sim_bringup run_case --case industrial_obstacle_clearance --output-dir robot_sim_runs --timeout 120
ros2 run robot_sim_bringup run_case --case industrial_fixture_to_pallet --output-dir robot_sim_runs --timeout 120
ros2 run robot_sim_bringup run_case --case panda_pick_place --output-dir robot_sim_runs --timeout 180
ros2 run robot_sim_bringup run_case --case sensor_calibration --output-dir robot_sim_runs --timeout 120
ros2 run robot_sim_bringup run_case --case conveyor_sorting --output-dir robot_sim_runs --timeout 120
```

外部模块用例需要先 source 对应模块工作空间：

```bash
source /home/kyle/sany/ROS2_Motion_Planner/install/setup.bash
ros2 run robot_sim_bringup run_case --case weld_pre_positioning_scan_and_move --output-dir robot_sim_runs --timeout 180
ros2 run robot_sim_bringup run_case --case weld_2d_lateral_correction_dry_run --output-dir robot_sim_runs --timeout 120
```

## 报告指标

`metrics.json` 和报告包含这些关键字段：

| 指标 | 含义 |
| --- | --- |
| `passed` | 本次最终通过/失败 |
| `steps[]` | 每个阶段的状态、耗时、日志路径和返回码 |
| `sensor_hz` | 每个启用 sensor topic 的仿真频率、样本数和是否达标；header 无效时为墙钟频率 |
| `tf_ok` | TF 树完整性检查结果 |
| `plan_success_rate` | MoveIt 多阶段目标规划成功率 |
| `planning_time_sec` / `execution_time_sec` | 规划和执行耗时 |
| `goal_position_error_m` | 末端或目标点误差 |
| `object_position_error_m` | `panda_pick_place` 中方块稳定后中心相对目标中心的三维落点误差，阈值为 `0.05 m` |
| `max_controller_error_rad` / `peak_controller_error_rad` | controller 跟踪误差 |
| `min_tcp_clearance_m` | TCP 与障碍物的最小 clearance |
| `moveit_error_code` | MoveIt 返回码 |
| `business_actions` | task runner 声明的业务步骤 |
| `adapter_health` | 外部模块 adapter 的启动状态和日志 |
| `adapter_data_sources` | 外部模块 adapter 的数据源摘要，例如 `/scan_3d` 图片、点云来源和帧策略 |
| `module_services` | 外部模块服务等待和调用结果 |
| `module_topics` | 外部模块关键 topic 采样和断言结果 |
| `module_failures` | 外部模块验收失败原因 |

## 产物结构

```text
robot_sim_runs/<timestamp>_<case>_<profile>/
  manifest.json
  effective_case.yaml
  effective_profile.yaml
  robot.urdf
  metrics.json
  validation_metrics.json
  report.md
  report.html
  media/
    metadata.json
    final.png
    pick_place.mp4
  logs/
    sim.launch.log
    profile_lint.log
    check_urdf.log
    sensor_hz.log
    tf_tree.log
    moveit.log
    validation_case.log
  rosbag/
    metadata.yaml
```

`report.md` 和 `report.html` 来自同一个报告模型。CI 推荐上传整个 run directory，而不是只上传日志。

`panda_pick_place` 的抓取依赖 Gazebo DetachableJoint 创建固定逻辑连接；由于 Gazebo DetachableJoint 默认以 attached 状态启动，`run_case` 会在 smoke motion 前先执行 setup detach，正式抓取/放置验收再确认运行期 `attached` / `detached` 状态。夹爪开合是真实控制动作，但 attach 不依赖手指接触、摩擦力或夹持力，不代表高保真接触抓取。报告中 `goal_position_error_m` 表示最终 TCP 相对 `place_retreat` 的误差，`object_position_error_m` 表示方块稳定后的目标落点误差。

## Gazebo Plugin 检查

```bash
gz plugin -p "$(ros2 pkg prefix gz_ros2_control)/lib/libgz_ros2_control-system.so" --info
```

输出应包含：

```text
gz_ros2_control::GazeboSimROS2ControlPlugin
```
