# 配置说明

`robot_sim` 当前维护 `schema: 3` 机器人仿真配置。通用 `schema: 4` ROS2 pipeline
验证配置已经移动到同级项目 `robot_validation`。

| kind | 作用 | 常见路径 |
| --- | --- | --- |
| `sim_profile` | 描述机器人如何启动、控制、规划、挂载传感器和验收 smoke 指标 | `robot_sim/profiles/*.yaml` |
| `scene` | 描述完整工况世界、区域、对象、workspace、参数和随机生成器 | `robot_sim/scenes/*.yaml` |
| `world_preset` | 描述 legacy/base-world 资产组合 | `robot_sim/world_presets/*.yaml` |
| `validation_case` | 描述一次 v3 机器人仿真验收 | `robot_sim/validation_cases/*.yaml` |

v1/v2 外部配置不会静默兼容。先迁移到 v3：

```bash
ros2 run robot_sim_bringup migrate_config --input old.yaml --output new.yaml
```

## sim_profile

`sim_profile` 是机器人接入的核心入口。

```yaml
schema: 3
kind: sim_profile
name: panda
metadata:
  package: robot_sim_bringup
  robot_name: panda
capabilities:
  task_families: [empty_motion, pick_place, sensor_calibration, conveyor_sorting]
  sensors: [camera, depth, lidar, imu]
end_effector:
  planning_group: panda_arm
  tool_link: panda_link8
```

主要字段：

| 字段 | 说明 |
| --- | --- |
| `metadata` | profile 所属 package、robot name、vendor/model 等信息 |
| `capabilities` | 支持的标准任务族和传感器集合 |
| `end_effector` | MoveIt planning group、tool link、可选 gripper 描述 |
| `robot` | xacro、spawn 名称、pose、xacro 参数 |
| `layouts` | 单机/分布式 namespace 与 world 选择 |
| `worlds` | 每个 world source 必须明确为 `scene`、`world_preset` 或 `file` |
| `gazebo` | Gazebo launch、resource path 和启动参数 |
| `control` | controller yaml、controller manager 和 spawner |
| `moveit` | MoveIt launch、SRDF、kinematics、OMPL、RViz |
| `bridges` / `bridge_groups` | ros_gz_bridge topic 声明 |
| `sensors` | 传感器能力、xacro 开关和 receiver 配置 |
| `smoke` | controller、sensor Hz、TF 和轨迹验收规则 |

`control.spawners` 的每项必须在 controller YAML 的 controller manager 参数中声明
`type`。启动器会把当前 feature gate 启用的 controller 交给同一个 spawner，先逐个加载、
配置，再成组激活，避免并发 `switch_controller`。各项 `timeout` 的最大值同时用于等待
controller manager、service response 和 controller switch。

校验：

```bash
ros2 run robot_sim_bringup profile_lint --profile panda --mode full --require-moveit --require-receivers
ros2 run robot_sim_bringup profile_lint --profile fanuc_m20id12l_industrial_cell --mode full --require-moveit --require-receivers
```

## scene

`scene` 表达可复用工况。它包含 world 物理设置、light、objects、regions、
workspace、可选参数、variant 和 generator。

```yaml
schema: 3
kind: scene
name: industrial_cell
parameters:
  generated_obstacle_count:
    type: integer
    default: 3
variants:
  dense_obstacles:
    parameters:
      generated_obstacle_count: 6
generators:
  - type: random_boxes
    count: ${generated_obstacle_count}
    seed: 11
    region: obstacle_zone
    geometry:
      type: box
      size: [0.12, 0.12, 0.20]
```

几何和材质支持两种层级：

- 简单对象可用 `geometry`，也可拆成 `visual_geometry` 和 `collision_geometry`。规划场景和
  Gazebo collision 使用 `collision_geometry`，显示使用 `visual_geometry`。
- 复杂对象可用 `links[].collisions[]` 和 `links[].visuals[]`，适合桌子、托盘、安全围栏等
  由多个低模 collision 和高质量 visual 组合的资产。
- `geometry.type` 支持 `box`、`cylinder`、`plane` 和 `mesh`。mesh 使用 SDF URI，例如
  `model://tabletop_pick_place/meshes/shallow_tray.obj`，可选 `scale: [x, y, z]`。
- `material.pbr.metal` 可声明 Gazebo Ogre2 PBR 字段，例如 `metalness`、`roughness`，
  以及 `albedo_map`、`normal_map`、`roughness_map`、`metalness_map`。

示例：

```yaml
- name: parts_tray
  type: model
  static: true
  pose: [1.15, -0.38, 0.462, 0.0, 0.0, 0.0]
  tags: [tray, visual_marker, noncritical]
  links:
    - name: tray_link
      pose: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
      collisions:
        - name: tray_lowpoly_collision
          pose: [0.0, 0.0, 0.014, 0.0, 0.0, 0.0]
          geometry: {type: box, size: [0.56, 0.36, 0.028]}
      visuals:
        - name: tray_visual_mesh
          pose: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
          geometry:
            type: mesh
            uri: model://tabletop_pick_place/meshes/shallow_tray.obj
            scale: [0.56, 0.36, 0.055]
          material:
            ambient: [0.09, 0.10, 0.11, 1.0]
            diffuse: [0.16, 0.17, 0.18, 1.0]
            specular: [0.34, 0.34, 0.32, 1.0]
            pbr:
              metal:
                metalness: 0.65
                roughness: 0.36
```

下载型高画质装饰资产应标记为 `type: include`、`optional: true` 和 `tags: [optional]`。
默认不会写入生成的 world，避免无网环境或 CI 被 Gazebo Fuel 下载阻塞。需要显示这些资产时：

```bash
python src/core/robot_sim_scenarios/examples/load_scene.py --scene tabletop_pick_place --enable-fuel
```

## validation_case

`validation_case` 描述一次完整 v3 验收。

```yaml
schema: 3
kind: validation_case
name: industrial_obstacle_clearance
launch:
  profile: fanuc_m20id12l_industrial_cell
  mode: full
  layout: single
  timeout_sec: 120
scene:
  package: robot_sim_scenarios
  path: scenes/industrial_cell.yaml
task:
  type: obstacle_clearance
  seed: 17
  start_region: planning_start
  goal_region: planning_goal
planning_scene:
  apply: true
  exclude_tags: [ground, robot_mount, pedestal, visual_marker, optional]
expect:
  max_goal_position_error_m: 0.30
  max_controller_error_rad: 0.50
  require_tf_ok: true
artifacts:
  rosbag:
    enabled: true
    topic_group: all
  reports: [md, html]
```

`task.type` 必须是标准任务族之一：

```text
empty_motion
obstacle_clearance
fixture_to_pallet
pick_place
sensor_calibration
conveyor_sorting
module_validation
```

`module_validation` 用于接入外部 ROS2 模块，可选字段包括 `module`、`adapters`
和 `expect.module`。详见 [外部模块接入指南](../guide/external-modules.md)。

`expect.required_sensor_min_hz` 和 `expect.topics[].min_hz` 校验 Gazebo 消息 header
时间对应的仿真频率；没有合法 header 时间戳的消息才回退到墙钟频率。这样 CI 的
real-time factor 低于 1 时不会把正常的仿真传感器误判为降频。

## 外部 Package 发现

推荐把新机器人放在独立 ROS package 中，而不是改本仓库内置配置。标准路径：

```text
share/<pkg>/robot_sim/profiles/*.yaml
share/<pkg>/robot_sim/validation_cases/*.yaml
share/<pkg>/robot_sim/scenes/*.yaml
```

`world_presets/` 仍是 `robot_sim_scenarios` 支持的 legacy world source。外部 package
需要使用时，在 profile 的 `worlds.<name>.world_preset` 中用 `package/path` 显式引用。

运行：

```bash
ros2 run robot_sim_bringup run_case \
  --profile-package my_robot_sim \
  --profile my_robot \
  --case-package my_robot_sim \
  --case smoke_empty_motion \
  --scene-package my_robot_sim
```

如果需要通用 topic/service/TF/process 验证、data source replay、evaluator 或 dataset
工作流，请使用同级项目 `robot_validation`。
