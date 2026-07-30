# Bringup

`robot_sim_bringup` 是仿真入口包。

主要能力：

- `sim.launch.py`：按 profile 与 mode 启动仿真。
- `sensor_receivers.launch.py`：按 profile 启动 receiver。
- `record_bag.launch.py`：录制 rosbag。
- `distributed_local.launch.py`：本机分布式模拟。
- `profile_lint`：检查 profile 一致性。
- `sim_smoke_helper`：保持 shell/CLI contract 的薄 adapter；行为由 runtime-profile、
  runtime-checks 和 validation-executor 模块提供。
- `run_case`：把 CLI 参数转换为 `ValidationRequest`，由 `ValidationPipeline` 执行
  validation case 并生成 manifest、metrics、report、日志和 rosbag。
- `GazeboObjectInteraction`：通过 production/in-memory adapter 统一对象 attach、
  detach、状态监听和稳定 pose 验收。
- `ReportModel`：从同一规范化视图生成 Markdown 与 HTML。

常用命令：

```bash
ros2 launch robot_sim_bringup sim.launch.py sim_profile:=panda sim_mode:=light
ros2 run robot_sim_bringup profile_lint --profile panda --mode full --require-moveit
ros2 run robot_sim_bringup run_case --case industrial_fixture_to_pallet
```
