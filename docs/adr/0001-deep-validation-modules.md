# ADR 0001：v3 验收深模块 seam

- 状态：Accepted
- 日期：2026-07-30

## Context

`run_case`、`sim_smoke_helper`、Gazebo 对象交互和报告生成曾集中在两个大型 CLI
模块中。profile、validation case、task event、metrics 和 manifest 在模块间以裸字典
传递；bringup 与 scenarios 还分别维护了一份逐渐漂移的 schema validator。

本次调整必须保持 `schema: 3`、CLI、旧 loader 字典以及运行产物字段形状不变。

## Decision

- `robot_sim_config` 是唯一 schema validation 实现。schema 文件仍由 bringup 和
  scenarios 各自拥有；兼容 wrapper 只负责解析本包 schema path。
- typed loader 是 profile/case 的规范入口；旧 loader 通过 `to_legacy_dict()` 保持原
  返回形状。
- `ValidationPipeline.execute(ValidationRequest) -> RunResult` 是完整验收生命周期的
  interface。subprocess 和测试脚本通过 `ProcessAdapter` seam 注入。
- `GazeboObjectInteraction` 拥有 attach、detach、initial state 和稳定 pose 验收规则；
  Gazebo transport 与内存 adapter 位于其内部 seam。
- `ReportModel.from_run()` 产生单一规范化视图，Markdown 和 HTML renderer 都是无 I/O
  的纯渲染。
- `sim_smoke_helper` 只保留 13 个现有子命令的 argparse contract，并将
  `SmokeCommandRequest` 分派给 runtime-profile、runtime-checks 或
  validation-executor interface。

## Dependency direction

```text
robot_sim_config
  <- robot_sim_scenarios
  <- robot_sim_bringup.robot_domain typed loaders

run_case CLI
  -> ValidationPipeline
     -> ProcessAdapter
     -> ReportModel

sim_smoke_helper CLI
  -> runtime_profile / runtime_checks / validation_executor
     -> GazeboObjectInteraction
        -> GazeboObjectAdapter
```

schema 包不得反向依赖业务包。renderer 不执行文件 I/O。Gazebo 业务规则不得进入
transport adapter。测试和调用方使用同一个深模块 interface，不再导入 CLI private
helper。

## Compatibility constraints

- 不修改 `run_case` 或 `sim_smoke_helper` 的命令、参数、退出码与错误语义。
- 不修改任何 `schema: 3` JSON Schema。
- 不修改 manifest、metrics、validation metrics 或 NDJSON event 字段形状。
- `load_sim_profile()` 与 `load_validation_case()` 继续返回兼容字典。
- 新模型使用 Python 3.10 标准库 `dataclass`、`Enum`、`Protocol`，不增加运行时模型
  框架依赖。
