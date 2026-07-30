# Domain Docs

How engineering skills should consume this repo's domain documentation.

## Layout

This is a single-context repo for agent-skill purposes.

The repo is a ROS 2 / Gazebo robot simulation and acceptance toolkit. It contains multiple ROS packages, but they belong to one product context: `robot_sim`.

## Before broad work, read these

- `README.md` or `README.zh-CN.md` for product positioning and user-facing entry points.
- `docs/architecture/README.md` for architecture orientation.
- `docs/architecture/module-overview.md` for package responsibilities.
- `docs/architecture/data-flow.md` for launch/runtime data flow.
- `docs/workflow/testing.md` for validation, smoke, and CI expectations.

## Conditional domain docs

If these files exist, read them when relevant:

- `CONTEXT.md` at the repo root for shared domain vocabulary.
- `docs/adr/` for architecture decisions.

Do not complain if they are missing. Create or update them only when a domain-modeling or design task resolves terminology or a durable architecture decision.

## Vocabulary rules

Prefer the repo's existing terms:

- `sim_profile` for robot/runtime capability configuration.
- `scene` for generated Gazebo scene descriptions.
- `world_preset` for composed base-world assets.
- `validation_case` for executable acceptance scenarios.
- `run_case` for the user-facing validation runner.
- `profile_lint` for static profile validation.

When introducing a new concept, check whether it belongs in the public configuration contract, internal runtime model, or legacy integration layer before naming files or APIs.

## ADR conflicts

If a proposed change contradicts an existing ADR, call it out explicitly and explain whether the ADR should be amended or the change should be rejected.
