"""Pure report model and renderers for validation artifacts."""

from __future__ import annotations

from dataclasses import dataclass
import html
import os
from pathlib import Path
from typing import Any, Mapping

from robot_sim_bringup.robot_domain.models import RunManifest, RunMetrics


@dataclass(frozen=True)
class ReportModel:
    """One normalized view shared by Markdown and HTML renderers."""

    manifest: Mapping[str, Any]
    metrics: Mapping[str, Any]
    run_dir: Path
    status: str

    @classmethod
    def from_run(
        cls,
        manifest: RunManifest | Mapping[str, Any],
        metrics: RunMetrics | Mapping[str, Any],
    ) -> "ReportModel":
        manifest_mapping = (
            manifest.to_mapping() if isinstance(manifest, RunManifest) else dict(manifest)
        )
        metrics_mapping = (
            metrics.to_mapping() if isinstance(metrics, RunMetrics) else dict(metrics)
        )
        return cls(
            manifest=manifest_mapping,
            metrics=metrics_mapping,
            run_dir=Path(manifest_mapping.get("run_dir", "")),
            status="PASS" if metrics_mapping.get("passed") else "FAIL",
        )

    @property
    def case_name(self) -> str:
        return str(self.manifest.get("case", {}).get("name", ""))

    def render_markdown(self) -> str:
        manifest = self.manifest
        metrics = self.metrics
        lines = [
            f"# robot_sim Validation Report: {self.case_name}",
            "",
            f"- Status: **{self.status}**",
            f"- Profile: `{manifest['launch']['profile']}`",
            f"- Mode: `{manifest['launch']['mode']}`",
            f"- Scene: `{manifest['scene']['name']}`",
            f"- Task: `{manifest.get('task', {}).get('type', metrics.get('task_type', ''))}`",
            f"- Started: `{manifest.get('started_at')}`",
            f"- Finished: `{manifest.get('finished_at')}`",
            f"- Run directory: `{manifest['run_dir']}`",
            "",
        ]
        if metrics.get("error"):
            lines.extend(["## Failure", "", str(metrics["error"]), ""])

        lines.extend([
            "## Steps",
            "",
            "| Step | Status | Duration | Log |",
            "| --- | --- | ---: | --- |",
        ])
        for step in metrics.get("steps", []):
            duration = step.get("duration_sec")
            duration_text = f"{duration:.2f}s" if isinstance(duration, (int, float)) else ""
            lines.append(
                f"| {step.get('name', '')} | {_status(step)} | {duration_text} | "
                f"`{step.get('log', '')}` |"
            )

        lines.extend([
            "",
            "## Business Actions",
            "",
            "| Action | Type | Detail |",
            "| --- | --- | --- |",
        ])
        for action in metrics.get("business_actions", []):
            detail = ", ".join(
                f"{key}={value}"
                for key, value in action.items()
                if key not in ("name", "type")
            )
            lines.append(
                f"| {action.get('name', '')} | {action.get('type', '')} | `{detail}` |"
            )

        lines.extend([
            "",
            "## Task Events",
            "",
            "| Event | Status | Detail |",
            "| --- | --- | --- |",
        ])
        for event in metrics.get("task_events", []):
            lines.append(
                f"| {event.get('name', '')} | {_status(event)} | "
                f"`{event.get('detail', '')}` |"
            )

        if _has_module_metrics(metrics):
            lines.extend(["", "## External Module", ""])
            failures = metrics.get("module_failures", [])
            lines.append(f"- Module failures: `{len(failures)}`")
            lines.extend(f"  - `{failure}`" for failure in failures)
            lines.extend([
                "",
                "| Adapter | Type | Status | Log |",
                "| --- | --- | --- | --- |",
            ])
            for adapter in metrics.get("adapter_health", []):
                lines.append(
                    f"| {adapter.get('name', '')} | {adapter.get('type', '')} | "
                    f"{adapter.get('status', '')} | `{adapter.get('log', '')}` |"
                )
            if metrics.get("adapter_data_sources"):
                lines.extend([
                    "",
                    "| Adapter Data Source | Policy | Frame | Image | Point Cloud |",
                    "| --- | --- | --- | --- | --- |",
                ])
                for source in metrics.get("adapter_data_sources", []):
                    for frame in source.get("frames", []):
                        lines.append(
                            f"| {source.get('adapter', '')} | "
                            f"{source.get('frame_policy', '')} | "
                            f"{frame.get('data_source', '')} | "
                            f"`{frame.get('image_path', '')}` | "
                            f"`{_point_cloud_text(frame)}` |"
                        )
            lines.extend([
                "",
                "| Service/Action | Type | OK | Duration |",
                "| --- | --- | --- | ---: |",
            ])
            for service in metrics.get("module_services", []):
                duration = service.get("duration_sec")
                duration_text = (
                    f"{duration:.2f}s" if isinstance(duration, (int, float)) else ""
                )
                lines.append(
                    f"| {service.get('name') or service.get('service', '')} | "
                    f"{service.get('service_type', '')} | {service.get('ok', '')} | "
                    f"{duration_text} |"
                )
            lines.extend([
                "",
                "| Topic | Type | Count | OK |",
                "| --- | --- | ---: | --- |",
            ])
            for topic in metrics.get("module_topics", []):
                lines.append(
                    f"| `{topic.get('name', '')}` | `{topic.get('type', '')}` | "
                    f"{topic.get('count', '')} | {topic.get('ok', '')} |"
                )
            lines.extend([
                "",
                "| Event | Type | OK |",
                "| --- | --- | --- |",
            ])
            for event in metrics.get("module_events", []):
                lines.append(
                    f"| {event.get('name', '')} | {event.get('type', '')} | "
                    f"{event.get('ok', '')} |"
                )

        lines.extend([
            "",
            "## Metrics",
            "",
            f"- MoveIt plan success rate: `{metrics.get('plan_success_rate', '')}`",
            f"- Planning time: `{metrics.get('planning_time_sec', '')}` sec",
            f"- Execution time: `{metrics.get('execution_time_sec', '')}` sec",
            f"- Goal position error: `{metrics.get('goal_position_error_m', '')}` m",
            f"- Object position error: `{metrics.get('object_position_error_m', '')}` m",
            f"- Final object pose: `{metrics.get('final_object_pose', {})}`",
            f"- Minimum TCP clearance: `{metrics.get('min_tcp_clearance_m', '')}` m",
            f"- Max controller error: `{metrics.get('max_controller_error_rad', '')}` rad",
            f"- TF OK: `{metrics.get('tf_ok', '')}`",
            f"- MoveIt error code: `{metrics.get('moveit_error_code', '')}`",
            "",
            "## Sensor Hz",
            "",
            "| Topic | Hz | Samples | OK |",
            "| --- | ---: | ---: | --- |",
        ])
        for topic, values in sorted(metrics.get("sensor_hz", {}).items()):
            lines.append(
                f"| `{topic}` | {values.get('hz', 0.0):.2f} | "
                f"{values.get('samples', '')} | {values.get('ok', False)} |"
            )

        artifacts = manifest.get("artifacts", {})
        lines.extend([
            "",
            "## Artifacts",
            "",
            f"- Manifest: `{artifacts.get('manifest', '')}`",
            f"- Metrics: `{artifacts.get('metrics', '')}`",
            f"- Effective case: `{artifacts.get('effective_case', '')}`",
            f"- Effective profile: `{artifacts.get('effective_profile', '')}`",
            f"- Rosbag: `{artifacts.get('rosbag', '')}`",
            f"- Media metadata: `{artifacts.get('media_metadata', '')}`",
            f"- Final PNG: `{artifacts.get('media_screenshot', '')}`",
            f"- Pick-place MP4: `{artifacts.get('media_video', '')}`",
            f"- Simulation log: `{artifacts.get('simulation_log', '')}`",
            "",
        ])
        return "\n".join(lines)

    def render_html(self) -> str:
        manifest = self.manifest
        metrics = self.metrics
        title = f"robot_sim Validation Report · {self.case_name}"
        cards = [
            ("Plan Success", _format_percent(metrics.get("plan_success_rate"))),
            ("Execution", _format_duration(metrics.get("execution_time_sec"))),
            ("Goal Error", _format_number(metrics.get("goal_position_error_m"), "m")),
            ("Object Error", _format_number(metrics.get("object_position_error_m"), "m")),
            (
                "Controller Error",
                _format_number(metrics.get("max_controller_error_rad"), "rad"),
            ),
            (
                "TF",
                "OK"
                if metrics.get("tf_ok")
                else ("FAIL" if metrics.get("tf_ok") is False else "n/a"),
            ),
            ("Task Events", _event_summary(metrics.get("task_event_summary", {}))),
        ]
        return "\n".join([
            "<!doctype html>",
            "<html lang=\"zh-CN\">",
            "<head>",
            "  <meta charset=\"utf-8\">",
            "  <meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">",
            f"  <title>{html.escape(title)}</title>",
            "  <style>",
            _REPORT_CSS,
            "  </style>",
            "</head>",
            "<body>",
            "  <main class=\"report-shell\">",
            "    <section class=\"hero\">",
            "      <div>",
            "        <p class=\"eyebrow\">robot_sim validation report</p>",
            f"        <h1>{html.escape(self.case_name or 'unknown')}</h1>",
            f"        <p class=\"subtitle\">{html.escape(manifest.get('case', {}).get('description', '') or 'Simulation validation run')}</p>",
            "      </div>",
            f"      <div class=\"status-badge {_status_class(self.status)}\">{self.status}</div>",
            "    </section>",
            "    <section class=\"meta-grid\">",
            _definition_card("Profile", manifest.get("launch", {}).get("profile", "")),
            _definition_card("Mode", manifest.get("launch", {}).get("mode", "")),
            _definition_card("Scene", manifest.get("scene", {}).get("name", "")),
            _definition_card(
                "Task",
                manifest.get("task", {}).get("type", metrics.get("task_type", "")),
            ),
            _definition_card("Started", manifest.get("started_at", "")),
            _definition_card("Finished", manifest.get("finished_at", "")),
            "    </section>",
            _failure_html(metrics),
            "    <section class=\"metric-grid\">",
            *[_metric_card(label, value) for label, value in cards],
            "    </section>",
            _steps_html(metrics, self.run_dir),
            _phases_html(metrics),
            _business_actions_html(metrics),
            _task_events_html(metrics),
            _sensor_html(metrics),
            _media_html(manifest, metrics, self.run_dir),
            _artifacts_html(manifest, self.run_dir),
            "  </main>",
            "</body>",
            "</html>",
            "",
        ])


_REPORT_CSS = """
    :root { color-scheme: light; --bg: #f4f7fb; --panel: #fff; --text: #122033;
      --muted: #637089; --line: #dbe3ee; --pass: #0f8a5f; --pass-bg: #dff8ed;
      --fail: #bf2f2f; --fail-bg: #ffe4e4; --skip: #8a6515;
      --skip-bg: #fff2c6; --accent: #2457d6; }
    * { box-sizing: border-box; }
    body { margin: 0; background: linear-gradient(180deg, #f8fbff, var(--bg));
      color: var(--text); font: 15px/1.55 Inter, ui-sans-serif, system-ui, sans-serif; }
    a { color: var(--accent); text-decoration: none; }
    .report-shell { width: min(1180px, calc(100% - 40px)); margin: 32px auto 56px; }
    .hero { display: flex; justify-content: space-between; gap: 24px; align-items: center;
      padding: 32px; border-radius: 28px; background: linear-gradient(135deg,#17213b,#244fbf);
      color: #fff; box-shadow: 0 18px 48px rgba(24,39,75,.10); }
    .eyebrow { margin: 0 0 8px; text-transform: uppercase; letter-spacing: .12em;
      font-size: 12px; opacity: .76; }
    h1 { margin: 0; font-size: clamp(28px,4vw,46px); line-height: 1.05; }
    h2 { margin: 0 0 16px; font-size: 20px; }
    .subtitle { margin: 12px 0 0; color: rgba(255,255,255,.78); }
    .status-badge,.pill { border-radius: 999px; font-weight: 800; }
    .status-badge { padding: 12px 18px; letter-spacing: .08em; }
    .status-pass { background: var(--pass-bg); color: var(--pass); }
    .status-fail { background: var(--fail-bg); color: var(--fail); }
    .status-skipped { background: var(--skip-bg); color: var(--skip); }
    .meta-grid,.metric-grid { display: grid;
      grid-template-columns: repeat(auto-fit,minmax(160px,1fr)); gap: 14px; margin-top: 18px; }
    .card,.section { background: rgba(255,255,255,.92); border: 1px solid var(--line);
      border-radius: 20px; box-shadow: 0 8px 28px rgba(24,39,75,.06); }
    .card { padding: 16px; } .section { margin-top: 18px; padding: 22px; overflow: hidden; }
    .label { margin: 0 0 4px; color: var(--muted); font-size: 12px;
      text-transform: uppercase; letter-spacing: .08em; }
    .value { margin: 0; font-weight: 700; overflow-wrap: anywhere; }
    .metric-value { font-size: 24px; line-height: 1.1; }
    table { width: 100%; border-collapse: collapse; }
    th,td { padding: 10px 12px; border-bottom: 1px solid var(--line);
      text-align: left; vertical-align: top; }
    th { color: var(--muted); font-size: 12px; text-transform: uppercase; }
    code { background: #eef3fb; border-radius: 7px; padding: 2px 6px; }
    .pill { display: inline-flex; padding: 3px 9px; font-size: 12px; }
    .muted { color: var(--muted); } .failure { background: var(--fail-bg); }
    .detail { max-width: 520px; overflow-wrap: anywhere; }
    .media-grid { display: grid; gap: 14px; }
    .media-preview { width: 100%; max-height: 560px; object-fit: contain;
      border-radius: 14px; border: 1px solid var(--line); background: #0b1020; }
    @media (max-width:720px) { .hero { align-items:flex-start; flex-direction:column; }
      table { display:block; overflow-x:auto; } }
"""


def _status(value: Mapping[str, Any]) -> str:
    if value.get("status"):
        return str(value["status"]).upper()
    return "PASS" if value.get("passed", value.get("ok", True)) else "FAIL"


def _has_module_metrics(metrics: Mapping[str, Any]) -> bool:
    return any(
        metrics.get(key)
        for key in (
            "adapter_health",
            "module_services",
            "module_topics",
            "module_events",
            "module_failures",
            "adapter_data_sources",
        )
    )


def _point_cloud_text(frame: Mapping[str, Any]) -> str:
    if frame.get("point_cloud_path"):
        return str(frame["point_cloud_path"])
    if frame.get("point_cloud_source") == "synthetic":
        params = frame.get("synthetic_point_cloud", {})
        return (
            "synthetic"
            f" x_span_m={params.get('x_span_m', '')}"
            f" y_span_m={params.get('y_span_m', '')}"
            f" z_m={params.get('z_m', '')}"
        )
    return str(frame.get("point_cloud_source", ""))


def _definition_card(label: Any, value: Any) -> str:
    return (
        "      <article class=\"card\">"
        f"<p class=\"label\">{html.escape(str(label))}</p>"
        f"<p class=\"value\">{html.escape(str(value))}</p></article>"
    )


def _metric_card(label: Any, value: Any) -> str:
    return (
        "      <article class=\"card\">"
        f"<p class=\"label\">{html.escape(str(label))}</p>"
        f"<p class=\"value metric-value\">{html.escape(str(value))}</p></article>"
    )


def _failure_html(metrics: Mapping[str, Any]) -> str:
    failures = list(metrics.get("validation_failures", []) or [])
    if metrics.get("error"):
        failures.insert(0, str(metrics["error"]))
    if not failures:
        return ""
    rows = "".join(f"<li>{html.escape(str(item))}</li>" for item in failures)
    return f"<section class=\"section failure\"><h2>Failure</h2><ul>{rows}</ul></section>"


def _steps_html(metrics: Mapping[str, Any], run_dir: Path) -> str:
    rows = [
        "<tr>"
        f"<td>{html.escape(str(step.get('name', '')))}</td>"
        f"<td>{_status_pill(_status(step))}</td>"
        f"<td>{html.escape(_format_duration(step.get('duration_sec')))}</td>"
        f"<td>{_artifact_link(step.get('log', ''), run_dir)}</td></tr>"
        for step in metrics.get("steps", [])
    ]
    return _table("Run Steps", ["Step", "Status", "Duration", "Log"], rows)


def _phases_html(metrics: Mapping[str, Any]) -> str:
    rows = []
    for index, phase in enumerate(metrics.get("phases", []), start=1):
        target = phase.get("target_pose", [])
        actual = phase.get("actual_tcp_position") or []
        rows.append(
            "<tr>"
            f"<td>{index}</td>"
            f"<td>{html.escape(str(phase.get('region') or phase.get('name') or ''))}</td>"
            f"<td>{_status_pill('PASS' if phase.get('success') else 'FAIL')}</td>"
            f"<td>{html.escape(str(phase.get('execution_mode') or 'moveit_pose_goal'))}</td>"
            f"<td>{html.escape(_format_duration(phase.get('execution_time_sec')))}</td>"
            f"<td><code>{html.escape(', '.join(_format_float(v) for v in target[:3]))}</code></td>"
            f"<td><code>{html.escape(', '.join(_format_float(v) for v in actual[:3]))}</code></td>"
            f"<td>{html.escape(_format_number(phase.get('waypoint_position_error_m'), 'm'))}</td>"
            "</tr>"
        )
    return _table(
        "Validation Phases",
        ["#", "Region", "Status", "Mode", "Duration", "Target xyz", "Actual TCP xyz", "Waypoint Error"],
        rows,
    )


def _business_actions_html(metrics: Mapping[str, Any]) -> str:
    rows = []
    for action in metrics.get("business_actions", []):
        detail = ", ".join(
            f"{key}={value}" for key, value in action.items() if key not in ("name", "type")
        )
        rows.append(
            "<tr>"
            f"<td>{html.escape(str(action.get('name', '')))}</td>"
            f"<td>{html.escape(str(action.get('type', '')))}</td>"
            f"<td class=\"detail\"><code>{html.escape(detail)}</code></td></tr>"
        )
    return _table("Business Actions", ["Action", "Type", "Detail"], rows)


def _task_events_html(metrics: Mapping[str, Any]) -> str:
    rows = [
        "<tr>"
        f"<td>{html.escape(str(event.get('name', '')))}</td>"
        f"<td>{_status_pill(_status(event))}</td>"
        f"<td class=\"detail\">{html.escape(str(event.get('detail', '')))}</td></tr>"
        for event in metrics.get("task_events", [])
    ]
    return _table("Task Events", ["Event", "Status", "Detail"], rows)


def _sensor_html(metrics: Mapping[str, Any]) -> str:
    rows = [
        "<tr>"
        f"<td><code>{html.escape(str(topic))}</code></td>"
        f"<td>{html.escape(_format_number(values.get('hz'), 'Hz'))}</td>"
        f"<td>{html.escape(str(values.get('samples', '')))}</td>"
        f"<td>{_status_pill('PASS' if values.get('ok') else 'FAIL')}</td></tr>"
        for topic, values in sorted(metrics.get("sensor_hz", {}).items())
    ]
    return _table("Sensor Hz", ["Topic", "Hz", "Samples", "Status"], rows)


def _media_html(
    manifest: Mapping[str, Any],
    metrics: Mapping[str, Any],
    run_dir: Path,
) -> str:
    media = metrics.get("media", {})
    artifacts = manifest.get("artifacts", {})
    screenshot = media.get("screenshot") or artifacts.get("media_screenshot", "")
    video = media.get("video") or artifacts.get("media_video", "")
    if not screenshot and not video and not media:
        return ""
    items = [
        f"<p class=\"muted\">Frames: {html.escape(str(media.get('frame_count', '')))} · "
        f"Duration: {html.escape(_format_duration(media.get('duration_sec')))} · "
        f"Status: {html.escape('OK' if media.get('ok') else 'FAIL')}</p>",
        "<div class=\"media-grid\">",
    ]
    if screenshot:
        href = _relative_href(screenshot, run_dir)
        items.append(
            f"<img class=\"media-preview\" src=\"{html.escape(href, quote=True)}\" "
            "alt=\"Final validation frame\">"
        )
    if video:
        href = _relative_href(video, run_dir)
        items.append(
            f"<video class=\"media-preview\" controls "
            f"src=\"{html.escape(href, quote=True)}\"></video>"
        )
    items.append("</div>")
    return "<section class=\"section\"><h2>Media</h2>" + "".join(items) + "</section>"


def _artifacts_html(manifest: Mapping[str, Any], run_dir: Path) -> str:
    labels = {
        "manifest": "Manifest",
        "metrics": "Metrics",
        "events": "Events",
        "effective_case": "Effective Case",
        "effective_profile": "Effective Profile",
        "report_md": "Markdown Report",
        "robot_urdf": "Robot URDF",
        "simulation_log": "Simulation Log",
        "rosbag": "Rosbag",
        "media_metadata": "Media Metadata",
        "media_screenshot": "Final PNG",
        "media_video": "Pick-place MP4",
    }
    rows = [
        "<tr>"
        f"<td>{html.escape(label)}</td>"
        f"<td>{_artifact_link(manifest.get('artifacts', {}).get(key, ''), run_dir)}</td>"
        "</tr>"
        for key, label in labels.items()
        if manifest.get("artifacts", {}).get(key)
    ]
    return _table("Artifacts", ["Artifact", "Path"], rows)


def _table(title: str, headers: list[str], rows: list[str]) -> str:
    if not rows:
        return (
            f"<section class=\"section\"><h2>{html.escape(title)}</h2>"
            "<p class=\"muted\">No data recorded.</p></section>"
        )
    head = "".join(f"<th>{html.escape(header)}</th>" for header in headers)
    return (
        f"<section class=\"section\"><h2>{html.escape(title)}</h2>"
        f"<table><thead><tr>{head}</tr></thead><tbody>{''.join(rows)}</tbody></table>"
        "</section>"
    )


def _status_pill(status: str) -> str:
    normalized = str(status or "").upper()
    return (
        f"<span class=\"pill {_status_class(normalized)}\">"
        f"{html.escape(normalized)}</span>"
    )


def _status_class(status: str) -> str:
    if str(status).upper() == "PASS":
        return "status-pass"
    if str(status).upper() == "SKIPPED":
        return "status-skipped"
    return "status-fail"


def _artifact_link(value: Any, run_dir: Path) -> str:
    if not value:
        return ""
    href = _relative_href(value, run_dir)
    return (
        f"<a href=\"{html.escape(href, quote=True)}\">"
        f"<code>{html.escape(href)}</code></a>"
    )


def _relative_href(value: Any, run_dir: Path) -> str:
    href = str(value or "")
    try:
        path = Path(href)
        if path.is_absolute() and run_dir:
            return os.path.relpath(path, run_dir)
    except Exception:
        pass
    return href


def _event_summary(summary: Mapping[str, Any]) -> str:
    if not summary:
        return "n/a"
    return " / ".join(
        f"{key} {summary.get(key, 0)}"
        for key in ("PASS", "FAIL", "SKIPPED")
        if key in summary
    )


def _format_duration(value: Any) -> str:
    return f"{value:.2f}s" if isinstance(value, (int, float)) else ""


def _format_percent(value: Any) -> str:
    return f"{value * 100:.0f}%" if isinstance(value, (int, float)) else "n/a"


def _format_number(value: Any, unit: str = "") -> str:
    if not isinstance(value, (int, float)):
        return "n/a"
    return f"{value:.3f}{f' {unit}' if unit else ''}"


def _format_float(value: Any) -> str:
    return f"{value:.3f}" if isinstance(value, (int, float)) else str(value)
