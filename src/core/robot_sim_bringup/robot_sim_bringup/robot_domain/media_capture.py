from __future__ import annotations

import argparse
import json
from pathlib import Path
import shutil
import signal
import subprocess
import time
from typing import Iterable


_STOP = False


def encode_rgb_media(
    frames: Iterable[bytes],
    *,
    width: int,
    height: int,
    output_dir: str | Path,
    fps: float,
    screenshot: bool = True,
    video: bool = True,
    screenshot_name: str = "final.png",
    video_name: str = "pick_place.mp4",
) -> dict:
    output_path = Path(output_dir)
    output_path.mkdir(parents=True, exist_ok=True)
    frame_list = [bytes(frame) for frame in frames]
    metadata = _base_metadata(output_path, fps, screenshot_name, video_name)
    metadata.update({
        "width": int(width),
        "height": int(height),
        "frame_count": len(frame_list),
        "duration_sec": float(len(frame_list)) / max(float(fps), 0.001),
    })

    if not frame_list:
        metadata["error"] = "no camera frames were captured"
        return _finish_metadata(metadata)
    if shutil.which("ffmpeg") is None:
        metadata["error"] = "ffmpeg command is not available"
        return _finish_metadata(metadata)

    expected_size = int(width) * int(height) * 3
    bad_frame = next((index for index, frame in enumerate(frame_list) if len(frame) != expected_size), None)
    if bad_frame is not None:
        metadata["error"] = f"RGB frame {bad_frame} has invalid byte size"
        return _finish_metadata(metadata)

    if screenshot:
        png = _write_png_frame(frame_list[-1], width, height, output_path / screenshot_name)
        if not png["ok"]:
            metadata["error"] = png["error"]
            return _finish_metadata(metadata)
    else:
        metadata["screenshot"] = ""

    if video:
        result = subprocess.run(
            _video_command(width, height, fps, output_path / video_name),
            input=b"".join(frame_list),
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            check=False,
        )
        if result.returncode != 0:
            metadata["error"] = (
                "ffmpeg video encoder failed: "
                + result.stdout.decode("utf-8", errors="replace").strip()
            )
            return _finish_metadata(metadata)
    else:
        metadata["video"] = ""

    return _finish_metadata(metadata)


class StreamingMediaRecorder:
    def __init__(
        self,
        *,
        output_dir: str | Path,
        fps: float,
        screenshot: bool = True,
        video: bool = True,
        screenshot_name: str = "final.png",
        video_name: str = "pick_place.mp4",
    ) -> None:
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.fps = max(float(fps), 0.001)
        self.screenshot_enabled = bool(screenshot)
        self.video_enabled = bool(video)
        self.screenshot_name = screenshot_name
        self.video_name = video_name
        self.width: int | None = None
        self.height: int | None = None
        self.frame_count = 0
        self.first_frame_time: float | None = None
        self.last_frame_time: float | None = None
        self.last_write_time: float | None = None
        self.last_frame: bytes | None = None
        self.video_process: subprocess.Popen | None = None
        self.error = ""

    def accept_frame(self, rgb: bytes, *, width: int, height: int) -> None:
        if self.error:
            return
        now = time.monotonic()
        if self.last_write_time is not None and now - self.last_write_time < 1.0 / self.fps:
            return
        if self.width is None:
            self.width = int(width)
            self.height = int(height)
            if self.video_enabled:
                self._start_video_process()
        if int(width) != self.width or int(height) != self.height:
            self.error = "camera frame dimensions changed during recording"
            return
        expected_size = self.width * self.height * 3
        if len(rgb) != expected_size:
            self.error = "camera frame has invalid byte size"
            return
        self.last_frame = bytes(rgb)
        self.first_frame_time = self.first_frame_time if self.first_frame_time is not None else now
        self.last_frame_time = now
        self.last_write_time = now
        self.frame_count += 1
        if self.video_process is not None and self.video_process.stdin is not None:
            try:
                self.video_process.stdin.write(rgb)
                self.video_process.stdin.flush()
            except BrokenPipeError:
                self.error = "ffmpeg video encoder pipe closed"

    def close(self) -> dict:
        metadata = _base_metadata(self.output_dir, self.fps, self.screenshot_name, self.video_name)
        metadata.update({
            "width": self.width,
            "height": self.height,
            "frame_count": self.frame_count,
            "duration_sec": (
                max(0.0, float(self.last_frame_time - self.first_frame_time))
                if self.first_frame_time is not None and self.last_frame_time is not None
                else 0.0
            ),
        })
        if self.video_process is not None:
            if self.video_process.stdin is not None:
                try:
                    self.video_process.stdin.close()
                except BrokenPipeError:
                    pass
            try:
                self.video_process.wait(timeout=10.0)
            except subprocess.TimeoutExpired:
                self.video_process.kill()
                self.video_process.wait(timeout=2.0)
            if self.video_process.returncode != 0 and not self.error:
                self.error = f"ffmpeg video encoder failed with return code {self.video_process.returncode}"

        if not self.error and self.frame_count == 0:
            self.error = "no camera frames were captured"
        if not self.error and self.screenshot_enabled and self.last_frame is not None and self.width and self.height:
            result = _write_png_frame(
                self.last_frame,
                self.width,
                self.height,
                self.output_dir / self.screenshot_name,
            )
            if not result["ok"]:
                self.error = result["error"]
        if not self.screenshot_enabled:
            metadata["screenshot"] = ""
        if not self.video_enabled:
            metadata["video"] = ""
        if self.error:
            metadata["error"] = self.error
        return _finish_metadata(metadata)

    def _start_video_process(self) -> None:
        if shutil.which("ffmpeg") is None:
            self.error = "ffmpeg command is not available"
            return
        self.video_process = subprocess.Popen(
            _video_command(self.width, self.height, self.fps, self.output_dir / self.video_name),
            stdin=subprocess.PIPE,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )


def record_ros_images(
    *,
    topic: str,
    output_dir: str | Path,
    fps: float,
    screenshot: bool = True,
    video: bool = True,
) -> dict:
    import rclpy
    from sensor_msgs.msg import Image

    recorder = StreamingMediaRecorder(
        output_dir=output_dir,
        fps=fps,
        screenshot=screenshot,
        video=video,
    )
    rclpy.init(args=None)
    node = rclpy.create_node("robot_sim_media_capture")

    def callback(msg):
        try:
            rgb = rgb_bytes_from_image_msg(msg)
        except Exception as exc:
            recorder.error = str(exc)
            return
        recorder.accept_frame(rgb, width=int(msg.width), height=int(msg.height))

    subscription = node.create_subscription(Image, topic, callback, 10)
    try:
        while not _STOP and not recorder.error:
            try:
                rclpy.spin_once(node, timeout_sec=0.1)
            except Exception as exc:
                if exc.__class__.__name__ != "ExternalShutdownException":
                    raise
                break
    finally:
        try:
            node.destroy_subscription(subscription)
            node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()
    return recorder.close()


def rgb_bytes_from_image_msg(msg) -> bytes:
    encoding = str(getattr(msg, "encoding", "")).strip().lower()
    width = int(getattr(msg, "width"))
    height = int(getattr(msg, "height"))
    raw = bytes(getattr(msg, "data"))
    if encoding in ("rgb8", "r8g8b8"):
        return _packed_rows(raw, width, height, int(getattr(msg, "step", width * 3)), 3)
    if encoding == "bgr8":
        return _swap_bgr_rows(raw, width, height, int(getattr(msg, "step", width * 3)), 3)
    if encoding == "rgba8":
        return _drop_alpha_rows(raw, width, height, int(getattr(msg, "step", width * 4)), "rgba")
    if encoding == "bgra8":
        return _drop_alpha_rows(raw, width, height, int(getattr(msg, "step", width * 4)), "bgra")
    raise RuntimeError(f"unsupported image encoding for media capture: {encoding}")


def _packed_rows(raw: bytes, width: int, height: int, step: int, channels: int) -> bytes:
    row_size = width * channels
    rows = []
    for row_index in range(height):
        start = row_index * step
        row = raw[start:start + row_size]
        if len(row) != row_size:
            raise RuntimeError("image data is shorter than declared dimensions")
        rows.append(row)
    return b"".join(rows)


def _swap_bgr_rows(raw: bytes, width: int, height: int, step: int, channels: int) -> bytes:
    packed = _packed_rows(raw, width, height, step, channels)
    converted = bytearray()
    for index in range(0, len(packed), 3):
        converted.extend((packed[index + 2], packed[index + 1], packed[index]))
    return bytes(converted)


def _drop_alpha_rows(raw: bytes, width: int, height: int, step: int, order: str) -> bytes:
    packed = _packed_rows(raw, width, height, step, 4)
    converted = bytearray()
    for index in range(0, len(packed), 4):
        if order == "rgba":
            converted.extend(packed[index:index + 3])
        else:
            converted.extend((packed[index + 2], packed[index + 1], packed[index]))
    return bytes(converted)


def _write_png_frame(frame: bytes, width: int, height: int, output_path: Path) -> dict:
    if shutil.which("ffmpeg") is None:
        return {"ok": False, "error": "ffmpeg command is not available"}
    result = subprocess.run(
        [
            "ffmpeg",
            "-y",
            "-f",
            "rawvideo",
            "-pixel_format",
            "rgb24",
            "-video_size",
            f"{int(width)}x{int(height)}",
            "-i",
            "pipe:0",
            "-frames:v",
            "1",
            str(output_path),
        ],
        input=frame,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        check=False,
    )
    if result.returncode != 0:
        return {
            "ok": False,
            "error": "ffmpeg png encoder failed: "
            + result.stdout.decode("utf-8", errors="replace").strip(),
        }
    return {"ok": True, "path": str(output_path)}


def _video_command(width: int, height: int, fps: float, output_path: Path) -> list[str]:
    return [
        "ffmpeg",
        "-y",
        "-f",
        "rawvideo",
        "-pixel_format",
        "rgb24",
        "-video_size",
        f"{int(width)}x{int(height)}",
        "-framerate",
        str(float(fps)),
        "-i",
        "pipe:0",
        "-an",
        "-c:v",
        "libx264",
        "-preset",
        "veryfast",
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
        str(output_path),
    ]


def _base_metadata(output_dir: Path, fps: float, screenshot_name: str, video_name: str) -> dict:
    return {
        "ok": False,
        "fps": float(fps),
        "screenshot": str(output_dir / screenshot_name),
        "video": str(output_dir / video_name),
    }


def _finish_metadata(metadata: dict) -> dict:
    screenshot = metadata.get("screenshot")
    video = metadata.get("video")
    metadata["ok"] = (
        not metadata.get("error")
        and (not screenshot or Path(screenshot).exists())
        and (not video or Path(video).exists())
    )
    return metadata


def _write_metadata(output_dir: str | Path, metadata: dict) -> Path:
    path = Path(output_dir) / "metadata.json"
    path.write_text(json.dumps(metadata, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return path


def _handle_signal(signum, frame) -> None:
    del signum, frame
    global _STOP
    _STOP = True


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Record a ROS image topic as robot_sim validation media.")
    parser.add_argument("--topic", required=True)
    parser.add_argument("--output-dir", required=True)
    parser.add_argument("--fps", type=float, default=10.0)
    parser.add_argument("--no-screenshot", action="store_true")
    parser.add_argument("--no-video", action="store_true")
    return parser


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    signal.signal(signal.SIGINT, _handle_signal)
    signal.signal(signal.SIGTERM, _handle_signal)
    metadata = record_ros_images(
        topic=args.topic,
        output_dir=args.output_dir,
        fps=args.fps,
        screenshot=not args.no_screenshot,
        video=not args.no_video,
    )
    _write_metadata(args.output_dir, metadata)
    return 0 if metadata.get("ok") else 2


if __name__ == "__main__":
    raise SystemExit(main())
