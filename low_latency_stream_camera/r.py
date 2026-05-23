from __future__ import annotations
from common import (
    DEFAULT_RECEIVER_CONFIG_PATH,
    camera_uid,
    default_receiver_config,
    ensure_yaml_file,
    load_yaml_file,
    merge_profile,
    sanitize_profile,
    write_yaml_file,
)

import argparse
import faulthandler
import json
import logging
import math
import os
import selectors
import socket
import subprocess
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

try:
    faulthandler.enable(all_threads=True)
except Exception:
    pass

os.environ.setdefault("QT_QPA_PLATFORMTHEME", "generic")

import gi

gi.require_version("Gst", "1.0")
from gi.repository import Gst


LOGGER = logging.getLogger("low_latency_stream.receiver")

SPEED_MODE_WORKER_CODE = r"""
import os
import sys
import time
from pathlib import Path


def normalize_topic(value):
    topic = str(value or "/speed_mode").strip().replace(" ", "_")
    if not topic:
        return "/speed_mode"
    if not topic.startswith("/"):
        topic = "/" + topic
    return topic


def main():
    topic = normalize_topic(sys.argv[1] if len(sys.argv) > 1 else "/speed_mode")
    ros_log_dir = Path(
        os.environ.get(
            "ROS_LOG_DIR",
            str(Path(os.environ.get("TMPDIR", "/tmp")) / "low_latency_stream_ros"),
        )
    )
    ros_log_dir.mkdir(parents=True, exist_ok=True)
    os.environ.setdefault("ROS_LOG_DIR", str(ros_log_dir))

    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Bool

    context = rclpy.Context()
    rclpy.init(args=None, context=context)
    node = rclpy.create_node("low_latency_receiver_speed_mode", context=context)
    qos = QoSProfile(
        depth=1,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        reliability=ReliabilityPolicy.RELIABLE,
    )
    publisher = node.create_publisher(Bool, topic, qos)
    print("READY", flush=True)

    try:
        for line in sys.stdin:
            command = line.strip().lower()
            if command in {"quit", "exit", "stop"}:
                break
            message = Bool()
            message.data = command in {"1", "true", "yes", "on"}
            publisher.publish(message)
            rclpy.spin_once(node, timeout_sec=0)
            time.sleep(0.02)
    finally:
        node.destroy_publisher(publisher)
        node.destroy_node()
        if rclpy.ok(context=context):
            rclpy.shutdown(context=context)


try:
    main()
except BaseException as exc:
    print(f"ERROR {type(exc).__name__}: {exc}", flush=True)
    raise SystemExit(1)
"""

PYSIDE_IMPORT_ERROR: Exception | None = None
try:
    from PySide6 import QtCore, QtGui, QtWidgets

    PYSIDE_AVAILABLE = True
except Exception as exc:  # pragma: no cover - runtime dependency gate
    QtCore = QtGui = QtWidgets = None
    PYSIDE_AVAILABLE = False
    PYSIDE_IMPORT_ERROR = exc


def gst_quote(value: str) -> str:
    escaped = value.replace("\\", "\\\\").replace('"', '\\"')
    return f'"{escaped}"'


def normalize_rotation(value: Any) -> int:
    try:
        rotation = int(value) % 360
    except (TypeError, ValueError):
        return 0

    return rotation if rotation in {0, 90, 180, 270} else 0


def normalize_ros_topic_name(value: Any) -> str:
    topic = str(value or "/speed_mode").strip().replace(" ", "_")
    if not topic:
        return "/speed_mode"
    if not topic.startswith("/"):
        topic = f"/{topic}"
    return topic


def safe_filename_part(value: str) -> str:
    safe = "".join(char if char.isalnum() or char in "-_" else "_" for char in value)
    return safe.strip("_") or "camera"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="PySide6 extreme low-latency multi-camera receiver."
    )
    parser.add_argument(
        "--config",
        default=str(DEFAULT_RECEIVER_CONFIG_PATH),
        help="Path to the receiver YAML configuration file.",
    )
    parser.add_argument(
        "--verbose",
        action="store_true",
        help="Enable verbose logging.",
    )
    return parser.parse_args()


@dataclass
class CameraEndpoint:
    sender_id: str
    sender_name: str
    sender_ip: str
    control_port: int
    camera_id: str
    camera_name: str
    video_port: int
    profile: dict[str, int] = field(default_factory=dict)
    status: str = "offline"
    online: bool = False
    last_seen: float = 0.0
    last_error: str = ""

    @property
    def key(self) -> str:
        return camera_uid(self.sender_id, self.camera_id)


def build_camera_catalog(config: dict[str, Any]) -> dict[str, CameraEndpoint]:
    catalog: dict[str, CameraEndpoint] = {}
    for sender in config.get("known_senders", []):
        if not isinstance(sender, dict):
            continue

        sender_id = str(sender.get("id", sender.get("name", "sender")))
        sender_name = str(sender.get("name", sender_id))
        sender_ip = str(sender.get("ip", "127.0.0.1"))
        control_port = int(sender.get("control_port", 5700))

        for camera in sender.get("cameras", []):
            if not isinstance(camera, dict):
                continue

            camera_id = str(camera.get("id", camera.get("name", "camera")))
            endpoint = CameraEndpoint(
                sender_id=sender_id,
                sender_name=sender_name,
                sender_ip=sender_ip,
                control_port=control_port,
                camera_id=camera_id,
                camera_name=str(camera.get("name", camera_id)),
                video_port=int(camera.get("video_port", 5000)),
                profile=sanitize_profile(camera),
            )
            catalog[endpoint.key] = endpoint

    return catalog


def merge_runtime_metadata(
    catalog: dict[str, CameraEndpoint],
    payload: dict[str, Any],
) -> CameraEndpoint:
    sender_id = str(
        payload.get("sender_id")
        or payload.get("sender_name")
        or payload.get("sender_ip")
        or payload.get("_detected_sender_ip")
        or "sender"
    )
    camera_id = str(payload.get("camera_id")
                    or payload.get("camera_name") or "camera")
    key = camera_uid(sender_id, camera_id)

    endpoint = catalog.get(key)
    if endpoint is None:
        endpoint = CameraEndpoint(
            sender_id=sender_id,
            sender_name=str(payload.get("sender_name", sender_id)),
            sender_ip=str(payload.get("sender_ip") or payload.get(
                "_detected_sender_ip") or "0.0.0.0"),
            control_port=int(payload.get("control_port", 5700)),
            camera_id=camera_id,
            camera_name=str(payload.get("camera_name", camera_id)),
            video_port=int(payload.get("video_port", 5000)),
            profile=sanitize_profile(payload.get("profile") if isinstance(
                payload.get("profile"), dict) else {}),
        )
        catalog[key] = endpoint

    endpoint.sender_name = str(payload.get(
        "sender_name", endpoint.sender_name))
    endpoint.sender_ip = str(
        payload.get("sender_ip")
        or payload.get("_detected_sender_ip")
        or endpoint.sender_ip
    )
    endpoint.control_port = int(payload.get(
        "control_port", endpoint.control_port))
    endpoint.camera_name = str(payload.get(
        "camera_name", endpoint.camera_name))
    endpoint.video_port = int(payload.get("video_port", endpoint.video_port))
    endpoint.profile = merge_profile(
        endpoint.profile,
        payload.get("profile") if isinstance(
            payload.get("profile"), dict) else {},
    )
    endpoint.status = str(payload.get("status", endpoint.status))
    endpoint.online = True
    endpoint.last_seen = time.time()
    endpoint.last_error = str(payload.get("last_error") or "")
    return endpoint


def build_receiver_theme(accent: str) -> str:
    return f"""
        QMainWindow, QWidget {{
            background-color: #0b1020;
            color: #e5eef8;
            font-family: Inter, Segoe UI, Arial, sans-serif;
            font-size: 13px;
        }}
        QLabel#HeroTitle {{
            font-size: 28px;
            font-weight: 700;
            color: white;
        }}
        QLabel#HeroSubtitle {{
            color: #99adc6;
            font-size: 13px;
        }}
        QFrame#GlassCard, QFrame#VideoTile {{
            background: qlineargradient(x1:0, y1:0, x2:1, y2:1,
                stop:0 #11172b, stop:1 #0d1324);
            border: 1px solid rgba(255, 255, 255, 0.08);
            border-radius: 18px;
        }}
        QFrame#VideoTile[selected="true"] {{
            border: 1px solid {accent};
        }}
        QLabel#VideoTitle {{
            font-size: 15px;
            font-weight: 700;
            color: #ffffff;
        }}
        QLabel#VideoSubtitle, QLabel#HintLabel {{
            color: #8ea3be;
            font-size: 12px;
        }}
        QLabel#Chip {{
            border-radius: 12px;
            padding: 4px 10px;
            background: rgba(255,255,255,0.06);
            color: #cdd9e5;
            font-size: 11px;
            font-weight: 600;
        }}
        QLabel#MetricValue {{
            font-size: 14px;
            font-weight: 700;
            color: #ffffff;
        }}
        QLabel#MetricLabel {{
            color: #7d93af;
            font-size: 11px;
        }}
        QListWidget, QComboBox, QSpinBox, QDialog, QScrollArea {{
            background: #0f172a;
            border: 1px solid rgba(255,255,255,0.08);
            border-radius: 12px;
            color: #e5eef8;
        }}
        QListWidget::item {{
            padding: 10px;
            margin: 2px 4px;
            border-radius: 10px;
        }}
        QListWidget::item:selected {{
            background: rgba(55, 200, 255, 0.18);
            color: white;
        }}
        QPushButton {{
            background: #16213d;
            border: 1px solid rgba(255,255,255,0.08);
            border-radius: 12px;
            padding: 10px 14px;
            font-weight: 600;
        }}
        QPushButton:hover {{
            border: 1px solid rgba(255,255,255,0.18);
            background: #1a2848;
        }}
        QPushButton#ToggleButton {{
            padding: 8px 12px;
        }}
        QPushButton#ToggleButton:checked {{
            background: {accent};
            color: #06111a;
            border: none;
        }}
        QPushButton#AccentButton {{
            background: {accent};
            color: #06111a;
            border: none;
        }}
        QPushButton#AccentButton:hover {{
            background: #58d3ff;
        }}
        QSpinBox {{
            min-height: 36px;
            padding: 4px 8px;
        }}
        QGroupBox {{
            border: 1px solid rgba(255,255,255,0.08);
            border-radius: 16px;
            margin-top: 16px;
            padding-top: 18px;
        }}
        QGroupBox::title {{
            left: 14px;
            padding: 0 4px;
            color: #d7e3f3;
        }}
        QScrollArea {{
            border: none;
            background: transparent;
        }}
        QStatusBar {{
            background: #0a1020;
            color: #97abc4;
        }}
    """


if PYSIDE_AVAILABLE:

    class SpeedModePublisher:
        def __init__(self, topic: str, python_executable: str | None = None) -> None:
            self.topic = normalize_ros_topic_name(topic)
            self._lock = threading.Lock()
            self._closed = False
            self._process: subprocess.Popen[str] | None = None
            self._python_executable = python_executable
            self._start_worker()

        def _python_candidates(self) -> list[str]:
            candidates = [
                self._python_executable,
                sys.executable,
                "/usr/bin/python3",
            ]
            result: list[str] = []
            for candidate in candidates:
                if not candidate:
                    continue
                if candidate in result:
                    continue
                if Path(candidate).exists():
                    result.append(candidate)
            return result

        def _worker_environment(self) -> dict[str, str]:
            env = dict(os.environ)
            ros_log_dir = Path(
                env.get(
                    "ROS_LOG_DIR",
                    str(
                        Path(env.get("TMPDIR", "/tmp"))
                        / "low_latency_stream_ros"
                    ),
                )
            )
            ros_log_dir.mkdir(parents=True, exist_ok=True)
            env.setdefault("ROS_LOG_DIR", str(ros_log_dir))
            return env

        def _start_worker(self) -> None:
            errors: list[str] = []
            for python in self._python_candidates():
                try:
                    process = subprocess.Popen(
                        [
                            python,
                            "-u",
                            "-c",
                            SPEED_MODE_WORKER_CODE,
                            self.topic,
                        ],
                        stdin=subprocess.PIPE,
                        stdout=subprocess.PIPE,
                        stderr=subprocess.DEVNULL,
                        text=True,
                        env=self._worker_environment(),
                    )
                    ready_message = self._read_worker_ready(process)
                except Exception as exc:
                    errors.append(f"{python}: {exc}")
                    continue

                if ready_message == "READY":
                    self._process = process
                    return

                self._stop_process(process)
                errors.append(f"{python}: {ready_message or 'worker did not start'}")

            raise RuntimeError("; ".join(errors) or "ROS2 publisher worker unavailable")

        def _read_worker_ready(self, process: subprocess.Popen[str]) -> str:
            if process.stdout is None:
                return "worker stdout unavailable"

            selector = selectors.DefaultSelector()
            try:
                selector.register(process.stdout, selectors.EVENT_READ)
                events = selector.select(timeout=2.0)
                if not events:
                    return "worker startup timed out"
                return process.stdout.readline().strip()
            finally:
                selector.close()

        def _stop_process(self, process: subprocess.Popen[str]) -> None:
            if process.stdin is not None and process.poll() is None:
                try:
                    process.stdin.write("quit\n")
                    process.stdin.flush()
                except Exception:
                    pass
            try:
                process.wait(timeout=1.0)
            except subprocess.TimeoutExpired:
                process.terminate()
                try:
                    process.wait(timeout=1.0)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=1.0)

        def publish(self, enabled: bool) -> None:
            with self._lock:
                if self._closed:
                    raise RuntimeError("speed mode publisher is closed")
                if self._process is None or self._process.poll() is not None:
                    self._start_worker()
                if self._process is None or self._process.stdin is None:
                    raise RuntimeError("speed mode publisher worker is unavailable")

                try:
                    self._process.stdin.write(f"{str(bool(enabled)).lower()}\n")
                    self._process.stdin.flush()
                except (BrokenPipeError, OSError):
                    self._stop_process(self._process)
                    self._process = None
                    self._start_worker()
                    if self._process is None or self._process.stdin is None:
                        raise RuntimeError("speed mode publisher worker is unavailable")
                    self._process.stdin.write(f"{str(bool(enabled)).lower()}\n")
                    self._process.stdin.flush()

        def close(self) -> None:
            with self._lock:
                if self._closed:
                    return
                self._closed = True
                if self._process is not None:
                    self._stop_process(self._process)
                    self._process = None

    class MetadataListener(QtCore.QObject):
        metadata_received = QtCore.Signal(dict)

        def __init__(self, listen_address: str, port: int) -> None:
            super().__init__()
            self.listen_address = listen_address
            self.port = port
            self._stop_event = threading.Event()
            self._thread: threading.Thread | None = None
            self._socket: socket.socket | None = None

        def start(self) -> None:
            if self._thread is not None:
                return

            self._thread = threading.Thread(target=self._run, daemon=True)
            self._thread.start()

        def stop(self) -> None:
            self._stop_event.set()
            if self._socket is not None:
                try:
                    self._socket.close()
                except OSError:
                    pass
            if (
                self._thread is not None
                and self._thread is not threading.current_thread()
            ):
                self._thread.join(timeout=1.0)
                if not self._thread.is_alive():
                    self._thread = None

        def _run(self) -> None:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self._socket = sock
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind((self.listen_address, self.port))
            sock.settimeout(0.5)
            LOGGER.info(
                "Listening for sender metadata on %s:%s",
                self.listen_address,
                self.port,
            )

            while not self._stop_event.is_set():
                try:
                    payload, source = sock.recvfrom(65_535)
                except socket.timeout:
                    continue
                except OSError:
                    if self._stop_event.is_set():
                        break
                    raise

                try:
                    message = json.loads(payload.decode("utf-8"))
                except json.JSONDecodeError:
                    continue

                if not isinstance(message, dict):
                    continue

                message["_detected_sender_ip"] = source[0]
                self.metadata_received.emit(message)

            self._socket = None

    class StreamThread(QtCore.QThread):
        frame_ready = QtCore.Signal(object)
        state_changed = QtCore.Signal(str)
        stats_updated = QtCore.Signal(dict)
        error_detected = QtCore.Signal(str)

        def __init__(
            self,
            endpoint: CameraEndpoint,
            listen_config: dict[str, Any],
            low_latency_config: dict[str, Any],
        ) -> None:
            super().__init__()
            self.endpoint = endpoint
            self.listen_config = listen_config
            self.low_latency_config = low_latency_config
            self._running = True
            self.pipeline: Gst.Element | None = None
            self.appsink: Gst.Element | None = None
            self._frames = 0
            self._stats_window_started = time.monotonic()
            self._last_preview_emit = 0.0
            self._max_preview_fps = 30.0
            self._last_dimensions = (0, 0)
            self._pipeline_lock = threading.RLock()
            self._sample_handler_id: int | None = None

        def build_pipeline(self) -> str:
            interface = str(self.listen_config.get("interface", "0.0.0.0"))
            srt_latency_ms = int(self.low_latency_config.get("srt_latency_ms", 200))
            appsink_max_buffers = int(
                self.low_latency_config.get("appsink_max_buffers", 1))
            drop_old_frames = str(
                bool(self.low_latency_config.get("drop_old_frames", True))).lower()

            return (
                f"srtsrc uri={gst_quote(f'srt://{interface}:{self.endpoint.video_port}?mode=listener&latency={srt_latency_ms}')} ! "
                "tsdemux latency=1 ! h264parse ! "
                "avdec_h264 discard-corrupted-frames=true ! "
                "videoconvert ! video/x-raw,format=RGB ! "
                f"appsink name=preview_sink emit-signals=true max-buffers={appsink_max_buffers} drop={drop_old_frames} sync=false"
            )

        def stop(self) -> None:
            self._running = False
            with self._pipeline_lock:
                if self.appsink is not None:
                    try:
                        self.appsink.set_property("emit-signals", False)
                    except Exception:
                        pass
                if self.pipeline is not None:
                    self.pipeline.set_state(Gst.State.NULL)

        def run(self) -> None:
            pipeline_description = self.build_pipeline()
            LOGGER.debug("Receiver pipeline for %s: %s",
                         self.endpoint.key, pipeline_description)

            try:
                with self._pipeline_lock:
                    self.pipeline = Gst.parse_launch(pipeline_description)
                    self.appsink = self.pipeline.get_by_name("preview_sink")
                    if self.appsink is None:
                        self.error_detected.emit("Failed to create appsink.")
                        return

                    self._sample_handler_id = self.appsink.connect(
                        "new-sample", self._on_new_sample)
                    bus = self.pipeline.get_bus()

                self.state_changed.emit("connecting")
                with self._pipeline_lock:
                    if not self._running or self.pipeline is None:
                        return
                    state_result = self.pipeline.set_state(Gst.State.PLAYING)
                if state_result == Gst.StateChangeReturn.FAILURE:
                    self.error_detected.emit(
                        "Failed to set receiver pipeline to PLAYING.")
                    self.state_changed.emit("error")
                    return

                message_mask = (
                    Gst.MessageType.ERROR
                    | Gst.MessageType.EOS
                    | Gst.MessageType.WARNING
                    | Gst.MessageType.STATE_CHANGED
                )

                while self._running:
                    message = bus.timed_pop_filtered(
                        200 * Gst.MSECOND, message_mask)
                    if message is None:
                        self._emit_periodic_stats()
                        continue

                    if message.type == Gst.MessageType.ERROR:
                        err, debug = message.parse_error()
                        joined = f"{err}: {debug or ''}".strip()
                        self.error_detected.emit(joined)
                        self.state_changed.emit("error")
                        break
                    if message.type == Gst.MessageType.WARNING:
                        warn, debug = message.parse_warning()
                        LOGGER.warning("Stream warning for %s: %s %s",
                                       self.endpoint.key, warn, debug)
                    if message.type == Gst.MessageType.EOS:
                        self.state_changed.emit("ended")
                        break
                    if (
                        message.type == Gst.MessageType.STATE_CHANGED
                        and message.src == self.pipeline
                    ):
                        _old_state, new_state, _pending = message.parse_state_changed()
                        if new_state == Gst.State.PLAYING:
                            self.state_changed.emit("live")
            except Exception as exc:
                LOGGER.exception("Receiver pipeline failed for %s", self.endpoint.key)
                self.error_detected.emit(str(exc))
                self.state_changed.emit("error")
            finally:
                self._cleanup_pipeline()

        def _cleanup_pipeline(self) -> None:
            with self._pipeline_lock:
                if self.appsink is not None:
                    try:
                        self.appsink.set_property("emit-signals", False)
                    except Exception:
                        pass
                    if self._sample_handler_id is not None:
                        try:
                            self.appsink.disconnect(self._sample_handler_id)
                        except Exception:
                            pass
                        self._sample_handler_id = None

                if self.pipeline is not None:
                    self.pipeline.set_state(Gst.State.NULL)
                    self.pipeline.get_state(1 * Gst.SECOND)
                    self.pipeline = None
                self.appsink = None

        def _on_new_sample(self, sink: Gst.Element) -> Gst.FlowReturn:
            if not self._running:
                return Gst.FlowReturn.FLUSHING

            sample = sink.emit("pull-sample")
            if sample is None:
                return Gst.FlowReturn.ERROR

            caps = sample.get_caps()
            if caps is None or caps.get_size() == 0:
                return Gst.FlowReturn.ERROR
            structure = caps.get_structure(0)
            width = int(structure.get_value("width"))
            height = int(structure.get_value("height"))
            if width <= 0 or height <= 0:
                return Gst.FlowReturn.ERROR

            buffer = sample.get_buffer()
            if buffer is None:
                return Gst.FlowReturn.ERROR

            buffer_size = buffer.get_size()
            min_size = width * height * 3
            if buffer_size < min_size:
                LOGGER.warning(
                    "Dropping undersized RGB frame for %s: %s bytes for %sx%s",
                    self.endpoint.key,
                    buffer_size,
                    width,
                    height,
                )
                return Gst.FlowReturn.ERROR

            success, map_info = buffer.map(Gst.MapFlags.READ)
            if not success:
                return Gst.FlowReturn.ERROR

            try:
                bytes_per_line = buffer_size // height
                if bytes_per_line < width * 3:
                    return Gst.FlowReturn.ERROR
                image = QtGui.QImage(
                    map_info.data,
                    width,
                    height,
                    bytes_per_line,
                    QtGui.QImage.Format.Format_RGB888,
                ).copy()
            finally:
                buffer.unmap(map_info)

            now = time.monotonic()
            self._frames += 1
            self._last_dimensions = (width, height)

            if now - self._last_preview_emit >= 1.0 / self._max_preview_fps:
                self._last_preview_emit = now
                self.frame_ready.emit(image)

            return Gst.FlowReturn.OK

        def _emit_periodic_stats(self) -> None:
            now = time.monotonic()
            elapsed = now - self._stats_window_started
            if elapsed < 1.0:
                return

            fps = self._frames / max(elapsed, 0.001)
            width, height = self._last_dimensions
            self.stats_updated.emit(
                {
                    "preview_fps": round(fps, 1),
                    "width": width,
                    "height": height,
                }
            )
            self._frames = 0
            self._stats_window_started = now

    class VideoFrameLabel(QtWidgets.QLabel):
        clicked = QtCore.Signal()

        def __init__(self) -> None:
            super().__init__()
            self.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
            self.setSizePolicy(
                QtWidgets.QSizePolicy.Policy.Expanding,
                QtWidgets.QSizePolicy.Policy.Expanding,
            )
            self.setMinimumSize(180, 102)
            self.setStyleSheet(
                "background: #05070f; border-radius: 14px; border: 1px solid rgba(255,255,255,0.05);"
            )
            self._pixmap: Any | None = None
            self._rotation = 0
            self.setText("Waiting for video…")

        def mousePressEvent(self, event) -> None:
            self.clicked.emit()
            super().mousePressEvent(event)

        def resizeEvent(self, event) -> None:
            super().resizeEvent(event)
            self._refresh_pixmap()

        def set_placeholder(self, text: str) -> None:
            self._pixmap = None
            self.setPixmap(QtGui.QPixmap())
            self.setText(text)

        def set_frame(self, image: Any) -> None:
            self._pixmap = QtGui.QPixmap.fromImage(image)
            self.setText("")
            self._refresh_pixmap()

        def set_rotation(self, rotation: int) -> None:
            self._rotation = normalize_rotation(rotation)
            self._refresh_pixmap()

        def _refresh_pixmap(self) -> None:
            if self._pixmap is None or self._pixmap.isNull():
                return

            pixmap = self._pixmap
            if self._rotation:
                transform = QtGui.QTransform()
                transform.rotate(self._rotation)
                pixmap = pixmap.transformed(
                    transform,
                    QtCore.Qt.TransformationMode.SmoothTransformation,
                )

            scaled = pixmap.scaled(
                self.size(),
                QtCore.Qt.AspectRatioMode.KeepAspectRatio,
                QtCore.Qt.TransformationMode.SmoothTransformation,
            )
            self.setPixmap(scaled)

    class FullscreenMirrorWindow(QtWidgets.QWidget):
        def __init__(self, tile: "VideoTile") -> None:
            super().__init__()
            self.tile = tile
            self.setWindowTitle(tile.endpoint.camera_name)
            self.setWindowFlag(QtCore.Qt.WindowType.Window, True)
            self.setStyleSheet("background: #000;")
            self.preview = VideoFrameLabel()
            self.preview.setMinimumSize(320, 180)
            self.preview.set_rotation(tile.rotation)
            layout = QtWidgets.QVBoxLayout(self)
            layout.setContentsMargins(20, 20, 20, 20)
            layout.addWidget(self.preview, 1)
            if tile.last_frame is not None:
                self.preview.set_frame(tile.last_frame)
            self.tile.frame_available.connect(self.preview.set_frame)
            self.tile.rotation_changed.connect(self.preview.set_rotation)
            QtGui.QShortcut(QtGui.QKeySequence("Esc"),
                            self, activated=self.close)

        def closeEvent(self, event) -> None:
            try:
                self.tile.frame_available.disconnect(self.preview.set_frame)
            except Exception:
                pass
            try:
                self.tile.rotation_changed.disconnect(self.preview.set_rotation)
            except Exception:
                pass
            super().closeEvent(event)

    class VideoTile(QtWidgets.QFrame):
        tile_selected = QtCore.Signal(object)
        remove_requested = QtCore.Signal(object)
        fullscreen_requested = QtCore.Signal(object)
        screenshot_requested = QtCore.Signal(object)
        frame_available = QtCore.Signal(object)
        rotation_changed = QtCore.Signal(int)

        def __init__(
            self,
            endpoint: CameraEndpoint,
            listen_config: dict[str, Any],
            low_latency_config: dict[str, Any],
            initial_rotation: int = 0,
        ) -> None:
            super().__init__()
            self.setObjectName("VideoTile")
            self.setProperty("selected", False)
            self.setSizePolicy(
                QtWidgets.QSizePolicy.Policy.Expanding,
                QtWidgets.QSizePolicy.Policy.Expanding,
            )
            self.endpoint = endpoint
            self.listen_config = listen_config
            self.low_latency_config = low_latency_config
            self.stream_thread: StreamThread | None = None
            self.last_frame: Any | None = None
            self._preview_active = False
            self.preview_stats = {"preview_fps": 0.0, "width": 0, "height": 0}
            self.rotation = normalize_rotation(initial_rotation)

            root_layout = QtWidgets.QVBoxLayout(self)
            root_layout.setContentsMargins(14, 14, 14, 14)
            root_layout.setSpacing(12)

            header_layout = QtWidgets.QHBoxLayout()
            header_layout.setSpacing(10)
            title_box = QtWidgets.QVBoxLayout()
            title_box.setSpacing(2)

            self.title_label = QtWidgets.QLabel()
            self.title_label.setObjectName("VideoTitle")
            self.title_label.setWordWrap(True)
            self.subtitle_label = QtWidgets.QLabel()
            self.subtitle_label.setObjectName("VideoSubtitle")
            self.subtitle_label.setWordWrap(True)
            title_box.addWidget(self.title_label)
            title_box.addWidget(self.subtitle_label)

            self.status_chip = QtWidgets.QLabel()
            self.status_chip.setObjectName("Chip")
            self.status_chip.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
            self.status_chip.setMinimumWidth(72)

            self.screenshot_button = QtWidgets.QPushButton("Shot")
            self.screenshot_button.setToolTip("Save screenshot")
            self.screenshot_button.setFixedSize(48, 36)
            self.rotate_button = QtWidgets.QPushButton("Rot")
            self.rotate_button.setToolTip("Rotate preview")
            self.rotate_button.setFixedHeight(36)
            self.fullscreen_button = QtWidgets.QPushButton("⤢")
            self.fullscreen_button.setToolTip("Fullscreen")
            self.fullscreen_button.setFixedSize(36, 36)
            self.remove_button = QtWidgets.QPushButton("✕")
            self.remove_button.setToolTip("Remove stream")
            self.remove_button.setFixedSize(36, 36)

            header_layout.addLayout(title_box, 1)
            header_layout.addWidget(self.status_chip)
            header_layout.addWidget(self.screenshot_button)
            header_layout.addWidget(self.rotate_button)
            header_layout.addWidget(self.fullscreen_button)
            header_layout.addWidget(self.remove_button)
            root_layout.addLayout(header_layout)

            self.video_label = VideoFrameLabel()
            self.video_label.set_rotation(self.rotation)
            root_layout.addWidget(self.video_label, 1)

            footer_layout = QtWidgets.QVBoxLayout()
            footer_layout.setSpacing(4)
            self.profile_label = QtWidgets.QLabel()
            self.profile_label.setObjectName("HintLabel")
            self.profile_label.setWordWrap(True)
            self.source_label = QtWidgets.QLabel()
            self.source_label.setObjectName("HintLabel")
            self.source_label.setWordWrap(True)
            self.stats_label = QtWidgets.QLabel()
            self.stats_label.setObjectName("HintLabel")
            self.stats_label.setWordWrap(True)
            footer_layout.addWidget(self.profile_label)
            footer_layout.addWidget(self.source_label)
            footer_layout.addWidget(self.stats_label)
            root_layout.addLayout(footer_layout)

            self.video_label.clicked.connect(
                lambda: self.tile_selected.emit(self))
            self.screenshot_button.clicked.connect(
                lambda: self.screenshot_requested.emit(self))
            self.rotate_button.clicked.connect(
                lambda: self.tile_selected.emit(self))
            self.rotate_button.clicked.connect(self.rotate_clockwise)
            self.fullscreen_button.clicked.connect(
                lambda: self.fullscreen_requested.emit(self))
            self.remove_button.clicked.connect(
                lambda: self.remove_requested.emit(self))
            self._refresh_text()
            self._set_status("offline")

        @property
        def key(self) -> str:
            return self.endpoint.key

        def mousePressEvent(self, event) -> None:
            self.tile_selected.emit(self)
            super().mousePressEvent(event)

        def set_selected(self, selected: bool) -> None:
            self.setProperty("selected", selected)
            self.style().unpolish(self)
            self.style().polish(self)
            self.update()

        def update_endpoint(self, endpoint: CameraEndpoint) -> None:
            self.endpoint = endpoint
            self._refresh_text()

        def set_rotation(self, rotation: int, *, emit_signal: bool = True) -> None:
            normalized = normalize_rotation(rotation)
            if self.rotation == normalized:
                return

            self.rotation = normalized
            self.video_label.set_rotation(normalized)
            self._refresh_text()
            if emit_signal:
                self.rotation_changed.emit(normalized)

        def rotate_clockwise(self) -> None:
            self.set_rotation(self.rotation + 90)

        def start_preview(self) -> None:
            self.stop_preview()
            self._preview_active = True
            self.video_label.set_placeholder("Connecting…")
            self.stream_thread = StreamThread(
                endpoint=self.endpoint,
                listen_config=self.listen_config,
                low_latency_config=self.low_latency_config,
            )
            self.stream_thread.frame_ready.connect(self._on_frame_ready)
            self.stream_thread.state_changed.connect(self._set_status)
            self.stream_thread.stats_updated.connect(self._update_stats)
            self.stream_thread.error_detected.connect(self._handle_error)
            self.stream_thread.start()

        def stop_preview(self) -> None:
            if self.stream_thread is None:
                return

            self._preview_active = False
            thread = self.stream_thread
            thread.stop()
            if not thread.wait(5000):
                LOGGER.warning(
                    "Waiting for receiver thread to stop for %s.",
                    self.endpoint.key,
                )
                thread.wait()

            self._disconnect_stream_thread(thread)
            self.stream_thread = None

        def _disconnect_stream_thread(self, thread: StreamThread) -> None:
            connections = (
                (thread.frame_ready, self._on_frame_ready),
                (thread.state_changed, self._set_status),
                (thread.stats_updated, self._update_stats),
                (thread.error_detected, self._handle_error),
            )
            for signal, slot in connections:
                try:
                    signal.disconnect(slot)
                except Exception:
                    pass

        def restart_preview(
            self,
            listen_config: dict[str, Any] | None = None,
            low_latency_config: dict[str, Any] | None = None,
        ) -> None:
            if listen_config is not None:
                self.listen_config = listen_config
            if low_latency_config is not None:
                self.low_latency_config = low_latency_config
            self.start_preview()

        def apply_local_profile(self, profile_update: dict[str, Any]) -> None:
            self.endpoint.profile = merge_profile(
                self.endpoint.profile, profile_update)
            self._refresh_text()

        def mark_offline(self) -> None:
            if self.endpoint.status == "error":
                self._set_status("error")
                return
            self.endpoint.status = "offline"
            self.endpoint.online = False
            self._set_status("offline")

        def _on_frame_ready(self, image: Any) -> None:
            if not self._preview_active:
                return
            self.last_frame = image
            self.video_label.set_frame(image)
            self.frame_available.emit(image)

        def _handle_error(self, message: str) -> None:
            if not self._preview_active:
                return
            self.endpoint.last_error = message
            self.endpoint.status = "error"
            self._set_status("error")
            self.video_label.set_placeholder(f"Stream error\n{message}")

        def _update_stats(self, stats: dict[str, Any]) -> None:
            if not self._preview_active:
                return
            self.preview_stats = stats
            self._refresh_text()

        def _refresh_text(self) -> None:
            self.title_label.setText(self.endpoint.camera_name)
            self.subtitle_label.setText(
                f"{self.endpoint.sender_name}  ·  {self.endpoint.sender_ip}:{self.endpoint.video_port}"
            )
            profile = self.endpoint.profile
            self.profile_label.setText(
                f"Profile: {profile['width']}×{profile['height']}  ·  {profile['fps']} FPS  ·  {profile['bitrate']} kbps"
            )
            self.source_label.setText(
                f"Sender ID: {self.endpoint.sender_id}  ·  Camera ID: {self.endpoint.camera_id}  ·  Control port: {self.endpoint.control_port}  ·  Rotation: {self.rotation} deg"
            )
            if self.endpoint.last_error:
                self.stats_label.setText(
                    f"Status: {self.endpoint.status}  ·  {self.endpoint.last_error}")
            else:
                self.stats_label.setText(
                    f"Preview FPS: {self.preview_stats.get('preview_fps', 0.0)}  ·  Decoded: {self.preview_stats.get('width', 0)}×{self.preview_stats.get('height', 0)}"
                )

        def _set_status(self, status: str) -> None:
            self.endpoint.status = status
            colors = {
                "live": "#34d399",
                "connecting": "#fbbf24",
                "starting": "#fbbf24",
                "offline": "#94a3b8",
                "error": "#fb7185",
                "ended": "#f59e0b",
            }
            color = colors.get(status, "#94a3b8")
            self.status_chip.setText(status.upper())
            self.status_chip.setStyleSheet(
                f"border-radius: 12px; padding: 4px 10px; background: {color}22; color: {color}; font-weight: 700;"
            )
            self._refresh_text()

    class SettingsDialog(QtWidgets.QDialog):
        def __init__(self, config: dict[str, Any], parent: Any | None = None) -> None:
            super().__init__(parent)
            self.setWindowTitle("Receiver Settings")
            self.setModal(True)
            self._config = config

            low_latency = config.setdefault("low_latency", {})
            listen = config.setdefault("listen", {})

            layout = QtWidgets.QVBoxLayout(self)
            form = QtWidgets.QFormLayout()

            self.latency_spin = QtWidgets.QSpinBox()
            self.latency_spin.setRange(0, 2000)
            self.latency_spin.setValue(
                int(low_latency.get("srt_latency_ms", 200)))

            self.appsink_spin = QtWidgets.QSpinBox()
            self.appsink_spin.setRange(1, 8)
            self.appsink_spin.setValue(
                int(low_latency.get("appsink_max_buffers", 1)))

            self.udp_buffer_spin = QtWidgets.QSpinBox()
            self.udp_buffer_spin.setRange(65_536, 16_777_216)
            self.udp_buffer_spin.setSingleStep(65_536)
            self.udp_buffer_spin.setValue(
                int(listen.get("udp_buffer_size", 1_048_576)))

            self.mtu_spin = QtWidgets.QSpinBox()
            self.mtu_spin.setRange(576, 9000)
            self.mtu_spin.setValue(int(listen.get("mtu", 1200)))

            form.addRow("SRT latency (ms)", self.latency_spin)
            form.addRow("AppSink max buffers", self.appsink_spin)
            form.addRow("UDP receive buffer", self.udp_buffer_spin)
            form.addRow("Expected MTU", self.mtu_spin)
            layout.addLayout(form)

            hint = QtWidgets.QLabel(
                "These values are tuned for the fastest practical preview. Saving restarts active tiles."
            )
            hint.setWordWrap(True)
            hint.setObjectName("HintLabel")
            layout.addWidget(hint)

            buttons = QtWidgets.QDialogButtonBox(
                QtWidgets.QDialogButtonBox.StandardButton.Save
                | QtWidgets.QDialogButtonBox.StandardButton.Cancel
            )
            buttons.accepted.connect(self.accept)
            buttons.rejected.connect(self.reject)
            layout.addWidget(buttons)

        def apply_to_config(self) -> None:
            self._config.setdefault("low_latency", {})[
                "srt_latency_ms"] = self.latency_spin.value()
            self._config.setdefault("low_latency", {})[
                "appsink_max_buffers"] = self.appsink_spin.value()
            self._config.setdefault("listen", {})[
                "udp_buffer_size"] = self.udp_buffer_spin.value()
            self._config.setdefault("listen", {})[
                "mtu"] = self.mtu_spin.value()

    class ReceiverMainWindow(QtWidgets.QMainWindow):
        def __init__(self, config_path: Path, config: dict[str, Any]) -> None:
            super().__init__()
            self.config_path = config_path
            self.config = config
            self.camera_catalog = build_camera_catalog(config)
            self.tiles: dict[str, VideoTile] = {}
            self.fullscreen_windows: dict[str, FullscreenMirrorWindow] = {}
            self.selected_tile: VideoTile | None = None
            self.speed_mode_publisher: SpeedModePublisher | None = None
            self.speed_mode_enabled = False

            self.config.setdefault("low_latency", {}).pop("mode_name", None)

            self.setWindowTitle("Extreme Low Latency Receiver")
            self.setMinimumSize(480, 360)
            self.setStyleSheet(build_receiver_theme(self.theme_accent()))
            self._grid_min_tile_width = max(
                220,
                int(self.config.get("ui", {}).get("tile_min_width", 320)),
            )

            self._build_ui()
            self._refresh_camera_sets()
            self.refresh_camera_list()
            self.statusBar().showMessage("Ready.")

            listen = self.listen_config()
            self.metadata_listener = MetadataListener(
                listen_address=str(listen.get("interface", "0.0.0.0")),
                port=int(listen.get("metadata_port", 5600)),
            )
            self.metadata_listener.metadata_received.connect(
                self._handle_metadata)
            self.metadata_listener.start()

            self.offline_timer = QtCore.QTimer(self)
            self.offline_timer.timeout.connect(self._refresh_online_state)
            self.offline_timer.start(1000)

            QtGui.QShortcut(QtGui.QKeySequence("F11"), self,
                            activated=self.toggle_wall_fullscreen)
            QtGui.QShortcut(QtGui.QKeySequence("Ctrl+W"), self,
                            activated=self.clear_all_tiles)
            QtGui.QShortcut(QtGui.QKeySequence("Ctrl+B"), self,
                            activated=self.toggle_sidebar)

            if self.config.get("ui", {}).get("start_fullscreen", False):
                self.showFullScreen()
            else:
                self._apply_initial_window_size()

            QtCore.QTimer.singleShot(0, self._sync_responsive_layout)
            QtCore.QTimer.singleShot(500, self._init_speed_mode_publisher)
            QtCore.QTimer.singleShot(250, self._auto_add_first_camera)

        def listen_config(self) -> dict[str, Any]:
            return self.config.setdefault("listen", {})

        def low_latency_config(self) -> dict[str, Any]:
            return self.config.setdefault("low_latency", {})

        def theme_accent(self) -> str:
            return str(self.config.get("ui", {}).get("theme_accent", "#37C8FF"))

        def speed_mode_topic(self) -> str:
            return normalize_ros_topic_name(
                self.config.get("ui", {}).get("speed_mode_topic", "/speed_mode")
            )

        def speed_mode_python(self) -> str | None:
            configured = self.config.get("ui", {}).get("speed_mode_python")
            return str(configured) if configured else None

        def _init_speed_mode_publisher(self) -> None:
            if self.speed_mode_publisher is not None:
                return

            topic = self.speed_mode_topic()
            self.max_speed_button.setEnabled(False)
            self.max_speed_button.setToolTip(f"Starting ROS2 publisher for {topic}")

            try:
                self.speed_mode_publisher = SpeedModePublisher(
                    topic,
                    self.speed_mode_python(),
                )
                self.speed_mode_publisher.publish(False)
            except Exception as exc:
                self.speed_mode_publisher = None
                self.max_speed_button.setEnabled(False)
                self.max_speed_button.setToolTip(
                    f"ROS2 publisher unavailable: {exc}"
                )
                LOGGER.exception("Failed to initialize speed mode publisher")
                return

            self.max_speed_button.setEnabled(True)
            self.max_speed_button.setToolTip(f"Publish Bool to {topic}")
            self.statusBar().showMessage(
                f"Publishing max speed state on {topic} (default false).",
                3000,
            )

        def _handle_speed_mode_toggled(self, enabled: bool) -> None:
            if self.speed_mode_publisher is None:
                self.max_speed_button.blockSignals(True)
                self.max_speed_button.setChecked(False)
                self.max_speed_button.blockSignals(False)
                self.statusBar().showMessage(
                    "Speed mode publisher is unavailable.",
                    4000,
                )
                return

            try:
                self.speed_mode_publisher.publish(enabled)
            except Exception as exc:
                self.max_speed_button.blockSignals(True)
                self.max_speed_button.setChecked(self.speed_mode_enabled)
                self.max_speed_button.blockSignals(False)
                self.statusBar().showMessage(
                    f"Failed to publish speed mode: {exc}",
                    5000,
                )
                LOGGER.exception("Failed to publish speed mode")
                return

            self.speed_mode_enabled = bool(enabled)
            state_text = "ON" if enabled else "OFF"
            value_text = str(enabled).lower()
            self.statusBar().showMessage(
                f"Max Speed {state_text}; published {value_text} to {self.speed_mode_topic()}.",
                3000,
            )

        def _available_screen_geometry(self) -> Any | None:
            screen = self.screen() or QtGui.QGuiApplication.primaryScreen()
            if screen is None:
                return None
            return screen.availableGeometry()

        def _apply_initial_window_size(self) -> None:
            ui = self.config.get("ui", {})
            default_width = int(ui.get("default_width", 1600))
            default_height = int(ui.get("default_height", 900))
            geometry = self._available_screen_geometry()
            if geometry is None:
                self.resize(default_width, default_height)
                return

            width = min(default_width, max(480, geometry.width() - 48))
            height = min(default_height, max(360, geometry.height() - 48))
            self.resize(width, height)

        def _stack_layout_breakpoint(self) -> int:
            return max(
                900,
                int(self.config.get("ui", {}).get("stack_breakpoint", 1180)),
            )

        def _sidebar_target_width(self) -> int:
            return max(
                300,
                int(self.config.get("ui", {}).get("sidebar_width", 360)),
            )

        def _sync_responsive_layout(self) -> None:
            if not hasattr(self, "root_layout"):
                return

            central = self.centralWidget()
            available_width = central.width() if central is not None else self.width()
            if available_width <= 0:
                available_width = self.width()

            stacked = available_width < self._stack_layout_breakpoint()
            margin = 12 if stacked else 18
            spacing = 12 if stacked else 18
            direction = (
                QtWidgets.QBoxLayout.Direction.TopToBottom
                if stacked
                else QtWidgets.QBoxLayout.Direction.LeftToRight
            )

            self.root_layout.setDirection(direction)
            self.root_layout.setContentsMargins(margin, margin, margin, margin)
            self.root_layout.setSpacing(spacing)

            if stacked:
                sidebar_max_height = max(240, min(520, self.height() // 2))
                self.sidebar_scroll.setMinimumWidth(0)
                self.sidebar_scroll.setMaximumWidth(16_777_215)
                self.sidebar_scroll.setMaximumHeight(sidebar_max_height)
                self.sidebar_scroll.setSizePolicy(
                    QtWidgets.QSizePolicy.Policy.Expanding,
                    QtWidgets.QSizePolicy.Policy.Preferred,
                )
                self.left_panel.setMaximumWidth(16_777_215)
            else:
                sidebar_width = min(
                    self._sidebar_target_width(),
                    max(300, available_width // 2),
                )
                self.sidebar_scroll.setMinimumWidth(min(sidebar_width, 320))
                self.sidebar_scroll.setMaximumWidth(sidebar_width)
                self.sidebar_scroll.setMaximumHeight(16_777_215)
                self.sidebar_scroll.setSizePolicy(
                    QtWidgets.QSizePolicy.Policy.Preferred,
                    QtWidgets.QSizePolicy.Policy.Expanding,
                )
                self.left_panel.setMaximumWidth(sidebar_width)

        def resizeEvent(self, event: QtGui.QResizeEvent) -> None:
            super().resizeEvent(event)
            self._sync_responsive_layout()
            if self.tiles:
                self._rebuild_grid()

        def _build_ui(self) -> None:
            central = QtWidgets.QWidget()
            self.setCentralWidget(central)
            self.root_layout = QtWidgets.QBoxLayout(
                QtWidgets.QBoxLayout.Direction.LeftToRight,
                central,
            )
            self.root_layout.setContentsMargins(18, 18, 18, 18)
            self.root_layout.setSpacing(18)

            self.sidebar_scroll = QtWidgets.QScrollArea()
            self.sidebar_scroll.setWidgetResizable(True)
            self.sidebar_scroll.setFrameShape(QtWidgets.QFrame.Shape.NoFrame)
            self.sidebar_scroll.setHorizontalScrollBarPolicy(
                QtCore.Qt.ScrollBarPolicy.ScrollBarAlwaysOff
            )

            self.left_panel = QtWidgets.QWidget()
            self.left_panel.setSizePolicy(
                QtWidgets.QSizePolicy.Policy.Preferred,
                QtWidgets.QSizePolicy.Policy.Preferred,
            )
            left_layout = QtWidgets.QVBoxLayout(self.left_panel)
            left_layout.setContentsMargins(0, 0, 0, 0)
            left_layout.setSpacing(16)
            self.sidebar_scroll.setWidget(self.left_panel)
            self.root_layout.addWidget(self.sidebar_scroll, 0)

            hero_card = QtWidgets.QFrame()
            hero_card.setObjectName("GlassCard")
            hero_layout = QtWidgets.QVBoxLayout(hero_card)
            hero_layout.setContentsMargins(16, 16, 16, 16)
            hero_layout.setSpacing(10)
            hero_title = QtWidgets.QLabel("Receiver")
            hero_title.setObjectName("HeroTitle")
            hero_title.setWordWrap(True)

            hero_buttons = QtWidgets.QHBoxLayout()
            self.reload_button = QtWidgets.QPushButton("Reload YAML")
            self.settings_button = QtWidgets.QPushButton("Settings")
            hero_buttons.addWidget(self.reload_button)
            hero_buttons.addWidget(self.settings_button)

            hero_layout.addWidget(hero_title)
            hero_layout.addLayout(hero_buttons)
            left_layout.addWidget(hero_card)

            manager_card = QtWidgets.QFrame()
            manager_card.setObjectName("GlassCard")
            manager_layout = QtWidgets.QVBoxLayout(manager_card)
            manager_layout.setContentsMargins(16, 16, 16, 16)
            manager_layout.setSpacing(10)
            manager_title = QtWidgets.QLabel("Tile Manager")
            manager_title.setObjectName("VideoTitle")
            self.camera_set_combo = QtWidgets.QComboBox()
            self.camera_list = QtWidgets.QListWidget()
            self.camera_list.setSelectionMode(
                QtWidgets.QAbstractItemView.SelectionMode.SingleSelection)
            self.available_summary = QtWidgets.QLabel()
            self.available_summary.setObjectName("HintLabel")
            self.available_summary.setWordWrap(True)
            add_buttons = QtWidgets.QHBoxLayout()
            self.add_stream_button = QtWidgets.QPushButton("Add Stream")
            self.add_stream_button.setObjectName("AccentButton")
            self.remove_selected_button = QtWidgets.QPushButton(
                "Remove Selected")
            add_buttons.addWidget(self.add_stream_button)
            add_buttons.addWidget(self.remove_selected_button)

            manager_layout.addWidget(manager_title)
            manager_layout.addWidget(self.camera_set_combo)
            manager_layout.addWidget(self.camera_list, 1)
            manager_layout.addWidget(self.available_summary)
            manager_layout.addLayout(add_buttons)
            left_layout.addWidget(manager_card, 1)

            control_card = QtWidgets.QFrame()
            control_card.setObjectName("GlassCard")
            control_layout = QtWidgets.QVBoxLayout(control_card)
            control_layout.setContentsMargins(16, 16, 16, 16)
            control_layout.setSpacing(12)
            control_title = QtWidgets.QLabel("Selected Stream Controls")
            control_title.setObjectName("VideoTitle")
            control_layout.addWidget(control_title)

            info_group = QtWidgets.QGridLayout()
            info_group.setHorizontalSpacing(10)
            info_group.setVerticalSpacing(2)
            self.selected_camera_value = QtWidgets.QLabel("No stream selected")
            self.selected_camera_value.setObjectName("MetricValue")
            self.selected_camera_value.setWordWrap(True)
            self.selected_source_value = QtWidgets.QLabel("—")
            self.selected_source_value.setObjectName("HintLabel")
            self.selected_source_value.setWordWrap(True)
            self.selected_key_value = QtWidgets.QLabel("Stable key: —")
            self.selected_key_value.setObjectName("HintLabel")
            self.selected_key_value.setWordWrap(True)
            self.selected_rotation_value = QtWidgets.QLabel("Rotation: -")
            self.selected_rotation_value.setObjectName("HintLabel")
            self.selected_rotation_value.setWordWrap(True)
            info_group.addWidget(self.selected_camera_value, 0, 0, 1, 2)
            info_group.addWidget(self.selected_source_value, 1, 0, 1, 2)
            info_group.addWidget(self.selected_key_value, 2, 0, 1, 2)
            info_group.addWidget(self.selected_rotation_value, 3, 0, 1, 2)
            control_layout.addLayout(info_group)

            form = QtWidgets.QFormLayout()
            self.bitrate_spin = QtWidgets.QSpinBox()
            self.bitrate_spin.setRange(250, 100_000)
            self.bitrate_spin.setSuffix(" kbps")
            self.fps_spin = QtWidgets.QSpinBox()
            self.fps_spin.setRange(1, 240)
            self.fps_spin.setSuffix(" fps")
            self.width_spin = QtWidgets.QSpinBox()
            self.width_spin.setRange(320, 7680)
            self.height_spin = QtWidgets.QSpinBox()
            self.height_spin.setRange(180, 4320)
            form.addRow("Bitrate", self.bitrate_spin)
            form.addRow("FPS", self.fps_spin)
            form.addRow("Width", self.width_spin)
            form.addRow("Height", self.height_spin)
            control_layout.addLayout(form)

            action_row = QtWidgets.QHBoxLayout()
            self.apply_selected_button = QtWidgets.QPushButton(
                "Apply to Selected")
            self.apply_selected_button.setObjectName("AccentButton")
            self.apply_all_button = QtWidgets.QPushButton(
                "Apply to All Active")
            action_row.addWidget(self.apply_selected_button)
            action_row.addWidget(self.apply_all_button)
            control_layout.addLayout(action_row)

            rotation_row = QtWidgets.QHBoxLayout()
            self.rotate_selected_button = QtWidgets.QPushButton("Rotate Selected")
            self.reset_rotation_button = QtWidgets.QPushButton("Reset Rotation")
            rotation_row.addWidget(self.rotate_selected_button)
            rotation_row.addWidget(self.reset_rotation_button)
            control_layout.addLayout(rotation_row)

            screenshot_row = QtWidgets.QHBoxLayout()
            self.screenshot_selected_button = QtWidgets.QPushButton(
                "Save Screenshot")
            screenshot_row.addWidget(self.screenshot_selected_button)
            control_layout.addLayout(screenshot_row)
            left_layout.addWidget(control_card)

            wall_actions = QtWidgets.QFrame()
            wall_actions.setObjectName("GlassCard")
            wall_layout = QtWidgets.QVBoxLayout(wall_actions)
            wall_layout.setContentsMargins(16, 16, 16, 16)
            wall_layout.setSpacing(10)
            wall_title = QtWidgets.QLabel("Wall Actions")
            wall_title.setObjectName("VideoTitle")
            self.wall_summary = QtWidgets.QLabel("0 active tiles")
            self.wall_summary.setObjectName("HintLabel")
            wall_buttons = QtWidgets.QHBoxLayout()
            self.wall_fullscreen_button = QtWidgets.QPushButton(
                "Fullscreen Wall")
            self.clear_all_button = QtWidgets.QPushButton("Clear All")
            wall_buttons.addWidget(self.wall_fullscreen_button)
            wall_buttons.addWidget(self.clear_all_button)
            wall_layout.addWidget(wall_title)
            wall_layout.addWidget(self.wall_summary)
            wall_layout.addLayout(wall_buttons)
            left_layout.addWidget(wall_actions)
            left_layout.addStretch(1)

            right_panel = QtWidgets.QWidget()
            right_panel.setSizePolicy(
                QtWidgets.QSizePolicy.Policy.Expanding,
                QtWidgets.QSizePolicy.Policy.Expanding,
            )
            right_layout = QtWidgets.QVBoxLayout(right_panel)
            right_layout.setContentsMargins(0, 0, 0, 0)
            right_layout.setSpacing(0)
            self.root_layout.addWidget(right_panel, 1)
            self.root_layout.setStretch(1, 1)

            # Interactive Header Row for the Right Panel
            self.right_header = QtWidgets.QWidget()
            right_header_layout = QtWidgets.QHBoxLayout(self.right_header)
            right_header_layout.setContentsMargins(12, 12, 12, 4)
            right_header_layout.setSpacing(10)

            self.toggle_sidebar_button = QtWidgets.QPushButton("◂ Hide Sidebar")
            self.toggle_sidebar_button.setObjectName("AccentButton")
            self.toggle_sidebar_button.setFixedWidth(140)
            self.max_speed_button = QtWidgets.QPushButton("Max Speed")
            self.max_speed_button.setObjectName("ToggleButton")
            self.max_speed_button.setCheckable(True)
            self.max_speed_button.setFixedWidth(110)
            self.max_speed_button.setEnabled(False)
            self.max_speed_button.setToolTip("Starting speed mode publisher")
            right_header_layout.addWidget(self.toggle_sidebar_button)
            right_header_layout.addWidget(self.max_speed_button)
            right_header_layout.addStretch(1)
            right_layout.addWidget(self.right_header)

            self.wall_scroll = QtWidgets.QScrollArea()
            self.wall_scroll.setWidgetResizable(True)
            self.wall_scroll.setFrameShape(QtWidgets.QFrame.Shape.NoFrame)
            self.wall_root = QtWidgets.QWidget()
            self.wall_root_layout = QtWidgets.QVBoxLayout(self.wall_root)
            self.wall_root_layout.setContentsMargins(0, 0, 0, 0)
            self.wall_root_layout.setSpacing(12)
            self.empty_state = QtWidgets.QLabel(
                "Add a camera from the tile manager to start the low-latency wall.\nThe layout expands from one tile to side-by-side and then to 2×2 automatically."
            )
            self.empty_state.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
            self.empty_state.setObjectName("HintLabel")
            self.empty_state.setWordWrap(True)
            self.empty_state.setMinimumHeight(160)

            self.grid_widget = QtWidgets.QWidget()
            self.grid_layout = QtWidgets.QGridLayout(self.grid_widget)
            self.grid_layout.setContentsMargins(0, 0, 0, 0)
            self.grid_layout.setHorizontalSpacing(12)
            self.grid_layout.setVerticalSpacing(12)

            self.wall_root_layout.addWidget(self.empty_state)
            self.wall_root_layout.addWidget(self.grid_widget)
            self.wall_scroll.setWidget(self.wall_root)
            right_layout.addWidget(self.wall_scroll)

            self.reload_button.clicked.connect(self.reload_config_from_disk)
            self.settings_button.clicked.connect(self.open_settings_dialog)
            self.camera_set_combo.currentIndexChanged.connect(
                self.refresh_camera_list)
            self.camera_list.itemDoubleClicked.connect(
                lambda _item: self.add_selected_camera())
            self.add_stream_button.clicked.connect(self.add_selected_camera)
            self.remove_selected_button.clicked.connect(
                self.remove_current_tile)
            self.apply_selected_button.clicked.connect(
                self.apply_profile_to_selected)
            self.apply_all_button.clicked.connect(
                self.apply_profile_to_all_tiles)
            self.rotate_selected_button.clicked.connect(self.rotate_selected_tile)
            self.reset_rotation_button.clicked.connect(
                self.reset_selected_tile_rotation)
            self.screenshot_selected_button.clicked.connect(
                self.capture_selected_screenshot)
            self.wall_fullscreen_button.clicked.connect(
                self.toggle_wall_fullscreen)
            self.clear_all_button.clicked.connect(self.clear_all_tiles)
            self.toggle_sidebar_button.clicked.connect(self.toggle_sidebar)
            self.max_speed_button.toggled.connect(self._handle_speed_mode_toggled)

        def feed_rotations(self) -> dict[str, int]:
            ui = self.config.setdefault("ui", {})
            rotations = ui.get("feed_rotations")
            if not isinstance(rotations, dict):
                rotations = {}
                ui["feed_rotations"] = rotations
            return rotations

        def rotation_for_key(self, key: str) -> int:
            return normalize_rotation(self.feed_rotations().get(key, 0))

        def _refresh_camera_sets(self) -> None:
            current = self.camera_set_combo.currentText()
            self.camera_set_combo.blockSignals(True)
            self.camera_set_combo.clear()
            self.camera_set_combo.addItem("All Cameras")
            for entry in self.config.get("camera_sets", []):
                if isinstance(entry, dict) and entry.get("name"):
                    self.camera_set_combo.addItem(str(entry["name"]))
            index = max(0, self.camera_set_combo.findText(current))
            self.camera_set_combo.setCurrentIndex(index)
            self.camera_set_combo.blockSignals(False)

        def _allowed_camera_keys(self) -> set[str]:
            selected_set = self.camera_set_combo.currentText()
            if not selected_set or selected_set == "All Cameras":
                return set(self.camera_catalog.keys())

            for entry in self.config.get("camera_sets", []):
                if isinstance(entry, dict) and str(entry.get("name")) == selected_set:
                    return {str(item) for item in entry.get("cameras", [])}
            return set(self.camera_catalog.keys())

        def refresh_camera_list(self) -> None:
            selected_key = None
            current_item = self.camera_list.currentItem()
            if current_item is not None:
                selected_key = current_item.data(
                    QtCore.Qt.ItemDataRole.UserRole)

            self.camera_list.clear()
            allowed = self._allowed_camera_keys()
            count = 0
            for key in sorted(
                allowed,
                key=lambda item: (
                    self.camera_catalog[item].sender_name.lower(),
                    self.camera_catalog[item].camera_name.lower(),
                ),
            ):
                endpoint = self.camera_catalog.get(key)
                if endpoint is None:
                    continue
                count += 1
                icon = "🟢" if endpoint.online else "⚫"
                active = "  [LIVE]" if key in self.tiles else ""
                item = QtWidgets.QListWidgetItem(
                    f"{icon}  {endpoint.camera_name} · {endpoint.sender_name} · {endpoint.sender_ip}:{endpoint.video_port}{active}"
                )
                item.setToolTip(
                    f"Stable key: {endpoint.key}\nSender ID: {endpoint.sender_id}\nCamera ID: {endpoint.camera_id}\nDisplay name: {endpoint.camera_name}\nSender: {endpoint.sender_name}\nSource IP: {endpoint.sender_ip}\nVideo port: {endpoint.video_port}\nControl port: {endpoint.control_port}"
                )
                item.setData(QtCore.Qt.ItemDataRole.UserRole, key)
                self.camera_list.addItem(item)
                if key == selected_key:
                    self.camera_list.setCurrentItem(item)

            self.available_summary.setText(
                f"{count} camera profiles loaded  ·  {len(self.tiles)} active tile(s)"
            )
            self.wall_summary.setText(f"{len(self.tiles)} active tile(s)")

        def _auto_add_first_camera(self) -> None:
            if not self.config.get("ui", {}).get("auto_add_first_camera", False):
                return
            if self.tiles or self.camera_list.count() == 0:
                return
            self.camera_list.setCurrentRow(0)
            self.add_selected_camera()

        def _send_control_request(
            self,
            endpoint: CameraEndpoint,
            request: dict[str, Any],
        ) -> dict[str, Any]:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                sock.settimeout(2.0)
                sock.sendto(
                    json.dumps(request, separators=(",", ":")).encode("utf-8"),
                    (endpoint.sender_ip, endpoint.control_port),
                )
                payload, _source = sock.recvfrom(65_535)

            response = json.loads(payload.decode("utf-8"))
            if not isinstance(response, dict):
                raise RuntimeError("Invalid sender response")
            if not bool(response.get("ok", False)):
                raise RuntimeError(
                    str(response.get("message", "sender rejected request"))
                )
            return response

        def _request_stream_state(
            self,
            endpoint: CameraEndpoint,
            should_run: bool,
            *,
            quiet: bool = False,
        ) -> bool:
            action = "start_stream" if should_run else "stop_stream"
            try:
                response = self._send_control_request(
                    endpoint,
                    {
                        "action": action,
                        "camera_id": endpoint.camera_id,
                    },
                )
            except Exception as exc:
                if not quiet:
                    self.statusBar().showMessage(
                        f"Stream {'start' if should_run else 'stop'} failed for {endpoint.camera_name}: {exc}",
                        5000,
                    )
                return False

            endpoint.last_error = ""
            endpoint.status = "starting" if should_run else "idle"
            if not quiet:
                self.statusBar().showMessage(
                    str(response.get("message", "request applied")),
                    2500,
                )
            return True

        def add_selected_camera(self) -> None:
            item = self.camera_list.currentItem()
            if item is None:
                self.statusBar().showMessage("Select a camera profile first.", 3000)
                return
            key = str(item.data(QtCore.Qt.ItemDataRole.UserRole))
            self.add_camera_by_key(key)

        def add_camera_by_key(self, key: str) -> None:
            if key in self.tiles:
                self.select_tile(self.tiles[key])
                return

            endpoint = self.camera_catalog.get(key)
            if endpoint is None:
                self.statusBar().showMessage(
                    f"Unknown camera key: {key}", 3000)
                return

            if not self._request_stream_state(endpoint, True):
                return

            tile = VideoTile(endpoint, self.listen_config(),
                             self.low_latency_config(),
                             initial_rotation=self.rotation_for_key(key))
            tile.tile_selected.connect(self.select_tile)
            tile.remove_requested.connect(self.remove_tile)
            tile.fullscreen_requested.connect(self.open_tile_fullscreen)
            tile.screenshot_requested.connect(self.capture_tile_screenshot)
            tile.rotation_changed.connect(
                lambda rotation, key=key: self._persist_tile_rotation(key, rotation))
            self.tiles[key] = tile
            tile.start_preview()
            self._rebuild_grid()
            self.select_tile(tile)
            self.refresh_camera_list()

        def _rebuild_grid(self) -> None:
            while self.grid_layout.count():
                item = self.grid_layout.takeAt(0)
                widget = item.widget()
                if widget is not None:
                    widget.setParent(None)

            tile_list = list(self.tiles.values())
            has_tiles = bool(tile_list)
            self.empty_state.setVisible(not has_tiles)

            if not has_tiles:
                return

            columns = self._calculate_grid_columns(len(tile_list))
            for index, tile in enumerate(tile_list):
                row = index // columns
                column = index % columns
                self.grid_layout.addWidget(tile, row, column)

            for row in range(self.grid_layout.rowCount()):
                self.grid_layout.setRowStretch(row, 0)
            for column in range(self.grid_layout.columnCount()):
                self.grid_layout.setColumnStretch(column, 0)

            for row in range(max(1, math.ceil(len(tile_list) / columns))):
                self.grid_layout.setRowStretch(row, 1)
            for column in range(columns):
                self.grid_layout.setColumnStretch(column, 1)

        def _calculate_grid_columns(self, tile_count: int) -> int:
            if tile_count <= 1:
                return max(1, tile_count)

            viewport_width = self.wall_scroll.viewport().width()
            if viewport_width <= 0:
                return max(1, math.ceil(math.sqrt(tile_count)))

            spacing = max(0, self.grid_layout.horizontalSpacing())
            columns_fit = max(
                1,
                (viewport_width + spacing)
                // (self._grid_min_tile_width + spacing),
            )
            return max(1, min(tile_count, columns_fit))

        def select_tile(self, tile: VideoTile | None) -> None:
            if self.selected_tile is tile:
                return

            if self.selected_tile is not None:
                self.selected_tile.set_selected(False)

            self.selected_tile = tile
            if tile is None:
                self.selected_camera_value.setText("No stream selected")
                self.selected_source_value.setText("—")
                self.selected_key_value.setText("Stable key: —")
                self.selected_rotation_value.setText("Rotation: -")
                return

            tile.set_selected(True)
            profile = tile.endpoint.profile
            self.selected_camera_value.setText(tile.endpoint.camera_name)
            self.selected_source_value.setText(
                f"{tile.endpoint.sender_name} · {tile.endpoint.sender_ip} · video {tile.endpoint.video_port} · control {tile.endpoint.control_port}"
            )
            self.selected_key_value.setText(
                f"Stable key: {tile.endpoint.key}  (sender_id/camera_id)"
            )
            self.selected_rotation_value.setText(
                f"Rotation: {tile.rotation} deg"
            )
            self.bitrate_spin.setValue(profile["bitrate"])
            self.fps_spin.setValue(profile["fps"])
            self.width_spin.setValue(profile["width"])
            self.height_spin.setValue(profile["height"])

        def remove_current_tile(self) -> None:
            if self.selected_tile is None:
                self.statusBar().showMessage("No active tile is selected.", 3000)
                return
            self.remove_tile(self.selected_tile)

        def remove_tile(self, tile: VideoTile | object) -> None:
            if not isinstance(tile, VideoTile):
                return

            key = tile.key
            window = self.fullscreen_windows.pop(key, None)
            if window is not None:
                window.close()

            if not self._request_stream_state(tile.endpoint, False, quiet=True):
                self.statusBar().showMessage(
                    f"Removed tile, but the sender stop request failed for {tile.endpoint.camera_name}.",
                    5000,
                )

            tile.stop_preview()
            tile.setParent(None)
            tile.deleteLater()
            self.tiles.pop(key, None)

            if self.selected_tile is tile:
                self.selected_tile = None
                self.select_tile(None)

            self._rebuild_grid()
            self.refresh_camera_list()

        def clear_all_tiles(self) -> None:
            for tile in list(self.tiles.values()):
                self.remove_tile(tile)

        def open_tile_fullscreen(self, tile: VideoTile | object) -> None:
            if not isinstance(tile, VideoTile):
                return

            existing = self.fullscreen_windows.get(tile.key)
            if existing is not None:
                existing.activateWindow()
                return

            window = FullscreenMirrorWindow(tile)
            self.fullscreen_windows[tile.key] = window
            window.destroyed.connect(
                lambda _obj=None, key=tile.key: self.fullscreen_windows.pop(key, None))
            window.showFullScreen()

        def toggle_wall_fullscreen(self) -> None:
            if self.isFullScreen():
                self.showNormal()
            else:
                self.showFullScreen()

        def toggle_sidebar(self) -> None:
            is_visible = self.sidebar_scroll.isVisible()
            self.sidebar_scroll.setVisible(not is_visible)
            if is_visible:
                self.toggle_sidebar_button.setText("☰ Show Sidebar")
            else:
                self.toggle_sidebar_button.setText("◂ Hide Sidebar")

            QtCore.QTimer.singleShot(50, self._sync_responsive_layout)
            QtCore.QTimer.singleShot(100, self._rebuild_grid)

        def capture_selected_screenshot(self) -> None:
            if self.selected_tile is None:
                self.statusBar().showMessage("Select an active stream first.", 3000)
                return
            self.capture_tile_screenshot(self.selected_tile)

        def capture_tile_screenshot(self, tile: VideoTile | object) -> None:
            if not isinstance(tile, VideoTile):
                return
            if tile.last_frame is None or tile.last_frame.isNull():
                self.statusBar().showMessage(
                    "No active video frame is available to save.",
                    3000,
                )
                return

            timestamp = time.strftime("%Y%m%d_%H%M%S")
            camera_name = safe_filename_part(tile.endpoint.camera_name)
            default_name = f"screenshot_{camera_name}_{timestamp}.png"
            file_path, _selected_filter = QtWidgets.QFileDialog.getSaveFileName(
                self,
                f"Save Screenshot - {tile.endpoint.camera_name}",
                default_name,
                "PNG Images (*.png);;JPEG Images (*.jpg);;All Files (*)",
            )
            if not file_path:
                return

            image = tile.last_frame
            if tile.rotation:
                transform = QtGui.QTransform()
                transform.rotate(tile.rotation)
                image = image.transformed(
                    transform,
                    QtCore.Qt.TransformationMode.SmoothTransformation,
                )

            if image.save(file_path):
                self.statusBar().showMessage(
                    f"Screenshot saved: {os.path.basename(file_path)}",
                    4000,
                )
            else:
                self.statusBar().showMessage(
                    "Error occurred while saving screenshot.",
                    5000,
                )

        def _control_profile(self) -> dict[str, int]:
            return {
                "bitrate": self.bitrate_spin.value(),
                "fps": self.fps_spin.value(),
                "width": self.width_spin.value(),
                "height": self.height_spin.value(),
            }

        def _persist_tile_rotation(self, key: str, rotation: int) -> None:
            rotations = self.feed_rotations()
            normalized = normalize_rotation(rotation)
            if normalized == 0:
                rotations.pop(key, None)
            else:
                rotations[key] = normalized

            tile = self.tiles.get(key)
            if tile is self.selected_tile:
                self.selected_rotation_value.setText(
                    f"Rotation: {normalized} deg"
                )

            self._save_config()
            self.statusBar().showMessage(
                f"Saved rotation {normalized} deg for {key}.",
                2500,
            )

        def rotate_selected_tile(self) -> None:
            if self.selected_tile is None:
                self.statusBar().showMessage("Select a live tile first.", 3000)
                return

            self.selected_tile.rotate_clockwise()

        def reset_selected_tile_rotation(self) -> None:
            if self.selected_tile is None:
                self.statusBar().showMessage("Select a live tile first.", 3000)
                return

            self.selected_tile.set_rotation(0)

        def apply_profile_to_selected(self) -> None:
            if self.selected_tile is None:
                self.statusBar().showMessage("Select a live tile first.", 3000)
                return

            self._send_profile_update(
                [self.selected_tile.key], self._control_profile())

        def apply_profile_to_all_tiles(self) -> None:
            if not self.tiles:
                self.statusBar().showMessage("No active tiles to update.", 3000)
                return

            self._send_profile_update(
                list(self.tiles.keys()), self._control_profile())

        def _send_profile_update(self, keys: list[str], profile: dict[str, int]) -> None:
            success_count = 0
            for key in keys:
                endpoint = self.camera_catalog.get(key)
                if endpoint is None:
                    continue

                request = {
                    "action": "set_profile",
                    "camera_id": endpoint.camera_id,
                    "profile": profile,
                }
                try:
                    self._send_control_request(endpoint, request)
                except Exception as exc:
                    self.statusBar().showMessage(
                        f"Control update failed for {endpoint.camera_name}: {exc}",
                        5000,
                    )
                    continue

                success_count += 1
                endpoint.profile = merge_profile(endpoint.profile, profile)
                tile = self.tiles.get(key)
                if tile is not None:
                    tile.apply_local_profile(profile)
                    QtCore.QTimer.singleShot(
                        350, lambda key=key: self._restart_tile(key))

            if success_count:
                self.statusBar().showMessage(
                    f"Applied sender profile to {success_count} stream(s).",
                    4000,
                )

        def _restart_tile(self, key: str) -> None:
            tile = self.tiles.get(key)
            if tile is not None:
                tile.restart_preview(self.listen_config(),
                                     self.low_latency_config())

        def _handle_metadata(self, payload: dict[str, Any]) -> None:
            if payload.get("type") not in {"stream_metadata", "control_ack"}:
                return

            if payload.get("type") == "control_ack":
                return

            endpoint = merge_runtime_metadata(self.camera_catalog, payload)
            tile = self.tiles.get(endpoint.key)
            if tile is not None:
                tile.update_endpoint(endpoint)
            self.refresh_camera_list()

        def _refresh_online_state(self) -> None:
            now = time.time()
            changed = False
            for endpoint in self.camera_catalog.values():
                if endpoint.online and now - endpoint.last_seen > 3.5:
                    endpoint.online = False
                    if endpoint.status != "error":
                        endpoint.status = "offline"
                    changed = True
                    tile = self.tiles.get(endpoint.key)
                    if tile is not None:
                        tile.mark_offline()

            if changed:
                self.refresh_camera_list()

        def open_settings_dialog(self) -> None:
            dialog = SettingsDialog(self.config, self)
            if dialog.exec() != int(QtWidgets.QDialog.DialogCode.Accepted):
                return

            dialog.apply_to_config()
            self._save_config()
            for key in list(self.tiles.keys()):
                self._restart_tile(key)
            self.statusBar().showMessage(
                "Receiver settings saved and active tiles restarted.", 4000)

        def reload_config_from_disk(self) -> None:
            loaded = load_yaml_file(
                self.config_path, default_receiver_config())
            old_catalog = self.camera_catalog
            self.config = loaded
            self.camera_catalog = build_camera_catalog(self.config)
            for key, endpoint in old_catalog.items():
                if key not in self.camera_catalog:
                    self.camera_catalog[key] = endpoint
                else:
                    existing = self.camera_catalog[key]
                    existing.online = endpoint.online
                    existing.last_seen = endpoint.last_seen
                    existing.status = endpoint.status
                    existing.last_error = endpoint.last_error

            self.setStyleSheet(build_receiver_theme(self.theme_accent()))
            self._refresh_camera_sets()
            for key, tile in list(self.tiles.items()):
                endpoint = self.camera_catalog.get(key)
                if endpoint is not None:
                    tile.update_endpoint(endpoint)
                    tile.set_rotation(self.rotation_for_key(key), emit_signal=False)
                    tile.restart_preview(
                        self.listen_config(), self.low_latency_config())
            if self.selected_tile is not None:
                self.selected_rotation_value.setText(
                    f"Rotation: {self.selected_tile.rotation} deg"
                )
            self.refresh_camera_list()
            self.statusBar().showMessage("Receiver YAML reloaded.", 3000)

        def _save_config(self) -> None:
            write_yaml_file(self.config_path, self.config)

        def closeEvent(self, event) -> None:
            if self.speed_mode_publisher is not None:
                try:
                    self.speed_mode_publisher.publish(False)
                except Exception:
                    LOGGER.exception("Failed to publish speed mode false on exit")
                finally:
                    self.speed_mode_publisher.close()
                    self.speed_mode_publisher = None
            self.metadata_listener.stop()
            for window in list(self.fullscreen_windows.values()):
                window.close()
            for tile in list(self.tiles.values()):
                self._request_stream_state(tile.endpoint, False, quiet=True)
                tile.stop_preview()
            super().closeEvent(event)


def main() -> int:
    args = parse_args()
    logging.basicConfig(
        level=logging.DEBUG if args.verbose else logging.INFO,
        format="%(asctime)s | %(levelname)s | %(message)s",
    )

    config_path = Path(args.config)
    if ensure_yaml_file(config_path, default_receiver_config):
        LOGGER.info("Created receiver config template at %s", config_path)
    config = load_yaml_file(config_path, default_receiver_config())

    if not PYSIDE_AVAILABLE:
        print("PySide6 is required for the GUI receiver.")
        if PYSIDE_IMPORT_ERROR is not None:
            print(f"Import error: {PYSIDE_IMPORT_ERROR}")
        print("Install it with: pip install pyside6")
        return 1

    Gst.init(None)
    os.environ["QT_QPA_PLATFORMTHEME"] = "generic"
    QtWidgets.QApplication.setDesktopSettingsAware(False)
    QtWidgets.QApplication.setStyle("Fusion")
    app = QtWidgets.QApplication(sys.argv)
    window = ReceiverMainWindow(config_path=config_path, config=config)
    window.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
