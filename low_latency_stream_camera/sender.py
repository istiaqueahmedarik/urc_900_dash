from __future__ import annotations
from common import (
    DEFAULT_SENDER_CONFIG_PATH,
    detect_primary_ip,
    default_sender_config,
    ensure_yaml_file,
    load_yaml_file,
    merge_profile,
    sanitize_profile,
)
from gi.repository import GLib, Gst

import argparse
import json
import logging
import os
import socket
import threading
import time
from pathlib import Path
from typing import Any

import gi

gi.require_version("Gst", "1.0")


LOGGER = logging.getLogger("low_latency_stream.sender")


def gst_quote(value: str) -> str:
    escaped = value.replace("\\", "\\\\").replace('"', '\\"')
    return f'"{escaped}"'


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Extreme low-latency unicast RTP sender."
    )
    parser.add_argument(
        "--config",
        default=str(DEFAULT_SENDER_CONFIG_PATH),
        help="Path to the sender YAML configuration file.",
    )
    parser.add_argument(
        "--verbose",
        action="store_true",
        help="Enable verbose logging.",
    )
    return parser.parse_args()


class CameraStreamService:
    def __init__(self, app: "SenderApp", camera_config: dict[str, Any]) -> None:
        self.app = app
        self.camera_config = camera_config
        self.camera_id = str(camera_config.get("id", "camera"))
        self.camera_name = str(camera_config.get("name", self.camera_id))
        self.device = str(camera_config.get("device", "/dev/video0"))
        self.video_port = int(camera_config.get("video_port", 5000))
        self.test_source = bool(camera_config.get("test_source", False))
        self.current_profile = sanitize_profile(camera_config)
        self.target_fps = int(camera_config.get("fps", 60))
        self.pipeline: Gst.Element | None = None
        self.bus: Gst.Bus | None = None
        self.last_error = ""
        self.status = "idle"

    @property
    def is_streaming(self) -> bool:
        return self.pipeline is not None

    def build_pipeline_description(self) -> str:
        profile = self.current_profile
        srt_latency_ms = int(self.app.transport.get("srt_latency_ms", 200))
        
        if self.test_source or not os.path.exists(self.device):
            return (
                "videotestsrc is-live=true pattern=smpte ! "
                "videoconvert ! "
                "videoscale ! "
                "videorate ! "
                f"video/x-raw,format=I420,width={profile['width']},height={profile['height']},framerate={profile['fps']}/1 ! "
                'clockoverlay time-format="%H:%M:%S" font-desc="Ubuntu Mono 24" '
                "shaded-background=true "
                "halignment=position valignment=position "
                "xpos=0.02 ypos=0.02 ! "
                "identity sync=true ! "
                "x264enc tune=zerolatency speed-preset=ultrafast bframes=0 ! "
                "h264parse ! "
                "mpegtsmux alignment=7 ! "
                f"srtsink uri={gst_quote(f'srt://{self.app.receiver_ip}:{self.video_port}?mode=caller&latency={srt_latency_ms}')} wait-for-connection=false"
            )

        codec = str(self.camera_config.get("codec", "raw")).lower()
        print(codec)
        if codec == "h264":
            print("find h264!")
            return (
                f"v4l2src device={gst_quote(self.device)} do-timestamp=true ! "
                f"video/x-h264,width={profile['width']},height={profile['height']},framerate={profile['fps']}/1 ! "
                "h264parse ! "
                "queue max-size-buffers=2 max-size-bytes=0 max-size-time=0 leaky=downstream ! "
                "identity sync=true ! "
                "mpegtsmux alignment=7 ! "
                f"srtsink uri={gst_quote(f'srt://{self.app.receiver_ip}:{self.video_port}?mode=caller&latency={srt_latency_ms}')} wait-for-connection=false"
            )

        # Default for cameras that output raw video or mjpeg
        return (
            f"v4l2src device={gst_quote(self.device)} do-timestamp=true ! "
            "decodebin ! "
            "videoconvert ! "
            "videoscale ! "
            "videorate ! "
            f"video/x-raw,format=I420,width={profile['width']},height={profile['height']},framerate={profile['fps']}/1 ! "
            "queue max-size-buffers=2 max-size-bytes=0 max-size-time=0 leaky=downstream ! "
            "identity sync=true ! "
            "x264enc tune=zerolatency speed-preset=ultrafast bframes=0 ! "
            "h264parse ! "
            "mpegtsmux alignment=7 ! "
            f"srtsink uri={gst_quote(f'srt://{self.app.receiver_ip}:{self.video_port}?mode=caller&latency={srt_latency_ms}')} wait-for-connection=false"
        )

    def snapshot(self, reason: str = "heartbeat") -> dict[str, Any]:
        return {
            "type": "stream_metadata",
            "reason": reason,
            "sender_id": self.app.sender_id,
            "sender_name": self.app.sender_name,
            "sender_ip": self.app.sender_ip,
            "control_port": self.app.control_port,
            "camera_id": self.camera_id,
            "camera_name": self.camera_name,
            "device": self.device,
            "video_port": self.video_port,
            "profile": dict(self.current_profile),
            "status": self.status,
            "last_error": self.last_error,
            "timestamp": time.time(),
        }

    def send_metadata(self, reason: str = "heartbeat") -> None:
        payload = json.dumps(self.snapshot(
            reason), separators=(",", ":")).encode("utf-8")
        self.app.send_socket.sendto(
            payload, (self.app.receiver_ip, self.app.metadata_port))

    def start(self) -> bool:
        if self.pipeline is not None:
            LOGGER.debug("Camera %s stream is already active.", self.camera_id)
            return False

        pipeline_description = self.build_pipeline_description()
        LOGGER.info(
            "Starting camera %s on UDP port %s with %sx%s @ %sfps / %skbps",
            self.camera_id,
            self.video_port,
            self.current_profile["width"],
            self.current_profile["height"],
            self.current_profile["fps"],
            self.current_profile["bitrate"],
        )
        LOGGER.debug("Pipeline for %s: %s",
                     self.camera_id, pipeline_description)

        self.pipeline = Gst.parse_launch(pipeline_description)
        self.bus = self.pipeline.get_bus()
        self.bus.add_signal_watch()
        self.bus.connect("message", self._on_bus_message)

        self.status = "starting"
        self.last_error = ""
        self.pipeline.set_state(Gst.State.PLAYING)
        self.send_metadata("pipeline-start")
        return True

    def _destroy_pipeline(self) -> None:
        if self.pipeline is not None:
            self.pipeline.set_state(Gst.State.NULL)
            if self.bus is not None:
                self.bus.remove_signal_watch()
            self.bus = None
            self.pipeline = None

    def stop(self, reason: str = "stream-stopped") -> bool:
        was_streaming = self.pipeline is not None
        self._destroy_pipeline()
        self.status = "idle"
        self.last_error = ""
        if was_streaming:
            LOGGER.info("Stopped camera %s stream.", self.camera_id)
        self.send_metadata(reason)
        return was_streaming

    def update_profile(self, profile_update: dict[str, Any]) -> None:
        was_streaming = self.is_streaming
        self.current_profile = merge_profile(
            self.current_profile, profile_update)
        if was_streaming:
            self.status = "reconfiguring"
            self.send_metadata("reconfigure")
            self._destroy_pipeline()
            self.start()
            return

        self.status = "idle"
        self.last_error = ""
        self.send_metadata("profile-updated")

    def _on_bus_message(self, _bus: Gst.Bus, message: Gst.Message) -> bool:
        if message.type == Gst.MessageType.ERROR:
            err, debug = message.parse_error()
            self.status = "error"
            self.last_error = f"{err}: {debug or ''}".strip()
            LOGGER.error("Camera %s failed: %s",
                         self.camera_id, self.last_error)
            self.send_metadata("error")
        elif message.type == Gst.MessageType.EOS:
            self.status = "ended"
            LOGGER.warning("Camera %s reached EOS.", self.camera_id)
            self.send_metadata("eos")
        elif (
            message.type == Gst.MessageType.STATE_CHANGED
            and message.src == self.pipeline
        ):
            _old_state, new_state, _pending = message.parse_state_changed()
            if new_state == Gst.State.PLAYING:
                self.status = "live"
                self.last_error = ""
                self.send_metadata("live")
            elif new_state == Gst.State.READY:
                self.status = "ready"

        return True


class SenderApp:
    def __init__(self, config_path: str | Path) -> None:
        created = ensure_yaml_file(config_path, default_sender_config)
        if created:
            LOGGER.info("Created sender config template at %s", config_path)

        self.config = load_yaml_file(config_path, default_sender_config())
        self.config.pop("mode", None)
        network = self.config.setdefault("network", {})
        receiver = self.config.setdefault("receiver", {})
        self.transport = self.config.setdefault("transport", {})
        cameras = self.config.setdefault("cameras", [])

        if not isinstance(cameras, list):
            raise ValueError(
                "The sender configuration must define cameras as a YAML list.")

        self.sender_id = str(network.get("sender_id", "sender-node"))
        self.sender_name = str(network.get("sender_name", self.sender_id))
        self.receiver_ip = str(receiver.get("ip", "127.0.0.1"))
        self.metadata_port = int(receiver.get("metadata_port", 5600))
        self.heartbeat_hz = max(1, int(receiver.get("heartbeat_hz", 2)))
        self.control_port = int(network.get("control_port", 5700))
        self.sender_ip = str(network.get("sender_ip")
                             or detect_primary_ip(self.receiver_ip))
        self.send_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.control_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.control_socket.setsockopt(
            socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.control_socket.bind(("0.0.0.0", self.control_port))
        self.control_socket.settimeout(0.5)
        self.stop_event = threading.Event()

        enabled_cameras = [camera for camera in cameras if bool(
            camera.get("enabled", True))]
        self.services = {
            str(camera.get("id", f"camera-{index}")): CameraStreamService(self, camera)
            for index, camera in enumerate(enabled_cameras)
        }

        self.control_thread = threading.Thread(
            target=self._control_loop,
            name="sender-control-loop",
            daemon=True,
        )
        self.metadata_thread = threading.Thread(
            target=self._metadata_loop,
            name="sender-metadata-loop",
            daemon=True,
        )

    def start(self) -> None:
        LOGGER.info(
            "Sender %s (%s) is ready with %s camera profile(s) for receiver %s. Control port=%s metadata port=%s",
            self.sender_name,
            self.sender_ip,
            len(self.services),
            self.receiver_ip,
            self.control_port,
            self.metadata_port,
        )

        self.control_thread.start()
        self.metadata_thread.start()
        for service in self.services.values():
            try:
                service.send_metadata("sender-ready")
            except OSError as exc:
                LOGGER.warning(
                    "Initial metadata send failed for %s: %s",
                    service.camera_id,
                    exc,
                )

    def stop(self) -> None:
        self.stop_event.set()
        for service in self.services.values():
            service.stop()

        try:
            self.control_socket.close()
        except OSError:
            pass

        try:
            self.send_socket.close()
        except OSError:
            pass

    def _metadata_loop(self) -> None:
        interval = 1.0 / self.heartbeat_hz
        while not self.stop_event.is_set():
            for service in self.services.values():
                try:
                    service.send_metadata("heartbeat")
                except OSError as exc:
                    LOGGER.warning(
                        "Metadata send failed for %s: %s", service.camera_id, exc)
            self.stop_event.wait(interval)

    def _control_loop(self) -> None:
        LOGGER.info("Listening for control commands on UDP port %s",
                    self.control_port)
        while not self.stop_event.is_set():
            try:
                payload, source = self.control_socket.recvfrom(65_535)
            except socket.timeout:
                continue
            except OSError:
                if self.stop_event.is_set():
                    break
                raise

            try:
                request = json.loads(payload.decode("utf-8"))
            except json.JSONDecodeError as exc:
                LOGGER.warning(
                    "Invalid control payload from %s: %s", source, exc)
                continue

            action = str(request.get("action", ""))
            camera_id = str(request.get("camera_id", ""))
            service = self.services.get(camera_id)
            if service is None:
                self._send_ack(source, camera_id, ok=False,
                               message="Unknown camera id")
                continue

            if action == "set_profile":
                profile = request.get("profile", {})
                GLib.idle_add(self._apply_profile_change,
                              service, profile, source)
            elif action in {"start_stream", "start"}:
                GLib.idle_add(
                    self._apply_stream_state_change,
                    service,
                    True,
                    source,
                )
            elif action in {"stop_stream", "stop"}:
                GLib.idle_add(
                    self._apply_stream_state_change,
                    service,
                    False,
                    source,
                )
            elif action == "ping":
                self._send_ack(source, camera_id, ok=True, message="pong")
            else:
                self._send_ack(source, camera_id, ok=False,
                               message=f"Unsupported action: {action}")

    def _apply_stream_state_change(
        self,
        service: CameraStreamService,
        should_run: bool,
        source: tuple[str, int],
    ) -> bool:
        try:
            if should_run:
                started = service.start()
                message = "stream started" if started else "stream already active"
            else:
                stopped = service.stop("stream-stopped")
                message = "stream stopped" if stopped else "stream already idle"
        except Exception as exc:
            service.status = "error"
            service.last_error = str(exc)
            LOGGER.exception(
                "Failed to change stream state for %s", service.camera_id)
            service.send_metadata("control-error")
            self._send_ack(
                source,
                service.camera_id,
                ok=False,
                message=f"stream state change failed: {exc}",
            )
            return False

        self._send_ack(source, service.camera_id, ok=True, message=message)
        return False

    def _apply_profile_change(
        self,
        service: CameraStreamService,
        profile: dict[str, Any],
        source: tuple[str, int],
    ) -> bool:
        LOGGER.info("Applying remote profile update to %s: %s",
                    service.camera_id, profile)
        service.update_profile(profile)
        self._send_ack(source, service.camera_id,
                       ok=True, message="profile updated")
        service.send_metadata("profile-updated")
        return False

    def _send_ack(
        self,
        destination: tuple[str, int],
        camera_id: str,
        *,
        ok: bool,
        message: str,
    ) -> None:
        payload = {
            "type": "control_ack",
            "ok": ok,
            "camera_id": camera_id,
            "message": message,
            "sender_id": self.sender_id,
            "timestamp": time.time(),
        }
        self.send_socket.sendto(
            json.dumps(payload, separators=(",", ":")).encode("utf-8"),
            destination,
        )


def main() -> int:
    args = parse_args()
    logging.basicConfig(
        level=logging.DEBUG if args.verbose else logging.INFO,
        format="%(asctime)s | %(levelname)s | %(message)s",
    )

    config_path = Path(args.config)
    if ensure_yaml_file(config_path, default_sender_config):
        LOGGER.info("Created sender config template at %s", config_path)

    Gst.init(None)
    app = SenderApp(config_path)
    app.start()

    loop = GLib.MainLoop()
    try:
        loop.run()
    except KeyboardInterrupt:
        LOGGER.info("Stopping sender...")
    finally:
        app.stop()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
