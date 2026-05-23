from __future__ import annotations

import copy
import socket
from pathlib import Path
from typing import Any, Callable

import yaml


PROJECT_DIR = Path(__file__).resolve().parent
DEFAULT_SENDER_CONFIG_PATH = PROJECT_DIR / "sender_config.yaml"
DEFAULT_RECEIVER_CONFIG_PATH = PROJECT_DIR / "receiver_config.yaml"


def _deepcopy_default(value: dict[str, Any] | None) -> dict[str, Any]:
    return copy.deepcopy(value or {})


def load_yaml_file(
    path: str | Path,
    default: dict[str, Any] | None = None,
) -> dict[str, Any]:
    config_path = Path(path)
    if not config_path.exists():
        return _deepcopy_default(default)

    with config_path.open("r", encoding="utf-8") as handle:
        data = yaml.safe_load(handle) or {}

    if not isinstance(data, dict):
        raise ValueError(
            f"Expected a mapping in {config_path}, got {type(data).__name__}.")

    return data


def write_yaml_file(path: str | Path, data: dict[str, Any]) -> None:
    config_path = Path(path)
    config_path.parent.mkdir(parents=True, exist_ok=True)
    with config_path.open("w", encoding="utf-8") as handle:
        yaml.safe_dump(
            data,
            handle,
            allow_unicode=True,
            default_flow_style=False,
            sort_keys=False,
        )


def ensure_yaml_file(path: str | Path, factory: Callable[[], dict[str, Any]]) -> bool:
    config_path = Path(path)
    if config_path.exists():
        return False

    write_yaml_file(config_path, factory())
    return True


def clamp_int(value: Any, minimum: int, maximum: int, fallback: int) -> int:
    try:
        parsed = int(value)
    except (TypeError, ValueError):
        parsed = fallback

    return max(minimum, min(maximum, parsed))


def sanitize_profile(profile: dict[str, Any] | None) -> dict[str, int]:
    values = profile or {}
    width = clamp_int(values.get("width"), 320, 7680, 1920)
    height = clamp_int(values.get("height"), 180, 4320, 1080)
    fps = clamp_int(values.get("fps"), 1, 240, 60)
    bitrate = clamp_int(values.get("bitrate"), 250, 100_000, 8_000)
    return {
        "width": width,
        "height": height,
        "fps": fps,
        "bitrate": bitrate,
    }


def merge_profile(
    base: dict[str, Any] | None,
    override: dict[str, Any] | None,
) -> dict[str, int]:
    merged = sanitize_profile(base)
    merged.update(sanitize_profile(override))
    return sanitize_profile(merged)


def camera_uid(sender_id: str, camera_id: str) -> str:
    return f"{sender_id}/{camera_id}"


def detect_primary_ip(target_host: str) -> str:
    probe_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        probe_socket.connect((target_host, 9))
        return probe_socket.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        probe_socket.close()


def default_sender_config() -> dict[str, Any]:
    return {
        "network": {
            "sender_id": "rig-a",
            "sender_name": "Rig A",
            "control_port": 5700,
        },
        "receiver": {
            "ip": "127.0.0.1",
            "metadata_port": 5600,
            "heartbeat_hz": 2,
        },
        "transport": {
            "mtu": 1200,
            "udp_buffer_size": 1_048_576,
            "srt_latency_ms": 200,
        },
        "encoder": {
            "hw_accel": "auto",  # "auto", "vaapi", "qsv", "nvenc", or "none"
        },
        "cameras": [
            {
                "id": "front",
                "name": "Front Camera",
                "device": "/dev/video0",
                "video_port": 5000,
                "width": 1920,
                "height": 1080,
                "fps": 60,
                "bitrate": 8000,
                "enabled": True,
                "test_source": False,
            }
        ],
    }


def default_receiver_config() -> dict[str, Any]:
    return {
        "listen": {
            "interface": "0.0.0.0",
            "metadata_port": 5600,
            "udp_buffer_size": 1_048_576,
            "mtu": 1200,
        },
        "low_latency": {
            "srt_latency_ms": 200,
            "appsink_max_buffers": 1,
            "drop_old_frames": True,
            "hw_accel": "auto",  # "auto", "vaapi", "qsv", "nvdec", or "none"
        },
        "known_senders": [
            {
                "id": "rig-a",
                "name": "Rig A",
                "ip": "127.0.0.1",
                "control_port": 5700,
                "cameras": [
                    {
                        "id": "front",
                        "name": "Front Camera",
                        "video_port": 5000,
                        "width": 1920,
                        "height": 1080,
                        "fps": 60,
                        "bitrate": 8000,
                    }
                ],
            }
        ],
        "camera_sets": [
            {
                "name": "All Cameras",
                "cameras": ["rig-a/front"],
            }
        ],
        "ui": {
            "start_fullscreen": False,
            "auto_add_first_camera": False,
            "default_width": 1600,
            "default_height": 900,
            "theme_accent": "#37C8FF",
            "speed_mode_topic": "/speed_mode",
            "feed_rotations": {},
        },
    }
