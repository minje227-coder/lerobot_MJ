#!/usr/bin/env python3
"""Record GELLO/Panda datasets with LeRobot after registering local plugins.

Use this wrapper instead of calling ``lerobot-record`` directly. In LeRobot
0.4.4, the command-line choices are created when ``lerobot_record`` is imported,
so local third-party plugins must be imported first.
"""

import re
import select
import sys
import termios
import threading
import tty
from glob import glob
from os import environ
from pathlib import Path
from tempfile import gettempdir

from lerobot_robot_gello_panda import GelloPanda, GelloPandaConfig  # noqa: F401
from lerobot_teleoperator_gello_ros2 import GelloRos2, GelloRos2Config  # noqa: F401
from lerobot.scripts import lerobot_record


DEFAULT_ARGS = {
    "--robot.type": "gello_panda",
    "--robot.id": "rwh_panda",
    "--teleop.type": "gello_ros2",
    "--teleop.id": "gello",
}


class _CombinedKeyboardListener:
    def __init__(self, *listeners: object | None):
        self._listeners = [listener for listener in listeners if listener is not None]

    def stop(self) -> None:
        for listener in self._listeners:
            stop = getattr(listener, "stop", None)
            if stop is not None:
                stop()


class _StdinKeyboardListener:
    def __init__(self, events: dict[str, bool]):
        self._events = events
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._fd: int | None = None
        self._old_termios: list[int | list[bytes]] | None = None

    def start(self) -> bool:
        if not sys.stdin.isatty():
            return False
        try:
            self._fd = sys.stdin.fileno()
            self._old_termios = termios.tcgetattr(self._fd)
            tty.setcbreak(self._fd)
        except termios.error as exc:
            print(f"stdin hotkeys disabled: {exc}")
            return False

        self._thread = threading.Thread(target=self._run, name="stdin_hotkeys", daemon=True)
        self._thread.start()
        print("stdin hotkeys: right/Enter/d=end episode, left/a=rerecord, q/Esc=stop recording")
        return True

    def stop(self) -> None:
        self._stop_event.set()
        if self._old_termios is not None and self._fd is not None:
            try:
                termios.tcsetattr(self._fd, termios.TCSADRAIN, self._old_termios)
            except termios.error:
                pass
            self._old_termios = None

    def _read_escape_sequence(self) -> str:
        sequence = "\x1b"
        while len(sequence) < 3 and select.select([sys.stdin], [], [], 0.02)[0]:
            sequence += sys.stdin.read(1)
        return sequence

    def _run(self) -> None:
        while not self._stop_event.is_set():
            if not select.select([sys.stdin], [], [], 0.1)[0]:
                continue
            char = sys.stdin.read(1)
            if not char:
                continue

            if char == "\x1b":
                key = self._read_escape_sequence()
                if key == "\x1b[C":
                    self._exit_episode()
                elif key == "\x1b[D":
                    self._rerecord_episode()
                else:
                    self._stop_recording()
            elif char in {"\r", "\n", "d", "D"}:
                self._exit_episode()
            elif char in {"a", "A"}:
                self._rerecord_episode()
            elif char in {"q", "Q"}:
                self._stop_recording()

    def _exit_episode(self) -> None:
        print("stdin hotkey: exiting current episode")
        self._events["exit_early"] = True

    def _rerecord_episode(self) -> None:
        print("stdin hotkey: rerecord current episode")
        self._events["rerecord_episode"] = True
        self._events["exit_early"] = True

    def _stop_recording(self) -> None:
        print("stdin hotkey: stopping recording")
        self._events["stop_recording"] = True
        self._events["exit_early"] = True


def _install_stdin_keyboard_listener_patch() -> None:
    original_init_keyboard_listener = lerobot_record.init_keyboard_listener

    def init_keyboard_listener_with_stdin():
        listener, events = original_init_keyboard_listener()
        stdin_listener = _StdinKeyboardListener(events)
        if not stdin_listener.start():
            return listener, events
        if listener is None:
            return stdin_listener, events
        return _CombinedKeyboardListener(listener, stdin_listener), events

    lerobot_record.init_keyboard_listener = init_keyboard_listener_with_stdin


def _pop_flag(argv: list[str], names: tuple[str, ...]) -> bool:
    enabled = False
    kept = [argv[0]]
    for arg in argv[1:]:
        key, sep, value = arg.partition("=")
        if key in names:
            enabled = sep == "" or value.lower() in {"1", "true", "yes", "on"}
        else:
            kept.append(arg)
    argv[:] = kept
    return enabled


def _pop_option(argv: list[str], names: tuple[str, ...], default: str) -> str:
    value = default
    kept = [argv[0]]
    skip_next = False
    for index, arg in enumerate(argv[1:], start=1):
        if skip_next:
            skip_next = False
            continue
        key, sep, inline_value = arg.partition("=")
        if key in names:
            if sep:
                value = inline_value
            elif index + 1 < len(argv):
                value = argv[index + 1]
                skip_next = True
            else:
                raise SystemExit(f"{key} requires a value")
        else:
            kept.append(arg)
    argv[:] = kept
    return value


def _has_any_option(argv: list[str], names: tuple[str, ...]) -> bool:
    return any(arg.partition("=")[0] in names for arg in argv[1:])


def _has_arg(prefix: str) -> bool:
    return any(arg == prefix or arg.startswith(f"{prefix}=") for arg in sys.argv[1:])


def _get_option(argv: list[str], name: str) -> str | None:
    skip_next = False
    for index, arg in enumerate(argv[1:], start=1):
        if skip_next:
            skip_next = False
            continue
        key, sep, value = arg.partition("=")
        if key == name:
            if sep:
                return value
            if index + 1 < len(argv):
                return argv[index + 1]
            raise SystemExit(f"{name} requires a value")
    return None


def _replace_or_append_option(argv: list[str], name: str, value: str) -> None:
    updated = [argv[0]]
    replaced = False
    skip_next = False
    for index, arg in enumerate(argv[1:], start=1):
        if skip_next:
            skip_next = False
            continue
        key, sep, _ = arg.partition("=")
        if key == name:
            if not replaced:
                updated.append(f"{name}={value}")
                replaced = True
            if not sep and index + 1 < len(argv):
                skip_next = True
        else:
            updated.append(arg)
    if not replaced:
        updated.append(f"{name}={value}")
    argv[:] = updated


def _normalize_video_encoder_args() -> None:
    """Accept newer LeRobot camera_encoder CLI names on older LeRobot installs."""
    vcodec = _pop_option(sys.argv, ("--dataset.camera_encoder.vcodec",), "")
    if vcodec and not _has_arg("--dataset.vcodec"):
        _replace_or_append_option(sys.argv, "--dataset.vcodec", vcodec)

    ignored_preset = _pop_option(sys.argv, ("--dataset.camera_encoder.preset",), "")
    if ignored_preset:
        print(
            "Ignoring --dataset.camera_encoder.preset: this LeRobot install only exposes --dataset.vcodec."
        )


def _prepend_missing_defaults() -> None:
    present = {arg.split("=", 1)[0] for arg in sys.argv[1:] if arg.startswith("--")}
    defaults = [
        item
        for key, value in DEFAULT_ARGS.items()
        if key not in present
        for item in (key, value)
    ]
    sys.argv[1:1] = defaults


def _sort_video_devices(devices: list[str]) -> list[str]:
    def key(path: str) -> tuple[str, int]:
        name = Path(path).name
        suffix = name.removeprefix("video")
        return (name.rstrip("0123456789"), int(suffix) if suffix.isdigit() else -1)

    return sorted(devices, key=key)


def _candidate_video_devices(spec: str) -> list[str]:
    if spec:
        return [item.strip() for item in spec.split(",") if item.strip()]
    return _sort_video_devices(glob("/dev/video*"))


def _opencv_camera_body(device: str, *, width: int, height: int, fps: int, fourcc: str) -> str:
    fields = [
        "type: opencv",
        f"index_or_path: {device}",
        f"width: {width}",
        f"height: {height}",
        f"fps: {fps}",
    ]
    if fourcc:
        fields.append(f"fourcc: {fourcc}")
    return "{" + ", ".join(fields) + "}"


def _camera_config_arg(mapping: dict[str, str], *, width: int, height: int, fps: int, fourcc: str) -> str:
    camera_items = []
    for role, device in mapping.items():
        camera_items.append(f"{role}: {_opencv_camera_body(device, width=width, height=height, fps=fps, fourcc=fourcc)}")
    return "{" + ", ".join(camera_items) + "}"


def _split_top_level(text: str, separator: str = ",") -> list[str]:
    parts: list[str] = []
    start = 0
    depth = 0
    quote: str | None = None
    escape = False
    for index, char in enumerate(text):
        if escape:
            escape = False
            continue
        if char == "\\" and quote is not None:
            escape = True
            continue
        if quote is not None:
            if char == quote:
                quote = None
            continue
        if char in {"'", '"'}:
            quote = char
            continue
        if char in "{[(":
            depth += 1
            continue
        if char in "}])":
            depth -= 1
            continue
        if char == separator and depth == 0:
            part = text[start:index].strip()
            if part:
                parts.append(part)
            start = index + 1
    tail = text[start:].strip()
    if tail:
        parts.append(tail)
    return parts


def _split_role_body(entry: str) -> tuple[str, str] | None:
    depth = 0
    quote: str | None = None
    escape = False
    for index, char in enumerate(entry):
        if escape:
            escape = False
            continue
        if char == "\\" and quote is not None:
            escape = True
            continue
        if quote is not None:
            if char == quote:
                quote = None
            continue
        if char in {"'", '"'}:
            quote = char
            continue
        if char in "{[(":
            depth += 1
            continue
        if char in "}])":
            depth -= 1
            continue
        if char == ":" and depth == 0:
            role = entry[:index].strip().strip("'\"")
            body = entry[index + 1 :].strip()
            return (role, body) if role else None
    return None


def _parse_camera_template(camera_arg: str) -> dict[str, str]:
    text = camera_arg.strip()
    if text.startswith("{") and text.endswith("}"):
        text = text[1:-1]
    parsed: dict[str, str] = {}
    for entry in _split_top_level(text):
        role_body = _split_role_body(entry)
        if role_body is not None:
            role, body = role_body
            parsed[role] = body
    return parsed


def _camera_body_is_empty(body: str) -> bool:
    stripped = body.strip().strip(",")
    lowered = stripped.lower()
    if lowered in {"", "{}", "none", "null", "false", "''", '""'}:
        return True
    key_pattern = r"['\"]?index_or_path['\"]?"
    type_pattern = r"['\"]?type['\"]?\s*:\s*['\"]?opencv['\"]?"
    if re.search(type_pattern, stripped, flags=re.IGNORECASE) and not re.search(key_pattern, stripped):
        return True
    if re.search(rf"{key_pattern}\s*:\s*(,|}}|$)", stripped):
        return True
    if re.search(rf"{key_pattern}\s*:\s*(['\"]\s*['\"]|none|null)", stripped, flags=re.IGNORECASE):
        return True
    return False


def _camera_body_device_aliases(body: str) -> set[str]:
    match = re.search(r"['\"]?index_or_path['\"]?\s*:\s*([^,}]+)", body)
    if match is None:
        return set()
    value = match.group(1).strip().strip("'\"")
    if not value:
        return set()
    aliases = {value}
    if value.isdigit():
        aliases.add(f"/dev/video{value}")
    if value.startswith("/dev/video"):
        suffix = Path(value).name.removeprefix("video")
        if suffix.isdigit():
            aliases.add(suffix)
    return aliases


def _camera_body_int_field(body: str, field_name: str) -> int | None:
    match = re.search(rf"['\"]?{re.escape(field_name)}['\"]?\s*:\s*([0-9]+)", body)
    return int(match.group(1)) if match is not None else None


def _template_int_default(camera_template: dict[str, str], field_name: str, fallback: int) -> int:
    for body in camera_template.values():
        if _camera_body_is_empty(body):
            continue
        value = _camera_body_int_field(body, field_name)
        if value is not None:
            return value
    return fallback


def _used_camera_device_aliases(camera_template: dict[str, str]) -> set[str]:
    aliases: set[str] = set()
    for body in camera_template.values():
        if not _camera_body_is_empty(body):
            aliases.update(_camera_body_device_aliases(body))
    return aliases


def _filled_camera_template(
    existing: dict[str, str],
    selected: dict[str, str],
    *,
    width: int,
    height: int,
    fps: int,
    fourcc: str,
) -> str:
    camera_items = []
    for role, body in existing.items():
        if role in selected:
            body = _opencv_camera_body(selected[role], width=width, height=height, fps=fps, fourcc=fourcc)
        camera_items.append(f"{role}: {body}")
    for role, device in selected.items():
        if role not in existing:
            camera_items.append(f"{role}: {_opencv_camera_body(device, width=width, height=height, fps=fps, fourcc=fourcc)}")
    return "{" + ", ".join(camera_items) + "}"


def _terminal_camera_selector(devices: list[str], roles: list[str]) -> dict[str, str]:
    print("DISPLAY is not available; falling back to terminal camera selection.")
    print("Open another preview tool if you need to visually identify each /dev/video device.")
    mapping: dict[str, str] = {}
    for role in roles:
        print(f"\nSelect device for '{role}' or press ENTER to skip:")
        for index, device in enumerate(devices, start=1):
            print(f"  {index}. {device}")
        raw = input("> ").strip()
        if not raw:
            continue
        try:
            mapping[role] = devices[int(raw) - 1]
        except (ValueError, IndexError):
            raise SystemExit(f"Invalid camera selection: {raw}") from None
    return mapping


def _snapshot_camera_selector(
    devices: list[str],
    roles: list[str],
    *,
    width: int,
    height: int,
    fps: int,
    fourcc: str,
) -> dict[str, str]:
    import cv2

    snapshot_dir = Path(gettempdir()) / "gello_camera_selector"
    snapshot_dir.mkdir(parents=True, exist_ok=True)
    available_devices: list[str] = []

    for device in devices:
        capture = cv2.VideoCapture(device)
        if not capture.isOpened():
            print(f"Skipping {device}: could not open")
            continue
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        capture.set(cv2.CAP_PROP_FPS, fps)
        if fourcc:
            capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))

        try:
            ok, frame = capture.read()
            if not ok:
                print(f"Skipping {device}: could not read a frame")
                continue
            out_path = snapshot_dir / f"{Path(device).name}.jpg"
            cv2.imwrite(str(out_path), frame)
            print(f"{device} snapshot: {out_path}")
            available_devices.append(device)
        finally:
            capture.release()

    if not available_devices:
        raise SystemExit("No selectable cameras could be opened.")

    print("Open the snapshot images above to identify camera views, then select by number.")
    return _terminal_camera_selector(available_devices, roles)


def _opencv_camera_selector(
    devices: list[str], roles: list[str], *, width: int, height: int, fps: int, fourcc: str
) -> dict[str, str]:
    import cv2

    mapping: dict[str, str] = {}
    window_name = "GELLO Panda camera selector"
    role_hint = "  ".join(f"{i + 1}:{role}" for i, role in enumerate(roles[:9]))
    print("Camera selector keys:")
    print(f"  {role_hint}")
    print("  s: skip current camera, q: finish selection")

    stop = False
    for device in devices:
        if stop:
            break
        capture = cv2.VideoCapture(device)
        if not capture.isOpened():
            print(f"Skipping {device}: could not open")
            continue
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        capture.set(cv2.CAP_PROP_FPS, fps)
        if fourcc:
            capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))

        try:
            while True:
                ok, frame = capture.read()
                if not ok:
                    print(f"Skipping {device}: could not read a frame")
                    break
                overlay = frame.copy()
                lines = [
                    f"{device}",
                    role_hint,
                    "press role number, s=skip, q=finish",
                    "assigned: " + ", ".join(f"{role}->{dev}" for role, dev in mapping.items()),
                ]
                y = 28
                for line in lines:
                    cv2.putText(
                        overlay,
                        line,
                        (12, y),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.6,
                        (0, 255, 0),
                        2,
                        cv2.LINE_AA,
                    )
                    y += 26
                try:
                    cv2.imshow(window_name, overlay)
                    key = cv2.waitKey(30) & 0xFF
                except cv2.error as exc:
                    print(f"OpenCV preview window is unavailable: {exc}")
                    print("Falling back to snapshot/terminal camera selection.")
                    capture.release()
                    cv2.destroyAllWindows()
                    return _snapshot_camera_selector(
                        devices,
                        roles,
                        width=width,
                        height=height,
                        fps=fps,
                        fourcc=fourcc,
                    )
                if key in {ord("q"), 27}:
                    stop = True
                    break
                if key == ord("s"):
                    break
                if ord("1") <= key <= ord("9"):
                    role_index = key - ord("1")
                    if role_index < len(roles):
                        role = roles[role_index]
                        mapping[role] = device
                        print(f"Assigned {device} -> {role}")
                        break
        finally:
            capture.release()

    cv2.destroyAllWindows()
    return mapping


def _inject_selected_cameras() -> None:
    camera_select = _pop_flag(sys.argv, ("--camera-select", "--gello-camera-select"))
    roles_spec = _pop_option(sys.argv, ("--camera-roles", "--gello-camera-roles"), "front,wrist")
    devices_spec = _pop_option(sys.argv, ("--camera-devices", "--gello-camera-devices"), "")
    width_names = ("--camera-width", "--gello-camera-width")
    height_names = ("--camera-height", "--gello-camera-height")
    fps_names = ("--camera-fps", "--gello-camera-fps")
    width_is_set = _has_any_option(sys.argv, width_names)
    height_is_set = _has_any_option(sys.argv, height_names)
    fps_is_set = _has_any_option(sys.argv, fps_names)
    width = int(_pop_option(sys.argv, width_names, "640"))
    height = int(_pop_option(sys.argv, height_names, "480"))
    fps = int(_pop_option(sys.argv, fps_names, "15"))
    fourcc = _pop_option(sys.argv, ("--camera-fourcc", "--gello-camera-fourcc"), "")

    existing_camera_arg = _get_option(sys.argv, "--robot.cameras")
    existing_template = _parse_camera_template(existing_camera_arg) if existing_camera_arg else {}
    missing_roles = [role for role, body in existing_template.items() if _camera_body_is_empty(body)]
    if existing_template:
        if not width_is_set:
            width = _template_int_default(existing_template, "width", width)
        if not height_is_set:
            height = _template_int_default(existing_template, "height", height)
        if not fps_is_set:
            fps = _template_int_default(existing_template, "fps", fps)

    if existing_camera_arg and not missing_roles:
        return
    if not camera_select and not missing_roles:
        return

    roles = missing_roles or [role.strip() for role in roles_spec.split(",") if role.strip()]
    if not roles:
        raise SystemExit("--camera-roles must contain at least one role")
    if len(roles) > 9:
        raise SystemExit("--camera-select supports up to 9 roles in the OpenCV UI")

    devices = _candidate_video_devices(devices_spec)
    used_device_aliases = _used_camera_device_aliases(existing_template)
    if used_device_aliases:
        devices = [
            device
            for device in devices
            if device not in used_device_aliases
            and Path(device).name.removeprefix("video") not in used_device_aliases
        ]
    if not devices:
        raise SystemExit("No /dev/video* cameras found. Pass --camera-devices=/dev/videoX,... if needed.")

    if environ.get("DISPLAY"):
        mapping = _opencv_camera_selector(devices, roles, width=width, height=height, fps=fps, fourcc=fourcc)
    else:
        mapping = _terminal_camera_selector(devices, roles)

    if not mapping:
        raise SystemExit("No cameras selected.")

    if existing_template:
        cameras_arg = _filled_camera_template(
            existing_template,
            mapping,
            width=width,
            height=height,
            fps=fps,
            fourcc=fourcc,
        )
    else:
        cameras_arg = _camera_config_arg(mapping, width=width, height=height, fps=fps, fourcc=fourcc)
    _replace_or_append_option(sys.argv, "--robot.cameras", cameras_arg)
    print(f"Using camera config: --robot.cameras='{cameras_arg}'")


if __name__ == "__main__":
    _normalize_video_encoder_args()
    _inject_selected_cameras()
    _prepend_missing_defaults()
    _install_stdin_keyboard_listener_patch()
    lerobot_record.main()
