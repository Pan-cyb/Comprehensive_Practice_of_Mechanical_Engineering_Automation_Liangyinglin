from __future__ import annotations

import argparse
import ctypes as ctypelib
import json
import math
import random
import sys
import threading
import time
from ctypes import POINTER, c_double, c_int, cdll, pointer
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, NamedTuple

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None

try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = None
    np = None


CHANNEL_COUNT = 6
SEGMENT_WIDTH = 6
PACKET_LENGTH = 43
DEFAULT_BAUDRATE = 115200
DEFAULT_TIMEOUT = 1.0
DEFAULT_PORT: str | None = "COM11"
DEFAULT_POSE = (0.0, 0.0, 181.0, 0.0, 0.0, 0.0)
DEFAULT_CAMERA = "0"
CAMERA_ROTATE_COUNTERCLOCKWISE_DEGREES = 8
DISPLAY_TARGET_WIDTH: int | None = 800
DISPLAY_TARGET_HEIGHT: int | None = None
DEFAULT_PLAYER_SPRITE = (
    r"G:\Github\Comprehensive_Practice_of_Mechanical_Engineering_Automation_Liangyinglin\Myporj\player.png"
)
LEADERBOARD_FILE = Path(__file__).resolve().parent / "leaderboard.json"
LEADERBOARD_KEEP_MAX = 200
LEADERBOARD_SHOW_TOP = 10
DEFAULT_PIXEL_PID = {
    "kp": 0.01,
    "ki": 0.01,
    "kd": 0.005,
    "output_limit": 7.0,
    "deadzone": 4.0,
    "send_interval": 0.02,
    "pitch_sign": 1.0,
    "roll_sign": -1.0,
}
ENABLE_TX_LOG = False
DEFAULT_CONTROL_RESILIENCE = {
    "ball_lost_hold": 0.35,
}
USE_ASYNC_SERIAL_SENDER = True
DEFAULT_GAME_PHYSICS = {
    "gravity": 600.0,
    "jetpack_thrust": 1400.0,
    "space_hold_grace": 0.45,
}
DEFAULT_GAME_CONTROL = {
    "move_speed": 200.0,
    "move_hold_grace": 0.22,
    "warning_flash_duration": 0.35,
}
DEFAULT_GAMEPLAY = {
    "obstacle_speed": 100.0,
    "spawn_interval": 8.0,
}
DEFAULT_DYNAMIC_CHASE = {
    "initial_interval": 2.0,
    "step_every_seconds": 15.0,
    "decrease_per_step": 0.5,
    "min_interval": 0.2,
}
DEFAULT_PLAYER_ROI = {
    "x_min_ratio": 0.18,
    "x_max_ratio": 0.82,
    "y_min_ratio": 0.14,
    "y_max_ratio": 0.86,
}
DEFAULT_HSV_THRESHOLDS = {
    "H min": 18,
    "H max": 40,
    "S min": 0,
    "S max": 55,
    "V min": 170,
    "V max": 255,
}
DEFAULT_SHOW_MASK_WINDOW = False
DIRECT_RUN_ENABLE_VISION = True
DIRECT_RUN_AUTO_START = True
POSE_LIMITS = {
    "xp": (-70.0, 70.0),
    "yp": (-60.0, 65.0),
    "zp": (168.0, 223.0),
    "yaw": (-35.0, 35.0),
    "pitch": (-7.0, 7.0),
    "roll": (-7.0, 7.0),
}
TRACKBAR_WINDOW = "HSV Thresholds"
VISION_WINDOW = "6RSS Visual Servo"

REPO_ROOT = Path(__file__).resolve().parents[2]
DLL_PATH = (
    REPO_ROOT
    / "实验平台资料"
    / "舵机驱动6自由度并联机器人"
    / "调用6RSS反解动态链接库"
    / "Python方式"
    / "RSS6RBT_InverseDLL.dll"
)


def rotate_frame_counterclockwise(frame, angle_degrees: int):
    normalized = angle_degrees % 360
    if normalized == 0:
        return frame
    if normalized == 90:
        return cv2.rotate(frame, cv2.ROTATE_90_COUNTERCLOCKWISE)
    if normalized == 180:
        return cv2.rotate(frame, cv2.ROTATE_180)
    if normalized == 270:
        return cv2.rotate(frame, cv2.ROTATE_90_CLOCKWISE)

    height, width = frame.shape[:2]
    center = (width / 2.0, height / 2.0)
    matrix = cv2.getRotationMatrix2D(center, normalized, 1.0)
    cos_value = abs(matrix[0, 0])
    sin_value = abs(matrix[0, 1])
    bound_w = int((height * sin_value) + (width * cos_value))
    bound_h = int((height * cos_value) + (width * sin_value))
    matrix[0, 2] += (bound_w / 2.0) - center[0]
    matrix[1, 2] += (bound_h / 2.0) - center[1]
    return cv2.warpAffine(frame, matrix, (bound_w, bound_h))


def resolve_display_size(
    src_width: int,
    src_height: int,
    target_width: int | None,
    target_height: int | None,
) -> tuple[int, int]:
    if src_width <= 0 or src_height <= 0:
        return 960, 540

    if target_width is not None and target_height is not None:
        raise ValueError("DISPLAY_TARGET_WIDTH 和 DISPLAY_TARGET_HEIGHT 只能设置一个")

    if target_width is not None:
        width = max(160, int(target_width))
        height = max(120, int(round(width * src_height / src_width)))
        return width, height

    if target_height is not None:
        height = max(120, int(target_height))
        width = max(160, int(round(height * src_width / src_height)))
        return width, height

    return src_width, src_height


def resolve_player_roi(frame_width: int, frame_height: int) -> RoiRect:
    x_min = int(round(frame_width * DEFAULT_PLAYER_ROI["x_min_ratio"]))
    x_max = int(round(frame_width * DEFAULT_PLAYER_ROI["x_max_ratio"]))
    y_min = int(round(frame_height * DEFAULT_PLAYER_ROI["y_min_ratio"]))
    y_max = int(round(frame_height * DEFAULT_PLAYER_ROI["y_max_ratio"]))

    x_min = max(0, min(frame_width - 2, x_min))
    x_max = max(x_min + 1, min(frame_width - 1, x_max))
    y_min = max(0, min(frame_height - 2, y_min))
    y_max = max(y_min + 1, min(frame_height - 1, y_max))
    return RoiRect(x_min, y_min, x_max, y_max)


def is_windows_key_down(vk_code: int) -> bool:
    """Read real-time key state on Windows for smooth hold controls."""
    if not sys.platform.startswith("win"):
        return False
    try:
        return bool(ctypelib.windll.user32.GetAsyncKeyState(vk_code) & 0x8000)
    except Exception:
        return False


def normalize_player_name(raw_name: str | None) -> str:
    name = (raw_name or "").strip()
    if not name:
        return "Player"
    return name[:24]


def prompt_player_name(default_name: str = "Player") -> str:
    try:
        raw = input(f"请输入玩家名（直接回车为 {default_name}）: ").strip()
    except Exception:
        return default_name
    return normalize_player_name(raw or default_name)


def load_leaderboard(path: Path) -> list[dict]:
    if not path.is_file():
        return []
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except Exception:
        return []
    if not isinstance(data, list):
        return []

    rows: list[dict] = []
    for item in data:
        if not isinstance(item, dict):
            continue
        name = normalize_player_name(str(item.get("name", "Player")))
        survive = float(item.get("survive", 0.0))
        timestamp = str(item.get("timestamp", ""))
        rows.append({"name": name, "survive": max(0.0, survive), "timestamp": timestamp})
    rows.sort(key=lambda row: row["survive"], reverse=True)
    return rows


def save_leaderboard(path: Path, rows: list[dict]) -> None:
    try:
        path.write_text(
            json.dumps(rows[:LEADERBOARD_KEEP_MAX], ensure_ascii=False, indent=2),
            encoding="utf-8",
        )
    except Exception as exc:
        print(f"写入排行榜失败: {exc}")


def append_leaderboard_record(path: Path, player_name: str, survive_seconds: float) -> list[dict]:
    rows = load_leaderboard(path)
    rows.append(
        {
            "name": normalize_player_name(player_name),
            "survive": float(max(0.0, survive_seconds)),
            "timestamp": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime()),
        }
    )
    rows.sort(key=lambda row: row["survive"], reverse=True)
    rows = rows[:LEADERBOARD_KEEP_MAX]
    save_leaderboard(path, rows)
    return rows


class CircleDetection(NamedTuple):
    center: tuple[int, int]
    radius: int


@dataclass
class Obstacle:
    x: float
    y: float
    width: int
    height: int
    speed: float


@dataclass
class GameState:
    player_x: float
    player_y: float
    player_vy: float
    score: float
    hp: int
    chase_target_xy: tuple[int, int] | None
    last_chase_time: float
    last_hit_time: float
    hit_flash_until: float
    warning_flash_until: float
    obstacle_spawn_time: float
    obstacles: list[Obstacle]
    result_logged: bool
    game_over: bool = False


class RoiRect(NamedTuple):
    left: int
    top: int
    right: int
    bottom: int


@dataclass
class PixelPidController:
    kp: float
    ki: float
    kd: float
    output_limit: float
    deadzone: float
    integral_limit: float = 5000.0
    integral: float = 0.0
    last_error: float | None = None

    def reset(self) -> None:
        self.integral = 0.0
        self.last_error = None

    def update(self, target: float, current: float, dt: float) -> float:
        error = target - current
        if abs(error) <= self.deadzone:
            self.reset()
            return 0.0

        dt = max(dt, 1e-3)
        self.integral += error * dt
        self.integral = clamp(
            self.integral, -self.integral_limit, self.integral_limit
        )
        derivative = 0.0 if self.last_error is None else (error - self.last_error) / dt
        self.last_error = error

        output = self.kp * error + self.ki * self.integral + self.kd * derivative
        return clamp(output, -self.output_limit, self.output_limit)


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def compute_dynamic_chase_interval(
    survival_seconds: float, initial_interval: float
) -> float:
    step_seconds = max(1.0, float(DEFAULT_DYNAMIC_CHASE["step_every_seconds"]))
    decrease = max(0.0, float(DEFAULT_DYNAMIC_CHASE["decrease_per_step"]))
    min_interval = max(0.0, float(DEFAULT_DYNAMIC_CHASE["min_interval"]))
    steps = int(max(0.0, survival_seconds) // step_seconds)
    interval = initial_interval - steps * decrease
    return max(min_interval, interval)


def limit_tilt_angles(pitch: float, roll: float) -> tuple[float, float]:
    pitch = clamp(pitch, *POSE_LIMITS["pitch"])
    roll = clamp(roll, *POSE_LIMITS["roll"])
    if pitch != 0.0 and roll != 0.0:
        pitch = clamp(pitch, -4.5, 4.5)
        roll = clamp(roll, -4.5, 4.5)
    return pitch, roll


def make_pose(
    base_pose: Iterable[float], pitch: float, roll: float
) -> tuple[float, float, float, float, float, float]:
    xp, yp, zp, yaw, _, _ = base_pose
    pitch, roll = limit_tilt_angles(pitch, roll)
    return (
        clamp(xp, *POSE_LIMITS["xp"]),
        clamp(yp, *POSE_LIMITS["yp"]),
        clamp(zp, *POSE_LIMITS["zp"]),
        clamp(yaw, *POSE_LIMITS["yaw"]),
        pitch,
        roll,
    )


def pid_pixel_to_pitch_roll(
    target_xy: tuple[int, int],
    current_xy: tuple[int, int],
    pid_x: PixelPidController,
    pid_y: PixelPidController,
    dt: float,
    pitch_sign: float = 1.0,
    roll_sign: float = -1.0,
) -> tuple[float, float]:
    """Return pitch/roll commands from target and current pixel coordinates."""
    target_x, target_y = target_xy
    current_x, current_y = current_xy
    roll = roll_sign * pid_x.update(target_x, current_x, dt)
    pitch = pitch_sign * pid_y.update(target_y, current_y, dt)
    return pitch, roll


def require_opencv() -> None:
    if cv2 is None or np is None:
        raise RuntimeError("视觉模式需要安装 opencv-python 和 numpy")


def load_inverse_library():
    if not DLL_PATH.exists():
        raise FileNotFoundError(f"未找到反解 DLL: {DLL_PATH}")

    library = cdll.LoadLibrary(str(DLL_PATH))
    library.InK6RSS.argtypes = [
        c_double,
        c_double,
        c_double,
        c_double,
        c_double,
        c_double,
        POINTER(c_double * CHANNEL_COUNT),
    ]
    library.InK6RSS.restype = c_int
    return library


def solve_inverse(library, pose: Iterable[float]) -> tuple[int, list[float]]:
    xp, yp, zp, yaw, pitch, roll = pose
    result_buffer = (c_double * CHANNEL_COUNT)()
    ret = library.InK6RSS(
        c_double(xp),
        c_double(yp),
        c_double(zp),
        c_double(yaw),
        c_double(pitch),
        c_double(roll),
        pointer(result_buffer),
    )
    motor_angles = [result_buffer[index] for index in range(CHANNEL_COUNT)]
    return ret, motor_angles


def format_motor_angle(angle: float) -> str:
    formatted = f"{angle:+06.1f}"
    if len(formatted) != SEGMENT_WIDTH:
        raise ValueError(f"角度 {angle} 无法编码为 {SEGMENT_WIDTH} 字节格式")
    return formatted


def build_serial_packet(motor_angles: Iterable[float]) -> bytes:
    segments = [format_motor_angle(angle) + " " for angle in motor_angles]
    packet = "".join(segments).encode("ascii") + b"\n"
    if len(packet) != PACKET_LENGTH:
        raise ValueError(
            f"串口数据包长度错误，期望 {PACKET_LENGTH} 字节，实际 {len(packet)} 字节"
        )
    return packet


def list_available_ports():
    if serial is None:
        return []
    try:
        return list(serial.tools.list_ports.comports())
    except Exception:
        return []


def choose_port_interactively(default_port: str | None = None) -> str | None:
    ports = list_available_ports()
    if serial is None:
        print("当前环境未安装 pyserial，无法自动检测串口。")
    elif ports:
        print("检测到以下串口：")
        for index, port in enumerate(ports, start=1):
            print(f"  {index}. {port.device}  {port.description}")
    else:
        print("未自动检测到可用串口，可以手动输入端口名，例如 COM3。")

    prompt = "请输入串口序号或端口名"
    if default_port:
        prompt += f"（直接回车使用默认值 {default_port}）"
    prompt += "；输入 skip 跳过串口发送: "
    raw_choice = input(prompt).strip()
    if not raw_choice:
        return default_port

    if raw_choice.lower() in {"skip", "none", "no"}:
        return None

    if ports and raw_choice.isdigit():
        selected_index = int(raw_choice) - 1
        if 0 <= selected_index < len(ports):
            return ports[selected_index].device
        raise ValueError("串口序号超出范围")

    return raw_choice


def open_serial_port(port: str | None, baudrate: int):
    if port is None:
        return None
    if serial is None:
        raise RuntimeError("当前环境未安装 pyserial，无法打开串口")
    return serial.Serial(port, baudrate, timeout=DEFAULT_TIMEOUT)


def print_result(
    pose: Iterable[float], ret: int, motor_angles: list[float], packet: bytes
) -> None:
    xp, yp, zp, yaw, pitch, roll = pose
    print(f"输入位姿: XP={xp}, YP={yp}, ZP={zp}, YAW={yaw}, PITCH={pitch}, ROLL={roll}")
    print(f"反解返回值: {ret}")
    print("六个电机角度：")
    for index, angle in enumerate(motor_angles, start=1):
        print(f"  M{index}: {angle:.6f} deg")
    print("符合下位机接收格式的 43 字节数据包：")
    print(packet.decode("ascii").replace("\n", "\\n"))


def send_packet(ser, packet: bytes, pose: Iterable[float] | None = None) -> None:
    ser.reset_input_buffer()
    ser.write(packet)
    ser.flush()
    if ENABLE_TX_LOG:
        packet_text = packet.decode("ascii", errors="replace").rstrip()
        if pose is None:
            print(f"TX[{ser.port}] {len(packet)}B: {packet_text}")
        else:
            xp, yp, zp, yaw, pitch, roll = pose
            print(
                f"TX[{ser.port}] pose=({xp:.1f}, {yp:.1f}, {zp:.1f}, {yaw:.1f}, {pitch:.2f}, {roll:.2f}) {len(packet)}B: {packet_text}"
            )
        if ser.in_waiting:
            ack = ser.read(ser.in_waiting)
            print("ACK:", ack.decode("ascii", errors="replace"))


class AsyncSerialSender:
    def __init__(self, ser, send_interval: float) -> None:
        self.ser = ser
        self.send_interval = max(0.005, float(send_interval))
        self._lock = threading.Lock()
        self._latest: tuple[bytes, tuple[float, float, float, float, float, float]] | None = None
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self.last_error: Exception | None = None

    def start(self) -> None:
        if self._thread is not None:
            return
        self._thread = threading.Thread(
            target=self._run, name="serial-sender", daemon=True
        )
        self._thread.start()

    def submit(
        self, packet: bytes, pose: tuple[float, float, float, float, float, float]
    ) -> None:
        with self._lock:
            self._latest = (packet, pose)

    def _run(self) -> None:
        next_send_at = time.monotonic()
        while not self._stop_event.is_set():
            payload = None
            with self._lock:
                payload = self._latest
            if payload is not None:
                packet, pose = payload
                try:
                    send_packet(self.ser, packet, pose)
                except Exception as exc:
                    self.last_error = exc
                    self._stop_event.set()
                    break
            next_send_at += self.send_interval
            sleep_for = next_send_at - time.monotonic()
            if sleep_for > 0:
                self._stop_event.wait(sleep_for)
            else:
                next_send_at = time.monotonic()

    def stop(self) -> None:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None

def create_hsv_trackbars() -> None:
    require_opencv()
    cv2.namedWindow(TRACKBAR_WINDOW, cv2.WINDOW_NORMAL)
    defaults = DEFAULT_HSV_THRESHOLDS
    limits = {
        "H min": 179,
        "H max": 179,
        "S min": 255,
        "S max": 255,
        "V min": 255,
        "V max": 255,
    }
    for name, value in defaults.items():
        cv2.createTrackbar(name, TRACKBAR_WINDOW, value, limits[name], lambda _x: None)


def get_hsv_thresholds():
    lower = np.array(
        [
            cv2.getTrackbarPos("H min", TRACKBAR_WINDOW),
            cv2.getTrackbarPos("S min", TRACKBAR_WINDOW),
            cv2.getTrackbarPos("V min", TRACKBAR_WINDOW),
        ],
        dtype=np.uint8,
    )
    upper = np.array(
        [
            cv2.getTrackbarPos("H max", TRACKBAR_WINDOW),
            cv2.getTrackbarPos("S max", TRACKBAR_WINDOW),
            cv2.getTrackbarPos("V max", TRACKBAR_WINDOW),
        ],
        dtype=np.uint8,
    )
    return lower, upper


def detect_ball(frame) -> tuple[CircleDetection | None, object]:
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    lower, upper = get_hsv_thresholds()
    mask = cv2.inRange(hsv, lower, upper)
    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

    contours, _hierarchy = cv2.findContours(
        mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
    )
    if not contours:
        return None, mask

    best = max(contours, key=cv2.contourArea)
    area = cv2.contourArea(best)
    if area < 80:
        return None, mask

    (x, y), radius = cv2.minEnclosingCircle(best)
    circle_area = np.pi * radius * radius
    circularity = area / circle_area if circle_area > 0 else 0.0
    if radius < 4 or circularity < 0.45:
        return None, mask

    return CircleDetection((int(x), int(y)), int(radius)), mask


def load_player_sprite(path_text: str, size: int):
    require_opencv()
    path = Path(path_text).expanduser()
    if not path.is_file():
        print(f"未找到角色 PNG，回退为圆点绘制: {path}")
        return None

    sprite = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
    if sprite is None:
        print(f"角色 PNG 读取失败，回退为圆点绘制: {path}")
        return None
    if sprite.ndim != 3:
        print(f"角色 PNG 通道异常，回退为圆点绘制: {path}")
        return None
    if sprite.shape[2] == 3:
        # 兼容无 alpha 的 PNG，补满不透明 alpha。
        alpha = np.full((sprite.shape[0], sprite.shape[1], 1), 255, dtype=np.uint8)
        sprite = np.concatenate([sprite, alpha], axis=2)
    if sprite.shape[2] != 4:
        print(f"角色 PNG 必须是 RGB/RGBA，回退为圆点绘制: {path}")
        return None

    target_size = max(16, int(size))
    sprite = cv2.resize(
        sprite, (target_size, target_size), interpolation=cv2.INTER_AREA
    )
    return sprite


def blend_sprite_rgba(frame, sprite, center_xy: tuple[int, int]) -> None:
    if sprite is None:
        return
    fh, fw = frame.shape[:2]
    sh, sw = sprite.shape[:2]
    cx, cy = center_xy
    x1 = cx - sw // 2
    y1 = cy - sh // 2
    x2 = x1 + sw
    y2 = y1 + sh

    clip_x1 = max(0, x1)
    clip_y1 = max(0, y1)
    clip_x2 = min(fw, x2)
    clip_y2 = min(fh, y2)
    if clip_x1 >= clip_x2 or clip_y1 >= clip_y2:
        return

    sx1 = clip_x1 - x1
    sy1 = clip_y1 - y1
    sx2 = sx1 + (clip_x2 - clip_x1)
    sy2 = sy1 + (clip_y2 - clip_y1)

    roi = frame[clip_y1:clip_y2, clip_x1:clip_x2]
    spr = sprite[sy1:sy2, sx1:sx2]
    spr_rgb = spr[:, :, :3].astype(np.float32)
    alpha = (spr[:, :, 3:4].astype(np.float32) / 255.0).clip(0.0, 1.0)
    roi_float = roi.astype(np.float32)
    blended = alpha * spr_rgb + (1.0 - alpha) * roi_float
    frame[clip_y1:clip_y2, clip_x1:clip_x2] = blended.astype(np.uint8)


def init_game_state(
    frame_width: int, frame_height: int, hp: int, now: float, roi: RoiRect
) -> GameState:
    center_x = (roi.left + roi.right) // 2
    center_y = (roi.top + roi.bottom) // 2
    return GameState(
        player_x=float(center_x),
        player_y=float(center_y),
        player_vy=0.0,
        score=0.0,
        hp=hp,
        chase_target_xy=None,
        last_chase_time=now,
        last_hit_time=-999.0,
        hit_flash_until=0.0,
        warning_flash_until=0.0,
        obstacle_spawn_time=now,
        obstacles=[],
        result_logged=False,
        game_over=False,
    )


def update_game_state(
    state: GameState,
    dt: float,
    now: float,
    frame_width: int,
    frame_height: int,
    roi: RoiRect,
    jetpack_on: bool,
    move_axis: float,
    profile: dict[str, float],
    gravity: float,
    jetpack_thrust: float,
    move_speed: float,
) -> None:
    if state.game_over:
        return

    ground_y = roi.bottom
    top_y = roi.top
    player_half = 14

    # Jetpack mode: hold space to continuously generate upward acceleration.
    net_acc = gravity - (jetpack_thrust if jetpack_on else 0.0)
    state.player_vy += net_acc * dt
    state.player_vy = clamp(state.player_vy, -500.0, 700.0)
    state.player_y += state.player_vy * dt
    if state.player_y > ground_y:
        state.player_y = float(ground_y)
        state.player_vy = 0.0
    if state.player_y < top_y:
        state.player_y = float(top_y)
        state.player_vy = 0.0

    state.player_x += move_axis * move_speed * dt
    state.player_x = clamp(
        state.player_x, float(roi.left + player_half), float(roi.right - player_half)
    )

    spawn_interval = profile["spawn_interval"]
    obstacle_speed = profile["obstacle_speed"]
    if now - state.obstacle_spawn_time >= spawn_interval:
        height = random.randint(24, 56)
        width = random.randint(14, 22)
        obstacle = Obstacle(
            x=float(roi.right + 10),
            y=float(ground_y - height),
            width=width,
            height=height,
            speed=obstacle_speed,
        )
        state.obstacles.append(obstacle)
        state.obstacle_spawn_time = now

    survivors: list[Obstacle] = []
    for obstacle in state.obstacles:
        obstacle.x -= obstacle.speed * dt
        if obstacle.x + obstacle.width >= 0:
            survivors.append(obstacle)
    state.obstacles = survivors

    player_left = int(state.player_x) - player_half
    player_right = int(state.player_x) + player_half
    player_top = int(state.player_y) - player_half
    player_bottom = int(state.player_y) + player_half
    for obstacle in state.obstacles:
        o_left = int(obstacle.x)
        o_right = int(obstacle.x + obstacle.width)
        o_top = int(obstacle.y)
        o_bottom = int(obstacle.y + obstacle.height)
        overlap = not (
            player_right < o_left
            or player_left > o_right
            or player_bottom < o_top
            or player_top > o_bottom
        )
        if overlap:
            state.hp = 0
            state.hit_flash_until = now + 0.25
            state.last_hit_time = now
            state.obstacles.clear()
            state.game_over = True
            break

    state.score += dt


def update_chase_target(
    state: GameState, now: float, chase_interval: float
) -> tuple[tuple[int, int] | None, bool]:
    if state.game_over:
        return state.chase_target_xy, False

    live_target_xy = (int(state.player_x), int(state.player_y))
    updated = False
    if (
        state.chase_target_xy is None
        or chase_interval <= 0.0
        or now - state.last_chase_time >= chase_interval
    ):
        # Sample current live target into a delayed target every chase_interval.
        state.chase_target_xy = live_target_xy
        state.last_chase_time = now
        updated = True
    return state.chase_target_xy, updated


def handle_ball_hit_player(
    state: GameState,
    ball: CircleDetection | None,
    now: float,
    attack_radius: float,
    hit_cooldown: float,
) -> None:
    if state.game_over or ball is None:
        return
    if now - state.last_hit_time < hit_cooldown:
        return

    dx = float(ball.center[0]) - state.player_x
    dy = float(ball.center[1]) - state.player_y
    if math.hypot(dx, dy) <= attack_radius:
        state.hp = 0
        state.last_hit_time = now
        state.hit_flash_until = now + 0.35
        state.game_over = True


def draw_game_overlay(
    frame,
    state: GameState,
    roi: RoiRect,
    player_name: str,
    leaderboard_rows: list[dict] | None,
    chase_interval: float,
    attack_radius: float,
    player_sprite=None,
) -> None:
    height, width = frame.shape[:2]
    ground_y = roi.bottom

    cv2.rectangle(frame, (roi.left, roi.top), (roi.right, roi.bottom), (120, 120, 120), 2)
    cv2.line(frame, (roi.left, ground_y), (roi.right, ground_y), (90, 90, 90), 2)

    for obstacle in state.obstacles:
        p1 = (int(obstacle.x), int(obstacle.y))
        p2 = (int(obstacle.x + obstacle.width), int(obstacle.y + obstacle.height))
        cv2.rectangle(frame, p1, p2, (40, 90, 255), -1)

    player_center = (int(state.player_x), int(state.player_y))
    player_color = (
        (0, 230, 255) if time.monotonic() > state.hit_flash_until else (0, 60, 255)
    )
    if player_sprite is not None:
        blend_sprite_rgba(frame, player_sprite, player_center)
    else:
        cv2.circle(frame, player_center, 10, player_color, -1)
    cv2.circle(frame, player_center, int(attack_radius), (0, 180, 255), 1)

    chase_text = "continuous" if chase_interval <= 0 else f"{chase_interval:.2f}s"
    cv2.putText(
        frame,
        f"GAME player:{player_name} survive:{state.score:.1f}s lock:{chase_text}",
        (12, 58),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.58,
        (255, 255, 255),
        2,
        cv2.LINE_AA,
    )
    if (
        time.monotonic() <= state.warning_flash_until
        and int(time.monotonic() * 12) % 2 == 0
    ):
        cv2.putText(
            frame,
            "WARNING",
            (max(12, width // 2 - 80), 88),
            cv2.FONT_HERSHEY_SIMPLEX,
            1.05,
            (0, 0, 255),
            3,
            cv2.LINE_AA,
        )
    if state.game_over:
        cv2.putText(
            frame,
            "GAME OVER (enter new name and press ENTER)",
            (max(12, width // 2 - 230), max(40, height // 2)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.9,
            (20, 20, 255),
            2,
            cv2.LINE_AA,
        )
        top_rows = (leaderboard_rows or [])[:LEADERBOARD_SHOW_TOP]
        panel_x = max(12, width - 360)
        panel_y = 110
        cv2.putText(
            frame,
            f"TOP {LEADERBOARD_SHOW_TOP} LEADERBOARD",
            (panel_x, panel_y),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.62,
            (0, 220, 255),
            2,
            cv2.LINE_AA,
        )
        if not top_rows:
            cv2.putText(
                frame,
                "No records yet",
                (panel_x, panel_y + 26),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.52,
                (220, 220, 220),
                1,
                cv2.LINE_AA,
            )
        for idx, row in enumerate(top_rows, start=1):
            line = f"{idx:>2}. {row['name']:<10} {row['survive']:.2f}s"
            cv2.putText(
                frame,
                line,
                (panel_x, panel_y + 26 + idx * 22),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.50,
                (240, 240, 240),
                1,
                cv2.LINE_AA,
            )


def draw_detection_overlay(
    frame,
    ball: CircleDetection | None,
    target_xy: tuple[int, int] | None,
    pitch: float,
    roll: float,
    control_enabled: bool,
    game_mode: bool = False,
) -> None:
    if target_xy is not None:
        cv2.drawMarker(
            frame,
            target_xy,
            (0, 0, 255),
            markerType=cv2.MARKER_CROSS,
            markerSize=22,
            thickness=2,
        )
        cv2.putText(
            frame,
            f"target: {target_xy}",
            (target_xy[0] + 8, target_xy[1] - 8),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (0, 0, 255),
            1,
            cv2.LINE_AA,
        )

    if ball is not None:
        cv2.circle(frame, ball.center, ball.radius, (0, 255, 0), 2)
        cv2.circle(frame, ball.center, 3, (0, 255, 0), -1)
        cv2.putText(
            frame,
            f"ball: {ball.center}",
            (ball.center[0] + 8, ball.center[1] + 18),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (0, 255, 0),
            1,
            cv2.LINE_AA,
        )

    state = "ON" if control_enabled else "OFF"
    cv2.putText(
        frame,
        f"control:{state} pitch:{pitch:+.2f} roll:{roll:+.2f}",
        (12, 28),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.7,
        (30, 220, 255),
        2,
        cv2.LINE_AA,
    )
    hint_text = (
        "click=set target  r=reset PID  q=quit"
        if game_mode
        else "click=set target  space=control  r=reset PID  q=quit"
    )
    cv2.putText(
        frame,
        hint_text,
        (12, frame.shape[0] - 14),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.55,
        (255, 255, 255),
        1,
        cv2.LINE_AA,
    )
    if game_mode:
        cv2.putText(
            frame,
            "game key: hold space=up  A/D=move  c=control on/off",
            (12, frame.shape[0] - 38),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (255, 255, 255),
            1,
            cv2.LINE_AA,
        )


def draw_name_entry_overlay(frame, current_text: str) -> None:
    height, width = frame.shape[:2]
    panel_w = min(700, max(420, width - 80))
    panel_h = 180
    x1 = max(20, (width - panel_w) // 2)
    y1 = max(20, (height - panel_h) // 2)
    x2 = x1 + panel_w
    y2 = y1 + panel_h

    overlay = frame.copy()
    cv2.rectangle(overlay, (x1, y1), (x2, y2), (18, 18, 18), -1)
    cv2.addWeighted(overlay, 0.72, frame, 0.28, 0.0, frame)
    cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 220, 255), 2)

    cv2.putText(
        frame,
        "ENTER PLAYER NAME",
        (x1 + 22, y1 + 44),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.9,
        (0, 220, 255),
        2,
        cv2.LINE_AA,
    )
    shown = current_text if current_text else "_"
    cv2.putText(
        frame,
        shown,
        (x1 + 24, y1 + 92),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.95,
        (240, 240, 240),
        2,
        cv2.LINE_AA,
    )
    cv2.putText(
        frame,
        "Type name, ENTER to start, BACKSPACE to delete",
        (x1 + 24, y1 + 132),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.56,
        (210, 210, 210),
        1,
        cv2.LINE_AA,
    )


def build_packet_for_pose(
    library, pose: Iterable[float]
) -> tuple[int, list[float], bytes]:
    ret, motor_angles = solve_inverse(library, pose)
    validate_solution(ret, motor_angles)
    packet = build_serial_packet(motor_angles)
    return ret, motor_angles, packet


def send_pose_if_ready(library, pose: Iterable[float], ser, dry_run: bool) -> None:
    ret, motor_angles, packet = build_packet_for_pose(library, pose)
    if dry_run:
        print_result(pose, ret, motor_angles, packet)
    elif ser is not None:
        send_packet(ser, packet, pose)


def validate_solution(ret: int, motor_angles: list[float]) -> None:
    if ret == 0:
        raise ValueError("反解失败，DLL 返回值为 0")
    if any(angle == -360 for angle in motor_angles):
        raise ValueError("反解失败，至少一个电机角度为 -360")


def parse_pose_text(text: str) -> tuple[float, float, float, float, float, float]:
    normalized = text.replace(",", " ")
    parts = [item for item in normalized.split() if item]
    if len(parts) != 6:
        raise ValueError("请输入 6 个数值：XP YP ZP YAW PITCH ROLL")
    return tuple(float(item) for item in parts)


def handle_pose(library, pose: Iterable[float], ser) -> None:
    ret, motor_angles = solve_inverse(library, pose)
    validate_solution(ret, motor_angles)
    packet = build_serial_packet(motor_angles)
    print_result(pose, ret, motor_angles, packet)
    if ser is not None:
        send_packet(ser, packet)


def interactive_loop(library, ser) -> None:
    print("请输入目标位姿，格式为：XP YP ZP YAW PITCH ROLL")
    print("示例: 10 0 181 0 0 0")
    print("输入 q 退出。")

    while True:
        raw = input("> ").strip()
        if raw.lower() in {"q", "quit", "exit"}:
            break
        if not raw:
            continue

        try:
            pose = parse_pose_text(raw)
            handle_pose(library, pose, ser)
        except Exception as exc:
            print(f"处理失败: {exc}")


def visual_servo_loop(library, ser, args) -> None:
    require_opencv()
    camera_source = int(args.camera) if str(args.camera).isdigit() else args.camera
    cap = cv2.VideoCapture(camera_source)
    if hasattr(cv2, "CAP_PROP_BUFFERSIZE"):
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    if not cap.isOpened():
        raise RuntimeError(f"无法打开摄像头/视频源: {args.camera}")

    create_hsv_trackbars()
    cv2.namedWindow(VISION_WINDOW, cv2.WINDOW_NORMAL)
    if DEFAULT_SHOW_MASK_WINDOW:
        cv2.namedWindow("Ball Mask", cv2.WINDOW_NORMAL)

    target_xy = tuple(args.target) if args.target is not None else None
    control_enabled = args.auto_start
    pitch = 0.0
    roll = 0.0
    last_pid_time = time.monotonic()
    last_ball_seen_time = -999.0
    last_valid_pitch = 0.0
    last_valid_roll = 0.0
    now = time.monotonic()
    base_pose = tuple(args.base_pose)
    pid_x = PixelPidController(
        args.kp, args.ki, args.kd, args.output_limit, args.deadzone
    )
    pid_y = PixelPidController(
        args.kp, args.ki, args.kd, args.output_limit, args.deadzone
    )
    gameplay_profile = DEFAULT_GAMEPLAY
    initial_chase_interval = (
        args.chase_interval
        if args.chase_interval is not None
        else float(DEFAULT_DYNAMIC_CHASE["initial_interval"])
    )
    chase_interval = initial_chase_interval
    game_state: GameState | None = None
    last_space_input_time = -999.0
    last_left_input_time = -999.0
    last_right_input_time = -999.0
    game_mode = args.game_mode
    player_sprite = None
    window_size_applied = False
    serial_sender: AsyncSerialSender | None = None
    if ser is not None and not args.dry_run and USE_ASYNC_SERIAL_SENDER:
        serial_sender = AsyncSerialSender(ser, args.send_interval)
        serial_sender.start()
    if game_mode:
        player_sprite = load_player_sprite(args.player_sprite, args.player_sprite_size)
    player_name = normalize_player_name(args.player_name) if args.player_name else ""
    name_input_buffer = player_name
    name_entry_active = game_mode and not bool(player_name)
    game_started = (not game_mode) or (not name_entry_active)
    leaderboard_rows = load_leaderboard(LEADERBOARD_FILE)

    def on_mouse(event, x, y, _flags, _param) -> None:
        nonlocal target_xy
        if game_mode:
            return
        if event == cv2.EVENT_LBUTTONDOWN:
            target_xy = (x, y)
            pid_x.reset()
            pid_y.reset()
            print(f"目标像素已更新: {target_xy}")

    cv2.setMouseCallback(VISION_WINDOW, on_mouse)

    print("视觉伺服已启动：左键点击目标点，r 重置 PID，q/ESC 退出。")
    if args.game_mode:
        print("游戏模式已开启：按住 space 上升，A/D 左右移动，c 启停控制。")
        print(
            "动态难度：每"
            f"{DEFAULT_DYNAMIC_CHASE['step_every_seconds']:.0f}s "
            f"锁定间隔减少 {DEFAULT_DYNAMIC_CHASE['decrease_per_step']:.2f}s"
        )
        if name_entry_active:
            print("请在画面输入玩家名并按回车开始。")
    else:
        print("普通模式：space 启停控制。")
    print("HSV 阈值可在单独窗口拖动；如果 pitch/roll 方向反了，调整 --pitch-sign 或 --roll-sign。")

    try:
        while True:
            if serial_sender is not None and serial_sender.last_error is not None:
                raise RuntimeError(f"串口发送线程异常: {serial_sender.last_error}")
            ok, frame = cap.read()
            if not ok:
                raise RuntimeError("读取摄像头画面失败")

            frame = rotate_frame_counterclockwise(
                frame, CAMERA_ROTATE_COUNTERCLOCKWISE_DEGREES
            )
            if not window_size_applied:
                display_w, display_h = resolve_display_size(
                    frame.shape[1],
                    frame.shape[0],
                    DISPLAY_TARGET_WIDTH,
                    DISPLAY_TARGET_HEIGHT,
                )
                cv2.resizeWindow(VISION_WINDOW, display_w, display_h)
                if DEFAULT_SHOW_MASK_WINDOW:
                    cv2.resizeWindow("Ball Mask", display_w, display_h)
                window_size_applied = True
            ball, mask = detect_ball(frame)
            now = time.monotonic()
            dt = now - last_pid_time
            last_pid_time = now

            height, width = frame.shape[:2]
            player_roi = resolve_player_roi(width, height)
            if game_mode and game_started and game_state is None:
                game_state = init_game_state(
                    width,
                    height,
                    hp=args.player_hp,
                    now=now,
                    roi=player_roi,
                )

            if game_mode and game_started and game_state is not None:
                chase_interval = compute_dynamic_chase_interval(
                    game_state.score, initial_chase_interval
                )
                # Prefer real-time key states on Windows to avoid segmented movement caused by waitKey repeats.
                jetpack_on = is_windows_key_down(0x20) or (
                    (now - last_space_input_time) <= args.space_hold_grace
                )
                move_left_on = is_windows_key_down(0x41) or (
                    (now - last_left_input_time) <= args.move_hold_grace
                )
                move_right_on = is_windows_key_down(0x44) or (
                    (now - last_right_input_time) <= args.move_hold_grace
                )
                move_axis = (-1.0 if move_left_on else 0.0) + (
                    1.0 if move_right_on else 0.0
                )
                update_game_state(
                    game_state,
                    dt=dt,
                    now=now,
                    frame_width=width,
                    frame_height=height,
                    roi=player_roi,
                    jetpack_on=jetpack_on,
                    move_axis=move_axis,
                    profile=gameplay_profile,
                    gravity=args.gravity,
                    jetpack_thrust=args.jetpack_thrust,
                    move_speed=args.move_speed,
                )
                handle_ball_hit_player(
                    game_state,
                    ball=ball,
                    now=now,
                    attack_radius=args.attack_radius,
                    hit_cooldown=args.hit_cooldown,
                )
                target_xy, target_updated = update_chase_target(
                    game_state, now, chase_interval
                )
                if target_updated:
                    game_state.warning_flash_until = now + args.warning_flash_duration
                if game_state.game_over and not game_state.result_logged:
                    leaderboard_rows = append_leaderboard_record(
                        LEADERBOARD_FILE, player_name, game_state.score
                    )
                    game_state.result_logged = True
            elif target_xy is None:
                target_xy = (width // 2, height // 2)

            should_send = False
            if control_enabled and target_xy is not None and ((not game_mode) or game_started):
                if ball is not None:
                    pitch, roll = pid_pixel_to_pitch_roll(
                        target_xy,
                        ball.center,
                        pid_x,
                        pid_y,
                        dt,
                        pitch_sign=args.pitch_sign,
                        roll_sign=args.roll_sign,
                    )
                    last_valid_pitch = pitch
                    last_valid_roll = roll
                    last_ball_seen_time = now
                    should_send = True
                elif now - last_ball_seen_time <= args.ball_lost_hold:
                    # Keep sending the last valid command for a short time to smooth brief vision dropouts.
                    pitch = last_valid_pitch
                    roll = last_valid_roll
                    should_send = True
                else:
                    pid_x.reset()
                    pid_y.reset()
                    pitch = 0.0
                    roll = 0.0

                if should_send:
                    pose = make_pose(base_pose, pitch, roll)
                    if serial_sender is not None:
                        _ret, _motor_angles, packet = build_packet_for_pose(library, pose)
                        serial_sender.submit(packet, pose)
                    else:
                        send_pose_if_ready(library, pose, ser, args.dry_run)
            elif ball is None:
                pid_x.reset()
                pid_y.reset()
                pitch = 0.0
                roll = 0.0

            if game_mode and game_state is not None:
                draw_game_overlay(
                    frame,
                    game_state,
                    player_roi,
                    player_name=player_name,
                    leaderboard_rows=leaderboard_rows,
                    chase_interval=chase_interval,
                    attack_radius=args.attack_radius,
                    player_sprite=player_sprite,
                )
            if game_mode and name_entry_active:
                draw_name_entry_overlay(frame, name_input_buffer)
            draw_detection_overlay(
                frame,
                ball,
                target_xy,
                pitch,
                roll,
                control_enabled,
                game_mode=game_mode,
            )
            cv2.imshow(VISION_WINDOW, frame)
            if DEFAULT_SHOW_MASK_WINDOW:
                cv2.imshow("Ball Mask", mask)

            key = cv2.waitKey(1) & 0xFF
            if (
                game_mode
                and game_state is not None
                and game_state.game_over
                and not name_entry_active
            ):
                name_entry_active = True
                game_started = False
                name_input_buffer = ""
                target_xy = None
                print("本局结束，请输入新玩家名并回车开始下一局。")
            if game_mode and name_entry_active:
                if key in {27, ord("q")}:
                    break
                if key in {13, 10}:  # Enter
                    player_name = normalize_player_name(name_input_buffer or "Player")
                    name_entry_active = False
                    game_started = True
                    game_state = None
                    target_xy = None
                    pid_x.reset()
                    pid_y.reset()
                    pitch = 0.0
                    roll = 0.0
                    print(f"玩家名: {player_name}，游戏开始。")
                elif key in {8, 127}:  # Backspace
                    name_input_buffer = name_input_buffer[:-1]
                elif 32 <= key <= 126 and len(name_input_buffer) < 24:
                    name_input_buffer += chr(key)
                continue
            if key in {ord("q"), 27}:
                break

            if key == ord(" "):
                if game_mode:
                    last_space_input_time = time.monotonic()
                else:
                    control_enabled = not control_enabled
                    pid_x.reset()
                    pid_y.reset()
                    print(f"控制状态: {'开启' if control_enabled else '关闭'}")
            elif key in {ord("a"), ord("A")} and game_mode:
                last_left_input_time = time.monotonic()
            elif key in {ord("d"), ord("D")} and game_mode:
                last_right_input_time = time.monotonic()
            elif key == ord("c") and game_mode:
                control_enabled = not control_enabled
                pid_x.reset()
                pid_y.reset()
                print(f"控制状态: {'开启' if control_enabled else '关闭'}")
            elif key == ord("r"):
                pid_x.reset()
                pid_y.reset()
                pitch = 0.0
                roll = 0.0
                print("PID 已重置")
    finally:
        if serial_sender is not None:
            serial_sender.stop()
        cap.release()
        cv2.destroyAllWindows()


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="6RSS 反解 + 串口发送一体化脚本")
    parser.add_argument(
        "--pose",
        nargs=6,
        type=float,
        metavar=("XP", "YP", "ZP", "YAW", "PITCH", "ROLL"),
        help="一次性输入目标位姿",
    )
    parser.add_argument(
        "--port",
        default=DEFAULT_PORT,
        help=f"串口号，例如 COM3；默认 {DEFAULT_PORT}",
    )
    parser.add_argument(
        "--baud",
        type=int,
        default=DEFAULT_BAUDRATE,
        help=f"串口波特率，默认 {DEFAULT_BAUDRATE}",
    )
    parser.add_argument("--list-ports", action="store_true", help="列出当前可用串口")
    parser.add_argument("--vision", action="store_true", help="启动视觉伺服模式")
    parser.add_argument(
        "--camera",
        default=DEFAULT_CAMERA,
        help=f"摄像头序号或视频路径，默认 {DEFAULT_CAMERA}",
    )
    parser.add_argument(
        "--target",
        nargs=2,
        type=int,
        metavar=("X", "Y"),
        help="初始目标像素坐标；不填时默认使用检测到的场地圆心",
    )
    parser.add_argument(
        "--base-pose",
        nargs=6,
        type=float,
        default=DEFAULT_POSE,
        metavar=("XP", "YP", "ZP", "YAW", "PITCH", "ROLL"),
        help="视觉伺服基础位姿，默认 0 0 181 0 0 0",
    )
    parser.add_argument(
        "--kp", type=float, default=DEFAULT_PIXEL_PID["kp"], help="像素 PID 的 Kp"
    )
    parser.add_argument(
        "--ki", type=float, default=DEFAULT_PIXEL_PID["ki"], help="像素 PID 的 Ki"
    )
    parser.add_argument(
        "--kd", type=float, default=DEFAULT_PIXEL_PID["kd"], help="像素 PID 的 Kd"
    )
    parser.add_argument(
        "--output-limit",
        type=float,
        default=DEFAULT_PIXEL_PID["output_limit"],
        help="单轴 PID 输出限制，单位 deg，最终仍限制在 pitch/roll +-15 deg",
    )
    parser.add_argument(
        "--deadzone",
        type=float,
        default=DEFAULT_PIXEL_PID["deadzone"],
        help="像素误差死区，进入死区后该轴输出为 0",
    )
    parser.add_argument(
        "--send-interval",
        type=float,
        default=DEFAULT_PIXEL_PID["send_interval"],
        help="视觉控制串口发送周期，单位秒（建议 0.02~0.05）",
    )
    parser.add_argument(
        "--ball-lost-hold",
        type=float,
        default=DEFAULT_CONTROL_RESILIENCE["ball_lost_hold"],
        help="短时丢球后继续发送最近有效控制的保持时长(秒)",
    )
    parser.add_argument(
        "--pitch-sign",
        type=float,
        default=DEFAULT_PIXEL_PID["pitch_sign"],
        help="pitch 方向符号，方向反了设为 -1",
    )
    parser.add_argument(
        "--roll-sign",
        type=float,
        default=DEFAULT_PIXEL_PID["roll_sign"],
        help="roll 方向符号，方向反了设为 1",
    )
    parser.add_argument(
        "--auto-start",
        action="store_true",
        help="进入视觉模式后立即开启控制；默认需按空格开启",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="只计算和打印反解结果，不向串口发送",
    )
    parser.add_argument(
        "--no-serial",
        action="store_true",
        help="不打开串口，常用于只调试视觉检测",
    )
    parser.add_argument(
        "--game-mode",
        action="store_true",
        help="开启虚实结合游戏模式（虚拟角色跑酷 + 实球追击）",
    )
    parser.add_argument(
        "--difficulty",
        choices=["easy", "normal", "hard", "insane"],
        default="easy",
        help="已弃用：当前版本使用按时间自动变难",
    )
    parser.add_argument(
        "--chase-interval",
        type=float,
        default=None,
        help="初始锁定间隔(秒)；后续将按动态规则随时间下降",
    )
    parser.add_argument(
        "--attack-radius",
        type=float,
        default=34.0,
        help="小球命中角色的半径阈值(像素)",
    )
    parser.add_argument(
        "--hit-cooldown",
        type=float,
        default=0.8,
        help="角色被小球命中后的无敌时间(秒)",
    )
    parser.add_argument(
        "--player-hp",
        type=int,
        default=5,
        help="游戏模式初始生命值",
    )
    parser.add_argument(
        "--player-x-ratio",
        type=float,
        default=0.28,
        help="角色在画面中的水平比例位置(0~1)",
    )
    parser.add_argument(
        "--player-sprite",
        default=DEFAULT_PLAYER_SPRITE,
        help="角色 PNG 路径（建议透明背景）",
    )
    parser.add_argument(
        "--player-name",
        default=None,
        help="玩家名；不填则启动游戏模式时在终端输入",
    )
    parser.add_argument(
        "--player-sprite-size",
        type=int,
        default=50,
        help="角色 PNG 渲染尺寸（像素）",
    )
    parser.add_argument(
        "--gravity",
        type=float,
        default=DEFAULT_GAME_PHYSICS["gravity"],
        help="角色重力加速度(像素/s^2)",
    )
    parser.add_argument(
        "--jetpack-thrust",
        type=float,
        default=DEFAULT_GAME_PHYSICS["jetpack_thrust"],
        help="按住空格时的喷气推力(像素/s^2)",
    )
    parser.add_argument(
        "--space-hold-grace",
        type=float,
        default=DEFAULT_GAME_PHYSICS["space_hold_grace"],
        help="空格按住判定缓冲(秒)，用于平滑键盘重复间隙",
    )
    parser.add_argument(
        "--move-speed",
        type=float,
        default=DEFAULT_GAME_CONTROL["move_speed"],
        help="角色左右移动速度(像素/s)",
    )
    parser.add_argument(
        "--move-hold-grace",
        type=float,
        default=DEFAULT_GAME_CONTROL["move_hold_grace"],
        help="A/D 按住判定缓冲(秒)",
    )
    parser.add_argument(
        "--warning-flash-duration",
        type=float,
        default=DEFAULT_GAME_CONTROL["warning_flash_duration"],
        help="目标锁定刷新后 WARNING 闪烁时长(秒)",
    )
    return parser


def apply_direct_run_defaults(args: argparse.Namespace) -> argparse.Namespace:
    """When launched without CLI args, start the default visual-servo workflow."""
    if len(sys.argv) > 1:
        return args

    if DIRECT_RUN_ENABLE_VISION and args.pose is None:
        args.vision = True
    if args.vision and DIRECT_RUN_AUTO_START:
        args.auto_start = True
    return args


def main() -> int:
    parser = build_parser()
    args = parser.parse_args()
    args = apply_direct_run_defaults(args)

    if args.list_ports:
        ports = list_available_ports()
        if not ports:
            print("当前没有检测到可用串口。")
        else:
            print("可用串口列表:")
            for port in ports:
                print(f"  {port.device}  {port.description}")
        if args.pose is None and args.port is None:
            return 0

    try:
        library = load_inverse_library()
    except Exception as exc:
        print(f"加载反解 DLL 失败: {exc}")
        return 1

    port = None if args.no_serial or args.dry_run else args.port or DEFAULT_PORT
    if args.pose is None and not args.vision and port is None:
        try:
            port = choose_port_interactively(DEFAULT_PORT)
        except Exception as exc:
            print(f"选择串口失败: {exc}")
            return 1
    elif args.vision and port is None and not args.no_serial and not args.dry_run:
        try:
            port = choose_port_interactively(DEFAULT_PORT)
        except Exception as exc:
            print(f"选择串口失败: {exc}")
            return 1

    try:
        ser = open_serial_port(port, args.baud)
    except Exception as exc:
        print(f"打开串口失败: {exc}")
        return 1

    try:
        if args.vision:
            visual_servo_loop(library, ser, args)
        elif args.pose is not None:
            handle_pose(library, args.pose, ser)
        else:
            interactive_loop(library, ser)
    except Exception as exc:
        print(f"运行失败: {exc}")
        return 1
    finally:
        if ser is not None:
            ser.close()

    return 0


if __name__ == "__main__":
    sys.exit(main())
