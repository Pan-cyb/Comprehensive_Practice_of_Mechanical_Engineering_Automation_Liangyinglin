from __future__ import annotations

import argparse
import sys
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
DEFAULT_PIXEL_PID = {
    "kp": 0.015,
    "ki": 0.01,
    "kd": 0.01,
    "output_limit": 7.0,
    "deadzone": 4.0,
    "send_interval": 0.08,
    "pitch_sign": 1.0,
    "roll_sign": -1.0,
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


class CircleDetection(NamedTuple):
    center: tuple[int, int]
    radius: int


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



def draw_detection_overlay(
    frame,
    ball: CircleDetection | None,
    target_xy: tuple[int, int] | None,
    pitch: float,
    roll: float,
    control_enabled: bool,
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
    cv2.putText(
        frame,
        "click=set target  space=control  r=reset PID  q=quit",
        (12, frame.shape[0] - 14),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.55,
        (255, 255, 255),
        1,
        cv2.LINE_AA,
    )


def send_pose_if_ready(library, pose: Iterable[float], ser, dry_run: bool) -> None:
    ret, motor_angles = solve_inverse(library, pose)
    validate_solution(ret, motor_angles)
    packet = build_serial_packet(motor_angles)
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

    target_xy = tuple(args.target) if args.target is not None else None
    control_enabled = args.auto_start
    pitch = 0.0
    roll = 0.0
    last_pid_time = time.monotonic()
    last_send_time = 0.0
    base_pose = tuple(args.base_pose)
    pid_x = PixelPidController(args.kp, args.ki, args.kd, args.output_limit, args.deadzone)
    pid_y = PixelPidController(args.kp, args.ki, args.kd, args.output_limit, args.deadzone)

    def on_mouse(event, x, y, _flags, _param) -> None:
        nonlocal target_xy
        if event == cv2.EVENT_LBUTTONDOWN:
            target_xy = (x, y)
            pid_x.reset()
            pid_y.reset()
            print(f"目标像素已更新: {target_xy}")

    cv2.setMouseCallback(VISION_WINDOW, on_mouse)

    print("视觉伺服已启动：左键点击目标点，空格启停控制，r 重置 PID，q/ESC 退出。")
    print("HSV 阈值可在单独窗口拖动；如果 pitch/roll 方向反了，调整 --pitch-sign 或 --roll-sign。")

    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                raise RuntimeError("读取摄像头画面失败")

            frame = rotate_frame_counterclockwise(
                frame, CAMERA_ROTATE_COUNTERCLOCKWISE_DEGREES
            )
            ball, mask = detect_ball(frame)
            now = time.monotonic()
            dt = now - last_pid_time
            last_pid_time = now

            if target_xy is None:
                height, width = frame.shape[:2]
                target_xy = (width // 2, height // 2)

            if control_enabled and ball is not None and target_xy is not None:
                pitch, roll = pid_pixel_to_pitch_roll(
                    target_xy,
                    ball.center,
                    pid_x,
                    pid_y,
                    dt,
                    pitch_sign=args.pitch_sign,
                    roll_sign=args.roll_sign,
                )
                if now - last_send_time >= args.send_interval:
                    pose = make_pose(base_pose, pitch, roll)
                    send_pose_if_ready(library, pose, ser, args.dry_run)
                    last_send_time = now
            elif ball is None:
                pid_x.reset()
                pid_y.reset()
                pitch = 0.0
                roll = 0.0

            draw_detection_overlay(
                frame, ball, target_xy, pitch, roll, control_enabled
            )
            cv2.imshow(VISION_WINDOW, frame)
            if DEFAULT_SHOW_MASK_WINDOW:
                cv2.imshow("Ball Mask", mask)

            key = cv2.waitKey(1) & 0xFF
            if key in {ord("q"), 27}:
                break
            if key == ord(" "):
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
        help=f"?????? COM3??????? {DEFAULT_PORT}",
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
        help=f"??????????????? {DEFAULT_CAMERA}",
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
        "--kp", type=float, default=DEFAULT_PIXEL_PID["kp"], help="?? PID ? Kp"
    )
    parser.add_argument(
        "--ki", type=float, default=DEFAULT_PIXEL_PID["ki"], help="?? PID ? Ki"
    )
    parser.add_argument(
        "--kd", type=float, default=DEFAULT_PIXEL_PID["kd"], help="?? PID ? Kd"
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
        help="视觉控制串口发送周期，单位秒",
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
