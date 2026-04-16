from __future__ import annotations

import argparse
import threading
import sys
import time
from ctypes import POINTER, c_double, c_int, cdll, pointer
from pathlib import Path
from typing import Iterable

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None

try:
    import cv2
except ImportError:
    cv2 = None


CHANNEL_COUNT = 6
SEGMENT_WIDTH = 6
PACKET_LENGTH = 43
DEFAULT_BAUDRATE = 115200
DEFAULT_TIMEOUT = 1.0
DEFAULT_PORT: str | None = None  # 例如 "COM3"
DEFAULT_CAMERA = "0"
CAMERA_ROTATE_COUNTERCLOCKWISE_DEGREES = 8.0
CAMERA_PREVIEW_WINDOW = "Reset Camera"

REPO_ROOT = Path(__file__).resolve().parents[2]
DLL_PATH = (
    REPO_ROOT
    / "实验平台资料"
    / "舵机驱动6自由度并联机器人"
    / "调用6RSS反解动态链接库"
    / "Python方式"
    / "RSS6RBT_InverseDLL.dll"
)


def require_opencv() -> None:
    if cv2 is None:
        raise RuntimeError("camera preview requires opencv-python")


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


def preview_camera(
    camera_source=DEFAULT_CAMERA,
    stop_event: threading.Event | None = None,
) -> None:
    require_opencv()
    source = int(camera_source) if str(camera_source).isdigit() else camera_source
    cap = cv2.VideoCapture(source)
    if hasattr(cv2, "CAP_PROP_BUFFERSIZE"):
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    if not cap.isOpened():
        raise RuntimeError(f"cannot open camera/video source: {camera_source}")

    cv2.namedWindow(CAMERA_PREVIEW_WINDOW, cv2.WINDOW_NORMAL)
    print(
        f"camera preview started: rotate CCW {CAMERA_ROTATE_COUNTERCLOCKWISE_DEGREES} deg, press q/ESC to exit preview"
    )
    try:
        while stop_event is None or not stop_event.is_set():
            ok, frame = cap.read()
            if not ok:
                raise RuntimeError("failed to read camera frame")
            frame = rotate_frame_counterclockwise(
                frame, CAMERA_ROTATE_COUNTERCLOCKWISE_DEGREES
            )
            cv2.imshow(CAMERA_PREVIEW_WINDOW, frame)
            key = cv2.waitKey(1) & 0xFF
            if key in {ord("q"), 27}:
                if stop_event is not None:
                    stop_event.set()
                break
    finally:
        cap.release()
        cv2.destroyWindow(CAMERA_PREVIEW_WINDOW)


def start_camera_preview_thread(camera_source=DEFAULT_CAMERA):
    stop_event = threading.Event()
    error_holder: list[BaseException] = []

    def runner() -> None:
        try:
            preview_camera(camera_source, stop_event)
        except BaseException as exc:
            error_holder.append(exc)
            stop_event.set()

    thread = threading.Thread(target=runner, name="reset-camera-preview", daemon=True)
    thread.start()
    return stop_event, thread, error_holder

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


def send_packet(ser, packet: bytes) -> None:
    ser.reset_input_buffer()
    ser.write(packet)
    ser.flush()
    print(f"已发送 {len(packet)} 字节到串口 {ser.port}")
    time.sleep(0.2)
    if ser.in_waiting:
        ack = ser.read(ser.in_waiting)
        print("下位机回显:", ack.decode("ascii", errors="replace"))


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


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="6RSS 反解 + 串口发送一体化脚本")
    parser.add_argument(
        "--pose",
        nargs=6,
        type=float,
        metavar=("XP", "YP", "ZP", "YAW", "PITCH", "ROLL"),
        help="一次性输入目标位姿",
    )
    parser.add_argument("--port", help="串口号，例如 COM3")
    parser.add_argument(
        "--baud",
        type=int,
        default=DEFAULT_BAUDRATE,
        help=f"串口波特率，默认 {DEFAULT_BAUDRATE}",
    )
    parser.add_argument("--list-ports", action="store_true", help="列出当前可用串口")
    parser.add_argument(
        "--camera-preview",
        action="store_true",
        help="open camera preview and rotate it counterclockwise using the top config angle",
    )
    return parser


def main() -> int:
    parser = build_parser()
    args = parser.parse_args()
    preview_stop_event = None
    preview_thread = None
    preview_errors: list[BaseException] | None = None
    if args.camera_preview:
        try:
            preview_stop_event, preview_thread, preview_errors = start_camera_preview_thread(
                DEFAULT_CAMERA
            )
        except Exception as exc:
            print(f"camera preview failed: {exc}")
            return 1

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

    port = args.port or DEFAULT_PORT
    if args.pose is None and port is None:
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
        if args.pose is not None:
            handle_pose(library, args.pose, ser)
        else:
            interactive_loop(library, ser)
        if preview_errors:
            raise preview_errors[0]
    except Exception as exc:
        print(f"??????: {exc}")
        return 1
    finally:
        if preview_stop_event is not None:
            preview_stop_event.set()
        if preview_thread is not None:
            preview_thread.join(timeout=1.0)
        if ser is not None:
            ser.close()

    return 0


if __name__ == "__main__":
    sys.exit(main())
