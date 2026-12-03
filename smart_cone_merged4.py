# 통합 제어 코드: light_control2.py + main_duwon.py
# ============================================================
# 주요 통합 내용:
# 1. HC-12 원격 제어 (START, STOP, EMERGENCY_STOP, TARGET, RETURN, RESUME_RETURN,
#    RESET_DISTANCE, MANUAL 8방향, SPEED 설정), 배터리/거리/전도 상태 전송, 램프 제어 유지
# 2. UGV02 단일 시리얼 수신 스레드 통합:
#    - "T":1001 패킷의 자이로 Z축(gz) 직접 적분 (장애물 회피/복귀 제자리 회전용)
#    - "T":2100 패킷의 엔코더(odl/odr), 배터리, IMU yaw(180도 RETURN_TURN용), 전도(tipped) 처리
#    - "T":2102 목표거리 도착 패킷 처리
# 3. 자율주행(DRIVE, RETURN_DRIVE) 중 초음파 + 카메라 윤곽선 기반 장애물 회피 및 정면 정렬/차선 복귀 FSM
#    - 전방 70cm 이하 감지 시:
#      * 좌/우 초음파 모두 감지 -> 정지 대기
#      * 좌/우 중 한쪽만 감지 -> 반대 방향으로 회피
#      * 좌/우 모두 미감지 -> 카메라 윤곽선 좌/우 여유 공간 비교 후 넓은 쪽으로 회피
# 4. 포트 충돌 방지: 초음파 아두이노(ULTRASONIC_PORT)와 램프 아두이노(LAMP_PORT) 포트 분리
# 5. 장애물 회피 FSM 상태별 실시간 엔코더 거리 계산 적용
# ============================================================

import cv2
import time
import threading
import traceback
import math
import json
import os
import serial
import numpy as np
from enum import Enum, auto

import ugv_control
from lane_detection_ver2 import LaneTracker, lane_edges, draw_result
from light_control import LightControl
from ultrasonic_reader import UltrasonicReader

# ============================================================
# SETTINGS
# ============================================================

# True : 차선 없이 직진 주행 + 초음파 장애물 회피 알고리즘만 테스트
# False: 실제 인공 도로에서 차선 추종 + 장애물 회피 + HC-12 제어 함께 동작
IGNORE_LANE_MODE = False

# 복귀 주행(RETURN_DRIVE) 중에도 장애물 회피 활성화 여부
AVOID_DURING_RETURN = True

# 장애물 회피 후 RECOVERY_LANE_WAIT에서 5초 이상 차선 미인식 시 동작
# False: 모터 정지 후 IDLE 전환 + 앱으로 LANE_LOST 전송 (HC-12 원격 제어 유지)
# True : 프로그램 전체 종료 (기존 main_duwon.py 동작)
EXIT_ON_RECOVERY_TIMEOUT = False

# UGV 원본 패킷(T:2100 등) 전체 터미널 출력 여부
DEBUG_UGV_RX = False

# False: Jetson의 상태별 엔코더 보정 거리로만 목표거리 도착 판정
#        (장애물 회피 회전 중 ESP32 T:2101/T:2102로 인한 조기 정지 방지)
# True : 기존처럼 ESP32에 T:2101 전송 및 T:2102 도착 패킷 처리 사용
USE_ESP32_TARGET_STOP = False

# 단일 T:2100 패킷당 허용 최대 엔코더 증분(m) (통신 오류/리셋 튐 방어)
MAX_ENCODER_STEP_M = 1.0

# --- 시리얼 포트 설정 (ls /dev/ttyUSB* /dev/ttyACM* 로 확인 후 수정) ---
UGV_PORT = "/dev/ttyACM0"
UGV_BAUD = 115200

HC12_PORT = "/dev/ttyTHS1"
HC12_BAUD = 115200
HC12_FAILSAFE_TIMEOUT_S = 3.0  # heartbeat 0.5s 기준: 3초 미수신 시 fail-safe

ULTRASONIC_PORT = "/dev/ttyUSB0"  # 초음파 센서 아두이노
ULTRASONIC_BAUD = 115200

LAMP_PORT = "/dev/ttyUSB1"  # 램프 제어 아두이노 (초음파 포트와 겹치지 않게 확인)
LAMP_BAUD = 115200

# --- 주행 속도 설정 ---
BASE_SPEED = 0.3  # 자율 차선추종 기본 속도 (m/s)
AVOID_SPEED = 0.25  # 장애물 회피 대각선 전진 속도 (m/s)
PASS_SPEED = 0.40  # 장애물 직진 통과 및 복귀 대각선 속도 (m/s)

# 수동 주행 전용 속도 (앱 슬라이더 SPEED:0.20 ~ 0.50로 변경)
MANUAL_SPEED = 0.30
MANUAL_SPEED_MIN = 0.20
MANUAL_SPEED_MAX = 0.50
MANUAL_INNER_RATIO = 0.50  # 대각선 수동 주행 시 안쪽 바퀴 속도 비율

# --- RETURN (180도 회전 복귀) 설정 ---
RETURN_TURN_TARGET_DEG = 180.0
RETURN_TURN_TOLERANCE_DEG = 3.0
TURN_SLOW_REMAIN_DEG = 25.0
RETURN_DETECT_STABLE_FRAMES = 5  # 180도 회전 후 정지 상태에서 차선 연속 확인 프레임 수

# --- 장애물 회피 자이로 적분 및 제자리 회전 설정 ---
GYRO_LSB_PER_DEG = 16.4  # 16비트 자이로(±2000 deg/s) 표준 계수
GYRO_SIGN = 1.0  # 왼쪽 회전 시 + 증가면 1.0, 반대면 -1.0

TURN_ANGLE_DEG = 20.0  # 회피 회전 목표 각도 (도)
ALIGN_ANGLE_OFFSET_DEG = 0.0  # 정렬 회전 미세 보정 각도 (덜 돌면 +, 더 돌면 -)
RECOVERY_TURN_ANGLE_DEG = 15.0  # 복귀 회전 목표 각도 (도)
TURN_TOLERANCE_DEG = 1.5  # 회전 목표 허용 오차 (도)

DIRECT_TURN_SPEED = 0.28  # 기본 회피/복귀 제자리 회전 바퀴 속도
DIRECT_TURN_SLOW_SPEED = 0.14  # 목표각 근접 시 감속 바퀴 속도
DIRECT_TURN_SLOW_REMAIN_DEG = 8.0

ALIGN_TURN_SPEED = 0.28  # 정렬 회전 시작 바퀴 속도
ALIGN_TURN_SLOW_SPEED = 0.14  # 정렬 목표각 근접 시 감속 바퀴 속도

TURN_TIMEOUT_S = 8.0
IMU_STALE_TIMEOUT_S = 0.35
IMU_NO_MOTION_TIMEOUT_S = 3.0
IMU_MIN_MOTION_DEG = 1.0
IMU_MAX_STEP_DEG = 45.0

# 엔코더 기반 회피 직진/대각선 이동 목표 거리 (m)
AVOID_DIAGONAL_DIST_M = 0.6  # 3. 대각선 전진 목표 거리 (60cm)
AVOID_FORWARD_DIST_M = 1.00  # 5. 직진 통과 목표 거리 (1m)
RECOVERY_DIAGONAL_DIST_M = 0.50  # 6-2. 복귀 대각선 전진 목표 거리 (50cm)
ODOM_STALE_TIMEOUT_S = 1.0

# --- 초음파 / 카메라 / 제어 주기 설정 ---
FRONT_STOP_CM = 70.0  # 전방 초음파 장애물 감지 기준 거리 (cm)
SIDE_OBSTACLE_CM = 50.0  # 좌/우측 초음파 장애물 감지 기준 거리 (cm)
NO_OBSTACLE = -1.0

FRAME_TIMEOUT = 0.5
MAX_CAMERA_FAILURES = 3
CONTROL_PERIOD_S = 0.02
TERMINAL_LOG_INTERVAL_S = 1.0

SHOW_WINDOWS = bool(
    os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")
) and not any(
    os.environ.get(name) for name in ("SSH_CONNECTION", "SSH_CLIENT", "SSH_TTY")
)
LANE_WINDOW = "Smart Cone - Lane Tracking"
CANNY_WINDOW = "Smart Cone - Raw Canny | Lane ROI"


# ============================================================
# FSM STATE & DIRECTION (장애물 회피용)
# ============================================================


class AvoidState(Enum):
    LANE_FOLLOWING = auto()
    AVOID_START_PAUSE = auto()
    AVOID_TURN_OUT = auto()
    AVOID_PAUSE = auto()
    AVOID_DIAGONAL = auto()
    AVOID_DIAGONAL_PAUSE = auto()
    AVOID_ALIGN = auto()
    AVOID_ALIGN_PAUSE = auto()
    AVOID_FORWARD = auto()
    RECOVERY_TURN_IN = auto()
    RECOVERY_TURN_PAUSE = auto()  # 복귀 회전 후 실제 회전각 확정
    RECOVERY_DIAGONAL = auto()  # 복귀 대각선 전진
    RECOVERY_DIAGONAL_PAUSE = auto()  # 대각선 전진 후 정지 및 영점 보정
    RECOVERY_ALIGN = auto()  # 정면 정렬 회전
    RECOVERY_LANE_WAIT = auto()  # 정지 상태에서 차선 인식 대기 (5초 타임아웃)


class AvoidDirection(Enum):
    LEFT = 1
    RIGHT = -1


# ============================================================
# SHARED STATE & LOCKS
# ============================================================

state_lock = threading.Lock()
imu_lock = threading.Lock()
ugv_write_lock = threading.Lock()
hc12_write_lock = threading.Lock()

# 상위 주행 모드: IDLE / MANUAL / DRIVE / RETURN_TURN / RETURN_ALIGN / RETURN_DRIVE
mode = "IDLE"
is_running = True
control_failure = None

last_hc12_rx_time = time.monotonic()
hc12_failsafe_triggered = False
failsafe_resume_mode = None
failsafe_heartbeat_count = 0
FAILSAFE_RESUME_HEARTBEATS = 3

# 시리얼 및 장치 핸들
ugv_serial = None
hc12_serial = None
lamp_serial = None
light = None

# 카메라 / 차선 공유 상태
shared_error = 0.0
lane_detected = False
shared_frame_seq = 0
shared_frame_time = 0.0
shared_camera_time = None

# 수동 주행 바퀴 속도
manual_left_speed = 0.0
manual_right_speed = 0.0

# 엔코더 / 거리 추적 상태 (light_control2 + 상태별 실시간 보정)
current_odl = None
current_odr = None
current_odom_time = None
prev_odl = None
prev_odr = None
start_odl = None
start_odr = None
drive_segment_distance = 0.0
return_accum_distance = 0.0
avoid_diag_angle_deg = TURN_ANGLE_DEG
recovery_diag_angle_deg = RECOVERY_TURN_ANGLE_DEG
stop_pending = False
paused_mission = False
mission_outbound_total = 0.0
return_drive_distance = 0.0
target_distance_m = None

# 180도 복귀(RETURN) 상태 (light_control2)
current_yaw = None
return_turn_start_yaw = None
return_turn_last_yaw = None
return_turn_accum_deg = 0.0
return_turn_direction = 0
return_drive_start_odl = None
return_drive_start_odr = None
align_stable_count = 0
paused_return_mode = None
lane_lost_printed = False
tipped_notified = False

# 자이로 gz 적분 상태 (main_duwon)
shared_gyro_angle = 0.0
shared_gyro_time = None
shared_gyro_seq = 0
gyro_bias = 0.0
bias_collecting = False
bias_samples = []

# 장애물 회피 FSM 상태 및 제어 명령 (main_duwon)
avoid_state = AvoidState.LANE_FOLLOWING
avoid_state_enter_time = time.monotonic()
avoid_direction = AvoidDirection.LEFT
front_obstacle_count = 0
recovery_detect_count = 0

avoid_speed_cmd = 0.0
avoid_angular_override = None
avoid_direct_wheels = None  # (L, R) 설정 시 {"T":1,"L":...,"R":...} 다이렉트 전송
turn_context = None
safety_fault = None


# ============================================================
# LAMP / HC12 / UGV RAW TX HELPERS
# ============================================================


def set_lamp(on):
    """램프 ON/OFF. 아두이노가 없거나 오류가 나도 주행에는 영향 없음."""
    if light is None:
        return
    try:
        for _ in range(3):
            light.on() if on else light.off()
            time.sleep(0.05)
        print(f"[LAMP] {'ON' if on else 'OFF'}", flush=True)
    except Exception as e:
        print("[LAMP 오류]", e, flush=True)


def send_hc12(message):
    if hc12_serial is None:
        return
    if not message.endswith("\n"):
        message += "\n"
    try:
        with hc12_write_lock:
            hc12_serial.write(message.encode("utf-8"))
            hc12_serial.flush()
    except Exception as e:
        print("[HC12 TX 오류]", e, flush=True)


def send_raw_ugv(message):
    if ugv_serial is None:
        return
    if not message.endswith("\n"):
        message += "\n"
    try:
        with ugv_write_lock:
            ugv_serial.write(message.encode("utf-8"))
            ugv_serial.flush()
    except Exception as exc:
        print(
            f"[경고] UGV 다이렉트 시리얼 전송 지연 무시: {type(exc).__name__}: {exc}",
            flush=True,
        )


def send_driving_safe(speed, angular_z):
    if ugv_serial is None:
        return
    try:
        with ugv_write_lock:
            ugv_control.send_driving_command(ugv_serial, speed, angular_z)
    except Exception as serial_exc:
        print(
            f"[경고] UGV 주행 시리얼 전송 지연 무시: {type(serial_exc).__name__}: {serial_exc}",
            flush=True,
        )


def stop_ugv_now():
    send_raw_ugv('{"T":1,"L":0.0,"R":0.0}')


# ============================================================
# STATE-BASED ENCODER DISTANCE SCALE HELPER
# ============================================================


def get_distance_scale_for_avoid_state(cur_avoid_state, diag_angle_deg, rec_angle_deg):
    """
    장애물 회피 FSM 상태별 엔코더 직진 거리 반영 비율:
    - 회전 4구간 및 회전 직후 제동 관성 대기 구간: 0.0 (거리 누적 중지)
    - 회피/복귀 대각선 전진 및 대각선 제동 대기 구간: cos(실제 자이로 회전각)
    - 일반 차선 추종, 회피 시작 제동, 직진 통과 구간: 1.0
    """
    if cur_avoid_state in (
        AvoidState.AVOID_TURN_OUT,
        AvoidState.AVOID_PAUSE,
        AvoidState.AVOID_ALIGN,
        AvoidState.AVOID_ALIGN_PAUSE,
        AvoidState.RECOVERY_TURN_IN,
        AvoidState.RECOVERY_TURN_PAUSE,
        AvoidState.RECOVERY_ALIGN,
        AvoidState.RECOVERY_LANE_WAIT,
    ):
        return 0.0

    if cur_avoid_state in (
        AvoidState.AVOID_DIAGONAL,
        AvoidState.AVOID_DIAGONAL_PAUSE,
    ):
        clamped_deg = min(89.0, max(0.0, abs(diag_angle_deg)))
        return math.cos(math.radians(clamped_deg))

    if cur_avoid_state in (
        AvoidState.RECOVERY_DIAGONAL,
        AvoidState.RECOVERY_DIAGONAL_PAUSE,
    ):
        clamped_deg = min(89.0, max(0.0, abs(rec_angle_deg)))
        return math.cos(math.radians(clamped_deg))

    return 1.0


# ============================================================
# GYRO INTEGRATION & TURN HELPERS (main_duwon)
# ============================================================


def get_gyro_snapshot():
    with imu_lock:
        return shared_gyro_angle, shared_gyro_time, shared_gyro_seq


def get_odom_snapshot():
    with state_lock:
        return current_odl, current_odr, current_odom_time


def measure_encoder_segment_m(start_odom, context_label):
    """
    현재 UGV02 내장 엔코더(odl, odr; 단위 cm)와 시작 시점 엔코더(start_odom)의 차이로
    직진 이동 거리(m)를 계산. 수신 지연/끊김 시 안전 정지 처리.
    """
    odl, odr, stamp = get_odom_snapshot()
    now = time.monotonic()
    if (
        odl is None
        or odr is None
        or stamp is None
        or (now - stamp) > ODOM_STALE_TIMEOUT_S
    ):
        latch_safety_fault(f"{context_label} 중 엔코더(T:2100) 응답 없음")
        return None, start_odom

    if start_odom is None:
        start_odom = (odl, odr)

    start_odl, start_odr = start_odom
    delta_l = odl - start_odl
    delta_r = odr - start_odr
    traveled_m = ((delta_l + delta_r) / 2.0) / 100.0
    return traveled_m, start_odom


def start_bias_calibration():
    global bias_collecting, bias_samples
    with imu_lock:
        bias_samples = []
        bias_collecting = True


def finish_bias_calibration(min_samples=5):
    global bias_collecting, bias_samples, gyro_bias
    with imu_lock:
        bias_collecting = False
        if len(bias_samples) >= min_samples:
            gyro_bias = sum(bias_samples) / len(bias_samples)
        count = len(bias_samples)
        current_bias = gyro_bias
        bias_samples = []
    return current_bias, count


def set_avoid_command(speed, angular_override):
    global avoid_speed_cmd, avoid_angular_override, avoid_direct_wheels
    with state_lock:
        avoid_direct_wheels = None
        avoid_speed_cmd = float(speed)
        avoid_angular_override = (
            None if angular_override is None else float(angular_override)
        )


def set_avoid_direct_wheels(left_speed, right_speed):
    global avoid_speed_cmd, avoid_angular_override, avoid_direct_wheels
    with state_lock:
        avoid_speed_cmd = 0.0
        avoid_angular_override = 0.0
        avoid_direct_wheels = (float(left_speed), float(right_speed))


def force_stop_avoid():
    set_avoid_direct_wheels(0.0, 0.0)


def transition_avoid(new_state):
    global avoid_state, avoid_state_enter_time
    with state_lock:
        avoid_state = new_state
        avoid_state_enter_time = time.monotonic()
    print(f"\n[FSM TRANSITION] -> {new_state.name}", flush=True)


def avoid_state_elapsed():
    with state_lock:
        enter_t = avoid_state_enter_time
    return time.monotonic() - enter_t


def reset_turn():
    global turn_context
    turn_context = None


def reset_avoidance_fsm(clear_fault=False):
    """모드 전환(IDLE/STOP/START/RETURN 등) 시 장애물 회피 FSM 상태 초기화"""
    global avoid_state, avoid_state_enter_time
    global front_obstacle_count, recovery_detect_count
    global avoid_speed_cmd, avoid_angular_override, avoid_direct_wheels
    global turn_context, safety_fault
    global bias_collecting, bias_samples
    global avoid_diag_angle_deg, recovery_diag_angle_deg

    with imu_lock:
        bias_collecting = False
        bias_samples = []

    run_avoidance_fsm.avoid_diag_start_odom = None
    run_avoidance_fsm.avoid_forward_start_odom = None
    run_avoidance_fsm.recovery_diag_start_odom = None
    run_avoidance_fsm.blocked_logged = False

    with state_lock:
        avoid_state = AvoidState.LANE_FOLLOWING
        avoid_state_enter_time = time.monotonic()
        front_obstacle_count = 0
        recovery_detect_count = 0
        avoid_speed_cmd = 0.0
        avoid_angular_override = None
        avoid_direct_wheels = None
        turn_context = None
        avoid_diag_angle_deg = TURN_ANGLE_DEG
        recovery_diag_angle_deg = RECOVERY_TURN_ANGLE_DEG
        if clear_fault:
            safety_fault = None


def latch_safety_fault(reason):
    global safety_fault, mode
    triggered = False
    with state_lock:
        if safety_fault is None:
            safety_fault = reason
            mode = "IDLE"
            triggered = True
    force_stop_avoid()
    stop_ugv_now()
    if triggered:
        print(
            f"[SAFETY STOP] {reason}; STOP 또는 EMERGENCY_STOP 후 재시작하세요",
            flush=True,
        )
        send_hc12("EMERGENCY")


def turn_watchdog_reason(now):
    ctx = turn_context
    if ctx is None:
        return None
    _, stamp, _ = get_gyro_snapshot()
    if stamp is None or now - stamp > IMU_STALE_TIMEOUT_S:
        return "Gyro feedback missing/stale"
    if now - ctx["started"] >= TURN_TIMEOUT_S:
        return "Gyro turn timeout"
    if now - ctx["last_motion"] >= IMU_NO_MOTION_TIMEOUT_S:
        return "Gyro angle not changing during turn"
    return None


def compute_direct_wheel_turn(
    direction_sign,
    remaining_deg,
    max_speed=DIRECT_TURN_SPEED,
    slow_speed=DIRECT_TURN_SLOW_SPEED,
):
    """
    제자리 회전 부호 규칙:
    LEFT (+1): L = -speed, R = +speed
    RIGHT (-1): L = +speed, R = -speed
    """
    speed = slow_speed if remaining_deg <= DIRECT_TURN_SLOW_REMAIN_DEG else max_speed
    if direction_sign > 0:
        return -speed, speed
    else:
        return speed, -speed


def run_direct_gyro_turn(
    command_direction,
    next_state,
    target_angle_deg=TURN_ANGLE_DEG,
    max_speed=DIRECT_TURN_SPEED,
    slow_speed=DIRECT_TURN_SLOW_SPEED,
):
    """자이로 Z축 적분 각도 기반 다이렉트 바퀴 회전"""
    global turn_context
    now = time.monotonic()
    angle, stamp, seq = get_gyro_snapshot()
    if stamp is None or now - stamp > IMU_STALE_TIMEOUT_S:
        latch_safety_fault("Cannot start/continue turn without fresh Gyro data")
        return False

    if turn_context is None:
        turn_context = {
            "started": now,
            "start_angle": angle,
            "last_angle": angle,
            "last_seq": seq,
            "motion_anchor": 0.0,
            "last_motion": now,
            "direction": command_direction,
        }
        print(
            f"[GYRO TURN START] angle={angle:.2f} deg, target={target_angle_deg:.1f} deg, dir={command_direction}",
            flush=True,
        )

    ctx = turn_context
    if ctx["direction"] != command_direction:
        latch_safety_fault("Unexpected turn direction change")
        return False

    if seq != ctx["last_seq"]:
        step_delta = abs(angle - ctx["last_angle"])
        if step_delta > IMU_MAX_STEP_DEG:
            latch_safety_fault(f"Gyro discontinuity: {step_delta:.1f} deg/sample")
            return False
        ctx["last_angle"], ctx["last_seq"] = angle, seq

    turned_deg = (angle - ctx["start_angle"]) * command_direction
    if abs(turned_deg - ctx["motion_anchor"]) >= IMU_MIN_MOTION_DEG:
        ctx["last_motion"] = now
        ctx["motion_anchor"] = turned_deg

    remaining = max(0.0, target_angle_deg - turned_deg)
    if remaining <= TURN_TOLERANCE_DEG:
        force_stop_avoid()
        print(
            f"[GYRO TURN DONE] turned={turned_deg:.2f} deg (target={target_angle_deg:.1f} deg)",
            flush=True,
        )
        reset_turn()
        transition_avoid(next_state)
        return True

    reason = turn_watchdog_reason(now)
    if reason:
        latch_safety_fault(reason)
        return False

    left_wheel, right_wheel = compute_direct_wheel_turn(
        command_direction,
        remaining,
        max_speed=max_speed,
        slow_speed=slow_speed,
    )
    set_avoid_direct_wheels(left_wheel, right_wheel)
    return False


# ============================================================
# HC-12 COMMAND THREAD (light_control2)
# ============================================================


def hc12_thread_task():
    global mode
    global MANUAL_SPEED
    global manual_left_speed
    global manual_right_speed

    global last_hc12_rx_time
    global hc12_failsafe_triggered
    global failsafe_resume_mode
    global failsafe_heartbeat_count
    global avoid_state_enter_time
    global turn_context

    global start_odl
    global start_odr
    global drive_segment_distance
    global return_accum_distance
    global stop_pending
    global paused_mission
    global mission_outbound_total
    global return_drive_distance
    global target_distance_m

    global return_turn_start_yaw
    global return_turn_last_yaw
    global return_turn_accum_deg
    global return_turn_direction
    global align_stable_count
    global paused_return_mode
    global return_drive_start_odl
    global return_drive_start_odr

    buffer = ""
    print("[알림] HC-12 명령 수신 스레드 시작", flush=True)

    while is_running:
        try:
            if hc12_serial is None:
                time.sleep(0.05)
                continue

            if not hc12_serial.in_waiting:
                time.sleep(0.005)
                continue

            raw = hc12_serial.read(hc12_serial.in_waiting)
            text = raw.decode("utf-8", errors="ignore")

            for ch in text:
                if ch == "\n":
                    cmd = buffer.strip()
                    buffer = ""

                    if not cmd:
                        continue

                    # HC-12에서 정상 데이터가 들어온 시각 갱신
                    last_hc12_rx_time = time.monotonic()

                    # ==================================================
                    # HEARTBEAT / FAIL-SAFE 자동 복귀
                    # ==================================================
                    if cmd == "HEARTBEAT":
                        if hc12_failsafe_triggered:
                            failsafe_heartbeat_count += 1

                            print(
                                "[FAIL-SAFE 복구]",
                                f"HEARTBEAT {failsafe_heartbeat_count}/{FAILSAFE_RESUME_HEARTBEATS}",
                                flush=True,
                            )

                            if failsafe_heartbeat_count >= FAILSAFE_RESUME_HEARTBEATS:
                                resume_mode = failsafe_resume_mode
                                resume_now = time.monotonic()
                                recovery_status = None
                                arrived_distance = None

                                # 회피 회전 중이었다면 끊겨 있던 시간을 watchdog에 포함하지 않음
                                gyro_angle, _, gyro_seq = get_gyro_snapshot()

                                with state_lock:
                                    # --------------------------------------------------
                                    # 통신이 끊긴 동안 관성으로 이미 목표거리까지
                                    # 도달했다면 다시 출발하지 않고 즉시 완료 처리
                                    # --------------------------------------------------
                                    if (
                                        resume_mode == "DRIVE"
                                        and target_distance_m is not None
                                        and drive_segment_distance >= target_distance_m
                                    ):
                                        arrived_distance = drive_segment_distance
                                        mode = "IDLE"
                                        stop_pending = False
                                        mission_outbound_total += arrived_distance
                                        return_drive_distance = mission_outbound_total
                                        drive_segment_distance = 0.0
                                        paused_mission = False
                                        target_distance_m = None
                                        recovery_status = "ARRIVED"

                                    elif (
                                        resume_mode == "RETURN_DRIVE"
                                        and return_drive_distance > 0
                                        and return_accum_distance
                                        >= return_drive_distance
                                    ):
                                        mode = "IDLE"
                                        start_odl = None
                                        start_odr = None
                                        drive_segment_distance = 0.0
                                        return_accum_distance = 0.0
                                        stop_pending = False
                                        paused_mission = False
                                        mission_outbound_total = 0.0
                                        return_drive_distance = 0.0
                                        target_distance_m = None
                                        return_drive_start_odl = None
                                        return_drive_start_odr = None
                                        paused_return_mode = None
                                        align_stable_count = 0
                                        recovery_status = "RETURNED"

                                    elif resume_mode in (
                                        "DRIVE",
                                        "RETURN_TURN",
                                        "RETURN_ALIGN",
                                        "RETURN_DRIVE",
                                    ):
                                        mode = resume_mode

                                        if (
                                            resume_mode == "RETURN_TURN"
                                            and current_yaw is not None
                                        ):
                                            return_turn_last_yaw = current_yaw

                                        avoid_state_enter_time = resume_now

                                        if turn_context is not None:
                                            turn_context["started"] = resume_now
                                            turn_context["last_motion"] = resume_now
                                            turn_context["last_angle"] = gyro_angle
                                            turn_context["last_seq"] = gyro_seq

                                        recovery_status = (
                                            "DRIVING"
                                            if resume_mode == "DRIVE"
                                            else "RETURNING"
                                        )
                                    else:
                                        mode = "IDLE"
                                        recovery_status = "STOPPED"

                                    failsafe_resume_mode = None

                                hc12_failsafe_triggered = False
                                failsafe_heartbeat_count = 0

                                if recovery_status == "ARRIVED":
                                    stop_ugv_now()
                                    reset_avoidance_fsm()
                                    set_lamp(True)
                                    if arrived_distance is not None:
                                        send_hc12(f"DISTANCE:{arrived_distance:.2f}")
                                    send_hc12("ARRIVED")
                                    print(
                                        "[FAIL-SAFE 복구] 끊긴 동안 목표거리 도달 -> ARRIVED",
                                        flush=True,
                                    )

                                elif recovery_status == "RETURNED":
                                    stop_ugv_now()
                                    reset_avoidance_fsm()
                                    send_hc12("RETURNED")
                                    print(
                                        "[FAIL-SAFE 복구] 끊긴 동안 복귀거리 도달 -> RETURNED",
                                        flush=True,
                                    )

                                elif recovery_status == "DRIVING":
                                    send_hc12("DRIVING")
                                    print(
                                        "[FAIL-SAFE 복구] 통신 정상 -> DRIVE 자동 재개 / DRIVING 재전송",
                                        flush=True,
                                    )

                                elif recovery_status == "RETURNING":
                                    send_hc12("RETURNING")
                                    print(
                                        "[FAIL-SAFE 복구] 통신 정상 ->",
                                        resume_mode,
                                        "자동 재개 / RETURNING 재전송",
                                        flush=True,
                                    )

                                else:
                                    send_hc12("STOPPED")
                                    print(
                                        "[FAIL-SAFE 복구] 통신 정상 -> IDLE 유지",
                                        flush=True,
                                    )
                        else:
                            failsafe_heartbeat_count = 0

                        continue

                    if hc12_failsafe_triggered and (
                        cmd
                        in (
                            "STOP",
                            "EMERGENCY_STOP",
                            "START",
                            "RETURN",
                            "RESUME_RETURN",
                            "RESET_DISTANCE",
                        )
                        or cmd.startswith("MANUAL:")
                    ):
                        hc12_failsafe_triggered = False
                        failsafe_heartbeat_count = 0
                        failsafe_resume_mode = None
                        print(
                            "[FAIL-SAFE] 사용자 명령 수신 -> 자동복귀 대기 취소",
                            flush=True,
                        )

                    print("[HC12 RX]", cmd, flush=True)

                    # ==================================================
                    # EMERGENCY STOP
                    # ==================================================
                    if cmd == "EMERGENCY_STOP":
                        with state_lock:
                            mode = "IDLE"
                            stop_pending = False
                            align_stable_count = 0
                            paused_return_mode = None
                            manual_left_speed = 0.0
                            manual_right_speed = 0.0

                        reset_avoidance_fsm(clear_fault=True)
                        send_raw_ugv('{"T":0}')
                        set_lamp(False)
                        send_hc12("EMERGENCY")
                        print("[비상정지] EMERGENCY STOP", flush=True)
                        continue

                    # ==================================================
                    # STOP
                    # ==================================================
                    if cmd == "STOP":
                        with state_lock:
                            if mode in ("RETURN_TURN", "RETURN_ALIGN", "RETURN_DRIVE"):
                                paused_return_mode = mode
                                stop_pending = False
                                was_returning = True
                            elif mode == "MANUAL":
                                paused_return_mode = None
                                stop_pending = False
                                was_returning = False
                                manual_left_speed = 0.0
                                manual_right_speed = 0.0
                            else:
                                paused_return_mode = None
                                stop_pending = True
                                paused_mission = True
                                was_returning = False

                            mode = "IDLE"
                            align_stable_count = 0

                        reset_avoidance_fsm(clear_fault=True)
                        stop_ugv_now()

                        if was_returning:
                            send_hc12("RETURN_PAUSED")
                            print("[RETURN] 일시정지", flush=True)
                        else:
                            print("[정지] UGV STOP", flush=True)
                            print("[정지] 최종 엔코더 거리 대기", flush=True)
                        continue

                    # ==================================================
                    # SPEED - 수동주행 속도 설정 (예: SPEED:0.30)
                    # ==================================================
                    if cmd.startswith("SPEED:"):
                        try:
                            new_speed = float(cmd.split(":", 1)[1])
                        except ValueError:
                            print("[수동 속도 오류]", cmd, flush=True)
                            send_hc12("ERROR:INVALID_SPEED")
                            continue

                        if not (MANUAL_SPEED_MIN <= new_speed <= MANUAL_SPEED_MAX):
                            print("[수동 속도 오류] 범위 초과:", new_speed, flush=True)
                            send_hc12("ERROR:INVALID_SPEED")
                            continue

                        with state_lock:
                            current_mode = mode
                            if current_mode in (
                                "DRIVE",
                                "RETURN_TURN",
                                "RETURN_ALIGN",
                                "RETURN_DRIVE",
                            ):
                                speed_blocked = True
                            else:
                                speed_blocked = False
                                MANUAL_SPEED = new_speed

                        if speed_blocked:
                            send_hc12("MANUAL_BLOCKED")
                            print("[수동 속도] 자율주행/복귀 중 변경 차단", flush=True)
                        else:
                            send_hc12(f"SPEED:{MANUAL_SPEED:.2f}")
                            print("[수동 속도]", f"{MANUAL_SPEED:.2f}", flush=True)
                        continue

                    # ==================================================
                    # MANUAL - 수동 8방향 주행
                    # ==================================================
                    if cmd.startswith("MANUAL:"):
                        direction = cmd.split(":", 1)[1].strip().upper()

                        with state_lock:
                            current_mode = mode

                        if current_mode in (
                            "DRIVE",
                            "RETURN_TURN",
                            "RETURN_ALIGN",
                            "RETURN_DRIVE",
                        ):
                            send_hc12("MANUAL_BLOCKED")
                            print(
                                "[수동] 자율주행/복귀 중 명령 차단:",
                                direction,
                                flush=True,
                            )
                            continue

                        if direction == "STOP":
                            with state_lock:
                                manual_left_speed = 0.0
                                manual_right_speed = 0.0
                                if mode == "MANUAL":
                                    mode = "IDLE"

                            stop_ugv_now()
                            send_hc12("MANUAL_STOPPED")
                            print("[수동] STOP", flush=True)
                            continue

                        speed = MANUAL_SPEED
                        inner = speed * MANUAL_INNER_RATIO

                        manual_map = {
                            "FORWARD": (speed, speed),
                            "FORWARD_LEFT": (inner, speed),
                            "FORWARD_RIGHT": (speed, inner),
                            "LEFT": (-speed, speed),
                            "RIGHT": (speed, -speed),
                            "BACKWARD": (-speed, -speed),
                            "BACKWARD_LEFT": (-inner, -speed),
                            "BACKWARD_RIGHT": (-speed, -inner),
                        }

                        wheel_speed = manual_map.get(direction)
                        if wheel_speed is None:
                            print("[수동 방향 오류]", direction, flush=True)
                            send_hc12("ERROR:INVALID_MANUAL")
                            continue

                        left_speed, right_speed = wheel_speed
                        with state_lock:
                            manual_left_speed = left_speed
                            manual_right_speed = right_speed
                            mode = "MANUAL"

                        send_hc12(f"MANUAL:{direction}")
                        print(
                            "[수동]",
                            direction,
                            "L=",
                            f"{left_speed:.2f}",
                            "R=",
                            f"{right_speed:.2f}",
                            flush=True,
                        )
                        continue

                    # ==================================================
                    # TARGET
                    # ==================================================
                    if cmd.startswith("TARGET:"):
                        try:
                            distance = float(cmd.split(":", 1)[1])
                            if distance <= 0:
                                print("[오류] INVALID TARGET", flush=True)
                                send_hc12("ERROR:INVALID_TARGET")
                                continue

                            with state_lock:
                                if not paused_mission:
                                    mission_outbound_total = 0.0
                                    return_drive_distance = 0.0
                                start_odl = None
                                start_odr = None
                                drive_segment_distance = 0.0
                                stop_pending = False
                                target_distance_m = distance

                            if USE_ESP32_TARGET_STOP:
                                send_raw_ugv('{"T":2101,"d":' + str(distance) + "}")
                            send_hc12(f"TARGET:{distance:.2f}")
                            print("[목표거리]", f"{distance:.2f} m", flush=True)

                        except ValueError:
                            print("[오류] INVALID TARGET:", cmd, flush=True)
                            send_hc12("ERROR:INVALID_TARGET")
                        continue

                    # ==================================================
                    # START
                    # ==================================================
                    if cmd == "START":
                        reset_avoidance_fsm(clear_fault=True)
                        with state_lock:
                            mode = "DRIVE"
                            stop_pending = False
                            align_stable_count = 0

                        send_hc12("DRIVING")
                        print("[주행] START", flush=True)
                        print("[주행] 카메라 차선추종 + 장애물 회피 시작", flush=True)
                        continue

                    # ==================================================
                    # RETURN
                    # ==================================================
                    if cmd == "RETURN":
                        reset_avoidance_fsm(clear_fault=True)
                        stop_ugv_now()
                        time.sleep(0.2)

                        with state_lock:
                            if current_odl is None or current_odr is None:
                                print("[RETURN 오류] 엔코더 데이터 없음", flush=True)
                                send_hc12("RETURN_ERROR:NO_ODOM")
                                continue

                            if return_drive_distance <= 0:
                                print("[RETURN 오류] 저장된 복귀거리 없음", flush=True)
                                send_hc12("RETURN_ERROR:NO_DISTANCE")
                                continue

                            if current_yaw is None:
                                print("[RETURN 오류] IMU yaw 데이터 없음", flush=True)
                                send_hc12("RETURN_ERROR:NO_YAW")
                                continue

                            return_turn_start_yaw = current_yaw
                            return_turn_last_yaw = current_yaw
                            return_turn_accum_deg = 0.0
                            return_turn_direction = 0
                            align_stable_count = 0
                            paused_return_mode = None
                            mode = "RETURN_TURN"
                            stop_pending = False
                            start_yaw_log = return_turn_start_yaw
                            ret_dist_log = return_drive_distance

                        set_lamp(False)  # [램프] 복귀 시작 → 끄기
                        send_hc12("RETURNING")
                        print("[RETURN] IMU yaw 기준 180도 회전 시작", flush=True)
                        print(
                            "[RETURN] 시작 yaw:", f"{start_yaw_log:.1f} deg", flush=True
                        )
                        print("[RETURN] 복귀거리:", f"{ret_dist_log:.2f} m", flush=True)
                        continue

                    # ==================================================
                    # RESUME RETURN
                    # ==================================================
                    if cmd == "RESUME_RETURN":
                        with state_lock:
                            if paused_return_mode is None:
                                print("[RETURN] 일시정지된 복귀 없음", flush=True)
                                send_hc12("RETURN_ERROR:NO_PAUSED_RETURN")
                                continue

                            resumed_mode = paused_return_mode
                            mode = resumed_mode
                            if mode == "RETURN_TURN" and current_yaw is not None:
                                return_turn_last_yaw = current_yaw
                            paused_return_mode = None
                            stop_pending = False

                        reset_avoidance_fsm(clear_fault=True)
                        send_hc12("RETURNING")
                        print("[RETURN] 복귀 재개:", resumed_mode, flush=True)
                        continue

                    # ==================================================
                    # RESET_DISTANCE
                    # ==================================================
                    if cmd == "RESET_DISTANCE":
                        with state_lock:
                            start_odl = None
                            start_odr = None
                            drive_segment_distance = 0.0
                            return_accum_distance = 0.0
                            mission_outbound_total = 0.0
                            return_drive_distance = 0.0
                            target_distance_m = None
                            paused_mission = False
                            align_stable_count = 0
                            paused_return_mode = None

                        send_hc12("DISTANCE:0.00")
                        print("[거리] RESET", flush=True)
                        continue

                    print("[HC12] UNKNOWN COMMAND:", cmd, flush=True)

                elif ch != "\r":
                    buffer += ch

        except Exception as e:
            print("[HC12 RX 오류]", e, flush=True)
            time.sleep(0.05)


# ============================================================
# UNIFIED UGV TELEMETRY & GYRO THREAD (light_control2 + main_duwon)
# ============================================================


def ugv_receive_thread_task():
    """
    UGV02 단일 시리얼 포트에서 도착하는 모든 패킷을 비차단 버퍼링으로 시간순 처리:
    - "T":1001 (또는 "gz" 포함 패킷): 자이로 Z축 각속도(gz) 적분 (장애물 회피 회전용)
    - "T":2100: 엔코더(odl/odr), 배터리, IMU yaw(180도 RETURN용), 전도(tipped) 처리
    - "T":2102: 목표거리 도착 처리
    """
    global mode
    global current_odl, current_odr, current_odom_time
    global prev_odl, prev_odr
    global start_odl, start_odr
    global drive_segment_distance, return_accum_distance
    global stop_pending, paused_mission
    global mission_outbound_total, return_drive_distance, target_distance_m
    global return_drive_start_odl, return_drive_start_odr
    global paused_return_mode, align_stable_count
    global current_yaw, return_turn_last_yaw, return_turn_accum_deg, return_turn_direction
    global tipped_notified
    global shared_gyro_angle, shared_gyro_time, shared_gyro_seq
    global hc12_failsafe_triggered, failsafe_resume_mode, failsafe_heartbeat_count

    print(
        "[알림] 통합 UGV 수신 스레드 시작 (T:1001 자이로 + T:2100/2102 오도메트리)",
        flush=True,
    )

    buffer = ""
    last_gz_time = None
    last_battery_send_time = 0.0

    while is_running:
        try:
            if ugv_serial is None:
                time.sleep(0.05)
                continue

            waiting = ugv_serial.in_waiting
            if waiting <= 0:
                time.sleep(0.005)
                continue

            buffer += ugv_serial.read(waiting).decode("utf-8", errors="ignore")
            lines = buffer.split("\n")
            buffer = lines[-1][-8192:]

            for line in lines[:-1]:
                line = line.strip()
                if not line:
                    continue

                # ========================================================
                # 1. 자이로 각속도(gz) 패킷 처리 ("T":1001 등)
                # ========================================================
                if '"gz"' in line:
                    try:
                        packet = json.loads(line)
                        if isinstance(packet, dict) and "gz" in packet:
                            raw_gz = float(packet["gz"])
                            if math.isfinite(raw_gz):
                                now_mono = time.monotonic()
                                with imu_lock:
                                    if bias_collecting:
                                        bias_samples.append(raw_gz)
                                    elif last_gz_time is not None:
                                        dt = now_mono - last_gz_time
                                        if 0.0 < dt <= 0.25:
                                            deg_per_sec = (
                                                GYRO_SIGN
                                                * (raw_gz - gyro_bias)
                                                / GYRO_LSB_PER_DEG
                                            )
                                            shared_gyro_angle += deg_per_sec * dt
                                    last_gz_time = now_mono
                                    shared_gyro_time = now_mono
                                    shared_gyro_seq += 1
                    except (ValueError, TypeError, OverflowError):
                        pass

                    if not line.startswith('{"T":2100') and '"T":2102' not in line:
                        continue

                if DEBUG_UGV_RX:
                    print("[UGV RX]", line, flush=True)

                # ========================================================
                # 2. T2100 ODOMETRY / YAW / BATTERY / TIPPED
                # ========================================================
                if line.startswith('{"T":2100'):
                    try:
                        odl_text = line.split('"odl":', 1)[1].split(",", 1)[0]
                        odr_tail = line.split('"odr":', 1)[1]
                        odr_text = odr_tail.split(",", 1)[0].split("}", 1)[0]

                        odl = float(odl_text)
                        odr = float(odr_text)

                        battery = None
                        if '"battery":' in line:
                            battery_text = (
                                line.split('"battery":', 1)[1]
                                .split(",", 1)[0]
                                .split("}", 1)[0]
                                .strip()
                            )
                            battery = float(battery_text)

                        yaw = None
                        if '"yaw":' in line:
                            yaw_text = (
                                line.split('"yaw":', 1)[1]
                                .split(",", 1)[0]
                                .split("}", 1)[0]
                                .strip()
                            )
                            yaw = float(np.degrees(float(yaw_text)))
                        elif '"y":' in line:
                            yaw_text = (
                                line.split('"y":', 1)[1]
                                .split(",", 1)[0]
                                .split("}", 1)[0]
                                .strip()
                            )
                            yaw = float(np.degrees(float(yaw_text)))

                        tipped = False
                        if '"tipped":' in line:
                            tipped_text = (
                                line.split('"tipped":', 1)[1]
                                .split(",", 1)[0]
                                .split("}", 1)[0]
                                .strip()
                                .lower()
                            )
                            tipped = tipped_text in ("1", "true")

                    except Exception as e:
                        print("[T2100 오류]", e, flush=True)
                        continue

                    # 배터리 전압 -> 앱 (1초 주기)
                    if battery is not None:
                        now_wall = time.time()
                        if now_wall - last_battery_send_time >= 1.0:
                            send_hc12(f"BATTERY:{battery:.2f}")
                            last_battery_send_time = now_wall
                            print("[배터리]", f"{battery:.2f} V", flush=True)

                    # 전도 감지
                    if tipped:
                        if not tipped_notified:
                            with state_lock:
                                mode = "IDLE"
                                stop_pending = False
                                paused_return_mode = None
                            reset_avoidance_fsm()
                            stop_ugv_now()
                            send_hc12("TIPPED")
                            send_hc12("EMERGENCY")
                            tipped_notified = True
                            print("[전도 감지] UGV 즉시 정지", flush=True)
                            print("[전도 감지] 앱으로 TIPPED 알림 전송", flush=True)
                        continue
                    else:
                        if tipped_notified:
                            send_hc12("TIPPED_CLEAR")
                            print("[전도 해제] 정상 자세 복귀", flush=True)
                            print("[전도 해제] 앱으로 TIPPED_CLEAR 전송", flush=True)
                        tipped_notified = False

                    hc12_messages = []
                    should_stop_ugv = False
                    should_lamp_on = False
                    should_reset_avoid = False

                    with state_lock:
                        # 모든 모드/회전 상태에서 이전 엔코더 기준값(prev_odl/odr)은 항상 최신화
                        if prev_odl is None or prev_odr is None:
                            raw_step_m = 0.0
                        else:
                            step_l = odl - prev_odl
                            step_r = odr - prev_odr
                            raw_step_m = ((step_l + step_r) / 2.0) / 100.0

                        prev_odl = odl
                        prev_odr = odr
                        current_odl = odl
                        current_odr = odr
                        if math.isfinite(odl) and math.isfinite(odr):
                            current_odom_time = time.monotonic()
                        if yaw is not None:
                            current_yaw = yaw
                        current_mode = mode

                        # 현재 장애물 회피 FSM 상태에 따른 직진 거리 반영 비율 계산
                        dist_scale = get_distance_scale_for_avoid_state(
                            avoid_state,
                            avoid_diag_angle_deg,
                            recovery_diag_angle_deg,
                        )
                        if 0.0 < raw_step_m < MAX_ENCODER_STEP_M and dist_scale > 0.0:
                            effective_step_m = raw_step_m * dist_scale
                        else:
                            effective_step_m = 0.0

                        # FAIL-SAFE 정지 중 관성 거리 누적
                        if current_mode == "IDLE" and hc12_failsafe_triggered:
                            if failsafe_resume_mode == "DRIVE":
                                drive_segment_distance += effective_step_m

                            elif failsafe_resume_mode == "RETURN_DRIVE":
                                return_accum_distance += effective_step_m

                        # 일반 DRIVE / STOP 거리 계산 (상태별 실시간 누적)
                        if current_mode in ("DRIVE", "IDLE"):
                            if start_odl is None:
                                start_odl = odl
                            if start_odr is None:
                                start_odr = odr

                            if current_mode == "DRIVE":
                                drive_segment_distance += effective_step_m
                                segment_distance = drive_segment_distance
                                hc12_messages.append(f"DISTANCE:{segment_distance:.2f}")

                                if (
                                    target_distance_m is not None
                                    and segment_distance >= target_distance_m
                                ):
                                    arrived_distance = segment_distance
                                    mode = "IDLE"
                                    stop_pending = False
                                    mission_outbound_total += arrived_distance
                                    return_drive_distance = mission_outbound_total
                                    drive_segment_distance = 0.0
                                    paused_mission = False
                                    target_distance_m = None

                                    should_stop_ugv = True
                                    should_lamp_on = True
                                    should_reset_avoid = True
                                    hc12_messages.append(
                                        f"DISTANCE:{arrived_distance:.2f}"
                                    )
                                    hc12_messages.append("ARRIVED")

                                    print(
                                        "[목표거리 도착 - Jetson]",
                                        f"{arrived_distance:.2f} m",
                                        flush=True,
                                    )
                                    print(
                                        "[도착] RETURN 저장거리:",
                                        f"{return_drive_distance:.2f} m",
                                        flush=True,
                                    )
                                    print("[도착] ARRIVED - UGV STOP", flush=True)

                            elif stop_pending:
                                segment_distance = drive_segment_distance
                                mission_outbound_total += segment_distance
                                return_drive_distance = mission_outbound_total
                                hc12_messages.append(f"DISTANCE:{segment_distance:.2f}")
                                hc12_messages.append("STOPPED")
                                print(
                                    "[STOP 최종거리]",
                                    f"{segment_distance:.2f} m",
                                    flush=True,
                                )
                                print(
                                    "[누적 전진거리]",
                                    f"{mission_outbound_total:.2f} m",
                                    flush=True,
                                )
                                stop_pending = False

                        # RETURN_TURN: IMU yaw 변화량 누적으로 180도 회전
                        if current_mode == "RETURN_TURN":
                            if (
                                current_yaw is not None
                                and return_turn_last_yaw is not None
                            ):
                                yaw_delta = (
                                    current_yaw - return_turn_last_yaw + 180.0
                                ) % 360.0 - 180.0

                                if return_turn_direction == 0 and abs(yaw_delta) >= 0.5:
                                    return_turn_direction = 1 if yaw_delta > 0 else -1

                                if (
                                    abs(yaw_delta) <= 45.0
                                    and return_turn_direction != 0
                                ):
                                    directed_delta = yaw_delta * return_turn_direction
                                    return_turn_accum_deg += directed_delta
                                    return_turn_accum_deg = max(
                                        0.0, return_turn_accum_deg
                                    )

                                return_turn_last_yaw = current_yaw
                                remaining_deg = max(
                                    0.0, RETURN_TURN_TARGET_DEG - return_turn_accum_deg
                                )

                                print(
                                    "[RETURN 회전]",
                                    f"yaw={current_yaw:.1f} deg",
                                    f"회전={return_turn_accum_deg:.1f}",
                                    "/",
                                    f"{RETURN_TURN_TARGET_DEG:.1f} deg",
                                    flush=True,
                                )

                                if remaining_deg <= RETURN_TURN_TOLERANCE_DEG:
                                    should_stop_ugv = True
                                    mode = "RETURN_ALIGN"
                                    print("[RETURN] IMU 180도 회전 완료", flush=True)
                                    print(
                                        "[RETURN] 정지 상태에서 차선 인식 대기 시작",
                                        flush=True,
                                    )

                        # RETURN_DRIVE: 복귀 거리 측정 (상태별 실시간 누적)
                        elif current_mode == "RETURN_DRIVE":
                            if (
                                return_drive_start_odl is not None
                                and return_drive_start_odr is not None
                            ):
                                return_accum_distance += effective_step_m
                                returned_m = return_accum_distance

                                hc12_messages.append(f"DISTANCE:{returned_m:.2f}")
                                print(
                                    "[RETURN 거리]",
                                    f"{returned_m:.2f}",
                                    "/",
                                    f"{return_drive_distance:.2f} m",
                                    flush=True,
                                )

                                if returned_m >= return_drive_distance:
                                    mode = "IDLE"
                                    should_stop_ugv = True
                                    should_reset_avoid = True
                                    hc12_messages.append("RETURNED")

                                    start_odl = None
                                    start_odr = None
                                    drive_segment_distance = 0.0
                                    return_accum_distance = 0.0
                                    stop_pending = False
                                    paused_mission = False
                                    mission_outbound_total = 0.0
                                    return_drive_distance = 0.0
                                    target_distance_m = None
                                    return_drive_start_odl = None
                                    return_drive_start_odr = None
                                    paused_return_mode = None
                                    align_stable_count = 0
                                    print(
                                        "[RETURN] 복귀 완료 - 다음 주행 준비 완료",
                                        flush=True,
                                    )

                    if should_reset_avoid:
                        reset_avoidance_fsm()
                    if should_stop_ugv:
                        stop_ugv_now()
                    if should_lamp_on:
                        set_lamp(True)
                    for msg in hc12_messages:
                        send_hc12(msg)

                # ========================================================
                # 3. T2102 목표거리 도착
                # ========================================================
                elif '"T":2102' in line:
                    print("[UGV RX]", line, flush=True)
                    if not USE_ESP32_TARGET_STOP:
                        print(
                            "[T2102 무시] Jetson 상태별 엔코더 거리 제어 사용 중",
                            flush=True,
                        )
                        continue

                    with state_lock:
                        already_arrived = target_distance_m is None and mode == "IDLE"
                        mode = "IDLE"
                        stop_pending = False
                        target_distance_m = None

                    reset_avoidance_fsm()
                    stop_ugv_now()

                    if already_arrived:
                        print(
                            "[T2102] Jetson에서 이미 목표거리 도착 처리 완료",
                            flush=True,
                        )
                        continue

                    set_lamp(True)  # [램프] 도착 → 켜기

                    try:
                        data = json.loads(line)
                        arrived_distance = float(data["distance"])
                        with state_lock:
                            mission_outbound_total += arrived_distance
                            return_drive_distance = mission_outbound_total
                            drive_segment_distance = 0.0
                            paused_mission = False
                            ret_dist_log = return_drive_distance

                        send_hc12(f"DISTANCE:{arrived_distance:.2f}")
                        print(
                            "[도착] 마지막 구간:",
                            f"{arrived_distance:.2f} m",
                            flush=True,
                        )
                        print(
                            "[도착] RETURN 저장거리:",
                            f"{ret_dist_log:.2f} m",
                            flush=True,
                        )
                    except Exception as e:
                        print("[T2102 거리 오류]", e, flush=True)

                    send_hc12("ARRIVED")
                    print("[도착] ARRIVED - UGV STOP", flush=True)

        except Exception as e:
            print("[UGV RX 오류]", e, flush=True)
            time.sleep(0.05)


# ============================================================
# VISION & ULTRASONIC HELPERS
# ============================================================


def gstreamer_pipeline(
    sensor_id=0,
    capture_width=1280,
    capture_height=720,
    display_width=640,
    display_height=360,
    framerate=30,
    flip_method=0,
):
    return (
        "nvarguscamerasrc sensor-id=%d ! "
        "video/x-raw(memory:NVMM), "
        "width=(int)%d, "
        "height=(int)%d, "
        "framerate=(fraction)%d/1 ! "
        "nvvidconv flip-method=%d ! "
        "video/x-raw, "
        "width=(int)%d, "
        "height=(int)%d, "
        "format=(string)BGRx ! "
        "videoconvert ! "
        "video/x-raw, "
        "format=(string)BGR ! "
        "appsink drop=1 max-buffers=1"
        % (
            sensor_id,
            capture_width,
            capture_height,
            framerate,
            flip_method,
            display_width,
            display_height,
        )
    )


def process_lane_frame(frame, lane_tracker, frame_time):
    raw_edges, lane_edge_image = lane_edges(frame)
    pair, lane_status = lane_tracker.update(
        lane_edge_image,
        frame_time,
        frame=frame,
    )
    result_image, error, is_detected = draw_result(
        frame.copy(),
        pair,
        lane_status,
    )
    return error, result_image, is_detected, pair, raw_edges, lane_edge_image


def get_obstacle_direction_by_contour(frame, pair):
    """
    좌/우측 초음파에 장애물이 감지되지 않았을 때 카메라 윤곽선(Contour)으로
    장애물 좌우 여유 공간을 비교해 더 넓은 쪽 방향을 반환.
    """
    height, width = frame.shape[:2]
    has_valid_lane = pair is not None and len(pair) >= 2

    if has_valid_lane:
        y_top = height * 0.76
        y_bottom = height * 0.94
        y_eval = height * ((0.52 + 0.84) / 2.0)
        ratio = (y_eval - y_top) / (y_bottom - y_top)

        x_left = float(pair[0][0] + (pair[0][1] - pair[0][0]) * ratio)
        x_right = float(pair[1][0] + (pair[1][1] - pair[1][0]) * ratio)
        margin_px = int((x_right - x_left) * 0.10)
    else:
        # 차선 미인식(또는 IGNORE_LANE_MODE) 시 화면 중앙 영역 기준으로 판별
        x_left = width * 0.15
        x_right = width * 0.85
        margin_px = 0

    y1, y2 = int(height * 0.52), int(height * 0.84)
    x1 = max(0, int(x_left + margin_px))
    x2 = min(width, int(x_right - margin_px))

    if x2 <= x1 or y2 <= y1:
        return AvoidDirection.LEFT, 0.0, 0.0

    roi = frame[y1:y2, x1:x2]
    gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
    blur = cv2.GaussianBlur(gray, (5, 5), 0)
    _, thresh = cv2.threshold(blur, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    kernel = np.ones((5, 5), np.uint8)
    thresh = cv2.morphologyEx(thresh, cv2.MORPH_OPEN, kernel)
    thresh = cv2.morphologyEx(thresh, cv2.MORPH_CLOSE, kernel)
    contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    min_area = max(40, int((x2 - x1) * (y2 - y1) * 0.01))
    valid_contours = [c for c in contours if cv2.contourArea(c) >= min_area]

    if valid_contours:
        largest_contour = max(valid_contours, key=cv2.contourArea)
        bx, _, bw, _ = cv2.boundingRect(largest_contour)
        obs_left_x = x1 + bx
        obs_right_x = x1 + bx + bw

        left_free_px = max(0.0, obs_left_x - x_left)
        right_free_px = max(0.0, x_right - obs_right_x)

        if left_free_px >= right_free_px:
            return AvoidDirection.LEFT, left_free_px, right_free_px
        return AvoidDirection.RIGHT, left_free_px, right_free_px

    return AvoidDirection.LEFT, 0.0, 0.0


def create_ultrasonic_reader():
    reader = UltrasonicReader(port=ULTRASONIC_PORT, baudrate=ULTRASONIC_BAUD)
    if not reader.start():
        raise RuntimeError(f"아두이노 초음파 센서 시리얼 연결 실패 ({ULTRASONIC_PORT})")
    return reader


def read_distances(reader):
    if reader is None:
        return (NO_OBSTACLE, NO_OBSTACLE, NO_OBSTACLE)
    values = reader.get_distances()
    if not isinstance(values, (tuple, list)) or len(values) != 3:
        raise ValueError("get_distances() 형태 오류")
    result = []
    for value in values:
        try:
            d = float(value)
            result.append(d if math.isfinite(d) else NO_OBSTACLE)
        except (TypeError, ValueError):
            result.append(NO_OBSTACLE)
    return tuple(result)


# ============================================================
# OBSTACLE AVOIDANCE FSM (main_duwon)
# ============================================================


def check_recovery_lane_detection(is_detected):
    global recovery_detect_count
    if is_detected:
        recovery_detect_count += 1
        if recovery_detect_count >= 3:
            recovery_detect_count = 0
            set_avoid_command(BASE_SPEED, None)
            print(
                "[RECOVERY COMPLETE] 차선 포착 완료 -> LANE_FOLLOWING 복귀", flush=True
            )
            transition_avoid(AvoidState.LANE_FOLLOWING)
            return True
    else:
        recovery_detect_count = 0
    return False


def run_avoidance_fsm(is_detected, frame, pair, left_d, front_d, right_d):
    global avoid_direction, front_obstacle_count, mode, is_running
    global avoid_diag_angle_deg, recovery_diag_angle_deg

    with state_lock:
        current_mode = mode
        cur_state = avoid_state
        cur_fault = safety_fault

    if cur_fault is not None:
        force_stop_avoid()
        return

    # 자율주행(DRIVE / RETURN_DRIVE) 외 모드에서는 회피 FSM을 실행하지 않음
    if current_mode == "DRIVE":
        pass
    elif current_mode == "RETURN_DRIVE" and AVOID_DURING_RETURN:
        pass
    else:
        return

    # 1. 차선 추종 중 전방 초음파 장애물 감지 (70cm 이하)
    if cur_state == AvoidState.LANE_FOLLOWING:
        is_front_close = (0.0 < front_d <= FRONT_STOP_CM) or (
            front_obstacle_count > 0 and front_d < 0
        )

        if is_front_close:
            front_obstacle_count = min(front_obstacle_count + 1, 3)
            force_stop_avoid()
        else:
            if front_obstacle_count > 0:
                front_obstacle_count -= 1
            run_avoidance_fsm.blocked_logged = False

        if front_obstacle_count >= 2:
            force_stop_avoid()

            left_detected = 0.0 < left_d <= SIDE_OBSTACLE_CM
            right_detected = 0.0 < right_d <= SIDE_OBSTACLE_CM

            # 양쪽 초음파 모두 장애물 감지 시 정지 대기
            if left_detected and right_detected:
                if not getattr(run_avoidance_fsm, "blocked_logged", False):
                    print(
                        f"\n[OBSTACLE BLOCKED] 전방({front_d:.1f}cm) 및 좌({left_d:.1f}cm)/우({right_d:.1f}cm) 모두 장애물 감지 -> 정지 대기",
                        flush=True,
                    )
                    send_hc12("OBSTACLE_BLOCKED")
                    run_avoidance_fsm.blocked_logged = True
                return

            run_avoidance_fsm.blocked_logged = False
            front_obstacle_count = 0

            # 한쪽만 감지되면 반대 방향으로 회피, 둘 다 미감지면 카메라 윤곽선 여유 공간 비교
            if left_detected:
                avoid_direction = AvoidDirection.RIGHT
                reason_str = f"좌측 감지({left_d:.1f}cm) -> 우측 회피"
            elif right_detected:
                avoid_direction = AvoidDirection.LEFT
                reason_str = f"우측 감지({right_d:.1f}cm) -> 좌측 회피"
            else:
                avoid_direction, left_space, right_space = (
                    get_obstacle_direction_by_contour(frame, pair)
                )
                reason_str = (
                    f"좌/우 미감지 -> 카메라 윤곽선 여유공간 비교 "
                    f"(좌:{left_space:.0f}px vs 우:{right_space:.0f}px) -> {avoid_direction.name}"
                )

            run_avoidance_fsm.bias_started = False
            print(
                f"\n[OBSTACLE DETECTED] Front: {front_d:.1f}cm | L:{left_d:.1f}cm R:{right_d:.1f}cm | {reason_str}",
                flush=True,
            )
            transition_avoid(AvoidState.AVOID_START_PAUSE)
            return

        elif front_obstacle_count == 0:
            set_avoid_command(BASE_SPEED, None)
        return

    # 1-1. 장애물 발견 직후 완전 정지 + 정지 영점(bias) 재보정
    if cur_state == AvoidState.AVOID_START_PAUSE:
        force_stop_avoid()
        elapsed = avoid_state_elapsed()
        if elapsed >= 0.25 and not getattr(run_avoidance_fsm, "bias_started", False):
            start_bias_calibration()
            run_avoidance_fsm.bias_started = True

        if elapsed >= 0.65:
            new_bias, n_samples = finish_bias_calibration()
            run_avoidance_fsm.bias_started = False
            angle_now, stamp, _ = get_gyro_snapshot()
            if stamp is None or (time.monotonic() - stamp) > IMU_STALE_TIMEOUT_S:
                latch_safety_fault("회피 시작 전 자이로 응답 없음")
                return
            run_avoidance_fsm.turn_out_start_angle = angle_now
            print(
                f"[회피 회전 준비] GyroAngle={angle_now:.2f} deg, bias={new_bias:.2f} ({n_samples}샘플)",
                flush=True,
            )
            reset_turn()
            transition_avoid(AvoidState.AVOID_TURN_OUT)
        return

    # 2. 제자리 회피 회전
    if cur_state == AvoidState.AVOID_TURN_OUT:
        run_direct_gyro_turn(avoid_direction.value, AvoidState.AVOID_PAUSE)
        return

    # 2-1. 회전 후 정지 대기 + 제동 관성까지 포함된 실제 회전각 확정
    if cur_state == AvoidState.AVOID_PAUSE:
        force_stop_avoid()
        if avoid_state_elapsed() >= 0.35:
            angle_after_stop, _, _ = get_gyro_snapshot()
            start_ang = getattr(
                run_avoidance_fsm, "turn_out_start_angle", angle_after_stop
            )
            actual_turned = abs(angle_after_stop - start_ang)
            run_avoidance_fsm.actual_turn_out_deg = (
                actual_turned if actual_turned >= 3.0 else TURN_ANGLE_DEG
            )
            with state_lock:
                avoid_diag_angle_deg = run_avoidance_fsm.actual_turn_out_deg
            odl_now, odr_now, _ = get_odom_snapshot()
            run_avoidance_fsm.avoid_diag_start_odom = (
                (odl_now, odr_now)
                if (odl_now is not None and odr_now is not None)
                else None
            )
            print(
                f"[회피 정지 완료] 실제 회전각(관성 포함) = {run_avoidance_fsm.actual_turn_out_deg:.2f} deg",
                flush=True,
            )
            transition_avoid(AvoidState.AVOID_DIAGONAL)
        return

    # 3. 대각선 전진 (UGV02 내장 엔코더 기준 60cm 이동)
    if cur_state == AvoidState.AVOID_DIAGONAL:
        traveled_m, start_odom = measure_encoder_segment_m(
            getattr(run_avoidance_fsm, "avoid_diag_start_odom", None),
            "대각선 전진",
        )
        run_avoidance_fsm.avoid_diag_start_odom = start_odom
        if traveled_m is None:
            return

        if traveled_m >= AVOID_DIAGONAL_DIST_M:
            force_stop_avoid()
            run_avoidance_fsm.align_bias_started = False
            print(
                f"[대각선 전진 종료] 엔코더 이동거리={traveled_m:.3f}m (목표={AVOID_DIAGONAL_DIST_M:.2f}m) -> 정지 후 정렬 회전 준비",
                flush=True,
            )
            transition_avoid(AvoidState.AVOID_DIAGONAL_PAUSE)
            return

        set_avoid_command(AVOID_SPEED, 0.0)
        return

    # 3-1. 대각선 전진 직후 완전 정지 (전진 관성 제거 + 영점 재보정)
    if cur_state == AvoidState.AVOID_DIAGONAL_PAUSE:
        force_stop_avoid()
        elapsed = avoid_state_elapsed()
        if elapsed >= 0.20 and not getattr(
            run_avoidance_fsm, "align_bias_started", False
        ):
            start_bias_calibration()
            run_avoidance_fsm.align_bias_started = True

        if elapsed >= 0.45:
            finish_bias_calibration()
            run_avoidance_fsm.align_bias_started = False
            reset_turn()
            transition_avoid(AvoidState.AVOID_ALIGN)
        return

    # 4. 제자리 정렬 회전
    if cur_state == AvoidState.AVOID_ALIGN:
        base_align_deg = getattr(
            run_avoidance_fsm, "actual_turn_out_deg", TURN_ANGLE_DEG
        )
        align_target_deg = max(3.0, base_align_deg + ALIGN_ANGLE_OFFSET_DEG)
        run_direct_gyro_turn(
            -avoid_direction.value,
            AvoidState.AVOID_ALIGN_PAUSE,
            target_angle_deg=align_target_deg,
            max_speed=ALIGN_TURN_SPEED,
            slow_speed=ALIGN_TURN_SLOW_SPEED,
        )
        return

    # 4-1. 정렬 완료 후 잠시 대기
    if cur_state == AvoidState.AVOID_ALIGN_PAUSE:
        force_stop_avoid()
        if avoid_state_elapsed() >= 0.6:
            odl_now, odr_now, _ = get_odom_snapshot()
            run_avoidance_fsm.avoid_forward_start_odom = (
                (odl_now, odr_now)
                if (odl_now is not None and odr_now is not None)
                else None
            )
            print("[정렬 딜레이 완료] 직진 통과 시작", flush=True)
            transition_avoid(AvoidState.AVOID_FORWARD)
        return

    # 5. 직진 통과 (UGV02 내장 엔코더 기준 1m 이동)
    if cur_state == AvoidState.AVOID_FORWARD:
        traveled_m, start_odom = measure_encoder_segment_m(
            getattr(run_avoidance_fsm, "avoid_forward_start_odom", None),
            "직진 통과",
        )
        run_avoidance_fsm.avoid_forward_start_odom = start_odom
        if traveled_m is None:
            return

        if traveled_m >= AVOID_FORWARD_DIST_M:
            force_stop_avoid()
            angle_now, _, _ = get_gyro_snapshot()
            run_avoidance_fsm.recovery_turn_start_angle = angle_now
            print(
                f"[통과] 엔코더 직진 완료 ({traveled_m:.3f}m / 목표={AVOID_FORWARD_DIST_M:.2f}m) -> 복귀 기동 시작",
                flush=True,
            )
            reset_turn()
            transition_avoid(AvoidState.RECOVERY_TURN_IN)
            return

        set_avoid_command(PASS_SPEED, 0.0)
        return

    # 6. 복귀 기동 (RECOVERY_TURN_ANGLE_DEG 자이로 적분 제어)
    if cur_state == AvoidState.RECOVERY_TURN_IN:
        run_direct_gyro_turn(
            -avoid_direction.value,
            AvoidState.RECOVERY_TURN_PAUSE,
            target_angle_deg=RECOVERY_TURN_ANGLE_DEG,
        )
        return

    # 6-1. 복귀 회전 후 정지 대기 + 실제 회전각(관성 포함) 확정
    if cur_state == AvoidState.RECOVERY_TURN_PAUSE:
        force_stop_avoid()
        if avoid_state_elapsed() >= 0.35:
            angle_after_stop, _, _ = get_gyro_snapshot()
            start_ang = getattr(
                run_avoidance_fsm, "recovery_turn_start_angle", angle_after_stop
            )
            actual_turned = abs(angle_after_stop - start_ang)
            run_avoidance_fsm.actual_recovery_turn_deg = (
                actual_turned if actual_turned >= 2.0 else RECOVERY_TURN_ANGLE_DEG
            )
            with state_lock:
                recovery_diag_angle_deg = run_avoidance_fsm.actual_recovery_turn_deg
            odl_now, odr_now, _ = get_odom_snapshot()
            run_avoidance_fsm.recovery_diag_start_odom = (
                (odl_now, odr_now)
                if (odl_now is not None and odr_now is not None)
                else None
            )
            print(
                f"[복귀 회전 정지 완료] 실제 회전각(관성 포함) = {run_avoidance_fsm.actual_recovery_turn_deg:.2f} deg",
                flush=True,
            )
            transition_avoid(AvoidState.RECOVERY_DIAGONAL)
        return

    # 6-2. 복귀 대각선 전진 (UGV02 내장 엔코더 기준 50cm 이동)
    if cur_state == AvoidState.RECOVERY_DIAGONAL:
        traveled_m, start_odom = measure_encoder_segment_m(
            getattr(run_avoidance_fsm, "recovery_diag_start_odom", None),
            "복귀 대각선 전진",
        )
        run_avoidance_fsm.recovery_diag_start_odom = start_odom
        if traveled_m is None:
            return

        if traveled_m >= RECOVERY_DIAGONAL_DIST_M:
            force_stop_avoid()
            run_avoidance_fsm.recovery_align_bias_started = False
            print(
                f"[복귀 대각선 전진 종료] 엔코더 이동거리={traveled_m:.3f}m (목표={RECOVERY_DIAGONAL_DIST_M:.2f}m) -> 정지 후 정면 정렬 회전 준비",
                flush=True,
            )
            transition_avoid(AvoidState.RECOVERY_DIAGONAL_PAUSE)
            return

        set_avoid_command(PASS_SPEED, 0.0)
        return

    # 6-3. 대각선 전진 직후 완전 정지 + 영점 재보정
    if cur_state == AvoidState.RECOVERY_DIAGONAL_PAUSE:
        force_stop_avoid()
        elapsed = avoid_state_elapsed()
        if elapsed >= 0.20 and not getattr(
            run_avoidance_fsm, "recovery_align_bias_started", False
        ):
            start_bias_calibration()
            run_avoidance_fsm.recovery_align_bias_started = True

        if elapsed >= 0.45:
            finish_bias_calibration()
            run_avoidance_fsm.recovery_align_bias_started = False
            reset_turn()
            transition_avoid(AvoidState.RECOVERY_ALIGN)
        return

    # 6-4. 정면 정렬 회전 (복귀 회전한 각도만큼 반대 방향으로 회전)
    if cur_state == AvoidState.RECOVERY_ALIGN:
        align_target_deg = getattr(
            run_avoidance_fsm, "actual_recovery_turn_deg", RECOVERY_TURN_ANGLE_DEG
        )
        run_direct_gyro_turn(
            avoid_direction.value,
            AvoidState.RECOVERY_LANE_WAIT,
            target_angle_deg=align_target_deg,
            max_speed=ALIGN_TURN_SPEED,
            slow_speed=ALIGN_TURN_SLOW_SPEED,
        )
        return

    # 6-5. 정면 정렬 후 일시 정지(Pause) 상태에서 차선 인식 대기
    if cur_state == AvoidState.RECOVERY_LANE_WAIT:
        force_stop_avoid()

        if IGNORE_LANE_MODE:
            if avoid_state_elapsed() >= 1.0:
                print(
                    "[복귀 완료] 차선 미사용 테스트 모드 -> LANE_FOLLOWING 복귀",
                    flush=True,
                )
                set_avoid_command(BASE_SPEED, None)
                transition_avoid(AvoidState.LANE_FOLLOWING)
            return

        if check_recovery_lane_detection(is_detected):
            return

        if avoid_state_elapsed() >= 5.0:
            print(
                "[복귀 타임아웃] 정지 상태에서 5초 이상 차선 미인식 -> 주행 정지",
                flush=True,
            )
            force_stop_avoid()
            stop_ugv_now()
            send_hc12("LANE_LOST")
            if EXIT_ON_RECOVERY_TIMEOUT:
                is_running = False
            else:
                with state_lock:
                    mode = "IDLE"
                reset_avoidance_fsm()
        return


# ============================================================
# UNIFIED MOTOR CONTROL THREAD (light_control2 + main_duwon)
# ============================================================


def control_thread_task():
    global is_running, control_failure
    global lane_lost_printed, align_stable_count, mode
    global last_hc12_rx_time
    global hc12_failsafe_triggered
    global failsafe_resume_mode
    global failsafe_heartbeat_count
    global manual_left_speed
    global manual_right_speed
    global paused_return_mode
    global stop_pending
    global return_drive_start_odl, return_drive_start_odr
    global return_accum_distance

    previous_error = None
    filtered_derivative = 0.0
    last_frame_seq = -1
    last_frame_time = None
    was_lane_tracing = False
    last_mode = None

    turn_left_cmd = 0.0
    turn_right_cmd = 0.0
    TURN_RAMP_STEP = 0.01

    print(
        f"[알림] 통합 모터 제어 스레드 시작 (IGNORE_LANE_MODE={IGNORE_LANE_MODE})",
        flush=True,
    )

    try:
        while is_running:
            now = time.monotonic()

            # ============================================================
            # HC-12 FAIL-SAFE
            # ============================================================

            with state_lock:
                failsafe_mode = mode

            if (
                failsafe_mode
                in (
                    "DRIVE",
                    "MANUAL",
                    "RETURN_TURN",
                    "RETURN_ALIGN",
                    "RETURN_DRIVE",
                )
                and now - last_hc12_rx_time > HC12_FAILSAFE_TIMEOUT_S
            ):
                if not hc12_failsafe_triggered:
                    hc12_failsafe_triggered = True
                    failsafe_heartbeat_count = 0

                    with state_lock:
                        if mode in (
                            "DRIVE",
                            "RETURN_TURN",
                            "RETURN_ALIGN",
                            "RETURN_DRIVE",
                        ):
                            failsafe_resume_mode = mode
                        else:
                            failsafe_resume_mode = None

                        mode = "IDLE"
                        manual_left_speed = 0.0
                        manual_right_speed = 0.0
                        stop_pending = False

                    stop_ugv_now()

                    if failsafe_resume_mode is not None:
                        print(
                            "[FAIL-SAFE] HC-12 통신 끊김 -> UGV 정지 /",
                            failsafe_resume_mode,
                            "상태 저장 / 재연결 대기",
                            flush=True,
                        )
                    else:
                        print(
                            "[FAIL-SAFE] HC-12 통신 끊김 -> UGV 정지 / 자동 재개 없음",
                            flush=True,
                        )

                time.sleep(CONTROL_PERIOD_S)
                continue

            with state_lock:
                current_mode = mode
                current_error = shared_error
                detected = lane_detected
                current_frame_seq = shared_frame_seq
                current_frame_time = shared_frame_time
                cam_time = shared_camera_time

                current_manual_left = manual_left_speed
                current_manual_right = manual_right_speed

                cur_avoid_state = avoid_state
                c_spd = avoid_speed_cmd
                override = avoid_angular_override
                direct_wheels = avoid_direct_wheels
                cur_fault = safety_fault

            if current_mode != last_mode:
                if current_mode == "RETURN_TURN":
                    turn_left_cmd = 0.0
                    turn_right_cmd = 0.0
                last_mode = current_mode

            # 회피 회전 중 자이로 워치독 감시
            if (
                current_mode in ("DRIVE", "RETURN_DRIVE")
                and cur_avoid_state != AvoidState.LANE_FOLLOWING
            ):
                reason = turn_watchdog_reason(now)
                if reason:
                    latch_safety_fault(reason)
                    cur_fault = reason

            stale = cam_time is None or (now - cam_time > FRAME_TIMEOUT)

            in_lane_tracing = (
                current_mode in ("DRIVE", "RETURN_DRIVE")
                and cur_fault is None
                and not stale
                and cur_avoid_state == AvoidState.LANE_FOLLOWING
                and direct_wheels is None
                and override is None
            )

            if in_lane_tracing and not was_lane_tracing:
                previous_error = current_error if detected else None
                filtered_derivative = 0.0
                last_frame_seq = current_frame_seq
                last_frame_time = current_frame_time if detected else None
                lane_lost_printed = False
            was_lane_tracing = in_lane_tracing

            # ============================================================
            # 1. IDLE
            # ============================================================
            if current_mode == "IDLE":
                send_driving_safe(0.0, 0.0)

            # ============================================================
            # 2. MANUAL (카메라/PID 없이 좌/우 바퀴 직접 제어)
            # ============================================================
            elif current_mode == "MANUAL":
                send_raw_ugv(
                    '{"T":1,'
                    f'"L":{current_manual_left:.3f},'
                    f'"R":{current_manual_right:.3f}'
                    "}"
                )

            # ============================================================
            # 3. RETURN_TURN (IMU yaw 기반 180도 램프 회전)
            # ============================================================
            elif current_mode == "RETURN_TURN":
                with state_lock:
                    remaining_deg = max(
                        0.0, RETURN_TURN_TARGET_DEG - return_turn_accum_deg
                    )

                if remaining_deg <= TURN_SLOW_REMAIN_DEG:
                    target_left = -0.04
                    target_right = 0.10
                else:
                    target_left = -0.08
                    target_right = 0.20

                if turn_left_cmd < target_left:
                    turn_left_cmd = min(turn_left_cmd + TURN_RAMP_STEP, target_left)
                elif turn_left_cmd > target_left:
                    turn_left_cmd = max(turn_left_cmd - TURN_RAMP_STEP, target_left)

                if turn_right_cmd < target_right:
                    turn_right_cmd = min(turn_right_cmd + TURN_RAMP_STEP, target_right)
                elif turn_right_cmd > target_right:
                    turn_right_cmd = max(turn_right_cmd - TURN_RAMP_STEP, target_right)

                send_raw_ugv(
                    '{"T":1,'
                    f'"L":{turn_left_cmd:.3f},'
                    f'"R":{turn_right_cmd:.3f}'
                    "}"
                )

            # ============================================================
            # 4. RETURN_ALIGN (180도 회전 후 정지 상태에서 차선 인식 대기)
            # ============================================================
            elif current_mode == "RETURN_ALIGN":
                stop_ugv_now()

                if IGNORE_LANE_MODE or detected:
                    lane_lost_printed = False
                    align_stable_count += 1
                    print(
                        "[RETURN WAIT] 차선 검출",
                        align_stable_count,
                        "/",
                        RETURN_DETECT_STABLE_FRAMES,
                        flush=True,
                    )
                    if align_stable_count >= RETURN_DETECT_STABLE_FRAMES:
                        with state_lock:
                            return_drive_start_odl = current_odl
                            return_drive_start_odr = current_odr
                            return_accum_distance = 0.0
                            mode = "RETURN_DRIVE"
                            align_stable_count = 0
                        reset_avoidance_fsm(clear_fault=True)
                        send_hc12("RETURN_DRIVING")
                        print("[RETURN] 차선 인식 완료", flush=True)
                        print("[RETURN] 차선추종 복귀 시작", flush=True)
                else:
                    align_stable_count = 0
                    if not lane_lost_printed:
                        print(
                            "[RETURN WAIT] 정지 상태에서 차선 인식 대기...", flush=True
                        )
                        lane_lost_printed = True

            # ============================================================
            # 5. DRIVE / RETURN_DRIVE (차선추종 + 장애물 회피 FSM 통합)
            # ============================================================
            elif current_mode in ("DRIVE", "RETURN_DRIVE"):
                if cur_fault is not None or stale:
                    previous_error = None
                    filtered_derivative = 0.0
                    last_frame_time = None
                    stop_ugv_now()

                # 장애물 회피 중이거나 장애물 감지 직후 정지 명령(direct_wheels) 우선 실행
                elif direct_wheels is not None:
                    previous_error = None
                    filtered_derivative = 0.0
                    last_frame_time = None
                    l_spd, r_spd = direct_wheels
                    send_raw_ugv(f'{{"T":1,"L":{l_spd:.3f},"R":{r_spd:.3f}}}')

                elif override is not None:
                    previous_error = None
                    filtered_derivative = 0.0
                    last_frame_time = None
                    send_driving_safe(c_spd, override)

                elif cur_avoid_state != AvoidState.LANE_FOLLOWING:
                    previous_error = None
                    filtered_derivative = 0.0
                    last_frame_time = None
                    send_driving_safe(0.0, 0.0)

                else:
                    # 일반 차선추종 구간 (LANE_FOLLOWING)
                    if IGNORE_LANE_MODE:
                        previous_error = None
                        filtered_derivative = 0.0
                        last_frame_seq = current_frame_seq
                        last_frame_time = None
                        send_driving_safe(BASE_SPEED, 0.0)

                    elif detected:
                        is_new_frame = current_frame_seq != last_frame_seq

                        if is_new_frame:
                            if (
                                last_frame_time is not None
                                and current_frame_time > last_frame_time
                            ):
                                frame_dt = current_frame_time - last_frame_time
                                prev_err_arg = previous_error
                            else:
                                frame_dt = 0.033
                                prev_err_arg = None

                            angular_z, filtered_derivative = ugv_control.calculate_pid(
                                current_error,
                                prev_err_arg,
                                frame_dt,
                                filtered_derivative=filtered_derivative,
                                is_new_frame=True,
                            )

                            previous_error = current_error
                            last_frame_seq = current_frame_seq
                            last_frame_time = current_frame_time
                        else:
                            angular_z, filtered_derivative = ugv_control.calculate_pid(
                                current_error,
                                previous_error,
                                0.033,
                                filtered_derivative=filtered_derivative,
                                is_new_frame=False,
                            )

                        send_driving_safe(BASE_SPEED, angular_z)
                        lane_lost_printed = False

                    else:
                        previous_error = None
                        filtered_derivative = 0.0
                        last_frame_seq = current_frame_seq
                        last_frame_time = None
                        send_driving_safe(0.0, 0.0)

                        if not lane_lost_printed:
                            print("[안전정지] 차선을 찾지 못했습니다.", flush=True)
                            send_hc12("LANE_LOST")
                            lane_lost_printed = True

            time.sleep(CONTROL_PERIOD_S)

    except Exception as exc:
        control_failure = f"{type(exc).__name__}: {exc}"
        print(f"[에러] 제어 스레드 중단: {control_failure}", flush=True)
        is_running = False
    finally:
        stop_ugv_now()


# ============================================================
# MAIN LOOP
# ============================================================


def main():
    global is_running, mode
    global ugv_serial, hc12_serial, lamp_serial, light
    global shared_error, lane_detected, shared_frame_seq, shared_frame_time, shared_camera_time

    ultrasonic = None
    cap = None
    hc12_thread = None
    ugv_rx_thread = None
    control_thread = None

    try:
        # 1. UGV 연결
        print("[알림] UGV 연결 중...", flush=True)
        ugv_serial = ugv_control.init_ugv(port=UGV_PORT, baudrate=UGV_BAUD)
        if not ugv_serial:
            print("[종료] UGV02 연결 실패", flush=True)
            return
        stop_ugv_now()
        send_raw_ugv('{"T":131, "cmd":1}')  # 자이로(T:1001) 피드백 활성화
        print("[알림] UGV 연결 완료", flush=True)

        # 2. 통합 UGV 수신 스레드 시작 (자이로 보정 전 실행 필수)
        ugv_rx_thread = threading.Thread(target=ugv_receive_thread_task, daemon=True)
        ugv_rx_thread.start()

        # 3. HC-12 연결
        print("[알림] HC-12 연결 중...", flush=True)
        try:
            hc12_serial = serial.Serial(HC12_PORT, HC12_BAUD, timeout=0.05)
            print("[알림] HC12 연결:", HC12_PORT, HC12_BAUD, flush=True)
        except Exception as e:
            print("[경고] HC-12 연결 실패 (원격 명령 없이 진행):", e, flush=True)

        # 4. 초음파 아두이노 연결 (/dev/ttyUSB0 1회만 오픈)
        try:
            ultrasonic = create_ultrasonic_reader()
            print("[알림] 초음파 아두이노 연결:", ULTRASONIC_PORT, flush=True)
        except Exception as e:
            print(
                "[경고] 초음파 센서 연결 실패 (장애물 회피 비활성 상태로 진행):",
                e,
                flush=True,
            )
            ultrasonic = None

        # 5. 램프 제어는 초음파 아두이노가 연 시리얼 객체 공유
        try:
            shared_ser = (
                next(
                    (
                        v
                        for v in vars(ultrasonic).values()
                        if isinstance(v, serial.Serial)
                    ),
                    None,
                )
                if ultrasonic is not None
                else None
            )
            if shared_ser is not None:
                lamp_serial = None  # 종료 시 ultrasonic.stop()과 중복 close 방지
                light = LightControl.from_serial(shared_ser)
                print(
                    "[알림] 램프 아두이노 연결 (초음파 시리얼 공유):",
                    ULTRASONIC_PORT,
                    flush=True,
                )
            else:
                print(
                    "[경고] 램프 공유용 시리얼 객체를 찾지 못함 (램프 없이 진행)",
                    flush=True,
                )
        except Exception as e:
            print("[경고] 램프 아두이노 연결 실패 (램프 없이 진행):", e, flush=True)

        time.sleep(0.3)

        # 6. 출발 전 1초간 정지 상태로 자이로 영점(bias) 보정
        print("[자이로 보정] 1초간 정지 영점(bias) 측정 중...", flush=True)
        start_bias_calibration()
        time.sleep(1.0)
        init_bias, sample_cnt = finish_bias_calibration(min_samples=5)

        angle_init, stamp_init, _ = get_gyro_snapshot()
        if (
            stamp_init is None
            or (time.monotonic() - stamp_init) > IMU_STALE_TIMEOUT_S
            or sample_cnt < 5
        ):
            print(
                "[경고] 초기 자이로(gz) 패킷 수신 부족 - 회피 회전 시 재확인됩니다.",
                flush=True,
            )
        else:
            print(
                f"[자이로 연결 완료] 초기 bias = {init_bias:.2f} ({sample_cnt}샘플), 시작 각도 = {angle_init:.2f} deg",
                flush=True,
            )

        # 7. IMX219 CSI 카메라 초기화
        print("[알림] IMX219 CSI 카메라 초기화 중...", flush=True)
        cap = cv2.VideoCapture(gstreamer_pipeline(flip_method=0), cv2.CAP_GSTREAMER)
        if not cap.isOpened():
            print("[에러] 카메라를 열 수 없습니다.", flush=True)
            stop_ugv_now()
            send_hc12("CAMERA_ERROR")
            return
        print("[알림] 카메라 연결 완료", flush=True)

        if SHOW_WINDOWS:
            cv2.namedWindow(LANE_WINDOW, cv2.WINDOW_NORMAL)
            cv2.namedWindow(CANNY_WINDOW, cv2.WINDOW_NORMAL)
            print("[화면] 차선 인식과 Canny 표시. Q 또는 Esc로 종료.", flush=True)
        else:
            print("[화면] SSH 또는 디스플레이 없는 환경: 화면 출력 끔.", flush=True)

        # 8. HC-12 및 제어 스레드 시작
        hc12_thread = threading.Thread(target=hc12_thread_task, daemon=True)
        control_thread = threading.Thread(target=control_thread_task, daemon=True)
        hc12_thread.start()
        control_thread.start()

        lane_tracker = LaneTracker()

        print()
        print("======================================")
        print(" Future Makers Smart Cone READY")
        print(" (HC-12 + Lamp + Lane + Avoidance)")
        print("======================================")
        print("[상태] IDLE")
        print("[알림] 앱 START 전에는 UGV가 움직이지 않습니다.")
        print()

        failure_count = 0
        report_time = time.monotonic()

        # 9. 메인 카메라 & 회피 FSM 루프
        while is_running and cap.isOpened():
            ret, frame = cap.read()

            if not ret or frame is None or frame.size == 0:
                stop_ugv_now()
                failure_count += 1
                if failure_count >= MAX_CAMERA_FAILURES:
                    print("[경고] 카메라 영상 수신 실패", flush=True)
                    with state_lock:
                        mode = "IDLE"
                    reset_avoidance_fsm()
                    send_hc12("CAMERA_ERROR")
                    break
                time.sleep(0.05)
                continue

            failure_count = 0
            frame_time = time.monotonic()

            with state_lock:
                cur_mode = mode
                cur_avoid = avoid_state

            # 차선 인식이 필요한 구간 판단
            need_lane = (not IGNORE_LANE_MODE) and (
                cur_mode in ("IDLE", "MANUAL", "RETURN_ALIGN")
                or (
                    cur_mode in ("DRIVE", "RETURN_DRIVE")
                    and cur_avoid
                    in (AvoidState.LANE_FOLLOWING, AvoidState.RECOVERY_LANE_WAIT)
                )
            )

            if need_lane:
                error, result_image, is_detected, pair, raw_edges, lane_edges_img = (
                    process_lane_frame(frame, lane_tracker, frame_time)
                )
            else:
                error, is_detected, pair = 0.0, False, None
                result_image = frame
                raw_edges = lane_edges_img = None

            left_d, front_d, right_d = read_distances(ultrasonic)

            with state_lock:
                if not is_running:
                    break
                shared_camera_time = frame_time
                if need_lane:
                    shared_error = error
                    lane_detected = is_detected
                    shared_frame_seq += 1
                    shared_frame_time = frame_time

            run_avoidance_fsm(is_detected, frame, pair, left_d, front_d, right_d)

            now = time.monotonic()
            if now - report_time >= TERMINAL_LOG_INTERVAL_S:
                gyro_ang, _, _ = get_gyro_snapshot()
                with state_lock:
                    mon_mode = mode
                    mon_avoid = avoid_state.name
                print(
                    f"[MONITOR] Mode: {mon_mode:<12} | FSM: {mon_avoid:<22} | "
                    f"US F:{front_d:5.1f} L:{left_d:5.1f} R:{right_d:5.1f} | "
                    f"Gyro:{gyro_ang:6.1f} | Err:{error:+5.1f}",
                    flush=True,
                )
                report_time = now

            if SHOW_WINDOWS:
                cv2.imshow(LANE_WINDOW, result_image)
                if raw_edges is not None and lane_edges_img is not None:
                    cv2.imshow(CANNY_WINDOW, np.hstack((raw_edges, lane_edges_img)))
                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), ord("Q"), 27):
                    break

        if control_failure:
            print(f"[에러] 제어 오류: {control_failure}", flush=True)

    except KeyboardInterrupt:
        print("\n[알림] Ctrl+C 감지", flush=True)
    except Exception:
        traceback.print_exc()

    finally:
        print("[알림] 시스템 안전 종료 중...", flush=True)
        is_running = False

        if control_thread is not None:
            control_thread.join(timeout=1.0)
        if ugv_rx_thread is not None:
            ugv_rx_thread.join(timeout=1.0)
        if hc12_thread is not None:
            hc12_thread.join(timeout=1.0)

        try:
            for _ in range(3):
                stop_ugv_now()
                time.sleep(0.05)
        except Exception:
            pass

        try:
            set_lamp(False)
            if lamp_serial:
                lamp_serial.close()
        except Exception:
            pass

        try:
            if ultrasonic is not None:
                ultrasonic.stop()
        except Exception:
            pass

        try:
            if cap is not None:
                cap.release()
        except Exception:
            pass

        try:
            if hc12_serial:
                hc12_serial.close()
        except Exception:
            pass

        try:
            if ugv_serial:
                ugv_control.stop_ugv(ugv_serial)
        except Exception:
            pass

        if SHOW_WINDOWS:
            cv2.destroyAllWindows()

        print("[종료] 완료", flush=True)


if __name__ == "__main__":
    main()