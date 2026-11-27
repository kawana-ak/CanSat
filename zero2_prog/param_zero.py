"""
CanSat / Zero2 parameters.

v9 additions:
- 2-marker recovery bbox
- 3-minute search timeout
- timeout rush stop bbox / absolute bound
"""


class Param:
    MAIN_END_HANDSHAKE = 10

    UART_pico_tx = 23
    UART_pico_rx = 24
    UART_baudrate = 38400

    TASK_HANDSHAKE_SLEEP = 1
    TASK_HANDSHAKE_ERROR_COUNT = 500

    AICAM_WIDTH = 310
    AICAM_ANGLE_COEFFICIENT = 0.0032
    AICAM_TARGET_SIZE = 8000




# ======================================================================
# 3D Scan mission parameters
# ======================================================================
# 3D scan output. zero2_task.py creates this directory automatically.
Param.SCAN_3D_OUTPUT_DIR = "log/3dscan"

# Save one camera image, then run the LiDAR/servo 3D scan twice.
Param.SCAN_3D_COUNT = 1

# Duration of EACH 3D scan.
Param.SCAN_3D_DURATION_SEC = 1.0

# LiDAR horizontal angle correction.
Param.SCAN_3D_LIDAR_ANGLE_OFFSET_DEG = 0.0

# Camera still-image retry settings.
Param.SCAN_3D_PHOTO_RETRY_COUNT = 3
Param.SCAN_3D_PHOTO_RETRY_INTERVAL_SEC = 0.20

# Delay between scan 1 and scan 2.
Param.SCAN_3D_INTER_SCAN_DELAY_SEC = 0.50

# ======================================================================
# ★ 現地調整エリア: 0 m SEARCH
# ======================================================================
Param.ZERO_M_GOAL_SEARCH_STEP_STEER = 1.00
Param.ZERO_M_GOAL_SEARCH_STEP_SPEED = 80
Param.ZERO_M_GOAL_SEARCH_STEP_SEC = 0.20
Param.ZERO_M_GOAL_SEARCH_LOOK_SEC = 0.35
Param.ZERO_M_GOAL_SEARCH_INTERESTING_LOOK_SEC = 0.50
Param.ZERO_M_GOAL_SEARCH_RELOCATE_AFTER_SEC = 8.0
Param.ZERO_M_GOAL_SEARCH_RELOCATE_STEER = 0.00
Param.ZERO_M_GOAL_SEARCH_RELOCATE_SPEED = 80
Param.ZERO_M_GOAL_SEARCH_RELOCATE_SEC = 0.35
Param.ZERO_M_GOAL_SEARCH_RELOCATE_LOOK_SEC = 0.45


# ======================================================================
# ★ 追加: 離れすぎた場合の単純接近
# ======================================================================
# SEARCH中に2球見えている場合だけ使用する。
# 2球のうち「一番大きいbbox」がこの値以下なら、
# ゴールから離れすぎているとみなし、その一番大きい球へ接近する。
#
# bbox比や小さい方の選択、3分タイムアウトは使わない。
# 一番大きいbboxがこの値を超えたら、元の「2球 -> ROTATE」へ戻る。
Param.ZERO_M_GOAL_FAR_APPROACH_BBOX_SIZE = 5000.0


# ======================================================================
# ★ 現地調整エリア: ESCAPE
# ======================================================================
Param.ZERO_M_GOAL_ESCAPE_TURN_STEER = 2.00
Param.ZERO_M_GOAL_ESCAPE_TURN_SPEED = 75
Param.ZERO_M_GOAL_ESCAPE_TURN_MIN_SEC = 0.20
Param.ZERO_M_GOAL_ESCAPE_TURN_DISAPPEAR_MIN_SEC = 0.35
Param.ZERO_M_GOAL_ESCAPE_TURN_MAX_SEC = 0.70
Param.ZERO_M_GOAL_ESCAPE_TURN_EXIT_ANGLE_DEG = 25.0
Param.ZERO_M_GOAL_ESCAPE_CLEAR_PULSE_SEC = 0.20
Param.ZERO_M_GOAL_ESCAPE_CHECK_SETTLE_SEC = 0.20
Param.ZERO_M_GOAL_ESCAPE_MISSING_CONFIRM_FRAMES = 3
Param.ZERO_M_GOAL_ESCAPE_BBOX_IMPROVE_RATIO = 0.90
Param.ZERO_M_GOAL_ESCAPE_MAX_ATTEMPTS = 3


# ======================================================================
# ★ 現地調整エリア: 近距離ESCAPE判定 / 3球geometry / STOP
# ======================================================================
Param.ZERO_M_GOAL_ONE_MARKER_ESCAPE_BBOX_SIZE = 18000.0
Param.ZERO_M_GOAL_ONE_MARKER_ESCAPE_CONFIRM_FRAMES = 2
Param.ZERO_M_GOAL_ONE_MARKER_ESCAPE_CONFIRM_WINDOW_SEC = 0.40
Param.ZERO_M_GOAL_ONE_MARKER_ESCAPE_IMMEDIATE_BBOX_SIZE = 80000.0
Param.ZERO_M_GOAL_GEOMETRY_CONFIRM_GRACE_SEC = 0.35
Param.ZERO_M_GOAL_INITIAL_ESCAPE_TRIGGER_BBOX_SIZE = 18000.0
Param.ZERO_M_GOAL_MIDDLE_SMALL_RATIO = 0.82
Param.ZERO_M_GOAL_MIDDLE_MIN_GAP_DEG = 6.0
Param.ZERO_M_GOAL_LOCK_CONFIRM_FRAMES = 3
Param.ZERO_M_GOAL_STOP_SIZE = 18000.0


# ======================================================================
# ★ 現地調整エリア: APPROACH
# ======================================================================
Param.ZERO_M_GOAL_APPROACH_SPEED = 75
Param.ZERO_M_GOAL_CENTER_DEADZONE_DEG = 4.0
Param.ZERO_M_GOAL_STEER_FULL_SCALE_DEG = 35.0
Param.ZERO_M_GOAL_TRACK_MAX_JUMP_DEG = 20.0
Param.ZERO_M_GOAL_TARGET_LOST_GRACE_SEC = 0.35
Param.ZERO_M_GOAL_APPROACH_TIMEOUT_SEC = 8.0


# ======================================================================
# Existing GoalApproach start kick
# ======================================================================
Param.GOALAPP_START_KICK_SEC = 0.20
Param.GOALAPP_START_KICK_SPEED = 90


# ======================================================================
# ZERO_M POST_GOAL v8
# ======================================================================
Param.ZERO_M_GOAL_POST_TIMEOUT_SEC = 4.0
Param.ZERO_M_GOAL_POST_SCAN_STEER = 2.00
Param.ZERO_M_GOAL_POST_SCAN_SPEED = 90
Param.ZERO_M_GOAL_POST_SCAN_PULSE_SEC = 0.10
Param.ZERO_M_GOAL_POST_SCAN_LOOK_SEC = 0.25
Param.ZERO_M_GOAL_POST_BBOX_RATIO_OK = 0.80
Param.ZERO_M_GOAL_POST_FIND4_TIMEOUT_SEC = 2.50
Param.ZERO_M_GOAL_POST_ALIGN_DEADZONE_DEG = 6.0
Param.ZERO_M_GOAL_POST_ALIGN_STEER = 2.00
Param.ZERO_M_GOAL_POST_ALIGN_SPEED = 60
Param.ZERO_M_GOAL_POST_ALIGN_SEC = 0.08
Param.ZERO_M_GOAL_POST_FORWARD_SPEED = 60
Param.ZERO_M_GOAL_POST_FORWARD_SEC = 0.10
Param.ZERO_M_GOAL_POST_CORRECTION_LOOK_SEC = 0.20
Param.ZERO_M_GOAL_POST_MAX_CORRECTIONS = 2


# ======================================================================
# AI Camera / LiDAR
# ======================================================================
Param.AICAM_FPS = 15

Param.CAMERA_THREAD_NAME = "IMX500Reader"
Param.CAMERA_THREAD_JOIN_TIMEOUT = 1.5
Param.CAMERA_DATA_MAX_AGE = 0.35

Param.LIDAR_PORT = "/dev/serial0"
Param.LIDAR_BAUDRATE = 230400
Param.LIDAR_SERIAL_TIMEOUT = 0.02
Param.LIDAR_THREAD_NAME = "YDLidarUARTReader"
Param.LIDAR_THREAD_READ_SIZE = 4096
Param.LIDAR_THREAD_JOIN_TIMEOUT = 1.5
Param.LIDAR_POINT_BYTES = 0
Param.LIDAR_MAX_SAMPLES_PER_PACKET = 100
Param.LIDAR_MIN_POINTS_PER_SCAN = 80
Param.LIDAR_MAX_POINTS_PER_SCAN = 1200
Param.LIDAR_MAX_BUFFER_BYTES = 65536
Param.LIDAR_FRESH_SCAN_TIMEOUT = 0.35
Param.LIDAR_SCAN_MAX_AGE = 1.0
Param.LIDAR_INIT_WAIT = 1.0
Param.LIDAR_DIAG_LOG_INTERVAL = 2.0
Param.LIDAR_CONSOLE_DIAG = True

Param.LIDAR_CLUSTER_MAX_POINT_GAP_M = 0.10
Param.LIDAR_CLUSTER_MAX_ANGLE_GAP_DEG = 2.0
Param.LIDAR_CLUSTER_MIN_POINTS = 3
Param.LIDAR_CLUSTER_CAMERA_MATCH_DEG = 5.0


# ======================================================================
# 0 m internal parameters
# ======================================================================
Param.ZERO_M_GOAL_MIN_SCORE = 0.50
Param.ZERO_M_GOAL_MIN_MOVING_SPEED = 75

Param.ZERO_M_GOAL_SEARCH_STEER = 0.65
Param.ZERO_M_GOAL_SEARCH_SPEED = 75
Param.ZERO_M_GOAL_ESCAPE_STEER = 1.00
Param.ZERO_M_GOAL_ESCAPE_SPEED = 70

Param.ZERO_M_GOAL_INITIAL_ESCAPE_MIN_SEC = 0.30
Param.ZERO_M_GOAL_INITIAL_ESCAPE_MAX_SEC = 1.20
Param.ZERO_M_GOAL_INITIAL_ESCAPE_EXIT_SIZE = 18000.0
Param.ZERO_M_GOAL_ESCAPE_TURN_SEC = 0.35
Param.ZERO_M_GOAL_ESCAPE_CLEAR_MIN_SEC = 0.60
Param.ZERO_M_GOAL_ESCAPE_CLEAR_MAX_SEC = 1.20
Param.ZERO_M_GOAL_ESCAPE_EXIT_BBOX_SIZE = 18000.0

Param.ZERO_M_GOAL_STOP_CONFIRM_FRAMES = 1
Param.ZERO_M_GOAL_STOP_FILTER_FRAMES = 1

Param.ZERO_M_GOAL_MOTOR_SEND_INTERVAL_SEC = 0.25
Param.ZERO_M_GOAL_STEER_RESEND_DELTA = 0.05
Param.ZERO_M_GOAL_STOP_REPEAT_COUNT = 3
Param.ZERO_M_GOAL_STOP_REPEAT_INTERVAL_SEC = 0.010
Param.ZERO_M_GOAL_LOG_INTERVAL_SEC = 0.20

Param.ZERO_M_GOAL_CONTROL_PERIOD_SEC = 0.05
Param.ZERO_M_GOAL_SYNC_TX_INTERVAL_SEC = 0.30
Param.ZERO_M_GOAL_SYNC_TIMEOUT_SEC = 8.0
