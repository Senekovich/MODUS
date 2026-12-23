"""CanSat 設定。実機の配線と仕様を確認して変更してください。"""
import json
from pathlib import Path

BASE_DIR = Path(__file__).resolve().parent
CALIB_FILE = str(BASE_DIR / "calibration.json")
PHOTO_DIR = str(BASE_DIR / "photos")
LOG_DIR = str(BASE_DIR / "logs")

def load_json(path, default=None):
    """存在しない、または壊れた JSON は既定値を返す。"""
    try:
        with open(path, encoding="utf-8") as file:
            return json.load(file)
    except (OSError, ValueError):
        return default

# 起動する機器。未接続の機器は False にしてください。
USE_GPS = True
USE_IMU = True
USE_BARO = False
USE_CAMERA = False
USE_TELEMETRY = False
LOOP_HZ = 20
STATUS_INTERVAL_S = 1.0

# シリアルポートと I2C
GPS_PORT = "/dev/serial0"
GPS_BAUD = 9600
I2C_BUSES = (1,)
BNO055_ADDRESSES = (0x28, 0x29)
BNO055_EXT_CRYSTAL = False
BARO_ADDRESSES = (0x76, 0x77)
LORA_PORT = "/dev/ttyUSB0"
LORA_BAUD = 9600
LORA_TEMPLATE = "{line}\r\n"

# モータードライバの設定。ピンは未設定。番号は BCM 方式。
MOTOR_DRIVER = "in_in"
LEFT_PINS = (None, None)
RIGHT_PINS = (None, None)
LEFT_ENABLE_PIN = None
RIGHT_ENABLE_PIN = None
MOTOR_STANDBY_PIN = None
LEFT_INVERT = False
RIGHT_INVERT = False
MIN_DUTY = 0.15
MAX_DUTY = 0.60
ACCEL_LIMIT = 1.0
BURN_PIN = None

# 着地判定の初期値。実機の試験結果に合わせて調整が必要。
BARO_LIFT_M = 5.0
GPS_LIFT_M = 15.0
FREEFALL_ACCEL = 3.0
FREEFALL_TIME_S = 0.15
ALLOW_UNARMED_DROP = False
MIN_DESCENT_S = 2.0
STILL_GYRO_DPS = 8.0
STILL_ACCEL_TOL = 1.0
STILL_TIME_S = 3.0
AIRBORNE_TIMEOUT_S = 180.0

# カメラと画像処理
CAMERA_SIZE = (1280, 720)
DETECT_WIDTH = 640
RED_HUE_LOW = 10
RED_HUE_HIGH = 170
RED_SAT_MIN = 100
RED_VAL_MIN = 60
CONE_HEIGHT_M = 0.30
CONE_WIDTH_M = 0.20

# 走行計算用の初期値
KP = 0.015
KD = 0.005
PIVOT_ANGLE = 45.0

# 走行先。実測した緯度・経度を設定してください。
TARGET_LAT = None
TARGET_LON = None
GOAL_RADIUS_M = 3.0
BASE_SPEED = 0.35
FORWARD_AXIS = (1, 0, 0)
HEADING_SIGN = 1
GYRO_SIGN = 1
DECLINATION_DEG = -7.0
