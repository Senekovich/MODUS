"""④ 位置と向きを推定し、左右のモーター指令を計算する。部品を使わない計算だけのファイルです。

座標: x=東向き[m], y=北向き[m]。方位: 北=0度で時計回り。
"""
import math

EARTH_R = 6378137.0


def wrap180(angle):
    """角度を -180〜180 に直す（350度と10度の差を -20度 として扱うため）。"""
    return (angle + 180.0) % 360.0 - 180.0


def to_xy(lat, lon, lat0, lon0):
    """緯度経度を、原点(lat0, lon0)からの東・北の距離[m]にする（数百mなら誤差は無視できる）。"""
    x = math.radians(lon - lon0) * EARTH_R * math.cos(math.radians(lat0))
    y = math.radians(lat - lat0) * EARTH_R
    return x, y


def distance_bearing(lat1, lon1, lat2, lon2):
    """2点間の距離[m]と方位[度]（ハーバサインの公式: 地球を球とみなす計算）。"""
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp, dl = p2 - p1, math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    distance = 2 * EARTH_R * math.atan2(math.sqrt(a), math.sqrt(1 - a))
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    return distance, math.degrees(math.atan2(y, x)) % 360.0


def dot(a, b):
    return sum(i * j for i, j in zip(a, b))


def normalize(v):
    length = math.sqrt(dot(v, v))
    return tuple(i / length for i in v) if length > 1e-6 else (0.0, 0.0, 1.0)


def quat_rotate(q, v):
    """四元数 q で、機体から見たベクトル v を地面から見たベクトルに回転する。"""
    w, x, y, z = q
    tx = 2 * (y * v[2] - z * v[1])
    ty = 2 * (z * v[0] - x * v[2])
    tz = 2 * (x * v[1] - y * v[0])
    return (v[0] + w * tx + (y * tz - z * ty),
            v[1] + w * ty + (z * tx - x * tz),
            v[2] + w * tz + (x * ty - y * tx))


def compass_from_quat(q, forward):
    """機体の前方向が、地面の上でどちらを向いているか[度]。"""
    f = quat_rotate(q, forward)
    return math.degrees(math.atan2(f[0], f[1])) % 360.0


class HeadingEstimator:
    """向きの推定: 素早い変化はジャイロ（回転の速さを測る）で追い、
    ゆっくりしたずれは地磁気とGPSの進行方向で直す。"""

    MAG_GAIN = 0.3         # 1秒あたり地磁気に寄せる割合
    COG_GAIN = 0.2         # GPSの進行方向に寄せる割合
    MIN_COG_SPEED = 0.6    # これより遅いとGPSの進行方向は当てにならない [m/s]

    def __init__(self, forward=(1, 0, 0), heading_sign=1, gyro_sign=1, declination=-7.0):
        self.forward = tuple(forward)
        self.heading_sign = heading_sign
        self.gyro_sign = gyro_sign
        self.offset = declination      # 地磁気の向き + offset = 本当の向き
        self.learned = False           # offset をGPSから学習できたか
        self.heading = None
        self.rate = 0.0                # 回転の速さ [度/秒] 右回りが＋
        self.compass_raw = None
        self._s = 0.0
        self._c = 0.0
        self._n = 0

    def update_imu(self, imu, dt):
        up = normalize(imu.gravity) if imu.gravity else (0.0, 0.0, 1.0)
        # 鉛直軸まわりの回転だけを取り出すので、センサの取り付け角度に左右されない
        self.rate = -self.gyro_sign * dot(imu.gyro, up)
        if self.heading is not None:
            self.heading = (self.heading + self.rate * dt) % 360.0
        if imu.quat is None:
            return
        self.compass_raw = (self.heading_sign * compass_from_quat(imu.quat, self.forward)) % 360.0
        strength = math.sqrt(dot(imu.mag, imu.mag))       # 地球の磁気は日本で約46µT
        mag_ok = imu.calib[3] >= 1 and 20.0 < strength < 75.0
        compass = (self.compass_raw + self.offset) % 360.0
        if self.heading is None:
            self.heading = compass
        elif mag_ok:
            gain = min(1.0, self.MAG_GAIN * dt)
            self.heading = (self.heading + gain * wrap180(compass - self.heading)) % 360.0

    def update_gps(self, course, speed, straight):
        """直進中のGPSの進行方向を使って、ずれを直す。"""
        if course is None or speed is None or speed < self.MIN_COG_SPEED or not straight:
            return
        if self.heading is None:
            self.heading = course
        self.heading = (self.heading + self.COG_GAIN * wrap180(course - self.heading)) % 360.0
        if self.compass_raw is None:
            return
        diff = math.radians(course - self.compass_raw)
        self._s = 0.9 * self._s + math.sin(diff)    # 角度の平均は sin と cos で取る
        self._c = 0.9 * self._c + math.cos(diff)
        self._n += 1
        if self._n >= 3:
            self.offset = math.degrees(math.atan2(self._s, self._c))
            if not self.learned:
                self.heading = (self.compass_raw + self.offset) % 360.0
                self.learned = True


class PositionEstimator:
    """位置の推定（簡易カルマンフィルタ: 予測とGPSの値を、確からしさに応じて混ぜる方法）。
    GPSが途切れても、向きと速さから位置を予測し続ける。"""

    GPS_ERROR = 2.5        # HDOP=1 の時のGPSの誤差の目安 [m]

    def __init__(self):
        self.x = None
        self.y = None
        self.var = 0.0     # 推定のばらつき（分散 = 誤差の2乗の目安）
        self._rejects = 0

    @property
    def sigma(self):
        return math.sqrt(self.var)

    def reset(self, x, y, var):
        self.x, self.y, self.var = x, y, var
        self._rejects = 0

    def predict(self, dt, speed, heading):
        if self.x is None:
            return
        if heading is not None:
            self.x += speed * math.sin(math.radians(heading)) * dt
            self.y += speed * math.cos(math.radians(heading)) * dt
            spread = 0.3 + 0.3 * abs(speed)
        else:
            spread = 0.5 + abs(speed)
        self.var += spread * spread * dt

    def update(self, x, y, hdop):
        """GPSの値を取り込む。飛び値（急に遠くへ飛んだ値）は捨てる。"""
        r = (max(hdop, 0.8) * self.GPS_ERROR) ** 2
        if self.x is None:
            self.reset(x, y, r)
            return True
        dx, dy = x - self.x, y - self.y
        if dx * dx + dy * dy > 16.0 * (self.var + r):      # 4σより大きい = 外れ値
            self._rejects += 1
            if self._rejects < 5:
                return False
            self.reset(x, y, r)       # 5回続くなら、推定の方が間違っていたとみなす
            return True
        k = self.var / (self.var + r)                      # カルマンゲイン（GPSをどれだけ信じるか）
        self.x += k * dx
        self.y += k * dy
        self.var *= (1.0 - k)
        self._rejects = 0
        return True


def steer(error, rate, base, cfg):
    """向きのずれ error[度]（＋は目標が右）と回転の速さ rate[度/秒] から左右の指令を作る。
    PD制御（ずれの大きさに比例して曲げ、回る勢いでブレーキをかける）。"""
    turn = cfg.KP * error - cfg.KD * rate
    if abs(error) > cfg.PIVOT_ANGLE:           # 大きくずれていたら、その場で向きを変える
        base = 0.0
        turn = max(-0.6, min(0.6, turn))
        if abs(turn) < 0.25:
            turn = math.copysign(0.25, error)
    else:
        turn = max(-0.5, min(0.5, turn))
        base *= max(0.3, math.cos(math.radians(error)))
    left, right = base + turn, base - turn
    biggest = max(abs(left), abs(right), 1.0)
    return left / biggest, right / biggest
