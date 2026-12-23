"""① GPS: NMEA（GPSが出力する文字データの国際規格）を読み、位置や速さを変数にまとめる。

単体テスト:  python3 gps.py
"""
import datetime as dt
import math
import time
from dataclasses import dataclass

KNOT_TO_MPS = 0.514444


@dataclass
class Fix:
    lat: float      # 緯度 [度]
    lon: float      # 経度 [度]
    alt: float      # 高度 [m]（水平位置より誤差が大きい。無ければ None）
    hdop: float     # 衛星配置による誤差の倍率（小さいほど正確）
    sats: int       # 使っている衛星の数
    t: float        # 受け取った時刻 (time.monotonic)


def checksum_ok(line):
    """$...*XX の XX が、中身を順にXOR（排他的論理和）した値と一致するか（文字化けの検査）。"""
    if not line.startswith("$") or "*" not in line:
        return False
    body, _, given = line[1:].rpartition("*")
    calc = 0
    for ch in body:
        calc ^= ord(ch)
    try:
        return calc == int(given[:2], 16)
    except ValueError:
        return False


def to_degrees(value, hemisphere):
    """NMEAの「度分」表記 (ddmm.mmmm) を、度だけの数に直す。"""
    if not value or hemisphere not in ("N", "S", "E", "W"):
        raise ValueError("位置が空")
    dot = value.index(".")
    degrees = float(value[: dot - 2])
    minutes = float(value[dot - 2:])
    result = degrees + minutes / 60.0
    return -result if hemisphere in ("S", "W") else result


class GPS:
    BAUDS = (9600, 38400, 115200)

    def __init__(self, ser, autobaud=False, max_hdop=4.0):
        self.ser = ser
        self.autobaud = autobaud      # 通信速度が分からない時に順に試す
        self.max_hdop = max_hdop
        self.buf = b""
        self.fix = None               # 最後の有効な位置
        self.speed = None             # 速さ [m/s]
        self.course = None            # 進行方向 [度] 北=0、時計回り
        self.motion_t = -1e9
        self._utc = None
        self._utc_t = 0.0
        self.sentences = 0            # 正しく読めた行数
        self.errors = 0
        self.rejected = 0             # 精度が悪くて捨てた回数
        self._last_ok = time.monotonic()

    def update(self):
        """届いている分だけ読む（届くのを待たない）。新しい位置が来たら True。"""
        try:
            waiting = self.ser.in_waiting
            if waiting:
                self.buf += self.ser.read(waiting)
        except OSError:               # pyserial の SerialException も含まれる
            self.errors += 1
            return False
        if len(self.buf) > 4096:      # 改行の無いゴミが溜まり続けないように
            self.buf = self.buf[-1024:]
        new_fix = False
        while b"\n" in self.buf:
            raw, self.buf = self.buf.split(b"\n", 1)
            line = raw.decode("ascii", "replace").strip()
            if "$" in line:           # 途中から受信した場合は最後の $ 以降を使う
                line = line[line.rfind("$"):]
            if not checksum_ok(line):
                continue
            self.sentences += 1
            self._last_ok = time.monotonic()
            try:
                if self._parse(line):
                    new_fix = True
            except (ValueError, IndexError):
                self.errors += 1
        self._check_baud()
        return new_fix

    def _parse(self, line):
        field = line[1:line.rindex("*")].split(",")
        kind = field[0][2:]           # GPGGA も GNGGA も "GGA" になる
        now = time.monotonic()
        if kind == "GGA":
            quality = int(field[6] or 0)
            if quality not in (1, 2, 4, 5):   # 0=測位できていない, 6=推測値
                return False
            sats = int(field[7] or 0)
            hdop = float(field[8] or 99.0)
            if sats < 4 or hdop > self.max_hdop:
                self.rejected += 1
                return False
            lat = to_degrees(field[2], field[3])
            lon = to_degrees(field[4], field[5])
            if lat == 0.0 and lon == 0.0:
                return False
            alt = float(field[9]) if field[9] else None
            self.fix = Fix(lat, lon, alt, hdop, sats, now)
            return True
        if kind == "RMC" and field[2] == "A":   # A=有効
            self.speed = float(field[7]) * KNOT_TO_MPS if field[7] else None
            self.course = float(field[8]) if field[8] else None
            self.motion_t = now
            if field[1] and field[9]:
                stamp = field[9] + field[1][:6]
                self._utc = dt.datetime.strptime(stamp, "%d%m%y%H%M%S").replace(
                    tzinfo=dt.timezone.utc)
                self._utc_t = now
        return False

    def position(self, max_age=2.5):
        """max_age 秒以内に受け取った位置。古ければ None。"""
        if self.fix is not None and time.monotonic() - self.fix.t <= max_age:
            return self.fix
        return None

    def motion(self, max_age=2.0):
        """(速さ[m/s], 進行方向[度])。古ければ (None, None)。"""
        if time.monotonic() - self.motion_t <= max_age:
            return self.speed, self.course
        return None, None

    def time_utc(self):
        """GPSから得た現在時刻(UTC)。ラズパイの時計はずれることがあるので、こちらを使う。"""
        if self._utc is None:
            return None
        return self._utc + dt.timedelta(seconds=time.monotonic() - self._utc_t)

    def _check_baud(self):
        if not self.autobaud or time.monotonic() - self._last_ok < 5.0:
            return
        current = self.ser.baudrate
        index = self.BAUDS.index(current) if current in self.BAUDS else -1
        try:
            self.ser.baudrate = self.BAUDS[(index + 1) % len(self.BAUDS)]
            self.ser.reset_input_buffer()
        except OSError:
            self.errors += 1
        self.buf = b""
        self._last_ok = time.monotonic()


def average_fixes(fixes):
    """正確な値(HDOPが小さい)ほど重くして平均する。戻り値: (緯度, 経度, ばらつき[m])"""
    weights = [1.0 / max(f.hdop, 0.5) ** 2 for f in fixes]
    total = sum(weights)
    lat = sum(w * f.lat for w, f in zip(weights, fixes)) / total
    lon = sum(w * f.lon for w, f in zip(weights, fixes)) / total
    squares = [((f.lat - lat) * 111132.0) ** 2 +
               ((f.lon - lon) * 111320.0 * math.cos(math.radians(lat))) ** 2 for f in fixes]
    return lat, lon, math.sqrt(sum(squares) / len(squares))


def main():
    import serial
    import config as cfg
    ser = serial.Serial(cfg.GPS_PORT, cfg.GPS_BAUD, timeout=0)
    gps = GPS(ser, autobaud=True, max_hdop=99.0)
    print("GPSを読んでいます（Ctrl+C で終了）")
    last = 0.0
    try:
        while True:
            gps.update()
            if time.monotonic() - last >= 1.0:
                last = time.monotonic()
                fix = gps.position()
                if fix:
                    speed, course = gps.motion()
                    print(f"緯度 {fix.lat:.6f} 経度 {fix.lon:.6f} 衛星 {fix.sats} "
                          f"HDOP {fix.hdop} 速さ {speed} 進行方向 {course}")
                else:
                    print(f"測位待ち… 正しく読めた行 {gps.sentences} 通信速度 {ser.baudrate}")
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()


if __name__ == "__main__":
    main()
