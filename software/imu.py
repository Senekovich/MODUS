"""② 九軸センサ BNO055: I2C（2本の線でセンサと話す通信方式）で読んだ生の数値を、単位つきの値に直す。

単体テスト:  python3 imu.py
"""
import math
import struct
import time
from dataclasses import dataclass

CHIP_ID_REG = 0x00
CHIP_ID = 0xA0
PAGE_ID = 0x07
DATA_START = 0x08      # ここから32バイト: 加速度・地磁気・角速度・オイラー角・四元数
LINEAR_START = 0x28    # ここから14バイト: 重力を除いた加速度・重力・温度・校正状態
UNIT_SEL = 0x3B
OPR_MODE = 0x3D
PWR_MODE = 0x3E
SYS_TRIGGER = 0x3F
OFFSET_START = 0x55    # 校正値 22バイト
MODE_CONFIG = 0x00
MODE_NDOF = 0x0C       # 9軸すべてを使うモード


@dataclass
class ImuData:
    accel: tuple       # 加速度（重力込み） [m/s^2]
    mag: tuple         # 地磁気 [µT]
    gyro: tuple        # 角速度 [度/秒]
    euler: tuple       # (方位, ロール, ピッチ) [度]
    quat: tuple        # 四元数 (w,x,y,z)（向きを4つの数で表したもの）。無効なら None
    linear: tuple      # 重力を除いた加速度 [m/s^2]
    gravity: tuple     # 重力の向き [m/s^2]。無効なら None
    temp: int          # 温度 [℃]
    calib: tuple       # 校正の進み具合 (全体, 角速度, 加速度, 地磁気) 各0〜3
    t: float


def decode(block1, block2, t):
    """レジスタ（センサ内の番地つきの箱）の生データを、物理の単位に直す。"""
    a = struct.unpack("<16h", bytes(block1))      # 16bit整数が16個（小さい桁が先）
    b = struct.unpack("<6h", bytes(block2[:12]))
    temp = struct.unpack("b", bytes([block2[12]]))[0]
    cal = block2[13]
    quat = tuple(v / 16384.0 for v in a[12:16])   # 1 = 2^14
    if not 0.9 < math.sqrt(sum(q * q for q in quat)) < 1.1:
        quat = None
    gravity = tuple(v / 100.0 for v in b[3:6])
    if not 5.0 < math.sqrt(sum(g * g for g in gravity)) < 15.0:
        gravity = None
    return ImuData(
        accel=tuple(v / 100.0 for v in a[0:3]),   # 100 = 1 m/s^2
        mag=tuple(v / 16.0 for v in a[3:6]),      # 16 = 1 µT
        gyro=tuple(v / 16.0 for v in a[6:9]),     # 16 = 1 度/秒
        euler=tuple(v / 16.0 for v in a[9:12]),   # 16 = 1 度
        quat=quat,
        linear=tuple(v / 100.0 for v in b[0:3]),
        gravity=gravity,
        temp=temp,
        calib=((cal >> 6) & 3, (cal >> 4) & 3, (cal >> 2) & 3, cal & 3),
        t=t,
    )


class BNO055:
    def __init__(self, bus_factory, buses, addresses, offsets=None, ext_crystal=False):
        self._factory = bus_factory
        self._offsets = list(offsets) if offsets else None
        self._ext = ext_crystal
        self.bus = None
        self.bus_number = None
        self.address = None
        self.errors = 0
        self.reinits = 0
        self._fail = 0
        self._last_raw = None
        self._last_change = time.monotonic()
        self._next_recover = 0.0
        self._find(buses, addresses)
        self._configure(reset=True)

    def _find(self, buses, addresses):
        for number in buses:
            try:
                bus = self._factory(number)
            except OSError:
                continue
            for address in addresses:
                try:
                    if bus.read_byte_data(address, CHIP_ID_REG) == CHIP_ID:
                        self.bus, self.bus_number, self.address = bus, number, address
                        return
                except OSError:
                    pass
            bus.close()
        raise OSError("BNO055が見つかりません（配線・I2C設定を確認してください）")

    def _write(self, register, value):
        self.bus.write_byte_data(self.address, register, value)

    def _configure(self, reset):
        self._write(OPR_MODE, MODE_CONFIG)
        time.sleep(0.025)
        if reset:
            try:
                self._write(SYS_TRIGGER, 0x20)
            except OSError:
                pass                      # リセット中は返事をしないことがある
            time.sleep(0.7)
            for _ in range(20):
                try:
                    if self.bus.read_byte_data(self.address, CHIP_ID_REG) == CHIP_ID:
                        break
                except OSError:
                    pass
                time.sleep(0.05)
        self._write(PWR_MODE, 0x00)
        self._write(PAGE_ID, 0x00)
        self._write(UNIT_SEL, 0x00)       # m/s^2, 度/秒, 度, ℃
        self._write(SYS_TRIGGER, 0x80 if self._ext else 0x00)
        if self._offsets and len(self._offsets) == 22:
            self.bus.write_i2c_block_data(self.address, OFFSET_START, self._offsets)
        self._write(OPR_MODE, MODE_NDOF)
        time.sleep(0.03)

    def read(self):
        """読めたら ImuData、だめなら None。壊れても止まらず、自動で再初期化を試す。"""
        now = time.monotonic()
        try:
            block1 = self.bus.read_i2c_block_data(self.address, DATA_START, 32)
            block2 = self.bus.read_i2c_block_data(self.address, LINEAR_START, 14)
        except OSError:
            self.errors += 1
            self._fail += 1
            if self._fail >= 5:
                self._recover(now)
            return None
        self._fail = 0
        raw = bytes(block1) + bytes(block2[:12])
        if raw != self._last_raw:
            self._last_raw, self._last_change = raw, now
        elif now - self._last_change > 2.0:   # 2秒間まったく同じ値 = センサが固まった
            self._recover(now)
            return None
        return decode(block1, block2, now)

    def _recover(self, now):
        if now < self._next_recover:
            return
        self._next_recover = now + 3.0
        self.reinits += 1
        try:
            self._configure(reset=(self.reinits % 2 == 0))
        except OSError:
            self.errors += 1
        self._fail = 0
        self._last_change = time.monotonic()

    def read_offsets(self):
        """今の校正値(22バイト)を読み出す。次回起動時に書き戻すと校正し直さずに済む。"""
        self._write(OPR_MODE, MODE_CONFIG)
        time.sleep(0.025)
        data = list(self.bus.read_i2c_block_data(self.address, OFFSET_START, 22))
        self._write(OPR_MODE, MODE_NDOF)
        time.sleep(0.03)
        self._offsets = data
        return data


def main():
    from smbus2 import SMBus
    import config as cfg
    calib = cfg.load_json(cfg.CALIB_FILE, {})
    imu = BNO055(SMBus, cfg.I2C_BUSES, cfg.BNO055_ADDRESSES, calib.get("imu_offsets"),
                 cfg.BNO055_EXT_CRYSTAL)
    print(f"I2Cバス {imu.bus_number} のアドレス 0x{imu.address:02x} で接続しました（Ctrl+C で終了）")
    try:
        while True:
            d = imu.read()
            if d:
                print(f"方位 {d.euler[0]:6.1f}度  角速度 {tuple(round(v, 1) for v in d.gyro)}  "
                      f"加速度の大きさ {math.sqrt(sum(a * a for a in d.accel)):5.2f}  "
                      f"重力 {d.gravity and tuple(round(v, 1) for v in d.gravity)}  "
                      f"校正(全体,角,加,磁) {d.calib}")
            else:
                print("読み取り失敗")
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
