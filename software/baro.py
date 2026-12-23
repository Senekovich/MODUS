"""（任意）気圧センサ BMP280 / BME280。高さの変化がGPSよりずっと細かく分かるので、落下判定が確実になる。
付いていなければ何もしません。

単体テスト:  python3 baro.py
"""
import struct
import time


def compensate(adc_t, adc_p, cal):
    """生の値を 温度[℃] と 気圧[Pa] に直す（Bosch社データシートの計算式）。"""
    t1, t2, t3, p1, p2, p3, p4, p5, p6, p7, p8, p9 = cal
    var1 = (adc_t / 16384.0 - t1 / 1024.0) * t2
    var2 = ((adc_t / 131072.0 - t1 / 8192.0) ** 2) * t3
    t_fine = var1 + var2
    temperature = t_fine / 5120.0
    var1 = t_fine / 2.0 - 64000.0
    var2 = var1 * var1 * p6 / 32768.0
    var2 = var2 + var1 * p5 * 2.0
    var2 = var2 / 4.0 + p4 * 65536.0
    var1 = (p3 * var1 * var1 / 524288.0 + p2 * var1) / 524288.0
    var1 = (1.0 + var1 / 32768.0) * p1
    if var1 == 0:
        return temperature, None
    pressure = 1048576.0 - adc_p
    pressure = (pressure - var2 / 4096.0) * 6250.0 / var1
    var1 = p9 * pressure * pressure / 2147483648.0
    var2 = pressure * p8 / 32768.0
    pressure = pressure + (var1 + var2 + p7) / 16.0
    return temperature, pressure


def altitude(pressure, ground_pressure):
    """地面の気圧との差から高さ[m]を計算する。"""
    return 44330.0 * (1.0 - (pressure / ground_pressure) ** (1.0 / 5.255))


class Barometer:
    def __init__(self, bus_factory, buses, addresses, samples=20):
        self.bus = None
        self.address = None
        for number in buses:
            try:
                bus = bus_factory(number)
            except OSError:
                continue
            for address in addresses:
                try:
                    if bus.read_byte_data(address, 0xD0) in (0x58, 0x60):
                        self.bus, self.address = bus, address
                        break
                except OSError:
                    pass
            if self.bus is not None:
                break
            bus.close()
        if self.bus is None:
            raise OSError("気圧センサは見つかりません（付けていなければ問題なし）")
        raw = bytes(self.bus.read_i2c_block_data(self.address, 0x88, 24))
        self.cal = struct.unpack("<HhhHhhhhhhhh", raw)
        self.bus.write_byte_data(self.address, 0xF5, 0x08)   # 平滑化フィルタ
        self.bus.write_byte_data(self.address, 0xF4, 0x57)   # 連続測定
        time.sleep(0.1)
        values = []
        for _ in range(samples):
            values.append(self._pressure())
            time.sleep(0.05)
        values.sort()
        self.ground = values[len(values) // 2]   # 起動した場所を高さ0mとする
        self.alt = 0.0
        self.vspeed = 0.0
        self._t = time.monotonic()

    def _pressure(self):
        d = self.bus.read_i2c_block_data(self.address, 0xF7, 6)
        adc_p = (d[0] << 12) | (d[1] << 4) | (d[2] >> 4)
        adc_t = (d[3] << 12) | (d[4] << 4) | (d[5] >> 4)
        return compensate(adc_t, adc_p, self.cal)[1]

    def read(self):
        """(地面からの高さ[m], 上下の速さ[m/s]) を返す。読めなければ None。"""
        now = time.monotonic()
        dt = now - self._t
        if dt < 0.1:
            return self.alt, self.vspeed
        try:
            height = altitude(self._pressure(), self.ground)
        except (OSError, TypeError):
            return None if dt > 1.0 else (self.alt, self.vspeed)
        self.vspeed = 0.7 * self.vspeed + 0.3 * (height - self.alt) / dt
        self.alt, self._t = height, now
        return self.alt, self.vspeed


def main():
    from smbus2 import SMBus
    import config as cfg
    baro = Barometer(SMBus, cfg.I2C_BUSES, cfg.BARO_ADDRESSES)
    print("高さを表示します（Ctrl+C で終了）")
    try:
        while True:
            print(baro.read())
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
