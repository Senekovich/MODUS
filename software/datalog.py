"""記録: 大会で提出する「制御履歴」（測った値と、モーターへ出した指令の時系列）を残す。"""
import csv
import os
import time

COLUMNS = [
    "t", "utc", "state", "lat", "lon", "alt", "hdop", "sats", "gps_speed", "gps_course",
    "x", "y", "target_x", "target_y", "dist", "bearing", "heading", "compass_offset",
    "yaw_rate", "ax", "ay", "az", "gx", "gy", "gz", "mx", "my", "mz",
    "cal_sys", "cal_gyro", "cal_accel", "cal_mag", "upness",
    "cmd_left", "cmd_right", "duty_left", "duty_right",
    "cone_bearing", "cone_dist", "cone_area", "baro_alt", "inverted", "lifted",
]


class DataLog:
    def __init__(self, directory):
        os.makedirs(directory, exist_ok=True)
        number = 1        # ラズパイの時計がずれていても上書きしないように連番にする
        while os.path.exists(os.path.join(directory, f"flight_{number:03d}.csv")):
            number += 1
        self.path = os.path.join(directory, f"flight_{number:03d}.csv")
        self.file = open(self.path, "w", newline="", encoding="utf-8")
        self.writer = csv.DictWriter(self.file, fieldnames=COLUMNS, extrasaction="ignore")
        self.writer.writeheader()
        self._flushed = self._synced = time.monotonic()

    def write(self, row):
        self.writer.writerow(row)
        now = time.monotonic()
        if now - self._flushed > 1.0:
            self.file.flush()
            self._flushed = now
        if now - self._synced > 5.0:       # 急な電源断でも直前まで残るようにする
            os.fsync(self.file.fileno())
            self._synced = now

    def close(self):
        if not self.file.closed:
            self.file.flush()
            os.fsync(self.file.fileno())
            self.file.close()
