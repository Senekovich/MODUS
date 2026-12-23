"""CanSat の起動点。既定ではセンサー監視のみ。走行には --drive が必要。"""
import argparse
from contextlib import ExitStack
import logging
import math
import time

import config as cfg
from datalog import DataLog
from landing import LandingDetector, LANDED
from navigation import HeadingEstimator, distance_bearing, steer, wrap180

log = logging.getLogger("cansat")


def validate_drive():
    if not cfg.USE_GPS or not cfg.USE_IMU:
        raise ValueError("走行には GPS と IMU が必要です")
    if cfg.TARGET_LAT is None or cfg.TARGET_LON is None:
        raise ValueError("config.py の TARGET_LAT / TARGET_LON を設定してください")
    if not (-90 <= cfg.TARGET_LAT <= 90 and -180 <= cfg.TARGET_LON <= 180):
        raise ValueError("目標座標の範囲が不正です")
    pins = (*cfg.LEFT_PINS, *cfg.RIGHT_PINS)
    if any(type(pin) is not int or pin < 0 for pin in pins) or len(set(pins)) != 4:
        raise ValueError("左右のモーターピンを重複しない BCM 番号で設定してください")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--drive", action="store_true",
                        help="着地判定後に設定した目標へ走行する")
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    if args.drive:
        try:
            validate_drive()
        except ValueError as exc:
            parser.error(str(exc))

    with ExitStack() as resources:
        record = DataLog(cfg.LOG_DIR)
        resources.callback(record.close)
        gps = imu = baro = camera = radio = motors = None
        if cfg.USE_GPS:
            import serial
            from gps import GPS
            port = serial.Serial(cfg.GPS_PORT, cfg.GPS_BAUD, timeout=0)
            resources.callback(port.close)
            gps = GPS(port)
        if cfg.USE_IMU or cfg.USE_BARO:
            from smbus2 import SMBus
        if cfg.USE_IMU:
            from imu import BNO055
            calibration = cfg.load_json(cfg.CALIB_FILE, {}) or {}
            imu = BNO055(SMBus, cfg.I2C_BUSES, cfg.BNO055_ADDRESSES,
                         calibration.get("imu_offsets"), cfg.BNO055_EXT_CRYSTAL)
            resources.callback(imu.bus.close)
        if cfg.USE_BARO:
            from baro import Barometer
            baro = Barometer(SMBus, cfg.I2C_BUSES, cfg.BARO_ADDRESSES)
            resources.callback(baro.bus.close)
        if cfg.USE_CAMERA:
            from camera import PiCamera, ConeDetector, CameraWorker
            cam = PiCamera(cfg.CAMERA_SIZE)
            resources.callback(cam.close)
            calibration = cfg.load_json(cfg.CALIB_FILE, {}) or {}
            detector = ConeDetector(cfg, cam.hfov, calibration.get("focal_px"))
            camera = CameraWorker(cam, detector, cfg.PHOTO_DIR)
            # カメラ本体は上の callback で閉じる。
            resources.callback(lambda: camera._thread.join(timeout=2.0)
                               if camera._thread else None)
            resources.callback(setattr, camera, "_stop", True)
        if cfg.USE_TELEMETRY:
            import serial
            from telemetry import Telemetry
            port = serial.Serial(cfg.LORA_PORT, cfg.LORA_BAUD, timeout=0, write_timeout=0.5)
            resources.callback(port.close)
            radio = Telemetry(port, cfg.LORA_TEMPLATE)
        if args.drive:
            from actuators import Motors
            motors = Motors(cfg)
            resources.callback(motors.close)

        landing = LandingDetector(cfg)
        heading = HeadingEstimator(cfg.FORWARD_AXIS, cfg.HEADING_SIGN,
                                   cfg.GYRO_SIGN, cfg.DECLINATION_DEG)
        start = last = time.monotonic()
        next_status = start
        reached = False
        log.info("起動しました。記録先 %s / 走行 %s", record.path, args.drive)
        try:
            while True:
                now = time.monotonic()
                dt = min(now - last, 0.2)
                last = now
                if gps:
                    gps.update()
                fix = gps.position() if gps else None
                speed, course = gps.motion() if gps else (None, None)
                motion = imu.read() if imu else None
                pressure = baro.read() if baro else None
                if motion:
                    heading.update_imu(motion, dt)
                straight = bool(motors and abs(motors.command[0] - motors.command[1]) < 0.1
                                and sum(motors.command) > 0)
                heading.update_gps(course, speed, straight)
                state = landing.update(now, motion, fix, pressure, False, speed)
                distance = bearing = None
                left = right = 0.0
                if fix and cfg.TARGET_LAT is not None and cfg.TARGET_LON is not None:
                    distance, bearing = distance_bearing(fix.lat, fix.lon,
                                                         cfg.TARGET_LAT, cfg.TARGET_LON)
                if motors:
                    if state == LANDED and fix and motion and heading.heading is not None and distance is not None:
                        reached = reached or distance <= cfg.GOAL_RADIUS_M
                        if not reached:
                            left, right = steer(wrap180(bearing - heading.heading),
                                                heading.rate, cfg.BASE_SPEED, cfg)
                    if left == right == 0.0:
                        motors.stop()
                    else:
                        motors.set(left, right)
                if camera:
                    camera.enabled = state == LANDED
                detection = camera.latest()[0] if camera else None
                row = dict(t=round(now - start, 3), state=state,
                           lat=fix.lat if fix else None, lon=fix.lon if fix else None,
                           alt=fix.alt if fix else None, hdop=fix.hdop if fix else None,
                           sats=fix.sats if fix else None, gps_speed=speed, gps_course=course,
                           dist=distance, bearing=bearing, heading=heading.heading,
                           compass_offset=heading.offset, yaw_rate=heading.rate,
                           cmd_left=left, cmd_right=right, lifted=landing.lifted,
                           baro_alt=pressure[0] if pressure else None,
                           cone_bearing=detection.bearing if detection else None,
                           cone_dist=detection.distance if detection else None,
                           cone_area=detection.area_ratio if detection else None)
                if motion:
                    for prefix, values in (("a", motion.accel), ("g", motion.gyro), ("m", motion.mag)):
                        row.update(zip((prefix + axis for axis in "xyz"), values))
                    row.update(zip(("cal_sys", "cal_gyro", "cal_accel", "cal_mag"), motion.calib))
                if motors:
                    row.update(zip(("duty_left", "duty_right"), motors.duty))
                record.write(row)
                if now >= next_status:
                    log.info("状態 %s / GPS %s / 方位 %s / 目標距離 %s",
                             state, "有効" if fix else "なし",
                             round(heading.heading, 1) if heading.heading is not None else "-",
                             round(distance, 1) if distance is not None else "-")
                    if radio:
                        radio.send("TC", [round(now - start, 1), state,
                                         fix.lat if fix else "", fix.lon if fix else "",
                                         fix.hdop if fix else "", fix.sats if fix else "",
                                         distance, bearing, heading.heading, left, right,
                                         detection.distance if detection else "", "OK"])
                    next_status = now + cfg.STATUS_INTERVAL_S
                time.sleep(max(0.0, 1.0 / cfg.LOOP_HZ - (time.monotonic() - now)))
        except KeyboardInterrupt:
            log.info("停止します")


if __name__ == "__main__":
    main()
