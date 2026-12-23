"""③ カメラ（公式ラズパイカメラ）: 写真を撮って保存し、赤いコーンを探す。

単体テスト:  python3 camera.py
  → 高解像度の写真を1枚保存し、コーン検出の結果を書き込んだ画像も保存します。

大会の注意書き: クレーン車やテントが赤いことがあるので「色だけに頼らない」こと。
そのため、色に加えて「上が細く下が広い形」かどうかも調べます。
"""
import logging
import math
import os
import threading
import time
from dataclasses import dataclass

import cv2          # OpenCV（画像処理ライブラリ）
import numpy as np  # 数値の配列を扱うライブラリ

HFOV_BY_SENSOR = {"ov5647": 53.5, "imx219": 62.2, "imx708": 66.0}   # 横の画角 [度]
log = logging.getLogger("cansat")


@dataclass
class Detection:
    bearing: float      # コーンの方向。画面中心から右が＋ [度]
    distance: float     # 推定距離 [m]（分からなければ None）
    area_ratio: float   # 画面に占める割合
    box: tuple          # 検出用画像上の (x, y, 幅, 高さ)


class ConeDetector:
    def __init__(self, cfg, hfov_deg, focal_px=None):
        self.cfg = cfg
        self.width = cfg.DETECT_WIDTH
        # 焦点距離[画素]。calibrate.py camera で実測した値があれば、それを使う
        self.focal = focal_px or (self.width / 2) / math.tan(math.radians(hfov_deg) / 2)

    def red_mask(self, hsv):
        c = self.cfg
        low = cv2.inRange(hsv, (0, c.RED_SAT_MIN, c.RED_VAL_MIN), (c.RED_HUE_LOW, 255, 255))
        high = cv2.inRange(hsv, (c.RED_HUE_HIGH, c.RED_SAT_MIN, c.RED_VAL_MIN), (179, 255, 255))
        mask = cv2.bitwise_or(low, high)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))    # 点のノイズ除去
        return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))   # 穴埋め

    def prepare(self, bgr):
        h, w = bgr.shape[:2]
        size = (self.width, int(round(h * self.width / w)))
        return cv2.resize(bgr, size, interpolation=cv2.INTER_AREA)

    def detect(self, bgr):
        img = self.prepare(bgr)
        height, width = img.shape[:2]
        mask = self.red_mask(cv2.cvtColor(img, cv2.COLOR_BGR2HSV))   # HSV=色相・彩度・明度
        contours = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]
        best, best_area = None, 0.0
        for contour in contours:
            area = cv2.contourArea(contour)
            if area < 60 or area <= best_area:
                continue
            x, y, w, h = cv2.boundingRect(contour)
            if self._looks_like_cone(contour, x, y, w, h, area, width, height):
                best, best_area = (x, y, w, h), area
        if best is None:
            return None
        x, y, w, h = best
        bearing = math.degrees(math.atan((x + w / 2.0 - width / 2.0) / self.focal))
        cut_top, cut_bottom = y <= 2, y + h >= height - 2
        cut_side = x <= 2 or x + w >= width - 2
        if not cut_top and not cut_bottom:
            distance = self.cfg.CONE_HEIGHT_M * self.focal / h     # 全体が写っている: 高さから
        elif not cut_side:
            distance = self.cfg.CONE_WIDTH_M * self.focal / w      # 上下が切れる: 幅から
        else:
            distance = None
        return Detection(bearing, distance, best_area / float(width * height), best)

    def _looks_like_cone(self, contour, x, y, w, h, area, width, height):
        filled = np.zeros((h, w), np.uint8)
        cv2.drawContours(filled, [contour], -1, 255, -1, offset=(-x, -y))
        rows = (filled > 0).sum(axis=1)          # 1行ごとの赤の幅
        quarter = max(1, h // 4)
        taper = rows[:quarter].mean() / max(rows[-quarter:].mean(), 1.0)  # 小さいほど上が細い
        ratio = area / float(width * height)
        if ratio > 0.5:                          # ほぼ赤一色 = 目の前
            return True
        if ratio > 0.12 or w > 0.6 * width:      # 近くてはみ出す場合は条件を緩める
            return taper < 0.93
        extent = area / float(w * h)             # 外枠のうち赤の割合（三角形は約0.5）
        return 0.8 <= h / float(w) <= 3.0 and 0.3 <= extent <= 0.85 and taper <= 0.7

    def annotate(self, bgr, det):
        img = self.prepare(bgr)
        if det:
            x, y, w, h = det.box
            cv2.rectangle(img, (x, y), (x + w, y + h), (0, 255, 0), 2)
            text = f"{det.bearing:+.0f}deg " + (f"{det.distance:.1f}m" if det.distance else "?m")
            cv2.putText(img, text, (x, max(20, y - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        (0, 255, 0), 2)
        return img


def save_photo(frame, directory, tag):
    """時刻を含むファイル名で保存する（同じ名前があれば番号をずらして上書きを防ぐ）。"""
    os.makedirs(directory, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    number = 0
    while True:
        path = os.path.join(directory, f"{stamp}_{number:02d}_{tag}.jpg")
        if not os.path.exists(path):
            break
        number += 1
    cv2.imwrite(path, frame)
    return path


class PiCamera:
    def __init__(self, size):
        from picamera2 import Picamera2   # 公式カメラ用ライブラリ（ラズパイOSに標準で入っている）
        self.cam = Picamera2()
        try:
            self.model = str(self.cam.camera_properties.get("Model", "")).lower()
            # "RGB888" を指定すると、配列は OpenCV の並び（青・緑・赤）になる
            config = self.cam.create_preview_configuration(main={"size": size, "format": "RGB888"})
            self.cam.configure(config)
            if "AfMode" in self.cam.camera_controls:
                self.cam.set_controls({"AfMode": 2})   # 2=連続オートフォーカス (Module 3)
            self.cam.start()
        except Exception:
            self.cam.close()
            raise

    @property
    def hfov(self):
        for name, value in HFOV_BY_SENSOR.items():
            if name in self.model:
                return value
        return 62.2

    def capture(self):
        return self.cam.capture_array("main")

    def close(self):
        self.cam.stop()
        self.cam.close()


def capture_still(path):
    """③ 一番高い解像度で1枚撮って保存する。"""
    from picamera2 import Picamera2
    cam = Picamera2()
    try:
        cam.configure(cam.create_still_configuration())
        if "AfMode" in cam.camera_controls:
            cam.set_controls({"AfMode": 2})
        cam.start()
        time.sleep(2.0)            # 明るさとピントの自動調整を待つ
        cam.capture_file(path)
    finally:
        cam.close()
    return path


class CameraWorker:
    """別スレッド（同時に進む処理の流れ）でカメラを回し、走行の計算を止めないようにする。"""

    def __init__(self, camera, detector, photo_dir, photo_interval=3.0, threaded=True):
        self.camera = camera
        self.detector = detector
        self.photo_dir = photo_dir
        self.photo_interval = photo_interval
        self.enabled = False       # True の間だけコーンを探す
        self.inverted = False      # 機体が逆さの時は画像を180度回す
        self.errors = 0
        self.frames = 0
        self._latest = (None, None)
        self._lock = threading.Lock()
        self._pending = None       # 撮影の依頼（タグ名）
        self._last_photo = -1e9
        self._stop = False
        self._thread = None
        if threaded:
            self._thread = threading.Thread(target=self._loop, daemon=True)
            self._thread.start()

    def request_photo(self, tag):
        self._pending = tag

    def _loop(self):
        while not self._stop:
            if self.enabled or self._pending:
                self.step()
                time.sleep(0.02)
            else:
                time.sleep(0.1)

    def step(self):
        if not self.enabled and not self._pending:
            return
        try:
            frame = self.camera.capture()
            if self.inverted:
                frame = cv2.rotate(frame, cv2.ROTATE_180)
            now = time.monotonic()
            tag, self._pending = self._pending, None
            if tag:
                save_photo(frame, self.photo_dir, tag)
            if not self.enabled:
                return
            det = self.detector.detect(frame)
            with self._lock:
                self._latest = (det, now)
            self.frames += 1
            if now - self._last_photo >= self.photo_interval:
                self._last_photo = now
                save_photo(self.detector.annotate(frame, det), self.photo_dir, "search")
            self.errors = 0
        except Exception as exc:       # カメラが壊れても走行は続ける
            self.errors += 1
            if self.errors in (1, 10, 30):
                log.error("カメラのエラー(%d回目): %s", self.errors, exc)
            time.sleep(0.2)

    def latest(self, max_age=0.8):
        """(コーン検出結果, 撮影時刻)。新しい検出が無ければ (None, None)。"""
        with self._lock:
            det, t = self._latest
        if det is not None and time.monotonic() - t <= max_age:
            return det, t
        return None, None

    def healthy(self):
        return self.errors < 30

    def close(self):
        self._stop = True
        if self._thread:
            self._thread.join(timeout=2.0)
        self.camera.close()


def main():
    import config as cfg
    os.makedirs(cfg.PHOTO_DIR, exist_ok=True)
    name = time.strftime("%Y%m%d_%H%M%S_still.jpg")
    path = capture_still(os.path.join(cfg.PHOTO_DIR, name))
    print("高解像度の写真:", path)
    cam = PiCamera(cfg.CAMERA_SIZE)
    try:
        time.sleep(1.0)
        calib = cfg.load_json(cfg.CALIB_FILE, {})
        detector = ConeDetector(cfg, cam.hfov, calib.get("focal_px"))
        frame = cam.capture()
        det = detector.detect(frame)
        saved = save_photo(detector.annotate(frame, det), cfg.PHOTO_DIR, "check")
        print("検出結果:", det)
        print("確認用の画像:", saved)
    finally:
        cam.close()


if __name__ == "__main__":
    main()
