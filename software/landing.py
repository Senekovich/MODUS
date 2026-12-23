"""⓪ 着地判定。「持ち上げられた → 落下した → 静止した」の順に確かめてから切り離す。

順番を守ることで、地上で手から落としただけでニクロム線が熱くなる事故を防ぎます。
大会ルール: 上昇から投下までの時間は一定でないので、タイマー起動は使いません。

このファイルは判定の計算だけなので、単体実行はありません（simulate.py で確認できます）。
"""
import logging
import math
import time

WAITING, AIRBORNE, LANDED = "waiting", "airborne", "landed"
G = 9.81
log = logging.getLogger("cansat")


class LandingDetector:
    def __init__(self, cfg):
        self.cfg = cfg
        self.state = WAITING
        self.reason = ""
        self.lifted = False            # 持ち上げられた証拠があるか
        self.drop_time = None
        self.unarmed_falls = 0         # 証拠なしの落下（無視した回数）
        self._start = time.monotonic()
        self._last_imu = None
        self._ff_since = None
        self._was_falling = False
        self._fall_since = None
        self._pin_since = None
        self._still_since = None
        self._alts = []                # 直近のGPS高度
        self._history = []             # (時刻, 高度の中央値) 直近180秒
        self._ground_alt = None
        self._last_fix_t = None

    def set_airborne(self, when, reason):
        self.state, self.drop_time, self.reason = AIRBORNE, when, reason

    def update(self, now, imu, fix, baro, pin_released, gps_speed=None):
        if imu is not None:
            self._last_imu = now
        self._update_lift(fix, baro, pin_released)
        if self.state == WAITING:
            self._check_drop(now, imu, fix, baro, pin_released)
        elif self.state == AIRBORNE:
            self._check_landed(now, imu, baro, gps_speed)
        return self.state

    def _imu_dead(self, now):
        return now - (self._last_imu or self._start) > 3.0

    # ---- 持ち上げの証拠を集める（どれか1つでよい） ----
    def _update_lift(self, fix, baro, pin_released):
        if pin_released:
            self._lift("フライトピン")
        if baro is not None and baro[0] > self.cfg.BARO_LIFT_M:
            self._lift("気圧")
        if fix is None or fix.alt is None or fix.t == self._last_fix_t or fix.hdop > 2.5:
            return
        self._last_fix_t = fix.t
        self._alts = (self._alts + [fix.alt])[-7:]
        if len(self._alts) < 7:
            return
        median = sorted(self._alts)[3]                 # 中央値は飛び値に強い
        self._history = [(t, a) for t, a in self._history if fix.t - t <= 180.0]
        self._history.append((fix.t, median))
        low = min(a for _, a in self._history)         # 直近3分の最低高度との差
        if median - low > self.cfg.GPS_LIFT_M and not self.lifted:
            self._ground_alt = low
            self._lift("GPS高度")

    def _lift(self, reason):
        if not self.lifted:
            self.lifted = True
            log.info("持ち上げを確認（%s）", reason)

    # ---- 落下の検出 ----
    def _freefall(self, now, imu):
        # quat が無効な時（起動直後など）は全部0になるので、自由落下と間違えない
        if imu is None or imu.quat is None:
            return False
        if math.sqrt(sum(a * a for a in imu.accel)) < self.cfg.FREEFALL_ACCEL:
            if self._ff_since is None:
                self._ff_since = now
            return now - self._ff_since >= self.cfg.FREEFALL_TIME_S
        self._ff_since = None
        return False

    def _check_drop(self, now, imu, fix, baro, pin_released):
        falling = self._freefall(now, imu)
        if falling:
            if self.lifted or self.cfg.ALLOW_UNARMED_DROP:
                self.set_airborne(now, "自由落下を検出")
                return
            if not self._was_falling:
                self.unarmed_falls += 1
                log.warning("自由落下を検出しましたが、持ち上げの証拠が無いので無視します")
        self._was_falling = falling

        # 予備1: 気圧で「高い所から急降下」
        if baro is not None and self.lifted and baro[1] < -2.0:
            if self._fall_since is None:
                self._fall_since = now
            elif now - self._fall_since > 0.7:
                self.set_airborne(now, "気圧で降下を検出")
                return
        else:
            self._fall_since = None

        # 予備2: 九軸センサが使えない場合
        if not pin_released:
            self._pin_since = None
        elif self._pin_since is None:
            self._pin_since = now
        if not self._imu_dead(now):
            return
        if self._pin_since is not None and now - self._pin_since > 1.0:
            self.set_airborne(now, "フライトピン解放（九軸なし）")
        elif (self.lifted and self._ground_alt is not None and fix is not None
              and fix.alt is not None and fix.alt - self._ground_alt < 5.0):
            self.set_airborne(now, "GPS高度が地上まで下がった（九軸なし）")

    # ---- 着地（静止）の検出 ----
    def _check_landed(self, now, imu, baro, gps_speed):
        cfg = self.cfg
        air = now - self.drop_time
        if air >= cfg.AIRBORNE_TIMEOUT_S:
            self._landed("時間切れ（揺れが続いても切り離す）")
            return
        if air < cfg.MIN_DESCENT_S:
            self._still_since = None
            return
        if imu is not None:
            gyro = math.sqrt(sum(g * g for g in imu.gyro))
            accel = math.sqrt(sum(a * a for a in imu.accel))
            still = gyro < cfg.STILL_GYRO_DPS and abs(accel - G) < cfg.STILL_ACCEL_TOL
            need = cfg.STILL_TIME_S
        elif self._imu_dead(now):
            still = gps_speed is None or gps_speed < 0.5
            need = 8.0
        else:
            return                      # 一瞬読めなかっただけなら、次の周期で判定
        if baro is not None and abs(baro[1]) > 0.7:
            still = False
        if not still:
            self._still_since = None
        elif self._still_since is None:
            self._still_since = now
        elif now - self._still_since >= need:
            self._landed("静止を確認")

    def _landed(self, reason):
        self.state, self.reason = LANDED, reason
