"""④ 動かすもの: モーター2個、パラシュート切り離し用ニクロム線、ブザー。

単体テスト:  python3 actuators.py        （必ず車輪を浮かせて実行）
ニクロム線:  python3 actuators.py burn
"""
import logging
import sys
import threading
import time

log = logging.getLogger("cansat")


def clamp(value, low, high):
    return max(low, min(high, value))


class Motors:
    """指令は -1（全力で後退）〜 0（停止）〜 1（全力で前進）。"""

    def __init__(self, cfg, threaded=True):
        from gpiozero import DigitalOutputDevice, Motor, PhaseEnableMotor
        self.cfg = cfg
        self.standby = None
        if cfg.MOTOR_STANDBY_PIN is not None:
            self.standby = DigitalOutputDevice(cfg.MOTOR_STANDBY_PIN, initial_value=True)

        def make(pins, enable):
            if cfg.MOTOR_DRIVER == "phase_enable":
                return PhaseEnableMotor(pins[0], pins[1])
            if cfg.MOTOR_DRIVER == "in_in":
                return Motor(forward=pins[0], backward=pins[1], enable=enable)
            raise ValueError('MOTOR_DRIVER は "in_in" か "phase_enable" にしてください')

        self.left = make(cfg.LEFT_PINS, cfg.LEFT_ENABLE_PIN)
        self.right = make(cfg.RIGHT_PINS, cfg.RIGHT_ENABLE_PIN)
        self.command = (0.0, 0.0)     # 今出している指令
        self.duty = (0.0, 0.0)        # 実際のPWM（高速でON/OFFする割合）
        self.watchdog_trips = 0
        self._last_set = time.monotonic()
        self._lock = threading.Lock()
        self._closed = False
        if threaded:
            threading.Thread(target=self._watch, daemon=True).start()

    def _duty(self, value, invert):
        if abs(value) < 0.02:
            return 0.0
        duty = self.cfg.MIN_DUTY + (self.cfg.MAX_DUTY - self.cfg.MIN_DUTY) * min(abs(value), 1.0)
        duty = duty if value > 0 else -duty
        return -duty if invert else duty

    def _apply(self, left, right):
        with self._lock:
            self.command = (left, right)
            self.duty = (self._duty(left, self.cfg.LEFT_INVERT),
                         self._duty(right, self.cfg.RIGHT_INVERT))
            self.left.value = self.duty[0]
            self.right.value = self.duty[1]

    def set(self, left, right, instant=False):
        """指令を出す。instant=False の時は少しずつ変化させて、急な大電流を防ぐ。"""
        now = time.monotonic()
        step = self.cfg.ACCEL_LIMIT * clamp(now - self._last_set, 0.0, 0.1)
        self._last_set = now
        left, right = clamp(left, -1.0, 1.0), clamp(right, -1.0, 1.0)
        if not instant:
            left = self.command[0] + clamp(left - self.command[0], -step, step)
            right = self.command[1] + clamp(right - self.command[1], -step, step)
        self._apply(left, right)

    def stop(self):
        self._last_set = time.monotonic()
        self._apply(0.0, 0.0)

    def _watch(self):
        """見張り役: 本体の処理が1秒以上止まったら、モーターを止める。"""
        while not self._closed:
            time.sleep(0.2)
            if self.command != (0.0, 0.0) and time.monotonic() - self._last_set > 1.0:
                self.stop()
                self.watchdog_trips += 1
                log.error("処理が止まったのでモーターを停止しました")

    def close(self):
        self._closed = True
        self.stop()
        for device in (self.left, self.right, self.standby):
            if device is not None:
                device.close()


class BurnWire:
    """ニクロム線（電気を流すと熱くなる線）でパラシュートの紐を焼き切る。
    暴走を防ぐため、ONにしても max_on 秒後には必ずOFFになる。"""

    def __init__(self, pin, max_on=4.0):
        from gpiozero import DigitalOutputDevice
        self.dev = DigitalOutputDevice(pin, initial_value=False)
        self.max_on = max_on
        self._timer = None

    def on(self):
        if self.dev.value:
            return
        self.dev.on()
        self._timer = threading.Timer(self.max_on, self.off)
        self._timer.daemon = True
        self._timer.start()

    def off(self):
        self.dev.off()
        timer, self._timer = self._timer, None
        if timer is not None:
            timer.cancel()

    def close(self):
        self.off()
        self.dev.close()


class Buzzer:
    def __init__(self, pin):
        from gpiozero import DigitalOutputDevice
        self.dev = DigitalOutputDevice(pin, initial_value=False)

    def beep(self, times=10):
        self.dev.blink(on_time=0.2, off_time=0.2, n=times, background=True)

    def close(self):
        self.dev.close()


def main():
    import config as cfg
    if sys.argv[1:] == ["burn"]:
        print("ニクロム線に1秒だけ電気を流します。燃えやすい物を離してください。")
        if input("実行するなら BURN と入力: ") == "BURN":
            burn = BurnWire(cfg.BURN_PIN, max_on=1.5)
            burn.on()
            time.sleep(1.0)
            burn.close()
            print("終了しました")
        return

    print("車輪を地面から浮かせてください。")
    input("準備できたら Enter: ")
    motors = Motors(cfg, threaded=False)
    try:
        for label, left, right in (("左を前進", 0.4, 0), ("左を後退", -0.4, 0),
                                   ("右を前進", 0, 0.4), ("右を後退", 0, -0.4)):
            print(label)
            motors.set(left, right, instant=True)
            time.sleep(1.5)
            motors.stop()
            time.sleep(0.5)
        print("逆に回った側は config.py の LEFT_INVERT / RIGHT_INVERT を True にします。")
        print("次に、回り始める最低出力を調べます（地面に置いて試すとより正確です）。")
        duty = 0.10
        while duty <= 0.9:
            motors.left.value = duty
            motors.right.value = duty
            answer = input(f"出力 {duty:.2f} で両輪は回っていますか？ [y/n]: ")
            motors.left.value = motors.right.value = 0
            if answer.lower().startswith("y"):
                print(f"config.py の MIN_DUTY を {duty:.2f} にしてください。")
                break
            duty += 0.05
    finally:
        motors.close()


if __name__ == "__main__":
    main()
