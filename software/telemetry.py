"""⑤ ダウンリンク（機体→地上への一方向送信）。大会ルールで地上→機体の送信(アップリンク)は禁止です。

送る行の形:  $TC,通し番号,経過秒,状態,緯度,経度,HDOP,衛星数,距離,目標方位,向き,左,右,コーン距離,状況*XX
末尾の XX は文字化け検査用の値です。このファイルは地上局でも使います。

単体テスト（試験送信）:  python3 telemetry.py
"""
import time

STATUS_FIELDS = ["seq", "t", "state", "lat", "lon", "hdop", "sats", "dist", "bearing",
                 "heading", "left", "right", "cone", "flags"]
EVENT_FIELDS = ["seq", "t", "state"]


def checksum(body):
    value = 0
    for ch in body:
        value ^= ord(ch)
    return value


def build(kind, values):
    body = ",".join([kind] + [str(v) for v in values])
    return f"${body}*{checksum(body):02X}"


def parse(line):
    """正しい行なら (種類, 値のリスト)、壊れていれば None。"""
    if not line.startswith("$") or "*" not in line:
        return None
    body, _, given = line[1:].rpartition("*")
    try:
        if checksum(body) != int(given[:2], 16):
            return None
    except ValueError:
        return None
    parts = body.split(",")
    return parts[0], parts[1:]


class Telemetry:
    def __init__(self, ser, template="{line}\r\n"):
        self.ser = ser
        self.template = template
        self.seq = 0
        self.errors = 0

    def send(self, kind, values):
        self.seq += 1
        line = build(kind, [self.seq] + list(values))
        data = self.template.format(line=line, hex=line.encode("ascii", "replace").hex().upper())
        try:
            self.ser.write(data.encode("ascii", "replace"))
        except OSError:
            self.errors += 1
        return line


def main():
    import serial
    import config as cfg
    ser = serial.Serial(cfg.LORA_PORT, cfg.LORA_BAUD, timeout=0, write_timeout=0.5)
    telemetry = Telemetry(ser, cfg.LORA_TEMPLATE)
    print("2秒ごとに試験データを送ります（Ctrl+C で終了）")
    try:
        while True:
            print(telemetry.send("EV", [int(time.monotonic()), "TEST"]))
            time.sleep(2.0)
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()


if __name__ == "__main__":
    main()
