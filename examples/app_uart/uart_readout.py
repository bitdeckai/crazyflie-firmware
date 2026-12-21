"""Show UART2 telemetry live or export it: python uart_readout.py COM13 --csv > flight.csv"""

import argparse
import csv
import sys
import time

import serial

from micropython.uart2_protocol import COLUMNS, Decoder, GOTO


def samples(port: serial.Serial):
    decoder = Decoder()
    while True:
        chunk = port.read(min(port.in_waiting or 1, 256))
        if not chunk:
            print("UART timeout: check TX2, GND and firmware.", file=sys.stderr)
            decoder = Decoder()
            continue
        errors = decoder.errors
        yield from decoder.feed(chunk)
        if decoder.errors != errors:
            print(f"Invalid UART frames: {decoder.errors}", file=sys.stderr)


def dashboard(row):
    (seq, ms, x, y, z, roll, pitch, yaw, vx, vy, vz, ax, ay, az,
     gx, gy, gz, qx, qy, qz, qw, voltage, flags, battery, rssi, power, active) = row
    power_text = {0: "电池供电", 1: "充电中", 2: "已充满", 3: "低电量", 4: "关机"}.get(power, f"未知({power})")
    radio = f"近期有收包  RSSI 原值 {rssi}" if active else "近期无收包  RSSI 不可用"
    status = ["已解锁" if flags & 2 else "未解锁", "飞行中" if flags & 16 else "未飞行"]
    for bit, label in ((5, "翻倒"), (6, "锁定"), (7, "碰撞"), (11, "扩展板故障")):
        if flags & (1 << bit):
            status.append(label)
    return "\n".join((
        f"Crazyflie UART2    第 {seq} 帧    开机 {ms / 1000:.2f} s    Ctrl+C 退出",
        f"位置估计 (m)    X {x:9.3f}    Y {y:9.3f}    Z {z:9.3f}",
        f"姿态 (°)     横滚 {roll:9.2f}  俯仰 {pitch:9.2f}  偏航 {yaw:9.2f}",
        f"速度 (m/s)      X {vx:9.3f}    Y {vy:9.3f}    Z {vz:9.3f}",
        f"加速度 (g)      X {ax:9.3f}    Y {ay:9.3f}    Z {az:9.3f}",
        f"角速度 (°/s)    X {gx:9.2f}    Y {gy:9.2f}    Z {gz:9.2f}",
        f"四元数          x {qx:.4f}   y {qy:.4f}   z {qz:.4f}   w {qw:.4f}",
        f"电池            {voltage:.3f} V    估计电量 {battery}%    {power_text}",
        f"无线            {radio}",
        f"飞行状态        {' / '.join(status)}    状态码 {flags}",
    ))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", nargs="?", default="COM13")
    parser.add_argument("--csv", action="store_true", help="Print every frame as CSV")
    args = parser.parse_args()
    try:
        with serial.Serial(args.port, 115200, timeout=1) as port:
            writer = csv.writer(sys.stdout, lineterminator="\n") if args.csv or not sys.stdout.isatty() else None
            if writer:
                writer.writerow(COLUMNS)
            next_update = 0
            last_target = "尚未收到 GOTO"
            for kind, message in samples(port):
                if kind == GOTO:
                    mode = "相对" if message["relative"] else "绝对"
                    last_target = (f"GOTO #{message['command_id']} {mode}目标 (m): "
                                   f"{message['x_m']:.3f}, {message['y_m']:.3f}, {message['z_m']:.3f}  "
                                   f"偏航 {message['yaw_rad']:.3f} rad  时长 {message['duration_s']:.2f} s")
                    if writer:
                        print(last_target, file=sys.stderr)
                    continue
                row = tuple(message[key] for key in COLUMNS)
                if writer:
                    writer.writerow(row)
                    sys.stdout.flush()
                    continue
                now = time.monotonic()
                if now >= next_update:
                    print("\033[H\033[J" + dashboard(row), last_target, sep="\n", flush=True)
                    next_update = now + 0.2
    except (serial.SerialException, ValueError) as error:
        raise SystemExit(str(error)) from error
    except KeyboardInterrupt:
        print("Stopped.", file=sys.stderr)


if __name__ == "__main__":
    main()
