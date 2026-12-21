"""Show UART2 telemetry live or export it: python uart_readout.py COM13 --csv > flight.csv"""

import argparse
import csv
import struct
import sys
import time
import zlib

import serial

FRAME = struct.Struct("<BBHI20fHBBbBIB")
COLUMNS = (
    "sequence", "time_ms", "x_m", "y_m", "z_m", "roll_deg", "pitch_deg", "yaw_deg",
    "vx_mps", "vy_mps", "vz_mps", "ax_g", "ay_g", "az_g",
    "gyro_x_dps", "gyro_y_dps", "gyro_z_dps", "qx", "qy", "qz", "qw",
    "vbat_V", "supervisor", "battery_pct", "rssi_raw", "power_state", "radio_active",
)


def samples(port: serial.Serial):
    data = bytearray()
    while True:
        chunk = port.read(FRAME.size - len(data))
        if not chunk:
            print("UART timeout: check TX2, GND and firmware.", file=sys.stderr)
            data.clear()
            continue
        data.extend(chunk)
        start = data.find(b"\xaa")
        if start == -1:
            data.clear()
            continue
        del data[:start]
        if len(data) < FRAME.size:
            continue
        # Payload bytes may also be 0xAA or 0x55. Resync only after checking a full frame.
        frame = FRAME.unpack(data)
        if frame[-1] != 0x55 or frame[-2] != zlib.crc32(data[:-5]):
            print("Invalid UART frame; resynchronizing.", file=sys.stderr)
            del data[0]
            continue
        if frame[1] != 1:
            raise ValueError(f"Unsupported telemetry version: {frame[1]}")
        data.clear()
        yield frame[2:-2]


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
            if args.csv or not sys.stdout.isatty():
                writer = csv.writer(sys.stdout, lineterminator="\n")
                writer.writerow(COLUMNS)
                for row in samples(port):
                    writer.writerow(row)
                    sys.stdout.flush()
                return
            next_update = 0
            for row in samples(port):
                now = time.monotonic()
                if now >= next_update:
                    print("\033[H\033[J" + dashboard(row), flush=True)
                    next_update = now + 0.2
    except (serial.SerialException, ValueError) as error:
        raise SystemExit(str(error)) from error
    except KeyboardInterrupt:
        print("Stopped.", file=sys.stderr)


if __name__ == "__main__":
    main()
