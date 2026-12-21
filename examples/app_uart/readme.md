# UART2 flight telemetry

Build from the parent Windows project with `.\build.bat cf2`, `cf21bl` or
`bolt`. The platform defconfigs enable `appMain` with priority 1 and a stack
of 512 32-bit words (2048 bytes). The local `app-config` targets Bolt only.
The application waits two seconds after startup, then sends at a target 50 Hz.
It skips UART initialization if a deck already reserves PA2/PA3 or UART2 is active.

Connect TX2 to the RX input of a 3.3 V UART adapter and connect GND to GND.
No TX from the host, power wire, CPX handshake or radio link is needed.
Remove propellers for testing. From this directory:

```powershell
python -m pip install pyserial
python -m serial.tools.list_ports
python .\uart_readout.py COM13
python .\uart_readout.py COM13 --csv
python .\uart_readout.py COM13 > flight.csv
```

The live terminal shows a Chinese dashboard refreshed up to 5 times per second.
Use `--csv` or redirect stdout to keep every received frame at full precision.

## UART2 v2 only

115200 baud, 8N1, little-endian. Upgrade both ends together. Header
`<2sBBHHI` contains sync `AA 55`, version 2, type, payload length, shared
sequence and uptime in ms. Append a little-endian CRC32 of header and payload.
Skip unknown types by length after checking CRC. No trailing delimiter.

Type 1: 86-byte telemetry payload (`<20fHBBbB`), 102 bytes total.
Offsets below are relative to the payload, not the frame.

| Offset | Field |
| --- | --- |
| 0 | XYZ position (m), roll/pitch/yaw (degrees, firmware pitch convention) |
| 24 | XYZ velocity (m/s), XYZ acceleration (g), body gyro XYZ (degrees/s) |
| 60 | Quaternion x/y/z/w, battery voltage (V). All values at offsets 0-79 are float32. |
| 80 | `supervisor.info` (u16): bits 1 armed, 3 can fly, 4 flying, 5 tumbled, 6 locked, 7 crashed, 11 deck fault |
| 82 | Voltage-based battery estimate % (u8), raw radio RSSI (u8), power state (i8), recent radio activity (u8) |

Power states: 0 battery, 1 charging, 2 charged, 3 low power, 4 shutdown.
RSSI is not a quality percentage and can be stale when radio activity is zero.
Log values are sampled sequentially, not atomically. Position requires a valid
positioning source. The sequence and uptime wrap at their respective widths.

Type 2: 25-byte GOTO payload (`<IfffffB`), 41 bytes total. Command ID,
XYZ (m), yaw (radians), requested duration (seconds), relative flag.
Copy both files from `micropython` to an ESP32-S3 running MicroPython with
`binascii.crc32`. Adjust the UART pins in `main.py` for your board. The
example only prints received targets. It never drives motors.

```powershell
python -m pip install cflib
python .\swarm_goto.py --target radio://0/80/2M/E7E7E7E701 0.4 0 0 0 --relative --dry-run
python -m unittest test_uart2
```

Repeat `--target` for each URI. Remove `--dry-run` to send via App Channel.
The acknowledgement confirms forwarding only, not downstream delivery.
The dashboard shows the last target; CSV contains only telemetry.
