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

## Binary frame v1

115200 baud, 8N1, 99 bytes, little-endian, Python `<BBHI20fHBBbBIB`.
This replaces the 9600 baud XYZ-only example. Read by length, not delimiter.

| Offset | Field |
| --- | --- |
| 0 | `AA`, version `01`, sequence (u16), uptime in ms (u32) |
| 8 | XYZ position (m), roll/pitch/yaw (degrees, firmware pitch convention) |
| 32 | XYZ velocity (m/s), XYZ acceleration (g), body gyro XYZ (degrees/s) |
| 68 | Quaternion x/y/z/w, battery voltage (V). All values at offsets 8-87 are float32. |
| 88 | `supervisor.info` (u16): bits 1 armed, 3 can fly, 4 flying, 5 tumbled, 6 locked, 7 crashed, 11 deck fault |
| 90 | Voltage-based battery estimate % (u8), raw radio RSSI (u8), power state (i8), recent radio activity (u8) |
| 94 | CRC32 over bytes 0-93 (`zlib.crc32`, u32), then `55` |

Power states: 0 battery, 1 charging, 2 charged, 3 low power, 4 shutdown.
RSSI is not a quality percentage and can be stale when radio activity is zero.
Log values are sampled sequentially, not atomically. Position requires a valid
positioning source. The sequence and uptime wrap at their respective widths.
