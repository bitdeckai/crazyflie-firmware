"""ESP32-S3: copy this file and uart2_protocol.py to the board."""

import time
from machine import UART
from uart2_protocol import Decoder, TELEMETRY, GOTO

# Example pins only. Connect Crazyflie TX2 to RX and share GND. Leave TX unwired.
uart = UART(1, baudrate=115200, rx=18, tx=17, rxbuf=2048, timeout=0)
decoder = Decoder()
latest_state = None


def on_goto(target, state):
    print("GOTO:", target)
    if state is not None:
        print("Position (m):", state["x_m"], state["y_m"], state["z_m"])


last_print = time.ticks_ms()
while True:
    data = uart.read(256)
    if not data:
        time.sleep_ms(2)
        continue
    for kind, message in decoder.feed(data):
        if kind == TELEMETRY:
            latest_state = message
            now = time.ticks_ms()
            if time.ticks_diff(now, last_print) >= 1000:
                print("XYZ:", message["x_m"], message["y_m"], message["z_m"],
                      "V:", message["vbat_V"], "errors:", decoder.errors)
                last_print = now
        elif kind == GOTO:
            on_goto(message, latest_state)
