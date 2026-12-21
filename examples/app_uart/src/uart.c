/**
 * ,---------,       ____  _ __
 * |  ,-^-,  |      / __ )(_) /_______________ _____  ___
 * | (  O  ) |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * | / ,--´  |    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *    +------`   /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * Crazyflie control firmware
 *
 * Copyright (C) 2019 Bitcraze AB
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, in version 3.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program. If not, see <http://www.gnu.org/licenses/>.
 *
 *
 * UART2 flight telemetry, 115200 baud, 50 Hz.
 */


#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

#include "app.h"

#include "FreeRTOS.h"
#include "task.h"

#define DEBUG_MODULE "UART-APP"
#include "debug.h"
#include "uart2.h"
#include "log.h"
#include "crc32.h"
#include "crtp.h"
#include "radiolink.h"
#include "deck.h"

static const struct {
  const char *group;
  const char *name;
} fields[] = {
  {"stateEstimate", "x"}, {"stateEstimate", "y"}, {"stateEstimate", "z"},
  {"stateEstimate", "roll"}, {"stateEstimate", "pitch"}, {"stateEstimate", "yaw"},
  {"stateEstimate", "vx"}, {"stateEstimate", "vy"}, {"stateEstimate", "vz"},
  {"stateEstimate", "ax"}, {"stateEstimate", "ay"}, {"stateEstimate", "az"},
  {"gyro", "x"}, {"gyro", "y"}, {"gyro", "z"},
  {"stateEstimate", "qx"}, {"stateEstimate", "qy"}, {"stateEstimate", "qz"}, {"stateEstimate", "qw"},
  {"pm", "vbat"},
  {"supervisor", "info"}, {"pm", "batteryLevel"}, {"radio", "rssi"}, {"pm", "state"},
};

enum { FLOAT_COUNT = 20, SUPERVISOR = FLOAT_COUNT, BATTERY, RSSI, POWER_STATE, FIELD_COUNT };
_Static_assert(sizeof(fields) / sizeof(fields[0]) == FIELD_COUNT, "Telemetry field count");

typedef struct {
  uint8_t start;
  uint8_t version;
  uint16_t sequence;
  uint32_t timestampMs;
  float values[FLOAT_COUNT];
  uint16_t supervisor;
  uint8_t batteryPercent;
  uint8_t rssi;
  int8_t powerState;
  uint8_t radioActive;
  uint32_t crc;
  uint8_t end;
} __attribute__((packed)) UartFrame;

_Static_assert(sizeof(UartFrame) == 99, "UART v1 wire size");

void appMain(void)
{
  static UartFrame frame = {.start = 0xAA, .version = 1, .end = 0x55};
  static logVarId_t ids[FIELD_COUNT];
  vTaskDelay(M2T(2000));
  for (int i = 0; i < deckCount(); i++) {
    const DeckDriver *driver = deckInfo(i)->driver;
    if (driver && ((driver->usedPeriph | driver->usedGpio) & DECK_USING_UART2)) {
      DEBUG_PRINT("Telemetry disabled: UART2 pins reserved by %s\n", driver->name);
      return;
    }
  }
  if (uart2Test()) {
    DEBUG_PRINT("Telemetry disabled: UART2 already initialized\n");
    return;
  }
  for (int i = 0; i < FIELD_COUNT; i++) {
    ids[i] = logGetVarId(fields[i].group, fields[i].name);
    if (!logVarIdIsValid(ids[i])) {
      DEBUG_PRINT("Missing log: %s.%s\n", fields[i].group, fields[i].name);
      return;
    }
  }

  uart2Init(115200);
  TickType_t wake = xTaskGetTickCount();
  while (true) {
    vTaskDelayUntil(&wake, F2T(50));
    frame.sequence++;
    frame.timestampMs = T2M(xTaskGetTickCount());
    for (int i = 0; i < FLOAT_COUNT; i++) {
      frame.values[i] = logGetFloat(ids[i]);
    }
    frame.supervisor = logGetUint(ids[SUPERVISOR]);
    frame.batteryPercent = logGetUint(ids[BATTERY]);
    frame.rssi = logGetUint(ids[RSSI]);
    frame.powerState = logGetInt(ids[POWER_STATE]);
    frame.radioActive = radiolinkGetLink()->isConnected();
    frame.crc = crc32CalculateBuffer(&frame, offsetof(UartFrame, crc));
    uart2SendData(sizeof(frame), (uint8_t *)&frame);
  }
}
