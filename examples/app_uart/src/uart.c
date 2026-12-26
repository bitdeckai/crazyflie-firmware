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
#include <math.h>
#include <string.h>

#include "app.h"
#include "app_channel.h"

#include "FreeRTOS.h"
#include "task.h"
#include "stm32fxxx.h"

#define DEBUG_MODULE "UART-APP"
#include "debug.h"
#include "uart2.h"
#include "log.h"
#include "crc32.h"
#include "crtp.h"
#include "radiolink.h"
#include "configblock.h"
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

enum { VERSION = 2, TELEMETRY = 1, GOTO_TARGET = 2, RADIO_INFO = 3, RADIO_COMMAND = 4, GOTO_ACK = 0x82 };

typedef struct {
  uint8_t sync[2], version, type;
  uint16_t length, sequence;
  uint32_t timestampMs;
} Header;

typedef struct {
  float values[FLOAT_COUNT];
  uint16_t supervisor;
  uint8_t batteryPercent;
  uint8_t rssi;
  int8_t powerState;
  uint8_t radioActive;
} __attribute__((packed)) Telemetry;

typedef struct {
  uint32_t id;
  float x, y, z, yawRad, durationSec;
  uint8_t relative;
} __attribute__((packed)) GotoTarget;

_Static_assert(sizeof(Header) == 12 && sizeof(Telemetry) == 86, "UART v2 layout");
_Static_assert(sizeof(GotoTarget) == 25 && 4 + sizeof(GotoTarget) <= APPCHANNEL_MTU, "GOTO layout");

static void sendFrame(uint8_t type, const void *payload, uint16_t length, uint32_t timestampMs)
{
  static Header header = {.sync = {0xAA, 0x55}, .version = VERSION};
  static uint8_t buffer[sizeof(Header) + sizeof(Telemetry) + sizeof(uint32_t)];
  _Static_assert(sizeof(buffer) <= UART2_DMA_BUFFER_SIZE, "UART frame exceeds DMA buffer");
  if (length > sizeof(Telemetry)) {
    DEBUG_PRINT("UART payload too long\n");
    return;
  }
  header.type = type;
  header.length = length;
  header.sequence++;
  header.timestampMs = timestampMs;
  memcpy(buffer, &header, sizeof(header));
  memcpy(buffer + sizeof(header), payload, length);
  const size_t size = sizeof(header) + length;
  const uint32_t crc = crc32CalculateBuffer(buffer, size);
  memcpy(buffer + size, &crc, sizeof(crc));
  uart2SendDataDmaBlocking(size + sizeof(crc), buffer);
}

static void sendRadioInfo(uint32_t now)
{
  uint64_t address = configblockGetRadioAddress();
  uint8_t info[7];
  for (int i = 4; i >= 0; --i) {
    info[i] = address & 0xff;
    address >>= 8;
  }
  info[5] = configblockGetRadioChannel();
  info[6] = configblockGetRadioSpeed();
  sendFrame(RADIO_INFO, info, sizeof(info), now);
}

static bool forwardCommand(void)
{
  uint8_t data[APPCHANNEL_MTU];
  if (appchannelHasOverflowOccurred()) {
    DEBUG_PRINT("App channel overflow\n");
  }
  size_t size = appchannelReceiveDataPacket(data, sizeof(data), 0);
  if (size == 0 || (size == APPCHANNEL_MTU && data[0] == 'R' && data[1] == 'S')) {
    return false;
  }
  if (size == APPCHANNEL_MTU && data[0] == 'R' && data[1] == 'D') {
    sendFrame(RADIO_COMMAND, data, size, T2M(xTaskGetTickCount()));
    return true;
  }
  if (size != 4 + sizeof(GotoTarget) || data[0] != 0xAA || data[1] != 0x55 ||
      data[2] != VERSION || data[3] != GOTO_TARGET) {
    DEBUG_PRINT("Unexpected app packet\n");
    return false;
  }
  GotoTarget cmd;
  memcpy(&cmd, data + 4, sizeof(cmd));
  if (cmd.relative > 1 ||
      !isfinite(cmd.x) || !isfinite(cmd.y) || !isfinite(cmd.z) ||
      !isfinite(cmd.yawRad) || !isfinite(cmd.durationSec) || cmd.durationSec <= 0) {
    DEBUG_PRINT("Invalid GOTO packet\n");
    return false;
  }
  sendFrame(GOTO_TARGET, &cmd, sizeof(cmd), T2M(xTaskGetTickCount()));

  // Acknowledge UART transmission, not receipt or motion by the downstream device.
  data[3] = GOTO_ACK;
  if (appchannelSendDataPacket(data, size) != pdTRUE) {
    DEBUG_PRINT("GOTO acknowledgement queue full\n");
  }
  return false;
}

void appMain(void)
{
  static Telemetry frame;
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
  // The shared driver initializes full duplex; this app only drives TX2.
  UART2_TYPE->CR1 &= ~(USART_CR1_RXNEIE | USART_CR1_RE);
  TickType_t wake = xTaskGetTickCount();
  unsigned cycle = 0;
  while (true) {
    vTaskDelayUntil(&wake, F2T(50));
    const uint32_t timestampMs = T2M(xTaskGetTickCount());
    for (int i = 0; i < FLOAT_COUNT; i++) {
      frame.values[i] = logGetFloat(ids[i]);
    }
    frame.supervisor = logGetUint(ids[SUPERVISOR]);
    frame.batteryPercent = logGetUint(ids[BATTERY]);
    frame.rssi = logGetUint(ids[RSSI]);
    frame.powerState = logGetInt(ids[POWER_STATE]);
    frame.radioActive = radiolinkGetLink()->isConnected();
    sendFrame(TELEMETRY, &frame, sizeof(frame), timestampMs);
    if (cycle++ % 25 == 0) {
      sendRadioInfo(timestampMs);
    }
    // Allow a heartbeat plus a jog command, bounded to two frames per cycle.
    if (forwardCommand()) {
      forwardCommand();
    }
  }
}
