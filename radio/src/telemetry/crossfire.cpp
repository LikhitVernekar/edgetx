/*
 * Copyright (C) EdgeTX
 *
 * Based on code named
 *   opentx - https://github.com/opentx/opentx
 *   th9x - http://code.google.com/p/th9x
 *   er9x - http://code.google.com/p/er9x
 *   gruvin9x - http://code.google.com/p/gruvin9x
 *
 * License GPLv2: http://www.gnu.org/licenses/gpl-2.0.html
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 */

#include "crossfire.h"
#include "edgetx.h"
#include "math.h"

#include "trainer.h"

// clang-format off
#define CS(id,subId,name,unit,precision) {id,subId,unit,precision,name}

#define CROSSFIRE_CH_BITS           11
#define CROSSFIRE_CH_MASK           ((1 << CROSSFIRE_CH_BITS) - 1)
#define CROSSFIRE_CH_CENTER         0x3E0

struct CrossfireSensor {
  const uint8_t id;
  const uint8_t subId;
  const TelemetryUnit unit;
  const uint8_t precision;
  STR_TYP name;
};

const CrossfireSensor crossfireSensors[] = {
  CS(LINK_ID,        0, STR_DEF(STR_SENSOR_RX_RSSI1),      UNIT_DBM,               0),
  CS(LINK_ID,        1, STR_DEF(STR_SENSOR_RX_RSSI2),      UNIT_DBM,               0),
  CS(LINK_ID,        2, STR_DEF(STR_SENSOR_RX_QUALITY),    UNIT_PERCENT,           0),
  CS(LINK_ID,        3, STR_DEF(STR_SENSOR_RX_SNR),        UNIT_DB,                0),
  CS(LINK_ID,        4, STR_DEF(STR_SENSOR_ANTENNA),       UNIT_RAW,               0),
  CS(LINK_ID,        5, STR_DEF(STR_SENSOR_RF_MODE),       UNIT_RAW,               0),
  CS(LINK_ID,        6, STR_DEF(STR_SENSOR_TX_POWER),      UNIT_MILLIWATTS,        0),
  CS(LINK_ID,        7, STR_DEF(STR_SENSOR_TX_RSSI),       UNIT_DBM,               0),
  CS(LINK_ID,        8, STR_DEF(STR_SENSOR_TX_QUALITY),    UNIT_PERCENT,           0),
  CS(LINK_ID,        9, STR_DEF(STR_SENSOR_TX_SNR),        UNIT_DB,                0),
  CS(LINK_RX_ID,     0, STR_DEF(STR_SENSOR_RX_RSSI_PERC),  UNIT_PERCENT,           0),
  CS(LINK_RX_ID,     1, STR_DEF(STR_SENSOR_RX_RF_POWER),   UNIT_DBM,               0),
  CS(LINK_TX_ID,     0, STR_DEF(STR_SENSOR_TX_RSSI_PERC),  UNIT_PERCENT,           0),
  CS(LINK_TX_ID,     1, STR_DEF(STR_SENSOR_TX_POWER),      UNIT_DBM,               0),
  CS(LINK_TX_ID,     2, STR_DEF(STR_SENSOR_TX_FPS),        UNIT_HERTZ,             0),
  CS(BATTERY_ID,     0, STR_DEF(STR_SENSOR_BATT),          UNIT_VOLTS,             1),
  CS(BATTERY_ID,     1, STR_DEF(STR_SENSOR_CURR),          UNIT_AMPS,              1),
  CS(BATTERY_ID,     2, STR_DEF(STR_SENSOR_CAPACITY),      UNIT_MAH,               0),
  CS(BATTERY_ID,     3, STR_DEF(STR_SENSOR_BATT_PERCENT),  UNIT_PERCENT,           0),
  CS(GPS_ID,         0, STR_DEF(STR_SENSOR_GPS),           UNIT_GPS_LATITUDE,      0),
  CS(GPS_ID,         0, STR_DEF(STR_SENSOR_GPS),           UNIT_GPS_LONGITUDE,     0),
  CS(GPS_ID,         2, STR_DEF(STR_SENSOR_GSPD),          UNIT_KMH,               1),
  CS(GPS_ID,         3, STR_DEF(STR_SENSOR_HDG),           UNIT_DEGREE,            2),
  CS(GPS_ID,         4, STR_DEF(STR_SENSOR_GPSALT),        UNIT_METERS,            0),
  CS(GPS_ID,         5, STR_DEF(STR_SENSOR_SATELLITES),    UNIT_RAW,               0),
  CS(GPS_TIME_ID,    0, STR_DEF(STR_SENSOR_GPSDATETIME),   UNIT_DATETIME,          0),
  CS(ATTITUDE_ID,    0, STR_DEF(STR_SENSOR_PITCH),         UNIT_RADIANS,           3),
  CS(ATTITUDE_ID,    1, STR_DEF(STR_SENSOR_ROLL),          UNIT_RADIANS,           3),
  CS(ATTITUDE_ID,    2, STR_DEF(STR_SENSOR_YAW),           UNIT_RADIANS,           3),
  CS(FLIGHT_MODE_ID, 0, STR_DEF(STR_SENSOR_FLIGHT_MODE),   UNIT_TEXT,              0),
  CS(CF_VARIO_ID,    0, STR_DEF(STR_SENSOR_VSPD),          UNIT_METERS_PER_SECOND, 2),
  CS(BARO_ALT_ID,    0, STR_DEF(STR_SENSOR_ALT),           UNIT_METERS,            2),
  CS(AIRSPEED_ID,    0, STR_DEF(STR_SENSOR_ASPD),          UNIT_KMH,               1),
  CS(CF_RPM_ID,      0, STR_DEF(STR_SENSOR_RPM),           UNIT_RPMS,              0),
  CS(TEMP_ID,        0, STR_DEF(STR_SENSOR_TEMP),          UNIT_DEGREE,            1),
  CS(CELLS_ID,       0, STR_DEF(STR_SENSOR_CELLS),         UNIT_CELLS,             2),
  CS(VOLT_ARRAY_ID,  0, STR_DEF(STR_SENSOR_VOLT),          UNIT_VOLTS,             2),
  CS(0,              0, STR_DEF(STR_UNKNOWN),              UNIT_RAW,               0),
};
// clang-format on

CrossfireModuleStatus crossfireModuleStatus[2] = {0};

const CrossfireSensor & getCrossfireSensor(uint8_t id, uint8_t subId)
{
  if (id == LINK_ID)
    return crossfireSensors[RX_RSSI1_INDEX + subId];
  else if (id == LINK_RX_ID)
    return crossfireSensors[RX_RSSI_PERC_INDEX + subId];
  else if (id == LINK_TX_ID)
    return crossfireSensors[TX_RSSI_PERC_INDEX + subId];
  else if (id == BATTERY_ID)
    return crossfireSensors[BATT_VOLTAGE_INDEX + subId];
  else if (id == GPS_ID)
    return crossfireSensors[GPS_LATITUDE_INDEX + subId];
  else if (id == GPS_TIME_ID)
    return crossfireSensors[GPS_TIME_INDEX];
  else if (id == CF_VARIO_ID)
    return crossfireSensors[VERTICAL_SPEED_INDEX];
  else if (id == ATTITUDE_ID)
    return crossfireSensors[ATTITUDE_PITCH_INDEX + subId];
  else if (id == FLIGHT_MODE_ID)
    return crossfireSensors[FLIGHT_MODE_INDEX];
  else if (id == BARO_ALT_ID)
    return crossfireSensors[BARO_ALTITUDE_INDEX];
  else if (id == AIRSPEED_ID)
    return crossfireSensors[AIRSPEED_INDEX];
  else if (id == CF_RPM_ID)
    return crossfireSensors[CF_RPM_INDEX];
  else if (id == TEMP_ID)
    return crossfireSensors[TEMP_INDEX];
  else if (id == CELLS_ID)
    return crossfireSensors[CELLS_INDEX];
  else if (id == VOLT_ARRAY_ID)
    return crossfireSensors[VOLT_ARRAY_INDEX];
  else
    return crossfireSensors[UNKNOWN_INDEX];
}

void processCrossfireTelemetryValue(uint8_t index, int32_t value)
{
  if (!TELEMETRY_STREAMING())
    return;

  const CrossfireSensor & sensor = crossfireSensors[index];
  setTelemetryValue(PROTOCOL_TELEMETRY_CROSSFIRE, sensor.id, 0, sensor.subId,
                    value, sensor.unit, sensor.precision);
}

int32_t getCrossfireTelemetryValue(uint8_t index, uint8_t* rxBuffer, uint8_t size, bool isSigned)
{
  uint8_t *byte = &rxBuffer[index];
  int32_t value = ((*byte & 0x80) && isSigned) ? -1 : 0;

  for (uint8_t i=0; i<size; i++) {
    value = (value << 8) | *byte++;
  }

  return value;
}

void processCrossfireTelemetryFrame(uint8_t module, uint8_t* rxBuffer,
                                    uint8_t rxBufferCount)
{
  if (telemetryState == TELEMETRY_INIT &&
      moduleState[module].counter != CRSF_FRAME_MODELID_SENT) {
    moduleState[module].counter = CRSF_FRAME_MODELID;
  }

  uint8_t crsfPayloadLen = rxBuffer[1];
  uint8_t id = rxBuffer[2];
  int32_t value;
  switch(id) {
    case CF_VARIO_ID:
      processCrossfireTelemetryValue(VERTICAL_SPEED_INDEX,
        getCrossfireTelemetryValue(3, rxBuffer, 2, true));
      break;

    case GPS_ID:
      processCrossfireTelemetryValue(GPS_LATITUDE_INDEX,
        getCrossfireTelemetryValue(3, rxBuffer, 4, true)/10);
      processCrossfireTelemetryValue(GPS_LONGITUDE_INDEX,
        getCrossfireTelemetryValue(7, rxBuffer, 4, true)/10);
      processCrossfireTelemetryValue(GPS_GROUND_SPEED_INDEX,
        getCrossfireTelemetryValue(11, rxBuffer, 2, false));
      processCrossfireTelemetryValue(GPS_HEADING_INDEX,
        getCrossfireTelemetryValue(13, rxBuffer, 2, false));
      processCrossfireTelemetryValue(GPS_ALTITUDE_INDEX,
        getCrossfireTelemetryValue(15, rxBuffer, 2, false) - 1000);
      processCrossfireTelemetryValue(GPS_SATELLITES_INDEX,
        getCrossfireTelemetryValue(17, rxBuffer, 1, false));
      break;

    case GPS_TIME_ID:
    {
      // Payload: year (2B BE), month, day, hour, min, sec, millisecond (2B BE)
      const CrossfireSensor & sensor = crossfireSensors[GPS_TIME_INDEX];
      value = getCrossfireTelemetryValue(3, rxBuffer, 2, false);
      uint8_t year = (uint8_t)((uint16_t)value - 2000);
      uint8_t month  = rxBuffer[5];
      uint8_t day    = rxBuffer[6];
      uint8_t hour   = rxBuffer[7];
      uint8_t minute = rxBuffer[8];
      uint8_t sec    = rxBuffer[9];
      // Date record: low byte non-zero (acts as date/time discriminator)
      uint32_t dateVal = ((uint32_t)year << 24) | ((uint32_t)month << 16)
                       | ((uint32_t)day << 8) | 0xFF;
      setTelemetryValue(PROTOCOL_TELEMETRY_CROSSFIRE, sensor.id, 0, sensor.subId,
                        (int32_t)dateVal, UNIT_DATETIME, 0);
      // Time record: low byte zero
      uint32_t timeVal = ((uint32_t)hour << 24) | ((uint32_t)minute << 16)
                       | ((uint32_t)sec << 8);
      setTelemetryValue(PROTOCOL_TELEMETRY_CROSSFIRE, sensor.id, 0, sensor.subId,
                        (int32_t)timeVal, UNIT_DATETIME, 0);
      break;
    }

    case BARO_ALT_ID:
      value = getCrossfireTelemetryValue(3, rxBuffer, 2, false);
      if (value & 0x8000) {
        // Altitude in meters
        value &= ~(0x8000);
        value *= 100; // cm
      } else {
        // Altitude in decimeters + 10000dm
        value -= 10000;
        value *= 10;
      }
      processCrossfireTelemetryValue(BARO_ALTITUDE_INDEX, value);

      // Length of TBS BARO_ALT has 4 payload bytes with just 2 bytes of altitude
      // but support including TBS VARIO if the declared payload length is 5 bytes
      if (crsfPayloadLen == 5) {
        constexpr int Kl = 100;       // linearity constant;
        constexpr float Kr = .026;    // range constant;

        value = getCrossfireTelemetryValue(5, rxBuffer, 1, true);
        int8_t sign = value < 0 ? -1 : 1;
        value =((expf(value * sign * Kr) - 1) * Kl) * sign;
        processCrossfireTelemetryValue(VERTICAL_SPEED_INDEX, value);
      }

      // Length of TBS BARO_ALT has 4 payload bytes with just 2 bytes of altitude
      // but support including ELRS VARIO if the declared payload length is 6 bytes or more
      if (crsfPayloadLen > 5)
        processCrossfireTelemetryValue(VERTICAL_SPEED_INDEX,
          getCrossfireTelemetryValue(5, rxBuffer, 2, true));
      break;

    case AIRSPEED_ID:
        // Airspeed in 0.1 * km/h (hectometers/h)
        // Converstion to KMH is done through PREC1
        processCrossfireTelemetryValue(AIRSPEED_INDEX,
          getCrossfireTelemetryValue(3, rxBuffer, 2, false));
      break;

    case CF_RPM_ID:
    {
      uint8_t sensorID = getCrossfireTelemetryValue(3, rxBuffer, 1, false);
      for(uint8_t i = 0; i * 3 < (crsfPayloadLen - 4);  i++) {
        value = getCrossfireTelemetryValue(4 + i * 3, rxBuffer, 3, true);
        const CrossfireSensor & sensor = crossfireSensors[CF_RPM_INDEX];
        setTelemetryValue(PROTOCOL_TELEMETRY_CROSSFIRE, sensor.id + (sensorID << 8), 0, i,
                          value, sensor.unit, sensor.precision);
      }
      break;
    }

    case TEMP_ID:
    {
      uint8_t sensorID = getCrossfireTelemetryValue(3, rxBuffer, 1, false);
      for(uint8_t i = 0; i * 2 < (crsfPayloadLen - 4);  i++) {
        value = getCrossfireTelemetryValue(4 + i * 2, rxBuffer, 2, true);
        const CrossfireSensor & sensor = crossfireSensors[TEMP_INDEX];
        setTelemetryValue(PROTOCOL_TELEMETRY_CROSSFIRE, sensor.id + (sensorID << 8), 0, i,
                          value, sensor.unit, sensor.precision);
      }
      break;
    }

    case CELLS_ID:
    {
      uint8_t sensorID = getCrossfireTelemetryValue(3, rxBuffer, 1, false);

      if (sensorID < 128) {
        // Treating frame as Cells sensor
        // We can handle only up to 8 cells
        for(uint8_t i = 0; i * 2 < min(16, crsfPayloadLen - 4);  i++) {
          value = getCrossfireTelemetryValue(4 + i * 2, rxBuffer, 2, false);
          const CrossfireSensor & sensor = crossfireSensors[CELLS_INDEX];
          setTelemetryValue(PROTOCOL_TELEMETRY_CROSSFIRE, sensor.id + (sensorID << 8), 0, 0,
                          i << 16 | value / 10, sensor.unit, sensor.precision);
        }
      } else {
        // Treating frame as Voltage sensor array
        for(uint8_t i = 0; i * 2 < (crsfPayloadLen - 4);  i++) {
          value = getCrossfireTelemetryValue(4 + i * 2, rxBuffer, 2, false);
          const CrossfireSensor & sensor = crossfireSensors[VOLT_ARRAY_INDEX];
          setTelemetryValue(PROTOCOL_TELEMETRY_CROSSFIRE, sensor.id + (sensorID << 8), 0, i,
                                    value / 10, sensor.unit, sensor.precision);
        }
      }
      break;
    }

    case LINK_ID:
      for (unsigned int i=0; i<=TX_SNR_INDEX; i++) {
        value = getCrossfireTelemetryValue(3+i, rxBuffer, 1, true);
        if (i == TX_POWER_INDEX) {
          static const int32_t power_values[] = {0,    10,   25,  100, 500,
                                                  1000, 2000, 250, 50};
          value =
              ((unsigned)value < DIM(power_values) ? power_values[value] : 0);
        } else if (i == RX_ANTENNA_INDEX &&
                   crossfireModuleStatus[module].isELRS) {
          value += 1;  // 0 = Antenna 1, 1 = Antenna 2
        }
        processCrossfireTelemetryValue(i, value);
        if (i == RX_QUALITY_INDEX) {
          if (value) {
            telemetryData.rssi.set(value);
            telemetryStreaming = TELEMETRY_TIMEOUT10ms;
            telemetryData.telemetryValid |= 1 << module;
          }
          else {
            if (telemetryData.telemetryValid & (1 << module)) {
              telemetryData.rssi.reset();
              telemetryStreaming = 0;
            }
            telemetryData.telemetryValid &= ~(1 << module);
          }
        }
      }
      break;

    case CHANNELS_ID:
      if (g_model.trainerData.mode == TRAINER_MODE_CRSF) {
        uint8_t inputbitsavailable = 0;
        uint32_t inputbits = 0;
        uint8_t  byteIdx = 3;
        int16_t *pulses = trainerInput;

        for (int i = 0; i < min(CROSSFIRE_CHANNELS_COUNT, MAX_TRAINER_CHANNELS); i++) {
          while (inputbitsavailable < CROSSFIRE_CH_BITS) {
            inputbits |= (uint32_t)(rxBuffer[byteIdx++]) << inputbitsavailable;
            inputbitsavailable += 8;
          }
          *pulses++ = ((int32_t)(inputbits & CROSSFIRE_CH_MASK) - CROSSFIRE_CH_CENTER) * 5 / 8;
          inputbitsavailable -= CROSSFIRE_CH_BITS;
          inputbits >>= CROSSFIRE_CH_BITS;
        }

        trainerResetTimer();
      }
      break;

    case LINK_RX_ID:
      processCrossfireTelemetryValue(RX_RSSI_PERC_INDEX,
        getCrossfireTelemetryValue(4, rxBuffer, 1, false));
      processCrossfireTelemetryValue(TX_RF_POWER_INDEX,
        getCrossfireTelemetryValue(7, rxBuffer, 1, false));
      break;

    case LINK_TX_ID:
      processCrossfireTelemetryValue(TX_RSSI_PERC_INDEX,
        getCrossfireTelemetryValue(4, rxBuffer, 1, false));
      processCrossfireTelemetryValue(RX_RF_POWER_INDEX,
        getCrossfireTelemetryValue(7, rxBuffer, 1, false));
      processCrossfireTelemetryValue(TX_FPS_INDEX,
        getCrossfireTelemetryValue(8, rxBuffer, 1, false) * 10);
      break;

    case BATTERY_ID:
      processCrossfireTelemetryValue(BATT_VOLTAGE_INDEX,
        getCrossfireTelemetryValue(3, rxBuffer, 2, true));
      processCrossfireTelemetryValue(BATT_CURRENT_INDEX,
        getCrossfireTelemetryValue(5, rxBuffer, 2, true));
      processCrossfireTelemetryValue(BATT_CAPACITY_INDEX,
        getCrossfireTelemetryValue(7, rxBuffer, 3, false));
      processCrossfireTelemetryValue(BATT_REMAINING_INDEX,
        getCrossfireTelemetryValue(10, rxBuffer, 1, false));
      break;

    case ATTITUDE_ID:
      processCrossfireTelemetryValue(ATTITUDE_PITCH_INDEX,
        getCrossfireTelemetryValue(3, rxBuffer, 2, true)/10);
      processCrossfireTelemetryValue(ATTITUDE_ROLL_INDEX,
        getCrossfireTelemetryValue(5, rxBuffer, 2, true)/10);
      processCrossfireTelemetryValue(ATTITUDE_YAW_INDEX,
        getCrossfireTelemetryValue(7, rxBuffer, 2, true)/10);
      break;

    case FLIGHT_MODE_ID:
    {
      const CrossfireSensor & sensor = crossfireSensors[FLIGHT_MODE_INDEX];
      auto textLength = min<int>(16, rxBuffer[1]);
      rxBuffer[textLength] = '\0';
      setTelemetryText(PROTOCOL_TELEMETRY_CROSSFIRE, sensor.id, 0, sensor.subId,
                       (const char *)rxBuffer + 3);
      break;
    }

    case RADIO_ID:
      if (rxBuffer[3] == 0xEA     // radio address
          && rxBuffer[5] == 0x10  // timing correction frame
      ) {
        // values are in 10th of micro-seconds
        uint32_t update_interval = getCrossfireTelemetryValue(6, rxBuffer, 4, false) / 10;
        int32_t offset = getCrossfireTelemetryValue(10, rxBuffer, 4, true) / 10;
        //TRACE("[XF] Rate: %d, Lag: %d", update_interval, offset);
        getModuleSyncStatus(module).update(update_interval, offset);
      }
      break;

#if defined(LUA)
    default:
      if (id == DEVICE_INFO_ID && rxBuffer[4]== MODULE_ADDRESS) {
        uint8_t nameSize = rxBuffer[1] - 18;
        strncpy((char *)&crossfireModuleStatus[module].name, (const char *)&rxBuffer[5], CRSF_NAME_MAXSIZE);
        crossfireModuleStatus[module].name[CRSF_NAME_MAXSIZE -1] = 0; // For some reason, GH din't like strlcpy
        if (strncmp((const char *) &rxBuffer[5 + nameSize], "ELRS", 4) == 0)
          crossfireModuleStatus[module].isELRS = true;
        crossfireModuleStatus[module].major = rxBuffer[14 + nameSize];
        crossfireModuleStatus[module].minor = rxBuffer[15 + nameSize];
        crossfireModuleStatus[module].revision = rxBuffer[16 + nameSize];

        ModuleData *md = &g_model.moduleData[module];

        if(!CRSF_ELRS_MIN_VER(module, 4, 0) &&
           (md->crsf.crsfArmingMode != ARMING_MODE_CH5 || md->crsf.crsfArmingMode != SWSRC_NONE)) {
          md->crsf.crsfArmingMode = ARMING_MODE_CH5;
          md->crsf.crsfArmingTrigger = SWSRC_NONE;

          storageDirty(EE_MODEL);
        }

        crossfireModuleStatus[module].queryCompleted = true;
      }

#if defined(CRSF_BLE_JOYSTICK)
      crsfBleProcessFrame(module, rxBuffer, rxBufferCount);
#endif

      // destination address and CRC are skipped
      pushTelemetryDataToQueues(rxBuffer + 1, rxBufferCount - 2);
      break;
#endif
  }
}

void crossfireSetDefault(int index, uint16_t id, uint8_t subId)
{
  TelemetrySensor & telemetrySensor = g_model.telemetrySensors[index];

  telemetrySensor.id = id;
  telemetrySensor.instance = subId;

  const CrossfireSensor & sensor = getCrossfireSensor(id, subId);
  TelemetryUnit unit = sensor.unit;
  if (unit == UNIT_GPS_LATITUDE || unit == UNIT_GPS_LONGITUDE)
    unit = UNIT_GPS;
  uint8_t prec = min<uint8_t>(2, sensor.precision);
  telemetrySensor.init(STR_VAL(sensor.name), unit, prec);
  if (id == LINK_ID) {
    telemetrySensor.logs = true;
  }

  storageDirty(EE_MODEL);
}

#if defined(CRSF_BLE_JOYSTICK)
// ---------------------------------------------------------------------------
// ExpressLRS BLE Joystick quick toggle (see crossfire.h)
//
// Everything below runs in the telemetry task (telemetryWakeup() and the
// CRSF frame parser), except crsfBleRequest()/crsfBleGetState()/
// crsfBleTakeError() which only touch single-byte flags.
// ---------------------------------------------------------------------------

#define CRSF_PARAM_ENTRY_ID       0x2B
#define CRSF_PARAM_READ_ID        0x2C
#define CRSF_PARAM_WRITE_ID       0x2D
#define CRSF_ELRS_LUA_ADDRESS     0xEF  // origin address used by ELRS Lua
#define CRSF_PARAM_TYPE_COMMAND   13

// ExpressLRS command steps (lua.h: luaCmdStep_e)
enum {
  ELRS_CMD_IDLE = 0,
  ELRS_CMD_CLICK = 1,
  ELRS_CMD_EXECUTING = 2,
  ELRS_CMD_ASK_CONFIRM = 3,
  ELRS_CMD_CONFIRMED = 4,
  ELRS_CMD_CANCEL = 5,
};

enum BlePhase : uint8_t {
  BLE_PHASE_IDLE,     // nothing in progress
  BLE_PHASE_PING,     // waiting for device info (gives the parameter count)
  BLE_PHASE_SCAN,     // reading parameters, looking for "BLE Joystick"
  BLE_PHASE_CLICK,    // command clicked, waiting for answer
  BLE_PHASE_CONFIRM,  // command confirmed, waiting for "executing"
  BLE_PHASE_MONITOR,  // BLE is on: poll its state every few seconds
  BLE_PHASE_CANCEL,   // cancel sent, module is about to reboot
};

#define BLE_RESPONSE_TIMEOUT  50   // 10ms ticks: 500ms
#define BLE_MONITOR_PERIOD    200  // 10ms ticks: 2s
#define BLE_MAX_RETRIES       3

static volatile uint8_t bleState = CRSF_BLE_OFF;
static volatile uint8_t bleError = CRSF_BLE_ERR_NONE;
static volatile int8_t bleRequest = -1;  // -1: none, 0: off, 1: on

static uint8_t blePhase = BLE_PHASE_IDLE;
static uint8_t bleFieldCount = 0;  // from the module's device info
static uint8_t bleFieldId = 0;     // cached id of the "BLE Joystick" command
static uint8_t bleScanField = 0;
static uint8_t bleRetries = 0;
static bool bleSendPending = false;
static tmr10ms_t bleLastSend = 0;

bool crsfBleAvailable()
{
  return moduleState[INTERNAL_MODULE].protocol == PROTOCOL_CHANNELS_CROSSFIRE;
}

void crsfBleRequest(bool enable)
{
  bleRequest = enable ? 1 : 0;
  // Show progress right away, the telemetry task will take over
  if (enable && bleState == CRSF_BLE_OFF) {
    bleState = CRSF_BLE_STARTING;
  } else if (!enable &&
             (bleState == CRSF_BLE_ON || bleState == CRSF_BLE_STARTING)) {
    bleState = CRSF_BLE_STOPPING;
  }
}

CrsfBleState crsfBleGetState() { return (CrsfBleState)bleState; }

uint8_t crsfBleTakeError()
{
  uint8_t err = bleError;
  bleError = CRSF_BLE_ERR_NONE;
  return err;
}

const char* crsfBleErrorText(uint8_t error)
{
  switch (error) {
    case CRSF_BLE_ERR_NO_MODULE:
      return "Internal ELRS off";
    case CRSF_BLE_ERR_LINK_ACTIVE:
      return "RX connected!";
    case CRSF_BLE_ERR_NOT_FOUND:
      return "No BLE in ELRS";
    case CRSF_BLE_ERR_TIMEOUT:
      return "ELRS not answering";
    default:
      return nullptr;
  }
}

static bool bleSend(uint8_t type, const uint8_t* payload, uint8_t len)
{
  if (!outputTelemetryBuffer.isAvailable()) return false;

  outputTelemetryBuffer.pushByte(MODULE_ADDRESS);
  outputTelemetryBuffer.pushByte(2 + len);  // type + payload + CRC
  outputTelemetryBuffer.pushByte(type);
  for (uint8_t i = 0; i < len; i++) outputTelemetryBuffer.pushByte(payload[i]);
  outputTelemetryBuffer.pushByte(crc8(outputTelemetryBuffer.data + 2, 1 + len));
  // destination last: the pulses task only picks the frame up once it is set
  outputTelemetryBuffer.setDestination(INTERNAL_MODULE << 2);
  return true;
}

static bool blePing()
{
  const uint8_t payload[] = {BROADCAST_ADDRESS, RADIO_ADDRESS};
  return bleSend(PING_DEVICES_ID, payload, sizeof(payload));
}

static bool bleParamRead(uint8_t field)
{
  const uint8_t payload[] = {MODULE_ADDRESS, CRSF_ELRS_LUA_ADDRESS, field, 0};
  return bleSend(CRSF_PARAM_READ_ID, payload, sizeof(payload));
}

static bool bleParamWrite(uint8_t field, uint8_t value)
{
  const uint8_t payload[] = {MODULE_ADDRESS, CRSF_ELRS_LUA_ADDRESS, field,
                             value};
  return bleSend(CRSF_PARAM_WRITE_ID, payload, sizeof(payload));
}

static void bleEnterPhase(uint8_t phase)
{
  blePhase = phase;
  bleRetries = 0;
  bleSendPending = true;
}

static void bleStop(uint8_t state, uint8_t error = CRSF_BLE_ERR_NONE)
{
  bleState = state;
  blePhase = (state == CRSF_BLE_ON) ? BLE_PHASE_MONITOR : BLE_PHASE_IDLE;
  if (error != CRSF_BLE_ERR_NONE) bleError = error;
}

// Start looking for the command: use the cached id if we have one
static void bleStartSearch()
{
  if (bleFieldId) {
    bleEnterPhase(BLE_PHASE_CLICK);
  } else if (bleFieldCount) {
    bleScanField = 1;
    bleEnterPhase(BLE_PHASE_SCAN);
  } else {
    bleEnterPhase(BLE_PHASE_PING);
  }
}

// Case-insensitive match on "joystick" so small label changes between ELRS
// versions ("BLE Joystick", "Bluetooth Joystick", ...) still work.
static bool bleNameMatches(const char* name)
{
  static const char key[] = "joystick";
  for (const char* p = name; *p; p++) {
    uint8_t i = 0;
    while (key[i]) {
      char c = p[i];
      if (c >= 'A' && c <= 'Z') c += 'a' - 'A';
      if (c != key[i]) break;
      i++;
    }
    if (!key[i]) return true;
  }
  return false;
}

void crsfBleWakeup()
{
  if (!crsfBleAvailable()) {
    // Module powered off or not CRSF: whatever BLE state it had is gone
    if (bleRequest == 1) bleError = CRSF_BLE_ERR_NO_MODULE;
    bleRequest = -1;
    if (bleState != CRSF_BLE_OFF || blePhase != BLE_PHASE_IDLE)
      bleStop(CRSF_BLE_OFF);
    return;
  }

  int8_t req = bleRequest;
  if (req >= 0) {
    bleRequest = -1;
    if (req == 1 && blePhase == BLE_PHASE_IDLE) {
      if (TELEMETRY_STREAMING()) {
        // BLE mode kills the RF link: never do that to a connected model
        bleStop(CRSF_BLE_OFF, CRSF_BLE_ERR_LINK_ACTIVE);
      } else {
        bleState = CRSF_BLE_STARTING;
        bleStartSearch();
      }
    } else if (req == 0 && blePhase != BLE_PHASE_IDLE &&
               blePhase != BLE_PHASE_CANCEL) {
      if (bleFieldId && blePhase >= BLE_PHASE_CLICK) {
        bleState = CRSF_BLE_STOPPING;
        bleEnterPhase(BLE_PHASE_CANCEL);
      } else {
        // still searching: nothing was started on the module yet
        bleStop(CRSF_BLE_OFF);
      }
    } else if (req == 0 && blePhase == BLE_PHASE_IDLE) {
      bleState = CRSF_BLE_OFF;
    }
  }

  if (blePhase == BLE_PHASE_IDLE) return;

  tmr10ms_t now = get_tmr10ms();

  if (!bleSendPending) {
    tmr10ms_t wait = (blePhase == BLE_PHASE_MONITOR) ? BLE_MONITOR_PERIOD
                                                     : BLE_RESPONSE_TIMEOUT;
    if ((tmr10ms_t)(now - bleLastSend) < wait) return;

    if (blePhase == BLE_PHASE_MONITOR) {
      // periodic status poll; a silent module is assumed to still be in BLE
    } else if (++bleRetries > BLE_MAX_RETRIES) {
      if (blePhase == BLE_PHASE_CANCEL) {
        // module most likely rebooted before answering: that is "off"
        bleStop(CRSF_BLE_OFF);
      } else {
        bleStop(CRSF_BLE_OFF, CRSF_BLE_ERR_TIMEOUT);
      }
      return;
    }
    bleSendPending = true;
  }

  bool sent = false;
  switch (blePhase) {
    case BLE_PHASE_PING:
      sent = blePing();
      break;
    case BLE_PHASE_SCAN:
      sent = bleParamRead(bleScanField);
      break;
    case BLE_PHASE_CLICK:
      sent = bleParamWrite(bleFieldId, ELRS_CMD_CLICK);
      break;
    case BLE_PHASE_CONFIRM:
      sent = bleParamWrite(bleFieldId, ELRS_CMD_CONFIRMED);
      break;
    case BLE_PHASE_MONITOR:
      sent = bleParamRead(bleFieldId);
      break;
    case BLE_PHASE_CANCEL:
      sent = bleParamWrite(bleFieldId, ELRS_CMD_CANCEL);
      break;
  }

  if (sent) {
    bleSendPending = false;
    bleLastSend = now;
  }
}

static void bleProcessDeviceInfo(const uint8_t* rx)
{
  // [5..] name\0, serial(4), hw(4), sw(4), field count, param version
  uint8_t len = rx[1];
  if (len < 19) return;
  uint8_t fieldCount = rx[17 + (len - 18)];
  if (fieldCount != bleFieldCount) {
    bleFieldCount = fieldCount;
    bleFieldId = 0;  // different firmware/config: search again
  }
  if (blePhase == BLE_PHASE_PING) {
    if (bleFieldCount == 0) {
      bleStop(CRSF_BLE_OFF, CRSF_BLE_ERR_NOT_FOUND);
    } else {
      bleScanField = 1;
      bleEnterPhase(BLE_PHASE_SCAN);
    }
  }
}

static void bleProcessParamEntry(const uint8_t* rx)
{
  // [5] field id, [6] chunks remaining, [7] parent, [8] type, [9..] name\0,
  // then for a command: step, timeout, info\0
  uint8_t len = rx[1];
  if (len < 8) return;
  const uint8_t* end = rx + len + 1;  // CRC position
  uint8_t field = rx[5];
  uint8_t type = rx[8] & 0x7F;  // bit 7 = hidden

  const uint8_t* p = rx + 9;
  while (p < end && *p) p++;
  if (p >= end) return;  // name not complete in this chunk
  bool isBle = (type == CRSF_PARAM_TYPE_COMMAND) &&
               bleNameMatches((const char*)rx + 9);
  uint8_t step = (p + 1 < end) ? p[1] : 0xFF;

  if (blePhase == BLE_PHASE_SCAN) {
    if (field != bleScanField) return;
    if (isBle) {
      bleFieldId = field;
      bleEnterPhase(BLE_PHASE_CLICK);
    } else if (++bleScanField > bleFieldCount) {
      bleStop(CRSF_BLE_OFF, CRSF_BLE_ERR_NOT_FOUND);
    } else {
      bleEnterPhase(BLE_PHASE_SCAN);  // ask for the next one right away
    }
    return;
  }

  if (bleFieldId == 0 || field != bleFieldId || blePhase == BLE_PHASE_PING)
    return;

  if (blePhase == BLE_PHASE_IDLE) {
    // BLE started from the ExpressLRS Lua tool: follow it
    if (isBle && step == ELRS_CMD_EXECUTING) {
      bleStop(CRSF_BLE_ON);
      bleLastSend = get_tmr10ms();
      bleSendPending = false;
    }
    return;
  }

  if (!isBle) {
    // cached id is stale (module firmware changed): search again
    bleFieldId = 0;
    if (bleState == CRSF_BLE_STARTING) {
      bleStartSearch();
    } else {
      bleStop(CRSF_BLE_OFF);
    }
    return;
  }

  switch (blePhase) {
    case BLE_PHASE_CLICK:
    case BLE_PHASE_CONFIRM:
      if (step == ELRS_CMD_EXECUTING) {
        bleStop(CRSF_BLE_ON);
        bleLastSend = get_tmr10ms();
        bleSendPending = false;
      } else if (step == ELRS_CMD_ASK_CONFIRM) {
        bleEnterPhase(BLE_PHASE_CONFIRM);
      }
      break;

    case BLE_PHASE_MONITOR:
      if (step != ELRS_CMD_EXECUTING) {
        // module left BLE mode (rebooted, or turned off from the Lua tool)
        bleStop(CRSF_BLE_OFF);
      }
      break;

    case BLE_PHASE_CANCEL:
      if (step == ELRS_CMD_IDLE) bleStop(CRSF_BLE_OFF);
      break;
  }
}

void crsfBleProcessFrame(uint8_t module, const uint8_t* rxBuffer,
                         uint8_t rxBufferCount)
{
  if (module != INTERNAL_MODULE || rxBufferCount < 8) return;
  // extended frame: [3] destination, [4] origin
  if (rxBuffer[4] != MODULE_ADDRESS) return;

  if (rxBuffer[2] == DEVICE_INFO_ID) {
    bleProcessDeviceInfo(rxBuffer);
  } else if (rxBuffer[2] == CRSF_PARAM_ENTRY_ID) {
    bleProcessParamEntry(rxBuffer);
  }
}
#endif
