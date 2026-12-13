/**
 *    ||          ____  _ __
 * +------+      / __ )(_) /_______________ _____  ___
 * | 0xBC |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * +------+    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *  ||  ||    /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * Crazyflie control firmware
 *
 * Copyright (C) 2021 BitCraze AB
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
 * vl53l0x.c: Time-of-flight distance sensor driver
 */

#define DEBUG_MODULE "ZR2"

#include "FreeRTOS.h"
#include "task.h"

#include "config.h"
#include "deck.h"
#include "system.h"
#include "debug.h"
#include "log.h"
#include "param.h"
#include "range.h"
#include "static_mem.h"

#include "i2cdev.h"
#include "zranger2.h"
#include "vl53l1x.h"
#include "ranger_recovery.h"

#include "cf_math.h"

// Measurement noise model
static const float expPointA = 2.5f;
static const float expStdA = 0.0025f; // STD at elevation expPointA [m]
static const float expPointB = 4.0f;
static const float expStdB = 0.2f;    // STD at elevation expPointB [m]
static float expCoeff;

#define RANGE_OUTLIER_LIMIT 5000 // the measured range is in [mm]

// mif: a measurement takes about 25 ms; give up after this long.
#define MEASUREMENT_TIMEOUT_MS 100

static uint16_t range_last = 0;

static bool isInit;

NO_DMA_CCM_SAFE_ZERO_INIT static VL53L1_Dev_t dev;

// mif: returns false (and no range) when the sensor gave nothing in time
// or the reading failed; the caller then starts a recovery.
static bool zRanger2GetMeasurementAndRestart(VL53L1_Dev_t *dev, uint16_t *range)
{
    VL53L1_Error status = VL53L1_ERROR_NONE;
    VL53L1_RangingMeasurementData_t rangingData;

    if (!rangerWaitDataReady(RANGER_DOWN, dev, MEASUREMENT_TIMEOUT_MS))
    {
        return false;
    }

    rangerLock();
    status = VL53L1_GetRangingMeasurementData(dev, &rangingData);
    VL53L1_StopMeasurement(dev);
    VL53L1_Error restart = VL53L1_StartMeasurement(dev);
    rangerUnlock();

    if (status != VL53L1_ERROR_NONE || restart != VL53L1_ERROR_NONE)
    {
        return false;
    }

    *range = rangingData.RangeMilliMeter;
    return true;
}

static bool zRanger2Start(VL53L1_Dev_t *dev)
{
    VL53L1_StopMeasurement(dev);
    return VL53L1_SetDistanceMode(dev, VL53L1_DISTANCEMODE_MEDIUM) == VL53L1_ERROR_NONE
        && VL53L1_SetMeasurementTimingBudgetMicroSeconds(dev, 25000) == VL53L1_ERROR_NONE
        && VL53L1_StartMeasurement(dev) == VL53L1_ERROR_NONE;
}

void zRanger2Init(DeckInfo* info)
{
  if (isInit)
    return;

  if (vl53l1xInit(&dev, I2C1_DEV))
  {
      DEBUG_PRINT("Z-down sensor [OK]\n");
      rangerRegister(RANGER_DOWN, &dev, 0, zRanger2Start, true);
  }
  else
  {
    DEBUG_PRINT("Z-down sensor [FAIL]\n");
    return;
  }

  xTaskCreate(zRanger2Task, ZRANGER2_TASK_NAME, ZRANGER2_TASK_STACKSIZE, NULL, ZRANGER2_TASK_PRI, NULL);

  // pre-compute constant in the measurement noise model for kalman
  expCoeff = logf(expStdB / expStdA) / (expPointB - expPointA);

  isInit = true;
}

bool zRanger2Test(void)
{
  if (!isInit)
    return false;

  return true;
}

void zRanger2Task(void* arg)
{
  TickType_t lastWakeTime;

  systemWaitStart();

  // Restart sensor
  rangerLock();
  zRanger2Start(&dev);
  rangerUnlock();

  lastWakeTime = xTaskGetTickCount();

  while (1) {
    vTaskDelayUntil(&lastWakeTime, M2T(25));

    uint16_t range;
    if (!zRanger2GetMeasurementAndRestart(&dev, &range))
    {
      // mif: no reading in time. Nothing goes to the estimator (it falls
      // back on the barometer), the sensors are brought back.
      rangerRecover(RANGER_DOWN);
      lastWakeTime = xTaskGetTickCount();
      continue;
    }
    rangerGood(RANGER_DOWN);
    range_last = range;
    rangeSet(rangeDown, range_last / 1000.0f);

    // check if range is feasible and push into the estimator
    // the sensor should not be able to measure >5 [m], and outliers typically
    // occur as >8 [m] measurements
    if (range_last < RANGE_OUTLIER_LIMIT) {
      float distance = (float)range_last * 0.001f; // Scale from [mm] to [m]
      float stdDev = expStdA * (1.0f  + expf( expCoeff * (distance - expPointA)));
      rangeEnqueueDownRangeInEstimator(distance, stdDev, xTaskGetTickCount());
    }
  }
}

static const DeckDriver zranger2_deck = {
  .vid = 0xBC,
  .pid = 0x0E,
  .name = "bcZRanger2",
  .usedGpio = 0,
  .usedPeriph = DECK_USING_I2C,

  .init = zRanger2Init,
  .test = zRanger2Test,
};

DECK_DRIVER(zranger2_deck);

PARAM_GROUP_START(deck)

/**
 * @brief Nonzero if [Z-ranger deck v2](%https://store.bitcraze.io/collections/decks/products/z-ranger-deck-v2) is attached
 */
PARAM_ADD_CORE(PARAM_UINT8 | PARAM_RONLY, bcZRanger2, &isInit)

PARAM_GROUP_STOP(deck)
