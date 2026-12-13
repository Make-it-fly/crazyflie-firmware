/*
 *    ||          ____  _ __
 * +------+      / __ )(_) /_______________ _____  ___
 * | 0xBC |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * +------+    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *  ||  ||    /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * Copyright 2021, Bitcraze AB
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Lesser General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Foobar is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with Foobar.  If not, see <http://www.gnu.org/licenses/>.
 */
/* multiranger.c: Multiranger deck driver */
#include "deck.h"
#include "param.h"

#define DEBUG_MODULE "MR"

#include "system.h"
#include "debug.h"
#include "log.h"
#include "pca95x4.h"
#include "vl53l1x.h"
#include "ranger_recovery.h"
#include "range.h"
#include "static_mem.h"

#include "i2cdev.h"

#include "FreeRTOS.h"
#include "task.h"

#include <stdlib.h>

static bool isInit = false;
static bool isTested = false;
static bool isPassed = false;
static uint16_t filterMask = 1 << VL53L1_RANGESTATUS_RANGE_VALID;

#define MR_PIN_UP PCA95X4_P0
#define MR_PIN_FRONT PCA95X4_P4
#define MR_PIN_BACK PCA95X4_P1
#define MR_PIN_LEFT PCA95X4_P6
#define MR_PIN_RIGHT PCA95X4_P2

// mif: give up on a sensor after this long (all five range in parallel).
#define MR_MEASUREMENT_TIMEOUT_MS 200
// mif: reported for a sensor that is switched off (same as "no target").
// mif: reading period and the measured cycle.
static uint16_t mrPeriodMs = 50;
static uint16_t mrCycleMs;
#define MR_RANGE_NONE 32767

NO_DMA_CCM_SAFE_ZERO_INIT static VL53L1_Dev_t devFront;
NO_DMA_CCM_SAFE_ZERO_INIT static VL53L1_Dev_t devBack;
NO_DMA_CCM_SAFE_ZERO_INIT static VL53L1_Dev_t devUp;
NO_DMA_CCM_SAFE_ZERO_INIT static VL53L1_Dev_t devLeft;
NO_DMA_CCM_SAFE_ZERO_INIT static VL53L1_Dev_t devRight;

static bool mrStart(VL53L1_Dev_t *pdev)
{
    return VL53L1_StartMeasurement(pdev) == VL53L1_ERROR_NONE;
}

// mif: how often a sensor is tried at start-up before it is switched off.
#define MR_INIT_ATTEMPTS 4

static bool mrInitSensor(VL53L1_Dev_t *pdev, uint32_t pca95pin, char *name, rangerId_t id)
{
    bool status;

    // Bring up VL53 by releasing XSHUT
    pca95x4SetOutput(PCA95X4_DEFAULT_ADDRESS, pca95pin);
    // Let VL53 boot
    vTaskDelay(M2T(2));
    // Init VL53 (takes the sensor's own address)
    status = vl53l1xInit(pdev, I2C1_DEV);

    // mif: retry with a power cycle and a longer boot time, at the same
    // address (the stock driver gave up after one try and the deck test
    // then stopped the whole drone from starting).
    for (int attempt = 2; !status && attempt <= MR_INIT_ATTEMPTS; attempt++)
    {
        pca95x4ClearOutput(PCA95X4_DEFAULT_ADDRESS, pca95pin);
        vTaskDelay(M2T(10));
        pca95x4SetOutput(PCA95X4_DEFAULT_ADDRESS, pca95pin);
        vTaskDelay(M2T(10 * attempt));
        status = vl53l1xReinit(pdev, pdev->devAddr);
        DEBUG_PRINT("Init %s sensor, try %d [%s]\n", name, attempt, status ? "OK" : "FAIL");
    }

    if (status)
    {
        DEBUG_PRINT("Init %s sensor [OK]\n", name);
    }
    else
    {
        // mif: a failed sensor may still sit at the default address, where
        // the next sensor would collide with it: switch it off.
        pca95x4ClearOutput(PCA95X4_DEFAULT_ADDRESS, pca95pin);
        DEBUG_PRINT("Init %s sensor [FAIL], switched off\n", name);
    }

    rangerRegister(id, pdev, pca95pin, mrStart, status);
    return status;
}

static uint16_t mrGetMeasurementAndRestart(VL53L1_Dev_t *dev, rangerId_t id)
{
    VL53L1_Error status = VL53L1_ERROR_NONE;
    VL53L1_RangingMeasurementData_t rangingData;
    uint16_t range;

    // mif: a switched-off sensor reports "no target"; while it has tries
    // left, a recovery brings it back.
    if (rangerIsOff(id))
    {
        if (rangerMayRetry(id))
        {
            rangerRecover(id);
        }
        return MR_RANGE_NONE;
    }

    // mif: wait with a time limit; on a timeout bring the sensors back.
    if (!rangerWaitDataReady(id, dev, MR_MEASUREMENT_TIMEOUT_MS))
    {
        rangerRecover(id);
        return MR_RANGE_NONE;
    }

    rangerLock();
    status = VL53L1_GetRangingMeasurementData(dev, &rangingData);
    if (status != VL53L1_ERROR_NONE)
    {
        rangerUnlock();
        rangerRecover(id);
        return MR_RANGE_NONE;
    }
    rangerGood(id);

    if (filterMask & (1 << rangingData.RangeStatus))
    {
        range = rangingData.RangeMilliMeter;
    }
    else
    {
        range = 32767;
    }

    VL53L1_StopMeasurement(dev);
    status = VL53L1_StartMeasurement(dev);
    status = status;
    rangerUnlock();

    return range;
}

static void mrTask(void *param)
{
    VL53L1_Error status = VL53L1_ERROR_NONE;

    systemWaitStart();

    // Restart all sensors
    rangerLock();
    status = VL53L1_StopMeasurement(&devFront);
    status = VL53L1_StartMeasurement(&devFront);
    status = VL53L1_StopMeasurement(&devBack);
    status = VL53L1_StartMeasurement(&devBack);
    status = VL53L1_StopMeasurement(&devUp);
    status = VL53L1_StartMeasurement(&devUp);
    status = VL53L1_StopMeasurement(&devLeft);
    status = VL53L1_StartMeasurement(&devLeft);
    status = VL53L1_StopMeasurement(&devRight);
    status = VL53L1_StartMeasurement(&devRight);
    status = status;
    rangerUnlock();

    TickType_t lastWakeTime = xTaskGetTickCount();
    TickType_t lastCycle = lastWakeTime;

    while (1)
    {
        // mif: period is a parameter (default 50 ms, Bitcraze 100 ms). A
        // sensor that is not ready yet is waited for, so the real cycle is
        // never shorter than the sensors allow: see multiranger.cycleMs.
        uint16_t period = mrPeriodMs < 20 ? 20 : mrPeriodMs;
        vTaskDelayUntil(&lastWakeTime, M2T(period));
        // mif: after a recovery the cycle may have overrun; do not catch up.
        if ((int32_t)(xTaskGetTickCount() - lastWakeTime) > M2T(period))
        {
            lastWakeTime = xTaskGetTickCount();
        }
        TickType_t nowTick = xTaskGetTickCount();
        mrCycleMs = T2M(nowTick - lastCycle);
        lastCycle = nowTick;
        rangeSet(rangeFront, mrGetMeasurementAndRestart(&devFront, RANGER_FRONT) / 1000.0f);
        rangeSet(rangeBack, mrGetMeasurementAndRestart(&devBack, RANGER_BACK) / 1000.0f);
        rangeSet(rangeUp, mrGetMeasurementAndRestart(&devUp, RANGER_UP) / 1000.0f);
        rangeSet(rangeLeft, mrGetMeasurementAndRestart(&devLeft, RANGER_LEFT) / 1000.0f);
        rangeSet(rangeRight, mrGetMeasurementAndRestart(&devRight, RANGER_RIGHT) / 1000.0f);
    }
}

static void mrInit()
{
    if (isInit)
    {
        return;
    }

    pca95x4Init();

    pca95x4ConfigOutput(PCA95X4_DEFAULT_ADDRESS,
                        ~(MR_PIN_UP |
                          MR_PIN_RIGHT |
                          MR_PIN_LEFT |
                          MR_PIN_FRONT |
                          MR_PIN_BACK));

    pca95x4ClearOutput(PCA95X4_DEFAULT_ADDRESS,
                       MR_PIN_UP |
                       MR_PIN_RIGHT |
                       MR_PIN_LEFT |
                       MR_PIN_FRONT |
                       MR_PIN_BACK);

    isInit = true;

    xTaskCreate(mrTask, MULTIRANGER_TASK_NAME, MULTIRANGER_TASK_STACKSIZE, NULL,
                MULTIRANGER_TASK_PRI, NULL);
}

static bool mrTest()
{
    if (isTested)
    {
        return isPassed;
    }

    // mif: the deck passes when at least one sensor works. A failed sensor
    // is switched off (log mifRng.off) instead of stopping the drone from
    // starting at all.
    int working = 0;
    working += mrInitSensor(&devFront, MR_PIN_FRONT, "front", RANGER_FRONT);
    working += mrInitSensor(&devBack, MR_PIN_BACK, "back", RANGER_BACK);
    working += mrInitSensor(&devUp, MR_PIN_UP, "up", RANGER_UP);
    working += mrInitSensor(&devLeft, MR_PIN_LEFT, "left", RANGER_LEFT);
    working += mrInitSensor(&devRight, MR_PIN_RIGHT, "right", RANGER_RIGHT);

    if (working < 5)
    {
        DEBUG_PRINT("%d of 5 sensors working, see mifRng.off\n", working);
    }
    isPassed = isInit && working > 0;

    isTested = true;

    return isPassed;
}

static const DeckDriver multiranger_deck = {
    .vid = 0xBC,
    .pid = 0x0C,
    .name = "bcMultiranger",

    .usedGpio = 0,
    .usedPeriph = DECK_USING_I2C,

    .init = mrInit,
    .test = mrTest,
};

DECK_DRIVER(multiranger_deck);

PARAM_GROUP_START(deck)

/**
 * @brief Nonzero if [Multi-ranger deck](%https://store.bitcraze.io/collections/decks/products/multi-ranger-deck) is attached
 */
PARAM_ADD_CORE(PARAM_UINT8 | PARAM_RONLY, bcMultiranger, &isInit)

PARAM_GROUP_STOP(deck)

LOG_GROUP_START(multiranger)
/**
 * @brief mif: time between the last two readings [ms]
 */
LOG_ADD(LOG_UINT16, cycleMs, &mrCycleMs)
LOG_GROUP_STOP(multiranger)

PARAM_GROUP_START(multiranger)
/**
 * @brief Filter mask determining which range measurements is to be let through based on the range status of the VL53L1 chip
 */
PARAM_ADD(PARAM_UINT16, filterMask, &filterMask)
/**
 * @brief mif: time between readings [ms] (default 50; Bitcraze 100; at least 20)
 */
PARAM_ADD(PARAM_UINT16, periodMs, &mrPeriodMs)

PARAM_GROUP_STOP(multiranger)
