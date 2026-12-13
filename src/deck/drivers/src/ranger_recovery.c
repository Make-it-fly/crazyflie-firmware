/*
 * Make-it-fly (mif) firmware: recovery for the VL53L1 range sensors.
 * See ranger_recovery.h.
 */
#define DEBUG_MODULE "RNG"

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#include "debug.h"
#include "log.h"
#include "param.h"
#include "pca95x4.h"
#include "ranger_recovery.h"

#define RECOVERY_MIN_INTERVAL_MS 500
// A sensor without XSHUT that keeps failing is retried less often, so that
// it does not interrupt the other sensors twice a second.
#define RECOVERY_DEAD_INTERVAL_MS 5000
// The Multi-ranger as a whole did not come back (its I/O expander or every
// sensor failed): retried this often, without counting against a sensor.
#define RECOVERY_BOARD_INTERVAL_MS 2000

// Restart failure steps (log mifRng.step), after VL53L1X_REINIT_*.
#define STEP_START 5        // ranging did not start
#define STEP_EXPANDER 6     // the Multi-ranger's I/O expander did not answer
#define MAX_FAILED_REINITS 3

typedef struct {
  VL53L1_Dev_t *dev;
  uint32_t xshutPin;
  rangerStartFn start;
  uint8_t address;
  bool registered;
  bool off;
  uint8_t failedReinits;
  TickType_t lastGood;
  uint16_t timeouts;
} ranger_t;

static ranger_t rangers[RANGER_COUNT];
static uint32_t xshutMask;

static SemaphoreHandle_t lock;
static StaticSemaphore_t lockBuffer;

static TickType_t lastRecovery;
static bool recoveredOnce;

// Diagnostics (log group mifRng)
static uint16_t recoveries;
static uint16_t zrTimeouts;
static uint16_t mrTimeouts;
static uint8_t offMask;
static uint8_t lastStep;
static uint16_t boardFailures;
static bool boardFailed;

static void ensureLock(void)
{
  if (lock == NULL) {
    lock = xSemaphoreCreateMutexStatic(&lockBuffer);
  }
}

void rangerLock(void)
{
  ensureLock();
  xSemaphoreTake(lock, portMAX_DELAY);
}

void rangerUnlock(void)
{
  xSemaphoreGive(lock);
}

static void updateOffMask(void)
{
  uint8_t mask = 0;
  for (int i = 0; i < RANGER_COUNT; i++) {
    if (rangers[i].registered && rangers[i].off) {
      mask |= (1 << i);
    }
  }
  offMask = mask;
}

void rangerRegister(rangerId_t id, VL53L1_Dev_t *dev, uint32_t xshutPin,
                    rangerStartFn start, bool ok)
{
  ensureLock();
  ranger_t *r = &rangers[id];
  r->dev = dev;
  r->xshutPin = xshutPin;
  r->start = start;
  r->address = dev->devAddr;
  r->registered = true;
  r->off = !ok;
  r->failedReinits = ok ? 0 : MAX_FAILED_REINITS;
  r->lastGood = xTaskGetTickCount();
  xshutMask |= xshutPin;
  updateOffMask();
}

bool rangerIsOff(rangerId_t id)
{
  return !rangers[id].registered || rangers[id].off;
}

bool rangerIsSwitchedOff(rangerId_t id)
{
  return rangers[id].registered && rangers[id].off;
}

bool rangerMayRetry(rangerId_t id)
{
  return rangers[id].registered && rangers[id].off
      && rangers[id].failedReinits < MAX_FAILED_REINITS;
}

void rangerGood(rangerId_t id)
{
  rangers[id].lastGood = xTaskGetTickCount();
}

bool rangerWaitDataReady(rangerId_t id, VL53L1_Dev_t *dev, uint32_t timeoutMs)
{
  TickType_t start = xTaskGetTickCount();
  while (true) {
    uint8_t ready = 0;
    rangerLock();
    VL53L1_Error status = VL53L1_GetMeasurementDataReady(dev, &ready);
    rangerUnlock();
    if (status == VL53L1_ERROR_NONE && ready) {
      return true;
    }
    if (T2M(xTaskGetTickCount() - start) >= timeoutMs) {
      rangers[id].timeouts++;
      if (id == RANGER_DOWN) {
        zrTimeouts++;
      } else {
        mrTimeouts++;
      }
      return false;
    }
    vTaskDelay(M2T(1));
  }
}

static const char *stepName(int step)
{
  switch (step) {
    case VL53L1X_REINIT_NO_ANSWER: return "no answer";
    case VL53L1X_REINIT_ADDRESS: return "address change";
    case VL53L1X_REINIT_DATA_INIT: return "data init";
    case VL53L1X_REINIT_STATIC_INIT: return "static init";
    case STEP_START: return "start ranging";
    case STEP_EXPANDER: return "I/O expander";
    default: return "?";
  }
}

// 0 when the sensor is back and ranging, else the step that failed. A
// sensor just released from XSHUT is set up as at start-up.
static int bringUp(ranger_t *r)
{
  if (!r->start) {
    return STEP_START;
  }
  int step = r->xshutPin ? vl53l1xReinitFreshStep(r->dev, r->address)
                         : vl53l1xReinitStep(r->dev, r->address);
  if (step != VL53L1X_REINIT_OK) {
    return step;
  }
  return r->start(r->dev) ? 0 : STEP_START;
}

void rangerRecover(rangerId_t cause)
{
  TickType_t now = xTaskGetTickCount();
  uint32_t interval = rangers[cause].failedReinits >= MAX_FAILED_REINITS
      ? RECOVERY_DEAD_INTERVAL_MS
      : boardFailed ? RECOVERY_BOARD_INTERVAL_MS : RECOVERY_MIN_INTERVAL_MS;
  if (recoveredOnce && T2M(now - lastRecovery) < interval) {
    return;
  }

  rangerLock();
  recoveredOnce = true;
  recoveries++;
  if (recoveries <= 5 || recoveries % 50 == 0) {
    DEBUG_PRINT("Sensor %d %s (#%d)\n", cause,
                rangers[cause].off ? "off, retrying" : "timed out, recovering",
                recoveries);
  }

  // 1. Shut every sensor that has an XSHUT pin, so that at most one sensor
  //    (the Flow deck ToF) can answer at the default address. The expander
  //    is configured again in case it was reset too.
  bool expanderOk = true;
  if (xshutMask) {
    expanderOk = pca95x4ConfigOutput(PCA95X4_DEFAULT_ADDRESS, ~xshutMask);
    expanderOk &= pca95x4ClearOutput(PCA95X4_DEFAULT_ADDRESS, xshutMask);
    vTaskDelay(M2T(2));
  }

  // 2. Sensors without XSHUT: re-init unless it is reading fine right now.
  for (int i = 0; i < RANGER_COUNT; i++) {
    ranger_t *r = &rangers[i];
    if (!r->registered || r->xshutPin) {
      continue;
    }
    bool fresh = T2M(now - r->lastGood) < 200 && i != (int)cause;
    if (fresh) {
      continue;
    }
    int step = bringUp(r);
    if (step == 0) {
      r->off = false;
      r->failedReinits = 0;
      r->lastGood = xTaskGetTickCount();
    } else {
      lastStep = step;
      if (recoveries <= 10) {
        DEBUG_PRINT("Sensor %d restart failed: %s\n", i, stepName(step));
      }
      // No way to switch it off: keep trying, less often after a few tries.
      r->off = true;
      if (r->failedReinits < 255) {
        r->failedReinits++;
      }
      if (r->failedReinits == MAX_FAILED_REINITS) {
        DEBUG_PRINT("Sensor %d does not come back, retrying every 5 s\n", i);
      }
    }
  }

  // 3. Sensors with XSHUT, one at a time, each back at its own address.
  //    When the expander does not answer, or every sensor fails, the board
  //    as a whole is out (a loose contact, say): the sensors stay off but
  //    no failure counts against them, and it is retried every 2 s.
  int tried = 0, failed = 0;
  int failedStep[RANGER_COUNT] = {0};
  for (int i = 0; i < RANGER_COUNT; i++) {
    ranger_t *r = &rangers[i];
    if (!r->registered || !r->xshutPin) {
      continue;
    }
    if (r->failedReinits >= MAX_FAILED_REINITS) {
      r->off = true;
      continue;
    }
    tried++;
    int step = STEP_EXPANDER;
    if (expanderOk) {
      if (pca95x4SetOutput(PCA95X4_DEFAULT_ADDRESS, r->xshutPin)) {
        vTaskDelay(M2T(10));
        step = bringUp(r);
      }
    }
    if (step == 0) {
      r->off = false;
      r->failedReinits = 0;
      r->lastGood = xTaskGetTickCount();
    } else {
      if (expanderOk) {
        pca95x4ClearOutput(PCA95X4_DEFAULT_ADDRESS, r->xshutPin);
      }
      r->off = true;
      failed++;
      failedStep[i] = step;
      lastStep = step;
      if (recoveries <= 10) {
        DEBUG_PRINT("Sensor %d restart failed: %s\n", i, stepName(step));
      }
    }
  }
  bool wasBoardFailed = boardFailed;
  boardFailed = tried > 0 && failed == tried;
  if (boardFailed) {
    boardFailures++;
    if (!wasBoardFailed) {
      DEBUG_PRINT("Multi-ranger not answering (%s), retrying every 2 s\n",
                  stepName(lastStep));
    }
  } else {
    if (wasBoardFailed) {
      DEBUG_PRINT("Multi-ranger answering again\n");
    }
    // Only a sensor failing while others come back counts against it.
    for (int i = 0; i < RANGER_COUNT; i++) {
      if (failedStep[i] == 0) {
        continue;
      }
      ranger_t *r = &rangers[i];
      r->failedReinits++;
      if (r->failedReinits >= MAX_FAILED_REINITS) {
        DEBUG_PRINT("Sensor %d switched off\n", i);
      }
    }
  }

  updateOffMask();
  lastRecovery = xTaskGetTickCount();
  rangerUnlock();
}

static uint16_t zrAge(uint32_t timestamp, void *data)
{
  if (!rangers[RANGER_DOWN].registered) {
    return 0xFFFF;
  }
  uint32_t age = T2M(xTaskGetTickCount() - rangers[RANGER_DOWN].lastGood);
  return age > 0xFFFF ? 0xFFFF : (uint16_t)age;
}

static logByFunction_t zrAgeLogDef = {
  .acquireUInt16 = zrAge,
};

static uint8_t mifVersion = 11;

/**
 * Make-it-fly range sensor health.
 */
LOG_GROUP_START(mifRng)
/**
 * @brief Time since the last good Flow deck height reading [ms] (65535: no sensor)
 */
LOG_ADD_BY_FUNCTION(LOG_UINT16, zrAge, &zrAgeLogDef)
/**
 * @brief Number of Flow deck height reading timeouts
 */
LOG_ADD(LOG_UINT16, zrTo, &zrTimeouts)
/**
 * @brief Number of Multi-ranger reading timeouts
 */
LOG_ADD(LOG_UINT16, mrTo, &mrTimeouts)
/**
 * @brief Number of sensor recoveries
 */
LOG_ADD(LOG_UINT16, recov, &recoveries)
/**
 * @brief Sensors switched off: bit 0 down, 1 front, 2 back, 3 up, 4 left, 5 right
 */
LOG_ADD(LOG_UINT8, off, &offMask)
/**
 * @brief Last failed restart step: 1 no answer, 2 address change, 3 data init, 4 static init, 5 start ranging, 6 I/O expander
 */
LOG_ADD(LOG_UINT8, step, &lastStep)
/**
 * @brief Recoveries where the whole Multi-ranger failed to come back
 */
LOG_ADD(LOG_UINT16, boardFail, &boardFailures)
LOG_GROUP_STOP(mifRng)

/**
 * Make-it-fly firmware.
 */
PARAM_GROUP_START(mif)
/**
 * @brief Make-it-fly firmware change level (1: range sensor recovery and barometer height fallback; 2: start-up retries, a failed Multi-ranger sensor no longer stops the drone; 3: sensor presence really checked, switched-off sensors retried; 4: obstacle stop and escape; 5: restart failure steps, a whole-board failure no longer switches sensors off for good; 6: escape also for an object that appears close or comes inside the stop distance; 7: Multi-ranger restart as at start-up; 8: a switched-off sensor no longer blocks its direction; 9: looser hover check, why no escape; 10: fast escape legs, Multi-ranger at 20 Hz; 11: distances tripled)
 */
PARAM_ADD(PARAM_UINT8 | PARAM_RONLY, version, &mifVersion)
PARAM_GROUP_STOP(mif)
