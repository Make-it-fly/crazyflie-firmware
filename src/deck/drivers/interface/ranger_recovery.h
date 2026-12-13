/*
 * Make-it-fly (mif) firmware: recovery for the VL53L1 range sensors on the
 * Flow deck v2 and the Multi-ranger deck.
 *
 * The stock drivers wait for "data ready" in an endless loop. When a sensor
 * is reset by a glitch (it then answers at the default address 0x29) or
 * stops answering, the deck task hangs and the last range stays frozen
 * forever: the Kalman filter then flies without height. Here every wait has
 * a time limit; on a timeout all sensors are shut down and brought back, each
 * at its own address, and a sensor that cannot be brought back is switched
 * off for good.
 */
#ifndef __RANGER_RECOVERY_H__
#define __RANGER_RECOVERY_H__

#include <stdbool.h>
#include <stdint.h>
#include "vl53l1x.h"

typedef enum {
  RANGER_DOWN = 0,   // Flow deck v2 ToF (no XSHUT pin)
  RANGER_FRONT,
  RANGER_BACK,
  RANGER_UP,
  RANGER_LEFT,
  RANGER_RIGHT,
  RANGER_COUNT,
} rangerId_t;

// Starts ranging after (re)init; returns false when the sensor refuses.
typedef bool (*rangerStartFn)(VL53L1_Dev_t *dev);

// Registers a sensor after its first init. xshutPin is its PCA95x4 pin, or
// 0 for a sensor that cannot be switched off. A sensor whose first init
// failed is registered with ok = false and stays off.
void rangerRegister(rangerId_t id, VL53L1_Dev_t *dev, uint32_t xshutPin,
                    rangerStartFn start, bool ok);

// Waits for a measurement with a time limit. False on timeout.
bool rangerWaitDataReady(rangerId_t id, VL53L1_Dev_t *dev, uint32_t timeoutMs);

// Serializes access to the sensors with a running recovery.
void rangerLock(void);
void rangerUnlock(void);

// Notes a good reading.
void rangerGood(rangerId_t id);

// Shuts all sensors down and brings them back. Rate limited.
void rangerRecover(rangerId_t cause);

// True when the sensor is switched off (failed, or never came up).
bool rangerIsOff(rangerId_t id);

// True when the sensor is registered and switched off (false when it is
// not fitted at all).
bool rangerIsSwitchedOff(rangerId_t id);

// True when the sensor is off but has tries left (it is retried by a
// recovery, at most every 500 ms).
bool rangerMayRetry(rangerId_t id);

#endif
