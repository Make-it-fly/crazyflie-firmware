/*
 * Make-it-fly (mif) firmware: obstacle stop and escape with the
 * Multi-ranger deck. See mif_avoid.h.
 */
#define DEBUG_MODULE "AVOID"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"

#include "debug.h"
#include "log.h"
#include "param.h"
#include "range.h"
#include "supervisor.h"
#include "ranger_recovery.h"
#include "mif_avoid.h"

// Sensors, in the order of rangeDirection_t: front, back, left, right, up.
#define N_SENSORS 5
#define SENSOR_UP 4
#define NO_SENSOR -1
#define LEG_DOWN 5

// A reading over this (m) is "nothing there" (the sensor's limit is 4 m).
#define MAX_RANGE 4.0f
#define MAX_LEGS 6
#define HOLD_AFTER_MS 1000
#define CORNERED_HOLD_MS 3000
#define READING_STALE_MS 500

// ---- Parameters (group mifAvoid) ----
static float stopDist = 0.9f;        // [m] 0: no stop
static uint8_t escapeOn = 1;
static float triggerDist = 1.2f;     // [m]
static float clearDist = 0.3f;       // [m] free beyond the end of a leg
static float approachSpeed = 0.15f;  // [m/s] the object's own speed
static float legLen = 0.2f;          // [m]
static float leash = 0.5f;           // [m] from where the escape started
static float minDownZ = 0.4f;        // [m] above the floor after a leg down
static float escapeSpeed = 1.0f;     // [m/s] top speed of a leg
static float brakeAcc = 2.0f;        // [m/s^2] slowing down at a leg's end
static uint8_t offBlocks = 0;        // a switched-off sensor blocks its way
static float boxMinX = -100.0f, boxMinY = -100.0f, boxMinZ = -100.0f;
static float boxMaxX = 100.0f, boxMaxY = 100.0f, boxMaxZ = 100.0f;

// ---- Log (group mifAvoid) ----
typedef enum {
  AVOID_IDLE = 0,
  AVOID_ESCAPING = 1,
  AVOID_HOLDING = 2,
  AVOID_CORNERED = 3,
} avoidState_t;

static uint8_t avoidState = AVOID_IDLE;
static uint16_t escapes;
static uint16_t cornered;
static uint8_t blockedMask;  // sensors that cut the setpoint, this tick
static uint16_t approaches;  // objects seen coming toward the drone
// Why the last approach did not start an escape: 0 it did, 1 escape off,
// 2 the drone moves, 3 the command moves it, 4 command not position or
// velocity (e.g. altitude hold), 5 no Multi-ranger, 6 already escaping or
// cornered.
static uint8_t whyNot;

typedef struct { float x, y, z; } v3_t;

static const v3_t bodyDir[N_SENSORS] = {
  { 1, 0, 0 }, { -1, 0, 0 }, { 0, 1, 0 }, { 0, -1, 0 }, { 0, 0, 1 },
};
static const rangerId_t rangerOf[N_SENSORS] = {
  RANGER_FRONT, RANGER_BACK, RANGER_LEFT, RANGER_RIGHT, RANGER_UP,
};

// Approach tracking, per sensor.
static float lastReading[N_SENSORS];
static uint32_t lastReadingMs[N_SENSORS];
static uint8_t approaching[N_SENSORS];

// Escape.
static int threat = NO_SENSOR;
static v3_t threatDir;
static v3_t escapeStart;
static v3_t holdPoint;          // where our own setpoint holds
static v3_t legFrom, legTo;
static int legSensor;           // sensor facing the leg, or LEG_DOWN
static uint32_t legStartMs;
static int legsDone;
static int sideSensor;          // the side we slide to, or NO_SENSOR
static uint32_t stateSinceMs;
static float holdYaw;

// After an escape: the app's old hold point maps to the new one.
static bool translating;
static v3_t appHold;
static v3_t newHold;

static inline v3_t v3(float x, float y, float z) { v3_t v = { x, y, z }; return v; }
static inline v3_t add(v3_t a, v3_t b) { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
static inline v3_t sub(v3_t a, v3_t b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
static inline v3_t scale(v3_t a, float s) { return v3(a.x * s, a.y * s, a.z * s); }
static inline float dot(v3_t a, v3_t b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline float norm(v3_t a) { return sqrtf(dot(a, a)); }
static inline v3_t posOf(const state_t *s) { return v3(s->position.x, s->position.y, s->position.z); }
static inline v3_t velOf(const state_t *s) { return v3(s->velocity.x, s->velocity.y, s->velocity.z); }

static uint32_t nowMs(void) { return T2M(xTaskGetTickCount()); }

static v3_t worldDir(int sensor, float yawDeg)
{
  v3_t b = bodyDir[sensor];
  float yaw = yawDeg * (float)M_PI / 180.0f;
  float c = cosf(yaw), s = sinf(yaw);
  return v3(b.x * c - b.y * s, b.x * s + b.y * c, b.z);
}

// The Multi-ranger deck answers (any sensor reads above 0).
static bool deckPresent(void)
{
  for (int i = 0; i < N_SENSORS; i++) {
    if (rangeGet((rangeDirection_t)i) > 0.0f) {
      return true;
    }
  }
  return false;
}

static bool switchedOff(int sensor)
{
  return rangerIsSwitchedOff(rangerOf[sensor]);
}

// Distance to an obstacle the sensor sees (m), or a negative value when it
// sees nothing. A switched-off sensor sees nothing (that way stays free),
// or with mifAvoid.offBlocks is an obstacle at 0 (blocked).
static float obstacleAt(int sensor)
{
  if (switchedOff(sensor)) {
    return offBlocks ? 0.0f : -1.0f;
  }
  float r = rangeGet((rangeDirection_t)sensor);
  if (r <= 0.0f || r > MAX_RANGE) {
    return -1.0f;
  }
  return r;
}

// Free for a leg: the sensor works and has a leg plus the stop distance.
static bool clearFor(int sensor)
{
  if (sensor == LEG_DOWN) {
    float zr = rangeGet(rangeDown);
    return zr > 0.0f && zr - legLen >= minDownZ;
  }
  if (switchedOff(sensor)) {
    return false;
  }
  float r = rangeGet((rangeDirection_t)sensor);
  if (r <= 0.0f) {
    return false;  // no deck
  }
  return r > MAX_RANGE || r >= legLen + clearDist;
}

static bool insideLimits(v3_t p)
{
  if (p.x < boxMinX || p.x > boxMaxX || p.y < boxMinY || p.y > boxMaxY ||
      p.z < boxMinZ || p.z > boxMaxZ) {
    return false;
  }
  return norm(sub(p, escapeStart)) <= leash + 0.001f;
}

// The sensor whose world direction is closest to d.
static int sensorToward(v3_t d, float yawDeg)
{
  int best = NO_SENSOR;
  float bestDot = 0.5f;
  for (int i = 0; i < N_SENSORS; i++) {
    float k = dot(worldDir(i, yawDeg), d);
    if (k > bestDot) {
      bestDot = k;
      best = i;
    }
  }
  return best;
}

static v3_t legDirOf(int sensor, float yawDeg)
{
  return sensor == LEG_DOWN ? v3(0, 0, -1) : worldDir(sensor, yawDeg);
}

// A leg is a dash: a velocity command along the leg, as fast as escapeSpeed
// allows, slowing so that it can stop at the end (brakeAcc), and steering
// back onto the line.
static void dashLeg(setpoint_t *sp, v3_t pos)
{
  v3_t d = legDirOf(legSensor, holdYaw);
  v3_t toEnd = sub(legTo, pos);
  float along = dot(toEnd, d);
  float rem = along > 0.0f ? along : 0.0f;
  float v = sqrtf(2.0f * brakeAcc * rem);
  if (v > escapeSpeed) v = escapeSpeed;
  v3_t off = sub(toEnd, scale(d, along));
  v3_t vel = add(scale(d, v), scale(off, 2.0f));
  sp->mode.x = modeVelocity; sp->mode.y = modeVelocity;
  sp->velocity.x = vel.x; sp->velocity.y = vel.y;
  sp->velocity_body = false;
  if (d.z != 0.0f) {
    sp->mode.z = modeVelocity;
    sp->velocity.z = vel.z;
  } else {
    sp->mode.z = modeAbs;
    sp->position.z = legTo.z;
    sp->velocity.z = 0;
  }
  sp->mode.roll = modeDisable; sp->mode.pitch = modeDisable;
  sp->mode.yaw = modeAbs;
  sp->attitude.yaw = holdYaw;
}

static void startLeg(int sensor, v3_t from, float yawDeg)
{
  legSensor = sensor;
  legFrom = from;
  legTo = add(from, scale(legDirOf(sensor, yawDeg), legLen));
  legStartMs = nowMs();
  holdPoint = from;
}

// Up to two legs from p: a candidate is usable when every leg is free and
// ends inside the limits. Returns true and the legs, or false.
static bool candidate(int a, int b, v3_t p, float yawDeg)
{
  if (a == NO_SENSOR || !clearFor(a)) {
    return false;
  }
  v3_t p1 = add(p, scale(legDirOf(a, yawDeg), legLen));
  if (!insideLimits(p1)) {
    return false;
  }
  if (b != NO_SENSOR) {
    if (!clearFor(b)) {
      return false;
    }
    v3_t p2 = add(p1, scale(legDirOf(b, yawDeg), legLen));
    if (!insideLimits(p2)) {
      return false;
    }
  }
  return true;
}

// Plans the next move from p. Order (seen from the object): back + right,
// back + left, back, up, down. For an object above: down.
static bool plan(v3_t p, float yawDeg)
{
  int back, right, left;
  if (threat == SENSOR_UP) {
    back = NO_SENSOR; right = NO_SENSOR; left = NO_SENSOR;
  } else {
    back = sensorToward(scale(threatDir, -1), yawDeg);
    right = sensorToward(v3(threatDir.y, -threatDir.x, 0), yawDeg);
    left = sensorToward(v3(-threatDir.y, threatDir.x, 0), yawDeg);
  }

  bool r = candidate(back, right, p, yawDeg);
  bool l = candidate(back, left, p, yawDeg);
  if (r && l) {
    // Both free: the one that ends nearer the middle of the box.
    v3_t mid = v3((boxMinX + boxMaxX) / 2, (boxMinY + boxMaxY) / 2, 0);
    v3_t endR = add(p, add(scale(legDirOf(back, yawDeg), legLen), scale(legDirOf(right, yawDeg), legLen)));
    v3_t endL = add(p, add(scale(legDirOf(back, yawDeg), legLen), scale(legDirOf(left, yawDeg), legLen)));
    v3_t dr = sub(endR, mid), dl = sub(endL, mid);
    dr.z = 0; dl.z = 0;
    if (norm(dl) + 0.05f < norm(dr)) {
      r = false;
    }
  }
  if (r || l) {
    sideSensor = r ? right : left;
    startLeg(back, p, yawDeg);
    return true;
  }
  sideSensor = NO_SENSOR;
  if (candidate(back, NO_SENSOR, p, yawDeg)) { startLeg(back, p, yawDeg); return true; }
  if (threat != SENSOR_UP && candidate(SENSOR_UP, NO_SENSOR, p, yawDeg)) {
    startLeg(SENSOR_UP, p, yawDeg);
    return true;
  }
  if (candidate(LEG_DOWN, NO_SENSOR, p, yawDeg)) { startLeg(LEG_DOWN, p, yawDeg); return true; }
  return false;
}

static void setState(avoidState_t s)
{
  avoidState = s;
  stateSinceMs = nowMs();
}

// The object no longer faces the drone closely.
static bool threatGone(void)
{
  float r = obstacleAt(threat);
  return r < 0.0f || r > triggerDist + 0.1f;
}

static void finishEscape(void)
{
  translating = true;
  newHold = holdPoint;
  setState(AVOID_HOLDING);
  DEBUG_PRINT("Escape done after %d legs\n", legsDone);
}

// Tracks the readings; returns a sensor whose object comes toward the
// drone, or NO_SENSOR. While the drone is not moving toward it, an object
// comes when it:
// - appears within triggerDist (from nothing, or from farther), at once;
// - comes inside stopDist, however slowly;
// - closes faster than approachSpeed (its own speed) in two readings.
static int detectApproach(const state_t *state)
{
  uint32_t now = nowMs();
  v3_t vel = velOf(state);
  int found = NO_SENSOR;
  for (int i = 0; i < N_SENSORS; i++) {
    float r = obstacleAt(i);
    float prev = lastReading[i];
    if (r == prev) {
      if (now - lastReadingMs[i] > READING_STALE_MS) {
        approaching[i] = 0;
      }
      continue;
    }
    lastReading[i] = r;
    float dt = (now - lastReadingMs[i]) / 1000.0f;
    lastReadingMs[i] = now;
    if (r <= 0.0f) {
      // Nothing there (or a switched-off sensor).
      approaching[i] = 0;
      continue;
    }
    float own = dot(vel, worldDir(i, state->attitude.yaw));
    bool drifting = own > 0.1f;  // the drone itself moves toward it
    bool wasNothing = prev < 0.0f;
    // 0.1 m of hysteresis: a still wall whose reading jitters around a
    // threshold does not count as coming.
    bool appeared = r < triggerDist && (wasNothing || prev >= triggerDist + 0.1f);
    bool cameInside = r < stopDist && (wasNothing || prev >= stopDist + 0.1f);
    if (!drifting && (appeared || cameInside)) {
      approaching[i] = 2;
    } else if (prev > 0.0f && dt > 0.02f && dt < 0.5f) {
      // The range shrinks by the drone's own speed toward it plus the
      // object's speed toward the drone.
      float objectSpeed = -(r - prev) / dt - own;
      if (r < triggerDist && objectSpeed > approachSpeed) {
        if (approaching[i] < 255) approaching[i]++;
      } else {
        approaching[i] = 0;
      }
    } else {
      approaching[i] = 0;
    }
    if (approaching[i] >= 2 && found == NO_SENSOR) {
      found = i;
    }
  }
  return found;
}

// The app still sends its hold point from before the escape.
static bool appAtOldHold(const setpoint_t *sp)
{
  return translating && sp->mode.x == modeAbs && sp->mode.y == modeAbs &&
         fabsf(sp->position.x - appHold.x) < 0.05f &&
         fabsf(sp->position.y - appHold.y) < 0.05f &&
         fabsf(sp->position.z - appHold.z) < 0.05f;
}

// 0 when the drone hovers: slow, and the command keeps it where it is (or
// is still the app's old hold point after an escape); else why not (see
// whyNot).
static uint8_t notHovering(const setpoint_t *sp, const state_t *state)
{
  v3_t vel = velOf(state);
  if (sqrtf(vel.x * vel.x + vel.y * vel.y) > 0.3f || fabsf(vel.z) > 0.3f) {
    return 2;
  }
  if (appAtOldHold(sp)) {
    return 0;
  }
  if (sp->mode.x == modeAbs && sp->mode.y == modeAbs) {
    float dx = sp->position.x - state->position.x;
    float dy = sp->position.y - state->position.y;
    return sqrtf(dx * dx + dy * dy) < 0.25f ? 0 : 3;
  }
  if (sp->mode.x == modeVelocity && sp->mode.y == modeVelocity) {
    return fabsf(sp->velocity.x) < 0.15f && fabsf(sp->velocity.y) < 0.15f ? 0 : 3;
  }
  return 4;
}

// Stop: no setpoint closer than stopDist to what a sensor sees.
static void applyStop(setpoint_t *sp, const state_t *state)
{
  blockedMask = 0;
  if (stopDist <= 0.0f || !deckPresent()) {
    return;
  }
  v3_t pos = posOf(state);
  for (int i = 0; i < N_SENSORS; i++) {
    float r = obstacleAt(i);
    if (r < 0.0f) {
      continue;
    }
    float room = r - stopDist;
    if (room < 0.0f) room = 0.0f;
    bool posMode = (i == SENSOR_UP) ? sp->mode.z == modeAbs
                                    : (sp->mode.x == modeAbs && sp->mode.y == modeAbs);
    bool velMode = (i == SENSOR_UP) ? sp->mode.z == modeVelocity
                                    : (sp->mode.x == modeVelocity && sp->mode.y == modeVelocity);
    if (posMode) {
      v3_t d = worldDir(i, state->attitude.yaw);
      v3_t s = v3(sp->position.x, sp->position.y, sp->position.z);
      float over = dot(sub(s, pos), d) - room;
      if (over > 0.0f) {
        s = sub(s, scale(d, over));
        sp->position.x = s.x; sp->position.y = s.y; sp->position.z = s.z;
        blockedMask |= (1 << i);
      }
    } else if (velMode) {
      v3_t d = sp->velocity_body ? bodyDir[i] : worldDir(i, state->attitude.yaw);
      v3_t v = v3(sp->velocity.x, sp->velocity.y, sp->velocity.z);
      float toward = dot(v, d);
      // Slow down over the last 0.3 m, stop at stopDist.
      float allowed = toward * (room >= 0.3f ? 1.0f : room / 0.3f);
      if (toward > 0.0f && allowed < toward) {
        v = sub(v, scale(d, toward - allowed));
        sp->velocity.x = v.x; sp->velocity.y = v.y; sp->velocity.z = v.z;
        blockedMask |= (1 << i);
      }
    }
  }
}

static void holdAt(setpoint_t *sp, v3_t p)
{
  sp->mode.x = modeAbs; sp->mode.y = modeAbs; sp->mode.z = modeAbs;
  sp->position.x = p.x; sp->position.y = p.y; sp->position.z = p.z;
  sp->velocity.x = 0; sp->velocity.y = 0; sp->velocity.z = 0;
  sp->velocity_body = false;
  sp->mode.roll = modeDisable; sp->mode.pitch = modeDisable;
  sp->mode.yaw = modeAbs;
  sp->attitude.yaw = holdYaw;
}

static void reset(void)
{
  if (avoidState != AVOID_IDLE) {
    setState(AVOID_IDLE);
  }
  // On the ground the readings are the starting point: what is already
  // close at take-off (a wall) did not come toward the drone.
  for (int i = 0; i < N_SENSORS; i++) {
    lastReading[i] = obstacleAt(i);
    lastReadingMs[i] = nowMs();
    approaching[i] = 0;
  }
  threat = NO_SENSOR;
  translating = false;
}

void mifAvoidUpdateSetpoint(setpoint_t *setpoint, const state_t *state,
                            stabilizerStep_t stabilizerStep)
{
  // Stopped motors, landing on the stop setpoint, or not flying: nothing.
  bool flightSetpoint = setpoint->mode.z != modeDisable;
  if (!supervisorIsFlying() || !flightSetpoint) {
    reset();
    blockedMask = 0;
    return;
  }

  v3_t pos = posOf(state);
  uint32_t now = nowMs();

  // Approach detection at 100 Hz.
  int found = NO_SENSOR;
  if (RATE_DO_EXECUTE(RATE_100_HZ, stabilizerStep)) {
    found = detectApproach(state);
  }

  switch (avoidState) {
    case AVOID_IDLE:
    case AVOID_HOLDING:
    case AVOID_CORNERED:
      if (avoidState == AVOID_HOLDING && now - stateSinceMs > HOLD_AFTER_MS) {
        setState(AVOID_IDLE);
      }
      if (avoidState == AVOID_CORNERED &&
          (threatGone() || now - stateSinceMs > CORNERED_HOLD_MS)) {
        setState(AVOID_IDLE);
      }
      bool go = false;
      if (found != NO_SENSOR) {
        approaches++;
        whyNot = !escapeOn ? 1
               : !deckPresent() ? 5
               : avoidState == AVOID_CORNERED ? 6
               : notHovering(setpoint, state);
        go = whyNot == 0;
        if (!go) {
          DEBUG_PRINT("Object from sensor %d at %.2f m: no escape (%d)\n",
                      found, (double)obstacleAt(found), whyNot);
        }
      }
      if (go) {
        threat = found;
        threatDir = worldDir(found, state->attitude.yaw);
        threatDir.z = 0;
        holdYaw = state->attitude.yaw;
        legsDone = 0;
        if (!appAtOldHold(setpoint)) {
          // A new escape: the leash starts here. While the app still holds
          // the point from before an earlier escape, the leash stays there,
          // so an object that follows cannot push the drone away.
          escapeStart = pos;
          if (setpoint->mode.x == modeAbs && setpoint->mode.y == modeAbs) {
            appHold = v3(setpoint->position.x, setpoint->position.y, setpoint->position.z);
          } else {
            appHold = pos;
          }
        }
        translating = false;
        escapes++;
        if (plan(pos, holdYaw)) {
          setState(AVOID_ESCAPING);
          DEBUG_PRINT("Object coming from sensor %d at %.2f m: escaping\n",
                      found, (double)obstacleAt(found));
        } else {
          cornered++;
          setState(AVOID_CORNERED);
          DEBUG_PRINT("Object coming from sensor %d: no free way, holding\n", found);
        }
      }
      break;
    case AVOID_ESCAPING:
      break;
  }

  if (avoidState == AVOID_ESCAPING) {
    float t = (now - legStartMs) / 1000.0f;
    float rem = dot(sub(legTo, pos), legDirOf(legSensor, holdYaw));

    // Something in the way of the leg: stop the leg where we are.
    bool blocked = false;
    if (legSensor != LEG_DOWN) {
      float r = obstacleAt(legSensor);
      blocked = r >= 0.0f && r < clearDist;
    }
    bool arrived = rem < 0.04f || t > legLen / 0.1f + 1.0f;

    if (blocked || arrived) {
      holdPoint = blocked ? pos : legTo;
      legsDone++;
      int next = NO_SENSOR;
      if (!blocked && sideSensor != NO_SENSOR && legSensor != sideSensor) {
        // The first leg was back; now to the side.
        next = sideSensor;
      } else if (!threatGone() && !blocked && sideSensor != NO_SENSOR) {
        // Still facing the object: its edge is not cleared, slide on.
        next = sideSensor;
      }
      if (legsDone >= MAX_LEGS) {
        finishEscape();
      } else if (next != NO_SENSOR && candidate(next, NO_SENSOR, holdPoint, holdYaw)) {
        startLeg(next, holdPoint, holdYaw);
      } else if (threatGone()) {
        finishEscape();
      } else if (!plan(holdPoint, holdYaw)) {
        cornered++;
        newHold = holdPoint;
        translating = true;
        setState(AVOID_CORNERED);
        DEBUG_PRINT("Escape cornered after %d legs, holding\n", legsDone);
      }
    }
    if (avoidState == AVOID_ESCAPING) {
      dashLeg(setpoint, pos);
    } else {
      holdAt(setpoint, translating ? newHold : holdPoint);
    }
    blockedMask = 0;
    return;
  }

  if (avoidState == AVOID_HOLDING || avoidState == AVOID_CORNERED) {
    if (translating) {
      holdAt(setpoint, newHold);
      return;
    }
  }

  // Back to the app: while it still sends its old hold point, it means the
  // new one.
  if (translating) {
    if (appAtOldHold(setpoint)) {
      setpoint->position.x = newHold.x;
      setpoint->position.y = newHold.y;
      setpoint->position.z = newHold.z;
    } else {
      translating = false;
    }
  }

  applyStop(setpoint, state);
}

/**
 * Make-it-fly obstacle stop and escape (Multi-ranger).
 */
LOG_GROUP_START(mifAvoid)
/**
 * @brief 0 idle, 1 escaping, 2 holding after an escape, 3 cornered (no free way)
 */
LOG_ADD(LOG_UINT8, state, &avoidState)
/**
 * @brief Number of escapes started
 */
LOG_ADD(LOG_UINT16, escapes, &escapes)
/**
 * @brief Objects seen coming toward the drone
 */
LOG_ADD(LOG_UINT16, approaches, &approaches)
/**
 * @brief Why the last one did not start an escape: 0 it did, 1 escape off, 2 the drone moves, 3 the command moves it, 4 command not position or velocity (altitude hold), 5 no Multi-ranger, 6 cornered
 */
LOG_ADD(LOG_UINT8, whyNot, &whyNot)
/**
 * @brief Number of times no free way was found
 */
LOG_ADD(LOG_UINT16, cornered, &cornered)
/**
 * @brief Sensors that cut the setpoint: bit 0 front, 1 back, 2 left, 3 right, 4 up
 */
LOG_ADD(LOG_UINT8, blocked, &blockedMask)
/**
 * @brief Where the drone holds after an escape [m]
 */
LOG_ADD(LOG_FLOAT, holdX, &newHold.x)
LOG_ADD(LOG_FLOAT, holdY, &newHold.y)
LOG_ADD(LOG_FLOAT, holdZ, &newHold.z)
LOG_GROUP_STOP(mifAvoid)

/**
 * Make-it-fly obstacle stop and escape (Multi-ranger).
 */
PARAM_GROUP_START(mifAvoid)
/**
 * @brief Closest a setpoint may bring the drone to an obstacle [m] (0: no stop; default 0.9)
 */
PARAM_ADD(PARAM_FLOAT, stop, &stopDist)
/**
 * @brief Nonzero to move away from an object coming toward the hovering drone (default 1)
 */
PARAM_ADD(PARAM_UINT8, escape, &escapeOn)
/**
 * @brief Nonzero: a sensor the firmware switched off blocks its direction (default 0: that way stays free)
 */
PARAM_ADD(PARAM_UINT8, offBlocks, &offBlocks)
/**
 * @brief An object closer than this starts an escape [m] (default 1.2)
 */
PARAM_ADD(PARAM_FLOAT, trigger, &triggerDist)
/**
 * @brief An escape leg needs this much free space beyond its end, and stops when something is closer [m] (default 0.3)
 */
PARAM_ADD(PARAM_FLOAT, clear, &clearDist)
/**
 * @brief The object's own speed toward the drone that starts an escape [m/s] (default 0.15)
 */
PARAM_ADD(PARAM_FLOAT, approach, &approachSpeed)
/**
 * @brief Length of one escape leg [m] (default 0.2)
 */
PARAM_ADD(PARAM_FLOAT, leg, &legLen)
/**
 * @brief Farthest an escape goes from where it started [m] (default 0.5)
 */
PARAM_ADD(PARAM_FLOAT, leash, &leash)
/**
 * @brief Least height above the floor after a leg down [m] (default 0.4)
 */
PARAM_ADD(PARAM_FLOAT, minDownZ, &minDownZ)
/**
 * @brief Top speed of an escape leg [m/s] (default 1.0)
 */
PARAM_ADD(PARAM_FLOAT, speed, &escapeSpeed)
/**
 * @brief Slowing down at the end of a leg [m/s^2] (default 2.0)
 */
PARAM_ADD(PARAM_FLOAT, brake, &brakeAcc)
/**
 * @brief The box an escape stays in [m], in the estimate's frame (default +/-100)
 */
PARAM_ADD(PARAM_FLOAT, boxMinX, &boxMinX)
PARAM_ADD(PARAM_FLOAT, boxMinY, &boxMinY)
PARAM_ADD(PARAM_FLOAT, boxMinZ, &boxMinZ)
PARAM_ADD(PARAM_FLOAT, boxMaxX, &boxMaxX)
PARAM_ADD(PARAM_FLOAT, boxMaxY, &boxMaxY)
PARAM_ADD(PARAM_FLOAT, boxMaxZ, &boxMaxZ)
PARAM_GROUP_STOP(mifAvoid)
