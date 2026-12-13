/*
 * Make-it-fly (mif) firmware: obstacle stop and escape with the
 * Multi-ranger deck.
 *
 * Every setpoint passes through here before the controller:
 * - Stop: no setpoint moves the drone closer than mifAvoid.stop to an
 *   obstacle a Multi-ranger sensor sees (front, back, left, right, up); a
 *   sensor the firmware switched off sees nothing (with mifAvoid.offBlocks
 *   it blocks). Other directions
 *   stay free; the drone is not pushed away.
 * - Escape: while the drone hovers, an object coming toward it (closer than
 *   mifAvoid.trigger and closing faster than mifAvoid.approach) makes it
 *   move away in legs of mifAvoid.leg: back and right (seen from the
 *   object), else back and left, else back, else up, else down (staying
 *   mifAvoid.minDownZ above the floor). It keeps sliding to the same side
 *   while the object still faces it (its edge not cleared yet), within
 *   mifAvoid.leash of where it started and inside the box
 *   mifAvoid.boxMin/boxMax. The app's setpoints are ignored meanwhile;
 *   after it, a setpoint still at the app's old hold point is moved to the
 *   new one.
 */
#ifndef __MIF_AVOID_H__
#define __MIF_AVOID_H__

#include "stabilizer_types.h"

void mifAvoidUpdateSetpoint(setpoint_t *setpoint, const state_t *state,
                            stabilizerStep_t stabilizerStep);

#endif
