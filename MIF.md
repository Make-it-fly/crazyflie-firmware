# Make-it-fly Crazyflie firmware

Branch `mif`, based on the Bitcraze release `2026.08`. Tags: `2026.08+mif.<n>`.

## mif.1: range sensors recover instead of freezing

The stock Flow deck v2 and Multi-ranger drivers wait for "data ready" in an
endless loop. A VL53L1 sensor that is reset by a glitch (it then answers at
0x29) or stops answering hangs the deck task forever: the range freezes and
the Kalman filter loses its height ("State out of bounds", drift, climbing).

- Every wait has a time limit: Flow ToF 100 ms, Multi-ranger 200 ms.
- On a timeout all Multi-ranger sensors are shut down (XSHUT) and brought
  back one at a time at their own address; the Flow ToF is re-initialised,
  from 0x29 if it was reset. A Multi-ranger sensor that fails 3 times in a
  row is switched off and reports "no target" (32.767 m).
- With no ToF reading for 300 ms in flight, the barometer (calibrated
  against the height while the ToF works) holds the height.

| Log | Meaning |
|---|---|
| `mifRng.zrAge` | ms since the last good Flow deck height reading (65535: no Flow deck) |
| `mifRng.zrTo`, `mifRng.mrTo` | timeouts, Flow ToF / Multi-ranger |
| `mifRng.recov` | sensor recoveries |
| `mifRng.off` | sensors switched off: bit 0 down, 1 front, 2 back, 3 up, 4 left, 5 right |
| `mifBaro.active` | 1 while the barometer holds the height |
| `mifBaro.updates`, `mifBaro.ref` | fallback updates, barometer altitude at height 0 |

| Param | Default |
|---|---|
| `mif.version` (read only) | 1 |
| `mifBaro.enable` | 1 |
| `mifBaro.std` | 0.7 m |
| `mifBaro.staleMs` | 300 ms |

Console messages: `RNG: Sensor <n> timed out, recovering (#<k>)`,
`RNG: Sensor <n> switched off`, `ESTKALMAN: No height sensor reading, holding height on the barometer`.

## mif.2: a failed Multi-ranger sensor no longer stops the drone

The stock firmware gives a Multi-ranger sensor one try at start-up (2 ms
boot time). If it fails, the deck test fails and the drone does not start
at all (`SYS: deck [FAIL]`).

- A sensor that fails gets up to 3 more tries, each with a power cycle and a
  longer boot time (20, 30, 40 ms), at the same address.
- A sensor that still fails is switched off (bit set in `mifRng.off`,
  reports 32.767 m = "no target") and the drone starts. The deck test fails
  only when none of the five sensors works.
- `mif.version` = 2.

Console: `MR: Init front sensor, try 2 [OK]`, or
`MR: Init front sensor [FAIL], switched off` and `MR: 4 of 5 sensors working, see mifRng.off`.

Note: a switched-off sensor looks like "nothing there" to software that
reads only `range.*`. Check `mifRng.off` before relying on that direction.

## mif.3: sensor presence really checked; switched-off sensors retried

- mif.1 and mif.2 checked whether a sensor answers with the ST library's
  `VL53L1_GetDeviceInfo`, which only returns cached data and always
  succeeds. A Multi-ranger sensor restarted by a recovery (it is then at
  0x29) was taken to be at its own address, failed its set-up and was
  switched off; the start-up retries of mif.2 could never succeed. The
  check now reads the model ID register (0x010F = 0xEA) over I2C.
- A switched-off sensor with tries left is retried (at most every 500 ms,
  3 tries); before, it stayed off until some other sensor timed out.
- Boot time after XSHUT in a recovery 2 -> 10 ms.
- `mif.version` = 3.

## mif.4: obstacle stop and escape (Multi-ranger)

Module `src/modules/src/mif_avoid.c`, called in the stabilizer loop right
after Bitcraze's collision avoidance (which only avoids other Crazyflies),
on every setpoint before the controller.

- Stop: no setpoint (position or velocity) brings the drone closer than
  `mifAvoid.stop` (0.3 m) to what a Multi-ranger sensor sees (front, back,
  left, right, up); velocity slows over the last 0.3 m. A switched-off
  sensor sees nothing since mif.8 (`offBlocks`: blocked). Other directions stay free; it is not pushed
  away. Not downward (landing).
- Escape: while hovering, an object closer than `trigger` (0.4 m) coming
  faster than `approach` (0.15 m/s, its own speed: the drone's speed is
  taken out), in two readings in a row, makes it move in legs of `leg`
  (0.2 m) at `speed` (0.3 m/s): back + right (seen from the object), else
  back + left (the one ending nearer the box middle when both are free),
  else back, else up, else down (staying `minDownZ`, 0.4 m, above the
  floor). A leg needs its sensor working and leg + stop free. While the
  object still faces the drone (its edge not cleared) it slides on to the
  same side. Never past `leash` (0.5 m) from where it started (kept while
  the app still holds its old point) or outside `boxMin`/`boxMax`; at most
  6 legs. No free way: holds (cornered). The app's setpoints are ignored
  during the escape and 1 s after; then a setpoint still at the app's old
  hold point is moved to the new one.
- Log `mifAvoid.state` (0 idle, 1 escaping, 2 holding, 3 cornered),
  `escapes`, `cornered`, `blocked` (bits front, back, left, right, up),
  `holdX/Y/Z`. Console: `AVOID: Object coming from sensor <n> ...`.
- Params `mifAvoid.stop` (0 turns the stop off), `escape` (0 turns the
  escape off), `trigger`, `approach`, `leg`, `leash`, `minDownZ`, `speed`,
  `boxMinX/Y/Z`, `boxMaxX/Y/Z`. `mif.version` = 4.

## mif.5: why a restart fails; a whole-board failure is retried

On the bench (mif.4) every Multi-ranger sensor failed three restarts in a
row and all five were switched off for good. Now:

- Each failed restart says which step failed (console
  `RNG: Sensor <n> restart failed: <step>`, log `mifRng.step`): 1 no
  answer (neither at its address nor at 0x29), 2 address change, 3 data
  init, 4 static init, 5 start ranging, 6 I/O expander (the Multi-ranger's
  PCA chip that switches the sensors on did not answer).
- When the expander does not answer or every Multi-ranger sensor fails,
  the board as a whole is out: the sensors stay off (and blocked for the
  stop) but nothing counts against them, and it is retried every 2 s
  (`Multi-ranger not answering (<step>), retrying every 2 s`, then
  `Multi-ranger answering again`; log `mifRng.boardFail`). Only a sensor
  that fails while others come back counts toward being switched off.
- `mif.version` = 5.

## mif.6: the escape reacts to a hand that appears or creeps in

On the bench a hand jumped from "nothing there" to 0.3 m in one reading
and then crept to 0.2 m: no escape (it needed two readings closing faster
than 0.15 m/s). Now, while the drone does not move toward it (under
0.1 m/s), an escape also starts when an object appears within `trigger`
(from nothing or from farther) or comes inside `stop`, however slowly.
The readings on the ground are the starting point (a wall already there
at take-off did not come). `mif.version` = 6.

## mif.7: Multi-ranger sensors restarted as at start-up

On the bench (mif.6) every Multi-ranger restart failed with "no answer"
although the I/O expander answered. Start-up moves a sensor just
released from XSHUT by writing its new address to 0x29 at once; the
restart first read the model ID at 0x29 and gave up when that failed.
The restart of a Multi-ranger sensor now does exactly what start-up
does (write the address, then data and static init); only when that
write is refused does it look for the sensor at its own address.
`mif.version` = 7.

## mif.8: a switched-off sensor no longer blocks

Owner decision (2026-12-13): with a sensor switched off (the front, often)
the drone must still fly that way. The stop now treats a switched-off
sensor as seeing nothing; `mifAvoid.offBlocks` = 1 brings back the
blocking. The escape still never moves toward a side it cannot see.
`mif.version` = 8.

## mif.9: looser hover check; why no escape

On the bench a hand near the hovering drone (cfclient, Switch controller)
started no escape. The hover check now allows the drone 0.3 m/s (was
0.15), a velocity command of 0.15 m/s (was 0.05; stick drift) and a
position command 0.25 m away (was 0.15). Every object seen coming counts
in `mifAvoid.approaches`; `mifAvoid.whyNot` and the console
(`AVOID: Object from sensor <n> at <r> m: no escape (<why>)`) say why it
did not start one: 1 escape off, 2 the drone moves, 3 the command moves
it, 4 the command is not position or velocity (altitude hold), 5 no
Multi-ranger, 6 cornered. `mif.version` = 9.

## mif.10: fast escape legs; Multi-ranger at 20 Hz

On the bench the escape was too slow to see: a leg moved a position
setpoint at 0.3 m/s and the drone trailed it. A leg is now a dash: a
velocity command along the leg up to `mifAvoid.speed` (default 1.0 m/s),
slowing so it can stop at the leg's end (`mifAvoid.brake`, default
2.0 m/s^2), steering back onto the line; at the end the drone holds the
leg's end point. In the host simulation a 20 cm back + 20 cm side escape
now takes 0.7 s (was 1.8 s).

The Multi-ranger is read every 50 ms (was 100 ms; parameter
`multiranger.periodMs`, at least 20), so an object is seen up to 50 ms
sooner. A sensor that is not ready yet is waited for, so the cycle is
never shorter than the sensors allow; `multiranger.cycleMs` logs the
real cycle. `mif.version` = 10.

## mif.11: distances tripled

On the bench the drone reacted only when the hand was about 10 cm away,
too close to the propellers. Owner decision: triple the distances.
`mifAvoid.stop` 0.9 m (was 0.3), `mifAvoid.trigger` 1.2 m (was 0.4).
The free space an escape leg needs beyond its end, and the distance that
cuts a leg short, is now its own parameter `mifAvoid.clear` (0.3 m; was
the stop distance), so a 0.9 m stop does not leave the drone cornered in
a room. "Appeared" and "came inside" now need the reading to have been
0.1 m beyond the threshold, so a still wall whose reading jitters around
1.2 m or 0.9 m does not start escapes. `mif.version` = 11.

## Build

    make cf2_defconfig && make -j8     # arm-none-eabi-gcc; output build/cf2.bin

## Flash and roll back

cfclient: Connect > Bootloader, choose the `crazyflie-2026.08+mif.<n>.zip`
(only the STM32 firmware; the nRF51 firmware stays as it is), Program.
Roll back: flash the official `2026.08` release zip the same way.
