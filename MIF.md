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

## Build

    make cf2_defconfig && make -j8     # arm-none-eabi-gcc; output build/cf2.bin

## Flash and roll back

cfclient: Connect > Bootloader, choose the `crazyflie-2026.08+mif.<n>.zip`
(only the STM32 firmware; the nRF51 firmware stays as it is), Program.
Roll back: flash the official `2026.08` release zip the same way.
