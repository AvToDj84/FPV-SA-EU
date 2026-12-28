# Input level calibration

![Calibration confirmation after a successful simulated self test](easysa/level-calibration.png)

*ARM emulation with synthetic inputs.*

1. Open **Settings → Level calibration**. Disconnect external signals and
   antennas. Connect CAL directly to RF with a short SMA cable, following
   the [tinySA calibration guide](https://www.tinysa.org/wiki/pmwiki.php?n=TinySA4.CALIBRATEMENU).
2. Tap **SELF TEST**. Follow the prompts. All 14 checks must pass in this
   run. You can still leave with **BACK**.
3. Keep the cable in place. Tap **CALIBRATE** only when ready to save the
   new input levels. Keep the instrument powered until the result appears.
   On success, disconnect the cable and follow the manufacturer's restart
   procedure. Check the calibration indicator after restart.

The firmware displays the normal input range for the device. The separate
harmonic correction requires an external reference. This workflow skips it.
**HARM** marks a range beyond the normal crossover. **UNCAL** warns about
missing input calibration. Neither flag certifies RF accuracy.

During calibration the firmware keeps a copy of the active configuration
in CPU-only RAM. A failed measurement restores this copy before any new
settings are written. A successful measurement writes the configuration
once and compares it to flash. This also persists other live configuration
values. Ultra and the output calibration retain their values. The instrument
has a single configuration area. Power loss or a failed flash readback can
leave that area invalid. If verification fails, the old values are available
in RAM only. Check the backup before restarting.

## Offline test

Follow [the ARM test instructions](../tools/arm/README.md) to run
`tools/arm/test_level.py`. The test exercises the self-test dispatcher,
calibration loop, config checksum and readback in the linked image.
RF readings, component tests and the physical flash controller are simulated.
A real calibration and power cycle still need a bench check.
