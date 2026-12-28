# Channel power

![Integrated power for the center channel and both adjacent channels](easysa/channel-power.png)

*ARM emulation with synthetic inputs.*

Select **Channel Power**. Use **FREQ** to enter a center or **PRESET** to
cycle through 433.92, 868.1 and 915 MHz. **WIDTH** cycles through 62.5,
125, 250 and 500 kHz. **CUSTOM** accepts even widths in Hz from 25 kHz
through 20 MHz. Enter values using the unit keys. The jog shifts the center
by one channel. All three equal-width channels must fit inside the active
frequency range.

The shaded middle third is the selected channel. The large value estimates
integrated power at the RF input. Adjacent readings show the lower and upper
thirds. Each uses 150 of the 450 sweep points, summed in linear power and
scaled by channel width divided by 150 times RBW. The calculation shares the
[standard channel power](https://tinysa.org/wiki/pmwiki.php?n=TinySA4.MEASURE2)
routine. **SAVE CSV** records center, width, RBW and the three power values.

Use a steady or repeated signal for comparisons. Sweeping samples frequencies
at different times and can miss a short LoRa packet. This is a swept estimate.
There is no packet trigger, decoding or burst-power guarantee. The instrument
does not compensate for an external attenuator on this screen.

## Offline test

Run the [ARM checks](../tools/arm/README.md). The channel test compares
the integrated levels from the linked firmware with an independent sum
in milliwatts. It covers presets, custom values, 15 automatic widths,
the frequency grid, invalid samples, CSV and returning to the previous
sweep. Numerical agreement does not establish receiver accuracy.
