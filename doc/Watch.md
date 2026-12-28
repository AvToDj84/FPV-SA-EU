# Watch for changes in a band

![Two rising peaks above the learned background](easysa/watch-mode.png)

*ARM emulation with synthetic inputs.*

Choose **Watch → BAND**. Leave the receiver in the normal background
environment for eight completed live sweeps. The ninth sweep starts
comparison. A steady signal present during learning becomes part of the
reference. Press **LEARN** to replace it. Changing the band, sweep grid or
resolution bandwidth (RBW) starts learning again.

- Tap **+10 dB** to cycle through +15, +20, +6 and +10 dB.
- **RISE** shows the increase over the strongest learned value in the bin
  and its immediate neighbours. The reference rounds up to whole dBm.
  This reduces false changes from slight frequency shifts.
- Up to four separated peaks are ranked by increase. Each must also clear
  the current noise floor by 10 dB. Unchanged carriers stay on the plot.
- Press **PAUSE** to freeze the ranking, choose a peak, then press **CHECK**
  to open Signal Check at its frequency. Resume before changing the threshold.
- **SAVE CSV** exports the displayed sweep as frequency and level, compatible with Band Scan.
  Use **SAVE BMP** to capture the ranked changes.
- The reference stays in RAM for the current session. Watch uses live data
  even if Band Scan previously used HOLD. An invalid trace restarts learning.

## Offline test

Run [the ARM checks](../tools/arm/README.md) with synthetic signals.
The test covers the eight-sweep reference, threshold changes, a stable
signal drifting by one bin, partial sweeps, both band edges, new grid
and RBW, and CSV from the paused trace. Check real-world sensitivity and
false detections with representative noise and interference before release.
