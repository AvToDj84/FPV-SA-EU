# SD profiles

![SD profile confirmation with generator output off](easysa/sd-profiles.png)

*ARM emulation with synthetic inputs.*

Open **SD Profiles**, highlight a slot, choose **SAVE** or **LOAD**, check
the summary and confirm. **CANCEL** or the jog press dismisses the prompt.
There are eight slots. The firmware never auto-loads a card at boot.

| Screen | Recalled settings |
| --- | --- |
| Signal Check | Target frequency and span |
| Band Scan | Band, custom limits and HOLD |
| Transmitter Check | Band, external attenuation and limit |
| Signal Generator | Frequency, level, modulation and step. Output always starts off |
| Filter Test | Start and stop. Take a fresh reference after recall |

Profiles exclude calibration, Ultra, display preferences and live traces.
The firmware restores the normal RTC subset at boot. Use **LOAD** again for
the full setup. A setting beyond the active hardware range can require a
different band or Ultra mode. The format reserves fields for the optional
Watch and Channel Power tasks. Builds with those screens also store the
rise threshold, center frequency and channel width. A load starts the next
Watch session with a fresh background.

Each slot alternates two 96-byte, versioned records in the card root, for
example `EZP1A.PRF` and `EZP1B.PRF`. The firmware checks the slot, generation,
ranges and CRC-32. It rereads the selection before applying it and verifies a
write by reopening the record. **Recovery copy** means the other record
failed validation. Load the valid copy and save to a different slot. A slot
with an invalid file is protected against overwrite. Keep independent
backups of important profiles. A filesystem failure can affect both copies.

## Offline test

Run the [ARM checks](../tools/arm/README.md). The tests exercise FatFs on
RAM disks, including every slot, several generations, 64-bit frequencies,
a damaged record, a card change after confirmation, a full volume and
write and sync faults. Physical card and power-loss checks are still needed.
