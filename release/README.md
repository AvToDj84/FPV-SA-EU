# EasySA 0.28 FPV/EU for the tinySA Ultra

File: `EasySA-0.28-FPV-EU-tinySA-Ultra.bin` (240,504 bytes of 245,760 available flash)
SHA-256: 1abf60fc5e7e6505bfa946b5c1236a51b2db7dc63d6f4f5d66fd68d4f8c89129
Built with arm-none-eabi-gcc 13.2 from EasySA 87fd310 + `easysa-0.28-fpv-eu.patch` (8 commits).
Not yet tested on a real unit: keep a backup.

## Flashing (any one of these)
1. **WebFlasher** (Chrome/Edge): https://alpineradiowaves.github.io/EasySA/flasher/ -> choose "a .bin file on your computer" -> select this file.
2. **SD card**: copy the .bin to the microSD card (or use Settings -> SD card as USB drive), then Settings -> Install firmware from SD card.
3. **dfu-util**: put the unit in DFU mode (hold the jog while switching on, or Settings -> Firmware update, press twice), then
   - backup: `dfu-util -d 0483:df11 -a 0 -s 0x08000000:262144 -U tinysa-backup.bin`
   - flash:  `dfu-util -d 0483:df11 -a 0 -s 0x08000000:leave -D EasySA-0.28-FPV-EU-tinySA-Ultra.bin`
Calibration (flash config page) is not touched. Settings of 0.27 are kept; only the remembered band of Band Scan and Transmitter Check is set to ELRS 868.
To go back: flash your backup, the original EasySA 0.27, or the stock tinySA firmware.

## What changed
- New group **FPV drones** (10 bands): ELRS 868 (863-870), ELRS 915 (902-928), 1.3 GHz (1040-1380), Mil 2.2G (2200-2300), Mil 2.5G (2450-2550),
  Mil 2.6G (2600-2700), 3.3 GHz (3150-3650), 4.9G X (4970-5220), 5.8G L (5340-5640), 5.8 GHz (5640-5960).
- New group **GNSS** (6 bands): GNSS all 1160-1610, L5/E5a 1164-1189, E5b 1195-1219, L2 1215-1240, E6 1260-1300, L1/E1 1559-1591.
  GNSS signals themselves are below the noise floor of the tinySA; what you see there are jammers or other emitters.
- **Peak names**: FPV channel names within +-4 MHz, closest first (e.g. "R5/A4/B5"); 1.2/1.3 GHz channels within +-8 MHz ("1G3 ch1".."ch8", "1G3 1258");
  GNSS centres within +-5 MHz ("GPS L1/E1", "GPS L2", "L5/E5a", "Gal E5b", "Gal E6"); then the BE/NL allocation labels; then range labels
  ("Mil telem", "3.3G video", "4.9G video", "5.8G low", "5.8G video", "1.3G video", "ISM 2.4", "Mil/2.4 ext").
- 5.8 GHz channel tables: A 5865..5725, B 5733..5866, E 5705..5945, F 5740..5880, R 5658..5917, H 5653..5933 (40 MHz steps),
  L 5362..5621 (Betaflight "LOWRACE"; some VTXs use 5333..5613 for L), X 4990..5200 (30 MHz steps; vendor-specific).
- **BE/NL labels** (BIPT, RDI / Nationaal Frequentieplan, EU 2021/1730): LoRaWAN 868.1/.3/.5, ELRS/Alarm (868.6-868.7, 869.2-869.4, 869.65-869.7),
  ELRS/RFID 865.6-867.6, ELRS/SRD 863-870, NL Defence 870-873, IoT/NL Def 873-874.4, Rail UL 874.4-876, GSM-R UL 876-880, B8 UL 880-902,
  ELRS/B8 UL 902-915, ELRS/NL Def 915-916.1 and 918.9-919.4, ELRS/RFID 916.1-918.9, ELRS/Rail 919.4-921, ELRS/GSM-R 921-925, ELRS/B8 DL 925-928,
  B8 DL 928-960, n28 UL/DL, B20 UL/DL, B32 SDL 1427-1517, B3 UL/DL, DECT, Rail FRMCS 1900-1910, B1 UL/DL, B7 UL/DL, B38 TDD, n78 (3400-3650 "n78/3.3G v").
- **Cellular network list**: n28 700, B20 800, B8 900, B32 1400, B3 1800, B1 2100, B7 2600, n78 3500 (downlink ranges).
- **Removed**: amateur HF and VHF/UHF bands, DAB+, US/Asia bands (FRS/GMRS, MURS, NOAA WX, UHF CB, 850/1900/2300/3700 MHz), the IARU region setting.
- **Transmitter Check**: bands above the measurable range are refused with "Turn on Ultra mode"; when 2H is above the range the verdict is
  "POWER ONLY" instead of a false CLEAN.
- Greeting at power on: "TOGETHER WE SOLVE / TOUGH PROBLEMS".

## Limits
- Ultra mode off: the tinySA Ultra stops at 800 MHz (900 MHz on units with the high IF). ELRS 868 (default band) and everything above need Ultra mode on those units.
- Above about 5.3-5.4 GHz (ZS405/406) the tinySA measures in harmonic mode: lower sensitivity on 5.8 GHz.
  For a better quality scan above 5 GHz, use a Zeenko amplifier (LNA) in front of the RF input, optionally with a 4900-6200 MHz band pass filter.
- On wide spans the peak frequency is only known to about one sweep point (0.7 MHz on 5.8 GHz, ~11 MHz on a 1-6 GHz custom range): a channel name can be a neighbour.
- The manual (doc/) and its screenshots still describe 0.27.
