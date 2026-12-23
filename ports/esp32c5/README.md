# LTE cell scanner for the ESP32-C5

This folder adds the cell scanner of NoModem to the ESP32-C5. The board finds LTE cells and reads the data that they
broadcast (MIB and SIB1). It receives only.

> **This port is not part of the NoModem project.** NoModem supports only the ESP32-S3. Do not send questions about the
> ESP32-C5 to the NoModem project.

The scanner is a set of text commands in the [ESP-SDR](https://github.com/ESPARGOS/esp-sdr) firmware. The commands of
ESP-SDR stay available.

## What it does

1. It measures the spectrum of a band and finds the LTE carriers in it.
2. It finds the cells of these carriers (PSS and SSS).
3. It reads the MIB of each cell: bandwidth, antenna ports, frame number.
4. It reads the SIB1 of each cell: network (PLMN), tracking area, cell identity, band.

## Tests

All tests of the scanner used one ESP32-C5 board (chip revision v1.2) with an external antenna.

| Item | Result |
| --- | --- |
| FDD cells with a bandwidth of 15 MHz and 20 MHz | MIB and SIB1 correct |
| FDD cells with a smaller bandwidth | Not tested |
| TDD cells | Found. MIB and SIB1 are not available |
| Cells with one antenna port | MIB only (not tested) |
| Chip revision v1.0 | Not tested |

"Correct" means that the CRC was good. An ESP32-S3 with the scanner of NoModem read the same data from the cells that
both boards could read.

## Build

These items are necessary: `git`, Python 3, and the ESP-IDF commit that ESP-SDR uses.

1. Install ESP-IDF:

   ```sh
   git clone https://github.com/espressif/esp-idf.git
   cd esp-idf
   git checkout 25fe69f946311abdaf9ad56591f25fedbc20ac98
   git submodule update --init --recursive
   ./install.sh esp32c5
   . ./export.sh
   cd ..
   ```

2. Get this branch and build the firmware:

   ```sh
   git clone -b c5 https://github.com/14sea/NoModem.git
   cd NoModem/ports/esp32c5
   ./build.sh
   ```

The script gets ESP-SDR (commit `3ab3b65`), adds the scanner, and builds the firmware in the folder `build`.

## Flash

**CAUTION: This procedure replaces the firmware on the board.**

1. Connect the USB port of the ESP32-C5 to the computer.
2. In the same terminal, start the flash command that `build.sh` shows at the end. Replace `PORT` with the serial port
   of the board.

## Use

1. Open the serial port in a terminal program. Set the line end to LF. For example:

   ```sh
   python3 -m serial.tools.miniterm --eol LF /dev/ttyACM0
   ```

2. Send `CSELF 4 2`. This test does not use the radio. After approximately 15 seconds, the last line must start with
   `CSELF 4 0 0`.
3. Send `GAIN MANUAL 62`. If the signals are too strong, use a smaller number.
4. Send `CBAND 2110 2170`. The two numbers are the start and the end of the band in MHz. The scan takes approximately 15
   seconds. To stop it, send one character.

The board sends many lines. These lines are the results:

| Line | Data |
| --- | --- |
| `CELL` | search, carrier (kHz), PCI, clear detections, weak detections, SSS quality (0 to 1), frequency error (Hz) |
| `CMIB` | carrier (kHz), PCI, bandwidth (resource blocks), antenna ports, PHICH (2 fields), frame number, quality (%), tries, time (ms) |
| `CSIB1` | carrier (kHz), PCI, tracking area, cell identity, barred (0 or 1), band, networks, SIB1 (hex), tries, time (ms) |
| `CIMAGE` | carrier (kHz), PCI, second carrier (kHz): the cell is possibly only an image of the cell on the second carrier |
| `CBAND END` | searches, cells, images, time (ms) |

An example (not a real cell):

```
CELL 0 2115000 37 9 3 0.812 7350
CMIB 2115000 37 50 2 2 0 516 98 1 415
CSIB1 2115000 37 4321 26113 0 1 001-01 <SIB1 in hex> 1 655
CBAND END 5 1 0 16500
```

[`src/nomodem.h`](src/nomodem.h) describes all commands and all lines.

| Command | Function |
| --- | --- |
| `CBAND <start> <stop>` | Find the cells of a band and read them |
| `CINFO <rounds> <shifts>` | Read the cells at the current frequency (`FREQ` and `FOFS`) |
| `CSWEEP <start> <stop>` | Find the carriers in the spectrum only |
| `CSCAN ...` | Search at the current frequency, with all details |
| `CSELF <cells> <noise>` | Test the search with calculated signals |
| `CSMEM` | Show the free memory |
| `FOFS <khz>` | Move the receive frequency by -500 kHz to 500 kHz |

If the board finds carriers but no cells, its crystal can have a large error. Send `CBAND <start> <stop> 4 11`. This
search is slower, but it accepts a larger error.

## Privacy

**CAUTION: Do not publish the output of the scanner. The cell identities show where the board is.**

## Receive only

- The scanner does not call a transmit function. We examined the call graph of the firmware image.
- A second ESP32-C5 monitored the scanner during scans and found no transmission. It recorded short samples, not all of
  the time.
- The firmware contains the Wi-Fi and PHY libraries of ESP-IDF, and these libraries contain transmit functions.
- After each reset, the calibration in the PHY library sends short tones. We measured them between 5485 MHz and
  5555 MHz. This calibration is part of ESP-IDF, not of the scanner.

Make sure that your local rules let you receive LTE broadcast signals.

## Differences from the scanner for the ESP32-S3

- The ESP32-C5 has no floating-point unit. The FFT and the PSS search use integers.
- The board does not try each point of the 100 kHz raster. It finds the carriers in the spectrum first.
- The capture rate is 8, 10 or 20 MS/s.
- One subframe at 20 MS/s has 20000 samples, but the capture memory of ESP-SDR contains 16384. The capture continues in
  a second SRAM bank.
- The clock of the board gives the start time of each subframe. The MIB and SIB1 are captured at the correct time.

## Correction of the manual gain

`esp-sdr.patch` also corrects an error of ESP-SDR on the ESP32-C5. ESP-SDR sets the manual gain again after each change
of the frequency. Sometimes the receiver then uses a different gain, usually a higher gain, until ESP-SDR sets the gain
again. `GAIN?` and the gain field of the samples do not show this error.

With the correction, ESP-SDR writes the gain number two more times: first a different number, then the correct number.

We compared the two methods on our board, near 2.1 GHz. After each setting, we read the gain back from the receiver:

| Gain number | Without the correction | With the correction |
| --- | --- | --- |
| 62 | 14 errors in 210000 settings | 0 errors in 210000 settings |
| 48 | 156 errors in 50000 settings | 0 errors in 50000 settings |
| 40, 32 and 24 | 5 errors in 149000 settings | 0 errors in 151000 settings |

During an error, the level of the samples was approximately 6 dB to 38 dB too high. The errors occur in groups, thus a
different test can give different numbers. An earlier test used four boards (chip revisions v1.0 and v1.2, 2.4 GHz and
5 GHz). It gave 476 errors in approximately 300000 settings without the correction, and 0 errors with it.

## Limits

- On our board, the 2.4 GHz receiver operates from approximately 2080 MHz to 2690 MHz. This range contains the LTE bands
  1, 4, 7, 38, 40, 41 and 66. Below this range, the receiver does not operate correctly.
- One scan can miss a cell, usually a weak cell. Do the scan again to find more cells.
- `CBAND` accepts a band of 140 MHz or less.
- In this firmware, the `SPEC` command of ESP-SDR accepts 1024 bins or less.

## Files

| File | Contents |
| --- | --- |
| `build.sh` | Gets ESP-SDR, copies the files, applies the patches, builds the firmware |
| `esp-sdr.patch` | Changes to ESP-SDR for the scanner (27 lines), and the correction of the manual gain (14 lines and a test) |
| `nomodem.patch` | Changes to the files of NoModem that the port uses (December 2026) |
| `src/` | New files for the ESP32-C5 |

`build.sh` copies the other files of NoModem and srsRAN from this repository without changes.

## License

- `src/c5_capture.h` and `esp-sdr.patch`: GPL-3.0-or-later, as ESP-SDR.
- All other files: AGPL-3.0-or-later, as NoModem.
- The firmware is a combination of these parts. If you distribute it, obey the two licenses and supply the source code.

During the capture into the second SRAM bank, the stack is in the LP SRAM. This is an idea of hpux735
([ESP-SDR pull request 24](https://github.com/ESPARGOS/esp-sdr/pull/24)).
