# CYD FM Radio V64

Experimental ESP32 radio receiver with FM (Si4703), RDS diagnostics, audio FFT/waterfall, RF sweep and Wi-Fi internet MP3 playback. Target: classic ESP32-2432S028R CYD with ILI9341 and XPT2046, landscape, USB on the left.

**Status:** FM and FFT were exercised on the user's board (~29 FPS). Stereo and RDS were not detected in the recorded test. Internet audio and builds have not been independently verified here. No firmware binary is supplied.

[Polish illustrated PDF manual](docs/CYD_FM_V64_Dokumentacja_PL.pdf) · [Polska instrukcja](docs/README_PL.md) · [Original version notes](README.txt)

## Wiring

| Device | Signal | ESP32 GPIO / supply |
|---|---|---|
| Si4703 | SDA / SCL / RST | 19 / 18 / 23 |
| Si4703 | VCC / GND | 3.3 V / GND |
| MAX98357A | BCLK / LRC / DIN | 16 / 17 / 22 |
| MAX98357A | VIN / GND | 5 V / GND |
| MAX98357A | SPK+ / SPK− | 4–8 Ω speaker, not ground |
| ILI9341 | SCK / MOSI / MISO / CS / DC / BL | 14 / 13 / 12 / 15 / 2 / 21 |
| XPT2046 | SCK / MOSI / MISO / CS | 25 / 32 / 39 / 33 |
| Analog FFT | ADC1 channel 7 | 35 |
| Optional battery divider | ADC, 1:1 divider assumed | 34 |
| Optional USB sense | digital input (conflicts with I²S) | 22 |
| microSD | CS held HIGH | 5 |

**Hardware conflicts:** Remove the microSD card (18/19/23 are reassigned). GPIO16/17 also drive RGB LEDs on common CYD boards; check access and electrical loading. Disable USB sense and disconnect its wiring before using GPIO22 for I²S. GPIO34 is an LDR input on standard boards; disable battery sensing with `B` if applicable. GPIO26 is the onboard amplifier input but is not used for playback by V64. Do not connect amplifier outputs together or to ADC. FM analog output is separate from internet I²S audio. Confirm board revision, voltage and antenna arrangement before wiring.

## Build

Install PlatformIO Core, then:

```sh
pio run -e cyd
pio run -e cyd -t upload --upload-port COM25
pio device monitor -p COM25 -b 115200
```

Change COM25 to your device port. Alternate display backend: `pio run -e cyd_tft`. Both use Arduino ESP32, 3 MB huge_app partition, classic ESP32 with >=4 MB flash. Calibrate touch (`c`) as needed. GitHub Actions workflow is included but has not yet run.

## Internet radio

From idle FM, open NET. Select a 2.4 GHz Wi-Fi network, save and connect, enter a direct HTTP MP3 stream URL and press PLAY. HTTPS, AAC and HLS are not supported. The MAX98357A output is mono. UI-saved credentials are stored in unencrypted NVS; do not share personal credentials or dumps. UART configuration is RAM-only and examples are placeholders.

```text
!net
!wifi YOUR_SSID|YOUR_PASSWORD
!url http://HOST/STREAM.mp3
!play
!status
!stop
!fm
```

FM controls: `e` diagnostics, `E` RDS mode, `R` restart RDS, `T` stereo blend, `q` RF quiet, `f` audio FFT, `s` RF sweep, `b` return to FM, `?` complete help. No confirmed stereo/RDS fix yet; test on a known strong FM station outdoors on battery.

## Dependencies and license

Proposed project license: **GPL-3.0-only** (see LICENSE), selected because ESP8266Audio is GPL-3.0. Before making the repository public, confirm that you have the right to license all project code and approve this license. Dependency licenses remain applicable. No third-party firmware binary or library code is bundled. The original V64 source is unchanged.

See [references and dependencies](docs/REFERENCES.md) for upstream links and [publication checklist](docs/PUBLISH.md) for steps to release on GitHub.
