CYD FM RADIO V64 - Si4703 stereo / RDS diagnostics
Base: V63; display, touch calibration, WiFi, FFT and EEPROM format unchanged.
- Automatic stereo: clear MONO bit; default BLNDADJ=2, blend range 19-37 dBuV.
  Previously default 31-49 dBuV. ST is still the actual tuner status, not forced.
- UART T cycles thresholds 19 -> 25 -> 31 -> 37 -> 19 dBuV (not saved).
- UART e reports actual ST, forced mono, blend register, RSSI, and RDS counters.
  Diagnostics no longer read/consume RDS groups outside radioPoll.
- RDS polling is serviced before and after FM display updates. Pending decoder
  reset is safely completed/cancelled before tuning/seeking or tuner recovery.
- RDS standard PS 0A/0B and RadioText 2A/2B unchanged. A weak RF signal or
  absent 19 kHz pilot can still prevent stereo and RDS; test with an antenna.
- UART q isolates display refresh/touch activity; compare with UART e.
- Static source checks only; no PlatformIO or physical receiver available here.

CYD FM RADIO V63 (from verified display/touch V62)

- Same LovyanGFX panel configuration and EEPROM calibration marker as V62.
- FM screen: NET button opens internet radio. SETTINGS -> INTERNET RADIO also works.
- WiFi SETUP: asynchronous scan, strongest first (up to 24 distinct visible SSIDs),
  UP/DOWN, SCAN, BACK, MANUAL SSID. Header: WiFi - 2.4 GHz ONLY.
- Select a network, enter password using SHIFT/SYM/SPACE/DEL and SHOW/HIDE,
  then SAVE+CONNECT. Open networks accept an empty password.
- STATION URL: enter a direct http:// MP3 stream, SAVE URL, then PLAY.
- Password and SSID stored in NVS Preferences on SAVE+CONNECT, URL on SAVE URL.
  They are not encrypted by this firmware. No password printed to UART.
- Internet radio uses MAX98357A: GPIO16 BCLK, GPIO17 LRC, GPIO22 DIN,
  5V VIN (check module ratings), GND. Do not use GPIO22 USB sense concurrently.
- Internet playback still HTTP MP3 only, no HTTPS/AAC/HLS. No default station
  URL has been selected, so user must enter their own stream.
- UART R restarts Si4703 RDS decoder; e prints registers and counters; E toggles
  standard/verbose. Full sequential 32-byte reads every 20 ms during idle FM.
  If no group is ready for 12 seconds, restart RDS once per tuning session.
  PS 0A/0B and RadioText 2A/2B decoder remains standard IEC-compatible.
- RDS is not verified on hardware. If ready and sync remain zero with a strong
  known RDS broadcast, investigate antenna/signal and Si4703 hardware.
- No compile/toolchain available here. Source only.

Build: pio run -e cyd -t upload --upload-port COM25
Monitor: pio device monitor -p COM25 -b 115200

CYD FM RADIO V62.0 – LovyanGFX orientation test
Base: actual CYD_FM_V61.zip. FM SI4703, RDS, station list, touch calibration,
RF sweep and audio FFT are retained. No ATS machine code was copied.

V62 TEST ONLY
LovyanGFX remains the default (cyd). Native 320x240, logical rotation 0,
offset_rotation=6, expected MADCTL 0x48 as in V59. Logical rotation 2
uses MADCTL 0x88. Keep USB at left. Touch needs fresh 5-point calibration
once; saved station list, volume and frequency are preserved when EEPROM
is valid. RDS and internet radio implementation unchanged from V61.
UART l displays LCD test; b returns to radio; c starts touch calibration.
Internet radio: SETTINGS -> INTERNET RADIO or UART !net (LF/CRLF).
Hardware orientation and compilation not verified in this environment.

BUILD / UPLOAD (PlatformIO, Windows, COM25; change port if necessary)
  pio run -e cyd
  pio run -e cyd -t upload --upload-port COM25
  pio device monitor -p COM25 -b 115200
Fallback (V59 TFT_eSPI display, same internet features):
  pio run -e cyd_tft -t upload --upload-port COM25
Both use 3 MB huge_app partition (no OTA), on 4 MB or larger ESP32.
Changing partition table may require touch recalibration and backup of saved
FM stations. No flash erase command is included. Do not use an ESP32-S3 build.

RAM FIX V61
FFT remains 4096 samples. Allocate FFT/RF history and DMA buffers only while
analyzer is active; release on exit. DMA buffers use internal DMA-capable RAM.
On failed allocation or ADC startup, return to FM safely. Release RDS sprite
before internet mode and recreate it on FM return. Serial RAM diagnostics
report free heap and largest block. V60 EEPROM format preserved.
The 23,144-byte static DRAM overflow is addressed by moving approximately
93 KB of buffers out of BSS (LovyanGFX mode); runtime heap must be tested.

DISPLAY
Default LovyanGFX 1.2.7 + DMA, two small RGB565 buffers, single LCD window
for the audio waterfall. Default SPI 10 MHz; slider or UART < > adjusts up
to 40 MHz (above published ILI9341 timing is experimental). The LGFX clock
readout is a requested value, not measured. Verify UART l (LCD corners and
USB-left orientation), touch calibration c and waterfall colours; C toggles
red/blue correction. If orientation/colors do not match, use cyd_tft.
The LGFX scanline API may not work on the CYD; automatic validation falls back
to unsynchronized drawing. Actual speedup and flicker are not measured.

INTERNET RADIO
Separate I2S audio output, as in ATS documentation (not through the SI4703).
MAX98357A wiring: BCLK GPIO16, LRC GPIO17, DIN GPIO22, common GND, VIN 5 V
(check module ratings); connect speaker between the module's SPK+ and SPK-.
GPIO22 must NOT be connected to external USB sensing while used for I2S.
If enabled in V59, physically disconnect sense wiring, then UART U disables it.
FM remains on its original analog audio output. Internet uses MAX98357A only.
Confirm GPIO16/17/22 are actually exposed/free on your board before wiring.
Do not connect two amplifier outputs together.

In Serial at 115200, LF or CRLF, send individual lines (without quotation marks):
  !wifi YOUR_SSID|YOUR_PASSWORD
  !url http://YOUR_DIRECT_MP3_STREAM
  !play
Touch menu: SETTINGS -> INTERNET RADIO -> PLAY / STOP / FM / VOL +/-.
Additional commands: !net, !stop, !fm, !status. The existing single-character
FM commands are retained. Internet mode pauses FM and disables WiFi on exit;
ADC FFT and RF sweep remain available in FM mode, not internet mode.
MP3 direct HTTP (no HTTPS/AAC/HLS/playlist/directory yet). Use your own valid
stream URL; credentials and URL are in RAM and must be entered after restart.
No real stream or board test was performed. The source uses ESP8266Audio
1.9.7 legacy I2S and Arduino ESP32 2.x (PlatformIO espressif32 6.12.0).
The task isolates potentially blocking network reads from UI; STOP can take
until an outstanding HTTP read returns. Monitor !status for free heap.

REFERENCE / LIMITATIONS
ATS Extended Edition 1.13: https://github.com/eldontyrellcorp/ats-mini-extended-edition
Upstream display changelog: https://esp32-si4732.github.io/ats-mini/changelog.html
The ATS binary download failed in this environment: no disassembly performed.
Adapted from published architecture and open-library APIs, not decompiled code.
No PlatformIO compiler/toolchain or library downloads available locally.
Source-only experimental build, not a tested BIN. Test compilation first.
