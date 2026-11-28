# CYD FM RADIO V64 – instrukcja PL

[Pełna dokumentacja PDF](CYD_FM_V64_Dokumentacja_PL.pdf)

Sprzęt: klasyczny CYD ESP32-2432S028R, Si4703, MAX98357A, głośnik 4–8 Ω. Ekran poziomo, USB po lewej.

Si4703: GPIO19 SDA, 18 SCL, 23 RST; 3,3 V/GND. MAX98357A: 16 BCLK, 17 LRC, 22 DIN; 5 V/GND; głośnik wyłącznie między SPK+ i SPK−. FFT: GPIO35; opcjonalny pomiar baterii: GPIO34 z istniejącym dzielnikiem 1:1. Szczegóły i konflikty z microSD, RGB i USB sense w PDF.

Kompilacja: `pio run -e cyd`. Wgranie: `pio run -e cyd -t upload --upload-port COM25`. Monitor: `pio device monitor -p COM25 -b 115200`.

Radio internetowe: NET → konfiguracja Wi-Fi 2,4 GHz → bezpośredni HTTP MP3 → PLAY. Dane zapisane przez ekran w NVS bez szyfrowania. V64 nie obsługuje HTTPS/AAC/HLS.

Status: użytkownik potwierdził pracę FM i FFT (~29 FPS); RDS/stereo nadal bez detekcji, NET bez potwierdzenia. Kod źródłowy bez zmian; kompilacja CI oczekuje na uruchomienie. Proponowana licencja GPL-3.0-only wymaga zatwierdzenia przed publikacją.
