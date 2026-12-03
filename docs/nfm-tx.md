# Standalone NBFM transmitter (MP3 from flash) and radio modes

Firmware: `firmware-esp32/streaming` ([env:ionos_mini]), 2026-12-03.

## Radio mode (menu 3 RADIO MODE)

| Mode | What runs | FG23 lines (via the console path) |
|---|---|---|
| I/Q SDR | FG23 streams I/Q; waterfall, APRS/CW demodulators, rtl_tcp, SpyServer | `AMS`, `A0`, then the menu decimation |
| ADS-B chip | FG23 Mode S monitor on 1090 MHz, aircraft table + tar1090 JSON on :8080 | `AC4000`, `AD1`, `A1` (3 s), `AM<thr>`, `AGA`, `AX1` |
| AIS chip | FG23 decodes AIS channel A, NMEA on TCP 10110 | `AC0`, `AD0`, `A1` |
| AIS I/Q | dual-channel AIS on the ESP from the I/Q stream | `AC0`, `AD0`, `AISIQ2` |

Every switch first sends `AMS` + `A0` (FG23 back to I/Q), then the lines of
the new mode with the gaps the field scripts used (`pb_am.py`). The mode is
stored in NVS and re-applied 10 s after boot (I/Q needs nothing). Changing
the ADS-B threshold in ADS-B mode only sends `AM<thr>`. Menu changes are
debounced by 1.2 s, so stepping through the list with < > sends one switch.

Console: `RXMODE <0|1|2|3> [thr]`.

## NFM TX from MP3 (menu 4 NFM TX)

Signal chain on the ESP32 (`nfm_play.cpp`, `nfm_dsp.c`):

```
LittleFS /nfm/*.mp3 -> minimp3 -> mono -> windowed-sinc resampler to 8 kHz
(flat to 3.2 kHz, >= 70 dB down from 4.8 kHz) -> 255-tap FIR 300-3000 Hz with
the FG23 4x linear interpolation (sinc^2) pre-compensated -> 750 us
pre-emphasis (unity at 1 kHz) -> +6 dB drive -> peak limiter 0.9
-> 14-bit pairs ('N2', 230400 Bd) -> FG23 NCO FM
```

This is the C twin of `tools/pmr_tx.py`; the PC test (`nfm_dsp_test.c` +
minimp3) gives 300-3000 Hz within +-0.2 dB after the FG23 interpolation and
de-emphasis, -36 dB at 200 Hz (CTCSS stays free), and no alias above the
14-bit floor for 4.5-15 kHz input tones.

The decoder task fills a 2 s ring; `fm_tick` sends it at exactly 16000 B/s
(100 ms ahead) and pads with silence if the decoder ever lags (counted as
underrun in the 10 s log line), so the carrier never drops in the middle.

Menu items: File # (alphabetical order), Name, Length, PMR ch (1-16), MHz,
Power dBm (-40 = FG23 minimum ... +20), CTCSS (38 standard tones), Repeat
(2 s gap, carrier stays), Start TX, Stop TX, Status, Files, Web.

Defaults: PMR ch 1, **-40 dBm**, no CTCSS, play once. Nothing transmits at
boot; only Start TX / `NFMPLAY` keys the carrier. After the transmission
the radio mode is restored.

Console:

```
NFMLS                                   list files
NFMPLAY <file#> <ch 1..16 | kHz> <dBm> <ctcss 0.1 Hz> <repeat 0|1>
NFMSTOP
```

e.g. `NFMPLAY 1 1 -40 885 0` = file 1 on 446.00625 MHz, -40 dBm, CTCSS 88.5 Hz.

While a local transmission runs, a PC client on TCP 7355 (`pmr_tx.py`) is
refused; when the PC transmits, NFMPLAY reports "busy".

## Files

Flash: ~11.9 MB LittleFS (shared with the telemetry log), at most 16 files.

| MP3 bit rate | Fits |
|---|---|
| 32 kbps mono (enough for speech) | ~49 min |
| 64 kbps | ~25 min |
| 128 kbps | ~12 min |

Upload over WiFi: open `http://<ip>:8081/` (list, upload, delete) or

```
curl -F file=@talk.mp3 http://<ip>:8081/upload
```

Uploads and deletes are refused while transmitting. Names are reduced to
`A-Z a-z 0-9 . - _` (space -> `_`) and must end in `.mp3`.

## Notes

- BRD4265B is matched for 868-915 MHz: at 446 MHz the 2nd harmonic (892 MHz)
  falls into its pass band. Above a few dBm use a low-pass filter.
- minimp3 (CC0) is vendored as `src/minimp3.h` (github.com/lieff/minimp3 @ 48e3a08).
