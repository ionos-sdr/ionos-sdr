/* SPDX-License-Identifier: MIT
 *
 * nfm_play.h - MP3 files on LittleFS -> 8 kHz 14-bit audio for the FG23 NBFM TX
 *   Copyright (c) 2026 Zoltan Doczi HA7DCD
 *
 * Files live in /nfm on the LittleFS partition (~11.9 MB: ~12 min at
 * 128 kbps, ~49 min at 32 kbps). They arrive over WiFi:
 *
 *   browser:  http://<ip>:8081/          (list, upload, delete)
 *   curl:     curl -F file=@adas.mp3 http://<ip>:8081/upload
 *   serial:   tools/nfm_upload.py <port> adas.mp3   (console NFMRX, no WiFi needed)
 *
 * Playing: the main loop reads the file into an MP3 ring, a decoder task
 * (minimp3 + nfm_dsp, stack in PSRAM) fills a 2 s ring with the link bytes
 * of the 'N2' format, and main.cpp's fm_tick drains that at exactly
 * 16000 B/s into the cmdlink. Nothing here touches the radio.
 */
#ifndef NFM_PLAY_H
#define NFM_PLAY_H
#include <stdint.h>
#include <stdbool.h>

#define NFM_HTTP_PORT  8081
#define NFM_MAX_FILES  16
#define NFM_BYTES_PER_S 16000u      /* 8000 samples/s x 2 link bytes */
#define NFM_MAX_JOBS   8

typedef enum { NFMP_IDLE = 0, NFMP_RUN, NFMP_DONE, NFMP_ERR } nfmp_state_t;

#ifdef __cplusplus
extern "C" {
#endif
void         nfm_play_init(void);                 /* LittleFS /nfm, list; web server once WiFi is up */
void         nfm_play_tick(uint32_t now_ms);       /* starts the web server when WiFi comes up */
int          nfm_file_count(void);
const char  *nfm_file_name(int i);                 /* 0-based; NULL if none */
uint32_t     nfm_file_size(int i);
uint32_t     nfm_file_secs(int i);                 /* estimate from the first frame's bit rate */
uint32_t     nfm_fs_free_k(void);
bool         nfm_play_start(int i, bool repeat);   /* decoder starts filling the ring */
void         nfm_play_stop(void);                  /* ring emptied, decoder ends */
/* A transmission as a sequence (parrot: beep, the recording, an ID).
 * Tones and PCM go straight to the link: amplitude 8191 = the full Nd
 * deviation; PCM = 8 kHz 14-bit samples ready for 'N2' (kept by the caller
 * until the TX ends). MP3 files run through the audio chain. */
void         nfm_seq_clear(void);
bool         nfm_seq_file(int i);
bool         nfm_seq_pcm(const int16_t *p, int32_t n);
bool         nfm_seq_tone(int32_t hz, int32_t ms, int32_t amp);
bool         nfm_seq_silence(int32_t ms);
bool         nfm_seq_morse(const char *text, int32_t wpm, int32_t hz);
bool         nfm_seq_start(bool repeat);
nfmp_state_t nfm_play_state(void);                 /* DONE = file over, ring may still hold audio */
uint32_t     nfm_play_avail(void);                 /* bytes ready */
uint32_t     nfm_play_read(uint8_t *dst, uint32_t max);
const char  *nfm_play_err(void);
/* more pages on the :8081 server: called with the WebServer* once it starts */
void         nfm_web_hook(void (*reg)(void *server));
void         nfm_play_cpu(uint32_t *dec_us, uint32_t *dsp_us);   /* decoder task CPU time so far */
/* serial upload over the console UART (main.cpp feeds the bytes while active) */
bool         nfm_rx_begin(const char *args);       /* "<size> <name.mp3>" */
bool         nfm_rx_active(void);
void         nfm_rx_byte(uint8_t c);
#ifdef __cplusplus
}
#endif
#endif
