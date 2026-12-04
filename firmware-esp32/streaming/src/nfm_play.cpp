/* SPDX-License-Identifier: MIT
 *
 * nfm_play.cpp - see nfm_play.h
 *   Copyright (c) 2026 Zoltan Doczi HA7DCD
 *
 * Memory: internal DRAM is nearly full (ADS-B, AIS, WiFi), so everything
 * big lives in PSRAM - the rings, the decoder workspace and even the
 * decoder task's stack (minimp3 keeps ~16 KB of scratch there). A task with
 * an external stack must never touch the flash, so the decoder only sees
 * an MP3 byte ring; the file reads happen in nfm_play_tick() on the main
 * loop (internal stack), 4 KB at a time.
 */
#include "nfm_play.h"
#include "nfm_dsp.h"
#include "minimp3.h"            /* CC0, github.com/lieff/minimp3; implementation in nfm_mp3.c */

#include <Arduino.h>
#include <LittleFS.h>
#include <WiFi.h>
#include <WebServer.h>
#include <esp_heap_caps.h>
#include <esp_rom_crc.h>
#include <esp_timer.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/idf_additions.h"
#include <string.h>

#ifndef NFM_OUT
#define NFM_OUT Serial0
#endif

#define NFM_DIR      "/nfm"
#define RING_BYTES   32768u       /* link bytes: 2.05 s */
#define MP3R_BYTES   32768u       /* MP3 bytes: 2 s at 128 kbps */
#define LIN_BYTES    8192u        /* decoder's linear window (>= 2 max frames) */
#define GAP_S        2u           /* silence between repeats (carrier stays) */

/* ===================== file list ===================================== */
typedef struct { char name[44]; uint32_t size, secs; } nfm_file_t;
static nfm_file_t   s_files[NFM_MAX_FILES];
static int          s_nfiles = 0;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static bool         s_fs_ok = false;

/* length from the first Layer III frame's bit rate (after an optional ID3v2 tag) */
static uint32_t mp3_secs(File &f, uint32_t size)
{
  uint8_t *b = (uint8_t *)heap_caps_malloc(4096, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!b) return 0;
  uint32_t secs = 0, ofs = 0;
  int n = f.read(b, 4096);
  if (n >= 10 && b[0] == 'I' && b[1] == 'D' && b[2] == '3') {
    ofs = ((uint32_t)(b[6] & 0x7F) << 21 | (uint32_t)(b[7] & 0x7F) << 14 | (uint32_t)(b[8] & 0x7F) << 7 | (b[9] & 0x7F)) + 10u;
    if (b[5] & 0x10) ofs += 10u;
    if (ofs < size) { f.seek(ofs); n = f.read(b, 4096); } else n = 0;
  }
  static const uint16_t BR1[16] = { 0, 32, 40, 48, 56, 64, 80, 96, 112, 128, 160, 192, 224, 256, 320, 0 };
  static const uint16_t BR2[16] = { 0, 8, 16, 24, 32, 40, 48, 56, 64, 80, 96, 112, 128, 144, 160, 0 };
  for (int i = 0; i + 3 < n; i++) {
    if (b[i] != 0xFF || (b[i + 1] & 0xE0) != 0xE0) continue;
    int ver = (b[i + 1] >> 3) & 3, layer = (b[i + 1] >> 1) & 3, bri = b[i + 2] >> 4;
    if (ver == 1 || layer != 1 || bri == 0 || bri == 15 || ((b[i + 2] >> 2) & 3) == 3) continue;
    uint32_t kbps = (ver == 3) ? BR1[bri] : BR2[bri];
    secs = (size - ofs - i) * 8u / (kbps * 1000u);
    break;
  }
  free(b);
  return secs;
}

static void list_refresh(void)
{
  static nfm_file_t tmp[NFM_MAX_FILES];      /* main loop only */
  int n = 0;
  File d = LittleFS.open(NFM_DIR);
  if (d && d.isDirectory()) {
    for (File f = d.openNextFile(); f && n < NFM_MAX_FILES; f = d.openNextFile()) {
      const char *nm = f.name();
      const char *base = strrchr(nm, '/'); base = base ? base + 1 : nm;
      size_t l = strlen(base);
      if (!f.isDirectory() && l > 4 && l < sizeof tmp[0].name && !strcasecmp(base + l - 4, ".mp3")) {
        strcpy(tmp[n].name, base);
        tmp[n].size = (uint32_t)f.size();
        tmp[n].secs = mp3_secs(f, tmp[n].size);
        n++;
      }
      f.close();
    }
  }
  /* alphabetical: a file keeps its menu number when another one is added after it */
  for (int i = 1; i < n; i++)
    for (int j = i; j > 0 && strcasecmp(tmp[j - 1].name, tmp[j].name) > 0; j--) { nfm_file_t t = tmp[j]; tmp[j] = tmp[j - 1]; tmp[j - 1] = t; }
  portENTER_CRITICAL(&s_mux);
  memcpy(s_files, tmp, sizeof(nfm_file_t) * n); s_nfiles = n;
  portEXIT_CRITICAL(&s_mux);
}

int         nfm_file_count(void) { return s_nfiles; }
const char *nfm_file_name(int i) { return (i >= 0 && i < s_nfiles) ? s_files[i].name : NULL; }
uint32_t    nfm_file_size(int i) { return (i >= 0 && i < s_nfiles) ? s_files[i].size : 0; }
uint32_t    nfm_file_secs(int i) { return (i >= 0 && i < s_nfiles) ? s_files[i].secs : 0; }
uint32_t    nfm_fs_free_k(void)  { return s_fs_ok ? (uint32_t)((LittleFS.totalBytes() - LittleFS.usedBytes()) / 1024u) : 0; }

/* ===================== rings ========================================= */
static uint8_t          *s_ring = NULL;                /* link bytes, decoder -> fm_tick */
static volatile uint32_t s_wr = 0, s_rd = 0;
static uint8_t          *s_mp3 = NULL;                 /* MP3 bytes, file (loop) -> decoder */
static volatile uint32_t s_mw = 0, s_mr = 0;
static volatile bool     s_feof = false, s_rewind = false;
static File              s_file;

uint32_t nfm_play_avail(void) { return s_wr - s_rd; }
uint32_t nfm_play_read(uint8_t *dst, uint32_t max)
{
  uint32_t n = s_wr - s_rd;
  __sync_synchronize();
  if (n > max) n = max;
  for (uint32_t i = 0; i < n; i++) dst[i] = s_ring[(s_rd + i) % RING_BYTES];
  __sync_synchronize();
  s_rd += n;
  return n;
}

/* ===================== decoder task (PSRAM stack, no flash access) ==== */
static TaskHandle_t          s_task = NULL;
static volatile nfmp_state_t s_state = NFMP_IDLE;
static volatile bool         s_stop = false, s_repeat = false;
static char                  s_err[48] = "";
/* A transmission is a sequence of jobs (parrot: beep + recording + ID). */
typedef enum { J_FILE, J_PCM, J_TONE, J_SIL, J_MORSE } job_kind_t;
typedef struct { job_kind_t k; int32_t a, b, c; const int16_t *pcm; char txt[24]; } nfm_job_t;
static nfm_job_t      s_jobs[NFM_MAX_JOBS];
static int            s_njobs = 0;
static volatile int   s_open_req = -1;                /* file index the loop task must open */
static volatile bool  s_open_ok = false;
typedef struct {
  mp3dec_t  dec;
  uint8_t   lin[LIN_BYTES];
  int16_t   pcm[MINIMP3_MAX_SAMPLES_PER_FRAME], mono[1152], out[1152];
} play_ws_t;
static play_ws_t *s_ws = NULL;
static nfm_dsp_t *s_dsp = NULL;       /* hot filter state: internal RAM while playing (PSRAM if none) */
static volatile uint32_t s_us_dec = 0, s_us_dsp = 0;  /* CPU time, for NFMDRY */
void nfm_play_cpu(uint32_t *dec_us, uint32_t *dsp_us) { *dec_us = s_us_dec; *dsp_us = s_us_dsp; }

const char  *nfm_play_err(void)   { return s_err; }
nfmp_state_t nfm_play_state(void) { return s_state; }

/* link bytes into the ring; waits (politely) for room; false = stop requested */
static bool ring_put(const int16_t *v, int n)
{
  int i = 0;
  while (i < n) {
    uint32_t room = (RING_BYTES - (s_wr - s_rd)) / 2u;
    if (!room) { if (s_stop) return false; vTaskDelay(pdMS_TO_TICKS(20)); continue; }
    uint32_t w = s_wr;
    for (; room && i < n; room--, i++, w += 2) {
      uint8_t b[2]; nfm_enc14(v[i], b);
      s_ring[w % RING_BYTES] = b[0]; s_ring[(w + 1) % RING_BYTES] = b[1];
    }
    __sync_synchronize();                  /* data before the counter (the reader is on the other core) */
    s_wr = w;
  }
  return !s_stop;
}

/* one pass over the file; true = played to the end */
static bool play_once(void)
{
  play_ws_t *w = s_ws;
  uint32_t ilen = 0, ipos = 0, frames = 0;
  mp3dec_init(&w->dec);
  for (;;) {
    if (s_stop) return false;
    /* top up the linear window from the MP3 ring */
    if (ilen - ipos < LIN_BYTES / 2u) {
      memmove(w->lin, w->lin + ipos, ilen - ipos); ilen -= ipos; ipos = 0;
      uint32_t have = s_mw - s_mr;
      __sync_synchronize();
      uint32_t k = LIN_BYTES - ilen; if (k > have) k = have;
      for (uint32_t i = 0; i < k; i++) w->lin[ilen + i] = s_mp3[(s_mr + i) % MP3R_BYTES];
      __sync_synchronize();
      s_mr += k; ilen += k;
      if (ilen - ipos < LIN_BYTES / 2u && !s_feof) { vTaskDelay(pdMS_TO_TICKS(10)); continue; }  /* file reads lag */
    }
    if (ipos >= ilen) break;                                        /* end of file */
    mp3dec_frame_info_t fi;
    int64_t ta = esp_timer_get_time();
    int ns = mp3dec_decode_frame(&w->dec, w->lin + ipos, (int)(ilen - ipos), w->pcm, &fi);
    s_us_dec += (uint32_t)(esp_timer_get_time() - ta);
    if (!fi.frame_bytes) {                                          /* no frame in the window */
      if (s_feof && s_mw == s_mr) break;
      ipos = ilen; continue;
    }
    ipos += (uint32_t)fi.frame_bytes;
    if (!ns) continue;
    if (!s_dsp->fs_in) {
      int64_t t0 = esp_timer_get_time();
      if (nfm_dsp_init(s_dsp, (uint32_t)fi.hz, 6.0f)) { snprintf(s_err, sizeof s_err, "%d Hz not supported", fi.hz); return false; }
      NFM_OUT.printf("NFM: decoding %d Hz, %d ch, %d kbps (filter setup %lu ms)\n", fi.hz, fi.channels, fi.bitrate_kbps,
                     (unsigned long)((esp_timer_get_time() - t0) / 1000));
    } else if ((uint32_t)fi.hz != s_dsp->fs_in) continue;          /* rate change mid-file: skip */
    for (int i = 0; i < ns; i++)
      w->mono[i] = (fi.channels == 2) ? (int16_t)(((int32_t)w->pcm[2 * i] + w->pcm[2 * i + 1]) / 2) : w->pcm[i];
    ta = esp_timer_get_time();
    int k = nfm_dsp_run(s_dsp, w->mono, ns, w->out, 1152);
    s_us_dsp += (uint32_t)(esp_timer_get_time() - ta);
    if (!ring_put(w->out, k)) return false;
    if ((++frames & 7u) == 0) vTaskDelay(1);                        /* the idle task (task WDT) gets its turn */
  }
  if (!frames) { snprintf(s_err, sizeof s_err, "no MP3 frames"); return false; }
  return true;
}

/* generated audio straight into the ring (no audio chain: a tone's amplitude
 * is its deviation, 8191 = Nd) */
static bool gen_tone(int32_t hz, int32_t ms, int32_t amp)
{
  static int16_t buf[256];
  int32_t n = ms * 8, ramp = 40;                                    /* 5 ms raised-cosine edges */
  float ph = 0.0f, dph = 2.0f * 3.14159265f * (float)hz / 8000.0f;
  for (int32_t i = 0; i < n;) {
    int k = 0;
    for (; k < 256 && i < n; k++, i++) {
      float e = 1.0f;
      if (i < ramp) e = 0.5f - 0.5f * cosf(3.14159265f * i / ramp);
      else if (i > n - ramp) e = 0.5f - 0.5f * cosf(3.14159265f * (n - i) / ramp);
      buf[k] = hz ? (int16_t)(amp * e * sinf(ph)) : 0;
      ph += dph; if (ph > 6.2831853f) ph -= 6.2831853f;
    }
    if (!ring_put(buf, k)) return false;
  }
  return true;
}

static const char *morse_code(char c)
{
  static const char *const A[26] = { ".-", "-...", "-.-.", "-..", ".", "..-.", "--.", "....", "..", ".---", "-.-",
    ".-..", "--", "-.", "---", ".--.", "--.-", ".-.", "...", "-", "..-", "...-", ".--", "-..-", "-.--", "--.." };
  static const char *const D[10] = { "-----", ".----", "..---", "...--", "....-", ".....", "-....", "--...", "---..", "----." };
  if (c >= 'a' && c <= 'z') c -= 32;
  if (c >= 'A' && c <= 'Z') return A[c - 'A'];
  if (c >= '0' && c <= '9') return D[c - '0'];
  if (c == '/') return "-..-.";
  return NULL;
}

/* PARIS timing: dot = 1200 / wpm ms */
static bool gen_morse(const char *t, int32_t wpm, int32_t hz)
{
  int32_t dot = 1200 / (wpm > 4 ? wpm : 4), amp = 4000;            /* ~1.2 kHz deviation */
  for (; *t; t++) {
    if (*t == ' ') { if (!gen_tone(0, 4 * dot, 0)) return false; continue; }
    const char *m = morse_code(*t);
    if (!m) continue;
    for (; *m; m++) {
      if (!gen_tone(hz, *m == '.' ? dot : 3 * dot, amp)) return false;
      if (!gen_tone(0, dot, 0)) return false;
    }
    if (!gen_tone(0, 2 * dot, 0)) return false;                    /* 3 dots between letters */
  }
  return true;
}

static bool job_file(int idx)
{
  s_open_ok = false; s_open_req = idx;                              /* the loop task opens it */
  while (s_open_req >= 0) { if (s_stop) return false; vTaskDelay(pdMS_TO_TICKS(5)); }
  if (!s_open_ok) { snprintf(s_err, sizeof s_err, "open file #%d", idx + 1); return false; }
  nfm_dsp_free(s_dsp); memset(s_dsp, 0, sizeof *s_dsp);           /* the next file may have another rate */
  return play_once();
}

static bool job_pcm(const int16_t *p, int32_t n)
{
  for (int32_t i = 0; i < n; i += 512) {
    int k = (n - i) > 512 ? 512 : (int)(n - i);
    if (!ring_put(p + i, k)) return false;
  }
  return true;
}

static void play_task(void *)
{
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    /* internal only with room to spare: lwIP/WiFi need it (ID2 saw 2.4 kB min free during a TX) */
    s_dsp = NULL;
    if (heap_caps_get_free_size(MALLOC_CAP_INTERNAL) > 16384u + sizeof *s_dsp)
      s_dsp = (nfm_dsp_t *)heap_caps_malloc(sizeof *s_dsp, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!s_dsp) s_dsp = (nfm_dsp_t *)heap_caps_malloc(sizeof *s_dsp, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_dsp) { snprintf(s_err, sizeof s_err, "no memory"); s_state = NFMP_ERR; continue; }
    memset(s_dsp, 0, sizeof *s_dsp);
    bool ok = true;
    for (;;) {
      for (int j = 0; j < s_njobs && ok && !s_stop; j++) {
        const nfm_job_t *J = &s_jobs[j];
        switch (J->k) {
        case J_FILE:  ok = job_file(J->a); break;
        case J_PCM:   ok = job_pcm(J->pcm, J->a); break;
        case J_TONE:  ok = gen_tone(J->a, J->b, J->c); break;
        case J_SIL:   ok = gen_tone(0, J->a, 0); break;
        case J_MORSE: ok = gen_morse(J->txt, J->a, J->b); break;
        }
      }
      if (!ok || !s_repeat || s_stop) break;
      ok = gen_tone(0, GAP_S * 1000, 0);                            /* repeat: silence, carrier stays */
    }
    if (s_stop) ok = true;
    s_open_req = -2;                                                /* the loop task closes the file */
    nfm_dsp_free(s_dsp); free(s_dsp); s_dsp = NULL;
    bool stopped = s_stop;
    if (stopped) s_rd = s_wr;
    s_state = stopped ? NFMP_IDLE : ok ? NFMP_DONE : NFMP_ERR;
    NFM_OUT.printf("NFM: decoder %s %s\n", stopped ? "stopped" : ok ? "done" : "ERROR", ok ? "" : s_err);
  }
}

/* ---- sequence building (main loop) ---- */
void nfm_seq_clear(void) { if (s_state != NFMP_RUN) s_njobs = 0; }
static nfm_job_t *seq_add(job_kind_t k)
{
  if (s_state == NFMP_RUN || s_njobs >= NFM_MAX_JOBS) return NULL;
  nfm_job_t *J = &s_jobs[s_njobs++]; memset(J, 0, sizeof *J); J->k = k; return J;
}
bool nfm_seq_file(int i)                      { nfm_job_t *J = nfm_file_name(i) ? seq_add(J_FILE) : NULL; if (J) J->a = i; return J; }
bool nfm_seq_pcm(const int16_t *p, int32_t n) { nfm_job_t *J = seq_add(J_PCM); if (J) { J->pcm = p; J->a = n; } return J; }
bool nfm_seq_tone(int32_t hz, int32_t ms, int32_t amp) { nfm_job_t *J = seq_add(J_TONE); if (J) { J->a = hz; J->b = ms; J->c = amp; } return J; }
bool nfm_seq_silence(int32_t ms)              { nfm_job_t *J = seq_add(J_SIL); if (J) J->a = ms; return J; }
bool nfm_seq_morse(const char *t, int32_t wpm, int32_t hz)
{
  nfm_job_t *J = seq_add(J_MORSE);
  if (J) { snprintf(J->txt, sizeof J->txt, "%s", t); J->a = wpm; J->b = hz; }
  return J;
}

bool nfm_seq_start(bool repeat)
{
  if (!s_ring || !s_mp3 || !s_ws || s_state == NFMP_RUN || !s_njobs) { snprintf(s_err, sizeof s_err, "busy, empty or no memory"); return false; }
  if (!s_task &&
      xTaskCreatePinnedToCoreWithCaps(play_task, "nfm_play", 24576, NULL, 3, &s_task, 0, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
    snprintf(s_err, sizeof s_err, "task"); return false; }
  s_err[0] = 0; s_stop = false; s_repeat = repeat; s_feof = false; s_rewind = false; s_open_req = -1;
  s_rd = 0; s_wr = 0; s_mr = 0; s_mw = 0; s_us_dec = 0; s_us_dsp = 0;
  s_state = NFMP_RUN;
  xTaskNotifyGive(s_task);
  return true;
}

bool nfm_play_start(int i, bool repeat)
{
  if (!nfm_file_name(i)) { snprintf(s_err, sizeof s_err, "no file #%d", i + 1); return false; }
  if (s_state == NFMP_RUN) { snprintf(s_err, sizeof s_err, "busy"); return false; }
  nfm_seq_clear();
  nfm_seq_file(i);
  return nfm_seq_start(repeat);
}

void nfm_play_stop(void)
{
  if (s_state == NFMP_RUN) s_stop = true;
  else { s_rd = s_wr; s_state = NFMP_IDLE; }
}

/* main loop: file -> MP3 ring (flash reads need an internal stack) */
static void reader_tick(void)
{
  int rq = s_open_req;
  if (rq == -2) { if (s_file) s_file.close(); s_open_req = -1; return; }
  if (rq >= 0) {
    if (s_file) s_file.close();
    const char *nm = nfm_file_name(rq);
    if (nm) { char path[64]; snprintf(path, sizeof path, NFM_DIR "/%s", nm); s_file = LittleFS.open(path, "r"); }
    s_mr = 0; s_mw = 0; s_feof = false;
    s_open_ok = nm && s_file;
    __sync_synchronize();
    s_open_req = -1;
    return;
  }
  if (!s_file) return;
  if (s_state != NFMP_RUN) { s_file.close(); return; }
  for (int k = 0; k < 2 && !s_feof; k++) {                         /* <= 8 KB per loop pass */
    uint32_t room = MP3R_BYTES - (s_mw - s_mr);
    if (room < 4096u) break;
    uint32_t off = s_mw % MP3R_BYTES, n = 4096u;
    if (off + n > MP3R_BYTES) n = MP3R_BYTES - off;                 /* contiguous part only */
    int r = s_file.read(s_mp3 + off, n);
    if (r <= 0) { s_feof = true; break; }
    __sync_synchronize();
    s_mw += (uint32_t)r;
  }
}

/* ===================== serial upload (NFMRX) ========================= */
/* Host: "NFMRX <size> <name>" -> "NFMRX READY"; then chunks of up to 1024
 * bytes followed by their CRC32 (zlib, little endian); each answered with
 * "NFMRX OK <total>" or "NFMRX BAD <total>" (resend); "NFMRX DONE" at the end. */
#define RX_CHUNK 1024u
static File     s_rx_f;
static uint8_t *s_rx_buf = NULL;
static uint32_t s_rx_size = 0, s_rx_total = 0, s_rx_n = 0, s_rx_ms = 0;
static bool     s_rx_on = false;
static char     s_rx_name[44];
static bool     clean_name(const char *in, char *out, size_t n);

bool nfm_rx_active(void) { return s_rx_on; }

bool nfm_rx_begin(const char *args)
{
  unsigned long size = 0; char nm[64] = "";
  if (sscanf(args, "%lu %63s", &size, nm) != 2 || !clean_name(nm, s_rx_name, sizeof s_rx_name)) {
    NFM_OUT.println("NFMRX ERR usage: NFMRX <size> <name.mp3>"); return false; }
  if (s_state == NFMP_RUN) { NFM_OUT.println("NFMRX ERR busy: transmitting"); return false; }
  if (s_nfiles >= NFM_MAX_FILES) { NFM_OUT.println("NFMRX ERR too many files"); return false; }
  if (size == 0 || size / 1024u + 64u > nfm_fs_free_k()) { NFM_OUT.println("NFMRX ERR no room"); return false; }
  if (!s_rx_buf) s_rx_buf = (uint8_t *)heap_caps_malloc(RX_CHUNK + 4u, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  s_rx_f = LittleFS.open(NFM_DIR "/upload.tmp", "w");
  if (!s_rx_buf || !s_rx_f) { NFM_OUT.println("NFMRX ERR cannot create file"); return false; }
  s_rx_size = size; s_rx_total = 0; s_rx_n = 0; s_rx_ms = millis(); s_rx_on = true;
  NFM_OUT.println("NFMRX READY");
  return true;
}

static void rx_abort(const char *why)
{
  s_rx_f.close(); LittleFS.remove(NFM_DIR "/upload.tmp"); s_rx_on = false;
  NFM_OUT.printf("NFMRX ERR %s\n", why);
}

void nfm_rx_byte(uint8_t c)
{
  if (!s_rx_on) return;
  s_rx_ms = millis();
  uint32_t want = s_rx_size - s_rx_total; if (want > RX_CHUNK) want = RX_CHUNK;
  s_rx_buf[s_rx_n++] = c;
  if (s_rx_n < want + 4u) return;
  uint32_t crc; memcpy(&crc, s_rx_buf + want, 4);
  s_rx_n = 0;
  if (esp_rom_crc32_le(0, s_rx_buf, want) != crc) { NFM_OUT.printf("NFMRX BAD %lu\n", (unsigned long)s_rx_total); return; }
  if (s_rx_f.write(s_rx_buf, want) != want) { rx_abort("flash full"); return; }
  s_rx_total += want;
  if (s_rx_total < s_rx_size) { NFM_OUT.printf("NFMRX OK %lu\n", (unsigned long)s_rx_total); return; }
  s_rx_f.close();
  char p[64]; snprintf(p, sizeof p, NFM_DIR "/%s", s_rx_name);
  LittleFS.remove(p);
  LittleFS.rename(NFM_DIR "/upload.tmp", p);
  s_rx_on = false;
  list_refresh();
  NFM_OUT.printf("NFMRX DONE %s %lu\n", s_rx_name, (unsigned long)s_rx_total);
}

/* ===================== web: list / upload / delete =================== */
static WebServer *s_web = NULL;
static void (*s_web_hook)(void *) = NULL;
void nfm_web_hook(void (*reg)(void *server)) { s_web_hook = reg; }
static File       s_up;
static char       s_up_name[44];
static bool       s_up_ok = false;
static char       s_up_msg[64] = "";

static bool clean_name(const char *in, char *out, size_t n)
{
  const char *b = strrchr(in, '/'); if (!b) b = strrchr(in, '\\'); b = b ? b + 1 : in;
  size_t k = 0;
  for (; *b && k + 1 < n; b++) {
    char c = *b;
    if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '.' || c == '-' || c == '_') out[k++] = c;
    else if (c == ' ') out[k++] = '_';
  }
  out[k] = 0;
  return k > 4 && !strcasecmp(out + k - 4, ".mp3");
}

static void web_page(void)
{
  String h;
  h.reserve(3000);
  h += F("<!doctype html><meta charset=utf-8><meta name=viewport content='width=device-width'>"
         "<title>ionos NFM files</title><style>body{font:15px system-ui;margin:16px;max-width:640px}"
         "td{padding:3px 10px 3px 0}code{background:#eee}</style><h2>NFM TX audio files</h2>");
  if (s_up_msg[0]) { h += "<p><b>"; h += s_up_msg; h += "</b></p>"; }
  h += "<table><tr><th>#</th><th>file</th><th>size</th><th>length</th><th></th></tr>";
  for (int i = 0; i < s_nfiles; i++) {
    char r[220];
    snprintf(r, sizeof r, "<tr><td>%d</td><td>%s</td><td>%lu kB</td><td>~%lu:%02lu</td><td><a href='/del?f=%s'"
             " onclick=\"return confirm('Delete?')\">delete</a></td></tr>", i + 1, s_files[i].name,
             (unsigned long)(s_files[i].size / 1024u), (unsigned long)(s_files[i].secs / 60u),
             (unsigned long)(s_files[i].secs % 60u), s_files[i].name);
    h += r;
  }
  char fr[120];
  snprintf(fr, sizeof fr, "</table><p>free: %lu kB (%d/%d files)</p>", (unsigned long)nfm_fs_free_k(), s_nfiles, NFM_MAX_FILES);
  h += fr;
  h += F("<form method=post action=/upload enctype=multipart/form-data><input type=file name=file accept='.mp3'> "
         "<input type=submit value=Upload></form><p>MP3, mono or stereo, 8-48 kHz. Speech: 32 kbps is plenty "
         "(the channel is 300-3000 Hz). Transmit from the device menu: 4 NFM TX.</p>"
         "<p>Command line: <code>curl -F file=@talk.mp3 http://&lt;ip&gt;:8081/upload</code></p>"
         "<p><a href=/parrot>Parrot settings</a></p>");
  s_web->send(200, "text/html", h);
}

static void web_upload(void)
{
  HTTPUpload &u = s_web->upload();
  if (u.status == UPLOAD_FILE_START) {
    s_up_ok = false;
    if (s_state == NFMP_RUN || s_rx_on) { snprintf(s_up_msg, sizeof s_up_msg, "busy: transmitting"); return; }
    if (!clean_name(u.filename.c_str(), s_up_name, sizeof s_up_name)) { snprintf(s_up_msg, sizeof s_up_msg, "not an .mp3 name"); return; }
    if (s_nfiles >= NFM_MAX_FILES) { snprintf(s_up_msg, sizeof s_up_msg, "%d files max", NFM_MAX_FILES); return; }
    s_up = LittleFS.open(NFM_DIR "/upload.tmp", "w");
    s_up_ok = (bool)s_up;
    if (!s_up_ok) snprintf(s_up_msg, sizeof s_up_msg, "cannot create file");
  } else if (u.status == UPLOAD_FILE_WRITE) {
    if (s_up_ok && s_up.write(u.buf, u.currentSize) != u.currentSize) {
      s_up_ok = false; s_up.close(); LittleFS.remove(NFM_DIR "/upload.tmp");
      snprintf(s_up_msg, sizeof s_up_msg, "flash full");
    }
  } else if (u.status == UPLOAD_FILE_END) {
    if (s_up_ok) {
      s_up.close();
      char p[64]; snprintf(p, sizeof p, NFM_DIR "/%s", s_up_name);
      LittleFS.remove(p);
      LittleFS.rename(NFM_DIR "/upload.tmp", p);
      list_refresh();
      snprintf(s_up_msg, sizeof s_up_msg, "stored %s, %lu kB", s_up_name, (unsigned long)(u.totalSize / 1024u));
      NFM_OUT.printf("NFM: upload %s\n", s_up_msg);
    }
  } else if (u.status == UPLOAD_FILE_ABORTED) {
    if (s_up_ok) { s_up.close(); LittleFS.remove(NFM_DIR "/upload.tmp"); }
    s_up_ok = false; snprintf(s_up_msg, sizeof s_up_msg, "upload aborted");
  }
}

static void web_after_upload(void)
{
  if (s_web->header("User-Agent").startsWith("curl")) {
    s_web->send(s_up_ok ? 200 : 400, "text/plain", String(s_up_msg) + "\n"); return; }
  s_web->sendHeader("Location", "/"); s_web->send(303);
}

static void web_del(void)
{
  char nm[44];
  if (s_state == NFMP_RUN) snprintf(s_up_msg, sizeof s_up_msg, "busy: transmitting");
  else if (clean_name(s_web->arg("f").c_str(), nm, sizeof nm)) {
    char p[64]; snprintf(p, sizeof p, NFM_DIR "/%s", nm);
    snprintf(s_up_msg, sizeof s_up_msg, LittleFS.remove(p) ? "deleted %s" : "no %s", nm);
    list_refresh();
  }
  s_web->sendHeader("Location", "/"); s_web->send(303);
}

static void web_list(void)
{
  String j = "[";
  for (int i = 0; i < s_nfiles; i++) {
    char r[120];
    snprintf(r, sizeof r, "%s{\"name\":\"%s\",\"size\":%lu,\"secs\":%lu}", i ? "," : "", s_files[i].name,
             (unsigned long)s_files[i].size, (unsigned long)s_files[i].secs);
    j += r;
  }
  j += "]\n";
  s_web->send(200, "application/json", j);
}

/* ===================== init / tick =================================== */
void nfm_play_init(void)
{
  s_fs_ok = LittleFS.begin(true);              /* flashlog mounted it already: no-op then */
  if (s_fs_ok && !LittleFS.exists(NFM_DIR)) LittleFS.mkdir(NFM_DIR);
  if (s_fs_ok) { LittleFS.remove(NFM_DIR "/upload.tmp"); list_refresh(); }
  s_ring = (uint8_t *)heap_caps_malloc(RING_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  s_mp3  = (uint8_t *)heap_caps_malloc(MP3R_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  s_ws   = (play_ws_t *)heap_caps_malloc(sizeof *s_ws, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  NFM_OUT.printf("NFM: %s, %d file(s), %lu kB free, buffers %s\n", s_fs_ok ? "LittleFS ok" : "LittleFS ERROR",
                 s_nfiles, (unsigned long)nfm_fs_free_k(), (s_ring && s_mp3 && s_ws) ? "ok" : "MISSING");
}

void nfm_play_tick(uint32_t now)
{
  reader_tick();
  if (s_rx_on && s_rx_n && now - s_rx_ms > 300u) {                /* bytes lost mid-chunk: ask again */
    s_rx_n = 0; s_rx_ms = now; NFM_OUT.printf("NFMRX BAD %lu\n", (unsigned long)s_rx_total); }
  if (s_rx_on && now - s_rx_ms > 15000u) rx_abort("timeout");
  if (s_web) { s_web->handleClient(); return; }  /* main loop: no task stack in internal RAM */
  if (!s_fs_ok || WiFi.status() != WL_CONNECTED) return;
  s_web = new WebServer(NFM_HTTP_PORT);
  static const char *hdrs[] = { "User-Agent" };
  s_web->collectHeaders(hdrs, 1);
  s_web->on("/", HTTP_GET, web_page);
  s_web->on("/list", HTTP_GET, web_list);
  s_web->on("/del", HTTP_GET, web_del);
  s_web->on("/upload", HTTP_POST, web_after_upload, web_upload);
  if (s_web_hook) s_web_hook(s_web);
  s_web->begin();
  NFM_OUT.printf("NFM: file server http://%s:%d/\n", WiFi.localIP().toString().c_str(), NFM_HTTP_PORT);
}
