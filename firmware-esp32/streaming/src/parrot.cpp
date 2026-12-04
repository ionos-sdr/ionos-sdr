/* SPDX-License-Identifier: MIT
 *
 * parrot.cpp - see parrot.h
 *   Copyright (c) 2026 Zoltan Doczi HA7DCD
 */
#include "parrot.h"
#include "nfm_dsp.h"
#include "nfm_play.h"
#include "menu.h"

#include <Arduino.h>
#include <esp_heap_caps.h>
#include <math.h>
#include <string.h>
#include <ctype.h>
#include "nvs.h"

#ifndef PAR_OUT
#define PAR_OUT Serial0
#endif

#define FS_IN        50000
#define FS_D         25000
#define CH_TAPS      32
#define REC_MAX_S    60
#define REC_MAX      (8000 * REC_MAX_S)
#define OPEN_BLK     4          /* 4 x 5 ms above the threshold opens */
#define CLOSE_MS     300        /* below it this long closes */
#define TAIL_MS      380        /* cut from the end: the close delay + the squelch tail */
#define MIN_REC_MS   600        /* shorter = a kerchunk, no reply */
#define REPLY_MS     600        /* after the close */
#define REARM_MS     1500       /* after our TX: the FG23 resumes its stream */

typedef enum { P_OFF = 0, P_TUNE, P_LISTEN, P_REC, P_WAIT, P_TX, P_REARM } pstate_t;

static volatile bool s_on = false;
static pstate_t  s_st = P_OFF;
static uint32_t  s_t = 0, s_last_id = 0;
static bool      s_dbg = false, s_id_ever = false;
static char      s_call[16] = "HA7DCD";

/* RX DSP */
static float     s_h[CH_TAPS];
static float     s_xi[2 * CH_TAPS], s_xq[2 * CH_TAPS];
static int       s_xp = 0, s_ph = 0;
static float     s_pi = 1.0f, s_pq = 0.0f;               /* previous decimated sample */
static nfm_dsp_t *s_dsp = NULL;
static int16_t   *s_rec = NULL;
static volatile int32_t s_rec_n = 0;
static float     s_pdb = -200.0f, s_floor = 0.0f;
static bool      s_floor_ok = false;
static int       s_above = 0;
static uint32_t  s_below_ms = 0, s_open_ms = 0;

static void ch_design(void)
{
  const float fc = 7000.0f / FS_IN;                       /* cycles/sample */
  float sum = 0.0f;
  for (int n = 0; n < CH_TAPS; n++) {
    float m = n - (CH_TAPS - 1) / 2.0f, x = 2.0f * fc * m;
    float sinc = fabsf(x) < 1e-6f ? 1.0f : sinf((float)M_PI * x) / ((float)M_PI * x);
    float w = 0.42f - 0.5f * cosf(2.0f * (float)M_PI * n / (CH_TAPS - 1)) + 0.08f * cosf(4.0f * (float)M_PI * n / (CH_TAPS - 1));
    s_h[n] = 2.0f * fc * sinc * w; sum += s_h[n];
  }
  for (int n = 0; n < CH_TAPS; n++) s_h[n] /= sum;
}

void parrot_init(void)
{
  ch_design();
  nvs_handle_t h;
  if (nvs_open("parrot", NVS_READONLY, &h) == ESP_OK) {
    size_t n = sizeof s_call; nvs_get_str(h, "call", s_call, &n); nvs_close(h);
  }
}

void parrot_set_call(const char *c)
{
  char b[16]; size_t k = 0;
  for (; *c && k + 1 < sizeof b; c++) if ((*c >= 'A' && *c <= 'Z') || (*c >= 'a' && *c <= 'z') || (*c >= '0' && *c <= '9') || *c == '/') b[k++] = (char)toupper(*c);
  b[k] = 0;
  if (!k) return;
  strcpy(s_call, b);
  nvs_handle_t h;
  if (nvs_open("parrot", NVS_READWRITE, &h) == ESP_OK) { nvs_set_str(h, "call", s_call); nvs_commit(h); nvs_close(h); }
}
const char *parrot_call(void) { return s_call; }
void parrot_debug(bool on) { s_dbg = on; }
bool parrot_on(void) { return s_on; }

static bool rx_reset(void)
{
  if (!s_rec) s_rec = (int16_t *)heap_caps_malloc(sizeof(int16_t) * REC_MAX, MALLOC_CAP_SPIRAM);
  /* calloc: the fs_in test below must not free() garbage pointers of a fresh block */
  if (!s_dsp) s_dsp = (nfm_dsp_t *)heap_caps_calloc(1, sizeof *s_dsp, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!s_rec || !s_dsp) return false;
  if (s_dsp->fs_in) nfm_dsp_free(s_dsp);
  memset(s_dsp, 0, sizeof *s_dsp);
  /* the received deviation 1:1: input = Hz / 5000 full scale, +6.02 dB -> 8191 = 2500 Hz */
  if (nfm_dsp_init2(s_dsp, FS_D, 6.0206f, 0)) return false;
  memset(s_xi, 0, sizeof s_xi); memset(s_xq, 0, sizeof s_xq); s_xp = 0; s_ph = 0;
  s_above = 0;
  return true;
}

void parrot_enable(bool on)
{
  if (on == s_on) return;
  if (on) {
    if (!rx_reset()) { PAR_OUT.println("PARROT: no memory"); return; }
    s_floor_ok = false; s_rec_n = 0;
    s_on = true; s_st = P_TUNE; s_t = millis();
    parrot_host_tune();
    PAR_OUT.printf("PARROT: on, call %s - listening on the NFM TX channel\n", s_call);
  } else {
    s_on = false; s_st = P_OFF;
    PAR_OUT.println("PARROT: off");
  }
}

/* one I/Q block: channel filter, /2, discriminator, squelch, recording */
void parrot_feed(const int16_t *iq, int nsamp, uint32_t sps)
{
  if (!s_on || sps != FS_IN || (s_st != P_LISTEN && s_st != P_REC)) return;
  static int16_t aud[160], out[200];
  int na = 0;
  float pacc = 0.0f; int pn = 0;
  for (int k = 0; k < nsamp; k++) {
    s_xi[s_xp] = s_xi[s_xp + CH_TAPS] = iq[2 * k];
    s_xq[s_xp] = s_xq[s_xp + CH_TAPS] = iq[2 * k + 1];
    s_xp = (s_xp + 1) % CH_TAPS;
    if ((s_ph ^= 1)) continue;                            /* every 2nd: 25 kHz */
    const float *xi = s_xi + s_xp, *xq = s_xq + s_xp;     /* oldest .. newest */
    float i = 0.0f, q = 0.0f;
    for (int t = 0; t < CH_TAPS; t++) { i += xi[t] * s_h[CH_TAPS - 1 - t]; q += xq[t] * s_h[CH_TAPS - 1 - t]; }
    pacc += i * i + q * q; pn++;
    float re = i * s_pi + q * s_pq, im = q * s_pi - i * s_pq;
    s_pi = i; s_pq = q;
    float hz = atan2f(im, re) * (FS_D / (2.0f * (float)M_PI));
    float v = hz * (32768.0f / 5000.0f);
    if (v > 32767.0f) v = 32767.0f; else if (v < -32767.0f) v = -32767.0f;
    if (na < (int)(sizeof aud / sizeof aud[0])) aud[na++] = (int16_t)v;
  }
  if (!pn) return;
  s_pdb = 10.0f * log10f(pacc / pn + 1e-3f);
  if (!s_floor_ok) { s_floor = s_pdb; s_floor_ok = true; }
  const menu_settings_t *m = menu_settings();
  float thr = s_floor + (float)m->par_sq;
  uint32_t now = millis();

  if (s_st == P_LISTEN) {
    /* noise floor: follows a drop at once, creeps up ~2 dB/s (a long carrier
     * would pull it up - it is frozen while recording) */
    if (s_pdb < s_floor) s_floor += 0.3f * (s_pdb - s_floor); else s_floor += 0.01f;
    if (s_pdb > thr) {
      if (++s_above >= OPEN_BLK) {
        s_st = P_REC; s_rec_n = 0; s_open_ms = now; s_below_ms = 0;
        if (s_dsp->fs_in) nfm_dsp_free(s_dsp);
        memset(s_dsp, 0, sizeof *s_dsp); nfm_dsp_init2(s_dsp, FS_D, 6.0206f, 0);
        PAR_OUT.printf("PARROT: open  %.1f dB (floor %.1f, +%ld)\n", (double)s_pdb, (double)s_floor, (long)m->par_sq);
      }
    } else s_above = 0;
    return;
  }
  /* P_REC */
  int k = nfm_dsp_run(s_dsp, aud, na, out, (int)(sizeof out / sizeof out[0]));
  int32_t room = REC_MAX - s_rec_n;
  if (k > room) k = room;
  if (k > 0) { memcpy(s_rec + s_rec_n, out, sizeof(int16_t) * k); s_rec_n += k; }
  if (s_pdb < thr - 3.0f) { if (!s_below_ms) s_below_ms = now; }
  else s_below_ms = 0;
  if ((s_below_ms && now - s_below_ms >= CLOSE_MS) || s_rec_n >= REC_MAX) {
    int32_t n = s_rec_n - TAIL_MS * 8;
    s_rec_n = n > 0 ? n : 0;
    PAR_OUT.printf("PARROT: close, %.1f s recorded%s\n", s_rec_n / 8000.0, s_rec_n >= REC_MAX - TAIL_MS * 8 ? " (60 s limit)" : "");
    s_st = P_WAIT; s_t = now; s_above = 0;
  }
}

static bool id_due(uint32_t now)
{
  const menu_settings_t *m = menu_settings();
  if (m->par_id == 0) return false;
  if (m->par_idmin == 0 || !s_id_ever) return true;
  return now - s_last_id >= (uint32_t)m->par_idmin * 60000u;
}

void parrot_tick(uint32_t now)
{
  if (!s_on) return;
  const menu_settings_t *m = menu_settings();
  static uint32_t dbg_ms = 0;
  if (s_dbg && now - dbg_ms >= 1000u) { dbg_ms = now; PAR_OUT.printf("PARROT: st %d  %.1f dB  floor %.1f\n", (int)s_st, (double)s_pdb, (double)s_floor); }
  switch (s_st) {
  case P_TUNE: {                                 /* the I/Q stream at 50 ksps on the channel */
    /* tune again after 2 s: leaving an on-chip mode ends in RMIQ, whose APRS
     * page tunes to 144.800 */
    static bool again = false;
    if (now - s_t < 2000u) { again = false; break; }
    if (!again) { again = true; parrot_host_tune(); break; }
    if (now - s_t >= 3500u) { s_st = P_LISTEN; s_floor_ok = false; s_above = 0; PAR_OUT.println("PARROT: listening"); }
    break; }
  case P_WAIT:
    if (now - s_t < REPLY_MS) break;
    if (s_rec_n < MIN_REC_MS * 8) {
      PAR_OUT.println("PARROT: too short, no reply"); s_st = P_LISTEN; break;
    }
    if (!parrot_host_tx_idle()) break;           /* someone else holds the transmitter */
    nfm_seq_clear();
    if (m->par_beep) { nfm_seq_tone(1000, 150, 3300); nfm_seq_silence(200); }
    nfm_seq_pcm(s_rec, s_rec_n);
    if (id_due(now)) {
      nfm_seq_silence(400);
      if (m->par_id & 1) { char t[24]; snprintf(t, sizeof t, "%s", s_call); nfm_seq_morse(t, 20, 800); }
      if ((m->par_id & 2) && nfm_file_name((int)m->par_idfile - 1)) { if (m->par_id & 1) nfm_seq_silence(300); nfm_seq_file((int)m->par_idfile - 1); }
      s_last_id = now; s_id_ever = true;
    }
    if (nfm_seq_start(false) && parrot_host_key()) { s_st = P_TX; s_t = now; PAR_OUT.printf("PARROT: reply %.1f s\n", s_rec_n / 8000.0); }
    else { nfm_play_stop(); PAR_OUT.printf("PARROT: TX failed (%s)\n", nfm_play_err()); s_st = P_LISTEN; }
    break;
  case P_TX:
    if (now - s_t > 3000u && parrot_host_tx_idle()) { s_st = P_REARM; s_t = now; }
    break;
  case P_REARM:
    if (now - s_t >= REARM_MS) { s_st = P_LISTEN; s_above = 0; PAR_OUT.println("PARROT: listening"); }
    break;
  default: break;
  }
}

void parrot_status(char *b, int n)
{
  switch (s_st) {
  case P_OFF:    snprintf(b, n, "off"); break;
  case P_TUNE:   snprintf(b, n, "tuning"); break;
  case P_LISTEN: snprintf(b, n, "listen"); break;
  case P_REC:    snprintf(b, n, "rec %.1fs", s_rec_n / 8000.0); break;
  case P_WAIT:   snprintf(b, n, "reply.."); break;
  case P_TX:     snprintf(b, n, "TX"); break;
  case P_REARM:  snprintf(b, n, "rearm"); break;
  }
}

void parrot_level(char *b, int n)
{
  if (!s_on || !s_floor_ok) { snprintf(b, n, "-"); return; }
  snprintf(b, n, "%+.0f/%+.0f", (double)s_pdb, (double)s_floor);
}
