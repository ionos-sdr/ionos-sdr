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
#include <WebServer.h>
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
#define CH_MAX       96         /* channel FIR length limit (runtime: s_ch_taps) */
#define REC_MAX_S    60
#define REC_MAX      (8000 * REC_MAX_S)
#define OPEN_BLK     4          /* 4 x 5 ms above the threshold opens */
#define CLOSE_MS     300        /* below it this long closes */
#define TAIL_MS      380        /* cut from the end: the close delay + the squelch tail */
#define MIN_REC_MS   600        /* shorter = a kerchunk, no reply */
#define REARM_MS     1500       /* after our TX: the FG23 resumes its stream */
#define TONE_WAIT_MS 1600       /* RX CTCSS set: no tone in this long -> ignored */
#define PMR_BASE_HZ  446006250u

typedef enum { P_OFF = 0, P_TUNE, P_LISTEN, P_REC, P_WAIT, P_TX, P_REARM } pstate_t;

static volatile bool s_on = false;
static pstate_t  s_st = P_OFF;
static uint32_t  s_t = 0, s_last_id = 0;
static bool      s_dbg = false, s_id_ever = false, s_mute = false, s_ign = false;
static char      s_call[16] = "HA7DCD";
static char      s_last[40] = "";                          /* last event, for the web page */

/* RX DSP */
static float     s_h[CH_MAX];
static float     s_xi[2 * CH_MAX], s_xq[2 * CH_MAX];
static int       s_ch_taps = 32;                          /* PARSET chtaps (measurements) */
static float     s_ch_hz = 8500.0f;                       /* PARSET chbw: one-sided cutoff, Hz */
static int       s_xp = 0, s_ph = 0;
static float     s_pi = 1.0f, s_pq = 0.0f;               /* previous decimated sample */
static float     s_dc_hz = 0.0f;                          /* carrier offset tracker for the audio path */
static nfm_dsp_t *s_dsp = NULL;
static int16_t   *s_rec = NULL;
static volatile int32_t s_rec_n = 0;
static float     s_pdb = -200.0f, s_floor = 0.0f;
/* Carrier offset of a transmission (2026-12-10 rework):
 *   - estimated as the MEDIAN of 171 ms chunk means of the discriminator (one
 *     DCS word per chunk, 11-43 CTCSS cycles), only from blocks above the
 *     squelch; the spread (MAD) says how clean it was. A DCS word's DC
 *     (unequal 1s and 0s) is taken off when DCS RX is on and seen.
 *   - ECHO: the reply goes out on the received carrier (every PMR has its own
 *     offset; each one hears itself on its own frequency). The board trim is
 *     not touched by it.
 *   - The board trim (crystal) changes only by CALIBRATE against a reference
 *     (learns the trim-vs-temperature slope from the FG23 die temperature), or
 *     by the optional slow AFC: the trimmed mean of 8 clean transmissions, 25 %
 *     steps, at most 300 Hz. The sign is fixed (+ = carrier above our LO). */
#define OFF_CHUNK    4278       /* 25 kHz samples: 171.1 ms = one 23-bit DCS word */
#define OFF_MAXCH    360        /* 61 s */
static double    s_ck_sum = 0.0;
static uint32_t  s_ck_n = 0;
static float     s_offs[OFF_MAXCH];
static int       s_noffs = 0;
static float     s_last_off = 0.0f;                        /* Hz, last transmission (+ = above our LO) */
static float     s_last_mad = 0.0f;                        /* its spread, Hz */
static bool      s_off_ok = false;
static bool      s_cal_req = false;                        /* "Calibrate": the next transmission sets the trim */
static float     s_ring[8];                                /* slow AFC: clean offsets since the last step */
static int       s_ring_n = 0;
static uint32_t  s_rx_tuned_hz = 0;                        /* the RX tuning (trimmed) the offset is measured from */
static int32_t   s_rx_trim_eff = 0;                        /* the effective trim in that tuning, Hz at 446 MHz */
static long      s_cal_done = 0x7fffffff;
static double    s_snr_sum = 0.0;                          /* mean SNR of the recording, dB over the floor */
static uint32_t  s_snr_n = 0;
static float     s_last_snr = 0.0f;                  /* the last calibration's correction, Hz at 446 MHz */
static bool      s_floor_ok = false;
static int       s_above = 0;
static uint32_t  s_below_ms = 0, s_open_ms = 0;
static uint32_t  s_feed_ms = 0;                            /* last 50 ksps block: "deaf" detection */

/* CTCSS detector: 25 kHz Hz-stream -> MA25 -> sum of 25 -> 1 kHz -> Goertzel x3 */
static float     s_ma[25], s_ma_sum = 0.0f, s_dec_acc = 0.0f;
static int       s_ma_i = 0, s_dec_n = 0, s_g_n = 0;
static float     s_g1[3], s_g2[3], s_gc[3];
static int       s_g_dhz = 0;                              /* tone the coefficients are for */
static bool      s_tone_seen = false;
static float     s_tone_a = 0.0f;                          /* last block: Hz deviation at the tone */

/* DCS detector on the same 1 kHz stream: DC removal (tau 0.5 s), 8 bit-clock
 * phases at 134.4 bit/s, integrate-and-dump per bit, the last 23 bits of each
 * phase against the expected word (<= 2 bit errors); two matches 0.12..0.5 s
 * apart (two words) = the code is there. */
#define DCS_PH 8
static uint32_t  s_dcs_word = 0;                           /* expected word (N or I), 0 = no DCS RX */
static float     s_dcs_dc = 0.0f;
static int       s_dcs_n = 0;                              /* samples since the reset (DC seed) */
static float     s_dcs_acc[DCS_PH], s_dcs_sum[DCS_PH];
static uint32_t  s_dcs_reg[DCS_PH];
static uint32_t  s_dcs_t = 0, s_dcs_last = 0;              /* ms counter of the 1 kHz stream, last match */
static int       s_dcs_best = 99;                          /* fewest bit errors seen (debug) */
static bool      s_dcs_seen = false;

static const menu_settings_t *M(void) { return menu_settings(); }

uint32_t parrot_hz(bool tx)
{
  const menu_settings_t *m = M();
  uint32_t f = (m->par_band == 0) ? PMR_BASE_HZ + (uint32_t)(m->par_ch - 1) * 12500u : (uint32_t)m->par_txhz;
  if (!tx && m->par_split) f = (uint32_t)m->par_rxhz;
  return f;
}
/* the board trim is Hz at 446 MHz: a crystal error, scaled to the frequency;
 * menu_trim_eff() adds the temperature term learnt by CALIBRATE */
static uint32_t trimmed(uint32_t f)
{
  return (uint32_t)((int64_t)f + (int64_t)menu_trim_eff() * (int64_t)f / (int64_t)PMR_BASE_HZ);
}
static void rx_tune_host(void)
{
  s_rx_trim_eff = menu_trim_eff();
  s_rx_tuned_hz = trimmed(parrot_hz(false));
  parrot_host_tune(s_rx_tuned_hz);
}
static int cmp_f(const void *a, const void *b) { float x = *(const float *)a, y = *(const float *)b; return (x > y) - (x < y); }
static float median_f(const float *v, int n, float *mad)
{
  static float t[OFF_MAXCH];
  if (n <= 0) { if (mad) *mad = 0.0f; return 0.0f; }
  memcpy(t, v, sizeof(float) * n); qsort(t, n, sizeof(float), cmp_f);
  float med = (n & 1) ? t[n / 2] : 0.5f * (t[n / 2 - 1] + t[n / 2]);
  if (mad) {
    for (int i = 0; i < n; i++) t[i] = fabsf(v[i] - med);
    qsort(t, n, sizeof(float), cmp_f);
    *mad = (n & 1) ? t[n / 2] : 0.5f * (t[n / 2 - 1] + t[n / 2]);
  }
  return med;
}

static void ch_design(void)
{
  const int N = s_ch_taps;
  const float fc = s_ch_hz / FS_IN;                       /* cycles/sample: 7 kHz + room for a crystal that moved */
  float sum = 0.0f;
  for (int n = 0; n < N; n++) {
    float m = n - (N - 1) / 2.0f, x = 2.0f * fc * m;
    float sinc = fabsf(x) < 1e-6f ? 1.0f : sinf((float)M_PI * x) / ((float)M_PI * x);
    float w = 0.42f - 0.5f * cosf(2.0f * (float)M_PI * n / (N - 1)) + 0.08f * cosf(4.0f * (float)M_PI * n / (N - 1));
    s_h[n] = 2.0f * fc * sinc * w; sum += s_h[n];
  }
  for (int n = 0; n < N; n++) s_h[n] /= sum;
}

/* measurements: channel filter cutoff (Hz) and length; takes effect at once */
void parrot_set_ch(int cutoff_hz, int taps)
{
  if (cutoff_hz >= 2000 && cutoff_hz <= 12000) s_ch_hz = (float)cutoff_hz;
  if (taps >= 16 && taps <= CH_MAX) s_ch_taps = taps;
  memset(s_xi, 0, sizeof s_xi); memset(s_xq, 0, sizeof s_xq); s_xp = 0;
  ch_design();
  PAR_OUT.printf("PARROT: channel filter %.0f Hz, %d taps\n", (double)s_ch_hz, s_ch_taps);
}

/* ---------------- CTCSS ---------------- */
static void tone_reset(void)
{
  memset(s_ma, 0, sizeof s_ma); s_ma_sum = 0.0f; s_ma_i = 0; s_dec_acc = 0.0f; s_dec_n = 0;
  s_g_n = 0; memset(s_g1, 0, sizeof s_g1); memset(s_g2, 0, sizeof s_g2);
  s_tone_seen = false; s_tone_a = 0.0f;
  int dhz = menu_ctcss_dhz((int)M()->par_crx);
  s_g_dhz = dhz;
  if (dhz) {
    const float f[3] = { dhz / 10.0f, dhz / 10.0f - 6.0f, dhz / 10.0f + 6.0f };
    for (int k = 0; k < 3; k++) s_gc[k] = 2.0f * cosf(2.0f * (float)M_PI * f[k] / 1000.0f);
  }
  s_dcs_word = menu_dcs_word((int)M()->par_drx);
  s_dcs_dc = 0.0f; s_dcs_n = 0; s_dcs_t = 0; s_dcs_last = 0; s_dcs_best = 99; s_dcs_seen = false;
  for (int j = 0; j < DCS_PH; j++) { s_dcs_acc[j] = (float)j / DCS_PH; s_dcs_sum[j] = 0.0f; s_dcs_reg[j] = 0; }
}

/* one 1 kHz sample (Hz deviation, sinc^2 low-passed) */
static void dcs_feed(float x)
{
  s_dcs_t++;
  if (s_dcs_n < 40) { s_dcs_dc += x / 40.0f; s_dcs_n++; return; }   /* seed the DC with the first 40 ms */
  s_dcs_dc += (x - s_dcs_dc) * (1.0f / 500.0f);
  float v = x - s_dcs_dc;
  for (int j = 0; j < DCS_PH; j++) {
    s_dcs_sum[j] += v;
    s_dcs_acc[j] += 0.1344f;                              /* 134.4 bit/s at 1 kHz */
    if (s_dcs_acc[j] < 1.0f) continue;
    s_dcs_acc[j] -= 1.0f;
    s_dcs_reg[j] = (s_dcs_reg[j] >> 1) | ((s_dcs_sum[j] > 0.0f ? 1u : 0u) << 22);   /* bit 0 = sent first */
    s_dcs_sum[j] = 0.0f;
    int e = __builtin_popcount((s_dcs_reg[j] ^ s_dcs_word) & 0x7FFFFFu);
    if (e < s_dcs_best) s_dcs_best = e;
    if (e <= 2) {
      uint32_t dt = s_dcs_t - s_dcs_last;
      if (s_dcs_last && dt >= 120u && dt <= 500u) s_dcs_seen = true;
      if (!s_dcs_last || dt >= 120u) s_dcs_last = s_dcs_t;
    }
  }
}

/* one 25 kHz discriminator sample (Hz) */
static inline void tone_feed(float hz)
{
  s_ma_sum += hz - s_ma[s_ma_i]; s_ma[s_ma_i] = hz; if (++s_ma_i == 25) s_ma_i = 0;
  s_dec_acc += s_ma_sum;
  if (++s_dec_n < 25) return;
  float x = s_dec_acc * (1.0f / 625.0f);                  /* sinc^2 /25 -> 1 kHz, gain 1 */
  s_dec_acc = 0.0f; s_dec_n = 0;
  if (s_dcs_word) dcs_feed(x);
  if (!s_g_dhz) return;
  for (int k = 0; k < 3; k++) { float s0 = x + s_gc[k] * s_g1[k] - s_g2[k]; s_g2[k] = s_g1[k]; s_g1[k] = s0; }
  if (++s_g_n < 500) return;
  float a[3];
  for (int k = 0; k < 3; k++) {
    float p = s_g1[k] * s_g1[k] + s_g2[k] * s_g2[k] - s_gc[k] * s_g1[k] * s_g2[k];
    a[k] = 2.0f * sqrtf(p > 0.0f ? p : 0.0f) / 500.0f;   /* peak Hz */
  }
  s_tone_a = a[0];
  if (a[0] > 90.0f && a[0] > 2.5f * fmaxf(a[1], a[2])) s_tone_seen = true;
  if (s_dbg) PAR_OUT.printf("PARROT: CTCSS %.1f Hz: %.0f Hz dev (side %.0f/%.0f)%s\n", s_g_dhz / 10.0,
                            (double)a[0], (double)a[1], (double)a[2], s_tone_seen ? " OK" : "");
  s_g_n = 0; memset(s_g1, 0, sizeof s_g1); memset(s_g2, 0, sizeof s_g2);
}

/* ---------------- DTMF (on the 8 kHz recording) ---------------- */
static int dtmf_decode(const int16_t *x, int32_t n, char *out, int maxo)
{
  static const float F[8] = { 697, 770, 852, 941, 1209, 1336, 1477, 1633 };
  static const char KEYS[4][5] = { "123A", "456B", "789C", "*0#D" };
  const int N = 205;
  float c[8];
  for (int k = 0; k < 8; k++) c[k] = 2.0f * cosf(2.0f * (float)M_PI * F[k] / 8000.0f);
  int no = 0, prev = -1, last = -1;
  for (int32_t b = 0; b + N <= n; b += N) {
    float s1[8] = {0}, s2[8] = {0}, e = 0.0f;
    for (int i = 0; i < N; i++) {
      float v = x[b + i];
      e += v * v;
      for (int k = 0; k < 8; k++) { float s0 = v + c[k] * s1[k] - s2[k]; s2[k] = s1[k]; s1[k] = s0; }
    }
    int d = -1;
    if (e / N > 150.0f * 150.0f / 2.0f) {                 /* > ~0.05 of full deviation */
      float r[8];
      for (int k = 0; k < 8; k++) r[k] = (s1[k] * s1[k] + s2[k] * s2[k] - c[k] * s1[k] * s2[k]) / (e * N / 2.0f);
      int ri = 0, ci = 4;
      for (int k = 1; k < 4; k++) if (r[k] > r[ri]) ri = k;
      for (int k = 5; k < 8; k++) if (r[k] > r[ci]) ci = k;
      float r2 = 0.0f, c2 = 0.0f;
      for (int k = 0; k < 4; k++) if (k != ri && r[k] > r2) r2 = r[k];
      for (int k = 4; k < 8; k++) if (k != ci && r[k] > c2) c2 = r[k];
      /* a pure tone scores ~1 (0.6 off-bin); a digit's two tones ~0.5 each, twist allowed */
      if (r[ri] > 0.12f && r[ci] > 0.12f && r[ri] + r[ci] > 0.35f && r[ri] > 3.0f * r2 && r[ci] > 3.0f * c2)
        d = KEYS[ri][ci - 4];
    }
    if (d >= 0 && d == prev && d != last && no + 1 < maxo) { out[no++] = (char)d; last = d; }
    if (d < 0) last = -1;
    prev = d;
  }
  out[no] = 0;
  return no;
}

/* ---------------- setup ---------------- */
static void web_reg(void *srv);

void parrot_init(void)
{
  ch_design();
  nvs_handle_t h;
  if (nvs_open("parrot", NVS_READONLY, &h) == ESP_OK) {
    size_t n = sizeof s_call; nvs_get_str(h, "call", s_call, &n); nvs_close(h);
  }
  nfm_web_hook(web_reg);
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

static int32_t rec_max(void)
{
  int32_t s = M()->par_tot; if (s < 5) s = 5; if (s > REC_MAX_S) s = REC_MAX_S;
  return 8000 * s;
}

static bool dsp_restart(void)
{
  /* calloc: the fs_in test must not free() garbage pointers of a fresh block */
  if (!s_dsp) s_dsp = (nfm_dsp_t *)heap_caps_calloc(1, sizeof *s_dsp, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!s_dsp) return false;
  if (s_dsp->fs_in) nfm_dsp_free(s_dsp);
  memset(s_dsp, 0, sizeof *s_dsp);
  /* the received deviation 1:1: input = Hz / 5000 full scale, +6.02 dB -> 8191 = 2500 Hz */
  return nfm_dsp_init2(s_dsp, FS_D, 6.0206f, 0) == 0;
}

static bool rx_reset(void)
{
  if (!s_rec) s_rec = (int16_t *)heap_caps_malloc(sizeof(int16_t) * REC_MAX, MALLOC_CAP_SPIRAM);
  if (!s_rec || !dsp_restart()) return false;
  memset(s_xi, 0, sizeof s_xi); memset(s_xq, 0, sizeof s_xq); s_xp = 0; s_ph = 0;
  s_above = 0;
  return true;
}

static void tune_rx(uint32_t now)
{
  s_st = P_TUNE; s_t = now; s_feed_ms = now; s_floor_ok = false; s_above = 0; s_ign = false;
  rx_tune_host();
}

void parrot_enable(bool on)
{
  if (on == s_on) return;
  if (on) {
    if (!rx_reset()) { PAR_OUT.println("PARROT: no memory"); return; }
    s_rec_n = 0; s_mute = false;
    s_on = true;
    tune_rx(millis());
    PAR_OUT.printf("PARROT: on, call %s, RX %.4f TX %.4f MHz, %ld dBm\n", s_call,
                   parrot_hz(false) / 1e6, parrot_hz(true) / 1e6, (long)M()->par_pwr);
  } else {
    s_on = false; s_st = P_OFF;
    PAR_OUT.println("PARROT: off");
  }
}

void parrot_retune(void)
{
  if (!s_on) return;
  if (s_st == P_LISTEN || s_st == P_TUNE || s_st == P_REARM) {
    tune_rx(millis());
    PAR_OUT.printf("PARROT: retune RX %.4f MHz\n", parrot_hz(false) / 1e6);
  }
  /* REC / WAIT / TX: the next REARM tunes to the new RX frequency */
}

/* one I/Q block: channel filter, /2, discriminator, squelch, CTCSS, recording */
void parrot_feed(const int16_t *iq, int nsamp, uint32_t sps)
{
  if (!s_on || sps != FS_IN) return;
  s_feed_ms = millis();
  if (s_st != P_LISTEN && s_st != P_REC) return;
  static int16_t aud[160], out[200];
  int na = 0;
  float pacc = 0.0f; int pn = 0;
  double bsum = 0.0; uint32_t bn = 0;                      /* this block's discriminator sum (offset) */
  const bool rec = (s_st == P_REC), tone = rec && (s_g_dhz || s_dcs_word);
  const bool afc_on = rec && (millis() - s_open_ms) > 300u;    /* skip the squelch-open transient */
  const int N = s_ch_taps;
  if (s_xp >= N) s_xp = 0;
  for (int k = 0; k < nsamp; k++) {
    s_xi[s_xp] = s_xi[s_xp + N] = iq[2 * k];
    s_xq[s_xp] = s_xq[s_xp + N] = iq[2 * k + 1];
    s_xp = (s_xp + 1) % N;
    if ((s_ph ^= 1)) continue;                            /* every 2nd: 25 kHz */
    const float *xi = s_xi + s_xp, *xq = s_xq + s_xp;     /* oldest .. newest */
    float i = 0.0f, q = 0.0f;
    for (int t = 0; t < N; t++) { i += xi[t] * s_h[N - 1 - t]; q += xq[t] * s_h[N - 1 - t]; }
    pacc += i * i + q * q; pn++;
    float re = i * s_pi + q * s_pq, im = q * s_pi - i * s_pq;
    s_pi = i; s_pq = q;
    float hz = atan2f(im, re) * (FS_D / (2.0f * (float)M_PI));
    if (tone) tone_feed(hz);
    if (rec && afc_on) { bsum += hz; bn++; }
    /* the carrier offset off the audio before the +-5 kHz scaling: a radio 3 kHz
     * off plus 2.5 kHz deviation clipped (ID1 2026-12-10: SINAD 33 -> 22 dB at +3.2 kHz) */
    s_dc_hz += (hz - s_dc_hz) * (1.0f / 2500.0f);         /* ~100 ms */
    float v = (hz - s_dc_hz) * (32768.0f / 5000.0f);
    if (v > 32767.0f) v = 32767.0f; else if (v < -32767.0f) v = -32767.0f;
    if (na < (int)(sizeof aud / sizeof aud[0])) aud[na++] = (int16_t)v;
  }
  if (!pn) return;
  s_pdb = 10.0f * log10f(pacc / pn + 1e-3f);
  if (!s_floor_ok) { s_floor = s_pdb; s_floor_ok = true; }
  const menu_settings_t *m = M();
  float thr = s_floor + (float)m->par_sq;
  uint32_t now = millis();

  if (s_st == P_LISTEN) {
    if (s_ign) { if (s_pdb < thr - 3.0f) s_ign = false; return; }   /* ignored carrier still on */
    /* noise floor: follows a drop at once, creeps up ~2 dB/s (a long carrier
     * would pull it up - it is frozen while recording) */
    if (s_pdb < s_floor) s_floor += 0.3f * (s_pdb - s_floor); else s_floor += 0.01f;
    if (s_pdb > thr) {
      if (++s_above >= OPEN_BLK) {
        s_st = P_REC; s_rec_n = 0; s_open_ms = now; s_below_ms = 0; s_ck_sum = 0.0; s_ck_n = 0; s_noffs = 0; s_snr_sum = 0.0; s_snr_n = 0;
        dsp_restart(); tone_reset();
        PAR_OUT.printf("PARROT: open  %.1f dB (floor %.1f, +%ld)\n", (double)s_pdb, (double)s_floor, (long)m->par_sq);
      }
    } else s_above = 0;
    return;
  }
  /* P_REC */
  /* RX CTCSS and/or DCS set: either one present lets the transmission in */
  const bool gated = s_g_dhz || s_dcs_word, passed = (s_g_dhz && s_tone_seen) || (s_dcs_word && s_dcs_seen);
  if (gated && !passed && now - s_open_ms >= TONE_WAIT_MS) {
    if (s_g_dhz) PAR_OUT.printf("PARROT: no CTCSS %.1f Hz (%.0f Hz dev), ignored\n", s_g_dhz / 10.0, (double)s_tone_a);
    if (s_dcs_word) PAR_OUT.printf("PARROT: no DCS %s (best %d bit errors), ignored\n", menu_dcs_name((int)M()->par_drx), s_dcs_best);
    snprintf(s_last, sizeof s_last, s_g_dhz ? "no CTCSS, ignored" : "no DCS, ignored");
    s_st = P_LISTEN; s_ign = true; s_above = 0;
    return;
  }
  if (s_pdb > thr) { s_snr_sum += s_pdb - s_floor; s_snr_n++; }
  /* offset chunks: only blocks above the squelch; a fade throws the partial chunk away */
  if (bn) {
    if (s_pdb > thr) {
      s_ck_sum += bsum; s_ck_n += bn;
      if (s_ck_n >= OFF_CHUNK) {
        if (s_noffs < OFF_MAXCH) s_offs[s_noffs++] = (float)(s_ck_sum / s_ck_n);
        s_ck_sum = 0.0; s_ck_n = 0;
      }
    } else { s_ck_sum = 0.0; s_ck_n = 0; }
  }
  int k = nfm_dsp_run(s_dsp, aud, na, out, (int)(sizeof out / sizeof out[0]));
  int32_t lim = rec_max(), room = lim - s_rec_n;
  if (k > room) k = room;
  if (k > 0) { memcpy(s_rec + s_rec_n, out, sizeof(int16_t) * k); s_rec_n += k; }
  /* (the first ~100 ms of a recording carry the tracker settling: nfm_dsp's 300 Hz high-pass takes it) */
  if (s_pdb < thr - 3.0f) { if (!s_below_ms) s_below_ms = now; }
  else s_below_ms = 0;
  bool full = s_rec_n >= lim;
  if ((s_below_ms && now - s_below_ms >= CLOSE_MS) || full) {
    if (!full) { int32_t n = s_rec_n - TAIL_MS * 8; s_rec_n = n > 0 ? n : 0; }
    s_off_ok = s_noffs >= 5;                                 /* >= 0.86 s of carrier above the squelch */
    if (s_off_ok) {
      s_last_off = median_f(s_offs, s_noffs, &s_last_mad);
      if (s_dcs_word && s_dcs_seen) {                        /* the word's own DC: (ones - zeros) / 23 x ~500 Hz */
        int ones = __builtin_popcount(s_dcs_word & 0x7FFFFFu);
        s_last_off -= 500.0f * (float)(2 * ones - 23) / 23.0f;
      }
    }
    s_last_snr = s_snr_n ? (float)(s_snr_sum / s_snr_n) : 0.0f;
    PAR_OUT.printf("PARROT: close, %.1f s recorded%s, RX offset %s%+.0f Hz (median of %d, spread %.0f Hz), SNR %.0f dB, %.1f C\n",
                   s_rec_n / 8000.0, full ? " (time-out)" : "", s_off_ok ? "" : "(short) ", (double)(s_off_ok ? s_last_off : 0.0f),
                   s_noffs, (double)s_last_mad, (double)s_last_snr, (double)menu_temp());
    if (s_dcs_word) PAR_OUT.printf("PARROT: DCS %s %s (best %d bit errors)\n", menu_dcs_name((int)M()->par_drx),
                                   s_dcs_seen ? "OK" : "not seen", s_dcs_best);
    s_st = P_WAIT; s_t = now; s_above = 0;
    if (full) s_ign = true;                              /* time-out: wait for the carrier to drop */
  }
}

static bool id_due(uint32_t now)
{
  const menu_settings_t *m = M();
  if (m->par_id == 0) return false;
  if (m->par_idmin == 0 || !s_id_ever) return true;
  return now - s_last_id >= (uint32_t)m->par_idmin * 60000u;
}

static void add_id(uint32_t now)
{
  const menu_settings_t *m = M();
  if (m->par_id & 1) nfm_seq_morse(s_call, m->par_wpm, 800);
  if ((m->par_id & 2) && nfm_file_name((int)m->par_idfile - 1)) { if (m->par_id & 1) nfm_seq_silence(300); nfm_seq_file((int)m->par_idfile - 1); }
  s_last_id = now; s_id_ever = true;
}

/* after a transmission: the board trim.
 * CALIBRATE (a reference transmits: HackRF/SA44/TCXO radio): the measured offset
 * sets the effective trim in full and, with the FG23 die temperature, refines
 * the trim-vs-temperature slope (menu_trim_cal). Needs SNR >= 15 dB, spread <= 400 Hz.
 * AFC (optional, slow): clean transmissions (SNR >= 20 dB, spread <= 300 Hz) are
 * collected; 8 of them, their trimmed mean beyond 250 Hz moves the trim by 25 %,
 * at most 300 Hz, and the collection starts again. Different radios with different
 * offsets average out instead of pulling the trim back and forth; no sign flips.
 * Returns true for a calibration (answered in Morse, not replayed). */
static bool afc_update(void)
{
  const menu_settings_t *m = M();
  bool cal = s_cal_req;
  if (!s_off_ok) { if (cal) PAR_OUT.println("PARROT: calibrate - transmission too short, waiting"); return false; }
  const float off = s_last_off;
  const double to446 = (double)PMR_BASE_HZ / (double)parrot_hz(false);   /* trim is Hz at 446 MHz */
  if (cal) {
    if (s_last_snr < 15.0f || s_last_mad > 400.0f) {
      PAR_OUT.printf("PARROT: calibrate skipped - SNR %.0f dB, spread %.0f Hz (need 15 dB, 400 Hz); still waiting\n",
                     (double)s_last_snr, (double)s_last_mad);
      snprintf(s_last, sizeof s_last, "cal: signal not clean");
      return false;
    }
    long eff = lround((double)s_rx_trim_eff + (double)off * to446);
    if (eff > 20000) eff = 20000; else if (eff < -20000) eff = -20000;
    char lg[120];
    menu_trim_cal((int32_t)eff, menu_temp(), lg, sizeof lg);
    PAR_OUT.printf("PARROT: CALIBRATE offset %+.0f Hz -> effective trim %+ld -> %+ld Hz; %s\n",
                   (double)off, (long)s_rx_trim_eff, eff, lg);
    s_cal_done = eff - s_rx_trim_eff; s_cal_req = false; s_ring_n = 0;
    return true;
  }
  if (!m->par_afc) return false;
  if (s_last_snr < 20.0f || s_last_mad > 300.0f) return false;
  /* 8 clean transmissions, then their trimmed mean (min and max dropped): several radios with
   * different offsets average out (ID1 2026-12-10: a median of 5 from two radios at +-1.5 kHz
   * simply took the majority's +1.65 kHz) */
  s_ring[s_ring_n % 8] = off; s_ring_n++;
  int n = s_ring_n < 8 ? s_ring_n : 8;
  if (n < 8) { PAR_OUT.printf("PARROT: AFC %d/8 (%+.0f Hz)\n", n, (double)off); return false; }
  float lo = s_ring[0], hi = s_ring[0], sum = 0.0f;
  for (int i = 0; i < 8; i++) { sum += s_ring[i]; if (s_ring[i] < lo) lo = s_ring[i]; if (s_ring[i] > hi) hi = s_ring[i]; }
  float med = (sum - lo - hi) / 6.0f;
  if (fabsf(med) <= 250.0f) { PAR_OUT.printf("PARROT: AFC mean %+.0f Hz of 8: trim stays\n", (double)med); s_ring_n = 0; return false; }
  double step = 0.25 * med * to446;
  if (step > 300.0) step = 300.0; else if (step < -300.0) step = -300.0;
  long nt = lround((double)m->nfm_trim + step);
  if (nt > 20000) nt = 20000; else if (nt < -20000) nt = -20000;
  PAR_OUT.printf("PARROT: AFC mean %+.0f Hz of 8 -> trim %+ld -> %+ld Hz\n", (double)med, (long)m->nfm_trim, nt);
  menu_set_nfm_trim((int32_t)nt);
  s_ring_n = 0;
  return false;
}

void parrot_calibrate(void)
{
  if (!s_on) { PAR_OUT.println("PARROT: calibrate - switch the parrot on first"); snprintf(s_last, sizeof s_last, "cal: parrot is off"); return; }
  s_cal_req = true; PAR_OUT.println("PARROT: calibrate - transmit (>1 s) on the parrot frequency");
}
void parrot_cal_text(char *b, int n)
{
  if (!s_on) snprintf(b, n, "parrot off");
  else if (s_cal_req) snprintf(b, n, "TALK now");
  else if (s_cal_done != 0x7fffffff) snprintf(b, n, "done %+ld", s_cal_done);
  else snprintf(b, n, "[OK]");
}
float parrot_last_offset(bool *valid) { if (valid) *valid = s_off_ok; return s_last_off; }

/* echo: the reply on the received carrier (same frequency, clean enough, within 3 kHz) */
static bool key_tx(bool echo)
{
  const menu_settings_t *m = M();
  uint32_t f = trimmed(parrot_hz(true));
  if (echo && m->par_echo && !m->par_split && s_off_ok && s_last_snr >= 10.0f && fabsf(s_last_off) <= 4000.0f && s_rx_tuned_hz) {
    f = (uint32_t)((int64_t)s_rx_tuned_hz + (int64_t)lroundf(s_last_off));
    PAR_OUT.printf("PARROT: echo on the received carrier: %+ld Hz from our nominal\n", (long)((int64_t)f - (int64_t)trimmed(parrot_hz(true))));
  }
  return nfm_seq_start(false) && parrot_host_key(f, m->par_pwr, menu_ctcss_dhz((int)m->par_ctx), menu_dcs_word((int)m->par_dtx));
}

/* DTMF command in the recording? Builds the answer into the sequence.
 * returns false: not a command (replay the recording) */
static bool dtmf_command(uint32_t now)
{
  menu_settings_t *m = menu_settings_rw();
  if (m->par_pin <= 0) return false;
  char d[40];
  if (!dtmf_decode(s_rec, s_rec_n, d, sizeof d)) return false;
  PAR_OUT.printf("PARROT: DTMF \"%s\"\n", d);
  const char *p = strchr(d, '*');
  if (!p) return false;                                   /* digits without '*': ordinary traffic */
  char pin[8]; snprintf(pin, sizeof pin, "%04ld", (long)m->par_pin);
  const char *c = p + 1;
  char ans[24] = "ERR";
  bool ok = !strncmp(c, pin, 4);
  if (ok) {
    c += 4;
    switch (*c) {
      case '0': s_mute = true;  snprintf(ans, sizeof ans, "MUTE"); break;
      case '1': s_mute = false; snprintf(ans, sizeof ans, "ON"); break;
      case '2':
        if (c[1] >= '0' && c[1] <= '7') { m->par_pwr = -15 + 5 * (c[1] - '0'); if (m->par_pwr > MENU_PWR_MAX) m->par_pwr = MENU_PWR_MAX;
          menu_save(); snprintf(ans, sizeof ans, "P%s%ld", m->par_pwr < 0 ? "M" : "", labs((long)m->par_pwr)); }
        break;
      case '3': snprintf(ans, sizeof ans, "ID"); break;
      case '4': snprintf(ans, sizeof ans, "%s P%s%ld", s_mute ? "MUTE" : "ON", m->par_pwr < 0 ? "M" : "", labs((long)m->par_pwr)); break;
      default: break;
    }
  }
  PAR_OUT.printf("PARROT: command -> %s\n", ans);
  snprintf(s_last, sizeof s_last, "DTMF -> %s", ans);
  nfm_seq_clear();
  nfm_seq_silence(200);
  nfm_seq_morse(ans, m->par_wpm, 800);
  if (!strcmp(ans, "ID")) { nfm_seq_silence(300); add_id(now); }
  return true;
}

void parrot_tick(uint32_t now)
{
  if (!s_on) return;
  const menu_settings_t *m = M();
  static uint32_t dbg_ms = 0;
  if (s_dbg && now - dbg_ms >= 1000u) { dbg_ms = now; PAR_OUT.printf("PARROT: st %d  %.1f dB  floor %.1f\n", (int)s_st, (double)s_pdb, (double)s_floor); }
  switch (s_st) {
  case P_TUNE: {                                 /* the I/Q stream at 50 ksps on the RX channel */
    /* tune again after 2 s: leaving an on-chip mode ends in RMIQ, whose APRS
     * page tunes to 144.800 */
    static bool again = false;
    if (now - s_t < 2000u) { again = false; break; }
    if (!again) { again = true; rx_tune_host(); break; }
    if (now - s_t >= 3500u) { s_st = P_LISTEN; s_floor_ok = false; s_above = 0; PAR_OUT.println("PARROT: listening"); }
    break; }
  case P_WAIT: {
    if (now - s_t < (uint32_t)m->par_dly) break;
    if (s_rec_n < MIN_REC_MS * 8) {
      PAR_OUT.println("PARROT: too short, no reply"); snprintf(s_last, sizeof s_last, "too short"); s_st = P_LISTEN; break;
    }
    if (!parrot_host_tx_idle()) break;           /* someone else holds the transmitter */
    bool cal = afc_update();                     /* may correct the trim: the reply goes out on the new one */
    bool cmd = cal || dtmf_command(now);
    if (cal) {
      char t[24]; long o = lroundf(s_last_off);
      snprintf(t, sizeof t, "CAL %s%ld", o < 0 ? "M" : "", labs(o));
      nfm_seq_clear(); nfm_seq_silence(200); nfm_seq_morse(t, m->par_wpm, 800);
      snprintf(s_last, sizeof s_last, "cal: offset %+ld Hz, trim %+ld", o, (long)m->nfm_trim);
    }
    if (!cmd) {
      if (s_mute) { PAR_OUT.println("PARROT: muted, no reply"); snprintf(s_last, sizeof s_last, "muted, %.1f s heard", s_rec_n / 8000.0); s_st = P_LISTEN; break; }
      nfm_seq_clear();
      if (m->par_beep) { nfm_seq_tone(1000, 150, 3300); nfm_seq_silence(200); }
      nfm_seq_pcm(s_rec, s_rec_n);
      if (id_due(now)) { nfm_seq_silence(400); add_id(now); }
      snprintf(s_last, sizeof s_last, "reply %.1f s", s_rec_n / 8000.0);
    }
    if (key_tx(!cal)) { s_st = P_TX; s_t = now; PAR_OUT.printf("PARROT: %s\n", cmd ? "command answer" : s_last); }
    else { nfm_play_stop(); PAR_OUT.printf("PARROT: TX failed (%s)\n", nfm_play_err()); s_st = P_LISTEN; }
    break; }
  case P_TX:
    if (now - s_t > 3000u && parrot_host_tx_idle()) {
      s_st = P_REARM; s_t = now;
      rx_tune_host();                            /* back to RX: split, or an echo reply off our channel */
    }
    break;
  case P_REARM:
    if (now - s_t >= REARM_MS) { s_st = P_LISTEN; s_above = 0; s_floor_ok = false; PAR_OUT.println("PARROT: listening"); }
    break;
  case P_LISTEN:
    /* deaf: no 50 ksps I/Q for 4 s (someone retuned / changed the rate / the FG23
     * stalled) - tune again instead of "listening" to nothing */
    if ((int32_t)(now - s_feed_ms) > 4000) {
      PAR_OUT.println("PARROT: no 50 ksps I/Q for 4 s - tuning again");
      snprintf(s_last, sizeof s_last, "deaf: retuned");
      tune_rx(now);
      break;
    }
    /* the temperature-compensated trim moved > 150 Hz since the tuning: retune while quiet */
    if (s_above == 0 && now - s_t > 10000u && s_rx_tuned_hz &&
        labs((long)((int64_t)trimmed(parrot_hz(false)) - (int64_t)s_rx_tuned_hz)) > 150) {
      PAR_OUT.printf("PARROT: crystal temperature %.1f C: trim %+ld -> %+ld Hz, retuning\n",
                     (double)menu_temp(), (long)s_rx_trim_eff, (long)menu_trim_eff());
      tune_rx(now);
    }
    break;
  default: break;
  }
}

void parrot_status(char *b, int n)
{
  switch (s_st) {
  case P_OFF:    snprintf(b, n, "off"); break;
  case P_TUNE:   snprintf(b, n, "tuning"); break;
  case P_LISTEN: snprintf(b, n, s_cal_req ? "cal: talk" : s_mute ? "mute" : "listen"); break;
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

/* ---------------- web page http://<ip>:8081/parrot ---------------- */
static WebServer *s_srv = NULL;

static void w_int(String &h, const char *label, const char *name, long v, const char *note)
{
  char r[200];
  snprintf(r, sizeof r, "<tr><td>%s</td><td><input name=%s value='%ld' size=8></td><td>%s</td></tr>", label, name, v, note);
  h += r;
}
static void w_mhz(String &h, const char *label, const char *name, uint32_t hz, const char *note)
{
  char r[200];
  snprintf(r, sizeof r, "<tr><td>%s</td><td><input name=%s value='%.5f' size=10></td><td>%s</td></tr>", label, name, hz / 1e6, note);
  h += r;
}
static void w_sel(String &h, const char *label, const char *name, int v, int n, const char *(*opt)(int, char *, int))
{
  h += "<tr><td>"; h += label; h += "</td><td><select name="; h += name; h += ">";
  for (int i = 0; i < n; i++) {
    char o[24], r[64]; opt(i, o, sizeof o);
    snprintf(r, sizeof r, "<option value=%d%s>%s</option>", i, i == v ? " selected" : "", o); h += r;
  }
  h += "</select></td><td></td></tr>";
}
static const char *o_band(int i, char *b, int n) { snprintf(b, n, "%s", i ? "free frequency" : "PMR446"); return b; }
static const char *o_dcs(int i, char *b, int n) { snprintf(b, n, "%s", menu_dcs_name(i)); return b; }
static const char *o_ctcss(int i, char *b, int n) { int d = menu_ctcss_dhz(i); if (!d) snprintf(b, n, "off"); else snprintf(b, n, "%d  %d.%d Hz", i, d / 10, d % 10); return b; }
static const char *o_id(int i, char *b, int n) { static const char *const T[] = { "off", "Morse", "MP3", "Morse + MP3" }; snprintf(b, n, "%s", T[i & 3]); return b; }
static const char *o_onoff(int i, char *b, int n) { snprintf(b, n, "%s", i ? "on" : "off"); return b; }

static long argl(const char *n, long lo, long hi, long def)
{
  if (!s_srv->hasArg(n)) return def;
  long v = atol(s_srv->arg(n).c_str());
  return (v < lo || v > hi) ? def : v;
}
static int32_t arghz(const char *n, int32_t def)
{
  if (!s_srv->hasArg(n)) return def;
  double f = atof(s_srv->arg(n).c_str());
  if (f < 100.0 || f > 1000.0) return def;
  return (int32_t)lround(f * 1e6);
}

static void web_parrot(void)
{
  menu_settings_t *m = menu_settings_rw();
  char msg[48] = "";
  bool post = (s_srv->method() == HTTP_POST);
  bool auth = (m->par_pin <= 0) || (s_srv->hasArg("auth") && atol(s_srv->arg("auth").c_str()) == m->par_pin);
  if (s_srv->hasArg("save") && !post) snprintf(msg, sizeof msg, "use the form (POST)");
  else if (s_srv->hasArg("save") && !auth) snprintf(msg, sizeof msg, "wrong PIN - nothing changed");
  else if (s_srv->hasArg("save")) {
    m->par_band  = argl("band", 0, 1, m->par_band);
    m->par_ch    = argl("ch", 1, 16, m->par_ch);
    m->par_txhz  = arghz("tx", m->par_txhz);
    m->par_split = argl("split", 0, 1, m->par_split);
    m->par_rxhz  = arghz("rx", m->par_rxhz);
    m->par_pwr   = argl("pwr", -15, MENU_PWR_MAX, m->par_pwr);
    m->par_dtx   = argl("dtx", 0, MENU_DCS_N - 1, m->par_dtx);
    m->par_drx   = argl("drx", 0, MENU_DCS_N - 1, m->par_drx);
    m->par_ctx   = argl("ctx", 0, 38, m->par_ctx);
    m->par_crx   = argl("crx", 0, 38, m->par_crx);
    m->par_sq    = argl("sq", 3, 40, m->par_sq);
    m->par_tot   = argl("tot", 5, REC_MAX_S, m->par_tot);
    m->par_dly   = argl("dly", 200, 5000, m->par_dly);
    m->par_beep  = argl("beep", 0, 1, m->par_beep);
    m->par_id    = argl("id", 0, 3, m->par_id);
    m->par_idmin = argl("idmin", 0, 60, m->par_idmin);
    m->par_idfile= argl("idfile", 1, NFM_MAX_FILES, m->par_idfile);
    m->par_wpm   = argl("wpm", 5, 40, m->par_wpm);
    m->par_pin   = argl("pin", 0, 9999, m->par_pin);
    m->par_afc   = argl("afc", 0, 1, m->par_afc);
    m->par_echo  = argl("echo", 0, 1, m->par_echo);
    m->nfm_trim  = argl("trim", -20000, 20000, m->nfm_trim);
    if (s_srv->hasArg("call")) parrot_set_call(s_srv->arg("call").c_str());
    menu_save();
    bool on = argl("on", 0, 1, s_on ? 1 : 0) != 0;
    snprintf(msg, sizeof msg, "saved");
    if (on && !s_on && m->par_pin <= 0) snprintf(msg, sizeof msg, "saved - set a PIN (menu 5) to switch it on from here");
    else if (on != s_on) menu_host_parrot(on);
    else parrot_retune();
  }
  char st[24], lv[24]; parrot_status(st, sizeof st); parrot_level(lv, sizeof lv);
  String h; h.reserve(24000);                              /* 2 x 209 DCS options */
  h += F("<!doctype html><meta charset=utf-8><meta name=viewport content='width=device-width'>"
         "<title>ionos parrot</title><style>body{font:15px system-ui;margin:16px;max-width:720px}"
         "td{padding:3px 10px 3px 0;vertical-align:top}td:last-child{color:#666;font-size:13px}</style>"
         "<h2>Parrot (store-and-forward repeater)</h2>");
  char r[260];
  snprintf(r, sizeof r, "<p><b>%s</b> &nbsp; status: %s, level %s dB, RX %.5f / TX %.5f MHz, last: %s</p>",
           msg, s_on ? st : "off", lv, parrot_hz(false) / 1e6, parrot_hz(true) / 1e6, s_last[0] ? s_last : "-");
  h += r;
  h += "<form method=post action=/parrot><input type=hidden name=save value=1><table>";
  w_sel(h, "Parrot", "on", s_on ? 1 : 0, 2, o_onoff);
  snprintf(r, sizeof r, "<tr><td>Call</td><td><input name=call value='%s' size=10></td><td>Morse ID text</td></tr>", s_call); h += r;
  w_sel(h, "Band", "band", (int)m->par_band, 2, o_band);
  w_int(h, "PMR ch", "ch", m->par_ch, "1..16 (band PMR446)");
  w_mhz(h, "TX MHz", "tx", (uint32_t)m->par_txhz, "band free");
  w_sel(h, "Split RX", "split", (int)m->par_split, 2, o_onoff);
  w_mhz(h, "RX MHz", "rx", (uint32_t)m->par_rxhz, "split on: cross-band / split RX");
  w_int(h, "Power dBm", "pwr", m->par_pwr, "-15..12 (10 dBm radio board)");
  w_int(h, "Trim Hz", "trim", m->nfm_trim, "board carrier trim, Hz at 446 MHz (also menu 4)");
  w_sel(h, "AFC (slow)", "afc", (int)m->par_afc, 2, o_onoff);
  w_sel(h, "Echo", "echo", (int)m->par_echo, 2, o_onoff);
  snprintf(r, sizeof r, "<tr><td>Crystal</td><td>%.1f C</td><td>effective trim %+ld Hz; slope %+.1f Hz/C (learnt by Calibrate)</td></tr>",
           (double)menu_temp(), (long)menu_trim_eff(), m->trim_tcs / 10.0);
  h += r;
  w_sel(h, "CTCSS TX", "ctx", (int)m->par_ctx, 39, o_ctcss);
  w_sel(h, "CTCSS RX", "crx", (int)m->par_crx, 39, o_ctcss);
  w_sel(h, "DCS TX", "dtx", (int)m->par_dtx, MENU_DCS_N, o_dcs);
  w_sel(h, "DCS RX", "drx", (int)m->par_drx, MENU_DCS_N, o_dcs);
  w_int(h, "Squelch dB", "sq", m->par_sq, "above the noise floor, 3..40");
  w_int(h, "Max rec s", "tot", m->par_tot, "time-out 5..60");
  w_int(h, "Delay ms", "dly", m->par_dly, "after the carrier drops, 200..5000");
  w_sel(h, "Beep", "beep", (int)m->par_beep, 2, o_onoff);
  w_sel(h, "ID", "id", (int)m->par_id, 4, o_id);
  w_int(h, "ID every min", "idmin", m->par_idmin, "first reply, then at most every N min; 0 = every reply");
  w_int(h, "ID file #", "idfile", m->par_idfile, "MP3 number on the files page");
  w_int(h, "ID wpm", "wpm", m->par_wpm, "Morse speed");
  w_int(h, "DTMF PIN", "pin", m->par_pin, "0 = off; *PIN0# mute, *PIN1# on, *PIN2d# power -15+5d, *PIN3# ID, *PIN4# status");
  h += F("<tr><td><b>PIN</b></td><td><input name=auth type=password size=8></td><td>the DTMF PIN; needed to save when one is set</td></tr>"
         "</table><p><input type=submit value=Save></p></form>"
         "<p>TX is allowed only in 144-146 MHz, 430-440 MHz and PMR446.</p><p><a href=/>MP3 files</a></p>");
  s_srv->send(200, "text/html", h);
}

static void web_reg(void *srv)
{
  s_srv = (WebServer *)srv;
  s_srv->on("/parrot", HTTP_GET, web_parrot);
  s_srv->on("/parrot", HTTP_POST, web_parrot);
}
