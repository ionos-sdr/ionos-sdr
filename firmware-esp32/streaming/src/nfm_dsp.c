/* SPDX-License-Identifier: MIT
 *
 * nfm_dsp.c - see nfm_dsp.h
 *   Copyright (c) 2026 Zoltan Doczi HA7DCD
 */
#include "nfm_dsp.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifdef ESP_PLATFORM
#include "esp_heap_caps.h"
static void *nfm_alloc(size_t n)
{
  void *p = heap_caps_malloc(n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  return p ? p : malloc(n);
}
#else
static void *nfm_alloc(size_t n) { return malloc(n); }
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define RS_ATT_DB   70.0     /* resampler stop-band */
#define RS_PASS_HZ  3200.0   /* flat up to here ... */
#define RS_STOP_HZ  4800.0   /* ... and >= RS_ATT_DB down from here (aliases land >= 3.2 kHz) */
#define RS_PHASES   64       /* + linear interpolation between phases */
#define RS_CHUNK    2304     /* max input per nfm_dsp_run call */

static float bessel_i0(float x)
{
  float s = 1.0f, t = 1.0f;
  for (int k = 1; k < 30; k++) { t *= (x / (2.0f * k)) * (x / (2.0f * k)); s += t; if (t < 1e-7f * s) break; }
  return s;
}

/* 300..3000 Hz band-pass at 8 kHz by frequency sampling, cosine edges
 * 240-290 and 3000-3200 Hz (67-240 Hz stays free for CTCSS), divided by
 * the FG23 interpolator's sinc^2(f / 8000); Blackman window. Same target
 * as fir_design() in pmr_tx.py. */
#ifdef NFM_DSP_DESIGN
int nfm_bp_design(float *h, int ntaps)
{
  const int nf = 4096;
  const double fs = NFM_FS_OUT;
  float *D = (float *)nfm_alloc(sizeof(float) * (nf / 2 + 1));   /* 8 KB, only during init */
  if (!D) return -1;
  for (int k = 0; k <= nf / 2; k++) {
    double f = k * fs / nf, d;
    if (f < 240.0 || f > 3200.0) d = 0.0;
    else if (f < 290.0) d = 0.5 - 0.5 * cos(M_PI * (f - 240.0) / 50.0);
    else if (f > 3000.0) d = 1.0 - (0.5 - 0.5 * cos(M_PI * (f - 3000.0) / 200.0));
    else d = 1.0;
    double x = M_PI * f / fs;
    double sc = (f > 0.0) ? sin(x) / x : 1.0;
    D[k] = (float)(d / (sc * sc));
  }
  int c = ntaps / 2;
  for (int n = 0; n < ntaps; n++) {
    double s = D[0], m = n - c;
    for (int k = 1; k < nf / 2; k++) s += 2.0 * D[k] * cos(2.0 * M_PI * k * m / nf);
    s += D[nf / 2] * cos(M_PI * m);
    double w = 0.42 - 0.5 * cos(2.0 * M_PI * n / (ntaps - 1)) + 0.08 * cos(4.0 * M_PI * n / (ntaps - 1));
    h[n] = (float)(s / nf * w);
  }
  free(D);
  return 0;
}
#else
#include "nfm_bp_taps.h"
#endif

int nfm_dsp_init(nfm_dsp_t *d, uint32_t fs_in, float drive_db) { return nfm_dsp_init2(d, fs_in, drive_db, 1); }

int nfm_dsp_init2(nfm_dsp_t *d, uint32_t fs_in, float drive_db, int preemph)
{
  memset(d, 0, sizeof *d);
  if (fs_in < 8000 || fs_in > 48000) return -1;
  d->fs_in = fs_in;
  d->passthru = (fs_in == NFM_FS_OUT);
  d->step = (double)fs_in / NFM_FS_OUT;
  if (!d->passthru) {
    /* Kaiser design: N = (A - 8) / (2.285 dw) */
    double dw = 2.0 * M_PI * (RS_STOP_HZ - RS_PASS_HZ) / fs_in;
    int L = (int)ceil((RS_ATT_DB - 8.0) / (2.285 * dw) / 2.0) + 1;
    double beta = 0.1102 * (RS_ATT_DB - 8.7);
    double fc = 0.5 * (RS_PASS_HZ + RS_STOP_HZ) / fs_in;     /* cycles per input sample */
    d->L = L; d->P = RS_PHASES;
    int nk = 2 * L * RS_PHASES + 2;
    d->kern = (float *)nfm_alloc(sizeof(float) * nk);
    d->cap = RS_CHUNK + 2 * L + 8;
    d->buf = (float *)nfm_alloc(sizeof(float) * d->cap);
    if (!d->kern || !d->buf) { nfm_dsp_free(d); return -2; }
    /* single precision: the ESP32-S3 FPU has no double */
    const float i0b = bessel_i0((float)beta), fcf = (float)fc, pi = (float)M_PI;
    for (int m = 0; m < nk; m++) {
      float tau = (float)m / RS_PHASES - L;                  /* input samples */
      float r = tau / L, w = (fabsf(r) <= 1.0f) ? bessel_i0((float)beta * sqrtf(1.0f - r * r)) / i0b : 0.0f;
      float x = 2.0f * fcf * tau;
      float s = (fabsf(x) < 1e-6f) ? 1.0f : sinf(pi * x) / (pi * x);
      d->kern[m] = 2.0f * fcf * s * w;
    }
    /* history: 2L-1 zeros in front so the first output has a full window */
    d->nbuf = 2 * L - 1;
    for (int i = 0; i < d->nbuf; i++) d->buf[i] = 0.0f;
    d->t = L - 1;
  }
#ifdef NFM_DSP_DESIGN
  if (nfm_bp_design(d->bp, NFM_BP_TAPS)) { nfm_dsp_free(d); return -2; }
#else
  memcpy(d->bp, NFM_BP, sizeof d->bp);
#endif
  double a = exp(-1.0 / (750e-6 * NFM_FS_OUT));
  double re = 1.0 - a * cos(2.0 * M_PI * 1000.0 / NFM_FS_OUT), im = a * sin(2.0 * M_PI * 1000.0 / NFM_FS_OUT);
  d->pa = preemph ? (float)a : 0.0f;                 /* 0: flat (already pre-emphasised audio, parrot) */
  d->pg = preemph ? (float)(1.0 / sqrt(re * re + im * im)) : 1.0f;
  d->drive = powf(10.0f, drive_db / 20.0f);
  d->env = 1e-3f;
  d->rel = expf(-1.0f / NFM_FS_OUT);
  return 0;
}

void nfm_dsp_free(nfm_dsp_t *d)
{
  free(d->kern); free(d->buf);      /* heap_caps_malloc'd blocks go back through free() too */
  d->kern = NULL; d->buf = NULL;
}

/* one 8 kHz sample through band-pass, pre-emphasis, drive and limiter */
static int16_t post(nfm_dsp_t *d, float x)
{
  d->bph[d->bpi] = x; d->bph[d->bpi + NFM_BP_TAPS] = x;
  d->bpi = (d->bpi + 1) % NFM_BP_TAPS;
  const float *h = d->bph + d->bpi;           /* oldest .. newest */
  float y = 0.0f;
  for (int k = 0; k < NFM_BP_TAPS; k++) y += h[k] * d->bp[NFM_BP_TAPS - 1 - k];
  float v = (y - d->pa * d->px) * d->pg * d->drive;
  d->px = y;
  float a = fabsf(v);
  d->env = (a > d->env) ? a : d->env * d->rel + (1.0f - d->rel) * a;
  if (d->env > 0.9f) v *= 0.9f / d->env;
  int s = (int)lrintf(v * 8191.0f);
  if (s > 8191) s = 8191; else if (s < -8191) s = -8191;
  return (int16_t)s;
}

int nfm_dsp_run(nfm_dsp_t *d, const int16_t *in, int n, int16_t *out, int max)
{
  int no = 0;
  if (n > RS_CHUNK) n = RS_CHUNK;
  if (d->passthru) {
    for (int i = 0; i < n && no < max; i++) out[no++] = post(d, in[i] * (1.0f / 32768.0f));
    return no;
  }
  for (int i = 0; i < n; i++) d->buf[d->nbuf++] = in[i] * (1.0f / 32768.0f);
  const int L = d->L, P = d->P;
  /* output at t needs buf[floor(t) - L + 1 .. floor(t) + L] */
  while (no < max) {
    int it = (int)d->t;
    if (it + L >= d->nbuf) break;
    double fr = d->t - it;
    float fp = (float)(fr * P);
    int m0 = (int)fp; float w = fp - m0;
    const float *x = d->buf + it - L + 1;
    float acc = 0.0f;
    for (int i = 0; i < 2 * L; i++) {
      int m = (2 * L - 1 - i) * P + m0;
      acc += x[i] * (d->kern[m] + w * (d->kern[m + 1] - d->kern[m]));
    }
    out[no++] = post(d, acc);
    d->t += d->step;
  }
  /* drop what no later output can reach, keep 2L-1 samples of history */
  int keep_from = (int)d->t - L + 1;
  if (keep_from > 0) {
    memmove(d->buf, d->buf + keep_from, sizeof(float) * (d->nbuf - keep_from));
    d->nbuf -= keep_from; d->t -= keep_from;
  }
  return no;
}
