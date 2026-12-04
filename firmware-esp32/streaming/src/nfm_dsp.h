/* SPDX-License-Identifier: MIT
 *
 * nfm_dsp.h - audio conditioning for the FG23 NBFM transmitter (ESP32 side)
 *   Copyright (c) 2026 Zoltan Doczi HA7DCD
 *
 * The C twin of tools/pmr_tx.py's Chain, for audio that lives on the ESP
 * (MP3 files on LittleFS):
 *
 *   mono PCM @ fs_in -> windowed-sinc resampler to 8 kHz (flat to 3.2 kHz,
 *   >= 70 dB down from 4.8 kHz, i.e. everything that could alias into the
 *   voice band) -> linear-phase FIR 300..3000 Hz with the FG23's 4x linear
 *   interpolation (sinc^2(f / 8 kHz)) pre-compensated -> 750 us
 *   pre-emphasis (unity at 1 kHz) -> drive -> peak limiter (0.9, fast
 *   attack, 1 s release) -> 14-bit samples for the 'N2' link format.
 *
 * Plain C, no ESP dependencies: the same file is tested on a PC
 * (tools/nfm_dsp_test.c) against the Python chain.
 */
#ifndef NFM_DSP_H
#define NFM_DSP_H
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define NFM_FS_OUT   8000
#define NFM_BP_TAPS  255

typedef struct {
  uint32_t fs_in;
  /* resampler */
  int      L;              /* kernel half length, input samples */
  int      P;              /* phases per input sample */
  float   *kern;           /* 2*L*P + 2 entries */
  double   step;           /* fs_in / 8000 */
  double   t;              /* position of the next output sample in 'buf' */
  float   *buf;            /* input history + new samples */
  int      nbuf, cap;
  int      passthru;       /* fs_in == 8000 */
  /* 8 kHz band-pass */
  float    bp[NFM_BP_TAPS];
  float    bph[2 * NFM_BP_TAPS];   /* circular history, doubled for a linear dot product */
  int      bpi;
  /* pre-emphasis, limiter */
  float    pa, pg, px, drive, env, rel;
} nfm_dsp_t;

/* Returns 0 on success. drive_db: gain in front of the limiter (pmr_tx.py: 6). */
int  nfm_dsp_init(nfm_dsp_t *d, uint32_t fs_in, float drive_db);
/* preemph 0: no 750 us pre-emphasis (audio that is pre-emphasised already,
 * e.g. an FM discriminator output re-transmitted by the parrot) */
int  nfm_dsp_init2(nfm_dsp_t *d, uint32_t fs_in, float drive_db, int preemph);
void nfm_dsp_free(nfm_dsp_t *d);
/* Feed n mono samples (int16 scale), get up to max 8 kHz output samples
 * as 14-bit values (-8191..8191). Returns the number written. n must be
 * <= 2304 per call (one MP3 frame). */
int  nfm_dsp_run(nfm_dsp_t *d, const int16_t *in, int n, int16_t *out, int max);
/* 14-bit sample -> the two link bytes (high 7 | 0x80, low 7). */
static inline void nfm_enc14(int16_t v, uint8_t *b)
{
  uint16_t u = (uint16_t)v & 0x3FFFu;
  b[0] = (uint8_t)(0x80u | (u >> 7));
  b[1] = (uint8_t)(u & 0x7Fu);
}

#ifdef __cplusplus
}
#endif
#endif
