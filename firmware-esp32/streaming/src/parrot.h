/* SPDX-License-Identifier: MIT
 *
 * parrot.h - PMR446 "parrot": simplex store-and-forward repeater for lab tests
 *   Copyright (c) 2026 Zoltan Doczi HA7DCD
 *
 * Listens on the NFM TX channel (menu 4: PMR ch + trim, power, CTCSS) with
 * the FG23 in I/Q mode (50 ksps). When a carrier opens the squelch the
 * demodulated audio is recorded (8 kHz, ready for the 'N2' link, up to
 * 60 s); when it drops, after 0.6 s: courtesy beep -> the recording ->
 * an ID (Morse and/or an MP3 from the NFM files) when due. Then it listens
 * again.
 *
 *   RX: I/Q 50 ksps -> 7 kHz channel FIR, /2 -> FM discriminator (Hz)
 *       -> nfm_dsp (25 kHz in, no pre-emphasis: the sender's is still on
 *       it, 300-3000 Hz band-pass drops its CTCSS) -> 8 kHz 14-bit
 *       the received deviation maps 1:1 to ours (8191 = 2.5 kHz).
 *   Squelch: channel power against a tracked noise floor (+N dB, menu).
 *
 * Off at every boot: a receiver that transmits by itself is switched on by
 * hand (menu 5 / console PARROT 1).
 */
#ifndef PARROT_H
#define PARROT_H
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif
void parrot_init(void);
void parrot_enable(bool on);
bool parrot_on(void);
void parrot_feed(const int16_t *iq, int nsamp, uint32_t sps);   /* every I/Q block */
void parrot_tick(uint32_t now_ms);
void parrot_status(char *b, int n);                              /* "listen", "rec 3.2 s", "TX" */
void parrot_level(char *b, int n);                               /* "-62/-78" power / floor, dB */
void parrot_set_call(const char *call);                          /* NVS */
const char *parrot_call(void);
void parrot_debug(bool on);                                      /* console PARDBG: level lines */

/* ---- implemented by main.cpp ---- */
bool parrot_host_key(void);      /* the nfm_seq is loaded: key the TX on the NFM settings (no I/Q->A0 prep) */
bool parrot_host_tx_idle(void);  /* no TX of any kind, link free */
void parrot_host_tune(void);     /* FG23: I/Q, 50 ksps, the NFM channel (+ trim) */
#ifdef __cplusplus
}
#endif
#endif
