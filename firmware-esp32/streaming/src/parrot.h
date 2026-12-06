/* SPDX-License-Identifier: MIT
 *
 * parrot.h - "parrot": store-and-forward (simplex or cross-band) repeater for lab tests
 *   Copyright (c) 2026 Zoltan Doczi HA7DCD
 *
 * Settings: menu 5 PARROT, the web page http://<ip>:8081/parrot, console.
 *   RX: the FG23 in I/Q mode (50 ksps) on the RX frequency (= TX unless
 *       "Split RX"); TX: PMR446 channel or a free frequency, own power and
 *       CTCSS. The board's carrier trim (menu 4, Hz at 446 MHz) is scaled to
 *       both frequencies (it is a reference-crystal error, ppm).
 *   When a carrier opens the squelch (and the RX CTCSS, if set, is present)
 *   the demodulated audio is recorded (8 kHz, up to "Max rec s"); when it
 *   drops, after "Delay ms": courtesy beep -> the recording -> an ID when due.
 *   ID: on the first reply, then when "ID every" minutes have passed since
 *   the last one (0 = on every reply); Morse (call, "ID wpm") and/or an MP3.
 *
 *   DTMF remote control (when "DTMF PIN" is not 0): a recording that holds
 *   *<PIN><cmd># is not replayed; the command is run and answered in Morse.
 *     0 mute (listen for commands only)   1 unmute
 *     2<d> power -15 + 5*d dBm (d 0..7)    3 ID now
 *     4 status                              (wrong PIN / unknown: "ERR")
 *
 *   RX DSP: I/Q 50 ksps -> 7 kHz channel FIR, /2 -> FM discriminator (Hz)
 *       -> nfm_dsp (25 kHz in, no pre-emphasis: the sender's is still on it,
 *       300-3000 Hz band-pass drops its CTCSS) -> 8 kHz 14-bit; the received
 *       deviation maps 1:1 to ours (8191 = 2.5 kHz).
 *   CTCSS RX: the discriminator output, 2x moving average + /25 -> 1 kHz,
 *       Goertzel 0.5 s blocks at the tone and +-6 Hz.
 *   DCS RX (code squelch, 104 codes N/I): the same 1 kHz stream, DC removed,
 *       8 bit-clock phases at 134.4 bit/s, the last 23 bits vs the Golay word
 *       (<= 2 errors), two words in a row. CTCSS or DCS present opens the gate.
 *   DCS TX: the FG23 adds it ('Nx<word>', +-500 Hz, NRZ ~300 Hz shaped) and
 *       sends the 134.4 Hz turn-off code for 200 ms at the end; it replaces CTCSS TX.
 *   Measured on ID1 2026-12-06 (HackRF #1): D023N 0 bit errors down to the
 *       squelch limit (~9 dB SINAD); 023I / 047N / no code ignored.
 *
 * Off at every boot: a receiver that transmits by itself is switched on by
 * hand (menu 5 / console PARROT 1 / web).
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
void parrot_retune(void);                                        /* RF settings changed */
void parrot_feed(const int16_t *iq, int nsamp, uint32_t sps);   /* every I/Q block */
void parrot_tick(uint32_t now_ms);
void parrot_status(char *b, int n);                              /* "listen", "rec 3.2 s", "TX" */
void parrot_level(char *b, int n);                               /* "-62/-78" power / floor, dB */
void parrot_set_call(const char *call);                          /* NVS */
const char *parrot_call(void);
void parrot_debug(bool on);                                      /* console PARDBG: level lines */
void parrot_set_ch(int cutoff_hz, int taps);                     /* console PARSET chbw / chtaps (0 = keep) */
uint32_t parrot_hz(bool tx);                                     /* nominal (no trim) */
void parrot_cal_text(char *b, int n);                            /* menu: "[OK]", "TALK now", "done -1496" */
void parrot_calibrate(void);                                     /* the next transmission (>0.8 s) sets the trim */
float parrot_last_offset(bool *valid);                           /* Hz, the last transmission's carrier vs our LO */

/* ---- implemented by main.cpp ---- */
bool parrot_host_key(uint32_t hz, long dbm, long ctcss_dhz, uint32_t dcs);   /* the nfm_seq is loaded: key the TX (no I/Q->A0 prep); dcs = Golay word, 0 off */
bool parrot_host_tx_idle(void);                                  /* no TX of any kind, link free */
void parrot_host_tune(uint32_t hz);                              /* FG23: I/Q, 50 ksps, this frequency */
#ifdef __cplusplus
}
#endif
#endif
