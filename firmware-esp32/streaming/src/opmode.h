/* SPDX-License-Identifier: MIT
 *
 * opmode.h - THE operating mode of the ionos-mini: one source of truth for
 * "what is the radio doing", read by both displays, the menu and the console.
 *   Copyright (c) 2026 Zoltan Doczi HA7DCD
 *
 *   OP_IQ         I/Q SDR: waterfall, rtl_tcp/SpyServer; menu 6 frequency + rate
 *   OP_APRS       I/Q at 144.800, AFSK1200 iGate on the ESP
 *   OP_CW         I/Q on the menu 6 frequency, CW decoder on the ESP
 *   OP_AIS_IQ     I/Q at 161.975/162.000, AIS on the ESP (AISIQ2: dual A+B)
 *   OP_AIS_CHIP   the FG23 decodes AIS itself (no I/Q)
 *   OP_ADSB_CHIP  the FG23 Mode S monitor on 1090 MHz (no I/Q)
 *   OP_PARROT     I/Q on the parrot RX frequency, store-and-forward repeater
 * A transmission (NFM file, PC audio, the parrot's reply) is an overlay on the
 * mode: during it the displays show "TX <MHz> <dBm>"; afterwards the mode's own
 * frequency and rate are put back.
 *
 * The only way in: op_request(). The mode (except PARROT, which is never
 * stored: a receiver that transmits by itself is switched on by hand) is kept
 * in NVS and restored at boot. The buttons LEFT/RIGHT only page the views;
 * the mode changes from the menu (3 RADIO MODE, 5 PARROT), the console (OP,
 * RXMODE, APRSGO, AISGO, PARROT) or the parrot web page. Long BACK = stop
 * every transmission, parrot off, back to I/Q SDR.
 */
#ifndef OPMODE_H
#define OPMODE_H
#include <stdint.h>
#include <stdbool.h>

typedef enum {
  OP_IQ = 0, OP_APRS, OP_CW, OP_AIS_IQ, OP_AIS_CHIP, OP_ADSB_CHIP, OP_PARROT, OP_N
} op_mode_t;
#define OP_STORED_N 6          /* the modes the menu / NVS can hold (no PARROT) */

#ifdef __cplusplus
extern "C" {
#endif
op_mode_t   op_mode(void);
const char *op_name(op_mode_t m);      /* "I/Q SDR", "APRS iGate", ... (menu) */
const char *op_tag(op_mode_t m);       /* "SDR", "APRS", "PARROT" ... (OLED tag) */
bool        op_request(op_mode_t m, const char *src);   /* false: refused (reason on the console) */
void        op_request_later(op_mode_t m, uint32_t delay_ms);   /* menu enum: debounced */
void        op_reapply(void);          /* menu 6 frequency / rate changed: re-tune if the mode uses them */
void        op_panic(const char *src); /* long BACK: every TX off, parrot off, I/Q SDR */
bool        op_tx(void);               /* a transmission is on (or being keyed / released) */
bool        op_tx_allowed(uint32_t hz);/* 144-146, 430-440 MHz (amateur), 446.0-446.2 (PMR446) */
/* the live state in one line for a header: "PARROT 446.0063 listen", "TX 446.0063 -15dBm", "APRS 144.800" */
void        op_label(char *b, int n, uint16_t *rgb565);
uint32_t    op_khz(void);              /* what the radio is tuned to now (kHz), 0 = unknown */
#ifdef __cplusplus
}
#endif
#endif
