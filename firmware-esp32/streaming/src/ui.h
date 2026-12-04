/* SPDX-License-Identifier: MIT
 *
 * ui.h — button + menu state machine on the ESP32-S3
 *   Copyright (c) 2026 Zoltan Doczi HA7DCD
 *
 * ================== PAGES ARE VIEWS ==================
 *
 *   PAGE          - what is on the display. LEFT/RIGHT page; an incoming
 *                   packet flashes its page forward; after inactivity it
 *                   returns to STATUS (a demod page paged to by hand stays).
 *   MODE          - which demodulator runs: NOT the UI's. It follows the
 *                   operating mode (opmode.h: menu 3 RADIO MODE, menu 5
 *                   PARROT, console). Paging never retunes the radio.
 *
 * ================== THE BUTTONS ==================
 *
 *   OK            - menu.     LEFT / RIGHT - page.     BACK - STATUS page.
 *   long BACK     - stop every transmission, parrot off, I/Q SDR (panic).
 *
 * On the Heltec V3 the single PRG button (GPIO0) pages; long = panic.
 *
 * ================== EXTENDING ==================
 *
 * For a new demodulator: add an enum among UI_PAGE_*, a row in the table
 * in ui.cpp, and handle it in two places in main.cpp (feed + drawing).
 * The table is the SINGLE source of truth about what exists — the names,
 * the ready/not-ready state and the order all come from there.
 */

#ifndef UI_H
#define UI_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
  UI_PAGE_STATUS = 0,   /* network, IP, ports — the start-up screen */
  UI_PAGE_RF,           /* PHYSICAL parameters: frequency, band, rate */
  UI_PAGE_SDR,          /* stream statistics */
  UI_PAGE_SCAN,         /* dithered spectrum + waterfall (SPECLINE) */
  UI_PAGE_APRS,         /* AFSK1200 iGate */
  UI_PAGE_CW,           /* CW Morse decoder */
  UI_PAGE_AIS,          /* AIS ship tracking, channel A (161.975) */
  UI_PAGE_WSPR,         /* future */
  UI_PAGE_FT8,          /* future */
  UI_PAGE_COUNT
} ui_page_t;

/* 2 m APRS channel (IARU Region 1). Same value as TUNE_BASE_KHZ in the FG23
 * firmware; the APRS mode tunes it on entry, so the menu NVS cannot leave
 * the decoder on another band. */
#define UI_APRS_KHZ  144800u

void ui_init(void);
/* Show a page (opmode: the new mode's page after a mode change). */
void ui_show(ui_page_t p);
void ui_ladder_diag(void);   /* console U: button ladder mV (ionos-sdr-mini) */

/* From the main loop, every iteration. Handles the button and the idle
 * return. Non-blocking. */
void ui_tick(uint32_t now_ms);

/* The currently visible page. */
ui_page_t ui_page(void);

/* The RUNNING demodulator, from the operating mode (opmode.h). UI_PAGE_STATUS = none. */
ui_page_t ui_mode(void);

/* Whether this demodulator is implemented, or only a placeholder. */
bool ui_page_ready(ui_page_t p);

/* Page name for the header. */
const char *ui_page_name(ui_page_t p);

/* On an external event, jump forward to a page and hold it for hold_ms
 * (e.g. a received APRS packet). Only acts if the given mode is running. */
void ui_flash(ui_page_t p, uint32_t hold_ms);

/* Does the display need a refresh? (a page change happened) */
bool ui_dirty(void);
void ui_clear_dirty(void);

#endif /* UI_H */