/* SPDX-License-Identifier: MIT
 *
 * menu.h - on-screen menu of the ionos-sdr-mini (TFT + 7-button pad)
 *   Copyright (c) 2026 Zoltan Doczi HA7DCD
 *
 * A small, static menu engine: a tree of items (sub-menu, info page, action,
 * enum, integer, bool), drawn into the waterfall area of the ILI9341 while
 * the header stays. Navigation: UP/DOWN = move, OK = enter / toggle / start
 * editing, LEFT/RIGHT = change a value, BACK = up one level (closes the
 * menu from the top level). 30 s without a key closes it.
 *
 * Settings live in NVS (namespace "ionos"); the host side of the device
 * (tuning, cmdlink, stats) is reached through the menu_host_* functions,
 * which main.cpp implements (C linkage, like rtl_pending_set).
 *
 * UI-M1 of claude/ionos-mini-menu-uzemmodok-host-milestones-2026-11-03.md.
 */
#ifndef MENU_H
#define MENU_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* key codes, same order as the ladder decoder in ui.cpp */
typedef enum { MK_NONE = 0, MK_BACK, MK_OK, MK_SPARE, MK_UP, MK_DOWN, MK_LEFT, MK_RIGHT } menu_key_t;

/* persistent settings (NVS) */
typedef struct {
  int32_t mode;          /* 0 = standalone decoder, 1 = USB host */
  int32_t decim_idx;     /* index into MENU_DECIM[] */
  int32_t freq_khz;      /* last tuned frequency */
  int32_t led_bright;    /* WS2812 peak brightness 0..255 (0 = off) */
  int32_t fft_idx;       /* 0 = 1024, 1 = 2048 */
  int32_t bl_pct;        /* backlight % (reserved, UI-M5) */
  int32_t rx_mode;       /* operating mode at boot, opmode.h order 0..5 (NVS "opm") */
  int32_t adsb_thr;      /* FG23 Mode S monitor threshold (AM<thr>) */
  int32_t nfm_file;      /* NFM TX: file number, 1-based, in nfm_play's alphabetical list */
  int32_t nfm_ch;        /* PMR446 channel 1..16 */
  int32_t nfm_pwr;       /* dBm, -40 (FG23 minimum) .. 20 */
  int32_t nfm_ctcss;     /* index into the CTCSS table, 0 = off */
  int32_t nfm_rep;       /* repeat the file (2 s gap, carrier stays) */
  int32_t nfm_trim;      /* NFM TX carrier trim, Hz, per board (ID2 2026-12-04: -4.9 kHz @446 MHz -> +4900) */
  int32_t par_sq;        /* parrot squelch: dB above the tracked noise floor */
  int32_t par_beep;      /* parrot: courtesy beep before the replay */
  int32_t par_id;        /* parrot ID: 0 off, 1 Morse, 2 MP3, 3 both */
  int32_t par_idfile;    /* parrot ID MP3: NFM file number */
  int32_t par_idmin;     /* parrot ID at most every N minutes, 0 = with every reply */
  int32_t par_band;      /* parrot TX: 0 PMR446 channel, 1 free frequency */
  int32_t par_ch;        /* PMR446 channel 1..16 */
  int32_t par_txhz;      /* free TX frequency, Hz */
  int32_t par_split;     /* 1: RX on par_rxhz (split / cross-band) */
  int32_t par_rxhz;      /* RX frequency, Hz (split) */
  int32_t par_pwr;       /* parrot TX dBm -15..20 */
  int32_t par_ctx;       /* CTCSS TX, table index (0 off) */
  int32_t par_crx;       /* CTCSS RX tone squelch, table index (0 = carrier squelch) */
  int32_t par_tot;       /* max recording, s (time-out) */
  int32_t par_dly;       /* reply delay after the carrier drops, ms */
  int32_t par_wpm;       /* Morse ID speed */
  int32_t par_pin;       /* DTMF remote control PIN, 0 = off */
  int32_t par_afc;       /* parrot AFC: correct the board trim from each received carrier */
  int32_t touch_en;      /* resistive touch on (default off: a damp bag on the panel taps by itself) */
  int32_t par_dtx;       /* DCS TX: 0 off, 1..104 code N, 105..208 code I (menu_dcs_word) */
  int32_t par_drx;       /* DCS RX code squelch, same index */
  int32_t rx_path;       /* per board: FG23 RX on SUBG_I0 (0) or SUBG_I1 (1, ID1 after the 2026-12-07 rework); TX always path 0 */
  int32_t par_echo;      /* parrot: reply on the received carrier (default on) */
  int32_t trim_tcs;      /* per board: trim slope, 0.1 Hz (at 446 MHz) per deg C of the FG23 die, learnt by Calibrate */
  int32_t trim_tref;     /* per board: FG23 die temperature of nfm_trim, 0.01 C; MENU_TREF_NONE = not known */
} menu_settings_t;
#define MENU_TREF_NONE (-100000)

int32_t menu_trim_eff(void);           /* nfm_trim + slope x (T - tref): what tuning uses */
void    menu_set_temp(float c);        /* FG23 die temperature (main.cpp polls it over SWD) */
float   menu_temp(void);               /* NAN = unknown */
void    menu_trim_cal(int32_t eff, float c, char *log, int n);   /* a calibration: eff trim measured at c */

/* TX power ceiling: the BRD4265B is the 10 dBm radio board (ID2, SA44B
 * 2026-12-04: +10.6 dBm at a 10 dBm request, saturating ~12 dBm above it) */
#define MENU_PWR_MAX 12
#define MENU_DCS_N   209                               /* 0 off + 104 N + 104 I */

void menu_set_nfm_trim(int32_t hz);    /* console NFMTRIM: set + save */
menu_settings_t *menu_settings_rw(void);  /* web page / DTMF: change, then menu_save() */
void menu_save(void);
void menu_set_op(int m);              /* opmode: the boot mode (NVS, saved 2 s later) */

extern const int32_t MENU_DECIM[];     /* 2,4,8,16,32 */
extern const int     MENU_DECIM_N;

void menu_init(void);                  /* loads NVS, applies nothing yet */
void menu_apply_boot(void);            /* applies the stored settings once the chain runs */
bool menu_is_open(void);
void menu_open(void);
void menu_close(void);
void menu_key(menu_key_t k, uint32_t now_ms);
void menu_tick(uint32_t now_ms);       /* idle timeout + live info refresh */
void menu_touch(int x, int y, uint32_t now_ms);   /* a tap (screen coordinates) */
const menu_settings_t *menu_settings(void);

/* ---- implemented by main.cpp ---- */
typedef struct {
  const char *fw_esp;      /* FW_VERSION */
  const char *fw_fg23;     /* "n/a" until VER? exists */
  const char *board;       /* radio board name */
  const char *ip;          /* "-" when down */
  const char *ssid;
  int         wifi_rssi;   /* dBm, 0 = down */
  int         rf_rssi;     /* FG23 RAIL RSSI dBm */
  uint32_t    sps;
  float       blk_s;
  uint32_t    lost;
  uint32_t    usb_drop;    /* blocks dropped on the USB path */
  uint32_t    heap_min_k;
  uint32_t    psram_k;
  uint32_t    uptime_s;
  uint32_t    freq_khz;    /* current tuning as known by the ESP */
  int         mode_live;   /* what the chain actually runs (0/1) */
} menu_host_info_t;

void menu_host_info(menu_host_info_t *o);           /* fill live values */
bool menu_host_tune(uint32_t khz);                  /* -> rtl_pending_set */
void menu_host_cmdlink(const char *line);           /* -> cmdlink_send */
void menu_host_set_decim(int32_t R);                /* FG23 'i' semantics handled by the ESP (knows if the stream runs) */
int32_t menu_decim(void);                           /* the menu's stream decimation R (the non-AIS modes use it) */
bool menu_host_console(const char *line);           /* -> the console dispatcher (Lset…, Fset…, Bs…) */
void menu_host_set_mode(int mode);                  /* 0/1, UI-M4 hooks here */
void menu_host_rx_mode(int mode, int thr, bool boot); /* radio mode; boot = deferred, I/Q = no-op */
void menu_host_nfm_status(char *b, int n);          /* "idle", "TX 1:23", ... */
void menu_host_fg23_state(char *b, int n);          /* radio_sm state name */
bool menu_host_busy(void);                          /* NFM TX running: the menu does not idle-close */
bool menu_host_nfm_live(void);                      /* a local NFM TX is on (or being keyed) */
void menu_host_parrot(int on);                      /* parrot on/off (never stored: off at boot) */
int  menu_ctcss_dhz(int idx);                       /* CTCSS table: 0.1 Hz, 0 = off */
uint32_t menu_dcs_word(int idx);                    /* DCS: 23-bit Golay word, bit 0 first on air; 0 = off */
const char *menu_dcs_name(int idx);                 /* "off", "D023N", "D023I" */
void menu_host_nfm_restart(const char *nfmplay, uint32_t delay_ms);  /* re-key with these settings */
void menu_host_rx_path(void);                       /* send RA<n> (menu_settings()->rx_path) to the FG23 */

#ifdef __cplusplus
}
#endif
#endif /* MENU_H */
