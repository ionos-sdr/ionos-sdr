/* SPDX-License-Identifier: MIT
 *
 * menu.cpp - see menu.h
 *   Copyright (c) 2026 Zoltan Doczi HA7DCD
 *
 * Drawing goes through tft_overlay/tft_fill/tft_text (tft.cpp owns the
 * panel and its mutex). Nothing here blocks: a key press redraws at most
 * one page (12 rows), ~2 ms of SPI at 40 MHz.
 */

#include "menu.h"
#include "tft.h"

#include <Arduino.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include <stdio.h>
#include "nvs_flash.h"
#include "devid.h"
#include "nvs.h"
#include "nfm_play.h"
#include "parrot.h"
#include "opmode.h"

#ifndef MENU_OUT
#define MENU_OUT Serial0
#endif

const int32_t MENU_DECIM[] = { 2, 4, 8, 16, 32 };
const int     MENU_DECIM_N = 5;

/* ===================== settings + NVS ================================= */
/* defaults: standalone, R=8, LoRa-APRS, dim LED; I/Q mode, ADS-B thr 10;
 * NFM TX: file 1, PMR ch 1, MINIMUM power (-15: the PA floor is ~-14 dBm), no CTCSS, once */
/* parrot: PMR ch 1 (free: 433.500), simplex, -15 dBm, no CTCSS/DCS, 60 s, 600 ms, 20 wpm, DTMF off,
 * squelch 8 dB (ID1 2026-12-06: no false opening in 5 min even at 7; 8 opens 2 dB lower than 10) */
#define SET_DEFAULTS { 0, 2, 433775, 3, 0, 100, 1, 10, 1, 1, -15, 0, 0, 0, 8, 1, 1, 1, 10, \
                       0, 1, 433500000, 0, 433500000, -15, 0, 0, 60, 600, 20, 0, 1, 0 }
static menu_settings_t s_set = SET_DEFAULTS;
static bool     s_nvs_dirty = false;
static uint32_t s_nvs_dirty_ms = 0;

static void nvs_load(void)
{
  /* idempotent; the WiFi stack does the same later. A partition from an older
   * NVS layout is erased (nothing of value lives there yet). */
  esp_err_t e = nvs_flash_init();
  if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) { nvs_flash_erase(); nvs_flash_init(); }
  nvs_handle_t h;
  if (nvs_open("ionos", NVS_READONLY, &h) != ESP_OK) return;
  nvs_get_i32(h, "mode",  &s_set.mode);
  nvs_get_i32(h, "decim", &s_set.decim_idx);
  nvs_get_i32(h, "freq",  &s_set.freq_khz);
  nvs_get_i32(h, "led",   &s_set.led_bright);
  nvs_get_i32(h, "fft",   &s_set.fft_idx);
  nvs_get_i32(h, "bl",    &s_set.bl_pct);
  /* the operating mode (opmode.h order); before 2026-12-04 "rxm" held the radio
   * mode 0 I/Q (the UI then started APRS), 1 ADS-B chip, 2 AIS chip, 3 AIS I/Q */
  if (nvs_get_i32(h, "opm", &s_set.rx_mode) != ESP_OK) {
    int32_t old = 0;
    nvs_get_i32(h, "rxm", &old);
    static const int32_t OLD2OP[4] = { OP_APRS, OP_ADSB_CHIP, OP_AIS_CHIP, OP_AIS_IQ };
    s_set.rx_mode = (old >= 0 && old <= 3) ? OLD2OP[old] : OP_APRS;
  }
  nvs_get_i32(h, "athr",  &s_set.adsb_thr);
  nvs_get_i32(h, "nf",    &s_set.nfm_file);
  nvs_get_i32(h, "nch",   &s_set.nfm_ch);
  nvs_get_i32(h, "npw",   &s_set.nfm_pwr);
  nvs_get_i32(h, "nct",   &s_set.nfm_ctcss);
  nvs_get_i32(h, "nrp",   &s_set.nfm_rep);
  nvs_get_i32(h, "ntr",   &s_set.nfm_trim);
  nvs_get_i32(h, "psq",   &s_set.par_sq);
  nvs_get_i32(h, "pbp",   &s_set.par_beep);
  nvs_get_i32(h, "pid",   &s_set.par_id);
  nvs_get_i32(h, "pif",   &s_set.par_idfile);
  nvs_get_i32(h, "pim",   &s_set.par_idmin);
  nvs_get_i32(h, "pbd",   &s_set.par_band);
  nvs_get_i32(h, "pch",   &s_set.par_ch);
  nvs_get_i32(h, "ptx",   &s_set.par_txhz);
  nvs_get_i32(h, "psp",   &s_set.par_split);
  nvs_get_i32(h, "prx",   &s_set.par_rxhz);
  nvs_get_i32(h, "ppw",   &s_set.par_pwr);
  nvs_get_i32(h, "pct",   &s_set.par_ctx);
  nvs_get_i32(h, "pcr",   &s_set.par_crx);
  nvs_get_i32(h, "pto",   &s_set.par_tot);
  nvs_get_i32(h, "pdl",   &s_set.par_dly);
  nvs_get_i32(h, "pwm",   &s_set.par_wpm);
  nvs_get_i32(h, "ppn",   &s_set.par_pin);
  nvs_get_i32(h, "paf",   &s_set.par_afc);
  nvs_get_i32(h, "ten",   &s_set.touch_en);
  nvs_get_i32(h, "pdt",   &s_set.par_dtx);
  nvs_get_i32(h, "pdr",   &s_set.par_drx);
  nvs_get_i32(h, "rxp",   &s_set.rx_path);
  { int32_t e = 1, t = 0, r = MENU_TREF_NONE;
    nvs_get_i32(h, "pec", &e); nvs_get_i32(h, "tcs", &t); nvs_get_i32(h, "tref", &r);
    s_set.par_echo = e ? 1 : 0;
    s_set.trim_tcs = (t < -3000 || t > 3000) ? 0 : t;
    s_set.trim_tref = (r < -4000 || r > 15000) ? MENU_TREF_NONE : r; }
  nvs_close(h);
  s_set.rx_path = s_set.rx_path ? 1 : 0;
  if (s_set.par_dtx < 0 || s_set.par_dtx >= MENU_DCS_N) s_set.par_dtx = 0;
  if (s_set.par_drx < 0 || s_set.par_drx >= MENU_DCS_N) s_set.par_drx = 0;
  if (s_set.nfm_trim < -20000 || s_set.nfm_trim > 20000) s_set.nfm_trim = 0;
  if (s_set.par_sq < 3 || s_set.par_sq > 40) s_set.par_sq = 8;
  s_set.par_beep = s_set.par_beep ? 1 : 0;
  if (s_set.par_id < 0 || s_set.par_id > 3) s_set.par_id = 1;
  if (s_set.par_idfile < 1 || s_set.par_idfile > 16) s_set.par_idfile = 1;
  if (s_set.par_idmin < 0 || s_set.par_idmin > 60) s_set.par_idmin = 10;
  s_set.par_band = s_set.par_band ? 1 : 0;
  if (s_set.par_ch < 1 || s_set.par_ch > 16) s_set.par_ch = 1;
  if (s_set.par_txhz < 100000000 || s_set.par_txhz > 1000000000) s_set.par_txhz = 433500000;
  s_set.par_split = s_set.par_split ? 1 : 0;
  if (s_set.par_rxhz < 100000000 || s_set.par_rxhz > 1000000000) s_set.par_rxhz = s_set.par_txhz;
  if (s_set.par_pwr < -15) s_set.par_pwr = -15;
  if (s_set.par_pwr > MENU_PWR_MAX) s_set.par_pwr = MENU_PWR_MAX;      /* stored 20 from before the ceiling */
  if (s_set.par_ctx < 0 || s_set.par_ctx > 38) s_set.par_ctx = 0;
  if (s_set.par_crx < 0 || s_set.par_crx > 38) s_set.par_crx = 0;
  if (s_set.par_tot < 5 || s_set.par_tot > 60) s_set.par_tot = 60;
  if (s_set.par_dly < 200 || s_set.par_dly > 5000) s_set.par_dly = 600;
  if (s_set.par_wpm < 5 || s_set.par_wpm > 40) s_set.par_wpm = 20;
  if (s_set.par_pin < 0 || s_set.par_pin > 9999) s_set.par_pin = 0;
  s_set.par_afc = s_set.par_afc ? 1 : 0;
  s_set.touch_en = s_set.touch_en ? 1 : 0;
  if (s_set.rx_mode < 0 || s_set.rx_mode >= OP_STORED_N) s_set.rx_mode = OP_APRS;
  if (s_set.adsb_thr < 4 || s_set.adsb_thr > 40) s_set.adsb_thr = 10;
  if (s_set.nfm_file < 1 || s_set.nfm_file > 16) s_set.nfm_file = 1;
  if (s_set.nfm_ch < 1 || s_set.nfm_ch > 16) s_set.nfm_ch = 1;
  if (s_set.nfm_pwr < -15) s_set.nfm_pwr = -15;   /* below -15 the PA stays at ~-14 dBm (ID2, SA44B 2026-12-04) */
  if (s_set.nfm_pwr > MENU_PWR_MAX) s_set.nfm_pwr = MENU_PWR_MAX;
  if (s_set.nfm_ctcss < 0 || s_set.nfm_ctcss > 38) s_set.nfm_ctcss = 0;
  s_set.nfm_rep = s_set.nfm_rep ? 1 : 0;
  if (s_set.decim_idx < 0 || s_set.decim_idx >= MENU_DECIM_N) s_set.decim_idx = 2;
  if (s_set.freq_khz < 100000 || s_set.freq_khz > 1000000) s_set.freq_khz = 433775;
  if (s_set.led_bright < 0 || s_set.led_bright > 255) s_set.led_bright = 3;
  if (s_set.fft_idx < 0 || s_set.fft_idx > 1) s_set.fft_idx = 0;
  if (s_set.mode < 0 || s_set.mode > 1) s_set.mode = 0;
}

static void nvs_save(void)
{
  nvs_handle_t h;
  if (nvs_open("ionos", NVS_READWRITE, &h) != ESP_OK) { MENU_OUT.println("MENU: nvs_open failed"); return; }
  nvs_set_i32(h, "mode",  s_set.mode);
  nvs_set_i32(h, "decim", s_set.decim_idx);
  nvs_set_i32(h, "freq",  s_set.freq_khz);
  nvs_set_i32(h, "led",   s_set.led_bright);
  nvs_set_i32(h, "fft",   s_set.fft_idx);
  nvs_set_i32(h, "bl",    s_set.bl_pct);
  nvs_set_i32(h, "opm",   s_set.rx_mode);
  nvs_set_i32(h, "athr",  s_set.adsb_thr);
  nvs_set_i32(h, "nf",    s_set.nfm_file);
  nvs_set_i32(h, "nch",   s_set.nfm_ch);
  nvs_set_i32(h, "npw",   s_set.nfm_pwr);
  nvs_set_i32(h, "nct",   s_set.nfm_ctcss);
  nvs_set_i32(h, "nrp",   s_set.nfm_rep);
  nvs_set_i32(h, "ntr",   s_set.nfm_trim);
  nvs_set_i32(h, "psq",   s_set.par_sq);
  nvs_set_i32(h, "pbp",   s_set.par_beep);
  nvs_set_i32(h, "pid",   s_set.par_id);
  nvs_set_i32(h, "pif",   s_set.par_idfile);
  nvs_set_i32(h, "pim",   s_set.par_idmin);
  nvs_set_i32(h, "pbd",   s_set.par_band);
  nvs_set_i32(h, "pch",   s_set.par_ch);
  nvs_set_i32(h, "ptx",   s_set.par_txhz);
  nvs_set_i32(h, "psp",   s_set.par_split);
  nvs_set_i32(h, "prx",   s_set.par_rxhz);
  nvs_set_i32(h, "ppw",   s_set.par_pwr);
  nvs_set_i32(h, "pct",   s_set.par_ctx);
  nvs_set_i32(h, "pcr",   s_set.par_crx);
  nvs_set_i32(h, "pto",   s_set.par_tot);
  nvs_set_i32(h, "pdl",   s_set.par_dly);
  nvs_set_i32(h, "pwm",   s_set.par_wpm);
  nvs_set_i32(h, "ppn",   s_set.par_pin);
  nvs_set_i32(h, "paf",   s_set.par_afc);
  nvs_set_i32(h, "ten",   s_set.touch_en);
  nvs_set_i32(h, "pdt",   s_set.par_dtx);
  nvs_set_i32(h, "pdr",   s_set.par_drx);
  nvs_set_i32(h, "rxp",   s_set.rx_path);
  nvs_set_i32(h, "pec",   s_set.par_echo);
  nvs_set_i32(h, "tcs",   s_set.trim_tcs);
  nvs_set_i32(h, "tref",  s_set.trim_tref);
  nvs_commit(h);
  nvs_close(h);
  MENU_OUT.println("MENU: settings saved");
}

static void mark_dirty(uint32_t now) { s_nvs_dirty = true; s_nvs_dirty_ms = now; }

/* ===================== apply functions ================================ */
static void apply_mode(void)  { menu_host_set_mode((int)s_set.mode); }
/* menu 6 frequency / rate belong to the I/Q SDR (and CW) mode: applied only when it runs */
static void apply_decim(void) { op_reapply(); }
int32_t menu_decim(void) { return MENU_DECIM[s_set.decim_idx]; }
static void apply_freq(void)  { op_reapply(); }
static void apply_fft(void)   { menu_host_console(s_set.fft_idx ? "Fset n=2048" : "Fset n=1024"); }
static void apply_led(void)
{
  char b[24];
  if (s_set.led_bright <= 0) { menu_host_console("L0"); return; }
  snprintf(b, sizeof b, "Lset fenyero=%ld", (long)s_set.led_bright);
  menu_host_console(b);
  menu_host_console("L1");
}
static void act_bench_start(void) { menu_host_console("Bs200,1000,200,8"); }
static void act_bench_stop(void)  { menu_host_console("B0"); }
static void act_save(void)        { nvs_save(); s_nvs_dirty = false; }
static void act_tcal(void)        { tft_touch_calibrate(); menu_close(); }
static void act_factory(void)
{
  const menu_settings_t d = SET_DEFAULTS;
  int32_t trim = s_set.nfm_trim;          /* a per-board calibration, not a preference: kept */
  int32_t rxp = s_set.rx_path;            /* a per-board hardware fact: kept */
  int32_t tcs = s_set.trim_tcs, tref = s_set.trim_tref;
  s_set = d;
  s_set.nfm_trim = trim;
  s_set.rx_path = rxp;
  s_set.trim_tcs = tcs; s_set.trim_tref = tref;
  s_set.par_echo = 1;
  nvs_save();
  apply_led(); apply_fft(); apply_mode();
  op_request((op_mode_t)s_set.rx_mode, "factory reset");
}

/* ---- radio mode, NFM TX ---- */
/* RADIO MODE: the enum steps on every key - the change is applied 1.2 s after the last one */
static void apply_rx(void)  { op_request_later((op_mode_t)s_set.rx_mode, 1200); }
static void apply_thr(void) { if (op_mode() == OP_ADSB_CHIP) op_request(OP_ADSB_CHIP, "ADS-B thr"); }
void menu_set_op(int m) { if (m >= 0 && m < OP_STORED_N && s_set.rx_mode != m) { s_set.rx_mode = m; mark_dirty(millis()); } }
/* PMR446 CTCSS codes 1..38, 0.1 Hz */
static const int16_t CTCSS_DHZ[39] = { 0, 670, 719, 744, 770, 797, 825, 854, 885, 915, 948, 974, 1000, 1035,
  1072, 1109, 1148, 1188, 1230, 1273, 1318, 1365, 1413, 1462, 1514, 1567, 1622, 1679, 1738, 1799, 1862,
  1928, 2035, 2107, 2181, 2257, 2336, 2418, 2503 };
/* PMR radios know only the code (1..38), a Baofeng the tone in Hz: show both */
static const char *const OPT_CTCSS[39] = {
  "off", "1  67.0", "2  71.9", "3  74.4", "4  77.0", "5  79.7", "6  82.5", "7  85.4", "8  88.5", "9  91.5",
  "10  94.8", "11  97.4", "12  100.0", "13  103.5", "14  107.2", "15  110.9", "16  114.8", "17  118.8",
  "18  123.0", "19  127.3", "20  131.8", "21  136.5", "22  141.3", "23  146.2", "24  151.4", "25  156.7",
  "26  162.2", "27  167.9", "28  173.8", "29  179.9", "30  186.2", "31  192.8", "32  203.5", "33  210.7",
  "34  218.1", "35  225.7", "36  233.6", "37  241.8", "38  250.3" };
static void nfm_cmd(char *b, int n)
{
  snprintf(b, n, "NFMPLAY %ld %ld %ld %d %ld", (long)s_set.nfm_file, (long)s_set.nfm_ch,
           (long)s_set.nfm_pwr, (int)CTCSS_DHZ[s_set.nfm_ctcss], (long)s_set.nfm_rep);
}
/* Start TX: while one runs it restarts with the current settings */
static void act_nfm_start(void)
{
  char b[64]; nfm_cmd(b, sizeof b);
  if (menu_host_nfm_live()) menu_host_nfm_restart(b, 0);
  else menu_host_console(b);
}
/* file / channel / trim / power / CTCSS / repeat changed during a TX: re-key
 * with them, 1.5 s after the last change (< > stepping sends one restart) */
static void apply_nfm_live(void)
{
  if (!menu_host_nfm_live()) return;
  char b[64]; nfm_cmd(b, sizeof b);
  menu_host_nfm_restart(b, 1500);
}
static void act_nfm_stop(void) { menu_host_console("NFMSTOP"); }
int menu_ctcss_dhz(int idx) { return (idx >= 0 && idx < 39) ? CTCSS_DHZ[idx] : 0; }

/* DCS: the 104 standard codes (octal); index 1..104 = N, 105..208 = I (inverted) */
static const uint16_t DCS_CODE[104] = {
  0023, 0025, 0026, 0031, 0032, 0036, 0043, 0047, 0051, 0053, 0054, 0065, 0071, 0072, 0073, 0074,
  0114, 0115, 0116, 0122, 0125, 0131, 0132, 0134, 0143, 0145, 0152, 0155, 0156, 0162, 0165, 0172,
  0174, 0205, 0212, 0223, 0225, 0226, 0243, 0244, 0245, 0246, 0251, 0252, 0255, 0261, 0263, 0265,
  0266, 0271, 0274, 0306, 0311, 0315, 0325, 0331, 0332, 0343, 0346, 0351, 0356, 0364, 0365, 0371,
  0411, 0412, 0413, 0423, 0431, 0432, 0445, 0446, 0452, 0454, 0455, 0462, 0464, 0465, 0466, 0503,
  0506, 0516, 0523, 0526, 0532, 0546, 0565, 0606, 0612, 0624, 0627, 0631, 0632, 0654, 0662, 0664,
  0703, 0712, 0723, 0731, 0732, 0734, 0743, 0754 };
/* Golay (23,12), g(x) = 0xC75: data = 9-bit code | 100 (bit 11), parity in bits 12..22.
 * Checked: 023 -> 0x763813, 000 -> 0x63A800, 047 -> 0x0FD827 (bit 0 is sent first). */
static uint32_t dcs_golay(uint32_t code)
{
  uint32_t d = 0x800u | (code & 0x1FFu), r = 0;
  for (int i = 11; i >= 0; i--) {
    uint32_t fb = ((d >> i) & 1u) ^ ((r >> 10) & 1u);
    r = (r << 1) & 0x7FFu;
    if (fb) r ^= 0x475u;                                  /* 0xC75 without the x^11 term */
  }
  return (r << 12) | d;
}
uint32_t menu_dcs_word(int idx)
{
  if (idx <= 0 || idx >= MENU_DCS_N) return 0;
  uint32_t w = dcs_golay(DCS_CODE[(idx - 1) % 104]);
  return idx > 104 ? (~w & 0x7FFFFFu) : w;
}
static char s_dcs_names[MENU_DCS_N][8];
static const char *s_dcs_opt[MENU_DCS_N];
static void dcs_names_init(void)
{
  for (int i = 0; i < MENU_DCS_N; i++) {
    if (!i) snprintf(s_dcs_names[i], sizeof s_dcs_names[i], "off");
    else snprintf(s_dcs_names[i], sizeof s_dcs_names[i], "D%03o%c", DCS_CODE[(i - 1) % 104], i > 104 ? 'I' : 'N');
    s_dcs_opt[i] = s_dcs_names[i];
  }
}
const char *menu_dcs_name(int idx) { if (!s_dcs_opt[0]) dcs_names_init(); return (idx >= 0 && idx < MENU_DCS_N) ? s_dcs_opt[idx] : "?"; }

/* ---- parrot (never stored on: off at every boot) ---- */
static int32_t s_par_on = 0;
static void apply_par_on(void) { menu_host_parrot((int)s_par_on); s_par_on = (op_mode() == OP_PARROT); }
static void apply_par_rf(void) { parrot_retune(); }
static void apply_par_split(void)
{
  /* split switched on: RX starts from the TX frequency, edited from there */
  if (s_set.par_split) s_set.par_rxhz = (int32_t)parrot_hz(true);
  parrot_retune();
}
menu_settings_t *menu_settings_rw(void) { return &s_set; }
void menu_save(void) { nvs_save(); s_nvs_dirty = false; }
static const char *const OPT_PARID[] = { "off", "CW", "MP3", "CW+MP3" };
static const char *const OPT_PARBAND[] = { "PMR446", "Free" };
void menu_set_nfm_trim(int32_t hz)
{
  if (hz < -20000 || hz > 20000) return;
  s_set.nfm_trim = hz; nvs_save(); s_nvs_dirty = false;
}

/* ---- crystal temperature compensation (2026-12-10) ----
 * The board has a plain crystal; it drifts ~kHz at 446 MHz while warming up.
 * The FG23 die (next to the crystal) temperature comes over SWD (EMU TEMP);
 * Calibrate against a reference stores (trim, T) and, when it has a second
 * point >= 2 C away, the slope. Tuning then uses nfm_trim + slope x (T - tref). */
static float s_temp_c = NAN;
void  menu_set_temp(float c) { s_temp_c = c; }
float menu_temp(void) { return s_temp_c; }
int32_t menu_trim_eff(void)
{
  if (!s_set.trim_tcs || s_set.trim_tref == MENU_TREF_NONE || isnan(s_temp_c)) return s_set.nfm_trim;
  double d = s_set.trim_tcs / 10.0 * ((double)s_temp_c - s_set.trim_tref / 100.0);
  if (d > 5000.0) d = 5000.0; else if (d < -5000.0) d = -5000.0;
  return s_set.nfm_trim + (int32_t)lround(d);
}
void menu_trim_cal(int32_t eff, float c, char *log, int n)
{
  if (isnan(c)) {                                   /* no temperature: a plain trim */
    s_set.nfm_trim = eff;
    snprintf(log, n, "no temperature: trim %+ld, slope unchanged", (long)eff);
  } else if (s_set.trim_tref != MENU_TREF_NONE && fabs(c - s_set.trim_tref / 100.0) >= 2.0) {
    double dt = c - s_set.trim_tref / 100.0, slope = (eff - s_set.nfm_trim) / dt;   /* Hz/C between the two points */
    double old = s_set.trim_tcs / 10.0, nw = s_set.trim_tcs ? 0.5 * (old + slope) : slope;
    if (nw > 300.0) nw = 300.0; else if (nw < -300.0) nw = -300.0;
    s_set.trim_tcs = (int32_t)lround(nw * 10.0);
    snprintf(log, n, "%.1f C (prev point %.1f C): slope %+.1f -> %+.1f Hz/C (this pair %+.1f)",
             (double)c, s_set.trim_tref / 100.0, old, nw, slope);
    s_set.nfm_trim = eff; s_set.trim_tref = (int32_t)lround(c * 100.0);
  } else {
    snprintf(log, n, "%.1f C: reference point set, slope %+.1f Hz/C kept (a second point >= 2 C away refines it)",
             (double)c, s_set.trim_tcs / 10.0);
    s_set.nfm_trim = eff; s_set.trim_tref = (int32_t)lround(c * 100.0);
  }
  nvs_save(); s_nvs_dirty = false;
}

/* ===================== item model ===================================== */
typedef enum { MI_SUB, MI_VALUE, MI_ACTION, MI_ENUM, MI_INT, MI_BOOL, MI_TEXT } mi_type_t;

typedef struct mi {
  const char   *label;
  mi_type_t     type;
  const struct mi *sub; int nsub;                 /* MI_SUB */
  const char *(*get)(char *buf, int n);           /* MI_VALUE (live text) */
  void (*act)(void);                              /* MI_ACTION, and the apply hook of ENUM/INT/BOOL */
  int32_t      *val;                              /* ENUM: index; INT: value; BOOL: 0/1 */
  const char *const *opts; int nopts;             /* MI_ENUM */
  int32_t       min, max, step, coarse;           /* MI_INT */
  const char   *unit;
  void (*set)(const char *txt);                   /* MI_TEXT: commit (get() shows the current text) */
} mi_t;

/* MI_TEXT editor: up to TXT_MAX characters, LEFT/RIGHT move the cursor,
 * UP/DOWN step the character, OK commits, BACK cancels. A space ends the text. */
#define TXT_MAX 10
static const char TXT_SET[] = " ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789/";
static char s_txt[TXT_MAX + 1];
static bool s_kbd = false;                        /* the touch keyboard is up (menu_touch) */
static void kb_end(void);
static void kb_commit(const struct mi *it, uint32_t now);
static int  s_txt_pos = 0;

/* ---- live value getters ---- */
static menu_host_info_t s_info;
static uint32_t s_info_ms = 0;
static void info_refresh(uint32_t now) { if (now - s_info_ms >= 1000) { s_info_ms = now; menu_host_info(&s_info); } }

static const char *g_fw_esp(char *b, int n)  { snprintf(b, n, "%s", s_info.fw_esp ? s_info.fw_esp : "?"); return b; }
static const char *g_fw_fg23(char *b, int n) { snprintf(b, n, "%s", s_info.fw_fg23 ? s_info.fw_fg23 : "n/a"); return b; }
static const char *g_board(char *b, int n)   { snprintf(b, n, "%s", s_info.board ? s_info.board : "?"); return b; }
static const char *g_mode(char *b, int n)    { snprintf(b, n, "%s", s_info.mode_live ? "USB" : "STANDALONE"); return b; }
static const char *g_uptime(char *b, int n)  { uint32_t s = s_info.uptime_s; snprintf(b, n, "%luh%02lum", (unsigned long)(s / 3600), (unsigned long)((s / 60) % 60)); return b; }
static const char *g_heap(char *b, int n)    { snprintf(b, n, "%luk", (unsigned long)s_info.heap_min_k); return b; }
static const char *g_psram(char *b, int n)   { snprintf(b, n, "%luk", (unsigned long)s_info.psram_k); return b; }
static const char *g_blk(char *b, int n)     { snprintf(b, n, "%.0f/s", (double)s_info.blk_s); return b; }
static const char *g_sps(char *b, int n)     { snprintf(b, n, "%lu", (unsigned long)s_info.sps); return b; }
static const char *g_lost(char *b, int n)    { snprintf(b, n, "%lu", (unsigned long)s_info.lost); return b; }
static const char *g_rfrssi(char *b, int n)  { snprintf(b, n, "%ddBm", s_info.rf_rssi); return b; }
static const char *g_freq(char *b, int n)    { snprintf(b, n, "%lu.%03luM", (unsigned long)(s_info.freq_khz / 1000), (unsigned long)(s_info.freq_khz % 1000)); return b; }
static const char *g_update(char *b, int n)  { snprintf(b, n, "n/a"); return b; }   /* UI-M2 */
static const char *g_ssid(char *b, int n)    { snprintf(b, n, "%s", (s_info.ssid && s_info.ssid[0]) ? s_info.ssid : "-"); return b; }
static const char *g_ip(char *b, int n)      { snprintf(b, n, "%s", s_info.ip ? s_info.ip : "-"); return b; }
static const char *g_wrssi(char *b, int n)   { if (s_info.wifi_rssi == 0) snprintf(b, n, "down"); else snprintf(b, n, "%ddBm", s_info.wifi_rssi); return b; }
static const char *g_rate(char *b, int n)    { snprintf(b, n, "%luk now", (unsigned long)(s_info.sps / 1000u)); return b; }
static const char *g_op(char *b, int n)      { snprintf(b, n, "%s", op_name(op_mode())); return b; }

static const char *g_fg23(char *b, int n)    { menu_host_fg23_state(b, n); return b; }
static const char *g_nfm_name(char *b, int n){ const char *f = nfm_file_name((int)s_set.nfm_file - 1); snprintf(b, n, "%s", f ? f : "(none)"); return b; }
static const char *g_nfm_len(char *b, int n) { uint32_t s = nfm_file_secs((int)s_set.nfm_file - 1);
                                               if (!nfm_file_name((int)s_set.nfm_file - 1)) snprintf(b, n, "-");
                                               else snprintf(b, n, "%lu:%02lu", (unsigned long)(s / 60u), (unsigned long)(s % 60u)); return b; }
static const char *g_nfm_cnt(char *b, int n) { snprintf(b, n, "%d", nfm_file_count()); return b; }
static const char *g_nfm_freq(char *b, int n){ uint32_t hz = 446006250u + (uint32_t)(s_set.nfm_ch - 1) * 12500u;
                                               snprintf(b, n, "%lu.%05lu", (unsigned long)(hz / 1000000u), (unsigned long)((hz % 1000000u) / 10u)); return b; }
static const char *g_nfm_st(char *b, int n)  { menu_host_nfm_status(b, n); return b; }
static const char *g_nfm_web(char *b, int n) { snprintf(b, n, ":%d %luk", NFM_HTTP_PORT, (unsigned long)nfm_fs_free_k()); return b; }

static const char *g_par_st(char *b, int n)  { parrot_status(b, n); return b; }
static const char *g_par_lvl(char *b, int n) { parrot_level(b, n); return b; }
static const char *g_par_call(char *b, int n){ snprintf(b, n, "%s", parrot_call()); return b; }
static const char *g_par_tx(char *b, int n)  { uint32_t f = parrot_hz(true);  snprintf(b, n, "%lu.%04lu%s", (unsigned long)(f / 1000000u), (unsigned long)((f % 1000000u + 50u) / 100u), op_tx_allowed(f) ? "" : "!"); return b; }
static const char *g_par_rx(char *b, int n)  { uint32_t f = parrot_hz(false); snprintf(b, n, "%lu.%04lu", (unsigned long)(f / 1000000u), (unsigned long)((f % 1000000u + 50u) / 100u)); return b; }
static void act_par_cal(void)                { parrot_calibrate(); }
/* the Calibrate row says where it is: armed -> talk, then the correction it made */
static const char *g_par_cal(char *b, int n) { parrot_cal_text(b, n); return b; }
static const char *g_par_off(char *b, int n) { bool v; float o = parrot_last_offset(&v); if (v) snprintf(b, n, "%+.0f Hz", (double)o); else snprintf(b, n, "-"); return b; }
static const char *g_par_web(char *b, int n) { snprintf(b, n, ":%d/parrot", NFM_HTTP_PORT); return b; }

/* ---- enum option tables ---- */
static const char *const OPT_MODE[]  = { "STANDALONE", "USB" };
static const char *const OPT_RX[]    = { "I/Q SDR", "APRS iGate", "CW", "AIS I/Q", "AIS chip", "ADS-B chip" };   /* opmode.h order */
static const char *const OPT_DECIM[] = { "2", "4", "8", "16", "32" };
static const char *const OPT_FFT[]   = { "1024", "2048" };

/* ---- the tree ---- */
static const char *g_serial(char *b, int n)  { snprintf(b, n, "%s", devid_serial()); return b; }
static const char *g_build(char *b, int n)   { snprintf(b, n, "%.16s", devid_build()); return b; }
static const char *g_mfg(char *b, int n)     { snprintf(b, n, "%s", devid_mfg()); return b; }
static const char *g_prog(char *b, int n)    { snprintf(b, n, "%s", devid_prog()); return b; }
static const mi_t M_INFO[] = {
  { "Serial",    MI_VALUE, NULL, 0, g_serial },
  { "ESP fw",    MI_VALUE, NULL, 0, g_fw_esp },
  { "Built",     MI_VALUE, NULL, 0, g_build },
  { "Mfg date",  MI_VALUE, NULL, 0, g_mfg },
  { "Prog date", MI_VALUE, NULL, 0, g_prog },
  { "FG23 fw",   MI_VALUE, NULL, 0, g_fw_fg23 },
  { "Board",     MI_VALUE, NULL, 0, g_board },
  { "Mode",      MI_VALUE, NULL, 0, g_mode },
  { "Freq",      MI_VALUE, NULL, 0, g_freq },
  { "Rate",      MI_VALUE, NULL, 0, g_sps },
  { "Blocks",    MI_VALUE, NULL, 0, g_blk },
  { "Lost",      MI_VALUE, NULL, 0, g_lost },
  { "RF RSSI",   MI_VALUE, NULL, 0, g_rfrssi },
  { "Heap min",  MI_VALUE, NULL, 0, g_heap },
  { "PSRAM",     MI_VALUE, NULL, 0, g_psram },
  { "Uptime",    MI_VALUE, NULL, 0, g_uptime },
  { "Update",    MI_VALUE, NULL, 0, g_update },
};
static const mi_t M_WIFI[] = {
  { "SSID",      MI_VALUE, NULL, 0, g_ssid },
  { "IP",        MI_VALUE, NULL, 0, g_ip },
  { "RSSI",      MI_VALUE, NULL, 0, g_wrssi },
  { "Bench->sink",  MI_ACTION, NULL, 0, NULL, act_bench_start },
  { "Bench stop",   MI_ACTION, NULL, 0, NULL, act_bench_stop },
};
static const mi_t M_SDR[] = {
  { "Mode",      MI_ENUM, NULL, 0, NULL, apply_mode,  &s_set.mode,      OPT_MODE,  2 },
  { "SDR kHz",   MI_INT,  NULL, 0, NULL, apply_freq,  &s_set.freq_khz,  NULL, 0, 100000, 1000000, 1, 25 },
  { "Now",       MI_VALUE, NULL, 0, g_freq },
  { "Decim R",   MI_ENUM, NULL, 0, NULL, apply_decim, &s_set.decim_idx, OPT_DECIM, 5 },
  { "Rate",      MI_VALUE, NULL, 0, g_rate },
  { "FFT",       MI_ENUM, NULL, 0, NULL, apply_fft,   &s_set.fft_idx,   OPT_FFT,   2 },
};
static const mi_t M_SYS[] = {
  { "LED bright", MI_INT, NULL, 0, NULL, apply_led, &s_set.led_bright, NULL, 0, 0, 255, 1, 10 },
  { "Save now",   MI_ACTION, NULL, 0, NULL, act_save },
  { "Touch",      MI_BOOL,   NULL, 0, NULL, NULL, &s_set.touch_en },
  { "Touch cal",  MI_ACTION, NULL, 0, NULL, act_tcal },
  { "RX path",    MI_INT,    NULL, 0, NULL, menu_host_rx_path, &s_set.rx_path, NULL, 0, 0, 1, 1, 1 },
  { "Factory reset", MI_ACTION, NULL, 0, NULL, act_factory },
};
static const mi_t M_RADIO[] = {
  { "Mode",      MI_ENUM,  NULL, 0, NULL, apply_rx, &s_set.rx_mode,  OPT_RX, OP_STORED_N },
  { "Running",   MI_VALUE, NULL, 0, g_op },
  { "FG23",      MI_VALUE, NULL, 0, g_fg23 },
  { "ADS-B thr", MI_INT,   NULL, 0, NULL, apply_thr, &s_set.adsb_thr, NULL, 0, 4, 40, 1, 5 },
};
static const mi_t M_NFM[] = {
  { "File #",    MI_INT,   NULL, 0, NULL, apply_nfm_live, &s_set.nfm_file,  NULL, 0, 1, NFM_MAX_FILES, 1, 4 },
  { "Name",      MI_VALUE, NULL, 0, g_nfm_name },
  { "Length",    MI_VALUE, NULL, 0, g_nfm_len },
  { "PMR ch",    MI_INT,   NULL, 0, NULL, apply_nfm_live, &s_set.nfm_ch,    NULL, 0, 1, 16, 1, 4 },
  { "MHz",       MI_VALUE, NULL, 0, g_nfm_freq },
  { "Trim Hz",   MI_INT,   NULL, 0, NULL, apply_nfm_live, &s_set.nfm_trim,  NULL, 0, -20000, 20000, 10, 500 },
  { "Power dBm", MI_INT,   NULL, 0, NULL, apply_nfm_live, &s_set.nfm_pwr,   NULL, 0, -15, MENU_PWR_MAX, 1, 5 },
  { "CTCSS",     MI_ENUM,  NULL, 0, NULL, apply_nfm_live, &s_set.nfm_ctcss, OPT_CTCSS, 39 },
  { "Repeat",    MI_BOOL,  NULL, 0, NULL, apply_nfm_live, &s_set.nfm_rep },
  { "Start TX",  MI_ACTION, NULL, 0, NULL, act_nfm_start },
  { "Stop TX",   MI_ACTION, NULL, 0, NULL, act_nfm_stop },
  { "Status",    MI_VALUE, NULL, 0, g_nfm_st },
  { "Files",     MI_VALUE, NULL, 0, g_nfm_cnt },
  { "Web",       MI_VALUE, NULL, 0, g_nfm_web },
};
static const mi_t M_PARROT[] = {
  { "Enable",    MI_BOOL,  NULL, 0, NULL, apply_par_on, &s_par_on },
  { "Status",    MI_VALUE, NULL, 0, g_par_st },
  { "dB/floor",  MI_VALUE, NULL, 0, g_par_lvl },
  { "Band",      MI_ENUM,  NULL, 0, NULL, apply_par_rf, &s_set.par_band, OPT_PARBAND, 2 },
  { "PMR ch",    MI_INT,   NULL, 0, NULL, apply_par_rf, &s_set.par_ch,   NULL, 0, 1, 16, 1, 4 },
  { "Free TX",   MI_INT,   NULL, 0, NULL, apply_par_rf, &s_set.par_txhz, NULL, 0, 100000000, 1000000000, 12500, 1000000 },
  { "Split RX",  MI_BOOL,  NULL, 0, NULL, apply_par_split, &s_set.par_split },
  { "RX freq",   MI_INT,   NULL, 0, NULL, apply_par_rf, &s_set.par_rxhz, NULL, 0, 100000000, 1000000000, 12500, 1000000 },
  { "TX MHz",    MI_VALUE, NULL, 0, g_par_tx },
  { "RX MHz",    MI_VALUE, NULL, 0, g_par_rx },
  { "Power dBm", MI_INT,   NULL, 0, NULL, NULL, &s_set.par_pwr,    NULL, 0, -15, MENU_PWR_MAX, 1, 5 },
  { "Trim Hz",   MI_INT,   NULL, 0, NULL, apply_par_rf, &s_set.nfm_trim, NULL, 0, -20000, 20000, 10, 500 },
  { "AFC",       MI_BOOL,  NULL, 0, NULL, NULL, &s_set.par_afc },
  { "Calibrate", MI_ACTION,NULL, 0, g_par_cal, act_par_cal },
  { "RX offset", MI_VALUE, NULL, 0, g_par_off },
  { "CTCSS TX",  MI_ENUM,  NULL, 0, NULL, NULL, &s_set.par_ctx,    OPT_CTCSS, 39 },
  { "CTCSS RX",  MI_ENUM,  NULL, 0, NULL, NULL, &s_set.par_crx,    OPT_CTCSS, 39 },
  { "DCS TX",    MI_ENUM,  NULL, 0, NULL, NULL, &s_set.par_dtx,    s_dcs_opt, MENU_DCS_N },
  { "DCS RX",    MI_ENUM,  NULL, 0, NULL, NULL, &s_set.par_drx,    s_dcs_opt, MENU_DCS_N },
  { "Squelch dB",MI_INT,   NULL, 0, NULL, NULL, &s_set.par_sq,     NULL, 0, 3, 40, 1, 5 },
  { "Max rec s", MI_INT,   NULL, 0, NULL, NULL, &s_set.par_tot,    NULL, 0, 5, 60, 1, 10 },
  { "Delay ms",  MI_INT,   NULL, 0, NULL, NULL, &s_set.par_dly,    NULL, 0, 200, 5000, 100, 1000 },
  { "Beep",      MI_BOOL,  NULL, 0, NULL, NULL, &s_set.par_beep },
  { "ID",        MI_ENUM,  NULL, 0, NULL, NULL, &s_set.par_id,     OPT_PARID, 4 },
  { "ID every m",MI_INT,   NULL, 0, NULL, NULL, &s_set.par_idmin,  NULL, 0, 0, 60, 1, 5 },
  { "ID file #", MI_INT,   NULL, 0, NULL, NULL, &s_set.par_idfile, NULL, 0, 1, NFM_MAX_FILES, 1, 4 },
  { "ID wpm",    MI_INT,   NULL, 0, NULL, NULL, &s_set.par_wpm,    NULL, 0, 5, 40, 1, 5 },
  { "Call",      MI_TEXT,  NULL, 0, g_par_call, NULL, NULL, NULL, 0, 0, 0, 0, 0, NULL, parrot_set_call },
  { "DTMF PIN",  MI_INT,   NULL, 0, NULL, NULL, &s_set.par_pin,    NULL, 0, 0, 9999, 1, 100 },
  { "Web",       MI_VALUE, NULL, 0, g_par_web },
};
static const mi_t M_MAIN[] = {
  { "1 INFO",       MI_SUB, M_INFO,  (int)(sizeof M_INFO  / sizeof M_INFO[0])  },
  { "2 WIFI",       MI_SUB, M_WIFI,  (int)(sizeof M_WIFI  / sizeof M_WIFI[0])  },
  { "3 RADIO MODE", MI_SUB, M_RADIO, (int)(sizeof M_RADIO / sizeof M_RADIO[0]) },
  { "4 NFM TX",     MI_SUB, M_NFM,   (int)(sizeof M_NFM   / sizeof M_NFM[0])   },
  { "5 PARROT",     MI_SUB, M_PARROT,(int)(sizeof M_PARROT / sizeof M_PARROT[0]) },
  { "6 SDR CONFIG", MI_SUB, M_SDR,   (int)(sizeof M_SDR   / sizeof M_SDR[0])   },
  { "7 SYSTEM",     MI_SUB, M_SYS,   (int)(sizeof M_SYS   / sizeof M_SYS[0])   },
};

/* ===================== navigation state =============================== */
#define MENU_DEPTH   4
#define MENU_IDLE_MS 30000u
#define ROW_Y0       76
#define ROW_H        20
#define ROWS         11
#define TITLE_Y      52

typedef struct { const mi_t *items; int n; int sel; int top; const char *title; } level_t;
static level_t  s_stack[MENU_DEPTH];
static int      s_depth = -1;              /* -1 = closed */
static bool     s_editing = false;
static int32_t  s_edit_backup = 0;
static uint32_t s_last_key_ms = 0;
static bool     s_has_values = false;

/* ===================== drawing ======================================== */
static void draw_row(const level_t *L, int i)
{
  const mi_t *it = &L->items[i];
  int y = ROW_Y0 + (i - L->top) * ROW_H;
  bool sel = (i == L->sel);
  uint16_t bg = sel ? TFTC_CYAN : TFTC_BLACK;
  uint16_t fg = sel ? TFTC_BLACK : TFTC_WHITE;
  tft_fill(0, y, TFT_W, ROW_H, bg);
  tft_text(4, y + 2, 2, fg, bg, it->label);

  char v[24] = "";
  switch (it->type) {
    case MI_SUB:    snprintf(v, sizeof v, ">"); break;
    case MI_VALUE:  if (it->get) it->get(v, sizeof v); break;
    case MI_ACTION: if (it->get) it->get(v, sizeof v); else snprintf(v, sizeof v, "[OK]"); break;
    case MI_ENUM:   snprintf(v, sizeof v, "%s", it->opts[*it->val]); break;
    case MI_BOOL:   snprintf(v, sizeof v, "%s", *it->val ? "ON" : "OFF"); break;
    case MI_TEXT:
      if (sel && s_editing) snprintf(v, sizeof v, "%s", s_txt);      /* fixed TXT_MAX width, cursor drawn below */
      else if (it->get) it->get(v, sizeof v);
      break;
    case MI_INT:
      if (it->min >= 100000000) {                      /* a frequency in Hz: MHz, 4 decimals */
        uint32_t f = (uint32_t)*it->val;
        char t[16]; snprintf(t, sizeof t, "%lu.%04lu", (unsigned long)(f / 1000000u), (unsigned long)((f % 1000000u + 50u) / 100u));
        if (sel && s_editing) snprintf(v, sizeof v, "<%s>", t); else snprintf(v, sizeof v, "%s", t);
      } else if (sel && s_editing) snprintf(v, sizeof v, "<%ld>", (long)*it->val);
      else                  snprintf(v, sizeof v, "%ld", (long)*it->val);
      break;
  }
  int len = (int)strlen(v);
  if (len > 10) { v[10] = 0; len = 10; }            /* 12 px/char, 120 px for values */
  uint16_t vfg = (it->type == MI_VALUE) ? (sel ? TFTC_BLACK : TFTC_YELLOW) : fg;
  if (sel && s_editing) vfg = TFTC_RED;
  tft_text(TFT_W - 4 - len * 12, y + 2, 2, vfg, bg, v);
  if (sel && s_editing && it->type == MI_TEXT)                          /* cursor: a bar under the character */
    tft_fill(TFT_W - 4 - (TXT_MAX - s_txt_pos) * 12, y + ROW_H - 3, 12, 2, TFTC_RED);
}

static void draw_level(void)
{
  const level_t *L = &s_stack[s_depth];
  tft_fill(0, TFT_HDR_H, TFT_W, TFT_H - TFT_HDR_H, TFTC_BLACK);
  tft_fill(0, TITLE_Y - 2, TFT_W, ROW_H, TFTC_NAVY);
  tft_text(4, TITLE_Y, 2, TFTC_CYAN, TFTC_NAVY, L->title);
  int last = L->top + ROWS; if (last > L->n) last = L->n;
  for (int i = L->top; i < last; i++) draw_row(L, i);
  tft_text(4, TFT_H - 12, 1, TFTC_DARKGREY, TFTC_BLACK,
           s_editing ? ((L->items[L->sel].type == MI_TEXT) ? "<> cursor  ^v letter  OK=set  BACK=cancel"
                                                            : "<> step  ^v coarse  OK=set  BACK=cancel")
                     : "^v move  OK=select  BACK=up  <>=change");
  s_has_values = false;
  for (int i = 0; i < L->n; i++) if (L->items[i].type == MI_VALUE || L->items[i].get) s_has_values = true;
}

static void push_level(const mi_t *items, int n, const char *title)
{
  if (s_depth + 1 >= MENU_DEPTH) return;
  s_depth++;
  level_t *L = &s_stack[s_depth];
  L->items = items; L->n = n; L->sel = 0; L->top = 0; L->title = title;
  draw_level();
}

/* ===================== public ========================================= */
void menu_init(void)
{
  dcs_names_init();
  nvs_load();
  MENU_OUT.printf("MENU: settings mode=%ld decim=R%ld freq=%ld kHz led=%ld fft=%s\n",
                  (long)s_set.mode, (long)MENU_DECIM[s_set.decim_idx], (long)s_set.freq_khz,
                  (long)s_set.led_bright, s_set.fft_idx ? "2048" : "1024");
}

void menu_apply_boot(void)
{
  apply_led();
  apply_fft();
  apply_mode();
  /* frequency, rate and radio mode: opmode's op_boot() (main.cpp setup), once */
}

bool menu_is_open(void) { return s_depth >= 0; }
const menu_settings_t *menu_settings(void) { return &s_set; }

void menu_open(void)
{
  if (s_depth >= 0) return;
  s_editing = false;
  s_last_key_ms = millis();
  menu_host_info(&s_info); s_info_ms = millis();
  tft_menu_owns(true);
  tft_overlay(true);
  push_level(M_MAIN, (int)(sizeof M_MAIN / sizeof M_MAIN[0]), "MENU");
  MENU_OUT.println("MENU: open");
}

void menu_close(void)
{
  if (s_depth < 0) return;
  s_depth = -1; s_editing = false; s_kbd = false;
  tft_overlay(false);
  tft_menu_owns(false);
  if (s_nvs_dirty) { nvs_save(); s_nvs_dirty = false; }
  MENU_OUT.println("MENU: close");
}

static void item_changed(const mi_t *it, uint32_t now)
{
  if (it->act) it->act();
  mark_dirty(now);
}

void menu_key(menu_key_t k, uint32_t now)
{
  if (s_depth < 0) return;
  s_last_key_ms = now;
  level_t *L = &s_stack[s_depth];
  const mi_t *it = (L->n > 0) ? &L->items[L->sel] : NULL;

  if (s_kbd) { if (k == MK_BACK) kb_end(); else if (k == MK_OK && it) kb_commit(it, now); return; }
  if (s_editing && it && it->type == MI_TEXT) {
    char *c = &s_txt[s_txt_pos];
    const char *p = strchr(TXT_SET, *c); int ci = p ? (int)(p - TXT_SET) : 0, nset = (int)sizeof TXT_SET - 1;
    switch (k) {
      case MK_LEFT:  if (s_txt_pos > 0) s_txt_pos--; break;
      case MK_RIGHT: if (s_txt_pos < TXT_MAX - 1) s_txt_pos++; break;
      case MK_UP:    *c = TXT_SET[(ci + 1) % nset]; break;
      case MK_DOWN:  *c = TXT_SET[(ci + nset - 1) % nset]; break;
      case MK_OK: {
        char t[TXT_MAX + 1]; int n = 0;
        for (int i = 0; i < TXT_MAX && s_txt[i] != ' '; i++) t[n++] = s_txt[i];   /* up to the first space */
        t[n] = 0;
        s_editing = false;
        if (n && it->set) { it->set(t); MENU_OUT.printf("MENU: %s = %s\n", it->label, t); }
        draw_level(); return;
      }
      case MK_BACK:  s_editing = false; draw_level(); return;
      default: return;
    }
    draw_row(L, L->sel);
    return;
  }

  if (s_editing && it && it->type == MI_INT) {
    int32_t v = *it->val;
    switch (k) {
      case MK_LEFT:  v -= it->step;   break;
      case MK_RIGHT: v += it->step;   break;
      case MK_DOWN:  v -= it->coarse; break;
      case MK_UP:    v += it->coarse; break;
      case MK_OK:    s_editing = false; item_changed(it, now); draw_level(); return;
      case MK_BACK:  *it->val = s_edit_backup; s_editing = false; draw_level(); return;
      default: return;
    }
    if (v < it->min) v = it->min;
    if (v > it->max) v = it->max;
    *it->val = v;
    draw_row(L, L->sel);
    return;
  }

  switch (k) {
    case MK_UP:
      if (L->n <= 0) break;
      if (L->sel > 0) { L->sel--; if (L->sel < L->top) { L->top = L->sel; draw_level(); } else { draw_row(L, L->sel + 1); draw_row(L, L->sel); } }
      else { L->sel = L->n - 1; L->top = (L->n > ROWS) ? L->n - ROWS : 0; draw_level(); }   /* wrap to the last */
      break;
    case MK_DOWN:
      if (L->n <= 0) break;
      if (L->sel < L->n - 1) { L->sel++; if (L->sel >= L->top + ROWS) { L->top = L->sel - ROWS + 1; draw_level(); } else { draw_row(L, L->sel - 1); draw_row(L, L->sel); } }
      else { L->sel = 0; L->top = 0; draw_level(); }                                          /* wrap to the first */
      break;
    case MK_BACK:
      if (s_depth == 0) menu_close(); else { s_depth--; draw_level(); }
      break;
    case MK_OK:
      if (!it) break;
      switch (it->type) {
        case MI_SUB:
          push_level(it->sub, it->nsub, it->label); break;
        case MI_ACTION: if (it->act) it->act(); MENU_OUT.printf("MENU: action %s\n", it->label); break;
        case MI_INT:    s_editing = true; s_edit_backup = *it->val; draw_level(); break;
        case MI_ENUM:   *it->val = (*it->val + 1) % it->nopts; item_changed(it, now); draw_level(); break;
        case MI_BOOL:   *it->val = !*it->val; item_changed(it, now); draw_row(L, L->sel); break;
        case MI_TEXT:   { char cur[24] = ""; if (it->get) it->get(cur, sizeof cur);
                          snprintf(s_txt, sizeof s_txt, "%-10.10s", cur); s_txt_pos = 0; s_editing = true; draw_level(); } break;
        default: break;
      }
      break;
    case MK_LEFT:
    case MK_RIGHT:
      if (!it) break;
      if (it->type == MI_ENUM) {
        *it->val = (*it->val + (k == MK_RIGHT ? 1 : it->nopts - 1)) % it->nopts;
        item_changed(it, now); draw_level();
      } else if (it->type == MI_BOOL) {
        *it->val = !*it->val; item_changed(it, now); draw_row(L, L->sel);
      } else if (it->type == MI_INT) {
        s_editing = true; s_edit_backup = *it->val; draw_level();
      } else if (it->type == MI_TEXT) { char cur[24] = ""; if (it->get) it->get(cur, sizeof cur);
                          snprintf(s_txt, sizeof s_txt, "%-10.10s", cur); s_txt_pos = 0; s_editing = true; draw_level(); }
      break;
    default: break;
  }
}

/* ===================== touch (resistive, ionos-mini) =====================
 * Menu closed: a tap opens it. In a list: tap a row = select it, tap the
 * selected row again = OK (a number or text field opens an on-screen
 * keyboard); tap the header / title = BACK; the bottom strip pages (left half
 * up, right half down). The buttons keep working alongside. */
static char s_kb[16];
static int  s_kbn = 0;
#define KB_Y0   104                 /* input line */
#define KB_K0   128                 /* first key row */
static const char *const KB_TXT[5][8] = {
  { "A","B","C","D","E","F","G","H" }, { "I","J","K","L","M","N","O","P" },
  { "Q","R","S","T","U","V","W","X" }, { "Y","Z","0","1","2","3","4","5" },
  { "6","7","8","9","/","DEL","ESC","OK" } };
static const char *const KB_NUM[4][4] = {
  { "1","2","3","DEL" }, { "4","5","6","-" }, { "7","8","9","." }, { "ESC","0","OK","" } };

static bool kb_is_freq(const mi_t *it) { return it->type == MI_INT && it->min >= 100000000; }

static void kb_key(int x, int y, int w, int h, const char *t)
{
  if (!t[0]) return;
  tft_fill(x + 1, y + 1, w - 2, h - 2, TFTC_DARKGREY);
  tft_fill(x + 2, y + 2, w - 4, h - 4, TFTC_NAVY);
  int len = (int)strlen(t), sz = len > 2 ? 1 : 2, cw = sz == 2 ? 12 : 6;
  tft_text(x + (w - len * cw) / 2, y + (h - (sz == 2 ? 16 : 8)) / 2, sz, TFTC_WHITE, TFTC_NAVY, t);
}
static void kb_input(const mi_t *it)
{
  char b[40];
  if (kb_is_freq(it)) snprintf(b, sizeof b, "%s MHz", s_kb);
  else snprintf(b, sizeof b, "%s_", s_kb);
  tft_fill(0, KB_Y0, TFT_W, 20, TFTC_BLACK);
  tft_text(4, KB_Y0 + 2, 2, TFTC_YELLOW, TFTC_BLACK, b);
}
static void kb_draw(const mi_t *it)
{
  tft_fill(0, TFT_HDR_H, TFT_W, TFT_H - TFT_HDR_H, TFTC_BLACK);
  tft_fill(0, TITLE_Y - 2, TFT_W, ROW_H, TFTC_NAVY);
  tft_text(4, TITLE_Y, 2, TFTC_CYAN, TFTC_NAVY, it->label);
  char now[24] = "";
  if (it->type == MI_TEXT && it->get) it->get(now, sizeof now);
  else if (kb_is_freq(it)) snprintf(now, sizeof now, "%.5f MHz", *it->val / 1e6);
  else if (it->val) snprintf(now, sizeof now, "%ld  (%ld..%ld)", (long)*it->val, (long)it->min, (long)it->max);
  tft_text(4, 82, 1, TFTC_DARKGREY, TFTC_BLACK, "now:");
  tft_text(34, 82, 1, TFTC_WHITE, TFTC_BLACK, now);
  if (it->type == MI_TEXT)
    for (int r = 0; r < 5; r++) for (int c = 0; c < 8; c++) kb_key(c * 30, KB_K0 + r * 34, 30, 34, KB_TXT[r][c]);
  else
    for (int r = 0; r < 4; r++) for (int c = 0; c < 4; c++) kb_key(c * 60, KB_K0 + r * 44, 60, 44, KB_NUM[r][c]);
  kb_input(it);
}
static void kb_start(const mi_t *it)
{
  s_kbd = true; s_editing = true; s_kbn = 0; s_kb[0] = 0;
  if (it->type == MI_TEXT && it->get) { char cur[24]; it->get(cur, sizeof cur); snprintf(s_kb, 11, "%s", cur); s_kbn = (int)strlen(s_kb); }
  kb_draw(it);
}
static void kb_end(void) { s_kbd = false; s_editing = false; draw_level(); }
static void kb_commit(const mi_t *it, uint32_t now)
{
  if (it->type == MI_TEXT) {
    if (s_kbn && it->set) { it->set(s_kb); MENU_OUT.printf("MENU: %s = %s\n", it->label, s_kb); }
  } else if (s_kbn) {
    double v = atof(s_kb);
    int32_t n = kb_is_freq(it) ? (int32_t)lround(v * 1e6) : (int32_t)lround(v);
    if (n < it->min || n > it->max) { tft_text(4, KB_Y0 + 2, 2, TFTC_RED, TFTC_BLACK, "out of range    "); return; }
    *it->val = n; item_changed(it, now);
    MENU_OUT.printf("MENU: %s = %ld\n", it->label, (long)n);
  }
  kb_end();
}
static void kb_hit(const mi_t *it, int x, int y, uint32_t now)
{
  const char *k = NULL;
  if (y < KB_K0) return;
  if (it->type == MI_TEXT) { int r = (y - KB_K0) / 34, c = x / 30; if (r < 5 && c < 8) k = KB_TXT[r][c]; }
  else { int r = (y - KB_K0) / 44, c = x / 60; if (r < 4 && c < 4) k = KB_NUM[r][c]; }
  if (!k || !k[0]) return;
  if (!strcmp(k, "OK"))  { kb_commit(it, now); return; }
  if (!strcmp(k, "ESC")) { kb_end(); return; }
  if (!strcmp(k, "DEL")) { if (s_kbn) s_kb[--s_kbn] = 0; }
  else if (s_kbn < (it->type == MI_TEXT ? TXT_MAX : 12)) {
    if (!strcmp(k, "-") && s_kbn) return;                 /* minus only first */
    if (!strcmp(k, ".") && strchr(s_kb, '.')) return;
    s_kb[s_kbn++] = k[0]; s_kb[s_kbn] = 0;
  }
  kb_input(it);
}

void menu_touch(int x, int y, uint32_t now)
{
  if (s_depth < 0) { menu_open(); return; }
  s_last_key_ms = now;
  level_t *L = &s_stack[s_depth];
  const mi_t *it = (L->n > 0) ? &L->items[L->sel] : NULL;
  if (s_kbd && it) { kb_hit(it, x, y, now); return; }
  if (s_editing) { menu_key(MK_OK, now); return; }              /* a button edit in progress: tap = set */
  if (y < ROW_Y0 - 2) { menu_key(MK_BACK, now); return; }
  if (y >= TFT_H - 16) {                                        /* bottom strip: page */
    if (L->n <= ROWS) return;
    if (x < TFT_W / 2) L->top = L->top >= ROWS ? L->top - ROWS : 0;
    else L->top = (L->top + ROWS < L->n - ROWS) ? L->top + ROWS : L->n - ROWS;
    L->sel = L->top; draw_level(); return;
  }
  int i = L->top + (y - ROW_Y0) / ROW_H;
  if (i < L->top || i >= L->n || i >= L->top + ROWS) return;
  if (i != L->sel) { int old = L->sel; L->sel = i; draw_row(L, old); draw_row(L, i); return; }
  if (it && (it->type == MI_TEXT || it->type == MI_INT)) { kb_start(it); return; }
  menu_key(MK_OK, now);
}

void menu_tick(uint32_t now)
{
  if (s_nvs_dirty && now - s_nvs_dirty_ms >= 2000) { nvs_save(); s_nvs_dirty = false; }
  if (s_depth < 0) return;
  if (menu_host_busy()) s_last_key_ms = now;   /* NFM TX: stay on the menu (Status), 30 s more after it */
  /* signed: menu_open() stamps millis(), which can be 1 ms past the loop's
   * 'now' - unsigned that was ~49 days of idle and closed the menu at once */
  if ((int32_t)(now - s_last_key_ms) >= (int32_t)MENU_IDLE_MS) { MENU_OUT.println("MENU: idle close"); menu_close(); return; }
  s_par_on = (op_mode() == OP_PARROT);                       /* live, whoever switched it */
  if (s_has_values && !s_kbd && now - s_info_ms >= 1000) {
    info_refresh(now);
    const level_t *L = &s_stack[s_depth];
    int last = L->top + ROWS; if (last > L->n) last = L->n;
    for (int i = L->top; i < last; i++)
      if (L->items[i].type == MI_VALUE || (L->items[i].type == MI_ACTION && L->items[i].get)) draw_row(L, i);
  }
}
