/**
 * Time Clock — LVGL 8.3 UI on CYD (ESP32-2432S028R / ILI9341 320x240 landscape)
 *
 * Tabs (bottom nav):
 *   0 – Clock      NTP-synced HH:MM:SS + date
 *   1 – Stopwatch  countup with start/stop/reset
 *   2 – Timer      countdown with adjustable time
 *   3 – Alarm      set time, enable/disable, buzzer alert
 *
 * WiFi via WiFiManager captive portal ("TimeClock-Setup" AP).
 * Time synced from pool.ntp.org — edit TZ_STRING below for your timezone.
 * Alarm settings + timer preset saved to SD card (/settings.txt).
 * Buzzer on GPIO 26 (passive buzzer on CYD board).
 *
 * SD card (HSPI): CS=5, CLK=18, MISO=19, MOSI=23
 */

#include <Arduino.h>
#include <SPI.h>
#include <TFT_eSPI.h>
#include <XPT2046_Touchscreen.h>
#include <WiFiManager.h>
#include <SD.h>
#include <lvgl.h>
#include <time.h>

// Change to your POSIX timezone string, e.g.:
//   "CET-1CEST,M3.5.0,M10.5.0/3"  Central Europe
//   "EST5EDT,M3.2.0,M11.1.0"       US Eastern
//   "UTC0"                          UTC
#define TZ_STRING "UTC0"

// ─── Touch hardware (VSPI — remapped) ────────────────────────────────────────
#define T_CS   33
#define T_IRQ  36
#define T_CLK  25
#define T_MISO 39
#define T_MOSI 32

// Landscape touch calibration (ts.setRotation(1))
#define L_X_MIN 3805
#define L_X_MAX  225
#define L_Y_MIN  340
#define L_Y_MAX 3860

// ─── SD card (HSPI) ──────────────────────────────────────────────────────────
#define SD_CS   5
#define SD_CLK  18
#define SD_MISO 19
#define SD_MOSI 23

// ─── CYD passive buzzer ──────────────────────────────────────────────────────
#define BUZZER_PIN 26

// ─── Screen (landscape) ──────────────────────────────────────────────────────
static const uint16_t SCR_W      = 320;
static const uint16_t SCR_H      = 240;
static const uint16_t TAB_H      = 44;
static const uint16_t CONTENT_H  = SCR_H - TAB_H;   // 196

// ─── Hardware ────────────────────────────────────────────────────────────────
static TFT_eSPI           tft;
static SPIClass           touchSPI(VSPI);
static XPT2046_Touchscreen ts(T_CS, T_IRQ);
static SPIClass           sdSPI(HSPI);
static bool               sdOK = false;

// ─── LVGL ────────────────────────────────────────────────────────────────────
static lv_disp_draw_buf_t drawBuf;
static lv_color_t         lvBuf[SCR_W * 10];
static lv_disp_drv_t      dispDrv;
static lv_indev_drv_t     indevDrv;

// ─── Shared styles ───────────────────────────────────────────────────────────
static lv_style_t styleBig;   // montserrat_48
static lv_style_t styleMed;   // montserrat_24

// ─── Clock tab ───────────────────────────────────────────────────────────────
static lv_obj_t *lblTime;
static lv_obj_t *lblDate;
static lv_obj_t *lblSync;
static bool      ntpSynced = false;

// ─── Stopwatch tab ───────────────────────────────────────────────────────────
static lv_obj_t *lblSW;
static lv_obj_t *btnSWStart;
static bool     swRunning  = false;
static uint32_t swElapsed  = 0;
static uint32_t swStartMs  = 0;

// ─── Timer tab ───────────────────────────────────────────────────────────────
static lv_obj_t *lblTimer;
static lv_obj_t *btnTimerStart;
static bool     timerRunning          = false;
static bool     timerDone             = false;
static uint32_t timerSetSec           = 60;
static uint32_t timerRemainMs         = 60000;
static uint32_t timerStartMs          = 0;
static uint32_t timerRemainAtResume   = 60000;
static uint8_t  timerBeepCount        = 0;
static uint32_t timerLastBeep         = 0;

// ─── Alarm tab ───────────────────────────────────────────────────────────────
static lv_obj_t *lblAlarmTime;
static lv_obj_t *lblAlarmStatus;
static lv_obj_t *btnAlarmToggle;
static bool     alarmEnabled  = false;
static bool     alarmRinging  = false;
static bool     alarmFiredMin = false;
static uint8_t  alarmHour     = 7;
static uint8_t  alarmMinute   = 0;
static uint32_t alarmStartMs  = 0;

// ─── SD settings ─────────────────────────────────────────────────────────────
// Format: "alarm_hour,alarm_minute,alarm_enabled,timer_set_sec\n"
static const char *SETTINGS_PATH = "/settings.txt";

static void saveSettings() {
    if (!sdOK) return;
    File f = SD.open(SETTINGS_PATH, FILE_WRITE);
    if (!f) return;
    f.printf("%u,%u,%u,%u\n", alarmHour, alarmMinute, (uint8_t)alarmEnabled, timerSetSec);
    f.close();
}

static void loadSettings() {
    if (!sdOK) return;
    if (!SD.exists(SETTINGS_PATH)) return;
    File f = SD.open(SETTINGS_PATH, FILE_READ);
    if (!f) return;
    String line = f.readStringUntil('\n');
    f.close();
    // Parse CSV
    int idx = 0;
    uint32_t vals[4] = { 7, 0, 0, 60 };
    char *token = strtok((char *)line.c_str(), ",");
    while (token && idx < 4) {
        vals[idx++] = (uint32_t)atol(token);
        token = strtok(NULL, ",");
    }
    alarmHour    = (uint8_t)min(vals[0], (uint32_t)23);
    alarmMinute  = (uint8_t)min(vals[1], (uint32_t)59);
    alarmEnabled = vals[2] != 0;
    timerSetSec  = max(vals[3], (uint32_t)1);
    timerSetSec  = min(timerSetSec, (uint32_t)5999);
    timerRemainMs        = (uint32_t)timerSetSec * 1000;
    timerRemainAtResume  = timerRemainMs;
}

// ─── Display flush ───────────────────────────────────────────────────────────
static void disp_flush(lv_disp_drv_t *drv, const lv_area_t *area, lv_color_t *color_p) {
    uint32_t w = area->x2 - area->x1 + 1;
    uint32_t h = area->y2 - area->y1 + 1;
    tft.startWrite();
    tft.setAddrWindow(area->x1, area->y1, w, h);
    tft.pushColors((uint16_t *)color_p, w * h, true);
    tft.endWrite();
    lv_disp_flush_ready(drv);
}

// ─── Touch read ──────────────────────────────────────────────────────────────
static void touch_read(lv_indev_drv_t *drv, lv_indev_data_t *data) {
    if (ts.tirqTouched() && ts.touched()) {
        TS_Point p = ts.getPoint();
        int16_t x = map(p.x, L_X_MIN, L_X_MAX, 0, SCR_W - 1);
        int16_t y = map(p.y, L_Y_MIN, L_Y_MAX, 0, SCR_H - 1);
        data->point.x = constrain(x, 0, SCR_W - 1);
        data->point.y = constrain(y, 0, SCR_H - 1);
        data->state   = LV_INDEV_STATE_PR;
    } else {
        data->state = LV_INDEV_STATE_REL;
    }
}

// ─── Format helpers ──────────────────────────────────────────────────────────
static void fmtStopwatch(char *buf, uint32_t ms) {
    uint32_t cs   = (ms % 1000) / 10;
    uint32_t secs = ms / 1000;
    snprintf(buf, 14, "%02u:%02u:%02u.%02u", secs / 3600, (secs / 60) % 60, secs % 60, cs);
}

static void fmtCountdown(char *buf, uint32_t ms) {
    uint32_t secs = (ms == 0) ? 0 : (ms + 999) / 1000;
    snprintf(buf, 6, "%02u:%02u", secs / 60, secs % 60);
}

// ─── Stopwatch callbacks ──────────────────────────────────────────────────────
static void sw_start_cb(lv_event_t *e) {
    if (!swRunning) {
        swRunning = true;
        swStartMs = millis();
        lv_label_set_text(lv_obj_get_child(btnSWStart, 0), "Stop");
    } else {
        swElapsed += millis() - swStartMs;
        swRunning  = false;
        lv_label_set_text(lv_obj_get_child(btnSWStart, 0), "Start");
    }
}

static void sw_reset_cb(lv_event_t *e) {
    swRunning = false;
    swElapsed = 0;
    lv_label_set_text(lv_obj_get_child(btnSWStart, 0), "Start");
    lv_label_set_text(lblSW, "00:00:00.00");
}

// ─── Timer callbacks ──────────────────────────────────────────────────────────
static void updateTimerDisplay() {
    char buf[6];
    fmtCountdown(buf, timerRemainMs);
    lv_label_set_text(lblTimer, buf);
}

static void timer_start_cb(lv_event_t *e) {
    if (timerDone) {
        timerDone      = false;
        timerRemainMs  = (uint32_t)timerSetSec * 1000;
        timerBeepCount = 0;
        noTone(BUZZER_PIN);
        updateTimerDisplay();
        lv_label_set_text(lv_obj_get_child(btnTimerStart, 0), "Start");
        return;
    }
    if (!timerRunning) {
        if (timerRemainMs == 0) return;
        timerRunning        = true;
        timerStartMs        = millis();
        timerRemainAtResume = timerRemainMs;
        lv_label_set_text(lv_obj_get_child(btnTimerStart, 0), "Pause");
    } else {
        uint32_t elapsed = millis() - timerStartMs;
        timerRemainMs = (elapsed >= timerRemainAtResume) ? 0 : timerRemainAtResume - elapsed;
        timerRunning  = false;
        lv_label_set_text(lv_obj_get_child(btnTimerStart, 0), "Resume");
    }
}

static void timer_reset_cb(lv_event_t *e) {
    timerRunning   = false;
    timerDone      = false;
    timerRemainMs  = (uint32_t)timerSetSec * 1000;
    timerBeepCount = 0;
    noTone(BUZZER_PIN);
    updateTimerDisplay();
    lv_label_set_text(lv_obj_get_child(btnTimerStart, 0), "Start");
}

static void timer_plus_m_cb(lv_event_t *e) {
    if (timerRunning) return;
    timerSetSec   = min(timerSetSec + 60, (uint32_t)5999);
    timerRemainMs = (uint32_t)timerSetSec * 1000;
    timerDone     = false;
    updateTimerDisplay();
    saveSettings();
}

static void timer_minus_m_cb(lv_event_t *e) {
    if (timerRunning) return;
    timerSetSec   = (timerSetSec >= 60) ? timerSetSec - 60 : 0;
    timerRemainMs = (uint32_t)timerSetSec * 1000;
    timerDone     = false;
    updateTimerDisplay();
    saveSettings();
}

static void timer_plus_s_cb(lv_event_t *e) {
    if (timerRunning) return;
    timerSetSec   = min(timerSetSec + 1, (uint32_t)5999);
    timerRemainMs = (uint32_t)timerSetSec * 1000;
    timerDone     = false;
    updateTimerDisplay();
    saveSettings();
}

static void timer_minus_s_cb(lv_event_t *e) {
    if (timerRunning) return;
    if (timerSetSec > 0) timerSetSec--;
    timerRemainMs = (uint32_t)timerSetSec * 1000;
    timerDone     = false;
    updateTimerDisplay();
    saveSettings();
}

// ─── Alarm callbacks ──────────────────────────────────────────────────────────
static void updateAlarmDisplay() {
    char buf[6];
    snprintf(buf, sizeof(buf), "%02u:%02u", alarmHour, alarmMinute);
    lv_label_set_text(lblAlarmTime, buf);
}

static void alarm_toggle_cb(lv_event_t *e) {
    alarmEnabled  = !alarmEnabled;
    alarmRinging  = false;
    alarmFiredMin = false;
    noTone(BUZZER_PIN);
    lv_label_set_text(lv_obj_get_child(btnAlarmToggle, 0), alarmEnabled ? "ON " : "OFF");
    lv_obj_set_style_bg_color(btnAlarmToggle,
        alarmEnabled ? lv_color_hex(0x006600) : lv_color_hex(0x333333), LV_PART_MAIN);
    lv_label_set_text(lblAlarmStatus, alarmEnabled ? "Armed" : "Off");
    lv_obj_set_style_text_color(lblAlarmStatus,
        alarmEnabled ? lv_color_hex(0x00CC00) : lv_color_hex(0x888888), 0);
    saveSettings();
}

static void alarm_dismiss_cb(lv_event_t *e) {
    if (!alarmRinging) return;
    alarmRinging  = false;
    alarmEnabled  = false;
    alarmFiredMin = false;
    noTone(BUZZER_PIN);
    lv_label_set_text(lv_obj_get_child(btnAlarmToggle, 0), "OFF");
    lv_obj_set_style_bg_color(btnAlarmToggle, lv_color_hex(0x333333), LV_PART_MAIN);
    lv_label_set_text(lblAlarmStatus, "Off");
    lv_obj_set_style_text_color(lblAlarmStatus, lv_color_hex(0x888888), 0);
    saveSettings();
}

static void alarm_hr_up_cb(lv_event_t *e)  { alarmHour   = (alarmHour + 1) % 24;   updateAlarmDisplay(); saveSettings(); }
static void alarm_hr_dn_cb(lv_event_t *e)  { alarmHour   = (alarmHour + 23) % 24;  updateAlarmDisplay(); saveSettings(); }
static void alarm_min_up_cb(lv_event_t *e) { alarmMinute = (alarmMinute + 1) % 60;  updateAlarmDisplay(); saveSettings(); }
static void alarm_min_dn_cb(lv_event_t *e) { alarmMinute = (alarmMinute + 59) % 60; updateAlarmDisplay(); saveSettings(); }

// ─── UI helper ───────────────────────────────────────────────────────────────
static lv_obj_t *makeBtn(lv_obj_t *parent, const char *label, lv_event_cb_t cb,
                          lv_coord_t x, lv_coord_t y, lv_coord_t w, lv_coord_t h) {
    lv_obj_t *btn = lv_btn_create(parent);
    lv_obj_set_size(btn, w, h);
    lv_obj_set_pos(btn, x, y);
    lv_obj_t *lbl = lv_label_create(btn);
    lv_label_set_text(lbl, label);
    lv_obj_center(lbl);
    lv_obj_add_event_cb(btn, cb, LV_EVENT_CLICKED, NULL);
    return btn;
}

// ─── Build LVGL UI (landscape 320x240, content 320x196) ─────────────────────
static void buildUI() {
    lv_style_init(&styleBig);
    lv_style_set_text_font(&styleBig, &lv_font_montserrat_48);

    lv_style_init(&styleMed);
    lv_style_set_text_font(&styleMed, &lv_font_montserrat_24);

    lv_obj_t *scr = lv_scr_act();
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x000000), LV_PART_MAIN);

    lv_obj_t *tv = lv_tabview_create(scr, LV_DIR_BOTTOM, TAB_H);
    lv_obj_set_size(tv, SCR_W, SCR_H);
    lv_obj_set_pos(tv, 0, 0);
    lv_obj_set_style_bg_color(tv, lv_color_hex(0x000000), LV_PART_MAIN);

    lv_obj_t *tabBtns = lv_tabview_get_tab_btns(tv);
    lv_obj_set_style_bg_color(tabBtns, lv_color_hex(0x0D0D1A), LV_PART_MAIN);
    lv_obj_set_style_border_width(tabBtns, 0, LV_PART_MAIN);
    lv_obj_set_style_text_color(tabBtns, lv_color_hex(0x666666), LV_PART_ITEMS);
    lv_obj_set_style_text_color(tabBtns, lv_color_hex(0x00BFFF), LV_PART_ITEMS | LV_STATE_CHECKED);
    lv_obj_set_style_border_side(tabBtns, LV_BORDER_SIDE_TOP, LV_PART_ITEMS | LV_STATE_CHECKED);
    lv_obj_set_style_border_color(tabBtns, lv_color_hex(0x00BFFF), LV_PART_ITEMS | LV_STATE_CHECKED);
    lv_obj_set_style_border_width(tabBtns, 2, LV_PART_ITEMS | LV_STATE_CHECKED);

    lv_obj_t *tabClock = lv_tabview_add_tab(tv, "Clock");
    lv_obj_t *tabSW    = lv_tabview_add_tab(tv, "Watch");
    lv_obj_t *tabTimer = lv_tabview_add_tab(tv, "Timer");
    lv_obj_t *tabAlarm = lv_tabview_add_tab(tv, "Alarm");

    lv_obj_t *tabs[] = { tabClock, tabSW, tabTimer, tabAlarm };
    for (int i = 0; i < 4; i++) {
        lv_obj_clear_flag(tabs[i], LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_set_style_bg_color(tabs[i], lv_color_hex(0x000000), LV_PART_MAIN);
        lv_obj_set_style_pad_all(tabs[i], 0, LV_PART_MAIN);
    }

    // ── Clock tab (320x196) ───────────────────────────────────────────────────
    // Large time centered, date below, sync status at bottom
    lblTime = lv_label_create(tabClock);
    lv_label_set_text(lblTime, "--:--:--");
    lv_obj_add_style(lblTime, &styleBig, 0);
    lv_obj_set_style_text_color(lblTime, lv_color_hex(0x00BFFF), 0);
    lv_obj_align(lblTime, LV_ALIGN_CENTER, 0, -30);

    lblDate = lv_label_create(tabClock);
    lv_label_set_text(lblDate, "Waiting for NTP...");
    lv_obj_add_style(lblDate, &styleMed, 0);
    lv_obj_set_style_text_color(lblDate, lv_color_hex(0xAAAAAA), 0);
    lv_obj_align(lblDate, LV_ALIGN_CENTER, 0, 30);

    lblSync = lv_label_create(tabClock);
    lv_label_set_text(lblSync, "Syncing...");
    lv_obj_set_style_text_color(lblSync, lv_color_hex(0xFFAA00), 0);
    lv_obj_align(lblSync, LV_ALIGN_BOTTOM_MID, 0, -8);

    // ── Stopwatch tab ─────────────────────────────────────────────────────────
    // Time on left, buttons stacked on right
    lblSW = lv_label_create(tabSW);
    lv_label_set_text(lblSW, "00:00:00.00");
    lv_obj_add_style(lblSW, &styleMed, 0);
    lv_obj_set_style_text_color(lblSW, lv_color_hex(0x00FF88), 0);
    lv_obj_align(lblSW, LV_ALIGN_LEFT_MID, 12, 0);

    btnSWStart = makeBtn(tabSW, "Start", sw_start_cb, 210, 30, 100, 55);
    makeBtn(tabSW, "Reset", sw_reset_cb, 210, 105, 100, 55);

    // ── Timer tab ─────────────────────────────────────────────────────────────
    // Large countdown left, adjust + control buttons right
    lblTimer = lv_label_create(tabTimer);
    lv_label_set_text(lblTimer, "01:00");
    lv_obj_add_style(lblTimer, &styleBig, 0);
    lv_obj_set_style_text_color(lblTimer, lv_color_hex(0xFF8800), 0);
    lv_obj_align(lblTimer, LV_ALIGN_LEFT_MID, 12, 0);

    // Right panel: 2×2 grid for adjust + control row (starts at x=172, each col 72px)
    const lv_coord_t RX = 172, RW = 70, RH = 44, RG = 4;
    makeBtn(tabTimer, "+1m", timer_plus_m_cb,  RX,        10, RW, RH);
    makeBtn(tabTimer, "+1s", timer_plus_s_cb,  RX+RW+RG,  10, RW, RH);
    makeBtn(tabTimer, "-1m", timer_minus_m_cb, RX,        58, RW, RH);
    makeBtn(tabTimer, "-1s", timer_minus_s_cb, RX+RW+RG,  58, RW, RH);

    // Control row: Start/Pause | Reset
    btnTimerStart = makeBtn(tabTimer, "Start", timer_start_cb, RX,       122, RW, 55);
    makeBtn(tabTimer, "Reset", timer_reset_cb,                 RX+RW+RG, 122, RW, 55);

    // ── Alarm tab ─────────────────────────────────────────────────────────────
    // Time centered, +H/-H left, +M/-M right, toggle + status below
    lblAlarmTime = lv_label_create(tabAlarm);
    lv_label_set_text(lblAlarmTime, "07:00");
    lv_obj_add_style(lblAlarmTime, &styleBig, 0);
    lv_obj_set_style_text_color(lblAlarmTime, lv_color_hex(0xFF4488), 0);
    lv_obj_align(lblAlarmTime, LV_ALIGN_CENTER, 0, -40);

    // Hour controls (left of centre)
    makeBtn(tabAlarm, "+H", alarm_hr_up_cb,  60, 10, 60, 44);
    makeBtn(tabAlarm, "-H", alarm_hr_dn_cb,  60, 58, 60, 44);
    // Minute controls (right of centre)
    makeBtn(tabAlarm, "+M", alarm_min_up_cb, 200, 10, 60, 44);
    makeBtn(tabAlarm, "-M", alarm_min_dn_cb, 200, 58, 60, 44);

    btnAlarmToggle = makeBtn(tabAlarm, alarmEnabled ? "ON " : "OFF",
                             alarm_toggle_cb, SCR_W / 2 - 45, 120, 90, 50);
    lv_obj_set_style_bg_color(btnAlarmToggle,
        alarmEnabled ? lv_color_hex(0x006600) : lv_color_hex(0x333333), LV_PART_MAIN);

    lblAlarmStatus = lv_label_create(tabAlarm);
    lv_label_set_text(lblAlarmStatus, alarmEnabled ? "Armed" : "Off");
    lv_obj_set_style_text_color(lblAlarmStatus,
        alarmEnabled ? lv_color_hex(0x00CC00) : lv_color_hex(0x888888), 0);
    lv_obj_align(lblAlarmStatus, LV_ALIGN_BOTTOM_MID, 0, -8);

    lv_obj_add_event_cb(tabAlarm, alarm_dismiss_cb, LV_EVENT_CLICKED, NULL);

    // Show loaded timer value
    updateTimerDisplay();
    updateAlarmDisplay();
}

// ─── Splash helper ───────────────────────────────────────────────────────────
static void showSplash(const char *line1, const char *line2, uint16_t color) {
    tft.fillScreen(TFT_BLACK);
    tft.setTextWrap(true);
    tft.setTextSize(2);
    tft.setTextColor(color, TFT_BLACK);
    tft.setCursor(10, 90);
    tft.println(line1);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.setCursor(10, 120);
    tft.println(line2);
}

// ─── Setup ───────────────────────────────────────────────────────────────────
void setup() {
    Serial.begin(115200);

    // Display — landscape
    tft.init();
    tft.setRotation(1);
    tft.fillScreen(TFT_BLACK);
    pinMode(TFT_BL, OUTPUT);
    digitalWrite(TFT_BL, HIGH);

    // Touch — landscape
    touchSPI.begin(T_CLK, T_MISO, T_MOSI, T_CS);
    ts.begin(touchSPI);
    ts.setRotation(1);

    // Buzzer
    pinMode(BUZZER_PIN, OUTPUT);
    noTone(BUZZER_PIN);

    // SD card
    sdSPI.begin(SD_CLK, SD_MISO, SD_MOSI, SD_CS);
    sdOK = SD.begin(SD_CS, sdSPI);
    if (sdOK) loadSettings();

    // WiFiManager
    showSplash("Connect to WiFi AP:", "TimeClock-Setup", TFT_CYAN);
    WiFiManager wm;
    wm.setConfigPortalTimeout(180);
    bool wifiOK = wm.autoConnect("TimeClock-Setup");

    if (wifiOK) {
        showSplash("WiFi connected!", "Syncing time...", TFT_GREEN);
        configTime(0, 0, "pool.ntp.org", "time.nist.gov");
        setenv("TZ", TZ_STRING, 1);
        tzset();
        struct tm ti;
        for (int i = 0; i < 50; i++) {
            if (getLocalTime(&ti, 100)) { ntpSynced = true; break; }
        }
    } else {
        showSplash("WiFi failed.", "No NTP sync.", TFT_RED);
        delay(2000);
    }

    // LVGL
    lv_init();
    lv_disp_draw_buf_init(&drawBuf, lvBuf, NULL, SCR_W * 10);

    lv_disp_drv_init(&dispDrv);
    dispDrv.hor_res  = SCR_W;
    dispDrv.ver_res  = SCR_H;
    dispDrv.flush_cb = disp_flush;
    dispDrv.draw_buf = &drawBuf;
    lv_disp_drv_register(&dispDrv);

    lv_indev_drv_init(&indevDrv);
    indevDrv.type    = LV_INDEV_TYPE_POINTER;
    indevDrv.read_cb = touch_read;
    lv_indev_drv_register(&indevDrv);

    buildUI();

    if (ntpSynced) {
        lv_label_set_text(lblSync, sdOK ? "NTP synced | SD OK" : "NTP synced");
        lv_obj_set_style_text_color(lblSync, lv_color_hex(0x00CC00), 0);
    } else if (!sdOK) {
        lv_label_set_text(lblSync, "No WiFi | No SD");
    }
}

// ─── Loop ─────────────────────────────────────────────────────────────────────
void loop() {
    lv_timer_handler();
    uint32_t now = millis();

    // ── Clock: update every second ───────────────────────────────────────────
    static uint32_t lastClockMs = 0;
    if (now - lastClockMs >= 1000) {
        lastClockMs = now;
        struct tm ti;
        if (getLocalTime(&ti, 0)) {
            if (!ntpSynced) {
                ntpSynced = true;
                lv_label_set_text(lblSync, sdOK ? "NTP synced | SD OK" : "NTP synced");
                lv_obj_set_style_text_color(lblSync, lv_color_hex(0x00CC00), 0);
            }
            char tbuf[9], dbuf[20];
            snprintf(tbuf, sizeof(tbuf), "%02d:%02d:%02d", ti.tm_hour, ti.tm_min, ti.tm_sec);
            strftime(dbuf, sizeof(dbuf), "%a %d %b %Y", &ti);
            lv_label_set_text(lblTime, tbuf);
            lv_label_set_text(lblDate, dbuf);

            if (alarmEnabled && !alarmRinging && ti.tm_sec == 0
                && ti.tm_hour == (int)alarmHour && ti.tm_min == (int)alarmMinute) {
                if (!alarmFiredMin) {
                    alarmRinging  = true;
                    alarmFiredMin = true;
                    alarmStartMs  = now;
                    lv_label_set_text(lblAlarmStatus, "WAKE UP!");
                    lv_obj_set_style_text_color(lblAlarmStatus, lv_color_hex(0xFF0000), 0);
                }
            }
            if (ti.tm_sec != 0) alarmFiredMin = false;
        }
    }

    // ── Alarm buzzer ─────────────────────────────────────────────────────────
    if (alarmRinging) {
        uint32_t elapsed = now - alarmStartMs;
        if (elapsed >= 60000) {
            alarmRinging  = false;
            alarmEnabled  = false;
            alarmFiredMin = false;
            noTone(BUZZER_PIN);
            lv_label_set_text(lv_obj_get_child(btnAlarmToggle, 0), "OFF");
            lv_obj_set_style_bg_color(btnAlarmToggle, lv_color_hex(0x333333), LV_PART_MAIN);
            lv_label_set_text(lblAlarmStatus, "Off");
            lv_obj_set_style_text_color(lblAlarmStatus, lv_color_hex(0x888888), 0);
            saveSettings();
        } else {
            tone(BUZZER_PIN, ((elapsed / 500) % 2) ? 2400 : 1800, 450);
        }
    }

    // ── Stopwatch ─────────────────────────────────────────────────────────────
    if (swRunning) {
        char buf[14];
        fmtStopwatch(buf, swElapsed + (now - swStartMs));
        lv_label_set_text(lblSW, buf);
    }

    // ── Timer countdown ───────────────────────────────────────────────────────
    if (timerRunning && !timerDone) {
        uint32_t elapsed = now - timerStartMs;
        if (elapsed >= timerRemainAtResume) {
            timerRemainMs  = 0;
            timerRunning   = false;
            timerDone      = true;
            timerBeepCount = 0;
            updateTimerDisplay();
            lv_label_set_text(lv_obj_get_child(btnTimerStart, 0), "Reset");
        } else {
            timerRemainMs = timerRemainAtResume - elapsed;
            updateTimerDisplay();
        }
    }

    // Timer done beep burst (6 beeps)
    if (timerDone && timerBeepCount < 6 && now - timerLastBeep >= 400) {
        timerLastBeep = now;
        timerBeepCount++;
        tone(BUZZER_PIN, 2600, 180);
    }
    if (!timerDone) timerBeepCount = 0;

    delay(5);
}
