/**
 * CAN Sniffer — LVGL 8.3 UI
 * Hardware: ESP32-EVB + ILI9341 240x320 + NS2009 touch
 * Screens: Splash → List → Detail
 */

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include "Adafruit_GFX.h"
#include "Adafruit_ILI9341.h"
#include "Board_Pinout.h"
#include "NS2009.h"
#include <ESP32CAN.h>
#include <CAN_config.h>
#include <lvgl.h>
#include <vector>
#include <algorithm>

// ── Dimensions (portrait) ────────────────────────────────────────────────────
#define SCR_W 240
#define SCR_H 320

// ── Touch calibration ────────────────────────────────────────────────────────
#define TS_RAW_XMIN 200
#define TS_RAW_XMAX 3800
#define TS_RAW_YMIN 200
#define TS_RAW_YMAX 3800

// ── CAN data model ───────────────────────────────────────────────────────────
#define MAX_ENTRIES 60
#define GRAPH_SLOTS 40

struct CanEntry
{
    uint32_t id;
    bool ext; // extended frame
    uint8_t dlc;
    uint8_t data[8];
    uint32_t count;
    unsigned long firstSeen;
    unsigned long lastSeen;
    // ring buffer of data[0] value for graphing
    int16_t graph[GRAPH_SLOTS];
    uint8_t graphHead;
};

// ── Hardware ─────────────────────────────────────────────────────────────────
static NS2009 TS(false, true);
static Adafruit_ILI9341 tft(TFT_CS, TFT_DC, TFT_MOSI, TFT_CLK, TFT_RST, TFT_MISO);

// ── LVGL ─────────────────────────────────────────────────────────────────────
static lv_disp_draw_buf_t draw_buf;
static lv_color_t lv_buf[SCR_W * 15];
static lv_disp_drv_t g_disp_drv;
static lv_disp_t *g_disp = nullptr;

// ── CAN shared state ─────────────────────────────────────────────────────────
CAN_device_t CAN_cfg;
static SemaphoreHandle_t frameMutex;
static std::vector<CanEntry> entries;
static int selIdx = -1;

// ── App state ─────────────────────────────────────────────────────────────────
static uint8_t curScreen = 0;
static unsigned long splashEnd = 0;
static unsigned long lastListMs = 0;
static bool navPending = false;
static uint8_t navTarget = 0;

// ── LEDC blink state ───────────────────────────────────────────────────────
static constexpr uint8_t LEDC_BLINK_PIN = 4;
static constexpr uint8_t LEDC_BLINK_CHAN = 0;
static constexpr uint32_t LEDC_BLINK_FREQ = 1000;
static constexpr uint8_t LEDC_BLINK_BITS = 8;
static constexpr uint32_t LEDC_BLINK_ON_MS = 5;
static constexpr uint32_t LEDC_BLINK_OFF_MS = 95;
static bool ledcBlinkOn = false;
static unsigned long ledcNextToggleMs = 0;

// ── Screen objects ────────────────────────────────────────────────────────────
static lv_obj_t *scr_splash = nullptr;
static lv_obj_t *scr_list = nullptr;
static lv_obj_t *scr_detail = nullptr;

// List screen widgets
static lv_obj_t *lbl_count = nullptr;
static lv_obj_t *cont_items = nullptr;

// Detail screen widgets
static lv_obj_t *lbl_det_hdr = nullptr;
static lv_obj_t *det_cont = nullptr;

// ═════════════════════════════════════════════════════════════════════════════
//  LVGL DRIVER CALLBACKS
// ═════════════════════════════════════════════════════════════════════════════

static void disp_flush(lv_disp_drv_t *drv, const lv_area_t *area, lv_color_t *px)
{
    uint32_t w = (uint32_t)(area->x2 - area->x1 + 1);
    uint32_t h = (uint32_t)(area->y2 - area->y1 + 1);
    tft.startWrite();
    tft.setAddrWindow(area->x1, area->y1, w, h);
    tft.writePixels((uint16_t *)px, w * h);
    tft.endWrite();
    lv_disp_flush_ready(drv);
}

static void touch_read(lv_indev_drv_t *drv, lv_indev_data_t *data)
{
    (void)drv;
    TS.Scan();
    if (TS.Touched)
    {
        data->state = LV_INDEV_STATE_PRESSED;
        data->point.x = (lv_coord_t)constrain(
            map(TS.X, TS_RAW_XMIN, TS_RAW_XMAX, 0, SCR_W - 1), 0, SCR_W - 1);
        data->point.y = (lv_coord_t)constrain(
            map(TS.Y, TS_RAW_YMIN, TS_RAW_YMAX, 0, SCR_H - 1), 0, SCR_H - 1);
    }
    else
    {
        data->state = LV_INDEV_STATE_RELEASED;
    }
}

// ═════════════════════════════════════════════════════════════════════════════
//  CAN RECEIVE TASK (core 0)
// ═════════════════════════════════════════════════════════════════════════════

static void canRxTask(void *)
{
    CAN_frame_t frame;
    while (true)
    {
        if (xQueueReceive(CAN_cfg.rx_queue, &frame, pdMS_TO_TICKS(10)) == pdTRUE)
        {
            uint32_t id = frame.MsgID;
            bool ext = (frame.FIR.B.FF == CAN_frame_ext);
            uint8_t dlc = frame.FIR.B.DLC;
            if (dlc > 8)
                dlc = 8;

            if (xSemaphoreTake(frameMutex, pdMS_TO_TICKS(5)) != pdTRUE)
                continue;

            bool found = false;
            for (auto &e : entries)
            {
                if (e.id == id && e.ext == ext)
                {
                    e.dlc = dlc;
                    memcpy(e.data, frame.data.u8, dlc);
                    e.count++;
                    e.lastSeen = millis();
                    // Push data[0] into ring buffer
                    e.graph[e.graphHead] = (dlc > 0) ? frame.data.u8[0] : 0;
                    e.graphHead = (uint8_t)((e.graphHead + 1) % GRAPH_SLOTS);
                    found = true;
                    break;
                }
            }
            if (!found && (int)entries.size() < MAX_ENTRIES)
            {
                CanEntry ne{};
                ne.id = id;
                ne.ext = ext;
                ne.dlc = dlc;
                memcpy(ne.data, frame.data.u8, dlc);
                ne.count = 1;
                ne.firstSeen = ne.lastSeen = millis();
                ne.graphHead = 0;
                for (int i = 0; i < GRAPH_SLOTS; i++)
                    ne.graph[i] = (dlc > 0) ? frame.data.u8[0] : 0;
                entries.push_back(ne);
            }
            xSemaphoreGive(frameMutex);
        }
    }
}

// ═════════════════════════════════════════════════════════════════════════════
//  NAVIGATION (deferred — safe to call from inside LVGL event callbacks)
// ═════════════════════════════════════════════════════════════════════════════

static void navigate(uint8_t target)
{
    navPending = true;
    navTarget = target;
}

// Forward declarations
static void showSplash();
static void showList();
static void showDetail();
static void refreshList();
static void refreshDetail();

static void doNavigate()
{
    if (!navPending)
        return;
    navPending = false;
    switch (navTarget)
    {
    case 0:
        showSplash();
        break;
    case 1:
        showList();
        break;
    case 2:
        showDetail();
        break;
    }
}

// ═════════════════════════════════════════════════════════════════════════════
//  EVENT HANDLERS
// ═════════════════════════════════════════════════════════════════════════════

static void evt_row_tap(lv_event_t *e)
{
    static unsigned long last = 0;
    if (millis() - last < 400)
        return;
    last = millis();
    lv_obj_t *row = lv_event_get_target(e);
    selIdx = (int)(uintptr_t)lv_obj_get_user_data(row);
    navigate(2);
}

static void evt_back_to_list(lv_event_t *e)
{
    (void)e;
    static unsigned long last = 0;
    if (millis() - last < 400)
        return;
    last = millis();
    navigate(1);
}

static void evt_clear_all(lv_event_t *e)
{
    (void)e;
    static unsigned long last = 0;
    if (millis() - last < 400)
        return;
    last = millis();
    xSemaphoreTake(frameMutex, portMAX_DELAY);
    entries.clear();
    selIdx = -1;
    xSemaphoreGive(frameMutex);
}

// ═════════════════════════════════════════════════════════════════════════════
//  SPLASH SCREEN
// ═════════════════════════════════════════════════════════════════════════════

static void buildSplash()
{
    scr_splash = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(scr_splash, lv_color_hex(0xFFFFFF), 0);
    lv_obj_clear_flag(scr_splash, LV_OBJ_FLAG_SCROLLABLE);

    // ── "SIEMENS" teal ────────────────────────────────────────────────────────
    lv_obj_t *ls = lv_label_create(scr_splash);
    lv_label_set_text(ls, "SIEMENS");
    lv_obj_set_style_text_color(ls, lv_color_hex(0x009999), 0);
    lv_obj_set_style_text_font(ls, &lv_font_montserrat_24, 0);
    lv_obj_align(ls, LV_ALIGN_TOP_MID, 0, 70);

    // ── "Healthineers" orange ─────────────────────────────────────────────────
    lv_obj_t *lh = lv_label_create(scr_splash);
    lv_label_set_text(lh, "Healthineers");
    lv_obj_set_style_text_color(lh, lv_color_hex(0xEB6600), 0);
    lv_obj_set_style_text_font(lh, &lv_font_montserrat_20, 0);
    lv_obj_align(lh, LV_ALIGN_TOP_MID, 0, 108);

    // ── Brand dot cluster (orange, right of text) ─────────────────────────────
    auto dot = [&](int cx, int cy, int r)
    {
        lv_obj_t *d = lv_obj_create(scr_splash);
        lv_obj_set_size(d, r * 2, r * 2);
        lv_obj_set_pos(d, cx - r, cy - r);
        lv_obj_set_style_radius(d, LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_bg_color(d, lv_color_hex(0xEB6600), 0);
        lv_obj_set_style_bg_opa(d, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(d, 0, 0);
        lv_obj_set_style_pad_all(d, 0, 0);
        lv_obj_set_style_shadow_width(d, 0, 0);
        lv_obj_clear_flag(d, LV_OBJ_FLAG_SCROLLABLE);
    };
    dot(176, 78, 4);
    dot(190, 72, 3);
    dot(202, 80, 5);
    dot(178, 96, 6);
    dot(196, 91, 4);
    dot(210, 98, 5);

    // ── Subtitle ──────────────────────────────────────────────────────────────
    lv_obj_t *ls2 = lv_label_create(scr_splash);
    lv_label_set_text(ls2, "CAN Bus Sniffer");
    lv_obj_set_style_text_color(ls2, lv_color_hex(0x444444), 0);
    lv_obj_set_style_text_font(ls2, &lv_font_montserrat_16, 0);
    lv_obj_align(ls2, LV_ALIGN_CENTER, 0, 20);

    // ── Teal LVGL spinner ─────────────────────────────────────────────────────
    lv_obj_t *spin = lv_spinner_create(scr_splash, 1400, 90);
    lv_obj_set_size(spin, 60, 60);
    lv_obj_align(spin, LV_ALIGN_CENTER, 0, 90);
    lv_obj_set_style_arc_color(spin, lv_color_hex(0x009999), LV_PART_INDICATOR);
    lv_obj_set_style_arc_width(spin, 6, LV_PART_INDICATOR);
    lv_obj_set_style_arc_color(spin, lv_color_hex(0xDDDDDD), LV_PART_MAIN);
    lv_obj_set_style_arc_width(spin, 6, LV_PART_MAIN);

    lv_obj_t *ll = lv_label_create(scr_splash);
    lv_label_set_text(ll, "Initialising CAN bus...");
    lv_obj_set_style_text_color(ll, lv_color_hex(0x009999), 0);
    lv_obj_set_style_text_font(ll, &lv_font_montserrat_12, 0);
    lv_obj_align(ll, LV_ALIGN_CENTER, 0, 140);

    lv_obj_t *lv = lv_label_create(scr_splash);
    lv_label_set_text(lv, "1000 kbps  |  CAN2.0A/B");
    lv_obj_set_style_text_color(lv, lv_color_hex(0x888888), 0);
    lv_obj_set_style_text_font(lv, &lv_font_montserrat_12, 0);
    lv_obj_align(lv, LV_ALIGN_BOTTOM_MID, 0, -12);
}

// ═════════════════════════════════════════════════════════════════════════════
//  LIST SCREEN
// ═════════════════════════════════════════════════════════════════════════════

static void buildList()
{
    scr_list = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(scr_list, lv_color_make(0x0D, 0x0D, 0x1A), 0);
    lv_obj_set_style_pad_all(scr_list, 0, 0);
    lv_obj_clear_flag(scr_list, LV_OBJ_FLAG_SCROLLABLE);

    // ── Header ────────────────────────────────────────────────────────────────
    lv_obj_t *hdr = lv_obj_create(scr_list);
    lv_obj_set_size(hdr, SCR_W, 44);
    lv_obj_set_pos(hdr, 0, 0);
    lv_obj_set_style_bg_color(hdr, lv_color_make(0x15, 0x15, 0x30), 0);
    lv_obj_set_style_border_side(hdr, LV_BORDER_SIDE_BOTTOM, 0);
    lv_obj_set_style_border_color(hdr, lv_color_hex(0x009999), 0);
    lv_obj_set_style_border_width(hdr, 2, 0);
    lv_obj_set_style_radius(hdr, 0, 0);
    lv_obj_set_style_pad_all(hdr, 0, 0);
    lv_obj_clear_flag(hdr, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *lbl_title = lv_label_create(hdr);
    lv_label_set_text(lbl_title, "CAN Sniffer");
    lv_obj_set_style_text_font(lbl_title, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(lbl_title, lv_color_hex(0x009999), 0);
    lv_obj_align(lbl_title, LV_ALIGN_LEFT_MID, 8, 0);

    lbl_count = lv_label_create(hdr);
    lv_label_set_text(lbl_count, "0 IDs");
    lv_obj_set_style_text_font(lbl_count, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(lbl_count, lv_color_make(0x80, 0x80, 0x80), 0);
    lv_obj_align(lbl_count, LV_ALIGN_RIGHT_MID, -8, 0);

    // ── Clear button (below header left, small) ───────────────────────────────
    lv_obj_t *btn_clr = lv_btn_create(scr_list);
    lv_obj_set_size(btn_clr, 60, 26);
    lv_obj_set_pos(btn_clr, 4, 48);
    lv_obj_set_style_bg_color(btn_clr, lv_color_make(0x8B, 0x00, 0x00), 0);
    lv_obj_set_style_radius(btn_clr, 4, 0);
    lv_obj_set_style_shadow_width(btn_clr, 0, 0);
    lv_obj_add_event_cb(btn_clr, evt_clear_all, LV_EVENT_PRESSED, NULL);
    lv_obj_t *lcl = lv_label_create(btn_clr);
    lv_label_set_text(lcl, "CLEAR");
    lv_obj_set_style_text_font(lcl, &lv_font_montserrat_12, 0);
    lv_obj_center(lcl);

    // ── Column header row ─────────────────────────────────────────────────────
    lv_obj_t *col_hdr = lv_obj_create(scr_list);
    lv_obj_set_size(col_hdr, SCR_W, 22);
    lv_obj_set_pos(col_hdr, 0, 76);
    lv_obj_set_style_bg_color(col_hdr, lv_color_make(0x1A, 0x1A, 0x35), 0);
    lv_obj_set_style_border_width(col_hdr, 0, 0);
    lv_obj_set_style_radius(col_hdr, 0, 0);
    lv_obj_set_style_pad_hor(col_hdr, 6, 0);
    lv_obj_set_style_pad_ver(col_hdr, 2, 0);
    lv_obj_clear_flag(col_hdr, LV_OBJ_FLAG_SCROLLABLE);

    static const char *col_labels[] = {"CAN ID", "Len", "Data (hex)", "Count"};
    static const int col_x[] = {0, 60, 90, 186};
    for (int i = 0; i < 4; i++)
    {
        lv_obj_t *cl = lv_label_create(col_hdr);
        lv_label_set_text(cl, col_labels[i]);
        lv_obj_set_style_text_font(cl, &lv_font_montserrat_12, 0);
        lv_obj_set_style_text_color(cl, lv_color_make(0x60, 0x60, 0x90), 0);
        lv_obj_set_pos(cl, col_x[i], 0);
    }

    // ── Scrollable frame list ─────────────────────────────────────────────────
    cont_items = lv_obj_create(scr_list);
    lv_obj_set_size(cont_items, SCR_W, SCR_H - 98);
    lv_obj_set_pos(cont_items, 0, 98);
    lv_obj_set_style_bg_color(cont_items, lv_color_make(0x0D, 0x0D, 0x1A), 0);
    lv_obj_set_style_border_width(cont_items, 0, 0);
    lv_obj_set_style_pad_all(cont_items, 2, 0);
    lv_obj_set_style_pad_row(cont_items, 2, 0);
    lv_obj_set_flex_flow(cont_items, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_scroll_dir(cont_items, LV_DIR_VER);
    lv_obj_set_scrollbar_mode(cont_items, LV_SCROLLBAR_MODE_ACTIVE);
}

// ═════════════════════════════════════════════════════════════════════════════
//  DETAIL SCREEN
// ═════════════════════════════════════════════════════════════════════════════

static void buildDetail()
{
    scr_detail = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(scr_detail, lv_color_make(0x0D, 0x0D, 0x1A), 0);
    lv_obj_set_style_pad_all(scr_detail, 0, 0);
    lv_obj_clear_flag(scr_detail, LV_OBJ_FLAG_SCROLLABLE);

    // ── Header ────────────────────────────────────────────────────────────────
    lv_obj_t *hdr = lv_obj_create(scr_detail);
    lv_obj_set_size(hdr, SCR_W, 44);
    lv_obj_set_pos(hdr, 0, 0);
    lv_obj_set_style_bg_color(hdr, lv_color_make(0x15, 0x15, 0x30), 0);
    lv_obj_set_style_border_side(hdr, LV_BORDER_SIDE_BOTTOM, 0);
    lv_obj_set_style_border_color(hdr, lv_color_hex(0x009999), 0);
    lv_obj_set_style_border_width(hdr, 2, 0);
    lv_obj_set_style_radius(hdr, 0, 0);
    lv_obj_set_style_pad_all(hdr, 0, 0);
    lv_obj_clear_flag(hdr, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *btn_back = lv_btn_create(hdr);
    lv_obj_set_size(btn_back, 64, 30);
    lv_obj_align(btn_back, LV_ALIGN_LEFT_MID, 4, 0);
    lv_obj_set_style_bg_color(btn_back, lv_color_hex(0x009999), 0);
    lv_obj_set_style_radius(btn_back, 6, 0);
    lv_obj_set_style_shadow_width(btn_back, 0, 0);
    lv_obj_add_event_cb(btn_back, evt_back_to_list, LV_EVENT_PRESSED, NULL);
    lv_obj_t *lb = lv_label_create(btn_back);
    lv_label_set_text(lb, LV_SYMBOL_LEFT " Back");
    lv_obj_set_style_text_font(lb, &lv_font_montserrat_12, 0);
    lv_obj_center(lb);

    lbl_det_hdr = lv_label_create(hdr);
    lv_label_set_text(lbl_det_hdr, "Frame Detail");
    lv_obj_set_style_text_font(lbl_det_hdr, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(lbl_det_hdr, lv_color_hex(0xFFFFFF), 0);
    lv_label_set_long_mode(lbl_det_hdr, LV_LABEL_LONG_CLIP);
    lv_obj_set_width(lbl_det_hdr, 110);
    lv_obj_align(lbl_det_hdr, LV_ALIGN_CENTER, 10, 0);

    // ── Scrollable detail rows ────────────────────────────────────────────────
    det_cont = lv_obj_create(scr_detail);
    lv_obj_set_size(det_cont, SCR_W, SCR_H - 44);
    lv_obj_set_pos(det_cont, 0, 44);
    lv_obj_set_style_bg_color(det_cont, lv_color_make(0x0D, 0x0D, 0x1A), 0);
    lv_obj_set_style_border_width(det_cont, 0, 0);
    lv_obj_set_style_pad_all(det_cont, 4, 0);
    lv_obj_set_style_pad_row(det_cont, 3, 0);
    lv_obj_set_flex_flow(det_cont, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_scroll_dir(det_cont, LV_DIR_VER);
    lv_obj_set_scrollbar_mode(det_cont, LV_SCROLLBAR_MODE_ACTIVE);
}

// ═════════════════════════════════════════════════════════════════════════════
//  SCREEN SHOW / REFRESH
// ═════════════════════════════════════════════════════════════════════════════

static void showSplash()
{
    curScreen = 0;
    lv_scr_load(scr_splash);
}

static void showList()
{
    curScreen = 1;
    refreshList();
    lv_scr_load(scr_list);
}

static void showDetail()
{
    curScreen = 2;
    refreshDetail();
    lv_scr_load(scr_detail);
}

// ── List refresh ─────────────────────────────────────────────────────────────
static void refreshList()
{
    if (!scr_list)
        return;

    // Snapshot under lock
    xSemaphoreTake(frameMutex, portMAX_DELAY);
    struct Snap
    {
        uint32_t id;
        bool ext;
        uint8_t dlc;
        uint8_t data[8];
        uint32_t count;
    };
    std::vector<Snap> snap;
    snap.reserve(entries.size());
    for (auto &e : entries)
        snap.push_back({e.id, e.ext, e.dlc, {}, e.count});
    for (int i = 0; i < (int)snap.size(); i++)
        memcpy(snap[i].data, entries[i].data, 8);
    xSemaphoreGive(frameMutex);

    // Count label
    char buf[24];
    snprintf(buf, sizeof(buf), "%d ID%s", (int)snap.size(), snap.size() == 1 ? "" : "s");
    lv_label_set_text(lbl_count, buf);

    // Rebuild rows
    lv_coord_t saved_y = lv_obj_get_scroll_y(cont_items);
    lv_obj_clean(cont_items);

    for (int i = 0; i < (int)snap.size(); i++)
    {
        const Snap &s = snap[i];
        bool alt = (i % 2 == 0);

        lv_obj_t *row = lv_obj_create(cont_items);
        lv_obj_set_size(row, SCR_W - 4, 36);
        lv_obj_set_style_bg_color(row,
                                  alt ? lv_color_make(0x18, 0x18, 0x2E) : lv_color_make(0x12, 0x12, 0x24), 0);
        lv_obj_set_style_bg_color(row, lv_color_make(0x28, 0x28, 0x48), LV_STATE_PRESSED);
        lv_obj_set_style_border_width(row, 0, 0);
        lv_obj_set_style_radius(row, 4, 0);
        lv_obj_set_style_pad_hor(row, 4, 0);
        lv_obj_set_style_pad_ver(row, 2, 0);
        lv_obj_set_user_data(row, (void *)(uintptr_t)i);
        lv_obj_add_flag(row, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_event_cb(row, evt_row_tap, LV_EVENT_PRESSED, NULL);
        lv_obj_clear_flag(row, LV_OBJ_FLAG_SCROLLABLE);

        // CAN ID column
        char id_buf[12];
        if (s.ext)
            snprintf(id_buf, sizeof(id_buf), "%08lX", (unsigned long)s.id);
        else
            snprintf(id_buf, sizeof(id_buf), "%03lX", (unsigned long)s.id);

        lv_obj_t *lid = lv_label_create(row);
        lv_label_set_text(lid, id_buf);
        lv_obj_set_style_text_font(lid, &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(lid, lv_color_hex(0x009999), 0);
        lv_obj_set_pos(lid, 0, 0);

        // DLC column
        char dlc_buf[4];
        snprintf(dlc_buf, sizeof(dlc_buf), "%d", s.dlc);
        lv_obj_t *ldlc = lv_label_create(row);
        lv_label_set_text(ldlc, dlc_buf);
        lv_obj_set_style_text_font(ldlc, &lv_font_montserrat_12, 0);
        lv_obj_set_style_text_color(ldlc, lv_color_make(0xAA, 0xAA, 0xAA), 0);
        lv_obj_set_pos(ldlc, 58, 2);

        // Data bytes column
        char data_buf[28] = "";
        for (int b = 0; b < s.dlc && b < 8; b++)
        {
            char hx[4];
            snprintf(hx, sizeof(hx), b ? " %02X" : "%02X", s.data[b]);
            strcat(data_buf, hx);
        }
        lv_obj_t *ldat = lv_label_create(row);
        lv_label_set_text(ldat, data_buf);
        lv_obj_set_style_text_font(ldat, &lv_font_montserrat_12, 0);
        lv_obj_set_style_text_color(ldat, lv_color_make(0xEE, 0xEE, 0xEE), 0);
        lv_obj_set_pos(ldat, 86, 2);

        // Count column
        char cnt_buf[10];
        snprintf(cnt_buf, sizeof(cnt_buf), "%lu", (unsigned long)s.count);
        lv_obj_t *lcnt = lv_label_create(row);
        lv_label_set_text(lcnt, cnt_buf);
        lv_obj_set_style_text_font(lcnt, &lv_font_montserrat_12, 0);
        lv_obj_set_style_text_color(lcnt, lv_color_make(0x80, 0x80, 0x80), 0);
        lv_obj_set_pos(lcnt, 184, 2);
    }

    lv_obj_scroll_to_y(cont_items, saved_y, LV_ANIM_OFF);
}

// ── Detail helper: add one key/value row ─────────────────────────────────────
static void addRow(lv_obj_t *parent, const char *key, const char *val,
                   lv_color_t valCol, bool alt)
{
    lv_obj_t *row = lv_obj_create(parent);
    lv_obj_set_size(row, SCR_W - 8, LV_SIZE_CONTENT);
    lv_obj_set_style_min_height(row, 30, 0);
    lv_obj_set_style_bg_color(row,
                              alt ? lv_color_make(0x18, 0x18, 0x30) : lv_color_make(0x12, 0x12, 0x24), 0);
    lv_obj_set_style_border_width(row, 0, 0);
    lv_obj_set_style_radius(row, 4, 0);
    lv_obj_set_style_pad_hor(row, 8, 0);
    lv_obj_set_style_pad_ver(row, 4, 0);
    lv_obj_clear_flag(row, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *k = lv_label_create(row);
    lv_label_set_text(k, key);
    lv_obj_set_style_text_font(k, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(k, lv_color_make(0x64, 0xB5, 0xF6), 0);
    lv_obj_set_width(k, 78);
    lv_obj_align(k, LV_ALIGN_TOP_LEFT, 0, 0);

    lv_obj_t *v = lv_label_create(row);
    lv_label_set_text(v, val);
    lv_obj_set_style_text_font(v, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(v, valCol, 0);
    lv_obj_set_width(v, SCR_W - 8 - 78 - 8);
    lv_label_set_long_mode(v, LV_LABEL_LONG_WRAP);
    lv_obj_align(v, LV_ALIGN_TOP_LEFT, 80, 0);
}

// ── Detail refresh ────────────────────────────────────────────────────────────
static void refreshDetail()
{
    if (!scr_detail || !det_cont)
        return;
    if (selIdx < 0)
        return;

    // Snapshot
    xSemaphoreTake(frameMutex, portMAX_DELAY);
    if (selIdx >= (int)entries.size())
    {
        xSemaphoreGive(frameMutex);
        navigate(1);
        return;
    }
    CanEntry e = entries[selIdx];
    xSemaphoreGive(frameMutex);

    // Update header
    char hdr[20];
    snprintf(hdr, sizeof(hdr), e.ext ? "ID %08lX" : "ID %03lX", (unsigned long)e.id);
    lv_label_set_text(lbl_det_hdr, hdr);

    lv_obj_clean(det_cont);

    // Frame type
    addRow(det_cont, "Type",
           e.ext ? "CAN 2.0B (29-bit)" : "CAN 2.0A (11-bit)",
           lv_color_make(0xFF, 0xFF, 0xFF), false);

    // CAN ID
    char id_s[12];
    snprintf(id_s, sizeof(id_s), e.ext ? "0x%08lX" : "0x%03lX", (unsigned long)e.id);
    addRow(det_cont, "CAN ID", id_s, lv_color_hex(0x009999), true);

    // DLC
    char dlc_s[4];
    snprintf(dlc_s, sizeof(dlc_s), "%d", e.dlc);
    addRow(det_cont, "Length", dlc_s, lv_color_make(0xFF, 0xFF, 0xFF), false);

    // Raw data (hex)
    char raw[28] = "";
    for (int b = 0; b < e.dlc && b < 8; b++)
    {
        char hx[4];
        snprintf(hx, sizeof(hx), b ? " %02X" : "%02X", e.data[b]);
        strcat(raw, hx);
    }
    addRow(det_cont, "Data (hex)", raw, lv_color_make(0xEE, 0xEE, 0xEE), true);

    // Raw data (dec)
    char dec_s[48] = "";
    for (int b = 0; b < e.dlc && b < 8; b++)
    {
        char tmp[6];
        snprintf(tmp, sizeof(tmp), b ? " %d" : "%d", e.data[b]);
        strcat(dec_s, tmp);
    }
    addRow(det_cont, "Data (dec)", dec_s, lv_color_make(0xCC, 0xCC, 0xCC), false);

    // Packet count
    char cnt[12];
    snprintf(cnt, sizeof(cnt), "%lu", (unsigned long)e.count);
    addRow(det_cont, "Packets", cnt, lv_color_make(0xFF, 0xFF, 0xFF), true);

    // Time since last seen
    unsigned long age = (millis() - e.lastSeen) / 1000UL;
    char age_s[16];
    snprintf(age_s, sizeof(age_s), "%lus ago", age);
    addRow(det_cont, "Last seen", age_s, lv_color_make(0xAA, 0xAA, 0xAA), false);

    // Total on-bus time
    unsigned long dur = (e.lastSeen - e.firstSeen) / 1000UL;
    char dur_s[16];
    snprintf(dur_s, sizeof(dur_s), "%lus", dur);
    addRow(det_cont, "On-bus time", dur_s, lv_color_make(0xAA, 0xAA, 0xAA), true);

    // Rate estimate
    if (dur > 0)
    {
        float hz = (float)e.count / (float)dur;
        char hz_s[16];
        snprintf(hz_s, sizeof(hz_s), "%.1f msg/s", hz);
        addRow(det_cont, "Rate", hz_s, lv_color_make(0xFF, 0xFF, 0xFF), false);
    }

    // Data byte breakdown
    for (int b = 0; b < e.dlc && b < 8; b++)
    {
        char key[8], val[32];
        snprintf(key, sizeof(key), "Byte %d", b);
        snprintf(val, sizeof(val), "0x%02X  %d  0b%08d",
                 e.data[b], e.data[b],
                 // naive binary representation for display
                 ((e.data[b] >> 7) & 1) * 10000000 + ((e.data[b] >> 6) & 1) * 1000000 +
                     ((e.data[b] >> 5) & 1) * 100000 + ((e.data[b] >> 4) & 1) * 10000 +
                     ((e.data[b] >> 3) & 1) * 1000 + ((e.data[b] >> 2) & 1) * 100 +
                     ((e.data[b] >> 1) & 1) * 10 + (e.data[b] & 1));
        addRow(det_cont, key, val, lv_color_make(0xEE, 0xEE, 0xEE), b % 2 == 0);
    }
}

// ═════════════════════════════════════════════════════════════════════════════
//  SETUP
// ═════════════════════════════════════════════════════════════════════════════

void setup()
{
    Serial.begin(115200);

    ledcSetup(LEDC_BLINK_CHAN, LEDC_BLINK_FREQ, LEDC_BLINK_BITS);
    ledcAttachPin(LEDC_BLINK_PIN, LEDC_BLINK_CHAN);
    ledcWrite(LEDC_BLINK_CHAN, 0);
    ledcNextToggleMs = millis();
    Serial.printf("GPIO %u LEDC blink initialized: OFF\n", LEDC_BLINK_PIN);

    // ── CAN init ──────────────────────────────────────────────────────────────
    frameMutex = xSemaphoreCreateMutex();
    CAN_cfg.speed = CAN_SPEED_1000KBPS;
    CAN_cfg.tx_pin_id = GPIO_NUM_5;
    CAN_cfg.rx_pin_id = GPIO_NUM_35;
    CAN_cfg.rx_queue = xQueueCreate(20, sizeof(CAN_frame_t));
    ESP32Can.CANInit();
    xTaskCreatePinnedToCore(canRxTask, "canRx", 4096, NULL, 2, NULL, 0);

    // ── Display ───────────────────────────────────────────────────────────────
    tft.begin();
    tft.setRotation(0); // portrait 240×320
    tft.fillScreen(0xFFFF);

    Wire.begin();

    // ── LVGL ─────────────────────────────────────────────────────────────────
    lv_init();
    lv_disp_draw_buf_init(&draw_buf, lv_buf, NULL, SCR_W * 15);

    lv_disp_drv_init(&g_disp_drv);
    g_disp_drv.hor_res = SCR_W;
    g_disp_drv.ver_res = SCR_H;
    g_disp_drv.flush_cb = disp_flush;
    g_disp_drv.draw_buf = &draw_buf;
    g_disp = lv_disp_drv_register(&g_disp_drv);

    static lv_indev_drv_t indev_drv;
    lv_indev_drv_init(&indev_drv);
    indev_drv.type = LV_INDEV_TYPE_POINTER;
    indev_drv.read_cb = touch_read;
    lv_indev_drv_register(&indev_drv);

    lv_theme_t *th = lv_theme_default_init(g_disp,
                                           lv_color_hex(0x009999),
                                           lv_color_hex(0xEB6600),
                                           true, // dark mode
                                           &lv_font_montserrat_14);
    lv_disp_set_theme(g_disp, th);

    // ── Build all screens once ────────────────────────────────────────────────
    buildSplash();
    buildList();
    buildDetail();

    // ── Start on splash for 3 s ───────────────────────────────────────────────
    splashEnd = millis() + 3000;
    showSplash();
}

// ═════════════════════════════════════════════════════════════════════════════
//  LOOP
// ═════════════════════════════════════════════════════════════════════════════

void loop()
{
    unsigned long now = millis();

    if (now >= ledcNextToggleMs)
    {
        ledcBlinkOn = !ledcBlinkOn;
        ledcWrite(LEDC_BLINK_CHAN, ledcBlinkOn ? 255 : 0);
        ledcNextToggleMs = now + (ledcBlinkOn ? LEDC_BLINK_ON_MS : LEDC_BLINK_OFF_MS);
        Serial.printf("GPIO %u LEDC: %s\n", LEDC_BLINK_PIN, ledcBlinkOn ? "ON" : "OFF");
    }

    lv_task_handler();

    // Auto-leave splash
    if (curScreen == 0 && now >= splashEnd)
        navigate(1);

    // Refresh list every 500 ms while it's visible
    if (curScreen == 1 && now - lastListMs > 500)
    {
        lastListMs = now;
        refreshList();
    }

    // Refresh detail every 1 s while it's visible
    if (curScreen == 2 && now - lastListMs > 1000)
    {
        lastListMs = now;
        refreshDetail();
    }

    // Execute deferred navigation (safe outside LVGL event callbacks)
    doNavigate();

    delay(5);
}
