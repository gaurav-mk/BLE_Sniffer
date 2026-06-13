/**
 * BLE Sniffer — LVGL 8.3 UI on CYD (ESP32-2432S028R / ILI9341 240×320)
 *
 * Screens:
 *   0 – Splash    (2 s)
 *   1 – Device List (scrollable, sorted by RSSI every 2 s)
 *   2 – Device Detail (table layout, tap row → detail, "Graph" button)
 *   3 – RSSI Graph  (20-second time window, 500 ms slots, portrait)
 *
 * BLE scanning runs on core 0 (NimBLE task).
 * All LVGL calls are on core 1 (loop()).
 * Device vector is protected by a FreeRTOS mutex.
 */

#include <Arduino.h>
#include <SPI.h>
#include <TFT_eSPI.h>
#include <XPT2046_Touchscreen.h>
#include <NimBLEDevice.h>
#include <lvgl.h>
#include <vector>
#include <algorithm>

// ─── Touch hardware (VSPI) ───────────────────────────────────────────────────
#define T_CS   33
#define T_IRQ  36
#define T_CLK  25
#define T_MISO 39
#define T_MOSI 32

// Portrait touch calibration
#define T_X_MIN 340
#define T_X_MAX 3860
#define T_Y_MIN 290
#define T_Y_MAX 3870

// Landscape touch calibration (ts.setRotation(1) swaps axes)
#define L_X_MIN 3805
#define L_X_MAX  225
#define L_Y_MIN  340
#define L_Y_MAX 3860

// ─── Constants ───────────────────────────────────────────────────────────────
static const uint16_t SCR_W       = 240;
static const uint16_t SCR_H       = 320;
static const uint16_t LND_W       = 320;  // landscape
static const uint16_t LND_H       = 240;
static const uint8_t  GRAPH_SLOTS = 40;
static const uint32_t SLOT_MS     = 500;
static const uint8_t  MAX_DEVS    = 25;
static const int      RSSI_FLOOR  = -95; // ignore devices weaker than this (noise reduction)

// ─── Device data ─────────────────────────────────────────────────────────────
struct Device {
    // Core identity
    String   mac, name, addrType;
    int      rssi;
    uint32_t packets;
    unsigned long lastSeen, firstSeen;

    // Optional advertisement fields
    bool     haveTxPower;   int8_t   txPower;
    bool     haveAppear;    uint16_t appearance;
    bool     haveMfr;       uint16_t mfrCode;  String mfrData;
    bool     haveAdvInt;    uint32_t advIntervalMs;
    bool     connectable;
    String   serviceUUIDs;  // comma-separated, may be empty

    // RSSI stats
    int8_t   rssiMin, rssiMax;
    int32_t  rssiSum;  uint32_t rssiCount;

    // Graph ring buffer
    int8_t   graphSlots[GRAPH_SLOTS];
    bool     graphHasPoint[GRAPH_SLOTS];
    uint8_t  graphHead;
    int8_t   curSlotRSSI;
    bool     curSlotHasData;
    int8_t   lastKnownRSSI;
    int8_t   lastRSSIBeforeWindow;
};

// ─── Hardware globals ─────────────────────────────────────────────────────────
static TFT_eSPI         tft;
static SPIClass         touchSPI(VSPI);
static XPT2046_Touchscreen ts(T_CS, T_IRQ);

// ─── Shared state (mutex-protected) ──────────────────────────────────────────
static SemaphoreHandle_t devMutex;
static std::vector<Device> devices;
static int selDev = -1;       // selected device index in sorted list

// ─── App state ───────────────────────────────────────────────────────────────
static uint8_t       curScreen      = 0;
static unsigned long splashEnd      = 0;
static unsigned long lastSlotMs     = 0;
static unsigned long lastSortMs     = 0;
static bool          isLandscape    = false;
// Deferred graph-exit: can't call lv_disp_drv_update inside an LVGL event cb
static bool          needExitGraph        = false;
// Deferred device flush: taking portMAX_DELAY mutex inside an LVGL event cb stalls
static bool          needFlushOtherDevs   = false;
// Deferred track-mode entry: creates a placeholder device and opens detail
static bool          needTrackMode        = false;

// ─── LVGL driver — kept global so we can update resolution at runtime ────────
static lv_disp_draw_buf_t draw_buf;
static lv_color_t         lv_buf[LND_W * 20]; // 320×20 covers both orientations
static lv_disp_drv_t      g_disp_drv;
static lv_disp_t         *g_disp = nullptr;

// ─── Screen objects ───────────────────────────────────────────────────────────
static lv_obj_t *scr_splash  = nullptr;
static lv_obj_t *scr_list    = nullptr;
static lv_obj_t *scr_detail  = nullptr;
static lv_obj_t *scr_graph   = nullptr;  // rebuilt each time landscape entered

// List screen
static lv_obj_t *lbl_devcount = nullptr;
static lv_obj_t *cont_items   = nullptr;

static lv_obj_t *lbl_det_hdr  = nullptr;

// Detail screen — dynamic row container + connect button
static lv_obj_t *scr_detail_cont = nullptr;  // scrollable rows (cleaned on refresh)
static lv_obj_t *btn_connect     = nullptr;
static lv_obj_t *lbl_connect     = nullptr;

// Graph screen (pointers valid only while scr_graph exists)
static lv_obj_t          *chart          = nullptr;
static lv_chart_series_t *chart_ser      = nullptr;
static lv_obj_t          *lbl_graph_dev  = nullptr;
static lv_obj_t          *lbl_graph_rssi = nullptr;
static lv_coord_t         graph_data[GRAPH_SLOTS];
static bool               graph_real[GRAPH_SLOTS]; // true = real beacon slot

// ─── BLE connection state ────────────────────────────────────────────────────
enum ConnState : uint8_t { CONN_IDLE, CONN_CONNECTING, CONN_CONNECTED, CONN_FAILED };
static volatile ConnState g_connState = CONN_IDLE;
static NimBLEClient      *g_bleClient = nullptr;
// GATT data filled by connectTask, read by refreshDetail
static bool   g_haveBattery = false;
static uint8_t g_battery    = 0;
static String  g_gattMfr, g_gattModel, g_gattFW, g_gattHW, g_gattSerial;

// ─── MAC filter ───────────────────────────────────────────────────────────────
static lv_obj_t *scr_mac_filter  = nullptr;
static lv_obj_t *lbl_mac_display = nullptr;
static char      g_macBuf[13]    = "";   // up to 12 hex chars, no colons
static int       g_macLen        = 0;
static String    g_filterMac     = "";   // "xx:xx:xx:xx:xx:xx" (NimBLE lower-case)
static bool      g_filterActive  = false;

// ═══════════════════════════════════════════════════════════════════════════════
//  LVGL DRIVER CALLBACKS
// ═══════════════════════════════════════════════════════════════════════════════

static void disp_flush(lv_disp_drv_t *drv, const lv_area_t *area, lv_color_t *px) {
    uint32_t w = (uint32_t)(area->x2 - area->x1 + 1);
    uint32_t h = (uint32_t)(area->y2 - area->y1 + 1);
    tft.startWrite();
    tft.setAddrWindow(area->x1, area->y1, w, h);
    tft.pushColors((uint16_t *)px, w * h, true); // true = byte-swap for ILI9341
    tft.endWrite();
    lv_disp_flush_ready(drv);
}

static void touch_read(lv_indev_drv_t *drv, lv_indev_data_t *data) {
    (void)drv;
    if (ts.touched()) {
        TS_Point p = ts.getPoint();
        int x, y;
        if (isLandscape) {
            // X axis is physically mirrored vs display: swap the from-range
            x = map(p.x, L_X_MAX, L_X_MIN, 0, LND_W - 1);
            y = map(p.y, L_Y_MIN, L_Y_MAX, 0, LND_H - 1);
            x = constrain(x, 0, LND_W - 1);
            y = constrain(y, 0, LND_H - 1);
        } else {
            x = map(p.x, T_X_MIN, T_X_MAX, 0, SCR_W - 1);
            y = map(p.y, T_Y_MIN, T_Y_MAX, 0, SCR_H - 1);
            x = constrain(x, 0, SCR_W - 1);
            y = constrain(y, 0, SCR_H - 1);
        }
        data->point.x = (lv_coord_t)x;
        data->point.y = (lv_coord_t)y;
        data->state   = LV_INDEV_STATE_PR;
    } else {
        data->state = LV_INDEV_STATE_REL;
    }
}

// ═══════════════════════════════════════════════════════════════════════════════
//  BLE SCANNER (runs on core 0)
// ═══════════════════════════════════════════════════════════════════════════════

class BLECallback : public NimBLEAdvertisedDeviceCallbacks {
    void onResult(NimBLEAdvertisedDevice *adv) override {
        int rssi = adv->getRSSI();
        if (rssi < RSSI_FLOOR) return; // ignore distant noise — saves heap and CPU

        String mac  = String(adv->getAddress().toString().c_str());
        // MAC filter: if active, skip devices that don't match. 'x' = wildcard digit.
        if (g_filterActive) {
            bool _match = (mac.length() == g_filterMac.length());
            for (int _i = 0; _match && _i < (int)g_filterMac.length(); _i++) {
                char fc = g_filterMac[_i];
                if (fc == 'x') continue;        // wildcard — matches any hex digit
                if (fc != mac[_i]) _match = false;
            }
            if (!_match) return;
        }
        String name = adv->haveName() ? String(adv->getName().c_str()) : "";
        String atyp = (adv->getAddressType() == BLE_ADDR_PUBLIC) ? "Public" : "Random";
        int8_t r8   = (int8_t)constrain(rssi, -128, 127);

        // Optional advertisement fields
        bool    hasTx  = adv->haveTXPower();
        int8_t  txPow  = hasTx ? adv->getTXPower() : 0;
        bool    hasApp = adv->haveAppearance();
        uint16_t appear = hasApp ? adv->getAppearance() : 0;
        bool    hasMfr = adv->haveManufacturerData();
        uint16_t mfrCode = 0;
        String   mfrHex  = "";
        if (hasMfr) {
            std::string raw = adv->getManufacturerData();
            if (raw.length() >= 2)
                mfrCode = (uint8_t)raw[0] | ((uint16_t)(uint8_t)raw[1] << 8);
            char hbuf[4];
            for (size_t i = 0; i < min(raw.length(), (size_t)8); i++) {
                snprintf(hbuf, sizeof(hbuf), "%02X", (uint8_t)raw[i]);
                mfrHex += hbuf;
                if (i + 1 < min(raw.length(), (size_t)8)) mfrHex += ' ';
            }
        }
        bool     hasInt = adv->haveAdvInterval();
        uint32_t advMs  = hasInt ? (uint32_t)adv->getAdvInterval() * 625 / 1000 : 0;
        bool     conn   = adv->isConnectable();

        // Collect all advertised service UUIDs
        String svcStr = "";
        size_t nuuids = adv->getServiceUUIDCount();
        for (size_t i = 0; i < nuuids && svcStr.length() < 96; i++) {
            if (i) svcStr += '\n';
            svcStr += String(adv->getServiceUUID(i).toString().c_str());
        }

        // 5 ms timeout: if loop() holds the mutex (e.g. during pruneAndSort),
        // skip this advertisement rather than stalling the BLE stack.
        // The device will be picked up on its next beacon.
        if (xSemaphoreTake(devMutex, pdMS_TO_TICKS(5)) != pdTRUE) return;
        bool found = false;
        for (auto &d : devices) {
            if (d.mac == mac) {
                d.rssi = rssi; d.lastSeen = millis(); d.packets++;
                if (name.length()) d.name = name;
                // Update optional fields (keep best/latest values)
                if (hasTx)  { d.haveTxPower = true; d.txPower = txPow; }
                if (hasApp) { d.haveAppear  = true; d.appearance = appear; }
                if (hasMfr) { d.haveMfr = true; d.mfrCode = mfrCode; d.mfrData = mfrHex; }
                if (hasInt) { d.haveAdvInt = true; d.advIntervalMs = advMs; }
                d.connectable = conn;
                if (svcStr.length()) d.serviceUUIDs = svcStr;
                // RSSI stats
                if (r8 < d.rssiMin) d.rssiMin = r8;
                if (r8 > d.rssiMax) d.rssiMax = r8;
                d.rssiSum += r8; d.rssiCount++;
                // Graph
                d.curSlotRSSI    = r8;
                d.curSlotHasData = true;
                d.lastKnownRSSI  = r8;
                found = true;
                break;
            }
        }
        if (!found && (int)devices.size() < MAX_DEVS) {
            Device nd{};
            nd.mac = mac; nd.name = name; nd.addrType = atyp;
            nd.rssi = rssi; nd.lastSeen = nd.firstSeen = millis(); nd.packets = 1;
            nd.haveTxPower = hasTx; nd.txPower = txPow;
            nd.haveAppear  = hasApp; nd.appearance = appear;
            nd.haveMfr     = hasMfr; nd.mfrCode = mfrCode; nd.mfrData = mfrHex;
            nd.haveAdvInt  = hasInt; nd.advIntervalMs = advMs;
            nd.connectable = conn;
            nd.serviceUUIDs = svcStr;
            nd.rssiMin = nd.rssiMax = r8;
            nd.rssiSum = r8; nd.rssiCount = 1;
            for (int i = 0; i < GRAPH_SLOTS; i++) {
                nd.graphSlots[i] = r8; nd.graphHasPoint[i] = false;
            }
            nd.graphHead = 0;
            nd.curSlotRSSI = r8; nd.curSlotHasData = true;
            nd.lastKnownRSSI = r8; nd.lastRSSIBeforeWindow = r8;
            devices.push_back(nd);
        }
        xSemaphoreGive(devMutex);
    }
};
static BLECallback bleCallback;

static void bleTask(void *) {
    NimBLEDevice::init("");
    NimBLEScan *scan = NimBLEDevice::getScan();
    scan->setAdvertisedDeviceCallbacks(&bleCallback, true);
    scan->setActiveScan(true);
    scan->setInterval(100);
    scan->setWindow(99);
    // Restart scan every 30 s so NimBLE's internal host stays healthy
    while (true) {
        scan->start(30, nullptr, false);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

// ═══════════════════════════════════════════════════════════════════════════════
//  DATA MANAGEMENT (called from loop / core 1)
// ═══════════════════════════════════════════════════════════════════════════════

static void advanceSlots() {
    xSemaphoreTake(devMutex, portMAX_DELAY);
    for (auto &d : devices) {
        uint8_t h = d.graphHead;
        // Before overwriting, save the outgoing slot's value so refreshGraph()
        // can seed the leading flat line without jumping when old beacons scroll off.
        if (d.graphHasPoint[h]) d.lastRSSIBeforeWindow = d.graphSlots[h];
        d.graphSlots[h]    = d.curSlotHasData ? d.curSlotRSSI : d.lastKnownRSSI;
        d.graphHasPoint[h] = d.curSlotHasData;
        d.graphHead        = (uint8_t)((h + 1) % GRAPH_SLOTS);
        d.curSlotHasData   = false;
    }
    xSemaphoreGive(devMutex);
}

static void pruneAndSort() {
    unsigned long now = millis();
    xSemaphoreTake(devMutex, portMAX_DELAY);

    // Record selected MAC before any changes
    String selMac = (selDev >= 0 && selDev < (int)devices.size())
                        ? devices[selDev].mac : "";

    // Remove devices not seen in the last 10 seconds.
    // Never prune the selected device while the user is viewing detail or graph —
    // that would freeze the graph or blank the detail screen mid-view.
    devices.erase(
        std::remove_if(devices.begin(), devices.end(),
            [&](const Device &d) {
                if (d.mac == selMac && (curScreen == 2 || curScreen == 3)) return false;
                return (now - d.lastSeen) > 10000UL;
            }),
        devices.end());

    // Sort remaining devices strongest-first
    std::sort(devices.begin(), devices.end(),
        [](const Device &a, const Device &b){ return a.rssi > b.rssi; });

    // Re-locate the selected device after sort
    selDev = -1;
    if (selMac.length()) {
        for (int i = 0; i < (int)devices.size(); i++) {
            if (devices[i].mac == selMac) { selDev = i; break; }
        }
    }
    xSemaphoreGive(devMutex);
}

// ═══════════════════════════════════════════════════════════════════════════════
//  COLOUR HELPERS
// ═══════════════════════════════════════════════════════════════════════════════

static lv_color_t rssiColor(int rssi) {
    if (rssi >= -60) return lv_color_make(0x4C, 0xAF, 0x50);
    if (rssi >= -80) return lv_color_make(0xFF, 0xC1, 0x07);
    return                 lv_color_make(0xF4, 0x43, 0x36);
}

static const char *rssiBar(int rssi) {
    if (rssi >= -55) return "||||";
    if (rssi >= -67) return "|||.";
    if (rssi >= -80) return "||..";
    if (rssi >= -90) return "|...";
    return                  "....";
}

static const char *companyName(uint16_t code) {
    switch (code) {
        case 0x004C: return "Apple";
        case 0x0006: return "Microsoft";
        case 0x0075: return "Samsung";
        case 0x00E0: return "Google";
        case 0x01FF: return "Nordic Semi";
        case 0x0499: return "Ruuvi";
        case 0x02E5: return "Espressif";
        case 0x0059: return "Nordic Semi";
        case 0x0157: return "Huawei";
        case 0x0171: return "Amazon";
        case 0x038F: return "Xiaomi";
        case 0x0010: return "Broadcom";
        case 0x004F: return "Bose";
        case 0x00D7: return "Jabra";
        default:     return nullptr; // caller falls back to hex
    }
}

static const char *appearanceName(uint16_t app) {
    switch (app) {
        case 0x0000: return "Unknown";
        case 0x0180: return "Phone";
        case 0x0200: return "Computer";
        case 0x0300: return "Watch";
        case 0x0302: return "Sports Watch";
        case 0x0440: return "Clock";
        case 0x0480: return "Display";
        case 0x04C0: return "Remote";
        case 0x0500: return "Sensor";
        case 0x0540: return "Thermometer";
        case 0x0543: return "Heart Rate";
        case 0x0600: return "Cycling";
        case 0x0700: return "Pulse Oximeter";
        case 0x0841: return "Hearing Aid";
        case 0x0940: return "Keyboard";
        case 0x0980: return "Mouse";
        default:     return nullptr;
    }
}

// ═══════════════════════════════════════════════════════════════════════════════
//  NAVIGATION (forward-declared)
// ═══════════════════════════════════════════════════════════════════════════════

static void showList();
static void showDetail();
static void showGraph();
static void showMacFilter();
static void refreshList();
static void refreshDetail();
static void refreshGraph();

// ─── Event handlers ───────────────────────────────────────────────────────────

// ─── Landscape helpers ────────────────────────────────────────────────────────
static void enterLandscape() {
    isLandscape = true;
    tft.setRotation(1);
    ts.setRotation(1);
    g_disp_drv.hor_res = LND_W;
    g_disp_drv.ver_res = LND_H;
    lv_disp_drv_update(g_disp, &g_disp_drv);
}

static void exitLandscape() {
    isLandscape = false;
    tft.setRotation(0);
    ts.setRotation(0);
    g_disp_drv.hor_res = SCR_W;
    g_disp_drv.ver_res = SCR_H;
    lv_disp_drv_update(g_disp, &g_disp_drv);
}

// ─── Chart draw callback ──────────────────────────────────────────────────────
// Green dot  = real beacon received in this 500 ms slot
// Red dot    = no beacon in this 500 ms slot (flat line, gap in signal)
static void chart_draw_cb(lv_event_t *e) {
    lv_obj_draw_part_dsc_t *dsc = lv_event_get_draw_part_dsc(e);
    if (!dsc) return;
    // LV_CHART_DRAW_PART_LINE_AND_POINT fires once per data slot for line charts.
    // Background, div-line, and tick events use different type values and must
    // NOT be processed here — they share rect_dsc!=NULL and id=0, causing the
    // whole chart background to be coloured if we rely on those checks alone.
    if (dsc->type != LV_CHART_DRAW_PART_LINE_AND_POINT) return;
    if (!dsc->rect_dsc) return;
    if ((uint32_t)dsc->id >= GRAPH_SLOTS) return;
    // Colour only the dot (rect_dsc). Leave line_dsc untouched → line stays blue.
    lv_color_t col = graph_real[dsc->id]
        ? lv_color_make(0x4C, 0xAF, 0x50)   // green = real beacon slot
        : lv_color_make(0xF4, 0x43, 0x36);  // red   = gap slot
    dsc->rect_dsc->bg_color     = col;
    dsc->rect_dsc->border_color = col;
    dsc->rect_dsc->bg_opa       = LV_OPA_COVER;
    dsc->rect_dsc->border_opa   = LV_OPA_TRANSP;
}

// ─── BLE connection helpers ────────────────────────────────────────────────────

static void disconnectBLE() {
    if (g_bleClient) {
        if (g_bleClient->isConnected()) g_bleClient->disconnect();
        NimBLEDevice::deleteClient(g_bleClient);
        g_bleClient = nullptr;
    }
    g_connState    = CONN_IDLE;
    g_haveBattery  = false;
    g_battery      = 0;
    g_gattMfr = g_gattModel = g_gattFW = g_gattHW = g_gattSerial = "";
}

static void connectTask(void *pvParam) {
    String *macStr = reinterpret_cast<String*>(pvParam);
    NimBLEAddress addr(macStr->c_str());
    delete macStr;

    g_bleClient = NimBLEDevice::createClient(addr);
    g_bleClient->setConnectionParams(12, 12, 0, 200);
    g_bleClient->setConnectTimeout(10); // seconds

    if (!g_bleClient->connect()) {
        NimBLEDevice::deleteClient(g_bleClient);
        g_bleClient = nullptr;
        g_connState = CONN_FAILED;
        vTaskDelete(NULL); return;
    }

    // Battery Service 0x180F → Characteristic 0x2A19
    g_haveBattery = false;
    NimBLERemoteService *batt = g_bleClient->getService("180F");
    if (batt) {
        NimBLERemoteCharacteristic *chr = batt->getCharacteristic("2A19");
        if (chr && chr->canRead()) {
            g_battery     = chr->readValue<uint8_t>();
            g_haveBattery = true;
        }
    }

    // Device Information Service 0x180A
    NimBLERemoteService *di = g_bleClient->getService("180A");
    if (di) {
        auto readStr = [&](const char *uuid) -> String {
            NimBLERemoteCharacteristic *c = di->getCharacteristic(uuid);
            if (c && c->canRead()) return String(c->readValue().c_str());
            return "";
        };
        g_gattMfr    = readStr("2A29");
        g_gattModel  = readStr("2A24");
        g_gattFW     = readStr("2A26");
        g_gattHW     = readStr("2A27");
        g_gattSerial = readStr("2A25");
    }

    g_connState = CONN_CONNECTED;
    vTaskDelete(NULL);
}

// ─── MAC filter helpers ───────────────────────────────────────────────────────
static void updateMacDisplay() {
    if (!lbl_mac_display) return;
    char disp[18]; // "XX:XX:XX:XX:XX:XX\0"
    int di = 0;
    for (int i = 0; i < 12; i++) {
        if (i > 0 && i % 2 == 0) disp[di++] = ':';
        disp[di++] = (i < g_macLen) ? g_macBuf[i] : '_';
    }
    disp[di] = '\0';
    lv_label_set_text(lbl_mac_display, disp);
}

static void evt_mac_key(lv_event_t *e) {
    char c = (char)(uintptr_t)lv_event_get_user_data(e);
    if (g_macLen < 12) {
        g_macBuf[g_macLen++] = (char)toupper((unsigned char)c);
        g_macBuf[g_macLen]   = '\0';
    }
    updateMacDisplay();
}
static void evt_mac_del(lv_event_t *e) {
    (void)e;
    if (g_macLen > 0) g_macBuf[--g_macLen] = '\0';
    updateMacDisplay();
}
static void evt_mac_clear_input(lv_event_t *e) {
    (void)e;
    g_macLen = 0; g_macBuf[0] = '\0';
    updateMacDisplay();
}
static void evt_mac_disable_filter(lv_event_t *e) {
    (void)e;
    g_filterActive = false;
    g_filterMac    = "";
    g_macLen = 0; g_macBuf[0] = '\0';
    xSemaphoreTake(devMutex, portMAX_DELAY);
    devices.clear(); selDev = -1;
    xSemaphoreGive(devMutex);
    updateMacDisplay();
    showList();
}
static void evt_mac_apply(lv_event_t *e) {
    (void)e;
    if (g_macLen != 12) return;
    g_filterMac = "";
    for (int i = 0; i < 12; i++) {
        if (i > 0 && i % 2 == 0) g_filterMac += ':';
        g_filterMac += (char)tolower((unsigned char)g_macBuf[i]);
    }
    g_filterActive = true;
    xSemaphoreTake(devMutex, portMAX_DELAY);
    devices.clear(); selDev = -1;
    xSemaphoreGive(devMutex);
    showList();
}
static void evt_mac_filter_back(lv_event_t *e) { (void)e; showList(); }
static void evt_track_mode(lv_event_t *e) {
    (void)e;
    static unsigned long lastTap = 0;
    if (millis() - lastTap < 350) return;
    lastTap = millis();
    needTrackMode = true; // processed in loop() to avoid mutex inside LVGL event
}
static void evt_show_mac_filter(lv_event_t *e) {
    (void)e;
    static unsigned long lastTap = 0;
    if (millis() - lastTap < 350) return;
    lastTap = millis();
    showMacFilter();
}

// ─── Event handlers ───────────────────────────────────────────────────────────
static void evt_list_row(lv_event_t *e) {
    static unsigned long lastTap = 0;
    if (millis() - lastTap < 350) return; // ignore double-taps / rapid taps
    lastTap = millis();
    lv_obj_t *row = lv_event_get_target(e);
    selDev = (int)(uintptr_t)lv_obj_get_user_data(row);
    showDetail();
}

static void evt_back_list(lv_event_t *e) {
    (void)e;
    static unsigned long lastTap = 0;
    if (millis() - lastTap < 350) return;
    lastTap = millis();
    if (g_connState == CONN_CONNECTED || g_connState == CONN_CONNECTING)
        disconnectBLE();
    // Wipe everything so the list rebuilds from scratch like startup
    xSemaphoreTake(devMutex, portMAX_DELAY);
    devices.clear(); selDev = -1;
    xSemaphoreGive(devMutex);
    showList();
}
static void evt_open_graph(lv_event_t *e)       { (void)e; showGraph(); }
static void evt_back_from_graph(lv_event_t *e)  { (void)e; needExitGraph = true; }

static void evt_connect(lv_event_t *e) {
    (void)e;
    if (g_connState == CONN_CONNECTING) return; // already in progress
    if (g_connState == CONN_CONNECTED) {
        disconnectBLE();
        refreshDetail();
        return;
    }
    xSemaphoreTake(devMutex, portMAX_DELAY);
    String mac = (selDev >= 0 && selDev < (int)devices.size())
                 ? devices[selDev].mac : "";
    xSemaphoreGive(devMutex);
    if (mac.isEmpty()) return;

    g_connState = CONN_CONNECTING;
    refreshDetail();
    String *macParam = new String(mac);
    xTaskCreatePinnedToCore(connectTask, "ble_conn", 10240, macParam, 2, NULL, 0);
}

// ═══════════════════════════════════════════════════════════════════════════════
//  SCREEN BUILDERS (called once in setup)
// ═══════════════════════════════════════════════════════════════════════════════

// ─── Splash ───────────────────────────────────────────────────────────────────
static void buildSplash() {
    scr_splash = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(scr_splash, lv_color_make(0x0A, 0x0A, 0x1A), 0);

    // Bluetooth icon (text symbol)
    lv_obj_t *icon = lv_label_create(scr_splash);
    lv_label_set_text(icon, LV_SYMBOL_BLUETOOTH);
    lv_obj_set_style_text_font(icon, &lv_font_montserrat_48, 0);
    lv_obj_set_style_text_color(icon, lv_color_make(0x21, 0x96, 0xF3), 0);
    lv_obj_align(icon, LV_ALIGN_CENTER, 0, -60);

    lv_obj_t *title = lv_label_create(scr_splash);
    lv_label_set_text(title, "BLE Sniffer");
    lv_obj_set_style_text_font(title, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(title, lv_color_make(0xFF, 0xFF, 0xFF), 0);
    lv_obj_align(title, LV_ALIGN_CENTER, 0, 10);

    lv_obj_t *sub = lv_label_create(scr_splash);
    lv_label_set_text(sub, "Scanning for devices...");
    lv_obj_set_style_text_font(sub, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(sub, lv_color_make(0x80, 0x80, 0x80), 0);
    lv_obj_align(sub, LV_ALIGN_CENTER, 0, 45);

    lv_obj_t *spinner = lv_spinner_create(scr_splash, 1000, 60);
    lv_obj_set_size(spinner, 48, 48);
    lv_obj_align(spinner, LV_ALIGN_CENTER, 0, 105);
    lv_obj_set_style_arc_color(spinner, lv_color_make(0x21, 0x96, 0xF3), LV_PART_INDICATOR);
    lv_obj_set_style_arc_width(spinner, 4, LV_PART_INDICATOR);
    lv_obj_set_style_arc_color(spinner, lv_color_make(0x20, 0x20, 0x30), LV_PART_MAIN);
    lv_obj_set_style_arc_width(spinner, 4, LV_PART_MAIN);

    lv_obj_t *ver = lv_label_create(scr_splash);
    lv_label_set_text(ver, "v2.0 LVGL");
    lv_obj_set_style_text_font(ver, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(ver, lv_color_make(0x40, 0x40, 0x60), 0);
    lv_obj_align(ver, LV_ALIGN_BOTTOM_MID, 0, -8);
}

// ─── List ─────────────────────────────────────────────────────────────────────
static void buildList() {
    scr_list = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(scr_list, lv_color_make(0x0D, 0x0D, 0x1A), 0);
    lv_obj_set_style_pad_all(scr_list, 0, 0);

    // ── Header bar ────────────────────────────────────────────────────────────
    lv_obj_t *hdr = lv_obj_create(scr_list);
    lv_obj_set_size(hdr, SCR_W, 42);
    lv_obj_set_pos(hdr, 0, 0);
    lv_obj_set_style_bg_color(hdr, lv_color_make(0x15, 0x15, 0x30), 0);
    lv_obj_set_style_border_side(hdr, LV_BORDER_SIDE_BOTTOM, 0);
    lv_obj_set_style_border_color(hdr, lv_color_make(0x21, 0x96, 0xF3), 0);
    lv_obj_set_style_border_width(hdr, 1, 0);
    lv_obj_set_style_radius(hdr, 0, 0);
    lv_obj_set_style_pad_all(hdr, 0, 0);
    lv_obj_clear_flag(hdr, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *lbl_bt = lv_label_create(hdr);
    lv_label_set_text(lbl_bt, LV_SYMBOL_BLUETOOTH " BLE Sniffer");
    lv_obj_set_style_text_font(lbl_bt, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(lbl_bt, lv_color_make(0x21, 0x96, 0xF3), 0);
    lv_obj_align(lbl_bt, LV_ALIGN_LEFT_MID, 8, 0);

    lbl_devcount = lv_label_create(hdr);
    lv_label_set_text(lbl_devcount, "0 devices");
    lv_obj_set_style_text_font(lbl_devcount, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(lbl_devcount, lv_color_make(0x80, 0x80, 0x80), 0);
    lv_obj_align(lbl_devcount, LV_ALIGN_RIGHT_MID, -8, 0);

    // ── Scrollable device container ───────────────────────────────────────────
    cont_items = lv_obj_create(scr_list);
    lv_obj_set_size(cont_items, SCR_W, SCR_H - 42);
    lv_obj_set_pos(cont_items, 0, 42);
    lv_obj_set_style_bg_color(cont_items, lv_color_make(0x0D, 0x0D, 0x1A), 0);
    lv_obj_set_style_border_width(cont_items, 0, 0);
    lv_obj_set_style_pad_all(cont_items, 4, 0);
    lv_obj_set_style_pad_row(cont_items, 4, 0);
    lv_obj_set_flex_flow(cont_items, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_scroll_dir(cont_items, LV_DIR_VER);
    lv_obj_set_scrollbar_mode(cont_items, LV_SCROLLBAR_MODE_ACTIVE);

    // ── Floating MAC-filter button (FAB, bottom-right) ────────────────────────
    lv_obj_t *btn_fab = lv_btn_create(scr_list);
    lv_obj_set_size(btn_fab, 52, 52);
    lv_obj_set_pos(btn_fab, SCR_W - 56, SCR_H - 56);
    lv_obj_set_style_radius(btn_fab, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(btn_fab, lv_color_make(0x21, 0x96, 0xF3), 0);
    lv_obj_set_style_bg_color(btn_fab, lv_color_make(0xFF, 0xA0, 0x00), LV_STATE_PRESSED);
    lv_obj_set_style_shadow_width(btn_fab, 10, 0);
    lv_obj_set_style_shadow_color(btn_fab, lv_color_make(0x00, 0x00, 0x00), 0);
    lv_obj_set_style_shadow_opa(btn_fab, LV_OPA_50, 0);
    lv_obj_add_event_cb(btn_fab, evt_show_mac_filter, LV_EVENT_CLICKED, NULL);
    lv_obj_t *lbl_fab = lv_label_create(btn_fab);
    lv_label_set_text(lbl_fab, LV_SYMBOL_KEYBOARD);
    lv_obj_set_style_text_font(lbl_fab, &lv_font_montserrat_20, 0);
    lv_obj_center(lbl_fab);
}

// ─── Detail ───────────────────────────────────────────────────────────────────

// Adds one key/value row to the scrollable container; returns the value label.
static lv_obj_t *addDetailRow(lv_obj_t *parent, const char *key, const char *val,
                               lv_color_t valColor, bool altBg) {
    lv_obj_t *row = lv_obj_create(parent);
    lv_obj_set_size(row, SCR_W - 8, LV_SIZE_CONTENT);
    lv_obj_set_style_min_height(row, 32, 0);
    lv_obj_set_style_bg_color(row,
        altBg ? lv_color_make(0x18,0x18,0x30) : lv_color_make(0x12,0x12,0x24), 0);
    lv_obj_set_style_border_width(row, 0, 0);
    lv_obj_set_style_radius(row, 4, 0);
    lv_obj_set_style_pad_hor(row, 8, 0);
    lv_obj_set_style_pad_ver(row, 4, 0);
    lv_obj_clear_flag(row, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *k = lv_label_create(row);
    lv_label_set_text(k, key);
    lv_obj_set_style_text_font(k, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(k, lv_color_make(0x64,0xB5,0xF6), 0);
    lv_obj_set_width(k, 76);
    lv_obj_align(k, LV_ALIGN_TOP_LEFT, 0, 0);

    lv_obj_t *v = lv_label_create(row);
    lv_label_set_text(v, val);
    lv_obj_set_style_text_font(v, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(v, valColor, 0);
    lv_obj_set_width(v, SCR_W - 8 - 76 - 8);
    lv_label_set_long_mode(v, LV_LABEL_LONG_WRAP);
    lv_obj_align(v, LV_ALIGN_TOP_LEFT, 78, 0);
    return v;
}

static void buildDetail() {
    scr_detail = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(scr_detail, lv_color_make(0x0D,0x0D,0x1A), 0);
    lv_obj_set_style_pad_all(scr_detail, 0, 0);

    // ── Header ────────────────────────────────────────────────────────────────
    lv_obj_t *hdr = lv_obj_create(scr_detail);
    lv_obj_set_size(hdr, SCR_W, 42);
    lv_obj_set_pos(hdr, 0, 0);
    lv_obj_set_style_bg_color(hdr, lv_color_make(0x15,0x15,0x30), 0);
    lv_obj_set_style_border_side(hdr, LV_BORDER_SIDE_BOTTOM, 0);
    lv_obj_set_style_border_color(hdr, lv_color_make(0x21,0x96,0xF3), 0);
    lv_obj_set_style_border_width(hdr, 1, 0);
    lv_obj_set_style_radius(hdr, 0, 0);
    lv_obj_set_style_pad_all(hdr, 0, 0);
    lv_obj_clear_flag(hdr, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *btn_back = lv_btn_create(hdr);
    lv_obj_set_size(btn_back, 56, 30);
    lv_obj_align(btn_back, LV_ALIGN_LEFT_MID, 4, 0);
    lv_obj_set_style_bg_color(btn_back, lv_color_make(0x21,0x96,0xF3), 0);
    lv_obj_set_style_radius(btn_back, 6, 0);
    lv_obj_set_style_shadow_width(btn_back, 0, 0);
    lv_obj_add_event_cb(btn_back, evt_back_list, LV_EVENT_CLICKED, NULL);
    lv_obj_t *l = lv_label_create(btn_back);
    lv_label_set_text(l, LV_SYMBOL_LEFT " List");
    lv_obj_set_style_text_font(l, &lv_font_montserrat_12, 0);
    lv_obj_center(l);

    lv_obj_t *btn_gr = lv_btn_create(hdr);
    lv_obj_set_size(btn_gr, 62, 30);
    lv_obj_align(btn_gr, LV_ALIGN_RIGHT_MID, -4, 0);
    lv_obj_set_style_bg_color(btn_gr, lv_color_make(0x4C,0xAF,0x50), 0);
    lv_obj_set_style_radius(btn_gr, 6, 0);
    lv_obj_set_style_shadow_width(btn_gr, 0, 0);
    lv_obj_add_event_cb(btn_gr, evt_open_graph, LV_EVENT_CLICKED, NULL);
    l = lv_label_create(btn_gr);
    lv_label_set_text(l, LV_SYMBOL_CHARGE " Graph");
    lv_obj_set_style_text_font(l, &lv_font_montserrat_12, 0);
    lv_obj_center(l);

    lbl_det_hdr = lv_label_create(hdr);
    lv_label_set_text(lbl_det_hdr, "");
    lv_obj_set_style_text_font(lbl_det_hdr, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(lbl_det_hdr, lv_color_make(0xFF,0xFF,0xFF), 0);
    lv_label_set_long_mode(lbl_det_hdr, LV_LABEL_LONG_CLIP);
    lv_obj_set_width(lbl_det_hdr, 96);
    lv_obj_align(lbl_det_hdr, LV_ALIGN_CENTER, 0, 0);

    // ── Scrollable rows (dynamic — rebuilt in refreshDetail) ─────────────────
    // Full height below header — FAB floats on top so no reserved space needed
    scr_detail_cont = lv_obj_create(scr_detail);
    lv_obj_set_size(scr_detail_cont, SCR_W, SCR_H - 42);
    lv_obj_set_pos(scr_detail_cont, 0, 42);
    lv_obj_set_style_bg_color(scr_detail_cont, lv_color_make(0x0D,0x0D,0x1A), 0);
    lv_obj_set_style_border_width(scr_detail_cont, 0, 0);
    lv_obj_set_style_pad_all(scr_detail_cont, 4, 0);
    lv_obj_set_style_pad_row(scr_detail_cont, 3, 0);
    lv_obj_set_flex_flow(scr_detail_cont, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_scroll_dir(scr_detail_cont, LV_DIR_VER);
    lv_obj_set_scrollbar_mode(scr_detail_cont, LV_SCROLLBAR_MODE_ACTIVE);

    // ── Connect FAB (circular, bottom-right, floats over scroll content) ────────
    btn_connect = lv_btn_create(scr_detail);
    lv_obj_set_size(btn_connect, 52, 52);
    lv_obj_set_pos(btn_connect, SCR_W - 56, SCR_H - 56);
    lv_obj_set_style_radius(btn_connect, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(btn_connect, lv_color_make(0x21, 0x96, 0xF3), 0);
    lv_obj_set_style_shadow_width(btn_connect, 10, 0);
    lv_obj_set_style_shadow_color(btn_connect, lv_color_make(0x00, 0x00, 0x00), 0);
    lv_obj_set_style_shadow_opa(btn_connect, LV_OPA_50, 0);
    lv_obj_add_event_cb(btn_connect, evt_connect, LV_EVENT_CLICKED, NULL);
    lbl_connect = lv_label_create(btn_connect);
    lv_label_set_text(lbl_connect, LV_SYMBOL_BLUETOOTH);
    lv_obj_set_style_text_font(lbl_connect, &lv_font_montserrat_20, 0);
    lv_obj_center(lbl_connect);
    lv_obj_add_flag(btn_connect, LV_OBJ_FLAG_HIDDEN); // shown when device is connectable
}

// ─── Graph (built fresh every time landscape is entered, 320×240) ────────────
static void buildGraph() {
    // Dimensions for landscape: LND_W=320, LND_H=240
    const int HDR_H   = 38;
    const int XLBL_H  = 20;
    const int LEFT_M  = 36;  // Y-axis tick labels
    const int RIGHT_M = 4;
    const int chartX  = LEFT_M;
    const int chartY  = HDR_H + 4;
    const int chartW  = LND_W - LEFT_M - RIGHT_M;
    const int chartH  = LND_H - HDR_H - 4 - XLBL_H - 2;

    scr_graph = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(scr_graph, lv_color_make(0x0D, 0x0D, 0x1A), 0);
    lv_obj_set_style_pad_all(scr_graph, 0, 0);

    // ── Header bar ────────────────────────────────────────────────────────────
    lv_obj_t *hdr = lv_obj_create(scr_graph);
    lv_obj_set_size(hdr, LND_W, HDR_H);
    lv_obj_set_pos(hdr, 0, 0);
    lv_obj_set_style_bg_color(hdr, lv_color_make(0x15, 0x15, 0x30), 0);
    lv_obj_set_style_border_side(hdr, LV_BORDER_SIDE_BOTTOM, 0);
    lv_obj_set_style_border_color(hdr, lv_color_make(0x4C, 0xAF, 0x50), 0);
    lv_obj_set_style_border_width(hdr, 1, 0);
    lv_obj_set_style_radius(hdr, 0, 0);
    lv_obj_set_style_pad_all(hdr, 0, 0);
    lv_obj_clear_flag(hdr, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *btn_back = lv_btn_create(hdr);
    lv_obj_set_size(btn_back, 60, 28);
    lv_obj_align(btn_back, LV_ALIGN_LEFT_MID, 4, 0);
    lv_obj_set_style_bg_color(btn_back, lv_color_make(0x21, 0x96, 0xF3), 0);
    lv_obj_set_style_radius(btn_back, 6, 0);
    lv_obj_set_style_shadow_width(btn_back, 0, 0);
    lv_obj_add_event_cb(btn_back, evt_back_from_graph, LV_EVENT_CLICKED, NULL);
    lv_obj_t *lbl_bk = lv_label_create(btn_back);
    lv_label_set_text(lbl_bk, LV_SYMBOL_LEFT " Back");
    lv_obj_set_style_text_font(lbl_bk, &lv_font_montserrat_12, 0);
    lv_obj_center(lbl_bk);

    lbl_graph_dev = lv_label_create(hdr);
    lv_label_set_text(lbl_graph_dev, "RSSI Graph");
    lv_obj_set_style_text_font(lbl_graph_dev, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(lbl_graph_dev, lv_color_make(0xFF, 0xFF, 0xFF), 0);
    lv_label_set_long_mode(lbl_graph_dev, LV_LABEL_LONG_CLIP);
    lv_obj_set_width(lbl_graph_dev, 155);
    lv_obj_align(lbl_graph_dev, LV_ALIGN_LEFT_MID, 72, 0);

    // Live RSSI readout — top-right of header
    lbl_graph_rssi = lv_label_create(hdr);
    lv_label_set_text(lbl_graph_rssi, "-- dBm");
    lv_obj_set_style_text_font(lbl_graph_rssi, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(lbl_graph_rssi, lv_color_make(0x4C, 0xAF, 0x50), 0);
    lv_obj_align(lbl_graph_rssi, LV_ALIGN_RIGHT_MID, -4, 0);

    // ── X-axis time labels (bottom) ───────────────────────────────────────────
    // Oldest = left (20s ago), newest = right (0s)
    static const char *xlbls[] = {"20s", "15s", "10s", "5s", "0s"};
    for (int i = 0; i < 5; i++) {
        lv_obj_t *xl = lv_label_create(scr_graph);
        lv_label_set_text(xl, xlbls[i]);
        lv_obj_set_style_text_font(xl, &lv_font_montserrat_12, 0);
        lv_obj_set_style_text_color(xl, lv_color_make(0x70, 0x70, 0x90), 0);
        int xpos = chartX + (chartW * i / 4) - 8;
        lv_obj_set_pos(xl, xpos, LND_H - XLBL_H);
    }

    // ── RSSI Chart ────────────────────────────────────────────────────────────
    chart = lv_chart_create(scr_graph);
    lv_obj_set_pos(chart, chartX, chartY);
    lv_obj_set_size(chart, chartW, chartH);
    lv_chart_set_type(chart, LV_CHART_TYPE_LINE);
    lv_chart_set_point_count(chart, GRAPH_SLOTS);
    lv_chart_set_range(chart, LV_CHART_AXIS_PRIMARY_Y, -100, -30);
    // 8 major ticks → -100, -90, -80, -70, -60, -50, -40, -30
    lv_chart_set_axis_tick(chart, LV_CHART_AXIS_PRIMARY_Y, 5, 2, 8, 2, true, 34);
    lv_chart_set_axis_tick(chart, LV_CHART_AXIS_PRIMARY_X, 0, 0, 0, 0, false, 0);
    lv_chart_set_div_line_count(chart, 7, 0);
    lv_obj_set_style_bg_color(chart, lv_color_make(0x12, 0x12, 0x25), 0);
    lv_obj_set_style_border_color(chart, lv_color_make(0x30, 0x30, 0x55), 0);
    lv_obj_set_style_border_width(chart, 1, 0);
    lv_obj_set_style_line_color(chart, lv_color_make(0x25, 0x25, 0x45), LV_PART_MAIN);
    // Dots shown only at real beacon slots (controlled via draw callback)
    lv_obj_set_style_size(chart, 5, LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(chart, lv_color_make(0x4C, 0xAF, 0x50), LV_PART_INDICATOR);
    lv_obj_add_event_cb(chart, chart_draw_cb, LV_EVENT_DRAW_PART_BEGIN, NULL);

    // Initialise external data array
    for (int i = 0; i < GRAPH_SLOTS; i++) {
        graph_data[i] = -70;
        graph_real[i] = false;
    }
    chart_ser = lv_chart_add_series(chart, lv_color_make(0x42, 0xA5, 0xF5),
                                    LV_CHART_AXIS_PRIMARY_Y);
    lv_chart_set_ext_y_array(chart, chart_ser, graph_data);
}

// ─── MAC filter keypad ────────────────────────────────────────────────────────
// Layout (portrait 240×320):
//   y=0-42    header (back + title)
//   y=45-95   MAC display box ("XX:XX:XX:XX:XX:XX")
//   y=98-273  4×4 hex keypad (55×40 px buttons, 4px gaps)
//   y=277-313 control row [CLR][⌫][APPLY]
static void buildMacFilter() {
    scr_mac_filter = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(scr_mac_filter, lv_color_make(0x0D, 0x0D, 0x1A), 0);
    lv_obj_set_style_pad_all(scr_mac_filter, 0, 0);
    lv_obj_clear_flag(scr_mac_filter, LV_OBJ_FLAG_SCROLLABLE);

    // ── Header ────────────────────────────────────────────────────────────────
    lv_obj_t *hdr = lv_obj_create(scr_mac_filter);
    lv_obj_set_size(hdr, SCR_W, 42);
    lv_obj_set_pos(hdr, 0, 0);
    lv_obj_set_style_bg_color(hdr, lv_color_make(0x15, 0x15, 0x30), 0);
    lv_obj_set_style_border_side(hdr, LV_BORDER_SIDE_BOTTOM, 0);
    lv_obj_set_style_border_color(hdr, lv_color_make(0x21, 0x96, 0xF3), 0);
    lv_obj_set_style_border_width(hdr, 1, 0);
    lv_obj_set_style_radius(hdr, 0, 0);
    lv_obj_set_style_pad_all(hdr, 0, 0);
    lv_obj_clear_flag(hdr, LV_OBJ_FLAG_SCROLLABLE);

    // Back (left)
    lv_obj_t *btn_back = lv_btn_create(hdr);
    lv_obj_set_size(btn_back, 56, 30);
    lv_obj_set_pos(btn_back, 4, 6);
    lv_obj_set_style_bg_color(btn_back, lv_color_make(0x21, 0x96, 0xF3), 0);
    lv_obj_set_style_radius(btn_back, 4, 0);
    lv_obj_set_style_shadow_width(btn_back, 0, 0);
    lv_obj_add_event_cb(btn_back, evt_mac_filter_back, LV_EVENT_CLICKED, NULL);
    lv_obj_t *lbl_bk = lv_label_create(btn_back);
    lv_label_set_text(lbl_bk, LV_SYMBOL_LEFT " Back");
    lv_obj_set_style_text_font(lbl_bk, &lv_font_montserrat_12, 0);
    lv_obj_center(lbl_bk);

    // Title (centre)
    lv_obj_t *lbl_title = lv_label_create(hdr);
    lv_label_set_text(lbl_title, "MAC Filter");
    lv_obj_set_style_text_font(lbl_title, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(lbl_title, lv_color_make(0xFF, 0xFF, 0xFF), 0);
    lv_obj_align(lbl_title, LV_ALIGN_CENTER, 0, 0);

    // Disable filter (right) — clears the active filter and returns to list
    lv_obj_t *btn_dis = lv_btn_create(hdr);
    lv_obj_set_size(btn_dis, 62, 30);
    lv_obj_set_pos(btn_dis, SCR_W - 66, 6);
    lv_obj_set_style_bg_color(btn_dis, lv_color_make(0xB7, 0x1C, 0x1C), 0);
    lv_obj_set_style_bg_color(btn_dis, lv_color_make(0xD3, 0x2F, 0x2F), LV_STATE_PRESSED);
    lv_obj_set_style_radius(btn_dis, 4, 0);
    lv_obj_set_style_shadow_width(btn_dis, 0, 0);
    lv_obj_add_event_cb(btn_dis, evt_mac_disable_filter, LV_EVENT_CLICKED, NULL);
    lv_obj_t *lbl_dis = lv_label_create(btn_dis);
    lv_label_set_text(lbl_dis, LV_SYMBOL_CLOSE " CLEAR");
    lv_obj_set_style_text_font(lbl_dis, &lv_font_montserrat_12, 0);
    lv_obj_center(lbl_dis);

    // ── MAC display box ───────────────────────────────────────────────────────
    lv_obj_t *mac_box = lv_obj_create(scr_mac_filter);
    lv_obj_set_size(mac_box, SCR_W - 8, 50);
    lv_obj_set_pos(mac_box, 4, 45);
    lv_obj_set_style_bg_color(mac_box, lv_color_make(0x12, 0x12, 0x28), 0);
    lv_obj_set_style_border_color(mac_box, lv_color_make(0x21, 0x96, 0xF3), 0);
    lv_obj_set_style_border_width(mac_box, 1, 0);
    lv_obj_set_style_radius(mac_box, 6, 0);
    lv_obj_clear_flag(mac_box, LV_OBJ_FLAG_SCROLLABLE);

    lbl_mac_display = lv_label_create(mac_box);
    lv_label_set_text(lbl_mac_display, "__:__:__:__:__:__");
    lv_obj_set_style_text_font(lbl_mac_display, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(lbl_mac_display, lv_color_make(0x4C, 0xAF, 0x50), 0);
    lv_obj_center(lbl_mac_display);

    // ── 4×4 hex keypad: keys "0123456789ABCDEF", row-major ───────────────────
    static const char hexKeys[] = "0123456789ABCDEF";
    const int BTN_W = 55, BTN_H = 40, BTN_GAP = 4, LMRG = 4;
    const int KBD_Y = 98;

    for (int i = 0; i < 16; i++) {
        int col = i % 4;
        int row = i / 4;
        int bx  = LMRG + col * (BTN_W + BTN_GAP);
        int by  = KBD_Y + row * (BTN_H + BTN_GAP);
        char label[2] = {hexKeys[i], '\0'};

        lv_obj_t *btn = lv_btn_create(scr_mac_filter);
        lv_obj_set_pos(btn, bx, by);
        lv_obj_set_size(btn, BTN_W, BTN_H);
        lv_obj_set_style_bg_color(btn, lv_color_make(0x1E, 0x1E, 0x3C), 0);
        lv_obj_set_style_bg_color(btn, lv_color_make(0x2E, 0x4E, 0x7E), LV_STATE_PRESSED);
        lv_obj_set_style_radius(btn, 6, 0);
        lv_obj_set_style_shadow_width(btn, 0, 0);
        lv_obj_set_style_border_color(btn, lv_color_make(0x30, 0x30, 0x60), 0);
        lv_obj_set_style_border_width(btn, 1, 0);
        lv_obj_add_event_cb(btn, evt_mac_key, LV_EVENT_CLICKED,
                            (void *)(uintptr_t)hexKeys[i]);

        lv_obj_t *lbl = lv_label_create(btn);
        lv_label_set_text(lbl, label);
        lv_obj_set_style_text_font(lbl, &lv_font_montserrat_20, 0);
        lv_obj_center(lbl);
    }

    // ── Control row: [CLR] [⌫ DEL] [✓ APPLY] ─────────────────────────────────
    // CTL_Y = KBD_Y + 4*(BTN_H+BTN_GAP) = 98 + 4*44 = 274
    const int CTL_Y = KBD_Y + 4 * (BTN_H + BTN_GAP);
    const int CTL_H = 36;
    const int CTL_W = (SCR_W - 2 * LMRG - 2 * BTN_GAP) / 3; // ≈ 74 px

    // X — inserts a wildcard that matches any hex digit at this position
    {
        lv_obj_t *btn = lv_btn_create(scr_mac_filter);
        lv_obj_set_pos(btn, LMRG, CTL_Y);
        lv_obj_set_size(btn, CTL_W, CTL_H);
        lv_obj_set_style_bg_color(btn, lv_color_make(0x4A, 0x27, 0x6E), 0); // purple
        lv_obj_set_style_bg_color(btn, lv_color_make(0x6A, 0x3A, 0x9E), LV_STATE_PRESSED);
        lv_obj_set_style_radius(btn, 6, 0);
        lv_obj_set_style_shadow_width(btn, 0, 0);
        // Reuse evt_mac_key with 'X' — wildcard character
        lv_obj_add_event_cb(btn, evt_mac_key, LV_EVENT_CLICKED, (void *)(uintptr_t)'X');
        lv_obj_t *lbl = lv_label_create(btn);
        lv_label_set_text(lbl, "X");
        lv_obj_set_style_text_font(lbl, &lv_font_montserrat_20, 0);
        lv_obj_set_style_text_color(lbl, lv_color_make(0xFF, 0xD0, 0xFF), 0);
        lv_obj_center(lbl);
    }
    // DEL — backspace
    {
        lv_obj_t *btn = lv_btn_create(scr_mac_filter);
        lv_obj_set_pos(btn, LMRG + CTL_W + BTN_GAP, CTL_Y);
        lv_obj_set_size(btn, CTL_W, CTL_H);
        lv_obj_set_style_bg_color(btn, lv_color_make(0x42, 0x42, 0x42), 0);
        lv_obj_set_style_radius(btn, 6, 0);
        lv_obj_set_style_shadow_width(btn, 0, 0);
        lv_obj_add_event_cb(btn, evt_mac_del, LV_EVENT_CLICKED, NULL);
        lv_obj_t *lbl = lv_label_create(btn);
        lv_label_set_text(lbl, LV_SYMBOL_BACKSPACE);
        lv_obj_set_style_text_font(lbl, &lv_font_montserrat_16, 0);
        lv_obj_center(lbl);
    }
    // APPLY — set filter and return to list (only when 12 chars entered)
    {
        lv_obj_t *btn = lv_btn_create(scr_mac_filter);
        lv_obj_set_pos(btn, LMRG + 2 * (CTL_W + BTN_GAP), CTL_Y);
        lv_obj_set_size(btn, CTL_W, CTL_H);
        lv_obj_set_style_bg_color(btn, lv_color_make(0x1B, 0x7A, 0x37), 0);
        lv_obj_set_style_bg_color(btn, lv_color_make(0x2E, 0xAA, 0x50), LV_STATE_PRESSED);
        lv_obj_set_style_radius(btn, 6, 0);
        lv_obj_set_style_shadow_width(btn, 0, 0);
        lv_obj_add_event_cb(btn, evt_mac_apply, LV_EVENT_CLICKED, NULL);
        lv_obj_t *lbl = lv_label_create(btn);
        lv_label_set_text(lbl, LV_SYMBOL_OK " Filter");
        lv_obj_set_style_text_font(lbl, &lv_font_montserrat_14, 0);
        lv_obj_center(lbl);
    }
}

// ═══════════════════════════════════════════════════════════════════════════════
//  SCREEN REFRESHERS
// ═══════════════════════════════════════════════════════════════════════════════

static void refreshList() {
    if (!scr_list) return;

    // Snapshot device list under lock
    xSemaphoreTake(devMutex, portMAX_DELAY);
    struct Snap { String mac, name, addrType; int rssi; };
    std::vector<Snap> snap;
    snap.reserve(devices.size());
    for (auto &d : devices)
        snap.push_back({d.mac, d.name, d.addrType, d.rssi});
    xSemaphoreGive(devMutex);

    // Update header — show filter indicator when active, device count otherwise
    char buf[32];
    if (g_filterActive) {
        snprintf(buf, sizeof(buf), LV_SYMBOL_EDIT " %s", g_filterMac.c_str());
        lv_obj_set_style_text_color(lbl_devcount, lv_color_make(0xFF, 0xA0, 0x00), 0);
    } else {
        snprintf(buf, sizeof(buf), "%d device%s",
                 (int)snap.size(), snap.size() == 1 ? "" : "s");
        lv_obj_set_style_text_color(lbl_devcount, lv_color_make(0x80, 0x80, 0x80), 0);
    }
    lv_label_set_text(lbl_devcount, buf);

    // Save scroll position so the user stays in place after a 2-second sort
    lv_coord_t saved_scroll = lv_obj_get_scroll_y(cont_items);

    // Rebuild list rows.
    // When a filter is active the vector is already small (≤ MAX_DEVS matches),
    // so always show all results. Without a filter cap at 20 to limit LVGL heap.
    lv_obj_clean(cont_items);
    int display_count = (int)snap.size();
    if (!g_filterActive && display_count > 20) display_count = 20;

    for (int i = 0; i < display_count; i++) {
        const Snap &s = snap[i];

        lv_obj_t *row = lv_obj_create(cont_items);
        lv_obj_set_size(row, SCR_W - 8, 50);
        lv_obj_set_style_bg_color(row, lv_color_make(0x18, 0x18, 0x2E), 0);
        lv_obj_set_style_bg_color(row, lv_color_make(0x28, 0x28, 0x48), LV_STATE_PRESSED);
        lv_obj_set_style_border_width(row, 0, 0);
        lv_obj_set_style_radius(row, 6, 0);
        lv_obj_set_style_pad_all(row, 6, 0);
        lv_obj_set_user_data(row, (void *)(uintptr_t)i);
        lv_obj_add_flag(row, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_event_cb(row, evt_list_row, LV_EVENT_CLICKED, NULL);
        lv_obj_clear_flag(row, LV_OBJ_FLAG_SCROLLABLE);

        // Left label: "Name\nMAC" (2 lines, one label object)
        char left[64];
        const char *nameStr = s.name.length() > 0 ? s.name.c_str() : s.mac.c_str();
        const char *subStr  = s.name.length() > 0 ? s.mac.c_str() : s.addrType.c_str();
        snprintf(left, sizeof(left), "%s\n%s", nameStr, subStr);
        lv_obj_t *lbl_left = lv_label_create(row);
        lv_label_set_text(lbl_left, left);
        lv_label_set_long_mode(lbl_left, LV_LABEL_LONG_CLIP);
        lv_obj_set_width(lbl_left, 162);
        lv_obj_set_style_text_font(lbl_left, &lv_font_montserrat_12, 0);
        lv_obj_set_style_text_color(lbl_left, lv_color_make(0xFF, 0xFF, 0xFF), 0);
        lv_obj_align(lbl_left, LV_ALIGN_LEFT_MID, 0, 0);

        // Right label: "RSSI\nbar" (one label, coloured)
        char right[16];
        snprintf(right, sizeof(right), "%d\n%s", s.rssi, rssiBar(s.rssi));
        lv_obj_t *lbl_right = lv_label_create(row);
        lv_label_set_text(lbl_right, right);
        lv_obj_set_style_text_font(lbl_right, &lv_font_montserrat_12, 0);
        lv_obj_set_style_text_color(lbl_right, rssiColor(s.rssi), 0);
        lv_obj_align(lbl_right, LV_ALIGN_RIGHT_MID, 0, 0);
    }

    // Show placeholder when empty
    if (snap.empty()) {
        lv_obj_t *ph = lv_label_create(cont_items);
        char phbuf[48];
        if (g_filterActive)
            snprintf(phbuf, sizeof(phbuf), "Scanning for\n%s...", g_filterMac.c_str());
        else
            snprintf(phbuf, sizeof(phbuf), "Scanning for BLE devices...");
        lv_label_set_text(ph, phbuf);
        lv_obj_set_style_text_font(ph, &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(ph, lv_color_make(0x50, 0x50, 0x70), 0);
        lv_label_set_long_mode(ph, LV_LABEL_LONG_WRAP);
        lv_obj_set_width(ph, SCR_W - 32);
        lv_obj_align(ph, LV_ALIGN_CENTER, 0, 0);

        // Track Mode shortcut: shown when an exact MAC filter is set but the
        // device hasn't advertised yet.  Opens the detail screen immediately
        // with a placeholder; real data fills in as soon as the device appears.
        bool isExactFilter = g_filterActive && (g_filterMac.indexOf('x') < 0);
        if (isExactFilter) {
            lv_obj_t *btn_track = lv_btn_create(cont_items);
            lv_obj_set_size(btn_track, SCR_W - 8, 64);
            lv_obj_set_style_bg_color(btn_track, lv_color_make(0x0E, 0x1A, 0x2E), 0);
            lv_obj_set_style_bg_color(btn_track, lv_color_make(0x1A, 0x3A, 0x6A), LV_STATE_PRESSED);
            lv_obj_set_style_border_color(btn_track, lv_color_make(0x21, 0x96, 0xF3), 0);
            lv_obj_set_style_border_width(btn_track, 1, 0);
            lv_obj_set_style_radius(btn_track, 10, 0);
            lv_obj_set_style_shadow_width(btn_track, 0, 0);
            lv_obj_clear_flag(btn_track, LV_OBJ_FLAG_SCROLLABLE);
            lv_obj_add_event_cb(btn_track, evt_track_mode, LV_EVENT_CLICKED, NULL);

            lv_obj_t *lbl = lv_label_create(btn_track);
            lv_label_set_text(lbl,
                "Can't find your device?\n"
                LV_SYMBOL_RIGHT " Go to Track Mode");
            lv_obj_set_style_text_font(lbl, &lv_font_montserrat_14, 0);
            lv_obj_set_style_text_color(lbl, lv_color_make(0x64, 0xB5, 0xF6), 0);
            lv_label_set_long_mode(lbl, LV_LABEL_LONG_WRAP);
            lv_obj_set_width(lbl, SCR_W - 32);
            lv_obj_center(lbl);
        }
    }

    // Restore scroll position (no animation to avoid a visual jump)
    lv_obj_scroll_to_y(cont_items, saved_scroll, LV_ANIM_OFF);
}

static void refreshDetail() {
    if (!scr_detail || selDev < 0) return;

    xSemaphoreTake(devMutex, portMAX_DELAY);
    if (selDev >= (int)devices.size()) { xSemaphoreGive(devMutex); return; }
    Device d = devices[selDev];
    xSemaphoreGive(devMutex);

    // Header name
    String hdrName = d.name.length() ? d.name : d.mac.substring(0, 11);
    lv_label_set_text(lbl_det_hdr, hdrName.c_str());

    // Rebuild rows — save scroll position so the user isn't thrown back to the top
    lv_coord_t saved_scroll = lv_obj_get_scroll_y(scr_detail_cont);
    lv_obj_clean(scr_detail_cont);
    char tmp[80];
    int row = 0;
    lv_color_t white  = lv_color_make(0xEE,0xEE,0xEE);
    lv_color_t dimmed = lv_color_make(0x90,0x90,0xA0);

    auto AR = [&](const char *key, const char *val,
                  lv_color_t col = lv_color_make(0xEE,0xEE,0xEE)) {
        addDetailRow(scr_detail_cont, key, val, col, (row++ & 1));
    };

    // ── Always-present fields ─────────────────────────────────────────────────
    AR("MAC", d.mac.c_str());

    // When packets==0 this is a Track Mode placeholder — only MAC is real data
    if (d.packets == 0) {
        AR("Status", "Waiting for device...", lv_color_make(0xFF, 0xC1, 0x07));
    } else {
        // Addr Type only once we've actually heard from the device
        AR("Addr Type", d.addrType.c_str());

        snprintf(tmp, sizeof(tmp), "%d dBm  %s", d.rssi, rssiBar(d.rssi));
        AR("RSSI", tmp, rssiColor(d.rssi));

        snprintf(tmp, sizeof(tmp), "%s", d.connectable ? "Yes" : "No");
        AR("Connectable", tmp, d.connectable ? lv_color_make(0x4C,0xAF,0x50) : dimmed);

        // ── TX Power + distance estimate ──────────────────────────────────────
        if (d.haveTxPower) {
            snprintf(tmp, sizeof(tmp), "%d dBm", (int)d.txPower);
            AR("TX Power", tmp);
            float dist = powf(10.0f, (float)(d.txPower - d.rssi) / 20.0f);
            if (dist < 1.0f)       snprintf(tmp, sizeof(tmp), "~%.0f cm", dist * 100.0f);
            else if (dist < 100.f) snprintf(tmp, sizeof(tmp), "~%.1f m",  dist);
            else                   snprintf(tmp, sizeof(tmp), ">100 m");
            AR("Distance", tmp, lv_color_make(0xFF,0xC1,0x07));
        }

        // ── Packets + rate ────────────────────────────────────────────────────
        snprintf(tmp, sizeof(tmp), "%lu", (unsigned long)d.packets);
        AR("Packets", tmp);

        unsigned long aliveMs = millis() - d.firstSeen;
        if (d.packets > 1 && aliveMs > 1000) {
            float rate = (float)d.packets / (aliveMs / 1000.0f);
            if (rate >= 1.0f) snprintf(tmp, sizeof(tmp), "%.1f /s", rate);
            else              snprintf(tmp, sizeof(tmp), "~%.0f s interval", 1.0f/rate);
            AR("Rate", tmp);
        }

        // ── Timing ────────────────────────────────────────────────────────────
        if (d.haveAdvInt) {
            snprintf(tmp, sizeof(tmp), "%lu ms", (unsigned long)d.advIntervalMs);
            AR("Adv Interval", tmp);
        }

        unsigned long ago = (millis() - d.lastSeen) / 1000UL;
        if (ago < 60)        snprintf(tmp, sizeof(tmp), "%lus ago", ago);
        else if (ago < 3600) snprintf(tmp, sizeof(tmp), "%lum ago", ago/60);
        else                 snprintf(tmp, sizeof(tmp), ">1h ago");
        AR("Last Seen", tmp);

        if (aliveMs < 60000UL)      snprintf(tmp, sizeof(tmp), "%lus", aliveMs/1000);
        else if (aliveMs < 3600000) snprintf(tmp, sizeof(tmp), "%lum", aliveMs/60000);
        else                        snprintf(tmp, sizeof(tmp), "%luh", aliveMs/3600000);
        AR("Seen For", tmp);
    }

    // ── RSSI statistics ───────────────────────────────────────────────────────
    if (d.rssiCount > 1) {
        int8_t avg = (int8_t)(d.rssiSum / (int32_t)d.rssiCount);
        snprintf(tmp, sizeof(tmp), "Min %d / Avg %d / Max %d", (int)d.rssiMin, (int)avg, (int)d.rssiMax);
        AR("RSSI Range", tmp);
    }

    // ── Optional identity ─────────────────────────────────────────────────────
    if (d.name.length()) AR("Name", d.name.c_str(), lv_color_make(0xFF,0xFF,0xFF));

    if (d.haveMfr) {
        const char *cname = companyName(d.mfrCode);
        if (cname) snprintf(tmp, sizeof(tmp), "%s (0x%04X)", cname, d.mfrCode);
        else       snprintf(tmp, sizeof(tmp), "0x%04X  %s", d.mfrCode, d.mfrData.c_str());
        AR("Manufacturer", tmp);
    }

    if (d.serviceUUIDs.length()) AR("Services", d.serviceUUIDs.c_str());

    if (d.haveAppear) {
        const char *aname = appearanceName(d.appearance);
        if (aname) snprintf(tmp, sizeof(tmp), "%s (0x%04X)", aname, d.appearance);
        else       snprintf(tmp, sizeof(tmp), "0x%04X", d.appearance);
        AR("Appearance", tmp);
    }

    // ── GATT data (only when connected) ──────────────────────────────────────
    if (g_connState == CONN_CONNECTED || g_connState == CONN_CONNECTING) {
        // divider label
        lv_obj_t *div = lv_label_create(scr_detail_cont);
        lv_label_set_text(div, "── Connected ──");
        lv_obj_set_style_text_font(div, &lv_font_montserrat_12, 0);
        lv_obj_set_style_text_color(div, lv_color_make(0x4C,0xAF,0x50), 0);
        lv_obj_set_width(div, SCR_W - 8);
        lv_obj_set_style_pad_ver(div, 4, 0);
    }
    if (g_connState == CONN_CONNECTING) {
        AR("Status", "Connecting...", lv_color_make(0xFF,0xC1,0x07));
    } else if (g_connState == CONN_CONNECTED) {
        if (g_haveBattery) {
            snprintf(tmp, sizeof(tmp), "%d%%", (int)g_battery);
            AR("Battery", tmp, (g_battery > 20)
                ? lv_color_make(0x4C,0xAF,0x50) : lv_color_make(0xF4,0x43,0x36));
        }
        if (g_gattMfr.length())    AR("Manufacturer", g_gattMfr.c_str());
        if (g_gattModel.length())   AR("Model",        g_gattModel.c_str());
        if (g_gattFW.length())      AR("Firmware",     g_gattFW.c_str());
        if (g_gattHW.length())      AR("Hardware",     g_gattHW.c_str());
        if (g_gattSerial.length())  AR("Serial",       g_gattSerial.c_str());
    } else if (g_connState == CONN_FAILED) {
        AR("Status", "Connection failed", lv_color_make(0xF4,0x43,0x36));
    }

    // ── Connect button state ──────────────────────────────────────────────────
    if (!d.connectable && g_connState == CONN_IDLE) {
        lv_obj_add_flag(btn_connect, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_clear_flag(btn_connect, LV_OBJ_FLAG_HIDDEN);
        if (g_connState == CONN_CONNECTING) {
            lv_label_set_text(lbl_connect, LV_SYMBOL_BLUETOOTH);
            lv_obj_set_style_bg_color(btn_connect, lv_color_make(0x60, 0x60, 0x60), 0);
        } else if (g_connState == CONN_CONNECTED) {
            lv_label_set_text(lbl_connect, LV_SYMBOL_CLOSE);
            lv_obj_set_style_bg_color(btn_connect, lv_color_make(0xF4, 0x43, 0x36), 0);
        } else {
            lv_label_set_text(lbl_connect, LV_SYMBOL_BLUETOOTH);
            lv_obj_set_style_bg_color(btn_connect,
                g_connState == CONN_FAILED
                    ? lv_color_make(0xFF, 0x80, 0x00)  // orange = retry
                    : lv_color_make(0x21, 0x96, 0xF3), 0);
        }
    }

    // Restore scroll position (no animation to avoid a visual jump)
    lv_obj_scroll_to_y(scr_detail_cont, saved_scroll, LV_ANIM_OFF);
}

static void refreshGraph() {
    if (!scr_graph || selDev < 0) return;

    xSemaphoreTake(devMutex, portMAX_DELAY);
    if (selDev >= (int)devices.size()) { xSemaphoreGive(devMutex); return; }
    Device d = devices[selDev];
    xSemaphoreGive(devMutex);

    String name = d.name.length() > 0 ? d.name : d.mac.substring(0, 13);
    lv_label_set_text(lbl_graph_dev, name.c_str());

    // Live numeric readout — use lastKnownRSSI (most recent beacon, intentionally live)
    char rssi_buf[10];
    snprintf(rssi_buf, sizeof(rssi_buf), "%d dBm", (int)d.lastKnownRSSI);
    lv_label_set_text(lbl_graph_rssi, rssi_buf);

    // Seed from the last real beacon that exited the window (stable — only changes
    // when a real-beacon slot is overwritten, not on every new beacon or refresh).
    int8_t last = d.lastRSSIBeforeWindow;
    // Fill graph_data oldest-first (graphHead = next-write = oldest slot).
    // graph_real[i] = true  → green dot (real beacon in that 500 ms slot)
    // graph_real[i] = false → red dot, line flat-carries previous value
    for (int i = 0; i < GRAPH_SLOTS; i++) {
        int slot = (d.graphHead + i) % GRAPH_SLOTS;
        if (d.graphHasPoint[slot]) {
            last = d.graphSlots[slot];
            graph_real[i] = true;
        } else {
            graph_real[i] = false;
        }
        graph_data[i] = (lv_coord_t)constrain((int)last, -100, -30);
    }
    lv_chart_refresh(chart);
}

// ═══════════════════════════════════════════════════════════════════════════════
//  NAVIGATION
// ═══════════════════════════════════════════════════════════════════════════════

static void showList() {
    curScreen = 1;
    refreshList();
    // If we're leaving the splash screen, let LVGL delete it after the animation
    // completes — frees its LVGL heap permanently (it's never shown again).
    bool from_splash = (scr_splash != nullptr && lv_scr_act() == scr_splash);
    if (from_splash) scr_splash = nullptr; // prevent future reference; LVGL owns deletion
    lv_scr_load_anim(scr_list, LV_SCR_LOAD_ANIM_MOVE_LEFT, 200, 0, from_splash);
}

static void showDetail() {
    curScreen = 2;
    // Schedule the device flush for the next loop() iteration so we never
    // block on the mutex from inside an LVGL event callback.
    needFlushOtherDevs = true;
    refreshDetail();
    lv_scr_load_anim(scr_detail, LV_SCR_LOAD_ANIM_MOVE_LEFT, 180, 0, false);
}

static void showMacFilter() {
    curScreen = 4; // prevents refreshList() from firing while on this screen
    if (!scr_mac_filter) buildMacFilter(); // lazy-build: keeps LVGL heap free until needed
    // Pre-fill input buffer with current filter (if active) so user can edit it
    if (g_filterActive) {
        g_macLen = 0;
        for (size_t i = 0; i < g_filterMac.length() && g_macLen < 12; i++) {
            char c = g_filterMac[i];
            if (c != ':') g_macBuf[g_macLen++] = (char)toupper((unsigned char)c);
        }
        g_macBuf[g_macLen] = '\0';
    } else {
        g_macLen = 0; g_macBuf[0] = '\0';
    }
    updateMacDisplay();
    lv_scr_load_anim(scr_mac_filter, LV_SCR_LOAD_ANIM_MOVE_LEFT, 180, 0, false);
}

static void showGraph() {
    // Rotate hardware and LVGL driver to landscape
    enterLandscape();
    // Destroy previous graph screen (built at old resolution) and rebuild
    if (scr_graph) { lv_obj_del(scr_graph); scr_graph = nullptr; }
    buildGraph();
    curScreen = 3;
    refreshGraph();
    lv_scr_load(scr_graph); // no animation — avoids artefacts during rotation
}

// ═══════════════════════════════════════════════════════════════════════════════
//  SETUP & LOOP
// ═══════════════════════════════════════════════════════════════════════════════

void setup() {
    Serial.begin(115200);

    // ── TFT ──────────────────────────────────────────────────────────────────
    tft.init();
    tft.setRotation(0);
    tft.fillScreen(TFT_BLACK);

    // ── Touch ────────────────────────────────────────────────────────────────
    touchSPI.begin(T_CLK, T_MISO, T_MOSI, T_CS);
    ts.begin(touchSPI);
    ts.setRotation(0);

    // ── Mutex ────────────────────────────────────────────────────────────────
    devMutex = xSemaphoreCreateMutex();
    devices.reserve(MAX_DEVS); // pre-allocate to avoid realloc spikes as vector grows

    // ── LVGL ─────────────────────────────────────────────────────────────────
    lv_init();
    lv_disp_draw_buf_init(&draw_buf, lv_buf, NULL, LND_W * 20);

    lv_disp_drv_init(&g_disp_drv);
    g_disp_drv.hor_res  = SCR_W;
    g_disp_drv.ver_res  = SCR_H;
    g_disp_drv.flush_cb = disp_flush;
    g_disp_drv.draw_buf = &draw_buf;
    g_disp = lv_disp_drv_register(&g_disp_drv);

    static lv_indev_drv_t indev_drv;
    lv_indev_drv_init(&indev_drv);
    indev_drv.type    = LV_INDEV_TYPE_POINTER;
    indev_drv.read_cb = touch_read;
    lv_indev_drv_register(&indev_drv);

    // Dark theme with blue + cyan accents
    lv_theme_t *th = lv_theme_default_init(g_disp,
        lv_palette_main(LV_PALETTE_BLUE),
        lv_palette_main(LV_PALETTE_CYAN),
        true /*dark*/, &lv_font_montserrat_14);
    lv_disp_set_theme(g_disp, th);

    // ── Build screens (graph is built lazily when first entered) ──────────────
    buildSplash();
    buildList();
    buildDetail();
    // buildMacFilter() is called lazily on first use to keep LVGL heap free

    // ── Show splash ───────────────────────────────────────────────────────────
    lv_scr_load(scr_splash);
    curScreen = 0;
    splashEnd = millis() + 2500;

    // ── Start BLE on core 0 ───────────────────────────────────────────────────
    xTaskCreatePinnedToCore(bleTask, "ble", 8192, NULL, 1, NULL, 0);
}

void loop() {
    lv_task_handler();

    // Detect when connectTask finishes (state flips from CONNECTING to CONNECTED/FAILED)
    static ConnState prevConnState = CONN_IDLE;
    if (g_connState != prevConnState) {
        prevConnState = g_connState;
        if (curScreen == 2) refreshDetail();
    }

    unsigned long now = millis();

    // Leave splash after 2.5 s
    if (curScreen == 0 && now >= splashEnd) {
        showList();
        return;
    }

    // Deferred device flush — keep only the selected device, free all others.
    // Done here (not inside the LVGL event cb) to avoid blocking on the mutex
    // inside lv_task_handler(), which can stall rendering.
    if (needFlushOtherDevs) {
        needFlushOtherDevs = false;
        xSemaphoreTake(devMutex, portMAX_DELAY);
        if (selDev >= 0 && selDev < (int)devices.size()) {
            Device sel = std::move(devices[selDev]);
            devices.clear();
            devices.push_back(std::move(sel));
            selDev = 0;
        }
        xSemaphoreGive(devMutex);
    }

    // Track Mode: open detail with a placeholder when the filtered device hasn't
    // been seen yet.  The BLE callback will update the entry the moment the
    // device starts advertising, and the 2-second refresh paints the real data.
    if (needTrackMode) {
        needTrackMode = false;
        xSemaphoreTake(devMutex, portMAX_DELAY);
        if (devices.empty() && g_filterActive) {
            Device nd{};
            nd.mac      = g_filterMac;
            nd.addrType = "Unknown";
            nd.firstSeen = nd.lastSeen = millis();
            devices.push_back(nd);
        }
        if (!devices.empty()) selDev = 0;
        xSemaphoreGive(devMutex);
        if (selDev == 0) showDetail();
    }

    // Deferred graph exit — must run from loop(), not inside an LVGL event cb,
    // because lv_disp_drv_update() must not be called mid-render.
    if (needExitGraph) {
        needExitGraph = false;
        exitLandscape();                    // switch driver back to 240×320
        lv_obj_t *old = scr_graph;         // grab pointer before clearing
        scr_graph = nullptr;
        curScreen = 2;
        refreshDetail();
        lv_scr_load(scr_detail);           // immediate load — no animation avoids
                                            // landscape↔portrait size mismatch
        if (old) lv_obj_del(old);          // now safe to delete old landscape screen
        return;
    }

    // Advance graph slots every 500 ms
    if (now - lastSlotMs >= SLOT_MS) {
        lastSlotMs = now;
        advanceSlots();
        if (curScreen == 3) refreshGraph();
    }

    // Prune stale devices, sort, and refresh active screen every 2 s
    if (now - lastSortMs >= 2000) {
        lastSortMs = now;
        pruneAndSort();
        if (curScreen == 1) refreshList();
        if (curScreen == 2) refreshDetail();
    }

    delay(5);
}
