// ============================================================================
//  ble_hid.cpp — NimBLE HID-over-GATT (HOGP) Combo Device Implementation
//
//  Exposes two HID Input Reports:
//    - Report ID 1 (2 bytes): Consumer Control (0x0001..0x03FF, media keys)
//    - Report ID 2 (1 byte) : Keyboard F1..F24 (0xF001..0xF018, Key Mapper)
//  Note: Vendor usage page 0xFF00 is intentionally omitted because Android
//  ignores vendor-defined HID usages without a dedicated native driver.
// ============================================================================

#include "ble_hid.h"
#include "btn_map.h"
#include "bus_log.h"
#include "config.h"

#include <NimBLEDevice.h>
#include <Preferences.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

extern "C" UBaseType_t nimble_port_freertos_get_hs_hwm(void);

#define BLE_VERBOSE_LOG 0

static constexpr uint8_t MEDIA_REPORT_ID   = 0x01;
static constexpr uint8_t KEYS_REPORT_ID    = 0x02;
static constexpr uint16_t HID_APPEARANCE_KEYBOARD = 961;
static constexpr uint32_t KEY_HOLD_MS      = 50;
static constexpr size_t  EVT_RING_SIZE     = 10;
static constexpr const char* HID_NVS_NS    = "hidsvc";
static constexpr const char* HID_NVS_PFX   = "pfx";

#if BLE_VERBOSE_LOG
  #define BLE_LOG(...) Serial.printf(__VA_ARGS__)
  #define BLE_LOGS(s)  Serial.println(s)
#else
  #define BLE_LOG(...) do {} while (0)
  #define BLE_LOGS(s)  do {} while (0)
#endif

// Combined HID Report Descriptor (Report 1: Consumer 16-bit, Report 2: Keyboard 8-bit)
static const uint8_t s_reportMap[] = {
    // ---------------- REPORT 1: Consumer Media ----------------
    0x05, 0x0C,        // Usage Page (Consumer)
    0x09, 0x01,        // Usage (Consumer Control)
    0xA1, 0x01,        // Collection (Application)
    0x85, 0x01,        //   Report ID (1)
    0x16, 0x00, 0x00,  //   Logical Minimum (0)        - 16-bit
    0x26, 0xFF, 0x03,  //   Logical Maximum (0x03FF)   - 16-bit
    0x1A, 0x00, 0x00,  //   Usage Minimum (0)          - 16-bit
    0x2A, 0xFF, 0x03,  //   Usage Maximum (0x03FF)     - 16-bit
    0x75, 0x10,        //   Report Size (16)
    0x95, 0x01,        //   Report Count (1)
    0x81, 0x00,        //   Input (Data, Array, Absolute)
    0xC0,              // End Collection

    // ---------------- REPORT 2: Keyboard F1..F24 ----------------
    0x05, 0x01,        // Usage Page (Generic Desktop)
    0x09, 0x06,        // Usage (Keyboard)
    0xA1, 0x01,        // Collection (Application)
    0x85, 0x02,        //   Report ID (2)
    0x05, 0x07,        //   Usage Page (Keyboard/Keypad)
    0x15, 0x00,        //   Logical Minimum (0)        - 8-bit
    0x25, 0x73,        //   Logical Maximum (0x73)     - 8-bit
    0x19, 0x00,        //   Usage Minimum (0)          - 8-bit
    0x29, 0x73,        //   Usage Maximum (0x73 = F24) - 8-bit
    0x75, 0x08,        //   Report Size (8)
    0x95, 0x01,        //   Report Count (1)
    0x81, 0x00,        //   Input (Data, Array, Absolute)
    0xC0               // End Collection
};

static NimBLEServer*         s_server       = nullptr;
static NimBLECharacteristic* s_mediaReport  = nullptr;
static NimBLECharacteristic* s_keyReport    = nullptr;
static NimBLECharacteristic* s_batteryLevel = nullptr;

static volatile bool s_deviceConnected  = false;
static volatile bool s_advertising      = false;
static volatile bool s_bleSuspended     = false;
static volatile bool s_bleEverConnected = false;
static bool          s_bleInitialized   = false;

static SemaphoreHandle_t s_sendMutex = nullptr;
static portMUX_TYPE      s_statsMux  = portMUX_INITIALIZER_UNLOCKED;

// Thread-safe active connection & subscription snapshot (protected by s_statsMux)
static uint16_t s_activeConnHandle = BLE_HS_CONN_HANDLE_NONE;
static uint8_t  s_mediaSubFlags    = 0;
static uint8_t  s_keySubFlags      = 0;
static uint16_t s_mediaAttrHandle  = 0;
static uint16_t s_keyAttrHandle    = 0;

// ============================================================================
//  DIAGNOSTICS & EVENT RING BUFFER
// ============================================================================
static bool     s_prefixId        = false; // true -> prepend Report ID byte to notifications
static uint32_t s_connectCount    = 0;
static uint32_t s_disconnectCount = 0;
static uint32_t s_sendCount       = 0;
static uint32_t s_rejectedCount   = 0;
static uint32_t s_mapReadCount    = 0;
static uint16_t s_lastCode        = 0;
static uint8_t  s_lastReport[4]   = { 0 };
static uint8_t  s_lastReportLen   = 0;
static uint32_t s_lastReportMs    = 0;

static BleEventType s_evtType[EVT_RING_SIZE];
static uint32_t     s_evtMs[EVT_RING_SIZE];
static uint8_t      s_evtIdx   = 0;
static uint8_t      s_evtCount = 0;

static void recordBleEvent(BleEventType type) {
    portENTER_CRITICAL(&s_statsMux);
    s_evtType[s_evtIdx] = type;
    s_evtMs[s_evtIdx]   = millis();
    s_evtIdx = (uint8_t)((s_evtIdx + 1U) % EVT_RING_SIZE);
    if (s_evtCount < EVT_RING_SIZE) {
        s_evtCount++;
    }
    portEXIT_CRITICAL(&s_statsMux);
}

static void formatReportHex(const uint8_t* data, uint8_t len, char* out, size_t outSize) {
    if (len == 0 || outSize < 2) {
        if (outSize >= 2) {
            out[0] = '-';
            out[1] = '\0';
        }
        return;
    }
    size_t pos = 0;
    for (uint8_t i = 0; i < len && pos + 3 < outSize; i++) {
        if (i > 0 && pos + 1 < outSize) {
            out[pos++] = ' ';
        }
        int written = snprintf(out + pos, outSize - pos, "%02X", data[i]);
        if (written > 0) {
            pos += (size_t)written;
        }
    }
    out[pos] = '\0';
}

// ============================================================================
//  NIMBLE CALLBACKS (run inside nimble_host task - NEVER block or vTaskDelay)
// ============================================================================
class ReportCallbacks : public NimBLECharacteristicCallbacks {
    void onSubscribe(NimBLECharacteristic* pChar, ble_gap_conn_desc* desc, uint16_t sub) override {
        portENTER_CRITICAL(&s_statsMux);
        if (desc != nullptr && desc->conn_handle == s_activeConnHandle) {
            if (pChar == s_keyReport) {
                s_keySubFlags = (uint8_t)(sub & 0xFFU);
            } else if (pChar == s_mediaReport) {
                s_mediaSubFlags = (uint8_t)(sub & 0xFFU);
            }
        }
        portEXIT_CRITICAL(&s_statsMux);

        bool isKeys = (pChar == s_keyReport);
        BleEventType evt = isKeys
            ? (sub > 0 ? BleEventType::SUB_KEYS : BleEventType::UNSUB_KEYS)
            : (sub > 0 ? BleEventType::SUB_MEDIA : BleEventType::UNSUB_MEDIA);
        recordBleEvent(evt);
        BLE_LOG("[BLE] %s %s\n", sub > 0 ? "SUB" : "UNSUB", isKeys ? "KEYS" : "MEDIA");
    }
};

// Reading Report Map (0x2A4B) confirms the phone performed fresh GATT service discovery
class ReportMapCallbacks : public NimBLECharacteristicCallbacks {
    void onRead(NimBLECharacteristic* pChar) override {
        (void)pChar;
        portENTER_CRITICAL(&s_statsMux);
        s_mapReadCount++;
        portEXIT_CRITICAL(&s_statsMux);
        recordBleEvent(BleEventType::MAP_READ);
        BLE_LOGS("[BLE] Host read Report Map (0x2A4B)");
    }
};

class ServerCallbacks : public NimBLEServerCallbacks {
    void onConnect(NimBLEServer* pServer, ble_gap_conn_desc* desc) override {
        if (desc == nullptr) return;

        bool rejectExtra = false;
        uint32_t cnt = 0;

        portENTER_CRITICAL(&s_statsMux);
        if (s_activeConnHandle != BLE_HS_CONN_HANDLE_NONE &&
            s_activeConnHandle != desc->conn_handle) {
            rejectExtra = true;
        } else {
            s_activeConnHandle = desc->conn_handle;
            s_deviceConnected  = true;
            s_bleEverConnected = true;
            s_advertising      = false;
            s_mediaSubFlags    = 0;
            s_keySubFlags      = 0;
            s_connectCount++;
            cnt = s_connectCount;
        }
        portEXIT_CRITICAL(&s_statsMux);

        if (rejectExtra) {
            BLE_LOGS("[BLE] Rejecting extra concurrent peer");
            pServer->disconnect(desc->conn_handle);
            return;
        }

        recordBleEvent(BleEventType::CONNECT);
        if (NimBLEDevice::getAdvertising()->isAdvertising()) {
            NimBLEDevice::stopAdvertising();
        }
        BLE_LOG("[BLE] Device connected (#%u)\n", (unsigned)cnt);
        busLog_push(BusLogCat::BLE_HID, "Connected (#%u)", (unsigned)cnt);
    }

    void onDisconnect(NimBLEServer* pServer, ble_gap_conn_desc* desc) override {
        bool ignoreExtra = false;
        uint32_t cnt = 0;

        portENTER_CRITICAL(&s_statsMux);
        if (desc != nullptr &&
            s_activeConnHandle != BLE_HS_CONN_HANDLE_NONE &&
            s_activeConnHandle != desc->conn_handle) {
            ignoreExtra = true;
        } else {
            s_activeConnHandle = BLE_HS_CONN_HANDLE_NONE;
            s_deviceConnected  = false;
            s_mediaSubFlags    = 0;
            s_keySubFlags      = 0;
            s_disconnectCount++;
            cnt = s_disconnectCount;
        }
        portEXIT_CRITICAL(&s_statsMux);

        if (ignoreExtra) return;

        recordBleEvent(BleEventType::DISCONNECT);
        BLE_LOG("[BLE] Device disconnected (#%u)\n", (unsigned)cnt);
        busLog_push(BusLogCat::BLE_HID, "Disconnected (#%u)", (unsigned)cnt);

        if (!s_bleSuspended && pServer->getConnectedCount() == 0) {
            NimBLEDevice::startAdvertising();
            s_advertising = NimBLEDevice::getAdvertising()->isAdvertising();
            BLE_LOGS(s_advertising ? "[BLE] Advertising restarted"
                                   : "[BLE] Advertising restart failed");
        } else {
            s_advertising = NimBLEDevice::getAdvertising()->isAdvertising();
            BLE_LOGS("[BLE] Suspended or still connected - not restarting advertising");
        }
    }
};

// ============================================================================
//  INTERNAL REPORT TRANSMITTER (bypasses unprotected NimBLE m_subscribedVec)
// ============================================================================
static void sendHidReport(NimBLECharacteristic* reportChar, uint8_t reportId,
                          const uint8_t* payload, uint8_t payloadLen,
                          uint16_t logicalCode, const char* label) {
    if (s_sendMutex) {
        xSemaphoreTake(s_sendMutex, portMAX_DELAY);
    }

    bool     isKey      = (reportChar == s_keyReport);
    uint16_t connHandle = BLE_HS_CONN_HANDLE_NONE;
    uint8_t  subFlags   = 0;
    uint16_t attrHandle = 0;
    bool     usePrefix  = false;

    portENTER_CRITICAL(&s_statsMux);
    connHandle = s_activeConnHandle;
    subFlags   = isKey ? s_keySubFlags : s_mediaSubFlags;
    attrHandle = isKey ? s_keyAttrHandle : s_mediaAttrHandle;
    usePrefix  = s_prefixId;
    portEXIT_CRITICAL(&s_statsMux);

    if (connHandle == BLE_HS_CONN_HANDLE_NONE || reportChar == nullptr ||
        attrHandle == 0 || attrHandle == 0xFFFF) {
        portENTER_CRITICAL(&s_statsMux);
        s_rejectedCount++;
        portEXIT_CRITICAL(&s_statsMux);
        if (s_sendMutex) xSemaphoreGive(s_sendMutex);
        BLE_LOG("[BLE] REJECTED %s 0x%04X (not connected)\n", label, logicalCode);
        busLog_push(BusLogCat::BLE_HID, "Rejected %s 0x%04X (disconnected)", label, logicalCode);
        return;
    }

    if ((subFlags & 0x01U) == 0) {
        portENTER_CRITICAL(&s_statsMux);
        s_rejectedCount++;
        portEXIT_CRITICAL(&s_statsMux);
        if (s_sendMutex) xSemaphoreGive(s_sendMutex);
        BLE_LOG("[BLE] REJECTED %s 0x%04X (no CCCD subscription)\n", label, logicalCode);
        busLog_push(BusLogCat::BLE_HID, "Rejected %s 0x%04X (no CCCD sub)", label, logicalCode);
        return;
    }

    uint8_t pressBuf[4]   = { 0 };
    uint8_t releaseBuf[4] = { 0 };
    uint8_t len = 0;

    if (usePrefix) {
        pressBuf[len]   = reportId;
        releaseBuf[len] = reportId;
        len++;
    }
    for (uint8_t i = 0; i < payloadLen && len < sizeof(pressBuf); i++) {
        pressBuf[len]   = payload[i];
        releaseBuf[len] = 0;
        len++;
    }

    reportChar->setValue(pressBuf, len);

    struct os_mbuf* om = ble_hs_mbuf_from_flat(pressBuf, len);
    if (om == nullptr) {
        reportChar->setValue(releaseBuf, len);
        portENTER_CRITICAL(&s_statsMux);
        s_rejectedCount++;
        portEXIT_CRITICAL(&s_statsMux);
        if (s_sendMutex) xSemaphoreGive(s_sendMutex);
        BLE_LOG("[BLE] REJECTED %s 0x%04X (no mbuf)\n", label, logicalCode);
        busLog_push(BusLogCat::BLE_HID, "Rejected %s 0x%04X (no mbuf)", label, logicalCode);
        return;
    }

    int rc = ble_gatts_notify_custom(connHandle, attrHandle, om);
    if (rc != 0) {
        reportChar->setValue(releaseBuf, len);
        portENTER_CRITICAL(&s_statsMux);
        s_rejectedCount++;
        portEXIT_CRITICAL(&s_statsMux);
        if (s_sendMutex) xSemaphoreGive(s_sendMutex);
        BLE_LOG("[BLE] Notify err %d (%s 0x%04X)\n", rc, label, logicalCode);
        busLog_push(BusLogCat::BLE_HID, "Notify err %d (%s 0x%04X)", rc, label, logicalCode);
        return;
    }

    uint32_t nowMs     = millis();
    uint32_t sendsSnap = 0;
    portENTER_CRITICAL(&s_statsMux);
    s_lastCode      = logicalCode;
    s_sendCount++;
    sendsSnap       = s_sendCount;
    s_lastReportMs  = nowMs;
    s_lastReportLen = (len > sizeof(s_lastReport)) ? sizeof(s_lastReport) : len;
    memcpy(s_lastReport, pressBuf, s_lastReportLen);
    portEXIT_CRITICAL(&s_statsMux);
    (void)sendsSnap;

    busLog_push(BusLogCat::BLE_HID, "Sent %s 0x%04X", label, logicalCode);

    if (BLE_VERBOSE_LOG) {
        char hexBuf[16];
        formatReportHex(pressBuf, len, hexBuf, sizeof(hexBuf));
        BLE_LOG("[BLE] %s 0x%04X -> [%s] sends=%u\n",
                label, logicalCode, hexBuf, (unsigned)sendsSnap);
    }

    vTaskDelay(pdMS_TO_TICKS(KEY_HOLD_MS));

    reportChar->setValue(releaseBuf, len);

    bool stillSubscribed = false;
    portENTER_CRITICAL(&s_statsMux);
    stillSubscribed = (s_activeConnHandle == connHandle) &&
                      (((isKey ? s_keySubFlags : s_mediaSubFlags) & 0x01U) != 0);
    portEXIT_CRITICAL(&s_statsMux);

    if (stillSubscribed) {
        struct os_mbuf* relOm = ble_hs_mbuf_from_flat(releaseBuf, len);
        if (relOm != nullptr) {
            ble_gatts_notify_custom(connHandle, attrHandle, relOm);
        }
    }

    if (s_sendMutex) {
        xSemaphoreGive(s_sendMutex);
    }
}

// ============================================================================
//  PUBLIC API
// ============================================================================

void ble_hid_init() {
    if (s_bleInitialized) {
        ble_hid_start_advertising();
        return;
    }

    BLE_LOGS("[BLE] NimBLE HID init...");
    char bleName[25] = {};
    btnMap_getDeviceNames(bleName, sizeof(bleName), nullptr, 0);
    NimBLEDevice::init(bleName[0] ? bleName : DEVICE_BLE_NAME);

    s_sendMutex = xSemaphoreCreateMutex();

    {
        Preferences pref;
        if (pref.begin(HID_NVS_NS, true)) {
            bool pfx = (pref.getUChar(HID_NVS_PFX, 0) != 0);
            pref.end();
            portENTER_CRITICAL(&s_statsMux);
            s_prefixId = pfx;
            portEXIT_CRITICAL(&s_statsMux);
        }
    }
    BLE_LOG("[BLE] Prefix Report ID: %s\n", s_prefixId ? "ON" : "OFF");

    NimBLEDevice::setSecurityAuth(true, false, false);         // Bond, no MITM
    NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT); // Just Works

    s_server = NimBLEDevice::createServer();
    s_server->setCallbacks(new ServerCallbacks());
    s_server->advertiseOnDisconnect(false);

    // ---------------- HID Service (0x1812) ----------------
    NimBLEService* pHid = s_server->createService(NimBLEUUID((uint16_t)0x1812));

    NimBLECharacteristic* pHidInfo = pHid->createCharacteristic(
        NimBLEUUID((uint16_t)0x2A4A), NIMBLE_PROPERTY::READ, 4);
    uint8_t hidInfoVal[4] = { 0x11, 0x01, 0x00, 0x02 };
    pHidInfo->setValue(hidInfoVal, sizeof(hidInfoVal));

    NimBLECharacteristic* pRptMap = pHid->createCharacteristic(
        NimBLEUUID((uint16_t)0x2A4B), NIMBLE_PROPERTY::READ, sizeof(s_reportMap));
    pRptMap->setCallbacks(new ReportMapCallbacks());
    pRptMap->setValue((uint8_t*)s_reportMap, sizeof(s_reportMap));

    // HID Control Point (0x2A4C)
    pHid->createCharacteristic(
        NimBLEUUID((uint16_t)0x2A4C), NIMBLE_PROPERTY::WRITE_NR, 4);

    // Protocol Mode (0x2A4E): Report Protocol (required by Android)
    NimBLECharacteristic* pProtocolMode = pHid->createCharacteristic(
        NimBLEUUID((uint16_t)0x2A4E),
        NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::WRITE_NR, 4);
    uint8_t protocol = 0x01;
    pProtocolMode->setValue(&protocol, 1);

    // Input Report #1: Consumer Media (Report ID 1)
    s_mediaReport = pHid->createCharacteristic(
        NimBLEUUID((uint16_t)0x2A4D), NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY, 8);
    s_mediaReport->setCallbacks(new ReportCallbacks());
    NimBLEDescriptor* pRef1 = s_mediaReport->createDescriptor(
        NimBLEUUID((uint16_t)0x2908), NIMBLE_PROPERTY::READ, 2);
    uint8_t ref1Val[2] = { MEDIA_REPORT_ID, 0x01 };
    pRef1->setValue(ref1Val, sizeof(ref1Val));
    uint8_t zeroMedia[2] = { 0, 0 };
    s_mediaReport->setValue(zeroMedia, sizeof(zeroMedia));

    // Input Report #2: Keyboard F1..F24 (Report ID 2)
    s_keyReport = pHid->createCharacteristic(
        NimBLEUUID((uint16_t)0x2A4D), NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY, 8);
    s_keyReport->setCallbacks(new ReportCallbacks());
    NimBLEDescriptor* pRef2 = s_keyReport->createDescriptor(
        NimBLEUUID((uint16_t)0x2908), NIMBLE_PROPERTY::READ, 2);
    uint8_t ref2Val[2] = { KEYS_REPORT_ID, 0x01 };
    pRef2->setValue(ref2Val, sizeof(ref2Val));
    uint8_t zeroKey[1] = { 0 };
    s_keyReport->setValue(zeroKey, sizeof(zeroKey));

    pHid->start();

    // ---------------- Battery Service (0x180F) ----------------
    NimBLEService* pBatt = s_server->createService(NimBLEUUID((uint16_t)0x180F));
    s_batteryLevel = pBatt->createCharacteristic(
        NimBLEUUID((uint16_t)0x2A19), NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY, 4);
    uint8_t level = 100;
    s_batteryLevel->setValue(&level, 1);
    pBatt->start();

    // ---------------- Device Information Service (0x180A) ----------------
    NimBLEService* pDevInfo = s_server->createService(NimBLEUUID((uint16_t)0x180A));
    NimBLECharacteristic* pManuf = pDevInfo->createCharacteristic(
        NimBLEUUID((uint16_t)0x2A29), NIMBLE_PROPERTY::READ, 32);
    pManuf->setValue(DEVICE_MANUFACTURER);

    NimBLECharacteristic* pPnp = pDevInfo->createCharacteristic(
        NimBLEUUID((uint16_t)0x2A50), NIMBLE_PROPERTY::READ, 8);
    uint8_t pnpVal[7] = { 0x02, 0x02, 0xE5, 0x11, 0xA1, 0x10, 0x02 };
    pPnp->setValue(pnpVal, sizeof(pnpVal));
    pDevInfo->start();

    // Register GATT table explicitly so characteristic value handles are assigned
    s_server->start();
    portENTER_CRITICAL(&s_statsMux);
    s_mediaAttrHandle = s_mediaReport->getHandle();
    s_keyAttrHandle   = s_keyReport->getHandle();
    portEXIT_CRITICAL(&s_statsMux);

    // Configure advertising payload once (never duplicate UUIDs on restart)
    NimBLEAdvertising* pAdv = NimBLEDevice::getAdvertising();
    pAdv->addServiceUUID(NimBLEUUID((uint16_t)0x1812));
    pAdv->setAppearance(HID_APPEARANCE_KEYBOARD);

    s_bleInitialized = true;
    BLE_LOGS("[BLE] Services started");
    ble_hid_start_advertising();
    BLE_LOGS("[BLE] HID device initialized");
}

void ble_hid_send_button(uint16_t usageCode) {
    if (usageCode >= HID_FKEY_MIN && usageCode <= HID_FKEY_MAX) {
        uint8_t n = (uint8_t)(usageCode - 0xF000U);
        uint8_t usage = (n <= 12) ? (uint8_t)(0x3AU + n - 1U)   // F1..F12
                                  : (uint8_t)(0x68U + n - 13U); // F13..F24
        sendHidReport(s_keyReport, KEYS_REPORT_ID, &usage, 1, usageCode, "Key");
    } else if (usageCode >= HID_MEDIA_MIN && usageCode <= HID_MEDIA_MAX) {
        uint8_t payload[2] = {
            (uint8_t)(usageCode & 0xFFU),
            (uint8_t)(usageCode >> 8U)
        };
        sendHidReport(s_mediaReport, MEDIA_REPORT_ID, payload, 2, usageCode, "Media");
    } else {
        BLE_LOG("[BLE] Invalid HID code 0x%04X (valid: 0x0001..0x03FF or 0xF001..0xF018)\n",
                usageCode);
    }
}

void ble_hid_suspend(bool suspend) {
    s_bleSuspended = suspend;
    if (suspend) {
        ble_hid_stop_advertising();
        BLE_LOGS("[BLE] Suspended (advertising off)");
    } else {
        BLE_LOGS("[BLE] Resumed");
        if (!ble_hid_is_connected()) {
            ble_hid_start_advertising();
        }
    }
}

bool ble_hid_is_connected()   { return s_deviceConnected; }
bool ble_hid_is_advertising() {
    return s_bleInitialized && NimBLEDevice::getAdvertising()->isAdvertising();
}
bool ble_hid_is_suspended()   { return s_bleSuspended; }
bool ble_hid_ever_connected() { return s_bleEverConnected; }

bool ble_hid_delete_bonds() {
    if (!s_bleInitialized) {
        BLE_LOGS("[BLE] Stack not initialized");
        return false;
    }

    s_bleSuspended = true;
    ble_hid_stop_advertising();

    uint16_t connHandle = BLE_HS_CONN_HANDLE_NONE;
    portENTER_CRITICAL(&s_statsMux);
    connHandle = s_activeConnHandle;
    portEXIT_CRITICAL(&s_statsMux);

    if (connHandle != BLE_HS_CONN_HANDLE_NONE && s_server != nullptr) {
        s_server->disconnect(connHandle);
        vTaskDelay(pdMS_TO_TICKS(150));
    }

    NimBLEDevice::deleteAllBonds();
    BLE_LOGS("[BLE] All bonds deleted - re-pair phone");
    return true;
}

void ble_hid_start_advertising() {
    if (!s_bleInitialized || s_bleSuspended || ble_hid_is_connected()) return;

    NimBLEAdvertising* pAdv = NimBLEDevice::getAdvertising();
    if (!pAdv->isAdvertising()) {
        NimBLEDevice::startAdvertising();
    }
    s_advertising = pAdv->isAdvertising();
    BLE_LOGS(s_advertising ? "[BLE] Advertising started" : "[BLE] Advertising start failed");
}

void ble_hid_stop_advertising() {
    if (!s_bleInitialized) return;

    NimBLEAdvertising* pAdv = NimBLEDevice::getAdvertising();
    if (pAdv->isAdvertising()) {
        NimBLEDevice::stopAdvertising();
    }
    s_advertising = false;
    BLE_LOGS("[BLE] Advertising stopped");
}

BleHidStats ble_hid_get_stats() {
    BleHidStats stats = {};
    uint8_t rawReport[4] = { 0 };
    uint8_t rawLen = 0;

    portENTER_CRITICAL(&s_statsMux);
    stats.connectCount    = s_connectCount;
    stats.disconnectCount = s_disconnectCount;
    stats.sendCount       = s_sendCount;
    stats.rejectedCount   = s_rejectedCount;
    stats.mapReadCount    = s_mapReadCount;
    stats.mediaSubs       = (s_mediaSubFlags != 0) ? 1 : 0;
    stats.keySubs         = (s_keySubFlags != 0) ? 1 : 0;
    stats.lastCode        = s_lastCode;
    stats.lastReportMs    = s_lastReportMs;
    stats.prefixId        = s_prefixId;
    rawLen                = s_lastReportLen;
    memcpy(rawReport, s_lastReport, sizeof(rawReport));
    portEXIT_CRITICAL(&s_statsMux);

    formatReportHex(rawReport, rawLen, stats.lastReportHex, sizeof(stats.lastReportHex));
    return stats;
}

bool ble_hid_get_prefix() {
    bool pfx;
    portENTER_CRITICAL(&s_statsMux);
    pfx = s_prefixId;
    portEXIT_CRITICAL(&s_statsMux);
    return pfx;
}

bool ble_hid_set_prefix(bool on) {
    Preferences pref;
    if (!pref.begin(HID_NVS_NS, false)) {
        BLE_LOGS("[BLE] Failed to open NVS for prefix save");
        return false;
    }
    pref.putUChar(HID_NVS_PFX, on ? 1 : 0);
    pref.end();

    portENTER_CRITICAL(&s_statsMux);
    s_prefixId = on;
    portEXIT_CRITICAL(&s_statsMux);

    BLE_LOG("[BLE] Prefix Report ID: %s (saved to NVS)\n", on ? "ON" : "OFF");
    return true;
}

String ble_hid_events_json() {
    BleEventType types[EVT_RING_SIZE];
    uint32_t     times[EVT_RING_SIZE];
    uint8_t      count = 0;
    uint8_t      startIdx = 0;

    portENTER_CRITICAL(&s_statsMux);
    count = s_evtCount;
    if (count > 0) {
        startIdx = (uint8_t)((s_evtIdx + EVT_RING_SIZE - count) % EVT_RING_SIZE);
        for (uint8_t i = 0; i < count; i++) {
            uint8_t idx = (uint8_t)((startIdx + i) % EVT_RING_SIZE);
            types[i] = s_evtType[idx];
            times[i] = s_evtMs[idx];
        }
    }
    portEXIT_CRITICAL(&s_statsMux);

    String s = "[";
    for (uint8_t i = 0; i < count; i++) {
        if (i > 0) s += ",";
        s += "[" + String((int)types[i]) + "," + String((unsigned long)times[i]) + "]";
    }
    return s + "]";
}

uint32_t ble_hid_get_host_stack_hwm() {
    return (uint32_t)nimble_port_freertos_get_hs_hwm();
}
