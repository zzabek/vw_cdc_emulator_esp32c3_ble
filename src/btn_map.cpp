// ============================================================================
//  btn_map.cpp — Dynamic Command Mapping, Auto-Learn & Keepalive NVS Store
// ============================================================================

#include "btn_map.h"
#include "ble_hid.h"
#include "config.h"

#include <Preferences.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static constexpr const char* NVS_NS_CONFIG   = "cdccfg";
static constexpr const char* NVS_KEY_BLOB    = "cfg";
static constexpr const char* NVS_LEGACY_NS_1 = "btncfg";
static constexpr const char* NVS_LEGACY_NS_2 = "btncfg2";

static constexpr uint32_t CFG_MAGIC          = 0x43444334UL; // "CDC4"
static constexpr uint16_t CFG_VERSION        = 5;

static constexpr uint32_t KEEPALIVE_MIN_MS   = 1000U;
static constexpr uint32_t KEEPALIVE_MAX_MS   = 60000U;
static constexpr size_t   BLE_NAME_BUF_LEN   = 25; // max 24 chars + NUL
static constexpr size_t   WIFI_SSID_BUF_LEN  = 33; // max 32 chars + NUL

struct PersistedConfig {
    uint32_t        magic;
    uint16_t        version;
    uint8_t         reserved;
    uint8_t         entryCount;
    KeepaliveConfig keepalive;
    char            bleName[BLE_NAME_BUF_LEN];
    char            wifiSsid[WIFI_SSID_BUF_LEN];
    CmdEntry        entries[CMD_MAP_MAX_ENTRIES];
};

struct CmdEntryV4 {
    uint8_t     cmdCode;
    char        name[CMD_NAME_MAX_LEN];
    uint16_t    hidCode;
    RadioAction radioAction;
    uint8_t     actionParam;
};

struct PersistedConfigV4 {
    uint32_t        magic;
    uint16_t        version;
    uint8_t         reserved;
    uint8_t         entryCount;
    KeepaliveConfig keepalive;
    char            bleName[BLE_NAME_BUF_LEN];
    char            wifiSsid[WIFI_SSID_BUF_LEN];
    CmdEntryV4      entries[CMD_MAP_MAX_ENTRIES];
};

static_assert(sizeof(PersistedConfig) != sizeof(PersistedConfigV4),
              "NVS layout v4/v5 must differ");

// Pre-seeded 6 disc buttons matching classic setup:
//   - Discs 1..3 Sticky (stays on selected disc)
//   - Discs 4..6 Momentary (250 ms flash, then returns to active sticky disc)
// All other radio buttons (Next, Prev, Scan, Mix, etc.) auto-learn on press.
static const CmdEntry DEFAULT_DISC_ENTRIES[] = {
    { 0x0C, "DISC_1", 0xF001, RadioAction::DISC_STICKY,    1, RadioAction::NONE },
    { 0x8C, "DISC_2", 0xF002, RadioAction::DISC_STICKY,    2, RadioAction::NONE },
    { 0x4C, "DISC_3", 0xF003, RadioAction::DISC_STICKY,    3, RadioAction::NONE },
    { 0xCC, "DISC_4", 0xF004, RadioAction::DISC_MOMENTARY, 4, RadioAction::NONE },
    { 0x2C, "DISC_5", 0xF005, RadioAction::DISC_MOMENTARY, 5, RadioAction::NONE },
    { 0xAC, "DISC_6", 0xF006, RadioAction::DISC_MOMENTARY, 6, RadioAction::NONE },
};
static constexpr size_t DEFAULT_DISC_COUNT =
    sizeof(DEFAULT_DISC_ENTRIES) / sizeof(DEFAULT_DISC_ENTRIES[0]);

static SemaphoreHandle_t s_mapMutex = nullptr;
static SemaphoreHandle_t s_nvsMutex = nullptr;

static PersistedConfig s_cfg    = {};
static LastRxInfo      s_lastRx = {};
static volatile bool   s_dirty  = false;

// ============================================================================
//  INTERNAL HELPERS
// ============================================================================

bool btnMap_isValidExtraAction(RadioAction action) {
    switch (action) {
    case RadioAction::NONE:
    case RadioAction::TRACK_NEXT:
    case RadioAction::TRACK_PREV:
    case RadioAction::SCAN_TOGGLE:
    case RadioAction::RANDOM_TOGGLE:
    case RadioAction::SCAN_ON:
    case RadioAction::PLAY_NORMAL:
        return true;
    default:
        return false;
    }
}

static void sanitizeEntry(CmdEntry& entry) {
    // Ensure null-terminated safe name (strip control characters)
    entry.name[CMD_NAME_MAX_LEN - 1] = '\0';
    for (size_t i = 0; i < CMD_NAME_MAX_LEN - 1 && entry.name[i] != '\0'; i++) {
        uint8_t ch = (uint8_t)entry.name[i];
        if (ch < 0x20 || ch == 0x7F) {
            entry.name[i] = '_';
        }
    }
    if (entry.name[0] == '\0') {
        snprintf(entry.name, sizeof(entry.name), "CMD_0x%02X", entry.cmdCode);
    }

    if (!ble_hid_is_valid_code(entry.hidCode, true)) {
        entry.hidCode = 0x0000;
    }

    if ((uint8_t)entry.radioAction > RADIO_ACTION_MAX) {
        entry.radioAction = RadioAction::NONE;
    }

    if (entry.radioAction == RadioAction::DISC_STICKY ||
        entry.radioAction == RadioAction::DISC_MOMENTARY) {
        if (entry.actionParam < 1 || entry.actionParam > 6) {
            entry.actionParam = 1;
        }
        if (!btnMap_isValidExtraAction(entry.extraAction)) {
            entry.extraAction = RadioAction::NONE;
        }
    } else {
        entry.actionParam = 0;
        entry.extraAction = RadioAction::NONE;
    }
}

static KeepaliveConfig sanitizeKeepalive(KeepaliveConfig cfg) {
    if (cfg.intervalMs < KEEPALIVE_MIN_MS) cfg.intervalMs = KEEPALIVE_MIN_MS;
    if (cfg.intervalMs > KEEPALIVE_MAX_MS) cfg.intervalMs = KEEPALIVE_MAX_MS;
    if (!ble_hid_is_valid_code(cfg.hidCode, !cfg.enabled)) {
        cfg.hidCode = KEEPALIVE_DEFAULT_HID_CODE;
    }
    return cfg;
}

// If no disc is configured as DISC_STICKY, promote all momentary discs to
// DISC_STICKY because there is no sticky disc left to return to.
static bool enforceAtLeastOneStickyDiscLocked() {
    bool hasSticky    = false;
    bool hasMomentary = false;
    for (size_t i = 0; i < s_cfg.entryCount; i++) {
        if (s_cfg.entries[i].radioAction == RadioAction::DISC_STICKY) {
            hasSticky = true;
        } else if (s_cfg.entries[i].radioAction == RadioAction::DISC_MOMENTARY) {
            hasMomentary = true;
        }
    }
    if (!hasSticky && hasMomentary) {
        for (size_t i = 0; i < s_cfg.entryCount; i++) {
            if (s_cfg.entries[i].radioAction == RadioAction::DISC_MOMENTARY) {
                s_cfg.entries[i].radioAction = RadioAction::DISC_STICKY;
            }
        }
        return true;
    }
    return false;
}

static bool sanitizeDeviceName(const char* in, char* out, size_t maxBufLen, const char* fallback) {
    if (!in) {
        if (fallback) {
            strncpy(out, fallback, maxBufLen - 1);
            out[maxBufLen - 1] = '\0';
        }
        return false;
    }
    String s(in);
    s.trim();
    if (s.length() == 0 || s.length() >= maxBufLen) {
        if (fallback) {
            strncpy(out, fallback, maxBufLen - 1);
            out[maxBufLen - 1] = '\0';
        }
        return false;
    }
    for (unsigned i = 0; i < s.length(); i++) {
        uint8_t ch = (uint8_t)s[i];
        if (ch < 0x20 || ch > 0x7E) {
            if (fallback) {
                strncpy(out, fallback, maxBufLen - 1);
                out[maxBufLen - 1] = '\0';
            }
            return false;
        }
    }
    strncpy(out, s.c_str(), maxBufLen - 1);
    out[maxBufLen - 1] = '\0';
    return true;
}

static void populateDefaultConfigLocked() {
    memset(&s_cfg, 0, sizeof(s_cfg));
    s_cfg.magic      = CFG_MAGIC;
    s_cfg.version    = CFG_VERSION;
    s_cfg.entryCount = (uint8_t)DEFAULT_DISC_COUNT;
    s_cfg.keepalive  = sanitizeKeepalive({
        KEEPALIVE_DEFAULT_ENABLED,
        KEEPALIVE_DEFAULT_INTERVAL_MS,
        KEEPALIVE_DEFAULT_HID_CODE
    });
    sanitizeDeviceName(DEVICE_BLE_NAME,  s_cfg.bleName,  sizeof(s_cfg.bleName),  "RCD310");
    sanitizeDeviceName(DEVICE_WIFI_SSID, s_cfg.wifiSsid, sizeof(s_cfg.wifiSsid), "RCD310");
    memcpy(s_cfg.entries, DEFAULT_DISC_ENTRIES, sizeof(DEFAULT_DISC_ENTRIES));
}

static int findEntryIndexLocked(uint8_t cmdCode) {
    for (size_t i = 0; i < s_cfg.entryCount; i++) {
        if (s_cfg.entries[i].cmdCode == cmdCode) {
            return (int)i;
        }
    }
    return -1;
}

static void appendJsonEscaped(String& out, const char* text) {
    for (size_t i = 0; text[i] != '\0'; i++) {
        char ch = text[i];
        if (ch == '"' || ch == '\\') {
            out += '\\';
            out += ch;
        } else if ((uint8_t)ch >= 0x20) {
            out += ch;
        }
    }
}

static void clearLegacyNamespace(const char* ns) {
    Preferences oldPref;
    if (oldPref.begin(ns, false)) {
        oldPref.clear();
        oldPref.end();
    }
}

// ============================================================================
//  PUBLIC API
// ============================================================================

void btnMap_init() {
    if (!s_mapMutex) s_mapMutex = xSemaphoreCreateMutex();
    if (!s_nvsMutex) s_nvsMutex = xSemaphoreCreateMutex();

    bool loadedFromNvs  = false;
    bool migratedFromV4 = false;
    PersistedConfig loaded = {};

    if (s_nvsMutex) xSemaphoreTake(s_nvsMutex, portMAX_DELAY);
    Preferences pref;
    if (pref.begin(NVS_NS_CONFIG, true)) {
        size_t len = pref.getBytesLength(NVS_KEY_BLOB);
        if (len == sizeof(PersistedConfig)) {
            size_t readLen = pref.getBytes(NVS_KEY_BLOB, &loaded, sizeof(PersistedConfig));
            if (readLen == sizeof(PersistedConfig) &&
                loaded.magic == CFG_MAGIC &&
                loaded.version == CFG_VERSION &&
                loaded.entryCount <= CMD_MAP_MAX_ENTRIES) {
                loadedFromNvs = true;
            }
        } else if (len == sizeof(PersistedConfigV4)) {
            static PersistedConfigV4 legacy;
            memset(&legacy, 0, sizeof(legacy));
            size_t readLen = pref.getBytes(NVS_KEY_BLOB, &legacy, sizeof(PersistedConfigV4));
            if (readLen == sizeof(PersistedConfigV4) &&
                legacy.magic == CFG_MAGIC &&
                legacy.version == 4 &&
                legacy.entryCount <= CMD_MAP_MAX_ENTRIES) {
                loaded.magic      = CFG_MAGIC;
                loaded.version    = CFG_VERSION;
                loaded.reserved   = 0;
                loaded.entryCount = legacy.entryCount;
                loaded.keepalive  = legacy.keepalive;
                memcpy(loaded.bleName,  legacy.bleName,  sizeof(loaded.bleName));
                memcpy(loaded.wifiSsid, legacy.wifiSsid, sizeof(loaded.wifiSsid));
                for (size_t i = 0; i < legacy.entryCount; i++) {
                    loaded.entries[i].cmdCode     = legacy.entries[i].cmdCode;
                    memcpy(loaded.entries[i].name, legacy.entries[i].name, CMD_NAME_MAX_LEN);
                    loaded.entries[i].hidCode     = legacy.entries[i].hidCode;
                    loaded.entries[i].radioAction = legacy.entries[i].radioAction;
                    loaded.entries[i].actionParam = legacy.entries[i].actionParam;
                    loaded.entries[i].extraAction = RadioAction::NONE;
                }
                loadedFromNvs  = true;
                migratedFromV4 = true;
            }
        }
        pref.end();
    }

    if (!loadedFromNvs) {
        clearLegacyNamespace(NVS_LEGACY_NS_1);
        clearLegacyNamespace(NVS_LEGACY_NS_2);
    }
    if (s_nvsMutex) xSemaphoreGive(s_nvsMutex);

    if (s_mapMutex) xSemaphoreTake(s_mapMutex, portMAX_DELAY);
    if (loadedFromNvs) {
        s_cfg = loaded;
        s_cfg.keepalive = sanitizeKeepalive(s_cfg.keepalive);
        sanitizeDeviceName(s_cfg.bleName,  s_cfg.bleName,  sizeof(s_cfg.bleName),  DEVICE_BLE_NAME);
        sanitizeDeviceName(s_cfg.wifiSsid, s_cfg.wifiSsid, sizeof(s_cfg.wifiSsid), DEVICE_WIFI_SSID);
        for (size_t i = 0; i < s_cfg.entryCount; i++) {
            sanitizeEntry(s_cfg.entries[i]);
        }
        s_dirty = enforceAtLeastOneStickyDiscLocked() || migratedFromV4;
    } else {
        populateDefaultConfigLocked();
        s_dirty = true;
    }
    memset(&s_lastRx, 0, sizeof(s_lastRx));
    if (s_mapMutex) xSemaphoreGive(s_mapMutex);

    if (migratedFromV4) {
        Serial.println("[BTNM] Migrated NVS config v4 -> v5");
    }
    Serial.printf("[BTNM] Loaded %u button mappings (%s)\n",
                  (unsigned)s_cfg.entryCount,
                  loadedFromNvs ? "NVS" : "default CD 1-6 + auto-learn");
}

bool btnMap_isDirty() {
    return s_dirty;
}

bool btnMap_saveIfDirty() {
    if (!s_dirty) return true;

    PersistedConfig snapshot = {};
    if (s_mapMutex) xSemaphoreTake(s_mapMutex, portMAX_DELAY);
    if (!s_dirty) {
        if (s_mapMutex) xSemaphoreGive(s_mapMutex);
        return true;
    }
    snapshot = s_cfg;
    s_dirty = false;
    if (s_mapMutex) xSemaphoreGive(s_mapMutex);

    bool ok = false;
    if (s_nvsMutex) xSemaphoreTake(s_nvsMutex, portMAX_DELAY);
    Preferences pref;
    if (pref.begin(NVS_NS_CONFIG, false)) {
        size_t written = pref.putBytes(NVS_KEY_BLOB, &snapshot, sizeof(PersistedConfig));
        pref.end();
        ok = (written == sizeof(PersistedConfig));
    }
    if (s_nvsMutex) xSemaphoreGive(s_nvsMutex);

    if (!ok) {
        if (s_mapMutex) xSemaphoreTake(s_mapMutex, portMAX_DELAY);
        s_dirty = true;
        if (s_mapMutex) xSemaphoreGive(s_mapMutex);
        Serial.println("[BTNM] ERROR: Failed to commit config to NVS");
    } else {
        Serial.printf("[BTNM] Saved %u mappings + config to NVS\n",
                      (unsigned)snapshot.entryCount);
    }
    return ok;
}

bool btnMap_handleRxCommand(uint8_t cmdCode, CmdEntry& outEntry, bool& outNewlyLearned) {
    outNewlyLearned = false;
    bool matched = false;

    if (s_mapMutex) xSemaphoreTake(s_mapMutex, portMAX_DELAY);

    int idx = findEntryIndexLocked(cmdCode);
    if (idx >= 0) {
        outEntry = s_cfg.entries[idx];
        matched = true;
    } else if (s_cfg.entryCount < CMD_MAP_MAX_ENTRIES) {
        CmdEntry learned = {};
        learned.cmdCode     = cmdCode;
        learned.hidCode     = 0x0000;
        learned.radioAction = RadioAction::NONE;
        learned.actionParam = 0;
        learned.extraAction = RadioAction::NONE;
        snprintf(learned.name, sizeof(learned.name), "CMD_0x%02X", cmdCode);

        s_cfg.entries[s_cfg.entryCount++] = learned;
        s_dirty = true;

        outEntry        = learned;
        outNewlyLearned = true;
        matched         = true;
    }

    s_lastRx.cmdCode     = cmdCode;
    s_lastRx.timestampMs = millis();
    s_lastRx.valid       = true;
    if (matched) {
        strncpy(s_lastRx.matchedName, outEntry.name, sizeof(s_lastRx.matchedName) - 1);
        s_lastRx.matchedName[sizeof(s_lastRx.matchedName) - 1] = '\0';
    } else {
        strncpy(s_lastRx.matchedName, "(unmapped)", sizeof(s_lastRx.matchedName) - 1);
        s_lastRx.matchedName[sizeof(s_lastRx.matchedName) - 1] = '\0';
    }

    if (s_mapMutex) xSemaphoreGive(s_mapMutex);
    return matched;
}

bool btnMap_peekActions(uint8_t cmdCode, RadioAction& outPrimary, RadioAction& outExtra) {
    outPrimary = RadioAction::NONE;
    outExtra   = RadioAction::NONE;
    bool found = false;
    if (s_mapMutex) xSemaphoreTake(s_mapMutex, portMAX_DELAY);
    int idx = findEntryIndexLocked(cmdCode);
    if (idx >= 0) {
        outPrimary = s_cfg.entries[idx].radioAction;
        outExtra   = s_cfg.entries[idx].extraAction;
        found      = true;
    }
    if (s_mapMutex) xSemaphoreGive(s_mapMutex);
    return found;
}

LastRxInfo btnMap_getLastRx() {
    LastRxInfo info = {};
    if (s_mapMutex) xSemaphoreTake(s_mapMutex, portMAX_DELAY);
    info = s_lastRx;
    if (s_mapMutex) xSemaphoreGive(s_mapMutex);
    return info;
}

bool btnMap_replaceAll(const CmdEntry* entries, size_t count, bool* outAutoAllSticky) {
    if (count > 0 && entries == nullptr) return false;
    if (count > CMD_MAP_MAX_ENTRIES) count = CMD_MAP_MAX_ENTRIES;

    if (s_mapMutex) xSemaphoreTake(s_mapMutex, portMAX_DELAY);

    s_cfg.entryCount = 0;
    for (size_t i = 0; i < count; i++) {
        CmdEntry sanitized = entries[i];
        sanitizeEntry(sanitized);

        int existingIdx = findEntryIndexLocked(sanitized.cmdCode);
        if (existingIdx >= 0) {
            s_cfg.entries[existingIdx] = sanitized;
        } else if (s_cfg.entryCount < CMD_MAP_MAX_ENTRIES) {
            s_cfg.entries[s_cfg.entryCount++] = sanitized;
        }
    }
    bool promoted = enforceAtLeastOneStickyDiscLocked();
    s_dirty = true;

    if (s_mapMutex) xSemaphoreGive(s_mapMutex);
    if (outAutoAllSticky) *outAutoAllSticky = promoted;
    return true;
}

bool btnMap_upsert(const CmdEntry& entry) {
    CmdEntry sanitized = entry;
    sanitizeEntry(sanitized);

    bool ok = false;
    if (s_mapMutex) xSemaphoreTake(s_mapMutex, portMAX_DELAY);
    int idx = findEntryIndexLocked(sanitized.cmdCode);
    if (idx >= 0) {
        s_cfg.entries[idx] = sanitized;
        enforceAtLeastOneStickyDiscLocked();
        s_dirty = true;
        ok = true;
    } else if (s_cfg.entryCount < CMD_MAP_MAX_ENTRIES) {
        s_cfg.entries[s_cfg.entryCount++] = sanitized;
        enforceAtLeastOneStickyDiscLocked();
        s_dirty = true;
        ok = true;
    }
    if (s_mapMutex) xSemaphoreGive(s_mapMutex);
    return ok;
}

bool btnMap_remove(uint8_t cmdCode) {
    bool removed = false;
    if (s_mapMutex) xSemaphoreTake(s_mapMutex, portMAX_DELAY);
    int idx = findEntryIndexLocked(cmdCode);
    if (idx >= 0) {
        for (size_t i = (size_t)idx; i + 1 < s_cfg.entryCount; i++) {
            s_cfg.entries[i] = s_cfg.entries[i + 1];
        }
        s_cfg.entryCount--;
        memset(&s_cfg.entries[s_cfg.entryCount], 0, sizeof(CmdEntry));
        enforceAtLeastOneStickyDiscLocked();
        s_dirty = true;
        removed = true;
    }
    if (s_mapMutex) xSemaphoreGive(s_mapMutex);
    return removed;
}

void btnMap_resetDefaults() {
    if (s_mapMutex) xSemaphoreTake(s_mapMutex, portMAX_DELAY);
    KeepaliveConfig preservedKa = s_cfg.keepalive;
    char preservedBle[BLE_NAME_BUF_LEN];
    char preservedWifi[WIFI_SSID_BUF_LEN];
    memcpy(preservedBle,  s_cfg.bleName,  sizeof(preservedBle));
    memcpy(preservedWifi, s_cfg.wifiSsid, sizeof(preservedWifi));
    populateDefaultConfigLocked();
    s_cfg.keepalive = preservedKa;
    memcpy(s_cfg.bleName,  preservedBle,  sizeof(s_cfg.bleName));
    memcpy(s_cfg.wifiSsid, preservedWifi, sizeof(s_cfg.wifiSsid));
    s_dirty = true;
    if (s_mapMutex) xSemaphoreGive(s_mapMutex);
}

void btnMap_clearLearned() {
    if (s_mapMutex) xSemaphoreTake(s_mapMutex, portMAX_DELAY);
    size_t keepCount = 0;
    for (size_t i = 0; i < s_cfg.entryCount; i++) {
        RadioAction act = s_cfg.entries[i].radioAction;
        if (act == RadioAction::DISC_STICKY || act == RadioAction::DISC_MOMENTARY) {
            if (keepCount != i) {
                s_cfg.entries[keepCount] = s_cfg.entries[i];
            }
            keepCount++;
        }
    }
    if (keepCount < s_cfg.entryCount) {
        memset(&s_cfg.entries[keepCount], 0,
               (s_cfg.entryCount - keepCount) * sizeof(CmdEntry));
        s_cfg.entryCount = (uint8_t)keepCount;
    }
    enforceAtLeastOneStickyDiscLocked();
    s_dirty = true;
    if (s_mapMutex) xSemaphoreGive(s_mapMutex);
}

bool btnMap_hasAnyStickyDisc() {
    bool found = false;
    if (s_mapMutex) xSemaphoreTake(s_mapMutex, portMAX_DELAY);
    for (size_t i = 0; i < s_cfg.entryCount; i++) {
        if (s_cfg.entries[i].radioAction == RadioAction::DISC_STICKY) {
            found = true;
            break;
        }
    }
    if (s_mapMutex) xSemaphoreGive(s_mapMutex);
    return found;
}

bool btnMap_isDiscSticky(uint8_t disc) {
    bool found = false;
    if (s_mapMutex) xSemaphoreTake(s_mapMutex, portMAX_DELAY);
    for (size_t i = 0; i < s_cfg.entryCount; i++) {
        if (s_cfg.entries[i].radioAction == RadioAction::DISC_STICKY &&
            s_cfg.entries[i].actionParam == disc) {
            found = true;
            break;
        }
    }
    if (s_mapMutex) xSemaphoreGive(s_mapMutex);
    return found;
}

uint8_t btnMap_getDefaultStickyDisc() {
    uint8_t bestDisc = 0xFF;
    if (s_mapMutex) xSemaphoreTake(s_mapMutex, portMAX_DELAY);
    for (size_t i = 0; i < s_cfg.entryCount; i++) {
        if (s_cfg.entries[i].radioAction == RadioAction::DISC_STICKY) {
            uint8_t p = s_cfg.entries[i].actionParam;
            if (p >= 1 && p <= 6 && p < bestDisc) {
                bestDisc = p;
            }
        }
    }
    if (s_mapMutex) xSemaphoreGive(s_mapMutex);
    return (bestDisc <= 6) ? bestDisc : 1;
}

KeepaliveConfig btnMap_getKeepalive() {
    KeepaliveConfig cfg = {};
    if (s_mapMutex) xSemaphoreTake(s_mapMutex, portMAX_DELAY);
    cfg = s_cfg.keepalive;
    if (s_mapMutex) xSemaphoreGive(s_mapMutex);
    return cfg;
}

bool btnMap_setKeepalive(const KeepaliveConfig& cfg) {
    if (cfg.intervalMs < KEEPALIVE_MIN_MS || cfg.intervalMs > KEEPALIVE_MAX_MS) {
        return false;
    }
    if (!ble_hid_is_valid_code(cfg.hidCode, !cfg.enabled)) {
        return false;
    }

    if (s_mapMutex) xSemaphoreTake(s_mapMutex, portMAX_DELAY);
    s_cfg.keepalive = cfg;
    s_dirty = true;
    if (s_mapMutex) xSemaphoreGive(s_mapMutex);
    return true;
}

void btnMap_getDeviceNames(char* outBle, size_t bleLen, char* outWifi, size_t wifiLen) {
    if (s_mapMutex) xSemaphoreTake(s_mapMutex, portMAX_DELAY);
    if (outBle && bleLen > 0) {
        strncpy(outBle, s_cfg.bleName, bleLen - 1);
        outBle[bleLen - 1] = '\0';
    }
    if (outWifi && wifiLen > 0) {
        strncpy(outWifi, s_cfg.wifiSsid, wifiLen - 1);
        outWifi[wifiLen - 1] = '\0';
    }
    if (s_mapMutex) xSemaphoreGive(s_mapMutex);
}

bool btnMap_setDeviceNames(const char* bleName, const char* wifiSsid) {
    char cleanBle[BLE_NAME_BUF_LEN] = {};
    char cleanWifi[WIFI_SSID_BUF_LEN] = {};
    if (!sanitizeDeviceName(bleName, cleanBle, sizeof(cleanBle), nullptr)) return false;
    if (!sanitizeDeviceName(wifiSsid, cleanWifi, sizeof(cleanWifi), nullptr)) return false;

    if (s_mapMutex) xSemaphoreTake(s_mapMutex, portMAX_DELAY);
    memcpy(s_cfg.bleName,  cleanBle,  sizeof(s_cfg.bleName));
    memcpy(s_cfg.wifiSsid, cleanWifi, sizeof(s_cfg.wifiSsid));
    s_dirty = true;
    if (s_mapMutex) xSemaphoreGive(s_mapMutex);
    return true;
}

String btnMap_entriesJson() {
    CmdEntry snapshot[CMD_MAP_MAX_ENTRIES];
    size_t   count = 0;

    if (s_mapMutex) xSemaphoreTake(s_mapMutex, portMAX_DELAY);
    count = s_cfg.entryCount;
    if (count > 0) {
        memcpy(snapshot, s_cfg.entries, count * sizeof(CmdEntry));
    }
    if (s_mapMutex) xSemaphoreGive(s_mapMutex);

    String json = "[";
    char codeBuf[8];
    char hidBuf[8];
    for (size_t i = 0; i < count; i++) {
        if (i > 0) json += ",";
        snprintf(codeBuf, sizeof(codeBuf), "0x%02X", snapshot[i].cmdCode);
        snprintf(hidBuf,  sizeof(hidBuf),  "0x%04X", snapshot[i].hidCode);

        json += "{\"code\":\"";
        json += codeBuf;
        json += "\",\"name\":\"";
        appendJsonEscaped(json, snapshot[i].name);
        json += "\",\"hid\":\"";
        json += hidBuf;
        json += "\",\"act\":";
        json += String((unsigned)snapshot[i].radioAction);
        json += ",\"param\":";
        json += String((unsigned)snapshot[i].actionParam);
        json += ",\"xact\":";
        json += String((unsigned)snapshot[i].extraAction);
        json += "}";
    }
    json += "]";
    return json;
}
