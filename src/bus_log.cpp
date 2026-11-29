// ============================================================================
//  bus_log.cpp — Zero-Heap Ring Logger (Active Only During Open Web UI Lease)
// ============================================================================

#include "bus_log.h"
#include <stdarg.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"

static constexpr size_t   BUS_LOG_CAP       = 24;
static constexpr size_t   BUS_LOG_TEXT_LEN  = 72;
static constexpr size_t   BUS_LOG_BATCH_MAX = 16;
static constexpr uint32_t BUS_LOG_LEASE_MS  = 8000U;

struct BusLogEntry {
    uint32_t  seq;
    uint32_t  ms;
    BusLogCat cat;
    char      text[BUS_LOG_TEXT_LEN];
};

static portMUX_TYPE s_logMux = portMUX_INITIALIZER_UNLOCKED;
static BusLogEntry  s_ring[BUS_LOG_CAP] = {};
static size_t       s_head         = 0;
static size_t       s_count        = 0;
static uint32_t     s_nextSeq      = 1;
static bool         s_leaseArmed   = false;
static uint32_t     s_leaseUntilMs = 0;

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

void busLog_touchLease(bool enabled) {
    uint32_t nowMs = millis();
    portENTER_CRITICAL(&s_logMux);
    if (enabled) {
        s_leaseArmed   = true;
        s_leaseUntilMs = nowMs + BUS_LOG_LEASE_MS;
    } else {
        s_leaseArmed = false;
    }
    portEXIT_CRITICAL(&s_logMux);
}

bool busLog_isActive() {
    uint32_t nowMs = millis();
    bool active = false;
    portENTER_CRITICAL(&s_logMux);
    if (s_leaseArmed) {
        if ((int32_t)(s_leaseUntilMs - nowMs) > 0) {
            active = true;
        } else {
            s_leaseArmed = false;
        }
    }
    portEXIT_CRITICAL(&s_logMux);
    return active;
}

void busLog_clear() {
    portENTER_CRITICAL(&s_logMux);
    s_head  = 0;
    s_count = 0;
    portEXIT_CRITICAL(&s_logMux);
}

void busLog_push(BusLogCat cat, const char* fmt, ...) {
    if (!busLog_isActive()) return;

    char tmp[BUS_LOG_TEXT_LEN];
    va_list args;
    va_start(args, fmt);
    vsnprintf(tmp, sizeof(tmp), fmt, args);
    va_end(args);
    tmp[sizeof(tmp) - 1] = '\0';

    uint32_t nowMs = millis();
    portENTER_CRITICAL(&s_logMux);
    if (s_leaseArmed && (int32_t)(s_leaseUntilMs - nowMs) > 0) {
        BusLogEntry& slot = s_ring[s_head];
        slot.seq = s_nextSeq++;
        slot.ms  = nowMs;
        slot.cat = cat;
        strncpy(slot.text, tmp, sizeof(slot.text) - 1);
        slot.text[sizeof(slot.text) - 1] = '\0';

        s_head = (s_head + 1U) % BUS_LOG_CAP;
        if (s_count < BUS_LOG_CAP) {
            s_count++;
        }
    }
    portEXIT_CRITICAL(&s_logMux);
}

String busLog_jsonSince(uint32_t sinceSeq, uint32_t& outLatestSeq) {
    BusLogEntry snap[BUS_LOG_BATCH_MAX];
    size_t      matchedCount = 0;
    uint32_t    latestSeq    = sinceSeq;

    portENTER_CRITICAL(&s_logMux);
    if (s_nextSeq > 1) {
        latestSeq = s_nextSeq - 1U;
    }
    if (s_count > 0) {
        size_t startIdx = (s_head + BUS_LOG_CAP - s_count) % BUS_LOG_CAP;
        for (size_t i = 0; i < s_count; i++) {
            const BusLogEntry& e = s_ring[(startIdx + i) % BUS_LOG_CAP];
            if (e.seq > sinceSeq) {
                if (matchedCount < BUS_LOG_BATCH_MAX) {
                    snap[matchedCount++] = e;
                } else {
                    // Keep newest items if more than BUS_LOG_BATCH_MAX unseen
                    memmove(&snap[0], &snap[1], (BUS_LOG_BATCH_MAX - 1) * sizeof(BusLogEntry));
                    snap[BUS_LOG_BATCH_MAX - 1] = e;
                }
            }
        }
    }
    portEXIT_CRITICAL(&s_logMux);

    outLatestSeq = latestSeq;

    String json = "[";
    for (size_t i = 0; i < matchedCount; i++) {
        if (i > 0) json += ",";
        json += "[";
        json += String((unsigned long)snap[i].seq);
        json += ",";
        json += String((unsigned long)snap[i].ms);
        json += ",";
        json += String((unsigned)snap[i].cat);
        json += ",\"";
        appendJsonEscaped(json, snap[i].text);
        json += "\"]";
    }
    json += "]";
    return json;
}
