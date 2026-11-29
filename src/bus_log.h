#pragma once

#include <Arduino.h>

// ============================================================================
//  bus_log.h — Page-Gated Ring Logger for Live VW CDC & BLE HID Console
//
//  Captures radio bus frames and BLE HID events ONLY while an active Web UI
//  session holds a live-feed lease (~8 s, refreshed on /api/state polls).
//  Zero packets are recorded during normal driving when the page is closed.
// ============================================================================

enum class BusLogCat : uint8_t {
    SYS     = 0,
    CDC_RX  = 1,
    BLE_HID = 2,
};

void   busLog_touchLease(bool enabled);
bool   busLog_isActive();
void   busLog_clear();
void   busLog_push(BusLogCat cat, const char* fmt, ...) __attribute__((format(printf, 2, 3)));
String busLog_jsonSince(uint32_t sinceSeq, uint32_t& outLatestSeq);
