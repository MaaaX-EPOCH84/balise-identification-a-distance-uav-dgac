// ************************************************************************************************
// * BALISE D'IDENTIFICATION A DISTANCE POUR UAV (DGAC)                                           *
// ************************************************************************************************
// * Author:     Maxime MARCONATO (maxime@maaax.com, aka MaaaX^^, aka EPOCH84)
// * Repository: https://github.com/EPOCH84/Balise_Identification_A_Distance_UAV_DGAC
// * Based on:
// * - https://github.com/fanfanlatulipe26/BaliseDGAC_GPS_Logger
// * - https://github.com/dev-fred/GPS_Tracker_ESP8266
// * - https://github.com/khancyr/droneID_FR
// * - https://github.com/f5soh/balise_esp32
// * - https://www.tranquille-informatique.fr/modelisme/divers/balise-dgac-signalement-electronique-a-distance-drone-aeromodelisme.html
// ************************************************************************************************
// GPL V3:
// This program is free software: you can redistribute it and/or modify it under the terms of the
// GNU General Public License as published by the Free Software Foundation, either version 3 of the
// License, or (at your option) any later version.
// This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY;
// without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
// See the GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.

#include "event_log.h"

#include <stdio.h>
#include <string.h>

#ifdef ARDUINO
#include <Preferences.h>
#endif

// Global instance
EventLog eventLog;

// ================================================================================================
// FLASH STORAGE
// ================================================================================================

// One NVS key per slot, so that an event costs two small writes (its slot and the ring
// position) and never the rewrite of the whole ring. An empty slot has no key, or holds 0:
// a written entry never packs to 0, its type being at least BOOT.

#ifdef ARDUINO

static const char* NVS_NAMESPACE = "events";
static const char* NVS_KEY_HEAD = "head";
static const char* NVS_KEY_BOOT = "boot";

static void slotKey(uint8_t slot, char* key) {
    snprintf(key, 8, "e%u", static_cast<unsigned>(slot));
}

static void storageLoad(uint8_t* head, uint16_t* boot) {
    Preferences prefs;
    *head = 0;
    *boot = 0;
    if (prefs.begin(NVS_NAMESPACE, true)) {
        // isKey() first: a missing key is logged as an error by the core at high debug levels
        if (prefs.isKey(NVS_KEY_HEAD)) {
            *head = prefs.getUChar(NVS_KEY_HEAD, 0);
        }
        if (prefs.isKey(NVS_KEY_BOOT)) {
            *boot = prefs.getUShort(NVS_KEY_BOOT, 0);
        }
        prefs.end();
    }
}

static void storageSaveBoot(uint16_t boot) {
    Preferences prefs;
    if (prefs.begin(NVS_NAMESPACE, false)) {
        prefs.putUShort(NVS_KEY_BOOT, boot);
        prefs.end();
    }
}

static bool storageWrite(const uint64_t* values, const uint8_t* slots, uint8_t count, uint8_t head) {
    Preferences prefs;
    if (!prefs.begin(NVS_NAMESPACE, false)) {
        return false;
    }
    char key[8];
    for (uint8_t i = 0; i < count; i++) {
        slotKey(slots[i], key);
        prefs.putULong64(key, values[i]);
    }
    prefs.putUChar(NVS_KEY_HEAD, head);
    prefs.end();
    return true;
}

static uint64_t storageReadSlot(Preferences& prefs, uint8_t slot) {
    char key[8];
    slotKey(slot, key);
    return prefs.isKey(key) ? prefs.getULong64(key, 0) : 0;
}

#else

// On a PC the flash is a static array, which survives from one EventLog to the next as the
// NVS survives a reboot: the tests restart the log to check what was kept
uint64_t g_event_sim_slots[EVENT_LOG_SIZE];
uint8_t g_event_sim_head = 0;
uint16_t g_event_sim_boot = 0;
uint32_t g_event_sim_writes = 0;

static void storageLoad(uint8_t* head, uint16_t* boot) {
    *head = g_event_sim_head;
    *boot = g_event_sim_boot;
}

static void storageSaveBoot(uint16_t boot) {
    g_event_sim_boot = boot;
    g_event_sim_writes++;
}

static bool storageWrite(const uint64_t* values, const uint8_t* slots, uint8_t count, uint8_t head) {
    for (uint8_t i = 0; i < count; i++) {
        g_event_sim_slots[slots[i]] = values[i];
        g_event_sim_writes++;
    }
    g_event_sim_head = head;
    g_event_sim_writes++;
    return true;
}

#endif

// ================================================================================================
// CONSTRUCTOR AND INITIALIZATION
// ================================================================================================

EventLog::EventLog()
    : _channels(), _queue(), _queue_len(0), _head(0), _boot(0),
      _written(0), _transitions(0), _dropped(0) {
}

void EventLog::begin(uint16_t reset_reason, uint32_t now_ms) {
    storageLoad(&_head, &_boot);
    if (_head >= EVENT_LOG_SIZE) {
        _head = 0;
    }
    // Wraps after 65 535 boots: the order of the ring still comes from its position
    _boot = static_cast<uint16_t>(_boot + 1);
    storageSaveBoot(_boot);

    for (uint8_t i = 0; i < CH_COUNT; i++) {
        _channels[i] = ChannelState();
    }
    _queue_len = 0;
    queue(EventType::BOOT, reset_reason, now_ms);
}

// ================================================================================================
// OBSERVATION
// ================================================================================================

void EventLog::observe(Channel channel, bool state, uint16_t value, uint32_t now_ms) {
    if (channel >= CH_COUNT) {
        return;
    }
    ChannelState& c = _channels[channel];

    if (state != c.observed) {
        c.observed = state;
        _transitions++;
    }
    if (c.holdoff && (now_ms - c.last_write_ms) >= EVENT_HOLDOFF_MS) {
        c.holdoff = false;
    }
    if (c.observed == c.written || c.holdoff) {
        return;
    }

    static const EventType ON_TYPE[CH_COUNT] = {
        EventType::FIX_ACQUIRED, EventType::GPS_MUTE, EventType::WIFI_LOST, EventType::BATTERY_LOW
    };
    static const EventType OFF_TYPE[CH_COUNT] = {
        EventType::FIX_LOST, EventType::GPS_BACK, EventType::WIFI_BACK, EventType::BATTERY_OK
    };
    queue(state ? ON_TYPE[channel] : OFF_TYPE[channel], value, now_ms);
    c.written = state;
    c.holdoff = true;
    c.last_write_ms = now_ms;
}

void EventLog::record(EventType type, uint16_t value, uint32_t now_ms) {
    queue(type, value, now_ms);
}

void EventLog::queue(EventType type, uint16_t value, uint32_t now_ms) {
    if (_queue_len >= EVENT_QUEUE_SIZE) {
        _dropped++;
        return;
    }
    EventEntry& e = _queue[_queue_len++];
    e.uptime_s = now_ms / 1000;
    e.boot = _boot;
    e.type = type;
    e.value = value;
}

// ================================================================================================
// FLASH WRITE AND READ
// ================================================================================================

void EventLog::flush() {
    if (_queue_len == 0) {
        return;
    }
    uint64_t values[EVENT_QUEUE_SIZE];
    uint8_t slots[EVENT_QUEUE_SIZE];
    uint8_t head = _head;
    for (uint8_t i = 0; i < _queue_len; i++) {
        values[i] = pack(_queue[i]);
        slots[i] = head;
        head = static_cast<uint8_t>((head + 1) % EVENT_LOG_SIZE);
    }
    if (storageWrite(values, slots, _queue_len, head)) {
        _head = head;
        _written += _queue_len;
        _queue_len = 0;
    }
}

size_t EventLog::read(EventEntry* out, size_t max) const {
    size_t n = 0;
#ifdef ARDUINO
    Preferences prefs;
    if (!prefs.begin(NVS_NAMESPACE, true)) {
        return 0;
    }
#endif
    // From the next slot to write, which is the oldest once the ring is full; empty slots are
    // those never written yet
    for (uint8_t i = 0; i < EVENT_LOG_SIZE && n < max; i++) {
        const uint8_t slot = static_cast<uint8_t>((_head + i) % EVENT_LOG_SIZE);
#ifdef ARDUINO
        const uint64_t packed = storageReadSlot(prefs, slot);
#else
        const uint64_t packed = g_event_sim_slots[slot];
#endif
        if (packed != 0) {
            out[n++] = unpack(packed);
        }
    }
#ifdef ARDUINO
    prefs.end();
#endif
    return n;
}

// ================================================================================================
// ENCODING
// ================================================================================================

uint64_t EventLog::pack(const EventEntry& entry) {
    const uint64_t uptime = entry.uptime_s > 0xFFFFFF ? 0xFFFFFF : entry.uptime_s;
    return (uptime << 40) |
           (static_cast<uint64_t>(entry.boot) << 24) |
           (static_cast<uint64_t>(static_cast<uint8_t>(entry.type)) << 16) |
           static_cast<uint64_t>(entry.value);
}

EventEntry EventLog::unpack(uint64_t packed) {
    EventEntry e;
    e.uptime_s = static_cast<uint32_t>((packed >> 40) & 0xFFFFFF);
    e.boot = static_cast<uint16_t>(packed >> 24);
    e.type = static_cast<EventType>(static_cast<uint8_t>(packed >> 16));
    e.value = static_cast<uint16_t>(packed);
    return e;
}

const char* EventLog::typeName(EventType type) {
    switch (type) {
        case EventType::BOOT:         return "BOOT";
        case EventType::FIX_ACQUIRED: return "FIX_ACQUIRED";
        case EventType::FIX_LOST:     return "FIX_LOST";
        case EventType::GPS_MUTE:     return "GPS_MUTE";
        case EventType::GPS_BACK:     return "GPS_BACK";
        case EventType::WIFI_LOST:    return "WIFI_LOST";
        case EventType::WIFI_BACK:    return "WIFI_BACK";
        case EventType::BATTERY_LOW:  return "BATTERY_LOW";
        case EventType::BATTERY_OK:   return "BATTERY_OK";
        case EventType::PORTAL_OFF:   return "PORTAL_OFF";
        case EventType::RX_ON:        return "RX_ON";
        case EventType::RX_OFF:       return "RX_OFF";
        default:                      return "?";
    }
}

// Same order as esp_reset_reason_t in ESP-IDF 4.4 (esp_system.h)
const char* EventLog::resetReasonName(uint16_t reason) {
    static const char* const NAMES[] = {
        "UNKNOWN", "POWERON", "EXT", "SW", "PANIC", "INT_WDT", "TASK_WDT", "WDT",
        "DEEPSLEEP", "BROWNOUT", "SDIO"
    };
    return reason < sizeof(NAMES) / sizeof(NAMES[0]) ? NAMES[reason] : "?";
}

void EventLog::format(const EventEntry& entry, char* buffer, size_t size) {
    const unsigned long s = entry.uptime_s;
    char value[32];
    switch (entry.type) {
        case EventType::BOOT:
            snprintf(value, sizeof(value), "reset=%s chip=0x%02X",
                     resetReasonName(entry.value & 0xFF), static_cast<unsigned>(entry.value >> 8));
            break;
        case EventType::FIX_ACQUIRED:
        case EventType::FIX_LOST:
            snprintf(value, sizeof(value), "sats=%u", static_cast<unsigned>(entry.value));
            break;
        case EventType::WIFI_LOST:
        case EventType::WIFI_BACK:
            snprintf(value, sizeof(value), "err=0x%X", static_cast<unsigned>(entry.value));
            break;
        case EventType::BATTERY_LOW:
        case EventType::BATTERY_OK:
            snprintf(value, sizeof(value), "cell=%u mV", static_cast<unsigned>(entry.value));
            break;
        case EventType::PORTAL_OFF:
            snprintf(value, sizeof(value), "cause=%s",
                     entry.value == 1 ? "speed" : (entry.value == 2 ? "delay" : "?"));
            break;
        case EventType::RX_OFF: {
            static const char* const CAUSES[] = {"?", "button", "timeout", "speed", "height"};
            snprintf(value, sizeof(value), "cause=%s",
                     entry.value < sizeof(CAUSES) / sizeof(CAUSES[0]) ? CAUSES[entry.value] : "?");
            break;
        }
        default:
            value[0] = '\0';
            break;
    }
    snprintf(buffer, size, "boot %5u  %3lu:%02lu:%02lu  %-12s %s",
             static_cast<unsigned>(entry.boot), s / 3600, (s / 60) % 60, s % 60,
             typeName(entry.type), value);
}
