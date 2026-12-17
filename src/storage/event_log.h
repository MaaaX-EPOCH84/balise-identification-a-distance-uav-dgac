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

#ifndef EVENT_LOG_H
#define EVENT_LOG_H

// No Arduino dependency in this header: the log logic is also built on a PC to be tested
#include <stdint.h>
#include <stddef.h>

// ================================================================================================
// EVENT LOG CONFIGURATION
// ================================================================================================

// Ring of the last events, kept in NVS across power cuts. Only the recent cause matters, so
// the ring is short and the oldest entry is overwritten.
#define EVENT_LOG_SIZE              64

// A state that flips back and forth (a fix at the edge of reception) is written at most once
// per holdoff for each channel: the first change at once, then the state reached at the end of
// the holdoff if it differs from the last one written. The flips in between are not written.
#define EVENT_HOLDOFF_MS            10000

// Entries waiting for their write, which the caller times away from a frame
#define EVENT_QUEUE_SIZE            8

// ================================================================================================
// EVENT TYPES
// ================================================================================================

// Stored in flash: never renumber, only append
enum class EventType : uint8_t {
    NONE          = 0,   // Empty slot
    BOOT          = 1,   // value: esp_reset_reason() in the low byte, the chip's own reset
                         // reason in the high byte (a USB reset reads UNKNOWN in the first)
    FIX_ACQUIRED  = 2,   // value: satellites
    FIX_LOST      = 3,   // value: satellites
    GPS_MUTE      = 4,   // no NMEA sentence for GPS_SILENCE_MS
    GPS_BACK      = 5,
    WIFI_LOST     = 6,   // value: last radio error code
    WIFI_BACK     = 7,   // value: last radio error code
    BATTERY_LOW   = 8,   // value: cell mV
    BATTERY_OK    = 9,   // value: cell mV
    PORTAL_OFF    = 10,  // value: cause, 1 above the speed, 2 after the delay
    RX_ON         = 11,  // Receiver mode: emission stops
    RX_OFF        = 12   // value: cause, 1 button, 2 after 5 min, 3 speed, 4 height
};

/**
 * One entry, 8 bytes in flash: uptime in seconds on 24 bits (194 days), boot number on
 * 16 bits, type on 8 bits, value on 16 bits.
 */
struct EventEntry {
    uint32_t uptime_s;
    uint16_t boot;
    EventType type;
    uint16_t value;
};

// ================================================================================================
// EVENT LOG
// ================================================================================================

class EventLog {
public:
    // The states watched, each written as a pair of events
    enum Channel : uint8_t {
        CH_FIX = 0,
        CH_GPS_MUTE,
        CH_WIFI_LOST,
        CH_BATTERY_LOW,
        CH_COUNT
    };

    EventLog();

    /**
     * Load the ring position, count this boot and queue its BOOT entry. Call once, early.
     *
     * @param reset_reason esp_reset_reason() in the low byte, esp_rom_get_reset_reason(0) in
     *                     the high byte
     * @param now_ms Current millis()
     */
    void begin(uint16_t reset_reason, uint32_t now_ms);

    /**
     * Give the current state of a channel, every loop iteration. Every channel starts in its
     * normal state (false): no event is written until it leaves it.
     *
     * @param channel Channel observed
     * @param state true when the channel is in its abnormal state (fix: true when acquired)
     * @param value Value stored with the event if one is written
     * @param now_ms Current millis()
     */
    void observe(Channel channel, bool state, uint16_t value, uint32_t now_ms);

    /**
     * Queue a one-off event, which no channel watches: it happens once per boot at most.
     *
     * @param type Event written
     * @param value Value stored with it
     * @param now_ms Current millis()
     */
    void record(EventType type, uint16_t value, uint32_t now_ms);

    /** @return true when entries wait to be written */
    bool hasPending() const { return _queue_len > 0; }

    /**
     * Write the waiting entries to flash. A write can stall the processor for a few tens of
     * milliseconds: the caller times it right after a frame went out.
     */
    void flush();

    /**
     * Read the stored entries, oldest first, from flash.
     *
     * @param out Destination, EVENT_LOG_SIZE entries at most
     * @param max Size of out
     * @return Number of entries read
     */
    size_t read(EventEntry* out, size_t max) const;

    /** Format one entry on a line, without line end */
    static void format(const EventEntry& entry, char* buffer, size_t size);

    static uint64_t pack(const EventEntry& entry);
    static EventEntry unpack(uint64_t packed);
    static const char* typeName(EventType type);
    static const char* resetReasonName(uint16_t reason);

    uint16_t getBoot() const { return _boot; }
    uint32_t getWrittenCount() const { return _written; }
    uint32_t getTransitionCount() const { return _transitions; }
    uint32_t getDroppedCount() const { return _dropped; }

private:
    struct ChannelState {
        bool observed;          // Last state given by observe()
        bool written;           // Last state written
        bool holdoff;           // A write happened less than EVENT_HOLDOFF_MS ago
        uint32_t last_write_ms;
    };

    void queue(EventType type, uint16_t value, uint32_t now_ms);

    ChannelState _channels[CH_COUNT];
    EventEntry _queue[EVENT_QUEUE_SIZE];
    uint8_t _queue_len;
    uint8_t _head;              // Next slot to write, which holds the oldest entry once full
    uint16_t _boot;
    uint32_t _written;
    uint32_t _transitions;
    uint32_t _dropped;
};

// Global instance
extern EventLog eventLog;

#endif // EVENT_LOG_H
