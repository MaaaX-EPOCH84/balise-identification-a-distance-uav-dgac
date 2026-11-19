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

#ifndef BATTERY_GAUGE_H
#define BATTERY_GAUGE_H

// No Arduino dependency in this header: the gauge logic is also built on a PC to be tested
#include <stdint.h>
#include <stddef.h>

// ================================================================================================
// BATTERY GAUGE CONFIGURATION
// ================================================================================================

// The gauge reads the cell once a second and works on the median of the last minute: a single
// reading moves by a few mV, and a transmit peak sags it for a moment
#define GAUGE_SAMPLE_PERIOD_MS      1000
#define GAUGE_WINDOW                60

// Reference cycle, measured on 2 November 2026 (GPS tracking, radio transmitting): 6 h 30 min
// 56 s from full charge to the protection cut. 0 % is the 10 minute reserve before the cut, so
// full charge to 0 % lasts 6 h 20 min 56 s.
#define GAUGE_REFERENCE_FULL_S      22856UL

// The 0 % voltage is the low battery threshold, read on the same curve
#define GAUGE_EMPTY_MV              3282

// Charging is told from the voltage: above what a cell under load reaches, or rising by more
// than this over a minute. A charger plugged with the switch on is seen at once, then the cell
// stops rising and its percentage is shown again, too high: the charger holds it up.
#define GAUGE_CHARGING_MV           4220
#define GAUGE_CHARGING_RISE_MV      20

// A cycle is learnt only when it starts from a full cell, out of charge. The start is judged
// once the median of the first minute and the rise over the next one are known, two minutes
// after boot. A full cell reads 4138 to 4158 mV under load then: the threshold leaves it a
// margin, and a cell started a little lower is still brought back to a full charge.
#ifndef GAUGE_CYCLE_START_MV
#define GAUGE_CYCLE_START_MV        4100
#endif

// A cycle spent more than this share of its time without a fix is not learnt: without a fix
// the GPS searches, and the beacon draws more than on the reference curve
#define GAUGE_CYCLE_NOFIX_MAX_PCT   10

// A learnt cycle further than this from the current duration is rejected (cold, anomaly)
#define GAUGE_CYCLE_REJECT_PCT      15

// Learnt duration: rolling mean of the last cycles, the reference counting as the first
#define GAUGE_CYCLES_KEPT           3

// Below this share of the reference duration, the cell is to be replaced
#define GAUGE_HEALTH_REPLACE_PCT    80

// Remaining time without a fix, as a share of the remaining time with one. Measured on
// 15 November 2026: a full discharge with the GPS searching under a metal screen lasted
// 22 796 s from switch-on to the cut, against 23 456 s for the reference, 230 s of fix at the
// start taken out. At equal remaining time the two curves read the same voltage within 10 mV,
// so the voltage does not show the extra draw and the time has to be scaled.
#ifndef GAUGE_NOFIX_TIME_RATIO
#define GAUGE_NOFIX_TIME_RATIO      0.972f
#endif

// ================================================================================================
// BATTERY GAUGE CLASS
// ================================================================================================

/**
 * Charge percentage, remaining time and cell health, from the voltage under load.
 *
 * The shape of the curve is the reference discharge, frozen in a table. Its time scale is
 * learnt: each valid cycle (full start out of charge, no restart, under 10 % of the time
 * without a fix, closed at 0 %) gives the duration of a full charge, and the gauge keeps the
 * mean of the last three. A cycle lives in RAM from boot and is written to flash once, at 0 %:
 * a restart loses it, which is how an interrupted cycle is ignored.
 */
class BatteryGauge {
public:
    // What became of the cycle that started at boot
    enum class CycleState : uint8_t {
        PENDING,         // Start not judged yet
        TRACKING,        // Valid start, followed until 0 %
        LEARNT,          // Closed at 0 % and learnt
        IGNORED_START,   // Started below GAUGE_CYCLE_START_MV
        IGNORED_CHARGE,  // A charge was seen
        IGNORED_NOFIX,   // Too long without a fix
        REJECTED         // Closed, but too far from the learnt duration
    };

    BatteryGauge();

    /**
     * Load the learnt durations from flash. Without any, the reference duration is used.
     */
    void begin();

    /**
     * Feed the gauge. Call it on every loop iteration; it samples once a second.
     *
     * @param now_ms  Time since boot
     * @param cell_mv Cell voltage of the last reading, 0 when nothing was read
     * @param has_fix Does the GPS have a live fix?
     */
    void update(uint32_t now_ms, uint32_t cell_mv, bool has_fix);

    /**
     * Is there a minute of readings to work on?
     */
    bool isReady() const { return _count >= GAUGE_WINDOW; }

    /**
     * Is the cell seen charging? No percentage is meaningful then.
     */
    bool isCharging() const { return _charging; }

    /**
     * Median cell voltage over the last minute, in millivolts (0 before the first minute)
     */
    uint32_t getMedianMv() const { return _median_mv; }

    /**
     * Charge, from 100 % at full charge to 0 % at the 10 minute reserve
     */
    uint8_t getPercent() const;

    /**
     * Time left before the reserve, in seconds, at the learnt scale, corrected when the GPS has
     * no fix
     */
    uint32_t getRemainingS() const;

    /**
     * Learnt duration of a full charge to 0 %, in seconds
     */
    uint32_t getLearntFullS() const { return _learnt_full_s; }

    /**
     * Learnt duration over the reference one, in percent
     */
    uint8_t getHealthPercent() const;

    /**
     * Should the cell be replaced (health under GAUGE_HEALTH_REPLACE_PCT)?
     */
    bool needsReplacement() const { return getHealthPercent() < GAUGE_HEALTH_REPLACE_PCT; }

    /**
     * Number of durations in the mean, the reference included while it is still one of them
     */
    uint8_t getLearntCount() const { return _learnt_count; }

    CycleState getCycleState() const { return _cycle; }

    /**
     * Full charge duration given by the last closed cycle, learnt or rejected, in seconds
     * (0 when none closed since boot)
     */
    uint32_t getLastClosedFullS() const { return _last_closed_full_s; }

    /**
     * Short name of the cycle state, for the serial log and the status page
     */
    static const char* cycleStateName(CycleState state);

    /**
     * Minutes of the reference curve left before 0 % at this voltage, interpolated
     */
    static float referenceRemainingMin(uint32_t cell_mv);

    /**
     * Learnt durations, oldest first. Exposed for the tests.
     */
    void setLearnt(const uint32_t* durations_s, uint8_t count);

private:
    void sample(uint32_t now_ms, uint32_t cell_mv, bool has_fix);
    void judgeStart(uint32_t now_ms);
    void closeCycle(uint32_t now_ms);
    void computeMean();
    void load();
    void save() const;

    // Readings of the last minute, oldest overwritten first
    uint16_t _window[GAUGE_WINDOW];
    uint8_t _next;
    uint8_t _count;
    uint32_t _median_mv;

    // Medians a minute apart, to see the cell rise
    uint32_t _minute_ago_mv;
    uint32_t _minute_mark_ms;
    bool _charging;

    bool _has_fix;
    bool _started;
    uint32_t _last_sample_ms;

    // Cycle since boot
    CycleState _cycle;
    uint32_t _cycle_start_ms;
    uint32_t _cycle_start_mv;
    uint32_t _cycle_samples;
    uint32_t _cycle_nofix_samples;

    // Learnt durations of a full charge, oldest first
    uint32_t _learnt[GAUGE_CYCLES_KEPT];
    uint8_t _learnt_count;
    uint32_t _learnt_full_s;
    uint32_t _last_closed_full_s;
};

// Global instance
extern BatteryGauge batteryGauge;

#endif // BATTERY_GAUGE_H
