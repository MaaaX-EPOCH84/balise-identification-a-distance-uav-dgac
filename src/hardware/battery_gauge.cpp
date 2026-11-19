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

#include "battery_gauge.h"

#include <algorithm>
#include <string.h>

#ifdef ARDUINO
#include <Preferences.h>
#endif

// Global instance
BatteryGauge batteryGauge;

// ================================================================================================
// REFERENCE CURVE
// ================================================================================================

// Cell voltage under load every 10 minutes of the reference discharge (2 November 2026, median
// over 60 s), entry i being i * 10 minutes before 0 %. Entry 0 is the 0 % threshold. The last
// one is a full cell under load: the curve read 4204 mV there, taken in the first minute, before
// a restart after which the cell never read above 4158 mV; a full cell reads 4140 to 4155 mV on
// both measured discharges.
static const uint16_t REFERENCE_CURVE_MV[] = {
    3282, 3428, 3474, 3500, 3526, 3557, 3590, 3616, 3650, 3684,
    3709, 3738, 3756, 3775, 3790, 3800, 3816, 3820, 3826, 3834,
    3840, 3844, 3863, 3878, 3895, 3916, 3937, 3956, 3964, 3976,
    3982, 3987, 3998, 4002, 4016, 4044, 4074, 4114, 4150
};
static const size_t REFERENCE_CURVE_POINTS = sizeof(REFERENCE_CURVE_MV) / sizeof(REFERENCE_CURVE_MV[0]);
static const float REFERENCE_CURVE_STEP_MIN = 10.0f;

#ifdef ARDUINO
// Flash storage of the learnt durations
static const char* NVS_NAMESPACE = "gauge";
static const char* NVS_KEY_COUNT = "n";
static const char* NVS_KEY_DURATIONS = "dur";
#endif

float BatteryGauge::referenceRemainingMin(uint32_t cell_mv) {
    if (cell_mv <= REFERENCE_CURVE_MV[0]) {
        return 0.0f;
    }
    const size_t last = REFERENCE_CURVE_POINTS - 1;
    if (cell_mv >= REFERENCE_CURVE_MV[last]) {
        return last * REFERENCE_CURVE_STEP_MIN;
    }
    size_t i = 1;
    while (REFERENCE_CURVE_MV[i] < cell_mv) {
        i++;
    }
    const float low = REFERENCE_CURVE_MV[i - 1];
    const float high = REFERENCE_CURVE_MV[i];
    return ((i - 1) + (cell_mv - low) / (high - low)) * REFERENCE_CURVE_STEP_MIN;
}

// ================================================================================================
// CONSTRUCTOR AND INITIALIZATION
// ================================================================================================

BatteryGauge::BatteryGauge()
    : _next(0), _count(0), _median_mv(0),
      _minute_ago_mv(0), _minute_mark_ms(0), _charging(false),
      _has_fix(false), _started(false), _last_sample_ms(0),
      _cycle(CycleState::PENDING), _cycle_start_ms(0), _cycle_start_mv(0),
      _cycle_samples(0), _cycle_nofix_samples(0),
      _learnt_count(0), _learnt_full_s(GAUGE_REFERENCE_FULL_S), _last_closed_full_s(0) {
    memset(_window, 0, sizeof(_window));
    memset(_learnt, 0, sizeof(_learnt));
    _learnt[0] = GAUGE_REFERENCE_FULL_S;
    _learnt_count = 1;
}

void BatteryGauge::begin() {
    load();
}

void BatteryGauge::setLearnt(const uint32_t* durations_s, uint8_t count) {
    if (count == 0 || count > GAUGE_CYCLES_KEPT) {
        _learnt[0] = GAUGE_REFERENCE_FULL_S;
        _learnt_count = 1;
    } else {
        memcpy(_learnt, durations_s, count * sizeof(uint32_t));
        _learnt_count = count;
    }
    computeMean();
}

void BatteryGauge::computeMean() {
    uint64_t sum = 0;
    for (uint8_t i = 0; i < _learnt_count; i++) {
        sum += _learnt[i];
    }
    _learnt_full_s = static_cast<uint32_t>((sum + _learnt_count / 2) / _learnt_count);
}

// ================================================================================================
// SAMPLING
// ================================================================================================

void BatteryGauge::update(uint32_t now_ms, uint32_t cell_mv, bool has_fix) {
    _has_fix = has_fix;
    if (_started && now_ms - _last_sample_ms < GAUGE_SAMPLE_PERIOD_MS) {
        return;
    }
    _started = true;
    _last_sample_ms = now_ms;

    // A zero reading means the divider is not reading anything, not an empty cell
    if (cell_mv == 0) {
        return;
    }
    sample(now_ms, cell_mv, has_fix);
}

void BatteryGauge::sample(uint32_t now_ms, uint32_t cell_mv, bool has_fix) {
    _window[_next] = static_cast<uint16_t>(std::min<uint32_t>(cell_mv, UINT16_MAX));
    _next = (_next + 1) % GAUGE_WINDOW;
    if (_count < GAUGE_WINDOW) {
        _count++;
    }
    if (!isReady()) {
        return;
    }

    uint16_t sorted[GAUGE_WINDOW];
    memcpy(sorted, _window, sizeof(sorted));
    std::nth_element(sorted, sorted + GAUGE_WINDOW / 2, sorted + GAUGE_WINDOW);
    _median_mv = sorted[GAUGE_WINDOW / 2];

    // Rise over a minute: compared once a minute, from the first full window on
    bool rise_known = false;
    bool rising = false;
    if (_minute_ago_mv == 0) {
        _minute_ago_mv = _median_mv;
        _minute_mark_ms = now_ms;
    } else if (now_ms - _minute_mark_ms >= 60000UL) {
        rise_known = true;
        rising = _median_mv > _minute_ago_mv + GAUGE_CHARGING_RISE_MV;
        _minute_ago_mv = _median_mv;
        _minute_mark_ms = now_ms;
    }
    if (rise_known) {
        _charging = rising || _median_mv > GAUGE_CHARGING_MV;
    } else if (_median_mv > GAUGE_CHARGING_MV) {
        _charging = true;
    }

    switch (_cycle) {
    case CycleState::PENDING:
        // The first rise is known two minutes after boot: a full window, then a minute more
        if (rise_known) {
            judgeStart(now_ms);
        }
        break;
    case CycleState::TRACKING:
        _cycle_samples++;
        if (!has_fix) {
            _cycle_nofix_samples++;
        }
        if (_charging) {
            _cycle = CycleState::IGNORED_CHARGE;
        } else if (_median_mv <= GAUGE_EMPTY_MV) {
            closeCycle(now_ms);
        }
        break;
    default:
        break;
    }
}

// ================================================================================================
// LEARNING
// ================================================================================================

void BatteryGauge::judgeStart(uint32_t now_ms) {
    if (_charging) {
        _cycle = CycleState::IGNORED_CHARGE;
    } else if (_median_mv < GAUGE_CYCLE_START_MV) {
        _cycle = CycleState::IGNORED_START;
    } else {
        _cycle = CycleState::TRACKING;
        _cycle_start_ms = now_ms;
        _cycle_start_mv = _median_mv;
        _cycle_samples = 0;
        _cycle_nofix_samples = 0;
    }
}

void BatteryGauge::closeCycle(uint32_t now_ms) {
    if (_cycle_nofix_samples * 100 > _cycle_samples * GAUGE_CYCLE_NOFIX_MAX_PCT) {
        _cycle = CycleState::IGNORED_NOFIX;
        return;
    }

    // A cycle seldom starts exactly at the top of the curve: its duration is brought back to a
    // full charge by the share of the reference curve it covered
    const float covered_s = referenceRemainingMin(_cycle_start_mv) * 60.0f;
    if (covered_s <= 0.0f) {
        _cycle = CycleState::IGNORED_START;
        return;
    }
    const float elapsed_s = (now_ms - _cycle_start_ms) / 1000.0f;
    const uint32_t full_s = static_cast<uint32_t>(
        elapsed_s * GAUGE_REFERENCE_FULL_S / covered_s + 0.5f);
    _last_closed_full_s = full_s;

    const uint32_t gap = full_s > _learnt_full_s ? full_s - _learnt_full_s : _learnt_full_s - full_s;
    if (static_cast<uint64_t>(gap) * 100 > static_cast<uint64_t>(_learnt_full_s) * GAUGE_CYCLE_REJECT_PCT) {
        _cycle = CycleState::REJECTED;
        return;
    }

    if (_learnt_count < GAUGE_CYCLES_KEPT) {
        _learnt[_learnt_count++] = full_s;
    } else {
        memmove(_learnt, _learnt + 1, (GAUGE_CYCLES_KEPT - 1) * sizeof(uint32_t));
        _learnt[GAUGE_CYCLES_KEPT - 1] = full_s;
    }
    computeMean();
    save();
    _cycle = CycleState::LEARNT;
}

// ================================================================================================
// READINGS
// ================================================================================================

uint8_t BatteryGauge::getPercent() const {
    if (!isReady()) {
        return 0;
    }
    const float percent = referenceRemainingMin(_median_mv) * 60.0f * 100.0f / GAUGE_REFERENCE_FULL_S;
    return static_cast<uint8_t>(std::min(100.0f, percent + 0.5f));
}

uint32_t BatteryGauge::getRemainingS() const {
    if (!isReady()) {
        return 0;
    }
    float remaining_s = referenceRemainingMin(_median_mv) * 60.0f *
                        _learnt_full_s / GAUGE_REFERENCE_FULL_S;
    if (!_has_fix) {
        remaining_s *= GAUGE_NOFIX_TIME_RATIO;
    }
    return static_cast<uint32_t>(remaining_s + 0.5f);
}

uint8_t BatteryGauge::getHealthPercent() const {
    const uint32_t health = (_learnt_full_s * 100UL + GAUGE_REFERENCE_FULL_S / 2) / GAUGE_REFERENCE_FULL_S;
    return static_cast<uint8_t>(std::min<uint32_t>(health, 255));
}

const char* BatteryGauge::cycleStateName(CycleState state) {
    switch (state) {
    case CycleState::PENDING:        return "pending";
    case CycleState::TRACKING:       return "tracking";
    case CycleState::LEARNT:         return "learnt";
    case CycleState::IGNORED_START:  return "ignored-start";
    case CycleState::IGNORED_CHARGE: return "ignored-charge";
    case CycleState::IGNORED_NOFIX:  return "ignored-nofix";
    case CycleState::REJECTED:       return "rejected";
    }
    return "?";
}

// ================================================================================================
// FLASH STORAGE
// ================================================================================================

void BatteryGauge::load() {
#ifdef ARDUINO
    Preferences prefs;
    if (!prefs.begin(NVS_NAMESPACE, true)) {
        computeMean();   // Nothing stored yet: the reference alone
        return;
    }
    const uint8_t count = prefs.getUChar(NVS_KEY_COUNT, 0);
    uint32_t durations[GAUGE_CYCLES_KEPT] = {};
    const bool read = count > 0 && count <= GAUGE_CYCLES_KEPT &&
                      prefs.getBytes(NVS_KEY_DURATIONS, durations, count * sizeof(uint32_t)) ==
                          count * sizeof(uint32_t);
    prefs.end();
    setLearnt(durations, read ? count : 0);
#else
    computeMean();
#endif
}

void BatteryGauge::save() const {
#ifdef ARDUINO
    // Once per learnt cycle: the only flash write of the gauge
    Preferences prefs;
    if (prefs.begin(NVS_NAMESPACE, false)) {
        prefs.putBytes(NVS_KEY_DURATIONS, _learnt, _learnt_count * sizeof(uint32_t));
        prefs.putUChar(NVS_KEY_COUNT, _learnt_count);
        prefs.end();
    }
#endif
}
