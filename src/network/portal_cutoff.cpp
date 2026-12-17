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

#include "portal_cutoff.h"

void PortalCutoff::configure(bool on_speed, uint8_t delay_min) {
    _on_speed = on_speed;
    _delay_min = delay_min <= PORTAL_CUT_DELAY_MAX_MIN ? delay_min : 0;
}

void PortalCutoff::setHome(uint32_t now_ms) {
    if (!_home_set) {
        _home_set = true;
        _home_ms = now_ms;
    }
}

PortalCutoff::Cause PortalCutoff::update(uint32_t now_ms, bool live, double speed_mps) {
    if (_cause != Cause::NONE) {
        return Cause::NONE;
    }

    if (_on_speed && live && speed_mps > PORTAL_CUT_SPEED_MPS) {
        if (!_fast) {
            _fast = true;
            _fast_since_ms = now_ms;
        }
        if (now_ms - _fast_since_ms >= PORTAL_CUT_SPEED_HOLD_MS) {
            _cause = Cause::SPEED;
            return _cause;
        }
    } else {
        _fast = false;
    }

    if (_delay_min > 0 && _home_set &&
        now_ms - _home_ms >= static_cast<uint32_t>(_delay_min) * 60000UL) {
        _cause = Cause::DELAY;
        return _cause;
    }
    return Cause::NONE;
}

int32_t PortalCutoff::getRemainingS(uint32_t now_ms) const {
    if (_delay_min == 0 || !_home_set || _cause != Cause::NONE) {
        return -1;
    }
    const uint32_t elapsed_ms = now_ms - _home_ms;
    const uint32_t delay_ms = static_cast<uint32_t>(_delay_min) * 60000UL;
    if (elapsed_ms >= delay_ms) {
        return 0;
    }
    // Rounded up: the page never shows 0 while the portal still answers
    return static_cast<int32_t>((delay_ms - elapsed_ms + 999) / 1000);
}

const char* PortalCutoff::causeName(Cause cause) {
    switch (cause) {
        case Cause::NONE:  return "none";
        case Cause::SPEED: return "speed";
        case Cause::DELAY: return "delay";
    }
    return "?";
}
