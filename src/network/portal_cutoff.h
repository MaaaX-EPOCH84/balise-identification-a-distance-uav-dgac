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

#ifndef PORTAL_CUTOFF_H
#define PORTAL_CUTOFF_H

// When to cut the portal. No Arduino header: it is tested on a PC.
//
// Two settings, independent, both off by default: above PORTAL_CUT_SPEED_MPS held
// PORTAL_CUT_SPEED_HOLD_MS, or a delay counted from the home position; the first reached cuts.
// The cut lasts until the next boot (decisions of 11 December 2026). Emission is not concerned:
// what is cut is the access to the pages.

#include <stdint.h>

#define PORTAL_CUT_SPEED_MPS        2.0
#define PORTAL_CUT_SPEED_HOLD_MS    3000   // One GPS speed jump must not cut
#define PORTAL_CUT_DELAY_MAX_MIN    60

class PortalCutoff {
public:
    enum class Cause : uint8_t {
        NONE  = 0,
        SPEED = 1,
        DELAY = 2
    };

    /**
     * @param on_speed  Cut above PORTAL_CUT_SPEED_MPS
     * @param delay_min Cut this many minutes after the home position, 0 for never; a value
     *                  above PORTAL_CUT_DELAY_MAX_MIN, from a corrupted setting, reads as 0
     */
    void configure(bool on_speed, uint8_t delay_min);

    /** The home position was set: the delay starts. Only the first call counts. */
    void setHome(uint32_t now_ms);

    /**
     * Call every loop iteration until it cuts.
     *
     * @param now_ms     Current millis()
     * @param live       true when the speed comes from a live fix
     * @param speed_mps  Ground speed
     * @return The cause, once, when the cut happens; NONE otherwise
     */
    Cause update(uint32_t now_ms, bool live, double speed_mps);

    bool isArmed() const { return _on_speed || _delay_min > 0; }
    bool isCut() const { return _cause != Cause::NONE; }
    Cause getCause() const { return _cause; }
    bool cutsOnSpeed() const { return _on_speed; }
    uint8_t getDelayMin() const { return _delay_min; }

    /** @return seconds before the delay cuts, or -1 when no delay runs (none set, no home yet, cut) */
    int32_t getRemainingS(uint32_t now_ms) const;

    static const char* causeName(Cause cause);

private:
    bool _on_speed = false;
    uint8_t _delay_min = 0;
    bool _home_set = false;
    uint32_t _home_ms = 0;
    bool _fast = false;
    uint32_t _fast_since_ms = 0;
    Cause _cause = Cause::NONE;
};

#endif // #ifndef PORTAL_CUTOFF_H
