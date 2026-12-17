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

#ifndef RECEIVER_MODE_H
#define RECEIVER_MODE_H

// Receiver mode: the beacon stops emitting and lists the beacons around. Emission is mandatory
// in flight, so the mode is never stored, refused and left as soon as the beacon may be flying:
// above RX_MODE_SPEED_MPS, or further than RX_MODE_HEIGHT_M from the home altitude, up or down,
// on a live fix, and after RX_MODE_MAX_MS in any case (decisions of 9 November and 11 December
// 2026; height raised from 5 m on 13 December, the GPS altitude drifting by about 10 m at rest). No Arduino header: it is tested on a PC.

#include <stdint.h>

#define RX_MODE_MAX_MS          300000
#define RX_MODE_SPEED_MPS       2.0
#define RX_MODE_HEIGHT_M        10.0

/** What the GPS says of the motion. Speed and height only count on a live fix. */
struct RxMotion {
    bool live;            // Live fix
    double speed_mps;
    bool height_known;    // Live fix and home position set
    double height_m;      // Above the home position
};

class ReceiverMode {
public:
    // Stored in the event log as the RX_OFF value: never renumber
    enum class Exit : uint8_t {
        NONE    = 0,
        BUTTON  = 1,
        TIMEOUT = 2,
        SPEED   = 3,
        HEIGHT  = 4
    };

    enum class Refusal : uint8_t {
        NONE,
        SPEED,
        HEIGHT
    };

    /** Enter the mode, unless the motion says the beacon may be flying. Already active: NONE. */
    Refusal enter(uint32_t now_ms, const RxMotion& motion);

    /** Every loop iteration: leaves when a limit is reached. @return the cause, once */
    Exit update(uint32_t now_ms, const RxMotion& motion);

    /** The button. @return BUTTON when the mode was active, NONE otherwise */
    Exit leave();

    bool isActive() const { return _active; }

    /** @return seconds before the mode ends by itself, or -1 when not active */
    int32_t getRemainingS(uint32_t now_ms) const;

    static const char* exitName(Exit exit);
    static const char* refusalName(Refusal refusal);

private:
    static Exit limitReached(const RxMotion& motion);

    bool _active = false;
    uint32_t _start_ms = 0;
};

#endif // #ifndef RECEIVER_MODE_H
