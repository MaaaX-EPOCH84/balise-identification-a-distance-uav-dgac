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

#ifndef NEIGHBOUR_LIST_H
#define NEIGHBOUR_LIST_H

// The beacons heard in receiver mode, one entry per transmitter address. No Arduino header: it
// is tested on a PC.

#include <stddef.h>
#include <stdint.h>
#include "drone_id_decoder.h"

#define NEIGHBOUR_MAX           16
#define NEIGHBOUR_EXPIRE_MS     60000   // Dropped when not heard for this long

struct Neighbour {
    uint8_t mac[6];
    int8_t rssi;              // Last frame
    uint32_t last_ms;         // millis() of the last frame
    uint32_t frames;
    DroneIdReading reading;   // Last frame
};

class NeighbourList {
public:
    void clear() { _count = 0; }

    /**
     * Record a frame. A new transmitter takes a free entry, or the one heard longest ago when
     * the list is full.
     */
    void update(const uint8_t mac[6], int8_t rssi, const DroneIdReading& reading, uint32_t now_ms);

    /** Drop the entries not heard for NEIGHBOUR_EXPIRE_MS */
    void expire(uint32_t now_ms);

    size_t count() const { return _count; }
    const Neighbour& at(size_t index) const { return _entries[index]; }

private:
    Neighbour _entries[NEIGHBOUR_MAX];
    size_t _count = 0;
};

#endif // #ifndef NEIGHBOUR_LIST_H
