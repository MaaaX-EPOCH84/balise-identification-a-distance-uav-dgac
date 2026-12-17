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

#include "neighbour_list.h"

#include <string.h>

void NeighbourList::update(const uint8_t mac[6], int8_t rssi, const DroneIdReading& reading,
                           uint32_t now_ms) {
    size_t index = _count;
    for (size_t i = 0; i < _count; i++) {
        if (memcmp(_entries[i].mac, mac, 6) == 0) {
            index = i;
            break;
        }
    }
    if (index == _count) {
        if (_count < NEIGHBOUR_MAX) {
            _count++;
        } else {
            index = 0;
            for (size_t i = 1; i < _count; i++) {
                if (now_ms - _entries[i].last_ms > now_ms - _entries[index].last_ms) {
                    index = i;
                }
            }
        }
        memcpy(_entries[index].mac, mac, 6);
        _entries[index].frames = 0;
    }
    Neighbour& n = _entries[index];
    n.rssi = rssi;
    n.last_ms = now_ms;
    n.frames++;
    n.reading = reading;
}

void NeighbourList::expire(uint32_t now_ms) {
    size_t kept = 0;
    for (size_t i = 0; i < _count; i++) {
        if (now_ms - _entries[i].last_ms < NEIGHBOUR_EXPIRE_MS) {
            if (kept != i) {
                _entries[kept] = _entries[i];
            }
            kept++;
        }
    }
    _count = kept;
}
