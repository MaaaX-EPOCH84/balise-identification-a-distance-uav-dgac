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

#include "drone_id_decoder.h"

#include <string.h>

namespace DroneIdDecoder {

namespace {

// Beacon frame: 24 bytes of header, then timestamp 8, interval 2, capabilities 2
const size_t BEACON_FIXED_LENGTH = 36;
const uint8_t BEACON_FRAME_CONTROL = 0x80;
const size_t SOURCE_OFFSET = 10;

const uint8_t OUI[3] = {0x6A, 0x5C, 0x35};
const uint8_t OUI_TYPE = 0x01;

enum Type : uint8_t {
    PROTOCOL_VERSION = 1,
    ID_FR = 2,
    LATITUDE = 4,
    LONGITUDE = 5,
    ALTITUDE = 6,
    HEIGHT = 7,
    HOME_LATITUDE = 8,
    HOME_LONGITUDE = 9,
    GROUND_SPEED = 10,
    HEADING = 11,
};

uint32_t readUnsigned(const uint8_t* v, uint8_t n) {
    uint32_t u = 0;
    for (uint8_t k = 0; k < n; k++) {
        u = (u << 8) | v[k];
    }
    return u;
}

// Big endian, two's complement
int32_t readSigned(const uint8_t* v, uint8_t n) {
    uint32_t u = readUnsigned(v, n);
    if (n > 0 && n < 4 && (u & (1UL << (8 * n - 1)))) {
        u |= ~0UL << (8 * n);
    }
    return static_cast<int32_t>(u);
}

}  // namespace

bool findElement(const uint8_t* frame, size_t length, const uint8_t** payload,
                 uint8_t* payload_length, const uint8_t** source) {
    if (!frame || length < BEACON_FIXED_LENGTH || frame[0] != BEACON_FRAME_CONTROL) {
        return false;
    }
    size_t i = BEACON_FIXED_LENGTH;
    while (i + 2 <= length) {
        const uint8_t tag = frame[i];
        const uint8_t element_length = frame[i + 1];
        if (i + 2 + element_length > length) {
            return false;
        }
        const uint8_t* body = frame + i + 2;
        if (tag == DRONE_ID_ELEMENT_TAG && element_length >= 4 &&
            memcmp(body, OUI, sizeof(OUI)) == 0 && body[3] == OUI_TYPE) {
            *payload = body + 4;
            *payload_length = static_cast<uint8_t>(element_length - 4);
            if (source) {
                *source = frame + SOURCE_OFFSET;
            }
            return true;
        }
        i += 2 + element_length;
    }
    return false;
}

bool decode(const uint8_t* payload, uint8_t length, DroneIdReading& out) {
    memset(&out, 0, sizeof(out));
    if (!payload) {
        return false;
    }
    bool has_latitude = false;
    bool has_longitude = false;
    bool has_home_latitude = false;
    bool has_home_longitude = false;
    bool any = false;

    size_t i = 0;
    while (i + 2 <= length) {
        const uint8_t type = payload[i];
        const uint8_t n = payload[i + 1];
        const uint8_t* v = payload + i + 2;
        if (i + 2 + n > length) {
            return false;
        }
        switch (type) {
            case ID_FR:
                if (n >= 1 && n <= sizeof(out.id) - 1) {
                    memcpy(out.id, v, n);
                    out.id[n] = '\0';
                    out.has_id = true;
                    any = true;
                }
                break;
            case LATITUDE:
                if (n == 4) { out.latitude = readSigned(v, n); has_latitude = true; }
                break;
            case LONGITUDE:
                if (n == 4) { out.longitude = readSigned(v, n); has_longitude = true; }
                break;
            case ALTITUDE:
                if (n == 2) { out.altitude = static_cast<int16_t>(readSigned(v, n)); out.has_altitude = true; any = true; }
                break;
            case HEIGHT:
                if (n == 2) { out.height = static_cast<int16_t>(readSigned(v, n)); out.has_height = true; any = true; }
                break;
            case HOME_LATITUDE:
                if (n == 4) { out.home_latitude = readSigned(v, n); has_home_latitude = true; }
                break;
            case HOME_LONGITUDE:
                if (n == 4) { out.home_longitude = readSigned(v, n); has_home_longitude = true; }
                break;
            case GROUND_SPEED:
                if (n == 1) { out.ground_speed = v[0]; out.has_speed = true; any = true; }
                break;
            case HEADING:
                if (n == 2) { out.heading = static_cast<uint16_t>(readUnsigned(v, n)); out.has_heading = true; any = true; }
                break;
            default:
                break;   // Protocol version, ANSI identifier, reserved and unknown types
        }
        i += 2 + n;
    }
    out.has_position = has_latitude && has_longitude;
    out.has_home = has_home_latitude && has_home_longitude;
    return any || out.has_position || out.has_home;
}

}  // namespace DroneIdDecoder
