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

#ifndef DRONE_ID_DECODER_H
#define DRONE_ID_DECODER_H

// Decoding of the DGAC frames other beacons send, for the receiver mode. No Arduino header: it
// is tested on a PC. Written from the order's annex, like the bench receiver, and not from
// DroneIdFr: a fault in our encoder must not be mirrored here. Everything read comes from the
// air: every length is checked against the buffer before use.

#include <stddef.h>
#include <stdint.h>

// Vendor specific element of the order: OUI 6A:5C:35, type 1
#define DRONE_ID_ELEMENT_TAG        0xDD
#define DRONE_ID_PAYLOAD_MAX        251   // Element body without OUI and type

/** What a frame carried. A field is valid only when its has_ flag is set. */
struct DroneIdReading {
    char id[31];                 // FR identifier, as received, NUL terminated
    bool has_id;
    int32_t latitude;            // Degrees * 1e5
    int32_t longitude;
    bool has_position;           // Both latitude and longitude received
    int16_t altitude;            // Meters above mean sea level
    bool has_altitude;
    int16_t height;              // Meters above the home position
    bool has_height;
    int32_t home_latitude;       // Degrees * 1e5
    int32_t home_longitude;
    bool has_home;
    uint8_t ground_speed;        // Meters per second
    bool has_speed;
    uint16_t heading;            // Degrees
    bool has_heading;
};

namespace DroneIdDecoder {

/**
 * Find the DGAC element in an 802.11 beacon frame.
 *
 * @param frame     Management frame from its frame control, without FCS
 * @param length    Its length
 * @param payload   Set to the element body after OUI and type
 * @param payload_length  Set to its length
 * @param source    Set to the transmitter address, 6 bytes, may be null
 * @return true when the frame is a beacon carrying the element
 */
bool findElement(const uint8_t* frame, size_t length, const uint8_t** payload,
                 uint8_t* payload_length, const uint8_t** source);

/**
 * Decode the TLV body of the element. Unknown and reserved types are skipped; a field whose
 * length does not match the annex is ignored.
 *
 * @return false when nothing usable was found, or the TLV chain is truncated
 */
bool decode(const uint8_t* payload, uint8_t length, DroneIdReading& out);

}  // namespace DroneIdDecoder

#endif // #ifndef DRONE_ID_DECODER_H
