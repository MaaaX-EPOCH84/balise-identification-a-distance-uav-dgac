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

#ifndef DGAC_LISTENER_H
#define DGAC_LISTENER_H

// Promiscuous capture of the DGAC frames around, for the receiver mode. The radio calls back in
// the WiFi task: there, only the DGAC element is copied into a queue; the loop decodes it. The
// AP keeps running, on the same channel.

#include <Arduino.h>
#include "../beacon/drone_id_decoder.h"

#define DGAC_LISTENER_QUEUE     8

struct DgacCapture {
    uint8_t mac[6];
    int8_t rssi;
    uint8_t length;
    uint8_t payload[DRONE_ID_PAYLOAD_MAX];
};

class DgacListener {
public:
    /** Create the queue. @return false when it could not be allocated */
    bool begin();

    /** Start the capture. @return 0, or the ESP-IDF error */
    int start();

    /** Stop the capture and empty the queue. @return 0, or the ESP-IDF error */
    int stop();

    /** Next captured element, without waiting. @return false when none is waiting */
    bool receive(DgacCapture& capture);

    bool isRunning() const { return _running; }
    uint32_t getCapturedCount() const { return _captured; }
    uint32_t getDroppedCount() const { return _dropped; }

private:
    static void onPacket(void* buffer, wifi_promiscuous_pkt_type_t type);

    bool _running = false;
    static volatile uint32_t _captured;
    static volatile uint32_t _dropped;
};

extern DgacListener dgacListener;

#endif // #ifndef DGAC_LISTENER_H
