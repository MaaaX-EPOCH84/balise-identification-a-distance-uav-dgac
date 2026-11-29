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
// See the GNU General License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.
// ================================================================================================

#ifndef DNS_SERVER_H
#define DNS_SERVER_H

#include <Arduino.h>
#include <WiFiUdp.h>
#include "../core/biadud_platform.h"
#include "dns_reply.h"

// ================================================================================================
// DNS SERVER CLASS
// Captive portal: every name resolves to the beacon, so a phone's connectivity probe reaches
// its web server. The core's DNSServer is not used: its decoder bounds nothing, and the access
// point is open to anyone in range (see dns_reply.h for what is checked).
// ================================================================================================

// Datagrams handled per call, so a burst at association drains without holding the task
#define DNS_MAX_PER_CALL        4

class DnsServerManager
{
public:
    /**
     * Start answering on the DNS port
     *
     * @param ip Address every name resolves to: the access point's own
     * @return true if the port could be opened
     */
    bool start(const IPAddress& ip, uint16_t port = DNS_SERVER_PORT);

    /**
     * Stop answering and close the port
     */
    void stop();

    /**
     * Answer the pending queries. Call it from a single task.
     */
    void handleRequests();

    bool isRunning() const { return _running; }

    // Counters, written by the serving task only and read anywhere
    uint32_t getAnsweredCount() const { return _answered; }    // Type A, with the address
    uint32_t getEmptyCount() const { return _empty; }          // Other types, no record
    uint32_t getDroppedCount() const { return _dropped; }      // Malformed or not a query

private:
    WiFiUDP _udp;
    bool _running = false;
    uint8_t _ip[4] = {0, 0, 0, 0};
    uint8_t _query[DNS_MAX_MESSAGE];
    uint8_t _reply[DNS_MAX_MESSAGE];

    volatile uint32_t _answered = 0;
    volatile uint32_t _empty = 0;
    volatile uint32_t _dropped = 0;
};

// Global instance
extern DnsServerManager dnsServer;

#endif // #ifndef DNS_SERVER_H
