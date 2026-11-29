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

#include "dns_server.h"

// Global instance
DnsServerManager dnsServer;

// ================================================================================================
// START / STOP
// ================================================================================================

bool DnsServerManager::start(const IPAddress& ip, uint16_t port) {
    stop();
    for (int i = 0; i < 4; i++) {
        _ip[i] = ip[i];
    }
    _running = _udp.begin(port) == 1;
    return _running;
}

void DnsServerManager::stop() {
    if (_running) {
        _udp.stop();
        _running = false;
    }
}

// ================================================================================================
// REQUEST HANDLING
// ================================================================================================

void DnsServerManager::handleRequests() {
    if (!_running) {
        return;
    }
    for (int n = 0; n < DNS_MAX_PER_CALL; n++) {
        const int size = _udp.parsePacket();
        if (size <= 0) {
            return;
        }
        // An oversized datagram is not read: the next parsePacket() discards what is left
        if (size > DNS_MAX_MESSAGE) {
            _dropped = _dropped + 1;
            continue;
        }
        const int read = _udp.read(_query, size);
        size_t reply_len = 0;
        const DnsReplyKind kind = read == size
            ? buildDnsReply(_query, static_cast<size_t>(read), _ip, _reply, sizeof(_reply), &reply_len)
            : DnsReplyKind::DROPPED;
        if (kind == DnsReplyKind::DROPPED) {
            _dropped = _dropped + 1;
            continue;
        }
        _udp.beginPacket(_udp.remoteIP(), _udp.remotePort());
        _udp.write(_reply, reply_len);
        _udp.endPacket();
        if (kind == DnsReplyKind::ADDRESS) {
            _answered = _answered + 1;
        } else {
            _empty = _empty + 1;
        }
    }
}
