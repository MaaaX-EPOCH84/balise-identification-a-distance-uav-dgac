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

#include "dns_reply.h"
#include <string.h>

// ================================================================================================
// CONSTANTS (RFC 1035)
// ================================================================================================

static const uint16_t DNS_TYPE_A       = 1;
static const uint16_t DNS_TYPE_ANY     = 255;
static const uint16_t DNS_CLASS_IN     = 1;
static const uint16_t DNS_CLASS_ANY    = 255;
static const size_t   DNS_NAME_MAX     = 255;   // Whole encoded name, final zero included
static const uint8_t  DNS_LABEL_MAX    = 63;
static const size_t   DNS_ANSWER_LEN   = 16;    // Pointer, type, class, TTL, length, address

// Header flag bits, first and second byte
static const uint8_t FLAG_QR     = 0x80;
static const uint8_t FLAG_OPCODE = 0x78;
static const uint8_t FLAG_AA     = 0x04;
static const uint8_t FLAG_TC     = 0x02;
static const uint8_t FLAG_RD     = 0x01;
static const uint8_t FLAG_RA     = 0x80;

static uint16_t readU16(const uint8_t* p) {
    return static_cast<uint16_t>((p[0] << 8) | p[1]);
}

static void writeU16(uint8_t* p, uint16_t value) {
    p[0] = static_cast<uint8_t>(value >> 8);
    p[1] = static_cast<uint8_t>(value);
}

// ================================================================================================
// DNS REPLY
// ================================================================================================

DnsReplyKind buildDnsReply(const uint8_t* query, size_t query_len, const uint8_t ip[4],
                           uint8_t* reply, size_t reply_size, size_t* reply_len) {
    *reply_len = 0;
    if (query == nullptr || query_len < DNS_HEADER_LEN || query_len > DNS_MAX_MESSAGE) {
        return DnsReplyKind::DROPPED;
    }

    // Standard query, one question, nothing else but an optional additional record (EDNS)
    const uint8_t flags = query[2];
    if ((flags & FLAG_QR) != 0 || (flags & FLAG_OPCODE) != 0 || (flags & FLAG_TC) != 0) {
        return DnsReplyKind::DROPPED;
    }
    if (readU16(query + 4) != 1 || readU16(query + 6) != 0 || readU16(query + 8) != 0 ||
        readU16(query + 10) > 1) {
        return DnsReplyKind::DROPPED;
    }

    // Question name: uncompressed labels, each inside the datagram, the whole at most 255 bytes
    size_t pos = DNS_HEADER_LEN;
    for (;;) {
        if (pos >= query_len) {
            return DnsReplyKind::DROPPED;
        }
        const uint8_t label = query[pos];
        if (label == 0) {
            pos++;
            break;
        }
        if (label > DNS_LABEL_MAX) {  // Compression pointer or reserved bits
            return DnsReplyKind::DROPPED;
        }
        pos += 1 + label;
        if (pos - DNS_HEADER_LEN >= DNS_NAME_MAX) {  // Room left for the final zero
            return DnsReplyKind::DROPPED;
        }
    }
    if (query_len - pos < 4) {
        return DnsReplyKind::DROPPED;
    }
    const uint16_t qtype = readU16(query + pos);
    const uint16_t qclass = readU16(query + pos + 2);
    const size_t question_end = pos + 4;

    const bool answer = (qtype == DNS_TYPE_A || qtype == DNS_TYPE_ANY) &&
                        (qclass == DNS_CLASS_IN || qclass == DNS_CLASS_ANY);
    const size_t length = question_end + (answer ? DNS_ANSWER_LEN : 0);
    if (reply == nullptr || reply_size < length) {
        return DnsReplyKind::DROPPED;
    }

    // Header: same id, response, authoritative, recursion desired echoed, no error
    memcpy(reply, query, question_end);
    reply[2] = static_cast<uint8_t>(FLAG_QR | FLAG_AA | (flags & FLAG_RD));
    reply[3] = FLAG_RA;
    writeU16(reply + 6, answer ? 1 : 0);
    writeU16(reply + 8, 0);
    writeU16(reply + 10, 0);

    if (answer) {
        uint8_t* a = reply + question_end;
        a[0] = 0xC0;                       // Name: pointer to the question's
        a[1] = DNS_HEADER_LEN;
        writeU16(a + 2, DNS_TYPE_A);
        writeU16(a + 4, DNS_CLASS_IN);
        a[6] = static_cast<uint8_t>(DNS_ANSWER_TTL_S >> 24);
        a[7] = static_cast<uint8_t>(DNS_ANSWER_TTL_S >> 16);
        a[8] = static_cast<uint8_t>(DNS_ANSWER_TTL_S >> 8);
        a[9] = static_cast<uint8_t>(DNS_ANSWER_TTL_S);
        writeU16(a + 10, 4);
        memcpy(a + 12, ip, 4);
    }

    *reply_len = length;
    return answer ? DnsReplyKind::ADDRESS : DnsReplyKind::NO_ADDRESS;
}
