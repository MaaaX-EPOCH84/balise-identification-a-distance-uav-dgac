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

#ifndef DNS_REPLY_H
#define DNS_REPLY_H

// No Arduino dependency in this header: the reply logic is also built on a PC to be tested
#include <stdint.h>
#include <stddef.h>

// ================================================================================================
// DNS REPLY CONFIGURATION
// ================================================================================================

// A DNS message over UDP is at most 512 bytes without EDNS. A query this server can answer
// carries one name of at most 255 bytes, so anything longer is dropped unread.
#define DNS_MAX_MESSAGE         512
#define DNS_HEADER_LEN          12

// Answers are kept short-lived: a phone that leaves the beacon must not keep its names pointing
// at it for long.
#define DNS_ANSWER_TTL_S        60

// ================================================================================================
// DNS REPLY
// ================================================================================================

enum class DnsReplyKind : uint8_t {
    DROPPED,     // Not a well-formed standard query: nothing is sent
    ADDRESS,     // Type A (or ANY) in class IN: answered with the beacon's address
    NO_ADDRESS   // Any other type, AAAA included: answered with no record, so nobody waits
};

/**
 * Build the reply to a DNS query, every name pointing at the beacon.
 *
 * The query is never trusted: its header, its single question and each label are checked
 * against the received length before being read, and the name may not exceed 255 bytes.
 * Compressed names, several questions, answer or authority records, and responses are
 * dropped. An additional record (an EDNS option) is accepted and ignored: the reply carries
 * none, which a resolver reads as "no EDNS here".
 *
 * @param query      Received datagram
 * @param query_len  Its length in bytes
 * @param ip         Address to answer with, in network order (first byte = first octet)
 * @param reply      Buffer for the reply
 * @param reply_size Its size; DNS_MAX_MESSAGE is always enough
 * @param reply_len  Length of the reply written, 0 when dropped
 * @return What was done with the query
 */
DnsReplyKind buildDnsReply(const uint8_t* query, size_t query_len, const uint8_t ip[4],
                           uint8_t* reply, size_t reply_size, size_t* reply_len);

#endif // #ifndef DNS_REPLY_H
