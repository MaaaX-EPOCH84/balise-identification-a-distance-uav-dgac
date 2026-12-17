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
// ================================================================================================

#include "settings_form.h"

#include <string.h>

namespace SettingsForm {

namespace {

const char* orEmpty(const char* text) {
    return text ? text : "";
}

bool isPrintableAscii(const char* text) {
    for (const char* c = text; *c; c++) {
        if (*c < 0x20 || *c > 0x7E) {
            return false;
        }
    }
    return true;
}

Result fail(Field field, Error error) {
    return Result{field, error};
}

// Bounded copy: the caller has checked the length
void copyText(char* dest, size_t size, const char* src) {
    strncpy(dest, src, size - 1);
    dest[size - 1] = '\0';
}

void formatIpv4(uint32_t value, char* out) {
    // Up to "255.255.255.255": 15 characters
    char* p = out;
    for (int shift = 24; shift >= 0; shift -= 8) {
        unsigned octet = (value >> shift) & 0xFF;
        if (octet >= 100) {
            *p++ = static_cast<char>('0' + octet / 100);
        }
        if (octet >= 10) {
            *p++ = static_cast<char>('0' + (octet / 10) % 10);
        }
        *p++ = static_cast<char>('0' + octet % 10);
        if (shift) {
            *p++ = '.';
        }
    }
    *p = '\0';
}

Result checkPassword(const Input& input, const Values& current, Values& next) {
    if (current.password[0] && !passwordMatches(current.password, orEmpty(input.password))) {
        return fail(Field::PASSWORD, Error::WRONG_PASSWORD);
    }
    const char* fresh = orEmpty(input.new_password);
    if (input.clear_password) {
        next.password[0] = '\0';
        return fail(Field::NONE, Error::NONE);
    }
    if (!fresh[0]) {
        return fail(Field::NONE, Error::NONE);   // Unchanged
    }
    const size_t length = strlen(fresh);
    if (length < SETTINGS_PASSWORD_MIN) {
        return fail(Field::NEW_PASSWORD, Error::TOO_SHORT);
    }
    if (length > SETTINGS_PASSWORD_MAX) {
        return fail(Field::NEW_PASSWORD, Error::TOO_LONG);
    }
    if (!isPrintableAscii(fresh)) {
        return fail(Field::NEW_PASSWORD, Error::BAD_CHAR);
    }
    if (strcmp(fresh, orEmpty(input.new_password2)) != 0) {
        return fail(Field::NEW_PASSWORD, Error::MISMATCH);
    }
    copyText(next.password, sizeof(next.password), fresh);
    return fail(Field::NONE, Error::NONE);
}

Result checkSsid(const char* ssid, const char* default_ssid, Values& next) {
    if (!ssid[0]) {
        ssid = default_ssid;
    }
    if (strlen(ssid) > SETTINGS_SSID_SIZE - 1) {
        return fail(Field::SSID, Error::TOO_LONG);
    }
    if (!isPrintableAscii(ssid)) {
        return fail(Field::SSID, Error::BAD_CHAR);
    }
    copyText(next.ssid, sizeof(next.ssid), ssid);
    return fail(Field::NONE, Error::NONE);
}

// The serial number: digits and capital letters. The decree forbids spaces and says that case
// cannot tell two identifiers apart, so lower case is taken as upper case. A shorter serial is
// padded with leading zeros, as the decree prescribes.
Result checkSerial(const char* serial, const char* default_serial, Values& next) {
    if (!serial[0]) {
        serial = default_serial;
    }
    const size_t length = strlen(serial);
    if (length > SETTINGS_SERIAL_LENGTH) {
        return fail(Field::SERIAL_NUMBER, Error::TOO_LONG);
    }
    const size_t pad = SETTINGS_SERIAL_LENGTH - length;
    memset(next.serial, '0', pad);
    for (size_t i = 0; i < length; i++) {
        char c = serial[i];
        if (c >= 'a' && c <= 'z') {
            c = static_cast<char>(c - 'a' + 'A');
        }
        if (!((c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z'))) {
            return fail(Field::SERIAL_NUMBER, Error::BAD_CHAR);
        }
        next.serial[pad + i] = c;
    }
    next.serial[SETTINGS_SERIAL_LENGTH] = '\0';
    return fail(Field::NONE, Error::NONE);
}

Result checkAddress(const char* ip_text, const char* mask_text, Values& next) {
    uint32_t ip = 0;
    uint32_t mask = 0;
    if (!parseIpv4(ip_text, ip)) {
        return fail(Field::IP, Error::BAD_ADDRESS);
    }
    // Not this network, not loopback, not multicast or reserved
    const uint32_t first = ip >> 24;
    if (first == 0 || first == 127 || first >= 224) {
        return fail(Field::IP, Error::BAD_ADDRESS);
    }
    if (!parseIpv4(mask_text, mask)) {
        return fail(Field::MASK, Error::BAD_MASK);
    }
    const int prefix = maskPrefix(mask);
    if (prefix < SETTINGS_PREFIX_MIN || prefix > SETTINGS_PREFIX_MAX) {
        return fail(Field::MASK, Error::BAD_MASK);
    }
    const uint32_t host = ip & ~mask;
    if (host == 0 || host == ~mask) {
        return fail(Field::IP, Error::NOT_A_HOST);
    }
    // Written back in the canonical form
    formatIpv4(ip, next.ip);
    formatIpv4(mask, next.mask);
    return fail(Field::NONE, Error::NONE);
}

// Whole minutes, digits only: no sign, no space, no decimal point
Result checkCutoff(const Input& input, Values& next) {
    const char* text = orEmpty(input.cut_delay);
    unsigned minutes = 0;
    for (const char* p = text; *p; p++) {
        if (*p < '0' || *p > '9') {
            return fail(Field::CUT_DELAY, Error::BAD_CHAR);
        }
        minutes = minutes * 10 + static_cast<unsigned>(*p - '0');
        if (minutes > SETTINGS_CUT_DELAY_MAX) {
            return fail(Field::CUT_DELAY, Error::OUT_OF_RANGE);
        }
    }
    next.cut_speed = input.cut_speed;
    next.cut_delay = static_cast<uint8_t>(minutes);
    return fail(Field::NONE, Error::NONE);
}

}  // namespace

Result apply(const Input& input, const Values& current, const char* default_ssid,
             const char* default_serial, Values& out) {
    Values next = current;

    Result result = checkPassword(input, current, next);
    if (!result.ok()) {
        return result;
    }
    result = checkSsid(orEmpty(input.ssid), orEmpty(default_ssid), next);
    if (!result.ok()) {
        return result;
    }
    result = checkSerial(orEmpty(input.serial), orEmpty(default_serial), next);
    if (!result.ok()) {
        return result;
    }
    // A password set in this same form does not count: it must be in force already
    if (!current.password[0] && strcmp(next.serial, current.serial) != 0) {
        return fail(Field::SERIAL_NUMBER, Error::NEEDS_PASSWORD);
    }
    result = checkAddress(orEmpty(input.ip), orEmpty(input.mask), next);
    if (!result.ok()) {
        return result;
    }
    result = checkCutoff(input, next);
    if (!result.ok()) {
        return result;
    }
    out = next;
    return result;
}

bool passwordMatches(const char* expected, const char* given) {
    // Both buffers are read up to the longest, so the time does not tell the length either
    const size_t expected_length = strlen(expected);
    const size_t given_length = strlen(given);
    const size_t length = expected_length > given_length ? expected_length : given_length;
    unsigned char diff = static_cast<unsigned char>(expected_length != given_length);
    for (size_t i = 0; i < length; i++) {
        const unsigned char a = i < expected_length ? static_cast<unsigned char>(expected[i]) : 0;
        const unsigned char b = i < given_length ? static_cast<unsigned char>(given[i]) : 0;
        diff |= static_cast<unsigned char>(a ^ b);
    }
    return diff == 0;
}

bool parseIpv4(const char* text, uint32_t& value) {
    if (!text) {
        return false;
    }
    uint32_t result = 0;
    const char* p = text;
    for (int part = 0; part < 4; part++) {
        if (part > 0) {
            if (*p != '.') {
                return false;
            }
            p++;
        }
        if (*p < '0' || *p > '9') {
            return false;
        }
        // No leading zero: "010" reads as octal in some parsers
        if (*p == '0' && p[1] >= '0' && p[1] <= '9') {
            return false;
        }
        unsigned octet = 0;
        int digits = 0;
        while (*p >= '0' && *p <= '9') {
            if (++digits > 3) {
                return false;
            }
            octet = octet * 10 + static_cast<unsigned>(*p - '0');
            p++;
        }
        if (octet > 255) {
            return false;
        }
        result = (result << 8) | octet;
    }
    if (*p != '\0') {
        return false;
    }
    value = result;
    return true;
}

int maskPrefix(uint32_t mask) {
    // Contiguous ones from the top: the inverse plus one is a power of two
    const uint32_t inverse = ~mask;
    if ((inverse & (inverse + 1)) != 0) {
        return -1;
    }
    int prefix = 0;
    for (uint32_t bit = 0x80000000u; bit && (mask & bit); bit >>= 1) {
        prefix++;
    }
    return prefix;
}

const char* fieldName(Field field) {
    switch (field) {
        case Field::NONE: return "";
        case Field::PASSWORD: return "password";
        case Field::NEW_PASSWORD: return "new_password";
        case Field::SSID: return "ssid";
        case Field::SERIAL_NUMBER: return "serial";
        case Field::IP: return "ip";
        case Field::MASK: return "mask";
        case Field::CUT_DELAY: return "cut_delay";
    }
    return "";
}

const char* errorName(Error error) {
    switch (error) {
        case Error::NONE: return "";
        case Error::WRONG_PASSWORD: return "wrong_password";
        case Error::MISMATCH: return "mismatch";
        case Error::TOO_SHORT: return "too_short";
        case Error::TOO_LONG: return "too_long";
        case Error::BAD_CHAR: return "bad_char";
        case Error::BAD_ADDRESS: return "bad_address";
        case Error::BAD_MASK: return "bad_mask";
        case Error::NOT_A_HOST: return "not_a_host";
        case Error::NEEDS_PASSWORD: return "needs_password";
        case Error::OUT_OF_RANGE: return "out_of_range";
    }
    return "";
}

}  // namespace SettingsForm
