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

#ifndef SETTINGS_FORM_H
#define SETTINGS_FORM_H

// Validation of the configuration form. No Arduino header: it is tested on a PC.
//
// The form is checked as a whole: one bad field and nothing is changed. The setting password
// protects every change; while it is empty, the configuration is free, except the identifier:
// the decree (article 1, II) allows no change of the mandatory fields by a third party, so the
// serial can only change once a password is in force (decision of 30 November 2026).

#include <stddef.h>
#include <stdint.h>

// Field sizes, terminator included, as stored in the EEPROM settings
#define SETTINGS_SSID_SIZE        33
#define SETTINGS_SERIAL_LENGTH    24
#define SETTINGS_PASSWORD_SIZE    11
#define SETTINGS_IP_SIZE          16

#define SETTINGS_PASSWORD_MIN     8
#define SETTINGS_PASSWORD_MAX     (SETTINGS_PASSWORD_SIZE - 1)

// Subnet masks accepted for the AP: the DHCP server needs room for the phones
#define SETTINGS_PREFIX_MIN       8
#define SETTINGS_PREFIX_MAX       24

// Portal cutoff delay, in minutes after the home position; 0 = never
#define SETTINGS_CUT_DELAY_MAX    60

namespace SettingsForm {

/** The settings the form changes, as text */
struct Values {
    char ssid[SETTINGS_SSID_SIZE];
    char serial[SETTINGS_SERIAL_LENGTH + 1];   // Last 24 characters of the identifier
    char ip[SETTINGS_IP_SIZE];                 // AP address, also its gateway
    char mask[SETTINGS_IP_SIZE];
    char password[SETTINGS_PASSWORD_SIZE];     // Setting password, empty when not set
    bool cut_speed;                            // Cut the portal above 2 m/s
    uint8_t cut_delay;                         // Minutes after the home position, 0 = never
};

/** What was submitted. A null pointer reads as an empty field. */
struct Input {
    const char* password;        // Current setting password
    const char* new_password;    // Empty: unchanged
    const char* new_password2;   // Must repeat new_password
    bool clear_password;
    const char* ssid;            // Empty: default SSID
    const char* serial;          // Empty: default serial; shorter: padded with leading zeros
    const char* ip;
    const char* mask;
    bool cut_speed;
    const char* cut_delay;       // Empty: 0, never
};

enum class Field : uint8_t {
    NONE,
    PASSWORD,
    NEW_PASSWORD,
    SSID,
    SERIAL_NUMBER,   // Not SERIAL: Arduino.h defines it as a macro
    IP,
    MASK,
    CUT_DELAY,
};

enum class Error : uint8_t {
    NONE,
    WRONG_PASSWORD,
    MISMATCH,      // The two new passwords differ
    TOO_SHORT,
    TOO_LONG,
    BAD_CHAR,
    BAD_ADDRESS,
    BAD_MASK,
    NOT_A_HOST,    // Network or broadcast address of its subnet
    NEEDS_PASSWORD,  // The serial changes while no setting password is in force
    OUT_OF_RANGE,
};

struct Result {
    Field field;
    Error error;
    bool ok() const { return error == Error::NONE; }
};

/**
 * Check the form and build the new values. current and defaults are left untouched; out is
 * written only when the result is ok.
 *
 * @param input     What was submitted
 * @param current   The settings in force
 * @param default_ssid    SSID taken for an empty field
 * @param default_serial  Serial taken for an empty field, 24 characters
 * @param out       New values
 */
Result apply(const Input& input, const Values& current, const char* default_ssid,
             const char* default_serial, Values& out);

/** @return true when the password matches, in a time that does not depend on where they differ */
bool passwordMatches(const char* expected, const char* given);

/** Strict dotted quad: four decimal numbers 0-255, no leading zero, nothing around */
bool parseIpv4(const char* text, uint32_t& value);

/** @return the prefix length of a contiguous mask, or -1 */
int maskPrefix(uint32_t mask);

/** Names sent in the JSON answer, translated by the page. Plain ASCII, no escaping needed. */
const char* fieldName(Field field);
const char* errorName(Error error);

}  // namespace SettingsForm

#endif // #ifndef SETTINGS_FORM_H
