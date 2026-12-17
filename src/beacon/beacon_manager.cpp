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

#include "beacon_manager.h"

// Global beacon manager instance
BeaconManager beaconManager;

// ================================================================================================
// CONSTRUCTOR / DESTRUCTOR
// ================================================================================================

BeaconManager::BeaconManager() : _drone_id_fr() {
    _initialized = false;
    _home_set = false;
    _heading_tracking = false;
    _frame_count = 0;
    _last_send_ms = 0;
    _home_altitude = 0.0;
    _position_known = false;
    _position_frozen = false;
    _last_gps_data.reset();
    _last_live_gps_data.reset();
    _last_send_position.latitude = 0.0;
    _last_send_position.longitude = 0.0;
}

BeaconManager::~BeaconManager() {
    // Nothing to clean up
}

// ================================================================================================
// INITIALIZATION
// ================================================================================================

void BeaconManager::initialize(const char* drone_id, const char* ssid, uint8_t channel) {
    if (drone_id != nullptr) {
        setDroneId(drone_id);
    } else {
        // Use default drone ID
        setDroneId(UAV_ID_DEFAULT_TEMPLATE);
    }

    if (ssid != nullptr && *ssid) {
        strncpy(_ssid, ssid, sizeof(_ssid) - 1);
        _ssid[sizeof(_ssid) - 1] = '\0';
    } else {
        strncpy(_ssid, WIFI_SSID_PREFIX, sizeof(_ssid) - 1);
        _ssid[sizeof(_ssid) - 1] = '\0';
    }

    _channel = channel;

    _initialized = true;
}

// ================================================================================================
// SETTERS
// ================================================================================================

void BeaconManager::setDroneId(const char* drone_id) {
    _drone_id_fr.setDroneId(drone_id);
}

void BeaconManager::setHomePosition(double lat, double lon, double alt) {
    // Set home position in DroneIdFr
    _drone_id_fr.setHomePosition(lat, lon, static_cast<int16_t>(alt));
    
    // Store for internal tracking
    _home_set = true;
    _home_altitude = alt;
    _last_send_position.latitude = lat;
    _last_send_position.longitude = lon;
}

// ================================================================================================
// UPDATE GPS DATA
// ================================================================================================

void BeaconManager::updateGpsData(const GpsData& gps_data) {
    // Store last GPS data
    _last_gps_data = gps_data;
    
    // If we don't have a home position yet, save it
    if (!_home_set && gps_data.has_fix && gps_data.position.latitude != 0.0) {
        setHomePosition(gps_data.position.latitude, gps_data.position.longitude, gps_data.altitude);
    }
    
    if (!_home_set) {
        return;
    }

    // The order of 27 December 2019 wants the frame sent from takeoff to landing, and sets no
    // accuracy threshold. Without a live fix the last live position is sent again, at zero
    // ground speed so the 30 m prediction stays put, with the route held by the same speed.
    if (hasLivePosition(gps_data)) {
        _last_live_gps_data = gps_data;
        _position_known = true;
        _position_frozen = false;
        updateDroneIdFr(gps_data);
        updateMaxima(gps_data);
    } else if (_position_known) {
        _position_frozen = true;
        GpsData frozen = _last_live_gps_data;
        frozen.speed = 0.0;
        updateDroneIdFr(frozen);
    }
}

// ================================================================================================
// BEACON FRAME GENERATION AND TRANSMISSION
// ================================================================================================

uint16_t BeaconManager::buildBeaconHeader(uint8_t* frame) const {
    uint8_t ap_mac[6] = {0};
    if (!getApMacAddress(ap_mac)) {
        return 0;
    }

    uint16_t i = 0;

    // Frame control: management frame, subtype beacon. Duration left to the radio.
    frame[i++] = 0x80; frame[i++] = 0x00;
    frame[i++] = 0x00; frame[i++] = 0x00;

    // Destination: broadcast
    for (uint8_t b = 0; b < 6; b++) {
        frame[i++] = 0xFF;
    }

    // Source and BSSID: the AP interface address. Any other value and the radio
    // refuses the frame with ESP_ERR_INVALID_ARG.
    for (uint8_t b = 0; b < 6; b++) {
        frame[i++] = ap_mac[b];
    }
    for (uint8_t b = 0; b < 6; b++) {
        frame[i++] = ap_mac[b];
    }

    // Fragment and sequence number, filled by the SDK
    frame[i++] = 0x00; frame[i++] = 0x00;

    // Timestamp, filled by the radio
    for (uint8_t b = 0; b < 8; b++) {
        frame[i++] = 0x00;
    }

    // Beacon interval: 0x03E8 = 1 s
    frame[i++] = 0xE8; frame[i++] = 0x03;

    // Capability information
    frame[i++] = 0x21; frame[i++] = 0x04;

    // DS parameter set: current channel
    frame[i++] = 0x03; frame[i++] = 0x01; frame[i++] = _channel;

    // SSID element
    const uint8_t ssid_len = static_cast<uint8_t>(strlen(_ssid));
    frame[i++] = 0x00;
    frame[i++] = ssid_len;
    for (uint8_t b = 0; b < ssid_len; b++) {
        frame[i++] = static_cast<uint8_t>(_ssid[b]);
    }

    return i;
}

uint16_t BeaconManager::generateBeaconFrame(uint8_t* buffer, uint16_t buffer_size) {
    if (buffer == nullptr || buffer_size == 0) {
        return 0;
    }

    // esp_wifi_80211_tx() wants a complete 802.11 frame: the vendor specific element
    // carrying the DGAC payload is appended after the beacon header, never sent alone.
    const uint16_t header_size = buildBeaconHeader(buffer);
    if (header_size == 0) {
        return 0;
    }

    return _drone_id_fr.generateBeaconFrame(buffer, header_size);
}

#ifdef TELEMETRIE_BATTERIE
bool BeaconManager::sendVendorFrame(const uint8_t* element, uint8_t element_len) {
    if (!_initialized || element == nullptr || element_len == 0) {
        return false;
    }

    uint8_t frame_buffer[128];
    const uint16_t header_size = buildBeaconHeader(frame_buffer);
    if (header_size == 0 || header_size + element_len > sizeof(frame_buffer)) {
        return false;
    }
    memcpy(frame_buffer + header_size, element, element_len);

    return ::sendBeaconFrame(frame_buffer, header_size + element_len);
}
#endif

bool BeaconManager::sendBeaconFrame() {
    // Check if we should send
    if (!shouldSend()) {
        _refused_count++;
        return false;
    }

    _attempt_count++;

    // Generate frame
    uint8_t frame_buffer[512]; // Large enough for beacon frame
    uint16_t frame_size = generateBeaconFrame(frame_buffer, sizeof(frame_buffer));

    if (frame_size == 0) {
        _empty_frame_count++;
        return false;
    }

    _last_frame_size = frame_size;
    
    // Send the frame using platform-specific function
    bool sent = ::sendBeaconFrame(frame_buffer, frame_size);
    
    if (sent) {
        _consecutive_tx_errors = 0;
        const uint32_t now_ms = millis();
        if (_frame_count > 0 && !_exclude_next_interval) {
            const uint32_t interval_ms = now_ms - _last_send_ms;
            if (interval_ms > _interval_max_ms) {
                _interval_max_ms = interval_ms;
            }
            if (interval_ms > BEACON_FRAME_TIME_LIMIT_MS) {
                _interval_over_count++;
            }
        }
        _exclude_next_interval = false;
        _frame_count++;
        _last_send_ms = now_ms;
        _last_send_position = _last_gps_data.position;
        
        // Keep what this frame carried, for the status page
        _drone_id_fr.getFrameValues(_last_sent_values);
        _has_sent_values = true;

        // Update DroneIdFr that we sent a frame
        _drone_id_fr.setLastSend();
    } else {
        _tx_error_count++;
        _consecutive_tx_errors++;
    }

    return sent;
}

String BeaconManager::getTxStatsString() const {
    return "Beacon TX: attempts=" + String(_attempt_count) +
           " refused=" + String(_refused_count) +
           " empty=" + String(_empty_frame_count) +
           " txerr=" + String(_tx_error_count) +
           " lastsize=" + String(_last_frame_size) +
           " lasterr=" + String(getLastBeaconTxError()) +
           " frames=" + String(_frame_count) +
           " maxgap=" + String(_interval_max_ms) +
           " over=" + String(_interval_over_count);
}

bool BeaconManager::shouldSend() {
    if (!_initialized) {
        return false;
    }
    
    if (!_home_set) {
        return false;
    }
    
    // A position must have been fed once. Its quality does not gate the emission: a lost fix
    // sends the last position rather than nothing
    if (!_position_known) {
        return false;
    }
    
    // Check if DroneIdFr says it's time to send
    return _drone_id_fr.timeToSend();
}

// ================================================================================================
// STATUS AND STATISTICS
// ================================================================================================

bool BeaconManager::isReady() const {
    // Ability to transmit right now, regardless of frames already sent: keying this on
    // _frame_count deadlocked the beacon, as the counter is only incremented by a send
    // that the caller in turn gated on isReady().
    return _initialized && _home_set && _position_known;
}

bool BeaconManager::hasHomeSet() const {
    return _home_set;
}

GpsCoordinates BeaconManager::getLastSendPosition() const {
    return _last_send_position;
}

// ================================================================================================
// GPS STATUS CHECKS
// ================================================================================================

bool BeaconManager::isGpsValid() const {
    return checkGpsDataValidity(_last_gps_data);
}

String BeaconManager::getGpsStatusString() const {
    if (!checkGpsDataValidity(_last_gps_data)) {
        if (!_last_gps_data.has_fix) {
            return "NO FIX";
        }
        if (_last_gps_data.satellites < 4) {
            return "FEW SATELLITES";
        }
        if (_last_gps_data.hdop > 5.0) {
            return "POOR PRECISION";
        }
        if (_last_gps_data.altitude == 0.0) {
            return "NO ALTITUDE";
        }
    }
    return "OK";
}

// ================================================================================================
// UTILITY FUNCTIONS
// ================================================================================================

void BeaconManager::reset() {
    _frame_count = 0;
    _last_send_ms = 0;
    _home_set = false;
    _home_altitude = 0.0;
    _heading_tracking = false;
    _position_known = false;
    _position_frozen = false;
    _last_gps_data.reset();
    _last_live_gps_data.reset();
    _last_send_position.latitude = 0.0;
    _last_send_position.longitude = 0.0;
    _has_sent_values = false;
    _has_maxima = false;
    _max_ground_speed = 0.0;
    _max_height = 0;
}

bool BeaconManager::getLastSentFrame(DroneIdFrValues& values) const {
    if (!_has_sent_values) {
        return false;
    }
    values = _last_sent_values;
    return true;
}

String BeaconManager::getStateString() const {
    char buffer[128];
    snprintf(buffer, sizeof(buffer),
        "Beacon: %s, Frames: %u, Home: %s, Position: %s, GPS: %s",
        _initialized ? "INIT" : "NOT INIT",
        _frame_count,
        _home_set ? "SET" : "NOT SET",
        !_position_known ? "NONE" : (_position_frozen ? "FROZEN" : "LIVE"),
        getGpsStatusString().c_str()
    );
    return String(buffer);
}

// ================================================================================================
// INTERNAL FUNCTIONS
// ================================================================================================

bool BeaconManager::checkGpsDataValidity(const GpsData& gps_data) const {
    // Check basic validity
    if (!gps_data.has_fix) {
        return false;
    }
    
    // Check coordinates
    if (gps_data.position.latitude == 0.0 || gps_data.position.longitude == 0.0) {
        return false;
    }
    
    // Quality thresholds, not regulatory ones:
    // - At least 4 satellites
    if (gps_data.satellites < 4) {
        return false;
    }
    
    // - HDOP < 5.0
    if (gps_data.hdop > 5.0 || gps_data.hdop == 0.0) {
        return false;
    }
    
    // - Valid altitude
    if (gps_data.altitude == 0.0) {
        return false;
    }
    
    return true;
}

bool BeaconManager::hasLivePosition(const GpsData& gps_data) {
    return gps_data.has_fix &&
           gps_data.position.latitude != 0.0 && gps_data.position.longitude != 0.0;
}

void BeaconManager::updateDroneIdFr(const GpsData& gps_data) {
    // Update current position
    _drone_id_fr.setCurrentPosition(
        gps_data.position.latitude,
        gps_data.position.longitude,
        static_cast<int16_t>(gps_data.altitude)
    );
    
    // Update speed (convert from m/s to the internal representation)
    _drone_id_fr.setGroundSpeed(gps_data.speed);
    
    // Update heading only while moving: at rest the course is noise, the last one measured
    // in motion is sent instead (0 until the first one)
    if (gps_data.speed >= HEADING_SPEED_ON_MPS) {
        _heading_tracking = true;
    } else if (gps_data.speed < HEADING_SPEED_OFF_MPS) {
        _heading_tracking = false;
    }
    if (_heading_tracking && gps_data.heading >= 0.0) {
        _drone_id_fr.setHeading(static_cast<uint16_t>(gps_data.heading));
    }
    
    // Note: Height is calculated automatically by DroneIdFr
}

void BeaconManager::updateMaxima(const GpsData& gps_data) {
    // Called on live positions only, once the home position is set: the height then has its
    // reference, and a frozen position, repeated while the fix is lost, measures nothing
    DroneIdFrValues values;
    _drone_id_fr.getFrameValues(values);
    if (!_has_maxima) {
        _has_maxima = true;
        _max_ground_speed = gps_data.speed;
        _max_height = values.height;
        return;
    }
    if (gps_data.speed > _max_ground_speed) {
        _max_ground_speed = gps_data.speed;
    }
    if (values.height > _max_height) {
        _max_height = values.height;
    }
}
