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

// ================================================================================================
// INCLUDES
// ================================================================================================

#include "core/biadud_core.h"
#include "core/biadud_platform.h"
#include "beacon/beacon_manager.h"
#include "gps/gps_manager.h"
#include "storage/eeprom_manager.h"
#include "storage/event_log.h"
#include "hardware/led_manager.h"
#include "hardware/battery_monitor.h"
#include "hardware/battery_gauge.h"
#include "network/wifi_manager.h"
#include "network/web_server.h"
#include "network/dns_server.h"
#include "network/status_page.h"
#include "network/config_page.h"
#include "network/portal_cutoff.h"
#include "network/receiver_page.h"
#include "network/dgac_listener.h"
#include "beacon/receiver_mode.h"
#include "beacon/neighbour_list.h"
#include "storage/settings_form.h"
#include "utils/debug_utils.h"
#include "utils/string_utils.h"
#include <esp_system.h>
#include <esp_rom_sys.h>
#ifdef TELEMETRIE_BATTERIE
#include "beacon/bench_telemetry.h"
#endif

// ================================================================================================
// DEFINES
// ================================================================================================

// GPS Configuration
#define GPS_BAUD_RATE     9600
#define GPS_REFRESH_RATE  1    // 1 Hz

// WiFi Configuration
#define WIFI_AP_CHANNEL   6    // canal imposé par l'arrêté du 27/12/2019 (art. 2, I, 9°)

// Timing Configuration
#define GPS_UPDATE_INTERVAL_MS   100

// Home position: wait for a settled fix, so the home altitude is not taken from the first
// readings of a fix (a height of -37 m was seen at rest). If the sky never gets that good, the
// beacon must still transmit, so the home is set anyway after the timeout.
#define HOME_HDOP_MAX            2.0
#define HOME_STABLE_MS           10000
#define HOME_TIMEOUT_MS          60000

// Fault indication: the GPS link is dead when no valid sentence was decoded for this long, and
// the radio is considered lost after this many refused frames in a row (about 9 s at the 3 s
// period). Emission is never interrupted by either: the last position keeps being sent.
#define GPS_SILENCE_MS           5000
#define WIFI_TX_FAIL_LIMIT       3
#define LED_TEST_MS              1000

// Factory reset: the button must be held this long at boot, while the green and yellow LEDs
// blink fast in turn. Released earlier, nothing is reset. Once done, both stay lit a moment.
#define FACTORY_RESET_HOLD_MS    3000
#define FACTORY_RESET_BLINK_MS   50
#define FACTORY_RESET_DONE_MS    1000

// Event log: its flash writes are made right after a frame went out, so that a write stalling
// the processor cannot delay the next one. When no frame has gone out for this long, nothing
// is being sent and the writes go at once.
#define EVENT_FLUSH_IDLE_MS      3500

// ================================================================================================
// GLOBAL STATE
// ================================================================================================

// Timing state
static uint32_t _last_gps_update_ms = 0;

// GPS diagnostics — raw bytes pulled from the GPS UART by the main loop
static uint32_t _gps_bytes_read = 0;

// System state
static bool _system_initialized = false;
static bool _wifi_ready = false;
static bool _gps_ready = false;

// Status page. The server runs in a task of its own: in the emission loop, a request taking
// more than 200 ms when the frame was due pushed the gap past 3 s (5 times in 10 min on
// 11 November 2026). The loop builds the values, the server task only sends a copy of them,
// so no manager is ever read from two tasks.
static volatile uint32_t _web_max_us = 0;      // Longest handleClient() call since boot
static volatile uint32_t _web_slow_count = 0;  // Calls above WEB_SLOW_MS
static volatile uint32_t _web_status_count = 0; // /status.json answers: proves the page still polls
#define WEB_SLOW_MS              100
#define WEB_TASK_STACK           6144
#define WEB_TASK_PRIORITY        1     // Same as loopTask: time-sliced, never ahead of it
#define WEB_TASK_PERIOD_MS       5
#define STATUS_JSON_SIZE         896
#define STATUS_REFRESH_MS        500

static SemaphoreHandle_t _status_mutex = nullptr;
static char _status_body[STATUS_JSON_SIZE];    // JSON members after "age" and the closing brace
static volatile uint32_t _status_last_send_ms = 0;
static volatile bool _status_has_frame = false;

// Captive portal: the DNS answers every name with the beacon's address, and any path the
// server does not know, the phones' connectivity probes included, is redirected to the status
// page. The probes never get the answer they expect, so the phone always reports a portal and
// keeps its mobile data for the rest (decision of 29 November 2026).
static char _portal_url[24];                     // "http://<AP address>/", set once at start
static volatile uint32_t _portal_redirects = 0;

// Portal cutoff, set on the configuration page and off by default (decisions of 11 December
// 2026). The loop decides; the web task stops the server and the DNS itself, then ends, since
// it is the only one using them; the loop then hides the SSID and disconnects the stations,
// right after a frame went out. Until the next boot.
static PortalCutoff _portal_cutoff;
static bool _portal_running = false;              // Web task started
static volatile bool _portal_cut_requested = false;
static volatile bool _portal_cut_done = false;    // Set by the web task as it ends
static bool _portal_hidden = false;
static int _portal_hide_err = 0;
static uint32_t _portal_frames_seen = 0;

// Receiver mode (decisions of 9 November and 11 December 2026). The web task checks the
// password and asks; the loop, alone to drive the radio and the emission, enters or refuses
// from the motion, leaves on a limit or on the button, and builds the list served at /rx.json.
// Only with a setting password in force: stopping the emission is as serious as changing the
// identifier.
#define RX_JSON_SIZE             4096
static ReceiverMode _rx_mode;
static NeighbourList _neighbours;
static volatile bool _rx_enter_requested = false;
static volatile bool _rx_leave_requested = false;
static uint32_t _rx_requests = 0;                 // Entry requests handled, for the page
static ReceiverMode::Refusal _rx_last_refusal = ReceiverMode::Refusal::NONE;
static ReceiverMode::Exit _rx_last_exit = ReceiverMode::Exit::NONE;
static int _rx_listener_err = 0;
static char _rx_body[RX_JSON_SIZE];               // Built by the loop, under the status mutex

// Configuration page. The web task checks the form and hands the new settings to the loop,
// the only task that writes the preferences; the loop saves them and restarts the beacon,
// since SSID, address and identifier are only read at start (decisions of 30 November 2026).
// After a wrong password, the next attempt waits CONFIG_RETRY_MS.
#define CONFIG_RETRY_MS          3000
#define CONFIG_RESTART_DELAY_MS  1000
#define CONFIG_JSON_SIZE         384
static char _default_ssid[SETTINGS_SSID_SIZE];
static char _default_serial[SETTINGS_SERIAL_LENGTH + 1];
static SettingsForm::Values _config_pending;
static volatile bool _config_pending_ready = false;
static uint32_t _config_fail_ms = 0;
static bool _config_failed = false;
static volatile bool _config_restarting = false;
static uint32_t _config_saved_ms = 0;

static void handleStatusPage();
static void handleStatusJson();
static void handleConfigPage();
static void handleConfigJson();
static void handleConfigPost();
static void applyPendingConfig();
static void handlePortalRedirect();
static void handleReceiverPage();
static void handleReceiverJson();
static void handleReceiverPost();
static void refreshReceiverJson();
static void refreshStatusJson();
static void webTask(void* parameters);

// Link supervision: last time the decoded sentence count moved
static uint32_t _gps_sentences_seen = 0;
static uint32_t _gps_last_sentence_ms = 0;

// Last states handed to the LEDs, so setState() is only called on a change
static bool _led_states_known = false;
static LedState _green_state = LedState::LED_OFF;
static LedState _yellow_state = LedState::LED_OFF;

// Home position settling: since when the fix is valid, and since when its HDOP is good
static bool _fix_seen = false;
static uint32_t _fix_since_ms = 0;
static bool _hdop_good = false;
static uint32_t _hdop_good_since_ms = 0;

// Event log: frame count at the last flush check, and the longest flush since boot
static uint32_t _event_frames_seen = 0;
static uint32_t _event_flush_max_us = 0;

static void printEventLog();
static void updateEventLog();
static void updatePortalCutoff();
static void updateReceiverMode();
static bool confirmFactoryReset();

// ================================================================================================
// SETUP
// ================================================================================================

void setup() {
    // Initialize debug output
    DebugUtils::begin(DEBUG_SERIAL_BAUD);
    delay(1000);
    
    DEBUG_INFO("==============================================");
    DEBUG_INFO("BIADUD - Balise Identification UAV DGAC");
    DEBUG_INFO("Version: " + String(BIADUD_VERSION_STRING));
    DEBUG_INFO("==============================================");
    
    // -------------------------------------------------------------------------------------------
    // Initialize LED, first: the factory reset below shows its progress on them
    // -------------------------------------------------------------------------------------------
    DEBUG_INFO("Initializing LED...");
    // This board wires the LED active low: anode to 3V3, cathode to the pin.
    ledManager.begin(PIN_LED, false);
    // Warning LED, same wiring
    ledWarning.begin(PIN_LED_WARNING, false);

    // -------------------------------------------------------------------------------------------
    // Initialize EEPROM and load preferences
    // -------------------------------------------------------------------------------------------
    DEBUG_INFO("Initializing EEPROM...");
    eepromManager.begin(EEPROM_SIZE);
    
    // Factory reset, only when the button is held long enough
    bool factory_reset = confirmFactoryReset();
    if (factory_reset) {
        DEBUG_INFO("Factory reset requested via pin!");
    }
    
    // Load preferences
    bool preferences_loaded = eepromManager.load();
    if (!preferences_loaded || !eepromManager.isValid() || factory_reset) {
        DEBUG_WARN("Preferences not loaded or invalid, using defaults");
        eepromManager.resetToFactory();
        
        // Generate default UAV ID from MAC address
        String default_uav_id = EepromManager::generateUavIdFromMac();
        String default_ssid = EepromManager::generateSsidFromMac();
        
        BeaconSettings& prefs = eepromManager.get();
        strncpy(prefs.uav_id, default_uav_id.c_str(), UAV_ID_LENGTH);
        strncpy(prefs.ssid, default_ssid.c_str(), sizeof(prefs.ssid) - 1);
        
        eepromManager.save();
    }
    
    // Display preferences
    DEBUG_INFO("Current Preferences:");
    eepromManager.print();
    
    // Lamp test: both LEDs on for a second, which also shows a LED with a bad contact. The red
    // power LED is wired to the rail and needs no test.
    ledManager.setState(LedState::LED_ON);
    ledWarning.setState(LedState::LED_ON);
    delay(LED_TEST_MS);
    // Then initialization: the yellow LED says so until the GPS is heard. It cannot blink
    // during the blocking GPS and WiFi setup below, only once the loop runs.
    ledManager.setState(LedState::LED_OFF);
    ledWarning.setState(LedState::LED_BLINK_SLOW);
    
    // -------------------------------------------------------------------------------------------
    // Initialize battery measurement
    // -------------------------------------------------------------------------------------------
    batteryMonitor.begin(PIN_BATTERY);
    batteryGauge.begin();

    // -------------------------------------------------------------------------------------------
    // Event log: this boot and its cause first, then what the previous boots left
    // -------------------------------------------------------------------------------------------
    // The chip's own reason comes along: a reset through the USB reads UNKNOWN in the first
    eventLog.begin(static_cast<uint16_t>((esp_rom_get_reset_reason(0) & 0xFF) << 8 |
                                         (esp_reset_reason() & 0xFF)), millis());
    eventLog.flush();
    printEventLog();
#ifdef TELEMETRIE_BATTERIE
    benchTelemetry.begin();
    DEBUG_INFO("Bench telemetry ON (bench build, never fly it): boot " +
               String(benchTelemetry.getBootCount()));
#endif
    
    // -------------------------------------------------------------------------------------------
    // Initialize GPS
    // -------------------------------------------------------------------------------------------
    DEBUG_INFO("Initializing GPS...");
    
    // Initialize serial GPS port
    #if HAS_HARDWARE_SERIAL
        serialGPS.begin(GPS_BAUD_RATE, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
    #else
        serialGPS.begin(GPS_BAUD_RATE);
    #endif
    
    // Initialize GPS manager
    gpsManager.initialize(GPS_BAUD_RATE, GPS_REFRESH_RATE);
    _gps_last_sentence_ms = millis();   // Silence is measured from here
    DEBUG_INFO("GPS navigation settings (UBX-CFG-NAV5): " + String(gpsManager.getNavigationStatus()));
    
    // -------------------------------------------------------------------------------------------
    // Initialize WiFi: visible open AP, carrying the DGAC frames
    // -------------------------------------------------------------------------------------------
    // NOTE: DGAC beacon frames are sent via esp_wifi_80211_tx() on the AP interface
    // (see biadud_platform.cpp:sendBeaconFrame), so WiFi must stay active at all times.
    // The AP is visible and open so that a phone can join it; the password, when set,
    // protects the configuration pages, not the connection.
    DEBUG_INFO("Initializing WiFi (beacon mode)...");
    wifiManager.begin();

    // Get preferences
    BeaconSettings& prefs = eepromManager.get();

    // Defaults for the empty fields of the configuration page
    strlcpy(_default_ssid, EepromManager::generateSsidFromMac().c_str(), sizeof(_default_ssid));
    strlcpy(_default_serial,
            EepromManager::generateUavIdFromMac().c_str() + (UAV_ID_LENGTH - SETTINGS_SERIAL_LENGTH),
            sizeof(_default_serial));

    String ssid = String(prefs.ssid[0] ? prefs.ssid : _default_ssid);

    // AP address from the preferences. The default, 8.8.4.4 (Android's secondary DNS), comes
    // from the reference sketch, which uses it for its captive portal.
    IPAddress ap_ip, ap_gateway, ap_subnet;
    if (StringUtils::stringToIPAddress(prefs.ip_local, ap_ip) &&
        StringUtils::stringToIPAddress(prefs.ip_gateway, ap_gateway) &&
        StringUtils::stringToIPAddress(prefs.ip_subnet, ap_subnet)) {
        wifiManager.setStaticIP(ap_ip, ap_gateway, ap_subnet);
    } else {
        DEBUG_WARN("Invalid AP address in preferences, keeping the system default");
    }

    _wifi_ready = wifiManager.startBeaconMode(ssid, WIFI_AP_CHANNEL, false);
    if (_wifi_ready) {
        DEBUG_INFO("WiFi beacon mode started: " + ssid + " at " + wifiManager.getLocalIPString());
        DEBUG_INFO("WiFi regulatory: " + wifiManager.getRegulatoryInfo());
    } else {
        DEBUG_ERROR("Failed to start WiFi beacon mode!");
    }

    // -------------------------------------------------------------------------------------------
    // Initialize Beacon Manager
    // -------------------------------------------------------------------------------------------
    DEBUG_INFO("Initializing beacon manager...");
    beaconManager.initialize(prefs.uav_id, ssid.c_str(), WIFI_AP_CHANNEL);

    // -------------------------------------------------------------------------------------------
    // Status page, read-only, on the AP
    // -------------------------------------------------------------------------------------------
    if (_wifi_ready) {
        _status_mutex = xSemaphoreCreateMutex();
        if (_status_mutex) {
            refreshStatusJson();
        }
        snprintf(_portal_url, sizeof(_portal_url), "http://%s/",
                 wifiManager.getLocalIPString().c_str());
        webServer.begin(80);
        webServer.onRoot(handleStatusPage);
        webServer.onStatus(handleStatusJson);
        webServer.onNotFound(handlePortalRedirect);
        webServer.on("/config", false, handleConfigPage);
        webServer.on("/config.json", false, handleConfigJson);
        webServer.on("/config", true, handleConfigPost);
        webServer.on("/rx", false, handleReceiverPage);
        webServer.on("/rx.json", false, handleReceiverJson);
        webServer.on("/rx", true, handleReceiverPost);
        if (!dgacListener.begin()) {
            DEBUG_ERROR("Receiver mode: no queue");
        }
        webServer.start();
        // Served by the web task, like the pages
        if (dnsServer.start(wifiManager.getLocalIP())) {
            DEBUG_INFO("Captive portal DNS on " + wifiManager.getLocalIPString());
        } else {
            DEBUG_ERROR("Captive portal DNS not started");
        }
        _portal_cutoff.configure(prefs.portal_cut_speed != 0, prefs.portal_cut_delay);
        if (_status_mutex &&
            xTaskCreate(webTask, "web", WEB_TASK_STACK, nullptr, WEB_TASK_PRIORITY, nullptr) == pdPASS) {
            _portal_running = true;
            DEBUG_INFO("Status page on http://" + wifiManager.getLocalIPString() + "/");
            DEBUG_INFO("Portal cut: speed=" + String(_portal_cutoff.cutsOnSpeed() ? "YES" : "NO") +
                       " delay=" + String(_portal_cutoff.getDelayMin()) + " min");
        } else {
            webServer.stop();
            dnsServer.stop();
            DEBUG_ERROR("Status page not started: no task");
        }
    }
    
    _system_initialized = true;
    DEBUG_INFO("==============================================");
    DEBUG_INFO("System initialized successfully!");
    DEBUG_INFO("==============================================");
}

// ================================================================================================
// LOOP
// ================================================================================================

// ================================================================================================
// LED INDICATION
// ================================================================================================

/**
 * Track the GPS link: it is mute when no valid sentence was decoded for GPS_SILENCE_MS.
 * "Mute" means no communication with the module, not the absence of a fix.
 *
 * @return true while the GPS is mute
 */
static bool isGpsMute() {
    uint32_t sentences = gpsManager.getSentenceCount();
    if (sentences != _gps_sentences_seen) {
        _gps_sentences_seen = sentences;
        _gps_last_sentence_ms = millis();
    }
    return (millis() - _gps_last_sentence_ms) >= GPS_SILENCE_MS;
}

// ================================================================================================
// STATUS PAGE
// ================================================================================================

/**
 * Append formatted text to a fixed buffer. Once full, n stays at or above size, which the
 * caller checks: a truncated answer is never sent.
 */
static void appendf(char* buffer, size_t size, size_t* n, const char* format, ...)
    __attribute__((format(printf, 4, 5)));

static void appendf(char* buffer, size_t size, size_t* n, const char* format, ...) {
    if (*n >= size) {
        return;
    }
    va_list args;
    va_start(args, format);
    const int written = vsnprintf(buffer + *n, size - *n, format, args);
    va_end(args);
    if (written < 0) {
        *n = size;
    } else {
        *n += static_cast<size_t>(written);
    }
}

static void handleStatusPage() {
    webServer.send_P(200, PSTR("text/html; charset=utf-8"), STATUS_PAGE_HTML);
}

/**
 * Any unknown path, on any host: a redirection to the status page. Android asks for
 * /generate_204, iOS for /hotspot-detect.html, Windows for /connecttest.txt or /redirect; none
 * gets the answer meaning "Internet here", so each opens its portal window on the page.
 */
static void handlePortalRedirect() {
    _portal_redirects = _portal_redirects + 1;
    DEBUG_INFO("Portal: " + webServer.getRequestHost() + webServer.getRequestURI() + " -> " +
               _portal_url);
    webServer.sendRedirect(_portal_url);
}

/**
 * Build the values polled by the status page, in the loop task. The frame fields are those of
 * the last frame sent, in the units a receiver decodes (coordinates in 1e-5 degree), so that
 * the page matches it. The age of that frame is added by the server task when it answers.
 */
static void refreshStatusJson() {
    static char json[STATUS_JSON_SIZE];
    size_t n = 0;

    const char* state = "wait";
    if (beaconManager.isReady()) {
        state = beaconManager.isPositionFrozen() ? "frozen" : "live";
    }
    const uint32_t frames = beaconManager.getFrameCount();

    if (_rx_mode.isActive()) {
        state = "rx";
    }
    appendf(json, sizeof(json), &n, "\"up\":%lu,\"state\":\"%s\",\"frames\":%lu,\"maxgap\":%lu,\"over\":%lu",
        static_cast<unsigned long>(millis() / 1000), state,
        static_cast<unsigned long>(frames),
        static_cast<unsigned long>(beaconManager.getMaxIntervalMs()),
        static_cast<unsigned long>(beaconManager.getOverIntervalCount()));

    DroneIdFrValues frame;
    if (beaconManager.getLastSentFrame(frame)) {
        // The identifier comes from the preferences: keep it to characters that need no
        // escaping in JSON
        for (char* c = frame.id; *c; c++) {
            if (!isalnum(static_cast<unsigned char>(*c))) {
                *c = '?';
            }
        }
        appendf(json, sizeof(json), &n, ",\"frame\":{\"id\":\"%s\",\"lat\":%ld,\"lon\":%ld,\"alt\":%d,\"h\":%d,"
            "\"hlat\":%ld,\"hlon\":%ld,\"spd\":%u,\"hdg\":%u}",
            frame.id, static_cast<long>(frame.latitude), static_cast<long>(frame.longitude),
            frame.altitude, frame.height,
            static_cast<long>(frame.home_latitude), static_cast<long>(frame.home_longitude),
            static_cast<unsigned>(frame.ground_speed), static_cast<unsigned>(frame.heading));
    } else {
        appendf(json, sizeof(json), &n, ",\"frame\":null");
    }

    const bool gps_mute = isGpsMute();
    const GpsData& gps = gpsManager.getData();
    appendf(json, sizeof(json), &n, ",\"gps\":{\"fix\":%s,\"sats\":%u,\"hdop\":%.2f,\"mute\":%s}",
        (gps.has_fix && !gps_mute) ? "true" : "false",
        static_cast<unsigned>(gps.satellites),
        isfinite(gps.hdop) ? static_cast<double>(gps.hdop) : 99.99,   // nan is not JSON
        gps_mute ? "true" : "false");

    if (batteryMonitor.isAvailable()) {
        appendf(json, sizeof(json), &n, ",\"bat\":{\"mv\":%u,\"low\":%s",
            static_cast<unsigned>(batteryMonitor.getVoltageMv()),
            batteryMonitor.isLow() ? "true" : "false");
        // Charge and remaining time: none before a minute of readings, none while charging
        if (batteryGauge.isReady() && !batteryGauge.isCharging()) {
            appendf(json, sizeof(json), &n, ",\"pct\":%u,\"rem\":%lu",
                static_cast<unsigned>(batteryGauge.getPercent()),
                static_cast<unsigned long>(batteryGauge.getRemainingS()));
        } else {
            appendf(json, sizeof(json), &n, ",\"pct\":null,\"rem\":null");
        }
        appendf(json, sizeof(json), &n, ",\"chg\":%s,\"health\":%u,\"replace\":%s,\"cycles\":%u,\"cycle\":\"%s\"}",
            batteryGauge.isCharging() ? "true" : "false",
            static_cast<unsigned>(batteryGauge.getHealthPercent()),
            batteryGauge.needsReplacement() ? "true" : "false",
            static_cast<unsigned>(batteryGauge.getLearntCount()),
            BatteryGauge::cycleStateName(batteryGauge.getCycleState()));
    } else {
        appendf(json, sizeof(json), &n, ",\"bat\":null");
    }

    if (beaconManager.hasMaxima()) {
        appendf(json, sizeof(json), &n, ",\"max\":{\"spd\":%.1f,\"h\":%d}",
            beaconManager.getMaxGroundSpeed(), beaconManager.getMaxHeight());
    } else {
        appendf(json, sizeof(json), &n, ",\"max\":null");
    }

    // Seconds left before the delay cuts, null while it does not run
    const int32_t cut_left = _portal_cutoff.getRemainingS(millis());
    appendf(json, sizeof(json), &n, ",\"cut\":{\"spd\":%s,\"min\":%u,\"left\":",
        _portal_cutoff.cutsOnSpeed() ? "true" : "false",
        static_cast<unsigned>(_portal_cutoff.getDelayMin()));
    if (cut_left >= 0) {
        appendf(json, sizeof(json), &n, "%ld}", static_cast<long>(cut_left));
    } else {
        appendf(json, sizeof(json), &n, "null}");
    }
    appendf(json, sizeof(json), &n, "}");

    if (n >= sizeof(json)) {
        snprintf(json, sizeof(json), "\"error\":\"status too long\"");
    }

    if (xSemaphoreTake(_status_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        memcpy(_status_body, json, sizeof(_status_body));
        _status_last_send_ms = beaconManager.getLastSendTime();
        _status_has_frame = frames > 0;
        xSemaphoreGive(_status_mutex);
    }
}

/**
 * Answer /status.json, in the server task: a copy of what the loop built, plus the age of the
 * last frame computed now, so that it stays right between two refreshes.
 */
static void handleStatusJson() {
    static char json[STATUS_JSON_SIZE + 32];
    const uint32_t age_ms = _status_has_frame ? millis() - _status_last_send_ms : 0;
    const int head = snprintf(json, sizeof(json), "{\"age\":%lu,", static_cast<unsigned long>(age_ms));
    if (head < 0 || xSemaphoreTake(_status_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        webServer.sendServerError("status unavailable");
        return;
    }
    strlcpy(json + head, _status_body, sizeof(json) - head);
    xSemaphoreGive(_status_mutex);
    _web_status_count = _web_status_count + 1;
    webServer.sendBuffer(200, "application/json", json);
}

// ================================================================================================
// CONFIGURATION PAGE
// ================================================================================================

/** The settings the form shows and changes. Call with the status mutex held. */
static void readConfigValues(SettingsForm::Values& values) {
    const BeaconSettings& prefs = eepromManager.get();
    strlcpy(values.ssid, prefs.ssid[0] ? prefs.ssid : _default_ssid, sizeof(values.ssid));
    strlcpy(values.serial, prefs.uav_id + (UAV_ID_LENGTH - SETTINGS_SERIAL_LENGTH), sizeof(values.serial));
    strlcpy(values.ip, prefs.ip_local, sizeof(values.ip));
    strlcpy(values.mask, prefs.ip_subnet, sizeof(values.mask));
    strlcpy(values.password, prefs.password, sizeof(values.password));
    values.cut_speed = prefs.portal_cut_speed != 0;
    values.cut_delay = prefs.portal_cut_delay <= SETTINGS_CUT_DELAY_MAX ? prefs.portal_cut_delay : 0;
}

/** Append text as a JSON string body. The SSID may hold any printable ASCII. */
static void appendJsonText(char* buffer, size_t size, size_t* n, const char* text) {
    for (const char* c = text; *c; c++) {
        if (*c == '"' || *c == '\\') {
            appendf(buffer, size, n, "\\%c", *c);
        } else if (*c >= 0x20 && *c <= 0x7E) {
            appendf(buffer, size, n, "%c", *c);
        }
    }
}

static void handleConfigPage() {
    webServer.send_P(200, PSTR("text/html; charset=utf-8"), CONFIG_PAGE_HTML);
}

/** Current settings for the form. The password itself is never sent, only whether it is set. */
static void handleConfigJson() {
    static char json[CONFIG_JSON_SIZE];
    SettingsForm::Values values;
    if (xSemaphoreTake(_status_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        webServer.sendServerError("settings unavailable");
        return;
    }
    readConfigValues(values);
    xSemaphoreGive(_status_mutex);

    size_t n = 0;
    appendf(json, sizeof(json), &n, "{\"prefix\":\"%.*s\",\"serial\":\"%s\",\"dserial\":\"%s\",\"ssid\":\"",
            UAV_ID_LENGTH - SETTINGS_SERIAL_LENGTH, UAV_ID_DEFAULT_TEMPLATE, values.serial, _default_serial);
    appendJsonText(json, sizeof(json), &n, values.ssid);
    appendf(json, sizeof(json), &n, "\",\"dssid\":\"");
    appendJsonText(json, sizeof(json), &n, _default_ssid);
    appendf(json, sizeof(json), &n, "\",\"ip\":\"%s\",\"mask\":\"%s\",\"locked\":%s,\"cutspd\":%s,\"cutmin\":%u}",
            values.ip, values.mask, values.password[0] ? "true" : "false",
            values.cut_speed ? "true" : "false", static_cast<unsigned>(values.cut_delay));
    memset(values.password, 0, sizeof(values.password));
    if (n >= sizeof(json)) {
        webServer.sendServerError("settings too long");
        return;
    }
    webServer.sendBuffer(200, "application/json", json);
}

static void sendConfigAnswer(int code, SettingsForm::Field field, const char* error) {
    char json[96];
    snprintf(json, sizeof(json), "{\"ok\":%s,\"field\":\"%s\",\"error\":\"%s\"}",
             code == 200 ? "true" : "false", SettingsForm::fieldName(field), error);
    webServer.sendBuffer(code, "application/json", json);
}

/**
 * The form, in the web task. Checked as a whole against the settings in force; when it is
 * right, the new values go to the loop, which saves them and restarts. The answer is sent
 * before handing them over, so that the restart cannot cut it.
 */
static void handleConfigPost() {
    using SettingsForm::Field;
    if (_config_restarting || _config_pending_ready) {
        sendConfigAnswer(409, Field::NONE, "restarting");
        return;
    }
    if (_config_failed && millis() - _config_fail_ms < CONFIG_RETRY_MS) {
        sendConfigAnswer(429, Field::PASSWORD, "wait");
        return;
    }

    // Kept alive while the input points into them
    const String password = webServer.getFormParam("password");
    const String new_password = webServer.getFormParam("new_password");
    const String new_password2 = webServer.getFormParam("new_password2");
    const String ssid = webServer.getFormParam("ssid");
    const String serial = webServer.getFormParam("serial");
    const String ip = webServer.getFormParam("ip");
    const String mask = webServer.getFormParam("mask");
    const String cut_delay = webServer.getFormParam("cut_delay");
    SettingsForm::Input input;
    input.password = password.c_str();
    input.new_password = new_password.c_str();
    input.new_password2 = new_password2.c_str();
    input.clear_password = webServer.getFormParam("clear_password") == "1";
    input.ssid = ssid.c_str();
    input.serial = serial.c_str();
    input.ip = ip.c_str();
    input.mask = mask.c_str();
    input.cut_speed = webServer.getFormParam("cut_speed") == "1";
    input.cut_delay = cut_delay.c_str();

    SettingsForm::Values current;
    if (xSemaphoreTake(_status_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        sendConfigAnswer(503, Field::NONE, "busy");
        return;
    }
    readConfigValues(current);
    xSemaphoreGive(_status_mutex);

    SettingsForm::Values next;
    const SettingsForm::Result result =
        SettingsForm::apply(input, current, _default_ssid, _default_serial, next);
    memset(current.password, 0, sizeof(current.password));
    if (!result.ok()) {
        if (result.error == SettingsForm::Error::WRONG_PASSWORD) {
            _config_failed = true;
            _config_fail_ms = millis();
        }
        DEBUG_WARN(String("Config refused: ") + SettingsForm::fieldName(result.field) + " " +
                   SettingsForm::errorName(result.error));
        sendConfigAnswer(result.error == SettingsForm::Error::WRONG_PASSWORD ? 403 : 400,
                         result.field, SettingsForm::errorName(result.error));
        return;
    }
    _config_failed = false;
    sendConfigAnswer(200, Field::NONE, "");

    if (xSemaphoreTake(_status_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        _config_pending = next;
        _config_pending_ready = true;
        xSemaphoreGive(_status_mutex);
    }
    memset(next.password, 0, sizeof(next.password));
}

/**
 * In the loop: save the settings the web task accepted, then restart once the answer had time
 * to leave. Emission goes on meanwhile.
 */
static void applyPendingConfig() {
    if (_config_restarting) {
        if (millis() - _config_saved_ms >= CONFIG_RESTART_DELAY_MS) {
            DEBUG_INFO("Restarting for the new settings");
            eventLog.flush();
            Serial.flush();
            ESP.restart();
        }
        return;
    }
    if (!_config_pending_ready || !_status_mutex) {
        return;
    }
    if (xSemaphoreTake(_status_mutex, pdMS_TO_TICKS(10)) != pdTRUE) {
        return;   // Next iteration
    }
    BeaconSettings& prefs = eepromManager.get();
    const SettingsForm::Values& v = _config_pending;
    strlcpy(prefs.ssid, v.ssid, sizeof(prefs.ssid));
    // Constructor code and model stay those of the template
    memcpy(prefs.uav_id, UAV_ID_DEFAULT_TEMPLATE, UAV_ID_LENGTH - SETTINGS_SERIAL_LENGTH);
    memcpy(prefs.uav_id + (UAV_ID_LENGTH - SETTINGS_SERIAL_LENGTH), v.serial, SETTINGS_SERIAL_LENGTH);
    prefs.uav_id[UAV_ID_LENGTH] = '\0';
    strlcpy(prefs.ip_local, v.ip, sizeof(prefs.ip_local));
    strlcpy(prefs.ip_gateway, v.ip, sizeof(prefs.ip_gateway));
    strlcpy(prefs.ip_subnet, v.mask, sizeof(prefs.ip_subnet));
    strlcpy(prefs.password, v.password, sizeof(prefs.password));
    prefs.portal_cut_speed = v.cut_speed ? 1 : 0;
    prefs.portal_cut_delay = v.cut_delay;
    memset(&_config_pending, 0, sizeof(_config_pending));
    _config_pending_ready = false;
    eepromManager.save();
    xSemaphoreGive(_status_mutex);

    _config_restarting = true;
    _config_saved_ms = millis();
    DEBUG_INFO("Settings saved from the configuration page:");
    eepromManager.print();
}

/**
 * Server task. Same priority as loopTask, so the scheduler shares the processor tick by tick
 * when both run, and gives it back to the loop as soon as the server waits on the network.
 */
static void webTask(void* parameters) {
    (void)parameters;
    for (;;) {
        if (_portal_cut_requested) {
            dnsServer.stop();
            webServer.stop();
            _portal_cut_done = true;
            vTaskDelete(nullptr);
        }
        const uint32_t start_us = micros();
        dnsServer.handleRequests();
        webServer.handleClient();
        const uint32_t elapsed_us = micros() - start_us;
        if (elapsed_us > _web_max_us) {
            _web_max_us = elapsed_us;
        }
        if (elapsed_us > WEB_SLOW_MS * 1000UL) {
            _web_slow_count = _web_slow_count + 1;
        }
        vTaskDelay(pdMS_TO_TICKS(WEB_TASK_PERIOD_MS));
    }
}

/**
 * Drive the two LEDs from the system state, every loop iteration. They are independent.
 *
 * Green says what is sent: off when nothing is (receiver mode included), fast blink while a fix settles before the home
 * position is set, slow blink while the last position is sent again for want of a live fix,
 * steady when a live position is sent.
 *
 * Yellow says what is wrong: off when nothing is, slow blink until the GPS is first heard,
 * fast blink while searching for a fix, steady when the GPS is mute or the radio lost. A low
 * battery outranks all of these, with a short-short-long pattern.
 */
/**
 * @return true when the radio was never started, or refused WIFI_TX_FAIL_LIMIT frames in a row
 */
static bool isWifiLost() {
    return !_wifi_ready || beaconManager.getConsecutiveTxErrors() >= WIFI_TX_FAIL_LIMIT;
}

static void updateIndicators() {
    const bool gps_mute = isGpsMute();
    const bool gps_heard = _gps_sentences_seen > 0;
    const bool wifi_lost = isWifiLost();
    const bool has_fix = !gps_mute && gpsManager.getData().has_fix;

    LedState green;
    if (wifi_lost || _rx_mode.isActive()) {
        green = LedState::LED_OFF;
    } else if (beaconManager.isReady()) {
        green = beaconManager.isPositionFrozen() ? LedState::LED_BLINK_SLOW : LedState::LED_ON;
    } else if (has_fix && gpsManager.isReady()) {
        green = LedState::LED_BLINK_FAST;
    } else {
        green = LedState::LED_OFF;
    }

    // Low battery outranks every other state: it means landing within about 10 minutes
    LedState yellow;
    if (batteryMonitor.isLow()) {
        yellow = LedState::LED_BATTERY_LOW;
    } else if (gps_mute || wifi_lost) {
        yellow = LedState::LED_ON;
    } else if (!gps_heard) {
        yellow = LedState::LED_BLINK_SLOW;
    } else if (!has_fix) {
        yellow = LedState::LED_BLINK_FAST;
    } else {
        yellow = LedState::LED_OFF;
    }

    // setState() restarts a blink pattern, so it is only called when the state changes
    if (!_led_states_known || green != _green_state) {
        ledManager.setState(green);
        _green_state = green;
    }
    if (!_led_states_known || yellow != _yellow_state) {
        ledWarning.setState(yellow);
        _yellow_state = yellow;
    }
    _led_states_known = true;
}

// ================================================================================================
// FACTORY RESET
// ================================================================================================

/**
 * Wait, at boot, for the factory reset button to be held FACTORY_RESET_HOLD_MS. Meanwhile the
 * green and yellow LEDs blink fast in turn, a pattern used nowhere else; released earlier,
 * nothing is reset. Once confirmed, both stay lit FACTORY_RESET_DONE_MS. The LEDs must be
 * started.
 *
 * @return true when the reset is confirmed
 */
static bool confirmFactoryReset() {
    if (!eepromManager.isFactoryResetPressed()) {
        return false;
    }
    DEBUG_INFO("Factory reset button held, release within 3 s to cancel");
    const uint32_t start_ms = millis();
    bool green_turn = true;
    uint8_t released_reads = 0;
    for (;;) {
        // Released only when read so twice in a row: a bouncing contact must not cancel
        if (eepromManager.isFactoryResetPressed()) {
            released_reads = 0;
        } else if (++released_reads >= 2) {
            ledManager.off();
            ledWarning.off();
            DEBUG_INFO("Factory reset cancelled");
            return false;
        }
        if (millis() - start_ms >= FACTORY_RESET_HOLD_MS) {
            ledManager.on();
            ledWarning.on();
            delay(FACTORY_RESET_DONE_MS);
            ledManager.off();
            ledWarning.off();
            return true;
        }
        if (green_turn) {
            ledManager.on();
            ledWarning.off();
        } else {
            ledManager.off();
            ledWarning.on();
        }
        green_turn = !green_turn;
        delay(FACTORY_RESET_BLINK_MS);
    }
}

// ================================================================================================
// EVENT LOG
// ================================================================================================

/**
 * Print the stored events on the serial port, oldest first.
 */
static void printEventLog() {
    static EventEntry entries[EVENT_LOG_SIZE];
    const size_t count = eventLog.read(entries, EVENT_LOG_SIZE);
    DEBUG_INFO("Event log: boot " + String(eventLog.getBoot()) + ", " + String(count) +
               " entries, oldest first");
    char line[80];
    for (size_t i = 0; i < count; i++) {
        EventLog::format(entries[i], line, sizeof(line));
        DEBUG_INFO(String("  ") + line);
    }
}

/**
 * Give the watched states to the log, every loop iteration, and write what it queued right
 * after a frame went out, or at once when no frame is going out.
 */
static void updateEventLog() {
    const uint32_t now_ms = millis();
    const bool gps_mute = isGpsMute();
    const GpsData& gps = gpsManager.getData();
    // RMC raises has_fix before the next GGA brings the satellite count: wait for it, so the
    // FIX_ACQUIRED entry carries a real count instead of 0 (the journal needs GGA, as isReady() does)
    const bool fix_logged = gps.has_fix && gps.satellites > 0 && !gps_mute;
    eventLog.observe(EventLog::CH_FIX, fix_logged, gps.satellites, now_ms);
    eventLog.observe(EventLog::CH_GPS_MUTE, gps_mute, 0, now_ms);
    eventLog.observe(EventLog::CH_WIFI_LOST, isWifiLost(),
                     static_cast<uint16_t>(getLastBeaconTxError()), now_ms);
    if (batteryMonitor.isAvailable()) {
        eventLog.observe(EventLog::CH_BATTERY_LOW, batteryMonitor.isLow(),
                         static_cast<uint16_t>(batteryMonitor.getVoltageMv()), now_ms);
    }

    const uint32_t frames = beaconManager.getFrameCount();
    const bool frame_just_sent = frames != _event_frames_seen;
    _event_frames_seen = frames;
    const bool idle = frames == 0 || (now_ms - beaconManager.getLastSendTime()) >= EVENT_FLUSH_IDLE_MS;
    if (eventLog.hasPending() && (frame_just_sent || idle)) {
        const uint32_t start_us = micros();
        eventLog.flush();
        const uint32_t elapsed_us = micros() - start_us;
        if (elapsed_us > _event_flush_max_us) {
            _event_flush_max_us = elapsed_us;
        }
    }
}

// ================================================================================================
// PORTAL CUTOFF
// ================================================================================================

/**
 * Every loop iteration, after the send. First the decision, from a live speed only; then, once
 * the web task has stopped the server and ended, the SSID is hidden and the stations
 * disconnected, right after a frame went out, or at once when no frame is going out: changing
 * the AP configuration must not delay the next frame.
 */
static void updatePortalCutoff() {
    if (!_portal_running || _portal_hidden) {
        return;
    }
    const uint32_t now_ms = millis();
    if (!_portal_cut_requested) {
        const GpsData& gps = gpsManager.getData();
        const PortalCutoff::Cause cause =
            _portal_cutoff.update(now_ms, gps.has_fix && !isGpsMute(), gps.speed);
        if (cause != PortalCutoff::Cause::NONE) {
            _portal_cut_requested = true;
            eventLog.record(EventType::PORTAL_OFF, static_cast<uint16_t>(cause), now_ms);
            DEBUG_INFO(String("Portal cut: ") + PortalCutoff::causeName(cause) +
                       " (speed " + String(gps.speed, 2) + " m/s)");
        }
        return;
    }
    if (!_portal_cut_done) {
        return;
    }
    const uint32_t frames = beaconManager.getFrameCount();
    const bool frame_just_sent = frames != _portal_frames_seen;
    _portal_frames_seen = frames;
    const bool idle = frames == 0 || (now_ms - beaconManager.getLastSendTime()) >= EVENT_FLUSH_IDLE_MS;
    if (!frame_just_sent && !idle) {
        return;
    }
    const uint32_t start_us = micros();
    _portal_hide_err = wifiManager.hideAccessPoint();
    _portal_hidden = true;
    DEBUG_INFO("Portal off: server and DNS stopped, AP hidden, stations disconnected, err=" +
               String(_portal_hide_err) + " in " + String((micros() - start_us) / 1000.0, 1) + " ms");
}

// ================================================================================================
// RECEIVER MODE
// ================================================================================================

/** Speed and height count only on a live fix; the height only once the home is set */
static RxMotion currentMotion() {
    const GpsData& gps = gpsManager.getData();
    RxMotion motion;
    motion.live = gps.has_fix && !isGpsMute();
    motion.speed_mps = gps.speed;
    motion.height_known = motion.live && beaconManager.hasHomeSet();
    motion.height_m = gps.altitude - beaconManager.getHomeAltitude();
    return motion;
}

static void stopReceiver(ReceiverMode::Exit exit) {
    const int err = dgacListener.stop();
    // The pause was wanted: it must not count as a gap of the emission
    beaconManager.excludeNextInterval();
    _rx_last_exit = exit;
    eventLog.record(EventType::RX_OFF, static_cast<uint16_t>(exit), millis());
    DEBUG_INFO(String("Receiver mode off: ") + ReceiverMode::exitName(exit) +
               ", emission resumes (listener err=" + String(err) + ")");
}

/**
 * Every loop iteration, before the send: the button, the requests of the web task, the limits,
 * then the frames heard. While the mode is active, nothing is sent.
 */
static void updateReceiverMode() {
    const uint32_t now_ms = millis();
    const RxMotion motion = currentMotion();

    if (_rx_leave_requested) {
        _rx_leave_requested = false;
        const ReceiverMode::Exit exit = _rx_mode.leave();
        if (exit != ReceiverMode::Exit::NONE) {
            stopReceiver(exit);
        }
    }

    if (_rx_enter_requested) {
        _rx_enter_requested = false;
        _rx_requests++;
        if (!_rx_mode.isActive()) {
            _rx_last_refusal = _rx_mode.enter(now_ms, motion);
            if (_rx_last_refusal != ReceiverMode::Refusal::NONE) {
                DEBUG_WARN(String("Receiver mode refused: ") +
                           ReceiverMode::refusalName(_rx_last_refusal));
            } else {
                _rx_listener_err = dgacListener.start();
                if (_rx_listener_err != 0) {
                    _rx_mode.leave();
                    DEBUG_ERROR("Receiver mode not started: listener err=" + String(_rx_listener_err));
                } else {
                    _neighbours.clear();
                    _rx_last_exit = ReceiverMode::Exit::NONE;
                    eventLog.record(EventType::RX_ON, 0, now_ms);
                    DEBUG_INFO("Receiver mode on: emission stopped");
                }
            }
        }
    }

    if (!_rx_mode.isActive()) {
        return;
    }
    const ReceiverMode::Exit exit = _rx_mode.update(now_ms, motion);
    if (exit != ReceiverMode::Exit::NONE) {
        stopReceiver(exit);
        return;
    }
    DgacCapture capture;
    while (dgacListener.receive(capture)) {
        DroneIdReading reading;
        if (DroneIdDecoder::decode(capture.payload, capture.length, reading)) {
            _neighbours.update(capture.mac, capture.rssi, reading, now_ms);
        }
    }
    _neighbours.expire(now_ms);
}

/** Append a signed value, or null when the field was not received */
static void appendOptional(char* json, size_t size, size_t* n, const char* key, bool has, long value) {
    if (has) {
        appendf(json, size, n, ",\"%s\":%ld", key, value);
    } else {
        appendf(json, size, n, ",\"%s\":null", key);
    }
}

/** The list of the beacons heard, built in the loop task for /rx.json */
static void refreshReceiverJson() {
    static char json[RX_JSON_SIZE];
    const uint32_t now_ms = millis();
    size_t n = 0;
    const int32_t left = _rx_mode.getRemainingS(now_ms);
    appendf(json, sizeof(json), &n,
            "{\"mode\":\"%s\",\"left\":%ld,\"locked\":%s,\"seq\":%lu,\"refused\":\"%s\",\"last\":\"%s\",\"err\":%d,\"list\":[",
            _rx_mode.isActive() ? "rx" : "tx", static_cast<long>(left),
            eepromManager.get().password[0] ? "true" : "false",
            static_cast<unsigned long>(_rx_requests),
            ReceiverMode::refusalName(_rx_last_refusal), ReceiverMode::exitName(_rx_last_exit),
            _rx_listener_err);
    for (size_t i = 0; i < _neighbours.count(); i++) {
        const Neighbour& b = _neighbours.at(i);
        const DroneIdReading& r = b.reading;
        // Received from the air: only characters that need no escaping
        char id[sizeof(r.id)];
        for (size_t k = 0; k < sizeof(id); k++) {
            const char c = r.id[k];
            id[k] = (c == '\0' || isalnum(static_cast<unsigned char>(c))) ? c : '?';
            if (c == '\0') {
                break;
            }
        }
        id[sizeof(id) - 1] = '\0';
        appendf(json, sizeof(json), &n,
                "%s{\"mac\":\"%02X:%02X:%02X:%02X:%02X:%02X\",\"id\":\"%s\",\"rssi\":%d,\"age\":%lu,\"frames\":%lu",
                i ? "," : "", b.mac[0], b.mac[1], b.mac[2], b.mac[3], b.mac[4], b.mac[5],
                r.has_id ? id : "", b.rssi,
                static_cast<unsigned long>((now_ms - b.last_ms) / 1000),
                static_cast<unsigned long>(b.frames));
        appendOptional(json, sizeof(json), &n, "lat", r.has_position, r.latitude);
        appendOptional(json, sizeof(json), &n, "lon", r.has_position, r.longitude);
        appendOptional(json, sizeof(json), &n, "alt", r.has_altitude, r.altitude);
        appendOptional(json, sizeof(json), &n, "h", r.has_height, r.height);
        appendOptional(json, sizeof(json), &n, "hlat", r.has_home, r.home_latitude);
        appendOptional(json, sizeof(json), &n, "hlon", r.has_home, r.home_longitude);
        appendOptional(json, sizeof(json), &n, "spd", r.has_speed, r.ground_speed);
        appendOptional(json, sizeof(json), &n, "hdg", r.has_heading, r.heading);
        appendf(json, sizeof(json), &n, "}");
    }
    appendf(json, sizeof(json), &n, "]}");
    if (n >= sizeof(json)) {
        snprintf(json, sizeof(json), "{\"error\":\"list too long\"}");
    }
    if (xSemaphoreTake(_status_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        memcpy(_rx_body, json, sizeof(_rx_body));
        xSemaphoreGive(_status_mutex);
    }
}

static void handleReceiverPage() {
    webServer.send_P(200, PSTR("text/html; charset=utf-8"), RECEIVER_PAGE_HTML);
}

static void handleReceiverJson() {
    static char json[RX_JSON_SIZE];
    if (xSemaphoreTake(_status_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        webServer.sendServerError("list unavailable");
        return;
    }
    memcpy(json, _rx_body, sizeof(json));
    xSemaphoreGive(_status_mutex);
    webServer.sendBuffer(200, "application/json", json);
}

/**
 * Enter or leave the receiver mode, in the web task. Entering asks for the setting password,
 * which must be set; leaving asks for nothing, since it can only bring the emission back. The
 * loop decides; the page follows the outcome in /rx.json.
 */
static void handleReceiverPost() {
    using SettingsForm::Field;
    const String action = webServer.getFormParam("action");
    if (action == "leave") {
        _rx_leave_requested = true;
        sendConfigAnswer(200, Field::NONE, "");
        return;
    }
    if (action != "enter") {
        sendConfigAnswer(400, Field::NONE, "bad_action");
        return;
    }
    if (_config_failed && millis() - _config_fail_ms < CONFIG_RETRY_MS) {
        sendConfigAnswer(429, Field::PASSWORD, "wait");
        return;
    }
    SettingsForm::Values current;
    if (xSemaphoreTake(_status_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        sendConfigAnswer(503, Field::NONE, "busy");
        return;
    }
    readConfigValues(current);
    xSemaphoreGive(_status_mutex);
    const String password = webServer.getFormParam("password");
    const bool set = current.password[0] != '\0';
    const bool match = set && SettingsForm::passwordMatches(current.password, password.c_str());
    memset(current.password, 0, sizeof(current.password));
    if (!set) {
        sendConfigAnswer(403, Field::PASSWORD, "needs_password");
        return;
    }
    if (!match) {
        _config_failed = true;
        _config_fail_ms = millis();
        DEBUG_WARN("Receiver mode refused: wrong password");
        sendConfigAnswer(403, Field::PASSWORD, "wrong_password");
        return;
    }
    _config_failed = false;
    _rx_enter_requested = true;
    sendConfigAnswer(200, Field::NONE, "");
}

void loop() {
    // LedManager keeps its own timing, so it is updated every iteration. Gating this
    // call capped every pattern at the caller's rate: fast blink became slow blink,
    // and the pulse could not render at all.
    ledManager.update();
    ledWarning.update();
    updateIndicators();
    batteryMonitor.update();
    if (batteryMonitor.isAvailable()) {
        batteryGauge.update(millis(), batteryMonitor.getVoltageMv(),
                            gpsManager.getData().has_fix && !isGpsMute());
    }
    
    // -------------------------------------------------------------------------------------------
    // Update GPS data
    // -------------------------------------------------------------------------------------------
    if (hasElapsed(_last_gps_update_ms, GPS_UPDATE_INTERVAL_MS)) {
        _last_gps_update_ms = millis();
        
        // Process GPS data from serial port
        while (serialGPS.available()) {
            char c = serialGPS.read();
            _gps_bytes_read++;
            gpsManager.processChar(c);
        }
        
        // Update GPS manager
        gpsManager.update();
        
        // Check if GPS is now ready (isReady() is the quality criteria: fix,
        // 4+ satellites, HDOP below 5.0 and a valid altitude), then wait for the fix to settle
        // before taking the home position
        if (!_gps_ready) {
            GpsData gps_data = gpsManager.getData();
            uint32_t now_ms = millis();

            if (gpsManager.isReady() && gps_data.has_fix) {
                if (!_fix_seen) {
                    _fix_seen = true;
                    _fix_since_ms = now_ms;
                    DEBUG_INFO("GPS has valid fix, waiting for it to settle...");
                }
                if (gps_data.hdop < HOME_HDOP_MAX) {
                    if (!_hdop_good) {
                        _hdop_good = true;
                        _hdop_good_since_ms = now_ms;
                    }
                } else {
                    _hdop_good = false;
                }

                bool settled = _hdop_good && (now_ms - _hdop_good_since_ms) >= HOME_STABLE_MS;
                bool timed_out = (now_ms - _fix_since_ms) >= HOME_TIMEOUT_MS;
                if (settled || timed_out) {
                    _gps_ready = true;
                    if (settled) {
                        DEBUG_INFO("GPS fix settled, home position set");
                    } else {
                        DEBUG_WARN("GPS fix never settled (HDOP " + String(gps_data.hdop, 2) +
                                   "), home position set after timeout");
                    }
                    beaconManager.setHomePosition(gps_data.position.latitude,
                                                   gps_data.position.longitude,
                                                   gps_data.altitude);
                    _portal_cutoff.setHome(now_ms);
                }
            } else {
                // Fix lost before the home was set: the HDOP run starts over, but the timeout
                // keeps counting from the first fix, so a fix that flickers cannot keep the
                // beacon silent for good
                _hdop_good = false;
            }
        }
        
        // Update beacon manager with latest GPS data. A mute GPS leaves its last fix flag set,
        // so it is cleared here: the beacon then sends the last position, frozen.
        if (_gps_ready) {
            GpsData beacon_data = gpsManager.getData();
            if (isGpsMute()) {
                beacon_data.has_fix = false;
            }
            beaconManager.updateGpsData(beacon_data);
        }
    }
    
    // -------------------------------------------------------------------------------------------
    // Send beacon frames
    // -------------------------------------------------------------------------------------------
    // Receiver mode first: when it starts or ends, the send below follows at once.
    updateReceiverMode();

    // sendBeaconFrame() applies the DGAC conditions itself through shouldSend():
    // initialization, home position, a known position and the 3s / 30m period. No extra
    // guard here, so the very first frame can go out.
    if (_gps_ready && !_rx_mode.isActive()) {
        beaconManager.sendBeaconFrame();
    }

    // -------------------------------------------------------------------------------------------
    // Event log, after the send so that a flash write follows a frame
    // -------------------------------------------------------------------------------------------
    updateEventLog();
    updatePortalCutoff();

    // -------------------------------------------------------------------------------------------
    // Values for the status page, served by its own task
    // -------------------------------------------------------------------------------------------
    static uint32_t _last_status_json_ms = 0;
    if (_status_mutex && hasElapsed(_last_status_json_ms, STATUS_REFRESH_MS)) {
        _last_status_json_ms = millis();
        refreshStatusJson();
        refreshReceiverJson();
    }
    applyPendingConfig();

#ifdef TELEMETRIE_BATTERIE
    // Bench build only: battery figures in a frame of their own, from boot on, fix or not
    if (_wifi_ready && !_rx_mode.isActive()) {
        benchTelemetry.update(gpsManager.getData().has_fix && !isGpsMute());
    }
#endif
    
    // -------------------------------------------------------------------------------------------
    // Periodic status update (every 5 seconds)
    // -------------------------------------------------------------------------------------------
    static uint32_t _last_status_update_ms = 0;
    if (hasElapsed(_last_status_update_ms, 5000)) {
        _last_status_update_ms = millis();
        
        // Print status to serial
        DEBUG_INFO("--- Status Update ---");
        DEBUG_INFO("Uptime: " + DebugUtils::getUptime());
        DEBUG_INFO("Free Heap: " + String(DebugUtils::getFreeHeap()) + " bytes");
        if (batteryMonitor.isAvailable()) {
            DEBUG_INFO("Battery: cell=" + String(batteryMonitor.getVoltageMv()) + " mV" +
                       " pin=" + String(batteryMonitor.getPinVoltageMv()) + " mV" +
                       " low=" + String(batteryMonitor.isLow() ? "YES" : "NO"));
            // Median under load. On the USB of the board, switch off, the cell rests and reads
            // too high: the charge is only right in flight, on the status page.
            DEBUG_INFO("Gauge: median=" + String(batteryGauge.getMedianMv()) + " mV" +
                       " pct=" + String(batteryGauge.getPercent()) +
                       " rem=" + String(batteryGauge.getRemainingS() / 60) + " min" +
                       " chg=" + String(batteryGauge.isCharging() ? "YES" : "NO") +
                       " health=" + String(batteryGauge.getHealthPercent()) + "%" +
                       " learnt=" + String(batteryGauge.getLearntFullS()) + " s" +
                       " n=" + String(batteryGauge.getLearntCount()) +
                       " cycle=" + BatteryGauge::cycleStateName(batteryGauge.getCycleState()) +
                       " closed=" + String(batteryGauge.getLastClosedFullS()) + " s");
        }
        DEBUG_INFO(beaconManager.getStateString());
        DEBUG_INFO(beaconManager.getTxStatsString());
#ifdef TELEMETRIE_BATTERIE
        DEBUG_INFO("Bench telemetry: sent=" + String(benchTelemetry.getSentCount()) +
                   " txerr=" + String(benchTelemetry.getErrorCount()));
#endif

        // GPS link diagnostics: separates a dead RX line (bytes stuck at 0) from
        // sentences that arrive but get rejected, and from a receiver still searching.
        const GpsData& gps_diag = gpsManager.getData();
        DEBUG_INFO("GPS link: bytes=" + String(_gps_bytes_read) +
                   " sentences=" + String(gpsManager.getSentenceCount()) +
                   " badcrc=" + String(gpsManager.getFailedChecksumCount()) +
                   " last=" + gpsManager.getLastSentenceType());
        DEBUG_INFO("GPS data: fix=" + String(gps_diag.has_fix ? "YES" : "NO") +
                   " sats=" + String(gps_diag.satellites) +
                   " hdop=" + String(gps_diag.hdop, 2) +
                   " alt=" + String(gps_diag.altitude, 1) +
                   " lat=" + String(gps_diag.position.latitude, 6) +
                   " lon=" + String(gps_diag.position.longitude, 6) +
                   " speed=" + String(gps_diag.speed, 2) +
                   " course=" + String(gps_diag.heading, 1));

        if (_wifi_ready) {
            DEBUG_INFO(wifiManager.getNetworkInfo());
        }
        DEBUG_INFO("Rx: mode=" + String(_rx_mode.isActive() ? "on" : "off") +
                   " left=" + String(_rx_mode.getRemainingS(millis())) +
                   " heard=" + String(_neighbours.count()) +
                   " captured=" + String(dgacListener.getCapturedCount()) +
                   " dropped=" + String(dgacListener.getDroppedCount()) +
                   " requests=" + String(_rx_requests) +
                   " refused=" + ReceiverMode::refusalName(_rx_last_refusal) +
                   " last=" + ReceiverMode::exitName(_rx_last_exit) +
                   " err=" + String(_rx_listener_err));
        DEBUG_INFO("Events: boot=" + String(eventLog.getBoot()) +
                   " written=" + String(eventLog.getWrittenCount()) +
                   " transitions=" + String(eventLog.getTransitionCount()) +
                   " dropped=" + String(eventLog.getDroppedCount()) +
                   " flushmax=" + String(_event_flush_max_us / 1000.0, 1) + " ms");
        if (_status_mutex) {
            String portal = "on";
            if (_portal_cutoff.isCut()) {
                portal = String("cut-") + PortalCutoff::causeName(_portal_cutoff.getCause()) +
                         (_portal_hidden ? " hidden err=" + String(_portal_hide_err) : String(" stopping"));
            } else if (_portal_cutoff.isArmed()) {
                portal = "armed";
            }
            DEBUG_INFO("Web: portal=" + portal + " max=" + String(_web_max_us / 1000.0, 1) + " ms" +
                       " slow=" + String(_web_slow_count) +
                       " status=" + String(_web_status_count) +
                       " redirects=" + String(_portal_redirects) +
                       " dns=" + String(dnsServer.getAnsweredCount()) +
                       "/" + String(dnsServer.getEmptyCount()) +
                       "/" + String(dnsServer.getDroppedCount()));
            // Written by this task only: read without the lock. Compared with the bench
            // receiver to check that the page shows what was sent.
            DEBUG_INFO(String("Status JSON: {") + _status_body);
        }
    }
}
