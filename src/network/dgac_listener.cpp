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

#include "dgac_listener.h"

#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

DgacListener dgacListener;

volatile uint32_t DgacListener::_captured = 0;
volatile uint32_t DgacListener::_dropped = 0;

static QueueHandle_t s_queue = nullptr;

bool DgacListener::begin() {
    if (!s_queue) {
        s_queue = xQueueCreate(DGAC_LISTENER_QUEUE, sizeof(DgacCapture));
    }
    return s_queue != nullptr;
}

void DgacListener::onPacket(void* buffer, wifi_promiscuous_pkt_type_t type) {
    if (type != WIFI_PKT_MGMT || !s_queue) {
        return;
    }
    const wifi_promiscuous_pkt_t* packet = static_cast<const wifi_promiscuous_pkt_t*>(buffer);
    const int length = static_cast<int>(packet->rx_ctrl.sig_len) - 4;   // Without FCS
    if (length <= 0) {
        return;
    }
    const uint8_t* payload = nullptr;
    uint8_t payload_length = 0;
    const uint8_t* source = nullptr;
    if (!DroneIdDecoder::findElement(packet->payload, static_cast<size_t>(length), &payload,
                                     &payload_length, &source)) {
        return;
    }
    DgacCapture capture;
    memcpy(capture.mac, source, sizeof(capture.mac));
    capture.rssi = static_cast<int8_t>(packet->rx_ctrl.rssi);
    capture.length = payload_length <= sizeof(capture.payload) ? payload_length : sizeof(capture.payload);
    memcpy(capture.payload, payload, capture.length);
    // The WiFi task must not wait: a full queue drops the frame
    if (xQueueSend(s_queue, &capture, 0) == pdTRUE) {
        _captured = _captured + 1;
    } else {
        _dropped = _dropped + 1;
    }
}

int DgacListener::start() {
    if (_running) {
        return ESP_OK;
    }
    if (!begin()) {
        return ESP_ERR_NO_MEM;
    }
    wifi_promiscuous_filter_t filter = {};
    filter.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT;
    esp_err_t err = esp_wifi_set_promiscuous_filter(&filter);
    if (err == ESP_OK) {
        err = esp_wifi_set_promiscuous_rx_cb(&DgacListener::onPacket);
    }
    if (err == ESP_OK) {
        err = esp_wifi_set_promiscuous(true);
    }
    _running = err == ESP_OK;
    return err;
}

int DgacListener::stop() {
    if (!_running) {
        return ESP_OK;
    }
    const esp_err_t err = esp_wifi_set_promiscuous(false);
    _running = false;
    if (s_queue) {
        xQueueReset(s_queue);
    }
    return err;
}

bool DgacListener::receive(DgacCapture& capture) {
    return s_queue && xQueueReceive(s_queue, &capture, 0) == pdTRUE;
}
