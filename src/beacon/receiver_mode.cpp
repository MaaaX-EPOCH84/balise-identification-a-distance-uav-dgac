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

#include "receiver_mode.h"

#include <cmath>

ReceiverMode::Exit ReceiverMode::limitReached(const RxMotion& motion) {
    if (motion.live && motion.speed_mps > RX_MODE_SPEED_MPS) {
        return Exit::SPEED;
    }
    if (motion.live && motion.height_known && std::fabs(motion.height_m) > RX_MODE_HEIGHT_M) {
        return Exit::HEIGHT;
    }
    return Exit::NONE;
}

ReceiverMode::Refusal ReceiverMode::enter(uint32_t now_ms, const RxMotion& motion) {
    if (_active) {
        return Refusal::NONE;
    }
    switch (limitReached(motion)) {
        case Exit::SPEED:  return Refusal::SPEED;
        case Exit::HEIGHT: return Refusal::HEIGHT;
        default:           break;
    }
    _active = true;
    _start_ms = now_ms;
    return Refusal::NONE;
}

ReceiverMode::Exit ReceiverMode::update(uint32_t now_ms, const RxMotion& motion) {
    if (!_active) {
        return Exit::NONE;
    }
    // A single fast or high reading is enough: leaving is the safe side
    Exit exit = limitReached(motion);
    if (exit == Exit::NONE && now_ms - _start_ms >= RX_MODE_MAX_MS) {
        exit = Exit::TIMEOUT;
    }
    if (exit != Exit::NONE) {
        _active = false;
    }
    return exit;
}

ReceiverMode::Exit ReceiverMode::leave() {
    if (!_active) {
        return Exit::NONE;
    }
    _active = false;
    return Exit::BUTTON;
}

int32_t ReceiverMode::getRemainingS(uint32_t now_ms) const {
    if (!_active) {
        return -1;
    }
    const uint32_t elapsed_ms = now_ms - _start_ms;
    if (elapsed_ms >= RX_MODE_MAX_MS) {
        return 0;
    }
    return static_cast<int32_t>((RX_MODE_MAX_MS - elapsed_ms + 999) / 1000);
}

const char* ReceiverMode::exitName(Exit exit) {
    switch (exit) {
        case Exit::NONE:    return "";
        case Exit::BUTTON:  return "button";
        case Exit::TIMEOUT: return "timeout";
        case Exit::SPEED:   return "speed";
        case Exit::HEIGHT:  return "height";
    }
    return "?";
}

const char* ReceiverMode::refusalName(Refusal refusal) {
    switch (refusal) {
        case Refusal::NONE:   return "";
        case Refusal::SPEED:  return "speed";
        case Refusal::HEIGHT: return "height";
    }
    return "?";
}
