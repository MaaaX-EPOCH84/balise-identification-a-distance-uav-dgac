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
#ifndef PAGE_STYLE_H
#define PAGE_STYLE_H

// ================================================================================================
// PAGE STYLE
// Shared by the status and configuration pages, as a string literal so that each page stays a
// single PROGMEM literal. Dark theme follows the phone.
// ================================================================================================

// Ordinary literals: a raw string cannot span the lines of a macro
#define PAGE_STYLE \
    "<style>\n" \
    "    *, *::before, *::after { box-sizing: border-box; }\n" \
    "    [hidden] { display: none; }\n" \
    "    :root { --bg: #f4f6f8; --card: #ffffff; --text: #1b1f24; --muted: #5b6672; --ok: #1e7d32; --warn: #b26a00; --bad: #b3261e; --line: #d9dee3; }\n" \
    "    @media (prefers-color-scheme: dark) {\n" \
    "      :root { --bg: #15181c; --card: #1f2329; --text: #e8eaed; --muted: #9aa4ae; --ok: #66bb6a; --warn: #ffb74d; --bad: #ef9a9a; --line: #343a42; }\n" \
    "    }\n" \
    "    body { margin: 0; padding: 0.75rem; background: var(--bg); color: var(--text); font: 1rem/1.4 system-ui, sans-serif; }\n" \
    "    h1 { margin: 0 0 0.25rem; font-size: 1.3rem; }\n" \
    "    h2 { margin: 0 0 0.5rem; font-size: 1rem; color: var(--muted); }\n" \
    "    section { margin: 0 0 0.75rem; padding: 0.75rem; background: var(--card); border: 1px solid var(--line); border-radius: 0.5rem; }\n" \
    "    table { width: 100%; border-collapse: collapse; }\n" \
    "    th, td { padding: 0.2rem 0; text-align: left; vertical-align: top; }\n" \
    "    th { width: 45%; color: var(--muted); font-weight: normal; }\n" \
    "    td { font-variant-numeric: tabular-nums; overflow-wrap: anywhere; }\n" \
    "    a { color: inherit; }\n" \
    "    .state { font-size: 1.1rem; font-weight: bold; }\n" \
    "    /* Before the colour classes: on a note, they must win */\n" \
    "    .note { margin: 0.4rem 0 0; color: var(--muted); font-size: 0.85rem; }\n" \
    "    .ok { color: var(--ok); }\n" \
    "    .warn { color: var(--warn); }\n" \
    "    .bad { color: var(--bad); }\n" \
    "  </style>\n"

#endif // #ifndef PAGE_STYLE_H
