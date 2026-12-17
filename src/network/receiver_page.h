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

#ifndef RECEIVER_PAGE_H
#define RECEIVER_PAGE_H

#include <Arduino.h>
#include "page_style.h"

// ================================================================================================
// RECEIVER PAGE
// Static page; its script polls /rx.json and sends the requests to /rx. Entering the receiver
// mode asks for the setting password, which must be set; leaving asks for nothing. The beacon
// decides and the page shows what it did. Values heard come from the air: written with
// textContent, never as HTML.
// ================================================================================================

static const char RECEIVER_PAGE_HTML[] PROGMEM = R"rawliteral(<!doctype html>
<html lang="fr">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Mode récepteur - Balise BIADUD</title>
  )rawliteral" PAGE_STYLE R"rawliteral(
  <style>
    label { display: block; margin: 0.5rem 0 0.15rem; color: var(--muted); }
    input[type=password] { width: 100%; padding: 0.4rem; font: inherit; color: var(--text); background: var(--bg); border: 1px solid var(--line); border-radius: 0.3rem; }
    header { margin-bottom: 0.75rem; }
    .banner { padding: 0.6rem; border: 2px solid var(--bad); border-radius: 0.5rem; color: var(--bad); font-weight: bold; }
    button { margin-top: 0.75rem; padding: 0.6rem 1rem; font: inherit; font-weight: bold; color: var(--card); background: var(--text); border: 0; border-radius: 0.3rem; }
    button:disabled { opacity: 0.5; }
    .beacon h3 { margin: 0 0 0.4rem; font-size: 1rem; font-family: ui-monospace, monospace; overflow-wrap: anywhere; }
  </style>
</head>
<body>
  <header>
    <h1>Mode récepteur</h1>
    <p class="note"><a href="/">Retour à l'état de la balise</a></p>
  </header>

  <p class="banner">En mode récepteur, la balise n'émet plus : jamais en vol. Retour en émetteur au bout de 5 minutes, ou dès qu'elle dépasse 2 m/s ou s'éloigne de plus de 10 m de l'altitude de départ.</p>

  <section>
    <h2>État</h2>
    <p id="state" class="state">Connexion&hellip;</p>
    <p id="outcome" class="note" role="status"></p>

    <form id="enter" hidden novalidate>
      <p id="needs" class="note warn" hidden>Disponible une fois un mot de passe de paramétrage posé, sur la <a href="/config">page de configuration</a> : arrêter l'émission ne doit pas être à la portée d'un tiers.</p>
      <div id="auth">
        <label for="password">Mot de passe de paramétrage</label>
        <input type="password" id="password" name="password" autocomplete="current-password" maxlength="10">
      </div>
      <button type="submit" id="enter-btn">Passer en mode récepteur</button>
    </form>

    <button type="button" id="leave" hidden>Revenir en émetteur</button>
  </section>

  <section>
    <h2>Balises voisines, canal 6</h2>
    <p id="empty" class="note">Aucune balise entendue.</p>
    <div id="list"></div>
    <p class="note">Une balise disparaît de la liste 60 s après sa dernière trame reçue. La liste se vide à chaque entrée en mode récepteur.</p>
  </section>

  <script>
    'use strict';
    const POLL_MS = 2000;
    const EXITS = {
      button: 'revenue en émetteur à la demande',
      timeout: 'revenue en émetteur au bout de 5 minutes',
      speed: 'revenue en émetteur : vitesse au-dessus de 2 m/s',
      height: 'revenue en émetteur : à plus de 10 m de l\'altitude de départ'
    };
    const REFUSALS = {
      speed: 'refusé : la balise se déplace à plus de 2 m/s',
      height: 'refusé : la balise est à plus de 10 m de l\'altitude de départ'
    };
    const ERRORS = {
      needs_password: 'aucun mot de passe de paramétrage posé',
      wrong_password: 'mot de passe incorrect',
      wait: 'trop tôt après un essai manqué, réessayer dans quelques secondes'
    };
    let waitSeq = -1;

    function put(el, text, cls) {
      el.textContent = text;
      el.className = cls || '';
    }

    function say(text, cls) { put(document.getElementById('outcome'), text, 'note ' + (cls || '')); }

    function deg(e5) { return (e5 / 1e5).toFixed(5) + '°'; }

    function clock(s) { return Math.floor(s / 60) + ' min ' + String(s % 60).padStart(2, '0') + ' s'; }

    function row(table, label, value) {
      const tr = document.createElement('tr');
      const th = document.createElement('th');
      th.scope = 'row';
      th.textContent = label;
      const td = document.createElement('td');
      td.textContent = value;
      tr.append(th, td);
      table.append(tr);
    }

    function beacon(b) {
      const s = document.createElement('section');
      s.className = 'beacon';
      const h = document.createElement('h3');
      h.textContent = b.id || '(identifiant absent)';
      const t = document.createElement('table');
      row(t, 'Niveau reçu', b.rssi + ' dBm');
      row(t, 'Dernière trame', 'il y a ' + b.age + ' s (' + b.frames + ' reçues)');
      row(t, 'Position', b.lat === null ? '–' : deg(b.lat) + ' / ' + deg(b.lon));
      row(t, 'Altitude', b.alt === null ? '–' : b.alt + ' m');
      row(t, 'Hauteur', b.h === null ? '–' : b.h + ' m');
      row(t, 'Vitesse', b.spd === null ? '–' : b.spd + ' m/s (' + Math.round(b.spd * 3.6) + ' km/h)');
      row(t, 'Route', b.hdg === null ? '–' : b.hdg + '°');
      row(t, 'Départ', b.hlat === null ? '–' : deg(b.hlat) + ' / ' + deg(b.hlon));
      row(t, 'Adresse', b.mac);
      s.append(h, t);
      return s;
    }

    function show(r) {
      const rx = r.mode === 'rx';
      put(document.getElementById('state'),
          rx ? 'Mode récepteur : la balise n’émet pas. Retour en émetteur dans ' + clock(r.left) : 'Mode émetteur : la balise émet normalement',
          'state ' + (rx ? 'bad' : 'ok'));
      document.getElementById('enter').hidden = rx;
      document.getElementById('leave').hidden = !rx;
      document.getElementById('needs').hidden = r.locked;
      document.getElementById('auth').hidden = !r.locked;
      document.getElementById('enter-btn').disabled = !r.locked;

      if (waitSeq >= 0 && r.seq > waitSeq) {
        waitSeq = -1;
        if (r.refused) { say(REFUSALS[r.refused] || r.refused, 'bad'); }
        else if (r.err) { say('Écoute impossible (erreur ' + r.err + ') : la balise reste émettrice.', 'bad'); }
        else if (rx) { say('Mode récepteur actif.', 'warn'); }
      } else if (!rx && r.last && waitSeq < 0) {
        say('Dernière sortie : ' + (EXITS[r.last] || r.last) + '.', 'note');
      }

      const list = document.getElementById('list');
      list.replaceChildren(...r.list.map(beacon));
      document.getElementById('empty').hidden = r.list.length > 0;
    }

    async function poll() {
      try {
        const res = await fetch('/rx.json', { cache: 'no-store' });
        if (!res.ok) { throw new Error('HTTP ' + res.status); }
        show(await res.json());
      } catch (e) {
        put(document.getElementById('state'), 'Balise injoignable', 'state bad');
      } finally {
        setTimeout(poll, POLL_MS);
      }
    }

    async function post(body) {
      const res = await fetch('/rx', { method: 'POST', body: new URLSearchParams(body) });
      return res.json();
    }

    document.getElementById('enter').addEventListener('submit', async (e) => {
      e.preventDefault();
      const button = document.getElementById('enter-btn');
      button.disabled = true;
      say('Envoi…');
      try {
        const state = await (await fetch('/rx.json', { cache: 'no-store' })).json();
        const a = await post({ action: 'enter', password: document.getElementById('password').value });
        if (a.ok) {
          waitSeq = state.seq;
          document.getElementById('password').value = '';
          say('Demande envoyée…');
        } else {
          say('Mot de passe : ' + (ERRORS[a.error] || a.error) + '.', 'bad');
        }
      } catch (err) {
        say('Balise injoignable.', 'bad');
      }
      button.disabled = false;
    });

    document.getElementById('leave').addEventListener('click', async () => {
      try {
        await post({ action: 'leave' });
        say('Retour en émetteur demandé…');
      } catch (err) {
        say('Balise injoignable : elle reviendra seule en émetteur au bout de 5 minutes.', 'bad');
      }
    });

    poll();
  </script>
</body>
</html>
)rawliteral";

#endif // #ifndef RECEIVER_PAGE_H
