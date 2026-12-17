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
#ifndef CONFIG_PAGE_H
#define CONFIG_PAGE_H

#include <Arduino.h>
#include "page_style.h"

// ================================================================================================
// CONFIGURATION PAGE
// Static page; its script reads /config.json and sends the form to /config. Every change asks
// for the setting password once one is set; the check is the beacon's, the page only shows
// what it answered. Saving restarts the beacon, which stops emitting until the home position
// is set again: a ground operation.
// ================================================================================================

static const char CONFIG_PAGE_HTML[] PROGMEM = R"rawliteral(<!doctype html>
<html lang="fr">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Configuration - Balise BIADUD</title>
  )rawliteral" PAGE_STYLE R"rawliteral(
  <style>
    label { display: block; margin: 0.5rem 0 0.15rem; color: var(--muted); }
    input[type=text], input[type=password] { width: 100%; padding: 0.4rem; font: inherit; color: var(--text); background: var(--bg); border: 1px solid var(--line); border-radius: 0.3rem; }
    input[aria-invalid=true] { border-color: var(--bad); }
    input[readonly] { opacity: 0.6; }
    header { margin-bottom: 0.75rem; }
    /* Not on .check itself: a display set by a class would show the row while hidden */
    .check:not([hidden]) { display: flex; gap: 0.4rem; align-items: center; color: var(--text); }
    .prefix { font-family: ui-monospace, monospace; }
    .banner { padding: 0.6rem; border: 2px solid var(--warn); border-radius: 0.5rem; color: var(--warn); font-weight: bold; }
    button { margin-top: 0.75rem; padding: 0.6rem 1rem; font: inherit; font-weight: bold; color: var(--card); background: var(--text); border: 0; border-radius: 0.3rem; }
    button:disabled { opacity: 0.5; }
  </style>
</head>
<body>
  <header>
    <h1>Configuration</h1>
    <p class="note"><a href="/">Retour à l'état de la balise</a></p>
  </header>

  <p id="banner" class="banner" hidden>Aucun mot de passe de paramétrage : toute personne à portée peut modifier la balise. Posez-en un ci-dessous.</p>

  <form id="form" novalidate>
    <section id="auth" hidden>
      <h2>Mot de passe de paramétrage</h2>
      <label for="password">Mot de passe actuel</label>
      <input type="password" id="password" name="password" autocomplete="current-password" maxlength="10" required>
    </section>

    <section>
      <h2>Identifiant émis</h2>
      <p class="note"><strong class="warn">Avertissement :</strong> l'identifiant rattache la balise à son propriétaire. Après tout changement, déclarer le nouvel identifiant sur AlphaTango avant de voler. Le trigramme constructeur et le modèle restent fixes.</p>
      <label for="serial">Numéro de série, 24 caractères au plus (chiffres et lettres)</label>
      <p class="note">Identifiant : <span class="prefix" id="prefix">&ndash;</span><span class="prefix" id="preview">&ndash;</span></p>
      <input type="text" id="serial" name="serial" maxlength="24" autocapitalize="characters" autocomplete="off" spellcheck="false" aria-describedby="serial-note">
      <p id="serial-note" class="note">Complété par des zéros en tête. Vide : identifiant par défaut, tiré de l'adresse MAC.</p>
      <p id="serial-locked" class="note" hidden><strong class="warn">Modifiable seulement une fois un mot de passe de paramétrage posé</strong> : l'arrêté interdit qu'un tiers change l'identifiant.</p>
    </section>

    <section>
      <h2>Point d'accès</h2>
      <label for="ssid">Nom du réseau (SSID)</label>
      <input type="text" id="ssid" name="ssid" maxlength="32" autocomplete="off" spellcheck="false" aria-describedby="ssid-note">
      <p id="ssid-note" class="note">32 caractères au plus, sans accent. Vide : nom par défaut.</p>
      <label for="ip">Adresse de la balise</label>
      <input type="text" id="ip" name="ip" inputmode="decimal" autocomplete="off" spellcheck="false">
      <label for="mask">Masque de sous-réseau</label>
      <input type="text" id="mask" name="mask" inputmode="decimal" autocomplete="off" spellcheck="false">
      <p class="note">L'adresse de la balise sert aussi de passerelle. Après un changement, la page se trouve à la nouvelle adresse.</p>
    </section>

    <section>
      <h2>Coupure du portail</h2>
      <p class="note">Une fois coupé, le portail ne répond plus jusqu'au prochain démarrage : pages arrêtées, réseau caché, téléphones déconnectés. L'émission de la balise continue. Désactivée, la page reste joignable en vol, à portée du téléphone.</p>
      <label class="check"><input type="checkbox" id="cut_speed" name="cut_speed" value="1"> Couper au-dessus de 2 m/s (7 km/h), tenus 3 s</label>
      <label for="cut_delay">Couper après un délai, en minutes depuis la position de départ (0 à 60)</label>
      <input type="text" id="cut_delay" name="cut_delay" inputmode="numeric" maxlength="2" autocomplete="off" aria-describedby="cut-note">
      <p id="cut-note" class="note">Vide ou 0 : pas de coupure au délai. Le premier des deux réglages atteint coupe.</p>
    </section>

    <section>
      <h2>Changer le mot de passe de paramétrage</h2>
      <label for="new_password">Nouveau mot de passe, 8 à 10 caractères</label>
      <input type="password" id="new_password" name="new_password" autocomplete="new-password" maxlength="10">
      <label for="new_password2">Le répéter</label>
      <input type="password" id="new_password2" name="new_password2" autocomplete="new-password" maxlength="10">
      <label class="check" id="clear-row" hidden><input type="checkbox" id="clear_password" name="clear_password" value="1"> Supprimer le mot de passe</label>
      <p class="note">Vide : inchangé. Le mot de passe circule en clair sur le point d'accès ouvert. Oublié : reset usine (bouton tenu 3 s au démarrage).</p>
    </section>

    <section>
      <p class="note"><strong class="warn">Enregistrer redémarre la balise</strong> : elle cesse d'émettre jusqu'à la nouvelle position de départ. Ne jamais configurer en vol.</p>
      <button type="submit" id="save" disabled>Enregistrer et redémarrer</button>
      <p id="result" class="note" role="status"></p>
    </section>
  </form>

  <script>
    'use strict';
    const FIELDS = {
      password: 'Mot de passe actuel', new_password: 'Nouveau mot de passe', ssid: 'Nom du réseau',
      serial: 'Numéro de série', ip: 'Adresse de la balise', mask: 'Masque de sous-réseau',
      cut_delay: 'Délai de coupure'
    };
    const ERRORS = {
      wrong_password: 'mot de passe incorrect',
      mismatch: 'les deux saisies diffèrent',
      too_short: 'trop court',
      too_long: 'trop long',
      bad_char: 'caractère non admis',
      bad_address: 'adresse invalide',
      bad_mask: 'masque invalide (de 255.0.0.0 à 255.255.255.0)',
      not_a_host: "adresse du réseau ou de diffusion, pas d'un appareil",
      needs_password: "modifiable seulement une fois un mot de passe de paramétrage posé",
      out_of_range: 'hors de la plage admise (0 à 60)',
      wait: 'trop tôt après un essai manqué, réessayer dans quelques secondes'
    };
    const form = document.getElementById('form');
    const result = document.getElementById('result');
    let prefix = '';
    let defaultSerial = '';

    function say(text, cls) {
      result.textContent = text;
      result.className = 'note ' + (cls || '');
    }

    function preview() {
      const s = document.getElementById('serial').value.toUpperCase() || defaultSerial;
      document.getElementById('preview').textContent = s.length <= 24 ? s.padStart(24, '0') : s;
    }

    async function load() {
      try {
        const r = await fetch('/config.json', { cache: 'no-store' });
        if (!r.ok) { throw new Error('HTTP ' + r.status); }
        const c = await r.json();
        prefix = c.prefix;
        defaultSerial = c.dserial;
        document.getElementById('prefix').textContent = prefix;
        document.getElementById('serial').value = c.serial === c.dserial ? '' : c.serial;
        document.getElementById('serial').placeholder = c.dserial;
        document.getElementById('ssid').value = c.ssid === c.dssid ? '' : c.ssid;
        document.getElementById('ssid').placeholder = c.dssid;
        document.getElementById('ip').value = c.ip;
        document.getElementById('mask').value = c.mask;
        document.getElementById('cut_speed').checked = c.cutspd;
        document.getElementById('cut_delay').value = c.cutmin ? String(c.cutmin) : '';
        document.getElementById('banner').hidden = c.locked;
        document.getElementById('auth').hidden = !c.locked;
        document.getElementById('clear-row').hidden = !c.locked;
        // Read-only rather than disabled: the value is still sent, unchanged
        document.getElementById('serial').readOnly = !c.locked;
        document.getElementById('serial-locked').hidden = c.locked;
        document.getElementById('save').disabled = false;
        preview();
      } catch (e) {
        say('Balise injoignable : recharger la page.', 'bad');
      }
    }

    // The refusal is written under the field too: focus moves there, the page scrolls to it,
    // and the message at the bottom is out of sight
    function clearFieldErrors() {
      for (const el of form.querySelectorAll('[aria-invalid]')) { el.removeAttribute('aria-invalid'); }
      for (const el of form.querySelectorAll('.field-error')) { el.remove(); }
    }

    function showFieldError(el, text) {
      const p = document.createElement('p');
      p.id = el.id + '-error';
      p.className = 'note bad field-error';
      p.textContent = text;
      el.after(p);
      el.setAttribute('aria-invalid', 'true');
      el.setAttribute('aria-errormessage', p.id);
      el.focus();
      el.scrollIntoView({ block: 'center' });
    }

    form.addEventListener('input', (e) => {
      if (e.target.id === 'serial') { preview(); }
      if (e.target.hasAttribute('aria-invalid')) { clearFieldErrors(); }
    });

    form.addEventListener('submit', async (e) => {
      e.preventDefault();
      clearFieldErrors();
      const button = document.getElementById('save');
      button.disabled = true;
      say('Envoi…');
      try {
        const r = await fetch('/config', { method: 'POST', body: new URLSearchParams(new FormData(form)) });
        const a = await r.json();
        if (a.ok) {
          form.reset();
          say('Enregistré. La balise redémarre : se reconnecter à son réseau dans une vingtaine de secondes.', 'ok');
          return;
        }
        const text = (FIELDS[a.field] ? FIELDS[a.field] + ' : ' : '') + (ERRORS[a.error] || a.error) + '. Rien n’a été modifié.';
        say(text, 'bad');
        const el = document.getElementById(a.field);
        if (el) { showFieldError(el, text); }
      } catch (err) {
        say('Balise injoignable : rien ne prouve que le réglage soit enregistré.', 'bad');
      }
      button.disabled = false;
    });

    load();
  </script>
</body>
</html>
)rawliteral";

#endif // #ifndef CONFIG_PAGE_H
