# Balise_Identification_A_Distance_UAV_DGAC

Balise d'Identification à distance pour UAV (DGAC), GPS Tracker

## **EN DÉVELOPPEMENT, JAMAIS ÉPROUVÉE EN VOL**

/!\ La balise émet une trame conforme à l'arrêté du 27 décembre 2019 sur banc et en marche à pied, mais elle n'a encore jamais volé. À utiliser en connaissance de cause.

## **ENVIRONNEMENT DE DEVELOPPEMENT**

VSCode (Microsoft) et PlatformIO.

Personnellement je préfèrerai utiliser VSCodium (version libre et sans télémtrie de VSCode) mais PlatformIO a une incompatibilité notoire avec VSCodium. Il semble toutefois possible de contourner le problème mais je n'ai pas encore eu le temps de me pencher sur le problème.

## **NOTICE D'UTILISATION**

### Ce que fait la balise

Signalement électronique obligatoire pour tout aéronef sans personne à bord de 800 g ou plus (arrêté du 27 décembre 2019). La balise émet sur le **canal WiFi 6**, au plus toutes les 3 secondes ou tous les 30 mètres : identifiant, position, altitude, hauteur au-dessus du point de départ, vitesse, route, position de départ.

Elle émet **sans interruption** dès que sa position de départ est posée, jusqu'à ce qu'on l'éteigne. Si le GPS perd sa position, elle continue d'émettre la dernière position connue, vitesse à zéro. Une batterie faible est signalée, jamais sanctionnée par l'arrêt de l'émission.

La balise compte dans la masse du drone : l'assemblage pèse de l'ordre de 50 à 60 g.

La balise déclare le pays **FR** (canaux 1 à 13) et règle sa puissance à **16,5 dBm** en sortie de la puce, soit environ 19,5 dBm rayonnés avec l'antenne fournie, annoncée à 3 dBi : sous la limite de 100 mW (20 dBm) de la recommandation ERC 70-03, qui s'entend antenne comprise. Une autre antenne change ce calcul.

### Montage

[![Schéma du montage](img/schema_montage.svg)](img/schema_montage.svg)

Cliquer sur le schéma pour l'ouvrir en grand.

| Élément | Référence | Rôle |
|---|---|---|
| Carte | ESP32-C3 DevKitM-1, antenne WiFi externe | Calcul et émission |
| GPS | Beitian BN-180 (u-blox M8030) | Position, sur UART1 |
| Cellule | Li-ion 803040, 3,7 V, 1000 mAh, avec sa carte de protection | Énergie, ~6 h 30 d'émission |
| Chargeur | Module MCP73871 | Charge à 500 mA, surveillance de température par une NTC contre la cellule |
| Régulateur | Module XL63020 (buck-boost) | 3,3 V stables sur toute la décharge de la cellule |

Brochage de l'ESP32-C3 : GPIO0 ← TX du GPS, GPIO1 → RX du GPS, GPIO2 bouton de reset usine, GPIO3 mesure de la cellule, GPIO6 LED jaune, GPIO8 LED verte.

Trois points du montage à ne pas défaire :

- **Le rail 3,3 V arrive sur la broche `3V3` de la carte, jamais sur `5V`.**
- **Antenne GPS vers le ciel**, sans rien de métallique au-dessus : la poche de la cellule est en aluminium.
- **Boîtier sans fibre de carbone** et peinture non métallique : le carbone et les paillettes d'aluminium étouffent le GPS et l'émission.

### Avant de voler

1. **Brancher l'antenne WiFi avant toute mise sous tension.** Émettre sans antenne use l'étage de puissance.
2. Vérifier que l'USB de la carte ESP32-C3 est débranché.
3. Basculer l'interrupteur sur marche. La LED rouge s'allume, puis la verte et la jaune ensemble pendant une seconde : c'est le test des LED.
4. Attendre que la **verte soit fixe**.

**Ne pas décoller tant que la verte n'est pas fixe.** Avant, la balise n'émet pas, ou n'émet pas encore une position vivante.

En pratique : la jaune clignote vite pendant la recherche des satellites, puis la verte clignote vite pendant que la position se stabilise (environ 10 secondes, une minute au plus), et passe au fixe quand la balise émet. Ciel dégagé, compter une à quelques minutes ; à l'intérieur, le GPS peut ne jamais trouver sa position.

### Les LED

La **verte** dit ce qui est émis, la **jaune** ce qui ne va pas. Les deux sont indépendantes.

| LED | Éteinte | Clignotement lent | Clignotement rapide | Fixe | Court-court-long |
|---|---|---|---|---|---|
| **Verte** | N'émet pas (pas encore de position, ou WiFi perdu) | Émet la **dernière position connue**, vitesse à zéro : GPS sans position ou muet | Position trouvée, en cours de stabilisation | **Émet la position en direct** | — |
| **Jaune** | Rien à signaler | Démarrage, en attente du GPS | Recherche des satellites | **GPS muet** (plus aucune donnée depuis 5 s) ou **WiFi perdu** | **Batterie faible**, prioritaire sur tout le reste |
| **Rouge** | Hors tension, ou régulateur en panne | — | — | Sous tension | — |

La rouge est câblée directement sur l'alimentation : elle reste allumée même si le programme est planté.

Lent : une seconde allumée, une seconde éteinte. Rapide : 0,2 seconde allumée, 0,2 seconde éteinte.

### Batterie

- **Autonomie mesurée : 6 h 30** d'émission, de la charge complète à la coupure.
- **Batterie faible** : la jaune passe en court-court-long quand la cellule reste 30 secondes sous 3,28 V. Il reste alors **environ 10 minutes** avant la coupure : **se poser**. La balise continue d'émettre jusqu'au bout. L'alerte cesse au-dessus de 3,43 V.
- La coupure finale est faite par la carte de protection de la cellule. Elle se réarme au prochain branchement du chargeur.

### Recharge

- **Recharger interrupteur sur arrêt**, par l'USB-C du chargeur MCP73871 : environ **5 h 40** depuis une cellule vide.
- Chargeur branché **interrupteur sur marche** : la balise est alimentée, mais la cellule ne se recharge pas.
- Les trois LED du chargeur donnent son état : `PG` secteur présent, `STAT1` en charge, `STAT2` charge terminée.
- La charge ne se fait qu'entre +6 et +42 °C environ (sonde contre la cellule) : hors de cette plage, elle est suspendue.
- **Uniquement un chargeur 5 V.** Ne jamais lancer de test de charge rapide (USB PD) d'un testeur USB avec le chargeur branché : il négocie jusqu'à 20 V, et le MCP73871 n'admet pas plus de 7 V. Un module a été détruit ainsi.

### USB de la carte ESP32-C3 : flashage et port série

- **Déconseillé : brancher l'USB de la carte avec l'interrupteur sur marche.** Le régulateur de la carte et celui de la balise se retrouveraient face à face sur le rail 3,3 V. Interrupteur sur arrêt, la carte est alimentée par son USB.
- **Choix de conception : aucune protection n'est ajoutée contre ce cas**, pour ne pas augmenter la consommation, et parce qu'un bouchon ferme cet USB dans le boîtier. Il s'ôte pour flasher, interrupteur sur arrêt.
- Pistes pour qui voudrait s'en protéger :
  - **« Diode idéale » sur la sortie du XL63020**, circuit dédié (LM66100 par exemple) ou MOSFET P et son pilote : quelques millivolts de chute, et plus aucun courant ne remonte vers le régulateur. La piste la plus propre.
  - **Diode Schottky en série sur la sortie du XL63020** : la plus simple, mais elle fait chuter le rail de 0,25 à 0,4 V selon le courant. Il faut remonter la consigne du régulateur, et le rail varie avec les pics d'émission.
  - **XL63020 réglé sur 5 V, relié par une Schottky à la broche `5V` de la carte**, en OU avec l'USB : c'est alors la carte qui fait le 3,3 V. Robuste, mais le passage par 5 V coûte environ un tiers de l'énergie, soit de l'ordre de deux heures d'autonomie.
- Flashage : `pio run -e esp32-c3 -t upload --upload-port <port>`. L'environnement `esp32-c3-telemetrie` est un outil de banc : **ne jamais voler avec**.
- Port série à 115200 bauds. La balise y écrit son état toutes les 5 secondes.

### Identifiant de la balise

L'identifiant s'affiche sur le port série au démarrage, et sur la page d'état. Il compte 30 caractères : `000` (construction amateur), `MB1` (modèle), puis douze zéros et l'adresse MAC de la carte, qui le rend unique.

**Déclarer cet identifiant sur AlphaTango avant de voler** : c'est ce qui rattache la balise à son propriétaire. Changer de carte change l'identifiant, à redéclarer, tout comme le modifier sur la page de configuration.

### Page d'état

La balise ouvre un point d'accès WiFi **`BIADUD_<adresse MAC>`**, ouvert, sans mot de passe. C'est un portail captif : à la connexion, le téléphone propose de se connecter au réseau, et accepter ouvre la page d'état, sans adresse à saisir. La page reste aussi joignable à l'adresse **`http://8.8.4.4/`**, depuis n'importe quel navigateur.

Le téléphone sait que la balise n'a pas Internet et garde ses données mobiles pour le reste. Sur iPhone, fermer la fenêtre du portail par « Annuler » déconnecte de la balise : la laisser ouverte pour suivre la page. Éprouvé sur Android ; sur iPhone et Windows : non éprouvé.

La page se rafraîchit toutes les 3 secondes : champs de la dernière trame émise, état du GPS, cadence d'émission, tension et charge de la cellule, temps restant, santé de la cellule, vitesse et hauteur maximales. Elle est en lecture seule. Elle montre ce que la balise prépare d'émettre ; elle ne remplace pas un récepteur pour vérifier la conformité.

### Page de configuration

Le lien « Configuration de la balise », en bas de la page d'état, ouvre la page de configuration (`/config`) :

- **numéro de série** : les 24 derniers caractères de l'identifiant, chiffres et lettres, complétés par des zéros en tête ; vide, l'identifiant par défaut. `000` et `MB1` restent fixes. **Modifiable seulement une fois un mot de passe de paramétrage posé** (l'arrêté interdit qu'un tiers change l'identifiant), et **tout changement est à déclarer sur AlphaTango avant de voler** ;
- **nom du réseau** : 32 caractères au plus, sans accent ; vide, `BIADUD_<adresse MAC>` ;
- **adresse de la balise et masque** : l'adresse sert aussi de passerelle ; après un changement, la page se trouve à la nouvelle adresse ;
- **coupure du portail**, voir ci-dessous ;
- **mot de passe de paramétrage** : 8 à 10 caractères.

**Enregistrer redémarre la balise**, qui cesse d'émettre jusqu'à la nouvelle position de départ : ne jamais configurer en vol. Une valeur refusée ne change rien, même aux autres champs.

Le mot de passe de paramétrage protège cette page, pas la connexion ni la page d'état. Il est vide à la livraison et après un reset usine : la configuration est alors libre, identifiant excepté, et la page le rappelle par un bandeau. Une fois posé, chaque enregistrement le demande ; après un essai manqué, il faut attendre 3 secondes. **Il circule en clair** sur le point d'accès ouvert : quelqu'un à portée qui écoute le WiFi peut le lire. Oublié, seul un reset usine le retire.

**Coupure du portail**, désactivée à la livraison : la page reste alors joignable en vol, à portée du téléphone. Deux réglages indépendants, le premier atteint coupe : au-dessus de 2 m/s (7 km/h) tenus 3 secondes, avec un fix, et un délai de 1 à 60 minutes compté depuis la position de départ. Une fois coupé, jusqu'au prochain démarrage, les pages ne répondent plus, le réseau est caché et les téléphones sont déconnectés ; **l'émission de la balise continue**. La page d'état montre la coupure armée et le temps qui reste avant le délai. Attention : avec la coupure à la vitesse, un trajet en voiture balise allumée coupe le portail avant d'arriver au terrain.

### Mode récepteur

Le lien « Mode récepteur : balises voisines », en bas de la page d'état, ouvre la page `/rx` : la balise écoute le canal 6 et liste les balises voisines (identifiant, niveau reçu, position, altitude, hauteur, vitesse, route et position de départ). Utile pour vérifier au sol qu'une autre balise émet.

**En mode récepteur, la balise n'émet plus. Jamais en vol.** Une seule radio : elle ne peut pas émettre et écouter à la fois, et rien n'écoute pendant le fonctionnement normal. Garde-fous :

- le bouton « Passer en mode récepteur » n'est disponible qu'**une fois un mot de passe de paramétrage posé**, et le demande à chaque fois ; il n'est jamais mémorisé, et le mode ne survit pas à un redémarrage ;
- l'entrée est **refusée** si la balise, sur une position vivante, se déplace à plus de 2 m/s ou se trouve à plus de 10 m de l'altitude de départ ;
- retour automatique en émetteur au bout de **5 minutes**, dès qu'elle dépasse **2 m/s**, ou dès qu'elle s'écarte de plus de **10 m** de l'altitude de départ ;
- le bouton « Revenir en émetteur » rend l'émission aussitôt, sans mot de passe ;
- en mode récepteur, la verte est éteinte et la page d'état affiche que la balise n'émet pas.

Une balise disparaît de la liste 60 s après sa dernière trame, et la liste se vide à chaque entrée dans le mode. Le journal garde l'entrée et la sortie, avec la cause. Le seuil de 10 m est dans le bruit vertical du GPS : un refus à l'arrêt reste possible, rarement.

### Journal d'événements

La balise garde en mémoire ses 64 derniers événements, coupures d'alimentation comprises : démarrage et sa cause, position trouvée et perdue, GPS muet et revenu, WiFi perdu et revenu, batterie faible, coupure du portail et sa cause. Il s'affiche sur le port série à chaque démarrage, du plus ancien au plus récent.

Une coupure par l'interrupteur et une coupure par la protection de la cellule se lisent de la même façon (`reset=POWERON`) : c'est ce qui précède qui les distingue, une alerte de batterie faible par exemple.

### Reset usine

1. Tenir le bouton appuyé et mettre la balise sous tension.
2. Environ une seconde après, la verte et la jaune clignotent très vite, en alternance : garder le bouton appuyé.
3. Au bout de 3 secondes, les deux restent allumées une seconde : le reset est fait, le bouton peut être relâché. La balise démarre ensuite normalement.

Relâché avant les 3 secondes, le reset est annulé et la balise démarre avec ses réglages. Les réglages reviennent à leurs valeurs d'origine, mot de passe de paramétrage vide compris ; l'identifiant reprend celui tiré de l'adresse MAC de la carte, qu'il ait été modifié ou non.
