<div align="center">

# 🎯 Dart’O’Matic

**La cible de fléchettes qui compte toute seule.**

*Middleware événementiel · Publish/Subscribe · Moteur de jeu*

![C](https://img.shields.io/badge/C-00599C?style=flat-square&logo=c&logoColor=white)
![C++](https://img.shields.io/badge/C%2B%2B-00599C?style=flat-square&logo=cplusplus&logoColor=white)
![OpenCV](https://img.shields.io/badge/OpenCV-5C3EE8?style=flat-square&logo=opencv&logoColor=white)
![Linux](https://img.shields.io/badge/Linux-20252B?style=flat-square&logo=linux&logoColor=white)
![Branch](https://img.shields.io/badge/branch-app--dev-0F766E?style=flat-square)

**École Centrale Lille · Projet d’intégration · 2025–2026**

[**▶ Essayer la démo interactive**](https://ga1ts0c1ety.github.io/#dartomatic) · [Architecture](#architecture) · [Installation](#installation) · [Code](#organisation-du-code)

</div>

---

## Le projet

Transformer une cible traditionnelle en un système intelligent qui détecte un lancer, localise la pointe par vision multicaméra et transmet le résultat à un moteur de jeu. Le projet associe informatique embarquée, traitement d’images, géométrie projective et architecture logicielle.

<table><tr><td align="center" width="33%"><h2>4</h2>caméras configurées</td><td align="center" width="33%"><h2>2+</h2>vues pour trianguler</td><td align="center" width="33%"><h2>3</h2>modes de jeu du projet global</td></tr></table>

### Explorer le dépôt

| Branche | Périmètre |
| --- | --- |
| [`main`](https://github.com/Ga1tS0c1ety/Dart_O_matic/tree/main) | Noyau vision et géométrie multicaméra |
| [`raspberry-dev`](https://github.com/Ga1tS0c1ety/Dart_O_matic/tree/raspberry-dev) | Acquisition événementielle, MPU6050 et intégration Raspberry Pi |
| [`app-dev`](https://github.com/Ga1tS0c1ety/Dart_O_matic/tree/app-dev) | Middleware RT, bus applicatif, scoring et moteur de jeu |

**Vous êtes ici : `app-dev`.** La démonstration web est une simulation pédagogique, distincte du logiciel embarqué.

> Cette branche contient l’intégration applicative C/C++ dans `dartomatic/`. Les sources historiques restent présentes à la racine. L’interface disponible dans le code est une interface terminal, non un serveur PHP.

## Architecture

```mermaid
flowchart TD
    A["MPU6050"] --> R["rt_main / Orchestrateur"]
    R -->|Trigger + impact_id| C["4 processus caméra"]
    C -->|Observations horodatées| G["Agrégateur"]
    G --> T["Triangulation"]
    T --> B["AppBus — broker"]
    B --> S["Scoring service"]
    S --> B
    B --> J["Game service"]
    J --> B
    B --> U["Menu et interface CLI"]
    U -->|Commandes| B
    F["Simulateur d’impacts"] -.-> B
    classDef core fill:#163c45,stroke:#39b5ab,color:#fff
    class R,G,T,B core
```

Le middleware sépare l’acquisition physique et la logique de jeu. L’IPC RT utilise des sockets UNIX datagramme ; le bus applicatif fournit un mécanisme publish/subscribe sur `/tmp/dart_appbus.sock`.

### Orchestration des impacts

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> ARMED: Impact accepté
    ARMED --> COOLDOWN: Bundle prêt ou expiration
    COOLDOWN --> IDLE: Délai écoulé
```

| Paramètre | Configuration dans rt_main |
| --- | --- |
| Caméras | 0, 2, 4, 6 |
| Observations minimales | 2 |
| Fenêtre d’agrégation | 800 ms |
| Cooldown | 250 ms |

Les commandes contiennent un identifiant d’impact et un timestamp ; les observations ajoutent l’identifiant caméra, les coordonnées image et une confiance. L’agrégateur associe les observations à un lancer, puis transmet un bundle à la triangulation. Ces valeurs sont des paramètres logiciels, pas des latences mesurées.

### Bus applicatif

| Topic | Fonction |
| --- | --- |
| `evt/impact/triangulated` | Position 3D et qualité |
| `evt/hit/scored` | Secteur, anneau et score |
| `evt/game/state` | État de la partie |
| `cmd/game/start` | Nouvelle partie |
| `cmd/game/undo` | Annuler le dernier lancer |
| `cmd/game/override_last` | Corriger le dernier lancer |
| `cmd/game/add_manual_hit` | Ajouter un lancer manuellement |
| `cmd/board/clear_confirmed` | Confirmer le retrait des fléchettes |

Exemple de message produit par le simulateur (valeurs illustratives) :

```json
{
  "impact_id": 1,
  "ts_us": 123456789,
  "x_mm": 12.3,
  "y_mm": -45.6,
  "z_mm": 3.2,
  "quality": 0.92
}
```

### Scoring et modes de jeu

Le service de score convertit les coordonnées en distance et angle, identifie le secteur et l’anneau puis publie le résultat. Les rayons configurés sont 6,35 mm (bullseye), 15,9 mm (bull extérieur), 99–107 mm (triple) et 162–170 mm (double).

| Mode | Fonctionnalités présentes dans le moteur |
| --- | --- |
| 301 / 501 | Décompte, tours de trois fléchettes et gestion de la fin de partie |
| Cricket | Marques sur 15–20 et bull, fermeture des cibles et score |
| Commun | Jusqu’à 4 joueurs, historique, corrections manuelles |

## Installation

Linux, compilateur C11/C++17, CMake 3.16+, OpenCV avec modules nécessaires à ArUco.

```bash
sudo apt update
sudo apt install build-essential cmake pkg-config libopencv-dev libopencv-contrib-dev
cd dartomatic
cmake -S . -B build
cmake --build build -j2
```

### Tester sans matériel

Depuis `dartomatic/`, lancer les commandes suivantes dans des terminaux séparés :

```bash
./build/appbusd
./build/scoring_service
./build/game_service
./build/ui_cli
./build/bridge_fake_impact 0.5
```

Démarrer une partie dans l’interface avant d’exploiter les impacts. Le simulateur publie des positions fictives à la fréquence demandée ; arrêter avec Ctrl+C. Les tests de logique RT sont également disponibles :

```bash
./build/rt_agg_test
./build/rt_orch_sim
```

### Exécution sur Raspberry Pi

Activer I2C, connecter les caméras et produire les calibrations à l’aide de `calib_intrinsic` et `calib_extrinsic_aruco`. Le middleware attend les fichiers dans `dartomatic/data/cam_param/` (intrinsèques et extrinsèques par identifiant). Adapter les paramètres au montage.

```bash
mkdir -p data/cam_param
bash scripts/run_ui.sh
```

Exécuter depuis `dartomatic/` pour respecter les chemins relatifs. Le script démarre le broker, les services, les caméras et le RT puis le menu ; il attend au moins deux caméras prêtes. Les journaux sont écrits dans `logs/`. Pour un lancement sans menu : `bash scripts/run_dev.sh`.

## Organisation du code

| Module | Responsabilité |
| --- | --- |
| [src/rt/](dartomatic/src/rt/) | Acquisition, orchestration, agrégation, pont applicatif |
| [src/vision/](dartomatic/src/vision/) | Capture, détection et géométrie |
| [src/appbus/](dartomatic/src/appbus/) | Broker et client |
| [scoring_service.c](dartomatic/src/services/scoring/scoring_service.c) | Conversion position → score |
| [game_service.c](dartomatic/src/services/game/game_service.c) | État et règles du jeu |
| [src/tools/](dartomatic/src/tools/) | CLI, simulateurs, calibration et debug |
| [include/ipc/](dartomatic/include/ipc/) | Contrats d’échange |
| [scripts/](dartomatic/scripts/) | Compilation et orchestration |

```text
dartomatic/
├── CMakeLists.txt
├── include/      Contrats et API
├── src/
│   ├── rt/       Middleware d’acquisition
│   ├── vision/   Traitement d’images
│   ├── appbus/   Communication événementielle
│   ├── services/ Score, jeu, calibration
│   └── tools/    Tests et interface terminal
└── scripts/      Lancement
```

---

## Validation et limites

Les commandes et architectures sont documentées à partir des sources de cette branche. Les performances sur cible, la précision spatiale et la latence de bout en bout doivent être mesurées sur le montage réel. Aucun résultat de benchmark ni garantie temps réel dur n’est revendiqué. Les paramètres de calibration dépendent du montage ; vérifier le repère, les unités et l’orientation avant utilisation.

<div align="center">

**Dart’O’Matic — Vision, embarqué et intégration système**

[Portfolio technique](https://ga1ts0c1ety.github.io/) · [Démonstration](https://ga1ts0c1ety.github.io/#dartomatic) · [GitHub](https://github.com/Ga1tS0c1ety)

</div>
