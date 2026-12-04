<div align="center">

# 🎯 Dart’O’Matic

**La cible de fléchettes qui compte toute seule.**

*Raspberry Pi · Fusion capteurs · Acquisition événementielle*

![C](https://img.shields.io/badge/C-00599C?style=flat-square&logo=c&logoColor=white)
![C++](https://img.shields.io/badge/C%2B%2B-00599C?style=flat-square&logo=cplusplus&logoColor=white)
![OpenCV](https://img.shields.io/badge/OpenCV-5C3EE8?style=flat-square&logo=opencv&logoColor=white)
![Linux](https://img.shields.io/badge/Linux-20252B?style=flat-square&logo=linux&logoColor=white)
![Branch](https://img.shields.io/badge/branch-raspberry--dev-0F766E?style=flat-square)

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

**Vous êtes ici : `raspberry-dev`.** La démonstration web est une simulation pédagogique, distincte du logiciel embarqué.

> Cette branche ajoute le déclenchement physique par MPU6050 au noyau de vision. Le moteur de jeu et le bus applicatif sont intégrés dans app-dev.

## Architecture

```mermaid
flowchart TD
    A["MPU6050 — I2C"] --> B["Thread acquisition et énergie"]
    B -->|SIGUSR1| M["cam_master"]
    M -->|CMD_TRIGGER| C["4 processus caméra"]
    C --> D["Stabilisation post-impact"]
    D --> E["Différence avec image de référence"]
    E -->|u, v, camera_id| M
    M --> T["Triangulation et coordonnées polaires"]
    Y["Calibration YAML"] --> T
    classDef core fill:#163c45,stroke:#39b5ab,color:#fff
    class B,M,T core
```

### Détection vibratoire

| Paramètre | Valeur configurée |
| --- | --- |
| Capteur / bus | MPU6050, /dev/i2c-1, adresse 0x68 |
| Cadence cible de boucle | 2 000 Hz (pause nominale 500 µs) |
| Fenêtre d’énergie | 25 échantillons |
| Seuil d’énergie | 1,0 |
| Dépassements consécutifs | 3 |
| Verrouillage après impact | 100 ms |

Le signal exploite la norme de l’accélération et l’énergie des variations successives. Une moyenne glissante est également calculée. Le déclenchement repose sur l’énergie et génère un signal SIGUSR1. La fréquence effective et la fréquence de renouvellement des données du capteur ne sont pas démontrées par la constante FS_HZ.

### Synchronisation caméra

```mermaid
sequenceDiagram
    participant MPU
    participant Master
    participant Cam as cam_process
    MPU->>Master: SIGUSR1
    Master->>Cam: CMD_TRIGGER
    Cam->>Cam: Attendre stabilité image
    Cam->>Cam: Détecter la pointe
    Cam-->>Master: Observation 2D si valide
    Cam->>Cam: Actualiser la référence
    Master->>Master: Trianguler les vues disponibles
```

Les caméras restent ouvertes et établissent une référence après stabilisation (10 images stables au démarrage, 5 après déclenchement selon le code). L’IPC utilise des datagrammes UNIX : `/tmp/dart_cam_<id>.sock` et `/tmp/dart_master.sock`.

## Installation

```bash
sudo apt update
sudo apt install build-essential pkg-config libopencv-dev v4l-utils
make
```

Compiler depuis la racine du dépôt sous Linux (PC ou Raspberry Pi 64 bits). OpenCV est requis pour les modules de vision, malgré la détection optionnelle dans le Makefile. Les exécutables sont générés dans `bin/`. Une session graphique est nécessaire pour les outils OpenCV interactifs. Vérifier les périphériques avec `v4l2-ctl --list-devices`.

```bash
sudo apt install i2c-tools libi2c-dev
ls /dev/i2c-1
i2cdetect -y 1
```

Activer I2C sur le Raspberry Pi et vérifier les permissions d’accès aux caméras et au bus. Si l’édition de liens échoue sur pthread selon la distribution, ajouter le drapeau `-pthread` au Makefile local. Le montage doit être calibré avant de lancer le maître.

### Calibration

```bash
mkdir -p cam_param
./bin/run_calibration 0
./bin/run_calibration_extrinsic 0 cam_param/camera_params_0.yaml
```

Répéter pour les IDs **0, 2, 4, 6**. Vérifier les arguments et les points du dispositif de calibration dans les outils. Le maître charge `cam_param/camera_params_<id>.yaml` et `cam_param/camera_extrinsics_<id>.yaml`. Les fichiers extrinsèques présents à la racine sont des paramètres d’un montage antérieur, pas une calibration universelle. Un exemple ArUco et un fichier de correction sont également présents pour expérimentation.

```bash
./bin/cam_manager
```

Le journal `impact_log.csv` est écrit par le thread MPU ; le fichier versionné constitue une trace de développement et ne suffit pas à établir une précision ou une latence système.

## Organisation du code

| Module | Responsabilité |
| --- | --- |
| [mpu6050_thread.c](src/mpu6050_thread.c) | Acquisition I2C et détection vibratoire |
| [cam_master.c](example/cam_master.c) | Coordination des déclenchements |
| [cam_process.c](example/cam_process.c) | Capture, référence et observation |
| [cam_manager.c](example/cam_manager.c) | Supervision multiprocessus |
| [dart_detector.cpp](src/dart_detector.cpp) | Détection visuelle |
| [triangulation_master.c](src/triangulation_master.c) | Fusion géométrique |
| [example/](example/) | Calibration et essais |

## Points d’évolution

Association explicite des observations à un identifiant d’impact, gestion des délais et des observations tardives, découplage du score et de l’acquisition : ces axes sont traités dans la branche [app-dev](https://github.com/Ga1tS0c1ety/Dart_O_matic/tree/app-dev).

---

## Validation et limites

Les commandes et architectures sont documentées à partir des sources de cette branche. Les performances sur cible, la précision spatiale et la latence de bout en bout doivent être mesurées sur le montage réel. Aucun résultat de benchmark ni garantie temps réel dur n’est revendiqué. Les paramètres de calibration dépendent du montage ; vérifier le repère, les unités et l’orientation avant utilisation.

<div align="center">

**Dart’O’Matic — Vision, embarqué et intégration système**

[Portfolio technique](https://ga1ts0c1ety.github.io/) · [Démonstration](https://ga1ts0c1ety.github.io/#dartomatic) · [GitHub](https://github.com/Ga1tS0c1ety)

</div>
