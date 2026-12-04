<div align="center">

# 🎯 Dart’O’Matic

**La cible de fléchettes qui compte toute seule.**

*Vision par ordinateur · Calibration · Reconstruction 3D*

![C](https://img.shields.io/badge/C-00599C?style=flat-square&logo=c&logoColor=white)
![C++](https://img.shields.io/badge/C%2B%2B-00599C?style=flat-square&logo=cplusplus&logoColor=white)
![OpenCV](https://img.shields.io/badge/OpenCV-5C3EE8?style=flat-square&logo=opencv&logoColor=white)
![Linux](https://img.shields.io/badge/Linux-20252B?style=flat-square&logo=linux&logoColor=white)
![Branch](https://img.shields.io/badge/branch-main-0F766E?style=flat-square)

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

**Vous êtes ici : `main`.** La démonstration web est une simulation pédagogique, distincte du logiciel embarqué.

> Cette branche contient le noyau vision historique : l’accéléromètre, le moteur de score et l’interface applicative sont documentés dans les branches spécialisées.

## Architecture

```mermaid
flowchart TD
    M["cam_manager — fork / exec"] --> C1["cam_process 2"]
    M --> C2["cam_process 4"]
    M --> C3["cam_process 6"]
    M --> C4["cam_process 8"]
    M --> R["cam_master"]
    C1 --> S["Socket UNIX datagramme"]
    C2 --> S
    C3 --> S
    C4 --> S
    S --> R
    Y["Calibration YAML"] --> R
    R --> T["Triangulation et sélection de paire"]
    T --> P["Point 3D et coordonnées polaires"]
    classDef core fill:#163c45,stroke:#39b5ab,color:#fff
    class M,R,T core
```

Chaque processus caméra utilise V4L2, demande un flux MJPG en 1280 × 720 et envoie ses observations au maître via `/tmp/dart_ipc.sock`. Le mode snapshot impose une pause de 100 ms entre cycles, sans garantir 10 images/s effectives.

## De l’image à l’impact

```mermaid
flowchart LR
    A["Images BGR"] --> B["Gris + CLAHE"]
    B --> C["Filtre bilatéral"]
    C --> D["Différence absolue"]
    D --> E["Seuillage et fermeture"]
    E --> F["Contour central"]
    F --> G["Ajustement de droite"]
    G --> H["Pointe en pixels"]
    classDef core fill:#163c45,stroke:#39b5ab,color:#fff
    class H core
```

Le détecteur compare deux images, filtre les contours trop horizontaux, ajuste l’axe de la fléchette avec `fitLine` puis sélectionne l’extrémité par projection sur cet axe. Les points éloignés de la droite et les petits contours sont rejetés.

### Géométrie multicaméra

- Calibration intrinsèque : matrice K et coefficients de distorsion.
- Calibration extrinsèque : rotation R et translation t via solvePnP.
- Matrice de projection : **P = K [R | t]**.
- Triangulation OpenCV à deux vues, DLT/SVD prévue pour trois vues ou plus dans le solveur.
- Raffinement numérique de type Levenberg–Marquardt implémenté dans le solveur ; cohérence des résidus et convergence à valider.
- Le maître compare les paires disponibles d’orientations différentes et retient celle de plus faible erreur moyenne de reprojection.

## Installation

```bash
sudo apt update
sudo apt install build-essential pkg-config libopencv-dev v4l-utils
make
```

Compiler depuis la racine du dépôt sous Linux (PC ou Raspberry Pi 64 bits). OpenCV est requis pour les modules de vision, malgré la détection optionnelle dans le Makefile. Les exécutables sont générés dans `bin/`. Une session graphique est nécessaire pour les outils OpenCV interactifs. Vérifier les périphériques avec `v4l2-ctl --list-devices`.

### Calibration et lancement

```bash
mkdir -p cam_param
./bin/run_calibration 4
./bin/run_calibration_extrinsic 4 cam_param/camera_params_4.yaml
```

Répéter pour les identifiants 2, 4, 6, 8. La calibration intrinsèque utilise un damier de 9 × 6 coins internes et des carrés de 19 mm. Adapter ces paramètres au damier réel. La calibration extrinsèque requiert des points de référence mesurés et cliqués dans l’ordre prévu par le code.

```bash
./bin/compute_relative cam_param/camera_extrinsics_4.yaml cam_param/camera_extrinsics_2.yaml cam_param/camera_extrinsics_r42.yaml
```

Générer les fichiers relatifs `camera_extrinsics_r4<ID>.yaml` attendus par le maître pour toutes les caméras, y compris la référence 4. Les fichiers de calibration sont ignorés par Git.

```bash
./bin/test_usb_camera
./bin/test_dart_detector
./bin/cam_manager
```

## Organisation du code

| Module | Responsabilité |
| --- | --- |
| [usb_camera.cpp](src/usb_camera.cpp) | Acquisition USB / V4L2 |
| [dart_detector.cpp](src/dart_detector.cpp) | Segmentation et localisation 2D |
| [calibration.cpp](src/calibration.cpp) | Intrinsèques |
| [extrinsic_calibration.cpp](src/extrinsic_calibration.cpp) | Pose caméra |
| [relative_extrinsics.cpp](src/relative_extrinsics.cpp) | Changement de repère |
| [triangulation_opencv.cpp](src/triangulation_opencv.cpp) | Reconstruction 3D |
| [triangulation_master.c](src/triangulation_master.c) | Fusion et sélection des vues |
| [example/](example/) | Exécutables de test et supervision |

```text
include/   Interfaces C/C++
src/       Implémentations
example/   Tests et programmes exécutables
makefile   Compilation
```

## Suite du projet

Le passage à une acquisition déclenchée par capteur est disponible sur [raspberry-dev](https://github.com/Ga1tS0c1ety/Dart_O_matic/tree/raspberry-dev). L’intégration du score et du jeu se trouve sur [app-dev](https://github.com/Ga1tS0c1ety/Dart_O_matic/tree/app-dev).

---

## Validation et limites

Les commandes et architectures sont documentées à partir des sources de cette branche. Les performances sur cible, la précision spatiale et la latence de bout en bout doivent être mesurées sur le montage réel. Aucun résultat de benchmark ni garantie temps réel dur n’est revendiqué. Les paramètres de calibration dépendent du montage ; vérifier le repère, les unités et l’orientation avant utilisation.

<div align="center">

**Dart’O’Matic — Vision, embarqué et intégration système**

[Portfolio technique](https://ga1ts0c1ety.github.io/) · [Démonstration](https://ga1ts0c1ety.github.io/#dartomatic) · [GitHub](https://github.com/Ga1tS0c1ety)

</div>
