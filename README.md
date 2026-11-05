# SDV distributed pipeline

Pipeline distribué Software-Defined Vehicle simulé dans Webots, avec
abstraction gateway et stack KUKSA Databroker (VSS).

```text
                    Conduite (contrôle temps réel)
Webots (sdv_vehicle)
   |  UDP 6000/6001/6002/6003/6004 + feedback 6011
   v
ECU3 ADAS --gRPC--> HCP orchestrateur --gRPC--> ECU1 --UDP 6010--> Webots

                    Body (confort)
App --gRPC 50054--> ECU4 --UDP 6010 (magic body)--> Webots

                    Télémétrie / abstraction
ECU1/ECU2/ECU3/ECU4/DM --gRPC 50051--> Abstraction Gateway --> KUKSA Databroker (:55555)
ECU3 raw frames        --gRPC 50051--> Gateway (monitoring) --> apps GUI (stream)

                    Monitoring web
KUKSA Databroker (val.v2) --gRPC--┐
                                  ├--> apps/sdv_dashboard_bridge.py --WS 8765--> navigateur
Gateway MonitoringStream --gRPC---┘     (scalaires + caméra + LiDAR)
```

## Arborescence

```text
sdv-kuksa/
├── apps/                       Applications clientes (consommatrices)
│   ├── read_speed.py           Lecture basique (Vehicle.Speed, Yaw)
│   ├── read_all_values.py      Lecture curses de tous les signaux VSS
│   ├── monitoring_system_app.py GUI 4 tabs (Dynamics/Powertrain/Body/ADAS)
│   ├── sdv_dashboard_bridge.py  Bridge WebSocket :8765 (KUKSA val.v2 + MonitoringStream)
│   ├── sdv_monitoring_dashboard.html Dashboard web temps réel (canvas)
│   └── pub_get_speed.py        Publie/lit Vehicle.Speed via KUKSA Databroker
├── common/                     Code partagé entre tous les processus
│   ├── sdv_protocol.py         Structures UDP, tailles et pack/unpack
│   ├── telemetry.py            Éditeur gRPC asynchrone de télémétrie
│   ├── sdv_pb2.py              Messages protobuf générés
│   └── sdv_pb2_grpc.py         Stubs gRPC générés
├── coprocessors/
│   ├── dynamics/ecu1_dynamics.py       ECU1 : commande véhicule -> UDP 6010
│   ├── powertrain/ecu2_powertrain.py   ECU2 : moteur/transmission (monitoring)
│   ├── adas_sensors/ecu3_adas.py       ECU3 : caméra, LiDAR, radar -> perception
│   └── body/ecu4_body.py               ECU4 : feux/essuie-glaces + gRPC body
├── gateway/abstraction_gateway.py      Normalisation VSS + monitoring stream
├── hcp/hcp_orchestre.py                Orchestrateur HCP + servicer KUKSA val.v2
├── proto/sdv.proto                     Contrat protobuf
├── tests/
│   ├── test_protocol.py                Vérifie les structures UDP
│   └── test_decision_logic.py          Vérifie la logique HCP vs contrôleur C
├── webots/
│   ├── controllers/sdv_vehicle/        Contrôleur C edge (I/O Webots + lockstep)
│   |                                   + gestion des commandes body
│   ├── controllers/autonomous_vehicle/ Référence C instrumentée (comparaison)
│   └── worlds/city_original_dist.wbt   Monde du pipeline distribué
├── vss/vss.json                        Métadonnées VSS du Databroker
├── kuksa-databroker/                   Sources et donnée VSS officielles
├── bin/databroker                      Binaire KUKSA Databroker
├── docker/                             Configuration Databroker
├── docs/                               Documentation KUKSA et Webots
└── scripts/                            Scripts utilitaires
```

## Rôle des fichiers principaux

- `webots/controllers/sdv_vehicle/sdv_vehicle.c` : unique interface avec
  Webots. Compresse la caméra en JPEG avant l'UDP (qualité via
  `SDV_CAMERA_JPEG_QUALITY`), envoie capteurs, reçoit les commandes ECU1
  (driving) et ECU4 (body) sur UDP 6010 (magic distinct) et applique
  steering/speed/brake + feux / essuie-glaces dans le même pas de simulation
  (lockstep). `ecu_bus.c` fournit le bus UDP fragmenté et l'encodeur JPEG
  (`libjpeg`, 4:4:4).
- `coprocessors/adas_sensors/ecu3_adas.py` : perception caméra (ligne
  jaune), LiDAR (obstacle), radar ; envoie au HCP et publie la télémétrie
  ADAS. Les frames brutes (caméra + LiDAR) sont streamées en monitoring
  vers le gateway (`MonitoringIngest`, géré par `--raw-rate`).
- `hcp/hcp_orchestre.py` : orchestrateur HCP. Décision de conduite (PID de
  ligne, arrêt/évitement obstacle) vers ECU1, exécution des commandes body
  vers ECU4 (`BodyCommandService`), et serveur KUKSA `val.v2` local
  (`PublishValue`/`Actuate`/`GetValue`).
- `coprocessors/dynamics/ecu1_dynamics.py` : validation/clamp final de la
  commande, envoi UDP à Webots et télémétrie dynamique.
- `coprocessors/body/ecu4_body.py` : getter/setter body, gRPC
  `BodyCommandService` (port 50054) et télémétrie body sur changement avec
  heartbeat 1 Hz.
- `gateway/abstraction_gateway.py` : normalise la télémétrie des quatre
  ECU/DM en signaux VSS et les publie dans KUKSA Databroker (`DatabrokerPublisher`,
  10 Hz par défaut). Elargit aussi un stream gRPC `MonitoringStream` qui
  pousse les RawBundle (caméra + LiDAR) aux apps monitoring.
- `coprocessors/powertrain/ecu2_powertrain.py` : télémétrie moteur /
  transmission à 10 Hz.
- `common/telemetry.py` : publication asynchrone hors du chemin de contrôle ;
  une gateway lente ne fait perdre que l'échantillon le plus ancien.
- `apps/monitoring_system_app.py` : GUI Tkinter avec 4 tabs (Dynamics,
  Powertrain, Body, ADAS). Les signaux sont lus en batch via KUKSA `val.v2`,
  l'onglet ADAS affiche en direct la caméra frontale et la vue LiDAR
  (matplotlib, style identique à l'UI ECU3).
- `apps/sdv_dashboard_bridge.py` : bridge WebSocket (RFC 6455) pour le
  dashboard web. Il lit les signaux VSS du KUKSA Databroker (`val.v2`,
  `GetValues` en batch avec fallback signal par signal) et relaie la caméra
  frontale (JPEG base64) et le LiDAR (`float32` avec NaN préservés) du
  `MonitoringStream` du gateway. Chaque signal est publié sous son chemin VSS
  et sous l'alias attendu par le dashboard (`speed`, `rpm`, `gear`, `dFL`, …).
- `apps/sdv_monitoring_dashboard.html` : dashboard web autonome (HTML/CSS/JS,
  canvas) : vue véhicule, jauges, pédales, caméra frontale et vue LiDAR. Se
  connecte au bridge sur `ws://127.0.0.1:8765` et bascule sur une simulation
  locale si le bridge n'est pas joignable.

## Signaux VSS exposés par la gateway

- Dynamics : `Vehicle.Speed`, `Vehicle.AngularVelocity.{Roll,Pitch,Yaw}`
- Powertrain : `Vehicle.Powertrain.CombustionEngine.{Speed,Torque}` (uint32),
  `Vehicle.Powertrain.Transmission.SelectedGear`,
  `Vehicle.Chassis.Axle.Row{1,2}.Wheel.{Left,Right}.Speed`,
  `Vehicle.Chassis.{Accelerator,Brake}.PedalPosition`
- ADAS : `Vehicle.ADAS.LaneDepartureDetection.IsWarning`
- Body : `Vehicle.Body.Lights.Beam.Low.IsOn`,
  `Vehicle.Body.Lights.Fog.Front.IsOn`,
  `Vehicle.Body.Lights.Hazard.IsSignaling`,
  `Vehicle.Body.Lights.DirectionIndicator.{Left,Right}.IsSignaling`,
  `Vehicle.Body.Windshield.Front.Wiping.Mode` (OFF/SLOW/MEDIUM/FAST)
- Décision : `Vehicle.Chassis.SteeringWheel.Angle`,
  `Vehicle.ADAS.CruiseControl.SpeedSet`, `Vehicle.ADAS.IsEngaged`

## Ports

| Composant            | Port               |
|----------------------|--------------------|
| HCP orchestrateur    | TCP 50052          |
| ECU1 (driving)       | TCP 50053          |
| ECU4 (body gRPC)     | TCP 50054          |
| Abstraction Gateway  | TCP 50051          |
| KUKSA Databroker     | TCP 55555          |
| Bridge WebSocket     | TCP 8765           |
| Dashboard HTTP       | TCP 8000 (optionnel)|
| UDP contrôle driving | 6010 (magic drive) |
| UDP contrôle body    | 6010 (magic body)  |
| UDP télémétrie Webots| 6000-6005 + 6011   |

## Mode de conduite actuel

La version actuelle fonctionne en **cruise control** :

```text
HCP orchestrateur -> VehicleCommand(target_speed_kmh, steering_angle)
ECU1 -> UDP 6010 -> Webots driver
```

Le pipeline de conduite est validé en mode cruise :
- suivi de vitesse stable (ex. 60 km/h) ;
- suivi de ligne jaune et évitement obstacle fonctionnels ;
- lockstep sans frames perdues.

Dans ce mode, Webots gère throttle/rapport en interne. Les valeurs
`rpm`, `gear`, `torque_nm`, `throttle` et `brake` qui apparaissent dans
la télémétrie powertrain ne sont donc pas des mesures moteur réelles
(`rpm`/`gear` sont volontairement `n/a`, `throttle`/`brake` restent à 0).

Une version en **mode TORQUE** est prévue : elle exposera et pilotera
brake/rapport/throttle directement, et permettra d'obtenir des valeurs
moteur réelles côté télémétrie.

## Prérequis

`libjpeg-dev` est requis par l'encodeur caméra du contrôleur :

```bash
sudo apt install libjpeg-dev
cd /home/slaoui/sdv-kuksa/webots/controllers/sdv_vehicle
WEBOTS_HOME=/usr/local/webots make -B
```

Relancer Webots après toute recompilation du contrôleur.

Régénération des stubs protobuf si `proto/sdv.proto` change :

```bash
cd /home/slaoui/sdv-kuksa
python3 -m grpc_tools.protoc -I proto --python_out=common --grpc_python_out=common proto/sdv.proto
```

## Lancement du pipeline distribué

Ordre recommandé : **Databroker → Webots + Gateway → ECUs → HCP → bridge
dashboard**. Les ECUs réessaient automatiquement tant que la
gateway/databroker n'est pas prête.

Après une modification du contrôleur C, du monde, du proto ou du décodage
JPEG, relancer au minimum **Webots** (binaire + monde), **ECU3**, la
**gateway** et le **bridge** ; le Databroker, ECU1/2/4 et le HCP peuvent
rester en place.

### 1) KUKSA Databroker

```bash
cd /home/slaoui/sdv-kuksa
./bin/databroker \
  --address 127.0.0.1 \
  --port 55555 \
  --vss vss/vss.json \
  --disable-authorization \
  --insecure
```

### 2) Webots

```bash
cd /home/slaoui/sdv-kuksa
SDV_CAMERA_JPEG_QUALITY=85 webots webots/worlds/city_original_dist.wbt
```

Le contrôleur compresse la caméra en JPEG avant l'UDP (qualité 1–100 via
`SDV_CAMERA_JPEG_QUALITY`, défaut 85).

### 3) Abstraction Gateway

```bash
cd /home/slaoui/sdv-kuksa
python3 gateway/abstraction_gateway.py \
  --listen 127.0.0.1:50051 \
  --broker 127.0.0.1:55555 \
  --publish-rate 10.0 \
  --print-rate 1.0 \
  --logs
```

### 4) ECUs (un terminal par ECU)

```bash
cd /home/slaoui/sdv-kuksa

# ECU1 - Dynamics / commande véhicule
python3 coprocessors/dynamics/ecu1_dynamics.py \
  --grpc-listen 127.0.0.1:50053 \
  --gateway 127.0.0.1:50051 \
  --telemetry-rate 20.0 \
  --command-timeout 0.5 \
  --disabled-brake 0.4 \
  --rate 1.0 \
  --logs

# ECU2 - Powertrain
python3 coprocessors/powertrain/ecu2_powertrain.py \
  --gateway 127.0.0.1:50051 \
  --telemetry-rate 10.0 \
  --rate 1.0 \
  --logs

# ECU3 - ADAS (raw-rate alimente la caméra et le LiDAR)
python3 coprocessors/adas_sensors/ecu3_adas.py \
  --dm 127.0.0.1:50052 \
  --gateway 127.0.0.1:50051 \
  --raw-rate 10 \
  --no-ui \
  --rate 1.0 \
  --logs

# ECU4 - Body
python3 coprocessors/body/ecu4_body.py \
  --gateway 127.0.0.1:50051 \
  --grpc-listen 127.0.0.1:50054 \
  --command-port 6010 \
  --heartbeat 1.0 \
  --rate 1.0 \
  --logs
```

### 5) HCP orchestrateur

```bash
cd /home/slaoui/sdv-kuksa
python3 hcp/hcp_orchestre.py \
  --listen 127.0.0.1:50052 \
  --ecu1 127.0.0.1:50053 \
  --ecu4 127.0.0.1:50054 \
  --gateway 127.0.0.1:50051 \
  --target-speed 60.0 \
  --logs
```

### Démarrage complet en une commande (Databroker + Webots + Gateway + ECUs + HCP + dashboard)

À lancer après avoir arrêté une éventuelle instance existante (voir la
section « Arrêt » plus bas), depuis une session graphique (`DISPLAY` défini
pour Webots).

```bash
cd /home/slaoui/sdv-kuksa && \
setsid -f ./bin/databroker --address 127.0.0.1 --port 55555 --vss vss/vss.json --disable-authorization --insecure >/tmp/sdv_databroker.log 2>&1 < /dev/null && \
sleep 2 && \
setsid -f python3 gateway/abstraction_gateway.py --listen 127.0.0.1:50051 --broker 127.0.0.1:55555 --publish-rate 10.0 --print-rate 1.0 --logs >/tmp/sdv_gateway.log 2>&1 < /dev/null && \
setsid -f env SDV_CAMERA_JPEG_QUALITY=85 webots webots/worlds/city_original_dist.wbt >/tmp/sdv_webots.log 2>&1 < /dev/null && \
sleep 2 && \
setsid -f python3 coprocessors/dynamics/ecu1_dynamics.py --grpc-listen 127.0.0.1:50053 --gateway 127.0.0.1:50051 --telemetry-rate 20.0 --command-timeout 0.5 --disabled-brake 0.4 --rate 0 --logs >/tmp/sdv_ecu1.log 2>&1 < /dev/null && \
setsid -f python3 coprocessors/powertrain/ecu2_powertrain.py --gateway 127.0.0.1:50051 --telemetry-rate 10.0 --rate 0 --logs >/tmp/sdv_ecu2.log 2>&1 < /dev/null && \
setsid -f python3 coprocessors/adas_sensors/ecu3_adas.py --dm 127.0.0.1:50052 --gateway 127.0.0.1:50051 --raw-rate 10 --no-ui --rate 0 --logs >/tmp/sdv_ecu3.log 2>&1 < /dev/null && \
setsid -f python3 coprocessors/body/ecu4_body.py --gateway 127.0.0.1:50051 --grpc-listen 127.0.0.1:50054 --command-port 6010 --heartbeat 1.0 --rate 0 --logs >/tmp/sdv_ecu4.log 2>&1 < /dev/null && \
sleep 3 && \
setsid -f python3 hcp/hcp_orchestre.py --listen 127.0.0.1:50052 --ecu1 127.0.0.1:50053 --ecu4 127.0.0.1:50054 --gateway 127.0.0.1:50051 --target-speed 60.0 --logs >/tmp/sdv_hcp.log 2>&1 < /dev/null && \
setsid -f python3 apps/sdv_dashboard_bridge.py --listen 127.0.0.1:8765 --broker 127.0.0.1:55555 --gateway 127.0.0.1:50051 --interval 0.1 --jpeg-quality 90 >/tmp/sdv_bridge.log 2>&1 < /dev/null && \
setsid -f python3 -m http.server 8000 --directory apps >/tmp/sdv_http.log 2>&1 < /dev/null && \
sleep 2 && \
printf 'Pipeline lancé.\nDashboard : http://127.0.0.1:8000/sdv_monitoring_dashboard.html\nLogs      : /tmp/sdv_*.log\n'
```

### Arrêt de l'instance

Arrêt des processus du pipeline (libère les ports utilisés) :

```bash
fuser -k 55555/tcp 50051/tcp 50052/tcp 50053/tcp 50054/tcp 8765/tcp 8000/tcp
pkill -x webots-bin
```

## Applications clientes

### GUI Tkinter (monitoring_system_app.py)

```bash
cd /home/slaoui/sdv-kuksa
python3 apps/monitoring_system_app.py \
  --broker 127.0.0.1:55555 \
  --gateway 127.0.0.1:50051 \
  --rate 5.0
```

### Dashboard web (bridge + page HTML)

```bash
cd /home/slaoui/sdv-kuksa
# terminal 1 : bridge (KUKSA val.v2 + MonitoringStream du gateway)
# --jpeg-quality ne sert que de secours si la frame reçue n'est pas déjà JPEG
python3 apps/sdv_dashboard_bridge.py \
  --listen 127.0.0.1:8765 \
  --broker 127.0.0.1:55555 \
  --gateway 127.0.0.1:50051 \
  --interval 0.1 \
  --jpeg-quality 90

# terminal 2 : servir la page, puis l'ouvrir dans le navigateur
python3 -m http.server 8000 --directory apps
xdg-open http://127.0.0.1:8000/sdv_monitoring_dashboard.html
```

La caméra est compressée **au plus tôt dans le contrôleur Webots** (JPEG,
`libjpeg`, 4:4:4) : la charge UDP loopback passe de ~4,6 Mo/s (320×180 BGRA)
à ~0,2–0,5 Mo/s. La qualité se règle avec `SDV_CAMERA_JPEG_QUALITY` (1–100,
défaut 85, `0` = BGRA brut) dans l'environnement qui lance Webots. ECU3
décode le JPEG pour la perception et transmet le JPEG tel quel au gateway ;
le bridge le réexpédie sans réencodage. En secours (frame non JPEG), le
bridge encode avec Pillow/OpenCV, qualité **90** et sous-échantillonnage
**4:4:4** (`subsampling=0`). Installer `libjpeg-dev` pour recompiler le
contrôleur et `python3-pil`/`opencv-python` pour le fallback. Les valeurs
scalaires proviennent du Databroker, la caméra et le LiDAR du
`MonitoringStream` du gateway (même source que `monitoring_system_app.py`).

Vérification rapide du flux (attendu : caméra `enc=3` JPEG, LiDAR `enc=1`) :

```bash
cd /home/slaoui/sdv-kuksa
python3 - <<'PY'
import sys, grpc
sys.path.insert(0, "common")
import sdv_pb2 as pb, sdv_pb2_grpc as rpc

stub = rpc.MonitoringStreamStub(grpc.insecure_channel("127.0.0.1:50051"))
for bundle in stub.Subscribe(pb.SubscribeRequest(), timeout=10):
    cam, lidar = bundle.front_camera, bundle.lidar
    if not cam.data:
        continue
    print(f"cam   {cam.width}x{cam.height} enc={cam.encoding} ({len(cam.data)} octets)")
    print(f"lidar {lidar.width} enc={lidar.encoding}")
    break
PY
```

### Outils de lecture / publication

```bash
cd /home/slaoui/sdv-kuksa
python3 apps/read_speed.py   # pas de flags (broker 127.0.0.1:55555 codé en dur)
python3 apps/pub_get_speed.py  # pas de flags ; publie Vehicle.Speed = 65.5
python3 apps/read_all_values.py \
  --broker 127.0.0.1:55555 \
  --rate 1.0
```

Note : `--raw-rate 10` sur ECU3 est indispensable pour alimenter la
caméra/LiDAR en direct dans l'onglet ADAS et le dashboard web.

Résolution des capteurs (monde Webots) : caméra **320×180** (`Camera.width`,
`Camera.height`, `antiAliasing TRUE`) et LiDAR **720 rayons**
(`SickLms291.resolution`). Débit associé : ~0,2–0,5 Mo/s pour la caméra JPEG
à 20 Hz (contre ~4,6 Mo/s en BGRA brut) et ~58 ko/s pour le LiDAR. Pour
passer en 640×360, modifier `width`/`height` dans le monde ; le reste de la
chaîne s'adapte automatiquement. `SDV_CAMERA_JPEG_QUALITY=0` force le
contrôleur à envoyer du BGRA brut (utile pour comparer).

## Référence des flags

Tous les scripts acceptent `-h/--help`. La colonne « Défaut » indique la
valeur utilisée quand le flag est omis.

### Databroker (`bin/databroker`)

| Flag | Défaut | Rôle |
|------|--------|------|
| `--address IP` | `127.0.0.1` | Adresse d'écoute |
| `--port PORT` | `55555` | Port gRPC |
| `--vss FILE` | – | Fichier(s) de métadonnées VSS (séparés par des virgules) |
| `--disable-authorization` | off | Désactive l'autorisation |
| `--insecure` | off | Autorise explicitement les connexions non-TLS |
| `--enable-viss` | off | Active le service VISSv2 (WebSocket) |
| `--viss-port PORT` | `8090` | Port VISSv2 |
| `--worker-threads N` | nb cœurs | Threads du runtime Tokio |

### Gateway (`gateway/abstraction_gateway.py`)

| Flag | Défaut | Rôle |
|------|--------|------|
| `--listen` | `127.0.0.1:50051` | Adresse gRPC d'écoute |
| `--broker` | `127.0.0.1:55555` | Adresse du KUKSA Databroker |
| `--publish-rate` | `10.0` | Fréquence de publication VSS (Hz) |
| `--print-rate` | `1.0` | Fréquence des logs console (Hz) |
| `--logs` | off | Active les logs détaillés |

### HCP orchestrateur (`hcp/hcp_orchestre.py`)

| Flag | Défaut | Rôle |
|------|--------|------|
| `--listen` | `127.0.0.1:50052` | Adresse gRPC d'écoute |
| `--ecu1` | `127.0.0.1:50053` | Adresse de l'ECU1 |
| `--ecu4` | `127.0.0.1:50054` | Adresse de l'ECU4 |
| `--gateway` | `127.0.0.1:50051` | Adresse de la gateway |
| `--target-speed` | `60.0` | Consigne de vitesse (km/h) |
| `--logs` | off | Active les logs détaillés |

### ECU1 (`coprocessors/dynamics/ecu1_dynamics.py`)

| Flag | Défaut | Rôle |
|------|--------|------|
| `--grpc-listen` | `127.0.0.1:50053` | Adresse gRPC d'écoute |
| `--gateway` | `127.0.0.1:50051` | Adresse de la gateway |
| `--telemetry-rate` | `20.0` | Fréquence de télémétrie (Hz) |
| `--command-timeout` | `0.5` | Timeout de commande (s) |
| `--disabled-brake` | `0.4` | Frein appliqué si commande absente |
| `--rate` | `1.0` | Fréquence des logs (0 = chaque message) |
| `--logs` | off | Active les logs détaillés |

### ECU2 (`coprocessors/powertrain/ecu2_powertrain.py`)

| Flag | Défaut | Rôle |
|------|--------|------|
| `--rate` | `1.0` | Fréquence des logs (0 = chaque message) |
| `--gateway` | `127.0.0.1:50051` | Adresse de la gateway |
| `--telemetry-rate` | `10.0` | Fréquence de télémétrie (Hz) |
| `--logs` | off | Active les logs détaillés |

### ECU3 (`coprocessors/adas_sensors/ecu3_adas.py`)

| Flag | Défaut | Rôle |
|------|--------|------|
| `--rate` | `1.0` | Fréquence des logs (0 = chaque frame) |
| `--save PATH` | – | Mode headless : capture puis sauvegarde la figure |
| `--seconds` | `5.0` | Durée de la capture `--save` (s) |
| `--dm` | `127.0.0.1:50052` | Adresse du Decision Maker |
| `--gateway` | `127.0.0.1:50051` | Adresse de la gateway |
| `--no-grpc` | off | Désactive contrôle et télémétrie |
| `--raw-rate` | `0.0` | Fréquence des frames brutes caméra/LiDAR (0 = désactivé) |
| `--no-ui` | off | Désactive l'UI matplotlib |
| `--logs` | off | Active les logs détaillés |

### ECU4 (`coprocessors/body/ecu4_body.py`)

| Flag | Défaut | Rôle |
|------|--------|------|
| `--rate` | `1.0` | Fréquence des logs (0 = chaque message) |
| `--gateway` | `127.0.0.1:50051` | Adresse de la gateway |
| `--grpc-listen` | `127.0.0.1:50054` | Adresse gRPC d'écoute |
| `--command-port` | `6010` | Port UDP des commandes body |
| `--heartbeat` | `1.0` | Période du heartbeat télémétrie (s) |
| `--logs` | off | Active les logs détaillés |

### GUI monitoring (`apps/monitoring_system_app.py`)

| Flag | Défaut | Rôle |
|------|--------|------|
| `--broker` | `127.0.0.1:55555` | Adresse du KUKSA Databroker |
| `--gateway` | `127.0.0.1:50051` | Adresse de la gateway (caméra/LiDAR) |
| `--rate` | `5.0` | Fréquence de poll des signaux (Hz) |

### Bridge dashboard (`apps/sdv_dashboard_bridge.py`)

| Flag | Défaut | Rôle |
|------|--------|------|
| `--listen` | `127.0.0.1:8765` | Adresse WebSocket d'écoute |
| `--broker` | `127.0.0.1:55555` | Adresse du KUKSA Databroker |
| `--gateway` | `127.0.0.1:50051` | Adresse de la gateway (caméra/LiDAR) |
| `--interval` | `0.1` | Période de poll des signaux (s) |
| `--jpeg-quality` | `90` | Qualité JPEG de secours si la frame n'est pas déjà JPEG (1-100) |

### Outils (`apps/read_all_values.py`)

| Flag | Défaut | Rôle |
|------|--------|------|
| `--broker` | `127.0.0.1:55555` | Adresse du KUKSA Databroker |
| `--rate` | `1.0` | Fréquence de rafraîchissement (Hz) |

`apps/read_speed.py` et `apps/pub_get_speed.py` n'ont pas de flags : ils
utilisent `127.0.0.1:55555` en dur.

## Tests

```bash
cd /home/slaoui/sdv-kuksa
python3 tests/test_protocol.py
python3 tests/test_decision_logic.py
```
