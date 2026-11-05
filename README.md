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
│   ├── pub_get_speed.py        Publie/lit Vehicle.Speed via KUKSA Databroker
│   └── view_camera.py          Affiche la caméra arrière (UDP 6005)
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
  Webots. Envoie capteurs, reçoit les commandes ECU1 (driving) et ECU4 (body)
  sur UDP 6010 (magic distinct) et applique steering/speed/brake + feux /
  essuie-glaces dans le même pas de simulation (lockstep).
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

```bash
cd /home/slaoui/sdv-kuksa/webots/controllers/sdv_vehicle
WEBOTS_HOME=/usr/local/webots make
```

Régénération des stubs protobuf si `proto/sdv.proto` change :

```bash
cd /home/slaoui/sdv-kuksa
python3 -m grpc_tools.protoc -I proto --python_out=common --grpc_python_out=common proto/sdv.proto
```

## Lancement du pipeline distribué

Un terminal par composant, dans cet ordre (les ECUs réessaient
automatiquement tant que la gateway/databroker n'est pas prête) :

```bash
# 1) KUKSA Databroker (avec métadonnées VSS obligatoires)
cd /home/slaoui/sdv-kuksa
./bin/databroker --disable-authorization --port 55555 --vss vss/vss.json

# 2) Webots
cd /home/slaoui/sdv-kuksa
webots webots/worlds/city_original_dist.wbt

# 3) Abstraction Gateway
cd /home/slaoui/sdv-kuksa
python3 gateway/abstraction_gateway.py --listen 127.0.0.1:50051 --broker 127.0.0.1:55555

# 4) Les 4 ECUs (sans logs, sans UI, en une seule commande)
cd /home/slaoui/sdv-kuksa
(python3 coprocessors/dynamics/ecu1_dynamics.py --rate 0 > /dev/null 2>&1 & \
 python3 coprocessors/powertrain/ecu2_powertrain.py --rate 0 > /dev/null 2>&1 & \
 python3 coprocessors/adas_sensors/ecu3_adas.py --no-ui --rate 0 --raw-rate 5 > /dev/null 2>&1 & \
 python3 coprocessors/body/ecu4_body.py > /dev/null 2>&1 & \
 wait)

# 5) HCP orchestrateur
cd /home/slaoui/sdv-kuksa
python3 hcp/hcp_orchestre.py --listen 127.0.0.1:50052 \
    --ecu1 127.0.0.1:50053 --ecu4 127.0.0.1:50054 --gateway 127.0.0.1:50051
```

Application client monitoring (GUI) :

```bash
cd /home/slaoui/sdv-kuksa
python3 apps/monitoring_system_app.py
# options : --broker 127.0.0.1:55555 --gateway 127.0.0.1:50051 --rate 5
```

Dashboard web (bridge + page HTML) :

```bash
cd /home/slaoui/sdv-kuksa
# terminal 1 : bridge (KUKSA val.v2 + MonitoringStream du gateway)
python3 apps/sdv_dashboard_bridge.py --broker 127.0.0.1:55555 --gateway 127.0.0.1:50051

# terminal 2 : servir la page, puis l'ouvrir dans le navigateur
python3 -m http.server 8000 --directory apps
xdg-open http://127.0.0.1:8000/sdv_monitoring_dashboard.html
```

Options du bridge : `--listen 127.0.0.1:8765`, `--jpeg-quality 70`.
La caméra est encodée en JPEG via Pillow (fallback OpenCV) : installer
`python3-pil` ou `opencv-python` si nécessaire. Les valeurs scalaires
proviennent du Databroker, la caméra et le LiDAR du `MonitoringStream` du
gateway (même source que `monitoring_system_app.py`).

Note : `--raw-rate 5` sur ECU3 est indispensable pour alimenter la
caméra/LiDAR en direct dans l'onglet ADAS et le dashboard web.

## Tests

```bash
cd /home/slaoui/sdv-kuksa
python3 tests/test_protocol.py
python3 tests/test_decision_logic.py
```
