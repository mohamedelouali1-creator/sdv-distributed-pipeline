# SDV distributed pipeline

Pipeline distribué Software-Defined Vehicle simulé dans Webots.

```text
Webots (sdv_vehicle)
   |  UDP 6000/6001/6002/6003/6004 + feedback 6011
   v
Coprocesseurs Python
   ECU3 ADAS --gRPC--> Decision Maker --gRPC--> ECU1
   ECU1      --UDP 6010--> Webots (sdv_vehicle)
   ECU1/ECU2/ECU3/ECU4/DM --gRPC--> Gateway (télémétrie, 1 Hz)
   ECU3 raw frames        --gRPC--> Gateway (monitoring client)
```

## Arborescence

```text
sdv-kuksa/
├── apps/                       Applications clientes (consommatrices)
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
│   └── body/ecu4_body.py               ECU4 : feux/essuie-glaces (monitoring)
├── gateway/abstraction_gateway.py      Télémétrie normalisée + monitoring brut
├── hcp/decision_maker.py               Décision stratégique (PID ligne + obstacles)
├── proto/sdv.proto                     Contrat protobuf
├── tests/
│   ├── test_protocol.py                Vérifie les structures UDP
│   └── test_decision_logic.py          Vérifie la logique DM vs contrôleur C
├── webots/
│   ├── controllers/sdv_vehicle/        Contrôleur C edge (I/O Webots + lockstep)
│   ├── controllers/autonomous_vehicle/ Référence C instrumentée (comparaison)
│   └── worlds/city_original_dist.wbt   Monde du pipeline distribué
├── vss/                         Signaux VSS
├── docker/                      Configuration Databroker
├── docs/                        Documentation KUKSA et Webots
└── scripts/                     Scripts utilitaires
```

## Rôle des fichiers principaux

- `webots/controllers/sdv_vehicle/sdv_vehicle.c` : unique interface avec Webots.
  Envoie capteurs, reçoit les commandes ECU1 et applique steering/speed/brake
  dans le même pas de simulation (lockstep).
- `coprocessors/adas_sensors/ecu3_adas.py` : perception caméra (ligne jaune),
  LiDAR (obstacle) et radar ; envoie la perception au Decision Maker et publie
  la télémétrie ADAS. Les frames brutes restent disponibles en monitoring.
- `hcp/decision_maker.py` : décision (PID de ligne, arrêt/évitement obstacle),
  commande directe vers ECU1 et télémétrie DM vers la gateway.
- `coprocessors/dynamics/ecu1_dynamics.py` : validation/clamp final de la
  commande, envoi UDP à Webots et télémétrie dynamique.
- `gateway/abstraction_gateway.py` : normalise la télémétrie des quatre ECU et
  du DM, imprime un résumé par source à 1 Hz et compte les frames de monitoring.
- `coprocessors/powertrain/ecu2_powertrain.py` : télémétrie moteur/transmission
  à 10 Hz ; `coprocessors/body/ecu4_body.py` : télémétrie body sur changement
  avec heartbeat à 1 Hz.
- `common/telemetry.py` : publication asynchrone hors du chemin de contrôle ;
  une gateway lente ne fait perdre que l'échantillon le plus ancien.
- `common/` : structures et stubs partagés ; ne pas modifier les tailles sans
  mettre à jour `proto/sdv.proto` et le C.

## Mode de conduite actuel

La version actuelle fonctionne en **cruise control** :

```text
Decision Maker -> VehicleCommand(target_speed_kmh, steering_angle)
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

```bash
export PYTHONPATH=/home/slaoui/sdv-kuksa/common && \
python3 /home/slaoui/sdv-kuksa/gateway/abstraction_gateway.py & \
python3 /home/slaoui/sdv-kuksa/coprocessors/dynamics/ecu1_dynamics.py & \
python3 /home/slaoui/sdv-kuksa/hcp/decision_maker.py & \
python3 /home/slaoui/sdv-kuksa/coprocessors/adas_sensors/ecu3_adas.py --no-ui --raw-rate 0 & \
sleep 2 && \
SDV_TRACE=/tmp/trace_orig.csv /usr/local/webots/webots --mode=fast --stdout --stderr \
  /home/slaoui/sdv-kuksa/webots/worlds/city_original_dist.wbt
```

Coprocesseurs de monitoring optionnels :

```bash
python3 /home/slaoui/sdv-kuksa/coprocessors/powertrain/ecu2_powertrain.py &
python3 /home/slaoui/sdv-kuksa/coprocessors/body/ecu4_body.py &
```

Application cliente caméra :

```bash
python3 /home/slaoui/sdv-kuksa/apps/view_camera.py
```

## Tests

```bash
cd /home/slaoui/sdv-kuksa
python3 tests/test_protocol.py
python3 tests/test_decision_logic.py
```
