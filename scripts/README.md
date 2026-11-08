# SDV scripts — partition PC vs Jetson Nano

Le système SDV complet tourne sur **deux machines** reliées par un câble
Ethernet direct (192.168.10.0/24). Ce dossier sépare les scripts selon la
machine sur laquelle ils s'exécutent.

```
scripts/
├── nano/            ← à copier sur le Jetson Nano (192.168.10.2)
│   └── launch_nano.sh    Démarre : Databroker, Abstraction Gateway, HCP
└── pc/              ← à lancer sur le PC hôte (192.168.10.1)
    └── launch_pc.sh      Démarre : Webots, ECU1..ECU4, bridges, pages web
```

## Nano (`scripts/nano/launch_nano.sh`)

À copier sur le Nano (avec le reste du repo) :

```bash
rsync -a /home/slaoui/sdv-kuksa/scripts/ slaoui@192.168.10.2:/home/slaoui/sdv-kuksa/scripts/
```

| Étape | Service | Port |
|-------|---------|------|
| 1 | KUKSA Databroker | :55555 |
| 2 | Abstraction Gateway | :50051 |
| 3 | HCP orchestrateur | :50052 |

- Régénère les stubs protobuf si nécessaire (`.venv` requis).
- `--logs=none|all|gateway,hcp,...`, `--stop`, `--check`, `--no-kill`.
- `Ctrl+C` arrête **tous** les services Nano du pipeline.

## PC (`scripts/pc/launch_pc.sh`)

| Étape | Service | Port |
|-------|---------|------|
| 1 | Webots | GUI |
| 2 | ECU1 Dynamics | :50053 (0.0.0.0) |
| 3 | ECU2 Powertrain | UDP 6002 |
| 4 | ECU3 ADAS | UDP 6003 |
| 5 | ECU4 Body | :50054 (0.0.0.0) |
| 6 | Bridge monitoring | :8765 |
| 7 | Bridge cockpit | :8766 |
| 8 | http.server | :8000 |
| 9 | Ouvre les pages navigateur | monitoring + cockpit |

- `--logs=none|all|ecu1,ecu3,...`, `--no-kill`, `--no-webots`,
  `--no-monitoring`, `--no-command`, `--no-http`, `--no-browser`,
  `--with-drive-app`, `--stop`, `--check`.
- `Ctrl+C` arrête **tous** les services PC du pipeline.

## Lancement complet (ordre impératif)

```bash
# 1) sur le Nano (ssh slaoui@192.168.10.2)
./scripts/nano/launch_nano.sh

# 2) sur le PC
cd /home/slaoui/sdv-kuksa
./scripts/pc/launch_pc.sh
```
