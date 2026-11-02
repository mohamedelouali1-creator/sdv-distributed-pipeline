# AGENT KUKSA DEV GUIDE
> Guide orienté agent pour le développement du projet SDV basé sur Eclipse KUKSA Databroker + COVESA VSS.
> Basé strictement sur la documentation officielle KUKSA téléchargée dans docs/

## 1) Objectif
Ce guide est destiné à l'agent IA afin d'agir de manière cohérente avec l'architecture KUKSA officielle. Il doit être suivi à la lettre lors du développement.

## 2) Environnement & chemins
- Workspace racine: `/home/slaoui/sdv-kuksa/`
- Docs officielles: `/home/slaoui/sdv-kuksa/docs/`
- Binaires KUKSA: `/home/slaoui/sdv-kuksa/bin/` (databroker, databroker-cli)
- Venv Python: `/home/slaoui/sdv-kuksa/.venv/`
- Protos téléchargés/générés: `/home/slaoui/sdv-kuksa/proto/` et `/home/slaoui/sdv-kuksa/gen/`
- Logs: `/home/slaoui/sdv-kuksa/logs/`
- Apps/tests: `/home/slaoui/sdv-kuksa/apps/`
- Passerelle: `/home/slaoui/sdv-kuksa/gateway/`
- Coprocesseurs: `/home/slaoui/sdv-kuksa/coprocessors/`


## 3) Comprendre le KUKSA Databroker (source officielle)
D'après `system-architecture.md`, `terminology.md`, `protocol.md`:
- Le KUKSA Databroker est un **VSS Server**. Il expose un point d'entrée unique pour les signaux VSS.
- **Source unique de vérité**: il garde l'**état courant** (current/actual) des datapoints. Il ne conserve **pas** l'historique par défaut.
- Il repose sur le **modèle COVESA VSS** (arborescence hiérarchique).
- Il permet l'accès via API réseau (gRPC). Des mécanismes TLS/Authorization existent (voir `tls.md`, `authorization.md`).
- Objectif: fournir une vue cohérente de tous les signaux du véhicule aux applications/consommateurs, tout en découplant via des **providers**.


## 4) Architecture à respecter pour CE projet
D'après `system-architecture.md` (Basic architecture, Providers, Consumers, Deployments):

- **HPC Central**: Exécute `KUKSA Databroker` + `Passerelle d'abstraction`. 
- **Coprocesseurs (zones/domaines)**: 4 entités séparées (Vehicle Dynamics, Powertrain, Body, ADAS). Chaque coprocesseur agit comme **VSS Provider** pour son domaine.
- **Réseau**: Ethernet / TCP-IP entre coprocesseurs et HPC. gRPC au-dessus.
- **Applications clientes**: Digital Instrument Cluster, Supervision, Diagnostics & Cybersécurité, Body Automation. Ces **Consumers** ne doivent **JAMAIS** parler directement aux coprocesseurs. **Uniquement au Databroker**.
- **Passerelle**: Sur le HPC, fait le lien entre les coprocesseurs (gRPC propre au projet) et le Databroker (gRPC `kuksa.val.v2`). Gère acquisition, normalisation, conversion d'unités, **mapping vers chemins VSS**, validation, routage.
- **CAN virtuel (vcan)**: Peut être utilisé localement dans un coprocesseur (Powertrain/Body) pour simuler du CAN, **pas** pour contourner le chemin Databroker pour les applications.


## 5) Protocoles, API & versions
D'après `protocol.md`:

| API / Protocole | Statut | Notes |
|---|---|---|
| `kuksa.val.v2` (gRPC) | **Recommandé / actif** | API la plus récente, cible future. **OBLIGATOIRE pour ce projet**. |
| `kuksa.val.v1` (gRPC) | Déprécié (*Deprecated!*) | Ne pas utiliser. |
| `sdv.databroker.v1` (gRPC) | Déprécié (*Deprecated!*) | Ne pas utiliser. |
| VISS v2 (WebSocket) | Optionnel | N'est pas la cible principale. Peut être ignoré pour l'instant. |

- **Transport**: HTTP/2 au-dessus de TCP/IP, sérialisation **Protobuf**.
- **Règle stricte**: Toujours cibler `kuksa.val.v2`.


## 6) Protobuf, protoc, grpcio-tools & workflow
D'après `protocol.md`, pratique KUKSA:

- **Protobuf**: Format de sérialisation binaire. Défini dans des fichiers `.proto` (Interface Definition Language).
- **`.proto`**: Contrat explicite entre client/serveur. Définit `message`, `service`, `rpc`, types et numéros de champ.
- **`protoc`**: Compilateur qui génère du code depuis `.proto`.
- **`grpcio-tools`**: Embarque `protoc` + plugin gRPC Python. Permet de générer `*_pb2.py` (messages) et `*_pb2_grpc.py` (stubs/services).
- **Stubs**: 
  - Côté **serveur**: hériter de `*Servicer` et implémenter les méthodes.
  - Côté **client**: utiliser `*Stub(channel)` et appeler les méthodes comme des fonctions locales.

**Workflow OBLIGATOIRE pour parler au Databroker:**
1. Récupérer les protos officiels `kuksa.val.v2` depuis `https://github.com/eclipse-kuksa/kuksa-proto` (ou source compatible).
2. Placer dans `proto/kuksa/val/v2/` (`val.proto`, `types.proto` si présents).
3. Générer avec `grpc_tools.protoc` vers `gen/` avec `-I./proto`.
4. Importer depuis `gen/` et utiliser `val_pb2_grpc.VALStub`.
5. **NE JAMAIS** réécrire ou "deviner" le contrat du Databroker.


## 7) Providers, Consumers, Actuation
D'après `terminology.md`, `system-architecture.md`:

| Terme | Rôle | Direction |
|---|---|---|
| **Data-provider / Feeder** | Met à jour la **valeur courante** d'un signal basé sur l'état réel/virtuel du véhicule. | Sud->Nord vers Databroker (update current value) |
| **Actuation-provider** | Réagit aux **demandes cibles** sur des actionneurs. Applique vers le véhicule/simulateur virtuel et **publie l'état effectif**. | Nord<-Sud (reçoit Set/target), Sud->Nord (publie état réel) |
| **Consumer / Application** | Lit, s'abonne ou demande un changement via `Get/Subscribe/Set`. | Nord depuis Databroker |
| **Provider combiné** | Fréquent: un même composant peut être data-provider + actuation-provider. | Bidirectionnel |

**Règle**: Dans ce projet, **chaque coprocesseur = VSS Provider** pour son domaine. La **passerelle** peut aider au routage/mapping. Les **apps = Consumers**.


## 8) VSS, demande vs valeur réelle
D'après `terminology.md`, `protocol.md`:

- **VSS (COVESA)**: Taxonomie/syntaxe des signaux véhicule. Fournit les noms de chemins normalisés (`Vehicle.Speed`, `Vehicle.Powertrain.*`, `Vehicle.Cabin.*`, ...).
- **Datapoint**: Valeur + contexte pour un signal VSS.
- **Sensor / Actuator / Attribute**: Bien respecter la nature du signal. Un actionneur est commandable, un capteur est observé.
- **Target/Wanted vs Current/Actual**: 
  - **Demande cible (`Set`)** = ce que l'application veut.
  - **Valeur courante/réelle** = ce qui est **effectivement** appliqué/observé.
- **Règle ABSOLUE**: L'actuation-provider **doit appliquer** la demande et **publier l'état effectif** dans le Databroker. L'application doit pouvoir voir le résultat réel après exécution.
- **Overlay VSS**: Si un signal manque au catalogue standard (ex. liste d'objets ADAS propre), utiliser un **overlay** plutôt que d'inventer des chemins incohérents.


## 9) Structure du projet à respecter
Créer/maintenir cette arborescence:

```text
sdv-kuksa/
├── AGENT_KUKSA_DEV_GUIDE.md  (ce fichier)
├── docs/                    (docs officielles téléchargées)
├── bin/                     (databroker, databroker-cli)
├── logs/                    (logs databroker)
├── proto/                   (protos officiels téléchargés)
├── gen/                     (stubs Python générés depuis proto/)
├── .venv/                   (environnement Python)
├── docker/                  (docker-compose si utilisé plus tard)
├── gateway/                 (passerelle d'abstraction HPC)
├── coprocessors/
│   ├── ecu_vehicle_dynamics/  (ECU1 - interface esmini/TraCI)
│   ├── ecu_powertrain/        (ECU3 - modèle virtuel + actuation)
│   ├── ecu_adas/              (ECU2 - perception/objets)
│   └── ecu_body/              (ECU4 - portes/lumières/coffre virtuel)
├── apps/                    (applications clientes / tests)
├── vss/                     (VSS catalog/overlay)
└── scripts/                 (utilitaires)
```


## 10) Plan de développement pas-à-pas (OBLIGATOIRE)
Suivre cet ordre **strictement**. Ne pas sauter d'étape.

| Étape | Action | Critère de validation |
|---|---|---|
| **0. Setup** | Vérifier binaires/databroker, venv, dépendances (`grpcio`, `grpcio-tools`, `protobuf`). | Environnement prêt |
| **1. Démarrer Databroker** | Lancer `databroker` en `--insecure` sur `127.0.0.1:55555`. Vérifier écoute. | `ss`/log montre `Listening on 127.0.0.1:55555` |
| **2. Comprendre l'API** | Étudier `val.proto` (méthodes `GetValue`, `SetValue/Actuate` selon v2, `PublishValue`, `Subscribe`, `ListMetadata`...). | Comprendre contrat avant code |
| **3. Générer stubs** | Télécharger protos officiels `kuksa.val.v2` -> `proto/` -> générer vers `gen/` avec `grpc_tools.protoc`. | `gen/kuksa/val/v2/val_pb2*.py` présents |
| **4. Test minimal bout-en-bout** | Créer `apps/publish_speed.py` (provider-like) + `apps/get_speed.py` (consumer-like). Publier `Vehicle.Speed` puis lire. | `GetValue` retourne bien la valeur publiée |
| **5. Subscribe** | Tester `Subscribe` pour voir les mises à jour en temps réel. | Réception à chaque mise à jour |
| **6. Passerelle minimale** | Créer `gateway/` qui fait pont entre un "faux" coprocesseur (gRPC propre) et Databroker (`kuksa.val.v2`). | Mapping simple `interne -> VSS` fonctionnel |
| **7. ECU1 Vehicle Dynamics** | Premier vrai coprocesseur relié à esmini (lecture ego) -> passe par passerelle -> Databroker. | `Vehicle.Speed` fluide depuis esmini vers apps |
| **8. Ajouter autres coprocesseurs** | Un par un: ECU3 Powertrain (actuation bidirectionnelle), ECU2 ADAS (perception), ECU4 Body (GET/SET + état effectif). | Chacun testé isolément puis intégré |
| **9. Applications** | Créer app(s) test qui consomment **uniquement** depuis Databroker. | Découplage respecté |
| **10. Intégration/Docker** | Regrouper si pertinent, valider routage réseau. | Cohérent avec architecture cible |


## 11) Commandes prêtes à utiliser

### Démarrer/arrêter Databroker
```bash
pkill -9 -f databroker 2>/dev/null; fuser -k 55555/tcp 2>/dev/null; sleep 2
nohup /home/slaoui/sdv-kuksa/bin/databroker --insecure --address 127.0.0.1 --port 55555 > /home/slaoui/sdv-kuksa/logs/databroker.log 2>&1 &
sleep 4 && ss -Htnl | grep 55555
tail -10 /home/slaoui/sdv-kuksa/logs/databroker.log
```

### Télécharger protos kuksa.val.v2
```bash
cd /home/slaoui/sdv-kuksa
mkdir -p proto/kuksa/val/v2
curl -L -o proto/kuksa/val/v2/val.proto https://raw.githubusercontent.com/eclipse-kuksa/kuksa-proto/main/proto/kuksa/val/v2/val.proto
curl -L -o proto/kuksa/val/v2/types.proto https://raw.githubusercontent.com/eclipse-kuksa/kuksa-proto/main/proto/kuksa/val/v2/types.proto
```

### Générer stubs Python
```bash
cd /home/slaoui/sdv-kuksa
mkdir -p gen
/home/slaoui/sdv-kuksa/.venv/bin/python -m grpc_tools.protoc \
  -I./proto \
  --python_out=./gen \
  --grpc_python_out=./gen \
  proto/kuksa/val/v2/types.proto \
  proto/kuksa/val/v2/val.proto
```

### Activer venv
```bash
cd /home/slaoui/sdv-kuksa && source .venv/bin/activate
```


## 12) Règles strictes pour l'agent
- **Toujours dans le workspace**: travailler exclusivement dans `/home/slaoui/sdv-kuksa/`.
- **kuksa.val.v2 uniquement**: refuser v1/sdv.databroker.v1.
- **Contrat sacré**: ne pas inventer le `.proto` du Databroker. Télécharger et générer.
- **Découplage**: apps -> Databroker SEULEMENT. Pas de lien direct apps <-> coprocesseurs.
- **Provider mindset**: traiter chaque coprocesseur comme un provider pour son domaine VSS.
- **Demande vs réel**: `Set` = demande. Publier **toujours** l'état effectif après application.
- **Minimal d'abord**: valider 1 flux bout-en-bout avant d'enchaîner tout.
- **Pas d'historique**: ne pas bâtir de stockage historique dans le Databroker.
- **Mapping VSS**: normaliser unités + mapper vers chemins VSS corrects via passerelle.
- **Logs clairs**: garder logs/actions compréhensibles.
- **Tests incrémentaux**: test isolé -> intégration.


## 13) Pièges à éviter
- **Mélanger protocole et transport**: Ethernet/TCP/IP = transport, gRPC = protocole applicatif, VSS = sémantique.
- **Croire que CLI v0.7.1 utilise v2 par défaut**: vérifier l'API Python/gRPC plutôt que se fier uniquement au CLI.
- **Publier sans générer stubs**: impossible de parler correctement sans stubs issus de `val.proto`.
- **Connecter apps aux coprocesseurs**: casse le découplage KUKSA (à éviter).
- **Oublier l'état effectif**: si Body applique "verrouiller portes", republier `IsLocked = true`.
- **Tout faire en même temps**: 4 coprocesseurs + tout le reste = chaos. Aller un par un.
- **Chercher à "faire bouger" visuellement dans esmini**: portes/lumières resteront virtuels dans ECU4, normal.
- **Utiliser v1**: déprécié, non cible.


## 14) Checklist de validation
- [ ] Databroker tourne sur `127.0.0.1:55555` en `--insecure`
- [ ] Stubs `kuksa.val.v2` générés dans `gen/`
- [ ] Connexion gRPC établie depuis Python
- [ ] `PublishValue` fonctionne
- [ ] `GetValue` retourne la valeur publiée
- [ ] `Subscribe` fonctionne
- [ ] Passerelle mappe vers chemin VSS
- [ ] Un coprocesseur publie via passerelle vers Databroker
- [ ] Une app consomme **uniquement** depuis Databroker
- [ ] Actuation: `Set` -> application -> état effectif republié
- [ ] Découplage respecté à chaque étape
