#!/usr/bin/env bash
# =============================================================================
# sdv_kuksa - lancement du pipeline sur le JETSON NANO (192.168.10.2)
#
# Usage :
#   ./scripts/nano/launch_nano.sh                 Lance tout, logs affichés ensuite
#   ./scripts/nano/launch_nano.sh --logs=hcp      N'afficher que le HCP (+ databroker/gateway off)
#   ./scripts/nano/launch_nano.sh --logs=gateway,hcp
#   ./scripts/nano/launch_nano.sh --logs=none     Lance tout, n'affiche rien à la fin
#   ./scripts/nano/launch_nano.sh --no-kill       Ne tue pas les anciens processus d'abord
#   ./scripts/nano/launch_nano.sh --stop          Arrête les services Nano du pipeline
#   ./scripts/nano/launch_nano.sh --check         Vérifie que les ports 55555/50051/50052 écoutent
#
# Ctrl+C : arrête TOUS les services du pipeline (plus seulement la vue logs).
#
# Démarrage séquentiel avec 2 s entre chaque étape (les logs sont redirigés
# vers /tmp/sdv_nano_<service>.log ; seuls ceux demandés via --logs sont suivis).
# =============================================================================
set -euo pipefail

REPO="${SDV_REPO:-/home/slaoui/sdv-kuksa}"
SHOW_LOGS="all"
DO_KILL=1
ACTION="launch"

usage() { sed -n '2,16p' "$0"; exit 0; }

for arg in "$@"; do
  case "$arg" in
    --logs=*)  SHOW_LOGS="${arg#*=}" ;;
    --no-kill) DO_KILL=0 ;;
    --stop)    ACTION="stop" ;;
    --check)   ACTION="check" ;;
    -h|--help) usage ;;
    *) echo "option inconnue: $arg" >&2; exit 2 ;;
  esac
done

cd "$REPO"

kill_pipeline() {
  echo "[kill] arrêt des anciens services Nano..."
  fuser -k 55555/tcp 50051/tcp 50052/tcp 2>/dev/null || true
  pkill -f "bin/databroker" 2>/dev/null || true
  pkill -f "abstraction_gateway.py" 2>/dev/null || true
  pkill -f "hcp_orchestre.py" 2>/dev/null || true
  sleep 1
}

check_ports() {
  echo "[check] ports Nano:"
  ss -ltn | grep -E '55555|50051|50052' && echo "  -> tous les ports pipeline écoutent" \
                                         || echo "  -> UN des ports est absent (voir logs /tmp/sdv_nano_*.log)"
}

if [ "$ACTION" = "stop" ];  then kill_pipeline; echo "[stop] fait."; exit 0; fi
if [ "$ACTION" = "check" ]; then check_ports; exit 0; fi
[ "$DO_KILL" = 1 ] && kill_pipeline

PY="$REPO/.venv/bin/python3"
[ -x "$PY" ] || { echo "venv manquant dans $REPO (.venv/bin/python3)" >&2; exit 1; }

# Ctrl+C arrête tout le pipeline (plus seulement la vue de logs)
cleanup() {
  echo
  echo "[sigint] arrêt du pipeline Nano..."
  kill_pipeline
  echo "[sigint] tous les services Nano sont arrêtés."
  exit 0
}
trap cleanup INT TERM

# ---------------------------------------------------------------------------
# Étapes (séquentielles, 2 s entre chacune)
# ---------------------------------------------------------------------------
N=4

progress() {
  local i=$1 label=$2 filled empty
  filled=$(( i * 40 / N )); empty=$(( 40 - filled ))
  printf '\r[%-40s] %d/%d %s\n' "$(printf '%*s' "$filled" '' | tr ' ' '#')$(printf '%*s' "$empty" '' | tr ' ' '-')" "$i" "$N" "$label"
}

step_regen_stubs() {
  if ! "$PY" -c "import sys; sys.path.insert(0,'common'); sys.path.insert(0,'gen'); import sdv_pb2, sdv_pb2_grpc; from kuksa.val.v2 import val_pb2, val_pb2_grpc" 2>/dev/null; then
    echo "[stubs] régénération avec grpcio-tools du venv..."
    "$PY" -m pip install --quiet grpcio-tools
    "$PY" -m grpc_tools.protoc -I proto --python_out=common --grpc_python_out=common proto/sdv.proto
    "$PY" -m grpc_tools.protoc -I proto --python_out=gen proto/kuksa/val/v2/types.proto proto/kuksa/val/v2/val.proto
    "$PY" -c "import sys; sys.path.insert(0,'common'); sys.path.insert(0,'gen'); import sdv_pb2, sdv_pb2_grpc; from kuksa.val.v2 import val_pb2, val_pb2_grpc; print('[stubs] OK')"
  else
    echo "[stubs] OK (déjà générés)"
  fi
}

echo "=== SDV Nano : préparation ==="
step_regen_stubs
echo

echo "=== SDV Nano : lancement séquentiel ==="
progress 1 "Databroker (:55555)..."
nohup ./bin/databroker --address 0.0.0.0 --port 55555 \
  --vss vss/vss.json --disable-authorization --insecure \
  > /tmp/sdv_nano_databroker.log 2>&1 < /dev/null &
sleep 2

progress 2 "Abstraction Gateway (:50051)..."
nohup "$PY" gateway/abstraction_gateway.py \
  --listen 0.0.0.0:50051 --broker 127.0.0.1:55555 \
  --publish-rate 10.0 --print-rate 1.0 --logs \
  > /tmp/sdv_nano_gateway.log 2>&1 < /dev/null &
sleep 2

progress 3 "HCP orchestrateur (:50052)..."
nohup "$PY" hcp/hcp_orchestre.py \
  --listen 0.0.0.0:50052 \
  --ecu1 192.168.10.1:50053 --ecu4 192.168.10.1:50054 \
  --gateway 127.0.0.1:50051 --target-speed 60.0 --logs \
  > /tmp/sdv_nano_hcp.log 2>&1 < /dev/null &
sleep 2

progress 4 "Vérification des ports..."
check_ports

echo
echo "=== SDV Nano : lancé. Logs dans /tmp/sdv_nano_{databroker,gateway,hcp}.log ==="

want() { [ "$SHOW_LOGS" = "all" ] || [[ ",$SHOW_LOGS," == *",$1,"* ]]; }

if [ "$SHOW_LOGS" = "none" ]; then
  echo "(logs masqués, --logs=none)"
  echo "Suivre manuellement : tail -f /tmp/sdv_nano_databroker.log /tmp/sdv_nano_gateway.log /tmp/sdv_nano_hcp.log"
  exit 0
fi

FILES=()
want databroker && FILES+=(/tmp/sdv_nano_databroker.log)
want gateway    && FILES+=(/tmp/sdv_nano_gateway.log)
want hcp        && FILES+=(/tmp/sdv_nano_hcp.log)

if [ "${#FILES[@]}" -eq 0 ]; then
  echo "(aucun service sélectionné dans --logs=$SHOW_LOGS)"
  exit 0
fi

echo "--- Ctrl+C pour ARRÊTER tous les services Nano ---"
tail -f "${FILES[@]}"
