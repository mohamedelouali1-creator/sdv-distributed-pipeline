#!/usr/bin/env bash
# =============================================================================
# sdv_kuksa - lancement du pipeline sur le PC (192.168.10.1)
#
# Usage :
#   ./scripts/pc/launch_pc.sh                  Lance tout, logs affichés ensuite
#   ./scripts/pc/launch_pc.sh --logs=ecu1,ecu3  N'afficher que ECU1 et ECU3
#   ./scripts/pc/launch_pc.sh --logs=none       Lance tout, n'affiche rien à la fin
#   ./scripts/pc/launch_pc.sh --no-kill         Ne tue pas les anciens processus d'abord
#   ./scripts/pc/launch_pc.sh --no-webots       N'ouvre pas Webots
#   ./scripts/pc/launch_pc.sh --no-monitoring   N'ouvre pas le bridge monitoring (8765)
#   ./scripts/pc/launch_pc.sh --no-command      N'ouvre pas le bridge cockpit (8766)
#   ./scripts/pc/launch_pc.sh --no-http         N'ouvre pas le http.server (:8000)
#   ./scripts/pc/launch_pc.sh --no-browser      N'ouvre pas les pages dans le navigateur
#   ./scripts/pc/launch_pc.sh --with-drive-app  Lance aussi l'app Tkinter
#   ./scripts/pc/launch_pc.sh --stop            Arrête les services PC du pipeline
#   ./scripts/pc/launch_pc.sh --check           Vérifie que les ports écoutent
#
# Ctrl+C : arrête TOUS les services du pipeline (plus seulement la vue logs).
#
# Démarrage séquentiel avec 2 s entre chaque étape (les logs sont redirigés
# vers /tmp/sdv_pc_<service>.log ; seuls ceux demandés via --logs sont suivis).
# =============================================================================
set -euo pipefail

REPO="${SDV_REPO:-/home/slaoui/sdv-kuksa}"
SHOW_LOGS="all"
DO_KILL=1
DO_WEBOTS=1
DO_MONITORING=1
DO_COMMAND=1
DO_HTTP=1
DO_BROWSER=1
DO_DRIVE_APP=0
ACTION="launch"

usage() { sed -n '2,20p' "$0"; exit 0; }

for arg in "$@"; do
  case "$arg" in
    --logs=*)       SHOW_LOGS="${arg#*=}" ;;
    --no-kill)      DO_KILL=0 ;;
    --no-webots)    DO_WEBOTS=0 ;;
    --no-monitoring) DO_MONITORING=0 ;;
    --no-command)   DO_COMMAND=0 ;;
    --no-http)      DO_HTTP=0 ;;
    --no-browser)   DO_BROWSER=0 ;;
    --with-drive-app) DO_DRIVE_APP=1 ;;
    --stop)         ACTION="stop" ;;
    --check)        ACTION="check" ;;
    -h|--help)      usage ;;
    *) echo "option inconnue: $arg" >&2; exit 2 ;;
  esac
done

cd "$REPO"

kill_pipeline() {
  echo "[kill] arrêt des anciens services PC..."
  fuser -k 50051/tcp 50052/tcp 50053/tcp 50054/tcp 55555/tcp 8765/tcp 8766/tcp 8000/tcp 6010/udp 2>/dev/null || true
  pkill -x webots-bin 2>/dev/null || true
  pkill -x webots 2>/dev/null || true
  pkill -f "ecu1_dynamics|ecu2_powertrain|ecu3_adas|ecu4_body|sdv_dashboard_bridge|sdv_command_bridge|drive_app|http.server" 2>/dev/null || true
  sleep 1
}

check_ports() {
  echo "[check] ports PC:"
  ss -ltn | grep -E '50053|50054|8765|8766|8000' \
    && echo "  -> ports PC en écoute (50053/50054 ECUs, 8765/8766 bridges, 8000 http)" \
    || echo "  -> des ports manquent (voir logs /tmp/sdv_pc_*.log)"
  pgrep -af "webots-bin" >/dev/null && echo "  -> webots-bin running"
}

if [ "$ACTION" = "stop" ];  then kill_pipeline; echo "[stop] fait."; exit 0; fi
if [ "$ACTION" = "check" ]; then check_ports; exit 0; fi

[ "$DO_KILL" = 1 ] && kill_pipeline

PY="${SDV_PYTHON:-python3}"

# Ctrl+C arrête tout le pipeline (plus seulement la vue de logs)
cleanup() {
  echo
  echo "[sigint] arrêt du pipeline PC..."
  kill_pipeline
  echo "[sigint] tous les services PC sont arrêtés."
  exit 0
}
trap cleanup INT TERM

# ---------------------------------------------------------------------------
# Étapes (séquentielles, 2 s entre chacune)
# ---------------------------------------------------------------------------
N=8
[ "$DO_WEBOTS" = 0 ]   && N=$((N - 1))
[ "$DO_MONITORING" = 0 ] && N=$((N - 1))
[ "$DO_COMMAND" = 0 ]  && N=$((N - 1))
[ "$DO_HTTP" = 0 ]     && N=$((N - 1))
[ "$DO_DRIVE_APP" = 1 ] && N=$((N + 1))

progress() {
  local i=$1 label=$2 filled empty
  filled=$(( i * 40 / N )); empty=$(( 40 - filled ))
  printf '\r[%-40s] %d/%d %s\n' "$(printf '%*s' "$filled" '' | tr ' ' '#')$(printf '%*s' "$empty" '' | tr ' ' '-')" "$i" "$N" "$label"
}

echo "=== SDV PC : lancement séquentiel ==="
i=0

if [ "$DO_WEBOTS" = 1 ]; then
  i=$((i + 1)); progress $i "Webots..."
  SDV_CAMERA_JPEG_QUALITY=85 nohup webots webots/worlds/city_original_dist.wbt \
    > /tmp/sdv_pc_webots.log 2>&1 < /dev/null &
  sleep 4   # Webots a besoin de plus de temps pour ouvrir le monde
fi

i=$((i + 1)); progress $i "ECU1 - Dynamics (:50053)..."
nohup "$PY" coprocessors/dynamics/ecu1_dynamics.py \
  --grpc-listen 0.0.0.0:50053 --gateway 192.168.10.2:50051 \
  --telemetry-rate 20.0 --command-timeout 0.5 --disabled-brake 0.4 \
  --rate 1.0 --logs \
  > /tmp/sdv_pc_ecu1.log 2>&1 < /dev/null &
sleep 2

i=$((i + 1)); progress $i "ECU2 - Powertrain..."
nohup "$PY" coprocessors/powertrain/ecu2_powertrain.py \
  --gateway 192.168.10.2:50051 --telemetry-rate 10.0 --rate 1.0 --logs \
  > /tmp/sdv_pc_ecu2.log 2>&1 < /dev/null &
sleep 2

i=$((i + 1)); progress $i "ECU3 - ADAS..."
nohup "$PY" coprocessors/adas_sensors/ecu3_adas.py \
  --dm 192.168.10.2:50052 --gateway 192.168.10.2:50051 \
  --raw-rate 10 --no-ui --rate 1.0 --logs \
  > /tmp/sdv_pc_ecu3.log 2>&1 < /dev/null &
sleep 2

i=$((i + 1)); progress $i "ECU4 - Body (:50054)..."
nohup "$PY" coprocessors/body/ecu4_body.py \
  --gateway 192.168.10.2:50051 --grpc-listen 0.0.0.0:50054 \
  --command-port 6010 --heartbeat 1.0 --rate 1.0 --logs \
  > /tmp/sdv_pc_ecu4.log 2>&1 < /dev/null &
sleep 2

if [ "$DO_MONITORING" = 1 ]; then
  i=$((i + 1)); progress $i "Bridge monitoring (:8765)..."
  nohup "$PY" apps/sdv_dashboard_bridge.py --listen 127.0.0.1:8765 \
    --broker 192.168.10.2:55555 --gateway 192.168.10.2:50051 \
    --interval 0.1 --jpeg-quality 90 \
    > /tmp/sdv_pc_monitoring.log 2>&1 < /dev/null &
  sleep 2
fi

if [ "$DO_COMMAND" = 1 ]; then
  i=$((i + 1)); progress $i "Bridge cockpit (:8766)..."
  nohup "$PY" apps/sdv_command_bridge.py --listen 127.0.0.1:8766 \
    --hcp 192.168.10.2:50052 --rate 12.0 \
    > /tmp/sdv_pc_command.log 2>&1 < /dev/null &
  sleep 2
fi

if [ "$DO_HTTP" = 1 ]; then
  i=$((i + 1)); progress $i "http.server (:8000)..."
  nohup "$PY" -m http.server 8000 --directory apps \
    > /tmp/sdv_pc_http.log 2>&1 < /dev/null &
  sleep 2
  if [ "$DO_BROWSER" = 1 ]; then
    if command -v xdg-open >/dev/null 2>&1; then
      setsid -f xdg-open http://127.0.0.1:8000/sdv_monitoring_dashboard.html \
        > /tmp/sdv_pc_browser.log 2>&1 < /dev/null || true
      sleep 1
      setsid -f xdg-open http://127.0.0.1:8000/sdv_command_dashboard.html \
        >> /tmp/sdv_pc_browser.log 2>&1 < /dev/null || true
      echo "  -> pages ouvertes dans le navigateur (monitoring + cockpit)"
    else
      echo "  -> xdg-open introuvable : ouvre manuellement"
      echo "     http://127.0.0.1:8000/sdv_monitoring_dashboard.html"
      echo "     http://127.0.0.1:8000/sdv_command_dashboard.html"
    fi
  fi
fi

if [ "$DO_DRIVE_APP" = 1 ]; then
  i=$((i + 1)); progress $i "Drive app (Tkinter)..."
  nohup "$PY" apps/drive_app.py --hcp 192.168.10.2:50052 \
    > /tmp/sdv_pc_drive_app.log 2>&1 < /dev/null &
fi

progress $N "Vérification des ports..."
check_ports

echo
echo "=== SDV PC : lancé. Logs dans /tmp/sdv_pc_{webots,ecu1,ecu2,ecu3,ecu4,monitoring,command,http}.log ==="

want() { [ "$SHOW_LOGS" = "all" ] || [[ ",$SHOW_LOGS," == *",$1,"* ]]; }

if [ "$DO_HTTP" = 1 ]; then
  echo "Dashboards :"
  echo "  monitoring : http://127.0.0.1:8000/sdv_monitoring_dashboard.html"
  echo "  cockpit    : http://127.0.0.1:8000/sdv_command_dashboard.html"
fi

if [ "$SHOW_LOGS" = "none" ]; then
  echo "(logs masqués, --logs=none)"
  echo "Suivre manuellement : tail -f /tmp/sdv_pc_ecu1.log /tmp/sdv_pc_ecu3.log"
  exit 0
fi

FILES=()
want webots     && [ -f /tmp/sdv_pc_webots.log ]     && FILES+=(/tmp/sdv_pc_webots.log)
want ecu1       && FILES+=(/tmp/sdv_pc_ecu1.log)
want ecu2       && FILES+=(/tmp/sdv_pc_ecu2.log)
want ecu3       && FILES+=(/tmp/sdv_pc_ecu3.log)
want ecu4       && FILES+=(/tmp/sdv_pc_ecu4.log)
want monitoring && [ "$DO_MONITORING" = 1 ] && FILES+=(/tmp/sdv_pc_monitoring.log)
want command    && [ "$DO_COMMAND" = 1 ]    && FILES+=(/tmp/sdv_pc_command.log)
want http       && [ "$DO_HTTP" = 1 ]       && FILES+=(/tmp/sdv_pc_http.log)
want drive_app  && [ "$DO_DRIVE_APP" = 1 ]  && FILES+=(/tmp/sdv_pc_drive_app.log)

if [ "${#FILES[@]}" -eq 0 ]; then
  echo "(aucun service sélectionné dans --logs=$SHOW_LOGS)"
  exit 0
fi

echo "--- Ctrl+C pour ARRÊTER tous les services PC ---"
tail -f "${FILES[@]}"
