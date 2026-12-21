#!/usr/bin/env bash
# Reversible real-car diagnostic for the DNGA V11 port.
# This is NOT dummy mode. It restores pre-V11 CarInterface canValid semantics
# and the controller emits only neutral replacement frames.
set -euo pipefail

ROOT=/data/openpilot
DROPIN=/etc/systemd/system/g8-openpilot.service.d/60-dnga-pre-v11-passive-diag.conf
SERVICE=g8-openpilot.service
MODE=${1:-status}

cd "$ROOT"

show_status() {
  echo "=== DNGA PRE-V11 PASSIVE DIAG ==="
  if sudo test -f "$DROPIN"; then
    echo "drop-in: PRESENT"
  else
    echo "drop-in: ABSENT"
  fi
  echo "service: $(systemctl is-active "$SERVICE" 2>/dev/null || true)"
  local pid
  pid=$(systemctl show "$SERVICE" -p MainPID --value 2>/dev/null || true)
  if [[ -n "$pid" && "$pid" != "0" && -r "/proc/$pid/environ" ]]; then
    sudo tr '\0' '\n' < "/proc/$pid/environ" | grep '^DNGA_PREV11_PASSIVE_DIAG=' || echo "DNGA_PREV11_PASSIVE_DIAG=0"
  else
    echo "DNGA_PREV11_PASSIVE_DIAG=unknown"
  fi
}

case "$MODE" in
  start)
    test -f /G8 || { echo "Refusing: /G8 marker missing"; exit 1; }
    if [[ -f /run/g8-dummy-onroad/enabled ]] || sudo test -f /etc/systemd/system/g8-openpilot.service.d/50-g8-dummy-onroad.conf; then
      echo "Refusing: dummy mode appears active. Stop dummy mode first."
      exit 1
    fi
    sudo mkdir -p "$(dirname "$DROPIN")"
    printf '%s\n' '[Service]' 'Environment=DNGA_PREV11_PASSIVE_DIAG=1' | sudo tee "$DROPIN" >/dev/null
    sudo systemctl daemon-reload
    sudo systemctl restart "$SERVICE"
    sleep 2
    show_status
    echo
    echo "Diagnostic mode is non-engageable in selfdrived and the DNGA controller sends only neutral replacement frames."
    ;;

  stop)
    sudo rm -f "$DROPIN"
    sudo systemctl daemon-reload
    sudo systemctl restart "$SERVICE"
    sleep 2
    show_status
    ;;

  status)
    show_status
    ;;

  *)
    echo "Usage: $0 {start|stop|status}"
    exit 2
    ;;
esac
