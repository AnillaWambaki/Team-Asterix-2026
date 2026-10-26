#!/usr/bin/env bash
# Installs and enables the asterix-robot boot service. Run on the Pi:
#   ~/RDJ-2026/src/mission/systemd/install.sh            install + enable (starts at next boot)
#   ~/RDJ-2026/src/mission/systemd/install.sh --now      ...and start it now
#   ~/RDJ-2026/src/mission/systemd/install.sh --remove   stop, disable and remove it
set -e
UNIT=asterix-robot.service
SRC="$(cd "$(dirname "$0")" && pwd)/$UNIT"

if [[ "${1:-}" == "--remove" ]]; then
  sudo systemctl disable --now "$UNIT" || true
  sudo rm -f "/etc/systemd/system/$UNIT"
  sudo systemctl daemon-reload
  echo "$UNIT removed"
  exit 0
fi

sudo cp "$SRC" "/etc/systemd/system/$UNIT"
sudo systemctl daemon-reload
sudo systemctl enable "$UNIT"
if [[ "${1:-}" == "--now" ]]; then
  sudo systemctl restart "$UNIT"
fi
echo "$UNIT enabled - logs: journalctl -u asterix-robot -f"
