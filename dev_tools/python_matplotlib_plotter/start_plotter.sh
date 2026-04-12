#!/bin/zsh

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
PORT="${1:-/dev/cu.usbserial-310}"
BAUD="${2:-115200}"
MAX_POINTS="${3:-200}"

cd "$SCRIPT_DIR"

if ! python3 -c "import serial, matplotlib" >/dev/null 2>&1; then
  echo "Missing Python packages. Run: python3 -m pip install -r requirements.txt"
  exit 1
fi

echo "Starting serial plotter"
echo "Port: $PORT"
echo "Baud: $BAUD"
echo "Max points: $MAX_POINTS"

if lsof "$PORT" >/dev/null 2>&1; then
  echo ""
  echo "Serial port is busy: $PORT"
  echo "Close Serial Monitor or any other app using this port, then try again."
  echo ""
  lsof "$PORT"
  exit 1
fi

python3 serial_plotter.py --port "$PORT" --baud "$BAUD" --max-points "$MAX_POINTS"
