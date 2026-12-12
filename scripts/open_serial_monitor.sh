#!/usr/bin/env bash
set -e
echo "=================================================="
echo "  Guardian Band — Live Serial Monitor (115200)"
echo "  Commands: c = recalibrate | t = test | r = reset"
echo "=================================================="
PORT=""
while [ -z "$PORT" ]; do
  PORT=$(ls /dev/ttyACM* /dev/ttyUSB* 2>/dev/null | head -n 1 || true)
  if [ -z "$PORT" ]; then
    echo "Waiting for Guardian Band USB-C connection..."
    sleep 1
  fi
done

if command -v arduino-cli >/dev/null 2>&1; then
  ARDUINO_CLI="$(command -v arduino-cli)"
elif [ -x "$HOME/.local/bin/arduino-cli" ]; then
  ARDUINO_CLI="$HOME/.local/bin/arduino-cli"
else
  echo "arduino-cli not found. Install it or set ARDUINO_CLI." >&2
  exit 1
fi

echo "Connected on $PORT — streaming live telemetry:"
exec "$ARDUINO_CLI" monitor -p "$PORT" -c baudrate=115200
