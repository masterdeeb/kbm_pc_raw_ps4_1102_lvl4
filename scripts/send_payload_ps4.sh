#!/usr/bin/env bash
# Linux/macOS 1-Click PS4 11.02 BinLoader Sender (Port 9090)
set -euo pipefail

PS4_IP="${1:-192.168.1.50}"
BIN_PORT="${2:-9090}"
PAYLOAD="kbm_pc_raw.bin"

if [[ ! -f "$PAYLOAD" ]]; then
  echo "ERROR: $PAYLOAD not found! Build with 'make' or download from GitHub Actions."
  exit 1
fi

echo "Sending $PAYLOAD to ${PS4_IP}:${BIN_PORT}..."
python3 - "$PS4_IP" "$BIN_PORT" "$PAYLOAD" << 'PYEOF'
import socket, sys
ip, port, path = sys.argv[1], int(sys.argv[2]), sys.argv[3]
data = open(path, 'rb').read()
with socket.create_connection((ip, port), timeout=10) as s:
    s.sendall(data)
print("Success! Payload sent (" + str(len(data)) + " bytes). Use Shift + PageUp / PageDown (1..10).")
PYEOF
