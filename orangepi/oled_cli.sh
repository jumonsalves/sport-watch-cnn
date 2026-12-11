#!/usr/bin/env bash
# Script rápido para controlar la OLED de la ESP32-S3 desde la terminal de la Orange Pi
# Uso:
#   ./oled_cli.sh screen 1
#   ./oled_cli.sh screen 2
#   ./oled_cli.sh text "HOLA PROFE"
#   ./oled_cli.sh clear

set -e
CMD="$1"
VAL="$2"

case "$CMD" in
  screen)
    PAYLOAD="{\"cmd\":\"screen\",\"value\":${VAL:-1}}"
    ;;
  text)
    if [ -z "$VAL" ]; then
      echo "Uso: $0 text \"MENSAJE\""
      exit 1
    fi
    # Escapa comillas dobles simples
    SAFE_VAL=$(printf '%s' "$VAL" | sed 's/"/\\"/g')
    PAYLOAD="{\"cmd\":\"text\",\"value\":\"${SAFE_VAL}\"}"
    ;;
  clear)
    PAYLOAD='{"cmd":"clear"}'
    ;;
  *)
    echo "Uso: $0 {screen 1|screen 2|text \"MENSAJE\"|clear}"
    exit 1
    ;;
esac

docker exec telemetry-mosquitto mosquitto_pub -t esp32/cmd/oled -m "$PAYLOAD"
echo "[OK] Enviado a esp32/cmd/oled -> $PAYLOAD"
