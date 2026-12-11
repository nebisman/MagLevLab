#!/usr/bin/env bash
# Compila y sube el sketch adelanto_control_maglev a una Waveshare ESP32-S3-Zero usando arduino-cli.
# Si falta arduino-cli, el core esp32 o alguna libreria, los instala antes de compilar.
#
# Uso:
#   ./compile_upload_lev.sh              # detecta el puerto automaticamente
#   ./compile_upload_lev.sh /dev/ttyUSB0 # usa el puerto indicado
#   ./compile_upload_lev.sh -c           # solo compila, no sube
#   ./compile_upload_lev.sh -i           # solo instala arduino-cli, el core y las librerias
#
# Variables opcionales:
#   FQBN          placa y opciones (por defecto esp32:esp32:waveshare_esp32_s3_zero, que envia Serial
#                 por el USB nativo; para una ESP32-S3 con conversor USB-serie como CH340 o CP2102
#                 use FQBN=esp32:esp32:esp32s3)
#   CORE_VERSION  version del core esp32 a instalar (por defecto 3.3.7, probada con este sketch)
#   BINDIR        donde instalar arduino-cli (por defecto ~/.local/bin)

set -euo pipefail

SKETCH_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
FQBN="${FQBN:-esp32:esp32:waveshare_esp32_s3_zero}"
CORE="esp32:esp32"
CORE_VERSION="${CORE_VERSION:-3.3.7}"
BINDIR="${BINDIR:-$HOME/.local/bin}"
SOLO_COMPILAR=0
SOLO_INSTALAR=0
PORT=""

# URL del gestor de placas de Espressif; arduino-cli la lee de esta variable sin tocar su archivo de configuracion
export ARDUINO_BOARD_MANAGER_ADDITIONAL_URLS="https://espressif.github.io/arduino-esp32/package_esp32_index.json"

# librerias que usa adelanto_control_maglev.ino; por ahora ninguna porque el sensor y el actuador son
# funciones dummy. Agregar aqui las del sensor y el actuador reales, p. ej. "Nombre@version"
LIBRERIAS=(
)

for arg in "$@"; do
    case "$arg" in
        -c|--compilar) SOLO_COMPILAR=1 ;;
        -i|--instalar) SOLO_INSTALAR=1 ;;
        -h|--help)     sed -n '2,16p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *)             PORT="$arg" ;;
    esac
done

instalar_arduino_cli() {
    # puede estar instalado pero fuera del PATH (por ejemplo si ~/.local/bin no se agrega en esta shell)
    export PATH="$BINDIR:$HOME/bin:$HOME/.local/bin:$PATH"
    command -v arduino-cli >/dev/null && return

    echo "==> Instalando arduino-cli en $BINDIR"
    command -v curl >/dev/null || { echo "Error: se necesita curl para instalar arduino-cli (sudo apt install curl)" >&2; exit 1; }
    mkdir -p "$BINDIR"
    curl -fsSL https://raw.githubusercontent.com/arduino/arduino-cli/master/install.sh | BINDIR="$BINDIR" sh
    command -v arduino-cli >/dev/null || { echo "Error: no se pudo instalar arduino-cli" >&2; exit 1; }
    echo "    Agregue $BINDIR al PATH para usar arduino-cli fuera de este script"
}

instalar_core() {
    if arduino-cli core list | grep -q "^$CORE "; then
        return
    fi
    echo "==> Instalando el core $CORE${CORE_VERSION:+@$CORE_VERSION} (descarga grande, puede tardar varios minutos)"
    arduino-cli core update-index
    arduino-cli core install "$CORE${CORE_VERSION:+@$CORE_VERSION}"
}

instalar_librerias() {
    local instaladas lib faltantes=()
    [[ ${#LIBRERIAS[@]} -eq 0 ]] && return
    instaladas="$(arduino-cli lib list)"
    for lib in "${LIBRERIAS[@]}"; do
        # se compara solo el nombre, sin la version
        grep -q "^${lib%@*} " <<<"$instaladas" || faltantes+=("$lib")
    done
    [[ ${#faltantes[@]} -eq 0 ]] && return

    echo "==> Instalando librerias: ${faltantes[*]}"
    arduino-cli lib update-index
    arduino-cli lib install "${faltantes[@]}"
}

instalar_arduino_cli
instalar_core
instalar_librerias

if [[ $SOLO_INSTALAR -eq 1 ]]; then
    echo "==> Entorno listo"
    exit 0
fi

echo "==> Compilando $SKETCH_DIR ($FQBN)"
arduino-cli compile --fqbn "$FQBN" "$SKETCH_DIR"

if [[ $SOLO_COMPILAR -eq 1 ]]; then
    exit 0
fi

if [[ -z "$PORT" ]]; then
    if command -v jq >/dev/null; then
        # preferimos un dispositivo de Espressif (VID 0x303A); si no hay, el primer puerto serie
        PUERTOS_JSON="$(arduino-cli board list --format json)"
        PORT="$(jq -r '[.detected_ports[]? | select(.port.protocol == "serial")]
                       | (map(select(.port.properties.vid == "0x303A")) + .)
                       | .[0].port.address // empty' <<<"$PUERTOS_JSON")"
    else
        # sin jq tomamos el primer puerto serie de la tabla
        PORT="$(arduino-cli board list | awk '$2 == "serial" { print $1; exit }')"
    fi
    if [[ -z "$PORT" ]]; then
        echo "Error: no se encontro ninguna placa conectada. Indique el puerto: $0 /dev/ttyUSB0" >&2
        exit 1
    fi
fi

echo "==> Subiendo a $PORT"
if ! arduino-cli upload --fqbn "$FQBN" -p "$PORT" "$SKETCH_DIR"; then
    # la ESP32-S3-Zero usa el USB nativo; si el programa en la placa lo bloquea hay que entrar a modo descarga a mano
    echo "Error al subir. Mantenga presionado BOOT, presione y suelte RESET (EN), suelte BOOT y vuelva a intentarlo." >&2
    exit 1
fi
echo "==> Listo"
# los mensajes de arranque salen antes de que se abra el monitor; con un conversor USB-serie (CH340,
# CP2102) los primeros caracteres pueden verse como basura: son restos recibidos a la velocidad de
# carga (921600 baud) mientras la placa arrancaba
echo "==> Monitor serie a 115200 baud (Ctrl+C para salir). Presione RESET (EN) para ver los mensajes de arranque."
arduino-cli monitor -p "$PORT" -c baudrate=115200
