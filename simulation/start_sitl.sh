#!/usr/bin/env bash
set -e

NUM_UAV=${1:-1}
NUM_UGV=${2:-1}
IMAGE_NAME="tusmec-sitl:latest"

# Home baslangic koordinati (lat, lon, alt, heading)
BASE_LAT="42.3900"
BASE_LON="-71.1476"
BASE_ALT="14"

# Imaj yoksa once otomatik derle
if ! docker image inspect "$IMAGE_NAME" >/dev/null 2>&1; then
    echo "[SITL] Docker image not found, building..."
    docker build --platform linux/amd64 -t "$IMAGE_NAME" "$(dirname "$0")"
fi

INSTANCE=0

# --- UAV (ArduCopter) Konteynerleri ---
for ((i=1; i<=NUM_UAV; i++)); do
    SYSID=$((INSTANCE + 1))
    PORT_QGC=$((5760 + INSTANCE * 10))
    PORT_APP=$((5762 + INSTANCE * 10))
    LON=$(awk "BEGIN {printf \"%.6f\", $BASE_LON + ($INSTANCE * 0.00012)}")
    NAME="tusmec_uav_${i}"

    docker rm -f "$NAME" >/dev/null 2>&1 || true
    docker run -d --rm --name "$NAME" --platform linux/amd64 \
        -p "${PORT_QGC}:${PORT_QGC}" -p "${PORT_APP}:${PORT_APP}" \
        "$IMAGE_NAME" \
        /usr/local/bin/arducopter -S -I"${INSTANCE}" \
        --home "${BASE_LAT},${LON},${BASE_ALT},0" \
        --model + --defaults /usr/local/etc/copter.parm --sysid "${SYSID}" >/dev/null

    echo "[SITL] Started: ${NAME} | SYSID=${SYSID} | QGC=TCP:${PORT_QGC} | APP=TCP:${PORT_APP}"
    INSTANCE=$((INSTANCE + 1))
done

# --- UGV (ArduRover) Konteynerleri ---
for ((i=1; i<=NUM_UGV; i++)); do
    SYSID=$((INSTANCE + 1))
    PORT_QGC=$((5760 + INSTANCE * 10))
    PORT_APP=$((5762 + INSTANCE * 10))
    LON=$(awk "BEGIN {printf \"%.6f\", $BASE_LON + ($INSTANCE * 0.00012)}")
    NAME="tusmec_ugv_${i}"

    docker rm -f "$NAME" >/dev/null 2>&1 || true
    docker run -d --rm --name "$NAME" --platform linux/amd64 \
        -p "${PORT_QGC}:${PORT_QGC}" -p "${PORT_APP}:${PORT_APP}" \
        "$IMAGE_NAME" \
        /usr/local/bin/ardurover -S -I"${INSTANCE}" \
        --home "${BASE_LAT},${LON},${BASE_ALT},0" \
        --model rover --defaults /usr/local/etc/rover.parm --sysid "${SYSID}" >/dev/null

    echo "[SITL] Started: ${NAME} | SYSID=${SYSID} | QGC=TCP:${PORT_QGC} | APP=TCP:${PORT_APP}"
    INSTANCE=$((INSTANCE + 1))
done

echo "[SITL] Total ${NUM_UAV} UAV + ${NUM_UGV} UGV ready. To stop: ./simulation/stop_sitl.sh"