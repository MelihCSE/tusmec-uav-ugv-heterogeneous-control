#!/usr/bin/env bash
set -e

CONTAINERS=$(docker ps -aq --filter "name=tusmec_")
if [ -n "$CONTAINERS" ]; then
    docker rm -f $CONTAINERS
    echo "[SITL] Tum tusmec SITL konteynerleri durduruldu."
else
    echo "[SITL] Calisan tusmec SITL konteyneri yok."
fi