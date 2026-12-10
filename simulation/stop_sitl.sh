#!/usr/bin/env bash
set -e

CONTAINERS=$(docker ps -aq --filter "name=tusmec_")
if [ -n "$CONTAINERS" ]; then
    docker rm -f $CONTAINERS
    echo "[SITL] All SITL containers are stopped."
else
    echo "[SITL] All working SITL are not exist."
fi