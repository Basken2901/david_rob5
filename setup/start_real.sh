#!/usr/bin/env bash
set -e

# go to ../docker relative to this script, wherever it's called from
cd "$(dirname "$0")/../docker"

# fresh X11 cookie for the current SSH session
XAUTH=/tmp/.docker.xauth
rm -f "$XAUTH"; touch "$XAUTH"
xauth nlist "$DISPLAY" | sed -e 's/^..../ffff/' | xauth -f "$XAUTH" nmerge -

# the laptop's IP = the machine we're SSH'd in from
export PEER_IP="${SSH_CLIENT%% *}"
echo "DISPLAY=$DISPLAY  laptop IP=$PEER_IP"

docker compose -f docker_real-compose.yml up -d --force-recreate
docker exec -it david_docker_real bash
