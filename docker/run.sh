#!/bin/bash
# Run the full SAR demo in the uav-sar container and collect logs/videos.
#   bash docker/run.sh [OUTPUT_DIR]          (default: ./demo_output)
# Interactive shell instead:  docker run -it --rm --device /dev/dri uav-sar bash
set -e
OUT="$(realpath -m "${1:-./demo_output}")"; mkdir -p "$OUT"
docker run --rm --name uav-sar-demo --device /dev/dri --shm-size=2g --group-add "$(getent group render | cut -d: -f3)" --group-add "$(getent group video | cut -d: -f3)" \
  -v "$OUT":/out -v "$(cd "$(dirname "$0")/.." && pwd)":/home/user/ardupilot-ros2-uav-sar:ro -e MODE="${MODE:-readme}" uav-sar bash /home/user/ardupilot-ros2-uav-sar/docker/sar_demo.sh
