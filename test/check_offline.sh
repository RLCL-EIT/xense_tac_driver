#!/usr/bin/env bash
# Isolated SDK substitute. No host IPC, networking, or device mounts.
set -euo pipefail
image=${1:-xense-tac-driver:dev}
revision=$(docker image inspect --format '{{index .Config.Labels "org.opencontainers.image.revision"}}' "$image")
[[ $revision == dev || $revision =~ ^[0-9a-f]{40}$ ]]
docker run --rm --network=none --pull=never --entrypoint bash \
    --shm-size=512m --user "$(id -u):$(id -g)" \
    --tmpfs /work:mode=1777,exec --tmpfs /run/xense-calibration:mode=1777,size=16m \
    -e HOME=/work -e TMPDIR=/work -e DRIVER_COMMIT="$revision" \
    -e FASTRTPS_DEFAULT_PROFILES_FILE=/test/local_shm.xml \
    -v "$(cd "$(dirname "$0")" && pwd):/test:ro" -w /work "$image" -ec '
        source /opt/xense_interfaces/setup.bash
        source /opt/xensesdk/env/setup_xensesdk.sh
        g++ -std=c++17 -fPIC -shared -I/opt/fr3_xense/include /test/fake_client.cpp -o client.so
        exec python3 -B /test/check_offline.py'
