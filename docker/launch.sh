#!/bin/bash
set -e
source /opt/xense_interfaces/local_setup.bash
set -u
export AMENT_PREFIX_PATH=/opt/fr3_xense:${AMENT_PREFIX_PATH:-}
export LD_LIBRARY_PATH=/opt/fr3_xense/lib:${LD_LIBRARY_PATH:-}
if [[ -d /run/xense-calibration ]]; then
    export TMPDIR=/run/xense-calibration
fi
umask 077
exec "$@" "capture_only:=${XENSE_CAPTURE_ONLY:?}"
