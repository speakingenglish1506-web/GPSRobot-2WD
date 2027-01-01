#!/usr/bin/env bash
source /opt/ros/jazzy/setup.bash
set -Eeuo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export GPSROBOT_MANUAL_GROUND=1 GPSROBOT_MANUAL_GROUND_LIVE=0 GPSROBOT_MANUAL_INTEGRATION=1
export GPSROBOT_MANUAL_STAND_TEST=0 GPSROBOT_BENCH_MOTORS=0 GPSROBOT_HEADING_STAND_TEST=0 GPSROBOT_RVIZ=0
case "${1:-dry}" in
 dry) ;;
 live) [[ "${2:-}" == GROUND ]] || { echo 'Use live GROUND only with motor power OFF and local power cutoff.'; exit 1; }
       echo 'SPEED S1 LIVE: motor power OFF at startup; supervised closed flat area only.'
       export GPSROBOT_MANUAL_GROUND_LIVE=1 ;;
 *) echo 'Use dry or live GROUND'; exit 2 ;;
esac
exec ros2 launch "$HERE/gpsrobot_manual_speed_s1.launch.py"
