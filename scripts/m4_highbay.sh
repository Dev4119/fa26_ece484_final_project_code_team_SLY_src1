#!/usr/bin/env bash
# Host entry point for one isolated, fully recorded Highbay experiment.
set -eo pipefail
if [[ $# -lt 2 ]]; then
  echo "Usage: bash scripts/m4_highbay.sh CASE NEW_RESULT_DIRECTORY [trial options] (debug_straight runs the unmarked-start STOP trial)" >&2
  exit 2
fi
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$root"
if [[ "$1" == debug_straight ]]; then
  # Human-facing name for the existing unmarked-start trial with lane handoff and STOP.
  shift
  set -- stop "$@"
fi
if [[ "$1" == suite ]]; then
  if [[ $# -gt 3 || ( $# -eq 3 && "$3" != --field-course ) ]]; then
    echo "Usage: bash scripts/m4_highbay.sh suite NEW_RESULT_DIRECTORY [--field-course]" >&2
    exit 2
  fi
  suite="$2"
  shift 2
  mkdir -p "$(dirname "$suite")"
  mkdir "$suite"
  for trial in bend intrusion repeat; do
    bash scripts/m4_highbay.sh "$trial" "$suite/$trial" "$@" | tee "$suite/$trial.log"
  done
  bash scripts/m4_highbay.sh two_laps "$suite/two_laps" \
    --shorts "$suite/bend" "$suite/intrusion" "$suite/repeat" "$@" | tee "$suite/two_laps.log"
  exit
fi
export SLY_ROS_DOMAIN_ID="${SLY_ROS_DOMAIN_ID:-93}"
exec bash scripts/dev.sh exec bash -c '
  set -eo pipefail
  source /workspace/gem_simulator/install/local_setup.bash
  export PYTHONPATH="$PWD/src/sly_lane_following:/tmp/sly-m4-yolo-deps:${PYTHONPATH:-}"
  export YOLO_CONFIG_DIR=/tmp
  case "$1" in
    bend|intrusion|repeat|two_laps) runner=scripts/m4_lap_trial.py ;;
    *) runner=scripts/run_m4_highbay.py ;;
  esac
  exec /workspace/.venv/bin/python "$runner" "$@"
' m4 "$@"
