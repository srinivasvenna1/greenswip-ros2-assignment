#!/usr/bin/env bash
# Run a command for a fixed duration and save its raw output to an evidence file.
#
# Usage:
#   scripts/run_logged.sh <output_file> <duration_seconds> <command...>
#
# Example:
#   scripts/run_logged.sh evidence/A_before_hz.txt 10 ros2 topic hz /odometry/filtered
#
# Exit code 124 in the captured output means the command hit the duration limit,
# which is expected for long-running ROS nodes and for `ros2 topic hz`.

set -uo pipefail

if [ "$#" -lt 3 ]; then
  echo "Usage: $0 <output_file> <duration_seconds> <command...>" >&2
  exit 2
fi

out="$1"
shift
dur="$1"
shift

mkdir -p "$(dirname "$out")"

{
  echo "# run_logged.sh"
  echo "# command : $*"
  echo "# duration: ${dur}s"
  echo "# started : $(date -Is)"
  echo "# ------------------------------------------------------------------"
} >"$out"

timeout --signal=INT --kill-after=5 "${dur}" "$@" >>"$out" 2>&1
rc=$?

{
  echo "# ------------------------------------------------------------------"
  echo "# exit_code: ${rc} (124 = duration limit reached, expected for ROS nodes)"
  echo "# finished : $(date -Is)"
} >>"$out"

exit 0
