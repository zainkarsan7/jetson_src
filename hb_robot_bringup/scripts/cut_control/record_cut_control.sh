#!/usr/bin/env bash
# Run on the Jetson in a terminal with the ROS workspace already sourced.
set -euo pipefail
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ ${1:-} == --check ]]; then
  exec python3 "$script_dir/record_metadata.py" check "$script_dir"
fi
experiment=${1:-weld_recut}
case "$experiment" in
  *[!a-zA-Z0-9_-]*|'') printf 'Use a simple label, e.g. weld_recut or contact_loss.\n' >&2; exit 2 ;;
esac
python3 "$script_dir/record_metadata.py" check "$script_dir"
output_root=${CUT_CONTROL_OUTPUT_ROOT:-/ssd/data}
mkdir -p "$output_root"
run_dir=$(mktemp -d "$output_root/cut_control_${experiment}_$(date +%Y%m%d_%H%M%S)_XXXXXX")
for file in record_qos.yaml topics.regex expected_topics.json record_cut_control.sh record_metadata.py; do
  cp "$script_dir/$file" "$run_dir/$file"
done
printf '%s\n' "$experiment" > "$run_dir/experiment.txt"
python3 "$run_dir/record_metadata.py" prepare "$run_dir" > "$run_dir/snapshot.log" 2>&1 ||
  printf 'Configuration snapshot incomplete; see %s/snapshot.log\n' "$run_dir" >&2
finalize() {
  result=$?
  trap - EXIT
  python3 "$run_dir/record_metadata.py" finalize "$run_dir" >> "$run_dir/snapshot.log" 2>&1 ||
    printf 'Final snapshot incomplete; see %s/snapshot.log\n' "$run_dir" >&2
  printf '\nSaved %s\nCoverage report: %s/coverage.txt\n' "$run_dir" "$run_dir"
  exit "$result"
}
trap finalize EXIT
# Keep the shell alive for finalization after Ctrl+C. rosbag remains foreground
# and receives SIGINT itself; tee ignores SIGINT so closing diagnostics survive.
trap ':' INT
printf 'Recording to %s/bag\nStart before the BT. Ctrl+C closes the bag and collects TSV/FBL logs.\n' "$run_dir"
set +e
ros2 bag record -s mcap --max-cache-size 67108864 \
  --include-hidden-topics \
  --qos-profile-overrides-path "$run_dir/record_qos.yaml" \
  -o "$run_dir/bag" --regex "$(cat "$run_dir/topics.regex")" 2>&1 | tee -i "$run_dir/recorder.log"
result=${PIPESTATUS[0]}
set -e
exit "$result"
