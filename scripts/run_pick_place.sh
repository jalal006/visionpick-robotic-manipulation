#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "$0")/.."
source scripts/common.sh
dir=$(mktemp -d logs/pick-place-XXXXXX)
echo "Run directory: $dir"
python3 scripts/verify_pick_place.py --run-dir "$dir" &
observer=$!
trap 'kill "$observer" 2>/dev/null || true; wait "$observer" 2>/dev/null || true' EXIT
for i in {1..100}; do
  [[ -f "$dir/observer.ready" ]] && break
  kill -0 "$observer"
  sleep .1
done
[[ -f "$dir/observer.ready" ]] || { echo "Observer did not receive Gazebo truth"; exit 1; }
controller_status=0
python3 scripts/pick_place.py --log "$dir/cycle.jsonl" || controller_status=$?
wait "$observer" || exit 1
exit "$controller_status"
