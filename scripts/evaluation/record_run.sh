#!/bin/bash
# Record one run of go1_ctrl into its own folder, then convert it to CSV + plots.
#
#   rosrun go1_ctrl record_run.sh LABEL ["free-text note"]
#   (or: bash scripts/evaluation/record_run.sh LABEL ["note"])
#
# Start it AFTER roslaunch (sim.launch or real.launch) and BEFORE pressing any key.
# Press Ctrl+C to stop recording; the conversion then runs automatically.
#
# Result (base folder: $GO1_RUNS_DIR, default ~/go1_runs):
#   ~/go1_runs/2026-12-02_143012_real_walk_pp3/
#       run.bag        raw recording (state_log, state_log_fields, mode)
#       data.csv       one row per control cycle (2 ms), one column per field
#       plots/         overview, joint angles / torques / power, stance forces
#       summary.txt    mode changes and PowerProtect trips
#       params.yaml    every /go1_ctrl parameter at the start of the run (gains, power level...)
#       notes.txt      label, note, date, git branch and commit
set -u

if [ $# -lt 1 ]; then
  echo "usage: $0 LABEL [\"note\"]     e.g.  $0 real_walk_pp3 \"on the ground, power_protect 3\""
  exit 1
fi
LABEL=$(echo "$1" | tr ' /' '__')
NOTE=${2:-}
SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)
BASE=${GO1_RUNS_DIR:-$HOME/go1_runs}
RUN_DIR="$BASE/$(date +%Y-%m-%d_%H%M%S)_$LABEL"
mkdir -p "$RUN_DIR"

{
  echo "label:  $LABEL"
  echo "note:   $NOTE"
  echo "start:  $(date '+%Y-%m-%d %H:%M:%S')"
  echo "branch: $(git -C "$SCRIPT_DIR" rev-parse --abbrev-ref HEAD 2>/dev/null)"
  echo "commit: $(git -C "$SCRIPT_DIR" rev-parse --short HEAD 2>/dev/null)$(git -C "$SCRIPT_DIR" diff --quiet 2>/dev/null || echo ' (with uncommitted changes)')"
} > "$RUN_DIR/notes.txt"

if ! rosparam dump "$RUN_DIR/params.yaml" /go1_ctrl 2>/dev/null; then
  echo "WARNING: could not save the parameters (is roscore / roslaunch running?)"
fi

echo "Recording into $RUN_DIR"
echo "Press Ctrl+C to stop."
# Ctrl+C goes to rosbag (which closes the bag cleanly); this script keeps running to convert.
trap '' INT
( trap - INT; exec rosbag record -O "$RUN_DIR/run.bag" \
    /go1_ctrl/state_log /go1_ctrl/state_log_fields /go1_ctrl/mode )
trap - INT
echo "end:    $(date '+%Y-%m-%d %H:%M:%S')" >> "$RUN_DIR/notes.txt"

# rosbag's recorder can still be closing the file when the command returns (it renames
# run.bag.active to run.bag at the end). Wait up to 30 s for that before checking.
for _ in $(seq 60); do
  [ -s "$RUN_DIR/run.bag" ] && [ ! -e "$RUN_DIR/run.bag.active" ] && break
  sleep 0.5
done

if [ ! -s "$RUN_DIR/run.bag" ]; then
  echo "No bag was written (rosbag may still be finishing: look for run.bag.active)."
  exit 1
fi

echo "Converting..."
python3 "$SCRIPT_DIR/state_log_to_csv.py" "$RUN_DIR/run.bag" --plot --out-dir "$RUN_DIR" \
  | tee "$RUN_DIR/summary.txt"
echo
echo "Done: $RUN_DIR"
