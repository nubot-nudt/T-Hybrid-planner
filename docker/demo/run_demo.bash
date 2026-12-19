#!/usr/bin/env bash
# Headless T-Hybrid A* benchmark on the bundled hybrid map.
# Starts the planner (demo.launch), runs plan_eval.py, stops the planner.
set -u
REPO=/home/nubot/T-Hybrid-planner
# shellcheck disable=SC1091
source "${REPO}/devel/setup.bash"
OUT="${DEMO_OUT:-$(mktemp -d)}"
mkdir -p "${OUT}"
export DEMO_OUT="${OUT}"
# The planner re-reads this hard-coded file on every query; start from the original.
cp "${REPO}/docker/demo/terrainData.orig.txt" "${REPO}/src/data/terrainData.txt"

roslaunch "${REPO}/docker/demo/demo.launch" > "${OUT}/planner.log" 2>&1 &
LAUNCH_PID=$!
python3 "${REPO}/docker/demo/plan_eval.py"
STATUS=$?
kill -INT "${LAUNCH_PID}" 2>/dev/null
wait "${LAUNCH_PID}" 2>/dev/null
cp "${REPO}/docker/demo/terrainData.orig.txt" "${REPO}/src/data/terrainData.txt"
echo "[demo] planner TIME lines (ms, as printed by planner.cpp):"
grep -o "TIME in ms: [0-9.]*" "${OUT}/planner.log" | awk '{print $4}' | tr '\n' ' '
echo
echo "[demo] outputs in ${OUT}"
exit "${STATUS}"
