#!/bin/bash
# R11: runs the patrol in one world and saves the log in evidence/.
#
#   ./run_demo.sh                        patrol world, Gazebo window
#   ./run_demo.sh patrol_doors_swapped   swapped world
#   ./run_demo.sh patrol false           patrol world, Gazebo server only
#   ./run_demo.sh stand_in               Week 1: the GP1 stand-in robot, no Gazebo
#
# It stops 5 s after "patrol complete" (so the patrol log prints its last
# counts), or after MAX_S seconds (default 600), whichever comes first.

set -m   # job control: the launch gets its own process group, like in a terminal
cd "$(dirname "$0")" # goes to the folder of this script
WORLD="${1:-patrol}"
GUI="${2:-true}"
MAX_S="${MAX_S:-600}"

case "$WORLD" in
    patrol|patrol_doors_swapped|stand_in) ;;
    *) echo "usage: $0 [patrol|patrol_doors_swapped|stand_in] [gui true|false]"; exit 1 ;;
esac

source /opt/ros/jazzy/setup.bash
# the workspace's install/ is next to this script or two folders up (src/<repo>/)
if [ -f install/setup.bash ]; then
    source install/setup.bash
elif [ -f ../../install/setup.bash ]; then
    source ../../install/setup.bash
else
    echo "install/setup.bash not found: build the workspace first"
    exit 1
fi
mkdir -p evidence
LOG="evidence/demo_${WORLD}.log"

export RCUTILS_COLORIZED_OUTPUT=0           # no color codes in the log files
export RCUTILS_LOGGING_BUFFERED_STREAM=0    # writes each log line immediately

: > "$LOG"     # empty the log now, before the loop can read it
if [ "$WORLD" = "stand_in" ]; then
    ros2 launch gp2_patrol stand_in_launch.py > "$LOG" 2>&1 &
else
    ros2 launch gp2_patrol gp2_launch.py world:="$WORLD" gui:="$GUI" > "$LOG" 2>&1 &
fi
LAUNCH_PID=$!
tail -n +1 -f "$LOG" --pid="$LAUNCH_PID" &   # show the log live

for ((second = 0; second < MAX_S; second++)); do
    if grep -q "patrol complete" "$LOG"; then
        sleep 5
        break
    fi
    if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
        break
    fi
    sleep 1
done

kill -INT -- -"$LAUNCH_PID" 2>/dev/null   # Ctrl+C to the whole launch: every node
wait "$LAUNCH_PID" 2>/dev/null
kill -TERM -- -"$LAUNCH_PID" 2>/dev/null  # anything still alive in the group
pkill -f "gz sim" 2>/dev/null   # in case Gazebo outlived the launch

echo
echo "Summary ($LOG):"
grep -E "sent (PAUSE|RESUME)|patrol (paused|resumed|complete)|goal sent|cancel|checkpoint [0-9]+ \(|: found" "$LOG"
grep "patrol log" "$LOG" | tail -n 1

if grep -q "patrol complete" "$LOG"; then
    exit 0
fi
echo "patrol did not complete within ${MAX_S} s"
exit 1
