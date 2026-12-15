#!/usr/bin/env bash
set -Eeuo pipefail

DURATION="${1:-120}"
BASE="$HOME/oreva_data/recordings"
TOOLS="$HOME/oreva_data/tools"

CAMERA="$HOME/oreva_data/camera_recorder/camera_recorder"
CLOCK="$TOOLS/clock_mapper.py"
MONITOR="$TOOLS/lidar_duration_monitor.py"
SYNCHRONIZER="$TOOLS/sync_dataset.py"
QOS="$TOOLS/recording_qos.yaml"

if ! [[ "$DURATION" =~ ^[0-9]+$ ]] || (( DURATION < 1 )); then
    echo "Usage: $0 DURATION_SECONDS"
    exit 1
fi

for file in "$CAMERA" "$CLOCK" "$MONITOR" "$SYNCHRONIZER" "$QOS"; do
    if [[ ! -e "$file" ]]; then
        echo "ERROR: Required file not found: $file"
        exit 1
    fi
done

SESSION_NAME="session_$(date +%Y%m%d_%H%M%S)"
SESSION="$BASE/$SESSION_NAME"

mkdir -p "$SESSION"/{camera,lidar,timestamps,logs}

set +u
source /opt/ros/jazzy/setup.bash
source "$HOME/oreva_ws/install/setup.bash"
set -u

CAMERA_PID=""
CLOCK_PID=""
LIDAR_PID=""
CLEANING=0

stop_process() {
    local pid="$1"
    [[ -n "$pid" ]] || return 0

    if kill -0 "$pid" 2>/dev/null; then
        kill -INT "$pid" 2>/dev/null || true
        wait "$pid" 2>/dev/null || true
    fi
}

stop_lidar() {
    local pid="$LIDAR_PID"
    local watchdog=""

    [[ -n "$pid" ]] || return 0

    echo "Stopping rosbag process group..."

    kill -TERM -- "-$pid" 2>/dev/null || true

    (
        sleep 10
        kill -KILL -- "-$pid" 2>/dev/null || true
    ) &
    watchdog=$!

    wait "$pid" 2>/dev/null || true

    kill "$watchdog" 2>/dev/null || true
    wait "$watchdog" 2>/dev/null || true

    LIDAR_PID=""
}

cleanup() {
    local exit_code=$?

    if (( CLEANING )); then
        return
    fi
    CLEANING=1

    trap - INT TERM EXIT

    echo
    echo "========== RECORDING CLEANUP =========="

    stop_lidar

    echo "Stopping camera..."
    stop_process "$CAMERA_PID"
    CAMERA_PID=""

    # Allow the clock mapper to cover the final camera timestamps.
    sleep 1.2

    echo "Stopping clock mapper..."
    stop_process "$CLOCK_PID"
    CLOCK_PID=""

    echo "Recording processes stopped."

    # Synchronize only after all recording files have been finalized.
    if [[ -f "$SESSION/lidar/lidar/metadata.yaml" ]] &&
       [[ -f "$SESSION/camera/manifest.csv" ]] &&
       [[ -f "$SESSION/timestamps/clock_mapping.csv" ]]; then

        echo
        echo "========== SYNCHRONIZATION =========="

        if python3 "$SYNCHRONIZER" \
            --session "$SESSION" \
            --tolerance-ms 100; then
            echo "Synchronization completed."
        else
            echo "ERROR: Synchronization failed."
            if (( exit_code == 0 )); then exit_code=1; fi
        fi
    else
        echo "WARNING: Required recording files are missing; synchronization skipped."
        if (( exit_code == 0 )); then exit_code=1; fi
    fi

    echo
    echo "Session saved at: $SESSION"
    echo "======================================"

    return "$exit_code"
}

trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

echo "Checking live LiDAR publisher..."

TOPIC_INFO=$(ros2 topic info /scan)

if ! grep -q "Publisher count: 1" <<< "$TOPIC_INFO"; then
    echo "ERROR: Live LiDAR publisher not detected."
    exit 1
fi

echo
echo "Starting OREVA synchronized recording"
echo "Session: $SESSION"
echo "Requested LiDAR timestamp duration: $DURATION seconds"

# 1. Start clock mapping.
python3 "$CLOCK" \
    --output "$SESSION/timestamps/clock_mapping.csv" \
    --interval 1 \
    > "$SESSION/logs/clock.log" 2>&1 &
CLOCK_PID=$!

sleep 1

if ! kill -0 "$CLOCK_PID" 2>/dev/null; then
    echo "ERROR: Clock mapper failed to start."
    exit 1
fi

# 2. Start camera recording.
"$CAMERA" "$SESSION/camera" \
    > "$SESSION/logs/camera.log" 2>&1 &
CAMERA_PID=$!

sleep 1

if ! kill -0 "$CAMERA_PID" 2>/dev/null; then
    echo "ERROR: Camera recorder failed to start."
    exit 1
fi

# 3. Start rosbag in its own process group.
setsid ros2 bag record \
    -s mcap \
    -o "$SESSION/lidar/lidar" \
    --qos-profile-overrides-path "$QOS" \
    --topics /scan /tf_static \
    > "$SESSION/logs/lidar.log" 2>&1 &

LIDAR_PID=$!

# 4. Wait until rosbag confirms that subscriptions are active.
echo "Waiting for rosbag subscriptions..."

READY=0
for ((i=0; i<60; i++)); do
    if grep -q "All requested topics are subscribed" \
        "$SESSION/logs/lidar.log"; then
        READY=1
        break
    fi

    if ! kill -0 "$LIDAR_PID" 2>/dev/null; then
        echo "ERROR: rosbag exited before becoming ready."
        cat "$SESSION/logs/lidar.log"
        exit 1
    fi

    sleep 0.5
done

if (( READY == 0 )); then
    echo "ERROR: rosbag subscription readiness timeout."
    exit 1
fi

echo "Rosbag subscriptions are active."

# 5. Start duration monitoring only after rosbag is ready.
echo "Starting LiDAR timestamp duration monitor..."

set +e
timeout --signal=TERM --kill-after=5s "$((DURATION + 60))s" \
    python3 "$MONITOR" \
    --duration "$DURATION" \
    --output "$SESSION/timestamps/duration_result.json" \
    > "$SESSION/logs/duration_monitor.log" 2>&1
MONITOR_STATUS=$?
set -e

cat "$SESSION/logs/duration_monitor.log"

if (( MONITOR_STATUS != 0 )); then
    echo "ERROR: LiDAR duration monitor failed or timed out."
    exit 1
fi

if [[ ! -f "$SESSION/timestamps/duration_result.json" ]]; then
    echo "ERROR: Duration result file was not created."
    exit 1
fi

echo
echo "LiDAR timestamp duration reached."

python3 - "$SESSION/timestamps/duration_result.json" <<'PY'
import json
import sys

with open(sys.argv[1]) as f:
    result = json.load(f)

print("Duration result:")
print(json.dumps(result, indent=2))
PY

echo "Recording window completed. Finalizing files..."
exit 0
