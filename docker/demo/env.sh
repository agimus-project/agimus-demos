# Sourced by the demo scripts: ROS environment, output folder, helpers.
source /opt/ros/humble/setup.bash
source /home/gepetto/agimus_deps_ws/install/setup.bash
source /home/gepetto/ros2_ws/install/setup.bash
DEMO=${DEMO:-$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)}
OUT=${OUT:-$(mktemp -d)}
export OUT DEMO PYTHONUNBUFFERED=1 ROS_LOCALHOST_ONLY=1
# The controller asks for 8 OpenMP threads; more threads than CPUs only spin.
export OMP_THREAD_LIMIT=${OMP_THREAD_LIMIT:-3}
mkdir -p "$OUT"

# start NAME COMMAND...: run in its own process group, log to $OUT/NAME.log
declare -A PIDS=()
start() {
    local name=$1
    shift
    setsid "$@" >"$OUT/$name.log" 2>&1 &
    PIDS[$name]=$!
}

# stop_all: interrupt every started group, then kill what is left
stop_all() {
    local name
    for name in "${!PIDS[@]}"; do kill -INT -- "-${PIDS[$name]}" 2>/dev/null; done
    for _ in $(seq 40); do
        local alive=0
        for name in "${!PIDS[@]}"; do
            kill -0 -- "-${PIDS[$name]}" 2>/dev/null && alive=1
        done
        [ $alive = 0 ] && break
        sleep 0.5
    done
    for name in "${!PIDS[@]}"; do kill -KILL -- "-${PIDS[$name]}" 2>/dev/null; done
    PIDS=()
}
trap stop_all EXIT
