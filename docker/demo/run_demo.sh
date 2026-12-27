#!/bin/bash
# Run and score the demos: run_demo.sh [pd|mpc|collision|deburring|diffusion]...
# Without arguments all of them. Recordings and logs go to $OUT.
source "$(dirname "$0")/env.sh"
trap - EXIT # nothing is started from this shell itself
stages=("$@")
[ $# = 0 ] && stages=(pd mpc collision deburring diffusion)
summary="" failed=0

score() { # score STAGE COMMAND...
    local stage=$1
    shift
    if "$@"; then
        summary+="  $stage PASS"
    else
        summary+="  $stage FAIL"
        failed=1
    fi
}

for stage in "${stages[@]}"; do
    echo "[demo] === $stage ==="
    case $stage in
    pd)
        "$DEMO/run_motion.sh" pd agimus_demo_02_simple_pd_plus 0.5 25
        score pd python3 "$DEMO/evaluate.py" pd "$OUT/pd.npz"
        ;;
    mpc)
        "$DEMO/run_motion.sh" mpc agimus_demo_03_mpc_dummy_traj 0.2 30
        score mpc python3 "$DEMO/evaluate.py" mpc "$OUT/mpc.npz"
        ;;
    collision)
        "$DEMO/run_motion.sh" collision agimus_demo_08_collision_avoidance 0.2 80
        score collision python3 "$DEMO/evaluate.py" collision "$OUT/collision.npz"
        ;;
    deburring)
        "$DEMO/run_deburring.sh" deburring 0.2 hpp
        score deburring python3 "$DEMO/evaluate.py" deburring "$OUT/deburring.npz"
        ;;
    diffusion)
        # The robot and workpiece descriptions come from a recording of demo 07.
        if [ ! -f "$OUT/deburring.npz" ]; then
            SEQUENCE_LIMIT=5 "$DEMO/run_deburring.sh" deburring 0.2 hpp
        fi
        score diffusion python3 "$DEMO/diffusion_check.py" "$OUT/deburring.npz"
        ;;
    *)
        echo "[demo] unknown stage $stage"
        exit 2
        ;;
    esac
done
echo "[demo] stages:$summary"
if [ $failed = 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit $failed
