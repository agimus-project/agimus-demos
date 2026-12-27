# Sourced by the run scripts: optional joint model for the simulated robot.
#   JOINT_FRICTION="f1 ... f7"  Coulomb friction [N m] (URDF: 0.2 for each joint)
#   JOINT_DAMPING=d             viscous damping [N m s/rad] (URDF: 0.003)
#   JOINT_ARMATURE=a            motor inertia [kg m^2] (Gazebo has none)
# The values go into a copy of franka_description in $OUT, found first by the
# launch files; the package itself is not changed. Without any variable nothing
# is done.
if [ -n "${JOINT_FRICTION:-}${JOINT_DAMPING:-}${JOINT_ARMATURE:-}" ]; then
    python3 "$DEMO/joint_model.py" "$OUT/joint_model" || exit 1
    export AMENT_PREFIX_PATH="$OUT/joint_model:$AMENT_PREFIX_PATH"
fi
