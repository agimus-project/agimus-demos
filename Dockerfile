# Agimus demos (Franka arm, torque MPC) in Gazebo, headless and CPU only.
#
#   docker build -t osrr/agimus-project__agimus-demos:demo .
#   docker run --rm --cpus=3 --memory=24g osrr/agimus-project__agimus-demos:demo
#
# Starts from the authors' own development image (public registry, pinned by
# digest), which has Pinocchio, Crocoddyl, mim_solvers, force_feedback_mpc, HPP,
# Gazebo Fortress and the packages of franka.repos and agimus_dev.repos built in.
FROM gitlab.laas.fr:4567/agimus-project/agimus_dev_container@sha256:e9ce5b4bd3ae6287dba50c009d049ab06424d7893a4a4a6d6743f093d8656a0d

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# The image has trimesh 5, which cannot be imported with Ubuntu's NumPy 1.21;
# Pinocchio's visualisers import it, so `import crocoddyl` fails without this.
RUN python3 -m pip install --no-cache-dir "trimesh==4.4.9" "numpy==1.21.5"

# Versions from agimus_demo_07_deburring/README.md, CPU wheels
RUN python3 -m pip install --no-cache-dir --retries 10 --timeout 60 \
        --index-url https://download.pytorch.org/whl/cpu "torch==2.11.0"
RUN python3 -m pip install --no-cache-dir --retries 10 "numpy==1.21.5" \
        "pytorch-lightning==2.6.1" "diffusers==0.37.1"

# Three incompatibilities between the packages of the image; see the script
COPY docker/patch_dependencies.py /tmp/patch_dependencies.py
RUN python3 /tmp/patch_dependencies.py /home/gepetto/agimus_deps_ws/install

# Demo 07 imports hpp.gepetto, which hpp-gepetto-viewer 8 (in the image) renamed
# to pyhpp_gepetto. Add the Python files of the commit pinned in planning.repos.
RUN git init -q /tmp/viewer && cd /tmp/viewer \
    && git fetch -q --depth 1 https://github.com/humanoid-path-planner/hpp-gepetto-viewer \
        f6ab9c49b95ca827df9b66af3ee7f53ec88b98c8 \
    && git checkout -q FETCH_HEAD \
    && sudo cp -r src/hpp/gepetto /usr/local/lib/python3.10/site-packages/hpp/ \
    && cd / && rm -rf /tmp/viewer

COPY --chown=gepetto:gepetto . /home/gepetto/ros2_ws/src/agimus-demos

# Git LFS files (diffusion weights, stored trajectories): a clone without
# git-lfs has 130-byte pointers, so fetch the objects they name.
RUN python3 /home/gepetto/ros2_ws/src/agimus-demos/docker/fetch_lfs.py \
        /home/gepetto/ros2_ws/src/agimus-demos

RUN source /opt/ros/humble/setup.bash \
    && source /home/gepetto/agimus_deps_ws/install/setup.bash \
    && cd /home/gepetto/ros2_ws \
    && MAKEFLAGS=-j2 colcon build --merge-install --parallel-workers 1 \
        --packages-select agimus_demo_02_simple_pd_plus agimus_demo_03_mpc_dummy_traj \
            agimus_demo_07_deburring agimus_demo_08_collision_avoidance \
            agimus_demos_common agimus_demos_controllers \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    && rm -rf build log

# Optional motor inertia for the simulated joints, see docker/demo/joint_model.sh
RUN cmake -S /home/gepetto/ros2_ws/src/agimus-demos/docker/demo/armature -B /tmp/armature \
        -DCMAKE_BUILD_TYPE=Release \
    && cmake --build /tmp/armature \
    && sudo install -D -m 755 /tmp/armature/libjoint_armature.so /opt/osrr/libjoint_armature.so \
    && rm -rf /tmp/armature

USER gepetto
ENV DEMO=/home/gepetto/ros2_ws/src/agimus-demos/docker/demo
CMD ["/bin/bash", "-c", "exec $DEMO/run_demo.sh"]
