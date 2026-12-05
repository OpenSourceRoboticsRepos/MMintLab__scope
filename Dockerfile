# Replication image for MMintLab/scope (IROS 2022): CPFGrasp + SCOPE particle
# filters for contact location and in-hand object pose from proprioception.
#
# The paper's rosbags (Google Drive folder linked in data/readme.md) are no
# longer available (HTTP 404), so the default command runs a headless
# synthetic demo that drives the upstream filter code (scripts/cpfgrasp.py,
# scripts/scope.py) with wrenches generated from known ground-truth contacts
# on the bundled object SDF models (models/*.pkl). CPU only; no ROS master.
#
#   docker build --progress=plain -t osrr/mmintlab__scope:demo .
#   docker run --rm --name osrr_scope osrr/mmintlab__scope:demo
#   # options: -e CPF_TRIALS=5 -e SCOPE_TRIALS=3 -e SCOPE_STEPS=5 -e CPF_STEPS_SCOPE=10
#
# With a recorded bag you could run upstream directly (needs a ROS master and
# RViz subscribers, see CLAUDE.md):  source /opt/ws/install/setup.bash && cd /scope/scripts && python3 scope.py ../config/scope.yaml 0
FROM ros:noetic-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive PYTHONUNBUFFERED=1
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-pip python3-numpy python3-scipy python3-matplotlib python3-yaml git \
        ros-noetic-tf ros-noetic-tf2-ros ros-noetic-tf2-geometry-msgs ros-noetic-ros-numpy ros-noetic-rosbag \
        ros-noetic-sensor-msgs ros-noetic-visualization-msgs ros-noetic-message-generation ros-noetic-message-runtime \
    && rm -rf /var/lib/apt/lists/*

# era-appropriate (mid-2022) deps. focal pip 20.0 cannot parse newer pyproject.toml files, so
# upgrade pip first; focal scipy 1.3 lacks Rotation.as_matrix (used upstream) -> scipy 1.8.1
RUN pip3 install --no-cache-dir "pip==23.3.2" && python3 -m pip install --no-cache-dir --default-timeout=120 "numpy==1.22.4" "scipy==1.8.1" "cvxpy==1.2.1" "osqp==0.6.2.post5" "scs==3.2.0" "ecos==2.0.10" "tqdm==4.64.0" \
        "git+https://github.com/MMintLab/mmint_utils.git@591bae9"

# arc_utilities (UM-ARM-Lab) is only imported for reliable_tf; use its python sources
RUN git clone --depth 1 https://github.com/UM-ARM-Lab/arc_utilities.git /opt/arc_utilities

# models/*_vg.pkl are pickled rviz_voxelgrid_visuals_msgs/VoxelgridStamped messages:
# build that message package (UM-ARM-Lab, 2021) so the pickles can be loaded
RUN apt-get update && apt-get install -y --no-install-recommends python3-catkin-tools build-essential \
    && rm -rf /var/lib/apt/lists/* \
    && mkdir -p /opt/ws/src && cd /opt/ws/src \
    && git clone https://github.com/UM-ARM-Lab/rviz_voxelgrid_visuals.git && cd rviz_voxelgrid_visuals && git checkout 7710b06 \
    && cd /opt/ws && . /opt/ros/noetic/setup.sh && catkin config --install \
    && catkin build rviz_voxelgrid_visuals_msgs

COPY . /scope
ENV PYTHONPATH=/scope/docker/shims:/scope/scripts:/opt/arc_utilities/src
WORKDIR /scope/scripts
CMD ["bash", "-c", "source /opt/ws/install/setup.bash && python3 /scope/docker/synthetic_demo.py"]
