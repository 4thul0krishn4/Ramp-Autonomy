# Ramp Autonomy, from clone to a running headless stack with no host setup.
#
#   docker build -t ramp-autonomy .
#   docker run --rm -it ramp-autonomy
#
# Headless works out of the box. The GUI needs --gpus all and an X socket from
# the host; see docs/getting-started.md.
#
# Dependencies are not listed here on purpose. All 32 of them are already
# declared across the eight package.xml files, so rosdep resolves them and
# this file cannot go stale when a package.xml changes. The one exception is
# libxtensor-dev, which is a raw apt name with no rosdep definition.
FROM ros:jazzy-ros-base

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

WORKDIR /ws

# Resolve the workspace's own declared dependencies. ros_gz_sim and
# ros_gz_bridge are among them, so this is what pulls Gazebo Harmonic in; there
# are no Gazebo package names written down anywhere to get wrong.
COPY src/ /ws/src/
RUN apt-get update \
    && rosdep install --from-paths /ws/src --ignore-src -r -y \
    && apt-get install -y --no-install-recommends \
        libxtensor-dev \
        python3-numpy python3-yaml python3-scipy python3-pandas \
        python3-matplotlib \
    && rm -rf /var/lib/apt/lists/*

RUN source /opt/ros/jazzy/setup.bash \
    && colcon build --symlink-install

# Warm the Fuel cache. construction_site.sdf pulls nine models on first launch,
# which otherwise lands as a stall on someone's first run and reads like the
# stack hanging. Baking it in costs image size and saves that confusion.
#
# Kept non-fatal: a build behind a proxy or offline should still produce a
# usable image, and the models download on first run as they would have anyway.
RUN source /opt/ros/jazzy/setup.bash \
    && source /ws/install/setup.bash \
    && (timeout 300 gz sim -s -r --iterations 100 \
          /ws/install/ramp_autonomy_gazebo/share/ramp_autonomy_gazebo/worlds/construction_site.sdf \
        || echo "Fuel pre-warm skipped; models will download on first run")

# The validation suite, after the build so editing a script does not trigger a
# rebuild. Reproducing a run is most of the reason to want this image, and the
# analysis scripts need to be in it to do that.
COPY validation/ /ws/validation/
COPY docs/ /ws/docs/
COPY requirements.txt /ws/requirements.txt
COPY docker-entrypoint.sh /usr/local/bin/
RUN chmod +x /usr/local/bin/docker-entrypoint.sh

ENTRYPOINT ["/usr/local/bin/docker-entrypoint.sh"]
CMD ["ros2", "launch", "ramp_autonomy_bringup", "ramp_autonomy_bringup.launch.py", \
     "world:=sharp", "headless:=true"]
