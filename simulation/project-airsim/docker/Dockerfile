FROM osrf/ros:jazzy-desktop-full

WORKDIR /root

# ── Layers shared verbatim with simulation/ms-airsim/docker/Dockerfile ──────
# Keep these first and byte-identical so both sim images reuse the same
# (slow) PX4 SITL build layers from the build cache.
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-pip tmux vim wget curl unzip \
    ros-jazzy-mavros ros-jazzy-tf2-ros ros-jazzy-tf2-geometry-msgs \
    libvulkan1 \
    && rm -rf /var/lib/apt/lists/*

# PX4 SITL
ARG PX4_VERSION="v1.16.1"
RUN git clone --branch ${PX4_VERSION} --recursive https://github.com/PX4/PX4-Autopilot.git
# numpy<2: PX4's requirements pull the newest pandas, and pandas >= 3 needs
# numpy >= 2, which pip cannot install over the Debian numpy 1.26 that the
# ROS Jazzy Python packages are built against ("Cannot uninstall numpy").
RUN echo "numpy<2" > /tmp/pip-constraints.txt \
    && cd PX4-Autopilot && PIP_CONSTRAINT=/tmp/pip-constraints.txt \
       Tools/setup/ubuntu.sh --no-nuttx --no-sim-tools
RUN cd PX4-Autopilot && make px4_sitl_default
# ── end shared layers ────────────────────────────────────────────────────────

RUN apt-get update && apt-get install -y --no-install-recommends \
    cmake ninja-build g++ libeigen3-dev \
    python3-jinja2 python3-yaml p7zip-full \
    vulkan-tools netcat-openbsd iproute2 sudo \
    && rm -rf /var/lib/apt/lists/*

# Project AirSim C++ client library, compiled from a PINNED shallow+sparse
# clone (no Project AirSim source is vendored in the AirStack repo, and none
# survives in this image: the source and build trees are deleted in the same
# layer). REF is the release tag; SHA must equal the tag's commit, so a
# moved/re-pointed tag fails the build instead of silently changing the
# client. Bump both together with PROJECT_AIRSIM_RELEASE (the env zips the
# entrypoint downloads) — the client and the packaged sim must match.
ARG PROJECT_AIRSIM_REF="v1.1.0"
ARG PROJECT_AIRSIM_SHA="be18449c8305641a6bf0d6061f8fd7f405371354"
RUN git clone --depth 1 --filter=blob:none --sparse --branch "${PROJECT_AIRSIM_REF}" \
        https://github.com/iamaisim/ProjectAirSim.git /tmp/pas \
    && cd /tmp/pas \
    && test "$(git rev-parse HEAD)" = "${PROJECT_AIRSIM_SHA}" \
    && git sparse-checkout set --no-cone \
        /client/cpp/ /core_sim/include/ /core_sim/src/ \
        /client/python/example_user_scripts/sim_config/ /docs/license.md \
    && cmake -S client/cpp -B /tmp/pas-build -G Ninja \
        -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
        -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
        -DCMAKE_INSTALL_PREFIX=/opt/projectairsim \
    && cmake --build /tmp/pas-build --parallel \
    && cmake --install /tmp/pas-build \
    && echo "${PROJECT_AIRSIM_REF} ${PROJECT_AIRSIM_SHA}" > /opt/projectairsim/SOURCE_PIN \
    && rm -rf /tmp/pas /tmp/pas-build
ENV PROJECT_AIRSIM_CLIENT_ROOT=/opt/projectairsim

# Non-root user for the Unreal binary (UE refuses to run as root).
RUN useradd -m -s /bin/bash -G sudo pas && \
    echo 'pas ALL=(ALL) NOPASSWD:ALL' >> /etc/sudoers && \
    echo "source /opt/ros/jazzy/setup.bash" >> /home/pas/.bashrc

RUN echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc

# tmux plugin manager (tpm)
RUN git clone --depth 1 https://github.com/tmux-plugins/tpm /root/.tmux/plugins/tpm

COPY entrypoint.sh /root/entrypoint.sh
RUN chmod +x /root/entrypoint.sh

WORKDIR /root
