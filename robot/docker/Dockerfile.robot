# either ubuntu:24.04 / nvidia CUDA, or Jetson intermediary from Dockerfile.l4t-stack-base (see robot-l4t in compose).
ARG BASE_IMAGE
# ============================================================
# Stage 1 — builder: compile/download everything
# ============================================================
FROM ${BASE_IMAGE:-ubuntu:24.04} AS builder

# Re-declare ARGs (Docker ARGs do not persist across FROM)
ARG BASE_IMAGE
ARG REAL_ROBOT
ARG UPDATE_FLAGS="-o Acquire::AllowInsecureRepositories=true -o Acquire::AllowDowngradeToInsecureRepositories=true"
ARG INSTALL_FLAGS="-o APT::Get::AllowUnauthenticated=true"
ARG TARGET_ARCH=x86_64

ARG PIP_VERSION=24.0
ARG PYTHON_VERSION=3.12

ARG ROS_DISTRO=jazzy
ENV ROS_DISTRO=${ROS_DISTRO}

# from https://github.com/athackst/dockerfiles/blob/main/ros2/jazzy.Dockerfile
ENV DEBIAN_FRONTEND=noninteractive

SHELL ["/bin/bash", "-c"]

# Install language
RUN apt-get ${UPDATE_FLAGS} update && apt-get ${INSTALL_FLAGS} install -y \
  locales \
  && locale-gen en_US.UTF-8 \
  && update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8 \
  && rm -rf /var/lib/apt/lists/*
ENV LANG=en_US.UTF-8

# Install timezone
RUN ln -fs /usr/share/zoneinfo/UTC /etc/localtime \
  && export DEBIAN_FRONTEND=noninteractive \
  && apt-get ${UPDATE_FLAGS} update \
  && apt-get ${INSTALL_FLAGS} install -y tzdata \
  && dpkg-reconfigure --frontend noninteractive tzdata \
  && rm -rf /var/lib/apt/lists/*

# Install common programs
RUN apt-get ${UPDATE_FLAGS} update && apt-get ${INSTALL_FLAGS} install -y --no-install-recommends \
  emacs \
  curl \
  gnupg2 \
  lsb-release \
  sudo \
  software-properties-common \
  wget \
  iputils-ping \
  net-tools \
  bind9-host \
  && rm -rf /var/lib/apt/lists/*

# Install ROS2
RUN sudo add-apt-repository universe \
  && curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg \
  && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null \
  && apt-get ${UPDATE_FLAGS} update -y && apt-get ${INSTALL_FLAGS} install -y --no-install-recommends \
  ros-${ROS_DISTRO}-desktop \
  python3-argcomplete \
  && rm -rf /var/lib/apt/lists/*

ENV AMENT_PREFIX_PATH=/opt/ros/${ROS_DISTRO}
ENV COLCON_PREFIX_PATH=/opt/ros/${ROS_DISTRO}
ENV LD_LIBRARY_PATH=/opt/ros/${ROS_DISTRO}/lib/${TARGET_ARCH}-linux-gnu:/opt/ros/${ROS_DISTRO}/lib
ENV PATH=/opt/ros/${ROS_DISTRO}/bin:$PATH
ENV PYTHONPATH=/opt/ros/${ROS_DISTRO}/local/lib/python${PYTHON_VERSION}/dist-packages:/opt/ros/${ROS_DISTRO}/lib/python${PYTHON_VERSION}/site-packages
ENV ROS_PYTHON_VERSION=3
ENV ROS_VERSION=2
ENV ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
ENV DEBIAN_FRONTEND=
# ========================

# Install dev tools (includes build-time tools: cmake, build-essential)
RUN apt update && apt install -y --no-install-recommends \
  vim nano tree \
  cmake build-essential \
  less htop jq \
  python3-pip \
  python3-rosdep \
  tmux \
  gdb \
  xvfb \
  && rm -rf /var/lib/apt/lists/*

# Freeze pip and setuptools versions (ignore-installed: apt-shipped wheel/setuptools have no pip RECORD).
RUN python3 -m pip install --no-cache-dir --break-system-packages --ignore-installed --upgrade \
  "pip==${PIP_VERSION}" \
  "setuptools==79.0.1" \
  wheel

# Install any additional ROS2 packages.
# MAVROS >= 2.16 is enforced below. 2.15.x drops px4_config.yaml plugin
# parameters (mavros#2294). 2.15.0-2.16.x also nest plugin topics under the UAS
# node name (mavros#2310, fixed in 2.17); interface.launch.py compensates for that
# per installed version (mavros_launch_namespace).
RUN apt update -y && apt install -y --no-install-recommends \
  ros-dev-tools \
  ros-${ROS_DISTRO}-mavros \
  ros-${ROS_DISTRO}-mavros-extras \
  ros-${ROS_DISTRO}-tf2* \
  ros-${ROS_DISTRO}-stereo-image-proc \
  ros-${ROS_DISTRO}-image-view \
  ros-${ROS_DISTRO}-topic-tools \
  ros-${ROS_DISTRO}-grid-map \
  ros-${ROS_DISTRO}-domain-bridge \
  ros-${ROS_DISTRO}-rosbag2-storage-mcap \
  ros-${ROS_DISTRO}-xacro \
  ros-${ROS_DISTRO}-ament-package \
  python3-colcon-common-extensions \
  && rm -rf /var/lib/apt/lists/* \
  && dpkg --compare-versions "$(dpkg-query -W -f='${Version}' ros-${ROS_DISTRO}-mavros)" ge 2.16 \
  || { echo "MAVROS >= 2.16 required: 2.15.x silently drops px4_config.yaml plugin parameters (mavros#2294)" >&2; exit 1; }

RUN /opt/ros/${ROS_DISTRO}/lib/mavros/install_geographiclib_datasets.sh

# Install Python dependencies (unconditional)
# Note: numpy>=1.26 required for Python 3.12 compatibility
# Using --ignore-installed to avoid conflicts with system packages
RUN pip3 install --break-system-packages --ignore-installed \
  "pytest==7.4.*" \
  empy==3.3.4 \
  future \
  # matplotlib stays: dev-script consumer + published-image behavior
  # (its resolver also pulls pillow transitively)
  matplotlib==3.8.4 \
  # kept <2.0 conservatively; audit consumers before relaxing
  numpy~=1.26.4 \
  wheel \
  pyyaml \
  requests \
  # setup tools must be <80 for Jazzy https://github.com/ros2/ros2/issues/1702#issuecomment-3007929996
  setuptools==79.0.1 \
  # scipy stays: position_setpoint_pub
  scipy

# Keep pytest < 8.1. ROS Jazzy launch_testing still implements
# pytest_pycollect_makemodule(path=...), which pluggy rejects after pytest 8.1
# removed the py.path hook argument (PluginValidationError on colcon test).
RUN python3 -m pip install --no-cache-dir --break-system-packages \
  "pytest>=7.4,<8.1"

# TMux config
RUN git clone --depth 1 https://github.com/tmux-plugins/tpm /root/.tmux/plugins/tpm

# Install eProsima DDS Router
# System library dependencies (Asio, TinyXML2, OpenSSL, yaml-cpp)
RUN apt update && apt install -y --no-install-recommends \
  libasio-dev libtinyxml2-dev libssl-dev libyaml-cpp-dev \
  && rm -rf /var/lib/apt/lists/*

# Clone sources and build + install globally into /usr/local. Pinned to v3.4.0
RUN mkdir -p /tmp/DDS-Router/src \
  && cd /tmp/DDS-Router \
  && wget https://raw.githubusercontent.com/eProsima/DDS-Router/v3.4.0/ddsrouter.repos \
  && vcs import src < ddsrouter.repos \
  && colcon build --merge-install --install-base /usr/local \
  && rm -rf /tmp/DDS-Router

# Cleanup
RUN apt autoremove -y \
  && apt clean -y \
  && rm -rf /var/lib/apt/lists/*


# ============================================================
# Stage 2 — runtime: lean final image
# ============================================================
FROM ${BASE_IMAGE:-ubuntu:24.04} AS runtime

# Re-declare ARGs (Docker ARGs do not persist across FROM)
ARG BASE_IMAGE
ARG REAL_ROBOT
ARG UPDATE_FLAGS="-o Acquire::AllowInsecureRepositories=true -o Acquire::AllowDowngradeToInsecureRepositories=true"
ARG INSTALL_FLAGS="-o APT::Get::AllowUnauthenticated=true"
ARG TARGET_ARCH=x86_64

ARG PIP_VERSION=24.0
ARG PYTHON_VERSION=3.12

ARG ROS_DISTRO
ENV ROS_DISTRO=${ROS_DISTRO}

ENV DEBIAN_FRONTEND=noninteractive

SHELL ["/bin/bash", "-c"]

# Install language
RUN apt-get ${UPDATE_FLAGS} update && apt-get ${INSTALL_FLAGS} install -y \
  locales \
  && locale-gen en_US.UTF-8 \
  && update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8 \
  && rm -rf /var/lib/apt/lists/*
ENV LANG=en_US.UTF-8

# Install timezone
RUN ln -fs /usr/share/zoneinfo/UTC /etc/localtime \
  && export DEBIAN_FRONTEND=noninteractive \
  && apt-get ${UPDATE_FLAGS} update \
  && apt-get ${INSTALL_FLAGS} install -y tzdata \
  && dpkg-reconfigure --frontend noninteractive tzdata \
  && rm -rf /var/lib/apt/lists/*

# Install common programs
RUN apt-get ${UPDATE_FLAGS} update && apt-get ${INSTALL_FLAGS} install -y --no-install-recommends \
  emacs \
  curl \
  gnupg2 \
  lsb-release \
  sudo \
  software-properties-common \
  wget \
  iputils-ping \
  net-tools \
  bind9-host \
  && rm -rf /var/lib/apt/lists/*

# Install ROS2
RUN sudo add-apt-repository universe \
  && curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg \
  && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null \
  && apt-get ${UPDATE_FLAGS} update -y && apt-get ${INSTALL_FLAGS} install -y --no-install-recommends \
  ros-${ROS_DISTRO}-desktop \
  python3-argcomplete \
  && rm -rf /var/lib/apt/lists/*

ENV AMENT_PREFIX_PATH=/opt/ros/${ROS_DISTRO}
ENV COLCON_PREFIX_PATH=/opt/ros/${ROS_DISTRO}
ENV LD_LIBRARY_PATH=/opt/ros/${ROS_DISTRO}/lib/${TARGET_ARCH}-linux-gnu:/opt/ros/${ROS_DISTRO}/lib
ENV PATH=/opt/ros/${ROS_DISTRO}/bin:$PATH
ENV PYTHONPATH=/opt/ros/${ROS_DISTRO}/local/lib/python${PYTHON_VERSION}/dist-packages:/opt/ros/${ROS_DISTRO}/lib/python${PYTHON_VERSION}/site-packages
ENV ROS_PYTHON_VERSION=3
ENV ROS_VERSION=2
ENV ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
ENV DEBIAN_FRONTEND=
# ========================

# Install runtime dev tools. (The compile toolchain — cmake, build-essential —
# still arrives below via ros-dev-tools: the runtime image keeps it because
# `bws` builds the ROS workspace inside this container.)
RUN apt update && apt install -y --no-install-recommends \
  vim nano tree \
  less htop jq \
  python3-pip \
  python3-yaml \
  python3-empy \
  python3-rosdep \
  tmux \
  xvfb \
  && rm -rf /var/lib/apt/lists/*

# Freeze pip and setuptools versions (ignore-installed: apt-shipped wheel/setuptools have no pip RECORD).
RUN python3 -m pip install --no-cache-dir --break-system-packages --ignore-installed --upgrade \
  "pip==${PIP_VERSION}" \
  "setuptools==79.0.1" \
  wheel

# Install runtime ROS2 packages. ros-dev-tools pulls in the compile toolchain
# (cmake, build-essential) — deliberate, since `bws` builds in-container.
# (ros-*-grid-map pulls CGAL in as a transitive dependency where it needs it.)
# foxglove-bridge was dropped from the robot image (the GCS image installs its
# own); per-robot Foxglove returns later as an opt-in stack include.
RUN apt update -y && apt install -y --no-install-recommends \
  ros-dev-tools \
  ros-${ROS_DISTRO}-mavros \
  ros-${ROS_DISTRO}-mavros-extras \
  ros-${ROS_DISTRO}-tf2* \
  ros-${ROS_DISTRO}-stereo-image-proc \
  ros-${ROS_DISTRO}-image-view \
  ros-${ROS_DISTRO}-topic-tools \
  ros-${ROS_DISTRO}-grid-map \
  ros-${ROS_DISTRO}-domain-bridge \
  ros-${ROS_DISTRO}-rosbag2-storage-mcap \
  ros-${ROS_DISTRO}-xacro \
  ros-${ROS_DISTRO}-ament-package \
  python3-colcon-common-extensions \
  && rm -rf /var/lib/apt/lists/* \
  && dpkg --compare-versions "$(dpkg-query -W -f='${Version}' ros-${ROS_DISTRO}-mavros)" ge 2.16 \
  || { echo "MAVROS >= 2.16 required: 2.15.x silently drops px4_config.yaml plugin parameters (mavros#2294)" >&2; exit 1; }

# Install emoji font support and refresh font cache
RUN apt-get update && apt-get install -y --no-install-recommends \
  fonts-noto-color-emoji \
  fontconfig \
  && fc-cache -f -v \
  && rm -rf /var/lib/apt/lists/*

# MAVROS requires geographiclib-tools to be installed for any offboard control to work.
RUN apt-get update \
  && apt-get install -y --no-install-recommends geographiclib-tools \
  && /opt/ros/${ROS_DISTRO}/lib/mavros/install_geographiclib_datasets.sh \
  && test -f /usr/share/GeographicLib/geoids/egm96-5.pgm \
  && rm -rf /var/lib/apt/lists/*

# Install DDS Router runtime library dependencies + OpenVDB
RUN apt update && apt install -y --no-install-recommends \
  libtinyxml2-dev libssl-dev libyaml-cpp-dev \
  libopenvdb-dev \
  && rm -rf /var/lib/apt/lists/*

# Install Foxglove Studio desktop app only for non-real-robot images
RUN if [ "${REAL_ROBOT}" != "true" ] && [ "$(dpkg --print-architecture)" = "amd64" ]; then \
      wget -q https://get.foxglove.dev/desktop/latest/foxglove-studio-latest-linux-amd64.deb -O /tmp/foxglove-studio.deb && \
      apt-get ${UPDATE_FLAGS} update && \
      apt-get ${INSTALL_FLAGS} install -y --no-install-recommends /tmp/foxglove-studio.deb && \
      rm /tmp/foxglove-studio.deb; \
    else \
      echo "Skipping Foxglove Studio install (REAL_ROBOT=${REAL_ROBOT}, arch=$(dpkg --print-architecture))"; \
    fi && \
    rm -rf /var/lib/apt/lists/*

# Add ability to SSH
RUN apt-get ${UPDATE_FLAGS} update && apt-get ${INSTALL_FLAGS} install -y --no-install-recommends \
  openssh-server \
  && rm -rf /var/lib/apt/lists/*
RUN mkdir /var/run/sshd

# Default local planner dep: the asm_mighty module (MIGHTY, pinned by the
# full_default / lite_default / lite_offload_global stacks) reads its solver
# config with the header-only nlohmann json library. It is installed in the
# base image so the default stack builds with no module dependency layer (the
# module declares no deps of its own). Other modules' deps enter the image via
# their own tier-1/2 layers (airstack module lock --build) — e.g. asm_droan's
# assimp/EGL/GLFW/GLM link deps for droan_gl.
RUN apt-get ${UPDATE_FLAGS} update && apt-get ${INSTALL_FLAGS} install -y --no-install-recommends \
  nlohmann-json3-dev \
  && rm -rf /var/lib/apt/lists/*

# Copy build artifacts from the builder stage
# /opt/ros/jazzy is NOT copied — runtime installs the same packages via apt
# /usr/local/lib/python3.12 is NOT copied separately — it is covered by /usr/local/lib below
# /usr/local/include is copied to provide OpenVDB (and DDS Router) headers for in-container colcon builds
COPY --from=builder /usr/local/bin            /usr/local/bin
COPY --from=builder /usr/local/lib            /usr/local/lib
COPY --from=builder /usr/local/include        /usr/local/include
COPY --from=builder /root/.tmux               /root/.tmux

# Password is airstack
RUN echo 'root:airstack' | chpasswd \
  && sed -i 's/#PermitRootLogin prohibit-password/PermitRootLogin yes/' /etc/ssh/sshd_config \
  && sed -i 's/#PasswordAuthentication yes/PasswordAuthentication yes/' /etc/ssh/sshd_config \
  && sed 's@session\s*required\s*pam_loginuid.so@session optional pam_loginuid.so@g' -i /etc/pam.d/sshd

EXPOSE 22

WORKDIR /root/AirStack/robot/ros_ws

