# syntax=docker/dockerfile:1

FROM ros:humble-ros-base

SHELL ["/bin/bash", "-lc"]

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential cmake git curl \
    python3 python3-venv python3-pip \
    libx11-dev libjpeg-dev zlib1g-dev \
    python3-colcon-common-extensions \
    ros-humble-navigation2 ros-humble-nav2-bringup \
    ros-humble-robot-localization \
    && rm -rf /var/lib/apt/lists/*
    
COPY --from=ghcr.io/astral-sh/uv:latest /uv /usr/local/bin/uv

# uv tuning
ENV UV_LINK_MODE=copy \
    UV_COMPILE_BYTECODE=1

RUN cd /opt && \
    git clone --recursive https://github.com/Mississippi-State-University-OTM/MAVS.git mavs

RUN cd /opt/mavs && \
    mkdir -p build && cd build && \
    cmake -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX=/usr/local \
        -DDEFAULT_DATA_DIR=/opt/mavs/data \
        -DMAVS_USE_CHRONO=OFF \
        -DUSE_MPI=OFF \
        -DUSE_OMP=ON \
        .. && \
    make -j"$(nproc)" && \
    make install

ENV LD_LIBRARY_PATH="$LD_LIBRARY_PATH:/usr/local/lib/" \
    PATH="$PATH:/usr/local/lib"

# --- Build mavs-ros2 in a separate workspace (NOT under /workspaces) ---
RUN mkdir -p /opt/mavs_ws/src && \
    cd /opt/mavs_ws/src && \
    # 1) radar_msgs (required dependency, ROS2 branch) 
    git clone -b ros2 https://github.com/ros-perception/radar_msgs.git && \
    # 2) mavs-ros2 wrapper 
    git clone https://github.com/CGoodin/mavs-ros2.git && \
    # 3) build both in one colcon workspace
    source /opt/ros/$ROS_DISTRO/setup.bash && \
    cd /opt/mavs_ws && \
    colcon build --symlink-install

ARG USERNAME=vscode
ARG USER_UID=1000
ARG USER_GID=1000

RUN groupadd --gid ${USER_GID} ${USERNAME} || true \
    && id -u ${USERNAME} >/dev/null 2>&1 || useradd --uid ${USER_UID} --gid ${USER_GID} -m ${USERNAME}

# --- ROS env for bash shells (base + mavs_ws overlay) ---
RUN echo "source /opt/ros/\$ROS_DISTRO/setup.bash"        >> /home/${USERNAME}/.bashrc && \
    echo "source /opt/mavs_ws/install/setup.bash"         >> /home/${USERNAME}/.bashrc

RUN mkdir -p /workspaces/seminar_project \
    && chown -R ${USER_UID}:${USER_GID} /workspaces

WORKDIR /workspaces/seminar_project

COPY --chown=${USER_UID}:${USER_GID} . .

USER ${USERNAME}

CMD ["bash"]