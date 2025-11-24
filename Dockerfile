# syntax=docker/dockerfile:1

FROM ros:humble-ros-base

########################################
# Stage 1 — Build MAVS from source
########################################
FROM ros:humble-ros-base AS mavs_builder

SHELL ["/bin/bash", "-lc"]

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential cmake git curl \
    libx11-dev libjpeg-dev zlib1g-dev \
    python3 python3-pip \
    && rm -rf /var/lib/apt/lists/*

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

########################################
# Stage 2 — Build mavs-ros2 workspace
########################################
FROM ros:humble-ros-base AS ros_builder

SHELL ["/bin/bash", "-lc"]

RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-colcon-common-extensions \
    libjpeg-dev libx11-dev \
    git \
    && rm -rf /var/lib/apt/lists/*

COPY --from=mavs_builder /usr/local /usr/local
COPY --from=mavs_builder /opt/mavs /opt/mavs

ENV PATH="/usr/local/bin:${PATH}" \
    LD_LIBRARY_PATH="/usr/local/lib:${LD_LIBRARY_PATH}"

RUN mkdir -p /opt/mavs_ws/src && \
    cd /opt/mavs_ws/src && \
    git clone -b ros2 https://github.com/ros-perception/radar_msgs.git && \
    git clone https://github.com/CGoodin/mavs-ros2.git && \
    source /opt/ros/$ROS_DISTRO/setup.bash && \
    cd /opt/mavs_ws && \
    colcon build --symlink-install


########################################
# Stage 3 — Final Runtime Image
########################################
FROM ros:humble-ros-base

SHELL ["/bin/bash", "-lc"]

RUN apt-get update && apt-get install -y --no-install-recommends \
    python3 python3-pip python3-venv python3-tk \
    libx11-dev libjpeg-dev zlib1g-dev \
    ros-humble-navigation2 ros-humble-nav2-bringup \
    ros-humble-robot-localization \
    && rm -rf /var/lib/apt/lists/*

COPY --from=mavs_builder /usr/local /usr/local
COPY --from=mavs_builder /opt/mavs /opt/mavs

COPY --from=ros_builder /opt/mavs_ws /opt/mavs_ws

ENV PATH="/usr/local/bin:${PATH}" \
    LD_LIBRARY_PATH="/usr/local/lib:${LD_LIBRARY_PATH}"


########################################
# Create vscode user
########################################
ARG USERNAME=vscode
ARG USER_UID=1000
ARG USER_GID=1000
ARG WORKSPACE=/workspaces/seminar_project

RUN groupadd --gid ${USER_GID} ${USERNAME} || true && \
    id -u ${USERNAME} >/dev/null 2>&1 || \
    useradd --uid ${USER_UID} --gid ${USER_GID} -m ${USERNAME}

RUN echo 'source /opt/ros/$ROS_DISTRO/setup.bash' >> /home/${USERNAME}/.bashrc && \
    echo 'source /opt/mavs_ws/install/setup.bash' >> /home/${USERNAME}/.bashrc && \
    echo 'export PATH="/usr/local/bin:$PATH"' >> /home/${USERNAME}/.bashrc

RUN chmod 755 /usr/local/bin/mavs_gui.sh

########################################
# Workspace mount point
########################################
RUN mkdir -p ${WORKSPACE} && \
    chown -R ${USERNAME}:${USERNAME} /workspaces

WORKDIR ${WORKSPACE}

COPY --chown=${USERNAME}:${USERNAME} . .

USER ${USERNAME}

ENV BAG_PATH=${WORKSPACE}"/bags"

CMD ["bash"]