# Bobik workstation ROS 2 image (ROS 2 Lyrical on Ubuntu 26.04, same Ubuntu as the host).
# Build and run through docker/ros.sh; see docker/README.md.

ARG ROS_DISTRO=lyrical

# ---------------------------------------------------------------------------
# libzmq with the draft API (RADIO/DISH over UDP). Ubuntu's libzmq is built
# without drafts, but bobik_driver and bobik_bridge use zmq_msg_set_group/zmq_join.
# ---------------------------------------------------------------------------
FROM ros:${ROS_DISTRO} AS zmq
ARG ZMQ_VERSION=4.3.5
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake curl ca-certificates \
    && rm -rf /var/lib/apt/lists/*
RUN curl -fsSL https://github.com/zeromq/libzmq/releases/download/v${ZMQ_VERSION}/zeromq-${ZMQ_VERSION}.tar.gz \
        | tar xz -C /tmp \
    && cmake -S /tmp/zeromq-${ZMQ_VERSION} -B /tmp/zmq-build \
        -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/opt/zmq \
        -DENABLE_DRAFTS=ON -DBUILD_TESTS=OFF -DWITH_LIBSODIUM=OFF -DWITH_DOCS=OFF \
        -DCMAKE_POLICY_VERSION_MINIMUM=3.5 \
    && cmake --build /tmp/zmq-build -j"$(nproc)" \
    && cmake --install /tmp/zmq-build

# ---------------------------------------------------------------------------
# Main image
# ---------------------------------------------------------------------------
FROM ros:${ROS_DISTRO}
ARG ROS_DISTRO
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# ROS packages the Bobik stack uses (legacy launch file + plan phases 1-5).
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-${ROS_DISTRO}-rviz2 \
        ros-${ROS_DISTRO}-rviz-imu-plugin \
        ros-${ROS_DISTRO}-xacro \
        ros-${ROS_DISTRO}-robot-state-publisher \
        ros-${ROS_DISTRO}-joint-state-publisher \
        ros-${ROS_DISTRO}-joint-state-publisher-gui \
        ros-${ROS_DISTRO}-robot-localization \
        ros-${ROS_DISTRO}-navigation2 \
        ros-${ROS_DISTRO}-nav2-bringup \
        ros-${ROS_DISTRO}-slam-toolbox \
        ros-${ROS_DISTRO}-rosbridge-server \
        ros-${ROS_DISTRO}-teleop-twist-keyboard \
        ros-${ROS_DISTRO}-tf2-geometry-msgs \
        ros-${ROS_DISTRO}-tf2-tools \
        ros-${ROS_DISTRO}-rqt \
        ros-${ROS_DISTRO}-rqt-common-plugins \
        ros-${ROS_DISTRO}-rmw-zenoh-cpp \
    && rm -rf /var/lib/apt/lists/*

# Build tools and libraries for the Bobik packages; Mesa for RViz on the AMD GPU.
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake gdb git less nano sudo bash-completion iproute2 iputils-ping \
        python3-pip python3-pytest python3-aiohttp \
        cppzmq-dev libboost-dev \
        libgl1-mesa-dri libglx-mesa0 mesa-vulkan-drivers \
    && rm -rf /var/lib/apt/lists/*

# Draft-API libzmq goes to /usr/local, where bobik_bridge's CMakeLists expects it
# (target_link_libraries(... /usr/local/lib/libzmq.so)). Ubuntu's libzmq5 is also
# installed (BehaviorTree.CPP for Nav2 needs it); both are 4.3.5 with the same ABI,
# the draft build only exports more symbols. /usr/local/lib comes first in the
# loader cache and /usr/local/include first for the compiler, so every process
# gets the draft build. The check fails the image build if that ever changes.
COPY --from=zmq /opt/zmq/ /usr/local/
RUN ldconfig \
    && test "$(ldconfig -p | awk '/libzmq.so.5 / && !f {print $NF; f=1}')" = /usr/local/lib/libzmq.so.5 \
    && test "$(nm -D /usr/local/lib/libzmq.so.5 | grep -c ' T zmq_join$')" = 1

# A user with the host UID/GID, so files in the bind-mounted workspace stay owned
# by the host user. Ubuntu images already have "ubuntu" at 1000: rename it.
ARG USERNAME=honza
ARG USER_UID=1000
ARG USER_GID=1000
RUN set -e; \
    if getent group "${USER_GID}" >/dev/null; then \
        groupmod -n "${USERNAME}" "$(getent group "${USER_GID}" | cut -d: -f1)"; \
    else groupadd -g "${USER_GID}" "${USERNAME}"; fi; \
    if getent passwd "${USER_UID}" >/dev/null; then \
        usermod -l "${USERNAME}" -d "/home/${USERNAME}" -m -g "${USER_GID}" \
            "$(getent passwd "${USER_UID}" | cut -d: -f1)"; \
    else useradd -m -u "${USER_UID}" -g "${USER_GID}" -s /bin/bash "${USERNAME}"; fi; \
    echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME}; \
    chmod 0440 /etc/sudoers.d/${USERNAME}

ENV ROS_DISTRO=${ROS_DISTRO} \
    QT_QPA_PLATFORM=xcb \
    RCUTILS_COLORIZED_OUTPUT=1

COPY entrypoint.sh /usr/local/bin/bobik-entrypoint
COPY bashrc /etc/bobik.bashrc
RUN chmod 0755 /usr/local/bin/bobik-entrypoint \
    && echo 'source /etc/bobik.bashrc' >> /etc/bash.bashrc

USER ${USERNAME}
WORKDIR /home/${USERNAME}
ENTRYPOINT ["/usr/local/bin/bobik-entrypoint"]
CMD ["bash"]
