#!/bin/bash
# Bobik ROS 2 in containers. See docker/README.md.
#
#   ros.sh image             build (or rebuild) the image
#   ros.sh shell             interactive shell in a new container (ROS sourced, `cb` builds)
#   ros.sh build [args]      colcon build --symlink-install [args] of the workspace
#   ros.sh run CMD...        run one command, e.g. `ros.sh run ros2 topic list`
#   ros.sh rviz              RViz with the Bobik config
#   ros.sh up SERVICE...     start services in the background (bridge, description, rosbridge)
#   ros.sh down              stop and remove all Bobik containers
#   ros.sh logs [SERVICE]    follow logs
#   ros.sh ps                list running Bobik containers
set -euo pipefail

DOCKER_DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
export BOBIK_ROOT="${BOBIK_ROOT:-$(cd "${DOCKER_DIR}/../.." && pwd)}"
export BOBIK_WS="${BOBIK_WS:-${BOBIK_ROOT}/ros_ws}"
export BOBIK_USER="$(id -un)" BOBIK_UID="$(id -u)" BOBIK_GID="$(id -g)"
export VIDEO_GID="$(getent group video | cut -d: -f3)"
export RENDER_GID="$(getent group render | cut -d: -f3)"
export ROS_DISTRO="${ROS_DISTRO:-lyrical}"
# XAUTHORITY (XWayland cookie) changes at every login; mount the current one.
export XAUTHORITY="${XAUTHORITY:-}"
[ -n "${XAUTHORITY}" ] && [ -f "${XAUTHORITY}" ] || XAUTHORITY=/dev/null

# ROS packages of the workspace (sibling repositories, linked into ros_ws/src).
WS_PACKAGES=(bobik_robot bobik_bridge bobik_interfaces)

dc() { docker compose -f "${DOCKER_DIR}/compose.yaml" "$@"; }

init_ws() {
    mkdir -p "${BOBIK_WS}/src" "${BOBIK_WS}/log/ros" "${BOBIK_WS}/.rviz2"
    for p in "${WS_PACKAGES[@]}"; do
        [ -e "${BOBIK_WS}/src/${p}" ] || ln -s "../../${p}" "${BOBIK_WS}/src/${p}"
    done
}

cmd="${1:-help}"; shift || true
case "${cmd}" in
    image)  dc build "$@" dev ;;
    shell)  init_ws; dc run --rm dev bash ;;
    build)  init_ws; dc run --rm -T dev colcon build --symlink-install "$@" ;;
    run)    init_ws; dc run --rm dev "$@" ;;
    rviz)   init_ws; dc run --rm -d rviz ;;
    up)     init_ws; dc --profile robot --profile sim up -d "$@" ;;
    down)   dc --profile '*' down --remove-orphans ;;
    logs)   dc --profile '*' logs -f "$@" ;;
    ps)     dc --profile '*' ps ;;
    *)      sed -n '2,12p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//' ;;
esac
