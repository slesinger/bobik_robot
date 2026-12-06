#!/bin/bash
# Source ROS and the Bobik workspace, then run the command.
set -e
source "/opt/ros/${ROS_DISTRO}/setup.bash"
if [ -n "${BOBIK_WS}" ] && [ -f "${BOBIK_WS}/install/setup.bash" ]; then
    source "${BOBIK_WS}/install/setup.bash"
fi
exec "$@"
