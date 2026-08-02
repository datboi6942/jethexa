#!/bin/bash
set -e

export RCUTILS_LOGGING_USE_STDOUT=${RCUTILS_LOGGING_USE_STDOUT:-1}
export RCUTILS_COLORIZED_OUTPUT=${RCUTILS_COLORIZED_OUTPUT:-1}

source /opt/ros/humble/setup.bash

if [ -f /ws/install/setup.bash ]; then
    source /ws/install/setup.bash
else
    echo "[entrypoint] Workspace not built. Run 'cd /ws && colcon build --symlink-install' first."
fi

exec "$@"
