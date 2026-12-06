#!/bin/bash
# Start Gazebo without ROS in the environment (ROS's vendored gz tools shadow the system ones).
# Usage: start_gazebo.sh [world.sdf]     default: the NIDAR arena
WORLD="${1:-$HOME/ardupilot_gazebo/worlds/nidar_arena.sdf}"
exec env -i \
  HOME="$HOME" USER="$USER" \
  DISPLAY="$DISPLAY" WAYLAND_DISPLAY="$WAYLAND_DISPLAY" \
  XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}" \
  XDG_RUNTIME_DIR="$XDG_RUNTIME_DIR" XDG_SESSION_TYPE="$XDG_SESSION_TYPE" \
  DBUS_SESSION_BUS_ADDRESS="$DBUS_SESSION_BUS_ADDRESS" \
  PATH=/usr/local/bin:/usr/bin:/bin \
  __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia \
  __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json \
  GZ_SIM_SYSTEM_PLUGIN_PATH="$HOME/ardupilot_gazebo/build" \
  GZ_SIM_RESOURCE_PATH="$HOME/ardupilot_gazebo/models:$HOME/ardupilot_gazebo/worlds" \
  /usr/bin/gz sim -v4 -r "$WORLD"
