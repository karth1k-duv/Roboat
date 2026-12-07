# Source this from bash in each Roboat ROS or Gazebo shell:  source deploy/ros-env.sh
# It loads ROS 2 Jazzy, VRX (when built) and Roboat's workspace, puts the checkout on
# PYTHONPATH, and on a hybrid-graphics laptop sends Gazebo rendering to the NVIDIA GPU.
# Preset ROS_DOMAIN_ID, ROS_AUTOMATIC_DISCOVERY_RANGE or ROS_STATIC_PEERS to override.

_roboat_repo=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
_roboat_vrx=${VRX_WS:-$HOME/vrx_ws}

if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
    echo "ROS 2 Jazzy is not installed here. Run deploy/install-ros-jazzy.sh (or enter the roboat-noble distrobox)." >&2
    return 1 2>/dev/null || exit 1
fi
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
if [[ -f "$_roboat_vrx/install/setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "$_roboat_vrx/install/setup.bash"
    case ":${GZ_SIM_SYSTEM_PLUGIN_PATH:-}:" in
        *":$_roboat_vrx/install/lib:"*) ;;
        *) export GZ_SIM_SYSTEM_PLUGIN_PATH="$_roboat_vrx/install/lib${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}" ;;
    esac
fi
if [[ -f "$_roboat_repo/ros2_ws/install/setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "$_roboat_repo/ros2_ws/install/setup.bash"
fi
case ":${PYTHONPATH:-}:" in
    *":$_roboat_repo:"*) ;;
    *) export PYTHONPATH="$_roboat_repo${PYTHONPATH:+:$PYTHONPATH}" ;;
esac

export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}
export ROS_AUTOMATIC_DISCOVERY_RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}
unset ROS_LOCALHOST_ONLY

# Hybrid laptops (AMD or Intel iGPU drives the display) render on the iGPU unless told
# otherwise. PRIME render offload sends Gazebo's GUI (GLX) and sensors (EGL) to NVIDIA.
# Set ROBOAT_GPU=default to skip this.
if [[ "${ROBOAT_GPU:-nvidia}" == nvidia && "$(uname -m)" == x86_64 ]] && command -v nvidia-smi >/dev/null \
        && nvidia-smi -L >/dev/null 2>&1; then
    export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
    for _roboat_egl in /usr/share/glvnd/egl_vendor.d/10_nvidia.json /usr/share/glvnd/egl_vendor.d/*nvidia*.json; do
        if [[ -f "$_roboat_egl" ]]; then
            export __EGL_VENDOR_LIBRARY_FILENAMES="$_roboat_egl"
            break
        fi
    done
    unset _roboat_egl
fi
unset _roboat_repo _roboat_vrx
