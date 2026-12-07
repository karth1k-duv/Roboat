#!/usr/bin/env bash
# Install ROS 2 Jazzy on Ubuntu 24.04 (amd64 or arm64) and build Roboat's ROS workspace.
# With --gazebo, also install Gazebo Harmonic and build VRX for a simulation host.
#
#   deploy/install-ros-jazzy.sh             # Jetson or any ROS-only client
#   deploy/install-ros-jazzy.sh --gazebo    # Gazebo laptop (native Ubuntu, WSL2 or the distrobox)
#
# Safe to rerun. It uses sudo for apt and rosdep init only. See docs/gazebo.md.
set -euo pipefail

gazebo=0
vrx_ws=${VRX_WS:-$HOME/vrx_ws}
vrx_ref=${VRX_REF:-jazzy}
repo=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)

usage() {
    echo "Usage: $0 [--gazebo] [--vrx-ws DIR] [--vrx-ref BRANCH_OR_SHA]" >&2
    exit 2
}
while (($#)); do
    case $1 in
        --gazebo) gazebo=1 ;;
        --vrx-ws) vrx_ws=${2:?}; shift ;;
        --vrx-ref) vrx_ref=${2:?}; shift ;;
        -h|--help) usage ;;
        *) usage ;;
    esac
    shift
done

. /etc/os-release
if [[ "${VERSION_CODENAME:-}" != noble ]]; then
    echo "ROS 2 Jazzy packages need Ubuntu 24.04 (noble); this is ${PRETTY_NAME:-unknown}." >&2
    echo "On another Linux distribution, run deploy/sim-distrobox.sh instead." >&2
    exit 1
fi
arch=$(dpkg --print-architecture)
export DEBIAN_FRONTEND=noninteractive

step() { printf '\n== %s\n' "$*"; }

step "ROS 2 apt source"
sudo apt-get update
sudo apt-get install -y curl ca-certificates gnupg lsb-release software-properties-common git
sudo add-apt-repository -y universe
if ! dpkg -s ros2-apt-source >/dev/null 2>&1; then
    tag=$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest |
        awk -F'"' '/"tag_name"/ {print $4; exit}')
    test -n "$tag"
    deb=$(mktemp --suffix=.deb)
    curl -fL -o "$deb" \
        "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${tag}/ros2-apt-source_${tag}.noble_all.deb"
    sudo apt-get install -y "$deb"
    rm -f "$deb"
fi

packages=(ros-jazzy-ros-base ros-jazzy-ros-gz-interfaces ros-jazzy-rosbag2-storage-mcap
          python3-colcon-common-extensions python3-rosdep python3-numpy python3-opencv python3-serial)
if ((gazebo)); then
    step "Gazebo Harmonic apt source ($arch)"
    if [[ ! -f /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg ]]; then
        sudo curl -fsSL https://packages.osrfoundation.org/gazebo.gpg \
            -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
    fi
    echo "deb [arch=$arch signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable noble main" |
        sudo tee /etc/apt/sources.list.d/gazebo-stable.list >/dev/null
    packages+=(build-essential ros-dev-tools libeigen3-dev gz-harmonic python3-sdformat14
               ros-jazzy-xacro ros-jazzy-ros-gz ros-jazzy-joy-teleop mesa-utils)
fi

step "Install ${#packages[@]} packages"
sudo apt-get update
sudo apt-get install -y "${packages[@]}"

if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
    sudo rosdep init
fi
rosdep update --rosdistro jazzy

# ROS setup scripts read unset variables.
set +u
. /opt/ros/jazzy/setup.bash
set -u

if ((gazebo)); then
    step "VRX ($vrx_ref) in $vrx_ws"
    mkdir -p "$vrx_ws/src"
    if [[ ! -d "$vrx_ws/src/vrx/.git" ]]; then
        git clone https://github.com/osrf/vrx.git "$vrx_ws/src/vrx"
    fi
    git -C "$vrx_ws/src/vrx" fetch --quiet origin
    git -C "$vrx_ws/src/vrx" checkout --quiet "$vrx_ref"
    if git -C "$vrx_ws/src/vrx" symbolic-ref -q HEAD >/dev/null; then
        git -C "$vrx_ws/src/vrx" pull --quiet --ff-only
    fi
    (cd "$vrx_ws" && rosdep install -i --from-paths src --rosdistro jazzy -y &&
        colcon build --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release)
fi

step "Roboat ROS workspace"
(cd "$repo/ros2_ws" && rosdep install --from-paths src --ignore-src --rosdistro jazzy -y &&
    colcon build --symlink-install)

step "Versions"
printf 'ROS_DISTRO=%s\n' "$ROS_DISTRO"
python3 --version
if ((gazebo)); then
    gz sim --force-version 8 --version | head -1
    printf 'VRX %s\n' "$(git -C "$vrx_ws/src/vrx" rev-parse HEAD)"
fi
echo "Done. In each new shell: source $repo/deploy/ros-env.sh"
