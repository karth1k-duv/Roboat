#!/usr/bin/env bash
# Run Roboat's Ubuntu 24.04 simulation stack on a Linux laptop that is not Ubuntu 24.04
# (for example Debian testing). It creates an Ubuntu 24.04 distrobox that shares your
# home folder, display, network and NVIDIA GPU, then runs deploy/install-ros-jazzy.sh
# --gazebo inside it.
#
#   deploy/sim-distrobox.sh                  create (or reuse) and install
#   distrobox enter roboat-noble             then: source deploy/ros-env.sh
#
# Needs podman and distrobox on the host (Debian: sudo apt install podman distrobox).
# Set ROBOAT_CONTAINER_STORAGE to keep the image off a small /home partition; the
# directory must exist and be owned by you.
set -euo pipefail

name=${ROBOAT_DISTROBOX:-roboat-noble}
image=docker.io/library/ubuntu:24.04
repo=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)

for tool in podman distrobox; do
    command -v "$tool" >/dev/null || { echo "Install $tool first." >&2; exit 1; }
done

if [[ -n ${ROBOAT_CONTAINER_STORAGE:-} ]]; then
    conf=${XDG_CONFIG_HOME:-$HOME/.config}/containers/storage.conf
    if [[ ! -f $conf ]]; then
        mkdir -p "$(dirname "$conf")"
        printf '[storage]\ndriver = "overlay"\ngraphroot = "%s/storage"\n' "$ROBOAT_CONTAINER_STORAGE" >"$conf"
        echo "Wrote $conf"
    fi
fi

nvidia=()
if command -v nvidia-smi >/dev/null && nvidia-smi -L >/dev/null 2>&1; then
    nvidia=(--nvidia)
fi
if ! podman container exists "$name"; then
    distrobox create --yes --name "$name" --image "$image" "${nvidia[@]}"
fi
distrobox enter "$name" -- bash "$repo/deploy/install-ros-jazzy.sh" --gazebo "$@"
echo "Enter with: distrobox enter $name   then: cd $repo && source deploy/ros-env.sh"
