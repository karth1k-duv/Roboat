#!/usr/bin/env bash
# Write the ROS 2 Jazzy environment as a systemd EnvironmentFile, so roboat-live (Pilot's
# Gazebo drive publisher and optional ROS command gate) and roboat-gazebo-client can import
# rclpy without sourcing a shell script. Run on the Jetson after deploy/install-ros-jazzy.sh:
#
#   sudo deploy/write-ros-env.sh                       writes /etc/roboat/ros.env
#   sudo deploy/write-ros-env.sh --overlay DIR         also sources DIR/setup.bash (roboat_msgs)
#   deploy/write-ros-env.sh --stdout                   print instead of writing
#
# Remove /etc/roboat/ros.env to take ROS out of Pilot again; the drop-in that reads it
# (roboat-live.service.d/65-ros.conf) ignores a missing file.
set -euo pipefail

output=/etc/roboat/ros.env
overlay=
domain=${ROS_DOMAIN_ID:-42}
while (($#)); do
    case $1 in
        --overlay) overlay=${2:?}; shift ;;
        --stdout) output=- ;;
        --domain) domain=${2:?}; shift ;;
        *) echo "Usage: $0 [--overlay DIR] [--domain ID] [--stdout]" >&2; exit 2 ;;
    esac
    shift
done
[[ -f /opt/ros/jazzy/setup.bash ]] || { echo "ROS 2 Jazzy is not installed (deploy/install-ros-jazzy.sh)." >&2; exit 1; }
[[ -z $overlay || -f $overlay/setup.bash ]] || { echo "No setup.bash in $overlay." >&2; exit 1; }
[[ $domain =~ ^[0-9]+$ ]] && ((domain <= 232)) || { echo "ROS domain must be 0-232." >&2; exit 1; }

# Only the variables Python and the ROS middleware read; PATH and build paths stay out.
environment=$(env -i HOME=/nonexistent bash --noprofile --norc -c '
    set +u
    source /opt/ros/jazzy/setup.bash
    if [[ -n $1 ]]; then source "$1/setup.bash"; fi
    for name in PYTHONPATH LD_LIBRARY_PATH AMENT_PREFIX_PATH ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION \
                RMW_IMPLEMENTATION; do
        if [[ -n ${!name:-} ]]; then printf "%s=%s\n" "$name" "${!name}"; fi
    done' bash "$overlay")
text="# Written by deploy/write-ros-env.sh on $(date -u +%Y-%m-%dT%H:%M:%SZ). Regenerate after ROS updates.
$environment
ROS_DOMAIN_ID=$domain
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
# rclpy fails to start without a writable log directory, and the units keep home read-only.
ROS_LOG_DIR=/tmp/roboat-ros-log"
if [[ $output == - ]]; then
    printf '%s\n' "$text"
else
    install -d -m 0755 "$(dirname "$output")"
    printf '%s\n' "$text" >"$output.tmp"
    chmod 0644 "$output.tmp"
    mv "$output.tmp" "$output"
    echo "Wrote $output. Restart roboat-live to load it."
fi
