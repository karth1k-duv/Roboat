#!/usr/bin/env bash
# One-command Gazebo session on the simulation laptop: Gazebo + VRX, the ROS bridge,
# perception, and Ground Control in Simulation, all on this machine.
#
#   deploy/sim-session.sh                 Gazebo window + Ground Control at http://127.0.0.1:8080
#   deploy/sim-session.sh --headless      no Gazebo window (sensors still render on the GPU)
#   deploy/sim-session.sh --seed 7        jitter the buoys and seed the wind
#   deploy/sim-session.sh --evidence-dir DIR   write mission evidence there (default: Pilot state)
#   deploy/sim-session.sh --jetson PEER   Gazebo only; the Jetson at PEER runs the bridge,
#                                         perception and Ground Control (docs/gazebo.md)
#
# On a host that is not Ubuntu 24.04 it re-runs itself inside the roboat-noble distrobox
# (deploy/sim-distrobox.sh). The Simulation-only Pilot password is read from
# ~/.config/roboat/sim-pilot-password (created on first use) or --password-file.
# Ctrl+C stops everything. Real time is never available in this session.
set -euo pipefail

repo=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
. /etc/os-release
if [[ "${VERSION_CODENAME:-}" != noble ]]; then
    if command -v distrobox >/dev/null && podman container exists "${ROBOAT_DISTROBOX:-roboat-noble}" 2>/dev/null; then
        exec distrobox enter "${ROBOAT_DISTROBOX:-roboat-noble}" -- bash "$repo/deploy/sim-session.sh" "$@"
    fi
    echo "Needs Ubuntu 24.04 or the roboat-noble distrobox (deploy/sim-distrobox.sh)." >&2
    exit 1
fi

headless=()
seed=()
jetson=
port=8080
course=config/course-gazebo-practice.json
password_file=${ROBOAT_SIM_PASSWORD_FILE:-$HOME/.config/roboat/sim-pilot-password}
output=${ROBOAT_GAZEBO_OUTPUT:-${XDG_RUNTIME_DIR:-/tmp}/roboat-gazebo}
evidence=()
while (($#)); do
    case $1 in
        --headless) headless=(--headless) ;;
        --seed) seed=(--seed "${2:?}"); shift ;;
        --port) port=${2:?}; shift ;;
        --course) course=${2:?}; shift ;;
        --password-file) password_file=${2:?}; shift ;;
        --output-dir) output=${2:?}; shift ;;
        --evidence-dir) evidence=(--mission-evidence-dir "${2:?}"); shift ;;
        --jetson) jetson=${2:?}; shift ;;
        *) echo "Usage: $0 [--headless] [--seed N] [--port PORT] [--course PATH] [--password-file PATH] [--output-dir DIR] [--evidence-dir DIR] [--jetson PEER]" >&2
           exit 2 ;;
    esac
    shift
done

cd "$repo"
set +u
# shellcheck disable=SC1091
source deploy/ros-env.sh
set -u
if [[ -n $jetson ]]; then
    # Split layout: this laptop runs Gazebo and the command watchdog, and the Jetson reaches it
    # as a static ROS peer. Ground Control, the file bridge and perception run on the Jetson.
    export ROS_STATIC_PEERS="$jetson${ROS_STATIC_PEERS:+;$ROS_STATIC_PEERS}"
    echo "Gazebo host for the Jetson at $jetson (ROS domain $ROS_DOMAIN_ID). On the Jetson, set"
    echo "ROBOAT_GAZEBO_HOST to this laptop's address and start roboat-gazebo-client (docs/gazebo.md)."
    exec python3 -m roboat.simulation.gazebo --host-only "${headless[@]}" "${seed[@]}" --course "$course"
fi
if [[ ! -s $password_file ]]; then
    install -d -m 0700 "$(dirname "$password_file")"
    (umask 077 && python3 -c 'import secrets; print(secrets.token_urlsafe(18))' >"$password_file")
    echo "Created the Simulation Pilot password in $password_file"
fi

python3 -m roboat.simulation.gazebo "${headless[@]}" "${seed[@]}" --perception --preview-jpeg \
    --course "$course" --output-dir "$output" &
sim=$!
cleanup() {
    # A background job in a script ignores SIGINT, so stop the launcher with SIGTERM.
    kill -TERM "$sim" 2>/dev/null || true
    wait "$sim" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM

echo "Ground Control: http://127.0.0.1:$port  (password: $password_file, ROS domain $ROS_DOMAIN_ID)"
python3 server.py --simulate --simulation-only --pilot-password-file "$password_file" \
    --gazebo-output-dir "$output" --port "$port" "${evidence[@]}"
