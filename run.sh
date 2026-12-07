#!/usr/bin/env bash
set -eo pipefail

cd -- "$(dirname -- "$0")"
if [[ ! -x .venv/bin/scenic ]]; then
    echo "Set up the repository's .venv using the instructions in README.md." >&2
    exit 1
fi
source /opt/ros/lyrical/setup.bash

gui=false
auto=false
falsify=false
software=false
while [[ ${1:-} == --gui || ${1:-} == --auto || ${1:-} == --falsify || ${1:-} == --software ]]; do
    case $1 in
        --gui) gui=true ;;
        --auto) auto=true ;;
        --falsify) falsify=true; auto=true ;;
        --software) software=true ;;
    esac
    shift
done
# Ogre 1 uses GLX even for a camera-only server. A shell outside the desktop
# can use the logged-in user's XWayland display without opening a GUI.
if [[ -z ${DISPLAY:-} ]] && { ! "$software" || "$gui"; }; then
    while IFS= read -r entry; do
        case $entry in
            DISPLAY=*|XAUTHORITY=*) export "$entry" ;;
        esac
    done < <(systemctl --user show-environment 2>/dev/null)
fi
if "$gui" && [[ -z ${DISPLAY:-} ]]; then
    echo "Run with --gui from a terminal in the VM desktop." >&2
    exit 1
fi
if ! "$software" && [[ -z ${DISPLAY:-} ]]; then
    echo "No desktop X display available. Using software rendering."
    software=true
fi

# ROS services use fixed /gzserver names even across different Gazebo partitions.
# Reserve a domain before discovery so two simultaneous launchers cannot pick it.
lock_dir="${XDG_RUNTIME_DIR:-$HOME/.cache}/auv-scenic"
mkdir -p -- "$lock_dir"
requested_domain=${ROS_DOMAIN_ID:-}
selected_domain=
domains=({42..101})
if [[ -n $requested_domain ]]; then
    if [[ ! $requested_domain =~ ^[0-9]+$ ]]; then
        echo "Invalid ROS_DOMAIN_ID: $requested_domain" >&2
        exit 1
    fi
    domains=("$requested_domain")
fi
for domain in "${domains[@]}"; do
    exec 9>"$lock_dir/domain-$domain.lock"
    flock -n 9 || continue
    services=$(ROS_DOMAIN_ID="$domain" ros2 service list --no-daemon --spin-time 1)
    if ! grep -Fxq '/gzserver/get_simulation_state' <<< "$services"; then
        selected_domain=$domain
        break
    fi
done
if [[ -z $selected_domain ]]; then
    echo "ROS domain ${requested_domain:-range 42..101} is already in use by Gazebo. Choose a free ROS_DOMAIN_ID or unset it for automatic selection." >&2
    exit 1
fi
export ROS_DOMAIN_ID="$selected_domain"
if [[ -n ${GZ_PARTITION:-} ]]; then
    partition_key=$(printf '%s' "$GZ_PARTITION" | sha256sum | cut -d' ' -f1)
    exec 8>"$lock_dir/partition-$partition_key.lock"
    if ! flock -n 8; then
        echo "Another launch is using GZ_PARTITION=$GZ_PARTITION." >&2
        exit 1
    fi
    available_services=$(gz service -l)
    if grep -Fxq '/gazebo/worlds' <<< "$available_services"; then
        echo "A Gazebo world is already running on GZ_PARTITION=$GZ_PARTITION. Choose a different partition for this run." >&2
        exit 1
    fi
fi
export GZ_PARTITION="${GZ_PARTITION:-auv_inspection_$$}"

stop_process_group() {
    # setsid gives each launched job its own group, including its children.
    local signal=$1 pid=$2
    kill "-$signal" -- "-$pid" 2>/dev/null || kill "-$signal" "$pid" 2>/dev/null || true
    wait "$pid" 2>/dev/null || true
}

cleanup() {
    if [[ -n ${gui_pid:-} ]]; then
        stop_process_group TERM "$gui_pid"
    fi
    if [[ -n ${scenic_pid:-} ]]; then
        stop_process_group INT "$scenic_pid"
    fi
    # ROS launch handles SIGINT by shutting down its Gazebo child.
    if [[ -n ${server_pid:-} ]]; then
        stop_process_group INT "$server_pid"
    fi
    if [[ -n ${software_world:-} ]]; then
        rm -f -- "$software_world"
    fi
}
software_world=
server_pid=
trap cleanup EXIT
trap 'exit 129' HUP
trap 'exit 130' INT
trap 'exit 143' TERM

world_file="$PWD/inspection.sdf"
server_env=(env -u LIBGL_ALWAYS_SOFTWARE -u WAYLAND_DISPLAY)
gui_env=(env -u LIBGL_ALWAYS_SOFTWARE QT_QPA_PLATFORM=xcb)
engine=ogre
if "$software"; then
    # Ogre 2 supports offscreen EGL with llvmpipe and no X server.
    software_world=$(mktemp "$lock_dir/inspection-software-XXXXXX.sdf")
    sed 's|<render_engine>ogre</render_engine>|<render_engine>ogre2</render_engine>|;
         s|<engine>ogre</engine>|<engine>ogre2</engine>|' "$world_file" > "$software_world"
    world_file=$software_world
    server_env=(env -u DISPLAY -u WAYLAND_DISPLAY LIBGL_ALWAYS_SOFTWARE=1)
    gui_env=(env LIBGL_ALWAYS_SOFTWARE=1 QT_QPA_PLATFORM=xcb)
    engine=ogre2
fi
echo "Gazebo renderer: $engine (software override: $software)"
setsid "${server_env[@]}" ros2 launch ros_gz_sim gz_server.launch.py \
    world_sdf_file:="$world_file" verbosity_level:=2 &
server_pid=$!

echo "Waiting for the Gazebo server on ROS domain $ROS_DOMAIN_ID, partition $GZ_PARTITION..."
# A reply confirms this worker's ROS services are reachable. RGB readiness
# is checked later, after Scenic has spawned the camera-equipped model.
if ! timeout 30s ros2 service call /gzserver/get_simulation_state \
    simulation_interfaces/srv/GetSimulationState '{}' >/dev/null; then
    echo "Gazebo did not answer within 30 seconds." >&2
    exit 1
fi

scenic_command=(uv run --no-project --python "$PWD/.venv/bin/python")
if "$falsify"; then
    scenic_command+=(python falsify.py --results-dir "$PWD/results" "$@")
else
    scenic_command+=(scenic setup_scene.scenic --simulate --count 1 --show-records "$@")
    if "$auto"; then scenic_command+=(--param autonomous 1); fi
    if "$gui"; then scenic_command+=(--param preview 1); fi
fi

if "$gui"; then
    echo "Close the Gazebo window or press Ctrl+C to end the preview."
    if ! "$auto"; then
        printf 'To drive from a second terminal: GZ_PARTITION=%q %q 2 2\n' "$GZ_PARTITION" "$PWD/thrust.sh"
    fi
    setsid "${gui_env[@]}" gz sim -g --render-engine-gui "$engine" &
    gui_pid=$!
    setsid env --default-signal=INT "${scenic_command[@]}" &
    scenic_pid=$!

    # Shut down the preview when either the window or Scenic exits.
    wait -n "$gui_pid" "$scenic_pid"
else
    "${scenic_command[@]}"
fi
