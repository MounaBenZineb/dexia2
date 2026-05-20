#!/bin/bash
# Launch Gazebo + MoveIt + MTC pick-and-place demo
# Usage: bash robot.sh [gripper]
#   gripper: robotiq_2f_85 (default) | robotiq_2f_140 | onrobot_rg2 | onrobot_rg6

GRIPPER="${1:-robotiq_2f_85}"
USE_GAZEBO_GUI="${USE_GAZEBO_GUI:-true}"
USE_RVIZ="${USE_RVIZ:-true}"
USE_IMAGE_BRIDGE="${USE_IMAGE_BRIDGE:-false}"
USE_LOCAL_GZ_ROS2_CONTROL="${USE_LOCAL_GZ_ROS2_CONTROL:-false}"
CONTROLLER_TIMEOUT_SEC="${CONTROLLER_TIMEOUT_SEC:-180}"
JOINT_STATE_TIMEOUT_SEC="${JOINT_STATE_TIMEOUT_SEC:-60}"

cleanup() {
    echo "Cleaning up..."
    sleep 2.0
    pkill -9 -f "ros2|gazebo|gz|rviz2|robot_state_publisher|joint_state_publisher|move_group"
}

trap 'cleanup' SIGINT SIGTERM

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [ -f "$SCRIPT_DIR/../../../../setup.bash" ]; then
    # Installed script path: <ws>/install/<pkg>/share/<pkg>/scripts
    source "$SCRIPT_DIR/../../../../setup.bash"
elif [ -f "$SCRIPT_DIR/../../install/setup.bash" ]; then
    # Source tree path: <ws>/src-or-root/<pkg>/scripts
    source "$SCRIPT_DIR/../../install/setup.bash"
else
    echo "Could not locate a workspace setup.bash from $SCRIPT_DIR"
    exit 1
fi

sanitize_snap_env() {
    # Avoid ROS/RViz symbol lookup failures caused by Snap-injected libc/libpthread paths.
    local cleaned_ld_library_path=""
    local part
    IFS=':' read -ra _ld_parts <<< "${LD_LIBRARY_PATH:-}"
    for part in "${_ld_parts[@]}"; do
        [[ -z "${part}" ]] && continue
        [[ "${part}" == /snap/core20/current/lib/x86_64-linux-gnu* ]] && continue
        [[ "${part}" == /snap/core22/current/lib/x86_64-linux-gnu* ]] && continue
        if [[ -z "${cleaned_ld_library_path}" ]]; then
            cleaned_ld_library_path="${part}"
        else
            cleaned_ld_library_path="${cleaned_ld_library_path}:${part}"
        fi
    done
    export LD_LIBRARY_PATH="${cleaned_ld_library_path}"
    unset LD_PRELOAD
    unset SNAP SNAP_NAME SNAP_INSTANCE_NAME SNAP_LIBRARY_PATH SNAP_COOKIE SNAP_CONTEXT
    unset SNAP_USER_COMMON SNAP_USER_DATA SNAP_DATA SNAP_COMMON SNAP_REAL_HOME SNAP_EUID SNAP_UID
    unset GTK_PATH GTK_EXE_PREFIX GTK_MODULES
}

wait_for_service() {
    local service_name="$1"
    local timeout_sec="$2"
    local waited=0
    until ros2 service list 2>/dev/null | grep -q "^${service_name}$"; do
        sleep 2
        waited=$((waited + 2))
        if (( waited >= timeout_sec )); then
            return 1
        fi
    done
    return 0
}

wait_for_active_controllers() {
    local timeout_sec="$1"
    local waited=0
    local out=""
    local actions=""

    # Refresh daemon graph once to reduce stale discovery results.
    ros2 daemon stop >/dev/null 2>&1 || true
    ros2 daemon start >/dev/null 2>&1 || true

    while (( waited < timeout_sec )); do
        out="$(timeout 8 ros2 control list_controllers --controller-manager /controller_manager --spin-time 2.0 2>/dev/null || true)"
        if echo "$out" | awk '
            /^joint_state_broadcaster(\[|[[:space:]])/ && $NF=="active" {js=1}
            /^arm_controller(\[|[[:space:]])/ && $NF=="active" {arm=1}
            /^gripper_controller(\[|[[:space:]])/ && $NF=="active" {gr=1}
            END {exit !(js && arm && gr)}
        '; then
            echo "Controllers are active."
            return 0
        fi

        # Fallback: when list_controllers formatting/discovery is flaky, validate
        # required actions directly.
        actions="$(timeout 5 ros2 action list 2>/dev/null || true)"
        if echo "$actions" | grep -qx "/arm_controller/follow_joint_trajectory" \
           && echo "$actions" | grep -qx "/gripper_controller/gripper_cmd"; then
            echo "Controller actions are available."
            return 0
        fi

        if (( waited % 10 == 0 )); then
            echo "Still waiting for controllers..."
            [[ -n "$out" ]] && echo "$out"
        fi
        sleep 2
        waited=$((waited + 2))
    done

    echo "Timed out waiting for controllers to become active."
    echo "Detected controller_manager services:"
    ros2 service list 2>/dev/null | grep "controller_manager" || true
    echo "$out"
    return 1
}

wait_for_joint_states() {
    local timeout_sec="$1"
    local waited=0
    local topic_name="/joint_states"
    while (( waited < timeout_sec )); do
        if ros2 topic list 2>/dev/null | grep -qx "$topic_name"; then
            # Prefer --once on ROS 2 Humble; keep -n 1 fallback for compatibility.
            if timeout 5 ros2 topic echo "$topic_name" --once >/dev/null 2>&1 \
               || timeout 5 ros2 topic echo "$topic_name" -n 1 >/dev/null 2>&1; then
                echo "/joint_states is publishing."
                return 0
            fi
        fi
        if (( waited % 10 == 0 )); then
            echo "Still waiting for /joint_states..."
        fi
        sleep 2
        waited=$((waited + 2))
    done
    echo "Timed out waiting for /joint_states."
    echo "Topics containing 'joint_states':"
    ros2 topic list 2>/dev/null | grep "joint_states" || true
    return 1
}

configure_gz_ros2_control_plugin_path() {
    local gz_prefix=""
    local gz_lib=""
    local cleaned_ld_library_path=""
    local part
    local workspace_root

    gz_prefix="$(ros2 pkg prefix gz_ros2_control 2>/dev/null || true)"
    [[ -z "$gz_prefix" ]] && return 0
    gz_lib="${gz_prefix}/lib"

    if [[ "$USE_LOCAL_GZ_ROS2_CONTROL" == "true" ]]; then
        export GZ_SIM_SYSTEM_PLUGIN_PATH="${gz_lib}:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
        echo "Using local gz_ros2_control plugin path: $gz_lib"
        return 0
    fi

    workspace_root="$(cd "$SCRIPT_DIR/../.." && pwd)"
    if [[ "$gz_prefix" == "$workspace_root/"* ]]; then
        IFS=':' read -ra _ld_parts <<< "${LD_LIBRARY_PATH:-}"
        for part in "${_ld_parts[@]}"; do
            [[ -z "${part}" ]] && continue
            [[ "${part}" == "${gz_lib}" ]] && continue
            if [[ -z "${cleaned_ld_library_path}" ]]; then
                cleaned_ld_library_path="${part}"
            else
                cleaned_ld_library_path="${cleaned_ld_library_path}:${part}"
            fi
        done
        export LD_LIBRARY_PATH="${cleaned_ld_library_path}"
        echo "Removed local gz_ros2_control from LD_LIBRARY_PATH: $gz_lib"
    fi

    echo "Using system gz_ros2_control plugin path (USE_LOCAL_GZ_ROS2_CONTROL=false)."
}

export ROS_LOG_DIR="${ROS_LOG_DIR:-/tmp/roslogs}"
mkdir -p "$ROS_LOG_DIR"

# Remove stale FastRTPS SHM segments left by previous runs — they cause
# "Action client not connected" by blocking DDS action-server discovery.
find /dev/shm -name 'fastrtps_*' -delete 2>/dev/null || true
find /dev/shm -name 'sem.fastrtps_*' -delete 2>/dev/null || true

sanitize_snap_env
configure_gz_ros2_control_plugin_path

if [[ "$USE_GAZEBO_GUI" == "true" && -z "${DISPLAY:-}" ]]; then
    echo "DISPLAY is not set. Gazebo GUI needs an active desktop session."
    echo "Set DISPLAY first, or run headless by passing use_gazebo_gui:=false manually."
    exit 1
fi

echo "Launching Gazebo + MoveIt move_group (gripper: $GRIPPER)..."
# use_move_group:=true launches move_group inside ur_gazebo — more stable than a
# separate process because it starts before the GUI-induced sim-clock reset at ~50s.
ros2 launch ur_gazebo ur.gazebo.launch.py \
    world_file:=pick_and_place_demo.world \
    gripper:="$GRIPPER" \
    use_rviz:=false \
    use_move_group:=true \
    use_local_gz_ros2_control:="$USE_LOCAL_GZ_ROS2_CONTROL" \
    use_image_bridge:="$USE_IMAGE_BRIDGE" \
    use_gazebo_gui:="$USE_GAZEBO_GUI" &

echo "Waiting for move_group to be ready..."
wait_for_service "/get_planning_scene" 180 || {
    echo "move_group did not become ready in time."
    exit 1
}
echo "move_group ready."

echo "Waiting for ros2_control controllers..."
wait_for_active_controllers "$CONTROLLER_TIMEOUT_SEC" || exit 1

echo "Waiting for /joint_states..."
wait_for_joint_states "$JOINT_STATE_TIMEOUT_SEC" || exit 1

if [[ "$USE_GAZEBO_GUI" == "true" ]]; then
    echo "Adjusting Gazebo GUI camera..."
    gz service -s /gui/move_to/pose \
        --reqtype gz.msgs.GUICamera \
        --reptype gz.msgs.Boolean \
        --timeout 2000 \
        --req "pose: {position: {x: 1.36, y: -0.58, z: 0.95} orientation: {x: -0.26, y: 0.1, z: 0.89, w: 0.35}}" \
        || echo "Gazebo GUI camera move service not available yet; continuing without it."
fi

if [[ "$USE_RVIZ" == "true" ]]; then
    echo "Launching RViz..."
    # use_move_group:=false — move_group is already running from ur_gazebo launch above
    ros2 launch moveit_config move_group.launch.py \
        gripper:="$GRIPPER" \
        use_rviz:=true \
        use_move_group:=false \
        rviz_config_file:=mtc_demos.rviz \
        rviz_config_package:=ur_mtc_pick_place_demo &
    sleep 5
else
    echo "RViz launch skipped (USE_RVIZ=false)."
fi

echo "Launching planning scene server..."
ros2 launch ur_mtc_pick_place_demo get_planning_scene_server.launch.py &

sleep 3

echo "Launching Pick and Place demo..."
ros2 launch ur_mtc_pick_place_demo pick_place_demo.launch.py \
    gripper:="$GRIPPER"

wait
