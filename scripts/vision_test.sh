#!/usr/bin/env bash
# Test the vision node by hand, with color (HSV) detection only.
#
#   scripts/vision_test.sh node    start the vision node for testing (leave it running)
#   scripts/vision_test.sh find    print where the cups are, the table height, and the
#                                  command to go to each cup
#
# Before either: source install/setup.bash, and have the arm (enable_comms),
# the camera and the wrist-to-camera transform up. See src/vision/TESTING.md.
#
# Settings for `find`, as environment variables:
#   LOOK_SEC  how long to look before asking, in seconds          (default 3)
#   HOVER     height of wrist_3_link above the table for the printed move, in
#             meters (default 0.36: 0.12 cup + 0.14 gripper + 0.10 clearance)
set -u

LOOK_SEC="${LOOK_SEC:-3}"
HOVER="${HOVER:-0.36}"

if ! command -v ros2 > /dev/null; then
    echo "ros2 not found: source install/setup.bash first" >&2
    exit 1
fi

start_node() {
    local share
    if ! share="$(ros2 pkg prefix vision 2> /dev/null)"; then
        echo "Package vision not found: colcon build, then source install/setup.bash" >&2
        exit 1
    fi
    # shaker_mode leftover: no depth image needed. use_latest_tf: do not depend on
    # the camera's and the arm's clocks agreeing, which is fine while the arm
    # is still. The remap reads the camera directly, as the planner is not running.
    exec ros2 run vision vision_node --ros-args \
        --params-file "$share/share/vision/config/vision_params.yaml" \
        -r /sweep/image_raw:=/camera/camera/color/image_raw \
        -p shaker_mode:=leftover \
        -p use_latest_tf:=true \
        -p debug_image:=true
}

find_cups() {
    if ! ros2 action list 2> /dev/null | grep -qx '/find_cups'; then
        echo "/find_cups is not there. Start the vision node first:" >&2
        echo "    scripts/vision_test.sh node" >&2
        exit 1
    fi

    # the vision node logs each thing with its color; listen for that
    # (not local: the EXIT trap runs after this function has returned)
    log="$(mktemp)"
    ros2 topic echo /rosout --field msg > "$log" 2> /dev/null &
    echo_pid=$!
    trap 'kill "$echo_pid" 2> /dev/null; rm -f "$log"' EXIT

    ros2 service call /vision/clear_detections std_srvs/srv/Trigger > /dev/null
    echo "Looking for ${LOOK_SEC} s (camera straight down, arm still)..."
    sleep "$LOOK_SEC"

    local result
    result="$(ros2 action send_goal /find_cups cup_interfaces/action/FindCups '{}')"
    sleep 0.5
    kill "$echo_pid" 2> /dev/null

    # the result holds "- x: ..", "  y: .." pairs after the line "Result:"
    local positions
    positions="$(echo "$result" | awk '
        /Result:/        { in_result = 1 }
        in_result && /x:/ { x = $NF }
        in_result && /y:/ { printf "%.3f %.3f\n", x, $NF }')"

    # the table height, measured from the depth images while looking
    local table_z measured hover_z
    table_z="$(echo "$result" | awk '/table_z:/ { print $NF }')"
    measured="$(echo "$result" | awk '/table_measured:/ { print tolower($NF) }')"
    table_z="${table_z:-0.0}"
    echo
    if [ "$measured" = "true" ]; then
        printf 'Table top measured at z = %.3f m in base_link\n' "$table_z"
    else
        printf 'Table height NOT measured (no depth images?), using table_z = %.3f m\n' "$table_z"
    fi
    hover_z="$(awk -v t="$table_z" -v h="$HOVER" 'BEGIN { printf "%.3f", t + h }')"

    if [ -z "$positions" ]; then
        echo "Nothing found. Check the vision node's terminal: its status line says how"
        echo "many images were used and why the others were skipped."
        echo "See the detections: ros2 run rqt_image_view rqt_image_view /vision/debug_image"
        exit 1
    fi

    echo
    echo "Found $(echo "$positions" | wc -l) (x, y in base_link, meters):"
    local labels
    labels="$(grep -o '(-\{0,1\}[0-9.]*, -\{0,1\}[0-9.]*) seen [0-9]* times as {.*}' "$log")"
    if [ -n "$labels" ]; then
        echo "$labels" | sed 's/^/  /'
    else
        echo "$positions" | awk '{ printf "  (%s, %s)\n", $1, $2 }'
        echo "  (colors are in the vision node's terminal)"
    fi

    echo
    echo "To put the gripper above one (wrist_3_link ${HOVER} m above the table, tool down):"
    echo "$positions" | while read -r x y; do
        echo
        echo "ros2 action send_goal /bartender/goto_pose bartender_interfaces/action/GoToPose \\"
        echo "  \"{pose: {header: {frame_id: base_link}, pose: {position: {x: $x, y: $y," \
             "z: $hover_z}, orientation: {x: 0.0, y: 1.0, z: 0.0, w: 0.0}}}}\""
    done
}

case "${1:-find}" in
    node) start_node ;;
    find) find_cups ;;
    *)
        echo "usage: $0 [node|find]" >&2
        exit 1
        ;;
esac
