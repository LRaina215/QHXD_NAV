#!/usr/bin/env bash
set -euo pipefail

SESSION="${NAV_FRONTEND_TMUX_SESSION:-nav_frontend}"
WORKSPACE="/home/robomaster/livox_ws"
QHXD="/home/robomaster/QHXD"

usage() {
  cat <<'EOF'
Usage: start_navigation_frontend.sh [--attach|--status]

Start or attach to the six-pane Point-LIO navigation front-end session.
  --attach  Attach to the existing session; fail if it does not exist.
  --status  Show pane/process state without attaching.
EOF
}

mode="start"
case "${1:-}" in
  "") ;;
  --attach) mode="attach" ;;
  --status) mode="status" ;;
  -h|--help) usage; exit 0 ;;
  *) usage >&2; exit 2 ;;
esac

if ! command -v tmux >/dev/null 2>&1; then
  echo "ERROR: tmux is not installed." >&2
  exit 1
fi

if [[ "${mode}" == "status" ]]; then
  if ! tmux has-session -t "${SESSION}" 2>/dev/null; then
    echo "tmux session '${SESSION}' is not running."
    exit 1
  fi
  echo "tmux panes:"
  tmux list-panes -t "${SESSION}:frontend" \
    -F '#{pane_index} #{pane_title}: #{pane_current_command} (dead=#{pane_dead})'
  echo
  echo "actual ROS 2 nodes:"
  bash -lc "unset LD_LIBRARY_PATH; source /opt/ros/humble/setup.bash; source /home/robomaster/livox_ws/install/setup.bash; ros2 node list 2>/dev/null | sort"
  exit 0
fi

if tmux has-session -t "${SESSION}" 2>/dev/null; then
  if [[ -n "${TMUX:-}" ]]; then
    tmux switch-client -t "${SESSION}"
  else
    exec tmux attach-session -t "${SESSION}"
  fi
  exit 0
fi

if [[ "${mode}" == "attach" ]]; then
  echo "ERROR: tmux session '${SESSION}' does not exist." >&2
  exit 1
fi

for required in \
  "${WORKSPACE}/install/setup.bash" \
  "${QHXD}/install/setup.bash" \
  "${WORKSPACE}/launch/msg_MID360_pointlio_launch.py" \
  "${WORKSPACE}/launch/point_lio_interfaces.launch.py" \
  "${WORKSPACE}/config/point_lio_mid360_rk3588.yaml" \
  "${WORKSPACE}/config/mid360_to_scan.yaml"; do
  if [[ ! -e "${required}" ]]; then
    echo "ERROR: required file is missing: ${required}" >&2
    exit 1
  fi
done

common_setup="cd ${WORKSPACE}; unset LD_LIBRARY_PATH; source /opt/ros/humble/setup.bash; source ${WORKSPACE}/install/setup.bash"
qhxd_setup="cd ${QHXD}; unset LD_LIBRARY_PATH; source /opt/ros/humble/setup.bash; source ${QHXD}/install/setup.bash"

commands=(
  "${qhxd_setup}; if pgrep -f '^${QHXD}/install/standard_robot_pp_ros2/lib/standard_robot_pp_ros2/standard_robot_pp_ros2_node( |$)' >/dev/null; then echo 'C board communication is already running; following its log.'; echo 'Ctrl+C here stops log following only, not C board communication.'; exec tail -n 60 -F ${QHXD}/logs/standard_robot_pp_ros2.log; else echo 'Starting C board communication with Point-LIO parameters.'; exec ros2 launch standard_robot_pp_ros2 standard_robot_pp_ros2.launch.py params_file:=${QHXD}/standard_robot_pp_ros2/config/standard_robot_pp_ros2_pointlio.yaml use_respawn:=false; fi"
  "${common_setup}; if pgrep -f '^${WORKSPACE}/install/livox_ros_driver2/lib/livox_ros_driver2/livox_ros_driver2_node( |$)' >/dev/null; then echo 'MID360 driver is already running; duplicate start skipped.'; exec bash; else exec ros2 launch ${WORKSPACE}/launch/msg_MID360_pointlio_launch.py; fi"
  "${common_setup}; if pgrep -f '^${WORKSPACE}/install/point_lio/lib/point_lio/pointlio_mapping( |$)' >/dev/null; then echo 'Point-LIO is already running; duplicate start skipped.'; exec bash; else exec ros2 run point_lio pointlio_mapping --ros-args --params-file ${WORKSPACE}/config/point_lio_mid360_rk3588.yaml; fi"
  "${common_setup}; if pgrep -f '^/opt/ros/humble/lib/tf2_ros/static_transform_publisher .*--child-frame-id livox_frame( |$)' >/dev/null; then echo 'base_link -> livox_frame static TF is already running; duplicate start skipped.'; exec bash; else exec ros2 run tf2_ros static_transform_publisher --x 0.0 --y 0.0 --z 0.25 --roll 0.0 --pitch 0.0 --yaw 0.0 --frame-id base_link --child-frame-id livox_frame; fi"
  "${common_setup}; if pgrep -f '^${WORKSPACE}/install/loam_interface/lib/loam_interface/loam_interface_node( |$)' >/dev/null; then echo 'Point-LIO navigation interfaces are already running; duplicate start skipped.'; exec bash; else exec ros2 launch ${WORKSPACE}/launch/point_lio_interfaces.launch.py; fi"
  "${common_setup}; if pgrep -f '^/opt/ros/humble/lib/pointcloud_to_laserscan/pointcloud_to_laserscan_node( |$)' >/dev/null; then echo 'pointcloud_to_laserscan is already running; duplicate start skipped.'; exec bash; else exec ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node --ros-args -r cloud_in:=/sensor_scan -r scan:=/scan --params-file ${WORKSPACE}/config/mid360_to_scan.yaml; fi"
)

titles=(
  "1 CBoard"
  "2 MID360"
  "3 Point-LIO"
  "4 Static-TF"
  "5 LIO-Interfaces"
  "6 LaserScan"
)

tmux new-session -d -s "${SESSION}" -n frontend -c "${WORKSPACE}"
tmux set-option -t "${SESSION}" remain-on-exit on
tmux set-option -t "${SESSION}" pane-border-status top
tmux set-option -t "${SESSION}" pane-border-format ' #{pane_index}: #{pane_title} '

panes=("$(tmux display-message -p -t "${SESSION}:frontend.0" '#{pane_id}')")
for _ in 1 2 3 4 5; do
  panes+=("$(tmux split-window -d -P -F '#{pane_id}' -t "${SESSION}:frontend" -c "${WORKSPACE}")")
  tmux select-layout -t "${SESSION}:frontend" tiled >/dev/null
done

for index in 0 1 2 3 4 5; do
  pane="${panes[${index}]}"
  tmux select-pane -t "${pane}" -T "${titles[${index}]}"
  printf -v quoted_command '%q' "${commands[${index}]}"
  tmux send-keys -t "${pane}" "bash -lc ${quoted_command}" C-m
done

tmux select-layout -t "${SESSION}:frontend" tiled >/dev/null
tmux select-pane -t "${panes[0]}"

echo "Started six navigation front-end panes in tmux session '${SESSION}'."
echo "tmux keys: Ctrl+b then arrow=change pane, z=zoom, d=detach."
sleep 1

if [[ -n "${TMUX:-}" ]]; then
  tmux switch-client -t "${SESSION}"
else
  exec tmux attach-session -t "${SESSION}"
fi
