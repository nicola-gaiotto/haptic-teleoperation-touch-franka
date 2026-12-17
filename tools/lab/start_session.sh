#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Part of haptic-teleoperation-touch-franka - Copyright (c) 2026 Nicola Gaiotto
#
# Opens the five terminals of a teleoperation session on the lab PC (docs/10, "Running it"),
# each with the right environment (system Python or conda franky_env) and its title:
#   1 Touch driver   2 Touch motors on + force mode   3 robot node (asks before moving)
#   4 touch_to_franka   5 robot enable/disable (commands ready in the history: press Up)
# The robot is never enabled by this script: enable it yourself in terminal 5.
#
# Usage: tools/lab/start_session.sh [--record NAME] [--dry-run]
#   --record NAME  sixth terminal: ros2 bag record -o NAME_HHMM (topics of docs/10)
#   --dry-run      print the commands instead of opening terminals
# Environment variables (defaults for the lab PC): WS=~/franka_ws ROS_SETUP=/opt/ros/humble/setup.bash
#   CONDA_ENV=franky_env ROBOT_IP=172.16.0.2
set -euo pipefail

WS=${WS:-$HOME/franka_ws}
ROS_SETUP=${ROS_SETUP:-/opt/ros/humble/setup.bash}
CONDA_ENV=${CONDA_ENV:-franky_env}
ROBOT_IP=${ROBOT_IP:-172.16.0.2}
RECORD=""
DRY=0
while [ $# -gt 0 ]; do
  case "$1" in
    --record) RECORD=${2:?--record needs a name}; shift 2 ;;
    --dry-run) DRY=1; shift ;;
    -h|--help) sed -n '4,17p' "$0"; exit 0 ;;
    *) echo "Unknown option: $1" >&2; exit 2 ;;
  esac
done

CFG=$WS/install/franka_teleop/share/franka_teleop/config
DRV=$WS/install/touch_raw_driver/share/touch_raw_driver/config
SYS="conda deactivate 2>/dev/null; source $ROS_SETUP && source $WS/install/setup.bash"
CONDA="source $ROS_SETUP && conda activate $CONDA_ENV && source $WS/install/setup.bash"
ENABLE='ros2 topic pub --once -w 1 /franka/enable std_msgs/msg/Bool "{data: true}"'
DISABLE='ros2 topic pub --once -w 1 /franka/enable std_msgs/msg/Bool "{data: false}"'

T1="$SYS; ros2 run touch_raw_driver touch_raw_driver --ros-args --params-file $DRV/touch_raw_driver.yaml --params-file $CFG/teleop_final.yaml"
T2="$SYS; sleep 4; ros2 topic pub --once -w 1 /touch/enable std_msgs/msg/Bool '{data: true}'; ros2 topic pub --once -w 1 /touch/mode std_msgs/msg/String '{data: force}'; echo 'Touch motors ON, force mode.'"
T3="$CONDA; echo 'The robot will move to the ready pose. Emergency stop at hand.'; read -r -p 'Press Enter to start the robot node (Ctrl+C to skip)... '; python -m franka_teleop.franka_teleop_node --ros-args --params-file $CFG/franka_teleop.yaml --params-file $CFG/teleop_final.yaml -p robot_ip:=$ROBOT_IP -p go_home:=true"
T4="$SYS; sleep 2; ros2 run franka_teleop touch_to_franka --ros-args --params-file $CFG/touch_to_franka.yaml --params-file $CFG/teleop_final.yaml"
T5="$SYS; history -s '$DISABLE'; history -s '$ENABLE'; echo 'Press Up for the enable command (Up twice: disable).'"
TOPICS="/touch/pose /touch/buttons /franka/target /franka/pose /franka/reference /franka/wrench_ext /touch/force /touch/force_rendered /touch/motor_cmd /touch_to_franka/target_local /touch_to_franka/energy"
T6="$SYS; ros2 bag record -o ${RECORD}_\$(date +%H%M) $TOPICS"

RC_DIR=$(mktemp -d /tmp/teleop_session.XXXX)
N=0
open_terminal() {   # title, commands; the shell stays open (same environment) when they end
  if [ "$DRY" = 1 ]; then
    printf '\n# %s\n%s\n' "$1" "$2"
    return
  fi
  N=$((N + 1))
  {
    echo '[ -f ~/.bashrc ] && source ~/.bashrc'
    printf 'PS1=%q"$PS1"\n' "[$1] "
    echo "$2"
  } > "$RC_DIR/t$N.rc"
  gnome-terminal --title="$1" -- bash --rcfile "$RC_DIR/t$N.rc"
}

open_terminal "1 Touch driver" "$T1"
open_terminal "2 Touch motors" "$T2"
open_terminal "3 Robot node" "$T3"
open_terminal "4 touch_to_franka" "$T4"
open_terminal "5 Robot enable" "$T5"
if [ -n "$RECORD" ]; then
  open_terminal "6 Recording" "$T6"
fi
