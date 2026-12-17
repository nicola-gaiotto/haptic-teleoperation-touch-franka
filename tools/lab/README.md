# Lab tools

| Script | What it does |
|---|---|
| `start_session.sh [--record NAME] [--dry-run]` | Opens the five terminals of a teleoperation session on the lab PC ([docs/10](../../docs/10_final_system.md#running-it-lab-pc)), each with its title and environment: 1 Touch driver, 2 Touch motors on and force mode, 3 robot node (asks before moving to the ready pose), 4 `touch_to_franka`, 5 robot enable/disable (commands in the history, press Up). `--record NAME` adds a sixth terminal with `ros2 bag record -o NAME_HHMM`. `--dry-run` prints the commands. Defaults for the lab PC; override with `WS`, `ROS_SETUP`, `CONDA_ENV`, `ROBOT_IP`. Needs `gnome-terminal`. |

The robot is never enabled by the script.
