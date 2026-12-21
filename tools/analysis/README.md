# Analysis tools

| Script | Purpose |
|---|---|
| `teleop_tracking_report.py [seconds]` | Records target, stylus pose and motor commands during keyboard teleoperation; prints lag, off-axis error (e.g. drop in z), settling time and motor saturation for each motion; saves `~/touch_tracking.png`. |
| `final_tracking_figures.py <bag> <out_dir>` | Free-motion tracking of a Touch -> FR3 recording (button held, no contact): delay per axis, error vs speed, error distribution; figures A, B, C of [docs/10](../../docs/10_final_system.md). No ROS needed. |
| `delay_figures.py <dir> <out_dir>` | Time-delay study (labs 2026-12-15, -17 and -18, up to 500 ms each way or in one direction): robot lag, tracking error and stylus drag against the injected delay, both ways and each direction alone (R1), tracking at 0/100/250/500 ms (R2), free stylus after a release against the robot-to-Touch delay, 0/25/50/100 ms and 50 ms with a softer spring (R6); figures of the "Time delay" section of [docs/10](../../docs/10_final_system.md) and of the report. Needs the `dly_*` and `rel_*` bag folders in `<dir>`. No ROS needed. |
| `touch_franka_bag_report.py <bag.db3> [...] --centre x y z [--labels ...] [--plot out.pdf]` | Reads Touch -> Franka rosbags (sqlite3, no ROS needed); prints topic rates, target-stylus offset, lag per axis, error to the box-clipped target, robot and stylus speed; optional comparison plot (one column per bag). |

Run `teleop_tracking_report.py` while `touch_teleop` is running with the motors ON (mode position). Requires
`python3-matplotlib` for the plot.
