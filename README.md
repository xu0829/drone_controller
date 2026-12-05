# Drone Controller

ROS Noetic runtime for the Orange Pi XY navigation path:

```text
VINS odometry -> xy_position_controller -> px4_imu_node -> PX4
                         ^
              Foxglove /initialpose and /drone/xy_goal
```

## Contents

- `map_publisher.py`: publishes the checked-in YAML/PGM map as latched `/map`.
- `xy_position_controller.py`: tracks VINS state, maps `map` goals into `world`, and publishes diagnostics plus a `px4_ned` target.
- `px4_imu_node.py`: existing serial owner with the opt-in MAVLink XY setpoint stream.
- `imu_clock_mapper.py`, `vision_uplink.py`, `vision_timestamp.py`, `px4_nsh_bridge.py`, and `px4_live.py`: same-directory runtime helpers required by the serial owner and coordinate conversion.
- `start_xy_navigation.sh`: starts the map and controller nodes. PX4 output is disabled by default.
- `start_vins_pi.sh`: the full Orange Pi/VINS launcher with navigation readiness checks.
- `navigation_map/`: the map YAML and PGM referenced by the publisher.

## Install location

The launcher assumes this repository is deployed at `/root/xu_drone/live` inside the `vins_pi` container. `start_xy_navigation.sh` sets the map path to `navigation_map/xu_use.yaml` under that directory. Override it with `MAP_YAML=/path/to/map.yaml` when needed.

`start_vins_pi.sh` is the existing full-stack launcher, not a standalone VINS distribution. It expects the container's existing `/root/catkin_ws/src/VINS-Fusion`, camera/ROS packages, PX4 device, and companion live helpers such as `fc_ping.py`, `emitter_guard.py`, `wait_fc_then_start_imu.sh`, and `vins_diag_relay.py`. Deploy this repository alongside that established runtime, or run `start_xy_navigation.sh` directly after the VINS/PX4 stack is already up.

## Start

Inside the container:

```bash
source /opt/ros/noetic/setup.bash
bash /root/xu_drone/live/start_vins_pi.sh
```

The launcher starts `map_publisher.py` and `xy_position_controller.py`, then checks `/map` and the `/drone/xy_goal` subscription. The controller requires fresh VINS odometry and PX4 local position data before accepting a goal.

## Frames and topics

- VINS `/vins_estimator/odometry` is the `world` pose.
- `/px4/local_position_ned` and `/px4/xy_position_target` use `px4_ned` (`x=north`, `y=east`, `z=down`).
- Publish `/initialpose` as `geometry_msgs/PoseWithCovarianceStamped` with `header.frame_id: map` to establish or replace the `map -> world` anchor.
- Publish `/drone/xy_goal` as `geometry_msgs/PointStamped`. Use `frame_id: world` for direct world coordinates or `frame_id: map` after publishing `/initialpose`. The goal z value is ignored; the controller holds the current VINS height captured when the goal is accepted.
- Inspect `/drone/xy_error`, `/drone/xy_goal_world`, `/drone/xy_hold_target`, and `/px4/xy_position_target` in Foxglove.

Example world goal:

```bash
rostopic pub -r 10 /drone/xy_goal geometry_msgs/PointStamped \
  "{header: {frame_id: 'world'}, point: {x: 1.0, y: 1.0, z: 0.0}}"
```

## PX4 output safety switch

`px4_imu_node.py` is the only process that writes MAVLink. Its ROS parameter defaults to disabled. The full navigation launcher explicitly enables it so the mission can prestream a hold target:

```bash
rosparam set /px4_imu/enable_xy_setpoint_stream false
```

After confirming the topics and coordinate frames, an operator may explicitly enable forwarding:

```bash
rosparam set /px4_imu/enable_xy_setpoint_stream true
```

This does not arm, take off, or change flight mode. It only forwards the latest valid `px4_ned` position target at up to about 20 Hz. Invalid goals and stale state are rejected or suppressed; the previous valid goal is retained in memory.

## Diagnostics

From the host, the existing diagnostic script can inspect the ROS and PX4 link:

```bash
bash /home/xu/Documents/Codex/2026-11-26/q/outputs/run_xy_px4_diag.sh
```

The repository does not include flight logs, credentials, backup scripts, or a claim of flight-safety validation. Test actual motion only under the project's established operator procedure.

## OFFBOARD 自动起降任务

已新增独立任务节点 `offboard_mission.py`。完整启动脚本启动后，任务先在未解锁状态预送当前位置，不会自动切 OFFBOARD 或解锁。飞手用遥控器进入 OFFBOARD 后，再由操作者调用 `/offboard_mission/start`；任务自动解锁、相对起飞点升高 1 米、等待 `/drone/xy_goal` 水平目标、到点后下降并确认落地后上锁。

任务的垂直控制使用 PX4 实测 NED 速度反馈：起飞目标速度最高 `0.1 m/s`，下降距起飞参考高度最后 `0.3 m` 时持续发送 `+0.03 m/s` 的 z 轴速度目标，直到飞控报告落地；该高度不会触发空中停桨。

遥控器可随时切出 OFFBOARD 或紧急停桨；任务退出 OFFBOARD 后停止目标流并取消，不会切回 OFFBOARD，也不会在人工上锁后重新解锁。详细话题、命令和首飞检查见 [OFFBOARD 自动起降任务中文操作说明](docs/OFFBOARD_AUTO_MISSION_CN.md)。
