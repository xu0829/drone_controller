# OFFBOARD 自动起降任务（中文操作说明）

## 功能与安全边界

任务节点启动后保持未解锁，在定位有效时以 20 Hz 发送当前 PX4 NED 位置作为预送目标。预送仅满足 PX4 OFFBOARD 的设定值流要求，不会自动解锁或切换飞行模式。

操作者先用遥控器切入 OFFBOARD，再显式调用 `/offboard_mission/start`。程序确认 OFFBOARD、PX4 位置与 VINS 定位新鲜、飞控未解锁且报告已落地后，才请求自动解锁。

任务以 PX4 局部 NED 坐标记录起飞点 `(n0,e0,d0)`，上升目标为 `(n0,e0,d0-1.0)`，即相对起飞点上升 1 米。地图目标只使用转换后的水平 `n/e`，地图 `z` 不参与定高。起飞时 z 轴速度目标最高为 `-0.1 m/s`；到达水平目标后，距起飞参考高度大于 `0.3 m` 时下降速度目标为 `+0.1 m/s`，进入最后 `0.3 m` 后持续发送 `+0.03 m/s`。NED 的正 z 表示向下。PX4 报告落地后 z 速度目标改为零；落地且位置位于目标点附近持续满足条件后，程序请求自动上锁。这里的 `0.3 m` 是切换缓降速度的高度，程序不会在空中停桨。参考高度假设降落区域与起飞点地面高度接近；地面高差较大时不要启动任务。

遥控器始终掌握模式开关和紧急停桨：

- 遥控器切出 OFFBOARD：任务立即取消、停止发设定值，不自动切换任何飞行模式。
- 定位或位置数据过期且仍处于 OFFBOARD：停止发设定值并请求 POSCTL；如果 PX4 串口链路中断，则由 PX4 自身 Offboard loss failsafe 处理。
- VINS 位置超出默认 ±50 米或速度超过 10 米/秒：视为定位异常，阻止任务启动并拒绝用该里程计计算导航目标。
- 遥控器紧急 DISARM：任务取消并锁存，程序不自动重新解锁。请使用飞控已配置且已验证的遥控器紧急停桨开关。
- 任务故障或紧急停桨后不会自动解锁。飞控确认落地且未解锁、位置与速度反馈恢复新鲜并处于 OFFBOARD 后，任务约 4 秒后恢复到待命；再次起飞仍须操作者重新调用 `/offboard_mission/start`。不得在故障原因未排除时重复启动。

## 启动与操作

完整 VINS 启动流程会启动地图、目标转换器与任务待命节点，并设置 `/px4_imu/enable_xy_setpoint_stream=true`。检查：

```bash
rostopic echo -n 1 /px4/mode
rostopic echo -n 1 /px4/armed
rostopic echo -n 1 /px4/landed
rostopic echo -n 1 /px4/local_velocity_ned
rostopic echo -n 1 /offboard_mission/state
rostopic hz /px4/xy_position_target/mission
```

确认状态为 `READY`、`/px4/armed` 为 `false`，且位置目标约 20 Hz。只有进入 `HOLD` 后发布的目标才会被接收；待命期间发过的旧目标不会触发任务。操作者用遥控器切入 OFFBOARD 后，显式启动：

```bash
rosservice call /offboard_mission/start
```

等待任务状态依次进入 `TAKEOFF`、`HOLD`、`GOTO_GOAL`、`DESCEND`、`DISARM`、`COMPLETE`。起飞定高后，在 Foxglove 持续发布 map 锚点及水平目标，或在 `world` 坐标中发布 `/drone/xy_goal`：

```bash
rostopic pub -r 10 /drone/xy_goal geometry_msgs/PointStamped \
  "{header: {frame_id: 'world'}, point: {x: 1.0, y: 1.0, z: 0.0}}"
```

地图目标必须先用 `/initialpose` 设置 `map → world` 锚点。单次发布的目标在进入 `HOLD` 后短暂有效并被任务锁存为航点；航点锁存后，即使停止发布也会继续飞向该点。坐标转换依赖当前 VINS 与飞控局部位置状态；重定位或移动初始锚点后，停止任务并重新设置锚点。目标的 `z` 会被忽略。

默认最大水平目标距离为起飞点 5 米（ROS 参数 `~max_goal_distance`）。更远的点会被忽略，任务继续悬停等待有效目标。目标点的降落高度使用起飞参考高度，因此仅适用于起飞点与目标地面高度接近的区域。

## 话题与服务

| 名称 | 用途 |
| --- | --- |
| `/px4/mode` | PX4 当前主模式 |
| `/px4/armed` | PX4 解锁状态 |
| `/px4/landed` | PX4 landed 状态 |
| `/px4/local_position_ned` | PX4 NED 局部位置 |
| `/px4/local_velocity_ned` | 飞控实测 NED 速度，`linear.z > 0` 表示下降 |
| `/px4/mission_vertical_velocity` | 自动任务的 z 轴速度目标，起飞和下降阶段发送 |
| `/drone/xy_goal_px4` | 地图/世界目标转换后的 PX4 NED 候选点 |
| `/px4/xy_position_target/mission` | 自动任务目标，过期时不回退到手动目标 |
| `/offboard_mission/state` | 任务状态 |
| `/offboard_mission/status` | 人类可读任务状态 |
| `/offboard_mission/start` | 操作者显式启动任务 |
| `/px4/arm` | 任务专用 ARM/DISARM 服务；ARM 受 OFFBOARD 和状态门控 |
| `/px4/request_posctl` | 定位故障时请求 POSCTL；不提供切入 OFFBOARD 服务 |

## 首次飞行前检查

1. 拆桨台架验证 ROS 话题、模式解码、ARM/DISARM ACK 与 heartbeat 确认、模式退出和定位超时处理。
2. 确认遥控器的 OFFBOARD 退出开关、紧急停桨开关和 PX4 Position 模式均能独立工作。
3. 只读检查 PX4 `COM_OF_LOSS_T`、`COM_OBL_RC_ACT`，确认失去设定值后的动作符合飞手预期；不符合时不得飞行。
4. 首飞应由操作者在无遮挡、低风险场地执行，保持随时能切出 OFFBOARD 或紧急停桨。程序部署和待命验证不代表已经完成空中验证。

`/px4/arm` 的自动解锁与自动上锁是任务的一部分；本说明不建议在没有台架和现场验证前执行真实飞行。
