# Offboard 自动任务实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在现有 ROS Noetic / pymavlink 架构上实现遥控器掌握 OFFBOARD 开关、操作者显式启动任务后自动起飞、定点飞行、降落和停桨。

**Architecture:** `offboard_mission.py` 负责任务状态机；`px4_imu_node.py` 保持唯一 MAVLink 串口所有者，新增飞控状态镜像、ARM/DISARM 与 Position 模式请求接口。任务节点启动后先在未解锁状态预送当前位置目标，待遥控器进入 OFFBOARD 且操作者显式启动后才 ARM。任务期间任务目标拥有优先权；遥控器退出 OFFBOARD 后停止发目标并尊重当前模式。

**Tech Stack:** ROS Noetic、Python 3、rospy、pymavlink、标准 ROS 消息/服务、unittest。

**Spec:** `docs/superpowers/specs/2026-11-28-offboard-auto-mission-design.md`

## 全局约束

- 只允许 `px4_imu_node.py` 读写飞控 MAVLink 串口。
- OFFBOARD 进入和正常退出由遥控器决定；任务程序不得自动切入或切回 OFFBOARD。
- 任务程序必须在未解锁时先预送当前位置目标；不得因预送目标 ARM 或转动电机。
- 任务启动必须通过操作者显式请求；只有确认 OFFBOARD 且预检通过后才 ARM。
- 地图 `z` 不参与高度控制；起飞高度基于起飞时 PX4 `px4_ned` 位置，相对上升 1 米。
- 遥控器紧急 DISARM 优先；任务一旦观察到未解锁，不得自动重新 ARM。
- `px4_imu_node.py` 修改前先备份当前版本，并将原版备份保存在仓库。
- 定位失效且仍在 OFFBOARD 时停止位置目标并请求 Position；当前模式已离开 OFFBOARD 时只停发和取消任务，不覆盖当前模式。
- 真实 ARM/起飞只由现场操作者在检查环境后显式触发；部署验证阶段保持未解锁。

## Review Focus

- PX4 心跳模式解码错误可能误报 OFFBOARD/Position；用 pymavlink PX4 custom mode 样例测试各模式值。
- 串口或任务节点中断时目标流停止；验证目标超时后不再发送，并确认依赖的 PX4 Offboard failsafe 配置。
- 地图目标转换与 PX4 NED 高度符号可能不一致；测试 map/world 目标转换及 NED 上升 1 米使用 `z_ref - 1.0`。
- 定位数据过期但遥控器仍在 OFFBOARD；验证程序不继续输出旧目标，并只请求 Position 一次。
- 遥控器退出或紧急 DISARM 后任务回调可能重试 ARM；验证任务进入取消锁存态且无后续 ARM 请求。

---

### Task 1：备份现场源码并建立 ROS/PX4 接口测试基线

**Files:**
- Create: `backups/px4_imu_node.pre_offboard.py`
- Create: `tests/test_px4_mode_decode.py`
- Modify: `px4_imu_node.py`（仅在备份确认后）

**Interfaces:**
- 备份必须逐字保存开始实施时的 `px4_imu_node.py`，并记录来源路径和备份时间。
- 模式解码函数：`decode_px4_mode(base_mode: int, custom_mode: int) -> str`，至少返回 `OFFBOARD`、`POSCTL`、`OTHER`。

- [ ] **Step 1: 通过 SSH 只读确认部署目录、当前源码版本和 ROS 容器名称**

运行 `ssh orangepi@192.168.2.110` 后读取 `/root/xu_drone/live/px4_imu_node.py`、`/root/xu_drone/live/start_xy_navigation.sh` 与容器状态；确认现场源码和仓库版本差异并记录，不覆盖现场独有改动。

- [ ] **Step 2: 建立可回退的源码备份**

从开始实施时的仓库源码创建 `backups/px4_imu_node.pre_offboard.py`；若现场源码有未进入 Git 的改动，另外保存一份现场原版并在 README/部署记录中注明，之后才允许替换。

- [ ] **Step 3: 写模式解码单元测试并验证失败**

测试 PX4 `HEARTBEAT` 的 OFFBOARD、POSCTL、其他模式和未识别模式映射，运行 `python3 -m unittest tests.test_px4_mode_decode -v`，确认新函数缺失时失败。

- [ ] **Step 4: 实现解码函数并通过测试**

在独立 helper 中按 pymavlink/PX4 custom mode 常量解码，不使用易变的显示字符串猜模式；运行同一 unittest 命令，预期全部通过。

### Task 2：扩展唯一串口所有者的飞控状态与受控命令接口

**Files:**
- Modify: `px4_imu_node.py`
- Create: `px4_command_bridge.py`（若接口实现适合拆分则按此文件）
- Create: `tests/test_px4_command_bridge.py`

**Interfaces:**
- 发布 `/px4/mode` (`std_msgs/String`)、`/px4/armed` (`std_msgs/Bool`)、`/px4/landed` (`std_msgs/Bool`)。
- 提供 `/px4/arm` (`std_srvs/SetBool`)；`data=true` 解锁，`false` 请求上锁，响应必须等待并报告 PX4 确认。
- 订阅 `/offboard_mission/state`；只在状态为 `ARM_REQUEST`、任务活动且 PX4 当前为 OFFBOARD 时接受 ARM 请求，防止 PRESTREAM/READY 意外起桨。
- 提供 `/px4/request_posctl` (`std_srvs/Trigger`)；仅任务故障流程调用，绝不提供自动进入 OFFBOARD 的服务。
- 订阅 `/px4/xy_position_target/mission`，验证 `frame_id == px4_ned`、坐标有限且接收时间不超过 0.5 秒；任务目标有效时优先于既有手动目标。
- 任务目标失效时不重复发送旧目标；由 PX4 Offboard failsafe 处理发送流丢失。

- [ ] **Step 1: 为 ARM 命令确认、拒绝、超时、飞控紧急 DISARM 编写失败测试**
- [ ] **Step 2: 运行 `python3 -m unittest tests.test_px4_command_bridge -v` 确认接口行为测试失败**
- [ ] **Step 3: 在唯一串口主循环中处理 MAVLink 命令和状态镜像**

只在 `px4_imu_node.py` 的 MAVLink 主循环发送命令；ROS 回调只入队。通过 PX4 心跳发布模式和 armed 状态，通过 `EXTENDED_SYS_STATE` 发布 landed 状态。遥控器令 armed 变为 false 时，清空任务命令队列并禁止任何待处理 ARM 重试。

- [ ] **Step 4: 运行 `python3 -m unittest tests.test_px4_command_bridge -v`，确认测试通过**
- [ ] **Step 5: 运行 `python3 -m py_compile px4_imu_node.py px4_command_bridge.py`**

### Task 3：分离目标转换结果并防止手动/任务目标争抢

**Files:**
- Modify: `xy_position_controller.py`
- Modify: `px4_imu_node.py`
- Create: `tests/test_target_priority.py`

**Interfaces:**
- `xy_position_controller.py` 保留现有手动输出 `/px4/xy_position_target`，另发布经 `map/world → px4_ned` 转换的 `/drone/xy_goal_px4` 候选目标。
- `px4_imu_node.py` 在 `/px4/xy_position_target/mission` 新鲜有效时只转发任务目标；任务目标过期时停止发送，不退回旧任务点。任务未活动时继续接受手动目标。
- `/offboard_mission/active` (`std_msgs/Bool`) 标记任务独占目标源；活动时禁止手动 setpoint 覆盖任务目标。

- [ ] **Step 1: 写测试覆盖任务目标优先、目标过期不回退、任务结束恢复手动源**
- [ ] **Step 2: 运行 `python3 -m unittest tests.test_target_priority -v` 确认失败**
- [ ] **Step 3: 增加 PX4 候选目标发布和目标优先仲裁**
- [ ] **Step 4: 运行 `python3 -m unittest tests.test_target_priority -v` 确认通过**
- [ ] **Step 5: 运行 `python3 -m py_compile xy_position_controller.py px4_imu_node.py`**

### Task 4：实现 `offboard_mission.py` 自动起降状态机

**Files:**
- Create: `offboard_mission.py`
- Create: `tests/test_offboard_mission.py`

**Interfaces:**
- 订阅 `/px4/local_position_ned`、`/vins_estimator/odometry`、`/px4/mode`、`/px4/armed`、`/px4/landed`、`/drone/xy_goal_px4`。
- 发布 `/px4/xy_position_target/mission` (`geometry_msgs/PointStamped`，`frame_id=px4_ned`) 和 `/offboard_mission/active`。
- 提供 `/offboard_mission/start` (`std_srvs/Trigger`)；只在 READY 且模式为 OFFBOARD、定位/位置新鲜、已上锁、未落地状态一致时启动。
- 发布 `/offboard_mission/state` 与 `/offboard_mission/status`。
- 默认预送频率 20 Hz；目标有效期 0.5 秒；所有阈值用 ROS 参数提供。

- [ ] **Step 1: 为待命预送、OFFBOARD 未确认拒绝启动、自动 ARM 后起飞、目标到达后下降、landed 后 DISARM 写状态机测试**
- [ ] **Step 2: 覆盖遥控器退出 OFFBOARD、遥控器紧急 DISARM、定位过期和命令超时，确认取消锁存且无重新 ARM**
- [ ] **Step 3: 运行 `python3 -m unittest tests.test_offboard_mission -v` 确认测试失败**
- [ ] **Step 4: 实现状态机**

状态顺序为 `IDLE → PRESTREAM_HOLD → READY → PRECHECK → ARM → TAKEOFF → HOLD → GOTO_GOAL → DESCEND → DISARM → COMPLETE`。以起飞时 PX4 NED 位置 `(n0,e0,d0)` 为参考，起飞目标为 `(n0,e0,d0-1.0)`；到达地图目标转换后的水平位置后，在目标点下降至 `d0`。目标高度固定在起飞点上方 1 米，地图目标 z 忽略。位置流失效且仍在 OFFBOARD 时停发并请求 Position；观察到模式已非 OFFBOARD 时停发/取消且不请求覆盖模式；落地确认使用 PX4 landed 状态和目标附近的位置。

- [ ] **Step 5: 运行 `python3 -m unittest tests.test_offboard_mission -v` 确认通过**
- [ ] **Step 6: 运行 `python3 -m py_compile offboard_mission.py`**

### Task 5：启动流程、操作说明和本地集成检查

**Files:**
- Modify: `start_xy_navigation.sh`
- Modify: `start_vins_pi.sh`
- Modify: `README.md`
- Create: `tests/test_navigation_launch_config.py`

**Interfaces:**
- 启动后任务节点进入未解锁待命，定位新鲜时开始 20 Hz 预送；不自动 ARM。
- 操作者通过 ROS service 显式调用 `/offboard_mission/start`。
- README 说明 RC 先切 OFFBOARD，显式 start 后自动起降；遥控器退出 OFFBOARD/紧急 DISARM 行为；failsafe 前置条件及恢复流程。

- [ ] **Step 1: 写启动配置测试，验证启动时不 ARM、不强制切 OFFBOARD，failsafe 未确认时任务保持 READY/禁止 start**
- [ ] **Step 2: 运行 `python3 -m unittest tests.test_navigation_launch_config -v` 确认失败**
- [ ] **Step 3: 接入任务待命节点并设置安全默认参数**
- [ ] **Step 4: 更新中文操作说明、参数表、话题表和故障处理步骤**
- [ ] **Step 5: 运行所有 unittest、`python3 -m py_compile *.py`、`bash -n start_xy_navigation.sh start_vins_pi.sh` 和 `git diff --check`**

### Task 6：SSH 部署与未解锁待命验证

**Files:**
- Deploy: `/root/xu_drone/live/px4_imu_node.py` 及备份、`xy_position_controller.py`、`offboard_mission.py`、启动脚本和文档依赖
- Record: `docs/superpowers/plans/2026-11-28-offboard-auto-mission.md`

- [ ] **Step 1: 在香橙派上验证完整备份已存在，再部署文件到 `/root/xu_drone/live`**
- [ ] **Step 2: 容器内执行 `python3 -m py_compile` 和 shell 语法检查，确认现有 VINS/PX4 节点没有重复实例**
- [ ] **Step 3: 启动任务待命节点，检查 `/px4/mode`、`/px4/armed`、`/px4/local_position_ned`、目标频率与状态话题**
- [ ] **Step 4: 验证待命时 `/px4/armed=false` 且任务未调用 ARM；不调用 `/offboard_mission/start`，不做真实起飞**
- [ ] **Step 5: 若现场 failsafe 参数、定位、模式或目标流与设计不符，停止部署并报告，不在远端擅自改飞控参数或起飞**

## 实施前置检查

- 远端源码、参数和服务命名与本地版本可能有差异；部署任务先备份并比对。
- PX4 必须支持 Offboard 且本地位置估计有效；Position 模式也依赖有效位置估计。
- 只读检查 `COM_OF_LOSS_T` 和 `COM_OBL_RC_ACT`；若 Offboard loss action 与批准的安全策略不符，仅记录并暂停，不在本次部署中静默修改飞控安全参数。
- 用户当前授权远程部署和待命验证；没有授权助手实际 ARM、起飞或触发自动降落流程。
