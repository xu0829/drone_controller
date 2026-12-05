#!/usr/bin/env python3
"""ROS1 节点：把 PX4 的 HIGHRES_IMU 直接变成 /imu 话题（给 VINS-Fusion 用）。

为什么不用 mavros：
  · 容器是 ROS1 Noetic，mavros 得装一整套 + 配 FCU URL，还得 relay 一次
    （/mavros/imu/data_raw → /imu），多一层就多一处时间戳被改的机会。
  · 香橙派那套桥（vio_bridge_combined.py）本身就是直接用 pymavlink 读串口的，
    这里走同一条路，将来往香橙派搬的时候行为一致。

两件必须做对的事（做错了是静默错，不报错）：

1. 时间戳用【飞控采样时钟】映射，不是【到达时刻】。
   实测：接收 dt 中位 6.067ms / 采样 dt 中位 4.552ms —— 两者不一样，说明样本是
   成簇到达的。直接拿到达时刻打戳，等于把串口+调度的抖动灌进预积分。
   映射策略直接搬香橙派的 ImuClockMapper（mode='slow'），一行不改。

2. 坐标轴要做 FRD→FLU 翻转（y、z 取负）。
   PX4 的 HIGHRES_IMU 是 FRD（x前/y右/z下）；标定包的 /imu 实测静止时
   accel.z = +9.775，是 FLU。Kalibr 的外参就是在这个 FLU body 系下标出来的，
   不翻的话 body_T_cam 会静默对不上。

用法:
    python3 px4_imu_node.py [/dev/ttyACM0] [baud=115200]
    环境变量 IMU_CLOCK_MODE 可切 'slow'(默认) / 'lower' / 'ema005'
"""
import os
import sys
import time
import math
import threading
from collections import deque

import rospy
from geometry_msgs.msg import PointStamped, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, SetBoolResponse, Trigger, TriggerResponse

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from imu_clock_mapper import ImuClockMapper  # noqa: E402
from px4_mode import decode_px4_mode  # noqa: E402
from px4_command_bridge import (Px4CommandGate, command_confirmed,
                                select_position_target)  # noqa: E402
from navigation_safety import valid_vins_state  # noqa: E402

# ★ 必须在 import pymavlink 之前：切 MAVLink 2。理由（实测，见 VISION_UPLINK_CN.md）：
#   102 号消息的 covariance 是【扩展字段】，MAVLink 1 压根带不出去 —— PX4 收到会补零，
#   若 EKF2_EV_NOISE_MD=1 就是"零方差 = 无限自信"，比不传更糟。
#   升 v2 只改帧格式（头 6→10 字节），IMU 的载荷字段一个都没变；而且 v2 的解析器
#   两种帧都能收，就算飞控继续回 v1 帧也不受影响。要退回：export MAVLINK20=0
os.environ.setdefault('MAVLINK20', '1')

from pymavlink import mavutil  # noqa: E402

# 视觉上行（VINS odometry → PX4）+ 飞控遥测镜像。跑在本进程里是硬要求：
# /dev/ttyACM0 的字节只给一个 reader，另起进程会和这里抢字节。
# 用 try/except 包住 —— 这个模块出任何问题都不许挡到 IMU 桥。VISION_UPLINK=0 可整体关。
try:
    if os.environ.get('VISION_UPLINK', '1') != '0':
        from vision_uplink import VisionUplink  # noqa: E402
    else:
        VisionUplink = None
except Exception as _e:  # noqa: BLE001
    VisionUplink = None
    print('[imu] vision_uplink 加载失败（IMU 不受影响）: %s' % _e, file=sys.stderr)

# PX4 NSH 命令桥：复用本进程已有的 MAVLink 连接。ROS 回调只入队，真正的
# SERIAL_CONTROL 收发都在下面的主循环里，绝不另开 reader / connection。
# 与视觉上行一样用 try/except 包住 —— 桥坏了不许挡 IMU。PX4_NSH=0 可整体关。
try:
    if os.environ.get('PX4_NSH', '1') != '0':
        from px4_nsh_bridge import Px4NshBridge  # noqa: E402
    else:
        Px4NshBridge = None
except Exception as _e:  # noqa: BLE001
    Px4NshBridge = None
    print('[imu] px4_nsh_bridge 加载失败（IMU 不受影响）: %s' % _e, file=sys.stderr)

PUB_TOPIC = '/imu'
FRAME_ID = 'imu'
PORT = sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyACM0'
BAUD = int(sys.argv[2]) if len(sys.argv) > 2 else 115200
# PX4 HIGHRES_IMU request is deliberately fixed at 150 Hz for this vehicle.
# Do not let a stale ROS parameter silently turn this into 50/200 Hz.
RATE_HZ = 150.0
CLOCK_MODE = os.environ.get('IMU_CLOCK_MODE', 'slow')

# HIGHRES_IMU = 105；150Hz = 6666us
MSG_ID_HIGHRES_IMU = 105
INTERVAL_US = int(1e6 / RATE_HZ)


def _load_ros_params():
    """Resolve private ROS parameters after the node has initialized."""
    global PUB_TOPIC, FRAME_ID, PORT, BAUD, CLOCK_MODE
    PUB_TOPIC = rospy.get_param('~topic', PUB_TOPIC)
    FRAME_ID = rospy.get_param('~frame_id', FRAME_ID)
    if len(sys.argv) <= 1:
        PORT = rospy.get_param('~port', PORT)
    if len(sys.argv) <= 2:
        BAUD = int(rospy.get_param('~baud', BAUD))
    CLOCK_MODE = os.environ.get('IMU_CLOCK_MODE',
                                rospy.get_param('~clock_mode', CLOCK_MODE))


class Px4ImuNode:
    def __init__(self):
        self.pub = rospy.Publisher(PUB_TOPIC, Imu, queue_size=200)
        self.clock = ImuClockMapper(mode=CLOCK_MODE, nominal_rate=RATE_HZ)
        self.master = None
        self.n_pub = 0
        self.n_short_dt = 0
        self.last_scale_ppm = 0.0
        self.last_stamp = None
        self.t_start = time.time()
        self.t_last_report = time.time()
        self.lock = threading.Lock()
        self._stop = threading.Event()
        self.xy_target = None
        self.xy_target_wall = 0.0
        self.mission_target = None
        self.mission_target_wall = 0.0
        self.mission_vertical_velocity = None
        self.mission_vertical_velocity_wall = 0.0
        self.mission_vertical_speed_max = float(
            rospy.get_param('~mission_vertical_speed_max', 0.1))
        self.mission_owns_target = False
        self.xy_last_send = 0.0
        self.xy_last_param_check = 0.0
        self.xy_output_enabled = False
        self.xy_start_monotonic = time.monotonic()
        self.mode_pub = rospy.Publisher('/px4/mode', String, queue_size=5, latch=True)
        self.armed_pub = rospy.Publisher('/px4/armed', Bool, queue_size=5, latch=True)
        self.landed_pub = rospy.Publisher('/px4/landed', Bool, queue_size=5, latch=True)
        self.gate = Px4CommandGate()
        self._command_lock = threading.Lock()
        self._command_queue = deque()
        self._active_command = None
        self._last_heartbeat = 0.0
        self._landed = None
        self._landed_wall = 0.0
        self._vins_valid_wall = 0.0
        self._mission_state = 'IDLE'
        rospy.Subscriber('/offboard_mission/state', String,
                         self._on_mission_state, queue_size=1)
        rospy.Subscriber('/offboard_mission/active', Bool,
                         self._on_mission_active, queue_size=1)
        self.arm_service = rospy.Service('/px4/arm', SetBool, self._on_arm_request)
        self.posctl_service = rospy.Service('/px4/request_posctl', Trigger,
                                            self._on_posctl_request)
        rospy.Subscriber('/px4/xy_position_target', PointStamped,
                         self._on_xy_position_target, queue_size=1)
        rospy.Subscriber('/px4/xy_position_target/mission', PointStamped,
                         self._on_mission_target, queue_size=1)
        rospy.Subscriber('/px4/mission_vertical_velocity', TwistStamped,
                         self._on_mission_vertical_velocity, queue_size=1)
        rospy.Subscriber('/vins_estimator/odometry', Odometry,
                         self._on_navigation_odom, queue_size=5)

        # 视觉上行（与 IMU 共用一条 MAVLink 连接；所有串口 I/O 都在主循环里做）
        self.uplink = None
        # (fc_usec, host_stamp, scale_ppm, offset_s, reset_n)：HIGHRES_IMU 回退映射诊断
        self.vision_ref = None
        if VisionUplink is not None:
            try:
                self.uplink = VisionUplink()
            except Exception as e:  # noqa: BLE001
                rospy.logwarn('视觉上行初始化失败（IMU 不受影响）: %s', e)
                self.uplink = None

        # PX4 NSH 命令桥：同样只在本进程主循环里收发，ROS 回调只入队。
        self.nsh = None
        if Px4NshBridge is not None:
            try:
                self.nsh = Px4NshBridge()
            except Exception as e:  # noqa: BLE001
                rospy.logwarn('NSH 桥初始化失败（IMU 不受影响）: %s', e)
                self.nsh = None

        # 原始三元组落盘：飞控采样时刻、到达时刻、映射后时间戳。
        # 事后才能判断 offset 的漂移到底是"两个时钟速率差"（线性）还是
        # "串口/USB 传输延迟"（游走、跳变）—— 两者在 mapper 眼里长得一样，
        # 但只有前者该被当成 scale 去拉伸 IMU 时间轴。
        self.csv = None
        csv_path = os.environ.get('IMU_CSV', '')
        if csv_path:
            self.csv = open(csv_path, 'w', buffering=1)
            self.csv.write('sensor_time,arrival_time,stamp,scale_ppm\n')
            rospy.loginfo('原始时间对落盘: %s', csv_path)

    def _on_xy_position_target(self, message):
        if message.header.frame_id != 'px4_ned':
            rospy.logwarn_throttle(5.0, '忽略位置目标：frame_id 必须为 px4_ned')
            return
        p = message.point
        target = (float(p.x), float(p.y), float(p.z))
        if not all(math.isfinite(v) for v in target):
            rospy.logwarn_throttle(5.0, '忽略非有限 PX4 位置目标')
            return
        with self.lock:
            self.xy_target = target
            self.xy_target_wall = time.monotonic()

    def _on_mission_state(self, message):
        self._mission_state = message.data
        if self._mission_state not in ('TAKEOFF', 'DESCEND'):
            self.mission_vertical_velocity = None
            self.mission_vertical_velocity_wall = 0.0
        self.mission_owns_target = self._mission_state not in (
            'IDLE', 'COMPLETE', 'CANCELLED', 'FAULT')
        if self._mission_state in ('FAULT', 'CANCELLED'):
            self.gate.cancel()
        self.gate.set_mission_state(self._mission_state)
        now = time.monotonic()
        if self.gate.cancelled and self.gate.reset_on_ground(
                self._landed, now - self._landed_wall <= 1.5,
                now - self._last_heartbeat <= 1.0):
            rospy.loginfo('落地且未解锁，PX4 命令门控已恢复；等待显式启动任务')
        self.gate.set_mission_active(self._mission_state not in
                                     ('IDLE', 'COMPLETE', 'CANCELLED', 'FAULT'))

    def _on_mission_active(self, message):
        self.mission_owns_target = bool(message.data)

    def _on_mission_vertical_velocity(self, message):
        if message.header.frame_id != 'px4_ned':
            self.mission_vertical_velocity = None
            self.mission_vertical_velocity_wall = 0.0
            return
        stamp_age = rospy.Time.now().to_sec() - message.header.stamp.to_sec()
        if message.header.stamp.is_zero() or stamp_age < -0.2 or stamp_age > 0.5:
            self.mission_vertical_velocity = None
            self.mission_vertical_velocity_wall = 0.0
            return
        vz = float(message.twist.linear.z)
        if not math.isfinite(vz) or abs(vz) > self.mission_vertical_speed_max + 1e-6:
            rospy.logwarn_throttle(5.0, '忽略无效或超过 %.3f m/s 的任务 Z 速度目标',
                                   self.mission_vertical_speed_max)
            self.mission_vertical_velocity = None
            self.mission_vertical_velocity_wall = 0.0
            return
        self.mission_vertical_velocity = vz
        self.mission_vertical_velocity_wall = time.monotonic()

    def _on_mission_target(self, message):
        if message.header.frame_id != 'px4_ned':
            return
        p = message.point
        target = (float(p.x), float(p.y), float(p.z))
        if not all(math.isfinite(v) for v in target):
            return
        self.mission_target = target
        self.mission_target_wall = time.monotonic()

    def _on_navigation_odom(self, message):
        p = message.pose.pose.position
        v = message.twist.twist.linear
        stamp_age = rospy.Time.now().to_sec() - message.header.stamp.to_sec()
        if (message.header.frame_id not in ('', 'world') or
                message.header.stamp.is_zero() or stamp_age < -0.2 or
                stamp_age > 0.5 or
                not valid_vins_state((p.x, p.y, p.z), (v.x, v.y, v.z))):
            return
        self._vins_valid_wall = time.monotonic()

    def _on_arm_request(self, request):
        heartbeat_fresh = time.monotonic() - self._last_heartbeat <= 1.0
        if request.data and (not self.gate.arm_allowed() or not heartbeat_fresh):
            return SetBoolResponse(success=False,
                                   message='ARM 仅在新鲜心跳、OFFBOARD 且任务处于 ARM_REQUEST 时允许')
        if not request.data and (
                self._mission_state != 'DISARM' or self._landed is not True or
                time.monotonic() - self._landed_wall > 1.5 or
                not heartbeat_fresh or self.gate.cancelled):
            return SetBoolResponse(success=False,
                                   message='DISARM 仅在任务确认落地且 landed/心跳新鲜时允许')
        event = threading.Event()
        item = {'kind': 'arm', 'arm': bool(request.data), 'event': event,
                'result': False, 'message': '等待飞控确认'}
        with self._command_lock:
            self._command_queue.append(item)
        if not event.wait(4.0):
            return SetBoolResponse(success=False, message='等待 PX4 命令确认超时')
        return SetBoolResponse(success=item['result'], message=item['message'])

    def _on_posctl_request(self, _request):
        if self.gate.mode != 'OFFBOARD':
            return TriggerResponse(success=False, message='飞控已不在 OFFBOARD；不覆盖遥控器模式')
        event = threading.Event()
        item = {'kind': 'posctl', 'event': event, 'result': False,
                'message': '等待 PX4 模式确认'}
        with self._command_lock:
            self._command_queue.append(item)
        if not event.wait(3.0):
            return TriggerResponse(success=False, message='等待 PX4 模式确认超时')
        return TriggerResponse(success=item['result'], message=item['message'])

    def _observe_heartbeat(self, msg):
        mode = decode_px4_mode(msg.base_mode, msg.custom_mode)
        armed = bool(int(msg.base_mode) & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        previous_mode = self.gate.mode
        old_armed = self.gate.armed
        self.gate.update_mode(mode)
        self.gate.update_armed(armed)
        self._last_heartbeat = time.monotonic()
        if previous_mode == 'OFFBOARD' and mode != 'OFFBOARD':
            self._cancel_pending_arms('遥控器已退出 OFFBOARD')
            if self._active_command is not None and self._active_command['kind'] == 'arm':
                item = self._active_command
                item['message'] = '遥控器已退出 OFFBOARD，取消待确认 ARM'
                item['event'].set()
                self._active_command = None
        self.mode_pub.publish(String(data=mode))
        self.armed_pub.publish(Bool(data=armed))
        if old_armed is True and not armed:
            self._cancel_pending_arms('遥控器或飞控已上锁')

    def _cancel_pending_arms(self, reason):
        with self._command_lock:
            kept = deque()
            while self._command_queue:
                item = self._command_queue.popleft()
                if item['kind'] == 'arm':
                    item['message'] = reason
                    item['event'].set()
                else:
                    kept.append(item)
            self._command_queue = kept

    def _tick_commands(self):
        now = time.monotonic()
        if self._active_command is not None:
            item = self._active_command
            if (item['kind'] == 'arm' and item.get('ack') ==
                    mavutil.mavlink.MAV_RESULT_ACCEPTED and
                    command_confirmed(item['ack'], int(bool(self.gate.armed)), item['arm'])):
                item['result'] = True
                item['message'] = 'PX4 心跳已确认 ' + ('ARMED' if item['arm'] else 'DISARMED')
                item['event'].set()
                self._active_command = None
            elif now >= item['deadline']:
                item['message'] = 'PX4 未在超时内确认命令'
                item['event'].set()
                self._active_command = None
            elif item['kind'] == 'posctl' and self.gate.mode == 'POSCTL':
                item['result'] = True
                item['message'] = 'PX4 心跳已确认 POSCTL'
                item['event'].set()
                self._active_command = None
            return
        with self._command_lock:
            if not self._command_queue:
                return
            item = self._command_queue.popleft()
        if item['kind'] == 'arm' and item['arm'] and not self.gate.arm_allowed():
            item['message'] = 'ARM 门控条件已失效'
            item['event'].set()
            return
        if item['kind'] == 'arm' and not item['arm'] and (
                self._mission_state != 'DISARM' or self._landed is not True or
                now - self._landed_wall > 1.5 or
                now - self._last_heartbeat > 1.0 or self.gate.cancelled):
            item['message'] = 'DISARM 门控条件已失效'
            item['event'].set()
            return
        if item['kind'] == 'posctl' and self.gate.mode != 'OFFBOARD':
            item['message'] = '飞控已不在 OFFBOARD；未覆盖当前模式'
            item['event'].set()
            return
        if self.master is None:
            item['message'] = 'MAVLink 未连接'
            item['event'].set()
            return
        if item['kind'] == 'arm':
            self.master.mav.command_long_send(
                self.master.target_system, self.master.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                1.0 if item['arm'] else 0.0, 0, 0, 0, 0, 0, 0)
        else:
            custom_mode = (3 << 16)  # PX4 POSCTL
            self.master.mav.set_mode_send(
                self.master.target_system,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, custom_mode)
        item['deadline'] = now + 2.5
        self._active_command = item

    def _observe_landed(self, msg):
        landed = int(msg.landed_state) == mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND
        self._landed = landed
        self._landed_wall = time.monotonic()
        self.landed_pub.publish(Bool(data=landed))

    def _tick_xy_position_target(self):
        """Only the serial owner sends PX4 setpoints; sending is opt-in and off by default."""
        now = time.monotonic()
        if now - self.xy_last_param_check >= 1.0:
            self.xy_last_param_check = now
            enabled = bool(rospy.get_param('~enable_xy_setpoint_stream', False))
            if enabled != self.xy_output_enabled:
                self.xy_output_enabled = enabled
                rospy.logwarn('XY position setpoint stream %s',
                              'ENABLED' if enabled else 'disabled')
        if not self.xy_output_enabled or self.master is None:
            return
        if self.gate.cancelled:
            return
        if (self.mission_owns_target and
                time.monotonic() - self._vins_valid_wall > 0.5):
            return
        with self.lock:
            manual_target, manual_wall = self.xy_target, self.xy_target_wall
        target = select_position_target(
            self.mission_owns_target, self.mission_target,
            now - self.mission_target_wall, manual_target,
            now - manual_wall)
        if target is None or now - self.xy_last_send < 0.05:
            return
        try:
            mixed_vertical = (self.mission_owns_target and
                             self._mission_state in ('TAKEOFF', 'DESCEND'))
            if mixed_vertical:
                if (self.mission_vertical_velocity is None or
                        now - self.mission_vertical_velocity_wall > 0.5):
                    return
                # Keep XY position control, ignore Z position, and enable only Z velocity.
                type_mask = 0b0000110111011100
                vx = vy = 0.0
                vz = self.mission_vertical_velocity
                z = 0.0  # ignored by type_mask
            else:
                type_mask = 0b0000110111111000  # position only
                vx = vy = vz = 0.0
                z = target[2]
            self.master.mav.set_position_target_local_ned_send(
                int((now - self.xy_start_monotonic) * 1000.0) & 0xFFFFFFFF,
                self.master.target_system, self.master.target_component,
                mavutil.mavlink.MAV_FRAME_LOCAL_NED, type_mask,
                target[0], target[1], z,
                vx, vy, vz, 0.0, 0.0, 0.0, 0.0, 0.0)
            self.xy_last_send = now
        except Exception as e:  # noqa: BLE001
            rospy.logwarn_throttle(5.0, '发送 PX4 XY 位置目标失败: %s', e)

    # ---------- 串口 ----------
    def connect(self):
        rospy.loginfo('连接 %s @ %d ...', PORT, BAUD)
        self.master = mavutil.mavlink_connection(PORT, baud=BAUD, timeout=3,
                                                 autoreconnect=False)
        if not self.master.wait_heartbeat(timeout=10):
            raise IOError('10 秒内没收到心跳 —— 飞控没跑固件，或串口被别的程序占着')
        rospy.loginfo('心跳到达: sysid=%s compid=%s',
                      self.master.target_system, self.master.target_component)
        self.request_rates()

    def request_rates(self):
        """MAV_CMD_SET_MESSAGE_INTERVAL 把 HIGHRES_IMU 请求到 150Hz。

        只在飞控内存里生效，断电即恢复，不改固件、不落盘。
        实测这一条把 HIGHRES_IMU 从 133.3Hz 提到 152.0Hz，并且空洞(>50ms)
        从 8 个降到 0 个 —— 是必须发的。
        """
        try:
            self.master.mav.command_long_send(
                self.master.target_system, self.master.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                MSG_ID_HIGHRES_IMU, INTERVAL_US, 0, 0, 0, 0, 0)
            self.master.mav.command_long_send(
                self.master.target_system, self.master.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                mavutil.mavlink.MAVLINK_MSG_ID_EXTENDED_SYS_STATE,
                500000, 0, 0, 0, 0, 0)
            ack = self.master.recv_match(type='COMMAND_ACK', blocking=True, timeout=1.0)
            if ack is not None and getattr(ack, 'command', None) == mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL:
                result = getattr(ack, 'result', '?')
                if result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                    rospy.loginfo('PX4 已接受 HIGHRES_IMU @ %.0fHz (interval=%dus)',
                                  RATE_HZ, INTERVAL_US)
                else:
                    rospy.logwarn('PX4 拒绝 HIGHRES_IMU @ %.0fHz: COMMAND_ACK result=%s',
                                  RATE_HZ, result)
            else:
                rospy.logwarn('已发送 HIGHRES_IMU @ %.0fHz，但 1 秒内未收到对应 COMMAND_ACK',
                              RATE_HZ)
        except Exception as e:  # noqa: BLE001
            rospy.logwarn('SET_MESSAGE_INTERVAL 失败: %s', e)

    def reconnect(self, reason):
        rospy.logwarn('重连（%s）...', reason)
        try:
            if self.master is not None:
                self.master.close()
        except Exception:  # noqa: BLE001
            pass
        self.master = None
        time.sleep(1.0)
        try:
            self.connect()
            # 换了串口会话，时间基准要重新建立
            self.clock.reset(reason='serial_reconnect')
            self.vision_ref = None
            if self.uplink is not None:
                self.uplink.on_reconnect()   # 遥测流/参数请求在飞控侧也随会话没了
            if self.nsh is not None:
                self.nsh.on_reconnect()      # 旧 shell 会话/半条命令全部作废
            return True
        except Exception as e:  # noqa: BLE001
            rospy.logerr('重连失败: %s', e)
            return False

    # ---------- 主循环 ----------
    def spin(self):
        n_err = 0
        while not rospy.is_shutdown() and not self._stop.is_set():
            try:
                if self.master is None and not self.reconnect('初始连接'):
                    time.sleep(2.0)
                    continue

                types = ['HIGHRES_IMU', 'HEARTBEAT', 'EXTENDED_SYS_STATE', 'COMMAND_ACK']
                if self.uplink is not None:
                    # mode=0 时 extra_types() 返回空 —— 行为与加视觉之前完全一致
                    types = types + self.uplink.extra_types()
                if self.nsh is not None:
                    # 只多收 SERIAL_CONTROL；主循环仍是唯一的 reader
                    types = types + self.nsh.extra_types()

                msg = self.master.recv_match(type=types, blocking=True, timeout=1.0)
                if msg is None:
                    if self.uplink is not None:
                        # 超时也转一圈：让视觉模块能热切换模式、判参考过期
                        self.uplink.tick(self.master, self.vision_ref, time.time())
                    if self.nsh is not None:
                        self.nsh.tick(self.master)
                    self._tick_commands()
                    self._tick_xy_position_target()
                    continue

                if msg.get_type() == 'HIGHRES_IMU':
                    self.publish(msg)
                elif msg.get_type() == 'HEARTBEAT':
                    self._observe_heartbeat(msg)
                    if self.uplink is not None:
                        self.uplink.on_mavlink(msg)
                elif msg.get_type() == 'EXTENDED_SYS_STATE':
                    self._observe_landed(msg)
                elif msg.get_type() == 'COMMAND_ACK':
                    if self._active_command is not None and self._active_command['kind'] == 'arm':
                        if msg.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
                            self._active_command['ack'] = msg.result
                            if msg.result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
                                item = self._active_command
                                item['message'] = 'PX4 拒绝 ARM/DISARM (ACK=%s)' % msg.result
                                item['event'].set()
                                self._active_command = None
                    if self.uplink is not None:
                        self.uplink.on_mavlink(msg)
                elif msg.get_type() == 'SERIAL_CONTROL' and self.nsh is not None:
                    self.nsh.on_mavlink(msg)         # NSH 输出（只发 ROS，不阻塞）
                elif self.uplink is not None:
                    self.uplink.on_mavlink(msg)      # 遥测镜像（只存+发ROS，不阻塞）

                if self.nsh is not None:
                    self.nsh.tick(self.master)
                self._tick_commands()
                if self.uplink is not None:
                    self.uplink.tick(self.master, self.vision_ref, time.time())
                self._tick_xy_position_target()
                n_err = 0

            except Exception as e:  # noqa: BLE001
                n_err += 1
                rospy.logwarn('读取异常 (%d): %s', n_err, e)
                if n_err >= 15:
                    if self.reconnect('连续异常'):
                        n_err = 0
                    else:
                        time.sleep(0.5)
                else:
                    time.sleep(0.05)

        # 退出前释放 PX4 侧 shell 会话（只发 SERIAL_CONTROL，不碰 master 生命周期）
        if self.nsh is not None:
            try:
                self.nsh.close(self.master)
            except Exception as e:  # noqa: BLE001
                rospy.logwarn('NSH 桥关闭失败: %s', e)

        if self.master is not None:
            try:
                self.master.close()
            except Exception:  # noqa: BLE001
                pass

    def publish(self, msg):
        now = time.time()
        stamp, diag = self.clock.update(msg.time_usec * 1e-6, now)

        # 单调性检查：时间戳必须一行一行往上走
        if self.last_stamp is not None:
            if stamp <= self.last_stamp:
                rospy.logwarn_throttle(5.0, '时间戳未前进: %.9f <= %.9f',
                                       stamp, self.last_stamp)
                stamp = self.last_stamp + 1e-6
            elif stamp - self.last_stamp < 5e-4:
                self.n_short_dt += 1
        self.last_stamp = stamp

        m = Imu()
        m.header.stamp = rospy.Time.from_sec(stamp)
        m.header.frame_id = FRAME_ID
        m.header.seq = self.n_pub

        # PX4 body FRD -> ROS body FLU（与香橙派桥、与标定包一致）
        m.angular_velocity.x = msg.xgyro
        m.angular_velocity.y = -msg.ygyro
        m.angular_velocity.z = -msg.zgyro

        m.linear_acceleration.x = msg.xacc
        m.linear_acceleration.y = -msg.yacc
        m.linear_acceleration.z = -msg.zacc

        # HIGHRES_IMU 不含姿态
        m.orientation.x = 0.0
        m.orientation.y = 0.0
        m.orientation.z = 0.0
        m.orientation.w = 1.0
        m.orientation_covariance[0] = -1.0

        self.pub.publish(m)
        self.n_pub += 1

        # 留一份给周期报告：scale 是"飞控采样时钟相对于宿主时钟被拉伸了多少"。
        # 它直接乘进 IMU 的时间轴 —— 错了就是预积分 dt 系统性错，静默发散。
        self.last_scale_ppm = diag.get('scale_ppm', 0.0)
        self.last_offset = diag.get('clock_offset', 0.0)

        # 给视觉上行留的时钟参考对：这一条 IMU 的（飞控采样 µs，映射后宿主时刻）。
        # 视觉时间戳要做的是反向换算（宿主 epoch → 飞控时间基），这里是最新锚点。
        self.vision_ref = (msg.time_usec, stamp, self.last_scale_ppm,
                           self.last_offset, self.clock.n_clock_reset)

        if self.csv is not None:
            self.csv.write('%.9f,%.9f,%.9f,%.1f\n'
                           % (msg.time_usec * 1e-6, now, stamp, self.last_scale_ppm))

        if diag.get('clock_reset'):
            rospy.logwarn('时钟基准跳变，已重新锚定（累计 %d 次）',
                          self.clock.n_clock_reset)

        self.report()

    def report(self):
        now = time.time()
        if now - self.t_last_report < 20.0:
            return
        dt = now - self.t_last_report
        rate = self.n_pub / max(1e-9, now - self.t_start)
        rospy.loginfo('已发 %d 条，均速 %.1fHz；近 %.0fs %.1fHz；'
                      'dt<0.5ms %d 次；时钟跳变 %d 次；scale %+.1f ppm；offset %.6f',
                      self.n_pub, rate, dt, (self.n_pub - getattr(self, '_n_last', 0)) / dt,
                      self.n_short_dt, self.clock.n_clock_reset,
                      self.last_scale_ppm, getattr(self, 'last_offset', 0.0))
        self._n_last = self.n_pub
        self.t_last_report = now
        if self.nsh is not None:
            s = self.nsh.stats()
            rospy.loginfo('[nsh] cmds=%d tx=%d rx=%d rx_bytes=%d tx_err=%d '
                          'other_dev=%d queued=%d pending=%d session=%s',
                          s['cmds'], s['tx'], s['rx'], s['rx_bytes'], s['tx_errors'],
                          s['other_dev'], s['queued'], s['pending'], s['session_open'])


def main():
    rospy.init_node('px4_imu', anonymous=False)
    _load_ros_params()
    rospy.loginfo('IMU 时钟映射模式 = %s', CLOCK_MODE)
    node = Px4ImuNode()

    def _shutdown():
        node._stop.set()

    rospy.on_shutdown(_shutdown)
    try:
        node.spin()
    except KeyboardInterrupt:
        pass
    rospy.loginfo('退出：共发 %d 条，时钟跳变 %d 次', node.n_pub,
                  node.clock.n_clock_reset)
    try:
        print(node.clock.summary_text())
    except Exception:  # noqa: BLE001
        pass


if __name__ == '__main__':
    main()
