#!/usr/bin/env python3
"""遥控器选择 OFFBOARD 后，由操作者显式启动的自动起降任务。"""
import queue
import threading
import time

import rospy
from geometry_msgs.msg import PointStamped, PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger, TriggerResponse

from offboard_mission_core import OffboardMission
from navigation_safety import valid_vins_state


class OffboardMissionNode:
    def __init__(self):
        self.mission = OffboardMission(
            climb_m=rospy.get_param('~climb_m', 1.0),
            position_timeout=rospy.get_param('~position_timeout', 0.5),
            goal_timeout=rospy.get_param('~goal_timeout', 0.5),
            tolerance=rospy.get_param('~position_tolerance', 0.18),
            prestream_s=rospy.get_param('~prestream_s', 1.0),
            stable_s=rospy.get_param('~stable_s', 0.5),
            max_goal_distance=rospy.get_param('~max_goal_distance', 5.0),
            vertical_speed_max=rospy.get_param('~vertical_speed_max', 0.1),
            vertical_decel_distance=rospy.get_param('~vertical_decel_distance', 0.3),
            # 降落最后 0.3 m 的持续缓降速度，单位 m/s。
            final_descent_speed=rospy.get_param('~final_descent_speed', 0.03),
            velocity_timeout=rospy.get_param('~velocity_timeout', 0.5),
            recovery_s=rospy.get_param('~recovery_s', 4.0))
        self.position_wall = 0.0
        self.odom_wall = 0.0
        self.command_queue = queue.Queue()
        self.command_results = queue.Queue()
        self.max_abs_vins_position = float(
            rospy.get_param('~max_abs_vins_position', 50.0))
        self.max_vins_speed = float(rospy.get_param('~max_vins_speed', 10.0))
        self.armed = None
        self.landed = None
        self.mode = 'OTHER'
        self.target_pub = rospy.Publisher(
            '/px4/xy_position_target/mission', PointStamped, queue_size=1)
        self.vertical_velocity_pub = rospy.Publisher(
            '/px4/mission_vertical_velocity', TwistStamped, queue_size=1)
        self.active_pub = rospy.Publisher('/offboard_mission/active', Bool,
                                          queue_size=1, latch=True)
        self.state_pub = rospy.Publisher('/offboard_mission/state', String,
                                         queue_size=1, latch=True)
        self.status_pub = rospy.Publisher('/offboard_mission/status', String,
                                          queue_size=1, latch=True)
        rospy.Subscriber('/px4/local_position_ned', PoseStamped,
                         self._on_position, queue_size=10)
        rospy.Subscriber('/px4/local_velocity_ned', TwistStamped,
                         self._on_velocity, queue_size=10)
        rospy.Subscriber('/vins_estimator/odometry', Odometry,
                         self._on_odom, queue_size=10)
        rospy.Subscriber('/drone/xy_goal_px4', PointStamped,
                         self._on_goal, queue_size=5)
        rospy.Subscriber('/px4/mode', String, self._on_mode, queue_size=5)
        rospy.Subscriber('/px4/armed', Bool, self._on_armed, queue_size=5)
        rospy.Subscriber('/px4/landed', Bool, self._on_landed, queue_size=5)
        self.arm = rospy.ServiceProxy('/px4/arm', SetBool)
        self.posctl = rospy.ServiceProxy('/px4/request_posctl', Trigger)
        self.command_worker = threading.Thread(target=self._command_loop,
                                               daemon=True)
        self.command_worker.start()
        rospy.Service('/offboard_mission/start', Trigger, self._on_start)
        self.timer = rospy.Timer(rospy.Duration(0.05), self._tick)

    def _on_position(self, message):
        p = message.pose.position
        now = time.monotonic()
        if message.header.frame_id and message.header.frame_id != 'px4_ned':
            return
        stamp_age = rospy.Time.now().to_sec() - message.header.stamp.to_sec()
        if message.header.stamp.is_zero() or stamp_age < -0.2 or stamp_age > 0.5:
            return
        self.position_wall = now
        self.mission.update_position((p.x, p.y, p.z), now,
                                     localization_fresh=(now - self.odom_wall <= 0.5))

    def _on_velocity(self, message):
        if message.header.frame_id != 'px4_ned':
            return
        stamp_age = rospy.Time.now().to_sec() - message.header.stamp.to_sec()
        if message.header.stamp.is_zero() or stamp_age < -0.2 or stamp_age > 0.5:
            return
        self.mission.update_velocity(message.twist.linear.z, time.monotonic())

    def _on_odom(self, message):
        p = message.pose.pose.position
        v = message.twist.twist.linear
        if not valid_vins_state((p.x, p.y, p.z), (v.x, v.y, v.z),
                                self.max_abs_vins_position, self.max_vins_speed):
            rospy.logwarn_throttle(5.0, 'VINS 位置或速度异常，禁止任务启动')
            return
        if message.header.frame_id and message.header.frame_id != 'world':
            rospy.logwarn_throttle(5.0, 'VINS frame_id 异常，禁止任务启动')
            return
        stamp_age = rospy.Time.now().to_sec() - message.header.stamp.to_sec()
        if message.header.stamp.is_zero() or stamp_age < -0.2 or stamp_age > 0.5:
            rospy.logwarn_throttle(5.0, 'VINS 时间戳过期，禁止任务启动')
            return
        self.odom_wall = time.monotonic()

    def _on_goal(self, message):
        if message.header.frame_id != 'px4_ned' or self.mission.state != 'HOLD':
            return
        accepted = self.mission.update_goal((message.point.x, message.point.y),
                                            time.monotonic())
        if not accepted:
            rospy.logwarn_throttle(2.0, '忽略目标：坐标无效或超过最大水平距离 %.1f m',
                                   self.mission.max_goal_distance)

    def _on_mode(self, message):
        previous = self.mode
        self.mode = message.data
        self.mission.mode = self.mode
        if (self.mission.state == 'READY' and previous == 'OFFBOARD' and
                self.mode != 'OFFBOARD'):
            self.mission._set_state('CANCELLED', time.monotonic())
            self.mission.cancelled = True

    def _on_armed(self, message):
        self.armed = bool(message.data)
        self.mission.armed = self.armed

    def _on_landed(self, message):
        self.landed = bool(message.data)
        self.mission.update_landed(self.landed, time.monotonic())

    def _command_loop(self):
        while not rospy.is_shutdown():
            action = self.command_queue.get()
            try:
                if action == 'arm':
                    response = self.arm(True)
                    self.command_results.put(('arm', response.success,
                                              response.message))
                elif action == 'disarm':
                    response = self.arm(False)
                    self.command_results.put(('disarm', response.success,
                                              response.message))
                elif action == 'request_posctl':
                    response = self.posctl()
                    self.command_results.put(('request_posctl', response.success,
                                              response.message))
            except rospy.ServiceException as exc:
                self.command_results.put((action, False, str(exc)))

    def _dispatch_results(self):
        while True:
            try:
                action, success, message = self.command_results.get_nowait()
            except queue.Empty:
                return
            if action in ('arm', 'disarm'):
                self.mission.command_result(success, time.monotonic())
            if action == 'request_posctl':
                rospy.logwarn('定位失效，停止目标流并请求 POSCTL：%s', message)
            elif not success:
                rospy.logerr('PX4 命令服务失败：%s', message)
            self._publish_state(message)

    def _on_start(self, _request):
        ok, message = self.mission.start(time.monotonic())
        self._publish_state(message)
        return TriggerResponse(success=ok, message=message)

    def _publish_state(self, detail=''):
        state = self.mission.state
        self.state_pub.publish(String(data=state))
        active = state not in ('IDLE', 'COMPLETE', 'CANCELLED', 'FAULT')
        self.active_pub.publish(Bool(data=active))
        status = '%s%s' % (state, (': ' + detail) if detail else '')
        self.status_pub.publish(String(data=status))

    def _tick(self, _event):
        now = time.monotonic()
        self._dispatch_results()
        # Refresh estimator validity even when no new PX4 position was received.
        if self.mission.position is not None:
            self.mission.localization_time = self.odom_wall
        target, actions = self.mission.tick(now)
        detail = ('等待新鲜且合理的 PX4 位置/速度及 VINS 位置'
                  if self.mission.state == 'IDLE' else '')
        self._publish_state(detail)
        if target is not None:
            msg = PointStamped()
            msg.header.stamp = rospy.Time.now()
            msg.header.frame_id = 'px4_ned'
            msg.point.x, msg.point.y, msg.point.z = target
            self.target_pub.publish(msg)
        if (self.mission.state in ('TAKEOFF', 'DESCEND') and
                self.mission.vertical_speed_target is not None):
            velocity = TwistStamped()
            velocity.header.stamp = rospy.Time.now()
            velocity.header.frame_id = 'px4_ned'
            velocity.twist.linear.z = self.mission.vertical_speed_target
            self.vertical_velocity_pub.publish(velocity)
        for action in actions:
            self.command_queue.put(action)


def main():
    rospy.init_node('offboard_mission')
    OffboardMissionNode()
    rospy.spin()


if __name__ == '__main__':
    main()
