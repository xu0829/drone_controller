#!/usr/bin/env python3
"""Track world-frame XY goals and hold the VINS height captured on receipt.

This node computes the PX4-local target and publishes it for the serial owner.
Only px4_imu_node.py writes MAVLink, and its setpoint stream is disabled by default.
"""
import math
import threading
import time
from types import SimpleNamespace

import rospy
from geometry_msgs.msg import (PointStamped, PoseStamped,
                               PoseWithCovarianceStamped, Vector3Stamped)
from nav_msgs.msg import Odometry
import tf
import px4_live as P
from navigation_safety import valid_vins_state


class XYPositionController:
    def __init__(self):
        self.lock = threading.Lock()
        self.current = None
        self.current_yaw = None
        self.current_orientation = None
        self.current_wall = 0.0
        self.px4_current = None
        self.px4_yaw = None
        self.px4_wall = 0.0
        self.goal = None
        self.goal_wall = 0.0
        self.z_hold = None
        self.px4_target = None
        self.map_anchor = None
        self.tf_broadcaster = tf.TransformBroadcaster()
        self.world_frame = rospy.get_param("~world_frame", "world")
        self.odom_topic = rospy.get_param(
            "~odom_topic", "/vins_estimator/odometry")
        self.goal_topic = rospy.get_param("~goal_topic", "/drone/xy_goal")
        self.max_odom_age = float(rospy.get_param("~max_odom_age", 0.5))
        self.max_abs_vins_position = float(
            rospy.get_param("~max_abs_vins_position", 50.0))
        self.max_vins_speed = float(rospy.get_param("~max_vins_speed", 10.0))

        self.error_pub = rospy.Publisher(
            "/drone/xy_error", Vector3Stamped, queue_size=10)
        self.target_pub = rospy.Publisher(
            "/drone/xy_hold_target", PointStamped, queue_size=10)
        self.world_goal_pub = rospy.Publisher(
            "/drone/xy_goal_world", PointStamped, queue_size=10)
        self.px4_target_pub = rospy.Publisher(
            "/px4/xy_position_target", PointStamped,
            queue_size=1)
        self.goal_px4_pub = rospy.Publisher(
            "/drone/xy_goal_px4", PointStamped, queue_size=1)
        rospy.Subscriber(self.odom_topic, Odometry, self._on_odom,
                         queue_size=20)
        rospy.Subscriber("/initialpose", PoseWithCovarianceStamped,
                         self._on_initialpose, queue_size=10)
        rospy.Subscriber("/px4/local_position_ned", PoseStamped,
                         self._on_px4_position, queue_size=20)
        rospy.Subscriber(self.goal_topic, PointStamped, self._on_goal,
                         queue_size=10)
        self.timer = rospy.Timer(rospy.Duration(0.05), self._publish_state)
        rospy.loginfo("XY goal controller ready: odom=%s goal=%s world=%s; "
                      "PX4 output requires /px4_imu/enable_xy_setpoint_stream=true",
                      self.odom_topic, self.goal_topic, self.world_frame)

    def _on_odom(self, message):
        p = message.pose.pose.position
        q = message.pose.pose.orientation
        q_norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
        if not math.isfinite(q_norm) or not 0.5 <= q_norm <= 1.5:
            rospy.logwarn_throttle(5.0, "忽略无效姿态四元数的 VINS odometry")
            return
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        values = (float(p.x), float(p.y), float(p.z), yaw)
        if not all(math.isfinite(v) for v in values):
            rospy.logwarn_throttle(5.0, "忽略非有限的 VINS odometry")
            return
        twist = message.twist.twist.linear
        if not valid_vins_state(
                values[:3], (twist.x, twist.y, twist.z),
                self.max_abs_vins_position, self.max_vins_speed):
            rospy.logwarn_throttle(5.0, "忽略超出范围或速度不合理的 VINS odometry")
            return
        if message.header.frame_id and message.header.frame_id != self.world_frame:
            rospy.logwarn_throttle(
                5.0, "里程计 frame_id=%s，期望 %s；不更新控制状态",
                message.header.frame_id, self.world_frame)
            return
        stamp_age = rospy.Time.now().to_sec() - message.header.stamp.to_sec()
        if message.header.stamp.is_zero() or stamp_age < -0.2 or stamp_age > self.max_odom_age:
            rospy.logwarn_throttle(5.0, "忽略时间戳过期的 VINS odometry")
            return
        with self.lock:
            self.current = values[:3]
            self.current_yaw = values[3]
            self.current_orientation = (q.x, q.y, q.z, q.w)
            self.current_wall = time.time()

    def _on_px4_position(self, message):
        p = message.pose.position
        q = message.pose.orientation
        q_norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
        if not math.isfinite(q_norm) or not 0.5 <= q_norm <= 1.5:
            return
        values = (float(p.x), float(p.y), float(p.z),
                  float(q.x), float(q.y), float(q.z), float(q.w))
        if not all(math.isfinite(v) for v in values):
            return
        if message.header.frame_id and message.header.frame_id != "px4_ned":
            rospy.logwarn_throttle(5.0, "忽略 PX4 位姿 frame_id=%s",
                                   message.header.frame_id)
            return
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        with self.lock:
            self.px4_current = values[:3]
            self.px4_yaw = yaw
            self.px4_wall = time.time()

    @staticmethod
    def _yaw(quaternion):
        q = quaternion
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def _on_initialpose(self, message):
        if message.header.frame_id != "map":
            rospy.logwarn("拒绝初始点：frame_id 必须为 map")
            return
        pose = message.pose.pose
        mx, my = float(pose.position.x), float(pose.position.y)
        if not math.isfinite(mx) or not math.isfinite(my):
            rospy.logwarn("拒绝初始点：map x/y 必须是有限数值")
            return
        map_yaw = self._yaw(pose.orientation)
        with self.lock:
            if (self.current is None or self.current_yaw is None or
                    time.time() - self.current_wall > self.max_odom_age):
                rospy.logwarn("拒绝初始点：没有新鲜的 VINS odometry")
                return
            # Initial pose orientation describes the vehicle heading in map.
            # Pair it with the current VINS heading to obtain map->world yaw.
            theta = self.current_yaw - map_yaw
            theta = math.atan2(math.sin(theta), math.cos(theta))
            self.map_anchor = (mx, my, self.current[0], self.current[1], theta)
        rospy.loginfo("地图锚点已设置：M0=(%.3f, %.3f), W0=(%.3f, %.3f), "
                      "map->world yaw=%.1f deg",
                      mx, my, self.current[0], self.current[1],
                      math.degrees(theta))

    def _on_goal(self, message):
        frame = message.header.frame_id
        p = message.point
        if not math.isfinite(p.x) or not math.isfinite(p.y):
            rospy.logwarn("拒绝目标：x/y 必须是有限数值")
            return
        with self.lock:
            if self.current is None or time.time() - self.current_wall > self.max_odom_age:
                rospy.logwarn("拒绝目标：没有新鲜的 VINS odometry")
                return
            if (self.px4_current is None or self.px4_yaw is None or
                    time.time() - self.px4_wall > self.max_odom_age):
                rospy.logwarn("拒绝目标：没有新鲜的 PX4 local_position_ned")
                return
            if frame == self.world_frame:
                world_x, world_y = float(p.x), float(p.y)
            elif frame == "map":
                if self.map_anchor is None:
                    rospy.logwarn("拒绝地图目标：先在 Foxglove 发布 /initialpose")
                    return
                mx, my, wx0, wy0, theta = self.map_anchor
                dx, dy = float(p.x) - mx, float(p.y) - my
                c, s = math.cos(theta), math.sin(theta)
                world_x = wx0 + c * dx - s * dy
                world_y = wy0 + s * dx + c * dy
            else:
                rospy.logwarn("拒绝目标：frame_id=%r，必须是 map 或 %r",
                              frame, self.world_frame)
                return
            self.goal = (world_x, world_y)
            self.goal_wall = time.time()
            self.z_hold = self.current[2]
            world_position = SimpleNamespace(
                x=self.current[0], y=self.current[1], z=self.current[2])
            world_orientation = SimpleNamespace(
                x=self.current_orientation[0], y=self.current_orientation[1],
                z=self.current_orientation[2], w=self.current_orientation[3])
            current_ned, current_rpy = P.vins_to_visual(
                world_position, world_orientation)
            target_ned = (world_y, world_x, -self.z_hold)
            delta_yaw = self.px4_yaw - current_rpy[2]
            delta_yaw = math.atan2(math.sin(delta_yaw), math.cos(delta_yaw))
            dn, de = P.rz_xy(target_ned[0] - current_ned[0],
                             target_ned[1] - current_ned[1], delta_yaw)
            self.px4_target = (self.px4_current[0] + dn,
                               self.px4_current[1] + de,
                               self.px4_current[2])
            captured_z = self.z_hold
            target_px4 = self.px4_target
        rospy.loginfo("目标更新：W_goal=(%.3f, %.3f)，固定 z_hold=%.3f m "
                      "(source frame=%s)，PX4 NED target=(%.3f, %.3f, %.3f)",
                      world_x, world_y, captured_z, frame,
                      target_px4[0], target_px4[1], target_px4[2])

    def _publish_state(self, _event):
        with self.lock:
            current = self.current
            goal = self.goal
            goal_wall = self.goal_wall
            z_hold = self.z_hold
            px4_target = self.px4_target
            anchor = self.map_anchor
            now_wall = time.time()
            if (current is None or now_wall - self.current_wall > self.max_odom_age or
                    self.px4_current is None or
                    now_wall - self.px4_wall > self.max_odom_age):
                return
            have_goal = (goal is not None and z_hold is not None and
                         px4_target is not None and now_wall - goal_wall <= 1.0)

        now = rospy.Time.now()
        if anchor is not None:
            mx, my, wx0, wy0, theta = anchor
            c, s = math.cos(theta), math.sin(theta)
            tx = wx0 - c * mx + s * my
            ty = wy0 - s * mx - c * my
            self.tf_broadcaster.sendTransform(
                (tx, ty, 0.0), (0.0, 0.0, math.sin(theta / 2.0),
                                math.cos(theta / 2.0)),
                now, "map", self.world_frame)

        if not have_goal:
            return
        error = Vector3Stamped()
        error.header.stamp = now
        error.header.frame_id = self.world_frame
        error.vector.x = goal[0] - current[0]
        error.vector.y = goal[1] - current[1]
        error.vector.z = 0.0
        self.error_pub.publish(error)

        target = PointStamped()
        target.header.stamp = now
        target.header.frame_id = self.world_frame
        target.point.x = goal[0]
        target.point.y = goal[1]
        target.point.z = z_hold
        self.target_pub.publish(target)
        self.world_goal_pub.publish(target)

        px4_message = PointStamped()
        px4_message.header.stamp = now
        px4_message.header.frame_id = "px4_ned"
        px4_message.point.x = px4_target[0]
        px4_message.point.y = px4_target[1]
        px4_message.point.z = px4_target[2]
        self.px4_target_pub.publish(px4_message)
        self.goal_px4_pub.publish(px4_message)


def main():
    rospy.init_node("xy_position_controller")
    XYPositionController()
    rospy.spin()


if __name__ == "__main__":
    main()
