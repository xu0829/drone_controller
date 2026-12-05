"""ROS-independent guarded state machine for the automatic OFFBOARD mission."""
import math

ACTIVE = {'PRESTREAM_HOLD', 'READY', 'ARM_REQUEST', 'TAKEOFF', 'HOLD',
          'GOTO_GOAL', 'DESCEND', 'DISARM'}


class OffboardMission:
    def __init__(self, climb_m=1.0, position_timeout=0.5, goal_timeout=0.5,
                 tolerance=0.18, prestream_s=1.0, stable_s=0.5,
                 landed_timeout=1.5,
                 max_goal_distance=5.0, vertical_speed_max=0.1,
                 vertical_decel_distance=0.3, velocity_timeout=0.5,
                 recovery_s=4.0, final_descent_speed=0.03):
        self.climb_m = float(climb_m)
        self.position_timeout = float(position_timeout)
        self.goal_timeout = float(goal_timeout)
        self.tolerance = float(tolerance)
        self.prestream_s = float(prestream_s)
        self.stable_s = float(stable_s)
        self.landed_timeout = float(landed_timeout)
        self.max_goal_distance = float(max_goal_distance)
        self.vertical_speed_max = float(vertical_speed_max)
        self.vertical_decel_distance = float(vertical_decel_distance)
        # 降落末段专用速度；NED 的正 Z 表示向下。
        self.final_descent_speed = float(final_descent_speed)
        self.velocity_timeout = float(velocity_timeout)
        self.recovery_s = float(recovery_s)
        if (not math.isfinite(self.vertical_speed_max) or self.vertical_speed_max <= 0.0 or
                not math.isfinite(self.vertical_decel_distance) or self.vertical_decel_distance <= 0.0 or
                not math.isfinite(self.final_descent_speed) or
                self.final_descent_speed <= 0.0 or
                self.final_descent_speed > self.vertical_speed_max or
                not math.isfinite(self.velocity_timeout) or self.velocity_timeout <= 0.0 or
                not math.isfinite(self.recovery_s) or self.recovery_s <= 0.0):
            raise ValueError('垂直速度、末段下降速度、减速距离和超时必须为正有限值，末段速度不得超过最大速度')
        self.state = 'IDLE'
        self.state_since = 0.0
        self.position = None
        self.position_time = 0.0
        self.localization_time = 0.0
        self.vertical_velocity = None
        self.velocity_time = 0.0
        self.vertical_speed_target = None
        self.goal = None
        self.goal_time = 0.0
        self.accepted_goal = None
        self.mode = 'OTHER'
        self.armed = None
        self.landed = None
        self.landed_time = 0.0
        self.origin = None
        self.takeoff = None
        self.landing = None
        self.cancelled = False
        self.posctl_requested = False
        self.command_pending = False
        self._stable_since = {}

    def update_position(self, xyz, now, localization_fresh=True):
        xyz = tuple(float(v) for v in xyz)
        if len(xyz) != 3 or not all(math.isfinite(v) for v in xyz):
            return
        self.position, self.position_time = xyz, float(now)
        if localization_fresh:
            self.localization_time = float(now)

    def update_velocity(self, vz, now):
        vz = float(vz)
        if not math.isfinite(vz):
            return
        self.vertical_velocity, self.velocity_time = vz, float(now)

    def update_goal(self, xy, now):
        if self.state != 'HOLD':
            return False
        xy = tuple(float(v) for v in xy)
        if len(xy) == 2 and all(math.isfinite(v) for v in xy):
            if (self.origin is not None and
                    math.hypot(xy[0] - self.origin[0],
                               xy[1] - self.origin[1]) > self.max_goal_distance):
                return False
            self.goal, self.goal_time = xy, float(now)
            return True
        return False

    def update_landed(self, landed, now):
        self.landed = bool(landed)
        self.landed_time = float(now)

    def start(self, now):
        if (self.state != 'READY' or self.mode != 'OFFBOARD' or self.armed is not False
                or self.landed is not True or not self._landed_fresh(now)
                or not self._position_fresh(now)
                or not self._localization_fresh(now)
                or not self._velocity_fresh(now)):
            return False, '需 READY、OFFBOARD、未解锁、已落地且定位新鲜'
        self.origin = self.position
        self.goal = None
        self.accepted_goal = None
        self.takeoff = (self.position[0], self.position[1],
                        self.position[2] - self.climb_m)
        self._set_state('ARM_REQUEST', now)
        self.command_pending = False
        return True, '任务已接受，等待 PX4 解锁确认'

    def command_result(self, success, now):
        if self.state not in ('ARM_REQUEST', 'DISARM'):
            return
        self.command_pending = False
        if not success:
            self._set_state('FAULT', now)
            self.cancelled = True
            return
        if self.state == 'ARM_REQUEST':
            self.armed = True
            self._set_state('TAKEOFF', now)
        elif self.state == 'DISARM':
            self.armed = False
            self._set_state('COMPLETE', now)

    def tick(self, now):
        now = float(now)
        actions = []
        target = None
        self.vertical_speed_target = None
        if self.state in ('CANCELLED', 'FAULT', 'COMPLETE'):
            if (now - self.state_since >= self.recovery_s and
                    self.mode == 'OFFBOARD' and self.armed is False and
                    self.landed is True and self._landed_fresh(now) and
                    self._position_fresh(now) and
                    self._localization_fresh(now) and
                    self._velocity_fresh(now)):
                self.cancelled = False
                self.posctl_requested = False
                self.origin = self.takeoff = self.landing = None
                self.goal = self.accepted_goal = None
                self._stable_since.clear()
                self._set_state('IDLE', now)
        if self.state == 'IDLE' and self._position_fresh(now) and self._localization_fresh(now):
            self._set_state('PRESTREAM_HOLD', now)
        if self.state == 'PRESTREAM_HOLD':
            if not self._position_fresh(now) or not self._localization_fresh(now):
                if self.mode == 'OFFBOARD':
                    self._failsafe(now, actions)
                else:
                    self.state_since = now
                return None, actions
            target = self.position
            if now - self.state_since >= self.prestream_s:
                self._set_state('READY', now)
        elif self.state == 'READY':
            if not self._position_fresh(now) or not self._localization_fresh(now):
                if self.mode == 'OFFBOARD':
                    self._failsafe(now, actions)
                else:
                    self._set_state('IDLE', now)
                return None, actions
            if self._position_fresh(now) and self._localization_fresh(now):
                target = self.position
        elif self.state in ACTIVE:
            if self.state not in ('PRESTREAM_HOLD', 'READY'):
                if self.mode != 'OFFBOARD':
                    self._set_state('CANCELLED', now)
                    self.cancelled = True
                    return None, actions
                if not self._position_fresh(now) or not self._localization_fresh(now):
                    self._failsafe(now, actions)
                    return None, actions
                if (self.state in ('TAKEOFF', 'DESCEND') and
                        not self._velocity_fresh(now)):
                    self._failsafe(now, actions)
                    return None, actions
                if self.armed is False and self.state not in ('ARM_REQUEST', 'DISARM'):
                    self._set_state('CANCELLED', now)
                    self.cancelled = True
                    return None, actions
            if self.state == 'ARM_REQUEST':
                target = self.position
                if not self.command_pending:
                    actions.append('arm')
                    self.command_pending = True
            elif self.state == 'TAKEOFF':
                target = self.takeoff
                self.vertical_speed_target = self._vertical_speed_for(target[2])
                if self._stable('takeoff', self._near(self.position, self.takeoff), now):
                    self._set_state('HOLD', now)
            elif self.state == 'HOLD':
                target = self.takeoff
                if self.goal is not None and now - self.goal_time <= self.goal_timeout:
                    self.accepted_goal = tuple(self.goal)
                    self._set_state('GOTO_GOAL', now)
            elif self.state == 'GOTO_GOAL':
                if self.accepted_goal is None:
                    self._set_state('FAULT', now)
                    self.cancelled = True
                    if not self.posctl_requested:
                        actions.append('request_posctl')
                        self.posctl_requested = True
                    return None, actions
                target = (self.accepted_goal[0], self.accepted_goal[1], self.takeoff[2])
                arrived = math.hypot(self.position[0] - target[0],
                                     self.position[1] - target[1]) <= self.tolerance
                if self._stable('goal', arrived, now):
                    self.landing = (self.accepted_goal[0], self.accepted_goal[1], self.origin[2])
                    self._set_state('DESCEND', now)
            elif self.state == 'DESCEND':
                target = self.landing
                # PX4 已确认落地时立即停止下压；其余情况继续缓降，不让里程计高度把速度减到零。
                landed_reported = self.landed is True and self._landed_fresh(now)
                self.vertical_speed_target = (0.0 if landed_reported else
                                              self._descent_speed_for(target[2]))
                landed = (self.landed is True and self._landed_fresh(now) and
                          self._near(self.position, self.landing))
                if self._stable('landing', landed, now):
                    self._set_state('DISARM', now)
            elif self.state == 'DISARM':
                target = self.landing
                if not self.command_pending:
                    actions.append('disarm')
                    self.command_pending = True
        return target, actions

    def _set_state(self, state, now):
        if self.state != state:
            self.state, self.state_since = state, float(now)
            self.command_pending = False

    def _failsafe(self, now, actions):
        self._set_state('FAULT', now)
        self.cancelled = True
        if self.mode == 'OFFBOARD' and not self.posctl_requested:
            actions.append('request_posctl')
            self.posctl_requested = True

    def _position_fresh(self, now):
        return self.position is not None and now - self.position_time <= self.position_timeout

    def _localization_fresh(self, now):
        return now - self.localization_time <= self.position_timeout

    def _landed_fresh(self, now):
        return now - self.landed_time <= self.landed_timeout

    def _velocity_fresh(self, now):
        return (self.vertical_velocity is not None and
                now - self.velocity_time <= self.velocity_timeout)

    def _vertical_speed_for(self, target_z):
        remaining = float(target_z) - self.position[2]
        magnitude = min(self.vertical_speed_max,
                        abs(remaining) / self.vertical_decel_distance * self.vertical_speed_max)
        return math.copysign(magnitude, remaining) if magnitude > 0.0 else 0.0

    def _descent_speed_for(self, target_z):
        # 参考高度只用于切换速度；越过参考高度后仍保持向下的末段速度。
        remaining = float(target_z) - self.position[2]
        return (self.vertical_speed_max if remaining > self.vertical_decel_distance
                else self.final_descent_speed)

    def _near(self, a, b):
        return a is not None and math.sqrt(sum((x-y)**2 for x, y in zip(a, b))) <= self.tolerance

    def _stable(self, key, condition, now):
        if not condition:
            self._stable_since.pop(key, None)
            return False
        start = self._stable_since.setdefault(key, float(now))
        return now - start >= self.stable_s
