#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""PX4 NSH over the existing MAVLink connection.

这条桥不拥有串口，也不创建连接。它只做三件事：
  1. ROS 回调把操作员输入放进队列（不做任何串口 I/O）；
  2. 主循环每 tick() 一次，最多发一个 70 字节的 SERIAL_CONTROL 分片；
  3. 主循环把收到的 SERIAL_CONTROL（device=10）增量解码成 UTF-8 后发到
     /px4_nsh/output。

协议依据（PX4 v1.15/v1.17 src/modules/mavlink/mavlink_receiver.cpp）：
  · 只处理 device == SERIAL_CONTROL_DEV_SHELL(10)，且 flags 不带 REPLY 的消息；
  · count 必须 <= 70；
  · RESPOND 清掉时 PX4 调用 close_shell() —— 这就是 !close 的“释放会话”，
    不需要关掉 master，也不需要杀进程；
  · timeout / EXCLUSIVE / BLOCKING / MULTI 飞控端都忽略；分片按字节流顺序写入
    shell，所以长命令只要按 70 字节切片按序发即可。
"""
import codecs
import collections
import os
import threading

# 必须和 px4_imu_node.py 一样，在 import pymavlink 之前切 MAVLink 2：
# SERIAL_CONTROL 的 target_system/target_component 是扩展字段；而且整条连接
# 的帧格式必须一致，不能在这个模块里偷偷改成 v1。
os.environ.setdefault('MAVLINK20', '1')

import rospy  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from pymavlink import mavutil  # noqa: E402

CMD_TOPIC = '/px4_nsh/command'
OUT_TOPIC = '/px4_nsh/output'

DEV_SHELL = mavutil.mavlink.SERIAL_CONTROL_DEV_SHELL          # 10
FLAG_RESPOND = mavutil.mavlink.SERIAL_CONTROL_FLAG_RESPOND    # 2
FLAG_EXCLUSIVE = mavutil.mavlink.SERIAL_CONTROL_FLAG_EXCLUSIVE  # 4
FLAG_MULTI = mavutil.mavlink.SERIAL_CONTROL_FLAG_MULTI        # 16

CHUNK_SIZE = 70                     # MAVLink SERIAL_CONTROL.data 的硬上限
CTRL_C = b'\x03'
# 防御性上限：操作员不可能一次排几百条命令；ROS 回调不阻塞，队列必须有界。
MAX_QUEUED_COMMANDS = 64


class Px4NshBridge(object):
    """线程模型：ROS 回调线程只碰队列；队列/分片缓冲由 self._lock 保护。
    tick()/on_mavlink()/on_reconnect()/close() 由 IMU 主循环单线程调用。
    """

    def __init__(self, enable_ros=True, publisher=None):
        self._lock = threading.Lock()
        self._queue = collections.deque()   # ('data', bytes) | ('interrupt',) | ('close',)
        self._pending = bytearray()         # 当前命令尚未发完的字节
        self._decoder = self._new_decoder()

        self.session_open = False
        self.n_commands = 0
        self.n_tx_chunks = 0
        self.n_tx_errors = 0
        self.n_rx_chunks = 0
        self.n_rx_bytes = 0
        self.n_other_dev = 0
        self.n_dropped_commands = 0
        self._logged_other_dev = False

        if publisher is not None:
            self.pub = publisher
        elif enable_ros:
            self.pub = rospy.Publisher(OUT_TOPIC, String, queue_size=200)
        else:
            self.pub = None

        if enable_ros:
            rospy.Subscriber(CMD_TOPIC, String, self._on_command, queue_size=50)

    @staticmethod
    def _new_decoder():
        # 分片可能把一个多字节 UTF-8 字符切成两半：必须用增量解码器，
        # 不能对每个分片单独 decode()。
        return codecs.getincrementaldecoder('utf-8')('replace')

    # ------------------------------------------------------------ ROS 回调
    def _on_command(self, msg):
        """ROS 订阅回调：只入队。绝不能在这里碰 master/serial。"""
        self.on_command(getattr(msg, 'data', ''))

    def on_command(self, text):
        if text is None:
            return
        self.n_commands += 1
        verb = text.strip()
        if verb == '!interrupt':
            self._enqueue_control('interrupt')
            return
        if verb == '!close':
            self._enqueue_control('close')
            return

        data = text.encode('utf-8', 'replace')
        if not data.endswith(b'\n'):
            data += b'\n'
        with self._lock:
            if len(self._queue) >= MAX_QUEUED_COMMANDS:
                self._queue.popleft()
                self.n_dropped_commands += 1
            self._queue.append(('data', data))

    def _enqueue_control(self, kind):
        """控制命令优先：先丢掉尚未发出的旧命令，避免打断后还残留半条命令。"""
        with self._lock:
            self._queue.clear()
            self._pending.clear()
            self._queue.append((kind,))

    # ------------------------------------------------------------ 主循环发送
    def tick(self, master):
        """至多发一个 SERIAL_CONTROL 分片。绝不 sleep、绝不 recv。"""
        if master is None:
            return False

        with self._lock:
            action, chunk, flags = self._take_locked()
        if action is None:
            return False

        try:
            if action == 'data':
                master.mav.serial_control_send(
                    DEV_SHELL, flags, 0, 0, len(chunk), self._wire_data(chunk))
                self.session_open = True
                self.n_tx_chunks += 1
                return True

            if action == 'interrupt':
                master.mav.serial_control_send(
                    DEV_SHELL, FLAG_RESPOND | FLAG_EXCLUSIVE,
                    0, 0, len(CTRL_C), self._wire_data(CTRL_C))
                self.session_open = True
                self.n_tx_chunks += 1
                return True

            if action == 'close':
                # flags 不带 RESPOND：PX4 收到后 close_shell()，逻辑会话释放。
                # master 保持打开，IMU/视觉流量不受影响。
                master.mav.serial_control_send(
                    DEV_SHELL, FLAG_EXCLUSIVE, 0, 0, 0, self._wire_data(b''))
                self.session_open = False
                self.n_tx_chunks += 1
                self._flush_output()
                return True
        except Exception as e:  # noqa: BLE001
            # 串口异常交给节点现有的 reconnect 逻辑；这里必须吞掉，
            # 不能让 shell 的错误打断 150Hz 的 IMU 主循环。
            self.n_tx_errors += 1
            rospy.logwarn_throttle(5.0, '[nsh] SERIAL_CONTROL 发送失败: %s', e)
            return False

        return False

    @staticmethod
    def _wire_data(chunk):
        """pymavlink 的 pack() 会无条件索引 data[0..69]，短数组直接 IndexError。

        所以每条 SERIAL_CONTROL 都要补零到 70 字节；count 仍然只标有效长度，
        PX4 只把前 count 字节写进 shell（mavlink_receiver.cpp 的 count 判断）。
        """
        raw = list(chunk)
        if len(raw) < CHUNK_SIZE:
            raw.extend([0] * (CHUNK_SIZE - len(raw)))
        return raw

    def _take_locked(self):
        """在锁内取出本 tick 要发的东西，保证 interrupt/close 清队列时无竞态。"""
        if not self._pending and self._queue:
            item = self._queue.popleft()
            if item[0] == 'data':
                self._pending.extend(item[1])
            else:
                return item[0], None, None

        if not self._pending:
            return None, None, None

        chunk = bytes(self._pending[:CHUNK_SIZE])
        del self._pending[:CHUNK_SIZE]
        more = bool(self._pending) or any(item[0] == 'data' for item in self._queue)
        flags = FLAG_RESPOND | FLAG_EXCLUSIVE
        if more:
            flags |= FLAG_MULTI
        return 'data', chunk, flags

    # ------------------------------------------------------------ 主循环接收
    def extra_types(self):
        """给节点 recv_match 的额外类型；只多收这一种消息。"""
        return ['SERIAL_CONTROL']

    def on_mavlink(self, msg):
        """主循环把 SERIAL_CONTROL 交进来；只认 shell 设备。"""
        try:
            if msg is None or msg.get_type() != 'SERIAL_CONTROL':
                return False
            if int(getattr(msg, 'device', -1)) != DEV_SHELL:
                self.n_other_dev += 1
                if not self._logged_other_dev:
                    self._logged_other_dev = True
                    rospy.loginfo('[nsh] 收到非 shell 的 SERIAL_CONTROL: device=%s flags=%s count=%s',
                                  getattr(msg, 'device', '?'), getattr(msg, 'flags', '?'),
                                  getattr(msg, 'count', '?'))
                return False
            count = int(getattr(msg, 'count', 0) or 0)
            if count <= 0:
                return False
            raw = bytes(bytearray(int(b) & 0xFF for b in list(msg.data)[:count]))
            text = self._decoder.decode(raw)
            self.n_rx_chunks += 1
            self.n_rx_bytes += count
            if text:
                self._publish(text)
            return True
        except Exception as e:  # noqa: BLE001
            # 二进制输出/坏 UTF-8 都不许把主循环带崩。
            rospy.logwarn_throttle(5.0, '[nsh] shell 输出解码失败: %s', e)
            return False

    # ------------------------------------------------------------ 生命周期
    def stats(self):
        """给节点 20 秒周期报告用的一行诊断（无串口 I/O）。"""
        with self._lock:
            queued = len(self._queue)
            pending = len(self._pending)
        return dict(cmds=self.n_commands, tx=self.n_tx_chunks, rx=self.n_rx_chunks,
                    rx_bytes=self.n_rx_bytes, tx_errors=self.n_tx_errors,
                    other_dev=self.n_other_dev, queued=queued, pending=pending,
                    session_open=self.session_open)

    def on_reconnect(self):
        """串口换会话：旧队列、半条命令、半个字符全部作废。"""
        with self._lock:
            self._queue.clear()
            self._pending.clear()
            self.session_open = False
        self._decoder = self._new_decoder()

    def close(self, master):
        """节点退出：清本地状态；若 shell 会话开着，顺手让飞控释放它。

        只发 SERIAL_CONTROL，不 close(master) —— master 由节点自己关。
        """
        with self._lock:
            had_session = self.session_open
            self._queue.clear()
            self._pending.clear()
            self.session_open = False
        self._flush_output()
        if had_session and master is not None:
            try:
                master.mav.serial_control_send(
                    DEV_SHELL, FLAG_EXCLUSIVE, 0, 0, 0, self._wire_data(b''))
            except Exception as e:  # noqa: BLE001
                rospy.logwarn_throttle(5.0, '[nsh] 释放 shell 会话失败: %s', e)
        return had_session

    # ------------------------------------------------------------ 输出
    def _flush_output(self):
        """把增量解码器里剩余的完整字节吐出来（不完整的尾字节按替换符处理）。"""
        try:
            text = self._decoder.decode(b'', final=True)
        except Exception:  # noqa: BLE001
            text = ''
        self._decoder = self._new_decoder()
        if text:
            self._publish(text)

    def _publish(self, text):
        if self.pub is None or not text:
            return
        try:
            self.pub.publish(String(data=text))
        except Exception as e:  # noqa: BLE001
            rospy.logwarn_throttle(5.0, '[nsh] 输出发布失败: %s', e)
