#!/usr/bin/env python3
"""ROS 2 /drive_pwm (Int32MultiArray, 6 signed values -255..255) <-> motor node CAN frames.

  source /opt/ros/jazzy/setup.bash && ./joy_can.py

Send    0x200 + ID  [pwm 0..255, dir]   sign -> dir (positive = 1, negative = 0)
        Every board's command is re-sent at 10 Hz (KEEPALIVE), not only on change, so a board
        that rebooted or went through bus-off recovery gets its command back within 100 ms.
        Pair with CMD_TIMEOUT_MS = 500 in the ESP firmware.
Receive 0x300 + ID  [ticks int32 LE, current12|state4 u16 LE, tec, rec]
        -> /drive_status (Int32MultiArray): per board in BOARD_IDS order,
           [ticks, current_10mA (I_avg), can_state, tec, rec]  (5 values x 6 boards)
           can_state 0 = no status from that board for STALE s (offline).
No /drive_pwm for 0.5 s -> every motor PWM 0.

The node never crashes on CAN errors: send/recv errors are logged, and the socket is
reopened if the interface goes down. Set the Pi's controller to auto-restart from bus-off:
  sudo ip link set can1 down
  sudo ip link set can1 type can bitrate 500000 restart-ms 100
  sudo ip link set can1 txqueuelen 100 up
"""
import errno, socket, struct, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Int32MultiArray

IFACE = "can1"
TOPIC = "/drive_pwm"
STATUS_TOPIC = "/drive_status"
BOARD_IDS = [1, 2, 3, 4, 5, 6]   # DIP ID of the board for each of the 6 values
TIMEOUT = 0.5                    # seconds without /drive_pwm before stopping
KEEPALIVE = 0.1                  # resend every command this often
STALE = 0.5                      # no status from a board for this long -> offline
REOPEN_PERIOD = 1.0              # retry opening the socket this often
CMD_BASE, STATUS_BASE = 0x200, 0x300
FRAME = "=IB3x8s"                # struct can_frame
STATUS_FIELDS = 5

# linux/can/error.h
CAN_ERR_FLAG = 0x20000000
CAN_ERR_CTRL = 0x00000004
CAN_ERR_BUSOFF = 0x00000040
CAN_ERR_RESTARTED = 0x00000100
CAN_RAW_ERR_FILTER = getattr(socket, "CAN_RAW_ERR_FILTER", 2)
IFACE_GONE = {errno.ENETDOWN, errno.ENODEV, errno.ENXIO, errno.EBADF}


class JoyCan(Node):
    def __init__(self):
        super().__init__("joy_can")
        self.sock = None
        self.next_open = 0.0
        self.open_socket()

        self.cmd = {b: (0, 1) for b in BOARD_IDS}    # wanted (pwm, dir) per board
        self.active = False
        self.last = time.monotonic()
        self.status = {b: [0] * STATUS_FIELDS for b in BOARD_IDS}
        self.seen = {b: 0.0 for b in BOARD_IDS}
        self.online = {b: False for b in BOARD_IDS}
        self.status_dirty = False

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Int32MultiArray, TOPIC, self.on_pwm, qos)
        self.pub = self.create_publisher(Int32MultiArray, STATUS_TOPIC, 10)
        self.create_timer(KEEPALIVE, self.tick)
        self.create_timer(0.005, self.poll_rx)
        self.create_timer(0.02, self.publish_status)
        self.get_logger().info(f"{TOPIC} -> {IFACE} 0x{CMD_BASE:03X}+ID, "
                               f"0x{STATUS_BASE:03X}+ID -> {STATUS_TOPIC}, boards {BOARD_IDS}")

    # ---- socket ----
    def open_socket(self):
        self.close_socket()
        try:
            s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
            s.bind((IFACE,))
            # data frames: only standard 0x300..0x31F (status)
            mask = socket.CAN_EFF_FLAG | socket.CAN_RTR_FLAG | 0x7E0
            s.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                         struct.pack("=II", STATUS_BASE, mask))
            # error frames: controller problems, bus-off, restarted
            s.setsockopt(socket.SOL_CAN_RAW, CAN_RAW_ERR_FILTER,
                         struct.pack("=I", CAN_ERR_CTRL | CAN_ERR_BUSOFF | CAN_ERR_RESTARTED))
            s.setblocking(False)
            self.sock = s
            self.get_logger().info(f"{IFACE} open")
        except OSError as e:
            self.get_logger().warn(f"cannot open {IFACE}: {e}", throttle_duration_sec=5.0)
            self.next_open = time.monotonic() + REOPEN_PERIOD

    def close_socket(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
        self.sock = None
        self.next_open = time.monotonic() + REOPEN_PERIOD

    def send(self, can_id, data):
        if self.sock is None:
            return False
        frame = struct.pack(FRAME, can_id, len(data), bytes(data))
        try:
            self.sock.send(frame)
            return True
        except OSError as e:
            if e.errno == errno.ENOBUFS:     # TX queue full: nobody ACKing, or Pi bus-off
                self.get_logger().warn("CAN TX queue full (no board ACKing / bus-off?), dropping",
                                       throttle_duration_sec=1.0)
            elif e.errno in IFACE_GONE:
                self.get_logger().error(f"{IFACE} down ({e}), reopening")
                self.close_socket()
            else:
                self.get_logger().warn(f"CAN send 0x{can_id:03X}: {e}", throttle_duration_sec=1.0)
            return False

    # ---- commands ----
    def on_pwm(self, msg):
        self.last = time.monotonic()
        self.active = True
        for board, v in zip(BOARD_IDS, msg.data):
            v = max(-255, min(255, int(v)))
            data = (abs(v), 1 if v >= 0 else 0)
            if self.cmd[board] != data:          # send changes now; tick() resends everything
                self.cmd[board] = data
                self.send(CMD_BASE + board, data)

    def stop_all(self):
        for board in BOARD_IDS:
            self.cmd[board] = (0, self.cmd[board][1])   # PWM 0, direction left as is
            self.send(CMD_BASE + board, self.cmd[board])

    def tick(self):
        now = time.monotonic()
        if self.sock is None and now >= self.next_open:
            self.open_socket()

        if self.active and now - self.last > TIMEOUT:
            self.active = False
            self.get_logger().warn(f"no {TOPIC} for {TIMEOUT}s: motors stopped")
            self.stop_all()
        else:
            # keepalive: rebooted / recovered boards get their command (or 0) back
            for board in BOARD_IDS:
                self.send(CMD_BASE + board, self.cmd[board])

        for board in BOARD_IDS:
            if self.online[board] and now - self.seen[board] > STALE:
                self.online[board] = False
                self.status[board][2] = 0
                self.status_dirty = True
                self.get_logger().warn(f"board {board} offline (no status for {STALE}s)")

    # ---- status ----
    def poll_rx(self):
        while self.sock is not None:
            try:
                raw = self.sock.recv(16)
            except BlockingIOError:
                return
            except OSError as e:
                self.get_logger().error(f"CAN recv: {e}, reopening")
                self.close_socket()
                return
            can_id, dlc, data = struct.unpack(FRAME, raw)

            if can_id & CAN_ERR_FLAG:
                if can_id & CAN_ERR_BUSOFF:
                    self.get_logger().error(f"{IFACE} controller BUS-OFF "
                                            "(needs restart-ms set to come back)")
                if can_id & CAN_ERR_RESTARTED:
                    self.get_logger().info(f"{IFACE} controller restarted")
                if can_id & CAN_ERR_CTRL:
                    self.get_logger().warn(f"{IFACE} controller error state change "
                                           f"(byte1=0x{data[1]:02X})", throttle_duration_sec=1.0)
                continue

            board = can_id - STATUS_BASE
            if dlc < 8 or board not in self.status:
                continue
            ticks, cs, tec, rec = struct.unpack("<iHBB", data)
            self.status[board] = [ticks, cs & 0x0FFF, cs >> 12, tec, rec]
            self.seen[board] = time.monotonic()
            if not self.online[board]:
                self.online[board] = True
                self.get_logger().info(f"board {board} online")
            self.status_dirty = True

    def publish_status(self):
        if self.status_dirty:
            self.status_dirty = False
            self.pub.publish(Int32MultiArray(data=[x for b in BOARD_IDS for x in self.status[b]]))


def main():
    rclpy.init()
    node = JoyCan()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_all()              # stop on exit too
        node.close_socket()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
