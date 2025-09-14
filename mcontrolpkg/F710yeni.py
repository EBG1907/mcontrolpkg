#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Int64MultiArray

class F710Teleop(Node):
    def __init__(self):
        super().__init__('f710_to_cmd_vel')

        # ---- Parametreler ----
        self.axis_y        = self.declare_parameter('axis_y', 1).value    # sol çubuk Y (ileri/geri)
        self.axis_rx       = self.declare_parameter('axis_rx', 3).value   # sağ çubuk X (sağa/sola kır)
        self.btn_mode      = self.declare_parameter('btn_mode', 3).value  # Üçgen/Y (k seviyesi)
        self.btn_stop      = self.declare_parameter('btn_stop', 0).value  # A = stop

        # İŞARETLER: ileri=+, geri=-  (gerekirse launch ile -p invert_y:=True yapabilirsin)
        self.invert_y      = bool(self.declare_parameter('invert_y', False).value)

        self.levels_max    = int(self.declare_parameter('levels_max', 5).value)  # 1..5
        self.deadzone      = 0.4  # %40
        self.watchdog_s    = float(self.declare_parameter('watchdog_s', 0.5).value)
        self.tick_hz       = float(self.declare_parameter('tick_hz', 20.0).value)

        # ---- ROS I/O ----
        self.pub = self.create_publisher(Int64MultiArray, '/moon_rover/cmd_vel', 10)
        self.sub = self.create_subscription(Joy, 'joy', self.on_joy, 10)

        # ---- Durum ----
        self.level = 1
        self._mode_prev = False
        self._last_joy_t = time.monotonic()
        self._sign_y = 0                    # -1,0,1 (ileri/geri)
        self._stopped = False
        self._last_pair = (0, 0)

        self.create_timer(1.0/self.tick_hz, self._tick)
        self.get_logger().info(
            "F710: sol Y -> ±k; sağ X: sağa -> ikinci data -, sola -> ilk data -; Üçgen k=1..5; A-stop; deadzone=0.4"
        )

    # --- Yardımcılar ---
    @staticmethod
    def _axis(msg: Joy, idx: int) -> float:
        try:   return float(msg.axes[idx])
        except: return 0.0

    @staticmethod
    def _btn(msg: Joy, idx: int) -> bool:
        try:   return (msg.buttons[idx] == 1)
        except: return False

    def _publish_pair(self, left: int, right: int):
        self._last_pair = (left, right)
        m = Int64MultiArray()
        m.data = [left, right]
        self.pub.publish(m)

    # --- Callback ---
    def on_joy(self, msg: Joy):
        self._last_joy_t = time.monotonic()

        # Üçgen/Y -> k seviyesini 1..levels_max..1 döngüsel arttır
        mode_now = self._btn(msg, self.btn_mode)
        if mode_now and not self._mode_prev:
            self.level = 1 if self.level >= self.levels_max else (self.level + 1)
            self.get_logger().info(f"k seviyesi: {self.level}")
        self._mode_prev = mode_now

        # A -> stop
        self._stopped = self._btn(msg, self.btn_stop)

        # Sol Y: ileri/geri (ileri=+)
        y = self._axis(msg, self.axis_y)
        if self.invert_y:
            y = -y
        if abs(y) < self.deadzone:
            self._sign_y = 0
        else:
            self._sign_y = 1 if y > 0 else -1

        base = 0 if self._stopped else (self._sign_y * self.level)

        # Sağ X: sağa -> ikinci data -, sola -> ilk data -
        rx = -self._axis(msg, self.axis_rx)

        left_cmd  = base
        right_cmd = base

        if base != 0:
            if abs(rx) <= self.deadzone:
                # düz
                left_cmd, right_cmd = base, base
            elif rx > 0:
                # sağa kır: ikinci data (sağ) negatif
                left_cmd, right_cmd = base, -base
            else:
                # sola kır: ilk data (sol) negatif
                left_cmd, right_cmd = -base, base

        self._publish_pair(int(left_cmd), int(right_cmd))

    def _tick(self):
        # joy akışı kesilirse güvenlik için (0,0)
        if time.monotonic() - self._last_joy_t > self.watchdog_s:
            if self._last_pair != (0, 0):
                self._publish_pair(0, 0)

def main():
    rclpy.init()
    node = F710Teleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
