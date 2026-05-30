










# MIT License

# Copyright (c) 2025 Hongrui Zheng

# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:

# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.

# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.

"""

Convert Twist commands to Ackermann teleop messages.

Uses a bicycle kinematic map with curvature saturation for low-speed
robustness, plus optional slew-rate limits for smoother keyboard teleop.
"""

import math

from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_system_default


class TwistToAckermannTeleop(Node):

    def __init__(self):
        super().__init__('twist_to_ackermann_teleop')

        self.declare_parameter('twist_topic', 'key_vel')
        self.declare_parameter('ackermann_topic', 'teleop')
        self.declare_parameter('wheelbase', 0.25)
        self.declare_parameter('max_steering_angle', 0.41)
        self.declare_parameter('max_speed', 5.0)
        self.declare_parameter('min_linear_denominator', 0.05)
        self.declare_parameter('angular_deadband', 0.02)
        self.declare_parameter('max_steering_rate', 3.5)
        self.declare_parameter('max_linear_accel', 4.0)
        self.declare_parameter('smoothing_alpha', 0.35)

        twist_topic = self.get_parameter('twist_topic').value
        ack_topic = self.get_parameter('ackermann_topic').value
        wb = self.get_parameter('wheelbase').value
        self._wheelbase = float(wb)
        delta_m = self.get_parameter('max_steering_angle').value
        self._delta_max = abs(float(delta_m))
        self._v_max = abs(float(self.get_parameter('max_speed').value))
        vden = self.get_parameter('min_linear_denominator').value
        self._v_eps = max(float(vden), 1e-6)
        self._w_eps = float(self.get_parameter('angular_deadband').value)
        ddel = self.get_parameter('max_steering_rate').value
        self._max_d_delta_dt = float(ddel)
        self._max_a = float(self.get_parameter('max_linear_accel').value)
        alpha = float(self.get_parameter('smoothing_alpha').value)
        self._alpha = max(0.0, min(1.0, alpha))

        denom = max(self._wheelbase, 1e-6)
        self._kappa_max = math.tan(self._delta_max) / denom

        self._speed_f = 0.0
        self._steer_f = 0.0
        self._prev_speed_cmd = 0.0
        self._prev_steer_cmd = 0.0
        self._last_clock = self.get_clock().now()

        qos = qos_profile_system_default
        self._pub = self.create_publisher(
            AckermannDriveStamped, ack_topic, qos)
        self.create_subscription(Twist, twist_topic, self._on_twist, qos)

    @staticmethod
    def _slew(current: float, target: float, max_delta: float) -> float:
        delta = max(-max_delta, min(max_delta, target - current))
        return current + delta

    def _on_twist(self, msg: Twist) -> None:
        now = self.get_clock().now()
        dt = (now - self._last_clock).nanoseconds * 1e-9
        self._last_clock = now
        dt = max(1e-3, min(dt, 0.25))

        vx_in = float(msg.linear.x)
        w_in = float(msg.angular.z)

        vx_in = max(-self._v_max, min(self._v_max, vx_in))

        # Soft denominator avoids omega/v blow-up near vx ~= 0.
        # At vx == 0 there is no direction of motion, so default to forward
        # (positive v_eps) so that sign(steer) follows sign(w_in). Using
        # copysign(v_eps, w_in) here would cancel w_in's sign in w_in/vx_eff
        # and make left/right turns produce the same steering angle.
        if abs(vx_in) > 1e-9:
            mag = max(abs(vx_in), self._v_eps)
            vx_eff = math.copysign(mag, vx_in)
        else:
            vx_eff = self._v_eps

        kappa_raw = w_in / vx_eff
        lo, hi = -self._kappa_max, self._kappa_max
        kappa = max(lo, min(hi, kappa_raw))
        steer_raw = math.atan(self._wheelbase * kappa)

        if self._alpha > 0.0:
            s_mix = (1.0 - self._alpha) * self._steer_f
            steer_tgt = self._alpha * steer_raw + s_mix
            v_mix = (1.0 - self._alpha) * self._speed_f
            speed_tgt = self._alpha * vx_in + v_mix
        else:
            steer_tgt = steer_raw
            speed_tgt = vx_in

        self._steer_f = steer_tgt
        self._speed_f = speed_tgt

        max_d_speed = self._max_a * dt
        speed_cmd = self._slew(self._prev_speed_cmd, speed_tgt, max_d_speed)

        max_d_steer = self._max_d_delta_dt * dt
        steer_cmd = self._slew(self._prev_steer_cmd, steer_tgt, max_d_steer)

        self._prev_speed_cmd = speed_cmd
        self._prev_steer_cmd = steer_cmd

        out = AckermannDriveStamped()
        out.header.stamp = now.to_msg()
        out.drive.speed = speed_cmd
        out.drive.steering_angle = steer_cmd
        self._pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = TwistToAckermannTeleop()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
