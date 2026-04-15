#!/usr/bin/env python3
"""
ugv_cmd_vel_bridge.py  – Fixed v2
──────────────────────────────────
Subscribes to /cmd_vel (geometry_msgs/Twist) published by Nav2's
MPPI controller and converts it to:
  • /steering_controller/commands  (4 × steering angle, rad)
  • /wheel_velocity_controller/commands  (4 × wheel speed, rad/s)

Joint order in ros2_controllers.yaml:
  steering_controller:  steering1(FR), steering2(RR), steering3(FL), steering4(RL)
  wheel_velocity_controller: wheel1(FR), wheel2(RR), wheel3(FL), wheel4(RL)

Ackermann / 4WS geometry:
  wheelbase  L = 0.693 m
  track      W = 0.590 m
  wheel_r    r = 0.088 m

Install location: scripts/ugv_cmd_vel_bridge.py
CMakeLists entry: install(PROGRAMS scripts/ugv_cmd_vel_bridge.py
                          DESTINATION lib/${PROJECT_NAME})
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray
import math


WHEELBASE    = 0.693   # m  (front axle → rear axle)
TRACK        = 0.590   # m  (left wheel → right wheel)
WHEEL_RADIUS = 0.088   # m
MAX_STEER    = 1.2     # rad  (within joint limits ±1.57)


class CmdVelBridge(Node):
    def __init__(self):
        super().__init__('cmd_vel_bridge')

        self.steer_pub = self.create_publisher(
            Float64MultiArray, '/steering_controller/commands', 10)
        self.wheel_pub = self.create_publisher(
            Float64MultiArray, '/wheel_velocity_controller/commands', 10)
        self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_cb, 10)

        self.get_logger().info('cmd_vel_bridge ready – listening on /cmd_vel')

    def _clamp(self, v, lo, hi):
        return max(lo, min(hi, v))

    def cmd_vel_cb(self, msg: Twist):
        vx = msg.linear.x
        wz = msg.angular.z

        # ── Steering angles (Ackermann 4WS) ──────────────────────────────────
        if abs(vx) < 1e-3 and abs(wz) < 1e-3:
            steer_fl = steer_fr = steer_rl = steer_rr = 0.0
        elif abs(wz) < 1e-4:
            steer_fl = steer_fr = steer_rl = steer_rr = 0.0
        else:
            R = vx / wz  # turning radius to ICC

            # Front wheels (positive steering = left turn when R > 0)
            steer_fl = math.atan2(WHEELBASE, R - TRACK / 2.0)
            steer_fr = math.atan2(WHEELBASE, R + TRACK / 2.0)
            # Rear wheels steer opposite for 4WS crab-free turning
            steer_rl = -math.atan2(WHEELBASE, R - TRACK / 2.0)
            steer_rr = -math.atan2(WHEELBASE, R + TRACK / 2.0)

        steer_fl = self._clamp(steer_fl, -MAX_STEER, MAX_STEER)
        steer_fr = self._clamp(steer_fr, -MAX_STEER, MAX_STEER)
        steer_rl = self._clamp(steer_rl, -MAX_STEER, MAX_STEER)
        steer_rr = self._clamp(steer_rr, -MAX_STEER, MAX_STEER)

        # ── Wheel speeds (rad/s) ──────────────────────────────────────────────
        # FIX: left/right speeds were swapped – right wheels are at R+W/2,
        #      left wheels at R-W/2 when R is the ICC radius.
        if abs(wz) < 1e-4:
            w_all = vx / WHEEL_RADIUS
            w_fr = w_rr = w_fl = w_rl = w_all
        else:
            R = vx / wz
            # Right wheels (FR=w1, RR=w2): larger radius → faster
            v_right = wz * (R + TRACK / 2.0)
            # Left wheels (FL=w3, RL=w4): smaller radius → slower
            v_left  = wz * (R - TRACK / 2.0)

            w_fr = v_right / WHEEL_RADIUS   # wheel1 FR
            w_rr = v_right / WHEEL_RADIUS   # wheel2 RR
            w_fl = v_left  / WHEEL_RADIUS   # wheel3 FL
            w_rl = v_left  / WHEEL_RADIUS   # wheel4 RL

        # Publish
        steer_msg = Float64MultiArray()
        # order matches ros2_controllers.yaml:
        #   steering1(FR), steering2(RR), steering3(FL), steering4(RL)
        steer_msg.data = [steer_fr, steer_rr, steer_fl, steer_rl]

        wheel_msg = Float64MultiArray()
        # order: wheel1(FR), wheel2(RR), wheel3(FL), wheel4(RL)
        wheel_msg.data = [w_fr, w_rr, w_fl, w_rl]

        self.steer_pub.publish(steer_msg)
        self.wheel_pub.publish(wheel_msg)


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelBridge()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()