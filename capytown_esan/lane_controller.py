#!/usr/bin/env python3
"""
lane_controller.py — RC-2 Las 3 Vueltas del Jiron
CapyTown / ESAN 2026-I — Seccion B
Prof. Marks Calderon Niquin

Controlador PD puro (sin integral):
  P = Kp * e
  D = Kd * (e - e_prev) / dt
  w = -(P + D)
  w = clamp(w, -max_w, +max_w)

  error > 0 → carril a la derecha → w < 0 → gira derecha
  error < 0 → carril a la izquierda → w > 0 → gira izquierda
"""

import math
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Float32


class LaneController(Node):

    def __init__(self):
        super().__init__('lane_controller')

        # ── GANANCIAS PD ──
        self.kp    = 2.5
        self.kd    = 0.4
        self.v     = 0.20    # m/s — velocidad lineal constante
        self.max_w = 2.0     # rad/s — saturacion
        self.tout  = 0.5     # s — timeout sin dato

        # ── ESTADO ──
        self.e_prev = 0.0
        self.error  = None
        self.has_rx = False
        self.last_rx = self.get_clock().now()
        self.last_t  = self.get_clock().now()
        self.tick    = 0
        self.nsafe   = 0

        # ── ROS2 ──
        self.sub   = self.create_subscription(
            Float32, '/lane_error', self.on_error, 10)
        self.pub   = self.create_publisher(Twist, '/cmd_vel', 10)
        self.timer = self.create_timer(1.0 / 30.0, self.loop)

        self.get_logger().info(
            f'lane_controller PD LISTO — '
            f'Kp={self.kp}  Kd={self.kd}  '
            f'v={self.v}m/s  max_w=±{self.max_w}rad/s')

    def on_error(self, msg):
        if math.isnan(msg.data):
            self.error = None
        else:
            self.error   = msg.data
            self.last_rx = self.get_clock().now()
            self.has_rx  = True

    def loop(self):
        now = self.get_clock().now()
        dt  = (now - self.last_t).nanoseconds * 1e-9
        self.last_t = now
        self.tick  += 1

        if dt <= 0:
            return

        age = (now - self.last_rx).nanoseconds * 1e-9
        ok  = (self.error is not None and self.has_rx and age < self.tout)

        if not ok:
            self.pub.publish(Twist())
            self.e_prev = 0.0
            self.nsafe += 1
            if self.nsafe % 15 == 1:
                if not self.has_rx:
                    self.get_logger().warn('Esperando /lane_error...')
                elif self.error is None:
                    self.get_logger().warn('NaN — sin deteccion, FRENADO')
                else:
                    self.get_logger().warn(
                        f'Timeout {age:.2f}s — FRENADO')
            return

        self.nsafe = 0
        e = self.error

        # ── PD ──
        P     = self.kp * e
        D     = self.kd * (e - self.e_prev) / dt
        self.e_prev = e

        w_raw = -(P + D)
        w_sat = max(-self.max_w, min(self.max_w, w_raw))

        cmd           = Twist()
        cmd.linear.x  = self.v
        cmd.angular.z = w_sat
        self.pub.publish(cmd)

        if self.tick % 90 == 0:
            sat = ' *SAT*' if abs(w_raw) > self.max_w else ''
            self.get_logger().info(
                f'[t{self.tick:05d}] '
                f'e={e:+.4f}m  P={P:+.3f}  D={D:+.3f}  '
                f'w={w_sat:+.3f}rad/s{sat}')


def main(args=None):
    rclpy.init(args=args)
    node = LaneController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().warn('Interrumpido — frenando.')
    finally:
        try:
            node.pub.publish(Twist())
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
