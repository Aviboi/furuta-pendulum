#!/usr/bin/env python3
"""Energy swing-up + LQR for the Furuta pendulum in Gazebo, over ros2_control (effort on arm_joint).
Plant terms and gains come from the v4 URDF (see furuta_sim.py). Pendulum joint is 0 when hanging."""
import csv, sys, numpy as np, rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
A, B, C, D, G = 1.2858e-4, 3.154e-5, 3.44e-5, 3.165e-5, 0.005444
b1, b2 = 5e-4, 2e-5
K = np.array([-0.06812877, 0.48140842, -0.021559491, 0.031690283])          # LQR gains on [theta, phi, dtheta, dphi]
TAU_MAX, K_E, KP, KD = 0.10, 20000.0, 50.0, 5.0
CATCH_A, CATCH_W, DROP_A = 0.25, 6.0, 0.5
wrap = lambda a: (a + np.pi) % (2*np.pi) - np.pi
class Ctl(Node):
    def __init__(self):
        super().__init__("furuta_controller")
        self.pub = self.create_publisher(Float64MultiArray, "/effort_controller/commands", 10)
        self.create_subscription(JointState, "/joint_states", self.cb, 10)
        self.create_timer(0.002, self.step)
        self.x = None; self.bal = False; self.t0 = None
        self.log = open("furuta_gz_log.csv", "w", newline=""); self.w = csv.writer(self.log); self.w.writerow("t theta phi tau balancing".split())
    def cb(self, m):
        j = dict(zip(m.name, zip(m.position, m.velocity)))
        if "arm_joint" in j and "pendulum_joint" in j:
            (th, dth), (q, dq) = j["arm_joint"], j["pendulum_joint"]
            self.x = np.array([th, wrap(q + np.pi), dth, dq]); self.stamp = m.header.stamp.sec + 1e-9*m.header.stamp.nanosec
    def step(self):
        if self.x is None: return
        th, phi, dth, dphi = self.x
        if not self.bal and abs(phi) < CATCH_A and abs(dphi) < CATCH_W: self.bal = True
        elif self.bal and abs(phi) > DROP_A: self.bal = False
        if self.bal: tau = -K @ self.x
        else:
            s, c = np.sin(phi), np.cos(phi); E = 0.5*D*dphi**2 + G*(c - 1)
            u = -K_E*E*dphi*c - KP*th - KD*dth
            ddphi = (C*c*u + B*s*c*dth**2 + G*s - b2*dphi)/D
            tau = (A + B*s*s)*u - C*c*ddphi + 2*B*s*c*dth*dphi + C*s*dphi**2 + b1*dth
        tau = float(np.clip(tau, -TAU_MAX, TAU_MAX))
        self.pub.publish(Float64MultiArray(data=[tau]))
        self.w.writerow([f"{self.stamp:.4f}", f"{th:.6f}", f"{phi:.6f}", f"{tau:.5f}", int(self.bal)]); self.log.flush()
def main():
    rclpy.init(); rclpy.spin(Ctl())
if __name__ == "__main__": main()
