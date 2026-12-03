#!/usr/bin/env python3
"""
VSLAM Pose Bridge (coordination/vslam_bridge.py)

Turns a drone's visual odometry (RTAB-Map rgbd_odometry, /{ns}/vslam/odom) into the state estimate
the rest of the swarm uses, replacing Gazebo ground truth (localization:=vslam):

- /{ns}/odom                          nav_msgs/Odometry, world frame 'map'. Visual odometry starts
                                      at identity where the drone took off; the known take-off pad
                                      pose (shared swarm frame) maps it into the world frame
- /{ns}/mavros/vision_pose/pose       geometry_msgs/PoseStamped for PX4 EKF2 external-vision fusion
                                      (flight_stack:=px4 only)
- /{ns}/vslam/position_error          std_msgs/Float32, live 3D error against /{ns}/ground_truth/odom
                                      (evaluation only; never fed back into the estimate)

When RTAB-Map loses tracking it publishes a null pose with huge covariance; those messages are
dropped, so consumers keep the last good estimate until odometry recovers.
"""

import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float32


def quat_multiply(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


class VslamBridgeNode(Node):
    def __init__(self):
        super().__init__('vslam_bridge')
        self.declare_parameter('namespace', 'drone_1')
        self.declare_parameter('spawn_pose', [0.0, 0.0, 0.07, 0.0])  # x, y, z, yaw of the take-off pad
        self.declare_parameter('flight_stack', 'gazebo')
        self.ns = self.get_parameter('namespace').value
        x, y, z, yaw = self.get_parameter('spawn_pose').value
        self.t0 = np.array([x, y, z])
        self.c0, self.s0 = math.cos(yaw), math.sin(yaw)
        self.q0 = (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))
        self.gt = None
        self.lost_count = 0

        self.odom_pub = self.create_publisher(Odometry, f'/{self.ns}/odom', 10)
        self.err_pub = self.create_publisher(Float32, f'/{self.ns}/vslam/position_error', 10)
        self.vision_pub = None
        if self.get_parameter('flight_stack').value == 'px4':
            self.vision_pub = self.create_publisher(PoseStamped, f'/{self.ns}/mavros/vision_pose/pose', 10)
        self.create_subscription(Odometry, f'/{self.ns}/vslam/odom', self.on_vslam, 10)
        self.create_subscription(Odometry, f'/{self.ns}/ground_truth/odom',
                                 lambda m: setattr(self, 'gt', m.pose.pose.position), 10)
        self.get_logger().info(f'[{self.ns}] VSLAM bridge: /{self.ns}/vslam/odom -> /{self.ns}/odom')

    def on_vslam(self, msg: Odometry):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        if msg.pose.covariance[0] >= 9999.0 or (p.x == 0.0 and p.y == 0.0 and p.z == 0.0 and q.w == 0.0):
            self.lost_count += 1
            if self.lost_count % 20 == 1:
                self.get_logger().warn(f'[{self.ns}] visual odometry lost tracking, holding last estimate')
            return
        self.lost_count = 0

        # world = T_spawn * T_odom (spawn pose is a yaw rotation + translation)
        wx = self.t0[0] + self.c0 * p.x - self.s0 * p.y
        wy = self.t0[1] + self.s0 * p.x + self.c0 * p.y
        wz = self.t0[2] + p.z
        wq = quat_multiply(self.q0, (q.x, q.y, q.z, q.w))

        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'map'
        out.child_frame_id = f'{self.ns}/base_link'
        out.pose.pose.position.x, out.pose.pose.position.y, out.pose.pose.position.z = wx, wy, wz
        (out.pose.pose.orientation.x, out.pose.pose.orientation.y,
         out.pose.pose.orientation.z, out.pose.pose.orientation.w) = wq
        out.pose.covariance = msg.pose.covariance
        out.twist = msg.twist  # body-frame twist is frame-independent
        self.odom_pub.publish(out)

        if self.vision_pub is not None:
            vp = PoseStamped()
            vp.header = out.header
            vp.pose = out.pose.pose
            self.vision_pub.publish(vp)

        if self.gt is not None:
            err = math.dist((wx, wy, wz), (self.gt.x, self.gt.y, self.gt.z))
            self.err_pub.publish(Float32(data=float(err)))


def main(args=None):
    rclpy.init(args=args)
    node = VslamBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
