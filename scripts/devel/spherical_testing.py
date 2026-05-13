#!/usr/bin/env python3
# Copyright 2026 Prakarn Jaroonsorn <prakarn.jrs@gmail.com>
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import rclpy
from rclpy.node import Node
import math

from std_msgs.msg import Float64MultiArray, String, Int64
from geometry_msgs.msg import TransformStamped, Pose
from tf2_ros import TransformBroadcaster, static_transform_broadcaster
from sensor_msgs.msg import Joy
from pj_moveit2_msgs.msg import SphericalCoord


class BallValve(Node):
    def __init__(self):
        super().__init__("spherical_testing")

        self.subscriptions_ = self.create_subscription(
            Joy, "joy", self.joy_callback, 1)
        self.subscriptions_

        self.timer = self.create_timer(0.05, self.timer_callback)

        self.buttons = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        self.axes = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        self.axes_l2 = 0.0
        self.axes_r2 = 0.0

        self.br = TransformBroadcaster(self, 10)
        self.sph = SphericalCoord()
        self.pose = Pose()

        init_pose = Pose()
        init_pose.position.x = 0.0
        init_pose.position.y = 0.2
        init_pose.position.z = 0.0
        init_pose.orientation.x = 0.0
        init_pose.orientation.y = 0.0
        init_pose.orientation.z = 0.0
        init_pose.orientation.w = 1.0
        self.sph = self.RectanToSphere(init_pose)

    def joy_callback(self, msg):
        self.buttons[0] = msg.buttons[0]
        self.buttons[1] = msg.buttons[1]
        self.buttons[2] = msg.buttons[2]
        self.buttons[3] = msg.buttons[3]
        self.buttons[4] = msg.buttons[4]
        self.buttons[5] = msg.buttons[5]
        self.buttons[6] = msg.buttons[6]
        self.buttons[7] = msg.buttons[7]
        self.buttons[8] = msg.buttons[8]
        self.buttons[9] = msg.buttons[9]
        self.buttons[10] = msg.buttons[10]
        self.axes[0] = msg.axes[0]
        self.axes[1] = msg.axes[1]
        self.axes[2] = msg.axes[2]
        self.axes_l2 = -0.5 * (self.axes[2] - 1.0)
        self.axes[3] = msg.axes[3]
        self.axes[4] = msg.axes[4]
        self.axes[5] = msg.axes[5]
        self.axes_r2 = -0.5 * (self.axes[5] - 1.0)
        self.axes[6] = msg.axes[6]
        self.axes[7] = msg.axes[7]

    def RectanToSphere(self, pose):
        sph = SphericalCoord()

        sph.radius.data = math.sqrt(
            (pose.position.x * pose.position.x) + (pose.position.y *
                                                   pose.position.y) + (pose.position.z * pose.position.z)
        )
        sph.phi.data = math.atan2(pose.position.y, pose.position.x)
        sph.theta.data = math.acos(pose.position.z / sph.radius.data)
        return sph

    def SphereToRectan(self, sph):
        p = Pose()
        p.position.x = sph.radius.data * \
            math.sin(sph.phi.data) * math.cos(sph.theta.data)
        p.position.y = sph.radius.data * \
            math.sin(sph.phi.data) * math.sin(sph.theta.data)
        p.position.z = sph.radius.data * math.cos(sph.phi.data)
        return p

    @staticmethod
    def euler_to_quaternion(roll, pitch, yaw):
        qx = math.sin(roll / 2) * math.cos(pitch / 2) * math.cos(yaw / 2) - math.cos(roll / 2) * math.sin(pitch / 2) * math.sin(
            yaw / 2
        )
        qy = math.cos(roll / 2) * math.sin(pitch / 2) * math.cos(yaw / 2) + math.sin(roll / 2) * math.cos(pitch / 2) * math.sin(
            yaw / 2
        )
        qz = math.cos(roll / 2) * math.cos(pitch / 2) * math.sin(yaw / 2) - math.sin(roll / 2) * math.sin(pitch / 2) * math.cos(
            yaw / 2
        )
        qw = math.cos(roll / 2) * math.cos(pitch / 2) * math.cos(yaw / 2) + math.sin(roll / 2) * math.sin(pitch / 2) * math.sin(
            yaw / 2
        )
        return qx, qy, qz, qw

    def timer_callback(self):
        self.get_logger().info("radius: %f phi: %f theta: %f" %
                               (self.sph.radius.data, self.sph.phi.data, self.sph.theta.data))
        qua = self.euler_to_quaternion(
            0.0, self.sph.phi.data, self.sph.theta.data)
        t = TransformStamped()
        if self.buttons[4] == 1:
            self.sph.theta.data -= 0.02

        if self.buttons[5] == 1:
            self.sph.theta.data += 0.02

        if self.buttons[3] == 1:
            self.sph.phi.data += 0.02

        if self.buttons[0] == 1:
            self.sph.phi.data -= 0.02

        if self.buttons[2] == 1:
            self.sph.radius.data -= 0.02

        if self.buttons[1] == 1:
            self.sph.radius.data += 0.02

        self.pose = self.SphereToRectan(self.sph)

        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = "origin"
        t.child_frame_id = "s1"
        t.transform.translation.x = self.pose.position.x
        t.transform.translation.y = self.pose.position.y
        t.transform.translation.z = self.pose.position.z
        t.transform.rotation.x = qua[0]
        t.transform.rotation.y = qua[1]
        t.transform.rotation.z = qua[2]
        t.transform.rotation.w = qua[3]

        self.br.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)

    ball_valve = BallValve()

    rclpy.spin(ball_valve)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    ball_valve.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
