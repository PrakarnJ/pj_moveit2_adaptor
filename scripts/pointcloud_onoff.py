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

from std_msgs.msg import String, Header
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2 as pc2
from std_srvs.srv import SetBool
import numpy as np
import struct
import pcl
import ctypes
from rclpy.qos import qos_profile_sensor_data, qos_profile_system_default

import open3d as o3d

fields = [
    PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
    PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
    PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    PointField(name="rgb", offset=16, datatype=PointField.FLOAT32, count=1),
]

pylist = [[0.0, 0.1, 0.2], [1.0, 1.1, 1.2], [2.0, 2.1, 2.2], [3.0, 3.1, 3.2], [4.0, np.nan, 4.2]]

points = np.array(pylist, dtype=np.float32)
itemsize = points.itemsize
data = points.tobytes()


class PointCloudOnOff(Node):
    def __init__(self):
        super().__init__("pointcloud_onoff")
        # self.subscription = self.create_subscription(PointCloud2, "/camera/depth/points", self.pointcloud_callback, 1)
        self.subscription = self.create_subscription(
            PointCloud2,
            "/camera/depth/points",
            self.pointcloud_callback,
            qos_profile_system_default)
        self.subscription  # prevent unused variable warning

        self.publisher_ = self.create_publisher(PointCloud2, "/camera/depth/filter_points", 1)
        self.cloud_srv = self.create_service(SetBool, "point_cloud_onoff", self.cloud_callback)

        self.points = np.array([[1, 1, 1]])
        self.switch = False
        self.tmp_pcd_name = "/tmp/tmp_cloud.pcd"

    def cloud_callback(self, request, response):
        self.switch = request.data
        if self.switch == 0:
            self.get_logger().info("Publish empty pointcloud")
        else:
            self.get_logger().info("Publish pointcloud")
        response.success = True
        return response

    def pointcloud_callback(self, msg):
        if self.switch:
            # pcl_data = self.convert_pcl(msg)
            # result_pcl = pcl_data.voxel_down_sample(voxel_size=0.05)
            # output = self.publish_pointcloud(result_pcl, msg)
            # self.publisher_.publish(output)
            self.publisher_.publish(msg)
        else:
            self.pcd = self.point_cloud(self.points, "camera_color_optical_frame")
            self.publisher_.publish(self.pcd)

    def publish_pointcloud(self, output_data, input_data):
        # convert pcl data format
        pc_p = np.asarray(output_data.points)
        pc_c = np.asarray(output_data.colors)
        tmp_c = np.c_[np.zeros(pc_c.shape[1])]
        tmp_c = (
            np.floor(pc_c[:, 0] * 255) * 2**16 + np.floor(pc_c[:, 1] * 255) * 2**8 + np.floor(pc_c[:, 2] * 255)
        )  # 16bit shift, 8bit shift, 0bit shift

        pc_pc = np.c_[pc_p, tmp_c]

        # publish point cloud
        output = pc2.create_cloud(Header(frame_id=input_data.header.frame_id), fields, pc_pc)

        return output

    def convert_pcl(self, data):
        header = """# .PCD v0.7 - Point Cloud Data file format
    VERSION 0.7
    FIELDS x y z rgb
    SIZE 4 4 4 4
    TYPE F F F F
    COUNT 1 1 1 1
    WIDTH %d
    HEIGHT %d
    VIEWPOINT 0 0 0 1 0 0 0
    POINTS %d
    DATA ascii"""

        with open(self.tmp_pcd_name, "w") as f:
            f.write(header % (data.width, data.height, data.width * data.height))
            f.write("\n")

            for p in pc2.read_points(data, skip_nans=True):
                # print(p)
                f.write("%f %f %f" % (p[0], p[1], p[2]))
                f.write("\n")

            cloud_list = []
            for p in pc2.read_points(data, skip_nans=False):
                cloud_list.append(p[0])
                cloud_list.append(p[1])
                cloud_list.append(p[2])
                # cloud_list.append(p[3])

            f.write("\n")

        pcd = o3d.io.read_point_cloud(self.tmp_pcd_name)

        return pcd

    def point_cloud(self, points, parent_frame):
        ros_dtype = PointField.FLOAT32
        dtype = np.float32
        itemsize = np.dtype(dtype).itemsize  # A 32-bit float takes 4 bytes.

        data = points.astype(dtype).tobytes()
        # The fields specify what the bytes represents. The first 4 bytes
        # represents the x-coordinate, the next 4 the y-coordinate, etc.
        fields = [PointField(name=n, offset=i * itemsize, datatype=ros_dtype, count=1) for i, n in enumerate("xyz")]

        # The PointCloud2 message also has a header which specifies which
        # coordinate frame it is represented in.
        header = Header(frame_id=parent_frame)

        return PointCloud2(
            header=header,
            height=1,
            width=points.shape[0],
            is_dense=False,
            is_bigendian=False,
            fields=fields,
            point_step=(itemsize * 3),  # Every point consists of three float32s.
            row_step=(itemsize * 3 * points.shape[0]),
            data=data,
        )


def main(args=None):
    rclpy.init(args=args)

    pointcloud_onoff = PointCloudOnOff()

    try:
        rclpy.spin(pointcloud_onoff)
    except KeyboardInterrupt:
        # Destroy the node explicitly
        # (optional - otherwise it will be done automatically
        # when the garbage collector destroys the node object)
        pointcloud_onoff.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()