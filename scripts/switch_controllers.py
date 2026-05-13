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

import sys
import time

from controller_manager_msgs.srv import ListControllers, SwitchController
from controller_manager_msgs.msg import ControllerState
from std_srvs.srv import Trigger
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.executors import ExternalShutdownException


class Ros2ControlClient(Node):

    def __init__(self):
        self.node_server = rclpy.create_node("switch_mode_server_node")
        self.node_client = rclpy.create_node("ros2_control_client_node")

        self.node_client.declare_parameter('controller_default', '')
        self.node_client.declare_parameter('controller_servo', '')
        self.node_client.declare_parameter('controller_state', 'joint_state_broadcaster')
        self.main_controller = self.node_client.get_parameter(
            'controller_default').get_parameter_value().string_value
        self.servo_controller = self.node_client.get_parameter(
            'controller_servo').get_parameter_value().string_value
        self.state_controller = self.node_client.get_parameter(
            'controller_state').get_parameter_value().string_value

        self.switch_mode_server = self.node_server.create_service(
            Trigger, 'pj_moveit2_adaptor/switch_mode', self.switch_mode_callback)
        self.list_controllers_cli = self.node_client.create_client(
            ListControllers, '/controller_manager/list_controllers')
        self.switch_controller_cli = self.node_client.create_client(
            SwitchController, '/controller_manager/switch_controller')

        self.list_req = ListControllers.Request()
        self.switch_req = SwitchController.Request()

        self.mode_res = Trigger.Response()

        self.current_mode = self.main_controller

        self.node_server.get_logger().info("Switch Controller Node Active!")
        self.node_server.get_logger().info("Main Controller is %s" %
                                           self.main_controller)
        self.node_server.get_logger().info("Servo Controller is %s" %
                                           self.servo_controller)
        
        self.list_controllers = ListControllers.Response().controller
        
        self.input_controllers = [self.main_controller, self.servo_controller, self.state_controller]
        self.node_server.get_logger().info("Input Controller is %s" % self.input_controllers[0])

        while not self.list_controllers_cli.wait_for_service(timeout_sec=1.0):
            self.node_client.get_logger().info('service name: /controller_manager/list_controllers not available, waiting again...')

        while not self.switch_controller_cli.wait_for_service(timeout_sec=1.0):
            self.node_client.get_logger().info('service name: /controller_manager/switch_controller not available, waiting again...')

        while not self.check_controllers_list():
            self.node_server.get_logger().info("Controllers not found, Waiting again...")
        
        self.node_server.get_logger().info("All Controllers Found")

    def switch_mode_callback(self, request, response):
        response = self.switch_mode()
        return response

    def switch_mode(self):
        if self.current_mode == self.servo_controller:
            self.switch_req.activate_controllers = [self.main_controller]
            self.switch_req.deactivate_controllers = [self.servo_controller]
            success = self.func_switch_controller().ok
            if success:
                self.mode_res.success = True
                self.mode_res.message = "Switch Controller to " + \
                    self.main_controller + "Success"
                self.current_mode = self.main_controller
                self.node_server.get_logger().info("Switch Controller Success")
                self.node_server.get_logger().info("Main Controller is %s" % self.current_mode)
            else:
                self.mode_res.success = False
                self.mode_res.message = "Switch Controller to " + \
                    self.servo_controller + "Failed"
        elif self.current_mode == self.main_controller:
            self.switch_req.activate_controllers = [self.servo_controller]
            self.switch_req.deactivate_controllers = [self.main_controller]
            success = self.func_switch_controller().ok
            if success:
                self.mode_res.success = True
                self.mode_res.message = "Switch Controller to " + \
                    self.servo_controller + "Success"
                self.current_mode = self.servo_controller
                self.node_server.get_logger().info("Switch Controller Success")
                self.node_server.get_logger().info("Main Controller is %s" % self.current_mode)
            else:
                self.mode_res.success = False
                self.mode_res.message = "Switch Controller to " + self.main_controller + "Failed"
        return self.mode_res

    def check_controllers_list(self):
        self.list_controllers = self.func_list_controllers().controller
        controllers_name = []
        for controller in self.list_controllers:
            controllers_name.append(controller.name)
        return all(name in controllers_name for name in self.input_controllers)

    def func_list_controllers(self):
        future = self.list_controllers_cli.call_async(self.list_req)
        rclpy.spin_until_future_complete(
            self.node_client, future, timeout_sec=2.0)
        if future.done():
            return future.result()
        else:
            return ListControllers.Response()

    def func_switch_controller(self):
        future = self.switch_controller_cli.call_async(self.switch_req)
        rclpy.spin_until_future_complete(
            self.node_client, future, timeout_sec=2.0
        )
        if future.done():
            return future.result()
        else:
            return SwitchController().Response()


def main(args=None):
    rclpy.init(args=args)
    try:
        ros2_control_cli = Ros2ControlClient()

        # Runs all callbacks in the main thread
        executor = SingleThreadedExecutor()
        # Add imported nodes to this executor
        executor.add_node(ros2_control_cli.node_server)
        executor.add_node(ros2_control_cli.node_client)

        try:
            # Execute callbacks for both nodes as they become ready
            executor.spin()
        finally:
            executor.shutdown()
            ros2_control_cli.node_server.destroy_node()
            ros2_control_cli.node_client.destroy_node()
    except KeyboardInterrupt:
        pass
    except ExternalShutdownException:
        sys.exit(1)
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
