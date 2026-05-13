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
import rclpy
import math
from enum import auto, IntEnum
from rclpy.node import Node
import time
from std_msgs.msg import String, Int64, Float64, Int8
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from pj_moveit2_msgs.msg import ControlCommand
from pj_moveit2_msgs.srv import (
    CheckValve,
    SearchObj,
    SelectObj,
    ExecuteObj,
    PreOrigin,
    FrameGoal,
    DeltaGoal,
    SphericalGoal,
    JointGoal,
    CheckPlan
)
from rclpy.executors import ExternalShutdownException
from rclpy.executors import SingleThreadedExecutor


class State_Search_Obj(IntEnum):
    CHECKVALVE = auto()
    SUCCESS = auto()
    FAIL = auto()


class State_Select_Obj(IntEnum):
    PREORIGIN = auto()
    POSTURE = auto()
    SUCCESS = auto()
    FAIL = auto()


class State_Excute_Obj(IntEnum):
    HOME = auto()
    PREGRASP = auto()
    GRASP = auto()
    POSTGRASP = auto()
    TURNCW = auto()
    TURNCCW = auto()
    REMOVETF = auto()
    SUCCESS = auto()
    FAIL = auto()


class ValveOperation(Node):
    def __init__(self):
        self.node_server = rclpy.create_node("main_server")
        self.node_client = rclpy.create_node("main_client")

        # publisher
        self.log_pub_ = self.node_client.create_publisher(
            String, "/arm_teleops", 10)

        # subscriber
        self.subscription = self.node_client.create_subscription(
            JointState, "/joint_states", self.joint_states_callback, 1)
        self.subscription

        self.level_sub_ = self.node_client.create_subscription(
            Int64, "/pj_moveit2_adaptor/level_command", self.level_command_callback, 1)

        # service server
        self.search_obj_srv_ = self.node_server.create_service(
            SearchObj, "/pj_moveit2_adaptor/search_obj", self.search_obj_callback)
        self.select_obj_srv_ = self.node_server.create_service(
            SelectObj, "/pj_moveit2_adaptor/select_obj", self.select_obj_callback)
        self.execute_obj_srv_ = self.node_server.create_service(
            ExecuteObj, "/pj_moveit2_adaptor/execute_obj", self.execute_obj_callback)
        self.abort_obj_srv_ = self.node_server.create_service(
            Trigger, "/pj_moveit2_adaptor/abort_obj", self.abort_obj_callback)

        # service client
        self.check_valve_srv_ = self.node_client.create_client(
            CheckValve, "/pj_moveit2_adaptor/check_valve")
        self.preoigin_srv_ = self.node_client.create_client(
            PreOrigin, "/pj_moveit2_adaptor/prepare_origin")
        self.delta_goal_srv_ = self.node_client.create_client(
            DeltaGoal, "/pj_moveit2_adaptor/delta_goal")
        self.frame_goal_srv_ = self.node_client.create_client(
            FrameGoal, "/pj_moveit2_adaptor/frame_goal")
        self.arc_goal_srv_ = self.node_client.create_client(
            SphericalGoal, "/pj_moveit2_adaptor/arc_goal")
        self.joint_goal_srv_ = self.node_client.create_client(
            JointGoal, "/pj_moveit2_adaptor/joint_goal")
        self.execute_goal_srv_ = self.node_client.create_client(
            Trigger, "/pj_moveit2_adaptor/execute_goal")
        self.move_to_home_srv_ = self.node_client.create_client(
            Trigger, "/pj_moveit2_adaptor/move_to_home")
        self.remove_tf_srv_ = self.node_client.create_client(
            Trigger, "/pj_moveit2_adaptor/remove_tf")
        self.check_plan_srv_ = self.node_client.create_client(
            CheckPlan, "/oru_moveit/check_plan")

        self.open_grip_srv_ = self.node_client.create_client(
            Trigger, "/open_gripper")
        self.close_grip_srv_ = self.node_client.create_client(
            Trigger, "/close_gripper")

        self.check_valve = CheckValve.Request()
        self.pre_origin = PreOrigin.Request()
        self.delta_goal = DeltaGoal.Request()
        self.frame_goal = FrameGoal.Request()
        self.joint_goal = JointGoal.Request()
        self.trigger = Trigger.Request()

        self.current_state = 1

        self.time_out = 20.0

        # service search object
        self.search_state = State_Search_Obj
        self.search_msg = SearchObj.Response()
        self.up_search = Float64()
        self.up_search.data = 0.0

        # service select object
        self.select_state = State_Select_Obj
        self.sel_msg = SelectObj.Response()
        self.pre_b = False
        self.pre_g = False
        self.pre_bu = False

        self.valve_sel_pos = ["Home", "Pre-grasp",
                              "Grasp", "Post-grasp", "Turn cw", "Turn ccw"]
        self.button_sel_pos = ["Home", "Pre-push", "Push", "Post-push"]

        self.valve_level = [["Pre-grasp"], ["Home", "Grasp"],
                            ["Post-grasp", "Turn cw", "Turn ccw"]]
        self.ball_min = 0.0
        self.ball_max = 90.0
        self.globe_min = 0.0
        self.globe_max = 180.0
        self.valve_option = ["0.0"]
        self.button_level = [["Pre-push"], ["Home", "Push"], ["Post-push"]]
        self.button_option = [""]

        # service execute object
        self.execute_state = State_Excute_Obj
        self.exe_msg = ExecuteObj.Response()
        self.level = 0
        self.pre_grasp = FrameGoal.Request()
        self.grasp = DeltaGoal.Request()
        self.post_grasp = DeltaGoal.Request()
        self.joint_states = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

        # Execute ball valve
        self.ball_pre_grasp = FrameGoal.Request()
        self.ball_pre_grasp.frame_id.data = "origin"
        self.ball_pre_grasp.offset_x.data = 0.12
        self.ball_pre_grasp.offset_y.data = 0.0
        self.ball_pre_grasp.offset_z.data = 0.1
        self.ball_pre_grasp.offset_roll.data = 0.0
        self.ball_pre_grasp.offset_pitch.data = math.pi / 2
        self.ball_pre_grasp.offset_yaw.data = 0.0

        self.ball_grasp = DeltaGoal.Request()
        self.ball_grasp.delta.x = 0.0
        self.ball_grasp.delta.y = 0.0
        self.ball_grasp.delta.z = -0.1
        self.ball_grasp.ref_frame.data = "origin"

        self.ball_post_grasp = DeltaGoal.Request()
        self.ball_post_grasp.delta.x = 0.0
        self.ball_post_grasp.delta.y = 0.0
        self.ball_post_grasp.delta.z = 0.1
        self.ball_post_grasp.ref_frame.data = "origin"

        self.arc_goal = SphericalGoal.Request()
        self.arc_goal.sph.frame_id.data = "origin"
        self.arc_goal.sph.radius.data = 0.0
        self.arc_goal.sph.phi.data = 0.0
        self.arc_goal.sph.theta.data = 0.0

        # Execute globe valve
        self.globe_pre_grasp = FrameGoal.Request()
        self.globe_pre_grasp.frame_id.data = "origin"
        self.globe_pre_grasp.offset_x.data = -0.07
        self.globe_pre_grasp.offset_y.data = 0.0
        self.globe_pre_grasp.offset_z.data = 0.1
        self.globe_pre_grasp.offset_roll.data = 0.0
        self.globe_pre_grasp.offset_pitch.data = math.pi / 2
        self.globe_pre_grasp.offset_yaw.data = 0.0

        self.globe_grasp = DeltaGoal.Request()
        self.globe_grasp.delta.x = 0.0
        self.globe_grasp.delta.y = 0.0
        self.globe_grasp.delta.z = -0.08
        self.globe_grasp.ref_frame.data = "origin"

        self.globe_post_grasp = DeltaGoal.Request()
        self.globe_post_grasp.delta.x = 0.0
        self.globe_post_grasp.delta.y = 0.0
        self.globe_post_grasp.delta.z = 0.1
        self.globe_post_grasp.ref_frame.data = "origin"

        # Execute button
        self.button_pre_grasp = FrameGoal.Request()
        self.button_pre_grasp.frame_id.data = "origin"
        self.button_pre_grasp.offset_x.data = -0.07
        self.button_pre_grasp.offset_y.data = 0.0
        self.button_pre_grasp.offset_z.data = 0.1
        self.button_pre_grasp.offset_roll.data = 0.0
        self.button_pre_grasp.offset_pitch.data = math.pi / 2
        self.button_pre_grasp.offset_yaw.data = 0.0

        self.button_grasp = DeltaGoal.Request()
        self.button_grasp.delta.x = 0.0
        self.button_grasp.delta.y = 0.0
        self.button_grasp.delta.z = -0.1
        self.button_grasp.ref_frame.data = "origin"

        self.button_post_grasp = DeltaGoal.Request()
        self.button_post_grasp.delta.x = 0.0
        self.button_post_grasp.delta.y = 0.0
        self.button_post_grasp.delta.z = 0.1
        self.button_post_grasp.ref_frame.data = "origin"

        self.check_plan_j1 = CheckPlan.Request()
        self.check_plan_j1.threshold.data = 2.0
        self.check_plan_j1.joint_name.data = "shoulder_pan_joint"

        self.check_plan_j2 = CheckPlan.Request()
        self.check_plan_j2.threshold.data = 2.0
        self.check_plan_j2.joint_name.data = "shoulder_lift_joint"

        self.count = 0
        self.sort_joints = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

        self.joint_name = ["shoulder_pan_joint", "shoulder_lift_joint",
            "elbow_joint", "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]

    def log_info(self, msg):
        log = String()
        log.data = msg
        self.log_pub_.publish(log)

    def next_state(self):
        self.current_state += 1

    def move_state_to(self, name):
        self.current_state = name

    def joint_sort(self, state_name, state_pos):
        if len(self.joint_name) == len(state_name):
            final = []
            for i in self.joint_name:
                for j in range(len(self.joint_name)):
                    if i == state_name[j]:
                        final.append(state_pos[j])
            self.sort_joints = final
            return True
        else:
            return False
            

    def joint_states_callback(self, msg):
        if self.joint_sort(msg.name, msg.position):
            self.joint_states = self.sort_joints

    def level_command_callback(self, msg):
        print(msg.data)
        self.level = msg.data

    def func_open_gripper_goal(self):
        future = self.open_grip_srv_.call_async(self.trigger)
        rclpy.spin_until_future_complete(
            self.node_client, future, timeout_sec=self.time_out)
        if future.done():
            return future.result()
        else:
            return Trigger.Response()

    def func_close_gripper_goal(self):
        future = self.close_grip_srv_.call_async(self.trigger)
        rclpy.spin_until_future_complete(
            self.node_client, future, timeout_sec=self.time_out)
        if future.done():
            return future.result()
        else:
            return Trigger.Response()

    def func_check_valve(self):
        future = self.check_valve_srv_.call_async(self.check_valve)
        rclpy.spin_until_future_complete(
            self.node_client, future, timeout_sec=self.time_out)
        if future.done():
            return future.result()
        else:
            return CheckValve.Response()

    def func_check_plan(self, c_plan):
        future = self.check_plan_srv_.call_async(c_plan)
        rclpy.spin_until_future_complete(
            self.node_client, future, timeout_sec=self.time_out)
        if future.done():
            return future.result()
        else:
            return CheckPlan.Response()

    def func_pre_origin(self, frame_id):
        self.pre_origin.frame_id.data = frame_id
        future = self.preoigin_srv_.call_async(self.pre_origin)
        rclpy.spin_until_future_complete(
            self.node_client, future, timeout_sec=self.time_out)
        if future.done():
            return future.result()
        else:
            return PreOrigin.Response()

    def func_delta_goal(self, delta):
        self.delta_goal = delta
        future = self.delta_goal_srv_.call_async(self.delta_goal)
        rclpy.spin_until_future_complete(
            self.node_client, future, timeout_sec=self.time_out)
        if future.done():
            return future.result()
        else:
            return DeltaGoal.Response()

    def func_frame_goal(self, frame_goal):
        self.frame_goal = frame_goal
        future = self.frame_goal_srv_.call_async(frame_goal)
        rclpy.spin_until_future_complete(
            self.node_client, future, timeout_sec=self.time_out)
        if future.done():
            return future.result()
        else:
            return FrameGoal.Response()

    def func_arc_goal(self, arc_goal):
        self.sphere_goal = arc_goal
        future = self.arc_goal_srv_.call_async(self.sphere_goal)
        rclpy.spin_until_future_complete(
            self.node_client, future, timeout_sec=self.time_out)
        if future.done():
            return future.result()
        else:
            return SphericalGoal.Response()

    def func_joint_goal(self, joint):
        self.joint_goal.joints.data = [
            joint[0], joint[1], joint[2], joint[3], joint[4], joint[5]]
        future = self.joint_goal_srv_.call_async(self.joint_goal)
        rclpy.spin_until_future_complete(
            self.node_client, future, timeout_sec=self.time_out)
        if future.done():
            return future.result()
        else:
            return JointGoal.Response()

    def func_execute_goal(self):
        future = self.execute_goal_srv_.call_async(self.trigger)
        rclpy.spin_until_future_complete(
            self.node_client, future, timeout_sec=self.time_out)
        if future.done():
            return future.result()
        else:
            return Trigger.Response()

    def func_move_to_home(self):
        future = self.move_to_home_srv_.call_async(self.trigger)
        rclpy.spin_until_future_complete(
            self.node_client, future, timeout_sec=self.time_out)
        if future.done():
            return future.result()
        else:
            return Trigger.Response()

    def func_remove_tf_goal(self):
        future = self.remove_tf_srv_.call_async(self.trigger)
        rclpy.spin_until_future_complete(
            self.node_client, future, timeout_sec=self.time_out)
        if future.done():
            return future.result()
        else:
            return Trigger.Response()

    def classifyValve(self, name):
        v_name = []
        for i in name:
            if i == "ar_frame_12":
                v_name.append("Ball valve")
            elif i == "ar_frame_25":
                v_name.append("Globe valve")
            elif i == "ar_frame_50":
                v_name.append("Button")
        return v_name

    def add_command(self, name, level, command):
        msg = SelectObj.Response()
        if name == "Ball valve":
            for i in range(len(command)):
                comm_msg = ControlCommand()
                comm_msg.name = command[i]
                print(comm_msg.name)
                if command[i] == "Turn cw" or command[i] == "Turn ccw":
                    comm_msg.min = self.ball_min
                    comm_msg.max = self.ball_max
                msg.control_commands.append(comm_msg)
            return msg
        elif name == "Globe valve":
            for i in range(len(command)):
                comm_msg = ControlCommand()
                comm_msg.name = command[i]
                if command[i] == "Turn cw" or command[i] == "Turn ccw":
                    comm_msg.min = self.globe_min
                    comm_msg.max = self.globe_max
                msg.control_commands.append(comm_msg)
            return msg
        elif name == "Button":
            for i in range(len(command)):
                comm_msg = ControlCommand()
                comm_msg.name = command[i]
                msg.control_commands.append(comm_msg)
            return msg
        else:
            print("valve not found")
            return msg

    def search_obj(self):
        while True:
            try:
                time.sleep(1)
                self.node_server.get_logger().info("%s" % self.search_state(self.current_state))
                # print(self.search_state(self.current_state))
                if self.search_state.CHECKVALVE == self.current_state:
                    time.sleep(2)
                    c = self.func_check_valve()
                    if c.success:
                        self.search_msg.objects = self.classifyValve(c.number)
                        self.move_state_to(self.search_state.SUCCESS)
                    else:
                        if self.up_search.data < 0.4:
                            self.up_search.data += 0.1
                            self.move_state_to(self.search_state.SUCCESS)
                        else:
                            self.move_state_to(self.search_state.FAIL)
                elif self.search_state.SUCCESS == self.current_state:
                    self.current_state = 1
                    self.up_search.data = 0.0
                    msg = "found" + str(self.search_msg.objects)
                    self.log_info(msg)
                    return self.search_msg
                elif self.search_state.FAIL == self.current_state:
                    self.current_state = 1
                    self.up_search.data = 0.0
                    success = self.func_torso_goal(self.up_search.data)
                    msg = "Valve not found"
                    self.log_info(msg)
                    return self.search_msg
            except Exception as e:
                self.node_server.get_logger().error(f"{e}")

    def search_obj_callback(self, request, response):
        # response.objects.append("Ball valve")
        response = self.search_obj()
        return response

    def select_obj(self, object):
        while True:
            try:
                time.sleep(1)
                self.node_server.get_logger().info("%s" % self.select_state(self.current_state))
                if self.select_state.PREORIGIN == self.current_state:
                    if object == "Ball valve":
                        if self.pre_b == False:
                            success = self.func_pre_origin(
                                "ar_frame_12").success
                            if success:
                                self.next_state()
                                self.pre_b = True
                            else:
                                self.move_state_to(self.search_state.FAIL)
                        elif self.pre_b == True:
                            self.next_state()
                    elif object == "Globe valve":
                        if self.pre_g == False:
                            success = self.func_pre_origin(
                                "ar_frame_25").success
                            if success:
                                self.next_state()
                                self.pre_g = True
                            else:
                                self.move_state_to(self.search_state.FAIL)
                        elif self.pre_g == True:
                            self.next_state()
                    elif object == "Button":
                        if self.pre_bu == False:
                            success = self.func_pre_origin(
                                "ar_frame_50").success
                            if success:
                                self.next_state()
                                self.pre_bu = True
                            else:
                                self.move_state_to(self.search_state.FAIL)
                        elif self.pre_bu == True:
                            self.next_state()
                    else:
                        self.move_state_to(self.search_state.FAIL)
                elif self.select_state.POSTURE == self.current_state:
                    if object == "Ball valve":
                        msg = "Select ball valve"
                        self.log_info(msg)
                        self.sel_msg = self.add_command(
                            object, self.level, self.valve_level[self.level])
                        self.next_state()
                    elif object == "Globe valve":
                        msg = "Select globe valve"
                        self.log_info(msg)
                        self.sel_msg = self.add_command(
                            object, self.level, self.valve_level[self.level])
                        self.next_state()
                    elif object == "Button":
                        msg = "Select button"
                        self.log_info(msg)
                        self.sel_msg = self.add_command(
                            object, self.level, self.button_level[self.level])
                        self.next_state()
                    else:
                        self.move_state_to(self.search_state.FAIL)
                elif self.select_state.SUCCESS == self.current_state:
                    msg = "Select object success"
                    self.log_info(msg)
                    self.current_state = 1
                    return self.sel_msg
                elif self.select_state.FAIL == self.current_state:
                    msg = "Select object fail"
                    self.log_info(msg)
                    self.current_state = 1
                    return self.sel_msg
            except Exception as e:
                self.node_server.get_logger().error(f"{e}")

    def select_obj_callback(self, request, response):
        response = self.select_obj(request.object)
        return response

    def execute_obj(self, object, mode_control, angle=0.0):
        while True:
            try:
                # Update state
                time.sleep(1)
                self.node_server.get_logger().info("%s" % self.execute_state(self.current_state))
                if object == "Ball valve":
                    if mode_control == "Pre-grasp":
                        msg = "Execute command Pre-grasp"
                        self.log_info(msg)
                        self.pre_grasp = self.ball_pre_grasp
                        self.move_state_to(self.execute_state.PREGRASP)
                    elif mode_control == "Grasp":
                        msg = "Execute command Grasp"
                        self.log_info(msg)
                        self.grasp = self.ball_grasp
                        self.move_state_to(self.execute_state.GRASP)
                    elif mode_control == "Post-grasp":
                        msg = "Execute command Post-grasp"
                        self.log_info(msg)
                        self.post_grasp = self.ball_post_grasp
                        self.move_state_to(self.execute_state.POSTGRASP)
                    elif mode_control == "Turn cw":
                        msg = "Execute command Turn cw"
                        self.log_info(msg)
                        angle = angle * -1
                        self.arc_goal.sph.theta.data = angle
                        self.move_state_to(self.execute_state.TURNCW)
                    elif mode_control == "Turn ccw":
                        msg = "Execute command Turn ccw"
                        self.log_info(msg)
                        self.arc_goal.sph.theta.data = angle
                        self.move_state_to(self.execute_state.TURNCCW)
                    elif mode_control == "Home":
                        msg = "Execute command Home"
                        self.log_info(msg)
                        self.pre_b = False
                        self.move_state_to(self.execute_state.HOME)
                    else:
                        self.exe_msg.message = "Command not found"
                        self.log_info(self.exe_msg.message)
                        self.move_state_to(self.execute_state.FAIL)
                elif object == "Globe valve":
                    if mode_control == "Pre-grasp":
                        msg = "Execute command Pre-grasp"
                        self.log_info(msg)
                        self.pre_grasp = self.globe_pre_grasp
                        self.move_state_to(self.execute_state.PREGRASP)
                    elif mode_control == "Grasp":
                        msg = "Execute command Grasp"
                        self.log_info(msg)
                        self.grasp = self.globe_grasp
                        self.move_state_to(self.execute_state.GRASP)
                    elif mode_control == "Post-grasp":
                        msg = "Execute command Post-grasp"
                        self.log_info(msg)
                        self.post_grasp = self.globe_post_grasp
                        self.move_state_to(self.execute_state.POSTGRASP)
                    elif mode_control == "Turn cw":
                        msg = "Execute command Turn cw"
                        self.log_info(msg)
                        angle = angle * -1
                        self.move_state_to(self.execute_state.TURNCW)
                    elif mode_control == "Turn ccw":
                        msg = "Execute command Turn ccw"
                        self.log_info(msg)
                        self.move_state_to(self.execute_state.TURNCCW)
                    elif mode_control == "Home":
                        msg = "Execute command Home"
                        self.log_info(msg)
                        self.pre_g = False
                        self.move_state_to(self.execute_state.HOME)
                    else:
                        self.exe_msg.message = "Command not found"
                        self.log_info(self.exe_msg.message)
                        self.move_state_to(self.execute_state.FAIL)
                elif object == "Button":
                    if mode_control == "Pre-push":
                        msg = "Execute command Pre-push"
                        self.log_info(msg)
                        self.pre_grasp = self.button_pre_grasp
                        self.move_state_to(self.execute_state.PREGRASP)
                    elif mode_control == "Push":
                        msg = "Execute command Push"
                        self.log_info(msg)
                        self.grasp = self.button_grasp
                        self.move_state_to(self.execute_state.GRASP)
                    elif mode_control == "Post-push":
                        msg = "Execute command Post-push"
                        self.log_info(msg)
                        self.post_grasp = self.button_post_grasp
                        self.move_state_to(self.execute_state.POSTGRASP)
                    elif mode_control == "Home":
                        msg = "Execute command Home"
                        self.log_info(msg)
                        self.pre_bu = False
                        self.move_state_to(self.execute_state.HOME)
                    else:
                        self.exe_msg.message = "Command not found"
                        self.log_info(self.exe_msg.message)
                        self.move_state_to(self.execute_state.FAIL)
                else:
                    self.exe_msg.message = "No object name"
                    self.log_info(self.exe_msg.message)
                    self.move_state_to(self.execute_state.FAIL)

                # execute state
                if self.execute_state.HOME == self.current_state:
                    success = self.func_move_to_home().success
                    if success:
                        success_exe = self.func_execute_goal().success
                        if success_exe:
                            self.level = 0
                            self.exe_msg.message = "Execute move_to_home success"
                            print(self.exe_msg.message)
                            self.move_state_to(self.execute_state.REMOVETF)
                        else:
                            self.exe_msg.message = "Execute move_to_home fail"
                            self.move_state_to(self.execute_state.FAIL)
                    else:
                        self.exe_msg.message = "Plan move_to_home fail"
                        self.move_state_to(self.execute_state.FAIL)
                elif self.execute_state.PREGRASP == self.current_state:
                    success = self.func_frame_goal(self.pre_grasp).success
                    if success:
                        # check_plan_1 = self.func_check_plan(
                        #     self.check_plan_j1).success
                        # check_plan_2 = self.func_check_plan(
                        #     self.check_plan_j2).success
                        # if check_plan_1 and check_plan_2:
                        success_exe = self.func_execute_goal().success
                        if success_exe:
                            self.level = 1
                            self.exe_msg.message = "Execute pre-grasp success"
                            print(self.exe_msg.message)
                            self.move_state_to(self.execute_state.SUCCESS)
                        else:
                            self.exe_msg.message = "Execute pre-grasp fail"
                            self.move_state_to(self.execute_state.FAIL)
                        # else:
                        #     self.move_state_to(self.execute_state.FAIL)
                    else:
                        self.exe_msg.message = "Plan pre-grasp fail"
                        self.move_state_to(self.execute_state.FAIL)
                elif self.execute_state.GRASP == self.current_state:
                    suc_o = self.func_open_gripper_goal().success
                    # if suc_o:
                    success = self.func_delta_goal(self.grasp).success
                    if success:
                        success_exe = self.func_execute_goal().success
                        if success_exe:
                            time.sleep(2)
                            suc_c = self.func_close_gripper_goal().success
                            if suc_c:
                                self.level = 2
                                self.exe_msg.message = "Execute grasp success"
                                self.move_state_to(self.execute_state.SUCCESS)
                            else:
                                self.level = 2
                                self.exe_msg.message = "Execute grasp success"
                                self.move_state_to(self.execute_state.SUCCESS)
                        else:
                            self.exe_msg.message = "Execute grasp fail"
                            self.move_state_to(self.execute_state.FAIL)
                    else:
                        self.exe_msg.message = "Plan grasp fail"
                        self.move_state_to(self.execute_state.FAIL)
                    # else:
                    #     self.exe_msg.message = "Plan open gripper fail"
                    #     self.move_state_to(self.execute_state.FAIL)
                elif self.execute_state.POSTGRASP == self.current_state:
                    suc_o = self.func_open_gripper_goal().success
                    # if suc_o:
                    success = self.func_delta_goal(self.post_grasp).success
                    if success:
                        success_exe = self.func_execute_goal().success
                        if success_exe:
                            self.level = 1
                            self.exe_msg.message = "Execute post-grasp success"
                            self.move_state_to(self.execute_state.SUCCESS)
                        else:
                            self.exe_msg.message = "Execute post-grasp fail"
                            self.move_state_to(self.execute_state.FAIL)
                    else:
                        self.exe_msg.message = "Plan post-grasp fail"
                        self.move_state_to(self.execute_state.FAIL)
                    # else:
                    #     self.exe_msg.message = "Plan open gripper fail"
                    #     self.move_state_to(self.execute_state.FAIL)
                elif self.execute_state.TURNCW == self.current_state:
                    if object == "Ball valve":
                        success = self.func_arc_goal(self.arc_goal).success
                        if success:
                            success_exe = self.func_execute_goal().success
                            if success_exe:
                                self.exe_msg.message = "Execute turn cw success"
                                self.move_state_to(self.execute_state.SUCCESS)
                            else:
                                self.exe_msg.message = "Execute turn cw fail"
                                self.move_state_to(self.execute_state.FAIL)
                        else:
                            self.exe_msg.message = "Plan turn cw fail"
                            self.move_state_to(self.execute_state.FAIL)
                    elif object == "Globe valve":
                        self.joint_states[5] += angle
                        success = self.func_joint_goal(
                            self.joint_states).success
                        if success:
                            success_exe = self.func_execute_goal().success
                            if success_exe:
                                self.exe_msg.message = "Execute turn cw success"
                                self.move_state_to(self.execute_state.SUCCESS)
                            else:
                                self.exe_msg.message = "Execute turn cw fail"
                                self.move_state_to(self.execute_state.FAIL)
                        else:
                            self.exe_msg.message = "Plan turn cw fail"
                            self.move_state_to(self.execute_state.FAIL)
                elif self.execute_state.TURNCCW == self.current_state:
                    if object == "Ball valve":
                        success = self.func_arc_goal(self.arc_goal).success
                        if success:
                            success_exe = self.func_execute_goal().success
                            if success_exe:
                                self.exe_msg.message = "Execute turn ccw success"
                                self.move_state_to(self.execute_state.SUCCESS)
                            else:
                                self.exe_msg.message = "Execute turn ccw fail"
                                self.move_state_to(self.execute_state.FAIL)
                        else:
                            self.exe_msg.message = "Plan turn ccw fail"
                            self.move_state_to(self.execute_state.FAIL)
                    elif object == "Globe valve":
                        self.joint_states[5] += angle
                        success = self.func_joint_goal(
                            self.joint_states).success
                        if success:
                            success_exe = self.func_execute_goal().success
                            if success_exe:
                                self.exe_msg.message = "Execute turn ccw success"
                                self.move_state_to(self.execute_state.SUCCESS)
                            else:
                                self.exe_msg.message = "Execute turn ccw fail"
                                self.move_state_to(self.execute_state.FAIL)
                        else:
                            self.exe_msg.message = "Plan turn ccw fail"
                            self.move_state_to(self.execute_state.FAIL)
                if self.execute_state.REMOVETF == self.current_state:
                    success = self.func_remove_tf_goal().success
                    if success:
                        self.move_state_to(self.execute_state.SUCCESS)
                    else:
                        self.move_state_to(self.execute_state.SUCCESS)
                if self.execute_state.SUCCESS == self.current_state:
                    self.current_state = 1
                    self.exe_msg.success = True
                    print("success")
                    msg = "Execute command success"
                    self.log_info(msg)
                    return self.exe_msg
                if self.execute_state.FAIL == self.current_state:
                    msg = "Execute command fail"
                    self.log_info(msg)
                    self.current_state = 1
                    self.exe_msg.success = False
                    return self.exe_msg
            except Exception as e:
                self.node_server.get_logger().error(f"{e}")

    def execute_obj_callback(self, request, response):
        response = self.execute_obj(
            request.object, request.mode_control, math.radians(request.angle - 10))
        return response

    def abort_obj_callback(self, request, response):
        self.level = 0
        print("abort obj")
        response.success = True
        return response


def main(args=None):
    rclpy.init(args=args)
    try:
        teleops = ValveOperation()

        # Runs all callbacks in the main thread
        executor = SingleThreadedExecutor()
        # Add imported nodes to this executor
        executor.add_node(teleops.node_server)
        executor.add_node(teleops.node_client)

        try:
            # Execute callbacks for both nodes as they become ready
            executor.spin()
        finally:
            executor.shutdown()
            teleops.node_server.destroy_node()
            teleops.node_client.destroy_node()
    except KeyboardInterrupt:
        pass
    except ExternalShutdownException:
        sys.exit(1)
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
