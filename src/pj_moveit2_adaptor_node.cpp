/**
 * Copyright 2026 Prakarn Jaroonsorn <prakarn.jrs@gmail.com>
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
#include <pj_moveit2_adaptor/pj_moveit2_adaptor.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <vector>

using namespace pj_moveit2_adaptor;

int main(int argc, char const * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions node_options;
  node_options.automatically_declare_parameters_from_overrides(true);
  auto pj_moveit2_adaptor_node = rclcpp::Node::make_shared("pj_moveit2_adaptor", node_options);

  std::string move_group_name, base_frame, ee_frame, camera_frame, gripper_port_name, port_name;
  std::vector<std::string> search_objects;
  double cart_step;
  int dof;
  std::vector<double> place_location;
  std::vector<std::string> attach_frame;
  std::string srdf_file;
  std::string meshes_pkg_name;
  pj_moveit2_adaptor_node->get_parameter("move_group_name", move_group_name);
  pj_moveit2_adaptor_node->get_parameter("base_frame_name", base_frame);
  pj_moveit2_adaptor_node->get_parameter("ee_frame_name", ee_frame);
  pj_moveit2_adaptor_node->get_parameter("camera_frame_name", camera_frame);
  pj_moveit2_adaptor_node->get_parameter("cartesian_resolution", cart_step);
  pj_moveit2_adaptor_node->get_parameter("attach_obj_link_name", attach_frame);
  pj_moveit2_adaptor_node->get_parameter("dof", dof);
  pj_moveit2_adaptor_node->get_parameter("robot_description_semantic", srdf_file);
  pj_moveit2_adaptor_node->get_parameter("search_objects", search_objects);
  pj_moveit2_adaptor_node->get_parameter("meshes_pkg_name", meshes_pkg_name);

  while (move_group_name == "") {
    sleep(1);
    RCLCPP_WARN(
      pj_moveit2_adaptor_node->get_logger(), "Waiting for the robot planning frame to start up!");
  }

  PjMoveit2Adaptor adaptor(
    pj_moveit2_adaptor_node, move_group_name, base_frame, ee_frame, camera_frame, attach_frame,
    cart_step, dof, srdf_file, search_objects, meshes_pkg_name);
  rclcpp::WallRate loop_rate(10);
  std::string warning_msg;
  while (rclcpp::ok() &&
         !adaptor.buffer_.canTransform(base_frame, ee_frame, tf2::TimePoint(), &warning_msg)) {
    loop_rate.sleep();
    rclcpp::spin_some(pj_moveit2_adaptor_node);
  }
  while (rclcpp::ok()) {
    loop_rate.sleep();
    rclcpp::spin_some(pj_moveit2_adaptor_node);
  }
  return 0;
}
