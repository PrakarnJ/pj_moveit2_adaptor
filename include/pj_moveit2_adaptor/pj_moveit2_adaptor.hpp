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
#ifndef PJ_MOVEIT2_ADAPTOR__PJ_MOVEIT2_ADAPTOR_HPP_
#define PJ_MOVEIT2_ADAPTOR__PJ_MOVEIT2_ADAPTOR_HPP_

#include <geometric_shapes/shape_operations.h>
#include <moveit/macros/console_colors.h>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/planning_scene_monitor/planning_scene_monitor.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_state/robot_state.h>
#include <stdio.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <pj_moveit2_msgs/msg/check_plan.hpp>
#include <pj_moveit2_msgs/msg/spherical_coord.hpp>
#include <pj_moveit2_msgs/srv/add_box.hpp>
#include <pj_moveit2_msgs/srv/add_cone.hpp>
#include <pj_moveit2_msgs/srv/add_cylinder.hpp>
#include <pj_moveit2_msgs/srv/add_mesh.hpp>
#include <pj_moveit2_msgs/srv/add_sphere.hpp>
#include <pj_moveit2_msgs/srv/check_object.hpp>
#include <pj_moveit2_msgs/srv/check_plan.hpp>
#include <pj_moveit2_msgs/srv/delta_goal.hpp>
#include <pj_moveit2_msgs/srv/execute_obj.hpp>
#include <pj_moveit2_msgs/srv/frame_goal.hpp>
#include <pj_moveit2_msgs/srv/joint_goal.hpp>
#include <pj_moveit2_msgs/srv/object.hpp>
#include <pj_moveit2_msgs/srv/pose_goal.hpp>
#include <pj_moveit2_msgs/srv/pre_origin.hpp>
#include <pj_moveit2_msgs/srv/search_obj.hpp>
#include <pj_moveit2_msgs/srv/select_obj.hpp>
#include <pj_moveit2_msgs/srv/spherical_goal.hpp>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <moveit_msgs/msg/attached_collision_object.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/display_robot_state.hpp>
#include <moveit_msgs/msg/display_trajectory.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/int64.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/empty.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <string>
#include <thread>
#include <vector>

#include "pugixml.hpp"
#include "tf2_ros/create_timer_ros.h"

#define getName(var, str) sprintf(str, "%s", #var)
#define ARM_DOF 6
#define POSE_VEL_SCALE_FAC 0.8
#define POSE_ACC_SCALE_FAC 0.8
#define DEL_VEL_SCALE_FAC 0.05
#define DEL_ACC_SCALE_FAC 0.05
#define JOINT_VEL_SCALE_FAC 0.6
#define JOINT_ACC_SCALE_FAC 0.6
#define THRESHOLD 0.000001
#define LIFTING_PULSE 80000
#define LIFTING_STEP 0.4
#define LIFTING_SPEED 7000
#define LIFTING_TIME 14.0
#define _USE_MATH_DEFINES

namespace pj_moveit2_adaptor
{

struct GroupState
{
  /// The name of the state
  std::string name_;

  /// The name of the group this state is specified for
  std::string group_;

  /// The values of joints for this state. Each joint can have a value. We use a vector for the 'value' to support
  /// multi-DOF joints
  std::map<std::string, double> joint_values_;
};

class PjMoveit2Adaptor
{
private:
  const moveit::core::JointModelGroup * joint_model_group_;
  std::vector<double> joint_group_positions_;
  std::vector<std::string> joint_state_name_;
  moveit::planning_interface::MoveGroupInterface::Plan my_plan_;
  bool success_;
  geometry_msgs::msg::Pose target_pose_;
  std_msgs::msg::Float64 tor_msg_;

  std::string base_frame_;
  std::string ee_frame_;
  std::string camera_frame_;
  std::vector<std::string> attach_frame_;
  std::vector<GroupState> group_states_;
  std::vector<std::string> mj_name_;
  double cart_step_;
  int dof_;

  const rclcpp::Node::SharedPtr move_group_node_;
  robot_model_loader::RobotModelLoaderPtr rml_;
  moveit::core::RobotStatePtr kinematic_state_;
  moveit::planning_interface::MoveGroupInterface move_group_;
  moveit::planning_interface::PlanningSceneInterface planning_scene_interface_;
  std::shared_ptr<planning_scene_monitor::PlanningSceneMonitor> planning_scene_monitor_;
  moveit::core::RobotStatePtr current_state_;
  std::string move_group_name_;

  rclcpp::TimerBase::SharedPtr timer_fw_;
  std::shared_ptr<tf2_ros::TransformListener> tfl_;
  rclcpp::TimerBase::SharedPtr static_tf_;

  geometry_msgs::msg::TransformStamped fw_;
  geometry_msgs::msg::TransformStamped current_tran_;
  geometry_msgs::msg::Pose update_p_;
  geometry_msgs::msg::Pose cur_p_;
  geometry_msgs::msg::Pose tar_;
  geometry_msgs::msg::Point point_s_;
  pj_moveit2_msgs::msg::SphericalCoord sphere_;
  std_msgs::msg::String str_;
  std_msgs::msg::String obj_name_;
  std::vector<std::string> obj_num_;
  std::vector<std::string> valve_name_;
  std::vector<std::string> search_objects_;
  double roll_;
  double pitch_;
  double yaw_;

  pugi::xml_document doc_;
  pugi::xml_parse_result result_;
  std::string srdf_file_;
  std::string meshes_pkg_name_;

  /**Publisher**/
  rclcpp::Publisher<geometry_msgs::msg::TransformStamped>::SharedPtr fw_pubs_;
  rclcpp::Publisher<std_msgs::msg::Int64>::SharedPtr level_pubs_;
  /**Subscription**/
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_subs_;

  /**Service**/
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr execute_goal_srv_;

  rclcpp::Service<pj_moveit2_msgs::srv::PoseGoal>::SharedPtr pose_goal_srv_;
  rclcpp::Service<pj_moveit2_msgs::srv::JointGoal>::SharedPtr delta_joint_goal_srv_;
  rclcpp::Service<pj_moveit2_msgs::srv::DeltaGoal>::SharedPtr delta_goal_srv_;
  rclcpp::Service<pj_moveit2_msgs::srv::FrameGoal>::SharedPtr frame_goal_srv_;
  rclcpp::Service<pj_moveit2_msgs::srv::SphericalGoal>::SharedPtr arc_goal_srv_;
  rclcpp::Service<pj_moveit2_msgs::srv::PreOrigin>::SharedPtr pre_origin_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr remove_tf_srv_;

  rclcpp::Service<pj_moveit2_msgs::srv::AddMesh>::SharedPtr add_mesh_srv_;
  rclcpp::Service<pj_moveit2_msgs::srv::AddBox>::SharedPtr add_box_srv_;
  rclcpp::Service<pj_moveit2_msgs::srv::AddCylinder>::SharedPtr add_cylinder_srv_;
  rclcpp::Service<pj_moveit2_msgs::srv::AddCone>::SharedPtr add_cone_srv_;
  rclcpp::Service<pj_moveit2_msgs::srv::AddSphere>::SharedPtr add_sphere_srv_;

  rclcpp::Service<pj_moveit2_msgs::srv::Object>::SharedPtr attach_obj_srv_;
  rclcpp::Service<pj_moveit2_msgs::srv::Object>::SharedPtr detach_obj_srv_;
  rclcpp::Service<pj_moveit2_msgs::srv::Object>::SharedPtr remove_obj_srv_;

  rclcpp::Service<pj_moveit2_msgs::srv::CheckObject>::SharedPtr check_object_srv_;
  rclcpp::Service<pj_moveit2_msgs::srv::CheckPlan>::SharedPtr check_plan_srv_;
  rclcpp::Service<pj_moveit2_msgs::srv::Object>::SharedPtr find_object_srv_;

  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr abort_goal_srv_;
  std::vector<rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr> move_to_srv_;

private:
  void init_publisher();
  void init_service();
  void init_moveto_service();

  std::vector<double> joint_sort(int number);

  void pose_goal_srv(
    const std::shared_ptr<pj_moveit2_msgs::srv::PoseGoal_Request> req,
    std::shared_ptr<pj_moveit2_msgs::srv::PoseGoal_Response> resp);

  void delta_joint_goal_srv(
    const std::shared_ptr<pj_moveit2_msgs::srv::JointGoal_Request> req,
    std::shared_ptr<pj_moveit2_msgs::srv::JointGoal_Response> resp);

  void delta_goal_srv(
    const std::shared_ptr<pj_moveit2_msgs::srv::DeltaGoal_Request> req,
    std::shared_ptr<pj_moveit2_msgs::srv::DeltaGoal_Response> resp);

  void frame_goal_srv(
    const std::shared_ptr<pj_moveit2_msgs::srv::FrameGoal_Request> req,
    std::shared_ptr<pj_moveit2_msgs::srv::FrameGoal_Response> resp);

  void arc_goal_srv(
    const std::shared_ptr<pj_moveit2_msgs::srv::SphericalGoal_Request> req,
    std::shared_ptr<pj_moveit2_msgs::srv::SphericalGoal_Response> resp);

  void add_mesh_srv(
    const std::shared_ptr<pj_moveit2_msgs::srv::AddMesh_Request> req,
    std::shared_ptr<pj_moveit2_msgs::srv::AddMesh_Response> resp);

  void add_box_srv(
    const std::shared_ptr<pj_moveit2_msgs::srv::AddBox_Request> req,
    std::shared_ptr<pj_moveit2_msgs::srv::AddBox_Response> resp);

  void add_cylinder_srv(
    const std::shared_ptr<pj_moveit2_msgs::srv::AddCylinder_Request> req,
    std::shared_ptr<pj_moveit2_msgs::srv::AddCylinder_Response> resp);

  void add_cone_srv(
    const std::shared_ptr<pj_moveit2_msgs::srv::AddCone_Request> req,
    std::shared_ptr<pj_moveit2_msgs::srv::AddCone_Response> resp);

  void add_sphere_srv(
    const std::shared_ptr<pj_moveit2_msgs::srv::AddSphere_Request> req,
    std::shared_ptr<pj_moveit2_msgs::srv::AddSphere_Response> resp);

  void attach_object_srv(
    const std::shared_ptr<pj_moveit2_msgs::srv::Object_Request> req,
    std::shared_ptr<pj_moveit2_msgs::srv::Object_Response> resp);

  void detach_object_srv(
    const std::shared_ptr<pj_moveit2_msgs::srv::Object_Request> req,
    std::shared_ptr<pj_moveit2_msgs::srv::Object_Response> resp);

  void remove_object_srv(
    const std::shared_ptr<pj_moveit2_msgs::srv::Object_Request> req,
    std::shared_ptr<pj_moveit2_msgs::srv::Object_Response> resp);

  void pre_origin_srv(
    const std::shared_ptr<pj_moveit2_msgs::srv::PreOrigin_Request> req,
    std::shared_ptr<pj_moveit2_msgs::srv::PreOrigin_Response> resp);

  void execute_goal_srv(
    const std::shared_ptr<std_srvs::srv::Trigger_Request> req,
    std::shared_ptr<std_srvs::srv::Trigger_Response> resp);

  void remove_tf_srv(
    const std::shared_ptr<std_srvs::srv::Trigger_Request> req,
    std::shared_ptr<std_srvs::srv::Trigger_Response> resp);

  void check_object_srv(
    const std::shared_ptr<pj_moveit2_msgs::srv::CheckObject_Request> req,
    std::shared_ptr<pj_moveit2_msgs::srv::CheckObject_Response> resp);

  void check_plan_srv(
    const std::shared_ptr<pj_moveit2_msgs::srv::CheckPlan_Request> req,
    std::shared_ptr<pj_moveit2_msgs::srv::CheckPlan_Response> resp);

  void abort_goal_srv(
    const std::shared_ptr<std_srvs::srv::Empty_Request> req,
    std::shared_ptr<std_srvs::srv::Empty_Response> resp);

  void find_object_srv(
    const std::shared_ptr<pj_moveit2_msgs::srv::Object_Request> req,
    std::shared_ptr<pj_moveit2_msgs::srv::Object_Response> resp);

public:
  PjMoveit2Adaptor(
    const rclcpp::Node::SharedPtr & node, std::string move_group_name, std::string base_frame,
    std::string ee_frame, std::string camera_frame, std::vector<std::string> attach_frame,
    double cart_step, int dof, std::string srdf_file, std::vector<std::string> search_objects,
    std::string mesh_folder);

  tf2_ros::Buffer buffer_;

  pj_moveit2_msgs::msg::SphericalCoord rectan_to_sphere_feedback(geometry_msgs::msg::Pose pose);
  geometry_msgs::msg::Pose sphere_to_rectan(pj_moveit2_msgs::msg::SphericalCoord sph);
  void update_tf(std::string target_frame);
  void forward_kinematics();
  void static_tf();
  bool joint_sort(std::vector<std::string> & msg);
  bool move_to(std::vector<double> msg, std::string str);
  bool pose_goal(geometry_msgs::msg::Pose pose);
  bool delta_joint_goal(std_msgs::msg::String joint_name, std_msgs::msg::Float64 delta_joint);
  bool delta_goal(geometry_msgs::msg::Point delta, std::string ref_frame, double frac);
  bool arc_goal(pj_moveit2_msgs::msg::SphericalCoord sph);
  bool frame_goal(
    std_msgs::msg::String frame_id, std_msgs::msg::Float64 offset_x,
    std_msgs::msg::Float64 offset_y, std_msgs::msg::Float64 offset_z,
    std_msgs::msg::Float64 offset_roll, std_msgs::msg::Float64 offset_pitch,
    std_msgs::msg::Float64 offset_yaw);
  bool add_mesh(
    std_msgs::msg::String ref_frame, std_msgs::msg::String mesh_name,
    geometry_msgs::msg::Pose pose);
  bool add_box(
    std_msgs::msg::String ref_frame, std_msgs::msg::String box_name, std_msgs::msg::Float64 size_x,
    std_msgs::msg::Float64 size_y, std_msgs::msg::Float64 size_z, geometry_msgs::msg::Pose pose);
  bool add_cylinder(
    std_msgs::msg::String ref_frame, std_msgs::msg::String cylinder_name,
    std_msgs::msg::Float64 height, std_msgs::msg::Float64 radius, geometry_msgs::msg::Pose pose);
  bool add_cone(
    std_msgs::msg::String ref_frame, std_msgs::msg::String cone_name, std_msgs::msg::Float64 height,
    std_msgs::msg::Float64 radius, geometry_msgs::msg::Pose pose);
  bool add_sphere(
    std_msgs::msg::String ref_frame, std_msgs::msg::String sphere_name,
    std_msgs::msg::Float64 radius, geometry_msgs::msg::Pose pose);
  bool attach_object(std_msgs::msg::String object_name);
  bool detach_object(std_msgs::msg::String object_name);
  void remove_object(std_msgs::msg::String object_name);
  bool pre_origin(std_msgs::msg::String object, std_msgs::msg::Float64 offset_x, std_msgs::msg::Float64 offset_y,
  std_msgs::msg::Float64 offset_z, std_msgs::msg::Float64 offset_roll,
  std_msgs::msg::Float64 offset_pitch, std_msgs::msg::Float64 offset_yaw);
  bool check_object();
  pj_moveit2_msgs::msg::CheckPlan check_plan(
    std_msgs::msg::Float64 threshold, std_msgs::msg::String joint_name);
  void abort_goal();
  void get_group_state(
    const pugi::xml_document & doc, const std::vector<GroupState> & group_state,
    const std::string & target_group);
  bool find_object(std::string object_selected);
};

}  // namespace pj_moveit2_adaptor

#endif  // PJ_MOVEIT2_ADAPTOR__PJ_MOVEIT2_ADAPTOR_HPP_


