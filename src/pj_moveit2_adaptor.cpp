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
#include <algorithm>
#include <pj_moveit2_adaptor/pj_moveit2_adaptor.hpp>
#include <memory>
#include <string>
#include <vector>

using namespace std::chrono_literals;

static const rclcpp::Logger LOGGER = rclcpp::get_logger("pj_moveit2_adaptor");
namespace pj_moveit2_adaptor
{
PjMoveit2Adaptor::PjMoveit2Adaptor(
  const rclcpp::Node::SharedPtr & node, std::string move_group_name, std::string base_frame,
  std::string ee_frame, std::string camera_frame, std::vector<std::string> attach_frame,
  double cart_step, int dof, std::string srdf_file, std::vector<std::string> search_objects,
  std::string meshes_pkg_name)
: move_group_node_(node),
  move_group_(node, move_group_name),
  base_frame_(base_frame),
  ee_frame_(ee_frame),
  camera_frame_(camera_frame),
  attach_frame_(attach_frame),
  rml_(new robot_model_loader::RobotModelLoader(move_group_node_, "robot_description")),
  kinematic_state_(new moveit::core::RobotState(rml_->getModel())),
  move_group_name_(move_group_name),
  buffer_(move_group_node_->get_clock()),
  cart_step_(cart_step),
  dof_(dof),
  srdf_file_(srdf_file),
  search_objects_(search_objects),
  meshes_pkg_name_(meshes_pkg_name)
{
  tfl_ = std::make_shared<tf2_ros::TransformListener>(buffer_);
  // print the name of the reference frame for this robot.
  RCLCPP_INFO(LOGGER, "Planning frame: %s", move_group_.getPlanningFrame().c_str());

  // print the name of the end-effector link for this group.
  move_group_.setEndEffectorLink(ee_frame_);
  RCLCPP_INFO(LOGGER, "End effector link: %s", move_group_.getEndEffectorLink().c_str());

  // get a list of all the groups in the robot:
  for (int i = 0; i < move_group_.getJointModelGroupNames().size(); i++) {
    RCLCPP_INFO(
      LOGGER, "Available Planning Groups[%d]: %s", i + 1,
      move_group_.getJointModelGroupNames().at(i).c_str());
  }

  init_publisher();
  init_service();

  planning_scene_monitor_ = std::make_shared<planning_scene_monitor::PlanningSceneMonitor>(
    move_group_node_, "robot_description", "planning_scene_monitor");
  planning_scene_monitor_->startStateMonitor("/joint_states");
  planning_scene_monitor_->startSceneMonitor(
    planning_scene_monitor::PlanningSceneMonitor::DEFAULT_PLANNING_SCENE_TOPIC);
  planning_scene_monitor_->setPlanningScenePublishingFrequency(25);
  planning_scene_monitor_->getStateMonitor()->enableCopyDynamics(true);
  planning_scene_monitor_->startPublishingPlanningScene(
    planning_scene_monitor::PlanningSceneMonitor::UPDATE_SCENE,
    std::string(move_group_node_->get_fully_qualified_name()) + "/publish_planning_scene");
  planning_scene_monitor_->requestPlanningSceneState();

  if (!planning_scene_monitor_->getStateMonitor()->waitForCompleteState(move_group_name_, 10.0)) {
    RCLCPP_ERROR(LOGGER, "Timeout waiting for current state");
    return;
  }
  current_state_ = planning_scene_monitor_->getStateMonitor()->getCurrentState();
  joint_model_group_ = current_state_->getJointModelGroup(move_group_name_);
  if (joint_model_group_ == nullptr) {
    RCLCPP_ERROR(LOGGER, "Invalid move group name: %s ", move_group_name_.c_str());
    throw std::runtime_error("Invalid move group name");
  }
  planning_scene_monitor_->getStateMonitor()->getCurrentState()->copyJointGroupPositions(
    joint_model_group_, joint_group_positions_);
  joint_state_name_ = joint_model_group_->getActiveJointModelNames();
  for (int i = 0; i < joint_state_name_.size(); i++) {
    RCLCPP_INFO(
      LOGGER, "Joint %s position: %f", joint_state_name_[i].c_str(), joint_group_positions_[i]);
  }

  timer_fw_ = move_group_node_->create_wall_timer(
    std::chrono::milliseconds(100), std::bind(&PjMoveit2Adaptor::forward_kinematics, this));

  mj_name_ = move_group_.getJointNames();
  result_ = doc_.load_string(srdf_file_.data());
  get_group_state(doc_, group_states_, move_group_name_);
  init_moveto_service();
}

void PjMoveit2Adaptor::init_publisher()
{
  fw_pubs_ = move_group_node_->create_publisher<geometry_msgs::msg::TransformStamped>(
    "pj_moveit2_adaptor/current_pose", 100);

  level_pubs_ = move_group_node_->create_publisher<std_msgs::msg::Int64>(
    "/pj_moveit2_adaptor/level_command", 1);
}

void PjMoveit2Adaptor::init_service()
{
  pose_goal_srv_ = move_group_node_->create_service<pj_moveit2_msgs::srv::PoseGoal>(
    "/pj_moveit2_adaptor/pose_goal",
    std::bind(
      &PjMoveit2Adaptor::pose_goal_srv, this, std::placeholders::_1, std::placeholders::_2));

  delta_joint_goal_srv_ = move_group_node_->create_service<pj_moveit2_msgs::srv::JointGoal>(
    "/pj_moveit2_adaptor/delta_joint_goal", std::bind(
                                               &PjMoveit2Adaptor::delta_joint_goal_srv, this,
                                               std::placeholders::_1, std::placeholders::_2));

  delta_goal_srv_ = move_group_node_->create_service<pj_moveit2_msgs::srv::DeltaGoal>(
    "/pj_moveit2_adaptor/delta_goal",
    std::bind(
      &PjMoveit2Adaptor::delta_goal_srv, this, std::placeholders::_1, std::placeholders::_2));

  execute_goal_srv_ = move_group_node_->create_service<std_srvs::srv::Trigger>(
    "/pj_moveit2_adaptor/execute_goal",
    std::bind(
      &PjMoveit2Adaptor::execute_goal_srv, this, std::placeholders::_1, std::placeholders::_2));

  add_mesh_srv_ = move_group_node_->create_service<pj_moveit2_msgs::srv::AddMesh>(
    "/pj_moveit2_adaptor/add_mesh",
    std::bind(
      &PjMoveit2Adaptor::add_mesh_srv, this, std::placeholders::_1, std::placeholders::_2));

  add_cylinder_srv_ = move_group_node_->create_service<pj_moveit2_msgs::srv::AddCylinder>(
    "/pj_moveit2_adaptor/add_cylinder",
    std::bind(
      &PjMoveit2Adaptor::add_cylinder_srv, this, std::placeholders::_1, std::placeholders::_2));

  add_box_srv_ = move_group_node_->create_service<pj_moveit2_msgs::srv::AddBox>(
    "/pj_moveit2_adaptor/add_box",
    std::bind(&PjMoveit2Adaptor::add_box_srv, this, std::placeholders::_1, std::placeholders::_2));

  add_cone_srv_ = move_group_node_->create_service<pj_moveit2_msgs::srv::AddCone>(
    "/pj_moveit2_adaptor/add_cone",
    std::bind(
      &PjMoveit2Adaptor::add_cone_srv, this, std::placeholders::_1, std::placeholders::_2));

  add_sphere_srv_ = move_group_node_->create_service<pj_moveit2_msgs::srv::AddSphere>(
    "/pj_moveit2_adaptor/add_sphere",
    std::bind(
      &PjMoveit2Adaptor::add_sphere_srv, this, std::placeholders::_1, std::placeholders::_2));

  attach_obj_srv_ = move_group_node_->create_service<pj_moveit2_msgs::srv::Object>(
    "/pj_moveit2_adaptor/attach_obj",
    std::bind(
      &PjMoveit2Adaptor::attach_object_srv, this, std::placeholders::_1, std::placeholders::_2));

  detach_obj_srv_ = move_group_node_->create_service<pj_moveit2_msgs::srv::Object>(
    "/pj_moveit2_adaptor/detach_obj",
    std::bind(
      &PjMoveit2Adaptor::detach_object_srv, this, std::placeholders::_1, std::placeholders::_2));

  remove_obj_srv_ = move_group_node_->create_service<pj_moveit2_msgs::srv::Object>(
    "/pj_moveit2_adaptor/remove_obj",
    std::bind(
      &PjMoveit2Adaptor::remove_object_srv, this, std::placeholders::_1, std::placeholders::_2));

  frame_goal_srv_ = move_group_node_->create_service<pj_moveit2_msgs::srv::FrameGoal>(
    "pj_moveit2_adaptor/frame_goal",
    std::bind(
      &PjMoveit2Adaptor::frame_goal_srv, this, std::placeholders::_1, std::placeholders::_2));

  arc_goal_srv_ = move_group_node_->create_service<pj_moveit2_msgs::srv::SphericalGoal>(
    "/pj_moveit2_adaptor/arc_goal",
    std::bind(
      &PjMoveit2Adaptor::arc_goal_srv, this, std::placeholders::_1, std::placeholders::_2));

  pre_origin_srv_ = move_group_node_->create_service<pj_moveit2_msgs::srv::PreOrigin>(
    "/pj_moveit2_adaptor/prepare_origin",
    std::bind(
      &PjMoveit2Adaptor::pre_origin_srv, this, std::placeholders::_1, std::placeholders::_2));

  remove_tf_srv_ = move_group_node_->create_service<std_srvs::srv::Trigger>(
    "/pj_moveit2_adaptor/remove_tf",
    std::bind(
      &PjMoveit2Adaptor::remove_tf_srv, this, std::placeholders::_1, std::placeholders::_2));

  check_object_srv_ = move_group_node_->create_service<pj_moveit2_msgs::srv::CheckObject>(
    "/pj_moveit2_adaptor/check_object",
    std::bind(
      &PjMoveit2Adaptor::check_object_srv, this, std::placeholders::_1, std::placeholders::_2));

  check_plan_srv_ = move_group_node_->create_service<pj_moveit2_msgs::srv::CheckPlan>(
    "/pj_moveit2_adaptor/check_plan",
    std::bind(
      &PjMoveit2Adaptor::check_plan_srv, this, std::placeholders::_1, std::placeholders::_2));

  abort_goal_srv_ = move_group_node_->create_service<std_srvs::srv::Empty>(
    "/pj_moveit2_adaptor/abort_goal",
    std::bind(
      &PjMoveit2Adaptor::abort_goal_srv, this, std::placeholders::_1, std::placeholders::_2));

  find_object_srv_ = move_group_node_->create_service<pj_moveit2_msgs::srv::Object>(
    "/pj_moveit2_adaptor/find_object",
    std::bind(
      &PjMoveit2Adaptor::find_object_srv, this, std::placeholders::_1, std::placeholders::_2));
}

void PjMoveit2Adaptor::init_moveto_service()
{
  for (int i = 0; i < group_states_.size(); i++) {
    std::string service_name = "/pj_moveit2_adaptor/" + group_states_[i].name_;

    // Create a handler function for each service
    auto service_handler = [=](
                             const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
                             std::shared_ptr<std_srvs::srv::Trigger::Response> resp) {
      // for (int i = 0; i < joint_sort_.size(); i++)
      // {
      //   std::cout << "joint sort " << i+1 << ": " << joint_sort_.at(i) << std::endl;
      // }
      success_ = move_to(joint_sort(i), group_states_[i].name_);
      if (success_) {
        resp->success = true;
        resp->message = group_states_[i].name_ + "success";
      } else {
        resp->success = false;
        resp->message = group_states_[i].name_ + "failed";
      }
    };

    move_to_srv_.push_back(
      move_group_node_->create_service<std_srvs::srv::Trigger>(service_name, service_handler));
  }
}

std::vector<double> PjMoveit2Adaptor::joint_sort(int number)
{
  std::vector<double> sort_j;
  for (auto i : mj_name_) {
    for (auto j : group_states_[number].joint_values_) {
      if (i == j.first) {
        sort_j.push_back(j.second);
      }
    }
  }
  return sort_j;
}

bool PjMoveit2Adaptor::move_to(std::vector<double> msg, std::string str)
{
  RCLCPP_INFO(LOGGER, "Move to %s", str.c_str());

  for (int i = 0; i < dof_; i++) {
    joint_group_positions_.at(i) = msg.at(i);
  }
  move_group_.setPlanningTime(10.0);
  move_group_.setJointValueTarget(joint_group_positions_);
  move_group_.setMaxVelocityScalingFactor(POSE_VEL_SCALE_FAC);
  move_group_.setMaxAccelerationScalingFactor(POSE_ACC_SCALE_FAC);

  std_msgs::msg::Int64 level;
  level.data = 0;

  success_ = (move_group_.plan(my_plan_) == moveit::planning_interface::MoveItErrorCode::SUCCESS);
  if (success_) {
    level_pubs_->publish(level);
    RCLCPP_INFO(LOGGER, "Move to %s successed", str.c_str());
    return true;
  } else {
    RCLCPP_ERROR(LOGGER, "Move to %s failed", str.c_str());
    return false;
  }
}

bool PjMoveit2Adaptor::frame_goal(
  std_msgs::msg::String frame_id, std_msgs::msg::Float64 offset_x, std_msgs::msg::Float64 offset_y,
  std_msgs::msg::Float64 offset_z, std_msgs::msg::Float64 offset_roll,
  std_msgs::msg::Float64 offset_pitch, std_msgs::msg::Float64 offset_yaw)
{
  // // Planning with Path Constraints
  // move_group_.clearPathConstraints();
  // moveit_msgs::msg::OrientationConstraint ocm;
  // ocm.link_name = ee_frame_;
  // ocm.header.frame_id = frame_id.data;
  // ocm.absolute_x_axis_tolerance = 1.6;
  // ocm.absolute_y_axis_tolerance = 1.6;
  // ocm.absolute_z_axis_tolerance = 3.14;
  // ocm.weight = 1.0;

  // moveit_msgs::msg::Constraints test_constraints;
  // test_constraints.orientation_constraints.push_back(ocm);
  // move_group_.setPathConstraints(test_constraints);

  tf2::Quaternion q;
  q.setRPY(offset_roll.data, offset_pitch.data, offset_yaw.data);
  move_group_.setPoseReferenceFrame(frame_id.data);
  target_pose_.position.x = offset_x.data;
  target_pose_.position.y = offset_y.data;
  target_pose_.position.z = offset_z.data;
  target_pose_.orientation.x = q.x();
  target_pose_.orientation.y = q.y();
  target_pose_.orientation.z = q.z();
  target_pose_.orientation.w = q.w();
  move_group_.setPoseTarget(target_pose_);

  move_group_.setPlanningTime(10.0);
  move_group_.setMaxVelocityScalingFactor(POSE_VEL_SCALE_FAC);
  move_group_.setMaxAccelerationScalingFactor(POSE_ACC_SCALE_FAC);
  success_ = (move_group_.plan(my_plan_) == moveit::planning_interface::MoveItErrorCode::SUCCESS);
  if (success_) {
    RCLCPP_INFO(LOGGER, "Frame goal : %s", success_ ? "SUCCESS" : "FAILED");
    return true;
  } else {
    RCLCPP_ERROR(LOGGER, "Frame goal : %s", success_ ? "SUCCESS" : "FAILED");
    return false;
  }
}

void PjMoveit2Adaptor::frame_goal_srv(
  const std::shared_ptr<pj_moveit2_msgs::srv::FrameGoal_Request> req,
  std::shared_ptr<pj_moveit2_msgs::srv::FrameGoal_Response> resp)
{
  success_ = frame_goal(
    req->frame_id, req->offset_x, req->offset_y, req->offset_z, req->offset_roll, req->offset_pitch,
    req->offset_yaw);
  if (success_) {
    resp->success = true;
    resp->message = "Frame goal success";
  } else {
    resp->success = false;
    resp->message = "Frame goal failed";
  }
}

bool PjMoveit2Adaptor::attach_object(std_msgs::msg::String object_name)
{
  std::vector<std::string> touch_links;
  touch_links.push_back(attach_frame_.at(0));
  touch_links.push_back(attach_frame_.at(1));
  touch_links.push_back(attach_frame_.at(2));
  success_ = move_group_.attachObject(object_name.data, ee_frame_, touch_links);
  if (success_) {
    remove_object(object_name);
    return true;
  } else {
    return false;
  }
}

void PjMoveit2Adaptor::attach_object_srv(
  const std::shared_ptr<pj_moveit2_msgs::srv::Object_Request> req,
  std::shared_ptr<pj_moveit2_msgs::srv::Object_Response> resp)
{
  resp->success = attach_object(req->object_name);
  if (resp->success) {
    resp->message = "Success to attach " + req->object_name.data;
  } else {
    resp->message = "Fail to attach " + req->object_name.data;
  }
}

bool PjMoveit2Adaptor::detach_object(std_msgs::msg::String object_name)
{
  return move_group_.detachObject(object_name.data);
}

void PjMoveit2Adaptor::detach_object_srv(
  const std::shared_ptr<pj_moveit2_msgs::srv::Object_Request> req,
  std::shared_ptr<pj_moveit2_msgs::srv::Object_Response> resp)
{
  resp->success = detach_object(req->object_name);
  if (resp->success) {
    resp->message = "Success to detach " + req->object_name.data;
  } else {
    resp->message = "Fail to detach " + req->object_name.data;
  }
}

void PjMoveit2Adaptor::remove_object(std_msgs::msg::String object_name)
{
  std::vector<std::string> object_ids;
  object_ids.push_back(object_name.data);
  planning_scene_interface_.removeCollisionObjects(object_ids);
}

void PjMoveit2Adaptor::remove_object_srv(
  const std::shared_ptr<pj_moveit2_msgs::srv::Object_Request> req,
  std::shared_ptr<pj_moveit2_msgs::srv::Object_Response> resp)
{
  remove_object(req->object_name);
  resp->success = true;
  resp->message = "Success to remove " + req->object_name.data;
}

bool PjMoveit2Adaptor::add_mesh(
  std_msgs::msg::String ref_frame, std_msgs::msg::String mesh_name, geometry_msgs::msg::Pose pose)
{
  moveit_msgs::msg::AttachedCollisionObject attached_object;
  std::vector<moveit_msgs::msg::CollisionObject> collision_objects;
  attached_object.link_name = attach_frame_.at(0);
  attached_object.touch_links.push_back(attach_frame_.at(1));
  attached_object.touch_links.push_back(attach_frame_.at(2));
  attached_object.object.header.frame_id = ref_frame.data;
  attached_object.object.id = mesh_name.data;

  geometry_msgs::msg::Pose obj_pose;
  obj_pose.position.x = pose.position.x;
  obj_pose.position.y = pose.position.y;
  obj_pose.position.z = pose.position.z;
  obj_pose.orientation.x = pose.orientation.x;
  obj_pose.orientation.y = pose.orientation.y;
  obj_pose.orientation.z = pose.orientation.z;
  obj_pose.orientation.w = pose.orientation.w;

  shapes::Mesh * m = shapes::createMeshFromResource(
    "package://" + meshes_pkg_name_ + "/meshes/" + mesh_name.data + ".stl");
  shape_msgs::msg::Mesh mesh;

  shapes::ShapeMsg mesh_msg;
  shapes::constructMsgFromShape(m, mesh_msg);
  mesh = boost::get<shape_msgs::msg::Mesh>(mesh_msg);

  attached_object.object.meshes.push_back(mesh);
  attached_object.object.mesh_poses.push_back(obj_pose);

  attached_object.object.operation = attached_object.object.ADD;

  collision_objects.push_back(attached_object.object);
  return planning_scene_interface_.applyCollisionObjects(collision_objects);
}

void PjMoveit2Adaptor::add_mesh_srv(
  const std::shared_ptr<pj_moveit2_msgs::srv::AddMesh_Request> req,
  std::shared_ptr<pj_moveit2_msgs::srv::AddMesh_Response> resp)
{
  success_ = add_mesh(req->ref_frame, req->mesh_name, req->pose);
  if (success_) {
    resp->success = true;
    resp->message = "Add mesh successed";
  } else {
    resp->success = false;
    resp->message = "Add mesh failed";
  }
}

bool PjMoveit2Adaptor::add_box(
  std_msgs::msg::String ref_frame, std_msgs::msg::String box_name, std_msgs::msg::Float64 size_x,
  std_msgs::msg::Float64 size_y, std_msgs::msg::Float64 size_z, geometry_msgs::msg::Pose pose)
{
  moveit_msgs::msg::AttachedCollisionObject attached_object;
  std::vector<moveit_msgs::msg::CollisionObject> collision_objects;
  attached_object.link_name = attach_frame_.at(0);
  attached_object.touch_links.push_back(attach_frame_.at(1));
  attached_object.touch_links.push_back(attach_frame_.at(2));
  attached_object.object.header.frame_id = ref_frame.data;
  attached_object.object.id = box_name.data;

  geometry_msgs::msg::Pose obj_pose;
  obj_pose.position.x = pose.position.x;
  obj_pose.position.y = pose.position.y;
  obj_pose.position.z = pose.position.z;
  obj_pose.orientation.x = pose.orientation.x;
  obj_pose.orientation.y = pose.orientation.y;
  obj_pose.orientation.z = pose.orientation.z;
  obj_pose.orientation.w = pose.orientation.w;

  shape_msgs::msg::SolidPrimitive primitive;
  primitive.type = primitive.BOX;
  primitive.dimensions.resize(3);
  primitive.dimensions[0] = size_x.data;
  primitive.dimensions[1] = size_y.data;
  primitive.dimensions[2] = size_z.data;

  attached_object.object.primitives.push_back(primitive);
  attached_object.object.primitive_poses.push_back(obj_pose);

  attached_object.object.operation = attached_object.object.ADD;

  collision_objects.push_back(attached_object.object);
  return planning_scene_interface_.applyCollisionObjects(collision_objects);
}

void PjMoveit2Adaptor::add_box_srv(
  const std::shared_ptr<pj_moveit2_msgs::srv::AddBox_Request> req,
  std::shared_ptr<pj_moveit2_msgs::srv::AddBox_Response> resp)
{
  success_ =
    add_box(req->ref_frame, req->box_name, req->size_x, req->size_y, req->size_z, req->pose);
  if (success_) {
    resp->success = true;
    resp->message = "Add box success";
  } else {
    resp->success = false;
    resp->message = "Add box failed";
  }
}

bool PjMoveit2Adaptor::add_cylinder(
  std_msgs::msg::String ref_frame, std_msgs::msg::String cylinder_name,
  std_msgs::msg::Float64 height, std_msgs::msg::Float64 radius, geometry_msgs::msg::Pose pose)
{
  moveit_msgs::msg::AttachedCollisionObject attached_object;
  std::vector<moveit_msgs::msg::CollisionObject> collision_objects;
  attached_object.link_name = attach_frame_.at(0);
  attached_object.touch_links.push_back(attach_frame_.at(1));
  attached_object.touch_links.push_back(attach_frame_.at(2));
  attached_object.object.header.frame_id = ref_frame.data;
  attached_object.object.id = cylinder_name.data;

  geometry_msgs::msg::Pose obj_pose;
  obj_pose.position.x = pose.position.x;
  obj_pose.position.y = pose.position.y;
  obj_pose.position.z = pose.position.z;
  obj_pose.orientation.x = pose.orientation.x;
  obj_pose.orientation.y = pose.orientation.y;
  obj_pose.orientation.z = pose.orientation.z;
  obj_pose.orientation.w = pose.orientation.w;

  shape_msgs::msg::SolidPrimitive primitive;
  primitive.type = primitive.CYLINDER;
  primitive.dimensions.resize(2);
  primitive.dimensions[0] = height.data;
  primitive.dimensions[1] = radius.data;

  attached_object.object.primitives.push_back(primitive);
  attached_object.object.primitive_poses.push_back(obj_pose);

  attached_object.object.operation = attached_object.object.ADD;

  collision_objects.push_back(attached_object.object);
  return planning_scene_interface_.applyCollisionObjects(collision_objects);
}

void PjMoveit2Adaptor::add_cylinder_srv(
  const std::shared_ptr<pj_moveit2_msgs::srv::AddCylinder_Request> req,
  std::shared_ptr<pj_moveit2_msgs::srv::AddCylinder_Response> resp)
{
  success_ = add_cylinder(req->ref_frame, req->cylinder_name, req->height, req->radius, req->pose);
  if (success_) {
    resp->success = true;
    resp->message = "Add cylinder success";
  } else {
    resp->success = false;
    resp->message = "Add cylinder failed";
  }
}

bool PjMoveit2Adaptor::add_cone(
  std_msgs::msg::String ref_frame, std_msgs::msg::String cone_name, std_msgs::msg::Float64 height,
  std_msgs::msg::Float64 radius, geometry_msgs::msg::Pose pose)
{
  moveit_msgs::msg::AttachedCollisionObject attached_object;
  std::vector<moveit_msgs::msg::CollisionObject> collision_objects;
  attached_object.link_name = attach_frame_.at(0);
  attached_object.touch_links.push_back(attach_frame_.at(1));
  attached_object.touch_links.push_back(attach_frame_.at(2));
  attached_object.object.header.frame_id = ref_frame.data;
  attached_object.object.id = cone_name.data;

  geometry_msgs::msg::Pose obj_pose;
  obj_pose.position.x = pose.position.x;
  obj_pose.position.y = pose.position.y;
  obj_pose.position.z = pose.position.z;
  obj_pose.orientation.x = pose.orientation.x;
  obj_pose.orientation.y = pose.orientation.y;
  obj_pose.orientation.z = pose.orientation.z;
  obj_pose.orientation.w = pose.orientation.w;

  shape_msgs::msg::SolidPrimitive primitive;
  primitive.type = primitive.CONE;
  primitive.dimensions.resize(2);
  primitive.dimensions[0] = height.data;
  primitive.dimensions[1] = radius.data;

  attached_object.object.primitives.push_back(primitive);
  attached_object.object.primitive_poses.push_back(obj_pose);

  attached_object.object.operation = attached_object.object.ADD;

  collision_objects.push_back(attached_object.object);
  return planning_scene_interface_.applyCollisionObjects(collision_objects);
}

void PjMoveit2Adaptor::add_cone_srv(
  const std::shared_ptr<pj_moveit2_msgs::srv::AddCone_Request> req,
  std::shared_ptr<pj_moveit2_msgs::srv::AddCone_Response> resp)
{
  success_ = add_cone(req->ref_frame, req->cone_name, req->height, req->radius, req->pose);
  if (success_) {
    resp->success = true;
    resp->message = "Add cone success";
  } else {
    resp->success = false;
    resp->message = "Add cone failed";
  }
}

bool PjMoveit2Adaptor::add_sphere(
  std_msgs::msg::String ref_frame, std_msgs::msg::String sphere_name, std_msgs::msg::Float64 radius,
  geometry_msgs::msg::Pose pose)
{
  moveit_msgs::msg::AttachedCollisionObject attached_object;
  std::vector<moveit_msgs::msg::CollisionObject> collision_objects;
  attached_object.link_name = attach_frame_.at(0);
  attached_object.touch_links.push_back(attach_frame_.at(1));
  attached_object.touch_links.push_back(attach_frame_.at(2));
  attached_object.object.header.frame_id = ref_frame.data;
  attached_object.object.id = sphere_name.data;

  geometry_msgs::msg::Pose obj_pose;
  obj_pose.position.x = pose.position.x;
  obj_pose.position.y = pose.position.y;
  obj_pose.position.z = pose.position.z;
  obj_pose.orientation.x = pose.orientation.x;
  obj_pose.orientation.y = pose.orientation.y;
  obj_pose.orientation.z = pose.orientation.z;
  obj_pose.orientation.w = pose.orientation.w;

  shape_msgs::msg::SolidPrimitive primitive;
  primitive.type = primitive.SPHERE;
  primitive.dimensions.resize(1);
  primitive.dimensions[0] = radius.data;

  attached_object.object.primitives.push_back(primitive);
  attached_object.object.primitive_poses.push_back(obj_pose);

  attached_object.object.operation = attached_object.object.ADD;

  collision_objects.push_back(attached_object.object);
  return planning_scene_interface_.applyCollisionObjects(collision_objects);
}

void PjMoveit2Adaptor::add_sphere_srv(
  const std::shared_ptr<pj_moveit2_msgs::srv::AddSphere_Request> req,
  std::shared_ptr<pj_moveit2_msgs::srv::AddSphere_Response> resp)
{
  success_ = add_sphere(req->ref_frame, req->sphere_name, req->radius, req->pose);
  if (success_) {
    resp->success = true;
    resp->message = "Add sphere success";
  } else {
    resp->success = false;
    resp->message = "Add sphere failed";
  }
}

pj_moveit2_msgs::msg::SphericalCoord PjMoveit2Adaptor::rectan_to_sphere_feedback(
  geometry_msgs::msg::Pose pose)
{
  pj_moveit2_msgs::msg::SphericalCoord msg;
  msg.radius.data = sqrt(
    (pose.position.x * pose.position.x) + (pose.position.y * pose.position.y) +
    (pose.position.z * pose.position.z));
  msg.theta.data = atan2(pose.position.y, pose.position.x);
  msg.phi.data = acos(pose.position.z / msg.radius.data);
  return msg;
}

geometry_msgs::msg::Pose PjMoveit2Adaptor::sphere_to_rectan(
  pj_moveit2_msgs::msg::SphericalCoord sph)
{
  geometry_msgs::msg::Pose msg;
  tf2::Quaternion q;
  q.setRPY(0.0, sph.phi.data, sph.theta.data);
  msg.position.x = sph.radius.data * sin(sph.phi.data) * cos(sph.theta.data);
  msg.position.y = sph.radius.data * sin(sph.phi.data) * sin(sph.theta.data);
  msg.position.z = sph.radius.data * cos(sph.phi.data);
  msg.orientation.x = q.x();
  msg.orientation.y = q.y();
  msg.orientation.z = q.z();
  msg.orientation.w = q.w();
  return msg;
}

void PjMoveit2Adaptor::forward_kinematics()
{
  try {
    fw_ = buffer_.lookupTransform(base_frame_, ee_frame_, rclcpp::Time(0), rclcpp::Duration(3, 0));
    cur_p_.position.x = fw_.transform.translation.x;
    cur_p_.position.y = fw_.transform.translation.y;
    cur_p_.position.z = fw_.transform.translation.z;
    cur_p_.orientation.x = fw_.transform.rotation.x;
    cur_p_.orientation.y = fw_.transform.rotation.y;
    cur_p_.orientation.z = fw_.transform.rotation.z;
    cur_p_.orientation.w = fw_.transform.rotation.w;
  } catch (tf2::TransformException & e) {
    RCLCPP_WARN(LOGGER, "%s", e.what());
  }
  fw_pubs_->publish(fw_);
}

void PjMoveit2Adaptor::static_tf()
{
  tf2_ros::StaticTransformBroadcaster st(move_group_node_);
  geometry_msgs::msg::TransformStamped static_trans;
  tf2::Quaternion q_orig, q_rot, q_new;
  static_trans.header.stamp = move_group_node_->get_clock()->now();
  static_trans.header.frame_id = base_frame_;
  static_trans.child_frame_id = "origin";
  static_trans.transform.translation.x = current_tran_.transform.translation.x;
  static_trans.transform.translation.y = current_tran_.transform.translation.y;
  static_trans.transform.translation.z = current_tran_.transform.translation.z;
  // Get the original orientation of 'commanded_pose'
  tf2::convert(current_tran_.transform.rotation, q_orig);
  double r = 0.0, p = -M_PI_2, y = 0.0;
  r = r + roll_;
  p = p + pitch_;
  y = y + yaw_;
  q_rot.setRPY(r, p, y);

  q_new = q_orig * q_rot;  // Calculate the new orientation
  q_new.normalize();
  tf2::convert(q_new, static_trans.transform.rotation);
  st.sendTransform(static_trans);
}

bool PjMoveit2Adaptor::pre_origin(
  std_msgs::msg::String object, std_msgs::msg::Float64 offset_x, std_msgs::msg::Float64 offset_y,
  std_msgs::msg::Float64 offset_z, std_msgs::msg::Float64 offset_roll,
  std_msgs::msg::Float64 offset_pitch, std_msgs::msg::Float64 offset_yaw)
{
  try {
    RCLCPP_INFO(LOGGER, "in loop");
    current_tran_ =
      buffer_.lookupTransform(base_frame_, object.data, rclcpp::Time(0), rclcpp::Duration(3, 0));

    current_tran_.transform.translation.x += offset_x.data;
    current_tran_.transform.translation.y += offset_y.data;
    current_tran_.transform.translation.z += offset_z.data;
    roll_ = offset_roll.data;
    pitch_ = offset_pitch.data;
    yaw_ = offset_yaw.data;

    static_tf_ = move_group_node_->create_wall_timer(
      std::chrono::milliseconds(1000), std::bind(&PjMoveit2Adaptor::static_tf, this));
    std::this_thread::sleep_for(1s);
    if (static_tf_->is_ready()) {
      return true;
    } else {
      return false;
    }
  } catch (tf2::TransformException & e) {
    RCLCPP_WARN(LOGGER, "%s", e.what());
    RCLCPP_INFO(LOGGER, "no frame id match !!!!");
    return false;
  }
}

bool PjMoveit2Adaptor::check_object()
{
  RCLCPP_INFO(LOGGER, "Check object");
  int count = 0;
  for (auto & obj : search_objects_) {
    RCLCPP_INFO(LOGGER, "Database object found: %s", obj.c_str());
    try {
      buffer_.lookupTransform(obj, base_frame_, rclcpp::Time(0));
      obj_name_.data += obj.c_str();
      obj_name_.data += " ";
      obj_num_.push_back(obj);
      count++;
    } catch (const std::exception & e) {
      std::cerr << e.what() << '\n';
    }
  }
  if (count == 0) {
    return false;
  }
  return true;
}

void PjMoveit2Adaptor::check_object_srv(
  const std::shared_ptr<pj_moveit2_msgs::srv::CheckObject_Request> req,
  std::shared_ptr<pj_moveit2_msgs::srv::CheckObject_Response> resp)
{
  obj_name_.data.clear();
  obj_num_.clear();
  success_ = check_object();
  if (success_) {
    resp->success = true;
    resp->message = obj_name_.data;
    resp->number = obj_num_;
  } else {
    resp->success = false;
    resp->message = obj_name_.data;
    resp->number = obj_num_;
  }
}

bool PjMoveit2Adaptor::find_object(std::string object_selected)
{
  RCLCPP_INFO(LOGGER, "Find object: %s", object_selected.c_str());
  for (auto & obj : search_objects_) {
    if (object_selected == obj) {
      try {
        buffer_.lookupTransform(object_selected, base_frame_, rclcpp::Time(0));
        return true;
      } catch (const std::exception & e) {
        std::cerr << e.what() << '\n';
        return false;
      }
    }
  }
  return false;
}

void PjMoveit2Adaptor::find_object_srv(
  const std::shared_ptr<pj_moveit2_msgs::srv::Object_Request> req,
  std::shared_ptr<pj_moveit2_msgs::srv::Object_Response> resp)
{
  success_ = find_object(req->object_name.data);
  if (success_) {
    resp->success = true;
    resp->message = "Found object name: " + req->object_name.data;
  } else {
    resp->success = false;
    resp->message = "Object name: " + req->object_name.data + " not found";
  }
}

void PjMoveit2Adaptor::pre_origin_srv(
  const std::shared_ptr<pj_moveit2_msgs::srv::PreOrigin_Request> req,
  std::shared_ptr<pj_moveit2_msgs::srv::PreOrigin_Response> resp)
{
  success_ = pre_origin(
    req->frame_id, req->offset_x, req->offset_y, req->offset_z, req->offset_roll, req->offset_pitch,
    req->offset_yaw);
  if (success_) {
    resp->success = true;
    resp->message = "Pre ball valve success";
  } else {
    resp->success = false;
    resp->message = "Pre ball valve failed";
  }
}

void PjMoveit2Adaptor::remove_tf_srv(
  const std::shared_ptr<std_srvs::srv::Trigger_Request> req,
  std::shared_ptr<std_srvs::srv::Trigger_Response> resp)
{
  static_tf_->cancel();
  if (static_tf_->is_canceled()) {
    resp->success = true;
    resp->message = "Static tf is cancled";
  } else {
    resp->success = false;
    resp->message = "Can not cancle static tf";
  }
}

bool PjMoveit2Adaptor::arc_goal(pj_moveit2_msgs::msg::SphericalCoord sph)
{
  int num = 100;
  std::vector<geometry_msgs::msg::Pose> waypoints;
  pj_moveit2_msgs::msg::SphericalCoord sphere;
  geometry_msgs::msg::Pose target;
  update_tf(sph.frame_id.data);
  target = update_p_;
  // waypoints.push_back(target);
  sphere = rectan_to_sphere_feedback(target);
  RCLCPP_INFO(
    LOGGER, "before radius: %f theta: %f phi: %f", sphere.radius, sphere.theta, sphere.phi);
  for (int i = 0; i < num; i++) {
    sphere.radius.data += sph.radius.data / num;
    sphere.theta.data += sph.theta.data / num;
    sphere.phi.data += sph.phi.data / num;
    target = sphere_to_rectan(sphere);
    waypoints.push_back(target);
  }
  RCLCPP_INFO(
    LOGGER, "after radius: %f theta: %f phi: %f", sphere.radius, sphere.theta, sphere.phi);
  const double jump_threshold = 0.0;
  move_group_.setPoseReferenceFrame(sph.frame_id.data);
  move_group_.setPlanningTime(10.0);
  move_group_.setMaxVelocityScalingFactor(DEL_VEL_SCALE_FAC);
  move_group_.setMaxAccelerationScalingFactor(DEL_ACC_SCALE_FAC);
  double fraction =
    move_group_.computeCartesianPath(waypoints, 0.01, jump_threshold, my_plan_.trajectory_);
  if (fraction) {
    RCLCPP_INFO(LOGGER, "Spherical path %.2f%% acheived", fraction * 100);
    return true;
  } else {
    RCLCPP_ERROR(LOGGER, "Spherical path %.2f%% failed", fraction * 100);
    return false;
  }
}

void PjMoveit2Adaptor::arc_goal_srv(
  const std::shared_ptr<pj_moveit2_msgs::srv::SphericalGoal_Request> req,
  std::shared_ptr<pj_moveit2_msgs::srv::SphericalGoal_Response> resp)
{
  success_ = arc_goal(req->sph);
  if (success_) {
    resp->success = true;
    resp->message = "Arc goal success";
  } else {
    resp->success = false;
    resp->message = "Arc goal failed";
  }
}

void PjMoveit2Adaptor::update_tf(std::string target_frame)
{
  std::this_thread::sleep_for(1s);
  try {
    fw_ = buffer_.lookupTransform(target_frame, ee_frame_, rclcpp::Time(0), rclcpp::Duration(3, 0));
    update_p_.position.x = fw_.transform.translation.x;
    update_p_.position.y = fw_.transform.translation.y;
    update_p_.position.z = fw_.transform.translation.z;
    update_p_.orientation.x = fw_.transform.rotation.x;
    update_p_.orientation.y = fw_.transform.rotation.y;
    update_p_.orientation.z = fw_.transform.rotation.z;
    update_p_.orientation.w = fw_.transform.rotation.w;
  } catch (tf2::TransformException & e) {
    RCLCPP_WARN(LOGGER, "%s", e.what());
  }
}

bool PjMoveit2Adaptor::delta_goal(geometry_msgs::msg::Point delta, std::string ref_frame, double frac)
{
  update_tf(ref_frame);
  std::vector<geometry_msgs::msg::Pose> waypoints;
  // waypoints.push_back(update_p_);

  geometry_msgs::msg::Pose target = update_p_;
  target.position.x += delta.x;
  target.position.y += delta.y;
  target.position.z += delta.z;
  RCLCPP_INFO(LOGGER, "x : %f", target.position.x);
  RCLCPP_INFO(LOGGER, "y : %f", target.position.y);
  RCLCPP_INFO(LOGGER, "z : %f", target.position.z);
  waypoints.push_back(target);

  const double jump_threshold = 0.0;
  move_group_.setPoseReferenceFrame(ref_frame);
  move_group_.setPlanningTime(10.0);
  move_group_.setMaxVelocityScalingFactor(DEL_VEL_SCALE_FAC);
  move_group_.setMaxAccelerationScalingFactor(DEL_ACC_SCALE_FAC);
  double fraction =
    move_group_.computeCartesianPath(waypoints, cart_step_, jump_threshold, my_plan_.trajectory_);

  if (fraction > frac) {
    RCLCPP_INFO(LOGGER, "Cartesian path %.2f%% acheived", fraction * 100);
    return true;
  } else {
    RCLCPP_ERROR(LOGGER, "Cartesian path %.2f%% failed", fraction * 100);
    return false;
  }
}

void PjMoveit2Adaptor::delta_goal_srv(
  const std::shared_ptr<pj_moveit2_msgs::srv::DeltaGoal_Request> req,
  std::shared_ptr<pj_moveit2_msgs::srv::DeltaGoal_Response> resp)
{
  success_ = delta_goal(req->delta, req->ref_frame.data, req->fraction.data);
  if (success_) {
    resp->success = true;
    resp->message = "Cartesian path success";
  } else {
    resp->success = false;
    resp->message = "Cartesian path failed";
  }
}

bool PjMoveit2Adaptor::pose_goal(geometry_msgs::msg::Pose pose)
{
  move_group_.setPoseReferenceFrame(base_frame_);
  target_pose_.position.x = pose.position.x;
  target_pose_.position.y = pose.position.y;
  target_pose_.position.z = pose.position.z;
  target_pose_.orientation.x = pose.orientation.x;
  target_pose_.orientation.y = pose.orientation.y;
  target_pose_.orientation.z = pose.orientation.z;
  target_pose_.orientation.w = pose.orientation.w;
  move_group_.setPoseTarget(target_pose_);

  move_group_.setPlanningTime(10.0);
  move_group_.setMaxVelocityScalingFactor(POSE_VEL_SCALE_FAC);
  move_group_.setMaxAccelerationScalingFactor(POSE_ACC_SCALE_FAC);
  success_ = (move_group_.plan(my_plan_) == moveit::planning_interface::MoveItErrorCode::SUCCESS);

  if (success_) {
    // move_group_.clearPathConstraints();
    RCLCPP_INFO(LOGGER, "Pose goal : %s", success_ ? "SUCCESS" : "FAILED");
    return true;
  } else {
    RCLCPP_ERROR(LOGGER, "Pose goal : %s", success_ ? "SUCCESS" : "FAILED");
    return false;
  }
}

void PjMoveit2Adaptor::pose_goal_srv(
  const std::shared_ptr<pj_moveit2_msgs::srv::PoseGoal_Request> req,
  std::shared_ptr<pj_moveit2_msgs::srv::PoseGoal_Response> resp)
{
  success_ = pose_goal(req->pose);
  if (success_) {
    resp->success = true;
    resp->message = "Pose goal success";
  } else {
    resp->success = false;
    resp->message = "Pose goal failed";
  }
}

bool PjMoveit2Adaptor::delta_joint_goal(
  std_msgs::msg::String joint_name, std_msgs::msg::Float64 delta_joint)
{
  planning_scene_monitor_->getStateMonitor()->getCurrentState()->copyJointGroupPositions(
    joint_model_group_, joint_group_positions_);

  if (
    std::find(joint_state_name_.begin(), joint_state_name_.end(), joint_name.data) !=
    joint_state_name_.end()) {
    for (int i = 0; i < joint_state_name_.size(); i++) {
      if (joint_name.data == joint_state_name_[i]) {
        joint_group_positions_[i] += delta_joint.data;
      }
    }
  } else {
    return false;
  }

  move_group_.setPlanningTime(10.0);
  bool within_bounds = move_group_.setJointValueTarget(joint_group_positions_);
  if (!within_bounds) {
    RCLCPP_WARN(
      LOGGER,
      "Target joint position(s) were outside of limits, but we will plan and clamp to the limits ");
  }
  move_group_.setMaxVelocityScalingFactor(JOINT_VEL_SCALE_FAC);
  move_group_.setMaxAccelerationScalingFactor(JOINT_ACC_SCALE_FAC);

  success_ = (move_group_.plan(my_plan_) == moveit::planning_interface::MoveItErrorCode::SUCCESS);
  if (success_) {
    RCLCPP_INFO(LOGGER, "Joint goal : %s", success_ ? "SUCCESSED" : "FAILED");
    return true;
  } else {
    RCLCPP_ERROR(LOGGER, "Joint goal : %s", success_ ? "SUCCESSED" : "FAILED");
    return false;
  }
}

void PjMoveit2Adaptor::delta_joint_goal_srv(
  const std::shared_ptr<pj_moveit2_msgs::srv::JointGoal_Request> req,
  std::shared_ptr<pj_moveit2_msgs::srv::JointGoal_Response> resp)
{
  success_ = delta_joint_goal(req->joint_name, req->delta_joint);
  if (success_) {
    resp->success = true;
    resp->message = "Joint goal success";
  } else {
    resp->success = false;
    resp->message = "Joint goal failed";
  }
}

void PjMoveit2Adaptor::execute_goal_srv(
  const std::shared_ptr<std_srvs::srv::Trigger_Request> req,
  std::shared_ptr<std_srvs::srv::Trigger_Response> resp)
{
  if (move_group_.execute(my_plan_)) {
    resp->success = true;
    resp->message = "execute goal success";
  } else {
    resp->success = false;
    resp->message = "execute goal failed";
  }
}

pj_moveit2_msgs::msg::CheckPlan PjMoveit2Adaptor::check_plan(
  std_msgs::msg::Float64 threshold, std_msgs::msg::String joint_name)
{
  pj_moveit2_msgs::msg::CheckPlan ch_p;
  std_msgs::msg::Float64 traj_p;
  std_msgs::msg::Float64 state_p;
  int num;
  for (int i = 0; i < my_plan_.trajectory_.joint_trajectory.joint_names.size(); i++) {
    if (my_plan_.trajectory_.joint_trajectory.joint_names[i] == joint_name.data) {
      num = my_plan_.trajectory_.joint_trajectory.points.size();
      traj_p.data = my_plan_.trajectory_.joint_trajectory.points[num - 1].positions[i];
      RCLCPP_INFO(
        LOGGER, "trajectory plan '%s' is %f",
        my_plan_.trajectory_.joint_trajectory.joint_names[i].c_str(), traj_p.data);
    }
  }
  for (int i = 0; i < joint_state_name_.size(); i++) {
    if (joint_state_name_.at(i) == joint_name.data) {
      planning_scene_monitor_->getStateMonitor()->getCurrentState()->copyJointGroupPositions(
        joint_model_group_, joint_group_positions_);

      state_p.data = joint_group_positions_.at(i);
      RCLCPP_INFO(LOGGER, "joint state '%s' is %f", joint_state_name_.at(i).c_str(), state_p.data);
    }
  }
  if (abs(state_p.data - traj_p.data) < threshold.data) {
    ch_p.success = true;
    ch_p.joint_plan = traj_p.data;
    return ch_p;
  } else {
    ch_p.success = false;
    ch_p.joint_plan = traj_p.data;
    return ch_p;
  }
}

void PjMoveit2Adaptor::check_plan_srv(
  const std::shared_ptr<pj_moveit2_msgs::srv::CheckPlan_Request> req,
  std::shared_ptr<pj_moveit2_msgs::srv::CheckPlan_Response> resp)
{
  pj_moveit2_msgs::msg::CheckPlan c;
  c = check_plan(req->threshold, req->joint_name);
  if (c.success) {
    resp->success = c.success;
    resp->joint_plan = c.joint_plan;
    resp->message = "below threshold";
  } else {
    resp->success = c.success;
    resp->joint_plan = c.joint_plan;
    resp->message = "above threshold";
  }
}

void PjMoveit2Adaptor::abort_goal() { move_group_.stop(); }

void PjMoveit2Adaptor::abort_goal_srv(
  const std::shared_ptr<std_srvs::srv::Empty_Request> req,
  std::shared_ptr<std_srvs::srv::Empty_Response> resp)
{
  abort_goal();
}

void PjMoveit2Adaptor::get_group_state(
  const pugi::xml_document & doc, const std::vector<GroupState> & group_state,
  const std::string & target_group)
{
  if (result_) {
    // Find the group_state element with the specified name and group attributes
    pugi::xml_node robot_node = doc.child("robot");
    for (pugi::xml_node gs_node = robot_node.child("group_state"); gs_node;
         gs_node = gs_node.next_sibling("group_state")) {
      GroupState gs;

      if (target_group == gs_node.attribute("group").as_string()) {
        gs.group_ = gs_node.attribute("group").as_string();
        gs.name_ = gs_node.attribute("name").as_string();
        for (pugi::xml_node j_node = gs_node.child("joint"); j_node;
             j_node = j_node.next_sibling("joint")) {
          gs.joint_values_[j_node.attribute("name").as_string()] =
            j_node.attribute("value").as_double();
        }
        group_states_.push_back(gs);
      }
    }
    // Print the contents of the map
    // std::cout << "Group state num: " << group_states_.size() << std::endl;
    for (int i = 0; i < group_states_.size(); i++) {
      std::cout << "Name: " << group_states_[i].name_ << std::endl;
      for (auto pair : group_states_[i].joint_values_) {
        std::cout << "Key: " << pair.first << ", Value: " << pair.second << std::endl;
      }
    }

  } else {
    std::cerr << "Failed to load XML file." << std::endl;
  }
}
}  // namespace pj_moveit2_adaptor
