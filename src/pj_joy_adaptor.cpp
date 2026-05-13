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
// ROS
#include <pj_moveit2_adaptor/pj_joy_adaptor.hpp>

// We'll just set up parameters here
const std::string JOY_TOPIC = "/joy";
const std::string TWIST_TOPIC = "/servo_node/delta_twist_cmds";
const std::string JOINT_TOPIC = "/servo_node/delta_joint_cmds";
const size_t ROS_QUEUE_SIZE = 10;
const std::string ARM_BASE_FRAME_ID = "tcp";
const std::string ROBOT_BASE_FRAME_ID = "base_link";

bool convert_joy_to_cmd(
  const std::vector<float> & axes, const std::vector<int32_t> & buttons,
  std::unique_ptr<geometry_msgs::msg::TwistStamped> & twist,
  std::unique_ptr<std_msgs::msg::Float64> & joint)
{
  // Give joint jogging priority because it is only buttons
  // If any joint jog command is requested, we are only publishing joint commands
  if (buttons[A] || buttons[Y]) {
    joint->data = (buttons[Y] - buttons[A]) * 0.0001;
    return false;
  }
  // The bread and butter: map buttons to twist commands
  twist->twist.linear.x = -axes[LEFT_STICK_Y];
  twist->twist.linear.y = -axes[LEFT_STICK_X];

  double lin_x_right = -0.5 * (axes[RIGHT_TRIGGER] - AXIS_DEFAULTS.at(RIGHT_TRIGGER));
  double lin_x_left = 0.5 * (axes[LEFT_TRIGGER] - AXIS_DEFAULTS.at(LEFT_TRIGGER));
  twist->twist.linear.z = lin_x_right + lin_x_left;

  twist->twist.angular.z = axes[RIGHT_STICK_X];
  twist->twist.angular.y = axes[RIGHT_STICK_Y];

  double roll_positive = buttons[B];
  double roll_negative = -1 * (buttons[X]);
  twist->twist.angular.x = roll_positive + roll_negative;
  return true;
}

namespace moveit_servo
{

static const rclcpp::Logger LOGGER = rclcpp::get_logger("pj_joy_adaptor");

PjJoyAdaptor::PjJoyAdaptor(const rclcpp::NodeOptions & options)
: Node("pj_joy_adaptor", options),
  frame_to_publish_(ARM_BASE_FRAME_ID),
  base_frame_(ROBOT_BASE_FRAME_ID)
{
  init_publisher();
  init_subscribers();
  init_service();

  mode_operate = false;

  node = rclcpp::Node::make_shared("pj_joy_adaptor");

  traj_.joint_names.resize(1);
  traj_.points.resize(1);
  traj_.points[0].positions.resize(1);
}

void PjJoyAdaptor::init_publisher()
{
  twist_pub_ =
    this->create_publisher<geometry_msgs::msg::TwistStamped>(TWIST_TOPIC, ROS_QUEUE_SIZE);
  joint_pub_ = this->create_publisher<control_msgs::msg::JointJog>(JOINT_TOPIC, ROS_QUEUE_SIZE);
}

void PjJoyAdaptor::init_subscribers()
{
  joy_sub_ = this->create_subscription<sensor_msgs::msg::Joy>(
    JOY_TOPIC, ROS_QUEUE_SIZE,
    std::bind(&PjJoyAdaptor::joy_callback, this, std::placeholders::_1));
}

void PjJoyAdaptor::init_service()
{
  // Create a service client to start the ServoServer
  servo_start_client_ = this->create_client<std_srvs::srv::Trigger>("/servo_node/start_servo");
  servo_stop_client_ = this->create_client<std_srvs::srv::Trigger>("/servo_node/stop_servo");
  neutral_client_ =
    this->create_client<std_srvs::srv::Trigger>("/pj_moveit2_adaptor/move_to_neutral");
  home_client_ = this->create_client<std_srvs::srv::Trigger>("/pj_moveit2_adaptor/move_to_home");
  preside_client_ =
    this->create_client<std_srvs::srv::Trigger>("/pj_moveit2_adaptor/move_to_preside");
  execute_client_ =
    this->create_client<std_srvs::srv::Trigger>("/pj_moveit2_adaptor/execute_goal");
}

void PjJoyAdaptor::send_service(
  const std::vector<int32_t> & buttons, const std::vector<float> & axes)
{
  if (!buttons[HOME]) {
    send_tick = true;
  } else if (buttons[HOME] && send_tick == true) {
    static bool toggle = false;
    if (toggle) {
      servo_start_client_->wait_for_service(std::chrono::seconds(1));
      servo_start_client_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
      RCLCPP_INFO(LOGGER, "SERVO START");
    } else {
      servo_stop_client_->wait_for_service(std::chrono::seconds(1));
      servo_stop_client_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
      RCLCPP_INFO(LOGGER, "SERVO STOP");
    }
    toggle = !toggle;
    send_tick = false;
  }

  if (axes[D_PAD_Y] == 0) {
    send_execute = true;
  } else if (axes[D_PAD_Y] == 1 && send_execute == true) {
    execute_client_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    RCLCPP_INFO(LOGGER, "execute goal");
    send_execute = false;
  }

  if (axes[D_PAD_Y] == 0) {
    send_home = true;
  } else if (axes[D_PAD_Y] == -1 && send_home == true) {
    home_client_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    RCLCPP_INFO(LOGGER, "move to home");
    send_home = false;
  }

  if (axes[D_PAD_X] == 0) {
    send_preside = true;
  } else if (axes[D_PAD_X] == 1 && send_preside == true) {
    preside_client_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    RCLCPP_INFO(LOGGER, "move to preside");
    send_preside = false;
  }

  if (axes[D_PAD_X] == 0) {
    send_neutral = true;
  } else if (axes[D_PAD_X] == -1 && send_neutral == true) {
    neutral_client_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    RCLCPP_INFO(LOGGER, "move to neutral");
    send_neutral = false;
  }
}

void PjJoyAdaptor::joy_callback(const sensor_msgs::msg::Joy::SharedPtr msg)
{
  // Create the messages we might publish
  auto twist_msg = std::make_unique<geometry_msgs::msg::TwistStamped>();
  auto joint_msg = std::make_unique<std_msgs::msg::Float64>();

  send_service(msg->buttons, msg->axes);

  if (msg->buttons[4] != 1 && msg->buttons[5] != 1) {
    // Convert the joystick message to Twist or JointJog and publish
    if (convert_joy_to_cmd(msg->axes, msg->buttons, twist_msg, joint_msg)) {
      // publish the TwistStamped
      twist_msg->header.frame_id = frame_to_publish_;
      twist_msg->header.stamp = this->now();
      twist_pub_->publish(std::move(twist_msg));
    }
  }
}

}  // namespace moveit_servo

// Register the component with class_loader
#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(moveit_servo::PjJoyAdaptor)