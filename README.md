# Moveit2 Adaptor Interface
## ROS2 MoveIt Interface for robot arm
These tutorials will quickly get you using the MoveIt 2 Motion Planning Framework.

## Install Dependencies
```
chmod +x install.sh
./install.sh
```

### Topics
#### Publisher
**/pj_moveit2_adaptor/current_pose** ([geometry_msgs/msg/TransformStamped](http://docs.ros.org/en/noetic/api/geometry_msgs/html/msg/TransformStamped.html))

Publish robot position between end-effector frame to base frame

**/pj_moveit2_adaptor/level_command** ([std_msgs/msg/Int64](http://docs.ros.org/en/lunar/api/std_msgs/html/msg/Int64.html))

Update arm operation command level piority for teleops service.

#### Subscriber
**/joint_states** ([sensor_msgs/msg/JointState](http://docs.ros.org/en/melodic/api/sensor_msgs/html/msg/JointState.html))

Subscribe robot joint states


Subscribe AR markers position and orientation was found in the planning scene

#### Services
**/pj_moveit2_adaptor/move_to_home** ([std_srvs/srv/Trigger](http://docs.ros.org/en/melodic/api/std_srvs/html/srv/Trigger.html))

Planning robot arm to home position.

**/pj_moveit2_adaptor/move_to_neutral** ([std_srvs/srv/Trigger](http://docs.ros.org/en/melodic/api/std_srvs/html/srv/Trigger.html))

Planning robot arm to neutral position.

**/pj_moveit2_adaptor/move_to_initial** ([std_srvs/srv/Trigger](http://docs.ros.org/en/melodic/api/std_srvs/html/srv/Trigger.html))

Planning robot arm to initial position.

**/pj_moveit2_adaptor/move_to_preside** ([std_srvs/srv/Trigger](http://docs.ros.org/en/melodic/api/std_srvs/html/srv/Trigger.html))

Planning robot arm to preside position.

**/pj_moveit2_adaptor/move_to_back** ([std_srvs/srv/Trigger](http://docs.ros.org/en/melodic/api/std_srvs/html/srv/Trigger.html))

Planning robot arm to back position.

**/pj_moveit2_adaptor/pose_goal** ([pj_moveit2_msgs/srv/PoseGoal](https://github.com/PrakarnJ/pj_moveit2_msgs))

Planning to a Pose goal.

**/pj_moveit2_adaptor/joint_goal** ([pj_moveit2_msgs/srv/JointGoal](https://github.com/PrakarnJ/pj_moveit2_msgs))

Planning to a Joint-space goal.

**/pj_moveit2_adaptor/delta_goal** ([pj_moveit2_msgs/srv/DeltaGoal](https://github.com/PrakarnJ/pj_moveit2_msgs))

Planning a Cartesian path directly by specifying a list of waypoints for the end-effector to go through.

**/pj_moveit2_adaptor/execute_goal** ([std_srvs/srv/Trigger](http://docs.ros.org/en/melodic/api/std_srvs/html/srv/Trigger.html))

Execute goal after planning.

**/pj_moveit2_adaptor/add_mesh** ([pj_moveit2_msgs/srv/AddMesh](https://github.com/PrakarnJ/pj_moveit2_msgs))

Add object from mesh file to the planning scene.

**/pj_moveit2_adaptor/add_cylinder** ([pj_moveit2_msgs/srv/AddCylinder](https://github.com/PrakarnJ/pj_moveit2_msgs))

Add cylinder to the planning scene.

**/pj_moveit2_adaptor/add_box** ([pj_moveit2_msgs/srv/AddBox](https://github.com/PrakarnJ/pj_moveit2_msgs))

Add box to the planning scene.

**/pj_moveit2_adaptor/add_cone** ([pj_moveit2_msgs/srv/AddCone](https://github.com/PrakarnJ/pj_moveit2_msgs))

Add cone to the planning scene.

**/pj_moveit2_adaptor/add_sphere** ([pj_moveit2_msgs/srv/AddSphere](https://github.com/PrakarnJ/pj_moveit2_msgs))

Add sphere to the planning scene.

**/pj_moveit2_adaptor/attach_obj** ([pj_moveit2_msgs/srv/Object](https://github.com/PrakarnJ/pj_moveit2_msgs))

Attach object in the planning scene.

**/pj_moveit2_adaptor/detach_obj** ([pj_moveit2_msgs/srv/Object](https://github.com/PrakarnJ/pj_moveit2_msgs))

Detach object in the planning scene.

**/pj_moveit2_adaptor/remove_obj** ([pj_moveit2_msgs/srv/Object](https://github.com/PrakarnJ/pj_moveit2_msgs))

Remove object in the planning scene.

**/pj_moveit2_adaptor/frame_goal** ([pj_moveit2_msgs/srv/FrameGoal](https://github.com/PrakarnJ/pj_moveit2_msgs))

Planning to a TF frame goal.

**/pj_moveit2_adaptor/arc_goal** ([pj_moveit2_msgs/srv/SphericalGoal](https://github.com/PrakarnJ/pj_moveit2_msgs))

Planning to a spherical goal (radius, phi, theta).

**/pj_moveit2_adaptor/prepare_origin** ([pj_moveit2_msgs/srv/PreOrigin](https://github.com/PrakarnJ/pj_moveit2_msgs))

Create static TF named 'origin' as a point of interest instead of AR marker.

**/pj_moveit2_adaptor/remove_tf** ([std_srvs/srv/Trigger](http://docs.ros.org/en/melodic/api/std_srvs/html/srv/Trigger.html))

Remove static TF named 'origin'.

**/pj_moveit2_adaptor/check_valve** ([pj_moveit2_msgs/srv/CheckValve](https://github.com/PrakarnJ/pj_moveit2_msgs))

Check AR marker which appear in the planning scene.

**/pj_moveit2_adaptor/check_plan** ([pj_moveit2_msgs/srv/CheckPlan](https://github.com/PrakarnJ/pj_moveit2_msgs))

Check joint trajectory planed by MoveIt is less than joint threshold or not.

**/pj_moveit2_adaptor/torso_goal** ([oru_ihb_msgs/srv/TorsoGoal](https://github.com/PrakarnJ/pj_moveit2_msgs))

Move torso to goal position.

#### Service For Arm Operation.

**/pj_moveit2_adaptor/search_obj** ([pj_moveit2_msgs/srv/SearchObj](https://github.com/PrakarnJ/pj_moveit2_msgs))

search object by moving torso.

**/pj_moveit2_adaptor/select_obj** ([pj_moveit2_msgs/srv/SelectObj](https://github.com/PrakarnJ/pj_moveit2_msgs))

Select object of interest for operation.

**/pj_moveit2_adaptor/execute_obj** ([pj_moveit2_msgs/srv/ExecuteObj](https://github.com/PrakarnJ/pj_moveit2_msgs))

Execute object of interest.

 **Valve**

LEVEL 0: 'Pre-grasp'

LEVEL 1: 'Home', 'Grasp'

LEVEL 2: 'Post-grasp', 'Turn cw', 'Turn ccw'

**Button**

LEVEL 0: 'Pre-push'

LEVEL 1: 'Home', 'Push'

LEVEL 2: 'Post-push'
