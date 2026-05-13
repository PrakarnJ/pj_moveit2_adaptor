PJ Moveit2 Adaptor
==============================================

.. toctree::
   :maxdepth: 2
   :caption: Contents:

   joy_control

.. endtoctree

***************************************
ROS2 MoveIt Interface
***************************************

These tutorials will quickly get you using the Oru MoveIt 2 Motion Planning Framework.

Topics
######

Publisher
*********

**pj_moveit2_adaptor/current_pose** (`geometry_msgs/msg/TransformStamped <http://docs.ros.org/en/noetic/api/geometry_msgs/html/msg/TransformStamped.html>`_)

Publish robot position between end-effector frame to base frame

Subscriber
**********

**/joint_states** (`sensor_msgs/msg/JointState <http://docs.ros.org/en/melodic/api/sensor_msgs/html/msg/JointState.html>`_)

Subscribe robot joint states

**/aruco_tags** (`artracker/msg/Tags <tag_>`_)

Subscribe AR markers position and orientation was found in the planning scene

Services
########

**/pj_moveit2_adaptor/move_to_home** (`std_srvs/srv/Trigger <http://docs.ros.org/en/melodic/api/std_srvs/html/srv/Trigger.html>`_)

Planning robot arm to home position.

**/pj_moveit2_adaptor/move_to_neutral** (`std_srvs/srv/Trigger <http://docs.ros.org/en/melodic/api/std_srvs/html/srv/Trigger.html>`_)

Planning robot arm to neutral position.

**/pj_moveit2_adaptor/move_to_initial** (`std_srvs/srv/Trigger <http://docs.ros.org/en/melodic/api/std_srvs/html/srv/Trigger.html>`_)

Planning robot arm to initial position.

**/pj_moveit2_adaptor/move_to_preside** (`std_srvs/srv/Trigger <http://docs.ros.org/en/melodic/api/std_srvs/html/srv/Trigger.html>`_)

Planning robot arm to preside position.

**/pj_moveit2_adaptor/move_to_back** (`std_srvs/srv/Trigger <http://docs.ros.org/en/melodic/api/std_srvs/html/srv/Trigger.html>`_)

Planning robot arm to back position.

**/pj_moveit2_adaptor/pose_goal** (`pj_moveit2_msgs/srv/PoseGoal <posegoal_>`_)

Planning to a Pose goal.

**/pj_moveit2_adaptor/joint_goal** (`pj_moveit2_msgs/srv/JointGoal <jointgoal_>`_)

Planning to a Joint-space goal.

**/pj_moveit2_adaptor/delta_goal** (`pj_moveit2_msgs/srv/DeltaGoal <deltagoal_>`_)

Planning a Cartesian path directly by specifying a list of waypoints for the end-effector to go through.

**/pj_moveit2_adaptor/execute_goal** (`std_srvs/srv/Trigger <http://docs.ros.org/en/melodic/api/std_srvs/html/srv/Trigger.html>`_)

Execute goal after planning.

**/pj_moveit2_adaptor/add_mesh** (`pj_moveit2_msgs/srv/AddMesh <addmesh_>`_)

Add object from mesh file to the planning scene.

**/pj_moveit2_adaptor/add_cylinder** (`pj_moveit2_msgs/srv/AddCylinder <addcylinder_>`_)

Add cylinder to the planning scene.

**/pj_moveit2_adaptor/add_box** (`pj_moveit2_msgs/srv/AddBox <addbox_>`_)

Add box to the planning scene.

**/pj_moveit2_adaptor/add_cone** (`pj_moveit2_msgs/srv/AddCone <addcone_>`_)

Add cone to the planning scene.

**/pj_moveit2_adaptor/add_sphere** (`pj_moveit2_msgs/srv/AddSphere <addsphere_>`_)

Add sphere to the planning scene.

**/pj_moveit2_adaptor/attach_obj** (`pj_moveit2_msgs/srv/Object <object_>`_)

Attach object in the planning scene.

**/pj_moveit2_adaptor/detach_obj** (`pj_moveit2_msgs/srv/Object <object_>`_)

Detach object in the planning scene.

**/pj_moveit2_adaptor/remove_obj** (`pj_moveit2_msgs/srv/Object <object_>`_)

Remove object in the planning scene.

**/pj_moveit2_adaptor/frame_goal** (`pj_moveit2_msgs/srv/FrameGoal <framegoal_>`_)

Planning to a TF frame goal.

**/pj_moveit2_adaptor/gripper_goal** (`pj_moveit2_msgs/srv/GripperGoal <grippergoal_>`_)

Command gripper position goal, close: 2000, open: 3000.

**/pj_moveit2_adaptor/arc_goal** (`pj_moveit2_msgs/srv/SphericalGoal <sphericalgoal_>`_)

Planning to a spherical goal (radius, phi, theta).

**/pj_moveit2_adaptor/prepare_valve** (`pj_moveit2_msgs/srv/PreValve <prevalve_>`_)

Create static TF named 'origin' as a point of interest instead of AR marker.

**/pj_moveit2_adaptor/remove_tf** (`std_srvs/srv/Trigger <http://docs.ros.org/en/melodic/api/std_srvs/html/srv/Trigger.html>`_)

Remove static TF named 'origin'.

**/pj_moveit2_adaptor/check_valve** (`pj_moveit2_msgs/srv/CheckValve <checkvalve_>`_)

Check AR marker which appear in the planning scene.

**/pj_moveit2_adaptor/check_plan** (`pj_moveit2_msgs/srv/CheckPlan <checkplan_>`_)

Check joint trajectory planed by MoveIt is less than joint threshold or not.

********************************
Oru MoveIt messages and services
********************************

Messages
########

.. _tag:

**Tags.msg**

.. code-block:: bash

   geometry_msgs/TransformStamped[] tags

**SphericalCoord.msg**

.. code-block:: bash

   std_msgs/String frame_id
   std_msgs/Float64 radius
   std_msgs/Float64 theta
   std_msgs/Float64 phi

services
########

.. _posegoal:

**PoseGoal.srv**

.. code-block:: bash

   geometry_msgs/Pose pose
   ---
   bool success
   string message # informational, e.g. for error message

.. _jointgoal:

**JointGoal.srv**

.. code-block:: bash

   std_msgs/Float64MultiArray joints
   ---
   bool success
   string message # informational, e.g. for error message

.. _deltagoal:

**DeltaGoal.srv**

.. code-block:: bash

   geometry_msgs/Point delta
   std_msgs/String ref_frame
   ---
   bool success
   string message # informational, e.g. for error message

.. _addmesh:

**AddMesh.srv**

.. code-block:: bash

   std_msgs/String ref_frame
   std_msgs/String mesh_name
   geometry_msgs/Pose pose
   ---
   bool success
   string message # informational, e.g. for error message

.. _addcylinder:

**AddCylinder.srv**

.. code-block:: bash

   std_msgs/String ref_frame
   std_msgs/String cylinder_name
   std_msgs/Float64 height
   std_msgs/Float64 radius
   geometry_msgs/Pose pose
   ---
   bool success
   string message # informational, e.g. for error message

.. _addbox:

**AddBox.srv**

.. code-block:: bash

   std_msgs/String ref_frame
   std_msgs/String box_name
   std_msgs/Float64 size_x
   std_msgs/Float64 size_y
   std_msgs/Float64 size_z
   geometry_msgs/Pose pose
   ---
   bool success
   string message # informational, e.g. for error message

.. _addcone:

**AddCone.srv**

.. code-block:: bash

   std_msgs/String ref_frame
   std_msgs/String cone_name
   std_msgs/Float64 height
   std_msgs/Float64 radius
   geometry_msgs/Pose pose
   ---
   bool success
   string message # informational, e.g. for error message

.. _addsphere:

**AddSphere.srv**

.. code-block:: bash

   std_msgs/String ref_frame
   std_msgs/String sphere_name
   std_msgs/Float64 radius
   geometry_msgs/Pose pose
   ---
   bool success
   string message # informational, e.g. for error message

.. _object:

**Object.srv**

.. code-block:: bash

   std_msgs/String object_name
   ---
   bool success
   string message # informational, e.g. for error message

.. _framegoal:

**FrameGoal.srv**

.. code-block:: bash

   std_msgs/String frame_id
   std_msgs/Float64 offset_x
   std_msgs/Float64 offset_y
   std_msgs/Float64 offset_z
   std_msgs/Float64 offset_roll
   std_msgs/Float64 offset_pitch
   std_msgs/Float64 offset_yaw
   ---
   bool success
   string message # informational, e.g. for error message

.. _grippergoal:

**GripperGoal.srv**

.. code-block:: bash

   std_msgs/Int64 goal
   ---
   bool success
   string message # informational, e.g. for error message

.. _sphericalgoal:

**SphericalGoal.srv**

.. code-block:: bash

   pj_moveit2_msgs/SphericalCoord sph
   ---
   bool success
   string message # informational, e.g. for error message

.. _prevalve:

**PreValve.srv**

.. code-block:: bash

   std_msgs/String frame_id
   ---
   bool success
   string message # informational, e.g. for error message

.. _checkvalve:

**CheckValve.srv**

.. code-block:: bash

   ---
   bool success
   string message # informational, e.g. for error message
   string[] number

.. _checkplan:

**CheckPlan.srv**

.. code-block:: bash

   std_msgs/Float64 threshold
   std_msgs/String joint_name 
   ---
   bool success
   float64 joint_plan
   string message # informational, e.g. for error message