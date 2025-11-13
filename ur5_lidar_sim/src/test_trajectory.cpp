/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2013, SRI International
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of SRI International nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *********************************************************************/

/* Author: Sachin Chitta, Dave Coleman, Mike Lautman */

#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>

#include <moveit_msgs/msg/display_robot_state.hpp>
#include <moveit_msgs/msg/display_trajectory.hpp>

#include <moveit_msgs/msg/attached_collision_object.hpp>
#include <moveit_msgs/msg/collision_object.hpp>

#include <moveit_visual_tools/moveit_visual_tools.h>

#include <chrono>

// All source files that use ROS logging should define a file-specific
// static const rclcpp::Logger named LOGGER, located at the top of the file
// and inside the namespace with the narrowest scope (if there is one)
static const rclcpp::Logger LOGGER = rclcpp::get_logger("move_group_test_integ");

#include <Eigen/Dense>
#include <moveit_msgs/msg/joint_trajectory.hpp>
#include <vector>
#include <iostream>
#include <limits>


int main(int argc, char** argv)
{

  // std::this_thread::sleep_for(std::chrono::seconds(40));
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions node_options;
  node_options.automatically_declare_parameters_from_overrides(true);
  auto move_group_node = rclcpp::Node::make_shared("test_trajectory_tracking", node_options);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(move_group_node);
  std::thread([&executor]() { executor.spin(); }).detach();

  static const std::string PLANNING_GROUP = "ur5_arm";
  moveit::planning_interface::MoveGroupInterface move_group(move_group_node, PLANNING_GROUP);

  const std::string planning_frame = move_group.getPlanningFrame();
  RCLCPP_INFO(LOGGER, "Planning frame: %s", planning_frame.c_str());

  const std::string ee_link =  move_group.getEndEffectorLink();
  RCLCPP_INFO(LOGGER, "End effector link: %s", ee_link.c_str());

  moveit::planning_interface::PlanningSceneInterface planning_scene_interface;


  auto current_state = move_group.getCurrentState(2);
  const moveit::core::JointModelGroup* joint_model_group = current_state->getJointModelGroup(PLANNING_GROUP);

  for (const std::string& joint_name : joint_model_group->getJointModelNames()) {
            std::cout << "Joint: " << joint_name << " " << *(current_state->getJointPositions(joint_name)) << std::endl;
        }

  namespace rvt = rviz_visual_tools;

  moveit_visual_tools::MoveItVisualTools visual_tools(move_group_node, "world", rviz_visual_tools::RVIZ_MARKER_TOPIC,
                                                      move_group.getRobotModel());
  visual_tools.deleteAllMarkers();
  visual_tools.loadRemoteControl();


  moveit::core::RobotState goal_state(*move_group.getCurrentState());
  goal_state.setToRandomPositions(joint_model_group);
  const Eigen::Isometry3d& goal_pose = goal_state.getGlobalLinkTransform(ee_link);
  
  move_group.setStartStateToCurrentState();

  move_group.setPoseTarget(goal_pose);

  bool success = (move_group.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
  RCLCPP_INFO(LOGGER, "Visualizing plan 2 (joint space goal) %s", success ? "" : "FAILED");
  RCLCPP_INFO(LOGGER, "Visualizing plan 2 as trajectory line");
  for(size_t j=0; j<my_plan.trajectory_.joint_trajectory.points.size(); j++)
  {
    auto jp = my_plan.trajectory_.joint_trajectory.points[j];
    for (size_t i = 0; i < jp.positions.size(); ++i)
    {
      RCLCPP_INFO(LOGGER, "Joint %zu: %f", i, jp.positions[i]);
    }
  }
  visual_tools.publishTrajectoryLine(my_plan.trajectory_, jmg);
  visual_tools.trigger();
  return 0;
}
