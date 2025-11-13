
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>

#include <moveit_msgs/msg/display_robot_state.hpp>
#include <moveit_msgs/msg/display_trajectory.hpp>

#include <moveit_msgs/msg/attached_collision_object.hpp>
#include <moveit_msgs/msg/collision_object.hpp>

#include <moveit_visual_tools/moveit_visual_tools.h>

#include <chrono>

static const rclcpp::Logger LOGGER = rclcpp::get_logger("move_group_test_integ");

#include <Eigen/Dense>
#include <moveit_msgs/msg/joint_trajectory.hpp>
#include <vector>
#include <iostream>
#include <limits>

int findClosestWaypoint(const moveit_msgs::msg::JointTrajectory& trajectory, const std::vector<double>& current_joint_angles) {
    if (trajectory.points.empty()) {
        std::cerr << "Error: Trajectory is empty." << std::endl;
        return -1;
    }

    if (current_joint_angles.empty()) {
        std::cerr << "Error: Current joint angles vector is empty." << std::endl;
        return -1;
    }

    // Map the std::vector to an Eigen::VectorXd
    Eigen::Map<const Eigen::VectorXd> current_joints_eigen(current_joint_angles.data(), current_joint_angles.size());

    double min_distance_sq = std::numeric_limits<double>::max();
    int closest_waypoint_index = -1;

    for (size_t i = 0; i < trajectory.points.size(); ++i) {
        const auto& waypoint = trajectory.points[i];
        
        // Ensure the number of joints in the waypoint matches
        if (waypoint.positions.size() != current_joint_angles.size()) {
            std::cerr << "Warning: Mismatch in joint count at waypoint " << i << ". Skipping." << std::endl;
            continue;
        }

        // Map the waypoint's positions to an Eigen::VectorXd
        Eigen::Map<const Eigen::VectorXd> waypoint_eigen(waypoint.positions.data(), waypoint.positions.size());

        // Calculate the squared Euclidean distance using Eigen's built-in squaredNorm() method
        double current_distance_sq = (waypoint_eigen - current_joints_eigen).squaredNorm();
        
        if (current_distance_sq < min_distance_sq) {
            min_distance_sq = current_distance_sq;
            closest_waypoint_index = i;
        }
    }
    
    // Optional: Print the actual Euclidean distance
    // double min_distance_actual = std::sqrt(min_distance_sq);
    // std::cout << "Found closest waypoint at index " << closest_waypoint_index 
    //           << " with distance: " << min_distance_actual << std::endl;

    return closest_waypoint_index;
}

std::vector<double> track_trajectory(const moveit_msgs::msg::JointTrajectory& trajectory, 
                                     const std::vector<double>& current_joint_angles, 
                                     double Kp)
{
    // Find the closest waypoint in the trajectory based on the current joint angles
    int closest_waypoint_index = findClosestWaypoint(trajectory, current_joint_angles);

    if (closest_waypoint_index == -1 || closest_waypoint_index >= trajectory.points.size()) {
        RCLCPP_WARN(LOGGER, "Could not find a valid closest waypoint. Aborting tracking.");
        return {}; // Return empty vector on failure
    }
    
    // Get the reference position and velocity from the closest waypoint
    const auto& ref_point = trajectory.points[closest_waypoint_index];
    const auto& q_ref = ref_point.positions;

    // Check if the reference velocity exists. If not, assume it's zero.
    std::vector<double> q_dot_ref;
    if (ref_point.velocities.empty()) {
        RCLCPP_WARN_ONCE(LOGGER, "Trajectory velocities are empty. Assuming zero reference velocity.");
        q_dot_ref.resize(q_ref.size(), 0.0);
    } else {
        q_dot_ref = ref_point.velocities;
    }

    // Perform the calculation using Eigen for clarity and efficiency
    // q_cmd = q_dot_ref + Kp * (q_ref - q_cur)
    Eigen::VectorXd q_ref_eigen = Eigen::Map<const Eigen::VectorXd>(q_ref.data(), q_ref.size());
    Eigen::VectorXd q_dot_ref_eigen = Eigen::Map<const Eigen::VectorXd>(q_dot_ref.data(), q_dot_ref.size());
    Eigen::VectorXd q_cur_eigen = Eigen::Map<const Eigen::VectorXd>(current_joint_angles.data(), current_joint_angles.size());

    // Calculate the command
    Eigen::VectorXd q_cmd_eigen = q_dot_ref_eigen + Kp * (q_ref_eigen - q_cur_eigen);

    // Convert the Eigen vector back to a std::vector to return
    std::vector<double> q_cmd(q_cmd_eigen.data(), q_cmd_eigen.data() + q_cmd_eigen.size());

    return q_cmd;
}

int main(int argc, char** argv)
{

  // std::this_thread::sleep_for(std::chrono::seconds(40));
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions node_options;
  node_options.automatically_declare_parameters_from_overrides(true);
  auto move_group_node = rclcpp::Node::make_shared("move_group_test_integ", node_options);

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
  

  RCLCPP_INFO(LOGGER, "Current Joint Values : ");
  auto joint_angles = move_group.getCurrentJointValues();
  for( double d : joint_angles){
      std::cout << d << std::endl;
  }

  current_state->setJointGroupPositions(joint_model_group, joint_angles);
  RCLCPP_INFO(LOGGER, "Current end effector position: \n");

  auto current_ee_pos = current_state->getGlobalLinkTransform(ee_link);
  std::cout << current_ee_pos.translation() << std::endl;


  moveit::core::RobotState goal_state(*move_group.getCurrentState());
  goal_state.setToRandomPositions(joint_model_group);
  const Eigen::Isometry3d& goal_pose = goal_state.getGlobalLinkTransform(ee_link);
  RCLCPP_INFO(LOGGER, "Goal : \n");
  std::cout << goal_pose.translation() << std::endl;
  // visual_tools.publishAxisLabeled(goal_pose, "GOAL");

  geometry_msgs::msg::Pose target_pose;
  target_pose.orientation.w = 1.0;
  target_pose.position.x = current_ee_pos.translation().x();
  target_pose.position.y = current_ee_pos.translation().y();
  target_pose.position.z = current_ee_pos.translation().z();

  // visual_tools.trigger();


  auto test_state = *current_state;
  auto jmg = test_state.getJointModelGroup(PLANNING_GROUP);
  bool found_ik = test_state.setFromIK(jmg, goal_pose, 10);
  if (found_ik)
  {
    std::vector<double> joint_values;
    test_state.copyJointGroupPositions(jmg, joint_values);
    for (size_t i = 0; i < joint_values.size(); ++i)
    {
      std::cout << jmg->getVariableNames()[i] << " = " << joint_values[i] << std::endl;
    }
    RCLCPP_INFO_STREAM(LOGGER, "Current state is " << (test_state.satisfiesBounds() ? "valid" : "not valid"));
    test_state.enforceBounds();
    RCLCPP_INFO_STREAM(LOGGER, "Current state is " << (test_state.satisfiesBounds() ? "valid" : "not valid"));
    moveit::planning_interface::MoveGroupInterface::Plan my_plan;

    moveit::core::RobotState start_state(*move_group.getCurrentState());
    auto start_jmg = start_state.getJointModelGroup(PLANNING_GROUP);
    start_state.setToRandomPositions(start_jmg);
    const Eigen::Isometry3d& start_pose = start_state.getGlobalLinkTransform(ee_link);
    // start_state.setFromIK(joint_model_group, start_pose2);
    move_group.setStartState(start_state);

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


    if (!my_plan.trajectory_.joint_trajectory.points.empty())
    {
        // Get the final waypoint from the planned trajectory
        const auto& final_waypoint = my_plan.trajectory_.joint_trajectory.points.back();
        std::vector<double> final_joint_angles = final_waypoint.positions;

        // Set the error threshold
        double error_threshold = 0.1;
        double current_error = std::numeric_limits<double>::max();

        RCLCPP_INFO(LOGGER, "Starting trajectory tracking loop with an error threshold of %f", error_threshold);

        // Loop until the error is below the threshold or the node is shut down
        while (rclcpp::ok() && current_error > error_threshold)
        {
            // Get the current joint angles from the robot
            auto current_joints = move_group.getCurrentJointValues();

            // Calculate the Euclidean distance (error) between the current angles and the final waypoint's angles
            if (current_joints.size() == final_joint_angles.size()) {
                Eigen::Map<const Eigen::VectorXd> current_joints_eigen(current_joints.data(), current_joints.size());
                Eigen::Map<const Eigen::VectorXd> final_waypoint_eigen(final_joint_angles.data(), final_joint_angles.size());
                current_error = (current_joints_eigen - final_waypoint_eigen).norm();
            } else {
                RCLCPP_WARN(LOGGER, "Joint vector size mismatch. Cannot calculate error. Exiting loop.");
                break;
            }

            RCLCPP_INFO(LOGGER, "Current tracking error: %f", current_error);

            // Call the track_trajectory function to get commanded velocities.
            // Note: The output is not used to control the robot in this example, but this shows how to use the function.
            double Kp = 0.6;
            std::vector<double> commanded_velocities = track_trajectory(my_plan.trajectory_.joint_trajectory, current_joints, Kp);

            // Add a small delay to avoid an overly CPU-intensive loop
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }

        RCLCPP_INFO(LOGGER, "Trajectory tracking complete! Final error: %f", current_error);
    }
  }
  else
  {
    std::cout << "IK failed!" << std::endl;
  }

  return 0;
}
