#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_visual_tools/moveit_visual_tools.h>

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;

class MoveItTrajectoryExecutor : public rclcpp::Node
{
public:
  MoveItTrajectoryExecutor()
  : Node("moveit_trajectory_executor")
  {
    // Initialize action client
    client_ = rclcpp_action::create_client<FollowJointTrajectory>(
        this, "/joint_trajectory_controller/follow_joint_trajectory");
    
    if (!client_->wait_for_action_server(std::chrono::seconds(5))) {
      RCLCPP_ERROR(get_logger(), "Action server not available!");
      return;
    }

    // Initialize MoveGroup
    PLANNING_GROUP = "ur5_arm";
    

  }

  void initialize(){
    planning_frame = move_group_->getPlanningFrame();
    RCLCPP_INFO(get_logger(), "Planning frame: %s", planning_frame.c_str());
    ee_link =  move_group_->getEndEffectorLink();
    RCLCPP_INFO(get_logger(), "End effector link: %s", ee_link.c_str());

  }

  void plan_and_execute()
  {

    // Generate a plan
    auto current_state = move_group_->getCurrentState(2);
    const moveit::core::JointModelGroup* joint_model_group = current_state->getJointModelGroup(PLANNING_GROUP);

    moveit::core::RobotState goal_state(*move_group_->getCurrentState());
    goal_state.setToRandomPositions(joint_model_group);
    // const Eigen::Isometry3d& goal_pose = goal_state.getGlobalLinkTransform(ee_link);
    Eigen::Isometry3d goal_pose = Eigen::Isometry3d::Identity() * Eigen::Translation3d(-0.0151302, -0.473248, 0.385733);
    RCLCPP_INFO(get_logger(), "Goal : \n");
    std::cout << goal_pose.translation() << std::endl;
    
    move_group_->setStartStateToCurrentState();

    move_group_->setPoseTarget(goal_pose);

    moveit::planning_interface::MoveGroupInterface::Plan my_plan;
    bool success = (move_group_->plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);

    if (!success) {
      RCLCPP_ERROR(get_logger(), "Planning failed");
      return;
    }

    // Extract the joint trajectory
    trajectory_ = my_plan.trajectory_.joint_trajectory;

    namespace rvt = rviz_visual_tools;

    moveit_visual_tools::MoveItVisualTools visual_tools(shared_from_this(), "world", rviz_visual_tools::RVIZ_MARKER_TOPIC,
                                                        move_group_->getRobotModel());
    visual_tools.deleteAllMarkers();
    visual_tools.loadRemoteControl();



    RCLCPP_INFO(get_logger(), "Planned %zu points", trajectory_.points.size());

    visual_tools.publishTrajectoryLine(my_plan.trajectory_, joint_model_group);
    visual_tools.trigger();

    // Start sending points
    send_next_point();
  }

std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
std::string PLANNING_GROUP;
bool trajectory_completed_ = false;


private:
  rclcpp_action::Client<FollowJointTrajectory>::SharedPtr client_;
  trajectory_msgs::msg::JointTrajectory trajectory_;
  size_t current_point_idx_ = 0;
  std::string planning_frame;
  std::string ee_link;

  void send_next_point()
  {
    if (current_point_idx_ >= trajectory_.points.size()) {
      RCLCPP_INFO(get_logger(), "Trajectory execution complete ✅");
      trajectory_completed_ = true;
      return;
    }

    auto goal_msg = FollowJointTrajectory::Goal();
    goal_msg.trajectory.joint_names = trajectory_.joint_names;
    auto tj_point = trajectory_.points[current_point_idx_];
    // Set time_from_start to a small value to ensure immediate execution
    tj_point.time_from_start = rclcpp::Duration::from_seconds(0.1);
    goal_msg.trajectory.points.push_back(tj_point);
    RCLCPP_INFO(get_logger(), "Sending point %zu...", current_point_idx_);

    auto send_goal_options = rclcpp_action::Client<FollowJointTrajectory>::SendGoalOptions();
    send_goal_options.result_callback =
      [this](const rclcpp_action::ClientGoalHandle<FollowJointTrajectory>::WrappedResult &result) {
        if (result.result->error_code == FollowJointTrajectory::Result::SUCCESSFUL) {
          RCLCPP_INFO(get_logger(), "Point %zu reached successfully!", current_point_idx_);
        } else {
          RCLCPP_WARN(get_logger(), "Point %zu execution failed!", current_point_idx_);
        }
        current_point_idx_++;
        send_next_point();  // send the next point
      };

    client_->async_send_goal(goal_msg, send_goal_options);
  }
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MoveItTrajectoryExecutor>();

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread exec_thread([&executor]() { executor.spin(); });
  exec_thread.detach();

  node->move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(node, node->PLANNING_GROUP);
  node->initialize();
  node->plan_and_execute();
  while(not node->trajectory_completed_){
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
  }
  rclcpp::shutdown();
  return 0;
}
