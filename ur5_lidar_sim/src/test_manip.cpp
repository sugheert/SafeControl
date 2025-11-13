#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/planning_interface/planning_interface.h>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>

#include <moveit_msgs/msg/display_trajectory.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <moveit_visual_tools/moveit_visual_tools.h>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/transform_datatypes.h>  
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include "pugixml.hpp"
#include <string>
#include <map>
#include <optional>
#include <chrono>

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "matplotlibcpp.h"

namespace plt = matplotlibcpp;

#include <casadi/casadi.hpp>

//std out
#include <cstdio>
#include <unistd.h>
#include <fcntl.h>

using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;

using namespace casadi;


class EllipsoidData {
public:
    double a, b, c;

    Eigen::Vector3d t;
    Eigen::Matrix3d R;

    int index;

    EllipsoidData(double axis1, double axis2, double axis3, int idx) : a(axis1), b(axis2), c(axis3), index(idx) {}
};

class ManipulatorTester : public rclcpp::Node
{
public:

    ManipulatorTester(): Node("manipulator_tester"), planning_group_name_("ur5_arm"), tf_buffer_(this->get_clock()),
      tf_listener_(tf_buffer_)
    {
        RCLCPP_INFO(this->get_logger(), "Manipulator Tester Node Initialized");
        auto qos = rclcpp::QoS(rclcpp::KeepLast(10));
        qos.reliability(RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT);
        qos.durability(RMW_QOS_POLICY_DURABILITY_VOLATILE);
        // Initialize the URDF string and ellipsoid map
        urdf_ = "";
        link_ellipsoids_.clear();

        collision_transform_reload_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(50),
            std::bind(&ManipulatorTester::collision_transform_reload_timer_callback, this));

        robot_description_subscription_ = this->create_subscription<std_msgs::msg::String>(
            "/robot_description",
            rclcpp::QoS(10),
            std::bind(&ManipulatorTester::robot_description_callback, this, std::placeholders::_1));

        lidar_subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/filtered_points",
            // rclcpp::QoS(10),
            qos,
            std::bind(&ManipulatorTester::lidar_callback_2, this, std::placeholders::_1));

        joint_state_subscription_ = this->create_subscription<sensor_msgs::msg::JointState>(
            "/joint_states",
            rclcpp::QoS(10),
            std::bind(&ManipulatorTester::joint_state_callback, this, std::placeholders::_1));
    
        
        // Action Server and planning init

        // Initialize action client
        client_ = rclcpp_action::create_client<FollowJointTrajectory>(
            this, "/joint_trajectory_controller/follow_joint_trajectory");
        
        if (!client_->wait_for_action_server(std::chrono::seconds(5))) {
        RCLCPP_ERROR(get_logger(), "Action server not available!");
        return;
        }

    }

    std::optional<moveit_msgs::msg::RobotTrajectory> getRandomRobotTrajectory(){
        moveit::core::RobotState goal_state(*move_group_->getCurrentState());
        const moveit::core::JointModelGroup* joint_model_group = goal_state.getJointModelGroup(planning_group_name_);
        goal_state.setToRandomPositions(joint_model_group);
        const Eigen::Isometry3d& goal_pose = goal_state.getGlobalLinkTransform(ee_link);

        namespace rvt = rviz_visual_tools;

        moveit_visual_tools::MoveItVisualTools visual_tools(move_group_node, "world", rviz_visual_tools::RVIZ_MARKER_TOPIC,
                                                            move_group_->getRobotModel());
        visual_tools.deleteAllMarkers();
        visual_tools.loadRemoteControl();
        // visual_tools.publishAxisLabeled(goal_pose, "GOAL");
        // visual_tools.trigger();

        moveit::planning_interface::MoveGroupInterface::Plan my_plan;
        move_group_->setStartStateToCurrentState();
        move_group_->setPoseTarget(goal_pose);
        move_group_->setPlannerId("RRTstar");
        bool success = (move_group_->plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
        if(success){
            moveit_msgs::msg::RobotTrajectory traj = my_plan.trajectory_;
            RCLCPP_INFO(this->get_logger(), "Visualizing plan 2 as trajectory line");
            for(size_t j=0; j<traj.joint_trajectory.points.size(); j++)
            {
            auto jp = traj.joint_trajectory.points[j];
            // for (size_t i = 0; i < jp.positions.size(); ++i)
            // {
            //     RCLCPP_INFO(this->get_logger(), "Joint %zu: %f", i, jp.positions[i]);
            // }
            }
            visual_tools.publishTrajectoryLine(traj, joint_model_group);
            visual_tools.trigger();
            return traj;
        }else{
            RCLCPP_ERROR(this->get_logger(), "Planning FAILED!");
            return std::nullopt;
        }
        
    };

    void set_move_group_variables(){
        try {
            move_group_ = std::make_unique<moveit::planning_interface::MoveGroupInterface>(move_group_node, planning_group_name_);
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "Failed to create MoveGroupInterface: %s", e.what());
            rclcpp::shutdown();
            return;
        }
        planning_frame = move_group_->getPlanningFrame();
        RCLCPP_INFO(this->get_logger(), "Planning frame: %s", planning_frame.c_str());
        ee_link =  move_group_->getEndEffectorLink();
        RCLCPP_INFO(this->get_logger(), "End effector link: %s", ee_link.c_str());

    };

    void run_opt_tracking_loop() {

        Eigen::VectorXd q_error, q_current;
        q_current = Eigen::Map<Eigen::VectorXd>(latest_joint_state_->position.data(), latest_joint_state_->position.size());
        //print q_current
        //.c_str throws error
        q_error = q_current - q_final_;
        if (q_error.norm() < 1e-1) {  // threshold = 1e-3 radians (you can tune this)
            trajectory_completed_ = true;
            RCLCPP_INFO(this->get_logger(), "Final waypoint reached ✅! Error norm: %.6f", q_error.norm());
            return;
        }

        Eigen::VectorXd q_des;

        double t = (this->now() - start_time_).seconds();

        // Interpolation
        Eigen::VectorXd q_ref, qdot_ref;
        // interpolateTrajectory(t, q_ref, qdot_ref);
        interpolateTrajectoryWithFeedback(t, q_current, q_ref, qdot_ref);
        // Copy CBF data safely
        std::vector<std::vector<double>> J_h_copy;
        std::vector<double> h_copy;
        {
            std::lock_guard<std::mutex> lock(cbf_mutex_);
            J_h_copy = J_h_list;
            h_copy = h_list;
        }

        // Solve CBF QP
        Eigen::VectorXd qdot_des = solveCBFQP(qdot_ref, J_h_copy, h_copy);
        qdot_des = qdot_des.array().min(3.15).max(-3.14); // Clip to max velocity 1.0 rad/s

        // Integrate
        q_des = q_current + qdot_des * dt_;
        RCLCPP_INFO_STREAM(this->get_logger(), "Current joint positions: " << q_current.transpose());
        RCLCPP_INFO_STREAM(this->get_logger(), "Reference joint positions: " << q_ref.transpose());
        RCLCPP_INFO_STREAM(this->get_logger(), "Error : " << q_error.transpose());
        RCLCPP_INFO_STREAM(this->get_logger(), "Desired joint velocities: " << qdot_des.transpose());
        RCLCPP_INFO_STREAM(this->get_logger(), "Desired joint positions: " << q_des.transpose());

        // q_des[1] -= 1.57;
        // q_des[3] -= 1.57;

        // Send to action server
        trajectory_msgs::msg::JointTrajectoryPoint point;
        point.positions = std::vector<double>(q_des.data(), q_des.data() + q_des.size());
        point.time_from_start = rclcpp::Duration::from_seconds(0.0);

        // auto goal_msg = FollowJointTrajectory::Goal();
        // goal_msg.trajectory.joint_names = trajectory_.joint_names;
        // goal_msg.trajectory.points.push_back(point);

        send_next_point(&point);

        // auto send_goal_options = rclcpp_action::Client<FollowJointTrajectory>::SendGoalOptions();

        // send_goal_options.result_callback =
        //     [this](const rclcpp_action::ClientGoalHandle<FollowJointTrajectory>::WrappedResult &result) {
        //         if (result.result->error_code == FollowJointTrajectory::Result::SUCCESSFUL) {
        //             RCLCPP_INFO(this->get_logger(), "Trajectory point reached successfully.");
        //         } else {
        //             RCLCPP_WARN(this->get_logger(), "Trajectory point execution failed. Error code: %d",
        //                         result.result->error_code);
        //         }
        //     };

        // client_->async_send_goal(goal_msg, send_goal_options);


        
    }

    void executeTrajectoryWithCBF() {
        start_time_ = this->now();
        trajectory_completed_ = false;

        q_final_ = Eigen::Map<Eigen::VectorXd>(
            trajectory_.points.back().positions.data(),
            trajectory_.points.back().positions.size()
        );

        run_opt_tracking_loop();

        
        
    }

    void plan_and_execute()
    {

        // Generate a plan
        auto current_state = move_group_->getCurrentState(2);
        const moveit::core::JointModelGroup* joint_model_group = current_state->getJointModelGroup(planning_group_name_);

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
        // send_next_point_old();
        executeTrajectoryWithCBF();
    }


    std::string ee_link;
    std::string planning_group_name_;
    std::string planning_frame;
    std::unique_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
    std::shared_ptr<rclcpp::Node> move_group_node;
    bool trajectory_completed_ = false;

private:

    void joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
    {
        latest_joint_state_ = msg;
    }


    void robot_description_callback(const std_msgs::msg::String::SharedPtr msg)
    {   
        urdf_ = msg->data;
        RCLCPP_INFO(this->get_logger(), "Robot Description Received: ");
        RCLCPP_INFO(this->get_logger(), "Subscription will now be destroyed to stop further messages.");
        robot_description_subscription_.reset();
        set_ellipsoid_parameters();
    }

    void set_ellipsoid_parameters()
    {
        pugi::xml_document doc;

        pugi::xml_parse_result result = doc.load_string(urdf_.c_str());

        if (!result) {
            std::cerr << "Unable to parse Robot Description: " << result.description() << std::endl;
            std::cerr << "Error offset: " << result.offset << " (error at character " << (result.offset) << ")" << std::endl;
            return ;
        }

        int idx = 0;

        for (pugi::xml_node link_node = doc.child("robot").child("link"); link_node; link_node = link_node.next_sibling("link")) {
            std::string link_name = link_node.attribute("name").as_string();
            pugi::xml_node collision_node = link_node.child("collision");
            if (collision_node) {
                pugi::xml_node ellipsoid_node = collision_node.child("ellipsoid");
                if (ellipsoid_node) {
                    std::string radius_str = ellipsoid_node.attribute("axes").as_string();
                    double axis1, axis2, axis3;
                    if (sscanf(radius_str.c_str(), "%lf %lf %lf", &axis1, &axis2, &axis3) == 3) {
                        link_ellipsoids_[link_name] = new EllipsoidData(axis1, axis2, axis3, idx++);
                    }
                }
            }
        }

        for (const auto& pair : link_ellipsoids_) {
            std::cout << "Link: " << pair.first << std::endl;
            std::cout << "      Ellipsoid Radii: " << pair.second->a << ", " << pair.second->b << ", " << pair.second->c << std::endl;
        }

        J_h_list = std::vector<std::vector<double>>(link_ellipsoids_.size() - 1, std::vector<double>()); // Pre-size to # of joints
        h_list = std::vector<double>(link_ellipsoids_.size() - 1, 0.0);
            //instantiate hi_values_ based on number of links with ellipsoids
        for(size_t i = 0; i < link_ellipsoids_.size() - 1; ++i){
            hi_values_.emplace_back(std::vector<double>());
        }
    }

    void collision_transform_reload_timer_callback(){

        // RCLCPP_INFO(this->get_logger(), "========================================Reloading collision transforms...=================================================");
        /*
        robot_model_loader::RobotModelLoader robot_model_loader(shared_from_this(), "robot_description");
        const moveit::core::RobotModelPtr& kinematic_model = robot_model_loader.getModel();
        RCLCPP_INFO(this->get_logger(), "Model frame: %s", kinematic_model->getModelFrame().c_str());
        */

        /* Test 

        rclcpp::NodeOptions node_options;
        node_options.automatically_declare_parameters_from_overrides(true);

        auto node = std::make_shared<rclcpp::Node>("ManipulatorTester", node_options);

        moveit::planning_interface::MoveGroupInterface move_group(node, "ur5_arm");

        move_group.startStateMonitor();

        */

        // moveit::core::RobotStatePtr current_state = move_group_->getCurrentState(10);


        //const moveit::core::JointModelGroup* joint_model_group = kinematic_model->getJointModelGroup(planning_group_name_);
        // const moveit::core::JointModelGroup* joint_model_group = current_state->getJointModelGroup(planning_group_name_);
        // if (!joint_model_group) {
        //     RCLCPP_ERROR(this->get_logger(), "Failed to get joint model group '%s'.", planning_group_name_.c_str());
        //     return;
        // }

        //moveit::core::RobotStatePtr kinematic_state(new moveit::core::RobotState(kinematic_model));

        // std::vector<double> joint_group_positions;
        // current_state->copyJointGroupPositions(joint_model_group, joint_group_positions);


        moveit::core::RobotStatePtr current_state = move_group_->getCurrentState();

        const moveit::core::JointModelGroup* joint_model_group = current_state->getJointModelGroup(planning_group_name_);

        for (const std::string& link_name : joint_model_group->getLinkModelNames()) {

            // std::cout << link_name << std::endl;

            auto it = link_ellipsoids_.find(link_name);

            if (it != link_ellipsoids_.end()) {

                const Eigen::Isometry3d& global_link_transform = current_state->getGlobalLinkTransform(link_name);

                const moveit::core::LinkModel* link_model = current_state->getLinkModel(link_name);

                const EigenSTL::vector_Isometry3d& collision_origin_transforms = link_model->getCollisionOriginTransforms();
                Eigen::Isometry3d global_collision_transform = global_link_transform * collision_origin_transforms[0];
                const Eigen::Vector3d t = global_collision_transform.translation();
                const Eigen::Matrix3d R = global_collision_transform.rotation();

                it->second->R = R;
                it->second->t = t;

                // Eigen::MatrixXd J;
                // current_state->getJacobian(joint_model_group, link_model, t, J);

                // Print the jacobian matrix
                // std::cout << "Jacobian for link " << link_name << ":\n" << J << std::endl;

                // RCLCPP_INFO_STREAM(this->get_logger(), "Global transform of collision geometry  for link '" << link_name << "':\n" << global_collision_transform.matrix());
            }
        }

        // for (const std::string& joint_name : joint_model_group->getJointModelNames()) {
        //     std::cout << "Joint: " << joint_name << " " << *(current_state->getJointPositions(joint_name)) << std::endl;
        // }
    }

    // void lidar_callback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
    // {
    //     if (link_ellipsoids_.empty()) {
    //         RCLCPP_WARN(this->get_logger(), "No ellipsoid data available. Please ensure the robot description is set.");
    //         return;
    //     }

    //     auto start = std::chrono::high_resolution_clock::now();
    //     RCLCPP_INFO(this->get_logger(), "Received a PointCloud2 message with %d points.", msg->width * msg->height);

    //     pcl::PointCloud<pcl::PointXYZ> pcl_cloud;
    //     pcl::fromROSMsg(*msg, pcl_cloud);

    //     int count = 0;

    //     for (const auto& pair : link_ellipsoids_) {

    //         Eigen::Vector3d t = pair.second->t;
    //         Eigen::Matrix3d R = pair.second->R;

    //         // std::cout << "Processing link: " << pair.first << std::endl;
    //         // std::cout << "Ellipsoid Radii: " << pair.second->a << ", " << pair.second->b << ", " << pair.second->c << std::endl;
    //         // std::cout << "Translation: " << t.transpose() << std::endl;
    //         // std::cout << "Rotation Matrix:\n" << R << std::endl;

    //         Eigen::DiagonalMatrix<double, 3> diag_matrix;
    //         diag_matrix.diagonal() << pair.second->a, pair.second->b, pair.second->c;

    //         double min_distance = std::numeric_limits<double>::infinity();
            
    //         for (const auto& point : pcl_cloud.points)
    //         {
    //             count++;
    //             Eigen::Vector3d point_eigen(point.x, point.y, point.z);
    //             Eigen::Vector3d diff = point_eigen - t;
    //             double signed_distance = diff.transpose()* R* diag_matrix* R.transpose() * diff;
    //             if(signed_distance < min_distance) {
    //                 min_distance = signed_distance;
    //             }
    //         }
    //         printf("Min distance for link %s: %f\n", pair.first.c_str(), min_distance);
    //     }

    //     std::cout<< "Points : " << pcl_cloud.size() << std::endl;

    //     auto end = std::chrono::high_resolution_clock::now();

    //     std::chrono::duration<double, std::milli> duration = end - start;

    //     std::cout << "Time taken by code block: " << duration.count() << " milliseconds" << std::endl;

    //     std::cout << "Total points processed: " << count << std::endl;

    //     lidar_subscription_.reset();

    //     getRandomRobotTrajectory();

    // }

    void interpolateTrajectory(double t, Eigen::VectorXd &q_ref, Eigen::VectorXd &qdot_ref) {
        const auto &pts = trajectory_.points;
        int N = pts.size();
        if (N == 0) return;

        double tN = pts.back().time_from_start.sec + pts.back().time_from_start.nanosec * 1e-9;

        // If past the end → hold final
        if (t >= tN) {
            q_ref = Eigen::Map<const Eigen::VectorXd>(pts.back().positions.data(), pts.back().positions.size());
            qdot_ref = Eigen::VectorXd::Zero(q_ref.size());
            return;
        }

        // Find bracketing points
        int i = 0;
        while (i < N - 1 && t > pts[i + 1].time_from_start.sec) i++;
        const auto &p0 = pts[i];
        const auto &p1 = pts[i + 1];
        double t0p = p0.time_from_start.sec + p0.time_from_start.nanosec * 1e-9;
        double t1p = p1.time_from_start.sec + p1.time_from_start.nanosec * 1e-9;
        double s = (t - t0p) / (t1p - t0p);

        q_ref = (1 - s) * Eigen::Map<const Eigen::VectorXd>(p0.positions.data(), p0.positions.size())
              + s * Eigen::Map<const Eigen::VectorXd>(p1.positions.data(), p1.positions.size());

        qdot_ref = (1 - s) * Eigen::Map<const Eigen::VectorXd>(p0.velocities.data(), p0.velocities.size())
                 + s * Eigen::Map<const Eigen::VectorXd>(p1.velocities.data(), p1.velocities.size());
    }

    void interpolateTrajectoryWithFeedback(double t, const Eigen::VectorXd &q_current, Eigen::VectorXd &q_ref, Eigen::VectorXd &qdot_ref)
    {
        const auto &pts = trajectory_.points;
        int N = pts.size();
        if (N == 0) return;

        double tN = pts.back().time_from_start.sec +
                    pts.back().time_from_start.nanosec * 1e-9;

        // If past the end → hold final
        if (t >= tN) {
            q_ref = Eigen::Map<const Eigen::VectorXd>(
                pts.back().positions.data(), pts.back().positions.size());
            qdot_ref = Eigen::VectorXd::Zero(q_ref.size());
            return;
        }

        // Find bracketing points
        int i = 0;
        while (i < N - 1) {
            double t_next = pts[i + 1].time_from_start.sec +
                            pts[i + 1].time_from_start.nanosec * 1e-9;
            if (t < t_next) break;
            ++i;
        }

        const auto &p0 = pts[i];
        const auto &p1 = pts[i + 1];
        double t0p = p0.time_from_start.sec + p0.time_from_start.nanosec * 1e-9;
        double t1p = p1.time_from_start.sec + p1.time_from_start.nanosec * 1e-9;
        double s = (t - t0p) / (t1p - t0p);

        // Linear interpolation for trajectory position and velocity
        Eigen::VectorXd q_traj = (1 - s) * Eigen::Map<const Eigen::VectorXd>(p0.positions.data(), p0.positions.size())
                            + s * Eigen::Map<const Eigen::VectorXd>(p1.positions.data(), p1.positions.size());

        Eigen::VectorXd qdot_traj = (1 - s) * Eigen::Map<const Eigen::VectorXd>(p0.velocities.data(), p0.velocities.size())
                                + s * Eigen::Map<const Eigen::VectorXd>(p1.velocities.data(), p1.velocities.size());

        // Compute reference velocity with proportional feedback
        // qdot_ref = Kp * (q_traj - q_current) + qdot_traj
        q_ref = q_traj;
        qdot_ref = Kp * (q_traj - q_current) + qdot_traj;
    }

    Eigen::VectorXd solveCBFQP(const Eigen::VectorXd &qdot_ref,
                               const std::vector<std::vector<double>> &J_h_list,
                               const std::vector<double> &h_list)
    {        
        int n = qdot_ref.size();

        // Decision variable: [qdot; delta]
        MX x = MX::sym("x", n + 1);
        MX qdot = x(Slice(0, n));
        MX delta = x(n);

        // Cost: ||qdot - qdot_ref||^2 + w_delta * delta^2
        double w_delta = 1e3;
        std::vector<double> qdot_ref_vec(qdot_ref.data(), qdot_ref.data() + qdot_ref.size());
        casadi::DM qdot_ref_dm = casadi::DM(qdot_ref_vec);

        MX cost = 0.5 * MX::dot(qdot - qdot_ref_dm, qdot - qdot_ref_dm)
                + 0.5 * w_delta * MX::dot(delta, delta);

        double alpha = 500.0;

        std::vector<MX> constr;
        std::vector<double> lb, ub;

        for (int i = 0; i < n; ++i) {
            // std::vector<double> J_h_i(J_h_list[i].data(), J_h_list[i].data() + J_h_list[i].size());
            // constr.push_back(MX::dot(casadi::DM(J_h_list[i]), qdot(Slice(0,i+1))) + delta);
            // lb.push_back(-alpha * h_list[i]);
            // ub.push_back(casadi::inf);
            casadi::DM J_h_i_dm(J_h_list[i]);
            casadi::MX qdot_slice = qdot(Slice(0, i+1));

            // Print shapes
            // std::cout << "i = " << i << std::endl;
            // std::cout << "J_h_list[i] shape: " << J_h_list[i] << std::endl
            //         << J_h_i_dm.size1() << " x " << J_h_i_dm.size2() << std::endl;
            // std::cout << "qdot slice shape: "
            //         << qdot_slice.size1() << " x " << qdot_slice.size2() << std::endl;

            // Add constraint
            constr.push_back(MX::dot(J_h_i_dm, qdot_slice) + delta);
            lb.push_back(-alpha * h_list[i]);
            ub.push_back(casadi::inf);
        }
        // Slack lower bound: delta >= 0
        constr.push_back(delta);
        lb.push_back(0.0);
        ub.push_back(casadi::inf);

        // Define and solve QP
        MXDict qp = {
            {"x", x},
            {"f", cost},
            {"g", vertcat(constr)}
        };

        Dict opts;
        // opts["print_time"] = false;    // disables total solve time
        // opts["verbose"] = false;       // disables iteration logs
        opts["osqp"] = Dict{{"verbose", false}};
        Function solver = qpsol("solver", "osqp", qp, opts);

        std::map<std::string, DM> arg, res;
        arg["lbg"] = lb;
        arg["ubg"] = ub;

        int old_stdout = dup(STDOUT_FILENO);        // save old stdout
        int dev_null = open("/dev/null", O_WRONLY);
        dup2(dev_null, STDOUT_FILENO);             // redirect stdout to /dev/null

        res = solver(arg);                         // call solver

        dup2(old_stdout, STDOUT_FILENO);           // restore stdout
        close(dev_null);

        // Extract optimal qdot
        Eigen::VectorXd qdot_des = Eigen::VectorXd::Zero(n);
        if (res.find("x") != res.end()) {
            auto sol = res["x"];
            for (int i = 0; i < n; ++i)
                qdot_des[i] = double(sol(i));
        }

        return qdot_des;
    }

    void lidar_callback_2(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
    {
        
        auto start = std::chrono::high_resolution_clock::now();

        std::string target_frame = "base_link";  // "base_link" or "world" if your CBFs are world-referenced

        geometry_msgs::msg::TransformStamped transformStamped;
        try {
            transformStamped = tf_buffer_.lookupTransform(
                target_frame, msg->header.frame_id, tf2::TimePointZero,
                tf2::durationFromSec(0.05)); // wait up to 50 ms
        } catch (tf2::TransformException &ex) {
            RCLCPP_WARN(this->get_logger(), "Transform unavailable: %s", ex.what());
            return;
        }

        sensor_msgs::msg::PointCloud2 cloud_out;
        // pcl_ros::transformPointCloud(target_frame, *msg, cloud_out, tf_buffer_);
        tf2::doTransform(*msg, cloud_out, transformStamped);

        moveit::core::RobotStatePtr robot_state_ = move_group_->getCurrentState();
        const moveit::core::JointModelGroup* joint_model_group = robot_state_->getJointModelGroup(planning_group_name_);
        
        // for (const std::string& joint_name : joint_model_group->getJointModelNames()) {
        //     std::cout << "Joint: " << joint_name << " " << *(robot_state_->getJointPositions(joint_name)) << std::endl;
        // }

        // return;
        
        
        pcl::PointCloud<pcl::PointXYZ> pcl_cloud;
        // pcl::fromROSMsg(*msg, pcl_cloud);
        pcl::fromROSMsg(cloud_out, pcl_cloud);
        RCLCPP_INFO(this->get_logger(), "Received a PointCloud2 message with %d points.", msg->width * msg->height);
        // Process the point cloud data here
        int count = 0;
        
        //create temp
        std::vector<std::vector<double>> J_h_tmp(J_h_list.size(), std::vector<double>());
        std::vector<double> h_tmp(h_list.size(), 0.0);
        for (const auto& pair : link_ellipsoids_) {

            int i = pair.second->index;
            if(i==0) continue; //skip base link

            const std::string& link_name = pair.first;
            const moveit::core::LinkModel* link_model = robot_state_->getLinkModel(link_name);

            Eigen::Vector3d C_i = pair.second->t;
            Eigen::Matrix3d R_i = pair.second->R;
            Eigen::DiagonalMatrix<double, 3> D;
            D.diagonal() << pair.second->a, pair.second->b, pair.second->c;

            std::vector<double> h_ij_values;
            std::vector<double> hdot_ij_values;

            Eigen::MatrixXd J;
            robot_state_->getJacobian(joint_model_group, link_model, C_i, J);

            // std::ostringstream oss;
            // oss << J.format(Eigen::IOFormat(Eigen::FullPrecision, 0, ", ", "\n", "[", "]"));
            // std::string J_str = oss.str();

            // // Print with ROS 2 logger
            // RCLCPP_INFO(this->get_logger(), "Jacobian for link %d %s:\n%s", i, link_name.c_str(), J_str.c_str());

            //Take upto i colums from jacobian
            J = J.leftCols(i).eval();
            // std::ostringstream oss2;
            // // RCLCPP_INFO(this->get_logger(), "Jacobian for link %s:\n%s", link_name.c_str(), J.format(Eigen::IOFormat(Eigen::FullPrecision, 0, ", ", "\n", "[", "]")).c_str());
            // oss2 << J.format(Eigen::IOFormat(Eigen::FullPrecision, 0, ", ", "\n", "[", "]"));
            // J_str = oss2.str();

            // // Print with ROS 2 logger
            // RCLCPP_INFO(this->get_logger(), "Jacobian for link %d %s:\n%s", i, link_name.c_str(), J_str.c_str());
            Eigen::MatrixXd J_v = J.topRows(3);
            Eigen::MatrixXd J_w = J.bottomRows(3);

            std::vector<Eigen::VectorXd> A_j_list;
            for (const auto& point : pcl_cloud.points)
            {
                count++;
                Eigen::Vector3d X_j(point.x, point.y, point.z);
                Eigen::Vector3d diff = X_j - C_i;

                double h_ij = diff.transpose() * R_i * D * R_i.transpose() * diff - 1.0;
                h_ij_values.push_back(h_ij);

                Eigen::Vector3d term = R_i * D * R_i.transpose() * diff;
                Eigen::Vector3d cross_term = term.cross(diff);

                //double hdot_ij = 2.0 * qdot.transpose() * 
                //    (J_w.transpose() * cross_term - J_v.transpose() * term);
                
                //Computing A_j
                Eigen::VectorXd A_j = 2.0* (J_w.transpose() * cross_term - J_v.transpose() * term);
                // hdot_ij_values.push_back(hdot_ij);
                A_j_list.push_back(A_j);

            }

            double delta = 0.05;
            double min_hij = *std::min_element(h_ij_values.begin(), h_ij_values.end());

            std::vector<double> weights;
            double weight_sum = 0.0;
            for (double h : h_ij_values) {
                double w = std::exp(-(h - min_hij) / delta);
                weights.push_back(w);
                weight_sum += w;
            }

            // Compute h_i and hdot_i
            // double weighted_hdot_sum = 0.0;
            // double weighted_h_sum = 0.0;
            // for (size_t j = 0; j < h_ij_values.size(); ++j) {
            //     weighted_hdot_sum += weights[j] * hdot_ij_values[j];
            //     weighted_h_sum += weights[j];
            // }
            
            //computing J_h_i
            // if(i == 1){
            //     std::cout << "Weights for link " << link_name << " Link index: " << i << " => ";
            //     for (const auto& w : weights) {
            //         std::cout << w << " ";
            //     }
            //     std::cout << std::endl;
            //     std::cout << "A_j_list for link " << link_name << " Link index: " << i << " => ";
            //     for (const auto& A_j : A_j_list) {
            //         std::cout << A_j << " ";
            //     }
            // }
            Eigen::VectorXd J_h_i = Eigen::VectorXd::Zero(i);
            // if (i == 1) {
            //     std::cout <<" J_h_i initial: " << J_h_i << std::endl;
            // }
            for (size_t j = 0; j < A_j_list.size(); ++j) {
                J_h_i += weights[j] * A_j_list[j];
            }
            J_h_i /= weight_sum;

            double h_i = min_hij - delta * std::log(weight_sum/pcl_cloud.size());

            // std::cout << "Link " << link_name << " Link index: " << i
            //         << " => h_i: " << h_i
            //         << ", J_h_i: " << J_h_i << std::endl;

            h_tmp[i-1] = -1*h_i;

            J_h_tmp[i-1] = std::vector<double>(J_h_i.data(), J_h_i.data() + J_h_i.size());

            // std::cout << "Temp Link " << link_name << " Link index: " << i
            //     << " => h_i: " << h_tmp[i-1]
            //     << ", J_h_i: " << J_h_tmp[i-1] << std::endl;

            // double hdot_i = weighted_hdot_sum / weighted_h_sum;

        }

        {
            std::lock_guard<std::mutex> lock(cbf_mutex_);
            h_list = h_tmp;
            J_h_list = J_h_tmp;

            // Print J_h_list
            // std::cout << "J_h_list contents:" << std::endl;
            // for (size_t idx = 0; idx < J_h_list.size(); ++idx) {
            //     std::cout << "Index " << idx << ": [";
            //     for (size_t j = 0; j < J_h_list[idx].size(); ++j) {
            //         std::cout << J_h_list[idx][j];
            //         if (j + 1 < J_h_list[idx].size()) std::cout << ", ";
            //     }
            //     std::cout << "]" << std::endl;
            // }
        }

              

        std::cout<< "Points : " << pcl_cloud.size() << std::endl;

        auto end = std::chrono::high_resolution_clock::now();

        std::chrono::duration<double, std::milli> duration = end - start;

        std::cout << "Time taken by code block: " << duration.count() << " milliseconds" << std::endl;

        std::cout << "Total points processed: " << count << std::endl;

        // check start time is set
        // if (start_time_ != rclcpp::Time(0)) {
        time_values_.push_back(this->now().seconds() - start_time_.seconds());
        // plt::clf();
        for(size_t i = 0; i < h_list.size(); ++i) {
            hi_values_[i].push_back(h_list[i]);
            plt::named_plot("h_" + std::to_string(i+1), time_values_, hi_values_[i]);
        }
        // plt::plot(time_values_, hi_values_);
        plt::xlabel("Time [s]");
        plt::ylabel("h_i");
        plt::title("CBF Evolution");
        plt::save("frame_i.png");
        // }

    }

    // void send_next_point(const trajectory_msgs::msg::JointTrajectoryPoint* point = nullptr)
    // {
    //     if (current_point_idx_ >= trajectory_.points.size()) {
    //         RCLCPP_INFO(get_logger(), "Trajectory execution complete ✅");
    //         trajectory_completed_ = true;
    //         return;
    //     }

    //     auto goal_msg = FollowJointTrajectory::Goal();
    //     goal_msg.trajectory.joint_names = trajectory_.joint_names;
    //     auto tj_point = trajectory_.points[current_point_idx_];
    //     if (point != nullptr) {
    //         tj_point = *point;
    //     } 
    //     // Set time_from_start to a small value to ensure immediate execution
    //     tj_point.time_from_start = rclcpp::Duration::from_seconds(0.1);
    //     goal_msg.trajectory.points.push_back(tj_point);
    //     // RCLCPP_INFO(get_logger(), "Sending point %zu...", current_point_idx_);

    //     auto send_goal_options = rclcpp_action::Client<FollowJointTrajectory>::SendGoalOptions();
    //     send_goal_options.result_callback =
    //         [this](const rclcpp_action::ClientGoalHandle<FollowJointTrajectory>::WrappedResult &result) {
    //         if (result.result->error_code == FollowJointTrajectory::Result::SUCCESSFUL) {
    //             RCLCPP_INFO(get_logger(), "Point %zu reached successfully!", current_point_idx_);
    //         } else {
    //             RCLCPP_WARN(get_logger(), "Point %zu execution failed!", current_point_idx_);
    //         }
    //         if (point != nullptr) {
    //             current_point_idx_++;
    //             send_next_point();  // send the next point
    //             return;
    //         }
            
    //         };

    //     client_->async_send_goal(goal_msg, send_goal_options);
    // }


    void send_next_point_old()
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
        tj_point.time_from_start = rclcpp::Duration::from_seconds(dt_);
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
            send_next_point_old();  // send the next point
        };

        client_->async_send_goal(goal_msg, send_goal_options);
    }

    void send_next_point(const trajectory_msgs::msg::JointTrajectoryPoint* point)
    {

        auto goal_msg = FollowJointTrajectory::Goal();
        goal_msg.trajectory.joint_names = trajectory_.joint_names;
        // Set time_from_start to a small value to ensure immediate execution
        goal_msg.trajectory.points.push_back(*point);
        RCLCPP_INFO(get_logger(), "Sending point...");

        auto send_goal_options = rclcpp_action::Client<FollowJointTrajectory>::SendGoalOptions();
        send_goal_options.result_callback =
        [this](const rclcpp_action::ClientGoalHandle<FollowJointTrajectory>::WrappedResult &result) {
            if (result.result->error_code == FollowJointTrajectory::Result::SUCCESSFUL) {
            RCLCPP_INFO(get_logger(), "Point reached successfully!");
                run_opt_tracking_loop();
            } else {
            RCLCPP_WARN(get_logger(), "Point execution failed!");
                return;
            }
        };

        client_->async_send_goal(goal_msg, send_goal_options);
    }

    // void send_next_point(const trajectory_msgs::msg::JointTrajectoryPoint* point)
    // {
    //     if (!client_) {
    //         RCLCPP_ERROR(this->get_logger(), "Action client not initialized!");
    //         return;
    //     }

    //     if (!latest_joint_state_) {
    //         RCLCPP_WARN(this->get_logger(), "No joint state available yet. Skipping this point.");
    //         return;
    //     }

    //     // Construct the trajectory goal
    //     FollowJointTrajectory::Goal goal_msg;
    //     goal_msg.trajectory.header.stamp = this->now();
    //     goal_msg.trajectory.joint_names = trajectory_.joint_names;

    //     // Copy the desired point into the goal
    //     goal_msg.trajectory.points.push_back(*point);

    //     // Send options
    //     auto send_goal_options = rclcpp_action::Client<FollowJointTrajectory>::SendGoalOptions();
    //     send_goal_options.result_callback =
    //         [this](const rclcpp_action::ClientGoalHandle<FollowJointTrajectory>::WrappedResult &result) {
    //             if (result.result) {
    //                 if (result.result->error_code == FollowJointTrajectory::Result::SUCCESSFUL) {
    //                     RCLCPP_INFO(this->get_logger(), "Point executed successfully.");
    //                 } else {
    //                     RCLCPP_WARN(this->get_logger(), "Trajectory point failed. Error code: %d",
    //                                 result.result->error_code);
    //                 }
    //             } else {
    //                 RCLCPP_ERROR(this->get_logger(), "No result received from trajectory action!");
    //             }
    //         };

    //     // Send goal asynchronously (non-blocking)
    //     auto goal_handle_future = client_->async_send_goal(goal_msg, send_goal_options);

    //     // Optionally, you can wait for a short period if desired:
    //     if (rclcpp::spin_until_future_complete(this->get_node_base_interface(), goal_handle_future,
    //                                         std::chrono::milliseconds(50)) !=
    //         rclcpp::FutureReturnCode::SUCCESS) {
    //         RCLCPP_WARN(this->get_logger(), "Goal not accepted or took too long to send.");
    //     }
    // }

    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr robot_description_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_subscription_;
    sensor_msgs::msg::JointState::SharedPtr latest_joint_state_;
    std::string urdf_;
    std::map<std::string, EllipsoidData*> link_ellipsoids_;
    rclcpp::TimerBase::SharedPtr collision_transform_reload_timer_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    

    //Planning and action server
    rclcpp_action::Client<FollowJointTrajectory>::SharedPtr client_;
    trajectory_msgs::msg::JointTrajectory trajectory_;
    size_t current_point_idx_ = 0;

    //optimization
    std::vector<std::vector<double>> J_h_list; // Pre-size to # of joints
    std::vector<double> h_list;
    std::mutex cbf_mutex_;
    double Kp = 10.0;
    rclcpp::Time start_time_;
    double dt_ = 0.01; // 20 ms control loop
    Eigen::VectorXd q_final_;

    std::vector<std::vector<double>> hi_values_;
    std::vector<double> time_values_;
    rclcpp::Clock::SharedPtr clock_ = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME); // Or RCL_SYSTEM_TIME, RCL_STEADY_TIME

};



int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<ManipulatorTester>();
    
    rclcpp::NodeOptions node_options;
    node_options.automatically_declare_parameters_from_overrides(true);
    node->move_group_node = rclcpp::Node::make_shared("move_group_integ_node", node_options);
    node->set_move_group_variables();
    auto executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
    executor->add_node(node);
    executor->add_node(node->move_group_node);

    std::thread exec_thread([&executor]() { executor->spin(); });
    exec_thread.detach();

    RCLCPP_INFO(node->get_logger(), "MoveGroupInterface configured for planning group: %s", node->planning_group_name_.c_str());
    std::this_thread::sleep_for(std::chrono::seconds(2));
    node->plan_and_execute();
    while(not node->trajectory_completed_){
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    }

    rclcpp::shutdown();
    return 0;
}