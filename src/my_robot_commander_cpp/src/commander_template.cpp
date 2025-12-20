#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Vector3.h>
#include <my_robot_interfaces/msg/pose_command.hpp>
#include <example_interfaces/msg/bool.hpp>
#include <example_interfaces/msg/float64_multi_array.hpp>
#include <thread>

using MoveGroupInterface = moveit::planning_interface::MoveGroupInterface;
using PlanningSceneInterface = moveit::planning_interface::PlanningSceneInterface;
using Bool = example_interfaces::msg::Bool;
using FloatArray = example_interfaces::msg::Float64MultiArray;
using PoseCmd = my_robot_interfaces::msg::PoseCommand;
using namespace std::placeholders;

class Commander
{
public:
    Commander(std::shared_ptr<rclcpp::Node> node)
    {
        node_ = node;

        // 1. Parallel Callbacks
        callback_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
        auto sub_opt = rclcpp::SubscriptionOptions();
        sub_opt.callback_group = callback_group_;

        arm_ = std::make_shared<MoveGroupInterface>(node_, "arm");
        arm_->setMaxVelocityScalingFactor(1.0);
        arm_->setMaxAccelerationScalingFactor(1.0);
        
        // Print the Reference Frame so we know what X/Y/Z means
        RCLCPP_INFO(node_->get_logger(), "Reference Frame: %s", arm_->getPlanningFrame().c_str());
        
        gripper_ = std::make_shared<MoveGroupInterface>(node_, "gripper");

        // 2. Subscribers
        open_gripper_sub_ = node_->create_subscription<Bool>(
            "open_gripper", 10, std::bind(&Commander::openGripperCallback, this, _1), sub_opt);

        joint_cmd_sub_ = node_->create_subscription<FloatArray>(
            "joint_command", 10, std::bind(&Commander::jointCmdCallback, this, _1), sub_opt);

        pose_cmd_sub_ = node_->create_subscription<PoseCmd>(
            "pose_command", 10, std::bind(&Commander::poseCmdCallback, this, _1), sub_opt);

        pose_cmd_relative_sub_ = node_->create_subscription<PoseCmd>(
            "pose_command_relative", 10, std::bind(&Commander::poseRelativeCmdCallback, this, _1), sub_opt);
    }

    void goToPoseRelativeTarget(double dx, double dy, double dz, 
                                double droll, double dpitch, double dyaw, bool cartesian_path)
    {
        geometry_msgs::msg::Pose current_pose = arm_->getCurrentPose().pose;

        // Local Math
        tf2::Quaternion q_current;
        tf2::fromMsg(current_pose.orientation, q_current);
        
        tf2::Quaternion q_increment;
        q_increment.setRPY(droll, dpitch, dyaw);
        tf2::Quaternion q_final = q_current * q_increment;
        q_final.normalize();

        tf2::Matrix3x3 mat_rot(q_current);
        tf2::Vector3 v_offset(dx, dy, dz);
        tf2::Vector3 v_offset_rotated = mat_rot * v_offset;

        geometry_msgs::msg::Pose target_pose;
        target_pose.position.x = current_pose.position.x + v_offset_rotated.x();
        target_pose.position.y = current_pose.position.y + v_offset_rotated.y();
        target_pose.position.z = current_pose.position.z + v_offset_rotated.z();
        target_pose.orientation = tf2::toMsg(q_final);

        executeTarget(target_pose, cartesian_path);
    }

    void goToPoseTarget(double x, double y, double z, double roll, double pitch, double yaw, bool cartesian_path)
    {
        // 1. Create Orientation
        tf2::Quaternion q; 
        q.setRPY(roll, pitch, yaw); 
        q.normalize();
        
        // 2. Create Target Pose
        geometry_msgs::msg::Pose target_pose; 
        target_pose.position.x = x; 
        target_pose.position.y = y; 
        target_pose.position.z = z; 
        target_pose.orientation = tf2::toMsg(q);
        
        // 3. Log the Absolute Command (Debugging)
        RCLCPP_INFO(node_->get_logger(), "ABS TARGET -> X:%.2f Y:%.2f Z:%.2f | R:%.2f P:%.2f Y:%.2f", 
            x, y, z, roll, pitch, yaw);
        
        executeTarget(target_pose, cartesian_path);
    }

    void executeTarget(const geometry_msgs::msg::Pose& target, bool cartesian)
    {
        arm_->setStartStateToCurrentState();

        // Ensure we are using base_link to avoid confusion
        arm_->setPoseReferenceFrame("base_link");

        if (cartesian) {
            std::vector<geometry_msgs::msg::Pose> waypoints;
            waypoints.push_back(target);
            moveit_msgs::msg::RobotTrajectory trajectory;
            
            // Jazzy Fix: Removed jump_threshold argument
            double fraction = arm_->computeCartesianPath(waypoints, 0.01, trajectory);
            
            if (fraction > 0.9) {
                arm_->execute(trajectory);
                RCLCPP_INFO(node_->get_logger(), "Cartesian Move Success");
            } else {
                RCLCPP_WARN(node_->get_logger(), "Cartesian path failed (%.2f%%)", fraction * 100.0);
            }
        } 
        else {
            arm_->setPoseTarget(target);
            MoveGroupInterface::Plan plan;
            if (arm_->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS) {
                arm_->execute(plan);
                RCLCPP_INFO(node_->get_logger(), "Standard Move Success");
            } else {
                RCLCPP_ERROR(node_->get_logger(), "Planning Failed! (Check if Goal is Reachable)");
            }
        }
    }

    void goToJointTarget(const std::vector<double> &joints) {
        arm_->setStartStateToCurrentState();
        arm_->setJointValueTarget(joints);
        MoveGroupInterface::Plan p;
        if(arm_->plan(p)==moveit::core::MoveItErrorCode::SUCCESS) arm_->execute(p);
    }
    
    void openGripper() { gripper_->setNamedTarget("gripper_open"); gripper_->move(); }
    void closeGripper() { gripper_->setNamedTarget("gripper_closed"); gripper_->move(); }

private:
    void openGripperCallback(const Bool &msg) { if(msg.data) openGripper(); else closeGripper(); }
    void jointCmdCallback(const FloatArray &msg) { if(msg.data.size()==6) goToJointTarget(msg.data); }
    void poseCmdCallback(const PoseCmd &msg) { 
        goToPoseTarget(msg.x, msg.y, msg.z, msg.roll, msg.pitch, msg.yaw, msg.cartesian_path); 
    }
    void poseRelativeCmdCallback(const PoseCmd &msg) { 
        RCLCPP_INFO(node_->get_logger(), "REL CMD -> x=%.2f roll=%.2f", msg.x, msg.roll);
        goToPoseRelativeTarget(msg.x, msg.y, msg.z, msg.roll, msg.pitch, msg.yaw, msg.cartesian_path); 
    }

    std::shared_ptr<rclcpp::Node> node_;
    rclcpp::CallbackGroup::SharedPtr callback_group_;
    std::shared_ptr<MoveGroupInterface> arm_;
    std::shared_ptr<MoveGroupInterface> gripper_;
    rclcpp::Subscription<Bool>::SharedPtr open_gripper_sub_;
    rclcpp::Subscription<FloatArray>::SharedPtr joint_cmd_sub_;
    rclcpp::Subscription<PoseCmd>::SharedPtr pose_cmd_sub_;
    rclcpp::Subscription<PoseCmd>::SharedPtr pose_cmd_relative_sub_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions node_options;
    node_options.parameter_overrides({{"use_sim_time", true}});
    
    auto node = std::make_shared<rclcpp::Node>("commander", node_options);
    auto commander = std::make_shared<Commander>(node);

    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();

    rclcpp::shutdown();
    return 0;
}