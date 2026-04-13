#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <example_interfaces/msg/bool.hpp>
#include <example_interfaces/msg/float64_multi_array.hpp>
#include <my_robot_interfaces/msg/pose_command.hpp>
#include <my_robot_interfaces/msg/pick_command.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_msgs/msg/collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_msgs/msg/attached_collision_object.hpp>

using MoveGroupInterface = moveit::planning_interface::MoveGroupInterface;
using Bool = example_interfaces::msg::Bool;
using FloatArray = example_interfaces::msg::Float64MultiArray;
using PoseCmd = my_robot_interfaces::msg::PoseCommand;
using PickCmd = my_robot_interfaces::msg::PickCommand;
using namespace std::placeholders;

class Commander
{
public:
    Commander(std::shared_ptr<rclcpp::Node> node, moveit::planning_interface::PlanningSceneInterface &planning_scene_interface, const geometry_msgs::msg::Pose &box_pose)
    {
        node_ = node;
        planning_scene_interface_ = planning_scene_interface;
        box_pose_ = box_pose;

        arm_ = std::make_shared<MoveGroupInterface>(node_, "arm");
        arm_->setMaxVelocityScalingFactor(1.0);
        arm_->setMaxAccelerationScalingFactor(1.0);
        gripper_ = std::make_shared<MoveGroupInterface>(node_, "gripper");

        open_gripper_sub_ = node->create_subscription<Bool>(
            "open_gripper",
            10,
            std::bind(&Commander::OpenGripperCallback, this, _1)
        );

        joint_cmd_sub_ = node->create_subscription<FloatArray>(
            "joint_command",
            10,
            std::bind(&Commander::JointCmdCallback, this, _1)
        );

        pose_cmd_sub_ = node->create_subscription<PoseCmd>(
            "pose_command",
            10,
            std::bind(&Commander::PoseCmdCallback, this, _1)
        );

        pick_box_sub_ = node->create_subscription<PickCmd>(
        "pick_box_command",
        10,
        [this](const PickCmd &msg){
            // Call pickBox using the message coordinates
            this->pickBox(msg.x, msg.y);
        }
        );
    }

    void goToNamedTarget(const std::string &name)
    {
        arm_->setStartStateToCurrentState();
        arm_->setNamedTarget(name);
        planAndExecute(arm_);
    }

    void goToJointTarget(const std::vector<double> &joints)
    {
        arm_->setStartStateToCurrentState();
        arm_->setJointValueTarget(joints);
        planAndExecute(arm_);
    }

    void goToPoseTarget(double x, double y, double z, double roll, double pitch, double yaw, bool cartersian_path = false)
    {
        tf2::Quaternion q;
        q.setRPY(roll, pitch, yaw);
        q = q.normalize();

        geometry_msgs::msg::PoseStamped target_pose;
        target_pose.header.frame_id = "base_link";

        target_pose.pose.position.x = x;
        target_pose.pose.position.y = y;
        target_pose.pose.position.z = z;

        target_pose.pose.orientation.x = q.getX();
        target_pose.pose.orientation.y = q.getY();
        target_pose.pose.orientation.z = q.getZ();
        target_pose.pose.orientation.w = q.getW();

        arm_->setStartStateToCurrentState();

        if (!cartersian_path){
            arm_->setPoseTarget(target_pose);
            planAndExecute(arm_);
        } else{
            std::vector<geometry_msgs::msg::Pose> waypoints;
            waypoints.push_back(target_pose.pose);

            moveit_msgs::msg::RobotTrajectory trajectory;

            const double jump_threshold = 0.0;
            const double eef_step = 0.01;
            double fraction = arm_->computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory);

            if (fraction == 1.0){
                arm_->execute(trajectory);
            }
        }
    }

    void attachBox()
    {
        moveit_msgs::msg::AttachedCollisionObject attached_object;

        attached_object.link_name = "gripper_base_link";   // your end-effector link
        attached_object.object.id = "green_cube";

        attached_object.object.operation = moveit_msgs::msg::CollisionObject::ADD;

        // Allow contact between gripper and object
        attached_object.touch_links = {
            "gripper_base_link"
        };

        planning_scene_interface_.applyAttachedCollisionObject(attached_object);
    }

    void detachBox()
    {
        moveit_msgs::msg::AttachedCollisionObject attached_object;

        attached_object.link_name = "gripper_base_link";
        attached_object.object.id = "green_cube";

        // REMOVE = detach object from gripper
        attached_object.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;

        planning_scene_interface_.applyAttachedCollisionObject(attached_object);

        RCLCPP_INFO(node_->get_logger(), "Box detached from gripper");
    }

    void pickBox(double x, double y)
    {
        double z=0.22;  // height of the box top surface
        RCLCPP_INFO(node_->get_logger(), "Picking box at (%.2f, %.2f, %.2f)", x, y, z);
        
        // Move above the box (cartesian=false)

        goToPoseTarget(box_pose_.position.x, box_pose_.position.y, z + 0.2, 3.14, 0, 0, false);
        // Move straight down to box (cartesian=true)
        goToPoseTarget(box_pose_.position.x, box_pose_.position.y, z, 3.14, 0, 0, true);
        // Close gripper
        halfCloseGripper();
        rclcpp::sleep_for(std::chrono::milliseconds(500));
        attachBox();

        // Lift the box straight up (cartesian=true)
        goToPoseTarget(box_pose_.position.x, box_pose_.position.y, z + 0.2, 3.14, 0, 0, true);

        // Move to new location (cartesian=false)
        goToPoseTarget(x, y, z+0.2, 3.14, 0, 0, false);
        // place the box down (cartesian=true)
        goToPoseTarget(x, y, z, 3.14, 0, 0, true);
        detachBox();
        openGripper();
        // lift the arm
        goToPoseTarget(x, y, z+0.2, 3.14, 0, 0, true);


        box_pose_.position.x = x;
        box_pose_.position.y = y;
        box_pose_.position.z = 0.126;  // reset to original height

        RCLCPP_INFO(node_->get_logger(), "Box picked and placed successfully!");
    }

    void openGripper()
    {
        gripper_->setStartStateToCurrentState();
        gripper_->setNamedTarget("gripper_open");
        planAndExecute(gripper_);
    }

    void closeGripper()
    {
        gripper_->setStartStateToCurrentState();
        gripper_->setNamedTarget("gripper_closed");
        planAndExecute(gripper_);
    }

    void halfCloseGripper()
    {
        gripper_->setStartStateToCurrentState();
        gripper_->setNamedTarget("gripper_half_closed");
        planAndExecute(gripper_);
    }




private:

    moveit::planning_interface::PlanningSceneInterface planning_scene_interface_;
    geometry_msgs::msg::Pose box_pose_;

    // void planAndExecute(const std::shared_ptr<MoveGroupInterface> &interface){
    //     MoveGroupInterface::Plan plan;
    //     bool success = (interface->plan(plan)== moveit::core::MoveItErrorCode::SUCCESS);

    //     if (success){
    //         interface->execute(plan);
    //     }
    // }

    void planAndExecute(const std::shared_ptr<MoveGroupInterface> &interface){
        interface->move();   // directly execute, planning happens internally
    }

    void OpenGripperCallback(const Bool &msg)
    {
        if (msg.data) {
            openGripper();
        } else {
            closeGripper();
        }
    }

    void JointCmdCallback(const FloatArray &msg)
    {
        auto joints = msg.data;
        if (joints.size() == 6) {
            goToJointTarget(joints);
        }
    }

    void PoseCmdCallback(const PoseCmd &msg)
    {
        goToPoseTarget(
            msg.x, msg.y, msg.z,
            msg.roll, msg.pitch, msg.yaw,
            msg.cartesian_path
        );
    }

    std::shared_ptr<rclcpp::Node> node_;
    std::shared_ptr<MoveGroupInterface> arm_;
    std::shared_ptr<MoveGroupInterface> gripper_;

    rclcpp::Subscription<Bool>::SharedPtr open_gripper_sub_;
    rclcpp::Subscription<FloatArray>::SharedPtr joint_cmd_sub_;
    rclcpp::Subscription<PoseCmd>::SharedPtr pose_cmd_sub_;
    rclcpp::Subscription<PickCmd>::SharedPtr pick_box_sub_;
};


int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    // Create planning scene interface
    moveit::planning_interface::PlanningSceneInterface planning_scene_interface;

    // Define a cube
    moveit_msgs::msg::CollisionObject collision_object;
    collision_object.header.frame_id = "base_link";  // same as your marker
    collision_object.id = "green_cube";

    shape_msgs::msg::SolidPrimitive box;
    box.type = box.BOX;
    box.dimensions = {0.05, 0.05, 0.05};  // cube size

    geometry_msgs::msg::Pose box_pose;
    box_pose.position.x = 0.7;
    box_pose.position.y = 0.0;
    box_pose.position.z = 0.126;  // half the height
    box_pose.orientation.w = 1.0;

    collision_object.primitives.push_back(box);
    collision_object.primitive_poses.push_back(box_pose);
    collision_object.operation = collision_object.ADD;

    // Add the cube to MoveIt planning scene
    planning_scene_interface.applyCollisionObject(collision_object);

    auto node = std::make_shared<rclcpp::Node>("commander");
    auto commander = Commander(node, planning_scene_interface, box_pose);
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
