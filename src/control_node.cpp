#include <ros/ros.h>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_msgs/DisplayTrajectory.h>
#include <moveit_msgs/RobotTrajectory.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/trajectory_processing/iterative_time_parameterization.h>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <Eigen/Core>
#include <Eigen/Dense>

#include <geometry_msgs/Pose.h>
#include <geometry_msgs/PoseArray.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/QuaternionStamped.h>
#include <std_msgs/Float64MultiArray.h>
#include <cmath>
#include <vector>
#include <fstream>
#include <sstream>
#include <Eigen/SVD>

geometry_msgs::Pose pre_goal;
bool in_motion = false;
moveit::planning_interface::MoveGroupInterface* move_group_ptr = nullptr;
double time_accumulated;
double counterrr = 0;
bool first_point_skipped = false;

std::vector<std::tuple<std::vector<geometry_msgs::Pose>, double>> goal_queue;

void goalCallback(const geometry_msgs::PoseArray::ConstPtr& msg) {
    std::vector<geometry_msgs::Pose> waypoints;
    double local_time_accumulated = 0.0;
    counterrr++;

    for (const auto& point : msg->poses) {
        if (!first_point_skipped) 
        {
            first_point_skipped = true;
            continue;
        }
        if (point.position.z == -5.0) {
            local_time_accumulated = point.position.x;
        } 
        else 
        {
            pre_goal = point;
            pre_goal.position.z = point.position.z - 0.027;
            waypoints.push_back(pre_goal);
            waypoints.push_back(point);
            pre_goal.position.z = point.position.z + 0.02;
            waypoints.push_back(pre_goal);
        }
    }

    if (!waypoints.empty()) {
        goal_queue.emplace_back(waypoints, local_time_accumulated);
        ROS_INFO("New goals stored, total goals in queue: %zu, %f", goal_queue.size(), counterrr);
    }
}

void performParabolicMotion(moveit::planning_interface::MoveGroupInterface& move_group, const std::vector<geometry_msgs::Pose>& waypoints, double time_accumulated) {
    ros::Duration(0.005).sleep();
    move_group.setStartStateToCurrentState();

    moveit_msgs::RobotTrajectory trajectory;
    const double fraction = move_group.computeCartesianPath(waypoints, 0.01, 0.0, trajectory);

    if (fraction >= 0.0) {
        robot_trajectory::RobotTrajectory rt(move_group.getCurrentState()->getRobotModel(), "arm");
        rt.setRobotTrajectoryMsg(*move_group.getCurrentState(), trajectory);

        double total_duration = rt.getDuration();
        double scale_factor = (time_accumulated - 0.11) / total_duration;
        moveit_msgs::RobotTrajectory scaled_trajectory;
        rt.getRobotTrajectoryMsg(scaled_trajectory);
        ROS_INFO("scaling factor: %f", scale_factor);

        for (auto& point : scaled_trajectory.joint_trajectory.points) {
            point.time_from_start *= scale_factor;
        }

        rt.setRobotTrajectoryMsg(*move_group.getCurrentState(), scaled_trajectory);
        ROS_INFO("Total duration: %f, scale factor: %f, time_accumulated: %f, new duration: %f", total_duration, scale_factor, time_accumulated, rt.getDuration());

        moveit::planning_interface::MoveGroupInterface::Plan my_plan;
        my_plan.trajectory_ = scaled_trajectory;

        moveit::core::MoveItErrorCode result = move_group.execute(my_plan);

        if (result == moveit::core::MoveItErrorCode::SUCCESS) {
            ROS_INFO("Motion execution successful.");
        } else {
            ROS_ERROR("Failed to execute trajectory with error code: %d", result.val);
        }
    } else {
        ROS_WARN("Could not compute the complete path");
    }
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "control_node");
    ros::NodeHandle node_handle;
    ros::AsyncSpinner spinner(1);
    spinner.start();
    ROS_INFO("STARTING node ...");

    moveit::planning_interface::MoveGroupInterface move_group("arm");
    move_group_ptr = &move_group;

    ros::Subscriber sub_goal = node_handle.subscribe<geometry_msgs::PoseArray>("predicted_ball_position", 1, goalCallback);

    move_group.setPlanningTime(0.2);

    while (ros::ok()) {
        if (!in_motion && !goal_queue.empty()) {
            ROS_INFO("Processing next goal in queue...");
            in_motion = true;

            auto [current_waypoints, current_time_accumulated] = goal_queue.front();
            goal_queue.erase(goal_queue.begin());

            performParabolicMotion(move_group, current_waypoints, current_time_accumulated);
            in_motion = false;
        }
        ros::spinOnce();
    }

    ros::shutdown();
    return 0;
}
