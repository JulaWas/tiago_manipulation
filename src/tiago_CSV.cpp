#include <ros/ros.h>
#include <moveit/move_group_interface/move_group_interface.h>
#include <fstream>
#include <iostream>
#include <sstream>
#include <vector>
#include <geometry_msgs/PoseStamped.h>
#include <map>
#include <Eigen/Geometry>
#include <Eigen/Dense>

// Function to read trajectory data from a CSV file
std::vector<std::vector<std::string>> read_trajectory_from_csv(const std::string& filename) {
    std::ifstream file(filename);
    std::string line;
    std::vector<std::vector<std::string>> joint_trajectories;

    if (!file.is_open()) {
        std::cerr << "Cannot open file: " << filename << std::endl;
        return joint_trajectories;
    }

    // Skip the header
    std::getline(file, line);

    while (std::getline(file, line)) {
        std::stringstream ss(line);
        std::string value;
        std::vector<std::string> joint_data;

        // Read all columns (including the time in ISO format)
        while (std::getline(ss, value, ',')) {
            joint_data.push_back(value);
        }

        if (!joint_data.empty()) {
            joint_trajectories.push_back(joint_data);
        }
    }

    file.close();
    return joint_trajectories;
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "tiago_CSV");

    if (argc < 2) {
        ROS_ERROR("Please provide the path to the trajectory file as an argument.");
        return EXIT_FAILURE;
    }

    std::string filename = argv[1];

    ros::NodeHandle nh;
    ros::AsyncSpinner spinner(1);
    spinner.start();

    moveit::planning_interface::MoveGroupInterface group_arm("arm");

    group_arm.setMaxVelocityScalingFactor(1.0);

    // Output file for Cartesian trajectory
    std::ofstream cartesian_file("cartesian_trajectory.csv", std::ios_base::app);
    if (!cartesian_file.is_open()) {
        ROS_ERROR("Cannot open output file for Cartesian trajectory.");
        return EXIT_FAILURE;
    }

    // Add header if the file is empty
    std::ifstream check_file("cartesian_trajectory.csv");
    check_file.seekg(0, std::ios::end);
    if (check_file.tellg() == 0) {
        cartesian_file << "LP,Time,tiago_x,tiago_y,tiago_z\n";
    }
    check_file.close();

    // Read trajectory from the provided file
    std::vector<std::vector<std::string>> joint_trajectories = read_trajectory_from_csv(filename);

    if (joint_trajectories.empty()) {
        ROS_WARN("No data found in file: %s.", filename.c_str());
        return EXIT_FAILURE;
    }

    ROS_INFO("Processing file: %s", filename.c_str());

    for (size_t i = 0; i < joint_trajectories.size(); ++i) {
        std::map<std::string, double> target_position;
        std::vector<double> joint_values(7, 0.0); // Assuming 7 joints for the `arm`

        // Extract original time in ISO format
        std::string original_time = joint_trajectories[i][0];

        // Extract and set joint values from the CSV (assuming columns start at index 1 for joint values)
        for (size_t j = 0; j < 7; ++j) {
            target_position["arm_" + std::to_string(j + 1) + "_joint"] = std::stod(joint_trajectories[i][j + 1]);
            joint_values[j] = std::stod(joint_trajectories[i][j + 1]);
        }

        group_arm.setStartStateToCurrentState();
        group_arm.setJointValueTarget(target_position);

        moveit::core::RobotStatePtr current_state = group_arm.getCurrentState();
        const moveit::core::JointModelGroup* joint_model_group = current_state->getJointModelGroup("arm");

        current_state->setJointGroupPositions(joint_model_group, joint_values);

        // Get end-effector position
        const Eigen::Isometry3d& end_effector_state = current_state->getGlobalLinkTransform(group_arm.getEndEffectorLink());
        double x = end_effector_state.translation().x();
        double y = end_effector_state.translation().y();
        double z = end_effector_state.translation().z();

        ROS_INFO("Time: %s, x: %f, y: %f, z: %f", original_time.c_str(), x, y, z);

        // Write data to the CSV file
        cartesian_file << i << "," << original_time << "," << x << "," << y << "," << z << "\n";
    }

    cartesian_file.close();
    spinner.stop();

    return EXIT_SUCCESS;
}
