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

// Function to read trajectory data from a CSV file while ignoring non-numeric columns as needed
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
        std::vector<std::string> joint_angles;

        // Read all columns (including time in ISO format and trajectory columns)
        while (std::getline(ss, value, ',')) {
            joint_angles.push_back(value);
        }

        if (joint_angles.size() > 1) { // Ensure there's data beyond just the time column
            joint_trajectories.push_back(joint_angles);
        }
    }

    file.close();
    return joint_trajectories;
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "path_CSV");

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
    std::ofstream cartesian_file("planned_path.csv");
    if (!cartesian_file.is_open()) {
        ROS_ERROR("Cannot open output file for Cartesian trajectory.");
        return EXIT_FAILURE;
    }

    // Add header to the output file
    cartesian_file << "Trajectory,Time,Time from Start,x,y,z\n";

    // Read trajectory from the provided file
    std::vector<std::vector<std::string>> joint_trajectories = read_trajectory_from_csv(filename);

    if (joint_trajectories.empty()) {
        ROS_WARN("No data found in file: %s.", filename.c_str());
        return EXIT_FAILURE;
    }

    ROS_INFO("Processing file: %s", filename.c_str());

    for (const auto& trajectory : joint_trajectories) {
        std::map<std::string, double> target_position;
        std::vector<double> joint_values(7, 0.0); // Assuming 7 joints for 'arm'

        // Copy original time in ISO format and trajectory information
        std::string original_time = trajectory[0];
        std::string trajectory_id = trajectory[1];  // Assuming column 1 is "Trajectory"
        std::string time_from_start = trajectory[2]; // Assuming column 2 is "Time from Start"

        // Assign joint values from CSV data (adjust indices as needed based on your CSV structure)
        for (size_t j = 0; j < 7; ++j) {
            target_position["arm_" + std::to_string(j + 1) + "_joint"] = std::stod(trajectory[j + 3]);
            joint_values[j] = std::stod(trajectory[j + 3]);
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

        ROS_INFO("Time: %s, path_x: %f, path_y: %f, path_z: %f", original_time.c_str(), x, y, z);

        // Write data to the CSV file
        cartesian_file << original_time << "," << trajectory_id << "," << time_from_start << ","
                       << x << "," << y << "," << z << "\n";
    }

    cartesian_file.close();
    spinner.stop();

    return EXIT_SUCCESS;
}
