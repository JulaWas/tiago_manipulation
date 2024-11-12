#include <ros/ros.h>
#include <gazebo_msgs/ModelStates.h>
#include <gazebo_msgs/GetPhysicsProperties.h>
#include <geometry_msgs/QuaternionStamped.h>
#include <geometry_msgs/PoseArray.h>
#include <visualization_msgs/Marker.h>

#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <Eigen/Dense>

using Eigen::MatrixXd;
using Eigen::VectorXd;


class BallPredictor {

public:
    BallPredictor(ros::NodeHandle& nh) : restitution(1.0), zBounceHeight(0.6) {
        getGravityValue(nh);

        ballStateSub_ = nh.subscribe("/gazebo/model_states", 1, &BallPredictor::ballStateCallback, this);
        predictedPosPub_ = nh.advertise<geometry_msgs::PoseArray>("/predicted_ball_position", 1);
        normalVectorPub_ = nh.advertise<visualization_msgs::Marker>("/visualization_marker", 1);
        timer_ = nh.createTimer(ros::Duration(0.01), &BallPredictor::predictAndPublish, this);

        // Dimension of the state [x, y, z, v_x, v_y, v_z].
        x_ = VectorXd::Zero(6);
        F_ = MatrixXd::Identity(6, 6);
        H_ = MatrixXd::Identity(6, 6);
        R_ = MatrixXd::Identity(6, 6) * 0.0001;
        Q_ = MatrixXd::Identity(6, 6) * 0.01;
        P_ = MatrixXd::Identity(6, 6);

        double dt = 0.01;
        F_(0, 3) = dt;
        F_(1, 4) = dt;
        F_(2, 5) = dt;
        F_(5, 5) = 1;

        B_ = MatrixXd::Zero(6, 1);
        B_(2, 0) = gravity * 0.5 * dt * dt;
        B_(5, 0) = gravity * dt;
        u_ = VectorXd::Constant(1, 1.0);
        x_pred = VectorXd(6);
        z_ = VectorXd(6);
    }

    void getGravityValue(ros::NodeHandle& nh) {
        ros::ServiceClient client = nh.serviceClient<gazebo_msgs::GetPhysicsProperties>("/gazebo/get_physics_properties");
        gazebo_msgs::GetPhysicsProperties srv;
        if (client.call(srv)) {
            gravity = srv.response.gravity.z;
            ROS_INFO("Gravity value retrieved: %f", gravity);
        } else {
            ROS_ERROR("Failed to call service /gazebo/get_physics_properties");
            gravity = -9.81;
        }
    }

    void resetEstimator(const geometry_msgs::Pose& pose, const geometry_msgs::Twist& twist) {
        x_(0) = pose.position.x;
        x_(1) = pose.position.y;
        x_(2) = pose.position.z;
        x_(3) = twist.linear.x;
        x_(4) = twist.linear.y;
        x_(5) = twist.linear.z;
        P_ = MatrixXd::Identity(6, 6) * 0.1;
    }

    void ballStateCallback(const gazebo_msgs::ModelStates::ConstPtr& msg) {
        int ballIndex = -1;
        for (size_t i = 0; i < msg->name.size(); ++i) {
            if (msg->name[i] == "ball") {
                ballIndex = i;
                break;
            }
        }
        if (ballIndex == -1) return;

        velocity_z = msg->twist[ballIndex].linear.z;

        if (start_up) {
            start_up = false;
            flag = true;
            resetEstimator(msg->pose[ballIndex], msg->twist[ballIndex]);
        }
        else if ((velocity_z > 0 && prev_vel_z <= 0)) {
            resetEstimator(msg->pose[ballIndex], msg->twist[ballIndex]);
            flag = true;
        }
        else{
            z_ << msg  ->pose[ballIndex].position.x, 
                msg->pose[ballIndex].position.y, 
                msg->pose[ballIndex].position.z,
                msg->twist[ballIndex].linear.x,
                msg->twist[ballIndex].linear.y, 
                msg->twist[ballIndex].linear.z;

            // Kalman filter update
            y_ = z_ - H_ * x_; // Innovation
            S_ = H_ * P_ * H_.transpose() + R_; // Innovation covariance
            K_ = P_ * H_.transpose() * S_.inverse(); // Kalman Gain

            x_ = x_ + K_ * y_;
            P_ = (MatrixXd::Identity(x_.size(), x_.size()) - K_ * H_) * P_;
        }
        prev_vel_z = velocity_z;
    }

    tf2::Quaternion calculateGripperOrientation(const VectorXd& predictedState) {
        tf2::Quaternion orientation;
        double height = 1.0;

        double diff_x = predictedState(0) - REFERENCE_X;
        double diff_y = predictedState(1) - REFERENCE_Y;

        double roll = M_PI/2 + atan2(diff_y, height);
        double pitch = atan2(diff_x, height)*(-1);
        double yaw = 0.0;

        geometry_msgs::QuaternionStamped orientation_msg;
        orientation_msg.quaternion = tf2::toMsg(orientation);
        orientation_msg.header.stamp = ros::Time::now();
        
        orientation.setRPY(roll, pitch, yaw);
        return orientation;
    }

    void publishVectorAsArrow(const tf2::Vector3& vector, const std::string& ns, const Eigen::VectorXd& predictedState, int color, int id) {
        visualization_msgs::Marker marker;
        marker.header.frame_id = "odom";
        marker.header.stamp = ros::Time::now();
        marker.ns = ns;
        marker.id = id;
        marker.type = visualization_msgs::Marker::ARROW;
        marker.action = visualization_msgs::Marker::ADD;
        marker.pose.position.x = predictedState(0);
        marker.pose.position.y = predictedState(1);
        marker.pose.position.z = predictedState(2);

        tf2::Quaternion quat = tf2::shortestArcQuat(tf2::Vector3(0, 0, 1), vector);
        quat.normalize();
        marker.pose.orientation = tf2::toMsg(quat);

        marker.scale.x = vector.length() * 0.1; // Scale length by vector's magnitude
        marker.scale.y = 0.02; // Width of the arrow
        marker.scale.z = 0.02; // Height of the arrow
        marker.color.a = 1.0; // Alpha is necessary to see the arrow
        marker.color.r = (color >> 16) & 0xFF;
        marker.color.g = (color >> 8) & 0xFF;
        marker.color.b = color & 0xFF;

        normalVectorPub_.publish(marker);
    }

    // void simulateBounce(VectorXd& predictedState) {
    //     // ROS_INFO("Velocity before bounce: [%f, %f, %f]", predictedState(3), predictedState(4), predictedState(5));
    //     tf2::Quaternion gripperOrientation = calculateGripperOrientation(predictedState);

    //     tf2::Matrix3x3 orient(gripperOrientation);
    //     double roll, pitch, yaw;
    //     orient.getRPY(roll, pitch, yaw);

    //     double vx = predictedState(3);
    //     double vy = predictedState(4);
    //     double vz = predictedState(5);

    //     predictedState(3) = restitution * (vx * cos(pitch) + vz * sin(pitch)); // New vx
    //     predictedState(4) = restitution * (vy * cos(roll) - vz * sin(roll));   // New vy
    //     predictedState(5) = -restitution * (vz * cos(pitch) * cos(roll) - vx * sin(pitch) - vy * sin(roll));
    // }

    void simulateBounce(VectorXd& predictedState) {
        tf2::Quaternion orientation = calculateGripperOrientation(predictedState);
        double roll, pitch, yaw;
        tf2::Matrix3x3(orientation).getRPY(roll, pitch, yaw);

        tf2::Vector3 normalVector = tf2::Matrix3x3(orientation) * tf2::Vector3(0, 1, 0);
        Eigen::Vector3d velocity(predictedState(3), predictedState(4), predictedState(5));
        Eigen::Vector3d normalEigen(normalVector.x(), normalVector.y(), normalVector.z());
        double dot_product = velocity.dot(normalEigen);

        Eigen::Vector3d reflectedVelocity = velocity - 2 * restitution * dot_product * normalEigen;

        predictedState(3) = reflectedVelocity.x();
        predictedState(4) = reflectedVelocity.y();
        predictedState(5) = reflectedVelocity.z();
    }

    double predictFuturePosition(VectorXd& x_pred) {
        time_accumulated = 0.0;
        while (true) {
            x_pred = F_ * x_pred + B_ * u_;
            //PosePublisher(x_pred);
            if (x_pred(2) <= zBounceHeight && x_pred(5) < 0) {
                return time_accumulated;
            }
            else { time_accumulated = 2 * fabs(x_pred(5)) / fabs(gravity); }
            // PosePublisher(x_pred);
        }
    }

    void predictArrayPositions() {
        geometry_msgs::PoseArray poseArray;
        poseArray.header.stamp = ros::Time::now();
        poseArray.header.frame_id = "odom";
        geometry_msgs::Pose pose;

        x_pred = x_;
        for (int i = 0; i < number_of_points; i++) {
            double time_to_reach = predictFuturePosition(x_pred);

            pose.position.x = x_pred(0) - 0.2;
            pose.position.y = x_pred(1);
            pose.position.z = x_pred(2);
            tf2::Quaternion orientation = calculateGripperOrientation(x_pred);
            pose.orientation = tf2::toMsg(orientation);
            poseArray.poses.push_back(pose);

            pose.position.x = time_accumulated;
            pose.position.y = -5.0;
            pose.position.z = -5.0;
            pose.orientation.x = 0.0;
            pose.orientation.y = 0.0;
            pose.orientation.z = 0.0;
            pose.orientation.w = 0.0;
            poseArray.poses.push_back(pose);

            simulateBounce(x_pred);
        }
        predictedPosPub_.publish(poseArray);
        poseArray.poses.clear();
    }

    void predictAndPublish(const ros::TimerEvent&) {
        // Prediction
        if (flag){ // Bounce
            predictArrayPositions();
            flag = false;
            return;
        }
        x_ = F_ * x_ + B_ * u_;
        P_ = F_ * P_ * F_.transpose() + Q_;
        // simulateBounce(x_);
    }

    private:
    ros::Subscriber ballStateSub_;
    ros::Publisher predictedPosPub_;
    ros::Publisher normalVectorPub_;
    ros::Timer timer_;
    VectorXd x_pred; // Predicted state vector
    VectorXd x_; // State vector
    MatrixXd F_; // State transition matrix
    MatrixXd H_; // Observation matrix
    MatrixXd R_; // Measurement noise matrix
    MatrixXd Q_; // Process noise matrix
    MatrixXd P_; // Error covariance matrix
    MatrixXd B_; // Control matrix for gravity
    VectorXd u_; // Control vector for gravity
    VectorXd z_; // Measurement vector
    VectorXd y_; // Innovation vector
    MatrixXd S_; // Innovation covariance matrix
    MatrixXd K_; // Kalman Gain matrix

    bool flag = false, start_up = true;
    double gravity, restitution, time_accumulated, zBounceHeight, velocity_z = 0, prev_vel_z = 0;
    
    const double REFERENCE_X = 0.9;
    const double REFERENCE_Y = -0.2;
    const int number_of_points = 1;
    };


    int main(int argc, char** argv) {
    ros::init(argc, argv, "kalman_estimation");
    ros::NodeHandle nh;
    BallPredictor predictor(nh);
    ros::spin();
    return 0;
    }