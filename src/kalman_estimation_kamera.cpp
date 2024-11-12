#include <ros/ros.h>
#include <gazebo_msgs/GetPhysicsProperties.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PoseArray.h>
#include <visualization_msgs/Marker.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <Eigen/Dense>

using Eigen::MatrixXd;
using Eigen::VectorXd;
geometry_msgs::PointStamped pointStamped;

class BallPredictor {
public:
    BallPredictor(ros::NodeHandle& nh) : restitution_(0.9), bounce_height_(0.6) {
        getGravity(nh);

        ball_state_sub_ = nh.subscribe("/real_ball_position", 1, &BallPredictor::ballStateCallback, this);
        predicted_pos_pub_ = nh.advertise<geometry_msgs::PoseArray>("/predicted_ball_position", 1);
        xxx = nh.advertise<geometry_msgs::PointStamped>("/check", 1);
        timer_ = nh.createTimer(ros::Duration(0.01), &BallPredictor::predictAndPublish, this);
        marker_pub_ = nh.advertise<visualization_msgs::Marker>("/visualization_marker", 1);

        x_ = VectorXd::Zero(6);
        x_pred_ = VectorXd(6);

        F_ = MatrixXd::Identity(6, 6);
        double dt = 0.01;
        F_(0, 3) = dt; // x = x + vx * dt
        F_(1, 4) = dt; // y = y + vy * dt
        F_(2, 5) = dt; // z = z + vz * dt

        B_ = MatrixXd::Zero(6, 1);
        B_(2, 0) = 0.5 * gravity_ * dt * dt;
        B_(5, 0) = gravity_ * dt;

        u_ = VectorXd::Ones(1);

        H_ = MatrixXd::Zero(3, 6);
        H_(0, 0) = 1.0;
        H_(1, 1) = 1.0;
        H_(2, 2) = 1.0;

        R_ = MatrixXd::Identity(3, 3) * 0.001;
        Q_ = MatrixXd::Identity(6, 6) * 0.1;
        P_ = MatrixXd::Identity(6, 6);

        prev_z_ = VectorXd::Zero(3);
        prev_time_ = ros::Time::now().toSec();
    }

private:
    void getGravity(ros::NodeHandle& nh) {
        ros::ServiceClient client = nh.serviceClient<gazebo_msgs::GetPhysicsProperties>("/gazebo/get_physics_properties");
        gazebo_msgs::GetPhysicsProperties srv;
        if (client.call(srv)) {
            gravity_ = srv.response.gravity.z;
            ROS_INFO("Gravity: %f", gravity_);
        } else {
            ROS_ERROR("Failed to call /gazebo/get_physics_properties");
            gravity_ = -9.81;
        }
    }

    tf2::Quaternion calculateOrientation(const VectorXd& predicted_state) {
        tf2::Quaternion orientation;
        double height = 1.0;
        double diff_x = predicted_state(0) - reference_x_;
        double diff_y = predicted_state(1) - reference_y_;
        double roll = M_PI / 2 + atan2(diff_y, height);
        double pitch = -atan2(diff_x, height);
        orientation.setRPY(roll, pitch, 0.0);
        return orientation;
    }

    void simulateBounce(VectorXd& x_pred) {
        tf2::Quaternion orientation = calculateOrientation(x_pred);
        double roll, pitch, yaw;
        tf2::Matrix3x3(orientation).getRPY(roll, pitch, yaw);

        tf2::Vector3 normalVector = tf2::Matrix3x3(orientation) * tf2::Vector3(0, 1, 0);

        Eigen::Vector3d velocity(x_pred(3), x_pred(4), x_pred(5));

        Eigen::Vector3d normalEigen(normalVector.x(), normalVector.y(), normalVector.z());
        double dot_product = velocity.dot(normalEigen);

        Eigen::Vector3d reflectedVelocity = velocity - 2 * restitution_ * dot_product * normalEigen;

        x_pred(3) = reflectedVelocity.x();
        x_pred(4) = reflectedVelocity.y();
        x_pred(5) = reflectedVelocity.z();

        // --- Publikowanie markerów do RViz ---
        ros::Time current_time = ros::Time::now();
        std::string frame_id = "odom";  // Upewnij się, że używasz poprawnej ramki odniesienia

        // Punkt startowy (pozycja piłki)
        geometry_msgs::Point start_point;
        start_point.x = x_pred(0);
        start_point.y = x_pred(1);
        start_point.z = x_pred(2);

        // // 1. Marker dla wektora normalnego
        // visualization_msgs::Marker normal_marker;
        // normal_marker.header.frame_id = frame_id;
        // normal_marker.header.stamp = current_time;
        // normal_marker.ns = "vectors";
        // normal_marker.id = 0;
        // normal_marker.type = visualization_msgs::Marker::ARROW;
        // normal_marker.action = visualization_msgs::Marker::ADD;
        // normal_marker.scale.x = 0.01;  // Grubość strzałki
        // normal_marker.scale.y = 0.02;  // Szerokość głowicy
        // normal_marker.scale.z = 0.02;   // Długość głowicy
        // normal_marker.color.r = 1.0;
        // normal_marker.color.g = 0.0;
        // normal_marker.color.b = 0.0;
        // normal_marker.color.a = 1.0;

        // geometry_msgs::Point end_point_normal;
        // end_point_normal.x = start_point.x + normalEigen(0);
        // end_point_normal.y = start_point.y + normalEigen(1);
        // end_point_normal.z = start_point.z + normalEigen(2);

        // normal_marker.points.push_back(start_point);
        // normal_marker.points.push_back(end_point_normal);

        // marker_pub_.publish(normal_marker);

        // // 2. Marker dla prędkości przed odbiciem
        // visualization_msgs::Marker velocity_marker;
        // velocity_marker.header.frame_id = frame_id;
        // velocity_marker.header.stamp = current_time;
        // velocity_marker.ns = "vectors";
        // velocity_marker.id = 1;
        // velocity_marker.type = visualization_msgs::Marker::ARROW;
        // velocity_marker.action = visualization_msgs::Marker::ADD;
        // velocity_marker.scale.x = 0.01;
        // velocity_marker.scale.y = 0.02;
        // velocity_marker.scale.z = 0.02;
        // velocity_marker.color.r = 0.0;
        // velocity_marker.color.g = 1.0;
        // velocity_marker.color.b = 0.0;
        // velocity_marker.color.a = 1.0;

        // geometry_msgs::Point end_point_velocity;
        // end_point_velocity.x = start_point.x + velocity(0);
        // end_point_velocity.y = start_point.y + velocity(1);
        // end_point_velocity.z = start_point.z + velocity(2);

        // velocity_marker.points.push_back(start_point);
        // velocity_marker.points.push_back(end_point_velocity);

        // marker_pub_.publish(velocity_marker);

        // 3. Marker dla prędkości po odbiciu
        // visualization_msgs::Marker reflected_velocity_marker;
        // reflected_velocity_marker.header.frame_id = frame_id;
        // reflected_velocity_marker.header.stamp = current_time;
        // reflected_velocity_marker.ns = "vectors";
        // reflected_velocity_marker.id = 2;
        // reflected_velocity_marker.type = visualization_msgs::Marker::ARROW;
        // reflected_velocity_marker.action = visualization_msgs::Marker::ADD;
        // reflected_velocity_marker.scale.x = 0.01;
        // reflected_velocity_marker.scale.y = 0.02;
        // reflected_velocity_marker.scale.z = 0.02;
        // reflected_velocity_marker.color.r = 0.0;
        // reflected_velocity_marker.color.g = 0.0;
        // reflected_velocity_marker.color.b = 1.0;
        // reflected_velocity_marker.color.a = 1.0;

        // geometry_msgs::Point end_point_reflected_velocity;
        // end_point_reflected_velocity.x = start_point.x + reflectedVelocity(0);
        // end_point_reflected_velocity.y = start_point.y + reflectedVelocity(1);
        // end_point_reflected_velocity.z = start_point.z + reflectedVelocity(2);

        // reflected_velocity_marker.points.push_back(start_point);
        // reflected_velocity_marker.points.push_back(end_point_reflected_velocity);

        // marker_pub_.publish(reflected_velocity_marker);
    }

    void ballStateCallback(const geometry_msgs::PointStamped::ConstPtr& msg) {
        double current_time = msg->header.stamp.toSec();

        VectorXd current_position(3);
        current_position << msg->point.x, msg->point.y, msg->point.z;

        if (start_up_) 
        {
            start_up_ = false;
            x_ << msg->point.x, msg->point.y, msg->point.z, 0.0, 0.0, 0.0;
            P_ = MatrixXd::Identity(6, 6) * 0.01;
            ready_ = true;
            // ROS_INFO("START *****************************");
        } 
        else 
        {
            if ((current_position(2) < (bounce_height_ + 0.08)) && !flag_) 
            {
                ROS_INFO("*************** Bounce detected ***************");
                ROS_INFO("PRZED x: %f, y: %f, z: %f, vx: %f, vy: %f, vz: %f", x_(0), x_(1), x_(2), x_(3), x_(4), x_(5));
                simulateBounce(x_);
                ROS_INFO("---------------- x: %f, y: %f, z: %f, vx: %f, vy: %f, vz: %f", x_(0), x_(1), x_(2), x_(3), x_(4), x_(5));
                P_ = MatrixXd::Identity(6, 6) * 0.01;
                flag_ = true;
                ready_ = true;
            }

            if ((current_position(2) > (bounce_height_ + 0.1))) 
            {
                flag_ = false;
            }

            z_ = current_position;

            y_ = z_ - H_ * x_;
            S_ = H_ * P_ * H_.transpose() + R_;
            K_ = P_ * H_.transpose() * S_.inverse();

            x_ = x_ + K_ * y_;
            P_ = (MatrixXd::Identity(x_.size(), x_.size()) - K_ * H_) * P_;
        }
        prev_z_ = current_position;
        prev_time_ = current_time;
    }

    double predictFuturePosition(VectorXd& x_pred) {
        time_accumulated = 0.0;
        while (true) {
            x_pred = F_ * x_pred + B_ * u_;

            pointStamped.header.stamp = ros::Time::now();
            pointStamped.header.frame_id = "odom";
            pointStamped.point.x = x_pred(0);
            pointStamped.point.y = x_pred(1);
            pointStamped.point.z = x_pred(2);

            xxx.publish(pointStamped);

            ROS_INFO("x: %f, y: %f, z: %f, vx: %f, vy: %f, vz: %f", x_pred(0), x_pred(1), x_pred(2), x_pred(3), x_pred(4), x_pred(5));
            if (x_pred(2) <= bounce_height_ && x_pred(5) < 0) 
            {
                ROS_INFO("______________ SENT x: %f, y: %f, z: %f, vx: %f, vy: %f, vz: %f", x_pred(0), x_pred(1), x_pred(2), x_pred(3), x_pred(4), x_pred(5));
                return time_accumulated;

            }
            else 
            { 
                time_accumulated = 2 * fabs(x_pred(5)) / fabs(gravity_); 
                // ROS_INFO("++++++++++++++++++++ TIME: %f", time_accumulated);
            }
        }
    }

    void predictArrayPositions() {
        geometry_msgs::PoseArray poseArray;
        poseArray.header.stamp = ros::Time::now();
        poseArray.header.frame_id = "odom";
        geometry_msgs::Pose pose;

        x_pred_ = x_;
        ROS_INFO("!!!!!!!!!!!!!!!!!!! x: %f, y: %f, z: %f, vx: %f, vy: %f, vz: %f", x_pred_(0), x_pred_(1), x_pred_(2), x_pred_(3), x_pred_(4), x_pred_(5));

        double time_to_reach = predictFuturePosition(x_pred_);

        pose.position.x = x_pred_(0) - 0.2;
        pose.position.y = x_pred_(1);
        pose.position.z = x_pred_(2);
        tf2::Quaternion orientation = calculateOrientation(x_pred_);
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

        predicted_pos_pub_.publish(poseArray);
        poseArray.poses.clear();
    }

    void predictAndPublish(const ros::TimerEvent&) {
        x_ = F_ * x_ + B_ * u_;
        P_ = F_ * P_ * F_.transpose() + Q_;
        // ROS_INFO("*** PREDICT_PUBLISH x: %f, y: %f, z: %f, vx: %f, vy: %f, vz: %f", x_(0), x_(1), x_(2), x_(3), x_(4), x_(5));

        if (ready_){
            predictArrayPositions();
            ready_ = false;
            return;
        }

        // pointStamped.header.stamp = ros::Time::now();
        // pointStamped.header.frame_id = "odom";
        // pointStamped.point.x = x_(0);
        // pointStamped.point.y = x_(1);
        // pointStamped.point.z = x_(2);

        // predicted_pos_pub_.publish(pointStamped);
    }

    ros::Subscriber ball_state_sub_;
    ros::Publisher predicted_pos_pub_;
    ros::Publisher marker_pub_;
    ros::Publisher xxx;

    ros::Timer timer_;
    VectorXd x_, x_pred_, z_, prev_z_;
    VectorXd u_, y_;
    MatrixXd F_, H_, R_, Q_, P_, B_;
    MatrixXd K_, S_;
    double gravity_, restitution_, prev_time_;
    bool start_up_ = true, flag_=false, ready_=false;;
    const double reference_x_ = 0.9;
    const double reference_y_ = -0.2;
    const int number_of_points = 1;
    double bounce_height_, time_accumulated;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "kalman_estimation_kamera");
    ros::NodeHandle nh;
    BallPredictor predictor(nh);
    ros::spin();
    return 0;
}
