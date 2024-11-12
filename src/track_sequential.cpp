// C++ standard headers
#include <string>
#include <mutex>

// ROS headers
#include <ros/ros.h>
#include <image_transport/image_transport.h>
#include <sensor_msgs/CameraInfo.h>
#include <geometry_msgs/PointStamped.h>
#include <sensor_msgs/image_encodings.h>
#include <ros/topic.h>
#include <geometry_msgs/TransformStamped.h>
#include <sensor_msgs/Image.h>
#include <tf/transform_listener.h>
#include <gazebo_msgs/ModelStates.h>

// OpenCV headers
#include <opencv2/highgui/highgui.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgproc/imgproc.hpp>

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////

static const std::string cameraFrame     = "/xtion_rgb_optical_frame";
static const std::string cameraInfoTopic = "/xtion/rgb/camera_info";

// Intrinsic parameters of the camera
cv::Mat cameraIntrinsics;
geometry_msgs::PointStamped pointStamped;
// geometry_msgs::PointStamped gazeboPointStamped;

class TrackSequential
{
public:
    TrackSequential(ros::NodeHandle nh_);
    ~TrackSequential();
    image_transport::ImageTransport _imageTransport;
    image_transport::Subscriber image_sub;
    image_transport::Subscriber depth_sub;
    ros::Publisher point_pub;
    ros::Publisher real_pub;
    // ros::Publisher gaz_pub;
    tf::TransformListener tf_listener;
    cv::Mat depth_image;
    std::mutex depth_mutex;
    // ros::Subscriber ballStateSub;

protected:
    void imageCB(const sensor_msgs::ImageConstPtr& msg);
    void depthCB(const sensor_msgs::ImageConstPtr& msg);
    void ImageProcessing();
    void ContourDetection(cv::Mat thresh_in, cv::Mat &output_);
    void calculateCoordinates(geometry_msgs::PointStamped& camera_point);
    void ballStateCallback(const gazebo_msgs::ModelStates::ConstPtr& msg);

private:
    cv::Mat img_bgr;
};

// const std::string win1 = "Live Camera Feed";
const std::string win2 = "Threshold Difference";

TrackSequential::TrackSequential(ros::NodeHandle nh_): _imageTransport(nh_)
{
    image_sub = _imageTransport.subscribe("xtion/rgb/image_raw", 1, &TrackSequential::imageCB, this);
    depth_sub = _imageTransport.subscribe("xtion/depth_registered/image_raw", 1, &TrackSequential::depthCB, this);
    point_pub = nh_.advertise<geometry_msgs::PointStamped>("look_to_point", 1);
    real_pub = nh_.advertise<geometry_msgs::PointStamped>("real_ball_position", 1);
    // gaz_pub = nh_.advertise<geometry_msgs::PointStamped>("gazebo_ball_position", 1);
    // ballStateSub = nh_.subscribe("/gazebo/model_states", 1, &TrackSequential::ballStateCallback, this);

    // cv::namedWindow(win1, cv::WINDOW_FREERATIO);
}

TrackSequential::~TrackSequential()
{
    // cv::destroyWindow(win1);
    cv::destroyWindow(win2);
}

// void TrackSequential::ballStateCallback(const gazebo_msgs::ModelStates::ConstPtr& msg) 
// {
//     gazeboPointStamped.point.x = msg->pose[2].position.x;
//     gazeboPointStamped.point.y = msg->pose[2].position.y;
//     gazeboPointStamped.point.z = msg->pose[2].position.z;
// }


void TrackSequential::imageCB(const sensor_msgs::ImageConstPtr& msg)
{
    cv_bridge::CvImagePtr cvPtr;
    try
    {
        cvPtr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
    }
    catch (cv_bridge::Exception& e)
    {
        ROS_ERROR("cv_bridge exception in imageCB: %s", e.what());
        return;
    }
    cvPtr->image.copyTo(img_bgr);
    this->ImageProcessing();
}

void TrackSequential::depthCB(const sensor_msgs::ImageConstPtr& msg)
{
    cv_bridge::CvImagePtr cvPtr;
    try
    {
        cvPtr = cv_bridge::toCvCopy(msg, msg->encoding);
        std::lock_guard<std::mutex> lock(depth_mutex);
        cvPtr->image.copyTo(depth_image);
    }
    catch (cv_bridge::Exception& e)
    {
        ROS_ERROR("cv_bridge exception in depthCB: %s", e.what());
        return;
    }
}

void TrackSequential::ImageProcessing()
{
    cv::Mat img_hsv;
    cv::cvtColor(img_bgr, img_hsv, cv::COLOR_BGR2HSV);

    cv::Mat mask1, mask2;
    cv::inRange(img_hsv, cv::Scalar(0, 120, 70), cv::Scalar(10, 255, 255), mask1);
    cv::inRange(img_hsv, cv::Scalar(170, 120, 70), cv::Scalar(180, 255, 255), mask2);

    cv::Mat mask = mask1 | mask2;

    this->ContourDetection(mask, img_bgr);
    // cv::imshow(win1, img_bgr);
    cv::imshow(win2, mask);

    cv::waitKey(1);
}

void TrackSequential::ContourDetection(cv::Mat thresh_in, cv::Mat &output_)
{
    cv::Mat temp;
    thresh_in.copyTo(temp);
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(temp, contours, CV_RETR_EXTERNAL, CV_CHAIN_APPROX_SIMPLE);

    if(!contours.empty())
    {
        std::vector<cv::Point> largest_contour = contours[0];
        double max_area = cv::contourArea(largest_contour);
        for(size_t idx = 1; idx < contours.size(); idx++)
        {
            double area = cv::contourArea(contours[idx]);
            if(area > max_area)
            {
                max_area = area;
                largest_contour = contours[idx];
            }
        }
        cv::Rect objectBoundingRectangle = cv::boundingRect(largest_contour);
        int x = objectBoundingRectangle.x + objectBoundingRectangle.width / 2;
        int y = objectBoundingRectangle.y + objectBoundingRectangle.height / 2;

        geometry_msgs::PointStamped pointStamped;
        pointStamped.header.frame_id = cameraFrame;
        pointStamped.header.stamp    = ros::Time::now();

        float depth_value = 0.0f;
        {
            std::lock_guard<std::mutex> lock(depth_mutex);
            if(!depth_image.empty())
            {
                if(x >= 0 && x < depth_image.cols && y >= 0 && y < depth_image.rows)
                {
                    if(depth_image.type() == CV_32FC1)
                    {
                        depth_value = depth_image.at<float>(y, x);
                    }
                    else if(depth_image.type() == CV_16UC1)
                    {
                        uint16_t depth_raw = depth_image.at<uint16_t>(y, x);
                        if(depth_raw == 0)
                        {
                            ROS_WARN("Invalid depth value at (%d, %d)", x, y);
                            return;
                        }
                        depth_value = depth_raw * 0.001f;
                    }
                }
            }
            else
            {
                ROS_WARN("Depth image is empty");
                return;
            }
        }

        if(depth_value <= 0.0f)
        {
            ROS_WARN("Depth value is zero or negative at (%d, %d).", x, y);
            return;
        }

        double x_cam = (x - cameraIntrinsics.at<double>(0,2)) * depth_value / cameraIntrinsics.at<double>(0,0);
        double y_cam = (y - cameraIntrinsics.at<double>(1,2)) * depth_value / cameraIntrinsics.at<double>(1,1);

        pointStamped.point.x = x_cam;
        pointStamped.point.y = y_cam;
        pointStamped.point.z = depth_value;

        point_pub.publish(pointStamped);

        this->calculateCoordinates(pointStamped);

        // ROS_INFO("x = %f, y = %f, z = %f", pointStamped.point.x, pointStamped.point.y, pointStamped.point.z);

        pointStamped.point.x = pointStamped.point.x + 0.02;
        pointStamped.point.y = pointStamped.point.y - 0.0065;

        real_pub.publish(pointStamped);
        // gaz_pub.publish(gazeboPointStamped);

        cv::circle(output_, cv::Point(x, y), 20, cv::Scalar(0, 255, 0), 2);
    }
}

void TrackSequential::calculateCoordinates(geometry_msgs::PointStamped& camera_point)
{
    try {
        this->tf_listener.waitForTransform("odom", camera_point.header.frame_id,
                                           camera_point.header.stamp, ros::Duration(1.0));

        geometry_msgs::PointStamped point_in_odom;
        this->tf_listener.transformPoint("odom", camera_point.header.stamp, camera_point,
                                         camera_point.header.frame_id, point_in_odom);
        camera_point = point_in_odom;
    }
    catch (tf::TransformException &ex) {
        ROS_ERROR("%s", ex.what());
    }
}

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////

int main(int argc, char** argv)
{
    ros::init(argc, argv, "track_sequential");
    ROS_INFO("Starting look_to_point application ...");

    ros::NodeHandle nh;
    if (!ros::Time::waitForValid(ros::WallDuration(10.0)))
    {
        ROS_FATAL("Timed-out waiting for valid time.");
        return EXIT_FAILURE;
    }

    ROS_INFO("Waiting for camera intrinsics ... ");
    sensor_msgs::CameraInfoConstPtr msg = ros::topic::waitForMessage
        <sensor_msgs::CameraInfo>(cameraInfoTopic, ros::Duration(10.0));
    if(msg)
    {
        cameraIntrinsics = cv::Mat::zeros(3,3,CV_64F);
        cameraIntrinsics.at<double>(0, 0) = msg->K[0]; // fx
        cameraIntrinsics.at<double>(1, 1) = msg->K[4]; // fy
        cameraIntrinsics.at<double>(0, 2) = msg->K[2]; // cx
        cameraIntrinsics.at<double>(1, 2) = msg->K[5]; // cy
        cameraIntrinsics.at<double>(2, 2) = 1;

        ROS_INFO("Camera intrinsics fx: %f, fy: %f, cx: %f, cy: %f ",
                 msg->K[0], msg->K[4], msg->K[2], msg->K[5]);
    }

    TrackSequential ts(nh);

    ros::spin();

    return EXIT_SUCCESS;
}
