// C++ standard headers
#include <exception>
#include <string>

// Boost headers
#include <boost/shared_ptr.hpp>

// ROS headers
#include <ros/ros.h>
#include <image_transport/image_transport.h>
#include <actionlib/client/simple_action_client.h>
#include <sensor_msgs/CameraInfo.h>
#include <geometry_msgs/PointStamped.h>
#include <control_msgs/PointHeadAction.h>
#include <sensor_msgs/image_encodings.h>
#include <ros/topic.h>
#include <geometry_msgs/TransformStamped.h>
#include <thread>
#include <sensor_msgs/Image.h>
#include <tf/transform_listener.h>

// OpenCV headers
#include <opencv2/highgui/highgui.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <opencv2/objdetect/objdetect.hpp>
#include <opencv2/imgproc/imgproc.hpp>


///////////////////////////////////////////////////////////////////////////////////////////////////////////////////

static const std::string cameraFrame     = "/xtion_rgb_optical_frame";
static const std::string cameraInfoTopic = "/xtion/rgb/camera_info";

// Intrinsic parameters of the camera
cv::Mat cameraIntrinsics;

// Our Action interface type for moving TIAGo's head, provided as a typedef for convenience
typedef actionlib::SimpleActionClient<control_msgs::PointHeadAction> PointHeadClient;
typedef boost::shared_ptr<PointHeadClient> PointHeadClientPtr;

PointHeadClientPtr pointHeadClient;

geometry_msgs::PointStamped point_global;

void moveHeadToPoint(const geometry_msgs::PointStamped& point)
{
    control_msgs::PointHeadGoal goal;
    goal.pointing_frame = cameraFrame;
    goal.pointing_axis.x = 0.0;
    goal.pointing_axis.y = 0.0;
    goal.pointing_axis.z = 1.0;
    goal.min_duration = ros::Duration(0.1);
    goal.max_velocity = 1.0;
    goal.target = point;

    pointHeadClient->sendGoal(goal);
    ros::Duration(0.1).sleep();
}

void pointCallback(const geometry_msgs::PointStamped::ConstPtr& msg)
{
    try
    {
        point_global = *msg;
        moveHeadToPoint(point_global);
    }
    catch (const std::exception& e)
    {
        ROS_ERROR("Error in pointCallback: %s", e.what());
    }
}

void createPointHeadClient(PointHeadClientPtr& actionClient)
{
  ROS_INFO("Creating action client to head controller ...");

  actionClient.reset( new PointHeadClient("/head_controller/point_head_action") );
  int iterations = 0, max_iterations = 3;
  
  while( !actionClient->waitForServer(ros::Duration(2.0)) && ros::ok() && iterations < max_iterations )
  {
    ROS_DEBUG("Waiting for the point_head_action server to come up");
    ++iterations;
  }

  if ( iterations == max_iterations )
    throw std::runtime_error("Error in createPointHeadClient: head controller action server not available");
}


int main(int argc, char** argv)
{
  ros::init(argc, argv, "look_at");
  ROS_INFO("Starting look_to_point application ...");
  ros::NodeHandle nh;

  geometry_msgs::PointStamped target_point;
  target_point.header.frame_id = cameraFrame;
  target_point.header.stamp    = ros::Time::now();
  target_point.point.x = 0.1; // Look right
  target_point.point.y = 0; // Look up
  target_point.point.z = 1.0;

  if (!ros::Time::waitForValid(ros::WallDuration(10.0)))
  {
      ROS_FATAL("Timed-out waiting for valid time.");
      return EXIT_FAILURE;
  }

  // Create a point head action client to move the TIAGo's head
  createPointHeadClient(pointHeadClient);
  moveHeadToPoint(target_point);

  ros::Subscriber sub = nh.subscribe<geometry_msgs::PointStamped>("look_to_point", 1, pointCallback);
  ros::spin();

  return EXIT_SUCCESS;
}