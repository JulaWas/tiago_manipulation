#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <ignition/math/Vector3.hh>
#include <cmath>
#include <ros/ros.h>
#include <iostream>
#include <visualization_msgs/Marker.h>
#include <tf/transform_listener.h>
#include <gz/math.hh>

namespace gazebo
{
  class BallBouncePlugin : public ModelPlugin
  {
    private: physics::ModelPtr ballModel;
    private: physics::ModelPtr robotModel;
    private: event::ConnectionPtr updateConnection;
    private: double restitution = 0.9, prev_vel = -0.1;
    private: bool bounce = false;
    private: ignition::math::Vector3d peakVelocity = ignition::math::Vector3d(0, 0, 0); // Zmienna członkowska
    ros::NodeHandle nh;
    ros::Publisher pose_pub;

  public:
    void Load(physics::ModelPtr _model, sdf::ElementPtr _sdf) {
      this->ballModel = _model->GetWorld()->ModelByName("ball");
      this->robotModel = _model->GetWorld()->ModelByName("tiago");

      this->pose_pub = nh.advertise<geometry_msgs::PoseStamped>("arm_7_link/pose", 10);

      this->updateConnection = event::Events::ConnectWorldUpdateBegin(std::bind(&BallBouncePlugin::OnUpdate, this));
      ROS_INFO("BallBouncePlugin loaded");
    }

    void OnUpdate() {
      auto link = this->ballModel->GetLinks().at(0);

      auto gripperPose = this->robotModel->GetLink("arm_7_link")->WorldPose();
      auto armVelocity = this->robotModel->GetLink("arm_7_link")->WorldLinearVel();
      auto ballVelocity = link->WorldLinearVel();
      auto position = link->WorldPose().Pos();

      ignition::math::Vector3d normalVector = gripperPose.Rot().RotateVector(ignition::math::Vector3d(1, 0, 0));
      normalVector.Normalize();

      double D = -(normalVector.X() * gripperPose.Pos().X() +
                   normalVector.Y() * gripperPose.Pos().Y() +
                   normalVector.Z() * gripperPose.Pos().Z());

      double distance = normalVector.X() * position.X() +
                        normalVector.Y() * position.Y() +
                        normalVector.Z() * position.Z() + D;

      if (distance < 0.002 && ballVelocity.Dot(normalVector) < 0 && !bounce) {
        bounce = true;

        ignition::math::Vector3d relativeVelocity = ballVelocity - armVelocity;
        ignition::math::Vector3d reflectedRelativeVelocity = relativeVelocity - 2 * (relativeVelocity.Dot(normalVector)) * normalVector;
        reflectedRelativeVelocity = relativeVelocity - 2 * restitution * (relativeVelocity.Dot(normalVector)) * normalVector;
        ignition::math::Vector3d finalVelocity = reflectedRelativeVelocity + armVelocity;

        link->SetLinearVel(finalVelocity);
      }

      if (distance >= 0.002) {
        bounce = false;
      }
    }
  };

  GZ_REGISTER_MODEL_PLUGIN(BallBouncePlugin)
}
