// #include <gazebo/gazebo.hh>
// #include <gazebo/physics/physics.hh>
// #include <ignition/math/Vector3.hh>
// #include <cmath>
// #include <ros/ros.h>
// #include <iostream>
// #include <visualization_msgs/Marker.h>
// #include <tf/transform_listener.h>


// namespace gazebo
// {
//   class BallBouncePlugin : public ModelPlugin
//   {
//     private: physics::ModelPtr ballModel;
//     private: physics::ModelPtr robotModel;
//     private: event::ConnectionPtr updateConnection;
//     private: double restitution = 0.8;
//     private: ignition::math::Vector3d lastVelocity;
//     private: bool bounce = false;
//     ros::NodeHandle nh;

//   public:
//     void Load(physics::ModelPtr _model, sdf::ElementPtr _sdf) {
//       if (!ros::isInitialized()) {
//         int argc = 0;
//         char **argv = NULL;
//         ros::init(argc, argv, "gazebo_client", ros::init_options::NoSigintHandler);
//       }

//       this->ballModel = _model->GetWorld()->ModelByName("ball");
//       this->robotModel = _model->GetWorld()->ModelByName("tiago");


//       this->updateConnection = event::Events::ConnectWorldUpdateBegin(std::bind(&BallBouncePlugin::OnUpdate, this));
//       ROS_INFO("BallBouncePlugin loaded");
//     }

//     void OnUpdate() {
//       auto link = this->ballModel->GetLinks().at(0);



//       if (link) {
//         auto velocity = link->WorldLinearVel();
//         auto position = link->WorldPose().Pos();

//         if ((position.Z() > 0.02)){
//           bounce = false;
//         }

//         if ((position.Z() <= 0.02) && !bounce) {
//           bounce = true;
//           velocity *= restitution;

//           link->SetLinearVel(-velocity);
//         }
//       }
//     }
//   };

//   GZ_REGISTER_MODEL_PLUGIN(BallBouncePlugin)
// }
