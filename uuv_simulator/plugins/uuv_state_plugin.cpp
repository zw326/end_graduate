#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo/physics/World.hh>
#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <uuv_msgs/UuvState.h>

namespace gazebo
{

class UUVStatePlugin : public ModelPlugin
{
public:
  UUVStatePlugin() : ModelPlugin() {}
  
  void Load(physics::ModelPtr _model, sdf::ElementPtr _sdf)
  {
    // 初始化ROS节点
    if (!ros::isInitialized()) {
        int argc = 0;
        char **argv = NULL;
        ros::init(argc, argv, "uuv_state_plugin", ros::init_options::NoSigintHandler);
    }
    
    // 创建ROS节点句柄
    // ros_node_.reset(new ros::NodeHandle);
    ros_node_ = new ros::NodeHandle("uuv_state_plugin");
    
    // 获取模型和世界
    model_ = _model;
    world_ = _model->GetWorld();
    
    // 从SDF获取参数
    std::string odom_topic = "/state";
    if (_sdf->HasElement("odom_topic")) {
      odom_topic = _sdf->Get<std::string>("odom_topic");
    }
    
    // 创建订阅者
    odom_sub_ = ros_node_->subscribe<uuv_msgs::UuvState>(
      odom_topic, 10, &UUVStatePlugin::OnOdom, this);
    
    ROS_INFO("UUV State Plugin loaded for model: %s", model_->GetName().c_str());
  }

private:
  void OnOdom(const uuv_msgs::UuvStateConstPtr& _msg)
  {
    // 将ROS消息转换为Gazebo位姿
    ignition::math::Pose3d pose;
    pose.Pos() = ignition::math::Vector3d(
      _msg->x,
      _msg->y,
      -_msg->z);
    pose.Rot() = ignition::math::Quaterniond(
      _msg->qw,
      _msg->qx,
      _msg->qy,
      _msg->qz);
    
    // 设置模型位姿
    model_->SetWorldPose(pose);
    
    // 设置模型速度
    ignition::math::Vector3d linear_vel(
      _msg->dx,
      _msg->dy,
      _msg->dz);
    ignition::math::Vector3d angular_vel(
      _msg->dphi,
      _msg->dtheta,
      _msg->dpsi);
    
    model_->SetLinearVel(linear_vel);
    model_->SetAngularVel(angular_vel);
  }

  physics::ModelPtr model_;
  physics::WorldPtr world_;
  ros::NodeHandle* ros_node_;
  ros::Subscriber odom_sub_;
};

GZ_REGISTER_MODEL_PLUGIN(UUVStatePlugin)
}