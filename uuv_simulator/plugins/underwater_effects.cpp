#include <gazebo/common/Plugin.hh>
#include <gazebo/rendering/Visual.hh>
#include <gazebo/rendering/Scene.hh>
// #include <gazebo_ros/gazebo_ros.hpp>
#include <rclcpp/rclcpp.hpp>

namespace gazebo
{

class UnderwaterEffects : public VisualPlugin
{
public:
  UnderwaterEffects() : VisualPlugin() {}
  
  virtual void Load(rendering::VisualPtr _visual, sdf::ElementPtr _sdf)
  {
    // 获取视觉对象和场景
    this->visual_ = _visual;
    this->scene_ = _visual->GetScene();
    
    // 初始化ROS节点
    this->ros_node_ = gazebo_ros::Node::Get(_sdf);
    
    // 设置水下效果
    this->ApplyUnderwaterEffects();
    
    RCLCPP_INFO(ros_node_->get_logger(), 
               "Underwater effects applied to visual: %s", 
               visual_->Name().c_str());
  }

private:
  void ApplyUnderwaterEffects()
  {
    // 1. 设置水下光照
    scene_->SetAmbientLight(ignition::math::Color(0.1, 0.2, 0.5, 1.0));
    scene_->SetBackgroundColor(ignition::math::Color(0.0, 0.1, 0.3, 1.0));
    
    // 2. 添加雾效
    scene_->SetFog(ignition::math::Color(0.1, 0.2, 0.4, 1.0),
                  rendering::FOG_LINEAR, 5.0, 50.0, 0.01);
    
    // 3. 创建水下粒子系统（伪代码）
    // rendering::ParticleEmitterPtr bubbles = scene_->CreateParticleEmitter();
    // bubbles->SetType("bubble");
    // bubbles->SetParticleSize(0.01, 0.05);
    // bubbles->SetColorRange(ignition::math::Color(0.8,0.8,1.0,0.5), ignition::math::Color(1,1,1,0.1));
    // bubbles->SetRate(100);
    // bubbles->SetVelocityRange(0, 0.5, 0, 0, 1, 2);
    // bubbles->SetPosition(0,0,-10);
    
    RCLCPP_INFO(ros_node_->get_logger(), "Underwater environment configured");
  }

  rendering::VisualPtr visual_;
  rendering::ScenePtr scene_;
  gazebo_ros::Node::SharedPtr ros_node_;
};

// 注册插件，使Gazebo能够加载
GZ_REGISTER_VISUAL_PLUGIN(UnderwaterEffects)

}  // namespace gazebo