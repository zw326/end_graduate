#include <ros/ros.h>
#include <tf2_ros/transform_broadcaster.h>
#include <gazebo_msgs/ModelStates.h>

void modelStateCallback(const gazebo_msgs::ModelStates::ConstPtr& msg)
{
  static tf2_ros::TransformBroadcaster br;
  
  for(size_t i = 0; i < msg->name.size(); ++i) {
    if(msg->name[i] == "uuv") {
      geometry_msgs::TransformStamped transform;
      transform.header.stamp = ros::Time::now();
      transform.header.frame_id = "world";
      transform.child_frame_id = "base_link";
      
      transform.transform.translation.x = msg->pose[i].position.x;
      transform.transform.translation.y = msg->pose[i].position.y;
      transform.transform.translation.z = msg->pose[i].position.z;
      
      transform.transform.rotation = msg->pose[i].orientation;
      
      br.sendTransform(transform);
      break;
    }
  }
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "tf_pub_server");
  ros::NodeHandle nh;
  
  ros::Subscriber sub = nh.subscribe("/gazebo/model_states", 10, &modelStateCallback);
  ros::spin();
  return 0;
}