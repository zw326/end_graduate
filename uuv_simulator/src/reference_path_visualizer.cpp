#include <ros/ros.h>
#include <uuv_msgs/ReferenceState.h>
#include <visualization_msgs/MarkerArray.h>
#include <visualization_msgs/Marker.h>
#include <geometry_msgs/PoseStamped.h>
#include <cmath>
#include <vector>

class ReferencePathVisualizer {
private:
    ros::NodeHandle nh_;
    ros::Subscriber ref_sub_;
    ros::Publisher marker_pub_;

    std::vector<visualization_msgs::Marker> segments_;
    visualization_msgs::Marker current_marker_;

    double last_x_, last_y_;
    bool first_point_;
    int segment_count_;

public:
    ReferencePathVisualizer() : first_point_(true), last_x_(0.0), last_y_(0.0), segment_count_(0)
    {
        ref_sub_ = nh_.subscribe("/reference_state", 20, &ReferencePathVisualizer::refCallback, this);
        marker_pub_ = nh_.advertise<visualization_msgs::MarkerArray>("/reference_path_markers", 20);

        createNewSegment();
        
        ROS_INFO("Reference path visualizer started, publishing to /reference_path_markers");
    }

    // 创建一个新的 segment（独立折线）
    void createNewSegment()
    {
        current_marker_ = visualization_msgs::Marker();
        current_marker_.header.frame_id = "world";
        current_marker_.ns = "reference_segments";
        current_marker_.id = segment_count_;
        current_marker_.type = visualization_msgs::Marker::LINE_STRIP;
        current_marker_.action = visualization_msgs::Marker::ADD;

        current_marker_.scale.x = 0.1;  // 线宽
        current_marker_.color.r = 1.0;
        current_marker_.color.g = 0.65;
        current_marker_.color.b = 0.0;
        current_marker_.color.a = 1.0;
        
        // 设置姿态为单位四元数，避免警告
        current_marker_.pose.orientation.w = 1.0;
        current_marker_.pose.orientation.x = 0.0;
        current_marker_.pose.orientation.y = 0.0;
        current_marker_.pose.orientation.z = 0.0;

        current_marker_.points.clear();
    }

    void refCallback(const uuv_msgs::ReferenceState::ConstPtr& msg)
    {
        geometry_msgs::Point p;
        p.x = msg->x;
        p.y = msg->y;
        p.z = -msg->z;

        // detect jump between segments
        if (!first_point_) {
            double dx = msg->x - last_x_;
            double dy = msg->y - last_y_;
            double dist = std::sqrt(dx*dx + dy*dy);

            // 2米作为分段阈值
            if (dist > 2.0) {
                if (!current_marker_.points.empty()) {
                    segments_.push_back(current_marker_);
                }
                segment_count_++;
                createNewSegment();
            }
        }

        current_marker_.points.push_back(p);

        last_x_ = msg->x;
        last_y_ = msg->y;
        first_point_ = false;

        publishMarkers();
    }

    void publishMarkers()
    {
        visualization_msgs::MarkerArray arr;

        // 已完成 segment（至少需要2个点）
        for (auto& m : segments_) {
            if (m.points.size() >= 2) {
                m.header.stamp = ros::Time::now();
                arr.markers.push_back(m);
            }
        }

        // 当前 segment（至少需要2个点）
        if (current_marker_.points.size() >= 2) {
            current_marker_.header.stamp = ros::Time::now();
            arr.markers.push_back(current_marker_);
        }

        if (!arr.markers.empty()) {
            marker_pub_.publish(arr);
        }
    }
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "reference_path_visualizer");
    ReferencePathVisualizer rpv;
    ros::spin();
    return 0;
}
