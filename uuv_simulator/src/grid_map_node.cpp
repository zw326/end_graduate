#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/Odometry.h>
#include <uuv_msgs/UuvState.h>  // 使用你的自定义消息
#include <visualization_msgs/MarkerArray.h>

// OctoMap 相关头文件
#include <octomap/octomap.h>
#include <octomap_msgs/Octomap.h>
#include <octomap_msgs/conversions.h>

// PCL 相关头文件
#include <pcl_ros/point_cloud.h>
#include <pcl/point_types.h>

#include <memory>
#include <cmath>

// ================== 地图参数定义 ==================
// 适配 uuv_simulator 的 100×100×50 环境
const double MAP_RESOLUTION = 0.5;                    // Octree 分辨率
const double MAP_WIDTH_METERS = 100.0;                // X 方向
const double MAP_HEIGHT_METERS = 100.0;               // Y 方向
const double MAP_DEPTH_METERS = 50.0;                 // Z 方向（深度）
const double MAP_ORIGIN_X = 0.0;                      // X 起点
const double MAP_ORIGIN_Y = 0.0;                      // Y 起点
const double MAP_ORIGIN_Z = 0.0;                      // Z 起点（水面）

// ================== 贝叶斯更新参数 ==================
const float LOG_ODDS_OCC = 1.2f;    // 占据更新值
const float LOG_ODDS_FREE = -0.4f;  // 空闲更新值
const float LOG_ODDS_MAX = 10.0f;   // 上限
const float LOG_ODDS_MIN = -10.0f;  // 下限

// ================== 声呐参数 ==================
const double MAX_SONAR_RANGE = 120.0;  // 声呐最大有效探测距离（统一为120m）
const double MIN_SONAR_RANGE = 1.0;    // 声呐最小有效探测距离

// ================== 全局变量 ==================
std::unique_ptr<octomap::OcTree> octree;
ros::Publisher octomap_pub;
ros::Publisher map_viz_pub;
pcl::PointXYZ auv_position = {NAN, NAN, NAN};

// ================== 函数声明 ==================
void publishVisualizationCallback(const ros::TimerEvent &event);
void publishOctomapCallback(const ros::TimerEvent &event);
void state_callback(const uuv_msgs::UuvState::ConstPtr &msg);
void pointcloud_callback(const pcl::PointCloud<pcl::PointXYZ>::ConstPtr &cloud);

// ================== 回调函数 ==================
void state_callback(const uuv_msgs::UuvState::ConstPtr &msg)
{
    auv_position.x = msg->x;
    auv_position.y = msg->y;
    auv_position.z = msg->z;
}

void pointcloud_callback(const pcl::PointCloud<pcl::PointXYZ>::ConstPtr &cloud)
{
    if (!octree)
    {
        ROS_WARN_THROTTLE(5.0, "Octree not initialized yet.");
        return;
    }
    
    if (std::isnan(auv_position.x) || std::isnan(auv_position.y) || std::isnan(auv_position.z))
    {
        ROS_WARN_THROTTLE(5.0, "AUV position not yet available or invalid.");
        return;
    }

    // 将 PCL 点云转换为 OctoMap 点云
    octomap::Pointcloud octo_cloud;
    octo_cloud.reserve(cloud->points.size());
    
    // 统计点云来源（通过Z坐标判断：底部声呐的点主要在UUV下方）
    int points_below = 0;  // 在UUV下方的点（可能来自底部声呐）
    int points_ahead = 0;  // 在UUV前方的点（可能来自前视声呐）

    for (const auto &pt : cloud->points)
    {
        // 过滤过近或过远的点
        double range_sq = pow(pt.x - auv_position.x, 2) +
                          pow(pt.y - auv_position.y, 2) +
                          pow(pt.z - auv_position.z, 2);
        if (range_sq < MIN_SONAR_RANGE * MIN_SONAR_RANGE || 
            range_sq > MAX_SONAR_RANGE * MAX_SONAR_RANGE)
        {
            continue;
        }
        
        // 统计点的位置分布
        if (pt.z < auv_position.z - 1.0) {
            points_below++;  // 在UUV下方1米以上
        } else {
            points_ahead++;  // 在UUV前方或侧方
        }
        
        octo_cloud.push_back(pt.x, pt.y, pt.z);
    }

    // 获取传感器原点 (AUV 位置)
    octomap::point3d sensor_origin(auv_position.x, auv_position.y, auv_position.z);

    // 将点云数据插入到八叉树中
    octree->insertPointCloud(octo_cloud, sensor_origin, MAX_SONAR_RANGE, true);

    // 统计占据节点数量
    size_t occupied_count = 0;
    for (octomap::OcTree::leaf_iterator it = octree->begin_leafs(), end = octree->end_leafs(); 
         it != end; ++it)
    {
        if (octree->isNodeOccupied(*it))
        {
            occupied_count++;
        }
    }
    
    // 定期压缩八叉树以提高性能
    static int update_count = 0;
    update_count++;
    if (update_count % 10 == 0) {  // 每10次更新压缩一次
        octree->prune();
    }
    
    // 判断点云来源并输出统计信息
    std::string source = "unknown";
    if (points_below > points_ahead * 2) {
        source = "bottom_sonar";  // 大部分点在下方，可能是底部声呐
    } else if (points_ahead > points_below * 2) {
        source = "front_sonar";   // 大部分点在前方，可能是前视声呐
    } else {
        source = "mixed";         // 混合来源
    }
    
    ROS_INFO_THROTTLE(5.0, "PointCloud [%s]: %zu points inserted (below:%d, ahead:%d), Octree: %zu nodes, Occupied: %zu", 
                      source.c_str(), octo_cloud.size(), points_below, points_ahead, 
                      octree->size(), occupied_count);
}

void publishVisualizationCallback(const ros::TimerEvent &event)
{
    if (!octree || octree->size() <= 1)
        return;

    visualization_msgs::MarkerArray marker_array;

    // 可视化被占据的叶子节点
    visualization_msgs::Marker occupied_marker;
    occupied_marker.header.frame_id = "world";
    occupied_marker.header.stamp = ros::Time::now();
    occupied_marker.ns = "octomap_occupied";
    occupied_marker.id = 0;
    occupied_marker.type = visualization_msgs::Marker::CUBE_LIST;
    occupied_marker.action = visualization_msgs::Marker::ADD;
    occupied_marker.pose.orientation.w = 1.0;
    occupied_marker.scale.x = octree->getResolution();
    occupied_marker.scale.y = octree->getResolution();
    occupied_marker.scale.z = octree->getResolution();

    size_t occupied_count = 0;
    double min_z = std::numeric_limits<double>::max();
    double max_z = std::numeric_limits<double>::lowest();
    
    for (octomap::OcTree::leaf_iterator it = octree->begin_leafs(), end = octree->end_leafs(); 
         it != end; ++it)
    {
        if (octree->isNodeOccupied(*it))
        {
            geometry_msgs::Point p;
            p.x = it.getX();
            p.y = it.getY();
            p.z = it.getZ();
            occupied_marker.points.push_back(p);
            
            min_z = std::min(min_z, p.z);
            max_z = std::max(max_z, p.z);
            occupied_count++;

            std_msgs::ColorRGBA color;
            float prob = it->getOccupancy();
            color.r = prob;
            color.g = 1.0 - prob;
            color.b = 0.0;
            color.a = 0.8;
            occupied_marker.colors.push_back(color);
        }
    }
    
    if (occupied_count > 0)
    {
        ROS_INFO_THROTTLE(5.0, "Visualization: %zu occupied voxels, Z range: [%.2f, %.2f]", 
                          occupied_count, min_z, max_z);
    }

    if (!occupied_marker.points.empty())
    {
        marker_array.markers.push_back(occupied_marker);
    }
    else
    {
        occupied_marker.action = visualization_msgs::Marker::DELETEALL;
        marker_array.markers.push_back(occupied_marker);
    }

    // 可视化地图边界
    visualization_msgs::Marker boundary;
    boundary.header.frame_id = "world";
    boundary.header.stamp = ros::Time::now();
    boundary.ns = "map_boundary";
    boundary.id = 1;
    boundary.type = visualization_msgs::Marker::CUBE;
    boundary.action = visualization_msgs::Marker::ADD;
    boundary.pose.position.x = MAP_ORIGIN_X + MAP_WIDTH_METERS / 2.0;
    boundary.pose.position.y = MAP_ORIGIN_Y + MAP_HEIGHT_METERS / 2.0;
    boundary.pose.position.z = MAP_ORIGIN_Z - MAP_DEPTH_METERS / 2.0;
    boundary.pose.orientation.w = 1.0;
    boundary.scale.x = MAP_WIDTH_METERS;
    boundary.scale.y = MAP_HEIGHT_METERS;
    boundary.scale.z = MAP_DEPTH_METERS;
    boundary.color.r = 1.0;
    boundary.color.g = 1.0;
    boundary.color.b = 1.0;
    boundary.color.a = 0.1;
    marker_array.markers.push_back(boundary);

    map_viz_pub.publish(marker_array);
}

void publishOctomapCallback(const ros::TimerEvent &event)
{
    ROS_INFO("publishOctomapCallback called at time %.2f", event.current_real.toSec());

    if (!octree)
    {
        ROS_WARN("Octree pointer is null. Cannot publish map.");
        return;
    }

    size_t tree_size = octree->size();
    ROS_INFO("Current Octree size: %zu nodes.", tree_size);

    if (tree_size <= 1)
    {
        ROS_WARN("Octree is empty or only contains root node. Not publishing map.");
        return;
    }

    octomap_msgs::Octomap map_msg;
    map_msg.header.frame_id = "world";
    map_msg.header.stamp = ros::Time::now();

    bool success = octomap_msgs::fullMapToMsg(*octree, map_msg);

    if (success)
    {
        ROS_INFO("Successfully serialized OctoMap with %zu nodes. Publishing message (data size: %zu bytes)...",
                 octree->size(), map_msg.data.size());
        octomap_pub.publish(map_msg);
    }
    else
    {
        ROS_ERROR("Failed to serialize OctoMap to message!");
    }
}

// ================== 主函数 ==================
int main(int argc, char **argv)
{
    ros::init(argc, argv, "grid_map_node");
    ros::NodeHandle nh;

    // 初始化 Octree
    octree = std::make_unique<octomap::OcTree>(MAP_RESOLUTION);

    // 设置 OctoMap 参数
    octree->setProbHit(1.0f - 1.0f / (1.0f + exp(LOG_ODDS_OCC)));
    octree->setProbMiss(1.0f - 1.0f / (1.0f + exp(LOG_ODDS_FREE)));
    
    double probability_min = 1.0 - 1.0 / (1.0 + exp(LOG_ODDS_MIN));
    double probability_max = 1.0 - 1.0 / (1.0 + exp(LOG_ODDS_MAX));
    
    octree->setClampingThresMin(probability_min);
    octree->setClampingThresMax(probability_max);
    octree->setOccupancyThres(0.6);
    
    ROS_INFO("OctoMap Grid Map Node initialized with resolution %.2f", octree->getResolution());
    ROS_INFO("  Environment: %.0f × %.0f × %.0f meters", 
             MAP_WIDTH_METERS, MAP_HEIGHT_METERS, MAP_DEPTH_METERS);
    ROS_INFO("  Prob Hit: %.3f", octree->getProbHit());
    ROS_INFO("  Prob Miss: %.3f", octree->getProbMiss());
    ROS_INFO("  Occupancy Threshold: %.3f", octree->getOccupancyThres());

    // 订阅话题
    ros::Subscriber state_sub = nh.subscribe("/state", 10, state_callback);
    
    // 订阅前视声呐（用于前方障碍物检测和避障）
    ros::Subscriber front_sonar_sub = nh.subscribe("/sonar", 1, pointcloud_callback);
    
    // 订阅底部声呐（用于海底地形测绘）
    ros::Subscriber bottom_sonar_sub = nh.subscribe("/bottom_sonar", 1, pointcloud_callback);

    // 发布话题
    octomap_pub = nh.advertise<octomap_msgs::Octomap>("/octomap", 1);
    map_viz_pub = nh.advertise<visualization_msgs::MarkerArray>("/octomap_markers", 1);
    
    ROS_INFO("Subscribed to sonar topics:");
    ROS_INFO("  - /sonar (front sonar for obstacle detection)");
    ROS_INFO("  - /bottom_sonar (bottom sonar for seafloor mapping)");

    // 定时器 - 降低频率减少CPU占用
    ros::Timer octomap_timer = nh.createTimer(ros::Duration(2.0), publishOctomapCallback);  // 从1Hz降到0.5Hz
    ros::Timer viz_timer = nh.createTimer(ros::Duration(2.0), publishVisualizationCallback);   // 从2Hz降到0.5Hz

    ROS_INFO("OctoMap Grid Map Node started...");
    ros::spin();
    return 0;
}
