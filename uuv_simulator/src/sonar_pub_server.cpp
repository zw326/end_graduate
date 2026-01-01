#include <sensor_msgs/PointCloud2.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <deque>
#include <vector>
#include <ros/ros.h>

using namespace std;

ros::Subscriber head_sub, left_sub, right_sub, top_sub, bottom_sub;
ros::Publisher sonar_pub;
ros::Timer sonar_timer;

vector<vector<float>> lastSonar;

struct delaySonar
{
    int de_size;
    vector<float> de_sonar_points;
};

deque<delaySonar> delayHead, delayLeft, delayRight, delayTop, delayBottom;

void Head_Callback(const sensor_msgs::PointCloud2::ConstPtr &msg){

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*msg, *cloud);

    if(cloud->size() == 0) return;
    if(!delayHead.empty()){
        delayHead.clear();
    }

    delaySonar dcloud;
    dcloud.de_size = cloud->size();

    for(size_t i = 0; i < cloud->size(); i++){
        dcloud.de_sonar_points.emplace_back(cloud->points[i].x);
        dcloud.de_sonar_points.emplace_back(cloud->points[i].y);
        dcloud.de_sonar_points.emplace_back(cloud->points[i].z);
    }

    delayHead.emplace_back(dcloud);
}

void Left_Callback(const sensor_msgs::PointCloud2::ConstPtr &msg){

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*msg, *cloud);

    if(cloud->size() == 0) return;
    if(!delayLeft.empty()){
        delayLeft.clear();
    }

    delaySonar dcloud;
    dcloud.de_size = cloud->size();
    for(size_t i = 0; i < cloud->size(); i++){
        dcloud.de_sonar_points.emplace_back(cloud->points[i].x);
        dcloud.de_sonar_points.emplace_back(cloud->points[i].y);
        dcloud.de_sonar_points.emplace_back(cloud->points[i].z);
    }

    delayLeft.emplace_back(dcloud);
}

void Right_Callback(const sensor_msgs::PointCloud2::ConstPtr &msg){

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*msg, *cloud);

    if(cloud->size() == 0) return;
    if(!delayRight.empty()){
        delayRight.clear();
    }

    delaySonar dcloud;
    dcloud.de_size = cloud->size();
    for(size_t i = 0; i < cloud->size(); i++){
        dcloud.de_sonar_points.emplace_back(cloud->points[i].x);
        dcloud.de_sonar_points.emplace_back(cloud->points[i].y);
        dcloud.de_sonar_points.emplace_back(cloud->points[i].z);
    }

    delayRight.emplace_back(dcloud);
}

void Top_Callback(const sensor_msgs::PointCloud2::ConstPtr &msg){

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*msg, *cloud);

    if(cloud->size() == 0) return;
    if(!delayTop.empty()){
        delayTop.clear();
    }

    delaySonar dcloud;
    dcloud.de_size = cloud->size();
    for(size_t i = 0; i < cloud->size(); i++){
        dcloud.de_sonar_points.emplace_back(cloud->points[i].x);
        dcloud.de_sonar_points.emplace_back(cloud->points[i].y);
        dcloud.de_sonar_points.emplace_back(cloud->points[i].z);
    }

    delayTop.emplace_back(dcloud);
}

void Bottom_Callback(const sensor_msgs::PointCloud2::ConstPtr &msg){

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*msg, *cloud);

    if(cloud->size() == 0) return;
    if(!delayBottom.empty()){
        delayBottom.clear();
    }

    delaySonar dcloud;
    dcloud.de_size = cloud->size();
    for(size_t i = 0; i < cloud->size(); i++){
        dcloud.de_sonar_points.emplace_back(cloud->points[i].x);
        dcloud.de_sonar_points.emplace_back(cloud->points[i].y);
        dcloud.de_sonar_points.emplace_back(cloud->points[i].z);
    }

    delayBottom.emplace_back(dcloud);
}

void Timer_Callback(const ros::TimerEvent& event){
    int sonar_flag = 0;
    if(!delayHead.empty()){
        lastSonar[0].clear();
        auto& dmsg = delayHead.front();
        for(int i = 0; i < dmsg.de_size; i++){
            for(int j = 0; j < 3; j++){
                lastSonar[0].emplace_back(dmsg.de_sonar_points[i * 3 + j]);
            }
        }
        sonar_flag = 1;
        delayHead.pop_front();
    }
    if(!delayLeft.empty()){
        lastSonar[1].clear();
        auto& dmsg = delayLeft.front();
        for(int i = 0; i < dmsg.de_size; i++){
            for(int j = 0; j < 3; j++){
                lastSonar[1].emplace_back(dmsg.de_sonar_points[i * 3 + j]);
            }
        }
        sonar_flag = 1;
        delayLeft.pop_front();
    }
    if(!delayRight.empty()){
        lastSonar[2].clear();
        auto& dmsg = delayRight.front();
        for(int i = 0; i < dmsg.de_size; i++){
            for(int j = 0; j < 3; j++){
                lastSonar[2].emplace_back(dmsg.de_sonar_points[i * 3 + j]);
            }
        }
        sonar_flag = 1;
        delayRight.pop_front();
    }
    if(!delayTop.empty()){
        lastSonar[3].clear();
        auto& dmsg = delayTop.front();
        for(int i = 0; i < dmsg.de_size; i++){
            for(int j = 0; j < 3; j++){
                lastSonar[1].emplace_back(dmsg.de_sonar_points[i * 3 + j]);
            }
        }
        sonar_flag = 1;
        delayTop.pop_front();
    }
    if(!delayBottom.empty()){
        lastSonar[4].clear();
        auto& dmsg = delayBottom.front();
        for(int i = 0; i < dmsg.de_size; i++){
            for(int j = 0; j < 3; j++){
                lastSonar[2].emplace_back(dmsg.de_sonar_points[i * 3 + j]);
            }
        }
        sonar_flag = 1;
        delayBottom.pop_front();
    }

    if(sonar_flag){
        pcl::PointCloud<pcl::PointXYZ> sonar_cloud;
        int width = 0;
        for(int i = 0; i < 5; i++){
            for(int j = 0; j < lastSonar[i].size()/3; j++){
                pcl::PointXYZ sonar_point;
                sonar_point.x = lastSonar[i][j * 3];
                sonar_point.y = lastSonar[i][j * 3 + 1];
                sonar_point.z = lastSonar[i][j * 3 + 2];
                sonar_cloud.push_back(sonar_point);
            }
            width += lastSonar[i].size()/3;
        }
        sonar_cloud.width = width;
        sonar_cloud.height = 1;
        sensor_msgs::PointCloud2 sonar_msg;
        pcl::toROSMsg(sonar_cloud, sonar_msg);
        sonar_msg.header.frame_id = "world";
        sonar_msg.header.stamp = ros::Time::now();
        sonar_pub.publish(sonar_msg);
    }
}

int main(int argc, char** argv){
    ros::init(argc, argv, "sonar_pub_server");
    ros::NodeHandle nh;

    vector<float> l1, l2, l3, l4, l5;
    lastSonar.push_back(l1);
    lastSonar.push_back(l2);
    lastSonar.push_back(l3);
    lastSonar.push_back(l4);
    lastSonar.push_back(l5);

    head_sub = nh.subscribe("/head_sonar", 10, Head_Callback);
    left_sub = nh.subscribe("/left_sonar", 10, Left_Callback);
    right_sub = nh.subscribe("/right_sonar", 10, Right_Callback);
    top_sub = nh.subscribe("/top_sonar", 10, Top_Callback);
    bottom_sub = nh.subscribe("/bottom_sonar", 10, Bottom_Callback);
    sonar_pub = nh.advertise<sensor_msgs::PointCloud2>("/sonar", 10);
    sonar_timer = nh.createTimer(ros::Duration(0.1), Timer_Callback);

    ros::spin();

    return 0;
}