#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <geometry_msgs/Twist.h>
#include <uuv_msgs/UuvState.h>
#include <uuv_msgs/ReferenceState.h>
#include <visualization_msgs/MarkerArray.h>
#include <std_msgs/Float64.h>

#include <pcl_ros/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>

#include <cmath>
#include <vector>

// ================== APF参数 ==================
// 吸引力参数
const double K_ATT = 0.3;              // 吸引力增益（降低，避免过于激进）
const double D_GOAL_THRESHOLD = 5.0;   // 目标距离阈值（增加，提前减速）

// 排斥力参数
const double K_REP = 4.0;              // 排斥力增益（适度增强）
const double D_OBSTACLE_INFLUENCE = 20.0;  // 障碍物影响距离（保持20m）
const double D_OBSTACLE_CRITICAL = 12.0;   // 临界安全距离（12m开始大幅减速）
const double D_OBSTACLE_EMERGENCY = 8.0;   // 紧急避障距离（8m强制后退）

// 速度映射参数
const double K_SURGE = 1.0;            // 前进速度增益（增加到1.0）
const double K_HEAVE = 0.5;            // 垂直速度增益
const double K_YAW = 1.5;              // 偏航角速度增益

// 速度限制
const double MAX_SURGE = 1.5;          // 最大前进速度
const double MIN_SURGE = 0.5;          // 最小前进速度（提高到0.5，保证升降舵效果）
const double MAX_HEAVE = 0.5;          // 最大垂直速度
const double MAX_YAW_RATE = 0.5;       // 最大偏航角速度

// 前方障碍物检测
const double FRONT_CONE_ANGLE = 0.524; // 30度（弧度）
const double FRONT_CHECK_RANGE = 20.0; // 前方检测距离

// ================== 数据结构 ==================
struct Vector3D {
    double x, y, z;
    
    Vector3D() : x(0), y(0), z(0) {}
    Vector3D(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}
    
    Vector3D operator+(const Vector3D& v) const {
        return Vector3D(x + v.x, y + v.y, z + v.z);
    }
    
    Vector3D operator-(const Vector3D& v) const {
        return Vector3D(x - v.x, y - v.y, z - v.z);
    }
    
    Vector3D operator*(double s) const {
        return Vector3D(x * s, y * s, z * s);
    }
    
    double length() const {
        return std::sqrt(x*x + y*y + z*z);
    }
    
    Vector3D normalized() const {
        double len = length();
        if (len < 1e-6) return Vector3D(0, 0, 0);
        return Vector3D(x/len, y/len, z/len);
    }
};

// ================== 全局变量 ==================
Vector3D current_pos;
Vector3D current_vel;
double current_yaw = 0.0;
bool state_received = false;

Vector3D target_pos;
bool target_received = false;

pcl::PointCloud<pcl::PointXYZ>::Ptr obstacle_cloud(new pcl::PointCloud<pcl::PointXYZ>);
ros::Time last_cloud_time;

ros::Publisher cmd_vel_pub;
ros::Publisher viz_pub;
ros::Publisher obstacle_dist_pub;  // 发布前方障碍物距离

// ================== 工具函数 ==================
double clamp(double value, double min_val, double max_val) {
    return std::max(min_val, std::min(value, max_val));
}

double normalize_angle(double angle) {
    while (angle > M_PI) angle -= 2.0 * M_PI;
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
}

// 检查点是否在前方锥形区域内（3D版本）
bool is_in_front_cone(const Vector3D& point, const Vector3D& pos, double yaw, 
                       double cone_angle, double max_range) {
    Vector3D diff = point - pos;
    double dist = diff.length();
    
    if (dist > max_range || dist < 0.1) return false;
    
    // 计算水平距离和角度
    double horizontal_dist = std::sqrt(diff.x * diff.x + diff.y * diff.y);
    
    // 如果水平距离太小，认为在正上方或正下方，不在前方锥形内
    if (horizontal_dist < 0.1) return false;
    
    // 计算水平角度（yaw方向）
    double angle_to_point = std::atan2(diff.y, diff.x);
    double horizontal_angle_diff = std::abs(normalize_angle(angle_to_point - yaw));
    
    // 计算垂直角度（pitch方向）
    double vertical_angle = std::atan2(diff.z, horizontal_dist);
    double vertical_angle_diff = std::abs(vertical_angle);
    
    // 同时满足水平和垂直角度要求
    // 水平：±30度，垂直：±45度（更宽松，因为声呐垂直视场更大）
    return (horizontal_angle_diff < cone_angle) && (vertical_angle_diff < 0.785);  // 0.785 = 45度
}

// 获取前方最近障碍物距离
double get_front_obstacle_distance() {
    double min_dist = FRONT_CHECK_RANGE;
    int obstacles_in_cone = 0;
    
    // 【新增逻辑】判断是否处于下潜模式
    bool is_diving = (target_pos.z < current_pos.z - 1.0);
    
    for (const auto& pt : obstacle_cloud->points) {
        Vector3D obs_pos(pt.x, pt.y, pt.z);
        if (is_in_front_cone(obs_pos, current_pos, current_yaw, 
                            FRONT_CONE_ANGLE, FRONT_CHECK_RANGE)) {
            
            // 【激进策略】下潜时忽略下方障碍物
            // 只要在下方（比我深），就不算"前方障碍物"
            // 除非距离<3米（紧急避障）
            double dist = (obs_pos - current_pos).length();
            bool is_below = (obs_pos.z < current_pos.z);
            
            if (is_diving && is_below && dist > 3.0) {
                continue; // 下方>3米的都忽略，这是海底，不是墙
            }
            
            obstacles_in_cone++;
            if (dist < min_dist) {
                min_dist = dist;
                // 调试：输出最近障碍物信息
                ROS_INFO_THROTTLE(2.0, "Closest obstacle: dist=%.2fm, pos=(%.1f,%.1f,%.1f), uuv=(%.1f,%.1f,%.1f)", 
                                  dist, obs_pos.x, obs_pos.y, obs_pos.z,
                                  current_pos.x, current_pos.y, current_pos.z);
            }
        }
    }
    
    ROS_INFO_THROTTLE(2.0, "UUV pos=(%.1f,%.1f,%.1f) yaw=%.1f° | Points: %zu, In cone: %d, Min dist: %.2fm", 
                      current_pos.x, current_pos.y, current_pos.z, current_yaw * 180 / M_PI,
                      obstacle_cloud->points.size(), obstacles_in_cone, min_dist);
    
    return min_dist;
}

// 检查目标点是否在障碍物内
bool is_goal_in_obstacle() {
    for (const auto& pt : obstacle_cloud->points) {
        Vector3D obs_pos(pt.x, pt.y, pt.z);
        double dist = (target_pos - obs_pos).length();
        if (dist < 3.0) {  // 目标点距离障碍物<3米，认为不可达
            return true;
        }
    }
    return false;
}

// 计算临时目标（当原目标不可达时）
Vector3D compute_temporary_goal() {
    // 【改进策略】找到最近的障碍物，然后绕过它
    
    // 1. 找到前方最近的障碍物
    Vector3D nearest_obs = current_pos;
    double min_dist = 1000.0;
    
    for (const auto& pt : obstacle_cloud->points) {
        Vector3D obs_pos(pt.x, pt.y, pt.z);
        if (is_in_front_cone(obs_pos, current_pos, current_yaw, 
                            FRONT_CONE_ANGLE * 2, FRONT_CHECK_RANGE)) {
            double dist = (obs_pos - current_pos).length();
            if (dist < min_dist) {
                min_dist = dist;
                nearest_obs = obs_pos;
            }
        }
    }
    
    // 2. 计算绕行方向（垂直于当前航向）
    Vector3D forward_dir(std::cos(current_yaw), std::sin(current_yaw), 0);
    Vector3D right_dir(-std::sin(current_yaw), std::cos(current_yaw), 0);  // 右侧
    
    // 3. 判断障碍物在左侧还是右侧
    Vector3D to_obs = nearest_obs - current_pos;
    double cross = to_obs.x * right_dir.x + to_obs.y * right_dir.y;
    
    // 4. 向相反方向绕行
    Vector3D detour_dir = (cross > 0) ? (right_dir * -1.0) : right_dir;
    
    // 5. 临时目标：侧向移动10米，同时保持深度
    Vector3D temp_goal = current_pos + detour_dir * 10.0;
    temp_goal.z = current_pos.z;  // 保持当前深度
    
    ROS_WARN_THROTTLE(1.0, "Using temporary goal: (%.1f, %.1f, %.1f) to avoid obstacle at (%.1f, %.1f, %.1f)",
                     temp_goal.x, temp_goal.y, temp_goal.z,
                     nearest_obs.x, nearest_obs.y, nearest_obs.z);
    
    return temp_goal;
}

// ================== APF核心算法 ==================
Vector3D compute_attractive_force() {
    // 检查目标是否在障碍物内
    Vector3D effective_goal = target_pos;
    static bool goal_unreachable = false;
    
    if (is_goal_in_obstacle()) {
        if (!goal_unreachable) {
            ROS_WARN("Goal is inside obstacle! Using temporary goal.");
            goal_unreachable = true;
        }
        effective_goal = compute_temporary_goal();
    } else {
        goal_unreachable = false;
    }
    
    Vector3D diff = effective_goal - current_pos;
    double dist = diff.length();
    
    if (dist < D_GOAL_THRESHOLD) {
        // 接近目标时，吸引力线性减小
        return diff.normalized() * K_ATT * dist;
    } else {
        // 远离目标时，吸引力恒定
        return diff.normalized() * K_ATT * D_GOAL_THRESHOLD;
    }
}

Vector3D compute_repulsive_force() {
    Vector3D total_rep_force(0, 0, 0);
    
    // 降采样点云以提高性能
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filtered(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::VoxelGrid<pcl::PointXYZ> voxel_filter;
    voxel_filter.setInputCloud(obstacle_cloud);
    voxel_filter.setLeafSize(0.5f, 0.5f, 0.5f);
    voxel_filter.filter(*cloud_filtered);
    
    // 【新增逻辑】判断是否处于下潜模式
    // 在NED坐标系中，Z负值表示水下，target_pos.z < current_pos.z 表示目标更深
    bool is_diving_mode = (target_pos.z < current_pos.z - 1.0);
    
    for (const auto& pt : cloud_filtered->points) {
        Vector3D obs_pos(pt.x, pt.y, pt.z);
        Vector3D diff = current_pos - obs_pos;
        double dist = diff.length();
        
        // 【海底过滤器】下潜模式的激进策略
        // 核心思想：下潜时，下方的东西（海底）是我们的目的地，不是障碍物！
        // 只有在即将撞击（<3米）时才需要紧急避障
        if (is_diving_mode) {
            // 障碍物在下方（Z < UUV Z）
            bool is_below = (obs_pos.z < current_pos.z);
            
            if (is_below) {
                // 下潜时的策略：
                // 1. 距离>3米：完全忽略，这是海底，不是障碍物
                // 2. 距离<3米：紧急避障（可能是突出的岩石）
                const double EMERGENCY_DISTANCE = 3.0;  // 紧急避障距离
                
                if (dist > EMERGENCY_DISTANCE) {
                    continue;  // 忽略所有>3米的下方障碍物
                }
                // 如果dist < 3米，继续执行后面的斥力计算（紧急避障）
            }
        }
        
        if (dist < D_OBSTACLE_INFLUENCE && dist > 0.1) {
            // 排斥力公式: F_rep = k_rep * (1/d - 1/d0) * (1/d^2) * direction
            double magnitude = K_REP * (1.0/dist - 1.0/D_OBSTACLE_INFLUENCE) / (dist * dist);
            
            // 【新增优化】权重调整
            // 如果在下潜，即使不得不计算斥力，也降低垂直方向的斥力权重
            // 防止海底把 UUV "推" 上水面
            Vector3D force_vec = diff.normalized() * magnitude;
            if (is_diving_mode && force_vec.z > 0) { // 斥力向上
                force_vec.z *= 0.1; // 削弱垂直斥力，只保留水平避障能力
            }
            
            total_rep_force = total_rep_force + force_vec;
        }
    }
    
    return total_rep_force;
}

geometry_msgs::Twist compute_apf_velocity() {
    geometry_msgs::Twist cmd;
    
    // 1. 计算吸引力和排斥力
    Vector3D F_att = compute_attractive_force();
    Vector3D F_rep = compute_repulsive_force();
    Vector3D F_total = F_att + F_rep;
    
    // 2. 检查前方障碍物
    double front_dist = get_front_obstacle_distance();
    
    // 3. 计算期望航向
    double desired_yaw = std::atan2(F_total.y, F_total.x);
    double yaw_error = normalize_angle(desired_yaw - current_yaw);
    
    // 4. 计算前进方向的力
    double forward_force = F_total.x * std::cos(current_yaw) + F_total.y * std::sin(current_yaw);
    
    // 5. 映射到速度指令
    // 5.1 偏航角速度
    cmd.angular.z = clamp(K_YAW * yaw_error, -MAX_YAW_RATE, MAX_YAW_RATE);
    
    // 5.2 前进速度（考虑前方障碍物）
    double v_surge = K_SURGE * forward_force;
    
    // 【新增】下潜模式：禁止后退，必须保持前进
    // 如果在下潜（目标更深），即使APF想后退，也强制前进
    // 因为升降舵需要速度才能工作
    bool is_diving = (target_pos.z < current_pos.z - 1.0);
    
    // 【关键修改】三级避障策略
    if (front_dist < D_OBSTACLE_EMERGENCY && !is_diving) {
        // 紧急距离（<8m）：强制后退！
        v_surge = -0.5;  // 后退速度0.5m/s
        ROS_WARN_THROTTLE(0.5, "EMERGENCY! Obstacle at %.2fm! Reversing!", front_dist);
    } else if (front_dist < D_OBSTACLE_CRITICAL) {
        // 临界距离（8~12m）：大幅减速
        // 速度因子：0.2 ~ 0.5（最低20%速度）
        double speed_factor = (front_dist - D_OBSTACLE_EMERGENCY) / 
                             (D_OBSTACLE_CRITICAL - D_OBSTACLE_EMERGENCY);
        speed_factor = 0.2 + speed_factor * 0.3;  // 0.2~0.5
        v_surge *= speed_factor;
        ROS_WARN_THROTTLE(1.0, "Critical obstacle at %.2fm! Speed reduced to %.0f%%", 
                         front_dist, speed_factor * 100);
    } else if (front_dist < D_OBSTACLE_INFLUENCE) {
        // 影响距离（12~20m）：适度减速
        // 速度因子：0.5 ~ 1.0（最低50%速度）
        double speed_factor = (front_dist - D_OBSTACLE_CRITICAL) / 
                             (D_OBSTACLE_INFLUENCE - D_OBSTACLE_CRITICAL);
        speed_factor = 0.5 + speed_factor * 0.5;  // 0.5~1.0
        v_surge *= speed_factor;
        ROS_INFO_THROTTLE(1.0, "Obstacle at %.2fm, speed factor: %.2f", front_dist, speed_factor);
    }
    
    // 限制速度范围
    // 【关键修改】UUV不应该后退！应该先转向，然后前进
    // 后退会导致在原地打转，速度越来越慢
    if (v_surge > 0) {
        // 正向速度：最低0.5m/s（正常），下潜时最低1.0m/s
        double min_speed = is_diving ? 1.0 : 0.5;
        cmd.linear.x = clamp(v_surge, min_speed, MAX_SURGE);
    } else {
        // 负向速度：强制改为前进
        // 原因：目标在后方时，应该先转向（通过yaw_error），然后前进
        // 而不是后退，后退会导致失控
        double min_speed = is_diving ? 1.0 : 0.5;
        cmd.linear.x = min_speed;
        ROS_INFO_THROTTLE(1.0, "APF negative speed %.2f, using forward motion", v_surge);
    }
    
    // 5.3 垂直速度
    // 【重要修改】APF不再控制垂直方向！
    // 深度控制完全由tracking_controller的PID负责
    // APF只负责水平避障（前进速度和转向）
    // 如果APF试图控制深度，会与PID冲突，导致下潜失败
    cmd.linear.z = 0.0;  // 不干涉深度控制
    
    return cmd;
}

// ================== 回调函数 ==================
void state_callback(const uuv_msgs::UuvState::ConstPtr& msg) {
    // 注意：UUV内部Z是深度（正值），需要转换为NED坐标系（负值）
    // 点云数据在world坐标系中，Z负值表示水下
    current_pos = Vector3D(msg->x, msg->y, -msg->z);  // Z取负号！
    current_vel = Vector3D(msg->u, msg->v, msg->w);
    current_yaw = msg->psi;
    state_received = true;
}

void reference_callback(const uuv_msgs::ReferenceState::ConstPtr& msg) {
    // 注意：ReferenceState的Z也是深度（正值），需要转换为NED坐标系（负值）
    target_pos = Vector3D(msg->x, msg->y, -msg->z);  // Z取负号！
    target_received = true;
}

void pointcloud_callback(const sensor_msgs::PointCloud2::ConstPtr& msg) {
    pcl::fromROSMsg(*msg, *obstacle_cloud);
    last_cloud_time = ros::Time::now();
    
    // 调试：输出点云信息
    ROS_INFO_THROTTLE(2.0, "Received point cloud: %zu points, frame: %s", 
                      obstacle_cloud->points.size(), msg->header.frame_id.c_str());
}

// ================== 可视化 ==================
void publish_visualization() {
    visualization_msgs::MarkerArray markers;
    
    // 1. 吸引力向量
    visualization_msgs::Marker att_marker;
    att_marker.header.frame_id = "world";
    att_marker.header.stamp = ros::Time::now();
    att_marker.ns = "attractive_force";
    att_marker.id = 0;
    att_marker.type = visualization_msgs::Marker::ARROW;
    att_marker.action = visualization_msgs::Marker::ADD;
    
    Vector3D F_att = compute_attractive_force();
    geometry_msgs::Point start, end;
    start.x = current_pos.x;
    start.y = current_pos.y;
    start.z = current_pos.z;
    end.x = current_pos.x + F_att.x * 2.0;
    end.y = current_pos.y + F_att.y * 2.0;
    end.z = current_pos.z + F_att.z * 2.0;
    
    att_marker.points.push_back(start);
    att_marker.points.push_back(end);
    att_marker.scale.x = 0.3;
    att_marker.scale.y = 0.5;
    att_marker.color.r = 0.0;
    att_marker.color.g = 1.0;
    att_marker.color.b = 0.0;
    att_marker.color.a = 0.8;
    markers.markers.push_back(att_marker);
    
    // 2. 排斥力向量
    visualization_msgs::Marker rep_marker = att_marker;
    rep_marker.ns = "repulsive_force";
    rep_marker.id = 1;
    
    Vector3D F_rep = compute_repulsive_force();
    end.x = current_pos.x + F_rep.x * 2.0;
    end.y = current_pos.y + F_rep.y * 2.0;
    end.z = current_pos.z + F_rep.z * 2.0;
    
    rep_marker.points.clear();
    rep_marker.points.push_back(start);
    rep_marker.points.push_back(end);
    rep_marker.color.r = 1.0;
    rep_marker.color.g = 0.0;
    rep_marker.color.b = 0.0;
    markers.markers.push_back(rep_marker);
    
    // 3. 合力向量
    visualization_msgs::Marker total_marker = att_marker;
    total_marker.ns = "total_force";
    total_marker.id = 2;
    
    Vector3D F_total = F_att + F_rep;
    end.x = current_pos.x + F_total.x * 2.0;
    end.y = current_pos.y + F_total.y * 2.0;
    end.z = current_pos.z + F_total.z * 2.0;
    
    total_marker.points.clear();
    total_marker.points.push_back(start);
    total_marker.points.push_back(end);
    total_marker.color.r = 1.0;
    total_marker.color.g = 1.0;
    total_marker.color.b = 0.0;
    total_marker.scale.x = 0.4;
    total_marker.scale.y = 0.6;
    markers.markers.push_back(total_marker);
    
    viz_pub.publish(markers);
}

// ================== 主函数 ==================
int main(int argc, char** argv) {
    ros::init(argc, argv, "apf_local_planner");
    ros::NodeHandle nh;
    
    ROS_INFO("APF Local Planner started");
    
    // 订阅
    ros::Subscriber state_sub = nh.subscribe("/state", 10, state_callback);
    ros::Subscriber ref_sub = nh.subscribe("/reference_state", 10, reference_callback);
    ros::Subscriber cloud_sub = nh.subscribe("/sonar", 1, pointcloud_callback);
    
    // 发布
    cmd_vel_pub = nh.advertise<geometry_msgs::Twist>("/cmd_vel_apf", 10);
    viz_pub = nh.advertise<visualization_msgs::MarkerArray>("/apf_forces", 10);
    obstacle_dist_pub = nh.advertise<std_msgs::Float64>("/front_obstacle_distance", 10);
    
    ros::Rate rate(20);  // 20Hz控制频率
    
    while (ros::ok()) {
        ros::spinOnce();
        
        if (!state_received || !target_received) {
            ROS_WARN_THROTTLE(2.0, "Waiting for state and reference...");
            rate.sleep();
            continue;
        }
        
        // 检查点云数据是否过时
        if ((ros::Time::now() - last_cloud_time).toSec() > 1.0) {
            ROS_WARN_THROTTLE(2.0, "Point cloud data is stale");
        }
        
        // 计算APF速度指令
        geometry_msgs::Twist cmd = compute_apf_velocity();
        cmd_vel_pub.publish(cmd);
        
        // 发布前方障碍物距离
        double front_dist = get_front_obstacle_distance();
        std_msgs::Float64 dist_msg;
        dist_msg.data = front_dist;
        obstacle_dist_pub.publish(dist_msg);
        
        // 发布可视化
        publish_visualization();
        
        // 输出调试信息
        double dist_to_goal = (target_pos - current_pos).length();
        // front_dist已在上面声明，直接使用
        ROS_INFO_THROTTLE(1.0, "UUV:(%.1f,%.1f,%.1f) → Goal:(%.1f,%.1f,%.1f) Dist:%.2fm | Obstacle:%.2fm | Cmd: v=%.2f w=%.2f vz=%.2f",
                         current_pos.x, current_pos.y, current_pos.z,
                         target_pos.x, target_pos.y, target_pos.z,
                         dist_to_goal, front_dist, cmd.linear.x, cmd.angular.z, cmd.linear.z);
        
        rate.sleep();
    }
    
    return 0;
}
