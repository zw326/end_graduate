#include <ros/ros.h>
#include <uuv_msgs/ReferenceState.h>
#include <uuv_msgs/UuvState.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <std_msgs/Float64.h>
#include <locale.h> // 或者 <clocale>
#include <cmath>
#include <vector>

// 路径点结构
struct Waypoint {
    double x, y, z;
    double psi;  // 期望航向
    double u;    // 期望速度
    std::string description;  // 描述（用于调试）
    
    Waypoint(double x_, double y_, double z_, double psi_, double u_, std::string desc = "")
        : x(x_), y(y_), z(z_), psi(psi_), u(u_), description(desc) {}
};

class TrajectoryGenerator {
private:
    ros::NodeHandle nh_;
    ros::Publisher ref_pub_;
    ros::Publisher planned_path_pub_;      // 发布完整规划路径
    ros::Publisher current_waypoint_pub_;  // 发布当前跟踪点
    ros::Subscriber state_sub_;
    ros::Subscriber obstacle_dist_sub_;    // 订阅前方障碍物距离
    ros::Timer timer_;
    
    // 轨迹参数
    std::string traj_type_;
    double start_x_, start_y_, start_z_;
    double line_length_, line_spacing_;
    double desired_speed_, desired_depth_;
    int num_lines_;
    double dive_depth_;  // 垂直下潜深度
    
    // 双层参数
    double depth_layer1_, depth_layer2_;  // 两层深度
    int lines_per_layer_;                 // 每层的扫描线数量
    
    // 3D对角线参数
    double end_x_, end_y_, end_z_;  // 终点坐标
    
    // 当前状态
    int current_line_;
    double current_progress_;
    bool forward_direction_;
    int current_layer_;  // 当前层（0或1）
    
    // UUV状态（用于路径跟踪）
    double uuv_x_, uuv_y_, uuv_z_;
    bool state_received_;
    
    // 当前路径点
    double current_waypoint_x_, current_waypoint_y_, current_waypoint_z_;
    
    // 路径跟踪相关
    std::vector<Waypoint> waypoints_;  // 所有路径点
    int current_waypoint_idx_;         // 当前路径点索引
    bool path_generated_;              // 路径是否已生成
    double waypoint_reach_distance_;   // 到达路径点的距离阈值（动态调整）
    double waypoint_reach_distance_normal_;   // 正常情况下的切换距离
    double waypoint_reach_distance_obstacle_; // 有障碍物时的切换距离
    double front_obstacle_distance_;   // 前方障碍物距离
    ros::Time last_obstacle_update_;   // 上次障碍物信息更新时间
    
public:
    TrajectoryGenerator() : nh_("~"), current_line_(0), current_progress_(0.0), 
                            forward_direction_(true), current_layer_(0),
                            state_received_(false), uuv_x_(0), uuv_y_(0), uuv_z_(0),
                            current_waypoint_x_(0), current_waypoint_y_(0), current_waypoint_z_(0),
                            current_waypoint_idx_(0), path_generated_(false), 
                            waypoint_reach_distance_normal_(5.0),    // 正常情况：5米
                            waypoint_reach_distance_obstacle_(10.0), // 有障碍物：10米（更激进）
                            waypoint_reach_distance_(5.0),           // 初始值：5米
                            front_obstacle_distance_(20.0) {         // 初始假设无障碍物
        // 读取参数
        nh_.param<std::string>("trajectory_type", traj_type_, "straight");
        nh_.param("start_x", start_x_, 20.0);
        nh_.param("start_y", start_y_, -10.0);
        nh_.param("start_z", start_z_, 4.0);
        nh_.param("line_length", line_length_, 40.0);
        nh_.param("line_spacing", line_spacing_, 5.0);
        nh_.param("desired_speed", desired_speed_, 1.5);
        nh_.param("desired_depth", desired_depth_, 4.0);
        nh_.param("num_lines", num_lines_, 3);
        nh_.param("dive_depth", dive_depth_, 10.0);  // 默认下潜10米
        
        // 双层参数
        nh_.param("depth_layer1", depth_layer1_, 3.0);   // 第一层深度
        nh_.param("depth_layer2", depth_layer2_, 6.0);   // 第二层深度
        nh_.param("lines_per_layer", lines_per_layer_, 3); // 每层扫描线数
        
        // 3D对角线参数
        nh_.param("end_x", end_x_, 60.0);  // 终点x
        nh_.param("end_y", end_y_, 35.0);  // 终点y
        nh_.param("end_z", end_z_, 10.0);  // 终点z（深度）
        
        ref_pub_ = nh_.advertise<uuv_msgs::ReferenceState>("/reference_state", 10);
        planned_path_pub_ = nh_.advertise<visualization_msgs::MarkerArray>("/planned_path_markers", 10, true);
        current_waypoint_pub_ = nh_.advertise<visualization_msgs::Marker>("/current_waypoint_marker", 10);
        state_sub_ = nh_.subscribe("/state", 10, &TrajectoryGenerator::stateCallback, this);
        obstacle_dist_sub_ = nh_.subscribe("/front_obstacle_distance", 10, &TrajectoryGenerator::obstacleDistCallback, this);
        timer_ = nh_.createTimer(ros::Duration(0.1), &TrajectoryGenerator::timerCallback, this);
        
        last_obstacle_update_ = ros::Time::now();
        
        ROS_INFO("轨迹生成器启动: 类型=%s, 速度=%.2f m/s", traj_type_.c_str(), desired_speed_);
        ROS_INFO("双层割草机: 第1层深度=%.1fm, 第2层深度=%.1fm, 每层%d条线", 
                 depth_layer1_, depth_layer2_, lines_per_layer_);
        
        // 如果是路径跟踪模式，生成并发布完整路径
        if (traj_type_ == "lawnmower_dual_path") {
            generateDualLayerWaypoints();
            publishPlannedPath();
            ROS_INFO("路径跟踪模式：生成了%zu个路径点，到达距离阈值=%.1fm", 
                     waypoints_.size(), waypoint_reach_distance_);
        } else {
            ROS_INFO("基于时间的轨迹跟踪模式");
        }
    }
    
    void stateCallback(const uuv_msgs::UuvState::ConstPtr& msg) {
        uuv_x_ = msg->x;
        uuv_y_ = msg->y;
        uuv_z_ = msg->z;
        state_received_ = true;
        
        // 检测是否到达当前路径点
        double dx = current_waypoint_x_ - uuv_x_;
        double dy = current_waypoint_y_ - uuv_y_;
        double distance = sqrt(dx*dx + dy*dy);
        
        // 记录上一次的路径点索引
        static int last_waypoint_idx = -1;
        int current_waypoint_idx = (int)current_progress_;
        
        // 只有当路径点索引没变化时才检测到达
        if (current_waypoint_idx == last_waypoint_idx) {
            // 到达路径点（距离<3米）
            if (distance < 3.0) {
                current_progress_ += 1.0;  // 切换到下一个路径点
                ROS_INFO("到达路径点%d, 距离=%.2fm, 切换到下一个", current_waypoint_idx + 1, distance);
                last_waypoint_idx = current_waypoint_idx + 1;  // 更新索引
            }
        } else {
            // 路径点已经变化,更新索引
            last_waypoint_idx = current_waypoint_idx;
        }
    }
    
    void obstacleDistCallback(const std_msgs::Float64::ConstPtr& msg) {
        // 接收前方障碍物距离
        front_obstacle_distance_ = msg->data;
        last_obstacle_update_ = ros::Time::now();
        
        // 【动态调整路径点切换距离】
        // 策略：更激进的切换，避免被困在障碍物附近
        // - 障碍物 > 18m：正常距离（5m）
        // - 障碍物 15~18m：开始扩大（5~10m线性插值）
        // - 障碍物 < 15m：大幅扩大（10m），强制提前切换
        
        const double OBSTACLE_FAR = 18.0;    // 远距离阈值（提高到18m）
        const double OBSTACLE_NEAR = 15.0;   // 近距离阈值（提高到15m）
        
        if (front_obstacle_distance_ > OBSTACLE_FAR) {
            // 无障碍物威胁，使用正常距离
            waypoint_reach_distance_ = waypoint_reach_distance_normal_;
        } else if (front_obstacle_distance_ < OBSTACLE_NEAR) {
            // 障碍物很近，大幅扩大切换距离到10米
            waypoint_reach_distance_ = 10.0;  // 强制10米切换
            
            ROS_WARN_THROTTLE(2.0, "近距离障碍物(%.1fm)，路径点切换距离扩大到%.1fm", 
                             front_obstacle_distance_, waypoint_reach_distance_);
        } else {
            // 过渡区域，线性插值（5m -> 10m）
            double t = (front_obstacle_distance_ - OBSTACLE_NEAR) / (OBSTACLE_FAR - OBSTACLE_NEAR);
            waypoint_reach_distance_ = 10.0 + t * (waypoint_reach_distance_normal_ - 10.0);
            
            ROS_INFO_THROTTLE(2.0, "障碍物(%.1fm)，切换距离调整为%.1fm", 
                             front_obstacle_distance_, waypoint_reach_distance_);
        }
    }
    
    void timerCallback(const ros::TimerEvent&) {
        uuv_msgs::ReferenceState ref;
        ref.header.stamp = ros::Time::now();
        ref.header.frame_id = "world";
        
        if (traj_type_ == "lawnmower_dual") {
            generateDualLayerLawnmower(ref);
        } else if (traj_type_ == "lawnmower_dual_path") {
            generateDualLayerLawnmowerPathTracking(ref);
        } else if (traj_type_ == "vertical_dive") {
            generateVerticalDive(ref);
        }
        
        ref_pub_.publish(ref);
    }
    
    
    void generateDualLayerLawnmower(uuv_msgs::ReferenceState& ref) {
        // 双层割草机扫描 - 基于时间的轨迹跟踪
        // 使用current_layer_来区分当前在哪一层
        
        double R = 10.0;  // 转弯半径
        double half_arc = M_PI * R;  // 180度圆弧长度
        double scan_length = line_length_;
        double scan_spacing = line_spacing_;
        int total_lines = lines_per_layer_;
        
        // 完成所有扫描线后进入下一阶段
        if (current_line_ >= total_lines) {
            if (current_layer_ == 0) {
                // ========== 第一层完成,进入层间过渡 ==========
                current_layer_ = 1;
                current_line_ = 0;
                current_progress_ = 0.0;
                ROS_INFO("第一层完成,开始层间过渡: %.1fm -> %.1fm", depth_layer1_, depth_layer2_);
            } else if (current_layer_ == 1) {
                // ========== 层间过渡完成,进入第二层 ==========
                current_layer_ = 2;
                current_line_ = 0;
                current_progress_ = 0.0;
                ROS_INFO("层间过渡完成,进入第二层扫描: 深度%.1fm", depth_layer2_);
            } else {
                // ========== 第二层完成,任务结束 ==========
                ref.x = start_x_ + (total_lines - 1) * scan_spacing;
                ref.y = ((total_lines - 1) % 2 == 0) ? (start_y_ + scan_length) : start_y_;
                ref.z = depth_layer2_;
                ref.psi = ((total_lines - 1) % 2 == 0) ? M_PI / 2 : -M_PI / 2;
                ref.u = 0.0;
                
                static bool done = false;
                if (!done) {
                    ROS_INFO("双层割草机扫描完成！");
                    done = true;
                }
                return;
            }
        }
        
        if (current_layer_ == 0) {
            // ========== 第一层 ==========
            ref.z = depth_layer1_;
            executeLawnmowerLine(ref, depth_layer1_, total_lines, R, scan_length, scan_spacing, half_arc);
            
        } else if (current_layer_ == 1) {
            // ========== 层间过渡 ==========
            // 过渡段分为两个阶段：
            // 1. 斜下潜到第二层起点
            // 2. 在起点停留，让AUV调整姿态
            
            // 计算起点和终点
            double x1 = start_x_ + (total_lines - 1) * scan_spacing;  // 第一层终点x
            double y1 = ((total_lines - 1) % 2 == 0) ? (start_y_ + scan_length) : start_y_;  // 第一层终点y
            double x2 = start_x_;  // 第二层起点x（第一条扫描线）
            double y2 = start_y_;  // 第二层起点y（扫描线底端）
            
            // 计算水平距离和深度变化
            double horizontal_distance = sqrt(pow(x2 - x1, 2) + pow(y2 - y1, 2));
            double depth_change = fabs(depth_layer2_ - depth_layer1_);
            
            // 根据深度变化调整过渡距离（确保有足够时间下潜）
            double vertical_speed = 0.15;  // 实际可达到的垂直速度（m/s）
            double horizontal_speed = desired_speed_ * 0.8;  // 过渡水平速度
            double transition_time = depth_change / vertical_speed;  // 所需时间
            double min_transition_length = horizontal_speed * transition_time;  // 所需距离
            double transition_length = std::max(horizontal_distance, min_transition_length);
            
            // 调整时间：在起点停留5秒让AUV调整姿态
            double adjustment_time = 5.0;  // 秒
            
            // 检查AUV是否接近目标深度（基于实际位置判断）
            bool depth_reached = false;
            if (state_received_) {
                double depth_error = fabs(uuv_z_ - depth_layer2_);
                depth_reached = (depth_error < 2.0);  // 深度误差小于2米认为到达
            }
            
            if (!depth_reached && current_progress_ < transition_length) {
                // 阶段1：斜下潜到第二层起点
                double t = current_progress_ / transition_length;
                
                // 水平位置和深度同步插值（斜下潜一步到位）
                ref.x = x1 + t * (x2 - x1);
                ref.y = y1 + t * (y2 - y1);
                ref.z = depth_layer1_ + t * (depth_layer2_ - depth_layer1_);
                
                ref.psi = atan2(y2 - y1, x2 - x1);
                ref.u = desired_speed_ * 0.8;  // 过渡时降速20%
                
                current_progress_ += ref.u * 0.1;
                
            } else if (current_progress_ < transition_length + adjustment_time / 0.1) {
                // 阶段2：在第二层起点停留，让AUV调整姿态
                ref.x = x2;
                ref.y = y2;
                ref.z = depth_layer2_;
                ref.psi = M_PI / 2;  // 朝向第一条扫描线方向（y正方向）
                ref.u = 0.0;  // 停止，让控制器调整姿态
                
                current_progress_ += 1.0;  // 每0.1秒递增1
                
                // 输出调整进度
                static int last_adjust_output = -1;
                int adjust_progress = (int)((current_progress_ - transition_length) * 0.1);
                if (adjust_progress != last_adjust_output) {
                    ROS_INFO("姿态调整中: %.1f/%.1f秒", adjust_progress * 0.1, adjustment_time);
                    last_adjust_output = adjust_progress;
                }
                
            } else {
                // 过渡完成：进入第二层
                if (depth_reached) {
                    ROS_INFO("过渡完成，进入第二层: UUV深度=%.1fm, 目标深度=%.1fm", uuv_z_, depth_layer2_);
                }
                current_line_ = total_lines;  // 触发进入第二层
            }
            
        } else {
            // ========== 第二层 ==========
            ref.z = depth_layer2_;
            executeLawnmowerLine(ref, depth_layer2_, total_lines, R, scan_length, scan_spacing, half_arc);
        }
    }
    
    void executeLawnmowerLine(uuv_msgs::ReferenceState& ref, double depth, 
                             int total_lines, double R, double scan_length, 
                             double scan_spacing, double half_arc) {
        // 执行单层割草机扫描逻辑（直线转弯版本）
        ref.z = depth;
        
        double line_x = start_x_ + current_line_ * scan_spacing;
        bool is_forward = (current_line_ % 2 == 0);
        
        // 转弯段长度：固定使用30米（直线转弯）
        double turn_length = 30.0;  // 转角处的直线长度固定为30米
        double line_total = scan_length + turn_length;
        
        if (current_progress_ < scan_length) {
            // ========== 扫描直线段 ==========
            ref.u = desired_speed_;
            
            if (is_forward) {
                ref.x = line_x;
                ref.y = start_y_ + current_progress_;
                ref.psi = M_PI / 2;  // 朝y正方向
            } else {
                ref.x = line_x;
                ref.y = start_y_ + scan_length - current_progress_;
                ref.psi = -M_PI / 2;  // 朝y负方向
            }
            
        } else if (current_progress_ < line_total && current_line_ < total_lines - 1) {
            // ========== 转弯段（直线转弯）==========
            double turn_progress = current_progress_ - scan_length;
            double turn_t = turn_progress / turn_length;  // 0到1
            
            ref.u = desired_speed_;  // 转弯时保持速度
            
            double next_line_x = start_x_ + (current_line_ + 1) * scan_spacing;
            
            if (is_forward) {
                // 正向转反向：从当前线的顶端直线移动到下一线的顶端
                ref.x = line_x + turn_t * (next_line_x - line_x);
                ref.y = start_y_ + scan_length;
                ref.psi = 0.0;  // 朝x正方向
            } else {
                // 反向转正向：从当前线的底端直线移动到下一线的底端
                ref.x = line_x + turn_t * (next_line_x - line_x);
                ref.y = start_y_;
                ref.psi = 0.0;  // 朝x正方向
            }
            
        } else {
            // 进入下一条线
            current_line_++;
            current_progress_ = 0.0;
            return;
        }
        
        current_progress_ += ref.u * 0.1;
    }
    
    
    void generateVerticalDive(uuv_msgs::ReferenceState& ref) {
        // 斜向下潜测试 - 前进同时下潜
        // 从当前位置开始，沿y轴前进，同时增加深度
        
        // 初始化起点（第一次调用时记录UUV当前位置）
        static bool initialized = false;
        static double dive_start_x = 0.0;
        static double dive_start_y = 0.0;
        static double dive_start_z = 0.0;
        
        if (!initialized && state_received_) {
            dive_start_x = uuv_x_;
            dive_start_y = uuv_y_;
            dive_start_z = uuv_z_;
            initialized = true;
            ROS_INFO("斜向下潜测试开始: 起点(%.1f, %.1f, %.1f)", 
                     dive_start_x, dive_start_y, dive_start_z);
        }
        
        // 下潜参数
        double forward_distance = 100.0;  // 前进100米
        double dive_depth = dive_depth_;  // 使用配置的下潜深度
        double dive_duration = 80.0;      // 80秒完成（速度约1.25 m/s）
        
        // 计算当前应该到达的位置
        double elapsed_time = current_progress_ * 0.1;  // 累计时间（秒）
        
        if (elapsed_time < dive_duration) {
            // 下潜阶段：线性前进+下潜
            double t = elapsed_time / dive_duration;  // 0到1
            
            ref.x = dive_start_x;  // x保持不变
            ref.y = dive_start_y + t * forward_distance;  // 沿y轴前进
            ref.z = dive_start_z + t * dive_depth;  // 深度增加（z正方向=下潜）
            ref.psi = M_PI / 2;  // 航向90度（朝y正方向）
            ref.u = 1.5;  // 期望速度1.5 m/s
            
            // 每2秒输出一次
            static int last_output = -1;
            int current_output = (int)(elapsed_time / 2.0);
            if (current_output != last_output) {
                ROS_INFO("斜向下潜: 时间=%.1fs, 位置=(%.1f,%.1f,%.1f), UUV=(%.1f,%.1f,%.1f)", 
                         elapsed_time, ref.x, ref.y, ref.z, uuv_x_, uuv_y_, uuv_z_);
                last_output = current_output;
            }
            
        } else {
            // 下潜完成，保持在终点
            ref.x = dive_start_x;
            ref.y = dive_start_y + forward_distance;
            ref.z = dive_start_z + dive_depth;
            ref.psi = M_PI / 2;
            ref.u = 0.0;  // 停止
            
            static bool done = false;
            if (!done) {
                ROS_INFO("斜向下潜完成！目标=(%.1f,%.1f,%.1f), UUV=(%.1f,%.1f,%.1f)", 
                         ref.x, ref.y, ref.z, uuv_x_, uuv_y_, uuv_z_);
                done = true;
            }
        }
        
        current_progress_ += 1.0;  // 每0.1秒递增1
    }
    
    // ========== 路径跟踪相关函数 ==========
    
    void generateDualLayerWaypoints() {
        // 生成双层割草机的所有路径点
        waypoints_.clear();
        
        double scan_length = line_length_;
        double scan_spacing = line_spacing_;
        int total_lines = lines_per_layer_;
        double turn_length = 30.0;  // 转弯直线长度
        double waypoint_spacing_layer1 = 5.0;  // 第一层路径点间距（米）
        double waypoint_spacing_layer2 = 8.0;  // 第二层路径点间距（米）- 更大，减少波动
        
        // ========== 第一层扫描线 ==========
        generateLayerWaypoints(depth_layer1_, total_lines, scan_length, scan_spacing, 
                              turn_length, waypoint_spacing_layer1, "第一层");
        
        // ========== 层间过渡段 ==========
        // 过渡起点：第一层最后一条线的终点
        double x1 = start_x_ + (total_lines - 1) * scan_spacing;
        double y1 = ((total_lines - 1) % 2 == 0) ? (start_y_ + scan_length) : start_y_;
        
        // 过渡终点：第二层第一条线的起点
        double x2 = start_x_;
        double y2 = start_y_;
        
        // 生成过渡段路径点（使用更密集的路径点让过渡更平滑）
        double transition_distance = sqrt(pow(x2 - x1, 2) + pow(y2 - y1, 2));
        double transition_waypoint_spacing = 3.0;  // 过渡段使用更小的间距
        int num_transition_points = std::max(5, (int)(transition_distance / transition_waypoint_spacing));
        
        for (int i = 0; i <= num_transition_points; i++) {
            double t = (double)i / num_transition_points;
            double x = x1 + t * (x2 - x1);
            double y = y1 + t * (y2 - y1);
            double z = depth_layer1_ + t * (depth_layer2_ - depth_layer1_);
            double psi = atan2(y2 - y1, x2 - x1);
            
            waypoints_.push_back(Waypoint(x, y, z, psi, desired_speed_ * 0.8, "过渡段"));
        }
        
        // 在第二层起点添加预备点，让AUV稳定姿态
        waypoints_.push_back(Waypoint(x2, y2, depth_layer2_, M_PI/2, 0.0, "第二层预备"));
        waypoints_.push_back(Waypoint(x2, y2, depth_layer2_, M_PI/2, desired_speed_ * 0.5, "第二层启动"));
        
        // ========== 第二层扫描线 ==========
        // 第二层使用更大的路径点间距，减少频繁切换导致的波动
        generateLayerWaypoints(depth_layer2_, total_lines, scan_length, scan_spacing, 
                              turn_length, waypoint_spacing_layer2, "第二层");
        
        ROS_INFO("生成路径点完成：第一层(间距%.1fm) + 过渡段 + 第二层(间距%.1fm)，共%zu个点", 
                 waypoint_spacing_layer1, waypoint_spacing_layer2, waypoints_.size());
    }
    
    void generateLayerWaypoints(double depth, int total_lines, double scan_length, 
                               double scan_spacing, double turn_length, 
                               double waypoint_spacing, std::string layer_name) {
        // 为单层生成路径点
        
        for (int line = 0; line < total_lines; line++) {
            double line_x = start_x_ + line * scan_spacing;
            bool is_forward = (line % 2 == 0);
            
            // 扫描线路径点
            int num_scan_points = std::max(2, (int)(scan_length / waypoint_spacing));
            
            for (int i = 0; i <= num_scan_points; i++) {
                double progress = (double)i / num_scan_points * scan_length;
                double x = line_x;
                double y, psi;
                
                if (is_forward) {
                    y = start_y_ + progress;
                    psi = M_PI / 2;
                } else {
                    y = start_y_ + scan_length - progress;
                    psi = -M_PI / 2;
                }
                
                char desc[100];
                snprintf(desc, sizeof(desc), "%s-线%d", layer_name.c_str(), line + 1);
                waypoints_.push_back(Waypoint(x, y, depth, psi, desired_speed_, desc));
            }
            
            // 转弯段路径点（除了最后一条线）
            if (line < total_lines - 1) {
                double next_line_x = start_x_ + (line + 1) * scan_spacing;
                int num_turn_points = std::max(3, (int)(turn_length / waypoint_spacing));
                
                for (int i = 1; i <= num_turn_points; i++) {
                    double t = (double)i / num_turn_points;
                    double x = line_x + t * (next_line_x - line_x);
                    double y = is_forward ? (start_y_ + scan_length) : start_y_;
                    double psi = 0.0;  // 朝x正方向
                    
                    // 转弯时降低速度，让AUV有更多时间调整航向
                    double turn_speed = desired_speed_ * 0.8;
                    
                    char desc[100];
                    snprintf(desc, sizeof(desc), "%s-转弯%d", layer_name.c_str(), line + 1);
                    waypoints_.push_back(Waypoint(x, y, depth, psi, turn_speed, desc));
                }
            }
        }
    }
    
    void publishPlannedPath() {
        // 发布完整规划路径（灰色线）
        if (waypoints_.empty()) return;
        
        visualization_msgs::MarkerArray marker_array;
        
        // 路径线
        visualization_msgs::Marker path_line;
        path_line.header.frame_id = "world";
        path_line.header.stamp = ros::Time::now();
        path_line.ns = "planned_path";
        path_line.id = 0;
        path_line.type = visualization_msgs::Marker::LINE_STRIP;
        path_line.action = visualization_msgs::Marker::ADD;
        path_line.scale.x = 0.15;  // 线宽
        path_line.color.r = 0.7;
        path_line.color.g = 0.7;
        path_line.color.b = 0.7;
        path_line.color.a = 0.8;
        path_line.pose.orientation.w = 1.0;
        
        for (const auto& wp : waypoints_) {
            geometry_msgs::Point p;
            p.x = wp.x;
            p.y = wp.y;
            p.z = -wp.z;  // rviz中z轴向上，所以取负
            path_line.points.push_back(p);
        }
        
        marker_array.markers.push_back(path_line);
        
        // 路径点球（小球标记每个路径点）
        for (size_t i = 0; i < waypoints_.size(); i++) {
            visualization_msgs::Marker sphere;
            sphere.header.frame_id = "world";
            sphere.header.stamp = ros::Time::now();
            sphere.ns = "waypoint_spheres";
            sphere.id = i;
            sphere.type = visualization_msgs::Marker::SPHERE;
            sphere.action = visualization_msgs::Marker::ADD;
            sphere.pose.position.x = waypoints_[i].x;
            sphere.pose.position.y = waypoints_[i].y;
            sphere.pose.position.z = -waypoints_[i].z;
            sphere.pose.orientation.w = 1.0;
            sphere.scale.x = 0.5;
            sphere.scale.y = 0.5;
            sphere.scale.z = 0.5;
            sphere.color.r = 0.5;
            sphere.color.g = 0.5;
            sphere.color.b = 0.5;
            sphere.color.a = 0.6;
            
            marker_array.markers.push_back(sphere);
        }
        
        planned_path_pub_.publish(marker_array);
        ROS_INFO("发布完整规划路径：%zu个路径点", waypoints_.size());
    }
    
    void publishCurrentWaypoint() {
        // 发布当前跟踪点（红色球）
        if (current_waypoint_idx_ >= waypoints_.size()) return;
        
        visualization_msgs::Marker marker;
        marker.header.frame_id = "world";
        marker.header.stamp = ros::Time::now();
        marker.ns = "current_waypoint";
        marker.id = 0;
        marker.type = visualization_msgs::Marker::SPHERE;
        marker.action = visualization_msgs::Marker::ADD;
        
        const Waypoint& wp = waypoints_[current_waypoint_idx_];
        marker.pose.position.x = wp.x;
        marker.pose.position.y = wp.y;
        marker.pose.position.z = -wp.z;
        marker.pose.orientation.w = 1.0;
        
        marker.scale.x = 1.5;
        marker.scale.y = 1.5;
        marker.scale.z = 1.5;
        
        marker.color.r = 1.0;
        marker.color.g = 0.0;
        marker.color.b = 0.0;
        marker.color.a = 1.0;
        
        current_waypoint_pub_.publish(marker);
    }
    
    void generateDualLayerLawnmowerPathTracking(uuv_msgs::ReferenceState& ref) {
        // 路径跟踪版本的双层割草机
        
        if (waypoints_.empty()) {
            ROS_WARN_THROTTLE(5, "路径点为空，无法进行路径跟踪");
            ref.u = 0.0;
            return;
        }
        
        // 检查是否完成所有路径点
        if (current_waypoint_idx_ >= waypoints_.size()) {
            // 任务完成，保持在最后一个路径点
            const Waypoint& last_wp = waypoints_.back();
            ref.x = last_wp.x;
            ref.y = last_wp.y;
            ref.z = last_wp.z;
            ref.psi = last_wp.psi;
            ref.u = 0.0;
            
            static bool done = false;
            if (!done) {
                ROS_INFO("路径跟踪完成！共跟踪了%zu个路径点", waypoints_.size());
                done = true;
            }
            return;
        }
        
        // 获取当前路径点
        const Waypoint& current_wp = waypoints_[current_waypoint_idx_];
        
        // 发布当前参考点
        ref.x = current_wp.x;
        ref.y = current_wp.y;
        ref.z = current_wp.z;
        ref.psi = current_wp.psi;
        ref.u = current_wp.u;
        
        // 发布当前跟踪点可视化
        publishCurrentWaypoint();
        
        // 检查是否到达当前路径点
        if (state_received_) {
            double dx = current_wp.x - uuv_x_;
            double dy = current_wp.y - uuv_y_;
            double dz = current_wp.z - uuv_z_;
            double distance = sqrt(dx*dx + dy*dy);
            double distance_3d = sqrt(dx*dx + dy*dy + dz*dz);
            
            // 【关键修改】使用动态调整的切换距离
            // 如果检测到障碍物，waypoint_reach_distance_已经自动扩大
            // 不再根据深度调整，避免在障碍物场景下切换太慢
            double reach_threshold = waypoint_reach_distance_;
            
            // 【额外优化】如果障碍物很近（<12m），进一步扩大切换距离
            if (front_obstacle_distance_ < 12.0) {
                reach_threshold = std::max(reach_threshold, 12.0);  // 至少12米
                ROS_WARN_THROTTLE(1.0, "紧急避障模式：切换距离扩大到%.1fm（障碍物%.1fm）", 
                                 reach_threshold, front_obstacle_distance_);
            }
            
            // 到达判断：水平距离 < 阈值
            if (distance < reach_threshold) {
                // 切换到下一个路径点
                current_waypoint_idx_++;
                
                if (current_waypoint_idx_ < waypoints_.size()) {
                    const Waypoint& next_wp = waypoints_[current_waypoint_idx_];
                    
                    // 显示切换信息，包括障碍物距离和切换阈值
                    if (front_obstacle_distance_ < 15.0) {
                        ROS_INFO("到达路径点%d/%zu [%s], 距离=%.2fm, 障碍物=%.1fm, 阈值=%.1fm, 切换到 [%s]", 
                                 current_waypoint_idx_, waypoints_.size(), 
                                 current_wp.description.c_str(), distance,
                                 front_obstacle_distance_, reach_threshold,
                                 next_wp.description.c_str());
                    } else {
                        ROS_INFO("到达路径点%d/%zu [%s], 距离=%.2fm, 切换到下一个 [%s]", 
                                 current_waypoint_idx_, waypoints_.size(), 
                                 current_wp.description.c_str(), distance,
                                 next_wp.description.c_str());
                    }
                }
            }
        }
    }
};

int main(int argc, char** argv) {
    // 【关键修改】设置本地语言环境，读取系统环境变量(LANG=zh_CN.UTF-8)
    setlocale(LC_ALL, "");
    ros::init(argc, argv, "trajectory_generator");
    TrajectoryGenerator tg;
    ros::spin();
    return 0;
}
