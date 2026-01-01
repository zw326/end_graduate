#include <ros/ros.h>
#include <uuv_msgs/UuvState.h>
#include <uuv_msgs/UuvCmd.h>
#include <uuv_msgs/ReferenceState.h>
#include <locale.h> // 或者 <clocale>
#include <cmath>

class TrackingController {
private:
    ros::NodeHandle nh_;
    ros::Subscriber state_sub_;
    ros::Subscriber ref_sub_;
    ros::Publisher cmd_pub_;
    ros::Timer control_timer_;
    
    // PID 参数
    double kp_depth_, kd_depth_, ki_depth_;
    double kp_heading_, kd_heading_;
    double kp_speed_;
    double kp_pitch_, kd_pitch_;  // 俯仰角控制
    double max_pitch_angle_;      // 最大俯仰角限制
    double lookahead_distance_;
    
    // 积分项
    double depth_integral_;
    
    // 状态
    uuv_msgs::UuvState current_state_;
    uuv_msgs::ReferenceState ref_state_;
    bool state_received_;
    bool ref_received_;
    
    // 前一次误差（用于微分）
    double prev_depth_error_;
    double prev_heading_error_;
    ros::Time last_time_;
    
public:
    TrackingController() : nh_("~"), state_received_(false), ref_received_(false),
                           prev_depth_error_(0.0), prev_heading_error_(0.0), depth_integral_(0.0) {
        // 读取 PID 参数
        nh_.param("kp_depth", kp_depth_, 2.5);      // 增加深度增益（1.5→2.5）
        nh_.param("kd_depth", kd_depth_, 3.0);      // 增加阻尼（2.0→3.0）
        nh_.param("ki_depth", ki_depth_, 0.2);      // 增加积分项（0.1→0.2）
        nh_.param("kp_heading", kp_heading_, 5.0);
        nh_.param("kd_heading", kd_heading_, 2.0);
        nh_.param("kp_speed", kp_speed_, 80.0);
        nh_.param("kp_pitch", kp_pitch_, 3.0);      // 增加俯仰角控制增益（2.0→3.0）
        nh_.param("kd_pitch", kd_pitch_, 1.5);      // 增加俯仰角阻尼（1.0→1.5）
        nh_.param("max_pitch_angle", max_pitch_angle_, 25.0);  // 增加最大俯仰角（15°→25°）
        nh_.param("lookahead_distance", lookahead_distance_, 3.0);
        
        state_sub_ = nh_.subscribe("/state", 10, &TrackingController::stateCallback, this);
        ref_sub_ = nh_.subscribe("/reference_state", 10, &TrackingController::refCallback, this);
        cmd_pub_ = nh_.advertise<uuv_msgs::UuvCmd>("/cmd", 10);
        control_timer_ = nh_.createTimer(ros::Duration(0.05), &TrackingController::controlTimerCallback, this);
        
        last_time_ = ros::Time::now();
        
        ROS_INFO("轨迹跟踪控制器启动（改进版）");
        ROS_INFO("深度PID: kp=%.2f, kd=%.2f, ki=%.2f | 俯仰限制: %.1f°", 
                 kp_depth_, kd_depth_, ki_depth_, max_pitch_angle_);
        ROS_INFO("航向PID: kp=%.2f, kd=%.2f | 速度: kp=%.2f", 
                 kp_heading_, kd_heading_, kp_speed_);
    }
    
    void stateCallback(const uuv_msgs::UuvState::ConstPtr& msg) {
        current_state_ = *msg;
        state_received_ = true;
    }
    
    void refCallback(const uuv_msgs::ReferenceState::ConstPtr& msg) {
        ref_state_ = *msg;
        ref_received_ = true;
    }
    
    void controlTimerCallback(const ros::TimerEvent&) {
        if (state_received_ && ref_received_) {
            computeControl();
        }
    }
    
    double angleWrap(double angle) {
        while (angle > M_PI) angle -= 2 * M_PI;
        while (angle < -M_PI) angle += 2 * M_PI;
        return angle;
    }
    
    void computeControl() {
        ros::Time current_time = ros::Time::now();
        double dt = (current_time - last_time_).toSec();
        if (dt <= 0 || dt > 1.0) dt = 0.05;
        
        uuv_msgs::UuvCmd cmd;
        cmd.header.stamp = current_time;
        
        // 计算位置误差
        double dx = ref_state_.x - current_state_.x;
        double dy = ref_state_.y - current_state_.y;
        double distance_error = sqrt(dx*dx + dy*dy);
        
        // 路径跟踪：检测路径点变化（仅用于日志输出）
        static double last_ref_x = 0.0, last_ref_y = 0.0, last_ref_z = 0.0;
        
        // 检测路径点是否变化
        double ref_change = sqrt(pow(ref_state_.x - last_ref_x, 2) + 
                                pow(ref_state_.y - last_ref_y, 2) + 
                                pow(ref_state_.z - last_ref_z, 2));
        if (ref_change > 1.0) {
            // 新路径点
            ROS_INFO("切换到新路径点: (%.1f, %.1f, %.1f)", 
                     ref_state_.x, ref_state_.y, ref_state_.z);
            last_ref_x = ref_state_.x;
            last_ref_y = ref_state_.y;
            last_ref_z = ref_state_.z;
        }
        
        // 1. LOS 导引 - 计算期望航向
        double desired_heading = atan2(dy, dx);  // 直接指向参考点
        
        // 2. 航向控制 -> 方向舵
        double heading_error = angleWrap(desired_heading - current_state_.psi);
        double heading_error_dot = (heading_error - prev_heading_error_) / dt;
        cmd.rudder = kp_heading_ * heading_error + kd_heading_ * heading_error_dot;
        cmd.rudder = std::max(-30.0f, std::min(30.0f, cmd.rudder));
        
        // 3. 改进的深度控制 -> 升降舵（直接控制垂直速度w + 俯仰角约束）
        double depth_error = ref_state_.z - current_state_.z;
        double depth_error_dot = (depth_error - prev_depth_error_) / dt;
        
        // 积分项（带抗饱和）
        depth_integral_ += depth_error * dt;
        depth_integral_ = std::max(-10.0, std::min(10.0, depth_integral_));  // 限制积分
        
        // 垂直速度（w）- NED坐标系中，w>0表示下潜
        double w = current_state_.w;
        
        // 期望垂直速度（基于深度误差）
        // depth_error>0（需要下潜）→ desired_w>0（向下）
        double desired_w = kp_depth_ * depth_error;
        desired_w = std::max(-0.8, std::min(0.8, desired_w));  // 限制垂直速度±0.8m/s
        
        // 垂直速度误差
        double w_error = desired_w - w;
        
        // 俯仰角速度（q）- 用于阻尼
        double pitch_rate = current_state_.q;
        
        // 当前俯仰角（弧度）
        double current_pitch = current_state_.theta;
        double max_pitch_rad = max_pitch_angle_ * M_PI / 180.0;  // 转换为弧度
        
        // 升降舵控制：直接控制垂直速度
        // 符号分析：Mds<0，所以elevator>0 → M<0（低头）→ w增加（下潜）
        // w_error>0（需要加速下潜）→ elevator>0（低头）
        double elevator_raw = kp_pitch_ * w_error 
                            - kd_pitch_ * pitch_rate      // 俯仰角速度阻尼（减小振荡）
                            + kd_depth_ * depth_error_dot // 深度变化率前馈
                            + ki_depth_ * depth_integral_; // 深度积分（消除稳态误差）
        
        // ========== 俯仰角约束 ==========
        // 软约束：当俯仰角接近限制时，逐渐减小升降舵输出
        double pitch_limit_factor = 1.0;
        double pitch_margin = 5.0 * M_PI / 180.0;  // 5度的软约束区间
        
        if (current_pitch < -(max_pitch_rad - pitch_margin)) {
            // 低头接近限制（pitch < -max_pitch + 5°）
            double excess = -(max_pitch_rad - pitch_margin) - current_pitch;
            pitch_limit_factor = std::max(0.0, 1.0 - excess / pitch_margin);
            // 如果elevator>0（继续低头），则减小
            if (elevator_raw > 0) {
                elevator_raw *= pitch_limit_factor;
            }
        } else if (current_pitch > (max_pitch_rad - pitch_margin)) {
            // 抬头接近限制（pitch > max_pitch - 5°）
            double excess = current_pitch - (max_pitch_rad - pitch_margin);
            pitch_limit_factor = std::max(0.0, 1.0 - excess / pitch_margin);
            // 如果elevator<0（继续抬头），则减小
            if (elevator_raw < 0) {
                elevator_raw *= pitch_limit_factor;
            }
        }
        
        // 硬约束已删除 - 软约束已经足够保护俯仰角
        // 软约束会平滑地限制俯仰角，避免控制量突变导致震荡
        
        cmd.elevator = elevator_raw;
        cmd.elevator = std::max(-30.0f, std::min(30.0f, cmd.elevator));
        
        // 4. 速度控制 -> 推进器（带前馈）
        double speed_error = ref_state_.u - current_state_.u;
        double base_thrust = 100.0;  // 维持 1.5m/s 的基础推力
        cmd.thruster = base_thrust + kp_speed_ * speed_error;
        cmd.thruster = std::max(10.0f, std::min(200.0f, cmd.thruster));
        
        cmd_pub_.publish(cmd);
        
        // 更新历史
        prev_depth_error_ = depth_error;
        prev_heading_error_ = heading_error;
        last_time_ = current_time;
        
        // 调试输出
        static int count = 0;
        if (++count % 20 == 0) {
            ROS_INFO("深度: %.2f/%.2f(%.2f) | 速度: u=%.2f/%.2f w=%.2f/%.2f | 俯仰: %.1f°/±%.1f° | 控制: T=%.0f E=%.1f",
                     current_state_.z, ref_state_.z, depth_error,
                     current_state_.u, ref_state_.u,
                     w, desired_w,
                     current_state_.theta * 180 / M_PI, max_pitch_angle_,
                     cmd.thruster, cmd.elevator);
        }
    }
};

int main(int argc, char** argv) {
    // 【关键修改】设置本地语言环境，读取系统环境变量(LANG=zh_CN.UTF-8)
    setlocale(LC_ALL, "");
    ros::init(argc, argv, "tracking_controller");
    TrackingController tc;
    ros::spin();
    return 0;
}
