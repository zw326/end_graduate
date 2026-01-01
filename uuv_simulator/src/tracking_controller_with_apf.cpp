#include <ros/ros.h>
#include <uuv_msgs/UuvState.h>
#include <uuv_msgs/UuvCmd.h>
#include <uuv_msgs/ReferenceState.h>
#include <geometry_msgs/Twist.h>
#include <locale.h>
#include <cmath>

class TrackingControllerWithAPF {
private:
    ros::NodeHandle nh_;
    ros::Subscriber state_sub_;
    ros::Subscriber ref_sub_;
    ros::Subscriber apf_cmd_sub_;  // 新增：APF避障指令
    ros::Publisher cmd_pub_;
    ros::Timer control_timer_;
    
    // PID 参数
    double kp_depth_, kd_depth_, ki_depth_;
    double kp_heading_, kd_heading_;
    double kp_speed_;
    double kp_pitch_, kd_pitch_;
    double max_pitch_angle_;
    double lookahead_distance_;
    
    // 积分项
    double depth_integral_;
    
    // 状态
    uuv_msgs::UuvState current_state_;
    uuv_msgs::ReferenceState ref_state_;
    geometry_msgs::Twist apf_cmd_;  // APF避障指令
    bool state_received_;
    bool ref_received_;
    bool apf_cmd_received_;
    ros::Time last_apf_time_;
    
    // 前一次误差
    double prev_depth_error_;
    double prev_heading_error_;
    ros::Time last_time_;
    
    // APF使能参数
    bool enable_apf_;
    double apf_timeout_;  // APF指令超时时间
    
public:
    TrackingControllerWithAPF() : nh_("~"), state_received_(false), ref_received_(false),
                                  apf_cmd_received_(false),
                                  prev_depth_error_(0.0), prev_heading_error_(0.0), 
                                  depth_integral_(0.0) {
        // 读取参数
        nh_.param("kp_depth", kp_depth_, 2.5);
        nh_.param("kd_depth", kd_depth_, 3.0);
        nh_.param("ki_depth", ki_depth_, 0.2);
        nh_.param("kp_heading", kp_heading_, 5.0);
        nh_.param("kd_heading", kd_heading_, 2.0);
        nh_.param("kp_speed", kp_speed_, 80.0);
        nh_.param("kp_pitch", kp_pitch_, 3.0);
        nh_.param("kd_pitch", kd_pitch_, 1.5);
        nh_.param("max_pitch_angle", max_pitch_angle_, 25.0);
        nh_.param("lookahead_distance", lookahead_distance_, 3.0);
        
        // APF参数
        nh_.param("enable_apf", enable_apf_, true);
        nh_.param("apf_timeout", apf_timeout_, 0.5);
        
        state_sub_ = nh_.subscribe("/state", 10, &TrackingControllerWithAPF::stateCallback, this);
        ref_sub_ = nh_.subscribe("/reference_state", 10, &TrackingControllerWithAPF::refCallback, this);
        apf_cmd_sub_ = nh_.subscribe("/cmd_vel_apf", 10, &TrackingControllerWithAPF::apfCmdCallback, this);
        cmd_pub_ = nh_.advertise<uuv_msgs::UuvCmd>("/cmd", 10);
        control_timer_ = nh_.createTimer(ros::Duration(0.05), &TrackingControllerWithAPF::controlTimerCallback, this);
        
        last_time_ = ros::Time::now();
        last_apf_time_ = ros::Time::now();
        
        ROS_INFO("Tracking Controller with APF started");
        ROS_INFO("APF avoidance: %s", enable_apf_ ? "ENABLED" : "DISABLED");
    }
    
    void stateCallback(const uuv_msgs::UuvState::ConstPtr& msg) {
        current_state_ = *msg;
        state_received_ = true;
    }
    
    void refCallback(const uuv_msgs::ReferenceState::ConstPtr& msg) {
        ref_state_ = *msg;
        ref_received_ = true;
    }
    
    void apfCmdCallback(const geometry_msgs::Twist::ConstPtr& msg) {
        apf_cmd_ = *msg;
        apf_cmd_received_ = true;
        last_apf_time_ = ros::Time::now();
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
    
    bool shouldUseAPF() {
        if (!enable_apf_ || !apf_cmd_received_) return false;
        
        // 检查APF指令是否超时
        double time_since_apf = (ros::Time::now() - last_apf_time_).toSec();
        if (time_since_apf > apf_timeout_) {
            return false;
        }
        
        // 始终使用APF（保持避障能力），但会在后面增强速度
        return true;
    }
    
    void computeControl() {
        ros::Time current_time = ros::Time::now();
        double dt = (current_time - last_time_).toSec();
        if (dt <= 0 || dt > 1.0) dt = 0.05;
        
        uuv_msgs::UuvCmd cmd;
        cmd.header.stamp = current_time;
        
        // 检测是否在过渡段（深度变化>2米）
        double depth_change = std::abs(ref_state_.z - current_state_.z);
        bool in_transition = (depth_change > 2.0);
        
        // 决定使用APF还是PID
        bool use_apf = shouldUseAPF();
        
        // 【修改】不再在过渡段禁用APF，而是让APF智能处理海底
        // APF现在能识别下潜模式，不会把海底当成障碍物
        if (use_apf) {
            // 使用APF避障指令（包括过渡段）
            computeAPFControl(cmd, dt, in_transition);
            ROS_INFO_THROTTLE(1.0, "Using APF avoidance%s", in_transition ? " (transition)" : "");
        } else {
            // 使用正常PID跟踪
            computePIDControl(cmd, dt);
        }
        
        cmd_pub_.publish(cmd);
        last_time_ = current_time;
    }
    
    void computeAPFControl(uuv_msgs::UuvCmd& cmd, double dt, bool in_transition) {
        // 将APF的Twist指令转换为UuvCmd
        
        // 检测是否在过渡段（深度变化>2米）
        double depth_change = std::abs(ref_state_.z - current_state_.z);
        
        // 1. 前进推力（从线速度）
        double desired_surge = apf_cmd_.linear.x;
        
        // APF可能给出负速度（需要后退或转向），但UUV应该始终前进
        // 使用绝对值确保前进，转向由方向舵控制
        if (desired_surge < 0) {
            ROS_INFO_THROTTLE(2.0, "APF negative speed %.2f, using forward motion", desired_surge);
            desired_surge = 0.5;  // 负速度时保持慢速前进
        }
        
        // 【修改】过渡段速度保障：确保有足够速度让升降舵生效
        // 下潜时必须保持至少1.0m/s，否则舵效不足，浮力会占上风
        if (in_transition) {
            double depth_error = ref_state_.z - current_state_.z;
            if (depth_error > 1.0 && desired_surge < 1.0) {
                ROS_INFO_THROTTLE(2.0, "Transition diving: APF speed %.2f too low, boosting to 1.0 m/s (depth error: %.1fm)", 
                                 desired_surge, depth_error);
                desired_surge = 1.0;  // 下潜时强制最低1.0m/s
            }
        } else {
            // 正常段：最低速度0.8m/s
            if (desired_surge < 0.8) {
                ROS_INFO_THROTTLE(2.0, "APF speed %.2f too low, boosting to 0.8 m/s", desired_surge);
                desired_surge = 0.8;
            }
        }
        
        // 【关键修改】计算速度误差
        // 过渡段：使用APF的速度指令（已经考虑了避障和下潜需求）
        // 正常段：使用参考速度
        double target_speed;
        if (in_transition) {
            // 过渡段：APF已经强制了最低速度，直接使用
            target_speed = desired_surge;
            ROS_INFO_THROTTLE(2.0, "Transition: using APF speed %.2f m/s", target_speed);
        } else {
            // 正常段：使用参考速度
            target_speed = ref_state_.u;
        }
        
        double speed_error = target_speed - current_state_.u;
        
        // 【关键修改】过渡段需要更大的推力
        // 原因：
        // 1. 下潜需要克服浮力
        // 2. 转向会消耗推力
        // 3. 升降舵需要速度才能工作
        // 所以过渡段必须给足推力，确保速度达到1.0 m/s
        double base_thrust;
        double kp_speed_effective;
        
        if (in_transition) {
            // 过渡段：激进策略
            // 如果速度太慢（<0.5m/s），直接拉满推力
            if (current_state_.u < 0.5) {
                cmd.thruster = 200.0;  // 直接拉满
                ROS_INFO_THROTTLE(2.0, "Transition: speed too low (%.2f), max thrust!", current_state_.u);
            } else {
                // 速度正常，使用增强推力
                base_thrust = 160.0;  // 进一步提高基础推力
                kp_speed_effective = kp_speed_ * 2.0;  // 增益翻倍
                cmd.thruster = base_thrust + kp_speed_effective * speed_error;
                cmd.thruster = std::max(10.0f, std::min(200.0f, cmd.thruster));
                ROS_INFO_THROTTLE(2.0, "Transition: boosted thrust (base=%.0f, kp=%.1f, T=%.0f)", 
                                 base_thrust, kp_speed_effective, cmd.thruster);
            }
        } else {
            // 正常段：标准推力
            base_thrust = 100.0;
            kp_speed_effective = kp_speed_;
            cmd.thruster = base_thrust + kp_speed_effective * speed_error;
            cmd.thruster = std::max(10.0f, std::min(200.0f, cmd.thruster));
        }
        
        // 2. 方向舵（从角速度）
        double desired_yaw_rate = apf_cmd_.angular.z;
        
        // 【关键修改】限制转向速度，避免消耗过多推力
        // 无论过渡段还是正常段，都需要限制转向
        // 原因：转向会消耗推力，导致前进速度不足
        
        // 检查速度是否过低
        bool speed_too_low = (current_state_.u < 0.5);  // 速度<0.5m/s认为过低
        
        if (in_transition) {
            // 过渡段：激进策略
            // 如果速度太慢（<0.5m/s），完全禁止转向
            if (current_state_.u < 0.5) {
                cmd.rudder = 0.0;  // 完全禁止转向
                ROS_INFO_THROTTLE(2.0, "Transition: speed too low (%.2f), rudder disabled!", current_state_.u);
            } else {
                // 速度正常，严格限制转向
                desired_yaw_rate = std::max(-0.1, std::min(0.1, desired_yaw_rate));  // 限制±0.1 rad/s
                
                double yaw_scale = 2.0;
                cmd.rudder = kp_heading_ * desired_yaw_rate * yaw_scale;
                cmd.rudder = std::max(-5.0f, std::min(5.0f, cmd.rudder));  // 限制±5度
                ROS_INFO_THROTTLE(2.0, "Transition: Limited rudder to ±5° (yaw_rate=%.2f→%.2f)", 
                                 apf_cmd_.angular.z, desired_yaw_rate);
            }
        } else if (speed_too_low) {
            // 正常段但速度过低：限制转向，优先恢复速度
            desired_yaw_rate = std::max(-0.2, std::min(0.2, desired_yaw_rate));  // 限制±0.2 rad/s
            
            double yaw_scale = 3.0;
            cmd.rudder = kp_heading_ * desired_yaw_rate * yaw_scale;
            cmd.rudder = std::max(-10.0f, std::min(10.0f, cmd.rudder));  // 限制±10度
            ROS_INFO_THROTTLE(2.0, "Speed too low (%.2f m/s): Limited rudder to ±10° (yaw_rate=%.2f→%.2f)", 
                             current_state_.u, apf_cmd_.angular.z, desired_yaw_rate);
        } else {
            // 正常段且速度正常：适度限制转向
            desired_yaw_rate = std::max(-0.3, std::min(0.3, desired_yaw_rate));  // 限制±0.3 rad/s
            
            double yaw_scale = 4.0;
            cmd.rudder = kp_heading_ * desired_yaw_rate * yaw_scale;
            cmd.rudder = std::max(-20.0f, std::min(20.0f, cmd.rudder));  // 限制±20度
        }
        
        // 3. 升降舵（深度控制）
        // 【关键】深度控制100%由PID负责，完全忽略APF的垂直指令
        // APF只负责水平避障，不干涉深度
        
        double depth_error = ref_state_.z - current_state_.z;
        depth_integral_ += depth_error * dt;
        depth_integral_ = std::max(-10.0, std::min(10.0, depth_integral_));
        
        double depth_derivative = (depth_error - prev_depth_error_) / dt;
        prev_depth_error_ = depth_error;
        
        // 期望垂直速度 - 纯PID控制
        double desired_w = kp_depth_ * depth_error;
        desired_w = std::max(-0.8, std::min(0.8, desired_w));
        
        // 垂直速度误差
        double w_error = desired_w - current_state_.w;
        
        // 升降舵控制
        cmd.elevator = kp_pitch_ * w_error 
                      - kd_pitch_ * current_state_.q
                      + kd_depth_ * depth_derivative
                      + ki_depth_ * depth_integral_;
        
        // 【关键修复】俯仰角限制：如果俯仰角超过限制，减小升降舵角度
        double current_pitch_deg = current_state_.theta * 180.0 / M_PI;
        double max_pitch_limit = 20.0;  // 最大俯仰角限制（度）
        
        if (std::abs(current_pitch_deg) > max_pitch_limit) {
            // 俯仰角超限，需要反向修正
            // 如果俯仰角过大（下潜太陡），减小下潜升降舵角度
            double pitch_excess = std::abs(current_pitch_deg) - max_pitch_limit;
            double correction_factor = std::max(0.0, 1.0 - pitch_excess / 10.0);  // 超过10度完全禁止
            
            if (current_pitch_deg < -max_pitch_limit && cmd.elevator > 0) {
                // 俯仰角过负（下潜太陡），且升降舵还在增加下潜力
                double original_elevator = cmd.elevator;
                cmd.elevator *= correction_factor;
                ROS_WARN_THROTTLE(1.0, "Pitch angle %.1f° exceeds limit ±%.1f°! Reducing elevator from %.1f to %.1f",
                                 current_pitch_deg, max_pitch_limit, 
                                 original_elevator, cmd.elevator);
            } else if (current_pitch_deg > max_pitch_limit && cmd.elevator < 0) {
                // 俯仰角过正（上浮太陡），且升降舵还在增加上浮力
                double original_elevator = cmd.elevator;
                cmd.elevator *= correction_factor;
                ROS_WARN_THROTTLE(1.0, "Pitch angle %.1f° exceeds limit ±%.1f°! Reducing elevator from %.1f to %.1f",
                                 current_pitch_deg, max_pitch_limit,
                                 original_elevator, cmd.elevator);
            }
        }
        
        cmd.elevator = std::max(-30.0f, std::min(30.0f, cmd.elevator));
        
        // 打印调试信息（每秒一次）
        double w = current_state_.w;
        double max_pitch_angle = 20.0;  // 最大俯仰角限制
        ROS_INFO_THROTTLE(1.0, "深度: %.2f/%.2f(%.2f) | 速度: u=%.2f/%.2f w=%.2f/%.2f | 俯仰: %.1f°/±%.1f° | 控制: T=%.0f E=%.1f",
                         current_state_.z, ref_state_.z, depth_error,
                         current_state_.u, ref_state_.u,
                         w, desired_w,
                         current_state_.theta * 180 / M_PI, max_pitch_angle,
                         cmd.thruster, cmd.elevator);
    }
    
    void computePIDControl(uuv_msgs::UuvCmd& cmd, double dt) {
        // 原始PID控制逻辑（与tracking_controller.cpp一致）
        
        // 1. 位置误差
        double dx = ref_state_.x - current_state_.x;
        double dy = ref_state_.y - current_state_.y;
        double distance_error = sqrt(dx*dx + dy*dy);
        
        // 2. 航向控制 -> 方向舵
        double desired_heading = atan2(dy, dx);
        double heading_error = angleWrap(desired_heading - current_state_.psi);
        double heading_derivative = (heading_error - prev_heading_error_) / dt;
        prev_heading_error_ = heading_error;
        
        cmd.rudder = kp_heading_ * heading_error + kd_heading_ * heading_derivative;
        cmd.rudder = std::max(-30.0f, std::min(30.0f, cmd.rudder));
        
        // 3. 速度控制 -> 推进器
        double speed_error = ref_state_.u - current_state_.u;
        double base_thrust = 100.0;
        cmd.thruster = base_thrust + kp_speed_ * speed_error;
        cmd.thruster = std::max(10.0f, std::min(200.0f, cmd.thruster));
        
        // 4. 深度控制 -> 升降舵
        double depth_error = ref_state_.z - current_state_.z;
        depth_integral_ += depth_error * dt;
        depth_integral_ = std::max(-10.0, std::min(10.0, depth_integral_));
        
        double depth_derivative = (depth_error - prev_depth_error_) / dt;
        prev_depth_error_ = depth_error;
        
        // 期望垂直速度
        double desired_w = kp_depth_ * depth_error;
        desired_w = std::max(-0.8, std::min(0.8, desired_w));
        
        // 垂直速度误差
        double w_error = desired_w - current_state_.w;
        
        // 升降舵控制
        cmd.elevator = kp_pitch_ * w_error 
                      - kd_pitch_ * current_state_.q
                      + kd_depth_ * depth_derivative
                      + ki_depth_ * depth_integral_;
        
        // 【关键修复】俯仰角限制：如果俯仰角超过限制，减小升降舵角度
        double current_pitch_deg = current_state_.theta * 180.0 / M_PI;
        double max_pitch_limit = 20.0;  // 最大俯仰角限制（度）
        
        if (std::abs(current_pitch_deg) > max_pitch_limit) {
            // 俯仰角超限，需要反向修正
            double pitch_excess = std::abs(current_pitch_deg) - max_pitch_limit;
            double correction_factor = std::max(0.0, 1.0 - pitch_excess / 10.0);  // 超过10度完全禁止
            
            if (current_pitch_deg < -max_pitch_limit && cmd.elevator > 0) {
                // 俯仰角过负（下潜太陡），且升降舵还在增加下潜力
                double original_elevator = cmd.elevator;
                cmd.elevator *= correction_factor;
                ROS_WARN_THROTTLE(1.0, "PID: Pitch angle %.1f° exceeds limit ±%.1f°! Reducing elevator from %.1f to %.1f",
                                 current_pitch_deg, max_pitch_limit, 
                                 original_elevator, cmd.elevator);
            } else if (current_pitch_deg > max_pitch_limit && cmd.elevator < 0) {
                // 俯仰角过正（上浮太陡），且升降舵还在增加上浮力
                double original_elevator = cmd.elevator;
                cmd.elevator *= correction_factor;
                ROS_WARN_THROTTLE(1.0, "PID: Pitch angle %.1f° exceeds limit ±%.1f°! Reducing elevator from %.1f to %.1f",
                                 current_pitch_deg, max_pitch_limit,
                                 original_elevator, cmd.elevator);
            }
        }
        
        cmd.elevator = std::max(-30.0f, std::min(30.0f, cmd.elevator));
    }
};

int main(int argc, char** argv) {
    // 【关键修改】设置本地语言环境，读取系统环境变量(LANG=zh_CN.UTF-8)
    setlocale(LC_ALL, "");
    ros::init(argc, argv, "tracking_controller_with_apf");
    TrackingControllerWithAPF controller;
    ros::spin();
    return 0;
}
