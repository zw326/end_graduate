#include <uuv_msgs/UuvCmd.h> // 控制输入
#include <uuv_msgs/GMCurrent.h>
#include <uuv_msgs/UuvState.h>
#include <uuv_msgs/BasicParams.h>
#include <uuv_msgs/LinearSpeed.h>
#include <ros/ros.h>

#include <Eigen/Eigen> // eigen核心
#include <Eigen/Dense> // 稠密矩阵的代数运算，包括逆和特征值
#include <deque> // 双端队列
#include <cmath>
#include <nav_msgs/Odometry.h> // 里程计
#include <nav_msgs/Path.h> //  路径
#include <iostream>
#include <iterator>
#include <random>
#include <model.h>

Uuv uuv;
float delay_ = 0.0;

ros::Publisher odom_pub, traj_pub, state_pub;
ros::Subscriber cmd_sub, params_sub;
ros::Timer sim_timer;
// ros::Publisher odom_pid_pub_;
// ros::Subscriber pid_cmd_sub_;
nav_msgs::Path msg;

// 控制输入序列
struct DelayedMsg_Cmd {
    ros::Time t;
    float thruster, elevator, rudder;
    DelayedMsg_Cmd() {}
    DelayedMsg_Cmd(const ros::Time& _t, float _thr, float _ele, float _rud) : 
        t(_t), thruster(_thr), elevator(_ele), rudder(_rud) {}
};

struct DelayedMsg_Params{
    ros::Time t;
    // 控制输入界限
    float main_force_limitation, aux_force_limitation, rudder_limitation;

    // 刚体动力学
    float rho, g, W, B_Surface, B_Underwater, L, m;

    float Ix, Iy, Iz, xG, yG, zG, xB, yB, zB;

    // 流体动力学
    float Xu_, Xwq, Xvr ,Xqq, Xrr, Xpr, Xuu, Xww,  Xvv;

    float Yv_, Ypq, Yv, Yr, Ywp, Yr_, Yvw, Yqr, Yp1p1, Yr1r1, Yv1r1, Yv1v1;

    float Zw_, Zw, Zq, Zvp, Zq_, Zpr, Zrr, Zq1q1, Zw1q1, Z1w1, Zww, Z1q1ds;

    float Kp_, Kqr, Kwr, Kpq, Kv_, Kp, Kr, Kvq, Kwp, Kp1p1;    

    float Mq_, Muw, Mpr, Muq, Mrr, Mw_, Mvp, Mq1q1, M1w1q, Mu1w1, Mw1w1, Mww, M1q1ds;

    float Nr_, Nv, Nr, Nwp, Nv_, Np, Npq, Nqr, Nvw, Np1p1, Nr1r1, N1v1r, Nv1v1;

    float Xdsds, Xdrdr, Ydr, Zds, Mds, Ndr;

    //float Bmax = 5.6732e4;//Bmax = B
    float AuxDistance, MainDistance;

    // 舵系数
    float X_delta1_delta1, X_delta2_delta2, X_delta3_delta3, X_delta4_delta4;

    float Y_delta1, Y_delta2, Y_delta3, Y_delta4;
    float Z_delta1, Z_delta2, Z_delta3, Z_delta4;
    float K_delta1, K_delta2, K_delta3, K_delta4;
    float M_delta1, M_delta2, M_delta3, M_delta4;
    float N_delta1, N_delta2, N_delta3, N_delta4;

    DelayedMsg_Params() {}
    DelayedMsg_Params(const ros::Time& _t){ t = _t;}

};

std::deque<DelayedMsg_Cmd> delayedMsgs_Cmd;
std::deque<DelayedMsg_Params> delayedMsgs_Params;

// std::deque<DelayedMsg> delayedMsgs_pid;

//   void cmd_callback(const geometry_msgs::Twist::ConstPtr& msg)
//   {
//       delayedMsgs_.emplace_back(ros::Time::now(), msg->angular.x, msg->angular.y, 
//                                  msg->angular.z, msg->linear.x, msg->linear.y, msg->linear.z);
//   }

// 控制输入回调
void cmd_callback(const uuv_msgs::UuvCmd::ConstPtr& msg){
    delayedMsgs_Cmd.emplace_back(ros::Time::now(), msg->thruster, msg->elevator, msg->rudder);
}

void params_callback(const uuv_msgs::BasicParams::ConstPtr &msg){
    DelayedMsg_Params dmsg(ros::Time::now());
    dmsg.main_force_limitation = msg->main_force_limitation; dmsg.aux_force_limitation = msg->aux_force_limitation; dmsg.rudder_limitation = msg->rudder_limitation;

    dmsg.rho = msg->rho; dmsg.g = msg->g; dmsg.W = msg->W; dmsg.L = msg->L; dmsg.m = msg->m; dmsg.B_Surface = msg->B_Surface; dmsg.B_Underwater = msg->B_Underwater;

    dmsg.Ix = msg->Ix; dmsg.Iy = msg->Iy; dmsg.Iz = msg->Iz; dmsg.xG = msg->xG; dmsg.yG = msg->yG; dmsg.zG = msg->zG; dmsg.xB = msg->xB; dmsg.yB = msg->yB; dmsg.zB = msg->zB;

    dmsg.Xu_ = msg->Xu_; dmsg.Xwq = msg->Xwq; dmsg.Xvr = msg->Xvr; dmsg.Xqq = msg->Xqq; dmsg.Xrr = msg->Xrr; dmsg.Xpr = msg->Xpr; dmsg.Xuu = msg->Xuu; dmsg.Xww = msg->Xww; dmsg.Xvv = msg->Xvv;
    dmsg.Yv_ = msg->Yv_; dmsg.Ypq = msg->Ypq; dmsg.Yv = msg->Yv; dmsg.Yr = msg->Yr; dmsg.Ywp = msg->Ywp; dmsg.Yr_ = msg->Yr_; dmsg.Yvw = msg->Yvw; dmsg.Yqr = msg->Yqr; dmsg.Yp1p1 = msg->Yp1p1; dmsg.Yr1r1 = msg->Yr1r1; dmsg.Yv1r1 = msg->Yv1r1; dmsg.Yv1v1 = msg->Yv1v1;
    dmsg.Zw_ = msg->Zw_; dmsg.Zw = msg->Zw; dmsg.Zq = msg->Zq; dmsg.Zvp = msg->Zvp; dmsg.Zq_ = msg->Zq_; dmsg.Zpr = msg->Zpr; dmsg.Zrr = msg->Zrr; dmsg.Zq1q1 = msg->Zq1q1; dmsg.Zw1q1 = msg->Zw1q1; dmsg.Z1w1 = msg->Z1w1; dmsg.Zww = msg->Zww; dmsg.Z1q1ds = msg->Z1q1ds;

    dmsg.Kp_ = msg->Kp_; dmsg.Kqr = msg->Kqr; dmsg.Kwr = msg->Kwr; dmsg.Kpq = msg->Kpq; dmsg.Kv_ = msg->Kv_; dmsg.Kp = msg->Kp; dmsg.Kr = msg->Kr; dmsg.Kvq = msg->Kvq; dmsg.Kwp = msg->Kwp; dmsg.Kp1p1 = msg->Kp1p1;
    dmsg.Mq_ = msg->Mq_; dmsg.Muw = msg->Muw; dmsg.Mpr = msg->Mpr; dmsg.Muq = msg->Muq; dmsg.Mrr = msg->Mrr; dmsg.Mw_ = msg->Mw_; dmsg.Mvp = msg->Mvp; dmsg.Mq1q1 = msg->Mq1q1; dmsg.M1w1q = msg->M1w1q; dmsg.Mu1w1 = msg->Mu1w1; dmsg.Mw1w1 = msg->Mw1w1; dmsg.Mww = msg->Mww; dmsg.M1q1ds = msg->M1q1ds;
    dmsg.Nr_ = msg->Nr_; dmsg.Nv = msg->Nv; dmsg.Nr = msg->Nr; dmsg.Nwp = msg->Nwp; dmsg.Nv_ = msg->Nv_; dmsg.Np = msg->Np; dmsg.Npq = msg->Npq; dmsg.Nqr = msg->Nqr; dmsg.Nvw = msg->Nvw; dmsg.Np1p1 = msg->Np1p1; dmsg.Nr1r1 = msg->Nr1r1; dmsg.N1v1r = msg->N1v1r; dmsg.Nv1v1 = msg->Nv1v1;

    dmsg.Xdsds = msg->Xdsds; dmsg.Xdrdr = msg->Xdrdr; dmsg.Ydr = msg->Ydr; dmsg.Zds = msg->Zds; dmsg.Mds = msg->Mds; dmsg.Ndr = msg->Ndr;

    dmsg.AuxDistance = msg->AuxDistance; dmsg.MainDistance = msg->MainDistance;

    dmsg.X_delta1_delta1 = msg->X_delta1_delta1; dmsg.X_delta2_delta2 = msg->X_delta2_delta2; dmsg.X_delta3_delta3 = msg->X_delta3_delta3; dmsg.X_delta4_delta4 = msg->X_delta4_delta4;

    dmsg.Y_delta1 = msg->Y_delta1; dmsg.Y_delta2 = msg->Y_delta2; dmsg.Y_delta3 = msg->Y_delta3; dmsg.Y_delta4 = msg->Y_delta4;
    dmsg.Z_delta1 = msg->Z_delta1; dmsg.Z_delta2 = msg->Z_delta2; dmsg.Z_delta3 = msg->Z_delta3; dmsg.Z_delta4 = msg->Z_delta4;
    dmsg.K_delta1 = msg->K_delta1; dmsg.K_delta2 = msg->K_delta2; dmsg.K_delta3 = msg->K_delta3; dmsg.K_delta4 = msg->K_delta4;
    dmsg.M_delta1 = msg->M_delta1; dmsg.M_delta2 = msg->M_delta2; dmsg.M_delta3 = msg->M_delta3; dmsg.M_delta4 = msg->M_delta4;
    dmsg.N_delta1 = msg->N_delta1; dmsg.N_delta2 = msg->N_delta2; dmsg.N_delta3 = msg->N_delta3; dmsg.N_delta4 = msg->N_delta4;

    delayedMsgs_Params.emplace_back(dmsg);
    // ROS_INFO("Receive params, done.\n");
}

// 时序回调
void timer_callback(const ros::TimerEvent& event) {
    // ROS_INFO("position: %lf, %lf, %lf", uuv.state(0), uuv.state(1), uuv.state(3));

    if (!delayedMsgs_Cmd.empty()) {
        auto& dmsg = delayedMsgs_Cmd.front(); // 获取控制输入
        if ((ros::Time::now() - dmsg.t).toSec() > delay_) {
        v3f input_;
        input_(0) = MinMaxLimit(dmsg.thruster, 0, main_force_limitation);
        // input_(1) = MinMaxLimit(dmsg.r_thruster, 0, main_force_limitation);
        input_(1) = MinMaxLimit(dmsg.elevator, -rudder_limitation, rudder_limitation);
        input_(2) = MinMaxLimit(dmsg.rudder, -rudder_limitation, rudder_limitation);
        delayedMsgs_Cmd.pop_front();
        uuv.input = input_;
        }
        // cout << "input: " << uuv.input(0) << ", " <<  uuv.input(1) << ", " <<  uuv.input(2) << ", " <<  uuv.input(3) << endl;
    }
    if (!delayedMsgs_Params.empty()) {
        auto& dmsg = delayedMsgs_Params.front();
        if ((ros::Time::now() - dmsg.t).toSec() > delay_) {
        main_force_limitation = dmsg.main_force_limitation; aux_force_limitation = dmsg.aux_force_limitation; rudder_limitation = dmsg.rudder_limitation;

        rho = dmsg.rho; g = dmsg.g; W = dmsg.W; L = dmsg.L; m = dmsg.m; B_Surface = dmsg.B_Surface; B_Underwater = dmsg.B_Underwater;

        Ix = dmsg.Ix; Iy = dmsg.Iy; Iz = dmsg.Iz; xG = dmsg.xG; yG = dmsg.yG; zG = dmsg.zG; xB = dmsg.xB; yB = dmsg.yB; zB = dmsg.zB;

        Xu_ = dmsg.Xu_; Xwq = dmsg.Xwq; Xvr = dmsg.Xvr; Xqq = dmsg.Xqq; Xrr = dmsg.Xrr; Xpr = dmsg.Xpr; Xuu = dmsg.Xuu; Xww = dmsg.Xww; Xvv = dmsg.Xvv;
        Yv_ = dmsg.Yv_; Ypq = dmsg.Ypq; Yv = dmsg.Yv; Yr = dmsg.Yr; Ywp = dmsg.Ywp; Yr_ = dmsg.Yr_; Yvw = dmsg.Yvw; Yqr = dmsg.Yqr; Yp1p1 = dmsg.Yp1p1; Yr1r1 = dmsg.Yr1r1; Yv1r1 = dmsg.Yv1r1; Yv1v1 = dmsg.Yv1v1;
        Zw_ = dmsg.Zw_; Zw = dmsg.Zw; Zq = dmsg.Zq; Zvp = dmsg.Zvp; Zq_ = dmsg.Zq_; Zpr = dmsg.Zpr; Zrr = dmsg.Zrr; Zq1q1 = dmsg.Zq1q1; Zw1q1 = dmsg.Zw1q1; Z1w1 = dmsg.Z1w1; Zww = dmsg.Zww; Z1q1ds = dmsg.Z1q1ds;

        Kp_ = dmsg.Kp_; Kqr = dmsg.Kqr; Kwr = dmsg.Kwr; Kpq = dmsg.Kpq; Kv_ = dmsg.Kv_; Kp = dmsg.Kp; Kr = dmsg.Kr; Kvq = dmsg.Kvq; Kwp = dmsg.Kwp; Kp1p1 = dmsg.Kp1p1;
        Mq_ = dmsg.Mq_; Muw = dmsg.Muw; Mpr = dmsg.Mpr; Muq = dmsg.Muq; Mrr = dmsg.Mrr; Mw_ = dmsg.Mw_; Mvp = dmsg.Mvp; Mq1q1 = dmsg.Mq1q1; M1w1q = dmsg.M1w1q; Mu1w1 = dmsg.Mu1w1; Mw1w1 = dmsg.Mw1w1; Mww = dmsg.Mww; M1q1ds = dmsg.M1q1ds;
        Nr_ = dmsg.Nr_; Nv = dmsg.Nv; Nr = dmsg.Nr; Nwp = dmsg.Nwp; Nv_ = dmsg.Nv_; Np = dmsg.Np; Npq = dmsg.Npq; Nqr = dmsg.Nqr; Nvw = dmsg.Nvw; Np1p1 = dmsg.Np1p1; Nr1r1 = dmsg.Nr1r1; N1v1r = dmsg.N1v1r; Nv1v1 = dmsg.Nv1v1;

        Xdsds = dmsg.Xdsds; Xdrdr = dmsg.Xdrdr; Ydr = dmsg.Ydr; Zds = dmsg.Zds; Mds = dmsg.Mds; Ndr = dmsg.Ndr;

        AuxDistance = dmsg.AuxDistance; MainDistance = dmsg.MainDistance;

        X_delta1_delta1 = dmsg.X_delta1_delta1; X_delta2_delta2 = dmsg.X_delta2_delta2; X_delta3_delta3 = dmsg.X_delta3_delta3; X_delta4_delta4 = dmsg.X_delta4_delta4;

        Y_delta1 = dmsg.Y_delta1; Y_delta2 = dmsg.Y_delta2; Y_delta3 = dmsg.Y_delta3; Y_delta4 = dmsg.Y_delta4;
        Z_delta1 = dmsg.Z_delta1; Z_delta2 = dmsg.Z_delta2; Z_delta3 = dmsg.Z_delta3; Z_delta4 = dmsg.Z_delta4;
        K_delta1 = dmsg.K_delta1; K_delta2 = dmsg.K_delta2; K_delta3 = dmsg.K_delta3; K_delta4 = dmsg.K_delta4;
        M_delta1 = dmsg.M_delta1; M_delta2 = dmsg.M_delta2; M_delta3 = dmsg.M_delta3; M_delta4 = dmsg.M_delta4;
        N_delta1 = dmsg.N_delta1; N_delta2 = dmsg.N_delta2; N_delta3 = dmsg.N_delta3; N_delta4 = dmsg.N_delta4;
        
        M = Get_M();
        M_Inv = M.inverse();
        uuv.flag = 1;

        delayedMsgs_Params.pop_front();
        }
    }

    if(uuv.flag){
        uuv.StateUpdate(1.0 / 60); // 更新
    }
    v12f now_state = uuv.state;
    v3f now_input = uuv.input;
    v6f now_linearv = uuv.linearv;
    v4f now_quaternion = uuv.quaternion;
    uuv_msgs::UuvState st_msg;
    st_msg.header.stamp = ros::Time::now();
    st_msg.header.frame_id = "state";
    st_msg.x = now_state(0);
    st_msg.y = now_state(1);
    st_msg.z = now_state(2);
    st_msg.phi = now_state(3);
    st_msg.theta = now_state(4);
    st_msg.psi = now_state(5);
    st_msg.u = now_state(6);
    st_msg.v = now_state(7);
    st_msg.w = now_state(8);
    st_msg.p = now_state(9);
    st_msg.q = now_state(10);
    st_msg.r = now_state(11);
    st_msg.thruster = now_input(0);
    st_msg.elevator = now_input(1);
    st_msg.rudder = now_input(2);
    st_msg.qw = now_quaternion(0);
    st_msg.qx = now_quaternion(1);
    st_msg.qy = now_quaternion(2);
    st_msg.qz = now_quaternion(3);
    st_msg.dx = now_linearv(0);
    st_msg.dy = now_linearv(1);
    st_msg.dz = now_linearv(2);
    st_msg.dphi = now_linearv(3);
    st_msg.dtheta = now_linearv(4);
    st_msg.dpsi = now_linearv(5);
    state_pub.publish(st_msg);

    msg.header.frame_id = "world";
    msg.header.stamp = ros::Time::now();
    geometry_msgs::PoseStamped p;
    p.pose.position.x = now_state(0);
    p.pose.position.y = now_state(1);
    p.pose.position.z = -now_state(2);
    msg.poses.push_back(p);

    traj_pub.publish(msg);
    
}

int main(int argc, char** argv)  {
    // 重定向stdout和stderr到文件
    freopen("debug_output_1.txt", "w", stdout);
    freopen("debug_output_1.txt", "w", stderr);
    
    // 设置无缓冲模式，确保输出立即写入文件
    setvbuf(stdout, NULL, _IONBF, 0);
    setvbuf(stderr, NULL, _IONBF, 0);
    // for(int i = 0; i < 200; i++) cout << endl;
    ros::init(argc, argv, "uuv_simulator");
    ros::NodeHandle nh;
    ros::NodeHandle private_nh("~");   // 私有句柄（~ 表示当前节点名所在的命名空间）
    v12f initS;
    private_nh.getParam("x", initS(0));
    private_nh.getParam("y", initS(1));
    private_nh.getParam("z", initS(2));
    private_nh.getParam("phi", initS(3));
    private_nh.getParam("theta", initS(4));
    private_nh.getParam("psi", initS(5));
    private_nh.getParam("u", initS(6));
    private_nh.getParam("v", initS(7));
    private_nh.getParam("w", initS(8));
    private_nh.getParam("p", initS(9));
    private_nh.getParam("q", initS(10));
    private_nh.getParam("r", initS(11));
    uuv.state = initS;
    uuv.QuaternionUpdate();

    v3f initIn;
    private_nh.getParam("thruster", initIn(0));
    private_nh.getParam("elevator", initIn(1));
    private_nh.getParam("rudder", initIn(2));
    uuv.input = initIn;
    
    state_pub = nh.advertise<uuv_msgs::UuvState>("/state",10);
    odom_pub = nh.advertise<uuv_msgs::LinearSpeed>("/odom", 10);
    traj_pub = nh.advertise<nav_msgs::Path>("/traj", 10);

    cmd_sub = nh.subscribe("/cmd", 10, cmd_callback);
    params_sub = nh.subscribe("/params", 10, params_callback);
    sim_timer = nh.createTimer(ros::Duration(1.0 / 60), timer_callback);
    // ros::Subscriber gmcurrent_sub = nh.subscribe("/gmcurrent", 10, &Nodelet::currentCallback,this);

    ros::spin();

    return 0;
}