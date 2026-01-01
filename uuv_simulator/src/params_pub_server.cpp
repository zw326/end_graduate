#include <Eigen/Eigen>
#include <Eigen/Dense>
#include <cmath>
#include <ros/ros.h>
#include <uuv_msgs/BasicParams.h>

using namespace std;
using namespace Eigen;
using m6f = Eigen::Matrix<float, 6, 6>;

ros::Publisher basic_params_pub;

class Params{
    private:
            // 控制输入界限
            float main_force_limitation = 200;
            float aux_force_limitation  = 100;
            float rudder_limitation     = 30;

            // 刚体动力学
            float rho = 1025;   float g = 9.81;
            float W   = 1.0e4;  float B_Surface = 1.0e4;  float B_Underwater = 1.0e4;
            float L   = 4;      float m = 1.0e3;

            float Ix = 298;     float Iy = 3.298e3;    float Iz = 3.4e3;
            float xG = 0.0;     float yG = 0.0;        float zG =  30e-3;
            float xB = 0.0;     float yB = 0.0;        float zB = -30e-3;

            // 流体动力学
            float Xu_ = -4.874e-3;       float Xwq = -88.246e-3;  float Xvr = 19.42e-3;   float Xqq = 3.43e-3;
            float Xrr = -2.135e-3;       float Xpr = -3.118e-3;   float Xuu = -6.854e-3;
            float Xww = 16.44e-3;        float Xvv = 6.652e-3;

            float Yv_ = -29.029e-3;      float Ypq = 46.866e-3;   float Yv = -41.858e-3;
            float Yr = 10.435e-3;        float Ywp = 68.163e-3;   float Yr_ = -0.396e-3;
            float Yvw = 7.721e-3;        float Yqr = -8.753e-3;   float Yp1p1 = -510.681e-3;
            float Yr1r1 = 9.189e-3;      float Yv1r1 = -55.52e-3;
            float Yv1v1 = -28.704e-3;

            float Zw_ = -126.6e-3;       float Zw = -290.9e-3;    float Zq = -145.5e-3;
            float Zvp = -31.9e-3;        float Zq_ = -1.4e-3;     float Zpr = -0.396e-3;
            float Zrr = 1.667e-3;        float Zq1q1 = -13.918e-3;    float Zw1q1 = -240.220e-3;
            float Z1w1 = -0.541e-3;      float Zww = -40.69e-3;   float Z1q1ds = -14.862e-3;

            float Kp_ = -0.5e-3;         float Kqr = 0.368e-3;    float Kwr = 2.044e-3;
            float Kpq = 2.223e-3;        float Kv_ = 0.0;         float Kp = -1.547e-3;
            float Kr = -0.041e-3;        float Kvq = -0.2044e-3;  float Kwp = 5.858e-3;
            float Kp1p1 = -12.47e-3;    

            float Mq_ = -5.043e-3;   float Muw = -7.4e-3;     float Mpr = 5.2e-3;         
            float Muq = -49.2e-3;    float Mrr = 1.321e-3;    float Mw_ = -1.648e-3;      
            float Mvp = -2.3e-3;     float Mq1q1 = -20.427e-3;
            float M1w1q = -54.422e-3;    float Mu1w1 = -1.854e-3;
            float Mw1w1 = -13.329e-3;    float Mww = 2.621e-3;    float M1q1ds = -7.807e-3;

            float Nr_ = -1.050e-3;       float Nv = -2.872e-3;    float Nr = -7.335e-3;
            float Nwp = -31.621e-3;      float Nv_ = -0.396e-3;   float Np = -8.908e-3;
            float Npq = -16.311e-3;      float Nqr = 0.417e-3;    float Nvw = 4.148e-3;
            float Np1p1 = 13.253e-3;     float Nr1r1 = -6.453e-3;
            float N1v1r = -13.998e-3;    float Nv1v1 = 17.440e-3;

            float Xdsds = -3.370e-3;     float Xdrdr = -7.578e-3;
            float Ydr = 14.409e-3;       float Zds = -14.114e-3;
            float Mds = -9.232e-3;       float Ndr = 2 * 9.777e-3;

            // float Bmax = 5.6732e4;//Bmax = B
            float AuxDistance  = 3;
            float MainDistance = 0.5;

            // 舵系数
            float X_delta1_delta1 = -5.0303e-4;  float X_delta2_delta2 = -5.0303e-4;
            float X_delta3_delta3 = -5.6451e-4;  float X_delta4_delta4 = -5.6451e-4;

            float Y_delta1 = -3.8375e-4;  float Y_delta2 = -3.8375e-4;  float Y_delta3 = 4.6028e-4;   float Y_delta4 = 4.6028e-4;
            float Z_delta1 = -6.6442e-4;  float Z_delta2 = -6.6442e-4;  float Z_delta3 = -7.3760e-4;  float Z_delta4 = -7.3760e-4;
            float K_delta1 = -1.5876e-3;  float K_delta2 = -1.5876e-3;  float K_delta3 = -2.0030e-3;  float K_delta4 = 2.0030e-3;
            float M_delta1 = -5.6597e-3;  float M_delta2 = -5.6597e-3;  float M_delta3 = -6.8421e-3;  float M_delta4 = -6.8421e-3;
            float N_delta1 =  5.2033e-3;  float N_delta2 =  5.2033e-3;  float N_delta3 = -6.7854e-3;  float N_delta4 = -6.7854e-3;
            
            m6f M = Get_M();
            
        
        public:
            m6f Get_M(){
            m6f M;
            M  <<
            m-rho/2*powf(L,3)*Xu_,                        0.0,                        0.0,                    0.0,                       m*zG,                    -m*zG,
                            0.0,       m-rho/2*powf(L,3)*Yv_,                        0.0,                     0.0,                        0.0,  m*xG-rho/2*powf(L,4)*Yr_,
                            0.0,                        0.0,       m-rho/2*powf(L,3)*Zw_,                  m* yG,  -m* xG-rho/2*powf(L,4)*Zq_,                      0.0,
                            0.0,  -m* zG-rho/2*powf(L,4)*Kv_,                      m* yG,  Ix-rho/2*powf(L,5)*Kp_,                        0.0,                      0.0,
                            m* zG,                        0.0,  -m* xG-rho/2*powf(L,4)*Mw_,                    0.0,      Iy-rho/2*powf(L,5)*Mq_,                      0.0,
                            -m* yG,   m* xG-rho/2*powf(L,4)*Nv_,                        0.0,                    0.0,                        0.0,    Iz-rho/2*powf(L,5)*Nr_;
            return M;
            }
            m6f M_Inv = M.inverse();
            void Params_Publisher();
};

void Params::Params_Publisher(){
    uuv_msgs::BasicParams msg;
    msg.header.frame_id = "param";
    msg.header.stamp = ros::Time::now();

    msg.main_force_limitation = main_force_limitation; msg.aux_force_limitation = aux_force_limitation; msg.rudder_limitation = rudder_limitation;

    msg.rho = rho; msg.g = g; msg.W = W; msg.L = L; msg.m = m; msg.B_Surface = B_Surface; msg.B_Underwater = B_Underwater;

    msg.Ix = Ix; msg.Iy = Iy; msg.Iz = Iz; msg.xG = xG; msg.yG = yG; msg.zG = zG; msg.xB = xB; msg.yB = yB; msg.zB = zB;

    msg.Xu_ = Xu_; msg.Xwq = Xwq; msg.Xvr = Xvr; msg.Xqq = Xqq; msg.Xrr = Xrr; msg.Xpr = Xpr; msg.Xuu = Xuu; msg.Xww = Xww; msg.Xvv = Xvv;
    msg.Yv_ = Yv_; msg.Ypq = Ypq; msg.Yv = Yv; msg.Yr = Yr; msg.Ywp = Ywp; msg.Yr_ = Yr_; msg.Yvw = Yvw; msg.Yqr = Yqr; msg.Yp1p1 = Yp1p1; msg.Yr1r1 = Yr1r1; msg.Yv1r1 = Yv1r1; msg.Yv1v1 = Yv1v1;
    msg.Zw_ = Zw_; msg.Zw = Zw; msg.Zq = Zq; msg.Zvp = Zvp; msg.Zq_ = Zq_; msg.Zpr = Zpr; msg.Zrr = Zrr; msg.Zq1q1 = Zq1q1; msg.Zw1q1 = Zw1q1; msg.Z1w1 = Z1w1; msg.Zww = Zww; msg.Z1q1ds = Z1q1ds;

    msg.Kp_ = Kp_; msg.Kqr = Kqr; msg.Kwr = Kwr; msg.Kpq = Kpq; msg.Kv_ = Kv_; msg.Kp = Kp; msg.Kr = Kr; msg.Kvq = Kvq; msg.Kwp = Kwp; msg.Kp1p1 = Kp1p1;
    msg.Mq_ = Mq_; msg.Muw = Muw; msg.Mpr = Mpr; msg.Muq = Muq; msg.Mrr = Mrr; msg.Mw_ = Mw_; msg.Mvp = Mvp; msg.Mq1q1 = Mq1q1; msg.M1w1q = M1w1q; msg.Mu1w1 = Mu1w1; msg.Mw1w1 = Mw1w1; msg.Mww = Mww; msg.M1q1ds = M1q1ds;
    msg.Nr_ = Nr_; msg.Nv = Nv; msg.Nr = Nr; msg.Nwp = Nwp; msg.Nv_ = Nv_; msg.Np = Np; msg.Npq = Npq; msg.Nqr = Nqr; msg.Nvw = Nvw; msg.Np1p1 = Np1p1; msg.Nr1r1 = Nr1r1; msg.N1v1r = N1v1r; msg.Nv1v1 = Nv1v1;

    msg.Xdsds = Xdsds; msg.Xdrdr = Xdrdr; msg.Ydr = Ydr; msg.Zds = Zds; msg.Mds = Mds; msg.Ndr = Ndr;

    msg.AuxDistance = AuxDistance; msg.MainDistance = MainDistance;

    msg.X_delta1_delta1 = X_delta1_delta1; msg.X_delta2_delta2 = X_delta2_delta2; msg.X_delta3_delta3 = X_delta3_delta3; msg.X_delta4_delta4 = X_delta4_delta4;

    msg.Y_delta1 = Y_delta1; msg.Y_delta2 = Y_delta2; msg.Y_delta3 = Y_delta3; msg.Y_delta4 = Y_delta4;
    msg.Z_delta1 = Z_delta1; msg.Z_delta2 = Z_delta2; msg.Z_delta3 = Z_delta3; msg.Z_delta4 = Z_delta4;
    msg.K_delta1 = K_delta1; msg.K_delta2 = K_delta2; msg.K_delta3 = K_delta3; msg.K_delta4 = K_delta4;
    msg.M_delta1 = M_delta1; msg.M_delta2 = M_delta2; msg.M_delta3 = M_delta3; msg.M_delta4 = M_delta4;
    msg.N_delta1 = N_delta1; msg.N_delta2 = N_delta2; msg.N_delta3 = N_delta3; msg.N_delta4 = N_delta4;

    for(int i = 0; i < 6; i++){
        for(int j = 0; j < 6; j++){
            msg.M_Inv[i * 6 + j] = M_Inv(i, j);
        }
    }

    basic_params_pub.publish(msg);
    // ROS_INFO("params pub, done.\n");
}

Params params;

int main(int argc, char** argv)  {
    ros::init(argc, argv, "params_pub_server");
    ros::NodeHandle nh;

    basic_params_pub = nh.advertise<uuv_msgs::BasicParams>("/params", 10);

    while(1){
        params.Params_Publisher();

        ros::Duration(1).sleep();
    }

    

    ROS_WARN("[Params server]: ready.");

    ros::spin();

    return 0;
}