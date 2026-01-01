#ifndef MODEL_H 
#define MODEL_H 

#include <Eigen/Eigen>
#include <Eigen/Dense>
#include <cmath>
#include <vector>

using namespace std;

#define d_pi (2 * M_PI)
#define pi M_PI
#define pi_2 (M_PI / 2)

using m6f = Eigen::Matrix<float, 6, 6>;
using m3f = Eigen::Matrix<float, 3, 3>;
using v3f = Eigen::Matrix<float, 3, 1>;
using v4f = Eigen::Matrix<float, 4, 1>;
using v6f = Eigen::Matrix<float, 6, 1>;
using v12f = Eigen::Matrix<float, 12, 1>;

int kk = 0;

float Sign(float x){
	if(x > 0) return 1;
	else if(x < 0) return -1;
	else return 0;
}

float MinMaxLimit(float x, float low, float up){
	if(x > up) return up;
	else if(x < low) return low;
	else return x;
}

float NegPi2_Pi2_Correct(float angle){
	while (angle > pi_2 || angle < -pi_2)
	{
		if(angle >= pi) angle -= d_pi;
		else if(angle <= -pi) angle += d_pi;
		else if(angle > pi_2 && angle < pi) angle = pi - angle;
		else if(angle < -pi_2 && angle > -pi) angle = -(pi + angle);
	}
	return angle;
}

float NegPi_Pi_Correct(float angle){
	while(angle > pi || angle <= -pi){
		if(angle > pi) angle -= d_pi;
		else if(angle <= -pi) angle += d_pi;
	}
	return angle;
}

// 控制输入界限
float main_force_limitation = 200;
float aux_force_limitation  = 100;
float rudder_limitation     = 30;

// 刚体动力学
float rho = 1025;  float g = 9.81;
float W   = 1.0e4; float B_Surface = 1.0e4; float B_Underwater = 1.0e4;
float L   = 4;     float m = 1.0e3;

float Ix = 298;    float Iy = 3.298e3;   float Iz = 3.4e3;
float xG = 0.0;    float yG = 0.0;       float zG =  30e-3;
float xB = 0.0;    float yB = 0.0;       float zB = -30e-3;

// 流体动力学
float Xu_ = -4.874e-3;      float Xwq = -88.246e-3; float Xvr = 19.42e-3;  float Xqq = 3.43e-3;
float Xrr = -2.135e-3;      float Xpr = -3.118e-3;  float Xuu = -6.854e-3;
float Xww = 16.44e-3;       float Xvv = 6.652e-3;

float Yv_ = -29.029e-3;     float Ypq = 46.866e-3;  float Yv = -41.858e-3;
float Yr = 10.435e-3;       float Ywp = 68.163e-3;  float Yr_ = -0.396e-3;
float Yvw = 7.721e-3;       float Yqr = -8.753e-3;  float Yp1p1 = -510.681e-3;
float Yr1r1 = 9.189e-3;     float Yv1r1 = -55.52e-3;
float Yv1v1 = -28.704e-3;

float Zw_ = -126.6e-3;      float Zw = -290.9e-3;   float Zq = -145.5e-3;
float Zvp = -31.9e-3;       float Zq_ = -1.4e-3;    float Zpr = -0.396e-3;
float Zrr = 1.667e-3;       float Zq1q1 = -13.918e-3;   float Zw1q1 = -240.220e-3;
float Z1w1 = -0.541e-3;     float Zww = -40.69e-3;  float Z1q1ds = -14.862e-3;

float Kp_ = -0.5e-3;        float Kqr = 0.368e-3;   float Kwr = 2.044e-3;
float Kpq = 2.223e-3;       float Kv_ = 0.0;        float Kp = -1.547e-3;
float Kr = -0.041e-3;       float Kvq = -0.2044e-3; float Kwp = 5.858e-3;
float Kp1p1 = -12.47e-3;    

float Mq_ = -5.043e-3;  float Muw = -7.4e-3;    float Mpr = 5.2e-3;         
float Muq = -49.2e-3;   float Mrr = 1.321e-3;   float Mw_ = -1.648e-3;      
float Mvp = -2.3e-3;    float Mq1q1 = -20.427e-3;
float M1w1q = -54.422e-3;   float Mu1w1 = -1.854e-3;
float Mw1w1 = -13.329e-3;   float Mww = 2.621e-3;   float M1q1ds = -7.807e-3;

float Nr_ = -1.050e-3;      float Nv = -2.872e-3;   float Nr = -7.335e-3;
float Nwp = -31.621e-3;     float Nv_ = -0.396e-3;  float Np = -8.908e-3;
float Npq = -16.311e-3;     float Nqr = 0.417e-3;   float Nvw = 4.148e-3;
float Np1p1 = 13.253e-3;    float Nr1r1 = -6.453e-3;
float N1v1r = -13.998e-3;   float Nv1v1 = 17.440e-3;

float Xdsds = -3.370e-3;    float Xdrdr = -7.578e-3;
float Ydr = 14.409e-3;      float Zds = -14.114e-3;
float Mds = -9.232e-3;      float Ndr = 2 * 9.777e-3;

//float Bmax = 5.6732e4;//Bmax = B
float AuxDistance  = 3;
float MainDistance = 0.5;

// 舵系数
float X_delta1_delta1 = -5.0303e-4; float X_delta2_delta2 = -5.0303e-4;
float X_delta3_delta3 = -5.6451e-4; float X_delta4_delta4 = -5.6451e-4;

float Y_delta1 = -3.8375e-4; float Y_delta2 = -3.8375e-4; float Y_delta3 = 4.6028e-4;  float Y_delta4 = 4.6028e-4;
float Z_delta1 = -6.6442e-4; float Z_delta2 = -6.6442e-4; float Z_delta3 = -7.3760e-4; float Z_delta4 = -7.3760e-4;
float K_delta1 = -1.5876e-3; float K_delta2 = -1.5876e-3; float K_delta3 = -2.0030e-3; float K_delta4 = 2.0030e-3;
float M_delta1 = -5.6597e-3; float M_delta2 = -5.6597e-3; float M_delta3 = -6.8421e-3; float M_delta4 = -6.8421e-3;
float N_delta1 =  5.2033e-3; float N_delta2 =  5.2033e-3; float N_delta3 = -6.7854e-3; float N_delta4 = -6.7854e-3;

m6f Get_M(){
	m6f M;
	M  <<
	m-rho/2*powf(L,3)*Xu_,                        0.0,                        0.0,                    0.0,                       m*zG,                    -m*zG,
					0.0,       m-rho/2*powf(L,3)*Yv_,                        0.0,                    0.0,                        0.0,  m*xG-rho/2*powf(L,4)*Yr_,
					0.0,                        0.0,       m-rho/2*powf(L,3)*Zw_,                  m* yG,  -m* xG-rho/2*powf(L,4)*Zq_,                      0.0,
					0.0,  -m* zG-rho/2*powf(L,4)*Kv_,                      m* yG,  Ix-rho/2*powf(L,5)*Kp_,                        0.0,                      0.0,
					m* zG,                        0.0,  -m* xG-rho/2*powf(L,4)*Mw_,                    0.0,      Iy-rho/2*powf(L,5)*Mq_,                      0.0,
					-m* yG,   m* xG-rho/2*powf(L,4)*Nv_,                        0.0,                    0.0,                        0.0,    Iz-rho/2*powf(L,5)*Nr_;
	return M;
	}

m6f M = Get_M();
m6f M_Inv = M.inverse();

 // 流体静力
 v6f Hydrostatic(float phi, float theta, float z) {
	float B = (z > 0)? B_Underwater : (B_Surface+z*1000);
	v6f hydrostatic;
	hydrostatic << -(W - B) * sin(theta),
					(W - B) * cos(theta) * sin(phi),
					(W - B) * cos(theta) * cos(phi),
					(yG * W - yB * B) * cos(theta) * cos(phi) - (zG * W - zB * B) * cos(theta) * sin(phi),
					-(xG * W - xB * B) * cos(theta) * cos(phi) - (zG * W - zB * B) * sin(theta),
					(xG * W - xB * B) * cos(theta) * sin(phi) + (yG * W - yB * B) * sin(theta);
	return hydrostatic;
}

// 流体动力
v6f Hydrodynamic(v6f vi){
	float u, v, w, p, q, r;
	u = vi(0); v = vi(1); w = vi(2); p = vi(3); q = vi(4); r = vi(5);

	float uc = 0, vc = 0, wc = 0;

	v6f hydrodynamic;
	hydrodynamic(0) = 
			+ m * (v - vc) * r - m * (w - wc) * q + m * xG * (q * q + r * r) - m * yG * p * q - m * zG * p * r
			+ rho / 2 * powf(L, 4) * (Xqq * q * q + Xrr * r * r + Xpr * p * r)
			+ rho / 2 * powf(L, 3) * (Xwq * (w - wc) * q + Xvr * (v - vc) * r)
			+ rho / 2 * powf(L, 2) * (Xvv * (v - vc) * (v - vc) + Xww * (w - wc) * (w - wc) + Xuu * (u - uc) * fabsf(u - uc));

	hydrodynamic(1) = 
			- m * (u - uc) * r + m * (w - wc) * p - m * xG * p * q + m * yG * (p * p + r * r) - m * zG * q * r
			+ rho / 2 * powf(L, 4) * (Yp1p1 * p * fabsf(p) + Ypq * p * q + Yqr * q * r + Yr1r1 * r * fabsf(r))
			+ rho / 2 * powf(L, 3) * (Yr * (u - uc) * r + Ywp * (w - wc) * p + Yv1r1 * Sign(v - vc) * sqrtf(fabsf((w - wc) * (w - wc) + (v - vc) * (v - vc))) * fabsf(r))
			+ rho / 2 * powf(L, 2) * (Yv * (u - uc) * (v - vc) + Yvw * (v - vc) * (w - wc) + Yv1v1 * (v - vc) * sqrtf(fabsf((w - wc) * (w - wc) + (v - vc) * (v - vc))));

	// cout << kk << endl << - m * (u - uc) * r + m * (w - wc) * p - m * xG * p * q + m * yG * (p * p + r * r) - m * zG * q * r << " "
	// 	<< rho / 2 * powf(L, 4) * (Yp1p1 * p * fabsf(p) + Ypq * p * q + Yqr * q * r + Yr1r1 * r * fabsf(r))<< " "
	// 	<< rho / 2 * powf(L, 3) * (Yr * (u - uc) * r + Ywp * (w - wc) * p + Yv1r1 * Sign(v - vc) * sqrtf(fabsf((w - wc) * (w - wc) + (v - vc) * (v - vc))) * fabsf(r))<< " "
	// 	<< rho / 2 * powf(L, 2) * (Yv * (u - uc) * (v - vc) + Yvw * (v - vc) * (w - wc) + Yv1v1 * (v - vc) * sqrtf(fabsf((w - wc) * (w - wc) + (v - vc) * (v - vc))))<< " "
	// 	<< u - uc<< " "
	// 	<< w - wc << " " << Yr * (u - uc) * r << " " <<  Ywp * (w - wc) * p << " " << Yv1r1 * Sign(v - vc) << " " 
	// 	<< sqrtf(fabsf((w - wc) * (w - wc) + (v - vc) * (v - vc))) * fabsf(r) <<  endl << endl;
	hydrodynamic(2) =
			+ m * (u - uc) * q - m * (v - vc) * p - m * xG * p * r - m * yG * q * r + m * zG * (p * p + q * q)
			+ rho / 2 * powf(L, 4) * (Zrr * r * r + Zpr * p * r + Zq1q1 * q * fabsf(q))
			+ rho / 2 * powf(L, 3) * (Zq * fabsf(u - uc) * q + Zvp * (v - vc) * p + Zw1q1 * Sign(w - wc) * sqrtf(powf(fabsf(v - vc), 2) + powf(fabsf(w - wc), 2)) * fabsf(q))
			+ rho / 2 * powf(L, 2) * (Zw * fabsf(u - uc) * (w - wc) + Z1w1 * fabsf(u - uc) * fabsf(w - wc) + Zww * fabsf(w - wc) * sqrtf(fabsf((v - vc) * (v - vc) + (w - wc) * (w - wc))));

	hydrodynamic(3) =
			- (Iz - Iy) * q * r - m * yG * (-(u - uc) * q + (v - vc) * p) + m * zG * ((u - uc) * r - (w - wc) * p)
			+ rho / 2 * powf(L, 5) * (Kp1p1 * p * fabsf(p) + Kqr * q * r + Kpq * p * q)
			+ rho / 2 * powf(L, 4) * (Kp * (u - uc) * p + Kr * (u - uc) * r + Kvq * (v - vc) * q + Kwp * (w - wc) * p + Kwr * (w - wc) * r);

	hydrodynamic(4) =
			- (Ix - Iz) * p * r + m * xG * (-(u - uc) * q + (v - vc) * p) - m * zG * (-(v - vc) * r + (w - wc) * q)
			+ rho / 2 * powf(L, 5) * (Mq1q1 * q * fabsf(q) + Mrr * r * r + Mpr * p * r)
			+ rho / 2 * powf(L, 4) * (Muq * fabsf(u - uc) * q + Mvp * (v - vc) * p + M1w1q * sqrtf(fabsf((v - vc) * (v - vc) + (w - wc) * (w - wc))) * q)
			+ rho / 2 * powf(L, 3) * (Muw * fabsf(u - uc) * (w - wc) + Mu1w1 * fabsf(u - uc) * fabsf(w - wc) + Mw1w1 * (w - wc) * sqrtf(fabsf((v - vc) * (v - vc) + (w - wc) * (w - wc)))
			+ Mww * fabsf(w - wc) * sqrtf(fabsf((v - vc) * (v - vc) + (w - wc) * (w - wc))));

	hydrodynamic(5) =
			- (Iy - Ix) * p * q - m * xG * ((u - uc) * r - (w - wc) * p) + m * yG * (-(v - vc) * r + (w - wc) * q)
			+ rho / 2 * powf(L, 5) * (Np1p1 * p * fabsf(p) + Nr1r1 * r * fabsf(r) + Npq * p * q + Nqr * q * r)
			+ rho / 2 * powf(L, 4) * (Np * (u - uc) * p + Nr * (u - uc) * (r) + Nwp * (w - wc) * p + N1v1r * sqrtf(fabsf((v - vc) * (v - vc) + (w - wc) * (w - wc))) * r)
			+ rho / 2 * powf(L, 3) * (Nv * (u - uc) * (v - vc) + Nvw * (v - vc) * (w - wc) + Nv1v1 * (v - vc) * sqrtf(fabsf((v - vc) * (v - vc) + (w - wc) * (w - wc))));

	return hydrodynamic;
}

// 控制力
/**
 假设左右推进器推力相等，视作主推进器；假设其余四个推进器推力为 0；两个舵保持不变
**/
v6f Controlforce(v6f vi, v3f ui) {
	float u, q;
	u = vi(0); q = vi(4);

	// limitation
	float u0, u1, u2, u3, u4, u5, u6, u7;
	u0 = MinMaxLimit(ui(0)/2, 0, main_force_limitation);
	u1 = u0;
	// u1 = MinMaxLimit(ui(1), 0, main_force_limitation);
	// u2 = MinMaxLimit(ui(2), 0, aux_force_limitation);
	// u3 = MinMaxLimit(ui(3), 0, aux_force_limitation);
	// u4 = MinMaxLimit(ui(4), 0, aux_force_limitation);
	// u5 = MinMaxLimit(ui(5), 0, aux_force_limitation);
	u6 = MinMaxLimit(ui(1), -rudder_limitation, rudder_limitation);
	u7 = MinMaxLimit(ui(2), -rudder_limitation, rudder_limitation);

	u2 = 0; u3 = 0; u4 = 0; u5 = 0; 

	float uc = 0;

	v6f controlforce;
	controlforce(0) =
			u0 + u1 + rho / 2 * powf(L, 2) * fabsf(u - uc) * (u - uc) * (Xdrdr * u7 * u7 + Xdsds * u6 * u6);

	controlforce(1) =
			rho / 2 * powf(L, 2) * Ydr * fabsf(u - uc) * (u - uc) * u7 + u3 + u5;

	controlforce(2) =
			rho / 2 * powf(L, 2) * Zds * fabsf(u - uc) * (u - uc) * u6 + u2 + u4 + rho / 2 * powf(L, 3) * Z1q1ds * (u - uc) * fabsf(q) * u6;

	controlforce(3) = 0;

	controlforce(4) =
			rho / 2 * powf(L, 3) * Mds * fabsf(u - uc) * (u - uc) * u6 - u2 * AuxDistance / 2 + u4 * AuxDistance / 2 + rho / 2 * powf(L, 4) * M1q1ds * (u - uc) * fabsf(q) * u6;

	controlforce(5) =
	rho / 2 * powf(L, 3) * Ndr * fabsf(u - uc) * (u - uc) * u7 + u0 * MainDistance / 2 - u1 * MainDistance / 2 + u3 * AuxDistance / 2 - u5 * AuxDistance / 2;

	return controlforce;

}

// 位置旋转矩阵
m3f RotationMatrix(float& phi, float& theta, float& psi) {
	m3f rotationMatrix;
	rotationMatrix << cos(psi)*cos(theta), -sin(psi)*cos(phi)+cos(psi)*sin(theta)*sin(phi),  sin(psi)*sin(phi)+cos(psi)*sin(theta)*cos(phi),
					sin(psi)*cos(theta),    cos(psi)*cos(phi)+sin(psi)*sin(theta)*sin(phi), -cos(psi)*sin(phi)+sin(psi)*sin(theta)*cos(phi),
					-sin(theta),                               cos(theta)*sin(phi),                             cos(theta)*cos(phi);
	return rotationMatrix;
}

// 姿态旋转矩阵
m3f EulerMatrix(float& phi, float& theta) {
	m3f eulerMatrix;
	eulerMatrix << 1, sin(phi)*tan(theta), cos(phi)*tan(theta),
					0,            cos(phi),           -sin(phi),
					0, sin(phi)/cos(theta), cos(phi)/cos(theta);
	return eulerMatrix;
}

// 运动学模型
v12f Diff(v12f xi, v3f ui)
{
	float z, phi, theta, psi;
	z = xi(2); phi = xi(3); theta = xi(4); psi = xi(5);

	v6f hydrostatic = Hydrostatic(phi, theta, z);

	v6f hydrodynamic = Hydrodynamic(xi.block<6,1>(6,0));

	v6f controlforce = Controlforce(xi.block<6,1>(6,0),ui);

	v6f totalforce = hydrostatic + hydrodynamic + controlforce;

	m3f rotationMatrix = RotationMatrix(phi,theta,psi);

	m3f eulerMatrix = EulerMatrix(phi,theta);

	v12f xdot;
	xdot.block<3,1>(0,0) = rotationMatrix * xi.block<3,1>(6,0); // 位置微分
	xdot.block<3,1>(3,0) = eulerMatrix * xi.block<3,1>(9,0); // 姿态微分
	xdot.block<6,1>(6,0) = M_Inv * totalforce; // 速度微分

	// cout << "force" << endl;
	// for(int i = 0; i < 6; i++){
	// 	cout << totalforce(i) << "  ";
	// }
	// cout << endl << endl;
	// cout << "k" << endl;
	// for(int i = 0; i < 12; i++){
	// 	cout << xdot(i) << "  ";
	// }
	// cout << endl << endl;

	return xdot;
}  

struct Uuv
{
	v12f state;
	v3f input;
	v6f linearv;
	v4f quaternion;
	float speed;
	int flag = 0;
	void QuaternionUpdate(){
		// NED到ENU坐标系转换
		// NED: x=北, y=东, z=下, 正pitch=低头
		// ENU: x=东, y=北, z=上, 正pitch=抬头
		// 转换：pitch_ENU = -pitch_NED
		float roll = state(3);
		float pitch = -state(4);  // 翻转俯仰角符号！
		float yaw = state(5);
		
		float roll_2 = roll/2;
		float pitch_2 = pitch/2;
		float yaw_2 = yaw/2;

		float cy = cosf(yaw_2);
		float cp = cosf(pitch_2);
		float cr = cosf(roll_2);
		float sy = sinf(yaw_2);
		float sp = sinf(pitch_2);
		float sr = sinf(roll_2);

		float crcp = cr * cp;
		float srsp = sr * sp;
		float srcp = sr * cp;
		float crsp = cr * sp;

		quaternion(0) = crcp * cy + srsp * sy;
		quaternion(1) = srcp * cy - crsp * sy;
		quaternion(2) = crsp * cy + srcp * sy;
		quaternion(3) = crcp * sy - srsp * cy;

		float norm = sqrtf(quaternion(0)*quaternion(0) + 
					quaternion(1)*quaternion(1) + 
					quaternion(2)*quaternion(2) + 
					quaternion(3)*quaternion(3));
		quaternion(0) /= norm;
		quaternion(0) /= norm;
		quaternion(0) /= norm;
		quaternion(0) /= norm;
	}
	void StateUpdate(float dt){
		// Runge–Kutta
		v12f k1 = Diff(state, input);
		v12f k2 = Diff(state + k1 * dt / 2, input);
		v12f k3 = Diff(state + k2 * dt / 2, input);
		v12f k4 = Diff(state + k3 * dt, input);
		
		v12f new_state = state + (k1 + k2 * 2 + k3 * 2 + k4) * dt / 6;
		state = new_state;
		state(3) = NegPi_Pi_Correct(state(3));
		state(4) = NegPi2_Pi2_Correct(state(4));
		state(5) = NegPi_Pi_Correct(state(5));
		// cout << "state: " << kk <<  endl;
		// for(int i = 0; i <12; i++){
		// 	cout << " " << state(i) << " ";
		// }
		// cout << endl << endl;
		kk++;
	
		v12f xx = Diff(state, input);
		linearv = xx.block<6,1>(0,0);

		QuaternionUpdate();
		// speed = linearv.norm();
	}
};




#endif