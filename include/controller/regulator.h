#ifndef _REGULATOR__HPP
#define _REGULATOR__HPP

#include <iostream>
#include <math.h>
#include <Eigen/Dense>
#include <yaml-cpp/yaml.h>

namespace Regulator{

using Vec12d  = Eigen::Vector<double,12>;
using Vec4d   = Eigen::Vector4d;
using Mat12d  = Eigen::Matrix<double,12,12>;
using Mat3d   = Eigen::Matrix3d;
using Mat4d   = Eigen::Matrix4d;
using Mat124d = Eigen::Matrix<double,12,4>;

struct MPCData{
    Vec12d state;           // error of Px,Py,Pz,dot(Px),dot(Py),dot(Pz),row,pitch,yaw,dot(row),dot(pitch),dot(yaw)
    Vec4d  control;         // Fz,F_row,F_pitch,F_yaw
    Vec12d desireState;
    MPCData(){
        desireState.setZero();
        control.setZero();
    }

};  

struct ModelPARAMS{
    double mass;
    Mat3d I;
};

struct MPCConfig
{
    Mat12d A;
    Mat124d  B;

    Mat12d  Q; // 目标代价
    Mat4d   R; // 输入代价
    Mat12d  P; // 终端代价
    int     N; // 预测区间
    double dt = 0.02;
    MPCConfig(){
        A.setZero();
        B.setZero();
        Q.setIdentity();
        R.setIdentity();
        P.setIdentity();
        N = 10;
    }
};

struct MPCContorller{
    MPCConfig* config;
    MPCData*   data;
};

struct QPMatrices{
    Eigen::MatrixXd G;  // Hessian
    Eigen::MatrixXd E;  // gradient
    Eigen::MatrixXd H;  // constraint
};

}
#endif