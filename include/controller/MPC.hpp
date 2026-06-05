#ifndef _MPC_HPP_
#define _MPC_HPP


#include "regulator.h"
#include <OsqpEigen/OsqpEigen.h>
#include <unsupported/Eigen/MatrixFunctions>

namespace Regulator{


class MPC{
    public:
        MPC(){
            controller = new MPCContorller();
            controller->config = new MPCConfig();
            controller->data   = new MPCData();
            qpMatrix = new QPMatrices();
            params   = new ModelPARAMS();

            // 四旋翼物理参数 (Crazyflie 2.0 参考值)
            params->mass = 0.027;
            params->I << 1.4e-5, 0.0,     0.0,
                         0.0,     1.4e-5, 0.0,
                         0.0,     0.0,     2.2e-5;

            controller->config->A.block<3,3>(0,3).setIdentity();
            controller->config->A.block<3,3>(3,6) << 0,gravity,0,
                                                     -gravity,0,0,
                                                     0,0,0;
            controller->config->A.block<3,3>(6,9).setIdentity();
            controller->config->B(5,0) = -1.0 / params->mass;
            controller->config->B.block<3,3>(9,1) << 1 / params->I(0,0) ,0,0,
                                                    0,1 / params->I(1,1),0,
                                                    0,0,1 / params->I(2,2);

            
        }     
        
        ~MPC(){

            delete controller->config;   // 先释放成员
            delete controller->data;
            delete controller;           // 再释放 controller 自身
            delete params;
            delete qpMatrix;
        }

        void init();
        void loadConfig(const std::string& yaml_path);
        void update(Vec12d rel_state,Vec12d des_state);
        void solve();
        void run();
        Vec4d getControl();

    private:
        double gravity = -9.81;
        MPCContorller* controller;
        ModelPARAMS*   params;
        QPMatrices* qpMatrix;
};



};



#endif