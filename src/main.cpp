#include <SIM/MJCsim.hpp>
#include <controller/MPC.hpp>

std::string xml = "../mujoco_partial/bitcraze_crazyflie_2/scene.xml";

int main(){
    auto mj  = new MJCSIM::SIM(xml);
    auto mpc = new Regulator::MPC();

    mj->InitMujoco();
    mj->SimStart();      // 必须先创建 GL 上下文，再初始化 Viewer
    mj->InitViewer();

    mpc->loadConfig("../config/mpc.yaml");
    mpc->init();
    Regulator::Vec12d des_state;
    des_state.setZero();
    des_state << 0,0,1.0,0,0,0,0,0,0,0,0,0;
    while (1){
        mpc->solve();
        auto f = mpc->getControl();
        auto s = mj->getState();
        mj->Step();      // sim
        mj->Render();    // draw
        std::cout << "f: " << f << std::endl;
        mj->control(f);
        mpc->update(s,des_state);
    }
}
