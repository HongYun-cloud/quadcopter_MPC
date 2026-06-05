#include "SIM/MJCsim.hpp"
#include <cmath>

void MJCSIM::SIM::InitMujoco(){
    char error[1000];
    m = mj_loadXML(pathxml.c_str(), nullptr, error, 1000);
    if (!m) {
        std::cout << "Load error: " << error << std::endl;
        return ;
    }
    d = mj_makeData(m);


}

void MJCSIM::SIM::InitViewer(){

    // ===== 1. scene / camera / option =====
    mjv_defaultCamera(&cam);
    mjv_defaultOption(&opt);
    mjv_defaultScene(&scn);

    // ===== 2. 开启可视化选项 =====
    opt.flags[mjVIS_CONTACTPOINT] = 1;
    opt.flags[mjVIS_CONTACTFORCE] = 1;
    opt.flags[mjVIS_COM] = 1;
    opt.flags[mjVIS_JOINT] = 1;
    opt.flags[mjVIS_ACTUATOR] = 1;
    opt.flags[mjVIS_CONSTRAINT] = 1;

    // ===== 3. 创建 scene =====
    mjv_makeScene(m, &scn, 2000);

    // ===== 4. 创建 OpenGL context =====
    mjr_defaultContext(con);
    mjr_makeContext(m, con, mjFONTSCALE_150);

    std::cout << "Viewer initialized" << std::endl;
}

void MJCSIM::SIM::Step(){
    mj_step(m, d);
};

void MJCSIM::SIM::Render(){
    mjv_updateScene(m, d, &opt, NULL, &cam,mjCAT_ALL, &scn);
    mjrRect viewport = {0, 0, 1200, 900};
    mjr_render(viewport, &scn, con);

    glfwSwapBuffers(window);
    glfwPollEvents();
};

void MJCSIM::SIM::control(Eigen::Vector4d &f){
    d->ctrl[0] = -f(0);
    d->ctrl[1] = f(1);
    d->ctrl[2] = f(2);
    d->ctrl[3] = f(3);
}

void MJCSIM::SIM::Loop(Eigen::Vector4d &f){
    control(f);
    Step();      // sim
    Render();    // draw
};

void MJCSIM::SIM::SimStart(){

    // ===== GLFW 初始化 =====
    if (!window) {
        glfwInit();
        window = glfwCreateWindow(1200, 900, "MuJoCo", NULL, NULL);
        glfwMakeContextCurrent(window);

        // Register mouse + scroll callbacks
        glfwSetWindowUserPointer(window, this);
        glfwSetMouseButtonCallback(window, mouseButtonCallback);
        glfwSetCursorPosCallback(window, cursorPosCallback);
        glfwSetScrollCallback(window, scrollCallback);

        // Mouse mode: disable cursor (uncomment for FPS-style)
        // glfwSetInputMode(window, GLFW_CURSOR, GLFW_CURSOR_DISABLED);
    }
}

// ====================== Mouse / Camera Callbacks ======================

// Static mouse button callback
void MJCSIM::SIM::mouseButtonCallback(GLFWwindow* window, int button, int action, int mods){
    SIM* sim = static_cast<SIM*>(glfwGetWindowUserPointer(window));
    if (!sim) return;

    bool pressed = (action == GLFW_PRESS);

    if (button == GLFW_MOUSE_BUTTON_LEFT)
        sim->mouse_left   = pressed;
    else if (button == GLFW_MOUSE_BUTTON_RIGHT)
        sim->mouse_right  = pressed;
    else if (button == GLFW_MOUSE_BUTTON_MIDDLE)
        sim->mouse_middle = pressed;

    // Record drag-start position on press so first delta is near zero
    if (pressed) {
        glfwGetCursorPos(window, &sim->last_mouse_x, &sim->last_mouse_y);
    }
}

// Static cursor position callback — orbits with left, pans with right
void MJCSIM::SIM::cursorPosCallback(GLFWwindow* window, double xpos, double ypos){
    SIM* sim = static_cast<SIM*>(glfwGetWindowUserPointer(window));
    if (!sim) return;

    double dx = xpos - sim->last_mouse_x;
    double dy = ypos - sim->last_mouse_y;

    // === Left drag: orbit camera ===
    if (sim->mouse_left) {
        sim->cam.azimuth   -= dx * 0.3;
        sim->cam.elevation -= dy * 0.3;
        // Clamp elevation to avoid gimbal lock
        if (sim->cam.elevation >  89.0) sim->cam.elevation =  89.0;
        if (sim->cam.elevation < -89.0) sim->cam.elevation = -89.0;
    }

    // === Right drag: pan (translate lookat in camera plane) ===
    if (sim->mouse_right) {
        double az = sim->cam.azimuth   * M_PI / 180.0;
        double el = sim->cam.elevation * M_PI / 180.0;

        // Camera basis in world frame
        double rx =  std::sin(az);                   // right (horizontal)
        double ry = -std::cos(az);
        double rz =  0.0;

        double ux = -std::sin(el) * std::cos(az);    // up
        double uy = -std::sin(el) * std::sin(az);
        double uz =  std::cos(el);

        double pan_scale = sim->cam.distance * 0.0006;

        sim->cam.lookat[0] += (-rx * dx + ux * dy) * pan_scale;
        sim->cam.lookat[1] += (-ry * dx + uy * dy) * pan_scale;
        sim->cam.lookat[2] += (-rz * dx + uz * dy) * pan_scale;
    }

    sim->last_mouse_x = xpos;
    sim->last_mouse_y = ypos;
}

// Static scroll callback — zoom
void MJCSIM::SIM::scrollCallback(GLFWwindow* window, double xoffset, double yoffset){
    SIM* sim = static_cast<SIM*>(glfwGetWindowUserPointer(window));
    if (!sim) return;

    // yoffset > 0 → scroll up → zoom in (shorter distance)
    sim->cam.distance *= (1.0 - yoffset * 0.08);
    // Clamp to reasonable range
    if (sim->cam.distance <  0.05) sim->cam.distance =  0.05;
    if (sim->cam.distance > 50.0)  sim->cam.distance = 50.0;
}

// Map mouse x coordinate to cart target position [-1, 1] (legacy)
double MJCSIM::SIM::getMouseTargetPosition() const {
    double normalized = last_mouse_x / 1200.0;
    return (1.0 - normalized) * 2.0 - 1.0;
}

void MJCSIM::SIM::SimStop(){
    mj_deleteData(d);
    mj_deleteModel(m);
    glfwDestroyWindow(window);
    glfwTerminate();
    mjr_freeContext(con);
    delete con;
}

void MJCSIM::SIM::getModel(double &box_mass,double &stick_mass,double &stick_length){
    int box_id = mj_name2id(m, mjOBJ_BODY, "cart");
    int stcik_id = mj_name2id(m,mjOBJ_BODY, "pole");

    box_mass = m->body_mass[box_id];
    stick_mass = m->body_mass[stcik_id];
    stick_length = 0.3;

}

Eigen::Vector<double,12> MJCSIM::SIM::getState(){
    Eigen::Vector<double,12> x;

    // MuJoCo free joint qpos: [x, y, z, qw, qx, qy, qz]
    // Convert quaternion → Euler (roll, pitch, yaw)
    Eigen::Vector3d euler = quatToEuler(
        d->qpos[3], d->qpos[4], d->qpos[5], d->qpos[6]);

    // Px, Py, Pz, Vx, Vy, Vz, roll, pitch, yaw, wx, wy, wz
    x << d->qpos[0],
         d->qpos[1],
         d->qpos[2],
         d->qvel[0],
         d->qvel[1],
         d->qvel[2],
         euler(0),
         euler(1),
         euler(2),
         d->qvel[3],
         d->qvel[4],
         d->qvel[5];

    return x;
}

// 四元数 → 欧拉角 (ZYX 内旋 = yaw-pitch-roll)
// q = [qw, qx, qy, qz] — MuJoCo 标准格式
Eigen::Vector3d MJCSIM::SIM::quatToEuler(float qw, float qx, float qy, float qz){
    Eigen::Vector3d euler;

    // roll  = atan2( 2*(qw*qx + qy*qz), 1 - 2*(qx² + qy²) )
    euler(0) = std::atan2(2.0 * (qw * qx + qy * qz),
                          1.0f - 2.0f * (qx * qx + qy * qy));

    // pitch = asin( 2*(qw*qy - qz*qx) )
    euler(1) = std::asin(2.0f * (qw * qy - qz * qx));

    // yaw   = atan2( 2*(qw*qz + qx*qy), 1 - 2*(qy² + qz²) )
    euler(2) = std::atan2(2.0f * (qw * qz + qx * qy),
                          1.0f - 2.0f * (qy * qy + qz * qz));

    return euler;
}


