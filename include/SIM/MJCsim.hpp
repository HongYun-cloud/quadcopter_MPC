#ifndef _MUJOCOSIM_HPP
#define _MUJOCOSIM_HPP

#include "mujoco/mujoco.h"
#include <GLFW/glfw3.h>
#include <string.h>
#include <iostream>
#include <Eigen/Dense>

namespace MJCSIM{


class SIM{
    public:
        SIM(std::string path): pathxml(path){}

        void InitMujoco();
        void InitViewer();
        void SimStart();
        void SimStop();
        void Step();
        void Render();
        void Loop(Eigen::Vector4d &f);
        void control(Eigen::Vector4d &f);
        void getModel(double &box_mass,double &stick_mass,double &stick_length);
        Eigen::Vector<double,12> getState();
        
        // Camera mouse interaction
        bool isMouseControlActive() const { return mouse_left || mouse_right; }
        double getMouseTargetPosition() const;

    private:
        mjModel* m;
        mjData* d;
        mjrContext* con = new mjrContext;
        GLFWwindow* window = nullptr;
        mjvOption opt;
        mjvScene scn;
        mjvCamera cam;
        std::string pathxml;

        // Mouse state for camera control
        double last_mouse_x = 0.0;
        double last_mouse_y = 0.0;
        bool mouse_left   = false;
        bool mouse_right  = false;
        bool mouse_middle = false;

        // Quaternion to Euler (roll, pitch, yaw) — ZYX intrinsic convention
        static Eigen::Vector3d quatToEuler(float qw, float qx, float qy, float qz);

        // GLFW callbacks (static, use glfwGetWindowUserPointer to access instance)
        static void mouseButtonCallback(GLFWwindow* window, int button, int action, int mods);
        static void cursorPosCallback(GLFWwindow* window, double xpos, double ypos);
        static void scrollCallback(GLFWwindow* window, double xoffset, double yoffset);
};

};





#endif