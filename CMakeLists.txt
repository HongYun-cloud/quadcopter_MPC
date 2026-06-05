cmake_minimum_required(VERSION 3.10)
project(quadcopter_MPC)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# =========================
# 1. MuJoCo 路径
# =========================
set(MUJOCO_PATH $ENV{HOME}/.mujoco/mujoco-3.9.0)

# =========================
# 2. GLFW
# =========================
find_package(glfw3 REQUIRED)
find_package(GLEW REQUIRED)

# =========================
# 3. OpenGL
# =========================
find_package(OpenGL REQUIRED)

# =========================
# 4. Threads
# =========================
find_package(Threads REQUIRED)
find_package(OsqpEigen REQUIRED)
find_package(yaml-cpp REQUIRED)


# =========================
# 5. 你的源码
# =========================
add_executable(quadcopter_MPC
    src/main.cpp
    src/SIM/MJCsim.cpp
    src/controller/MPC.cpp
)

# =========================
# 6. 头文件路径 (必须在 add_executable 之后)
# =========================
target_include_directories(quadcopter_MPC PRIVATE
    ${CMAKE_SOURCE_DIR}/include

    ${MUJOCO_PATH}/include
)
target_include_directories(quadcopter_MPC PRIVATE
    /usr/include/eigen3
)
# =========================
# 7. 链接目录与库
# =========================
link_directories(${MUJOCO_PATH}/bin)

target_link_libraries(quadcopter_MPC PRIVATE
    OsqpEigen::OsqpEigen
    yaml-cpp
    ${MUJOCO_PATH}/lib/libmujoco.so
    glfw
    OpenGL::GL
    ${CMAKE_DL_LIBS}
    GLEW
    Threads::Threads
)