#!/bin/bash
set -e  # 出错立即停止

# 1. 安装 MuJoCo (以目前最新的 3.1.5 为例，请核实版本)
MUJOCO_VER="3.9.0"
mkdir -p ~/.mujoco
cd ~
# 下载到主目录
wget https://github.com/google-deepmind/mujoco/releases/download/${MUJOCO_VER}/mujoco-${MUJOCO_VER}-linux-x86_64.tar.gz

# 解压到指定目录
tar -xzf mujoco-${MUJOCO_VER}-linux-x86_64.tar.gz -C ~/.mujoco
rm mujoco-${MUJOCO_VER}-linux-x86_64.tar.gz

# 写入环境变量 (使用更加稳健的写法)
if ! grep -q "MUJOCO_DIR" ~/.bashrc; then
    printf '\nexport MUJOCO_DIR=$HOME/.mujoco/mujoco-'"${MUJOCO_VER}"'\nexport LD_LIBRARY_PATH=$MUJOCO_DIR/lib:$LD_LIBRARY_PATH\n' >> ~/.bashrc
fi
# 使当前终端生效
export MUJOCO_DIR=$HOME/.mujoco/mujoco-${MUJOCO_VER}
export LD_LIBRARY_PATH=$MUJOCO_DIR/lib:$LD_LIBRARY_PATH

# 2. 安装 Eigen, yaml-cpp 和 OSQP 基础依赖
sudo apt update
sudo apt install -y libeigen3-dev libyaml-cpp-dev git build-essential cmake

# 3. 安装 OSQP 核心库 (osqp-eigen 的前提)
cd ~
git clone --recursive https://github.com/osqp/osqp
cd osqp && mkdir build && cd build
cmake .. -G "Unix Makefiles"
make -j$(nproc)
sudo make install
cd ../.. && rm -rf osqp

# 4. 安装 OSQP-Eigen 包装库
cd ~
git clone https://github.com/robotology/osqp-eigen.git
cd osqp-eigen && mkdir build && cd build
cmake ..
make -j$(nproc)
sudo make install
cd ../.. && rm -rf osqp-eigen

echo "-------------------------------------------"
echo "安装完成！请重新打开终端或执行: source ~/.bashrc"
echo "MuJoCo 路径: $MUJOCO_DIR"
echo "-------------------------------------------"