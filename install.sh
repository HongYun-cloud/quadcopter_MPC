#!/bin/bash
set -e  

# 1. install MuJoCo 
MUJOCO_VER="3.9.0"
mkdir -p ~/.mujoco
cd ~

wget https://github.com/google-deepmind/mujoco/releases/download/${MUJOCO_VER}/mujoco-${MUJOCO_VER}-linux-x86_64.tar.gz

tar -xzf mujoco-${MUJOCO_VER}-linux-x86_64.tar.gz -C ~/.mujoco
rm mujoco-${MUJOCO_VER}-linux-x86_64.tar.gz

if ! grep -q "MUJOCO_DIR" ~/.bashrc; then
    printf '\nexport MUJOCO_DIR=$HOME/.mujoco/mujoco-'"${MUJOCO_VER}"'\nexport LD_LIBRARY_PATH=$MUJOCO_DIR/lib:$LD_LIBRARY_PATH\n' >> ~/.bashrc
fi

export MUJOCO_DIR=$HOME/.mujoco/mujoco-${MUJOCO_VER}
export LD_LIBRARY_PATH=$MUJOCO_DIR/lib:$LD_LIBRARY_PATH

# 2. install Eigen, yaml-cpp 和 OSQP
sudo apt update
sudo apt install -y libeigen3-dev libyaml-cpp-dev git build-essential cmake

# 3. install OSQP 
cd ~
git clone --recursive https://github.com/osqp/osqp
cd osqp && mkdir build && cd build
cmake .. -G "Unix Makefiles"
make -j$(nproc)
sudo make install
cd ../.. && rm -rf osqp

# 4. install OSQP-Eigen 
cd ~
git clone https://github.com/robotology/osqp-eigen.git
cd osqp-eigen && mkdir build && cd build
cmake ..
make -j$(nproc)
sudo make install
cd ../.. && rm -rf osqp-eigen

echo "-------------------------------------------"
echo "Installation complete! Please restart your terminal or run: source ~/.bashrc"
echo "MuJoCo path: $MUJOCO_DIR"
echo "-------------------------------------------"