#include "controller/MPC.hpp"

namespace Regulator{

    void MPC::init(){
        
        double dt = controller->config->dt;
        Mat12d A = controller->config->A;
        Mat124d B = controller->config->B;
        Mat12d Ad;
        Mat124d Bd;
        int N = controller->config->N;
        int nx = A.rows();
        int nu = B.cols();

        Eigen::MatrixXd K =
        Eigen::MatrixXd::Zero(
            nx+nu,
            nx+nu);

        K.block(0,0,nx,nx) = A;
        K.block(0,nx,nx,nu) = B;

        
        Eigen::MatrixXd Md =(K * dt).exp();
        Ad = Md.block(
                0,0,
                nx,nx);

        Bd = Md.block(
                0,nx,
                nx,nu);
        const int r = nx * (N+1);
        const int c = nu * N;

        Eigen::MatrixXd M(r,nx);
        Eigen::MatrixXd C(r,c);
        M.block<12,12>(0,0) = Mat12d::Identity();
        Mat12d powA = Ad;
        for (int i = 1;i <= N;i++){
            M.block<12,12>(12*i,0) = powA;
            powA *= Ad;
        }
        
        // C 矩阵: 控制序列 U -> 状态轨迹 X 的映射

        C.setZero();
        for(int row = 1; row <= N; row++)           // 包括 x_N
        {
            for(int col = 0; col < row; col++)    
            {
                Eigen::MatrixXd Apow =
                    Eigen::MatrixXd::Identity(nx, nx);

                for(int k = 0; k < row - 1 - col; k++) 
                    Apow = Apow * Ad;

                C.block(row*nx, col*nu, nx, nu) = Apow * Bd;
            }
        }

        // Q_hat: 块对角 — 中间阶段用 Q, 终端用 P
        Eigen::MatrixXd Q_hat = Eigen::MatrixXd::Zero(r, r);
        for (int i = 0; i < N; i++)
            Q_hat.block(i*nx, i*nx, nx, nx) = controller->config->Q;
        Q_hat.block(N*nx, N*nx, nx, nx) = controller->config->P;
        
        Eigen::MatrixXd R_hat = Eigen::MatrixXd::Zero(nu*N, nu*N);
        for(int i=0; i<N; i++)
        {
            R_hat.block(
                i*nu,
                i*nu,
                nu,
                nu
            ) = controller->config->R;
        }

        Eigen::MatrixXd G(r,nx);
        Eigen::MatrixXd E(r,c);
        Eigen::MatrixXd H(nu*N,nu*N);

        G = M.transpose() * Q_hat * M;
        E = M.transpose() * Q_hat * C;
        H = C.transpose() * Q_hat * C + R_hat;
        H = 0.5 * (H + H.transpose());  // 强制对称，消除数值误差


        qpMatrix->E = E;
        qpMatrix->G = G;
        qpMatrix->H = H;

    }

    void MPC::loadConfig(const std::string& yaml_path){
        YAML::Node config = YAML::LoadFile(yaml_path);
        auto mpc = config["mpc"];

        // 读取标量参数
        if (mpc["N"])
            controller->config->N = mpc["N"].as<int>();
        if (mpc["dt"])
            controller->config->dt = mpc["dt"].as<double>();

        // 读取 Q (12 维对角向量)
        if (mpc["Q"] && mpc["Q"].size() == 12){
            controller->config->Q.setZero();
            for (int i = 0; i < 12; i++)
                controller->config->Q(i,i) = mpc["Q"][i].as<double>();
        }

        // 读取 R (4 维对角向量)
        if (mpc["R"] && mpc["R"].size() == 4){
            controller->config->R.setZero();
            for (int i = 0; i < 4; i++)
                controller->config->R(i,i) = mpc["R"][i].as<double>();
        }

        // 读取 P (12 维对角向量)
        if (mpc["P"] && mpc["P"].size() == 12){
            controller->config->P.setZero();
            for (int i = 0; i < 12; i++)
                controller->config->P(i,i) = mpc["P"][i].as<double>();
        }
    }

    void MPC::solve(){
        OsqpEigen::Solver solver;
        
        int nu = controller->data->control.rows();
        int N  = controller->config->N;
        int n_var = nu * N;       // 优化变量数
        int n_con = nu * N;       // 约束数

        // 1. 稠密 -> 稀疏矩阵转换 (OsqpEigen 要求 Eigen::SparseMatrix)
        Eigen::SparseMatrix<double> H_sparse = qpMatrix->H.sparseView();
        Eigen::SparseMatrix<double> A_sparse(n_con, n_var);
        A_sparse.setIdentity();   // 单位约束矩阵 (每个变量独立约束)

        // 2. 梯度向量 (稠密 -> double 类型)
        Eigen::VectorXd gradient = (qpMatrix->E.transpose() * controller->data->state).cast<double>();

        // 3. 约束边界 (double 类型)
        Eigen::VectorXd boundL = Eigen::VectorXd::Constant(n_con, -INFINITY);
        Eigen::VectorXd boundU = Eigen::VectorXd::Constant(n_con,  INFINITY);

        // 4. 设置 QP 问题维度
        solver.settings()->setVerbosity(false);
        solver.data()->setNumberOfVariables(n_var);
        solver.data()->setNumberOfConstraints(n_con);

        // 5. 设置 QP 矩阵和向量 (必须是稀疏矩阵 + c_float 向量)
        solver.data()->setHessianMatrix(H_sparse);
        solver.data()->setGradient(gradient);
        solver.data()->setLinearConstraintsMatrix(A_sparse);
        solver.data()->setLowerBound(boundL);
        solver.data()->setUpperBound(boundU);

        // 6. 初始化和求解
        solver.initSolver();
        solver.solveProblem();

        // 7. 获取最优控制输入
        Eigen::VectorXd optimalU = solver.getSolution();
        controller->data->control = optimalU.head(nu).cast<double>();
    }

    void MPC::update(Vec12d rel_state,Vec12d des_state){
        controller->data->state = rel_state - controller->data->desireState;
        controller->data->desireState = des_state;
        std::cout << "state: " << controller->data->state << std::endl;
    }

    void MPC::run(){
        solve();

    }

    Vec4d MPC::getControl(){
        return controller->data->control;
    }
};