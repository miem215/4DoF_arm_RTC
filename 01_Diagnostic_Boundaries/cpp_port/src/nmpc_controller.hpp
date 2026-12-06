#pragma once

#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <osqp.h>
#include "kinematics.hpp"

class NMPCController {
public:
    explicit NMPCController(double dt = 0.02, int horizon = 20);
    ~NMPCController();
    NMPCController(const NMPCController&) = delete;
    NMPCController& operator=(const NMPCController&) = delete;

    Eigen::Vector4d solve(
        const Eigen::Vector4d& q_curr,
        const Eigen::Vector4d& dq_curr,
        const Eigen::Vector3d& target_pos,
        double kstiff_est = 50000.0
    );

private:
    OSQPSolver* solver_ = nullptr;
    // Use OSQPInt as Eigen's SparseMatrix storage index for zero-copy CSC handoff
    using SparseMat = Eigen::SparseMatrix<OSQPFloat, Eigen::ColMajor, OSQPInt>;
    using Triplet   = Eigen::Triplet<OSQPFloat, OSQPInt>;

    // Constant cost weights matching controller.py
    // compile time constants => CPU insructions or read-only static memory. 
    static constexpr double W_TRACK_STAGE    = 500.0;
    static constexpr double W_TRACK_TERMINAL = 1000.0;
    static constexpr double W_CONTROL        = 0.2;
    static constexpr double W_VELOCITY       = 0.2;
    static constexpr double Q_BOUND          = 3.14;
    static constexpr double MAX_DIST         = 2.0;
    static constexpr double KSTIFF_NOMINAL   = 50000.0;

    double dt_;
    int N_;
    int n_vars_;        // 8*(N+1) + 4*N
    int n_constraints_; // 8 + 8*N + 4*N

    KinematicsEngine kin_;

    // Pre-allocated QP matrices/vectors (A_ is constant; P_, c_, l_, u_ update each solve)
    //heap
    SparseMat A_;
    SparseMat P_;
    Eigen::Matrix<OSQPFloat, Eigen::Dynamic, 1> c_;
    Eigen::Matrix<OSQPFloat, Eigen::Dynamic, 1> l_;
    Eigen::Matrix<OSQPFloat, Eigen::Dynamic, 1> u_;

    // Separate warm-start storage matching controller.py (prev_X, prev_U)
    bool has_warm_start_ = false;
    //heap
    Eigen::MatrixXd prev_X_; // 8 x (N+1)
    Eigen::MatrixXd prev_U_; // 4 x N

    void buildConstraintMatrix();
    void buildCostMatrices(
        //heap
        const Eigen::MatrixXd& X_lin,
        const Eigen::Vector3d& target_pos,

        double kstiff_est
    );
    Eigen::Vector4d computeFallbackPD(
        const Eigen::Vector4d& q_curr,
        const Eigen::Vector4d& dq_curr
    ) const;
};