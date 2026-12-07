#pragma once

#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <osqp.h>
#include "kinematics.hpp"

class NMPCController {
public:
    explicit NMPCController(double dt = 0.02, int horizon = 20, int max_iter = 400);
    ~NMPCController();
    NMPCController(const NMPCController&) = delete;
    NMPCController& operator=(const NMPCController&) = delete;

    Eigen::Vector4d solve(
        const Eigen::Vector4d& q_curr,
        const Eigen::Vector4d& dq_curr,
        const Eigen::Vector3d& target_pos,
        double kstiff_est = 50000.0
    );

    int lastSolveIterations() const { return last_iter_; }
    bool lastSolveSucceeded() const { return last_solved_; }

private:
    OSQPSolver* solver_ = nullptr;
    // Use OSQPInt as Eigen's SparseMatrix storage index for zero-copy CSC handoff
    using SparseMat = Eigen::SparseMatrix<OSQPFloat, Eigen::ColMajor, OSQPInt>;
    using Triplet   = Eigen::Triplet<OSQPFloat, OSQPInt>;
    using VecOSQP   = Eigen::Matrix<OSQPFloat, Eigen::Dynamic, 1>;
    using Mat8X     = Eigen::Matrix<double, 8, Eigen::Dynamic>;
    using Mat4X     = Eigen::Matrix<double, 4, Eigen::Dynamic>;

    // Constant cost weights matching controller.py
    static constexpr double W_TRACK_STAGE    = 500.0;
    static constexpr double W_TRACK_TERMINAL = 1000.0;
    static constexpr double W_CONTROL        = 0.2;
    static constexpr double W_VELOCITY       = 0.2;
    static constexpr double Q_BOUND          = 3.14;
    static constexpr double MAX_DIST         = 2.0;
    static constexpr double KSTIFF_NOMINAL   = 50000.0;

    double dt_;
    int N_;
    int max_iter_;
    int n_vars_;        // 8*(N+1) + 4*N
    int n_constraints_; // 8 + 8*N + 4*N
    int last_iter_    = 0;
    bool last_solved_ = false;

    KinematicsEngine kin_;

    // Pre-allocated QP matrices/vectors (sparsity patterns built once in ctor)
    SparseMat A_;
    SparseMat P_;
    VecOSQP c_;
    VecOSQP l_;
    VecOSQP u_;

    // Pre-allocated linearization & warm-start buffers (zero heap allocs in solve())
    bool has_warm_start_ = false;
    Mat8X X_lin_;    // 8 x (N+1)
    Mat8X prev_X_;   // 8 x (N+1)
    Mat4X prev_U_;   // 4 x N
    VecOSQP z_warm_; // n_vars_
    VecOSQP y_warm_; // n_constraints_
    VecOSQP prev_y_; // n_constraints_

    void buildConstraintMatrix();
    void initCostMatrixPattern();
    void initSolver();
    void updateCostMatrices(
        const Eigen::Vector3d& target_pos,
        double kstiff_est
    );
    Eigen::Vector4d computeFallbackPD(
        const Eigen::Vector4d& q_curr,
        const Eigen::Vector4d& dq_curr
    ) const;
};