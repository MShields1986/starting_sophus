#include <iostream>
#include <vector>
#include <cmath>
#include <Eigen/Dense>
#include <sophus/se3.hpp>

using Vector6d = Sophus::Vector6d;

namespace starting_sophus {
    namespace lib {
        class UR5eKinematics {
            public:
                Sophus::SE3d M;                   // End-effector pose at q = [0,0,0,0,0,0]
                std::vector<Vector6d> screw_axes; // Space-frame screw axes [v; omega]

                UR5eKinematics() {
                    // Nominal UR5e link dimensions (meters)
                    const double H1 = 0.1625; // d1
                    const double L1 = 0.4250; // |a2|
                    const double L2 = 0.3922; // |a3|
                    const double W1 = 0.1333; // d4
                    const double H2 = 0.0997; // d5
                    const double W2 = 0.0996; // d6

                    // 1. Define Home Configuration M (arm stretched along -X at q = 0)
                    Eigen::Matrix3d R_home;
                    R_home << 1,  0,  0,
                           0,  0, -1,
                           0,  1,  0;
                    Eigen::Vector3d p_home(-(L1 + L2), -(W1 + W2), H1 - H2);
                    M = Sophus::SE3d(R_home, p_home);

                    // 2. Define the 6 Space Screw Axes: S_i = [v_i; omega_i]
                    // Recall: v_i = -omega_i x q_i (where q_i is a point on axis i)
                    screw_axes.resize(6);

                    // Joint 1 (Base): omega = [0, 0, 1], q = [0, 0, 0]
                    screw_axes[0] << 0, 0, 0,   0, 0, 1;

                    // Joint 2 (Shoulder): omega = [0, 1, 0], q = [0, 0, H1]
                    screw_axes[1] << -H1, 0, 0,   0, 1, 0;

                    // Joint 3 (Elbow): omega = [0, 1, 0], q = [-L1, 0, H1]
                    screw_axes[2] << -H1, 0, L1,   0, 1, 0;

                    // Joint 4 (Wrist 1): omega = [0, 1, 0], q = [-(L1+L2), 0, H1]
                    screw_axes[3] << -H1, 0, L1 + L2,   0, 1, 0;

                    // Joint 5 (Wrist 2): omega = [0, 0, -1], q = [-(L1+L2), -W1, 0]
                    screw_axes[4] << -W1, L1 + L2, 0,   0, 0, -1;

                    // Joint 6 (Wrist 3): omega = [0, 1, 0], q = [-(L1+L2), 0, H1-H2]
                    screw_axes[5] << H2 - H1, 0, L1 + L2,   0, 1, 0;
                }

                // Forward Kinematics: T = exp(S1*q1) * ... * exp(S6*q6) * M
                Sophus::SE3d forwardKinematics(const Eigen::Matrix<double, 6, 1>& q) const {
                    Sophus::SE3d T; // Identity
                    for (int i = 0; i < 6; ++i) {
                        T = T * Sophus::SE3d::exp(screw_axes[i] * q[i]);
                    }
                    return T * M;
                }

                // Space Jacobian J_s (6x6)
                Eigen::Matrix<double, 6, 6> spaceJacobian(const Eigen::Matrix<double, 6, 1>& q) const {
                    Eigen::Matrix<double, 6, 6> J;
                    Sophus::SE3d T; // Identity

                    for (int i = 0; i < 6; ++i) {
                        if (i == 0) {
                            J.col(0) = screw_axes[0];
                        } else {
                            T = T * Sophus::SE3d::exp(screw_axes[i - 1] * q[i - 1]);
                            J.col(i) = T.Adj() * screw_axes[i];
                        }
                    }
                    return J;
                }

                // Damped Least Squares (Levenberg-Marquardt) Numerical IK
                bool solveIK(const Sophus::SE3d& T_target,
                        Eigen::Matrix<double, 6, 1>& q,
                        double tol = 1e-6,
                        int max_iters = 200,
                        double lambda = 1e-3) const {
                    for (int iter = 0; iter < max_iters; ++iter) {
                        Sophus::SE3d T_curr = forwardKinematics(q);

                        // Body error twist: e_b = log(T_curr^-1 * T_target)
                        Vector6d e_body = (T_curr.inverse() * T_target).log();

                        if (e_body.norm() < tol) {
                            return true; // Converged
                        }

                        // Convert body error twist to space error twist using Adjoint
                        Vector6d e_space = T_curr.Adj() * e_body;

                        // Compute Space Jacobian & Damped Pseudo-Inverse step
                        Eigen::Matrix<double, 6, 6> J = spaceJacobian(q);
                        Eigen::Matrix<double, 6, 6> I6 = Eigen::Matrix<double, 6, 6>::Identity();

                        Eigen::Matrix<double, 6, 1> dq =
                            J.transpose() * (J * J.transpose() + lambda * lambda * I6).ldlt().solve(e_space);

                        q += dq;

                        // Wrap joint angles to [-pi, pi]
                        for (int i = 0; i < 6; ++i) {
                            q[i] = std::atan2(std::sin(q[i]), std::cos(q[i]));
                        }
                    }
                    return false; // Did not converge within max_iters
                }
        };
    }
}
