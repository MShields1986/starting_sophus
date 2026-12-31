#include <iostream>
#include <Eigen/Dense>
#include <sophus/se3.hpp>

using Vector6d = Sophus::Vector6d;
using Matrix6d = Eigen::Matrix<double, 6, 6>;

namespace starting_sophus {
    namespace lib {
        class PoseESKF {
            public:
                Sophus::SE3d nominal_pose; // Current estimated 6D pose on SE(3)
                Matrix6d P;                // 6x6 error-state covariance [vx, vy, vz, wx, wy, wz]

                PoseESKF() {
                    nominal_pose = Sophus::SE3d(); // Identity pose
                    P = Matrix6d::Identity() * 0.1;
                }

                // 1. Predict Step: Integrate noisy 6D velocity twist [v; omega] over dt
                void predict(const Vector6d& twist_meas, const Matrix6d& Q, double dt) {
                    // Propagate nominal pose on the manifold: T_{k+1} = T_k * exp(twist * dt)
                    Sophus::SE3d delta_T = Sophus::SE3d::exp(twist_meas * dt);
                    nominal_pose = nominal_pose * delta_T;

                    // Propagate error covariance using the Adjoint of the inverse motion
                    Matrix6d F = delta_T.inverse().Adj();
                    P = F * P * F.transpose() + Q * dt;
                }

                // 2. Update Step: Fuse an absolute 6D pose measurement (e.g., AprilTag / LiDAR / GPS+Compass)
                void update(const Sophus::SE3d& measured_pose, const Matrix6d& R) {
                    // Innovation (6D residual twist in body frame): y = log(T_est^-1 * T_meas)
                    Vector6d innovation = (nominal_pose.inverse() * measured_pose).log();

                    // Measurement Jacobian H is Identity (6x6) because error is defined in body tangent space
                    Matrix6d H = Matrix6d::Identity();

                    // Kalman Gain: K = P * H^T * (H * P * H^T + R)^-1
                    Matrix6d S = H * P * H.transpose() + R;
                    Matrix6d K = P * H.transpose() * S.inverse();

                    // Compute optimal 6D error-state correction
                    Vector6d delta_x = K * innovation;

                    // Inject correction back onto the SE(3) manifold
                    nominal_pose = nominal_pose * Sophus::SE3d::exp(delta_x);

                    // Update covariance (Joseph form for numerical stability)
                    Matrix6d I_KH = Matrix6d::Identity() - K * H;
                    P = I_KH * P * I_KH.transpose() + K * R * K.transpose();
                }
        };

    }
}
