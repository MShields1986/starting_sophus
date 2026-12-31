#include <iostream>
#include <string>
#include <vector>
#include <Eigen/Core>
#include <sophus/se3.hpp>
#include <sophus/so3.hpp>
#include <sophus/ceres_manifold.hpp>
#include <ceres/ceres.h>

#include "starting_sophus/lib.hpp"
#include "starting_sophus/ur5.hpp"
#include "starting_sophus/eskf.hpp"

namespace starting_sophus {
    namespace lib {
        struct PointAlignmentError {
            PointAlignmentError(const Eigen::Vector3d& p_sensor, const Eigen::Vector3d& p_world)
                : p_sensor_(p_sensor), p_world_(p_world) {}

            template <typename T>
                bool operator()(const T* const pose_data, T* residuals) const {
                    // Map raw parameter pointer (7 doubles: 4 quaternion + 3 translation) to Sophus::SE3
                    Eigen::Map<const Sophus::SE3<T>> T_world_sensor(pose_data);

                    // Transform sensor point into world frame and compute residual
                    Eigen::Matrix<T, 3, 1> p_predicted = T_world_sensor * p_sensor_.cast<T>();
                    Eigen::Map<Eigen::Matrix<T, 3, 1>> error(residuals);
                    error = p_predicted - p_world_.cast<T>();

                    return true;
                }

            Eigen::Vector3d p_sensor_;
            Eigen::Vector3d p_world_;
        };

        void printPose(const std::string& label, const Sophus::SE3d& pose) {
            Eigen::Vector3d pos = pose.translation();
            // Extract Roll-Pitch-Yaw (XYZ Euler angles) in degrees
            Eigen::Vector3d rpy_deg = pose.rotationMatrix().eulerAngles(0, 1, 2) * (180.0 / M_PI);

            std::cout << "=== " << label << " ===\n";
            std::cout << "Position (x, y, z) [m]:   " << pos.transpose() << "\n";
            std::cout << "Orientation (R, P, Y) [deg]: " << rpy_deg.transpose() << "\n";
            std::cout << "4x4 Matrix:\n" << pose.matrix() << "\n\n";
        }

        void MatTest() {
            Eigen::Matrix3d R_mat = Eigen::AngleAxisd(
                    M_PI / 2,
                    Eigen::Vector3d::UnitZ()
                    ).toRotationMatrix();
            Sophus::SO3d R(R_mat);

            Eigen::Vector3d t(1.0, 2.0, 3.0);

            Sophus::SE3d T(R, t);

            std::cout << T.matrix() << std::endl;
        }

        void rigidBodyTransform() {
            // 1. Create a 90-degree rotation around the Z-axis (SO3)
            Sophus::SO3d rotation = Sophus::SO3d::rotZ(M_PI / 2.0);

            // 2. Define a translation vector (x=1, y=2, z=3)
            Eigen::Vector3d translation(1.0, 2.0, 3.0);

            // 3. Combine into a 3D rigid body transformation (SE3)
            Sophus::SE3d pose(rotation, translation);

            // 4. Transform a 3D point
            Eigen::Vector3d point(1.0, 0.0, 0.0);
            Eigen::Vector3d transformed_point = pose * point;

            std::cout << "Transformation Matrix:\n" << pose.matrix() << "\n\n";
            std::cout << "Transformed Point: " << transformed_point.transpose() << "\n\n";

            // 5. Lie Algebra: Map SE3 to its 6D tangent vector (twist) and back
            Sophus::Vector6d twist = pose.log();
            Sophus::SE3d reconstructed_pose = Sophus::SE3d::exp(twist);

            std::cout << "6D Twist (log): " << twist.transpose() << "\n";
            std::cout << "Reconstructed translation: " 
                << reconstructed_pose.translation().transpose() << "\n";
            }

        void ur5IKSolve() {
                UR5eKinematics ur5e;

                // 1. Define a realistic target joint configuration (radians)
                Eigen::Matrix<double, 6, 1> q_goal;
                q_goal << 0.5, -1.2, 1.4, -1.7, -1.57, 0.2;
                Sophus::SE3d T_target = ur5e.forwardKinematics(q_goal);

                // 2. Initial joint guess & compute the starting Cartesian pose
                Eigen::Matrix<double, 6, 1> q_sol;
                q_sol << 0.2, -0.8, 1.0, -1.2, -1.2, 0.0;
                Sophus::SE3d T_start = ur5e.forwardKinematics(q_sol);

                printPose("Start Cartesian Pose", T_start);
                printPose("Target Cartesian Pose", T_target);

                // 3. Solve IK
                bool success = ur5e.solveIK(T_target, q_sol);

                Sophus::SE3d T_reached = ur5e.forwardKinematics(q_sol);
                printPose("Reached Cartesian Pose", T_reached);

                double pos_error = (T_target.translation() - T_reached.translation()).norm();
                double rot_error = (T_target.so3().inverse() * T_reached.so3()).log().norm();

                std::cout << "Converged:         " << (success ? "Yes" : "No") << "\n";
                std::cout << "Solved Joints [rad]: " << q_sol.transpose() << "\n";
                std::cout << "Position Error:    " << pos_error << " m\n";
                std::cout << "Orientation Error: " << rot_error << " rad\n";
        }

        void pointCloudRegistration() {
            // 1. Define ground-truth robot pose in the world
            Sophus::SE3d T_true(Sophus::SO3d::rotZ(0.6) * Sophus::SO3d::rotX(-0.3),
                    Eigen::Vector3d(2.0, -1.5, 0.8));

            // 2. Generate 3D map landmarks and corresponding local sensor observations
            std::vector<Eigen::Vector3d> world_points = {
                {1.0, 0.0, 0.0},
                {0.0, 2.0, 0.5},
                {-1.0, 1.0, 1.5},
                {0.5, -1.5, 2.0}
            };

            std::vector<Eigen::Vector3d> sensor_points;
            for (const auto& p_w : world_points) {
                sensor_points.push_back(T_true.inverse() * p_w);
            }

            // 3. Initial noisy guess for the pose (identity)
            Sophus::SE3d T_est;

            // 4. Build the Ceres optimization problem
            ceres::Problem problem;

            // Tell Ceres how to perturb Sophus::SE3d on its 6D manifold (instead of naive 7D Euclidean addition)
            problem.AddParameterBlock(T_est.data(), Sophus::SE3d::num_parameters,
                    new Sophus::Manifold<Sophus::SE3>());

            for (size_t i = 0; i < world_points.size(); ++i) {
                auto* cost_function =
                    new ceres::AutoDiffCostFunction<PointAlignmentError, 3, Sophus::SE3d::num_parameters>(
                            new PointAlignmentError(sensor_points[i], world_points[i]));
                problem.AddResidualBlock(cost_function, nullptr, T_est.data());
            }

            // 5. Solve
            ceres::Solver::Options options;
            options.minimizer_progress_to_stdout = false;
            ceres::Solver::Summary summary;
            ceres::Solve(options, &problem, &summary);

            // 6. Compare estimated pose against ground truth
            double pose_error = (T_true.inverse() * T_est).log().norm();

            std::cout << "True Translation:      " << T_true.translation().transpose() << "\n";
            std::cout << "Estimated Translation: " << T_est.translation().transpose() << "\n";
            std::cout << "True Orientation:      " << T_true.so3().log().transpose() << " rad\n";
            std::cout << "Estimated Orientation: " << T_est.so3().log().transpose() << " rad\n";
            std::cout << "6D Manifold Error:     " << pose_error << "\n";
        }

        void eskf() {
            PoseESKF eskf;

            // Process noise (odometry/IMU drift) & measurement noise (camera/LiDAR localization)
            Matrix6d Q = Matrix6d::Identity() * 0.02;
            Matrix6d R = Matrix6d::Identity() * 0.005;

            // Ground truth motion: moving forward at 1.0 m/s in X and yawing at 0.5 rad/s around Z
            Vector6d true_twist;
            true_twist << 1.0, 0.0, 0.0,  0.0, 0.0, 0.5;

            // Noisy odometry input (biased forward speed and yaw rate)
            Vector6d noisy_odom;
            noisy_odom << 1.15, 0.02, 0.0,  0.0, 0.0, 0.62;

            Sophus::SE3d T_true;
            double dt = 0.1;

            // Simulate 10 steps (1 second)
            for (int step = 1; step <= 10; ++step) {
                T_true = T_true * Sophus::SE3d::exp(true_twist * dt);

                // Predict every 0.1s using noisy odometry
                eskf.predict(noisy_odom, Q, dt);

                // Every 5 steps (0.5s), an external sensor provides a pose fix
                if (step % 5 == 0) {
                    eskf.update(T_true, R);
                    std::cout << "[Step " << step << " - Sensor Update Applied]\n";
                }

                double pos_err = (T_true.translation() - eskf.nominal_pose.translation()).norm();
                std::cout << "Step " << step
                    << " | Est Pos: " << eskf.nominal_pose.translation().transpose()
                    << " | Error: " << pos_err << " m\n";
            }
        }

    }
}
