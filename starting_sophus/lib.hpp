#pragma once

#include <string>
#include <sophus/se3.hpp>

namespace starting_sophus {
    namespace lib {
        void printPose(const std::string& label, const Sophus::SE3d& pose);
        void MatTest();
        void rigidBodyTransform();
        void ur5IKSolve();
        void pointCloudRegistration();
        void eskf();
    }
}
