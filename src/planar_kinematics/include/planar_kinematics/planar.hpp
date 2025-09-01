#pragma once
#include <vector>
#include <utility>
#include <cmath>
#include <limits>
#include <eigen3/Eigen/Dense>

// struct to hold the pose of End Effector
struct Pose2D
{
    double x{0.0};
    double y{0.0};
    double phi{0.0};
};

namespace util
{
    inline double wrapToPi(double a)
    {
        while (a > M_PI)
            a -= 2.0 * M_PI;
        while (a < -M_PI)
            a += 2.0 * M_PI;
        return a;
    }
    inline bool nearlyEqual(double a, double b, double eps)
    {
        return std::fabs(a - b) <= eps;
    }
}

class Planar3Link
{
public:
    using JointAngles = Eigen::Vector3d;

    Planar3Link(double L1 = 0.3, double L2 = 0.3, double L3 = 0.1);

    // General getter and setter for link lengths
    double getL1() const;
    void setL1(double L1);
    double getL2() const;
    void setL2(double L2);
    double getL3() const;
    void setL3(double L3);

    // Forward Kinematics
    Pose2D forwardKin(const JointAngles &theta) const;

    // Analytical IK which computes the wrist parameters and computes IK with elbow up or down solution.
    // page 29: https://slama.dev/assets/robotics-1/slides/05_inverse_kinematics.pdf
    bool inverseKinAnalytic(const Pose2D &target,
                            std::vector<JointAngles> &sol_angles,
                            double eps = 1e-10) const;

    // Numerical Inverse Kinematics for a 3-link planar arm
    // Uses a damped least-squares approach (Levenberg–Marquardt style)
    // to iteratively solve for joint angles that achieve a desired end-effector pose.
    std::pair<bool, JointAngles> inverseKinNumerical(const Pose2D &target,
                                                     JointAngles initial,
                                                     double lambda = 1e-3,
                                                     int max_iters = 200,
                                                     double tol = 1e-9) const;

private:
    double L1_, L2_, L3_;
};
