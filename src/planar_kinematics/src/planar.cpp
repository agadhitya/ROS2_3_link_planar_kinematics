#include "planar_kinematics/planar.hpp"
#include <algorithm>
#include <iostream>
#include <eigen3/Eigen/Dense>
#include <cmath>

Planar3Link::Planar3Link(double L1, double L2, double L3) : L1_(L1), L2_(L2), L3_(L3) {}
double Planar3Link::getL1() const { return L1_; }
void Planar3Link::setL1(double L1) { L1_ = L1; }
double Planar3Link::getL2() const { return L2_; }
void Planar3Link::setL2(double L2) { L2_ = L2; }
double Planar3Link::getL3() const { return L3_; }
void Planar3Link::setL3(double L3) { L3_ = L3; }

Pose2D Planar3Link::forwardKin(const JointAngles &theta) const
{
    double t1 = theta(0);
    double t12 = theta(0) + theta(1);
    double t123 = t12 + theta(2);

    double x = L1_ * cos(t1) + L2_ * cos(t12) + L3_ * cos(t123);
    double y = L1_ * sin(t1) + L2_ * sin(t12) + L3_ * sin(t123);
    return {x, y, util::wrapToPi(t123)};
}

bool Planar3Link::inverseKinAnalytic(const Pose2D &target,
                                     std::vector<JointAngles> &sol_angles,
                                     double /*eps*/) const
{
    sol_angles.clear();
    double cw = target.x - L3_ * cos(target.phi);
    double sw = target.y - L3_ * sin(target.phi);
    double r2 = cw * cw + sw * sw;
    double r = sqrt(r2);

    if (r < std::fabs(L1_ - L2_) - 1e-12 || r > L1_ + L2_ + 1e-12)
        return false;

    double c2 = (r2 - L1_ * L1_ - L2_ * L2_) / (2 * L1_ * L2_);
    c2 = std::max(-1.0, std::min(1.0, c2));

    double s2p = sqrt(std::max(0.0, 1 - c2 * c2));
    double s2n = -s2p;

    auto addSolution = [&](double s2)
    {
        double t2 = atan2(s2, c2);
        double k1 = L1_ + L2_ * c2;
        double k2 = L2_ * s2;
        double t1 = atan2(sw, cw) - atan2(k2, k1);
        double t3 = util::wrapToPi(target.phi - t1 - t2);

        JointAngles sol;
        sol << util::wrapToPi(t1), util::wrapToPi(t2), t3;
        sol_angles.push_back(sol);
    };

    addSolution(s2p);
    if (!util::nearlyEqual(s2p, s2n, 1e-15))
        addSolution(s2n);

    return !sol_angles.empty();
}


std::pair<bool, Planar3Link::JointAngles>
Planar3Link::inverseKinNumerical(const Pose2D &target, JointAngles th,
                                 double lambda,    // damping factor
                                 int max_iters,    // max iterations
                                 double tol) const // tolerance for convergence
{
    for (int it = 0; it < max_iters; ++it)
    {
        // Compute current pose from current joint guess
        Pose2D cur = forwardKin(th);

        // Error in x, y, phi
        Eigen::Vector3d evec;
        evec << target.x - cur.x,
            target.y - cur.y,
            util::wrapToPi(target.phi - cur.phi);

        // Exit if err is below tol
        if (evec.norm() < tol)
            return {true, th};

        // Jacobian
        double t1 = th(0);
        double t12 = th(0) + th(1);
        double t123 = t12 + th(2);

        double s1 = sin(t1), c1 = cos(t1);
        double s12 = sin(t12), c12 = cos(t12);
        double s123 = sin(t123), c123 = cos(t123);

        Eigen::Matrix3d J;
        J(0, 0) = -L1_ * s1 - L2_ * s12 - L3_ * s123;
        J(0, 1) = -L2_ * s12 - L3_ * s123;
        J(0, 2) = -L3_ * s123;
        J(1, 0) = L1_ * c1 + L2_ * c12 + L3_ * c123;
        J(1, 1) = L2_ * c12 + L3_ * c123;
        J(1, 2) = L3_ * c123;
        J(2, 0) = 1;
        J(2, 1) = 1;
        J(2, 2) = 1;

        // Build LM system (JTJ + λ² I) dθ = Jᵀ e
        Eigen::Matrix3d JTJ = J.transpose() * J;
        Eigen::Vector3d JTe = J.transpose() * evec;

        // Damping to avoid singularities
        JTJ += lambda * lambda * Eigen::Matrix3d::Identity();

        Eigen::Vector3d dth = JTJ.ldlt().solve(JTe);

        // Update angles
        th = th + dth;
        th(0) = util::wrapToPi(th(0));
        th(1) = util::wrapToPi(th(1));
        th(2) = util::wrapToPi(th(2));
    }

    // Failed to converge within max_iters
    return {false, th};
}
