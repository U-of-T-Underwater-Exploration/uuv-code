#include "formula.hpp"  // Formula declarations and Eigen matrix/vector types.
#include <cmath>        // std::abs, std::isfinite for later calculations.
#include <stdexcept>    // std::invalid_argument for later input checks.

namespace {

Eigen::Matrix3d skew(const Eigen::Vector3d& a)
{
    Eigen::Matrix3d S;

    S <<  0.0,   -a.z(),  a.y(),
          a.z(),  0.0,   -a.x(),
         -a.y(),  a.x(),  0.0;

    return S;
}


} // namespace

Formula::Matrix6d Formula::calc_C(
    double mass,
    double Ix,
    double Iy,
    double Iz,
    const Vector6d& nu)
{
    Matrix6d C = Matrix6d::Zero();

    Eigen::Vector3d v_body = nu.head<3>();
    Eigen::Vector3d omega  = nu.tail<3>();

    
    Eigen::Vector3d momentum = mass * v_body;

    
    Eigen::Matrix3d I = Eigen::Matrix3d::Zero();
    I(0, 0) = Ix;
    I(1, 1) = Iy;
    I(2, 2) = Iz;

    Eigen::Vector3d angular_momentum = I * omega;

    
    C.topRightCorner<3, 3>() = -skew(momentum);
    C.bottomLeftCorner<3, 3>() = -skew(momentum);
    C.bottomRightCorner<3, 3>() = -skew(angular_momentum);

    C_RB = C;
    return C;
}
Formula::Vector6d Formula::calc_C_mu(
    double mass,
    double Ix,
    double Iy,
    double Iz,
    const Vector6d& nu)
{
    Matrix6d C = calc_C(mass, Ix, Iy, Iz, nu);

    Vector6d cv = C * nu;

    return cv;
}

