#include "formula.h"  // Formula declarations and Eigen matrix/vector types.
#include <cmath>        // std::abs, std::isfinite for later calculations.
#include <stdexcept>    // std::invalid_argument for later input checks.
#define fps 50;
#include <Eigen/Dense>
#include <iostream>
using namespace std;
using namespace Eigen;
using Matrix6d = Matrix <double, 6, 6>;
using Vector6d = Matrix <double, 6, 1>;
using Vector3d = Matrix <double, 3, 1>;
namespace {

Eigen::Matrix3d skew(const Eigen::Vector3d& a){
    Eigen::Matrix3d S;

    S <<  0.0,   -a.z(),  a.y(),
          a.z(),  0.0,   -a.x(),
         -a.y(),  a.x(),  0.0;

    return S;
}


} // namespace

Matrix6d Formula::calc_M_RB(double mass, double Ix, double Iy, double Iz){
    Matrix6d M_RB;
    M_RB.setZero();
    M_RB(0, 0) = mass;
    M_RB(1, 1) = mass;
    M_RB(2, 2) = mass;
    M_RB(3, 3) = Ix;
    M_RB(4, 4) = Iy;
    M_RB(5, 5) = Iz;
    return M_RB;
}

Matrix6d Formula::calc_C_RB(double mass, double Ix, double Iy, double Iz, const Vector6d& nu){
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

// Added-mass Coriolis matrix built from the generalized fluid momentum.
Matrix6d Formula::calc_C_A(const Matrix6d& M_A, const Vector6d& nu){
    if (!M_A.allFinite() || !M_A.isApprox(M_A.transpose(), 1e-10) || !nu.allFinite()) {
        throw std::invalid_argument("calc_C_A: finite symmetric M_A and finite velocity required");
    }

    Vector6d added_momentum = M_A * nu;
    Eigen::Vector3d momentum = added_momentum.head<3>();
    Eigen::Vector3d angular_momentum = added_momentum.tail<3>();
    Matrix6d C_A = Matrix6d::Zero();
    C_A.topRightCorner<3, 3>() = -skew(momentum);
    C_A.bottomLeftCorner<3, 3>() = -skew(momentum);
    C_A.bottomRightCorner<3, 3>() = -skew(angular_momentum);
    return C_A;
}

Matrix6d Formula::calc_C(double mass, double Ix, double Iy, double Iz,
                       const Vector6d& nu, const Matrix6d& M_A){
    if (!std::isfinite(mass) || !std::isfinite(Ix) || !std::isfinite(Iy) ||
        !std::isfinite(Iz) || mass <= 0.0 || Ix <= 0.0 || Iy <= 0.0 || Iz <= 0.0) {
        throw std::invalid_argument("calc_C: positive finite mass and inertias required");
    }
    Matrix6d added_C = calc_C_A(M_A, nu);
    Matrix6d rigid_C = calc_C_RB(mass, Ix, Iy, Iz, nu);
    return rigid_C + added_C;
}
Matrix6d Formula::calc_M_A(Vector3d C_A, double water_density, double volume){
    
}

Vector6d Formula::calc_C_mu(double mass, double Ix, double Iy, double Iz, const Vector6d& nu, const Matrix6d& M_A){
    Matrix6d C = calc_C(mass, Ix, Iy, Iz, nu, M_A);

    Vector6d cv = C * nu;

    return cv;
}

Vector6d Formula::calc_g(double W, double B, double theta, double fi, double G[3], double b[3]){
    //G[3] = {gx, gy, gz}; b[3] = {bx, by, bz}; 
    Vector6d g;
    g.setZero();
    g(0, 0) = (W - B) * sin(theta);
    g(1, 0) = -(W - B) * cos(theta) * sin(fi);
    g(2, 0) = -(W - B) * cos(theta) * cos(fi);
    g(3, 0) = -(G[1] * W - b[1] * B) * cos(theta) * cos(fi) + (G[2] * W - b[2] * B) * cos(theta) * sin(fi);
    g(4, 0) = (G[2] * W - b[2] * B) * sin(theta) + (G[0] * W - b[0] * B) *cos(theta) * cos(fi);
    g(5, 0) = -(G[0] * W - b[0] * B) * cos(theta) * sin(fi) - (G[1] * W - b[1] * B) * sin(theta);
    return g;
}

// Diagonal linear + quadratic hydrodynamic damping, without added-mass terms.
// Rotational entries use moment damping coefficients, not translational drag.
Matrix6d Formula::calc_D_RB(const Vector6d& nu, const Vector6d& d_linear,
                          const Vector6d& d_quadratic){
    if (!nu.allFinite() || !d_linear.allFinite() || !d_quadratic.allFinite() ||
        (d_linear.array() < 0.0).any() || (d_quadratic.array() < 0.0).any()) {
        throw std::invalid_argument("calc_D: finite velocity and nonnegative finite coefficients required");
    }

    Matrix6d D = Matrix6d::Zero();
    for (int i = 0; i < 6; ++i) {
        D(i, i) = d_linear(i) + d_quadratic(i) * std::abs(nu(i));
    }

    D_RB = D;
    return D;
}

Matrix6d Formula::calc_D(const Vector6d& nu, const Vector6d& d_linear,
                       const Vector6d& d_quadratic){
    return calc_D_RB(nu, d_linear, d_quadratic);
}

Vector6d Formula::calc_D_mu(const Vector6d& nu, const Vector6d& d_linear,
                          const Vector6d& d_quadratic){
    Matrix6d D = calc_D(nu, d_linear, d_quadratic);
    Vector6d dv = D * nu;
    return dv;
}
