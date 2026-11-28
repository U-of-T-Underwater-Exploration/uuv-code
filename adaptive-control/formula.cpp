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

Matrix6d Formula::calc_M_A(Vector3d C_A, double water_density, double volume){
    
}

Vector6d Formula::calc_C_mu(double mass, double Ix, double Iy, double Iz, const Vector6d& nu){
    Matrix6d C = calc_C_RB(mass, Ix, Iy, Iz, nu);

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
