#ifndef FORMULA_H
#define FORMULA_H

#include <Eigen/Dense>

class Formula {
    public:
        using Matrix6d = Eigen::Matrix<double, 6, 6>;
        using Vector6d = Eigen::Matrix<double, 6, 1>;
        using Vector3d = Eigen::Matrix<double, 3, 1>;

        Matrix6d M_RB = Matrix6d::Zero();
        Matrix6d C_RB = Matrix6d::Zero();
        Matrix6d D_RB = Matrix6d::Zero();
        Vector6d g = Vector6d::Zero();
        double water_density = 0.0;

        /*Matrix6d calc_M(double mass, double Ix, double Iy, double Iz);
        // BODY origin at CG, principal inertia axes, no added mass.
    // nu = [u, v, w, p, q, r], angular rates in rad/s.

    Matrix6d calc_C(double mass, double Ix, double Iy, double Iz, const Vector6d& nu);
    // Nonnegative damping coefficients in [u, v, w, p, q, r] order.
    // Rotational coefficients must describe moments, not translational drag.
    
    Matrix6d calc_D(const Vector6d& nu, const Vector6d& d_linear,
                    const Vector6d& d_quadratic);
    
    Vector6d calc_C_mu(double mass, double Ix, double Iy, double Iz, const Vector6d& nu, const Matrix6d& M_A = Matrix6d::Zero());
    Vector6d calc_D_mu(const Vector6d& nu, const Vector6d& d_linear,
                       const Vector6d& d_quadratic);

    // Remaining team interfaces: declarations only, not implemented yet.
    Vector6d calc_g(double W, double B, double theta, double fi, double g[3], double b[3]);
    double calc_I(double mass, double dir1, double dir2);
    double calc_M_mu_dot();
    double calc_g();*/

        Matrix6d calc_M_RB(double mass, double Ix, double Iy, double Iz);
        Matrix6d calc_M_A(Vector3d C_A, double water_density, double volume);
        Matrix6d calc_M();
    

        Matrix6d calc_C_RB(double mass, double Ix, double Iy, double Iz, const Vector6d& nu);
        // M_A: finite symmetric 6x6 added-mass matrix, not signed derivatives.
        // Assumes no current; use the same BODY axes and origin as calc_C_RB.
        Matrix6d calc_C_A(const Matrix6d& M_A, const Vector6d& nu);
        Matrix6d calc_C(double mass, double Ix, double Iy, double Iz, const Vector6d& nu, const Matrix6d& M_A);

        // Diagonal damping; coefficients ordered as [u,v,w,p,q,r] and nonnegative.
        Matrix6d calc_D_RB(const Vector6d& nu, const Vector6d& d_linear, const Vector6d& d_quadratic);
        Matrix6d calc_D_A(double C_A, double water_density, double volume);//need to change input fefinitions
        Matrix6d calc_D(const Vector6d& nu, const Vector6d& d_linear, const Vector6d& d_quadratic);
        Vector6d calc_D_mu(const Vector6d& nu, const Vector6d& d_linear, const Vector6d& d_quadratic);

        Vector6d calc_g(double W, double B, double theta, double fi, double G[3], double b[3]);


        Vector6d calc_C_mu(double mass, double Ix, double Iy, double Iz, const Vector6d& nu, const Matrix6d& M_A = Matrix6d::Zero());
};

#endif
