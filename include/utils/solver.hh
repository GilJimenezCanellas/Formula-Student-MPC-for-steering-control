#pragma once

#include <Eigen/Dense> 
#include <iostream>

#include <blasfeo_d_aux.h>
#include <blasfeo_d_aux_ext_dep.h>

#include <hpipm_d_dense_qp_ipm.h>
#include <hpipm_d_dense_qp_dim.h>
#include <hpipm_d_dense_qp.h>
#include <hpipm_d_dense_qp_sol.h>
#include <hpipm_d_dense_qp_utils.h>
#include <hpipm_timing.h>

using namespace Eigen;
using namespace std;

class Solver {
public:
    Solver();
    ~Solver();

    void solve(const MatrixXd& H, const VectorXd& g, const MatrixXd& S, 
               const MatrixXd& T, const VectorXd& x0);

    VectorXd getSolution();
    void setParams(double max_steering, double max_delta_steering, int n_states, 
        int n_horizon, int n_controls);
    void fillBounds();
    void fillJandC();
    void translateMatrixToArray(const MatrixXd& matrix, double* array);
    void translateVectorToArray(const VectorXd& vector, double* array);
    void translateArraytoVector(VectorXd& vector, double* array);

private:
    double max_steering_, max_delta_steering_;
    int n_states_, n_horizon_, n_controls_;
    int nv_, ne_, nb_, ng_, nsb_, nsg_;

    MatrixXd H_, S_, T_, C_;
    VectorXd g_, x0_, vl_, vu_, dl_, du_, delta_u_opt_;
};