#pragma once

#include <blasfeo_d_aux.h>
#include <blasfeo_d_aux_ext_dep.h>
#include <hpipm_d_dense_qp.h>
#include <hpipm_d_dense_qp_dim.h>
#include <hpipm_d_dense_qp_ipm.h>
#include <hpipm_d_dense_qp_sol.h>
#include <hpipm_d_dense_qp_utils.h>
#include <hpipm_timing.h>

#include <Eigen/Dense>
#include <iostream>

using namespace Eigen;
using namespace std;

class Solver
{
public:
    Solver();
    ~Solver();

    void solve(const MatrixXd& H, const VectorXd& g, const MatrixXd& S, const MatrixXd& T, const VectorXd& x0);

    VectorXd getSolution();
    void setParams(const double max_steering,
                   const double max_delta_steering,
                   const int n_states,
                   const int n_horizon,
                   const int n_controls,
                   const bool verbose);
    void fillBounds();
    void translateMatrixToArray(const MatrixXd& matrix, double* array);
    void translateVectorToArray(const VectorXd& vector, double* array);
    void translateArraytoVector(VectorXd& vector, double* array);

private:
    double max_steering_, max_delta_steering_;
    int n_states_, n_horizon_, n_controls_;
    int nv_, ne_, nb_, ng_, nsb_, nsg_;
    bool verbose_;

    MatrixXd H_, S_, T_;
    VectorXd g_, x0_, lg_, ug_, lg_mask_, ug_mask_, lb_, ub_, delta_u_opt_;
};