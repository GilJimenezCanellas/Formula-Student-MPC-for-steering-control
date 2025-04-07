#include "utils/solver.hh"
#include <iostream>

Solver::Solver() {}

Solver::~Solver() {}

void Solver::setParams(double max_steering, double max_delta_steering, 
                        int n_states, int n_horizon, int n_controls) {
    max_steering_ = max_steering;
    max_delta_steering_ = max_delta_steering;
    n_states_ = n_states;
    n_horizon_ = n_horizon;
    n_controls_ = n_controls;

    vl_.resize(n_horizon_ * n_states_);
    vu_.resize(n_horizon_ * n_states_);
    dl_.resize(n_horizon_);
    du_.resize(n_horizon_);
    C_.resize(n_horizon_ * n_states_, n_horizon_);
    delta_u_opt_.resize(n_horizon_);

    nv_ = n_horizon_; // Number of variables
    ne_ = 0;          // Number of equality constraints
    nb_ = n_horizon_; // Number of box constraints
    ng_ = n_horizon_; // Number of general constraints
    nsb_ = 0;         // Number of soft box constraints
    nsg_ = 0;         // Number of soft general constraints
}

void Solver::solve(const MatrixXd& H, const VectorXd& g, const MatrixXd& S, 
                   const MatrixXd& T, const VectorXd& x0) {
    H_ = H;
    g_ = g;
    S_ = S;
    T_ = T;
    x0_ = x0;
    cout << "H: " << H_ << endl;
    cout << "g: " << g_ << endl;
    double *H_pointer = new double[n_horizon_ * n_horizon_];
    double *g_pointer = new double[n_horizon_];
    double *C_pointer = new double[n_horizon_ * n_states_ * n_horizon_];
    double *vl_pointer = new double[n_horizon_ * n_states_];
    double *vu_pointer = new double[n_horizon_ * n_states_];
    double *dl_pointer = new double[n_horizon_];
    double *du_pointer = new double[n_horizon_];
	cout << "pointers created" << endl;
    fillBounds();
    fillJandC();
    cout << "bounds and C filled" << endl;
    translateMatrixToArray(H_, H_pointer);
    translateVectorToArray(g_, g_pointer);
    translateMatrixToArray(C_, C_pointer);
    translateVectorToArray(vl_, vl_pointer);
    translateVectorToArray(vu_, vu_pointer);
    translateVectorToArray(dl_, dl_pointer);
    translateVectorToArray(du_, du_pointer);
    cout << "arrays translated" << endl;
	cout << "H[0] = " << H_pointer[0] << endl;
	cout << "H[1] = " << H_pointer[1] << endl;
    cout << "g[0] = " << g_pointer[0] << endl;
    cout << "g[1] = " << g_pointer[1] << endl;
    int hpipm_status;
	int rep, nrep=10;
	hpipm_timer timer;
    
    hpipm_size_t dim_size = d_dense_qp_dim_memsize();
    void *dim_mem = malloc(dim_size);
    struct d_dense_qp_dim dim;
    d_dense_qp_dim_create(&dim, dim_mem);
    d_dense_qp_dim_set_all(nv_, ne_, nb_, ng_, nsb_, nsg_, &dim);
	cout << "dim created" << endl;
    hpipm_size_t qp_size = d_dense_qp_memsize(&dim);
	void *qp_mem = malloc(qp_size);
	struct d_dense_qp qp;
	d_dense_qp_create(&dim, &qp, qp_mem);
    d_dense_qp_set_H(H_pointer, &qp);
	d_dense_qp_set_g(g_pointer, &qp);
	// d_dense_qp_set_ub(du_pointer, &qp);
	// d_dense_qp_set_lb(du_pointer, &qp);
	// d_dense_qp_set_ub_mask(vu_mask, &qp);
	// d_dense_qp_set_lb_mask(vl_mask, &qp);
    // d_dense_qp_set_C(C_pointer, &qp);
	// d_dense_qp_set_ug(vu_pointer, &qp);
	// d_dense_qp_set_lg(vl_pointer, &qp);
	// d_dense_qp_set_ug_mask(ug_mask, &qp);
	// d_dense_qp_set_lg_mask(lg_mask, &qp);

    hpipm_size_t qp_sol_size = d_dense_qp_sol_memsize(&dim);
	void *qp_sol_mem = malloc(qp_sol_size);
    struct d_dense_qp_sol qp_sol;
	d_dense_qp_sol_create(&dim, &qp_sol, qp_sol_mem);

    hpipm_size_t ipm_arg_size = d_dense_qp_ipm_arg_memsize(&dim);
	void *ipm_arg_mem = malloc(ipm_arg_size);
	struct d_dense_qp_ipm_arg arg;
	d_dense_qp_ipm_arg_create(&dim, &arg, ipm_arg_mem);

    enum hpipm_mode mode = BALANCE;
    d_dense_qp_ipm_arg_set_default(mode, &arg);

    double d_tol_stat = 1e-6;
	double d_tol_eq = 1e-6;
	double d_tol_ineq = 1e-6;
	double d_tol_comp = 1e-6;
	int d_iter_max = 200;
	double d_mu0 = 1e1;
	int d_comp_res_exit = 1;
	int kkt_fact_alg = 1;
	int remove_lin_dep_eq = 0;
	double lam_min = 1e-16;
	double t_min = 1e-16;
	double tau_min = 1e-16;
	int compute_obj = 1;
//	int t_lam_min = 2;

	d_dense_qp_ipm_arg_set_tol_stat(&d_tol_stat, &arg);
	d_dense_qp_ipm_arg_set_tol_eq(&d_tol_eq, &arg);
	d_dense_qp_ipm_arg_set_tol_ineq(&d_tol_ineq, &arg);
	d_dense_qp_ipm_arg_set_tol_comp(&d_tol_comp, &arg);
	d_dense_qp_ipm_arg_set_iter_max(&d_iter_max, &arg);
	d_dense_qp_ipm_arg_set_mu0(&d_mu0, &arg);
	d_dense_qp_ipm_arg_set_comp_res_exit(&d_comp_res_exit, &arg);
	d_dense_qp_ipm_arg_set_kkt_fact_alg(&kkt_fact_alg, &arg);
	d_dense_qp_ipm_arg_set_remove_lin_dep_eq(&remove_lin_dep_eq, &arg);
	d_dense_qp_ipm_arg_set_lam_min(&lam_min, &arg);
	d_dense_qp_ipm_arg_set_t_min(&t_min, &arg);
//	d_dense_qp_ipm_arg_set_tau_min(&tau_min, &arg);
	d_dense_qp_ipm_arg_set_compute_obj(&compute_obj, &arg);
//	d_dense_qp_ipm_arg_set_t_lam_min(&t_lam_min, &arg);

    hpipm_size_t ipm_size = d_dense_qp_ipm_ws_memsize(&dim, &arg);
	void *ipm_mem = malloc(ipm_size);
    if (ipm_mem == NULL) {
        cout << "Memory allocation failed for ipm_mem!" << endl;
        return; // or handle error as appropriate
    }
	struct d_dense_qp_ipm_ws workspace;
	d_dense_qp_ipm_ws_create(&dim, &arg, &workspace, ipm_mem);
	cout << "ipm created" << endl;
    hpipm_tic(&timer);
	for(rep=0; rep<nrep; rep++)
	{
		// call solver
		d_dense_qp_ipm_solve(&qp, &qp_sol, &arg, &workspace);
		d_dense_qp_ipm_get_status(&workspace, &hpipm_status);
	}
	double time_ipm = hpipm_toc(&timer) / nrep;

    printf("\nHPIPM returned with flag %i.\n", hpipm_status);
    if(hpipm_status == 0)
	{
        printf("\n -> QP solved!\n");
	}
	else if(hpipm_status==1)
	{
        printf("\n -> Solver failed! Maximum number of iterations reached\n");
	}
	else if(hpipm_status==2)
	{
        printf("\n -> Solver failed! Minimum step lenght reached\n");
	}
	else if(hpipm_status==3)
	{
        printf("\n -> Solver failed! NaN in computations\n");
	}
	else
	{
        printf("\n -> Solver failed! Unknown return flag\n");
	}
    printf("\nAverage solution time over %i runs: %e [s]\n", nrep, time_ipm);
	printf("\n\n");

    double *v = new double[nv_];
    
	printf("\nv = \n");
	d_dense_qp_sol_get_v(&qp_sol, v);
	d_print_mat(1, nv_, v, 1);
	
    d_dense_qp_sol_print(&dim, &qp_sol);

    int iter; d_dense_qp_ipm_get_iter(&workspace, &iter);
	double res_stat; d_dense_qp_ipm_get_max_res_stat(&workspace, &res_stat);
	double res_eq; d_dense_qp_ipm_get_max_res_eq(&workspace, &res_eq);
	double res_ineq; d_dense_qp_ipm_get_max_res_ineq(&workspace, &res_ineq);
	double res_comp; d_dense_qp_ipm_get_max_res_comp(&workspace, &res_comp);
	double *stat; d_dense_qp_ipm_get_stat(&workspace, &stat);
	int stat_m; d_dense_qp_ipm_get_stat_m(&workspace, &stat_m);

    printf("\nipm return = %d\n", hpipm_status);
	printf("\nipm residuals max: res_g = %e, res_b = %e, res_d = %e, res_m = %e\n", res_stat, res_eq, res_ineq, res_comp);
	printf("\nipm iter = %d\n", iter);
	printf("\nalpha_aff\tmu_aff\t\tsigma\t\talpha_prim\talpha_dual\tmu\t\tres_stat\tres_eq\t\tres_ineq\tres_comp\tdual_gap\tobj\t\tlq fact\t\titref pred\titref corr\tlin res stat\tlin res eq\tlin res ineq\tlin res comp\n");
	d_print_exp_tran_mat(stat_m, iter+1, stat, stat_m);
	printf("\ndense ipm time = %e [s]\n\n", time_ipm);

    translateArraytoVector(delta_u_opt_, v);
    cout << "v[0] = " << v[0] << endl;
    cout << "v[1] = " << v[1] << endl;
    cout << "delta_u_opt_[0] = " << delta_u_opt_[0] << endl;
    cout << "delta_u_opt_[1] = " << delta_u_opt_[1] << endl;

    free(dim_mem);
    free(qp_mem);
	free(qp_sol_mem);
	free(ipm_arg_mem);
	free(ipm_mem);
	free(v);    

    delete[] H_pointer;
    delete[] g_pointer;
    delete[] C_pointer;
    delete[] vl_pointer;
    delete[] vu_pointer;
    delete[] dl_pointer;
    delete[] du_pointer;
}

VectorXd Solver::getSolution() {
    return delta_u_opt_;
}

void Solver::fillBounds() {
    VectorXd X_max(n_horizon_ * n_states_);

    for (int i = 0; i < n_horizon_; ++i) {
        // Fill states constraints
        X_max[n_states_ * i] = numeric_limits<double>::infinity();
        X_max[n_states_ * i + 1] = numeric_limits<double>::infinity();
        X_max[n_states_ * i + 2] = numeric_limits<double>::infinity();
        X_max[n_states_ * i + 3] = numeric_limits<double>::infinity();
        X_max[n_states_ * i + 4] = max_steering_;

        // Fill controls constraints
        du_[i] = max_delta_steering_;
        dl_[i] = -max_delta_steering_;
    }
    vu_ = X_max - T_ * x0_;
    vl_ = - X_max - T_ * x0_; // x_min = - x_max
}

void Solver::fillJandC() {
    C_ = S_;
    // C_ = MatrixXd::Identity(n_horizon_, n_horizon_);
}

// raw-major order
// void Solver::translateMatrixToArray(const MatrixXd& eigen_matrix, double* array) {
//     for (int i = 0; i < eigen_matrix.rows(); ++i) {
//         for (int j = 0; j < eigen_matrix.cols(); ++j) {
//             array[i + j * eigen_matrix.rows()] = eigen_matrix(i, j);
//         }
//     }
// }

void Solver::translateMatrixToArray(const MatrixXd& eigen_matrix, double* array) {
    for (int i = 0; i < eigen_matrix.rows(); ++i) {
        for (int j = 0; j < eigen_matrix.cols(); ++j) {
            array[j + i * eigen_matrix.cols()] = eigen_matrix(i, j);
        }
    }
}

void Solver::translateVectorToArray(const VectorXd& eigen_vector, double* array) {
    for (int i = 0; i < eigen_vector.size(); ++i) {
        array[i] = eigen_vector[i];
    }
}

void Solver::translateArraytoVector(VectorXd& delta_u_opt_, double* array) {
    for (int i = 0; i < n_horizon_; ++i) {
        delta_u_opt_[i] = array[i];
    }
}