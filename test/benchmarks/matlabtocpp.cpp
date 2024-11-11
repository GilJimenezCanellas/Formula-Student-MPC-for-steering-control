#include <iostream>
#include <vector>
#include <Eigen/Dense>
#include <unsupported/Eigen/MatrixFunctions>
#include <chrono>

using namespace Eigen;
using namespace std;

int main() {
    // Define the parameters
    int n_states = 5;
    int n_horizon = 60;
    double vx = 10.0;
    double C_r = -34348.0, C_f = -29584.0;
    double m = 205.0;
    double lf = 0.708, lr = 0.822;
    double Iz = 188.0; 
    double Ts = 0.025; 
    double q_lat = 2.0, q_vy = 0.0, q_phi = 0.1, q_r = 0.0, q_delta = 0.0;
    double r_delta = 0.5;
    double p_lat = 100.0, p_vy = 0.0, p_phi = 100.0, p_r = 0.0, p_delta = 0.0;

    double x0_y = 0.01075; 
    double x0_vy = 4.39937e-05;
    double x0_phi = 0.0162347;
    double x0_r = 7.96719e-05;
    double x0_delta = 6.39846e-05;

    double x_ref_y = 0.0;
    double x_ref_vy = 0.0;
    double x_ref_phi = 0.0;
    double x_ref_r = 0.0;
    double x_ref_delta = 0.0;

    // Initialize matrices and vectors with zeros
    MatrixXd A = MatrixXd::Zero(n_states, n_states);
    VectorXd b = VectorXd::Zero(n_states);
    MatrixXd C = MatrixXd::Zero(n_states, n_states);
    VectorXd D = VectorXd::Zero(n_states);
    MatrixXd T = MatrixXd::Zero(n_states * n_horizon, n_states);
    MatrixXd S = MatrixXd::Zero(n_states * n_horizon, n_horizon);
    MatrixXd H = MatrixXd::Zero(n_horizon, n_horizon);
    VectorXd g = VectorXd::Zero(n_horizon);

    // Measure time for printing matrices
    auto start = chrono::high_resolution_clock::now();
    auto start_total = chrono::high_resolution_clock::now();

    // Define matrix A
    A << 0, 1, vx, 0, 0,
         0, (C_f + C_r) / (m * vx), 0, ((lf * C_f - lr * C_r) / (m * vx)) - vx, -C_f / m,
         0, 0, 0, 1, 0,
         0, (lf * C_f - lr * C_r) / (Iz * vx), 0, (lf * lf * C_f + lr * lr * C_r) / (Iz * vx), -lf * C_f / Iz,
         0, 0, 0, 0, 1;

    // Define vector b
    b << 0,
         -C_f / m,
         0,
         -lf * C_f / Iz,
         1;

    auto end = chrono::high_resolution_clock::now();
    // cout << "Matrix A:\n" << A << "\n\n";
    // cout << "Vector b:\n" << b << "\n\n";
    chrono::duration<double> elapsed = end - start;
    cout << "Time taken to construct matrices A and B: " << elapsed.count()*1000 << " miliseconds\n\n";
    start = chrono::high_resolution_clock::now();

    // C = MatrixXd::Identity(n_states, n_states) + A * Ts;
    // D = b * Ts;

    // Matrix exponentials to discretize
    MatrixXd A_discrete = (A * Ts).exp();
    C = A_discrete;
    MatrixXd I = MatrixXd::Identity(n_states, n_states);
    D = (A_discrete - I) * A.ldlt().solve(b);

    // cout << "Updated Matrix C:\n" << C << "\n\n";
    // cout << "Updated Matrix D:\n" << D << "\n\n";
    end = chrono::high_resolution_clock::now();
    elapsed = end - start;
    cout << "Time taken to output updated matrices C and D: " << elapsed.count()*1000 << " miliseconds\n\n";
    start = chrono::high_resolution_clock::now();

    // Build S and T matrices
    vector<MatrixXd> C_powers(n_horizon + 1);
    C_powers[0] = MatrixXd::Identity(n_states, n_states);
    for (size_t i = 1; i <= n_horizon; ++i) {
        C_powers[i] = C_powers[i - 1] * C;
    }

    for (size_t i = 0; i < n_horizon; ++i) {
        T.block(n_states * i, 0, n_states, n_states) = C_powers[i + 1];
    }

    for (size_t i = 0; i < n_horizon; ++i) {
        for (size_t j = 0; j <= i; ++j) {
            S.block(n_states * i, j, n_states, 1) = C_powers[i - j] * D;
        }
    }

    end = chrono::high_resolution_clock::now();
    // cout << "Matrix T:\n" << T << "\n\n";
    // cout << "Matrix S:\n" << S << "\n\n";
    elapsed = end - start;
    cout << "Time taken to output matrices T and S: " << elapsed.count()*1000 << " miliseconds\n\n";
    start = chrono::high_resolution_clock::now();
    
    // Initialize Q matrix and set diagonal elements
    // Eigen::MatrixXd Q(n_states, n_states);
    // Q(0, 0) = q_lat;
    // Q(1, 1) = q_vy;
    // Q(2, 2) = q_phi;
    // Q(3, 3) = q_r;
    // Q(4, 4) = q_delta;
    
    // Q << q_lat, 0, 0, 0, 0,
    //      0, q_vy, 0, 0, 0,
    //      0, 0, q_phi, 0, 0,
    //      0, 0, 0, q_r, 0,
    //      0, 0, 0, 0, q_delta;

    VectorXd diag_values(n_states);
    diag_values << q_lat, q_vy, q_phi, q_r, q_delta;

    VectorXd q_diag(n_states * n_horizon);
    for (size_t i = 0; i < n_horizon; ++i) {
        q_diag.segment(i * n_states, n_states) = diag_values;
    }

    // Initialize P matrix and set diagonal elements
    // Eigen::MatrixXd P = Eigen::MatrixXd::Zero(n_states, n_states);
    Eigen::MatrixXd P(n_states, n_states);
    P << p_lat, 0, 0, 0, 0,
         0, p_vy, 0, 0, 0,
         0, 0, p_phi, 0, 0,
         0, 0, 0, p_r, 0,
         0, 0, 0, 0, p_delta;

    // Initialize R matrix
    Eigen::MatrixXd R(1, 1);
    R << r_delta;

    // Create Q_ matrix
    // Eigen::MatrixXd Q_ = Eigen::MatrixXd::Zero(n_horizon * n_states, n_horizon * n_states);
    // for (int i = 0; i < n_horizon - 1; ++i) {
    //     Q_.block(i * n_states, i * n_states, n_states, n_states) = Q;
    // }
    // Q_.block((n_horizon - 1) * n_states, (n_horizon - 1) * n_states, n_states, n_states) = P;

    // // Extract the diagonal of Q_
    // Eigen::VectorXd q_diag = Q_.diagonal();

    // Create R_ matrix
    Eigen::MatrixXd R_ = Eigen::MatrixXd::Zero(n_horizon, n_horizon);
    for (size_t i = 0; i < n_horizon; ++i) {
        R_(i, i) = r_delta;
    }

    // Output the matrices to verify
    end = chrono::high_resolution_clock::now();
    // cout << "Matrix Q:\n" << Q << "\n\n";
    // cout << "Matrix P:\n" << P << "\n\n";
    // cout << "Matrix R:\n" << R << "\n\n";
    // cout << "Matrix Q_:\n" << Q_ << "\n\n";
    // cout << "Matrix R_:\n" << R_ << "\n\n";
    // cout << "Diagonal of Q_ (q_diag):\n" << q_diag << "\n\n";
    elapsed = end - start;
    cout << "Time taken to output matrices Q, P, R, Q_ and R_: " << elapsed.count()*1000 << " miliseconds\n\n";
    start = chrono::high_resolution_clock::now();

    Eigen::VectorXd x0 = Eigen::VectorXd::Zero(n_states);
    x0(0) = x0_y;
    x0(1) = x0_vy;
    x0(2) = x0_phi;
    x0(3) = x0_r;
    x0(4) = x0_delta;

    // Initialize x_ref_single vector with reference values
    Eigen::VectorXd x_ref_single(n_states);
    x_ref_single << x_ref_y, x_ref_vy, x_ref_phi, x_ref_r, x_ref_delta;

    // Initialize x_ref and fill with repeated x_ref_single values
    Eigen::VectorXd x_ref = Eigen::VectorXd::Zero(n_states * n_horizon);
    for (int i = 0; i < n_horizon; ++i) {
        x_ref.segment(i * n_states, n_states) = x_ref_single;
    }

    // Output the vectors to verify
    end = chrono::high_resolution_clock::now();
    cout << "Initial state vector x0:\n" << x0 << "\n\n";
    // cout << "Reference state vector x_ref_single:\n" << x_ref_single << "\n\n";
    // cout << "Extended reference state vector x_ref:\n" << x_ref << "\n\n";
    elapsed = end - start;
    cout << "Time taken to output vectors x0, x_ref_single and x_ref: " << elapsed.count()*1000 << " miliseconds\n\n";
    start = chrono::high_resolution_clock::now();

    MatrixXd QS = S.array().colwise() * q_diag.array();
    // SparseMatrix<double> QS_sparse = S_sparse;
    // for (int k = 0; k < QS_sparse.outerSize(); ++k) {
    //     for (SparseMatrix<double>::InnerIterator it(QS_sparse, k); it; ++it) {
    //         it.valueRef() *= q_diag(it.row());
    //     }
    // }

    end = chrono::high_resolution_clock::now();
    elapsed = end - start;
    cout << "Time taken to compute QS: " << elapsed.count()*1000 << " miliseconds\n\n";
    start = chrono::high_resolution_clock::now();

    // MatrixXd StQS = MatrixXd::Zero(n_horizon, n_horizon);
    MatrixXd StQS = S.transpose() * QS;

    // MatrixXd StQS = MatrixXd::Zero(n_horizon, n_horizon);
    // for (int i = 0; i < S.cols(); ++i) {  // assuming S.cols() == 60
    //     StQS += S.col(i).transpose() * (S.col(i) * q_diag(i));
    // }

    // SparseMatrix<double> StQS_sparse = S_sparse.transpose() * QS_sparse;

    end = chrono::high_resolution_clock::now();
    elapsed = end - start;
    cout << "Time taken to compute StQS: " << elapsed.count()*1000 << " miliseconds\n\n";
    start = chrono::high_resolution_clock::now();

    H = 2 * (StQS + R_);

    g = (2 * (x0.transpose() * T.transpose() - x_ref.transpose()) * QS).transpose();

    // Output the matrices to verify
    end = chrono::high_resolution_clock::now();
    // cout << "Matrix QS:\n" << QS << "\n\n";
    // cout << "Matrix StQS:\n" << StQS << "\n\n";
    // cout << "Matrix H:\n" << H << "\n\n";
    // cout << "Vector g:\n" << g << "\n\n";
    elapsed = end - start;
    cout << "Time taken to output matrices H and vector g: " << elapsed.count()*1000 << " miliseconds\n\n";
    start = chrono::high_resolution_clock::now();

    // Solve the optimization problem
    VectorXd delta_u_opt = H.ldlt().solve(-g);

    VectorXd pred_states = S * delta_u_opt + T * x0;

    end = chrono::high_resolution_clock::now();
    elapsed = end - start;
    cout << "Time taken to solve the optimization problem: " << elapsed.count()*1000 << " miliseconds\n\n";

    elapsed = end - start_total;
    cout << "Total time taken: " << elapsed.count()*1000 << " miliseconds\n\n";

    cout << "Optimal control input delta_u_opt:\n" << delta_u_opt(0) << "\n";

    for (int i = 1; i < 5; ++i) {
        cout << delta_u_opt(i) << "\n";
    }

    cout << "\nPredicted states pred_states:\n" << pred_states(0) << "\n";

    for (int i = 1; i < 10; ++i) {
        cout << pred_states(i) << "\n";
    }
    
    return 0;
}
