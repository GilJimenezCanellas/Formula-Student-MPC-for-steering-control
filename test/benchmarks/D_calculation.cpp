#include <Eigen/Dense>
#include <Eigen/Eigenvalues>
#include <unsupported/Eigen/MatrixFunctions>
#include <iostream>
#include <chrono>

using namespace Eigen;
using namespace std;
using namespace chrono;

// Function to compute D using the Exact Integral Method
MatrixXd computeD_ExactIntegral(const MatrixXd& A, const MatrixXd& B, double Ts) {
    MatrixXd I = MatrixXd::Identity(5, 5);
    MatrixXd A_d = (A * Ts).exp();
    MatrixXd D = (A_d - I) * A.ldlt().solve(B);
    return D;
}

// Function to compute D using the Zero-Order Hold (ZOH) Method
std::pair<Eigen::MatrixXd, Eigen::MatrixXd> computeExpm(const Eigen::MatrixXd &A, const Eigen::MatrixXd &B, double Ts) {
    int n_states = A.rows();
    int m_inputs = B.cols();

    // Form the augmented matrix
    Eigen::MatrixXd augmentedMatrix = Eigen::MatrixXd::Zero(n_states + m_inputs, n_states + m_inputs);
    augmentedMatrix.topLeftCorner(n_states, n_states) = A * Ts;
    augmentedMatrix.topRightCorner(n_states, m_inputs) = B * Ts;

    // Perform Eigenvalue decomposition on augmentedMatrix
    Eigen::EigenSolver<Eigen::MatrixXd> solver(augmentedMatrix);
    Eigen::MatrixXd V = solver.eigenvectors().real();
    Eigen::MatrixXd D = solver.eigenvalues().real().asDiagonal();

    // Compute exp(D)
    Eigen::MatrixXd expD = D;
    for (int i = 0; i < D.rows(); ++i) {
        expD(i, i) = std::exp(D(i, i));
    }

    // Compute exp(augmentedMatrix) = V * exp(D) * V.inverse()
    Eigen::MatrixXd exp_matrix = V * expD * V.inverse();

    // Extract matrices C and D
    Eigen::MatrixXd C = exp_matrix.topLeftCorner(n_states, n_states);
    Eigen::MatrixXd D_out = exp_matrix.topRightCorner(n_states, m_inputs);

    return std::make_pair(C, D_out); // Return C and D as a pair
}

// Function to compute D using Series Expansion
MatrixXd computeD_SeriesExpansion(const MatrixXd& A, const MatrixXd& B, double Ts) {
    int N = 20; // Number of terms in the series
    MatrixXd D = MatrixXd::Zero(A.rows(), B.cols());
    MatrixXd term = Ts * B;
    D += term;

    for (int k = 1; k < N; ++k) {
        term = (Ts / (k + 1)) * A * term;
        D += term;
    }
    return D;
}

// Function to compute D using Numerical Integration (Trapezoidal Rule)
MatrixXd computeD_NumericalIntegration(const MatrixXd& A, const MatrixXd& B, double Ts) {
    int N = 100; // Number of integration steps
    double dt = Ts / N;
    MatrixXd D = MatrixXd::Zero(A.rows(), B.cols());

    for (int i = 0; i <= N; ++i) {
        double t = i * dt;
        MatrixXd expA = (A * t).exp();
        double weight = (i == 0 || i == N) ? 0.5 : 1.0;
        D += weight * expA * B * dt;
    }
    return D;
}

int main() {
    const int n_states_ = 5;
    const int n_controls_ = 1;
    double vx = 10;
    double Cf_ = -50000.0;
    double Cr_ = -50000.0;
    double m_ = 205.0;
    double Iz_ = 188.0;
    double lf_ = 0.708;
    double lr_ = 0.822;
    double Ts_ = 0.025;

    // Define matrices
    MatrixXd A = MatrixXd::Zero(n_states_, n_states_);
    A(0, 1) = 1;
    A(0, 2) = vx;
    A(1, 1) = (Cf_ + Cr_) / (m_ * vx);
    A(1, 3) = ((lf_ * Cf_ - lr_ * Cr_) / (m_ * vx)) - vx;
    A(1, 4) = - Cf_ / m_;
    A(2, 3) = 1;
    A(3, 1) = (lf_ * Cf_ - lr_ * Cr_) / (Iz_ * vx);
    A(3, 3) = -(lf_ * lf_ * Cf_ + lr_ * lr_ * Cr_) / (Iz_ * vx);
    A(3, 4) = -(lf_ * Cf_) / Iz_;
    A(4, 4) = 1;

    MatrixXd B = MatrixXd::Zero(n_states_, n_controls_);
    B(1, 0) = - Cf_ / m_;
    B(3, 0) = -(lf_ * Cf_) / Iz_;
    B(4, 0) = 1;

    MatrixXd A_discrete = (A * Ts_).exp();
    MatrixXd I = MatrixXd::Identity(n_states_, n_states_);

    // Compute D using different methods
    MatrixXd D_exact, C_expm, D_expm, D_series, D_numeric;

    // Exact Integral Method
    auto start_exact = high_resolution_clock::now();
    D_exact = computeD_ExactIntegral(A, B, Ts_);
    auto end_exact = high_resolution_clock::now();
    auto duration_exact = duration_cast<microseconds>(end_exact - start_exact).count();

    // Zero-Order Hold Method
    auto start_zoh = high_resolution_clock::now();
    auto result = computeExpm(A, B, Ts_);
    C_expm = result.first;
    D_expm = result.second;
    auto end_zoh = high_resolution_clock::now();
    auto duration_exp = duration_cast<microseconds>(end_zoh - start_zoh).count();

    // Series Expansion Method
    auto start_series = high_resolution_clock::now();
    D_series = computeD_SeriesExpansion(A, B, Ts_);
    auto end_series = high_resolution_clock::now();
    auto duration_series = duration_cast<microseconds>(end_series - start_series).count();

    // Numerical Integration Method
    auto start_numeric = high_resolution_clock::now();
    D_numeric = computeD_NumericalIntegration(A, B, Ts_);
    auto end_numeric = high_resolution_clock::now();
    auto duration_numeric = duration_cast<microseconds>(end_numeric - start_numeric).count();

    // Output results
    cout << "Matrix D (Exact Integral Method):\n" << D_exact << endl;
    cout << "Time taken (Exact Integral): " << duration_exact << " microseconds\n" << endl;

    cout << "Matrix A:\n" << A << endl;
    cout << "Matrix B:\n" << B << endl;
    cout << "Matrix C (Expm Method):\n" << C_expm << endl;
    cout << "Matrix D (Expm Method):\n" << D_expm << endl;
    cout << "Time taken (Expm): " << duration_exp << " microseconds\n" << endl;

    cout << "Matrix D (Series Expansion Method):\n" << D_series << endl;
    cout << "Time taken (Series Expansion): " << duration_series << " microseconds\n" << endl;

    cout << "Matrix D (Numerical Integration Method):\n" << D_numeric << endl;
    cout << "Time taken (Numerical Integration): " << duration_numeric << " microseconds\n" << endl;

    return 0;
}
