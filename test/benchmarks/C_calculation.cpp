#include <Eigen/Dense>
#include <Eigen/Eigenvalues>
#include <unsupported/Eigen/MatrixFunctions>
#include <iostream>
#include <chrono>

using namespace Eigen;
using namespace std;
using namespace chrono;

// Function to implement the MATLAB code using Eigen
MatrixXd constructMatrix(const MatrixXd& A, const MatrixXd& b) {
    // Check if A and b have the same number of rows
    if (A.rows() != b.rows()) {
        throw std::invalid_argument("Matrices A and b must have the same number of rows.");
    }

    size_t m = A.rows();    // Number of rows in A
    size_t n = A.cols();    // Number of columns in A
    size_t p = b.cols();    // Number of columns in b

    // Horizontally concatenate A and b to form the top part
    MatrixXd top(m, n + p);
    top << A, b;

    // Create zero matrix of size p x (m + p) for the bottom part
    MatrixXd bottom = MatrixXd::Zero(p, n + p);

    // Vertically concatenate top and bottom to form the final matrix
    MatrixXd result(m + p, n + p);
    result << top,
              bottom;

    return result;
}

// Function to calculate matrix exponential using Eigenvalue Decomposition
MatrixXd expEigenDecomposition(const MatrixXd& A, double Ts) {
    ComplexEigenSolver<MatrixXd> es(A);
    Matrix<complex<double>, Dynamic, Dynamic> D = es.eigenvalues().asDiagonal();
    Matrix<complex<double>, Dynamic, Dynamic> V = es.eigenvectors();
    Matrix<complex<double>, Dynamic, Dynamic> V_inv = V.inverse();

    // Exponentiate the diagonal matrix
    for (int i = 0; i < D.rows(); ++i) {
        D(i, i) = std::exp(D(i, i) * Ts);
    }

    Matrix<complex<double>, Dynamic, Dynamic> result = V * D * V_inv;
    return result.real(); // Return the real part
}

// Function to calculate matrix exponential using Padé approximation
MatrixXd expPadeApproximation(const MatrixXd& A, double Ts) {
    MatrixXd A_scaled = A * Ts;

    // Coefficients for Padé approximation of order 6
    const int q = 6;
    static const double c[] = {
        1.0,
        0.5,
        0.12,
        0.018333333333333333,
        0.0019927536231884053,
        1.6304347826086958e-4,
        1.0351966873706005e-5
    };

    MatrixXd A2 = A_scaled * A_scaled;
    MatrixXd A4 = A2 * A2;
    MatrixXd A6 = A2 * A4;

    MatrixXd U = A_scaled * (c[6] * A6 + c[4] * A4 + c[2] * A2 + c[0] * MatrixXd::Identity(A.rows(), A.cols()));
    MatrixXd V = c[5] * A6 + c[3] * A4 + c[1] * A2 + c[0] * MatrixXd::Identity(A.rows(), A.cols());

    MatrixXd X = V - U;
    MatrixXd Y = V + U;

    MatrixXd expA = Y.lu().solve(X);

    return expA;
}

// Function to calculate matrix exponential using Scaling and Squaring with built-in exp()
MatrixXd expScalingAndSquaring(const MatrixXd& A, double Ts) {
    const int s = 5; // Scale factor for balancing accuracy and performance
    MatrixXd scaledA = A * Ts / std::pow(2, s);

    // Use built-in exp() function
    MatrixXd expA = scaledA.exp();

    // Squaring step
    for (int i = 0; i < s; ++i) {
        expA *= expA;
    }
    return expA;
}

int main() {
    const int n_states_ = 5;
    const int n_controls_ = 1;
    double vx = 10;
    double Cf_ = -50000.0;
    double Cr_ = -50000.0;
    double m_ = 200.0;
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

    MatrixXd A_discrete;
    MatrixXd I = MatrixXd::Identity(n_states_, n_states_);
    MatrixXd C, D;

    // Approach 1: Eigen's built-in matrix exponential
    auto start_builtin = high_resolution_clock::now();
    MatrixXd aux = constructMatrix(A, B);
    aux = aux.exp() * Ts_;
    MatrixXd C_ = aux.topLeftCorner(n_states_, n_states_);
    MatrixXd D_ = aux.topRightCorner(n_states_, n_controls_);
    cout << "Matrix C: \n" << C_ << endl;
    cout << "Matrix D: \n" << D_ << endl;

    auto end_builtin = high_resolution_clock::now();
    auto duration_builtin = duration_cast<microseconds>(end_builtin - start_builtin).count();

    // Approach 2: Padé approximation
    auto start_pade = high_resolution_clock::now();
    MatrixXd expA_pade = expPadeApproximation(A, Ts_);
    auto end_pade = high_resolution_clock::now();
    auto duration_pade = duration_cast<microseconds>(end_pade - start_pade).count();

    // Approach 3: Eigen decomposition
    auto start_eigen_decomp = high_resolution_clock::now();
    MatrixXd expA_eigen_decomp = expEigenDecomposition(A, Ts_);
    auto end_eigen_decomp = high_resolution_clock::now();
    auto duration_eigen_decomp = duration_cast<microseconds>(end_eigen_decomp - start_eigen_decomp).count();

    // Approach 4: Scaling and squaring
    auto start_scaling_squaring = high_resolution_clock::now();
    MatrixXd expA_scaling_squaring = expScalingAndSquaring(A, Ts_);
    auto end_scaling_squaring = high_resolution_clock::now();
    auto duration_scaling_squaring = duration_cast<microseconds>(end_scaling_squaring - start_scaling_squaring).count();

    // Discrete-time system matrix C
    C = A_discrete;

    // Matrix D computation
    D = (A_discrete - I) * A.ldlt().solve(B);

    // Output results
    cout << "Matrix exponential (built-in .exp()):\n" << A_discrete << endl;
    cout << "Time taken (Eigen .exp()): " << duration_builtin << " microseconds\n" << endl;

    cout << "Matrix exponential (Padé Approximation):\n" << expA_pade << endl;
    cout << "Time taken (Padé Approximation): " << duration_pade << " microseconds\n" << endl;

    cout << "Matrix exponential (Eigen Decomposition):\n" << expA_eigen_decomp << endl;
    cout << "Time taken (Eigen Decomposition): " << duration_eigen_decomp << " microseconds\n" << endl;

    cout << "Matrix exponential (Scaling and Squaring):\n" << expA_scaling_squaring << endl;
    cout << "Time taken (Scaling and Squaring): " << duration_scaling_squaring << " microseconds\n" << endl;

    cout << "Matrix D:\n" << D << endl;

    return 0;
}

