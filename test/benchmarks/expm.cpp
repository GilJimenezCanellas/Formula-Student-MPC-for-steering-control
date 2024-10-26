#include <Eigen/Dense>
#include <Eigen/Eigenvalues>
#include <unsupported/Eigen/MatrixFunctions>
#include <iostream>
#include <chrono>

using namespace Eigen;
using namespace std;
using namespace chrono;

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
    top << A*0.025, b*0.025;

    // Create zero matrix of size p x (m + p) for the bottom part
    MatrixXd bottom = MatrixXd::Zero(p, n + p);

    // Vertically concatenate top and bottom to form the final matrix
    MatrixXd result(m + p, n + p);
    result << top,
              bottom;

    return result;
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

    MatrixXd I = MatrixXd::Identity(n_states_, n_states_);
    MatrixXd C, D;

    cout << "Matrix A: \n" << A << endl;
    cout << "Matrix B: \n" << B << endl;

    // Approach 1: Eigen's built-in matrix exponential
    auto start_builtin = high_resolution_clock::now();
    MatrixXd aux = constructMatrix(A, B);
    aux = aux.exp();
    MatrixXd C_ = aux.topLeftCorner(n_states_, n_states_);
    MatrixXd D_ = aux.topRightCorner(n_states_, n_controls_);
    cout << "Matrix C: \n" << C_ << endl;
    cout << "Matrix D: \n" << D_ << endl;

    auto end_builtin = high_resolution_clock::now();
    auto duration_builtin = duration_cast<microseconds>(end_builtin - start_builtin).count();
}