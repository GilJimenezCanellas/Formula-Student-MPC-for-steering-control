#include <iostream>
#include <Eigen/Dense>
#include <chrono>
#include <vector>

using namespace Eigen;
using namespace std;

// Define matrix sizes and state count
const size_t n_horizon_ = 5; // Number of horizons
const size_t n_states_ = 5;    // Number of states
const size_t n_controls_ = 1;  // Number of controls

// Function to calculate StQS using the first approach (loops and blocks)
MatrixXd calculateStQS_approach1(const MatrixXd& S, const VectorXd& q_diag) {
    MatrixXd StQS = MatrixXd::Zero(n_horizon_, n_horizon_);
    
    // for (size_t i = 0; i < n_horizon_; ++i) {
    //     for (size_t j = 0; j <= i; ++j) {  // Only compute for non-zero blocks
    //         // Extract the blocks of S corresponding to the current horizon step
    //         MatrixXd Si = S.block(i * n_states_, 0, n_states_, n_horizon_);
    //         MatrixXd Sj = S.block(j * n_states_, 0, n_states_, n_horizon_);

    //         VectorXd q_block = q_diag.segment(j * n_states_, n_states_);

    //         // Perform the matrix multiplication for the block (element-wise product)
    //         StQS(i, j) = (Si.transpose() * (q_block.asDiagonal() * Sj)).trace();  // Apply q_diag and calculate trace
            
    //         if (i != j) {
    //             StQS(j, i) = StQS(i, j);  // Since StQS is symmetric
    //         }
    //     }
    // }

    StQS = S.transpose() * q_diag.asDiagonal() * S;

    return StQS;
}

// Function to calculate StQS using the second approach (direct multiplication)
MatrixXd calculateStQS_approach2(const MatrixXd& S, const VectorXd& q_diag) {
    // Create diagonal matrix Q from q_diag
    MatrixXd QS = S.array().colwise() * q_diag.array();
    // Perform the matrix multiplication
    return S.transpose() * QS;
}

int main() {

    double vx = 10;
    double Cf_ = -50000.0;
    double Cr_ = -50000.0;
    double m_ = 200.0;
    double Iz_ = 188.0;
    double lf_ = 0.708;
    double lr_ = 0.822;
    double Ts_ = 0.025;

    MatrixXd A = MatrixXd::Zero(n_states_, n_states_);
    A(0, 1) = 1;
    A(0, 2) = vx;
    A(1, 1) = (Cf_+Cr_) / (m_*vx);
    A(1, 3) = ((lf_*Cf_ - lr_*Cr_) / (m_*vx)) - vx;
    A(1, 4) = - Cf_ / m_;
    A(2, 3) = 1;
    A(3, 1) = (lf_*Cf_ - lr_*Cr_) / (Iz_*vx);
    A(3, 3) = -(lf_*lf_*Cf_ + lr_*lr_*Cr_) / (Iz_*vx);
    A(3, 4) = -(lf_*Cf_) / Iz_;
    A(4, 4) = 1;

    MatrixXd B = MatrixXd::Zero(n_states_, n_controls_);
    B(1, 0) = - Cf_ / m_;
    B(3, 0) = -(lf_*Cf_) / Iz_;
    B(4, 0) = 1;

    // Define matrices A, B, C, and D
    MatrixXd C = MatrixXd::Identity(n_states_, n_states_) + A * Ts_;
    MatrixXd D = B * Ts_;

    MatrixXd T = MatrixXd::Zero(n_states_ * n_horizon_, n_states_);
    MatrixXd S = MatrixXd::Zero(n_states_ * n_horizon_, n_horizon_);

    VectorXd q_diag = VectorXd::Random(n_horizon_ * n_states_);
    q_diag = q_diag.cwiseAbs();

    // Build S and T matrices
    vector<MatrixXd> C_powers(n_horizon_ + 1);
    C_powers[0] = MatrixXd::Identity(n_states_, n_states_);
    for (size_t i = 1; i <= n_horizon_; ++i) {
        C_powers[i] = C_powers[i - 1] * C;
    }
    
    for (size_t i = 0; i < n_horizon_; ++i) {
        T.block(n_states_ * i, 0, n_states_, n_states_) = C_powers[i + 1];
    }
    
    for (size_t i = 0; i < n_horizon_; ++i) {
        for (size_t j = 0; j <= i; ++j) {
            S.block(n_states_ * i, j, n_states_, 1) = C_powers[i - j] * D;
        }
    }
    
    // Measure the execution time for the first approach
    auto start1 = chrono::high_resolution_clock::now();
    MatrixXd StQS1 = calculateStQS_approach1(S, q_diag);
    auto end1 = chrono::high_resolution_clock::now();
    chrono::duration<double> elapsed1 = end1 - start1;
    cout << "Time for approach 1 (loops and blocks): " << elapsed1.count()*1000 << " miliseconds" << endl;

    // Measure the execution time for the second approach
    auto start2 = chrono::high_resolution_clock::now();
    MatrixXd StQS2 = calculateStQS_approach2(S, q_diag);
    auto end2 = chrono::high_resolution_clock::now();
    chrono::duration<double> elapsed2 = end2 - start2;
    cout << "Time for approach 2 (direct multiplication): " << elapsed2.count()*1000 << " miliseconds" << endl;

    // Print matrices S, Q, StQS1, and StQS2
    cout << "Matrix S: \n" << S << endl;
    cout << "Matrix StQS1: \n" << StQS1 << endl;
    cout << "Matrix StQS2: \n" << StQS2 << endl;

    return 0;
}
