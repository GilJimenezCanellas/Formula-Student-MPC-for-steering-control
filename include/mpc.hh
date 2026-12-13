#pragma once

#include <ros/ros.h>
#include <ros/package.h>
#include <as_msgs/CarCommands.h>
#include <as_msgs/CarState.h>
#include <as_msgs/ObjectiveArrayCurv.h>
#include <as_msgs/CarVelocityArray.h>
#include <as_msgs/Float32Stamped.h>
#include <std_msgs/Float64.h>
#include <std_msgs/Float64MultiArray.h>
#include <std_msgs/Int32.h>

#include <iostream>
#include <signal.h>
#include <vector>
#include <chrono>
#include <time.h>
#include <numeric>
#include <fstream>
#include <cmath>

#define EIGEN_DONT_PARALLELIZE
#include <Eigen/Dense>
#include <unsupported/Eigen/MatrixFunctions>

#include "utils/kdtree.h"
#include "utils/params.hh"
#include "utils/vis_tools.hh"
#include "utils/solver.hh"

#include <dynamic_reconfigure/server.h>
#include <ltv_mpc/dynamicConfig.h>

using namespace std;
using namespace Eigen;
using namespace ros;

class Point : public array<double, 2> {
    public:
        static const int DIM = 2;
};

class MPC {

    private:

        // Optimization functions
        void findReferences();
        void createModelMatrices();
        void solve();
        void visualize();
        void publish();

        // Auxiliar functions
        void createWeights();
        void createKDTree();
        double calcHeading(const double &x, const double &y);
        double continuous(const double &psi, const double &psi_last);
        void prepareMsg(as_msgs::CarCommands *msg);
        double steeringSafety(const double &steering);

        // Flags
        bool planner_recieved_ = false;
        bool dynamic_recieved_ = false;
        bool vels_flag_ = false;
        bool init_state_ = true; // at the begining we use different initialization weights

        // KDTree for the trajectory
        kdt::KDTree<Point> planner_tree_;

        // Optimization matrices
        vector<MatrixXd> A, C;
        vector<VectorXd> B, D;
        MatrixXd P, R, R_, S, T, H, I;
        VectorXd x0, x_ref, q_diag, g;

        // Solution matrix
        VectorXd delta_u_opt, pred_states;

        // Planner and state matrices
        MatrixXd planner;
        VectorXd car_state;

        // Velocity and heading references
        vector<double> vx, transformed_headings;
        VectorXd pred_velocities; 

        // Variables
        int n_states_, n_controls_, n_horizon_, n_planning_;
        double Ts_, disc_;
        bool verbose_;

        // Car parameters
        double m_, Iz_, lf_, lr_, Cf_, Cr_;

        // Steering dynamics parameters
        double damp_, omega_, alpha_delta_dot, delta_dot_filtered, last_delta;

        // Tire stiffness parameters
        double Bf, Br, Cf, Cr, Df, Dr;

        // Weights
        int latency_;
        double q_lat_, q_vy_, q_phi_, q_r_, q_delta_, r_delta_, p_lat_, p_vy_, p_phi_, p_r_, p_delta_;
        double q_lat_init_, q_phi_init_, q_delta_init_, r_delta_init_, vx_to_finish_init_;

        // References auxiliar variables
        vector<Vector2d> planner_traj_frame;
        double reference_x, reference_y, reference_heading, cos_ref, sin_ref;

        // Computation
        chrono::duration<double> comput_time_;

        // Publishers
        Publisher pubSteering, pubComputTime;

        // Debug publishers
        Publisher pubLateralError, pubHeadingError, pubYawRateRef;

        // Node Handler, Params and Visualization Tools
        ros::NodeHandle* nh_;
        Params* params_;
        VisualizationTools rviz_;

        // First iteration for initialization porpuses
        bool firstIteration = true;

        // DEBUGGING
        void appendSingleRowToCSV(const std::vector<double>& vec, std::string filename);
        void appendSingleRowToCSV(const VectorXd& vec, std::string filename);

        // solver instance
        Solver solver_;

    public:
    
        MPC(ros::NodeHandle* nh, Params* params);
        ~MPC();

        void plannerCallback(const as_msgs::ObjectiveArrayCurv::ConstPtr& msg);
        void stateCallback(const as_msgs::CarState::ConstPtr& msg);
        void velsCallback(const as_msgs::CarVelocityArray::ConstPtr& msg);
        void reconfigure(ltv_mpc::dynamicConfig& config);

};
