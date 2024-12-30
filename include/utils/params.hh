#pragma once

#include <ros/ros.h>
#include <string>

using namespace std;

class Params {
    public: 
        Params(ros::NodeHandle* nh);

        struct Car {
            double m;
            double I;
            double Lf;
            double Lr;
            double Bf;
            double Br;
            double Cf;
            double Cr;
            double Df;
            double Dr;
        } car;

        struct MPC {
            int n_horizon = 100;
            int n_planning = 2000;
            int n_states = 5;
            int n_controls = 1;
            double Ts = 0.01;
            double disc = 0.025;
            bool verbose = false;
            
            // Weights
            int latency = 3;
            double q_lat;
            double q_vy;
            double q_phi;
            double q_r;
            double q_delta;
            double r_delta;
            double p_lat;
            double p_vy;
            double p_phi;
            double p_r;
            double p_delta;
            double q_lat_init;
            double q_phi_init;
            double q_delta_init;
            double r_delta_init;
            double vx_to_finish_init;
        } mpc;
        
        struct Topics {
            string in_state;
            string in_planner;
            string in_planner_full;
            string in_velocity;
            string out_steering;
            string out_duration;

            // Visualization topics
            string predictedSteering;
            string predictedPath;
            string predictedHeading;
            string actualPath;

            // Debug topics
            struct Debug {
                string out_lateral_error;
                string out_heading_error;
                string out_yaw_rate_ref;
            } debug;
        } topics;
};