#include "../../include/utils/params.hh"

Params::Params(ros::NodeHandle* nh) {

    // Car parameters
    nh->getParam("Car/m",  car.m);
    nh->getParam("Car/I",  car.I);
    nh->getParam("Car/Lf", car.Lf);
    nh->getParam("Car/Lr", car.Lr);
    nh->getParam("Car/Bf", car.Bf);
    nh->getParam("Car/Br", car.Br);
    nh->getParam("Car/Cf", car.Cf);
    nh->getParam("Car/Cr", car.Cr);
    nh->getParam("Car/Df", car.Df);
    nh->getParam("Car/Dr", car.Dr);

    // MPC parameters
    nh->getParam("MPC/n_horizon",         mpc.n_horizon);
    nh->getParam("MPC/n_planning",        mpc.n_planning);
    nh->getParam("MPC/n_states",          mpc.n_states);
    nh->getParam("MPC/n_controls",        mpc.n_controls);
    nh->getParam("MPC/Ts",                mpc.Ts);
    nh->getParam("MPC/Disc",              mpc.disc);
    nh->getParam("MPC/verbose",           mpc.verbose);
    nh->getParam("MPC/latency",           mpc.latency);
    nh->getParam("MPC/q_lat",             mpc.q_lat);
    nh->getParam("MPC/q_vy",              mpc.q_vy);
    nh->getParam("MPC/q_phi",             mpc.q_phi);
    nh->getParam("MPC/q_r",               mpc.q_r);
    nh->getParam("MPC/q_delta",           mpc.q_delta);
    nh->getParam("MPC/r_delta",           mpc.r_delta);
    nh->getParam("MPC/p_lat",             mpc.p_lat);
    nh->getParam("MPC/p_vy",              mpc.p_vy);
    nh->getParam("MPC/p_phi",             mpc.p_phi);
    nh->getParam("MPC/p_r",               mpc.p_r);
    nh->getParam("MPC/p_delta",           mpc.p_delta);
    nh->getParam("MPC/q_lat_init",        mpc.q_lat_init);
    nh->getParam("MPC/q_phi_init",        mpc.q_phi_init);
    nh->getParam("MPC/q_delta_init",      mpc.q_delta_init);
    nh->getParam("MPC/r_delta_init",      mpc.r_delta_init);
    nh->getParam("MPC/vx_to_finish_init", mpc.vx_to_finish_init);

    // Topics
    nh->param<string>("Topics/InState",     topics.in_state,     "/AS/C/state");
    nh->param<string>("Topics/InPlanner",   topics.in_planner,   "/AS/C/trajectory/partial");
    nh->param<string>("Topics/InVelocity",  topics.in_velocity,  "/AS/C/pid/velocity");
    nh->param<string>("Topics/OutSteering", topics.out_steering, "/AS/C/steering");
    nh->param<string>("Topics/OutDuration", topics.out_duration, "/AS/C/ltv_mpc/duration");

    // Visualization topics
    nh->param<string>("Topics/Vis/PredictedSteering",   topics.predictedSteering,   "/AS/C/mpc/vis/predicted/steering");
    nh->param<string>("Topics/Vis/PredictedPath",       topics.predictedPath,       "/AS/C/mpc/vis/predicted/path");
    nh->param<string>("Topics/Vis/PredictedHeading",    topics.predictedHeading,    "/AS/C/mpc/vis/predicted/heading");
    nh->param<string>("Topics/Vis/ActualPath",          topics.actualPath,          "/AS/C/mpc/vis/actual/path");

    // Debug topics
    nh->param<string>("Topics/Debug/OutLateralError",   topics.debug.out_lateral_error,  "/AS/C/mpc/debug/lateralError");
    nh->param<string>("Topics/Debug/OutHeadingError",   topics.debug.out_heading_error,  "/AS/C/mpc/debug/headingError");
    nh->param<string>("Topics/Debug/OutYawRateRef",     topics.debug.out_yaw_rate_ref,   "/AS/C/mpc/debug/yawRateRef");
}