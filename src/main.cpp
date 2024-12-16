#include "../include/mpc.hh"
#include "utils/params.hh"
#include "utils/vis_tools.hh"
#include <signal.h>
#include <ros/ros.h>
#include <boost/thread/thread.hpp>
#include "as_msgs/Float32Stamped.h"
#include "as_msgs/Int16Stamped.h"


void dynamicCallback(ltv_mpc::dynamicConfig &config, uint32_t level, MPC* mpc) {

    mpc->reconfigure(config);
}

void sigintHandler(int sig) {

    if (master::check()) {
    //     as_msgs::CarCommands msgSteering;
    //     msgSteering.motor = -1.0;
    //     msgSteering.steering = 0.0;
    //     msgSteering.Mtv = 0.0;

    //     as_msgs::CarCommands msgThrottle;
    //     msgThrottle.motor = 0.0;
    //     msgThrottle.steering = 0.0;
    //     msgThrottle.Mtv = 0.0;

    //     as_msgs::Float32Stamped yawRefMsg;
    //     yawRefMsg.data = 0.0;
    //     cout << "Mean Elapsed Time" << mpc->integrated_elapsed_time/double(mpc->counter) << endl;

    //     // for (int i=0; i<5; i++) {
    //     pubSteering.publish(msgSteering);
    //     pubCommands.publish(msgThrottle);
    //     pubYawRate.publish(yawRefMsg);
    //     // }
        ROS_ERROR("MPC says Goodbye :)");
    }
    shutdown();
}

int main(int argc, char** argv)
{
    // Init node
    init(argc, argv, "ltv_mpc");

    // Handle Connections
    NodeHandle nh("~");

    // Signal handler for publishing 0s when dying
    signal(SIGINT, sigintHandler);

    // Params object
    Params params(&nh);

    // MPC object
    MPC mpc(&nh, &params);

    // Subscribers
    Subscriber subState = nh.subscribe(params.topics.in_state, 1, &MPC::stateCallback, &mpc);
    Subscriber subPlanner = nh.subscribe(params.topics.in_planner, 1, &MPC::plannerCallback, &mpc);
    Subscriber subVel = nh.subscribe(params.topics.in_velocity, 10, &MPC::velsCallback, &mpc);
    
    // Dynamic reconfigure
    dynamic_reconfigure::Server<ltv_mpc::dynamicConfig> server;
    dynamic_reconfigure::Server<ltv_mpc::dynamicConfig>::CallbackType f;
    f = boost::bind(&dynamicCallback, _1, _2, &mpc);
    server.setCallback(f);

    ros::spin();

    return 4;
}