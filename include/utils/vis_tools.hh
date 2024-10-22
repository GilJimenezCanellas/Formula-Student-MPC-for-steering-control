#pragma once

#include <ros/ros.h>
#include "visualization_msgs/MarkerArray.h"
#include "nav_msgs/Path.h"
#include <tf2/LinearMath/Quaternion.h>
#include <eigen3/Eigen/Dense>

#include "params.hh"

using namespace std;
using namespace Eigen;

class VisualizationTools {

    private:

        ros::Publisher pubActualPath;
        ros::Publisher pubPredictedPath, pubPredictedHeading, pubPredictedSteering;
        ros::Publisher debugPointsPath;

        nav_msgs::Path getPath(MatrixXd &matrix);

        visualization_msgs::MarkerArray getMarkersHeading(MatrixXd &matrix);
        visualization_msgs::MarkerArray getMarkersSteering(MatrixXd &state);
        visualization_msgs::MarkerArray getMarkersPoint(MatrixXd &matrix);

    public:

        // Node Handler
    	ros::NodeHandle n;

        VisualizationTools(const Params *params);
        ~VisualizationTools();

        void rviz_predicted(MatrixXd &state) {
            visualization_msgs::MarkerArray markerArray;
            nav_msgs::Path pathMsg;

            // Heading
            markerArray = getMarkersHeading(state);
            pubPredictedHeading.publish(markerArray);
            
            // Steering
            markerArray = getMarkersSteering(state);
            pubPredictedSteering.publish(markerArray);
            
            // DEBUG
            markerArray = getMarkersPoint(state);
            debugPointsPath.publish(markerArray);
            
            // Path
            pathMsg = getPath(state);
            pubPredictedPath.publish(pathMsg);
        };

        void rviz_actual(MatrixXd &state) {

            visualization_msgs::MarkerArray markerArray;
            nav_msgs::Path pathMsg;
            
            // Path
            pathMsg = getPath(state);
            pubActualPath.publish(pathMsg);
        };
};