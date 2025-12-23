/*
	FILE: auto_exploration_node.cpp
	--------------------------------
	Main node for autonomous exploration
*/

#include <ros/ros.h>
#include <exploration_manager/autoExploration.h>

int main(int argc, char** argv){
	ros::init(argc, argv, "auto_exploration_node");
	ros::NodeHandle nh;
	
	fast_planner::AutoExploration autoExploration(nh);
	autoExploration.run();
	ros::spin();
	return 0;
}
