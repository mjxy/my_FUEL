/*
	FILE: autoExploration.h
	------------------------
	Autonomous exploration implementation
*/

#ifndef AUTOEXPLORATION_H
#define AUTOEXPLORATION_H

#include <exploration_manager/flightBase.h>
#include <quadrotor_msgs/PositionCommand.h>
#include <thread>

namespace fast_planner{
	class AutoExploration : public flightBase{
	private:
		// Subscribers
		ros::Subscriber twistSub_;
		
		// Timers
		ros::Timer trajExeTimer_;
		
		// Parameters
		double desiredVel_;
		double desiredAcc_;
		double desiredAngularVel_;
		std::string trajInfoSavePath_;
		bool initialScan_;
		
		// Status flags
		bool receiveCmd_;
		
		// Command data
		quadrotor_msgs::PositionCommand cmd_;
		tracking_controller::Target latestTarget_;
		
		// Callback functions
		void twistCB(const quadrotor_msgs::PositionCommand::ConstPtr& msg);
		void trajExeCB(const ros::TimerEvent&);
		
		// Helper functions
		void initParam();
		void registerCallback();
		void initExplore();
		tracking_controller::Target makeTargetFromPVA(const Eigen::Vector3d& pos, 
		                                               const Eigen::Vector3d& vel, 
		                                               const Eigen::Vector3d& acc,
		                                               double yaw);
		
	public:
		AutoExploration(const ros::NodeHandle& nh);
		void run();
	};
}

#endif
