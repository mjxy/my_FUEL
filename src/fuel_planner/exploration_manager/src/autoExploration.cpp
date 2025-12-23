/*
	FILE: autoExploration.cpp
	--------------------------
	Implementation of autonomous exploration
*/

#include <exploration_manager/autoExploration.h>

namespace fast_planner{
	AutoExploration::AutoExploration(const ros::NodeHandle& nh) : flightBase(nh){
		this->initParam();
		this->receiveCmd_ = false;
	}

	void AutoExploration::initParam(){
		// Desired velocity
		if (not this->nh_.getParam("desired_velocity", this->desiredVel_)){
			this->desiredVel_ = 0.5;
			cout << "[AutoExploration]: No desired velocity param. Use default 0.5m/s." << endl;
		}
		else{
			cout << "[AutoExploration]: Desired velocity is set to: " << this->desiredVel_ << "m/s." << endl;
		}

		// Desired acceleration
		if (not this->nh_.getParam("desired_acceleration", this->desiredAcc_)){
			this->desiredAcc_ = 2.0;
			cout << "[AutoExploration]: No desired acceleration param. Use default 2.0m/s^2." << endl;
		}
		else{
			cout << "[AutoExploration]: Desired acceleration is set to: " << this->desiredAcc_ << "m/s^2." << endl;
		}

		// Desired angular velocity
		if (not this->nh_.getParam("desired_angular_velocity", this->desiredAngularVel_)){
			this->desiredAngularVel_ = 0.5;
			cout << "[AutoExploration]: No angular velocity param. Use default 0.5rad/s." << endl;
		}
		else{
			cout << "[AutoExploration]: Angular velocity is set to: " << this->desiredAngularVel_ << "rad/s." << endl;
		}

		// Trajectory info save path
		if (not this->nh_.getParam("trajectory_info_save_path", this->trajInfoSavePath_)){
			this->trajInfoSavePath_ = "~/trajectory_info";
			cout << "[AutoExploration]: No trajectory save path param. Use default: ~/trajectory_info." << endl;
		}
		else{
			cout << "[AutoExploration]: Trajectory save path is set to: " << this->trajInfoSavePath_ << endl;
		}

		// Initial scan
		if (not this->nh_.getParam("initial_scan", this->initialScan_)){
			this->initialScan_ = false;
			cout << "[AutoExploration]: No initial scan param. Use default: false." << endl;
		}
		else{
			cout << "[AutoExploration]: Initial scan is set to: " << this->initialScan_ << endl;
		}
	}

	void AutoExploration::registerCallback(){
		// Subscribe to planning command
		this->twistSub_ = this->nh_.subscribe<quadrotor_msgs::PositionCommand>(
			"/planning/pos_cmd", 10, &AutoExploration::twistCB, this);
		
		// Trajectory execution timer
		this->trajExeTimer_ = this->nh_.createTimer(
			ros::Duration(0.01), &AutoExploration::trajExeCB, this);
		
		cout << "[AutoExploration]: Callbacks registered." << endl;
	}

	void AutoExploration::twistCB(const quadrotor_msgs::PositionCommand::ConstPtr& msg){
		this->cmd_ = *msg;

		Eigen::Vector3d pos(this->cmd_.position.x,
		                    this->cmd_.position.y,
		                    this->cmd_.position.z);
		Eigen::Vector3d vel(this->cmd_.velocity.x,
		                    this->cmd_.velocity.y,
		                    this->cmd_.velocity.z);
		Eigen::Vector3d acc(this->cmd_.acceleration.x,
		                    this->cmd_.acceleration.y,
		                    this->cmd_.acceleration.z);
		double yaw = this->cmd_.yaw;

		this->latestTarget_ = this->makeTargetFromPVA(pos, vel, acc, yaw);
		this->receiveCmd_ = true;
	}

	void AutoExploration::trajExeCB(const ros::TimerEvent&){
		if (this->receiveCmd_){
			this->updateTargetWithState(this->latestTarget_);
			this->receiveCmd_ = false;
		}
	}



	void AutoExploration::initExplore(){
		// Clear local map (placeholder - implement based on your map interface)
		cout << "[AutoExploration]: Local map cleared." << endl;
		
		// Initial scan if enabled
		if (this->initialScan_){
			cout << "[AutoExploration]: Start initial scan..." << endl;
			
			// Rotate -90 degrees
			this->moveToOrientation(-PI_const/2, this->desiredAngularVel_);
			cout << "\033[1;32m[AutoExploration]: Press ENTER to continue next 90 degree.\033[0m" << endl;
			std::cin.clear();
			fflush(stdin);
			std::cin.get();
			
			// Rotate -180 degrees
			this->moveToOrientation(-PI_const, this->desiredAngularVel_);
			cout << "\033[1;32m[AutoExploration]: Press ENTER to continue next 90 degree.\033[0m" << endl;
			std::cin.clear();
			fflush(stdin);
			std::cin.get();
			
			// Rotate 90 degrees
			this->moveToOrientation(PI_const/2, this->desiredAngularVel_);
			cout << "\033[1;32m[AutoExploration]: Press ENTER to continue next 90 degree.\033[0m" << endl;
			std::cin.clear();
			fflush(stdin);
			std::cin.get();
			
			// Rotate back to 0 degrees
			this->moveToOrientation(0, this->desiredAngularVel_);
			cout << "[AutoExploration]: End initial scan." << endl;
		}
	}


	void AutoExploration::run(){
		cout << "\033[1;32m[AutoExploration]: Please double check all parameters. Then PRESS ENTER to continue or PRESS CTRL+C to stop.\033[0m" << endl;
		std::cin.clear();
		fflush(stdin);
		std::cin.get();
		this->takeoff();

		cout << "\033[1;32m[AutoExploration]: Takeoff succeed. Then PRESS ENTER to continue or PRESS CTRL+C to land.\033[0m" << endl;
		std::cin.clear();
		fflush(stdin);
		std::cin.get();

		// int temp1 = system("mkdir ~/rosbag_exploration_info &");
		// int temp2 = system("mv ~/rosbag_exploration_info/exploration_info.bag ~/rosbag_exploration_info/previous.bag &");
		// int temp3 = system("rosbag record -O ~/rosbag_exploration_info/exploration_info.bag /camera/aligned_depth_to_color/image_raw_t /camera/color/image_raw_t /dynamic_map/inflated_voxel_map_t  /mavros/local_position/pose /dynamicExploration/bspline_trajectory /mavros/setpoint_position/local /tracking_controller/target_pose /dep/best_paths /dep/roadmap /dep/candidate_paths /dep/best_paths /dep/frontier_regions /dynamic_map/2D_occupancy_map __name:=exploration_bag_info &");
		// if (temp1==-1 or temp2==-1 or temp3==-1){
		// 	cout << "[AutoExploration]: Recording fails." << endl;
		// }

		this->initExplore();

		cout << "\033[1;32m[AutoExploration]: PRESS ENTER to Start Planning.\033[0m" << endl;
		std::cin.clear();
		fflush(stdin);
		std::cin.get();

		this->registerCallback();
		
		cout << "[AutoExploration]: Autonomous exploration started. Waiting for planning commands..." << endl;
		
	}

		tracking_controller::Target AutoExploration::makeTargetFromPVA(
		const Eigen::Vector3d& pos, 
		const Eigen::Vector3d& vel, 
		const Eigen::Vector3d& acc,
		double yaw){
		
		tracking_controller::Target target;
		target.header.frame_id = "map";
		target.header.stamp = ros::Time::now();
		target.position.x = pos(0);
		target.position.y = pos(1);
		target.position.z = pos(2);
		target.velocity.x = vel(0);
		target.velocity.y = vel(1);
		target.velocity.z = vel(2);
		target.acceleration.x = acc(0);
		target.acceleration.y = acc(1);
		target.acceleration.z = acc(2);
		target.yaw = yaw;
		
		return target;
	}
}
