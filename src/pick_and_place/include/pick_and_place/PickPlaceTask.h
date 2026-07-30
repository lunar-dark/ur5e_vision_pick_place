#ifndef PICK_AND_PLACE_SRC_PICKPLACETASK_H
#define PICK_AND_PLACE_SRC_PICKPLACETASK_H

#include <rclcpp/rclcpp.hpp>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include <mutex>
#include <condition_variable>
#include <atomic>

class PickPlaceTask
{
public:
	PickPlaceTask(const rclcpp::NodeOptions& options);

	rclcpp::node_interfaces::NodeBaseInterface::SharedPtr getNodeBaseInterface();

	void setupPlanningScene();
	void doTask();
	void detectionCallback(const vision_msgs::msg::Detection2DArray::SharedPtr msg);

private:
	using ModifyPlanningSceneStagePtr = std::unique_ptr<moveit::task_constructor::stages::ModifyPlanningScene>;
	using CurrentStagePtr = std::unique_ptr<moveit::task_constructor::stages::CurrentState>;
	using MoveToStagePtr = std::unique_ptr<moveit::task_constructor::stages::MoveTo>;
	using ConnectStagePtr = std::unique_ptr<moveit::task_constructor::stages::Connect>;
	using GroupPlannerVector = moveit::task_constructor::stages::Connect::GroupPlannerVector;

	// UR5e+Robotiq group names and frames (matches SRDF)
	static constexpr const char *arm_group_name = "ur_manipulator";
	static constexpr const char *hand_group_name = "gripper";
	static constexpr const char *hand_eef_name = "gripper_eef";
	static constexpr const char *hand_frame = "ur_robotiq_tool0";

	// Detected target pose
	struct DetectedTarget
	{
		std::string id;
		geometry_msgs::msg::Pose pose;
	};

	// Drop target pose (fixed position)
	struct DropTarget
	{
		double x, y, z;
	};

	// MTC components
	moveit::task_constructor::Task createTask(const std::string& cube_id);
	void initTask(moveit::task_constructor::Task& task);
	CurrentStagePtr generateCurrentStage();
	MoveToStagePtr moveHandGroup(const char *stage_name, const char *goal);
	ConnectStagePtr connector(const char *stage_name, const GroupPlannerVector& planners);
	ModifyPlanningSceneStagePtr collisionStage(const moveit::task_constructor::Task& task,
	                                           const char *stage_name,
	                                           bool enable_collision,
	                                           const std::string& object_id);
	ModifyPlanningSceneStagePtr attachObject(const std::string& object_id);
	ModifyPlanningSceneStagePtr detachObject(const std::string& object_id);
	bool printTrajectoryDiagnostics(const moveit::task_constructor::Stage& s, unsigned int);
	bool moveToTarget(const char *group_name, const char *target_name);
	bool moveCollisionObject(const char *cube_id);

	// Grasp parameters
	std::size_t detect_cube_count_ = 3;
	std::string target_frame_ = "world";

	// Detected cube poses
	std::mutex detected_cubes_mtx_;
	std::vector<DetectedTarget> detected_cubes_;
	std::condition_variable wait_detection_cond_;
	std::mutex wait_detection_mtx_;
	std::map<std::string, DropTarget> drop_targets_;

	rclcpp::Node::SharedPtr node_;

	// Planners
	std::shared_ptr<moveit::task_constructor::solvers::PipelinePlanner> sampling_planner_;
	std::shared_ptr<moveit::task_constructor::solvers::JointInterpolationPlanner> interpolation_planner_;
	std::shared_ptr<moveit::task_constructor::solvers::CartesianPath> cartesian_planner_;

	rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr detection_sub_;

	moveit::task_constructor::Stage *current_state_ptr_;
	moveit::task_constructor::Stage *attach_object_stage_ptr_;
	moveit::core::RobotModelConstPtr robot_model_;
};

#endif  // PICK_AND_PLACE_SRC_PICKPLACETASK_H
