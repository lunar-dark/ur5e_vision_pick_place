#include "pick_and_place/PickPlaceTask.h"

#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/robot_model_loader/robot_model_loader.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>

static const rclcpp::Logger LOGGER = rclcpp::get_logger("pick_and_place");

namespace arg = std::placeholders;
namespace mtc = moveit::task_constructor;

static std::vector<std::string> gripperCollisionLinks()
{
	return {
		"ur_robotiq_robotiq_85_base_link",
		"ur_robotiq_robotiq_85_left_knuckle_link",
		"ur_robotiq_robotiq_85_left_inner_knuckle_link",
		"ur_robotiq_robotiq_85_left_finger_link",
		"ur_robotiq_robotiq_85_left_finger_tip_link",
		"ur_robotiq_robotiq_85_right_knuckle_link",
		"ur_robotiq_robotiq_85_right_inner_knuckle_link",
		"ur_robotiq_robotiq_85_right_finger_link",
		"ur_robotiq_robotiq_85_right_finger_tip_link"
	};
}

PickPlaceTask::PickPlaceTask(const rclcpp::NodeOptions& options)
	: node_{std::make_shared<rclcpp::Node>("pick_and_place", options)},
	  sampling_planner_{std::make_shared<mtc::solvers::PipelinePlanner>(node_)},
	  interpolation_planner_{std::make_shared<mtc::solvers::JointInterpolationPlanner>()},
	  cartesian_planner_{std::make_shared<mtc::solvers::CartesianPath>()},
	  current_state_ptr_(nullptr),
	  attach_object_stage_ptr_(nullptr)
{
	cartesian_planner_->setMaxVelocityScalingFactor(1.0);
	cartesian_planner_->setMaxAccelerationScalingFactor(1.0);
	cartesian_planner_->setStepSize(0.005);

	robot_model_loader::RobotModelLoader robot_model_loader(node_);
    robot_model_ = robot_model_loader.getModel();	

	// Load parameters
	target_frame_ = node_->get_parameter("target_frame").as_string();
	
	drop_targets_["blue"] = {
		node_->get_parameter("drop_target_blue_x").as_double(),
		node_->get_parameter("drop_target_blue_y").as_double(),
		node_->get_parameter("drop_target_blue_z").as_double()
	};

	drop_targets_["red"] = {
		node_->get_parameter("drop_target_red_x").as_double(),
		node_->get_parameter("drop_target_red_y").as_double(),
		node_->get_parameter("drop_target_red_z").as_double()
	};

	drop_targets_["green"] = {
		node_->get_parameter("drop_target_green_x").as_double(),
		node_->get_parameter("drop_target_green_y").as_double(),
		node_->get_parameter("drop_target_green_z").as_double()
	};

	// Subscribe to detection topic
	detection_sub_ = node_->create_subscription<vision_msgs::msg::Detection2DArray>(
		"/detected_objects", 10,
		std::bind(&PickPlaceTask::detectionCallback, this, std::placeholders::_1));
}

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr PickPlaceTask::getNodeBaseInterface()
{
	return node_->get_node_base_interface();
}

void PickPlaceTask::setupPlanningScene()
{
	// Table as collision object (matches work_table in pick_place.sdf)
	moveit_msgs::msg::CollisionObject table;
	table.id = "table";
	table.header.frame_id = target_frame_;
	table.primitives.resize(1);
	table.primitives[0].type = shape_msgs::msg::SolidPrimitive::BOX;
	table.primitives[0].dimensions = {0.8, 1.5, 0.03};
	geometry_msgs::msg::Pose table_pose;
	table_pose.position.x = 0.5;
	table_pose.position.y = 0.0;
	table_pose.position.z = 0.665;
	table_pose.orientation.w = 1.0;
	table.pose = table_pose;

	moveit::planning_interface::PlanningSceneInterface psi;
	psi.applyCollisionObject(table);
}

void PickPlaceTask::detectionCallback(const vision_msgs::msg::Detection2DArray::SharedPtr msg)
{
	if (detected_cubes_.size() == detect_cube_count_)
		return;

	for (const auto& det : msg->detections)
	{
		if (det.results.empty()) continue;
		const auto& hyp = det.results[0];
		const std::string& color = hyp.hypothesis.class_id;

		if (drop_targets_.find(color) == drop_targets_.end())
		{
			RCLCPP_WARN(LOGGER, "No drop target for '%s', skipping", color.c_str());
			continue;
		}

		RCLCPP_INFO(LOGGER, "Detected %s at (%.3f, %.3f, %.3f)",
					color.c_str(), hyp.pose.pose.position.x, hyp.pose.pose.position.y, hyp.pose.pose.position.z);

		geometry_msgs::msg::Pose pose;
		if (color == "blue")
		{
			pose.position.x = hyp.pose.pose.position.x - 0.003;
			pose.position.y = hyp.pose.pose.position.y - 0.002;
			pose.position.z = 0.706;
		}
		else if (color == "red")
		{
			pose.position.x = hyp.pose.pose.position.x - 0.002;
			pose.position.y = hyp.pose.pose.position.y - 0.002;
			pose.position.z = 0.706;
		}
		else if (color == "green")
		{
			pose.position.x = hyp.pose.pose.position.x;
			pose.position.y = hyp.pose.pose.position.y - 0.002;
			pose.position.z = 0.706;
		}
		pose.orientation.w = 1.0;

		RCLCPP_INFO(LOGGER, "Fine-tuned data %s at (%.3f, %.3f, %.3f)",
					color.c_str(), pose.position.x, pose.position.y, pose.position.z);

		std::lock_guard<std::mutex> lock(detected_cubes_mtx_);
		auto it = std::find_if(detected_cubes_.begin(), detected_cubes_.end(), 
						[&color](const DetectedTarget& cube) { 
						return cube.id == color;
						});
		if (it != detected_cubes_.end())
			continue;

		DetectedTarget dt;
		dt.id = color;
		dt.pose = pose;
		detected_cubes_.emplace_back(std::move(dt));
	}

	if (detected_cubes_.size() == detect_cube_count_)
	{
		wait_detection_cond_.notify_all();
	}
}

void PickPlaceTask::doTask()
{
	// 1. Wait for all objects to be detected
	{
		std::unique_lock<std::mutex> lock(wait_detection_mtx_);
		wait_detection_cond_.wait(lock, [&]() { return detected_cubes_.size() == detect_cube_count_; });
	}

	// 2. Copy detection results to avoid callback race conditions
	std::vector<DetectedTarget> cubes_to_process;
	{
		std::lock_guard<std::mutex> lock(detected_cubes_mtx_);
		cubes_to_process = detected_cubes_;
	}

	// 3. Add all cube collision objects to planning scene
	moveit::planning_interface::PlanningSceneInterface psi;
	for (const auto& cube : cubes_to_process)
	{
		moveit_msgs::msg::CollisionObject co;
		co.id = cube.id;
		co.header.frame_id = target_frame_;
		co.primitives.resize(1);
		co.primitives[0].type = shape_msgs::msg::SolidPrimitive::BOX;
		co.primitives[0].dimensions = {0.05, 0.05, 0.05};
		co.pose = cube.pose;
		psi.applyCollisionObject(co);
	}

	// 4. Process each cube sequentially
	for (const auto& cube : cubes_to_process)
	{
		RCLCPP_INFO(LOGGER, "Waiting 3s for controllers and joint_states to become available...");
		std::this_thread::sleep_for(std::chrono::seconds(3));
		
		RCLCPP_INFO(LOGGER, "Starting pick-and-place task for %s (detected by camera)", cube.id.c_str());
		mtc::Task task = createTask(cube.id);

		// Recursively initialize all stages to establish propagation connections
		try
		{
			task.init();
		}
		catch (mtc::InitStageException& e)
		{
			RCLCPP_ERROR_STREAM(LOGGER, e);
			break;
		}

		// Plan with up to 5 solutions
		if (!task.plan(5))
		{
			RCLCPP_ERROR_STREAM(LOGGER, "Task planning failed for " << cube.id);
			task.stages()->traverseChildren([&](const mtc::Stage& s, unsigned int) {
				auto solutions = s.solutions();
				if (solutions.empty())
					RCLCPP_ERROR(LOGGER, "  Stage '%s': NO SOLUTION", s.name().c_str());
				else
					RCLCPP_INFO(LOGGER, "  Stage '%s': %zu solution(s)", s.name().c_str(), solutions.size());
				return true;
			});
			break;
		}

		// Publish solution to RViz MTC panel for visualization
		task.introspection().publishSolution(*task.solutions().front());
		
		RCLCPP_INFO(LOGGER, "=== Trajectory diagnostics ===");
		task.stages()->traverseChildren(std::bind(&PickPlaceTask::printTrajectoryDiagnostics, this, arg::_1, arg::_2));
		RCLCPP_INFO(LOGGER, "=== End diagnostics ===");

		// Execute the selected solution
		auto result = task.execute(*task.solutions().front());
		if (result.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
		{
			RCLCPP_ERROR_STREAM(LOGGER, "Task execution failed for " << cube.id << ", resetting robot...");			
			break;
		}

		// Move collision object after successful execution to avoid affecting subsequent tasks
		if (!moveCollisionObject(cube.id.c_str()))
			break;

		RCLCPP_INFO(LOGGER, "Task completed successfully for %s", cube.id.c_str());
	}

	// 5. Return to initial state after task completion
	(void)moveToTarget(hand_group_name, "open");
	(void)moveToTarget(arm_group_name, "home");
	RCLCPP_INFO(LOGGER, "Pick and place task completed");
}

mtc::Task PickPlaceTask::createTask(const std::string& cube_id)
{
	mtc::Task task;
	initTask(task);

	// CurrentState
	auto current_stage = generateCurrentStage();
	current_state_ptr_ = current_stage.get();
	task.add(std::move(current_stage));

	// Open gripper
	auto open_hand_stage = moveHandGroup("open hand", "open");
	task.add(std::move(open_hand_stage));

	// Connect to pick pose
	GroupPlannerVector move_to_pick_planners{{arm_group_name, sampling_planner_}};
	auto move_to_pick_stage = connector("move to pick", move_to_pick_planners);
	task.add(std::move(move_to_pick_stage));

	// Pick container
	{
		auto grasp = std::make_unique<mtc::SerialContainer>("pick object");
		task.properties().exposeTo(grasp->properties(), {"eef", "group", "ik_frame"});
		grasp->properties().configureInitFrom(mtc::Stage::PARENT, {"eef", "group", "ik_frame"});

		// Approach object (Cartesian motion, descending along tool0 Z+)
		{
			auto stage = std::make_unique<mtc::stages::MoveRelative>("approach object", cartesian_planner_);
			stage->properties().set("marker_ns", "approach_object");
			stage->properties().set("link", hand_frame);
			stage->properties().configureInitFrom(mtc::Stage::PARENT, {"group"});
			stage->setMinMaxDistance(0.05, 0.15);

			geometry_msgs::msg::Vector3Stamped vec;
			vec.header.frame_id = hand_frame;
			vec.vector.z = 1.0;  // Descend along tool0 Z+
			stage->setDirection(vec);
			grasp->insert(std::move(stage));
		}

		// Generate grasp poses
		{
			auto stage = std::make_unique<mtc::stages::GenerateGraspPose>("generate grasp pose");
			stage->properties().set("marker_ns", "grasp_pose");
			stage->properties().configureInitFrom(mtc::Stage::PARENT);
			stage->setPreGraspPose("open");
			stage->setObject(cube_id);
			stage->setAngleDelta(M_PI / 2);
			stage->setMonitoredStage(current_state_ptr_);

			Eigen::Isometry3d grasp_frame_transform;
			Eigen::Quaterniond q(Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX()));
			grasp_frame_transform.linear() = q.matrix();
			grasp_frame_transform.translation().z() = 0.155;

			auto wrapper = std::make_unique<mtc::stages::ComputeIK>("grasp pose IK", std::move(stage));
			wrapper->setMaxIKSolutions(8);
			wrapper->setMinSolutionDistance(1.0);
			wrapper->setIKFrame(grasp_frame_transform, hand_frame);
			wrapper->properties().configureInitFrom(mtc::Stage::PARENT, {"eef", "group"});
			wrapper->properties().configureInitFrom(mtc::Stage::INTERFACE, {"target_pose"});
			grasp->insert(std::move(wrapper));
		}

		// Allow collision (must be after IK so MTC backward propagation modifies scene before IK)
		auto collision_stage = collisionStage(task, "allow collision (hand,object)", true, cube_id);
		grasp->insert(std::move(collision_stage));

		// Close gripper
		auto close_hand_stage = moveHandGroup("close hand", "close");
		grasp->insert(std::move(close_hand_stage));

		// Attach object to gripper
		auto attach_stage = attachObject(cube_id);
		attach_object_stage_ptr_ = attach_stage.get();
		grasp->insert(std::move(attach_stage));

		// Lift object
		{
			auto stage = std::make_unique<mtc::stages::MoveRelative>("lift object", cartesian_planner_);
			stage->properties().set("marker_ns", "lift_object");
			stage->properties().configureInitFrom(mtc::Stage::PARENT, {"group"});
			stage->setMinMaxDistance(0.11, 0.15);
			stage->setIKFrame(hand_frame);

			geometry_msgs::msg::Vector3Stamped vec;
			vec.header.frame_id = target_frame_;
			vec.vector.z = 1.0;  // Lift along world Z+
			stage->setDirection(vec);
			grasp->insert(std::move(stage));
		}

		task.add(std::move(grasp));
	}

	// Connect to place pose
	GroupPlannerVector move_to_place_planners{ 
		{ arm_group_name, sampling_planner_ },
		{ hand_group_name, interpolation_planner_ } };

	auto move_to_place_stage = connector("move to place", move_to_place_planners);
	task.add(std::move(move_to_place_stage));
	// Place container
	{
		auto place = std::make_unique<mtc::SerialContainer>("place object");
		task.properties().exposeTo(place->properties(), {"eef", "group", "ik_frame"});
		place->properties().configureInitFrom(mtc::Stage::PARENT, {"eef", "group", "ik_frame"});

		// Generate place poses
		const auto& target_it = drop_targets_.find(cube_id);
		if (target_it != drop_targets_.end())
		{
			auto stage = std::make_unique<mtc::stages::GeneratePlacePose>("generate place pose");
			stage->properties().set("marker_ns", "place_pose");
			stage->properties().configureInitFrom(mtc::Stage::PARENT);
			stage->setObject(cube_id);

			// Place target pose
			geometry_msgs::msg::PoseStamped target_pose_msg;
			target_pose_msg.header.frame_id = target_frame_;
			target_pose_msg.pose.position.x = target_it->second.x;
			target_pose_msg.pose.position.y = target_it->second.y;
			target_pose_msg.pose.position.z = target_it->second.z;
			target_pose_msg.pose.orientation.w = 1.0;
			stage->setPose(target_pose_msg);
			stage->setMonitoredStage(attach_object_stage_ptr_);

			auto wrapper = std::make_unique<mtc::stages::ComputeIK>("place pose IK", std::move(stage));
			wrapper->setMaxIKSolutions(2);
			wrapper->setMinSolutionDistance(1.0);
			wrapper->setIKFrame(cube_id);
			wrapper->properties().configureInitFrom(mtc::Stage::PARENT, {"eef", "group"});
			wrapper->properties().configureInitFrom(mtc::Stage::INTERFACE, {"target_pose"});
			place->insert(std::move(wrapper));
		}

	// Open gripper
		auto open_hand_stage = moveHandGroup("open hand", "open");
		place->insert(std::move(open_hand_stage));

		auto forbid_collision_stage = collisionStage(task, "forbid collision (hand,object)", false, cube_id);
		place->insert(std::move(forbid_collision_stage));

		// Detach object from gripper
		auto detach_stage = detachObject(cube_id);
		place->insert(std::move(detach_stage));

		// Retreat after placement
		{
			auto stage = std::make_unique<mtc::stages::MoveRelative>("retreat", cartesian_planner_);
			stage->properties().set("marker_ns", "retreat");
			stage->setIKFrame(hand_frame);
			stage->properties().configureInitFrom(mtc::Stage::PARENT, {"group"});
			stage->setMinMaxDistance(0.1, 0.3);

			geometry_msgs::msg::Vector3Stamped vec;
			vec.header.frame_id = target_frame_;
			vec.vector.z = 1.0;
			stage->setDirection(vec);
			place->insert(std::move(stage));
		}

		task.add(std::move(place));
	}

	{
		auto stage = std::make_unique<mtc::stages::MoveTo>("return home", sampling_planner_);
		stage->setGroup(arm_group_name);
		stage->setGoal("home");
		stage->setTimeout(20.0);
		stage->properties().configureInitFrom(mtc::Stage::PARENT, {"group"});		
		task.add(std::move(stage));
	}

	return task;
}

void PickPlaceTask::initTask(mtc::Task& task)
{
	task.stages()->setName("pick and place task");
	task.setRobotModel(robot_model_);
	task.setProperty("group", arm_group_name);
	task.setProperty("eef", hand_eef_name);
	task.setProperty("ik_frame", hand_frame);
}

PickPlaceTask::CurrentStagePtr PickPlaceTask::generateCurrentStage()
{
	return std::make_unique<mtc::stages::CurrentState>("current");
}

PickPlaceTask::MoveToStagePtr PickPlaceTask::moveHandGroup(const char *stage_name, const char *goal)
{
	auto stage = std::make_unique<mtc::stages::MoveTo>(stage_name, interpolation_planner_);
	stage->setGroup(hand_group_name);
	stage->setGoal(goal);
	return stage;
}

PickPlaceTask::ConnectStagePtr PickPlaceTask::connector(const char *stage_name,
                                                         const GroupPlannerVector& planners)
{
	auto stage = std::make_unique<mtc::stages::Connect>(stage_name, planners);
	stage->properties().configureInitFrom(mtc::Stage::PARENT);
	stage->setTimeout(20.0);
	return stage;
}

PickPlaceTask::ModifyPlanningSceneStagePtr
PickPlaceTask::collisionStage(const mtc::Task&, const char *stage_name,
                               bool enable_collision, const std::string& object_id)
{
	auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>(stage_name);

	// Custom gripper collision links are used since Robotiq has only one active joint
	stage->allowCollisions(object_id, gripperCollisionLinks(), enable_collision);
	return stage;
}

PickPlaceTask::ModifyPlanningSceneStagePtr PickPlaceTask::attachObject(const std::string& object_id)
{
	auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("attach object");
	stage->attachObject(object_id, hand_frame);
	return stage;
}

PickPlaceTask::ModifyPlanningSceneStagePtr PickPlaceTask::detachObject(const std::string& object_id)
{
	auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("detach object");
	stage->detachObject(object_id, hand_frame);
	return stage;
}

bool PickPlaceTask::printTrajectoryDiagnostics(const mtc::Stage& s, unsigned int)
{
	auto solutions = s.solutions();
	if (!solutions.empty())
	{
		auto sub = std::dynamic_pointer_cast<const mtc::SubTrajectory>(solutions.front());
		if (sub)
		{
			auto traj = sub->trajectory();
			if (traj && traj->getWayPointCount() > 0)
			{
				double t0 = traj->getWayPointDurationFromStart(0);
				double tn = traj->getWayPointDurationFromStart(traj->getWayPointCount() - 1);
				RCLCPP_INFO(LOGGER, "  %-30s pts=%-4zu t0=%.6f tn=%.6f",
							s.name().c_str(), traj->getWayPointCount(), t0, tn);
			}
			else
			{
				RCLCPP_INFO(LOGGER, "  %-30s empty trajectory", s.name().c_str());
			}
		}
		else
		{
			RCLCPP_INFO(LOGGER, "  %-30s non-trajectory solution", s.name().c_str());
		}
	}
	else
	{
		RCLCPP_INFO(LOGGER,  "  %-30s no solution", s.name().c_str());
	}

	return true;
}

bool PickPlaceTask::moveToTarget(const char *group_name, const char *target_name)
{
	try
	{
		moveit::planning_interface::MoveGroupInterface mg_arm(node_, group_name);
		mg_arm.setNamedTarget(target_name);
		mg_arm.move();
	}
	catch (const std::exception& e)
	{
		RCLCPP_WARN(LOGGER, "Failed to return arm to home: %s", e.what());
		return  false;
	}

	RCLCPP_INFO(LOGGER, "Move to target %s successed", target_name);
	return true;
}

bool PickPlaceTask::moveCollisionObject(const char *cube_id)
{
	const auto& cube_pose = drop_targets_.find(cube_id);
	if (cube_pose == drop_targets_.end())
	{
		RCLCPP_ERROR(LOGGER, "Invalid cube id %s for collision object", cube_id);
		return false;
	}

	moveit_msgs::msg::CollisionObject co;
	co.id = cube_id;
	co.operation = moveit_msgs::msg::CollisionObject::MOVE;
	co.header.frame_id = target_frame_;
	co.pose.position.x = cube_pose->second.x;
	co.pose.position.y = cube_pose->second.y;
	co.pose.position.z = cube_pose->second.z;
	co.pose.orientation.x = 0;
	co.pose.orientation.y = 0;
	co.pose.orientation.z = 0;
	co.pose.orientation.w = 1.0;

	moveit::planning_interface::PlanningSceneInterface psi;
	if (!psi.applyCollisionObject(co))
	{
		RCLCPP_ERROR(LOGGER, "Move Collision Object %s to (%3f,%3f,%3f) failed", 
					 cube_id, co.pose.position.x, co.pose.position.y, co.pose.position.z);
		return false;
	}

	return true;
}